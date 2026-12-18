// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * PMP demand-driven CPU memory-floor governor (included directly by pmp-report.c).
 */

/*
 * Demand-driven CPU memory floor.
 *
 * With the PMP managing the DRAM (DCS) and fabric states, CPU demand alone
 * never raises them: nothing in Linux asks the PMP for more on behalf of the
 * CPUs. A request on the CPU clients' SOC-DEV-DVFS entry (PACC0, the second
 * CPU-client entry) does. Measured with this floor:
 *  - J613 (T8122): a 4-thread CPU copy 21 -> 67 GB/s, 92 GB/s with the
 *    second lane as well; a GPU copy 19 -> 62 / 76 GB/s.
 *  - J316s (T6000): see the DT that enables it.
 *
 * A report whose DT node has apple,cpu-memory-floor (<request-class level>
 * pairs) owns that request entry; the PMP's tables locate it. A governor
 * samples CPU and GPU busy time; on demand it writes the valid bit with the
 * DT's levels, and after a hold time with no demand it writes level 0 with the
 * valid bit. Every exit path (disable, fault, suspend, remove,
 * reboot/shutdown) writes that level 0. While nothing is raised, sampling is
 * deferrable, so an idle system is not woken for it: every online CPU holds a
 * deferrable sampler, and whichever CPU is running samples. A single
 * deferrable sampler only runs when its own CPU wakes, so a one-thread burst
 * on another CPU could run for seconds with the floor down.
 *
 * On T600x the same word goes to every CPU client's entry (the E cluster's
 * and both P clusters'), and no request entry is ever read; the global DVFS
 * state must already be up. With PACC0 alone a P-core pointer chase drops from
 * ~430 to ~152 ns on M1 Pro, but the E cluster stays at ~340 ns; with all three
 * clients it is ~176 ns. The device power request bits of these clients are
 * not acknowledged by this PMP and are not used. On J613 only PACC0 is
 * floored, and the request entry is read once, before the first write, to
 * refuse another producer: a read of a request entry after a store may retire
 * the pending update before the PMP handles it. Where the DVFS-STATE response
 * is known to follow the floor (J613), acceptance is judged from it and a
 * floor the PMP does not confirm stops the governor with level 0 published.
 */

/* Governor policy, from the J613 measurements; the same on every SoC. */
#define PMP_FLOOR_CPU_BUSY_PCT		80	/* any one CPU this busy is demand */
#define PMP_FLOOR_CPU_SUM_PCT		90	/* ... or one cluster, in % of one CPU */
#define PMP_FLOOR_GPU_BUSY_PCT		40	/* GPU work outstanding this share */
#define PMP_FLOOR_RAISE_SAMPLES		2	/* consecutive demand samples */
#define PMP_FLOOR_HOLD_MS		500	/* no demand this long drops it */
#define PMP_FLOOR_MIN_INTERVAL_MS	100	/* between two transitions */
#define PMP_FLOOR_SAMPLE_MS		30
/* The PMP answers a floor change within a few ms; 1 s is a firmware failure. */
#define PMP_FLOOR_CONFIRM_MS		1000
#define PMP_FLOOR_START_POLLS		600	/* 1 s each, for the PMP to report ready */

struct pmp_floor {
	struct apple_pmp_report *rep;
	struct device *dev;
	struct device_node *pmp;
	void __iomem *update;	/* PACC0 update alias, always written */
	/* With @all, the other CPU clients' update aliases, written alike. */
	void __iomem *other[PMP_FLOOR_CLIENTS_MAX - 1];
	unsigned int others;
	void __iomem *state;	/* DVFS-STATE word 0; words 1-3 follow at 16 bytes */
	/* Serializes every request write and all state below. */
	struct mutex lock;
	struct delayed_work start_work, work;
	struct pmp_floor_idle __percpu *idle;
	/* Arms a CPU's sampler when it comes online, see pmp_floor_cpu_online(). */
	struct hlist_node hp_node;
	int hp_state;		/* dynamic CPU hotplug state, -1 once removed */
	struct notifier_block reboot_nb;
	struct ratelimit_state rs;
	struct pmp_floor_gov gov;
	struct pmp_floor_gov_cfg cfg;
	struct pmp_floor_layout layout;
	u64 on;			/* the raised request, from the DT */
	/* Every CPU client is floored and no request entry is read (T600x). */
	bool all;
	/* The DVFS-STATE response follows the floor (J613). */
	bool confirm;
	bool admitted, enabled, stopped, suspended, faulted;
	/* Published by .prepare for a deep sleep, not by demand; .suspend drops it. */
	bool sleep_raised;
	const char *why;	/* refusal or fault reason */
	unsigned int start_polls;
	u64 initial, word, writes;
	u64 ps_mask, ps_claimed;
	/* The transition awaiting its response, and its target. */
	bool confirm_raise, confirm_drop, held_valid;
	u64 target;
	u64 confirm_since, held_resp, resp[4], last_confirm_us;
	/* Sampling state. */
	bool primed;
	u64 *cpu_idle, *cpu_wall;
	unsigned int *cluster_sum;	/* per sample, indexed by the cluster's first CPU */
	u64 gpu_prev, last_ns;
	unsigned long next_sample;
	/* Legacy firmware windows, protected by pmp_floor_gpu.lock. */
	u64 fw_busy_ns, fw_admitted, fw_end, fw_span;
	unsigned int fw_gpu_pct;
	bool fw_active;
	unsigned int cpu_pct, cpu_sum, gpu_pct, reason, raise_reason;
	/* Counters. */
	u64 samples, raises, drops, raise_ok, raise_unconfirmed;
	u64 drop_ok, drop_unconfirmed, superseded, held_ns, raised_at;
	u64 ps_reclaimed;
};

/* GPU busy state, pushed by the GPU driver on idle/busy edges. */
static struct {
	/* Protects GPU busy edge state and wake pointer across IRQ/process callers. */
	spinlock_t lock;
	bool busy;
	u64 since, busy_ns, edges;
	struct pmp_floor *wake;
} pmp_floor_gpu = { .lock = __SPIN_LOCK_UNLOCKED(pmp_floor_gpu.lock) };

/* Legacy AGX firmware timestamps use the physical system counter. */
static u64 pmp_floor_fw_now(void)
{
#ifdef CONFIG_ARM64
	return __arch_counter_get_cntpct_stable();
#else
	return 0;
#endif
}

/* Cancel every CPU's deferrable sampler; true if one was pending. Atomic-safe. */
static bool pmp_floor_cancel_idle(struct pmp_floor *f)
{
	unsigned int cpu;
	bool pending = false;

	for_each_possible_cpu(cpu)
		pending |= cancel_delayed_work(&per_cpu_ptr(f->idle, cpu)->work);
	return pending;
}

/* A timed worker may run before the shared deadline; preserve a fresh report. */
static bool pmp_floor_fw_demand(struct pmp_floor *f)
{
	unsigned long flags;
	bool demand;

	spin_lock_irqsave(&pmp_floor_gpu.lock, flags);
	demand = pmp_floor_fw_live(f->fw_end, f->fw_span, pmp_floor_fw_now()) &&
		 f->fw_gpu_pct >= f->cfg.gpu_busy_pct;
	spin_unlock_irqrestore(&pmp_floor_gpu.lock, flags);
	return demand;
}

static void pmp_floor_queue(struct pmp_floor *f)
{
	unsigned long delay = msecs_to_jiffies(PMP_FLOOR_SAMPLE_MS);
	unsigned int cpu;

	if (f->stopped || f->suspended || f->faulted || !f->enabled)
		return;
	/*
	 * While the floor is held, sample on time so that it drops on time.
	 * With nothing held, sampling is deferrable and waits for a CPU that
	 * wakes anyway. A deferrable timer fires only when its own CPU runs,
	 * so each online CPU holds one: CPU demand is a running CPU, which
	 * then samples within a period. A GPU busy edge moves it back.
	 * Already pending samplers stay as they are.
	 */
	if (!f->gov.raised && f->gpu_pct < f->cfg.gpu_busy_pct && !pmp_floor_fw_demand(f)) {
		/* A report arriving during this sample may have queued timed work. */
		cpus_read_lock();
		for_each_online_cpu(cpu)
			queue_delayed_work_on(cpu, system_freezable_power_efficient_wq,
					      &per_cpu_ptr(f->idle, cpu)->work, delay);
		cpus_read_unlock();
	} else {
		pmp_floor_cancel_idle(f);
		queue_delayed_work(system_freezable_power_efficient_wq, &f->work, delay);
	}
}

/**
 * apple_pmp_floor_gpu_activity() - GPU work outstanding or retired
 * @busy: true once work may reach the GPU, false once all of it retired
 *
 * Called by the GPU driver on each idle/busy edge, in any context but NMI.
 * Records busy time for the CPU memory-floor governor; a no-op without an
 * owner.
 */
void apple_pmp_floor_gpu_activity(bool busy)
{
	struct pmp_floor *f;
	unsigned long flags;
	u64 now = ktime_get_ns();

	spin_lock_irqsave(&pmp_floor_gpu.lock, flags);
	if (busy != pmp_floor_gpu.busy) {
		if (busy)
			pmp_floor_gpu.since = now;
		else
			pmp_floor_gpu.busy_ns += now - pmp_floor_gpu.since;
		pmp_floor_gpu.busy = busy;
		pmp_floor_gpu.edges++;
		f = pmp_floor_gpu.wake;
		/* Not cancel_delayed_work_sync: this may run in atomic context. */
		if (busy && f && pmp_floor_cancel_idle(f))
			queue_delayed_work(system_freezable_power_efficient_wq, &f->work,
					   msecs_to_jiffies(PMP_FLOOR_SAMPLE_MS));
	}
	spin_unlock_irqrestore(&pmp_floor_gpu.lock, flags);
}
EXPORT_SYMBOL_GPL(apple_pmp_floor_gpu_activity);

/**
 * apple_pmp_floor_gpu_account() - credit a completed GPU utilization window
 * @start: firmware counter at the start of the measurement
 * @end: firmware counter at the end
 * @hz: firmware counter frequency
 * @busy_ns: time spent busy in that window, in nanoseconds
 * @pct: measured utilization (0..100), or zero on a power transition
 *
 * The legacy firmware supplies measured windows instead of submission edges.
 * One window can span many governor samples. Keep its measured percentage
 * for one reporting interval, capped at one second if the firmware stops.
 * An all-zero call clears the active window on a power transition; invalid,
 * duplicate or older reports are ignored without clearing live demand.
 */
void apple_pmp_floor_gpu_account(u64 start, u64 end, u64 hz, u64 busy_ns, unsigned int pct)
{
	struct pmp_floor *f;
	unsigned long flags;

	spin_lock_irqsave(&pmp_floor_gpu.lock, flags);
	f = pmp_floor_gpu.wake;
	if (f && f->fw_active) {
		if (!start && !end && !hz && !busy_ns && !pct) {
			f->fw_span = 0;
			f->fw_gpu_pct = 0;
		} else {
			u64 now = pmp_floor_fw_now();
			u32 rate = arch_timer_get_rate();
			u64 span = rate && hz == rate ?
				pmp_floor_fw_span(start, end, now, f->fw_admitted, rate) : 0;

			/*
			 * Legacy AGX timestamps run on the architectural system counter.
			 * Ignore invalid, duplicate and older reports so a live window
			 * expires on its own span instead of being cleared early.
			 */
			if (span && pct <= 100 && start >= f->fw_end) {
				f->fw_span = span;
				f->fw_end = end;
				f->fw_gpu_pct = pct;
				f->fw_busy_ns += busy_ns;
				if (pct >= f->cfg.gpu_busy_pct &&
				    pmp_floor_fw_live(end, span, now)) {
					pmp_floor_cancel_idle(f);
					queue_delayed_work(system_freezable_power_efficient_wq,
							   &f->work,
							   msecs_to_jiffies(PMP_FLOOR_SAMPLE_MS));
				}
			}
		}
	}
	spin_unlock_irqrestore(&pmp_floor_gpu.lock, flags);
}
EXPORT_SYMBOL_GPL(apple_pmp_floor_gpu_account);

static u64 pmp_floor_gpu_busy_ns(struct pmp_floor *f, u64 now, u64 *edges,
				 unsigned int *fw_pct, u64 *fw_busy)
{
	unsigned long flags;
	u64 ns;

	spin_lock_irqsave(&pmp_floor_gpu.lock, flags);
	ns = pmp_floor_gpu.busy_ns;
	if (pmp_floor_gpu.busy && now > pmp_floor_gpu.since)
		ns += now - pmp_floor_gpu.since;
	if (edges)
		*edges = pmp_floor_gpu.edges;
	if (fw_pct)
		*fw_pct = pmp_floor_fw_live(f->fw_end, f->fw_span, pmp_floor_fw_now()) ?
			  f->fw_gpu_pct : 0;
	if (fw_busy)
		*fw_busy = f->fw_busy_ns;
	spin_unlock_irqrestore(&pmp_floor_gpu.lock, flags);
	return ns;
}

/* DVFS-STATE reads have no side effect; only request reads do. */
static void pmp_floor_read_state(struct pmp_floor *f)
{
	unsigned int i;

	if (!apple_sleep_pmp_sram_ok())
		return;
	for (i = 0; i < ARRAY_SIZE(f->resp); i++)
		f->resp[i] = readq(f->state + PMP_FLOOR_READ(i));
}

/* The only request store. Never followed by a read of the request word. */
static void pmp_floor_write(struct pmp_floor *f, u64 word)
{
	unsigned int i;

	lockdep_assert_held(&f->lock);
	if (!apple_sleep_pmp_sram_ok())
		return;
	writeq(word, f->update);
	for (i = 0; i < f->others; i++)
		writeq(word, f->other[i]);
	f->word = word;
	f->writes++;
}

static void pmp_floor_expect(struct pmp_floor *f, bool raise, u64 now)
{
	if (!f->confirm)
		return;
	f->confirm_raise = raise;
	f->confirm_drop = !raise;
	f->confirm_since = now;
}

static void pmp_floor_raise(struct pmp_floor *f, u64 now)
{
	pmp_floor_read_state(f);
	f->target = f->on;
	f->held_valid = false;
	if (f->confirm_drop)
		f->superseded++;
	pmp_floor_write(f, f->on);
	pmp_floor_expect(f, true, now);
	f->raises++;
	f->raised_at = now;
	f->raise_reason = f->reason;
	if (__ratelimit(&f->rs))
		dev_dbg(f->dev, "memory floor raise (%s%s cpu=%u%% sum=%u%% gpu=%u%%) word %#llx DVFS-STATE before %#llx\n",
			f->reason & 1 ? "cpu" : "", f->reason & 2 ? "gpu" : "",
			f->cpu_pct, f->cpu_sum, f->gpu_pct, f->word, f->resp[0]);
}

/* Publish the explicit valid floor 0 if anything above it was written. */
static void pmp_floor_release(struct pmp_floor *f, u64 now, const char *why)
{
	bool was = f->gov.raised;

	lockdep_assert_held(&f->lock);
	if (was) {
		f->held_ns += now - f->raised_at;
		f->drops++;
	}
	pmp_floor_gov_reset(&f->gov, now);
	if (f->word == PMP_FLOOR_VALID || (!f->writes && pmp_floor_initial_ok(f->word)))
		return;
	if (f->confirm_raise)
		f->superseded++;
	pmp_floor_write(f, PMP_FLOOR_VALID);
	pmp_floor_expect(f, false, now);
	if (was && __ratelimit(&f->rs))
		dev_dbg(f->dev, "memory floor release (%s) after %llu ms held, valid floor 0 published\n",
			why, div_u64(now - f->raised_at, NSEC_PER_MSEC));
	else if (!was)
		dev_dbg(f->dev, "memory floor release (%s), valid floor 0 published\n", why);
}

/* Serialize report admission and wakeups with sleep, disable and fault. */
static void pmp_floor_fw_enable(struct pmp_floor *f, bool active)
{
	unsigned long flags;

	lockdep_assert_held(&f->lock);
	spin_lock_irqsave(&pmp_floor_gpu.lock, flags);
	f->fw_active = active;
	f->fw_admitted = active ? pmp_floor_fw_now() : 0;
	f->fw_span = 0;
	f->fw_end = 0;
	f->fw_gpu_pct = 0;
	spin_unlock_irqrestore(&pmp_floor_gpu.lock, flags);
}

static void pmp_floor_fault(struct pmp_floor *f, u64 now, const char *why)
{
	f->faulted = true;
	pmp_floor_fw_enable(f, false);
	f->why = why;
	pmp_floor_release(f, now, why);
	dev_warn(f->dev, "memory floor fault: %s; governor stopped, valid floor 0 published (DVFS-STATE %#llx/%#llx/%#llx/%#llx)\n",
		 why, f->resp[0], f->resp[1], f->resp[2], f->resp[3]);
}

/* Judge the last transition from the responses only. */
static void pmp_floor_check(struct pmp_floor *f, u64 now)
{
	bool timeout = now - f->confirm_since >= (u64)PMP_FLOOR_CONFIRM_MS * NSEC_PER_MSEC;
	u64 r;

	if (!f->confirm_raise && !f->confirm_drop)
		return;
	pmp_floor_read_state(f);
	r = f->resp[0];
	if (f->confirm_raise) {
		if (pmp_floor_raise_confirmed(r, f->target)) {
			f->confirm_raise = false;
			f->held_valid = true;
			f->held_resp = r;
			f->raise_ok++;
			f->last_confirm_us = div_u64(now - f->confirm_since, NSEC_PER_USEC);
			if (__ratelimit(&f->rs))
				dev_dbg(f->dev, "memory floor %#llx confirmed in %llu us: DVFS-STATE %#llx/%#llx/%#llx/%#llx\n",
					f->target, f->last_confirm_us,
					f->resp[0], f->resp[1], f->resp[2], f->resp[3]);
		} else if (timeout) {
			f->confirm_raise = false;
			f->raise_unconfirmed++;
			pmp_floor_fault(f, now,
					"raise unconfirmed: DVFS-STATE did not reach the floor");
		}
		return;
	}
	if (f->held_valid ? pmp_floor_drop_confirmed(r, f->held_resp) :
			    !pmp_floor_raise_confirmed(r, f->target)) {
		f->confirm_drop = false;
		f->drop_ok++;
		f->last_confirm_us = div_u64(now - f->confirm_since, NSEC_PER_USEC);
		if (__ratelimit(&f->rs))
			dev_dbg(f->dev, "memory floor release confirmed in %llu us: DVFS-STATE %#llx/%#llx/%#llx/%#llx\n",
				f->last_confirm_us, f->resp[0], f->resp[1],
				f->resp[2], f->resp[3]);
	} else if (pmp_floor_drop_timeout(now, f->confirm_since, 0, false,
					  PMP_FLOOR_CONFIRM_MS)) {
		f->confirm_drop = false;
		f->drop_unconfirmed++;
		/* Floor 0 is already published; nothing further is written. */
		f->faulted = true;
		pmp_floor_fw_enable(f, false);
		f->why = "release unconfirmed: DVFS-STATE did not change after floor 0";
		dev_warn(f->dev, "memory floor fault: %s (%#llx/%#llx/%#llx/%#llx); governor stopped\n",
			 f->why, f->resp[0], f->resp[1], f->resp[2], f->resp[3]);
	}
}

static void pmp_floor_prime(struct pmp_floor *f)
{
	pmp_floor_fw_enable(f, f->admitted && f->enabled && !f->faulted &&
			    !f->suspended && !f->stopped);
	f->gpu_pct = 0;
	f->primed = false;
	f->gov.streak = 0;
}

static void pmp_floor_sample_cpus(struct pmp_floor *f, u64 period,
				  unsigned int *cpct, unsigned int *csum)
{
	unsigned int cpu;

	memset(f->cluster_sum, 0, nr_cpu_ids * sizeof(*f->cluster_sum));
	/* Sleepable worker only; exclude hotplug while reading idle counters.
	 * A policy reference keeps related_cpus alive even if it is unpublished
	 * during this sample. No policy pointer escapes the mask lookup.
	 */
	cpus_read_lock();
	for_each_possible_cpu(cpu)
		if (!cpu_online(cpu))
			f->cpu_wall[cpu] = 0;
	for_each_online_cpu(cpu) {
		u64 wall, idle = get_cpu_idle_time_us(cpu, NULL);

		/* Match CPUFreq io_busy=0 accounting without requiring CPU_FREQ. */
		idle += get_cpu_iowait_time_us(cpu, &wall);

		/* A CPU unseen for many periods (hotplug, long delay) is skipped once. */
		if (f->primed && f->cpu_wall[cpu] && wall > f->cpu_wall[cpu] &&
		    (wall - f->cpu_wall[cpu]) * NSEC_PER_USEC <= 10 * period) {
			unsigned int pct = pmp_floor_cpu_pct(f->cpu_idle[cpu], f->cpu_wall[cpu],
							     idle, wall);
			struct cpufreq_policy *pol = cpufreq_cpu_get(cpu);
			/* A cluster is a cpufreq policy; without one, all CPUs are one. */
			unsigned int key = pol ? cpumask_first(pol->related_cpus) : 0;

			if (pol)
				cpufreq_cpu_put(pol);

			*cpct = max(*cpct, pct);
			if (key < nr_cpu_ids) {
				f->cluster_sum[key] += pct;
				*csum = max(*csum, f->cluster_sum[key]);
			}
		}
		f->cpu_idle[cpu] = idle;
		f->cpu_wall[cpu] = wall;
	}
	cpus_read_unlock();
}

static void pmp_floor_sample(struct pmp_floor *f)
{
	u64 now = ktime_get_ns(), gpu, period = (u64)PMP_FLOOR_SAMPLE_MS * NSEC_PER_MSEC;
	unsigned int cpct = 0, csum = 0, fw_pct;
	enum pmp_floor_action act;

	f->samples++;
	pmp_floor_sample_cpus(f, period, &cpct, &csum);
	gpu = pmp_floor_gpu_busy_ns(f, now, NULL, &fw_pct, NULL);
	f->cpu_pct = cpct;
	f->cpu_sum = csum;
	f->gpu_pct = f->primed ? pmp_floor_busy_pct(gpu - f->gpu_prev, now - f->last_ns) : 0;
	f->gpu_pct = max(f->gpu_pct, fw_pct);
	f->gpu_prev = gpu;
	f->last_ns = now;
	f->reason = (f->primed && pmp_floor_cpu_demand(&f->cfg, cpct, csum)) |
		    (f->primed && f->gpu_pct >= f->cfg.gpu_busy_pct) << 1;
	f->primed = true;

	pmp_floor_check(f, now);
	if (f->faulted)
		return;
	act = pmp_floor_gov_step(&f->gov, &f->cfg, now, f->reason);
	if (act == PMP_FLOOR_RAISE) {
		pmp_floor_raise(f, now);
	} else if (act == PMP_FLOOR_DROP) {
		/* The governor already left the raised state; account it here. */
		f->gov.raised = true;
		pmp_floor_release(f, now, "idle");
	}
}

static void pmp_floor_run(struct pmp_floor *f)
{
	mutex_lock(&f->lock);
	if (!f->stopped && !f->suspended && !f->faulted && f->enabled &&
	    apple_sleep_pmp_sram_ok()) {
		/* Timed and deferrable workers can expire together. Count the period once. */
		if (!f->primed || time_after_eq(jiffies, f->next_sample)) {
			f->next_sample = jiffies + msecs_to_jiffies(PMP_FLOOR_SAMPLE_MS);
			pmp_floor_sample(f);
		}
		pmp_floor_queue(f);
	}
	mutex_unlock(&f->lock);
}

static void pmp_floor_work(struct work_struct *work)
{
	pmp_floor_run(container_of(to_delayed_work(work), struct pmp_floor, work));
}

static void pmp_floor_idle_work(struct work_struct *work)
{
	struct pmp_floor_idle *i = container_of(to_delayed_work(work), struct pmp_floor_idle, work);

	pmp_floor_run(i->f);
}

/*
 * Validate this boot's tables and registers. For ordered multi-client floors,
 * also derive any PS-grouped CPU-client bits from
 * apple,tunable-soc-device-ps-group so pmp_floor_claim_ps() can assert
 * unacknowledged clusters; otherwise make the single request read.
 */
static int pmp_floor_admit(struct pmp_floor *f)
{
	struct apple_pmp_report *rep = f->rep;
	struct resource *res;
	const u8 *dev, *rng, *psg;
	int dlen = 0, rlen = 0, plen = 0;
	u64 status;

	lockdep_assert_held(&f->lock);
	dev = of_get_property(f->pmp, "apple,tunable-soc-device", &dlen);
	rng = of_get_property(f->pmp, "apple,tunable-ptd-range", &rlen);
	f->why = pmp_floor_tables_check_ordered(dev, dlen > 0 ? dlen : 0, rng, rlen > 0 ? rlen : 0,
						&f->layout, rep->offsets->floor_ordered_slots);
	if (f->why)
		return -EINVAL;
	if (f->all && rep->offsets->floor_ordered_slots) {
		psg = of_get_property(f->pmp, "apple,tunable-soc-device-ps-group", &plen);
		if (psg) {
			if (plen != sizeof(u64)) {
				f->why = "soc-device-ps-group table";
				return -EINVAL;
			}
			f->ps_mask = pmp_floor_cpu_ps_mask(dev, dlen, get_unaligned_le64(psg));
		}
	}
	res = platform_get_resource(to_platform_device(f->dev), IORESOURCE_MEM, 0);
	if (!res || resource_size(res) < pmp_floor_layout_end(&f->layout)) {
		f->why = "report resource too small";
		return -EINVAL;
	}
	if (!apple_pmp_report_fw_valid(rep))
		return -EAGAIN;
	status = readq(rep->base + rep->offsets->status);
	if (!apple_pmp_report_fw_valid(rep))
		return -EAGAIN;
	if (status != PMP_REPORT_READY) {
		f->why = "PMP status not READY";
		return -EIO;
	}
	f->update = rep->base + pmp_floor_req_update(&f->layout);
	f->state = rep->base + pmp_floor_state_read(&f->layout, 0);
	pmp_floor_read_state(f);
	if (!apple_pmp_report_fw_valid(rep))
		return -EAGAIN;
	if (f->all) {
		unsigned int i;

		/* The global DVFS state is up before any device floor; retried until it is. */
		if (!f->resp[0])
			return -EAGAIN;
		f->others = 0;
		for (i = 0; i < f->layout.clients; i++)
			if (i != PMP_FLOOR_PACC0)
				f->other[f->others++] = rep->base +
					PMP_FLOOR_UPDATE(f->layout.cpu_first + i);
		f->initial = 0;
		f->word = 0;
		return 0;
	}
	/* The one read of the request entry, before any write. */
	f->initial = readq(rep->base + pmp_floor_req_read(&f->layout));
	if (!apple_pmp_report_fw_valid(rep))
		return -EAGAIN;
	f->word = f->initial;
	if (!pmp_floor_initial_ok(f->initial)) {
		f->why = "PACC0 request held by another producer";
		return -EBUSY;
	}
	return 0;
}

static int pmp_floor_claim_ps(struct pmp_floor *f);
static void pmp_floor_unclaim_ps(struct pmp_floor *f);

static void pmp_floor_start_work(struct work_struct *work)
{
	struct pmp_floor *f = container_of(to_delayed_work(work), struct pmp_floor, start_work);
	u64 status;
	int ret;

	mutex_lock(&f->lock);
	if (f->stopped || f->suspended)
		goto out;
	status = apple_pmp_report_fw_valid(f->rep) ?
		 readq(f->rep->base + f->rep->offsets->status) : 0;
	if (!apple_pmp_report_fw_valid(f->rep))
		status = 0;
	ret = status == PMP_REPORT_READY ? pmp_floor_admit(f) : -EAGAIN;
	if (!ret) {
		ret = pmp_floor_claim_ps(f);
		if (!ret && !apple_pmp_report_fw_valid(f->rep)) {
			pmp_floor_unclaim_ps(f);
			status = 0;
			ret = -EAGAIN;
		} else if (ret) {
			dev_warn(f->dev, "memory floor refused: %s (%d)\n", f->why, ret);
			goto out;
		}
	}
	if (ret == -EAGAIN) {
		if (!apple_pmp_report_fw_valid(f->rep))
			status = 0;
		if (++f->start_polls >= PMP_FLOOR_START_POLLS) {
			f->why = status == PMP_REPORT_READY ? "DVFS-STATE not ready" :
				 "PMP never reported READY";
			dev_warn(f->dev, "memory floor refused: %s (status %#llx)\n",
				 f->why, status);
		} else {
			queue_delayed_work(system_freezable_power_efficient_wq, &f->start_work, HZ);
		}
		goto out;
	}
	if (ret) {
		dev_warn(f->dev, "memory floor refused: %s (%d); nothing written\n", f->why, ret);
		goto out;
	}
	f->admitted = true;
	f->why = NULL;
	WRITE_ONCE(f->enabled, true);
	dev_info(f->dev, "memory floor owner admitted: PACC0 update +%#llx, %s %u, initial %#llx, DVFS-STATE %#llx/%#llx/%#llx/%#llx; governor %#llx cpu>=%u%% gpu>=%u%% x%u hold %u ms\n",
		 pmp_floor_req_update(&f->layout),
		 f->all ? "CPU clients" : "client", f->all ? f->layout.clients : 1,
		 f->initial, f->resp[0], f->resp[1], f->resp[2], f->resp[3], f->on,
		 f->cfg.cpu_busy_pct, f->cfg.gpu_busy_pct, f->cfg.raise_samples, f->cfg.hold_ms);
	pmp_floor_prime(f);
	pmp_floor_queue(f);
out:
	mutex_unlock(&f->lock);
}

/*
 * pmp_floor_queue() arms the CPUs online when it runs; a CPU that comes online
 * later would have no sampler until some other CPU samples, so a burst that
 * only it runs could go unseen. Arm it as it comes up. This runs on the
 * incoming CPU with CPU hotplug held, so it must not take f->lock (sampling
 * takes the hotplug lock under it): the sampler re-checks every state under
 * f->lock, and a run while the floor is raised only samples once.
 */
static int pmp_floor_cpu_online(unsigned int cpu, struct hlist_node *node)
{
	struct pmp_floor *f = hlist_entry_safe(node, struct pmp_floor, hp_node);

	if (READ_ONCE(f->enabled) && !READ_ONCE(f->stopped) && !READ_ONCE(f->suspended))
		queue_delayed_work_on(cpu, system_freezable_power_efficient_wq,
				      &per_cpu_ptr(f->idle, cpu)->work,
				      msecs_to_jiffies(PMP_FLOOR_SAMPLE_MS));
	return 0;
}

/*
 * Drop the outgoing CPU's sampler, so its timer is not migrated to another
 * CPU. Not the _sync variant: a sampler running now may be waiting for CPU
 * hotplug in pmp_floor_queue(), which then re-arms online CPUs only.
 */
static int pmp_floor_cpu_offline(unsigned int cpu, struct hlist_node *node)
{
	struct pmp_floor *f = hlist_entry_safe(node, struct pmp_floor, hp_node);

	cancel_delayed_work(&per_cpu_ptr(f->idle, cpu)->work);
	return 0;
}

/* Stop the hotplug callbacks; after this none runs or arms a sampler. Idempotent. */
static void pmp_floor_hp_remove(struct pmp_floor *f)
{
	int state = xchg(&f->hp_state, -1);

	if (state < 0)
		return;
	cpuhp_state_remove_instance_nocalls(state, &f->hp_node);
	cpuhp_remove_multi_state(state);
}

static void pmp_floor_hp_remove_action(void *data)
{
	pmp_floor_hp_remove(data);
}

static void pmp_floor_cancel(struct pmp_floor *f)
{
	unsigned int cpu;

	cancel_delayed_work_sync(&f->start_work);
	cancel_delayed_work_sync(&f->work);
	for_each_possible_cpu(cpu)
		cancel_delayed_work_sync(&per_cpu_ptr(f->idle, cpu)->work);
}

/* Stop for good (remove, reboot, shutdown): floor 0, no further sampling. */
static void pmp_floor_stop(struct pmp_floor *f, const char *why)
{
	unsigned long flags;

	spin_lock_irqsave(&pmp_floor_gpu.lock, flags);
	if (pmp_floor_gpu.wake == f)
		pmp_floor_gpu.wake = NULL;
	spin_unlock_irqrestore(&pmp_floor_gpu.lock, flags);
	mutex_lock(&f->lock);
	if (!f->stopped) {
		WRITE_ONCE(f->stopped, true);
		if (f->admitted)
			pmp_floor_release(f, ktime_get_ns(), why);
		/*
		 * Only withdraw claimed CPU-client PS requests on driver
		 * remove: during reboot or shutdown CPUs keep executing on
		 * these clusters until hardware reset.
		 */
		if (!strcmp(why, "remove") && f->ps_claimed)
			pmp_floor_unclaim_ps(f);
	}
	mutex_unlock(&f->lock);
	/* No new sampler from a CPU coming online, then drain them all. */
	pmp_floor_hp_remove(f);
	pmp_floor_cancel(f);
}

static void pmp_floor_remove(void *data)
{
	pmp_floor_stop(data, "remove");
}

static int pmp_floor_reboot(struct notifier_block *nb, unsigned long action, void *data)
{
	pmp_floor_stop(container_of(nb, struct pmp_floor, reboot_nb), "reboot");
	return NOTIFY_DONE;
}

static struct pmp_floor *pmp_floor_of(struct device *dev)
{
	struct apple_pmp_report *rep = dev_get_drvdata(dev);

	return rep->floor;
}

/* On/off for A/B measurements; the levels and policy come from the DT and the code. */
static ssize_t enable_show(struct device *dev, struct device_attribute *a, char *buf)
{
	struct pmp_floor *f = pmp_floor_of(dev);

	return sysfs_emit(buf, "%u\n", READ_ONCE(f->enabled));
}

static ssize_t enable_store(struct device *dev, struct device_attribute *a,
			    const char *buf, size_t count)
{
	struct pmp_floor *f = pmp_floor_of(dev);
	bool on;
	int ret = kstrtobool(buf, &on);

	if (ret)
		return ret;
	mutex_lock(&f->lock);
	if (!f->admitted || f->faulted || f->stopped) {
		ret = -EPERM;
	} else if (on != f->enabled) {
		WRITE_ONCE(f->enabled, on);
		if (on) {
			pmp_floor_prime(f);
			pmp_floor_queue(f);
		} else {
			pmp_floor_fw_enable(f, false);
			pmp_floor_release(f, ktime_get_ns(), "disabled");
		}
	}
	mutex_unlock(&f->lock);
	return ret ? ret : count;
}
static DEVICE_ATTR_RW(enable);

static ssize_t status_show(struct device *dev, struct device_attribute *a, char *buf)
{
	struct pmp_floor *f = pmp_floor_of(dev);
	u64 now = ktime_get_ns(), edges, fw_busy, gpu;
	u64 held;
	int n;

	gpu = pmp_floor_gpu_busy_ns(f, now, &edges, NULL, &fw_busy);
	gpu += fw_busy;
	mutex_lock(&f->lock);
	now = ktime_get_ns();
	if (f->admitted && !f->stopped)
		pmp_floor_read_state(f);
	held = f->held_ns + (f->gov.raised ? now - f->raised_at : 0);
	n = sysfs_emit(buf,
		       "admitted=%u enabled=%u faulted=%u stopped=%u suspended=%u why=%s\n"
		       "raised=%u on=%#llx word=%#llx initial=%#llx writes=%llu all=%u clients=%u confirm=%u\n"
		       "ps_mask=%#llx ps_claimed=%#llx ps_reclaimed=%llu\n"
		       "dvfs_state=%#llx/%#llx/%#llx/%#llx\n"
		       "raises=%llu drops=%llu rate_limited=%llu superseded=%llu\n"
		       "raise_confirmed=%llu raise_unconfirmed=%llu drop_confirmed=%llu drop_unconfirmed=%llu last_confirm_us=%llu\n"
		       "held_ms_total=%llu held_ms_current=%llu last_raise_reason=%u\n"
		       "samples=%llu cpu_pct=%u cpu_sum=%u gpu_pct=%u reason=%u gpu_busy_ms=%llu gpu_edges=%llu\n",
		       f->admitted, f->enabled, f->faulted, f->stopped, f->suspended, f->why ?: "-",
		       f->gov.raised, f->on, f->word, f->initial, f->writes,
		       f->all, f->all ? f->layout.clients : 1, f->confirm,
		       f->ps_mask, f->ps_claimed, f->ps_reclaimed,
		       f->resp[0], f->resp[1], f->resp[2], f->resp[3],
		       f->raises, f->drops, f->gov.rate_limited, f->superseded,
		       f->raise_ok, f->raise_unconfirmed, f->drop_ok, f->drop_unconfirmed,
		       f->last_confirm_us,
		       div_u64(held, NSEC_PER_MSEC),
		       f->gov.raised ? div_u64(now - f->raised_at, NSEC_PER_MSEC) : 0,
		       f->raise_reason,
		f->samples, f->cpu_pct, f->cpu_sum, f->gpu_pct, f->reason,
		div_u64(gpu, NSEC_PER_MSEC), edges);
	mutex_unlock(&f->lock);
	return n;
}
static DEVICE_ATTR_RO(status);

static struct attribute *pmp_floor_attrs[] = {
	&dev_attr_enable.attr, &dev_attr_status.attr, NULL,
};

static const struct attribute_group pmp_floor_group = {
	.name = "cpu_memory_floor",
	.attrs = pmp_floor_attrs,
};

static void apple_pmp_put_node(void *node)
{
	of_node_put(node);
}

/*
 * The PMP whose tables describe this report: the report's apple,pmp-tables
 * or apple,pmp, or else the one available PMP whose apple,pmp-report names
 * the report.
 */
static struct device_node *pmp_floor_find_pmp(struct device_node *report)
{
	struct device_node *pmp, *link, *found;

	found = of_parse_phandle(report, "apple,pmp-tables", 0);
	if (!found)
		found = of_parse_phandle(report, "apple,pmp", 0);
	if (found)
		return found;
	for_each_node_with_property(pmp, "apple,pmp-report") {
		link = of_parse_phandle(pmp, "apple,pmp-report", 0);
		of_node_put(link);
		if (link != report || !of_device_is_available(pmp))
			continue;
		if (found) {
			of_node_put(found);
			of_node_put(pmp);
			return ERR_PTR(-EINVAL);
		}
		found = of_node_get(pmp);
	}
	return found;
}

/*
 * Probe-time setup, for a report whose DT asks for the floor
 * (apple,cpu-memory-floor). The report driver data stays the report; the
 * attribute group reads the floor through the report's floor pointer.
 */
static int pmp_floor_probe(struct apple_pmp_report *rep)
{
	struct device *dev = rep->dev;
	struct pmp_floor *f;
	struct device_node *pmp;
	u32 cells[PMP_FLOOR_CELLS_MAX];
	unsigned long flags;
	unsigned int cpu;
	int n, ret;
	u64 on;

	if (!of_property_present(dev->of_node, "apple,cpu-memory-floor")) {
		dev_warn_once(dev,
			      "DT missing apple,cpu-memory-floor; CPU memory floor disabled\n");
		return 0;
	}
	/* A bad floor description costs the floor only, never the report. */
	n = of_property_count_u32_elems(dev->of_node, "apple,cpu-memory-floor");
	if (n <= 0 || n > ARRAY_SIZE(cells) ||
	    of_property_read_u32_array(dev->of_node, "apple,cpu-memory-floor", cells, n) ||
	    !pmp_floor_word_of(cells, n, &on)) {
		dev_err(dev, "invalid apple,cpu-memory-floor; no memory floor\n");
		return 0;
	}
	pmp = pmp_floor_find_pmp(dev->of_node);
	if (IS_ERR_OR_NULL(pmp)) {
		dev_err(dev, "memory floor: no unique PMP for the report; no memory floor\n");
		return 0;
	}
	ret = devm_add_action_or_reset(dev, apple_pmp_put_node, pmp);
	if (ret)
		return ret;
	f = devm_kzalloc(dev, sizeof(*f), GFP_KERNEL);
	if (!f)
		return -ENOMEM;
	f->pmp = pmp;
	f->cpu_idle = devm_kcalloc(dev, nr_cpu_ids, sizeof(u64), GFP_KERNEL);
	f->cpu_wall = devm_kcalloc(dev, nr_cpu_ids, sizeof(u64), GFP_KERNEL);
	f->cluster_sum = devm_kcalloc(dev, nr_cpu_ids, sizeof(unsigned int), GFP_KERNEL);
	if (!f->cpu_idle || !f->cpu_wall || !f->cluster_sum)
		return -ENOMEM;
	f->rep = rep;
	f->dev = dev;
	mutex_init(&f->lock);
	ratelimit_state_init(&f->rs, 10 * HZ, 20);
	ratelimit_set_flags(&f->rs, RATELIMIT_MSG_ON_RELEASE);
	INIT_DELAYED_WORK(&f->start_work, pmp_floor_start_work);
	INIT_DELAYED_WORK(&f->work, pmp_floor_work);
	f->idle = devm_alloc_percpu(dev, struct pmp_floor_idle);
	if (!f->idle)
		return -ENOMEM;
	for_each_possible_cpu(cpu) {
		struct pmp_floor_idle *i = per_cpu_ptr(f->idle, cpu);

		INIT_DEFERRABLE_WORK(&i->work, pmp_floor_idle_work);
		i->f = f;
	}
	ret = cpuhp_setup_state_multi(CPUHP_AP_ONLINE_DYN, "soc/apple/pmp-floor:online",
				      pmp_floor_cpu_online, pmp_floor_cpu_offline);
	if (ret < 0) {
		dev_err(dev, "memory floor: no CPU hotplug state (%d); no memory floor\n", ret);
		return 0;
	}
	f->hp_state = ret;
	ret = cpuhp_state_add_instance_nocalls(f->hp_state, &f->hp_node);
	if (ret) {
		cpuhp_remove_multi_state(f->hp_state);
		dev_err(dev, "memory floor: CPU hotplug instance (%d); no memory floor\n", ret);
		return 0;
	}
	ret = devm_add_action_or_reset(dev, pmp_floor_hp_remove_action, f);
	if (ret)
		return ret;
	f->on = on;
	f->all = rep->offsets->floor_all_clients;
	f->confirm = rep->offsets->floor_confirm;
	f->cfg.cpu_busy_pct = PMP_FLOOR_CPU_BUSY_PCT;
	f->cfg.cpu_sum_pct = PMP_FLOOR_CPU_SUM_PCT;
	f->cfg.gpu_busy_pct = PMP_FLOOR_GPU_BUSY_PCT;
	f->cfg.raise_samples = PMP_FLOOR_RAISE_SAMPLES;
	f->cfg.hold_ms = PMP_FLOOR_HOLD_MS;
	f->cfg.min_interval_ms = PMP_FLOOR_MIN_INTERVAL_MS;
	rep->floor = f;

	/* Removal order (reverse): stop the governor before the group goes. */
	ret = devm_device_add_group(dev, &pmp_floor_group);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, pmp_floor_remove, f);
	if (ret)
		return ret;
	f->reboot_nb.notifier_call = pmp_floor_reboot;
	/* Before device shutdown: the PMP is still running then. */
	f->reboot_nb.priority = INT_MAX;
	ret = devm_register_reboot_notifier(dev, &f->reboot_nb);
	if (ret)
		return ret;
	spin_lock_irqsave(&pmp_floor_gpu.lock, flags);
	pmp_floor_gpu.wake = f;
	spin_unlock_irqrestore(&pmp_floor_gpu.lock, flags);
	queue_delayed_work(system_freezable_power_efficient_wq, &f->start_work, 0);
	dev_info(dev, "memory floor %#llx: waiting for the PMP before admission\n", f->on);
	return 0;
}

static int pmp_floor_claim_ps(struct pmp_floor *f)
{
	struct apple_pmp_report *rep = f->rep;
	u64 busy;
	unsigned int id;
	int ret;

	if (!f->ps_mask)
		return 0;
	/* A pending request belongs to its original caller, even before ACK. */
	busy = readq(rep->base + rep->offsets->actual) |
	       readq(rep->base + rep->offsets->tgt_read);
	for (id = 0; id < 64; id++) {
		if (!(f->ps_mask & BIT_ULL(id)) || (busy & BIT_ULL(id)))
			continue;
		/* A failed ACK can leave the request and its shadow asserted. */
		f->ps_claimed |= BIT_ULL(id);
		ret = apple_pmp_report_set_state(rep, id, true, false);
		if (ret) {
			pmp_floor_unclaim_ps(f);
			f->why = "CPU client power request refused";
			return ret;
		}
	}
	return 0;
}

/*
 * After a system sleep: assert again the claimed CPU-client PS requests the
 * PMP no longer has. A deep sleep can clear SOC-DEV-PS-REQ; the report's wake
 * replays its request shadow, which holds these bits, so this normally finds
 * none. ps_reclaimed counts the ones it did.
 */
static void pmp_floor_reclaim_ps(struct pmp_floor *f)
{
	struct apple_pmp_report *rep = f->rep;
	unsigned int id;
	u64 lost;
	int ret;

	lockdep_assert_held(&f->lock);
	if (!f->ps_claimed || !apple_pmp_report_fw_valid(rep))
		return;
	lost = f->ps_claimed & ~readq(rep->base + rep->offsets->tgt_read);
	for (id = 0; id < 64; id++) {
		if (!(lost & BIT_ULL(id)))
			continue;
		f->ps_reclaimed++;
		ret = apple_pmp_report_set_state(rep, id, true, false);
		if (ret)
			dev_warn(f->dev, "memory floor: PS request %u not acknowledged after resume (%d)\n",
				 id, ret);
	}
}

static void pmp_floor_unclaim_ps(struct pmp_floor *f)
{
	unsigned int id;
	int ret;

	for (id = 0; id < 64; id++) {
		if (!(f->ps_claimed & BIT_ULL(id)))
			continue;
		ret = apple_pmp_report_set_state(f->rep, id, false, true);
		if (ret)
			dev_dbg(f->dev, "memory floor: failed to withdraw PS bit %u (%d)\n",
				id, ret);
	}
	f->ps_claimed = 0;
}
