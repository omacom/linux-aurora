// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * T8132 CPU/GPU thermal policy using read-only samples from the PMP owner.
 * The policy and thresholds are carried from the existing M4 implementation;
 * these are Linux operating limits, not inferred Apple hardware safety limits.
 * Guards are installed before cpufreq relinquishes its unmanaged ceiling.
 */

#include <linux/cpu.h>
#include <linux/cpu_cooling.h>
#include <linux/cpufreq.h>
#include <linux/cpumask.h>
#include <linux/hwmon.h>
#include <linux/hrtimer.h>
#include <linux/jiffies.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/mfd/macsmc.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/percpu.h>
#include <linux/platform_device.h>
#include <linux/pm_qos.h>
#include <linux/soc/apple/cpufreq-thermal.h>
#include <linux/soc/apple/pmp-temps.h>
#include <linux/soc/apple/pmp-telemetry.h>
#include <linux/soc/apple/pmp-cooling.h>
#include <linux/soc/apple/pmp-power-policy.h>
#include <linux/soc/apple/t8132.h>
#include <linux/spinlock.h>
#include <linux/suspend.h>
#include <linux/thermal.h>
#include <linux/workqueue.h>

#include "apple-pmp-confirm.h"
#include "apple-pmp-hold.h"

/* Fast raw protection and ordinary governor regulation have separate clocks.
 * No sysfs read advances either controller. Thresholds remain a development
 * policy, not an inference of Apple's limits from macOS temperature peaks.
 */
#define APPLE_PMP_HYST_MC		2000
#define APPLE_PMP_POLL_MS		5
/* Inside the cooling slope window (50-250 ms); used while cool and idle. */
#define APPLE_PMP_SLOW_POLL_MS		100
#define APPLE_PMP_GOVERNOR_NS	100000000ULL
#define APPLE_PMP_POWER_POLL_MS		500

struct apple_pmp_cluster {
	struct cpufreq_policy *policy;
	struct thermal_cooling_device *cdev;
	struct freq_qos_request guard;
};

static struct {
	const struct apple_pmp_sensor_data *sensors;
	struct thermal_zone_device *zone;
	struct apple_pmp_cluster clusters[2];
	struct mutex lock; /* Serializes sensor reads, mode changes and guard updates. */
	struct mutex lifecycle_lock; /* Serializes setup, cleanup, prepare and complete. */
	spinlock_t poll_lock; /* Serializes poll_armed, fast_timer_armed and scheduling. */
	struct workqueue_struct *poll_wq;
	struct apple_pmp_cooling cooling;
	struct apple_pmp_power_policy power;
	struct delayed_work setup_work;
	struct delayed_work power_work;
	struct device *power_hwmon;
	unsigned int rail_mw[3];
	u64 validated_smc_gen;
	int power_error;
	u64 gpu_epoch;
	bool gpu_published;
	bool power_polling;
	unsigned int guard_level;
	bool enabled;
	long cached_mc;
	int cached_error;
	/* Gated-sensor hold state, CPU idle tracker, and zone-notify state. */
	struct apple_pmp_gated_hold hold;
	struct apple_pmp_idle_tracker idle;
	struct apple_pmp_zone_notify zone_notify;
	bool fault_disabled;
	/* The task whose zone temperature read last failed, see apple_pmp_fault_disable(). */
	const void *failed_reader;
	unsigned long long sample_count, governor_count;
	struct apple_pmp_confirmation critical;
	bool shutdown_requested;
	struct hrtimer poll_timer;
	struct delayed_work poll_work;
	bool polling;
	bool poll_armed;
	bool fast_timer_armed;
	bool fast_poll;
	bool owner; /* apple-soc-cpufreq's unmanaged cap is released */
	bool critical_dumped;
	bool ready;
	bool sleep_paused;
	u64 sleep_paused_ns;
} pmp_thermal = {
	.lock = __MUTEX_INITIALIZER(pmp_thermal.lock),
	.lifecycle_lock = __MUTEX_INITIALIZER(pmp_thermal.lifecycle_lock),
	.poll_lock = __SPIN_LOCK_UNLOCKED(pmp_thermal.poll_lock),
};

/* Read-only cadence diagnostics: reading temperatures must not advance these. */
module_param_named(sample_count, pmp_thermal.sample_count, ullong, 0444);
module_param_named(governor_count, pmp_thermal.governor_count, ullong, 0444);
module_param_named(ready, pmp_thermal.ready, bool, 0444);

static int apple_pmp_power_status(char *buffer, const struct kernel_param *kp)
{
	struct apple_pmp_power_policy *p = &pmp_thermal.power;

	guard(mutex)(&pmp_thermal.lock);
	return scnprintf(buffer, PAGE_SIZE,
		"ns=%llu p_mw=%u e_mw=%u gpu_mw=%u total_mw=%d sustainable_mw=%d allowed_mw=%d credit_mj=%lld filtered_mc=%d p_level=%u e_level=%u gpu_level=%u fault=%d error=%d budget=%d\n",
		p->last_ns, pmp_thermal.rail_mw[0], pmp_thermal.rail_mw[1],
		pmp_thermal.rail_mw[2], p->total_mw, p->sustainable_mw,
		p->allowed_mw, p->credit_mj, p->filtered_mc,
		p->level[0], p->level[1], p->level[2], p->fault, pmp_thermal.power_error,
		!p->unbudgeted);
}
static const struct kernel_param_ops apple_pmp_power_status_ops = {
	.get = apple_pmp_power_status,
};
module_param_cb(power_status, &apple_pmp_power_status_ops, NULL, 0400);

static const smc_key apple_pmp_power_keys[] = {
	SMC_KEY(PP0b), SMC_KEY(PPbb), SMC_KEY(PP1b),
};

static int apple_pmp_power_read_rails(unsigned int mw[3])
{
	struct device_node *np;
	struct platform_device *pdev;
	struct device *dev;
	struct apple_smc *smc;
	unsigned int i;
	int ret = -EPROBE_DEFER;

	np = of_find_compatible_node(NULL, NULL, "apple,t8132-smc");
	if (!np)
		return -ENODEV;
	pdev = of_find_device_by_node(np);
	of_node_put(np);
	if (!pdev)
		return -EPROBE_DEFER;
	dev = &pdev->dev;
	/* A device reference alone does not pin its driver's private data.
	 * Serialize every transaction with supplier unbind and fetch drvdata
	 * only while the bound supplier is locked. Do not cache the SMC pointer;
	 * validated_smc_gen records only the monotonic bind_gen whose key
	 * metadata has been verified.
	 */
	device_lock(dev);
	smc = dev_get_drvdata(dev);
	if (!dev->driver || !smc) {
		pmp_thermal.validated_smc_gen = 0;
		goto out;
	}
	if (!smc->bind_gen || smc->bind_gen != pmp_thermal.validated_smc_gen) {
		pmp_thermal.validated_smc_gen = 0;
		for (i = 0; i < ARRAY_SIZE(apple_pmp_power_keys); i++) {
			struct apple_smc_key_info info;

			ret = apple_smc_get_key_info(smc,
						     apple_pmp_power_keys[i],
						     &info);
			if (ret)
				goto out;
			if (info.size != 4 ||
			    info.type_code != _SMC_KEY("flt ") ||
			    !(info.flags & APPLE_SMC_READABLE)) {
				ret = -EINVAL;
				goto out;
			}
		}
		pmp_thermal.validated_smc_gen = smc->bind_gen;
	}
	for (i = 0; i < ARRAY_SIZE(apple_pmp_power_keys); i++) {
		__le32 bits;
		int bytes;

		bytes = apple_smc_read(smc, apple_pmp_power_keys[i], &bits,
				       sizeof(bits));
		if (bytes != sizeof(bits)) {
			pmp_thermal.validated_smc_gen = 0;
			ret = bytes < 0 ? bytes : -EIO;
			goto out;
		}
		if (!apple_pmp_power_decode(le32_to_cpu(bits), &mw[i])) {
			pmp_thermal.validated_smc_gen = 0;
			ret = -ERANGE;
			goto out;
		}
	}
	ret = 0;
out:
	device_unlock(dev);
	put_device(dev);
	return ret;
}

/* SMC transactions never run in the 5 ms raw-protection worker or while its
 * mutex is held. A stalled SMC read expires both CPU/GPU budgets independently.
 */
static void apple_pmp_power_work(struct work_struct *work)
{
	struct apple_pmp_power_policy *p = &pmp_thermal.power;
	unsigned int mw[3] = {}, active = BIT(0) | BIT(1);
	/* Tag the read before sleeping in SMC. A replacement consumer must wait
	 * for a read started in its own epoch, even if detach/attach was brief.
	 */
	u64 epoch = apple_pmp_gpu_epoch(pmp_thermal.sensors);
	bool dark = false, zero = false, held = false, start = false;
	u64 now;
	int ret;

	ret = apple_pmp_power_read_rails(mw);
	/* The running reader cannot read zero on both CPU rails. A firmware
	 * reset/all-zero image must not refill the energy bucket; an idle
	 * system may still draw well under 0.1 W on all three rails.
	 */
	if (!ret && !mw[0] && !mw[1]) {
		pmp_thermal.validated_smc_gen = 0;
		zero = true;
		ret = -ENODATA;
	}
	/* Clock under the lock: a raw sample published while the SMC reads ran
	 * must not make the unsigned age below wrap into a false -EAGAIN.
	 */
	mutex_lock(&pmp_thermal.lock);
	now = ktime_get_ns();
	/*
	 * Every sensor dark (-ENODATA) is not a telemetry fault: the clusters are
	 * powered down, the rails were read, and the thermal guard already holds
	 * the floor for that sample. Skip this budget sample instead of resetting
	 * every budget to full restriction, which then releases one step per
	 * second and keeps a CPU that just woke up near its minimum for tens of
	 * seconds. The GPU gets full protection for the dark sample instead.
	 * A dark span longer than APPLE_PMP_POWER_STALE_NS still fails closed:
	 * the guard and the GPU treat the budget as stale, and the first
	 * sample after the span takes the policy's gap path.
	 */
	if (!ret && pmp_thermal.enabled && pmp_thermal.cached_error == -ENODATA &&
	    now - pmp_thermal.cooling.last_ns <= 500000000ULL)
		dark = true;
	else if (!ret && (!pmp_thermal.enabled || pmp_thermal.cached_error ||
			  now - pmp_thermal.cooling.last_ns > 500000000ULL))
		ret = -EAGAIN;
	pmp_thermal.power_error = ret;
	if (!ret)
		memcpy(pmp_thermal.rail_mw, mw, sizeof(mw));
	if (pmp_thermal.gpu_epoch != epoch) {
		pmp_thermal.gpu_epoch = epoch;
		pmp_thermal.gpu_published = false;
		p->level[2] = 8;
	}
	if (epoch)
		active |= BIT(2);
	apple_pmp_power_set_active(p, active);
	if (dark) {
		/*
		 * Nothing else restricts the GPU's budget while the sensors are
		 * dark: a zero publication selects full protection, and the next
		 * real budget sample republishes its level at once. On fan-cooled
		 * boards there is no temperature-driven energy budget, so keep
		 * rail freshness and hwmon totals current while dark instead of
		 * turning a >2 s dark span into a fault clamp on wake.
		 */
		if (p->unbudgeted)
			apple_pmp_power_dark(p, now, mw);
		pmp_thermal.gpu_published = false;
		apple_pmp_gpu_publish(pmp_thermal.sensors, epoch, 8, 0);
	} else {
		bool pub;

		/*
		 * With a fresh valid die sample the guard is live, so a zero CPU
		 * rail image is a missing rail sample: apple_pmp_power_missing()
		 * holds it on unbudgeted boards for at most the gap window.
		 */
		if (zero && pmp_thermal.enabled && !pmp_thermal.cached_error &&
		    now - pmp_thermal.cooling.last_ns <= 500000000ULL) {
			start = !p->zero_ns;
			held = apple_pmp_power_missing(p, now);
		} else {
			apple_pmp_power_sample(p, now, mw, pmp_thermal.cached_mc, ret);
		}
		pub = (active & BIT(2)) && p->last_ns &&
		      (!held || pmp_thermal.gpu_published);
		pmp_thermal.gpu_published = pub;
		apple_pmp_gpu_publish(pmp_thermal.sensors, epoch,
				      pub ? p->level[2] : 8,
				      pub ? p->last_ns : 0);
	}
	pr_debug("apple-pmp-thermal: power ns=%llu mc=%ld p_mw=%u e_mw=%u gpu_mw=%u total_mw=%d sustainable_mw=%d allowed_mw=%d credit_mj=%lld p_level=%u e_level=%u gpu_level=%u error=%d\n",
		now, pmp_thermal.cached_mc, mw[0], mw[1], mw[2], p->total_mw,
		p->sustainable_mw, p->allowed_mw, p->credit_mj,
		p->level[0], p->level[1], p->level[2], ret);
	mutex_unlock(&pmp_thermal.lock);
	if (held && start)
		pr_info_ratelimited("apple-pmp-thermal: CPU rails read zero; holding the last power sample\n");
	else if (ret && !held)
		pr_warn_ratelimited("apple-pmp-thermal: power telemetry error %d, retaining minimum CPU/GPU ceilings\n",
				    ret);
	queue_delayed_work(system_dfl_wq, &pmp_thermal.power_work,
			   msecs_to_jiffies(APPLE_PMP_POWER_POLL_MS));
}

static umode_t apple_pmp_power_visible(const void *data,
		enum hwmon_sensor_types type, u32 attr, int channel)
{
	return type == hwmon_power && channel >= 0 && channel < 4 ? 0444 : 0;
}

static int apple_pmp_power_read(struct device *dev, enum hwmon_sensor_types type,
			       u32 attr, int channel, long *value)
{
	guard(mutex)(&pmp_thermal.lock);
	if (type != hwmon_power || attr != hwmon_power_input || channel < 0 || channel > 3)
		return -EINVAL;
	if (pmp_thermal.power.fault || pmp_thermal.power_error ||
	    ktime_get_ns() - pmp_thermal.power.last_ns > APPLE_PMP_POWER_STALE_NS)
		return -EAGAIN;
	*value = 1000L * (channel == 3 ? pmp_thermal.power.total_mw :
			  pmp_thermal.rail_mw[channel]);
	return 0;
}

static int apple_pmp_power_label(struct device *dev, enum hwmon_sensor_types type,
				u32 attr, int channel, const char **label)
{
	static const char * const labels[] = {
		"P CPU rail (PP0b)", "E CPU rail (PPbb)", "GPU rail (PP1b)",
		"CPU/GPU rail sum (budgeted)",
	};
	if (type != hwmon_power || channel < 0 || channel > 3)
		return -EINVAL;
	*label = channel == 3 && pmp_thermal.power.unbudgeted ?
		 "CPU/GPU rail sum" : labels[channel];
	return 0;
}
static const struct hwmon_ops apple_pmp_power_ops = {
	.is_visible = apple_pmp_power_visible, .read = apple_pmp_power_read,
	.read_string = apple_pmp_power_label,
};
static const struct hwmon_channel_info * const apple_pmp_power_info[] = {
	HWMON_CHANNEL_INFO(power, HWMON_P_INPUT | HWMON_P_LABEL,
		HWMON_P_INPUT | HWMON_P_LABEL, HWMON_P_INPUT | HWMON_P_LABEL,
		HWMON_P_INPUT | HWMON_P_LABEL), NULL,
};
static const struct hwmon_chip_info apple_pmp_power_chip = {
	.ops = &apple_pmp_power_ops, .info = apple_pmp_power_info,
};


/* Retain the actual samples used for the decision, including invalid or
 * unavailable channels, for the critical log. A later read could miss the spike.
 */
struct apple_pmp_snapshot {
	u64 started_ns;
	u64 finished_ns;
	long values[PMP_TEMP_CHANNELS];
	int errors[PMP_TEMP_CHANNELS];
};

static int apple_pmp_sample_all(struct apple_pmp_snapshot *snapshot,
				  long *value)
{
	bool found = false;
	int first_error = 0;
	unsigned int i;

	memset(snapshot, 0, sizeof(*snapshot));
	snapshot->started_ns = ktime_get_ns();
	for (i = 0; i < PMP_TEMP_CHANNELS; i++) {
		int ret = pmp_thermal.sensors->read(pmp_thermal.sensors->cookie, i,
						&snapshot->values[i]);

		snapshot->errors[i] = ret;
		if (ret) {
			if (ret != -ENODATA && !first_error)
				first_error = ret;
			continue;
		}
		if (!found || snapshot->values[i] > *value)
			*value = snapshot->values[i];
		found = true;
	}
	snapshot->finished_ns = ktime_get_ns();
	return first_error ?: (found ? 0 : -ENODATA);
}

/* Logged at most twice, from the poll worker, before the shutdown request. */
static void apple_pmp_critical_dump(const struct apple_pmp_snapshot *snapshot,
				    const char *reason, long value, int error)
{
	unsigned int i;

	pr_emerg("apple-pmp-thermal: %s hotspot_mc=%ld error=%d sample_start_ns=%llu sample_end_ns=%llu\n",
		 reason, value, error, snapshot->started_ns, snapshot->finished_ns);
	for (i = 0; i < PMP_TEMP_CHANNELS; i++)
		pr_emerg("apple-pmp-thermal: %s mc=%ld error=%d\n",
			 apple_pmp_temp_records[i].name, snapshot->values[i],
			 snapshot->errors[i]);
	for (i = 0; i < ARRAY_SIZE(pmp_thermal.clusters); i++) {
		struct cpufreq_policy *policy = pmp_thermal.clusters[i].policy;

		if (policy)
			pr_emerg("apple-pmp-thermal: cpu%u min_khz=%u max_khz=%u\n",
				 policy->cpu, policy->min, policy->max);
	}
}

/* Fail closed independently of the governor, including while the zone is off. */
static int apple_pmp_guard(unsigned int level)
{
	unsigned int i;
	int ret, err = 0;

	for (i = 0; i < ARRAY_SIZE(pmp_thermal.clusters); i++) {
		struct apple_pmp_cluster *c = &pmp_thermal.clusters[i];

		unsigned int low = c->policy->cpuinfo.min_freq;
		unsigned int high = c->policy->cpuinfo.max_freq;
		unsigned int power_level = pmp_thermal.power.level[i];
		unsigned int effective;

		if (!pmp_thermal.power.last_ns || ktime_get_ns() -
		    pmp_thermal.power.last_ns > APPLE_PMP_POWER_STALE_NS)
			power_level = 8;
		effective = max(level, power_level);

		/* QoS composes with user caps and governor cooling. Intermediate
		 * requests are rounded down to supported OPPs by cpufreq.
		 */
		ret = freq_qos_update_request(&c->guard, effective ?
			low + (high - low) * (8 - effective) / 8 :
			FREQ_QOS_MAX_DEFAULT_VALUE);
		if (ret < 0)
			err = ret;
	}
	if (!err)
		pmp_thermal.guard_level = level;
	return err;
}

static DEFINE_PER_CPU(struct apple_pmp_cpu_sample, apple_pmp_cpu_samples);

/*
 * Integrate per-CPU idle accounting over at least APPLE_PMP_IDLE_WINDOW_NS so
 * brief wakeups do not look like sustained load. Runs outside pmp_thermal.lock
 * on the serialized poll_work thread so cpus_read_lock() never nests with it.
 */
static bool apple_pmp_cpus_idle(u64 now)
{
	struct apple_pmp_idle_acc acc;
	unsigned int cpu;

	if (!apple_pmp_idle_window_due(&pmp_thermal.idle, now))
		return pmp_thermal.idle.cpus_idle;

	apple_pmp_idle_begin(&acc, pmp_thermal.idle.window_ns != 0);
	cpus_read_lock();
	for_each_possible_cpu(cpu) {
		u64 wall = 0, idle = 0;
		bool online = cpu_online(cpu);

		if (online)
			idle = get_cpu_idle_time(cpu, &wall, 0);
		apple_pmp_idle_add_cpu(&acc,
				       per_cpu_ptr(&apple_pmp_cpu_samples, cpu),
				       online, idle, wall);
	}
	cpus_read_unlock();

	return apple_pmp_idle_finish(&pmp_thermal.idle, &acc, now);
}

static int apple_pmp_sample(bool cpus_idle)
{
	struct apple_pmp_snapshot snapshot;
	struct apple_pmp_cooling *cooling = &pmp_thermal.cooling;
	long value = 0;
	bool was_confirmed, die_idle;
	unsigned int old_level, level, i;
	int old_reason, channel = -1, raw_ret, ret, guard_ret;
	u64 dark_ns;
	const char *reason;

	guard(mutex)(&pmp_thermal.lock);
	old_level = pmp_thermal.guard_level;
	old_reason = cooling->reason;
	raw_ret = apple_pmp_sample_all(&snapshot, &value);
	die_idle = apple_pmp_die_idle(cpus_idle, pmp_thermal.power_error,
				      pmp_thermal.rail_mw[2]);
	dark_ns = pmp_thermal.hold.dark_ns;
	ret = apple_pmp_gated_hold_sample(&pmp_thermal.hold,
					  snapshot.finished_ns, &value, raw_ret,
					  die_idle);
	was_confirmed = pmp_thermal.critical.confirmed;
	apple_pmp_confirmation_sample(&pmp_thermal.critical, value, ret,
				      snapshot.finished_ns);
	apple_pmp_cooling_sample(cooling, snapshot.finished_ns, value, ret);
	/* Capture governor demand before it releases a trip; the independent
	 * QoS envelope then restores CPU capacity gradually. Convert the cooling
	 * device's own state, not policy->max (which includes this guard).
	 */
	for (i = 0; i < ARRAY_SIZE(pmp_thermal.clusters); i++) {
		struct thermal_cooling_device *cdev = pmp_thermal.clusters[i].cdev;
		unsigned long state;
		int cdev_ret;

		if (!cdev || !cdev->max_state)
			continue;
		scoped_guard(cooling_dev, cdev)
			cdev_ret = cdev->ops->get_cur_state(cdev, &state);
		if (!cdev_ret)
			apple_pmp_cooling_observe(cooling, snapshot.finished_ns,
						  DIV_ROUND_UP(state * 8, cdev->max_state));
	}
	level = apple_pmp_cooling_level(cooling);
	WRITE_ONCE(pmp_thermal.fast_poll,
		   apple_pmp_poll_fast(cooling, value, ret, raw_ret, die_idle,
				       dark_ns, snapshot.finished_ns));
	/* Never release startup/fault protection with disabled or unbound cooling. */
	if (!pmp_thermal.enabled)
		level = 8;
	guard_ret = apple_pmp_guard(level);
	if (guard_ret)
		apple_pmp_guard(8);
	for (i = 0; i < PMP_TEMP_CHANNELS; i++)
		if (!snapshot.errors[i] && snapshot.values[i] == value) {
			channel = i;
			break;
		}
	switch (cooling->reason) {
	case 0:
		reason = "startup";
		break;
	case 1:
		reason = "sensor";
		break;
	case 2:
		reason = "measured-heat";
		break;
	case 3:
		reason = "prediction";
		break;
	case 5:
		reason = "recovery";
		break;
	default:
		reason = "governor";
		break;
	}
	if (old_level != pmp_thermal.guard_level || old_reason != cooling->reason)
		pr_debug_ratelimited("apple-pmp-thermal: decision ns=%llu mc=%ld channel=%d error=%d previous_mc=%ld dt_ns=%llu projected_mc=%ld reason=%s hard=%d prediction=%u level=%u qos_error=%d\n",
			snapshot.finished_ns, value, channel, ret, cooling->previous_mc,
			cooling->dt_ns, cooling->projected_mc, reason, cooling->hard,
			cooling->prediction, pmp_thermal.guard_level, guard_ret);
	pmp_thermal.cached_mc = value;
	pmp_thermal.cached_error = ret ?: guard_ret;
	if (ret) {
		pr_warn_ratelimited("apple-pmp-thermal: sensor error %d; CPU minimum caps retained\n",
				    ret);
		return ret;
	}
	ret = guard_ret;
	/* First real critical sample, before core poweroff. */
	if (value >= APPLE_PMP_CRITICAL_MC && !pmp_thermal.critical_dumped) {
		pmp_thermal.critical_dumped = true;
		apple_pmp_critical_dump(&snapshot, "critical-sample", value, 0);
	}
	if (!was_confirmed && pmp_thermal.critical.confirmed)
		apple_pmp_critical_dump(&snapshot, "critical-confirmed-third-sample", value, 0);
	return ret;
}

/* Thermal-core/sysfs reads observe the last raw sample without changing the
 * sample count, QoS guard, or governor cadence. The fast worker owns sampling.
 */
static int apple_pmp_get_temp(struct thermal_zone_device *zone, int *temp)
{
	guard(mutex)(&pmp_thermal.lock);
	if (!pmp_thermal.cooling.last_ns ||
	    ktime_get_ns() - pmp_thermal.cooling.last_ns > 500000000ULL)
		return -EAGAIN;
	if (pmp_thermal.cached_error) {
		pmp_thermal.failed_reader =
			apple_pmp_fault_reader(current, current->flags & PF_KTHREAD);
		return pmp_thermal.cached_error;
	}
	pmp_thermal.failed_reader = NULL;
	*temp = pmp_thermal.cached_mc;
	return 0;
}

/* The thermal core calls .critical only on upward crossings. The poll
 * worker also checks after every raw sample so sustained heat reaches sample 3.
 * Preserve the raw temperature and the normal thermal-core poweroff path.
 */
static void apple_pmp_critical(struct thermal_zone_device *zone)
{
	bool shutdown = false;

	mutex_lock(&pmp_thermal.lock);
	if (pmp_thermal.critical.confirmed && !pmp_thermal.shutdown_requested) {
		pmp_thermal.shutdown_requested = true;
		shutdown = true;
	}
	mutex_unlock(&pmp_thermal.lock);
	if (shutdown) {
		pr_emerg("apple-pmp-thermal: three >=120 C samples at least 5 ms apart; requesting shutdown\n");
		thermal_zone_device_critical(zone);
	}
}

static void apple_pmp_poll_ensure_fast(void)
{
	guard(spinlock_irqsave)(&pmp_thermal.poll_lock);
	if (!pmp_thermal.poll_armed || !READ_ONCE(pmp_thermal.fast_poll) ||
	    pmp_thermal.fast_timer_armed)
		return;
	cancel_delayed_work(&pmp_thermal.poll_work);
	pmp_thermal.fast_timer_armed = true;
	hrtimer_start(&pmp_thermal.poll_timer,
		      ms_to_ktime(APPLE_PMP_POLL_MS),
		      HRTIMER_MODE_REL);
}

static void apple_pmp_poll_reschedule(void)
{
	guard(spinlock_irqsave)(&pmp_thermal.poll_lock);
	if (!pmp_thermal.poll_armed || pmp_thermal.fast_timer_armed)
		return;
	if (READ_ONCE(pmp_thermal.fast_poll)) {
		pmp_thermal.fast_timer_armed = true;
		hrtimer_start(&pmp_thermal.poll_timer,
			      ms_to_ktime(APPLE_PMP_POLL_MS),
			      HRTIMER_MODE_REL);
		return;
	}
	queue_delayed_work(pmp_thermal.poll_wq, &pmp_thermal.poll_work,
			   msecs_to_jiffies(APPLE_PMP_SLOW_POLL_MS));
}

static void apple_pmp_poll_start(void)
{
	guard(spinlock_irqsave)(&pmp_thermal.poll_lock);
	pmp_thermal.poll_armed = true;
	pmp_thermal.fast_timer_armed = true;
	hrtimer_start(&pmp_thermal.poll_timer,
		      ms_to_ktime(APPLE_PMP_POLL_MS),
		      HRTIMER_MODE_REL);
}

static void apple_pmp_poll_stop(void)
{
	scoped_guard(spinlock_irqsave, &pmp_thermal.poll_lock)
		pmp_thermal.poll_armed = false;
	hrtimer_cancel(&pmp_thermal.poll_timer);
	scoped_guard(spinlock_irqsave, &pmp_thermal.poll_lock)
		pmp_thermal.fast_timer_armed = false;
	cancel_delayed_work_sync(&pmp_thermal.poll_work);
}

static void apple_pmp_poll_work(struct work_struct *work)
{
	bool cpus_idle = apple_pmp_cpus_idle(ktime_get_ns());
	enum apple_pmp_zone_action action;
	bool fault_disabled;
	int ret;

	ret = apple_pmp_sample(cpus_idle);
	pmp_thermal.sample_count++;
	apple_pmp_critical(pmp_thermal.zone);
	fault_disabled = READ_ONCE(pmp_thermal.fault_disabled);
	action = apple_pmp_zone_notify_step(&pmp_thermal.zone_notify,
					    ktime_get_ns(), ret,
					    fault_disabled,
					    APPLE_PMP_GOVERNOR_NS);
	if (action == APPLE_PMP_ZONE_REENABLE) {
		ret = thermal_zone_device_enable(pmp_thermal.zone);
		if (!ret)
			pr_info_ratelimited("apple-pmp-thermal: sensor sampling recovered; thermal zone re-enabled\n");
	} else if (action == APPLE_PMP_ZONE_UPDATE) {
		pmp_thermal.governor_count++;
		thermal_zone_device_update(pmp_thermal.zone,
					   THERMAL_EVENT_UNSPECIFIED);
	}
	apple_pmp_poll_reschedule();
}

static enum hrtimer_restart apple_pmp_poll_timer(struct hrtimer *timer)
{
	/* Sampling/QoS may sleep, so never perform either in timer context.
	 * One work item coalesces missed ticks; no burst of stale confirmations.
	 */
	guard(spinlock_irqsave)(&pmp_thermal.poll_lock);
	if (!pmp_thermal.poll_armed) {
		pmp_thermal.fast_timer_armed = false;
		return HRTIMER_NORESTART;
	}
	queue_delayed_work(pmp_thermal.poll_wq, &pmp_thermal.poll_work, 0);
	if (READ_ONCE(pmp_thermal.fast_poll)) {
		hrtimer_forward_now(timer, ms_to_ktime(APPLE_PMP_POLL_MS));
		pmp_thermal.fast_timer_armed = true;
		return HRTIMER_RESTART;
	}
	pmp_thermal.fast_timer_armed = false;
	return HRTIMER_NORESTART;
}

static int apple_pmp_change_mode(struct thermal_zone_device *zone,
				 enum thermal_device_mode mode)
{
	int ret;

	guard(mutex)(&pmp_thermal.lock);
	pmp_thermal.enabled = mode == THERMAL_DEVICE_ENABLED;
	if (mode == THERMAL_DEVICE_DISABLED)
		WRITE_ONCE(pmp_thermal.fault_disabled,
			   apple_pmp_fault_disable(pmp_thermal.failed_reader,
						   current,
						   pmp_thermal.cached_error));
	else
		WRITE_ONCE(pmp_thermal.fault_disabled, false);
	pmp_thermal.failed_reader = NULL;
	pmp_thermal.gpu_published = false;
	apple_pmp_gpu_publish(pmp_thermal.sensors, 0, 8, 0);
	apple_pmp_gated_hold_reset(&pmp_thermal.hold);
	apple_pmp_cooling_init(&pmp_thermal.cooling);
	WRITE_ONCE(pmp_thermal.fast_poll, true);
	ret = apple_pmp_guard(8);
	apple_pmp_poll_ensure_fast();
	return ret;
}

static bool apple_pmp_should_bind(struct thermal_zone_device *zone,
				  const struct thermal_trip *trip,
				  struct thermal_cooling_device *cdev,
				  struct cooling_spec *spec)
{
	unsigned int i;

	if (trip->type != THERMAL_TRIP_PASSIVE)
		return false;
	/* Match the actual PMP supplier, never an unrelated cooling-device name. */
	if (of_device_is_compatible(cdev->np, "apple,agx-t8132")) {
		struct device_node *np = of_parse_phandle(cdev->np, "apple,pmp", 0);
		bool match = np && np == pmp_thermal.sensors->dev->of_node;

		of_node_put(np);
		if (match) {
			spec->lower = 0;
			spec->upper = cdev->max_state;
			return true;
		}
	}

	for (i = 0; i < ARRAY_SIZE(pmp_thermal.clusters); i++) {
		struct apple_pmp_cluster *c = &pmp_thermal.clusters[i];

		if (cdev != c->cdev)
			continue;
		spec->lower = 0;
		spec->upper = cdev->max_state;
		return true;
	}
	return false;
}

static const struct thermal_zone_device_ops apple_pmp_thermal_ops = {
	.get_temp = apple_pmp_get_temp,
	.critical = apple_pmp_critical,
	.change_mode = apple_pmp_change_mode,
	.should_bind = apple_pmp_should_bind,
};

static const struct thermal_trip apple_pmp_trips[] = {
	{
		.temperature = APPLE_PMP_PASSIVE_MC,
		.hysteresis = APPLE_PMP_HYST_MC,
		.type = THERMAL_TRIP_PASSIVE,
	},
	{
		.temperature = APPLE_PMP_TARGET_MC,
		.hysteresis = 4000,
		.type = THERMAL_TRIP_PASSIVE,
	},
	{
		.temperature = APPLE_PMP_CRITICAL_MC,
		.type = THERMAL_TRIP_CRITICAL,
	},
};

static const struct thermal_zone_params apple_pmp_params = {
	.governor_name = "step_wise",
	.no_hwmon = true, /* Keep the existing six-channel hwmon ABI. */
};

static int apple_pmp_check_bindings(struct thermal_trip *trip, void *data)
{
	struct thermal_zone_device *zone = data;
	unsigned int i;

	if (trip->type != THERMAL_TRIP_PASSIVE)
		return 0;

	for (i = 0; i < ARRAY_SIZE(pmp_thermal.clusters); i++)
		if (!thermal_trip_is_bound_to_cdev(zone, trip, pmp_thermal.clusters[i].cdev))
			return -ENODEV;
	return 0;
}

/* Leaves every field reset, so a deferred setup can be attempted again. */
static void apple_pmp_thermal_cleanup(void)
{
	unsigned int i;

	apple_pmp_gpu_publish(pmp_thermal.sensors, 0, 8, 0);
	/* Restore the cpufreq cap before this policy's own guard goes away. */
	if (pmp_thermal.owner) {
		for (i = 0; i < ARRAY_SIZE(pmp_thermal.clusters); i++)
			apple_soc_cpufreq_set_thermal_owner(pmp_thermal.clusters[i].policy,
							    false);
		pmp_thermal.owner = false;
	}
	if (pmp_thermal.power_polling) {
		cancel_delayed_work_sync(&pmp_thermal.power_work);
		pmp_thermal.power_polling = false;
	}
	if (pmp_thermal.power_hwmon) {
		hwmon_device_unregister(pmp_thermal.power_hwmon);
		pmp_thermal.power_hwmon = NULL;
	}
	if (pmp_thermal.polling) {
		apple_pmp_poll_stop();
		pmp_thermal.polling = false;
	}
	if (pmp_thermal.poll_wq) {
		destroy_workqueue(pmp_thermal.poll_wq);
		pmp_thermal.poll_wq = NULL;
	}
	/* Drain the publisher before the final invalidation. */
	apple_pmp_gpu_publish(pmp_thermal.sensors, 0, 8, 0);
	if (pmp_thermal.zone) {
		thermal_zone_device_unregister(pmp_thermal.zone);
		pmp_thermal.zone = NULL;
	}
	for (i = 0; i < ARRAY_SIZE(pmp_thermal.clusters); i++) {
		struct apple_pmp_cluster *c = &pmp_thermal.clusters[i];

		cpufreq_cooling_unregister(c->cdev);
		c->cdev = NULL;
		if (freq_qos_request_active(&c->guard))
			freq_qos_remove_request(&c->guard);
		if (c->policy)
			cpufreq_cpu_put(c->policy);
		c->policy = NULL;
	}

	apple_pmp_gated_hold_reset(&pmp_thermal.hold);
	apple_pmp_idle_tracker_reset(&pmp_thermal.idle);
	apple_pmp_zone_notify_reset(&pmp_thermal.zone_notify);
	WRITE_ONCE(pmp_thermal.fault_disabled, false);
	pmp_thermal.failed_reader = NULL;
	pmp_thermal.gpu_published = false;
	pmp_thermal.sleep_paused_ns = 0;
	pmp_thermal.enabled = false;
	pmp_thermal.ready = false;
}

static int apple_pmp_policy_info(struct cpufreq_policy *policy,
				 u32 *capacity, unsigned int *max_freq)
{
	unsigned int n;
	bool have_cap = false;
	u32 cap = 0;

	guard(cpufreq_policy_read)(policy);
	if (!policy->freq_table)
		return -EPROBE_DEFER;
	if (cpumask_empty(policy->related_cpus))
		return -EINVAL;
	for_each_cpu(n, policy->related_cpus) {
		struct device_node *np = of_cpu_device_node_get(n);
		u32 cpu_cap;
		int ret;

		if (!np)
			return -ENODEV;
		ret = of_property_read_u32(np, "capacity-dmips-mhz", &cpu_cap);
		of_node_put(np);
		if (ret || !cpu_cap)
			return -EINVAL;
		if (!have_cap) {
			cap = cpu_cap;
			have_cap = true;
		} else if (cpu_cap != cap) {
			return -EINVAL;
		}
	}
	*capacity = cap;
	*max_freq = policy->cpuinfo.max_freq;
	return 0;
}

/*
 * Logical CPU numbering follows the boot CPU and device-tree order, so
 * cluster masks vary across boards and boot paths. Discover the two
 * cpufreq policies from the live topology, verify they partition every
 * possible CPU with uniform DT capacity per cluster, and order P before E
 * so cluster indices match the PP0b (P) and PPbb (E) power rails.
 */
static int apple_pmp_discover_clusters(struct cpufreq_policy *ordered[2])
{
	struct cpufreq_policy *found[2] = {};
	unsigned int max_freq[2] = {};
	u32 cap[2] = {};
	unsigned int cpu, count = 0, i;
	bool cap_gt, freq_gt;
	int ret;

	for_each_online_cpu(cpu) {
		struct cpufreq_policy *policy;
		bool seen = false;

		for (i = 0; i < count; i++) {
			guard(cpufreq_policy_read)(found[i]);
			if (cpumask_test_cpu(cpu, found[i]->related_cpus)) {
				seen = true;
				break;
			}
		}
		if (seen)
			continue;

		policy = cpufreq_cpu_get(cpu);
		if (!policy) {
			ret = -EPROBE_DEFER;
			goto err;
		}
		for (i = 0; i < count; i++) {
			if (found[i] == policy) {
				cpufreq_cpu_put(policy);
				seen = true;
				break;
			}
		}
		if (seen)
			continue;
		if (count >= ARRAY_SIZE(found)) {
			cpufreq_cpu_put(policy);
			ret = -EINVAL;
			goto err;
		}
		ret = apple_pmp_policy_info(policy, &cap[count], &max_freq[count]);
		if (ret) {
			cpufreq_cpu_put(policy);
			goto err;
		}
		found[count++] = policy;
	}

	for_each_possible_cpu(cpu) {
		unsigned int matches = 0;

		for (i = 0; i < count; i++) {
			guard(cpufreq_policy_read)(found[i]);
			if (cpumask_test_cpu(cpu, found[i]->related_cpus))
				matches++;
		}
		if (matches == 0) {
			ret = -EPROBE_DEFER;
			goto err;
		}
		if (matches != 1) {
			ret = -EINVAL;
			goto err;
		}
	}
	cap_gt = cap[0] > cap[1];
	freq_gt = max_freq[0] > max_freq[1];
	if (count != ARRAY_SIZE(found) || cap[0] == cap[1] ||
	    max_freq[0] == max_freq[1] || cap_gt != freq_gt) {
		ret = -EINVAL;
		goto err;
	}
	ordered[0] = cap_gt ? found[0] : found[1];
	ordered[1] = cap_gt ? found[1] : found[0];
	return 0;

err:
	for (i = 0; i < count; i++)
		cpufreq_cpu_put(found[i]);
	return ret;
}

static int apple_pmp_add_cluster(unsigned int index)
{
	struct apple_pmp_cluster *c = &pmp_thermal.clusters[index];
	int ret;

	guard(cpufreq_policy_read)(c->policy);
	if (!c->policy->freq_table)
		return -EPROBE_DEFER;

	ret = freq_qos_add_request(&c->policy->constraints, &c->guard,
				   FREQ_QOS_MAX, c->policy->cpuinfo.min_freq);
	if (ret < 0)
		return ret;
	c->cdev = cpufreq_cooling_register(c->policy);
	if (IS_ERR(c->cdev)) {
		ret = PTR_ERR(c->cdev);
		c->cdev = NULL;
		return ret;
	}
	return 0;
}

/*
 * A board whose available SMC hwmon node describes an available fan (a child
 * with apple,fan-maximum) is fan cooled: the SMC appears to set the fan speed
 * from the heat the SoC makes, so the fanless Airs' energy budget would
 * starve the fan. The die guard below applies unchanged.
 */
static bool apple_pmp_unbudgeted(void)
{
	for_each_compatible_node_scoped(hwmon, NULL, "apple,smc-hwmon") {
		if (!of_device_is_available(hwmon))
			continue;
		for_each_available_child_of_node_scoped(hwmon, child)
			if (of_property_present(child, "apple,fan-maximum"))
				return true;
	}
	return false;
}

static int apple_pmp_thermal_setup(void)
{
	struct cpufreq_policy *policies[2];
	struct thermal_zone_device *zone;
	unsigned int i;
	int ret;

	ret = apple_pmp_discover_clusters(policies);
	if (ret)
		return ret;
	for (i = 0; i < ARRAY_SIZE(pmp_thermal.clusters); i++)
		pmp_thermal.clusters[i].policy = policies[i];
	if (apple_pmp_unbudgeted())
		apple_pmp_power_init_unbudgeted(&pmp_thermal.power);
	else
		apple_pmp_power_init(&pmp_thermal.power);
	apple_pmp_cooling_init(&pmp_thermal.cooling);
	pmp_thermal.guard_level = 8;
	for (i = 0; i < ARRAY_SIZE(pmp_thermal.clusters); i++) {
		ret = apple_pmp_add_cluster(i);
		if (ret)
			goto fail;
	}
	zone = thermal_zone_device_register_with_trips("apple-pmp-die", apple_pmp_trips,
						       ARRAY_SIZE(apple_pmp_trips), NULL,
						       &apple_pmp_thermal_ops, &apple_pmp_params,
						       0, 0);
	pmp_thermal.zone = zone;
	if (IS_ERR(pmp_thermal.zone)) {
		ret = PTR_ERR(pmp_thermal.zone);
		pmp_thermal.zone = NULL;
		goto fail;
	}
	/* Trip array is immutable; the binding query takes the zone lock itself. */
	ret = for_each_thermal_trip(pmp_thermal.zone, apple_pmp_check_bindings,
				    pmp_thermal.zone);
	if (ret)
		goto fail;
	ret = thermal_zone_device_enable(pmp_thermal.zone);
	if (ret)
		goto fail;
	pmp_thermal.power_hwmon = hwmon_device_register_with_info(
		thermal_zone_device(pmp_thermal.zone),
			"apple_pmp_power", NULL, &apple_pmp_power_chip, NULL);
	if (IS_ERR(pmp_thermal.power_hwmon)) {
		ret = PTR_ERR(pmp_thermal.power_hwmon);
		pmp_thermal.power_hwmon = NULL;
		goto fail;
	}
	pmp_thermal.poll_wq = alloc_workqueue("apple-pmp-thermal",
					      WQ_UNBOUND | WQ_HIGHPRI | WQ_MEM_RECLAIM,
					      1);
	if (!pmp_thermal.poll_wq) {
		ret = -ENOMEM;
		goto fail;
	}
	/* Both guards start at the minimum frequency: hand over the cpufreq cap
	 * before publishing live polling so a handoff failure never races with
	 * PM suspend/resume.
	 */
	pmp_thermal.owner = true;
	for (i = 0; i < ARRAY_SIZE(pmp_thermal.clusters); i++) {
		ret = apple_soc_cpufreq_set_thermal_owner(pmp_thermal.clusters[i].policy,
							  true);
		if (ret)
			goto fail;
	}
	pmp_thermal.power_polling = true;
	pmp_thermal.polling = true;
	WRITE_ONCE(pmp_thermal.fast_poll, true);
	if (!pmp_thermal.sleep_paused) {
		queue_delayed_work(system_dfl_wq, &pmp_thermal.power_work,
				   msecs_to_jiffies(APPLE_PMP_POWER_POLL_MS));
		apple_pmp_poll_start();
	}
	pr_info("apple-pmp-thermal: T8132 provisional policy: CPU/GPU cooling from 106 C, target 110 C, full protection 115 C, three >=120 C samples for shutdown, 5 ms sampling from 95 C or while cooling (100 ms below), 100 ms governor, %s\n",
		pmp_thermal.power.unbudgeted ?
		"no power budget (fan cooled; rail faults still restrict)" :
		"shared measured-rail power budget");
	pmp_thermal.ready = true;
	return 0;
fail:
	apple_pmp_thermal_cleanup();
	return ret;
}

static void apple_pmp_thermal_setup_work(struct work_struct *work)
{
	int ret;

	scoped_guard(mutex, &pmp_thermal.lifecycle_lock)
		ret = apple_pmp_thermal_setup();

	/* cpufreq policy creation is not a driver bind, so it need not retrigger
	 * deferred platform probes. Retry only this startup dependency while
	 * cpufreq keeps its unmanaged QoS ceiling and no ownership is claimed.
	 */
	if (ret == -EPROBE_DEFER)
		schedule_delayed_work(&pmp_thermal.setup_work, HZ);
	else if (ret)
		pr_err("apple-pmp-thermal: setup failed: %d; cpufreq ownership retained\n", ret);
}

static int apple_pmp_thermal_probe(struct platform_device *pdev)
{
	const struct apple_pmp_sensor_data *sensors = dev_get_platdata(&pdev->dev);

	if (!sensors || !sensors->read || !sensors->dev)
		return -EINVAL;
	/* The M4 PMP's sensor records, found by name in its own image. */
	if (!of_device_is_compatible(sensors->dev->of_node, "apple,t8132-pmp-v2"))
		return -ENODEV;
	pmp_thermal.sensors = sensors;
	pmp_thermal.gpu_published = false;
	pmp_thermal.sleep_paused_ns = 0;
	pmp_thermal.cached_error = -EAGAIN;
	pmp_thermal.power_error = -EAGAIN;
	apple_pmp_gated_hold_reset(&pmp_thermal.hold);
	apple_pmp_idle_tracker_reset(&pmp_thermal.idle);
	apple_pmp_zone_notify_reset(&pmp_thermal.zone_notify);
	WRITE_ONCE(pmp_thermal.fault_disabled, false);
	pmp_thermal.failed_reader = NULL;
	pmp_thermal.critical = (struct apple_pmp_confirmation) {};
	pmp_thermal.shutdown_requested = false;
	pmp_thermal.critical_dumped = false;
	INIT_DELAYED_WORK(&pmp_thermal.setup_work, apple_pmp_thermal_setup_work);
	INIT_DELAYED_WORK(&pmp_thermal.power_work, apple_pmp_power_work);
	INIT_DELAYED_WORK(&pmp_thermal.poll_work, apple_pmp_poll_work);
	hrtimer_setup(&pmp_thermal.poll_timer, apple_pmp_poll_timer,
		      CLOCK_MONOTONIC, HRTIMER_MODE_REL);
	device_enable_async_suspend(&pdev->dev);
	schedule_delayed_work(&pmp_thermal.setup_work, 0);
	return 0;
}

/*
 * Deep sleep stops the PMP and s2idle parks all clusters in WFI: sampling on
 * through either sleep would read stopped/dark sensors and restrict the CPUs
 * and the GPU after wake. Nothing runs to heat the die from the first device
 * callback to the last, so pause both samplers across every system sleep.
 */
static int apple_pmp_thermal_prepare(struct device *dev)
{
	guard(mutex)(&pmp_thermal.lifecycle_lock);
	if (pmp_thermal.polling)
		apple_pmp_poll_stop();
	if (pmp_thermal.power_polling)
		cancel_delayed_work_sync(&pmp_thermal.power_work);
	scoped_guard(mutex, &pmp_thermal.lock)
		pmp_thermal.sleep_paused_ns = ktime_get_ns();
	pmp_thermal.sleep_paused = true;
	return 0;
}

static void apple_pmp_thermal_complete(struct device *dev)
{
	struct apple_pmp_power_policy *p = &pmp_thermal.power;

	guard(mutex)(&pmp_thermal.lifecycle_lock);
	if (!pmp_thermal.sleep_paused)
		return;
	pmp_thermal.sleep_paused = false;
	scoped_guard(mutex, &pmp_thermal.lock) {
		u64 now = ktime_get_ns();

		/*
		 * Paused time is neither a telemetry gap nor cool time to
		 * refill the bucket, while pre-suspend sample age and
		 * invalidated GPU publications are preserved across sleep
		 * and aborted suspends.
		 */
		apple_pmp_power_resume(p, pmp_thermal.sleep_paused_ns, now);
		pmp_thermal.sleep_paused_ns = 0;
		apple_pmp_gated_hold_resume(&pmp_thermal.hold, now);
		apple_pmp_idle_tracker_reset(&pmp_thermal.idle);
		if ((p->active & BIT(2)) && pmp_thermal.gpu_published) {
			if (p->last_ns && now >= p->last_ns &&
			    now - p->last_ns <= APPLE_PMP_POWER_STALE_NS) {
				apple_pmp_gpu_publish(pmp_thermal.sensors,
						      pmp_thermal.gpu_epoch,
						      p->level[2], p->last_ns);
			} else {
				pmp_thermal.gpu_published = false;
				apple_pmp_gpu_publish(pmp_thermal.sensors,
						      pmp_thermal.gpu_epoch,
						      8, 0);
			}
		}
	}
	if (pmp_thermal.power_polling)
		queue_delayed_work(system_dfl_wq, &pmp_thermal.power_work,
				   msecs_to_jiffies(APPLE_PMP_POWER_POLL_MS));
	if (pmp_thermal.polling)
		apple_pmp_poll_start();
}

static const struct dev_pm_ops apple_pmp_thermal_pm_ops = {
	.prepare = apple_pmp_thermal_prepare,
	.complete = apple_pmp_thermal_complete,
};

static void apple_pmp_thermal_remove(struct platform_device *pdev)
{
	cancel_delayed_work_sync(&pmp_thermal.setup_work);
	guard(mutex)(&pmp_thermal.lifecycle_lock);
	apple_pmp_thermal_cleanup();
}

/*
 * A reboot or power-off tells the SMC the system is going down and then puts it
 * in atomic mode, which fails every ordinary read with -EIO. Left running, the
 * power reader logs an error every 500 ms until the machine resets, burying
 * whatever a stalled shutdown printed. Stop the reader. Its budgets go stale as
 * they would after failed reads, so the CPU/GPU fall back to their minimum
 * ceilings; the die sampler keeps running.
 */
static void apple_pmp_thermal_shutdown(struct platform_device *pdev)
{
	cancel_delayed_work_sync(&pmp_thermal.setup_work);
	cancel_delayed_work_sync(&pmp_thermal.power_work);
}

static struct platform_driver apple_pmp_thermal_driver = {
	.probe = apple_pmp_thermal_probe,
	.remove = apple_pmp_thermal_remove,
	.shutdown = apple_pmp_thermal_shutdown,
	.driver = {
		.name = "apple-pmp-thermal",
		.pm = pm_sleep_ptr(&apple_pmp_thermal_pm_ops),
	},
};
module_platform_driver(apple_pmp_thermal_driver);
MODULE_ALIAS("platform:apple-pmp-thermal");

MODULE_DESCRIPTION("Apple J713 PMP package CPU/GPU thermal policy");
MODULE_LICENSE("Dual MIT/GPL");
