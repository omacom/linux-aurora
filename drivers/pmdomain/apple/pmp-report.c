// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Apple SoC PMP power state reporting driver
 *
 * Copyright The Asahi Linux Contributors
 */

#ifdef CONFIG_ARM64
#include <asm/arch_timer.h>
#endif
#include <clocksource/arm_arch_timer.h>
#include <linux/atomic.h>
#include <linux/bitfield.h>
#include <linux/completion.h>
#include <linux/cpu.h>
#include <linux/cpufreq.h>
#include <linux/cpuhotplug.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/jiffies.h>
#include <linux/kernel_stat.h>
#include <linux/kstrtox.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/pm_domain.h>
#include <linux/ratelimit.h>
#include <linux/reboot.h>
#include <linux/rculist.h>
#include <linux/regmap.h>
#include <linux/seq_file.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/soc/apple/chosen.h>
#include <linux/soc/apple/pmp-report.h>
#include <linux/soc/apple/sleep.h>
#include <linux/string.h>
#include <linux/suspend.h>
#include <linux/unaligned.h>
#include <linux/uuid.h>
#include <linux/workqueue.h>

#include "pmp-agx-vote.h"
#include "pmp-report-validation.h"
#include "pmp-dram.h"
#include "pmp-ane.h"
#include "pmp-floor-gov.h"
#include "pmp-handoff.h"

#define PMP_REPORT_READY 0x1

/* How often a report that defers requests checks whether the PMP runs. */
#define PMP_REPORT_POLL_MS	100
#define PMP_REPORT_POLL_SLOW_MS	1000
#define PMP_REPORT_FAST_POLLS	300

/**
 * struct apple_pmp_report_offsets - per-SoC layout of the report region
 * @tgt_read: power state request, read side
 * @tgt_write: power state request, write side
 * @actual: power state acknowledgment
 * @status: PMP status; bit 0 is set while the PMP is running
 * @fast_die: word holding the fast die-temperature effort of each
 *	CPU cluster, one byte per lane; 0 if the SoC has none
 * @fast_die_lanes: number of lanes at @fast_die, at most 4
 * @fast_die_wide: read @fast_die with a 64-bit access instead of 32-bit
 * @running_any: the PMP runs while any bit of the 64-bit status word is set,
 *	not only bit 0
 * @defer_requests: keep power state requests in memory until the PMP runs,
 *	then write them all at once; nothing is written to a stopped PMP
 * @starts_pmp: this driver starts a halted PMP that a display gate hands
 *	over to the report (see apple_pmp_start_init())
 * @name: with @starts_pmp, the SoC in messages
 * @fallback: with @starts_pmp, how to boot without starting the PMP
 * @pwrstate: with @starts_pmp, the compatible of the SoC's PMGR power states
 * @devices_ordered: with @starts_pmp, soc-device record i holds device ID
 *	i + 1
 * @floor_ordered_slots: CPU memory floor admission also accepts EACC for
 *	EACC0 and requires the CPU clients to own the first SOC-DEV-DVFS
 *	entries, in soc-device record order
 * @floor_all_clients: a CPU memory floor is stored to every CPU client's
 *	entry (the E and P clusters), and no request entry is ever read
 * @floor_confirm: the first DVFS-STATE response follows a CPU memory floor
 * @start_at_probe: with @starts_pmp, start the PMP once it is handed over,
 *	without waiting for a consumer to ask for it
 * @floor_through_sleep_entry: publish the CPU memory floor from .prepare to .suspend
 * @update: base offset of the per-entry update aperture (8 bytes each)
 * @dvfs_first: first entry index in the SOC-DEV-DVFS range
 * @dvfs_count: number of entries in the SOC-DEV-DVFS range
 * @sleep_keep: request bits kept set through a system sleep commit
 */
struct apple_pmp_report_offsets {
	u32 tgt_read;
	u32 tgt_write;
	u32 actual;
	u32 status;
	u32 fast_die;
	u32 fast_die_lanes;
	/* Update aperture of every entry (8 bytes each) and SOC-DEV-DVFS range. */
	u32 update;
	u32 dvfs_first, dvfs_count;
	u64 sleep_keep;
	bool fast_die_wide;
	bool running_any;
	bool defer_requests;
	bool starts_pmp;
	const char *name;
	const char *fallback;
	const char *pwrstate;
	bool devices_ordered;
	bool floor_ordered_slots;
	bool floor_all_clients;
	bool floor_confirm;
	bool start_at_probe;
	bool floor_through_sleep_entry;
};

struct apple_pmp_start;
struct pmp_floor;

/* A CPU's deferrable sampler while nothing is raised, see pmp_floor_queue(). */
struct pmp_floor_idle {
	struct delayed_work work;
	struct pmp_floor *f;
};

struct apple_pmp_report {
	struct device *dev;
	struct apple_pmp_dram dram;
	struct apple_pmp_ane ane;
	struct device *ane_owner;
	const struct apple_pmp_report_offsets *offsets;
	void __iomem *base;
	/* Protects the request word, @shadow, @known, @always_on and @defer. */
	spinlock_t lock;
	struct list_head list;
	struct dentry *debugfs;
	/* Set only for a report whose halted PMP this driver starts. */
	struct apple_pmp_start *start;
	/* Requests made through entries: bits requested on, all bits. */
	u64 shadow;
	u64 known;
	/* Bits whose drivers withdraw them at the sleep's commit, with the PMP still running. */
	u64 commit_owned;
	/*
	 * Bits of the always-on entries: their blocks, the CPU clusters among them, may run up
	 * to the sleep's commit, so a sleep doesn't wait for their acknowledgment to go.
	 */
	u64 always_on;
	/* Bits the PMP never acknowledges (apple,no-ack): wake does not poll them. */
	u64 no_ack;
	/*
	 * Requests are held in memory until the PMP runs (@defer_requests), and
	 * while it's stopped for a system sleep.
	 */
	bool defer;
	/* The request word when a system sleep stopped the PMP. */
	u64 sleep_request;
	/* The last SOC-DEV-DVFS word written to each entry, 0 if none. */
	u64 *dvfs_shadow;
	unsigned int polls;
	struct delayed_work ready_work;
	struct device_node *native_pmp;
	u64 native_claimed;
	/* CPU memory-floor owner (apple,cpu-memory-floor), else NULL. */
	struct pmp_floor *floor;
	/* T6050: the boot-time PTD entries (apple,ptd-boot) are written */
	bool t6050_boot_done;
	/* Set when apple_pmp reports a firmware crash; SRAM status may stay stale. */
	bool crashed;
};

static bool apple_pmp_report_running(const struct apple_pmp_report *rep)
{
	u64 status;

	if (READ_ONCE(rep->crashed) || !apple_sleep_pmp_sram_ok())
		return false;
	status = readq(rep->base + rep->offsets->status);

	return rep->offsets->running_any ? status : status & PMP_REPORT_READY;
}

static ssize_t type_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct apple_pmp_report *rep = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%s\n", rep->dram.type);
}
static DEVICE_ATTR_RO(type);

#define APPLE_PMP_DRAM_ATTR(_name, _field, _format) \
static ssize_t _name##_show(struct device *dev, struct device_attribute *attr, char *buf) \
{ \
	struct apple_pmp_report *rep = dev_get_drvdata(dev); \
	return sysfs_emit(buf, _format "\n", rep->dram._field); \
} \
static DEVICE_ATTR_RO(_name)

APPLE_PMP_DRAM_ATTR(data_bus_width, width, "%u");
APPLE_PMP_DRAM_ATTR(state_count, state_count, "%u");
APPLE_PMP_DRAM_ATTR(max_data_rate, max_rate, "%llu");
APPLE_PMP_DRAM_ATTR(peak_bandwidth, peak_bandwidth, "%llu");
APPLE_PMP_DRAM_ATTR(bandwidth_class, bandwidth_class, "%llu");

static struct attribute *apple_pmp_dram_attrs[] = {
	&dev_attr_type.attr,
	&dev_attr_data_bus_width.attr,
	&dev_attr_state_count.attr,
	&dev_attr_max_data_rate.attr,
	&dev_attr_peak_bandwidth.attr,
	&dev_attr_bandwidth_class.attr,
	NULL,
};

static const struct attribute_group apple_pmp_dram_group = {
	.name = "dram",
	.attrs = apple_pmp_dram_attrs,
};

static const struct apple_pmp_report_offsets apple_pmp_offsets_t6030;
static const struct apple_pmp_report_offsets apple_pmp_offsets_t600x;

/* T6001 AGX request (see the engine below set_state): AGX is soc-device record 9 on the T6001. */
#define APPLE_PMP_T6001_AGX_ID 9
static bool agx_vote = true;
static struct agx_vote apple_pmp_agx_vote_state = {.idle_ms = AGX_VOTE_IDLE_MS_DEFAULT};
static DEFINE_SPINLOCK(apple_pmp_agx_vote_lock);
/* Serializes the vote work, the unbind release and the report's removal. */
static DEFINE_MUTEX(apple_pmp_agx_vote_mutex);
static void apple_pmp_agx_vote_fn(struct work_struct *work);
static DECLARE_DELAYED_WORK(apple_pmp_agx_vote_work, apple_pmp_agx_vote_fn);
static void apple_pmp_agx_vote_stop(void);
static void apple_pmp_agx_vote_stop_new(void);

/* Bound report regions, protected by RCU until managed teardown drains readers. */
static LIST_HEAD(apple_pmp_reports);
static DEFINE_MUTEX(apple_pmp_reports_lock);

/* The report lock also protects ANE_SYS against a genpd owner appearing. */
static int apple_pmp_ane_request(void *ctx, bool enable)
{
	struct apple_pmp_report *rep = ctx;
	struct apple_pmp_ane *ane = &rep->ane;
	const u64 bit = BIT_ULL(PMP_ANE_ID);
	unsigned long flags;
	u64 val;

	spin_lock_irqsave(&rep->lock, flags);
	val = readq(rep->base + rep->offsets->tgt_read);
	if (enable) {
		if ((rep->known | val) & bit) {
			spin_unlock_irqrestore(&rep->lock, flags);
			return -EBUSY;
		}
		ane->owned = true;
		val |= bit;
	} else {
		val &= ~bit;
	}
	writeq(val, rep->base + rep->offsets->tgt_write);
	spin_unlock_irqrestore(&rep->lock, flags);
	if (!enable) {
		int ret = readq_poll_timeout(rep->base + rep->offsets->actual, val,
					    !(val & bit), 200, 50000);

		if (!ret) {
			spin_lock_irqsave(&rep->lock, flags);
			ane->owned = false;
			spin_unlock_irqrestore(&rep->lock, flags);
		}
		return ret;
	}
	return readq_poll_timeout(rep->base + rep->offsets->actual, val,
				 val & bit, 200, 50000);
}

/* Probe-time availability check: deliberately no MMIO while the ANE is off. */
int apple_pmp_report_ane_available(const struct device_node *np)
{
	struct apple_pmp_report *rep;
	int ret = -EPROBE_DEFER;

	mutex_lock(&apple_pmp_reports_lock);
	list_for_each_entry(rep, &apple_pmp_reports, list) {
		if (rep->dev->of_node != np)
			continue;
		ret = !rep->ane.dvfs ? -EOPNOTSUPP :
		      (rep->ane_owner || rep->ane.reserved) ? -EBUSY : 0;
		break;
	}
	mutex_unlock(&apple_pmp_reports_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_pmp_report_ane_available);

/**
 * apple_pmp_report_ane_perf() - request a T600x ANE performance level
 * @np: report provider node
 * @owner: ANE device holding the request
 * @level: 0 to release, 1 through 5 to request a level
 * @held: whether the caller still owns a request, including failed rollback
 *
 * The caller must keep its engine and the report SRAM powered throughout
 * the request, and link itself to the report supplier. Other generations
 * and reports without an ANE DVFS resource are unsupported. The returned
 * level is a firmware request, not a measured frequency.
 *
 * Context: Process context. May sleep.
 * Return: 0 on success, or a negative errno. Ownership and ACK failures
 * are returned to the submitter; no CPU frequency request is substituted.
 */
int apple_pmp_report_ane_perf(const struct device_node *np,
			      struct device *owner, unsigned int level, bool *held)
{
	struct apple_pmp_report *rep;
	int ret = -EPROBE_DEFER;

	if (!np || !owner || !held)
		return -EINVAL;
	*held = false;
	mutex_lock(&apple_pmp_reports_lock);
	list_for_each_entry(rep, &apple_pmp_reports, list) {
		if (rep->dev->of_node != np)
			continue;
		if (!rep->ane.dvfs) {
			ret = -EOPNOTSUPP;
			break;
		}
		if (rep->ane_owner && rep->ane_owner != owner) {
			ret = -EBUSY;
			break;
		}
		if (level && !apple_pmp_report_running(rep)) {
			ret = -EAGAIN;
			break;
		}
		/* Claim before touching DVFS, and exclude genpd for the whole cycle. */
		if (level && !rep->ane.reserved) {
			unsigned long flags;
			u64 req;

			spin_lock_irqsave(&rep->lock, flags);
			req = readq(rep->base + rep->offsets->tgt_read);
			if ((rep->known | req) & BIT_ULL(PMP_ANE_ID)) {
				spin_unlock_irqrestore(&rep->lock, flags);
				ret = -EBUSY;
				break;
			}
			rep->ane.reserved = true;
			spin_unlock_irqrestore(&rep->lock, flags);
		}
		ret = apple_pmp_ane_set(&rep->ane, level, apple_pmp_ane_request, rep);
		if (!rep->ane.level && !rep->ane.owned) {
			unsigned long flags;

			spin_lock_irqsave(&rep->lock, flags);
			rep->ane.reserved = false;
			spin_unlock_irqrestore(&rep->lock, flags);
		}
		/* Failed rollback retains ownership until a successful retry. */
		if (rep->ane.level || rep->ane.owned)
			rep->ane_owner = owner;
		else
			rep->ane_owner = NULL;
		*held = rep->ane_owner == owner;
		break;
	}
	mutex_unlock(&apple_pmp_reports_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_pmp_report_ane_perf);

static struct dentry *apple_pmp_report_debugfs;

static u32 apple_pmp_report_fast_die_word(const struct apple_pmp_report *rep)
{
	void __iomem *reg = rep->base + rep->offsets->fast_die;

	return rep->offsets->fast_die_wide ? lower_32_bits(readq(reg)) : readl(reg);
}

/**
 * apple_pmp_report_fast_die_effort() - read the fast die-temperature effort
 *	of a CPU cluster
 * @np: device tree node of the report region
 * @lane: lane of the cluster in the fast die-temperature report
 * @effort: set to the effort on success
 *
 * The PMP of some SoCs runs a control loop on its own die-temperature sensors
 * and publishes an 8-bit effort for each CPU cluster: 0 requests no limit,
 * and the effort rises towards 255 as the die exceeds the firmware's target.
 * The effort is only valid while the PMP reports that it is running; a
 * stopped PMP reads 0.
 *
 * Context: Any context.
 * Return: 0 on success, -EPROBE_DEFER if the region is not bound (yet),
 * -EOPNOTSUPP if the SoC's PMP publishes no such effort, -EINVAL if @lane is
 * out of range, or -EAGAIN if the PMP does not report that it is running.
 */
int apple_pmp_report_fast_die_effort(const struct device_node *np,
				     unsigned int lane, u8 *effort)
{
	const struct apple_pmp_report_offsets *offs;
	const struct apple_pmp_report *rep;
	int ret = -EPROBE_DEFER;

	rcu_read_lock();
	list_for_each_entry_rcu(rep, &apple_pmp_reports, list) {
		if (rep->dev->of_node != np)
			continue;

		offs = rep->offsets;
		if (!offs->fast_die) {
			ret = -EOPNOTSUPP;
		} else if (lane >= offs->fast_die_lanes) {
			ret = -EINVAL;
		} else if (!apple_pmp_report_running(rep)) {
			ret = -EAGAIN;
		} else {
			*effort = apple_pmp_report_fast_die_word(rep) >>
				  (lane * BITS_PER_BYTE);
			ret = 0;
		}
		break;
	}
	rcu_read_unlock();

	return ret;
}
EXPORT_SYMBOL_GPL(apple_pmp_report_fast_die_effort);

static void apple_pmp_start_show(struct seq_file *s, struct apple_pmp_start *st);
static bool apple_pmp_start_holding_nonseed(const struct apple_pmp_start *st, u64 *seed);

/* Read only the documented status and fast-die entries, never the aperture. */
static int apple_pmp_report_status_show(struct seq_file *s, void *unused)
{
	struct apple_pmp_report *rep = s->private;
	const struct apple_pmp_report_offsets *offs = rep->offsets;
	bool running = apple_pmp_report_running(rep);
	unsigned int lane;
	u32 effort;

	seq_printf(s, "running: %u\n", running);
	if (rep->start)
		apple_pmp_start_show(s, rep->start);
	if (!running || !offs->fast_die)
		return 0;

	effort = apple_pmp_report_fast_die_word(rep);
	for (lane = 0; lane < offs->fast_die_lanes; lane++)
		seq_printf(s, "lane%u: %u\n", lane,
			   (effort >> (lane * BITS_PER_BYTE)) & 0xff);

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(apple_pmp_report_status);

static void apple_pmp_report_release(void *data)
{
	struct apple_pmp_report *rep = data;

	cancel_delayed_work_sync(&rep->ready_work);
	/* Withdraw child providers while their power callbacks can still use MMIO. */
	of_platform_depopulate(rep->dev);
	if (rep->offsets == &apple_pmp_offsets_t600x) {
		apple_pmp_agx_vote_stop_new();
		cancel_delayed_work_sync(&apple_pmp_agx_vote_work);
		guard(mutex)(&apple_pmp_agx_vote_mutex);
		apple_pmp_agx_vote_stop();
	}
	mutex_lock(&apple_pmp_reports_lock);
	if (!list_empty(&rep->list))
		list_del_rcu(&rep->list);
	mutex_unlock(&apple_pmp_reports_lock);
	synchronize_rcu();
	/* The debugfs proxy drains active reads and rejects subsequent accesses. */
	debugfs_remove(rep->debugfs);
	of_node_put(rep->native_pmp);
}

/*
 * T6050: the PTD entries the PMP's memory-cache channel and PPM-TO-SMC need at boot, which no
 * Linux driver otherwise writes, from the DT (apple,ptd-boot: entry and value pairs, where the
 * boot loader puts them). An entry is written at the update page (+0x10000, 8 bytes each) and
 * read at the read aperture (16 bytes each). Entry 0xfff waits for the channel's echo of the
 * value in the entry apple,ptd-echo-entry names; entry 0xffe reads the entry the value names.
 */
#define PTD_W(e)		(0x10000 + 8 * (e))
#define PTD_R(e)		(16 * (e))
#define T6050_PTD_WAIT		0xfff
#define T6050_PTD_READ		0xffe
#define T6050_PTD_ENTRIES	0x400
#define T6050_MC_FIRST_MS	3000
#define T6050_MC_STEP_MS	100

static void apple_pmp_report_t6050_boot(struct apple_pmp_report *rep)
{
	struct device_node *np = rep->dev->of_node;
	int n = of_property_count_u64_elems(np, "apple,ptd-boot");
	unsigned int i, waited = 0;
	u64 *seq, val = 0;
	u32 echo = T6050_PTD_ENTRIES;
	int ret = 0;

	if (rep->t6050_boot_done || !of_device_is_compatible(np, "apple,t6050-pmp-v2-report"))
		return;
	rep->t6050_boot_done = true;
	if (n <= 0)
		return;
	if (n % 2) {
		dev_err(rep->dev, "apple,ptd-boot is not in pairs\n");
		return;
	}
	seq = kcalloc(n, sizeof(*seq), GFP_KERNEL);
	if (!seq)
		return;
	if (of_property_read_u64_array(np, "apple,ptd-boot", seq, n))
		goto out;
	/* A sequence that waits needs its echo entry: without it, none of it is written. */
	of_property_read_u32(np, "apple,ptd-echo-entry", &echo);
	for (i = 0; echo >= T6050_PTD_ENTRIES && i < n; i += 2) {
		if (seq[i] == T6050_PTD_WAIT) {
			dev_warn(rep->dev, "PTD boot entries wait with no echo entry: skipped\n");
			goto out;
		}
	}
	for (i = 0; i < n; i += 2) {
		u64 e = seq[i], want = seq[i + 1];

		if (e == T6050_PTD_WAIT) {
			ret = readq_poll_timeout(rep->base + PTD_R(echo), val, val == want,
						 1000, (waited++ ? T6050_MC_STEP_MS :
							T6050_MC_FIRST_MS) * 1000);
			if (ret)
				break;
		} else if (e == T6050_PTD_READ && want < T6050_PTD_ENTRIES) {
			readq(rep->base + PTD_R(want));
		} else if (e < T6050_PTD_ENTRIES) {
			writeq(want, rep->base + PTD_W(e));
		}
	}
	if (ret)
		dev_err(rep->dev, "PTD boot entries: no echo of %llu at step %u (echo %#llx)\n",
			seq[i + 1], i / 2, val);
	else
		dev_info(rep->dev, "PTD boot entries written (%d steps)\n", n / 2);
out:
	kfree(seq);
}

/*
 * Wait for the PMP to run, then hand it every request made so far, as macOS
 * does for each PMP-notified device that is already powered on.
 */
static void apple_pmp_report_ready_work(struct work_struct *work)
{
	struct apple_pmp_report *rep = container_of(to_delayed_work(work),
						    struct apple_pmp_report,
						    ready_work);
	const struct apple_pmp_report_offsets *offs = rep->offsets;
	unsigned long flags;
	u64 val, want;

	if (!apple_pmp_report_running(rep)) {
		unsigned int ms = rep->polls++ < PMP_REPORT_FAST_POLLS ?
				  PMP_REPORT_POLL_MS : PMP_REPORT_POLL_SLOW_MS;

		queue_delayed_work(system_freezable_power_efficient_wq,
				   &rep->ready_work, msecs_to_jiffies(ms));
		return;
	}

	spin_lock_irqsave(&rep->lock, flags);
	val = readq(rep->base + offs->tgt_read);
	val = apple_pmp_request_word(val, rep->known, rep->shadow);
	writeq(val, rep->base + offs->tgt_write);
	want = rep->shadow;
	WRITE_ONCE(rep->defer, false);
	spin_unlock_irqrestore(&rep->lock, flags);

	if (want && readq_poll_timeout(rep->base + offs->actual, val,
				       (val & want) == want, 1000, 1000000))
		dev_warn(rep->dev, "PMP did not acknowledge requests %#llx (ack %#llx)\n",
			 want, val);
	dev_info(rep->dev, "PMP running (status %#llx), requests %#llx\n",
		 readq(rep->base + offs->status), want);
	apple_pmp_report_t6050_boot(rep);
}

/* A report names its PMP where a SoC has more than one kind of link to it. */
static bool apple_pmp_report_of(const struct apple_pmp_report *rep, const struct device *pmp)
{
	struct device_node *np = of_parse_phandle(rep->dev->of_node, "apple,pmp", 0);
	bool match = !np || np == pmp->of_node;

	of_node_put(np);
	return match;
}

/**
 * apple_pmp_report_sleep() - withdraw and hold requests before a system sleep stops the PMP
 * @pmp: the PMP device, still running
 * @at_commit: the PMP stops at the sleep's commit, so requests whose drivers withdraw them
 *	there are left set
 *
 * The devices behind these requests have stopped by now, so the PMP is told before
 * it goes. Requests made from here on only update the books, so nothing waits on an
 * acknowledgment from a stopped PMP. Bits no entry owns are left alone: nothing here
 * knows whether their devices have stopped.
 */
void apple_pmp_report_sleep(struct device *pmp, bool at_commit)
{
	struct apple_pmp_report *rep;
	unsigned long flags;
	u64 val, withdrawn;

	guard(mutex)(&apple_pmp_reports_lock);
	list_for_each_entry(rep, &apple_pmp_reports, list) {
		const struct apple_pmp_report_offsets *offs = rep->offsets;

		if (!apple_pmp_report_of(rep, pmp) || !apple_sleep_pmp_sram_ok())
			continue;
		spin_lock_irqsave(&rep->lock, flags);
		rep->sleep_request = readq(rep->base + offs->tgt_read);
		withdrawn = rep->sleep_request & rep->known &
			    ~((at_commit ? rep->commit_owned : 0) | offs->sleep_keep);
		if (withdrawn)
			writeq(rep->sleep_request & ~withdrawn, rep->base + offs->tgt_write);
		WRITE_ONCE(rep->defer, true);
		spin_unlock_irqrestore(&rep->lock, flags);

		/* The boot CPU's own cluster stays acknowledged while it runs this. */
		withdrawn &= ~rep->always_on;
		if (withdrawn && !READ_ONCE(rep->crashed) &&
		    readq_poll_timeout(rep->base + offs->actual, val,
				       !(val & withdrawn), 100, 50000))
			dev_warn(rep->dev, "PMP still acknowledges withdrawn requests %#llx (ack %#llx)\n",
				 withdrawn, val);
	}
}
EXPORT_SYMBOL_GPL(apple_pmp_report_sleep);

/**
 * apple_pmp_report_wake() - hand the PMP every request after a system sleep
 * @pmp: the PMP device, running again
 * @lost_power: the sleep reached the hardware, so the report may have lost its
 *	contents: bits no entry owns come from the word kept at the sleep
 *
 * The power requests go first and the performance requests after them, the
 * order an entry uses when it powers on.
 */
void apple_pmp_report_wake(struct device *pmp, bool lost_power)
{
	struct apple_pmp_report *rep;
	unsigned long flags;
	unsigned int i;
	u64 val, want;

	mutex_lock(&apple_pmp_reports_lock);
	list_for_each_entry(rep, &apple_pmp_reports, list) {
		const struct apple_pmp_report_offsets *offs = rep->offsets;

		if (!apple_pmp_report_of(rep, pmp) || !apple_sleep_pmp_sram_ok())
			continue;
		spin_lock_irqsave(&rep->lock, flags);
		val = lost_power ? rep->sleep_request : readq(rep->base + offs->tgt_read);
		{
			u64 seed;

			if (apple_pmp_start_holding_nonseed(rep->start, &seed)) {
				writeq(apple_pmp_request_word(val, rep->known & seed,
							      rep->shadow & seed),
				       rep->base + offs->tgt_write);
				want = (rep->shadow & seed) & ~rep->no_ack;
			} else {
				writeq(apple_pmp_request_word(val, rep->known, rep->shadow),
				       rep->base + offs->tgt_write);
				for (i = 0; rep->dvfs_shadow && i < offs->dvfs_count; i++)
					if (rep->dvfs_shadow[i])
						writeq(rep->dvfs_shadow[i],
						       rep->base + offs->update +
						       8 * (offs->dvfs_first + i));
				want = rep->shadow & ~rep->no_ack;
			}
		}
		WRITE_ONCE(rep->defer, false);
		spin_unlock_irqrestore(&rep->lock, flags);

		if (want && !READ_ONCE(rep->crashed) &&
		    readq_poll_timeout(rep->base + offs->actual, val,
				       (val & want) == want, 1000, 1000000))
			dev_warn(rep->dev, "PMP did not acknowledge requests %#llx (ack %#llx)\n",
				 want, val);
	}
	mutex_unlock(&apple_pmp_reports_lock);

}
EXPORT_SYMBOL_GPL(apple_pmp_report_wake);

static void apple_pmp_report_mark_crashed_list(struct list_head *reports,
					       struct device *pmp)
{
	struct apple_pmp_report *rep;

	if (!pmp)
		return;
	rcu_read_lock();
	list_for_each_entry_rcu(rep, reports, list) {
		if (!apple_pmp_report_of(rep, pmp))
			continue;
		WRITE_ONCE(rep->crashed, true);
	}
	rcu_read_unlock();
}

/**
 * apple_pmp_report_mark_crashed() - record that a report's PMP firmware crashed
 * @pmp: the PMP device that crashed
 *
 * The report SRAM keeps its last status word after a PMP firmware crash, so
 * consumers would otherwise keep polling for acknowledgments that will never
 * arrive (50 ms atomic busy-waits per vote). Marking the report crashed makes
 * apple_pmp_report_running() return false immediately. Safe from any context.
 */
void apple_pmp_report_mark_crashed(struct device *pmp)
{
	apple_pmp_report_mark_crashed_list(&apple_pmp_reports, pmp);
}
EXPORT_SYMBOL_GPL(apple_pmp_report_mark_crashed);

/*
 * Set once an apple-pmp instance tears down while firmware stays running on
 * retained DMA buffers. Lives in built-in pmp-report so retirement survives
 * unloading and reloading a modular apple-pmp driver until reboot.
 */
static atomic_t apple_pmp_retired = ATOMIC_INIT(0);

void apple_pmp_report_mark_retired(void)
{
	atomic_set_release(&apple_pmp_retired, 1);
}
EXPORT_SYMBOL_GPL(apple_pmp_report_mark_retired);

bool apple_pmp_report_is_retired(void)
{
	return atomic_read_acquire(&apple_pmp_retired) != 0;
}
EXPORT_SYMBOL_GPL(apple_pmp_report_is_retired);

/* The unique, enabled and acknowledged T6030 display request (DISP, reg 7). */
static struct device_node *apple_pmp_report_t6030_entry(struct device_node *report)
{
	struct device_node *child, *entry = NULL;
	u32 reg;

	for_each_child_of_node(report, child) {
		if (of_property_read_u32(child, "reg", &reg) || reg != 7)
			continue;
		if (entry || of_property_count_u32_elems(child, "reg") != 1 ||
		    !of_device_is_available(child) ||
		    !of_device_is_compatible(child, "apple,t6000-pmp-v2-report-entry") ||
		    of_property_read_bool(child, "apple,no-ack")) {
			of_node_put(child);
			of_node_put(entry);
			return NULL;
		}
		entry = of_node_get(child);
	}
	return entry;
}

/* The existing display domain seeds DISP; require its READY and ACK before AGX. */
static int apple_pmp_report_wait_t6030_14(struct device *supplier, unsigned int timeout_ms)
{
	struct device_node *np, *report = NULL, *pmp, *entry;
	int ret;

	if (!IS_ENABLED(CONFIG_APPLE_T6030_GPU_PMP_LINK) ||
	    !of_machine_is_compatible("apple,t6030") ||
	    !of_device_is_compatible(supplier->of_node, "apple,t6030-pmp-v2"))
		return -ENODEV;
	for_each_compatible_node(np, NULL, "apple,t6030-pmp-v2-report") {
		if (report) {
			of_node_put(np);
			of_node_put(report);
			return -ENODEV;
		}
		report = of_node_get(np);
	}
	if (!report || !of_device_is_available(report) ||
	    of_property_count_u32_elems(report, "apple,pmp") != 1) {
		of_node_put(report);
		return -ENODEV;
	}
	pmp = of_parse_phandle(report, "apple,pmp", 0);
	entry = apple_pmp_report_t6030_entry(report);
	ret = pmp == supplier->of_node && entry ?
		apple_pmp_report_wait_ready(entry, msecs_to_jiffies(timeout_ms)) : -ENODEV;
	of_node_put(entry);
	of_node_put(pmp);
	of_node_put(report);
	return ret;
}

/*
 * A T8122 PMP (apple,t8122-pmp-v2, chosen by the dispatch below) behind the GPU
 * on its 14.8.3 firmware, for the M3 runtime (APPLE_T8122_GPU_PMP_LINK): the
 * unique T8122 report linked to this PMP, and
 * its display request (DISP, reg 7) READY and acknowledged before AGX, as on
 * the 7.1.12 kernel that runtime was qualified with.
 */
static int apple_pmp_report_wait_t8122_14(struct device *supplier, unsigned int timeout_ms)
{
	struct device_node *np, *report = NULL, *pmp, *entry;
	int ret;

	if (!IS_ENABLED(CONFIG_APPLE_T8122_GPU_PMP_LINK))
		return -ENODEV;
	for_each_compatible_node(np, NULL, "apple,t8122-pmp-v2-report") {
		if (report) {
			of_node_put(np);
			of_node_put(report);
			return -ENODEV;
		}
		report = of_node_get(np);
	}
	if (!report || !of_device_is_available(report) ||
	    of_property_count_u32_elems(report, "apple,pmp") != 1) {
		of_node_put(report);
		return -ENODEV;
	}
	pmp = of_parse_phandle(report, "apple,pmp", 0);
	entry = apple_pmp_report_t6030_entry(report);
	ret = pmp == supplier->of_node && entry ?
		apple_pmp_report_wait_ready(entry, msecs_to_jiffies(timeout_ms)) : -ENODEV;
	of_node_put(entry);
	of_node_put(pmp);
	of_node_put(report);
	return ret;
}

/* The native 25G83 PMP starts through its supplier topology, after requests
 * are seeded. Its report is pinned against removal while readiness is read.
 */
int apple_pmp_report_wait_supplier_ready(struct device *supplier, unsigned int timeout_ms)
{
	struct device_node *np = of_parse_phandle(supplier->of_node, "apple,pmp-report", 0);
	struct platform_device *pdev;
	struct apple_pmp_report *rep;
	u64 status;
	bool t8132 = of_device_is_compatible(supplier->of_node, "apple,t8132-pmp-v2");
	int ret;

	/* A declared report always takes the existing native25 path below. */
	if (!np && !of_property_present(supplier->of_node, "apple,pmp-report")) {
		if (of_device_is_compatible(supplier->of_node, "apple,t8122-pmp-v2"))
			return apple_pmp_report_wait_t8122_14(supplier, timeout_ms);
		return apple_pmp_report_wait_t6030_14(supplier, timeout_ms);
	}
	if (!np || !of_device_is_compatible(np, t8132 ?
		"apple,t8132-pmp-v2-report" : "apple,j613-25g83-pmp-report")) {
		of_node_put(np);
		return -ENODEV;
	}
	pdev = of_find_device_by_node(np);
	of_node_put(np);
	if (!pdev)
		return -EPROBE_DEFER;
	/* Never wait behind supplier removal while the command bridge is locked. */
	if (!device_trylock(&pdev->dev)) {
		put_device(&pdev->dev);
		return -EPROBE_DEFER;
	}
	rep = device_is_bound(&pdev->dev) ? platform_get_drvdata(pdev) : NULL;
	if (!rep)
		ret = -EPROBE_DEFER;
	else
		ret = readq_poll_timeout(rep->base + rep->offsets->status, status,
					t8132 ? (status & PMP_REPORT_READY) : status == PMP_REPORT_READY,
					1000, timeout_ms * 1000);
	device_unlock(&pdev->dev);
	put_device(&pdev->dev);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_pmp_report_wait_supplier_ready);

/**
 * apple_pmp_report_wait_running() - wait until the PMP behind a report runs
 * @report_np: report region node
 * @timeout_ms: how long to wait
 *
 * While its firmware starts, the PMP takes over the power management of the
 * SoC's coprocessors, and a coprocessor CPU released before then can be
 * stopped by it. A driver that releases such a CPU at boot waits here first.
 *
 * Context: process context; sleeps.
 * Return: 0 once the PMP runs, -ENODEV for a report that is not available,
 * -EPROBE_DEFER while the report is not bound, -ETIMEDOUT otherwise.
 */
int apple_pmp_report_wait_running(struct device_node *report_np, unsigned int timeout_ms)
{
	unsigned long deadline = jiffies + msecs_to_jiffies(timeout_ms);
	struct platform_device *pdev;
	int ret;

	if (!report_np || !of_device_is_available(report_np))
		return -ENODEV;
	pdev = of_find_device_by_node(report_np);
	if (!pdev)
		return -EPROBE_DEFER;
	for (;;) {
		struct apple_pmp_report *rep;

		ret = -EPROBE_DEFER;
		/* Never wait behind the report's removal. */
		if (device_trylock(&pdev->dev)) {
			rep = device_is_bound(&pdev->dev) ? platform_get_drvdata(pdev) : NULL;
			if (rep)
				ret = apple_pmp_report_running(rep) ? 0 : -ETIMEDOUT;
			device_unlock(&pdev->dev);
		}
		if (!ret || time_after(jiffies, deadline))
			break;
		usleep_range(10000, 20000);
	}
	put_device(&pdev->dev);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_pmp_report_wait_running);

/*
 * Starting a halted PMP (T8122, T6031, opted-in T6030)
 *
 * On these SoCs iBoot leaves the PMP loaded but halted, and the DCP firmware
 * of the 14.x system needs it running. A display gate that admits the boot
 * loader's display handoff completes the device tree's PMP topology before
 * any device is created: it copies this Mac's PMP values onto the disabled
 * PMP node (which this report names in apple,pmp), makes the display and
 * storage requests always on, and marks requests that the PTD indexes by
 * soc-device record. Only then does this driver take the start over; on any
 * other boot it behaves exactly as before.
 *
 * The start is the source design of the T6030 bring-up, on this driver's
 * shared T8140 structure:
 *  1. at probe, the requests are taken from the always-on entries and
 *     checked against the PMP tunables (request and acknowledge apertures,
 *     soc-device table);
 *  2. the first apple_pmp_report_wait_ready() caller queues the start;
 *  3. the start waits for the entries to have seeded their requests, then
 *     checks that the display and PMP power states are up, the display CPU
 *     has its floor, the PMP CPU is halted, its SRAM holds the image the
 *     tunables name with valid boot arguments, and the PTD holds exactly the
 *     seeded requests;
 *  4. it enables the PMP node, and its DART and mailbox if they are disabled;
 *     the PMP driver then patches the boot arguments and runs the firmware;
 *  5. it waits for the PMP driver to bind, the PTD to report ready and the
 *     startup requests to be acknowledged.
 * From step 4 on the PMP runs, and only a reboot stops it. That stays so
 * when step 5 fails: nothing stops the PMP, and the display stays on the boot
 * framebuffer. There is no safe stop to take instead. The PMP driver has no
 * shutdown handshake for it, a PMP that did not bind or report ready would
 * not answer one, and one that runs owns the SoC power states: halting its
 * CPU would freeze whatever it set, with nothing left to manage them. A
 * reboot is the recovery, and the SoC's fallback option (@fallback) or
 * nomodeset boots without starting it. See APPLE_PMP_REPORT in Kconfig.
 */
#define PMP_ASC_CPU_CONTROL		0x44
#define PMP_ASC_CPU_RUN			BIT(4)
#define PMP_SRAM_UUID			0x214
#define PMP_SRAM_BOOTARGS_OFFSET	0x22c
#define PMP_SRAM_BOOTARGS_SIZE		0x230

#define APPLE_PMGR_PS_MIN		GENMASK(19, 16)
#define APPLE_PMGR_PS_ACTUAL		GENMASK(7, 4)
#define APPLE_PMGR_PS_ACTIVE		0xf

#define PMP_START_SEED_TIMEOUT_MS	2000
#define PMP_START_BIND_TIMEOUT_MS	20000
#define PMP_START_QUIET_MS		1000
#define PMP_START_READY_TIMEOUT_MS	3000
#define PMP_START_ACK_TIMEOUT_MS	1000

/*
 * The steps of the start that reach beyond the report region: the checks
 * before the PMP may run (step 3), enabling its nodes (step 4) and whether
 * its driver has bound (step 5). The KUnit tests replace them to inject
 * faults; the start reads the report region itself.
 */
struct apple_pmp_start;

struct apple_pmp_start_ops {
	int (*check)(struct apple_pmp_start *st, uuid_t *image);
	int (*enable)(struct apple_pmp_start *st);
	bool (*bound)(struct apple_pmp_start *st);
};

/* Step 5's waits, in milliseconds. */
struct apple_pmp_start_timing {
	unsigned int bind;
	unsigned int quiet;
	unsigned int ready;
	unsigned int ack;
};

static const struct apple_pmp_start_timing apple_pmp_start_timing = {
	.bind = PMP_START_BIND_TIMEOUT_MS,
	.quiet = PMP_START_QUIET_MS,
	.ready = PMP_START_READY_TIMEOUT_MS,
	.ack = PMP_START_ACK_TIMEOUT_MS,
};

struct apple_pmp_start {
	struct apple_pmp_report *rep;
	struct list_head list;
	/* The halted PMP this report starts. */
	struct device_node *pmp;
	/* Requests seeded by always-on entries, and those acknowledged. */
	u64 seed;
	u64 ack;
	/* Requests that must be acknowledged before any consumer can proceed. */
	u64 startup_ack;
	/* Seeded bits that are soc-device record indices. */
	u64 record_seed;
	struct of_changeset pmp_cs;
	const struct apple_pmp_start_ops *ops;
	const struct apple_pmp_start_timing *timing;
	struct work_struct work;
	bool queued;
	/* The PMP nodes were enabled: the PMP may run, until the next reboot. */
	bool enabled;
	/* Start succeeded and non-seed requests may be written (protected by rep->lock). */
	bool ready;
	struct completion started;
	int result;
	bool stopping;
	unsigned int waiters;
	struct completion waiters_done;
};

static bool apple_pmp_start_holding_nonseed(const struct apple_pmp_start *st, u64 *seed)
{
	if (!st || st->ready)
		return false;
	*seed = st->seed;
	return true;
}

/* Reports that start their PMP; serializes startup requests and waiters. */
static LIST_HEAD(apple_pmp_starts);
static DEFINE_MUTEX(apple_pmp_start_mutex);

static const struct {
	const char *label;
	/* The minimum state must already be "active". */
	bool floor;
} apple_pmp_start_domains[] = {
	{ "pms_sram", false },
	{ "pmp", false },
	/*
	 * DISP_SYS and DISP_FE only need to be on: their minimum-state field
	 * does not hold a value (it reads back 0 after "active" is written),
	 * and the PMP leaves them on once the DCP CPU domain has its floor.
	 */
	{ "disp_sys", false },
	{ "disp_fe", false },
	/* Without this floor the PMP stops the running DCP CPU when it starts. */
	{ "disp_cpu", true },
};

/*
 * The PTD request/acknowledge bit of a report entry. An entry's reg is its
 * soc-device ID - 1. An entry marked apple,soc-device-record is requested by
 * soc-device record instead: on T8122 the PTD request and acknowledge bits
 * are indexed by soc-device record (apple,tunable-soc-device), and the
 * records are not in ID order, so the bit is the index of the record that
 * holds that ID. Only a report that starts its PMP has that table.
 */
static int apple_pmp_report_record(struct device_node *pmp,
				const struct device_node *entry, u32 *bit, bool *record)
{
	const u8 *table;
	int len = 0, index;
	u32 reg;

	if (of_property_read_u32(entry, "reg", &reg) || reg > 63)
		return -EINVAL;
	*record = of_property_read_bool(entry, "apple,soc-device-record");
	if (!*record) {
		*bit = reg;
		return 0;
	}
	if (!pmp)
		return -EINVAL;
	table = of_get_property(pmp, "apple,tunable-soc-device", &len);
	index = apple_pmp_record_of_id(table, len > 0 ? len : 0, reg + 1);
	if (index < 0 || index > 63)
		return -ENOENT;
	*bit = index;
	return 0;
}

static int apple_pmp_report_bit(const struct apple_pmp_start *st,
				struct device_node *entry, u32 *bit, bool *record)
{
	return apple_pmp_report_record(st ? st->pmp : NULL, entry, bit, record);
}

/* The native PMP owns startup; this report still exclusively owns PTD votes. */
static int apple_pmp_native_records(struct apple_pmp_report *rep)
{
	struct device_node *pmp, *link;
	const u8 *table, *group, *ranges;
	const char *uuid;
	int ntable, ngroup, nranges;

	{
		struct device_node *chosen = of_find_node_by_path("/chosen");
		const char *opt = NULL;
		bool selected;

		selected = !aurora_chosen_read_string(chosen, "j613-25g83-dcpext", &opt) &&
			!strcmp(opt, "1") &&
			of_device_is_compatible(rep->dev->of_node, "apple,j613-25g83-pmp-report");
		of_node_put(chosen);
		if (!selected)
			return 0;
	}
	if (!of_machine_is_compatible("apple,j613") ||
	    !of_device_is_compatible(rep->dev->of_node, "apple,j613-25g83-pmp-report"))
		return -ENODEV;
	for_each_compatible_node(pmp, NULL, "apple,t8122-pmp-v2") {
		link = of_parse_phandle(pmp, "apple,pmp-report", 0);
		if (link != rep->dev->of_node || !of_device_is_available(pmp)) {
			of_node_put(link);
			continue;
		}
		of_node_put(link);
		if (rep->native_pmp) {
			of_node_put(pmp);
			return -EINVAL;
		}
		rep->native_pmp = of_node_get(pmp);
	}
	pmp = rep->native_pmp;
	if (!pmp || of_property_read_string(pmp, "apple,tunable-uuid", &uuid) ||
	    strcmp(uuid, "EFD60284-7C58-33A9-8522-CB3366AF6040"))
		return -EINVAL;
	table = of_get_property(pmp, "apple,tunable-soc-device", &ntable);
	group = of_get_property(pmp, "apple,tunable-soc-device-ps-group", &ngroup);
	ranges = of_get_property(pmp, "apple,tunable-ptd-range", &nranges);
	if (!table || ntable != 20 * PMP_SOC_DEVICE_SIZE || !group || ngroup != 8 ||
	    get_unaligned_le64(group) != 0x3fff0 ||
	    !apple_pmp_ranges_valid(ranges, nranges, 0x1000, 0x10800, 0x1080) ||
	    apple_pmp_record_of_id(table, ntable, 8) != 11 ||
	    apple_pmp_record_of_id(table, ntable, 9) != 12 ||
	    apple_pmp_record_of_id(table, ntable, 18) != 19 ||
	    memcmp(table + 11 * PMP_SOC_DEVICE_SIZE + 0x74, "DISP\0\0\0\0", 8) ||
	    memcmp(table + 12 * PMP_SOC_DEVICE_SIZE + 0x74, "DISPEXT\0", 8) ||
	    memcmp(table + 19 * PMP_SOC_DEVICE_SIZE + 0x74, "ANS\0\0\0\0\0", 8) ||
	    !apple_pmp_records_valid(table, ntable, BIT_ULL(11) | BIT_ULL(12) | BIT_ULL(19),
				     BIT_ULL(11) | BIT_ULL(12)))
		return -EINVAL;
	dev_dbg(rep->dev, "native26 PTD admitted: DISP11 DISPEXT12 ANS19 (no ANS ack)\n");
	return 0;
}

/* The single PMGR power state of this SoC with @label. */
static struct device_node *apple_pmp_start_domain(struct apple_pmp_report *rep,
						  const char *label)
{
	struct device_node *np, *found = NULL;
	const char *name;

	for_each_compatible_node(np, NULL, rep->offsets->pwrstate) {
		if (of_property_read_string(np, "label", &name) || strcmp(name, label))
			continue;
		if (found) {
			of_node_put(np);
			of_node_put(found);
			return NULL;
		}
		found = of_node_get(np);
	}

	return found;
}

static int apple_pmp_start_check_power(struct apple_pmp_report *rep)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(apple_pmp_start_domains); i++) {
		const char *label = apple_pmp_start_domains[i].label;
		struct device_node *np = apple_pmp_start_domain(rep, label);
		struct regmap *regmap;
		u32 offset, val;
		int ret;

		if (!np) {
			dev_err(rep->dev, "%s PMP not started: no single %s power state\n",
				rep->offsets->name, label);
			return -ENODEV;
		}
		ret = of_property_read_u32(np, "reg", &offset);
		regmap = syscon_node_to_regmap(np->parent);
		of_node_put(np);
		if (ret)
			return ret;
		if (IS_ERR(regmap))
			return PTR_ERR(regmap);
		ret = regmap_read(regmap, offset, &val);
		if (ret)
			return ret;

		if (FIELD_GET(APPLE_PMGR_PS_ACTUAL, val) != APPLE_PMGR_PS_ACTIVE) {
			dev_err(rep->dev, "%s PMP not started: %s is not powered (%#x)\n",
				rep->offsets->name, label, val);
			return -EIO;
		}
		/* The PMGR power state driver applies the floor when it probes. */
		if (apple_pmp_start_domains[i].floor &&
		    FIELD_GET(APPLE_PMGR_PS_MIN, val) != APPLE_PMGR_PS_ACTIVE) {
			dev_err(rep->dev, "%s PMP not started: the %s minimum state is not active (%#x)\n",
				rep->offsets->name, label, val);
			return -EIO;
		}
	}

	return 0;
}

static void __iomem *apple_pmp_start_map(struct apple_pmp_start *st, const char *name,
					 resource_size_t *size)
{
	struct resource res;
	void __iomem *base;
	int idx;

	idx = of_property_match_string(st->pmp, "reg-names", name);
	if (idx < 0 || of_address_to_resource(st->pmp, idx, &res))
		return NULL;
	/* The PMP driver claims these registers; only read them here. */
	base = ioremap_np(res.start, resource_size(&res));
	if (base && size)
		*size = resource_size(&res);
	return base;
}

/* The PMP CPU, which must still be halted. */
static int apple_pmp_start_check_halted(struct apple_pmp_start *st)
{
	void __iomem *asc = apple_pmp_start_map(st, "asc", NULL);
	u32 control;

	if (!asc)
		return -ENOMEM;
	control = readl(asc + PMP_ASC_CPU_CONTROL);
	iounmap(asc);
	if (control & PMP_ASC_CPU_RUN) {
		dev_err(st->rep->dev, "%s PMP not started: its CPU is already running (%#x)\n",
			st->rep->offsets->name, control);
		return -EBUSY;
	}
	return 0;
}

/* The SRAM must hold the image named by the node's tunables, and its boot arguments. */
static int apple_pmp_start_check_sram(struct apple_pmp_start *st, uuid_t *image)
{
	void __iomem *sram;
	resource_size_t sram_size;
	const char *expected;
	u32 offset, size, pos;
	u8 *args;
	uuid_t want;
	int ret = 0;

	if (of_property_read_string(st->pmp, "apple,tunable-uuid", &expected) ||
	    uuid_parse(expected, &want))
		return -EINVAL;
	sram = apple_pmp_start_map(st, "pmp", &sram_size);
	if (!sram)
		return -ENOMEM;
	if (sram_size < PMP_SRAM_BOOTARGS_SIZE + 4) {
		ret = -EINVAL;
		goto out;
	}
	/* Aligned 32-bit reads only: the SRAM is device memory. */
	for (pos = 0; pos < sizeof(image->b); pos += 4)
		put_unaligned_le32(readl(sram + PMP_SRAM_UUID + pos), image->b + pos);
	offset = readl(sram + PMP_SRAM_BOOTARGS_OFFSET);
	size = readl(sram + PMP_SRAM_BOOTARGS_SIZE);
	if (!uuid_equal(image, &want) || size < 8 || size > SZ_4K ||
	    size > sram_size || offset > sram_size - size || offset & 3) {
		ret = -EINVAL;
		goto out;
	}

	/* The boot-argument entries are packed: parse a copy. */
	args = kmalloc(size, GFP_KERNEL);
	if (!args) {
		ret = -ENOMEM;
		goto out;
	}
	memcpy_fromio(args, sram + offset, size);
	if (!apple_pmp_bootargs_valid(args, size))
		ret = -EINVAL;
	kfree(args);
out:
	iounmap(sram);
	return ret;
}

/*
 * The PMP tunables describe the PTD: the request and acknowledge ranges
 * must be where the offsets say, and each seeded device must be the one its
 * index names, acknowledged exactly when the node expects an acknowledgment.
 */
static int apple_pmp_start_check_layout(struct apple_pmp_report *rep,
					struct apple_pmp_start *st)
{
	const u8 *table;
	int len = 0;

	table = of_get_property(st->pmp, "apple,tunable-ptd-range", &len);
	if (!apple_pmp_ranges_valid(table, len > 0 ? len : 0, rep->offsets->tgt_read,
				    rep->offsets->tgt_write, rep->offsets->actual))
		return -EINVAL;

	len = 0;
	table = of_get_property(st->pmp, "apple,tunable-soc-device", &len);
	if (!apple_pmp_devices_valid(table, len > 0 ? len : 0, st->seed & ~st->record_seed,
				     st->ack & ~st->record_seed,
				     rep->offsets->devices_ordered))
		return -EINVAL;
	if (st->record_seed &&
	    !apple_pmp_records_valid(table, len > 0 ? len : 0, st->record_seed,
				     st->ack & st->record_seed))
		return -EINVAL;
	return 0;
}

/* The requests this driver seeds, from the report's always-on entries. */
static int apple_pmp_start_describe(struct apple_pmp_report *rep,
				    struct apple_pmp_start *st)
{
	struct device_node *child;
	bool record;
	u32 id;
	int ret;

	for_each_available_child_of_node(rep->dev->of_node, child) {
		if (!of_property_read_bool(child, "apple,always-on"))
			continue;
		ret = apple_pmp_report_bit(st, child, &id, &record);
		if (ret == -EINVAL)
			continue;
		if (ret || (st->seed & BIT_ULL(id))) {
			dev_err(rep->dev, "%s PMP not started: no unique request bit for %pOF\n",
				rep->offsets->name, child);
			of_node_put(child);
			return -EINVAL;
		}
		if (record)
			st->record_seed |= BIT_ULL(id);
		st->seed |= BIT_ULL(id);
		if (!of_property_read_bool(child, "apple,no-ack")) {
			st->ack |= BIT_ULL(id);
			if (!of_property_read_bool(child, "apple,defer-startup-ack"))
				st->startup_ack |= BIT_ULL(id);
		}
	}
	if (!st->seed || !st->startup_ack) {
		dev_err(rep->dev, "%s PMP not started: no acknowledged always-on report\n",
			rep->offsets->name);
		return -EINVAL;
	}
	if (apple_pmp_start_check_layout(rep, st)) {
		dev_err(rep->dev, "%s PMP not started: its tunables do not describe this PTD layout\n",
			rep->offsets->name);
		return -EINVAL;
	}
	return 0;
}

static void apple_pmp_start_finish(struct apple_pmp_start *st, int result)
{
	struct apple_pmp_report *rep = st->rep;
	const struct apple_pmp_report_offsets *offs = rep->offsets;
	unsigned long flags;
	unsigned int slot;
	u64 want = 0, val;

	scoped_guard(mutex, &apple_pmp_start_mutex) {
		if (!st->stopping)
			st->result = result;
		if (!st->stopping && !result) {
			spin_lock_irqsave(&rep->lock, flags);
			st->ready = true;
			if (!rep->defer && apple_sleep_pmp_sram_ok()) {
				u64 nonseed = rep->known & ~st->seed;

				if (nonseed & rep->shadow) {
					val = readq(rep->base + offs->tgt_read);
					val = apple_pmp_request_word(val, nonseed, rep->shadow);
					writeq(val, rep->base + offs->tgt_write);
					want = (nonseed & rep->shadow) & ~rep->no_ack;
				}
				for (slot = 0; rep->dvfs_shadow && slot < offs->dvfs_count; slot++)
					if (rep->dvfs_shadow[slot])
						writeq(rep->dvfs_shadow[slot],
						       rep->base + offs->update +
						       8 * (offs->dvfs_first + slot));
			}
			spin_unlock_irqrestore(&rep->lock, flags);
		}
		complete_all(&st->started);
	}
	if (want && !READ_ONCE(rep->crashed) &&
	    readq_poll_timeout(rep->base + offs->actual, val,
			       (val & want) == want || READ_ONCE(st->stopping) ||
			       READ_ONCE(rep->crashed),
			       1000, 1000000))
		dev_warn(rep->dev, "PMP did not acknowledge deferred requests %#llx (ack %#llx)\n",
			 want, val);
	if (result && READ_ONCE(st->enabled)) {
		const char *fallback = st->rep->offsets->fallback;

		/* J516M shares the T6031 report layout, but has its own display gate. */
		if (of_machine_is_compatible("apple,t6034") &&
		    of_machine_is_compatible("apple,j516m"))
			fallback = "chosen.aurora,t6034-dcp=0 in the boot loader's configuration";
		dev_err(st->rep->dev,
			"%s PMP start failed (%d) after the PMP was enabled: it may keep running until the next reboot. Reboot to stop it; to boot without starting it: %s, or nomodeset\n",
			st->rep->offsets->name, result, fallback);
	}
}

/* Teardown has begun: a start still in progress gives up early. */
static bool apple_pmp_start_stopping(struct apple_pmp_start *st)
{
	return READ_ONCE(st->stopping);
}

static bool apple_pmp_start_bound(struct apple_pmp_start *st)
{
	struct platform_device *pdev = of_find_device_by_node(st->pmp);
	bool bound = false;

	if (!pdev)
		return false;
	/* The device lock is held for a whole probe: never wait on it. */
	if (device_trylock(&pdev->dev)) {
		bound = device_is_bound(&pdev->dev);
		device_unlock(&pdev->dev);
	}
	put_device(&pdev->dev);
	return bound;
}

/* The PMP, and its DART and mailbox where they are still disabled. */
static int apple_pmp_start_enable(struct apple_pmp_start *st)
{
	struct device_node *nodes[3];
	unsigned int i;
	int ret = 0;

	nodes[0] = of_parse_phandle(st->pmp, "iommus", 0);
	nodes[1] = of_parse_phandle(st->pmp, "mboxes", 0);
	nodes[2] = of_node_get(st->pmp);

	of_changeset_init(&st->pmp_cs);
	for (i = 0; i < ARRAY_SIZE(nodes) && !ret; i++) {
		if (!nodes[i])
			ret = -EINVAL;
		else if (!of_device_is_available(nodes[i]))
			ret = of_changeset_update_prop_string(&st->pmp_cs, nodes[i],
							      "status", "okay");
		/* The PMP itself must not have been enabled behind this driver. */
		else if (nodes[i] == st->pmp)
			ret = -EBUSY;
	}
	/* Platform devices are created, and probed, in this order. */
	if (!ret)
		ret = of_changeset_apply(&st->pmp_cs);
	if (ret)
		of_changeset_destroy(&st->pmp_cs);

	for (i = 0; i < ARRAY_SIZE(nodes); i++)
		of_node_put(nodes[i]);
	return ret;
}

/* Every always-on entry has set its request, and nothing else is requested. */
static int apple_pmp_start_wait_seeded(struct apple_pmp_report *rep,
				       struct apple_pmp_start *st)
{
	unsigned long deadline = jiffies + msecs_to_jiffies(PMP_START_SEED_TIMEOUT_MS);
	u64 request;

	for (;;) {
		request = readq(rep->base + rep->offsets->tgt_read);
		if ((request & st->seed) == st->seed)
			return 0;
		if (time_after(jiffies, deadline))
			break;
		msleep(20);
	}
	dev_err(rep->dev, "%s PMP not started: request %#llx, expected %#llx\n",
		rep->offsets->name, request, st->seed);
	return -ETIMEDOUT;
}

/* Step 3: everything that must hold before the PMP may run. */
static int apple_pmp_start_check(struct apple_pmp_start *st, uuid_t *image)
{
	struct apple_pmp_report *rep = st->rep;
	int ret;

	if (!apple_sleep_pmp_sram_ok())
		return -EIO;
	/* The always-on entries probe after the report, once their domains do. */
	ret = apple_pmp_start_wait_seeded(rep, st);
	if (!ret)
		ret = apple_pmp_start_check_power(rep);
	if (!ret)
		ret = apple_pmp_start_check_halted(st);
	if (!ret) {
		ret = apple_pmp_start_check_sram(st, image);
		if (ret)
			dev_err(rep->dev, "%s PMP not started: its SRAM does not hold the described firmware\n",
				rep->offsets->name);
	}
	return ret;
}

static const struct apple_pmp_start_ops apple_pmp_start_hw_ops = {
	.check = apple_pmp_start_check,
	.enable = apple_pmp_start_enable,
	.bound = apple_pmp_start_bound,
};

static void apple_pmp_start_work(struct work_struct *work)
{
	struct apple_pmp_start *st = container_of(work, struct apple_pmp_start, work);
	const struct apple_pmp_start_timing *timing = st->timing;
	struct apple_pmp_report *rep = st->rep;
	u64 status = 0, request, ack = 0;
	unsigned long deadline;
	uuid_t image;
	int ret;

	ret = st->ops->check(st, &image);
	if (ret) {
		apple_pmp_start_finish(st, ret);
		return;
	}
	status = readq(rep->base + rep->offsets->status);
	request = readq(rep->base + rep->offsets->tgt_read);
	ack = readq(rep->base + rep->offsets->actual);
	if (status || request != st->seed) {
		dev_err(rep->dev, "%s PMP not started: PTD status %#llx request %#llx before start, expected request %#llx\n",
			rep->offsets->name, status, request, st->seed);
		apple_pmp_start_finish(st, -EBUSY);
		return;
	}
	dev_info(rep->dev, "PMP halted, firmware %pUb; PTD status %#llx request %#llx ack %#llx\n",
		 &image, status, request, ack);
	if (st->record_seed)
		dev_info(rep->dev, "request bits %#llx are soc-device records\n",
			 st->record_seed);

	/* From here the PMP may run, and only a reboot stops it. */
	dev_info(rep->dev, "starting the PMP with request %#llx\n", st->seed);
	ret = st->ops->enable(st);
	if (ret) {
		dev_err(rep->dev, "%s PMP not started: enabling its nodes failed: %d\n",
			rep->offsets->name, ret);
		apple_pmp_start_finish(st, ret);
		return;
	}
	WRITE_ONCE(st->enabled, true);

	/* Bound means the firmware and its endpoint are up. */
	deadline = jiffies + msecs_to_jiffies(timing->bind);
	while (!st->ops->bound(st) && time_before(jiffies, deadline) &&
	       !apple_pmp_start_stopping(st))
		msleep(50);
	if (!st->ops->bound(st)) {
		dev_err(rep->dev, "PMP driver did not bind within %u ms; display power not acknowledged\n",
			timing->bind);
		apple_pmp_start_finish(st, -ETIMEDOUT);
		return;
	}
	msleep(timing->quiet);

	deadline = jiffies + msecs_to_jiffies(timing->ready);
	do {
		status = readq(rep->base + rep->offsets->status);
		if (status == PMP_REPORT_READY || apple_pmp_start_stopping(st))
			break;
		msleep(50);
	} while (time_before(jiffies, deadline));
	if (status == PMP_REPORT_READY) {
		deadline = jiffies + msecs_to_jiffies(timing->ack);
		do {
			ack = readq(rep->base + rep->offsets->actual);
			if ((ack & st->startup_ack) == st->startup_ack ||
			    apple_pmp_start_stopping(st))
				break;
			msleep(20);
		} while (time_before(jiffies, deadline));
	}
	request = readq(rep->base + rep->offsets->tgt_read);

	if (status != PMP_REPORT_READY) {
		dev_err(rep->dev, "PMP started but not ready: PTD status %#llx request %#llx\n",
			status, request);
		ret = -ETIMEDOUT;
	} else if ((ack & st->startup_ack) != st->startup_ack) {
		dev_err(rep->dev, "PMP ready but did not acknowledge %#llx: request %#llx ack %#llx\n",
			st->startup_ack, request, ack);
		ret = -EIO;
	} else {
		dev_info(rep->dev, "PMP ready: PTD status %#llx request %#llx ack %#llx\n",
			 status, request, ack);
		ret = 0;
	}
	apple_pmp_start_finish(st, ret);
}

/*
 * For the debugfs status of a report that starts its PMP: "start" is idle
 * until a consumer asks for the PMP, then starting, ready or failed, and
 * "enabled" says whether the PMP nodes were enabled (the PMP may then run
 * until the next reboot, whatever the result).
 */
static void apple_pmp_start_show(struct seq_file *s, struct apple_pmp_start *st)
{
	const char *state;
	int result;

	scoped_guard(mutex, &apple_pmp_start_mutex) {
		result = st->result;
		if (result)
			state = "failed";
		else if (completion_done(&st->started))
			state = "ready";
		else if (st->queued)
			state = "starting";
		else
			state = "idle";
	}
	seq_printf(s, "start: %s\nstart_result: %d\nenabled: %u\n", state, result,
		   READ_ONCE(st->enabled));
}

/* No work or waiter may use the start state once the report is torn down. */
static void apple_pmp_start_drain(void *data)
{
	struct apple_pmp_start *st = data;
	unsigned int waiters;

	scoped_guard(mutex, &apple_pmp_start_mutex) {
		st->stopping = true;
		list_del(&st->list);
		st->result = -ENODEV;
		complete_all(&st->started);
		waiters = st->waiters;
	}
	/* A start in progress gives up at its next poll. */
	cancel_work_sync(&st->work);
	if (waiters)
		wait_for_completion(&st->waiters_done);
	/*
	 * A started PMP keeps running and its nodes stay enabled: there is no
	 * safe stop (see "Starting a halted PMP" above).
	 */
	of_node_put(st->pmp);
}

/*
 * A report whose PMP a display gate handed over: apple,pmp names a disabled
 * PMP node that carries this Mac's values. Any other report is left exactly
 * as it was.
 */
static int apple_pmp_start_init(struct apple_pmp_report *rep)
{
	struct device *dev = rep->dev;
	struct apple_pmp_start *st;
	struct device_node *pmp;
	int ret;

	pmp = of_parse_phandle(dev->of_node, "apple,pmp", 0);
	if (!pmp || !of_device_is_compatible(pmp, "apple,t6000-pmp-v2") ||
	    of_device_is_available(pmp) || !of_property_present(pmp, "apple,tunable-uuid")) {
		of_node_put(pmp);
		return 0;
	}

	st = devm_kzalloc(dev, sizeof(*st), GFP_KERNEL);
	if (!st) {
		of_node_put(pmp);
		return -ENOMEM;
	}
	st->rep = rep;
	st->pmp = pmp;
	st->ops = &apple_pmp_start_hw_ops;
	st->timing = &apple_pmp_start_timing;
	INIT_WORK(&st->work, apple_pmp_start_work);
	init_completion(&st->started);
	init_completion(&st->waiters_done);
	/* Stay bound if it does not check out, so consumers learn why. */
	ret = apple_pmp_start_describe(rep, st);
	if (ret) {
		st->result = ret;
		complete_all(&st->started);
	}
	scoped_guard(mutex, &apple_pmp_start_mutex)
		list_add_tail(&st->list, &apple_pmp_starts);
	ret = devm_add_action_or_reset(dev, apple_pmp_start_drain, st);
	if (ret)
		return ret;
	rep->start = st;
	if (st->result)
		return 0;
	if (rep->offsets->start_at_probe) {
		scoped_guard(mutex, &apple_pmp_start_mutex) {
			st->queued = true;
			queue_work(system_dfl_wq, &st->work);
		}
		dev_info(dev, "%s PMP handed over: requests %#llx; starting it now\n",
			 rep->offsets->name, st->seed);
		return 0;
	}
	dev_info(dev, "%s PMP handed over: requests %#llx; it starts when a consumer asks for it\n",
		 rep->offsets->name, st->seed);
	return 0;
}

/*
 * Starts the PMP if no one has yet, and waits for request bit @id to be
 * acknowledged. The caller holds a waiter on @st (st->waiters), which this
 * gives back: teardown waits for it, so @st stays valid until then.
 */
static int apple_pmp_start_wait(struct apple_pmp_start *st, u32 id,
				unsigned long timeout)
{
	u64 status, ack;
	int ret;

	scoped_guard(mutex, &apple_pmp_start_mutex) {
		if (!st->stopping && !st->result && !st->queued) {
			st->queued = true;
			queue_work(system_dfl_wq, &st->work);
		}
	}
	ret = wait_for_completion_timeout(&st->started, timeout) ? 0 : -ETIMEDOUT;
	scoped_guard(mutex, &apple_pmp_start_mutex) {
		if (st->stopping) {
			ret = -ENODEV;
		} else if (!ret) {
			if (st->result) {
				ret = st->result;
			} else if (!(st->ack & BIT_ULL(id))) {
				ret = -EINVAL;
			} else if (!apple_sleep_pmp_sram_ok()) {
				ret = -EIO;
			} else {
				status = readq(st->rep->base + st->rep->offsets->status);
				ack = readq(st->rep->base + st->rep->offsets->actual);
				ret = status == PMP_REPORT_READY && (ack & BIT_ULL(id)) ? 0 : -EIO;
			}
		}
		if (!--st->waiters && st->stopping)
			complete(&st->waiters_done);
	}
	return ret;
}

/*
 * For a report that defers requests until an independently started PMP runs:
 * check that the PMP was handed over, is running, has flushed its deferred
 * requests, and has both received and acknowledged @id.
 */
static int apple_pmp_report_defer_ready(const struct apple_pmp_report *rep, u32 id)
{
	struct device_node *pmp = of_parse_phandle(rep->dev->of_node, "apple,pmp", 0);
	bool no_pmp = pmp && (!of_device_is_available(pmp) ||
			      !apple_pmp_has_board_values(pmp));

	of_node_put(pmp);
	if (no_pmp)
		return -ENODEV;
	if (!apple_pmp_report_running(rep) || READ_ONCE(rep->defer))
		return -EIO;
	if (!(readq(rep->base + rep->offsets->tgt_read) & BIT_ULL(id)) ||
	    !(readq(rep->base + rep->offsets->actual) & BIT_ULL(id)))
		return -EIO;
	return 0;
}

/**
 * apple_pmp_report_wait_ready() - wait until a PMP report entry is acknowledged
 * @entry: report entry node whose request must be acknowledged
 * @timeout: in jiffies
 *
 * For a report whose halted PMP this driver starts (see above): the first
 * call starts it. For a report that defers requests until an independently
 * started PMP runs, check whether the PMP is running and has acknowledged
 * @entry, returning -EIO while the PMP is still starting or has not yet
 * acknowledged the request.
 *
 * Context: Process context; sleeps.
 * Return: 0 once the PMP runs and has acknowledged @entry, -EPROBE_DEFER
 * while the report driver has not probed yet, -ENODEV if no PMP was handed
 * over to this report, -EINVAL if @entry is not one of its acknowledged
 * requests, or the reason the PMP was not started or is not ready.
 */
int apple_pmp_report_wait_ready(struct device_node *entry, unsigned long timeout)
{
	struct device_node *parent;
	const struct apple_pmp_report *rep;
	struct apple_pmp_start *st = NULL, *it;
	bool record, bound = false;
	u32 id;
	int ret;

	if (!apple_sleep_pmp_sram_ok())
		return -EIO;
	parent = of_get_parent(entry);
	if (!parent || of_property_read_u32(entry, "reg", &id) || id > 63) {
		of_node_put(parent);
		return -EINVAL;
	}

	scoped_guard(mutex, &apple_pmp_start_mutex) {
		list_for_each_entry(it, &apple_pmp_starts, list) {
			if (it->rep->dev->of_node == parent) {
				st = it;
				break;
			}
		}
		if (st && !st->stopping &&
		    !apple_pmp_report_bit(st, entry, &id, &record)) {
			st->waiters++;
		} else if (st) {
			ret = st->stopping ? -ENODEV : -EINVAL;
			st = NULL;
			goto out;
		}
	}
	if (!st) {
		/* A bound report that was handed no PMP will never start one. */
		rcu_read_lock();
		list_for_each_entry_rcu(rep, &apple_pmp_reports, list) {
			if (rep->dev->of_node == parent) {
				bound = true;
				if (rep->native_pmp) {
					ret = apple_pmp_report_record(rep->native_pmp, entry, &id, &record);
					if (!ret && (!record || id != 12))
						ret = -EINVAL;
					if (!ret && (!(readq(rep->base + rep->offsets->status) & 1) ||
						    !(readq(rep->base + rep->offsets->actual) & BIT_ULL(id)) ||
						    !(readq(rep->base + rep->offsets->tgt_read) & BIT_ULL(id))))
						ret = -EIO;
					rcu_read_unlock();
					goto out;
				}
				if (rep->offsets->defer_requests) {
					ret = apple_pmp_report_defer_ready(rep, id);
					rcu_read_unlock();
					goto out;
				}
				break;
			}
		}
		rcu_read_unlock();
		ret = bound ? -ENODEV : -EPROBE_DEFER;
		goto out;
	}

	ret = apple_pmp_start_wait(st, id, timeout);
out:
	of_node_put(parent);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_pmp_report_wait_ready);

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
};

/* GPU busy state, pushed by the GPU driver on idle/busy edges. */
static struct {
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
 * Validate this boot's tables and registers. Then, where the client's power
 * request is admitted first, check that the PMP acknowledges it and that
 * nothing else holds it; otherwise make the single request read.
 */
static int pmp_floor_admit(struct pmp_floor *f)
{
	struct apple_pmp_report *rep = f->rep;
	struct resource *res;
	const u8 *dev, *rng;
	int dlen = 0, rlen = 0;
	u64 status;

	lockdep_assert_held(&f->lock);
	dev = of_get_property(f->pmp, "apple,tunable-soc-device", &dlen);
	rng = of_get_property(f->pmp, "apple,tunable-ptd-range", &rlen);
	f->why = pmp_floor_tables_check_ordered(dev, dlen > 0 ? dlen : 0, rng, rlen > 0 ? rlen : 0,
						&f->layout, rep->offsets->floor_ordered_slots);
	if (f->why)
		return -EINVAL;
	res = platform_get_resource(to_platform_device(f->dev), IORESOURCE_MEM, 0);
	if (!res || resource_size(res) < pmp_floor_layout_end(&f->layout)) {
		f->why = "report resource too small";
		return -EINVAL;
	}
	status = readq(rep->base + rep->offsets->status);
	if (status != PMP_REPORT_READY) {
		f->why = "PMP status not READY";
		return -EIO;
	}
	f->update = rep->base + pmp_floor_req_update(&f->layout);
	f->state = rep->base + pmp_floor_state_read(&f->layout, 0);
	pmp_floor_read_state(f);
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
	f->word = f->initial;
	if (!pmp_floor_initial_ok(f->initial)) {
		f->why = "PACC0 request held by another producer";
		return -EBUSY;
	}
	return 0;
}

static void pmp_floor_start_work(struct work_struct *work)
{
	struct pmp_floor *f = container_of(to_delayed_work(work), struct pmp_floor, start_work);
	u64 status;
	int ret;

	mutex_lock(&f->lock);
	if (f->stopped || f->suspended)
		goto out;
	status = apple_sleep_pmp_sram_ok() ?
		 readq(f->rep->base + f->rep->offsets->status) : 0;
	ret = status == PMP_REPORT_READY ? pmp_floor_admit(f) : -EAGAIN;
	if (ret == -EAGAIN) {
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
	if (f->admitted && !f->stopped)
		pmp_floor_read_state(f);
	held = f->held_ns + (f->gov.raised ? now - f->raised_at : 0);
	n = sysfs_emit(buf,
		"admitted=%u enabled=%u faulted=%u stopped=%u suspended=%u why=%s\n"
		"raised=%u on=%#llx word=%#llx initial=%#llx writes=%llu all=%u clients=%u confirm=%u\n"
		"dvfs_state=%#llx/%#llx/%#llx/%#llx\n"
		"raises=%llu drops=%llu rate_limited=%llu superseded=%llu\n"
		"raise_confirmed=%llu raise_unconfirmed=%llu drop_confirmed=%llu drop_unconfirmed=%llu last_confirm_us=%llu\n"
		"held_ms_total=%llu held_ms_current=%llu last_raise_reason=%u\n"
		"samples=%llu cpu_pct=%u cpu_sum=%u gpu_pct=%u reason=%u gpu_busy_ms=%llu gpu_edges=%llu\n",
		f->admitted, f->enabled, f->faulted, f->stopped, f->suspended, f->why ?: "-",
		f->gov.raised, f->on, f->word, f->initial, f->writes,
		f->all, f->all ? f->layout.clients : 1, f->confirm,
		f->resp[0], f->resp[1], f->resp[2], f->resp[3],
		f->raises, f->drops, f->gov.rate_limited, f->superseded,
		f->raise_ok, f->raise_unconfirmed, f->drop_ok, f->drop_unconfirmed,
		f->last_confirm_us,
		div_u64(held, NSEC_PER_MSEC),
		f->gov.raised ? div_u64(now - f->raised_at, NSEC_PER_MSEC) : 0, f->raise_reason,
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

static void pmp_floor_put_pmp(void *pmp)
{
	of_node_put(pmp);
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

	if (!of_property_present(dev->of_node, "apple,cpu-memory-floor"))
		return 0;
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
	ret = devm_add_action_or_reset(dev, pmp_floor_put_pmp, pmp);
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

static void apple_pmp_report_shutdown(struct platform_device *pdev)
{
	struct apple_pmp_report *rep = platform_get_drvdata(pdev);

	if (rep && rep->floor)
		pmp_floor_stop(rep->floor, "shutdown");
}

/*
 * Deep sleep entry on T6030 and T8122. On macOS 27.2 (J516s, an external display on
 * DCPEXT0), the CPU clients' DVFS requests are still up when the external DCP
 * powers down for the sleep; macOS ramps them down over the next 0.3 s, then
 * leaves the PMP alone for 0.9 s before its no-demand votes and the commit.
 * An idle Linux has had its floor at level 0 for seconds by then, and the wake
 * from such a sleep often hangs. Publish the floor here, before any device suspends; tasks
 * and the governor's freezable work are frozen, so it stays up until
 * .suspend, which runs after the display coprocessors' and publishes level 0
 * as before. The commit comes seconds later.
 */
static int apple_pmp_report_prepare(struct device *dev)
{
	struct apple_pmp_report *rep = dev_get_drvdata(dev);
	struct pmp_floor *f = rep ? rep->floor : NULL;

	if (!f || !rep->offsets->floor_through_sleep_entry || !pm_suspend_via_firmware())
		return 0;
	mutex_lock(&f->lock);
	if (f->admitted && f->enabled && !f->stopped && !f->faulted && !f->gov.raised) {
		u64 now = ktime_get_ns();

		f->gov.raised = true;
		f->sleep_raised = true;
		pmp_floor_raise(f, now);
		dev_info(f->dev, "memory floor published for the sleep entry, word %#llx\n",
			 f->word);
	}
	mutex_unlock(&f->lock);
	return 0;
}

/* A sleep that ended before .suspend: the governor drops the floor when it finds no demand. */
static void apple_pmp_report_complete(struct device *dev)
{
	struct apple_pmp_report *rep = dev_get_drvdata(dev);
	struct pmp_floor *f = rep ? rep->floor : NULL;

	if (!f)
		return;
	mutex_lock(&f->lock);
	if (f->sleep_raised) {
		f->sleep_raised = false;
		pmp_floor_queue(f);
	}
	mutex_unlock(&f->lock);
}

/* System sleep: publish level 0 first, and sample again after resume. */
static int apple_pmp_report_suspend(struct device *dev)
{
	struct apple_pmp_report *rep = dev_get_drvdata(dev);
	struct pmp_floor *f = rep ? rep->floor : NULL;

	if (!f)
		return 0;
	mutex_lock(&f->lock);
	WRITE_ONCE(f->suspended, true);
	f->sleep_raised = false;
	pmp_floor_fw_enable(f, false);
	if (f->admitted && !f->stopped)
		pmp_floor_release(f, ktime_get_ns(), "suspend");
	mutex_unlock(&f->lock);
	pmp_floor_cancel(f);
	return 0;
}

static int apple_pmp_report_resume(struct device *dev)
{
	struct apple_pmp_report *rep = dev_get_drvdata(dev);
	struct pmp_floor *f = rep ? rep->floor : NULL;

	if (!f)
		return 0;
	mutex_lock(&f->lock);
	WRITE_ONCE(f->suspended, false);
	if (!f->stopped && !f->admitted && !f->why)
		queue_delayed_work(system_freezable_power_efficient_wq, &f->start_work, 0);
	pmp_floor_prime(f);
	pmp_floor_queue(f);
	mutex_unlock(&f->lock);
	return 0;
}

static const struct dev_pm_ops apple_pmp_report_pm_ops = {
	.prepare = apple_pmp_report_prepare,
	.complete = apple_pmp_report_complete,
	SYSTEM_SLEEP_PM_OPS(apple_pmp_report_suspend, apple_pmp_report_resume)
};

/*
 * Whether to wait for the PMP to run. A report that names an enabled PMP in
 * apple,pmp whose board values the boot loader did not fill in keeps its
 * requests to itself: that PMP never starts. Any other report waits for it.
 */
static bool apple_pmp_report_pmp_handed_over(struct apple_pmp_report *rep)
{
	struct device_node *pmp = of_parse_phandle(rep->dev->of_node, "apple,pmp", 0);
	bool wait = !pmp || !of_device_is_available(pmp) ||
		    apple_pmp_has_board_values(pmp);

	if (!wait)
		dev_info(rep->dev, "%pOF was not handed over; not waiting for it\n", pmp);
	of_node_put(pmp);
	return wait;
}

static int apple_pmp_report_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	struct apple_pmp_report *rep;
	int ret;

	rep = devm_kzalloc(dev, sizeof(*rep), GFP_KERNEL);
	if (!rep)
		return -ENOMEM;

	spin_lock_init(&rep->lock);
	rep->dev = dev;
	rep->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(rep->base))
		return PTR_ERR(rep->base);
	rep->offsets = of_device_get_match_data(dev);
	if (of_property_match_string(np, "reg-names", "ane-dvfs") >= 0) {
		struct resource *res;

		if (!of_device_is_compatible(np, "apple,t6000-pmp-v2-report"))
			return -EINVAL;
		res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
		if (!res || resource_size(res) != SZ_128K)
			return -EINVAL;
		res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "ane-dvfs");
		if (!res || resource_size(res) != SZ_16K)
			return -EINVAL;
		rep->ane.dvfs = devm_ioremap_resource(dev, res);
		if (IS_ERR(rep->ane.dvfs))
			return PTR_ERR(rep->ane.dvfs);
		rep->ane.report = rep->base;
	}

	rep->defer = rep->offsets->defer_requests;
	if (rep->offsets->dvfs_count) {
		rep->dvfs_shadow = devm_kcalloc(dev, rep->offsets->dvfs_count,
						sizeof(*rep->dvfs_shadow), GFP_KERNEL);
		if (!rep->dvfs_shadow)
			return -ENOMEM;
	}
	INIT_DELAYED_WORK(&rep->ready_work, apple_pmp_report_ready_work);
	platform_set_drvdata(pdev, rep);

	ret = apple_pmp_dram_parse(dev_fwnode(dev), &rep->dram);
	if (ret && ret != -ENODATA)
		return dev_err_probe(dev, ret, "invalid DRAM description\n");
	if (!ret) {
		ret = devm_device_add_group(dev, &apple_pmp_dram_group);
		if (ret)
			return ret;
	}

	INIT_LIST_HEAD(&rep->list);
	ret = devm_add_action_or_reset(dev, apple_pmp_report_release, rep);
	if (ret)
		return ret;

	ret = apple_pmp_native_records(rep);
	if (ret)
		return dev_err_probe(dev, ret, "native26 PTD table refused\n");

	ret = pmp_floor_probe(rep);
	if (ret)
		return ret;

	/* Before the entries exist: they request by soc-device record through it. */
	if (rep->offsets->starts_pmp) {
		ret = apple_pmp_start_init(rep);
		if (ret)
			return ret;
	}

	mutex_lock(&apple_pmp_reports_lock);
	list_add_tail_rcu(&rep->list, &apple_pmp_reports);
	mutex_unlock(&apple_pmp_reports_lock);

	/* A report that comes back (rebind) takes votes again; its removal refused them. */
	if (rep->offsets == &apple_pmp_offsets_t600x)
		apple_pmp_agx_activity_resume();

	if (rep->offsets->fast_die || rep->start)
		rep->debugfs = debugfs_create_file(dev_name(dev), 0400,
						   apple_pmp_report_debugfs, rep,
						   &apple_pmp_report_status_fops);

	/* Publish the region before child power callbacks start looking it up. */
	ret = of_platform_populate(np, NULL, NULL, dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to create child devices\n");

	if (rep->defer && apple_pmp_report_pmp_handed_over(rep))
		queue_delayed_work(system_freezable_power_efficient_wq,
				   &rep->ready_work, 0);

	return 0;
}

static const struct apple_pmp_report_offsets apple_pmp_offsets_t600x = {
	.tgt_read = 0xf80,
	.tgt_write = 0x107c0,
	.update = 0x10000,
	.dvfs_first = 0x108,
	.dvfs_count = 0x28,
	.actual = 0x1000,
	.status = 0x10,
	.floor_all_clients = true,
};

static const struct apple_pmp_report_offsets apple_pmp_offsets_t602x = {
	.tgt_read = 0x2000,
	.tgt_write = 0x11000,
	.actual = 0x2080,
	.status = 0x10,
};

/*
 * T6030 (M3 Pro): the PMP node's ptd-range table names PTD entries 0x1
 * (PMP-STATUS), 0x118 (SOC-DEV-PS-REQ), 0x11c (SOC-DEV-PS-ACK), 0x120..0x12f
 * (SOC-DEV-DVFS), and 0x151 (FAST-DIE-CE, two lanes: EACC on lane 0 and
 * PACC/ANE on lane 1 per fast-die-ctrl-ce-map). Reads are 16 bytes per entry
 * from the base and writes 8 bytes per entry from base + 0x10000; PTD words
 * are read 64 bits wide.
 */
static const struct apple_pmp_report_offsets apple_pmp_offsets_t6030 = {
	.tgt_read = 0x1180,
	.tgt_write = 0x108c0,
	.update = 0x10000,
	.dvfs_first = 0x120,
	.dvfs_count = 16,
	.actual = 0x11c0,
	.status = 0x10,
	.fast_die = 0x1510,
	.fast_die_lanes = 2,
	.fast_die_wide = true,
	/* Native G15 explicitly opts into the gate's halted-PMP handoff. */
	.starts_pmp = IS_ENABLED(CONFIG_APPLE_T6030_GPU_PMP_LINK),
	.name = "T6030",
	.fallback = "chosen.aurora,t6030-dcp=0 in the boot loader's configuration",
	.pwrstate = "apple,t6030-pmgr-pwrstate",
	.devices_ordered = true,
	/*
	 * macOS 27.2 starts the J516S PMP about 3 s into its boot, before
	 * its display and GPU drivers, and the PMP runs from then on. Its
	 * sleep entry idles that running PMP. Linux's T6030 sleep needs the
	 * PMP running too, whether or not a display or GPU driver asks for it.
	 */
	.start_at_probe = true,
	.floor_through_sleep_entry = true,
	/*
	 * macOS keeps bit 16 (storage/ANS, 0x10000) set in the request word
	 * across the sleep commit; withdrawing it in suspend_late drops the
	 * word to 0 before the sleep driver's entry steps run.
	 */
	.sleep_keep = BIT_ULL(16),
};

static const struct apple_pmp_report_offsets apple_pmp_offsets_t8112 = {
	.tgt_read = 0xa00,
	.tgt_write = 0x10500,
	.actual = 0xa40,
	.status = 0x10,
	.defer_requests = true,
};

/*
 * T8122, from its ADT ptd-range: SOC-DEV-PS-REQ at PTD index 0x100 (read
 * 0x1000, update 0x10000 + 0x800), SOC-DEV-PS-ACK at 0x108 (0x1080),
 * PMP-STATUS at 0x1 (0x10). Its soc-device records are not in ID order.
 */
static const struct apple_pmp_report_offsets apple_pmp_offsets_t8122 = {
	.tgt_read = 0x1000,
	.tgt_write = 0x10800,
	.actual = 0x1080,
	.status = 0x10,
	.starts_pmp = true,
	.name = "T8122",
	.fallback = "chosen.aurora,t8122-dcp=0 in the boot loader's configuration",
	.pwrstate = "apple,t8122-pmgr-pwrstate",
	/* The sleep entry is XNU's, traced on T6030; see apple_pmp_report_prepare(). */
	.floor_through_sleep_entry = true,
};

/* The same PTD apertures; its startup belongs to the native PMP supplier. */
static const struct apple_pmp_report_offsets apple_pmp_offsets_j613_25g83 = {
	.tgt_read = 0x1000,
	.tgt_write = 0x10800,
	.actual = 0x1080,
	.status = 0x10,
	.floor_confirm = true,
};

/*
 * T6031, from the J516C ADT ptd-range: SOC-DEV-PS-REQ at PTD index 0x200
 * (read 0x2000, update 0x10000 + 0x1000), SOC-DEV-PS-ACK at 0x208 (0x2080),
 * SOC-DEV-DVFS at 0x210..0x23f (48 entries), FAST-DIE-CE at 0x270 (0x2700;
 * E, P0, P1) and PMP-STATUS at 0x1 (0x10): the T6020 apertures. Its soc-device
 * records are in ID order, as on T6030. Like T600x it has three CPU clients
 * (EACC0 or EACC, PACC0, PACC1), and a CPU memory floor is stored to each.
 */
static const struct apple_pmp_report_offsets apple_pmp_offsets_t6031 = {
	.tgt_read = 0x2000,
	.tgt_write = 0x11000,
	.update = 0x10000,
	.dvfs_first = 0x210,
	.dvfs_count = 48,
	.actual = 0x2080,
	.status = 0x10,
	.fast_die = 0x2700,
	.fast_die_lanes = 3,
	.starts_pmp = true,
	.name = "T6031",
	.fallback = "chosen.aurora,t6031-dcp=0 in the boot loader's configuration",
	.pwrstate = "apple,t6031-pmgr-pwrstate",
	.devices_ordered = true,
	.floor_ordered_slots = true,
	.floor_all_clients = true,
};

/*
 * J514M/T6034's selected ADT ptd-range has the same request (index 0x200),
 * acknowledge (0x208) and status (0x1) apertures. Its 35 soc-device records
 * are in ID order; DISP is ID 17 with ACK and ANS is ID 34 without ACK.
 * The exact T6034 display gate supplies the halted PMP and validated values.
 * The generic T6020 fallback only observes an already-running PMP.
 */
static const struct apple_pmp_report_offsets apple_pmp_offsets_t6034 = {
	.tgt_read = 0x2000,
	.tgt_write = 0x11000,
	.actual = 0x2080,
	.status = 0x10,
	.starts_pmp = true,
	.name = "T6034",
	.fallback = "chosen.aurora,t6034-dcp=0 in the boot loader's configuration",
	.pwrstate = "apple,t6031-pmgr-pwrstate",
	.devices_ordered = true,
};

/* The fast die-temperature report is the low two bytes of entry 0x1c1. */
static const struct apple_pmp_report_offsets apple_pmp_offsets_t8140 = {
	.tgt_read = 0x1880,
	.tgt_write = 0x10c40,
	.update = 0x10000,
	.dvfs_first = 0x190,
	.dvfs_count = 16,
	.actual = 0x18c0,
	.status = 0x10,
	.fast_die = 0x1c10,
	.fast_die_lanes = 2,
};

/*
 * T6040 (M4 Pro, "t6041" die): PTD entries 1 (PMP-STATUS), 480
 * (SOC-DEV-PS-REQ), 488 (SOC-DEV-PS-ACK) and 600 (fast die-temperature
 * effort: E, P0, P1). Reads are 16 bytes per entry from the base, writes 8
 * bytes per entry from base + 0x10000. macOS treats any set bit of
 * PMP-STATUS as running, and writes no request before the PMP starts.
 */
static const struct apple_pmp_report_offsets apple_pmp_offsets_t6041 = {
	.tgt_read = 0x1e00,
	.tgt_write = 0x10f00,
	.actual = 0x1e80,
	.status = 0x10,
	.fast_die = 0x2580,
	.fast_die_lanes = 3,
	.running_any = true,
	.defer_requests = true,
};

/*
 * T8132 (M4): the PMP node's ptd-range table names PTD entries 1 (PMP-STATUS),
 * 392 (SOC-DEV-PS-REQ), 400 (SOC-DEV-PS-ACK), 408..431 (SOC-DEV-DVFS) and
 * 465 (FAST-DIE-CE, two lanes). Reads are 16 bytes per entry from the base
 * and writes 8 bytes per entry from base + 0x10000. Its fast-die-ctrl-ce-map
 * puts the EACC loop on lane 0 and the PACC and ANE loops on lane 1, and the
 * clpc node's ptd-ranges include it. A boot trace of macOS under the hypervisor
 * reads FAST-DIE-CE as one 128-bit access and no PTD word 32 bits wide, so the
 * effort is read as a 64-bit word.
 */
static const struct apple_pmp_report_offsets apple_pmp_offsets_t8132 = {
	.tgt_read = 0x1880,
	.tgt_write = 0x10c40,
	.update = 0x10000,
	.dvfs_first = 408,
	.dvfs_count = 24,
	.actual = 0x1900,
	.status = 0x10,
	.fast_die = 0x1d10,
	.fast_die_lanes = 2,
	.fast_die_wide = true,
};

/*
 * T8142 (M5): PTD entries 1 (PMP-STATUS), 15 (FAST-DIE-CE: E, P),
 * 39 (SOC-DEV-PS-REQ), 47 (SOC-DEV-PS-ACK) and 55..70 (SOC-DEV-DVFS).
 * Reads are 16 bytes per entry from the base, writes 8 bytes per entry
 * from base + 0x10000.
 */
static const struct apple_pmp_report_offsets apple_pmp_offsets_t8142 = {
	.tgt_read = 0x270,
	.tgt_write = 0x10138,
	.update = 0x10000,
	.dvfs_first = 0x37,
	.dvfs_count = 16,
	.actual = 0x2f0,
	.status = 0x10,
	.fast_die = 0xf0,
	.fast_die_lanes = 2,
	.fast_die_wide = true,
	.running_any = true,
	.defer_requests = true,
};

static const struct of_device_id apple_pmp_report_of_match[] = {
	{ .compatible = "apple,j613-25g83-pmp-report", .data = &apple_pmp_offsets_j613_25g83 },
	{ .compatible = "apple,t6000-pmp-v2-report", .data = &apple_pmp_offsets_t600x },
	{ .compatible = "apple,t6020-pmp-v2-report", .data = &apple_pmp_offsets_t602x },
	{ .compatible = "apple,t6030-pmp-v2-report", .data = &apple_pmp_offsets_t6030 },
	{ .compatible = "apple,t6031-pmp-v2-report", .data = &apple_pmp_offsets_t6031 },
	{ .compatible = "apple,t6041-pmp-v2-report", .data = &apple_pmp_offsets_t6041 },
	/* T6050: the ADT's ptd-range lists T6041's entries at the same places. */
	{ .compatible = "apple,t6050-pmp-v2-report", .data = &apple_pmp_offsets_t6041 },
	{ .compatible = "apple,t6034-pmp-v2-report", .data = &apple_pmp_offsets_t6034 },
	{ .compatible = "apple,t8112-pmp-v2-report", .data = &apple_pmp_offsets_t8112 },
	{ .compatible = "apple,t8122-pmp-v2-report", .data = &apple_pmp_offsets_t8122 },
	{ .compatible = "apple,t8132-pmp-v2-report", .data = &apple_pmp_offsets_t8132 },
	{ .compatible = "apple,t8140-pmp-v2-report", .data = &apple_pmp_offsets_t8140 },
	{ .compatible = "apple,t8142-pmp-v2-report", .data = &apple_pmp_offsets_t8142 },
	/* T8152: the ADT's ptd-range lists T8142's entries at the same places. */
	{ .compatible = "apple,t8152-pmp-v2-report", .data = &apple_pmp_offsets_t8142 },
	{}
};

static struct platform_driver apple_pmp_report_driver = {
	.probe = apple_pmp_report_probe,
	.shutdown = apple_pmp_report_shutdown,
	.driver = {
		.name = "apple-pmp-report",
		.of_match_table = apple_pmp_report_of_match,
		.pm = pm_sleep_ptr(&apple_pmp_report_pm_ops),
		/* Power-domain providers are not intended for manual unbinding. */
		.suppress_bind_attrs = true,
	},
};

struct apple_pmp_report_entry {
	struct device_node *node;
	struct device_node *report_node;
	struct generic_pm_domain genpd;
	u32 id;
	/* The PMP does not acknowledge this request (a started PMP only). */
	bool no_ack;
	/* Withdrawn for system sleep (apple,release-for-sleep), and now so. */
	bool sleep_release;
	bool released;
	/*
	 * With @dvfs, the SOC-DEV-DVFS entry this soc-device's performance
	 * request lives in, and the request word written while powered.
	 */
	bool dvfs;
	u32 dvfs_entry;
	u64 dvfs_off;
	u64 dvfs_on;
	bool removed;
	struct apple_pmp_report *native_owner;
};

#define genpd_to_apple_pmp_report_entry(_genpd) \
	container_of(_genpd, struct apple_pmp_report_entry, genpd)

static int apple_pmp_report_set_state(struct apple_pmp_report *rep, u32 id,
				      bool enable, bool no_ack)
{
	u64 bit_val = BIT_ULL(id);
	u64 val;
	bool latched = true;
	unsigned long flags;
	bool ready;

	spin_lock_irqsave(&rep->lock, flags);
	if (id == PMP_ANE_ID && rep->ane.reserved) {
		spin_unlock_irqrestore(&rep->lock, flags);
		return -EBUSY;
	}
	rep->known |= bit_val;
	if (enable)
		rep->shadow |= bit_val;
	else
		rep->shadow &= ~bit_val;
	ready = !rep->defer && apple_sleep_pmp_sram_ok() &&
		(!rep->start || (rep->start->seed & bit_val) || rep->start->ready);
	if (ready) {
		val = readq(rep->base + rep->offsets->tgt_read);
		val &= ~bit_val;
		if (enable)
			val |= bit_val;
		writeq(val, rep->base + rep->offsets->tgt_write);
		if (rep->native_pmp)
			latched = !!(readq(rep->base + rep->offsets->tgt_read) & bit_val) == enable;
	}
	spin_unlock_irqrestore(&rep->lock, flags);
	if (!latched)
		return -EIO;
	if (!ready || !apple_pmp_report_running(rep) || no_ack)
		return 0;
	return readq_poll_timeout_atomic(
		rep->base + rep->offsets->actual,
		val,
		!!(val & bit_val) == !!enable,
		100,
		50000);
}

/*
 * T6001 AGX request. T2 showed that setting PS-REQ bit 9 (AGX, soc-device record 9) lifts the GPU read roof from 241 to 368 GB/s: the PMP
 * leaves memory at its idle floor for a GPU that is busy but has not asked. The GPU driver reports operations in flight
 * (apple_pmp_agx_activity_begin/end); the request is set while any operation runs and cleared agx_vote_idle_ms after the last one ends, at
 * GPU unbind and when this report goes away. The decisions are in pmp-agx-vote.h (unit tested); this is the glue.
 * On by default (pmp_report.agx_vote): it only writes while the PMP runs, so a board that leaves the PMP off is unchanged; with it off
 * nothing is written. T6000 has the same record and bit (soc-device 10, PS-REQ bit 9) as T6001.
 */
static unsigned int agx_vote_idle_ms = AGX_VOTE_IDLE_MS_DEFAULT;

static agx_ms_t apple_pmp_agx_now_ms(void)
{
	return jiffies_to_msecs(jiffies);
}

/*
 * Queue the reconcile step. agx_vote=1 on the kernel command line runs the parameter setter from parse_args(), before workqueue_init_early() has
 * created system_dfl_wq; queueing on the NULL workqueue would oops in start_kernel(). Nothing is owed then: begin() and the work function read the
 * parameter themselves, so the first GPU operation kicks.
 */
static void apple_pmp_agx_vote_kick(unsigned long delay_ms)
{
	struct workqueue_struct *wq = READ_ONCE(system_dfl_wq);

	if (!wq)
		return;
	mod_delayed_work(wq, &apple_pmp_agx_vote_work, msecs_to_jiffies(delay_ms));
}

static int apple_pmp_agx_vote_param_set(const char *val, const struct kernel_param *kp)
{
	int ret = param_set_bool(val, kp);

	if (!ret)
		apple_pmp_agx_vote_kick(0);	/* switching off clears at once, switching on votes if the GPU is busy */
	return ret;
}

static const struct kernel_param_ops apple_pmp_agx_vote_ops = {
	.set = apple_pmp_agx_vote_param_set,
	.get = param_get_bool,
};
module_param_cb(agx_vote, &apple_pmp_agx_vote_ops, &agx_vote, 0644);
MODULE_PARM_DESC(agx_vote, "T6000/T6001: set the AGX power request in the PMP report while the GPU has work in flight (default: on)");
module_param(agx_vote_idle_ms, uint, 0644);
MODULE_PARM_DESC(agx_vote_idle_ms, "Keep the AGX request this many ms after the last GPU operation ends (default: 250)");

/* Write the AGX request of the bound T6000/T6001 report: -ENODEV without one, -EAGAIN (nothing written) when the PMP does not run. */
static int apple_pmp_agx_write(bool enable, bool no_ack)
{
	struct apple_pmp_report *rep;
	int ret = -ENODEV;

	if (!of_machine_is_compatible("apple,t6000") && !of_machine_is_compatible("apple,t6001"))
		return ret;
	rcu_read_lock();
	list_for_each_entry_rcu(rep, &apple_pmp_reports, list) {
		if (rep->offsets != &apple_pmp_offsets_t600x)
			continue;
		if (enable && !(readq(rep->base + rep->offsets->status) & PMP_REPORT_READY))
			ret = -EAGAIN;
		else
			ret = apple_pmp_report_set_state(rep, APPLE_PMP_T6001_AGX_ID, enable, no_ack);
		break;
	}
	rcu_read_unlock();
	return ret;
}

/* Refuse new votes (the stopped flag), without writing anything. */
static void apple_pmp_agx_vote_stop_new(void)
{
	unsigned long flags;

	spin_lock_irqsave(&apple_pmp_agx_vote_lock, flags);
	agx_vote_refuse(&apple_pmp_agx_vote_state);
	spin_unlock_irqrestore(&apple_pmp_agx_vote_lock, flags);
}

/* Clear a request that is still set. Caller holds apple_pmp_agx_vote_mutex. */
static void apple_pmp_agx_vote_stop(void)
{
	unsigned long flags;
	bool voted;

	spin_lock_irqsave(&apple_pmp_agx_vote_lock, flags);
	voted = agx_vote_release(&apple_pmp_agx_vote_state);
	spin_unlock_irqrestore(&apple_pmp_agx_vote_lock, flags);
	if (voted)
		apple_pmp_agx_write(false, true);
}

static void apple_pmp_agx_vote_fn(struct work_struct *work)
{
	struct agx_vote *v = &apple_pmp_agx_vote_state;
	enum agx_vote_action act;
	unsigned long flags;
	agx_ms_t now, next = 0;
	int ret = 0;

	guard(mutex)(&apple_pmp_agx_vote_mutex);
	spin_lock_irqsave(&apple_pmp_agx_vote_lock, flags);
	v->enabled = READ_ONCE(agx_vote);
	v->idle_ms = READ_ONCE(agx_vote_idle_ms);
	now = apple_pmp_agx_now_ms();
	act = agx_vote_decide(v, now);
	if (act == AGX_VOTE_NONE && v->failures && !v->users && !v->voted &&
	    agx_vote_retry_reached(v, now))
		v->failures = 0;	/* the backoff fired with nobody waiting: it is spent */
	spin_unlock_irqrestore(&apple_pmp_agx_vote_lock, flags);

	if (act != AGX_VOTE_NONE) {
		const bool set = act == AGX_VOTE_SET;

		ret = apple_pmp_agx_write(set, false);
		if (ret == -ETIMEDOUT) {
			pr_err("pmp_report: AGX request %s not acknowledged, clearing\n", set ? "set" : "clear");
			apple_pmp_agx_write(false, true);
		}
		if (!set)
			ret = 0;	/* a clear is final: the state is "not voted" whatever happened */
		spin_lock_irqsave(&apple_pmp_agx_vote_lock, flags);
		agx_vote_applied(v, act, ret, now);
		next = agx_vote_next(v, apple_pmp_agx_now_ms());
		spin_unlock_irqrestore(&apple_pmp_agx_vote_lock, flags);
	} else {
		spin_lock_irqsave(&apple_pmp_agx_vote_lock, flags);
		next = agx_vote_next(v, now);
		spin_unlock_irqrestore(&apple_pmp_agx_vote_lock, flags);
	}
	if (next)
		apple_pmp_agx_vote_kick(next);
}

void apple_pmp_agx_activity_begin(void)
{
	struct agx_vote *v = &apple_pmp_agx_vote_state;
	unsigned long flags;
	agx_ms_t delay;

	spin_lock_irqsave(&apple_pmp_agx_vote_lock, flags);
	v->enabled = READ_ONCE(agx_vote);
	delay = agx_vote_begin(v, apple_pmp_agx_now_ms());
	spin_unlock_irqrestore(&apple_pmp_agx_vote_lock, flags);
	if (delay)
		apple_pmp_agx_vote_kick(delay);
}
EXPORT_SYMBOL_GPL(apple_pmp_agx_activity_begin);

void apple_pmp_agx_activity_end(void)
{
	struct agx_vote *v = &apple_pmp_agx_vote_state;
	unsigned long flags;
	agx_ms_t delay;

	spin_lock_irqsave(&apple_pmp_agx_vote_lock, flags);
	v->enabled = READ_ONCE(agx_vote);
	v->idle_ms = READ_ONCE(agx_vote_idle_ms);
	delay = agx_vote_end(v, apple_pmp_agx_now_ms());
	spin_unlock_irqrestore(&apple_pmp_agx_vote_lock, flags);
	if (delay)
		apple_pmp_agx_vote_kick(delay);
}
EXPORT_SYMBOL_GPL(apple_pmp_agx_activity_end);

/*
 * The GPU driver unbinds: clear the request now instead of waiting out the idle time, so it is never left set past the GPU's
 * power-domain release (the T6030 fix clears before it releases its vote). Process context.
 */
void apple_pmp_agx_activity_release(void)
{
	/* Stop first so that a begin() from now on cannot queue a set, then wait out a work item that already decided, then clear what it set. */
	apple_pmp_agx_vote_stop_new();
	cancel_delayed_work_sync(&apple_pmp_agx_vote_work);
	guard(mutex)(&apple_pmp_agx_vote_mutex);
	apple_pmp_agx_vote_stop();
}
EXPORT_SYMBOL_GPL(apple_pmp_agx_activity_release);

/* The GPU probes again, the report comes back or the system resumes: allow votes, and vote now if operations are already in flight. Process context. */
void apple_pmp_agx_activity_resume(void)
{
	struct agx_vote *v = &apple_pmp_agx_vote_state;
	unsigned long flags;
	bool kick;

	spin_lock_irqsave(&apple_pmp_agx_vote_lock, flags);
	v->enabled = READ_ONCE(agx_vote);
	kick = agx_vote_resume(v);
	spin_unlock_irqrestore(&apple_pmp_agx_vote_lock, flags);
	if (kick)
		apple_pmp_agx_vote_kick(0);
}
EXPORT_SYMBOL_GPL(apple_pmp_agx_activity_resume);

/*
 * System sleep: withdraw the request before the devices suspend and decide again after resume. Whether bit 9 held through s2idle costs power is not
 * measured (a held display request cost about 0.25 W on J514S), and the PMP may drop the word across sleep, which would leave voted true with nothing
 * on the wire. Clearing and re-voting covers both.
 */
static int apple_pmp_agx_pm_notify(struct notifier_block *nb, unsigned long action, void *data)
{
	switch (action) {
	case PM_SUSPEND_PREPARE:
	case PM_HIBERNATION_PREPARE:
		apple_pmp_agx_activity_release();
		break;
	case PM_POST_SUSPEND:
	case PM_POST_HIBERNATION:
		apple_pmp_agx_activity_resume();
		break;
	}
	return NOTIFY_DONE;
}

static struct notifier_block apple_pmp_agx_pm_nb = {
	.notifier_call = apple_pmp_agx_pm_notify,
};

/* Find and check the report before taking the GPU vote; optionally update it. */
static int apple_pmp_report_t6030_gfx(struct device *supplier, const bool *enable)
{
	struct apple_pmp_report *rep, *found = NULL;
	struct device_node *pmp;
	const u8 *table;
	int len = 0, ret = -ENODEV;

	if (!IS_ENABLED(CONFIG_APPLE_T6030_GPU_PMP_LINK) ||
	    !of_machine_is_compatible("apple,t6030") ||
	    !of_device_is_compatible(supplier->of_node, "apple,t6030-pmp-v2"))
		return -ENODEV;

	/* T6030's ordered soc-device ID 5 is the acknowledged AGX request. */
	table = of_get_property(supplier->of_node, "apple,tunable-soc-device", &len);
	if (!apple_pmp_devices_valid(table, len, BIT_ULL(4), BIT_ULL(4), true) ||
	    memcmp(table + 4 * PMP_SOC_DEVICE_SIZE + 116, "AGX\0\0\0\0\0", 8))
		return -EINVAL;

	rcu_read_lock();
	list_for_each_entry_rcu(rep, &apple_pmp_reports, list) {
		if (rep->offsets != &apple_pmp_offsets_t6030)
			continue;
		pmp = of_parse_phandle(rep->dev->of_node, "apple,pmp", 0);
		if (pmp == supplier->of_node) {
			of_node_put(pmp);
			if (found)
				goto out;
			found = rep;
		} else {
			of_node_put(pmp);
		}
	}
	if (found) {
		if (!apple_sleep_pmp_sram_ok() ||
		    readq(found->base + found->offsets->status) != PMP_REPORT_READY)
			ret = -EAGAIN;
		else
			ret = enable ? apple_pmp_report_set_state(found, 4, *enable, false) : 0;
	}
out:
	rcu_read_unlock();
	return ret;
}
int apple_pmp_report_check_t6030_gfx(struct device *supplier)
{
	return apple_pmp_report_t6030_gfx(supplier, NULL);
}
EXPORT_SYMBOL_GPL(apple_pmp_report_check_t6030_gfx);

/* The RTKit AGX vote alone does not enable PMP's GPU bandwidth controllers. */
int apple_pmp_report_set_t6030_gfx(struct device *supplier, bool enable)
{
	return apple_pmp_report_t6030_gfx(supplier, &enable);
}
EXPORT_SYMBOL_GPL(apple_pmp_report_set_t6030_gfx);
/*
 * One 64-bit store of the whole request word. Never read a request entry
 * back after storing it: the read retires the pending PTD update before the
 * PMP handles it, and the request is lost.
 */
static void apple_pmp_report_dvfs_write(struct apple_pmp_report *rep, u32 id,
					u32 entry, u64 val, bool enable)
{
	bool held;
	unsigned long flags;

	spin_lock_irqsave(&rep->lock, flags);
	held = rep->start && !(rep->start->seed & BIT_ULL(id)) && !rep->start->ready;
	if (held && !enable)
		rep->dvfs_shadow[entry - rep->offsets->dvfs_first] = 0;
	else
		rep->dvfs_shadow[entry - rep->offsets->dvfs_first] = val;
	if (!rep->defer && !held && apple_sleep_pmp_sram_ok())
		writeq(val, rep->base + rep->offsets->update + 8 * entry);
	spin_unlock_irqrestore(&rep->lock, flags);
}

/**
 * apple_pmp_report_set_request() - set or clear one bit of the PMP power request word of a bound report
 * @report_np: device tree node of the report region (compatible apple,t6000-pmp-v2-report and its
 *	siblings)
 * @id: bit number of the request, the index of the soc-device record, 0 to 63 (ANE0 is 10 and AGX
 *	is 9 on the T6001)
 * @enable: set or clear the bit
 * @no_ack: do not wait for the acknowledge
 *
 * One read-modify-write of the word, made under the report's lock: the same lock every report
 * entry and the AGX vote take, so requests for different bits cannot lose each other. Unless
 * @no_ack, waits (atomic poll, at most 50 ms) until the acknowledge word shows the bit as
 * requested. A PMP that does not run has nothing to acknowledge: the request is written and 0 is
 * returned, as for a report entry.
 *
 * The caller owns the bit it requests; this function does not arbitrate between callers of the
 * same bit. On the T6001 bit 9 belongs to the AGX vote (pmp_report.agx_vote) and is refused here
 * with -EBUSY. After -ETIMEDOUT the request was written but not acknowledged and stays in the
 * word: the caller must clear it (@enable false, @no_ack true) before giving up.
 *
 * Context: process context (the acknowledge wait is a busy poll of up to 50 ms).
 * Return: 0, -ENODEV if no report is bound to @report_np, -EINVAL if @id is out of range,
 * -EBUSY for the T6001 AGX bit, -ETIMEDOUT if the acknowledge did not follow.
 */
int apple_pmp_report_set_request(const struct device_node *report_np, unsigned int id,
				bool enable, bool no_ack)
{
	struct apple_pmp_report *rep;
	int ret = -ENODEV;

	if (id > 63)
		return -EINVAL;
	rcu_read_lock();
	list_for_each_entry_rcu(rep, &apple_pmp_reports, list) {
		if (rep->dev->of_node == report_np) {
			if (id == APPLE_PMP_T6001_AGX_ID && rep->offsets == &apple_pmp_offsets_t600x)
				ret = -EBUSY;	/* the AGX vote owns this bit */
			else
				ret = apple_pmp_report_set_state(rep, id, enable, no_ack);
			break;
		}
	}
	rcu_read_unlock();
	return ret;
}
EXPORT_SYMBOL_GPL(apple_pmp_report_set_request);

static int apple_pmp_report_entry_set_state(struct generic_pm_domain *genpd, bool enable)
{
	struct apple_pmp_report_entry *ent = genpd_to_apple_pmp_report_entry(genpd);
	struct apple_pmp_report *rep;
	int ret = -ENODEV;

	if (READ_ONCE(ent->removed))
		return ret;

	rcu_read_lock();
	list_for_each_entry_rcu(rep, &apple_pmp_reports, list) {
		if (rep->dev->of_node != ent->report_node)
			continue;
		/* The device request is admitted first and the level dropped first. */
		if (ent->dvfs && !enable)
			apple_pmp_report_dvfs_write(rep, ent->id, ent->dvfs_entry,
						    ent->dvfs_off, false);
		ret = apple_pmp_report_set_state(rep, ent->id, enable, ent->no_ack);
		if (ent->dvfs && enable && !ret)
			apple_pmp_report_dvfs_write(rep, ent->id, ent->dvfs_entry,
						    ent->dvfs_on, true);
		break;
	}
	rcu_read_unlock();
	return ret;
}

static struct apple_pmp_report *apple_pmp_report_of_entry(const struct device_node *entry,
							  u32 *id)
{
	struct device_node *report, *pmp;
	struct apple_pmp_report *rep, *found = NULL;
	bool record;

	report = of_get_parent(entry);
	if (!report)
		return NULL;
	list_for_each_entry_rcu(rep, &apple_pmp_reports, list) {
		if (rep->dev->of_node == report) {
			found = rep;
			break;
		}
	}
	of_node_put(report);
	if (!found)
		return NULL;
	pmp = found->native_pmp ?: (found->start ? found->start->pmp : NULL);
	if (apple_pmp_report_record(pmp, entry, id, &record) || *id >= 64)
		return NULL;

	return found;
}

/**
 * apple_pmp_report_entry_request() - set or withdraw one entry's request
 * @entry: the report entry's node
 * @enable: make the request, or withdraw it
 *
 * For a driver that switches its device's power itself around a system sleep. The
 * PMP may use a device whose request is set, so that driver withdraws the request
 * before its power goes and makes it again after its power is back. A withdrawn
 * request isn't replayed after the PMP restarts.
 *
 * Return: 0, also with no report bound or the PMP not running, or the error from
 * waiting for its acknowledgment.
 */
int apple_pmp_report_entry_request(const struct device_node *entry, bool enable)
{
	struct apple_pmp_report *rep;
	u32 id;
	int ret = 0;

	if (of_property_read_u32(entry, "reg", &id))
		return -EINVAL;

	rcu_read_lock();
	rep = apple_pmp_report_of_entry(entry, &id);
	if (rep)
		ret = apple_pmp_report_set_state(rep, id, enable, false);
	rcu_read_unlock();

	return ret;
}
EXPORT_SYMBOL_GPL(apple_pmp_report_entry_request);

/*
 * After a T6030 or T8122 wake vote, require live READY, target and acknowledge
 * before starting its firmware. The cold-start supplier wait needs only
 * READY and acknowledge.
 */
int apple_pmp_report_check_t6030_ack(const struct device_node *entry)
{
	const struct apple_pmp_report_offsets *offs;
	struct apple_pmp_report *rep;
	int ret = -ENODEV;
	u32 id;

	if (!apple_sleep_pmp_sram_ok())
		return -EIO;
	rcu_read_lock();
	rep = apple_pmp_report_of_entry(entry, &id);
	if (rep && id < 64 &&
	    (rep->offsets == &apple_pmp_offsets_t6030 ||
	     rep->offsets == &apple_pmp_offsets_t8122)) {
		u64 bit = BIT_ULL(id);

		offs = rep->offsets;
		ret = readq(rep->base + offs->status) == PMP_REPORT_READY &&
		      (readq(rep->base + offs->tgt_read) & bit) &&
		      (readq(rep->base + offs->actual) & bit) ? 0 : -EIO;
	}
	rcu_read_unlock();
	return ret;
}
EXPORT_SYMBOL_GPL(apple_pmp_report_check_t6030_ack);

/**
 * apple_pmp_report_entry_commit_owned() - mark an entry withdrawn by its driver at the commit
 * @entry: the report entry's node
 * @owned: its driver withdraws it at the sleep's commit, or no longer does
 *
 * For a device whose stop moves to the sleep's commit: a PMP that stops there too keeps the
 * request through apple_pmp_report_sleep(), until apple_pmp_report_entry_withdraw_polled().
 *
 * Return: 0, or -ENODEV with no report bound for the entry.
 */
int apple_pmp_report_entry_commit_owned(const struct device_node *entry, bool owned)
{
	struct apple_pmp_report *rep;
	unsigned long flags;
	int ret = -ENODEV;
	u32 id;

	rcu_read_lock();
	rep = apple_pmp_report_of_entry(entry, &id);
	if (rep) {
		spin_lock_irqsave(&rep->lock, flags);
		if (owned)
			rep->commit_owned |= BIT_ULL(id);
		else
			rep->commit_owned &= ~BIT_ULL(id);
		spin_unlock_irqrestore(&rep->lock, flags);
		ret = 0;
	}
	rcu_read_unlock();

	return ret;
}
EXPORT_SYMBOL_GPL(apple_pmp_report_entry_commit_owned);

/**
 * apple_pmp_report_entry_withdraw_polled() - withdraw an entry's request at the sleep's commit
 * @entry: the report entry's node
 *
 * Interrupts off, one CPU: the request goes even with requests held for the sleep, and the
 * PMP's acknowledgment is polled for while it runs. One already withdrawn returns at once.
 *
 * Return: 0, also with no report bound, or -ETIMEDOUT with no acknowledgment.
 */
int apple_pmp_report_entry_withdraw_polled(const struct device_node *entry)
{
	struct apple_pmp_report *rep;
	unsigned long flags;
	u64 bit, val;
	int ret = 0;
	u32 id;

	rcu_read_lock();
	rep = apple_pmp_report_of_entry(entry, &id);
	if (rep) {
		bit = BIT_ULL(id);
		spin_lock_irqsave(&rep->lock, flags);
		rep->known |= bit;
		rep->shadow &= ~bit;
		if (apple_sleep_pmp_sram_ok()) {
			val = readq(rep->base + rep->offsets->tgt_read);
			if (val & bit)
				writeq(val & ~bit, rep->base + rep->offsets->tgt_write);
		}
		spin_unlock_irqrestore(&rep->lock, flags);
		if (apple_pmp_report_running(rep))
			ret = readq_poll_timeout_atomic(rep->base + rep->offsets->actual, val,
							!(val & bit), 10, 50000);
	}
	rcu_read_unlock();

	return ret;
}
EXPORT_SYMBOL_GPL(apple_pmp_report_entry_withdraw_polled);

/*
 * System sleep. An external display processor's request keeps the PMP's
 * external display state up while nothing is shown, about 0.25 W in
 * suspend-to-idle on J514S. By the noirq phase every display processor has
 * suspended, its displays off and its links released or idle: withdraw such a
 * request if it is acknowledged, with one replacement write as macOS releases
 * its display requests, and assert it again before the processors resume.
 */
static int apple_pmp_report_entry_sleep(struct apple_pmp_report_entry *ent, bool release)
{
	struct apple_pmp_report *rep;
	int ret = -ENODEV;

	rcu_read_lock();
	list_for_each_entry_rcu(rep, &apple_pmp_reports, list) {
		if (rep->dev->of_node != ent->report_node)
			continue;
		if (release && (!apple_sleep_pmp_sram_ok() ||
				!(readq(rep->base + rep->offsets->status) & PMP_REPORT_READY) ||
				!(readq(rep->base + rep->offsets->actual) & BIT_ULL(ent->id))))
			ret = -EALREADY;
		else
			ret = apple_pmp_report_set_state(rep, ent->id, !release, ent->no_ack);
		break;
	}
	rcu_read_unlock();
	return ret;
}

static int apple_pmp_report_entry_suspend_noirq(struct device *dev)
{
	struct apple_pmp_report_entry *ent = dev_get_drvdata(dev);
	int ret;

	if (!ent || !ent->sleep_release || READ_ONCE(ent->removed))
		return 0;
	ret = apple_pmp_report_entry_sleep(ent, true);
	if (ret == -EALREADY)
		return 0;
	/* A withdrawal that was not acknowledged is asserted again all the same. */
	if (ret)
		dev_warn(dev, "request %u not withdrawn for sleep: %d\n", ent->id, ret);
	ent->released = true;
	return 0;
}

static int apple_pmp_report_entry_resume_noirq(struct device *dev)
{
	struct apple_pmp_report_entry *ent = dev_get_drvdata(dev);
	int ret, tries = 0;

	if (!ent || !ent->released)
		return 0;
	ent->released = false;
	/*
	 * Without the request the external display stays dark until reboot:
	 * write it again, three times at most, while the PMP does not
	 * acknowledge it in time.
	 */
	do {
		ret = apple_pmp_report_entry_sleep(ent, false);
	} while (ret == -ETIMEDOUT && ++tries < 3);
	if (ret)
		dev_err(dev, "request %u not asserted after sleep: %d\n", ent->id, ret);
	else if (tries)
		dev_warn(dev, "request %u asserted after sleep on write %d\n", ent->id,
			 tries + 1);
	return ret;
}

/*
 * Only system suspend (s2idle / S2R) withdraws release-for-sleep entries here:
 * on cold hibernation restore the PMP is still halted during .restore_noirq and
 * apple_pmp_pm_notify() replays all active report requests after PMP restarts.
 */
static const struct dev_pm_ops apple_pmp_report_entry_pm_ops = {
	.suspend_noirq = pm_sleep_ptr(apple_pmp_report_entry_suspend_noirq),
	.resume_noirq = pm_sleep_ptr(apple_pmp_report_entry_resume_noirq),
};

static int apple_pmp_report_entry_power_on(struct generic_pm_domain *genpd)
{
	return apple_pmp_report_entry_set_state(genpd, true);
}

static int apple_pmp_report_entry_power_off(struct generic_pm_domain *genpd)
{
	return apple_pmp_report_entry_set_state(genpd, false);
}

static void apple_pmp_report_entry_free(struct apple_pmp_report_entry *ent)
{
	if (ent->native_owner) {
		unsigned long flags;

		spin_lock_irqsave(&ent->native_owner->lock, flags);
		ent->native_owner->native_claimed &= ~BIT_ULL(ent->id);
		spin_unlock_irqrestore(&ent->native_owner->lock, flags);
	}

	of_node_put(ent->report_node);
	of_node_put(ent->node);
	kfree(ent->genpd.name);
	kfree(ent);
}

static void apple_pmp_report_entry_remove(struct platform_device *pdev)
{
	struct apple_pmp_report_entry *ent = platform_get_drvdata(pdev);

	WRITE_ONCE(ent->removed, true);
	of_genpd_del_provider(ent->node);
	if (pm_genpd_remove(&ent->genpd)) {
		/* The core still owns this domain. Keep its now inert storage alive. */
		dev_warn(&pdev->dev, "retaining busy power domain %s\n", ent->genpd.name);
		return;
	}
	apple_pmp_report_entry_free(ent);
}

static int apple_pmp_report_entry_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *node = dev->of_node;
	struct apple_pmp_report_entry *ent;
	struct apple_pmp_report *rep;
	struct apple_pmp_start *start;
	int ret;
	const char *name;

	ent = kzalloc_obj(*ent);
	if (!ent)
		return -ENOMEM;

	ent->node = of_node_get(node);
	ent->report_node = of_node_get(dev->parent->of_node);

	ret = of_property_read_u32(node, "reg", &ent->id);
	if (ret) {
		ret = dev_err_probe(dev, ret, "missing reg property\n");
		goto err_free;
	}
	if (ent->id >= 64) {
		ret = -EINVAL;
		goto err_free;
	}
	/* Only a report that starts its PMP requests by record, or without ack. */
	rep = dev->parent ? dev_get_drvdata(dev->parent) : NULL;
	start = rep ? rep->start : NULL;
	if (rep && rep->native_pmp) {
		unsigned long flags;
		bool record;

		ret = apple_pmp_report_record(rep->native_pmp, node, &ent->id, &record);
		if (ret || !record || (ent->id != 11 && ent->id != 12 && ent->id != 19)) {
			ret = -EINVAL;
			goto err_free;
		}
		ent->no_ack = of_property_read_bool(node, "apple,no-ack");
		if (ent->no_ack != (ent->id == 19)) {
			ret = -EINVAL;
			goto err_free;
		}
		spin_lock_irqsave(&rep->lock, flags);
		ret = rep->native_claimed & BIT_ULL(ent->id) ? -EBUSY : 0;
		if (!ret) {
			rep->native_claimed |= BIT_ULL(ent->id);
			ent->native_owner = rep;
		}
		spin_unlock_irqrestore(&rep->lock, flags);
		if (ret)
			goto err_free;
	} else if (start) {
		bool record;

		ret = apple_pmp_report_bit(start, node, &ent->id, &record);
		if (ret) {
			ret = dev_err_probe(dev, ret, "no request bit (reg, soc-device record)\n");
			goto err_free;
		}
		ent->no_ack = of_property_read_bool(node, "apple,no-ack");
	} else {
		ent->no_ack = of_property_read_bool(node, "apple,no-ack");
	}
	ent->sleep_release = of_property_read_bool(node, "apple,release-for-sleep");
	if (of_property_present(node, "apple,dvfs")) {
		u32 class_levels[PMP_DVFS_CLASS_CELLS_MAX];
		u32 off_levels[PMP_DVFS_CLASS_CELLS_MAX];
		u32 request_class;
		u32 dvfs[2];
		int cells = 0, i;

		ret = of_property_read_u32_array(node, "apple,dvfs", dvfs, 2);
		if (ret || of_property_count_u32_elems(node, "apple,dvfs") != 2) {
			ret = dev_err_probe(dev, -EINVAL, "invalid apple,dvfs\n");
			goto err_free;
		}
		if (of_property_present(node, "apple,dvfs-request-levels")) {
			if (of_property_present(node, "apple,dvfs-request-class")) {
				ret = dev_err_probe(dev, -EINVAL,
						    "both DVFS request-class properties present\n");
				goto err_free;
			}
			cells = of_property_count_u32_elems(node,
						     "apple,dvfs-request-levels");
			if (cells <= 0 || cells > (int)ARRAY_SIZE(class_levels) ||
			    of_property_read_u32_array(node, "apple,dvfs-request-levels",
						       class_levels, cells)) {
				ret = dev_err_probe(dev, -EINVAL,
						    "invalid apple,dvfs-request-levels\n");
				goto err_free;
			}
		} else if (of_property_present(node, "apple,dvfs-request-class")) {
			if (of_property_read_u32(node, "apple,dvfs-request-class",
						 &request_class)) {
				ret = dev_err_probe(dev, -EINVAL,
						    "invalid apple,dvfs-request-class\n");
				goto err_free;
			}
			/* Legacy DTs put their only class level in apple,dvfs[1]. */
			class_levels[0] = request_class;
			class_levels[1] = dvfs[1];
			cells = 2;
			dvfs[1] = 0;
		}
		/* Releasing the request writes the same classes at level 0. */
		for (i = 0; i < cells; i += 2) {
			off_levels[i] = class_levels[i];
			off_levels[i + 1] = 0;
		}
		if (!rep || !rep->offsets->update ||
		    dvfs[0] < rep->offsets->dvfs_first ||
		    dvfs[0] >= rep->offsets->dvfs_first + rep->offsets->dvfs_count ||
		    !apple_pmp_dvfs_word(0, off_levels, cells, &ent->dvfs_off) ||
		    !apple_pmp_dvfs_word(dvfs[1], class_levels, cells, &ent->dvfs_on)) {
			ret = dev_err_probe(dev, -EINVAL, "invalid apple,dvfs\n");
			goto err_free;
		}
		ent->dvfs = true;
		ent->dvfs_entry = dvfs[0];
	}

	ret = of_property_read_string(node, "label", &name);
	if (ret < 0) {
		ret = dev_err_probe(dev, ret, "missing label property\n");
		goto err_free;
	}
	ent->genpd.name = kstrdup(name, GFP_KERNEL);
	if (!ent->genpd.name) {
		ret = -ENOMEM;
		goto err_free;
	}

	if (ent->no_ack && rep) {
		unsigned long flags;

		spin_lock_irqsave(&rep->lock, flags);
		rep->no_ack |= BIT_ULL(ent->id);
		spin_unlock_irqrestore(&rep->lock, flags);
	}

	if (of_property_read_bool(node, "apple,always-on")) {
		ent->genpd.flags |= GENPD_FLAG_ACTIVE_WAKEUP;
		if (rep) {
			unsigned long flags;

			spin_lock_irqsave(&rep->lock, flags);
			rep->always_on |= BIT_ULL(ent->id);
			spin_unlock_irqrestore(&rep->lock, flags);
		}
		ret = apple_pmp_report_entry_set_state(&ent->genpd, true);
		if (ret && ent->native_owner)
			goto err_free;
		/* Native DCPEXT keeps its resident producer and request through s2idle. */
		if (ent->native_owner && ent->id == 12) {
			ent->genpd.flags |= GENPD_FLAG_ALWAYS_ON;
			ent->sleep_release = false;
		}
	}
	/*
	 * A consumer whose firmware keeps running through a system sleep puts itself on the
	 * wakeup path, as a PMGR state's consumer does for apple,sleep-wakeup-path. Keep the
	 * entry on with it then, and with the entry its parent power states: powered off in the
	 * noirq phase, they would take the firmware's power while it runs.
	 */
	if (of_property_read_bool(node, "apple,sleep-wakeup-path"))
		ent->genpd.flags |= GENPD_FLAG_ACTIVE_WAKEUP;

	ent->genpd.power_on = apple_pmp_report_entry_power_on;
	ent->genpd.power_off = apple_pmp_report_entry_power_off;
	/*
	 * An entry that is the parent of PMGR power states (which are IRQ safe)
	 * must be IRQ safe too. Setting the state takes a spinlock and polls
	 * the acknowledgment atomically, so it may be called with IRQs off.
	 */
	if (of_property_read_bool(node, "apple,irq-safe"))
		ent->genpd.flags |= GENPD_FLAG_IRQ_SAFE;

	ret = pm_genpd_init(&ent->genpd, NULL,
			    !(ent->genpd.flags & GENPD_FLAG_ALWAYS_ON));
	if (ret) {
		ret = dev_err_probe(dev, ret, "pm_genpd_init failed\n");
		goto err_free;
	}

	ret = of_genpd_add_subdomains(node, &ent->genpd);
	if (ret) {
		ret = dev_err_probe(dev, ret, "failed to add to parent power domains\n");
		goto err_remove_domain;
	}

	ret = of_genpd_add_provider_simple(node, &ent->genpd);
	if (ret) {
		ret = dev_err_probe(dev, ret, "of_genpd_add_provider_simple failed\n");
		goto err_remove_domain;
	}

	pm_genpd_remove_device(dev);
	platform_set_drvdata(pdev, ent);

	return 0;
err_remove_domain:
	WRITE_ONCE(ent->removed, true);
	if (pm_genpd_remove(&ent->genpd)) {
		dev_warn(dev, "retaining busy power domain %s\n", ent->genpd.name);
		return ret;
	}
err_free:
	apple_pmp_report_entry_free(ent);
	return ret;
}

static const struct of_device_id apple_pmp_report_entry_of_match[] = {
	{ .compatible = "apple,t6000-pmp-v2-report-entry" },
	{ .compatible = "apple,t8140-pmp-v2-report-entry" },
	{}
};

static struct platform_driver apple_pmp_report_entry_driver = {
	.probe = apple_pmp_report_entry_probe,
	.remove = apple_pmp_report_entry_remove,
	.driver = {
		.name = "apple-pmp-report-entry",
		.of_match_table = apple_pmp_report_entry_of_match,
		.pm = pm_sleep_ptr(&apple_pmp_report_entry_pm_ops),
		/* Power-domain providers are not intended for manual unbinding. */
		.suppress_bind_attrs = true,
	},
};

MODULE_DEVICE_TABLE(of, apple_pmp_report_of_match);
MODULE_DEVICE_TABLE(of, apple_pmp_report_entry_of_match);

static int __init apple_pmp_report_init(void)
{
	register_pm_notifier(&apple_pmp_agx_pm_nb);
	apple_pmp_report_debugfs = debugfs_create_dir("apple-pmp-report", NULL);
	platform_driver_register(&apple_pmp_report_entry_driver);
	platform_driver_register(&apple_pmp_report_driver);
	return 0;
}

static void __exit apple_pmp_report_exit(void)
{
	unregister_pm_notifier(&apple_pmp_agx_pm_nb);
	debugfs_remove_recursive(apple_pmp_report_debugfs);
	platform_driver_unregister(&apple_pmp_report_entry_driver);
	platform_driver_unregister(&apple_pmp_report_driver);
}

module_init(apple_pmp_report_init);
module_exit(apple_pmp_report_exit);

MODULE_DESCRIPTION("PMP power state reporting driver for Apple SoCs");
MODULE_LICENSE("Dual MIT/GPL");

#if IS_ENABLED(CONFIG_APPLE_PMP_REPORT_START_KUNIT_TEST)
#include "pmp-report-start-test.c"
#endif
