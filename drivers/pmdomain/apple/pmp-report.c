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

#if IS_ENABLED(CONFIG_APPLE_PMP_REPORT_START_KUNIT_TEST)
#include <kunit/static_stub.h>
#endif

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
	/* Pre-replay hardware bits captured when deferred requests are flushed. */
	u64 replayed_orig, replayed_mask;
	/* The request word when a system sleep stopped the PMP. */
	u64 sleep_request;
	/* The last SOC-DEV-DVFS word written to each entry, 0 if none. */
	u64 *dvfs_shadow;
	unsigned int polls;
	struct delayed_work ready_work;
#if IS_ENABLED(CONFIG_APPLE_PMP_REPORT_START_KUNIT_TEST)
	u64 ready_want;
#endif
	struct device_node *native_pmp;
	u64 native_claimed;
	/* CPU memory-floor owner (apple,cpu-memory-floor), else NULL. */
	struct pmp_floor *floor;
	/* T6050: the boot-time PTD entries (apple,ptd-boot) are written */
	bool t6050_boot_done;
	/* Mapped size of the primary report resource. */
	resource_size_t reg_size;
	/* Set when apple_pmp reports a firmware crash; SRAM status may stay stale. */
	bool crashed;
};

/* A crash or deep-sleep SRAM loss can leave READY and ACK words latched. */
static bool apple_pmp_report_fw_valid(const struct apple_pmp_report *rep)
{
	return !READ_ONCE(rep->crashed) && apple_sleep_pmp_sram_ok();
}

static bool apple_pmp_report_running(const struct apple_pmp_report *rep)
{
	u64 status;

	if (!apple_pmp_report_fw_valid(rep))
		return false;
	status = readq(rep->base + rep->offsets->status);
	if (!apple_pmp_report_fw_valid(rep))
		return false;

	return rep->offsets->running_any ? status : status & PMP_REPORT_READY;
}

static bool apple_pmp_report_ready_ack(const struct apple_pmp_report *rep,
				       u32 id, bool exact_status, bool need_tgt)
{
	u64 bit = BIT_ULL(id);
	u64 status, actual, tgt = bit;

	if (!apple_pmp_report_fw_valid(rep))
		return false;
	status = readq(rep->base + rep->offsets->status);
	if (need_tgt)
		tgt = readq(rep->base + rep->offsets->tgt_read);
	actual = readq(rep->base + rep->offsets->actual);
	if (!apple_pmp_report_fw_valid(rep))
		return false;
	if (exact_status ? status != PMP_REPORT_READY : !(status & PMP_REPORT_READY))
		return false;

	return (tgt & bit) && (actual & bit);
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
struct apple_pmp_agx_ctrl {
	struct agx_vote state;
	spinlock_t lock;	/* Protects state and work arming. */
	/* Serializes release/resume lifecycle transitions; never acquired by the worker. */
	struct mutex lifecycle_mutex;
	/* Serializes the vote work and release MMIO teardown. */
	struct mutex vote_mutex;
	struct delayed_work work;
};
static void apple_pmp_agx_vote_fn(struct work_struct *work);
static struct apple_pmp_agx_ctrl apple_pmp_agx = {
	.state = { .idle_ms = AGX_VOTE_IDLE_MS_DEFAULT },
	.lock = __SPIN_LOCK_UNLOCKED(apple_pmp_agx.lock),
	.lifecycle_mutex = __MUTEX_INITIALIZER(apple_pmp_agx.lifecycle_mutex),
	.vote_mutex = __MUTEX_INITIALIZER(apple_pmp_agx.vote_mutex),
	.work = __DELAYED_WORK_INITIALIZER(apple_pmp_agx.work,
					   apple_pmp_agx_vote_fn, 0),
};

static void apple_pmp_agx_publish_report(struct apple_pmp_report *rep);
static void apple_pmp_agx_unpublish_report(struct apple_pmp_report *rep);

/* Bound report regions, protected by RCU until managed teardown drains readers. */
static LIST_HEAD(apple_pmp_reports);
static DEFINE_MUTEX(apple_pmp_reports_lock);

static struct apple_pmp_report *
apple_pmp_report_find_locked(const struct device_node *np)
{
	struct apple_pmp_report *rep;

	lockdep_assert_held(&apple_pmp_reports_lock);
	list_for_each_entry(rep, &apple_pmp_reports, list)
		if (rep->dev->of_node == np)
			return rep;

	return NULL;
}

static struct apple_pmp_report *
apple_pmp_report_find_rcu(const struct device_node *np)
{
	struct apple_pmp_report *rep;

	list_for_each_entry_rcu(rep, &apple_pmp_reports, list)
		if (rep->dev->of_node == np)
			return rep;

	return NULL;
}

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
	rep = apple_pmp_report_find_locked(np);
	if (rep)
		ret = !rep->ane.dvfs ? -EOPNOTSUPP :
		      (rep->ane_owner || rep->ane.reserved) ? -EBUSY : 0;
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
	rep = apple_pmp_report_find_locked(np);
	if (!rep)
		goto out;
	if (!rep->ane.dvfs) {
		ret = -EOPNOTSUPP;
		goto out;
	}
	if (rep->ane_owner && rep->ane_owner != owner) {
		ret = -EBUSY;
		goto out;
	}
	if (level && !apple_pmp_report_running(rep)) {
		ret = -EAGAIN;
		goto out;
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
			goto out;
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
out:
	if (rep)
		*held = rep->ane_owner == owner;
	mutex_unlock(&apple_pmp_reports_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_pmp_report_ane_perf);

static struct dentry *apple_pmp_report_debugfs;

enum apple_pmp_effort_step {
	PMP_EFFORT_BEFORE_READ,
	PMP_EFFORT_AFTER_READ,
};

static void apple_pmp_effort_step(enum apple_pmp_effort_step step)
{
#if IS_ENABLED(CONFIG_APPLE_PMP_REPORT_START_KUNIT_TEST)
	KUNIT_STATIC_STUB_REDIRECT(apple_pmp_effort_step, step);
#endif
}

static u32 apple_pmp_report_fast_die_word(const struct apple_pmp_report *rep)
{
	void __iomem *reg = rep->base + rep->offsets->fast_die;
	u32 word;

	word = rep->offsets->fast_die_wide ? lower_32_bits(readq(reg)) : readl(reg);
	apple_pmp_effort_step(PMP_EFFORT_AFTER_READ);
	return word;
}

static int apple_pmp_report_read_effort_lane(const struct apple_pmp_report *rep,
					     unsigned int lane, u8 *effort)
{
	const struct apple_pmp_report_offsets *offs = rep->offsets;
	u32 word;

	if (!offs->fast_die)
		return -EOPNOTSUPP;
	if (lane >= offs->fast_die_lanes)
		return -EINVAL;
	if (!apple_pmp_report_running(rep))
		return -EAGAIN;

	word = apple_pmp_report_fast_die_word(rep);
	if (!apple_pmp_report_fw_valid(rep))
		return -EAGAIN;

	*effort = word >> (lane * BITS_PER_BYTE);
	return 0;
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
	const struct apple_pmp_report *rep;
	int ret = -EPROBE_DEFER;

	rcu_read_lock();
	rep = apple_pmp_report_find_rcu(np);
	if (rep)
		ret = apple_pmp_report_read_effort_lane(rep, lane, effort);
	rcu_read_unlock();

	return ret;
}
EXPORT_SYMBOL_GPL(apple_pmp_report_fast_die_effort);

static void apple_pmp_start_show(struct seq_file *s, struct apple_pmp_start *st);
static void apple_pmp_start_stop(struct apple_pmp_start *st);
static bool apple_pmp_start_holding_nonseed(const struct apple_pmp_start *st, u64 *seed);

static bool apple_pmp_effort_sram_ok(void)
{
#if IS_ENABLED(CONFIG_APPLE_PMP_REPORT_START_KUNIT_TEST)
	KUNIT_STATIC_STUB_REDIRECT(apple_pmp_effort_sram_ok);
#endif
	return apple_sleep_pmp_sram_ok();
}

/* A crash can leave READY and the effort word latched in SRAM. */
static bool apple_pmp_report_effort_valid(const struct apple_pmp_report *rep)
{
	return !READ_ONCE(rep->crashed) && apple_pmp_effort_sram_ok();
}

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
	apple_pmp_effort_step(PMP_EFFORT_BEFORE_READ);
	/* The start mutex may have blocked us since the status read. */
	if (!running || !offs->fast_die || !apple_pmp_report_effort_valid(rep))
		return 0;

	effort = apple_pmp_report_fast_die_word(rep);
	if (!apple_pmp_report_effort_valid(rep))
		return 0;
	for (lane = 0; lane < offs->fast_die_lanes; lane++)
		seq_printf(s, "lane%u: %u\n", lane,
			   (effort >> (lane * BITS_PER_BYTE)) & 0xff);

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(apple_pmp_report_status);

static void apple_pmp_report_release(void *data)
{
	struct apple_pmp_report *rep = data;

	/* Withdraw startup discoverability and drain waiters/work while storage stays alive. */
	if (rep->start)
		apple_pmp_start_stop(rep->start);
	cancel_delayed_work_sync(&rep->ready_work);
	/* Withdraw child providers while their power callbacks can still use MMIO. */
	of_platform_depopulate(rep->dev);
	if (rep->offsets == &apple_pmp_offsets_t600x) {
		apple_pmp_agx_unpublish_report(rep);
	} else {
		mutex_lock(&apple_pmp_reports_lock);
		if (!list_empty(&rep->list))
			list_del_rcu(&rep->list);
		mutex_unlock(&apple_pmp_reports_lock);
	}
	synchronize_rcu();
	/* The debugfs proxy drains active reads and rejects subsequent accesses. */
	debugfs_remove(rep->debugfs);
}

/*
 * T6050: the PTD entries the PMP's memory-cache channel and PPM-TO-SMC need at boot, which no
 * Linux driver otherwise writes, from the DT (apple,ptd-boot: entry and value pairs, where the
 * boot loader puts them). An entry is written at the update page (+0x10000, 8 bytes each) and
 * read at the read aperture (16 bytes each). Entry 0xfff waits for the channel's echo of the
 * value in the entry apple,ptd-echo-entry names; entry 0xffe reads the entry the value names.
 */
#define PTD_W(e)		PMP_FLOOR_UPDATE(e)
#define PTD_R(e)		PMP_FLOOR_READ(e)
#define T6050_PTD_WAIT		0xfff
#define T6050_PTD_READ		0xffe
#define T6050_PTD_ENTRIES	0x400
#define T6050_MC_FIRST_MS	3000
#define T6050_MC_STEP_MS	100

static bool apple_pmp_t6050_boot_in_bounds(const struct apple_pmp_report *rep,
					   const u64 *seq, int n, u32 echo)
{
	int i;

	for (i = 0; i < n; i += 2) {
		u64 e = seq[i], want = seq[i + 1];
		u64 end;

		if (e == T6050_PTD_WAIT) {
			if (echo >= T6050_PTD_ENTRIES)
				continue;
			end = PTD_R(echo) + sizeof(u64);
		} else if (e == T6050_PTD_READ && want < T6050_PTD_ENTRIES) {
			end = PTD_R(want) + sizeof(u64);
		} else if (e < T6050_PTD_ENTRIES) {
			end = PTD_W(e) + sizeof(u64);
		} else {
			continue;
		}
		if (end > rep->reg_size)
			return false;
	}
	return true;
}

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
	if (!apple_pmp_t6050_boot_in_bounds(rep, seq, n, echo)) {
		dev_warn(rep->dev, "PTD boot entries exceed report aperture (%pa): skipped\n",
			 &rep->reg_size);
		goto out;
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
 * Write the whole SOC-DEV-DVFS word once. Reading the entry back would
 * retire the pending update before the PMP has handled it.
 */
static void apple_pmp_report_write_dvfs(struct apple_pmp_report *rep, u32 entry, u64 word)
{
	lockdep_assert_held(&rep->lock);
	writeq(word, rep->base + rep->offsets->update + sizeof(word) * entry);
}

/*
 * Replay after power requests. Zero means no update. Even a request for
 * level zero has PMP_DVFS_VALID set.
 */
static void apple_pmp_report_replay_dvfs(struct apple_pmp_report *rep)
{
	const struct apple_pmp_report_offsets *offs = rep->offsets;
	unsigned int i;

	lockdep_assert_held(&rep->lock);
	if (!rep->dvfs_shadow)
		return;

	for (i = 0; i < offs->dvfs_count; i++)
		if (rep->dvfs_shadow[i])
			apple_pmp_report_write_dvfs(rep, offs->dvfs_first + i,
						    rep->dvfs_shadow[i]);
}

static u64 apple_pmp_report_replay_word_locked(struct apple_pmp_report *rep,
					       u64 orig, u64 mask, u64 shadow)
{
	rep->replayed_orig = (rep->replayed_orig & ~mask) | (orig & mask);
	rep->replayed_mask |= mask;
	return apple_pmp_request_word(orig, mask, shadow);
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
	val = apple_pmp_report_replay_word_locked(rep, val, rep->known, rep->shadow);
	writeq(val, rep->base + offs->tgt_write);
	apple_pmp_report_replay_dvfs(rep);
	want = rep->shadow & ~rep->no_ack;
#if IS_ENABLED(CONFIG_APPLE_PMP_REPORT_START_KUNIT_TEST)
	rep->ready_want = want;
#endif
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
	u64 val, want, seed;

	mutex_lock(&apple_pmp_reports_lock);
	list_for_each_entry(rep, &apple_pmp_reports, list) {
		const struct apple_pmp_report_offsets *offs = rep->offsets;

		if (!apple_pmp_report_of(rep, pmp) || !apple_sleep_pmp_sram_ok())
			continue;
		spin_lock_irqsave(&rep->lock, flags);
		val = lost_power ? rep->sleep_request : readq(rep->base + offs->tgt_read);
		if (apple_pmp_start_holding_nonseed(rep->start, &seed)) {
			val = apple_pmp_report_replay_word_locked(rep, val,
								  rep->known & seed,
								  rep->shadow & seed);
			writeq(val, rep->base + offs->tgt_write);
			want = rep->shadow & seed & ~rep->no_ack;
		} else {
			val = apple_pmp_report_replay_word_locked(rep, val,
								  rep->known,
								  rep->shadow);
			writeq(val, rep->base + offs->tgt_write);
			apple_pmp_report_replay_dvfs(rep);
			want = rep->shadow & ~rep->no_ack;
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

/* The unique legacy 14.x report linked to @supplier and its DISP request (reg 7). */
static int apple_pmp_report_wait_disp_14(struct device *supplier,
					 const char *report_compat,
					 unsigned int timeout_ms)
{
	struct device_node *np, *report = NULL, *pmp, *entry;
	int ret;

	for_each_compatible_node(np, NULL, report_compat) {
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

/* The existing display domain seeds DISP; require its READY and ACK before AGX. */
static int apple_pmp_report_wait_t6030_14(struct device *supplier, unsigned int timeout_ms)
{
	if (!IS_ENABLED(CONFIG_APPLE_T6030_GPU_PMP_LINK) ||
	    !of_device_is_compatible(supplier->of_node, "apple,t6030-pmp-v2"))
		return -ENODEV;

	return apple_pmp_report_wait_disp_14(supplier, "apple,t6030-pmp-v2-report",
					     timeout_ms);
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
	if (!IS_ENABLED(CONFIG_APPLE_T8122_GPU_PMP_LINK))
		return -ENODEV;

	return apple_pmp_report_wait_disp_14(supplier, "apple,t8122-pmp-v2-report",
					     timeout_ms);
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
	if (!rep) {
		ret = -EPROBE_DEFER;
	} else if (!apple_pmp_report_fw_valid(rep)) {
		ret = -EIO;
	} else {
		ret = readq_poll_timeout(rep->base + rep->offsets->status, status,
					 !apple_pmp_report_fw_valid(rep) ||
					 (t8132 ? (status & PMP_REPORT_READY) :
						  status == PMP_REPORT_READY),
					 1000, timeout_ms * 1000);
		if (!ret && !apple_pmp_report_fw_valid(rep))
			ret = -EIO;
	}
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
	const struct apple_pmp_start_ops *ops;
	const struct apple_pmp_start_timing *timing;
	struct work_struct work;
	bool queued;
	bool enabling;
	/* The PMP nodes were enabled: the PMP may run, until the next reboot. */
	bool enabled;
	/* Start succeeded and non-seed requests may be written (protected by rep->lock). */
	bool ready;
	struct completion started;
	struct completion enable_done;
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
	struct device_node *pmp, *link, *found = NULL;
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
		if (found) {
			of_node_put(pmp);
			of_node_put(found);
			return -EINVAL;
		}
		found = of_node_get(pmp);
	}
	if (!found || of_property_read_string(found, "apple,tunable-uuid", &uuid) ||
	    strcmp(uuid, "EFD60284-7C58-33A9-8522-CB3366AF6040")) {
		of_node_put(found);
		return -EINVAL;
	}
	table = of_get_property(found, "apple,tunable-soc-device", &ntable);
	group = of_get_property(found, "apple,tunable-soc-device-ps-group", &ngroup);
	ranges = of_get_property(found, "apple,tunable-ptd-range", &nranges);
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
				     BIT_ULL(11) | BIT_ULL(12))) {
		of_node_put(found);
		return -EINVAL;
	}
	rep->native_pmp = found;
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
					val = apple_pmp_report_replay_word_locked(rep, val,
										  nonseed,
										  rep->shadow);
					writeq(val, rep->base + offs->tgt_write);
					want = (nonseed & rep->shadow) & ~rep->no_ack;
				}
				apple_pmp_report_replay_dvfs(rep);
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
	if (result && READ_ONCE(st->enabled))
		dev_err(st->rep->dev,
			"%s PMP start failed (%d) after the PMP was enabled: it may keep running until the next reboot. Reboot to stop it; to boot without starting it: %s, or nomodeset\n",
			st->rep->offsets->name, result, st->rep->offsets->fallback);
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
	struct of_changeset cs;
	struct device_node *nodes[3];
	unsigned int i;
	int ret = 0;

	nodes[0] = of_parse_phandle(st->pmp, "iommus", 0);
	nodes[1] = of_parse_phandle(st->pmp, "mboxes", 0);
	nodes[2] = of_node_get(st->pmp);

	of_changeset_init(&cs);
	for (i = 0; i < ARRAY_SIZE(nodes) && !ret; i++) {
		if (!nodes[i])
			ret = -EINVAL;
		else if (!of_device_is_available(nodes[i]))
			ret = of_changeset_update_prop_string(&cs, nodes[i],
							      "status", "okay");
		/* The PMP itself must not have been enabled behind this driver. */
		else if (nodes[i] == st->pmp)
			ret = -EBUSY;
	}
	/* Platform devices are created, and probed, in this order. */
	if (!ret)
		ret = of_changeset_apply(&cs);
	of_changeset_destroy(&cs);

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
		if (apple_pmp_start_stopping(st))
			return -ENODEV;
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

	/*
	 * From here the PMP may run, and only a reboot stops it.
	 * Commit to enabling under apple_pmp_start_mutex before dropping it
	 * around st->ops->enable(), which applies an OF changeset and probes
	 * devices. apple_pmp_start_stop() waits on enable_done if enabling is
	 * already committed, and prevents enable once stopping is set.
	 */
	scoped_guard(mutex, &apple_pmp_start_mutex) {
		if (st->stopping)
			return;
		st->enabling = true;
	}
	dev_info(rep->dev, "starting the PMP with request %#llx\n", st->seed);
	ret = st->ops->enable(st);
	scoped_guard(mutex, &apple_pmp_start_mutex) {
		if (!ret)
			WRITE_ONCE(st->enabled, true);
		st->enabling = false;
		complete_all(&st->enable_done);
	}
	if (ret) {
		dev_err(rep->dev, "%s PMP not started: enabling its nodes failed: %d\n",
			rep->offsets->name, ret);
		apple_pmp_start_finish(st, ret);
		return;
	}
	if (apple_pmp_start_stopping(st))
		return;

	/* Bound means the firmware and its endpoint are up. */
	deadline = jiffies + msecs_to_jiffies(timing->bind);
	while (!st->ops->bound(st) && time_before(jiffies, deadline) &&
	       !apple_pmp_start_stopping(st))
		usleep_range(5000, 10000);
	if (apple_pmp_start_stopping(st))
		return;
	if (!st->ops->bound(st)) {
		dev_err(rep->dev, "PMP driver did not bind within %u ms; display power not acknowledged\n",
			timing->bind);
		apple_pmp_start_finish(st, -ETIMEDOUT);
		return;
	}
	msleep(timing->quiet);
	if (apple_pmp_start_stopping(st))
		return;

	deadline = jiffies + msecs_to_jiffies(timing->ready);
	do {
		if (!apple_pmp_report_fw_valid(rep)) {
			status = 0;
			break;
		}
		status = readq(rep->base + rep->offsets->status);
		if (!apple_pmp_report_fw_valid(rep)) {
			status = 0;
			break;
		}
		if (status == PMP_REPORT_READY || apple_pmp_start_stopping(st))
			break;
		usleep_range(5000, 10000);
	} while (time_before(jiffies, deadline));
	if (status == PMP_REPORT_READY && apple_pmp_report_fw_valid(rep)) {
		deadline = jiffies + msecs_to_jiffies(timing->ack);
		do {
			if (!apple_pmp_report_fw_valid(rep)) {
				ack = 0;
				break;
			}
			ack = readq(rep->base + rep->offsets->actual);
			if (!apple_pmp_report_fw_valid(rep)) {
				ack = 0;
				break;
			}
			if ((ack & st->startup_ack) == st->startup_ack ||
			    apple_pmp_start_stopping(st))
				break;
			usleep_range(5000, 10000);
		} while (time_before(jiffies, deadline));
	}
	if (apple_pmp_start_stopping(st))
		return;
	request = apple_pmp_report_fw_valid(rep) ? readq(rep->base + rep->offsets->tgt_read) : 0;

	if (!apple_pmp_report_fw_valid(rep)) {
		dev_err(rep->dev, "PMP invalidated during startup: PTD status %#llx request %#llx\n",
			status, request);
		ret = -EIO;
	} else if (status != PMP_REPORT_READY) {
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

/*
 * Withdraw startup discoverability and drain in-flight work and waiters while
 * keeping @st storage and st->pmp alive until report/floor teardown finishes.
 */
static void apple_pmp_start_stop(struct apple_pmp_start *st)
{
	unsigned int waiters = 0;

	for (;;) {
		bool wait_enable = false;

		scoped_guard(mutex, &apple_pmp_start_mutex) {
			if (st->stopping)
				return;
			if (st->enabling) {
				wait_enable = true;
			} else {
				WRITE_ONCE(st->stopping, true);
				if (!list_empty(&st->list))
					list_del(&st->list);
				st->result = -ENODEV;
				complete_all(&st->started);
				waiters = st->waiters;
			}
		}
		if (!wait_enable)
			break;
		wait_for_completion(&st->enable_done);
	}
	/* A start in progress gives up at its next poll. */
	cancel_work_sync(&st->work);
	if (waiters)
		wait_for_completion(&st->waiters_done);
}

/* Final release after report and floor teardown have drained all readers. */
static void apple_pmp_start_drain(void *data)
{
	struct apple_pmp_start *st = data;

	apple_pmp_start_stop(st);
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
	int init_ret, ret;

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
	INIT_LIST_HEAD(&st->list);
	INIT_WORK(&st->work, apple_pmp_start_work);
	init_completion(&st->started);
	init_completion(&st->enable_done);
	init_completion(&st->waiters_done);
	/* Stay bound if it does not check out, so consumers learn why. */
	init_ret = apple_pmp_start_describe(rep, st);
	if (init_ret) {
		st->result = init_ret;
		complete_all(&st->started);
	}
	ret = devm_add_action_or_reset(dev, apple_pmp_start_drain, st);
	if (ret)
		return ret;
	rep->start = st;
	scoped_guard(mutex, &apple_pmp_start_mutex) {
		list_add_tail(&st->list, &apple_pmp_starts);
		if (!init_ret && rep->offsets->start_at_probe) {
			st->queued = true;
			queue_work(system_dfl_wq, &st->work);
		}
	}
	if (init_ret)
		return 0;
	if (rep->offsets->start_at_probe) {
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
			if (st->result)
				ret = st->result;
			else if (!(st->ack & BIT_ULL(id)))
				ret = -EINVAL;
			else
				ret = apple_pmp_report_ready_ack(st->rep, id, true, false) ?
				      0 : -EIO;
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
	u64 tgt, actual;

	of_node_put(pmp);
	if (no_pmp)
		return -ENODEV;
	if (!apple_pmp_report_running(rep) || READ_ONCE(rep->defer))
		return -EIO;
	tgt = readq(rep->base + rep->offsets->tgt_read);
	actual = readq(rep->base + rep->offsets->actual);
	if (!apple_pmp_report_fw_valid(rep) || !(tgt & BIT_ULL(id)) || !(actual & BIT_ULL(id)))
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
		rep = apple_pmp_report_find_rcu(parent);
		if (rep) {
			bound = true;
			if (rep->native_pmp) {
				ret = apple_pmp_report_record(rep->native_pmp, entry, &id, &record);
				if (!ret && (!record || id != 12))
					ret = -EINVAL;
				if (!ret && !apple_pmp_report_ready_ack(rep, id, false, true))
					ret = -EIO;
				rcu_read_unlock();
				goto out;
			}
			if (rep->offsets->defer_requests) {
				ret = apple_pmp_report_defer_ready(rep, id);
				rcu_read_unlock();
				goto out;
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

static int apple_pmp_report_set_state(struct apple_pmp_report *rep, u32 id,
				      bool enable, bool no_ack);

#include "pmp-floor.c"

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
	/* The PMP runs again by now: woken in its resume_early, or never stopped (s2idle). */
	if (f->admitted && !f->stopped)
		pmp_floor_reclaim_ps(f);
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

static resource_size_t
apple_pmp_report_min_size(const struct apple_pmp_report_offsets *offs)
{
	resource_size_t end = max3(offs->status, offs->tgt_read, offs->tgt_write) + sizeof(u64);

	end = max_t(resource_size_t, end, offs->actual + sizeof(u64));
	if (offs->fast_die)
		end = max_t(resource_size_t, end,
			    offs->fast_die + (offs->fast_die_wide ? sizeof(u64) : sizeof(u32)));
	if (offs->dvfs_count && offs->update)
		end = max_t(resource_size_t, end,
			    offs->update + (offs->dvfs_first + offs->dvfs_count) * sizeof(u64));
	return end;
}

static int apple_pmp_report_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	struct apple_pmp_report *rep;
	struct resource *res;
	int ret;

	rep = devm_kzalloc(dev, sizeof(*rep), GFP_KERNEL);
	if (!rep)
		return -ENOMEM;

	spin_lock_init(&rep->lock);
	rep->dev = dev;
	rep->offsets = of_device_get_match_data(dev);
	if (!rep->offsets)
		return -EINVAL;
	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res || resource_size(res) < apple_pmp_report_min_size(rep->offsets))
		return -EINVAL;
	rep->reg_size = resource_size(res);
	rep->base = devm_ioremap_resource(dev, res);
	if (IS_ERR(rep->base))
		return PTR_ERR(rep->base);
	if (of_property_match_string(np, "reg-names", "ane-dvfs") >= 0) {
		if (!of_device_is_compatible(np, "apple,t6000-pmp-v2-report"))
			return -EINVAL;
		if (resource_size(res) != SZ_128K)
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
	if (ret == -ENODATA)
		dev_warn_once(dev,
			      "DT missing DRAM bandwidth description; DRAM sysfs reporting disabled\n");
	if (!ret) {
		ret = devm_device_add_group(dev, &apple_pmp_dram_group);
		if (ret)
			return ret;
	}

	INIT_LIST_HEAD(&rep->list);
	ret = apple_pmp_native_records(rep);
	if (ret)
		return dev_err_probe(dev, ret, "native26 PTD table refused\n");
	if (rep->native_pmp) {
		ret = devm_add_action_or_reset(dev, apple_pmp_put_node,
					       rep->native_pmp);
		if (ret)
			return ret;
	}

	/*
	 * Initialize startup state before the floor governor and report
	 * publication so reverse devres teardown drains child entries, RCU
	 * readers, debugfs, and floor unclaim before releasing rep->start.
	 */
	if (rep->offsets->starts_pmp) {
		ret = apple_pmp_start_init(rep);
		if (ret)
			return ret;
	}

	ret = pmp_floor_probe(rep);
	if (ret)
		return ret;

	ret = devm_add_action_or_reset(dev, apple_pmp_report_release, rep);
	if (ret)
		return ret;

	if (rep->offsets == &apple_pmp_offsets_t600x) {
		apple_pmp_agx_publish_report(rep);
	} else {
		mutex_lock(&apple_pmp_reports_lock);
		list_add_tail_rcu(&rep->list, &apple_pmp_reports);
		mutex_unlock(&apple_pmp_reports_lock);
	}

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

#define PMP_PTD_OFFSETS(_req, _ack) \
	.tgt_read = PMP_FLOOR_READ(_req), \
	.tgt_write = PMP_FLOOR_UPDATE(_req), \
	.actual = PMP_FLOOR_READ(_ack), \
	.status = PMP_FLOOR_READ(1)

static const struct apple_pmp_report_offsets apple_pmp_offsets_t600x = {
	PMP_PTD_OFFSETS(0xf8, 0x100),
	.update = PMP_FLOOR_UPDATE_BASE,
	.dvfs_first = 0x108,
	.dvfs_count = 0x28,
	.floor_all_clients = true,
};

/*
 * T6020/T6021 (M2 Pro/Max), from their PMP tables: the T6031 apertures
 * (SOC-DEV-PS-REQ 0x200, SOC-DEV-PS-ACK 0x208, SOC-DEV-DVFS 0x210..0x23f,
 * DVFS-STATE 0x8). EACC0, PACC0 and PACC1 own SOC-DEV-DVFS entries 0 to 2, in
 * soc-device record order, and macOS's sleep entry on J414s publishes a valid
 * level 0 to all three, so a CPU memory floor is stored to each. Only PACC0 and
 * PACC1 are in the soc-device PS group; their PS requests are claimed as on
 * T6031. T6022 adds a second die's clusters, which this floor does not cover.
 */
static const struct apple_pmp_report_offsets apple_pmp_offsets_t602x = {
	PMP_PTD_OFFSETS(0x200, 0x208),
	.floor_ordered_slots = true,
	.floor_all_clients = true,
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
	PMP_PTD_OFFSETS(0x118, 0x11c),
	.update = PMP_FLOOR_UPDATE_BASE,
	.dvfs_first = 0x120,
	.dvfs_count = 16,
	.fast_die = PMP_FLOOR_READ(0x151),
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
	PMP_PTD_OFFSETS(0xa0, 0xa4),
	.defer_requests = true,
};

/*
 * T8122, from its ADT ptd-range: SOC-DEV-PS-REQ at PTD index 0x100 (read
 * 0x1000, update 0x10000 + 0x800), SOC-DEV-PS-ACK at 0x108 (0x1080),
 * PMP-STATUS at 0x1 (0x10). Its soc-device records are not in ID order.
 */
static const struct apple_pmp_report_offsets apple_pmp_offsets_t8122 = {
	PMP_PTD_OFFSETS(0x100, 0x108),
	.starts_pmp = true,
	.name = "T8122",
	.fallback = "chosen.aurora,t8122-dcp=0 in the boot loader's configuration",
	.pwrstate = "apple,t8122-pmgr-pwrstate",
	/* The sleep entry is XNU's, traced on T6030; see apple_pmp_report_prepare(). */
	.floor_through_sleep_entry = true,
};

/* The same PTD apertures; its startup belongs to the native PMP supplier. */
static const struct apple_pmp_report_offsets apple_pmp_offsets_j613_25g83 = {
	PMP_PTD_OFFSETS(0x100, 0x108),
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
	PMP_PTD_OFFSETS(0x200, 0x208),
	.update = PMP_FLOOR_UPDATE_BASE,
	.dvfs_first = 0x210,
	.dvfs_count = 48,
	.fast_die = PMP_FLOOR_READ(0x270),
	.fast_die_lanes = 3,
	.starts_pmp = true,
	.name = "T6031",
	.fallback = "chosen.aurora,t6031-dcp=0 in the boot loader's configuration",
	.pwrstate = "apple,t6031-pmgr-pwrstate",
	.devices_ordered = true,
	.floor_ordered_slots = true,
	.floor_all_clients = true,
	.floor_confirm = true,
	.start_at_probe = true,
	.floor_through_sleep_entry = true,
	.sleep_keep = BIT_ULL(33),
};

/* The fast die-temperature report is the low two bytes of entry 0x1c1. */
static const struct apple_pmp_report_offsets apple_pmp_offsets_t8140 = {
	PMP_PTD_OFFSETS(0x188, 0x18c),
	.update = PMP_FLOOR_UPDATE_BASE,
	.dvfs_first = 0x190,
	.dvfs_count = 16,
	.fast_die = PMP_FLOOR_READ(0x1c1),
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
	PMP_PTD_OFFSETS(480, 488),
	.fast_die = PMP_FLOOR_READ(600),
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
	PMP_PTD_OFFSETS(392, 400),
	.update = PMP_FLOOR_UPDATE_BASE,
	.dvfs_first = 408,
	.dvfs_count = 24,
	.fast_die = PMP_FLOOR_READ(465),
	.fast_die_lanes = 2,
	.fast_die_wide = true,
	.running_any = true,
	.defer_requests = true,
};

/*
 * T8142 (M5): PTD entries 1 (PMP-STATUS), 15 (FAST-DIE-CE: E, P),
 * 39 (SOC-DEV-PS-REQ), 47 (SOC-DEV-PS-ACK) and 55..70 (SOC-DEV-DVFS).
 * Reads are 16 bytes per entry from the base, writes 8 bytes per entry
 * from base + 0x10000.
 */
static const struct apple_pmp_report_offsets apple_pmp_offsets_t8142 = {
	PMP_PTD_OFFSETS(39, 47),
	.update = PMP_FLOOR_UPDATE_BASE,
	.dvfs_first = 0x37,
	.dvfs_count = 16,
	.fast_die = PMP_FLOOR_READ(15),
	.fast_die_lanes = 2,
	.fast_die_wide = true,
	.running_any = true,
	.defer_requests = true,
};

/*
 * T6034's selected ADT ptd-range has the same request (index 0x200),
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

static const struct of_device_id apple_pmp_report_of_match[] = {
	{ .compatible = "apple,j613-25g83-pmp-report", .data = &apple_pmp_offsets_j613_25g83 },
	{ .compatible = "apple,t6000-pmp-v2-report", .data = &apple_pmp_offsets_t600x },
	{ .compatible = "apple,t6020-pmp-v2-report", .data = &apple_pmp_offsets_t602x },
	{ .compatible = "apple,t6030-pmp-v2-report", .data = &apple_pmp_offsets_t6030 },
	{ .compatible = "apple,t6031-pmp-v2-report", .data = &apple_pmp_offsets_t6031 },
	{ .compatible = "apple,t6034-pmp-v2-report", .data = &apple_pmp_offsets_t6034 },
	{ .compatible = "apple,t6041-pmp-v2-report", .data = &apple_pmp_offsets_t6041 },
	/* T6050: the ADT's ptd-range lists T6041's entries at the same places. */
	{ .compatible = "apple,t6050-pmp-v2-report", .data = &apple_pmp_offsets_t6041 },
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
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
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
	/* A zero word means this entry has no SOC-DEV-DVFS request. */
	u32 dvfs_entry;
	u64 dvfs_on;
	bool removed;
	struct apple_pmp_report *native_owner;
};

#define genpd_to_apple_pmp_report_entry(_genpd) \
	container_of(_genpd, struct apple_pmp_report_entry, genpd)

struct apple_pmp_entry_snap {
	bool prev_known;
	bool prev_shadow;
	bool prev_hw_valid;
	bool prev_hw_on;
	u64 prev_dvfs;
	bool dvfs_touched;
	bool dvfs_clear_hw;
};

static int apple_pmp_report_set_state_snap(struct apple_pmp_report *rep, u32 id,
					   bool enable, bool no_ack,
					   struct apple_pmp_entry_snap *snap)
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
	if (!enable && rep->start && !rep->start->ready &&
	    (rep->start->seed & bit_val)) {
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
		if (snap) {
			snap->prev_hw_valid = true;
			snap->prev_hw_on = !!(val & bit_val);
		}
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

static int apple_pmp_report_set_state(struct apple_pmp_report *rep, u32 id,
				      bool enable, bool no_ack)
{
	return apple_pmp_report_set_state_snap(rep, id, enable, no_ack, NULL);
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
 * Queue the reconcile step under ctrl->lock so earliest-deadline comparison
 * and mod_delayed_work() stay atomic against concurrent kicks.
 * agx_vote=1 on the kernel command line runs the parameter setter from
 * parse_args(), before workqueue_init_early() has created system_dfl_wq;
 * queueing on the NULL workqueue would oops in start_kernel(). Nothing is owed
 * then: begin() and the work function read the parameter themselves.
 */
static void apple_pmp_agx_vote_kick_locked(struct apple_pmp_agx_ctrl *ctrl,
					   agx_ms_t now, agx_ms_t delay_ms)
{
	struct workqueue_struct *wq = READ_ONCE(system_dfl_wq);
	unsigned long delay;

	lockdep_assert_held(&ctrl->lock);
	if (!wq || !agx_vote_arm(&ctrl->state, now, delay_ms))
		return;
	delay = delay_ms == AGX_VOTE_DELAY_NOW ? 0 : msecs_to_jiffies(delay_ms);
	mod_delayed_work(wq, &ctrl->work, delay);
}

static int apple_pmp_agx_vote_param_set(const char *val, const struct kernel_param *kp)
{
	int ret = param_set_bool(val, kp);

	if (!ret) {
		unsigned long flags;
		agx_ms_t now;

		spin_lock_irqsave(&apple_pmp_agx.lock, flags);
		apple_pmp_agx.state.enabled = READ_ONCE(agx_vote);
		now = apple_pmp_agx_now_ms();
		/* Switching off clears at once; switching on votes if the GPU is busy. */
		apple_pmp_agx_vote_kick_locked(&apple_pmp_agx, now,
					       AGX_VOTE_DELAY_NOW);
		spin_unlock_irqrestore(&apple_pmp_agx.lock, flags);
	}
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

static int apple_pmp_agx_write_rep(struct apple_pmp_report *rep,
				   bool enable, bool no_ack)
{
	int ret;

	if (enable && (READ_ONCE(rep->defer) || !apple_pmp_report_running(rep)))
		return -EAGAIN;
	ret = apple_pmp_report_set_state(rep, APPLE_PMP_T6001_AGX_ID,
					 enable, no_ack);
	if (!ret && enable &&
	    (READ_ONCE(rep->defer) || !apple_pmp_report_running(rep))) {
		apple_pmp_report_set_state(rep, APPLE_PMP_T6001_AGX_ID,
					   false, true);
		return -EAGAIN;
	}
	return ret;
}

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
		ret = apple_pmp_agx_write_rep(rep, enable, no_ack);
		break;
	}
	rcu_read_unlock();
	return ret;
}

static void apple_pmp_agx_vote_fn(struct work_struct *work)
{
	struct apple_pmp_agx_ctrl *ctrl =
		container_of(to_delayed_work(work), struct apple_pmp_agx_ctrl, work);
	struct agx_vote *v = &ctrl->state;
	enum agx_vote_action act;
	unsigned long flags;
	agx_ms_t now, next;
	bool set;
	int ret = 0;

	guard(mutex)(&ctrl->vote_mutex);
	spin_lock_irqsave(&ctrl->lock, flags);
	agx_vote_disarm(v);
	v->enabled = READ_ONCE(agx_vote);
	v->idle_ms = agx_vote_idle_hold(READ_ONCE(agx_vote_idle_ms));
	now = apple_pmp_agx_now_ms();
	act = agx_vote_decide(v, now);
	if (act == AGX_VOTE_NONE) {
		if (v->failures && !v->users && !v->voted &&
		    agx_vote_retry_reached(v, now))
			v->failures = 0;	/* spent idle backoff */
		next = agx_vote_next(v, now);
		apple_pmp_agx_vote_kick_locked(ctrl, now, next);
		spin_unlock_irqrestore(&ctrl->lock, flags);
		return;
	}
	spin_unlock_irqrestore(&ctrl->lock, flags);

	set = act == AGX_VOTE_SET;
	ret = apple_pmp_agx_write(set, false);
	if (ret == -ETIMEDOUT) {
		pr_err("pmp_report: AGX request %s not acknowledged, clearing\n",
		       set ? "set" : "clear");
		apple_pmp_agx_write(false, true);
	}
	if (!set)
		ret = 0;	/* a clear is final: the state is "not voted" whatever happened */
	spin_lock_irqsave(&ctrl->lock, flags);
	v->enabled = READ_ONCE(agx_vote);
	v->idle_ms = agx_vote_idle_hold(READ_ONCE(agx_vote_idle_ms));
	agx_vote_applied(v, act, ret, now);
	now = apple_pmp_agx_now_ms();
	next = agx_vote_next(v, now);
	apple_pmp_agx_vote_kick_locked(ctrl, now, next);
	spin_unlock_irqrestore(&ctrl->lock, flags);
}

void apple_pmp_agx_activity_begin(void)
{
	struct apple_pmp_agx_ctrl *ctrl = &apple_pmp_agx;
	unsigned long flags;
	agx_ms_t now, delay;

	spin_lock_irqsave(&ctrl->lock, flags);
	ctrl->state.enabled = READ_ONCE(agx_vote);
	now = apple_pmp_agx_now_ms();
	delay = agx_vote_begin(&ctrl->state, now);
	apple_pmp_agx_vote_kick_locked(ctrl, now, delay);
	spin_unlock_irqrestore(&ctrl->lock, flags);
}
EXPORT_SYMBOL_GPL(apple_pmp_agx_activity_begin);

void apple_pmp_agx_activity_end(void)
{
	struct apple_pmp_agx_ctrl *ctrl = &apple_pmp_agx;
	unsigned long flags;
	agx_ms_t now, delay;

	spin_lock_irqsave(&ctrl->lock, flags);
	ctrl->state.enabled = READ_ONCE(agx_vote);
	ctrl->state.idle_ms = agx_vote_idle_hold(READ_ONCE(agx_vote_idle_ms));
	now = apple_pmp_agx_now_ms();
	delay = agx_vote_end(&ctrl->state, now);
	apple_pmp_agx_vote_kick_locked(ctrl, now, delay);
	spin_unlock_irqrestore(&ctrl->lock, flags);
}
EXPORT_SYMBOL_GPL(apple_pmp_agx_activity_end);

/* Caller holds ctrl->lifecycle_mutex (and never ctrl->vote_mutex). */
static void apple_pmp_agx_release_locked(struct apple_pmp_agx_ctrl *ctrl,
					 unsigned int reason)
{
	unsigned long flags;
	bool voted;

	lockdep_assert_held(&ctrl->lifecycle_mutex);
	/*
	 * Stop first so no kick can arm new work, then drain any active work,
	 * then clear what it set.
	 */
	spin_lock_irqsave(&ctrl->lock, flags);
	agx_vote_refuse(&ctrl->state, reason);
	spin_unlock_irqrestore(&ctrl->lock, flags);

	cancel_delayed_work_sync(&ctrl->work);

	guard(mutex)(&ctrl->vote_mutex);
	spin_lock_irqsave(&ctrl->lock, flags);
	agx_vote_disarm(&ctrl->state);
	voted = agx_vote_release(&ctrl->state, reason);
	spin_unlock_irqrestore(&ctrl->lock, flags);
	if (voted)
		apple_pmp_agx_write(false, true);
}

static void apple_pmp_agx_resume_locked(struct apple_pmp_agx_ctrl *ctrl,
					unsigned int reason)
{
	unsigned long flags;
	agx_ms_t now, delay;

	lockdep_assert_held(&ctrl->lifecycle_mutex);
	spin_lock_irqsave(&ctrl->lock, flags);
	ctrl->state.enabled = READ_ONCE(agx_vote);
	ctrl->state.idle_ms = agx_vote_idle_hold(READ_ONCE(agx_vote_idle_ms));
	now = apple_pmp_agx_now_ms();
	delay = agx_vote_resume(&ctrl->state, reason, now);
	apple_pmp_agx_vote_kick_locked(ctrl, now, delay);
	spin_unlock_irqrestore(&ctrl->lock, flags);
}

static void apple_pmp_agx_publish_report(struct apple_pmp_report *rep)
{
	guard(mutex)(&apple_pmp_agx.lifecycle_mutex);
	mutex_lock(&apple_pmp_reports_lock);
	list_add_tail_rcu(&rep->list, &apple_pmp_reports);
	mutex_unlock(&apple_pmp_reports_lock);
	/* A report that comes back (rebind) clears only its own stop reason. */
	apple_pmp_agx_resume_locked(&apple_pmp_agx, AGX_VOTE_STOP_REPORT);
}

static void apple_pmp_agx_unpublish_report(struct apple_pmp_report *rep)
{
	guard(mutex)(&apple_pmp_agx.lifecycle_mutex);
	if (list_empty(&rep->list))
		return;
	apple_pmp_agx_release_locked(&apple_pmp_agx, AGX_VOTE_STOP_REPORT);
	mutex_lock(&apple_pmp_reports_lock);
	list_del_rcu(&rep->list);
	mutex_unlock(&apple_pmp_reports_lock);
}

/*
 * The GPU driver unbinds: clear the request now instead of waiting out the idle time, so it is never left set past the GPU's
 * power-domain release (the T6030 fix clears before it releases its vote). Process context.
 */
void apple_pmp_agx_activity_release(void)
{
	guard(mutex)(&apple_pmp_agx.lifecycle_mutex);
	apple_pmp_agx_release_locked(&apple_pmp_agx, AGX_VOTE_STOP_GPU);
}
EXPORT_SYMBOL_GPL(apple_pmp_agx_activity_release);

/*
 * The GPU probes again: clear the GPU stop reason and, if no other blocker is
 * active, re-evaluate in-flight users and any outstanding backoff. Process
 * context.
 */
void apple_pmp_agx_activity_resume(void)
{
	guard(mutex)(&apple_pmp_agx.lifecycle_mutex);
	apple_pmp_agx_resume_locked(&apple_pmp_agx, AGX_VOTE_STOP_GPU);
}
EXPORT_SYMBOL_GPL(apple_pmp_agx_activity_resume);

/*
 * System sleep and hibernation: withdraw the request before devices suspend or
 * quiesce for a restore, and decide again after resume or an aborted restore.
 * Whether bit 9 held through s2idle costs power is not measured (a held display
 * request cost about 0.25 W on J514S), and the PMP may drop the word across
 * sleep, which would leave voted true with nothing on the wire. Clearing and
 * re-voting covers both.
 */
static int apple_pmp_agx_pm_notify_ctrl(struct apple_pmp_agx_ctrl *ctrl,
					unsigned long action)
{
	switch (action) {
	case PM_SUSPEND_PREPARE:
	case PM_HIBERNATION_PREPARE:
	case PM_RESTORE_PREPARE: {
		guard(mutex)(&ctrl->lifecycle_mutex);
		apple_pmp_agx_release_locked(ctrl, AGX_VOTE_STOP_PM);
		break;
	}
	case PM_POST_SUSPEND:
	case PM_POST_HIBERNATION:
	case PM_POST_RESTORE: {
		guard(mutex)(&ctrl->lifecycle_mutex);
		apple_pmp_agx_resume_locked(ctrl, AGX_VOTE_STOP_PM);
		break;
	}
	}
	return NOTIFY_DONE;
}

static int apple_pmp_agx_pm_notify(struct notifier_block *nb, unsigned long action, void *data)
{
	return apple_pmp_agx_pm_notify_ctrl(&apple_pmp_agx, action);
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
		if (!apple_pmp_report_fw_valid(found) ||
		    readq(found->base + found->offsets->status) != PMP_REPORT_READY ||
		    !apple_pmp_report_fw_valid(found)) {
			ret = -EAGAIN;
		} else {
			ret = enable ? apple_pmp_report_set_state(found, 4, *enable, false) : 0;
			if (!ret && enable && !apple_pmp_report_fw_valid(found))
				ret = -EAGAIN;
		}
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
 * The T6031 report may be accessed: its firmware has not crashed (the flag
 * latches, and the status word may then stay a stale READY), the PMP SRAM is
 * usable and requests are not deferred for sleep. A crash or a sleep
 * transition can arrive at any time, so this is checked before every access.
 */
static bool apple_pmp_report_t6031_live(const struct apple_pmp_report *rep)
{
	return !READ_ONCE(rep->crashed) && !READ_ONCE(rep->defer) && apple_sleep_pmp_sram_ok();
}

static int apple_pmp_report_t6031_read(const struct apple_pmp_report *rep, u32 off, u64 *val)
{
	if (!apple_pmp_report_t6031_live(rep))
		return -EAGAIN;
	*val = readq(rep->base + off);
	return 0;
}

/*
 * One T6031 AGX request step on request @bit, confirmed only by a still READY
 * report, a latched request and an acknowledgment of the new value:
 * apple_pmp_report_set_state() returns 0 unacknowledged while requests are
 * deferred or the firmware has stopped, and an ignored clear finds ACK low.
 */
static int apple_pmp_report_t6031_step(struct apple_pmp_report *rep, unsigned int bit,
				       bool enable)
{
	u64 status, ack, req;
	int ret;

	if (!apple_pmp_report_t6031_live(rep))
		return -EAGAIN;
	ret = apple_pmp_report_set_state(rep, bit, enable, false);
	if (!ret)
		ret = apple_pmp_report_t6031_read(rep, rep->offsets->status, &status);
	if (!ret)
		ret = apple_pmp_report_t6031_read(rep, rep->offsets->actual, &ack);
	if (!ret)
		ret = apple_pmp_report_t6031_read(rep, rep->offsets->tgt_read, &req);
	if (ret)
		return ret;
	if (status != PMP_REPORT_READY || !!(ack & BIT_ULL(bit)) != enable ||
	    !!(req & BIT_ULL(bit)) != enable)
		return -EIO;
	return 0;
}

/*
 * Clear the request after a failed enable (error @ret). Without a live report
 * nothing is touched, and the request state is reported unknown, as it is when
 * the clear cannot be confirmed.
 */
static void apple_pmp_report_t6031_rollback(struct apple_pmp_report *rep, unsigned int bit,
					    int ret)
{
	u64 req, ack;
	int err;

	err = apple_pmp_report_t6031_live(rep) ?
	      apple_pmp_report_set_state(rep, bit, false, false) : -EAGAIN;
	if (!err)
		err = apple_pmp_report_t6031_read(rep, rep->offsets->tgt_read, &req);
	if (!err)
		err = apple_pmp_report_t6031_read(rep, rep->offsets->actual, &ack);
	if (err)
		dev_warn(rep->dev, "T6031 AGX request state unknown after %d: rollback not confirmed (%d)\n",
			 ret, err);
	else if ((req | ack) & BIT_ULL(bit))
		dev_warn(rep->dev, "T6031 AGX request state unknown after %d: req %#llx, ack %#llx\n",
			 ret, req, ack);
}

/**
 * apple_pmp_report_t6031_gfx() - make a T6031-layout PMP report see the GPU
 * @enable: set the AGX request (with a clear-then-set edge), or clear it
 *
 * Where the DT has an apple,t6031-pmp-v2-report or apple,t6034-pmp-v2-report
 * (both M3 Max, with the same request, acknowledge and status apertures), the
 * GPU is powered by its PMGR domain alone, with no RTKit vote, and nothing else
 * sets its PTD request, so the PMP ignores the GPU's bandwidth demand and
 * memory stays at its idle floor. The request is the record named AGX in the
 * soc-device table of the report's apple,pmp supplier (ID 14, record 13, on
 * J516C and J514M), found by name since its index differs between tables. As
 * on T6030, a request made before the firmware runs is acknowledged without
 * enabling bandwidth scaling, so enabling clears and sets it again. A failed
 * enable is rolled back to clear; if that cannot be confirmed, the request
 * state is reported unknown.
 *
 * Serialization: callers must not run this concurrently with itself; the one
 * caller is G15 probe, once its firmware runs. The RCU read lock keeps the
 * report alive across the entry check, both steps and the rollback, and each
 * store takes the report lock, but sleep and wake (which set @defer and
 * replay the request shadow) and a firmware crash are not excluded. Each
 * register access therefore rechecks that the report is live, and the call
 * stops with -EAGAIN when it is not.
 *
 * Return: 0 once confirmed; -ENODEV without exactly one T6031-layout report;
 * -EINVAL for an unexpected soc-device table (no single acknowledged AGX
 * record in ID order); -EAGAIN when the report is not live or not READY; or
 * the error of the failed step.
 */
int apple_pmp_report_t6031_gfx(bool enable)
{
	struct apple_pmp_report *rep, *found = NULL;
	struct device_node *pmp = NULL;
	const u8 *table = NULL;
	int len = 0, bit, ret = -ENODEV;
	u64 status;

	rcu_read_lock();
	list_for_each_entry_rcu(rep, &apple_pmp_reports, list) {
		if (rep->offsets != &apple_pmp_offsets_t6031 &&
		    rep->offsets != &apple_pmp_offsets_t6034)
			continue;
		if (found)
			goto out;
		found = rep;
	}
	if (!found)
		goto out;
	pmp = of_parse_phandle(found->dev->of_node, "apple,pmp", 0);
	if (pmp && (of_device_is_compatible(pmp, "apple,t6031-pmp-v2") ||
		    of_device_is_compatible(pmp, "apple,t6034-pmp-v2")))
		table = of_get_property(pmp, "apple,tunable-soc-device", &len);
	len = len > 0 ? len : 0;
	bit = apple_pmp_record_of_name(table, len, "AGX\0\0\0\0\0");
	/* The request bit is ID - 1: the record must hold that ID and be acknowledged. */
	if (bit < 0 || bit > 63 ||
	    !apple_pmp_devices_valid(table, len, BIT_ULL(bit), BIT_ULL(bit), true)) {
		ret = -EINVAL;
	} else if (apple_pmp_report_t6031_read(found, found->offsets->status, &status) ||
		   status != PMP_REPORT_READY) {
		ret = -EAGAIN;
	} else {
		ret = apple_pmp_report_t6031_step(found, bit, false);
		if (!ret && enable)
			ret = apple_pmp_report_t6031_step(found, bit, true);
		if (ret && enable)
			apple_pmp_report_t6031_rollback(found, bit, ret);
	}
	of_node_put(pmp);
out:
	rcu_read_unlock();
	return ret;
}
EXPORT_SYMBOL_GPL(apple_pmp_report_t6031_gfx);

static void apple_pmp_report_entry_dvfs(struct apple_pmp_report *rep,
					const struct apple_pmp_report_entry *ent, bool enable)
{
	u32 slot = ent->dvfs_entry - rep->offsets->dvfs_first;
	u64 word = enable ? ent->dvfs_on : PMP_DVFS_VALID;
	unsigned long flags;
	bool held;

	spin_lock_irqsave(&rep->lock, flags);
	held = rep->start && !(rep->start->seed & BIT_ULL(ent->id)) && !rep->start->ready;
	/* A release before startup cancels a request the PMP never saw. */
	rep->dvfs_shadow[slot] = held && !enable ? 0 : word;
	if (!rep->defer && !held && apple_sleep_pmp_sram_ok())
		apple_pmp_report_write_dvfs(rep, ent->dvfs_entry, word);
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
	rep = apple_pmp_report_find_rcu(report_np);
	if (rep) {
		if (id == APPLE_PMP_T6001_AGX_ID && rep->offsets == &apple_pmp_offsets_t600x)
			ret = -EBUSY;	/* the AGX vote owns this bit */
		else
			ret = apple_pmp_report_set_state(rep, id, enable, no_ack);
	}
	rcu_read_unlock();
	return ret;
}
EXPORT_SYMBOL_GPL(apple_pmp_report_set_request);

static void apple_pmp_report_entry_restore(struct apple_pmp_report *rep,
					   const struct apple_pmp_report_entry *ent,
					   const struct apple_pmp_entry_snap *snap)
{
	u64 bit = BIT_ULL(ent->id);
	unsigned long flags;
	bool held, ready;

	spin_lock_irqsave(&rep->lock, flags);
	if (ent->id == PMP_ANE_ID && rep->ane.reserved) {
		spin_unlock_irqrestore(&rep->lock, flags);
		return;
	}
	/* Restore request first, then DVFS level (hardware order). */
	if (snap->prev_known)
		rep->known |= bit;
	else
		rep->known &= ~bit;
	if (snap->prev_shadow)
		rep->shadow |= bit;
	else
		rep->shadow &= ~bit;
	held = rep->start && !(rep->start->seed & bit) && !rep->start->ready;
	ready = !rep->defer && !held && apple_sleep_pmp_sram_ok();
	if (ready) {
		u64 val = readq(rep->base + rep->offsets->tgt_read);
		bool restore_on;

		if (snap->prev_hw_valid)
			restore_on = snap->prev_hw_on;
		else if (snap->prev_known)
			restore_on = snap->prev_shadow;
		else if (rep->replayed_mask & bit)
			restore_on = !!(rep->replayed_orig & bit);
		else
			restore_on = false;

		val &= ~bit;
		if (restore_on)
			val |= bit;
		writeq(val, rep->base + rep->offsets->tgt_write);
	}
	if (snap->dvfs_touched && ent->dvfs_on && rep->dvfs_shadow) {
		u32 slot = ent->dvfs_entry - rep->offsets->dvfs_first;
		u64 hw_word = snap->prev_dvfs ?: (snap->dvfs_clear_hw ? PMP_DVFS_VALID : 0);

		rep->dvfs_shadow[slot] = snap->prev_dvfs;
		if (ready && hw_word)
			apple_pmp_report_write_dvfs(rep, ent->dvfs_entry, hw_word);
	}
	spin_unlock_irqrestore(&rep->lock, flags);
}

static int apple_pmp_report_entry_transition(struct apple_pmp_report *rep,
					     const struct apple_pmp_report_entry *ent,
					     bool enable, bool no_ack,
					     struct apple_pmp_entry_snap *out_snap)
{
	struct apple_pmp_entry_snap snap = {};
	u64 bit = BIT_ULL(ent->id);
	unsigned long flags;
	int ret;

	spin_lock_irqsave(&rep->lock, flags);
	if ((ent->id == PMP_ANE_ID && rep->ane.reserved) ||
	    (!enable && rep->start && !rep->start->ready && (rep->start->seed & bit))) {
		spin_unlock_irqrestore(&rep->lock, flags);
		return -EBUSY;
	}
	snap.prev_known = !!(rep->known & bit);
	snap.prev_shadow = !!(rep->shadow & bit);
	if (ent->dvfs_on && rep->dvfs_shadow)
		snap.prev_dvfs = rep->dvfs_shadow[ent->dvfs_entry - rep->offsets->dvfs_first];
	spin_unlock_irqrestore(&rep->lock, flags);

	/* The device request is admitted first and the level dropped first. */
	if (ent->dvfs_on && !enable) {
		apple_pmp_report_entry_dvfs(rep, ent, false);
		snap.dvfs_touched = true;
	}
	ret = apple_pmp_report_set_state_snap(rep, ent->id, enable, no_ack, &snap);
	if (ret) {
		apple_pmp_report_entry_restore(rep, ent, &snap);
		return ret;
	}
	if (ent->dvfs_on && enable) {
		apple_pmp_report_entry_dvfs(rep, ent, true);
		snap.dvfs_touched = true;
		snap.dvfs_clear_hw = !snap.prev_dvfs;
	}
	if (out_snap)
		*out_snap = snap;
	return 0;
}

static int apple_pmp_report_entry_set_state(struct generic_pm_domain *genpd, bool enable)
{
	struct apple_pmp_report_entry *ent = genpd_to_apple_pmp_report_entry(genpd);
	struct apple_pmp_report *rep;
	int ret = -ENODEV;

	if (READ_ONCE(ent->removed))
		return ret;

	rcu_read_lock();
	rep = apple_pmp_report_find_rcu(ent->report_node);
	if (rep)
		ret = apple_pmp_report_entry_transition(rep, ent, enable, ent->no_ack, NULL);
	rcu_read_unlock();
	return ret;
}

static struct apple_pmp_report *apple_pmp_report_of_entry(const struct device_node *entry,
							  u32 *id)
{
	struct device_node *report, *pmp;
	struct apple_pmp_report *found;
	bool record;

	report = of_get_parent(entry);
	if (!report)
		return NULL;
	found = apple_pmp_report_find_rcu(report);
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
 * For a driver that manages a device's PMP request around system sleep or
 * runtime idle, including an ``apple,always-on`` entry once any halted PMP
 * start has completed. The PMP may use a device whose request is set, so the
 * driver withdraws the request while its device is powered down or idle and
 * makes it again before use.
 *
 * Withdrawing a start-seed (``apple,always-on``) entry before a halted PMP
 * reaches ready fails with -EBUSY so the seed stays intact until startup
 * finishes. A withdrawn request stays cleared in the report shadow and is not
 * replayed when the PMP restarts (system resume or cold hibernation restore);
 * callers that require the request across sleep or hibernation restore must
 * make it again before suspend or freeze.
 *
 * Return: 0, also with no report bound or the PMP not running, -EBUSY if the
 * entry is reserved or belongs to a pending halted-PMP start seed, or the
 * error from updating or waiting for acknowledgment.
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
	struct apple_pmp_report *rep;
	int ret = -ENODEV;
	u32 id;

	if (!apple_sleep_pmp_sram_ok())
		return -EIO;
	rcu_read_lock();
	rep = apple_pmp_report_of_entry(entry, &id);
	if (rep && id < 64 &&
	    (rep->offsets == &apple_pmp_offsets_t6030 ||
	     rep->offsets == &apple_pmp_offsets_t6031 ||
	     rep->offsets == &apple_pmp_offsets_t8122))
		ret = apple_pmp_report_ready_ack(rep, id, true, true) ? 0 : -EIO;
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
	rep = apple_pmp_report_find_rcu(ent->report_node);
	if (rep) {
		if (release && !apple_pmp_report_ready_ack(rep, ent->id, false, false))
			ret = -EALREADY;
		else
			ret = apple_pmp_report_set_state(rep, ent->id, !release, ent->no_ack);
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

static int apple_pmp_report_parse_dvfs(struct device *dev, const struct apple_pmp_report *rep,
				       struct apple_pmp_report_entry *ent)
{
	struct device_node *node = dev->of_node;
	u32 levels[PMP_DVFS_CLASS_CELLS_MAX];
	u32 dvfs[2];
	int cells = 0;

	if (!of_property_present(node, "apple,dvfs"))
		return 0;
	if (of_property_count_u32_elems(node, "apple,dvfs") != ARRAY_SIZE(dvfs) ||
	    of_property_read_u32_array(node, "apple,dvfs", dvfs, ARRAY_SIZE(dvfs)))
		return dev_err_probe(dev, -EINVAL, "invalid apple,dvfs\n");

	if (of_property_present(node, "apple,dvfs-request-levels")) {
		if (of_property_present(node, "apple,dvfs-request-class"))
			return dev_err_probe(dev, -EINVAL,
					     "both DVFS request-class properties present\n");
		cells = of_property_count_u32_elems(node, "apple,dvfs-request-levels");
		if (cells <= 0 || cells > (int)ARRAY_SIZE(levels) ||
		    of_property_read_u32_array(node, "apple,dvfs-request-levels", levels, cells))
			return dev_err_probe(dev, -EINVAL, "invalid apple,dvfs-request-levels\n");
	} else if (of_property_present(node, "apple,dvfs-request-class")) {
		/* Legacy DTs put their only class level in apple,dvfs[1]. */
		if (of_property_read_u32(node, "apple,dvfs-request-class", &levels[0]))
			return dev_err_probe(dev, -EINVAL, "invalid apple,dvfs-request-class\n");
		levels[1] = dvfs[1];
		cells = 2;
		dvfs[1] = 0;
	}

	if (!rep || !rep->offsets->update ||
	    dvfs[0] < rep->offsets->dvfs_first ||
	    dvfs[0] >= rep->offsets->dvfs_first + rep->offsets->dvfs_count ||
	    !apple_pmp_dvfs_word(dvfs[1], levels, cells, &ent->dvfs_on))
		return dev_err_probe(dev, -EINVAL, "invalid apple,dvfs\n");

	ent->dvfs_entry = dvfs[0];
	return 0;
}

static int apple_pmp_report_entry_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *node = dev->of_node;
	struct apple_pmp_report_entry *ent;
	struct apple_pmp_report *rep;
	struct apple_pmp_start *start;
	struct apple_pmp_entry_snap probe_snap = {};
	bool set_no_ack = false, set_always_on = false, powered_on = false;
	const char *name;
	u64 bit;
	int ret;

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
	ent->no_ack = of_property_read_bool(node, "apple,no-ack");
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
	}
	bit = BIT_ULL(ent->id);
	ent->sleep_release = of_property_read_bool(node, "apple,release-for-sleep");
	if (ent->sleep_release && ent->no_ack) {
		dev_warn(dev, "ignoring apple,release-for-sleep on apple,no-ack entry\n");
		ent->sleep_release = false;
	}
	ret = apple_pmp_report_parse_dvfs(dev, rep, ent);
	if (ret)
		goto err_free;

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
		if (!(rep->no_ack & bit)) {
			rep->no_ack |= bit;
			set_no_ack = true;
		}
		spin_unlock_irqrestore(&rep->lock, flags);
	}

	if (of_property_read_bool(node, "apple,always-on")) {
		bool defer_ack = of_property_read_bool(node, "apple,defer-startup-ack");

		ent->genpd.flags |= GENPD_FLAG_ACTIVE_WAKEUP;
		if (rep) {
			unsigned long flags;

			spin_lock_irqsave(&rep->lock, flags);
			if (!(rep->always_on & bit)) {
				rep->always_on |= bit;
				set_always_on = true;
			}
			spin_unlock_irqrestore(&rep->lock, flags);
			/*
			 * Entries marked apple,defer-startup-ack omit the
			 * initial boot ACK wait; subsequent consumer calls
			 * still enforce ACK via ent->no_ack.
			 */
			ret = apple_pmp_report_entry_transition(rep, ent, true,
								ent->no_ack || defer_ack,
								&probe_snap);
			if (ret)
				goto err_unwind;
			powered_on = true;
		}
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
		goto err_unwind;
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
err_unwind:
	if (rep) {
		unsigned long flags;

		if (powered_on && !(rep->start && (rep->start->seed & bit)))
			apple_pmp_report_entry_restore(rep, ent, &probe_snap);
		spin_lock_irqsave(&rep->lock, flags);
		if (set_always_on)
			rep->always_on &= ~bit;
		if (set_no_ack)
			rep->no_ack &= ~bit;
		spin_unlock_irqrestore(&rep->lock, flags);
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
	int ret;

	ret = register_pm_notifier(&apple_pmp_agx_pm_nb);
	if (ret)
		return ret;
	apple_pmp_report_debugfs = debugfs_create_dir("apple-pmp-report", NULL);
	ret = platform_driver_register(&apple_pmp_report_entry_driver);
	if (ret)
		goto err_entry;
	ret = platform_driver_register(&apple_pmp_report_driver);
	if (ret)
		goto err_report;
	return 0;

err_report:
	platform_driver_unregister(&apple_pmp_report_entry_driver);
err_entry:
	debugfs_remove_recursive(apple_pmp_report_debugfs);
	unregister_pm_notifier(&apple_pmp_agx_pm_nb);
	return ret;
}

static void __exit apple_pmp_report_exit(void)
{
	platform_driver_unregister(&apple_pmp_report_driver);
	platform_driver_unregister(&apple_pmp_report_entry_driver);
	debugfs_remove_recursive(apple_pmp_report_debugfs);
	unregister_pm_notifier(&apple_pmp_agx_pm_nb);
}

module_init(apple_pmp_report_init);
module_exit(apple_pmp_report_exit);

MODULE_DESCRIPTION("PMP power state reporting driver for Apple SoCs");
MODULE_LICENSE("Dual MIT/GPL");

#if IS_ENABLED(CONFIG_APPLE_PMP_REPORT_START_KUNIT_TEST)
#include "pmp-report-start-test.c"
#endif
