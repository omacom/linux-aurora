// SPDX-License-Identifier: GPL-2.0-only
/*
 * Apple SoC CPU cluster performance state driver
 *
 * Copyright The Asahi Linux Contributors
 *
 * Based on scpi-cpufreq.c
 */

#include <kunit/static_stub.h>
#include <linux/atomic.h>
#include <linux/bitfield.h>
#include <linux/bitops.h>
#include <linux/cpu.h>
#include <linux/cpufreq.h>
#include <linux/cpuhotplug.h>
#include <linux/cpumask.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/hrtimer.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/jiffies.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/pm_opp.h>
#include <linux/pm_qos.h>
#include <linux/sched/topology.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/suspend.h>
#include <linux/soc/apple/cpufreq-thermal.h>
#include <linux/soc/apple/cpuidle.h>
#include <linux/soc/apple/pmp-report.h>
#include <linux/spinlock.h>
#include <linux/tick.h>
#include <linux/timer.h>
#include <linux/workqueue.h>

#define APPLE_DVFS_CMD				0x20
#define APPLE_DVFS_CMD_BUSY			BIT(31)
#define APPLE_DVFS_CMD_SET			BIT(25)
#define APPLE_DVFS_CMD_PS1_S5L8960X		GENMASK(24, 22)
#define APPLE_DVFS_CMD_PS1_S5L8960X_SHIFT	22
#define APPLE_DVFS_CMD_PS2			GENMASK(15, 12)
#define APPLE_DVFS_CMD_PS1			GENMASK(4, 0)
#define APPLE_DVFS_CMD_PS1_SHIFT		0

/* Same timebase as CPU counter (24MHz) */
#define APPLE_DVFS_LAST_CHG_TIME	0x38

/*
 * Apple ran out of bits and had to shift this in T8112...
 */
#define APPLE_DVFS_STATUS			0x50
#define APPLE_DVFS_STATUS_CUR_PS_S5L8960X	GENMASK(5, 3)
#define APPLE_DVFS_STATUS_CUR_PS_SHIFT_S5L8960X	3
#define APPLE_DVFS_STATUS_TGT_PS_S5L8960X	GENMASK(2, 0)
#define APPLE_DVFS_STATUS_CUR_PS_T8103		GENMASK(7, 4)
#define APPLE_DVFS_STATUS_CUR_PS_SHIFT_T8103	4
#define APPLE_DVFS_STATUS_TGT_PS_T8103		GENMASK(3, 0)
#define APPLE_DVFS_STATUS_CUR_PS_T8112		GENMASK(9, 5)
#define APPLE_DVFS_STATUS_CUR_PS_SHIFT_T8112	5
#define APPLE_DVFS_STATUS_TGT_PS_T8112		GENMASK(4, 0)

/*
 * Div is +1, base clock is 12MHz on existing SoCs.
 * For documentation purposes. We use the OPP table to
 * get the frequency.
 */
#define APPLE_DVFS_PLL_STATUS		0xc0
#define APPLE_DVFS_PLL_FACTOR		0xc8
#define APPLE_DVFS_PLL_FACTOR_MULT	GENMASK(31, 16)
#define APPLE_DVFS_PLL_FACTOR_DIV	GENMASK(15, 0)

#define APPLE_DVFS_TRANSITION_TIMEOUT 400

/*
 * Lazy verification: the timer checks the last request written this long
 * after it, with this much slack so that it can share an interrupt with other
 * timers. A request kept pending behind a busy transition is retried about
 * when that transition should finish, and then at the short interval.
 */
#define APPLE_DVFS_VERIFY_LAZY_NS	(1 * NSEC_PER_MSEC)
#define APPLE_DVFS_VERIFY_SLACK_NS	(500 * NSEC_PER_USEC)
/*
 * Without an OPP clock-latency-ns, a transition is taken to finish within an
 * eighth of the SoC's transaction timeout: 50 us of the default 400 us, as
 * measured on T8140.
 */
#define APPLE_DVFS_TRANSITION_DIV	8
/* First re-check of a transition still busy; doubles up to the above. */
#define APPLE_DVFS_RETRY_NS		(4 * NSEC_PER_USEC)

/*
 * Idle parking costs the cluster two transitions. Below a millisecond of
 * idle the saving at the slowest state is small against them, so a cluster
 * parks only when none of its CPUs has a timer due sooner: a policy choice,
 * like the idle governors' thresholds, not a measured break-even.
 */
#define APPLE_PARK_MIN_IDLE_NS		(1 * NSEC_PER_MSEC)

/*
 * Fast die-temperature limit
 *
 * The power management processor (PMP) of some SoCs runs a control loop on
 * its own die-temperature sensors and publishes, for each CPU cluster, an
 * 8-bit effort: 0 requests no limit, and the effort rises towards 255 as the
 * die exceeds the firmware's target.  The firmware refreshes the effort every
 * few milliseconds, far faster than the SMC temperature sensors, so a cluster
 * can run at full speed until the die hot spot reaches the firmware's target.
 *
 * The firmware requests the limit and the OS enforces it, as scmi-cpufreq
 * does with SCMI performance limits: the limit is a FREQ_QOS_MAX request on
 * the policy, so the cpufreq core applies it to the governor and reports it
 * to the scheduler as cpufreq pressure.  apple_fast_die_limit() maps an
 * effort to that limit.
 *
 * The limit fails safe.  The effort is only valid while the PMP reports that
 * it is running, and the PMP may start late or never, for instance when its
 * driver is not loaded or the bootloader did not prepare it.  Until it
 * reports that it is running, the cluster is held at a fallback limit: the
 * fastest state whose power is at most a third of the fastest state's.  If
 * it has not reported running 30 s after the limit was set up, a warning
 * says that the fast limit is unavailable; the fallback limit stays until
 * the PMP runs.
 *
 * The effort has to be sampled, since no interrupt is known to signal a new
 * one under Linux.  While the limit is at the cluster's maximum, every CPU
 * of the cluster has a pinned, deferrable timer that samples the effort every
 * APPLE_FAST_DIE_POLL_MS, and the first busy CPU of the cluster to run in
 * that window takes the sample.  Deferrable
 * timers do not wake idle CPUs, so only busy CPUs sample, and an idle
 * cluster, which produces no heat, costs nothing.  Once the limit is below
 * the maximum, a per-cluster hrtimer samples every 5 ms whether the cluster
 * is busy or not, until the limit is back at the maximum: an idle cluster
 * would otherwise keep a stale limit, which the scheduler sees as reduced
 * capacity and so keeps work away from the cluster.  While the PMP is not
 * running, the hrtimer only checks every 100 ms, and every second once the
 * warning has been given.  A nohz_full CPU can run a task with its tick
 * stopped, and so without sampling, so a cluster with nohz_full CPUs
 * samples from the hrtimer all the time.  Where schedutil switches frequency
 * from the scheduler (fast switch), it picks up a lower limit only at its
 * next frequency update, which a nohz_full CPU running with its tick stopped
 * may not have for a long time, so the sample applies the limit to the
 * cluster itself, see apple_soc_cpufreq_lazy_cap().
 *
 * A sample reads the effort through the PMP report driver; only when the
 * limit it maps to changes is a work item queued to update the QoS request,
 * which must be done in process context.
 */
#define APPLE_FAST_DIE_EFFORT_MAX	255
#define APPLE_FAST_DIE_POLL_MS		5
#define APPLE_FAST_DIE_WAIT_MS		100
#define APPLE_FAST_DIE_GAVE_UP_MS	1000
#define APPLE_FAST_DIE_WARN_S		30

/**
 * struct apple_fast_die - fast die-temperature limit of one cluster
 * @policy: policy of the cluster
 * @report: PMP report region, or NULL if the limit is misdescribed
 * @lane: lane of the cluster in the fast die-temperature report
 * @lock: serialises samples and protects the fields below it
 * @limit: last limit derived from a sample, in kHz; 0 forces an update
 * @polling: @poll is armed
 * @waiting: the last sample found no running PMP
 * @warned: the fast limit has been reported unavailable
 * @per_cpu: the per-CPU deferrable timers sample while the limit is at @max
 * @stopping: ->exit() is tearing the limit down; do not arm @poll again
 * @max: frequency of the fastest state, in kHz
 * @fallback: limit while the PMP is not running, in kHz
 * @start: jiffies when the limit was set up
 * @last_poll: jiffies of the last sample by a per-CPU timer
 * @poll: non-deferrable sampling timer, armed while the limit is below @max
 * @work: updates @req to @limit
 * @req: FREQ_QOS_MAX request that enforces @limit
 * @cpus: every CPU of the cluster, online or not
 * @nr_states: number of frequency-table entries
 * @power: power of each frequency-table entry, in microwatts from the OPP
 *	table, or the frequency when the OPPs do not describe their power
 */
struct apple_fast_die {
	struct cpufreq_policy *policy;
	struct device_node *report;
	unsigned int lane;
	spinlock_t lock;	/* serialises samples; protects the fields below */
	unsigned int limit;
	bool polling;
	bool waiting;
	bool warned;
	bool per_cpu;
	bool stopping;
	unsigned int max;
	unsigned int fallback;
	unsigned long start;
	unsigned long last_poll;
	struct hrtimer poll;
	struct work_struct work;
	struct freq_qos_request req;
	cpumask_var_t cpus;
	unsigned int nr_states;
	unsigned long power[] __counted_by(nr_states);
};

/**
 * struct apple_fast_die_timer - per-CPU sampling timer
 * @timer: pinned, deferrable timer that samples the effort
 * @fd: limit of the cluster of this CPU, NULL when it has none; written with
 *	the CPU hotplug lock held, like the hotplug callbacks that read it
 */
struct apple_fast_die_timer {
	struct timer_list timer;
	struct apple_fast_die *fd;
};

static DEFINE_PER_CPU(struct apple_fast_die_timer, apple_fast_die_timers);
/* Dynamic CPU hotplug state of the per-CPU timers, 0 if there is none. */
static int apple_fast_die_hp_state;

struct apple_soc_cpufreq_info {
	bool has_ps2;
	/*
	 * The command register reads back the accepted state, and each
	 * request is checked against it. Requests from the scheduler's
	 * fast-switch path are checked by a timer instead of waited for,
	 * see "Lazy verification", which also lets idle clusters park.
	 */
	bool verify_transition;
	/* Fail closed when the DT describes no fast die-temperature limit. */
	bool needs_thermal_policy;
	bool needs_thermal_owner;
	bool needs_firmware_thermal_control;
	/*
	 * Map the fast die-temperature limit on the frequency axis even when
	 * the OPPs carry power, so an energy model added for the scheduler
	 * does not move the limits that were qualified on frequency.
	 */
	bool fast_die_freq_axis;
	u32 transition_timeout_us;
	/* Highest P-state allowed without a thermal policy; 0 if not capped. */
	u32 max_unmanaged_pstate;
	/*
	 * Optional inherited hardware P-state alias: when @pstate_alias_from is
	 * absent from a cluster's OPP table, map readback of that state to
	 * @pstate_alias_to (on T6031 Everest, PS1 = 1 is a dummy clone of 2).
	 */
	u32 pstate_alias_from;
	u32 pstate_alias_to;
	u64 min_pstate;
	u64 max_pstate;
	u64 cur_pstate_mask;
	u64 cur_pstate_shift;
	u64 ps1_mask;
	u64 ps1_shift;
};

struct apple_cpu_priv {
	struct cpufreq_policy *policy;
	struct apple_fast_die *fast_die;
	struct device *cpu_dev;
	void __iomem *reg_base;
	const struct apple_soc_cpufreq_info *info;
	bool transition_failed;
	unsigned int expected_pstate;
	struct freq_qos_request unmanaged_cap;
	bool thermal_owned;
	/*
	 * Lazy verification, see apple_soc_cpufreq_lazy_request(): the lock
	 * serialises the command register, expected_pstate and
	 * transition_failed between the scheduler's requests, the timer that
	 * verifies them and the fast die-temperature samples. Waited-for
	 * requests cancel the timer first and do not take it; the samples
	 * then leave the cluster to them.
	 */
	raw_spinlock_t lock;
	struct hrtimer verify_timer;
	/* When the last request was written, and when it times out. */
	ktime_t write_time;
	ktime_t verify_deadline;
	/*
	 * When a transition should have finished after its write, and the
	 * current re-check interval for one still busy, see "Lazy verification".
	 */
	u64 transition_ns;
	u64 retry_ns;
	/* P-state requested while a transition was busy, or -1. */
	int pending_pstate;
	/*
	 * Highest P-state, and its frequency, that the fast die-temperature
	 * limit allows, the P-state the scheduler last asked for, and whether
	 * waited-for requests own the cluster, see apple_soc_cpufreq_lazy_cap().
	 */
	unsigned int cap_pstate;
	unsigned int cap_freq;
	unsigned int asked_pstate;
	unsigned int policy_min_freq;
	unsigned int policy_max_freq;
	bool policy_bounds_valid;
	bool unique_pstates;
	bool waited;
	/* A failure the verify timer has yet to report, and its command. */
	bool failure_unreported;
	u64 failure_command;
	/*
	 * Idle parking, see "Idle parking": the cluster's CPUs, set at init,
	 * when each has its next timer due, and the CPUs idling in a parking
	 * state with the wakeups since (APPLE_PARK_*). Under @lock: whether
	 * the cluster is parked, when it parked, whether a failure has stopped
	 * it parking, that failure if the verify timer has yet to report it,
	 * and the counts of park and restore commands and of failures.
	 */
	struct cpumask park_cpus;
	unsigned int park_nr_cpus;
	unsigned int park_pstate;
	ktime_t __percpu *park_next;
	atomic64_t park_idle;
	bool parked;
	ktime_t park_time;
	bool park_failed;
	bool park_unreported;
	u64 park_failure_command;
	u64 parks;
	u64 restores;
	unsigned int park_failures;
};

/*
 * apple_cpu_priv.park_idle: the CPUs of the cluster idling in a parking state
 * in its low bits, and the wakeups of those CPUs above them. Adding
 * APPLE_PARK_LEAVE counts one CPU out and one wakeup more.
 */
#define APPLE_PARK_IDLE_CPUS	GENMASK_ULL(31, 0)
#define APPLE_PARK_LEAVE	(BIT_ULL(32) - 1)

/* The cluster of each CPU, for the idle hooks, if it parks; or NULL. */
static DEFINE_PER_CPU(struct apple_cpu_priv *, apple_park_priv);
/* Serialises the pointers above with the debugfs file that reads them. */
static DEFINE_MUTEX(apple_park_lock);
static bool apple_park_any;
static bool apple_park_hooked;
static struct dentry *apple_park_debugfs;

static struct cpufreq_driver apple_soc_cpufreq_driver;

static const struct apple_soc_cpufreq_info soc_s5l8960x_info = {
	.has_ps2 = false,
	.max_pstate = 7,
	.cur_pstate_mask = APPLE_DVFS_STATUS_CUR_PS_S5L8960X,
	.cur_pstate_shift = APPLE_DVFS_STATUS_CUR_PS_SHIFT_S5L8960X,
	.ps1_mask = APPLE_DVFS_CMD_PS1_S5L8960X,
	.ps1_shift = APPLE_DVFS_CMD_PS1_S5L8960X_SHIFT,
};

static const struct apple_soc_cpufreq_info soc_t8103_info = {
	.has_ps2 = true,
	.max_pstate = 15,
	.cur_pstate_mask = APPLE_DVFS_STATUS_CUR_PS_T8103,
	.cur_pstate_shift = APPLE_DVFS_STATUS_CUR_PS_SHIFT_T8103,
	.ps1_mask = APPLE_DVFS_CMD_PS1,
	.ps1_shift = APPLE_DVFS_CMD_PS1_SHIFT,
};

static const struct apple_soc_cpufreq_info soc_t8112_info = {
	.has_ps2 = false,
	.max_pstate = 31,
	.cur_pstate_mask = APPLE_DVFS_STATUS_CUR_PS_T8112,
	.cur_pstate_shift = APPLE_DVFS_STATUS_CUR_PS_SHIFT_T8112,
	.ps1_mask = APPLE_DVFS_CMD_PS1,
	.ps1_shift = APPLE_DVFS_CMD_PS1_SHIFT,
};

/*
 * T8140 uses 5-bit PS1 state IDs starting at 1. The command register reads
 * back the last accepted request, not a measured frequency; each request is
 * verified. Voltage, PLL and firmware throttling configuration are left as
 * the bootloader set them.
 */
static const struct apple_soc_cpufreq_info soc_t8140_info = {
	.verify_transition = true,
	.needs_thermal_policy = true,
	.min_pstate = 1,
	.max_pstate = 31,
	.ps1_mask = APPLE_DVFS_CMD_PS1,
	.ps1_shift = APPLE_DVFS_CMD_PS1_SHIFT,
};

/*
 * T8142 command-state readback; firmware retains CLPC/PMP ownership.
 * Fast-switch requests are verified asynchronously by timer, as on T8140 and
 * T6050, so schedutil can switch without per-cluster sugov threads while
 * ->target_index() paths keep synchronous verification.
 */
static const struct apple_soc_cpufreq_info soc_t8142_info = {
	.verify_transition = true,
	.transition_timeout_us = 2000,
	.min_pstate = 1,
	.max_pstate = 31,
	.ps1_mask = APPLE_DVFS_CMD_PS1,
	.ps1_shift = APPLE_DVFS_CMD_PS1_SHIFT,
};

/*
 * T8152 ACC uses state 2 as the first OPP and shares P/M requests. It has no
 * PMP fast die-temperature loop, so states above 3 are held back until the
 * board's thermal policy takes ownership, see
 * apple_soc_cpufreq_set_thermal_owner(): the SMC thermal zones once they
 * throttle the cluster (macsmc-hwmon). This bootstrap ceiling is a Linux
 * restriction, not a firmware thermal or safety limit.
 */
static const struct apple_soc_cpufreq_info soc_t8152_info = {
	.verify_transition = true,
	.needs_thermal_owner = true,
	.transition_timeout_us = 2000,
	.max_unmanaged_pstate = 3,
	.min_pstate = 2,
	.max_pstate = 31,
	.ps1_mask = APPLE_DVFS_CMD_PS1,
	.ps1_shift = APPLE_DVFS_CMD_PS1_SHIFT,
};

/*
 * T8132 uses 5-bit PS1 state IDs starting at 1 and no PS2, with lazy
 * fast-switch verification (enabling cluster idle parking and immediate
 * fast die-temperature capping). The command register reads back the last
 * request: the status register's current-state field is not established on
 * this SoC. States above 4 (P 1800 / E 1860 MHz) are held back until the
 * board thermal policy takes ownership, see
 * apple_soc_cpufreq_set_thermal_owner(). This bootstrap ceiling is an existing
 * Linux restriction, not a qualified firmware thermal or safety limit.
 */
static const struct apple_soc_cpufreq_info soc_t8132_info = {
	.verify_transition = true,
	.needs_thermal_owner = true,
	.transition_timeout_us = 2000,
	.max_unmanaged_pstate = 4,
	.min_pstate = 1,
	.max_pstate = 31,
	.ps1_mask = APPLE_DVFS_CMD_PS1,
	.ps1_shift = APPLE_DVFS_CMD_PS1_SHIFT,
};

/*
 * T6030 and T8122 (M3 family) and T6040/T6041 (M4 Pro/Max) use 5-bit PS1
 * state IDs starting at 1 with lazy fast-switch verification and T8112-layout
 * status readback. M3 uses CYC_OVRD CPU PD in cpuidle-apple, so cluster idle
 * parking stays inert there; on T604x the same lazy verification enables it.
 */
static const struct apple_soc_cpufreq_info soc_t6030_info = {
	.verify_transition = true,
	.transition_timeout_us = 2000,
	.min_pstate = 1,
	.max_pstate = 31,
	.cur_pstate_mask = APPLE_DVFS_STATUS_CUR_PS_T8112,
	.cur_pstate_shift = APPLE_DVFS_STATUS_CUR_PS_SHIFT_T8112,
	.ps1_mask = APPLE_DVFS_CMD_PS1,
	.ps1_shift = APPLE_DVFS_CMD_PS1_SHIFT,
};

/*
 * T6031 (M3 Max) shares the T6030 DVFS layout, except Everest's OPP table
 * omits P-state 1 because hardware P-state 1 is a dummy clone of P-state 2.
 */
static const struct apple_soc_cpufreq_info soc_t6031_info = {
	.verify_transition = true,
	.transition_timeout_us = 2000,
	.pstate_alias_from = 1,
	.pstate_alias_to = 2,
	.min_pstate = 1,
	.max_pstate = 31,
	.cur_pstate_mask = APPLE_DVFS_STATUS_CUR_PS_T8112,
	.cur_pstate_shift = APPLE_DVFS_STATUS_CUR_PS_SHIFT_T8112,
	.ps1_mask = APPLE_DVFS_CMD_PS1,
	.ps1_shift = APPLE_DVFS_CMD_PS1_SHIFT,
};

/* Command-state readback, not a measurement of the clock frequency. */
static const struct apple_soc_cpufreq_info soc_t6050_info = {
	.verify_transition = true,
	.needs_firmware_thermal_control = true,
	.fast_die_freq_axis = true,
	.transition_timeout_us = 2000,
	.max_pstate = 31,
	.ps1_mask = APPLE_DVFS_CMD_PS1,
	.ps1_shift = APPLE_DVFS_CMD_PS1_SHIFT,
};

static const struct apple_soc_cpufreq_info soc_default_info = {
	.has_ps2 = false,
	.max_pstate = 15,
	.cur_pstate_mask = 0, /* fallback */
	.ps1_mask = APPLE_DVFS_CMD_PS1,
	.ps1_shift = APPLE_DVFS_CMD_PS1_SHIFT,
};

static const struct of_device_id apple_soc_cpufreq_of_match[] __maybe_unused = {
	{
		.compatible = "apple,s5l8960x-cluster-cpufreq",
		.data = &soc_s5l8960x_info,
	},
	{
		.compatible = "apple,t8103-cluster-cpufreq",
		.data = &soc_t8103_info,
	},
	{
		.compatible = "apple,t6030-cluster-cpufreq",
		.data = &soc_t6030_info,
	},
	{
		.compatible = "apple,t6031-cluster-cpufreq",
		.data = &soc_t6031_info,
	},
	{
		.compatible = "apple,t8122-cluster-cpufreq",
		.data = &soc_t6030_info,
	},
	{
		.compatible = "apple,t6041-cluster-cpufreq",
		.data = &soc_t6030_info,
	},
	{
		.compatible = "apple,t8112-cluster-cpufreq",
		.data = &soc_t8112_info,
	},
	{
		.compatible = "apple,t8132-cluster-cpufreq",
		.data = &soc_t8132_info,
	},
	{
		.compatible = "apple,cluster-cpufreq",
		.data = &soc_default_info,
	},
	{
		.compatible = "apple,t8140-cluster-cpufreq",
		.data = &soc_t8140_info,
	},
	{
		.compatible = "apple,t6050-cluster-cpufreq",
		.data = &soc_t6050_info,
	},
	{
		.compatible = "apple,t8142-cluster-cpufreq",
		.data = &soc_t8142_info,
	},
	{
		.compatible = "apple,t8152-cluster-cpufreq",
		.data = &soc_t8152_info,
	},
	{}
};

static u32 apple_soc_cpufreq_timeout(const struct apple_soc_cpufreq_info *info)
{
	return info->transition_timeout_us ?: APPLE_DVFS_TRANSITION_TIMEOUT;
}

static int apple_soc_cpufreq_drop_pending(struct apple_cpu_priv *priv);

static unsigned int apple_soc_cpufreq_read_pstate(struct apple_cpu_priv *priv)
{
	if (priv->info->cur_pstate_mask) {
		u32 reg = readl_relaxed(priv->reg_base + APPLE_DVFS_STATUS);

		return (reg & priv->info->cur_pstate_mask) >>  priv->info->cur_pstate_shift;
	}
	/*
	 * For the fallback case we might not know the layout of DVFS_STATUS,
	 * so just use the command register value (which ignores boost limitations).
	 */
	return FIELD_GET(APPLE_DVFS_CMD_PS1,
			 readq_relaxed(priv->reg_base + APPLE_DVFS_CMD));
}

/*
 * Looks up @pstate in @freq_table, falling back to @info->pstate_alias_to when
 * @pstate matches @info->pstate_alias_from and has no direct OPP entry.
 */
static const struct cpufreq_frequency_table *
apple_soc_cpufreq_find_opp(const struct apple_soc_cpufreq_info *info,
			   const struct cpufreq_frequency_table *freq_table,
			   unsigned int pstate)
{
	const struct cpufreq_frequency_table *pos;

	cpufreq_for_each_valid_entry(pos, freq_table)
		if (pos->driver_data == pstate)
			return pos;

	if (info && info->pstate_alias_from && pstate == info->pstate_alias_from) {
		cpufreq_for_each_valid_entry(pos, freq_table)
			if (pos->driver_data == info->pstate_alias_to)
				return pos;
	}

	return NULL;
}

static unsigned int apple_soc_cpufreq_get_rate(unsigned int cpu)
{
	struct cpufreq_policy *policy;
	struct apple_cpu_priv *priv;
	const struct cpufreq_frequency_table *p;
	unsigned int pstate;

	policy = cpufreq_cpu_get_raw(cpu);
	if (unlikely(!policy))
		return 0;

	priv = policy->driver_data;

	if (priv->info->verify_transition) {
		unsigned long flags;

		raw_spin_lock_irqsave(&priv->lock, flags);
		if (!READ_ONCE(policy->fast_switch_enabled)) {
			priv->waited = true;
			apple_soc_cpufreq_drop_pending(priv);
		}
		/*
		 * A parked cluster reports the request it returns to. The read
		 * is under the lock that a park takes, so no park comes between
		 * the two.
		 */
		if (priv->parked)
			pstate = priv->expected_pstate;
		else
			pstate = apple_soc_cpufreq_read_pstate(priv);
		raw_spin_unlock_irqrestore(&priv->lock, flags);
	} else {
		pstate = apple_soc_cpufreq_read_pstate(priv);
	}

	p = apple_soc_cpufreq_find_opp(priv->info, policy->freq_table, pstate);
	if (p)
		return p->frequency;

	dev_err(priv->cpu_dev, "could not find frequency for pstate %d\n",
		pstate);
	return 0;
}

/* Writes a request for @pstate into the command register value @reg. */
static void apple_soc_cpufreq_write(struct apple_cpu_priv *priv, u64 reg,
				    unsigned int pstate)
{
	reg &= ~priv->info->ps1_mask;
	reg |= pstate << priv->info->ps1_shift;
	if (priv->info->has_ps2)
		FIELD_MODIFY(APPLE_DVFS_CMD_PS2, &reg, pstate);
	reg |= APPLE_DVFS_CMD_SET;

	writeq_relaxed(reg, priv->reg_base + APPLE_DVFS_CMD);
}

/*
 * Requests @pstate and, on a SoC that verifies transitions, waits for the
 * cluster to accept it, having waited for and verified the previous request.
 */
static int apple_soc_cpufreq_set_pstate(struct apple_cpu_priv *priv,
					unsigned int pstate)
{
	u64 reg;

	if (priv->transition_failed)
		return -EIO;

	if (readq_poll_timeout_atomic(priv->reg_base + APPLE_DVFS_CMD, reg,
				      !(reg & APPLE_DVFS_CMD_BUSY), 2,
				      apple_soc_cpufreq_timeout(priv->info))) {
		if (priv->info->verify_transition) {
			priv->transition_failed = true;
			dev_err(priv->cpu_dev,
				"DVFS busy timeout, command=%#llx; stopping requests\n", reg);
		}
		return -EIO;
	}

	if (priv->info->verify_transition) {
		unsigned int previous = FIELD_GET(APPLE_DVFS_CMD_PS1, reg);

		/* Do not fight an unexpected retained policy owner. */
		if (previous != priv->expected_pstate) {
			priv->transition_failed = true;
			dev_err(priv->cpu_dev, "unexpected DVFS state %u (expected %u); stopping requests\n",
				previous, priv->expected_pstate);
			return -EIO;
		}
		if (previous == pstate)
			return 0;
	}

	apple_soc_cpufreq_write(priv, reg, pstate);

	if (priv->info->verify_transition &&
	    readq_poll_timeout_atomic(priv->reg_base + APPLE_DVFS_CMD, reg,
				      !(reg & APPLE_DVFS_CMD_BUSY) &&
				      FIELD_GET(APPLE_DVFS_CMD_PS1, reg) == pstate,
				      2, apple_soc_cpufreq_timeout(priv->info))) {
		/* Do not issue another request or guess a rollback after failure. */
		priv->transition_failed = true;
		dev_err(priv->cpu_dev,
			"DVFS completion timeout, command=%#llx; stopping requests\n", reg);
		return -ETIMEDOUT;
	}
	if (priv->info->verify_transition)
		priv->expected_pstate = pstate;

	return 0;
}

/* Requests the frequency table entry @index, see apple_soc_cpufreq_set_pstate(). */
static int apple_soc_cpufreq_request(struct cpufreq_policy *policy,
				     unsigned int index)
{
	struct apple_cpu_priv *priv = policy->driver_data;
	unsigned int pstate = policy->freq_table[index].driver_data;

	/* OPP level is a hardware ID, not the frequency-table array index. */
	if (pstate < priv->info->min_pstate || pstate > priv->info->max_pstate)
		return -EINVAL;

	return apple_soc_cpufreq_set_pstate(priv, pstate);
}

/*
 * Lazy verification (verify_transition SoCs)
 *
 * A transition takes tens of microseconds (about 50 us on T8140), longer on
 * some SoCs. The scheduler's fast-switch path must not wait for one, nor drop
 * a request: schedutil records the frequency it asked for and does not ask
 * again for the same one.
 *
 * A request finding the cluster idle requires the accepted state to be the
 * one last written, so verifying the previous request, and is written at
 * once. The verify timer checks the last request written in the same way
 * within APPLE_DVFS_VERIFY_LAZY_NS plus slack, so the last request of a burst
 * is verified like every other; a transition still busy then is followed
 * until it finishes or its timeout has passed.
 *
 * A request finding the cluster busy is kept as pending, replacing an older
 * pending one. The timer writes it as soon as the transition has finished,
 * after the same check, and then verifies it as above. It first looks when
 * the transition should have finished, transition_ns after the write: the
 * OPP table's clock-latency-ns, or an eighth of the SoC's transaction
 * timeout. While the transition is still busy it looks again after a delay
 * that starts at APPLE_DVFS_RETRY_NS and doubles up to transition_ns, so a
 * slow transition costs a few timer runs, not one every few microseconds.
 *
 * A failure stops all further requests, as for a request that is waited for,
 * and the timer reports it.
 *
 * Waited-for requests (the initial frequency check, the static governors,
 * suspend) never run alongside fast-switch requests: the core stops a
 * governor that switches from the scheduler first. They cancel the timer,
 * report a failure it had yet to report and replace a pending request, see
 * apple_soc_cpufreq_drain(); suspend first writes the pending request, see
 * apple_soc_cpufreq_suspend().
 *
 * Called with priv->lock held.
 */
static void apple_soc_cpufreq_fail(struct apple_cpu_priv *priv, u64 reg)
{
	apple_soc_cpufreq_drop_pending(priv);
	priv->transition_failed = true;
	/* The scheduler may hold a runqueue lock: the timer reports it. */
	priv->failure_unreported = true;
	priv->failure_command = reg;
}

/* Reports a failure recorded by apple_soc_cpufreq_fail(), once. */
static void apple_soc_cpufreq_report(struct apple_cpu_priv *priv, u64 reg,
				     unsigned int expected)
{
	if (reg & APPLE_DVFS_CMD_BUSY)
		dev_err(priv->cpu_dev,
			"DVFS busy timeout, command=%#llx; stopping requests\n", reg);
	else
		dev_err(priv->cpu_dev,
			"unexpected DVFS state %u (expected %u); stopping requests\n",
			(unsigned int)FIELD_GET(APPLE_DVFS_CMD_PS1, reg), expected);
}

/*
 * Stops parking after a failed park, which the verify timer reports. Called
 * with priv->lock held.
 */
static void apple_soc_cpufreq_park_fail(struct apple_cpu_priv *priv, u64 reg)
{
	priv->park_failed = true;
	priv->park_failures++;
	priv->park_unreported = true;
	priv->park_failure_command = reg;
}

/* Takes a park failure yet to be reported. Called with priv->lock held. */
static bool apple_soc_cpufreq_park_unreported(struct apple_cpu_priv *priv,
					      u64 *reg)
{
	bool report = priv->park_unreported;

	priv->park_unreported = false;
	*reg = priv->park_failure_command;
	return report;
}

static void apple_soc_cpufreq_park_report(struct apple_cpu_priv *priv, u64 reg)
{
	dev_warn(priv->cpu_dev,
		 "cluster did not park, command=%#llx; no longer parking\n", reg);
}

/*
 * Writes @pstate, given the idle command register @reg, as the request the
 * verify timer is to check. Called with priv->lock held.
 */
static void apple_soc_cpufreq_lazy_issue(struct apple_cpu_priv *priv, u64 reg,
					 unsigned int pstate)
{
	apple_soc_cpufreq_write(priv, reg, pstate);
	priv->expected_pstate = pstate;
	priv->write_time = ktime_get();
	priv->verify_deadline = ktime_add_us(priv->write_time,
					     apple_soc_cpufreq_timeout(priv->info));
	priv->retry_ns = APPLE_DVFS_RETRY_NS;
}

/*
 * Writes @pstate if it differs from the accepted state, given the idle
 * command register @reg, and returns whether a transition is now in flight.
 * Called with priv->lock held.
 */
static bool apple_soc_cpufreq_lazy_write(struct apple_cpu_priv *priv, u64 reg,
					 unsigned int pstate)
{
	if (FIELD_GET(APPLE_DVFS_CMD_PS1, reg) != priv->expected_pstate) {
		apple_soc_cpufreq_fail(priv, reg);
		return false;
	}
	if (pstate == priv->expected_pstate)
		return false;

	apple_soc_cpufreq_lazy_issue(priv, reg, pstate);
	return true;
}

/* Called with priv->lock held. */
static void apple_soc_cpufreq_verify_later(struct apple_cpu_priv *priv)
{
	hrtimer_start_range_ns(&priv->verify_timer,
			       ns_to_ktime(APPLE_DVFS_VERIFY_LAZY_NS),
			       APPLE_DVFS_VERIFY_SLACK_NS, HRTIMER_MODE_REL_HARD);
}

/* Returns the frequency-table frequency of @pstate, or 0. */
static unsigned int apple_soc_cpufreq_pstate_freq(struct cpufreq_policy *policy,
						  unsigned int pstate)
{
	struct apple_cpu_priv *priv = policy->driver_data;
	const struct cpufreq_frequency_table *pos;

	pos = apple_soc_cpufreq_find_opp(priv ? priv->info : NULL,
					 policy->freq_table, pstate);
	return pos ? pos->frequency : 0;
}

static void apple_soc_cpufreq_record_cur(struct cpufreq_policy *policy,
					 unsigned int cur, bool record_stats)
{
	WRITE_ONCE(policy->cur, cur);
	if (record_stats) {
		unsigned long max_freq = arch_scale_freq_ref(policy->cpu) ?:
					 policy->cpuinfo.max_freq;

		cpufreq_stats_record_transition(policy, cur);
		if (max_freq && cpumask_available(policy->related_cpus) &&
		    !cpumask_empty(policy->related_cpus))
			arch_set_freq_scale(policy->related_cpus, cur, max_freq);
	}
}

/* Called with priv->lock held. */
static void apple_soc_cpufreq_publish_cur(struct apple_cpu_priv *priv,
					  unsigned int pstate,
					  bool record_stats)
{
	struct cpufreq_policy *policy = priv->policy;
	unsigned int cur;

	if (!policy || !policy->freq_table)
		return;

	cur = apple_soc_cpufreq_pstate_freq(policy, pstate);
	if (!cur && pstate == priv->cap_pstate)
		cur = priv->cap_freq;
	if (cur)
		apple_soc_cpufreq_record_cur(policy, cur, record_stats);
}

/*
 * Discards an unaccepted pending request and restores policy->cur to the
 * accepted hardware state. Called with priv->lock held.
 */
static int apple_soc_cpufreq_drop_pending(struct apple_cpu_priv *priv)
{
	int pstate = priv->pending_pstate;

	if (pstate >= 0) {
		priv->pending_pstate = -1;
		apple_soc_cpufreq_publish_cur(priv, priv->expected_pstate, false);
	}
	return pstate;
}

/*
 * Returns true when every valid entry in @freq_table has a non-zero frequency
 * and a distinct hardware P-state, so an indexed fast-switch entry's frequency
 * is uniquely canonical for its P-state.
 */
static bool
apple_soc_cpufreq_pstates_unique(const struct cpufreq_frequency_table *freq_table)
{
	const struct cpufreq_frequency_table *pos, *other;

	cpufreq_for_each_valid_entry(pos, freq_table) {
		if (!pos->frequency)
			return false;
		for (other = pos + 1; other->frequency != CPUFREQ_TABLE_END; other++) {
			if (other->frequency == CPUFREQ_ENTRY_INVALID)
				continue;
			if (other->driver_data == pos->driver_data)
				return false;
		}
	}
	return true;
}

/*
 * Clamps a requested, deferred, or restored lazy-verify P-state against the
 * current policy bounds and thermal ceiling using cpufreq's maximum-first OPP
 * resolution. When @known_freq is the canonical frequency of a valid entry for
 * @pstate and already lies within [min_f, max_f], both rounded table bounds
 * include it, avoiding the two full OPP scans and reverse lookup.
 * Called with priv->lock held.
 */
static unsigned int
apple_soc_cpufreq_clamp_pstate_freq(struct apple_cpu_priv *priv,
				    unsigned int pstate,
				    unsigned int known_freq)
{
	struct cpufreq_policy *policy = priv->policy;

	if (policy && policy->freq_table) {
		unsigned int max_f = priv->policy_bounds_valid ?
				     priv->policy_max_freq :
				     READ_ONCE(policy->max);
		unsigned int min_f = priv->policy_bounds_valid ?
				     priv->policy_min_freq :
				     READ_ONCE(policy->min);
		bool known_valid = priv->unique_pstates && known_freq &&
				   known_freq != CPUFREQ_ENTRY_INVALID &&
				   known_freq != CPUFREQ_TABLE_END;
		unsigned int cur_f;
		unsigned int low_f = UINT_MAX, low_p = pstate;
		unsigned int eff_max_f = 0, eff_max_p = pstate;
		unsigned int eff_min_f = UINT_MAX, eff_min_p = pstate;
		struct cpufreq_frequency_table *pos;

		if (policy->constraints.max_freq.default_value) {
			s32 qos_max = freq_qos_read_value(&policy->constraints,
							  FREQ_QOS_MAX);
			s32 qos_min = freq_qos_read_value(&policy->constraints,
							  FREQ_QOS_MIN);

			if (qos_max >= 0)
				max_f = policy->cpuinfo.max_freq ?
					min_t(unsigned int, qos_max,
					      policy->cpuinfo.max_freq) :
					(unsigned int)qos_max;
			if (qos_min >= 0)
				min_f = max_t(unsigned int, qos_min,
					      policy->cpuinfo.min_freq);
		}

		if (known_valid && known_freq >= min_f && known_freq <= max_f)
			return min(pstate, priv->cap_pstate);

		cur_f = known_valid ? known_freq :
			apple_soc_cpufreq_pstate_freq(policy, pstate);

		/* Resolve maximum first; a ceiling below all OPPs selects the lowest OPP. */
		cpufreq_for_each_valid_entry(pos, policy->freq_table) {
			if (pos->frequency < low_f) {
				low_f = pos->frequency;
				low_p = pos->driver_data;
			}
			if (pos->frequency <= max_f && pos->frequency >= eff_max_f) {
				eff_max_f = pos->frequency;
				eff_max_p = pos->driver_data;
			}
		}
		if (!eff_max_f && low_f != UINT_MAX) {
			eff_max_f = low_f;
			eff_max_p = low_p;
		}
		if (eff_max_f) {
			min_f = min(min_f, eff_max_f);
			cpufreq_for_each_valid_entry(pos, policy->freq_table) {
				if (pos->frequency >= min_f &&
				    pos->frequency <= eff_max_f &&
				    pos->frequency <= eff_min_f) {
					eff_min_f = pos->frequency;
					eff_min_p = pos->driver_data;
				}
			}
			if (eff_min_f == UINT_MAX) {
				eff_min_f = eff_max_f;
				eff_min_p = eff_max_p;
			}
			if (cur_f > eff_max_f)
				pstate = eff_max_p;
			else if (cur_f && cur_f < eff_min_f)
				pstate = eff_min_p;
		}
	}
	return min(pstate, priv->cap_pstate);
}

static unsigned int apple_soc_cpufreq_clamp_pstate(struct apple_cpu_priv *priv,
						   unsigned int pstate)
{
	return apple_soc_cpufreq_clamp_pstate_freq(priv, pstate, 0);
}

static bool apple_soc_cpufreq_park_allowed(struct apple_cpu_priv *priv)
{
	return apple_soc_cpufreq_clamp_pstate(priv, priv->park_pstate) ==
	       priv->park_pstate;
}

static int apple_soc_cpufreq_unpark(struct apple_cpu_priv *priv, bool last);
static void apple_soc_cpufreq_try_park_idle(struct apple_cpu_priv *priv,
					    bool from_verify);

static enum hrtimer_restart apple_soc_cpufreq_verify(struct hrtimer *timer)
{
	struct apple_cpu_priv *priv = container_of(timer, struct apple_cpu_priv,
						   verify_timer);
	unsigned int expected;
	bool report = false, park_report;
	unsigned long flags;
	u64 reg, park_reg;

	raw_spin_lock_irqsave(&priv->lock, flags);
	if (priv->transition_failed)
		goto out;
	/* The timer is armed while parked only when a restore is owed. */
	if (priv->parked) {
		apple_soc_cpufreq_unpark(priv, false);
		goto out;
	}

	/*
	 * Re-armed with hrtimer_start(), never forwarded: a request may have
	 * queued the timer again while this callback waited for the lock.
	 */
	reg = readq_relaxed(priv->reg_base + APPLE_DVFS_CMD);
	if (reg & APPLE_DVFS_CMD_BUSY) {
		ktime_t now = ktime_get();

		if (priv->policy && !READ_ONCE(priv->policy->fast_switch_enabled))
			apple_soc_cpufreq_drop_pending(priv);

		if (ktime_after(now, priv->verify_deadline))
			apple_soc_cpufreq_fail(priv, reg);
		else if (priv->pending_pstate >= 0) {
			hrtimer_start(timer, ns_to_ktime(priv->retry_ns),
				      HRTIMER_MODE_REL_HARD);
			priv->retry_ns = min(priv->retry_ns * 2,
					     priv->transition_ns);
		}
		else
			hrtimer_start(timer, priv->verify_deadline,
				      HRTIMER_MODE_ABS_HARD);
	} else if (priv->pending_pstate >= 0) {
		if (priv->policy && !READ_ONCE(priv->policy->fast_switch_enabled)) {
			apple_soc_cpufreq_drop_pending(priv);
			if (FIELD_GET(APPLE_DVFS_CMD_PS1, reg) != priv->expected_pstate)
				apple_soc_cpufreq_fail(priv, reg);
		} else {
			unsigned int pstate =
				apple_soc_cpufreq_clamp_pstate(priv, priv->pending_pstate);

			if (apple_soc_cpufreq_lazy_write(priv, reg, pstate))
				apple_soc_cpufreq_verify_later(priv);
			if (!priv->transition_failed) {
				priv->pending_pstate = -1;
				apple_soc_cpufreq_publish_cur(priv, pstate, true);
			}
		}
	} else if (FIELD_GET(APPLE_DVFS_CMD_PS1, reg) != priv->expected_pstate) {
		apple_soc_cpufreq_fail(priv, reg);
	} else {
		apple_soc_cpufreq_try_park_idle(priv, true);
	}
out:
	if (priv->failure_unreported) {
		priv->failure_unreported = false;
		report = true;
		reg = priv->failure_command;
		expected = priv->expected_pstate;
	}
	park_report = apple_soc_cpufreq_park_unreported(priv, &park_reg);
	raw_spin_unlock_irqrestore(&priv->lock, flags);
	if (report)
		apple_soc_cpufreq_report(priv, reg, expected);
	if (park_report)
		apple_soc_cpufreq_park_report(priv, park_reg);
	return HRTIMER_NORESTART;
}

/*
 * Requests @pstate without waiting, see "Lazy verification" above. Sets
 * *@accepted to true when hardware accepted @pstate (written immediately or
 * already matching expected_pstate), and false when queued behind busy DVFS
 * or on error. Called with priv->lock held.
 */
static int apple_soc_cpufreq_lazy_set(struct apple_cpu_priv *priv,
				      unsigned int pstate, bool *accepted)
{
	u64 reg;

	*accepted = false;

	if (priv->transition_failed)
		return -EIO;

	reg = readq_relaxed(priv->reg_base + APPLE_DVFS_CMD);
	if (reg & APPLE_DVFS_CMD_BUSY) {
		/* Retry about when the transition should have finished. */
		ktime_t now = ktime_get();
		ktime_t at = ktime_add_ns(priv->write_time, priv->transition_ns);

		if (ktime_before(at, ktime_add_ns(now, APPLE_DVFS_RETRY_NS)))
			at = ktime_add_ns(now, APPLE_DVFS_RETRY_NS);
		priv->pending_pstate = pstate;
		if (!hrtimer_active(&priv->verify_timer) &&
		    ktime_after(now, priv->verify_deadline))
			priv->verify_deadline =
				ktime_add_us(now, apple_soc_cpufreq_timeout(priv->info));
		if (!hrtimer_is_queued(&priv->verify_timer) ||
		    ktime_after(hrtimer_get_softexpires(&priv->verify_timer), at))
			hrtimer_start(&priv->verify_timer, at, HRTIMER_MODE_ABS_HARD);
		return 0;
	}

	/* An idle cluster has accepted, or refused, the previous request. */
	if (apple_soc_cpufreq_lazy_write(priv, reg, pstate)) {
		if (!hrtimer_is_queued(&priv->verify_timer))
			apple_soc_cpufreq_verify_later(priv);
	} else if (priv->transition_failed) {
		/* Let the timer report it, outside the scheduler. */
		hrtimer_start(&priv->verify_timer, 0, HRTIMER_MODE_REL_HARD);
		return -EIO;
	}
	priv->pending_pstate = -1;
	*accepted = true;
	return 0;
}

/*
 * Requests the frequency table entry @index from the scheduler's fast-switch
 * path, at most the fast die-temperature limit, and returns the frequency
 * requested, or 0 on failure. The request is committed: the cluster applies
 * it within microseconds.
 */
static unsigned int apple_soc_cpufreq_lazy_request(struct cpufreq_policy *policy,
						   unsigned int index)
{
	struct apple_cpu_priv *priv = policy->driver_data;
	unsigned int pstate = policy->freq_table[index].driver_data;
	unsigned int freq = policy->freq_table[index].frequency;
	unsigned long flags;
	bool accepted;
	int ret;

	if (pstate < priv->info->min_pstate || pstate > priv->info->max_pstate)
		return 0;

	raw_spin_lock_irqsave(&priv->lock, flags);
	priv->waited = false;
	priv->asked_pstate = pstate;
	pstate = apple_soc_cpufreq_clamp_pstate_freq(priv, pstate, freq);
	if (pstate != priv->asked_pstate) {
		unsigned int clamped_freq = apple_soc_cpufreq_pstate_freq(policy, pstate);

		if (clamped_freq)
			freq = clamped_freq;
		else if (pstate == priv->cap_pstate && priv->cap_freq)
			freq = priv->cap_freq;
	}
	/*
	 * A request supersedes parking, see "Idle parking": the restore
	 * writes it, and records it as accepted then.
	 */
	if (priv->parked) {
		priv->pending_pstate = pstate;
		ret = apple_soc_cpufreq_unpark(priv, false);
		/*
		 * A restore that ran here clamped the request to the limits in
		 * force now and published what it wrote: report that.
		 */
		if (!ret && !priv->parked) {
			freq = READ_ONCE(policy->cur);
			raw_spin_unlock_irqrestore(&priv->lock, flags);
			return freq;
		}
		accepted = false;
	} else {
		ret = apple_soc_cpufreq_lazy_set(priv, pstate, &accepted);
	}
	if (!ret)
		apple_soc_cpufreq_record_cur(policy, freq, accepted);
	raw_spin_unlock_irqrestore(&priv->lock, flags);
	return ret ? 0 : freq;
}

/*
 * Reconciles a verify_transition cluster's accepted or pending P-state toward
 * @target, clamped to current policy bounds and thermal cap, updates
 * policy->cur, and records cpufreq_stats when hardware accepts the P-state.
 * Called with priv->lock held.
 *
 * Returns the P-state the cluster was moved to, or -1.
 */
static int apple_soc_cpufreq_lazy_reconcile(struct apple_cpu_priv *priv,
					    unsigned int target)
{
	unsigned int requested, pstate;
	bool accepted;

	if (priv->waited ||
	    (priv->policy && !READ_ONCE(priv->policy->fast_switch_enabled)))
		return -1;

	requested = priv->pending_pstate >= 0 ? priv->pending_pstate :
						priv->expected_pstate;
	pstate = apple_soc_cpufreq_clamp_pstate(priv, target);
	if (priv->parked && !apple_soc_cpufreq_park_allowed(priv)) {
		if (pstate != requested)
			priv->pending_pstate = pstate;
		if (apple_soc_cpufreq_unpark(priv, false))
			return -1;
		if (priv->parked && pstate != requested)
			apple_soc_cpufreq_publish_cur(priv, pstate, false);
		return pstate;
	}
	if (pstate == requested) {
		if (!priv->parked && apple_soc_cpufreq_park_allowed(priv))
			apple_soc_cpufreq_try_park_idle(priv, false);
		return -1;
	}
	if (priv->parked) {
		/* Pending until the restore writes it, see "Idle parking". */
		priv->pending_pstate = pstate;
		accepted = false;
	} else if (apple_soc_cpufreq_lazy_set(priv, pstate, &accepted)) {
		return -1;
	}

	apple_soc_cpufreq_publish_cur(priv, pstate, accepted);
	return pstate;
}

/*
 * Applies a new fast die-temperature limit, whose highest P-state is @cap at
 * @freq, to a verify_transition cluster at once. schedutil picks up a lower
 * limit only at its next frequency update, which a nohz_full CPU running with
 * its tick stopped may not have for a long time. The cluster is moved to the
 * P-state the scheduler last asked for, at most @cap, and later requests are
 * clamped to @cap. That also restores the request when the limit rises
 * again before schedutil has seen it fall: the QoS request is then left
 * unchanged, so schedutil does not ask again.
 *
 * Waited-for requests own the cluster from apple_soc_cpufreq_drain() to the
 * next fast-switch request, and the core applies the limit to them.
 *
 * Returns the P-state the cluster was moved to, or -1.
 */
static int apple_soc_cpufreq_lazy_cap(struct apple_cpu_priv *priv,
				      unsigned int cap, unsigned int freq)
{
	unsigned long flags;
	int moved;

	raw_spin_lock_irqsave(&priv->lock, flags);
	priv->cap_pstate = cap;
	priv->cap_freq = freq;
	moved = apple_soc_cpufreq_lazy_reconcile(priv, priv->asked_pstate);
	raw_spin_unlock_irqrestore(&priv->lock, flags);
	return moved;
}

/*
 * Stops lazy verification ahead of a waited-for request: cancels the verify
 * timer, reports a failure it had yet to report, and drops the pending
 * request, returning its P-state or -1. No fast-switch request runs
 * concurrently to queue the timer again.
 */
static int apple_soc_cpufreq_drain(struct apple_cpu_priv *priv)
{
	unsigned int expected;
	unsigned long flags;
	bool report, park_report, parked;
	int pstate;
	u64 reg, park_reg;

	/*
	 * First, so that no fast die-temperature sample queues the timer
	 * again, and no idle CPU parks the cluster.
	 */
	raw_spin_lock_irqsave(&priv->lock, flags);
	priv->waited = true;
	parked = priv->parked;
	raw_spin_unlock_irqrestore(&priv->lock, flags);

	/*
	 * A waited-for request supersedes parking: restore a parked cluster
	 * once its park request has finished, see "Idle parking". Wait for
	 * that without the lock, which a waking CPU may take meanwhile.
	 */
	if (parked) {
		readq_poll_timeout_atomic(priv->reg_base + APPLE_DVFS_CMD, reg,
					  !(reg & APPLE_DVFS_CMD_BUSY), 1,
					  apple_soc_cpufreq_timeout(priv->info));
		raw_spin_lock_irqsave(&priv->lock, flags);
		if (priv->parked)
			apple_soc_cpufreq_unpark(priv, true);
		raw_spin_unlock_irqrestore(&priv->lock, flags);
	}

	hrtimer_cancel(&priv->verify_timer);

	raw_spin_lock_irqsave(&priv->lock, flags);
	pstate = apple_soc_cpufreq_drop_pending(priv);
	if (pstate >= 0)
		pstate = apple_soc_cpufreq_clamp_pstate(priv, pstate);
	report = priv->failure_unreported;
	priv->failure_unreported = false;
	reg = priv->failure_command;
	expected = priv->expected_pstate;
	park_report = apple_soc_cpufreq_park_unreported(priv, &park_reg);
	raw_spin_unlock_irqrestore(&priv->lock, flags);

	if (report)
		apple_soc_cpufreq_report(priv, reg, expected);
	if (park_report)
		apple_soc_cpufreq_park_report(priv, park_reg);
	return pstate;
}

/*
 * Idle parking (verify_transition SoCs)
 *
 * schedutil only runs from scheduler events on a cluster's CPUs, so an idle
 * cluster keeps the last state it was asked for, and its voltage with it.
 * A cluster whose CPUs are all idle is moved to its slowest state instead,
 * and back to cpufreq's request when the first of them wakes.
 *
 * The deepest idle state calls apple_soc_cpufreq_park_enter() before its CPU
 * idles and apple_soc_cpufreq_park_exit() once it wakes, see
 * <linux/soc/apple/cpuidle.h>. A CPU takes part only if its CPU latency
 * limit allows a transition of the cluster: it runs at the slowest state
 * until the restore is done. The last CPU of the cluster to take part parks
 * it, unless one of them has a timer due within APPLE_PARK_MIN_IDLE_NS. An
 * offline CPU never takes part, so a cluster with an offline CPU does not
 * park, and a CPU coming online never finds its cluster parked.
 *
 * park_idle counts the CPUs taking part, and the wakeups among them; the
 * cluster's parked flag is set under its lock. The last CPU in sets the flag
 * and reads park_idle again before it writes the park request; a waking CPU
 * counts itself out before it reads the flag; both with full barriers. So
 * either the park is called off, or every CPU that wakes after it sees it,
 * and takes the lock to restore the cluster before it runs anything. The
 * park is also called off if any CPU has woken since the last CPU counted
 * itself in, so the timers it read are those of the CPUs' current idle. Only
 * the last CPU in and the waking CPUs that find the cluster parked take the
 * lock, and no holder of the lock waits for the cluster.
 *
 * Nothing in the idle path waits for the cluster. A park request takes as
 * long as any transition; a CPU that wakes before it is done leaves the
 * restore owed to the verify timer and goes on at the slowest state, and
 * the timer writes the restore once the park request has finished, unless a
 * fast switch does first. A cluster parks only with the verify timer idle,
 * so a parked cluster's timer runs only for an owed restore. A park request
 * still busy a transition timeout after it was written is a transition
 * failure like any other: requests stop. Each park and restore command is
 * read back before the lock is dropped, so the next holder of the lock
 * reads the command register after it.
 *
 * cpufreq stays the only owner of the request, and does not see a park:
 * parking changes neither policy->cur nor the expected state, the pending
 * request or the verify deadline, and ->get() reports the expected state of
 * a cluster that is not at it. The expected state is cpufreq's last request,
 * clamped to the limits and accepted by the cluster, which a cluster parks
 * only with: while fast-switch requests own it, with no request pending and
 * no failure. The restore writes the pending request if there is one, else
 * the expected state, clamped to the limits in force then, as a lazily
 * verified request like any other.
 *
 * A request of cpufreq supersedes parking. A fast switch becomes the pending
 * request, which the restore writes at once, or, while the park request
 * runs, once it has finished; a new limit becomes the pending request, which
 * the restore writes when a CPU wakes. Either is accepted, for policy->cur
 * aside, only once written, as for a request that finds the cluster busy. A
 * waited-for request (see apple_soc_cpufreq_drain()) restores the cluster
 * before its own, waiting for the park request to finish, and stops parking
 * until the next fast switch, which covers suspend and resume.
 *
 * If the cluster did not take the park request, it parks no more; the
 * restore is written all the same, once. The verify timer reports it,
 * outside the idle path.
 *
 * ->init() hands a cluster to the idle hooks, and ->exit() takes it back:
 * it stops handing it out, then waits for the cluster's own CPUs to leave
 * the hooks, keeping the cluster their enter hook returned until then, see
 * apple_soc_cpufreq_park_withdraw().
 */

/*
 * Makes a park or restore command visible to the next holder of priv->lock:
 * a read of the command register completes only after the write before it
 * has reached the register, and readq() completes before the unlock. Called
 * with priv->lock held, after the write.
 */
static void apple_soc_cpufreq_park_flush(struct apple_cpu_priv *priv)
{
	readq(priv->reg_base + APPLE_DVFS_CMD);
}

/*
 * Parks the cluster if it can, for the last CPU in, whose count made
 * priv->park_idle @idle. Called with priv->lock held.
 */
static void apple_soc_cpufreq_park_now(struct apple_cpu_priv *priv, u64 idle,
				       bool from_verify)
{
	ktime_t next = KTIME_MAX;
	unsigned int cpu;
	u64 reg;

	if (priv->parked || priv->park_failed || priv->transition_failed ||
	    priv->waited || !priv->policy ||
	    !READ_ONCE(priv->policy->fast_switch_enabled) ||
	    priv->pending_pstate >= 0 ||
	    priv->expected_pstate == priv->park_pstate ||
	    !apple_soc_cpufreq_park_allowed(priv) ||
	    (from_verify ? hrtimer_is_queued(&priv->verify_timer) :
			   hrtimer_active(&priv->verify_timer)))
		return;

	/*
	 * Each CPU wrote its next timer before its fully ordered count, which
	 * @idle includes. A CPU that has written again since has woken first:
	 * the check of park_idle below then calls the park off.
	 */
	for_each_cpu(cpu, &priv->park_cpus)
		next = min(next, READ_ONCE(*per_cpu_ptr(priv->park_next, cpu)));
	if (ktime_before(next, ktime_add_ns(ktime_get(), APPLE_PARK_MIN_IDLE_NS)))
		return;

	/* The last request still running or refused: the verify timer's. */
	reg = readq_relaxed(priv->reg_base + APPLE_DVFS_CMD);
	if ((reg & APPLE_DVFS_CMD_BUSY) ||
	    FIELD_GET(APPLE_DVFS_CMD_PS1, reg) != priv->expected_pstate)
		return;

	WRITE_ONCE(priv->parked, true);
	/* Either a CPU waking now sees the flag, or this sees it wake. */
	smp_mb();
	if (atomic64_read(&priv->park_idle) != idle) {
		WRITE_ONCE(priv->parked, false);
		return;
	}

	apple_soc_cpufreq_write(priv, reg, priv->park_pstate);
	apple_soc_cpufreq_park_flush(priv);
	priv->park_time = ktime_get();
	priv->parks++;
}

static void apple_soc_cpufreq_park(struct apple_cpu_priv *priv, u64 idle)
{
	apple_soc_cpufreq_park_now(priv, idle, false);
}

static void apple_soc_cpufreq_try_park_idle(struct apple_cpu_priv *priv,
					    bool from_verify)
{
	u64 idle;

	if (!priv->park_nr_cpus)
		return;
	idle = atomic64_read_acquire(&priv->park_idle);
	if ((idle & APPLE_PARK_IDLE_CPUS) == priv->park_nr_cpus)
		apple_soc_cpufreq_park_now(priv, idle, from_verify);
}

/*
 * Ends a park once the park request has finished, writing the pending
 * request, or else the expected state, clamped to the limits, as a lazily
 * verified request. While the park request runs, the restore is owed to the
 * verify timer; with @last, the park request has had its time, and still
 * running is a failure. Returns 0, or -EIO on a failure. Called with
 * priv->lock held and the cluster parked.
 */
static int apple_soc_cpufreq_unpark(struct apple_cpu_priv *priv, bool last)
{
	u32 timeout = apple_soc_cpufreq_timeout(priv->info);
	unsigned int pstate, expected = priv->expected_pstate;
	u64 reg = readq_relaxed(priv->reg_base + APPLE_DVFS_CMD);
	bool restored = false;

	if (reg & APPLE_DVFS_CMD_BUSY) {
		ktime_t now = ktime_get();

		if (!last && ktime_before(now, ktime_add_us(priv->park_time, timeout))) {
			/* Retry about when the park request should be done. */
			ktime_t at = ktime_add_ns(priv->park_time,
						  priv->transition_ns);

			at = max(at, ktime_add_ns(now, APPLE_DVFS_RETRY_NS));
			hrtimer_start(&priv->verify_timer, at, HRTIMER_MODE_ABS_HARD);
			return 0;
		}
		WRITE_ONCE(priv->parked, false);
		apple_soc_cpufreq_park_fail(priv, reg);
		/* Drops the pending request, and policy->cur with it. */
		apple_soc_cpufreq_fail(priv, reg);
		/* Let the timer report it, outside this path. */
		hrtimer_start(&priv->verify_timer, 0, HRTIMER_MODE_REL_HARD);
		return -EIO;
	}
	if (FIELD_GET(APPLE_DVFS_CMD_PS1, reg) != priv->park_pstate)
		apple_soc_cpufreq_park_fail(priv, reg);

	/* The limits may have changed since the request was clamped. */
	pstate = apple_soc_cpufreq_clamp_pstate(priv, priv->pending_pstate >= 0 ?
						priv->pending_pstate : expected);
	if (FIELD_GET(APPLE_DVFS_CMD_PS1, reg) == pstate) {
		priv->expected_pstate = pstate;
	} else {
		apple_soc_cpufreq_lazy_issue(priv, reg, pstate);
		apple_soc_cpufreq_park_flush(priv);
		priv->restores++;
		restored = true;
	}
	if (priv->pending_pstate >= 0 || pstate != expected)
		apple_soc_cpufreq_publish_cur(priv, pstate, true);
	priv->pending_pstate = -1;
	WRITE_ONCE(priv->parked, false);
	/*
	 * Verify a written restore or report a refused park; skip the timer
	 * when the cluster already holds the target state after a clean park.
	 */
	if ((restored || priv->park_unreported) &&
	    !hrtimer_is_queued(&priv->verify_timer))
		apple_soc_cpufreq_verify_later(priv);
	return 0;
}

/* A CPU of @priv's cluster idles, see "Idle parking". */
static bool apple_soc_cpufreq_park_idle(struct apple_cpu_priv *priv,
					unsigned int cpu, ktime_t next_wake,
					s64 latency_limit_ns)
{
	unsigned long flags;
	u64 idle;

	if (latency_limit_ns < priv->policy->cpuinfo.transition_latency)
		return false;

	WRITE_ONCE(*per_cpu_ptr(priv->park_next, cpu), next_wake);
	/* Fully ordered, see apple_soc_cpufreq_park(). */
	idle = atomic64_inc_return(&priv->park_idle);
	if ((idle & APPLE_PARK_IDLE_CPUS) == priv->park_nr_cpus) {
		raw_spin_lock_irqsave(&priv->lock, flags);
		apple_soc_cpufreq_park(priv, idle);
		raw_spin_unlock_irqrestore(&priv->lock, flags);
	}
	return true;
}

/* A CPU that took part in parking @priv's cluster has woken. */
static void apple_soc_cpufreq_park_wake(struct apple_cpu_priv *priv)
{
	unsigned long flags;

	atomic64_add(APPLE_PARK_LEAVE, &priv->park_idle);
	/* Pairs with the barrier in apple_soc_cpufreq_park(). */
	smp_mb__after_atomic();
	if (!READ_ONCE(priv->parked))
		return;

	raw_spin_lock_irqsave(&priv->lock, flags);
	if (priv->parked)
		apple_soc_cpufreq_unpark(priv, false);
	raw_spin_unlock_irqrestore(&priv->lock, flags);
}

static void *apple_soc_cpufreq_park_enter(unsigned int cpu, ktime_t next_wake,
					  s64 latency_limit_ns)
{
	/* Pairs with the release in apple_soc_cpufreq_park_publish(). */
	struct apple_cpu_priv *priv = smp_load_acquire(per_cpu_ptr(&apple_park_priv, cpu));

	if (priv && apple_soc_cpufreq_park_idle(priv, cpu, next_wake,
						latency_limit_ns))
		return priv;
	return NULL;
}

/* @cookie is the cluster that the enter hook returned. */
static void apple_soc_cpufreq_park_exit(void *cookie)
{
	apple_soc_cpufreq_park_wake(cookie);
}

static const struct apple_cpuidle_park_ops apple_soc_cpufreq_park_ops = {
	.enter = apple_soc_cpufreq_park_enter,
	.exit = apple_soc_cpufreq_park_exit,
};

/* Sets the cluster up to park, at the slowest state of its frequency table. */
static int apple_soc_cpufreq_park_setup(struct apple_cpu_priv *priv)
{
	struct cpufreq_policy *policy = priv->policy;
	struct cpufreq_frequency_table *p;
	unsigned int slowest = UINT_MAX;

	priv->park_next = alloc_percpu(ktime_t);
	if (!priv->park_next)
		return -ENOMEM;

	cpufreq_for_each_valid_entry(p, policy->freq_table) {
		if (p->frequency < slowest) {
			slowest = p->frequency;
			priv->park_pstate = p->driver_data;
		}
	}
	/*
	 * policy->related_cpus is filled after ->init(); policy->cpus has
	 * every CPU of the cluster, online or not.
	 */
	cpumask_copy(&priv->park_cpus, policy->cpus);
	priv->park_nr_cpus = cpumask_weight(&priv->park_cpus);
	return 0;
}

/* Hands the cluster to the idle hooks. */
static void apple_soc_cpufreq_park_publish(struct apple_cpu_priv *priv)
{
	unsigned int cpu;

	guard(mutex)(&apple_park_lock);
	for_each_cpu(cpu, &priv->park_cpus) {
		/* Publishes the set-up to the idle hooks. */
		smp_store_release(per_cpu_ptr(&apple_park_priv, cpu), priv);
	}
	apple_park_any = true;
}

/*
 * Takes the cluster back from the idle hooks, from ->exit() once drained,
 * and returns once no CPU uses it. The cluster's CPUs may be online: the
 * core also calls ->exit() when a policy fails to come up. It holds the CPU
 * hotplug lock around ->exit().
 */
static void apple_soc_cpufreq_park_withdraw(struct apple_cpu_priv *priv)
{
	unsigned int cpu;

	scoped_guard(mutex, &apple_park_lock) {
		for_each_cpu(cpu, &priv->park_cpus)
			WRITE_ONCE(per_cpu(apple_park_priv, cpu), NULL);
	}
	/*
	 * Only the cluster's own CPUs read its pointers, and a CPU between
	 * the hooks keeps the cluster its enter hook returned: wait for those
	 * CPUs alone.
	 */
	apple_cpuidle_park_sync(&priv->park_cpus);
	free_percpu(priv->park_next);
	priv->park_next = NULL;
}

static void apple_soc_cpufreq_park_show_one(struct seq_file *m,
					    struct apple_cpu_priv *priv)
{
	unsigned int failures;
	u64 parks, restores;
	unsigned long flags;
	bool enabled;

	raw_spin_lock_irqsave(&priv->lock, flags);
	parks = priv->parks;
	restores = priv->restores;
	failures = priv->park_failures;
	enabled = !priv->park_failed && !priv->transition_failed;
	raw_spin_unlock_irqrestore(&priv->lock, flags);

	seq_printf(m, "cpus %*pbl parks %llu restores %llu failed %u enabled %d\n",
		   cpumask_pr_args(&priv->park_cpus), parks, restores, failures,
		   enabled);
}

/*
 * The "park" debugfs file: a line for each cluster that parks, with the park
 * and restore commands written, the failures, and whether it may park.
 */
static int apple_soc_cpufreq_park_show(struct seq_file *m, void *v)
{
	unsigned int cpu;

	guard(mutex)(&apple_park_lock);
	for_each_possible_cpu(cpu) {
		struct apple_cpu_priv *priv = per_cpu(apple_park_priv, cpu);

		if (priv && cpu == cpumask_first(&priv->park_cpus))
			apple_soc_cpufreq_park_show_one(m, priv);
	}
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(apple_soc_cpufreq_park);

/* Hands the idle hooks to cpuidle if a cluster parks. */
static void apple_soc_cpufreq_park_register(void)
{
	bool any;
	int ret;

	scoped_guard(mutex, &apple_park_lock)
		any = apple_park_any;
	if (!any)
		return;

	ret = apple_cpuidle_set_park_ops(&apple_soc_cpufreq_park_ops);
	if (ret) {
		if (ret != -ENODEV)
			pr_warn("apple-cpufreq: idle parking unavailable (%d)\n", ret);
		return;
	}
	apple_park_hooked = true;
	apple_park_debugfs = debugfs_create_dir("apple-cpufreq", NULL);
	debugfs_create_file("park", 0444, apple_park_debugfs, NULL,
			    &apple_soc_cpufreq_park_fops);
}

/* Removes the hooks; returns once no CPU is between them. */
static void apple_soc_cpufreq_park_unregister(void)
{
	if (!apple_park_hooked)
		return;
	debugfs_remove(apple_park_debugfs);
	apple_cpuidle_clear_park_ops(&apple_soc_cpufreq_park_ops);
	apple_park_hooked = false;
}

static int apple_soc_cpufreq_verify_policy(struct cpufreq_policy_data *data)
{
	struct cpufreq_policy *policy;
	struct apple_cpu_priv *priv;
	int ret;

	ret = cpufreq_generic_frequency_table_verify(data);
	if (ret)
		return ret;

	policy = cpufreq_cpu_get_raw(data->cpu);
	if (!policy)
		return 0;
	priv = policy->driver_data;
	if (priv && priv->info->verify_transition) {
		unsigned long flags;
		unsigned int requested;

		raw_spin_lock_irqsave(&priv->lock, flags);
		priv->policy_min_freq = data->min;
		priv->policy_max_freq = data->max;
		priv->policy_bounds_valid = true;
		/*
		 * Schedutil skips cpufreq_policy_apply_limits() when
		 * fast_switch_enabled is set, so reconcile the active or
		 * pending P-state immediately if new bounds clamp it.
		 */
		requested = priv->pending_pstate >= 0 ? priv->pending_pstate :
							priv->expected_pstate;
		apple_soc_cpufreq_lazy_reconcile(priv, requested);
		raw_spin_unlock_irqrestore(&priv->lock, flags);
	}
	return 0;
}

static int apple_soc_cpufreq_set_target(struct cpufreq_policy *policy,
					unsigned int index)
{
	struct apple_cpu_priv *priv = policy->driver_data;

	/* A waited-for request replaces a pending one, see "Lazy verification". */
	if (priv->info->verify_transition)
		apple_soc_cpufreq_drain(priv);

	return apple_soc_cpufreq_request(policy, index);
}

/*
 * On a verify_transition SoC policy->cur is the last fast-switch request,
 * which the cluster may not hold: it may still be pending, be lost to a
 * failure that stopped requests, or have been moved since by a fast
 * die-temperature limit, see apple_soc_cpufreq_lazy_cap(). The core skips a
 * suspend frequency equal to policy->cur, so settle the cluster first,
 * writing and verifying the pending request or reporting the failure, and
 * record the state it settled in as policy->cur before the generic suspend.
 */
static int apple_soc_cpufreq_suspend(struct cpufreq_policy *policy)
{
	struct apple_cpu_priv *priv = policy->driver_data;
	struct apple_fast_die *fd = priv->fast_die;

	/*
	 * A firmware-driven sleep stops the PMP, and its driver starts it again only after the
	 * CPUs are back: the first samples after the wake find it down. Give it the same time to
	 * come back as at boot. Jiffies don't count the sleep.
	 */
	if (fd && fd->report && pm_suspend_via_firmware()) {
		spin_lock_bh(&fd->lock);
		fd->start = jiffies;
		fd->warned = false;
		spin_unlock_bh(&fd->lock);
	}

	if (priv->info->verify_transition) {
		int pstate = apple_soc_cpufreq_drain(priv);
		unsigned int old_freq, freq;
		unsigned long flags;
		int ret;

		if (policy->suspend_freq && policy->freq_table) {
			int idx = cpufreq_table_find_index_h(policy,
							     policy->suspend_freq,
							     false);
			if (idx >= 0)
				pstate = policy->freq_table[idx].driver_data;
		}
		raw_spin_lock_irqsave(&priv->lock, flags);
		if (pstate < 0)
			pstate = priv->expected_pstate;
		pstate = apple_soc_cpufreq_clamp_pstate(priv, pstate);
		old_freq = apple_soc_cpufreq_pstate_freq(policy,
							 priv->expected_pstate);
		if (!old_freq && priv->expected_pstate == priv->cap_pstate)
			old_freq = priv->cap_freq;
		raw_spin_unlock_irqrestore(&priv->lock, flags);

		ret = apple_soc_cpufreq_set_pstate(priv, pstate);
		if (ret) {
			if (policy->suspend_freq) {
				raw_spin_lock_irqsave(&priv->lock, flags);
				apple_soc_cpufreq_publish_cur(priv,
							      priv->expected_pstate,
							      false);
				raw_spin_unlock_irqrestore(&priv->lock, flags);
			}
			return ret;
		}
		freq = apple_soc_cpufreq_pstate_freq(policy, pstate);
		if (policy->suspend_freq && freq && freq != old_freq) {
			struct cpufreq_freqs freqs = {
				.old = old_freq ?: READ_ONCE(policy->cur),
				.new = freq,
			};

			cpufreq_freq_transition_begin(policy, &freqs);
			cpufreq_freq_transition_end(policy, &freqs, 0);
		} else if (freq) {
			apple_soc_cpufreq_record_cur(policy, freq, true);
		}
		return 0;
	}

	return cpufreq_generic_suspend(policy);
}

/* True between PM_HIBERNATION_PREPARE and PM_POST_HIBERNATION. */
static bool apple_soc_cpufreq_hibernation;

static int apple_soc_cpufreq_pm_notify(struct notifier_block *nb,
				       unsigned long action, void *data)
{
	if (action == PM_HIBERNATION_PREPARE)
		WRITE_ONCE(apple_soc_cpufreq_hibernation, true);
	else if (action == PM_POST_HIBERNATION)
		WRITE_ONCE(apple_soc_cpufreq_hibernation, false);
	return NOTIFY_DONE;
}

static struct notifier_block apple_soc_cpufreq_pm_nb = {
	.notifier_call = apple_soc_cpufreq_pm_notify,
};

static bool apple_soc_cpufreq_hibernate_is_restored(void)
{
	KUNIT_STATIC_STUB_REDIRECT(apple_soc_cpufreq_hibernate_is_restored);
	return pm_hibernate_is_restored();
}

static int apple_soc_cpufreq_hibernate_restored_cold(void)
{
	KUNIT_STATIC_STUB_REDIRECT(apple_soc_cpufreq_hibernate_restored_cold);
	return pm_hibernate_restored_cold();
}

/*
 * A firmware-driven sleep or cold hibernation restore powers the cluster down,
 * and it comes back in a performance state of the hardware's choosing, not the
 * one asked for at suspend. Take what it reads as the expected state again,
 * before the governor starts, rather than stopping every request as if someone
 * else owned it.
 */
static int apple_soc_cpufreq_resume(struct cpufreq_policy *policy)
{
	struct apple_cpu_priv *priv = policy->driver_data;
	bool hibernation = READ_ONCE(apple_soc_cpufreq_hibernation);
	unsigned long flags;
	u64 reg;

	if (hibernation && apple_soc_cpufreq_hibernate_is_restored() &&
	    priv->fast_die) {
		struct apple_fast_die *fd = priv->fast_die;

		spin_lock_irqsave(&fd->lock, flags);
		fd->start = jiffies;
		fd->warned = false;
		spin_unlock_irqrestore(&fd->lock, flags);
	}

	if (!priv->info->verify_transition ||
	    (!pm_resume_via_firmware() &&
	     !(hibernation && apple_soc_cpufreq_hibernate_restored_cold())))
		return 0;

	raw_spin_lock_irqsave(&priv->lock, flags);
	reg = readq_relaxed(priv->reg_base + APPLE_DVFS_CMD);
	if (!(reg & APPLE_DVFS_CMD_BUSY)) {
		unsigned int now = FIELD_GET(APPLE_DVFS_CMD_PS1, reg);

		if (now != priv->expected_pstate)
			dev_info(priv->cpu_dev, "DVFS state %u after the sleep, %u before\n",
				 now, priv->expected_pstate);
		priv->expected_pstate = now;
		priv->transition_failed = false;
	}
	raw_spin_unlock_irqrestore(&priv->lock, flags);

	return 0;
}

static unsigned int apple_soc_cpufreq_fast_switch(struct cpufreq_policy *policy,
						  unsigned int target_freq)
{
	struct apple_cpu_priv *priv = policy->driver_data;
	/*
	 * Resolve the index here: policy->cached_resolved_idx can be rewritten
	 * by a concurrent limits update. target_freq is already clamped.
	 */
	int idx = cpufreq_table_find_index_l(policy, target_freq, false);
	unsigned int freq;

	if (idx < 0)
		return 0;
	if (priv->info->verify_transition)
		return apple_soc_cpufreq_lazy_request(policy, idx);
	if (apple_soc_cpufreq_request(policy, idx))
		return 0;

	freq = policy->freq_table[idx].frequency;
	apple_soc_cpufreq_record_cur(policy, freq, true);
	return freq;
}

static int apple_soc_cpufreq_find_cluster(struct cpufreq_policy *policy,
					  void __iomem **reg_base,
					  const struct apple_soc_cpufreq_info **info,
					  struct device_node **cluster)
{
	struct of_phandle_args args;
	const struct of_device_id *match;
	int ret = 0;

	ret = of_perf_domain_get_sharing_cpumask(policy->cpu, "performance-domains",
						 "#performance-domain-cells",
						 policy->cpus, &args);
	if (ret < 0)
		return ret;

	match = of_match_node(apple_soc_cpufreq_of_match, args.np);
	if (!match || !of_device_is_available(args.np)) {
		of_node_put(args.np);
		return -ENODEV;
	}

	*info = match->data;

	*reg_base = of_iomap(args.np, 0);
	if (!*reg_base) {
		of_node_put(args.np);
		return -ENOMEM;
	}
	*cluster = args.np;

	return 0;
}

/* The fastest state whose power is at most @budget, or the slowest. */
static unsigned int apple_fast_die_fit(const struct apple_fast_die *fd,
				       u64 budget)
{
	unsigned int i, idx = 0;

	for (i = 0; i < fd->nr_states; i++)
		if (fd->power[i] <= budget)
			idx = i;

	return fd->policy->freq_table[idx].frequency;
}

/*
 * Map an effort to a frequency limit, in kHz: the fastest state whose power
 * fits a budget of (255 - effort) / 255 of the fastest state's power.  Any
 * mapping that lowers the limit monotonically as the effort rises would do,
 * since the firmware's loop is closed on the die temperature and corrects
 * the error; power is the natural axis for the output of a temperature
 * controller.
 */
static unsigned int apple_fast_die_limit(const struct apple_fast_die *fd,
					 unsigned int effort)
{
	/*
	 * Multiply first: dividing the fastest state's power by 255 first
	 * rounds it down, which would limit an unlimited cluster one state low.
	 */
	return apple_fast_die_fit(fd,
				  div_u64((u64)fd->power[fd->nr_states - 1] *
					  (APPLE_FAST_DIE_EFFORT_MAX - effort),
					  APPLE_FAST_DIE_EFFORT_MAX));
}

static ktime_t apple_fast_die_interval(const struct apple_fast_die *fd)
{
	if (!fd->waiting)
		return ms_to_ktime(APPLE_FAST_DIE_POLL_MS);
	if (!fd->warned)
		return ms_to_ktime(APPLE_FAST_DIE_WAIT_MS);
	return ms_to_ktime(APPLE_FAST_DIE_GAVE_UP_MS);
}

/* Arm the non-deferrable timer if the limit needs it.  Call with @lock held. */
static void apple_fast_die_arm(struct apple_fast_die *fd)
{
	if (fd->stopping || fd->polling ||
	    (fd->per_cpu && fd->limit >= fd->max))
		return;

	fd->polling = true;
	hrtimer_start(&fd->poll, apple_fast_die_interval(fd),
		      HRTIMER_MODE_REL_SOFT);
}

/*
 * Applies @limit to a verify_transition cluster at once, as its fastest state
 * at or below the limit, see apple_soc_cpufreq_lazy_cap().
 */
static void apple_fast_die_cap(struct apple_fast_die *fd, unsigned int limit)
{
	struct cpufreq_policy *policy = fd->policy;
	struct apple_cpu_priv *priv = policy->driver_data;
	struct cpufreq_frequency_table *pos;
	unsigned int cap = 0, freq = 0;

	if (!priv->info->verify_transition)
		return;

	cpufreq_for_each_valid_entry(pos, policy->freq_table) {
		if (pos->frequency <= limit && pos->driver_data > cap) {
			cap = pos->driver_data;
			freq = pos->frequency;
		}
	}
	/* Limits are frequency-table entries, see apple_fast_die_fit(). */
	if (!freq)
		return;
	/*
	 * apple_soc_cpufreq_lazy_cap() updates policy->cur under priv->lock
	 * so a static-governor handoff cannot race with a stale cur write.
	 */
	apple_soc_cpufreq_lazy_cap(priv, cap, freq);
}

/* Take a sample and queue an update if the limit changes.  Call with @lock held. */
static void apple_fast_die_sample(struct apple_fast_die *fd)
{
	struct apple_cpu_priv *priv = fd->policy->driver_data;
	unsigned int limit;
	u8 effort;
	int ret;

	ret = apple_pmp_report_fast_die_effort(fd->report, fd->lane, &effort);
	if (!ret) {
		limit = apple_fast_die_limit(fd, effort);
		fd->waiting = false;
	} else {
		limit = fd->fallback;
		/*
		 * The PMP stopped after it had run (a resume from disk restarts it):
		 * the wait, and its warning, start over from now.
		 */
		if (!fd->waiting && fd->report) {
			fd->start = jiffies;
			fd->warned = false;
		}
		fd->waiting = true;
		if (!fd->warned &&
		    time_after(jiffies, fd->start + APPLE_FAST_DIE_WARN_S * HZ)) {
			fd->warned = true;
			dev_warn(priv->cpu_dev,
				 "PMP not running after %d s (%d): fast die-temperature limit unavailable, CPUs %*pbl stay limited to %u kHz\n",
				 APPLE_FAST_DIE_WARN_S, ret,
				 cpumask_pr_args(fd->cpus), limit);
		}
	}

	if (limit != fd->limit) {
		WRITE_ONCE(fd->limit, limit);
		apple_fast_die_cap(fd, limit);
		schedule_work(&fd->work);
	}
}

static void apple_fast_die_work(struct work_struct *work)
{
	struct apple_fast_die *fd = container_of(work, struct apple_fast_die, work);
	struct apple_cpu_priv *priv = fd->policy->driver_data;
	unsigned int limit = READ_ONCE(fd->limit);
	int ret;

	ret = freq_qos_update_request(&fd->req, limit);
	if (ret >= 0) {
		/*
		 * Re-apply once the QoS aggregate reflects the lifted limit so
		 * a tickless cluster whose last fast-switch request
		 * (asked_pstate) has not been overwritten by a post-reconcile
		 * capped fast_switch() restores immediately without waiting for
		 * policy->update or a scheduler utilization callback. Hold
		 * fd->lock across the limit read and cap update so a concurrent
		 * lower sample cannot be overwritten by a stale high limit.
		 */
		spin_lock_bh(&fd->lock);
		apple_fast_die_cap(fd, fd->limit);
		spin_unlock_bh(&fd->lock);
		return;
	}

	dev_warn_ratelimited(priv->cpu_dev,
			     "failed to update the fast die-temperature limit: %d\n", ret);
	/* Make the next sample queue the update again, and make sure it comes. */
	spin_lock_bh(&fd->lock);
	if (fd->limit == limit) {
		fd->limit = 0;
		apple_fast_die_arm(fd);
	}
	spin_unlock_bh(&fd->lock);
}

static enum hrtimer_restart apple_fast_die_poll(struct hrtimer *t)
{
	struct apple_fast_die *fd = container_of(t, struct apple_fast_die, poll);
	enum hrtimer_restart restart = HRTIMER_NORESTART;

	spin_lock(&fd->lock);
	apple_fast_die_sample(fd);
	if (!fd->stopping && (!fd->per_cpu || fd->limit < fd->max)) {
		hrtimer_forward_now(t, apple_fast_die_interval(fd));
		restart = HRTIMER_RESTART;
	} else {
		fd->polling = false;
	}
	spin_unlock(&fd->lock);

	return restart;
}

static unsigned long apple_fast_die_tick_jiffies(void)
{
	return max(1UL, (unsigned long)APPLE_FAST_DIE_POLL_MS * HZ / MSEC_PER_SEC);
}

static bool apple_fast_die_claim_sample(struct apple_fast_die *fd,
					unsigned long now, unsigned long step)
{
	unsigned long last = READ_ONCE(fd->last_poll);

	while (time_after_eq(now, last + step)) {
		if (try_cmpxchg(&fd->last_poll, &last, now))
			return true;
	}

	return false;
}

static void apple_fast_die_tick(struct timer_list *t)
{
	struct apple_fast_die_timer *ft = timer_container_of(ft, t, timer);
	struct apple_fast_die *fd = ft->fd;
	unsigned long step = apple_fast_die_tick_jiffies();
	unsigned long now = jiffies;
	bool claimed = apple_fast_die_claim_sample(fd, now, step);
	unsigned long next;

	/*
	 * The first busy CPU of the cluster to run in a polling window takes
	 * the sample, unless the non-deferrable timer is sampling.
	 */
	if (claimed && spin_trylock(&fd->lock)) {
		if (!fd->polling) {
			apple_fast_die_sample(fd);
			apple_fast_die_arm(fd);
		}
		spin_unlock(&fd->lock);
	}
	if (claimed) {
		next = now + step;
	} else {
		next = READ_ONCE(fd->last_poll) + step;
		if (time_before_eq(next, now))
			next = now + 1;
	}
	mod_timer(t, next);
}

static int apple_fast_die_cpu_online(unsigned int cpu)
{
	struct apple_fast_die_timer *ft = per_cpu_ptr(&apple_fast_die_timers, cpu);

	if (!ft->fd)
		return 0;

	/* Wait for a running sample, which rearms the timer, before arming it. */
	timer_delete_sync(&ft->timer);
	ft->timer.expires = jiffies + apple_fast_die_tick_jiffies();
	add_timer_on(&ft->timer, cpu);

	return 0;
}

static int apple_fast_die_cpu_offline(unsigned int cpu)
{
	struct apple_fast_die_timer *ft = per_cpu_ptr(&apple_fast_die_timers, cpu);

	if (ft->fd)
		timer_delete_sync(&ft->timer);

	return 0;
}

/*
 * Called at the end of ->init(), with the CPU hotplug lock held.  The core
 * fills policy->related_cpus only after ->init() returns, and may call ->exit()
 * before it does, so the limit keeps its own copy of the cluster's CPUs.
 */
static int apple_fast_die_init(struct cpufreq_policy *policy,
			       struct device_node *cluster)
{
	struct apple_cpu_priv *priv = policy->driver_data;
	struct of_phandle_args args;
	struct apple_fast_die *fd;
	unsigned int cpu, i, n = 0;
	bool have_power = true;
	u8 effort;
	int parsed, ret;

	parsed = of_parse_phandle_with_fixed_args(cluster, "apple,fast-die-effort",
						  1, 0, &args);
	/*
	 * A disabled report means the board does not run the PMP: there is no
	 * effort to follow, as without the property.  The SoC's dtsi can then
	 * describe the lanes once for every board.
	 */
	if (!parsed && !of_device_is_available(args.np) &&
	    !priv->info->needs_thermal_policy) {
		of_node_put(args.np);
		return 0;
	}
	/* Required thermal admission must fail closed with an older DT. */
	if (parsed == -ENOENT && !priv->info->needs_thermal_policy)
		return 0;

	while (policy->freq_table[n].frequency != CPUFREQ_TABLE_END)
		n++;

	fd = kzalloc_flex(*fd, power, n);
	if (!fd) {
		ret = -ENOMEM;
		goto err_put;
	}
	fd->nr_states = n;
	if (!zalloc_cpumask_var(&fd->cpus, GFP_KERNEL)) {
		ret = -ENOMEM;
		goto err_free;
	}

	for (i = 0; i < n; i++) {
		unsigned long rate = policy->freq_table[i].frequency * 1000UL + 999;
		struct dev_pm_opp *opp = dev_pm_opp_find_freq_floor(priv->cpu_dev, &rate);

		if (IS_ERR(opp)) {
			ret = PTR_ERR(opp);
			goto err_free;
		}
		fd->power[i] = dev_pm_opp_get_power(opp);
		dev_pm_opp_put(opp);
		if (!fd->power[i])
			have_power = false;
	}
	/* Without an energy model, frequency stands in for power. */
	if (!have_power || priv->info->fast_die_freq_axis)
		for (i = 0; i < n; i++)
			fd->power[i] = policy->freq_table[i].frequency;

	fd->policy = policy;
	spin_lock_init(&fd->lock);
	INIT_WORK(&fd->work, apple_fast_die_work);
	hrtimer_setup(&fd->poll, apple_fast_die_poll, CLOCK_MONOTONIC,
		      HRTIMER_MODE_REL_SOFT);
	cpumask_copy(fd->cpus, policy->cpus);
	fd->per_cpu = apple_fast_die_hp_state > 0;
	for_each_cpu(cpu, fd->cpus)
		if (tick_nohz_full_cpu(cpu))
			fd->per_cpu = false;
	fd->max = policy->freq_table[n - 1].frequency;
	fd->fallback = apple_fast_die_fit(fd, div_u64(fd->power[n - 1], 3));
	fd->start = jiffies;
	fd->last_poll = fd->start - apple_fast_die_tick_jiffies();

	if (parsed) {
		/* The limit is meant to be there, so keep the fallback. */
		dev_warn(priv->cpu_dev,
			 "invalid apple,fast-die-effort (%d): CPUs %*pbl stay limited to %u kHz\n",
			 parsed, cpumask_pr_args(fd->cpus), fd->fallback);
		fd->warned = true;
	} else {
		fd->report = args.np;
		fd->lane = args.args[0];
	}

	/* Sample once at init so CPUs are not throttled when PMP is already running. */
	if (fd->report &&
	    !apple_pmp_report_fast_die_effort(fd->report, fd->lane, &effort)) {
		fd->limit = apple_fast_die_limit(fd, effort);
	} else {
		/* Hold the fallback limit until a sample finds the PMP running. */
		fd->limit = fd->fallback;
		fd->waiting = true;
	}
	ret = freq_qos_add_request(&policy->constraints, &fd->req, FREQ_QOS_MAX,
				   fd->limit);
	if (ret < 0)
		goto err_free;
	apple_fast_die_cap(fd, fd->limit);

	priv->fast_die = fd;

	if (fd->per_cpu) {
		for_each_cpu(cpu, fd->cpus) {
			struct apple_fast_die_timer *ft =
				per_cpu_ptr(&apple_fast_die_timers, cpu);

			timer_setup(&ft->timer, apple_fast_die_tick,
				    TIMER_DEFERRABLE | TIMER_PINNED);
			ft->fd = fd;
			if (cpu_online(cpu))
				apple_fast_die_cpu_online(cpu);
		}
	}

	spin_lock_bh(&fd->lock);
	apple_fast_die_arm(fd);
	spin_unlock_bh(&fd->lock);

	dev_dbg(priv->cpu_dev, "fast die-temperature limit set up, fallback %u kHz\n",
		fd->fallback);

	return 0;

err_free:
	free_cpumask_var(fd->cpus);
	kfree(fd);
err_put:
	if (!parsed)
		of_node_put(args.np);
	return ret;
}

static void apple_fast_die_exit(struct apple_cpu_priv *priv)
{
	struct apple_fast_die *fd = priv->fast_die;
	unsigned int cpu;

	if (!fd)
		return;

	/*
	 * Keep the update work from arming the hrtimer again, stop the per-CPU
	 * timers, which can arm it too, then the hrtimer, and then drain the
	 * update any of them may have queued.
	 */
	spin_lock_bh(&fd->lock);
	fd->stopping = true;
	spin_unlock_bh(&fd->lock);
	if (fd->per_cpu) {
		for_each_cpu(cpu, fd->cpus) {
			struct apple_fast_die_timer *ft =
				per_cpu_ptr(&apple_fast_die_timers, cpu);

			timer_shutdown_sync(&ft->timer);
			ft->fd = NULL;
		}
	}
	hrtimer_cancel(&fd->poll);
	cancel_work_sync(&fd->work);
	freq_qos_remove_request(&fd->req);

	priv->fast_die = NULL;
	of_node_put(fd->report);
	free_cpumask_var(fd->cpus);
	kfree(fd);
}

/*
 * Board thermal ownership of the higher states
 *
 * A SoC with needs_thermal_owner has no firmware limit known to Linux, so
 * without a board thermal policy every cluster is held at or below
 * max_unmanaged_pstate by a FREQ_QOS_MAX request. The thermal driver releases
 * that cap once its own protection limits the cluster, and restores it before
 * that protection goes away. Ownership belongs to each policy independently;
 * a new policy starts capped until its protection has been installed.
 *
 * Lock order: policy->rwsem, then apple_soc_thermal_owner_lock.
 */
static DEFINE_MUTEX(apple_soc_thermal_owner_lock);

static unsigned int apple_soc_cpufreq_unmanaged_max(struct cpufreq_policy *policy)
{
	struct apple_cpu_priv *priv = policy->driver_data;
	struct cpufreq_frequency_table *p;
	unsigned int cap = 0, low = UINT_MAX;

	cpufreq_for_each_valid_entry(p, policy->freq_table) {
		low = min(low, p->frequency);
		if (p->driver_data <= priv->info->max_unmanaged_pstate)
			cap = max(cap, p->frequency);
	}

	return cap ?: low;
}

static s32 apple_soc_cpufreq_owner_cap(struct cpufreq_policy *policy)
{
	struct apple_cpu_priv *priv = policy->driver_data;

	lockdep_assert_held(&apple_soc_thermal_owner_lock);

	return priv->thermal_owned ? FREQ_QOS_MAX_DEFAULT_VALUE :
		apple_soc_cpufreq_unmanaged_max(policy);
}

/**
 * apple_soc_cpufreq_set_thermal_owner() - hand the higher states to a thermal policy
 * @policy: policy of a cluster whose SoC needs a board thermal policy
 * @owned: true once the caller's own protection limits @policy, false before
 *	   that protection goes away
 *
 * Return: 0 on success, -ENODEV if this driver does not hold back @policy.
 */
int apple_soc_cpufreq_set_thermal_owner(struct cpufreq_policy *policy, bool owned)
{
	const char *driver = cpufreq_get_current_driver();
	struct apple_cpu_priv *priv;
	int ret = -ENODEV;

	guard(cpufreq_policy_read)(policy);
	guard(mutex)(&apple_soc_thermal_owner_lock);
	priv = policy->driver_data;
	if (driver && !strcmp(driver, apple_soc_cpufreq_driver.name) && priv &&
	    freq_qos_request_active(&priv->unmanaged_cap)) {
		bool previous = priv->thermal_owned;

		priv->thermal_owned = owned;
		ret = freq_qos_update_request(&priv->unmanaged_cap,
					      apple_soc_cpufreq_owner_cap(policy));
		if (ret < 0)
			priv->thermal_owned = previous;
	}

	return ret < 0 ? ret : 0;
}
EXPORT_SYMBOL_GPL(apple_soc_cpufreq_set_thermal_owner);

static int apple_soc_cpufreq_init_state(const struct apple_soc_cpufreq_info *info,
					const struct cpufreq_frequency_table *freq_table,
					void __iomem *reg_base,
					struct device *cpu_dev,
					unsigned int *cur_freq,
					unsigned int *expected_pstate)
{
	const struct cpufreq_frequency_table *pos;
	unsigned int state;
	u64 cmd;
	int ret;

	/* Registration must not silently reset an unknown inherited state. */
	ret = readq_poll_timeout_atomic(reg_base + APPLE_DVFS_CMD, cmd,
					!(cmd & APPLE_DVFS_CMD_BUSY), 2,
					apple_soc_cpufreq_timeout(info));
	if (ret) {
		dev_err(cpu_dev, "DVFS busy at init, command=%#llx\n", cmd);
		return ret;
	}
	state = FIELD_GET(APPLE_DVFS_CMD_PS1, cmd);
	pos = apple_soc_cpufreq_find_opp(info, freq_table, state);
	if (!pos) {
		dev_err(cpu_dev, "current P-state %u has no OPP\n", state);
		return -ERANGE;
	}
	*cur_freq = pos->frequency;
	*expected_pstate = state;
	return 0;
}

static int apple_soc_cpufreq_init(struct cpufreq_policy *policy)
{
	struct cpufreq_frequency_table *p;
	int ret, i;
	unsigned int transition_latency;
	void __iomem *reg_base;
	struct device *cpu_dev;
	struct apple_cpu_priv *priv;
	const struct apple_soc_cpufreq_info *info;
	struct cpufreq_frequency_table *freq_table;
	struct device_node *cluster;

	cpu_dev = get_cpu_device(policy->cpu);
	if (!cpu_dev) {
		pr_err("failed to get cpu%d device\n", policy->cpu);
		return -ENODEV;
	}

	priv = kzalloc_obj(*priv);
	if (!priv)
		return -ENOMEM;

	ret = apple_soc_cpufreq_find_cluster(policy, &reg_base, &info, &cluster);
	if (ret) {
		dev_err(cpu_dev, "%s: failed to get cluster info: %d\n", __func__, ret);
		goto out_free_priv;
	}

	/* The boot producer must retain and qualify firmware thermal control. */
	if (info->needs_firmware_thermal_control &&
	    !of_property_read_bool(cluster, "apple,firmware-managed-thermal")) {
		dev_err(cpu_dev, "firmware thermal ownership is not declared\n");
		ret = -ENODEV;
		goto out_iounmap;
	}

	ret = dev_pm_opp_of_cpumask_add_table(policy->cpus);
	if (ret < 0) {
		dev_err(cpu_dev, "%s: failed to add OPP table: %d\n", __func__, ret);
		goto out_iounmap;
	}

	ret = dev_pm_opp_get_opp_count(cpu_dev);
	if (ret <= 0) {
		dev_dbg(cpu_dev, "OPP table is not ready, deferring probe\n");
		ret = -EPROBE_DEFER;
		goto out_free_table;
	}

	ret = dev_pm_opp_init_cpufreq_table(cpu_dev, &freq_table);
	if (ret) {
		dev_err(cpu_dev, "failed to init cpufreq table: %d\n", ret);
		goto out_free_table;
	}

	/* Get OPP levels (p-state indexes) and stash them in driver_data */
	for (i = 0; freq_table[i].frequency != CPUFREQ_TABLE_END; i++) {
		unsigned long rate = freq_table[i].frequency * 1000UL + 999;
		struct dev_pm_opp *opp = dev_pm_opp_find_freq_floor(cpu_dev, &rate);

		if (IS_ERR(opp)) {
			ret = PTR_ERR(opp);
			goto out_free_cpufreq_table;
		}
		freq_table[i].driver_data = dev_pm_opp_get_level(opp);
		dev_pm_opp_put(opp);
		if (freq_table[i].driver_data < info->min_pstate ||
		    freq_table[i].driver_data > info->max_pstate) {
			dev_err(cpu_dev, "OPP level %u is not a valid P-state\n",
				freq_table[i].driver_data);
			ret = -EINVAL;
			goto out_free_cpufreq_table;
		}
	}

	if (info->verify_transition) {
		ret = apple_soc_cpufreq_init_state(info, freq_table, reg_base,
						   cpu_dev, &policy->cur,
						   &priv->expected_pstate);
		if (ret)
			goto out_free_cpufreq_table;
	}

	/* SoCs without a qualified thermal policy keep their bootstrap ceiling. */
	if (info->max_unmanaged_pstate && !info->needs_thermal_owner) {
		cpufreq_for_each_valid_entry(p, freq_table) {
			if (p->driver_data <= info->max_unmanaged_pstate)
				continue;
			dev_err(cpu_dev, "higher P-states require a qualified thermal policy\n");
			ret = -ENODEV;
			goto out_free_cpufreq_table;
		}
	}

	priv->policy = policy;
	priv->cpu_dev = cpu_dev;
	priv->reg_base = reg_base;
	priv->info = info;
	raw_spin_lock_init(&priv->lock);
	hrtimer_setup(&priv->verify_timer, apple_soc_cpufreq_verify, CLOCK_MONOTONIC,
		      HRTIMER_MODE_REL_HARD);
	priv->pending_pstate = -1;
	priv->cap_pstate = info->max_pstate;
	priv->waited = true;
	policy->driver_data = priv;
	policy->freq_table = freq_table;
	priv->unique_pstates = apple_soc_cpufreq_pstates_unique(freq_table);

	if (info->needs_thermal_owner) {
		mutex_lock(&apple_soc_thermal_owner_lock);
		ret = freq_qos_add_request(&policy->constraints, &priv->unmanaged_cap,
					   FREQ_QOS_MAX,
					   apple_soc_cpufreq_owner_cap(policy));
		mutex_unlock(&apple_soc_thermal_owner_lock);
		if (ret < 0)
			goto out_clear_policy;
	}

	ret = apple_fast_die_init(policy, cluster);
	if (ret) {
		dev_err(cpu_dev, "failed to set up the fast die-temperature limit: %d\n", ret);
		goto out_clear_policy;
	}
	of_node_put(cluster);

	transition_latency = dev_pm_opp_get_max_transition_latency(cpu_dev);
	if (!transition_latency) {
		/* Conservative transaction bound, not a measured transition time. */
		transition_latency = apple_soc_cpufreq_timeout(info) * NSEC_PER_USEC;
		if (info->verify_transition)
			transition_latency *= 2;
	}

	policy->cpuinfo.transition_latency = transition_latency;
	/* Measured OPP latency if there is one, see "Lazy verification". */
	priv->transition_ns = dev_pm_opp_get_max_transition_latency(cpu_dev) ?:
		div_u64((u64)apple_soc_cpufreq_timeout(info) * NSEC_PER_USEC,
			APPLE_DVFS_TRANSITION_DIV);
	priv->retry_ns = APPLE_DVFS_RETRY_NS;
	policy->dvfs_possible_from_any_cpu = true;
	/* Verified transitions are checked lazily on the fast-switch path. */
	policy->fast_switch_possible = true;
	policy->suspend_freq = freq_table[0].frequency;

	/*
	 * Idle parking needs command-state readback and lazy verification,
	 * see "Idle parking".
	 */
	if (info->verify_transition && !apple_soc_cpufreq_park_setup(priv))
		apple_soc_cpufreq_park_publish(priv);

	return 0;

out_clear_policy:
	if (freq_qos_request_active(&priv->unmanaged_cap))
		freq_qos_remove_request(&priv->unmanaged_cap);
	policy->driver_data = NULL;
	policy->freq_table = NULL;
out_free_cpufreq_table:
	dev_pm_opp_free_cpufreq_table(cpu_dev, &freq_table);
out_free_table:
	dev_pm_opp_of_cpumask_remove_table(policy->cpus);
out_iounmap:
	iounmap(reg_base);
	of_node_put(cluster);
out_free_priv:
	kfree(priv);
	return ret;
}

static void apple_soc_cpufreq_exit(struct cpufreq_policy *policy)
{
	struct apple_cpu_priv *priv = policy->driver_data;

	/*
	 * The governor has stopped and the policy goes away: stop the verify
	 * timer, report a failure it had yet to report, drop a pending request.
	 */
	apple_soc_cpufreq_drain(priv);
	if (priv->park_next)
		apple_soc_cpufreq_park_withdraw(priv);
	/* Drain firmware-limit updates before releasing the OPP tables. */
	apple_fast_die_exit(priv);

	if (freq_qos_request_active(&priv->unmanaged_cap))
		freq_qos_remove_request(&priv->unmanaged_cap);
	/* Full teardown may leave a referenced policy in a thermal consumer. */
	mutex_lock(&apple_soc_thermal_owner_lock);
	policy->driver_data = NULL;
	mutex_unlock(&apple_soc_thermal_owner_lock);
	dev_pm_opp_free_cpufreq_table(priv->cpu_dev, &policy->freq_table);
	/*
	 * The core clears the last CPU from policy->cpus before calling
	 * ->exit(), so remove the tables of every CPU the policy covered.
	 */
	dev_pm_opp_of_cpumask_remove_table(policy->related_cpus);
	iounmap(priv->reg_base);
	kfree(priv);
}

/*
 * T8132 thermal consumers own QoS requests and a cooling device for the whole
 * policy lifetime. Last-CPU offline must therefore retain the frequency table,
 * MMIO and thermal ownership until the policy itself is removed. Other SoCs
 * retain their existing init/exit lifecycle, including fast-die timer teardown.
 */
static int apple_soc_cpufreq_online(struct cpufreq_policy *policy)
{
	return 0;
}

static int apple_soc_cpufreq_offline(struct cpufreq_policy *policy)
{
	return 0;
}

static struct cpufreq_driver apple_soc_cpufreq_driver = {
	.name		= "apple-cpufreq",
	.flags		= CPUFREQ_HAVE_GOVERNOR_PER_POLICY |
			  CPUFREQ_NEED_INITIAL_FREQ_CHECK |
			  CPUFREQ_IS_COOLING_DEV |
			  CPUFREQ_NEED_UPDATE_LIMITS |
			  CPUFREQ_DRIVER_UPDATES_CUR,
	.verify		= apple_soc_cpufreq_verify_policy,
	.get		= apple_soc_cpufreq_get_rate,
	.init		= apple_soc_cpufreq_init,
	.exit		= apple_soc_cpufreq_exit,
	.target_index	= apple_soc_cpufreq_set_target,
	.fast_switch	= apple_soc_cpufreq_fast_switch,
	.register_em	= cpufreq_register_em_with_opp,
	.set_boost	= cpufreq_boost_set_sw,
	.suspend	= apple_soc_cpufreq_suspend,
	.resume		= apple_soc_cpufreq_resume,
};

static int __init apple_soc_cpufreq_module_init(void)
{
	struct device_node *np;
	int ret;

	if (!of_machine_is_compatible("apple,arm-platform"))
		return -ENODEV;

	/*
	 * Boost only means something with turbo-mode OPPs. Without any, no
	 * policy supports it, and turning it on through the global "boost"
	 * file fails with -EINVAL; power-profiles-daemon then cannot set its
	 * profile. With turbo OPPs, enable boost by default so schedutil can
	 * request them without userspace intervention.
	 */
	np = of_find_node_with_property(NULL, "turbo-mode");
	if (np) {
		of_node_put(np);
		apple_soc_cpufreq_driver.boost_enabled = true;
	} else {
		apple_soc_cpufreq_driver.set_boost = NULL;
	}

	if (of_machine_is_compatible("apple,t8132")) {
		apple_soc_cpufreq_driver.online = apple_soc_cpufreq_online;
		apple_soc_cpufreq_driver.offline = apple_soc_cpufreq_offline;
	}

	/*
	 * Only SoCs with a fast die-temperature limit need the per-CPU timers
	 * to follow CPU hotplug.  Either order against the cpufreq core's own
	 * hotplug state is fine: ->init() arms the timers of the CPUs that are
	 * online, and ->exit() stops them all.  Without the state the limit
	 * still works, sampling from the hrtimer all the time.
	 */
	np = of_find_node_with_property(NULL, "apple,fast-die-effort");
	if (np) {
		of_node_put(np);
		ret = cpuhp_setup_state_nocalls(CPUHP_AP_ONLINE_DYN,
						"cpufreq/apple-soc:online",
						apple_fast_die_cpu_online,
						apple_fast_die_cpu_offline);
		if (ret < 0)
			pr_warn("apple-cpufreq: no CPU hotplug state (%d), fast die-temperature limit always polls\n",
				ret);
		else
			apple_fast_die_hp_state = ret;
	}

	ret = register_pm_notifier(&apple_soc_cpufreq_pm_nb);
	if (ret) {
		if (apple_fast_die_hp_state > 0)
			cpuhp_remove_state_nocalls(apple_fast_die_hp_state);
		return ret;
	}

	ret = cpufreq_register_driver(&apple_soc_cpufreq_driver);
	if (ret) {
		unregister_pm_notifier(&apple_soc_cpufreq_pm_nb);
		if (apple_fast_die_hp_state > 0)
			cpuhp_remove_state_nocalls(apple_fast_die_hp_state);
		return ret;
	}

	apple_soc_cpufreq_park_register();
	return 0;
}
module_init(apple_soc_cpufreq_module_init);

static void __exit apple_soc_cpufreq_module_exit(void)
{
	/* Before the policies go: ->exit() restores a parked cluster. */
	apple_soc_cpufreq_park_unregister();
	cpufreq_unregister_driver(&apple_soc_cpufreq_driver);
	unregister_pm_notifier(&apple_soc_cpufreq_pm_nb);
	if (apple_fast_die_hp_state > 0)
		cpuhp_remove_state_nocalls(apple_fast_die_hp_state);
}
module_exit(apple_soc_cpufreq_module_exit);

#if IS_ENABLED(CONFIG_ARM_APPLE_SOC_CPUFREQ_KUNIT_TEST)
#include "apple-soc-cpufreq-test.c"
#endif

MODULE_DEVICE_TABLE(of, apple_soc_cpufreq_of_match);
MODULE_AUTHOR("Hector Martin <marcan@marcan.st>");
MODULE_DESCRIPTION("Apple SoC CPU cluster DVFS driver");
MODULE_LICENSE("GPL");
