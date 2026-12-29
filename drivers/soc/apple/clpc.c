// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Apple SoC host performance controller (CLPC) floors
 *
 * On macOS the CLPC raises the floor of the memory controller (DCS) and the
 * SoC fabric while CPU clusters, the GPU or the ANE are busy, through its own
 * voter agent in the PMC. This driver keeps that agent's floor in step with
 * Linux demand:
 *
 *  - every sampling period, each cpufreq policy reports how busy its
 *    busiest CPU was and how fast the policy runs relative to its maximum;
 *    a busy policy requests a DCS and fabric state from a table indexed by
 *    that frequency quartile;
 *  - each rail keeps its last request for a hold time after demand stops,
 *    then drops back to 0, so idle releases the floor.
 *
 * The native mapping from CPU demand to DCS and fabric states is not known.
 * The tables below are measured policy, not a copy of macOS.
 *
 * Copyright The Asahi Linux Contributors
 */

#include <linux/atomic.h>
#include <linux/cpu.h>
#include <linux/cpuhotplug.h>
#include <linux/cpufreq.h>
#include <linux/kref.h>
#include <linux/ktime.h>
#include <linux/of_platform.h>
#include <linux/percpu.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/soc/apple/clpc.h>
#include <linux/debugfs.h>
#include <linux/io.h>
#include <linux/io-64-nonatomic-lo-hi.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/math.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/mfd/macsmc.h>
#include <linux/mfd/syscon.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/platform_profile.h>
#include <linux/regmap.h>
#include <linux/seq_file.h>
#include <linux/soc/apple/pmc.h>
#include <linux/tick.h>
#include <linux/timer.h>
#include <linux/uaccess.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>
#if IS_BUILTIN(CONFIG_KUNIT) && !defined(MODULE)
#include <kunit/static_stub.h>
#endif

#define APPLE_CLPC_MAX_CLUSTERS	8
#define APPLE_CLPC_LEVELS	4
#define APPLE_CLPC_MAX_ENERGY_REGS	32
#define APPLE_CLPC_CPG_PERF_BIT	BIT_ULL(0)

enum apple_clpc_rail {
	APPLE_CLPC_DCS,
	APPLE_CLPC_SOC,
	APPLE_CLPC_RAILS,
};

/* Sampling period */
#define APPLE_CLPC_SAMPLE_MS	4
/* Busy threshold of a CPU cluster, percent of the sampling period */
#define APPLE_CLPC_BUSY_PCT	50
/*
 * States of the per-CPU idle timers: disarmed, armed, or disarmed by the
 * timer of CPU (state - APPLE_CLPC_IDLE_WOKEN) that woke sampling.
 */
#define APPLE_CLPC_IDLE_OFF	0
#define APPLE_CLPC_IDLE_ARMED	1
#define APPLE_CLPC_IDLE_WOKEN	2
/* Time a rail keeps its last request after demand stops */
#define APPLE_CLPC_HOLD_MS	32
/*
 * Time the GPU floor stays released after the PMP last limited the DCS. Under
 * sustained heavy rendering the PMP limits the DCS again well within this, so
 * the floor stays released; light submissions that follow get the floor back
 * this long after the PMP stops limiting.
 *
 * This is hysteresis, not a wait for an event: the PMP's limit is its vote in
 * the PMC floor word, a register it rewrites with no interrupt or message to
 * the AP, and under heavy work it goes back to the top between limits. Only
 * sampling sees it, so the floor follows the vote with this hold, measured on
 * T8140 (51350a0d5022).
 */
#define APPLE_CLPC_GPU_BACKOFF_MS	100
/* Package power readings in the low-power profile: every 100 ms */
#define APPLE_CLPC_POWER_MS	100
/*
 * All-core window and sustained CPU-rail regulation parameters:
 * - 80% per-CPU busy across the 100 ms window distinguishes sustained
 *   all-core load (e.g. 7-Zip mtall ~915% CPU, ~88-96% per P-core on J604)
 *   from few-thread bursts while eliminating the ~6-9.5% 4464 MHz turbo
 *   leak seen with 20 ms sampling.
 * - 80% of online CPUs busy in a slow cluster across the 100 ms window
 *   (e.g. >= 5 of 6 E-cores on J604) gates apple,slow-cluster-busy-max-mhz
 *   so partial-E workloads (4P+2E, 3P+3E) stay uncapped.
 * - 200 ms hold (two 100 ms windows) bridges brief I/O or lock dips between
 *   all-core blocks without spiking to single-core turbo, then releases
 *   promptly for subsequent single-thread work.
 * - 92% step-up threshold provides an 8% deadband below target (comparable
 *   to the low-power profile's 90% deadband, scaled to the 13.5 W CPU-rail
 *   budget so a single ~120 MHz / ~1 W P-cluster OPP step does not oscillate).
 */
#define APPLE_CLPC_ALL_CORE_BUSY_PCT	80
#define APPLE_CLPC_SLOW_SAT_PCT		80
#define APPLE_CLPC_ALL_CORE_HOLD_MS	200
#define APPLE_CLPC_SUSTAINED_UP_PCT	92
#define APPLE_CLPC_MAX_SUSTAINED_KEYS	4
#define APPLE_CLPC_MAX_SUSTAINED_MW	(INT_MAX / 100)
/*
 * The GPU power cap of the low-power profile, in fractions of its power
 * target: each step moves the cap by 1/APPLE_CLPC_GPU_CAP_STEPS of the target,
 * and the cap never goes below 1/APPLE_CLPC_GPU_CAP_MIN_DIV of it.
 */
#define APPLE_CLPC_GPU_CAP_STEPS	8
#define APPLE_CLPC_GPU_CAP_MIN_DIV	4
#define APPLE_CLPC_GPU_CAP_MAX_LEVEL \
	(APPLE_CLPC_GPU_CAP_STEPS - APPLE_CLPC_GPU_CAP_STEPS / APPLE_CLPC_GPU_CAP_MIN_DIV)

/* Why the last vote was cast, for debugfs */
#define APPLE_CLPC_REASON_CPU		BIT(0)
#define APPLE_CLPC_REASON_HOST_GPU	BIT(1)
#define APPLE_CLPC_REASON_STREAMING_GPU	BIT(2)
#define APPLE_CLPC_REASON_DENSE_GPU	BIT(3)
#define APPLE_CLPC_REASON_HOLD		BIT(4)
#define APPLE_CLPC_REASON_ANE		BIT(5)

/* A lower GPU busy level must last this long; a higher one applies at once. */
#define APPLE_CLPC_GPU_DOWN_MS		400

/**
 * struct apple_clpc_hw - per-SoC CLPC parameters
 * @rail: PMC rail of the DCS and of the fabric
 * @sustain: consecutive busy samples before a cluster in the lower half of
 *	its range, or in the low-power profile, requests a state; 0 or 1 for
 *	the first. A cluster in the upper half asks on its first busy sample.
 * @map: state of each rail for a busy cluster below 25, 50, 75 and 100
 *	percent of its maximum frequency
 * @gpu_demand: streaming GPU work requests @gpu
 * @gpu: state of each rail for streaming GPU work
 * @gpu_max: optional per-rail ceiling for DT GPU busy-share ladders when
 *	higher than @map top and @gpu; 0 uses @map/@gpu. Its fabric state is
 *	also the fabric floor while reported GPU work and ANE work are both in
 *	flight
 * @gpu_sustain_ms: time graphics stays powered without a break before it
 *	counts as streaming, see apple_clpc_gpu_streaming(); 0 counts it at once
 * @pmp_backoff: release that GPU floor while the PMP, voter agent
 *	@pmp_agent, limits the DCS, see apple_clpc_gpu_limited()
 * @pmp_agent: PMC floor voter agent of the PMP, read for @pmp_backoff
 * @gpu_dense: submissions per sampling period that make light GPU work
 *	dense, see apple_clpc_gpu_dense(); 0 for none
 * @ane: state of each rail while ANE work is in flight; all zero disables input
 * @ane_cluster: the /cpus/cpu-map cluster whose CPUs' frequency the ANE
 *	engine speed follows, used only without the node's apple,ane-cpu-opp
 * @ane_cluster_khz: minimum frequency of that cluster while ANE work is in
 *	flight; 0 for none
 * @ane_cluster_machine: the machine compatible the cluster floor was
 *	measured on; SoCs sharing this CLPC without it get no cluster floor
 * @gpu_input: the GPU driver reports its work in flight through
 *	apple_clpc_gpu_get(); while there is some, both rails go to the top
 *	of @map (or @gpu where higher), or to @gpu_busy if enabled from the DT
 * @gpu_busy: state of each rail for reported GPU work below @gpu_busy_mid,
 *	@gpu_busy_high and @gpu_busy_top and at or above it, from the node's
 *	apple,gpu-busy-memory-states and apple,gpu-busy-permille properties;
 *	a non-zero top DCS state enables the busy-share ladder, otherwise
 *	reported GPU work falls back to the top of @map (or @gpu where higher)
 * @gpu_busy_mid: GPU busy share in permille (apple_clpc_gpu_set_busy())
 *	from which reported GPU work gets the second column of @gpu_busy
 * @gpu_busy_high: busy share from which it gets the third column
 * @gpu_busy_top: busy share from which it gets the top column, as does a
 *	GPU that reports no share. The share is the busiest engine's time spent
 *	executing at whatever clock the GPU runs, not bandwidth: a scrolling
 *	browser reads a few percent, CS2 at 120 fps ~480-620 permille.
 * @idle_on_time: sample every period even with no vote held, instead of
 *	from a deferrable timer
 * @low_power_khz: CPU frequency ceiling of the low-power platform profile,
 *	taken up to the next table frequency, for a node without
 *	apple,low-power-frequency-max-mhz; 0 for none
 * @low_power_mw: power (the SMC reading of apple,power-key-id, PHPC by
 *	default) the low-power profile holds the CPU clusters (and, with
 *	apple,low-power-gpu-cap, the GPU) to; 0 for none
 * @high_power_machine: the machine compatible that had High Power mode from
 *	this table before the board DT carried "apple,high-power-mode"; kept so
 *	that a DTB without the property keeps High Power mode. NULL for none
 */
struct apple_clpc_hw {
	unsigned int rail[APPLE_CLPC_RAILS];
	unsigned int sustain;
	u8 map[APPLE_CLPC_RAILS][APPLE_CLPC_LEVELS];
	bool gpu_demand;
	u8 gpu[APPLE_CLPC_RAILS];
	u8 gpu_max[APPLE_CLPC_RAILS];
	unsigned int gpu_sustain_ms;
	bool pmp_backoff;
	unsigned int pmp_agent;
	unsigned int gpu_dense;
	bool gpu_input;
	u8 gpu_busy[APPLE_CLPC_RAILS][APPLE_CLPC_LEVELS];
	unsigned int gpu_busy_mid;
	unsigned int gpu_busy_high;
	unsigned int gpu_busy_top;
	u8 ane[APPLE_CLPC_RAILS];
	unsigned int ane_cluster;
	unsigned int ane_cluster_khz;
	const char *ane_cluster_machine;
	bool idle_on_time;
	unsigned int low_power_khz;
	unsigned int low_power_mw;
	const char *high_power_machine;
};

struct apple_clpc_cluster {
	unsigned int policy_cpu;
	cpumask_var_t cpus;
	/* DT capacity-dmips-mhz of this cluster's CPUs (0 when absent) */
	u32 capacity_dmips;
	unsigned int busy;
	/* Busy share since the last package power reading the profile acted on */
	unsigned int power_busy;
	/* Integrated 100 ms window all-core count, release hold and sustained cap */
	unsigned int win_online, win_nbusy;
	unsigned long all_core_until;
	bool all_core_held;
	unsigned int power_khz;
	/* Optional per-cluster DT ceilings/floor (kHz, 0 = unset), OPP-validated */
	unsigned int all_core_khz;
	unsigned int slow_busy_khz;
	unsigned int sustained_min_khz;
	unsigned int streak;
	unsigned int level;
	unsigned int request[APPLE_CLPC_RAILS];
	/* The platform profile's frequency ceiling (0 for none) and its top */
	struct freq_qos_request max_qos;
	bool max_qos_reset;
	unsigned int max_khz, top_khz;
};

struct apple_clpc_vote {
	unsigned int state;
	unsigned long last_demand;
};

/* Independent lifetime: a late consumer put never dereferences a removed provider. */
struct apple_clpc_gpu {
	struct kref ref;
	spinlock_t lock;
	bool active;
	u64 updated_ns;
	u64 sequence;
	/* Busy share of the last window in permille, if the GPU reports one */
	unsigned int busy;
	bool busy_valid;
	unsigned int level;
	unsigned long level_since;
	struct delayed_work *wake;
	unsigned long wake_delay;
	/* Power cap in mW for the GPU's own budget, 0 for none (READ_ONCE) */
	unsigned int cap_mw;
	/* Live GPU power draw in mW reported by the GPU driver (READ_ONCE) */
	unsigned int power_mw;
	/*
	 * Reduction steps taken below the target (0 when uncapped or at the
	 * target, up to APPLE_CLPC_GPU_CAP_MAX_LEVEL at the minimum cap), for
	 * GPU drivers that cap by discrete P-state ceiling (READ_ONCE).
	 */
	unsigned int cap_level;
};

/* One ANE publisher, with storage surviving provider removal. */
struct apple_clpc_ane {
	struct kref ref;
	/* Protects activity, event metadata and wake across provider removal. */
	spinlock_t lock;
	bool active;
	bool pending;
	u64 updated_ns;
	u64 sequence;
	struct delayed_work *wake;
};

struct apple_clpc;

struct apple_clpc_idle_timer {
	struct timer_list timer;
	struct apple_clpc *clpc;
	u64 last_idle;
	u64 last_wall;
	/* Start of the busy window with which this timer woke sampling */
	u64 wake_idle;
	u64 wake_wall;
};

struct apple_clpc {
	struct list_head list;
	struct device *dev;
	struct device *pmc;
	const struct apple_clpc_hw *hw;
	/*
	 * The board's states for a CPU cluster busy in the top quarter of its
	 * range (apple,cpu-busy-floor) outside the low-power profile, in place
	 * of the top of @hw->map; GPU and ANE demand still use @hw. Unset:
	 * @hw->map applies.
	 */
	u8 cpu_top[APPLE_CLPC_RAILS];
	bool cpu_top_set;
	unsigned int agent;
	/* Samples while a vote is held; idle_work or per-CPU idle_timers defer to busy CPUs. */
	struct delayed_work work;
	struct delayed_work idle_work;
	struct apple_clpc_idle_timer __percpu *idle_timers;
	struct mutex idle_lock;
	cpumask_t idle_online_cpus;
	struct hlist_node cpuhp_node;
	bool cpuhp_added;
	/* APPLE_CLPC_IDLE_* */
	atomic_t idle_armed;
	/*
	 * Lock order: sample_lock -> policy->rwsem -> cpufreq_policy_notifier
	 * -> qos_lock.
	 */
	struct mutex sample_lock;
	/* Leaf lock for QoS requests, ane_qos_khz, max_qos_reset, and notifier cluster lookup. */
	struct mutex qos_lock;
	bool stopped;
	struct apple_clpc_cluster clusters[APPLE_CLPC_MAX_CLUSTERS];
	unsigned int nr_clusters;
	cpumask_var_t covered;
	unsigned long next_scan;
	u64 *idle;
	u64 *wall;
	struct apple_clpc_vote vote[APPLE_CLPC_RAILS];
	u32 mask;
	u32 saved_floor;
	unsigned long samples;
	unsigned long update_errors;
	unsigned long gpu_read_errors;
	struct dentry *debugfs;
	struct regmap *gpu_pmgr;
	struct apple_clpc_gpu *gpu;
	struct apple_clpc_ane *ane;
	unsigned int ane_states[APPLE_CLPC_RAILS];
	/* Minimum frequency of hw->ane_cluster while ANE work is in flight. */
	u32 ane_cluster_khz;
	int ane_cpu;
	struct freq_qos_request ane_qos;
	unsigned int ane_qos_khz;
	unsigned long ane_until;
	struct notifier_block policy_nb;
	bool policy_nb_added;
	atomic_t policy_recreated;
	u32 last_floor;
	u32 last_reason;
	u64 last_vote_ns;
	u32 gpu_offset;
	/* Graphics powered at the last sample, since when, and that sample's time */
	bool gpu_on;
	unsigned long gpu_on_since;
	unsigned long gpu_sampled;
	/* Submissions seen at the last sample, and dense samples in a row */
	u64 gpu_sequence;
	unsigned int gpu_dense_streak;
	/* Whether, and when, the PMP last limited the DCS while GPU work streamed */
	bool gpu_limited;
	unsigned long gpu_limited_at;
	/*
	 * Whether the GPU floor was released at the last sample that saw GPU work
	 * stream, and how often it was released and came back, for debugfs.
	 */
	bool gpu_floor_released;
	unsigned long gpu_floor_releases;
	unsigned long gpu_floor_returns;
	/* Samples that applied the GPU floor for streaming or dense work. */
	unsigned long gpu_streaming_samples;
	unsigned long gpu_dense_samples;
	/* The platform profile and, for its power target, the SMC */
	bool has_pmc;
	enum platform_profile_option profile;
	bool low_power;
	/* the DT ceiling, else hw->low_power_khz, else 0 */
	unsigned int low_power_khz;
	unsigned int low_power_mw;
	struct device_node *smc_np;
	bool profile_registered;
	struct apple_smc *smc;
	/* The SMC key of the power reading the low-power profile holds */
	smc_key power_key;
	/* apple,low-power-gpu-cap: the limit caps the GPU's power budget first */
	bool gpu_power_cap;
	/* apple,low-power-capacity-ceiling: scale ceiling by capacity-dmips-mhz */
	bool low_power_capacity_ceiling;
	u32 max_capacity_dmips;
	/* The performance profile is sent to the SMC as High Power mode */
	bool high_power;
	/* apple,low-power-smc-notice: the low-power profile is sent to the SMC too */
	bool low_power_notice;
	/* zETM records written, and what the last one that the SMC took said */
	u8 zetm_seq;
	bool high_power_sent;
	bool low_power_sent;
	unsigned long power_next;
	unsigned long power_reads, power_updates;
	int power_mw;
	int smc_power_mw;
	/* Optional hardware CPU/cluster energy accumulators (apple,energy-monitor) */
	void __iomem *energy_regs[APPLE_CLPC_MAX_ENERGY_REGS];
	unsigned int nr_energy_regs;
	u32 energy_pj_per_tick;
	bool energy_valid;
	bool energy_in_limit;
	u64 energy_ticks;
	u64 energy_ns;
	int energy_mw;
	/* Per-CPU baselines for power_busy, taken at each package power reading */
	u64 *power_idle;
	u64 *power_wall;
	/* Optional board DT sustained CPU-rail power limits (0 = off) */
	smc_key sustained_keys[APPLE_CLPC_MAX_SUSTAINED_KEYS];
	unsigned int nr_sustained_keys;
	bool sustained_keys_validated;
	unsigned int sustained_mw;
	int sustained_power_mw;
	bool has_all_core;
	u64 *win_idle;
	u64 *win_wall;
	void __iomem *cpg_regs[APPLE_CLPC_MAX_CLUSTERS];
	unsigned int nr_cpg_regs;
	bool cpg_keepalive_active;
	bool cpg_keepalive_synced;
	u64 cpg_keepalive_transitions;
};

/* Protect publication/removal of CLPC providers, never a submission path. */
static DEFINE_MUTEX(apple_clpc_clients_lock);
static LIST_HEAD(apple_clpc_providers);
static bool apple_clpc_driver_probed;

static void apple_clpc_gpu_free(struct kref *ref)
{
	kfree(container_of(ref, struct apple_clpc_gpu, ref));
}

void apple_clpc_gpu_set_active(struct apple_clpc_gpu *gpu, bool active)
{
	unsigned long flags;

	if (!gpu)
		return;
	spin_lock_irqsave(&gpu->lock, flags);
	/* A cold GPU publisher must not wait for a deferrable CPU-idle timer.
	 * Removal clears wake under this same lock before draining work.
	 * When wake_delay is non-zero (gpu_demand with per-CPU idle_on_time
	 * timers), queue a delayed wake instead of firing at delay 0 on the
	 * submit edge: queue_delayed_work() is a no-op if sampling is already
	 * queued, avoids catching a frame-paced client's submit burst as busy
	 * CPU work, and still wakes sampling for low-CPU GPU streams or dense
	 * submissions.
	 */
	if (active && gpu->wake) {
		if (!gpu->wake_delay) {
			if (!gpu->active)
				mod_delayed_work(system_freezable_power_efficient_wq,
						 gpu->wake, 0);
		} else {
			queue_delayed_work(system_freezable_power_efficient_wq,
					   gpu->wake, gpu->wake_delay);
		}
	}
	gpu->active = active;
	gpu->updated_ns = ktime_get_mono_fast_ns();
	gpu->sequence++;
	spin_unlock_irqrestore(&gpu->lock, flags);
}
EXPORT_SYMBOL_GPL(apple_clpc_gpu_set_active);

/**
 * apple_clpc_gpu_set_busy() - Report the GPU busy share of the last window
 * @gpu: the GPU input, from apple_clpc_gpu_get()
 * @permille: share of the window the GPU spent executing work, 0..1000
 *
 * Scales the floor that reported GPU work gets, see &struct apple_clpc_hw.gpu_busy.
 */
void apple_clpc_gpu_set_busy(struct apple_clpc_gpu *gpu, unsigned int permille)
{
	unsigned long flags;

	if (!gpu)
		return;
	spin_lock_irqsave(&gpu->lock, flags);
	gpu->busy = min(permille, 1000U);
	gpu->busy_valid = true;
	spin_unlock_irqrestore(&gpu->lock, flags);
}
EXPORT_SYMBOL_GPL(apple_clpc_gpu_set_busy);

/**
 * apple_clpc_gpu_clear_busy() - Forget the GPU busy share after genuine idle
 * @gpu: the GPU input, from apple_clpc_gpu_get()
 *
 * Returns reported GPU work to the top column of &struct apple_clpc_hw.gpu_busy
 * until the driver reports a fresh window via apple_clpc_gpu_set_busy().
 */
void apple_clpc_gpu_clear_busy(struct apple_clpc_gpu *gpu)
{
	unsigned long flags;

	if (!gpu)
		return;
	spin_lock_irqsave(&gpu->lock, flags);
	gpu->busy_valid = false;
	spin_unlock_irqrestore(&gpu->lock, flags);
}
EXPORT_SYMBOL_GPL(apple_clpc_gpu_clear_busy);

/**
 * apple_clpc_gpu_set_power_mw() - Report live GPU power draw in milliwatts
 * @gpu: the GPU input, from apple_clpc_gpu_get()
 * @power_mw: GPU power draw in mW as reported by the GPU firmware, 0 when idle
 *
 * Added to hardware CPU energy measurements in the 100 ms low-power loop when
 * apple,energy-monitor is configured.
 */
void apple_clpc_gpu_set_power_mw(struct apple_clpc_gpu *gpu, unsigned int power_mw)
{
	if (!gpu)
		return;
	WRITE_ONCE(gpu->power_mw, power_mw);
}
EXPORT_SYMBOL_GPL(apple_clpc_gpu_set_power_mw);

/**
 * apple_clpc_gpu_power_cap() - The GPU power the low-power profile allows
 * @gpu: the GPU input, from apple_clpc_gpu_get()
 *
 * The low-power profile holds a power reading at a target (apple,low-power-mw)
 * with the CPU clusters' ceilings and with this cap, which the GPU driver
 * applies to the GPU's own power budget. The cap starts at the target, goes
 * down first while the GPU is active and the reading is above the target, and
 * goes back up last, after the CPU ceilings, once the reading is low again.
 *
 * Return: the cap in mW, or 0 when the GPU is not limited.
 */
unsigned int apple_clpc_gpu_power_cap(struct apple_clpc_gpu *gpu)
{
	return gpu ? READ_ONCE(gpu->cap_mw) : 0;
}
EXPORT_SYMBOL_GPL(apple_clpc_gpu_power_cap);

/**
 * apple_clpc_gpu_power_cap_level() - Low-power GPU cap reduction level
 * @gpu: the GPU input, from apple_clpc_gpu_get()
 * @max_level: receives the maximum reduction level when non-NULL
 *
 * For GPU drivers that regulate performance by discrete state ceilings rather
 * than a firmware milliwatt budget: returns 0 when the GPU is not reduced
 * (outside the low-power profile or at the initial target), rising up to
 * *@max_level as the low-power loop steps the GPU cap down to its minimum.
 *
 * Return: the current reduction level (0..*@max_level).
 */
unsigned int apple_clpc_gpu_power_cap_level(struct apple_clpc_gpu *gpu,
					    unsigned int *max_level)
{
	if (max_level)
		*max_level = APPLE_CLPC_GPU_CAP_MAX_LEVEL;
	return gpu ? READ_ONCE(gpu->cap_level) : 0;
}
EXPORT_SYMBOL_GPL(apple_clpc_gpu_power_cap_level);

void apple_clpc_gpu_put(struct apple_clpc_gpu *gpu)
{
	if (gpu) {
		apple_clpc_gpu_set_active(gpu, false);
		apple_clpc_gpu_clear_busy(gpu);
		apple_clpc_gpu_set_power_mw(gpu, 0);
		kref_put(&gpu->ref, apple_clpc_gpu_free);
	}
}
EXPORT_SYMBOL_GPL(apple_clpc_gpu_put);

/* PMC voters that accept GPU and ANE demand. Standalone profiles only cap the GPU. */
static const struct of_device_id apple_clpc_pmc_providers[] = {
	{ .compatible = "apple,t6050-clpc" },
	{ .compatible = "apple,t6041-max-clpc" },
	{ .compatible = "apple,t6041-clpc" },
	{ .compatible = "apple,t8132-clpc" },
	{ .compatible = "apple,t8140-clpc" },
	{ .compatible = "apple,t8142-clpc" },
	{ .compatible = "apple,t8152-clpc" },
	{}
};

/**
 * apple_clpc_smc_profile() - Sample the platform profile for an SMC
 * @smc: SMC node referenced by the provider
 * @high_power: On success, whether the provider offers performance mode
 *
 * Return: The active platform profile, or -ENODEV without a registered
 * profile. The caller may sleep. No provider reference survives the lookup.
 */
int apple_clpc_smc_profile(const struct device_node *smc, bool *high_power)
{
	struct apple_clpc *clpc;

	if (!smc)
		return -ENODEV;

	guard(mutex)(&apple_clpc_clients_lock);
	list_for_each_entry(clpc, &apple_clpc_providers, list)
		if (clpc->smc_np == smc && clpc->profile_registered) {
			*high_power = clpc->high_power;
			return READ_ONCE(clpc->profile);
		}

	return -ENODEV;
}
EXPORT_SYMBOL_GPL(apple_clpc_smc_profile);

static struct apple_clpc *apple_clpc_find_locked(const struct device_node *np)
{
	struct apple_clpc *clpc;

	lockdep_assert_held(&apple_clpc_clients_lock);
	list_for_each_entry(clpc, &apple_clpc_providers, list)
		if (clpc->dev->of_node == np)
			return clpc;

	return NULL;
}

/* The provider owns one reference. Only one GPU may publish demand. */
static bool apple_clpc_gpu_available(struct apple_clpc *clpc)
{
	lockdep_assert_held(&apple_clpc_clients_lock);
	return clpc && clpc->gpu && refcount_read(&clpc->gpu->ref.refcount) == 1;
}

int apple_clpc_gpu_get(struct device *dev, struct apple_clpc_gpu **out)
{
	struct platform_device *provider __free(platform_device_put) = NULL;
	struct device_node *np __free(device_node) = NULL;
	struct apple_clpc *clpc;
	bool fallback = false;
	bool standalone;
	int ret = -EPROBE_DEFER;

	*out = NULL;
	np = of_parse_phandle(dev->of_node, "apple,clpc", 0);
	/*
	 * Device trees that predate the link on the T8140 GPU still have
	 * exactly one T8140 CLPC: take that one, as a hint the GPU can do
	 * without, so that it never waits for a CLPC that does not probe.
	 */
	if (!np && !of_find_property(dev->of_node, "apple,clpc", NULL) &&
	    of_device_is_compatible(dev->of_node, "apple,agx-t8140")) {
		np = of_find_compatible_node(NULL, NULL, "apple,t8140-clpc");
		fallback = true;
		ret = 0;
	}
	if (!np)
		return of_find_property(dev->of_node, "apple,clpc", NULL) ? -EINVAL : 0;
	standalone = of_device_is_compatible(np, "apple,clpc");
	if (!standalone && !of_match_node(apple_clpc_pmc_providers, np))
		return -EINVAL;
	/* A disabled provider never probes: run without its input, do not defer. */
	if (!of_device_is_available(np))
		return 0;
	/*
	 * A standalone CLPC node ("apple,clpc") only provides an optional
	 * low-power GPU cap when apple,low-power-gpu-cap and a low-power
	 * platform profile (populated via apple,low-power-frequency-max-mhz)
	 * are available and the provider binds. Never turn an unavailable
	 * standalone profile into a GPU probe dependency.
	 */
	if (standalone) {
		u32 mhz = 0;

		if (!IS_REACHABLE(CONFIG_ACPI_PLATFORM_PROFILE) ||
		    !of_property_read_bool(np, "apple,low-power-gpu-cap") ||
		    of_property_read_u32(np, "apple,low-power-frequency-max-mhz", &mhz) ||
		    !mhz)
			return 0;
	}

	provider = of_find_device_by_node(np);
	if (!provider)
		return standalone ? 0 : ret;
	if (!device_trylock(&provider->dev)) {
		if (fallback)
			return 0;
		if (standalone)
			return READ_ONCE(apple_clpc_driver_probed) ? 0 : -EPROBE_DEFER;
		return -EPROBE_DEFER;
	}
	/*
	 * Hold the supplier device lock across state validation, managed-link
	 * creation and handle acquisition so supplier removal cannot interleave
	 * or leave behind a DL_STATE_SUPPLIER_UNBIND link.
	 */
	if (fallback || standalone) {
		bool available;

		if (!device_is_bound(&provider->dev) ||
		    READ_ONCE(provider->dev.links.status) != DL_DEV_DRIVER_BOUND) {
			ret = standalone && !READ_ONCE(apple_clpc_driver_probed) ?
			      -EPROBE_DEFER : 0;
			goto out_unlock;
		}
		/* Avoid creating a managed link for an absent or unusable optional cap. */
		scoped_guard(mutex, &apple_clpc_clients_lock) {
			clpc = apple_clpc_find_locked(np);
			available = clpc && apple_clpc_gpu_available(clpc);
		}
		if (!available) {
			ret = 0;
			goto out_unlock;
		}
		ret = 0;
	} else if (READ_ONCE(provider->dev.links.status) == DL_DEV_UNBINDING) {
		goto out_unlock;
	}

	if (!device_link_add(dev, &provider->dev, DL_FLAG_AUTOREMOVE_CONSUMER)) {
		/* A child can be visible on the bus before device_pm_add(). */
		ret = device_is_bound(&provider->dev) ? -ENOMEM : -EPROBE_DEFER;
		goto out_unlock;
	}

	scoped_guard(mutex, &apple_clpc_clients_lock) {
		clpc = apple_clpc_find_locked(np);
		if (clpc) {
			if (!clpc->gpu) {
				ret = 0;
			} else if (apple_clpc_gpu_available(clpc)) {
				kref_get(&clpc->gpu->ref);
				*out = clpc->gpu;
				ret = 0;
			}
		}
	}
out_unlock:
	device_unlock(&provider->dev);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_clpc_gpu_get);

/*
 * The column of @hw->gpu_busy for reported GPU work, from its busy share.
 * Called once per CLPC sample: a higher column applies at once, a lower one
 * at the first sample at least APPLE_CLPC_GPU_DOWN_MS after the last one
 * that asked for the current column or a higher one.
 */
static unsigned int apple_clpc_gpu_level(const struct apple_clpc_hw *hw,
					 struct apple_clpc_gpu *gpu)
{
	unsigned long flags;
	unsigned int level;

	spin_lock_irqsave(&gpu->lock, flags);
	if (!gpu->busy_valid || gpu->busy >= hw->gpu_busy_top)
		level = APPLE_CLPC_LEVELS - 1;
	else if (gpu->busy >= hw->gpu_busy_high)
		level = 2;
	else
		level = gpu->busy >= hw->gpu_busy_mid ? 1 : 0;
	if (level >= gpu->level ||
	    time_after_eq(jiffies, gpu->level_since +
			  msecs_to_jiffies(APPLE_CLPC_GPU_DOWN_MS))) {
		gpu->level = level;
		gpu->level_since = jiffies;
	}
	level = gpu->level;
	spin_unlock_irqrestore(&gpu->lock, flags);
	return level;
}

static bool apple_clpc_gpu_active(struct apple_clpc_gpu *gpu, u64 *updated, u64 *sequence)
{
	unsigned long flags;
	bool active;

	spin_lock_irqsave(&gpu->lock, flags);
	active = gpu->active;
	*updated = gpu->updated_ns;
	*sequence = gpu->sequence;
	spin_unlock_irqrestore(&gpu->lock, flags);
	return active;
}

static void apple_clpc_gpu_owner_put(void *data)
{
	struct apple_clpc_gpu *gpu = data;

	kref_put(&gpu->ref, apple_clpc_gpu_free);
}

static void apple_clpc_ane_free(struct kref *ref)
{
	kfree(container_of(ref, struct apple_clpc_ane, ref));
}

void apple_clpc_ane_set_active(struct apple_clpc_ane *ane, bool active)
{
	unsigned long flags;

	if (!ane)
		return;
	spin_lock_irqsave(&ane->lock, flags);
	if (active && !ane->active) {
		/* Preserve even an EXECUTE shorter than the first queued sample. */
		ane->pending = true;
		if (ane->wake)
			mod_delayed_work(system_freezable_power_efficient_wq, ane->wake, 0);
	}
	ane->active = active;
	ane->updated_ns = ktime_get_mono_fast_ns();
	ane->sequence++;
	spin_unlock_irqrestore(&ane->lock, flags);
}
EXPORT_SYMBOL_GPL(apple_clpc_ane_set_active);

void apple_clpc_ane_put(struct apple_clpc_ane *ane)
{
	if (ane) {
		apple_clpc_ane_set_active(ane, false);
		kref_put(&ane->ref, apple_clpc_ane_free);
	}
}
EXPORT_SYMBOL_GPL(apple_clpc_ane_put);

int apple_clpc_ane_get(struct device *dev, struct apple_clpc_ane **out)
{
	struct device_node *np __free(device_node) = NULL;
	struct apple_clpc *clpc;

	*out = NULL;
	if (!dev->of_node)
		return 0;
	np = of_parse_phandle(dev->of_node, "apple,clpc", 0);
	if (!np && !of_find_property(dev->of_node, "apple,clpc", NULL))
		np = of_find_matching_node(NULL, apple_clpc_pmc_providers);
	if (!np || !of_match_node(apple_clpc_pmc_providers, np))
		return 0;

	/*
	 * Optional input: never defer ANE startup for an absent CLPC driver.
	 * No device link is needed: the independent reference protects late
	 * publications and puts after the provider has withdrawn its work.
	 */
	guard(mutex)(&apple_clpc_clients_lock);
	clpc = apple_clpc_find_locked(np);
	if (clpc && clpc->ane && refcount_read(&clpc->ane->ref.refcount) == 1) {
		kref_get(&clpc->ane->ref);
		*out = clpc->ane;
	}
	return 0;
}
EXPORT_SYMBOL_GPL(apple_clpc_ane_get);

static void apple_clpc_ane_owner_put(void *data)
{
	struct apple_clpc_ane *ane = data;

	kref_put(&ane->ref, apple_clpc_ane_free);
}

static void apple_clpc_ane_detach(struct apple_clpc_ane *ane)
{
	unsigned long flags;

	if (!ane)
		return;
	spin_lock_irqsave(&ane->lock, flags);
	ane->wake = NULL;
	spin_unlock_irqrestore(&ane->lock, flags);
}

/*
 * Called under sample_lock, like the CPU and GPU demand inputs. Returns
 * whether ANE work ran since the last sample; *@running says whether a
 * request is still in flight now.
 */
static bool apple_clpc_ane_input_demand(struct apple_clpc *clpc, unsigned int *demand,
					bool *running)
{
	struct apple_clpc_ane *ane = clpc->ane;
	unsigned long flags;
	unsigned int rail;
	bool active;

	*running = false;
	if (!ane)
		return false;
	spin_lock_irqsave(&ane->lock, flags);
	*running = ane->active;
	active = ane->active || ane->pending;
	ane->pending = false;
	spin_unlock_irqrestore(&ane->lock, flags);
	if (active)
		for (rail = 0; rail < APPLE_CLPC_RAILS; rail++)
			demand[rail] = max(demand[rail], clpc->ane_states[rail]);
	return active;
}

static bool apple_clpc_has_khz(struct cpufreq_policy *policy, unsigned int khz)
{
	struct cpufreq_frequency_table *pos;

	if (!policy->freq_table)
		return false;
	cpufreq_for_each_valid_entry(pos, policy->freq_table)
		if (pos->frequency == khz)
			return true;
	return false;
}

static unsigned int apple_clpc_validate_opp_khz(struct device *dev,
						const struct device_node *np,
						const char *prop,
						struct cpufreq_policy *policy,
						unsigned int khz)
{
	if (!khz)
		return 0;
	if (!apple_clpc_has_khz(policy, khz)) {
		if (dev)
			dev_warn(dev, "%pOFn: %s (%u MHz) is not an OPP\n",
				 np, prop, khz / 1000);
		return 0;
	}
	return khz;
}

static unsigned int apple_clpc_read_domain_mhz(struct device *dev,
					       const struct device_node *dom,
					       const char *prop,
					       struct cpufreq_policy *policy)
{
	u32 mhz;

	if (of_property_read_u32(dom, prop, &mhz))
		return 0;
	if (!mhz || mhz > UINT_MAX / 1000) {
		dev_warn(dev, "%pOFn: ignoring out-of-range %s (%u MHz)\n",
			 dom, prop, mhz);
		return 0;
	}
	return apple_clpc_validate_opp_khz(dev, dom, prop, policy, mhz * 1000);
}

static void apple_clpc_cluster_dt_limits(struct apple_clpc *clpc,
					 struct apple_clpc_cluster *cl,
					 struct cpufreq_policy *policy)
{
	struct device_node *cpu_np, *dom;

	cpu_np = of_cpu_device_node_get(policy->cpu);
	if (!cpu_np)
		return;
	dom = of_parse_phandle(cpu_np, "performance-domains", 0);
	of_node_put(cpu_np);
	if (!dom)
		return;

	cl->all_core_khz = apple_clpc_read_domain_mhz(clpc->dev, dom,
						      "apple,all-core-frequency-max-mhz",
						      policy);
	cl->slow_busy_khz = apple_clpc_read_domain_mhz(clpc->dev, dom,
						       "apple,slow-cluster-busy-max-mhz",
						       policy);
	cl->sustained_min_khz = apple_clpc_read_domain_mhz(clpc->dev, dom,
							   "apple,sustained-frequency-min-mhz",
							   policy);
	of_node_put(dom);
}

/* Return a live cpufreq policy for any online CPU in @cl. */
static struct cpufreq_policy *
apple_clpc_cluster_policy_get(const struct apple_clpc_cluster *cl)
{
	unsigned int cpu;

#if IS_BUILTIN(CONFIG_KUNIT) && !defined(MODULE)
	KUNIT_STATIC_STUB_REDIRECT(apple_clpc_cluster_policy_get, cl);
#endif
	for_each_cpu(cpu, cl->cpus) {
		struct cpufreq_policy *policy;

		if (!cpu_online(cpu))
			continue;
		policy = cpufreq_cpu_get(cpu);
		if (policy)
			return policy;
	}
	return NULL;
}

/* cpufreq policies can appear after probe; pick up new ones as they do. */
static void apple_clpc_find_clusters(struct apple_clpc *clpc)
{
	unsigned int cpu, i;

	for_each_possible_cpu(cpu) {
		struct cpufreq_policy *policy;
		struct apple_clpc_cluster *cl = NULL;
		bool active, added = false;

		if (cpumask_test_cpu(cpu, clpc->covered))
			continue;
		policy = cpufreq_cpu_get(cpu);
		if (!policy)
			continue;
		down_read(&policy->rwsem);
		active = !policy_is_inactive(policy);
		if (active) {
			scoped_guard(mutex, &clpc->qos_lock) {
				for (i = 0; i < clpc->nr_clusters; i++)
					if (cpumask_intersects(clpc->clusters[i].cpus,
							       policy->related_cpus))
						break;
				if (i == clpc->nr_clusters && i < APPLE_CLPC_MAX_CLUSTERS) {
					cl = &clpc->clusters[clpc->nr_clusters++];
					added = true;
				} else if (i < clpc->nr_clusters) {
					cl = &clpc->clusters[i];
				}
				if (cl) {
					cpumask_or(cl->cpus, cl->cpus, policy->related_cpus);
					cpumask_set_cpu(cpu, cl->cpus);
					if (added)
						cl->policy_cpu = cpumask_first(cl->cpus);
				}
			}
			if (added && clpc->has_all_core)
				apple_clpc_cluster_dt_limits(clpc, cl, policy);
		}
		up_read(&policy->rwsem);
		cpufreq_cpu_put(policy);
		if (!cl)
			continue;

		if (added) {
			struct device_node *cpu_np = of_get_cpu_node(cl->policy_cpu, NULL);
			u32 dmips = 0;

			if (cpu_np) {
				of_property_read_u32(cpu_np, "capacity-dmips-mhz", &dmips);
				of_node_put(cpu_np);
			}
			cl->capacity_dmips = dmips;
			if (dmips > clpc->max_capacity_dmips)
				clpc->max_capacity_dmips = dmips;
		}
		for_each_cpu(i, cl->cpus) {
			if (cpumask_test_cpu(i, clpc->covered))
				continue;
			cpumask_set_cpu(i, clpc->covered);
			if (clpc->idle && clpc->wall)
				clpc->idle[i] = get_cpu_idle_time(i, &clpc->wall[i], 0);
			if (clpc->win_idle && clpc->win_wall)
				clpc->win_idle[i] = get_cpu_idle_time(i,
								      &clpc->win_wall[i], 0);
		}
	}
}

/*
 * The state a busy CPU cluster in frequency quarter @q asks @rail for.
 * The board's override applies outside the low-power platform profile,
 * where macOS drops the single-thread busy floor.
 */
static unsigned int apple_clpc_cpu_state(const struct apple_clpc *clpc,
					 unsigned int rail, unsigned int q)
{
	if (clpc->cpu_top_set && q == APPLE_CLPC_LEVELS - 1 &&
	    !READ_ONCE(clpc->low_power))
		return clpc->cpu_top[rail];
	return clpc->hw->map[rail][q];
}

/*
 * The busiest CPU of @cl since @base_wall/@base_idle, in percent, and move
 * the baselines to now.
 */
static unsigned int apple_clpc_busy_since(const struct apple_clpc_cluster *cl,
					  u64 *base_wall, u64 *base_idle)
{
	unsigned int cpu, busy = 0;

	for_each_cpu(cpu, cl->cpus) {
		u64 wall, idle, dw, di;
		bool valid;

		/*
		 * An offline CPU accrues no idle time while the wall clock runs
		 * on, so it would look fully busy. Skip it, and take a fresh
		 * baseline once it is back.
		 */
		if (!cpu_online(cpu)) {
			base_wall[cpu] = 0;
			continue;
		}

		idle = get_cpu_idle_time(cpu, &wall, 0);
		dw = wall - base_wall[cpu];
		di = idle - base_idle[cpu];
		valid = base_wall[cpu];
		base_wall[cpu] = wall;
		base_idle[cpu] = idle;
		if (valid && dw && di <= dw)
			busy = max_t(unsigned int, busy,
				     div64_u64((dw - di) * 100, dw));
	}
	return busy;
}

static void apple_clpc_cluster_step(const struct apple_clpc *clpc,
				    struct apple_clpc_cluster *cl,
				    unsigned int busy, unsigned int level)
{
	unsigned int q, rail, sustain = clpc->hw->sustain;

	cl->busy = busy;
	cl->level = level;
	q = min_t(unsigned int, level / (100 / APPLE_CLPC_LEVELS),
		  APPLE_CLPC_LEVELS - 1);
	/*
	 * cpufreq takes a cluster to the upper half of its range for a burst,
	 * not for background wakeups: such a cluster asks on its first busy
	 * sample. Lower clocks, and the low-power profile, keep the streak.
	 */
	if (q >= APPLE_CLPC_LEVELS / 2 && !READ_ONCE(clpc->low_power))
		sustain = min(sustain, 1U);
	if (busy < APPLE_CLPC_BUSY_PCT)
		cl->streak = 0;
	else if (cl->streak < clpc->hw->sustain)
		cl->streak++;
	for (rail = 0; rail < APPLE_CLPC_RAILS; rail++)
		cl->request[rail] = busy >= APPLE_CLPC_BUSY_PCT &&
				    cl->streak >= sustain ?
				    apple_clpc_cpu_state(clpc, rail, q) : 0;
}

static void apple_clpc_sample_cluster(struct apple_clpc *clpc,
				      struct apple_clpc_cluster *cl)
{
	struct cpufreq_policy *policy;
	unsigned int busy, level = 0;

	busy = apple_clpc_busy_since(cl, clpc->wall, clpc->idle);

	policy = apple_clpc_cluster_policy_get(cl);
	if (policy) {
		down_read(&policy->rwsem);
		if (!policy_is_inactive(policy) && policy->cpuinfo.max_freq)
			level = READ_ONCE(policy->cur) * 100 / policy->cpuinfo.max_freq;
		up_read(&policy->rwsem);
		cpufreq_cpu_put(policy);
	}

	apple_clpc_cluster_step(clpc, cl, busy, level);
}

static unsigned int apple_clpc_vote(struct apple_clpc_vote *vote,
				    unsigned int demand, unsigned long now)
{
	if (demand) {
		vote->last_demand = now;
		vote->state = demand;
	} else if (time_after_eq(now, vote->last_demand +
					      msecs_to_jiffies(APPLE_CLPC_HOLD_MS))) {
		vote->state = 0;
	}

	return vote->state;
}

static u32 apple_clpc_floor(struct apple_clpc *clpc, const unsigned int *state)
{
	u32 floor = 0;
	unsigned int rail;

	for (rail = 0; rail < APPLE_CLPC_RAILS; rail++)
		floor |= (state[rail] & 0xf) <<
			 APPLE_PMC_RAIL_SHIFT(clpc->hw->rail[rail]);

	return floor;
}

static enum cpuhp_state apple_clpc_cpuhp_state;

static unsigned long apple_clpc_idle_step(void)
{
	return max_t(unsigned long, msecs_to_jiffies(APPLE_CLPC_SAMPLE_MS), 2);
}

static void apple_clpc_idle_timer_fn(struct timer_list *timer)
{
	struct apple_clpc_idle_timer *t = timer_container_of(t, timer, timer);
	struct apple_clpc *clpc = t->clpc;
	unsigned int cpu = smp_processor_id();
	unsigned long step = apple_clpc_idle_step();
	u64 wall, idle, dw, di, start_wall, start_idle;

	if (READ_ONCE(clpc->stopped) ||
	    atomic_read(&clpc->idle_armed) != APPLE_CLPC_IDLE_ARMED)
		return;

	idle = get_cpu_idle_time(cpu, &wall, 0);
	if (wall < t->last_wall || idle < t->last_idle) {
		t->last_wall = wall;
		t->last_idle = idle;
		mod_timer(&t->timer, jiffies + step);
		return;
	}
	dw = wall - t->last_wall;
	if (dw < APPLE_CLPC_SAMPLE_MS * 1000ULL) {
		mod_timer(&t->timer, jiffies + step);
		return;
	}
	di = idle - t->last_idle;
	start_wall = t->last_wall;
	start_idle = t->last_idle;
	t->last_wall = wall;
	t->last_idle = idle;

	/*
	 * A CPU that only woke briefly for an IRQ or short timer stayed mostly
	 * idle (or an out-of-order iowait/idle read yielded di > dw); re-arm
	 * its pinned deferrable timer without waking a kworker.
	 */
	if (di > dw || (dw - di) * 100 < dw * APPLE_CLPC_BUSY_PCT) {
		mod_timer(&t->timer, jiffies + step);
		return;
	}

	/*
	 * Write the busy window before the state that names this CPU, which
	 * disarms the timers in the same step. The sample reads the window
	 * only after it takes that state, and no timer of this CPU runs again
	 * until sampling arms them.
	 */
	t->wake_wall = start_wall;
	t->wake_idle = start_idle;
	if (atomic_cmpxchg_release(&clpc->idle_armed, APPLE_CLPC_IDLE_ARMED,
				   APPLE_CLPC_IDLE_WOKEN + cpu) ==
	    APPLE_CLPC_IDLE_ARMED)
		mod_delayed_work(system_freezable_power_efficient_wq,
				 &clpc->work, 0);
}

/*
 * The sample baselines of an idle system date from before its idle spell,
 * over which the CPU whose idle timer woke sampling looks idle: the first
 * sample would miss the burst that woke it. Start that CPU's baselines at
 * the busy window the timer saw instead, where they are older. Disarm the
 * idle timers and take that CPU in one step.
 */
static void apple_clpc_seed_wake(struct apple_clpc *clpc)
{
	struct apple_clpc_idle_timer *t;
	int state = atomic_xchg_acquire(&clpc->idle_armed, APPLE_CLPC_IDLE_OFF);
	unsigned int cpu;

	if (state < APPLE_CLPC_IDLE_WOKEN || !clpc->idle_timers)
		return;
	cpu = state - APPLE_CLPC_IDLE_WOKEN;
	t = per_cpu_ptr(clpc->idle_timers, cpu);
	if (t->wake_wall > clpc->wall[cpu]) {
		clpc->wall[cpu] = t->wake_wall;
		clpc->idle[cpu] = t->wake_idle;
	}
}

static int apple_clpc_cpu_online(unsigned int cpu, struct hlist_node *node)
{
	struct apple_clpc *clpc = hlist_entry_safe(node, struct apple_clpc,
						   cpuhp_node);
	struct apple_clpc_idle_timer *t;

	if (!clpc)
		return 0;

	/*
	 * Re-onlining an inactive cluster policy uses new_policy=false and
	 * skips CPUFREQ_CREATE_POLICY; nudge sampling so any active low-power
	 * static ceiling applies immediately.
	 */
	if (clpc->low_power_khz && READ_ONCE(clpc->low_power)) {
		atomic_set(&clpc->policy_recreated, 1);
		if (!READ_ONCE(clpc->stopped))
			mod_delayed_work(system_freezable_power_efficient_wq, &clpc->work, 0);
	}

	if (!clpc->idle_timers)
		return 0;

	guard(mutex)(&clpc->idle_lock);
	cpumask_set_cpu(cpu, &clpc->idle_online_cpus);
	if (READ_ONCE(clpc->stopped) ||
	    atomic_read(&clpc->idle_armed) != APPLE_CLPC_IDLE_ARMED)
		return 0;

	t = per_cpu_ptr(clpc->idle_timers, cpu);
	timer_delete_sync(&t->timer);
	t->last_idle = get_cpu_idle_time(cpu, &t->last_wall, 0);
	t->timer.expires = jiffies + apple_clpc_idle_step();
	add_timer_on(&t->timer, cpu);
	return 0;
}

static int apple_clpc_cpu_down(unsigned int cpu, struct hlist_node *node)
{
	struct apple_clpc *clpc = hlist_entry_safe(node, struct apple_clpc,
						   cpuhp_node);

	if (!clpc || !clpc->idle_timers)
		return 0;

	/* Delete before CPU teardown migrates the pinned timer elsewhere. */
	guard(mutex)(&clpc->idle_lock);
	cpumask_clear_cpu(cpu, &clpc->idle_online_cpus);
	timer_delete_sync(&per_cpu_ptr(clpc->idle_timers, cpu)->timer);
	return 0;
}

/*
 * Arm a pinned deferrable timer on every online CPU. Idle CPUs stay asleep
 * (TIMER_DEFERRABLE never sends an IPI or wakes a NO_HZ CPU), while any busy
 * CPU runs the callback once its tick resumes and kicks active CLPC sampling.
 */
static void apple_clpc_arm_idle(struct apple_clpc *clpc)
{
	unsigned long expires = jiffies + apple_clpc_idle_step();
	unsigned int cpu;

	/*
	 * Serialize with CPU hotplug callbacks and halt via idle_lock (ordered
	 * strictly inside cpuhp and sample_lock) rather than taking
	 * cpus_read_lock() inside sample_lock.
	 */
	guard(mutex)(&clpc->idle_lock);
	atomic_set(&clpc->idle_armed, APPLE_CLPC_IDLE_OFF);
	smp_mb();
	for_each_possible_cpu(cpu) {
		struct apple_clpc_idle_timer *t = per_cpu_ptr(clpc->idle_timers, cpu);

		timer_delete_sync(&t->timer);
	}

	for_each_cpu(cpu, &clpc->idle_online_cpus) {
		struct apple_clpc_idle_timer *t = per_cpu_ptr(clpc->idle_timers, cpu);

		t->last_idle = get_cpu_idle_time(cpu, &t->last_wall, 0);
	}
	atomic_set(&clpc->idle_armed, APPLE_CLPC_IDLE_ARMED);
	smp_mb();
	for_each_cpu(cpu, &clpc->idle_online_cpus) {
		struct apple_clpc_idle_timer *t = per_cpu_ptr(clpc->idle_timers, cpu);

		t->timer.expires = expires;
		add_timer_on(&t->timer, cpu);
	}
}

/*
 * Whether the low-power profile is on and holds a power reading at its
 * target: it needs the ceiling, the target and an SMC to read. A target
 * without an SMC leaves the static ceiling, with nothing to poll.
 */
static bool apple_clpc_power_limited(const struct apple_clpc *clpc)
{
	return clpc->low_power_khz && clpc->low_power_mw &&
	       (clpc->smc_np || clpc->nr_energy_regs) &&
	       READ_ONCE(clpc->low_power);
}

/*
 * Whether a ceiling of the board's DT limits is held. It has to be sampled on
 * time, as a held vote, so that it drops once the load that set it stops: a
 * deferrable sample could leave it on until an idle CPU wakes.
 */
static bool apple_clpc_board_limited(const struct apple_clpc *clpc)
{
	unsigned int i;

	if (!clpc->has_all_core || READ_ONCE(clpc->low_power))
		return false;
	for (i = 0; i < clpc->nr_clusters; i++)
		if (clpc->clusters[i].max_khz)
			return true;
	return false;
}

static void apple_clpc_queue(struct apple_clpc *clpc, bool idle)
{
	if (READ_ONCE(clpc->stopped))
		return;

	if (!clpc->has_pmc) {
		unsigned long delay;

		cancel_delayed_work(&clpc->idle_work);
		if (apple_clpc_power_limited(clpc))
			delay = msecs_to_jiffies(APPLE_CLPC_POWER_MS);
		else if (!cpumask_equal(clpc->covered, cpu_possible_mask))
			delay = HZ;
		else if (atomic_read(&clpc->policy_recreated))
			delay = msecs_to_jiffies(20);
		else
			return;
		mod_delayed_work(system_freezable_power_efficient_wq, &clpc->work, delay);
		return;
	}

	if (idle && atomic_read(&clpc->policy_recreated)) {
		cancel_delayed_work(&clpc->idle_work);
		mod_delayed_work(system_freezable_power_efficient_wq, &clpc->work,
				 msecs_to_jiffies(20));
		return;
	}

	/*
	 * A held vote has to be sampled on time so that it drops once demand
	 * stops; with no vote held, sampling can wait for a CPU that wakes up
	 * anyway rather than waking an idle one every period. On SoCs with
	 * @idle_on_time (and without nohz_full, which can stop ticks on busy
	 * CPUs), arm a per-CPU deferrable timer across online CPUs so an idle
	 * system takes zero CLPC wakeups. Preserve any fresh client demand
	 * already queued on clpc->work.
	 */
	if (idle && clpc->idle_timers && !tick_nohz_full_enabled()) {
		cancel_delayed_work(&clpc->idle_work);
		if (delayed_work_pending(&clpc->work))
			return;
		apple_clpc_arm_idle(clpc);
		return;
	}

	/* Leave a woken state for the sample to take. */
	atomic_cmpxchg(&clpc->idle_armed, APPLE_CLPC_IDLE_ARMED,
		       APPLE_CLPC_IDLE_OFF);
	idle = idle && !clpc->hw->idle_on_time;
	/* A demand edge can queue work while the deferrable pass is pending.
	 * Keep one sampling cadence once the serialized pass settles.
	 */
	cancel_delayed_work(idle ? &clpc->work : &clpc->idle_work);
	queue_delayed_work(system_freezable_power_efficient_wq,
			   idle ? &clpc->idle_work : &clpc->work,
			   msecs_to_jiffies(APPLE_CLPC_SAMPLE_MS));
}

/*
 * Whether the GPU streams work: graphics has stayed powered for the SoC's
 * gpu_sustain_ms, with no sample in between that found it off and no gap in
 * sampling long enough to have missed that. The firmware powers graphics off
 * a few milliseconds after the GPU idles, so a frame-paced load such as video
 * playback powers it up and down with each frame and does not count. A failed
 * read counts as powered, so read errors alone do not end a stream that is
 * already under way.
 */
static bool apple_clpc_gpu_streaming(struct apple_clpc *clpc, unsigned long now)
{
	bool gap = time_after(now, clpc->gpu_sampled +
				   msecs_to_jiffies(2 * APPLE_CLPC_SAMPLE_MS));
	u32 status;
	int err;

	clpc->gpu_sampled = now;
	err = regmap_read(clpc->gpu_pmgr, clpc->gpu_offset, &status);
	if (err) {
		clpc->gpu_read_errors++;
		dev_warn_once(clpc->dev,
			      "graphics power state read failed (%d); holding the GPU floor\n",
			      err);
	}
	if (!err && (status & GENMASK(7, 4)) != GENMASK(7, 4)) {
		clpc->gpu_on = false;
		return false;
	}

	if (!clpc->gpu_on || gap)
		clpc->gpu_on_since = now;
	clpc->gpu_on = true;
	return time_after_eq(now, clpc->gpu_on_since +
				  msecs_to_jiffies(clpc->hw->gpu_sustain_ms));
}

/* Samples in a row that light GPU work must stay dense for: one 60 Hz frame. */
#define APPLE_CLPC_GPU_DENSE_SAMPLES	4

/*
 * Whether light GPU work is dense: at least gpu_dense submissions in each of
 * the last GPU_DENSE_SAMPLES sampling periods. Such work keeps graphics
 * powering up and down between submissions, so it never counts as streaming,
 * yet each of its submissions waits on the fabric as streaming work does.
 * Work paced by frames leaves a quieter period in every frame and stays below.
 * @sequence counts every submission the GPU driver published; a sample late by
 * more than one period ends a streak, as its count no longer covers one period.
 */
static bool apple_clpc_gpu_dense_step(unsigned int *streak, u64 *last,
				      u64 sequence, unsigned int threshold,
				      bool late)
{
	u64 submissions = sequence - *last;

	*last = sequence;
	if (!threshold || late || submissions < threshold)
		*streak = 0;
	else if (*streak < APPLE_CLPC_GPU_DENSE_SAMPLES)
		(*streak)++;
	return *streak >= APPLE_CLPC_GPU_DENSE_SAMPLES;
}

static bool apple_clpc_gpu_dense(struct apple_clpc *clpc, bool late)
{
	u64 updated, sequence;

	if (!clpc->gpu || !clpc->hw->gpu_dense)
		return false;
	apple_clpc_gpu_active(clpc->gpu, &updated, &sequence);
	return apple_clpc_gpu_dense_step(&clpc->gpu_dense_streak,
					 &clpc->gpu_sequence, sequence,
					 clpc->hw->gpu_dense, late);
}

/*
 * Whether the PMP holds the GPU to a power budget: while GPU work streams, it
 * votes the DCS below the top state, which it does under sustained heavy
 * rendering but not for streams of light submissions. The GPU floor would
 * then only take power and thermal headroom from the GPU, so it stays
 * released for GPU_BACKOFF_MS after the PMP last did so.
 */
static bool apple_clpc_gpu_limited(struct apple_clpc *clpc, unsigned long now)
{
	unsigned int rail = clpc->hw->rail[APPLE_CLPC_DCS];
	unsigned int dcs;

	if (!clpc->hw->pmp_backoff)
		return false;

	dcs = (apple_pmc_floor_read(clpc->pmc, clpc->hw->pmp_agent) >>
	       APPLE_PMC_RAIL_SHIFT(rail)) & 0xf;
	if (dcs < clpc->hw->gpu[APPLE_CLPC_DCS]) {
		clpc->gpu_limited = true;
		clpc->gpu_limited_at = now;
	}
	return clpc->gpu_limited &&
	       time_before(now, clpc->gpu_limited_at +
				msecs_to_jiffies(APPLE_CLPC_GPU_BACKOFF_MS));
}

/* Count the GPU floor's releases and returns while GPU work streams. */
static void apple_clpc_gpu_floor_count(struct apple_clpc *clpc, bool released)
{
	if (released == clpc->gpu_floor_released)
		return;
	if (released)
		clpc->gpu_floor_releases++;
	else
		clpc->gpu_floor_returns++;
	clpc->gpu_floor_released = released;
}

/*
 * The GPU driver's input, where it drives demand instead of the GFX power
 * state: while the driver reports work, every rail at @gpu_busy for the
 * reported busy share when @gpu_busy has a non-zero top DCS state, or at the
 * top of @map (or @gpu where that is higher) otherwise.
 */
static bool apple_clpc_gpu_input_demand(const struct apple_clpc_hw *hw,
					struct apple_clpc_gpu *gpu,
					unsigned int *demand)
{
	bool has_busy = hw->gpu_busy[APPLE_CLPC_DCS][APPLE_CLPC_LEVELS - 1];
	u64 updated, sequence;
	unsigned int level = 0, rail;

	if (!gpu || hw->gpu_demand ||
	    !apple_clpc_gpu_active(gpu, &updated, &sequence))
		return false;
	if (has_busy)
		level = apple_clpc_gpu_level(hw, gpu);
	for (rail = 0; rail < APPLE_CLPC_RAILS; rail++) {
		unsigned int state = has_busy ? hw->gpu_busy[rail][level] :
				     max(hw->map[rail][APPLE_CLPC_LEVELS - 1],
					 hw->gpu[rail]);

		demand[rail] = max(demand[rail], state);
	}
	return true;
}

/*
 * Hold the ANE's cluster frequency floor from the first sample that sees ANE
 * work until the vote hold after the last one. The request is added on first
 * use: cpufreq may register its policies after the CLPC probes.
 */
static void apple_clpc_ane_cluster(struct apple_clpc *clpc, bool active,
				   unsigned long now)
{
	unsigned int khz = 0;

	if (active)
		clpc->ane_until = now + msecs_to_jiffies(APPLE_CLPC_HOLD_MS);
	if (time_before(now, clpc->ane_until))
		khz = clpc->ane_cluster_khz;
	else
		clpc->ane_until = now;
	scoped_guard(mutex, &clpc->qos_lock) {
		if (khz && clpc->policy_nb_added && !freq_qos_request_active(&clpc->ane_qos) &&
		    clpc->ane_cpu >= 0) {
			struct cpufreq_policy *policy = cpufreq_cpu_get(clpc->ane_cpu);
			unsigned int i;

			for (i = 0; !policy && i < clpc->nr_clusters; i++) {
				struct apple_clpc_cluster *cl = &clpc->clusters[i];

				if (cpumask_test_cpu(clpc->ane_cpu, cl->cpus))
					policy = apple_clpc_cluster_policy_get(cl);
			}
			if (policy) {
				if (freq_qos_add_request(&policy->constraints, &clpc->ane_qos,
							 FREQ_QOS_MIN,
							 FREQ_QOS_MIN_DEFAULT_VALUE) < 0)
					clpc->update_errors++;
				cpufreq_cpu_put(policy);
			}
		}
		if (khz != clpc->ane_qos_khz && freq_qos_request_active(&clpc->ane_qos)) {
			if (freq_qos_update_request(&clpc->ane_qos,
						    khz ?: FREQ_QOS_MIN_DEFAULT_VALUE) < 0)
				clpc->update_errors++;
			else
				WRITE_ONCE(clpc->ane_qos_khz, khz);
		}
	}
}

/* The next frequency in @policy's table above (@up) or below @khz, or @khz. */
static unsigned int apple_clpc_step_khz(struct cpufreq_policy *policy,
					unsigned int khz, bool up)
{
	struct cpufreq_frequency_table *pos;
	unsigned int best = khz;

	if (!policy->freq_table)
		return khz;
	cpufreq_for_each_valid_entry(pos, policy->freq_table) {
		if (up ? pos->frequency > khz && (best == khz || pos->frequency < best) :
			 pos->frequency < khz && (best == khz || pos->frequency > best))
			best = pos->frequency;
	}
	return best;
}

/*
 * Scale @low_power_khz from the highest-capacity cluster's per-MHz throughput
 * (capacity-dmips-mhz) to a cluster with @cl_dmips. A lower-IPC efficiency
 * cluster needs a higher frequency for the same single-thread performance; if
 * that exceeds its top OPP, apple_clpc_low_power_top_khz() leaves it at
 * cpuinfo.max_freq so the package power limiter caps it only under load.
 */
static unsigned int apple_clpc_cluster_low_power_khz(unsigned int low_power_khz,
						     u32 cl_dmips, u32 max_dmips)
{
	u64 scaled;

	if (!low_power_khz || !cl_dmips || !max_dmips || cl_dmips >= max_dmips)
		return low_power_khz;
	scaled = DIV_ROUND_UP_ULL((u64)low_power_khz * max_dmips, cl_dmips);
	return scaled > UINT_MAX ? UINT_MAX : (unsigned int)scaled;
}

/*
 * The low-power platform-profile frequency ceiling for @policy: the first
 * table frequency at or above @low_power_khz (matching macOS Low Power Mode's
 * round-up), or policy max if the cluster is slower or @low_power_khz is 0.
 */
static unsigned int apple_clpc_low_power_top_khz(struct cpufreq_policy *policy,
						 unsigned int low_power_khz)
{
	unsigned int top;

	if (!low_power_khz)
		return policy->cpuinfo.max_freq;
	top = apple_clpc_step_khz(policy, low_power_khz - 1, true);
	if (top < low_power_khz)
		top = policy->cpuinfo.max_freq;
	return top;
}

/*
 * The SMC of the apple,smc phandle, once its driver is bound; NULL before.
 * Callers test IS_ENABLED(CONFIG_MFD_MACSMC) first, so a kernel without the
 * SMC driver links without the apple_smc_*() calls.
 */
static struct apple_smc *apple_clpc_smc(struct apple_clpc *clpc)
{
	struct platform_device *pdev __free(platform_device_put) = NULL;
	struct apple_smc *smc;

	if (clpc->smc || !clpc->smc_np)
		return clpc->smc;
	if (READ_ONCE(clpc->stopped))
		return NULL;

	pdev = of_find_device_by_node(clpc->smc_np);
	if (!pdev)
		return NULL;
	/*
	 * Hold both consumer and supplier device locks via trylock across
	 * validation and managed-link creation so neither device can enter
	 * DL_DEV_UNBINDING and leave a non-ACTIVE link behind.
	 */
	if (!device_trylock(clpc->dev))
		return NULL;
	if (device_is_bound(clpc->dev) &&
	    READ_ONCE(clpc->dev->links.status) == DL_DEV_DRIVER_BOUND &&
	    device_trylock(&pdev->dev)) {
		if (device_is_bound(&pdev->dev) &&
		    READ_ONCE(pdev->dev.links.status) == DL_DEV_DRIVER_BOUND) {
			smc = dev_get_drvdata(&pdev->dev);
			if (smc && device_link_add(clpc->dev, &pdev->dev,
						   DL_FLAG_AUTOREMOVE_CONSUMER))
				clpc->smc = smc;
		}
		device_unlock(&pdev->dev);
	}
	device_unlock(clpc->dev);
	return clpc->smc;
}

/* Convert a non-negative IEEE-754 float in watts to milliwatts, saturating. */
static int apple_clpc_float_to_mw(u32 f)
{
	int exp = (f >> 23) & 0xff;
	u64 mw;

	if ((f >> 31) || exp == 0xff)
		return -ENODATA;
	if (!exp)
		return 0;
	exp -= 150;
	if (exp >= 0)
		return INT_MAX;
	if (-exp >= 64)
		return 0;
	mw = (((u64)(f & GENMASK(22, 0)) | BIT(23)) * 1000) >> -exp;
	return mw > INT_MAX ? INT_MAX : mw;
}

/* The power the SMC reports in @key (a float in W), in mW. */
static int apple_clpc_read_smc_key_mw(struct apple_clpc *clpc, smc_key key)
{
	int ret;
	u32 f;

	if (!IS_ENABLED(CONFIG_MFD_MACSMC) || !apple_clpc_smc(clpc))
		return -ENODEV;
	ret = apple_smc_read_u32(clpc->smc, key, &f);
	if (ret)
		return ret;
	return apple_clpc_float_to_mw(f);
}

/* The power the SMC reports in @power_key (a float in W), in mW. */
static int apple_clpc_read_power(struct apple_clpc *clpc)
{
	return apple_clpc_read_smc_key_mw(clpc, clpc->power_key);
}

static int apple_clpc_smc_key_info(struct apple_smc *smc, smc_key key,
				   struct apple_smc_key_info *info)
{
#if IS_BUILTIN(CONFIG_KUNIT) && !defined(MODULE)
	KUNIT_STATIC_STUB_REDIRECT(apple_clpc_smc_key_info, smc, key, info);
#endif
	if (!IS_ENABLED(CONFIG_MFD_MACSMC))
		return -ENODEV;
	return apple_smc_get_key_info(smc, key, info);
}

static bool apple_clpc_smc_key_is_flt(const struct apple_smc_key_info *info)
{
	return info->size == sizeof(u32) &&
	       info->type_code == _SMC_KEY("flt ") &&
	       (info->flags & APPLE_SMC_READABLE);
}

/*
 * Verify every configured sustained-power SMC key exists, is readable, and has
 * the 4-byte float ("flt ") type expected by apple_clpc_read_smc_key_mw().
 * Called at probe when the SMC is already bound, and lazily on first SMC bind
 * otherwise; any invalid key warns and disables sustained power regulation so
 * garbage is never fed to the controller.
 */
static bool apple_clpc_validate_sustained_keys(struct apple_clpc *clpc)
{
	struct apple_smc *smc;
	unsigned int i;

	if (!clpc->nr_sustained_keys)
		return false;
	if (clpc->sustained_keys_validated)
		return true;
	smc = apple_clpc_smc(clpc);
	if (!smc)
		return false;

	for (i = 0; i < clpc->nr_sustained_keys; i++) {
		struct apple_smc_key_info info = {};
		smc_key key = clpc->sustained_keys[i];
		int ret;

		ret = apple_clpc_smc_key_info(smc, key, &info);
		if (ret || !apple_clpc_smc_key_is_flt(&info)) {
			if (clpc->dev)
				dev_warn(clpc->dev,
					 "ignoring apple,sustained-power-key-ids[%u] \"%c%c%c%c\": %s\n",
					 i, (char)(key >> 24),
					 (char)(key >> 16), (char)(key >> 8),
					 (char)key,
					 ret ? "key lookup failed" :
					       "not a readable flt key");
			clpc->nr_sustained_keys = 0;
			clpc->sustained_mw = 0;
			return false;
		}
	}

	clpc->sustained_keys_validated = true;
	return true;
}

/* Sum of the CPU cluster SMC power keys in @sustained_keys, in mW. */
static int apple_clpc_read_sustained_power(struct apple_clpc *clpc)
{
	u64 total = 0;
	unsigned int i;
	int mw;

	if (!apple_clpc_validate_sustained_keys(clpc))
		return -ENODEV;
	for (i = 0; i < clpc->nr_sustained_keys; i++) {
		mw = apple_clpc_read_smc_key_mw(clpc, clpc->sustained_keys[i]);
		if (mw < 0)
			return mw;
		total += mw;
	}
	return total > INT_MAX ? INT_MAX : total;
}

static u64 apple_clpc_read_acc64(void __iomem *reg)
{
	u32 hi, lo, hi2;

	do {
		hi = readl_relaxed(reg + 4);
		lo = readl_relaxed(reg);
		hi2 = readl_relaxed(reg + 4);
	} while (hi != hi2);
	return ((u64)hi << 32) | lo;
}

/*
 * Convert a hardware energy accumulator delta (in ticks at @pj_per_tick pJ
 * each) over @delta_ns nanoseconds into milliwatts: 1 pJ / 1 ns = 1 mW.
 * Returns -ENODATA on invalid window or counter reset/wrap.
 */
static int apple_clpc_energy_delta_mw(u64 prev_ticks, u64 cur_ticks,
				      u64 delta_ns, u32 pj_per_tick)
{
	u64 delta, mw;

	if (!delta_ns || !pj_per_tick || cur_ticks < prev_ticks)
		return -ENODATA;
	delta = cur_ticks - prev_ticks;
	if (delta > div64_u64(U64_MAX, pj_per_tick))
		return INT_MAX;
	mw = div64_u64(delta * pj_per_tick, delta_ns);
	return mw > INT_MAX ? INT_MAX : (int)mw;
}

static int apple_clpc_combine_power_mw(int hw_mw, int smc_mw)
{
	if (hw_mw >= 0 && smc_mw >= 0)
		return max(hw_mw, smc_mw);
	if (hw_mw >= 0)
		return hw_mw;
	return smc_mw;
}

/*
 * Choose the low-power loop's step (-1 down, 0 hold, +1 up) from the latest
 * 100 ms hardware energy reading (@hw_mw) and 1 Hz SMC whole-SoC reading
 * (@smc_mw, updated when @smc_fresh).
 *
 * When both sources are present, SMC updates once per second while the
 * hardware monitor updates every 100 ms. Acting on a stale SMC reading on
 * every 100 ms tick would step 10 times before SMC reflects the first step
 * and oscillate. Instead:
 *  - on a fresh SMC reading, act once on max(hw_mw, smc_mw) (whole SoC);
 *  - between SMC updates, let a fresh hardware burst above @target_mw step
 *    down immediately (each 100 ms window sees the new frequency right away),
 *    but do not step up until SMC confirms whole-SoC power is below 90%;
 *  - without an SMC reading (@smc_mw < 0), @hw_mw drives both directions.
 */
static int apple_clpc_power_step(int hw_mw, int smc_mw, bool smc_fresh,
				 unsigned int target_mw, int *out_mw,
				 bool *out_fresh)
{
	int mw = apple_clpc_combine_power_mw(hw_mw, smc_mw);
	int step = 0;
	bool fresh = false;

	*out_mw = mw;
	if (smc_fresh) {
		fresh = true;
		if (mw > (int)target_mw)
			step = -1;
		else if (mw < (int)target_mw * 9 / 10)
			step = 1;
	} else if (hw_mw >= 0) {
		if (smc_mw < 0) {
			fresh = true;
			if (hw_mw > (int)target_mw)
				step = -1;
			else if (hw_mw < (int)target_mw * 9 / 10)
				step = 1;
		} else if (hw_mw > (int)target_mw) {
			fresh = true;
			step = -1;
		}
	}
	*out_fresh = fresh;
	return step;
}

/* Hardware CPU/cluster energy over the last window plus live GPU power, in mW. */
static int apple_clpc_read_energy_mw(struct apple_clpc *clpc)
{
	u64 ticks = 0, now_ns;
	unsigned int i, gpu_mw = 0;
	int cpu_mw;

	if (!clpc->nr_energy_regs || !clpc->energy_pj_per_tick)
		return -ENODEV;
	for (i = 0; i < clpc->nr_energy_regs; i++) {
		ticks += apple_clpc_read_acc64(clpc->energy_regs[i]);
		ticks += apple_clpc_read_acc64(clpc->energy_regs[i] + 8);
	}
	now_ns = ktime_get_mono_fast_ns();
	if (!clpc->energy_valid || now_ns <= clpc->energy_ns) {
		clpc->energy_ticks = ticks;
		clpc->energy_ns = now_ns;
		clpc->energy_valid = true;
		return -EAGAIN;
	}
	cpu_mw = apple_clpc_energy_delta_mw(clpc->energy_ticks, ticks,
					    now_ns - clpc->energy_ns,
					    clpc->energy_pj_per_tick);
	clpc->energy_ticks = ticks;
	clpc->energy_ns = now_ns;
	if (cpu_mw < 0)
		return cpu_mw;
	if (clpc->gpu)
		gpu_mw = READ_ONCE(clpc->gpu->power_mw);
	return min_t(u64, (u64)cpu_mw + gpu_mw, INT_MAX);
}

/*
 * Whether cluster a's ceiling takes the next step before cluster b's: down,
 * the higher ceiling (the faster cluster on a tie); up, the lower (the
 * slower on a tie). So the clusters come down and go back up together.
 */
static bool apple_clpc_steps_first(unsigned int a_khz, unsigned int a_max,
				   unsigned int b_khz, unsigned int b_max, bool up)
{
	if (a_khz != b_khz)
		return up ? a_khz < b_khz : a_khz > b_khz;
	return up ? a_max < b_max : a_max > b_max;
}

/* The GPU cap's step, at least 1 mW. */
static unsigned int apple_clpc_gpu_cap_delta(const struct apple_clpc *clpc)
{
	return max(clpc->low_power_mw / APPLE_CLPC_GPU_CAP_STEPS, 1U);
}

static unsigned int apple_clpc_gpu_cap_level_of(const struct apple_clpc *clpc,
						unsigned int cap)
{
	unsigned int target = clpc->low_power_mw;
	unsigned int min_cap, span;

	if (!cap || !target || cap >= target)
		return 0;
	min_cap = max(target / APPLE_CLPC_GPU_CAP_MIN_DIV, 1U);
	if (cap <= min_cap)
		return APPLE_CLPC_GPU_CAP_MAX_LEVEL;
	span = target - min_cap;
	return DIV_ROUND_CLOSEST((target - cap) * APPLE_CLPC_GPU_CAP_MAX_LEVEL, span);
}

/*
 * The GPU's share of a new reading's @step (see apple_clpc_gpu_power_cap()):
 * without apple,low-power-gpu-cap or outside the power-limited low-power
 * profile there is no cap; otherwise the cap starts at the target, and a step
 * down goes to the GPU while it is active and above its lowest cap. Returns the step left for the CPU clusters.
 */
static int apple_clpc_gpu_cap_down(struct apple_clpc *clpc, int step)
{
	struct apple_clpc_gpu *gpu = clpc->gpu;
	unsigned int cap, min_cap, delta;

	if (!gpu)
		return step;
	if (!clpc->gpu_power_cap || !apple_clpc_power_limited(clpc)) {
		WRITE_ONCE(gpu->cap_mw, 0);
		WRITE_ONCE(gpu->cap_level, 0);
		return step;
	}
	cap = READ_ONCE(gpu->cap_mw) ?: clpc->low_power_mw;
	min_cap = max(clpc->low_power_mw / APPLE_CLPC_GPU_CAP_MIN_DIV, 1U);
	delta = apple_clpc_gpu_cap_delta(clpc);
	if (step < 0 && READ_ONCE(gpu->active) && cap > min_cap) {
		cap = max(cap > delta ? cap - delta : 0, min_cap);
		step = 0;
	}
	WRITE_ONCE(gpu->cap_mw, cap);
	WRITE_ONCE(gpu->cap_level, apple_clpc_gpu_cap_level_of(clpc, cap));
	return step;
}

/* A step up the CPU clusters had no use for goes back to the GPU's cap. */
static void apple_clpc_gpu_cap_up(struct apple_clpc *clpc)
{
	struct apple_clpc_gpu *gpu = clpc->gpu;
	unsigned int cap, next;

	if (!gpu)
		return;
	cap = READ_ONCE(gpu->cap_mw);
	if (cap && cap < clpc->low_power_mw) {
		next = min(cap + apple_clpc_gpu_cap_delta(clpc), clpc->low_power_mw);
		WRITE_ONCE(gpu->cap_mw, next);
		WRITE_ONCE(gpu->cap_level, apple_clpc_gpu_cap_level_of(clpc, next));
	}
}

/*
 * Pick which cluster takes @step (-1 down, +1 up) for the low-power package
 * power loop, and return its next frequency in @out_khz. Stepping down skips
 * clusters whose busy share over the last PHPC interval (power_busy) is below
 * APPLE_CLPC_BUSY_PCT so a GPU or display load holding PHPC above
 * @low_power_mw does not walk idle CPUs down, and never steps a cluster onto
 * its lowest table row (cpuinfo.min_freq); stepping back up restores every
 * capped cluster once PHPC drops.
 */
struct apple_clpc_policy_snap {
	bool valid;
	unsigned int min_freq;
	unsigned int max_freq;
	unsigned int down_khz;
	unsigned int up_khz;
};

static int apple_clpc_pick_profile_step_snap(struct apple_clpc *clpc,
					     const struct apple_clpc_policy_snap *snap,
					     int step, unsigned int *out_khz)
{
	unsigned int i, khz, pick_khz = 0;
	int pick = -1;

	if (!step)
		return -1;
	for (i = 0; i < clpc->nr_clusters; i++) {
		struct apple_clpc_cluster *cl = &clpc->clusters[i];

		if (!snap[i].valid)
			continue;
		if (step < 0 && cl->power_busy < APPLE_CLPC_BUSY_PCT)
			continue;
		khz = step > 0 ? snap[i].up_khz : snap[i].down_khz;
		if (khz == cl->max_khz || khz > cl->top_khz)
			continue;
		if (step < 0 && khz <= snap[i].min_freq)
			continue;
		if (pick < 0 ||
		    apple_clpc_steps_first(cl->max_khz, snap[i].max_freq,
					   clpc->clusters[pick].max_khz,
					   snap[pick].max_freq, step > 0)) {
			pick = i;
			pick_khz = khz;
		}
	}
	if (pick >= 0)
		*out_khz = pick_khz;
	return pick;
}

static int __maybe_unused
apple_clpc_pick_profile_step(struct apple_clpc *clpc,
			     struct cpufreq_policy *const *policy,
			     int step, unsigned int *out_khz)
{
	struct apple_clpc_policy_snap snap[APPLE_CLPC_MAX_CLUSTERS] = {};
	unsigned int i;

	for (i = 0; i < clpc->nr_clusters; i++) {
		if (!policy[i])
			continue;
		snap[i].valid = true;
		snap[i].min_freq = policy[i]->cpuinfo.min_freq;
		snap[i].max_freq = policy[i]->cpuinfo.max_freq;
		snap[i].down_khz = apple_clpc_step_khz(policy[i], clpc->clusters[i].max_khz,
						       false);
		snap[i].up_khz = apple_clpc_step_khz(policy[i], clpc->clusters[i].max_khz, true);
	}
	return apple_clpc_pick_profile_step_snap(clpc, snap, step, out_khz);
}

static bool apple_clpc_all_core_window_step(struct apple_clpc_cluster *cl,
					    bool all_busy, unsigned long now,
					    unsigned int hold_ms)
{
	if (all_busy) {
		cl->all_core_until = now + msecs_to_jiffies(hold_ms);
		cl->all_core_held = true;
	} else if (cl->all_core_held && hold_ms &&
		   time_before(now, cl->all_core_until)) {
		cl->all_core_held = true;
	} else {
		cl->all_core_held = false;
	}

	return cl->all_core_held;
}

static void apple_clpc_sample_all_core_window(struct apple_clpc *clpc,
					      struct apple_clpc_cluster *cl,
					      unsigned long now, bool low)
{
	u64 max_gap_us = 2ULL * APPLE_CLPC_POWER_MS * USEC_PER_MSEC;
	unsigned int cpu, online = 0;
	bool valid_all = true;
	bool all_busy;

	cl->win_nbusy = 0;
	cl->win_online = 0;
	if (!clpc->win_wall || !clpc->win_idle) {
		cl->all_core_held = false;
		return;
	}

	for_each_cpu(cpu, cl->cpus) {
		u64 wall, idle, dw, di;
		bool valid;

		if (!cpu_online(cpu)) {
			clpc->win_wall[cpu] = 0;
			clpc->win_idle[cpu] = 0;
			continue;
		}
		idle = get_cpu_idle_time(cpu, &wall, 0);
		valid = clpc->win_wall[cpu] && wall > clpc->win_wall[cpu];
		dw = valid ? wall - clpc->win_wall[cpu] : 0;
		di = valid && idle >= clpc->win_idle[cpu] ?
		     idle - clpc->win_idle[cpu] : dw + 1;
		clpc->win_wall[cpu] = wall;
		clpc->win_idle[cpu] = idle;
		online++;
		if (valid && dw && di <= dw && dw <= max_gap_us) {
			unsigned int b = div64_u64((dw - di) * 100, dw);

			if (b >= APPLE_CLPC_ALL_CORE_BUSY_PCT)
				cl->win_nbusy++;
		} else {
			valid_all = false;
		}
	}

	cl->win_online = online;
	if (low || online < 2) {
		cl->all_core_held = false;
		return;
	}

	all_busy = valid_all && cl->win_nbusy >= online;
	apple_clpc_all_core_window_step(cl, all_busy, now,
					APPLE_CLPC_ALL_CORE_HOLD_MS);
}

/* Configured all-core ceiling for a cluster whose online CPUs are all busy, else 0. */
static unsigned int apple_clpc_all_core_khz(const struct apple_clpc_cluster *cl)
{
	if (cl->win_online < 2 || !cl->all_core_held)
		return 0;
	return cl->all_core_khz;
}

static unsigned int apple_clpc_sustained_top_khz(const struct apple_clpc_cluster *cl,
						 unsigned int all_core_khz,
						 unsigned int max_freq)
{
	if (cl->win_online < 2 || !cl->all_core_held)
		return 0;
	return all_core_khz ?: max_freq;
}

static int apple_clpc_sustained_step_dir(int mw, unsigned int target_mw)
{
	if ((unsigned int)mw > target_mw)
		return -1;
	if ((unsigned int)mw < mult_frac(target_mw,
					 APPLE_CLPC_SUSTAINED_UP_PCT, 100))
		return 1;
	return 0;
}

static bool apple_clpc_sustained_poll_needed(const struct apple_clpc *clpc,
					     const unsigned int *sustained_top)
{
	unsigned int i;

	if (!clpc->sustained_mw || !clpc->nr_sustained_keys || !clpc->smc_np)
		return false;
	for (i = 0; i < clpc->nr_clusters; i++) {
		if (sustained_top[i])
			return true;
	}
	return false;
}

static unsigned int apple_clpc_sustained_step(struct cpufreq_policy *policy,
					      unsigned int cur_khz,
					      unsigned int top_khz,
					      unsigned int floor_khz,
					      int step)
{
	unsigned int base, next, min_khz;

	if (!top_khz)
		return 0;
	if (!floor_khz)
		floor_khz = policy->cpuinfo.max_freq / 2;
	min_khz = apple_clpc_step_khz(policy, floor_khz ? floor_khz - 1 : 0, true);
	if (min_khz < floor_khz)
		min_khz = policy->cpuinfo.max_freq;
	if (step < 0) {
		base = cur_khz ? min(cur_khz, top_khz) : top_khz;
		next = apple_clpc_step_khz(policy, base, false);
		if (next < min_khz)
			next = min_khz;
		return min(next, top_khz);
	}
	if (step > 0) {
		if (!cur_khz)
			return 0;
		next = apple_clpc_step_khz(policy, cur_khz, true);
		return next >= top_khz ? 0 : next;
	}
	return cur_khz ? min(cur_khz, top_khz) : 0;
}

static bool apple_clpc_slow_cluster_saturated(const struct apple_clpc_cluster *cl)
{
	if (!cl->win_online)
		return false;
	return cl->all_core_held ||
	       cl->win_nbusy * 100 >= cl->win_online * APPLE_CLPC_SLOW_SAT_PCT;
}

/*
 * Cap any cluster with a configured slow-cluster ceiling outside the
 * low-power profile only while it is near saturation across the 100 ms window
 * and a faster cluster is also busy across that 100 ms window. Both
 * slow-cluster-only workloads (faster clusters idle) and partial slow-cluster
 * workloads (e.g. 4P+2E or 3P+3E) stay uncapped.
 */
static void apple_clpc_e_cap_snap(struct apple_clpc *clpc,
				  const struct apple_clpc_policy_snap *snap)
{
	unsigned int i, j;

	if (clpc->nr_clusters < 2)
		return;
	for (i = 0; i < clpc->nr_clusters; i++) {
		struct apple_clpc_cluster *cl = &clpc->clusters[i];
		bool faster_busy = false;

		if (!snap[i].valid || !cl->slow_busy_khz)
			continue;
		if (!apple_clpc_slow_cluster_saturated(cl))
			continue;
		for (j = 0; j < clpc->nr_clusters; j++) {
			struct apple_clpc_cluster *other = &clpc->clusters[j];

			if (j == i || !snap[j].valid)
				continue;
			if (snap[j].max_freq <= snap[i].max_freq)
				continue;
			if (other->win_nbusy || other->all_core_held) {
				faster_busy = true;
				break;
			}
		}
		if (!faster_busy)
			continue;
		if (!cl->max_khz || cl->slow_busy_khz < cl->max_khz)
			cl->max_khz = cl->slow_busy_khz;
	}
}

static void __maybe_unused apple_clpc_e_cap(struct apple_clpc *clpc,
					    struct cpufreq_policy *const *policy)
{
	struct apple_clpc_policy_snap snap[APPLE_CLPC_MAX_CLUSTERS] = {};
	unsigned int i;

	for (i = 0; i < clpc->nr_clusters; i++) {
		if (!policy[i])
			continue;
		snap[i].valid = true;
		snap[i].max_freq = policy[i]->cpuinfo.max_freq;
	}
	apple_clpc_e_cap_snap(clpc, snap);
}

/*
 * The platform profile's ceilings and optional board DT all-core/sustained
 * limits. In the low-power profile every cluster stays at or below
 * apple_clpc_low_power_top_khz(). When @low_power_mw is set, each new power
 * reading above it takes one step: off the GPU's cap while the GPU is active
 * and above its lowest cap, otherwise one table step off one busy cluster
 * (power_busy >= APPLE_CLPC_BUSY_PCT, never stepping onto the cluster's lowest
 * table row); each reading below 90% of it puts one back, on any capped
 * cluster first, in the order of apple_clpc_steps_first(), then on the GPU's
 * cap. Outside the low-power profile, optional board DT ceilings apply while
 * all online CPUs of a cluster are busy across the 100 ms window (with 200 ms
 * release hysteresis), while a slow cluster is near saturation alongside a
 * busy faster cluster across the 100 ms window (slow-cluster cap), and
 * while all-core load holds a faster cluster (sustained CPU rail power).
 */
static void apple_clpc_profile_limit(struct apple_clpc *clpc)
{
	bool low = READ_ONCE(clpc->low_power);
	unsigned long now = jiffies;
	bool due = !time_before(now, clpc->power_next);
	bool recreated = atomic_xchg(&clpc->policy_recreated, 0) != 0;
	struct apple_clpc_policy_snap snap[APPLE_CLPC_MAX_CLUSTERS] = {};
	unsigned int all_core[APPLE_CLPC_MAX_CLUSTERS] = {};
	unsigned int sustained_top[APPLE_CLPC_MAX_CLUSTERS] = {};
	unsigned int i, cpu, pick_khz = 0, slow = 0;
	bool fresh = false, have_slow = false, any_sustained = false;
	int mw, step = 0, s_step = 0, pick;

	if ((!clpc->low_power_khz && !clpc->has_all_core) || (!due && !recreated))
		return;
	if (due) {
		clpc->power_next = now + msecs_to_jiffies(APPLE_CLPC_POWER_MS);
		if (apple_clpc_power_limited(clpc) != clpc->energy_in_limit) {
			clpc->energy_valid = false;
			clpc->energy_mw = -1;
			clpc->energy_in_limit = apple_clpc_power_limited(clpc);
		}
		if (apple_clpc_power_limited(clpc)) {
			int smc_mw = clpc->smc_np ? apple_clpc_read_power(clpc) : -ENODEV;
			int hw_mw = clpc->nr_energy_regs ? apple_clpc_read_energy_mw(clpc) :
							   -ENODEV;
			bool smc_fresh = smc_mw >= 0 && smc_mw != clpc->smc_power_mw;

			clpc->power_reads++;
			clpc->smc_power_mw = smc_mw;
			clpc->energy_mw = hw_mw >= 0 ? hw_mw : -1;
			step = apple_clpc_power_step(hw_mw, smc_mw, smc_fresh,
						     clpc->low_power_mw, &mw, &fresh);
			if (fresh)
				clpc->power_updates++;
			clpc->power_mw = mw;
		} else {
			clpc->smc_power_mw = -1;
		}
		step = apple_clpc_gpu_cap_down(clpc, step);
	}
	for (i = 0; i < clpc->nr_clusters; i++) {
		struct apple_clpc_cluster *cl = &clpc->clusters[i];
		unsigned int target_khz = clpc->low_power_khz;
		struct cpufreq_policy *policy;
		bool active;

		if (due) {
			if (clpc->has_all_core)
				apple_clpc_sample_all_core_window(clpc, cl, now, low);
			if (fresh && clpc->power_wall) {
				cl->power_busy = apple_clpc_busy_since(cl, clpc->power_wall,
								       clpc->power_idle);
			} else if (!low && clpc->power_wall) {
				/* The next low-power reading starts a fresh window. */
				cl->power_busy = 0;
				for_each_cpu(cpu, cl->cpus)
					clpc->power_wall[cpu] = 0;
			}
		}
		scoped_guard(mutex, &clpc->qos_lock) {
			if (cl->max_qos_reset) {
				cl->max_qos_reset = false;
				cl->max_khz = 0;
				cl->power_khz = 0;
				cl->all_core_held = false;
			}
		}
		policy = apple_clpc_cluster_policy_get(cl);
		if (!policy)
			continue;
		if (clpc->low_power_capacity_ceiling && apple_clpc_power_limited(clpc))
			target_khz = apple_clpc_cluster_low_power_khz(target_khz,
								      cl->capacity_dmips,
								      clpc->max_capacity_dmips);

		down_read(&policy->rwsem);
		active = !policy_is_inactive(policy);
		if (active) {
			cl->top_khz = apple_clpc_low_power_top_khz(policy, target_khz);
			if (!low) {
				all_core[i] = apple_clpc_all_core_khz(cl);
				cl->max_khz = all_core[i];
			} else {
				cl->power_khz = 0;
				if (!cl->max_khz || !clpc->low_power_mw ||
				    cl->max_khz > cl->top_khz)
					cl->max_khz = cl->top_khz;
			}
			snap[i].valid = true;
			snap[i].min_freq = policy->cpuinfo.min_freq;
			snap[i].max_freq = policy->cpuinfo.max_freq;
			snap[i].down_khz = apple_clpc_step_khz(policy, cl->max_khz, false);
			snap[i].up_khz = apple_clpc_step_khz(policy, cl->max_khz, true);
		}
		up_read(&policy->rwsem);
		cpufreq_cpu_put(policy);
	}
	pick = apple_clpc_pick_profile_step_snap(clpc, snap, step, &pick_khz);
	if (pick >= 0)
		clpc->clusters[pick].max_khz = pick_khz;
	else if (step > 0)
		apple_clpc_gpu_cap_up(clpc);
	if (low)
		clpc->sustained_power_mw = -1;
	if (!low && clpc->has_all_core) {
		if (due) {
			if (clpc->nr_clusters >= 2 && snap[0].valid) {
				have_slow = true;
				for (i = 0; i < clpc->nr_clusters; i++) {
					if (!snap[i].valid) {
						have_slow = false;
						break;
					}
					if (snap[i].max_freq < snap[slow].max_freq)
						slow = i;
				}
			}
			for (i = 0; i < clpc->nr_clusters; i++) {
				struct apple_clpc_cluster *cl = &clpc->clusters[i];

				if (!snap[i].valid || (have_slow && i == slow))
					continue;
				sustained_top[i] =
					apple_clpc_sustained_top_khz(cl, all_core[i],
								     snap[i].max_freq);
			}
			any_sustained = apple_clpc_sustained_poll_needed(clpc, sustained_top);
			if (any_sustained) {
				mw = apple_clpc_read_sustained_power(clpc);
				clpc->power_reads++;
				/*
				 * Skip unchanged readings on purpose, matching the
				 * low-power loop: SMC power keys refresh more slowly
				 * than the 100 ms tick, so stepping on a repeated
				 * value would step again before the reading reflects
				 * the previous frequency change.
				 */
				if (mw >= 0 && mw != clpc->sustained_power_mw) {
					clpc->power_updates++;
					s_step = apple_clpc_sustained_step_dir(mw,
									       clpc->sustained_mw);
				}
				clpc->sustained_power_mw = mw;
				for (i = 0; i < clpc->nr_clusters; i++) {
					struct apple_clpc_cluster *cl = &clpc->clusters[i];
					struct cpufreq_policy *policy;
					unsigned int floor;

					if (!snap[i].valid || (have_slow && i == slow)) {
						cl->power_khz = 0;
						continue;
					}
					policy = apple_clpc_cluster_policy_get(cl);
					if (!policy) {
						cl->power_khz = 0;
						continue;
					}
					down_read(&policy->rwsem);
					if (!policy_is_inactive(policy)) {
						floor = cl->sustained_min_khz ?:
							max(clpc->low_power_khz,
							    policy->cpuinfo.max_freq / 2);
						cl->power_khz =
							apple_clpc_sustained_step(policy,
										  cl->power_khz,
										  sustained_top[i],
										  floor, s_step);
					} else {
						cl->power_khz = 0;
					}
					up_read(&policy->rwsem);
					cpufreq_cpu_put(policy);
					if (cl->power_khz &&
					    (!cl->max_khz || cl->power_khz < cl->max_khz))
						cl->max_khz = cl->power_khz;
				}
			} else {
				for (i = 0; i < clpc->nr_clusters; i++)
					clpc->clusters[i].power_khz = 0;
				clpc->sustained_power_mw = -1;
			}
		} else {
			for (i = 0; i < clpc->nr_clusters; i++) {
				struct apple_clpc_cluster *cl = &clpc->clusters[i];

				if (snap[i].valid && cl->power_khz &&
				    (!cl->max_khz || cl->power_khz < cl->max_khz))
					cl->max_khz = cl->power_khz;
			}
		}
		apple_clpc_e_cap_snap(clpc, snap);
	}
	scoped_guard(mutex, &clpc->qos_lock) {
		for (i = 0; i < clpc->nr_clusters; i++) {
			struct apple_clpc_cluster *cl = &clpc->clusters[i];

			if (!snap[i].valid) {
				/*
				 * An offline cluster still holds its policy QoS
				 * request; withdraw it when leaving low power so
				 * reactivation does not inherit a stale ceiling.
				 * If a CPU in the cluster is already online while
				 * the policy is still inactive (CLPC cpuhp ran
				 * before cpufreq online), keep retrying until
				 * the policy activates.
				 */
				if (!low) {
					cl->max_khz = 0;
					cl->power_khz = 0;
					cl->all_core_held = false;
					if (freq_qos_request_active(&cl->max_qos) &&
					    freq_qos_update_request(&cl->max_qos,
								    FREQ_QOS_MAX_DEFAULT_VALUE) < 0)
						clpc->update_errors++;
				} else if (cpumask_intersects(cl->cpus, cpu_online_mask)) {
					atomic_set(&clpc->policy_recreated, 1);
				}
				continue;
			}
			if (clpc->policy_nb_added && !freq_qos_request_active(&cl->max_qos)) {
				struct cpufreq_policy *policy = apple_clpc_cluster_policy_get(cl);

				if (policy) {
					if (freq_qos_add_request(&policy->constraints, &cl->max_qos,
								 FREQ_QOS_MAX,
								 FREQ_QOS_MAX_DEFAULT_VALUE) < 0)
						clpc->update_errors++;
					cpufreq_cpu_put(policy);
				}
			}
			if (freq_qos_request_active(&cl->max_qos) &&
			    freq_qos_update_request(&cl->max_qos, cl->max_khz ?:
						    FREQ_QOS_MAX_DEFAULT_VALUE) < 0)
				clpc->update_errors++;
		}
	}
}

static int apple_clpc_floor_update(struct apple_clpc *clpc, u32 floor)
{
#if IS_BUILTIN(CONFIG_KUNIT) && !defined(MODULE)
	KUNIT_STATIC_STUB_REDIRECT(apple_clpc_floor_update, clpc, floor);
#endif
	return apple_pmc_floor_update(clpc->pmc, clpc->agent, clpc->mask, floor);
}

static u64 apple_clpc_cpg_readq(void __iomem *reg)
{
#if IS_BUILTIN(CONFIG_KUNIT) && !defined(MODULE)
	KUNIT_STATIC_STUB_REDIRECT(apple_clpc_cpg_readq, reg);
#endif
	return readq(reg);
}

static void apple_clpc_cpg_writeq(u64 val, void __iomem *reg)
{
#if IS_BUILTIN(CONFIG_KUNIT) && !defined(MODULE)
	KUNIT_STATIC_STUB_REDIRECT(apple_clpc_cpg_writeq, val, reg);
#endif
	writeq(val, reg);
}

static void apple_clpc_cpg_keepalive_set(struct apple_clpc *clpc,
					 bool active, bool force)
{
	u64 want = active ? APPLE_CLPC_CPG_PERF_BIT : 0;
	bool changed = false;
	unsigned int i;

	if (!clpc->nr_cpg_regs)
		return;
	if (!force && clpc->cpg_keepalive_synced &&
	    clpc->cpg_keepalive_active == active)
		return;

	for (i = 0; i < clpc->nr_cpg_regs; i++) {
		u64 val = apple_clpc_cpg_readq(clpc->cpg_regs[i]);

		if ((val & APPLE_CLPC_CPG_PERF_BIT) != want) {
			apple_clpc_cpg_writeq((val & ~APPLE_CLPC_CPG_PERF_BIT) | want,
					      clpc->cpg_regs[i]);
			changed = true;
		}
	}

	if (changed)
		WRITE_ONCE(clpc->cpg_keepalive_transitions,
			   clpc->cpg_keepalive_transitions + 1);
	WRITE_ONCE(clpc->cpg_keepalive_active, active);
	clpc->cpg_keepalive_synced = true;
}

static void apple_clpc_cpg_keepalive_sync(struct apple_clpc *clpc,
					  unsigned int dcs_state)
{
	apple_clpc_cpg_keepalive_set(clpc, dcs_state >= 1, false);
}

static void apple_clpc_cpg_unmap(void *data)
{
	iounmap((__force void __iomem *)data);
}

static void apple_clpc_cpg_init(struct apple_clpc *clpc)
{
	struct device_node *np = clpc->dev->of_node;
	int count, i;

	count = of_property_count_elems_of_size(np, "apple,cpg-keepalive-regs",
						sizeof(u64));
	if (count <= 0)
		return;
	if (count & 1) {
		dev_warn(clpc->dev,
			 "apple,cpg-keepalive-regs must contain address/size pairs\n");
		return;
	}

	for (i = 0; i < count && clpc->nr_cpg_regs < APPLE_CLPC_MAX_CLUSTERS; i += 2) {
		u64 addr, size;
		void __iomem *reg;

		if (of_property_read_u64_index(np, "apple,cpg-keepalive-regs",
					       i, &addr) ||
		    of_property_read_u64_index(np, "apple,cpg-keepalive-regs",
					       i + 1, &size))
			break;
		if (!addr || !IS_ALIGNED(addr, sizeof(u64)) || size < sizeof(u64)) {
			dev_warn(clpc->dev,
				 "ignoring invalid CPG keep-alive entry %d (%#llx, %#llx)\n",
				 i / 2, addr, size);
			continue;
		}
		reg = ioremap_np(addr, size) ?: ioremap(addr, size);
		if (!reg) {
			dev_warn(clpc->dev,
				 "failed to map CPG keep-alive register %#llx\n",
				 addr);
			continue;
		}
		if (devm_add_action_or_reset(clpc->dev, apple_clpc_cpg_unmap,
					     (__force void *)reg))
			continue;
		clpc->cpg_regs[clpc->nr_cpg_regs++] = reg;
	}
}

static void apple_clpc_sample(struct apple_clpc *clpc)
{
	unsigned int demand[APPLE_CLPC_RAILS] = {};
	unsigned int state[APPLE_CLPC_RAILS] = {};
	unsigned long now = jiffies;
	unsigned int i, rail;
	u32 reason = 0, floor = 0;
	bool ramping = false;
	bool ane_running = false;

	apple_clpc_seed_wake(clpc);
	clpc->samples++;
	if (!cpumask_equal(clpc->covered, cpu_possible_mask) &&
	    (!clpc->has_pmc || time_after_eq(now, clpc->next_scan))) {
		apple_clpc_find_clusters(clpc);
		clpc->next_scan = now + HZ;
	}

	if (clpc->has_pmc) {
		for (i = 0; i < clpc->nr_clusters; i++) {
			struct apple_clpc_cluster *cl = &clpc->clusters[i];

			apple_clpc_sample_cluster(clpc, cl);
			/* A busy cluster may ask on a later sample. */
			ramping |= cl->busy >= APPLE_CLPC_BUSY_PCT;
			for (rail = 0; rail < APPLE_CLPC_RAILS; rail++)
				demand[rail] = max(demand[rail], cl->request[rail]);
		}
		for (rail = 0; rail < APPLE_CLPC_RAILS; rail++)
			if (demand[rail])
				reason |= APPLE_CLPC_REASON_CPU;
		if (apple_clpc_gpu_input_demand(clpc->hw, clpc->gpu, demand))
			reason |= APPLE_CLPC_REASON_HOST_GPU;
		if (apple_clpc_ane_input_demand(clpc, demand, &ane_running))
			reason |= APPLE_CLPC_REASON_ANE;
		/*
		 * GPU and ANE work in flight together share the fabric: outside
		 * the low-power profile, lift it to the top state the GPU ladder
		 * may use, whatever share of the GPU is busy. A request that
		 * finished before this sample does not overlap the GPU work.
		 */
		if ((reason & APPLE_CLPC_REASON_HOST_GPU) && ane_running &&
		    !READ_ONCE(clpc->low_power))
			demand[APPLE_CLPC_SOC] =
				max(demand[APPLE_CLPC_SOC],
				    (unsigned int)clpc->hw->gpu_max[APPLE_CLPC_SOC]);
		apple_clpc_ane_cluster(clpc, reason & APPLE_CLPC_REASON_ANE, now);
		if (clpc->gpu_pmgr) {
			/* Both run every sample: each tracks state across samples. */
			bool late = time_after(now, clpc->gpu_sampled +
						    msecs_to_jiffies(2 * APPLE_CLPC_SAMPLE_MS));
			bool dense = apple_clpc_gpu_dense(clpc, late);
			bool streaming = apple_clpc_gpu_streaming(clpc, now);

			if (streaming || dense) {
				bool released = apple_clpc_gpu_limited(clpc, now);

				apple_clpc_gpu_floor_count(clpc, released);
				if (!released) {
					reason |= streaming ? APPLE_CLPC_REASON_STREAMING_GPU :
							      APPLE_CLPC_REASON_DENSE_GPU;
					if (streaming)
						clpc->gpu_streaming_samples++;
					else
						clpc->gpu_dense_samples++;
					for (rail = 0; rail < APPLE_CLPC_RAILS; rail++)
						demand[rail] = max(demand[rail],
								   clpc->hw->gpu[rail]);
				}
			}
		}

		for (rail = 0; rail < APPLE_CLPC_RAILS; rail++)
			state[rail] = apple_clpc_vote(&clpc->vote[rail], demand[rail],
						      now);

		floor = apple_clpc_floor(clpc, state);
		for (rail = 0; rail < APPLE_CLPC_RAILS; rail++)
			if (state[rail] > demand[rail])
				reason |= APPLE_CLPC_REASON_HOLD;
		clpc->last_floor = floor;
		clpc->last_reason = reason;
		clpc->last_vote_ns = ktime_get_mono_fast_ns();
		if (apple_clpc_floor_update(clpc, floor))
			clpc->update_errors++;
		else
			apple_clpc_cpg_keepalive_sync(clpc, state[APPLE_CLPC_DCS]);
	}

	apple_clpc_profile_limit(clpc);

	/*
	 * Sample on time while graphics is powered (to see it power off), while
	 * a dense GPU submission streak is building, while a board ceiling is
	 * held, and in low power when an SMC package power target is active. A
	 * static ceiling is applied synchronously on profile change and a High
	 * Power only profile has nothing to poll at idle, so both stay
	 * deferrable. A busy CPU cluster building its streak is sampled on time
	 * too.
	 */
	apple_clpc_queue(clpc, !floor && !ramping && !clpc->cpg_keepalive_active &&
			 !clpc->gpu_on && !clpc->gpu_dense_streak &&
			 !READ_ONCE(clpc->ane_qos_khz) &&
			 !apple_clpc_board_limited(clpc) &&
			 !apple_clpc_power_limited(clpc));
}

static void apple_clpc_run(struct apple_clpc *clpc)
{
	mutex_lock(&clpc->sample_lock);
	if (!READ_ONCE(clpc->stopped))
		apple_clpc_sample(clpc);
	mutex_unlock(&clpc->sample_lock);
}

static void apple_clpc_work(struct work_struct *work)
{
	apple_clpc_run(container_of(to_delayed_work(work), struct apple_clpc, work));
}

static void apple_clpc_idle_work(struct work_struct *work)
{
	apple_clpc_run(container_of(to_delayed_work(work), struct apple_clpc, idle_work));
}

/*
 * apple,cpu-busy-floor: the DCS and fabric states, in that order, for a CPU
 * cluster busy in the top quarter of its frequency range outside the low-power
 * profile, where the board's measurement differs from the SoC's table. A bad
 * value costs the override, not the driver.
 */
static void apple_clpc_cpu_top_init(struct apple_clpc *clpc)
{
	u32 top[APPLE_CLPC_RAILS];
	unsigned int rail;
	int ret;

	if (!of_property_present(clpc->dev->of_node, "apple,cpu-busy-floor"))
		return;
	ret = of_property_read_u32_array(clpc->dev->of_node, "apple,cpu-busy-floor",
					 top, APPLE_CLPC_RAILS);
	for (rail = 0; !ret && rail < APPLE_CLPC_RAILS; rail++)
		if (top[rail] > 0xf)
			ret = -ERANGE;
	if (ret || of_property_count_u32_elems(clpc->dev->of_node,
					       "apple,cpu-busy-floor") != APPLE_CLPC_RAILS) {
		dev_warn(clpc->dev, "invalid apple,cpu-busy-floor; using the SoC's states\n");
		return;
	}
	for (rail = 0; rail < APPLE_CLPC_RAILS; rail++)
		clpc->cpu_top[rail] = top[rail];
	clpc->cpu_top_set = true;
	dev_info(clpc->dev, "busy CPU floor: DCS %u, fabric %u\n",
		 clpc->cpu_top[APPLE_CLPC_DCS], clpc->cpu_top[APPLE_CLPC_SOC]);
}

static int apple_clpc_status_show(struct seq_file *s, void *unused)
{
	struct apple_clpc *clpc = s->private;
	unsigned int i, rail;

	if (clpc->has_pmc) {
		seq_printf(s, "agent: %u floor: %#010x (saved %#010x)\n", clpc->agent,
			   apple_pmc_floor_read(clpc->pmc, clpc->agent),
			   clpc->saved_floor);
		for (rail = 0; rail < APPLE_CLPC_RAILS; rail++)
			seq_printf(s, "%s: rail %u state %u enabled %u map %u,%u,%u,%u\n",
				   rail == APPLE_CLPC_DCS ? "dcs" : "soc",
				   clpc->hw->rail[rail], clpc->vote[rail].state,
				   apple_pmc_voter_enabled(clpc->pmc, clpc->agent,
							   clpc->hw->rail[rail]),
				   apple_clpc_cpu_state(clpc, rail, 0),
				   apple_clpc_cpu_state(clpc, rail, 1),
				   apple_clpc_cpu_state(clpc, rail, 2),
				   apple_clpc_cpu_state(clpc, rail, 3));
		seq_printf(s, "last_vote: %#x reason_bits %#x sampled_ns %llu (cpu=1 host_gpu=2 streaming_gpu=4 dense_gpu=8 hold=16 ane=32)\n",
			   READ_ONCE(clpc->last_floor), READ_ONCE(clpc->last_reason),
			   READ_ONCE(clpc->last_vote_ns));
	}
	if (clpc->gpu) {
		struct apple_clpc_gpu *gpu = clpc->gpu;
		unsigned int busy, level;
		unsigned long flags;
		u64 updated, sequence;
		bool active = apple_clpc_gpu_active(gpu, &updated, &sequence);
		bool busy_valid;

		/* Show the level the last sample chose; reading must not move it. */
		spin_lock_irqsave(&gpu->lock, flags);
		busy = gpu->busy;
		busy_valid = gpu->busy_valid;
		level = gpu->level;
		spin_unlock_irqrestore(&gpu->lock, flags);
		if (clpc->hw->gpu_busy[APPLE_CLPC_DCS][APPLE_CLPC_LEVELS - 1])
			seq_printf(s, "host_gpu busy: %u permille (%s) level %u\n",
				   busy, busy_valid ? "reported" : "none", level);
		else
			seq_printf(s, "host_gpu busy: %u permille (%s)\n",
				   busy, busy_valid ? "reported" : "none");
		seq_printf(s, "host_gpu: active %u request_ns %llu sequence %llu\n",
			   active, updated, sequence);
	}
	if (clpc->ane) {
		struct apple_clpc_ane *ane = clpc->ane;
		unsigned long flags;
		u64 updated, sequence;
		bool active;

		spin_lock_irqsave(&ane->lock, flags);
		active = ane->active;
		updated = ane->updated_ns;
		sequence = ane->sequence;
		spin_unlock_irqrestore(&ane->lock, flags);
		seq_printf(s, "ane: active %u request_ns %llu sequence %llu\n",
			   active, updated, sequence);
	}
	seq_printf(s, "samples: %lu update errors: %lu\n", clpc->samples,
		   clpc->update_errors);
	if (clpc->nr_cpg_regs)
		seq_printf(s, "cpg_keepalive: active=%u transitions=%llu\n",
			   READ_ONCE(clpc->cpg_keepalive_active),
			   READ_ONCE(clpc->cpg_keepalive_transitions));
	if (clpc->low_power_khz || clpc->has_all_core) {
		int power_mw = clpc->power_mw;
		int energy_mw = clpc->energy_mw;

		if ((clpc->low_power_khz && !clpc->low_power_mw &&
		     clpc->smc_np && clpc->power_key) ||
		    (!apple_clpc_power_limited(clpc) && clpc->nr_energy_regs)) {
			mutex_lock(&clpc->sample_lock);
			if (!READ_ONCE(clpc->stopped)) {
				if (clpc->low_power_khz && !clpc->low_power_mw &&
				    clpc->smc_np && clpc->power_key) {
					int mw = apple_clpc_read_power(clpc);

					if (mw >= 0)
						power_mw = mw;
				}
				if (!apple_clpc_power_limited(clpc) &&
				    clpc->nr_energy_regs) {
					int mw = apple_clpc_read_energy_mw(clpc);

					if (mw >= 0) {
						clpc->energy_mw = mw;
						energy_mw = mw;
					}
				}
			}
			mutex_unlock(&clpc->sample_lock);
		}
		seq_printf(s, "profile: %s power %d mW (%lu new of %lu readings) ceilings (kHz):",
			   clpc->profile == PLATFORM_PROFILE_LOW_POWER ? "low-power" :
			   clpc->profile == PLATFORM_PROFILE_PERFORMANCE ? "performance" :
			   "balanced", power_mw, clpc->power_updates, clpc->power_reads);
		for (i = 0; i < clpc->nr_clusters; i++)
			seq_printf(s, " cpu%u %u", clpc->clusters[i].policy_cpu,
				   clpc->clusters[i].max_khz);
		seq_puts(s, "\n");
		if (clpc->smc_np && clpc->low_power_khz && clpc->power_key)
			seq_printf(s, "power key %c%c%c%c target %u mW gpu cap %u mW\n",
				   (char)(clpc->power_key >> 24), (char)(clpc->power_key >> 16),
				   (char)(clpc->power_key >> 8), (char)clpc->power_key,
				   clpc->low_power_mw,
				   clpc->gpu ? READ_ONCE(clpc->gpu->cap_mw) : 0);
		if (clpc->smc_np && clpc->sustained_mw && clpc->nr_sustained_keys) {
			seq_puts(s, "sustained keys");
			for (i = 0; i < clpc->nr_sustained_keys; i++) {
				smc_key k = clpc->sustained_keys[i];

				seq_printf(s, " %c%c%c%c", (char)(k >> 24), (char)(k >> 16),
					   (char)(k >> 8), (char)k);
			}
			seq_printf(s, " target %u mW last %d mW\n",
				   clpc->sustained_mw, clpc->sustained_power_mw);
		}
		if (clpc->nr_energy_regs)
			seq_printf(s, "energy monitor: %d mW (%u windows, %u pJ/tick) gpu power %u mW\n",
				   energy_mw, clpc->nr_energy_regs,
				   clpc->energy_pj_per_tick,
				   clpc->gpu ? READ_ONCE(clpc->gpu->power_mw) : 0);
	}
	if (clpc->high_power || clpc->low_power_notice)
		seq_printf(s, "smc power mode: high power %s, low power %s (%u records sent)\n",
			   clpc->high_power_sent ? "on" : "off",
			   clpc->low_power_sent ? "on" : "off", clpc->zetm_seq);
	if (clpc->gpu_pmgr) {
		seq_printf(s, "gpu: powered %u for %u ms, pmp limited ", clpc->gpu_on,
			   clpc->gpu_on ? jiffies_to_msecs(jiffies - clpc->gpu_on_since) : 0);
		if (clpc->gpu_limited)
			seq_printf(s, "%u ms ago\n",
				   jiffies_to_msecs(jiffies - clpc->gpu_limited_at));
		else
			seq_puts(s, "never\n");
		seq_printf(s, "gpu floor releases: %lu returns: %lu\n",
			   clpc->gpu_floor_releases, clpc->gpu_floor_returns);
		seq_printf(s, "gpu floor samples: streaming %lu dense %lu\n",
			   clpc->gpu_streaming_samples, clpc->gpu_dense_samples);
		seq_printf(s, "gpu read errors: %lu\n", clpc->gpu_read_errors);
	}
	if (clpc->has_pmc) {
		for (i = 0; i < clpc->nr_clusters; i++)
			seq_printf(s, "cluster cpu%u: busy %u%% level %u%% -> dcs %u soc %u\n",
				   clpc->clusters[i].policy_cpu, clpc->clusters[i].busy,
				   clpc->clusters[i].level,
				   clpc->clusters[i].request[APPLE_CLPC_DCS],
				   clpc->clusters[i].request[APPLE_CLPC_SOC]);
	}

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(apple_clpc_status);

static int apple_clpc_ane_states_show(struct seq_file *s, void *unused)
{
	struct apple_clpc *clpc = s->private;

	guard(mutex)(&clpc->sample_lock);
	seq_printf(s, "%u %u\n", clpc->ane_states[APPLE_CLPC_DCS],
		   clpc->ane_states[APPLE_CLPC_SOC]);
	return 0;
}

static int apple_clpc_ane_states_open(struct inode *inode, struct file *file)
{
	return single_open(file, apple_clpc_ane_states_show, inode->i_private);
}

/* The top measured CPU/GPU states bound the rail's supported range. */
static void apple_clpc_ane_states_set(struct apple_clpc *clpc, const int *states)
{
	unsigned int rail, top;

	for (rail = 0; rail < APPLE_CLPC_RAILS; rail++) {
		top = max(clpc->hw->map[rail][APPLE_CLPC_LEVELS - 1], clpc->hw->gpu[rail]);
		clpc->ane_states[rail] = clamp(states[rail], 0, (int)top);
	}
}

static ssize_t apple_clpc_ane_states_write(struct file *file, const char __user *buf,
					   size_t count, loff_t *ppos)
{
	struct apple_clpc *clpc = ((struct seq_file *)file->private_data)->private;
	char text[48], extra;
	int states[APPLE_CLPC_RAILS];

	if (!count || count >= sizeof(text))
		return -EINVAL;
	if (copy_from_user(text, buf, count))
		return -EFAULT;
	text[count] = '\0';
	if (sscanf(text, "%d %d %c", &states[APPLE_CLPC_DCS],
		   &states[APPLE_CLPC_SOC], &extra) != 2)
		return -EINVAL;
	guard(mutex)(&clpc->sample_lock);
	apple_clpc_ane_states_set(clpc, states);
	if (!READ_ONCE(clpc->stopped))
		mod_delayed_work(system_freezable_power_efficient_wq, &clpc->work, 0);
	return count;
}

static const struct file_operations apple_clpc_ane_states_fops = {
	.owner = THIS_MODULE,
	.open = apple_clpc_ane_states_open,
	.read = seq_read,
	.write = apple_clpc_ane_states_write,
	.llseek = seq_lseek,
	.release = single_release,
};

static void apple_clpc_free_clusters(struct apple_clpc *clpc)
{
	unsigned int i;

	for (i = 0; i < APPLE_CLPC_MAX_CLUSTERS; i++)
		free_cpumask_var(clpc->clusters[i].cpus);
	free_cpumask_var(clpc->covered);
}

/* Stop sampling and give the floor back, before suspend and on removal. */
static void apple_clpc_halt(struct apple_clpc *clpc)
{
	unsigned int rail, i, cpu;

	/*
	 * Each pass queues one of the two works (or arms per-CPU deferrable
	 * timers) unless stopped. Cancel any in-flight pass first, drain every
	 * per-CPU idle timer so none can re-queue work, then cancel once more.
	 */
	WRITE_ONCE(clpc->stopped, true);
	atomic_set(&clpc->idle_armed, APPLE_CLPC_IDLE_OFF);
	cancel_delayed_work_sync(&clpc->work);
	cancel_delayed_work_sync(&clpc->idle_work);
	if (clpc->idle_timers) {
		scoped_guard(mutex, &clpc->idle_lock) {
			for_each_possible_cpu(cpu) {
				struct apple_clpc_idle_timer *t =
					per_cpu_ptr(clpc->idle_timers, cpu);

				timer_delete_sync(&t->timer);
			}
		}
	}
	for (i = 0; i < 2; i++) {
		cancel_delayed_work_sync(&clpc->work);
		cancel_delayed_work_sync(&clpc->idle_work);
	}
	if (clpc->has_pmc)
		apple_pmc_floor_update(clpc->pmc, clpc->agent, clpc->mask,
				       clpc->saved_floor);
	apple_clpc_cpg_keepalive_set(clpc, false, true);
	clpc->cpg_keepalive_synced = false;
	for (rail = 0; rail < APPLE_CLPC_RAILS; rail++)
		clpc->vote[rail].state = 0;
	mutex_lock(&clpc->qos_lock);
	if (clpc->ane_qos_khz && freq_qos_request_active(&clpc->ane_qos) &&
	    freq_qos_update_request(&clpc->ane_qos, FREQ_QOS_MIN_DEFAULT_VALUE) >= 0)
		WRITE_ONCE(clpc->ane_qos_khz, 0);
	mutex_unlock(&clpc->qos_lock);
	clpc->ane_until = jiffies;
}

static int apple_clpc_send_mode(struct apple_clpc *clpc, bool low, bool high);

static void apple_clpc_stop(void *data)
{
	struct apple_clpc *clpc = data;
	unsigned int i;

	mutex_lock(&apple_clpc_clients_lock);
	if (clpc->list.next && !list_empty(&clpc->list))
		list_del_init(&clpc->list);
	dev_set_drvdata(clpc->dev, NULL);
	mutex_unlock(&apple_clpc_clients_lock);
	if (clpc->gpu) {
		unsigned long flags;

		spin_lock_irqsave(&clpc->gpu->lock, flags);
		clpc->gpu->wake = NULL;
		spin_unlock_irqrestore(&clpc->gpu->lock, flags);
	}
	apple_clpc_ane_detach(clpc->ane);
	debugfs_remove_recursive(clpc->debugfs);
	WRITE_ONCE(clpc->stopped, true);
	atomic_set(&clpc->idle_armed, APPLE_CLPC_IDLE_OFF);
	if (clpc->cpuhp_added) {
		cpuhp_state_remove_instance_nocalls(apple_clpc_cpuhp_state,
						    &clpc->cpuhp_node);
		clpc->cpuhp_added = false;
	}
	apple_clpc_halt(clpc);
	/*
	 * The GPU's reference outlives this device: with the loop halted nothing
	 * steps the cap again, so drop it rather than leave the last one held.
	 */
	if (clpc->gpu) {
		WRITE_ONCE(clpc->gpu->cap_mw, 0);
		WRITE_ONCE(clpc->gpu->cap_level, 0);
	}
	/* The SMC keeps this mode after the driver's profile state is gone. */
	mutex_lock(&clpc->sample_lock);
	if ((clpc->high_power && clpc->high_power_sent) ||
	    (clpc->low_power_notice && clpc->low_power_sent))
		apple_clpc_send_mode(clpc, false, false);
	mutex_unlock(&clpc->sample_lock);
	/* Withdraw all QoS requests while policy_nb still guards against policy teardown. */
	mutex_lock(&clpc->qos_lock);
	if (freq_qos_request_active(&clpc->ane_qos))
		freq_qos_remove_request(&clpc->ane_qos);
	WRITE_ONCE(clpc->ane_qos_khz, 0);
	for (i = 0; i < clpc->nr_clusters; i++) {
		if (freq_qos_request_active(&clpc->clusters[i].max_qos))
			freq_qos_remove_request(&clpc->clusters[i].max_qos);
		clpc->clusters[i].max_qos_reset = false;
	}
	mutex_unlock(&clpc->qos_lock);
	if (clpc->policy_nb_added)
		cpufreq_unregister_notifier(&clpc->policy_nb, CPUFREQ_POLICY_NOTIFIER);
	/* Drain any work a concurrent CPUFREQ_CREATE_POLICY queued before unregistering. */
	cancel_delayed_work_sync(&clpc->work);
	apple_clpc_free_clusters(clpc);
}

/*
 * The ANE cluster floor and the profile ceilings are requests on cpufreq
 * policies, which go away with the cpufreq driver (a module). Withdraw them
 * then; they are added again once a policy covers the CPUs.
 */
static int apple_clpc_policy_notify(struct notifier_block *nb, unsigned long event,
				    void *data)
{
	struct apple_clpc *clpc = container_of(nb, struct apple_clpc, policy_nb);
	struct cpufreq_policy *policy = data;
	unsigned int i;

	if (event == CPUFREQ_CREATE_POLICY) {
		atomic_set(&clpc->policy_recreated, 1);
		if (!READ_ONCE(clpc->stopped))
			mod_delayed_work(system_freezable_power_efficient_wq, &clpc->work, 0);
		return NOTIFY_OK;
	}
	if (event != CPUFREQ_REMOVE_POLICY)
		return NOTIFY_DONE;
	guard(mutex)(&clpc->qos_lock);
	for (i = 0; i < clpc->nr_clusters; i++)
		if (cpumask_intersects(clpc->clusters[i].cpus, policy->related_cpus)) {
			if (freq_qos_request_active(&clpc->clusters[i].max_qos))
				freq_qos_remove_request(&clpc->clusters[i].max_qos);
			clpc->clusters[i].max_qos_reset = true;
		}
	if (clpc->ane_cpu < 0 || !cpumask_test_cpu(clpc->ane_cpu, policy->related_cpus))
		return NOTIFY_OK;
	if (freq_qos_request_active(&clpc->ane_qos))
		freq_qos_remove_request(&clpc->ane_qos);
	WRITE_ONCE(clpc->ane_qos_khz, 0);
	return NOTIFY_OK;
}

/* Called once apple_clpc_stop() is set to undo it. */
static void apple_clpc_policy_nb_register(struct apple_clpc *clpc)
{
	if (clpc->policy_nb_added)
		return;
	clpc->policy_nb.notifier_call = apple_clpc_policy_notify;
	clpc->policy_nb_added = !cpufreq_register_notifier(&clpc->policy_nb,
							   CPUFREQ_POLICY_NOTIFIER);
}

/*
 * The CPU whose frequency the ANE engine speed follows and the floor to hold
 * it at while ANE work is in flight, from the CLPC node's apple,ane-cpu-opp:
 * an OPP of that CPU cluster's table. A CPU that uses the OPP's table, or
 * -ENOENT without the property, -ENODEV when no CPU uses it or it gives no
 * frequency a frequency QoS request can hold (1 kHz to S32_MAX kHz).
 */
static int apple_clpc_ane_cpu_opp(const struct device_node *np, unsigned int *khz)
{
	struct device_node *opp, *table;
	int cpu, found = -ENODEV;
	u64 hz;

	opp = of_parse_phandle(np, "apple,ane-cpu-opp", 0);
	if (!opp)
		return -ENOENT;
	table = of_get_parent(opp);
	if (!table || of_property_read_u64(opp, "opp-hz", &hz) || hz < 1000 ||
	    div_u64(hz, 1000) > S32_MAX)
		goto out;
	for_each_possible_cpu(cpu) {
		struct device_node *cpu_np = of_cpu_device_node_get(cpu);
		struct device_node *cpu_table;
		bool match;

		if (!cpu_np)
			continue;
		cpu_table = of_parse_phandle(cpu_np, "operating-points-v2", 0);
		of_node_put(cpu_np);
		match = cpu_table == table;
		of_node_put(cpu_table);
		if (match) {
			found = cpu;
			*khz = div_u64(hz, 1000);
			break;
		}
	}
out:
	of_node_put(table);
	of_node_put(opp);
	return found;
}

/* The first CPU of /cpus/cpu-map/cluster@index, or -ENODEV. */
static int apple_clpc_cluster_cpu(unsigned int index)
{
	struct device_node *map, *cluster, *core, *cpu;
	char name[16];
	int id = -ENODEV;

	map = of_find_node_by_path("/cpus/cpu-map");
	if (!map)
		return id;
	snprintf(name, sizeof(name), "cluster%u", index);
	cluster = of_get_child_by_name(map, name);
	of_node_put(map);
	if (!cluster)
		return id;
	core = of_get_child_by_name(cluster, "core0");
	of_node_put(cluster);
	if (!core)
		return id;
	cpu = of_parse_phandle(core, "cpu", 0);
	of_node_put(core);
	if (cpu) {
		id = of_cpu_node_to_id(cpu);
		of_node_put(cpu);
	}
	return id;
}

/*
 * macOS tells the SMC its power mode through thermalmonitord's 120-byte zETM
 * record, written at every mode change: a record type (0x1d), a version (1), a
 * count of the writes, zeros, and two floats that are 1.0 while their mode is
 * on and 0.0 otherwise: at byte 76 Low Power Mode, at byte 112 High Power
 * mode. With High Power on, the SMC lets the fans run up to their maximum
 * under a sustained load; in Automatic they level off well below it, whatever
 * the temperature. Each record states the whole mode, so one write carries
 * both. No other SMC key changes with the mode.
 */
#define APPLE_CLPC_ZETM_SIZE		120
#define APPLE_CLPC_ZETM_TYPE		0x1d
#define APPLE_CLPC_ZETM_VERSION		1
#define APPLE_CLPC_ZETM_LOW_POWER	76
#define APPLE_CLPC_ZETM_HIGH_POWER	112
#define APPLE_CLPC_FLOAT_ONE		0x3f800000

static int apple_clpc_send_mode(struct apple_clpc *clpc, bool low, bool high)
{
	u8 rec[APPLE_CLPC_ZETM_SIZE] = { APPLE_CLPC_ZETM_TYPE, APPLE_CLPC_ZETM_VERSION };
	int ret;

	if (!IS_ENABLED(CONFIG_MFD_MACSMC) || !apple_clpc_smc(clpc))
		return -ENODEV;
	rec[2] = ++clpc->zetm_seq;
	put_unaligned_le32(low ? APPLE_CLPC_FLOAT_ONE : 0, rec + APPLE_CLPC_ZETM_LOW_POWER);
	put_unaligned_le32(high ? APPLE_CLPC_FLOAT_ONE : 0, rec + APPLE_CLPC_ZETM_HIGH_POWER);
	ret = apple_smc_write(clpc->smc, SMC_KEY(zETM), rec, sizeof(rec));
	if (ret < 0) {
		dev_warn(clpc->dev, "power mode (low power %s, High Power %s) not sent to the SMC: %d\n",
			 low ? "on" : "off", high ? "on" : "off", ret);
	} else {
		clpc->low_power_sent = low;
		clpc->high_power_sent = high;
	}
	return ret < 0 ? ret : 0;
}

static int apple_clpc_profile_probe(void *drvdata, unsigned long *choices)
{
	const struct apple_clpc *clpc = drvdata;

	/* Low Power also adjusts PMC policy without a CPU ceiling. */
	set_bit(PLATFORM_PROFILE_LOW_POWER, choices);
	set_bit(PLATFORM_PROFILE_BALANCED, choices);
	if (clpc->high_power)
		set_bit(PLATFORM_PROFILE_PERFORMANCE, choices);
	return 0;
}

static int apple_clpc_profile_get(struct device *dev, enum platform_profile_option *profile)
{
	struct apple_clpc *clpc = dev_get_drvdata(dev);

	*profile = READ_ONCE(clpc->profile);
	return 0;
}

static int apple_clpc_profile_set(struct device *dev, enum platform_profile_option profile)
{
	struct apple_clpc *clpc = dev_get_drvdata(dev);
	bool high = clpc->high_power && profile == PLATFORM_PROFILE_PERFORMANCE;
	bool low = clpc->low_power_notice && profile == PLATFORM_PROFILE_LOW_POWER;
	bool low_profile = profile == PLATFORM_PROFILE_LOW_POWER;
	bool need_work, retry;
	unsigned int i;

	mutex_lock(&clpc->sample_lock);
	/*
	 * Performance is macOS's High Power mode, low-power its Low Power Mode,
	 * balanced its Automatic. High Power mode is the SMC's alone, so without
	 * the write the profile change fails; the Low Power notice is advisory,
	 * and the profile's ceilings and limit apply without it.
	 */
	if (high != clpc->high_power_sent || low != clpc->low_power_sent) {
		int ret = apple_clpc_send_mode(clpc, low, high);

		if (ret && high != clpc->high_power_sent) {
			mutex_unlock(&clpc->sample_lock);
			return ret;
		}
	}
	WRITE_ONCE(clpc->profile, profile);
	if (low_profile != clpc->low_power) {
		unsigned int cpu;

		WRITE_ONCE(clpc->low_power, low_profile);
		if (clpc->win_wall)
			for_each_possible_cpu(cpu)
				clpc->win_wall[cpu] = 0;
		for (i = 0; i < clpc->nr_clusters; i++) {
			clpc->clusters[i].max_khz = 0;
			clpc->clusters[i].power_khz = 0;
			clpc->clusters[i].all_core_held = false;
		}
		clpc->power_mw = -1;
		clpc->smc_power_mw = -1;
		clpc->sustained_power_mw = -1;
	}
	/* Apply profile ceilings right away so userspace sees the change immediately. */
	clpc->power_next = jiffies;
	if (!READ_ONCE(clpc->stopped) && clpc->low_power_khz) {
		if (!cpumask_equal(clpc->covered, cpu_possible_mask))
			apple_clpc_find_clusters(clpc);
		apple_clpc_profile_limit(clpc);
	}
	need_work = clpc->has_pmc || apple_clpc_power_limited(clpc) ||
		    !cpumask_equal(clpc->covered, cpu_possible_mask);
	retry = atomic_read(&clpc->policy_recreated) != 0;
	mutex_unlock(&clpc->sample_lock);
	if (!READ_ONCE(clpc->stopped) && (need_work || retry))
		mod_delayed_work(system_freezable_power_efficient_wq, &clpc->work,
				 need_work ? 0 : msecs_to_jiffies(20));
	return 0;
}

static const struct platform_profile_ops apple_clpc_profile_ops = {
	.probe = apple_clpc_profile_probe,
	.profile_get = apple_clpc_profile_get,
	.profile_set = apple_clpc_profile_set,
};

/*
 * Fills @hw->gpu_busy from a DT matrix: APPLE_CLPC_RAILS rows of
 * APPLE_CLPC_LEVELS states, each bounded by the compatible table's rail
 * maximum (and the 4-bit PMC state field).
 */
static int apple_clpc_dt_map(struct apple_clpc_hw *hw, const u32 *cells, int n)
{
	u8 states[APPLE_CLPC_RAILS][APPLE_CLPC_LEVELS];
	unsigned int rail, level;

	if (n != APPLE_CLPC_RAILS * APPLE_CLPC_LEVELS)
		return -EINVAL;
	for (rail = 0; rail < APPLE_CLPC_RAILS; rail++) {
		u32 top = max(max(hw->map[rail][APPLE_CLPC_LEVELS - 1],
				  hw->gpu[rail]),
			      hw->gpu_max[rail]);

		for (level = 0; level < APPLE_CLPC_LEVELS; level++) {
			u32 state = cells[rail * APPLE_CLPC_LEVELS + level];

			if (state > top || state > 15)
				return -EINVAL;
			states[rail][level] = state;
		}
	}
	memcpy(hw->gpu_busy, states, sizeof(states));
	return 0;
}

/* The busy shares from which reported GPU work gets the 2nd, 3rd and top column. */
static int apple_clpc_dt_busy(struct apple_clpc_hw *hw, const u32 *cells, int n)
{
	if (n != 3 || cells[0] > cells[1] || cells[1] > cells[2] || cells[2] > 1000)
		return -EINVAL;
	hw->gpu_busy_mid = cells[0];
	hw->gpu_busy_high = cells[1];
	hw->gpu_busy_top = cells[2];
	return 0;
}

/*
 * Applies parsed DT GPU busy-share cells onto a copy of @soc. Any error in
 * either property warns and leaves @soc unchanged so a malformed optional
 * ladder never aborts CLPC probe.
 */
static bool apple_clpc_dt_apply(struct device *dev,
				const struct apple_clpc_hw *soc,
				struct apple_clpc_hw *out,
				const u32 *states, int n_states,
				const u32 *busy, int n_busy)
{
	int err;

	*out = *soc;
	err = n_states < 0 ? n_states : apple_clpc_dt_map(out, states, n_states);
	if (!err)
		err = n_busy < 0 ? n_busy : apple_clpc_dt_busy(out, busy, n_busy);
	if (err) {
		dev_warn(dev,
			 "ignoring invalid GPU busy-share states in the device tree (%d)\n",
			 err);
		*out = *soc;
		return false;
	}
	return true;
}

/* Reads up to @max cells of @name; returns how many, or an error. */
static int apple_clpc_dt_cells(struct device_node *np, const char *name,
			       u32 *cells, int max)
{
	int n = of_property_count_u32_elems(np, name);

	if (n < 0)
		return n;
	if (n > max)
		return -EOVERFLOW;
	return of_property_read_u32_array(np, name, cells, n) ?: n;
}

/*
 * The compatible's table, with the GPU busy-share memory states the node
 * gives (apple,pmc.yaml). Without those properties, or if they are malformed,
 * the compatible's own table applies unchanged.
 */
static const struct apple_clpc_hw *apple_clpc_dt_hw(struct device *dev,
						    const struct apple_clpc_hw *soc)
{
	u32 states[APPLE_CLPC_RAILS * APPLE_CLPC_LEVELS];
	u32 busy[3];
	struct device_node *np = dev->of_node;
	struct apple_clpc_hw copy, *hw;
	int n_states, n_busy;

	if (!of_property_present(np, "apple,gpu-busy-memory-states") &&
	    !of_property_present(np, "apple,gpu-busy-permille"))
		return soc;
	n_states = apple_clpc_dt_cells(np, "apple,gpu-busy-memory-states",
				       states, ARRAY_SIZE(states));
	n_busy = apple_clpc_dt_cells(np, "apple,gpu-busy-permille",
				     busy, ARRAY_SIZE(busy));
	if (!apple_clpc_dt_apply(dev, soc, &copy, states, n_states,
				 busy, n_busy))
		return soc;
	hw = devm_kmemdup(dev, &copy, sizeof(copy), GFP_KERNEL);
	if (!hw)
		return ERR_PTR(-ENOMEM);
	return hw;
}

static bool apple_clpc_has_cluster_limits(void)
{
	unsigned int cpu;

	for_each_possible_cpu(cpu) {
		struct device_node *cpu_np, *dom;
		bool found;

		cpu_np = of_cpu_device_node_get(cpu);
		if (!cpu_np)
			continue;
		dom = of_parse_phandle(cpu_np, "performance-domains", 0);
		of_node_put(cpu_np);
		if (!dom)
			continue;
		found = of_property_present(dom, "apple,all-core-frequency-max-mhz") ||
			of_property_present(dom, "apple,slow-cluster-busy-max-mhz") ||
			of_property_present(dom, "apple,sustained-frequency-min-mhz");
		of_node_put(dom);
		if (found)
			return true;
	}
	return false;
}

static void apple_clpc_all_core_dt_init(struct apple_clpc *clpc)
{
	struct device *dev = clpc->dev;
	struct device_node *np = dev->of_node;
	const char *key;
	u32 mw;
	int i, n;

	clpc->sustained_power_mw = -1;
	if (!of_property_read_u32(np, "apple,sustained-power-mw", &mw) && mw) {
		if (mw > APPLE_CLPC_MAX_SUSTAINED_MW) {
			dev_warn(dev,
				 "ignoring out-of-range apple,sustained-power-mw (%u)\n",
				 mw);
		} else {
			n = of_property_count_strings(np, "apple,sustained-power-key-ids");
			if (n < 1 || n > APPLE_CLPC_MAX_SUSTAINED_KEYS) {
				dev_warn(dev,
					 "ignoring apple,sustained-power-mw without valid apple,sustained-power-key-ids (%d)\n",
					 n);
			} else {
				bool valid = true;

				for (i = 0; i < n; i++) {
					if (of_property_read_string_index(np,
									  "apple,sustained-power-key-ids",
									  i, &key) ||
					    strlen(key) != 4) {
						dev_warn(dev,
							 "ignoring invalid apple,sustained-power-key-ids[%d]\n",
							 i);
						valid = false;
						break;
					}
					clpc->sustained_keys[i] = _SMC_KEY(key);
				}
				if (valid) {
					clpc->nr_sustained_keys = n;
					clpc->sustained_mw = mw;
				}
			}
		}
	}

	clpc->has_all_core = apple_clpc_has_cluster_limits() ||
			     (clpc->sustained_mw && clpc->nr_sustained_keys);
}

static void apple_clpc_put_smc_np(void *data)
{
	struct apple_clpc *clpc = data;

	of_node_put(clpc->smc_np);
}

static void apple_clpc_init_energy_monitor(struct apple_clpc *clpc, struct device *dev)
{
	struct device_node *en_np;
	struct resource res;
	unsigned int idx;
	u32 pj = 0;

	en_np = of_parse_phandle(dev->of_node, "apple,energy-monitor", 0);
	if (!en_np)
		return;
	if (!of_device_is_available(en_np)) {
		of_node_put(en_np);
		return;
	}
	if (of_property_read_u32(en_np, "apple,picojoules-per-tick", &pj) || !pj) {
		dev_warn(dev, "energy monitor missing apple,picojoules-per-tick\n");
		of_node_put(en_np);
		return;
	}
	for (idx = 0; idx < APPLE_CLPC_MAX_ENERGY_REGS; idx++) {
		void __iomem *base;

		if (of_address_to_resource(en_np, idx, &res))
			break;
		if (resource_size(&res) < 16) {
			dev_warn(dev, "energy monitor reg %u too small (%pa)\n",
				 idx, &res.start);
			clpc->nr_energy_regs = 0;
			of_node_put(en_np);
			return;
		}
		/* Maps non-posted when the bus asks for it (nonposted-mmio on /soc). */
		base = devm_ioremap_resource(dev, &res);
		if (IS_ERR(base)) {
			dev_warn(dev, "energy monitor reg %u ioremap failed\n", idx);
			clpc->nr_energy_regs = 0;
			of_node_put(en_np);
			return;
		}
		clpc->energy_regs[clpc->nr_energy_regs++] = base;
	}
	of_node_put(en_np);
	if (clpc->nr_energy_regs)
		clpc->energy_pj_per_tick = pj;
}

/*
 * Sample at once at a cold publication where that publication is the demand.
 * Where demand comes from GPU streaming/dense sampling (gpu_demand) with
 * per-CPU idle_on_time timers, low-CPU GPU work cannot rely on a CPU busy
 * timer to wake sampling from idle: queue a wake delayed by one sampling
 * period instead of firing at delay 0 on the submit edge, so a frame-paced
 * client's submit burst is not caught as busy CPU work while streaming and
 * dense low-CPU GPU workloads still wake active sampling.
 */
static void apple_clpc_gpu_wake_init(struct apple_clpc *clpc)
{
	if (!clpc->has_pmc || !clpc->gpu)
		return;
	if (!clpc->hw->gpu_demand) {
		clpc->gpu->wake = &clpc->work;
		clpc->gpu->wake_delay = 0;
	} else if (clpc->idle_timers) {
		clpc->gpu->wake = &clpc->work;
		clpc->gpu->wake_delay = max_t(unsigned long,
					      msecs_to_jiffies(APPLE_CLPC_SAMPLE_MS), 1);
	}
}

/*
 * Standalone T6031 (M3 Max) Low Power Mode defaults from the 26B123 ADT
 * tables (pmgr/clpc cpu-low-power-frequency-max and pkg-lpm-power-target).
 * DCS and fabric floors on T6031 are managed by PMP, so these tables carry no
 * PMC floor map. T6034 boards (J514m/J516m) share apple,t6031-clpc via
 * t6031.dtsi and stay on apple_clpc_hw_generic unless the boot loader injects
 * DT properties.
 */
static const struct apple_clpc_hw apple_clpc_hw_j514c = {
	.low_power_khz = 2616000,
	.low_power_mw = 23000,
};

static const struct apple_clpc_hw apple_clpc_hw_t6031 = {
	.low_power_khz = 2808000,
	.low_power_mw = 30000,
};

static const struct apple_clpc_hw *
apple_clpc_resolve_t6031_hw(const struct apple_clpc_hw *soc,
			    bool is_t6031, bool is_j514c, bool is_j516c)
{
	if (!is_t6031)
		return soc;
	if (is_j514c)
		return &apple_clpc_hw_j514c;
	if (is_j516c)
		return &apple_clpc_hw_t6031;
	return soc;
}

static int apple_clpc_init_profile(struct apple_clpc *clpc, bool *has_profile)
{
	struct device *dev = clpc->dev;
	bool high_power, want_profile;
	u32 mhz, mw;
	int ret;

	/*
	 * The boot loader copies the ADT's Low Power mode CPU ceiling
	 * (pmgr/clpc cpu-low-power-frequency-max) into the node. Without it,
	 * a SoC's own value applies where it has one; otherwise low-power
	 * ceiling stays unavailable until the machine supplies it.
	 */
	if (!of_property_read_u32(dev->of_node, "apple,low-power-frequency-max-mhz", &mhz))
		clpc->low_power_khz = mhz * 1000;
	else
		clpc->low_power_khz = clpc->hw->low_power_khz;
	if (!of_property_read_u32(dev->of_node, "apple,low-power-mw", &mw))
		clpc->low_power_mw = mw;
	else
		clpc->low_power_mw = clpc->hw->low_power_mw;
	clpc->power_mw = -1;
	clpc->smc_power_mw = -1;
	clpc->energy_mw = -1;
	apple_clpc_all_core_dt_init(clpc);
	/*
	 * The board DT says whether the machine has High Power mode: then the
	 * performance profile tells the SMC that it is on (the zETM record).
	 * A machine with High Power mode and no low-power ceiling still gets
	 * the platform profile, named "apple-smc" so that userspace keeps its
	 * own low-power CPU budget.
	 */
	high_power = of_property_read_bool(dev->of_node, "apple,high-power-mode");
	/*
	 * A DTB from before the property (the ESP copy can lag the kernel)
	 * keeps High Power mode where this table already gave it.
	 */
	if (!high_power && clpc->hw->high_power_machine)
		high_power = of_machine_is_compatible(clpc->hw->high_power_machine);
	want_profile = (clpc->low_power_khz || high_power) &&
		       IS_REACHABLE(CONFIG_ACPI_PLATFORM_PROFILE);
	if (want_profile || clpc->nr_sustained_keys) {
		/*
		 * The SMC is optional: without it (no apple,smc phandle, or a
		 * kernel without the SMC driver) the low-power profile has only
		 * its ceiling, there is no High Power mode, and sustained
		 * CPU-rail power stepping stays inactive.
		 */
		if (IS_ENABLED(CONFIG_MFD_MACSMC)) {
			clpc->smc_np = of_parse_phandle(dev->of_node, "apple,smc", 0);
			if (clpc->smc_np) {
				ret = devm_add_action_or_reset(dev, apple_clpc_put_smc_np, clpc);
				if (ret)
					return ret;
			}
		}
	}
	if (clpc->nr_sustained_keys && clpc->smc_np) {
		apple_clpc_validate_sustained_keys(clpc);
		if (!clpc->nr_sustained_keys)
			clpc->has_all_core = apple_clpc_has_cluster_limits();
	}
	if (want_profile) {
		const char *key;

		/*
		 * The SMC key whose power reading the low-power profile holds
		 * at its target: the board's, else PHPC.
		 */
		if (!of_property_read_string(dev->of_node, "apple,power-key-id", &key)) {
			if (strlen(key) != 4)
				return dev_err_probe(dev, -EINVAL,
						     "invalid apple,power-key-id \"%s\"\n", key);
			clpc->power_key = _SMC_KEY(key);
		} else {
			dev_warn_once(dev,
				      "DT missing apple,power-key-id; falling back to PHPC\n");
			clpc->power_key = SMC_KEY(PHPC);
		}
		clpc->gpu_power_cap = of_property_read_bool(dev->of_node,
							    "apple,low-power-gpu-cap");
		clpc->low_power_capacity_ceiling =
			of_property_read_bool(dev->of_node,
					      "apple,low-power-capacity-ceiling");
		apple_clpc_init_energy_monitor(clpc, dev);
		clpc->high_power = clpc->smc_np && high_power;
		clpc->low_power_notice = clpc->smc_np && clpc->low_power_khz &&
			of_property_read_bool(dev->of_node, "apple,low-power-smc-notice");
	}
	/* High Power mode alone needs the SMC; without it there is no profile. */
	*has_profile = (clpc->low_power_khz || clpc->high_power) &&
		       IS_REACHABLE(CONFIG_ACPI_PLATFORM_PROFILE);
	if (!clpc->has_pmc && !*has_profile)
		return dev_err_probe(dev, -ENODEV,
				     "parent is not a PMC and no platform profile is available\n");
	return 0;
}

static int apple_clpc_init_pmc_inputs(struct apple_clpc *clpc, unsigned int *ane_khz)
{
	struct device *dev = clpc->dev;
	struct device_node *gpu = NULL;
	unsigned int rail;
	int ret;

	apple_clpc_cpu_top_init(clpc);
	if (clpc->hw->ane[APPLE_CLPC_DCS] || clpc->hw->ane[APPLE_CLPC_SOC]) {
		clpc->ane = kzalloc_obj(*clpc->ane);
		if (!clpc->ane)
			return -ENOMEM;
		kref_init(&clpc->ane->ref);
		spin_lock_init(&clpc->ane->lock);
		ret = devm_add_action_or_reset(dev, apple_clpc_ane_owner_put, clpc->ane);
		if (ret)
			return ret;
		for (rail = 0; rail < APPLE_CLPC_RAILS; rail++)
			clpc->ane_states[rail] = clpc->hw->ane[rail];

		/* The OPP phandle selects the CPU and floor when present. */
		clpc->ane_cpu = apple_clpc_ane_cpu_opp(dev->of_node, ane_khz);
		if (clpc->ane_cpu == -ENOENT && clpc->hw->ane_cluster_khz &&
		    of_machine_is_compatible(clpc->hw->ane_cluster_machine)) {
			clpc->ane_cpu = apple_clpc_cluster_cpu(clpc->hw->ane_cluster);
			*ane_khz = clpc->hw->ane_cluster_khz;
		}
	}
	/* The property is optional: without it, CPU demand alone sets the floors. */
	if (clpc->hw->gpu_demand)
		gpu = of_parse_phandle(dev->of_node, "apple,gpu-power-state", 0);
	if (gpu) {
		ret = of_property_read_u32(gpu, "reg", &clpc->gpu_offset);
		clpc->gpu_pmgr = syscon_node_to_regmap(gpu->parent);
		of_node_put(gpu);
		if (ret)
			return dev_err_probe(dev, ret, "graphics power state has no reg\n");
		if (IS_ERR(clpc->gpu_pmgr))
			return dev_err_probe(dev, PTR_ERR(clpc->gpu_pmgr),
					     "no regmap for the graphics power state\n");
	}

	ret = of_property_read_u32(dev->of_node, "reg", &clpc->agent);
	if (ret)
		return dev_err_probe(dev, ret, "missing voter agent\n");

	for (rail = 0; rail < APPLE_CLPC_RAILS; rail++) {
		if (clpc->hw->rail[rail] >= apple_pmc_rail_count(clpc->pmc))
			return -EINVAL;
		clpc->mask |= APPLE_PMC_RAIL_MASK(clpc->hw->rail[rail]);
	}

	clpc->idle = devm_kcalloc(dev, nr_cpu_ids, sizeof(*clpc->idle), GFP_KERNEL);
	clpc->wall = devm_kcalloc(dev, nr_cpu_ids, sizeof(*clpc->wall), GFP_KERNEL);
	if (!clpc->idle || !clpc->wall)
		return -ENOMEM;

	for (rail = 0; rail < APPLE_CLPC_RAILS; rail++)
		if (!apple_pmc_voter_enabled(clpc->pmc, clpc->agent, clpc->hw->rail[rail]))
			dev_warn(dev, "voter agent %u is not enabled on rail %u\n",
				 clpc->agent, clpc->hw->rail[rail]);

	clpc->saved_floor = apple_pmc_floor_read(clpc->pmc, clpc->agent) & clpc->mask;
	return 0;
}

static int apple_clpc_init_sampler(struct apple_clpc *clpc)
{
	struct device *dev = clpc->dev;
	unsigned int i;
	int ret;

	for (i = 0; i < APPLE_CLPC_MAX_CLUSTERS; i++) {
		if (!zalloc_cpumask_var(&clpc->clusters[i].cpus, GFP_KERNEL)) {
			ret = -ENOMEM;
			goto err_clusters;
		}
	}
	if (!zalloc_cpumask_var(&clpc->covered, GFP_KERNEL)) {
		ret = -ENOMEM;
		goto err_clusters;
	}

	mutex_init(&clpc->sample_lock);
	mutex_init(&clpc->qos_lock);
	mutex_init(&clpc->idle_lock);
	apple_clpc_find_clusters(clpc);
	clpc->next_scan = jiffies + HZ;
	cpumask_clear(&clpc->idle_online_cpus);
	INIT_DELAYED_WORK(&clpc->work, apple_clpc_work);
	INIT_DEFERRABLE_WORK(&clpc->idle_work, apple_clpc_idle_work);
	if (clpc->has_pmc && clpc->hw->idle_on_time) {
		unsigned int cpu;

		clpc->idle_timers = devm_alloc_percpu(dev, struct apple_clpc_idle_timer);
		if (!clpc->idle_timers) {
			ret = -ENOMEM;
			goto err_clusters;
		}
		for_each_possible_cpu(cpu) {
			struct apple_clpc_idle_timer *t =
				per_cpu_ptr(clpc->idle_timers, cpu);

			t->clpc = clpc;
			timer_setup(&t->timer, apple_clpc_idle_timer_fn,
				    TIMER_DEFERRABLE | TIMER_PINNED);
		}
	}
	if (apple_clpc_cpuhp_state > 0 && (clpc->idle_timers || clpc->low_power_khz)) {
		ret = cpuhp_state_add_instance(apple_clpc_cpuhp_state,
					       &clpc->cpuhp_node);
		if (ret)
			goto err_clusters;
		clpc->cpuhp_added = true;
	}
	return 0;

err_clusters:
	apple_clpc_free_clusters(clpc);
	return ret;
}

static int apple_clpc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	const struct apple_clpc_hw *soc = of_device_get_match_data(dev);
	struct apple_clpc *clpc;
	unsigned int ane_khz = 0;
	bool has_profile;
	int ret;

	clpc = devm_kzalloc(dev, sizeof(*clpc), GFP_KERNEL);
	if (!clpc)
		return -ENOMEM;

	INIT_LIST_HEAD(&clpc->list);
	clpc->dev = dev;
	clpc->pmc = dev->parent;
	soc = apple_clpc_resolve_t6031_hw(soc,
					  of_device_is_compatible(dev->of_node,
								  "apple,t6031-clpc"),
					  of_machine_is_compatible("apple,j514c"),
					  of_machine_is_compatible("apple,j516c"));
	clpc->hw = apple_clpc_dt_hw(dev, soc);
	if (IS_ERR(clpc->hw))
		return PTR_ERR(clpc->hw);

	clpc->has_pmc = clpc->pmc && apple_pmc_rail_count(clpc->pmc) > 0;
	clpc->ane_cpu = -ENODEV;
	clpc->ane_until = jiffies;

	ret = apple_clpc_init_profile(clpc, &has_profile);
	if (ret)
		return ret;

	/*
	 * Allocate the GPU handle for PMC-backed GPU demand or a standalone
	 * low-power GPU cap (apple,low-power-gpu-cap).
	 */
	if ((clpc->has_pmc && (clpc->hw->gpu_input || clpc->hw->gpu_dense)) ||
	    clpc->gpu_power_cap) {
		clpc->gpu = kzalloc_obj(*clpc->gpu);
		if (!clpc->gpu)
			return -ENOMEM;
		kref_init(&clpc->gpu->ref);
		spin_lock_init(&clpc->gpu->lock);
		ret = devm_add_action_or_reset(dev, apple_clpc_gpu_owner_put, clpc->gpu);
		if (ret)
			return ret;
	}

	if (clpc->has_pmc) {
		ret = apple_clpc_init_pmc_inputs(clpc, &ane_khz);
		if (ret)
			return ret;
	}
	if (clpc->low_power_khz && clpc->low_power_mw) {
		clpc->power_idle = devm_kcalloc(dev, nr_cpu_ids,
						sizeof(*clpc->power_idle),
						GFP_KERNEL);
		clpc->power_wall = devm_kcalloc(dev, nr_cpu_ids,
						sizeof(*clpc->power_wall),
						GFP_KERNEL);
		if (!clpc->power_idle || !clpc->power_wall)
			return -ENOMEM;
	}
	if (clpc->has_all_core) {
		clpc->win_idle = devm_kcalloc(dev, nr_cpu_ids,
					      sizeof(*clpc->win_idle),
					      GFP_KERNEL);
		clpc->win_wall = devm_kcalloc(dev, nr_cpu_ids,
					      sizeof(*clpc->win_wall),
					      GFP_KERNEL);
		if (!clpc->win_idle || !clpc->win_wall)
			return -ENOMEM;
	}

	ret = apple_clpc_init_sampler(clpc);
	if (ret)
		return ret;
	apple_clpc_gpu_wake_init(clpc);

	if (clpc->ane)
		clpc->ane->wake = &clpc->work;

	if (clpc->has_pmc) {
		apple_clpc_cpg_init(clpc);
		apple_clpc_cpg_keepalive_set(clpc, false, true);
	}

	clpc->debugfs = debugfs_create_dir(dev_name(dev), NULL);
	debugfs_create_file("status", 0400, clpc->debugfs, clpc,
			    &apple_clpc_status_fops);

	if (clpc->ane)
		debugfs_create_file("ane_states", 0600, clpc->debugfs, clpc,
				    &apple_clpc_ane_states_fops);

	/*
	 * apple_clpc_stop() unregisters the policy notifier, so register it
	 * only once that action is in place: a probe error before then frees
	 * clpc, which must not be left on the notifier chain.
	 */
	ret = devm_add_action_or_reset(dev, apple_clpc_stop, clpc);
	if (ret)
		return ret;

	if (clpc->ane_cpu >= 0) {
		apple_clpc_policy_nb_register(clpc);
		if (clpc->policy_nb_added) {
			clpc->ane_cluster_khz = ane_khz;
			debugfs_create_u32("ane_cluster_khz", 0600, clpc->debugfs,
					   &clpc->ane_cluster_khz);
		}
	}
	if (clpc->ane && !clpc->ane_cluster_khz)
		dev_dbg(dev, "no ANE cluster floor (%d)\n", clpc->ane_cpu);

	clpc->profile = PLATFORM_PROFILE_BALANCED;
	clpc->power_next = jiffies;
	if (clpc->low_power_khz || clpc->has_all_core)
		apple_clpc_policy_nb_register(clpc);
	if (has_profile) {
		struct device *ppdev;

		/*
		 * "apple-clpc" budgets the low-power profile itself; "apple-smc"
		 * only carries High Power mode, and userspace keeps the CPU budget.
		 */
		ppdev = devm_platform_profile_register(dev,
						       clpc->low_power_khz ?
						       "apple-clpc" : "apple-smc",
						       clpc, &apple_clpc_profile_ops);
		if (IS_ERR(ppdev)) {
			if (!clpc->has_pmc)
				return PTR_ERR(ppdev);
			dev_warn(dev, "no platform profile: %pe\n", ppdev);
		} else {
			clpc->profile_registered = true;
		}
	}

	mutex_lock(&apple_clpc_clients_lock);
	platform_set_drvdata(pdev, clpc);
	list_add_tail(&clpc->list, &apple_clpc_providers);
	mutex_unlock(&apple_clpc_clients_lock);
	device_enable_async_suspend(dev);
	mutex_lock(&clpc->sample_lock);
	apple_clpc_queue(clpc, true);
	mutex_unlock(&clpc->sample_lock);
	return 0;
}

/*
 * Tasks are frozen before devices suspend, and with them the sampling, so
 * the floor would otherwise stay at whatever the last busy sample asked for
 * through the whole sleep.
 */
static int apple_clpc_suspend(struct device *dev)
{
	apple_clpc_halt(dev_get_drvdata(dev));
	return 0;
}

static int apple_clpc_resume(struct device *dev)
{
	struct apple_clpc *clpc = dev_get_drvdata(dev);
	unsigned int cpu, i;

	mutex_lock(&clpc->sample_lock);
	if (clpc->wall)
		for_each_possible_cpu(cpu)
			clpc->wall[cpu] = 0;
	if (clpc->power_wall)
		for_each_possible_cpu(cpu)
			clpc->power_wall[cpu] = 0;
	if (clpc->win_wall)
		for_each_possible_cpu(cpu)
			clpc->win_wall[cpu] = 0;
	/*
	 * The low-power profile's steps answered readings from before the
	 * sleep: start again from its ceiling and the GPU cap's start, and
	 * act on the first reading after the wake.
	 */
	clpc->power_mw = -1;
	clpc->smc_power_mw = -1;
	clpc->energy_mw = -1;
	clpc->energy_valid = false;
	clpc->sustained_power_mw = -1;
	for (i = 0; i < clpc->nr_clusters; i++) {
		clpc->clusters[i].max_khz = 0;
		clpc->clusters[i].power_khz = 0;
		clpc->clusters[i].all_core_held = false;
	}
	if (clpc->gpu && READ_ONCE(clpc->gpu->cap_mw)) {
		WRITE_ONCE(clpc->gpu->cap_mw, clpc->low_power_mw);
		WRITE_ONCE(clpc->gpu->cap_level, 0);
	}
	clpc->power_next = jiffies;
	clpc->cpg_keepalive_synced = false;
	apple_clpc_cpg_keepalive_set(clpc, false, true);
	WRITE_ONCE(clpc->stopped, false);
	/*
	 * Clearing max_khz above invalidates the cached low-power ceilings;
	 * schedule one pass after wake so static ceilings (low_power_mw == 0)
	 * and idle-timer systems restore max_khz and refresh max_qos.
	 */
	if (clpc->low_power_khz && READ_ONCE(clpc->low_power))
		atomic_set(&clpc->policy_recreated, 1);
	/* A board ceiling held into the sleep drops at the first sample. */
	apple_clpc_queue(clpc, !clpc->has_all_core);
	mutex_unlock(&clpc->sample_lock);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(apple_clpc_pm_ops, apple_clpc_suspend,
				apple_clpc_resume);

/*
 * T8132: DCS states 0-5 on rail 0, fabric states 0-3 on rail 1. Step the
 * CPU memory floor by frequency quartile and require three busy samples in
 * a row (12 ms) below half of a cluster's range, as on T6040, so brief
 * low-clocked bursts and E-core work do not hold top DCS/fabric voltage states. Top-quartile CPU
 * work still requests DCS 5 / fabric 3 for full memory bandwidth.
 *
 * The G16 firmware keeps graphics powered while the GPU idles, so its power
 * state would hold the floor up all the time: on J713 that keeps the DCS and
 * the fabric at their top states at an idle desktop, about 0.45 W more than
 * with the floor released. The GPU driver reports its work instead, as on
 * T6040, and gets the M5/F3 floor (or DT busy-share ladder where present)
 * while it has work in flight. Without that floor, rendering is about 45%
 * slower.
 *
 * Idle sampling uses per-CPU deferrable timers (idle_on_time), matching
 * T6041, T6050, and T8142, so idle NO_HZ CPUs take zero CLPC wakeups while
 * active cores still sample on time without waiting on an idle CPU's timer.
 */
static const struct apple_clpc_hw apple_clpc_hw_t8132 = {
	.rail = { [APPLE_CLPC_DCS] = 0, [APPLE_CLPC_SOC] = 1 },
	.map = {
		[APPLE_CLPC_DCS] = { 1, 2, 4, 5 },
		[APPLE_CLPC_SOC] = { 0, 0, 1, 3 },
	},
	.sustain = 3,
	.gpu_demand = false,
	.gpu_input = true,
	/*
	 * ANE work gets the same M5/F3 floor while it is in flight, and, as on
	 * T6040, the engine runs at a speed set by the P cluster's frequency
	 * (cpu-map cluster1), whatever runs on it. Measured on J713 with
	 * MobileNetV1: no floor 0.92 ms an EXECUTE (firmware 0.70 ms), M5/F3
	 * 0.68 ms (0.45 ms); then firmware time by P cluster frequency 0.44 ms
	 * up to 1.512 GHz, 0.32 ms at 2.616 GHz and 0.29-0.31 ms from there to
	 * 4.104 GHz. The device tree's apple,ane-cpu-opp names the start of
	 * that plateau as the cluster floor.
	 */
	.ane = { [APPLE_CLPC_DCS] = 5, [APPLE_CLPC_SOC] = 3 },
	.idle_on_time = true,
};

/*
 * T8140: DCS states 0-4 on rail 0, fabric states 0-3 on rail 1. A busy
 * cluster raises the DCS one state per frequency quartile and leaves the
 * fabric alone.
 *
 * GPU work needs both rails at their top states: the GPU firmware takes up
 * and completes every command over the fabric. With the fabric left at
 * state 0, light GPU submissions take 30-50% longer than at state 3, and
 * macOS holds the fabric at its top states while such work streams. The
 * firmware powers graphics off a few milliseconds after the GPU idles, so
 * graphics that stays powered for 64 ms marks such a stream. Loads
 * paced by frames power it up and down with each frame instead: on J700,
 * 1080p video playback and light browsing keep it powered for at most 63 ms
 * at a time, and leave the floor down. The floor is released HOLD_MS after
 * graphics powers off.
 *
 * The PMP (agent 0) votes the DCS to its top state for streams of light GPU
 * submissions, and lowers it under sustained heavy rendering, which needs
 * neither rail's floor; see apple_clpc_gpu_limited().
 *
 * Light submissions that come every few milliseconds let graphics power off
 * between them, so they never stream, yet each still waits on the fabric,
 * which with the panel off nothing else holds up. Two or more submissions in
 * each of four sampling periods in a row (16 ms, one 60 Hz frame) get the
 * floor too; a frame-paced load leaves a quieter period in every frame.
 *
 * Idle sampling uses per-CPU deferrable timers (idle_on_time), matching
 * T8132, T6041, T6050, and T8142, so idle NO_HZ CPUs take zero CLPC wakeups
 * while active cores still sample on time without waiting on an idle CPU's
 * timer.
 */
static const struct apple_clpc_hw apple_clpc_hw_t8140 = {
	.rail = { [APPLE_CLPC_DCS] = 0, [APPLE_CLPC_SOC] = 1 },
	.map = {
		[APPLE_CLPC_DCS] = { 1, 2, 3, 4 },
		[APPLE_CLPC_SOC] = { 0, 0, 0, 0 },
	},
	.sustain = 3,
	.gpu_demand = true,
	.gpu = { [APPLE_CLPC_DCS] = 4, [APPLE_CLPC_SOC] = 3 },
	.gpu_sustain_ms = 64,
	.pmp_backoff = true,
	.pmp_agent = 0,
	.gpu_dense = 2,
	/*
	 * Measured ANE demand (Neo, MobileNetV1): DCS 4 alone takes an
	 * EXECUTE from 2.3-2.5 to 1.8 ms, DCS 4 with fabric 3 (the GPU's
	 * streaming floor) to 1.25-1.31 ms.
	 */
	.ane = { [APPLE_CLPC_DCS] = 4, [APPLE_CLPC_SOC] = 3 },
	.idle_on_time = true,
};

/*
 * T6040: DCS states 0-5 on rail 0, fabric states 0-2 on rail 1. No cluster
 * runs below a quarter of its maximum (P 1260 of 4512 MHz, E 1020 of
 * 2592 MHz), so the first column only completes the table. A busy cluster
 * in the upper half asks for the top states. With the floor held at DCS 5
 * and fabric 2 the CPUs read 237-242 GB/s at 135 ns DRAM latency, against
 * 41 GB/s and 314 ns at 0 and 0. The second column is provisional until the
 * power of each DCS state is measured.
 *
 * A cluster below half of its range requests only after three busy samples
 * in a row (12 ms). At idle a single busy sample raised the floor about 60 %
 * of the time, from short bursts of background work; three in a row bring
 * that to about 11 %. A cluster in the upper half asks on its first sample.
 * GPU demand bypasses the CPU streak and uses the same qualified DCS 5 /
 * fabric 2 states until publication/in-flight demand ends and HOLD_MS expires.
 * GFX supplier power cannot drive this input: firmware keeps it always on.
 */
static const struct apple_clpc_hw apple_clpc_hw_t6040 = {
	.rail = { [APPLE_CLPC_DCS] = 0, [APPLE_CLPC_SOC] = 1 },
	.map = {
		[APPLE_CLPC_DCS] = { 1, 2, 5, 5 },
		[APPLE_CLPC_SOC] = { 0, 1, 2, 2 },
	},
	.sustain = 3,
	.gpu_demand = false,
	.gpu_input = true,
	/*
	 * ANE work needs two things its own floor (PMC SoC-max: fabric 2)
	 * does not give it. ResNet-50 streams about 50 MB of weights per
	 * inference and runs DRAM bound at DCS 0, so hold the DCS 5 / fabric
	 * 2 a busy CPU cluster gets. And the engine runs at a speed set by
	 * the frequency of the second P cluster (cpu-map cluster2), whatever
	 * runs on it: MobileNetV1 takes 65-375 us of engine time (mean 165)
	 * with that cluster at its idle frequency and 88-91 us with it at
	 * 3.3 GHz or above (no gain above 3.756 GHz, measured at 1.8 to 4.5);
	 * the first P cluster and the E cluster make no difference.
	 */
	.ane = { [APPLE_CLPC_DCS] = 5, [APPLE_CLPC_SOC] = 2 },
	.ane_cluster = 2,
	.ane_cluster_khz = 3756000,
	.ane_cluster_machine = "apple,t6040",
};

/*
 * T6041 (M4 Max): DCS states 0-5 on rail 0, fabric states 0-3 on rail 1.
 * Unlike M4 Pro (4 AMCCs, 256-bit LPDDR5X-8533, fabric states 0-2), M4 Max's
 * 6/8-AMCC 384/512-bit LPDDR5X-8533 memory subsystem adds fabric state 3
 * (VOVD; ADT clpc fabric-mem-separation-max = 3) to sustain full 410/546 GB/s
 * bandwidth, raising 12-thread CPU DRAM reads on J616c from ~256 GB/s at
 * fabric 2 to ~297 GB/s. Step the CPU memory floor by frequency quartile and
 * require three busy samples in a row (12 ms) below half of a cluster's
 * range, matching T6040/T8132/T8142, so brief background wakeups and
 * low-clocked E-core bursts do not lift DCS/SOC to their top states;
 * top-quartile CPU work still requests DCS 5 / fabric 3.
 *
 * G17 GPU demand uses the same host publication/idle input as T6040 and
 * holds DCS 5 / fabric 3 while GPU work is in flight (~230 GB/s vs ~43 GB/s
 * at state 0 on J616c), or the board DT busy-share ladder where present. ANE
 * demand uses T6041's DCS 5 / fabric 3 floor (matching T6041's top qualified
 * fabric state already used by top-quartile CPU and busy GPU work), and the ADT's
 * cpu-low-power-frequency-max = 2808 MHz supplies the Low Power platform
 * profile ceiling (low_power_mw stays 0 until J616c's package power target is
 * measured directly).
 *
 * Idle sampling uses per-CPU deferrable timers (idle_on_time), matching
 * T6050 and T8142, so idle NO_HZ CPUs take zero CLPC wakeups while active
 * cores still sample on time without waiting on an idle CPU's timer.
 */
static const struct apple_clpc_hw apple_clpc_hw_t6041 = {
	.rail = { [APPLE_CLPC_DCS] = 0, [APPLE_CLPC_SOC] = 1 },
	.map = {
		[APPLE_CLPC_DCS] = { 1, 2, 4, 5 },
		[APPLE_CLPC_SOC] = { 0, 1, 2, 3 },
	},
	.sustain = 3,
	.gpu_demand = false,
	.gpu_input = true,
	.ane = { [APPLE_CLPC_DCS] = 5, [APPLE_CLPC_SOC] = 3 },
	.idle_on_time = true,
	.low_power_khz = 2808000,
};

/*
 * T8142: DCS states 0-7 on rail 0, fabric states 0-4 on rail 1. The fabric
 * state bounds CPU memory bandwidth: four P cores copy at ~40 GB/s with the
 * fabric at 1 and at ~110 GB/s at 4 (macOS ~124). Light E-core bursts step
 * through the lower quartiles after a three-sample (12 ms) busy streak so
 * idle background wakes do not lift the fabric rail; top-quartile CPU work
 * still requests DCS 7 / fabric 4.
 *
 * The M5 GPU driver reports its submissions in flight. Once the PMP runs, its
 * vote (agent 0) drops from iBoot's DCS 7 / fabric 1 to 0 and nothing else
 * raises the floor for the GPU: a 4K RGBA16F fill then takes 5.1 ms instead
 * of 0.9 ms with both rails at the top of the map. Boards with
 * apple,gpu-busy-memory-states scale light GPU bursts down by busy share.
 *
 * Idle sampling uses per-CPU deferrable timers (idle_on_time), matching T6050,
 * so idle NO_HZ CPUs take zero CLPC wakeups. The ADT's
 * cpu-low-power-frequency-max (2220 MHz) supplies the Low Power platform
 * profile ceiling.
 */
static const struct apple_clpc_hw apple_clpc_hw_t8142 = {
	.rail = { [APPLE_CLPC_DCS] = 0, [APPLE_CLPC_SOC] = 1 },
	.map = {
		[APPLE_CLPC_DCS] = { 1, 3, 6, 7 },
		[APPLE_CLPC_SOC] = { 0, 1, 3, 4 },
	},
	.sustain = 3,
	.gpu_input = true,
	.idle_on_time = true,
	.low_power_khz = 2220000,
	/*
	 * Measured ANE demand (J813, H17; J815/J704 share the compatible and
	 * are untested): DCS 7 is the top DCS state; fabric 3 is a measured
	 * policy choice below the top fabric state (4). With the CPU pinned at
	 * minimum frequency so ANE owns the floor, firmware time drops from
	 * (0, 0) -> (7, 2) -> (7, 3) across denoise-640 (16.5 -> 11.7 -> 10.3
	 * ms; cold SLC 20.0 -> 11.7 -> 10.4 ms), unet-320 conv (3.94 -> 2.79
	 * -> 2.46 ms), and mm-512x2048 GEMM (627 -> 493 -> 420 us; cold SLC
	 * 782 -> 560 -> 526 us). Fabric 4 gives no further speedup on any of
	 * them and adds 71-121 mW of system power (4.28 -> 4.41 W on
	 * denoise-640, 3.94 -> 4.04 W on unet-320, 3.95 -> 4.02 W on
	 * mm-512x2048).
	 */
	.ane = { [APPLE_CLPC_DCS] = 7, [APPLE_CLPC_SOC] = 3 },
	/*
	 * With the engine AXI2AF bridge tunables applied, pure ANE execution
	 * time on J813 also tracks the P-cluster frequency (cpu-map cluster1),
	 * independent of which cluster hosts the submitting thread (pinned to
	 * an E-core with DCS 7 / SOC 3, unet-320 firmware report_done drops
	 * from 660.5 us with no P-cluster floor to 350.7 us at 4176 MHz,
	 * 4.49 W, with no further gain at 4464 MHz, 5.31 W).
	 */
	.ane_cluster = 1,
	.ane_cluster_khz = 4176000,
	.ane_cluster_machine = "apple,t8142",
};

/*
 * Standalone CLPC node without a PMC voter parent (for example T8112): no
 * memory/fabric floor votes; platform profiles are registered only when the
 * machine supplies apple,low-power-frequency-max-mhz or apple,high-power-mode.
 */
static const struct apple_clpc_hw apple_clpc_hw_generic = {};

/*
 * T8152: DCS states 0-7 and fabric states 0-4. The G18 GPU driver reports its
 * work in flight, as on T8142, and gets the top of the map while it has some.
 * Without that input only busy CPU clusters raised the floor: on the J873g a
 * GPU-bound render ran 34% faster with it (783 against 585 frames/s), and
 * before, the GPU ran faster the more CPU time its own job waits used.
 *
 * Brief lower-frequency background wakeups require three consecutive busy
 * samples (sustain = 3) before lifting DCS/SOC, and idle sampling uses per-CPU
 * deferrable timers (idle_on_time), matching T8132, T8140, T8142, T6041 and
 * T6050 so idle NO_HZ CPUs take zero CLPC wakeups.
 */
static const struct apple_clpc_hw apple_clpc_hw_t8152 = {
	.rail = { [APPLE_CLPC_DCS] = 0, [APPLE_CLPC_SOC] = 1 },
	.map = {
		[APPLE_CLPC_DCS] = { 2, 4, 6, 7 },
		[APPLE_CLPC_SOC] = { 1, 2, 3, 4 },
	},
	.sustain = 3,
	.gpu_input = true,
	.idle_on_time = true,
	/*
	 * ANE demand (J873g, H18G; other T8152 boards sharing the compatible
	 * are untested): DCS 7 and fabric 4, the top states this table already
	 * uses for CPU and G18 GPU demand. On J873g with CPUs pinned at
	 * minimum frequency, raising the PMC floor from (0, 0) to (7, 3) cut
	 * 256x256 FP16 matvec median kernel time 2.2x (643.0 to 290.1 us on
	 * ane0, 285.7 us on ane1).
	 */
	.ane = { [APPLE_CLPC_DCS] = 7, [APPLE_CLPC_SOC] = 4 },
};

/*
 * T6050 (M5 Pro/Max): DCS states 0-6 on rail 0, fabric states 0-3 on rail 1.
 * The boot loader enables no agent on either rail, so without this floor
 * the DRAM controller and the fabric stay at state 0: CPU memcpy caps at
 * about 34 GB/s on the M5 Pro. A busy cluster in the upper half of its range
 * asks for DCS 5 and fabric 2 on its first busy sample; the lower half needs
 * three in a row (12 ms), as on T6040. macOS's CLPC votes from memory stalls instead, which
 * this driver doesn't see (J714sAP, 26A428: no vote for one CPU-bound thread,
 * DCS 6 and fabric 2 for memcpy); DCS 5 and fabric 2 keep pointer chasing at
 * 110 ns against 300 ns at state 0. Without a DT GPU busy-share ladder, the
 * fallback GPU floor holds DCS 6 and fabric 2 (matching macOS's PMP floor for
 * compute: bandwidth-bound GPU work runs about 11% slower at DCS 5). With the
 * DT ladder, saturated GPU work (>= 800 permille) lifts fabric to 3 (the top
 * T6050 fabric state, validated against @gpu_max) while lighter work stays at
 * fabric 0.
 *
 * Sampling stays on time with no vote held. From a deferrable timer, a CPU
 * that went busy after an idle spell waited for the timer's own CPU to wake,
 * and pointer chasing ran at 300 ns for 60 ms and more; on time the floor is
 * in place within 24-32 ms, for no measurable idle power (6.44 against 6.40 W).
 * The timer that wakes sampling also hands over the busy window it saw, so
 * a burst from cold counts on the first sample.
 *
 * Platform profiles follow macOS's power modes (J714sAP, 26A428, traced
 * under the same loads in each). Automatic and High Power set no CPU limit:
 * an 18-thread FMA loop starts at the top clocks in both and the P cluster
 * slows as the package heats in both, and Linux runs it within 2% of either
 * unlimited. Low Power runs one thread at 2844 MHz, the 2880 MHz state
 * above the ADT's clpc cpu-low-power-frequency-max (2808 MHz), and holds the
 * package at 14.3-14.7 W (XNU's power report to the PMP) under the FMA loop.
 */
static const struct apple_clpc_hw apple_clpc_hw_t6050 = {
	.rail = { [APPLE_CLPC_DCS] = 0, [APPLE_CLPC_SOC] = 1 },
	.map = {
		[APPLE_CLPC_DCS] = { 2, 4, 5, 5 },
		[APPLE_CLPC_SOC] = { 1, 2, 2, 2 },
	},
	.gpu = { [APPLE_CLPC_DCS] = 6, [APPLE_CLPC_SOC] = 2 },
	.gpu_max = { [APPLE_CLPC_DCS] = 6, [APPLE_CLPC_SOC] = 3 },
	/*
	 * ANE demand, measured on J775c (M5 Max, H17): DCS 6 and fabric 2, the
	 * top states this table already uses. unet-320 (8 tasks, 200 runs)
	 * host p50 is 5504 us with no ANE floor and 2551 us at (6, 2); (6, 3)
	 * measured 2536 us, the same within run-to-run spread, so fabric stays
	 * at 2.
	 */
	.ane = { [APPLE_CLPC_DCS] = 6, [APPLE_CLPC_SOC] = 2 },
	.sustain = 3,
	.gpu_input = true,
	.idle_on_time = true,
	.low_power_khz = 2808000,
	.low_power_mw = 15000,
	/*
	 * Only for DTBs without apple,high-power-mode: the 14-inch M5 Pro had
	 * High Power mode here first. The record is as macOS 27.0 writes it there.
	 */
	.high_power_machine = "apple,j714s",
};

static const struct of_device_id apple_clpc_of_match[] = {
	{ .compatible = "apple,t6050-clpc", .data = &apple_clpc_hw_t6050 },
	{ .compatible = "apple,t8132-clpc", .data = &apple_clpc_hw_t8132 },
	{ .compatible = "apple,t8140-clpc", .data = &apple_clpc_hw_t8140 },
	{ .compatible = "apple,t8142-clpc", .data = &apple_clpc_hw_t8142 },
	{ .compatible = "apple,t8152-clpc", .data = &apple_clpc_hw_t8152 },
	{ .compatible = "apple,t6041-max-clpc", .data = &apple_clpc_hw_t6041 },
	{ .compatible = "apple,t6041-clpc", .data = &apple_clpc_hw_t6040 },
	{ .compatible = "apple,t6031-clpc", .data = &apple_clpc_hw_generic },
	{ .compatible = "apple,clpc", .data = &apple_clpc_hw_generic },
	{}
};
MODULE_DEVICE_TABLE(of, apple_clpc_of_match);

static struct platform_driver apple_clpc_driver = {
	.probe = apple_clpc_probe,
	.driver = {
		.name = "apple-clpc",
		.of_match_table = apple_clpc_of_match,
		.pm = pm_sleep_ptr(&apple_clpc_pm_ops),
	},
};
static int __init apple_clpc_driver_init(void)
{
	int ret;

	ret = cpuhp_setup_state_multi(CPUHP_AP_ONLINE_DYN,
				      "soc/apple/clpc:online",
				      apple_clpc_cpu_online,
				      apple_clpc_cpu_down);
	if (ret < 0) {
		WRITE_ONCE(apple_clpc_driver_probed, true);
		return ret;
	}
	apple_clpc_cpuhp_state = ret;

	ret = platform_driver_register(&apple_clpc_driver);
	WRITE_ONCE(apple_clpc_driver_probed, true);
	if (ret) {
		cpuhp_remove_multi_state(apple_clpc_cpuhp_state);
		apple_clpc_cpuhp_state = 0;
	}
	return ret;
}
module_init(apple_clpc_driver_init);

static void __exit apple_clpc_driver_exit(void)
{
	WRITE_ONCE(apple_clpc_driver_probed, false);
	platform_driver_unregister(&apple_clpc_driver);
	if (apple_clpc_cpuhp_state > 0) {
		cpuhp_remove_multi_state(apple_clpc_cpuhp_state);
		apple_clpc_cpuhp_state = 0;
	}
}
module_exit(apple_clpc_driver_exit);

MODULE_DESCRIPTION("Apple SoC host performance controller floors");
MODULE_LICENSE("Dual MIT/GPL");

#if IS_BUILTIN(CONFIG_KUNIT) && !defined(MODULE)
#include "clpc-test.c"
#endif
