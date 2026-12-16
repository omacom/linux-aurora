/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
#ifndef APPLE_PMP_HOLD_H
#define APPLE_PMP_HOLD_H

#include <linux/errno.h>
#include <linux/limits.h>
#include <linux/math64.h>
#include <linux/soc/apple/pmp-cooling.h>
#include <linux/types.h>

/*
 * Minimum window over which CPU idle counters are integrated before declaring
 * the package idle. Chosen as half the 100 ms slow poll cadence (matching the
 * 50 ms minimum slope window in apple_pmp_cooling_sample()) so every slow poll
 * advances the window despite timer jitter, while brief wakeups during 5 ms
 * fast polling are amortized instead of looking like sustained load.
 */
#define APPLE_PMP_IDLE_WINDOW_NS	50000000ULL
/*
 * Summed busy permille across all online CPUs below which the package is
 * considered idle (250 permille = 25% of one core across the whole SoC).
 * Heuristic chosen well below a single-core sustained workload (1000 permille)
 * so any real CPU load immediately starts the 2 s APPLE_PMP_GATED_HOLD_NS
 * fail-closed clock, while still allowing background timer/IRQ jitter across
 * all cores (~2.5% per core on a 10-core T8132) to count as idle.
 */
#define APPLE_PMP_IDLE_BUSY_PERMILLE	250U
/*
 * Absolute fail-closed cap on time without a real PMP SRAM temperature sample,
 * even while CPUs appear idle (~4x the longest observed 3.8 s benign idle
 * all-dark stretch at 100 ms polling on T8132). Bounds non-CPU workloads
 * (GPU, ANE, media engines with gated CPU clusters) so thermal fault detection
 * can never be suppressed indefinitely.
 */
#define APPLE_PMP_GATED_IDLE_CAP_NS	15000000000ULL
/*
 * How long an idle, dark poll looks at the fast cadence once a dark span has
 * outlasted APPLE_PMP_GATED_HOLD_NS (see apple_pmp_dark_fast()). Over six
 * times the 300 ms period of the idle reading bursts seen on J604, so the
 * window catches a burst; a source that stays dark goes back to the slow
 * cadence after it.
 */
#define APPLE_PMP_DARK_FAST_NS		2000000000ULL

struct apple_pmp_gated_hold {
	u64 valid_ns;
	u64 real_valid_ns;
	/*
	 * Start of the current dark span: the last real reading, or the first
	 * dark sample when there was none. Kept when the hold fails closed.
	 */
	u64 dark_ns;
	long valid_mc;
};

static inline void apple_pmp_gated_hold_reset(struct apple_pmp_gated_hold *h)
{
	h->valid_ns = 0;
	h->real_valid_ns = 0;
	h->dark_ns = 0;
	h->valid_mc = 0;
}

/*
 * Across system sleep (deep sleep or s2idle) the samplers are paused, so the
 * busy-hold clock restarts at the wake: the first post-wake dark reads get the
 * normal APPLE_PMP_GATED_HOLD_NS. The absolute cap is not renewed. Only a real
 * sensor read does that, and ktime_get_ns() does not count suspended time, so
 * the sleep itself does not spend it. .complete also runs after an aborted
 * suspend; repeated resumes without a sample must not stretch the cap.
 * A dark span restarts at the wake, so each wake gets one idle fast window.
 */
static inline void apple_pmp_gated_hold_resume(struct apple_pmp_gated_hold *h,
					       u64 now)
{
	if (h->dark_ns)
		h->dark_ns = now;
	if (h->valid_ns && h->real_valid_ns &&
	    h->valid_mc < APPLE_PMP_GATED_HOLD_MC)
		h->valid_ns = now;
}

/*
 * Convert accumulated busy and wall time across @cpus online CPUs into summed
 * single-core permille (1000 = one fully busy core across the SoC) with a
 * single division so per-CPU truncation cannot hide spread-out load.
 */
static inline unsigned int
apple_pmp_cpus_busy_permille(u64 busy, u64 wall, unsigned int cpus)
{
	u64 scale;

	if (!cpus || !wall)
		return 1000;
	if (busy >= wall)
		return cpus * 1000;
	scale = (u64)cpus * 1000ULL;
	if (busy > U64_MAX / scale)
		return cpus * 1000;
	return (unsigned int)div64_u64(busy * scale, wall);
}

struct apple_pmp_cpu_sample {
	u64 idle;
	u64 wall;
};

struct apple_pmp_idle_tracker {
	u64 window_ns;
	bool cpus_idle;
};

struct apple_pmp_idle_acc {
	u64 busy;
	u64 wall;
	unsigned int seen;
	bool valid;
};

static inline void
apple_pmp_idle_tracker_reset(struct apple_pmp_idle_tracker *t)
{
	t->window_ns = 0;
	t->cpus_idle = false;
}

static inline bool
apple_pmp_idle_window_due(const struct apple_pmp_idle_tracker *t, u64 now)
{
	return !(t->window_ns && now >= t->window_ns &&
		 now - t->window_ns < APPLE_PMP_IDLE_WINDOW_NS);
}

static inline void apple_pmp_idle_begin(struct apple_pmp_idle_acc *acc,
					bool primed)
{
	acc->busy = 0;
	acc->wall = 0;
	acc->seen = 0;
	acc->valid = primed;
}

static inline void apple_pmp_idle_add_cpu(struct apple_pmp_idle_acc *acc,
					  struct apple_pmp_cpu_sample *prev,
					  bool online, u64 idle, u64 wall)
{
	u64 prev_wall, prev_idle, dw, di;

	if (!online) {
		prev->wall = 0;
		return;
	}
	prev_wall = prev->wall;
	prev_idle = prev->idle;
	prev->wall = wall;
	prev->idle = idle;
	if (!acc->valid || !prev_wall || wall <= prev_wall) {
		acc->valid = false;
		return;
	}
	dw = wall - prev_wall;
	if (idle <= prev_idle) {
		acc->busy += dw;
	} else {
		di = idle - prev_idle;
		if (di < dw)
			acc->busy += dw - di;
	}
	acc->wall += dw;
	acc->seen++;
}

static inline bool apple_pmp_idle_finish(struct apple_pmp_idle_tracker *t,
					 const struct apple_pmp_idle_acc *acc,
					 u64 now)
{
	t->window_ns = now;
	t->cpus_idle = acc->valid && acc->seen > 0 &&
		       apple_pmp_cpus_busy_permille(acc->busy, acc->wall,
						    acc->seen) <
		       APPLE_PMP_IDLE_BUSY_PERMILLE;
	return t->cpus_idle;
}

/*
 * GPU rail (PP1b) power that counts as GPU work, which can heat the die while
 * every die record is dark. A J773g reads 0-43 mW idling on a display, and
 * 1630 mW under a light GPU load (gpubench compute.light). This is the middle of
 * that gap on a log scale, so idle rail noise doesn't end a hold.
 */
#define APPLE_PMP_GPU_BUSY_MW		250U

/*
 * Whether nothing measured heats the die. A failed rail read says nothing about
 * the GPU, and the power policy already keeps the CPUs and GPU at their floor
 * for it.
 */
static inline bool apple_pmp_die_idle(bool cpus_idle, int rail_error,
				      unsigned int gpu_mw)
{
	return cpus_idle && (rail_error || gpu_mw < APPLE_PMP_GPU_BUSY_MW);
}

/*
 * Resolve a raw PMP hotspot sample against the power-gated sensor hold.
 *
 * PMP marks a cluster's die sensors invalid (-ENODATA) while the cluster is
 * power-gated in WFI. While the last real valid reading was cool
 * (< APPLE_PMP_GATED_HOLD_MC) and within APPLE_PMP_GATED_IDLE_CAP_NS:
 * - When @idle (see apple_pmp_die_idle()), hold the last valid reading and
 *   advance valid_ns so the APPLE_PMP_GATED_HOLD_NS timeout starts when CPU or
 *   GPU work begins.
 * - When the CPUs or the GPU are busy (or CPU idle state is unconfirmed), hold
 *   only for up to APPLE_PMP_GATED_HOLD_NS.
 *
 * A warmer reading below passive throttling is held only across a single
 * transient PMP SRAM refresh glitch (APPLE_PMP_TRANSIENT_HOLD_NS after the
 * real sample). Any non-ENODATA fault, hotter reading, or expired hold/cap
 * clears both valid_ns and real_valid_ns so fault recovery always requires a
 * fresh valid sensor sample from PMP SRAM.
 */
static inline int apple_pmp_gated_hold_sample(struct apple_pmp_gated_hold *h,
					      u64 now, long *mc, int ret,
					      bool idle)
{
	if (!ret) {
		h->valid_ns = now;
		h->real_valid_ns = now;
		h->dark_ns = now;
		h->valid_mc = *mc;
		return 0;
	}
	if (ret == -ENODATA && !h->dark_ns)
		h->dark_ns = now;
	if (ret == -ENODATA && h->valid_ns && h->real_valid_ns &&
	    now >= h->real_valid_ns &&
	    now - h->real_valid_ns < APPLE_PMP_GATED_IDLE_CAP_NS) {
		/*
		 * Ride out cool dark stretches or a single transient refresh
		 * glitch below passive throttling via apple_pmp_hold_nodata().
		 */
		if (apple_pmp_hold_nodata(h->valid_ns, h->valid_mc, now, idle)) {
			*mc = h->valid_mc;
			if (idle && h->valid_mc < APPLE_PMP_GATED_HOLD_MC)
				h->valid_ns = now;
			return 0;
		}
	}
	h->valid_ns = 0;
	h->real_valid_ns = 0;
	return ret;
}

/*
 * Whether a zone disable comes from the thermal core giving up on the sensor.
 * thermal_zone_broken_disable() runs in the task whose temperature read just
 * failed, inside that same update, and the core's updates that back off and
 * give up run from workqueues. A disable written by user space comes from a
 * user task. Only the core's disable may be undone automatically once the
 * sensor reads again: a zone an operator disabled stays disabled.
 */

/*
 * The failed reader to remember: kernel threads only, so a user task that
 * reads a failing temp and then writes mode from the same thread is never
 * taken for the core.
 */
static inline const void *apple_pmp_fault_reader(const void *task, bool kthread)
{
	return kthread ? task : NULL;
}

static inline bool apple_pmp_fault_disable(const void *failed_reader,
					   const void *caller, int error)
{
	return failed_reader && failed_reader == caller &&
	       error && error != -EAGAIN;
}

/*
 * A light load runs its cluster for only part of each slow period, and a load
 * with a matching period can keep every slow sample in the gated part until the
 * hold expires. Look for a real reading at the fast cadence while the sensors
 * are dark (@ret is the raw sample's) and the die is not idle (CPUs or GPU busy).
 *
 * An idle machine can publish its readings in bursts shorter than the slow
 * period, and a slow poll that keeps missing them reaches
 * APPLE_PMP_GATED_IDLE_CAP_NS with no real reading. So once a dark span
 * (since @dark_ns, see struct apple_pmp_gated_hold; 0 before any sample) has
 * outlasted APPLE_PMP_GATED_HOLD_NS, look at the fast cadence while idle too,
 * for APPLE_PMP_DARK_FAST_NS. A real reading in that window starts a new span;
 * a source that stays dark goes back to the slow cadence.
 */
static inline bool apple_pmp_dark_fast(int ret, bool idle, u64 dark_ns,
				       u64 now)
{
	if (ret != -ENODATA)
		return false;
	if (!idle)
		return true;
	return dark_ns && now >= dark_ns + APPLE_PMP_GATED_HOLD_NS &&
	       now - dark_ns < APPLE_PMP_GATED_HOLD_NS + APPLE_PMP_DARK_FAST_NS;
}

/*
 * Combined production cadence decision shared by apple_pmp_sample() and policy
 * tests: fast whenever either cooling state/temperature/fault requires it or a
 * dark-sensor span is inside its fast probe window.
 */
static inline bool apple_pmp_poll_fast(const struct apple_pmp_cooling *cooling,
				       long held_mc, int held_ret, int raw_ret,
				       bool die_idle, u64 dark_ns, u64 now)
{
	return apple_pmp_cooling_fast(cooling, held_mc, held_ret) ||
	       apple_pmp_dark_fast(raw_ret, die_idle, dark_ns, now);
}

enum apple_pmp_zone_action {
	APPLE_PMP_ZONE_NONE,
	APPLE_PMP_ZONE_UPDATE,
	APPLE_PMP_ZONE_REENABLE,
};

struct apple_pmp_zone_notify {
	u64 governor_ns;
	bool in_error;
	bool reenable_pending;
};

static inline void
apple_pmp_zone_notify_reset(struct apple_pmp_zone_notify *z)
{
	z->governor_ns = 0;
	z->in_error = false;
	z->reenable_pending = false;
}

/*
 * Decide how apple_pmp_poll_work() should notify thermal_core:
 * - On fault entry, notify once so thermal_core runs its own exponential
 *   recheck backoff (~330 s before thermal_zone_broken_disable() on
 *   non-EAGAIN faults; -EAGAIN rechecks every 250 ms without backing off)
 *   instead of burning through all backoff steps at our 100 ms governor rate.
 * - On recovery, if thermal_zone_broken_disable() disabled the zone during the
 *   fault, re-enable it cleanly (keeping the 200 ms cool recovery ramp from
 *   guard level 8) and push an immediate zone update on the next good poll.
 * - Otherwise throttle normal updates to @interval_ns.
 */
static inline enum apple_pmp_zone_action
apple_pmp_zone_notify_step(struct apple_pmp_zone_notify *z, u64 now, int ret,
			   bool fault_disabled, u64 interval_ns)
{
	if (ret) {
		z->reenable_pending = false;
		if (!z->in_error) {
			z->in_error = true;
			z->governor_ns = now;
			return APPLE_PMP_ZONE_UPDATE;
		}
		return APPLE_PMP_ZONE_NONE;
	}
	if (fault_disabled) {
		if (!z->reenable_pending || now < z->governor_ns ||
		    now - z->governor_ns >= interval_ns) {
			z->in_error = true;
			z->reenable_pending = true;
			z->governor_ns = now;
			return APPLE_PMP_ZONE_REENABLE;
		}
		return APPLE_PMP_ZONE_NONE;
	}
	z->reenable_pending = false;
	if (z->in_error || now < z->governor_ns ||
	    now - z->governor_ns >= interval_ns) {
		z->in_error = false;
		z->governor_ns = now;
		return APPLE_PMP_ZONE_UPDATE;
	}
	return APPLE_PMP_ZONE_NONE;
}
#endif
