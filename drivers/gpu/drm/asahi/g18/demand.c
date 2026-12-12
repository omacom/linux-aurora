// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * G18: the CLPC's GPU input. While the GPU has work, the CLPC holds the
 * memory controller (DCS) and fabric floor — either at the top of its map, or
 * along the board's DT busy-share ladder (apple,gpu-busy-memory-states) using
 * the rolling GPU busy share reported here. Each job the driver waits for
 * holds the request from its start until it ends, however long it runs; the
 * request is dropped 16 ms after the last job ended.
 */

#include <linux/bug.h>
#include <linux/device.h>
#include <linux/jiffies.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/soc/apple/clpc.h>
#include <linux/string.h>
#include <linux/workqueue.h>

#define G18_DEMAND_IDLE_MS	16
#define G18_BUSY_WINDOW_NS	(200ULL * NSEC_PER_MSEC)
#define G18_BUSY_WINDOW_MAX_NS	(2000ULL * NSEC_PER_MSEC)
#define G18_BUSY_IDLE_RESET_NS	(100ULL * NSEC_PER_MSEC)
#define G18_BUSY_LONG_NS	(50ULL * NSEC_PER_MSEC)
#define G18_BUSY_LIFT_PERMILLE	800U

enum g18_busy_action {
	G18_BUSY_NONE = 0,
	G18_BUSY_SET,
	G18_BUSY_CLEAR,
};

struct g18_busy_update {
	enum g18_busy_action action;
	unsigned int permille;
};

/*
 * Per-window GPU busy-share tracker (0..1000 permille), matching the G16/G17
 * busy-share policy:
 *  - measures active job time (excluding idle gaps) over 200 ms windows;
 *  - preserves the window across brief inter-frame idle gaps (< 100 ms);
 *  - resets and clears CLPC's cached share on fresh work after >= 100 ms idle
 *    so new bursts start at the top column;
 *  - lifts immediately to 1000 permille while below the top column if a single
 *    unbroken run reaches 50 ms, or an active partial window of >= 50 ms
 *    reaches >= 800 permille actual busy time.
 */
struct g18_demand_busy {
	u64 window_start_ns;
	u64 busy_since_ns;
	u64 continuous_since_ns;
	u64 idle_since_ns;
	u64 busy_ns;
	bool has_window;
	bool busy;
	bool has_idle;
	bool below_top;
};

struct g18_demand {
	struct apple_clpc_gpu *gpu;
	struct delayed_work idle;
	struct delayed_work recheck;
	/* Orders CLPC active/busy updates against idle and recheck works. */
	struct mutex lock;
	unsigned int jobs;
	struct g18_demand_busy busy;
};

int g18_demand_get(struct device *dev, struct g18_demand **out);
void g18_demand_begin(struct g18_demand *demand);
void g18_demand_end(struct g18_demand *demand);
void g18_demand_put(struct g18_demand *demand);

static unsigned int g18_busy_permille(u64 busy_ns, u64 window_ns)
{
	u64 clamped, share;

	if (!window_ns)
		return 1000;
	clamped = min(busy_ns, window_ns);
	share = mul_u64_u32_div(clamped, 1000U, window_ns);
	return min_t(u64, share, 1000U);
}

static bool g18_busy_is_long_run(const struct g18_demand_busy *b, u64 now_ns)
{
	return b->busy && now_ns >= b->continuous_since_ns &&
	       now_ns - b->continuous_since_ns >= G18_BUSY_LONG_NS;
}

static void g18_busy_reset(struct g18_demand_busy *b)
{
	memset(b, 0, sizeof(*b));
}

static struct g18_busy_update g18_busy_sample(struct g18_demand_busy *b,
					      u64 now_ns, bool active)
{
	struct g18_busy_update upd = { .action = G18_BUSY_NONE };
	bool long_run = g18_busy_is_long_run(b, now_ns);
	u64 elapsed, busy;
	unsigned int permille;

	if (!b->has_window || now_ns < b->window_start_ns)
		return upd;
	elapsed = now_ns - b->window_start_ns;

	if (elapsed < G18_BUSY_WINDOW_NS) {
		if (b->below_top && active) {
			u64 in_flight = (b->busy && now_ns >= b->busy_since_ns) ?
					(now_ns - b->busy_since_ns) : 0;
			u64 actual_busy = b->busy_ns + in_flight;
			bool high_duty = elapsed >= G18_BUSY_LONG_NS &&
					 g18_busy_permille(actual_busy, elapsed) >=
					 G18_BUSY_LIFT_PERMILLE;

			if (long_run || high_duty) {
				b->below_top = false;
				upd.action = G18_BUSY_SET;
				upd.permille = 1000;
			}
		}
		return upd;
	}

	if (b->busy && now_ns >= b->busy_since_ns) {
		b->busy_ns += now_ns - b->busy_since_ns;
		b->busy_since_ns = now_ns;
	}
	busy = b->busy_ns;
	b->busy_ns = 0;
	b->window_start_ns = now_ns;

	if (elapsed > G18_BUSY_WINDOW_MAX_NS && !long_run) {
		b->below_top = false;
		upd.action = G18_BUSY_CLEAR;
		return upd;
	}

	permille = long_run ? 1000U : g18_busy_permille(busy, elapsed);
	b->below_top = permille < 1000U;
	upd.action = G18_BUSY_SET;
	upd.permille = permille;
	return upd;
}

static struct g18_busy_update g18_busy_begin(struct g18_demand_busy *b,
					     u64 now_ns)
{
	struct g18_busy_update upd = { .action = G18_BUSY_NONE };

	if (!b->busy) {
		if (b->has_idle && now_ns >= b->idle_since_ns &&
		    now_ns - b->idle_since_ns >= G18_BUSY_IDLE_RESET_NS) {
			g18_busy_reset(b);
			upd.action = G18_BUSY_CLEAR;
		}
		b->has_idle = false;
		if (!b->has_window) {
			b->has_window = true;
			b->window_start_ns = now_ns;
			b->busy_ns = 0;
		}
		b->busy = true;
		b->busy_since_ns = now_ns;
		b->continuous_since_ns = now_ns;
		if (upd.action == G18_BUSY_CLEAR)
			return upd;
	}

	return g18_busy_sample(b, now_ns, true);
}

static struct g18_busy_update g18_busy_end(struct g18_demand_busy *b,
					   u64 now_ns)
{
	if (b->busy) {
		if (now_ns >= b->busy_since_ns)
			b->busy_ns += now_ns - b->busy_since_ns;
		b->busy = false;
		b->has_idle = true;
		b->idle_since_ns = now_ns;
	}
	return g18_busy_sample(b, now_ns, false);
}

/*
 * Delay (ns) until the next busy-share event while a job is in flight:
 * either a 50 ms long-run/high-duty lift while below the top column, or the
 * end of the 200 ms measurement window. Returns 0 when no recheck is needed.
 */
static u64 g18_busy_recheck_delay_ns(const struct g18_demand_busy *b,
				     u64 now_ns)
{
	u64 delay = 0;

	if (!b->busy || !b->has_window)
		return 0;

	if (now_ns < b->window_start_ns + G18_BUSY_WINDOW_NS)
		delay = b->window_start_ns + G18_BUSY_WINDOW_NS - now_ns;
	else
		delay = NSEC_PER_MSEC;

	if (b->below_top) {
		u64 long_rem;

		if (now_ns < b->continuous_since_ns + G18_BUSY_LONG_NS)
			long_rem = b->continuous_since_ns + G18_BUSY_LONG_NS - now_ns;
		else
			long_rem = NSEC_PER_MSEC;
		delay = min(delay, long_rem);

		if (b->busy_ns && now_ns < b->window_start_ns + G18_BUSY_LONG_NS) {
			u64 duty_rem = b->window_start_ns + G18_BUSY_LONG_NS - now_ns;

			delay = min(delay, duty_rem);
		}
	}

	return max_t(u64, delay, NSEC_PER_MSEC);
}

static void g18_demand_apply_update(struct g18_demand *demand,
				    struct g18_busy_update upd)
{
	if (upd.action == G18_BUSY_CLEAR)
		apple_clpc_gpu_clear_busy(demand->gpu);
	else if (upd.action == G18_BUSY_SET)
		apple_clpc_gpu_set_busy(demand->gpu, upd.permille);
}

static void g18_demand_schedule_recheck_locked(struct g18_demand *demand,
					       u64 now_ns)
{
	u64 delay_ns = g18_busy_recheck_delay_ns(&demand->busy, now_ns);

	if (delay_ns)
		mod_delayed_work(system_dfl_wq, &demand->recheck,
				 nsecs_to_jiffies(delay_ns) ?: 1);
}

static void g18_demand_idle(struct work_struct *work)
{
	struct g18_demand *demand =
		container_of(to_delayed_work(work), struct g18_demand, idle);

	mutex_lock(&demand->lock);
	if (!demand->jobs)
		apple_clpc_gpu_set_active(demand->gpu, false);
	mutex_unlock(&demand->lock);
}

static void g18_demand_recheck(struct work_struct *work)
{
	struct g18_demand *demand =
		container_of(to_delayed_work(work), struct g18_demand, recheck);
	u64 now_ns;

	mutex_lock(&demand->lock);
	if (demand->jobs) {
		now_ns = ktime_get_ns();
		g18_demand_apply_update(demand,
					g18_busy_sample(&demand->busy, now_ns, true));
		g18_demand_schedule_recheck_locked(demand, now_ns);
	}
	mutex_unlock(&demand->lock);
}

/*
 * *out is NULL without an apple,clpc provider, or when the provider refuses the
 * GPU input: the GPU then runs without the floor. -EPROBE_DEFER while the
 * provider has not probed yet, and -ENOMEM, are returned for the probe to act
 * on, before it touches the GPU.
 */
int g18_demand_get(struct device *dev, struct g18_demand **out)
{
	struct apple_clpc_gpu *gpu = NULL;
	struct g18_demand *demand;
	int ret = apple_clpc_gpu_get(dev, &gpu);

	*out = NULL;
	if (ret == -EPROBE_DEFER || ret == -ENOMEM)
		return ret;
	if (ret || !gpu) {
		if (ret)
			dev_warn(dev, "G18: no CLPC GPU input: %d\n", ret);
		return 0;
	}
	demand = kzalloc(sizeof(*demand), GFP_KERNEL);
	if (!demand) {
		apple_clpc_gpu_put(gpu);
		return -ENOMEM;
	}
	demand->gpu = gpu;
	INIT_DELAYED_WORK(&demand->idle, g18_demand_idle);
	INIT_DELAYED_WORK(&demand->recheck, g18_demand_recheck);
	mutex_init(&demand->lock);
	*out = demand;
	return 0;
}

/* A job started: hold the floor until it ends and track GPU busy share. */
void g18_demand_begin(struct g18_demand *demand)
{
	struct g18_busy_update upd;
	u64 now_ns;

	if (!demand)
		return;
	mutex_lock(&demand->lock);
	now_ns = ktime_get_ns();
	demand->jobs++;
	upd = g18_busy_begin(&demand->busy, now_ns);
	g18_demand_apply_update(demand, upd);
	apple_clpc_gpu_set_active(demand->gpu, true);
	g18_demand_schedule_recheck_locked(demand, now_ns);
	mutex_unlock(&demand->lock);
}

/* A job ended: drop the floor 16 ms after the last one, unless another starts. */
void g18_demand_end(struct g18_demand *demand)
{
	u64 now_ns;

	if (!demand)
		return;
	mutex_lock(&demand->lock);
	if (!WARN_ON_ONCE(!demand->jobs)) {
		demand->jobs--;
		now_ns = ktime_get_ns();
		if (!demand->jobs) {
			g18_demand_apply_update(demand,
						g18_busy_end(&demand->busy, now_ns));
			cancel_delayed_work(&demand->recheck);
			mod_delayed_work(system_dfl_wq, &demand->idle,
					 msecs_to_jiffies(G18_DEMAND_IDLE_MS));
		} else {
			g18_demand_apply_update(demand,
						g18_busy_sample(&demand->busy, now_ns, true));
		}
	}
	mutex_unlock(&demand->lock);
}

/* With no job left: stop pending work, drop the request and the CLPC reference. */
void g18_demand_put(struct g18_demand *demand)
{
	if (!demand)
		return;
	cancel_delayed_work_sync(&demand->idle);
	cancel_delayed_work_sync(&demand->recheck);
	apple_clpc_gpu_put(demand->gpu);
	mutex_destroy(&demand->lock);
	kfree(demand);
}
