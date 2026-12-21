// SPDX-License-Identifier: MIT
/*
 * Copyright (c) 2026 Aurora Silicon
 *
 * Dynamic GPU frequency scaling (devfreq) for discrete Pascal (GP10x) GPUs
 * using the PPWR PMU hardware busy/total idle counters (0x10a504..0x10a54c).
 */
#include <linux/devfreq.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/pm_opp.h>
#include <linux/slab.h>
#include <linux/workqueue.h>

#include <core/option.h>
#include <subdev/clk.h>
#include <subdev/fb.h>

#include "nouveau_drv.h"
#include "gp100.h"

#define GP100_PMU_BUSY_NORM_MAX		1000U
#define GP100_MCLK_IDLE_PARK_MS		3000U
#define GP100_MCLK_IDLE_NORM_MAX	50U
#define GP100_MCLK_WAKE_NORM_MIN	100U

#define GP100_PMU_IDLE_CNTR_TOTAL	0U
#define GP100_PMU_IDLE_CNTR_BUSY	4U

#define GP100_PMU_IDLE_MASK(i)		(0x10a504U + ((i) * 16U))
#define GP100_PMU_IDLE_COUNT(i)		(0x10a508U + ((i) * 16U))
#define GP100_PMU_IDLE_CTRL(i)		(0x10a50cU + ((i) * 16U))
#define GP100_PMU_IDLE_THRESH(i)	(0x10a8a0U + ((i) * 4U))
#define GP100_PMU_IDLE_INTR		0x10a9e8U
#define GP100_PMU_IDLE_INTR_STATUS	0x10a9ecU

#define GP100_PMU_IDLE_COUNT_MASK	0x7fffffffU
#define GP100_PMU_IDLE_COUNT_RESET	BIT(31)
#define GP100_PMU_IDLE_CTRL_MODE_MASK	0x7U
#define GP100_PMU_IDLE_CTRL_BUSY	0x2U
#define GP100_PMU_IDLE_CTRL_ALWAYS	0x3U
#define GP100_PMU_IDLE_MASK_GR_CE2	(BIT(0) | BIT(21))

#define GP100_DEVFREQ_MAX_OPPS		32U
#define GP100_DEVFREQ_PLL_STEP_KHZ	250000U

struct gp100_devfreq {
	struct devfreq *devfreq;
	struct nvkm_clk *clk;
	struct devfreq_dev_profile profile;
	struct devfreq_simple_ondemand_data gov_data;
	struct work_struct stop_work;
	atomic_t stop_queued;
	unsigned long opp_hz[GP100_DEVFREQ_MAX_OPPS];
	unsigned int nr_opps;
	unsigned long min_hz;
	ktime_t busy_time;
	ktime_t total_time;
	ktime_t last_update;
	u32 last_norm;
	u32 last_dt_ms;
	u32 mclk_idle_ms;
	bool idle_mclk_enabled;
	bool mclk_parked;
};

enum gp100_mclk_idle_action {
	GP100_MCLK_IDLE_NONE = 0,
	GP100_MCLK_IDLE_PARK,
	GP100_MCLK_IDLE_UNPARK,
};

static enum gp100_mclk_idle_action
gp100_devfreq_idle_mclk_step(u32 *idle_ms, bool parked, bool pinned,
			     bool disp_active, bool at_min_freq,
			     u32 busy_norm, u32 *sample_ms)
{
	u32 dt_ms = *sample_ms;

	/* A governor can request multiple targets without sampling again. */
	*sample_ms = 0;
	if (pinned || disp_active || !at_min_freq ||
	    busy_norm >= GP100_MCLK_WAKE_NORM_MIN) {
		*idle_ms = 0;
		return parked ? GP100_MCLK_IDLE_UNPARK : GP100_MCLK_IDLE_NONE;
	}

	if (busy_norm <= GP100_MCLK_IDLE_NORM_MAX) {
		u32 add = min_t(u32, dt_ms, 500U);

		if (*idle_ms < GP100_MCLK_IDLE_PARK_MS)
			*idle_ms = min_t(u32, *idle_ms + add,
					 GP100_MCLK_IDLE_PARK_MS);
		if (!parked && add && *idle_ms >= GP100_MCLK_IDLE_PARK_MS)
			return GP100_MCLK_IDLE_PARK;
	} else {
		*idle_ms = 0;
	}

	return GP100_MCLK_IDLE_NONE;
}

static struct gp100_devfreq *
dev_to_gp100_devfreq(struct device *dev)
{
	struct nouveau_drm *drm = dev_get_drvdata(dev);
	struct nvkm_subdev *subdev;

	if (!drm || !drm->nvkm)
		return NULL;

	subdev = nvkm_device_subdev(drm->nvkm, NVKM_SUBDEV_CLK, 0);
	if (!subdev)
		return NULL;

	return gp100_clk_get_devfreq(nvkm_clk(subdev));
}

static void
gp100_devfreq_stop_work(struct work_struct *work)
{
	struct gp100_devfreq *df = container_of(work, struct gp100_devfreq,
						stop_work);
	struct devfreq *devfreq = READ_ONCE(df->devfreq);

	if (!IS_ERR_OR_NULL(devfreq))
		devfreq_suspend_device(devfreq);
}

/*
 * The devfreq monitor keeps polling until gp100_clk_fini() removes it, which
 * on a surprise removal only happens late in the driver remove. Once the GPU
 * is gone, stop the monitor (it cannot be suspended from its own callback)
 * instead of failing every poll.
 */
static bool
gp100_devfreq_lost(struct gp100_devfreq *df)
{
	if (!gp100_clk_device_lost(df->clk))
		return false;

	if (!atomic_xchg(&df->stop_queued, 1))
		schedule_work(&df->stop_work);
	return true;
}

static void
gp100_pmu_init_idle_counters(struct nvkm_device *device)
{
	u32 data;

	nvkm_wr32(device, GP100_PMU_IDLE_INTR, 0);
	nvkm_wr32(device, GP100_PMU_IDLE_THRESH(GP100_PMU_IDLE_CNTR_TOTAL),
		  GP100_PMU_IDLE_COUNT_MASK);

	data = nvkm_rd32(device, GP100_PMU_IDLE_CTRL(GP100_PMU_IDLE_CNTR_TOTAL));
	data &= ~GP100_PMU_IDLE_CTRL_MODE_MASK;
	data |= GP100_PMU_IDLE_CTRL_ALWAYS;
	nvkm_wr32(device, GP100_PMU_IDLE_CTRL(GP100_PMU_IDLE_CNTR_TOTAL), data);

	nvkm_wr32(device, GP100_PMU_IDLE_MASK(GP100_PMU_IDLE_CNTR_BUSY),
		  GP100_PMU_IDLE_MASK_GR_CE2);
	data = nvkm_rd32(device, GP100_PMU_IDLE_CTRL(GP100_PMU_IDLE_CNTR_BUSY));
	data &= ~GP100_PMU_IDLE_CTRL_MODE_MASK;
	data |= GP100_PMU_IDLE_CTRL_BUSY;
	nvkm_wr32(device, GP100_PMU_IDLE_CTRL(GP100_PMU_IDLE_CNTR_BUSY), data);
}

static void
gp100_devfreq_reset(struct gp100_devfreq *df)
{
	struct nvkm_device *device = df->clk->subdev.device;

	nvkm_wr32(device, GP100_PMU_IDLE_COUNT(GP100_PMU_IDLE_CNTR_BUSY),
		  GP100_PMU_IDLE_COUNT_RESET);
	nvkm_wr32(device, GP100_PMU_IDLE_COUNT(GP100_PMU_IDLE_CNTR_TOTAL),
		  GP100_PMU_IDLE_COUNT_RESET);
	nvkm_wr32(device, GP100_PMU_IDLE_INTR_STATUS, 1);

	gp100_clk_take_busy_ns(df->clk, &df->last_update);
	df->busy_time = 0;
	df->total_time = 0;
}

static int
gp100_devfreq_update_util(struct gp100_devfreq *df)
{
	struct nvkm_device *device = df->clk->subdev.device;
	u64 busy_cycles, total_cycles, fence_ns;
	u32 intr_status, norm, fence_norm = 0;
	ktime_t now;

	/* Validate the whole sample before consuming either load interval. */
	busy_cycles = nvkm_rd32(device, GP100_PMU_IDLE_COUNT(GP100_PMU_IDLE_CNTR_BUSY));
	if (busy_cycles == U32_MAX)
		goto failed;
	total_cycles = nvkm_rd32(device, GP100_PMU_IDLE_COUNT(GP100_PMU_IDLE_CNTR_TOTAL));
	if (total_cycles == U32_MAX)
		goto failed;
	intr_status = nvkm_rd32(device, GP100_PMU_IDLE_INTR_STATUS);
	if (intr_status == U32_MAX)
		goto failed;

	fence_ns = gp100_clk_take_busy_ns(df->clk, &now);
	nvkm_wr32(device, GP100_PMU_IDLE_COUNT(GP100_PMU_IDLE_CNTR_BUSY),
		  GP100_PMU_IDLE_COUNT_RESET);
	nvkm_wr32(device, GP100_PMU_IDLE_COUNT(GP100_PMU_IDLE_CNTR_TOTAL),
		  GP100_PMU_IDLE_COUNT_RESET);

	df->total_time = ktime_us_delta(now, df->last_update);
	if (df->total_time > 0)
		fence_norm = (u32)min_t(u64, GP100_PMU_BUSY_NORM_MAX,
					div64_u64(fence_ns * GP100_PMU_BUSY_NORM_MAX,
						  (u64)df->total_time * 1000U));

	busy_cycles &= GP100_PMU_IDLE_COUNT_MASK;
	total_cycles &= GP100_PMU_IDLE_COUNT_MASK;
	if (intr_status & 1U) {
		norm = GP100_PMU_BUSY_NORM_MAX;
		nvkm_wr32(device, GP100_PMU_IDLE_INTR_STATUS, 1);
	} else if (!total_cycles || busy_cycles > total_cycles) {
		norm = GP100_PMU_BUSY_NORM_MAX;
	} else {
		norm = (u32)div64_u64(busy_cycles * GP100_PMU_BUSY_NORM_MAX,
				      total_cycles);
	}

	/*
	 * The PMU counter only sees the graphics and copy engines. A client
	 * that waits for each job (latency-bound) also waits on the front
	 * end, host and completion path, which run slower at low clocks
	 * without showing up there, so its engine load stays low at every
	 * clock while its throughput still scales with the clock. Count the
	 * time any waited-on fence is outstanding as busy as well, as the
	 * panfrost/lima devfreq code does with jobs in flight.
	 */
	norm = max(norm, fence_norm);

	df->busy_time = div_u64(df->total_time * norm, GP100_PMU_BUSY_NORM_MAX);
	df->last_norm = norm;
	df->last_dt_ms = (u32)min_t(u64, div_u64(df->total_time, 1000U), 500U);
	df->last_update = now;
	return 0;

failed:
	return gp100_devfreq_lost(df) ? -ENODEV : -EIO;
}

static unsigned long
gp100_devfreq_account_opp(const struct gp100_devfreq *df, unsigned long hz)
{
	unsigned long best = hz;
	unsigned long best_diff = ULONG_MAX;
	unsigned int i;

	/*
	 * Transition accounting requires a frequency present in devfreq's OPP
	 * table. Normal selectable rates already match within 2%; an
	 * out-of-table thermal/VFE boot-NAFLL fallback maps to the nearest
	 * registered OPP here without altering get_cur_freq().
	 */
	for (i = 0; i < df->nr_opps; i++) {
		unsigned long opp = df->opp_hz[i];
		unsigned long diff = (hz > opp) ? (hz - opp) : (opp - hz);

		if (diff < best_diff) {
			best_diff = diff;
			best = opp;
		}
	}
	return best;
}

static unsigned long
gp100_devfreq_snap_opp(const struct gp100_devfreq *df, unsigned long hz)
{
	unsigned long opp = gp100_devfreq_account_opp(df, hz);
	unsigned long diff = hz > opp ? hz - opp : opp - hz;

	/* TRIM jitter windows can overlap at the sustained and peak rates. */
	return diff <= opp / 50 ? opp : hz;
}

static int
gp100_devfreq_get_cur_freq(struct device *dev, unsigned long *freq)
{
	struct gp100_devfreq *df = dev_to_gp100_devfreq(dev);
	int gpc2_khz;

	if (!df || gp100_devfreq_lost(df))
		return -ENODEV;

	gpc2_khz = nvkm_clk_read(df->clk, nv_clk_src_gpc);
	if (gpc2_khz <= 0)
		return -EIO;

	/* Core clock in Hz = gpc2clk (kHz) / 2 * 1000 = gpc2_khz * 500. */
	*freq = gp100_devfreq_snap_opp(df, (unsigned long)gpc2_khz * 500UL);
	return 0;
}

static void
gp100_devfreq_apply_idle_mclk(struct gp100_devfreq *df,
			      enum gp100_mclk_idle_action action)
{
	struct nvkm_device *device = df->clk->subdev.device;
	struct nvkm_ram *ram;
	int ret;

	if (action == GP100_MCLK_IDLE_NONE || !df->idle_mclk_enabled ||
	    !device->fb || !device->fb->ram)
		return;

	ram = device->fb->ram;
	if (action == GP100_MCLK_IDLE_UNPARK) {
		ret = gp100_ram_set_idle_park(ram, false);
		if (!ret) {
			df->mclk_parked = false;
		} else if (ret != -EBUSY) {
			df->mclk_parked = false;
			df->idle_mclk_enabled = false;
		}
	} else if (action == GP100_MCLK_IDLE_PARK) {
		ret = gp100_ram_set_idle_park(ram, true);
		if (!ret)
			df->mclk_parked = true;
		else if (ret == -EBUSY)
			df->mclk_idle_ms = 0;
		else
			df->idle_mclk_enabled = false;
	}
}

static int
gp100_devfreq_target(struct device *dev, unsigned long *freq, u32 flags)
{
	struct gp100_devfreq *df = dev_to_gp100_devfreq(dev);
	struct nvkm_device *device;
	struct nvkm_clk *base;
	enum gp100_mclk_idle_action mclk_act = GP100_MCLK_IDLE_NONE;
	u32 gpc2_req_khz, actual_khz = 0;
	bool pinned;
	int ret;

	if (!df || gp100_devfreq_lost(df))
		return -ENODEV;

	base = df->clk;
	device = base->subdev.device;
	pinned = gp100_clk_is_pinned(base);

	if (df->idle_mclk_enabled && device->fb && device->fb->ram) {
		struct nvkm_ram *ram = device->fb->ram;
		bool disp_active = gp100_ram_display_active(device);

		/*
		 * Channel allocation, job submission, and atomic modeset
		 * unpark synchronously before work hits the GPU; resync local
		 * state from RAM first.
		 */
		df->mclk_parked = gp100_ram_is_idle_parked(ram);
		if (!gp100_ram_idle_park_supported(ram)) {
			df->idle_mclk_enabled = false;
			df->mclk_parked = false;
		} else {
			mclk_act = gp100_devfreq_idle_mclk_step(&df->mclk_idle_ms,
								df->mclk_parked,
								pinned,
								disp_active,
								*freq <= df->min_hz,
								df->last_norm,
								&df->last_dt_ms);
			if (mclk_act == GP100_MCLK_IDLE_UNPARK)
				gp100_devfreq_apply_idle_mclk(df, mclk_act);
		}
	}

	/*
	 * Respect an explicit user pstate pin for the active power source
	 * only, while keeping the thermal and live VFE ceiling guard running.
	 */
	if (pinned) {
		gp100_clk_enforce_guard(base);
		ret = gp100_devfreq_get_cur_freq(dev, freq);
		if (!ret)
			*freq = gp100_devfreq_account_opp(df, *freq);
		return ret;
	}

	gpc2_req_khz = (u32)div_u64(*freq, 500U);
	ret = gp100_clk_set_gpc_khz(base, gpc2_req_khz, &actual_khz);
	if (ret == -EBUSY) {
		gp100_clk_enforce_guard(base);
		ret = gp100_devfreq_get_cur_freq(dev, freq);
		if (!ret)
			*freq = gp100_devfreq_account_opp(df, *freq);
		return ret;
	}
	if (ret)
		return ret;

	*freq = gp100_devfreq_account_opp(df,
					  (unsigned long)actual_khz * 500UL);

	if (mclk_act == GP100_MCLK_IDLE_PARK && *freq <= df->min_hz)
		gp100_devfreq_apply_idle_mclk(df, mclk_act);

	return 0;
}

static int
gp100_devfreq_get_dev_status(struct device *dev,
			     struct devfreq_dev_status *status)
{
	struct gp100_devfreq *df = dev_to_gp100_devfreq(dev);
	int ret;

	if (!df)
		return -ENODEV;

	ret = gp100_devfreq_get_cur_freq(dev, &status->current_frequency);
	if (ret)
		return ret;

	ret = gp100_devfreq_update_util(df);
	if (ret)
		return ret;

	status->busy_time = ktime_to_ns(df->busy_time);
	status->total_time = ktime_to_ns(df->total_time);
	return 0;
}

static void
gp100_devfreq_add_opp_khz(struct gp100_devfreq *df, struct device *dev,
			  u32 gpc2_khz, u32 max_khz, bool exact)
{
	unsigned long core_hz;
	unsigned int i;

	if (!gpc2_khz || gpc2_khz > max_khz || df->nr_opps >= GP100_DEVFREQ_MAX_OPPS)
		return;

	core_hz = (unsigned long)gpc2_khz * 500UL;
	for (i = 0; i < df->nr_opps; i++) {
		unsigned long opp = df->opp_hz[i];
		unsigned long diff = (core_hz > opp) ? (core_hz - opp)
						     : (opp - core_hz);

		if (!diff || (!exact && diff <= opp / 50))
			return;
	}

	if (!dev_pm_opp_add(dev, core_hz, 0))
		df->opp_hz[df->nr_opps++] = core_hz;
}

static int
gp100_devfreq_initial_khz(struct nvkm_clk *base, u32 max_khz)
{
	u32 actual_khz = 0;
	int khz, ret;

	/*
	 * Only a measured rate above the ceiling calls for a step down.
	 * A zero TRIM sample means the rate is unknown.
	 */
	khz = nvkm_clk_read(base, nv_clk_src_gpc);
	if (khz <= 0 || (u32)khz <= max_khz)
		return khz;

	ret = gp100_clk_set_gpc_khz(base, max_khz, &actual_khz);
	if (ret == -ENODEV && gp100_clk_device_lost(base))
		return -ENODEV;
	if (!ret && actual_khz)
		return actual_khz;
	return khz;
}

int
gp100_devfreq_init(struct nvkm_clk *base, struct gp100_devfreq **pdevfreq)
{
	struct nvkm_subdev *subdev = &base->subdev;
	struct nvkm_device *device = subdev->device;
	struct gp100_devfreq *df;
	unsigned long min_hz = ULONG_MAX, max_hz = 0;
	u32 boot_khz, sppll0_khz, max_khz;
	unsigned int i;
	int cur_khz;

	if (*pdevfreq)
		return 0;

	max_khz = gp100_clk_max_gpc_khz(base);
	boot_khz = gp100_clk_boot_gpc_khz(base);
	sppll0_khz = gp100_clk_sppll0_khz(base);
	if (!max_khz || !device->dev)
		return 0;

	df = kzalloc_obj(*df);
	if (!df)
		return -ENOMEM;

	df->clk = base;
	INIT_WORK(&df->stop_work, gp100_devfreq_stop_work);

	/*
	 * Register every selectable SPPLL0 half-step divider down to
	 * GP100_GPC2CLK_MIN_KHZ (plus boot NAFLL when within the ceiling) so
	 * every attainable frequency remains accounted for even if the live
	 * VBIOS VFE ceiling drops at runtime.
	 */
	if (sppll0_khz) {
		u32 ddiv;

		for (ddiv = 0; ddiv <= 62; ddiv++) {
			u32 rate_khz = (sppll0_khz * 2) / (2 + ddiv);

			if (rate_khz > max_khz)
				continue;
			if (rate_khz < GP100_GPC2CLK_MIN_KHZ)
				break;

			gp100_devfreq_add_opp_khz(df, device->dev, rate_khz,
						  max_khz, false);
		}
	}
	if (boot_khz >= GP100_GPC2CLK_MIN_KHZ && boot_khz <= max_khz)
		gp100_devfreq_add_opp_khz(df, device->dev, boot_khz, max_khz, false);

	/*
	 * Register evenly spaced GPCPLL OPPs above SPPLL0 up to the VBIOS
	 * maximum. Keep both sustained and peak PLL rates even when they
	 * fall inside the usual 2% jitter window.
	 */
	if (max_khz > sppll0_khz) {
		u32 top_khz = gp100_clk_snap_gpcpll_khz(base, max_khz);
		u32 base_khz = gp100_clk_base_gpc_khz(base);
		u32 base_snap = 0;
		u32 start_khz = sppll0_khz + GP100_DEVFREQ_PLL_STEP_KHZ;
		u32 khz;

		if (!top_khz)
			top_khz = max_khz;

		if (base_khz > sppll0_khz && base_khz <= top_khz) {
			base_snap = gp100_clk_snap_gpcpll_khz(base, base_khz);
			if (base_snap > sppll0_khz && base_snap <= top_khz)
				gp100_devfreq_add_opp_khz(df, device->dev,
							  base_snap, max_khz, true);
		}

		/* Reserve the peak before intermediate rates fill the table. */
		gp100_devfreq_add_opp_khz(df, device->dev, top_khz, max_khz, true);

		for (khz = start_khz; khz < top_khz;
		     khz += GP100_DEVFREQ_PLL_STEP_KHZ) {
			u32 snapped = gp100_clk_snap_gpcpll_khz(base, khz);

			if (!snapped || snapped <= sppll0_khz)
				continue;
			/* Leave >=3% margin below top_khz so top_khz stays distinct. */
			if ((top_khz - snapped) * 100U < top_khz * 3U)
				continue;
			gp100_devfreq_add_opp_khz(df, device->dev, snapped,
						  max_khz, false);
		}
	}

	if (!df->nr_opps) {
		kfree(df);
		return 0;
	}

	for (i = 0; i < df->nr_opps; i++) {
		min_hz = min(min_hz, df->opp_hz[i]);
		max_hz = max(max_hz, df->opp_hz[i]);
	}
	df->min_hz = min_hz;
	df->idle_mclk_enabled =
		nvkm_boolopt(device->cfgopt, "NvGp100IdleMclk", true) &&
		device->fb && gp100_ram_idle_park_supported(device->fb->ram);

	gp100_pmu_init_idle_counters(device);
	gp100_devfreq_reset(df);

	cur_khz = gp100_devfreq_initial_khz(base, max_khz);
	if (cur_khz < 0) {
		dev_pm_opp_remove_all_dynamic(device->dev);
		kfree(df);
		return cur_khz;
	}

	df->profile.timer = DEVFREQ_TIMER_DELAYED;
	df->profile.polling_ms = 100;
	/* Leave accounting uninitialized until the first valid target. */
	if (cur_khz)
		df->profile.initial_freq =
			gp100_devfreq_account_opp(df, (unsigned long)cur_khz * 500UL);
	df->profile.target = gp100_devfreq_target;
	df->profile.get_cur_freq = gp100_devfreq_get_cur_freq;
	df->profile.get_dev_status = gp100_devfreq_get_dev_status;

	df->gov_data.upthreshold = 35;
	df->gov_data.downdifferential = 10;

	*pdevfreq = df;

	df->devfreq = devfreq_add_device(device->dev, &df->profile,
					 DEVFREQ_GOV_SIMPLE_ONDEMAND,
					 &df->gov_data);
	if (IS_ERR(df->devfreq)) {
		long err = PTR_ERR(df->devfreq);

		*pdevfreq = NULL;
		disable_work_sync(&df->stop_work);
		dev_pm_opp_remove_all_dynamic(device->dev);
		kfree(df);
		nvkm_debug(subdev, "devfreq unavailable (%ld); manual pstate still active\n",
			   err);
		return 0;
	}

	nvkm_info(subdev, "devfreq enabled (simple_ondemand, core %lu..%lu MHz%s)\n",
		  min_hz / 1000000UL, max_hz / 1000000UL,
		  df->idle_mclk_enabled ? ", idle MCLK park" : "");
	return 0;
}

void
gp100_devfreq_fini(struct nvkm_clk *base, struct gp100_devfreq **pdevfreq)
{
	struct gp100_devfreq *df = *pdevfreq;

	if (!df)
		return;

	*pdevfreq = NULL;
	/*
	 * A callback that looked up df before it was unpublished can still
	 * queue stop_work until devfreq_remove_device() has drained it.
	 * Disable (not just cancel) the work first: an in-flight stop_work
	 * finishes while df->devfreq is still registered, and any later
	 * schedule_work() is a no-op, so nothing runs after kfree(df).
	 */
	disable_work_sync(&df->stop_work);
	if (df->devfreq)
		devfreq_remove_device(df->devfreq);
	if (base->subdev.device->dev)
		dev_pm_opp_remove_all_dynamic(base->subdev.device->dev);
	kfree(df);
}
