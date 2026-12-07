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

#include <subdev/clk.h>

#include "nouveau_drv.h"
#include "gp100.h"

#define GP100_PMU_BUSY_NORM_MAX		1000U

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
	unsigned long opp_hz[GP100_DEVFREQ_MAX_OPPS];
	unsigned int nr_opps;
	ktime_t busy_time;
	ktime_t total_time;
	ktime_t last_update;
};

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

	df->busy_time = 0;
	df->total_time = 0;
	df->last_update = ktime_get();
}

static void
gp100_devfreq_update_util(struct gp100_devfreq *df)
{
	struct nvkm_device *device = df->clk->subdev.device;
	u64 busy_cycles, total_cycles;
	u32 intr_status, norm;
	ktime_t now = ktime_get();

	df->total_time = ktime_us_delta(now, df->last_update);

	busy_cycles = nvkm_rd32(device,
				GP100_PMU_IDLE_COUNT(GP100_PMU_IDLE_CNTR_BUSY)) &
		      GP100_PMU_IDLE_COUNT_MASK;
	total_cycles = nvkm_rd32(device,
				 GP100_PMU_IDLE_COUNT(GP100_PMU_IDLE_CNTR_TOTAL)) &
		       GP100_PMU_IDLE_COUNT_MASK;
	intr_status = nvkm_rd32(device, GP100_PMU_IDLE_INTR_STATUS) & 1U;

	nvkm_wr32(device, GP100_PMU_IDLE_COUNT(GP100_PMU_IDLE_CNTR_BUSY),
		  GP100_PMU_IDLE_COUNT_RESET);
	nvkm_wr32(device, GP100_PMU_IDLE_COUNT(GP100_PMU_IDLE_CNTR_TOTAL),
		  GP100_PMU_IDLE_COUNT_RESET);

	if (intr_status) {
		norm = GP100_PMU_BUSY_NORM_MAX;
		nvkm_wr32(device, GP100_PMU_IDLE_INTR_STATUS, 1);
	} else if (!total_cycles || busy_cycles > total_cycles) {
		norm = GP100_PMU_BUSY_NORM_MAX;
	} else {
		norm = (u32)div64_u64(busy_cycles * GP100_PMU_BUSY_NORM_MAX,
				      total_cycles);
	}

	df->busy_time = div_u64(df->total_time * norm, GP100_PMU_BUSY_NORM_MAX);
	df->last_update = now;
}

static unsigned long
gp100_devfreq_snap_opp(const struct gp100_devfreq *df, unsigned long hz)
{
	unsigned int i;

	/* Snap minor (+/-2%) TRIM counter jitter to the matching OPP. */
	for (i = 0; i < df->nr_opps; i++) {
		unsigned long opp = df->opp_hz[i];
		unsigned long diff = (hz > opp) ? (hz - opp) : (opp - hz);

		if (diff * 100UL <= opp * 2UL)
			return opp;
	}
	return hz;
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

static int
gp100_devfreq_get_cur_freq(struct device *dev, unsigned long *freq)
{
	struct gp100_devfreq *df = dev_to_gp100_devfreq(dev);
	int gpc2_khz;

	if (!df)
		return -ENODEV;

	gpc2_khz = nvkm_clk_read(df->clk, nv_clk_src_gpc);
	if (gpc2_khz <= 0)
		return -EIO;

	/* Core clock in Hz = gpc2clk (kHz) / 2 * 1000 = gpc2_khz * 500. */
	*freq = gp100_devfreq_snap_opp(df, (unsigned long)gpc2_khz * 500UL);
	return 0;
}

static int
gp100_devfreq_target(struct device *dev, unsigned long *freq, u32 flags)
{
	struct gp100_devfreq *df = dev_to_gp100_devfreq(dev);
	struct nvkm_clk *base;
	u32 gpc2_req_khz, actual_khz = 0;
	int ret;

	if (!df)
		return -ENODEV;

	base = df->clk;

	/*
	 * Respect an explicit user pstate pin for the active power source
	 * only, while keeping the thermal and live VFE ceiling guard running.
	 */
	if (gp100_clk_is_pinned(base)) {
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

	gp100_devfreq_update_util(df);

	status->busy_time = ktime_to_ns(df->busy_time);
	status->total_time = ktime_to_ns(df->total_time);

	gp100_devfreq_reset(df);
	return 0;
}

static void
gp100_devfreq_add_opp_khz(struct gp100_devfreq *df, struct device *dev,
			  u32 gpc2_khz, u32 max_khz)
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

		if (diff * 100UL <= opp * 2UL)
			return;
	}

	if (!dev_pm_opp_add(dev, core_hz, 0))
		df->opp_hz[df->nr_opps++] = core_hz;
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
						  max_khz);
		}
	}
	if (boot_khz >= GP100_GPC2CLK_MIN_KHZ && boot_khz <= max_khz)
		gp100_devfreq_add_opp_khz(df, device->dev, boot_khz, max_khz);

	/*
	 * Register evenly spaced GPCPLL OPPs above SPPLL0 up to the VBIOS
	 * maximum, always keeping the VBIOS base point and top VBIOS boost
	 * rung distinct (>2% gap).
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
							  base_snap, max_khz);
		}

		for (khz = start_khz; khz < top_khz;
		     khz += GP100_DEVFREQ_PLL_STEP_KHZ) {
			u32 snapped = gp100_clk_snap_gpcpll_khz(base, khz);

			if (!snapped || snapped <= sppll0_khz)
				continue;
			/* Leave >=3% margin below top_khz so top_khz stays distinct. */
			if ((top_khz - snapped) * 100U < top_khz * 3U)
				continue;
			gp100_devfreq_add_opp_khz(df, device->dev, snapped,
						  max_khz);
		}

		gp100_devfreq_add_opp_khz(df, device->dev, top_khz, max_khz);
	}

	if (!df->nr_opps) {
		kfree(df);
		return 0;
	}

	for (i = 0; i < df->nr_opps; i++) {
		min_hz = min(min_hz, df->opp_hz[i]);
		max_hz = max(max_hz, df->opp_hz[i]);
	}

	gp100_pmu_init_idle_counters(device);
	gp100_devfreq_reset(df);

	cur_khz = nvkm_clk_read(base, nv_clk_src_gpc);
	if (cur_khz <= 0 || (u32)cur_khz > max_khz) {
		u32 actual_khz = 0;

		if (!gp100_clk_set_gpc_khz(base, max_khz, &actual_khz) &&
		    actual_khz)
			cur_khz = actual_khz;
	}
	df->profile.timer = DEVFREQ_TIMER_DELAYED;
	df->profile.polling_ms = 100;
	df->profile.initial_freq =
		gp100_devfreq_account_opp(df, (cur_khz > 0)
					      ? (unsigned long)cur_khz * 500UL
					      : max_hz);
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
		dev_pm_opp_remove_all_dynamic(device->dev);
		kfree(df);
		nvkm_debug(subdev, "devfreq unavailable (%ld); manual pstate still active\n",
			   err);
		return 0;
	}

	nvkm_info(subdev, "devfreq enabled (simple_ondemand, core %lu..%lu MHz)\n",
		  min_hz / 1000000UL, max_hz / 1000000UL);
	return 0;
}

void
gp100_devfreq_fini(struct nvkm_clk *base, struct gp100_devfreq **pdevfreq)
{
	struct gp100_devfreq *df = *pdevfreq;

	if (!df)
		return;

	*pdevfreq = NULL;
	if (df->devfreq)
		devfreq_remove_device(df->devfreq);
	if (base->subdev.device->dev)
		dev_pm_opp_remove_all_dynamic(base->subdev.device->dev);
	kfree(df);
}
