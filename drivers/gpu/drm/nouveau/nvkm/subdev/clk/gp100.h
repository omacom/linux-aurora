/* SPDX-License-Identifier: MIT */
#ifndef __NVKM_CLK_GP100_H__
#define __NVKM_CLK_GP100_H__
#include <linux/ktime.h>
#include "priv.h"

struct gp100_devfreq;

#define GP100_GPC2CLK_MIN_KHZ		400000

int gp100_clk_set_gpc_khz(struct nvkm_clk *base, u32 gpc2_khz, u32 *actual_khz);
bool gp100_clk_device_lost(struct nvkm_clk *base);
bool gp100_clk_is_pinned(struct nvkm_clk *base);
void gp100_clk_enforce_guard(struct nvkm_clk *base);
u32 gp100_clk_boot_gpc_khz(struct nvkm_clk *base);
u32 gp100_clk_base_gpc_khz(struct nvkm_clk *base);
u32 gp100_clk_sppll0_khz(struct nvkm_clk *base);
u32 gp100_clk_max_gpc_khz(struct nvkm_clk *base);
u32 gp100_clk_snap_gpcpll_khz(struct nvkm_clk *base, u32 target_khz);
struct gp100_devfreq *gp100_clk_get_devfreq(struct nvkm_clk *base);
u64 gp100_clk_take_busy_ns(struct nvkm_clk *base, ktime_t *stamp);

#if IS_ENABLED(CONFIG_PM_DEVFREQ)
int gp100_devfreq_init(struct nvkm_clk *base, struct gp100_devfreq **pdevfreq);
void gp100_devfreq_fini(struct nvkm_clk *base, struct gp100_devfreq **pdevfreq);
#else
static inline int
gp100_devfreq_init(struct nvkm_clk *base, struct gp100_devfreq **pdevfreq)
{
	return 0;
}

static inline void
gp100_devfreq_fini(struct nvkm_clk *base, struct gp100_devfreq **pdevfreq)
{
}
#endif

#endif
