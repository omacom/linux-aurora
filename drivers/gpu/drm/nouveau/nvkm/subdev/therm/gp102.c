// SPDX-License-Identifier: MIT
/*
 * Copyright (c) 2014-2018, NVIDIA CORPORATION.  All rights reserved.
 * Copyright (c) 2026 Aurora Silicon
 *
 * Pascal (GP102..GP108) engine-, block-, and second-level clock gating
 * (ELCG/BLCG/SLCG). Register values are derived from NVIDIA's MIT-licensed
 * nvgpu gp106_gating_reglist.c and therm_gp106.c. GR SLCG/BLCG is applied
 * via gr->func->clkgate_pack during gf100_gr_init() once GR is out of reset.
 */
#include "gp100.h"

#include <subdev/top.h>

#define GP102_THERM_GATE_CTRL(i)		(0x020200U + ((i) * 4U))
#define GP102_THERM_GATE_CTRL_ENG_CLK_MASK	0x00000003U
#define GP102_THERM_GATE_CTRL_ENG_CLK_AUTO	0x00000001U
#define GP102_THERM_GATE_CTRL_BLK_CLK_MASK	0x0000000cU
#define GP102_THERM_GATE_CTRL_BLK_CLK_AUTO	0x00000004U
#define GP102_THERM_GATE_CTRL_FILT_MASK		0x00f0ff00U
/* eng_idle_filt_exp = 2, eng_idle_filt_mant = 1, eng_delay_before = 0 */
#define GP102_THERM_GATE_CTRL_FILT_PROD		0x00002200U

#define GP102_THERM_FECS_IDLE_FILTER		0x020288U
#define GP102_THERM_HUBMMU_IDLE_FILTER		0x02028cU

struct gp102_clkgate_reg {
	u32 addr;
	u32 prod;
};

static const struct gp102_clkgate_reg gp102_clkgate_sys_regs[] = {
	/* slcg_bus */
	{ 0x001c04, 0x00000000 },
	/* slcg_ce2 */
	{ 0x104204, 0x00000040 },
	/* slcg_chiplet */
	{ 0x10c07c, 0x00000000 },
	{ 0x10e07c, 0x00000000 },
	{ 0x10d07c, 0x00000000 },
	{ 0x10e17c, 0x00000000 },
	/* slcg_fb */
	{ 0x100d14, 0x00000000 },
	{ 0x100c9c, 0x00000000 },
	/* slcg_fifo */
	{ 0x0026ac, 0x00000f40 },
	/* slcg_ltc */
	{ 0x17e050, 0x00000000 },
	{ 0x17e35c, 0x00000000 },
	/* slcg_perf */
	{ 0x1be018, 0x000001ff },
	{ 0x1bc018, 0x000001ff },
	{ 0x1b8018, 0x000001ff },
	{ 0x1b4124, 0x00000001 },
	/* slcg_priring */
	{ 0x1200a8, 0x00000000 },
	/* slcg_pmu */
	{ 0x10a134, 0x00020008 },
	{ 0x10aa74, 0x00004000 },
	{ 0x10ae74, 0x00000000 },
	/* slcg_therm */
	{ 0x0206b8, 0x00000000 },
	/* slcg_xbar */
	{ 0x13cbe4, 0x00000000 },
	{ 0x13cc04, 0x00000000 },
	/* blcg_bus */
	{ 0x001c00, 0x00000042 },
	/* blcg_ce */
	{ 0x104200, 0x00008242 },
	/* blcg_fb */
	{ 0x100d10, 0x0000c242 },
	{ 0x100d30, 0x0000c242 },
	{ 0x100d3c, 0x00000242 },
	{ 0x100d48, 0x0000c242 },
	{ 0x100c98, 0x00004242 },
	/* blcg_fifo */
	{ 0x0026a4, 0x0000c242 },
	/* blcg_ltc */
	{ 0x17e030, 0x00000044 },
	{ 0x17e040, 0x00000044 },
	{ 0x17e3e0, 0x00000044 },
	{ 0x17e3c8, 0x00000044 },
	/* blcg_pmu */
	{ 0x10aa70, 0x00000045 },
	/* blcg_xbar */
	{ 0x13cbe0, 0x00000042 },
	{ 0x13cc00, 0x00000042 },
};

static void
gp102_clkgate_elcg(struct nvkm_device *device, struct gp102_clkgate *cg)
{
	struct nvkm_top_device *info;

	cg->engines = 0;
	if (!device->top)
		return;

	list_for_each_entry(info, &device->top->device, head) {
		u32 reg;

		if ((info->type != NVKM_ENGINE_GR &&
		     info->type != NVKM_ENGINE_CE) ||
		    info->engine < 0 ||
		    info->engine >= GP102_CLKGATE_ENGINES)
			continue;
		if (cg->engines & BIT(info->engine))
			continue;
		cg->engines |= BIT(info->engine);

		reg = GP102_THERM_GATE_CTRL(info->engine);
		cg->gate_ctrl[info->engine] =
			nvkm_mask(device, reg,
				  GP102_THERM_GATE_CTRL_FILT_MASK,
				  GP102_THERM_GATE_CTRL_FILT_PROD);
		nvkm_mask(device, reg,
			  GP102_THERM_GATE_CTRL_ENG_CLK_MASK |
			  GP102_THERM_GATE_CTRL_BLK_CLK_MASK,
			  GP102_THERM_GATE_CTRL_ENG_CLK_AUTO |
			  GP102_THERM_GATE_CTRL_BLK_CLK_AUTO);
	}

	cg->fecs = nvkm_mask(device, GP102_THERM_FECS_IDLE_FILTER, ~0U, 0);
	cg->hubmmu = nvkm_mask(device, GP102_THERM_HUBMMU_IDLE_FILTER, ~0U, 0);
}

void
gp102_clkgate_enable(struct nvkm_therm *therm)
{
	struct gp102_clkgate *cg = &gp100_therm(therm)->clkgate;
	struct nvkm_device *device = therm->subdev.device;
	int i;

	BUILD_BUG_ON(ARRAY_SIZE(gp102_clkgate_sys_regs) !=
		     ARRAY_SIZE(cg->sys));

	if (nvkm_rd32(device, 0x000000) == 0xffffffff)
		return;

	for (i = 0; i < ARRAY_SIZE(gp102_clkgate_sys_regs); i++)
		cg->sys[i] = nvkm_mask(device, gp102_clkgate_sys_regs[i].addr,
				       ~0U, gp102_clkgate_sys_regs[i].prod);
	gp102_clkgate_elcg(device, cg);
	cg->saved = true;
}

/* Put back every value gp102_clkgate_enable() replaced, ELCG first. */
void
gp102_clkgate_fini(struct nvkm_therm *therm, bool suspend)
{
	struct gp102_clkgate *cg = &gp100_therm(therm)->clkgate;
	struct nvkm_device *device = therm->subdev.device;
	int i;

	/* Not enabled, e.g. device init failed before it got that far. */
	if (!cg->saved)
		return;
	cg->saved = false;

	if (nvkm_rd32(device, 0x000000) == 0xffffffff)
		return;

	for (i = 0; i < GP102_CLKGATE_ENGINES; i++) {
		if (cg->engines & BIT(i))
			nvkm_wr32(device, GP102_THERM_GATE_CTRL(i),
				  cg->gate_ctrl[i]);
	}
	if (device->top) {
		nvkm_wr32(device, GP102_THERM_FECS_IDLE_FILTER, cg->fecs);
		nvkm_wr32(device, GP102_THERM_HUBMMU_IDLE_FILTER, cg->hubmmu);
	}

	for (i = ARRAY_SIZE(gp102_clkgate_sys_regs) - 1; i >= 0; i--)
		nvkm_wr32(device, gp102_clkgate_sys_regs[i].addr, cg->sys[i]);
}
