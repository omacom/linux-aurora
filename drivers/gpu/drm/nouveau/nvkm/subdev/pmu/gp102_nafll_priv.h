/* SPDX-License-Identifier: MIT */
#ifndef __NVKM_PMU_GP102_NAFLL_PRIV_H__
#define __NVKM_PMU_GP102_NAFLL_PRIV_H__

#include <linux/types.h>
#include <subdev/bios/nafll.h>

struct nvkm_memory;
struct nvkm_pmu;

struct gp102_nafll {
	struct nvbios_nafll_entry gpc_master;
	bool ready;
};

int gp102_nafll_init(struct gp102_nafll *nafll, struct nvkm_pmu *pmu,
		     struct nvkm_memory *ss_mem, u32 app_version);
void gp102_nafll_fini(struct gp102_nafll *nafll);
bool gp102_nafll_ready(const struct gp102_nafll *nafll);
u32 gp102_nafll_snap_khz(const struct gp102_nafll *nafll, u32 target_khz);
u32 gp102_nafll_step_khz(const struct gp102_nafll *nafll);
int gp102_nafll_set_khz(struct gp102_nafll *nafll, struct nvkm_pmu *pmu,
			u32 gpc2_khz);

#endif
