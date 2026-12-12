/* SPDX-License-Identifier: MIT */
#ifndef __GP100_THERM_H__
#define __GP100_THERM_H__
#define gp100_therm(p) container_of((p), struct gp100_therm, base)

#include "priv.h"

#define GP102_CLKGATE_SYS_REGS	37
#define GP102_CLKGATE_ENGINES	32

/* Register values gp102_clkgate_enable() replaced, for gp102_clkgate_fini(). */
struct gp102_clkgate {
	bool saved;
	u32 engines;
	u32 gate_ctrl[GP102_CLKGATE_ENGINES];
	u32 fecs;
	u32 hubmmu;
	u32 sys[GP102_CLKGATE_SYS_REGS];
};

struct gp100_therm {
	struct nvkm_therm base;
	bool hw_fan_ctrl;
	bool fan_degraded;
	bool probe_done;
	bool logged_fallback;
	struct gp102_clkgate clkgate;
};
#endif
