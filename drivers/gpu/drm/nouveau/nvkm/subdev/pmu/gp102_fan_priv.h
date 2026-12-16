/* SPDX-License-Identifier: MIT */
#ifndef __NVKM_GP102_FAN_PRIV_H__
#define __NVKM_GP102_FAN_PRIV_H__

#include <subdev/pmu.h>

struct gp102_fan {
	struct nvkm_pmu_fan base;
	struct nvkm_pmu *pmu;
	struct nvkm_memory *mem;
	struct mutex lock; /* serialize SET, GET_STATUS and teardown */
	struct delayed_work work;
	u8 cooler[96] __aligned(4);
	bool loaded;
	u8 stop_duty, pivot_duty;
	u8 floor;
	bool below_floor;
	unsigned long below_since;
	bool spin_waiting;
	unsigned long spin_since;
	u64 timestamp;
};

int gp102_fan_start(struct gp102_fan *fan, struct nvkm_pmu *pmu,
		    struct nvkm_memory *mem, u32 app_version);
void gp102_fan_stop(struct gp102_fan *fan);
#endif
