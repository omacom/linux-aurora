/* SPDX-License-Identifier: MIT */
#ifndef __NVKM_ICCSENSE_H__
#define __NVKM_ICCSENSE_H__

#include <core/subdev.h>

struct nvkm_iccsense_rail;

struct nvkm_iccsense_pmu_sensor {
	bool valid;
	u8 extdev_id;
	u8 type;
	u8 i2c_port;
	u8 addr;
	u16 config;
	u8 rail_mask;
	u32 uohm[3];
};

struct nvkm_iccsense {
	struct nvkm_subdev subdev;
	bool host_rails_valid;
	bool data_valid;
	bool pmu_plm_locked;
	struct nvkm_iccsense_rail *pmu_rail;
	struct nvkm_iccsense_pmu_sensor pmu_sensor;
	struct list_head sensors;
	struct list_head rails;

	u32 power_w_max;
	u32 power_w_crit;
};

int gf100_iccsense_new(struct nvkm_device *, enum nvkm_subdev_type, int, struct nvkm_iccsense **);
bool nvkm_iccsense_ina3221_valid(u16 cfg, u8 rail_mask);
int nvkm_iccsense_read_all(struct nvkm_iccsense *iccsense);
#endif
