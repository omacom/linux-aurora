/*
 * Copyright 2015 Martin Peres
 *
 * Permission is hereby granted, free of charge, to any person obtaining a
 * copy of this software and associated documentation files (the "Software"),
 * to deal in the Software without restriction, including without limitation
 * the rights to use, copy, modify, merge, publish, distribute, sublicense,
 * and/or sell copies of the Software, and to permit persons to whom the
 * Software is furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.  IN NO EVENT SHALL
 * THE COPYRIGHT HOLDER(S) OR AUTHOR(S) BE LIABLE FOR ANY CLAIM, DAMAGES OR
 * OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE,
 * ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR
 * OTHER DEALINGS IN THE SOFTWARE.
 *
 * Authors: Martin Peres
 */
#include "priv.h"

#include <linux/limits.h>
#include <linux/math64.h>

#include <subdev/bios.h>
#include <subdev/bios/extdev.h>
#include <subdev/bios/i2c.h>
#include <subdev/bios/iccsense.h>
#include <subdev/bios/power_budget.h>
#include <subdev/i2c.h>
#include <subdev/pmu.h>

#define NV_PMGR_I2C_PRIV_LEVEL_MASK(i)	(0x0000d7a0U + ((i) * 4U))
#define NV_PMGR_I2C_PLM_WRITE_L0	BIT(4)
#define NV_PMGR_I2C_MAX_PORTS		10U
#define NVKM_ICCSENSE_PMU_MAX_MW	1000000U

static bool
nvkm_iccsense_validate_device(struct i2c_adapter *i2c, u8 addr,
			      enum nvbios_extdev_type type)
{
	switch (type) {
	case NVBIOS_EXTDEV_INA209:
	case NVBIOS_EXTDEV_INA219:
		return nv_rd16i2cr(i2c, addr, 0x0) >= 0;
	case NVBIOS_EXTDEV_INA3221:
		return nv_rd16i2cr(i2c, addr, 0xff) == 0x3220 &&
		       nv_rd16i2cr(i2c, addr, 0xfe) == 0x5449;
	default:
		return false;
	}
}

static int
nvkm_iccsense_poll_lane(struct i2c_adapter *i2c, u8 addr, u8 shunt_reg,
			u8 shunt_shift, u8 bus_reg, u8 bus_shift, u32 uohm,
			u16 lsb)
{
	int vshunt = nv_rd16i2cr(i2c, addr, shunt_reg);
	int vbus = nv_rd16i2cr(i2c, addr, bus_reg);
	s16 sv, bv;
	u64 uw;

	if (vshunt < 0 || vbus < 0 || !uohm)
		return -EINVAL;

	sv = (s16)vshunt;
	bv = (s16)vbus;
	if (sv <= 0 || bv <= 0)
		return 0;

	sv >>= shunt_shift;
	bv >>= bus_shift;
	if (sv <= 0 || bv <= 0)
		return 0;

	uw = div_u64((u64)(u32)bv * (u64)(u32)sv * (u64)lsb * 1000ULL, uohm);
	return uw > (u64)INT_MAX ? INT_MAX : (int)uw;
}

static int
nvkm_iccsense_ina2x9_read(struct nvkm_iccsense *iccsense,
			  struct nvkm_iccsense_rail *rail,
			  u8 shunt_reg, u8 bus_reg)
{
	return nvkm_iccsense_poll_lane(rail->sensor->i2c, rail->sensor->addr,
				       shunt_reg, 0, bus_reg, 3, rail->uohm,
				       10 * 4);
}

static int
nvkm_iccsense_ina209_read(struct nvkm_iccsense *iccsense,
			  struct nvkm_iccsense_rail *rail)
{
	return nvkm_iccsense_ina2x9_read(iccsense, rail, 3, 4);
}

static int
nvkm_iccsense_ina219_read(struct nvkm_iccsense *iccsense,
			  struct nvkm_iccsense_rail *rail)
{
	return nvkm_iccsense_ina2x9_read(iccsense, rail, 1, 2);
}

static int
nvkm_iccsense_ina3221_read(struct nvkm_iccsense *iccsense,
			   struct nvkm_iccsense_rail *rail)
{
	return nvkm_iccsense_poll_lane(rail->sensor->i2c, rail->sensor->addr,
				       1 + (rail->idx * 2), 3,
				       2 + (rail->idx * 2), 3, rail->uohm,
				       40 * 8);
}

/* Neither reader triggers conversions between samples. */
bool
nvkm_iccsense_ina3221_valid(u16 cfg, u8 rail_mask)
{
	u16 required = 0x7; /* Continuous shunt and bus conversions */
	int r;

	/* CH1 through CH3 occupy bits 14 down to 12, below reset. */
	for (r = 0; r < 3; r++) {
		if (rail_mask & BIT(r))
			required |= BIT(14 - r);
	}
	if ((cfg & BIT(15)) || (cfg & required) != required)
		return false;

	return rail_mask != 0;
}

static int
nvkm_iccsense_sensor_config(struct nvkm_iccsense *iccsense,
			    struct nvkm_iccsense_sensor *sensor)
{
	struct nvkm_subdev *subdev = &iccsense->subdev;
	int ret;

	nvkm_trace(subdev, "write config of extdev %i: 0x%04x\n", sensor->id, sensor->config);
	ret = nv_wr16i2cr(sensor->i2c, sensor->addr, 0x00, sensor->config);
	if (ret)
		return ret;
	if (sensor->type == NVBIOS_EXTDEV_INA3221 &&
	    !nvkm_iccsense_ina3221_valid(sensor->config, sensor->rail_mask))
		return -ENODATA;

	return 0;
}

static int
nvkm_iccsense_pmu_read(struct nvkm_iccsense *iccsense,
		       struct nvkm_iccsense_rail *rail)
{
	struct nvkm_device *device = iccsense->subdev.device;
	u32 mw = 0;
	int ret;

	(void)rail;
	ret = nvkm_pmu_power_mw(device->pmu, &mw);
	if (ret)
		return ret;
	if (mw > NVKM_ICCSENSE_PMU_MAX_MW)
		return -ERANGE;

	return (int)(mw * 1000U);
}

int
nvkm_iccsense_read_all(struct nvkm_iccsense *iccsense)
{
	int result = 0;
	struct nvkm_iccsense_rail *rail;

	if (!iccsense)
		return -EINVAL;
	if (!iccsense->data_valid || list_empty(&iccsense->rails))
		return -ENODATA;

	list_for_each_entry(rail, &iccsense->rails, head) {
		int res;
		if (!rail->read)
			return -ENODEV;

		res = rail->read(iccsense, rail);
		if (res < 0)
			return res;
		result += res;
	}
	return result;
}

static bool
nvkm_iccsense_i2c_plm_locked(struct nvkm_device *device, u8 port, u32 *plm_out)
{
	u32 plm;

	if (device->chipset < 0x130 || device->chipset > 0x13f ||
	    port >= NV_PMGR_I2C_MAX_PORTS)
		return false;

	plm = nvkm_rd32(device, NV_PMGR_I2C_PRIV_LEVEL_MASK(port));
	if (plm_out)
		*plm_out = plm;
	return plm != 0xffffffffU && !(plm & NV_PMGR_I2C_PLM_WRITE_L0);
}

static bool
nvkm_iccsense_rail_active(const struct pwr_rail_t *rail)
{
	int r;

	if (rail->mode != 1)
		return false;

	for (r = 0; r < rail->resistor_count && r < 3; r++) {
		if (rail->resistors[r].enabled && rail->resistors[r].uohm)
			return true;
	}
	return false;
}

/* The PMU reader can sample only one external monitor. */
static bool
nvkm_iccsense_pmu_covers(const struct nvbios_iccsense *table, u8 id)
{
	int i;

	for (i = 0; i < table->nr_entry; i++) {
		const struct pwr_rail_t *rail = &table->rail[i];

		if (rail->extdev_id != id && nvkm_iccsense_rail_active(rail))
			return false;
	}
	return true;
}

static void *
nvkm_iccsense_dtor(struct nvkm_subdev *subdev)
{
	struct nvkm_iccsense *iccsense = nvkm_iccsense(subdev);
	struct nvkm_iccsense_sensor *sensor, *tmps;
	struct nvkm_iccsense_rail *rail, *tmpr;

	list_for_each_entry_safe(sensor, tmps, &iccsense->sensors, head) {
		list_del(&sensor->head);
		kfree(sensor);
	}
	list_for_each_entry_safe(rail, tmpr, &iccsense->rails, head) {
		list_del(&rail->head);
		kfree(rail);
	}

	return iccsense;
}

static struct nvkm_iccsense_sensor*
nvkm_iccsense_create_sensor(struct nvkm_iccsense *iccsense, u8 id)
{
	struct nvkm_subdev *subdev = &iccsense->subdev;
	struct nvkm_bios *bios = subdev->device->bios;
	struct nvkm_i2c *i2c = subdev->device->i2c;
	struct nvbios_extdev_func extdev;
	struct nvkm_i2c_bus *i2c_bus;
	struct nvkm_iccsense_sensor *sensor;
	u8 addr;

	if (!i2c || !bios || nvbios_extdev_parse(bios, id, &extdev))
		return NULL;

	if (extdev.type == 0xff)
		return NULL;

	if (extdev.type != NVBIOS_EXTDEV_INA209 &&
	    extdev.type != NVBIOS_EXTDEV_INA219 &&
	    extdev.type != NVBIOS_EXTDEV_INA3221) {
		nvkm_error(subdev, "Unknown sensor type %x, power reading "
			   "disabled\n", extdev.type);
		return NULL;
	}

	if (extdev.bus)
		i2c_bus = nvkm_i2c_bus_find(i2c, NVKM_I2C_BUS_SEC);
	else
		i2c_bus = nvkm_i2c_bus_find(i2c, NVKM_I2C_BUS_PRI);
	if (!i2c_bus)
		return NULL;

	if (i2c_bus->id >= 0) {
		struct dcb_i2c_entry info;
		u32 plm = 0;

		if (!dcb_i2c_parse(bios, i2c_bus->id, &info) &&
		    info.type == DCB_I2C_PMGR &&
		    nvkm_iccsense_i2c_plm_locked(subdev->device, info.drive,
						 &plm)) {
			iccsense->pmu_plm_locked = true;
			if (!iccsense->pmu_sensor.valid) {
				iccsense->pmu_sensor.valid = true;
				iccsense->pmu_sensor.extdev_id = id;
				iccsense->pmu_sensor.type = extdev.type;
				iccsense->pmu_sensor.i2c_port = info.drive;
				iccsense->pmu_sensor.addr = extdev.addr >> 1;
			}
			nvkm_info(subdev,
				  "sensor %i on I2C port %u is L0 write-locked (PLM 0x%02x); hardware power telemetry requires L2 PMU firmware\n",
				  id, info.drive, plm & 0xff);
			return NULL;
		}
	}

	addr = extdev.addr >> 1;
	if (!nvkm_iccsense_validate_device(&i2c_bus->i2c, addr,
					   extdev.type)) {
		nvkm_warn(subdev, "found invalid sensor id: %i, power reading"
			  "might be invalid\n", id);
		return NULL;
	}

	sensor = kmalloc_obj(*sensor);
	if (!sensor)
		return NULL;

	list_add_tail(&sensor->head, &iccsense->sensors);
	sensor->id = id;
	sensor->type = extdev.type;
	sensor->i2c = &i2c_bus->i2c;
	sensor->addr = addr;
	sensor->rail_mask = 0;
	sensor->config = 0x0;
	return sensor;
}

static struct nvkm_iccsense_sensor*
nvkm_iccsense_get_sensor(struct nvkm_iccsense *iccsense, u8 id)
{
	struct nvkm_iccsense_sensor *sensor;
	list_for_each_entry(sensor, &iccsense->sensors, head) {
		if (sensor->id == id)
			return sensor;
	}
	return nvkm_iccsense_create_sensor(iccsense, id);
}

static int
nvkm_iccsense_oneinit(struct nvkm_subdev *subdev)
{
	struct nvkm_iccsense *iccsense = nvkm_iccsense(subdev);
	struct nvkm_bios *bios = subdev->device->bios;
	struct nvbios_power_budget budget;
	struct nvbios_iccsense stbl;
	int i, ret;

	if (!bios)
		return 0;

	ret = nvbios_power_budget_header(bios, &budget);
	if (!ret && budget.cap_entry != 0xff) {
		struct nvbios_power_budget_entry entry;
		ret = nvbios_power_budget_entry(bios, &budget,
		                                budget.cap_entry, &entry);
		if (!ret) {
			iccsense->power_w_max  = entry.avg_w;
			iccsense->power_w_crit = entry.max_w;
		}
	}

	if (nvbios_iccsense_parse(bios, &stbl) || !stbl.nr_entry)
		return 0;

	iccsense->host_rails_valid = true;
	for (i = 0; i < stbl.nr_entry; ++i) {
		struct pwr_rail_t *pwr_rail = &stbl.rail[i];
		struct nvkm_iccsense_sensor *sensor;
		int r;

		if (!nvkm_iccsense_rail_active(pwr_rail))
			continue;

		sensor = nvkm_iccsense_get_sensor(iccsense, pwr_rail->extdev_id);
		if (!sensor) {
			/* Missing any active rail invalidates the host total. */
			iccsense->host_rails_valid = false;
			if (iccsense->pmu_sensor.valid &&
			    iccsense->pmu_sensor.extdev_id == pwr_rail->extdev_id) {
				iccsense->pmu_sensor.config = pwr_rail->config;
				for (r = 0; r < pwr_rail->resistor_count && r < 3; ++r) {
					struct pwr_rail_resistor_t *res = &pwr_rail->resistors[r];

					if (res->uohm && res->enabled) {
						iccsense->pmu_sensor.rail_mask |= BIT(r);
						iccsense->pmu_sensor.uohm[r] = res->uohm;
					}
				}
			}
			continue;
		}

		if (!sensor->config)
			sensor->config = pwr_rail->config;
		else if (sensor->config != pwr_rail->config) {
			iccsense->host_rails_valid = false;
			nvkm_error(subdev, "config mismatch found for extdev %i\n",
				   pwr_rail->extdev_id);
		}

		for (r = 0; r < pwr_rail->resistor_count; ++r) {
			struct nvkm_iccsense_rail *rail;
			struct pwr_rail_resistor_t *res = &pwr_rail->resistors[r];
			int (*read)(struct nvkm_iccsense *,
				    struct nvkm_iccsense_rail *);

			if (!res->uohm || !res->enabled)
				continue;

			switch (sensor->type) {
			case NVBIOS_EXTDEV_INA209:
				read = nvkm_iccsense_ina209_read;
				break;
			case NVBIOS_EXTDEV_INA219:
				read = nvkm_iccsense_ina219_read;
				break;
			case NVBIOS_EXTDEV_INA3221:
				sensor->rail_mask |= BIT(r);
				read = nvkm_iccsense_ina3221_read;
				break;
			default:
				continue;
			}

			rail = kmalloc_obj(*rail);
			if (!rail) {
				kfree(stbl.rail);
				return -ENOMEM;
			}

			rail->read = read;
			rail->sensor = sensor;
			rail->idx = r;
			rail->uohm = res->uohm;
			nvkm_debug(subdev, "create rail for extdev %i: { idx: %i, uohm: %u }\n",
				   pwr_rail->extdev_id, r, rail->uohm);
			list_add_tail(&rail->head, &iccsense->rails);
		}
	}

	if (iccsense->pmu_sensor.valid &&
	    !nvkm_iccsense_pmu_covers(&stbl, iccsense->pmu_sensor.extdev_id))
		iccsense->pmu_sensor.valid = false;
	kfree(stbl.rail);
	return 0;
}

static int
nvkm_iccsense_init(struct nvkm_subdev *subdev)
{
	struct nvkm_iccsense *iccsense = nvkm_iccsense(subdev);
	struct nvkm_device *device = subdev->device;
	struct nvkm_iccsense_sensor *sensor;
	bool valid = iccsense->host_rails_valid;
	u32 mw = 0;

	/* Resume can recover a failed write, but not a missing rail. */
	list_for_each_entry(sensor, &iccsense->sensors, head) {
		if (nvkm_iccsense_sensor_config(iccsense, sensor))
			valid = false;
	}
	iccsense->data_valid = valid;

	if (iccsense->pmu_plm_locked && !iccsense->pmu_rail &&
	    list_empty(&iccsense->rails) &&
	    nvkm_pmu_ls_ready(device->pmu) &&
	    !nvkm_pmu_power_mw(device->pmu, &mw) &&
	    mw <= NVKM_ICCSENSE_PMU_MAX_MW) {
		struct nvkm_iccsense_rail *rail = kzalloc_obj(*rail);

		if (!rail)
			return -ENOMEM;

		rail->read = nvkm_iccsense_pmu_read;
		list_add_tail(&rail->head, &iccsense->rails);
		iccsense->pmu_rail = rail;
		iccsense->data_valid = true;
		nvkm_info(subdev,
			  "live board power via PMU active (%u mW, limit %u mW, crit %u mW)\n",
			  mw, iccsense->power_w_max, iccsense->power_w_crit);
	}

	return 0;
}

static int
nvkm_iccsense_fini(struct nvkm_subdev *subdev, enum nvkm_suspend_state suspend)
{
	struct nvkm_iccsense *iccsense = nvkm_iccsense(subdev);

	if (iccsense->pmu_rail) {
		list_del(&iccsense->pmu_rail->head);
		kfree(iccsense->pmu_rail);
		iccsense->pmu_rail = NULL;
		if (list_empty(&iccsense->rails))
			iccsense->data_valid = false;
	}

	return 0;
}

static const struct nvkm_subdev_func
iccsense_func = {
	.oneinit = nvkm_iccsense_oneinit,
	.init = nvkm_iccsense_init,
	.fini = nvkm_iccsense_fini,
	.dtor = nvkm_iccsense_dtor,
};

void
nvkm_iccsense_ctor(struct nvkm_device *device, enum nvkm_subdev_type type, int inst,
		   struct nvkm_iccsense *iccsense)
{
	nvkm_subdev_ctor(&iccsense_func, device, type, inst, &iccsense->subdev);
}

int
nvkm_iccsense_new_(struct nvkm_device *device, enum nvkm_subdev_type type, int inst,
		   struct nvkm_iccsense **iccsense)
{
	if (!(*iccsense = kzalloc_obj(**iccsense)))
		return -ENOMEM;
	INIT_LIST_HEAD(&(*iccsense)->sensors);
	INIT_LIST_HEAD(&(*iccsense)->rails);
	nvkm_iccsense_ctor(device, type, inst, *iccsense);
	return 0;
}
