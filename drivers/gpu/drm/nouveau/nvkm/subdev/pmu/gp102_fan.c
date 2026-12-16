// SPDX-License-Identifier: MIT
/* GP104 periodic PMU fan controller. */

#include "gp102_fan_priv.h"
#include "gp102_fan.h"

#include <linux/delay.h>
#include <core/memory.h>
#include <core/option.h>
#include <subdev/bar.h>
#include <subdev/bios/bit.h>
#include <subdev/fb.h>
#include <subdev/gpio.h>
#include <subdev/therm.h>
#include <nvfw/pmu.h>

#define GP102_FAN_COOLER_SET	0x10650
#define GP102_FAN_POLICY_SET	0x11060
#define GP102_FAN_COOLER_GET	0x12280
#define GP102_FAN_PERIOD_MS	200
#define GP102_FAN_SPIN_GRACE_MS	4000

static const u8 *
gp102_fan_table(struct nvkm_bios *bios, u32 ptr, u8 header, u8 stride)
{
	u32 addr = nvbios_rd32(bios, ptr);
	const u8 *t;

	if (!addr || addr >= bios->size)
		return NULL;
	t = nvbios_pointer(bios, addr);
	if (!t || bios->data + bios->size - t < header + stride ||
	    t[0] != 0x10 || t[1] != header || t[2] != stride || t[3] != 1)
		return NULL;
	return t + header;
}

static int
gp102_fan_config(struct nvkm_device *device, struct gp102_fan *fan, u8 *policy)
{
	struct nvkm_bios *bios = device->bios;
	struct dcb_gpio_func pwm, tach;
	struct bit_entry bit;
	const u8 *c, *p;
	u32 stop, pivot, rpm, period, spin_rpm, rise;
	int ret;

	if (!bios || !device->gpio || bios->version.major != 0x86 ||
	    bios->version.chip != 4 || bios->version.minor != 0x60 ||
	    bios->version.micro || bios->version.patch != 0x73 ||
	    bit_entry(bios, 'P', &bit) || bit.version != 2 || bit.length < 0x60 ||
	    nvkm_gpio_find(device->gpio, 0, DCB_GPIO_FAN, 0xff, &pwm) ||
	    nvkm_gpio_find(device->gpio, 0, DCB_GPIO_FAN_SENSE, 0xff, &tach))
		return -EOPNOTSUPP;

	c = gp102_fan_table(bios, bit.offset + 0x58, 4, 26);
	p = gp102_fan_table(bios, bit.offset + 0x5c, 5, 53);
	ret = gp102_fan_encode(c, 26, p, 53, device->crystal * 1000, pwm.line,
			       tach.line, pwm.log[0] & 1, fan->cooler, policy);
	if (ret)
		return ret;
	/*
	 * Zero tach readings occur on this board near the zero-RPM point,
	 * even with nonzero duty. Require rotation once the interpolated
	 * target reaches one revolution per policy period. This is a host
	 * guard, independent of the PMU's filtered target and startup time.
	 * Interpolate the first segment in S11.5 before rounding to degrees.
	 */
	stop = get_unaligned_le16(p + 0x15);
	pivot = get_unaligned_le16(p + 0x19);
	rpm = get_unaligned_le16(p + 0x1b);
	period = get_unaligned_le16(p + 3);
	if (get_unaligned_le16(p + 0x17) || !period)
		return -EOPNOTSUPP;
	spin_rpm = DIV_ROUND_UP(60U * MSEC_PER_SEC, period);
	if (rpm < spin_rpm)
		return -EOPNOTSUPP;
	rise = DIV_ROUND_UP((pivot - stop) * spin_rpm, rpm);
	WRITE_ONCE(fan->base.spin_temp, DIV_ROUND_UP(stop + rise, 32));
	WRITE_ONCE(fan->base.pivot_temp, DIV_ROUND_UP(pivot, 32));
	fan->stop_duty = p[0x11];
	fan->pivot_duty = p[0x12];
	return 0;
}

/*
 * The slot workspace follows the 20-byte RPC. Objects live in the boot
 * super-surface and must be visible before advancing the command queue.
 */
static int
gp102_fan_rpc(struct gp102_fan *fan, u32 offset, u8 *group, u16 stride, bool query)
{
	struct nvkm_pmu *pmu = fan->pmu;
	struct nvkm_ram *ram = pmu->subdev.device->fb ? pmu->subdev.device->fb->ram : NULL;
	struct {
		struct nv_pmu_rpc_hdr hdr;
		u8 id, command, pad[2];
		u8 scratch[112];
	} rpc = {
		.hdr.unit_id = NV_PMU_UNIT_FAN,
		.hdr.function = group ? 0 : 1,
		.hdr.task_id = 0x1b,
		.id = group ? group[2] : 1,
		.command = query,
	};
	int ret;

	/* Even releasing a surface mapping can trigger a BAR flush. */
	if (nvkm_rd32(pmu->subdev.device, 0x000000) == ~0U)
		return -ENODEV;
	if (group) {
		nvkm_ram_fb_pause_lock(ram);
		nvkm_kmap(fan->mem);
		nvkm_wobj(fan->mem, offset, group, 16 + stride);
		nvkm_done(fan->mem);
		nvkm_bar_flush(pmu->subdev.device->bar);
		nvkm_ram_fb_pause_unlock(ram);
	}

	ret = nvkm_pmu_rpc(pmu, NV_PMU_UNIT_FAN, &rpc, 20 + stride);
	if (ret)
		return ret;
	if (rpc.hdr.flcn_status || rpc.hdr.task_id != 0x0c || !rpc.hdr.exec_time_pmu_ns) {
		nvkm_error(&pmu->subdev, "fan RPC %x/%x task=%x status=%x time=%u\n",
			   offset, query, rpc.hdr.task_id, rpc.hdr.flcn_status,
			   rpc.hdr.exec_time_pmu_ns);
		return -EIO;
	}
	if (query) {
		nvkm_ram_fb_pause_lock(ram);
		if (nvkm_rd32(pmu->subdev.device, 0x000000) == ~0U) {
			nvkm_ram_fb_pause_unlock(ram);
			return -ENODEV;
		}
		nvkm_kmap(fan->mem);
		nvkm_robj(fan->mem, offset + 16, group + 16, stride);
		nvkm_done(fan->mem);
		nvkm_ram_fb_pause_unlock(ram);
	}
	return 0;
}

/*
 * Raise the lower clamp only. Even if host polling stops, the periodic
 * controller can still demand more cooling. Never override its RPM target.
 */
static int
gp102_fan_floor(struct gp102_fan *fan, u8 percent)
{
	u8 group[96] __aligned(4);
	int ret;

	if (percent == fan->floor)
		return 0;
	memcpy(group, fan->cooler, sizeof(group));
	group[6] = 2; /* update the existing slot */
	put_unaligned_le32(max(get_unaligned_le32(group + 16 + 0x14),
			       gp102_fan_fraction(percent)), group + 16 + 0x14);
	ret = gp102_fan_rpc(fan, GP102_FAN_COOLER_SET, group, 80, false);
	if (!ret) {
		fan->floor = percent;
		/* Do not admit boost while waiting for the first fresh sample.
		 * Only feedback can clear this after the floor is lowered.
		 */
		if (percent > fan->stop_duty)
			WRITE_ONCE(fan->base.spin_required, true);
		if (!percent)
			fan->below_floor = false;
	}
	return ret;
}

static int
gp102_fan_control(struct nvkm_pmu *pmu, bool mode, long value)
{
	struct gp102_fan *fan = container_of(pmu->fan, struct gp102_fan, base);
	int ret = 0;

	mutex_lock(&fan->lock);
	if (nvkm_pmu_fan_stale(&fan->base)) {
		ret = -EIO;
		goto out;
	}
	if (mode) {
		if (value != 1 && value != 2) {
			ret = -EINVAL;
			goto out;
		}
		if (value == 2)
			ret = gp102_fan_floor(fan, 0);
		if (!ret)
			WRITE_ONCE(fan->base.manual, value == 1);
	} else if (!fan->base.manual) {
		ret = -EBUSY;
		goto out;
	} else if (value < 0 || value > 100) {
		ret = -EINVAL;
		goto out;
	} else {
		ret = gp102_fan_floor(fan, value);
	}
	if (ret)
		WRITE_ONCE(fan->base.fault, true);
out:
	mutex_unlock(&fan->lock);
	return ret;
}

static int
gp102_fan_sample(struct gp102_fan *fan)
{
	u8 group[64] __aligned(4) = {};
	const u8 *slot = group + 16;
	unsigned long requested;
	struct nvkm_therm *therm = fan->pmu->subdev.device->therm;
	u64 timestamp;
	u32 rpm, pwm;
	u8 duty;
	int temp, ret;

	gp102_fan_group(group, 0x16);
	/*
	 * The PMU timestamp orders samples. Use host time at the start of
	 * the query so a delayed reply cannot extend the life of old data.
	 */
	requested = jiffies;
	ret = gp102_fan_rpc(fan, GP102_FAN_COOLER_GET, group, 48, true);
	if (ret)
		return ret;

	timestamp = get_unaligned_le64(slot + 4);
	rpm = get_unaligned_le32(slot + 12);
	pwm = get_unaligned_le32(slot + 16);
	if (slot[0] != 2 || !timestamp || timestamp < fan->timestamp ||
	    rpm > 10000 || pwm > BIT(16))
		return -EIO;
	if (timestamp == fan->timestamp)
		return nvkm_pmu_fan_stale(&fan->base) ? -ETIMEDOUT : 0;

	/*
	 * The query can queue behind other PMU traffic. Discard an expired
	 * reply but remember its timestamp so it cannot be replayed as new.
	 * The previous sample is already stale, blocking hwmon and boost.
	 * Keep polling for a fresh sample unless this was the initial GET.
	 */
	fan->timestamp = timestamp;
	if (time_after(jiffies, requested + HZ))
		return fan->base.running ? 0 : -ETIMEDOUT;

	/*
	 * SET acknowledges the object update before the periodic controller
	 * applies it. Allow five policy periods to reach the requested duty.
	 * Round to hwmon resolution so PWM quantization (e.g. 64.97% at
	 * 65%) does not trip the guard. Repeated SETs cannot defer it.
	 */
	duty = DIV_ROUND_CLOSEST(pwm * 100U, BIT(16));
	if (duty >= fan->floor) {
		fan->below_floor = false;
	} else if (!fan->below_floor) {
		fan->below_since = jiffies;
		fan->below_floor = true;
	} else if (time_after_eq(jiffies, fan->below_since + HZ)) {
		nvkm_error(&fan->pmu->subdev, "fan duty %u%% below minimum %u%%\n",
			   duty, fan->floor);
		return -EIO;
	}

	/*
	 * This RPM policy can idle at zero even with PWM above its first
	 * point, and cold-start loads cross spin_temp before the PMU PI loop
	 * ramps past rotor breakaway duty. Allow a bounded spin-up window
	 * below pivot_temp before latching a zero-RPM stall, while keeping
	 * immediate boost inhibition for commanded floors and pivot duty.
	 */
	temp = therm ? nvkm_therm_temp_get(therm) : -ENODEV;
	if (rpm) {
		fan->spin_waiting = false;
		WRITE_ONCE(fan->base.spin_stalled, false);
	} else if (temp >= fan->base.spin_temp) {
		if (!fan->spin_waiting) {
			fan->spin_since = requested;
			fan->spin_waiting = true;
		} else if (time_after_eq(jiffies, fan->spin_since +
					 msecs_to_jiffies(GP102_FAN_SPIN_GRACE_MS))) {
			WRITE_ONCE(fan->base.spin_stalled, true);
		}
	} else if (temp >= 0) {
		fan->spin_waiting = false;
	}
	WRITE_ONCE(fan->base.spin_required,
		   fan->floor > fan->stop_duty || duty >= fan->pivot_duty);
	WRITE_ONCE(fan->base.duty, duty);
	WRITE_ONCE(fan->base.rpm, rpm);
	WRITE_ONCE(fan->base.sampled, requested);
	return 0;
}

static void
gp102_fan_work(struct work_struct *work)
{
	struct gp102_fan *fan = container_of(to_delayed_work(work), struct gp102_fan, work);
	int ret;

	mutex_lock(&fan->lock);
	if (!fan->base.running || fan->base.fault)
		goto out;

	ret = gp102_fan_sample(fan);
	if (ret) {
		WRITE_ONCE(fan->base.fault, true);
		nvkm_error(&fan->pmu->subdev, "fan feedback lost (%d), blocking boost\n", ret);
		goto out;
	}
	schedule_delayed_work(&fan->work, msecs_to_jiffies(GP102_FAN_PERIOD_MS));
out:
	mutex_unlock(&fan->lock);
}

void
gp102_fan_stop(struct gp102_fan *fan)
{
	mutex_lock(&fan->lock);
	if (!fan->base.running) {
		mutex_unlock(&fan->lock);
		return;
	}
	WRITE_ONCE(fan->base.running, false);
	mutex_unlock(&fan->lock);
	cancel_delayed_work_sync(&fan->work);
	/* DETACH is the barrier. LOAD(false) leaves the periodic timer armed. */
}

static void
gp102_fan_quiesce(struct nvkm_pmu_fan *base)
{
	gp102_fan_stop(container_of(base, struct gp102_fan, base));
}

int
gp102_fan_start(struct gp102_fan *fan, struct nvkm_pmu *pmu,
		struct nvkm_memory *mem, u32 app_version)
{
	struct nvkm_device *device = pmu->subdev.device;
	u8 policy[128] __aligned(4);
	int ret;

	if (device->chipset != 0x134 || app_version != 0x02525889 ||
	    !nvkm_boolopt(device->cfgopt, "NvPmuFan", true))
		return 0;

	mutex_lock(&fan->lock);
	if (fan->loaded) {
		mutex_unlock(&fan->lock);
		return -EBUSY;
	}

	ret = gp102_fan_config(device, fan, policy);
	if (ret) {
		nvkm_warn(&pmu->subdev, "unqualified fan configuration (%d)\n", ret);
		mutex_unlock(&fan->lock);
		return 0;
	}

	fan->mem = mem;
	fan->pmu = pmu;
	fan->timestamp = 0;
	fan->floor = 0;
	fan->below_floor = false;
	fan->spin_waiting = false;
	WRITE_ONCE(fan->base.spin_stalled, false);
	ret = gp102_fan_rpc(fan, GP102_FAN_COOLER_SET, fan->cooler, 80, false);
	if (!ret)
		ret = gp102_fan_rpc(fan, GP102_FAN_POLICY_SET, policy, 112, false);
	/* Exactly one LOAD(true) per cold PMU. */
	if (!ret) {
		fan->loaded = true;
		ret = gp102_fan_rpc(fan, 0, NULL, 0, false);
	}
	if (!ret) {
		msleep(GP102_FAN_PERIOD_MS * 3);
		ret = gp102_fan_sample(fan);
	}
	if (!ret) {
		INIT_DELAYED_WORK(&fan->work, gp102_fan_work);
		fan->base.control = gp102_fan_control;
		fan->base.stop = gp102_fan_quiesce;
		WRITE_ONCE(fan->base.manual, false);
		WRITE_ONCE(fan->base.fault, false);
		WRITE_ONCE(fan->base.running, true);
		pmu->fan = &fan->base;
		nvkm_info(&pmu->subdev, "GP104 automatic fan, %u RPM\n", fan->base.rpm);
		schedule_delayed_work(&fan->work, msecs_to_jiffies(GP102_FAN_PERIOD_MS));
	}
	mutex_unlock(&fan->lock);
	return ret;
}
