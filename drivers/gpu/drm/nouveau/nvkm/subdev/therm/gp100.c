/*
 * Copyright 2017 Rhys Kidd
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
 * Authors: Rhys Kidd
 */
#include "gp100.h"

#include <core/option.h>
#include <subdev/gpio.h>
#include <subdev/gsp.h>

#define GP100_PMU_FALCON_CPUCTL		0x10a100
#define GP100_PMU_FALCON_CPUCTL_HALTED	BIT(4)

#define GP100_FAN_PWM_DIV		0x10eb10
#define GP100_FAN_PWM_DUTY		0x10eb14
#define GP100_FAN_PWM_ACT_DIV		0x10eb20
#define GP100_FAN_PWM_ACT_DUTY		0x10eb24
#define GP100_FAN_PWM_MASK		0x00001fff
#define GP100_FAN_PWM_TRIGGER		BIT(31)

static int
gp100_temp_get(struct nvkm_therm *therm)
{
	struct nvkm_device *device = therm->subdev.device;
	struct nvkm_subdev *subdev = &therm->subdev;
	u32 tsensor = nvkm_rd32(device, 0x020460);
	u32 inttemp = (tsensor & 0x0001fff8);

	if (tsensor == 0xffffffff)
		return -ENODEV;

	/* device SHADOWed */
	if (tsensor & 0x40000000)
		nvkm_trace(subdev, "reading temperature from SHADOWed sensor\n");

	/* device valid */
	if (tsensor & 0x20000000)
		return (inttemp >> 8);
	else
		return -ENODEV;
}

static void
gp100_fan_apply_default_policy(struct nvbios_therm_fan *bios)
{
	if (bios->policy.valid)
		return;

	bios->policy.valid = true;
	bios->policy.sampling_ms = 200;
	bios->policy.temp_min = 45;
	bios->policy.temp_mid = 83;
	bios->policy.temp_max = 95;
	bios->policy.pwm_min = clamp_t(u8, 30, bios->min_duty, bios->max_duty);
	bios->policy.pwm_mid = clamp_t(u8, 65, bios->policy.pwm_min,
				       bios->max_duty);
	bios->policy.pwm_max = clamp_t(u8, 100, bios->policy.pwm_mid,
				       bios->max_duty);
	bios->policy.hysteresis = 2;
	bios->linear_min_temp = bios->policy.temp_min;
	bios->linear_max_temp = bios->policy.temp_max;
}

static void
gp100_fan_probe_ownership(struct gp100_therm *gt)
{
	struct nvkm_therm *therm = &gt->base;
	struct nvkm_subdev *subdev = &therm->subdev;
	struct nvkm_device *device = subdev->device;
	const char *curve_src = "VBIOS";
	const char *reason;
	u32 cpuctl;

	gt->probe_done = true;
	gt->hw_fan_ctrl = true;

	if (!therm->fan || strcmp(therm->fan->type, "PWM") != 0)
		return;

	if (!therm->fan->bios.policy.valid) {
		gp100_fan_apply_default_policy(&therm->fan->bios);
		curve_src = "default";
	}

	cpuctl = nvkm_rd32(device, GP100_PMU_FALCON_CPUCTL);
	if (cpuctl == 0xffffffff) {
		reason = "GPU MMIO unavailable, using firmware curve";
	} else if (!(cpuctl & GP100_PMU_FALCON_CPUCTL_HALTED)) {
		/*
		 * PREOS/PMU firmware is actively running and owns the fan PWM
		 * controller; fall back cleanly to the firmware/BIOS curve.
		 */
		reason = "PMU/PREOS active, using firmware curve";
	} else {
		u32 div_reg = nvkm_rd32(device, GP100_FAN_PWM_DIV);
		u32 duty_reg = nvkm_rd32(device, GP100_FAN_PWM_DUTY);
		u32 divs = div_reg & GP100_FAN_PWM_MASK;
		u32 cur_duty = duty_reg & GP100_FAN_PWM_MASK;
		struct dcb_gpio_func func;
		bool inverted = false;
		u32 test_duty, rb;

		if (div_reg == 0xffffffff || duty_reg == 0xffffffff || !divs) {
			reason = "PWM controller unavailable, using firmware curve";
		} else {
			if (!nvkm_gpio_find(device->gpio, 0, DCB_GPIO_FAN,
					    0xff, &func))
				inverted = !!(func.log[0] & 1);

			/*
			 * Safe non-decreasing write-verify probe: step slightly
			 * toward higher fan speed, verify readback, and restore
			 * immediately so the fan is never slowed or stalled.
			 */
			if (inverted)
				test_duty = cur_duty >= 10 ? cur_duty - 10 :
					    min(divs, cur_duty + 10);
			else
				test_duty = cur_duty + 10 <= divs ?
					    cur_duty + 10 :
					    (cur_duty >= 10 ? cur_duty - 10 : 0);

			if (test_duty == cur_duty) {
				reason = "PWM range too narrow to probe, using firmware curve";
			} else {
				nvkm_wr32(device, GP100_FAN_PWM_DUTY,
					  test_duty | GP100_FAN_PWM_TRIGGER);
				rb = nvkm_rd32(device, GP100_FAN_PWM_DUTY);
				nvkm_wr32(device, GP100_FAN_PWM_DUTY,
					  cur_duty | GP100_FAN_PWM_TRIGGER);

				if (rb != 0xffffffff &&
				    (rb & GP100_FAN_PWM_MASK) == test_duty) {
					gt->hw_fan_ctrl = false;
					reason = "SW temperature-driven fan control active";
				} else {
					gt->fan_degraded = true;
					reason = "PMU halted and PWM locked; fan frozen";
				}
			}
		}
	}

	if (gt->fan_degraded)
		nvkm_warn(subdev,
			  "fan: %s dual-slope curve %uC/%u%% -> %uC/%u%% -> %uC/%u%% (hyst=%uC, %u Hz, duty %u..%u%%); %s\n",
			  curve_src,
			  therm->fan->bios.policy.temp_min,
			  therm->fan->bios.policy.pwm_min,
			  therm->fan->bios.policy.temp_mid,
			  therm->fan->bios.policy.pwm_mid,
			  therm->fan->bios.policy.temp_max,
			  therm->fan->bios.policy.pwm_max,
			  therm->fan->bios.policy.hysteresis,
			  therm->fan->bios.pwm_freq,
			  therm->fan->bios.min_duty,
			  therm->fan->bios.max_duty,
			  reason);
	else
		nvkm_info(subdev,
			  "fan: %s dual-slope curve %uC/%u%% -> %uC/%u%% -> %uC/%u%% (hyst=%uC, %u Hz, duty %u..%u%%); %s\n",
			  curve_src,
			  therm->fan->bios.policy.temp_min,
			  therm->fan->bios.policy.pwm_min,
			  therm->fan->bios.policy.temp_mid,
			  therm->fan->bios.policy.pwm_mid,
			  therm->fan->bios.policy.temp_max,
			  therm->fan->bios.policy.pwm_max,
			  therm->fan->bios.policy.hysteresis,
			  therm->fan->bios.pwm_freq,
			  therm->fan->bios.min_duty,
			  therm->fan->bios.max_duty,
			  reason);
}

static bool
gp100_therm_fan_hw_controlled(struct nvkm_therm *therm)
{
	struct gp100_therm *gt = gp100_therm(therm);

	if (!gt->probe_done)
		gp100_fan_probe_ownership(gt);

	return gt->hw_fan_ctrl;
}

static bool
gp100_therm_fan_degraded(struct nvkm_therm *therm)
{
	struct gp100_therm *gt = gp100_therm(therm);

	if (!gt->probe_done)
		gp100_fan_probe_ownership(gt);

	return gt->fan_degraded;
}

static int
gp100_fan_pwm_ctrl(struct nvkm_therm *therm, int line, bool enable)
{
	return 0;
}

static int
gp100_fan_pwm_get(struct nvkm_therm *therm, int line, u32 *divs, u32 *duty)
{
	struct nvkm_device *device = therm->subdev.device;
	u32 div_reg = nvkm_rd32(device, GP100_FAN_PWM_ACT_DIV);
	u32 duty_reg = nvkm_rd32(device, GP100_FAN_PWM_ACT_DUTY);

	if (div_reg == 0xffffffff || duty_reg == 0xffffffff)
		return -ENODEV;

	*divs = div_reg & GP100_FAN_PWM_MASK;
	*duty = duty_reg & GP100_FAN_PWM_MASK;
	if (!*divs)
		return -ENODEV;

	return 0;
}

static int
gp100_fan_pwm_set(struct nvkm_therm *therm, int line, u32 divs, u32 duty)
{
	struct gp100_therm *gt = gp100_therm(therm);
	struct nvkm_device *device = therm->subdev.device;
	u32 rb;

	if (gp100_therm_fan_hw_controlled(therm))
		return -EACCES;

	if (!divs || divs > GP100_FAN_PWM_MASK || duty > GP100_FAN_PWM_MASK)
		return -EINVAL;

	nvkm_mask(device, GP100_FAN_PWM_DIV, GP100_FAN_PWM_MASK, divs);
	nvkm_wr32(device, GP100_FAN_PWM_DUTY, duty | GP100_FAN_PWM_TRIGGER);
	rb = nvkm_rd32(device, GP100_FAN_PWM_DUTY);
	if (rb == 0xffffffff || (rb & GP100_FAN_PWM_MASK) != duty) {
		gt->hw_fan_ctrl = true;
		if (nvkm_rd32(device, GP100_PMU_FALCON_CPUCTL) &
		    GP100_PMU_FALCON_CPUCTL_HALTED)
			gt->fan_degraded = true;
		if (!gt->logged_fallback) {
			gt->logged_fallback = true;
			nvkm_warn(&therm->subdev,
				  "fan: PWM write rejected (wrote 0x%04x, read 0x%08x); falling back to firmware curve\n",
				  duty, rb);
		}
		return -EACCES;
	}

	return 0;
}

static int
gp100_fan_pwm_clock(struct nvkm_therm *therm, int line)
{
	return therm->subdev.device->crystal * 1000;
}

static int
gp100_therm_fan_sense(struct nvkm_therm *therm)
{
	struct nvkm_device *device = therm->subdev.device;
	u32 ctrl = nvkm_rd32(device, 0x00e720);
	u32 tach;

	if (ctrl == 0xffffffff)
		return -ENODEV;

	/*
	 * On Pascal boards where PMGR 0x00e720 is Level-0 write-protected
	 * and left disabled by firmware, fall back to GPIO edge timing on
	 * DCB_GPIO_FAN_SENSE rather than hiding fan1_input.
	 */
	if (!(ctrl & 0x00000001))
		return -EOPNOTSUPP;

	tach = nvkm_rd32(device, 0x00e728);
	if (tach == 0xffffffff)
		return -ENODEV;

	return (tach & 0x0000ffff) * 60 / 2;
}

static void
gp100_therm_init(struct nvkm_therm *therm)
{
	struct nvkm_device *device = therm->subdev.device;

	if (!therm->fan || therm->fan->tach.func == DCB_GPIO_UNUSED)
		return;

	if (nvkm_rd32(device, 0x00e720) & 0x00000001)
		return;

	/* Enable hardware tachometer without disturbing PMU/VBIOS fan PWM. */
	nvkm_mask(device, 0x00e720, 0x00000003, 0x00000002);
	nvkm_mask(device, 0x00d79c, 0x000000ff, therm->fan->tach.line);
	nvkm_wr32(device, 0x00e724, device->crystal * 1000);
	nvkm_mask(device, 0x00e720, 0x00000001, 0x00000001);
	nvkm_mask(device, 0x00e720, 0x00000002, 0x00000000);
}

static const struct nvkm_therm_func
gp100_therm_func = {
	.init = gp100_therm_init,
	.pwm_ctrl = gp100_fan_pwm_ctrl,
	.pwm_get = gp100_fan_pwm_get,
	.pwm_set = gp100_fan_pwm_set,
	.pwm_clock = gp100_fan_pwm_clock,
	.temp_get = gp100_temp_get,
	.fan_sense = gp100_therm_fan_sense,
	.fan_hw_controlled = gp100_therm_fan_hw_controlled,
	.fan_degraded = gp100_therm_fan_degraded,
	.program_alarms = nvkm_therm_program_alarms_polling,
};

static const struct nvkm_therm_func
gp102_therm_func = {
	.init = gp100_therm_init,
	.pwm_ctrl = gp100_fan_pwm_ctrl,
	.pwm_get = gp100_fan_pwm_get,
	.pwm_set = gp100_fan_pwm_set,
	.pwm_clock = gp100_fan_pwm_clock,
	.temp_get = gp100_temp_get,
	.fan_sense = gp100_therm_fan_sense,
	.fan_hw_controlled = gp100_therm_fan_hw_controlled,
	.fan_degraded = gp100_therm_fan_degraded,
	.program_alarms = nvkm_therm_program_alarms_polling,
	.clkgate_init = gf100_clkgate_init,
	.clkgate_enable = gp102_clkgate_enable,
	.clkgate_fini = gp102_clkgate_fini,
};

static int
gp100_therm_new_(const struct nvkm_therm_func *func, struct nvkm_device *device,
		 enum nvkm_subdev_type type, int inst,
		 struct nvkm_therm **ptherm)
{
	struct gp100_therm *gt;

	if (nvkm_gsp_rm(device->gsp))
		return -ENODEV;

	gt = kzalloc_obj(*gt);
	if (!gt)
		return -ENOMEM;

	gt->hw_fan_ctrl = true;
	nvkm_therm_ctor(&gt->base, device, type, inst, func);
	*ptherm = &gt->base;
	return 0;
}

int
gp100_therm_new(struct nvkm_device *device, enum nvkm_subdev_type type, int inst,
		struct nvkm_therm **ptherm)
{
	return gp100_therm_new_(&gp100_therm_func, device, type, inst, ptherm);
}

int
gp102_therm_new(struct nvkm_device *device, enum nvkm_subdev_type type, int inst,
		struct nvkm_therm **ptherm)
{
	int ret;

	ret = gp100_therm_new_(&gp102_therm_func, device, type, inst, ptherm);
	if (ret)
		return ret;

	(*ptherm)->clkgating_enabled = nvkm_boolopt(device->cfgopt,
						    "NvPmEnableGating", true);
	return 0;
}
