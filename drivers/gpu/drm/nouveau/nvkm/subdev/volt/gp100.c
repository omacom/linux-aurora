// SPDX-License-Identifier: MIT
/*
 * Copyright (c) 2026 Aurora Silicon
 *
 * Pascal (GP10x) PWM voltage control via THERM_VID0_PWM (0x020340/0x020344)
 * when Level-0 writable, or an unused display SOR PWM output routed to the
 * VBIOS DCB_GPIO_VID_PWM pin when THERM_VID0_PLM is firmware-locked.
 * Parameterized strictly from the card's VBIOS Voltage Rail/Device Table 1.0
 * (PSV) and VFE 3.0 reliability limits.
 */
#include "priv.h"

#include <linux/delay.h>
#include <linux/math64.h>
#include <linux/mutex.h>

#include <subdev/bios.h>
#include <subdev/bios/gpio.h>
#include <subdev/bios/vfe.h>
#include <subdev/bios/volt.h>
#include <subdev/therm.h>

#define GP100_THERM_VID0_PWM_PERIOD	0x020340
#define GP100_THERM_VID0_PWM_DUTY	0x020344
#define GP100_THERM_VID_PWM_TRIGGER	BIT(31)
#define GP100_THERM_VID_PWM_MASK	0x7fffffff
#define GP100_THERM_VID0_PLM		0x020384
#define GP100_THERM_VID_PLM_W_L0	BIT(4)

#define GP100_GPIO_OUTPUT_TRIGGER	0x00d604
#define GP100_GPIO_OUTPUT_TRIGGER_UPD	BIT(0)
#define GP100_GPIO_OUTPUT_CNTL(i)	(0x00d610 + ((i) * 4))
#define GP100_GPIO_OUTPUT_CNTL_SEL_MASK	0x000000ff
#define GP100_GPIO_OUTPUT_CNTL_OUT	BIT(12)
#define GP100_GPIO_OUTPUT_CNTL_OUT_EN	BIT(13)
#define GP100_GPIO_OUTPUT_CNTL_IN	BIT(14)
#define GP100_GPIO_OUTPUT_CNTL_INV	BIT(15)
#define GP100_GPIO_SEL_VID_PWM		0x5d
#define GP100_GPIO_SEL_SOR_PWM(i)	(0x80 + ((i) * 4))
#define GP100_GPIO_MAX_LINES		32

#define GP100_PDISP_CAP			0x612004
#define GP100_PDISP_SOR_PWM_DIV(i)	(0x61c080 + ((i) * 0x800))
#define GP100_PDISP_SOR_PWM_CTL(i)	(0x61c084 + ((i) * 0x800))
#define GP100_PDISP_SOR_PWM_MASK	0x00ffffff
#define GP100_PDISP_SOR_PWM_CLK_XTAL	BIT(30)
#define GP100_PDISP_SOR_PWM_SETTING_NEW	BIT(31)
#define GP100_PDISP_MAX_SORS		4

#define GP100_VOLT_XTAL4X_HZ		108000000
#define GP100_SOR_PWM_POLL_US		500
#define GP100_SOR_PWM_STEP_MIN_US	128

enum gp100_volt_mode {
	GP100_VOLT_MODE_RO = 0,
	GP100_VOLT_MODE_THERM_PWM,
	GP100_VOLT_MODE_SOR_PWM,
};

#define gp100_volt(p) container_of((p), struct gp100_volt, base)
struct gp100_volt {
	struct nvkm_volt base;
	struct mutex lock; /* serializes PWM, GPIO mux, and Vcore reads/writes */
	struct nvbios_volt_psv psv;
	enum gp100_volt_mode mode;
	u32 period;
	u32 boot_uv;
	bool writable;

	/* SOR PWM fallback state when THERM_VID0_PLM is write-locked. */
	u8 gpio_line;
	u8 sor_idx;
	u32 boot_gpio_cntl;
	u32 sor_period;
	u32 sor_duty;
	bool sor_active;
};

static int
gp100_volt_read_therm_uv(struct gp100_volt *volt)
{
	struct nvkm_device *device = volt->base.subdev.device;
	u32 period, duty;
	s64 uv;

	period = nvkm_rd32(device, GP100_THERM_VID0_PWM_PERIOD) &
		 GP100_THERM_VID_PWM_MASK;
	if (!period)
		return -ENODEV;

	duty = nvkm_rd32(device, GP100_THERM_VID0_PWM_DUTY) &
	       GP100_THERM_VID_PWM_MASK;
	if (duty > period)
		return -EINVAL;

	uv = volt->psv.base_uv +
	     div_s64((s64)duty * volt->psv.scale_uv, period);
	if (uv <= 0 || uv > INT_MAX)
		return -EINVAL;

	return (int)uv;
}

static int
gp100_volt_read_sor_uv(struct gp100_volt *volt)
{
	struct nvkm_device *device = volt->base.subdev.device;
	u32 period, duty;
	s64 uv;

	period = nvkm_rd32(device, GP100_PDISP_SOR_PWM_DIV(volt->sor_idx)) &
		 GP100_PDISP_SOR_PWM_MASK;
	if (!period)
		return -ENODEV;

	duty = nvkm_rd32(device, GP100_PDISP_SOR_PWM_CTL(volt->sor_idx)) &
	       GP100_PDISP_SOR_PWM_MASK;
	if (duty > period)
		return -EINVAL;

	uv = volt->psv.base_uv +
	     div_s64((s64)duty * volt->psv.scale_uv, period);
	if (uv <= 0 || uv > INT_MAX)
		return -EINVAL;

	return (int)uv;
}

static int
gp100_volt_get(struct nvkm_volt *base)
{
	struct gp100_volt *volt = gp100_volt(base);
	int ret;

	mutex_lock(&volt->lock);
	if (volt->sor_active)
		ret = gp100_volt_read_sor_uv(volt);
	else
		ret = gp100_volt_read_therm_uv(volt);
	mutex_unlock(&volt->lock);

	return ret;
}

static bool
gp100_volt_can_set(struct nvkm_volt *base)
{
	return gp100_volt(base)->writable;
}

static u32
gp100_volt_max_uv_get(struct nvkm_volt *base, int temp_c)
{
	struct gp100_volt *volt = gp100_volt(base);
	struct nvkm_bios *bios = base->subdev.device->bios;
	u32 max_uv = base->max_uv;
	u32 rel_uv = 0, period, max_duty;

	if (!max_uv)
		return 0;

	if (volt->psv.rel_vfe_idx != 0xff) {
		if (!bios ||
		    nvbios_vfe_rel_max_uv(bios, volt->psv.rel_vfe_idx,
					  temp_c, &rel_uv) ||
		    !rel_uv)
			return 0;
		max_uv = min(max_uv, rel_uv);
	}

	/*
	 * Quantize down to the highest voltage actually representable by the
	 * active PWM divider so VFE callers never plan a clock requiring a
	 * fractional step above max_duty.
	 */
	period = (volt->mode == GP100_VOLT_MODE_SOR_PWM)
		 ? volt->sor_period : volt->period;
	if (volt->writable && period && volt->psv.scale_uv > 0 &&
	    (s64)max_uv >= volt->psv.base_uv) {
		s64 delta = (s64)max_uv - volt->psv.base_uv;
		s64 q_uv;

		max_duty = min_t(u64, period,
				 div_u64((u64)delta * period,
					 (u32)volt->psv.scale_uv));
		q_uv = volt->psv.base_uv +
		       div_s64((s64)max_duty * volt->psv.scale_uv, period);
		if (q_uv > 0 && (u32)q_uv < max_uv)
			max_uv = (u32)q_uv;
	}

	return max_uv;
}

static u32
gp100_volt_live_max_uv(struct gp100_volt *volt)
{
	struct nvkm_device *device = volt->base.subdev.device;
	int temp = 50;

	if (device->therm) {
		int t = nvkm_therm_temp_get(device->therm);

		if (t >= 0 && t < 120)
			temp = t;
	}

	return gp100_volt_max_uv_get(&volt->base, temp);
}

static int
gp100_volt_calc_duty(const struct nvbios_volt_psv *psv, u32 period,
		     u32 min_uv, u32 max_uv, u32 req_uv, u32 *duty_out)
{
	u64 min_duty, max_duty, duty;
	s64 delta_min, delta_max, delta;
	u32 scale_uv;

	if (!period || psv->scale_uv <= 0 || !min_uv || !max_uv ||
	    min_uv > max_uv)
		return -EINVAL;

	scale_uv = (u32)psv->scale_uv;

	/*
	 * Bound duty to the exact integer sub-range of [0..period] whose
	 * encoded voltage base_uv + duty * scale_uv / period stays within
	 * [min_uv, max_uv]. Refuse the write if no representable duty fits.
	 */
	delta_max = (s64)max_uv - psv->base_uv;
	if (delta_max < 0)
		return -EINVAL;
	max_duty = min_t(u64, period,
			 div_u64((u64)delta_max * period, scale_uv));

	delta_min = (s64)min_uv - psv->base_uv;
	if (delta_min <= 0)
		min_duty = 0;
	else
		min_duty = DIV_ROUND_UP_ULL((u64)delta_min * period, scale_uv);

	if (min_duty > max_duty)
		return -EINVAL;

	req_uv = clamp(req_uv, min_uv, max_uv);
	delta = (s64)req_uv - psv->base_uv;
	if (delta <= 0)
		duty = min_duty;
	else
		duty = DIV_ROUND_UP_ULL((u64)delta * period, scale_uv);

	*duty_out = (u32)clamp(duty, min_duty, max_duty);
	return 0;
}

static int
gp100_sor_pwm_write(struct nvkm_device *device, u8 sor_idx, u32 period,
		    u32 duty, bool xtal_clk)
{
	u32 ctl = GP100_PDISP_SOR_PWM_SETTING_NEW |
		  (xtal_clk ? GP100_PDISP_SOR_PWM_CLK_XTAL : 0) |
		  (duty & GP100_PDISP_SOR_PWM_MASK);
	int wait_us;

	nvkm_wr32(device, GP100_PDISP_SOR_PWM_DIV(sor_idx),
		  period & GP100_PDISP_SOR_PWM_MASK);
	nvkm_wr32(device, GP100_PDISP_SOR_PWM_CTL(sor_idx), ctl);
	(void)nvkm_rd32(device, GP100_PDISP_SOR_PWM_CTL(sor_idx));

	for (wait_us = 0; wait_us < GP100_SOR_PWM_POLL_US; wait_us += 10) {
		if (!(nvkm_rd32(device, GP100_PDISP_SOR_PWM_CTL(sor_idx)) &
		      GP100_PDISP_SOR_PWM_SETTING_NEW))
			return 0;
		usleep_range(10, 20);
	}

	return -ETIMEDOUT;
}

static int
gp100_volt_sor_ramp_locked(struct gp100_volt *volt, u32 target_duty)
{
	struct nvkm_device *device = volt->base.subdev.device;
	u32 step_us = clamp_t(u32, volt->psv.settle_us,
			      GP100_SOR_PWM_STEP_MIN_US, 2000);
	bool raising = target_duty > volt->sor_duty;
	int ret;

	while (volt->sor_duty != target_duty) {
		u32 next_duty = (target_duty > volt->sor_duty)
				? (volt->sor_duty + 1)
				: (volt->sor_duty - 1);

		ret = gp100_sor_pwm_write(device, volt->sor_idx,
					  volt->sor_period, next_duty, true);
		if (ret)
			return ret;

		volt->sor_duty = next_duty;
		usleep_range(step_us, step_us + 64);
	}

	/* Allow board VRM LC filter and bulk caps to settle after raising Vcore. */
	if (raising)
		usleep_range(1000, 1500);

	return 0;
}

static int
gp100_volt_sor_restore_boot_locked(struct gp100_volt *volt)
{
	struct nvkm_subdev *subdev = &volt->base.subdev;
	struct nvkm_device *device = subdev->device;
	u32 settle_us = clamp_t(u32, volt->psv.settle_us, 1000, 2000);
	u32 boot_duty, rb;
	int ret;

	if (!volt->sor_active)
		return 0;

	/* Ramp cleanly back to boot voltage before handing GPIO back to THERM_VID0. */
	if (volt->boot_uv &&
	    !gp100_volt_calc_duty(&volt->psv, volt->sor_period,
				  volt->base.min_uv, volt->base.max_uv,
				  volt->boot_uv, &boot_duty)) {
		ret = gp100_volt_sor_ramp_locked(volt, boot_duty);
		if (ret)
			nvkm_warn(subdev, "SOR%u PWM ramp-down failed (%d)\n",
				  volt->sor_idx, ret);
	}

	nvkm_wr32(device, GP100_GPIO_OUTPUT_CNTL(volt->gpio_line),
		  volt->boot_gpio_cntl);
	nvkm_wr32(device, GP100_GPIO_OUTPUT_TRIGGER,
		  GP100_GPIO_OUTPUT_TRIGGER_UPD);
	rb = nvkm_rd32(device, GP100_GPIO_OUTPUT_CNTL(volt->gpio_line));
	usleep_range(settle_us, settle_us + 500);

	if ((rb & GP100_GPIO_OUTPUT_CNTL_SEL_MASK) !=
	    (volt->boot_gpio_cntl & GP100_GPIO_OUTPUT_CNTL_SEL_MASK)) {
		nvkm_error(subdev,
			   "failed to restore GPIO%u VID PWM mux (0x%08x != 0x%08x)\n",
			   volt->gpio_line, rb, volt->boot_gpio_cntl);
		return -EIO;
	}

	(void)gp100_sor_pwm_write(device, volt->sor_idx, 0, 0, false);
	volt->sor_active = false;
	volt->sor_duty = 0;
	return 0;
}

static int
gp100_volt_set_sor_locked(struct gp100_volt *volt, u32 uv, u32 max_uv)
{
	struct nvkm_subdev *subdev = &volt->base.subdev;
	struct nvkm_device *device = subdev->device;
	u32 target_duty, start_duty, gpio_val, rb;
	u32 settle_us = clamp_t(u32, volt->psv.settle_us, 1000, 2000);
	int ret;

	/* Hand cleanly back to native THERM_VID0_PWM when returning to boot idle. */
	if (volt->boot_uv && uv <= volt->boot_uv)
		return gp100_volt_sor_restore_boot_locked(volt);

	ret = gp100_volt_calc_duty(&volt->psv, volt->sor_period,
				   volt->base.min_uv, max_uv, uv, &target_duty);
	if (ret)
		return ret;

	if (!volt->sor_active) {
		int cur_uv = gp100_volt_read_therm_uv(volt);
		u32 init_uv = (cur_uv > 0) ? (u32)cur_uv : volt->boot_uv;

		/*
		 * Pre-sync SOR_PWM at or just above the live THERM_VID0 voltage
		 * before switching the GPIO mux so there is never a voltage droop.
		 */
		ret = gp100_volt_calc_duty(&volt->psv, volt->sor_period,
					   volt->base.min_uv, max_uv,
					   init_uv, &start_duty);
		if (ret)
			return ret;

		ret = gp100_sor_pwm_write(device, volt->sor_idx,
					  volt->sor_period, start_duty, true);
		if (ret)
			return ret;

		usleep_range(1000, 1500);

		gpio_val = (volt->boot_gpio_cntl &
			    ~GP100_GPIO_OUTPUT_CNTL_SEL_MASK) |
			   GP100_GPIO_SEL_SOR_PWM(volt->sor_idx);
		nvkm_wr32(device, GP100_GPIO_OUTPUT_CNTL(volt->gpio_line),
			  gpio_val);
		nvkm_wr32(device, GP100_GPIO_OUTPUT_TRIGGER,
			  GP100_GPIO_OUTPUT_TRIGGER_UPD);
		rb = nvkm_rd32(device, GP100_GPIO_OUTPUT_CNTL(volt->gpio_line));
		if ((rb & GP100_GPIO_OUTPUT_CNTL_SEL_MASK) !=
		    GP100_GPIO_SEL_SOR_PWM(volt->sor_idx)) {
			nvkm_error(subdev,
				   "GPIO%u VID PWM mux switch rejected (0x%08x)\n",
				   volt->gpio_line, rb);
			(void)gp100_sor_pwm_write(device, volt->sor_idx,
						  0, 0, false);
			return -EIO;
		}

		usleep_range(settle_us, settle_us + 500);
		volt->sor_active = true;
		volt->sor_duty = start_duty;
	}

	return gp100_volt_sor_ramp_locked(volt, target_duty);
}

static int
gp100_volt_set(struct nvkm_volt *base, u32 uv)
{
	struct gp100_volt *volt = gp100_volt(base);
	struct nvkm_device *device = base->subdev.device;
	u32 period, duty, max_uv;
	int ret;

	mutex_lock(&volt->lock);

	if (!volt->writable) {
		ret = -EACCES;
		goto out;
	}

	max_uv = gp100_volt_live_max_uv(volt);
	if (!max_uv) {
		/*
		 * When the VBIOS reliability equation fails to evaluate,
		 * refuse all voltage raises above boot_uv while still
		 * permitting a safe return to boot_uv.
		 */
		if (!volt->boot_uv || uv > volt->boot_uv ||
		    volt->boot_uv > base->max_uv) {
			ret = -EINVAL;
			goto out;
		}
		max_uv = volt->boot_uv;
	}
	if (base->min_uv > max_uv) {
		ret = -EINVAL;
		goto out;
	}

	if (volt->mode == GP100_VOLT_MODE_SOR_PWM) {
		ret = gp100_volt_set_sor_locked(volt, uv, max_uv);
		goto out;
	}

	period = nvkm_rd32(device, GP100_THERM_VID0_PWM_PERIOD) &
		 GP100_THERM_VID_PWM_MASK;
	if (!period)
		period = volt->period;
	if (!period) {
		ret = -ENODEV;
		goto out;
	}

	ret = gp100_volt_calc_duty(&volt->psv, period, base->min_uv,
				   max_uv, uv, &duty);
	if (ret)
		goto out;

	nvkm_wr32(device, GP100_THERM_VID0_PWM_DUTY,
		  GP100_THERM_VID_PWM_TRIGGER | duty);
	(void)nvkm_rd32(device, GP100_THERM_VID0_PWM_DUTY);

	if (volt->psv.settle_us)
		udelay(min_t(u32, volt->psv.settle_us, 2000));

out:
	mutex_unlock(&volt->lock);
	return ret;
}

static int
gp100_volt_set_id(struct nvkm_volt *base, u8 id, int condition)
{
	/*
	 * Pascal P-state 3.0 (v0x50) uses VFE 3.0 curves rather than legacy
	 * VMAP voltage IDs. Returning -ENODEV prevents nvkm_volt_set_id()
	 * from falling back to the legacy id * 10 mV heuristic.
	 */
	return -ENODEV;
}

static bool
gp100_volt_bounds_init(const struct nvbios_volt_psv *psv, u32 *min_uv_out,
		       u32 *max_uv_out)
{
	u32 min_uv, max_uv;
	bool have_floor, have_ceil;

	min_uv = max(psv->min_uv, psv->vmin_uv);
	have_floor = min_uv > 0;

	if (psv->max_uv && psv->rel_max_uv) {
		max_uv = min(psv->max_uv, psv->rel_max_uv);
		have_ceil = true;
	} else {
		max_uv = psv->rel_max_uv ? psv->rel_max_uv : psv->max_uv;
		have_ceil = false;
	}

	if (min_uv && max_uv && min_uv > max_uv) {
		*min_uv_out = 0;
		*max_uv_out = 0;
		return false;
	}

	*min_uv_out = min_uv;
	*max_uv_out = max_uv;

	return have_floor && have_ceil;
}

static bool
gp100_volt_sor_in_use(struct nvkm_device *device, u8 sor_idx)
{
	u8 sel = GP100_GPIO_SEL_SOR_PWM(sor_idx);
	int g;

	if (nvkm_rd32(device, GP100_PDISP_SOR_PWM_DIV(sor_idx)) ||
	    nvkm_rd32(device, GP100_PDISP_SOR_PWM_CTL(sor_idx)))
		return true;

	for (g = 0; g < GP100_GPIO_MAX_LINES; g++) {
		u32 cntl = nvkm_rd32(device, GP100_GPIO_OUTPUT_CNTL(g));

		if ((cntl & GP100_GPIO_OUTPUT_CNTL_SEL_MASK) == sel)
			return true;
	}

	return false;
}

static bool
gp100_volt_probe_sor_pwm(struct gp100_volt *volt, u32 min_uv, u32 max_uv)
{
	struct nvkm_subdev *subdev = &volt->base.subdev;
	struct nvkm_device *device = subdev->device;
	struct nvkm_bios *bios = device->bios;
	struct dcb_gpio_func func;
	u8 ver, len;
	u32 xtal_hz, sor_period, duty, boot_gpio, probe_rb, sor_mask;
	int sor;

	if (!bios || !device->crystal || !volt->psv.freq_hz)
		return false;

	/* Never access PDISP registers on headless devices without display. */
	if (!device->disp)
		return false;

	xtal_hz = device->crystal * 1000U;
	sor_period = DIV_ROUND_CLOSEST(xtal_hz, volt->psv.freq_hz);
	if (sor_period < 16 || sor_period > 0xffff)
		return false;

	if (gp100_volt_calc_duty(&volt->psv, sor_period, min_uv, max_uv,
				 min_uv, &duty))
		return false;

	if (!dcb_gpio_match(bios, 0, DCB_GPIO_VID_PWM, 0xff, &ver, &len, &func))
		return false;
	if (func.line >= GP100_GPIO_MAX_LINES)
		return false;

	boot_gpio = nvkm_rd32(device, GP100_GPIO_OUTPUT_CNTL(func.line));
	if ((boot_gpio & GP100_GPIO_OUTPUT_CNTL_SEL_MASK) !=
	    GP100_GPIO_SEL_VID_PWM)
		return false;
	if (!(boot_gpio & GP100_GPIO_OUTPUT_CNTL_OUT_EN) ||
	    (boot_gpio & GP100_GPIO_OUTPUT_CNTL_INV))
		return false;

	/*
	 * Verify GPIO_OUTPUT_CNTL is Level-0 writable without touching the
	 * live pin: toggle manual OUT (BIT 12) without writing TRIGGER, then
	 * immediately restore the original value. Ignore live pin sense
	 * BIT(14) which toggles continuously at the PWM carrier frequency.
	 */
	nvkm_wr32(device, GP100_GPIO_OUTPUT_CNTL(func.line),
		  (boot_gpio & ~GP100_GPIO_OUTPUT_CNTL_IN) ^
		  GP100_GPIO_OUTPUT_CNTL_OUT);
	probe_rb = nvkm_rd32(device, GP100_GPIO_OUTPUT_CNTL(func.line));
	nvkm_wr32(device, GP100_GPIO_OUTPUT_CNTL(func.line),
		  boot_gpio & ~GP100_GPIO_OUTPUT_CNTL_IN);
	(void)nvkm_rd32(device, GP100_GPIO_OUTPUT_CNTL(func.line));
	if ((probe_rb & GP100_GPIO_OUTPUT_CNTL_OUT) !=
	    ((boot_gpio ^ GP100_GPIO_OUTPUT_CNTL_OUT) &
	     GP100_GPIO_OUTPUT_CNTL_OUT))
		return false;

	sor_mask = nvkm_rd32(device, GP100_PDISP_CAP);
	if (sor_mask == ~0U)
		return false;
	sor_mask = (sor_mask & 0x0000ff00) >> 8;

	/* Prefer higher SOR indices so SOR0 remains free for eDP backlights. */
	for (sor = GP100_PDISP_MAX_SORS - 1; sor >= 0; sor--) {
		u32 div_rb;

		if (!(sor_mask & BIT(sor)))
			continue;
		if (gp100_volt_sor_in_use(device, sor))
			continue;

		if (gp100_sor_pwm_write(device, sor, sor_period, 0, true))
			continue;
		div_rb = nvkm_rd32(device, GP100_PDISP_SOR_PWM_DIV(sor)) &
			 GP100_PDISP_SOR_PWM_MASK;
		(void)gp100_sor_pwm_write(device, sor, 0, 0, false);

		if (div_rb != sor_period)
			continue;

		volt->gpio_line = func.line;
		volt->sor_idx = sor;
		volt->boot_gpio_cntl = boot_gpio & ~GP100_GPIO_OUTPUT_CNTL_IN;
		volt->sor_period = sor_period;
		volt->sor_active = false;
		volt->sor_duty = 0;
		return true;
	}

	return false;
}

static int
gp100_volt_oneinit(struct nvkm_volt *base)
{
	struct gp100_volt *volt = gp100_volt(base);
	struct nvkm_device *device = base->subdev.device;
	u32 period, plm, min_uv, max_uv, duty;
	bool bounds_ok;
	int boot_uv;

	mutex_lock(&volt->lock);

	period = nvkm_rd32(device, GP100_THERM_VID0_PWM_PERIOD) &
		 GP100_THERM_VID_PWM_MASK;
	if (!period && volt->psv.freq_hz)
		period = GP100_VOLT_XTAL4X_HZ / volt->psv.freq_hz;
	volt->period = period;

	boot_uv = gp100_volt_read_therm_uv(volt);
	if (boot_uv > 0)
		volt->boot_uv = (u32)boot_uv;

	bounds_ok = gp100_volt_bounds_init(&volt->psv, &min_uv, &max_uv);
	base->min_uv = min_uv;
	base->max_uv = max_uv;

	/*
	 * If VBIOS specifies a reliability VFE equation index, require that
	 * it evaluates cleanly before enabling voltage writes.
	 */
	if (bounds_ok && volt->psv.rel_vfe_idx != 0xff &&
	    !gp100_volt_live_max_uv(volt)) {
		nvkm_warn(&base->subdev,
			  "VBIOS reliability VFE idx %u failed to evaluate; keeping volt ro\n",
			  volt->psv.rel_vfe_idx);
		bounds_ok = false;
	}

	plm = nvkm_rd32(device, GP100_THERM_VID0_PLM);
	volt->mode = GP100_VOLT_MODE_RO;
	volt->writable = false;

	if (bounds_ok && (plm & GP100_THERM_VID_PLM_W_L0) && volt->period &&
	    !gp100_volt_calc_duty(&volt->psv, volt->period, min_uv, max_uv,
				  min_uv, &duty)) {
		volt->mode = GP100_VOLT_MODE_THERM_PWM;
		volt->writable = true;
	} else if (bounds_ok && gp100_volt_probe_sor_pwm(volt, min_uv, max_uv)) {
		volt->mode = GP100_VOLT_MODE_SOR_PWM;
		volt->writable = true;
	}

	if (volt->mode == GP100_VOLT_MODE_SOR_PWM) {
		nvkm_info(&base->subdev,
			  "PSV PWM: GPIO%u via SOR%u (div=%u) range=[%u..%u]uV boot=%uuV\n",
			  volt->gpio_line, volt->sor_idx, volt->sor_period,
			  base->min_uv, base->max_uv, volt->boot_uv);
	} else {
		nvkm_debug(&base->subdev,
			   "PSV PWM: period=%u base=%d scale=%d range=[%u..%u]uV boot=%uuV %s\n",
			   volt->period, volt->psv.base_uv, volt->psv.scale_uv,
			   base->min_uv, base->max_uv, volt->boot_uv,
			   volt->writable ? "rw" : "ro");
	}

	mutex_unlock(&volt->lock);
	return 0;
}

static int
gp100_volt_fini(struct nvkm_volt *base, bool suspend)
{
	struct gp100_volt *volt = gp100_volt(base);
	int ret = 0;

	mutex_lock(&volt->lock);
	if (volt->mode == GP100_VOLT_MODE_SOR_PWM && volt->sor_active) {
		if (READ_ONCE(base->keep_on_fini))
			nvkm_warn(&base->subdev,
				  "preserving SOR%u PWM Vcore on fini after clock restore failure\n",
				  volt->sor_idx);
		else
			ret = gp100_volt_sor_restore_boot_locked(volt);
	}
	mutex_unlock(&volt->lock);

	return ret;
}

static const struct nvkm_volt_func
gp100_volt_func = {
	.oneinit = gp100_volt_oneinit,
	.fini = gp100_volt_fini,
	.volt_get = gp100_volt_get,
	.volt_set = gp100_volt_set,
	.can_set = gp100_volt_can_set,
	.max_uv_get = gp100_volt_max_uv_get,
	.set_id = gp100_volt_set_id,
};

int
gp100_volt_new(struct nvkm_device *device, enum nvkm_subdev_type type,
	       int inst, struct nvkm_volt **pvolt)
{
	struct nvbios_volt_psv psv;
	struct gp100_volt *volt;
	int ret;

	if (!device->bios)
		return -ENODEV;

	ret = nvbios_volt_psv_parse(device->bios, &psv);
	if (ret)
		return -ENODEV;

	volt = kzalloc_obj(*volt);
	if (!volt)
		return -ENOMEM;

	mutex_init(&volt->lock);
	nvkm_volt_ctor(&gp100_volt_func, device, type, inst, &volt->base);
	*pvolt = &volt->base;
	volt->psv = psv;

	return 0;
}
