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
	bool mux_uncertain;
	bool sor_uncertain;
};

/* Masking a failed read turns it into a plausible full-scale count. */
static int
gp100_volt_read_therm_pwm(struct nvkm_device *device, u32 reg)
{
	u32 value = nvkm_rd32(device, reg);

	if (value == ~0U)
		return -EIO;
	return value & GP100_THERM_VID_PWM_MASK;
}

static int
gp100_volt_read_therm_uv(struct gp100_volt *volt)
{
	struct nvkm_device *device = volt->base.subdev.device;
	int period, duty;
	s64 uv;

	period = gp100_volt_read_therm_pwm(device, GP100_THERM_VID0_PWM_PERIOD);
	if (period <= 0)
		return period ?: -ENODEV;

	duty = gp100_volt_read_therm_pwm(device, GP100_THERM_VID0_PWM_DUTY);
	if (duty < 0)
		return duty;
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
	u32 period, ctl, duty;
	s64 uv;

	volt->sor_uncertain = true;
	period = nvkm_rd32(device, GP100_PDISP_SOR_PWM_DIV(volt->sor_idx)) &
		 GP100_PDISP_SOR_PWM_MASK;
	if (!period)
		return -ENODEV;
	if (period != volt->sor_period)
		return -EIO;

	ctl = nvkm_rd32(device, GP100_PDISP_SOR_PWM_CTL(volt->sor_idx));
	if (ctl & GP100_PDISP_SOR_PWM_SETTING_NEW)
		return -EBUSY;
	duty = ctl & GP100_PDISP_SOR_PWM_MASK;
	if (duty > period)
		return -EINVAL;

	uv = volt->psv.base_uv +
	     div_s64((s64)duty * volt->psv.scale_uv, period);
	if (uv <= 0 || uv > INT_MAX)
		return -EINVAL;

	/* A step can complete after the ramp times out. */
	volt->sor_duty = duty;
	volt->sor_uncertain = false;
	return (int)uv;
}

static bool
gp100_volt_mux_matches(u32 gpio, u32 sel)
{
	u32 mask = GP100_GPIO_OUTPUT_CNTL_SEL_MASK |
		   GP100_GPIO_OUTPUT_CNTL_OUT_EN | GP100_GPIO_OUTPUT_CNTL_INV;

	return (gpio & mask) == (sel | GP100_GPIO_OUTPUT_CNTL_OUT_EN);
}

/*
 * A GPIO write can take effect even if its readback fails. After such a
 * switch or a failed handback, find the live source before using either
 * PWM. A retained SOR can also have changed duty across suspend.
 */
static int
gp100_volt_sync_mux_locked(struct gp100_volt *volt)
{
	struct nvkm_device *device = volt->base.subdev.device;
	u32 gpio;

	if (!volt->mux_uncertain)
		return 0;

	gpio = nvkm_rd32(device, GP100_GPIO_OUTPUT_CNTL(volt->gpio_line));
	if (gp100_volt_mux_matches(gpio, GP100_GPIO_SEL_SOR_PWM(volt->sor_idx))) {
		volt->sor_active = true;
		volt->sor_uncertain = true;
	} else if (gp100_volt_mux_matches(gpio, GP100_GPIO_SEL_VID_PWM)) {
		volt->sor_active = false;
	} else {
		return -EIO;
	}

	volt->mux_uncertain = false;
	return 0;
}

static int
gp100_volt_get(struct nvkm_volt *base)
{
	struct gp100_volt *volt = gp100_volt(base);
	int ret;

	mutex_lock(&volt->lock);
	ret = gp100_volt_sync_mux_locked(volt);
	if (!ret)
		ret = volt->sor_active ? gp100_volt_read_sor_uv(volt) :
					 gp100_volt_read_therm_uv(volt);
	mutex_unlock(&volt->lock);

	return ret;
}

static bool
gp100_volt_can_set(struct nvkm_volt *base)
{
	return gp100_volt(base)->writable;
}

static u32
gp100_volt_floor_uv(struct nvkm_volt *base, u32 limit_uv)
{
	struct gp100_volt *volt = gp100_volt(base);
	u32 period, duty;
	s64 delta = (s64)limit_uv - volt->psv.base_uv;
	s64 uv;

	period = volt->mode == GP100_VOLT_MODE_SOR_PWM ? volt->sor_period : volt->period;
	if (!volt->writable || !period || volt->psv.scale_uv <= 0 || delta < 0)
		return 0;

	duty = min_t(u64, period, div_u64((u64)delta * period, (u32)volt->psv.scale_uv));
	uv = volt->psv.base_uv + div_s64((s64)duty * volt->psv.scale_uv, period);
	return uv > 0 ? (u32)uv : 0;
}

static u32
gp100_volt_limit_uv(struct nvkm_volt *base, int temp_c)
{
	struct gp100_volt *volt = gp100_volt(base);
	struct nvkm_bios *bios = base->subdev.device->bios;
	u32 max_uv = base->max_uv;
	u32 rel_uv = 0;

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

	return max_uv;
}

static u32
gp100_volt_max_uv_get(struct nvkm_volt *base, int temp_c)
{
	u32 max_uv = gp100_volt_limit_uv(base, temp_c);

	/* Do not plan a clock above the last representable PWM step. */
	return gp100_volt_floor_uv(base, max_uv) ?: max_uv;
}

static int
gp100_volt_live_limit(struct gp100_volt *volt, u32 uv, u32 gpc_khz, u32 *max_uv)
{
	struct nvkm_device *device = volt->base.subdev.device;
	int temp = device->therm ? nvkm_therm_temp_get(device->therm) : -ENODEV;

	if (temp < 0 || temp >= 120) {
		if (gpc_khz)
			return -EIO;
		temp = 50;
	}

	/* Use the same sample for the frequency and reliability curves. */
	if (gpc_khz) {
		u32 ceiling;

		if (!device->bios ||
		    nvbios_vfe_gpc_max_khz(device->bios, uv, temp, &ceiling))
			return -EIO;
		if (ceiling < gpc_khz)
			return -ERANGE;
	}

	/*
	 * The setter converts this limit to a duty count. Passing the
	 * planner's truncated voltage here can lose a full PWM step.
	 */
	*max_uv = gp100_volt_limit_uv(&volt->base, temp);
	return 0;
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

/*
 * The clock was checked at uv. A new limit or period can put the last
 * legal count below that voltage. Reject the request before any write
 * so the clock driver can select a lower rate.
 */
static int
gp100_volt_target_duty(struct gp100_volt *volt, u32 period, u32 max_uv, u32 uv, u32 *duty)
{
	u32 min_uv = max(volt->base.min_uv, uv);

	if (gp100_volt_calc_duty(&volt->psv, period, min_uv, max_uv, uv, duty))
		return -ERANGE;
	return 0;
}

static int
gp100_sor_pwm_write(struct nvkm_device *device, u8 sor_idx, u32 period,
		    u32 duty, bool xtal_clk)
{
	u32 ctl = GP100_PDISP_SOR_PWM_SETTING_NEW |
		  (xtal_clk ? GP100_PDISP_SOR_PWM_CLK_XTAL : 0) |
		  (duty & GP100_PDISP_SOR_PWM_MASK);
	u32 rb;
	int wait_us;

	nvkm_wr32(device, GP100_PDISP_SOR_PWM_DIV(sor_idx),
		  period & GP100_PDISP_SOR_PWM_MASK);
	nvkm_wr32(device, GP100_PDISP_SOR_PWM_CTL(sor_idx), ctl);

	rb = nvkm_rd32(device, GP100_PDISP_SOR_PWM_CTL(sor_idx));
	if (rb & GP100_PDISP_SOR_PWM_SETTING_NEW) {
		for (wait_us = 0; wait_us < GP100_SOR_PWM_POLL_US; wait_us += 10) {
			rb = nvkm_rd32(device, GP100_PDISP_SOR_PWM_CTL(sor_idx));
			if (!(rb & GP100_PDISP_SOR_PWM_SETTING_NEW))
				break;
			usleep_range(10, 20);
		}
		if (rb & GP100_PDISP_SOR_PWM_SETTING_NEW)
			return -ETIMEDOUT;
	}

	/* A rejected write can also leave SETTING_NEW clear. */
	if ((rb & GP100_PDISP_SOR_PWM_MASK) != duty)
		return -EIO;
	rb = nvkm_rd32(device, GP100_PDISP_SOR_PWM_DIV(sor_idx));
	return (rb & GP100_PDISP_SOR_PWM_MASK) == period ? 0 : -EIO;
}

static int
gp100_volt_sor_ramp_locked(struct gp100_volt *volt, u32 target_duty)
{
	struct nvkm_device *device = volt->base.subdev.device;
	u32 step_us = clamp_t(u32, volt->psv.settle_us,
			      GP100_SOR_PWM_STEP_MIN_US, 2000);
	bool raising;
	int ret;

	/* Never start a second ramp from an unconfirmed duty. */
	if (volt->sor_uncertain) {
		ret = gp100_volt_read_sor_uv(volt);
		if (ret < 0)
			return ret;
	}
	raising = target_duty > volt->sor_duty;

	while (volt->sor_duty != target_duty) {
		u32 next_duty = (target_duty > volt->sor_duty)
				? (volt->sor_duty + 1)
				: (volt->sor_duty - 1);

		ret = gp100_sor_pwm_write(device, volt->sor_idx,
					  volt->sor_period, next_duty, true);
		if (ret) {
			volt->sor_uncertain = true;
			return ret;
		}

		volt->sor_duty = next_duty;
		usleep_range(step_us, step_us + 64);
	}

	/* Allow board VRM LC filter and bulk caps to settle after raising Vcore. */
	if (raising)
		usleep_range(1000, 1500);

	return 0;
}

static int
gp100_volt_sor_prepare_boot_locked(struct gp100_volt *volt, u32 max_uv)
{
	u32 boot_duty;
	int ret;

	/*
	 * THERM can change while SOR drives the pin. Only the
	 * saved boot voltage was checked for the return to native PWM.
	 */
	if (!volt->boot_uv || gp100_volt_read_therm_uv(volt) != volt->boot_uv)
		return -ERANGE;

	ret = gp100_volt_target_duty(volt, volt->sor_period, max_uv, volt->boot_uv, &boot_duty);
	if (ret)
		return ret;

	if (volt->sor_uncertain || volt->sor_duty != boot_duty) {
		ret = gp100_volt_sor_ramp_locked(volt, boot_duty);
		if (ret)
			return ret;

		/* The ramp sleeps between duty changes. Check again at the mux. */
		if (gp100_volt_read_therm_uv(volt) != volt->boot_uv)
			return -ERANGE;
	}

	return 0;
}

static int
gp100_volt_sor_restore_boot_locked(struct gp100_volt *volt, u32 max_uv)
{
	struct nvkm_subdev *subdev = &volt->base.subdev;
	struct nvkm_device *device = subdev->device;
	u32 settle_us = clamp_t(u32, volt->psv.settle_us, 1000, 2000);
	u32 rb;
	int ret;

	ret = gp100_volt_sync_mux_locked(volt);
	if (ret || !volt->sor_active)
		return ret;

	ret = gp100_volt_sor_prepare_boot_locked(volt, max_uv);
	if (ret)
		return ret;

	nvkm_wr32(device, GP100_GPIO_OUTPUT_CNTL(volt->gpio_line),
		  volt->boot_gpio_cntl);
	nvkm_wr32(device, GP100_GPIO_OUTPUT_TRIGGER,
		  GP100_GPIO_OUTPUT_TRIGGER_UPD);
	rb = nvkm_rd32(device, GP100_GPIO_OUTPUT_CNTL(volt->gpio_line));
	usleep_range(settle_us, settle_us + 500);

	if (!gp100_volt_mux_matches(rb, GP100_GPIO_SEL_VID_PWM)) {
		volt->mux_uncertain = true;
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
		return gp100_volt_sor_restore_boot_locked(volt, max_uv);

	ret = gp100_volt_sync_mux_locked(volt);
	if (ret)
		return ret;

	ret = gp100_volt_target_duty(volt, volt->sor_period, max_uv, uv, &target_duty);
	if (ret)
		return ret;

	if (!volt->sor_active) {
		int cur_uv = gp100_volt_read_therm_uv(volt);

		/* Match the live THERM voltage without rounding below it. */
		if (cur_uv <= 0)
			return cur_uv ?: -EIO;
		ret = gp100_volt_target_duty(volt, volt->sor_period, max_uv, cur_uv, &start_duty);
		if (ret)
			return ret;

		/* A previous setup or shutdown may still be pending. */
		if (nvkm_rd32(device, GP100_PDISP_SOR_PWM_CTL(volt->sor_idx)) &
		    GP100_PDISP_SOR_PWM_SETTING_NEW)
			return -EBUSY;

		ret = gp100_sor_pwm_write(device, volt->sor_idx,
					  volt->sor_period, start_duty, true);
		if (ret)
			return ret;

		usleep_range(1000, 1500);

		/* THERM still drives the pin while the SOR output settles. */
		if (gp100_volt_read_therm_uv(volt) != cur_uv) {
			(void)gp100_sor_pwm_write(device, volt->sor_idx, 0, 0, false);
			return -EIO;
		}

		gpio_val = (volt->boot_gpio_cntl &
			    ~GP100_GPIO_OUTPUT_CNTL_SEL_MASK) |
			   GP100_GPIO_SEL_SOR_PWM(volt->sor_idx);
		nvkm_wr32(device, GP100_GPIO_OUTPUT_CNTL(volt->gpio_line),
			  gpio_val);
		nvkm_wr32(device, GP100_GPIO_OUTPUT_TRIGGER,
			  GP100_GPIO_OUTPUT_TRIGGER_UPD);
		rb = nvkm_rd32(device, GP100_GPIO_OUTPUT_CNTL(volt->gpio_line));
		usleep_range(settle_us, settle_us + 500);
		if (!gp100_volt_mux_matches(rb, GP100_GPIO_SEL_SOR_PWM(volt->sor_idx))) {
			nvkm_error(subdev,
				   "GPIO%u VID PWM mux switch unverified (0x%08x)\n",
				   volt->gpio_line, rb);
			/* The pin may already be using the staged duty. */
			volt->mux_uncertain = true;
			return -EIO;
		}

		volt->sor_active = true;
		volt->sor_uncertain = false;
		volt->sor_duty = start_duty;
	}

	return gp100_volt_sor_ramp_locked(volt, target_duty);
}

static int
gp100_volt_program(struct nvkm_volt *base, u32 uv, u32 gpc_khz)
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

	ret = gp100_volt_live_limit(volt, uv, gpc_khz, &max_uv);
	if (ret)
		goto out;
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

	ret = gp100_volt_read_therm_pwm(device, GP100_THERM_VID0_PWM_PERIOD);
	if (ret < 0)
		goto out;
	period = ret ?: volt->period;
	if (!period) {
		ret = -ENODEV;
		goto out;
	}

	ret = gp100_volt_target_duty(volt, period, max_uv, uv, &duty);
	if (ret)
		goto out;

	nvkm_wr32(device, GP100_THERM_VID0_PWM_DUTY,
		  GP100_THERM_VID_PWM_TRIGGER | duty);
	ret = gp100_volt_read_therm_pwm(device, GP100_THERM_VID0_PWM_DUTY);

	if (volt->psv.settle_us) {
		udelay(min_t(u32, volt->psv.settle_us, 2000));
		/* The posted write may still show the old duty before settling. */
		if (ret >= 0 && ret != duty)
			ret = gp100_volt_read_therm_pwm(device, GP100_THERM_VID0_PWM_DUTY);
	}
	ret = ret == duty ? 0 : -EIO;

out:
	mutex_unlock(&volt->lock);
	return ret;
}

static int
gp100_volt_set(struct nvkm_volt *base, u32 uv)
{
	return gp100_volt_program(base, uv, 0);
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

		if (cntl == ~0U || (cntl & GP100_GPIO_OUTPUT_CNTL_SEL_MASK) == sel)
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
	u32 xtal_hz, sor_period, duty, boot_gpio, probe_rb, restore_rb, sor_mask;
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

	/* Do not borrow a SOR without a representable return point. */
	if (volt->boot_uv < min_uv ||
	    gp100_volt_target_duty(volt, sor_period, max_uv, volt->boot_uv, &duty))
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
	restore_rb = nvkm_rd32(device, GP100_GPIO_OUTPUT_CNTL(func.line));
	if (probe_rb == ~0U || restore_rb == ~0U ||
	    ((restore_rb ^ boot_gpio) & GP100_GPIO_OUTPUT_CNTL_OUT))
		return false;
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
		if (!(sor_mask & BIT(sor)))
			continue;
		if (gp100_volt_sor_in_use(device, sor))
			continue;

		if (gp100_sor_pwm_write(device, sor, sor_period, 0, true))
			continue;
		if (gp100_sor_pwm_write(device, sor, 0, 0, false))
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
	u32 plm, min_uv, max_uv, duty, live_uv;
	bool bounds_ok;
	int period, boot_uv;

	mutex_lock(&volt->lock);

	period = gp100_volt_read_therm_pwm(device, GP100_THERM_VID0_PWM_PERIOD);
	if (!period && volt->psv.freq_hz)
		period = GP100_VOLT_XTAL4X_HZ / volt->psv.freq_hz;
	volt->period = max(period, 0);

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
	    (gp100_volt_live_limit(volt, 0, 0, &live_uv) || !live_uv)) {
		nvkm_warn(&base->subdev,
			  "VBIOS reliability VFE idx %u failed to evaluate; keeping volt ro\n",
			  volt->psv.rel_vfe_idx);
		bounds_ok = false;
	}

	/* A lost PLM read looks writable. Do not probe a fallback either. */
	plm = nvkm_rd32(device, GP100_THERM_VID0_PLM);
	if (period < 0 || boot_uv == -EIO || plm == ~0U)
		bounds_ok = false;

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
	if (volt->mode == GP100_VOLT_MODE_SOR_PWM &&
	    (volt->sor_active || volt->mux_uncertain)) {
		if (READ_ONCE(base->keep_on_fini))
			nvkm_warn(&base->subdev,
				  "preserving SOR%u PWM Vcore on fini after clock restore failure\n",
				  volt->sor_idx);
		else
			ret = gp100_volt_sor_restore_boot_locked(volt, base->max_uv);
		if (volt->sor_active)
			volt->mux_uncertain = true;
	}
	mutex_unlock(&volt->lock);

	return ret;
}

static u32
gp100_volt_round_uv(struct nvkm_volt *base, u32 req_uv)
{
	struct gp100_volt *volt = gp100_volt(base);
	u32 period, duty = 0;
	s64 uv;
	int ret;

	mutex_lock(&volt->lock);
	period = (volt->mode == GP100_VOLT_MODE_SOR_PWM)
		 ? volt->sor_period : volt->period;
	if (!volt->writable || !period || volt->psv.scale_uv <= 0) {
		mutex_unlock(&volt->lock);
		return req_uv;
	}

	ret = gp100_volt_calc_duty(&volt->psv, period, base->min_uv,
				   base->max_uv, req_uv, &duty);
	if (ret) {
		mutex_unlock(&volt->lock);
		return req_uv;
	}

	uv = volt->psv.base_uv +
	     div_s64((s64)duty * volt->psv.scale_uv, period);
	mutex_unlock(&volt->lock);

	return (uv > 0 && uv <= U32_MAX) ? (u32)uv : req_uv;
}

static const struct nvkm_volt_func
gp100_volt_func = {
	.oneinit = gp100_volt_oneinit,
	.fini = gp100_volt_fini,
	.volt_get = gp100_volt_get,
	.volt_set = gp100_volt_set,
	.can_set = gp100_volt_can_set,
	.floor_uv = gp100_volt_floor_uv,
	.max_uv_get = gp100_volt_max_uv_get,
	.round_uv = gp100_volt_round_uv,
	.set_id = gp100_volt_set_id,
};

/* Only a running clock needs a curve check at the point of the drop. */
int
gp100_volt_drop_uv(struct nvkm_volt *base, u32 uv, u32 gpc_khz)
{
	int prev;

	if (!base || base->func != &gp100_volt_func || !gpc_khz ||
	    !base->min_uv || uv < base->min_uv || uv > base->max_uv)
		return -EINVAL;

	prev = gp100_volt_get(base);
	if (prev <= 0)
		return prev ?: -EIO;
	if (uv >= (u32)prev)
		return 0;
	return gp100_volt_program(base, uv, gpc_khz);
}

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
