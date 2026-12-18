#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Host tests for the GP10x sustained-boost cap and graduated thermal control."""

import argparse
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]


def extract_func(path, signature):
    lines = path.read_text().splitlines(keepends=True)
    matches = [i for i, l in enumerate(lines) if l.startswith(signature)]
    assert len(matches) == 1, f"expected 1 match for {signature!r} in {path}, got {len(matches)}"
    s = matches[0]
    if s > 0 and (lines[s - 1].startswith("static ") or lines[s - 1] in ("void\n", "int\n", "u32\n")):
        s -= 1
    e = next(i for i in range(s + 1, len(lines)) if lines[i] == "}\n")
    return "".join(lines[s:e + 1])


def mutate(code, name):
    if name == "react-only-at-limit":
        old = "\tint soft_c = clk->therm_target_c;"
        new = "\tint soft_c = clk->therm_throttle_c;"
    elif name == "target-as-limit":
        old = "policy_c + 2 * hyst"
        new = "policy_c"
    elif name == "ignore-sensor-limit":
        old = "min(limit, policy_c + 2 * hyst)"
        new = "policy_c + 2 * hyst"
    elif name == "drop-recovery":
        old = "\t\tclk->therm_cap_khz = min(clk->hw_max_khz,\n\t\t\t\t\t clk->therm_cap_khz + GP100_THERM_STEP_KHZ);"
        new = "\t\t/* mutated: no recovery */"
    elif name == "sustained-at-base":
        old = "\t\tcap = clk->base.boost_khz;"
        new = "\t\t/* mutated: rated boost ignored */"
    elif name == "step-while-idle":
        old = "\t\tif (clk->want_khz <= floor_khz || clk->want_khz < clk->cur_khz)\n\t\t\treturn;"
        new = "\t\t/* mutated: steps while idle */"
    elif name == "busy-by-achieved-clock":
        old = "\t\tif (clk->want_khz <= floor_khz || clk->want_khz < clk->cur_khz)\n\t\t\treturn;"
        new = ("\t\tref_khz = clk->therm_cap_khz;\n"
               "\t\tif (clk->cur_khz && clk->cur_khz + GP100_THERM_STEP_KHZ < ref_khz)\n\t\t\treturn;")
    elif name == "step-from-cap":
        old = "\t\tif (clk->cur_khz && clk->cur_khz < ref_khz)\n\t\t\tref_khz = clk->cur_khz;"
        new = "\t\t/* mutated: step from the cap */"
    elif name == "drop-rate-limit":
        old = "\tif (clk->therm_last_tick &&\n\t    ktime_ms_delta(now, clk->therm_last_tick) < GP100_GUARD_POLL_MS)\n\t\treturn;"
        new = "\t/* mutated: no rate limit */"
    elif name == "critical-at-boost":
        old = "\tu32 cap = (clk->base_gpc_khz >= GP100_GPC2CLK_MIN_KHZ)\n\t\t  ? clk->base_gpc_khz\n\t\t  : clk->sppll0_khz;\n\n\tif (clk->hw_max_khz)"
        new = ("\tu32 cap = (clk->base_gpc_khz >= GP100_GPC2CLK_MIN_KHZ)\n\t\t  ? clk->base_gpc_khz\n\t\t  : clk->sppll0_khz;\n\n"
               "\tif (clk->base.boost_khz > cap)\n\t\tcap = clk->base.boost_khz;\n\tif (clk->hw_max_khz)")
    elif name == "replan-every-poll":
        old = "\tif (up_khz == clk->pin_up_khz && temp_c == clk->pin_up_temp_c &&"
        new = "\tif (0 && up_khz == clk->pin_up_khz && temp_c == clk->pin_up_temp_c &&"
    elif name == "no-failure-retry":
        old = "\t    (!clk->pin_up_failed ||\n\t     ktime_ms_delta(now, clk->pin_up_tick) < GP100_GUARD_POLL_MS))"
        new = "\t    1)"
    elif name == "skip-pin-stepdown":
        old = "plan.safe_stepdown && plan.khz < cur_khz"
        new = "false"
    elif name == "cache-pin-stepdown":
        old = "clk->pin_up_failed = true;"
        new = "clk->pin_up_failed = !plan.safe_stepdown;"
    elif name == "raise-before-fan-check":
        old = "raise_uv && !cooling_fault"
        new = "raise_uv"
    elif name == "reuse-previous-pin":
        old = "clk->want_khz = req_khz;\n\tclk->pin_up_khz = 0;"
        new = "clk->want_khz = req_khz;"
    elif name == "skip-late-fan-check":
        old = "cooling_fault ||\n\t     gp100_clk_therm_fault(device->therm, plan->temp_c, clk->therm_throttle_c)"
        new = "cooling_fault"
    elif name == "drop-volt-key":
        old = "\t    max_uv == clk->pin_up_max_uv &&"
        new = "\t    1 &&"
    elif name == "ignore-fan-failure":
        old = " || nvkm_therm_fan_degraded(therm, temp)"
        new = ""
    elif name == "forget-thermal-fault":
        old = "need_stepdown = force_stepdown;"
        new = old + "\n\tforce_stepdown = false;"
    elif name == "skip-pwm-check":
        old = "return lower;"
        new = "return req_uv;"
    elif name == "unsafe-pwm-step":
        old = "ceiling >= khz)"
        new = "ceiling <= khz)"
    elif name == "ignore-pwm-error":
        old = "!nvbios_vfe_gpc_max_khz(device->bios, lower, temp, &ceiling) && ceiling >= khz"
        new = "(nvbios_vfe_gpc_max_khz(device->bios, lower, temp, &ceiling) || ceiling >= khz)"
    elif name == "ignore-pwm-limit":
        old = "if (volt_rw)\n\t\tplan->max_uv = max_uv;"
        new = "if (volt_rw)\n\t\tplan->max_uv = 0;"
    elif name == "round-pwm-twice":
        old = "*max_uv = gp100_volt_limit_uv(&volt->base, temp);"
        new = "*max_uv = gp100_volt_max_uv_get(&volt->base, temp);"
    elif name == "wrong-pwm-divider":
        old = "? volt->sor_period : volt->period"
        new = "? volt->period : volt->sor_period"
    elif name == "ignore-writable-loss":
        old = "clk->cur_khz > gp100_clk_lowest_opp_khz(clk->sppll0_khz)"
        new = "false"
    elif name == "ignore-read-only-change":
        old = "plan->read_only_uv && cur_uv != plan->read_only_uv"
        new = "false"
    elif name == "ignore-read-only-limit":
        old = "if (!valid || plan->khz > ceiling)"
        new = "if (!valid)"
    elif name == "forget-live-curve-fault":
        old = "force_stepdown = true;"
        new = "force_stepdown = false;"
    elif name == "forget-voltage-fault":
        old = "force_stepdown = cur_uv <= 0 || (max_uv && max_uv < min_uv);"
        new = "force_stepdown = max_uv && max_uv < min_uv;"
    elif name == "ignore-planner-voltage":
        old = "mode == GP100_PLAN_PARK || cur_uv <= 0 ||"
        new = "mode == GP100_PLAN_PARK ||"
    elif name == "write-on-volt-error":
        old = "if (plan->need_volt && cur_uv <= 0) {"
        new = old + "\n\t\tnvkm_volt_set_uv(device->volt, plan->req_uv, 1);"
    elif name == "skip-stepdown-on-volt-error":
        old = "plan->src != GP100_SRC_SPPLL0 || plan->khz > clk->cur_khz"
        new = "true"
    elif name == "strand-after-raise":
        old = "clk->cur_khz <= gp100_clk_lowest_opp_khz(clk->sppll0_khz) ||"
        new = "true ||"
    elif name == "ignore-raise-error":
        old = "if (ret || verified_khz < plan->khz)"
        new = "if (verified_khz < plan->khz)"
    elif name == "rewrite-after-raise":
        old = "plan->need_volt = false;"
        new = "plan->need_volt = true;"
    elif name == "raise-on-volt-error":
        old = "plan->src != GP100_SRC_SPPLL0 || plan->khz > clk->cur_khz"
        new = "plan->src != GP100_SRC_SPPLL0"
    elif name == "relax-on-dropout":
        old = "clk->pwr_cap_khz = min(clk->pwr_cap_khz, sustained);"
        new = "clk->pwr_cap_khz = sustained;"
    elif name == "idle-loses-clamp":
        old = "if (clk->pwr_cap_khz < sustained)"
        new = "if (false)"
    elif name == "discard-probe":
        old = "gp100_clk_update_power_cap_locked(clk, GP100_POWER_INIT);"
        new = old + "\n\tclk->pwr_cap_khz = clk->hw_max_khz;"
    elif name == "critical-skips-step":
        old = "min(clk->pwr_cap_khz, base_cap)"
        new = "base_cap"
    elif name == "repeat-probe":
        old = "gp100_clk_update_power_cap_locked(clk, GP100_POWER_INIT);"
        new = old + "\n\t" + old
    elif name == "zero-as-headroom":
        old = "if (!uw) {"
        new = "if (false) {"
        code = code.replace("if (uw > 0) {", "if (uw >= 0) {", 1)
    elif name == "zero-loses-clamp":
        old = "min(sustained, clk->pwr_cap_khz)"
        new = "sustained"
    elif name == "zero-strands-cap":
        old = " || clk->pwr_cap_khz == sustained"
        new = ""
    elif name == "zero-disables-sensor":
        old = "if (!uw) {"
        new = old + "\n\t\t\tclk->pwr_sensor_ok = false;"
    elif name == "drop-floor":
        old = "\t\t\t\t     : floor_khz;"
        new = "\t\t\t\t     : 0;"
    else:
        raise ValueError(f"unknown mutation: {name}")
    assert old in code, f"{name}: mutation target missing"
    return code.replace(old, new, 1)


SOR_MOCKS = r"""
static u32 pwm_div, pwm_ctl, gpio_ctl, gpio_fault;
#define clamp_t(type, v, lo, hi) clamp((type)(v), lo, hi)
static bool reject_div, reject_duty, pending;
#define BIT(i) (1U << (i))
#define usleep_range(a, b) ((void)0)
#define udelay(us) ((void)0)

static void nvkm_wr32(struct nvkm_device *dev, u32 reg, u32 value)
{
	switch (reg) {
	case GP100_THERM_VID0_PWM_DUTY:
		if (!reject_therm)
			therm_duty = value;
		return;
	case GP100_GPIO_OUTPUT_CNTL(0):
		gpio_ctl = value;
		return;
	case GP100_GPIO_OUTPUT_TRIGGER:
		return;
	case GP100_GPCPLL_CFG:
		dev->pll_cfg = value;
		return;
	case GP100_GPCPLL_COEFF:
		dev->pll_coeff = value;
		return;
	case GP100_GPC_NAFLL_MUX:
		dev->mux = value;
		if (dev->stall_on_mux && !(value & GP100_GPC_NAFLL_MUX_NAFLL))
			dev->therm->zero_rpm = true;
		return;
	case GP100_TRIM_GPC_NAFLL_SEL:
		dev->sel = value;
		if (value & GP100_TRIM_GPC_NAFLL_SEL_EN)
			dev->selections++;
		return;
	}
	if (reg == GP100_PDISP_SOR_PWM_DIV(0)) {
		if (!reject_div)
			pwm_div = value;
	} else {
		assert(reg == GP100_PDISP_SOR_PWM_CTL(0));
		if (!reject_duty)
			pwm_ctl = pending ? value : value & ~GP100_PDISP_SOR_PWM_SETTING_NEW;
	}
}

static u32 nvkm_rd32(struct nvkm_device *dev, u32 reg)
{
	switch (reg) {
	case GP100_THERM_VID0_PWM_PERIOD:
		return therm_period;
	case GP100_THERM_VID0_PWM_DUTY:
		return lost_therm ? ~0U : therm_duty;
	case GP100_GPIO_OUTPUT_CNTL(0):
		return gpio_fault ? gpio_fault : gpio_ctl;
	case GP100_GPCPLL_CFG:
		if (dev->pll_cfg & GP100_PLL_CFG_ENABLE) {
			if (dev->therm && dev->therm->stall_on_lock)
				dev->therm->zero_rpm = true;
			return dev->pll_cfg | GP100_PLL_CFG_LOCK;
		}
		return dev->pll_cfg;
	case GP100_GPCPLL_COEFF:
		return dev->pll_coeff;
	case GP100_GPC_NAFLL_MUX:
		return dev->mux;
	case GP100_TRIM_GPC_NAFLL_SEL:
		return dev->sel;
	}
	if (reg == GP100_PDISP_SOR_PWM_DIV(0))
		return pwm_div;
	assert(reg == GP100_PDISP_SOR_PWM_CTL(0));
	return pwm_ctl;
}
"""


HARNESS_HEAD = r"""
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <limits.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef uint8_t u8;
typedef uint32_t u32;
typedef int32_t s32;
typedef int64_t s64;

#define min(a, b) ((a) < (b) ? (a) : (b))
#define HZ 100
#define DEFINE_RATELIMIT_STATE(n, i, b) int n = 0
#define __ratelimit(s) ((void)(s), 0)
#define nvkm_info(s, ...) ((void)(s))
#define GP100_GPC2CLK_MIN_KHZ 400000
#define GP100_THERM_STEP_KHZ 50000U
#define GP100_GUARD_POLL_MS 1000

/* Fake monotonic clock: each ktime_get() advances it by fake_step_ms. */
typedef s64 ktime_t;
static ktime_t fake_now_ms = 1;
static s64 fake_step_ms = 1000;
static ktime_t ktime_get(void) { fake_now_ms += fake_step_ms; return fake_now_ms; }
static s64 ktime_ms_delta(ktime_t a, ktime_t b) { return a - b; }

struct thrs { int temp; int hysteresis; };
struct nvkm_therm {
	bool degraded, zero_rpm, stall_on_sync, stall_on_lock;
	int temp, spin_temp, reads, hot_read;
	struct { struct thrs thrs_down_clock, thrs_critical; } bios_sensor;
};
static bool nvkm_therm_fan_degraded(struct nvkm_therm *t, int temp)
{
	assert(temp >= 0);
	return t->degraded || (t->zero_rpm && temp >= t->spin_temp);
}
typedef uint64_t u64;
#define GP100_PWR_STEP_KHZ 100000U
#define GP100_PWR_SENSORLESS_BOOST_MS 30000U
#define GP100_PWR_MAX_TICK_MS 5000U
#define min_t(t, a, b) min((t)(a), (t)(b))
#define nvkm_warn nvkm_info
#define nvkm_debug nvkm_info
#define ktime_add_ms(t, ms) ((t) + (ms))
#define div_u64(x, d) ((x) / (d))
#define list_empty(head) (!*(head))
enum gp100_power_poll { GP100_POWER_REQUEST, GP100_POWER_GUARD, GP100_POWER_INIT };
struct nvkm_iccsense {
	bool data_valid, rails;
	u32 power_w_max, power_w_crit;
	int reading, reads;
};
static int nvkm_iccsense_read_all(struct nvkm_iccsense *icc)
{
	icc->reads++;
	return icc->reading;
}
struct nvkm_bios { u32 ceiling, threshold_uv, fail_uv, low_ceiling, warm_ceiling, hot_ceiling; };
struct nvkm_subdev { struct nvkm_device *device; };
struct nvkm_volt {
	struct nvkm_subdev subdev;
	u32 max_uv;
	int uv, writes, reads, raise_error, readback, fail_read;
	u32 min_uv;
	int drop_error, drop_count;
	u32 drop_limit;
	int sync_uv;
	bool recover, read_only;
	const struct nvkm_volt_func *func;
	struct nvkm_therm *trip_on_raise, *stall_on_read;
};
struct nvkm_volt_func { u32 (*floor_uv)(struct nvkm_volt *, u32); };
struct nvbios_volt_psv {
	s32 base_uv, scale_uv;
	u8 rel_vfe_idx;
	u32 settle_us;
};
struct gp100_volt {
	struct nvkm_volt base;
	struct nvbios_volt_psv psv;
	u32 mode, period, sor_period;
	u32 boot_uv, sor_duty;
	u8 sor_idx, gpio_line;
	u32 boot_gpio_cntl;
	bool sor_active, mux_uncertain, sor_uncertain;
	int after_ramp_uv, ramp_error;
	bool writable;
};
#define gp100_volt(v) ((struct gp100_volt *)(v))
#define GP100_VOLT_MODE_THERM_PWM 1
#define GP100_VOLT_MODE_SOR_PWM 2
#define div_s64(x, d) ((x) / (d))
struct nvkm_device {
	u32 pll_cfg, pll_coeff, mux, sel, selections;
	bool stall_on_mux;
	struct nvkm_iccsense *iccsense;
	struct nvkm_bios *bios;
	struct nvkm_pmu *pmu;
	struct nvkm_therm *therm;
	struct nvkm_volt *volt;
};
static u32 nvkm_pmu_nafll_snap_khz(struct nvkm_pmu *pmu, u32 khz)
{
	(void)pmu;
	(void)khz;
	return 0;
}
#define U32_MAX (~0U)
#define GP100_THERM_DEFAULT_THROTTLE_C 95

static int fake_policy_c;
static int gp100_bios_therm_policy_rated_c(struct nvkm_bios *bios)
{
	(void)bios;
	return fake_policy_c;
}

enum gp100_clk_src_mode {
	GP100_SRC_NAFLL = 0,
	GP100_SRC_SPPLL0,
	GP100_SRC_GPCPLL,
	GP100_SRC_PMU_NAFLL,
	GP100_SRC_UNKNOWN,
};

struct nvkm_clk { struct nvkm_subdev subdev; u32 base_khz; u32 boost_khz; };
struct gp100_clk {
	struct nvkm_clk base;
	bool lost, pinned;
	u32 boot_gpc_mux, boot_nafll_sel, boot_gpcpll_cfg, boot_gpcpll_coeff;
	u32 sppll0_khz;
	u32 hw_max_khz;
	u32 base_gpc_khz;
	enum gp100_clk_src_mode cur_src;
	u32 cur_khz, cur_ddiv, cur_gpcpll_coeff, boot_uv, boot_gpc_khz;
	int therm_target_c;
	int therm_throttle_c;
	int therm_hyst_c;
	u32 therm_cap_khz;
	ktime_t therm_last_tick;
	ktime_t pwr_last_tick;
	u32 pwr_cap_khz, boost_accum_ms, pwr_limit_mw, pwr_crit_mw;
	bool pwr_sensor_ok, pwr_sustained_capped;
	u32 want_khz;
	bool staged_valid;
	u32 staged_req_khz;
	u32 pin_up_khz;
	int pin_up_temp_c;
	u32 pin_up_max_uv;
	ktime_t pin_up_tick;
	bool pin_up_failed;
	u32 boot_drop_from_uv;
	bool boot_sync_pending, block_sync;
	bool gpc_writable, boot_saved, reclocked, gpcpll_valid, gpcpll_dirty;
	struct { struct { u32 max_freq; } vco1; } gpcpll;
	bool pmu_nafll, nafll_dirty;
};

static u32 gp100_clk_therm_recover_khz(struct gp100_clk *clk, u32 next_cap,
				       int temp_c)
{
	(void)clk;
	(void)temp_c;
	return next_cap;
}

static void gp100_clk_update_nafll_therm_cap_locked(struct gp100_clk *clk,
						    int temp_c, u32 floor_khz)
{
	(void)clk;
	(void)temp_c;
	(void)floor_khz;
}
"""

GUARD_MOCKS = r"""
#define gp100_clk(base) ((struct gp100_clk *)(base))
#define mutex_lock(lock) ((void)0)
#define mutex_unlock(lock) ((void)0)
#define gp100_clk_device_lost(base) (gp100_clk(base)->lost)
#define gp100_clk_is_pinned(base) (gp100_clk(base)->pinned)
static int nvkm_therm_temp_get(struct nvkm_therm *t)
{
	/* Restore cooling between the guard and planner observations. */
	if (t->reads++) {
		t->degraded = false;
		t->temp = t->hot_read && t->reads >= t->hot_read ? 55 : 54;
	}
	return t->temp;
}
static int nvkm_volt_get(struct nvkm_volt *v)
{
	if (v->stall_on_read)
		v->stall_on_read->zero_rpm = true;
	if (v->reads++ && v->recover)
		v->uv = 1000000;
	return v->reads == v->fail_read ? -EIO : v->uv;
}
static u32 therm_period, therm_duty;
static bool reject_therm, lost_therm;

static void set_native_uv(int uv)
{
	/* One microvolt per count for the native-to-SOR handback tests. */
	therm_period = uv > 0 ? 600000 : 0;
	therm_duty = uv > 0 ? uv - 400000 : 0;
}
static int gp100_volt_sor_ramp_locked(struct gp100_volt *v, u32 duty)
{
	if (v->ramp_error)
		return v->ramp_error;
	v->sor_duty = duty;
	set_native_uv(v->after_ramp_uv);
	return 0;
}
static u32 fake_rel_uv;
static int nvbios_vfe_rel_max_uv(struct nvkm_bios *b, u8 idx, int temp, u32 *uv)
{
	assert(b && idx == 1 && temp == 54);
	*uv = fake_rel_uv;
	return *uv ? 0 : -EIO;
}
#define DIV_ROUND_UP_ULL(n, d) (((n) + (d) - 1) / (d))
#define clamp(v, lo, hi) min(max(v, lo), hi)
#define nvkm_volt_can_set(v) (!(v)->read_only)
#define nvkm_volt_max_uv(v, temp) ((temp) >= 54 && (v)->max_uv ? (v)->max_uv : 1000000U)
#define max(a, b) ((a) > (b) ? (a) : (b))
static int nvbios_vfe_gpc_max_khz(struct nvkm_bios *b, u32 uv, int temp, u32 *out)
{
	u32 low = temp >= 54 && b->warm_ceiling ? b->warm_ceiling : b->low_ceiling;

	if (temp >= 55 && b->hot_ceiling)
		low = b->hot_ceiling;
	if (uv == b->fail_uv)
		return -EIO;
	*out = uv >= (b->threshold_uv ?: 1000000U) ? b->ceiling : (low ?: 1);
	return 0;
}
#define gp100_pll_calc_mnp(pll, khz, m, n, p) (*(m) = 1, *(n) = 1, *(p) = 1, (khz))
#define WRITE_ONCE(x,v) ((x) = (v))
#define READ_ONCE(x) (x)
#define gp100_clk_slaves_synced(c,k) (!(c)->block_sync)
static bool gp100_clk_sync_slaves_locked(struct gp100_clk *c, u32 khz)
{
	struct nvkm_therm *t = c->base.subdev.device->therm;
	struct nvkm_volt *v = c->base.subdev.device->volt;

	if (v && v->sync_uv) {
		v->uv = v->sync_uv;
		v->sync_uv = 0;
	}
	if (t && t->stall_on_sync && (khz < c->cur_khz || c->block_sync))
		t->zero_rpm = true;
	return !c->block_sync;
}
static int gp100_clk_restore_boot_locked(struct gp100_clk *c)
{
	c->cur_src = GP100_SRC_NAFLL;
	c->cur_khz = c->boot_gpc_khz;
	c->reclocked = false;
	return 0;
}
#define gp100_gpcpll_recover_locked(c) ((void)0)
#define gp100_clk_park_sppll0_locked(c,d) (0)
#define nvkm_error nvkm_info
#define gp100_clk_apply_pmu_nafll_locked(c,p) (-ENODEV)
#define nvkm_pmu_nafll_ready(p) false
#define nvkm_pmu_nafll_set_khz(p,k) (-ENODEV)

static int nvkm_volt_set_uv(struct nvkm_volt *v, u32 uv, int direction)
{
	v->writes++;
	if (direction == 1) {
		if (v->trip_on_raise)
			v->trip_on_raise->degraded = true;
		v->uv = v->readback;
		return v->raise_error;
	}
	if (v->uv <= 0)
		return -EIO;
	assert(direction == -1);
	if (v->drop_count) {
		v->drop_count--;
		/* A second refusal leaves no step at the boot floor. */
		v->max_uv = v->max_uv ? v->min_uv : v->drop_limit;
		return v->drop_error;
	}
	v->uv = uv;
	return 0;
}
static int gp100_volt_drop_uv(struct nvkm_volt *v, u32 uv, u32 khz)
{
	assert(khz);
	return nvkm_volt_set_uv(v, uv, -1);
}
"""

HARNESS_TESTS = r"""
/* GTX 1080 (GP104, VBIOS 86.04.60.00.73) values: GPC2CLK kHz. */
#define SPPLL0   1620000U
#define BASE     3214000U
#define BOOST    3467000U
#define HWMAX    3492000U
/* devfreq operating points: top 1721.25 MHz core, ~38 MHz apart. */
#define TOP_OPP  3442500U
#define OPP_STEP 75938U

static struct gp100_clk mk(void)
{
	struct gp100_clk c = {0};

	c.sppll0_khz = SPPLL0;
	c.hw_max_khz = HWMAX;
	c.base_gpc_khz = BASE;
	c.base.base_khz = BASE;
	c.base.boost_khz = BOOST;
	c.cur_khz = TOP_OPP;
	c.want_khz = TOP_OPP;
	c.therm_target_c = 83;
	c.therm_throttle_c = 89;
	c.therm_hyst_c = 3;
	return c;
}

static void test_guard_fault_recovery(void)
{
	struct nvkm_therm samples[] = {
		{ .temp = -ENODEV },
		{ .temp = 55, .zero_rpm = true, .spin_temp = 55 },
		{ .temp = 48, .degraded = true },
		{ .temp = 54, .zero_rpm = true, .spin_temp = 55 }, /* ordinary power cap only */
	};
	struct nvkm_bios bios = { .ceiling = HWMAX };
	struct nvkm_volt v = { .uv = 1000000, .min_uv = 700000 };
	struct nvkm_device dev = { .bios = &bios, .volt = &v };

	for (int i = 0; i < 4; i++) {
		struct gp100_clk c = mk();

		dev.therm = &samples[i];
		c.base.subdev.device = &dev;
		c.gpc_writable = c.boot_saved = c.reclocked = c.gpcpll_valid = true;
		c.gpcpll.vco1.max_freq = HWMAX;
		if (i == 3)
			c.pwr_cap_khz = BASE;
		gp100_clk_enforce_guard(&c.base);
		assert(c.cur_khz == (i == 3 ? BASE : gp100_clk_lowest_opp_khz(SPPLL0)));
	}
}

static void test_fan_fault_voltage_loss(void)
{
	const int readings[] = { -EIO, 0, 1000000 };

	for (unsigned int i = 0; i < sizeof(readings) / sizeof(readings[0]); i++) {
		struct gp100_clk c = mk();
		struct nvkm_therm t = { .temp = 55, .degraded = true };
		struct nvkm_volt v = { .uv = readings[i] };
		struct nvkm_device dev = { .therm = &t, .volt = &v };
		struct gp100_clk_plan up = {
			.src = GP100_SRC_SPPLL0, .khz = SPPLL0, .need_volt = true,
			.req_uv = 750000,
		};

		c.base.subdev.device = &dev;
		c.gpc_writable = c.boot_saved = c.reclocked = true;
		c.cur_src = GP100_SRC_GPCPLL;
		c.boot_uv = 750000;
		c.boot_gpc_khz = 1215000;
		gp100_clk_enforce_guard(&c.base);
		assert(c.cur_src == GP100_SRC_SPPLL0);
		assert(c.cur_khz == gp100_clk_lowest_opp_khz(SPPLL0));
		if (readings[i] > 0) {
			assert(v.writes == 1 && v.uv == (int)c.boot_uv);
			continue;
		}
		assert(!v.writes);
		assert(gp100_clk_apply_plan_locked(&c, &up, GP100_APPLY_AUTO) == -EIO);
		assert(!v.writes && c.cur_khz == gp100_clk_lowest_opp_khz(SPPLL0));
	}
}

static void test_pwm_limit(void)
{
	struct nvkm_bios b = {};
	struct nvkm_therm t = { .temp = 54 };
	struct nvkm_device dev = { .therm = &t, .bios = &b };
	struct gp100_volt v = {
		.base = { .subdev.device = &dev, .min_uv = 700000, .max_uv = 950000 },
		.psv = { .base_uv = 400000, .scale_uv = 600000, .rel_vfe_idx = 1 },
		.mode = GP100_VOLT_MODE_THERM_PWM, .period = 61, .sor_period = 30,
		.writable = true,
	};
	u32 planned, duty, limit;

	fake_rel_uv = 930000;
	/* 53 counts fit the limit, but the planner reports only whole uV. */
	planned = gp100_volt_max_uv_get(&v.base, 54);
	assert(planned == 400000 + 53 * 600000 / 61);
	assert(!gp100_volt_live_limit(&v, planned, 0, &limit));
	assert(!gp100_volt_calc_duty(&v.psv, v.period, v.base.min_uv,
				     limit, planned, &duty));
	assert(duty == 53);

	/* A true ceiling at the truncated value must still reject count 53. */
	fake_rel_uv = planned;
	assert(!gp100_volt_live_limit(&v, planned, 0, &limit));
	assert(!gp100_volt_calc_duty(&v.psv, v.period, v.base.min_uv,
				     limit, planned, &duty));
	assert(duty == 52);
	/* The lower count cannot satisfy the original clock request. */
	assert(gp100_volt_target_duty(&v, v.period, fake_rel_uv, planned, &duty) == -ERANGE);
	assert(!gp100_volt_target_duty(&v, v.period, fake_rel_uv + 1, planned, &duty));
	assert(duty == 53);

	v.mode = GP100_VOLT_MODE_SOR_PWM;
	fake_rel_uv = 960000;
	planned = gp100_volt_max_uv_get(&v.base, 54);
	assert(planned == 940000);
	assert(!gp100_volt_live_limit(&v, planned, 0, &limit));
	assert(!gp100_volt_calc_duty(&v.psv, v.sor_period, v.base.min_uv,
				     limit, planned, &duty));
	assert(duty == 27);
	assert(gp100_volt_target_duty(&v, v.sor_period, planned - 1, planned, &duty) == -ERANGE);
	assert(!gp100_volt_target_duty(&v, v.sor_period, planned, planned, &duty));
	assert(duty == 27);
	/* The last temperature read can lower only the frequency limit. */
	b.low_ceiling = SPPLL0;
	b.warm_ceiling = SPPLL0 - 1000;
	assert(gp100_volt_live_limit(&v, planned, SPPLL0, &limit) == -ERANGE);
	assert(!gp100_volt_live_limit(&v, planned, b.warm_ceiling, &limit));
	assert(limit == v.base.max_uv);
	b.fail_uv = planned;
	assert(gp100_volt_live_limit(&v, planned, SPPLL0, &limit) == -EIO);
	b.fail_uv = 0;
	t.reads = 0;
	t.temp = -EIO;
	assert(gp100_volt_live_limit(&v, planned, SPPLL0, &limit) == -EIO);
	fake_rel_uv = 0;
	assert(!gp100_volt_live_limit(&v, planned, 0, &limit) && !limit);
}

static void test_native_pwm_reads(void)
{
	struct nvkm_device dev = {};
	struct gp100_volt v = {
		.base = { .subdev.device = &dev, .min_uv = 700000, .max_uv = 1000000 },
		.psv = { .base_uv = 400000, .scale_uv = 600000, .rel_vfe_idx = 0xff },
		.period = 30, .mode = GP100_VOLT_MODE_THERM_PWM, .writable = true,
	};

	therm_period = ~0U;
	therm_duty = 18;
	assert(gp100_volt_get(&v.base) == -EIO);
	assert(gp100_volt_program(&v.base, 900000, 0) == -EIO);
	assert(therm_duty == 18);
	lost_therm = true;
	assert(gp100_volt_get(&v.base) == -EIO);
	therm_period = v.period;
	assert(gp100_volt_get(&v.base) == -EIO);
	assert(gp100_volt_program(&v.base, 900000, 0) == -EIO);
	lost_therm = false;

	/* The trigger bit by itself is valid. A rejected duty is not. */
	assert(gp100_volt_get(&v.base) == 900000);
	reject_therm = true;
	assert(gp100_volt_program(&v.base, 800000, 0) == -EIO);
	reject_therm = false;
	assert(!gp100_volt_program(&v.base, 800000, 0));
	assert(gp100_volt_get(&v.base) == 800000);
}

static void test_voltage_mux(void)
{
	struct nvkm_device dev = {};
	struct gp100_volt v = {
		.base = { .subdev.device = &dev, .min_uv = 700000 },
		.psv = { .base_uv = 400000, .scale_uv = 600000 },
		.boot_gpio_cntl = GP100_GPIO_OUTPUT_CNTL_OUT_EN | GP100_GPIO_SEL_VID_PWM,
		.sor_period = 30, .boot_uv = 760000,
	};
	u32 sor = GP100_GPIO_OUTPUT_CNTL_OUT_EN | GP100_GPIO_SEL_SOR_PWM(0);
	u32 faults[] = { ~0U, sor ^ GP100_GPIO_OUTPUT_CNTL_OUT_EN,
			 sor | GP100_GPIO_OUTPUT_CNTL_INV, sor + 1 };

	/* The GPIO write landed. Never shut off the live PWM on read failure. */
	set_native_uv(v.boot_uv);
	pwm_div = pwm_ctl = 0;
	gpio_fault = ~0U;
	assert(gp100_volt_set_sor_locked(&v, 900000, 950000) == -EIO);
	assert(gpio_ctl == sor && pwm_div == 30 && v.mux_uncertain);
	for (unsigned int i = 0; i < sizeof(faults) / sizeof(faults[0]); i++) {
		gpio_fault = faults[i];
		assert(gp100_volt_get(&v.base) == -EIO);
		assert(gp100_volt_set_sor_locked(&v, 900000, 950000) == -EIO);
		assert(gp100_volt_sor_restore_boot_locked(&v, 950000) == -EIO);
		assert(pwm_div == 30 && gpio_ctl == sor && v.mux_uncertain);
	}

	gpio_fault = 0;
	assert(gp100_volt_get(&v.base) == 760000 && v.sor_active);
	assert(!v.mux_uncertain && !v.sor_uncertain);

	/* The reverse write landed too, despite a stale SOR selection. */
	gpio_fault = sor;
	assert(gp100_volt_sor_restore_boot_locked(&v, 950000) == -EIO);
	assert(gpio_ctl == v.boot_gpio_cntl && v.mux_uncertain);
	gpio_fault = 0;
	set_native_uv(750000);
	assert(gp100_volt_get(&v.base) == 750000 && !v.sor_active);
	assert(!v.mux_uncertain);
}

static void test_native_pwm_return(void)
{
	struct nvkm_device dev = {};
	struct gp100_volt v = {
		.base = { .subdev.device = &dev, .min_uv = 700000 },
		.psv = { .base_uv = 400000, .scale_uv = 600000 },
		.sor_period = 30, .sor_duty = 27, .boot_uv = 750000,
	};

	for (int i = -1; i <= 1; i++) {
		set_native_uv(i ? (int)v.boot_uv + i : -ENODEV);
		assert(gp100_volt_sor_prepare_boot_locked(&v, 940000) == -ERANGE);
		assert(v.sor_duty == 27);
	}

	/* The first SOR step covering 750 mV is 760 mV. */
	set_native_uv(v.boot_uv);
	assert(gp100_volt_sor_prepare_boot_locked(&v, 759999) == -ERANGE);
	assert(v.sor_duty == 27);
	v.ramp_error = -ETIMEDOUT;
	assert(gp100_volt_sor_prepare_boot_locked(&v, 760000) == -ETIMEDOUT);
	v.ramp_error = 0;
	v.after_ramp_uv = v.boot_uv - 1;
	assert(gp100_volt_sor_prepare_boot_locked(&v, 760000) == -ERANGE);
	assert(v.sor_duty == 18);

	v.sor_duty = 27;
	set_native_uv(v.boot_uv);
	v.after_ramp_uv = v.boot_uv;
	assert(!gp100_volt_sor_prepare_boot_locked(&v, 760000));
	assert(v.sor_duty == 18);
}

static void test_sor_pwm_completion(void)
{
	struct gp100_volt v = {
		.psv = { .base_uv = 400000, .scale_uv = 600000 },
		.sor_period = 40,
	};

	reject_div = true;
	assert(gp100_sor_pwm_write(NULL, 0, 40, 25, true) == -EIO);
	reject_div = false;
	reject_duty = true;
	pwm_ctl = 24;
	assert(gp100_sor_pwm_write(NULL, 0, 40, 25, true) == -EIO);
	reject_duty = false;
	assert(!gp100_sor_pwm_write(NULL, 0, 40, 25, true));
	assert(gp100_volt_read_sor_uv(&v) == 775000);

	/* A timed out update can complete after the next voltage read. */
	pending = true;
	assert(gp100_sor_pwm_write(NULL, 0, 40, 26, true) == -ETIMEDOUT);
	assert(gp100_volt_read_sor_uv(&v) == -EBUSY);
	pending = false;
	pwm_ctl &= ~GP100_PDISP_SOR_PWM_SETTING_NEW;
	assert(gp100_volt_read_sor_uv(&v) == 790000 && v.sor_duty == 26);
	pwm_div++;
	assert(gp100_volt_read_sor_uv(&v) == -EIO);
}

static void test_pwm_boundary(void)
{
	struct gp100_clk c = mk();
	struct nvkm_therm t = { .temp = 54 };
	const struct nvkm_volt_func func = { .floor_uv = gp100_volt_floor_uv };
	struct gp100_volt v = {
		.base = { .uv = 1000000, .min_uv = 700000, .func = &func },
		.mode = GP100_VOLT_MODE_SOR_PWM, .sor_period = 30, .period = 61,
		.psv = { .base_uv = 400000, .scale_uv = 600000 }, .writable = true,
	};
	struct nvkm_bios b = { .ceiling = HWMAX, .threshold_uv = 920000 };
	struct nvkm_device dev = { .therm = &t, .volt = &v.base, .bios = &b };
	struct gp100_clk_plan plan;

	c.base.subdev.device = &dev;
	c.gpc_writable = c.boot_saved = c.reclocked = c.gpcpll_valid = true;
	c.gpcpll.vco1.max_freq = HWMAX;
	c.cur_src = GP100_SRC_GPCPLL;
	c.boot_uv = 700000;
	assert(!gp100_clk_plan_gpc_locked(&c, TOP_OPP, GP100_PLAN_LIMIT, &plan));
	assert(plan.khz == TOP_OPP && plan.req_uv == 920000);

	b.threshold_uv++;
	assert(!gp100_clk_plan_gpc_locked(&c, TOP_OPP, GP100_PLAN_LIMIT, &plan));
	assert(plan.req_uv > 920000 && plan.req_uv <= 940000);
	/* The 20 mV PWM step rounds a successful raise up to 940 mV. */
	v.base.uv = 900000;
	v.base.readback = 940000;
	assert(!gp100_clk_apply_plan_locked(&c, &plan, GP100_APPLY_AUTO));
	assert(v.base.writes == 1 && v.base.uv == 940000);

	/* Keep lowering when an intermediate duty can cover the request. */
	v.base.uv = 900000;
	v.base.readback = 960000;
	assert(!gp100_clk_plan_gpc_locked(&c, TOP_OPP, GP100_PLAN_LIMIT, &plan));
	assert(!gp100_clk_apply_plan_locked(&c, &plan, GP100_APPLY_AUTO));
	assert(v.base.writes == 3 && v.base.uv == (int)plan.req_uv);
	b.threshold_uv--;
	assert(gp100_clk_refine_uv(&dev, TOP_OPP, 54, 700000, 922000) == 920000);
	b.threshold_uv++;
	assert(gp100_clk_refine_uv(&dev, TOP_OPP, 54, 700000, 922000) == 922000);
	b.threshold_uv--;
	b.fail_uv = 920000;
	assert(gp100_clk_refine_uv(&dev, TOP_OPP, 54, 700000, 922000) == 922000);
	b.fail_uv = 0;
	c.boot_uv = 920001;
	assert(!gp100_clk_plan_gpc_locked(&c, TOP_OPP, GP100_PLAN_LIMIT, &plan));
	assert(plan.req_uv == c.boot_uv);

	/* Switch to the independent THERM divider, then lose the controller. */
	v.mode = GP100_VOLT_MODE_THERM_PWM;
	assert(nvkm_volt_floor_uv(&v.base, 930000) == 400000 + 53 * 600000 / 61);
	assert(!nvkm_volt_floor_uv(&v.base, 399999));
	v.base.func = NULL;
	assert(!nvkm_volt_floor_uv(&v.base, 930000));
}

static void test_divider_voltage(void)
{
	struct gp100_clk c = mk();
	struct nvkm_therm t = { .temp = 54 };
	struct nvkm_volt v = { .uv = 750000, .min_uv = 700000, .readback = 875000 };
	struct nvkm_bios b = { .ceiling = HWMAX, .threshold_uv = 875000,
			       .low_ceiling = 1215000 };
	struct nvkm_device dev = { .therm = &t, .volt = &v, .bios = &b };
	struct gp100_clk_plan plan;

	c.base.subdev.device = &dev;
	c.gpc_writable = c.boot_saved = c.reclocked = true;
	c.cur_src = GP100_SRC_SPPLL0;
	c.cur_khz = gp100_clk_lowest_opp_khz(SPPLL0);
	c.cur_ddiv = 6;
	c.boot_uv = v.uv;
	c.boot_gpc_khz = b.low_ceiling;

	/* The undivided SPPLL0 clock can be faster than boot. */
	assert(!gp100_clk_plan_gpc_locked(&c, SPPLL0, GP100_PLAN_LIMIT, &plan));
	assert(plan.src == GP100_SRC_SPPLL0 && plan.khz == SPPLL0);
	assert(plan.req_uv >= b.threshold_uv && plan.req_uv <= (u32)v.readback);
	assert(!gp100_clk_apply_plan_locked(&c, &plan, GP100_APPLY_AUTO));
	assert(c.cur_khz == SPPLL0 && v.writes == 1 && v.uv == v.readback);

	/* A failed inverse lookup cannot authorize the same high divider. */
	b.fail_uv = c.boot_uv;
	assert(!gp100_clk_plan_gpc_locked(&c, SPPLL0, GP100_PLAN_LIMIT, &plan));
	assert(plan.safe_stepdown && plan.khz <= c.boot_gpc_khz);

	/* The boot rail covers a lower divider until the curve falls. */
	b.fail_uv = 0;
	assert(!gp100_clk_plan_gpc_locked(&c, 1080000, GP100_PLAN_LIMIT, &plan));
	assert(plan.khz == 1080000 && plan.req_uv == c.boot_uv);
	b.low_ceiling = 1079000;
	assert(!gp100_clk_plan_gpc_locked(&c, 1080000, GP100_PLAN_LIMIT, &plan));
	assert(plan.khz == 1080000 && plan.req_uv >= b.threshold_uv);
	assert(!gp100_clk_apply_plan_locked(&c, &plan, GP100_APPLY_AUTO));
	assert(c.cur_khz == 1080000 && v.writes == 1 && v.uv == v.readback);

	/* Read-only control still uses the measured rail. */
	v.read_only = true;
	assert(!gp100_clk_plan_gpc_locked(&c, SPPLL0, GP100_PLAN_LIMIT, &plan));
	assert(plan.khz == SPPLL0 && !plan.need_volt && plan.read_only_uv == (u32)v.uv);
}

static void test_temperature_change(void)
{
	for (int high = 0; high < 2; high++) {
		struct gp100_clk c = mk();
		struct nvkm_therm t = { .temp = 53 };
		struct nvkm_volt v = { .uv = high ? 1000000 : 750000, .min_uv = 700000 };
		struct nvkm_bios b = { .ceiling = HWMAX, .threshold_uv = 900000,
				       .low_ceiling = 1080000, .warm_ceiling = 1079000 };
		struct nvkm_device dev = { .therm = &t, .volt = &v, .bios = &b };
		struct gp100_clk_plan plan;

		c.base.subdev.device = &dev;
		c.gpc_writable = c.boot_saved = c.reclocked = true;
		c.cur_src = GP100_SRC_SPPLL0;
		c.cur_ddiv = high ? 0 : 6;
		c.cur_khz = high ? SPPLL0 : SPPLL0 / 4;
		c.boot_uv = 750000;
		c.boot_gpc_khz = 1215000;

		/* At 53 C this divider still fits at boot voltage. */
		assert(!gp100_clk_plan_gpc_locked(&c, 1080000, GP100_PLAN_LIMIT, &plan));
		assert(plan.khz == 1080000 && plan.req_uv == c.boot_uv);

		/* At 54 C the same rate needs at least 900 mV. */
		assert(!gp100_clk_apply_plan_locked(&c, &plan, GP100_APPLY_AUTO));
		if (high) {
			assert(c.cur_khz == 1080000 && v.writes == 1);
			assert(v.uv >= 900000 && v.uv < 1000000);
		} else {
			assert(plan.safe_stepdown && c.cur_khz == SPPLL0 / 4);
			assert(!v.writes);
		}
	}
}

static void test_cooling_before_drop(void)
{
	/* Zero RPM below the spin threshold is normal. */
	enum { STOPPED, LOST_RPM, SPIN, THROTTLE };

	for (int i = STOPPED; i <= THROTTLE; i++) {
		struct gp100_clk c = mk();
		struct nvkm_therm t = { .temp = 54, .spin_temp = 55 };
		struct nvkm_volt v = { .uv = 1000000, .min_uv = 700000 };
		struct nvkm_bios b = { .ceiling = HWMAX, .threshold_uv = 750000 };
		struct nvkm_device dev = { .therm = &t, .volt = &v, .bios = &b };
		struct gp100_clk_plan plan;

		c.base.subdev.device = &dev;
		c.gpc_writable = c.boot_saved = c.reclocked = true;
		c.cur_src = GP100_SRC_GPCPLL;
		c.cur_khz = TOP_OPP;
		c.boot_uv = 750000;
		c.boot_gpc_khz = 1215000;
		assert(!gp100_clk_plan_gpc_locked(&c, SPPLL0, GP100_PLAN_LIMIT, &plan));
		assert(plan.khz == SPPLL0 && plan.req_uv == c.boot_uv);

		/* Lose RPM at constant temperature, cross spin or hit throttle. */
		t.zero_rpm = i != THROTTLE;
		if (i == LOST_RPM)
			t.spin_temp = 54;
		if (i >= SPIN)
			t.hot_read = 2;
		if (i == THROTTLE)
			c.therm_throttle_c = 55;
		assert(!gp100_clk_apply_plan_locked(&c, &plan, GP100_APPLY_AUTO));
		assert(plan.khz == c.cur_khz);
		if (i == STOPPED) {
			assert(c.cur_khz == SPPLL0 && v.writes == 1 && v.uv == c.boot_uv);
		} else {
			assert(c.cur_khz == gp100_clk_lowest_opp_khz(SPPLL0));
			assert(plan.safe_stepdown && !plan.need_volt);
			assert(!v.writes && v.uv == 1000000);
		}
	}
}

static void test_boot_window(void)
{
	struct gp100_clk c = mk();
	struct nvkm_therm t = { .temp = 54 };
	struct nvkm_volt v = { .uv = 750000, .min_uv = 700000 };
	struct nvkm_bios b = { .ceiling = HWMAX, .threshold_uv = 900000,
			       .low_ceiling = 1215000 };
	struct nvkm_device dev = { .therm = &t, .volt = &v, .bios = &b };
	u32 actual;

	c.base.subdev.device = &dev;
	c.gpc_writable = c.boot_saved = c.reclocked = true;
	c.cur_src = GP100_SRC_SPPLL0;
	c.cur_khz = SPPLL0;
	c.boot_uv = v.uv;
	c.boot_gpc_khz = b.low_ceiling;

	/* A devfreq ceiling just below boot must select the divider. */
	assert(!gp100_clk_set_gpc_khz(&c.base, 1200000, &actual));
	assert(actual == 1080000 && c.cur_khz == actual);

	/* A manual P-state can still match the measured boot clock. */
	c.staged_req_khz = 1200000;
	c.staged_valid = c.pinned = true;
	assert(!gp100_clk_prog(&c.base));
	assert(c.cur_src == GP100_SRC_NAFLL && c.cur_khz == c.boot_gpc_khz);

	/* At the new ceiling the guard and the pin retry must agree. */
	c.want_khz = c.boot_gpc_khz;
	b.low_ceiling = 1200000;
	gp100_clk_enforce_guard(&c.base);
	assert(c.cur_src == GP100_SRC_SPPLL0 && c.cur_khz == 1080000);
	gp100_clk_enforce_guard(&c.base);
	assert(c.cur_khz == 1080000 && !v.writes);

	/* A cooler sample allows recovery at boot voltage. */
	b.low_ceiling = c.boot_gpc_khz;
	t.reads = 0;
	t.temp = 53;
	gp100_clk_enforce_guard(&c.base);
	assert(c.cur_khz == c.boot_gpc_khz && !v.writes);

	/* Warm between planning and the switch or the voltage drop. */
	for (int high = 0; high < 2; high++) {
		struct gp100_clk_plan plan;

		c.cur_src = GP100_SRC_SPPLL0;
		c.cur_ddiv = high ? 0 : 6;
		c.cur_khz = high ? SPPLL0 : SPPLL0 / 4;
		v.uv = high ? 1000000 : 750000;
		b.warm_ceiling = 1200000;
		t.reads = 0;
		t.temp = 53;
		assert(!gp100_clk_plan_gpc_locked(&c, c.boot_gpc_khz, GP100_PLAN_PSTATE, &plan));
		assert(plan.src == GP100_SRC_NAFLL);
		assert(!gp100_clk_apply_plan_locked(&c, &plan, GP100_APPLY_MANUAL));
		if (high)
			assert(c.cur_khz == c.boot_gpc_khz && v.uv == 1000000);
		else
			assert(plan.safe_stepdown && c.cur_khz == SPPLL0 / 4);
		assert(!v.writes);
	}
}

static void test_retained_voltage(void)
{
	for (int late = 0; late <= 1; late++) {
		for (int covered = 0; covered <= 1; covered++) {
			struct gp100_clk c = mk();
			struct nvkm_therm t = { .temp = 53 };
			struct nvkm_volt v = { .uv = covered ? 900000 : 850000, .min_uv = 700000 };
			struct nvkm_bios b = { .ceiling = HWMAX, .threshold_uv = 900000,
					       .low_ceiling = SPPLL0, .warm_ceiling = SPPLL0 - 1000 };
			struct nvkm_device dev = { .therm = &t, .volt = &v, .bios = &b };
			struct gp100_clk_plan plan;

			c.base.subdev.device = &dev;
			c.gpc_writable = c.boot_saved = c.reclocked = c.gpcpll_valid = true;
			c.gpcpll.vco1.max_freq = HWMAX;
			c.cur_src = GP100_SRC_GPCPLL;
			c.boot_gpc_khz = 1215000;
			c.boot_uv = 750000;

			assert(!gp100_clk_plan_gpc_locked(&c, SPPLL0, GP100_PLAN_LIMIT, &plan));
			assert(plan.khz == SPPLL0 && plan.req_uv == c.boot_uv);
			/* Warm before the drop or when retrying a refused duty. */
			if (late) {
				t.reads = 0;
				v.drop_error = -ERANGE;
				v.drop_count = 1;
				v.drop_limit = 1000000;
			}
			assert(!gp100_clk_apply_plan_locked(&c, &plan, GP100_APPLY_AUTO));
			assert(c.cur_khz == plan.khz && c.cur_khz == (covered ? SPPLL0 : 1080000));
			assert(v.uv == (covered ? 900000 : 750000));
			assert(v.writes == late + !covered);
		}
	}
}

static void test_second_drop_refusal(void)
{
	for (int late = 0; late <= 1; late++) {
		for (int covered = 0; covered <= 1; covered++) {
			struct gp100_clk c = mk();
			struct nvkm_therm t = { .temp = 53, .hot_read = 4 + late };
			struct nvkm_volt v = { .uv = 850000, .min_uv = 700000,
					       .drop_count = late, .drop_error = -ERANGE,
					       .drop_limit = 1000000 };
			struct nvkm_bios b = { .ceiling = HWMAX, .threshold_uv = 900000,
					       .low_ceiling = SPPLL0, .warm_ceiling = 1080000,
					       .hot_ceiling = covered ? 1080000 : 1079000 };
			struct nvkm_device dev = { .therm = &t, .volt = &v, .bios = &b };
			u32 actual;

			c.base.subdev.device = &dev;
			c.gpc_writable = c.boot_saved = c.reclocked = c.gpcpll_valid = true;
			c.gpcpll.vco1.max_freq = HWMAX;
			c.cur_src = GP100_SRC_GPCPLL;
			c.boot_gpc_khz = 1215000;
			c.boot_uv = 750000;

			/* The first rise forces a retry at 1080 MHz. The next
			 * can invalidate that rate before or inside the setter.
			 */
			assert(!gp100_clk_set_gpc_khz(&c.base, SPPLL0, &actual));
			assert(c.cur_khz == actual);
			assert(actual == (covered ? 1080000 : gp100_clk_lowest_opp_khz(SPPLL0)));
			assert(v.writes == (late || covered));
			assert(v.uv == (covered && !late ? c.boot_uv : 850000));
		}
	}
}

static void test_voltage_limit_change(void)
{
	static const struct {
		int error, count;
		u32 limit, expected_khz;
		int writes, expected_uv;
		bool moving_curve;
	} cases[] = {
		/* Limit falls on the pre-drop temperature sample. */
		{ 0, 0, 880000, 1080000, 1, 750000, false },
		/* Both curves move. The old request still fits the new limit. */
		{ 0, 0, 750000, 1080000, 1, 750000, true },
		{ 0, 0, 800000, 1080000, 1, 750000, true },
		/* One or two refusals at duty conversion. */
		{ -ERANGE, 1, 880000, 1080000, 2, 750000, false },
		{ -ERANGE, 2, 880000, 1080000, 2, 1000000, false },
		/* Transport fault or no lower clock. */
		{ -EIO, 1, 880000, SPPLL0, 1, 1000000, false },
		{ -ERANGE, 1, 1000000, SPPLL0, 1, 1000000, false },
	};

	for (unsigned int i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
		struct gp100_clk c = mk();
		struct nvkm_therm t = { .temp = 54 };
		struct nvkm_volt v = { .uv = 1000000, .min_uv = 700000 };
		struct nvkm_bios b = { .ceiling = HWMAX, .threshold_uv = 900000,
				       .low_ceiling = 1080000 };
		struct nvkm_device dev = { .therm = &t, .volt = &v, .bios = &b };
		u32 actual;

		c.base.subdev.device = &dev;
		c.gpc_writable = c.boot_saved = c.reclocked = c.gpcpll_valid = true;
		c.gpcpll.vco1.max_freq = HWMAX;
		c.cur_src = GP100_SRC_GPCPLL;
		c.boot_gpc_khz = 1215000;
		c.boot_uv = 750000;

		v.drop_error = cases[i].error;
		v.drop_count = cases[i].count;
		v.drop_limit = cases[i].limit;
		if (!v.drop_count) {
			t.temp = 53;
			v.max_uv = v.drop_limit;
			if (cases[i].moving_curve) {
				b.low_ceiling = SPPLL0;
				b.warm_ceiling = 1080000;
			}
		}
		assert(!gp100_clk_set_gpc_khz(&c.base, SPPLL0, &actual));
		assert(c.cur_khz == actual && actual == cases[i].expected_khz);
		assert(v.writes == cases[i].writes && v.uv == cases[i].expected_uv);
	}
}

static void test_deferred_boot_drop(void)
{
	enum {
		DIVIDER, BOOT, STUCK, READ_ONLY, SUPERSEDED, REFUSED,
		FAN_LOST, SPIN, CURVE, LOST, LOW, COVERED, CASES
	};

	for (int i = 0; i < CASES; i++) {
		struct gp100_clk c = mk();
		struct nvkm_therm t = { .temp = 54 };
		struct nvkm_volt v = { .uv = 1000000, .min_uv = 700000 };
		struct nvkm_bios b = { .ceiling = HWMAX, .threshold_uv = 750000 };
		struct nvkm_device dev = { .therm = &t, .volt = &v, .bios = &b };
		bool warming = i == SPIN || i == CURVE;
		bool rail = i == LOST || i == LOW || i == COVERED;
		bool unpin = i == BOOT || i == FAN_LOST || warming || rail;
		u32 rate = unpin ? 1215000 : 1080000;
		bool finish = i == BOOT || i == DIVIDER;
		int writes = finish || i == REFUSED;

		c.base.subdev.device = &dev;
		c.gpc_writable = c.boot_saved = c.reclocked = c.pinned = true;
		c.cur_src = GP100_SRC_GPCPLL;
		c.boot_gpc_khz = 1215000;
		c.boot_uv = 750000;
		c.staged_req_khz = rate;
		c.staged_valid = c.block_sync = true;
		assert(!gp100_clk_prog(&c.base));
		assert(c.cur_khz == rate && !v.writes && c.boot_sync_pending);

		c.pinned = !unpin;
		c.block_sync = i == STUCK || i == FAN_LOST || warming;
		if (rail) {
			/* Only the voltage sample changes across the switch. */
			c.block_sync = i != LOST;
			v.reads = 0;
			v.fail_read = i == LOST ? 2 : 0;
			if (i != LOST)
				v.sync_uv = i == LOW ? 700000 : 850000;
			v.readback = c.boot_uv;
			b.low_ceiling = rate - 1;
			gp100_clk_enforce_guard(&c.base);
			if (i == COVERED) {
				assert(c.cur_khz == rate && !v.writes && v.uv == 850000);
			} else {
				assert(c.cur_khz == gp100_clk_lowest_opp_khz(SPPLL0));
				assert(v.writes == 1 && v.uv == c.boot_uv);
			}
			continue;
		}
		if (warming || i == FAN_LOST) {
			/* Cooling or the live curve changes during a failed switch. */
			t.stall_on_sync = i == FAN_LOST;
			t.zero_rpm = i == SPIN;
			t.spin_temp = i == SPIN ? 55 : 54;
			t.reads = 0;
			t.hot_read = warming ? 2 : 0;
			if (i == CURVE) {
				b.threshold_uv = v.uv + 1;
				b.warm_ceiling = rate;
				b.hot_ceiling = rate - 1;
			}
			gp100_clk_enforce_guard(&c.base);
			assert(t.zero_rpm == (i != CURVE));
			assert(!v.writes && v.uv == 1000000);
			assert(c.cur_khz == gp100_clk_lowest_opp_khz(SPPLL0));
			continue;
		}
		v.read_only = i == READ_ONLY;
		if (i == SUPERSEDED) {
			v.read_only = true;
			c.staged_valid = true;
			assert(!gp100_clk_prog(&c.base));
			assert(!c.boot_sync_pending);
			v.read_only = false;
		}
		if (i == REFUSED) {
			v.drop_count = 1;
			v.drop_error = -EIO;
			v.drop_limit = v.uv;
		}

		gp100_clk_enforce_guard(&c.base);
		assert(!c.boot_sync_pending && v.writes == writes);
		c.block_sync = v.read_only = false;
		gp100_clk_enforce_guard(&c.base);
		assert(c.cur_khz == rate && !dev.selections && v.writes == writes);
		assert(v.uv == (finish ? c.boot_uv : 1000000));
	}
}

static void test_late_boot_drop(void)
{
	enum {
		PIN, UNPIN, ROUNDED, TIMEOUT_AGAIN, REJECTED, NO_PROGRESS,
		READ_ONLY, AT_BOOT, HIGH_FLOOR, FAN_LOST, DEFERRED, DEFERRED_AGAIN, CASES
	};

	for (int i = 0; i < CASES; i++) {
		struct gp100_clk c = mk();
		struct nvkm_therm t = { .temp = 54 };
		struct nvkm_volt v = {
			.uv = 1000000, .min_uv = 700000,
			.drop_error = -ETIMEDOUT, .drop_count = 1, .drop_limit = 1000000,
		};
		struct nvkm_bios b = { .ceiling = HWMAX, .threshold_uv = 750000 };
		struct nvkm_device dev = { .therm = &t, .volt = &v, .bios = &b };
		bool deferred = i == DEFERRED || i == DEFERRED_AGAIN;
		bool again = i == TIMEOUT_AGAIN || i == DEFERRED_AGAIN;
		bool unpin = i == UNPIN || i == FAN_LOST || i == DEFERRED;
		u32 rate = unpin ? 1215000 : 1080000;
		bool finish = i == PIN || i == UNPIN || i == ROUNDED || i == DEFERRED;
		int writes = finish || again || i == FAN_LOST ? 2 : 1;

		c.base.subdev.device = &dev;
		c.gpc_writable = c.boot_saved = c.reclocked = c.pinned = true;
		c.cur_src = GP100_SRC_GPCPLL;
		c.boot_gpc_khz = 1215000;
		c.boot_uv = 750000;
		/* A request just above this divider rounds back down to it. */
		c.staged_req_khz = rate + (i == ROUNDED);
		c.staged_valid = true;
		if (i == REJECTED)
			v.drop_error = -EIO;
		c.block_sync = deferred;
		assert(!gp100_clk_prog(&c.base));
		if (unpin)
			c.pinned = false;
		if (deferred) {
			/* Only the first guard gets to start the voltage drop. */
			assert(!v.writes && c.boot_sync_pending);
			c.block_sync = false;
			gp100_clk_enforce_guard(&c.base);
			assert(!c.boot_sync_pending);
		}
		assert(v.writes == 1 && c.cur_khz == rate);

		if (i != NO_PROGRESS)
			v.uv = 970000;
		if (i == READ_ONLY)
			v.read_only = true;
		if (again)
			v.drop_count = 1;
		if (i == AT_BOOT)
			v.uv = c.boot_uv;
		if (i == HIGH_FLOOR)
			v.min_uv = 800000;
		if (i == FAN_LOST) {
			/* Fan feedback can expire while the guard reads Vcore. */
			t.spin_temp = t.temp;
			v.stall_on_read = &t;
			rate = gp100_clk_lowest_opp_khz(SPPLL0);
		}

		gp100_clk_enforce_guard(&c.base);
		assert(v.writes == writes);
		assert(c.cur_khz == rate && !dev.selections);
		if (finish)
			assert(v.uv == c.boot_uv);

		/* A second timeout must not arm a periodic write. */
		v.max_uv = 1000000;
		v.read_only = false;
		v.min_uv = 700000;
		if (again)
			v.uv = 955000;
		gp100_clk_enforce_guard(&c.base);
		assert(v.writes == writes);
	}
}

static void test_empty_voltage_range(void)
{
	struct gp100_clk c = mk();
	struct nvkm_therm t = { .temp = 54 };
	struct nvkm_volt v = { .uv = 1000000, .min_uv = 700000 };
	struct nvkm_bios b = { .ceiling = HWMAX };
	struct nvkm_device dev = { .therm = &t, .volt = &v, .bios = &b };
	struct gp100_clk_plan plan;

	c.base.subdev.device = &dev;
	c.gpc_writable = c.boot_saved = c.reclocked = c.gpcpll_valid = true;
	c.gpcpll.vco1.max_freq = HWMAX;
	c.cur_src = GP100_SRC_GPCPLL;
	c.cur_gpcpll_coeff = 0x010101;

	/* A single valid point still permits a PLL plan. */
	c.boot_uv = 1000000;
	assert(!gp100_clk_plan_gpc_locked(&c, TOP_OPP, GP100_PLAN_LIMIT, &plan));
	assert(plan.khz == TOP_OPP && plan.req_uv == c.boot_uv);

	/* No voltage satisfies both bounds. Keep the rail untouched. */
	c.boot_uv++;
	assert(!gp100_clk_plan_gpc_locked(&c, TOP_OPP, GP100_PLAN_LIMIT, &plan));
	assert(plan.safe_stepdown && !plan.need_volt);
	assert(plan.khz == gp100_clk_lowest_opp_khz(SPPLL0));
	gp100_clk_enforce_guard(&c.base);
	assert(c.cur_khz == plan.khz && !v.writes && !dev.selections);

	/* The controller minimum can also exceed the live limit. */
	c.boot_uv = 750000;
	v.min_uv = 1000001;
	assert(!gp100_clk_plan_gpc_locked(&c, TOP_OPP, GP100_PLAN_LIMIT, &plan));
	assert(plan.safe_stepdown && !plan.need_volt);
	assert(!gp100_clk_apply_plan_locked(&c, &plan, GP100_APPLY_AUTO));
	assert(c.cur_khz == gp100_clk_lowest_opp_khz(SPPLL0) && !v.writes);

	/* A read-only rail uses the measured value, independent of PWM limits. */
	v.read_only = true;
	assert(!gp100_clk_plan_gpc_locked(&c, TOP_OPP, GP100_PLAN_LIMIT, &plan));
	assert(plan.khz == TOP_OPP && !plan.need_volt && plan.read_only_uv == 1000000);
}

static void test_same_pll_voltage_limit(void)
{
	/* No change to the PLL. A small voltage surplus normally saves a
	 * PWM write, but cannot override a lower temperature limit.
	 */
	const int readings[] = { 1000000, 1000001, 1010000, 1024999, 1025000 };

	for (unsigned int i = 0; i < sizeof(readings) / sizeof(*readings); i++) {
		struct gp100_clk c = mk();
		struct nvkm_therm t = { .temp = 54 };
		struct nvkm_volt v = { .uv = readings[i], .min_uv = 750000 };
		struct nvkm_bios b = { .ceiling = HWMAX };
		struct nvkm_device dev = { .therm = &t, .volt = &v, .bios = &b };
		struct gp100_clk_plan plan;

		c.base.subdev.device = &dev;
		c.gpc_writable = c.boot_saved = c.reclocked = c.gpcpll_valid = true;
		c.gpcpll.vco1.max_freq = HWMAX;
		c.cur_src = GP100_SRC_GPCPLL;
		c.cur_gpcpll_coeff = 0x010101;
		c.boot_uv = 750000;
		gp100_clk_enforce_guard(&c.base);
		assert(c.cur_khz == TOP_OPP && v.uv == 1000000);
		if (readings[i] < 1025000)
			assert(!dev.selections);
		assert(v.writes == (readings[i] > 1000000));
		gp100_clk_enforce_guard(&c.base);
		assert(v.writes == (readings[i] > 1000000));

		/* Apply a fresh request with a surplus inside the limit. */
		b.threshold_uv = 990000;
		assert(!gp100_clk_plan_gpc_locked(&c, TOP_OPP, GP100_PLAN_LIMIT, &plan));
		assert(plan.req_uv < 1000000 && plan.req_uv >= 990000);
		assert(!gp100_clk_apply_plan_locked(&c, &plan, GP100_APPLY_AUTO));
		assert(v.uv == 1000000 && v.writes == (readings[i] > 1000000));
	}
}

static void test_guard_live_curve(void)
{
	/* The maximum voltage has a valid curve but the live sample does
	 * not. Even a successful retry must not cancel this guard decision.
	 */
	for (int i = 0; i < 3; i++) {
		struct gp100_clk c = mk();
		struct nvkm_therm t = { .temp = 54 };
		struct nvkm_volt v = { .uv = 925000, .recover = i == 1 };
		struct nvkm_bios b = {
			.ceiling = HWMAX, .threshold_uv = 900000,
			.fail_uv = i == 2 ? 0 : 925000,
		};
		struct nvkm_device dev = { .therm = &t, .volt = &v, .bios = &b };

		c.base.subdev.device = &dev;
		c.gpc_writable = c.boot_saved = c.reclocked = c.gpcpll_valid = true;
		c.gpcpll.vco1.max_freq = HWMAX;
		c.cur_src = GP100_SRC_GPCPLL;
		c.boot_uv = 750000;
		c.boot_gpc_khz = 1215000;
		gp100_clk_enforce_guard(&c.base);
		if (i == 2) {
			assert(c.cur_khz == TOP_OPP && !v.writes);
			continue;
		}
		assert(c.cur_src == GP100_SRC_SPPLL0);
		assert(c.cur_khz == gp100_clk_lowest_opp_khz(SPPLL0));
		assert(v.writes == 1 && v.uv == 750000);
	}
}

static void test_guard_voltage_loss(void)
{
	/* With a healthy fan the firmware limit can stay valid when the
	 * actual voltage reading is unavailable. Exercise both the guard
	 * and the planner, including a cap that skips the guard read.
	 */
	const int readings[] = { -EIO, 0, 1000000 };

	for (int i = 0; i < 3; i++) {
		for (int scenario = 0; scenario < 3; scenario++) {
			struct gp100_clk c = mk();
			struct nvkm_therm t = { .temp = 54 };
			struct nvkm_volt v = { .uv = readings[i], .recover = scenario == 1 };
			struct nvkm_bios b = { .ceiling = HWMAX };
			struct nvkm_device dev = { .therm = &t, .volt = &v, .bios = &b };

			c.base.subdev.device = &dev;
			c.gpc_writable = c.boot_saved = c.reclocked = c.gpcpll_valid = true;
			c.gpcpll.vco1.max_freq = HWMAX;
			c.cur_src = GP100_SRC_GPCPLL;
			c.boot_uv = 750000;
			c.boot_gpc_khz = 1215000;
			if (scenario == 2)
				c.pwr_cap_khz = BASE;

			gp100_clk_enforce_guard(&c.base);
			if (readings[i] > 0) {
				assert(c.cur_khz == (scenario == 2 ? BASE : TOP_OPP));
				assert(!v.writes);
				continue;
			}
			assert(c.cur_src == GP100_SRC_SPPLL0);
			assert(c.cur_khz == gp100_clk_lowest_opp_khz(SPPLL0));
			assert(v.writes == (scenario == 1));
		}
	}
}

static void test_writable_voltage_loss(enum gp100_clk_apply_mode mode)
{
	const int readings[] = { -EIO, 0 };

	for (unsigned int i = 0; i < sizeof(readings) / sizeof(readings[0]); i++) {
		struct gp100_clk c = mk();
		struct nvkm_therm t = { .temp = 54 };
		struct nvkm_volt v = { .uv = 1000000 };
		struct nvkm_bios b = { .ceiling = HWMAX };
		struct nvkm_device dev = { .therm = &t, .volt = &v, .bios = &b };
		struct gp100_clk_plan plan;

		c.base.subdev.device = &dev;
		c.gpc_writable = c.boot_saved = c.reclocked = c.gpcpll_valid = true;
		c.gpcpll.vco1.max_freq = HWMAX;
		c.cur_src = GP100_SRC_GPCPLL;
		c.boot_uv = 750000;
		assert(!gp100_clk_plan_gpc_locked(&c, BASE, GP100_PLAN_LIMIT, &plan));
		assert(plan.need_volt && plan.khz == BASE);

		/* A lower GPCPLL request still needs a known voltage. */
		v.uv = readings[i];
		assert(!gp100_clk_apply_plan_locked(&c, &plan, mode));
		assert(c.cur_src == GP100_SRC_SPPLL0);
		assert(c.cur_khz == gp100_clk_lowest_opp_khz(SPPLL0));
		assert(plan.khz == c.cur_khz && !v.writes && v.reads == 2);

		/* The planner must also catch a fault that clears before apply. */
		c.cur_src = GP100_SRC_GPCPLL;
		c.cur_khz = TOP_OPP;
		assert(!gp100_clk_plan_gpc_locked(&c, BASE, GP100_PLAN_LIMIT, &plan));
		assert(plan.src == GP100_SRC_SPPLL0);
		assert(plan.khz == gp100_clk_lowest_opp_khz(SPPLL0));
	}
}

static void test_raise_failure(enum gp100_clk_apply_mode mode)
{
	const struct {
		int error, readback;
		u32 ceiling;
	} cases[] = {
		{ -EIO, 800000, BASE - 1 },
		{ 0, -EIO, HWMAX },
		{ 0, 0, HWMAX },
		{ 0, 850000, BASE - 1 },
		{ 0, 850000, HWMAX }, /* VFE lookup fails */
	};

	for (unsigned int i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
		struct gp100_clk c = mk();
		struct nvkm_volt v = { .uv = 800000, .raise_error = cases[i].error,
				       .readback = cases[i].readback };
		struct nvkm_bios b = { .threshold_uv = 750000, .ceiling = cases[i].ceiling };
		struct nvkm_therm t = { .temp = 54 };
		struct nvkm_device dev = { .therm = &t, .volt = &v, .bios = &b };
		struct gp100_clk_plan plan = {
			.src = GP100_SRC_GPCPLL, .khz = BASE,
			.need_volt = true, .req_uv = 1000000,
		};

		if (b.ceiling == HWMAX && v.readback > 0)
			b.fail_uv = v.readback;
		c.base.subdev.device = &dev;
		c.gpc_writable = c.boot_saved = c.reclocked = true;
		c.cur_src = GP100_SRC_GPCPLL;
		c.boot_uv = 750000;
		c.boot_gpc_khz = 1215000;
		assert(!gp100_clk_apply_plan_locked(&c, &plan, mode));
		assert(c.cur_src == GP100_SRC_SPPLL0);
		assert(c.cur_khz == gp100_clk_lowest_opp_khz(SPPLL0));
		assert(plan.khz == c.cur_khz && v.writes == 1);
		assert(v.uv == cases[i].readback);
	}
}

static void test_failed_raise_temperature(enum gp100_clk_apply_mode mode)
{
	static const struct {
		int error;
		u32 warm_khz, max_uv;
		bool fan_fault, park;
	} cases[] = {
		/* A refusal or a short readback can leave the old clock exposed. */
		{ -ERANGE, BASE - 1000, 850000, false, true },
		{ 0, BASE - 1000, 850000, false, true },
		{ -EIO, BASE, 849999, false, true },
		{ -EIO, BASE, 850000, true, true },
		/* The refreshed curve still covers the running clock. */
		{ -ERANGE, BASE, 850000, false, false },
		{ 0, BASE + 1000, 850000, false, false },
	};

	for (unsigned int i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
		struct gp100_clk c = mk();
		struct nvkm_therm t = { .temp = 53 };
		struct nvkm_volt v = { .uv = 850000, .readback = 850000,
				       .max_uv = cases[i].max_uv, .raise_error = cases[i].error };
		struct nvkm_bios b = { .threshold_uv = 900000, .ceiling = HWMAX,
				       .low_ceiling = BASE, .warm_ceiling = cases[i].warm_khz };
		struct nvkm_device dev = { .therm = &t, .volt = &v, .bios = &b };
		struct gp100_clk_plan plan;
		int ret;

		c.base.subdev.device = &dev;
		c.gpc_writable = c.boot_saved = c.reclocked = c.gpcpll_valid = true;
		c.gpcpll.vco1.max_freq = HWMAX;
		c.cur_src = GP100_SRC_GPCPLL;
		c.cur_khz = BASE;
		c.boot_uv = 750000;
		c.boot_gpc_khz = 1215000;
		if (cases[i].fan_fault)
			v.trip_on_raise = &t;

		assert(!gp100_clk_plan_gpc_locked(&c, TOP_OPP, GP100_PLAN_LIMIT, &plan));
		assert(plan.khz == TOP_OPP && plan.req_uv > (u32)v.uv);
		ret = gp100_clk_apply_plan_locked(&c, &plan, mode);
		assert(v.writes == 1 && v.uv == 850000);
		if (cases[i].park) {
			assert(!ret && plan.safe_stepdown && plan.khz == c.cur_khz);
			assert(c.cur_khz == gp100_clk_lowest_opp_khz(SPPLL0));
		} else {
			assert(ret == (cases[i].error ?: -EIO));
			assert(c.cur_khz == BASE && !plan.safe_stepdown);
		}
	}
}

static void test_fan_during_raise(void)
{
	/* Lose cooling before the voltage write, during it, or with no write. */
	for (int i = 0; i < 3; i++) {
		struct gp100_clk c = mk();
		struct nvkm_therm t = { .temp = 54 };
		struct nvkm_volt v = { .uv = 950000, .readback = 1000000 };
		struct nvkm_bios b = { .ceiling = HWMAX };
		struct nvkm_device dev = { .therm = &t, .volt = &v, .bios = &b };
		struct gp100_clk_plan plan;

		c.base.subdev.device = &dev;
		c.gpc_writable = c.boot_saved = c.reclocked = c.gpcpll_valid = true;
		c.gpcpll.vco1.max_freq = HWMAX;
		c.cur_src = GP100_SRC_SPPLL0;
		c.cur_khz = SPPLL0;
		c.boot_uv = 750000;
		c.boot_gpc_khz = 1215000;
		if (i == 2) {
			v.read_only = true;
			v.uv = 1000000;
		}
		assert(!gp100_clk_plan_gpc_locked(&c, TOP_OPP, GP100_PLAN_LIMIT, &plan));
		assert(plan.khz == TOP_OPP);
		if (i == 1)
			v.trip_on_raise = &t;
		else
			t.degraded = true;
		assert(!gp100_clk_apply_plan_locked(&c, &plan, GP100_APPLY_AUTO));
		assert(plan.safe_stepdown && c.cur_khz == gp100_clk_lowest_opp_khz(SPPLL0));
		assert(plan.khz == c.cur_khz);
		assert(v.writes == (i == 2 ? 0 : i + 1));
	}
}

static void test_pll_stepdown(void)
{
	/* Reprogramming a slower PLL still switches up from the parked clock. */
	enum { BEFORE_RAISE, DURING_RAISE, READ_ONLY, WARM, STALL_SYNC, WARM_SYNC,
	       STALL_LOCK, STALL_MUX, WARM_LOCK, HEALTHY };

	for (int i = BEFORE_RAISE; i <= HEALTHY; i++) {
		struct gp100_clk c = mk();
		struct nvkm_therm t = { .temp = 54 };
		struct nvkm_volt v = { .uv = 1000000, .readback = 1000000,
				       .read_only = i >= READ_ONLY };
		struct nvkm_bios b = { .ceiling = HWMAX };
		struct nvkm_device dev = { .therm = &t, .volt = &v, .bios = &b };
		struct gp100_clk_plan plan;

		c.base.subdev.device = &dev;
		c.gpc_writable = c.boot_saved = c.reclocked = c.gpcpll_valid = true;
		c.gpcpll.vco1.max_freq = HWMAX;
		c.cur_src = GP100_SRC_GPCPLL;
		c.cur_gpcpll_coeff = 0x18001;
		c.boot_uv = 750000;
		c.boot_gpc_khz = 1215000;
		if (i == BEFORE_RAISE || i == DURING_RAISE)
			v.uv = 950000;
		if (i == WARM || i == WARM_SYNC || i == WARM_LOCK) {
			/* Warming after planning invalidates even the lower target. */
			v.uv = 950000;
			b.low_ceiling = HWMAX;
			b.hot_ceiling = BASE - 1;
			t.hot_read = i == WARM ? 2 : i == WARM_SYNC ? 3 : 4;
		}
		t.stall_on_sync = i == STALL_SYNC;
		t.stall_on_lock = i == STALL_LOCK;
		dev.stall_on_mux = i == STALL_MUX;
		c.boot_gpc_mux = GP100_GPC_NAFLL_MUX_NAFLL;
		assert(!gp100_clk_plan_gpc_locked(&c, BASE, GP100_PLAN_LIMIT, &plan));
		assert(plan.src == GP100_SRC_GPCPLL && plan.khz < c.cur_khz);
		if (i == BEFORE_RAISE || i == READ_ONLY)
			v.stall_on_read = &t;
		if (i == DURING_RAISE)
			v.trip_on_raise = &t;
		assert(!gp100_clk_apply_plan_locked(&c, &plan, GP100_APPLY_AUTO));
		if (i == HEALTHY) {
			assert(dev.selections == 1 && c.cur_khz == BASE);
		} else {
			assert(!dev.selections && plan.safe_stepdown);
			assert(!(dev.pll_cfg & GP100_PLL_CFG_ENABLE));
			assert(c.cur_khz == gp100_clk_lowest_opp_khz(SPPLL0));
		}
		/* A writable rail drops to boot after parking. */
		assert(v.writes == (v.read_only ? 0 : i == DURING_RAISE ? 2 : 1));
		assert(plan.khz == c.cur_khz);
	}
}

static void test_raise_supported(void)
{
	struct gp100_clk c = mk();
	struct nvkm_volt v = { .uv = 800000, .readback = 850000 };
	struct nvkm_bios b = { .threshold_uv = 750000, .ceiling = BASE };
	struct nvkm_therm t = { .temp = 54 };
	struct nvkm_device dev = { .therm = &t, .volt = &v, .bios = &b };
	struct gp100_clk_plan plan = {
		.src = GP100_SRC_GPCPLL, .khz = TOP_OPP, .m = 1, .n = 127, .p = 1,
		.need_volt = true, .req_uv = 1000000,
	};

	c.base.subdev.device = &dev;
	c.gpc_writable = c.boot_saved = c.reclocked = true;
	c.cur_src = GP100_SRC_GPCPLL;
	c.cur_khz = BASE;
	/* The readback covers the running point but cannot support a boost. */
	assert(gp100_clk_apply_plan_locked(&c, &plan, GP100_APPLY_AUTO) == -EIO);
	assert(c.cur_khz == BASE && v.writes == 1);
	b.ceiling = TOP_OPP;
	v.raise_error = -EIO;
	assert(gp100_clk_apply_plan_locked(&c, &plan, GP100_APPLY_AUTO) == -EIO);
	assert(c.cur_khz == BASE && v.writes == 2);
	v.raise_error = 0;
	v.readback = 1000000;
	assert(!gp100_clk_apply_plan_locked(&c, &plan, GP100_APPLY_AUTO));
	assert(c.cur_khz == TOP_OPP && v.writes == 3);

	/* A lost device must not be read back or reprogrammed. */
	c.lost = true;
	v = (struct nvkm_volt){ .uv = 800000, .raise_error = -EIO };
	assert(gp100_clk_apply_plan_locked(&c, &plan, GP100_APPLY_AUTO) == -EIO);
	assert(c.cur_khz == TOP_OPP && v.writes == 1 && v.reads == 1);
	c.lost = false;
	c.cur_src = GP100_SRC_SPPLL0;
	c.cur_khz = gp100_clk_lowest_opp_khz(SPPLL0);
	v.uv = 800000;
	assert(gp100_clk_apply_plan_locked(&c, &plan, GP100_APPLY_AUTO) == -EIO);
	assert(c.cur_khz == gp100_clk_lowest_opp_khz(SPPLL0) && v.writes == 2);
}

static void test_repeat_boot_voltage(enum gp100_clk_apply_mode mode)
{
	for (int i = 0; i < 4; i++) {
		struct gp100_clk c = mk();
		struct nvkm_therm t = { .temp = 54 };
		struct nvkm_volt v = { .uv = 750000, .min_uv = 700000 };
		struct nvkm_bios b = { .threshold_uv = 750000, .ceiling = HWMAX,
				       .low_ceiling = i == 3 ? SPPLL0 : SPPLL0 - 1 };
		struct nvkm_device dev = { .therm = &t, .volt = &v, .bios = &b };
		struct gp100_clk_plan plan;

		c.base.subdev.device = &dev;
		c.gpc_writable = c.boot_saved = c.reclocked = true;
		c.cur_src = GP100_SRC_SPPLL0;
		c.cur_khz = SPPLL0;
		c.boot_uv = v.uv;
		assert(!gp100_clk_plan_gpc_locked(&c, SPPLL0, GP100_PLAN_LIMIT, &plan));
		assert(plan.khz == SPPLL0 && plan.req_uv == c.boot_uv);

		/* Same divider, but the rail can change after planning. */
		if (i)
			v.uv--;
		if (i == 2)
			b.fail_uv = v.uv;
		assert(!gp100_clk_apply_plan_locked(&c, &plan, mode));
		assert(c.cur_khz == (i == 1 || i == 2 ? gp100_clk_lowest_opp_khz(SPPLL0) : SPPLL0));
		assert(plan.khz == c.cur_khz && !v.writes && v.reads == 2);
	}
}

static void test_read_only_voltage(enum gp100_clk_apply_mode mode)
{
	const struct {
		int uv;
		u32 ceiling;
		bool fail, park;
	} cases[] = {
		{ -EIO, HWMAX, false, true },
		{ 0, HWMAX, false, true },
		{ 900000, BASE, false, true },
		{ 900000, TOP_OPP, true, true },
		{ 900000, TOP_OPP, false, false },
		{ 1000000, HWMAX, false, false },
	};

	for (unsigned int i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
		struct gp100_clk c = mk();
		struct nvkm_therm t = { .temp = 54 };
		struct nvkm_volt v = { .uv = 1000000, .read_only = true };
		struct nvkm_bios b = { .ceiling = HWMAX, .threshold_uv = 900000 };
		struct nvkm_device dev = { .therm = &t, .volt = &v, .bios = &b };
		struct gp100_clk_plan plan;

		c.base.subdev.device = &dev;
		c.gpc_writable = c.boot_saved = c.reclocked = c.gpcpll_valid = true;
		c.gpcpll.vco1.max_freq = HWMAX;
		c.cur_src = GP100_SRC_SPPLL0;
		c.cur_khz = SPPLL0;
		c.boot_uv = 750000;
		assert(!gp100_clk_plan_gpc_locked(&c, TOP_OPP, GP100_PLAN_LIMIT, &plan));
		assert(plan.khz == TOP_OPP && !plan.need_volt);

		/* Also cover guard and manual requests at matching coefficients. */
		if (mode != GP100_APPLY_AUTO) {
			c.cur_src = plan.src;
			c.cur_khz = plan.khz;
			c.cur_gpcpll_coeff = (plan.p << 16) | (plan.n << 8) | plan.m;
		}

		/* The second observation is made just before programming. */
		v.uv = cases[i].uv;
		b.ceiling = cases[i].ceiling;
		b.fail_uv = cases[i].fail ? v.uv : 0;
		assert(!gp100_clk_apply_plan_locked(&c, &plan, mode));
		assert(c.cur_khz == (cases[i].park ? gp100_clk_lowest_opp_khz(SPPLL0) : TOP_OPP));
		assert(plan.khz == c.cur_khz && !v.writes && v.reads == 2);
	}
}

static void test_therm_setup(void)
{
	struct nvkm_therm therm = { .bios_sensor = {
		.thrs_down_clock = { 95, 3 }, .thrs_critical = { 105, 5 } } };
	struct nvkm_device dev = { .therm = &therm };
	struct gp100_clk c = mk();

	c.base.subdev.device = &dev;

	/* A VBIOS policy is the target; the fail-safe sits two bands above. */
	fake_policy_c = 83;
	gp100_clk_therm_setup(&c);
	assert(c.therm_target_c == 83 && c.therm_throttle_c == 89);
	assert(c.therm_hyst_c == 3);

	/* The sensor's down-clock threshold always bounds the fail-safe. */
	fake_policy_c = 91;
	gp100_clk_therm_setup(&c);
	assert(c.therm_target_c == 91 && c.therm_throttle_c == 95);
	fake_policy_c = 94;
	gp100_clk_therm_setup(&c);
	assert(c.therm_target_c == 92 && c.therm_throttle_c == 95);
	therm.bios_sensor.thrs_critical.temp = 85;
	fake_policy_c = 83;
	gp100_clk_therm_setup(&c);
	assert(c.therm_target_c == 82 && c.therm_throttle_c == 85);

	/* No policy, or no thermal subdev: one band below the threshold. */
	therm.bios_sensor.thrs_critical.temp = 105;
	fake_policy_c = 0;
	gp100_clk_therm_setup(&c);
	assert(c.therm_target_c == 92 && c.therm_throttle_c == 95);
	dev.therm = NULL;
	gp100_clk_therm_setup(&c);
	assert(c.therm_target_c == 93 && c.therm_throttle_c == 95);
}

static void test_sustained_cap(void)
{
	struct gp100_clk c = mk();

	assert(gp100_clk_sustained_cap_khz(&c) == BOOST);
	c.hw_max_khz = 3400000;			/* ceiling below boost */
	assert(gp100_clk_sustained_cap_khz(&c) == 3400000);
	c = mk();
	c.base.boost_khz = 0;			/* no boost entry */
	assert(gp100_clk_sustained_cap_khz(&c) == BASE);
	c.base.boost_khz = BASE - 1000;		/* boost below base: ignore */
	assert(gp100_clk_sustained_cap_khz(&c) == BASE);
	c = mk();
	c.base_gpc_khz = 0;			/* no valid base: SPPLL0 only */
	assert(gp100_clk_sustained_cap_khz(&c) == SPPLL0);

	/* Measured critical power keeps the VBIOS base ceiling. */
	c = mk();
	assert(gp100_clk_base_cap_khz(&c) == BASE);
	c.hw_max_khz = 3000000;
	assert(gp100_clk_base_cap_khz(&c) == 3000000);
	c = mk();
	c.base_gpc_khz = 0;
	assert(gp100_clk_base_cap_khz(&c) == SPPLL0);
}

static void test_initial_power(void)
{
	struct nvkm_iccsense icc = {
		.data_valid = true, .rails = true,
		.power_w_max = 250000, .power_w_crit = 300000,
	};
	struct nvkm_device dev = { .iccsense = &icc };
	struct gp100_clk c = mk();

	c.base.subdev.device = &dev;
	c.cur_khz = HWMAX;
	icc.reading = 300000000;
	gp100_clk_init_power_cap(&c);
	assert(icc.reads == 1 && c.pwr_sensor_ok && c.pwr_cap_khz == BASE);

	/* A request before the next poll must see the initial limit. */
	icc.reading = 100000000;
	fake_step_ms = 499;
	gp100_clk_update_power_cap_locked(&c, GP100_POWER_REQUEST);
	assert(icc.reads == 1 && c.pwr_cap_khz == BASE);
	fake_step_ms = 1;
	gp100_clk_update_power_cap_locked(&c, GP100_POWER_REQUEST);
	assert(icc.reads == 2 && c.pwr_cap_khz == BASE + GP100_PWR_STEP_KHZ);
	fake_step_ms = 1000;

	/* Reinitialisation uses the boot clock and the new sample. */
	c.cur_khz = TOP_OPP;
	icc.reading = 250000000;
	gp100_clk_init_power_cap(&c);
	assert(icc.reads == 3 && c.pwr_cap_khz == TOP_OPP - GP100_PWR_STEP_KHZ);
	icc.reading = 0;
	gp100_clk_init_power_cap(&c);
	assert(icc.reads == 4 && c.pwr_sensor_ok && c.pwr_cap_khz == BOOST);
	icc.reading = -1;
	gp100_clk_init_power_cap(&c);
	assert(icc.reads == 5 && !c.pwr_sensor_ok && c.pwr_cap_khz == HWMAX);
	icc.rails = false;
	gp100_clk_init_power_cap(&c);
	assert(icc.reads == 5 && !c.pwr_sensor_ok && c.pwr_cap_khz == HWMAX);

	icc.rails = true;
	/* Crossing the critical threshold must not reduce the downclock. */
	c.cur_khz = BASE + GP100_PWR_STEP_KHZ / 2;
	icc.reading = 300000000 - 1;
	gp100_clk_init_power_cap(&c);
	assert(c.pwr_cap_khz == BASE - GP100_PWR_STEP_KHZ / 2);
	icc.reading++;
	gp100_clk_init_power_cap(&c);
	assert(c.pwr_cap_khz == BASE - GP100_PWR_STEP_KHZ / 2);
}

static void test_power_dropout(void)
{
	struct nvkm_iccsense icc = {
		.data_valid = true, .rails = true,
		.power_w_max = 250000, .power_w_crit = 300000,
	};
	struct nvkm_device dev = { .iccsense = &icc };
	struct gp100_clk c;

	/* Lose telemetry either side of the critical step-down. */
	for (int settled = 0; settled < 2; settled++) {
		c = mk();
		c.base.subdev.device = &dev;
		c.pwr_sensor_ok = true;
		c.cur_khz = HWMAX;
		icc.reading = 300000000;
		gp100_clk_update_power_cap_locked(&c, GP100_POWER_GUARD);
		assert(c.pwr_cap_khz == BASE);

		if (settled)
			c.cur_khz = BASE;
		icc.reading = -1;
		gp100_clk_update_power_cap_locked(&c, GP100_POWER_GUARD);
		assert(!c.pwr_sensor_ok && c.pwr_cap_khz == BASE);
		c.cur_khz = BASE;
		gp100_clk_update_power_cap_locked(&c, GP100_POWER_REQUEST);
		assert(c.pwr_cap_khz == BASE);

		/* Idle can recharge a burst, but cannot prove headroom. */
		c.cur_khz = SPPLL0;
		fake_step_ms = GP100_PWR_MAX_TICK_MS;
		for (u32 ms = 0; ms < GP100_PWR_SENSORLESS_BOOST_MS;
		     ms += GP100_PWR_MAX_TICK_MS) {
			gp100_clk_update_power_cap_locked(&c, GP100_POWER_REQUEST);
			assert(c.pwr_cap_khz == BASE);
		}
		fake_step_ms = 1000;
	}

	/* Without an earlier clamp, loss at peak still stops the burst. */
	c = mk();
	c.base.subdev.device = &dev;
	c.pwr_sensor_ok = true;
	c.cur_khz = HWMAX;
	gp100_clk_update_power_cap_locked(&c, GP100_POWER_GUARD);
	assert(!c.pwr_sensor_ok && c.pwr_cap_khz == BOOST);
}

static void test_zero_power(void)
{
	struct nvkm_iccsense icc = {
		.data_valid = true, .rails = true,
		.power_w_max = 250000, .power_w_crit = 300000,
		.reading = 300000000,
	};
	struct nvkm_device dev = { .iccsense = &icc };
	struct gp100_clk c = mk();

	c.base.subdev.device = &dev;
	c.pwr_sensor_ok = true;
	c.cur_khz = HWMAX;
	gp100_clk_update_power_cap_locked(&c, GP100_POWER_GUARD);
	assert(c.pwr_cap_khz == BASE);

	/* Zero before and after the drop must not release the critical cap. */
	icc.reading = 0;
	gp100_clk_update_power_cap_locked(&c, GP100_POWER_GUARD);
	assert(c.pwr_cap_khz == BASE && c.pwr_sensor_ok);
	c.cur_khz = BASE;
	gp100_clk_update_power_cap_locked(&c, GP100_POWER_GUARD);
	assert(c.pwr_cap_khz == BASE && c.pwr_sensor_ok);

	/* Only a positive sample in the recovery band can relax the cap. */
	icc.reading = 225000001;
	gp100_clk_update_power_cap_locked(&c, GP100_POWER_GUARD);
	assert(c.pwr_cap_khz == BASE);
	icc.reading--;
	gp100_clk_update_power_cap_locked(&c, GP100_POWER_GUARD);
	assert(c.pwr_cap_khz == BASE + GP100_PWR_STEP_KHZ);

	/* With no earlier clamp, bound a zero total by the VBIOS rating. */
	c.pwr_cap_khz = c.cur_khz = HWMAX;
	icc.reading = 0;
	gp100_clk_update_power_cap_locked(&c, GP100_POWER_REQUEST);
	assert(c.pwr_cap_khz == BOOST && c.pwr_sensor_ok);

	/* Lose the sensor after reaching the rated clock. Only the normal
	 * idle recharge should restore the sensorless burst budget.
	 */
	c.cur_khz = BOOST;
	icc.reading = -1;
	gp100_clk_update_power_cap_locked(&c, GP100_POWER_GUARD);
	assert(!c.pwr_sensor_ok && c.pwr_cap_khz == BOOST);
	assert(c.boost_accum_ms == GP100_PWR_SENSORLESS_BOOST_MS);
	c.cur_khz = SPPLL0;
	fake_step_ms = GP100_PWR_MAX_TICK_MS;
	for (u32 ms = GP100_PWR_MAX_TICK_MS; ms < GP100_PWR_SENSORLESS_BOOST_MS;
	     ms += GP100_PWR_MAX_TICK_MS) {
		gp100_clk_update_power_cap_locked(&c, GP100_POWER_REQUEST);
		assert(c.pwr_cap_khz == BOOST);
	}
	gp100_clk_update_power_cap_locked(&c, GP100_POWER_REQUEST);
	assert(!c.boost_accum_ms && c.pwr_cap_khz == HWMAX && !c.pwr_sensor_ok);
	fake_step_ms = 1000;
}

static void test_therm_rate_limit(void)
{
	struct gp100_clk c = mk();
	int i;

	/* Pinned devfreq polls the guard every 100 ms: one step per second. */
	fake_step_ms = 100;
	c.cur_khz = HWMAX;
	c.want_khz = HWMAX;
	for (i = 0; i < 10; i++)
		gp100_clk_update_therm_cap_locked(&c, 84);
	assert(c.therm_cap_khz == HWMAX - GP100_THERM_STEP_KHZ);
	for (i = 0; i < 10; i++)
		gp100_clk_update_therm_cap_locked(&c, 84);
	assert(c.therm_cap_khz == HWMAX - 2 * GP100_THERM_STEP_KHZ);
	/* Recovery is paced the same way. */
	for (i = 0; i < 10; i++)
		gp100_clk_update_therm_cap_locked(&c, 70);
	assert(c.therm_cap_khz == HWMAX - GP100_THERM_STEP_KHZ);
	fake_step_ms = 1000;
}

static void test_therm_steps(void)
{
	struct gp100_clk c = mk();
	u32 floor = gp100_clk_lowest_opp_khz(SPPLL0);
	int i;

	gp100_clk_update_therm_cap_locked(&c, 60);
	assert(c.therm_cap_khz == HWMAX);	/* lazily initialised, no throttle */

	/* The first step comes off the running clock, so it bites at once. */
	gp100_clk_update_therm_cap_locked(&c, 83);	/* target */
	assert(c.therm_cap_khz == TOP_OPP - GP100_THERM_STEP_KHZ);
	gp100_clk_update_therm_cap_locked(&c, 81);	/* deadband: hold */
	assert(c.therm_cap_khz == TOP_OPP - GP100_THERM_STEP_KHZ);
	gp100_clk_update_therm_cap_locked(&c, 80);	/* a band below: up */
	assert(c.therm_cap_khz == TOP_OPP);
	gp100_clk_update_therm_cap_locked(&c, 70);
	assert(c.therm_cap_khz == HWMAX);
	gp100_clk_update_therm_cap_locked(&c, 70);	/* never above HW max */
	assert(c.therm_cap_khz == HWMAX);

	/* Hot but idle: hold, never strand the next load at the floor. */
	c.want_khz = floor;
	c.cur_khz = floor;
	for (i = 0; i < 100; i++)
		gp100_clk_update_therm_cap_locked(&c, 84);
	assert(c.therm_cap_khz == HWMAX);

	/* Hot while devfreq ramps down on its own: hold. */
	c.want_khz = 2000000;
	c.cur_khz = 3000000;
	gp100_clk_update_therm_cap_locked(&c, 84);
	assert(c.therm_cap_khz == HWMAX);

	/* Busy at the top operating point, cap above it: step below it. */
	c.want_khz = TOP_OPP;
	c.cur_khz = TOP_OPP;
	gp100_clk_update_therm_cap_locked(&c, 84);
	assert(c.therm_cap_khz == TOP_OPP - GP100_THERM_STEP_KHZ);

	/* Busy, clock already an operating point below the cap: step again. */
	c.cur_khz = TOP_OPP - OPP_STEP;
	gp100_clk_update_therm_cap_locked(&c, 84);
	assert(c.therm_cap_khz == TOP_OPP - OPP_STEP - GP100_THERM_STEP_KHZ);

	/* Busy at the cap: step from the cap. */
	c.cur_khz = c.therm_cap_khz;
	gp100_clk_update_therm_cap_locked(&c, 84);
	assert(c.therm_cap_khz == TOP_OPP - OPP_STEP - 2 * GP100_THERM_STEP_KHZ);

	/* A failed sensor read leaves the cap alone (planner fails safe). */
	gp100_clk_update_therm_cap_locked(&c, -19);
	assert(c.therm_cap_khz == TOP_OPP - OPP_STEP - 2 * GP100_THERM_STEP_KHZ);

	/*
	 * Live VFE ceiling (hot GPU) far below the table ceiling: the first
	 * step still lowers the running clock.
	 */
	c = mk();
	c.hw_max_khz = 3700000;
	c.cur_khz = 3366000;
	c.want_khz = c.hw_max_khz;
	gp100_clk_update_therm_cap_locked(&c, 84);
	assert(c.therm_cap_khz == 3366000 - GP100_THERM_STEP_KHZ);

	/* Never below the lowest selectable operating point. */
	for (i = 0; i < 200; i++) {
		c.want_khz = TOP_OPP;
		c.cur_khz = c.therm_cap_khz;
		gp100_clk_update_therm_cap_locked(&c, 95);
	}
	assert(floor && c.therm_cap_khz == floor);

	/* No hardware ceiling: controller inert. */
	c = mk();
	c.hw_max_khz = 0;
	gp100_clk_update_therm_cap_locked(&c, 95);
	assert(c.therm_cap_khz == 0);
}

/*
 * Closed loop against a first-order thermal model of a 2-slot cooler:
 * P = P_idle + k * f * V(f)^2, dT/dt = (P - G * (T - T_amb)) / C, 1 s ticks,
 * C = 400 J/C (about 1 kg of aluminium/copper heatsink).
 * devfreq asks for the top operating point; the plant runs the highest
 * operating point at or below min(that, therm_cap, sustained_cap), as the
 * live driver reports.
 */
static double plant_power(u32 khz)
{
	double f = khz / 2000.0;		/* core MHz */
	double v = 0.625 + (f - 600.0) * (1.05 - 0.625) / (1750.0 - 600.0);

	if (v < 0.625)
		v = 0.625;
	return 25.0 + 0.0662 * f * v * v;	/* ~153 W at 1733 MHz/1.05 V */
}

static u32 opp_at_or_below(u32 khz)
{
	u32 floor = gp100_clk_lowest_opp_khz(SPPLL0);
	u32 opp = TOP_OPP;

	while (opp > khz && opp >= floor + OPP_STEP)
		opp -= OPP_STEP;
	return opp > khz ? floor : opp;
}

static int run_loop(double g_w_per_c, int secs, double *t_peak, u32 *khz_end)
{
	struct gp100_clk c = mk();
	double t = 45.0, peak = 0;
	u32 cap = gp100_clk_sustained_cap_khz(&c);
	int s;

	for (s = 0; s < secs; s++) {
		u32 khz;

		c.want_khz = TOP_OPP;
		gp100_clk_update_therm_cap_locked(&c, (int)t);
		khz = min(c.want_khz, cap);
		if (c.therm_cap_khz)
			khz = min(khz, c.therm_cap_khz);
		khz = opp_at_or_below(khz);
		c.cur_khz = khz;
		t += (plant_power(khz) - g_w_per_c * (t - 25.0)) / 400.0;
		if (t > peak)
			peak = t;
	}
	*t_peak = peak;
	*khz_end = c.cur_khz;
	return 0;
}

static void test_manual_repin(void)
{
	struct gp100_clk c = mk();
	struct nvkm_therm t = { .temp = 54 };
	struct nvkm_volt v = { .uv = 1000000, .readback = 1000000 };
	struct nvkm_bios b = { .ceiling = HWMAX };
	struct nvkm_device dev = { .volt = &v, .bios = &b, .therm = &t };

	c.base.subdev.device = &dev;
	c.gpc_writable = c.boot_saved = c.reclocked = c.gpcpll_valid = true;
	c.gpcpll.vco1.max_freq = HWMAX;
	c.pinned = true;
	c.cur_src = GP100_SRC_GPCPLL;
	c.cur_khz = BASE;
	c.boot_uv = 750000;
	c.boot_gpc_khz = 1215000;
	fake_step_ms = 0;

	/* The guard has already restored this pin once. */
	gp100_clk_enforce_guard(&c.base);
	assert(c.cur_khz == TOP_OPP && c.pin_up_khz == TOP_OPP);

	/* Select a low state, then pin high during a transient rail fault. */
	c.staged_valid = true;
	c.staged_req_khz = SPPLL0;
	assert(!gp100_clk_prog(&c.base) && c.cur_khz == SPPLL0);
	c.staged_valid = true;
	c.staged_req_khz = TOP_OPP;
	v.fail_read = v.reads + 1;
	assert(!gp100_clk_prog(&c.base));
	assert(c.cur_khz == gp100_clk_lowest_opp_khz(SPPLL0));
	assert(c.want_khz == TOP_OPP);

	/* Same temperature and voltage limit as the previous success. */
	v.uv = 1000000;
	fake_now_ms += GP100_GUARD_POLL_MS;
	gp100_clk_enforce_guard(&c.base);
	assert(c.cur_khz == TOP_OPP && !c.pin_up_failed);
	fake_step_ms = 1000;
}

static void test_pin_stepdown(void)
{
	/* Read 1 is the guard, 2 is planning, 3 is applying the raise. */
	for (int read = 2; read <= 3; read++) {
		struct gp100_clk c = mk();
		struct nvkm_therm t = { .temp = 54 };
		struct nvkm_volt v = { .uv = 1000000, .fail_read = read };
		struct nvkm_bios b = { .ceiling = HWMAX };
		struct nvkm_device dev = { .volt = &v, .bios = &b, .therm = &t };
		u32 floor = gp100_clk_lowest_opp_khz(SPPLL0);

		c.base.subdev.device = &dev;
		c.gpc_writable = c.boot_saved = c.reclocked = c.gpcpll_valid = true;
		c.gpcpll.vco1.max_freq = HWMAX;
		c.pinned = true;
		c.cur_src = GP100_SRC_GPCPLL;
		c.cur_khz = BASE;
		c.boot_uv = 750000;
		c.boot_gpc_khz = 1215000;
		fake_step_ms = 0;
		gp100_clk_enforce_guard(&c.base);
		assert(c.cur_khz == floor && c.cur_src == GP100_SRC_SPPLL0);
		assert(c.pin_up_failed && c.want_khz == TOP_OPP);

		/* The request, temperature and voltage limit stay unchanged. */
		v.uv = 1000000;
		fake_now_ms += GP100_GUARD_POLL_MS - 1;
		gp100_clk_enforce_guard(&c.base);
		assert(c.cur_khz == floor);
		fake_now_ms++;
		gp100_clk_enforce_guard(&c.base);
		assert(c.cur_khz == TOP_OPP && !c.pin_up_failed);
	}
	fake_step_ms = 1000;
}

static void test_pin_limit_change(void)
{
	/* The warmer sample limits planning or replaces the applied rate. */
	for (int read = 0; read <= 4; read += 2) {
		struct gp100_clk c = mk();
		struct nvkm_therm t = { .temp = 54, .hot_read = read ?: 2 };
		struct nvkm_volt v = { .uv = 850000, .min_uv = 700000 };
		struct nvkm_bios b = { .ceiling = HWMAX, .threshold_uv = read == 2 ? 1100000 : 900000,
				       .warm_ceiling = SPPLL0, .hot_ceiling = read ? 1080000 : SPPLL0 };
		struct nvkm_device dev = { .therm = &t, .volt = &v, .bios = &b };

		c.base.subdev.device = &dev;
		c.gpc_writable = c.boot_saved = c.reclocked = c.pinned = true;
		c.cur_src = GP100_SRC_SPPLL0;
		c.cur_ddiv = 2;
		c.cur_khz = 810000;
		/* With no ceiling change only the divider limits the rate. */
		c.want_khz = read ? SPPLL0 : SPPLL0 - 1;
		c.boot_uv = 750000;
		c.boot_gpc_khz = 1215000;
		fake_step_ms = 0;
		gp100_clk_enforce_guard(&c.base);
		assert(c.cur_khz == 1080000 && c.pin_up_failed == !!read);

		/* The next guard sees exactly the original inputs. */
		t.hot_read = 0;
		fake_now_ms += GP100_GUARD_POLL_MS - 1;
		gp100_clk_enforce_guard(&c.base);
		assert(c.cur_khz == 1080000);
		fake_now_ms++;
		gp100_clk_enforce_guard(&c.base);
		assert(c.cur_khz == (read ? SPPLL0 : 1080000) && !c.pin_up_failed);
		assert(v.uv == c.boot_uv && v.writes == 1);
	}
	fake_step_ms = 1000;
}

static void test_pin_replan(void)
{
	struct gp100_clk c = mk();
	int i, n = 0;

	/* Pin at rated boost; PLL lands one snap below; caps unchanged. */
	fake_step_ms = 100;
	c.cur_khz = 3442500;
	for (i = 0; i < 10; i++)
		n += gp100_clk_pin_replan_due(&c, BOOST, 75, 1050000);
	assert(n == 1);
	/* A recovered cap, a new temperature or new headroom: one more. */
	assert(gp100_clk_pin_replan_due(&c, BOOST - 1000, 75, 1050000));
	assert(!gp100_clk_pin_replan_due(&c, BOOST - 1000, 75, 1050000));
	assert(gp100_clk_pin_replan_due(&c, BOOST - 1000, 74, 1050000));
	assert(!gp100_clk_pin_replan_due(&c, BOOST - 1000, 74, 1050000));
	assert(gp100_clk_pin_replan_due(&c, BOOST - 1000, 74, 1062500));
	/* A failed attempt is retried, once per guard period. */
	c.pin_up_failed = true;
	for (i = 0, n = 0; i < 20; i++)
		n += gp100_clk_pin_replan_due(&c, BOOST - 1000, 74, 1062500);
	assert(n == 1);
	assert(!c.pin_up_failed);
	/* After a step-down the next attempt is always due. */
	c.pin_up_khz = 0;
	assert(gp100_clk_pin_replan_due(&c, BOOST - 1000, 74, 1062500));
	/* Never when already at or above the target. */
	c.pin_up_khz = 0;
	assert(!gp100_clk_pin_replan_due(&c, 3442500, 70, 1062500));
	fake_step_ms = 1000;
}

static void test_closed_loop(void)
{
	double peak;
	u32 khz;

	/* Good airflow: equilibrium below the target, full rated boost. */
	run_loop(4.0, 600, &peak, &khz);
	assert(peak < 83.0);
	assert(khz == opp_at_or_below(BOOST));

	/* Starved airflow: hold at the target, clear of the SPPLL0 fail-safe. */
	run_loop(1.9, 600, &peak, &khz);
	assert(peak >= 83.0 && peak < 86.0);
	assert(khz > SPPLL0 && khz < BOOST);
}

int main(void)
{
	test_therm_setup();
	test_sustained_cap();
	struct nvkm_therm t = { 0 };

	assert(!gp100_clk_therm_fault(&t, 50, 83));
	assert(gp100_clk_therm_fault(NULL, 50, 83));
	assert(gp100_clk_therm_fault(&t, -1, 83));
	assert(gp100_clk_therm_fault(&t, 83, 83));
	t.degraded = true;
	assert(gp100_clk_therm_fault(&t, 50, 83));
	test_guard_fault_recovery();
	test_fan_fault_voltage_loss();
	test_divider_voltage();
	test_temperature_change();
	test_cooling_before_drop();
	test_boot_window();
	test_retained_voltage();
	test_second_drop_refusal();
	test_voltage_limit_change();
	test_deferred_boot_drop();
	test_late_boot_drop();
	test_empty_voltage_range();
	test_same_pll_voltage_limit();
	test_guard_live_curve();
	test_guard_voltage_loss();
	test_pwm_limit();
	test_native_pwm_reads();
	test_voltage_mux();
	test_native_pwm_return();
	test_sor_pwm_completion();
	test_pwm_boundary();
	test_writable_voltage_loss(GP100_APPLY_AUTO);
	test_writable_voltage_loss(GP100_APPLY_GUARD);
	test_writable_voltage_loss(GP100_APPLY_MANUAL);
	test_raise_failure(GP100_APPLY_AUTO);
	test_raise_failure(GP100_APPLY_GUARD);
	test_raise_failure(GP100_APPLY_MANUAL);
	test_failed_raise_temperature(GP100_APPLY_AUTO);
	test_failed_raise_temperature(GP100_APPLY_MANUAL);
	test_raise_supported();
	test_fan_during_raise();
	test_pll_stepdown();
	test_repeat_boot_voltage(GP100_APPLY_AUTO);
	test_repeat_boot_voltage(GP100_APPLY_MANUAL);
	test_repeat_boot_voltage(GP100_APPLY_GUARD);
	test_read_only_voltage(GP100_APPLY_AUTO);
	test_read_only_voltage(GP100_APPLY_MANUAL);
	test_read_only_voltage(GP100_APPLY_GUARD);
	test_initial_power();
	test_power_dropout();
	test_zero_power();
	test_therm_steps();
	test_therm_rate_limit();
	test_manual_repin();
	test_pin_stepdown();
	test_pin_limit_change();
	test_pin_replan();
	test_closed_loop();
	puts("PASS: all nouveau GP10x boost/thermal host tests");
	return 0;
}
"""


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--mutation", choices=("react-only-at-limit",
                                               "target-as-limit",
                                               "ignore-sensor-limit",
                                               "drop-recovery",
                                               "sustained-at-base",
                                               "step-while-idle",
                                               "busy-by-achieved-clock",
                                               "step-from-cap",
                                               "drop-rate-limit",
                                               "critical-at-boost",
                                               "discard-probe", "repeat-probe",
                                               "critical-skips-step",
                                               "zero-as-headroom", "zero-loses-clamp",
                                               "zero-disables-sensor", "zero-strands-cap",
                                               "relax-on-dropout", "idle-loses-clamp",
                                               "replan-every-poll",
                                               "no-failure-retry",
                                               "skip-pin-stepdown",
                                               "cache-pin-stepdown",
                                               "raise-before-fan-check",
                                               "skip-late-fan-check",
                                               "reuse-previous-pin",
                                               "drop-volt-key",
                                               "ignore-fan-failure",
                                               "forget-thermal-fault",
                                               "skip-pwm-check", "unsafe-pwm-step",
                                               "ignore-pwm-error", "wrong-pwm-divider",
                                               "ignore-pwm-limit", "round-pwm-twice",
                                               "forget-live-curve-fault",
                                               "forget-voltage-fault",
                                               "ignore-writable-loss",
                                               "ignore-read-only-change",
                                               "ignore-read-only-limit",
                                               "ignore-planner-voltage",
                                               "write-on-volt-error",
                                               "skip-stepdown-on-volt-error",
                                               "raise-on-volt-error",
                                               "strand-after-raise",
                                               "ignore-raise-error",
                                               "rewrite-after-raise",
                                               "drop-floor"))
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)

    clk_c = ROOT / "drivers/gpu/drm/nouveau/nvkm/subdev/clk/gp100.c"
    source = clk_c.read_text()
    plans = (source[source.index("enum gp100_clk_apply_mode {"):source.index("enum gp100_clk_src_mode {")] +
             source[source.index("struct gp100_clk_plan {"):source.index("struct gp100_slave_clk {")])
    volt_c = clk_c.parent.parent / "volt/gp100.c"
    sor_defs = [line for line in volt_c.read_text().splitlines()
                if line.startswith(("#define GP100_PDISP_SOR_PWM_", "#define GP100_SOR_PWM_POLL_US",
                                    "#define GP100_GPIO_", "#define GP100_THERM_VID"))]
    funcs = "\n".join([
        extract_func(clk_c, "gp100_clk_lowest_opp_khz(u32 sppll0_khz)\n"),
        extract_func(clk_c, "gp100_clk_therm_hyst_c("),
        extract_func(clk_c, "gp100_clk_therm_setup("),
        extract_func(clk_c, "gp100_clk_sustained_cap_khz("),
        extract_func(clk_c, "gp100_clk_base_cap_khz("),
        extract_func(clk_c, "gp100_clk_therm_fault("),
        extract_func(clk_c, "gp100_clk_power_mw_to_uw("),
        extract_func(clk_c, "gp100_clk_update_power_cap_locked("),
        extract_func(clk_c, "gp100_clk_init_power_cap("),
        extract_func(clk_c, "gp100_clk_update_therm_cap_locked("),
        extract_func(clk_c, "gp100_clk_pin_replan_due("),
        plans, GUARD_MOCKS, *sor_defs,
        source[source.index("#define GP100_PLL_CFG_ENABLE"):source.index("#define GP100_TRIM_GPC_BCAST_PLM")],
        SOR_MOCKS,
        extract_func(volt_c, "gp100_volt_read_therm_pwm("),
        extract_func(volt_c, "gp100_volt_read_therm_uv("),
        extract_func(volt_c, "gp100_volt_read_sor_uv("),
        extract_func(volt_c, "gp100_volt_mux_matches("),
        extract_func(volt_c, "gp100_volt_sync_mux_locked("),
        extract_func(volt_c, "gp100_volt_get("),
        extract_func(volt_c, "gp100_sor_pwm_write("),
        next(line for line in (ROOT / "drivers/gpu/drm/nouveau/include/nvkm/subdev/bios/vfe.h")
             .read_text().splitlines() if line.startswith("#define NVBIOS_VFE_SEARCH_UV ")),
        extract_func(clk_c.parent.parent / "volt/gp100.c", "gp100_volt_floor_uv("),
        extract_func(clk_c.parent.parent / "volt/gp100.c", "gp100_volt_limit_uv("),
        extract_func(clk_c.parent.parent / "volt/gp100.c", "gp100_volt_max_uv_get("),
        extract_func(clk_c.parent.parent / "volt/gp100.c", "gp100_volt_live_limit("),
        extract_func(clk_c.parent.parent / "volt/gp100.c", "gp100_volt_calc_duty("),
        extract_func(clk_c.parent.parent / "volt/base.c", "nvkm_volt_floor_uv("),
        extract_func(clk_c.parent.parent / "volt/gp100.c", "gp100_volt_target_duty("),
        extract_func(clk_c.parent.parent / "volt/gp100.c", "gp100_volt_sor_prepare_boot_locked("),
        extract_func(volt_c, "gp100_volt_sor_restore_boot_locked("),
        extract_func(volt_c, "gp100_volt_set_sor_locked("),
        extract_func(volt_c, "gp100_volt_program("),
        extract_func(clk_c, "gp100_clk_refine_uv("),
        extract_func(clk_c.parent.parent / "bios/vfe.c", "nvbios_vfe_gpc_min_uv("),
        extract_func(clk_c, "gp100_clk_required_uv("),
        extract_func(clk_c, "gp100_clk_select_sppll0_khz("),
        extract_func(clk_c, "gp100_clk_plan_safe_stepdown("),
        extract_func(clk_c, "gp100_clk_refresh_temp("),
        extract_func(clk_c, "gp100_clk_plan_gpc_locked("),
        extract_func(clk_c, "gp100_gpc_mux_switch("),
        extract_func(clk_c, "gp100_pll_lock_offline("),
        extract_func(clk_c, "gp100_gpcpll_powerdown_locked("),
        extract_func(clk_c, "gp100_clk_apply_gpcpll_locked("),
        extract_func(clk_c, "gp100_clk_apply_plan_locked("),
        extract_func(clk_c, "gp100_clk_enforce_guard("),
        extract_func(clk_c, "gp100_clk_prog("),
        extract_func(clk_c, "gp100_clk_set_gpc_khz("),
    ])
    if args.mutation:
        funcs = mutate(funcs, args.mutation)

    src = args.out / "test_gp10x_boost.c"
    src.write_text(HARNESS_HEAD + "\n" + funcs + "\n" + HARNESS_TESTS)

    for cc in ("clang", "gcc"):
        exe = args.out / f"test_gp10x_boost_{cc}"
        cmd = [cc, "-std=gnu11", "-Wall", "-Wextra", "-Werror",
               "-Wno-unused-function", "-Wno-sign-compare",
               "-Wno-unused-variable",
               "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
               "-O1", "-g", str(src), "-o", str(exe), "-lm"]
        r = subprocess.run(cmd, capture_output=True, text=True)
        if r.returncode != 0:
            sys.stderr.write(f"COMPILE FAIL ({cc}):\n{r.stderr}\n")
            return 1
        r = subprocess.run([str(exe)], capture_output=True, text=True)
        sys.stdout.write(r.stdout)
        sys.stderr.write(r.stderr)
        if r.returncode != 0:
            return r.returncode
    return 0


if __name__ == "__main__":
    sys.exit(main())
