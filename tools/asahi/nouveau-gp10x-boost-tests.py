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
    if s > 0 and lines[s - 1].startswith("static "):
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
    elif name == "drop-volt-key":
        old = "\t    max_uv == clk->pin_up_max_uv &&"
        new = "\t    1 &&"
    elif name == "ignore-fan-failure":
        old = " || nvkm_therm_fan_degraded(therm)"
        new = ""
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


HARNESS_HEAD = r"""
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

typedef uint8_t u8;
typedef uint32_t u32;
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

struct nvkm_bios;
struct thrs { int temp; int hysteresis; };
struct nvkm_therm {
	bool degraded;
	struct { struct thrs thrs_down_clock, thrs_critical; } bios_sensor;
};
static bool nvkm_therm_fan_degraded(struct nvkm_therm *t) { return t->degraded; }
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
struct nvkm_device {
	struct nvkm_iccsense *iccsense;
	struct nvkm_therm *therm;
	struct nvkm_bios *bios;
};
struct nvkm_subdev { struct nvkm_device *device; };
#define GP100_THERM_DEFAULT_THROTTLE_C 95

static int fake_policy_c;
static int gp100_bios_therm_policy_rated_c(struct nvkm_bios *bios)
{
	(void)bios;
	return fake_policy_c;
}

struct nvkm_clk { struct nvkm_subdev subdev; u32 base_khz; u32 boost_khz; };
struct gp100_clk {
	struct nvkm_clk base;
	u32 sppll0_khz;
	u32 hw_max_khz;
	u32 base_gpc_khz;
	u32 cur_khz;
	int therm_target_c;
	int therm_throttle_c;
	int therm_hyst_c;
	u32 therm_cap_khz;
	ktime_t therm_last_tick;
	ktime_t pwr_last_tick;
	u32 pwr_cap_khz, boost_accum_ms, pwr_limit_mw, pwr_crit_mw;
	bool pwr_sensor_ok, pwr_sustained_capped;
	u32 want_khz;
	u32 pin_up_khz;
	int pin_up_temp_c;
	u32 pin_up_max_uv;
	ktime_t pin_up_tick;
	bool pin_up_failed;
};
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
	test_initial_power();
	test_power_dropout();
	test_zero_power();
	test_therm_steps();
	test_therm_rate_limit();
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
                                               "drop-volt-key",
                                               "ignore-fan-failure",
                                               "drop-floor"))
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)

    clk_c = ROOT / "drivers/gpu/drm/nouveau/nvkm/subdev/clk/gp100.c"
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
