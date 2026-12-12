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
        old = "\tint soft_c = clk->therm_throttle_c - clk->therm_hyst_c;"
        new = "\tint soft_c = clk->therm_throttle_c;"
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

struct nvkm_subdev { int dummy; };
struct nvkm_clk { struct nvkm_subdev subdev; u32 base_khz; u32 boost_khz; };
struct gp100_clk {
	struct nvkm_clk base;
	u32 sppll0_khz;
	u32 hw_max_khz;
	u32 base_gpc_khz;
	u32 cur_khz;
	int therm_throttle_c;
	int therm_hyst_c;
	u32 therm_cap_khz;
	ktime_t therm_last_tick;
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
	c.therm_throttle_c = 83;
	c.therm_hyst_c = 2;
	return c;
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

static void test_therm_rate_limit(void)
{
	struct gp100_clk c = mk();
	int i;

	/* Pinned devfreq polls the guard every 100 ms: one step per second. */
	fake_step_ms = 100;
	c.cur_khz = HWMAX;
	c.want_khz = HWMAX;
	for (i = 0; i < 10; i++)
		gp100_clk_update_therm_cap_locked(&c, 82);
	assert(c.therm_cap_khz == HWMAX - GP100_THERM_STEP_KHZ);
	for (i = 0; i < 10; i++)
		gp100_clk_update_therm_cap_locked(&c, 82);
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
	gp100_clk_update_therm_cap_locked(&c, 81);	/* limit - hyst */
	assert(c.therm_cap_khz == TOP_OPP - GP100_THERM_STEP_KHZ);
	gp100_clk_update_therm_cap_locked(&c, 80);	/* deadband: hold */
	assert(c.therm_cap_khz == TOP_OPP - GP100_THERM_STEP_KHZ);
	gp100_clk_update_therm_cap_locked(&c, 79);	/* two bands below: up */
	assert(c.therm_cap_khz == TOP_OPP);
	gp100_clk_update_therm_cap_locked(&c, 70);
	assert(c.therm_cap_khz == HWMAX);
	gp100_clk_update_therm_cap_locked(&c, 70);	/* never above HW max */
	assert(c.therm_cap_khz == HWMAX);

	/* Hot but idle: hold, never strand the next load at the floor. */
	c.want_khz = floor;
	c.cur_khz = floor;
	for (i = 0; i < 100; i++)
		gp100_clk_update_therm_cap_locked(&c, 82);
	assert(c.therm_cap_khz == HWMAX);

	/* Hot while devfreq ramps down on its own: hold. */
	c.want_khz = 2000000;
	c.cur_khz = 3000000;
	gp100_clk_update_therm_cap_locked(&c, 82);
	assert(c.therm_cap_khz == HWMAX);

	/* Busy at the top operating point, cap above it: step below it. */
	c.want_khz = TOP_OPP;
	c.cur_khz = TOP_OPP;
	gp100_clk_update_therm_cap_locked(&c, 82);
	assert(c.therm_cap_khz == TOP_OPP - GP100_THERM_STEP_KHZ);

	/* Busy, clock already an operating point below the cap: step again. */
	c.cur_khz = TOP_OPP - OPP_STEP;
	gp100_clk_update_therm_cap_locked(&c, 82);
	assert(c.therm_cap_khz == TOP_OPP - OPP_STEP - GP100_THERM_STEP_KHZ);

	/* Busy at the cap: step from the cap. */
	c.cur_khz = c.therm_cap_khz;
	gp100_clk_update_therm_cap_locked(&c, 82);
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
	gp100_clk_update_therm_cap_locked(&c, 82);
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

	/* Good airflow: equilibrium well below the limit, full rated boost. */
	run_loop(4.0, 600, &peak, &khz);
	assert(peak < 81.0);
	assert(khz == opp_at_or_below(BOOST));

	/* Starved airflow: hold below the rated limit, no cliff to SPPLL0. */
	run_loop(1.9, 600, &peak, &khz);
	assert(peak < 83.0);
	assert(khz > SPPLL0 && khz < BOOST);
}

int main(void)
{
	test_sustained_cap();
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
                                               "drop-recovery",
                                               "sustained-at-base",
                                               "step-while-idle",
                                               "busy-by-achieved-clock",
                                               "step-from-cap",
                                               "drop-rate-limit",
                                               "critical-at-boost",
                                               "replan-every-poll",
                                               "no-failure-retry",
                                               "drop-volt-key",
                                               "drop-floor"))
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)

    clk_c = ROOT / "drivers/gpu/drm/nouveau/nvkm/subdev/clk/gp100.c"
    funcs = "\n".join([
        extract_func(clk_c, "gp100_clk_lowest_opp_khz(u32 sppll0_khz)\n"),
        extract_func(clk_c, "gp100_clk_sustained_cap_khz("),
        extract_func(clk_c, "gp100_clk_base_cap_khz("),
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
