#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Host tests for the GP10x devfreq load accounting and OPP selection."""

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
    if s > 0 and lines[s - 1].startswith(("static ", "u64\n", "void\n")):
        s -= 1
    e = next(i for i in range(s + 1, len(lines)) if lines[i] == "}\n")
    return "".join(lines[s:e + 1])


MUTATIONS = {
    "merge-peak": ("!exact && diff <= opp / 50", "diff <= opp / 50"),
    "first-match": ("if (diff < best_diff)", "if (best_diff == ULONG_MAX)"),
    "snap-outlier": ("diff <= opp / 50 ? opp : hz", "diff <= opp ? opp : hz"),
    "no-nesting": ("\t\tif (!clk->busy_count++)\n\t\t\tclk->busy_since = now;",
                   "\t\tclk->busy_count = 1;\n\t\tclk->busy_since = now;"),
    "drop-open-interval": ("\tif (clk->busy_count) {\n\t\tns += ktime_to_ns(ktime_sub(now, clk->busy_since));\n\t\tclk->busy_since = now;\n\t}",
                           "\t/* mutated: open interval ignored */"),
    "no-restart": ("\t\tns += ktime_to_ns(ktime_sub(now, clk->busy_since));\n\t\tclk->busy_since = now;",
                   "\t\tns += ktime_to_ns(ktime_sub(now, clk->busy_since));"),
    "early-fence": ("spin_lock_irqsave(&clk->busy_lock, flags);\n\tnow = ktime_get();\n\tif (busy)",
                    "now = ktime_get();\n\tspin_lock_irqsave(&clk->busy_lock, flags);\n\tif (busy)"),
    "early-poll": ("spin_lock_irqsave(&clk->busy_lock, flags);\n\tnow = ktime_get();\n\tns =",
                   "now = ktime_get();\n\tspin_lock_irqsave(&clk->busy_lock, flags);\n\tns ="),
    "no-reset": ("\tclk->busy_ns = 0;\n", "\n"),
    "underflow": ("\t} else if (clk->busy_count && !--clk->busy_count) {",
                  "\t} else if (!--clk->busy_count) {"),
}


HARNESS_HEAD = r"""
#include <assert.h>
#include <limits.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

typedef uint32_t u32;
typedef uint64_t u64;
#define GP100_DEVFREQ_MAX_OPPS 4
struct gp100_devfreq {
	unsigned int nr_opps;
	unsigned long opp_hz[GP100_DEVFREQ_MAX_OPPS];
};
struct device;
static int dev_pm_opp_add(struct device *dev, unsigned long hz, unsigned long uv)
{
	return 0;
}
typedef int64_t s64;
typedef s64 ktime_t;

static ktime_t fake_now, stamp;
static ktime_t ktime_get(void) { return fake_now; }
static s64 ktime_to_ns(ktime_t t) { return t; }
static ktime_t ktime_sub(ktime_t a, ktime_t b) { return a - b; }

typedef int spinlock_t;
static int lock_depth;
static s64 lock_wait;
static void take_lock(void)
{
	assert(!lock_depth);
	fake_now += lock_wait;
	lock_wait = 0;
	lock_depth++;
}
#define spin_lock_irqsave(l, f) do { (void)(f); take_lock(); } while (0)
#define spin_unlock_irqrestore(l, f) do { (void)(f); assert(lock_depth == 1); lock_depth--; } while (0)

struct nvkm_clk { int dummy; };
struct gp100_clk {
	struct nvkm_clk base;
	spinlock_t busy_lock;
	unsigned int busy_count;
	ktime_t busy_since;
	u64 busy_ns;
};
static struct gp100_clk the_clk;
#define gp100_clk(b) (&the_clk)
"""

HARNESS_TESTS = r"""
static void at(s64 ns) { fake_now = ns; }

static void test_opps(void)
{
	struct gp100_devfreq df = {};
	const u32 peak = 3492000, sustained = 3442000;

	gp100_devfreq_add_opp_khz(&df, NULL, sustained, peak, true);
	gp100_devfreq_add_opp_khz(&df, NULL, peak, peak, true);
	assert(df.nr_opps == 2);
	gp100_devfreq_add_opp_khz(&df, NULL, peak, peak, true);
	gp100_devfreq_add_opp_khz(&df, NULL, peak + 1, peak, true);
	gp100_devfreq_add_opp_khz(&df, NULL, peak - 1, peak, false);
	assert(df.nr_opps == 2);
	assert(gp100_devfreq_snap_opp(&df, 1745000000UL) == peak * 500UL);
	assert(gp100_devfreq_snap_opp(&df, 1722000000UL) == sustained * 500UL);
	assert(gp100_devfreq_snap_opp(&df, 1600000000UL) == 1600000000UL);
}

int main(void)
{
	struct nvkm_clk *b = &the_clk.base;

	test_opps();

	/* Idle: nothing outstanding, no load. */
	at(1000);
	assert(gp100_clk_take_busy_ns(b, &stamp) == 0);

	/* One fence outstanding 30 us inside the window. */
	at(10000); gp100_clk_busy(b, true);
	at(40000); gp100_clk_busy(b, false);
	at(100000);
	assert(gp100_clk_take_busy_ns(b, &stamp) == 30000);
	assert(gp100_clk_take_busy_ns(b, &stamp) == 0);		/* reset after a take */

	/* Overlapping fences count once (union, not sum). */
	at(200000); gp100_clk_busy(b, true);
	at(210000); gp100_clk_busy(b, true);
	at(220000); gp100_clk_busy(b, false);
	at(260000); gp100_clk_busy(b, false);
	assert(gp100_clk_take_busy_ns(b, &stamp) == 60000);

	/* A fence still outstanding at the poll is charged up to the poll, and
	 * the rest of it to the next window. */
	at(300000); gp100_clk_busy(b, true);
	at(350000);
	assert(gp100_clk_take_busy_ns(b, &stamp) == 50000);
	at(380000); gp100_clk_busy(b, false);
	at(400000);
	assert(gp100_clk_take_busy_ns(b, &stamp) == 30000);

	/* Busy across a whole window: the full window. */
	at(500000); gp100_clk_busy(b, true);
	at(600000); assert(gp100_clk_take_busy_ns(b, &stamp) == 100000);
	at(700000); assert(gp100_clk_take_busy_ns(b, &stamp) == 100000);
	at(700000); gp100_clk_busy(b, false);

	/* An unbalanced signal never wraps the count. */
	at(800000); gp100_clk_busy(b, false);
	assert(the_clk.busy_count == 0);
	at(900000); assert(gp100_clk_take_busy_ns(b, &stamp) == 0);

	/* Charge time at lock acquisition, including a delayed poll. */
	at(1000000);
	lock_wait = 20000;
	gp100_clk_busy(b, true);
	at(1030000);
	assert(gp100_clk_take_busy_ns(b, &stamp) == 10000);
	at(1050000);
	lock_wait = 30000;
	assert(gp100_clk_take_busy_ns(b, &stamp) == 50000);
	assert(stamp == 1080000);
	at(1090000);
	lock_wait = 10000;
	gp100_clk_busy(b, false);
	at(1120000);
	assert(gp100_clk_take_busy_ns(b, &stamp) == 20000);

	assert(!lock_depth);
	puts("PASS: all nouveau GP10x devfreq load host tests");
	return 0;
}
"""


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--mutation", choices=sorted(MUTATIONS))
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)

    clk_c = ROOT / "drivers/gpu/drm/nouveau/nvkm/subdev/clk/gp100.c"
    df_c = clk_c.with_name("gp100_devfreq.c")
    funcs = "\n".join([
        extract_func(df_c, "gp100_devfreq_account_opp("),
        extract_func(df_c, "gp100_devfreq_snap_opp("),
        extract_func(df_c, "gp100_devfreq_add_opp_khz("),
        extract_func(clk_c, "gp100_clk_busy(struct nvkm_clk *base, bool busy)\n"),
        extract_func(clk_c, "gp100_clk_take_busy_ns(struct nvkm_clk *base, ktime_t *stamp)\n"),
    ])
    if args.mutation:
        old, new = MUTATIONS[args.mutation]
        assert old in funcs, f"{args.mutation}: mutation target missing"
        funcs = funcs.replace(old, new, 1)

    src = args.out / "test_gp10x_devfreq_load.c"
    src.write_text(HARNESS_HEAD + "\n" + funcs + "\n" + HARNESS_TESTS)

    for cc in ("clang", "gcc"):
        exe = args.out / f"test_gp10x_devfreq_load_{cc}"
        cmd = [cc, "-std=gnu11", "-Wall", "-Wextra", "-Werror",
               "-Wno-unused-function", "-Wno-unused-parameter",
               "-Wno-unused-variable",
               "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
               "-O1", "-g", str(src), "-o", str(exe)]
        r = subprocess.run(cmd, capture_output=True, text=True)
        if r.returncode != 0:
            sys.stderr.write(r.stdout + r.stderr)
            return 1
        r = subprocess.run([str(exe)], capture_output=True, text=True)
        sys.stdout.write(r.stdout)
        sys.stderr.write(r.stderr)
        if r.returncode != 0:
            return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
