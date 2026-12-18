#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Host tests for GP10x devfreq PMU load sampling."""

import argparse
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]


def extract_func(path, signature):
    lines = path.read_text().splitlines(keepends=True)
    matches = [i for i, line in enumerate(lines) if line.startswith(signature)]
    assert len(matches) == 1, f"expected 1 match for {signature!r} in {path}, got {len(matches)}"
    s = matches[0]
    if s > 0 and lines[s - 1].startswith("static "):
        s -= 1
    e = next(i for i in range(s + 1, len(lines)) if lines[i] == "}\n")
    return "".join(lines[s:e + 1])


HARNESS_HEAD = r"""
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

typedef uint32_t u32;
typedef uint64_t u64;
#define U32_MAX UINT32_MAX
#define BIT(n) (1U << (n))
#define ktime_to_ns(t) (t)
#define ktime_us_delta(a, b) (((a) - (b)) / 1000)
#define div64_u64(a, b) ((a) / (b))
#define div_u64(a, b) ((a) / (b))
#define min_t(t, a, b) ((t)(a) < (t)(b) ? (t)(a) : (t)(b))
#define max(a, b) ((a) > (b) ? (a) : (b))
typedef int64_t s64;
typedef s64 ktime_t;

struct nvkm_clk { struct { struct nvkm_device *device; } subdev; };
static ktime_t fake_now;
static u64 busy_ns;
static u64 gp100_clk_take_busy_ns(struct nvkm_clk *clk, ktime_t *stamp)
{
	u64 ns = busy_ns;

	*stamp = fake_now;
	busy_ns = 0;
	return ns;
}

struct gp100_devfreq {
	struct nvkm_clk *clk;
	ktime_t busy_time, total_time, last_update;
	u32 last_norm, last_dt_ms;
};
struct device;
struct devfreq_dev_status { unsigned long current_frequency, busy_time, total_time; };
static struct gp100_devfreq df;
static int reads, writes, fail_at, probes;
static bool gone;

static struct gp100_devfreq *dev_to_gp100_devfreq(struct device *dev) { return &df; }
static bool gp100_devfreq_lost(struct gp100_devfreq *d)
{
	probes++;
	return gone;
}

static int gp100_devfreq_get_cur_freq(struct device *dev, unsigned long *freq)
{
	*freq = 1000000000;
	return 0;
}

static u32 nvkm_rd32(struct nvkm_device *dev, u32 reg)
{
	if (++reads == fail_at)
		return U32_MAX;
	if (reg == GP100_PMU_IDLE_COUNT(GP100_PMU_IDLE_CNTR_BUSY))
		return 0;
	if (reg == GP100_PMU_IDLE_COUNT(GP100_PMU_IDLE_CNTR_TOTAL))
		return GP100_PMU_IDLE_COUNT_MASK;
	assert(reg == GP100_PMU_IDLE_INTR_STATUS);
	return 0;
}

static void nvkm_wr32(struct nvkm_device *dev, u32 reg, u32 value)
{
	writes++;
}
"""

HARNESS_TESTS = r"""
static void at(s64 ns) { fake_now = ns; }

static void test_bad_sample(int index, bool lost)
{
	struct devfreq_dev_status status = {};
	struct nvkm_clk clk = {};
	int ret;

	df = (struct gp100_devfreq){ .clk = &clk };
	reads = writes = probes = 0;
	fail_at = index;
	gone = lost;
	busy_ns = 40000000;
	at(100000000);
	ret = gp100_devfreq_get_dev_status(NULL, &status);
	assert(ret == (lost ? -ENODEV : -EIO));
	assert(reads == index && probes == 1 && !writes);
	assert(!df.last_update && !status.total_time && busy_ns == 40000000);
	if (lost)
		return;

	/* The next sample spans both polls, including the first fence. */
	at(200000000);
	assert(!gp100_devfreq_get_dev_status(NULL, &status));
	assert(reads == index + 3 && probes == 1 && writes == 2);
	assert(status.total_time == 200000 && status.busy_time == 40000);
	assert(df.last_norm == 200 && df.last_dt_ms == 200);
}

int main(void)
{
	for (int i = 1; i <= 3; i++) {
		test_bad_sample(i, false);
		test_bad_sample(i, true);
	}
	puts("PASS: nouveau GP10x PMU load tests");
	return 0;
}
"""


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", required=True, type=Path)
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)

    devfreq_c = ROOT / "drivers/gpu/drm/nouveau/nvkm/subdev/clk/gp100_devfreq.c"
    defines = "".join(line for line in devfreq_c.read_text().splitlines(keepends=True)
                      if line.startswith("#define GP100_PMU_"))
    funcs = "\n".join([
        extract_func(devfreq_c, "gp100_devfreq_update_util("),
        extract_func(devfreq_c, "gp100_devfreq_get_dev_status("),
    ])

    src = args.out / "test_gp10x_pmu_load.c"
    src.write_text(defines + HARNESS_HEAD + "\n" + funcs + "\n" + HARNESS_TESTS)

    for cc in ("clang", "gcc"):
        exe = args.out / f"test_gp10x_pmu_load_{cc}"
        cmd = [cc, "-std=gnu11", "-Wall", "-Wextra", "-Werror",
               "-Wno-unused-parameter",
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
