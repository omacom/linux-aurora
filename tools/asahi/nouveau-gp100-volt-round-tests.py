#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Host tests for GP100 quantized PWM voltage rounding and thermal recovery."""

import argparse
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]


def extract_func(path: Path, signature: str) -> str:
    lines = path.read_text().splitlines(keepends=True)
    matches = [i for i, line in enumerate(lines) if line.startswith(signature)]
    assert len(matches) == 1, f"expected 1 match for {signature!r} in {path}, got {len(matches)}"
    start = matches[0]
    if start > 0 and lines[start - 1].startswith("static "):
        start -= 1
    end = next(i for i in range(start + 1, len(lines)) if lines[i] == "}\n")
    return "".join(lines[start:end + 1])


MUTATIONS = {
    "ignore-sor-period": (
        "\tperiod = (volt->mode == GP100_VOLT_MODE_SOR_PWM)\n"
        "\t\t ? volt->sor_period : volt->period;",
        "\tperiod = volt->period;",
    ),
    "ignore-writable-guard": (
        "\tif (!volt->writable || !period || volt->psv.scale_uv <= 0) {",
        "\tif (!period || volt->psv.scale_uv <= 0) {",
    ),
    "drop-round-uv-step": (
        "\tstep_uv = nvkm_volt_round_uv(device->volt, req_uv);",
        "\tstep_uv = req_uv;",
    ),
    "drop-max-uv-guard": (
        "\tif (!step_uv || step_uv > max_uv)\n\t\treturn next_cap;",
        "\tif (!step_uv)\n\t\treturn next_cap;",
    ),
    "drop-hw-max-clamp": (
        "\tvfe_khz = min(vfe_khz, clk->hw_max_khz);",
        "\t/* mutated: drop hw_max_khz clamp */",
    ),
}


HARNESS_HEAD = r"""
#include <assert.h>
#include <errno.h>
#include <limits.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
typedef int32_t s32;
typedef int64_t s64;

#define U32_MAX UINT32_MAX
#define min(a, b) ((a) < (b) ? (a) : (b))
#define max(a, b) ((a) > (b) ? (a) : (b))
#define min_t(t, a, b) min((t)(a), (t)(b))
#define clamp(v, lo, hi) ((v) < (lo) ? (lo) : ((v) > (hi) ? (hi) : (v)))
#define div_u64(n, d) ((n) / (d))
#define div_s64(n, d) ((n) / (d))
#define DIV_ROUND_UP_ULL(n, d) (((n) + (d) - 1ULL) / (d))

struct mutex { int locked; };
static void mutex_lock(struct mutex *m) { assert(!m->locked); m->locked = 1; }
static void mutex_unlock(struct mutex *m) { assert(m->locked); m->locked = 0; }

struct nvbios_volt_psv {
	u32 freq_hz;
	u16 settle_us;
	u32 min_uv;
	u32 max_uv;
	s32 base_uv;
	s32 scale_uv;
	u32 boot_uv;
	u32 rel_min_uv;
	u32 rel_max_uv;
	u32 vmin_uv;
	u8 rel_vfe_idx;
};

enum gp100_volt_mode {
	GP100_VOLT_MODE_THERM_PWM = 0,
	GP100_VOLT_MODE_SOR_PWM,
};

struct nvkm_volt {
	u32 min_uv;
	u32 max_uv;
	bool can_set_ok;
	u32 live_max_uv;
};

struct gp100_volt {
	struct nvkm_volt base;
	struct mutex lock;
	struct nvbios_volt_psv psv;
	enum gp100_volt_mode mode;
	u32 period;
	u32 sor_period;
	bool writable;
};

#define gp100_volt(p) ((struct gp100_volt *)(p))

struct nvkm_bios {
	/* Linear V/F model: gpc2_khz(uv) = vfe_base_khz + 2 * (uv - 700000) / 1000 * 1000 */
	u32 vfe_base_khz;
	bool vfe_fail;
};

struct nvkm_device {
	struct nvkm_bios *bios;
	struct nvkm_volt *volt;
};

struct nvkm_subdev {
	struct nvkm_device *device;
};

struct nvkm_clk {
	struct nvkm_subdev subdev;
};

struct gp100_clk {
	struct nvkm_clk base;
	u32 hw_max_khz;
	u32 boot_uv;
};

static bool nvkm_volt_can_set(struct nvkm_volt *v)
{
	return v && v->can_set_ok;
}

static u32 nvkm_volt_max_uv(struct nvkm_volt *v, int temp_c)
{
	(void)temp_c;
	return v ? v->live_max_uv : 0;
}

static u32 gp100_volt_round_uv(struct nvkm_volt *base, u32 req_uv);

static inline u32 nvkm_volt_round_uv(struct nvkm_volt *v, u32 uv)
{
	return v ? gp100_volt_round_uv(v, uv) : uv;
}

static int nvbios_vfe_gpc_max_khz(struct nvkm_bios *b, u32 uv, s32 temp_c,
				  u32 *gpc2_khz)
{
	(void)temp_c;
	if (!b || b->vfe_fail || uv < 700000U)
		return -EINVAL;
	/* 2 kHz per uV (2 MHz per mV), realistic Pascal V/F slope */
	*gpc2_khz = b->vfe_base_khz + (uv - 700000U) * 2U;
	return 0;
}

static int nvbios_vfe_gpc_min_uv(struct nvkm_bios *b, u32 gpc2_khz, s32 temp_c,
				 u32 min_uv, u32 max_uv, u32 *req_uv)
{
	u32 need;

	(void)temp_c;
	if (!b || b->vfe_fail)
		return -EINVAL;
	if (gpc2_khz <= b->vfe_base_khz)
		need = 700000U;
	else
		need = 700000U + (gpc2_khz - b->vfe_base_khz + 1U) / 2U;
	if (need < min_uv)
		need = min_uv;
	if (need > max_uv)
		return -ERANGE;
	*req_uv = need;
	return 0;
}
"""


HARNESS_TESTS = r"""
static void init_gp104_volt(struct gp100_volt *v, enum gp100_volt_mode mode)
{
	memset(v, 0, sizeof(*v));
	v->base.min_uv = 706250;
	v->base.max_uv = 1093750;
	v->base.can_set_ok = true;
	v->base.live_max_uv = 1050000;
	v->psv.base_uv = 300000;
	v->psv.scale_uv = 1000000;
	v->mode = mode;
	v->period = 160;     /* 6.25 mV direct THERM PWM step */
	v->sor_period = 40;  /* 25.0 mV SOR3 PWM step */
	v->writable = true;
}

static void test_volt_round_uv(void)
{
	struct gp100_volt v;

	/* NULL volt returns uv unchanged */
	assert(nvkm_volt_round_uv(NULL, 950001) == 950001);

	/* SOR3 div=40: 25 mV steps (300 + k * 25 mV) */
	init_gp104_volt(&v, GP100_VOLT_MODE_SOR_PWM);
	assert(gp100_volt_round_uv(&v.base, 948656) == 950000);
	assert(gp100_volt_round_uv(&v.base, 950000) == 950000);
	assert(gp100_volt_round_uv(&v.base, 950001) == 975000);
	assert(gp100_volt_round_uv(&v.base, 975000) == 975000);
	assert(gp100_volt_round_uv(&v.base, 975001) == 1000000);
	assert(!v.lock.locked);

	/* Direct THERM PWM div=160: 6.25 mV steps */
	init_gp104_volt(&v, GP100_VOLT_MODE_THERM_PWM);
	assert(gp100_volt_round_uv(&v.base, 950000) == 950000);
	assert(gp100_volt_round_uv(&v.base, 950001) == 956250);
	assert(gp100_volt_round_uv(&v.base, 956250) == 956250);
	assert(!v.lock.locked);

	/* Read-only regulator must return req_uv unchanged */
	init_gp104_volt(&v, GP100_VOLT_MODE_SOR_PWM);
	v.writable = false;
	assert(gp100_volt_round_uv(&v.base, 950001) == 950001);
	assert(!v.lock.locked);
}

static void test_therm_recover_khz(void)
{
	struct gp100_volt v;
	struct nvkm_bios b = { .vfe_base_khz = 3070000 }; /* 950 mV -> 3570000, 975 mV -> 3620000 */
	struct nvkm_device dev = { .bios = &b, .volt = &v.base };
	struct gp100_clk clk = {
		.base = { .subdev = { .device = &dev } },
		.hw_max_khz = 3924000,
		.boot_uv = 706250,
	};

	init_gp104_volt(&v, GP100_VOLT_MODE_SOR_PWM);

	/*
	 * next_cap = 3595000 kHz needs 962.5 mV -> SOR3 rounds up to 975 mV.
	 * Recovery must advance to the full 975 mV VFE ceiling (3620000 kHz).
	 */
	assert(gp100_clk_therm_recover_khz(&clk, 3595000, 81) == 3620000);

	/* Clamp to hw_max_khz when the rounded rail authorizes higher clocks */
	clk.hw_max_khz = 3610000;
	assert(gp100_clk_therm_recover_khz(&clk, 3595000, 81) == 3610000);

	/*
	 * If rounding up to the next 25 mV rail (975 mV) exceeds live thermal
	 * max_uv (965 mV), do NOT claim headroom from the forbidden rail.
	 */
	clk.hw_max_khz = 3924000;
	v.base.live_max_uv = 965000;
	assert(gp100_clk_therm_recover_khz(&clk, 3595000, 81) == 3595000);

	/* Read-only regulator returns next_cap unchanged */
	v.base.live_max_uv = 1050000;
	v.base.can_set_ok = false;
	assert(gp100_clk_therm_recover_khz(&clk, 3595000, 81) == 3595000);
}

int main(void)
{
	test_volt_round_uv();
	test_therm_recover_khz();
	puts("PASS nouveau-gp100-volt-round-tests");
	return 0;
}
"""


def build_source(mutation: str | None) -> str:
    volt_path = ROOT / "drivers/gpu/drm/nouveau/nvkm/subdev/volt/gp100.c"
    clk_path = ROOT / "drivers/gpu/drm/nouveau/nvkm/subdev/clk/gp100.c"
    code = "\n".join([
        extract_func(volt_path, "gp100_volt_calc_duty("),
        extract_func(volt_path, "gp100_volt_round_uv("),
        extract_func(clk_path, "gp100_clk_therm_recover_khz("),
    ])
    if mutation is not None:
        old, new = MUTATIONS[mutation]
        if old not in code:
            raise SystemExit(f"mutation {mutation!r} anchor not found")
        code = code.replace(old, new, 1)
    return "\n".join([HARNESS_HEAD, code, HARNESS_TESTS])


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--cc", default="clang")
    ap.add_argument("--mutate", choices=sorted(MUTATIONS), default=None)
    ap.add_argument("--out", default="/tmp/nouveau-gp100-volt-round-tests")
    args = ap.parse_args()

    out = Path(args.out)
    src_path = out.with_suffix(".c")
    src_path.write_text(build_source(args.mutate))

    cmd = [
        args.cc, "-O1", "-g", "-Wall", "-Wextra", "-Werror",
        "-fsanitize=address,undefined",
        "-fno-sanitize-recover=all",
        str(src_path), "-o", str(out),
    ]
    r = subprocess.run(cmd, capture_output=True, text=True)
    if r.returncode != 0:
        sys.stderr.write(r.stdout + r.stderr)
        return r.returncode

    run = subprocess.run([str(out)], capture_output=True, text=True)
    sys.stdout.write(run.stdout)
    sys.stderr.write(run.stderr)
    return run.returncode


if __name__ == "__main__":
    raise SystemExit(main())
