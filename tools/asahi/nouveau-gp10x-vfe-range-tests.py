#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Host tests for GP10x VBIOS VFE 3.0 variable range clamping."""

import argparse
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]


MUTATIONS = {
    "drop-volt-max-clamp": (
        "\tif (nvbios_f32_cmp(*val, rmax) > 0)\n\t\t*val = rmax;",
        "\t/* mutated: drop upper bound clamp */",
    ),
    "drop-volt-min-clamp": (
        "\tif (nvbios_f32_cmp(*val, rmin) < 0)\n\t\t*val = rmin;",
        "\t/* mutated: drop lower bound clamp */",
    ),
    "drop-range-order": (
        "\t    nvbios_f32_cmp(rmin, rmax) > 0)",
        "\t    false)",
    ),
    "drop-temp-clamp": (
        "\t\tcase NVBIOS_VFE_VAR_TEMP:\n\t\t\tvars[i] = nvbios_f32_from_s64(temp_c);\n"
        "\t\t\tvar_valid[i] = nvbios_vfe_clamp_var(rmin, rmax,\n"
        "\t\t\t\t\t\t\t    &vars[i]);",
        "\t\tcase NVBIOS_VFE_VAR_TEMP:\n\t\t\tvars[i] = nvbios_f32_from_s64(temp_c);\n"
        "\t\t\tvar_valid[i] = true;",
    ),
    "drop-derived-clamp": (
        "\t\tvar_valid[i] = nvbios_vfe_clamp_var(rmin, rmax, &vars[i]);",
        "\t\t(void)rmin; (void)rmax;\n\t\tvar_valid[i] = nvbios_f32_is_finite(vars[i]);",
    ),
    "drop-fuse-rmax-check": (
        "\t\t\t\tvars[i] = rmin;\n"
        "\t\t\t\tvar_valid[i] = nvbios_vfe_clamp_var(rmin, rmax,\n"
        "\t\t\t\t\t\t\t\t    &vars[i]);",
        "\t\t\t\tvars[i] = rmin;\n"
        "\t\t\t\tvar_valid[i] = true;",
    ),
}


HARNESS_HEAD = r"""
#include <assert.h>
#include <errno.h>
#include <limits.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
typedef int8_t s8;
typedef int16_t s16;
typedef int32_t s32;
typedef int64_t s64;

#define BIT(n) (1UL << (n))
#define BIT_ULL(n) (1ULL << (n))
#define U32_MAX UINT32_MAX
#define S32_MIN INT32_MIN
#define S32_MAX INT32_MAX
#define min_t(t, a, b) ((t)(a) < (t)(b) ? (t)(a) : (t)(b))
#define swap(a, b) do { __typeof__(a) __t = (a); (a) = (b); (b) = __t; } while (0)

static inline int fls64(u64 x)
{
	return x ? 64 - __builtin_clzll(x) : 0;
}

struct bit_entry {
	u8 version;
	u16 length;
	u16 offset;
};

struct nvkm_bios {
	u8 data[4096];
	u32 size;
	u32 image0_size;
	u32 imaged_addr;
	u32 vfe_fuse_mask;
	u32 vfe_fuse_f32[32];
};

static u8 nvbios_rd08(struct nvkm_bios *b, u32 a)
{
	return a < b->size ? b->data[a] : 0;
}

static u16 nvbios_rd16(struct nvkm_bios *b, u32 a)
{
	if (a + 2 > b->size)
		return 0;
	return (u16)b->data[a] | ((u16)b->data[a + 1] << 8);
}

static u32 nvbios_rd32(struct nvkm_bios *b, u32 a)
{
	if (a + 4 > b->size)
		return 0;
	return (u32)b->data[a] |
	       ((u32)b->data[a + 1] << 8) |
	       ((u32)b->data[a + 2] << 16) |
	       ((u32)b->data[a + 3] << 24);
}

static int bit_entry(struct nvkm_bios *b, u8 type, struct bit_entry *bit)
{
	(void)b;
	if (type == 'C') {
		bit->version = 2;
		bit->length = 0x18;
		bit->offset = 0x40;
		return 0;
	}
	if (type == 'P') {
		bit->version = 2;
		bit->length = 0x24;
		bit->offset = 0x80;
		return 0;
	}
	return -ENOENT;
}
"""


HARNESS_TESTS = r"""
static u32 f32(float v)
{
	u32 u;

	memcpy(&u, &v, sizeof(u));
	return u;
}

static void wr16(struct nvkm_bios *b, u32 off, u16 v)
{
	b->data[off] = v & 0xff;
	b->data[off + 1] = v >> 8;
}

static void wr32(struct nvkm_bios *b, u32 off, u32 v)
{
	b->data[off] = v & 0xff;
	b->data[off + 1] = (v >> 8) & 0xff;
	b->data[off + 2] = (v >> 16) & 0xff;
	b->data[off + 3] = (v >> 24) & 0xff;
}

/*
 * Build a minimal BIT 'C' + 'P' + VFE 3.0 image with:
 *   var 0: FUSE [1600, 2000]
 *   var 1: TEMP [0, 105]
 *   var 2: VOLT [450000, 1125000]
 *   var 3: PROD(var 1, var 2) [0, 50000000]  (clamps T*V at 5e7)
 *
 *   equ 0 (chain -> 1): quad(VOLT): -0.000000002 * V^2 + 0.0045 * V - 800
 *       peaks near V = 1125000 uV (1731 MHz); unclamped at 1440000 uV it
 *       rolls back down to 1533 MHz, reproducing GP104 LUT rollover.
 *   equ 1 (chain -> 2): quad(TEMP): -1.0 * T + 50.0
 *   equ 2 (chain -> 3): quad(FUSE): +0.1 * FUSE
 *   equ 3 (end):        quad(PROD): +0.000001 * PROD
 */
static void build_fixture(struct nvkm_bios *b)
{
	u32 dom = 0x100;
	u32 prog = 0x140;
	u32 vfe = 0x200;
	u8 hsz = 7, vsz = 0x11, vcnt = 4, esz = 0x17, ecnt = 4;
	u32 v, e;

	memset(b, 0, sizeof(*b));
	b->size = sizeof(b->data);

	/* BIT 'C' pointers at 0x40 */
	wr32(b, 0x40 + 0x08, dom);
	wr32(b, 0x40 + 0x0c, prog);

	/* BIT 'P' VFE pointer at 0x80 */
	wr32(b, 0x80 + 0x20, vfe);

	/* Clock Domain Table v1.0: 1 entry (GPC2 = domain 0, prog_last=0) */
	b->data[dom + 0] = 0x10;
	b->data[dom + 1] = 0x06;
	b->data[dom + 2] = 0x09;
	b->data[dom + 3] = 0x01;
	b->data[dom + 6 + 2] = 0x00; /* prog_last = 0 */

	/* Clock Programming Table v1.0: 1 entry pointing to equ 0, max 4000 MHz */
	b->data[prog + 0] = 0x10;
	b->data[prog + 1] = 0x08;
	b->data[prog + 2] = 0x05;
	b->data[prog + 3] = 0x01;
	b->data[prog + 4] = 0x00;
	b->data[prog + 5] = 0x00;
	b->data[prog + 6] = 0x02;
	b->data[prog + 7] = 0x01;
	/* entry 0 at prog + 8: source=FLL, fmax=4000 MHz, vf[0].vfe_idx=0 */
	b->data[prog + 8 + 0] = 0x02;
	wr16(b, prog + 8 + 1, 4000);
	b->data[prog + 8 + 5] = 0x00; /* vfe_idx = 0 */

	/* VFE Table v3.0 */
	b->data[vfe + 0] = 0x30;
	b->data[vfe + 1] = hsz;
	b->data[vfe + 2] = vsz;
	b->data[vfe + 3] = vcnt;
	b->data[vfe + 4] = esz;
	b->data[vfe + 5] = ecnt;

	v = vfe + hsz;
	/* var 0: FUSE [1600, 2000] */
	b->data[v + 0] = NVBIOS_VFE_VAR_FUSE;
	wr32(b, v + 1, f32(1600.0f));
	wr32(b, v + 5, f32(2000.0f));

	/* var 1: TEMP [0, 105] */
	v += vsz;
	b->data[v + 0] = NVBIOS_VFE_VAR_TEMP;
	wr32(b, v + 1, f32(0.0f));
	wr32(b, v + 5, f32(105.0f));

	/* var 2: VOLT [450000, 1125000] */
	v += vsz;
	b->data[v + 0] = NVBIOS_VFE_VAR_VOLT;
	wr32(b, v + 1, f32(450000.0f));
	wr32(b, v + 5, f32(1125000.0f));

	/* var 3: PROD(TEMP, VOLT) [0, 50000000] */
	v += vsz;
	b->data[v + 0] = NVBIOS_VFE_VAR_PROD;
	wr32(b, v + 1, f32(0.0f));
	wr32(b, v + 5, f32(50000000.0f));
	wr32(b, v + 9, 1U | (2U << 8));

	e = vfe + hsz + vcnt * vsz;
	/* equ 0: VOLT negative-curvature parabola peaking at 1125 mV */
	b->data[e + 0] = NVBIOS_VFE_EQU_QUAD;
	b->data[e + 1] = 2; /* var 2 = VOLT */
	b->data[e + 2] = 1; /* next = equ 1 */
	wr32(b, e + 3, f32(-1.0e38f));
	wr32(b, e + 7, f32(1.0e38f));
	wr32(b, e + 11, f32(-800.0f));
	wr32(b, e + 15, f32(0.0045f));
	wr32(b, e + 19, f32(-2.0e-9f));

	/* equ 1: TEMP linear (-T + 50) */
	e += esz;
	b->data[e + 0] = NVBIOS_VFE_EQU_QUAD;
	b->data[e + 1] = 1; /* var 1 = TEMP */
	b->data[e + 2] = 2; /* next = equ 2 */
	wr32(b, e + 3, f32(-1.0e38f));
	wr32(b, e + 7, f32(1.0e38f));
	wr32(b, e + 11, f32(50.0f));
	wr32(b, e + 15, f32(-1.0f));
	wr32(b, e + 19, f32(0.0f));

	/* equ 2: FUSE linear (+0.1 * FUSE) */
	e += esz;
	b->data[e + 0] = NVBIOS_VFE_EQU_QUAD;
	b->data[e + 1] = 0; /* var 0 = FUSE */
	b->data[e + 2] = 3; /* next = equ 3 */
	wr32(b, e + 3, f32(-1.0e38f));
	wr32(b, e + 7, f32(1.0e38f));
	wr32(b, e + 11, f32(0.0f));
	wr32(b, e + 15, f32(0.1f));
	wr32(b, e + 19, f32(0.0f));

	/* equ 3: PROD linear (+1e-6 * PROD) */
	e += esz;
	b->data[e + 0] = NVBIOS_VFE_EQU_QUAD;
	b->data[e + 1] = 3; /* var 3 = PROD */
	b->data[e + 2] = 0xff;
	wr32(b, e + 3, f32(-1.0e38f));
	wr32(b, e + 7, f32(1.0e38f));
	wr32(b, e + 11, f32(0.0f));
	wr32(b, e + 15, f32(1.0e-6f));
	wr32(b, e + 19, f32(0.0f));
}

static void test_voltage_clamping(void)
{
	struct nvkm_bios b;
	u32 khz_min = 0, khz_below = 0, khz_max = 0, khz_above = 0;

	build_fixture(&b);

	/* Above out_range_max (1440 mV > 1125 mV): must stay clamped at 1125 mV */
	assert(nvbios_vfe_gpc_max_khz(&b, 1125000, 40, &khz_max) == 0);
	assert(nvbios_vfe_gpc_max_khz(&b, 1440000, 40, &khz_above) == 0);
	assert(khz_above == khz_max);

	/* Below out_range_min (300 mV < 450 mV): must stay clamped at 450 mV */
	assert(nvbios_vfe_gpc_max_khz(&b, 450000, 40, &khz_min) == 0);
	assert(nvbios_vfe_gpc_max_khz(&b, 300000, 40, &khz_below) == 0);
	assert(khz_below == khz_min);
}

static void test_temp_clamping(void)
{
	struct nvkm_bios b;
	u32 khz_lo = 0, khz_below = 0, khz_hi = 0, khz_above = 0;

	build_fixture(&b);

	assert(nvbios_vfe_gpc_max_khz(&b, 900000, 0, &khz_lo) == 0);
	assert(nvbios_vfe_gpc_max_khz(&b, 900000, -25, &khz_below) == 0);
	assert(khz_below == khz_lo);

	assert(nvbios_vfe_gpc_max_khz(&b, 900000, 105, &khz_hi) == 0);
	assert(nvbios_vfe_gpc_max_khz(&b, 900000, 130, &khz_above) == 0);
	assert(khz_above == khz_hi);
}

static void test_derived_clamping(void)
{
	struct nvkm_bios b;
	u32 khz_clamped = 0;

	build_fixture(&b);

	/*
	 * At V=1000000, T=100: raw PROD = 1e8, but var 3 out_range_max = 5e7.
	 * Expected:
	 *   equ0(1e6) = -800 + 4500 - 2000 = 1700
	 *   equ1(100) = -100 + 50          = -50
	 *   equ2(1600)= 160                = 160
	 *   equ3(5e7) = 50                 = 50   (unclamped would be 100 -> 1910)
	 *   total = 1860 MHz -> 1860000 kHz.
	 */
	assert(nvbios_vfe_gpc_max_khz(&b, 1000000, 100, &khz_clamped) == 0);
	assert(khz_clamped == 1860000);
}

static void test_invalid_bounds_rejected(void)
{
	struct nvkm_bios b;
	u32 khz = 0;
	u32 vfe = 0x200, hsz = 7, vsz = 0x11;

	/* Inverted VOLT bounds (rmin > rmax) must reject */
	build_fixture(&b);
	wr32(&b, vfe + hsz + 2 * vsz + 1, f32(1200000.0f));
	wr32(&b, vfe + hsz + 2 * vsz + 5, f32(450000.0f));
	assert(nvbios_vfe_gpc_max_khz(&b, 900000, 50, &khz) == -EINVAL);

	/* Inverted FUSE bounds (rmin > rmax) must reject */
	build_fixture(&b);
	wr32(&b, vfe + hsz + 0 * vsz + 1, f32(2000.0f));
	wr32(&b, vfe + hsz + 0 * vsz + 5, f32(1600.0f));
	assert(nvbios_vfe_gpc_max_khz(&b, 900000, 50, &khz) == -EINVAL);

	/* Non-finite rmax on TEMP must reject */
	build_fixture(&b);
	wr32(&b, vfe + hsz + 1 * vsz + 5, 0x7f800000U); /* +Inf */
	assert(nvbios_vfe_gpc_max_khz(&b, 900000, 50, &khz) == -EINVAL);

	/* Inverted PROD bounds must reject */
	build_fixture(&b);
	wr32(&b, vfe + hsz + 3 * vsz + 1, f32(50000000.0f));
	wr32(&b, vfe + hsz + 3 * vsz + 5, f32(0.0f));
	assert(nvbios_vfe_gpc_max_khz(&b, 900000, 50, &khz) == -EINVAL);
}

int main(void)
{
	test_voltage_clamping();
	test_temp_clamping();
	test_derived_clamping();
	test_invalid_bounds_rejected();
	puts("PASS nouveau-gp10x-vfe-range-tests");
	return 0;
}
"""


def build_source(mutation: str | None) -> str:
    hdr = (ROOT / "drivers/gpu/drm/nouveau/include/nvkm/subdev/bios/vfe.h").read_text()
    src = (ROOT / "drivers/gpu/drm/nouveau/nvkm/subdev/bios/vfe.c").read_text()

    if mutation is not None:
        old, new = MUTATIONS[mutation]
        if old not in src:
            raise SystemExit(f"mutation {mutation!r} anchor not found")
        src = src.replace(old, new, 1)

    hdr_lines = [l for l in hdr.splitlines() if not l.startswith("#include <linux/")]
    src_lines = [
        l for l in src.splitlines()
        if not l.startswith("#include <linux/") and not l.startswith("#include <subdev/")
    ]
    return "\n".join([
        HARNESS_HEAD,
        "\n".join(hdr_lines),
        "\n".join(src_lines),
        HARNESS_TESTS,
    ])


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--cc", default="clang")
    ap.add_argument("--mutate", choices=sorted(MUTATIONS), default=None)
    ap.add_argument("--out", default="/tmp/nouveau-gp10x-vfe-range-tests")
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
