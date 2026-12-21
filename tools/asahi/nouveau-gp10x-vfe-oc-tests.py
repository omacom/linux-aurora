#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Host tests for GP10x VBIOS VFE 3.0 factory OC delta and precision."""

import argparse
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]


MUTATIONS = {
    "drop-factory-delta": (
        "\tdelta_khz = nvbios_vfe_gpc_factory_delta_khz(bios);",
        "\t(void)nvbios_vfe_gpc_factory_delta_khz(bios);\n\tdelta_khz = 0;",
    ),
    "apply-delta-before-fmax": (
        "\tif (fmax_mhz && khz > (s64)fmax_mhz * 1000LL)\n"
        "\t\tkhz = (s64)fmax_mhz * 1000LL;\n\n"
        "\tdelta_khz = nvbios_vfe_gpc_factory_delta_khz(bios);\n"
        "\tkhz += delta_khz;",
        "\tdelta_khz = nvbios_vfe_gpc_factory_delta_khz(bios);\n"
        "\tkhz += delta_khz;\n"
        "\tif (fmax_mhz && khz > (s64)fmax_mhz * 1000LL)\n"
        "\t\tkhz = (s64)fmax_mhz * 1000LL;",
    ),
    "drop-delta-range-check": (
        "\tif (delta_khz < -500000 || delta_khz > 500000)\n\t\treturn 0;",
        "\t/* mutated: drop delta range check */",
    ),
    "drop-delta-bounds-check": (
        "\tif (!tbl || !nvbios_vfe_range_ok(bios, tbl, 0x06))\n"
        "\t\treturn 0;",
        "\tif (!tbl)\n\t\treturn 0;",
    ),
    "drop-multi-image-bounds": (
        "\t} else if (bios->imaged_addr && offset >= bios->image0_size) {\n"
        "\t\tstart = (u64)(offset - bios->image0_size) + bios->imaged_addr;\n"
        "\t}",
        "\t}\n\t/* mutated: ignore multi-image translation */",
    ),
    "truncate-mhz-before-khz": (
        "\tkhz = nvbios_f32_to_s32(nvbios_f32_mul(f2_f32, 0x447a0000U));",
        "\tkhz = (s64)mhz2 * 1000LL;",
    ),
    "coarse-min-uv-search": (
        "\twhile (hi - lo > 1U) {",
        "\twhile (hi - lo > 6250U) {",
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
	u16 bit_p_len;
	bool strict_bounds;
	u32 vfe_fuse_mask;
	u32 vfe_fuse_f32[32];
};

static u32 nvbios_xlate(struct nvkm_bios *b, u32 a)
{
	if (a >= b->image0_size && b->imaged_addr) {
		a -= b->image0_size;
		a += b->imaged_addr;
	}
	return a;
}

static u8 nvbios_rd08(struct nvkm_bios *b, u32 a)
{
	a = nvbios_xlate(b, a);
	if (b->strict_bounds)
		assert(a < b->size);
	return a < b->size ? b->data[a] : 0;
}

static u16 nvbios_rd16(struct nvkm_bios *b, u32 a)
{
	a = nvbios_xlate(b, a);
	if (b->strict_bounds)
		assert(a + 2 <= b->size);
	if (a + 2 > b->size)
		return 0;
	return (u16)b->data[a] | ((u16)b->data[a + 1] << 8);
}

static u32 nvbios_rd32(struct nvkm_bios *b, u32 a)
{
	a = nvbios_xlate(b, a);
	if (b->strict_bounds)
		assert(a + 4 <= b->size);
	if (a + 4 > b->size)
		return 0;
	return (u32)b->data[a] |
	       ((u32)b->data[a + 1] << 8) |
	       ((u32)b->data[a + 2] << 16) |
	       ((u32)b->data[a + 3] << 24);
}

static int bit_entry(struct nvkm_bios *b, u8 type, struct bit_entry *bit)
{
	if (type == 'C') {
		bit->version = 2;
		bit->length = 0x18;
		bit->offset = 0x40;
		return 0;
	}
	if (type == 'P') {
		bit->version = 2;
		bit->length = b->bit_p_len ? b->bit_p_len : 0x9c;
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

static void wr08(struct nvkm_bios *b, u32 a, u8 v)
{
	b->data[a] = v;
}

static void wr16(struct nvkm_bios *b, u32 a, u16 v)
{
	b->data[a] = v & 0xff;
	b->data[a + 1] = v >> 8;
}

static void wr32(struct nvkm_bios *b, u32 a, u32 v)
{
	b->data[a] = v & 0xff;
	b->data[a + 1] = (v >> 8) & 0xff;
	b->data[a + 2] = (v >> 16) & 0xff;
	b->data[a + 3] = (v >> 24) & 0xff;
}

/*
 * Build a minimal Pascal BIT 'C' + 'P' VFE fixture:
 *   f(uv) = 1569.75 + 0.002 * uv MHz (so at 950000 uV -> 3469.75 MHz)
 *   fmax_mhz = 3822 MHz
 *   Optional factory OC table at 0x400 with +102000 kHz for domain 0.
 */
static void build_fixture(struct nvkm_bios *b, bool with_oc, s32 delta_khz)
{
	u32 bit_c = 0x40;
	u32 bit_p = 0x80;
	u32 cdom = 0x140;
	u32 cprog = 0x180;
	u32 vfe = 0x200;
	u32 oc = 0x400;
	u8 vhsz = 7, vsz = 0x11, vcnt = 1, esz = 0x18, ecnt = 1;
	u32 vbase = vfe + vhsz;
	u32 ebase = vbase + vcnt * vsz;

	memset(b, 0, sizeof(*b));
	b->size = 0x500;
	b->bit_p_len = 0x9c;

	/* BIT 'C' pointers: clock domains (+0x08), clock programming (+0x0c) */
	wr32(b, bit_c + 0x08, cdom);
	wr32(b, bit_c + 0x0c, cprog);

	/* Clock domain table v1.0: 1 entry (GPC2CLK = domain 0, prog_last=0) */
	wr08(b, cdom + 0x00, 0x10);
	wr08(b, cdom + 0x01, 0x06);
	wr08(b, cdom + 0x02, 0x09);
	wr08(b, cdom + 0x03, 0x01);
	wr08(b, cdom + 0x06 + 0x02, 0x00); /* prog_last = 0 */

	/* Clock programming table v1.0: 1 entry, fmax_mhz = 3822, vfe_idx = 0 */
	wr08(b, cprog + 0x00, 0x10);
	wr08(b, cprog + 0x01, 0x08);
	wr08(b, cprog + 0x02, 0x05);
	wr08(b, cprog + 0x03, 0x01);
	wr08(b, cprog + 0x04, 0x00);
	wr08(b, cprog + 0x05, 0x00);
	wr08(b, cprog + 0x06, 0x02);
	wr08(b, cprog + 0x07, 0x01);
	wr08(b, cprog + 0x08 + 0x00, 0x02); /* source = FLL */
	wr16(b, cprog + 0x08 + 0x01, 3822); /* fmax_mhz */
	wr08(b, cprog + 0x08 + 0x05, 0x00); /* vfe_idx */

	/* BIT 'P' pointers: VFE (+0x20), optional factory OC (+0x98) */
	wr32(b, bit_p + 0x20, vfe);
	wr32(b, bit_p + 0x98, with_oc ? oc : 0);

	/* VFE 3.0 header */
	wr08(b, vfe + 0x00, 0x30);
	wr08(b, vfe + 0x01, vhsz);
	wr08(b, vfe + 0x02, vsz);
	wr08(b, vfe + 0x03, vcnt);
	wr08(b, vfe + 0x04, esz);
	wr08(b, vfe + 0x05, ecnt);

	/* Var 0: VOLTAGE [450000, 1200000] */
	wr08(b, vbase + 0x00, NVBIOS_VFE_VAR_VOLT);
	wr32(b, vbase + 0x01, f32(450000.0f));
	wr32(b, vbase + 0x05, f32(1200000.0f));

	/* Equ 0: QUAD f(uv) = 1569.75 + 0.002 * uv */
	wr08(b, ebase + 0x00, NVBIOS_VFE_EQU_QUAD);
	wr08(b, ebase + 0x01, 0x00);
	wr08(b, ebase + 0x02, 0xff);
	wr32(b, ebase + 0x03, f32(0.0f));
	wr32(b, ebase + 0x07, f32(5000.0f));
	wr32(b, ebase + 0x0b, f32(1569.75f));
	wr32(b, ebase + 0x0f, f32(0.002f));
	wr32(b, ebase + 0x13, f32(0.0f));

	if (with_oc) {
		wr08(b, oc + 0x00, 0x10);
		wr08(b, oc + 0x01, 0x06);
		wr08(b, oc + 0x02, 0x05);
		wr08(b, oc + 0x03, 0x02);
		wr08(b, oc + 0x04, 0x05);
		wr08(b, oc + 0x05, 0x02);
		wr08(b, oc + 0x06, 0x01); /* type 1 = static kHz */
		wr32(b, oc + 0x07, (u32)delta_khz);
	}
}

static void test_sub_mhz_precision_and_delta(void)
{
	struct nvkm_bios b;
	u32 khz = 0;

	/* Without OC: 1569.75 + 0.002 * 950000 = 3469.75 MHz -> 3469750 kHz */
	build_fixture(&b, false, 0);
	assert(nvbios_vfe_gpc_max_khz(&b, 950000, 82, &khz) == 0);
	assert(khz == 3469750);

	/* With +102 MHz factory OC: 3469750 + 102000 = 3571750 kHz */
	build_fixture(&b, true, 102000);
	assert(nvbios_vfe_gpc_max_khz(&b, 950000, 82, &khz) == 0);
	assert(khz == 3571750);

	/* Above fmax (1200000 uV -> 3969.75 MHz): clamp to 3822 MHz BEFORE +102 MHz */
	assert(nvbios_vfe_gpc_max_khz(&b, 1200000, 82, &khz) == 0);
	assert(khz == 3924000);

	/* Negative factory delta (-25000 kHz) is also supported */
	build_fixture(&b, true, -25000);
	assert(nvbios_vfe_gpc_max_khz(&b, 950000, 82, &khz) == 0);
	assert(khz == 3444750);
}

static void test_malformed_oc_table_ignored(void)
{
	struct nvkm_bios b;
	u32 khz = 0;

	/* Out-of-range delta (> 500 MHz) must be ignored */
	build_fixture(&b, true, 600000);
	assert(nvbios_vfe_gpc_max_khz(&b, 950000, 82, &khz) == 0);
	assert(khz == 3469750);

	/* Out-of-range negative delta (< -500 MHz) must be ignored */
	build_fixture(&b, true, -600000);
	assert(nvbios_vfe_gpc_max_khz(&b, 950000, 82, &khz) == 0);
	assert(khz == 3469750);

	/* Unsupported entry type (0x02) must be ignored */
	build_fixture(&b, true, 102000);
	wr08(&b, 0x406, 0x02);
	assert(nvbios_vfe_gpc_max_khz(&b, 950000, 82, &khz) == 0);
	assert(khz == 3469750);

	/* Short BIT 'P' entry (< 0x9c) must not read +0x98 */
	build_fixture(&b, true, 102000);
	b.bit_p_len = 0x54;
	assert(nvbios_vfe_gpc_max_khz(&b, 950000, 82, &khz) == 0);
	assert(khz == 3469750);

	/* Truncated ROM where tbl points beyond bios->size must not read OOB */
	build_fixture(&b, true, 102000);
	wr32(&b, 0x80 + 0x98, 0x4fe);
	b.strict_bounds = true;
	assert(nvbios_vfe_gpc_max_khz(&b, 950000, 82, &khz) == 0);
	assert(khz == 3469750);

	/*
	 * Multi-image ROM: raw tbl (0x380) + 11 <= bios->size (0x500), but
	 * after translating via image0_size (0x300) -> imaged_addr (0x478) the
	 * header sits at 0x4f8..0x4fd and the 5-byte domain 0 entry at
	 * 0x4fe..0x502 overflows bios->size (0x500). Must reject cleanly
	 * without any OOB read.
	 */
	build_fixture(&b, false, 0);
	b.image0_size = 0x300;
	b.imaged_addr = 0x478;
	wr32(&b, 0x80 + 0x98, 0x380);
	wr08(&b, 0x4f8 + 0x00, 0x10);
	wr08(&b, 0x4f8 + 0x01, 0x06);
	wr08(&b, 0x4f8 + 0x02, 0x05);
	wr08(&b, 0x4f8 + 0x03, 0x01);
	wr08(&b, 0x4f8 + 0x06, 0x01);
	b.strict_bounds = true;
	assert(nvbios_vfe_gpc_max_khz(&b, 950000, 82, &khz) == 0);
	assert(khz == 3469750);

	/* Multi-image ROM where translated OC table fits cleanly must parse */
	build_fixture(&b, false, 0);
	b.size = 0x600;
	b.image0_size = 0x300;
	b.imaged_addr = 0x400;
	/* Raw 0x380 translates to 0x480..0x48b inside 0x600 */
	wr32(&b, 0x80 + 0x98, 0x380);
	wr08(&b, 0x480 + 0x00, 0x10);
	wr08(&b, 0x480 + 0x01, 0x06);
	wr08(&b, 0x480 + 0x02, 0x05);
	wr08(&b, 0x480 + 0x03, 0x01);
	wr08(&b, 0x480 + 0x06, 0x01);
	wr32(&b, 0x480 + 0x07, 102000U);
	b.strict_bounds = true;
	assert(nvbios_vfe_gpc_max_khz(&b, 950000, 82, &khz) == 0);
	assert(khz == 3571750);
}

static void test_min_uv_1uv_precision(void)
{
	struct nvkm_bios b;
	u32 req_uv = 0;

	/*
	 * With +102 MHz OC:
	 *   f(uv) = 1671750 + 2 * uv kHz (slope 2 kHz/uV -> 2 MHz/mV)
	 *   target = 3569062 kHz (NDIV=141 = 1784.53 MHz core)
	 *   exact threshold: (3569062 - 1671750) / 2 = 948656 uV (< 950000 uV).
	 * A coarse 6250 uV binary search on [706250, 1050000] stops at
	 * hi = 953319 uV (> 950000 uV), forcing a 25 mV PWM step to 975 mV.
	 */
	build_fixture(&b, true, 102000);
	assert(nvbios_vfe_gpc_min_uv(&b, 3569062, 82, 706250, 1050000,
				     &req_uv) == 0);
	assert(req_uv <= 950000);
	assert(req_uv >= 948656);

	/* Returned voltage must still satisfy nvbios_vfe_gpc_max_khz() */
	{
		u32 verify_khz = 0;

		assert(nvbios_vfe_gpc_max_khz(&b, req_uv, 82, &verify_khz) == 0);
		assert(verify_khz >= 3569062);
	}
}

int main(void)
{
	test_sub_mhz_precision_and_delta();
	test_malformed_oc_table_ignored();
	test_min_uv_1uv_precision();
	puts("PASS nouveau-gp10x-vfe-oc-tests");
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
    ap.add_argument("--out", default="/tmp/nouveau-gp10x-vfe-oc-tests")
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
