#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Compare GP10x VFE integer arithmetic with normal host binary32 operations."""

import argparse
from pathlib import Path
import subprocess

ROOT = Path(__file__).resolve().parents[2]

HEADER = r"""
#include <assert.h>
#include <errno.h>
#include <float.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef uint8_t u8;
typedef uint32_t u32;
typedef uint64_t u64;
typedef int32_t s32;
typedef int64_t s64;
#define S32_MIN INT32_MIN
#define S32_MAX INT32_MAX
#define BIT(n) (1U << (n))
#define BIT_ULL(n) (1ULL << (n))
#define fls64(x) ((x) ? 64 - __builtin_clzll(x) : 0)
#define swap(a, b) do { __typeof__(a) t = (a); (a) = (b); (b) = t; } while (0)

struct nvkm_bios { u8 equ[23]; };
static u8 nvbios_rd08(struct nvkm_bios *b, u32 off)
{
	assert(off < sizeof(b->equ));
	return b->equ[off];
}

static u32 nvbios_rd32(struct nvkm_bios *b, u32 off)
{
	u32 value = 0;
	for (int i = 0; i < 4; i++)
		value |= (u32)nvbios_rd08(b, off + i) << (8 * i);
	return value;
}
"""

TESTS = r"""
static u32 bits(float f)
{
	u32 v;
	memcpy(&v, &f, sizeof(v));
	return v;
}

static void coefficient(struct nvkm_bios *b, u32 off, float f)
{
	for (int i = 0; i < 4; i++)
		b->equ[off + i] = bits(f) >> (8 * i);
}

static void test_temperature(void)
{
	struct nvkm_bios bios = { .equ = { NVBIOS_VFE_EQU_QUAD, 0, 0xff } };
	const float base = 0x1.c203d6p+11f, slope = -0.003f;
	bool valid = true;
	u32 result, temp = nvbios_f32_from_s64(40);

	/* Just below a whole GPC2 MHz after the temperature correction. */
	coefficient(&bios, 7, 5000.0f);
	coefficient(&bios, 11, base);
	coefficient(&bios, 15, slope);
	assert(!nvbios_vfe_eval_equ(&bios, 0, sizeof(bios.equ), 1, 0,
				    &temp, &valid, 1, 0, &result));
	assert(nvbios_f32_to_s32(result) == 3599);
	assert(result == bits(base + slope * 40.0f));
}

int main(void)
{
	_Static_assert(sizeof(float) == 4 && FLT_RADIX == 2 && FLT_MANT_DIG == 24,
		       "binary32 required");
	test_temperature();
	assert(nvbios_f32_from_s64(INT64_MIN) == bits(-0x1p63f));
	assert(nvbios_f32_from_s64(INT64_MAX) == bits(0x1p63f));
	for (int i = -7; i <= 7; i++) {
		s64 v = (1LL << 24) + i;
		assert(nvbios_f32_from_s64(v) == bits((float)v));
		assert(nvbios_f32_from_s64(-v) == bits((float)-v));
	}
	assert(nvbios_f32_mul(bits(0.00001f), bits(720896.0f)) == bits(0.00001f * 720896.0f));

	/* Exact cancellation, carry and both sides of half a unit in the last place. */
	for (int shift = 0; shift <= 30; shift++) {
		for (int i = -32; i <= 32; i++) {
			float a = 1.0f + i * 0x1p-23f;
			float b = (1.0f - i * 0x1p-23f) / (1U << shift);
			assert(nvbios_f32_add(bits(a), bits(b)) == bits(a + b));
			assert(nvbios_f32_add(bits(-b), bits(a)) == bits(a - b));
			assert(nvbios_f32_mul(bits(a), bits(-b)) == bits(a * -b));
		}
	}
	puts("PASS GP10x VFE rounding");
}
"""


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    source = (ROOT / "drivers/gpu/drm/nouveau/nvkm/subdev/bios/vfe.c").read_text()
    code = source[source.index("#define NVBIOS_VFE_MAX_VARS"):
                  source.index("static int\nnvbios_clk_prog_gpc_vfe(")]
    src = args.out / "vfe.c"
    src.write_text(HEADER + code + TESTS)
    for cc in ("gcc", "clang"):
        exe = args.out / f"vfe-{cc}"
        subprocess.run([cc, "-std=gnu11", "-O2", "-Wall", "-Wextra", "-Werror",
                        "-ffp-contract=off", "-fsanitize=address,undefined",
                        "-fno-sanitize-recover=all", str(src), "-o", str(exe)], check=True)
        subprocess.run([str(exe)], check=True)


if __name__ == "__main__":
    main()
