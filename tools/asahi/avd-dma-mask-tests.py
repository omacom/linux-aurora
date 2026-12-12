#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Check AVD DMA mask derivation and instruction-stream addressability limits.

Compiles the production avd_dma_mask() from avd-drv.c together with the
production address-encoding helpers from avd-inst.h and verifies that:

- LSR open-backend decoders derive 39 bits from push_comp()'s u32 word of
  (addr + offset) >> 7, narrowed by any smaller DART aperture;
- non-LSR open-backend decoders derive 45 bits from AVD_OP_CODED_DATA_ADDR's
  13-bit high field above the 32-bit low word, narrowed by the DART aperture;
- Apple-backend decoders derive their mask from hw->dma_addr_bits and/or the
  attached IOMMU's enforced aperture (42 bits on T6040/T6041 dart-avd0) and
  refuse to guess when neither is available;
- every boundary address within the derived mask encodes losslessly, and any
  address above an encoding ceiling sets ctx->job.overflow.

With --ref the pre-fix avd_probe() mask expression and avd-inst.h encodings of
that revision are compiled instead (the negative control).
"""
from pathlib import Path
import argparse
import re
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
DRV = 'drivers/media/platform/apple/avd/avd-drv.c'
INST = 'drivers/media/platform/apple/avd/avd-inst.h'

PRELUDE = r'''
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef uint8_t u8;
typedef uint32_t u32;
typedef uint64_t u64;
typedef uint64_t dma_addr_t;

#define BIT(n) (1U << (n))
#define BIT_ULL(n) (1ULL << (n))
#define U32_MAX UINT32_MAX
#define GENMASK(h, l) ((UINT32_MAX >> (31 - (h))) & (UINT32_MAX << (l)))
#define FIELD_PREP(mask, val) (((u32)(val) << __builtin_ctz(mask)) & (mask))
#define DMA_BIT_MASK(n) (((n) == 64) ? ~0ULL : ((1ULL << (n)) - 1))
#define min_t(type, x, y) ({ type __x = (x); type __y = (y); __x < __y ? __x : __y; })

#define AVD_QUIRK_LSR BIT(0)
#define AVD_MAX_INST 512

struct iommu_domain_geometry {
	dma_addr_t aperture_start;
	dma_addr_t aperture_end;
	bool force_aperture;
};

struct iommu_domain {
	struct iommu_domain_geometry geometry;
};

struct avd_apple_hw {
	u8 dma_addr_bits;
};

struct avd_variant {
	const struct avd_apple_hw *apple;
	u32 quirks;
};

struct avd_dev {
	const struct avd_variant *variant;
};

struct avd_segment {
	u32 instructions[AVD_MAX_INST];
	unsigned int num;
};

struct avd_job {
	struct avd_segment *segments;
	unsigned int num;
	unsigned int max;
	bool overflow;
};

struct avd_ctx {
	struct avd_dev *dev;
	struct avd_job job;
};
'''

LEGACY_CODED_HELPER = r'''
static inline void push_coded_data(struct avd_ctx *ctx, dma_addr_t addr,
				   u32 flags)
{
	push(ctx, AVD_OP_CODED_DATA | flags |
	     AVD_OP_CODED_DATA_ADDR((u32)(addr >> 32)));
	push(ctx, (u32)(addr & 0xffffffff));
}
'''

MAIN = r'''
#define CHECK(cond, msg) do { \
	if (!(cond)) { \
		printf("FAIL line %d: %s\n", __LINE__, (msg)); \
		failures++; \
	} \
} while (0)

int main(void)
{
	int failures = 0;
	struct avd_apple_hw borage_hw = { .dma_addr_bits = 0 };
	struct avd_apple_hw narrow_hw = { .dma_addr_bits = 39 };
	struct avd_apple_hw wide_hw = { .dma_addr_bits = 48 };
	struct avd_apple_hw invalid_hw = { .dma_addr_bits = 65 };
	struct avd_variant lsr = { .quirks = AVD_QUIRK_LSR };
	struct avd_variant modern = { .quirks = 0 };
	struct avd_variant borage = { .apple = &borage_hw };
	struct avd_variant narrow = { .apple = &narrow_hw };
	struct avd_variant wide = { .apple = &wide_hw };
	struct avd_variant invalid = { .apple = &invalid_hw };
	struct iommu_domain dart32 = {
		.geometry = { .aperture_end = DMA_BIT_MASK(32), .force_aperture = true },
	};
	struct iommu_domain dart36 = {
		.geometry = { .aperture_end = DMA_BIT_MASK(36), .force_aperture = true },
	};
	struct iommu_domain dart42 = {
		.geometry = { .aperture_end = DMA_BIT_MASK(42), .force_aperture = true },
	};
	struct iommu_domain dart48 = {
		.geometry = { .aperture_end = DMA_BIT_MASK(48), .force_aperture = true },
	};
	struct iommu_domain empty = {
		.geometry = { .aperture_end = 0, .force_aperture = true },
	};
	struct avd_segment seg;
	struct avd_dev dev = { .variant = &lsr };
	struct avd_ctx ctx = {
		.dev = &dev,
		.job = { .segments = &seg, .max = 1 },
	};
	u32 offsets[4] = { 0, 0x80, 0x100, 0x180 };
	u32 zero_offsets[4] = { 0, 0, 0, 0 };
	u64 mask;

	/* Open backend + AVD_QUIRK_LSR: 39-bit compressed-plane ceiling. */
	mask = avd_dma_mask(&lsr, false, NULL);
	CHECK(mask == DMA_BIT_MASK(39), "LSR mask must be 39 bits (push_comp >> 7)");
	CHECK(avd_dma_mask(&lsr, false, &dart32) == DMA_BIT_MASK(32),
	      "LSR + 32-bit DART must narrow to 32 bits");
	CHECK(avd_dma_mask(&lsr, false, &dart36) == DMA_BIT_MASK(36),
	      "LSR + 36-bit DART must narrow to 36 bits");
	CHECK(avd_dma_mask(&lsr, false, &dart42) == DMA_BIT_MASK(39),
	      "LSR + 42-bit DART must clamp to 39-bit encoding");

	/* Open backend without LSR: 45-bit AVD_OP_CODED_DATA_ADDR ceiling. */
	mask = avd_dma_mask(&modern, false, NULL);
	CHECK(mask == DMA_BIT_MASK(45),
	      "non-LSR mask must be 45 bits (AVD_OP_CODED_DATA_ADDR)");
	CHECK(avd_dma_mask(&modern, false, &dart42) == DMA_BIT_MASK(42),
	      "non-LSR + 42-bit DART must narrow to 42 bits");
	CHECK(avd_dma_mask(&modern, false, &dart48) == DMA_BIT_MASK(45),
	      "non-LSR + 48-bit DART must clamp to 45-bit coded-data encoding");
	CHECK(avd_dma_mask(&modern, false, &empty) == 0,
	      "empty enforced aperture must fail with mask 0");

	/* Apple backend: derived from DART aperture and/or hw->dma_addr_bits. */
	CHECK(avd_dma_mask(&borage, true, &dart42) == DMA_BIT_MASK(42),
	      "Apple backend + 42-bit DART must derive 42 bits");
	CHECK(avd_dma_mask(&borage, true, NULL) == 0,
	      "Apple backend with neither wire width nor aperture must not guess");
	CHECK(avd_dma_mask(&narrow, true, &dart42) == DMA_BIT_MASK(39),
	      "Apple backend narrow wire width must win over 42-bit DART");
	CHECK(avd_dma_mask(&wide, true, &dart42) == DMA_BIT_MASK(42),
	      "Apple backend wide wire width must clamp to 42-bit DART");
	CHECK(avd_dma_mask(&invalid, true, &dart42) == 0,
	      "Apple backend width > 64 must be rejected");

	/* Addressability checks: LSR compressed plane (39 bits) & addr (40 bits). */
	memset(&seg, 0, sizeof(seg));
	ctx.job.overflow = false;
	push_comp(&ctx, (DMA_BIT_MASK(39) & ~0x7fULL) - 0x180, offsets);
	CHECK(!ctx.job.overflow && seg.num == 4 && seg.instructions[3] == U32_MAX,
	      "39-bit max LSR compressed-plane address must encode losslessly");

	memset(&seg, 0, sizeof(seg));
	ctx.job.overflow = false;
	push_comp(&ctx, BIT_ULL(39), zero_offsets);
	CHECK(ctx.job.overflow, "LSR compressed-plane >= 2^39 must set overflow");

	memset(&seg, 0, sizeof(seg));
	ctx.job.overflow = false;
	push_address(&ctx, DMA_BIT_MASK(40) & ~0xffULL);
	CHECK(!ctx.job.overflow && seg.num == 1 && seg.instructions[0] == U32_MAX,
	      "40-bit max LSR address must encode losslessly");

	memset(&seg, 0, sizeof(seg));
	ctx.job.overflow = false;
	push_address(&ctx, BIT_ULL(40));
	CHECK(ctx.job.overflow, "LSR address >= 2^40 must set overflow");

	/* Addressability checks: AVD_OP_CODED_DATA (45 bits) & non-LSR 64-bit. */
	dev.variant = &modern;
	memset(&seg, 0, sizeof(seg));
	ctx.job.overflow = false;
	push_coded_data(&ctx, DMA_BIT_MASK(45), 0);
	CHECK(!ctx.job.overflow && seg.num == 2 &&
	      seg.instructions[0] == (AVD_OP_CODED_DATA | AVD_OP_CODED_DATA_ADDR(0x1fff)) &&
	      seg.instructions[1] == U32_MAX,
	      "45-bit max coded-data address must encode losslessly");

	memset(&seg, 0, sizeof(seg));
	ctx.job.overflow = false;
	push_coded_data(&ctx, BIT_ULL(45), 0);
	CHECK(ctx.job.overflow, "coded-data address >= 2^45 must set overflow");

	memset(&seg, 0, sizeof(seg));
	ctx.job.overflow = false;
	push_address(&ctx, 0x123456789abcdef0ULL);
	CHECK(!ctx.job.overflow && seg.num == 2 &&
	      seg.instructions[0] == 0x9abcdef0U &&
	      seg.instructions[1] == 0x12345678U,
	      "non-LSR push_address must preserve full 64-bit address");

	printf("%s\n", failures ? "FAILED" : "ok");
	return failures ? 1 : 0;
}
'''


def read(ref, path):
    if ref:
        return subprocess.check_output(
            ['git', '-C', str(ROOT), 'show', f'{ref}:{path}'], text=True)
    return (ROOT / path).read_text()


def extract_dma_mask(drv_source):
    match = re.search(r'^static u64 avd_dma_mask\(.*?^}\n', drv_source, re.M | re.S)
    if match:
        return match.group(0)
    old = re.search(
        r'dma_set_mask_and_coherent\(avd->dev,\s*(DMA_BIT_MASK\(.*?\))\);',
        drv_source, re.S)
    if not old:
        sys.exit('neither avd_dma_mask() nor dma_set_mask_and_coherent() found')
    expr = old.group(1)
    expr = expr.replace('avd_backend_is_apple(avd)', 'apple_backend')
    expr = expr.replace('avd->variant', 'variant')
    return (
        'static u64 avd_dma_mask(const struct avd_variant *variant,\n'
        '                        bool apple_backend,\n'
        '                        const struct iommu_domain *domain)\n'
        '{\n'
        '    (void)domain;\n'
        f'    return {expr};\n'
        '}\n'
    )


def strip_inst(inst_source):
    inst = re.sub(r'^#include.*\n', '', inst_source, flags=re.M)
    inst = re.sub(r'^#ifdef DEBUG_INST.*$', '#endif\n', inst, flags=re.S | re.M)
    return inst


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--ref', help='test the DMA mask logic of this revision instead')
    args = parser.parse_args()

    drv = read(args.ref, DRV)
    inst = strip_inst(read(args.ref, INST))
    dma_fn = extract_dma_mask(drv)
    extra = '' if 'push_coded_data(' in inst else LEGACY_CODED_HELPER

    code = PRELUDE + inst + extra + '\n' + dma_fn + MAIN
    with tempfile.TemporaryDirectory(prefix='avd-dma-mask-') as tmp:
        src = Path(tmp) / 'test.c'
        binary = Path(tmp) / 'test'
        src.write_text(code)
        subprocess.run(['cc', '-std=gnu11', '-Wall', '-Wextra', '-Werror', '-O2',
                        str(src), '-o', str(binary)], check=True)
        res = subprocess.run([str(binary)])
        sys.exit(res.returncode)


if __name__ == '__main__':
    main()
