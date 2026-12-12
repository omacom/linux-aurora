#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Exercise the PCIe-C 32-bit IOVA selection and MSI doorbell clamp helpers.

Extracts the real helpers from drivers/iommu/apple-dart.c and runs them on the
DT DMA window combinations used across Apple Silicon PCIe-C tunnel DARTs.
"""
import argparse
from pathlib import Path
import re
import resource
import subprocess


FUNCTIONS = (
    'apple_dart_dma_window',
    'apple_dart_dma_window_fits_32bit',
    'apple_dart_pciec_iova32',
    'apple_dart_pciec_clamp_doorbell',
)


def extract_function(text, name):
    match = re.search(rf'^static [^\n]*\b{re.escape(name)}\(', text, re.M)
    if not match:
        raise RuntimeError(f'production helper {name} not found')
    start = text.index('{', match.start())
    end, depth = start + 1, 1
    while depth:
        depth += (text[end] == '{') - (text[end] == '}')
        end += 1
    return text[match.start():end]


PREFIX = r'''
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef uint32_t u32;
typedef uint64_t u64;
typedef uint64_t dma_addr_t;

#define SZ_16K 0x4000ULL
#define SZ_4G 0x100000000ULL
#define DMA_BIT_MASK(n) (((n) == 64) ? ~0ULL : ((1ULL << (n)) - 1ULL))
#define check_add_overflow(a, b, d) __builtin_add_overflow((a), (b), (d))

struct device_node {
	bool has_range;
	u64 range[2];
	int range_err;
	bool has_offset;
	u64 offset;
	int offset_err;
};

static int of_property_read_u64_array(const struct device_node *np,
				      const char *name, u64 *out, size_t sz)
{
	assert(!strcmp(name, "apple,dma-range"));
	assert(sz == 2);
	if (np->range_err)
		return np->range_err;
	if (!np->has_range)
		return -EINVAL;
	out[0] = np->range[0];
	out[1] = np->range[1];
	return 0;
}

static const char *machine_compat;

static __attribute__((unused)) bool of_machine_is_compatible(const char *compat)
{
	return machine_compat && !strcmp(machine_compat, compat);
}

static int of_property_read_u64(const struct device_node *np,
				const char *name, u64 *out)
{
	assert(!strcmp(name, "apple,dma-offset"));
	if (np->offset_err)
		return np->offset_err;
	if (!np->has_offset)
		return -EINVAL;
	*out = np->offset;
	return 0;
}
'''

CASES = r'''
static void check_iova32(const char *name, const char *compat,
			 const struct device_node *np, bool expected)
{
	bool got;

	machine_compat = compat;
	got = apple_dart_pciec_iova32(np);

	if (got != expected) {
		fprintf(stderr, "iova32 case %s (%s): got %d expected %d\n",
			name, compat ? compat : "<none>", got, expected);
		assert(got == expected);
	}
}

static void check_clamp(const char *name, dma_addr_t dma_min,
			dma_addr_t dma_max, u32 pgsize,
			int expected_ret, dma_addr_t expected_max)
{
	dma_addr_t got_max = dma_max;
	int ret = apple_dart_pciec_clamp_doorbell(dma_min, &got_max, pgsize);

	if (ret != expected_ret || (!ret && got_max != expected_max)) {
		fprintf(stderr,
			"clamp case %s: ret=%d (exp %d) max=0x%llx (exp 0x%llx)\n",
			name, ret, expected_ret,
			(unsigned long long)got_max,
			(unsigned long long)expected_max);
		assert(ret == expected_ret);
		if (!ret)
			assert(got_max == expected_max);
	}
}

int main(void)
{
	/* T8112 apciec0: lower 2 GiB DMA window, no offset -> 32-bit. */
	const struct device_node t8112_apciec0 = {
		.has_range = true,
		.range = { 0x4000ULL, 0x7fffc000ULL },
	};
	/* T8112 apciec1: upper 2 GiB minus doorbell page -> 32-bit. */
	const struct device_node t8112_apciec1 = {
		.has_range = true,
		.range = { 0x80000000ULL, 0x7fffc000ULL },
	};
	/* T600x apciec0..3: ADT vm-size 0xffe00000, reserve 0x4000..0x80000000 -> 32-bit. */
	const struct device_node t600x_apciec = {
		.has_range = true,
		.range = { 0x80000000ULL, 0x7fe00000ULL },
	};
	/* Legacy T600x DTB: full 4 GiB range -> 32-bit, then clamped below doorbell. */
	const struct device_node t600x_legacy = {
		.has_range = true,
		.range = { 0x0ULL, 0x100000000ULL },
	};
	/* T602x apciec0..3: 32-bit bus range aliased at 1 TiB -> 42-bit. */
	const struct device_node t602x_apciec = {
		.has_range = true,
		.range = { 0x80000000ULL, 0x80000000ULL },
		.has_offset = true,
		.offset = 0x10000000000ULL,
	};
	/* T6040 apciec0..2: 1 TiB + 2 GiB window -> 42-bit. */
	const struct device_node t6040_apciec = {
		.has_range = true,
		.range = { 0x10080004000ULL, 0x7fefc000ULL },
	};
	/* Legacy T8112 DT (pre-ecf69391628f9): apple,dma-range absent -> 32-bit. */
	const struct device_node absent_range = {
		.has_range = false,
	};
	/* Absent range with 1 TiB offset even on T8112 -> 42-bit. */
	const struct device_node absent_with_offset = {
		.has_range = false,
		.has_offset = true,
		.offset = 0x10000000000ULL,
	};
	/* Malformed apple,dma-range even on T8112 -> not 32-bit. */
	const struct device_node bad_range = {
		.range_err = -EOVERFLOW,
	};
	/* Zero-sized range, overflow, or malformed dma-offset -> not 32-bit. */
	const struct device_node zero_size = {
		.has_range = true,
		.range = { 0x80000000ULL, 0x0ULL },
	};
	const struct device_node overflow_range = {
		.has_range = true,
		.range = { UINT64_MAX - 0x3fffULL, 0x8000ULL },
	};
	const struct device_node overflow_offset = {
		.has_range = true,
		.range = { 0x80000000ULL, 0x7fe00000ULL },
		.has_offset = true,
		.offset = UINT64_MAX,
	};
	const struct device_node bad_offset = {
		.has_range = true,
		.range = { 0x80000000ULL, 0x7fe00000ULL },
		.offset_err = -EOVERFLOW,
	};

	check_iova32("t8112-legacy-absent", "apple,t8112", &absent_range, true);
	check_iova32("t8112-apciec0", "apple,t8112", &t8112_apciec0, true);
	check_iova32("t8112-apciec1", "apple,t8112", &t8112_apciec1, true);
	check_iova32("t8112-explicit-42bit", "apple,t8112", &t6040_apciec, false);
	check_iova32("t8112-absent-with-offset", "apple,t8112",
		     &absent_with_offset, false);
	check_iova32("t8112-bad-range", "apple,t8112", &bad_range, false);
	check_iova32("t600x-apciec", "apple,t6000", &t600x_apciec, true);
	check_iova32("t600x-legacy", "apple,t6000", &t600x_legacy, true);
	check_iova32("t602x-apciec", "apple,t6020", &t602x_apciec, false);
	check_iova32("t602x-absent", "apple,t6020", &absent_range, false);
	check_iova32("t8122-absent", "apple,t8122", &absent_range, false);
	check_iova32("t603x-absent", "apple,t6030", &absent_range, false);
	check_iova32("t8132-absent", "apple,t8132", &absent_range, false);
	check_iova32("t6040-apciec", "apple,t6040", &t6040_apciec, false);
	check_iova32("t6040-absent", "apple,t6040", &absent_range, false);
	check_iova32("zero-size", "apple,t6000", &zero_size, false);
	check_iova32("overflow-range", "apple,t6000", &overflow_range, false);
	check_iova32("overflow-offset", "apple,t6000", &overflow_offset, false);
	check_iova32("bad-offset", "apple,t6000", &bad_offset, false);

	/* Doorbell clamp keeps the top 16 KiB page (0xffffc000..0xffffffff) out. */
	check_clamp("t600x-window", 0x80000000ULL, 0xffdfffffULL, SZ_16K,
		    0, 0xffdfffffULL);
	check_clamp("t8112-apciec0", 0x4000ULL, 0x7fffffffULL, SZ_16K,
		    0, 0x7fffffffULL);
	check_clamp("t8112-apciec1", 0x80000000ULL, 0xffffbfffULL, SZ_16K,
		    0, 0xffffbfffULL);
	check_clamp("legacy-4g-clamped", 0x0ULL, 0xffffffffULL, SZ_16K,
		    0, 0xffffbfffULL);
	check_clamp("doorbell-only-rejected", 0xffffc000ULL, 0xffffffffULL,
		    SZ_16K, -EINVAL, 0);

	return 0;
}
'''

MUTATIONS = {
    'ignore-offset': (
        'if (check_add_overflow(last, offset, &translated_last))\n\t\treturn false;',
        'translated_last = last;',
    ),
    'drop-doorbell-clamp': (
        'if (*dma_max > limit)\n\t\t*dma_max = limit;',
        'if (false)\n\t\t*dma_max = limit;',
    ),
    'allow-empty-clamped': (
        'if (dma_min > *dma_max)\n\t\treturn -EINVAL;',
        'if (false)\n\t\treturn -EINVAL;',
    ),
    'ignore-bad-offset': (
        'else if (ret)\n\t\treturn false;',
        'else if (ret)\n\t\tdma_offset = 0;',
    ),
    'drop-legacy-t8112': (
        'return !dma_offset && of_machine_is_compatible("apple,t8112");',
        'return false;',
    ),
    'always-32bit-absent': (
        'return !dma_offset && of_machine_is_compatible("apple,t8112");',
        'return true;',
    ),
}


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out', type=Path, required=True)
    ap.add_argument('--source', type=Path, default=Path(__file__).resolve().parents[2])
    ap.add_argument('--mutation', choices=sorted(MUTATIONS))
    args = ap.parse_args()

    resource.setrlimit(resource.RLIMIT_CORE, (0, 0))
    source = (args.source / 'drivers/iommu/apple-dart.c').read_text()
    body = '\n\n'.join(extract_function(source, name) for name in FUNCTIONS)
    if args.mutation:
        old, new = MUTATIONS[args.mutation]
        if body.count(old) != 1:
            raise RuntimeError(f'mutation {args.mutation} did not match once')
        body = body.replace(old, new)

    args.out.mkdir(parents=True, exist_ok=True)
    c_path = args.out / 'control.c'
    bin_path = args.out / 'control'
    c_path.write_text('\n'.join([PREFIX, body, CASES]))
    subprocess.run(
        ['cc', '-std=gnu11', '-Wall', '-Wextra', '-Werror',
         '-Wno-unused-parameter', str(c_path), '-o', str(bin_path)],
        check=True,
    )
    raise SystemExit(subprocess.run([str(bin_path)], check=False).returncode)


if __name__ == '__main__':
    main()
