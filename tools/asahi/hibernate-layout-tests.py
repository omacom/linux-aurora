#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Verify arm64/aura hibernation boot layout hashing across cold-boot KASLR slides.

Extracts arm64_hibernate_layout_mix(), hibernate_mix_span(), and
hibernate_boot_layout() from arch/arm64/kernel/hibernate.c alongside
aura_hibernate_pfn_nosave(), aura_hibernate_range_nosave(), and
aura_hibernate_layout() from drivers/soc/apple/aura-hibernate.c, and runs them
against simulated T8103 and T6040 boot layouts with real KASLR shifts, EFI
MEMBLOCK_NOMAP regions, and fail-closed negative controls.
"""
from pathlib import Path
import argparse
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
ARM64_HIB = 'arch/arm64/kernel/hibernate.c'
AURA_HIB = 'drivers/soc/apple/aura-hibernate.c'

ARM64_NAMES = (
    'arm64_hibernate_layout_mix',
    'hibernate_mix_span',
    'hibernate_boot_layout',
)
AURA_NAMES = (
    'aura_hibernate_pfn_nosave',
    'aura_hibernate_range_nosave',
    'aura_hibernate_layout',
    'aura_fdt_read_cells',
    'aura_fdt_dma_ranges_identity',
)

MUTATIONS = {
    'hash-zero-rel': (
        'if (of_property_read_u64(np, "cpu-release-addr", &rel) || !rel)',
        'if (of_property_read_u64(np, "cpu-release-addr", &rel))',
    ),
    'rel-nomap-not-kept': (
        'kept = !memblock_is_map_memory(rel) ||\n'
        '\t\t       hibernate_platform_pfn_nosave(PHYS_PFN(rel));',
        'kept = hibernate_platform_pfn_nosave(PHYS_PFN(rel));',
    ),
    'mbox-nomap-not-kept': (
        'kept = aura_hibernate_range_nosave(mbox, mbox + 1);',
        'kept = aura_hibernate_pfn_nosave(PHYS_PFN(mbox));',
    ),
    'no-t8103-exclude': (
        'else if (layout[0] < layout[1] &&\n'
        '\t\t\t   aura_hibernate_range_nosave(layout[0], layout[1]))',
        'else if (0)',
    ),
    'reject-identity-dma-ranges': (
        'if (child != paddr)\n\t\t\t\treturn false;',
        'if (child != paddr || true)\n\t\t\t\treturn false;',
    ),
}


def function(text, name):
    match = re.search(
        r'^(?:static )?(?:bool|u64|int|void) ' + re.escape(name) + r'\(',
        text, re.M)
    if not match:
        raise SystemExit(f'{name} not found')
    start = text.index('{', match.start())
    depth, end = 1, start + 1
    while depth:
        depth += (text[end] == '{') - (text[end] == '}')
        end += 1
    return text[match.start():end] + '\n'


PREFIX = r'''
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(c) do { \
	if (!(c)) { \
		fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #c); \
		abort(); \
	} \
} while (0)

typedef uint8_t u8;
typedef uint32_t u32;
typedef uint64_t u64;
typedef uint64_t phys_addr_t;

#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define PAGE_SHIFT 14
#define PAGE_SIZE (1ULL << PAGE_SHIFT)
#define PFN_DOWN(x) ((unsigned long)((x) >> PAGE_SHIFT))
#define PFN_UP(x) ((unsigned long)(((x) + PAGE_SIZE - 1) >> PAGE_SHIFT))
#define PHYS_PFN(x) ((unsigned long)((x) >> PAGE_SHIFT))

#define MEMBLOCK_NONE 0x0U
#define MEMBLOCK_NOMAP 0x4U

struct memblock_region {
	phys_addr_t base;
	phys_addr_t size;
	u32 flags;
};

#define MAX_MEM_REGIONS 64
static struct memblock_region mem_regions[MAX_MEM_REGIONS];
static unsigned int mem_region_count;

#define for_each_mem_region(r) \
	for (unsigned int _mi = 0; _mi < mem_region_count && ((r) = &mem_regions[_mi]); _mi++)

static bool memblock_is_map_memory(phys_addr_t addr)
{
	for (unsigned int i = 0; i < mem_region_count; i++) {
		u64 b = mem_regions[i].base;
		u64 e = b + mem_regions[i].size;

		if (addr >= b && addr < e)
			return !(mem_regions[i].flags & MEMBLOCK_NOMAP);
	}
	return false;
}

#define AURA_NOSAVE_MAX 128
static struct { unsigned long start, end; } aura_nosave[AURA_NOSAVE_MAX];
static unsigned int aura_nosave_count;

struct arm64_hibernate_layout {
	bool have_base;
	u64 base;
	u64 ex[2][2];
	int nex;
};

struct arm64_hibernate_platform {
	bool (*pfn_nosave)(unsigned long pfn);
	u64 (*layout)(u64 h, struct arm64_hibernate_layout *lay);
};

static const struct arm64_hibernate_platform *hibernate_platform;

static bool hibernate_platform_pfn_nosave(unsigned long pfn)
{
	return hibernate_platform && hibernate_platform->pfn_nosave &&
	       hibernate_platform->pfn_nosave(pfn);
}

struct device_node {
	bool is_chosen;
	u64 hwid;
	bool has_rel;
	u64 rel;
};

static struct device_node chosen_node = { .is_chosen = true };
static bool chosen_present;
static bool chosen_have_layout, chosen_have_dt, chosen_have_win, chosen_have_mbox;
static u64 chosen_layout[2], chosen_dt, chosen_win[2], chosen_mbox;
static u8 chosen_layout_be[16], chosen_dt_be[8], chosen_win_be[16];

#define MAX_CPUS 16
static struct device_node cpu_nodes[MAX_CPUS];
static unsigned int cpu_count;

static void put_be64(u8 *dst, u64 v)
{
	for (int i = 0; i < 8; i++)
		dst[i] = (u8)(v >> (56 - 8 * i));
}

static struct device_node *of_find_node_by_path(const char *path)
{
	if (!strcmp(path, "/chosen") && chosen_present)
		return &chosen_node;
	return NULL;
}

static void of_node_put(struct device_node *np)
{
	(void)np;
}

static const void *of_get_property(const struct device_node *np, const char *name, int *lenp)
{
	if (!np || !np->is_chosen)
		return NULL;
	if (!strcmp(name, "aura,hibernate-layout") && chosen_have_layout) {
		put_be64(chosen_layout_be, chosen_layout[0]);
		put_be64(chosen_layout_be + 8, chosen_layout[1]);
		if (lenp)
			*lenp = sizeof(chosen_layout_be);
		return chosen_layout_be;
	}
	if (!strcmp(name, "aura,hibernate-dt") && chosen_have_dt) {
		put_be64(chosen_dt_be, chosen_dt);
		if (lenp)
			*lenp = sizeof(chosen_dt_be);
		return chosen_dt_be;
	}
	if (!strcmp(name, "aurora,ctxr-exec-window") && chosen_have_win) {
		put_be64(chosen_win_be, chosen_win[0]);
		put_be64(chosen_win_be + 8, chosen_win[1]);
		if (lenp)
			*lenp = sizeof(chosen_win_be);
		return chosen_win_be;
	}
	return NULL;
}

static int of_property_read_u64(const struct device_node *np, const char *name, u64 *out)
{
	if (!np)
		return -EINVAL;
	if (np->is_chosen) {
		if (!strcmp(name, "aurora,s2r-mailbox") && chosen_have_mbox) {
			*out = chosen_mbox;
			return 0;
		}
		return -EINVAL;
	}
	if (!strcmp(name, "cpu-release-addr") && np->has_rel) {
		*out = np->rel;
		return 0;
	}
	return -EINVAL;
}

static int of_property_read_u64_array(const struct device_node *np, const char *name,
				      u64 *out, size_t sz)
{
	if (!np || !np->is_chosen || sz != 2)
		return -EINVAL;
	if (!strcmp(name, "aura,hibernate-layout") && chosen_have_layout) {
		out[0] = chosen_layout[0];
		out[1] = chosen_layout[1];
		return 0;
	}
	if (!strcmp(name, "aurora,ctxr-exec-window") && chosen_have_win) {
		out[0] = chosen_win[0];
		out[1] = chosen_win[1];
		return 0;
	}
	return -EINVAL;
}

static u64 of_get_cpu_hwid(struct device_node *np, unsigned int thread)
{
	(void)thread;
	return np->hwid;
}

#define for_each_of_cpu_node(np) \
	for (unsigned int _ci = 0; _ci < cpu_count && ((np) = &cpu_nodes[_ci]); _ci++)

typedef uint32_t fdt32_t;

static u32 fdt32_to_cpu(fdt32_t v)
{
	return __builtin_bswap32(v);
}

static fdt32_t cpu_to_fdt32(u32 v)
{
	return __builtin_bswap32(v);
}

struct mock_fdt_node {
	int parent;
	int ac;
	int sc;
	bool has_dma_ranges;
	fdt32_t dma_ranges[16];
	int dma_ranges_len;
};

struct mock_fdt {
	struct mock_fdt_node nodes[4];
	int count;
};

static int fdt_parent_offset(const void *fdt, int off)
{
	const struct mock_fdt *m = fdt;

	if (off < 0 || off >= m->count)
		return -1;
	return m->nodes[off].parent;
}

static int fdt_address_cells(const void *fdt, int off)
{
	const struct mock_fdt *m = fdt;

	if (off < 0 || off >= m->count)
		return -1;
	return m->nodes[off].ac;
}

static int fdt_size_cells(const void *fdt, int off)
{
	const struct mock_fdt *m = fdt;

	if (off < 0 || off >= m->count)
		return -1;
	return m->nodes[off].sc;
}

static const void *fdt_getprop(const void *fdt, int off, const char *name, int *lenp)
{
	const struct mock_fdt *m = fdt;

	if (off < 0 || off >= m->count || strcmp(name, "dma-ranges"))
		return NULL;
	if (!m->nodes[off].has_dma_ranges)
		return NULL;
	if (lenp)
		*lenp = m->nodes[off].dma_ranges_len;
	return m->nodes[off].dma_ranges;
}

u64 arm64_hibernate_layout_mix(u64 h, const void *p, size_t len);
'''

MAIN = r'''
static const struct arm64_hibernate_platform test_platform = {
	.pfn_nosave = aura_hibernate_pfn_nosave,
	.layout = aura_hibernate_layout,
};

static void reset_state(void)
{
	mem_region_count = 0;
	aura_nosave_count = 0;
	cpu_count = 0;
	chosen_present = true;
	chosen_have_layout = false;
	chosen_have_dt = false;
	chosen_have_win = false;
	chosen_have_mbox = false;
	hibernate_platform = &test_platform;
}

static void add_mem(u64 base, u64 end, u32 flags)
{
	CHECK(end > base && mem_region_count < MAX_MEM_REGIONS);
	mem_regions[mem_region_count++] = (struct memblock_region){
		.base = base,
		.size = end - base,
		.flags = flags,
	};
}

static void add_nosave(u64 base, u64 end)
{
	CHECK(end > base && aura_nosave_count < AURA_NOSAVE_MAX);
	aura_nosave[aura_nosave_count].start = PFN_DOWN(base);
	aura_nosave[aura_nosave_count].end = PFN_UP(end);
	aura_nosave_count++;
}

static void add_cpu(u64 hwid, bool has_rel, u64 rel)
{
	CHECK(cpu_count < MAX_CPUS);
	cpu_nodes[cpu_count++] = (struct device_node){
		.is_chosen = false,
		.hwid = hwid,
		.has_rel = has_rel,
		.rel = rel,
	};
}

/*
 * Model a J313 (T8103) EFI cold boot under aura's fixed [0x802078000, 0x814000000) layout:
 * - delta = 0 models boot 0 (mbox=0x805515440, flash=0x805340000, sep=0x806230000)
 * - delta = -0x534000 models boot -1 (mbox=0x804fe1440, flash=0x804e0c000, sep=0x805cfc000)
 * - mbox_in_rmem=false tests an EFI boot where mbox/rel sit in MEMBLOCK_NOMAP outside any
 *   /reserved-memory node (so aura_nosave[] does not list them directly).
 */
static void setup_t8103_boot(int64_t delta, bool mbox_in_rmem, u64 outside_shift,
			     bool leak_mapped_in_layout)
{
	static const u64 hwids[8] = {
		0x0, 0x1, 0x2, 0x3, 0x10100, 0x10101, 0x10102, 0x10103
	};
	u64 flash = (u64)(0x805340000LL + delta);
	u64 aop_log = (u64)(0x805514000LL + delta);
	u64 sep_fw = (u64)(0x806230000LL + delta);
	u64 mbox = (u64)(0x805515440LL + delta);

	reset_state();
	chosen_have_layout = true;
	chosen_layout[0] = 0x802078000ULL;
	chosen_layout[1] = 0x814000000ULL;
	chosen_have_dt = true;
	chosen_dt = 0x810000000ULL;
	chosen_have_mbox = true;
	chosen_mbox = mbox;

	/* Boot CPU cpu@0 keeps the DTS placeholder cpu-release-addr = <0 0>. */
	add_cpu(hwids[0], true, 0);
	for (int i = 1; i < 8; i++)
		add_cpu(hwids[i], true, mbox - 0x13e8ULL + (u64)(i - 1) * 0x40ULL);

	/* Low no-map firmware below phys_base. */
	add_mem(0x800924000ULL, 0x800938000ULL, MEMBLOCK_NOMAP);
	add_mem(0x801b50000ULL, flash, MEMBLOCK_NOMAP);
	/* Moving mapped reserved-memory islands (flash, sep-firmware) inside fixed layout. */
	add_mem(flash, flash + 0x5c000ULL, MEMBLOCK_NONE);
	add_mem(flash + 0x5c000ULL, sep_fw, MEMBLOCK_NOMAP);
	add_mem(sep_fw, sep_fw + 0x5d8000ULL, MEMBLOCK_NONE);
	if (leak_mapped_in_layout) {
		add_mem(sep_fw + 0x5d8000ULL, 0x813f00000ULL, MEMBLOCK_NOMAP);
		add_mem(0x813f00000ULL, 0x814000000ULL, MEMBLOCK_NONE);
	} else {
		add_mem(sep_fw + 0x5d8000ULL, 0x814000000ULL, MEMBLOCK_NOMAP);
	}
	/* Regions above the fixed layout (RAM + UEFI runtime/SMBIOS splits). */
	add_mem(0x814000000ULL, 0xb41400000ULL + outside_shift, MEMBLOCK_NONE);
	add_mem(0xb41400000ULL + outside_shift, 0xb41404000ULL + outside_shift, MEMBLOCK_NOMAP);
	add_mem(0xb41404000ULL + outside_shift, 0xbda27c000ULL, MEMBLOCK_NONE);
	add_mem(0xbda27c000ULL, 0xbda2a4000ULL, MEMBLOCK_NOMAP);
	add_mem(0xbda2a4000ULL, 0xbdf410000ULL, MEMBLOCK_NONE);

	/* On EFI boots, /memreserve/ is empty; aura_nosave[] holds /reserved-memory only. */
	add_nosave(flash, flash + 0x5c000ULL);
	add_nosave(sep_fw, sep_fw + 0x5d8000ULL);
	if (mbox_in_rmem)
		add_nosave(aop_log, aop_log + 0x4000ULL);
}

static void setup_t6040_boot(int64_t delta, bool shift_exec_win)
{
	u64 lo = 0x10004000000ULL;
	u64 ram = 0x100032b8000ULL;
	u64 win_base = lo + 0x4200000ULL;
	u64 win_size = 0x6000000ULL;
	u64 end = lo + 448ULL * 0x100000ULL;
	u64 mbox = (u64)(0x10005b01440LL + delta);
	u64 sep_fw = (u64)(0x1000f400000LL + delta);

	reset_state();
	chosen_have_layout = true;
	chosen_layout[0] = ram;
	chosen_layout[1] = end;
	chosen_have_dt = true;
	chosen_dt = lo + 320ULL * 0x100000ULL;
	chosen_have_win = true;
	chosen_win[0] = win_base;
	chosen_win[1] = win_size;
	chosen_have_mbox = true;
	chosen_mbox = mbox;

	add_cpu(0x0, true, 0);
	add_cpu(0x1, true, mbox - 0x13e8ULL);
	add_cpu(0x2, true, mbox - 0x13a8ULL);

	add_mem(ram, win_base, MEMBLOCK_NOMAP);
	if (shift_exec_win) {
		add_mem(win_base, win_base + 0x1000000ULL, MEMBLOCK_NONE);
		add_mem(win_base + 0x1000000ULL, win_base + 0x1004000ULL, MEMBLOCK_NOMAP);
		add_mem(win_base + 0x1004000ULL, win_base + win_size, MEMBLOCK_NONE);
	} else {
		add_mem(win_base, win_base + win_size, MEMBLOCK_NONE);
	}
	add_mem(win_base + win_size, sep_fw, MEMBLOCK_NOMAP);
	add_mem(sep_fw, sep_fw + 0x5ac000ULL, MEMBLOCK_NONE);
	add_mem(sep_fw + 0x5ac000ULL, end, MEMBLOCK_NOMAP);
	add_mem(end, 0x10bd0000000ULL, MEMBLOCK_NONE);

	add_nosave(sep_fw, sep_fw + 0x5ac000ULL);
}

int main(void)
{
	u64 h0, hm1, h_nomap, h_omit_cpu0, h_bad;

	/* T8103 boot 0 vs boot -1 (real +0x534000 iBoot KASLR slide): must match. */
	setup_t8103_boot(0, true, 0, false);
	h0 = hibernate_boot_layout();
	setup_t8103_boot(-0x534000LL, true, 0, false);
	hm1 = hibernate_boot_layout();
	CHECK(h0 == hm1);

	/* T8103 EFI boot with mbox/rel in MEMBLOCK_NOMAP outside /reserved-memory: must match. */
	setup_t8103_boot(0x210000LL, false, 0, false);
	h_nomap = hibernate_boot_layout();
	CHECK(h_nomap == h0);

	/* Omitting cpu-release-addr on cpu@0 matches cpu-release-addr = <0 0>. */
	setup_t8103_boot(0, false, 0, false);
	cpu_nodes[0].has_rel = false;
	h_omit_cpu0 = hibernate_boot_layout();
	CHECK(h_omit_cpu0 == h0);

	/* Fail closed: shifting a memblock region outside the fixed layout must mismatch. */
	setup_t8103_boot(0, true, PAGE_SIZE, false);
	h_bad = hibernate_boot_layout();
	CHECK(h_bad != h0);

	/* Fail closed: saveable mapped memory inside the fixed layout must not be excluded. */
	setup_t8103_boot(0, true, 0, true);
	h_bad = hibernate_boot_layout();
	CHECK(h_bad != h0);

	/* Fail closed: changing a secondary CPU's offset from the S2R mailbox must mismatch. */
	setup_t8103_boot(0, true, 0, false);
	cpu_nodes[3].rel += 0x40;
	h_bad = hibernate_boot_layout();
	CHECK(h_bad != h0);

	/* Fail closed: losing a secondary CPU's release address must mismatch. */
	setup_t8103_boot(0, true, 0, false);
	cpu_nodes[2].rel = 0;
	h_bad = hibernate_boot_layout();
	CHECK(h_bad != h0);

	/* Fail closed: booting on cpu@1 instead of cpu@0 must mismatch. */
	setup_t8103_boot(0, true, 0, false);
	cpu_nodes[0].rel = cpu_nodes[1].rel;
	cpu_nodes[1].rel = 0;
	h_bad = hibernate_boot_layout();
	CHECK(h_bad != h0);

	/* Fail closed: mbox landing in saveable mapped RAM must flip kept and mismatch. */
	setup_t8103_boot(0, false, 0, false);
	chosen_mbox = 0x820000440ULL;
	for (int i = 1; i < 8; i++)
		cpu_nodes[i].rel = chosen_mbox - 0x13e8ULL + (u64)(i - 1) * 0x40ULL;
	h_bad = hibernate_boot_layout();
	CHECK(h_bad != h0);

	/* Fail closed: only a secondary cpu-release-addr in saveable RAM must flip kept. */
	setup_t8103_boot(0, false, 0, false);
	cpu_nodes[1].rel = 0x820000058ULL;
	h_bad = hibernate_boot_layout();
	CHECK(h_bad != h0);

	/* Fail closed: changing aura,hibernate-layout or aura,hibernate-dt must mismatch. */
	setup_t8103_boot(0, true, 0, false);
	chosen_dt += 0x200000ULL;
	h_bad = hibernate_boot_layout();
	CHECK(h_bad != h0);

	/* T6040 CTXR execute window: outside-window slide matches; inside-window change fails. */
	setup_t6040_boot(0, false);
	h0 = hibernate_boot_layout();
	setup_t6040_boot(0x3b8000LL, false);
	CHECK(hibernate_boot_layout() == h0);
	setup_t6040_boot(0, true);
	CHECK(hibernate_boot_layout() != h0);

	/*
	 * aura_fdt_dma_ranges_identity(): absent, empty, and T8103 /soc identity
	 * dma-ranges must pass for AOP regions; non-identity, out-of-range,
	 * malformed, and translating ancestor dma-ranges must fail closed.
	 */
	{
		struct mock_fdt m = {
			.count = 2,
			.nodes = {
				[0] = { .parent = -1, .ac = 2, .sc = 2 },
				[1] = { .parent = 0, .ac = 2, .sc = 2 },
			},
		};
		/* Absent dma-ranges. */
		CHECK(aura_fdt_dma_ranges_identity(&m, 1, 0x800924000ULL, 0x14000ULL));

		/* Empty dma-ranges. */
		m.nodes[1].has_dma_ranges = true;
		m.nodes[1].dma_ranges_len = 0;
		CHECK(aura_fdt_dma_ranges_identity(&m, 1, 0x800924000ULL, 0x14000ULL));

		/* T8103 /soc identity dma-ranges = <0 0 0 0 0xffffffff 0xffffc000>. */
		m.nodes[1].dma_ranges[0] = cpu_to_fdt32(0);
		m.nodes[1].dma_ranges[1] = cpu_to_fdt32(0);
		m.nodes[1].dma_ranges[2] = cpu_to_fdt32(0);
		m.nodes[1].dma_ranges[3] = cpu_to_fdt32(0);
		m.nodes[1].dma_ranges[4] = cpu_to_fdt32(0xffffffffU);
		m.nodes[1].dma_ranges[5] = cpu_to_fdt32(0xffffc000U);
		m.nodes[1].dma_ranges_len = 24;
		CHECK(aura_fdt_dma_ranges_identity(&m, 1, 0x800924000ULL, 0x14000ULL));
		CHECK(aura_fdt_dma_ranges_identity(&m, 1, 0x20000ULL, 0x14000ULL));
		CHECK(aura_fdt_dma_ranges_identity(&m, 1, 0x805514000ULL, 0x4000ULL));
		/* Just outside the window must fail without u64 overflow. */
		CHECK(!aura_fdt_dma_ranges_identity(&m, 1, 0xffffffffffffc000ULL, 0x4000ULL));

		/* Non-identity translation (child != parent) must fail closed. */
		m.nodes[1].dma_ranges[2] = cpu_to_fdt32(1);
		CHECK(!aura_fdt_dma_ranges_identity(&m, 1, 0x800924000ULL, 0x14000ULL));

		/* Malformed / truncated dma-ranges must fail closed. */
		m.nodes[1].dma_ranges[2] = cpu_to_fdt32(0);
		m.nodes[1].dma_ranges_len = 20;
		CHECK(!aura_fdt_dma_ranges_identity(&m, 1, 0x800924000ULL, 0x14000ULL));

		/* Translating ancestor above an empty child must fail closed. */
		m.count = 3;
		m.nodes[1].dma_ranges_len = 24;
		m.nodes[1].dma_ranges[2] = cpu_to_fdt32(1);
		m.nodes[2] = (struct mock_fdt_node){
			.parent = 1, .ac = 2, .sc = 2,
			.has_dma_ranges = true, .dma_ranges_len = 0,
		};
		CHECK(!aura_fdt_dma_ranges_identity(&m, 2, 0x800924000ULL, 0x14000ULL));
	}

	puts("PASS hibernate layout: KASLR-invariant inside fixed layout, fail-closed outside");
	return 0;
}
'''


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, help='keep build and result files here')
    parser.add_argument('--cc', default='cc')
    parser.add_argument('--mutation', choices=sorted(MUTATIONS))
    args = parser.parse_args()

    arm64_text = (ROOT / ARM64_HIB).read_text()
    aura_text = (ROOT / AURA_HIB).read_text()
    body = (''.join(function(arm64_text, n) for n in ARM64_NAMES[:2]) +
            ''.join(function(aura_text, n) for n in AURA_NAMES) +
            function(arm64_text, ARM64_NAMES[2]))

    if args.mutation:
        old, new = MUTATIONS[args.mutation]
        if old not in body:
            raise SystemExit(f'mutation {args.mutation} does not apply')
        body = body.replace(old, new, 1)

    def run(out):
        out.mkdir(parents=True, exist_ok=True)
        cfile, exe = out / 'hibernate-layout.c', out / 'hibernate-layout'
        cfile.write_text(PREFIX + body + MAIN)
        subprocess.run([args.cc, '-std=gnu11', '-O1', '-g', '-Wall', '-Wextra', '-Werror',
                        '-Wno-unused-parameter', '-Wno-unused-function', '-Wno-sign-compare',
                        '-fsanitize=address,undefined', '-fno-sanitize-recover=all',
                        str(cfile), '-o', str(exe)], check=True)
        res = subprocess.run([str(exe)], capture_output=True, text=True)
        print(res.stdout + res.stderr, end='')
        return res.returncode

    if args.out:
        raise SystemExit(run(args.out))
    with tempfile.TemporaryDirectory() as tmp:
        raise SystemExit(run(Path(tmp)))


if __name__ == '__main__':
    main()
