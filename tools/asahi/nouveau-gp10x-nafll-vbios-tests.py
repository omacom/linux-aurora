#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Host tests for GP10x VBIOS NAFLL and VIN (ADC) descriptor table parsers."""

import argparse
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]


MUTATIONS = {
    "reject-lower": ("if (exact || !common_mhz)", "if (true)"),
    "relax-mixed": ("if (exact || !common_mhz)", "if (!common_mhz)"),
    "stale-fr": ("next.fr_mask = 0;", ""),
    "ignore-scale": ("nvbios_nafll_master_bound(common_mhz, ratio[i])", "common_mhz"),
    "unknown-fll": ("if (e->type != NVBIOS_NAFLL_TYPE_AVFS)", "if (false)"),
    "single-sram-user": ("shared[e->vin_idx_sram] |=", "shared[e->vin_idx_sram] ="),
    "sram-table-index": ("shared[e->vin_idx_sram] |= BIT(e->id)",
                         "shared[e->vin_idx_sram] |= BIT(i)"),
    "disabled-sram": ("vin->entries[e->vin_idx_sram].type ==", "NVBIOS_VIN_TYPE_V10 =="),
    "stale-vin-users": ("flls_shared_mask = shared[i]", "flls_shared_mask |= shared[i]"),
    "bit-version": ("bit->version != 2", "false"),
    "bit-extent": ("nvbios_range_ok(bios, bit->offset, bit->length)",
                   "nvbios_range_ok(bios, bit->offset, field + 4)"),
    "bit-last-byte": ("bit->length < field + 4", "bit->length < field + 3"),
    "bit-short-vin": ("bit->length < field + 4", "bit->length <= field + 4"),
    "duplicate-vin": ("vin->entries[j].id == e->id", "false"),
    "unknown-vin": ("if (e->id == NVBIOS_VIN_ID_UNDEFINED)", "if (false)"),
    "vin-position": ("next.entries[j] = *r;", "next.entries[i] = *r;"),
    "vin-revision": ("r->revision != vin->cal_rev", "false"),
    "vin-zero-slope": ("!r->slope_uv", "false"),
    "vin-skip-missing": ("if (active != count)", "if (false && active != count)"),
    "vin-repeat-record": ("(next.valid & BIT(j))", "false"),
    "vin-early-map": ("next.valid |= BIT(j);", "next.valid |= BIT(j); *map = next;"),
    "vin-last-map": ("memset(map, 0, sizeof(*map));", ""),
    "vin-index-mask": ("next.valid |= BIT(j);", "next.valid |= BIT(i);"),
    "vin-mixed-format": ("if (e->type != NVBIOS_VIN_TYPE_V10)\n\t\t\treturn -EOPNOTSUPP;",
                         "if (false) return -EOPNOTSUPP;"),
    "narrow-companion": ("limit * ratio[i] / 100", "(u16)(limit * ratio[i]) / 100"),
    "ignore-program-end": ("ph + t->prog_count * t->stride", "ph + t->stride"),
    "ignore-companion-max": ("if (limit > bound)", "if (false && limit > bound)"),
    "round-ratio-up": ("limit * ratio[i] / 100", "(limit * ratio[i] + 99) / 100"),
    "drop-last-mhz": ("100U + 99", "100U + 0"),
    "admit-next-mhz": ("100U + 99", "100U + 100"),
    "forget-request": ("if (limit > master_mhz)", "if (false && limit > master_mhz)"),
    "relax-exact": ("exact && limit != master_mhz", "exact && false"),
    "last-domain-wins": ("if (limit > bound)", "if (bound)"),
    "incomplete-plan": ("if (next.domains != required)", "if (false)"),
    "mix-sources": ("0x7f) != (CLK_PROG_SOURCE_FLL | type)", "0x0f) != type"),
    "publish-on-error": ("memset(plan, 0, sizeof(*plan));", ""),
    "skip-owner": ("(nvbios_rd08(bios, d + 3) & 0x0f) == master", "true"),
    "duplicate-ratio": ("(next.domains & BIT(domain))", "false"),
    "use-master-regime": ("next.mhz[i] * 1000U", "master_mhz * 1000U"),
    "cutoff-exclusive": ("target_khz <= e->ffr_cutoff_freq_mhz", "target_khz < e->ffr_cutoff_freq_mhz"),
    "truncate-mhz": ("target_khz <= e->ffr_cutoff_freq_mhz * 1000U",
                     "target_khz / 1000U <= e->ffr_cutoff_freq_mhz"),
    "half-rate": ("target_khz <= e->ffr_cutoff_freq_mhz", "target_khz / 2 <= e->ffr_cutoff_freq_mhz"),
    "mixed-regimes": ("&& regime != next", "&& false"),
    "early-master": ("masters |= BIT(i);", "nafll->lut_master_mask = (masters |= BIT(i));"),
    "wrong-cal-format": ("switch (cal_type)", "switch (cal_type + 1)"),
    "drop-gain-msb": ("vin_cal & VIN_CAL_V20_GAIN_MASK", "vin_cal & 0x780"),
    "allow-reserved-vselect": ("e->vselect_mode > NVBIOS_NAFLL_VSELECT_SRAM",
                               "e->vselect_mode > 3"),

    "no-range-check": (
        "\tif (!nvbios_range_ok(bios, off, hdr_sz + ent_cnt * ent_sz))\n"
        "\t\treturn -EINVAL;\n",
        "\t/* mutated: skip table bounds check */\n",
    ),
    "wrong-vin-slope": (
        "\t\tvin->slope_uv = s_int * 1000U + s_frac;\n",
        "\t\tvin->slope_uv = s_int * 100U + s_frac;\n",
    ),
    "no-sram-vselect-guard": (
        "\t\tif (e->vin_idx_sram == NVBIOS_VIN_ID_UNDEFINED &&\n"
        "\t\t    e->vselect_mode != NVBIOS_NAFLL_VSELECT_LOGIC)\n"
        "\t\t\treturn -EINVAL;\n",
        "\t\t/* mutated: skip SRAM vselect guard */\n",
    ),
    "no-shared-mask": ("shared[e->vin_idx_logic] |= BIT(e->id);", ""),
    "wrong-domain": ("eo + 1) & 0x1f", "eo + 1) & 0x0f"),
    "wrong-lut-index": ("lut_broadcast_mask |= BIT(i)", "lut_broadcast_mask |= BIT(e->id)"),
    "duplicate-id": ("if (ids & BIT(e->id))", "if (ids && false)"),
    "allow-zero-mdiv": (
        "\t\tif (e->id >= 32 || !e->mdiv || !e->ref_freq_mhz)\n"
        "\t\t\treturn -EINVAL;\n",
        "\t\tif (e->id >= 32 || !e->ref_freq_mhz)\n"
        "\t\t\treturn -EINVAL;\n",
    ),
    "skip-disabled-vin-ref": (
        "\t\t\tif (e->vin_idx_logic >= vin->count ||\n"
        "\t\t\t    vin->entries[e->vin_idx_logic].type ==\n"
        "\t\t\t    NVBIOS_VIN_TYPE_DISABLED)\n"
        "\t\t\t\treturn -EINVAL;\n",
        "\t\t\tif (e->vin_idx_logic >= vin->count)\n"
        "\t\t\t\treturn -EINVAL;\n",
    ),
    "vin-fuse-allones": ("if (!gpc0_raw || gpc0_raw == ~0U)", "if (!gpc0_raw)"),
    "vin-delta-allones": ("if (delta_raw == ~0U)", "if (false)"),
    "vin-sram-width": ("if (id == NVBIOS_VIN_ID_SRAM)", "if (false)"),
    "vin-slope-frac": ("(((delta_raw >> 10) & 0x1U) << 10) |\n\t\t\t      (delta_raw & 0x3ffU)",
                       "(((delta_raw >> 10) & 0x1U) << 10)"),
    "vin-icpt-sign": ("icpt_neg = !!(delta_raw & BIT(22));", "icpt_neg = false;"),
    "vin-slope-sign": ("slope_neg = !!(delta_raw & BIT(11));", "slope_neg = false;"),
    "vin-icpt-underflow": ("if (d_icpt_uv > icpt_uv)", "if (false)"),
    "vin-slope-underflow": ("if (d_slope_uv >= slope_uv)", "if (false)"),
    "lut-idx-oob": ("if (idx >= NVBIOS_NAFLL_LUT_COUNT_GP10X)", "if (idx > NVBIOS_NAFLL_LUT_COUNT_GP10X)"),
    "ndiv-round-up": ("div64_u64((u64)target_khz * entry->mdiv, ref_khz)",
                      "div64_u64((u64)target_khz * entry->mdiv + ref_khz - 1, ref_khz)"),
    "ndiv-u8-trunc": ("if (!raw || raw > NVBIOS_NAFLL_NDIV_MAX)", "if (!raw)"),
    "ndiv-zero-out": ("if (!raw || raw > NVBIOS_NAFLL_NDIV_MAX)", "if (raw > NVBIOS_NAFLL_NDIV_MAX)"),
    "ndiv-non-avfs": ("entry->type != NVBIOS_NAFLL_TYPE_AVFS ||\n\t    !entry->mdiv || !entry->ref_freq_mhz || !target_khz",
                      "!entry->mdiv || !entry->ref_freq_mhz || !target_khz"),
    "ndiv-khz-zero": ("!entry->mdiv || !entry->ref_freq_mhz || !ndiv",
                      "!entry->mdiv || !entry->ref_freq_mhz"),
    "lut-skip-ceiling": ("max_khz[i] < ceiling_khz ? max_khz[i] : ceiling_khz",
                         "max_khz[i]"),
    "lut-skip-mono": ("if (ndiv > upper)\n\t\t\tndiv = upper;",
                      "if (false)\n\t\t\tndiv = upper;"),
    "lut-clamp-up": ("if (ndiv > upper)\n\t\t\tndiv = upper;",
                     "if (ndiv < upper && i + 1 < count)\n\t\t\tndiv = upper;"),
    "lut-count-oob": ("count > NVBIOS_NAFLL_LUT_COUNT_GP10X", "count >= NVBIOS_NAFLL_LUT_COUNT_GP10X"),
    "lut-early-pub": ("next.ndiv[i] = ndiv;", "next.ndiv[i] = ndiv; lut->ndiv[i] = ndiv;"),
    "linked-round-up": ("u32 req_mhz = master_max_khz[i] / 1000U;",
                        "u32 req_mhz = (master_max_khz[i] + 999U) / 1000U;"),
    "linked-skip-ceil": ("\t\tif (req_mhz > ceil_plan.mhz[master])\n\t\t\treq_mhz = ceil_plan.mhz[master];",
                         "\t\t/* mutated: skip master ceiling clamp */"),
    "linked-skip-mono": ("\t\t\tif (ndiv > upper[d])\n\t\t\t\tndiv = upper[d];",
                         "\t\t\tif (false && ndiv > upper[d])\n\t\t\t\tndiv = upper[d];"),
    "linked-non-master": ("if (!(nafll->lut_master_mask & BIT(i)) ||",
                          "if (false ||"),
    "linked-dup-master": ("\t\t\tif (fll[e->clk_domain])\n\t\t\t\treturn -EINVAL;",
                          "\t\t\t/* mutated: allow duplicate master */"),
    "linked-partial-pub": ("fail:\n\tmemset(set, 0, sizeof(*set));",
                           "fail:\n\t/* mutated: leave partial lut_set on failure */"),
    "drop-multi-image-extent": (
        "\tif (bios->imaged_addr && off >= bios->image0_size) {",
        "\tif (false && bios->imaged_addr && off >= bios->image0_size) {",
    ),
    "drop-broadcast-scale-check": (
        "\t\tif (e->ref_freq_mhz != first->ref_freq_mhz ||\n\t\t    e->mdiv != first->mdiv)",
        "\t\tif (false && (e->ref_freq_mhz != first->ref_freq_mhz ||\n\t\t    e->mdiv != first->mdiv))",
    ),
    "drop-quantized-regime-check": (
        "\t\tif (fll->ref_freq_mhz || fll->mdiv) {",
        "\t\tif (false && (fll->ref_freq_mhz || fll->mdiv)) {",
    ),
}


HARNESS_HEAD = r"""
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
typedef int8_t s8;
typedef int32_t s32;

#define BIT(n) (1U << (n))
#define U32_MAX UINT32_MAX

static inline u64 div_u64(u64 dividend, u32 divisor)
{
	return dividend / divisor;
}

static inline u64 div64_u64(u64 dividend, u64 divisor)
{
	return dividend / divisor;
}


struct nvkm_bios {
	u8 *data;
	u32 size;
	u32 image0_size;
	u32 imaged_addr;
};

struct bit_entry {
	u8 id;
	u8 version;
	u16 length;
	u16 offset;
};

static inline u32 nvbios_phys(struct nvkm_bios *b, u32 a, u32 sz)
{
	if (a >= b->image0_size && b->imaged_addr) {
		a -= b->image0_size;
		a += b->imaged_addr;
	}
	assert(a + sz <= b->size);
	return a;
}

static inline u8 nvbios_rd08(struct nvkm_bios *b, u32 a)
{
	return b->data[nvbios_phys(b, a, 1)];
}

static inline u16 nvbios_rd16(struct nvkm_bios *b, u32 a)
{
	u32 p = nvbios_phys(b, a, 2);

	return (u16)b->data[p] | ((u16)b->data[p + 1] << 8);
}

static inline u32 nvbios_rd32(struct nvkm_bios *b, u32 a)
{
	u32 p = nvbios_phys(b, a, 4);

	return (u32)b->data[p] | ((u32)b->data[p + 1] << 8) |
	       ((u32)b->data[p + 2] << 16) | ((u32)b->data[p + 3] << 24);
}

static u8 g_bit_c_ver = 2;
static u16 g_bit_c_off;
static u16 g_bit_c_len;
static bool g_bit_c_present;

static int bit_entry(struct nvkm_bios *bios, u8 type, struct bit_entry *bit)
{
	(void)bios;
	if (type != 'C' || !g_bit_c_present)
		return -ENOENT;
	bit->id = 'C';
	bit->version = g_bit_c_ver;
	bit->length = g_bit_c_len;
	bit->offset = g_bit_c_off;
	return 0;
}
"""


HARNESS_TESTS = r"""
static void wr16(u8 *buf, u32 off, u16 v)
{
	buf[off] = v & 0xff;
	buf[off + 1] = (v >> 8) & 0xff;
}

static void wr32(u8 *buf, u32 off, u32 v)
{
	buf[off] = v & 0xff;
	buf[off + 1] = (v >> 8) & 0xff;
	buf[off + 2] = (v >> 16) & 0xff;
	buf[off + 3] = (v >> 24) & 0xff;
}

static void build_valid_rom(u8 *rom, u32 sz)
{
	u32 bit_c = 0x40;
	u32 fll = 0x100;
	u32 vin = 0x200;

	memset(rom, 0, sz);
	g_bit_c_present = true;
	g_bit_c_off = bit_c;
	g_bit_c_len = 28;

	wr32(rom, bit_c + 0x10, fll);
	wr32(rom, bit_c + 0x14, vin);

	/* VIN v1.0: 3 entries (2 active V10 + 1 disabled), 10.0 mV/code + 450.0 mV */
	rom[vin + 0] = 0x10;
	rom[vin + 1] = 9;
	rom[vin + 2] = 3;
	rom[vin + 3] = 3;
	rom[vin + 4] = 0x0a; /* cal_rev=2, disable_allowed=1, cal_type=0->V10 */
	wr32(rom, vin + 5, 0x07082800U);

	/* [0] GPC0 logic ADC (id=3) */
	rom[vin + 9 + 0] = NVBIOS_VIN_TYPE_V10;
	rom[vin + 9 + 1] = 0;
	rom[vin + 9 + 2] = 3;
	/* [1] SRAM ADC (id=10) */
	rom[vin + 12 + 0] = NVBIOS_VIN_TYPE_V10;
	rom[vin + 12 + 1] = 0;
	rom[vin + 12 + 2] = 10;
	/* [2] disabled */
	rom[vin + 15 + 0] = NVBIOS_VIN_TYPE_DISABLED;
	rom[vin + 15 + 1] = 0;
	rom[vin + 15 + 2] = 0xff;

	/* FLL v1.0: 2 entries (1 active GPC0 + 1 disabled) */
	rom[fll + 0] = 0x10;
	rom[fll + 1] = 6;
	rom[fll + 2] = 15;
	rom[fll + 3] = 2;
	wr16(rom, fll + 4, 810);

	/* [0] GPC0 NAFLL (id=3, vin_logic=0, vin_sram=1, mdiv=16, ref=405, ffr=810) */
	rom[fll + 6 + 0] = NVBIOS_NAFLL_TYPE_AVFS;
	rom[fll + 6 + 1] = 0x00;
	rom[fll + 6 + 2] = 3;
	wr16(rom, fll + 6 + 3, (10U << 2) | NVBIOS_NAFLL_VSELECT_MIN);
	rom[fll + 6 + 5] = 0;
	rom[fll + 6 + 6] = 1;
	wr16(rom, fll + 6 + 7, 16U | BIT(5));
	rom[fll + 6 + 9] = 7;
	rom[fll + 6 + 10] = 0;
	wr16(rom, fll + 6 + 11, 405);
	wr16(rom, fll + 6 + 13, 810);

	/* [1] disabled */
	rom[fll + 6 + 15 + 0] = NVBIOS_NAFLL_TYPE_DISABLED;
}

static void test_clock_directory(void)
{
	u8 rom[1024];
	struct nvkm_bios bios = { .data = rom, .size = sizeof(rom) };
	struct nvbios_vin_table vin;
	struct nvbios_nafll_table fll;

	build_valid_rom(rom, sizeof(rom));
	for (int v = 0; v <= 255; v++) {
		if (v == 2)
			continue;
		g_bit_c_ver = v;
		assert(nvbios_vin_parse(&bios, &vin) == -ENOENT && !vin.count);
		assert(nvbios_nafll_parse(&bios, NULL, &fll) == -ENOENT && !fll.count);
	}
	g_bit_c_ver = 2;

	/* Both pointers fit, but the declared directory extends past the image. */
	g_bit_c_off = sizeof(rom) - 24;
	memcpy(rom + g_bit_c_off, rom + 0x40, 24);
	g_bit_c_len = 25;
	assert(nvbios_vin_parse(&bios, &vin) == -EINVAL && !vin.count);
	assert(nvbios_nafll_parse(&bios, NULL, &fll) == -EINVAL && !fll.count);

	/* Each table needs its own complete pointer, independent of later ones. */
	g_bit_c_len = 24;
	assert(!nvbios_vin_parse(&bios, &vin));
	assert(!nvbios_nafll_parse(&bios, &vin, &fll));
	g_bit_c_len = 23;
	assert(nvbios_vin_parse(&bios, &vin) == -EINVAL && !vin.count);
	g_bit_c_len = 20;
	assert(!nvbios_nafll_parse(&bios, NULL, &fll));
	g_bit_c_len = 19;
	assert(nvbios_nafll_parse(&bios, NULL, &fll) == -EINVAL && !fll.count);
}

static void test_ratio_plan(void)
{
	u8 rom[1024];
	struct nvkm_bios bios = { .data = rom, .size = sizeof(rom) };
	struct nvbios_nafll_table f = { .count = 3 };
	struct nvbios_nafll_plan plan;
	const u32 dom = 0x280, prog = 0x300;
	const u32 d = dom + 7, p = prog + 8, stride = 13 + 3 * 3 + 2;
	const u32 ratios = p + stride + 13;

	/* Table order, program order and FLL order are independent. */
	build_valid_rom(rom, sizeof(rom));
	wr32(rom, g_bit_c_off + 8, dom);
	wr32(rom, g_bit_c_off + 12, prog);
	memcpy(rom + dom, (u8[]){ 0x10, 7, 9, 5, 2, 0, 0 }, 7);
	memcpy(rom + d + 9, (u8[]){ 2, 2, 2, 2 }, 4);
	memcpy(rom + d + 18, (u8[]){ 1, 1, 1 }, 3);
	memcpy(rom + d + 36, (u8[]){ 2, 0, 0, 2 }, 4);
	memcpy(rom + prog, (u8[]){ 0x10, 8, 13, 3, 3, 3, 2, 1 }, 8);
	rom[p] = rom[p + stride * 2] = 0x22;
	rom[p + stride] = 0x20;
	wr16(rom, p + 1, 680);
	wr16(rom, p + stride + 1, 1237);
	wr16(rom, p + stride * 2 + 1, 903);
	memcpy(rom + ratios, (u8[]){ 4, 55, 0, 0xff, 0, 0, 1, 73, 0 }, 9);
	f.entries[0].clk_domain = 4;
	f.entries[0].ffr_cutoff_freq_mhz = 679;
	f.entries[1].clk_domain = 1;
	f.entries[1].ffr_cutoff_freq_mhz = 903;
	f.entries[2].clk_domain = 2;
	f.entries[2].ffr_cutoff_freq_mhz = 1000;
	for (u32 i = 0; i < f.count; i++)
		f.entries[i].type = NVBIOS_NAFLL_TYPE_AVFS;

	assert(!nvbios_nafll_plan(&bios, &f, 2, 1237, &plan));
	assert(plan.domains == (BIT(1) | BIT(2) | BIT(4)));
	assert(plan.fr_mask == (BIT(2) | BIT(4)));
	assert(plan.mhz[2] == 1237 && plan.mhz[1] == 903 && plan.mhz[4] == 680);
	assert(nvbios_nafll_plan(&bios, &f, 2, 1238, &plan) == -ERANGE);
	assert(!plan.domains && !plan.fr_mask && !plan.mhz[2]);

	/* The bounded planner respects both the request and the master. */
	assert(!nvbios_nafll_plan_at_most(&bios, &f, 2, 1000, &plan));
	assert(plan.mhz[2] == 1000 && plan.mhz[1] == 730 && plan.mhz[4] == 550);
	assert(!plan.fr_mask);
	assert(!nvbios_nafll_plan_at_most(&bios, &f, 2, 65535, &plan));
	assert(plan.mhz[2] == 1237);

	/* Two FLLs sharing a domain must select the same regime. */
	f.entries[3] = f.entries[1];
	f.entries[3].ffr_cutoff_freq_mhz = 870;
	f.count = 4;
	assert(nvbios_nafll_plan(&bios, &f, 2, 1237, &plan) == -EINVAL);
	assert(!plan.domains && !plan.fr_mask && !plan.mhz[2]);
	assert(!nvbios_nafll_plan_at_most(&bios, &f, 2, 1237, &plan));
	assert(plan.mhz[2] == 1193 && plan.mhz[1] == 870 && plan.mhz[4] == 656);
	assert(plan.fr_mask == BIT(2));

	/* Lowering one rate can enter another domain's disagreement band. */
	f.entries[4] = f.entries[2];
	f.entries[4].ffr_cutoff_freq_mhz = 1200;
	f.entries[5] = f.entries[0];
	f.entries[5].ffr_cutoff_freq_mhz = 540;
	f.count = 6;
	assert(!nvbios_nafll_plan_at_most(&bios, &f, 2, 1237, &plan));
	assert(plan.mhz[2] == 983 && plan.mhz[1] == 717 && plan.mhz[4] == 540);
	assert(!plan.fr_mask);
	assert(!nvbios_nafll_plan(&bios, &f, 2, 983, &plan));
	assert(nvbios_nafll_plan(&bios, &f, 2, 984, &plan) == -EINVAL);

	/* All FLLs agree above the highest cutoff. Do not lower that rate. */
	f.entries[1].ffr_cutoff_freq_mhz = 880;
	assert(!nvbios_nafll_plan_at_most(&bios, &f, 2, 1237, &plan));
	assert(plan.mhz[2] == 1237 && plan.fr_mask == plan.domains);

	/* A later domain can change a regime already assigned this pass. */
	f.entries[4].ffr_cutoff_freq_mhz = 1237;
	assert(!nvbios_nafll_plan_at_most(&bios, &f, 2, 1237, &plan));
	assert(plan.mhz[2] == 983 && !plan.fr_mask);
	f.entries[4].ffr_cutoff_freq_mhz = 1200;
	f.entries[1].ffr_cutoff_freq_mhz = 903;
	f.entries[3].ffr_cutoff_freq_mhz = 0;
	assert(nvbios_nafll_plan_at_most(&bios, &f, 2, 1237, &plan) == -EINVAL);
	assert(!plan.domains && !plan.fr_mask && !plan.mhz[1]);
	f.entries[3].ffr_cutoff_freq_mhz = 870;
	f.entries[3].type = 0x7f;
	assert(nvbios_nafll_plan_at_most(&bios, &f, 2, 1237, &plan) == -EINVAL);
	assert(!plan.domains && !plan.fr_mask && !plan.mhz[2]);
	f.count = 3;

	/* Reject each invalid companion even when the master fits. */
	wr16(rom, p + 1, 679);
	assert(nvbios_nafll_plan(&bios, &f, 2, 1237, &plan) == -ERANGE);
	assert(!nvbios_nafll_plan_at_most(&bios, &f, 2, 1237, &plan));
	assert(plan.mhz[2] == 1236 && plan.mhz[4] == 679 && plan.mhz[1] == 902);
	assert(plan.fr_mask == BIT(2));
	wr16(rom, p + 1, 680);
	wr16(rom, p + stride * 2 + 1, 901);
	assert(!nvbios_nafll_plan_at_most(&bios, &f, 2, 1237, &plan));
	assert(plan.mhz[2] == 1235 && plan.mhz[1] == 901 && plan.mhz[4] == 679);
	wr16(rom, p + stride * 2 + 1, 903);
	rom[p + stride * 2] = 2;
	assert(nvbios_nafll_plan_at_most(&bios, &f, 2, 1237, &plan) == -EOPNOTSUPP);
	assert(!plan.domains && !plan.fr_mask && !plan.mhz[2]);
	assert(nvbios_nafll_plan(&bios, &f, 2, 1237, &plan) == -EOPNOTSUPP);
	rom[p + stride * 2] = 0x22;
	rom[d + 9 + 3] = 0;
	assert(nvbios_nafll_plan(&bios, &f, 2, 1237, &plan) == -EINVAL);
	rom[d + 9 + 3] = 2;
	rom[ratios + 3] = 4;
	assert(nvbios_nafll_plan(&bios, &f, 2, 1237, &plan) == -EINVAL);
	rom[ratios + 3] = 0xff;
	rom[ratios + 6] = 0xff;
	assert(nvbios_nafll_plan(&bios, &f, 2, 1237, &plan) == -EINVAL);
	rom[ratios + 6] = 1;
	rom[ratios + 7] = 0;
	assert(nvbios_nafll_plan(&bios, &f, 2, 1237, &plan) == -ERANGE);
	rom[ratios + 7] = 73;
	rom[d + 20] = 2;
	assert(nvbios_nafll_plan(&bios, &f, 2, 1237, &plan) == -EOPNOTSUPP);
	rom[d + 20] = 1;
	f.entries[1].type = NVBIOS_NAFLL_TYPE_DISABLED;
	assert(nvbios_nafll_plan(&bios, &f, 2, 1237, &plan) == -EINVAL);
	f.entries[1].type = NVBIOS_NAFLL_TYPE_AVFS;
	assert(!plan.domains && !plan.mhz[4]);

	/* Check the full ratio product against the program before narrowing. */
	wr16(rom, p + 1, 65535);
	wr16(rom, p + stride + 1, 65535);
	wr16(rom, p + stride * 2 + 1, 65535);
	rom[ratios + 1] = 200;
	assert(nvbios_nafll_plan(&bios, &f, 2, 40000, &plan) == -ERANGE);
	assert(!nvbios_nafll_plan_at_most(&bios, &f, 2, 40000, &plan));
	assert(plan.mhz[2] == 32767 && plan.mhz[4] == 65534);
	rom[ratios + 1] = 55;
	assert(nvbios_nafll_plan_at_most(&bios, &f, 2, 1, &plan) == -ERANGE);
	assert(!plan.domains && !plan.mhz[2]);
	assert(!nvbios_nafll_plan(&bios, &f, 2, 65535, &plan));
	assert(plan.mhz[4] == 36044 && plan.mhz[1] == 47840);
	assert(nvbios_nafll_plan(&bios, &f, 2, 0, &plan) == -ERANGE);
	assert(nvbios_nafll_plan(&bios, &f, 1, 1237, &plan) == -EINVAL);
	assert(nvbios_nafll_plan(&bios, &f, 32, 1237, &plan) == -EINVAL);

	/* No partial output with a truncated program or oversized domain. */
	bios.size = p + 3 * stride;
	assert(!nvbios_nafll_plan(&bios, &f, 2, 1237, &plan));
	bios.size--;
	assert(nvbios_nafll_plan(&bios, &f, 2, 1237, &plan) == -EINVAL);
	bios.size = sizeof(rom);
	rom[dom + 3] = 33;
	assert(nvbios_nafll_plan(&bios, &f, 2, 1237, &plan) == -EINVAL);
	rom[dom + 3] = 5;

	/* Linked multi-domain monotonic LUT builder */
	{
		struct nvbios_nafll_lut_set set;
		u32 curve[6] = { 450000U, 506249U, 800000U, 700000U, 1100000U, 66000000U };
		u32 f2, f1, f4;

		wr16(rom, p + 1, 680);
		wr16(rom, p + stride + 1, 1237);
		wr16(rom, p + stride * 2 + 1, 903);
		f.count = 3;
		f.lut_master_mask = BIT(0) | BIT(1) | BIT(2);
		for (u32 i = 0; i < 3; i++) {
			f.entries[i].mdiv = 16;
			f.entries[i].ref_freq_mhz = 405;
		}

		assert(nvbios_nafll_build_linked_luts(&bios, &f, 2, curve, 6, 1000, &set) == 0);
		assert(set.domains == (BIT(1) | BIT(2) | BIT(4)));
		assert(set.luts[2].count == 6 && set.luts[1].count == 6 && set.luts[4].count == 6);
		/* idx 1 floors 506249 kHz -> 506 MHz -> ndiv 19 (rounding up 507 -> 20) */
		assert(set.luts[2].ndiv[1] == 19);
		/* idx 3 dip (700 MHz -> ndiv 27) clamps idx 2 (800 MHz) down across all domains */
		assert(set.luts[2].ndiv[2] == set.luts[2].ndiv[3] && set.luts[2].ndiv[3] == 27);
		assert(set.luts[1].ndiv[2] == set.luts[1].ndiv[3]);
		assert(set.luts[4].ndiv[2] == set.luts[4].ndiv[3]);
		/* Ceiling 1000 MHz caps idx 4 (1100 MHz) & idx 5 (1400 MHz) */
		assert(set.luts[2].ndiv[4] == 39 && set.luts[2].ndiv[5] == 39);
		assert(set.luts[1].ndiv[5] == 28 && set.luts[4].ndiv[5] == 21);
		for (u8 k = 0; k < 6; k++) {
			assert(nvbios_nafll_ndiv_khz(&f.entries[2], set.luts[2].ndiv[k], &f2) == 0);
			assert(nvbios_nafll_ndiv_khz(&f.entries[1], set.luts[1].ndiv[k], &f1) == 0);
			assert(nvbios_nafll_ndiv_khz(&f.entries[0], set.luts[4].ndiv[k], &f4) == 0);
			assert(f2 <= 1000000U && f1 <= 730000U && f4 <= 550000U);
			if (k) {
				assert(set.luts[2].ndiv[k] >= set.luts[2].ndiv[k - 1]);
				assert(set.luts[1].ndiv[k] >= set.luts[1].ndiv[k - 1]);
				assert(set.luts[4].ndiv[k] >= set.luts[4].ndiv[k - 1]);
			}
		}

		/* Missing companion master FLL rejected */
		f.lut_master_mask = BIT(1) | BIT(2);
		assert(nvbios_nafll_build_linked_luts(&bios, &f, 2, curve, 6, 1000, &set) == -EINVAL);
		assert(!set.domains && !set.luts[2].count);

		/* Duplicate master FLL for same domain rejected */
		f.entries[3] = f.entries[2];
		f.count = 4;
		f.lut_master_mask = BIT(0) | BIT(1) | BIT(2) | BIT(3);
		assert(nvbios_nafll_build_linked_luts(&bios, &f, 2, curve, 6, 1000, &set) == -EINVAL);
		assert(!set.domains);
		f.count = 3;
		f.lut_master_mask = BIT(0) | BIT(1) | BIT(2);

		/* Failure at idx 0 after populating idx 1..5 clears entire set atomically */
		curve[0] = 0;
		assert(nvbios_nafll_build_linked_luts(&bios, &f, 2, curve, 6, 1000, &set) == -ERANGE);
		assert(!set.domains && !set.luts[2].count && !set.luts[2].ndiv[5]);
	}
	wr32(rom, g_bit_c_off + 12, 0xfffffffcU);
	assert(nvbios_nafll_plan(&bios, &f, 2, 1237, &plan) == -EINVAL);
	assert(!plan.domains);
}

static void test_vin_binding(void)
{
	u8 rom[1024];
	struct nvkm_bios bios = { .data = rom, .size = sizeof(rom) };
	struct nvbios_vin_table vin;
	struct nvbios_vin_v10_map map;
	struct nvbios_vin_v10_record records[] = {
		{ .id = 10, .revision = 2, .slope_uv = 9900, .intercept_uv = 470125 },
		{ .id = 3, .revision = 2, .slope_uv = 10100, .intercept_uv = 465250 },
	};

	/* A disabled slot may retain an ID. Ignore it without compacting. */
	build_valid_rom(rom, sizeof(rom));
	memcpy(rom + 0x200 + 15, rom + 0x200 + 12, 3);
	rom[0x200 + 12] = NVBIOS_VIN_TYPE_DISABLED;
	assert(!nvbios_vin_parse(&bios, &vin));
	assert(!nvbios_vin_bind_v10(&vin, records, 2, &map));
	assert(map.valid == (BIT(0) | BIT(2)));
	assert(map.entries[0].id == 3 && map.entries[0].slope_uv == 10100);
	assert(map.entries[2].id == 10 && map.entries[2].intercept_uv == 470125);
	assert(!map.entries[1].slope_uv);
	assert(vin.slope_uv == 10000 && vin.intercept_uv == 450000);

	/* A bad final record must discard both old and partial bindings. */
	records[1].revision++;
	assert(nvbios_vin_bind_v10(&vin, records, 2, &map) == -EINVAL);
	assert(!map.valid && !map.entries[2].slope_uv && !map.entries[0].id);
	records[1].revision--;
	records[1].id = 10;
	assert(nvbios_vin_bind_v10(&vin, records, 2, &map) == -EINVAL);
	records[1].id = 5;
	assert(nvbios_vin_bind_v10(&vin, records, 2, &map) == -EINVAL);
	records[1].id = 3;
	records[1].slope_uv = 0;
	assert(nvbios_vin_bind_v10(&vin, records, 2, &map) == -EINVAL);
	records[1].slope_uv = 10100;
	assert(nvbios_vin_bind_v10(&vin, records, 1, &map) == -EINVAL);
	assert(nvbios_vin_bind_v10(&vin, records, 0, &map) == -EINVAL);
	assert(nvbios_vin_bind_v10(&vin, records, 256, &map) == -EINVAL);
	assert(nvbios_vin_bind_v10(&vin, NULL, 2, &map) == -EINVAL);
	assert(nvbios_vin_bind_v10(&vin, records, 2, NULL) == -EINVAL);
	vin.cal_type = NVBIOS_VIN_CAL_TYPE_V20;
	assert(nvbios_vin_bind_v10(&vin, records, 2, &map) == -EOPNOTSUPP);
	vin.cal_type = NVBIOS_VIN_CAL_TYPE_V10;
	vin.entries[2].type = NVBIOS_VIN_TYPE_V20;
	assert(nvbios_vin_bind_v10(&vin, records, 2, &map) == -EOPNOTSUPP);
	vin.count = NVBIOS_VIN_MAX_ENTRIES + 1;
	assert(nvbios_vin_bind_v10(&vin, records, 2, &map) == -EINVAL);
	assert(!map.valid);
}

static void test_shared_sensors(void)
{
	u8 rom[1024];
	struct nvkm_bios bios = { .data = rom, .size = sizeof(rom) };
	struct nvbios_vin_table vin;
	struct nvbios_nafll_table f;
	struct nvbios_vin_v10_map map;
	const struct nvbios_vin_v10_record records[] = {
		{ .id = 10, .revision = 2, .slope_uv = 9900 },
		{ .id = 3, .revision = 2, .slope_uv = 10100 },
	};
	u8 *first = rom + 0x106, *last = first + 30;

	/* Two domains share both sensors, with holes in both tables. */
	build_valid_rom(rom, sizeof(rom));
	memcpy(rom + 0x20f, rom + 0x20c, 3);
	rom[0x20c] = NVBIOS_VIN_TYPE_DISABLED;
	first[6] = 2;
	rom[0x103] = 3;
	memcpy(last, first, 15);
	last[1] = 1;
	last[2] = 31;
	assert(!nvbios_vin_parse(&bios, &vin));
	assert(!nvbios_nafll_parse(&bios, &vin, &f));
	assert(!nvbios_vin_bind_v10(&vin, records, 2, &map));
	assert(f.lut_master_mask == (BIT(0) | BIT(2)));
	assert(vin.entries[0].flls_shared_mask == (BIT(3) | BIT(31)));
	assert(vin.entries[2].flls_shared_mask == (BIT(3) | BIT(31)));
	assert(map.entries[f.entries[2].vin_idx_logic].id == 3);
	assert(map.entries[f.entries[2].vin_idx_sram].id == 10);

	/* An unsupported peer must not join an otherwise valid group. */
	last[2] = 7;
	for (int type = 2; type <= 255; type++) {
		last[0] = type;
		assert(nvbios_nafll_parse(&bios, &vin, &f) == -EOPNOTSUPP);
		assert(!f.count && !f.lut_master_mask);
		assert(nvbios_nafll_regime(&f, 0, 999000) == NVBIOS_NAFLL_REGIME_INVALID);
		assert(vin.entries[2].flls_shared_mask == (BIT(3) | BIT(31)));
	}

	last[0] = NVBIOS_NAFLL_TYPE_AVFS;
	last[6] = 1;
	assert(nvbios_nafll_parse(&bios, &vin, &f) == -EINVAL);
	last[6] = NVBIOS_VIN_ID_UNDEFINED;
	assert(nvbios_nafll_parse(&bios, &vin, &f) == -EINVAL);
	last[3] = NVBIOS_NAFLL_VSELECT_LOGIC;
	assert(!nvbios_nafll_parse(&bios, &vin, &f));
	assert(vin.entries[0].flls_shared_mask == (BIT(3) | BIT(7)));
	assert(vin.entries[2].flls_shared_mask == BIT(3));

	/* An old calibration set no longer covers the new device at slot 2. */
	rom[0x211] = 12;
	assert(!nvbios_vin_parse(&bios, &vin));
	assert(!nvbios_nafll_parse(&bios, &vin, &f));
	assert(nvbios_vin_bind_v10(&vin, records, 2, &map) == -EINVAL);
	assert(!map.valid && !map.entries[2].slope_uv);
}

int main(void)
{
	u8 rom[1024];
	struct nvkm_bios bios = { .data = rom, .size = sizeof(rom) };
	struct nvbios_vin_table vin;
	struct nvbios_nafll_table nafll;
	int ret;

	test_clock_directory();
	test_ratio_plan();
	test_vin_binding();
	test_shared_sensors();

	/* 1. Happy path */
	build_valid_rom(rom, sizeof(rom));
	ret = nvbios_vin_parse(&bios, &vin);
	assert(ret == 0);
	assert(vin.version == 0x10);
	assert(vin.count == 3);
	assert(vin.cal_rev == 2);
	assert(vin.disable_allowed);
	assert(vin.cal_type == NVBIOS_VIN_CAL_TYPE_V10);
	assert(vin.slope_uv == 10000U);
	assert(vin.intercept_uv == 450000U);
	assert(vin.entries[0].id == 3);
	assert(vin.entries[1].id == 10);
	assert(vin.entries[2].type == NVBIOS_VIN_TYPE_DISABLED);

	/* Active calibration sources must be identifiable without table order. */
	rom[0x200 + 12 + 2] = 3;
	assert(nvbios_vin_parse(&bios, &vin) == -EINVAL && !vin.count);
	rom[0x200 + 12 + 2] = NVBIOS_VIN_ID_UNDEFINED;
	assert(nvbios_vin_parse(&bios, &vin) == -EINVAL && !vin.count);
	build_valid_rom(rom, sizeof(rom));
	assert(!nvbios_vin_parse(&bios, &vin));

	ret = nvbios_nafll_parse(&bios, &vin, &nafll);
	assert(ret == 0);
	assert(nafll.version == 0x10);
	assert(nafll.count == 2);
	assert(nafll.max_min_freq_mhz == 810);
	assert(nafll.entries[0].type == NVBIOS_NAFLL_TYPE_AVFS);
	assert(nafll.entries[0].id == 3);
	assert(nafll.entries[0].mdiv == 16);
	assert(nafll.entries[0].skip_pldiv_below_dvco_min);
	assert(nafll.entries[0].vselect_mode == NVBIOS_NAFLL_VSELECT_MIN);
	assert(nafll.entries[0].hysteresis_threshold == 10);
	assert(nafll.entries[0].ref_freq_mhz == 405);
	assert(nafll.entries[0].ffr_cutoff_freq_mhz == 810);
	assert(vin.entries[0].flls_shared_mask == BIT(3));
	assert(vin.entries[1].flls_shared_mask == BIT(3));
	assert(nafll.entries[1].type == NVBIOS_NAFLL_TYPE_DISABLED);

	/* Two domains, one disabled slot and sparse hardware IDs. */
	rom[0x103] = 4;
	memcpy(rom + 0x106 + 30, rom + 0x106, 15);
	memcpy(rom + 0x106 + 45, rom + 0x106, 15);
	rom[0x106 + 30 + 2] = 5;
	rom[0x106 + 45 + 2] = 7;
	rom[0x106 + 45 + 1] = 0x10;
	assert(nvbios_nafll_parse(&bios, &vin, &nafll) == 0);
	assert(nafll.lut_master_mask == (BIT(0) | BIT(3)));
	assert(nafll.entries[0].lut_broadcast_mask == (BIT(0) | BIT(2)));
	assert(!nafll.entries[2].lut_broadcast_mask);
	assert(nafll.entries[3].lut_broadcast_mask == BIT(3));
	assert(vin.entries[0].flls_shared_mask == (BIT(3) | BIT(5) | BIT(7)));

	/* A 2x clock is already in domain units. Never halve it here. */
	assert(nvbios_nafll_regime(&nafll, 0, 809999) == NVBIOS_NAFLL_REGIME_FFR);
	assert(nvbios_nafll_regime(&nafll, 0, 810000) == NVBIOS_NAFLL_REGIME_FFR);
	assert(nvbios_nafll_regime(&nafll, 0, 810001) == NVBIOS_NAFLL_REGIME_FR);
	assert(nvbios_nafll_regime(&nafll, 0, 0) == NVBIOS_NAFLL_REGIME_INVALID);
	assert(nvbios_nafll_regime(&nafll, 1, 810000) == NVBIOS_NAFLL_REGIME_INVALID);
	nafll.entries[2].ffr_cutoff_freq_mhz = 900;
	assert(nvbios_nafll_regime(&nafll, 0, 850000) == NVBIOS_NAFLL_REGIME_INVALID);
	assert(nvbios_nafll_regime(&nafll, 0x10, 850000) == NVBIOS_NAFLL_REGIME_FR);
	assert(nvbios_nafll_regime(&nafll, 0, 3600000) == NVBIOS_NAFLL_REGIME_FR);
	nafll.entries[2].type = 0xff;
	assert(nvbios_nafll_regime(&nafll, 0, 3600000) == NVBIOS_NAFLL_REGIME_INVALID);

	/* Failed reparsing leaves the prior VIN masks intact. */
	rom[0x106 + 2] = 9;
	rom[0x106 + 45 + 2] = 5;
	assert(nvbios_nafll_parse(&bios, &vin, &nafll) == -EINVAL);
	assert(!nafll.count && !nafll.lut_master_mask);
	assert(nvbios_nafll_regime(&nafll, 0, 810000) == NVBIOS_NAFLL_REGIME_INVALID);
	assert(vin.entries[0].flls_shared_mask == (BIT(3) | BIT(5) | BIT(7)));
	build_valid_rom(rom, sizeof(rom));
	assert(nvbios_nafll_parse(&bios, &vin, &nafll) == 0);
	assert(vin.entries[0].flls_shared_mask == BIT(3));

	/* Calibration selectors differ from the VIN device type IDs. */
	assert(vin.cal_type == 0);
	rom[0x200 + 4] = 0x1a;
	rom[0x200 + 9] = rom[0x200 + 12] = NVBIOS_VIN_TYPE_V20;
	wr32(rom, 0x200 + 5, (27U << 7) | 65U);
	assert(nvbios_vin_parse(&bios, &vin) == 0);
	assert(vin.cal_type == 1 && vin.gain == 27 && vin.offset == 65);
	assert(vin.slope_uv == 0 && vin.intercept_uv == 0);
	rom[0x200 + 4] = 0x2a;
	assert(nvbios_vin_parse(&bios, &vin) == -EINVAL);

	build_valid_rom(rom, sizeof(rom));
	assert(nvbios_vin_parse(&bios, &vin) == 0);
	wr16(rom, 0x100 + 6 + 3, 3);
	assert(nvbios_nafll_parse(&bios, &vin, &nafll) == -EINVAL);

	/* 2. Truncated VIN table rejected */
	build_valid_rom(rom, sizeof(rom));
	bios.size = 0x200 + 9 + 2;
	assert(nvbios_vin_parse(&bios, &vin) == -EINVAL);
	bios.size = sizeof(rom);

	/* 3. Undefined SRAM VIN allowed only with VSELECT_LOGIC */
	build_valid_rom(rom, sizeof(rom));
	assert(nvbios_vin_parse(&bios, &vin) == 0);
	rom[0x100 + 6 + 6] = NVBIOS_VIN_ID_UNDEFINED;
	assert(nvbios_nafll_parse(&bios, &vin, &nafll) == -EINVAL);
	wr16(rom, 0x100 + 6 + 3, (10U << 2) | NVBIOS_NAFLL_VSELECT_LOGIC);
	assert(nvbios_nafll_parse(&bios, &vin, &nafll) == 0);

	/* 4. Zero mdiv rejected */
	build_valid_rom(rom, sizeof(rom));
	assert(nvbios_vin_parse(&bios, &vin) == 0);
	wr16(rom, 0x100 + 6 + 7, 0);
	assert(nvbios_nafll_parse(&bios, &vin, &nafll) == -EINVAL);

	/* 5. Reference to disabled VIN entry rejected */
	build_valid_rom(rom, sizeof(rom));
	assert(nvbios_vin_parse(&bios, &vin) == 0);
	rom[0x100 + 6 + 5] = 2; /* disabled VIN entry */
	assert(nvbios_nafll_parse(&bios, &vin, &nafll) == -EINVAL);

	/* 6. Missing BIT 'C' returns -ENOENT */
	g_bit_c_present = false;
	assert(nvbios_vin_parse(&bios, &vin) == -ENOENT);
	assert(nvbios_nafll_parse(&bios, NULL, &nafll) == -ENOENT);

	/* 7. GP10x BAR0 VIN V10 calibration fuse register map and decoding */
	{
		u32 reg = 0xdeadbeefU;
		struct nvbios_vin_v10_record rec, gp104_recs[6];
		struct nvbios_vin_table gp104_vin = {};
		struct nvbios_vin_v10_map gp104_map = {};
		const u32 gpc0 = 0x01c6e896U;
		static const struct {
			u8 id;
			u32 reg;
			u32 raw;
			u32 slope_uv;
			u32 icpt_uv;
		} gp104[] = {
			{ NVBIOS_VIN_ID_GPC0, NVBIOS_VIN_GP10X_CAL_GPC0_REG,
			  0x01c6e896U, 10146U, 454750U },
			{ NVBIOS_VIN_ID_GPC1, NVBIOS_VIN_GP10X_CAL_GPC1_REG,
			  0x0000f04cU, 10220U, 458500U },
			{ NVBIOS_VIN_ID_GPC2, NVBIOS_VIN_GP10X_CAL_GPC2_REG,
			  0x00475037U, 10199U, 425500U },
			{ NVBIOS_VIN_ID_GPC3, NVBIOS_VIN_GP10X_CAL_GPC3_REG,
			  0x0040306cU, 10251U, 454000U },
			{ NVBIOS_VIN_ID_SRAM, NVBIOS_VIN_GP10X_CAL_SRAM_REG,
			  0x004110efU, 10379U, 446250U },
			{ NVBIOS_VIN_ID_SYS,  NVBIOS_VIN_GP10X_CAL_SHARED_REG,
			  0x0044e8c7U, 9952U,  435250U },
		};
		unsigned int k;

		assert(nvbios_vin_gp10x_reg(NVBIOS_VIN_ID_SYS, NULL) == -EINVAL);
		assert(nvbios_vin_gp10x_reg(NVBIOS_VIN_ID_UNDEFINED, &reg) == -EINVAL);
		assert(reg == 0);
		assert(nvbios_vin_gp10x_reg(0x09, &reg) == -EINVAL);
		assert(nvbios_vin_gp10x_reg(NVBIOS_VIN_ID_LTC, &reg) == 0 &&
		       reg == NVBIOS_VIN_GP10X_CAL_SHARED_REG);
		assert(nvbios_vin_gp10x_reg(NVBIOS_VIN_ID_XBAR, &reg) == 0 &&
		       reg == NVBIOS_VIN_GP10X_CAL_SHARED_REG);
		assert(nvbios_vin_gp10x_reg(NVBIOS_VIN_ID_GPC4, &reg) == 0 &&
		       reg == NVBIOS_VIN_GP10X_CAL_GPC4_REG);
		assert(nvbios_vin_gp10x_reg(NVBIOS_VIN_ID_GPC5, &reg) == 0 &&
		       reg == NVBIOS_VIN_GP10X_CAL_GPC5_REG);

		gp104_vin.version = 0x10;
		gp104_vin.cal_rev = 2;
		gp104_vin.cal_type = NVBIOS_VIN_CAL_TYPE_V10;
		gp104_vin.count = 6;
		for (k = 0; k < 6; k++) {
			assert(nvbios_vin_gp10x_reg(gp104[k].id, &reg) == 0);
			assert(reg == gp104[k].reg);
			assert(nvbios_vin_decode_gp10x_v10(gp104[k].id, 2, gpc0,
							   gp104[k].raw,
							   &gp104_recs[k]) == 0);
			assert(gp104_recs[k].id == gp104[k].id);
			assert(gp104_recs[k].revision == 2);
			assert(gp104_recs[k].slope_uv == gp104[k].slope_uv);
			assert(gp104_recs[k].intercept_uv == gp104[k].icpt_uv);
			gp104_vin.entries[k].type = NVBIOS_VIN_TYPE_V10;
			gp104_vin.entries[k].id = gp104[k].id;
		}
		assert(nvbios_vin_bind_v10(&gp104_vin, gp104_recs, 6, &gp104_map) == 0);
		assert(gp104_map.valid == 0x3fU);
		assert(gp104_map.entries[4].intercept_uv == 446250U);
		assert(gp104_map.entries[5].slope_uv == 9952U);

		/* Reject NULL, invalid IDs, zero/all-ones link-loss sentinels, and underflow. */
		assert(nvbios_vin_decode_gp10x_v10(NVBIOS_VIN_ID_GPC0, 2, gpc0, 0, NULL) == -EINVAL);
		assert(nvbios_vin_decode_gp10x_v10(NVBIOS_VIN_ID_UNDEFINED, 2, gpc0, 0, &rec) == -EINVAL);
		assert(nvbios_vin_decode_gp10x_v10(NVBIOS_VIN_ID_GPC0, 2, 0, 0, &rec) == -EINVAL);
		assert(nvbios_vin_decode_gp10x_v10(NVBIOS_VIN_ID_GPC0, 2, ~0U, 0, &rec) == -EINVAL);
		assert(nvbios_vin_decode_gp10x_v10(NVBIOS_VIN_ID_GPC0, 2, 0x01c6c000U, 0, &rec) == -EINVAL);
		assert(nvbios_vin_decode_gp10x_v10(NVBIOS_VIN_ID_GPC1, 2, gpc0, ~0U, &rec) == -EINVAL);
		/* Intercept underflow: gpc0=10 mV, delta=-20 mV */
		assert(nvbios_vin_decode_gp10x_v10(NVBIOS_VIN_ID_GPC1, 2,
						   (10U << 16) | (10U << 10),
						   BIT(22) | (20U << 14), &rec) == -EINVAL);
		/* Slope underflow: gpc0 slope=1 mV/code, delta=-1 mV/code -> 0 slope */
		assert(nvbios_vin_decode_gp10x_v10(NVBIOS_VIN_ID_GPC1, 2,
						   (450U << 16) | (1U << 10),
						   BIT(11) | BIT(10), &rec) == -EINVAL);
		assert(!rec.slope_uv && !rec.intercept_uv);
	}

	/* 8. GP10x NAFLL LUT voltage indexing and NDIV floor quantization */
	{
		struct nvbios_nafll_entry e = {
			.type = NVBIOS_NAFLL_TYPE_AVFS,
			.mdiv = 16,
			.ref_freq_mhz = 405,
		};
		u32 uv = 1, khz = 1, next_khz = 0;
		u8 ndiv = 1;

		assert(nvbios_nafll_lut_uv(0, NULL) == -EINVAL);
		assert(nvbios_nafll_lut_uv(0, &uv) == 0 && uv == 450000U);
		assert(nvbios_nafll_lut_uv(99, &uv) == 0 && uv == 1440000U);
		assert(nvbios_nafll_lut_uv(100, &uv) == -EINVAL && uv == 0);

		/* Exact 1822.5 MHz core (3645 MHz gpc2 -> NDIV 144) and floor below it */
		assert(nvbios_nafll_ndiv(&e, 3645000U, &ndiv) == 0 && ndiv == 144);
		assert(nvbios_nafll_ndiv_khz(&e, ndiv, &khz) == 0 && khz == 3645000U);
		assert(nvbios_nafll_ndiv(&e, 3644999U, &ndiv) == 0 && ndiv == 143);
		assert(nvbios_nafll_ndiv_khz(&e, ndiv, &khz) == 0 && khz == 3619687U);
		assert(nvbios_nafll_ndiv_khz(&e, (u8)(ndiv + 1), &next_khz) == 0 &&
		       next_khz > 3644999U);

		/* 1911 MHz core ceiling (3822000 kHz gpc2): NDIV 151 is 3822187 > ceiling -> 150 */
		assert(nvbios_nafll_ndiv(&e, 3822000U, &ndiv) == 0 && ndiv == 150);
		assert(nvbios_nafll_ndiv_khz(&e, 150, &khz) == 0 && khz == 3796875U);
		assert(nvbios_nafll_ndiv_khz(&e, 151, &next_khz) == 0 && next_khz == 3822187U);

		/* Bounds: below NDIV 1, above NDIV 255, invalid/disabled descriptors, zero ndiv */
		assert(nvbios_nafll_ndiv(&e, 25312U, &ndiv) == -ERANGE && ndiv == 0);
		assert(nvbios_nafll_ndiv(&e, 6480000U, &ndiv) == -ERANGE && ndiv == 0);
		assert(nvbios_nafll_ndiv(&e, 0, &ndiv) == -EINVAL);
		assert(nvbios_nafll_ndiv(&e, 3645000U, NULL) == -EINVAL);
		assert(nvbios_nafll_ndiv_khz(&e, 0, &khz) == -EINVAL && khz == 0);
		assert(nvbios_nafll_ndiv_khz(&e, 144, NULL) == -EINVAL);
		e.type = NVBIOS_NAFLL_TYPE_DISABLED;
		assert(nvbios_nafll_ndiv(&e, 3645000U, &ndiv) == -EINVAL);
		assert(nvbios_nafll_ndiv_khz(&e, 144, &khz) == -EINVAL);
	}

	/* 9. Monotonic GP10x NAFLL LUT builder with ceiling and downward clamp */
	{
		struct nvbios_nafll_entry e = {
			.type = NVBIOS_NAFLL_TYPE_AVFS,
			.mdiv = 16,
			.ref_freq_mhz = 405,
		};
		struct nvbios_nafll_lut lut;
		u32 curve[NVBIOS_NAFLL_LUT_COUNT_GP10X];
		u32 k, prev = 0;
		u8 i;

		for (i = 0; i < NVBIOS_NAFLL_LUT_COUNT_GP10X; i++)
			curve[i] = 1000000U + (u32)i * 40000U;
		/* Non-monotonic dip at index 20: lower indices must clamp down, never up */
		curve[20] = 1500000U;

		assert(nvbios_nafll_build_lut(&e, curve, NVBIOS_NAFLL_LUT_COUNT_GP10X,
					      3797000U, &lut) == 0);
		assert(lut.count == NVBIOS_NAFLL_LUT_COUNT_GP10X);
		for (i = 0; i < lut.count; i++) {
			u32 eff = curve[i] < 3797000U ? curve[i] : 3797000U;

			assert(nvbios_nafll_ndiv_khz(&e, lut.ndiv[i], &k) == 0);
			assert(k <= eff);
			assert(lut.ndiv[i] >= prev);
			prev = lut.ndiv[i];
		}
		/* Index 20 (1500 MHz -> NDIV 59) clamps index 19 (1760 MHz) down to 59 */
		assert(lut.ndiv[20] == 59 && lut.ndiv[19] == 59 && lut.ndiv[21] > 59);
		/* Top entries capped at 3797 MHz -> NDIV 150 (3796.875 MHz) */
		assert(lut.ndiv[99] == 150);

		/* Error cases leave output cleared and reject OOB/zero/overflow entries */
		assert(nvbios_nafll_build_lut(&e, curve, 100, 3797000U, NULL) == -EINVAL);
		assert(nvbios_nafll_build_lut(&e, curve, 0, 3797000U, &lut) == -EINVAL &&
		       !lut.count);
		assert(nvbios_nafll_build_lut(&e, curve, 101, 3797000U, &lut) == -EINVAL &&
		       !lut.count);
		assert(nvbios_nafll_build_lut(&e, curve, 100, 0, &lut) == -EINVAL &&
		       !lut.count);
		curve[0] = 0;
		assert(nvbios_nafll_build_lut(&e, curve, 100, 3797000U, &lut) == -EINVAL &&
		       !lut.count && !lut.ndiv[99]);
	}

	/* Regression 1: multi-image truncated VIN table must be rejected before read */
	{
		u8 rom[0x380];
		struct nvkm_bios bios = {
			.data = rom,
			.size = sizeof(rom),
			.image0_size = 0x100,
			.imaged_addr = 0x300,
		};
		struct nvbios_vin_table vin;
		u32 log_vin = 0x170; /* translates to 0x370: 16 bytes left, fits header+1 entry only */
		u32 phys_vin = 0x370;

		memset(rom, 0, sizeof(rom));
		g_bit_c_present = true;
		g_bit_c_ver = 2;
		g_bit_c_off = 0x40;
		g_bit_c_len = 0x30;
		wr32(rom, 0x40 + 0x14, log_vin);
		rom[phys_vin + 0] = 0x10; /* ver */
		rom[phys_vin + 1] = 0x09; /* hdr_sz */
		rom[phys_vin + 2] = 0x05; /* ent_sz */
		rom[phys_vin + 3] = 0x03; /* ent_cnt=3 -> needs 9+15=24 bytes > 16 bytes left */
		assert(nvbios_vin_parse(&bios, &vin) == -EINVAL && !vin.count);

		/* Valid 1-entry table at same translated offset (9+5=14 <= 16 bytes) succeeds */
		rom[phys_vin + 3] = 0x01;
		wr32(rom, phys_vin + 5, (10U << 10) | (450U << 18)); /* slope=10mV, icpt=450mV */
		rom[phys_vin + 9 + 0] = NVBIOS_VIN_TYPE_V10;
		rom[phys_vin + 9 + 1] = 0x01;
		rom[phys_vin + 9 + 2] = NVBIOS_VIN_ID_GPC0;
		assert(nvbios_vin_parse(&bios, &vin) == 0 && vin.count == 1);
	}

	/* Regression 2: broadcast peers with mismatched MDIV/ref must be rejected */
	{
		u8 rom[1024];
		struct nvkm_bios bios = { .data = rom, .size = sizeof(rom) };
		struct nvbios_nafll_table fll = {};
		struct nvbios_nafll_lut_set set;
		const u32 dom = 0x280, prog = 0x300;
		const u32 d = dom + 7, p = prog + 8;
		u32 curve[2] = { 900000U, 1000000U };

		build_valid_rom(rom, sizeof(rom));
		/* Enable peer FLL entry [1] on same domain with mismatched MDIV=15 */
		memcpy(rom + 0x106 + 15, rom + 0x106, 15);
		rom[0x106 + 15 + 2] = 4;
		wr16(rom, 0x106 + 15 + 7, 15U | BIT(5));
		assert(nvbios_nafll_parse(&bios, NULL, &fll) == -EINVAL && !fll.count);

		/* Also reject mismatched peer MDIV passed directly into linked LUT builder */
		build_valid_rom(rom, sizeof(rom));
		wr32(rom, g_bit_c_off + 8, dom);
		wr32(rom, g_bit_c_off + 12, prog);
		memcpy(rom + dom, (u8[]){ 0x10, 7, 9, 1, 0, 0, 0 }, 7);
		memcpy(rom + d, (u8[]){ 1, 0, 0 }, 3);
		memcpy(rom + prog, (u8[]){ 0x10, 8, 13, 1, 3, 1, 2, 1 }, 8);
		rom[p + 0] = 0x20; wr16(rom, p + 1, 2000); rom[p + 13] = 0xff;
		fll.count = 2;
		fll.lut_master_mask = BIT(0);
		fll.entries[0].type = NVBIOS_NAFLL_TYPE_AVFS;
		fll.entries[0].clk_domain = 0;
		fll.entries[0].ref_freq_mhz = 405;
		fll.entries[0].mdiv = 16;
		fll.entries[0].ffr_cutoff_freq_mhz = 900;
		fll.entries[0].lut_broadcast_mask = BIT(0) | BIT(1);
		fll.entries[1] = fll.entries[0];
		fll.entries[1].mdiv = 15;
		assert(nvbios_nafll_build_linked_luts(&bios, &fll, 0, curve, 2,
						      1000, &set) == -EINVAL);
	}

	/* Regression 3: NDIV floor quantization re-entering mixed cutoff band */
	{
		u8 rom[1024];
		struct nvkm_bios bios = { .data = rom, .size = sizeof(rom) };
		struct nvbios_nafll_table fll = {};
		struct nvbios_nafll_plan plan;
		struct nvbios_nafll_lut_set set;
		const u32 dom = 0x280, prog = 0x300;
		const u32 d = dom + 7, p = prog + 8;
		u32 curve[2] = { 900000U, 1000000U };
		u32 q_khz = 0;

		build_valid_rom(rom, sizeof(rom));
		wr32(rom, g_bit_c_off + 8, dom);
		wr32(rom, g_bit_c_off + 12, prog);
		memcpy(rom + dom, (u8[]){ 0x10, 7, 9, 1, 0, 0, 0 }, 7);
		memcpy(rom + d, (u8[]){ 1, 0, 0 }, 3);
		memcpy(rom + prog, (u8[]){ 0x10, 8, 13, 1, 3, 1, 2, 1 }, 8);
		rom[p + 0] = 0x20; wr16(rom, p + 1, 2000); rom[p + 13] = 0xff;

		/*
		 * 405 MHz / 16 = 25.3125 MHz step. Request 1000 MHz quantizes to
		 * NDIV 39 = 987.1875 MHz, which lands strictly between 960 and 990 MHz
		 * (INVALID mixed regime). Exact plan must reject; bounded plan and
		 * linked LUT builder must replan down to <= 960 MHz (NDIV 37, FFR).
		 */
		fll.count = 2;
		fll.lut_master_mask = BIT(0);
		fll.entries[0].type = NVBIOS_NAFLL_TYPE_AVFS;
		fll.entries[0].clk_domain = 0;
		fll.entries[0].ref_freq_mhz = 405;
		fll.entries[0].mdiv = 16;
		fll.entries[0].ffr_cutoff_freq_mhz = 960;
		fll.entries[0].lut_broadcast_mask = BIT(0) | BIT(1);
		fll.entries[1] = fll.entries[0];
		fll.entries[1].ffr_cutoff_freq_mhz = 990;

		assert(nvbios_nafll_plan(&bios, &fll, 0, 1000, &plan) == -EINVAL);
		assert(nvbios_nafll_plan_at_most(&bios, &fll, 0, 1000, &plan) == 0);
		assert(plan.mhz[0] == 960 && !plan.fr_mask);
		assert(nvbios_nafll_build_linked_luts(&bios, &fll, 0, curve, 2,
						      1000, &set) == 0);
		assert(set.luts[0].ndiv[1] == 37);
		assert(nvbios_nafll_ndiv_khz(&fll.entries[0], set.luts[0].ndiv[1],
					     &q_khz) == 0);
		assert(nvbios_nafll_regime(&fll, 0, q_khz) == NVBIOS_NAFLL_REGIME_FFR);
	}

	printf("gp10x-nafll-vbios-tests: all passed\n");
	return 0;
}
"""


def build_source(mutation: str | None) -> str:
    hdr = (ROOT / "drivers/gpu/drm/nouveau/include/nvkm/subdev/bios/nafll.h").read_text()
    src = (ROOT / "drivers/gpu/drm/nouveau/nvkm/subdev/bios/nafll.c").read_text()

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
    ap.add_argument("--out", default="/tmp/nouveau-gp10x-nafll-vbios-tests")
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
