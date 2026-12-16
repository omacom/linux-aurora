#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Host tests for GP10x LS PMU NAFLL VBIOS-driven descriptor builders and guards."""

import argparse
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]


MUTATIONS = {
    "drop-fw-version-gate": (
        "\tif (!bios || !ss_mem || app_version != NV_PMU_APP_VERSION_GP10X_580 ||",
        "\t(void)app_version;\n\tif (!bios || !ss_mem ||",
    ),
    "drop-vin-cal-check": (
        "\t\tif (!(cal->valid & BIT(i)) || !cal->entries[i].slope_uv)\n\t\t\treturn -EINVAL;",
        "\t\t/* mutated: allow uncalibrated VIN */",
    ),
    "drop-volt-bounds": (
        "\tif (psv->scale_uv <= 0 || !psv->freq_hz ||\n"
        "\t    min_uv < 500000U || max_uv < min_uv || max_uv > 1250000U)\n"
        "\t\treturn -EINVAL;",
        "\tif (psv->scale_uv <= 0 || !psv->freq_hz)\n\t\treturn -EINVAL;",
    ),
    "drop-fll-gpc-master-req": (
        "\tif (!active_mask || !found_gpc || !(clk_dom_mask & BIT(0)))\n\t\treturn -EINVAL;",
        "\tif (!active_mask)\n\t\treturn -EINVAL;",
    ),
    "drop-snap-ndiv-min": (
        "\tif (ndiv < GP102_NAFLL_NDIV_MIN)\n\t\treturn 0;",
        "\t/* mutated: allow NDIV below minimum */",
    ),
    "drop-snap-ndiv-max": (
        "\tif (ndiv > GP102_NAFLL_NDIV_MAX)\n\t\tndiv = GP102_NAFLL_NDIV_MAX;",
        "\t/* mutated: allow NDIV above maximum */",
    ),
    "drop-lut-verify": (
        "\tif (nvkm_rd32(device, GP102_NAFLL_GPC_LUT_CFG_REG) !=\n"
        "\t    GP102_NAFLL_GPC_LUT_CFG_EXPECT ||\n"
        "\t    !(nvkm_rd32(device, GP102_NAFLL_GPC_LUT_CTL_REG) &\n"
        "\t      GP102_NAFLL_GPC_LUT_EN_BIT)) {",
        "\tif (0) {",
    ),
    "drop-halt-fail-closed": (
        "\tif (ret || (cpuctl & GP102_NAFLL_FLCN_CPUCTL_HALTED)) {",
        "\t(void)cpuctl;\n\tif (ret) {",
    ),
    "drop-slave-clk-info-req": (
        "\tif (clk_dom_mask & BIT(1)) {\n"
        "\t\tif (!info->xbar_fmax_mhz || !info->xbar_ratio)\n"
        "\t\t\treturn -EINVAL;",
        "\tif (clk_dom_mask & BIT(1)) {",
    ),
    "drop-ss-bounds-check": (
        "\tss_size = nvkm_memory_size(ss_mem);\n"
        "\tif (!len || (u64)ss_off > ss_size || len > ss_size - ss_off)\n"
        "\t\treturn -EINVAL;",
        "\tss_size = nvkm_memory_size(ss_mem);\n\t(void)ss_size;",
    ),
    "drop-dirty-nafll-check": (
        "\tif (clk->cur_src == GP100_SRC_PMU_NAFLL || clk->nafll_dirty) {",
        "\tif (clk->cur_src == GP100_SRC_PMU_NAFLL) {",
    ),
    "strand-on-pmu-restore-fail": (
        "\t\t} else {\n"
        "\t\t\tu32 park_ddiv = 2, park_khz;",
        "\t\t} else {\n"
        "\t\t\treturn -ENODEV;\n"
        "\t\t\tu32 park_ddiv = 2, park_khz;",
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
#include <stdlib.h>
#include <string.h>

typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
typedef int8_t s8;
typedef int16_t s16;
typedef int32_t s32;
typedef int64_t s64;

#define BIT(n) (1U << (n))
#define U32_MAX UINT32_MAX
#define GFP_KERNEL 0
#define READ_ONCE(x) (x)
#define WRITE_ONCE(x, v) ((x) = (v))
#define smp_load_acquire(p) (*(p))
#define smp_store_release(p, v) (*(p) = (v))
#define min(a, b) ((a) < (b) ? (a) : (b))
#define max(a, b) ((a) > (b) ? (a) : (b))
#define max_t(t, a, b) max((t)(a), (t)(b))
#define DIV_ROUND_UP(n, d) (((n) + (d) - 1U) / (d))
#define DIV_ROUND_CLOSEST(n, d) (((n) + ((d) / 2U)) / (d))

static inline void *kzalloc(size_t n, int flags)
{
	(void)flags;
	return calloc(1, n);
}

static inline void kfree(const void *p)
{
	free((void *)p);
}

static inline void put_unaligned_le16(u16 val, void *p)
{
	u8 *b = p;

	b[0] = val & 0xff;
	b[1] = (val >> 8) & 0xff;
}

static inline void put_unaligned_le32(u32 val, void *p)
{
	u8 *b = p;

	b[0] = val & 0xff;
	b[1] = (val >> 8) & 0xff;
	b[2] = (val >> 16) & 0xff;
	b[3] = (val >> 24) & 0xff;
}

static inline u16 get_le16(const u8 *b)
{
	return (u16)b[0] | ((u16)b[1] << 8);
}

static inline u32 get_le32(const u8 *b)
{
	return (u32)b[0] | ((u32)b[1] << 8) | ((u32)b[2] << 16) | ((u32)b[3] << 24);
}

struct nvkm_bar { int dummy; };
struct nvkm_memory {
	u8 data[0x200000];
	u64 size;
};
static u64 nvkm_memory_size(struct nvkm_memory *m)
{
	return m->size ? m->size : sizeof(m->data);
}
struct nvkm_bios {
	u8 data[4096];
	u32 size;
	u32 image0_size;
	u32 imaged_addr;
	bool valid_clk;
};
struct nvkm_pmu;
struct nvkm_device {
	struct nvkm_bios *bios;
	struct nvkm_bar *bar;
	struct nvkm_pmu *pmu;
	u32 lut_cfg;
	u32 lut_ctl;
	u32 fuse_rev;
	u32 fuse_gpc0;
	u32 fuse_delta[16];
	u32 nafll_sel_reg;
	int nafll_sel_writes;
	bool gpu_lost;
};
struct nvkm_subdev { struct nvkm_device *device; };
struct nvkm_falcon { u32 cpuctl; };
struct nvkm_pmu {
	struct nvkm_subdev subdev;
	struct nvkm_falcon falcon;
	int rpc_calls;
	int fail_rpc_at;
	u8 last_unit;
	u8 last_fn;
	u32 last_gpc2_khz;
};

struct bit_entry {
	u8 version;
	u16 length;
	u16 offset;
};

struct nv_pmu_rpc_hdr {
	u8 unit_id;
	u8 function;
	u8 flags;
	u8 flcn_status;
	u32 exec_time_pmu_ns;
	u32 rsvd;
	u8 task_id;
	u8 pad[3];
};

#define NV_PMU_UNIT_CLK 0x0d
#define NV_PMU_UNIT_VOLT 0x0e
#define NV_PMU_APP_VERSION_GP10X_580 0x02525889U
#define NV_PMU_BOARDOBJGRP_CMD_RPC 0x00
#define NV_PMU_BOARDOBJGRP_CMD_SET 0
#define NV_PMU_BOARDOBJGRP_TYPE_E32 1
#define NV_PMU_BOARDOBJGRP_TYPE_E255 2
#define NV_PMU_CLK_CLASS_DOMAIN 0x01
#define NV_PMU_CLK_CLASS_PROG 0x02
#define NV_PMU_CLK_CLASS_VIN_DEVICE 0x03
#define NV_PMU_CLK_CLASS_FLL_DEVICE 0x04
#define NV_PMU_CLK_CLASS_VF_POINT 0x05
#define NV_PMU_CLK_RPC_LOAD 0x0a
#define NV_PMU_CLK_RPC_VF_CHANGE_INJECT 0x0b
#define NV_PMU_CLK_LOAD_FEATURE_FLL 1
#define NV_PMU_CLK_LOAD_FEATURE_VIN 2
#define NV_PMU_CLK_LOAD_FEATURE_DOMAIN 5
#define NV_PMU_CLK_LOAD_ACTION_FLL_LUT_PROG 0x01U
#define NV_PMU_CLK_LOAD_ACTION_VIN_LOAD 0x10U
#define NV_PMU_CLK_DOMAIN_GPC2CLK 0x1000U
#define NV_PMU_CLK_DOMAIN_XBAR2CLK 0x4000U
#define NV_PMU_CLK_DOMAIN_SYS2CLK 0x8000U
#define NV_PMU_VOLT_CLASS_RAIL 0x12
#define NV_PMU_VOLT_CLASS_DEVICE 0x13
#define NV_PMU_VOLT_CLASS_POLICY 0x14
#define NV_PMU_VOLT_RPC_LOAD 0x03
#define NV_PMU_SS_OFF_CLK_VIN_SET 0x079500U
#define NV_PMU_SS_OFF_CLK_DOM_SET 0x079d30U
#define NV_PMU_SS_OFF_CLK_FLL_SET 0x07ebc0U
#define NV_PMU_SS_OFF_CLK_PROG_SET 0x07f3f0U
#define NV_PMU_SS_OFF_CLK_VFP_SET 0x08a370U
#define NV_PMU_SS_OFF_VOLT_DEV_SET 0x1e4b50U
#define NV_PMU_SS_OFF_VOLT_POL_SET 0x1e5360U
#define NV_PMU_SS_OFF_VOLT_RAIL_SET 0x1e5770U

#define nvkm_debug(s, ...) ((void)(s))
#define nvkm_info(s, ...) ((void)(s))
#define nvkm_warn(s, ...) ((void)(s))
#define nvkm_error(s, ...) ((void)(s))

static void nvkm_kmap(struct nvkm_memory *m) { (void)m; }
static void nvkm_done(struct nvkm_memory *m) { (void)m; }
static void nvkm_bar_flush(struct nvkm_bar *b) { (void)b; }
static void nvkm_wobj(struct nvkm_memory *m, u32 off, const void *src, size_t len)
{
	assert(off + len <= sizeof(m->data));
	memcpy(m->data + off, src, len);
}

static u32 nvkm_falcon_rd32(struct nvkm_falcon *f, u32 addr)
{
	assert(addr == 0x100U);
	return f->cpuctl;
}

static u32 nvkm_rd32(struct nvkm_device *d, u32 addr)
{
	if (d->gpu_lost)
		return ~0U;
	if (addr == 0x000000U)
		return 0x134000a1U;
	if (addr == 0x132a40U)
		return d->lut_cfg;
	if (addr == 0x132a54U)
		return d->lut_ctl;
	if (addr == 0x02164cU)
		return d->fuse_rev;
	if (addr == 0x021650U)
		return d->fuse_gpc0;
	if (addr == 0x021654U)
		return d->fuse_delta[4];
	if (addr == 0x021658U)
		return d->fuse_delta[5];
	if (addr == 0x02165cU)
		return d->fuse_delta[6];
	if (addr == 0x021668U)
		return d->fuse_delta[0];
	if (addr == 0x02166cU)
		return d->fuse_delta[10];
	if (addr == 0x132844U)
		return d->nafll_sel_reg;
	return 0;
}

static void nvkm_wr32(struct nvkm_device *d, u32 addr, u32 val)
{
	if (addr == 0x132844U) {
		d->nafll_sel_reg = val;
		d->nafll_sel_writes++;
	}
}

static int nvkm_pmu_rpc(struct nvkm_pmu *pmu, u8 unit_id, void *rpc, u16 rpc_size)
{
	struct nv_pmu_rpc_hdr *hdr = rpc;

	pmu->rpc_calls++;
	pmu->last_unit = unit_id;
	pmu->last_fn = hdr->function;
	if (unit_id == NV_PMU_UNIT_CLK &&
	    hdr->function == NV_PMU_CLK_RPC_VF_CHANGE_INJECT &&
	    rpc_size >= sizeof(*hdr) + 12) {
		pmu->last_gpc2_khz = get_le32((const u8 *)rpc + sizeof(*hdr) + 8);
	}
	if (pmu->fail_rpc_at && pmu->rpc_calls == pmu->fail_rpc_at)
		return -ETIMEDOUT;
	hdr->flcn_status = 0;
	return 0;
}

static u8 nvbios_rd08(struct nvkm_bios *b, u32 a)
{
	assert(a < b->size);
	return b->data[a];
}

static u16 nvbios_rd16(struct nvkm_bios *b, u32 a)
{
	assert(a + 2 <= b->size);
	return get_le16(b->data + a);
}

static u32 nvbios_rd32(struct nvkm_bios *b, u32 a)
{
	assert(a + 4 <= b->size);
	return get_le32(b->data + a);
}

static int bit_entry(struct nvkm_bios *b, u8 type, struct bit_entry *bit)
{
	if (type == 'C' && b->valid_clk) {
		bit->version = 2;
		bit->length = 0x18;
		bit->offset = 0x40;
		return 0;
	}
	return -ENOENT;
}
"""

HARNESS_STUBS = r"""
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

static struct nvbios_volt_psv fake_psv;
static struct nvbios_vin_table fake_vin;
static struct nvbios_nafll_table fake_fll;

static int nvbios_volt_psv_parse(struct nvkm_bios *bios, struct nvbios_volt_psv *info)
{
	(void)bios;
	*info = fake_psv;
	return 0;
}

int nvbios_vin_parse(struct nvkm_bios *bios, struct nvbios_vin_table *vin)
{
	(void)bios;
	*vin = fake_vin;
	return 0;
}

int nvbios_nafll_parse(struct nvkm_bios *bios, struct nvbios_vin_table *vin,
		       struct nvbios_nafll_table *nafll)
{
	(void)bios;
	(void)vin;
	*nafll = fake_fll;
	return 0;
}

int nvbios_vin_gp10x_reg(u8 id, u32 *addr)
{
	switch (id) {
	case NVBIOS_VIN_ID_GPC0: *addr = NVBIOS_VIN_GP10X_CAL_GPC0_REG; return 0;
	case NVBIOS_VIN_ID_GPC1: *addr = NVBIOS_VIN_GP10X_CAL_GPC1_REG; return 0;
	case NVBIOS_VIN_ID_GPC2: *addr = NVBIOS_VIN_GP10X_CAL_GPC2_REG; return 0;
	case NVBIOS_VIN_ID_GPC3: *addr = NVBIOS_VIN_GP10X_CAL_GPC3_REG; return 0;
	case NVBIOS_VIN_ID_SRAM: *addr = NVBIOS_VIN_GP10X_CAL_SRAM_REG; return 0;
	case NVBIOS_VIN_ID_SYS:  *addr = NVBIOS_VIN_GP10X_CAL_SHARED_REG; return 0;
	default: return -EINVAL;
	}
}

int nvbios_vin_decode_gp10x_v10(u8 id, u8 rev, u32 gpc0_raw, u32 delta_raw,
				struct nvbios_vin_v10_record *rec)
{
	(void)rev;
	(void)gpc0_raw;
	if (!delta_raw)
		return -EINVAL;
	rec->id = id;
	rec->revision = rev;
	rec->slope_uv = 9800U + id * 10U;
	rec->intercept_uv = 450000U;
	return 0;
}

int nvbios_vin_bind_v10(const struct nvbios_vin_table *vin,
			const struct nvbios_vin_v10_record *records,
			unsigned int count, struct nvbios_vin_v10_map *map)
{
	unsigned int i, j;

	memset(map, 0, sizeof(*map));
	for (i = 0; i < vin->count; i++) {
		for (j = 0; j < count; j++) {
			if (records[j].id == vin->entries[i].id) {
				map->entries[i] = records[j];
				map->valid |= BIT(i);
			}
		}
	}
	return 0;
}

int nvbios_nafll_ndiv(const struct nvbios_nafll_entry *entry,
		      u32 target_khz, u8 *ndiv)
{
	u64 n;

	if (!entry || !entry->ref_freq_mhz || !entry->mdiv || !ndiv)
		return -EINVAL;
	n = ((u64)target_khz * entry->mdiv) / ((u64)entry->ref_freq_mhz * 1000ULL);
	if (n > NVBIOS_NAFLL_NDIV_MAX)
		n = NVBIOS_NAFLL_NDIV_MAX;
	*ndiv = (u8)n;
	return 0;
}

int nvbios_nafll_ndiv_khz(const struct nvbios_nafll_entry *entry,
			  u8 ndiv, u32 *khz)
{
	if (!entry || !entry->ref_freq_mhz || !entry->mdiv || !khz)
		return -EINVAL;
	*khz = (u32)(((u64)ndiv * entry->ref_freq_mhz * 1000ULL) / entry->mdiv);
	return 0;
}
"""


HARNESS_TESTS = r"""
static void build_gp104_fixture(struct nvkm_bios *bios, struct nvkm_device *dev,
				struct nvkm_pmu *pmu, struct nvkm_bar *bar)
{
	static const u8 vin_ids[6] = { 3, 4, 5, 6, 10, 0 };
	static const u32 vin_masks[6] = { 0x08, 0x10, 0x20, 0x40, 0x7d, 0x05 };
	static const u8 fll_ids[6] = { 3, 4, 5, 6, 0, 2 };
	static const u8 fll_doms[6] = { 0, 0, 0, 0, 3, 1 };
	static const u8 fll_vlogic[6] = { 0, 1, 2, 3, 5, 5 };
	static const bool fll_skip[6] = { false, false, false, false, true, true };
	static const u32 fll_bcast[6] = { 0x0f, 0, 0, 0, 0x10, 0x20 };
	unsigned int i;

	memset(bios, 0, sizeof(*bios));
	bios->size = 0x600;
	bios->valid_clk = true;
	/* BIT 'C' pointers at 0x40: dom=0x100, prog=0x200 */
	put_unaligned_le32(0x100, bios->data + 0x40 + 0x08);
	put_unaligned_le32(0x200, bios->data + 0x40 + 0x0c);

	/* CLK_DOM v0x10: hsz=7, esz=9, ecnt=4 */
	bios->data[0x100 + 0] = 0x10;
	bios->data[0x100 + 1] = 7;
	bios->data[0x100 + 2] = 9;
	bios->data[0x100 + 3] = 4;
	bios->data[0x107 + 0 * 9 + 2] = 0; /* GPC2 -> prog 0 */
	bios->data[0x107 + 1 * 9 + 2] = 1; /* XBAR2 -> prog 1 */
	bios->data[0x107 + 2 * 9 + 2] = 0xff;
	bios->data[0x107 + 3 * 9 + 2] = 2; /* SYS2 -> prog 2 */

	/* CLK_PROG v0x10: hsz=8, esz=5, ecnt=3, ssz=3, scnt=2, vfsz=2, vfcnt=1 -> stride=13 */
	bios->data[0x200 + 0] = 0x10;
	bios->data[0x200 + 1] = 8;
	bios->data[0x200 + 2] = 5;
	bios->data[0x200 + 3] = 3;
	bios->data[0x200 + 4] = 3;
	bios->data[0x200 + 5] = 2;
	bios->data[0x200 + 6] = 2;
	bios->data[0x200 + 7] = 1;
	/* prog 0: GPC2 fmax=3822, slaves (1->97, 3->90) */
	put_unaligned_le16(3822, bios->data + 0x208 + 1);
	bios->data[0x208 + 5 + 0] = 1;
	put_unaligned_le16(97, bios->data + 0x208 + 5 + 1);
	bios->data[0x208 + 5 + 3] = 3;
	put_unaligned_le16(90, bios->data + 0x208 + 5 + 4);
	/* prog 1: XBAR2 fmax=3695 */
	put_unaligned_le16(3695, bios->data + 0x208 + 13 + 1);
	/* prog 2: SYS2 fmax=3417 */
	put_unaligned_le16(3417, bios->data + 0x208 + 26 + 1);

	memset(&fake_psv, 0, sizeof(fake_psv));
	fake_psv.freq_hz = 675000;
	fake_psv.settle_us = 128;
	fake_psv.min_uv = 700000;
	fake_psv.max_uv = 1093750;
	fake_psv.rel_max_uv = 1068750;
	fake_psv.base_uv = 300000;
	fake_psv.scale_uv = 1000000;

	memset(&fake_vin, 0, sizeof(fake_vin));
	fake_vin.version = 0x10;
	fake_vin.count = 6;
	fake_vin.cal_type = NVBIOS_VIN_CAL_TYPE_V10;
	fake_vin.disable_allowed = true;
	for (i = 0; i < 6; i++) {
		fake_vin.entries[i].type = NVBIOS_VIN_TYPE_V10;
		fake_vin.entries[i].id = vin_ids[i];
		fake_vin.entries[i].flls_shared_mask = vin_masks[i];
	}

	memset(&fake_fll, 0, sizeof(fake_fll));
	fake_fll.version = 0x10;
	fake_fll.count = 6;
	fake_fll.lut_master_mask = 0x31;
	for (i = 0; i < 6; i++) {
		fake_fll.entries[i].type = NVBIOS_NAFLL_TYPE_AVFS;
		fake_fll.entries[i].clk_domain = fll_doms[i];
		fake_fll.entries[i].id = fll_ids[i];
		fake_fll.entries[i].vin_idx_logic = fll_vlogic[i];
		fake_fll.entries[i].vin_idx_sram = 4;
		fake_fll.entries[i].vselect_mode = 1;
		fake_fll.entries[i].hysteresis_threshold = 10;
		fake_fll.entries[i].mdiv = 16;
		fake_fll.entries[i].ref_freq_mhz = 405;
		fake_fll.entries[i].skip_pldiv_below_dvco_min = fll_skip[i];
		fake_fll.entries[i].lut_broadcast_mask = fll_bcast[i];
	}

	memset(dev, 0, sizeof(*dev));
	dev->bios = bios;
	dev->bar = bar;
	dev->lut_cfg = GP102_NAFLL_GPC_LUT_CFG_EXPECT;
	dev->lut_ctl = GP102_NAFLL_GPC_LUT_EN_BIT;
	dev->fuse_rev = 2;
	dev->fuse_gpc0 = 0x12345678U;
	for (i = 0; i < 16; i++)
		dev->fuse_delta[i] = 0x11110000U + i;

	memset(pmu, 0, sizeof(*pmu));
	pmu->subdev.device = dev;
}

static void test_init_and_builders(void)
{
	struct nvkm_bios bios;
	struct nvkm_device dev;
	struct nvkm_pmu pmu;
	struct nvkm_bar bar;
	struct nvkm_memory *ss = calloc(1, sizeof(*ss));
	struct gp102_nafll nafll = {};

	assert(ss != NULL);
	build_gp104_fixture(&bios, &dev, &pmu, &bar);

	/* Wrong firmware app_version must fail closed */
	assert(gp102_nafll_init(&nafll, &pmu, ss, 0x01000000U) == -ENODEV);
	assert(!gp102_nafll_ready(&nafll));
	assert(pmu.rpc_calls == 0);

	/* Valid GP104 VBIOS + 580 firmware must succeed and match hardware layout */
	assert(gp102_nafll_init(&nafll, &pmu, ss, NV_PMU_APP_VERSION_GP10X_580) == 0);
	assert(gp102_nafll_ready(&nafll));
	assert(pmu.rpc_calls == 12); /* 3 VOLT SET + VOLT_LOAD + 5 CLK SET + 3 CLK_LOAD */

	/* Check derived VOLT_DEV PWM period (160) and step (6250 uV) */
	assert(get_le32(ss->data + NV_PMU_SS_OFF_VOLT_DEV_SET + 0x24) == 6250U);
	assert(get_le32(ss->data + NV_PMU_SS_OFF_VOLT_DEV_SET + 0x2c) == 160U);
	assert(get_le32(ss->data + NV_PMU_SS_OFF_VOLT_DEV_SET + 0x30) == 300000U);
	assert(get_le32(ss->data + NV_PMU_SS_OFF_VOLT_DEV_SET + 0x34) == 1000000U);

	/* Check derived FLL group master mask (0x31) and skip_pldiv mask (0x30) */
	assert(get_le32(ss->data + NV_PMU_SS_OFF_CLK_FLL_SET + 8) == 0x3fU);
	assert(get_le32(ss->data + NV_PMU_SS_OFF_CLK_FLL_SET + 12) == 0x31U);
	assert(get_le32(ss->data + NV_PMU_SS_OFF_CLK_FLL_SET + 32) == 0x30U);

	/* Check derived CLK_PROG slave ratios (97, 90) and slave max (3695, 3417) */
	assert(ss->data[NV_PMU_SS_OFF_CLK_PROG_SET + 0x30 + 0x5e] == 97);
	assert(ss->data[NV_PMU_SS_OFF_CLK_PROG_SET + 0x30 + 0x60] == 90);
	assert(get_le16(ss->data + NV_PMU_SS_OFF_CLK_PROG_SET + 0x30 + 0xb0 + 8) == 3695);
	assert(get_le16(ss->data + NV_PMU_SS_OFF_CLK_PROG_SET + 0x30 + 2 * 0xb0 + 8) == 3417);

	/* Check derived snap/step math (405 MHz / 16 = 25312.5 kHz) */
	assert(gp102_nafll_step_khz(&nafll) == 25313U);
	assert(gp102_nafll_snap_khz(&nafll, 3670313U) == 3670312U); /* NDIV 145 */
	assert(gp102_nafll_snap_khz(&nafll, 300000U) == 0U);        /* NDIV < 18 rejected */
	assert(gp102_nafll_snap_khz(&nafll, 5000000U) == 4050000U); /* NDIV clamped to 160 */

	/* Set clock succeeds and updates last_gpc2_khz */
	assert(gp102_nafll_set_khz(&nafll, &pmu, 3670313U) == 0);
	assert(pmu.last_gpc2_khz == 3670313U);

	/* Falcon halt on set must fail closed and clear ready */
	pmu.falcon.cpuctl = GP102_NAFLL_FLCN_CPUCTL_HALTED;
	assert(gp102_nafll_set_khz(&nafll, &pmu, 3670313U) == -EIO);
	assert(!gp102_nafll_ready(&nafll));

	/* Bad LUT readback must fail closed */
	pmu.falcon.cpuctl = 0;
	dev.lut_ctl = 0;
	assert(gp102_nafll_init(&nafll, &pmu, ss, NV_PMU_APP_VERSION_GP10X_580) == -EIO);
	assert(!gp102_nafll_ready(&nafll));

	free(ss);
}

static void test_builder_rejection_edges(void)
{
	struct nvbios_volt_psv psv = {
		.freq_hz = 675000, .settle_us = 128,
		.base_uv = 300000, .scale_uv = 1000000,
	};
	struct nvbios_vin_table vin = {};
	struct nvbios_vin_v10_map cal = {};
	struct nvbios_nafll_table fll = {};
	struct nvbios_nafll_entry master = {};
	u8 buf[0x30 + 8 * 0x40];
	size_t len = 0;
	u32 mask = 0;

	/* Out-of-range voltage bounds must fail */
	assert(gp102_nafll_build_volt_dev(&psv, 400000, 1000000, buf, sizeof(buf)) == -EINVAL);
	assert(gp102_nafll_build_volt_dev(&psv, 700000, 1400000, buf, sizeof(buf)) == -EINVAL);

	/* Missing VIN calibration entry must fail */
	vin.count = 1;
	vin.cal_type = NVBIOS_VIN_CAL_TYPE_V10;
	vin.entries[0].type = NVBIOS_VIN_TYPE_V10;
	vin.entries[0].id = NVBIOS_VIN_ID_GPC0;
	assert(gp102_nafll_build_vin_grp(&vin, &cal, buf, sizeof(buf), &len, &mask) == -EINVAL);

	/* FLL table without GPC2 master must fail */
	fll.count = 1;
	fll.lut_master_mask = BIT(0);
	fll.entries[0].type = NVBIOS_NAFLL_TYPE_AVFS;
	fll.entries[0].clk_domain = 1; /* XBAR2 only, no GPC2 */
	fll.entries[0].ref_freq_mhz = 405;
	fll.entries[0].mdiv = 16;
	assert(gp102_nafll_build_fll_grp(&fll, buf, sizeof(buf), &len, &mask, &master) == -EINVAL);

	/* Missing parsed slave clock info for an active slave domain must fail */
	{
		struct gp102_nafll_clk_info ci = {
			.gpc_fmax_mhz = 4000,
			.xbar_fmax_mhz = 0,
			.xbar_ratio = 0,
			.sys_fmax_mhz = 3417,
			.sys_ratio = 89,
		};
		u8 pbuf[GP102_NAFLL_CLK_PROG_LEN];

		assert(gp102_nafll_build_clk_prog(&ci, 0x0b, pbuf, sizeof(pbuf)) == -EINVAL);
	}

	/* Super-surface out-of-bounds offset must fail before nvkm_wobj */
	{
		struct nvkm_bios bios;
		struct nvkm_device dev;
		struct nvkm_pmu pmu;
		struct nvkm_bar bar;
		struct nvkm_memory *small_ss = calloc(1, sizeof(*small_ss));

		assert(small_ss != NULL);
		build_gp104_fixture(&bios, &dev, &pmu, &bar);
		small_ss->size = 0x10000U;
		assert(gp102_nafll_boardobj_set(&pmu, small_ss, NV_PMU_UNIT_VOLT,
						NV_PMU_SS_OFF_VOLT_DEV_SET,
						buf, GP102_NAFLL_VOLT_DEV_LEN,
						NV_PMU_VOLT_CLASS_DEVICE, 0x40) == -EINVAL);
		free(small_ss);
	}
}

static void test_dirty_nafll_restore_safety(void)
{
	struct nvkm_bios bios;
	struct nvkm_device dev;
	struct nvkm_pmu pmu;
	struct nvkm_bar bar;
	struct gp100_clk clk;

	build_gp104_fixture(&bios, &dev, &pmu, &bar);
	dev.pmu = &pmu;

	/*
	 * Scenario 1: PMU halted while running at boosted PMU NAFLL.
	 * restore_boot_locked() must NOT return an error stranded at boost
	 * and must NOT flip GP100_TRIM_GPC_NAFLL_SEL; it must park on SPPLL0
	 * at <= boot_gpc_khz and keep nafll_dirty set.
	 */
	memset(&clk, 0, sizeof(clk));
	clk.base.subdev.device = &dev;
	clk.boot_saved = true;
	clk.gpc_writable = true;
	clk.pmu_nafll = false;
	clk.nafll_dirty = true;
	clk.cur_src = GP100_SRC_PMU_NAFLL;
	clk.cur_khz = 3670312U;
	clk.boot_gpc_khz = 1215000U;
	clk.sppll0_khz = 1620000U;
	clk.boot_nafll_sel = GP100_TRIM_GPC_NAFLL_SEL_EN;
	dev.nafll_sel_writes = 0;
	g_mock_nafll_ready = false;
	g_mock_sppll0_parks = 0;

	assert(gp100_clk_restore_boot_locked(&clk) == 0);
	assert(clk.cur_src == GP100_SRC_SPPLL0);
	assert(clk.cur_khz <= clk.boot_gpc_khz);
	assert(clk.nafll_dirty);
	assert(g_mock_sppll0_parks == 1);
	assert(dev.nafll_sel_writes == 0);

	/*
	 * Scenario 2: Already parked on SPPLL0 (and Vcore dropped to boot_uv)
	 * while hardware NAFLL is still dirty after a PMU halt. A subsequent
	 * restore_boot_locked() must NOT flip GP100_TRIM_GPC_NAFLL_SEL back
	 * onto the unreset high-clock NAFLL.
	 */
	dev.nafll_sel_writes = 0;
	g_mock_sppll0_parks = 0;
	assert(gp100_clk_restore_boot_locked(&clk) == 0);
	assert(clk.cur_src == GP100_SRC_SPPLL0);
	assert(clk.cur_khz <= clk.boot_gpc_khz);
	assert(clk.nafll_dirty);
	assert(dev.nafll_sel_writes == 0);

	/*
	 * Scenario 3: Healthy PMU resets hardware NAFLL cleanly, clears
	 * nafll_dirty, and restores GP100_SRC_NAFLL.
	 */
	g_mock_nafll_ready = true;
	g_mock_nafll_set_ret = 0;
	dev.nafll_sel_writes = 0;
	assert(gp100_clk_restore_boot_locked(&clk) == 0);
	assert(clk.cur_src == GP100_SRC_NAFLL);
	assert(!clk.nafll_dirty);
	assert(dev.nafll_sel_writes == 1);
}

int main(void)
{
	test_init_and_builders();
	test_builder_rejection_edges();
	test_dirty_nafll_restore_safety();
	puts("PASS nouveau-gp10x-pmu-nafll-tests");
	return 0;
}
"""


CLK_RESTORE_SHIM = r"""
#define GP100_TRIM_GPC_NAFLL_SEL 0x132844U
#define GP100_TRIM_GPC_NAFLL_SEL_EN BIT(0)
#define GP100_TRIM_GPC_ALT_SRC 0x132840U
#define GP100_TRIM_GPC_ALT_SRC_MASK 0x3U
#define GP100_TRIM_GPC_ALT_SRC_SPPLL0 0x1U
#define GP100_TRIM_GPC_ALT_DIV 0x132848U
#define GP100_TRIM_GPC_ALT_DIV_EN BIT(0)
#define GP100_TRIM_GPC_ALT_DIV_MASK 0x3fU

enum gp100_clk_src_mode {
	GP100_SRC_NAFLL = 0,
	GP100_SRC_SPPLL0,
	GP100_SRC_GPCPLL,
	GP100_SRC_PMU_NAFLL,
	GP100_SRC_UNKNOWN,
};

struct nvkm_clk { struct nvkm_subdev subdev; };
struct gp100_clk {
	struct nvkm_clk base;
	bool boot_saved;
	bool gpc_writable;
	bool gpcpll_dirty;
	bool pmu_nafll;
	bool nafll_dirty;
	bool reclocked;
	enum gp100_clk_src_mode cur_src;
	u32 cur_khz;
	u32 cur_ddiv;
	u32 cur_gpcpll_coeff;
	u32 sppll0_khz;
	u32 boot_gpc_khz;
	u32 boot_gpc_mux;
	u32 boot_nafll_sel;
	u32 boot_alt_src;
	u32 boot_alt_div;
};

static bool g_mock_nafll_ready;
static int g_mock_nafll_set_ret;
static int g_mock_sppll0_parks;

static bool nvkm_pmu_nafll_ready(struct nvkm_pmu *pmu)
{
	(void)pmu;
	return g_mock_nafll_ready;
}

static int nvkm_pmu_nafll_set_khz(struct nvkm_pmu *pmu, u32 gpc2_khz)
{
	(void)pmu;
	(void)gpc2_khz;
	return g_mock_nafll_set_ret;
}

static u32 gp100_clk_select_sppll0_khz(u32 sppll0_khz, u32 max_khz,
				       u32 min_khz, u32 *ddiv_out)
{
	u32 ddiv;

	for (ddiv = 0; ddiv <= 62; ddiv++) {
		u32 f = (sppll0_khz * 2U) / (2U + ddiv);

		if (f <= max_khz && f >= min_khz) {
			if (ddiv_out)
				*ddiv_out = ddiv;
			return f;
		}
	}
	return 0;
}

static int gp100_clk_park_sppll0_locked(struct gp100_clk *clk, u32 ddiv)
{
	(void)clk;
	(void)ddiv;
	g_mock_sppll0_parks++;
	return 0;
}

static int gp100_gpcpll_powerdown_locked(struct gp100_clk *clk)
{
	(void)clk;
	return 0;
}

static int gp100_gpc_mux_switch(struct nvkm_device *device, u32 val)
{
	(void)device;
	(void)val;
	return 0;
}

static void usleep_range(unsigned long lo, unsigned long hi)
{
	(void)lo;
	(void)hi;
}
"""


def extract_func(path: Path, signature: str) -> str:
    lines = path.read_text().splitlines(keepends=True)
    matches = [i for i, line in enumerate(lines) if line.startswith(signature)]
    assert len(matches) == 1, f"expected 1 match for {signature!r} in {path}, got {len(matches)}"
    start = matches[0]
    if start > 0 and lines[start - 1].startswith("static "):
        start -= 1
    end = next(i for i in range(start + 1, len(lines)) if lines[i] == "}\n")
    return "".join(lines[start:end + 1])


def build_source(mutation: str | None) -> str:
    nafll_h = (ROOT / "drivers/gpu/drm/nouveau/include/nvkm/subdev/bios/nafll.h").read_text()
    priv_h = (ROOT / "drivers/gpu/drm/nouveau/nvkm/subdev/pmu/gp102_nafll_priv.h").read_text()
    src = (ROOT / "drivers/gpu/drm/nouveau/nvkm/subdev/pmu/gp102_nafll.c").read_text()
    clk_restore = extract_func(
        ROOT / "drivers/gpu/drm/nouveau/nvkm/subdev/clk/gp100.c",
        "gp100_clk_restore_boot_locked(",
    )

    combined = src + "\n" + clk_restore
    if mutation is not None:
        old, new = MUTATIONS[mutation]
        if old not in combined:
            raise SystemExit(f"mutation {mutation!r} anchor not found")
        if old in src:
            src = src.replace(old, new, 1)
        else:
            clk_restore = clk_restore.replace(old, new, 1)

    def strip_includes(text: str) -> str:
        out = []
        for line in text.splitlines():
            if line.startswith("#include "):
                continue
            out.append(line)
        return "\n".join(out)

    return "\n".join([
        HARNESS_HEAD,
        strip_includes(nafll_h),
        HARNESS_STUBS,
        strip_includes(priv_h),
        strip_includes(src),
        CLK_RESTORE_SHIM,
        clk_restore,
        HARNESS_TESTS,
    ])


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--cc", default="clang")
    ap.add_argument("--mutate", choices=sorted(MUTATIONS), default=None)
    ap.add_argument("--out", default="/tmp/nouveau-gp10x-pmu-nafll-tests")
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
