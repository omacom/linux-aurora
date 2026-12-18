// SPDX-License-Identifier: MIT
/*
 * Copyright (c) 2026 Aurora Silicon
 *
 * Clean-room LS PMU NAFLL (Noise-Aware Frequency-Locked Loop) bring-up and
 * clock-change client for Pascal (GP10x) GPUs running the GP10x LS PMU RTOS.
 * All voltage, VIN, FLL, and clock-domain descriptors are derived dynamically
 * from the board's own VBIOS tables and BAR0 VIN calibration fuses; any
 * mismatch or firmware error fails closed so gp100_clk keeps GPCPLL/SPPLL0.
 */
#include "gp102_nafll_priv.h"
#include "priv.h"

#include <linux/math64.h>
#include <linux/slab.h>
#include <linux/smp.h>
#include <linux/unaligned.h>

#include <core/memory.h>
#include <subdev/bar.h>
#include <subdev/bios.h>
#include <subdev/bios/bit.h>
#include <subdev/bios/nafll.h>
#include <subdev/bios/volt.h>
#include <subdev/volt.h>

#include <nvfw/pmu.h>

#define GP102_NAFLL_PWM_CLK_HZ		108000000U
#define GP102_NAFLL_LUT_ENTRIES		80U
#define GP102_NAFLL_NDIV_MIN		18U
#define GP102_NAFLL_NDIV_MAX		160U

#define GP102_NAFLL_VOLT_DEV_LEN	(0x10U + 0x40U)
#define GP102_NAFLL_VOLT_RAIL_LEN	(0x20U + 0x50U)
#define GP102_NAFLL_VOLT_POL_LEN	(0x10U + 0x20U)
#define GP102_NAFLL_CLK_DOM_LEN		(0x70U + 4U * 0x190U)
#define GP102_NAFLL_CLK_PROG_LEN	(0x30U + 3U * 0xb0U)
#define GP102_NAFLL_CLK_VFP_LEN		(0x110U + GP102_NAFLL_LUT_ENTRIES * 0x20U)

#define GP102_NAFLL_GPC_LUT_CFG_REG	0x132a40U
#define GP102_NAFLL_GPC_LUT_CFG_EXPECT	0x80000028U
#define GP102_NAFLL_GPC_LUT_CTL_REG	0x132a54U
#define GP102_NAFLL_GPC_LUT_EN_BIT	BIT(0)

#define GP102_NAFLL_FLCN_CPUCTL		0x100U
#define GP102_NAFLL_FLCN_CPUCTL_HALTED	BIT(4)

struct gp102_nafll_clk_info {
	u16 gpc_fmax_mhz;
	u16 xbar_fmax_mhz;
	u16 sys_fmax_mhz;
	u8 xbar_ratio;
	u8 sys_ratio;
};

static u32
gp102_nafll_pmu_domain(u8 bios_domain)
{
	switch (bios_domain) {
	case 0:
		return NV_PMU_CLK_DOMAIN_GPC2CLK;
	case 1:
		return NV_PMU_CLK_DOMAIN_XBAR2CLK;
	case 3:
		return NV_PMU_CLK_DOMAIN_SYS2CLK;
	default:
		return 0;
	}
}

static bool
gp102_nafll_bios_range_ok(struct nvkm_bios *bios, u32 offset, u32 len)
{
	u64 start = offset;
	u64 end;

	if (!bios || !len || len > bios->size)
		return false;

	if (bios->imaged_addr && offset < bios->image0_size) {
		if ((u64)offset + len > bios->image0_size)
			return false;
	} else if (bios->imaged_addr && offset >= bios->image0_size) {
		start = (u64)(offset - bios->image0_size) + bios->imaged_addr;
	}

	if (start > bios->size)
		return false;

	end = start + len;
	return end >= start && end <= bios->size;
}

static int
gp102_nafll_parse_clk_info(struct nvkm_bios *bios,
			   struct gp102_nafll_clk_info *info)
{
	struct bit_entry bit_C;
	u32 dom_tbl, prog_tbl;
	u8 dver, dhsz, desz, decnt;
	u8 pver, phsz, pesz, pecnt, pssz, pscnt, pvfsz, pvfcnt;
	u32 stride;
	u8 i;

	memset(info, 0, sizeof(*info));

	if (!bios || bit_entry(bios, 'C', &bit_C) || bit_C.version != 2 ||
	    bit_C.length < 0x10 ||
	    !gp102_nafll_bios_range_ok(bios, bit_C.offset + 0x08, 8))
		return -ENOENT;

	dom_tbl = nvbios_rd32(bios, bit_C.offset + 0x08);
	prog_tbl = nvbios_rd32(bios, bit_C.offset + 0x0c);
	if (!dom_tbl || !prog_tbl ||
	    !gp102_nafll_bios_range_ok(bios, dom_tbl, 4) ||
	    !gp102_nafll_bios_range_ok(bios, prog_tbl, 8))
		return -ENOENT;

	dver = nvbios_rd08(bios, dom_tbl + 0x00);
	dhsz = nvbios_rd08(bios, dom_tbl + 0x01);
	desz = nvbios_rd08(bios, dom_tbl + 0x02);
	decnt = nvbios_rd08(bios, dom_tbl + 0x03);
	if (dver != 0x10 || dhsz < 4 || desz < 3 || !decnt ||
	    !gp102_nafll_bios_range_ok(bios, dom_tbl,
				       (u32)dhsz + (u32)decnt * desz))
		return -EINVAL;

	pver = nvbios_rd08(bios, prog_tbl + 0x00);
	phsz = nvbios_rd08(bios, prog_tbl + 0x01);
	pesz = nvbios_rd08(bios, prog_tbl + 0x02);
	pecnt = nvbios_rd08(bios, prog_tbl + 0x03);
	pssz = nvbios_rd08(bios, prog_tbl + 0x04);
	pscnt = nvbios_rd08(bios, prog_tbl + 0x05);
	pvfsz = nvbios_rd08(bios, prog_tbl + 0x06);
	pvfcnt = nvbios_rd08(bios, prog_tbl + 0x07);
	stride = (u32)pesz + (u32)pssz * pscnt + (u32)pvfsz * pvfcnt;
	if (pver != 0x10 || phsz < 8 || pesz < 3 || !pecnt || !stride ||
	    !gp102_nafll_bios_range_ok(bios, prog_tbl,
				       (u32)phsz + (u32)pecnt * stride))
		return -EINVAL;

	for (i = 0; i < decnt; i++) {
		u32 de = dom_tbl + dhsz + (u32)i * desz;
		u8 prog_last = nvbios_rd08(bios, de + 0x02);
		u32 pe;
		u16 fmax;

		if (prog_last >= pecnt)
			continue;

		pe = prog_tbl + phsz + (u32)prog_last * stride;
		fmax = nvbios_rd16(bios, pe + 0x01);
		if (!fmax)
			continue;

		if (i == 0) {
			u8 k;

			info->gpc_fmax_mhz = max_t(u16, fmax, 4000);
			if (pssz >= 3) {
				for (k = 0; k < pscnt; k++) {
					u32 se = pe + pesz + (u32)k * pssz;
					u8 sdom = nvbios_rd08(bios, se + 0x00);
					u16 sval = nvbios_rd16(bios, se + 0x01);

					if (sval == 0 || sval > 100)
						continue;
					if (sdom == 1)
						info->xbar_ratio = (u8)sval;
					else if (sdom == 3)
						info->sys_ratio = (u8)sval;
				}
			}
		} else if (i == 1) {
			info->xbar_fmax_mhz = fmax;
		} else if (i == 3) {
			info->sys_fmax_mhz = fmax;
		}
	}

	return 0;
}

static int
gp102_nafll_build_volt_dev(const struct nvbios_volt_psv *psv, u32 min_uv,
			   u32 max_uv, u8 *buf, size_t len)
{
	u32 period, step_uv, settle_us;

	if (!psv || !buf || len < GP102_NAFLL_VOLT_DEV_LEN)
		return -EINVAL;
	if (psv->scale_uv <= 0 || !psv->freq_hz ||
	    min_uv < 500000U || max_uv < min_uv || max_uv > 1250000U)
		return -EINVAL;

	period = DIV_ROUND_CLOSEST(GP102_NAFLL_PWM_CLK_HZ, psv->freq_hz);
	if (!period || period > 0x1fffU)
		return -EINVAL;

	step_uv = (u32)psv->scale_uv / period;
	if (!step_uv)
		return -EINVAL;

	settle_us = psv->settle_us ? psv->settle_us : 128U;

	memset(buf, 0, len);
	buf[0] = NV_PMU_BOARDOBJGRP_TYPE_E32;
	buf[1] = 0xff;
	buf[2] = NV_PMU_VOLT_CLASS_DEVICE;
	put_unaligned_le16(1, buf + 4);
	put_unaligned_le32(BIT(0), buf + 8);

	buf[0x10] = 3; /* PWM */
	put_unaligned_le32(settle_us, buf + 0x18);
	put_unaligned_le32(min_uv, buf + 0x1c);
	put_unaligned_le32(max_uv, buf + 0x20);
	put_unaligned_le32(step_uv, buf + 0x24);
	put_unaligned_le32(period, buf + 0x2c);
	put_unaligned_le32((u32)psv->base_uv, buf + 0x30);
	put_unaligned_le32((u32)psv->scale_uv, buf + 0x34);
	put_unaligned_le32(4, buf + 0x38);
	buf[0x3c] = 0xff;
	put_unaligned_le32(0xffffffffU, buf + 0x40);
	return 0;
}

static int
gp102_nafll_build_volt_rail(u32 clk_dom_mask, u32 vin_mask, u8 *buf, size_t len)
{
	if (!buf || len < GP102_NAFLL_VOLT_RAIL_LEN || !clk_dom_mask || !vin_mask)
		return -EINVAL;

	memset(buf, 0, len);
	buf[0] = NV_PMU_BOARDOBJGRP_TYPE_E32;
	buf[1] = 0xff;
	buf[2] = NV_PMU_VOLT_CLASS_RAIL;
	put_unaligned_le16(1, buf + 4);
	put_unaligned_le32(BIT(0), buf + 8);
	put_unaligned_le32(BIT(0), buf + 0x10);

	buf[0x20] = 2; /* LOGIC rail */
	memset(buf + 0x28, 0xff, 8); /* VFE indices unused */
	buf[0x30] = 0x00; /* default volt_dev index 0 */
	buf[0x31] = 0x00;
	buf[0x32] = 0xff; /* IPC vmin device unused */
	buf[0x33] = 0xff; /* scale power equ unused */
	put_unaligned_le32(BIT(0), buf + 0x38);
	put_unaligned_le32(clk_dom_mask, buf + 0x3c);
	put_unaligned_le32(vin_mask, buf + 0x5c);
	put_unaligned_le16(0xffff, buf + 0x66);
	put_unaligned_le16(0xffff, buf + 0x68);
	return 0;
}

static int
gp102_nafll_build_volt_pol(u8 *buf, size_t len)
{
	if (!buf || len < GP102_NAFLL_VOLT_POL_LEN)
		return -EINVAL;

	memset(buf, 0, len);
	buf[0] = NV_PMU_BOARDOBJGRP_TYPE_E32;
	buf[1] = 0xff;
	buf[2] = NV_PMU_VOLT_CLASS_POLICY;
	put_unaligned_le16(1, buf + 4);
	put_unaligned_le32(BIT(0), buf + 8);
	buf[0x10] = 1; /* SINGLE_RAIL */
	return 0;
}

static int
gp102_nafll_build_clk_dom(u32 clk_dom_mask, u8 *buf, size_t len)
{
	u8 *s;

	if (!buf || len < GP102_NAFLL_CLK_DOM_LEN || !(clk_dom_mask & BIT(0)))
		return -EINVAL;

	memset(buf, 0, len);
	buf[0] = NV_PMU_BOARDOBJGRP_TYPE_E32;
	buf[1] = 0xff;
	buf[2] = NV_PMU_CLK_CLASS_DOMAIN;
	put_unaligned_le16(4, buf + 4);
	put_unaligned_le32(clk_dom_mask, buf + 8);
	put_unaligned_le32(clk_dom_mask, buf + 12);
	put_unaligned_le16(1000, buf + 20);
	buf[26] = 0xff;
	buf[27] = 0xff;
	buf[28] = 0x31;
	buf[31] = 1; /* enforce VF monotonicity */
	buf[32] = 1; /* enforce VF smoothing */
	buf[36] = 1; /* volt_rails_max */
	buf[0x51] = 2;
	memset(buf + 0x52, 0xff, 14);

	/* Slot 0: GPC2CLK (30_MASTER) */
	s = buf + 0x70 + 0U * 0x190U;
	s[0] = 5;
	put_unaligned_le32(0x0d, s + 4);
	put_unaligned_le32(NV_PMU_CLK_DOMAIN_GPC2CLK, s + 8);
	s[12] = 1;
	s[13] = 1;
	s[0x18] = 1;
	s[0x1c] = 0;
	s[0x1d] = 0;
	s[0x54] = 1;
	s[0x55] = 1;
	put_unaligned_le32(clk_dom_mask & ~BIT(0), s + 0x5c);

	/* Slot 1: XBAR2CLK (30_SLAVE) */
	if (clk_dom_mask & BIT(1)) {
		s = buf + 0x70 + 1U * 0x190U;
		s[0] = 6;
		put_unaligned_le32(0x0e, s + 4);
		put_unaligned_le32(NV_PMU_CLK_DOMAIN_XBAR2CLK, s + 8);
		s[12] = 1;
		s[13] = 1;
		s[0x18] = 1;
		s[0x1c] = 1;
		s[0x1d] = 1;
		s[0x54] = 2;
		s[0x55] = 2;
		s[0x5c] = 0;
	}

	/* Slot 3: SYS2CLK (30_SLAVE) */
	if (clk_dom_mask & BIT(3)) {
		s = buf + 0x70 + 3U * 0x190U;
		s[0] = 6;
		put_unaligned_le32(0x0f, s + 4);
		put_unaligned_le32(NV_PMU_CLK_DOMAIN_SYS2CLK, s + 8);
		s[12] = 1;
		s[13] = 1;
		s[0x18] = 1;
		s[0x1c] = 2;
		s[0x1d] = 2;
		s[0x54] = 4;
		s[0x55] = 4;
		s[0x5c] = 0;
	}

	return 0;
}

static int
gp102_nafll_build_clk_prog(const struct gp102_nafll_clk_info *info,
			   u32 clk_dom_mask, u8 *buf, size_t len)
{
	u32 prog_mask = BIT(0);
	u8 slave_cnt = 0;
	u8 *s;

	if (!info || !buf || len < GP102_NAFLL_CLK_PROG_LEN || !info->gpc_fmax_mhz)
		return -EINVAL;

	if (clk_dom_mask & BIT(1)) {
		if (!info->xbar_fmax_mhz || !info->xbar_ratio)
			return -EINVAL;
		prog_mask |= BIT(1);
		slave_cnt++;
	}
	if (clk_dom_mask & BIT(3)) {
		if (!info->sys_fmax_mhz || !info->sys_ratio)
			return -EINVAL;
		prog_mask |= BIT(2);
		slave_cnt++;
	}

	memset(buf, 0, len);
	buf[0] = NV_PMU_BOARDOBJGRP_TYPE_E255;
	buf[1] = 0xff;
	buf[2] = NV_PMU_CLK_CLASS_PROG;
	put_unaligned_le16(3, buf + 4);
	put_unaligned_le32(prog_mask, buf + 8);
	buf[0x28] = slave_cnt;
	buf[0x29] = 1; /* vf_entry_count */

	/* Entry 0: GPC2CLK 1X_MASTER_RATIO (source = FLL) */
	s = buf + 0x30 + 0U * 0xb0U;
	s[0] = 3;
	s[6] = 2;
	put_unaligned_le16(info->gpc_fmax_mhz, s + 8);
	s[0x0d] = 1;
	s[0x0e] = 0;
	s[0x0f] = 0xff;
	put_unaligned_le16(0, s + 0x10);
	put_unaligned_le16(GP102_NAFLL_LUT_ENTRIES - 1, s + 0x12);
	put_unaligned_le32(500000, s + 0x50);
	put_unaligned_le32(48, s + 0x54);
	put_unaligned_le32(117, s + 0x58);
	{
		u8 idx = 0;

		if (clk_dom_mask & BIT(1)) {
			s[0x5d + idx * 2] = 1;
			s[0x5e + idx * 2] = info->xbar_ratio;
			idx++;
		}
		if (clk_dom_mask & BIT(3)) {
			s[0x5d + idx * 2] = 3;
			s[0x5e + idx * 2] = info->sys_ratio;
		}
	}

	if (clk_dom_mask & BIT(1)) {
		s = buf + 0x30 + 1U * 0xb0U;
		s[0] = 1;
		s[6] = 2;
		put_unaligned_le16(info->xbar_fmax_mhz, s + 8);
	}
	if (clk_dom_mask & BIT(3)) {
		s = buf + 0x30 + 2U * 0xb0U;
		s[0] = 1;
		s[6] = 2;
		put_unaligned_le16(info->sys_fmax_mhz, s + 8);
	}

	return 0;
}

static int
gp102_nafll_build_vin_grp(const struct nvbios_vin_table *vin,
			  const struct nvbios_vin_v10_map *cal,
			  u8 *buf, size_t buf_len, size_t *len_out,
			  u32 *vin_mask_out)
{
	u32 mask = 0;
	u8 max_slot = 0;
	unsigned int i;
	size_t need;

	if (!vin || !cal || !buf || !len_out || !vin_mask_out)
		return -EINVAL;
	if (!vin->count || vin->count > NVBIOS_VIN_MAX_ENTRIES ||
	    vin->cal_type != NVBIOS_VIN_CAL_TYPE_V10)
		return -EINVAL;

	for (i = 0; i < vin->count; i++) {
		const struct nvbios_vin_entry *e = &vin->entries[i];

		if (e->type == NVBIOS_VIN_TYPE_DISABLED)
			continue;
		if (e->type != NVBIOS_VIN_TYPE_V10)
			return -EINVAL;
		if (!(cal->valid & BIT(i)) || !cal->entries[i].slope_uv)
			return -EINVAL;
		mask |= BIT(i);
		max_slot = i + 1;
	}

	if (!mask)
		return -EINVAL;

	need = 0x30U + (size_t)max_slot * 0x40U;
	if (need > buf_len)
		return -ENOSPC;

	memset(buf, 0, need);
	buf[0] = NV_PMU_BOARDOBJGRP_TYPE_E32;
	buf[1] = 3;
	buf[2] = NV_PMU_CLK_CLASS_VIN_DEVICE;
	put_unaligned_le16(max_slot, buf + 4);
	put_unaligned_le32(mask, buf + 8);
	buf[12] = vin->disable_allowed ? 1 : 0;
	buf[13] = 1;
	put_unaligned_le32(mask, buf + 16);

	for (i = 0; i < max_slot; i++) {
		const struct nvbios_vin_entry *e = &vin->entries[i];
		const struct nvbios_vin_v10_record *r = &cal->entries[i];
		u8 *s = buf + 0x30U + i * 0x40U;

		if (!(mask & BIT(i)))
			continue;

		s[0] = 1; /* VIN V10 */
		s[4] = e->id;
		s[5] = e->volt_domain;
		s[7] = 1;
		put_unaligned_le32(e->flls_shared_mask, s + 8);
		put_unaligned_le32(r->slope_uv, s + 0x18);
		put_unaligned_le32(r->intercept_uv, s + 0x1c);
	}

	*len_out = need;
	*vin_mask_out = mask;
	return 0;
}

static int
gp102_nafll_build_fll_grp(const struct nvbios_nafll_table *nafll,
			  u8 *buf, size_t buf_len, size_t *len_out,
			  u32 *clk_dom_mask_out,
			  struct nvbios_nafll_entry *gpc_master_out)
{
	u32 active_mask = 0, skip_pldiv_mask = 0, clk_dom_mask = 0;
	bool found_gpc = false;
	u8 max_slot = 0;
	unsigned int i;
	size_t need;

	if (!nafll || !buf || !len_out || !clk_dom_mask_out || !gpc_master_out)
		return -EINVAL;
	if (!nafll->count || nafll->count > NVBIOS_NAFLL_MAX_ENTRIES)
		return -EINVAL;

	for (i = 0; i < nafll->count; i++) {
		const struct nvbios_nafll_entry *e = &nafll->entries[i];
		u32 pmu_dom;

		if (e->type == NVBIOS_NAFLL_TYPE_DISABLED)
			continue;
		if (e->type != NVBIOS_NAFLL_TYPE_AVFS || !e->ref_freq_mhz ||
		    !e->mdiv)
			return -EINVAL;

		pmu_dom = gp102_nafll_pmu_domain(e->clk_domain);
		if (!pmu_dom)
			return -EINVAL;

		active_mask |= BIT(i);
		clk_dom_mask |= BIT(e->clk_domain);
		if (e->skip_pldiv_below_dvco_min)
			skip_pldiv_mask |= BIT(i);
		if (e->clk_domain == 0 && (nafll->lut_master_mask & BIT(i)) &&
		    !found_gpc) {
			*gpc_master_out = *e;
			found_gpc = true;
		}
		max_slot = i + 1;
	}

	if (!active_mask || !found_gpc || !(clk_dom_mask & BIT(0)))
		return -EINVAL;

	need = 0x30U + (size_t)max_slot * 0x40U;
	if (need > buf_len)
		return -ENOSPC;

	memset(buf, 0, need);
	buf[0] = NV_PMU_BOARDOBJGRP_TYPE_E32;
	buf[1] = 1;
	buf[2] = NV_PMU_CLK_CLASS_FLL_DEVICE;
	put_unaligned_le16(max_slot, buf + 4);
	put_unaligned_le32(active_mask, buf + 8);
	put_unaligned_le32(nafll->lut_master_mask & active_mask, buf + 12);
	put_unaligned_le32(NVBIOS_NAFLL_LUT_STEP_UV, buf + 16);
	put_unaligned_le32(NVBIOS_NAFLL_LUT_MIN_UV, buf + 20);
	buf[24] = GP102_NAFLL_LUT_ENTRIES;
	put_unaligned_le32(active_mask, buf + 28);
	put_unaligned_le32(skip_pldiv_mask, buf + 32);

	for (i = 0; i < max_slot; i++) {
		const struct nvbios_nafll_entry *e = &nafll->entries[i];
		u8 *s = buf + 0x30U + i * 0x40U;

		if (!(active_mask & BIT(i)))
			continue;

		s[0] = 1; /* FLL_10 */
		s[4] = e->id;
		s[5] = e->mdiv;
		s[6] = e->vin_idx_logic;
		s[7] = e->vin_idx_sram;
		s[8] = 0; /* volt rail 0 */
		put_unaligned_le16(e->ref_freq_mhz, s + 10);
		put_unaligned_le32(1, s + 12);
		put_unaligned_le32(gp102_nafll_pmu_domain(e->clk_domain), s + 16);
		s[20] = e->vselect_mode ? e->vselect_mode : 1;
		put_unaligned_le16(e->hysteresis_threshold ?
				   e->hysteresis_threshold : 10, s + 22);
		/* Fixed-frequency regime (FFR) under host VFE voltage control */
		s[28] = 1;
		s[29] = 1;
		put_unaligned_le16(4000, s + 30);
		s[32] = 0xff; /* min_freq_vfe_idx unused */
		s[34] = 0xff; /* freq_ctrl_idx unused */
		s[35] = e->skip_pldiv_below_dvco_min ? 1 : 0;
		s[36] = 1; /* dvco_1x */
		put_unaligned_le32(e->lut_broadcast_mask, s + 40);
	}

	*len_out = need;
	*clk_dom_mask_out = clk_dom_mask;
	return 0;
}

static int
gp102_nafll_build_vfp_grp(u8 *buf, size_t len)
{
	unsigned int i;

	if (!buf || len < GP102_NAFLL_CLK_VFP_LEN)
		return -EINVAL;

	memset(buf, 0, len);
	buf[0] = 5; /* CLK_VF_POINT E255 */
	buf[1] = 0xff;
	buf[2] = NV_PMU_CLK_CLASS_VF_POINT;
	put_unaligned_le16(GP102_NAFLL_LUT_ENTRIES, buf + 4);
	put_unaligned_le32(0xffffffffU, buf + 8);
	put_unaligned_le32(0xffffffffU, buf + 12);
	put_unaligned_le32(0x0000ffffU, buf + 16);

	for (i = 0; i < GP102_NAFLL_LUT_ENTRIES; i++) {
		u8 *s = buf + 0x110U + i * 0x20U;

		s[0] = 3; /* 30_VOLT */
		s[4] = 0; /* vfe_equ_idx */
		s[5] = 0; /* volt_rail_idx */
		put_unaligned_le32(NVBIOS_NAFLL_LUT_MIN_UV +
				   i * NVBIOS_NAFLL_LUT_STEP_UV, s + 8);
	}

	return 0;
}

static int
gp102_nafll_boardobj_set(struct nvkm_pmu *pmu, struct nvkm_memory *ss_mem,
			 u8 unit_id, u32 ss_off, const u8 *buf, size_t len,
			 u8 cls_id, u16 scratch_len)
{
	struct nvkm_subdev *subdev = &pmu->subdev;
	struct nvkm_device *device = subdev->device;
	struct nvkm_falcon *falcon = &pmu->falcon;
	struct nv_pmu_rpc_hdr *hdr;
	size_t rpc_len = 20U + scratch_len;
	u64 ss_size;
	u8 *rpc_buf;
	u32 cpuctl;
	int ret;

	if (nvkm_rd32(device, 0x000000) == ~0U)
		return -ENODEV;

	ss_size = nvkm_memory_size(ss_mem);
	if (!len || (u64)ss_off > ss_size || len > ss_size - ss_off)
		return -EINVAL;

	rpc_buf = kzalloc(rpc_len, GFP_KERNEL);
	if (!rpc_buf)
		return -ENOMEM;

	hdr = (struct nv_pmu_rpc_hdr *)rpc_buf;
	hdr->unit_id = unit_id;
	hdr->function = NV_PMU_BOARDOBJGRP_CMD_RPC;
	hdr->task_id = 0x1b;
	rpc_buf[16] = cls_id;
	rpc_buf[17] = NV_PMU_BOARDOBJGRP_CMD_SET;

	nvkm_kmap(ss_mem);
	nvkm_wobj(ss_mem, ss_off, buf, len);
	nvkm_done(ss_mem);
	nvkm_bar_flush(device->bar);

	ret = nvkm_pmu_rpc(pmu, unit_id, rpc_buf, rpc_len);
	cpuctl = nvkm_falcon_rd32(falcon, GP102_NAFLL_FLCN_CPUCTL);
	nvkm_debug(subdev,
		   "PMU NAFLL SET unit=0x%02x cls=0x%02x off=0x%x: ret=%d st=0x%02x cpuctl=0x%08x\n",
		   unit_id, cls_id, ss_off, ret, hdr->flcn_status, cpuctl);
	if (ret || hdr->flcn_status || (cpuctl & GP102_NAFLL_FLCN_CPUCTL_HALTED))
		ret = ret ? ret : -EIO;

	kfree(rpc_buf);
	return ret;
}

static int
gp102_nafll_rpc(struct nvkm_pmu *pmu, u8 unit_id, u8 fn,
		const u8 *body, size_t body_len)
{
	struct nvkm_subdev *subdev = &pmu->subdev;
	struct nvkm_device *device = subdev->device;
	struct nvkm_falcon *falcon = &pmu->falcon;
	struct nv_pmu_rpc_hdr *hdr;
	size_t total = sizeof(*hdr) + body_len;
	u8 *buf;
	u32 cpuctl;
	int ret;

	if (nvkm_rd32(device, 0x000000) == ~0U)
		return -ENODEV;

	buf = kzalloc(total, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	hdr = (struct nv_pmu_rpc_hdr *)buf;
	hdr->unit_id = unit_id;
	hdr->function = fn;
	hdr->task_id = 0x1b;
	if (body_len)
		memcpy(buf + sizeof(*hdr), body, body_len);

	ret = nvkm_pmu_rpc(pmu, unit_id, buf, total);
	cpuctl = nvkm_falcon_rd32(falcon, GP102_NAFLL_FLCN_CPUCTL);
	nvkm_debug(subdev,
		   "PMU NAFLL RPC unit=0x%02x fn=0x%02x: ret=%d st=0x%02x cpuctl=0x%08x\n",
		   unit_id, fn, ret, hdr->flcn_status, cpuctl);
	if (ret || hdr->flcn_status || (cpuctl & GP102_NAFLL_FLCN_CPUCTL_HALTED))
		ret = ret ? ret : -EIO;

	kfree(buf);
	return ret;
}

static int
gp102_nafll_read_vin_fuses(struct nvkm_device *device,
			   const struct nvbios_vin_table *vin,
			   struct nvbios_vin_v10_map *cal)
{
	struct nvbios_vin_v10_record recs[NVBIOS_VIN_MAX_ENTRIES];
	u32 gpc0_raw, rev_raw;
	u8 rev;
	unsigned int i, count = 0;
	int ret;

	rev_raw = nvkm_rd32(device, NVBIOS_VIN_GP10X_CAL_REV_REG);
	gpc0_raw = nvkm_rd32(device, NVBIOS_VIN_GP10X_CAL_GPC0_REG);
	if (rev_raw == ~0U || gpc0_raw == ~0U)
		return -ENODEV;

	rev = rev_raw & NVBIOS_VIN_GP10X_CAL_REV_MASK;
	for (i = 0; i < vin->count; i++) {
		const struct nvbios_vin_entry *e = &vin->entries[i];
		u32 addr = 0, raw;

		if (e->type == NVBIOS_VIN_TYPE_DISABLED)
			continue;

		ret = nvbios_vin_gp10x_reg(e->id, &addr);
		if (ret)
			return ret;

		raw = nvkm_rd32(device, addr);
		if (raw == ~0U)
			return -ENODEV;

		ret = nvbios_vin_decode_gp10x_v10(e->id, rev, gpc0_raw, raw,
						  &recs[count]);
		if (ret)
			return ret;
		count++;
	}

	return nvbios_vin_bind_v10(vin, recs, count, cal);
}

int
gp102_nafll_init(struct gp102_nafll *nafll, struct nvkm_pmu *pmu,
		 struct nvkm_memory *ss_mem, u32 app_version)
{
	struct nvkm_subdev *subdev = &pmu->subdev;
	struct nvkm_device *device = subdev->device;
	struct nvkm_bios *bios = device->bios;
	struct nvbios_volt_psv psv;
	struct nvbios_vin_table vin;
	struct nvbios_vin_v10_map cal;
	struct nvbios_nafll_table fll;
	struct nvbios_nafll_entry gpc_master;
	struct gp102_nafll_clk_info clk_info;
	u8 vdev[GP102_NAFLL_VOLT_DEV_LEN];
	u8 vrail[GP102_NAFLL_VOLT_RAIL_LEN];
	u8 vpol[GP102_NAFLL_VOLT_POL_LEN];
	u8 body[32];
	u8 *dom_buf = NULL, *prog_buf = NULL, *vin_buf = NULL;
	u8 *fll_buf = NULL, *vfp_buf = NULL;
	size_t vin_len = 0, fll_len = 0;
	u32 vin_mask = 0, clk_dom_mask = 0;
	u32 min_uv, max_uv;
	int ret;

	/* Pairs with smp_load_acquire() in gp102_nafll_ready(). */
	smp_store_release(&nafll->ready, false);

	if (!bios || !ss_mem || app_version != NV_PMU_APP_VERSION_GP10X_580 ||
	    nvkm_rd32(device, 0x000000) == ~0U)
		return -ENODEV;

	ret = nvbios_volt_psv_parse(bios, &psv);
	if (ret)
		return ret;

	ret = nvbios_vin_parse(bios, &vin);
	if (ret)
		return ret;

	ret = nvbios_nafll_parse(bios, &vin, &fll);
	if (ret)
		return ret;

	ret = gp102_nafll_read_vin_fuses(device, &vin, &cal);
	if (ret)
		return ret;

	ret = gp102_nafll_parse_clk_info(bios, &clk_info);
	if (ret)
		return ret;

	min_uv = max_t(u32, psv.min_uv ? psv.min_uv : 700000U, 700000U);
	if (psv.max_uv && psv.rel_max_uv)
		max_uv = min(psv.max_uv, psv.rel_max_uv);
	else
		max_uv = psv.rel_max_uv ? psv.rel_max_uv : psv.max_uv;
	if (!max_uv || max_uv < min_uv)
		return -EINVAL;

	dom_buf = kzalloc(GP102_NAFLL_CLK_DOM_LEN, GFP_KERNEL);
	prog_buf = kzalloc(GP102_NAFLL_CLK_PROG_LEN, GFP_KERNEL);
	vin_buf = kzalloc(0x30U + NVBIOS_VIN_MAX_ENTRIES * 0x40U, GFP_KERNEL);
	fll_buf = kzalloc(0x30U + NVBIOS_NAFLL_MAX_ENTRIES * 0x40U, GFP_KERNEL);
	vfp_buf = kzalloc(GP102_NAFLL_CLK_VFP_LEN, GFP_KERNEL);
	if (!dom_buf || !prog_buf || !vin_buf || !fll_buf || !vfp_buf) {
		ret = -ENOMEM;
		goto out;
	}

	ret = gp102_nafll_build_vin_grp(&vin, &cal, vin_buf,
					0x30U + NVBIOS_VIN_MAX_ENTRIES * 0x40U,
					&vin_len, &vin_mask);
	if (ret)
		goto out;

	ret = gp102_nafll_build_fll_grp(&fll, fll_buf,
					0x30U + NVBIOS_NAFLL_MAX_ENTRIES * 0x40U,
					&fll_len, &clk_dom_mask, &gpc_master);
	if (ret)
		goto out;

	ret = gp102_nafll_build_volt_dev(&psv, min_uv, max_uv, vdev, sizeof(vdev));
	if (ret)
		goto out;
	ret = gp102_nafll_build_volt_rail(clk_dom_mask, vin_mask, vrail, sizeof(vrail));
	if (ret)
		goto out;
	ret = gp102_nafll_build_volt_pol(vpol, sizeof(vpol));
	if (ret)
		goto out;
	ret = gp102_nafll_build_clk_dom(clk_dom_mask, dom_buf, GP102_NAFLL_CLK_DOM_LEN);
	if (ret)
		goto out;
	ret = gp102_nafll_build_clk_prog(&clk_info, clk_dom_mask, prog_buf,
					 GP102_NAFLL_CLK_PROG_LEN);
	if (ret)
		goto out;
	ret = gp102_nafll_build_vfp_grp(vfp_buf, GP102_NAFLL_CLK_VFP_LEN);
	if (ret)
		goto out;

	/* 1. Initialize PMU VOLT descriptors before CLK VIN/FLL programming. */
	ret = gp102_nafll_boardobj_set(pmu, ss_mem, NV_PMU_UNIT_VOLT,
				       NV_PMU_SS_OFF_VOLT_DEV_SET, vdev,
				       sizeof(vdev), NV_PMU_VOLT_CLASS_DEVICE, 0x40);
	if (ret)
		goto out;
	ret = gp102_nafll_boardobj_set(pmu, ss_mem, NV_PMU_UNIT_VOLT,
				       NV_PMU_SS_OFF_VOLT_RAIL_SET, vrail,
				       sizeof(vrail), NV_PMU_VOLT_CLASS_RAIL, 0x50);
	if (ret)
		goto out;
	ret = gp102_nafll_boardobj_set(pmu, ss_mem, NV_PMU_UNIT_VOLT,
				       NV_PMU_SS_OFF_VOLT_POL_SET, vpol,
				       sizeof(vpol), NV_PMU_VOLT_CLASS_POLICY, 0x20);
	if (ret)
		goto out;
	ret = gp102_nafll_rpc(pmu, NV_PMU_UNIT_VOLT, NV_PMU_VOLT_RPC_LOAD, NULL, 0);
	if (ret)
		goto out;

	/* 2. Upload CLK_DOMAIN, CLK_PROG, VIN, FLL, and CLK_VF_POINT groups. */
	ret = gp102_nafll_boardobj_set(pmu, ss_mem, NV_PMU_UNIT_CLK,
				       NV_PMU_SS_OFF_CLK_DOM_SET, dom_buf,
				       GP102_NAFLL_CLK_DOM_LEN,
				       NV_PMU_CLK_CLASS_DOMAIN, 0x190);
	if (ret)
		goto out;
	ret = gp102_nafll_boardobj_set(pmu, ss_mem, NV_PMU_UNIT_CLK,
				       NV_PMU_SS_OFF_CLK_PROG_SET, prog_buf,
				       GP102_NAFLL_CLK_PROG_LEN,
				       NV_PMU_CLK_CLASS_PROG, 0xb0);
	if (ret)
		goto out;
	ret = gp102_nafll_boardobj_set(pmu, ss_mem, NV_PMU_UNIT_CLK,
				       NV_PMU_SS_OFF_CLK_VIN_SET, vin_buf,
				       vin_len, NV_PMU_CLK_CLASS_VIN_DEVICE, 0x40);
	if (ret)
		goto out;
	ret = gp102_nafll_boardobj_set(pmu, ss_mem, NV_PMU_UNIT_CLK,
				       NV_PMU_SS_OFF_CLK_FLL_SET, fll_buf,
				       fll_len, NV_PMU_CLK_CLASS_FLL_DEVICE, 0x40);
	if (ret)
		goto out;
	ret = gp102_nafll_boardobj_set(pmu, ss_mem, NV_PMU_UNIT_CLK,
				       NV_PMU_SS_OFF_CLK_VFP_SET, vfp_buf,
				       GP102_NAFLL_CLK_VFP_LEN,
				       NV_PMU_CLK_CLASS_VF_POINT, 0x110);
	if (ret)
		goto out;

	/* 3. Load VIN calibration, clock domains, and FLL LUTs in order. */
	memset(body, 0, sizeof(body));
	body[0] = NV_PMU_CLK_LOAD_FEATURE_VIN;
	put_unaligned_le32(NV_PMU_CLK_LOAD_ACTION_VIN_LOAD, body + 4);
	ret = gp102_nafll_rpc(pmu, NV_PMU_UNIT_CLK, NV_PMU_CLK_RPC_LOAD,
			      body, sizeof(body));
	if (ret)
		goto out;

	memset(body, 0, sizeof(body));
	body[0] = NV_PMU_CLK_LOAD_FEATURE_DOMAIN;
	ret = gp102_nafll_rpc(pmu, NV_PMU_UNIT_CLK, NV_PMU_CLK_RPC_LOAD,
			      body, sizeof(body));
	if (ret)
		goto out;

	memset(body, 0, sizeof(body));
	body[0] = NV_PMU_CLK_LOAD_FEATURE_FLL;
	put_unaligned_le32(NV_PMU_CLK_LOAD_ACTION_FLL_LUT_PROG, body + 4);
	ret = gp102_nafll_rpc(pmu, NV_PMU_UNIT_CLK, NV_PMU_CLK_RPC_LOAD,
			      body, sizeof(body));
	if (ret)
		goto out;

	if (nvkm_rd32(device, GP102_NAFLL_GPC_LUT_CFG_REG) !=
	    GP102_NAFLL_GPC_LUT_CFG_EXPECT ||
	    !(nvkm_rd32(device, GP102_NAFLL_GPC_LUT_CTL_REG) &
	      GP102_NAFLL_GPC_LUT_EN_BIT)) {
		nvkm_warn(subdev,
			  "PMU NAFLL LUT verification failed (cfg=%08x ctl=%08x); keeping GPCPLL\n",
			  nvkm_rd32(device, GP102_NAFLL_GPC_LUT_CFG_REG),
			  nvkm_rd32(device, GP102_NAFLL_GPC_LUT_CTL_REG));
		ret = -EIO;
		goto out;
	}

	nafll->gpc_master = gpc_master;
	/* Publish gpc_master before ready; pairs with gp102_nafll_ready(). */
	smp_store_release(&nafll->ready, true);
	nvkm_info(subdev,
		  "PMU NAFLL ready (ref=%u MHz mdiv=%u step=%u kHz vin=0x%x dom=0x%x)\n",
		  gpc_master.ref_freq_mhz, gpc_master.mdiv,
		  gp102_nafll_step_khz(nafll), vin_mask, clk_dom_mask);
	ret = 0;

out:
	kfree(vfp_buf);
	kfree(fll_buf);
	kfree(vin_buf);
	kfree(prog_buf);
	kfree(dom_buf);
	return ret;
}

void
gp102_nafll_fini(struct gp102_nafll *nafll)
{
	if (nafll) {
		/* Pairs with smp_load_acquire() in gp102_nafll_ready(). */
		smp_store_release(&nafll->ready, false);
	}
}

bool
gp102_nafll_ready(const struct gp102_nafll *nafll)
{
	/* Pairs with smp_store_release() in gp102_nafll_{init,fini,set_khz}. */
	return nafll && smp_load_acquire(&nafll->ready);
}

u32
gp102_nafll_snap_khz(const struct gp102_nafll *nafll, u32 target_khz)
{
	u8 ndiv = 0;
	u32 khz = 0;

	if (!gp102_nafll_ready(nafll) || !target_khz)
		return 0;

	if (nvbios_nafll_ndiv(&nafll->gpc_master, target_khz, &ndiv))
		return 0;

	if (ndiv < GP102_NAFLL_NDIV_MIN)
		return 0;
	if (ndiv > GP102_NAFLL_NDIV_MAX)
		ndiv = GP102_NAFLL_NDIV_MAX;

	if (nvbios_nafll_ndiv_khz(&nafll->gpc_master, ndiv, &khz))
		return 0;

	return khz;
}

u32
gp102_nafll_step_khz(const struct gp102_nafll *nafll)
{
	if (!nafll || !nafll->gpc_master.ref_freq_mhz || !nafll->gpc_master.mdiv)
		return 0;

	return DIV_ROUND_UP((u32)nafll->gpc_master.ref_freq_mhz * 1000U,
			    nafll->gpc_master.mdiv);
}

int
gp102_nafll_set_khz(struct gp102_nafll *nafll, struct nvkm_pmu *pmu,
		    u32 gpc2_khz)
{
	struct nvkm_subdev *subdev = &pmu->subdev;
	struct nvkm_device *device = subdev->device;
	struct nvkm_falcon *falcon = &pmu->falcon;
	struct nv_pmu_rpc_hdr *hdr;
	u8 *buf, *body;
	u32 cpuctl;
	int ret;

	if (!gp102_nafll_ready(nafll) || !gpc2_khz ||
	    nvkm_rd32(device, 0x000000) == ~0U)
		return -ENODEV;

	buf = kzalloc(sizeof(*hdr) + 352U, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	hdr = (struct nv_pmu_rpc_hdr *)buf;
	hdr->unit_id = NV_PMU_UNIT_CLK;
	hdr->function = NV_PMU_CLK_RPC_VF_CHANGE_INJECT;
	hdr->task_id = 0x1b;

	body = buf + sizeof(*hdr);
	body[0] = 1;
	put_unaligned_le32(NV_PMU_CLK_DOMAIN_GPC2CLK, body + 4);
	put_unaligned_le32(gpc2_khz, body + 8);
	body[16] = 1; /* FFR -> FFR */
	body[17] = 1;

	ret = nvkm_pmu_rpc(pmu, NV_PMU_UNIT_CLK, buf, sizeof(*hdr) + 352U);
	cpuctl = nvkm_falcon_rd32(falcon, GP102_NAFLL_FLCN_CPUCTL);
	if (!ret && hdr->flcn_status)
		ret = -EIO;
	kfree(buf);

	if (ret || (cpuctl & GP102_NAFLL_FLCN_CPUCTL_HALTED)) {
		/* Pairs with smp_load_acquire() in gp102_nafll_ready(). */
		smp_store_release(&nafll->ready, false);
		nvkm_error(subdev,
			   "PMU NAFLL set %u kHz failed (ret=%d cpuctl=0x%08x); falling back to GPCPLL\n",
			   gpc2_khz, ret, cpuctl);
		return ret ? ret : -EIO;
	}

	return 0;
}
