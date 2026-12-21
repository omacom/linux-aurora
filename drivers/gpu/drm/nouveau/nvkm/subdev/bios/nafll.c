// SPDX-License-Identifier: MIT
/*
 * Copyright (c) 2026 Aurora Silicon
 *
 * VBIOS NAFLL (FLL Descriptor Table v1.0) and ADC (VIN Descriptor Table v1.0)
 * parsers for Pascal (GP10x) AVFS clock initialization.
 */
#include <linux/bitops.h>
#include <linux/errno.h>
#include <linux/math64.h>
#include <linux/string.h>

#include <subdev/bios.h>
#include <subdev/bios/bit.h>
#include <subdev/bios/nafll.h>

#define BIT_C_OFF_CLOCK_DOMAINS		0x08
#define BIT_C_OFF_CLOCK_PROGRAMS	0x0c
#define BIT_C_OFF_FLL_TABLE		0x10
#define BIT_C_OFF_VIN_TABLE		0x14

#define FLL_DESC_V10			0x10
#define FLL_DESC_HDR_V10_MIN_SIZE	4
#define FLL_DESC_HDR_V10_FULL_SIZE	6
#define FLL_DESC_ENTRY_V10_MIN_SIZE	15

#define VIN_DESC_V10			0x10
#define VIN_DESC_HDR_V10_MIN_SIZE	9
#define VIN_DESC_ENTRY_V10_MIN_SIZE	3

#define FLL_LUT_VSELECT_MASK		0x0003
#define FLL_LUT_HYST_MASK		0x003c
#define FLL_LUT_HYST_SHIFT		2

#define FLL_PARAMS_MDIV_MASK		0x001f
#define FLL_PARAMS_SKIP_PLDIV		BIT(5)

#define VIN_FLAGS0_CAL_REV_MASK		0x07
#define VIN_FLAGS0_DISABLE_CTRL		BIT(3)
#define VIN_FLAGS0_CAL_TYPE_MASK	0xf0
#define VIN_FLAGS0_CAL_TYPE_SHIFT	4

#define VIN_CAL_V10_SLOPE_FRAC_MASK	0x000001ffU
#define VIN_CAL_V10_SLOPE_INT_MASK	0x00003c00U
#define VIN_CAL_V10_SLOPE_INT_SHIFT	10
#define VIN_CAL_V10_INTCP_FRAC_MASK	0x0003c000U
#define VIN_CAL_V10_INTCP_FRAC_SHIFT	14
#define VIN_CAL_V10_INTCP_INT_MASK	0x0ffc0000U
#define VIN_CAL_V10_INTCP_INT_SHIFT	18

#define VIN_CAL_V20_OFFSET_MASK		0x0000007fU
#define VIN_CAL_V20_GAIN_MASK		0x00000f80U
#define VIN_CAL_V20_GAIN_SHIFT		7

static bool
nvbios_range_ok(struct nvkm_bios *bios, u32 off, u32 len)
{
	u32 end;

	if (!bios || !bios->size || !off || !len)
		return false;
	if (len > U32_MAX - off)
		return false;
	end = off + len;

	/*
	 * nvkm_bios remaps logical offsets >= image0_size to imaged_addr.
	 * Validate the complete translated extent so truncated tables in a
	 * secondary image or tables straddling image0_size are rejected
	 * before any nvbios_rd*() call.
	 */
	if (bios->imaged_addr && off >= bios->image0_size) {
		u32 rel = off - bios->image0_size;

		if (bios->imaged_addr > bios->size ||
		    rel > bios->size - bios->imaged_addr ||
		    len > bios->size - bios->imaged_addr - rel)
			return false;
		return true;
	}

	if (bios->imaged_addr && end > bios->image0_size)
		return false;

	return end <= bios->size;
}

/* All four clock table pointers use the BIT C v2 layout. */
static int
nvbios_nafll_bit(struct nvkm_bios *bios, struct bit_entry *bit, u32 field)
{
	if (!bios || bit_entry(bios, 'C', bit) || bit->version != 2)
		return -ENOENT;
	if (bit->length < field + 4 || !nvbios_range_ok(bios, bit->offset, bit->length))
		return -EINVAL;
	return 0;
}

int
nvbios_vin_parse(struct nvkm_bios *bios, struct nvbios_vin_table *vin)
{
	struct bit_entry bit;
	u32 off, hdr_sz, ent_sz, ent_cnt, vin_cal;
	u8 ver, flags0, cal_type, i;
	int ret;

	if (!vin)
		return -EINVAL;

	memset(vin, 0, sizeof(*vin));
	if (!bios)
		return -EINVAL;

	ret = nvbios_nafll_bit(bios, &bit, BIT_C_OFF_VIN_TABLE);
	if (ret)
		return ret;
	off = nvbios_rd32(bios, bit.offset + BIT_C_OFF_VIN_TABLE);
	if (!off)
		return -ENOENT;
	if (!nvbios_range_ok(bios, off, VIN_DESC_HDR_V10_MIN_SIZE))
		return -EINVAL;

	ver = nvbios_rd08(bios, off + 0);
	hdr_sz = nvbios_rd08(bios, off + 1);
	ent_sz = nvbios_rd08(bios, off + 2);
	ent_cnt = nvbios_rd08(bios, off + 3);
	if (ver != VIN_DESC_V10 || hdr_sz < VIN_DESC_HDR_V10_MIN_SIZE ||
	    ent_sz < VIN_DESC_ENTRY_V10_MIN_SIZE)
		return -EINVAL;
	if (ent_cnt > NVBIOS_VIN_MAX_ENTRIES)
		return -EINVAL;
	if (!nvbios_range_ok(bios, off, hdr_sz + ent_cnt * ent_sz))
		return -EINVAL;

	flags0 = nvbios_rd08(bios, off + 4);
	vin_cal = nvbios_rd32(bios, off + 5);

	cal_type = (flags0 & VIN_FLAGS0_CAL_TYPE_MASK) >>
		   VIN_FLAGS0_CAL_TYPE_SHIFT;

	vin->version = ver;
	vin->cal_rev = flags0 & VIN_FLAGS0_CAL_REV_MASK;
	vin->disable_allowed = !!(flags0 & VIN_FLAGS0_DISABLE_CTRL);
	vin->cal_type = cal_type;

	switch (cal_type) {
	case NVBIOS_VIN_CAL_TYPE_V10: {
		u32 s_int = (vin_cal & VIN_CAL_V10_SLOPE_INT_MASK) >>
			    VIN_CAL_V10_SLOPE_INT_SHIFT;
		u32 s_frac = vin_cal & VIN_CAL_V10_SLOPE_FRAC_MASK;
		u32 i_int = (vin_cal & VIN_CAL_V10_INTCP_INT_MASK) >>
			    VIN_CAL_V10_INTCP_INT_SHIFT;
		u32 i_frac = (vin_cal & VIN_CAL_V10_INTCP_FRAC_MASK) >>
			     VIN_CAL_V10_INTCP_FRAC_SHIFT;

		vin->slope_uv = s_int * 1000U + s_frac;
		vin->intercept_uv = i_int * 1000U + i_frac * 100U;
		break;
	}
	case NVBIOS_VIN_CAL_TYPE_V20:
		vin->offset = vin_cal & VIN_CAL_V20_OFFSET_MASK;
		vin->gain = (vin_cal & VIN_CAL_V20_GAIN_MASK) >> VIN_CAL_V20_GAIN_SHIFT;
		break;
	default:
		return -EINVAL;
	}

	for (i = 0; i < ent_cnt; i++) {
		u32 eo = off + hdr_sz + i * ent_sz;
		struct nvbios_vin_entry *e = &vin->entries[i];
		u8 j;

		e->type = nvbios_rd08(bios, eo + 0);
		e->volt_domain = nvbios_rd08(bios, eo + 1);
		e->id = nvbios_rd08(bios, eo + 2);
		e->flls_shared_mask = 0;

		if (e->type == NVBIOS_VIN_TYPE_DISABLED)
			continue;
		if (e->type != NVBIOS_VIN_TYPE_V10 && e->type != NVBIOS_VIN_TYPE_V20)
			return -EINVAL;
		if (e->id == NVBIOS_VIN_ID_UNDEFINED)
			return -EINVAL;
		for (j = 0; j < i; j++) {
			if (vin->entries[j].type != NVBIOS_VIN_TYPE_DISABLED &&
			    vin->entries[j].id == e->id)
				return -EINVAL;
		}
	}

	vin->count = ent_cnt;
	return 0;
}

/*
 * Map a GP10x VIN device ID to its BAR0 calibration fuse register.
 * GPC0 holds the base slope/intercept; other active IDs hold signed deltas.
 */
int
nvbios_vin_gp10x_reg(u8 id, u32 *addr)
{
	if (!addr)
		return -EINVAL;
	*addr = 0;

	switch (id) {
	case NVBIOS_VIN_ID_SYS:
	case NVBIOS_VIN_ID_LTC:
	case NVBIOS_VIN_ID_XBAR:
		*addr = NVBIOS_VIN_GP10X_CAL_SHARED_REG;
		return 0;
	case NVBIOS_VIN_ID_GPC0:
		*addr = NVBIOS_VIN_GP10X_CAL_GPC0_REG;
		return 0;
	case NVBIOS_VIN_ID_GPC1:
		*addr = NVBIOS_VIN_GP10X_CAL_GPC1_REG;
		return 0;
	case NVBIOS_VIN_ID_GPC2:
		*addr = NVBIOS_VIN_GP10X_CAL_GPC2_REG;
		return 0;
	case NVBIOS_VIN_ID_GPC3:
		*addr = NVBIOS_VIN_GP10X_CAL_GPC3_REG;
		return 0;
	case NVBIOS_VIN_ID_GPC4:
		*addr = NVBIOS_VIN_GP10X_CAL_GPC4_REG;
		return 0;
	case NVBIOS_VIN_ID_GPC5:
		*addr = NVBIOS_VIN_GP10X_CAL_GPC5_REG;
		return 0;
	case NVBIOS_VIN_ID_SRAM:
		*addr = NVBIOS_VIN_GP10X_CAL_SRAM_REG;
		return 0;
	default:
		return -EINVAL;
	}
}

/*
 * Decode GP10x V10 VIN calibration fuses into microvolts per code and
 * microvolts. GPC0 carries U12.2 intercept and U4.10 slope; delta fuses
 * carry a signed 8.2 (or 9.1 for SRAM) intercept delta and signed 1.10
 * slope delta relative to GPC0.
 */
int
nvbios_vin_decode_gp10x_v10(u8 id, u8 revision, u32 gpc0_raw, u32 delta_raw,
			    struct nvbios_vin_v10_record *rec)
{
	u32 reg, gpc0_icpt_q2, gpc0_slope_q10;
	u32 icpt_uv, slope_uv;

	if (!rec)
		return -EINVAL;
	memset(rec, 0, sizeof(*rec));

	if (nvbios_vin_gp10x_reg(id, &reg))
		return -EINVAL;
	if (!gpc0_raw || gpc0_raw == ~0U)
		return -EINVAL;

	gpc0_icpt_q2 = (((gpc0_raw >> 16) & 0xfffU) << 2) |
		       ((gpc0_raw >> 14) & 0x3U);
	gpc0_slope_q10 = (((gpc0_raw >> 10) & 0xfU) << 10) |
			 (gpc0_raw & 0x3ffU);
	icpt_uv = (gpc0_icpt_q2 * 1000U) >> 2;
	slope_uv = (gpc0_slope_q10 * 1000U) >> 10;
	if (!slope_uv)
		return -EINVAL;

	if (id != NVBIOS_VIN_ID_GPC0) {
		u32 d_icpt_uv, d_slope_q10, d_slope_uv;
		bool icpt_neg, slope_neg;

		if (delta_raw == ~0U)
			return -EINVAL;

		icpt_neg = !!(delta_raw & BIT(22));
		slope_neg = !!(delta_raw & BIT(11));

		if (id == NVBIOS_VIN_ID_SRAM) {
			u32 d_icpt_q1 = (((delta_raw >> 13) & 0x1ffU) << 1) |
					((delta_raw >> 12) & 0x1U);

			d_icpt_uv = (d_icpt_q1 * 1000U) >> 1;
		} else {
			u32 d_icpt_q2 = (((delta_raw >> 14) & 0xffU) << 2) |
					((delta_raw >> 12) & 0x3U);

			d_icpt_uv = (d_icpt_q2 * 1000U) >> 2;
		}

		d_slope_q10 = (((delta_raw >> 10) & 0x1U) << 10) |
			      (delta_raw & 0x3ffU);
		d_slope_uv = (d_slope_q10 * 1000U) >> 10;

		if (icpt_neg) {
			if (d_icpt_uv > icpt_uv)
				return -EINVAL;
			icpt_uv -= d_icpt_uv;
		} else {
			icpt_uv += d_icpt_uv;
		}

		if (slope_neg) {
			if (d_slope_uv >= slope_uv)
				return -EINVAL;
			slope_uv -= d_slope_uv;
		} else {
			slope_uv += d_slope_uv;
		}
	}

	rec->id = id;
	rec->revision = revision;
	rec->slope_uv = slope_uv;
	rec->intercept_uv = icpt_uv;
	return 0;
}

/*
 * Pair decoded V10 calibration with the active VIN descriptors. The fuse
 * reader supplies device IDs, while FLLs refer to descriptor indices.
 * Require a complete set from the revision described by the VBIOS.
 */
int
nvbios_vin_bind_v10(const struct nvbios_vin_table *vin,
		    const struct nvbios_vin_v10_record *records, unsigned int count,
		    struct nvbios_vin_v10_map *map)
{
	struct nvbios_vin_v10_map next = {};
	unsigned int i, j, active = 0;

	if (!map)
		return -EINVAL;
	memset(map, 0, sizeof(*map));
	if (!vin || !records || !count || count > vin->count ||
	    vin->count > NVBIOS_VIN_MAX_ENTRIES)
		return -EINVAL;
	if (vin->version != VIN_DESC_V10 || vin->cal_type != NVBIOS_VIN_CAL_TYPE_V10)
		return -EOPNOTSUPP;

	for (i = 0; i < vin->count; i++) {
		const struct nvbios_vin_entry *e = &vin->entries[i];

		if (e->type == NVBIOS_VIN_TYPE_DISABLED)
			continue;
		if (e->type != NVBIOS_VIN_TYPE_V10)
			return -EOPNOTSUPP;
		active++;
	}
	if (active != count)
		return -EINVAL;

	for (i = 0; i < count; i++) {
		const struct nvbios_vin_v10_record *r = &records[i];

		if (r->revision != vin->cal_rev || !r->slope_uv ||
		    r->id == NVBIOS_VIN_ID_UNDEFINED)
			return -EINVAL;
		for (j = 0; j < vin->count; j++) {
			if (vin->entries[j].type == NVBIOS_VIN_TYPE_V10 &&
			    vin->entries[j].id == r->id)
				break;
		}
		if (j == vin->count || (next.valid & BIT(j)))
			return -EINVAL;
		next.entries[j] = *r;
		next.valid |= BIT(j);
	}

	*map = next;
	return 0;
}

int
nvbios_nafll_parse(struct nvkm_bios *bios, struct nvbios_vin_table *vin,
		   struct nvbios_nafll_table *nafll)
{
	struct bit_entry bit;
	u32 off, hdr_sz, ent_sz, ent_cnt;
	u32 shared[NVBIOS_VIN_MAX_ENTRIES] = {};
	u32 ids = 0, masters = 0;
	u8 ver, i, j;
	int ret;

	if (!nafll)
		return -EINVAL;

	memset(nafll, 0, sizeof(*nafll));
	if (!bios || (vin && vin->count > NVBIOS_VIN_MAX_ENTRIES))
		return -EINVAL;

	ret = nvbios_nafll_bit(bios, &bit, BIT_C_OFF_FLL_TABLE);
	if (ret)
		return ret;
	off = nvbios_rd32(bios, bit.offset + BIT_C_OFF_FLL_TABLE);
	if (!off)
		return -ENOENT;
	if (!nvbios_range_ok(bios, off, FLL_DESC_HDR_V10_MIN_SIZE))
		return -EINVAL;

	ver = nvbios_rd08(bios, off + 0);
	hdr_sz = nvbios_rd08(bios, off + 1);
	ent_sz = nvbios_rd08(bios, off + 2);
	ent_cnt = nvbios_rd08(bios, off + 3);
	if (ver != FLL_DESC_V10 || hdr_sz < FLL_DESC_HDR_V10_MIN_SIZE ||
	    ent_sz < FLL_DESC_ENTRY_V10_MIN_SIZE)
		return -EINVAL;
	if (ent_cnt > NVBIOS_NAFLL_MAX_ENTRIES)
		return -EINVAL;
	if (!nvbios_range_ok(bios, off, hdr_sz + ent_cnt * ent_sz))
		return -EINVAL;

	for (i = 0; i < ent_cnt; i++) {
		u32 eo = off + hdr_sz + i * ent_sz;
		struct nvbios_nafll_entry *e = &nafll->entries[i];
		u16 lut_params, fll_params;

		e->type = nvbios_rd08(bios, eo + 0);
		if (e->type == NVBIOS_NAFLL_TYPE_DISABLED)
			continue;
		if (e->type != NVBIOS_NAFLL_TYPE_AVFS)
			return -EOPNOTSUPP;

		e->clk_domain = nvbios_rd08(bios, eo + 1) & 0x1f;
		e->id = nvbios_rd08(bios, eo + 2);
		lut_params = nvbios_rd16(bios, eo + 3);
		e->vin_idx_logic = nvbios_rd08(bios, eo + 5);
		e->vin_idx_sram = nvbios_rd08(bios, eo + 6);
		fll_params = nvbios_rd16(bios, eo + 7);
		e->min_freq_vfe_idx = nvbios_rd08(bios, eo + 9);
		e->freq_ctrl_idx = nvbios_rd08(bios, eo + 10);
		e->ref_freq_mhz = nvbios_rd16(bios, eo + 11);
		e->ffr_cutoff_freq_mhz = nvbios_rd16(bios, eo + 13);

		e->vselect_mode = lut_params & FLL_LUT_VSELECT_MASK;
		e->hysteresis_threshold = (lut_params & FLL_LUT_HYST_MASK) >>
					  FLL_LUT_HYST_SHIFT;
		e->mdiv = fll_params & FLL_PARAMS_MDIV_MASK;
		e->skip_pldiv_below_dvco_min = !!(fll_params &
						  FLL_PARAMS_SKIP_PLDIV);

		if (e->id >= 32 || !e->mdiv || !e->ref_freq_mhz)
			return -EINVAL;

		if (ids & BIT(e->id))
			return -EINVAL;
		ids |= BIT(e->id);
		if (e->vselect_mode > NVBIOS_NAFLL_VSELECT_SRAM)
			return -EINVAL;
		if (e->vin_idx_logic == NVBIOS_VIN_ID_UNDEFINED)
			return -EINVAL;
		if (e->vin_idx_sram == NVBIOS_VIN_ID_UNDEFINED &&
		    e->vselect_mode != NVBIOS_NAFLL_VSELECT_LOGIC)
			return -EINVAL;

		if (vin) {
			if (e->vin_idx_logic >= vin->count ||
			    vin->entries[e->vin_idx_logic].type ==
			    NVBIOS_VIN_TYPE_DISABLED)
				return -EINVAL;
			shared[e->vin_idx_logic] |= BIT(e->id);

			if (e->vin_idx_sram != NVBIOS_VIN_ID_UNDEFINED) {
				if (e->vin_idx_sram >= vin->count ||
				    vin->entries[e->vin_idx_sram].type ==
				    NVBIOS_VIN_TYPE_DISABLED)
					return -EINVAL;
				shared[e->vin_idx_sram] |= BIT(e->id);
			}
		}

		/* Program each domain through its first active FLL. Unlike
		 * the VIN sharing mask, both LUT masks use table indices.
		 * Every member of a broadcast group must share the same
		 * reference clock and MDIV so one NDIV maps to one rate.
		 */
		for (j = 0; j < i; j++) {
			if ((masters & BIT(j)) &&
			    nafll->entries[j].clk_domain == e->clk_domain)
				break;
		}
		if (j == i) {
			masters |= BIT(i);
		} else if (nafll->entries[j].ref_freq_mhz != e->ref_freq_mhz ||
			   nafll->entries[j].mdiv != e->mdiv) {
			return -EINVAL;
		}
		nafll->entries[j].lut_broadcast_mask |= BIT(i);
	}

	/* Publish the domain and VIN masks only after validating all entries. */
	nafll->version = ver;
	nafll->count = ent_cnt;
	nafll->lut_master_mask = masters;
	if (hdr_sz >= FLL_DESC_HDR_V10_FULL_SIZE)
		nafll->max_min_freq_mhz = nvbios_rd16(bios, off + 4);
	if (vin) {
		for (i = 0; i < vin->count; i++)
			vin->entries[i].flls_shared_mask = shared[i];
	}
	return 0;
}

/*
 * A regime applies to the whole broadcast group. The VBIOS cutoff is
 * inclusive and uses the domain clock (e.g. GPC2CLK), in MHz. Compare
 * in kHz so the first fractional MHz above it selects FR.
 */
static enum nvbios_nafll_regime
nvbios_nafll_domain_regime(const struct nvbios_nafll_table *nafll, u8 domain,
			   u32 target_khz, u16 *common_mhz)
{
	enum nvbios_nafll_regime regime = NVBIOS_NAFLL_REGIME_INVALID;
	bool mixed = false;
	u16 lowest = 0;
	u8 i;

	if (!nafll || !target_khz || nafll->count > NVBIOS_NAFLL_MAX_ENTRIES)
		return NVBIOS_NAFLL_REGIME_INVALID;

	for (i = 0; i < nafll->count; i++) {
		const struct nvbios_nafll_entry *e = &nafll->entries[i];
		enum nvbios_nafll_regime next;

		if (e->type == NVBIOS_NAFLL_TYPE_DISABLED || e->clk_domain != domain)
			continue;
		if (e->type != NVBIOS_NAFLL_TYPE_AVFS)
			return NVBIOS_NAFLL_REGIME_INVALID;

		next = target_khz <= e->ffr_cutoff_freq_mhz * 1000U ?
		       NVBIOS_NAFLL_REGIME_FFR : NVBIOS_NAFLL_REGIME_FR;
		if (regime == NVBIOS_NAFLL_REGIME_INVALID || e->ffr_cutoff_freq_mhz < lowest)
			lowest = e->ffr_cutoff_freq_mhz;
		if (regime != NVBIOS_NAFLL_REGIME_INVALID && regime != next)
			mixed = true;
		regime = next;
	}
	if (mixed) {
		if (common_mhz)
			*common_mhz = lowest;
		return NVBIOS_NAFLL_REGIME_INVALID;
	}
	return regime;
}

static int
nvbios_nafll_domain_scale_entry(const struct nvbios_nafll_table *nafll,
				u8 domain,
				const struct nvbios_nafll_entry **out)
{
	const struct nvbios_nafll_entry *first = NULL;
	u8 i;

	if (!nafll || nafll->count > NVBIOS_NAFLL_MAX_ENTRIES)
		return -EINVAL;

	for (i = 0; i < nafll->count; i++) {
		const struct nvbios_nafll_entry *e = &nafll->entries[i];

		if (e->type == NVBIOS_NAFLL_TYPE_DISABLED ||
		    e->clk_domain != domain)
			continue;
		if (e->type != NVBIOS_NAFLL_TYPE_AVFS)
			return -EINVAL;
		if (!first) {
			first = e;
			continue;
		}
		if (e->ref_freq_mhz != first->ref_freq_mhz ||
		    e->mdiv != first->mdiv)
			return -EINVAL;
	}
	if (!first)
		return -EINVAL;
	if (out)
		*out = first;
	return 0;
}

enum nvbios_nafll_regime
nvbios_nafll_regime(const struct nvbios_nafll_table *nafll, u8 domain, u32 target_khz)
{
	return nvbios_nafll_domain_regime(nafll, domain, target_khz, NULL);
}

#define CLK_DOMAIN_MASTER	1
#define CLK_DOMAIN_SLAVE	2
#define CLK_PROG_MASTER_RATIO	0
#define CLK_PROG_SLAVE		2
#define CLK_PROG_SOURCE_FLL	0x20

struct nvbios_clock_tables {
	u32 dom, prog, stride;
	u8 dom_size, dom_count;
	u8 prog_size, prog_count;
	u8 slave_size, slave_count;
};

static int
nvbios_nafll_clocks(struct nvkm_bios *bios, struct nvbios_clock_tables *t)
{
	struct bit_entry bit;
	u32 dom, prog, dh, ph;
	u8 vf_size, vf_count;
	int ret;

	ret = nvbios_nafll_bit(bios, &bit, BIT_C_OFF_CLOCK_PROGRAMS);
	if (ret)
		return ret;
	dom = nvbios_rd32(bios, bit.offset + BIT_C_OFF_CLOCK_DOMAINS);
	prog = nvbios_rd32(bios, bit.offset + BIT_C_OFF_CLOCK_PROGRAMS);
	if (!nvbios_range_ok(bios, dom, 7) || !nvbios_range_ok(bios, prog, 8))
		return -EINVAL;
	if (nvbios_rd08(bios, dom) != 0x10 || nvbios_rd08(bios, prog) != 0x10)
		return -EOPNOTSUPP;

	dh = nvbios_rd08(bios, dom + 1);
	t->dom_size = nvbios_rd08(bios, dom + 2);
	t->dom_count = nvbios_rd08(bios, dom + 3);
	if (dh < 7 || t->dom_size < 9 || !t->dom_count || t->dom_count > 32 ||
	    !nvbios_range_ok(bios, dom, dh + t->dom_count * t->dom_size))
		return -EINVAL;
	t->dom = dom + dh;

	ph = nvbios_rd08(bios, prog + 1);
	t->prog_size = nvbios_rd08(bios, prog + 2);
	t->prog_count = nvbios_rd08(bios, prog + 3);
	t->slave_size = nvbios_rd08(bios, prog + 4);
	t->slave_count = nvbios_rd08(bios, prog + 5);
	vf_size = nvbios_rd08(bios, prog + 6);
	vf_count = nvbios_rd08(bios, prog + 7);
	t->stride = t->prog_size + t->slave_count * t->slave_size + vf_count * vf_size;
	if (ph < 8 || t->prog_size < 5 || t->slave_size < 3 ||
	    !t->prog_count || !t->slave_count || !vf_count || vf_size < 2 ||
	    !nvbios_range_ok(bios, prog, ph + t->prog_count * t->stride))
		return -EINVAL;
	t->prog = prog + ph;
	return 0;
}

/*
 * Accept only a single FLL program per domain. Combining independent
 * program maxima and ratios can describe a point no program supports.
 */
static int
nvbios_nafll_program(struct nvkm_bios *bios, const struct nvbios_clock_tables *t,
		     u8 domain, u8 type, u32 *program)
{
	u32 d = t->dom + domain * t->dom_size;
	u8 first = nvbios_rd08(bios, d + 1);
	u8 last = nvbios_rd08(bios, d + 2);
	u32 p;

	if (first >= t->prog_count || first != last)
		return -EOPNOTSUPP;
	p = t->prog + first * t->stride;
	if ((nvbios_rd08(bios, p) & 0x7f) != (CLK_PROG_SOURCE_FLL | type))
		return -EOPNOTSUPP;

	*program = p;
	return 0;
}

/* Last master MHz for which floor(master * ratio / 100) <= ceiling. */
static u32
nvbios_nafll_master_bound(u16 ceiling, u8 ratio)
{
	return (ceiling * 100U + 99) / ratio;
}

/*
 * Check the geometry of a ratio program in whole domain MHz. The caller
 * must independently validate the voltage curve, calibration and live caps.
 */
static int
nvbios_nafll_build_plan(struct nvkm_bios *bios, const struct nvbios_nafll_table *nafll,
			u8 master, u16 master_mhz, bool exact, struct nvbios_nafll_plan *plan)
{
	struct nvbios_nafll_plan next = {};
	struct nvbios_clock_tables t;
	u32 required, p, d, limit;
	u8 ratio[32] = {};
	int ret;
	u8 i;

	if (!plan)
		return -EINVAL;
	memset(plan, 0, sizeof(*plan));
	ret = nvbios_nafll_clocks(bios, &t);
	if (ret)
		return ret;
	if (master >= t.dom_count)
		return -EINVAL;
	d = t.dom + master * t.dom_size;
	if ((nvbios_rd08(bios, d) & 0x1f) != CLK_DOMAIN_MASTER)
		return -EINVAL;
	ret = nvbios_nafll_program(bios, &t, master, CLK_PROG_MASTER_RATIO, &p);
	if (ret)
		return ret;

	required = BIT(master);
	for (i = 0; i < t.dom_count; i++) {
		d = t.dom + i * t.dom_size;
		if ((nvbios_rd08(bios, d) & 0x1f) == CLK_DOMAIN_SLAVE &&
		    (nvbios_rd08(bios, d + 3) & 0x0f) == master)
			required |= BIT(i);
	}

	next.domains = BIT(master);
	limit = nvbios_rd16(bios, p + 1);
	if (limit > master_mhz)
		limit = master_mhz;
	ratio[master] = 100;
	for (i = 0; i < t.slave_count; i++) {
		u32 s = p + t.prog_size + i * t.slave_size;
		u8 domain = nvbios_rd08(bios, s);
		u32 slave, bound;

		if (domain == 0xff)
			continue;
		if (domain >= t.dom_count || !(required & BIT(domain)) ||
		    (next.domains & BIT(domain)))
			return -EINVAL;
		ret = nvbios_nafll_program(bios, &t, domain, CLK_PROG_SLAVE, &slave);
		if (ret)
			return ret;
		ratio[domain] = nvbios_rd08(bios, s + 1);
		if (!ratio[domain])
			return -ERANGE;

		bound = nvbios_nafll_master_bound(nvbios_rd16(bios, slave + 1), ratio[domain]);
		if (limit > bound)
			limit = bound;
		next.domains |= BIT(domain);
	}
	if (next.domains != required)
		return -EINVAL;
	if (!limit || (exact && limit != master_mhz))
		return -ERANGE;

recompute:
	next.fr_mask = 0;
	for (i = 0; i < t.dom_count; i++) {
		const struct nvbios_nafll_entry *fll = NULL;
		enum nvbios_nafll_regime regime;
		u16 common_mhz = 0;
		u32 target_khz, check_khz;

		if (!(next.domains & BIT(i)))
			continue;
		next.mhz[i] = limit * ratio[i] / 100;
		if (!next.mhz[i])
			return -ERANGE;

		ret = nvbios_nafll_domain_scale_entry(nafll, i, &fll);
		if (ret)
			return ret;

		target_khz = (u32)next.mhz[i] * 1000U;
		check_khz = target_khz;
		if (fll->ref_freq_mhz || fll->mdiv) {
			u8 ndiv = 0;

			ret = nvbios_nafll_ndiv(fll, target_khz, &ndiv);
			if (ret)
				return ret;
			ret = nvbios_nafll_ndiv_khz(fll, ndiv, &check_khz);
			if (ret)
				return ret;
		}

		regime = nvbios_nafll_domain_regime(nafll, i, check_khz,
						    &common_mhz);
		if (regime == NVBIOS_NAFLL_REGIME_INVALID) {
			u32 bound;

			if (exact || !common_mhz)
				return -EINVAL;

			/*
			 * Between differing cutoffs (including after NDIV
			 * floor quantization) the group cannot agree. Drop
			 * to the last common fixed rate and recheck all
			 * domains. Each domain forces at most one such drop.
			 */
			bound = nvbios_nafll_master_bound(common_mhz, ratio[i]);
			if (bound >= limit)
				return -ERANGE;
			limit = bound;
			goto recompute;
		}
		if (regime == NVBIOS_NAFLL_REGIME_FR)
			next.fr_mask |= BIT(i);
	}
	*plan = next;
	return 0;
}

int
nvbios_nafll_plan(struct nvkm_bios *bios, const struct nvbios_nafll_table *nafll,
		  u8 master, u16 master_mhz, struct nvbios_nafll_plan *plan)
{
	return nvbios_nafll_build_plan(bios, nafll, master, master_mhz, true, plan);
}

int
nvbios_nafll_plan_at_most(struct nvkm_bios *bios, const struct nvbios_nafll_table *nafll,
			  u8 master, u16 ceiling_mhz, struct nvbios_nafll_plan *plan)
{
	return nvbios_nafll_build_plan(bios, nafll, master, ceiling_mhz, false, plan);
}

int
nvbios_nafll_lut_uv(u8 idx, u32 *uv)
{
	if (!uv)
		return -EINVAL;
	*uv = 0;
	if (idx >= NVBIOS_NAFLL_LUT_COUNT_GP10X)
		return -EINVAL;

	*uv = NVBIOS_NAFLL_LUT_MIN_UV + (u32)idx * NVBIOS_NAFLL_LUT_STEP_UV;
	return 0;
}

/*
 * Convert a domain kHz ceiling to the highest NAFLL NDIV whose output
 * frequency does not exceed target_khz (floor division).
 */
int
nvbios_nafll_ndiv(const struct nvbios_nafll_entry *entry, u32 target_khz, u8 *ndiv)
{
	u64 ref_khz, raw;

	if (!ndiv)
		return -EINVAL;
	*ndiv = 0;
	if (!entry || entry->type != NVBIOS_NAFLL_TYPE_AVFS ||
	    !entry->mdiv || !entry->ref_freq_mhz || !target_khz)
		return -EINVAL;

	ref_khz = (u64)entry->ref_freq_mhz * 1000ULL;
	raw = div64_u64((u64)target_khz * entry->mdiv, ref_khz);
	if (!raw || raw > NVBIOS_NAFLL_NDIV_MAX)
		return -ERANGE;

	*ndiv = (u8)raw;
	return 0;
}

int
nvbios_nafll_ndiv_khz(const struct nvbios_nafll_entry *entry, u8 ndiv, u32 *khz)
{
	u64 out;

	if (!khz)
		return -EINVAL;
	*khz = 0;
	if (!entry || entry->type != NVBIOS_NAFLL_TYPE_AVFS ||
	    !entry->mdiv || !entry->ref_freq_mhz || !ndiv)
		return -EINVAL;

	out = div_u64((u64)entry->ref_freq_mhz * 1000ULL * ndiv, entry->mdiv);
	if (!out || out > U32_MAX)
		return -ERANGE;

	*khz = (u32)out;
	return 0;
}

/*
 * Build a monotonic non-decreasing GP10x NAFLL NDIV lookup table bounded by
 * both per-voltage VFE limits and the linked-domain ceiling. Walking downward
 * clamps any non-monotonic lower-voltage point down rather than up so a
 * voltage droop never raises frequency and no entry exceeds its limit.
 */
int
nvbios_nafll_build_lut(const struct nvbios_nafll_entry *entry,
		       const u32 *max_khz, u8 count, u32 ceiling_khz,
		       struct nvbios_nafll_lut *lut)
{
	struct nvbios_nafll_lut next = {};
	u8 upper = NVBIOS_NAFLL_NDIV_MAX;
	u8 i;

	if (!lut)
		return -EINVAL;
	memset(lut, 0, sizeof(*lut));
	if (!entry || !max_khz || !count || count > NVBIOS_NAFLL_LUT_COUNT_GP10X ||
	    !ceiling_khz)
		return -EINVAL;

	for (i = count; i-- > 0; ) {
		u32 eff_khz = max_khz[i] < ceiling_khz ? max_khz[i] : ceiling_khz;
		u8 ndiv;
		int ret;

		ret = nvbios_nafll_ndiv(entry, eff_khz, &ndiv);
		if (ret)
			return ret;
		if (ndiv > upper)
			ndiv = upper;
		next.ndiv[i] = ndiv;
		upper = ndiv;
	}

	next.count = count;
	*lut = next;
	return 0;
}

/*
 * Build monotonic GP10x NAFLL lookup tables for a master domain and every
 * linked companion domain in a single downward pass. Each voltage index is
 * planned through nvbios_nafll_plan_at_most() so companion domains track the
 * master VBIOS ratio at every voltage step and no entry exceeds its ceiling.
 */
int
nvbios_nafll_build_linked_luts(struct nvkm_bios *bios,
			       const struct nvbios_nafll_table *nafll,
			       u8 master, const u32 *master_max_khz,
			       u8 count, u16 ceiling_mhz,
			       struct nvbios_nafll_lut_set *set)
{
	const struct nvbios_nafll_entry *fll[32] = {};
	struct nvbios_nafll_plan ceil_plan, pt_plan;
	u8 upper[32];
	u8 i, d;
	int ret;

	if (!set)
		return -EINVAL;
	memset(set, 0, sizeof(*set));
	if (!bios || !nafll || master >= 32 || !master_max_khz ||
	    !count || count > NVBIOS_NAFLL_LUT_COUNT_GP10X || !ceiling_mhz)
		return -EINVAL;

	ret = nvbios_nafll_plan_at_most(bios, nafll, master, ceiling_mhz,
					&ceil_plan);
	if (ret)
		return ret;

	for (i = 0; i < nafll->count && i < NVBIOS_NAFLL_MAX_ENTRIES; i++) {
		const struct nvbios_nafll_entry *e = &nafll->entries[i];

		if (!(nafll->lut_master_mask & BIT(i)) ||
		    e->type != NVBIOS_NAFLL_TYPE_AVFS || e->clk_domain >= 32)
			continue;
		if (ceil_plan.domains & BIT(e->clk_domain)) {
			if (fll[e->clk_domain])
				return -EINVAL;
			fll[e->clk_domain] = e;
		}
	}

	for (d = 0; d < 32; d++) {
		const struct nvbios_nafll_entry *check = NULL;

		if (!(ceil_plan.domains & BIT(d)))
			continue;
		if (!fll[d] || !fll[d]->ref_freq_mhz || !fll[d]->mdiv)
			return -EINVAL;
		ret = nvbios_nafll_domain_scale_entry(nafll, d, &check);
		if (ret || check->ref_freq_mhz != fll[d]->ref_freq_mhz ||
		    check->mdiv != fll[d]->mdiv)
			return -EINVAL;
		upper[d] = NVBIOS_NAFLL_NDIV_MAX;
	}

	for (i = count; i-- > 0; ) {
		u32 req_mhz = master_max_khz[i] / 1000U;

		if (!req_mhz) {
			ret = -ERANGE;
			goto fail;
		}
		if (req_mhz > ceil_plan.mhz[master])
			req_mhz = ceil_plan.mhz[master];

		ret = nvbios_nafll_plan_at_most(bios, nafll, master,
						(u16)req_mhz, &pt_plan);
		if (ret)
			goto fail;
		if (pt_plan.domains != ceil_plan.domains) {
			ret = -EINVAL;
			goto fail;
		}

		for (d = 0; d < 32; d++) {
			enum nvbios_nafll_regime regime;
			u32 eff_khz, cap_khz, q_khz = 0;
			u16 common_mhz = 0;
			u8 ndiv;

			if (!(ceil_plan.domains & BIT(d)))
				continue;

			eff_khz = (u32)pt_plan.mhz[d] * 1000U;
			cap_khz = (u32)ceil_plan.mhz[d] * 1000U;
			if (eff_khz > cap_khz)
				eff_khz = cap_khz;

			ret = nvbios_nafll_ndiv(fll[d], eff_khz, &ndiv);
			if (ret)
				goto fail;
			if (ndiv > upper[d])
				ndiv = upper[d];

			ret = nvbios_nafll_ndiv_khz(fll[d], ndiv, &q_khz);
			if (ret)
				goto fail;
			regime = nvbios_nafll_domain_regime(nafll, d, q_khz,
							    &common_mhz);
			if (regime == NVBIOS_NAFLL_REGIME_INVALID) {
				if (!common_mhz) {
					ret = -EINVAL;
					goto fail;
				}
				ret = nvbios_nafll_ndiv(fll[d],
							(u32)common_mhz * 1000U,
							&ndiv);
				if (ret)
					goto fail;
				if (ndiv > upper[d])
					ndiv = upper[d];
				ret = nvbios_nafll_ndiv_khz(fll[d], ndiv, &q_khz);
				if (ret)
					goto fail;
				if (nvbios_nafll_domain_regime(nafll, d, q_khz,
							       NULL) ==
				    NVBIOS_NAFLL_REGIME_INVALID) {
					ret = -EINVAL;
					goto fail;
				}
			}

			set->luts[d].ndiv[i] = ndiv;
			upper[d] = ndiv;
		}
	}

	for (d = 0; d < 32; d++) {
		if (ceil_plan.domains & BIT(d))
			set->luts[d].count = count;
	}
	set->domains = ceil_plan.domains;
	return 0;

fail:
	memset(set, 0, sizeof(*set));
	return ret;
}
