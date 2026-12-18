// SPDX-License-Identifier: MIT
/*
 * Copyright (c) 2026 Aurora Silicon
 *
 * VBIOS VFE 3.0 (Voltage-Frequency Equation) and Clock Programming Table 1.0
 * pure-integer evaluator for Pascal (GP10x). Evaluates the card's own VBIOS
 * V/F curve using software IEEE-754 binary32 arithmetic (no kernel FPU).
 */
#include <linux/bitops.h>
#include <linux/limits.h>

#include <subdev/bios.h>
#include <subdev/bios/bit.h>
#include <subdev/bios/vfe.h>

#define NVBIOS_VFE_MAX_VARS	32
#define NVBIOS_VFE_MAX_DEPTH	8
#define NVBIOS_VFE_MAX_HOPS	32

#define NVBIOS_VFE_VAR_FREQ	0x01
#define NVBIOS_VFE_VAR_VOLT	0x02
#define NVBIOS_VFE_VAR_TEMP	0x03
#define NVBIOS_VFE_VAR_FUSE	0x04
#define NVBIOS_VFE_VAR_PROD	0x05
#define NVBIOS_VFE_VAR_SUM	0x06

#define NVBIOS_VFE_EQU_QUAD	0x01
#define NVBIOS_VFE_EQU_MINMAX	0x02
#define NVBIOS_VFE_EQU_COMPARE	0x03

/* Discard at least one bit, rounding to nearest with ties to even. */
static u64
nvbios_f32_round(u64 value, unsigned int shift)
{
	u64 half = BIT_ULL(shift - 1);

	return (value + (half - 1) + ((value >> shift) & 1)) >> shift;
}

static u32
nvbios_f32_from_s64(s64 v)
{
	u32 sign = 0;
	u64 mag;
	int msb;
	u32 exp, mant;

	if (!v)
		return 0;

	if (v < 0) {
		sign = BIT(31);
		mag = -(u64)v;
	} else {
		mag = (u64)v;
	}

	msb = fls64(mag) - 1;
	exp = (u32)(msb + 127);

	if (msb <= 23) {
		mant = (u32)(mag << (23 - msb)) & 0x7fffffU;
	} else {
		int sh = msb - 23;
		u64 r = nvbios_f32_round(mag, sh);

		if (r >= BIT_ULL(24)) {
			r >>= 1;
			exp++;
		}
		mant = (u32)r & 0x7fffffU;
	}

	return sign | (exp << 23) | mant;
}

static s32
nvbios_f32_to_s32(u32 a)
{
	int exp = (int)((a >> 23) & 0xff) - 127;
	u32 mant = (a & 0x7fffffU) | BIT(23);
	bool neg = !!(a & BIT(31));
	u64 val;

	if (!(a & 0x7fffffffU) || exp < 0)
		return 0;
	if (exp >= 31)
		return neg ? S32_MIN : S32_MAX;

	if (exp >= 23)
		val = (u64)mant << (exp - 23);
	else
		val = (u64)mant >> (23 - exp);

	return neg ? -(s32)val : (s32)val;
}

static bool
nvbios_f32_is_finite(u32 a)
{
	return ((a >> 23) & 0xff) != 0xff;
}

static int
nvbios_f32_cmp(u32 a, u32 b)
{
	s32 sa, sb;

	if (!(a & 0x7fffffffU) && !(b & 0x7fffffffU))
		return 0;

	sa = (a & BIT(31)) ? -(s32)(a & 0x7fffffffU) : (s32)(a & 0x7fffffffU);
	sb = (b & BIT(31)) ? -(s32)(b & 0x7fffffffU) : (s32)(b & 0x7fffffffU);
	return (sa > sb) - (sa < sb);
}

static u32
nvbios_f32_mul(u32 a, u32 b)
{
	u32 sign = (a ^ b) & BIT(31);
	int ea = (int)((a >> 23) & 0xff);
	int eb = (int)((b >> 23) & 0xff);
	u64 ma, mb, prod;
	int exp;

	if (!ea || !eb)
		return 0;
	if (ea == 0xff || eb == 0xff)
		return sign | (0xffU << 23);

	ma = (a & 0x7fffffU) | BIT(23);
	mb = (b & 0x7fffffU) | BIT(23);
	prod = ma * mb;
	exp = ea + eb - 127;

	if (prod & BIT_ULL(47)) {
		prod = nvbios_f32_round(prod, 24);
		exp++;
	} else {
		prod = nvbios_f32_round(prod, 23);
	}

	if (prod & BIT_ULL(24)) {
		prod >>= 1;
		exp++;
	}

	if (exp <= 0)
		return 0;
	if (exp >= 0xff)
		return sign | (0xffU << 23);

	return sign | ((u32)exp << 23) | ((u32)prod & 0x7fffffU);
}

static u32
nvbios_f32_add(u32 a, u32 b)
{
	u32 sa = a & BIT(31), sb = b & BIT(31);
	int ea = (int)((a >> 23) & 0xff), eb = (int)((b >> 23) & 0xff);
	u32 ma = a & 0x7fffffU, mb = b & 0x7fffffU;
	u64 res;
	int diff, shift, er;

	if (!ea)
		return b;
	if (!eb)
		return a;
	if (ea == 0xff)
		return a;
	if (eb == 0xff)
		return b;

	ma |= BIT(23);
	mb |= BIT(23);

	if (ea < eb || (ea == eb && ma < mb)) {
		swap(sa, sb);
		swap(ea, eb);
		swap(ma, mb);
	}

	diff = ea - eb;
	if (diff > 26)
		return sa | ((u32)ea << 23) | (ma & 0x7fffffU);

	/*
	 * Align at the smaller exponent so subtraction keeps every bit
	 * of the temperature correction. The larger significand needs at
	 * most 24 + 26 bits. Normalize the exact result before rounding.
	 */
	res = (u64)ma << diff;
	res = sa == sb ? res + mb : res - mb;
	if (!res)
		return 0;

	shift = fls64(res) - 24;
	er = eb + shift;
	if (shift > 0)
		res = nvbios_f32_round(res, shift);
	else
		res <<= -shift;

	if (res & BIT_ULL(24)) {
		res >>= 1;
		er++;
	}

	if (er <= 0)
		return 0;
	if (er >= 0xff)
		return sa | (0xffU << 23);

	return sa | ((u32)er << 23) | ((u32)res & 0x7fffffU);
}

static int
nvbios_vfe_eval_equ(struct nvkm_bios *bios, u32 ebase, u8 esz, u8 ecnt,
		    u8 idx, const u32 *vars, const bool *var_valid, u8 vcnt,
		    int depth, u32 *out)
{
	u32 total = 0;
	int hops = 0;

	if (depth > NVBIOS_VFE_MAX_DEPTH || idx == 0xff || idx >= ecnt)
		return -EINVAL;

	while (idx != 0xff) {
		u32 e, omin, omax, p0, p1, p2, r;
		u8 typ, vidx, nxt;
		int ret;

		if (idx >= ecnt || hops++ >= NVBIOS_VFE_MAX_HOPS)
			return -EINVAL;

		e    = ebase + (u32)idx * esz;
		typ  = nvbios_rd08(bios, e + 0x00);
		vidx = nvbios_rd08(bios, e + 0x01);
		nxt  = nvbios_rd08(bios, e + 0x02);
		omin = nvbios_rd32(bios, e + 0x03);
		omax = nvbios_rd32(bios, e + 0x07);
		p0   = nvbios_rd32(bios, e + 0x0b);
		p1   = nvbios_rd32(bios, e + 0x0f);
		p2   = nvbios_rd32(bios, e + 0x13);

		if (!nvbios_f32_is_finite(omin) ||
		    !nvbios_f32_is_finite(omax) ||
		    nvbios_f32_cmp(omin, omax) > 0)
			return -EINVAL;

		if (typ == NVBIOS_VFE_EQU_QUAD) {
			u32 x, x2;

			if (vidx >= vcnt || !var_valid[vidx])
				return -EINVAL;
			if (!nvbios_f32_is_finite(p0) ||
			    !nvbios_f32_is_finite(p1) ||
			    !nvbios_f32_is_finite(p2))
				return -EINVAL;

			x = vars[vidx];
			x2 = nvbios_f32_mul(x, x);
			r = nvbios_f32_add(nvbios_f32_add(p0, nvbios_f32_mul(p1, x)),
					   nvbios_f32_mul(p2, x2));
		} else if (typ == NVBIOS_VFE_EQU_MINMAX) {
			u8 e0 = p0 & 0xff;
			u8 e1 = (p0 >> 8) & 0xff;
			bool is_max = !!(p0 & BIT(16));
			u32 r0, r1;

			ret = nvbios_vfe_eval_equ(bios, ebase, esz, ecnt, e0,
						  vars, var_valid, vcnt,
						  depth + 1, &r0);
			if (ret)
				return ret;

			ret = nvbios_vfe_eval_equ(bios, ebase, esz, ecnt, e1,
						  vars, var_valid, vcnt,
						  depth + 1, &r1);
			if (ret)
				return ret;

			r = is_max ? (nvbios_f32_cmp(r0, r1) >= 0 ? r0 : r1)
				   : (nvbios_f32_cmp(r0, r1) <= 0 ? r0 : r1);
		} else if (typ == NVBIOS_VFE_EQU_COMPARE) {
			u8 et = p1 & 0xff;
			u8 ef = (p1 >> 8) & 0xff;
			u8 op = (p1 >> 16) & 0x7f;
			int cmp;
			bool cond;

			if (vidx >= vcnt || !var_valid[vidx] || op > 2 ||
			    !nvbios_f32_is_finite(p0))
				return -EINVAL;

			cmp = nvbios_f32_cmp(vars[vidx], p0);
			cond = (op == 0) ? (cmp == 0)
			     : (op == 1 ? (cmp >= 0) : (cmp > 0));

			ret = nvbios_vfe_eval_equ(bios, ebase, esz, ecnt,
						  cond ? et : ef, vars,
						  var_valid, vcnt, depth + 1,
						  &r);
			if (ret)
				return ret;
		} else {
			return -EINVAL;
		}

		if (!nvbios_f32_is_finite(r))
			return -EINVAL;

		if (nvbios_f32_cmp(r, omin) < 0)
			r = omin;
		if (nvbios_f32_cmp(r, omax) > 0)
			r = omax;

		total = nvbios_f32_add(total, r);
		if (!nvbios_f32_is_finite(total))
			return -EINVAL;

		idx = nxt;
	}

	*out = total;
	return 0;
}

static int
nvbios_clk_prog_gpc_vfe(struct nvkm_bios *bios, u8 *vfe_idx, u16 *fmax_mhz)
{
	struct bit_entry bit_C;
	u32 dom_tbl, prog_tbl, dom_e, prog_e;
	u8 ver, hsz, esz, ecnt, ssz, scnt, vfsz, vfcnt;
	u8 prog_last;
	u32 stride;

	if (bit_entry(bios, 'C', &bit_C) || bit_C.version != 2 ||
	    bit_C.length < 0x10)
		return -ENOENT;

	dom_tbl  = nvbios_rd32(bios, bit_C.offset + 0x08);
	prog_tbl = nvbios_rd32(bios, bit_C.offset + 0x0c);
	if (!dom_tbl || !prog_tbl)
		return -ENOENT;

	ver  = nvbios_rd08(bios, dom_tbl + 0x00);
	hsz  = nvbios_rd08(bios, dom_tbl + 0x01);
	esz  = nvbios_rd08(bios, dom_tbl + 0x02);
	ecnt = nvbios_rd08(bios, dom_tbl + 0x03);
	if (ver != 0x10 || esz < 0x09 || !ecnt)
		return -EINVAL;

	/* Domain entry 0 is gpc2clk on Pascal Clock Domain Table 1.0. */
	dom_e = dom_tbl + hsz;
	prog_last = nvbios_rd08(bios, dom_e + 0x02);

	ver   = nvbios_rd08(bios, prog_tbl + 0x00);
	hsz   = nvbios_rd08(bios, prog_tbl + 0x01);
	esz   = nvbios_rd08(bios, prog_tbl + 0x02);
	ecnt  = nvbios_rd08(bios, prog_tbl + 0x03);
	ssz   = nvbios_rd08(bios, prog_tbl + 0x04);
	scnt  = nvbios_rd08(bios, prog_tbl + 0x05);
	vfsz  = nvbios_rd08(bios, prog_tbl + 0x06);
	vfcnt = nvbios_rd08(bios, prog_tbl + 0x07);
	if (ver != 0x10 || prog_last >= ecnt || esz < 0x03 || !vfcnt || vfsz < 0x01)
		return -EINVAL;

	stride = (u32)esz + (u32)ssz * scnt + (u32)vfsz * vfcnt;
	prog_e = prog_tbl + hsz + (u32)prog_last * stride;
	*fmax_mhz = nvbios_rd16(bios, prog_e + 0x01);
	*vfe_idx  = nvbios_rd08(bios, prog_e + esz + (u32)ssz * scnt);
	if (*vfe_idx == 0xff)
		return -ENOENT;

	return 0;
}

static bool
nvbios_vfe_clamp_var(u32 rmin, u32 rmax, u32 *val)
{
	if (!nvbios_f32_is_finite(*val) ||
	    !nvbios_f32_is_finite(rmin) ||
	    !nvbios_f32_is_finite(rmax) ||
	    nvbios_f32_cmp(rmin, rmax) > 0)
		return false;

	if (nvbios_f32_cmp(*val, rmin) < 0)
		*val = rmin;
	if (nvbios_f32_cmp(*val, rmax) > 0)
		*val = rmax;
	return true;
}

static int
nvbios_vfe_eval_idx(struct nvkm_bios *bios, u8 vfe_idx, u32 uv, s32 temp_c,
		    u32 *out_f32)
{
	struct bit_entry bit_P;
	u32 vfe, vbase, ebase;
	u32 vars[NVBIOS_VFE_MAX_VARS] = {};
	bool var_valid[NVBIOS_VFE_MAX_VARS] = {};
	u8 ver, hsz, vsz, vcnt, esz, ecnt, i;

	if (vfe_idx == 0xff)
		return -ENOENT;

	if (bit_entry(bios, 'P', &bit_P) || bit_P.version != 2 ||
	    bit_P.length < 0x24)
		return -ENOENT;

	vfe = nvbios_rd32(bios, bit_P.offset + 0x20);
	if (!vfe)
		return -ENOENT;

	ver  = nvbios_rd08(bios, vfe + 0x00);
	hsz  = nvbios_rd08(bios, vfe + 0x01);
	vsz  = nvbios_rd08(bios, vfe + 0x02);
	vcnt = nvbios_rd08(bios, vfe + 0x03);
	esz  = nvbios_rd08(bios, vfe + 0x04);
	ecnt = nvbios_rd08(bios, vfe + 0x05);
	if (ver != 0x30 || vsz < 0x11 || esz < 0x17 || vfe_idx >= ecnt)
		return -EINVAL;

	vbase = vfe + hsz;
	ebase = vbase + (u32)vcnt * vsz;
	if (vcnt > NVBIOS_VFE_MAX_VARS)
		vcnt = NVBIOS_VFE_MAX_VARS;

	/*
	 * Populate single variables first. Keep the worst-bin lower bound
	 * unless the PMU supplied a validated speed bin for this variable.
	 * Clamp each variable to its VBIOS [out_range_min, out_range_max]
	 * so out-of-range inputs (such as NAFLL LUT voltages above the VFE
	 * rail max) stay on the calibrated domain instead of extrapolating.
	 */
	for (i = 0; i < vcnt; i++) {
		u32 v = vbase + (u32)i * vsz;
		u8 typ = nvbios_rd08(bios, v + 0x00);
		u32 rmin = nvbios_rd32(bios, v + 0x01);
		u32 rmax = nvbios_rd32(bios, v + 0x05);

		switch (typ) {
		case NVBIOS_VFE_VAR_VOLT:
			vars[i] = nvbios_f32_from_s64(uv);
			var_valid[i] = nvbios_vfe_clamp_var(rmin, rmax,
							    &vars[i]);
			break;
		case NVBIOS_VFE_VAR_TEMP:
			vars[i] = nvbios_f32_from_s64(temp_c);
			var_valid[i] = nvbios_vfe_clamp_var(rmin, rmax,
							    &vars[i]);
			break;
		case NVBIOS_VFE_VAR_FUSE:
			if (bios->vfe_fuse_mask & BIT(i)) {
				vars[i] = bios->vfe_fuse_f32[i];
				var_valid[i] = true;
			} else if (!(rmin & BIT(31)) &&
				   ((rmin >> 23) & 0xff) < 0xfe) {
				/* Conservative worst-bin lower bound. */
				vars[i] = rmin;
				var_valid[i] = nvbios_vfe_clamp_var(rmin, rmax,
								    &vars[i]);
			}
			break;
		default:
			break;
		}
	}

	/* Populate derived product/sum variables in a second pass. */
	for (i = 0; i < vcnt; i++) {
		u32 v = vbase + (u32)i * vsz;
		u8 typ = nvbios_rd08(bios, v + 0x00);
		u32 rmin = nvbios_rd32(bios, v + 0x01);
		u32 rmax = nvbios_rd32(bios, v + 0x05);
		u32 p0 = nvbios_rd32(bios, v + 0x09);
		u8 i0 = p0 & 0xff;
		u8 i1 = (p0 >> 8) & 0xff;

		if (typ != NVBIOS_VFE_VAR_PROD && typ != NVBIOS_VFE_VAR_SUM)
			continue;
		if (i0 >= vcnt || i1 >= vcnt ||
		    !var_valid[i0] || !var_valid[i1])
			continue;

		if (typ == NVBIOS_VFE_VAR_PROD)
			vars[i] = nvbios_f32_mul(vars[i0], vars[i1]);
		else
			vars[i] = nvbios_f32_add(vars[i0], vars[i1]);
		var_valid[i] = nvbios_vfe_clamp_var(rmin, rmax, &vars[i]);
	}

	return nvbios_vfe_eval_equ(bios, ebase, esz, ecnt, vfe_idx,
				   vars, var_valid, vcnt, 0, out_f32);
}

static bool
nvbios_vfe_range_ok(struct nvkm_bios *bios, u32 offset, u32 len)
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

/*
 * Parse the optional VBIOS BIT 'P' v2 (+0x98) factory clock frequency offset
 * table for GPC2CLK (clock domain index 0). Factory-overclocked Pascal boards
 * store their validated V/F curve delta here in kHz (type 1 = static kHz).
 */
static s32
nvbios_vfe_gpc_factory_delta_khz(struct nvkm_bios *bios)
{
	struct bit_entry bit_P;
	u32 tbl;
	u8 ver, hsz, dom_esz, dom_cnt, typ;
	s32 delta_khz;

	if (!bios || bit_entry(bios, 'P', &bit_P) || bit_P.version != 2 ||
	    bit_P.length < 0x9c ||
	    !nvbios_vfe_range_ok(bios, bit_P.offset + 0x98, 4))
		return 0;

	tbl = nvbios_rd32(bios, bit_P.offset + 0x98);
	if (!tbl || !nvbios_vfe_range_ok(bios, tbl, 0x06))
		return 0;

	ver = nvbios_rd08(bios, tbl + 0x00);
	hsz = nvbios_rd08(bios, tbl + 0x01);
	dom_esz = nvbios_rd08(bios, tbl + 0x02);
	dom_cnt = nvbios_rd08(bios, tbl + 0x03);
	if (ver != 0x10 || hsz < 0x06 || dom_esz < 0x05 || !dom_cnt ||
	    !nvbios_vfe_range_ok(bios, tbl, (u32)hsz + dom_esz))
		return 0;

	typ = nvbios_rd08(bios, tbl + hsz + 0x00);
	if (typ != 0x01)
		return 0;

	delta_khz = (s32)nvbios_rd32(bios, tbl + hsz + 0x01);
	if (delta_khz < -500000 || delta_khz > 500000)
		return 0;

	return delta_khz;
}

int
nvbios_vfe_gpc_max_khz(struct nvkm_bios *bios, u32 uv, s32 temp_c,
		       u32 *gpc2_khz)
{
	u32 f2_f32;
	u8 vfe_idx;
	u16 fmax_mhz = 0;
	s32 mhz2, delta_khz;
	s64 khz;
	int ret;

	ret = nvbios_clk_prog_gpc_vfe(bios, &vfe_idx, &fmax_mhz);
	if (ret)
		return ret;

	ret = nvbios_vfe_eval_idx(bios, vfe_idx, uv, temp_c, &f2_f32);
	if (ret)
		return ret;

	mhz2 = nvbios_f32_to_s32(f2_f32);
	if (mhz2 <= 0 || (u32)mhz2 > S32_MAX / 1000U)
		return -EINVAL;

	/* Convert to kHz before integer truncation (0x447a0000 = 1000.0f). */
	khz = nvbios_f32_to_s32(nvbios_f32_mul(f2_f32, 0x447a0000U));
	if (khz <= 0)
		return -EINVAL;

	if (fmax_mhz && khz > (s64)fmax_mhz * 1000LL)
		khz = (s64)fmax_mhz * 1000LL;

	delta_khz = nvbios_vfe_gpc_factory_delta_khz(bios);
	khz += delta_khz;
	if (khz <= 0 || khz > U32_MAX)
		return -EINVAL;

	*gpc2_khz = (u32)khz;
	return 0;
}

/* Resolve a VFIELD id to the single 32-bit register segment it names. */
static int
nvbios_vfield_reg(struct nvkm_bios *bios, u8 id, struct nvbios_vfield *vf)
{
	struct bit_entry bit_V;
	u32 ftbl, rtbl, r;
	u8 fesz, fcnt, resz, rcnt, idx, i;
	u16 desc;

	if (bit_entry(bios, 'V', &bit_V) || bit_V.version != 1 ||
	    bit_V.length < 0x04)
		return -ENOENT;

	ftbl = nvbios_rd16(bios, bit_V.offset + 0x00);
	rtbl = nvbios_rd16(bios, bit_V.offset + 0x02);
	if (!ftbl || !rtbl || bios->size < 3 ||
	    ftbl > bios->size - 3 || rtbl > bios->size - 3)
		return -ENOENT;

	fesz = nvbios_rd08(bios, ftbl + 0x01);
	fcnt = nvbios_rd08(bios, ftbl + 0x02);
	resz = nvbios_rd08(bios, rtbl + 0x01);
	rcnt = nvbios_rd08(bios, rtbl + 0x02);
	if (nvbios_rd08(bios, ftbl) != 0x10 || fesz < 0x03 ||
	    nvbios_rd08(bios, rtbl) != 0x10 || resz < 0x05 ||
	    (u32)fcnt * fesz > bios->size - ftbl - 3 ||
	    (u32)rcnt * resz > bios->size - rtbl - 3)
		return -EINVAL;

	vf->addr = 0;
	for (i = 0; i < fcnt; i++) {
		u32 f = ftbl + 0x03 + (u32)i * fesz;

		if (nvbios_rd08(bios, f) != id)
			continue;
		/* Our PMU request can encode only one segment. */
		if (vf->addr)
			return -EOPNOTSUPP;

		desc = nvbios_rd16(bios, f + 0x01);
		idx = (desc >> 10) & 0xf;
		vf->id = id;
		vf->lo = desc & 0x1f;
		vf->hi = (desc >> 5) & 0x1f;
		if (idx >= rcnt || vf->lo > vf->hi)
			return -EINVAL;

		r = rtbl + 0x03 + (u32)idx * resz;
		/* Direct (1) 32-bit (2) register. */
		if ((nvbios_rd08(bios, r) >> 5) != 1 ||
		    ((nvbios_rd08(bios, r) >> 3) & 0x3) != 2)
			return -EINVAL;
		vf->addr = nvbios_rd32(bios, r + 0x01);
		if (!vf->addr || (vf->addr & 3))
			return -EINVAL;
	}

	return vf->addr ? 0 : -ENOENT;
}

/*
 * Describe VFE variable @var_idx if it is a fuse with a usable range.
 * -ENOENT: past the last variable.  -ENODATA: not such a variable.
 */
int
nvbios_vfe_fuse_parse(struct nvkm_bios *bios, u8 var_idx,
		      struct nvbios_vfe_fuse *fuse)
{
	struct bit_entry bit_P;
	u32 vfe, v, p0;
	u8 hsz, vsz, vcnt;
	int ret;

	memset(fuse, 0, sizeof(*fuse));

	if (bit_entry(bios, 'P', &bit_P) || bit_P.version != 2 ||
	    bit_P.length < 0x24)
		return -ENOENT;

	vfe = nvbios_rd32(bios, bit_P.offset + 0x20);
	if (!vfe || bios->size < 4 || vfe > bios->size - 4 ||
	    nvbios_rd08(bios, vfe) != 0x30)
		return -ENOENT;

	hsz  = nvbios_rd08(bios, vfe + 0x01);
	vsz  = nvbios_rd08(bios, vfe + 0x02);
	vcnt = nvbios_rd08(bios, vfe + 0x03);
	if (hsz < 4 || vsz < 0x11 || hsz + (u32)vcnt * vsz > bios->size - vfe ||
	    var_idx >= min_t(u8, vcnt, NVBIOS_VFE_MAX_VARS))
		return -ENOENT;

	v = vfe + hsz + (u32)var_idx * vsz;
	fuse->rmin = nvbios_rd32(bios, v + 0x01);
	fuse->rmax = nvbios_rd32(bios, v + 0x05);
	if (nvbios_rd08(bios, v) != NVBIOS_VFE_VAR_FUSE ||
	    !nvbios_f32_is_finite(fuse->rmin) ||
	    !nvbios_f32_is_finite(fuse->rmax) ||
	    nvbios_f32_cmp(fuse->rmin, 0) <= 0 ||
	    nvbios_f32_cmp(fuse->rmin, fuse->rmax) > 0)
		return -ENODATA;

	p0 = nvbios_rd32(bios, v + 0x09);
	if ((p0 & 0xff) == ((p0 >> 8) & 0xff))
		return -ENODATA;
	fuse->expected_ver = (p0 >> 16) & 0xff;
	fuse->use_default = !!(p0 & BIT(24));
	fuse->is_signed = !!(p0 & BIT(25));
	fuse->def = nvbios_rd32(bios, v + 0x0d);
	fuse->scale = 0x1000;
	if (vsz >= 0x19) {
		fuse->scale = nvbios_rd32(bios, v + 0x11);
		fuse->offset = (s32)nvbios_rd32(bios, v + 0x15);
	}

	ret = nvbios_vfield_reg(bios, p0 & 0xff, &fuse->val);
	if (!ret)
		ret = nvbios_vfield_reg(bios, (p0 >> 8) & 0xff, &fuse->ver);
	return ret ? -ENODATA : 0;
}

/* Is @val inside the V/F table's own range for this fuse? */
bool
nvbios_vfe_fuse_valid(const struct nvbios_vfe_fuse *fuse, s32 val)
{
	int bits;
	u32 f;

	/* Binary32 has 24 significant bits. Rounding even one low bit can
	 * turn an out-of-range reading into a valid endpoint.
	 */
	if (val <= 0)
		return false;
	bits = fls64(val);
	if (bits > 24 && (val & (BIT(bits - 24) - 1)))
		return false;

	f = nvbios_f32_from_s64(val);

	return nvbios_f32_cmp(f, fuse->rmin) >= 0 &&
	       nvbios_f32_cmp(f, fuse->rmax) <= 0;
}

int
nvbios_vfe_set_fuse_val(struct nvkm_bios *bios, u8 var_idx, s32 val)
{
	struct nvbios_vfe_fuse fuse;
	struct bit_entry bit_P;
	u32 vfe, v;
	u8 ver, hsz, vsz, vcnt;

	if (!bios || var_idx >= NVBIOS_VFE_MAX_VARS)
		return -EINVAL;

	if (bit_entry(bios, 'P', &bit_P) || bit_P.version != 2 ||
	    bit_P.length < 0x24)
		return -ENOENT;

	vfe = nvbios_rd32(bios, bit_P.offset + 0x20);
	if (!vfe || bios->size < 4 || vfe > bios->size - 4)
		return -ENOENT;

	ver  = nvbios_rd08(bios, vfe + 0x00);
	hsz  = nvbios_rd08(bios, vfe + 0x01);
	vsz  = nvbios_rd08(bios, vfe + 0x02);
	vcnt = nvbios_rd08(bios, vfe + 0x03);
	if (ver != 0x30 || hsz < 4 || vsz < 0x11 || var_idx >= vcnt ||
	    hsz + (u32)vcnt * vsz > bios->size - vfe)
		return -EINVAL;

	v = vfe + hsz + (u32)var_idx * vsz;
	if (nvbios_rd08(bios, v + 0x00) != NVBIOS_VFE_VAR_FUSE)
		return -EINVAL;

	fuse.rmin = nvbios_rd32(bios, v + 0x01);
	fuse.rmax = nvbios_rd32(bios, v + 0x05);
	if (!nvbios_f32_is_finite(fuse.rmin) || !nvbios_f32_is_finite(fuse.rmax) ||
	    nvbios_f32_cmp(fuse.rmin, fuse.rmax) > 0)
		return -EINVAL;
	if (!nvbios_vfe_fuse_valid(&fuse, val))
		return -ERANGE;

	bios->vfe_fuse_f32[var_idx] = nvbios_f32_from_s64(val);
	bios->vfe_fuse_mask |= BIT(var_idx);
	return 0;
}

void
nvbios_vfe_clear_fuse_vals(struct nvkm_bios *bios)
{
	if (bios)
		bios->vfe_fuse_mask = 0;
}

/*
 * Lowest temperature of the VFE temperature variable's valid input range:
 * the coolest point at which the VBIOS V/F curve is defined.
 */
int
nvbios_vfe_temp_min_c(struct nvkm_bios *bios, s32 *temp_c)
{
	struct bit_entry bit_P;
	u32 vfe, vbase;
	u8 ver, hsz, vsz, vcnt, i;

	if (bit_entry(bios, 'P', &bit_P) || bit_P.version != 2 ||
	    bit_P.length < 0x24)
		return -ENOENT;

	vfe = nvbios_rd32(bios, bit_P.offset + 0x20);
	if (!vfe)
		return -ENOENT;

	ver  = nvbios_rd08(bios, vfe + 0x00);
	hsz  = nvbios_rd08(bios, vfe + 0x01);
	vsz  = nvbios_rd08(bios, vfe + 0x02);
	vcnt = nvbios_rd08(bios, vfe + 0x03);
	if (ver != 0x30 || vsz < 0x11)
		return -EINVAL;

	vbase = vfe + hsz;
	for (i = 0; i < vcnt; i++) {
		u32 v = vbase + (u32)i * vsz;
		u32 rmin = nvbios_rd32(bios, v + 0x01);

		if (nvbios_rd08(bios, v + 0x00) != NVBIOS_VFE_VAR_TEMP)
			continue;
		if (!nvbios_f32_is_finite(rmin))
			return -ERANGE;
		*temp_c = nvbios_f32_to_s32(rmin);
		return 0;
	}

	return -ENOENT;
}

int
nvbios_vfe_rel_max_uv(struct nvkm_bios *bios, u8 rel_idx, s32 temp_c,
		      u32 *rel_uv)
{
	u32 uv_f32;
	s32 uv;
	int ret;

	ret = nvbios_vfe_eval_idx(bios, rel_idx, 0, temp_c, &uv_f32);
	if (ret)
		return ret;

	uv = nvbios_f32_to_s32(uv_f32);
	if (uv <= 0)
		return -EINVAL;

	*rel_uv = (u32)uv;
	return 0;
}

int
nvbios_vfe_gpc_min_uv(struct nvkm_bios *bios, u32 gpc2_khz, s32 temp_c,
		      u32 min_uv, u32 max_uv, u32 *req_uv)
{
	u32 f_khz = 0, lo, hi;
	int ret;

	if (!gpc2_khz || !min_uv || min_uv > max_uv)
		return -EINVAL;

	ret = nvbios_vfe_gpc_max_khz(bios, max_uv, temp_c, &f_khz);
	if (ret)
		return ret;
	if (f_khz < gpc2_khz)
		return -ERANGE;

	ret = nvbios_vfe_gpc_max_khz(bios, min_uv, temp_c, &f_khz);
	if (ret)
		return ret;
	if (f_khz >= gpc2_khz) {
		*req_uv = min_uv;
		return 0;
	}

	/*
	 * Binary search [min_uv, max_uv] to 1 uV resolution so the returned
	 * voltage never overshoots a regulator step boundary (e.g. 6.25 mV or
	 * 25 mV PWM steps) while still guaranteeing nvbios_vfe_gpc_max_khz().
	 */
	lo = min_uv;
	hi = max_uv;
	while (hi - lo > 1U) {
		u32 mid = lo + (hi - lo) / 2U;

		ret = nvbios_vfe_gpc_max_khz(bios, mid, temp_c, &f_khz);
		if (ret)
			return ret;
		if (f_khz >= gpc2_khz)
			hi = mid;
		else
			lo = mid;
	}

	*req_uv = hi;
	return 0;
}
