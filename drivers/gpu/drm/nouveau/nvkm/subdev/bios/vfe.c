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
		mag = (u64)(-v);
	} else {
		mag = (u64)v;
	}

	msb = fls64(mag) - 1;
	exp = (u32)(msb + 127);

	if (msb <= 23) {
		mant = (u32)(mag << (23 - msb)) & 0x7fffffU;
	} else {
		int sh = msb - 23;
		u64 r = (mag >> sh) + ((mag >> (sh - 1)) & 1ULL);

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
		prod = (prod + BIT_ULL(23)) >> 24;
		exp++;
	} else {
		prod = (prod + BIT_ULL(22)) >> 23;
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
	u64 fa, fb, res;
	int diff, er;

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

	fa = (u64)ma << 3;
	fb = ((u64)mb << 3) >> diff;
	er = ea;

	if (sa == sb) {
		res = fa + fb;
		if (res & BIT_ULL(27)) {
			res = (res + 1ULL) >> 1;
			er++;
		}
	} else {
		res = fa - fb;
		if (!res)
			return 0;
		while (!(res & BIT_ULL(26)) && er > 0) {
			res <<= 1;
			er--;
		}
	}

	res = (res + 4ULL) >> 3;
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
	 * Populate single variables first; use conservative worst-bin
	 * out_range_min for fused silicon speedo so we never exceed
	 * the card's guaranteed safe V/F curve.
	 */
	for (i = 0; i < vcnt; i++) {
		u32 v = vbase + (u32)i * vsz;
		u8 typ = nvbios_rd08(bios, v + 0x00);
		u32 rmin = nvbios_rd32(bios, v + 0x01);

		switch (typ) {
		case NVBIOS_VFE_VAR_VOLT:
			vars[i] = nvbios_f32_from_s64(uv);
			var_valid[i] = true;
			break;
		case NVBIOS_VFE_VAR_TEMP:
			vars[i] = nvbios_f32_from_s64(temp_c);
			var_valid[i] = true;
			break;
		case NVBIOS_VFE_VAR_FUSE:
			/* Only use finite positive lower bound (e.g. speedo). */
			if (!(rmin & BIT(31)) && ((rmin >> 23) & 0xff) < 0xfe) {
				vars[i] = rmin;
				var_valid[i] = true;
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
		var_valid[i] = nvbios_f32_is_finite(vars[i]);
	}

	return nvbios_vfe_eval_equ(bios, ebase, esz, ecnt, vfe_idx,
				   vars, var_valid, vcnt, 0, out_f32);
}

int
nvbios_vfe_gpc_max_khz(struct nvkm_bios *bios, u32 uv, s32 temp_c,
		       u32 *gpc2_khz)
{
	u32 f2_f32;
	u8 vfe_idx;
	u16 fmax_mhz = 0;
	s32 mhz2;
	int ret;

	ret = nvbios_clk_prog_gpc_vfe(bios, &vfe_idx, &fmax_mhz);
	if (ret)
		return ret;

	ret = nvbios_vfe_eval_idx(bios, vfe_idx, uv, temp_c, &f2_f32);
	if (ret)
		return ret;

	mhz2 = nvbios_f32_to_s32(f2_f32);
	if (mhz2 <= 0 || (u32)mhz2 > U32_MAX / 1000U)
		return -EINVAL;

	if (fmax_mhz && mhz2 > fmax_mhz)
		mhz2 = fmax_mhz;

	*gpc2_khz = (u32)mhz2 * 1000U;
	return 0;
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
	 * Binary search [min_uv, max_uv] to 6.25 mV resolution so the
	 * returned voltage is guaranteed to satisfy nvbios_vfe_gpc_max_khz().
	 */
	lo = min_uv;
	hi = max_uv;
	while (hi - lo > 6250U) {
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
