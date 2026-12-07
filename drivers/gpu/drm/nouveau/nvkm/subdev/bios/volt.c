/*
 * Copyright 2012 Nouveau Community
 *
 * Permission is hereby granted, free of charge, to any person obtaining a
 * copy of this software and associated documentation files (the "Software"),
 * to deal in the Software without restriction, including without limitation
 * the rights to use, copy, modify, merge, publish, distribute, sublicense,
 * and/or sell copies of the Software, and to permit persons to whom the
 * Software is furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.  IN NO EVENT SHALL
 * THE COPYRIGHT HOLDER(S) OR AUTHOR(S) BE LIABLE FOR ANY CLAIM, DAMAGES OR
 * OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE,
 * ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR
 * OTHER DEALINGS IN THE SOFTWARE.
 *
 * Authors: Martin Peres
 */
#include <subdev/bios.h>
#include <subdev/bios/bit.h>
#include <subdev/bios/volt.h>

u32
nvbios_volt_table(struct nvkm_bios *bios, u8 *ver, u8 *hdr, u8 *cnt, u8 *len)
{
	struct bit_entry bit_P;
	u32 volt = 0;

	if (!bit_entry(bios, 'P', &bit_P)) {
		if (bit_P.version == 2)
			volt = nvbios_rd32(bios, bit_P.offset + 0x0c);
		else
		if (bit_P.version == 1)
			volt = nvbios_rd32(bios, bit_P.offset + 0x10);

		if (volt) {
			*ver = nvbios_rd08(bios, volt + 0);
			switch (*ver) {
			case 0x12:
				*hdr = 5;
				*cnt = nvbios_rd08(bios, volt + 2);
				*len = nvbios_rd08(bios, volt + 1);
				return volt;
			case 0x20:
				*hdr = nvbios_rd08(bios, volt + 1);
				*cnt = nvbios_rd08(bios, volt + 2);
				*len = nvbios_rd08(bios, volt + 3);
				return volt;
			case 0x30:
			case 0x40:
			case 0x50:
				*hdr = nvbios_rd08(bios, volt + 1);
				*cnt = nvbios_rd08(bios, volt + 3);
				*len = nvbios_rd08(bios, volt + 2);
				return volt;
			}
		}
	}

	return 0;
}

u32
nvbios_volt_parse(struct nvkm_bios *bios, u8 *ver, u8 *hdr, u8 *cnt, u8 *len,
		  struct nvbios_volt *info)
{
	u32 volt = nvbios_volt_table(bios, ver, hdr, cnt, len);
	memset(info, 0x00, sizeof(*info));
	switch (!!volt * *ver) {
	case 0x12:
		info->type    = NVBIOS_VOLT_GPIO;
		info->vidmask = nvbios_rd08(bios, volt + 0x04);
		info->ranged  = false;
		break;
	case 0x20:
		info->type    = NVBIOS_VOLT_GPIO;
		info->vidmask = nvbios_rd08(bios, volt + 0x05);
		info->ranged  = false;
		break;
	case 0x30:
		info->type    = NVBIOS_VOLT_GPIO;
		info->vidmask = nvbios_rd08(bios, volt + 0x04);
		info->ranged  = false;
		break;
	case 0x40:
		info->type    = NVBIOS_VOLT_GPIO;
		info->base    = nvbios_rd32(bios, volt + 0x04);
		info->step    = nvbios_rd16(bios, volt + 0x08);
		info->vidmask = nvbios_rd08(bios, volt + 0x0b);
		info->ranged  = true; /* XXX: find the flag byte */
		info->min     = min(info->base,
				    info->base + info->step * info->vidmask);
		info->max     = nvbios_rd32(bios, volt + 0x0e);
		if (!info->max)
			info->max = max(info->base, info->base + info->step * info->vidmask);
		break;
	case 0x50:
		info->min     = nvbios_rd32(bios, volt + 0x0a);
		info->max     = nvbios_rd32(bios, volt + 0x0e);
		info->base    = nvbios_rd32(bios, volt + 0x12) & 0x00ffffff;

		/* offset 4 seems to be a flag byte */
		if (nvbios_rd32(bios, volt + 0x4) & 1) {
			info->type      = NVBIOS_VOLT_PWM;
			info->pwm_freq  = nvbios_rd32(bios, volt + 0x5) / 1000;
			info->pwm_range = nvbios_rd32(bios, volt + 0x16);
		} else {
			info->type    = NVBIOS_VOLT_GPIO;
			info->vidmask = nvbios_rd08(bios, volt + 0x06);
			info->step    = nvbios_rd16(bios, volt + 0x16);
			info->ranged  =
				!!(nvbios_rd08(bios, volt + 0x4) & 0x2);
		}
		break;
	}
	return volt;
}

u32
nvbios_volt_entry(struct nvkm_bios *bios, int idx, u8 *ver, u8 *len)
{
	u8  hdr, cnt;
	u32 volt = nvbios_volt_table(bios, ver, &hdr, &cnt, len);
	if (volt && idx < cnt) {
		volt = volt + hdr + (idx * *len);
		return volt;
	}
	return 0;
}

u32
nvbios_volt_entry_parse(struct nvkm_bios *bios, int idx, u8 *ver, u8 *len,
			struct nvbios_volt_entry *info)
{
	u32 volt = nvbios_volt_entry(bios, idx, ver, len);
	memset(info, 0x00, sizeof(*info));
	switch (!!volt * *ver) {
	case 0x12:
	case 0x20:
		info->voltage = nvbios_rd08(bios, volt + 0x00) * 10000;
		info->vid     = nvbios_rd08(bios, volt + 0x01);
		break;
	case 0x30:
		info->voltage = nvbios_rd08(bios, volt + 0x00) * 10000;
		info->vid     = nvbios_rd08(bios, volt + 0x01) >> 2;
		break;
	case 0x40:
		break;
	case 0x50:
		info->voltage = nvbios_rd32(bios, volt) & 0x001fffff;
		info->vid     = (nvbios_rd32(bios, volt) >> 23) & 0xff;
		break;
	}
	return volt;
}

static u32
nvbios_f32_to_u32(u32 bits)
{
	int exp = ((bits >> 23) & 0xff) - 127;
	u32 mant = bits & 0x7fffff;
	u32 val;

	if ((bits & BIT(31)) || exp < 0 || exp > 31)
		return 0;

	val = BIT(23) | mant;
	if (exp >= 23)
		return val << (exp - 23);
	return val >> (23 - exp);
}

static bool
nvbios_vfe_3x_equ_bounds(struct nvkm_bios *bios, u8 equ_idx,
			 u32 *out_min, u32 *out_max)
{
	struct bit_entry bit_P;
	u32 vfe, ebase, entry;
	u8 ver, hdr, vsz, vcnt, esz, ecnt;

	if (equ_idx == 0xff)
		return false;

	if (bit_entry(bios, 'P', &bit_P) || bit_P.version != 2 ||
	    bit_P.length < 0x24)
		return false;

	vfe = nvbios_rd32(bios, bit_P.offset + 0x20);
	if (!vfe)
		return false;

	ver = nvbios_rd08(bios, vfe + 0x00);
	if (ver != 0x30)
		return false;

	hdr  = nvbios_rd08(bios, vfe + 0x01);
	vsz  = nvbios_rd08(bios, vfe + 0x02);
	vcnt = nvbios_rd08(bios, vfe + 0x03);
	esz  = nvbios_rd08(bios, vfe + 0x04);
	ecnt = nvbios_rd08(bios, vfe + 0x05);
	if (equ_idx >= ecnt || esz < 0x0b)
		return false;

	ebase = vfe + hdr + (u32)vcnt * vsz;
	entry = ebase + (u32)equ_idx * esz;
	*out_min = nvbios_f32_to_u32(nvbios_rd32(bios, entry + 0x03));
	*out_max = nvbios_f32_to_u32(nvbios_rd32(bios, entry + 0x07));
	if (!*out_max || (*out_min && *out_min > *out_max)) {
		*out_min = 0;
		*out_max = 0;
		return false;
	}
	return true;
}

int
nvbios_volt_psv_parse(struct nvkm_bios *bios, struct nvbios_volt_psv *info)
{
	struct bit_entry bit_P;
	u32 rail_tbl, dev_tbl;
	u8 ver, hdr, esz, ecnt, i;
	u8 rel_idx = 0xff, vmin_idx = 0xff;
	bool found = false;

	memset(info, 0x00, sizeof(*info));
	info->rel_vfe_idx = 0xff;

	if (bit_entry(bios, 'P', &bit_P) || bit_P.version != 2 ||
	    bit_P.length < 0x70)
		return -ENOENT;

	dev_tbl = nvbios_rd32(bios, bit_P.offset + 0x6c);
	if (!dev_tbl)
		return -ENOENT;

	ver  = nvbios_rd08(bios, dev_tbl + 0x00);
	hdr  = nvbios_rd08(bios, dev_tbl + 0x01);
	esz  = nvbios_rd08(bios, dev_tbl + 0x02);
	ecnt = nvbios_rd08(bios, dev_tbl + 0x03);
	if (ver != 0x10 || esz < 0x18 || !ecnt)
		return -EINVAL;

	for (i = 0; i < ecnt; i++) {
		u32 e = dev_tbl + hdr + (u32)i * esz;
		u8 type = nvbios_rd08(bios, e + 0x00);
		u8 dom  = nvbios_rd08(bios, e + 0x01);
		u32 p0, p1, p2, p3, p4;

		/* Look for default-operation PSV PWM device on LOGIC rail (0). */
		if (type != 0x02 || dom != 0x00)
			continue;

		p0 = nvbios_rd32(bios, e + 0x04);
		p1 = nvbios_rd32(bios, e + 0x08);
		if (((p1 >> 24) & 0xff) != 0x00)
			continue;

		p2 = nvbios_rd32(bios, e + 0x0c);
		p3 = nvbios_rd32(bios, e + 0x10);
		p4 = nvbios_rd32(bios, e + 0x14);

		info->settle_us = nvbios_rd16(bios, e + 0x02);
		info->freq_hz   = p0 & 0x00ffffff;
		info->min_uv    = p1 & 0x00ffffff;
		info->max_uv    = p2 & 0x00ffffff;
		info->base_uv   = sign_extend32(p3 & 0x00ffffff, 23);
		info->scale_uv  = sign_extend32(p4 & 0x00ffffff, 23);
		found = true;
		break;
	}

	if (!found || !info->freq_hz || info->scale_uv <= 0)
		return -ENOENT;

	rail_tbl = nvbios_rd32(bios, bit_P.offset + 0x68);
	if (rail_tbl && nvbios_rd08(bios, rail_tbl + 0x00) == 0x10) {
		u8 rhdr  = nvbios_rd08(bios, rail_tbl + 0x01);
		u8 resz  = nvbios_rd08(bios, rail_tbl + 0x02);
		u8 recnt = nvbios_rd08(bios, rail_tbl + 0x03);

		if (recnt >= 1 && resz >= 0x07) {
			u32 re = rail_tbl + rhdr;

			info->boot_uv = nvbios_rd32(bios, re + 0x00);
			rel_idx = nvbios_rd08(bios, re + 0x04);
			if (resz >= 0x0a)
				vmin_idx = nvbios_rd08(bios, re + 0x09);
		}
	}

	info->rel_vfe_idx = rel_idx;
	nvbios_vfe_3x_equ_bounds(bios, rel_idx, &info->rel_min_uv,
				 &info->rel_max_uv);
	if (vmin_idx != 0xff) {
		u32 vmin_lo = 0, vmin_hi = 0;

		if (nvbios_vfe_3x_equ_bounds(bios, vmin_idx, &vmin_lo, &vmin_hi))
			info->vmin_uv = vmin_lo ? vmin_lo : vmin_hi;
	}

	return 0;
}
