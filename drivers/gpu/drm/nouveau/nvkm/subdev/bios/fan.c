/*
 * Copyright 2014 Martin Peres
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
#include <subdev/bios/fan.h>

static u32
nvbios_fan_table(struct nvkm_bios *bios, u8 *ver, u8 *hdr, u8 *cnt, u8 *len)
{
	struct bit_entry bit_P;
	u32 fan = 0;

	if (!bit_entry(bios, 'P', &bit_P)) {
		if (bit_P.version == 2 && bit_P.length >= 0x5c &&
		    (u32)bit_P.offset + 0x5c <= bios->size)
			fan = nvbios_rd32(bios, bit_P.offset + 0x58);

		if (fan && fan + 4 <= bios->size) {
			*ver = nvbios_rd08(bios, fan + 0);
			switch (*ver) {
			case 0x10:
				*hdr = nvbios_rd08(bios, fan + 1);
				*len = nvbios_rd08(bios, fan + 2);
				*cnt = nvbios_rd08(bios, fan + 3);
				return fan;
			default:
				break;
			}
		}
	}

	return 0;
}

static u32
nvbios_fan_entry(struct nvkm_bios *bios, int idx, u8 *ver, u8 *hdr,
		 u8 *cnt, u8 *len)
{
	u32 data = nvbios_fan_table(bios, ver, hdr, cnt, len);

	if (data && idx < *cnt) {
		u32 off = data + *hdr + (idx * (*len));

		if (*len >= 0x0f && off + *len <= bios->size)
			return off;
	}
	return 0;
}

u32
nvbios_fan_policy_parse(struct nvkm_bios *bios, struct nvbios_therm_fan *fan)
{
	struct bit_entry bit_P;
	u32 tbl = 0;
	u8 ver, hdr, len, cnt, i;

	memset(&fan->policy, 0, sizeof(fan->policy));

	if (bit_entry(bios, 'P', &bit_P))
		return 0;
	if (bit_P.version != 2 || bit_P.length < 0x60 ||
	    (u32)bit_P.offset + 0x60 > bios->size)
		return 0;

	tbl = nvbios_rd32(bios, bit_P.offset + 0x5c);
	if (!tbl || tbl + 4 > bios->size)
		return 0;

	ver = nvbios_rd08(bios, tbl + 0);
	if (ver != 0x10)
		return 0;

	hdr = nvbios_rd08(bios, tbl + 1);
	len = nvbios_rd08(bios, tbl + 2);
	cnt = nvbios_rd08(bios, tbl + 3);
	if (hdr < 4 || len < 0x21 || !cnt)
		return 0;

	for (i = 0; i < cnt; i++) {
		u32 entry = tbl + hdr + ((u32)i * len);
		u8 type, pwm_min, pwm_mid, pwm_max;
		u16 samp_ms;
		s16 raw_min, raw_mid, raw_max;
		int t_min, t_mid, t_max;

		if (entry + 0x21 > bios->size)
			break;

		type = nvbios_rd08(bios, entry + 0x00);
		/* Type 0x01: IIR_TJ_FIXED_DUAL_SLOPE_PWM */
		if (type != 0x01)
			continue;

		samp_ms = nvbios_rd16(bios, entry + 0x03);
		pwm_min = nvbios_rd08(bios, entry + 0x11);
		pwm_mid = nvbios_rd08(bios, entry + 0x12);
		pwm_max = nvbios_rd08(bios, entry + 0x13);
		raw_min = (s16)nvbios_rd16(bios, entry + 0x15);
		raw_mid = (s16)nvbios_rd16(bios, entry + 0x19);
		raw_max = (s16)nvbios_rd16(bios, entry + 0x1d);

		/* Temperatures are encoded in SFXP11.5 (1/32 deg C). */
		t_min = raw_min >> 5;
		t_mid = raw_mid >> 5;
		t_max = raw_max >> 5;

		if (t_min <= 0 || t_min >= t_mid || t_mid >= t_max ||
		    t_max > 125)
			continue;
		if (pwm_min > pwm_mid || pwm_mid > pwm_max || pwm_max > 100)
			continue;

		fan->policy.valid = true;
		fan->policy.sampling_ms = samp_ms ?
			clamp_t(u16, samp_ms, 100, 2000) : 200;
		fan->policy.pwm_min = pwm_min;
		fan->policy.pwm_mid = pwm_mid;
		fan->policy.pwm_max = pwm_max;
		fan->policy.temp_min = (u8)t_min;
		fan->policy.temp_mid = (u8)t_mid;
		fan->policy.temp_max = (u8)t_max;
		fan->policy.hysteresis = 2;
		fan->linear_min_temp = (u8)t_min;
		fan->linear_max_temp = (u8)t_max;
		return entry;
	}

	return 0;
}

u32
nvbios_fan_parse(struct nvkm_bios *bios, struct nvbios_therm_fan *fan)
{
	u8 ver, hdr, cnt, len;

	u32 data = nvbios_fan_entry(bios, 0, &ver, &hdr, &cnt, &len);
	if (data) {
		u8 type = nvbios_rd08(bios, data + 0x00);
		switch (type) {
		case 0:
			fan->type = NVBIOS_THERM_FAN_TOGGLE;
			break;
		case 1:
		case 2:
			/* TODO: Understand the difference between the two! */
			fan->type = NVBIOS_THERM_FAN_PWM;
			break;
		default:
			fan->type = NVBIOS_THERM_FAN_UNK;
		}

		fan->fan_mode = NVBIOS_THERM_FAN_LINEAR;
		fan->min_duty = nvbios_rd08(bios, data + 0x02);
		fan->max_duty = nvbios_rd08(bios, data + 0x03);

		fan->pwm_freq = nvbios_rd32(bios, data + 0x0b) & 0xffffff;
		nvbios_fan_policy_parse(bios, fan);
	}

	return data;
}
