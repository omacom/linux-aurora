/* SPDX-License-Identifier: MIT */
#ifndef __NVKM_PMU_GP102_FAN_H__
#define __NVKM_PMU_GP102_FAN_H__

#include <linux/crc32.h>
#include <linux/errno.h>
#include <linux/math.h>
#include <linux/string.h>
#include <linux/unaligned.h>

static u32
gp102_fan_fraction(u8 percent)
{
	return DIV_ROUND_CLOSEST((u32)percent << 16, 100U);
}

static void
gp102_fan_group(u8 *group, u8 class_id)
{
	group[0] = 1; /* E32 */
	group[1] = 0xff;
	group[2] = class_id;
	put_unaligned_le16(1, group + 4); /* one slot */
	put_unaligned_le32(1, group + 8); /* slot zero present */
}

/*
 * Encode the single RPM cooler and fixed-pivot policy observed on GP104
 * with VBIOS 86.04.60.00.73 and the 580.196.07 PMU interface. The inputs
 * are the first entries of BIT P+0x58 and P+0x5c, without table headers.
 * Only this calibration has been matched against both live SET surfaces.
 */
static int
gp102_fan_encode(const u8 *c, size_t clen, const u8 *p, size_t plen,
		 u32 pwm_clock_hz, u8 pwm_line, u8 tach_line, bool inverted,
		 u8 cooler[96], u8 policy[128])
{
	u32 temp[3], rpm[3], duty[3], freq, up, down;
	u8 *cs, *ps;
	int i;

	if (!c || clen != 26 || !p || plen != 53 || !cooler || !policy)
		return -EINVAL;

	if (pwm_clock_hz != 27000000 || pwm_line != 16 || tach_line != 13 || !inverted)
		return -EOPNOTSUPP;

	/* Reject unmeasured startup and filter parameters, even on the same board. */
	if ((crc32_le(~0U, c, clen) ^ ~0U) != 0x51316fbb ||
	    (crc32_le(~0U, p, plen) ^ ~0U) != 0xe1ce2a39)
		return -EOPNOTSUPP;

	freq = get_unaligned_le24(c + 0x0b);
	up = get_unaligned_le16(p + 0x0d);
	down = get_unaligned_le16(p + 0x0f);
	if (c[0] != 2 || p[0] != 1 || !freq || !up || !down ||
	    c[2] >= c[3] || c[3] > 100 || c[0x17] < c[2] || c[0x17] > c[3])
		return -EINVAL;

	for (i = 0; i < 3; i++) {
		temp[i] = get_unaligned_le16(p + 0x15 + i * 4); /* S11.5 */
		rpm[i] = get_unaligned_le16(p + 0x17 + i * 4);
		duty[i] = gp102_fan_fraction(p[0x11 + i]);
		if (!temp[i] || temp[i] > 125 * 32 || p[0x11 + i] > 100)
			return -EINVAL;
		if (i && (temp[i] <= temp[i - 1] || duty[i] < duty[i - 1] ||
			  rpm[i] < rpm[i - 1]))
			return -EINVAL;
	}

	memset(cooler, 0, 96);
	gp102_fan_group(cooler, 0x16);
	cs = cooler + 16;
	cs[0] = c[0];
	cs[6] = 1; /* tach present */
	cs[7] = c[5]; /* pulses per revolution */
	cs[8] = tach_line;
	put_unaligned_le32(get_unaligned_le16(c + 0x0e), cs + 0x0c); /* RPM range */
	put_unaligned_le32(get_unaligned_le16(c + 0x10), cs + 0x10);
	put_unaligned_le32(gp102_fan_fraction(c[2]), cs + 0x14); /* PWM range */
	put_unaligned_le32(gp102_fan_fraction(c[3]), cs + 0x18);
	put_unaligned_le32(pwm_clock_hz / freq, cs + 0x1c);
	/* Startup field observed on this calibration only. */
	put_unaligned_le32(96, cs + 0x20);
	put_unaligned_le32(gp102_fan_fraction(c[0x17]), cs + 0x24);
	put_unaligned_le32((u64)get_unaligned_le16(c + 0x14) * 1000000 >> 10, cs + 0x28);
	put_unaligned_le32(10, cs + 0x30); /* THERM fan PWM */
	cs[0x34] = inverted;
	put_unaligned_le32(get_unaligned_le16(c + 0x12), cs + 0x38); /* RPM controller */

	memset(policy, 0, 128);
	gp102_fan_group(policy, 0x17);
	policy[12] = 1; /* periodic control */
	ps = policy + 16;
	ps[0] = p[0];
	ps[5] = 0xff;
	ps[6] = p[2];
	put_unaligned_le16(get_unaligned_le16(p + 3), ps + 8); /* sample period in ms */
	/* RPM feedback. The two gains and filter weight are zero-extended. */
	for (i = 0; i < 3; i++)
		put_unaligned_le32(get_unaligned_le16(p + 5 + i * 2), ps + 0x10 + i * 4);
	ps[0x1c] = p[0x0b];
	ps[0x1d] = p[0x0c];
	put_unaligned_le32((1U << 19) / up, ps + 0x20);
	put_unaligned_le32((1U << 19) / down, ps + 0x24);
	put_unaligned_le32(temp[1] << 3, ps + 0x28); /* pivot in Q8 degrees */
	put_unaligned_le32(duty[1], ps + 0x2c);
	put_unaligned_le32(rpm[1], ps + 0x30);
	for (i = 0; i < 2; i++) {
		u32 dt = temp[i + 1] - temp[i];
		u32 dd = duty[i + 1] - duty[i];
		u32 dr = rpm[i + 1] - rpm[i];

		/* Subtract rounded Q16 endpoints before rounding each slope. */
		put_unaligned_le32(DIV_ROUND_CLOSEST(dd << 5, dt) << 8, ps + 0x34 + i * 8);
		put_unaligned_le32(DIV_ROUND_CLOSEST(dr << 13, dt), ps + 0x38 + i * 8);
	}
	ps[0x60] = p[0x31]; /* event index */
	return 0;
}

#endif
