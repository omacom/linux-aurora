// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * KUnit tests for Apple Force Touch haptic click-level, deep-click waveform,
 * tone shaping, threshold scaling, and click filtering helpers.
 */

#include <kunit/test.h>
#include <linux/module.h>

#include "hid-magicmouse-haptic.h"

/* Synthetic MTP press/release bodies matching the wire layout (no report ID). */
static const u8 sample_mtp_press[] = {
	0x01, 0x23, 0xa8,
	0x01, 0x05, 0x20, 0x30, 0x1f,
	0x01, 0x06, 0x50, 0x18, 0x1a,
	0x01, 0x03, 0x40, 0x10, 0x08,
};

static const u8 sample_mtp_release[] = {
	0x01, 0x14, 0xa8,
};

static void test_parse_click_level(struct kunit *test)
{
	enum magicmouse_click_level level;

	KUNIT_EXPECT_EQ(test, magicmouse_parse_click_level("light\n", &level), 0);
	KUNIT_EXPECT_EQ(test, level, MAGICMOUSE_CLICK_LIGHT);
	KUNIT_EXPECT_STREQ(test, magicmouse_click_level_name(level), "light");

	KUNIT_EXPECT_EQ(test, magicmouse_parse_click_level("0", &level), 0);
	KUNIT_EXPECT_EQ(test, level, MAGICMOUSE_CLICK_LIGHT);

	KUNIT_EXPECT_EQ(test, magicmouse_parse_click_level("medium\n", &level), 0);
	KUNIT_EXPECT_EQ(test, level, MAGICMOUSE_CLICK_MEDIUM);
	KUNIT_EXPECT_STREQ(test, magicmouse_click_level_name(level), "medium");

	KUNIT_EXPECT_EQ(test, magicmouse_parse_click_level("1", &level), 0);
	KUNIT_EXPECT_EQ(test, level, MAGICMOUSE_CLICK_MEDIUM);

	KUNIT_EXPECT_EQ(test, magicmouse_parse_click_level("firm\n", &level), 0);
	KUNIT_EXPECT_EQ(test, level, MAGICMOUSE_CLICK_FIRM);
	KUNIT_EXPECT_STREQ(test, magicmouse_click_level_name(level), "firm");

	KUNIT_EXPECT_EQ(test, magicmouse_parse_click_level("2", &level), 0);
	KUNIT_EXPECT_EQ(test, level, MAGICMOUSE_CLICK_FIRM);

	KUNIT_EXPECT_EQ(test, magicmouse_parse_click_level("heavy", &level), -EINVAL);
	KUNIT_EXPECT_EQ(test, magicmouse_parse_click_level("3", &level), -EINVAL);
	KUNIT_EXPECT_EQ(test, magicmouse_parse_click_level("", &level), -EINVAL);
}

static void test_mtp_medium_waveforms(struct kunit *test)
{
	u8 strength, softness;

	/* Press matches firmware 0x22 verbatim on Medium. */
	magicmouse_haptic_resolve_waveform(false, HID_HP_WAVEFORMPRESS & HID_USAGE,
					   sample_mtp_press, sample_mtp_press,
					   MAGICMOUSE_CLICK_MEDIUM, 0, 0,
					   &strength, &softness);
	KUNIT_EXPECT_EQ(test, strength, 0x23);
	KUNIT_EXPECT_EQ(test, softness, 0xa8);

	/* Release matches firmware 0x23 verbatim on Medium. */
	magicmouse_haptic_resolve_waveform(false, HID_HP_WAVEFORMRELEASE & HID_USAGE,
					   sample_mtp_release, sample_mtp_press,
					   MAGICMOUSE_CLICK_MEDIUM, 0, 0,
					   &strength, &softness);
	KUNIT_EXPECT_EQ(test, strength, 0x14);
	KUNIT_EXPECT_EQ(test, softness, 0xa8);

	/* Deep click scales proportionally from press (35 * 11 / 8 = 48 = 0x30), not 0xff. */
	magicmouse_haptic_resolve_waveform(false, APPLE_HP_WAVEFORMDEEPCLICK & HID_USAGE,
					   NULL, sample_mtp_press,
					   MAGICMOUSE_CLICK_MEDIUM, 0, 0,
					   &strength, &softness);
	KUNIT_EXPECT_EQ(test, strength, 0x30);
	KUNIT_EXPECT_EQ(test, softness, 0xa8);
}

static void test_mtp_light_and_firm_scaling(struct kunit *test)
{
	u8 strength, softness;

	/* Light press: 35 * 17 / 20 = 30. */
	magicmouse_haptic_resolve_waveform(false, HID_HP_WAVEFORMPRESS & HID_USAGE,
					   sample_mtp_press, sample_mtp_press,
					   MAGICMOUSE_CLICK_LIGHT, 0, 0,
					   &strength, &softness);
	KUNIT_EXPECT_EQ(test, strength, 30);
	KUNIT_EXPECT_EQ(test, softness, 0xa8);

	/* Light release: 20 * 17 / 20 = 17. */
	magicmouse_haptic_resolve_waveform(false, HID_HP_WAVEFORMRELEASE & HID_USAGE,
					   sample_mtp_release, sample_mtp_press,
					   MAGICMOUSE_CLICK_LIGHT, 0, 0,
					   &strength, &softness);
	KUNIT_EXPECT_EQ(test, strength, 17);

	/* Light deep: 48 * 17 / 20 = 41. */
	magicmouse_haptic_resolve_waveform(false, APPLE_HP_WAVEFORMDEEPCLICK & HID_USAGE,
					   NULL, sample_mtp_press,
					   MAGICMOUSE_CLICK_LIGHT, 0, 0,
					   &strength, &softness);
	KUNIT_EXPECT_EQ(test, strength, 41);

	/* Firm press: 35 * 5 / 4 rounds to 44. */
	magicmouse_haptic_resolve_waveform(false, HID_HP_WAVEFORMPRESS & HID_USAGE,
					   sample_mtp_press, sample_mtp_press,
					   MAGICMOUSE_CLICK_FIRM, 0, 0,
					   &strength, &softness);
	KUNIT_EXPECT_EQ(test, strength, 44);

	/* Firm release uses the Medium strength. */
	magicmouse_haptic_resolve_waveform(false, HID_HP_WAVEFORMRELEASE & HID_USAGE,
					   sample_mtp_release, sample_mtp_press,
					   MAGICMOUSE_CLICK_FIRM, 0, 0,
					   &strength, &softness);
	KUNIT_EXPECT_EQ(test, strength, 20);

	/* Firm deep: 48 * 5 / 4 = 60. */
	magicmouse_haptic_resolve_waveform(false, APPLE_HP_WAVEFORMDEEPCLICK & HID_USAGE,
					   NULL, sample_mtp_press,
					   MAGICMOUSE_CLICK_FIRM, 0, 0,
					   &strength, &softness);
	KUNIT_EXPECT_EQ(test, strength, 60);
}

static void test_spi_and_overrides(struct kunit *test)
{
	u8 strength, softness;

	/* SPI Medium press = 0x28 / 0xf0; deep = 0x37 (55) / 0xd0 (not 0xff). */
	magicmouse_haptic_resolve_waveform(true, HID_HP_WAVEFORMPRESS & HID_USAGE,
					   NULL, NULL, MAGICMOUSE_CLICK_MEDIUM,
					   0, 0, &strength, &softness);
	KUNIT_EXPECT_EQ(test, strength, 0x28);
	KUNIT_EXPECT_EQ(test, softness, 0xf0);

	magicmouse_haptic_resolve_waveform(true, APPLE_HP_WAVEFORMDEEPCLICK & HID_USAGE,
					   NULL, NULL, MAGICMOUSE_CLICK_MEDIUM,
					   0, 0, &strength, &softness);
	KUNIT_EXPECT_EQ(test, strength, 0x37);
	KUNIT_EXPECT_EQ(test, softness, 0xd0);

	/* Explicit module-parameter overrides take precedence. */
	magicmouse_haptic_resolve_waveform(false, APPLE_HP_WAVEFORMDEEPCLICK & HID_USAGE,
					   NULL, sample_mtp_press,
					   MAGICMOUSE_CLICK_FIRM, 0x44, 0x99,
					   &strength, &softness);
	KUNIT_EXPECT_EQ(test, strength, 0x44);
	KUNIT_EXPECT_EQ(test, softness, 0x99);
}

static void test_tone_shaping(struct kunit *test)
{
	u8 body[sizeof(sample_mtp_press)];

	/* Light normal press zeroes tone amplitudes while keeping timing/freq bytes. */
	memcpy(body, sample_mtp_press, sizeof(body));
	magicmouse_haptic_shape_body(body, sizeof(body),
				     HID_HP_WAVEFORMPRESS & HID_USAGE,
				     30, 0xa8, MAGICMOUSE_CLICK_LIGHT);
	KUNIT_EXPECT_EQ(test, body[1], 30);
	KUNIT_EXPECT_EQ(test, body[2], 0xa8);
	KUNIT_EXPECT_EQ(test, body[4], 0);
	KUNIT_EXPECT_EQ(test, body[9], 0);
	KUNIT_EXPECT_EQ(test, body[14], 0);
	KUNIT_EXPECT_EQ(test, body[5], sample_mtp_press[5]);
	KUNIT_EXPECT_EQ(test, body[12], sample_mtp_press[12]);

	/* Light deep click halves all tone amplitudes. */
	memcpy(body, sample_mtp_press, sizeof(body));
	magicmouse_haptic_shape_body(body, sizeof(body),
				     APPLE_HP_WAVEFORMDEEPCLICK & HID_USAGE,
				     41, 0xa8, MAGICMOUSE_CLICK_LIGHT);
	KUNIT_EXPECT_EQ(test, body[4], 2);
	KUNIT_EXPECT_EQ(test, body[9], 3);
	KUNIT_EXPECT_EQ(test, body[14], 1);

	/* Medium normal press keeps firmware tone amplitudes intact. */
	memcpy(body, sample_mtp_press, sizeof(body));
	magicmouse_haptic_shape_body(body, sizeof(body),
				     HID_HP_WAVEFORMPRESS & HID_USAGE,
				     35, 0xa8, MAGICMOUSE_CLICK_MEDIUM);
	KUNIT_EXPECT_EQ(test, body[4], 0x05);
	KUNIT_EXPECT_EQ(test, body[9], 0x06);
	KUNIT_EXPECT_EQ(test, body[14], 0x03);

	/* Firm normal press scales tones proportionally by 5/4. */
	memcpy(body, sample_mtp_press, sizeof(body));
	magicmouse_haptic_shape_body(body, sizeof(body),
				     HID_HP_WAVEFORMPRESS & HID_USAGE,
				     44, 0xa8, MAGICMOUSE_CLICK_FIRM);
	KUNIT_EXPECT_EQ(test, body[4], 0x06);
	KUNIT_EXPECT_EQ(test, body[9], 0x08);
	KUNIT_EXPECT_EQ(test, body[14], 0x04);

	/* Zero strength (e.g. 0% intensity FF_HAPTIC) mutes all tone records. */
	memcpy(body, sample_mtp_press, sizeof(body));
	magicmouse_haptic_shape_body(body, sizeof(body),
				     HID_HP_WAVEFORMPRESS & HID_USAGE,
				     0, 0xa8, MAGICMOUSE_CLICK_FIRM);
	KUNIT_EXPECT_EQ(test, body[1], 0);
	KUNIT_EXPECT_EQ(test, body[4], 0);
	KUNIT_EXPECT_EQ(test, body[9], 0);
	KUNIT_EXPECT_EQ(test, body[14], 0);

	/* Firm release preserves the entire Medium waveform, including tones. */
	memcpy(body, sample_mtp_press, sizeof(body));
	magicmouse_haptic_shape_body(body, sizeof(body),
				     HID_HP_WAVEFORMRELEASE & HID_USAGE,
				     body[1], body[2], MAGICMOUSE_CLICK_FIRM);
	KUNIT_EXPECT_MEMEQ(test, body, sample_mtp_press, sizeof(body));

	/* NULL body is a safe no-op. */
	magicmouse_haptic_shape_body(NULL, sizeof(body),
				     HID_HP_WAVEFORMPRESS & HID_USAGE,
				     30, 0xa8, MAGICMOUSE_CLICK_MEDIUM);
}

static void test_threshold_scaling_and_hysteresis(struct kunit *test)
{
	enum magicmouse_click_level lvl;

	for (lvl = MAGICMOUSE_CLICK_LIGHT; lvl <= MAGICMOUSE_CLICK_FIRM; lvl++) {
		u16 p = magicmouse_haptic_threshold(MAGICMOUSE_PRESS_THRESHOLD_DEFAULT,
						    false, lvl);
		u16 r = magicmouse_haptic_threshold(MAGICMOUSE_RELEASE_THRESHOLD_DEFAULT,
						    false, lvl);
		u16 dp = magicmouse_haptic_threshold(MAGICMOUSE_DEEP_THRESHOLD_DEFAULT,
						     false, lvl);
		u16 dr = magicmouse_haptic_threshold(MAGICMOUSE_DEEP_RELEASE_THRESHOLD_DEFAULT,
						     false, lvl);
		u16 col = magicmouse_haptic_collective_threshold(p);

		KUNIT_EXPECT_LT(test, r, p);
		KUNIT_EXPECT_LT(test, p, col);
		/* 2 * release_thr < collective_thr stops single-finger release bounce. */
		KUNIT_EXPECT_LT(test, 2U * r, (unsigned int)col);
		KUNIT_EXPECT_LT(test, p, dr);
		KUNIT_EXPECT_LT(test, dr, dp);
	}

	/* Unset defaults preserve main's 17/20 Light and 13/10 Firm scaling. */
	KUNIT_EXPECT_EQ(test,
			magicmouse_haptic_threshold(MAGICMOUSE_PRESS_THRESHOLD_DEFAULT,
						    false, MAGICMOUSE_CLICK_LIGHT),
			102);
	KUNIT_EXPECT_EQ(test,
			magicmouse_haptic_threshold(MAGICMOUSE_PRESS_THRESHOLD_DEFAULT,
						    false, MAGICMOUSE_CLICK_FIRM),
			156);
	KUNIT_EXPECT_EQ(test,
			magicmouse_haptic_threshold(MAGICMOUSE_DEEP_THRESHOLD_DEFAULT,
						    false, MAGICMOUSE_CLICK_LIGHT),
			425);
	KUNIT_EXPECT_EQ(test,
			magicmouse_haptic_threshold(MAGICMOUSE_DEEP_THRESHOLD_DEFAULT,
						    false, MAGICMOUSE_CLICK_FIRM),
			650);
	KUNIT_EXPECT_EQ(test,
			magicmouse_haptic_threshold(MAGICMOUSE_DEEP_RELEASE_THRESHOLD_DEFAULT,
						    false, MAGICMOUSE_CLICK_LIGHT),
			298);
	KUNIT_EXPECT_EQ(test,
			magicmouse_haptic_threshold(MAGICMOUSE_DEEP_RELEASE_THRESHOLD_DEFAULT,
						    false, MAGICMOUSE_CLICK_FIRM),
			455);

	/* Collective 1.5x thresholds: 102->153, 120->180, 156->234. */
	KUNIT_EXPECT_EQ(test, magicmouse_haptic_collective_threshold(102), 153);
	KUNIT_EXPECT_EQ(test, magicmouse_haptic_collective_threshold(120), 180);
	KUNIT_EXPECT_EQ(test, magicmouse_haptic_collective_threshold(156), 234);
	KUNIT_EXPECT_EQ(test, magicmouse_haptic_collective_threshold(0), 0);

	/* Explicit user writes are preserved even when equal to the default. */
	KUNIT_EXPECT_EQ(test,
			magicmouse_haptic_threshold(MAGICMOUSE_PRESS_THRESHOLD_DEFAULT,
						    true, MAGICMOUSE_CLICK_LIGHT),
			MAGICMOUSE_PRESS_THRESHOLD_DEFAULT);
	KUNIT_EXPECT_EQ(test,
			magicmouse_haptic_threshold(MAGICMOUSE_PRESS_THRESHOLD_DEFAULT,
						    true, MAGICMOUSE_CLICK_FIRM),
			MAGICMOUSE_PRESS_THRESHOLD_DEFAULT);
	KUNIT_EXPECT_EQ(test,
			magicmouse_haptic_threshold(200, true,
						    MAGICMOUSE_CLICK_LIGHT),
			200);
	KUNIT_EXPECT_EQ(test,
			magicmouse_haptic_threshold(0, true,
						    MAGICMOUSE_CLICK_FIRM),
			0);
}

static struct magicmouse_force_sample
make_sample_from_array(const int *forces, size_t n)
{
	struct magicmouse_force_sample s = {};
	size_t i;

	for (i = 0; i < n; i++)
		magicmouse_force_sample_add(&s, forces[i]);

	return s;
}

static void test_force_filter_and_tap_rejection(struct kunit *test)
{
	struct magicmouse_force_state st = {};
	struct magicmouse_force_sample s;
	enum magicmouse_click_event ev;
	int f1[1];
	int i;

	/* Negative pressure drifts clamp to zero and track top two contacts cleanly. */
	memset(&s, 0, sizeof(s));
	magicmouse_force_sample_add(&s, -40);
	magicmouse_force_sample_add(&s, 60);
	magicmouse_force_sample_add(&s, 110);
	magicmouse_force_sample_add(&s, 110);
	KUNIT_EXPECT_EQ(test, s.active_fingers, 4);
	KUNIT_EXPECT_EQ(test, s.max_pressure, 110U);
	KUNIT_EXPECT_EQ(test, s.second_pressure, 110U);

	/* Single-frame 135 g tap impulse is rejected by the 1/4+3/4 EMA filter. */
	f1[0] = 135;
	s = make_sample_from_array(f1, ARRAY_SIZE(f1));
	ev = magicmouse_haptic_force_step(&st, &s, 120, 75, 500, 350);
	KUNIT_EXPECT_EQ(test, ev, MAGICMOUSE_CLICK_NONE);
	KUNIT_EXPECT_FALSE(test, st.button_down);

	/* Returning to zero clears filter state on finger lift. */
	s = (struct magicmouse_force_sample){};
	ev = magicmouse_haptic_force_step(&st, &s, 120, 75, 500, 350);
	KUNIT_EXPECT_EQ(test, ev, MAGICMOUSE_CLICK_NONE);
	KUNIT_EXPECT_EQ(test, st.filt_max, 0U);
	KUNIT_EXPECT_EQ(test, st.filt_top2, 0U);

	/* Sustained 135 g press enters Stage 1 on the second frame. */
	f1[0] = 135;
	s = make_sample_from_array(f1, ARRAY_SIZE(f1));
	KUNIT_EXPECT_EQ(test,
			magicmouse_haptic_force_step(&st, &s, 120, 75, 500, 350),
			MAGICMOUSE_CLICK_NONE);
	KUNIT_EXPECT_EQ(test,
			magicmouse_haptic_force_step(&st, &s, 120, 75, 500, 350),
			MAGICMOUSE_CLICK_PRESS);
	KUNIT_EXPECT_TRUE(test, st.button_down);

	/* Deliberate firm press (>= 160 g) clicks immediately on the first frame. */
	magicmouse_force_reset(&st);
	f1[0] = 165;
	s = make_sample_from_array(f1, ARRAY_SIZE(f1));
	KUNIT_EXPECT_EQ(test,
			magicmouse_haptic_force_step(&st, &s, 120, 75, 500, 350),
			MAGICMOUSE_CLICK_PRESS);
	KUNIT_EXPECT_TRUE(test, st.button_down);

	/* Deep press -> deep release -> Stage 1 release full lifecycle. */
	f1[0] = 560;
	s = make_sample_from_array(f1, ARRAY_SIZE(f1));
	KUNIT_EXPECT_EQ(test,
			magicmouse_haptic_force_step(&st, &s, 120, 75, 500, 350),
			MAGICMOUSE_CLICK_NONE);
	KUNIT_EXPECT_EQ(test,
			magicmouse_haptic_force_step(&st, &s, 120, 75, 500, 350),
			MAGICMOUSE_CLICK_DEEP_PRESS);
	KUNIT_EXPECT_TRUE(test, st.deep_down);

	f1[0] = 280;
	s = make_sample_from_array(f1, ARRAY_SIZE(f1));
	KUNIT_EXPECT_EQ(test,
			magicmouse_haptic_force_step(&st, &s, 120, 75, 500, 350),
			MAGICMOUSE_CLICK_DEEP_RELEASE);
	KUNIT_EXPECT_FALSE(test, st.deep_down);
	KUNIT_EXPECT_TRUE(test, st.button_down);

	/* Easing to 0 g while still touching releases cleanly on the next frame. */
	f1[0] = 0;
	s = make_sample_from_array(f1, ARRAY_SIZE(f1));
	KUNIT_EXPECT_EQ(test,
			magicmouse_haptic_force_step(&st, &s, 120, 75, 500, 350),
			MAGICMOUSE_CLICK_NONE);
	KUNIT_EXPECT_EQ(test,
			magicmouse_haptic_force_step(&st, &s, 120, 75, 500, 350),
			MAGICMOUSE_CLICK_RELEASE);
	KUNIT_EXPECT_FALSE(test, st.button_down);

	/*
	 * Monotonic convergence: rising from 0 never overshoots raw, reaches
	 * exact raw, and falling from 500 g to 0 g reaches exact 0.
	 */
	{
		u32 raw;

		for (raw = 0; raw <= 10; raw++) {
			u32 v = 0;

			for (i = 0; i < 20; i++) {
				v = magicmouse_force_filter_step(v, raw);
				KUNIT_EXPECT_LE(test, v, raw);
			}
			KUNIT_EXPECT_EQ(test, v, raw);
		}
		raw = 500;
		for (i = 0; i < 20; i++)
			raw = magicmouse_force_filter_step(raw, 0);
		KUNIT_EXPECT_EQ(test, raw, 0U);
	}

	/* Pathological user thresholds must never chatter or buzz. */
	magicmouse_force_reset(&st);
	f1[0] = 0;
	s = make_sample_from_array(f1, ARRAY_SIZE(f1));
	KUNIT_EXPECT_EQ(test,
			magicmouse_haptic_force_step(&st, &s, 0, 75, 500, 350),
			MAGICMOUSE_CLICK_NONE);
	KUNIT_EXPECT_FALSE(test, st.button_down);

	/* release_thr >= press_thr must clamp release below press without chatter. */
	magicmouse_force_reset(&st);
	f1[0] = 200;
	s = make_sample_from_array(f1, ARRAY_SIZE(f1));
	KUNIT_EXPECT_EQ(test,
			magicmouse_haptic_force_step(&st, &s, 120, 250, 500, 350),
			MAGICMOUSE_CLICK_PRESS);
	KUNIT_EXPECT_EQ(test,
			magicmouse_haptic_force_step(&st, &s, 120, 250, 500, 350),
			MAGICMOUSE_CLICK_NONE);
	KUNIT_EXPECT_TRUE(test, st.button_down);

	/* Setting press_thr = 0 while held cleanly releases the button. */
	KUNIT_EXPECT_EQ(test,
			magicmouse_haptic_force_step(&st, &s, 0, 75, 500, 350),
			MAGICMOUSE_CLICK_RELEASE);
	KUNIT_EXPECT_FALSE(test, st.button_down);

	/* press_thr == 1 and U16_MAX boundaries never underflow or overflow. */
	magicmouse_force_reset(&st);
	f1[0] = 2;
	s = make_sample_from_array(f1, ARRAY_SIZE(f1));
	KUNIT_EXPECT_EQ(test,
			magicmouse_haptic_force_step(&st, &s, 1, 1, 0, 0),
			MAGICMOUSE_CLICK_PRESS);
	s = (struct magicmouse_force_sample){};
	KUNIT_EXPECT_EQ(test,
			magicmouse_haptic_force_step(&st, &s, 1, 1, 0, 0),
			MAGICMOUSE_CLICK_RELEASE);

	magicmouse_force_reset(&st);
	f1[0] = U16_MAX;
	s = make_sample_from_array(f1, ARRAY_SIZE(f1));
	KUNIT_EXPECT_EQ(test,
			magicmouse_haptic_force_step(&st, &s, U16_MAX, U16_MAX, U16_MAX, U16_MAX),
			MAGICMOUSE_CLICK_NONE);

	/* deep_release_thr >= deep_thr must not chatter at filt_max >= deep_thr. */
	magicmouse_force_reset(&st);
	f1[0] = 200;
	s = make_sample_from_array(f1, ARRAY_SIZE(f1));
	KUNIT_EXPECT_EQ(test,
			magicmouse_haptic_force_step(&st, &s, 120, 75, 200, 255),
			MAGICMOUSE_CLICK_PRESS);
	f1[0] = 260;
	s = make_sample_from_array(f1, ARRAY_SIZE(f1));
	KUNIT_EXPECT_EQ(test,
			magicmouse_haptic_force_step(&st, &s, 120, 75, 200, 255),
			MAGICMOUSE_CLICK_DEEP_PRESS);
	KUNIT_EXPECT_EQ(test,
			magicmouse_haptic_force_step(&st, &s, 120, 75, 200, 255),
			MAGICMOUSE_CLICK_NONE);
	KUNIT_EXPECT_TRUE(test, st.deep_down);

	/* Disabling deep clicks (deep_thr = 0) while deep_down cleanly releases Stage 2. */
	KUNIT_EXPECT_EQ(test,
			magicmouse_haptic_force_step(&st, &s, 120, 75, 0, 255),
			MAGICMOUSE_CLICK_DEEP_RELEASE);
	KUNIT_EXPECT_FALSE(test, st.deep_down);
	KUNIT_EXPECT_TRUE(test, st.button_down);
}

static void check_palm_flicker(struct kunit *test, u32 first, u32 second, bool deep)
{
	struct magicmouse_force_state st = {
		.button_down = true,
		.deep_down = deep,
		.collective = second > 0,
		.filt_max = first,
		.filt_top2 = first + second,
	};
	struct magicmouse_force_sample s = { .palm_pending = true };

	/* The first finger is excluded for one report. */
	if (second)
		magicmouse_force_sample_add(&s, second);
	KUNIT_ASSERT_EQ(test, magicmouse_haptic_force_step(&st, &s, 120, 75, 500, 350),
			MAGICMOUSE_CLICK_NONE);
	KUNIT_EXPECT_TRUE(test, st.deferred_release);
	KUNIT_EXPECT_EQ(test, st.filt_max, first);
	KUNIT_EXPECT_EQ(test, st.filt_top2, first + second);

	s.palm_pending = false;
	magicmouse_force_sample_add(&s, first);
	KUNIT_EXPECT_EQ(test, magicmouse_haptic_force_step(&st, &s, 120, 75, 500, 350),
			MAGICMOUSE_CLICK_NONE);
	KUNIT_EXPECT_TRUE(test, st.button_down);
	KUNIT_EXPECT_EQ(test, st.deep_down, deep);
	KUNIT_EXPECT_FALSE(test, st.deferred_release);
}

static void test_force_palm_flicker(struct kunit *test)
{
	/* Restarting from zero would turn a steady 95 into a release at 71. */
	check_palm_flicker(test, 95, 0, false);
	check_palm_flicker(test, 400, 0, true);
	/* Only the combined force exceeds the collective release threshold. */
	check_palm_flicker(test, 60, 55, false);
}

static void test_force_palm_confirmation(struct kunit *test)
{
	struct magicmouse_force_state st = {
		.button_down = true, .filt_max = 200, .filt_top2 = 200,
	};
	struct magicmouse_force_sample s = { .palm_pending = true };

	KUNIT_ASSERT_EQ(test, magicmouse_haptic_force_step(&st, &s, 120, 75, 500, 350),
			MAGICMOUSE_CLICK_NONE);
	KUNIT_ASSERT_TRUE(test, st.deferred_release);

	/* The palm is confirmed. Only a light neighbouring finger contributes. */
	s.palm_pending = false;
	magicmouse_force_sample_add(&s, 50);
	KUNIT_EXPECT_EQ(test, magicmouse_haptic_force_step(&st, &s, 120, 75, 500, 350),
			MAGICMOUSE_CLICK_RELEASE);
	KUNIT_EXPECT_FALSE(test, st.button_down);
	KUNIT_EXPECT_FALSE(test, st.deferred_release);
}

static void test_force_multifinger_click_rules(struct kunit *test)
{
	struct magicmouse_force_state st = {};
	struct magicmouse_force_sample s;
	int i;

	/*
	 * Light multi-finger taps/swipes must not sum past press_thr:
	 * 4 x 65 g (260 g total, top2 = 130 < 153 even on Light 102 g),
	 * and lifting 2 fingers asynchronously leaves top2 continuous.
	 */
	{
		static const int tap4[] = { 65, 65, 65, 65 };
		static const int lift2[] = { 65, 65 };

		s = make_sample_from_array(tap4, ARRAY_SIZE(tap4));
		for (i = 0; i < 10; i++)
			KUNIT_EXPECT_EQ(test,
					magicmouse_haptic_force_step(&st, &s, 102, 64, 425, 298),
					MAGICMOUSE_CLICK_NONE);
		KUNIT_EXPECT_FALSE(test, st.button_down);

		s = make_sample_from_array(lift2, ARRAY_SIZE(lift2));
		KUNIT_EXPECT_EQ(test,
				magicmouse_haptic_force_step(&st, &s, 102, 64, 425, 298),
				MAGICMOUSE_CLICK_NONE);
		KUNIT_EXPECT_FALSE(test, st.button_down);
	}

	/* 4 x 80 g (320 g total) and 3 x 80 g (240 g total) stay below 180 g on Medium. */
	{
		static const int swipe4[] = { 80, 80, 80, 80 };
		static const int swipe3[] = { 80, 80, 80 };

		magicmouse_force_reset(&st);
		s = make_sample_from_array(swipe4, ARRAY_SIZE(swipe4));
		for (i = 0; i < 10; i++)
			KUNIT_EXPECT_EQ(test,
					magicmouse_haptic_force_step(&st, &s, 120, 75, 500, 350),
					MAGICMOUSE_CLICK_NONE);
		s = make_sample_from_array(swipe3, ARRAY_SIZE(swipe3));
		KUNIT_EXPECT_EQ(test,
				magicmouse_haptic_force_step(&st, &s, 120, 75, 500, 350),
				MAGICMOUSE_CLICK_NONE);
		KUNIT_EXPECT_FALSE(test, st.button_down);
	}

	/* 3 x 120 g (3-finger middle click) and 4 x 120 g (4-finger click) click cleanly. */
	{
		static const int click3[] = { 120, 120, 120 };
		static const int click4[] = { 120, 120, 120, 120 };
		static const int click3_soft[] = { 100, 100, 100 };

		magicmouse_force_reset(&st);
		s = make_sample_from_array(click3, ARRAY_SIZE(click3));
		KUNIT_EXPECT_EQ(test,
				magicmouse_haptic_force_step(&st, &s, 120, 75, 500, 350),
				MAGICMOUSE_CLICK_PRESS);
		KUNIT_EXPECT_TRUE(test, st.button_down);
		KUNIT_EXPECT_TRUE(test, st.collective);

		magicmouse_force_reset(&st);
		s = make_sample_from_array(click4, ARRAY_SIZE(click4));
		KUNIT_EXPECT_EQ(test,
				magicmouse_haptic_force_step(&st, &s, 120, 75, 500, 350),
				MAGICMOUSE_CLICK_PRESS);
		KUNIT_EXPECT_TRUE(test, st.button_down);
		KUNIT_EXPECT_TRUE(test, st.collective);

		/* 3 x 100 g (top2 = 200 >= 180) clicks by frame 2. */
		magicmouse_force_reset(&st);
		s = make_sample_from_array(click3_soft, ARRAY_SIZE(click3_soft));
		KUNIT_EXPECT_EQ(test,
				magicmouse_haptic_force_step(&st, &s, 120, 75, 500, 350),
				MAGICMOUSE_CLICK_NONE);
		KUNIT_EXPECT_EQ(test,
				magicmouse_haptic_force_step(&st, &s, 120, 75, 500, 350),
				MAGICMOUSE_CLICK_PRESS);
		KUNIT_EXPECT_TRUE(test, st.button_down);
	}

	/*
	 * 2-finger click with a resting 3rd finger/thumb (110 + 110 + 6 g, and
	 * 110 + 110 + 35 g arriving mid-press) must click without interruption.
	 */
	{
		static const int click2_thumb6[] = { 110, 110, 6 };
		static const int click2_pre[] = { 110, 110 };
		static const int click2_thumb35[] = { 110, 110, 35 };

		magicmouse_force_reset(&st);
		s = make_sample_from_array(click2_thumb6, ARRAY_SIZE(click2_thumb6));
		KUNIT_EXPECT_EQ(test,
				magicmouse_haptic_force_step(&st, &s, 120, 75, 500, 350),
				MAGICMOUSE_CLICK_NONE);
		KUNIT_EXPECT_EQ(test,
				magicmouse_haptic_force_step(&st, &s, 120, 75, 500, 350),
				MAGICMOUSE_CLICK_PRESS);
		KUNIT_EXPECT_TRUE(test, st.button_down);
		KUNIT_EXPECT_TRUE(test, st.collective);

		magicmouse_force_reset(&st);
		s = make_sample_from_array(click2_pre, ARRAY_SIZE(click2_pre));
		KUNIT_EXPECT_EQ(test,
				magicmouse_haptic_force_step(&st, &s, 120, 75, 500, 350),
				MAGICMOUSE_CLICK_NONE);
		s = make_sample_from_array(click2_thumb35, ARRAY_SIZE(click2_thumb35));
		KUNIT_EXPECT_EQ(test,
				magicmouse_haptic_force_step(&st, &s, 120, 75, 500, 350),
				MAGICMOUSE_CLICK_PRESS);
		KUNIT_EXPECT_TRUE(test, st.button_down);
	}

	/*
	 * 2-finger collective secondary click (100 + 100 = 200 g >= 180 g)
	 * enters Stage 1 in collective mode, never deep-clicks, holds while
	 * one finger drags above release_thr, and releases cleanly.
	 */
	{
		static const int click2[] = { 100, 100 };
		static const int firm2[] = { 260, 260 };
		static const int drag1[] = { 95 };
		static const int ease2[] = { 50, 50 };

		magicmouse_force_reset(&st);
		s = make_sample_from_array(click2, ARRAY_SIZE(click2));
		KUNIT_EXPECT_EQ(test,
				magicmouse_haptic_force_step(&st, &s, 120, 75, 500, 350),
				MAGICMOUSE_CLICK_NONE);
		KUNIT_EXPECT_EQ(test,
				magicmouse_haptic_force_step(&st, &s, 120, 75, 500, 350),
				MAGICMOUSE_CLICK_PRESS);
		KUNIT_EXPECT_TRUE(test, st.button_down);
		KUNIT_EXPECT_TRUE(test, st.collective);

		/* Pressing 2 x 260 g (520 g total > 500 g) must not deep-click. */
		s = make_sample_from_array(firm2, ARRAY_SIZE(firm2));
		for (i = 0; i < 5; i++)
			KUNIT_EXPECT_EQ(test,
					magicmouse_haptic_force_step(&st, &s, 120, 75, 500, 350),
					MAGICMOUSE_CLICK_NONE);
		KUNIT_EXPECT_FALSE(test, st.deep_down);

		/*
		 * Lifting one finger while the remaining finger holds 95 g
		 * (> 75 g) keeps the button held.
		 */
		s = make_sample_from_array(drag1, ARRAY_SIZE(drag1));
		for (i = 0; i < 5; i++)
			KUNIT_EXPECT_EQ(test,
					magicmouse_haptic_force_step(&st, &s, 120, 75, 500, 350),
					MAGICMOUSE_CLICK_NONE);
		KUNIT_EXPECT_TRUE(test, st.button_down);

		/* Easing two fingers to 50 + 50 = 100 g (<= 113 g) releases cleanly. */
		s = make_sample_from_array(ease2, ARRAY_SIZE(ease2));
		KUNIT_EXPECT_EQ(test,
				magicmouse_haptic_force_step(&st, &s, 120, 75, 500, 350),
				MAGICMOUSE_CLICK_RELEASE);
		KUNIT_EXPECT_FALSE(test, st.button_down);
	}

	/*
	 * Releasing a single-finger click while a second finger rests on the
	 * pad must not bounce into a collective click on or after release,
	 * even when a user sets release_thr >= 0.75 * press_thr.
	 */
	{
		static const int press1_rest[] = { 170, 75 };
		static const int rel_rest[] = { 60, 60 };
		static const int press1_hi[] = { 170 };
		static const int rel_hi[] = { 100, 100 };

		magicmouse_force_reset(&st);
		s = make_sample_from_array(press1_rest, ARRAY_SIZE(press1_rest));
		KUNIT_EXPECT_EQ(test,
				magicmouse_haptic_force_step(&st, &s, 120, 75, 500, 350),
				MAGICMOUSE_CLICK_PRESS);
		KUNIT_EXPECT_FALSE(test, st.collective);

		s = make_sample_from_array(rel_rest, ARRAY_SIZE(rel_rest));
		KUNIT_EXPECT_EQ(test,
				magicmouse_haptic_force_step(&st, &s, 120, 75, 500, 350),
				MAGICMOUSE_CLICK_NONE);
		KUNIT_EXPECT_EQ(test,
				magicmouse_haptic_force_step(&st, &s, 120, 75, 500, 350),
				MAGICMOUSE_CLICK_RELEASE);
		KUNIT_EXPECT_FALSE(test, st.button_down);
		for (i = 0; i < 5; i++)
			KUNIT_EXPECT_EQ(test,
					magicmouse_haptic_force_step(&st, &s, 120, 75, 500, 350),
					MAGICMOUSE_CLICK_NONE);
		KUNIT_EXPECT_FALSE(test, st.button_down);

		/* Custom release_thr=100 (2 * 100 = 200 >= 180) must also not bounce. */
		magicmouse_force_reset(&st);
		s = make_sample_from_array(press1_hi, ARRAY_SIZE(press1_hi));
		KUNIT_EXPECT_EQ(test,
				magicmouse_haptic_force_step(&st, &s, 120, 100, 500, 350),
				MAGICMOUSE_CLICK_PRESS);
		KUNIT_EXPECT_FALSE(test, st.collective);

		s = make_sample_from_array(rel_hi, ARRAY_SIZE(rel_hi));
		for (i = 0; i < 10 && st.button_down; i++)
			magicmouse_haptic_force_step(&st, &s, 120, 100, 500, 350);
		KUNIT_EXPECT_FALSE(test, st.button_down);
		for (i = 0; i < 5; i++)
			KUNIT_EXPECT_EQ(test,
					magicmouse_haptic_force_step(&st, &s, 120, 100, 500, 350),
					MAGICMOUSE_CLICK_NONE);
		KUNIT_EXPECT_FALSE(test, st.button_down);
	}

	/* Lifting all fingers directly from deep click cleanly releases both. */
	{
		static const int deep1[] = { 680 };

		magicmouse_force_reset(&st);
		s = make_sample_from_array(deep1, ARRAY_SIZE(deep1));
		KUNIT_EXPECT_EQ(test,
				magicmouse_haptic_force_step(&st, &s, 120, 75, 500, 350),
				MAGICMOUSE_CLICK_PRESS);
		KUNIT_EXPECT_EQ(test,
				magicmouse_haptic_force_step(&st, &s, 120, 75, 500, 350),
				MAGICMOUSE_CLICK_DEEP_PRESS);
		s = (struct magicmouse_force_sample){};
		KUNIT_EXPECT_EQ(test,
				magicmouse_haptic_force_step(&st, &s, 120, 75, 500, 350),
				MAGICMOUSE_CLICK_RELEASE);
		KUNIT_EXPECT_FALSE(test, st.button_down);
		KUNIT_EXPECT_FALSE(test, st.deep_down);
		KUNIT_EXPECT_EQ(test, st.filt_max, 0U);
		KUNIT_EXPECT_EQ(test, st.filt_top2, 0U);
	}
}

static struct magicmouse_haptic_contact
mk_contact(u8 slot, s32 x, s32 y, u32 pressure)
{
	struct magicmouse_haptic_contact c = {
		.slot = slot,
		.x = x,
		.y = y,
		.pressure = pressure,
	};

	return c;
}

/* Feed the same synthetic frame to motion tracking and click detection. */
static enum magicmouse_click_event
motion_click_step(struct magicmouse_haptic_motion *motion,
		  struct magicmouse_force_state *force,
		  const struct magicmouse_haptic_contact *contacts, unsigned int count)
{
	enum magicmouse_click_event ev;
	struct magicmouse_force_sample sample = {};
	u16 threshold = MAGICMOUSE_PRESS_THRESHOLD_DEFAULT;
	unsigned int i;

	for (i = 0; i < count; i++)
		magicmouse_force_sample_add(&sample, contacts[i].pressure);

	/* 100 units/mm, 10 ms per frame. */
	magicmouse_haptic_update_motion(motion, contacts, count, 100, 100,
					motion->last_frame_ns + 10 * NSEC_PER_MSEC);
	if (!force->button_down)
		threshold = magicmouse_haptic_motion_press_threshold(threshold, motion);
	ev = magicmouse_haptic_force_step(force, &sample, threshold,
					  MAGICMOUSE_RELEASE_THRESHOLD_DEFAULT,
					  MAGICMOUSE_DEEP_THRESHOLD_DEFAULT,
					  MAGICMOUSE_DEEP_RELEASE_THRESHOLD_DEFAULT);
	if (ev == MAGICMOUSE_CLICK_PRESS || ev == MAGICMOUSE_CLICK_RELEASE)
		magicmouse_haptic_motion_reanchor(motion);
	return ev;
}

static void test_force_glide_then_double_click(struct kunit *test)
{
	static const u32 unloading[] = { 254, 222, 180, 140, 90, 70, 70 };
	struct magicmouse_haptic_motion motion = {};
	struct magicmouse_force_state force = {};
	struct magicmouse_haptic_contact c;
	unsigned int i;

	/* Glide at 100 mm/s, then stop and stay below each falling threshold. */
	for (i = 0; i < 8; i++) {
		c = mk_contact(0, i * 100, 0, i < 4 ? 30 : 290);
		KUNIT_ASSERT_EQ(test, motion_click_step(&motion, &force, &c, 1),
				MAGICMOUSE_CLICK_NONE);
	}
	for (i = 0; i < ARRAY_SIZE(unloading); i++) {
		c.pressure = unloading[i];
		KUNIT_EXPECT_EQ(test, motion_click_step(&motion, &force, &c, 1),
				MAGICMOUSE_CLICK_NONE);
	}

	/* Without lifting, both real clicks still fire on their first frame. */
	for (i = 0; i < 2; i++) {
		c.pressure = 160;
		KUNIT_EXPECT_EQ(test, motion_click_step(&motion, &force, &c, 1),
				MAGICMOUSE_CLICK_PRESS);
		c.pressure = 0;
		KUNIT_EXPECT_EQ(test, motion_click_step(&motion, &force, &c, 1),
				MAGICMOUSE_CLICK_RELEASE);
	}
}

static void test_force_add_finger_after_glide(struct kunit *test)
{
	struct magicmouse_haptic_motion motion = {};
	struct magicmouse_force_state force = {};
	struct magicmouse_haptic_contact c[2];
	unsigned int i;

	for (i = 0; i < 8; i++) {
		c[0] = mk_contact(0, i * 100, 0, i < 4 ? 30 : 215);
		KUNIT_ASSERT_EQ(test, motion_click_step(&motion, &force, c, 1),
				MAGICMOUSE_CLICK_NONE);
	}

	/* Adding a finger resets the motion boost. Only the EMA reaches 180. */
	c[0].pressure = 85;
	c[1] = mk_contact(1, 2000, 0, 85);
	KUNIT_EXPECT_EQ(test, motion_click_step(&motion, &force, c, 2),
			MAGICMOUSE_CLICK_NONE);
	KUNIT_EXPECT_FALSE(test, force.button_down);
	c[0].pressure = 100;
	c[1].pressure = 100;
	KUNIT_EXPECT_EQ(test, motion_click_step(&motion, &force, c, 2),
			MAGICMOUSE_CLICK_PRESS);
	KUNIT_EXPECT_TRUE(test, force.collective);
}

static void test_motion_stationary_clicks(struct kunit *test)
{
	struct magicmouse_haptic_motion state;
	struct magicmouse_haptic_contact c[4];
	u64 t = 1000ULL * 1000000ULL;

	magicmouse_haptic_motion_reset(&state);

	/* Stationary single finger clicks at exact baseline (120). */
	c[0] = mk_contact(0, 1000, 1000, 40);
	magicmouse_haptic_update_motion(&state, c, 1, 100, 100, t);
	KUNIT_EXPECT_EQ(test, magicmouse_haptic_effective_press_threshold(120, &state), 120U);

	/* Small micro-slip (~10 mm/s, < 15 mm/s) while pressing still clicks at 120. */
	t += 8ULL * 1000000ULL;
	c[0].x += 8; /* 0.08 mm in 8 ms = 10 mm/s */
	c[0].pressure = 120;
	magicmouse_haptic_update_motion(&state, c, 1, 100, 100, t);
	KUNIT_EXPECT_EQ(test, magicmouse_haptic_effective_press_threshold(120, &state), 120U);
	KUNIT_EXPECT_TRUE(test, magicmouse_haptic_should_press(120, 120, &state));

	/* Stationary two-finger right-click (e.g. context menu) keeps baseline 120. */
	magicmouse_haptic_motion_reset(&state);
	t += 50ULL * 1000000ULL;
	c[0] = mk_contact(0, 1000, 1000, 70);
	c[1] = mk_contact(1, 2500, 1000, 70);
	magicmouse_haptic_update_motion(&state, c, 2, 100, 100, t);
	KUNIT_EXPECT_EQ(test, magicmouse_haptic_effective_press_threshold(120, &state), 120U);
	KUNIT_EXPECT_TRUE(test, magicmouse_haptic_should_press(140, 120, &state));

	/* 3- and 4-finger touchdown scales modestly (1.5x / 2.0x) to prevent landing clicks. */
	magicmouse_haptic_motion_reset(&state);
	t += 50ULL * 1000000ULL;
	c[2] = mk_contact(2, 4000, 1000, 45);
	magicmouse_haptic_update_motion(&state, c, 3, 100, 100, t);
	KUNIT_EXPECT_EQ(test, magicmouse_haptic_effective_press_threshold(120, &state), 180U);
	KUNIT_EXPECT_FALSE(test, magicmouse_haptic_should_press(135, 120, &state));

	c[3] = mk_contact(3, 5500, 1000, 45);
	t += 8ULL * 1000000ULL;
	magicmouse_haptic_update_motion(&state, c, 4, 100, 100, t);
	KUNIT_EXPECT_EQ(test, magicmouse_haptic_effective_press_threshold(120, &state), 240U);
}

static void test_motion_single_glide_and_thumb_click(struct kunit *test)
{
	struct magicmouse_haptic_motion state;
	struct magicmouse_haptic_contact c[2];
	u64 t = 1000ULL * 1000000ULL;

	magicmouse_haptic_motion_reset(&state);

	/* Fast single-finger glide (>= 100 mm/s, >= 2 mm travel) raises threshold to 2.5x. */
	c[0] = mk_contact(0, 0, 0, 60);
	magicmouse_haptic_update_motion(&state, c, 1, 100, 100, t);
	t += 10ULL * 1000000ULL;
	c[0].x = 120; /* 1.2 mm: still below 2 mm travel gate so rapid click-drag works */
	magicmouse_haptic_update_motion(&state, c, 1, 100, 100, t);
	KUNIT_EXPECT_EQ(test, magicmouse_haptic_effective_press_threshold(120, &state), 120U);

	t += 10ULL * 1000000ULL;
	c[0].x = 240; /* 2.4 mm total, 120 mm/s */
	c[0].pressure = 180;
	magicmouse_haptic_update_motion(&state, c, 1, 100, 100, t);
	KUNIT_EXPECT_EQ(test, magicmouse_haptic_effective_press_threshold(120, &state), 300U);
	KUNIT_EXPECT_FALSE(test, magicmouse_haptic_should_press(180, 120, &state));
	KUNIT_EXPECT_TRUE(test, magicmouse_haptic_should_press(300, 120, &state));

	/* Stopping decays back to baseline over 50 ms. */
	t += 10ULL * 1000000ULL;
	magicmouse_haptic_update_motion(&state, c, 1, 100, 100, t);
	t += 25ULL * 1000000ULL;
	magicmouse_haptic_update_motion(&state, c, 1, 100, 100, t);
	KUNIT_EXPECT_LT(test, magicmouse_haptic_effective_press_threshold(120, &state), 300U);
	KUNIT_EXPECT_GT(test, magicmouse_haptic_effective_press_threshold(120, &state), 120U);

	t += 30ULL * 1000000ULL;
	magicmouse_haptic_update_motion(&state, c, 1, 100, 100, t);
	KUNIT_EXPECT_EQ(test, magicmouse_haptic_effective_press_threshold(120, &state), 120U);

	/* Stationary thumb while index moves: light rest ignores, firm press clicks. */
	magicmouse_haptic_motion_reset(&state);
	t += 50ULL * 1000000ULL;
	c[0] = mk_contact(0, 0, 0, 50);
	c[1] = mk_contact(1, 2000, 5000, 50);
	magicmouse_haptic_update_motion(&state, c, 2, 100, 100, t);

	t += 10ULL * 1000000ULL;
	c[0].x = 120;
	magicmouse_haptic_update_motion(&state, c, 2, 100, 100, t);
	t += 10ULL * 1000000ULL;
	c[0].x = 240; /* index glides at 120 mm/s, 2.4 mm travel */
	c[0].pressure = 80;
	c[1].pressure = 60; /* anchored thumb resting lightly (e.g. pinch) */
	magicmouse_haptic_update_motion(&state, c, 2, 100, 100, t);
	KUNIT_EXPECT_FALSE(test, magicmouse_haptic_should_press(140, 120, &state));

	t += 10ULL * 1000000ULL;
	c[0].x = 360;
	c[0].pressure = 40;
	c[1].pressure = 130; /* stationary thumb presses deliberately */
	magicmouse_haptic_update_motion(&state, c, 2, 100, 100, t);
	KUNIT_EXPECT_TRUE(test, magicmouse_haptic_should_press(170, 120, &state));
}

static void test_motion_fast_move_then_two_finger_click_drag(struct kunit *test)
{
	struct magicmouse_haptic_motion state;
	struct magicmouse_haptic_contact c[2];
	u64 t = 1000ULL * 1000000ULL;

	magicmouse_haptic_motion_reset(&state);

	/* Fast single-finger move across the pad builds up 2.5x single-finger boost. */
	c[0] = mk_contact(0, 0, 0, 40);
	magicmouse_haptic_update_motion(&state, c, 1, 100, 100, t);
	t += 10ULL * 1000000ULL;
	c[0].x = 150;
	magicmouse_haptic_update_motion(&state, c, 1, 100, 100, t);
	t += 10ULL * 1000000ULL;
	c[0].x = 300; /* 3 mm total, 150 mm/s */
	magicmouse_haptic_update_motion(&state, c, 1, 100, 100, t);
	KUNIT_EXPECT_EQ(test, magicmouse_haptic_effective_press_threshold(120, &state), 300U);

	/* Second finger drops down immediately to two-finger click-and-drag. */
	t += 8ULL * 1000000ULL;
	c[0].x = 320;
	c[0].pressure = 60;
	c[1] = mk_contact(1, 1800, 0, 50);
	magicmouse_haptic_update_motion(&state, c, 2, 100, 100, t);
	KUNIT_EXPECT_EQ(test, magicmouse_haptic_effective_press_threshold(120, &state), 120U);

	/* Both fingers start dragging (1 mm) while pressing down: still clicks at baseline 120! */
	t += 8ULL * 1000000ULL;
	c[0].y += 100; /* 1.0 mm in 8 ms = 125 mm/s, < 2.5 mm travel */
	c[1].y += 100;
	c[0].pressure = 80;
	c[1].pressure = 80;
	magicmouse_haptic_update_motion(&state, c, 2, 100, 100, t);
	KUNIT_EXPECT_EQ(test, magicmouse_haptic_effective_press_threshold(120, &state), 120U);
	KUNIT_EXPECT_TRUE(test, magicmouse_haptic_should_press(160, 120, &state));

	/* Continuing past 2.5 mm without clicking engages the 3.5x scroll/gesture boost. */
	t += 8ULL * 1000000ULL;
	c[0].y += 160; /* 2.6 mm total */
	c[1].y += 160;
	magicmouse_haptic_update_motion(&state, c, 2, 100, 100, t);
	KUNIT_EXPECT_EQ(test, magicmouse_haptic_effective_press_threshold(120, &state), 420U);
}

static void test_motion_multifinger_gestures(struct kunit *test)
{
	struct magicmouse_haptic_motion state;
	struct magicmouse_haptic_contact c[3];
	u64 t = 1000ULL * 1000000ULL;
	int i;

	magicmouse_haptic_motion_reset(&state);

	/* Two-finger scroll past 2.5 mm travel raises threshold to 3.5x (420 on Medium). */
	c[0] = mk_contact(0, 1000, 1000, 60);
	c[1] = mk_contact(1, 2500, 1000, 60);
	magicmouse_haptic_update_motion(&state, c, 2, 100, 100, t);

	for (i = 0; i < 4; i++) {
		t += 10ULL * 1000000ULL;
		c[0].y += 70; /* 70 mm/s; 4 frames = 2.8 mm */
		c[1].y += 70;
		c[0].pressure = 120;
		c[1].pressure = 120;
		magicmouse_haptic_update_motion(&state, c, 2, 100, 100, t);
	}
	KUNIT_EXPECT_EQ(test, magicmouse_haptic_effective_press_threshold(120, &state), 420U);
	KUNIT_EXPECT_FALSE(test, magicmouse_haptic_should_press(240, 120, &state));
	/* Deliberate very firm press mid-gesture still clicks, as on macOS. */
	KUNIT_EXPECT_TRUE(test, magicmouse_haptic_should_press(420, 120, &state));

	/* Brief direction-reversal pause (0 velocity for 50 ms) holds the gesture boost. */
	t += 50ULL * 1000000ULL;
	magicmouse_haptic_update_motion(&state, c, 2, 100, 100, t);
	KUNIT_EXPECT_EQ(test, magicmouse_haptic_effective_press_threshold(120, &state), 420U);
	KUNIT_EXPECT_FALSE(test, magicmouse_haptic_should_press(240, 120, &state));

	/* Lifting one finger out of a two-finger scroll clears the hold for a 1-finger click. */
	t += 10ULL * 1000000ULL;
	c[0].pressure = 130;
	magicmouse_haptic_update_motion(&state, c, 1, 100, 100, t);
	KUNIT_EXPECT_EQ(test, magicmouse_haptic_effective_press_threshold(120, &state), 120U);
	KUNIT_EXPECT_TRUE(test, magicmouse_haptic_should_press(130, 120, &state));

	/* Re-engage two-finger scroll, then pause past 150 ms holdover with both fingers down. */
	magicmouse_haptic_motion_reset(&state);
	t += 20ULL * 1000000ULL;
	c[0] = mk_contact(0, 1000, 1000, 60);
	c[1] = mk_contact(1, 2500, 1000, 60);
	magicmouse_haptic_update_motion(&state, c, 2, 100, 100, t);
	for (i = 0; i < 4; i++) {
		t += 10ULL * 1000000ULL;
		c[0].y += 70;
		c[1].y += 70;
		magicmouse_haptic_update_motion(&state, c, 2, 100, 100, t);
	}
	KUNIT_EXPECT_EQ(test, magicmouse_haptic_effective_press_threshold(120, &state), 420U);
	t += 160ULL * 1000000ULL;
	magicmouse_haptic_update_motion(&state, c, 2, 100, 100, t);
	KUNIT_EXPECT_EQ(test, magicmouse_haptic_effective_press_threshold(120, &state), 120U);

	/* Three-finger swipe past 2.5 mm raises threshold to 4.0x (480 on Medium). */
	magicmouse_haptic_motion_reset(&state);
	t += 50ULL * 1000000ULL;
	c[0] = mk_contact(0, 1000, 1000, 50);
	c[1] = mk_contact(1, 2500, 1000, 50);
	c[2] = mk_contact(2, 4000, 1000, 50);
	magicmouse_haptic_update_motion(&state, c, 3, 100, 100, t);

	for (i = 0; i < 4; i++) {
		t += 10ULL * 1000000ULL;
		c[0].x += 70;
		c[1].x += 70;
		c[2].x += 70;
		magicmouse_haptic_update_motion(&state, c, 3, 100, 100, t);
	}
	KUNIT_EXPECT_EQ(test, magicmouse_haptic_effective_press_threshold(120, &state), 480U);
	KUNIT_EXPECT_FALSE(test, magicmouse_haptic_should_press(300, 120, &state));

	/* Lifting all fingers resets immediately with zero holdover lag. */
	t += 10ULL * 1000000ULL;
	magicmouse_haptic_update_motion(&state, NULL, 0, 100, 100, t);
	KUNIT_EXPECT_EQ(test, magicmouse_haptic_effective_press_threshold(120, &state), 120U);

	/* Slow two-finger reading scroll (~10 mm/s) engages gesture boost past 2.5 mm. */
	t += 20ULL * 1000000ULL;
	c[0] = mk_contact(0, 1000, 1000, 70);
	c[1] = mk_contact(1, 2500, 1000, 70);
	magicmouse_haptic_update_motion(&state, c, 2, 100, 100, t);
	for (i = 0; i < 30; i++) {
		t += 10ULL * 1000000ULL;
		c[0].y += 10; /* 0.10 mm / 10 ms = 10 mm/s; 30 frames = 3.0 mm */
		c[1].y += 10;
		magicmouse_haptic_update_motion(&state, c, 2, 100, 100, t);
	}
	KUNIT_EXPECT_EQ(test, magicmouse_haptic_effective_press_threshold(120, &state), 420U);
	KUNIT_EXPECT_FALSE(test, magicmouse_haptic_should_press(200, 120, &state));
}

static void test_palm_contact_click_exclusion(struct kunit *test)
{
	struct magicmouse_haptic_motion state;
	struct magicmouse_haptic_contact c[2];
	u64 t = 1000ULL * 1000000ULL;
	u32 pressure;

	/* Normal finger contact stays eligible for host-driven clicks. */
	KUNIT_EXPECT_FALSE(test, magicmouse_haptic_contact_is_palm(false, 900, 700));
	KUNIT_EXPECT_FALSE(test,
			   magicmouse_haptic_contact_is_palm(false,
							     MAGICMOUSE_HAPTIC_PALM_TOUCH_SIZE,
							     MAGICMOUSE_HAPTIC_PALM_TOUCH_SIZE));
	KUNIT_EXPECT_FALSE(test, magicmouse_haptic_contact_is_palm(false, 0, -10));

	/* Contacts past libinput's palm touch-size threshold are excluded. */
	KUNIT_EXPECT_TRUE(test,
			  magicmouse_haptic_contact_is_palm(false,
							    MAGICMOUSE_HAPTIC_PALM_TOUCH_SIZE + 1,
							    800));
	KUNIT_EXPECT_TRUE(test,
			  magicmouse_haptic_contact_is_palm(false, 800,
							    MAGICMOUSE_HAPTIC_PALM_TOUCH_SIZE + 1));

	/* Driver-classed palm contacts are excluded regardless of touch size. */
	KUNIT_EXPECT_TRUE(test, magicmouse_haptic_contact_is_palm(true, 600, 500));

	/*
	 * Stationary resting palm (force 180 > 120 default threshold) leaves
	 * click pressure at 0, while a deliberate finger press (130) alongside
	 * the resting palm still clicks.
	 */
	magicmouse_haptic_motion_reset(&state);
	pressure = magicmouse_haptic_contact_is_palm(false, 2200, 1400) ? 0 : 180;
	magicmouse_haptic_update_motion(&state, NULL, 0, 100, 100, t);
	KUNIT_EXPECT_FALSE(test, magicmouse_haptic_should_press(pressure, 120, &state));

	t += 8ULL * 1000000ULL;
	c[0] = mk_contact(1, 2000, 1500, 130);
	pressure = (magicmouse_haptic_contact_is_palm(false, 2200, 1400) ? 0 : 180) +
		   (magicmouse_haptic_contact_is_palm(false, 900, 700) ? 0 : 130);
	magicmouse_haptic_update_motion(&state, c, 1, 100, 100, t);
	KUNIT_EXPECT_TRUE(test, magicmouse_haptic_should_press(pressure, 120, &state));
}

static void test_motion_double_click_after_drag_and_squish(struct kunit *test)
{
	struct magicmouse_haptic_motion motion = {};
	struct magicmouse_force_state force = {};
	struct magicmouse_haptic_contact c = mk_contact(0, 1000, 1000, 160);
	unsigned int i;

	/* First click presses, then drags quickly (100 mm/s for 4 mm). */
	KUNIT_ASSERT_EQ(test, motion_click_step(&motion, &force, &c, 1),
			MAGICMOUSE_CLICK_PRESS);
	for (i = 1; i <= 4; i++) {
		c.x = 1000 + i * 100;
		c.pressure = 160;
		KUNIT_ASSERT_EQ(test, motion_click_step(&motion, &force, &c, 1),
				MAGICMOUSE_CLICK_NONE);
	}
	KUNIT_EXPECT_GT(test, motion.single_boost_permille, 0U);

	/*
	 * Releasing clears drag-accumulated motion boost and re-anchors the
	 * contact origin, so an immediate second click with 0.4 mm finger
	 * squish (40 mm/s, < 2.0 mm travel) still triggers at baseline 120.
	 */
	c.pressure = 0;
	KUNIT_ASSERT_EQ(test, motion_click_step(&motion, &force, &c, 1),
			MAGICMOUSE_CLICK_RELEASE);
	KUNIT_EXPECT_EQ(test, motion.single_boost_permille, 0U);
	KUNIT_EXPECT_EQ(test, magicmouse_haptic_effective_press_threshold(120, &motion), 120U);

	c.x += 40; /* 0.4 mm in 10 ms = 40 mm/s */
	c.pressure = 160;
	KUNIT_EXPECT_EQ(test, motion_click_step(&motion, &force, &c, 1),
			MAGICMOUSE_CLICK_PRESS);
	KUNIT_EXPECT_TRUE(test, force.button_down);
}

static void test_motion_reanchor_after_single_glide_stop(struct kunit *test)
{
	struct magicmouse_haptic_motion motion = {};
	struct magicmouse_force_state force = {};
	struct magicmouse_haptic_contact c;
	unsigned int i;

	/* Glide 7 mm at 100 mm/s, then stop long enough for decay (60 ms). */
	for (i = 0; i < 8; i++) {
		c = mk_contact(0, i * 100, 0, 40);
		KUNIT_ASSERT_EQ(test, motion_click_step(&motion, &force, &c, 1),
				MAGICMOUSE_CLICK_NONE);
	}
	KUNIT_EXPECT_EQ(test, magicmouse_haptic_effective_press_threshold(120, &motion), 300U);

	for (i = 0; i < 6; i++)
		KUNIT_ASSERT_EQ(test, motion_click_step(&motion, &force, &c, 1),
				MAGICMOUSE_CLICK_NONE);
	KUNIT_EXPECT_EQ(test, magicmouse_haptic_effective_press_threshold(120, &motion), 120U);

	/*
	 * Both clicks of a double-click after stopping tolerate 0.4 mm finger
	 * squish without tripping the single-finger glide boost.
	 */
	for (i = 0; i < 2; i++) {
		c.x += 40; /* 0.4 mm in 10 ms = 40 mm/s */
		c.pressure = 160;
		KUNIT_EXPECT_EQ(test, motion_click_step(&motion, &force, &c, 1),
				MAGICMOUSE_CLICK_PRESS);
		c.x -= 40;
		c.pressure = 0;
		KUNIT_EXPECT_EQ(test, motion_click_step(&motion, &force, &c, 1),
				MAGICMOUSE_CLICK_RELEASE);
	}

	/* Resuming a fast glide past 2.0 mm re-engages the 2.5x boost. */
	c.pressure = 40;
	for (i = 1; i <= 3; i++) {
		c.x += 100;
		KUNIT_ASSERT_EQ(test, motion_click_step(&motion, &force, &c, 1),
				MAGICMOUSE_CLICK_NONE);
	}
	KUNIT_EXPECT_EQ(test, magicmouse_haptic_effective_press_threshold(120, &motion), 300U);
}

static struct kunit_case magicmouse_haptic_test_cases[] = {
	KUNIT_CASE(test_parse_click_level),
	KUNIT_CASE(test_mtp_medium_waveforms),
	KUNIT_CASE(test_mtp_light_and_firm_scaling),
	KUNIT_CASE(test_spi_and_overrides),
	KUNIT_CASE(test_tone_shaping),
	KUNIT_CASE(test_threshold_scaling_and_hysteresis),
	KUNIT_CASE(test_force_filter_and_tap_rejection),
	KUNIT_CASE(test_force_palm_flicker),
	KUNIT_CASE(test_force_palm_confirmation),
	KUNIT_CASE(test_force_multifinger_click_rules),
	KUNIT_CASE(test_force_glide_then_double_click),
	KUNIT_CASE(test_force_add_finger_after_glide),
	KUNIT_CASE(test_motion_stationary_clicks),
	KUNIT_CASE(test_motion_single_glide_and_thumb_click),
	KUNIT_CASE(test_motion_fast_move_then_two_finger_click_drag),
	KUNIT_CASE(test_motion_multifinger_gestures),
	KUNIT_CASE(test_palm_contact_click_exclusion),
	KUNIT_CASE(test_motion_double_click_after_drag_and_squish),
	KUNIT_CASE(test_motion_reanchor_after_single_glide_stop),
	{}
};

static struct kunit_suite magicmouse_haptic_test_suite = {
	.name = "hid-magicmouse-haptic",
	.test_cases = magicmouse_haptic_test_cases,
};

kunit_test_suite(magicmouse_haptic_test_suite);

MODULE_DESCRIPTION("KUnit tests for hid-magicmouse Force Touch haptics");
MODULE_LICENSE("GPL");
