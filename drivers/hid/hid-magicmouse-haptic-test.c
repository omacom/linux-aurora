// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * KUnit tests for Apple Force Touch haptic click-level, deep-click waveform,
 * tone shaping, and threshold scaling helpers.
 */

#include <kunit/test.h>
#include <linux/module.h>

#include "hid-magicmouse-haptic.h"

/* Synthetic MTP press/release bodies matching the wire layout (no report ID). */
static const u8 sample_mtp_press[] = {
	0x01, 0x23, 0xa8,
	0x01, 0x08, 0x20, 0x30, 0x1e,
	0x01, 0x06, 0x50, 0x18, 0x19,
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

	/* Firm press: 35 * 13 / 10 = 46. */
	magicmouse_haptic_resolve_waveform(false, HID_HP_WAVEFORMPRESS & HID_USAGE,
					   sample_mtp_press, sample_mtp_press,
					   MAGICMOUSE_CLICK_FIRM, 0, 0,
					   &strength, &softness);
	KUNIT_EXPECT_EQ(test, strength, 46);

	/* Firm release: 20 * 6 / 5 = 24. */
	magicmouse_haptic_resolve_waveform(false, HID_HP_WAVEFORMRELEASE & HID_USAGE,
					   sample_mtp_release, sample_mtp_press,
					   MAGICMOUSE_CLICK_FIRM, 0, 0,
					   &strength, &softness);
	KUNIT_EXPECT_EQ(test, strength, 24);

	/* Firm deep: 48 * 13 / 10 = 62. */
	magicmouse_haptic_resolve_waveform(false, APPLE_HP_WAVEFORMDEEPCLICK & HID_USAGE,
					   NULL, sample_mtp_press,
					   MAGICMOUSE_CLICK_FIRM, 0, 0,
					   &strength, &softness);
	KUNIT_EXPECT_EQ(test, strength, 62);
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
	KUNIT_EXPECT_EQ(test, body[5], sample_mtp_press[5]);
	KUNIT_EXPECT_EQ(test, body[12], sample_mtp_press[12]);

	/* Light deep click halves tone amplitudes. */
	memcpy(body, sample_mtp_press, sizeof(body));
	magicmouse_haptic_shape_body(body, sizeof(body),
				     APPLE_HP_WAVEFORMDEEPCLICK & HID_USAGE,
				     41, 0xa8, MAGICMOUSE_CLICK_LIGHT);
	KUNIT_EXPECT_EQ(test, body[4], 4);
	KUNIT_EXPECT_EQ(test, body[9], 3);

	/* Medium and Firm keep firmware tone amplitudes intact. */
	memcpy(body, sample_mtp_press, sizeof(body));
	magicmouse_haptic_shape_body(body, sizeof(body),
				     HID_HP_WAVEFORMPRESS & HID_USAGE,
				     46, 0xa8, MAGICMOUSE_CLICK_FIRM);
	KUNIT_EXPECT_EQ(test, body[4], 0x08);
	KUNIT_EXPECT_EQ(test, body[9], 0x06);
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

		KUNIT_EXPECT_LT(test, r, p);
		KUNIT_EXPECT_LT(test, p, dr);
		KUNIT_EXPECT_LT(test, dr, dp);
	}

	/* Unset default scales with preset (120 -> 102 light, 156 firm). */
	KUNIT_EXPECT_EQ(test,
			magicmouse_haptic_threshold(MAGICMOUSE_PRESS_THRESHOLD_DEFAULT,
						    false, MAGICMOUSE_CLICK_LIGHT),
			102);
	KUNIT_EXPECT_EQ(test,
			magicmouse_haptic_threshold(MAGICMOUSE_PRESS_THRESHOLD_DEFAULT,
						    false, MAGICMOUSE_CLICK_FIRM),
			156);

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

static struct kunit_case magicmouse_haptic_test_cases[] = {
	KUNIT_CASE(test_parse_click_level),
	KUNIT_CASE(test_mtp_medium_waveforms),
	KUNIT_CASE(test_mtp_light_and_firm_scaling),
	KUNIT_CASE(test_spi_and_overrides),
	KUNIT_CASE(test_tone_shaping),
	KUNIT_CASE(test_threshold_scaling_and_hysteresis),
	KUNIT_CASE(test_motion_stationary_clicks),
	KUNIT_CASE(test_motion_single_glide_and_thumb_click),
	KUNIT_CASE(test_motion_fast_move_then_two_finger_click_drag),
	KUNIT_CASE(test_motion_multifinger_gestures),
	KUNIT_CASE(test_palm_contact_click_exclusion),
	{}
};

static struct kunit_suite magicmouse_haptic_test_suite = {
	.name = "hid-magicmouse-haptic",
	.test_cases = magicmouse_haptic_test_cases,
};

kunit_test_suite(magicmouse_haptic_test_suite);

MODULE_DESCRIPTION("KUnit tests for hid-magicmouse Force Touch haptics");
MODULE_LICENSE("GPL");
