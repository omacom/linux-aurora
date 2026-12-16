// SPDX-License-Identifier: GPL-2.0-only
/*
 * KUnit tests for Apple MTP trackpad wire parsing, sensor geometry rounding,
 * touch-state filtering, negative-pressure clamping, and DT palm rules.
 */

#include <kunit/test.h>
#include <linux/module.h>

#include "hid-magicmouse-mtp.h"

static struct tp_finger make_finger(u8 path_id, u8 state, u8 contact_class,
				    s16 touch_major, s16 tool_major,
				    s16 pressure)
{
	struct tp_finger f = {};

	f.unknown1 = cpu_to_le16(((u16)state << 8) | path_id);
	f.unknown2 = cpu_to_le16(contact_class);
	f.touch_major = cpu_to_le16(touch_major);
	f.tool_major = cpu_to_le16(tool_major);
	f.pressure = cpu_to_le16(pressure);
	return f;
}

static void test_parse_dimensions_j713_and_invalid(struct kunit *test)
{
	/* Sensor surface descriptor of J713 (121.94 x 74.08 mm). */
	const u8 j713_d9[] = {
		0xd9,
		0xa2, 0x2f, 0x00, 0x00,
		0xf0, 0x1c, 0x00, 0x00,
		0x65, 0xe9, 0x63, 0xff,
		0x70, 0x18, 0xbe, 0x1b,
	};
	u8 bad[sizeof(j713_d9)];
	struct mtp_parsed_dimensions dim;

	KUNIT_ASSERT_EQ(test, magicmouse_mtp_parse_dimensions(j713_d9, sizeof(j713_d9), &dim), 0);
	KUNIT_EXPECT_EQ(test, dim.min_x, -5787);
	KUNIT_EXPECT_EQ(test, dim.max_x, 6256);
	KUNIT_EXPECT_EQ(test, dim.min_y, -157);
	KUNIT_EXPECT_EQ(test, dim.max_y, 7102);
	/* Rounded resolution (99 x 98), avoiding integer truncation to 98 x 97. */
	KUNIT_EXPECT_EQ(test, dim.x_res, 99U);
	KUNIT_EXPECT_EQ(test, dim.y_res, 98U);

	/* NULL pointer arguments. */
	KUNIT_EXPECT_EQ(test, magicmouse_mtp_parse_dimensions(NULL, sizeof(j713_d9), &dim),
			-EINVAL);
	KUNIT_EXPECT_EQ(test, magicmouse_mtp_parse_dimensions(j713_d9, sizeof(j713_d9), NULL),
			-EINVAL);

	/* Truncated report. */
	KUNIT_EXPECT_EQ(test, magicmouse_mtp_parse_dimensions(j713_d9, 16, &dim), -EPROTO);

	/* Wrong report ID. */
	memcpy(bad, j713_d9, sizeof(bad));
	bad[0] = 0xd8;
	KUNIT_EXPECT_EQ(test, magicmouse_mtp_parse_dimensions(bad, sizeof(bad), &dim), -EPROTO);

	/* Zero width / height. */
	memcpy(bad, j713_d9, sizeof(bad));
	memset(bad + 1, 0, 4);
	KUNIT_EXPECT_EQ(test, magicmouse_mtp_parse_dimensions(bad, sizeof(bad), &dim), -EPROTO);

	/* Absurdly large width that rounds resolution down to zero. */
	memcpy(bad, j713_d9, sizeof(bad));
	memset(bad + 1, 0xff, 4);
	KUNIT_EXPECT_EQ(test, magicmouse_mtp_parse_dimensions(bad, sizeof(bad), &dim), -EPROTO);

	/* Inverted X bounds (max_x <= min_x). */
	memcpy(bad, j713_d9, sizeof(bad));
	bad[9] = 0x70;
	bad[10] = 0x18;
	bad[13] = 0x65;
	bad[14] = 0xe9;
	KUNIT_EXPECT_EQ(test, magicmouse_mtp_parse_dimensions(bad, sizeof(bad), &dim), -EPROTO);
}

static void test_validate_report_bounds(struct kunit *test)
{
	u8 buf[sizeof(struct tp_header) + 2 * sizeof(struct tp_finger)] = {};
	struct tp_header *hdr = (struct tp_header *)buf;
	u8 nf = 0;

	/* Valid 0-finger and 2-finger reports. */
	hdr->num_fingers = 0;
	KUNIT_EXPECT_EQ(test,
			magicmouse_mtp_validate_report(buf, sizeof(struct tp_header), &nf), 0);
	KUNIT_EXPECT_EQ(test, nf, 0);

	hdr->num_fingers = 2;
	KUNIT_EXPECT_EQ(test, magicmouse_mtp_validate_report(buf, sizeof(buf), &nf), 0);
	KUNIT_EXPECT_EQ(test, nf, 2);

	/* Truncated header and misaligned payload. */
	KUNIT_EXPECT_EQ(test,
			magicmouse_mtp_validate_report(buf, sizeof(struct tp_header) - 1, &nf),
			-EPROTO);
	KUNIT_EXPECT_EQ(test,
			magicmouse_mtp_validate_report(buf, sizeof(struct tp_header) + 15, &nf),
			-EPROTO);

	/* num_fingers exceeds packet record count. */
	hdr->num_fingers = 3;
	KUNIT_EXPECT_EQ(test, magicmouse_mtp_validate_report(buf, sizeof(buf), &nf), -EMSGSIZE);
}

static void test_pressure_clamp_and_overflow(struct kunit *test)
{
	/* Negative signed pressure must clamp to 0. */
	KUNIT_EXPECT_EQ(test, magicmouse_mtp_clamp_pressure(-1), 0);
	KUNIT_EXPECT_EQ(test, magicmouse_mtp_clamp_pressure(S16_MIN), 0);
	KUNIT_EXPECT_EQ(test, magicmouse_mtp_clamp_pressure(125), 125);

	/* Negative contact axes must clamp to 0 rather than trigger signed left-shift UB. */
	KUNIT_EXPECT_EQ(test, magicmouse_mtp_scale_area(-10), 0);
	KUNIT_EXPECT_EQ(test, magicmouse_mtp_scale_area(S16_MIN), 0);
	KUNIT_EXPECT_EQ(test, magicmouse_mtp_scale_area(1200), 2400);
	KUNIT_EXPECT_EQ(test, magicmouse_mtp_scale_area(S16_MAX), 2 * S16_MAX);
}

static void test_touch_states_filtering(struct kunit *test)
{
	struct tp_finger f;
	u8 st;

	for (st = 0; st <= 7; st++) {
		f = make_finger(1, st, 2, 700, 700, 0);
		if (st == MAGICMOUSE_MTP_STATE_MAKE_TOUCH ||
		    st == MAGICMOUSE_MTP_STATE_TOUCHING)
			KUNIT_EXPECT_TRUE(test, magicmouse_mtp_on_surface(true, &f));
		else
			KUNIT_EXPECT_FALSE(test, magicmouse_mtp_on_surface(true, &f));
	}

	/* Zero and negative touch_major are always off the surface. */
	f = make_finger(1, MAGICMOUSE_MTP_STATE_TOUCHING, 2, 0, 700, 0);
	KUNIT_EXPECT_FALSE(test, magicmouse_mtp_on_surface(true, &f));
	KUNIT_EXPECT_FALSE(test, magicmouse_mtp_on_surface(false, &f));
	f = make_finger(1, MAGICMOUSE_MTP_STATE_TOUCHING, 2, -20, 700, 0);
	KUNIT_EXPECT_FALSE(test, magicmouse_mtp_on_surface(true, &f));
	KUNIT_EXPECT_FALSE(test, magicmouse_mtp_on_surface(false, &f));
}

static void test_palm_tool_area_and_path_reuse(struct kunit *test)
{
	const struct mtp_palm_config cfg = magicmouse_mtp_limits(0);
	DECLARE_BITMAP(landed, U8_MAX + 1) = {};
	DECLARE_BITMAP(palm_ids, U8_MAX + 1);
	DECLARE_BITMAP(palm_classed, U8_MAX + 1);
	struct tp_finger f;

	bitmap_zero(palm_ids, U8_MAX + 1);
	bitmap_zero(palm_classed, U8_MAX + 1);

	/* Small edge finger with hand class 7 or 12 stays a finger. */
	f = make_finger(4, MAGICMOUSE_MTP_STATE_TOUCHING, 12, 700, 850, 40);
	magicmouse_mtp_update_palms(cfg, palm_ids, palm_classed, landed, (const u8 *)&f, 1);
	magicmouse_mtp_update_palms(cfg, palm_ids, palm_classed, landed, (const u8 *)&f, 1);
	KUNIT_EXPECT_FALSE(test, test_bit(4, palm_ids));
	KUNIT_EXPECT_FALSE(test, magicmouse_mtp_excludes_click(palm_ids, palm_classed, 4));

	/* Resting palm (class 7, major 1800): excludes click on frame 1; marks palm on frame 2. */
	f = make_finger(5, MAGICMOUSE_MTP_STATE_MAKE_TOUCH, 7, 1200, 1800, 150);
	magicmouse_mtp_update_palms(cfg, palm_ids, palm_classed, landed, (const u8 *)&f, 1);
	KUNIT_EXPECT_FALSE(test, test_bit(5, palm_ids));
	KUNIT_EXPECT_TRUE(test, magicmouse_mtp_excludes_click(palm_ids, palm_classed, 5));

	f = make_finger(5, MAGICMOUSE_MTP_STATE_TOUCHING, 7, 1200, 1800, 150);
	magicmouse_mtp_update_palms(cfg, palm_ids, palm_classed, landed, (const u8 *)&f, 1);
	KUNIT_EXPECT_TRUE(test, test_bit(5, palm_ids));
	KUNIT_EXPECT_TRUE(test, magicmouse_mtp_excludes_click(palm_ids, palm_classed, 5));

	/* State 7 (OUT_OF_RANGE) clears palm mark so next-frame path ID reuse starts clean. */
	f = make_finger(5, MAGICMOUSE_MTP_STATE_OUT_OF_RANGE, 0, 0, 0, 0);
	magicmouse_mtp_update_palms(cfg, palm_ids, palm_classed, landed, (const u8 *)&f, 1);
	KUNIT_EXPECT_FALSE(test, test_bit(5, palm_ids));

	f = make_finger(5, MAGICMOUSE_MTP_STATE_MAKE_TOUCH, 2, 700, 800, 130);
	magicmouse_mtp_update_palms(cfg, palm_ids, palm_classed, landed, (const u8 *)&f, 1);
	KUNIT_EXPECT_FALSE(test, test_bit(5, palm_ids));
	KUNIT_EXPECT_FALSE(test, magicmouse_mtp_excludes_click(palm_ids, palm_classed, 5));

	/* A wide thumb alone is insufficient. Only a hand class can confirm. */
	f = make_finger(6, MAGICMOUSE_MTP_STATE_TOUCHING, 1, 700, 2400, 140);
	f.tool_minor = cpu_to_le16(1500);
	magicmouse_mtp_update_palms(cfg, palm_ids, palm_classed, landed, (const u8 *)&f, 1);
	KUNIT_EXPECT_FALSE(test, magicmouse_mtp_excludes_click(palm_ids, palm_classed, 6));
	f.unknown2 = cpu_to_le16(7);
	magicmouse_mtp_update_palms(cfg, palm_ids, palm_classed, landed, (const u8 *)&f, 1);
	KUNIT_EXPECT_FALSE(test, test_bit(6, palm_ids));
	magicmouse_mtp_update_palms(cfg, palm_ids, palm_classed, landed, (const u8 *)&f, 1);
	KUNIT_EXPECT_TRUE(test, test_bit(6, palm_ids));

	/* State 0 (idle slot) also clears stale palm state. */
	f = make_finger(6, MAGICMOUSE_MTP_STATE_NONE, 0, 0, 0, 0);
	magicmouse_mtp_update_palms(cfg, palm_ids, palm_classed, landed, (const u8 *)&f, 1);
	KUNIT_EXPECT_FALSE(test, test_bit(6, palm_ids));

	/* Empty frame clears all active palm bits; NULL records with count > 0 is ignored. */
	f = make_finger(7, MAGICMOUSE_MTP_STATE_TOUCHING, 7, 2400, 2400, 140);
	f.tool_minor = cpu_to_le16(1200);
	magicmouse_mtp_update_palms(cfg, palm_ids, palm_classed, landed, (const u8 *)&f, 1);
	KUNIT_EXPECT_TRUE(test, test_bit(7, palm_ids));
	magicmouse_mtp_update_palms(cfg, palm_ids, palm_classed, landed, NULL, 1);
	KUNIT_EXPECT_TRUE(test, test_bit(7, palm_ids));
	magicmouse_mtp_update_palms(cfg, palm_ids, palm_classed, landed, NULL, 0);
	KUNIT_EXPECT_FALSE(test, test_bit(7, palm_ids));
}

static void test_palm_class_flicker(struct kunit *test)
{
	const struct mtp_palm_config cfg = magicmouse_mtp_limits(0);
	DECLARE_BITMAP(landed, U8_MAX + 1) = {};
	DECLARE_BITMAP(palms, U8_MAX + 1) = {};
	DECLARE_BITMAP(classed, U8_MAX + 1) = {};
	struct tp_finger f;

	/* A finger can have a wide ellipse, then one hand-class report. */
	f = make_finger(1, MAGICMOUSE_MTP_STATE_TOUCHING, 2, 200, 2475, 80);
	f.tool_minor = cpu_to_le16(1300);
	magicmouse_mtp_update_palms(cfg, palms, classed, landed, (const u8 *)&f, 1);
	f.unknown2 = cpu_to_le16(7);
	magicmouse_mtp_update_palms(cfg, palms, classed, landed, (const u8 *)&f, 1);
	KUNIT_EXPECT_TRUE(test, magicmouse_mtp_excludes_click(palms, classed, 1));
	KUNIT_EXPECT_FALSE(test, test_bit(1, palms));
	f.unknown2 = cpu_to_le16(2);
	magicmouse_mtp_update_palms(cfg, palms, classed, landed, (const u8 *)&f, 1);
	KUNIT_EXPECT_FALSE(test, magicmouse_mtp_excludes_click(palms, classed, 1));

	/* The same class flicker at landing cannot take a light finger either. */
	magicmouse_mtp_update_palms(cfg, palms, classed, landed, NULL, 0);
	f.unknown2 = cpu_to_le16(7);
	magicmouse_mtp_update_palms(cfg, palms, classed, landed, (const u8 *)&f, 1);
	KUNIT_EXPECT_FALSE(test, test_bit(1, palms));
	KUNIT_EXPECT_TRUE(test, test_bit(1, classed));
	f.unknown2 = cpu_to_le16(2);
	magicmouse_mtp_update_palms(cfg, palms, classed, landed, (const u8 *)&f, 1);
	KUNIT_EXPECT_FALSE(test, magicmouse_mtp_excludes_click(palms, classed, 1));

	/* After lift, an independently broad contact can confirm at once. */
	magicmouse_mtp_update_palms(cfg, palms, classed, landed, NULL, 0);
	f.unknown2 = cpu_to_le16(7);
	f.touch_major = cpu_to_le16(680);
	magicmouse_mtp_update_palms(cfg, palms, classed, landed, (const u8 *)&f, 1);
	KUNIT_EXPECT_TRUE(test, test_bit(1, palms));
}

static void test_palm_approach_and_mixed_touch(struct kunit *test)
{
	const struct mtp_palm_config cfg = magicmouse_mtp_limits(0);
	DECLARE_BITMAP(landed, U8_MAX + 1) = {};
	DECLARE_BITMAP(palms, U8_MAX + 1);
	DECLARE_BITMAP(classed, U8_MAX + 1);
	struct tp_finger f[2];

	bitmap_zero(palms, U8_MAX + 1);
	bitmap_zero(classed, U8_MAX + 1);
	/* A light hand can be classified twice before landing. */
	f[0] = make_finger(3, MAGICMOUSE_MTP_STATE_HOVER, 13, 91, 1398, 0);
	f[0].tool_minor = cpu_to_le16(650);
	magicmouse_mtp_update_palms(cfg, palms, classed, landed, (const u8 *)f, 1);
	KUNIT_EXPECT_FALSE(test, test_bit(3, palms));
	magicmouse_mtp_update_palms(cfg, palms, classed, landed, (const u8 *)f, 1);
	KUNIT_EXPECT_FALSE(test, magicmouse_mtp_on_surface(true, f));
	KUNIT_EXPECT_TRUE(test, test_bit(3, palms));

	/* Preserve the palm through a class flicker alongside a flat thumb. */
	f[0] = make_finger(3, MAGICMOUSE_MTP_STATE_MAKE_TOUCH, 2, 150, 980, 130);
	f[1] = make_finger(9, MAGICMOUSE_MTP_STATE_TOUCHING, 1, 700, 2100, 40);
	magicmouse_mtp_update_palms(cfg, palms, classed, landed, (const u8 *)f, 2);
	KUNIT_EXPECT_TRUE(test, magicmouse_mtp_excludes_click(palms, classed, 3));
	KUNIT_EXPECT_FALSE(test, magicmouse_mtp_excludes_click(palms, classed, 9));

	magicmouse_mtp_update_palms(cfg, palms, classed, landed, (const u8 *)f, 0);
	f[0] = make_finger(3, MAGICMOUSE_MTP_STATE_MAKE_TOUCH, 7, 180, 1200, 10);
	magicmouse_mtp_update_palms(cfg, palms, classed, landed, (const u8 *)f, 1);
	KUNIT_EXPECT_FALSE(test, test_bit(3, palms));
}

static void test_palm_split_contact(struct kunit *test)
{
	const struct mtp_palm_config cfg = magicmouse_mtp_limits(0);
	DECLARE_BITMAP(landed, U8_MAX + 1) = {};
	DECLARE_BITMAP(palms, U8_MAX + 1) = {};
	DECLARE_BITMAP(classed, U8_MAX + 1) = {};
	struct tp_finger f[4];

	/* Establish a palm, then put it last in the next frame. */
	f[3] = make_finger(1, MAGICMOUSE_MTP_STATE_TOUCHING, 7, 1303, 2852, 748);
	f[3].tool_minor = cpu_to_le16(1940);
	magicmouse_mtp_update_palms(cfg, palms, classed, landed, (const u8 *)&f[3], 1);
	KUNIT_ASSERT_TRUE(test, test_bit(1, palms));

	/* One-frame brush, a finger with a hand class and a wide thumb. */
	f[0] = make_finger(4, MAGICMOUSE_MTP_STATE_MAKE_TOUCH, 6, 254, 1836, 35);
	f[0].tool_minor = cpu_to_le16(1178);
	f[1] = make_finger(5, MAGICMOUSE_MTP_STATE_MAKE_TOUCH, 6, 173, 1144, 61);
	f[1].tool_minor = cpu_to_le16(878);
	f[2] = make_finger(6, MAGICMOUSE_MTP_STATE_MAKE_TOUCH, 1, 700, 2368, 100);
	f[2].tool_minor = cpu_to_le16(1600);
	magicmouse_mtp_update_palms(cfg, palms, classed, landed, (const u8 *)f, 4);
	KUNIT_EXPECT_TRUE(test, test_bit(4, palms));
	KUNIT_EXPECT_FALSE(test, magicmouse_mtp_excludes_click(palms, classed, 5));
	KUNIT_EXPECT_FALSE(test, magicmouse_mtp_excludes_click(palms, classed, 6));

	/* A palm that left or is lifting cannot confirm a new contact. */
	f[0].unknown1 = cpu_to_le16((MAGICMOUSE_MTP_STATE_MAKE_TOUCH << 8) | 7);
	f[3].unknown1 = cpu_to_le16((MAGICMOUSE_MTP_STATE_BREAK_TOUCH << 8) | 1);
	magicmouse_mtp_update_palms(cfg, palms, classed, landed, (const u8 *)f, 4);
	KUNIT_EXPECT_FALSE(test, test_bit(7, palms));
	KUNIT_EXPECT_TRUE(test, test_bit(7, classed));

	/* No supporting palm remains when the next brush arrives. */
	f[0].unknown1 = cpu_to_le16((MAGICMOUSE_MTP_STATE_MAKE_TOUCH << 8) | 8);
	magicmouse_mtp_update_palms(cfg, palms, classed, landed, (const u8 *)f, 2);
	KUNIT_EXPECT_FALSE(test, test_bit(8, palms));
	KUNIT_EXPECT_TRUE(test, test_bit(8, classed));
}

static void test_unconfigured_pad(struct kunit *test)
{
	const struct mtp_palm_config cfg = magicmouse_mtp_limits(0);
	enum mtp_path_mode paths = MTP_PATH_UNDECIDED;
	DECLARE_BITMAP(landed, U8_MAX + 1) = {};
	DECLARE_BITMAP(palms, U8_MAX + 1);
	DECLARE_BITMAP(classed, U8_MAX + 1);
	struct tp_finger f[2];

	bitmap_zero(palms, U8_MAX + 1);
	bitmap_zero(classed, U8_MAX + 1);
	f[0] = make_finger(0, MAGICMOUSE_MTP_STATE_MAKE_TOUCH, 7, 750, 1400, 200);
	/* A narrow finger can have a large tool and repeated hand class. */
	f[1] = make_finger(1, MAGICMOUSE_MTP_STATE_TOUCHING, 7, 115, 2475, 20);
	KUNIT_ASSERT_TRUE(test, magicmouse_mtp_select_paths(&paths, false, f, 2));
	KUNIT_EXPECT_EQ(test, paths, MTP_PATH_ID);
	magicmouse_mtp_update_palms(cfg, palms, classed, landed, (const u8 *)f, 2);
	KUNIT_EXPECT_FALSE(test, test_bit(0, palms));
	KUNIT_EXPECT_TRUE(test, magicmouse_mtp_excludes_click(palms, classed, 0));
	KUNIT_EXPECT_FALSE(test, magicmouse_mtp_excludes_click(palms, classed, 1));
	magicmouse_mtp_update_palms(cfg, palms, classed, landed, (const u8 *)f, 2);
	KUNIT_EXPECT_TRUE(test, magicmouse_mtp_excludes_click(palms, classed, 0));
	KUNIT_EXPECT_FALSE(test, test_bit(1, palms));

	/* Reject a duplicate mid-sequence without swapping slots or losing a palm. */
	f[1] = f[0];
	KUNIT_EXPECT_FALSE(test, magicmouse_mtp_select_paths(&paths, false, f, 2));
	KUNIT_EXPECT_EQ(test, paths, MTP_PATH_ID);
	f[0] = make_finger(0, MAGICMOUSE_MTP_STATE_TOUCHING, 1, 100, 400, 0);
	KUNIT_ASSERT_TRUE(test, magicmouse_mtp_select_paths(&paths, false, f, 1));
	magicmouse_mtp_update_palms(cfg, palms, classed, landed, (const u8 *)f, 1);
	KUNIT_EXPECT_TRUE(test, test_bit(0, palms));
	KUNIT_ASSERT_TRUE(test, magicmouse_mtp_select_paths(&paths, false, f, 0));
	KUNIT_EXPECT_EQ(test, paths, MTP_PATH_UNDECIDED);
	magicmouse_mtp_update_palms(cfg, palms, classed, landed, (const u8 *)f, 0);
	KUNIT_EXPECT_FALSE(test, test_bit(0, palms));

	f[0] = make_finger(2, 0, 0, 180, 400, 40);
	KUNIT_ASSERT_TRUE(test, magicmouse_mtp_select_paths(&paths, false, f, 1));
	KUNIT_EXPECT_EQ(test, paths, MTP_PATH_POSITION);
	f[0] = make_finger(2, MAGICMOUSE_MTP_STATE_TOUCHING, 1, 180, 400, 40);
	KUNIT_ASSERT_TRUE(test, magicmouse_mtp_select_paths(&paths, false, f, 1));
	KUNIT_EXPECT_EQ(test, paths, MTP_PATH_POSITION);
}

static void test_contact_class_capabilities(struct kunit *test)
{
	const struct mtp_palm_config cfg = magicmouse_mtp_limits(0);
	enum mtp_path_mode paths = MTP_PATH_UNDECIDED;
	struct tp_finger f[2];

	KUNIT_EXPECT_EQ(test, magicmouse_mtp_palm_signal(&cfg, 13, 1527, 760, 201, true),
			MTP_PALM_CANDIDATE);
	KUNIT_EXPECT_EQ(test, magicmouse_mtp_palm_signal(&cfg, 9, 1527, 760, 900, true),
			MTP_PALM_CLEAR);
	KUNIT_EXPECT_EQ(test, magicmouse_mtp_palm_signal(&cfg, 7, 1020, 0, 680, true),
			MTP_PALM_CANDIDATE);
	KUNIT_EXPECT_EQ(test, magicmouse_mtp_palm_signal(&cfg, 7, 1020, 0, 679, true),
			MTP_PALM_CLEAR);
	KUNIT_EXPECT_EQ(test, magicmouse_mtp_palm_signal(&cfg, 7, 1019, 0, 680, true),
			MTP_PALM_CLEAR);

	/* Declared states take precedence over stale axes in idle records. */
	f[0] = make_finger(1, 0, 0, 200, 800, 0);
	f[1] = make_finger(1, 4, 7, 200, 1600, 0);
	KUNIT_ASSERT_TRUE(test, magicmouse_mtp_select_paths(&paths, true, f, 2));
	KUNIT_EXPECT_EQ(test, paths, MTP_PATH_ID);
	f[0] = f[1];
	KUNIT_EXPECT_FALSE(test, magicmouse_mtp_select_paths(&paths, true, f, 2));
}

static void test_mtp_hand_ellipse(struct kunit *test)
{
	const struct mtp_palm_config cfg = magicmouse_mtp_limits(100);
	const struct mtp_palm_config metric = magicmouse_mtp_limits(200);
	const struct mtp_palm_config large = magicmouse_mtp_limits(S16_MAX);

	/* A light class-12 brush at first contact and the same tool at twice the scale. */
	KUNIT_EXPECT_EQ(test, magicmouse_mtp_palm_signal(&cfg, 12, 1690, 690, 173, true),
			MTP_PALM_CONFIRMED);
	KUNIT_EXPECT_EQ(test, magicmouse_mtp_palm_signal(&metric, 12, 1690, 690, 173, true),
			MTP_PALM_CLEAR);
	KUNIT_EXPECT_EQ(test, magicmouse_mtp_palm_signal(&metric, 12, 3380, 1380, 173, true),
			MTP_PALM_CONFIRMED);
	KUNIT_EXPECT_EQ(test, magicmouse_mtp_palm_signal(&large, 7, 32767, 32767, 800, true),
			MTP_PALM_CLEAR);

	/* Strict major limit, inclusive area limit and signed or absent minor. */
	KUNIT_EXPECT_EQ(test, magicmouse_mtp_palm_signal(&cfg, 7, 1200, 1200, 173, true),
			MTP_PALM_CLEAR);
	KUNIT_EXPECT_EQ(test, magicmouse_mtp_palm_signal(&cfg, 7, 1445, 720, 173, true),
			MTP_PALM_CONFIRMED);
	KUNIT_EXPECT_EQ(test, magicmouse_mtp_palm_signal(&cfg, 7, 1445, 719, 173, true),
			MTP_PALM_CANDIDATE);
	KUNIT_EXPECT_EQ(test, magicmouse_mtp_palm_signal(&cfg, 7, 2475, -1, 115, true),
			MTP_PALM_CLEAR);
	KUNIT_EXPECT_EQ(test, magicmouse_mtp_palm_signal(&cfg, 7, 2475, 300, 115, true),
			MTP_PALM_CLEAR);

	/* No first-frame shortcut for hover, a thumb or an established contact. */
	KUNIT_EXPECT_EQ(test, magicmouse_mtp_palm_signal(&cfg, 12, 1690, 690, 173, false),
			MTP_PALM_CANDIDATE);
	KUNIT_EXPECT_EQ(test, magicmouse_mtp_palm_signal(&cfg, 1, 2368, 1900, 700, true),
			MTP_PALM_CLEAR);
	KUNIT_EXPECT_EQ(test, magicmouse_mtp_palm_signal(&cfg, 7, 1445, 510, 173, true),
			MTP_PALM_CANDIDATE);
}

static void test_mtp_ellipse_and_debounce(struct kunit *test)
{
	const struct mtp_palm_config cfg = magicmouse_mtp_limits(100);
	DECLARE_BITMAP(landed, U8_MAX + 1) = {};
	DECLARE_BITMAP(palms, U8_MAX + 1) = {};
	DECLARE_BITMAP(classed, U8_MAX + 1) = {};
	struct tp_finger f[2];

	/* One wide ellipse, one thin ellipse with a broad surface patch. */
	f[0] = make_finger(5, MAGICMOUSE_MTP_STATE_MAKE_TOUCH, 12, 173, 1690, 0);
	f[0].tool_minor = cpu_to_le16(690);
	f[1] = make_finger(8, MAGICMOUSE_MTP_STATE_MAKE_TOUCH, 12, 740, 1690, 0);
	f[1].tool_minor = cpu_to_le16(400);
	magicmouse_mtp_update_palms(cfg, palms, classed, landed, (const u8 *)f, 2);
	KUNIT_EXPECT_TRUE(test, test_bit(5, palms));
	KUNIT_EXPECT_FALSE(test, test_bit(8, palms));
	KUNIT_EXPECT_TRUE(test, test_bit(8, classed));

	/* Reorder records. The first mark sticks and the second matures. */
	f[0] = make_finger(8, MAGICMOUSE_MTP_STATE_TOUCHING, 12, 740, 1690, 0);
	f[0].tool_minor = cpu_to_le16(400);
	f[1] = make_finger(5, MAGICMOUSE_MTP_STATE_TOUCHING, 2, 155, 900, 0);
	magicmouse_mtp_update_palms(cfg, palms, classed, landed, (const u8 *)f, 2);
	KUNIT_EXPECT_TRUE(test, test_bit(5, palms));
	KUNIT_EXPECT_TRUE(test, test_bit(8, palms));

	magicmouse_mtp_update_palms(cfg, palms, classed, landed, NULL, 0);
	KUNIT_EXPECT_TRUE(test, bitmap_empty(palms, U8_MAX + 1));
	KUNIT_EXPECT_TRUE(test, bitmap_empty(classed, U8_MAX + 1));
}

static struct kunit_case magicmouse_mtp_test_cases[] = {
	KUNIT_CASE(test_unconfigured_pad),
	KUNIT_CASE(test_palm_split_contact),
	KUNIT_CASE(test_palm_approach_and_mixed_touch),
	KUNIT_CASE(test_parse_dimensions_j713_and_invalid),
	KUNIT_CASE(test_validate_report_bounds),
	KUNIT_CASE(test_pressure_clamp_and_overflow),
	KUNIT_CASE(test_touch_states_filtering),
	KUNIT_CASE(test_palm_tool_area_and_path_reuse),
	KUNIT_CASE(test_palm_class_flicker),
	KUNIT_CASE(test_contact_class_capabilities),
	KUNIT_CASE(test_mtp_hand_ellipse),
	KUNIT_CASE(test_mtp_ellipse_and_debounce),
	{}
};

static struct kunit_suite magicmouse_mtp_test_suite = {
	.name = "hid-magicmouse-mtp",
	.test_cases = magicmouse_mtp_test_cases,
};

kunit_test_suite(magicmouse_mtp_test_suite);

MODULE_DESCRIPTION("KUnit tests for hid-magicmouse MTP protocol and palm rules");
MODULE_LICENSE("GPL");
