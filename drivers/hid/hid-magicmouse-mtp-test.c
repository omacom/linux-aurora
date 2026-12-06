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
	const struct mtp_palm_config cfg = {
		.mode = MTP_PALM_TOOL_AREA,
		.touch_states = true,
		.class_tool_major = 1200,
		.large_tool_major = 2200,
	};
	DECLARE_BITMAP(palm_ids, U8_MAX + 1);
	DECLARE_BITMAP(palm_classed, U8_MAX + 1);
	struct tp_finger f;

	bitmap_zero(palm_ids, U8_MAX + 1);
	bitmap_zero(palm_classed, U8_MAX + 1);

	/* Small edge finger with hand class 7 or 12 stays a finger. */
	f = make_finger(4, MAGICMOUSE_MTP_STATE_TOUCHING, 12, 700, 850, 40);
	magicmouse_mtp_update_palms(&cfg, palm_ids, palm_classed, (const u8 *)&f, 1);
	magicmouse_mtp_update_palms(&cfg, palm_ids, palm_classed, (const u8 *)&f, 1);
	KUNIT_EXPECT_FALSE(test, test_bit(4, palm_ids));
	KUNIT_EXPECT_FALSE(test, magicmouse_mtp_excludes_click(&cfg, palm_ids, &f));

	/* Resting palm (class 7, major 1800): excludes click on frame 1; marks palm on frame 2. */
	f = make_finger(5, MAGICMOUSE_MTP_STATE_MAKE_TOUCH, 7, 1200, 1800, 150);
	magicmouse_mtp_update_palms(&cfg, palm_ids, palm_classed, (const u8 *)&f, 1);
	KUNIT_EXPECT_FALSE(test, test_bit(5, palm_ids));
	KUNIT_EXPECT_TRUE(test, magicmouse_mtp_excludes_click(&cfg, palm_ids, &f));

	f = make_finger(5, MAGICMOUSE_MTP_STATE_TOUCHING, 7, 1200, 1800, 150);
	magicmouse_mtp_update_palms(&cfg, palm_ids, palm_classed, (const u8 *)&f, 1);
	KUNIT_EXPECT_TRUE(test, test_bit(5, palm_ids));
	KUNIT_EXPECT_TRUE(test, magicmouse_mtp_excludes_click(&cfg, palm_ids, &f));

	/* State 7 (OUT_OF_RANGE) clears palm mark so next-frame path ID reuse starts clean. */
	f = make_finger(5, MAGICMOUSE_MTP_STATE_OUT_OF_RANGE, 0, 0, 0, 0);
	magicmouse_mtp_update_palms(&cfg, palm_ids, palm_classed, (const u8 *)&f, 1);
	KUNIT_EXPECT_FALSE(test, test_bit(5, palm_ids));

	f = make_finger(5, MAGICMOUSE_MTP_STATE_MAKE_TOUCH, 2, 700, 800, 130);
	magicmouse_mtp_update_palms(&cfg, palm_ids, palm_classed, (const u8 *)&f, 1);
	KUNIT_EXPECT_FALSE(test, test_bit(5, palm_ids));
	KUNIT_EXPECT_FALSE(test, magicmouse_mtp_excludes_click(&cfg, palm_ids, &f));

	/* Large unclassed contact (>2200) is not marked in hover (state 1), marked on surface. */
	f = make_finger(6, MAGICMOUSE_MTP_STATE_START, 1, 2400, 2400, 0);
	magicmouse_mtp_update_palms(&cfg, palm_ids, palm_classed, (const u8 *)&f, 1);
	KUNIT_EXPECT_FALSE(test, test_bit(6, palm_ids));

	f = make_finger(6, MAGICMOUSE_MTP_STATE_TOUCHING, 2, 2400, 2400, 140);
	magicmouse_mtp_update_palms(&cfg, palm_ids, palm_classed, (const u8 *)&f, 1);
	KUNIT_EXPECT_TRUE(test, test_bit(6, palm_ids));
	KUNIT_EXPECT_TRUE(test, magicmouse_mtp_excludes_click(&cfg, palm_ids, &f));

	/* State 0 (idle slot) also clears stale palm state. */
	f = make_finger(6, MAGICMOUSE_MTP_STATE_NONE, 0, 0, 0, 0);
	magicmouse_mtp_update_palms(&cfg, palm_ids, palm_classed, (const u8 *)&f, 1);
	KUNIT_EXPECT_FALSE(test, test_bit(6, palm_ids));

	/* Empty frame clears all active palm bits; NULL records with count > 0 is ignored. */
	f = make_finger(7, MAGICMOUSE_MTP_STATE_TOUCHING, 2, 2400, 2400, 140);
	magicmouse_mtp_update_palms(&cfg, palm_ids, palm_classed, (const u8 *)&f, 1);
	KUNIT_EXPECT_TRUE(test, test_bit(7, palm_ids));
	magicmouse_mtp_update_palms(&cfg, palm_ids, palm_classed, NULL, 1);
	KUNIT_EXPECT_TRUE(test, test_bit(7, palm_ids));
	magicmouse_mtp_update_palms(&cfg, palm_ids, palm_classed, NULL, 0);
	KUNIT_EXPECT_FALSE(test, test_bit(7, palm_ids));
}

static void test_palm_classes_and_debounce_modes(struct kunit *test)
{
	/* J616s DT rule: apple,palm-classes + class floor 2475 (no large floor). */
	const struct mtp_palm_config j616s = {
		.mode = MTP_PALM_CLASSES,
		.touch_states = false,
		.class_tool_major = 2475,
		.large_tool_major = 0,
	};
	/* J813 DT rule: apple,palm-debounce. */
	const struct mtp_palm_config j813 = {
		.mode = MTP_PALM_DEBOUNCE,
		.touch_states = true,
	};
	DECLARE_BITMAP(palm_ids, U8_MAX + 1);
	DECLARE_BITMAP(palm_classed, U8_MAX + 1);
	struct tp_finger f;

	bitmap_zero(palm_ids, U8_MAX + 1);
	bitmap_zero(palm_classed, U8_MAX + 1);

	/* J616s finger at tool_major=2000 with class flicker 7 must NOT be flagged (< 2475). */
	f = make_finger(1, 4, 7, 200, 2000, 80);
	magicmouse_mtp_update_palms(&j616s, palm_ids, palm_classed, (const u8 *)&f, 1);
	KUNIT_EXPECT_FALSE(test, test_bit(1, palm_ids));
	KUNIT_EXPECT_FALSE(test, magicmouse_mtp_excludes_click(&j616s, palm_ids, &f));

	/* J616s palm at tool_major=2600 with class 7 IS flagged and excluded from click. */
	f = make_finger(2, 4, 7, 2000, 2600, 150);
	magicmouse_mtp_update_palms(&j616s, palm_ids, palm_classed, (const u8 *)&f, 1);
	KUNIT_EXPECT_TRUE(test, test_bit(2, palm_ids));
	KUNIT_EXPECT_TRUE(test, magicmouse_mtp_excludes_click(&j616s, palm_ids, &f));

	/* J813 debounce: 1st report does not flag/block click; 2nd consecutive flags both. */
	bitmap_zero(palm_ids, U8_MAX + 1);
	bitmap_zero(palm_classed, U8_MAX + 1);
	f = make_finger(3, MAGICMOUSE_MTP_STATE_TOUCHING, 7, 1000, 1500, 130);
	magicmouse_mtp_update_palms(&j813, palm_ids, palm_classed, (const u8 *)&f, 1);
	KUNIT_EXPECT_FALSE(test, test_bit(3, palm_ids));
	KUNIT_EXPECT_FALSE(test, magicmouse_mtp_excludes_click(&j813, palm_ids, &f));

	magicmouse_mtp_update_palms(&j813, palm_ids, palm_classed, (const u8 *)&f, 1);
	KUNIT_EXPECT_TRUE(test, test_bit(3, palm_ids));
	KUNIT_EXPECT_TRUE(test, magicmouse_mtp_excludes_click(&j813, palm_ids, &f));
}

static struct kunit_case magicmouse_mtp_test_cases[] = {
	KUNIT_CASE(test_parse_dimensions_j713_and_invalid),
	KUNIT_CASE(test_validate_report_bounds),
	KUNIT_CASE(test_pressure_clamp_and_overflow),
	KUNIT_CASE(test_touch_states_filtering),
	KUNIT_CASE(test_palm_tool_area_and_path_reuse),
	KUNIT_CASE(test_palm_classes_and_debounce_modes),
	{}
};

static struct kunit_suite magicmouse_mtp_test_suite = {
	.name = "hid-magicmouse-mtp",
	.test_cases = magicmouse_mtp_test_cases,
};

kunit_test_suite(magicmouse_mtp_test_suite);

MODULE_DESCRIPTION("KUnit tests for hid-magicmouse MTP protocol and palm rules");
MODULE_LICENSE("GPL");
