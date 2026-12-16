// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Rules of the capture indicator surface, and the outline it draws. The
 * same file builds as a KUnit suite in the kernel and as a plain program
 * (-DDCP_IND_USERSPACE):
 *   gcc -DDCP_IND_USERSPACE -I. -o ind-test dcp-indicator-test.c && ./ind-test
 */
#ifdef DCP_IND_USERSPACE
#include "tests/kunit-shim.h"
#else
#include <kunit/test.h>
#include <linux/module.h>
#endif

#include "dcp-indicator.h"
#include "dcp-privacy-render.h"

#define CAM DCP_PRIVACY_CAMERA
#define MIC DCP_PRIVACY_HQ_MIC
#define RAW DCP_PRIVACY_RAW_MIC

/* dot draws the dot on every class; outline its own outline; auto defaults notch to dot. */
static void indicator_shape_per_panel_class(struct kunit *test)
{
	KUNIT_EXPECT_EQ(test, dcp_ind_shape(DCP_IND_STYLE_AUTO, DCP_IND_PANEL_NOTCH),
			DCP_IND_SHAPE_DOT);
	KUNIT_EXPECT_EQ(test, dcp_ind_shape(DCP_IND_STYLE_OUTLINE, DCP_IND_PANEL_NOTCH),
			DCP_IND_SHAPE_OUTLINE);
	KUNIT_EXPECT_EQ(test, dcp_ind_shape(DCP_IND_STYLE_DOT, DCP_IND_PANEL_NOTCH),
			DCP_IND_SHAPE_DOT);

	KUNIT_EXPECT_EQ(test, dcp_ind_shape(DCP_IND_STYLE_AUTO, DCP_IND_PANEL_PILL),
			DCP_IND_SHAPE_OUTLINE);
	KUNIT_EXPECT_EQ(test, dcp_ind_shape(DCP_IND_STYLE_OUTLINE, DCP_IND_PANEL_PILL),
			DCP_IND_SHAPE_OUTLINE);
	KUNIT_EXPECT_EQ(test, dcp_ind_shape(DCP_IND_STYLE_DOT, DCP_IND_PANEL_PILL),
			DCP_IND_SHAPE_DOT);

	KUNIT_EXPECT_EQ(test, dcp_ind_shape(DCP_IND_STYLE_AUTO, DCP_IND_PANEL_BASIC),
			DCP_IND_SHAPE_OUTLINE);
	KUNIT_EXPECT_EQ(test, dcp_ind_shape(DCP_IND_STYLE_OUTLINE, DCP_IND_PANEL_BASIC),
			DCP_IND_SHAPE_OUTLINE);
	KUNIT_EXPECT_EQ(test, dcp_ind_shape(DCP_IND_STYLE_DOT, DCP_IND_PANEL_BASIC),
			DCP_IND_SHAPE_DOT);
}

/* An image serves only the request and shape it was drawn for. */
static void indicator_image_matches_request(struct kunit *test)
{
	struct dcp_ind_presentation want = { .gen = 7, .mask = CAM, .shape = DCP_IND_SHAPE_DOT };
	struct dcp_ind_presentation have = want;

	KUNIT_EXPECT_TRUE(test, dcp_ind_image_current(have, want));
	have.gen = 6;
	KUNIT_EXPECT_FALSE(test, dcp_ind_image_current(have, want));
	have = want;
	have.mask = CAM | MIC;
	KUNIT_EXPECT_FALSE(test, dcp_ind_image_current(have, want));
	have = want;
	have.shape = DCP_IND_SHAPE_OUTLINE;
	KUNIT_EXPECT_FALSE(test, dcp_ind_image_current(have, want));
	/* Nothing wanted: no image is current. */
	have = want = (struct dcp_ind_presentation){};
	KUNIT_EXPECT_FALSE(test, dcp_ind_image_current(have, want));
}

/* A modeset to another size or notch offset needs a new image. */
static void indicator_geometry_change_redraws(struct kunit *test)
{
	struct dcp_ind_geometry a = { 3024, 1890, 74, true };
	struct dcp_ind_geometry b = a;

	KUNIT_EXPECT_TRUE(test, dcp_ind_same_geometry(a, b));
	b.scanout_y = 0;
	KUNIT_EXPECT_FALSE(test, dcp_ind_same_geometry(a, b));
	b = a;
	b.mode_width = 1512;
	KUNIT_EXPECT_FALSE(test, dcp_ind_same_geometry(a, b));
	b = a;
	b.premultiplied = false;
	KUNIT_EXPECT_FALSE(test, dcp_ind_same_geometry(a, b));
}

/* The slot is cleared only when an old image is up and the swap has none. */
static void indicator_slot_clears_only_a_shown_image(struct kunit *test)
{
	KUNIT_EXPECT_FALSE(test, dcp_ind_slot_clears(true, true));
	KUNIT_EXPECT_FALSE(test, dcp_ind_slot_clears(true, false));
	KUNIT_EXPECT_TRUE(test, dcp_ind_slot_clears(false, true));
	KUNIT_EXPECT_FALSE(test, dcp_ind_slot_clears(false, false));
}

/* A present confirms the generation it carried; an empty slot confirms nothing. */
static void indicator_present_reports_its_generation(struct kunit *test)
{
	struct dcp_ind_presentation shown = { .gen = 12, .mask = CAM | RAW };

	KUNIT_EXPECT_EQ(test, dcp_ind_confirms(shown), 12);
	shown.mask = 0;
	KUNIT_EXPECT_EQ(test, dcp_ind_confirms(shown), 0);
}

/* Static: every image is drawn at full brightness, the backing opaque. */
static void indicator_drawn_at_full_brightness(struct kunit *test)
{
	const struct dcp_privacy_rect pill = { 1453, 16, 118, 64, 32, 32 };
	struct dcp_privacy_layout g;
	unsigned int px;
	int x, y;

	KUNIT_EXPECT_TRUE(test, dcp_privacy_layout(3024, 1986, 0, 96, &pill, &g));
	x = g.aperture.x + pill.width / 2;
	y = g.aperture.y;
	px = dcp_privacy_pixel(&g, CAM, x, y - 1, 255, true);
	KUNIT_EXPECT_EQ(test, px >> 24, 255);
	KUNIT_EXPECT_TRUE(test, (px & 0xffffff) > 0);
}

static void privacy_layout_tracks_scanout(struct kunit *test)
{
	const struct dcp_privacy_rect notch = { 1125, 0, 310, 58, 0, 20 };
	struct dcp_privacy_layout g;

	KUNIT_EXPECT_TRUE(test, dcp_privacy_layout(2560, 1664, 0, 64, &notch, &g));
	KUNIT_EXPECT_FALSE(test, g.bar);
	KUNIT_EXPECT_EQ(test, g.y, 0);
	KUNIT_EXPECT_TRUE(test, g.aperture.y < 0);
	KUNIT_EXPECT_EQ(test, g.x + g.aperture.x, notch.x);
	KUNIT_EXPECT_EQ(test, g.aperture.y + g.aperture.height, notch.height);

	KUNIT_EXPECT_TRUE(test, dcp_privacy_layout(2560, 1600, 64, 64, &notch, &g));
	KUNIT_EXPECT_TRUE(test, g.bar);
	KUNIT_EXPECT_EQ(test, g.y + g.aperture.y, 0);
	KUNIT_EXPECT_EQ(test, g.x + g.aperture.x, notch.x);
	KUNIT_EXPECT_EQ(test, g.aperture.width, notch.width);
	KUNIT_EXPECT_EQ(test, g.height, DCP_PRIVACY_MIN_SURFACE);

	KUNIT_EXPECT_TRUE(test, dcp_privacy_layout(2408, 1506, 0, 0, NULL, &g));
	KUNIT_EXPECT_TRUE(test, g.bar);
	KUNIT_EXPECT_EQ(test, 2 * (g.x + g.aperture.x) + g.aperture.width, 2408);
	KUNIT_EXPECT_TRUE(test, dcp_privacy_layout(2560, 1664, 0, 64, NULL, &g));
	KUNIT_EXPECT_EQ(test, g.y + g.aperture.y, 64);
	KUNIT_EXPECT_FALSE(test, dcp_privacy_layout(2560, 1600, 32, 64, &notch, &g));
	KUNIT_EXPECT_FALSE(test, dcp_privacy_layout(1280, 768, 0, 64, &notch, &g));
}

static void privacy_colours_blend_only_at_the_seams(struct kunit *test)
{
	const int unit = DCP_PRIVACY_UNIT, width = 300 * DCP_PRIVACY_UNIT;
	unsigned int mask = DCP_PRIVACY_HQ_MIC | DCP_PRIVACY_CAMERA;
	unsigned int centre = dcp_privacy_rgb_mix(DCP_PRIVACY_RED, DCP_PRIVACY_GREEN, 128);

	/* A 300-pixel path blends across 27 pixels centred on the split. */
	KUNIT_EXPECT_EQ(test, dcp_privacy_colour(mask, 136 * unit, width, false),
			DCP_PRIVACY_RED);
	KUNIT_EXPECT_TRUE(test, dcp_privacy_colour(mask, 137 * unit, width, false) !=
			  DCP_PRIVACY_RED);
	KUNIT_EXPECT_EQ(test, dcp_privacy_colour(mask, 150 * unit, width, false), centre);
	KUNIT_EXPECT_TRUE(test, dcp_privacy_colour(mask, 163 * unit, width, false) !=
			  DCP_PRIVACY_GREEN);
	KUNIT_EXPECT_EQ(test, dcp_privacy_colour(mask, 164 * unit, width, false),
			DCP_PRIVACY_GREEN);

	mask |= DCP_PRIVACY_RAW_MIC;
	KUNIT_EXPECT_EQ(test, dcp_privacy_colour(mask, 93 * unit, width, false),
			DCP_PRIVACY_RED);
	KUNIT_EXPECT_TRUE(test, dcp_privacy_colour(mask, 100 * unit, width, false) !=
			  DCP_PRIVACY_ORANGE);
	KUNIT_EXPECT_EQ(test, dcp_privacy_colour(mask, 107 * unit, width, false),
			DCP_PRIVACY_ORANGE);
	KUNIT_EXPECT_EQ(test, dcp_privacy_colour(mask, 193 * unit, width, false),
			DCP_PRIVACY_ORANGE);
	KUNIT_EXPECT_TRUE(test, dcp_privacy_colour(mask, 200 * unit, width, false) !=
			  DCP_PRIVACY_GREEN);
	KUNIT_EXPECT_EQ(test, dcp_privacy_colour(mask, 207 * unit, width, false),
			DCP_PRIVACY_GREEN);
	KUNIT_EXPECT_EQ(test, dcp_privacy_colour(DCP_PRIVACY_HQ_MIC, 0, width, false), 0xcf5665U);
	KUNIT_EXPECT_EQ(test, dcp_privacy_colour(DCP_PRIVACY_RAW_MIC, 0, width, false), 0xd98847U);
	KUNIT_EXPECT_EQ(test, dcp_privacy_colour(DCP_PRIVACY_CAMERA, 0, width, false), 0x5fc481U);
}

static void privacy_closed_outline_blends_across_the_join(struct kunit *test)
{
	const struct dcp_privacy_rect pill = { 1453, 16, 118, 64, 32, 32 };
	const int unit = DCP_PRIVACY_UNIT;
	unsigned int mask = DCP_PRIVACY_HQ_MIC | DCP_PRIVACY_CAMERA;
	unsigned int join = dcp_privacy_rgb_mix(DCP_PRIVACY_GREEN, DCP_PRIVACY_RED, 128);
	struct dcp_privacy_layout g;
	int x, top, left, length, blend;

	KUNIT_ASSERT_EQ(test, dcp_privacy_layout(3024, 1986, 0, 96, &pill, &g), true);
	KUNIT_EXPECT_TRUE(test, g.closed);
	x = (g.aperture.x + pill.width / 2) * unit;
	top = g.aperture.y * unit;
	left = g.aperture.x * unit;
	length = 2 * g.half_length;
	blend = length * 9 / 400;
	KUNIT_EXPECT_EQ(test, dcp_privacy_outline_position(&g, x, top), 0);
	KUNIT_EXPECT_EQ(test, dcp_privacy_outline_position(&g, x, top + pill.height * unit),
			g.half_length);
	KUNIT_EXPECT_EQ(test, dcp_privacy_outline_position(&g, left, g.side_start),
			g.top_flat + g.top_arc);
	KUNIT_EXPECT_EQ(test, dcp_privacy_colour(mask, 0, length, true), join);
	KUNIT_EXPECT_EQ(test, dcp_privacy_colour(mask, length, length, true), join);
	KUNIT_EXPECT_EQ(test, dcp_privacy_colour(mask, blend, length, true), DCP_PRIVACY_RED);
	KUNIT_EXPECT_EQ(test, dcp_privacy_colour(mask, length - blend, length, true),
			DCP_PRIVACY_GREEN);
	KUNIT_EXPECT_EQ(test, dcp_privacy_arc_offset(16, 16, 100), 50);
}

static void privacy_blend_budget_is_shared_by_all_joins(struct kunit *test)
{
	const int length = 300 * DCP_PRIVACY_UNIT;
	unsigned int count, closed;

	for (count = 2; count <= 3; count++) {
		unsigned int mask = DCP_PRIVACY_HQ_MIC | DCP_PRIVACY_CAMERA;

		if (count == 3)
			mask |= DCP_PRIVACY_RAW_MIC;

		for (closed = 0; closed <= 1; closed++) {
			int along, mixed = 0;

			for (along = 0; along < length; along++) {
				unsigned int rgb = dcp_privacy_colour(mask, along, length, closed);

				if (rgb != DCP_PRIVACY_RED && rgb != DCP_PRIVACY_GREEN &&
				    (count == 2 || rgb != DCP_PRIVACY_ORANGE))
					mixed++;
			}
			KUNIT_EXPECT_TRUE(test, mixed * 100 > length * 8);
			KUNIT_EXPECT_TRUE(test, mixed * 100 <= length * 9);
		}
	}
}

static void privacy_backing_covers_the_shape_and_line_has_no_halo(struct kunit *test)
{
	const struct dcp_privacy_rect pill = { 1453, 16, 118, 64, 32, 32 };
	struct dcp_privacy_layout g;
	unsigned int pixel;
	int x, y;

	KUNIT_EXPECT_TRUE(test, dcp_privacy_layout(3024, 1986, 0, 96, &pill, &g));
	x = g.aperture.x + pill.width / 2;
	y = g.aperture.y;
	KUNIT_EXPECT_EQ(test, dcp_privacy_pixel(&g, 0, x, y, 255, false), 0);
	KUNIT_EXPECT_EQ(test, dcp_privacy_pixel(&g, DCP_PRIVACY_CAMERA, x, y - 1, 255, false),
			0xff000000U | DCP_PRIVACY_GREEN);
	KUNIT_EXPECT_EQ(test, dcp_privacy_pixel(&g, DCP_PRIVACY_CAMERA, x, y, 255, false),
			0xff000000U);
	/* A crisp line: full colour across its two pixels, then no halo. */
	KUNIT_EXPECT_EQ(test, dcp_privacy_pixel(&g, DCP_PRIVACY_CAMERA, x, y - 2, 255, false),
			0xff000000U | DCP_PRIVACY_GREEN);
	pixel = dcp_privacy_pixel(&g, DCP_PRIVACY_CAMERA, x, y - 3, 255, false);
	KUNIT_EXPECT_EQ(test, pixel & 0xffffff, 0);
	KUNIT_EXPECT_TRUE(test, (pixel >> 24) < 255);
	KUNIT_EXPECT_EQ(test, dcp_privacy_pixel(&g, DCP_PRIVACY_CAMERA, x, y - 4, 255, false), 0);
	KUNIT_EXPECT_EQ(test, dcp_privacy_pixel(&g, DCP_PRIVACY_CAMERA, 0, 0, 255, false), 0);

	KUNIT_EXPECT_TRUE(test, dcp_privacy_layout(3024, 1890, 96, 96, &pill, &g));
	KUNIT_EXPECT_EQ(test, dcp_privacy_pixel(&g, DCP_PRIVACY_CAMERA, g.width / 2, 0, 255, false),
			0xff000000U | DCP_PRIVACY_GREEN);
	pixel = dcp_privacy_pixel(&g, DCP_PRIVACY_CAMERA, 0, 0, 255, true);
	KUNIT_EXPECT_TRUE(test, (pixel >> 24) < 20);
	KUNIT_EXPECT_TRUE(test, (pixel >> 8 & 0xff) <= (pixel >> 24));
	KUNIT_EXPECT_EQ(test, dcp_privacy_pixel(&g, DCP_PRIVACY_CAMERA, g.width / 2, 8, 255,
					       false), 0);
}

static void privacy_notch_has_two_sides_and_no_top_line(struct kunit *test)
{
	const struct dcp_privacy_rect notch = { 1125, 0, 310, 58, 0, 20 };
	const unsigned int mask = DCP_PRIVACY_CAMERA | DCP_PRIVACY_RAW_MIC;
	struct dcp_privacy_layout g;
	int left, right;

	KUNIT_EXPECT_TRUE(test, dcp_privacy_layout(2560, 1664, 0, 64, &notch, &g));
	left = g.aperture.x;
	right = left + notch.width;
	KUNIT_EXPECT_EQ(test, dcp_privacy_pixel(&g, mask, left - 1, 0, 255, false),
			0xff000000U | DCP_PRIVACY_ORANGE);
	KUNIT_EXPECT_EQ(test, dcp_privacy_pixel(&g, mask, right, 0, 255, false),
			0xff000000U | DCP_PRIVACY_GREEN);
	KUNIT_EXPECT_EQ(test, dcp_privacy_pixel(&g, mask, left + notch.width / 2, 0, 255, false),
			0xff000000U);
	KUNIT_EXPECT_EQ(test, dcp_privacy_pixel(&g, mask, left + 40, notch.height, 255, false),
			0xff000000U | DCP_PRIVACY_ORANGE);
	KUNIT_EXPECT_EQ(test, dcp_privacy_pixel(&g, mask, right - 40, notch.height, 255, false),
			0xff000000U | DCP_PRIVACY_GREEN);
}

static void privacy_fade_keeps_the_backing_opaque(struct kunit *test)
{
	const struct dcp_privacy_rect pill = { 1453, 16, 118, 64, 32, 32 };
	struct dcp_privacy_layout g;
	unsigned int bright, dim, inner;
	int x, y;

	KUNIT_EXPECT_TRUE(test, dcp_privacy_layout(3024, 1986, 0, 96, &pill, &g));
	x = g.aperture.x + pill.width / 2;
	y = g.aperture.y;
	bright = dcp_privacy_pixel(&g, DCP_PRIVACY_CAMERA, x, y - 1, 255, true);
	dim = dcp_privacy_pixel(&g, DCP_PRIVACY_CAMERA, x, y - 1, 64, true);
	inner = dcp_privacy_pixel(&g, DCP_PRIVACY_CAMERA, x, y - 2, 64, true);
	KUNIT_EXPECT_EQ(test, dim >> 24, 255);
	KUNIT_EXPECT_EQ(test, inner >> 24, 255);
	KUNIT_EXPECT_TRUE(test, (dim & 0xffffff) > 0);
	KUNIT_EXPECT_TRUE(test, (dim & 0xffffff) < (bright & 0xffffff));
	KUNIT_EXPECT_EQ(test, dcp_privacy_pixel(&g, DCP_PRIVACY_CAMERA, x, y, 64, true),
			0xff000000U);
}

/* A 14-inch-like notch: 3024 wide, 74 notch rows, a 2x panel. */
static const struct dcp_privacy_rect test_notch = { 1312, 0, 400, 74, 0, 20 };

static bool dot_for(struct kunit *test, struct dcp_privacy_dot *d)
{
	bool ok = dcp_privacy_dot_layout(3024, 1964, 74, 2, &test_notch, 0, 0, d);

	KUNIT_EXPECT_TRUE(test, ok);
	return ok;
}

/* Pixel of the dot at offset (i, j) from its centre (which lies on a pixel corner). */
static unsigned int dot_px(const struct dcp_privacy_dot *d, unsigned int mask, int i, int j)
{
	return dcp_privacy_dot_pixel(d, mask, d->cx / DCP_PRIVACY_UNIT + i,
				     d->cy / DCP_PRIVACY_UNIT + j, true);
}

static void dot_scale_follows_panel_density(struct kunit *test)
{
	KUNIT_EXPECT_EQ(test, dcp_privacy_dot_scale(3024, 302), 2);
	KUNIT_EXPECT_EQ(test, dcp_privacy_dot_scale(2560, 290), 2);
	KUNIT_EXPECT_EQ(test, dcp_privacy_dot_scale(1440, 330), 1);
	KUNIT_EXPECT_EQ(test, dcp_privacy_dot_scale(3024, 0), 2);
}

/* 6 pt = 12 px on a 2x panel, 5 pt = 10 px right of the notch, centred in its rows. */
static void dot_sits_next_to_the_notch(struct kunit *test)
{
	struct dcp_privacy_dot d;

	if (!dot_for(test, &d))
		return;
	KUNIT_EXPECT_EQ(test, d.radius, 6 * DCP_PRIVACY_UNIT);
	KUNIT_EXPECT_EQ(test, d.x * DCP_PRIVACY_UNIT + d.cx,
			(1312 + 400 + 10 + 6) * DCP_PRIVACY_UNIT);
	KUNIT_EXPECT_EQ(test, d.y * DCP_PRIVACY_UNIT + d.cy, 37 * DCP_PRIVACY_UNIT);
	/* The left rim pixel: one pixel inside the gap is transparent, the rim is not. */
	KUNIT_EXPECT_EQ(test, dot_px(&d, DCP_PRIVACY_CAMERA, -7, 0), 0);
	KUNIT_EXPECT_TRUE(test, dot_px(&d, DCP_PRIVACY_CAMERA, -6, 0) >> 24 > 0);
	/* A notch at the right edge leaves no room. */
	{
		const struct dcp_privacy_rect edge = { 2990, 0, 30, 74, 0, 0 };

		KUNIT_EXPECT_TRUE(test, dcp_privacy_dot_layout(3024, 1964, 74, 2, &edge, 0, 0, &d));
		/* No room on the right: beside the notch on its left. */
		KUNIT_EXPECT_EQ(test, d.x * DCP_PRIVACY_UNIT + d.cx, (2990 - 6) * DCP_PRIVACY_UNIT);
	}
}

static int dot_centre_x(const struct dcp_privacy_dot *d)
{
	return (d->x * DCP_PRIVACY_UNIT + d->cx) / DCP_PRIVACY_UNIT;
}

static int dot_centre_y(const struct dcp_privacy_dot *d)
{
	return (d->y * DCP_PRIVACY_UNIT + d->cy) / DCP_PRIVACY_UNIT;
}

/* The desktop's hint moves the dot, within the top bar and never over the notch. */
static void dot_position_hint_is_clamped(struct kunit *test)
{
	struct dcp_privacy_dot d;

	/* 10 pt right, 5 pt down: 20 px and 10 px on a 2x panel. */
	KUNIT_ASSERT_TRUE(test, dcp_privacy_dot_layout(3024, 1964, 74, 2, &test_notch, 10, 5, &d));
	KUNIT_EXPECT_EQ(test, dot_centre_x(&d), 1728 + 20);
	KUNIT_EXPECT_EQ(test, dot_centre_y(&d), 37 + 10);
	/* Far down: the dot's bottom stays in the notch rows. */
	KUNIT_ASSERT_TRUE(test, dcp_privacy_dot_layout(3024, 1964, 74, 2, &test_notch, 0, 900, &d));
	KUNIT_EXPECT_EQ(test, dot_centre_y(&d), 74 - 6);
	/* Far up: its top stays at the panel's top. */
	KUNIT_ASSERT_TRUE(test, dcp_privacy_dot_layout(3024, 1964, 74, 2, &test_notch, 0, -900, &d));
	KUNIT_EXPECT_EQ(test, dot_centre_y(&d), 6);
	/* Into the notch, nearer its left side: beside it on the left. */
	KUNIT_ASSERT_TRUE(test, dcp_privacy_dot_layout(3024, 1964, 74, 2, &test_notch, -200, 0, &d));
	KUNIT_EXPECT_EQ(test, dot_centre_x(&d), 1312 - 6);
	/* Into the notch, nearer its right side: beside it on the right. */
	KUNIT_ASSERT_TRUE(test, dcp_privacy_dot_layout(3024, 1964, 74, 2, &test_notch, -20, 0, &d));
	KUNIT_EXPECT_EQ(test, dot_centre_x(&d), 1712 + 6);
	/* Past the panel's right side: 2 pt from it. */
	KUNIT_ASSERT_TRUE(test, dcp_privacy_dot_layout(3024, 1964, 74, 2, &test_notch, 900, 0, &d));
	KUNIT_EXPECT_EQ(test, dot_centre_x(&d), 3024 - 4 - 6);
	/* Past the left side: 2 pt from it. */
	KUNIT_ASSERT_TRUE(test, dcp_privacy_dot_layout(3024, 1964, 74, 2, &test_notch, -1000, 0, &d));
	KUNIT_EXPECT_EQ(test, dot_centre_x(&d), 4 + 6);
	/* Still drawn whole: the centre pixel is solid. */
	KUNIT_EXPECT_EQ(test, dot_px(&d, DCP_PRIVACY_CAMERA, 0, 0),
			0xff000000U | DCP_PRIVACY_GREEN);
}

/* PROLED pill: 5 pt right of the pill, centred vertically with it, clear of the cutout. */
static void dot_sits_next_to_the_pill(struct kunit *test)
{
	const struct dcp_privacy_rect pill = { 1453, 16, 118, 64, 32, 32 };
	struct dcp_privacy_dot d;

	KUNIT_ASSERT_TRUE(test, dcp_privacy_dot_layout(3024, 1986, 96, 2, &pill, 0, 0, &d));
	KUNIT_EXPECT_EQ(test, d.radius, 6 * DCP_PRIVACY_UNIT);
	KUNIT_EXPECT_EQ(test, dot_centre_x(&d), 1453 + 118 + 10 + 6);
	KUNIT_EXPECT_EQ(test, dot_centre_y(&d), 16 + 32);
	KUNIT_EXPECT_EQ(test, dot_px(&d, DCP_PRIVACY_CAMERA, 0, 0),
			0xff000000U | DCP_PRIVACY_GREEN);
	/* Even without notch_rows metadata, vertically centred on the pill. */
	KUNIT_ASSERT_TRUE(test, dcp_privacy_dot_layout(3024, 1986, 0, 2, &pill, 0, 0, &d));
	KUNIT_EXPECT_EQ(test, dot_centre_y(&d), 16 + 32);
	/* Hint into the pill snaps outside it on the nearer side. */
	KUNIT_ASSERT_TRUE(test, dcp_privacy_dot_layout(3024, 1986, 96, 2, &pill, -60, 0, &d));
	KUNIT_EXPECT_EQ(test, dot_centre_x(&d), 1453 - 6);
	KUNIT_ASSERT_TRUE(test, dcp_privacy_dot_layout(3024, 1986, 96, 2, &pill, -20, 0, &d));
	KUNIT_EXPECT_EQ(test, dot_centre_x(&d), 1453 + 118 + 6);
}

/* Basic panel (no cutout) or cropped scanout: centred at the top of the panel. */
static void dot_sits_top_centre_on_basic_panel(struct kunit *test)
{
	struct dcp_privacy_dot d;

	KUNIT_ASSERT_TRUE(test, dcp_privacy_dot_layout(2408, 1506, 0, 2, NULL, 0, 0, &d));
	KUNIT_EXPECT_EQ(test, d.radius, 6 * DCP_PRIVACY_UNIT);
	KUNIT_EXPECT_EQ(test, dot_centre_x(&d), 2408 / 2);
	KUNIT_EXPECT_EQ(test, dot_centre_y(&d), DCP_PRIVACY_DOT_BAR_PT);
	KUNIT_EXPECT_EQ(test, dot_px(&d, DCP_PRIVACY_CAMERA, 0, 0),
			0xff000000U | DCP_PRIVACY_GREEN);
	/* Hint clamped inside the top bar and 2 pt from sides. */
	KUNIT_ASSERT_TRUE(test, dcp_privacy_dot_layout(2408, 1506, 0, 2, NULL, 900, 900, &d));
	KUNIT_EXPECT_EQ(test, dot_centre_x(&d), 2408 - 4 - 6);
	KUNIT_EXPECT_EQ(test, dot_centre_y(&d), DCP_PRIVACY_DOT_BAR_PT * 2 - 6);
	KUNIT_ASSERT_TRUE(test, dcp_privacy_dot_layout(2408, 1506, 0, 2, NULL, -900, -900, &d));
	KUNIT_EXPECT_EQ(test, dot_centre_x(&d), 4 + 6);
	KUNIT_EXPECT_EQ(test, dot_centre_y(&d), 6);
}

/* The look is part of an image: a moved dot is a new image. */
static void indicator_image_carries_the_hint(struct kunit *test)
{
	struct dcp_ind_presentation want = { .gen = 3, .mask = CAM, .dx_pt = 4 };
	struct dcp_ind_presentation have = want;

	KUNIT_EXPECT_TRUE(test, dcp_ind_image_current(have, want));
	have.dx_pt = 0;
	KUNIT_EXPECT_FALSE(test, dcp_ind_image_current(have, want));
	have = want;
	have.dy_pt = -1;
	KUNIT_EXPECT_FALSE(test, dcp_ind_image_current(have, want));
}

static void dot_one_source_is_solid(struct kunit *test)
{
	struct dcp_privacy_dot d;

	if (!dot_for(test, &d))
		return;
	KUNIT_EXPECT_EQ(test, dot_px(&d, DCP_PRIVACY_CAMERA, 0, 0),
			0xff000000U | DCP_PRIVACY_GREEN);
	KUNIT_EXPECT_EQ(test, dot_px(&d, DCP_PRIVACY_HQ_MIC, -3, 2), 0xff000000U | DCP_PRIVACY_RED);
	KUNIT_EXPECT_EQ(test, dot_px(&d, DCP_PRIVACY_RAW_MIC, 2, -3),
			0xff000000U | DCP_PRIVACY_ORANGE);
}

/* Two sources: microphone left, camera right; both microphones: main left, LP right. */
static void dot_two_sources_split_left_right(struct kunit *test)
{
	struct dcp_privacy_dot d;
	unsigned int seam;

	if (!dot_for(test, &d))
		return;
	KUNIT_EXPECT_EQ(test, dot_px(&d, DCP_PRIVACY_CAMERA | DCP_PRIVACY_HQ_MIC, -4, 0),
			0xff000000U | DCP_PRIVACY_RED);
	KUNIT_EXPECT_EQ(test, dot_px(&d, DCP_PRIVACY_CAMERA | DCP_PRIVACY_HQ_MIC, 3, 0),
			0xff000000U | DCP_PRIVACY_GREEN);
	KUNIT_EXPECT_EQ(test, dot_px(&d, DCP_PRIVACY_CAMERA | DCP_PRIVACY_RAW_MIC, -4, -1),
			0xff000000U | DCP_PRIVACY_ORANGE);
	KUNIT_EXPECT_EQ(test, dot_px(&d, DCP_PRIVACY_CAMERA | DCP_PRIVACY_RAW_MIC, 3, -1),
			0xff000000U | DCP_PRIVACY_GREEN);
	KUNIT_EXPECT_EQ(test, dot_px(&d, DCP_PRIVACY_HQ_MIC | DCP_PRIVACY_RAW_MIC, -4, 0),
			0xff000000U | DCP_PRIVACY_RED);
	KUNIT_EXPECT_EQ(test, dot_px(&d, DCP_PRIVACY_HQ_MIC | DCP_PRIVACY_RAW_MIC, 3, 0),
			0xff000000U | DCP_PRIVACY_ORANGE);
	/* At the seam the colours blend: neither one. */
	seam = dot_px(&d, DCP_PRIVACY_CAMERA | DCP_PRIVACY_HQ_MIC, 0, 0) & 0xffffff;
	KUNIT_EXPECT_TRUE(test, seam != DCP_PRIVACY_RED && seam != DCP_PRIVACY_GREEN);
}

/* Three sources: conic thirds from -20 degrees, main mic, LP mic, camera clockwise. */
static void dot_three_sources_conic_thirds(struct kunit *test)
{
	const unsigned int all = DCP_PRIVACY_CAMERA | DCP_PRIVACY_HQ_MIC | DCP_PRIVACY_RAW_MIC;
	struct dcp_privacy_dot d;

	if (!dot_for(test, &d))
		return;
	/* Pixel centres at about 23, 135 and 262 degrees clockwise from up. */
	KUNIT_EXPECT_EQ(test, dot_px(&d, all, 1, -4), 0xff000000U | DCP_PRIVACY_RED);
	KUNIT_EXPECT_EQ(test, dot_px(&d, all, 2, 2), 0xff000000U | DCP_PRIVACY_ORANGE);
	KUNIT_EXPECT_EQ(test, dot_px(&d, all, -4, 0), 0xff000000U | DCP_PRIVACY_GREEN);
}

static void dot_conic_angle_is_clockwise_from_up(struct kunit *test)
{
	KUNIT_EXPECT_EQ(test, dcp_privacy_conic_angle(0, -10), 0);
	KUNIT_EXPECT_EQ(test, dcp_privacy_conic_angle(10, 0), 90);
	KUNIT_EXPECT_EQ(test, dcp_privacy_conic_angle(0, 10), 180);
	KUNIT_EXPECT_EQ(test, dcp_privacy_conic_angle(-10, 0), 270);
	KUNIT_EXPECT_EQ(test, dcp_privacy_conic_angle(10, -10), 45);
	KUNIT_EXPECT_EQ(test, dcp_privacy_conic_angle(-10, -10), 315);
	/* atan(1/2) = 26.57 degrees: the integer approximation may round either way. */
	KUNIT_EXPECT_TRUE(test, dcp_privacy_conic_angle(10, -20) >= 26 &&
				dcp_privacy_conic_angle(10, -20) <= 27);
	KUNIT_EXPECT_TRUE(test, dcp_privacy_conic_angle(-10, 20) >= 206 &&
				dcp_privacy_conic_angle(-10, 20) <= 207);
}

static void dot_empty_mask_draws_nothing(struct kunit *test)
{
	struct dcp_privacy_dot d;

	if (!dot_for(test, &d))
		return;
	KUNIT_EXPECT_EQ(test, dot_px(&d, 0, 0, 0), 0);
}

#define CTM_ONE		(1ULL << 32)
#define CTM_NEG		(1ULL << 63)
/* @pm thousandths of one. */
#define CTM(pm)		((u64)(pm) * CTM_ONE / 1000)

static void privacy_colour_matrix_cannot_hide_the_indicator(struct kunit *test)
{
	const unsigned int all = DCP_PRIVACY_CAMERA | DCP_PRIVACY_HQ_MIC |
				 DCP_PRIVACY_RAW_MIC;
	u64 identity[9] = { CTM_ONE, 0, 0, 0, CTM_ONE, 0, 0, 0, CTM_ONE };
	u64 zero[9] = {};
	u64 dim[9] = { CTM(100), 0, 0, 0, CTM(100), 0, 0, 0, CTM(100) };
	/* A warm night-light matrix and a greyscale one keep it visible. */
	u64 warm[9] = { CTM_ONE, 0, 0, 0, CTM(800), 0, 0, 0, CTM(450) };
	u64 grey[9] = { CTM(213), CTM(715), CTM(72),
			CTM(213), CTM(715), CTM(72),
			CTM(213), CTM(715), CTM(72) };
	u64 negative[9] = { CTM_NEG | CTM_ONE, 0, 0, 0, CTM_NEG | CTM_ONE, 0,
			    0, 0, CTM_NEG | CTM_ONE };
	/* Only the indicator's own channel off: the camera's green goes dark. */
	u64 no_green[9] = { CTM_ONE, 0, 0, 0, 0, 0, 0, 0, CTM_ONE };
	/* Huge gains saturate instead of overflowing. */
	u64 huge[9] = { ~CTM_NEG, 0, 0, 0, ~CTM_NEG, 0, 0, 0, ~CTM_NEG };
	static u16 lut[256][4];
	static const u16 black[256][4];
	unsigned int i;

	for (i = 0; i < 256; i++)
		lut[i][0] = lut[i][1] = lut[i][2] = i * 257;

	KUNIT_EXPECT_TRUE(test, dcp_privacy_mask_survives(all, NULL, NULL, 0, 4));
	KUNIT_EXPECT_TRUE(test, dcp_privacy_mask_survives(all, identity, NULL, 0, 4));
	KUNIT_EXPECT_TRUE(test, dcp_privacy_mask_survives(all, warm, NULL, 0, 4));
	KUNIT_EXPECT_TRUE(test, dcp_privacy_mask_survives(all, grey, NULL, 0, 4));
	KUNIT_EXPECT_TRUE(test, dcp_privacy_mask_survives(all, huge, NULL, 0, 4));
	KUNIT_EXPECT_FALSE(test, dcp_privacy_mask_survives(all, zero, NULL, 0, 4));
	KUNIT_EXPECT_FALSE(test, dcp_privacy_mask_survives(all, dim, NULL, 0, 4));
	KUNIT_EXPECT_FALSE(test, dcp_privacy_mask_survives(all, negative, NULL, 0, 4));
	KUNIT_EXPECT_FALSE(test, dcp_privacy_mask_survives(DCP_PRIVACY_CAMERA,
							  no_green, NULL, 0, 4));
	/* The gamma table applies after the matrix. */
	KUNIT_EXPECT_TRUE(test, dcp_privacy_mask_survives(all, identity, &lut[0][0], 256, 4));
	KUNIT_EXPECT_FALSE(test, dcp_privacy_mask_survives(all, NULL, &black[0][0], 256, 4));
	/* Nothing requested, nothing to hide. */
	KUNIT_EXPECT_TRUE(test, dcp_privacy_mask_survives(0, zero, &black[0][0], 256, 4));
}

static void indicator_visible_reports_state_rect_and_style(struct kunit *test)
{
	struct dcp_ind_visible off, cam_dot, mic_hq, mic_raw, both_pill, bar, cropped;

	/* Off / empty mask or zero-size rect always collapses to off 0 0 0 0 none. */
	off = dcp_ind_visible_from_frame(0, true, DCP_IND_PANEL_BASIC, 0, 1198, 26, 12, 12);
	KUNIT_EXPECT_STREQ(test, dcp_ind_visible_state_name(off.state), "off");
	KUNIT_EXPECT_STREQ(test, dcp_ind_visible_style_name(off.style), "none");
	KUNIT_EXPECT_EQ(test, off.x, 0);
	KUNIT_EXPECT_EQ(test, off.y, 0);
	KUNIT_EXPECT_EQ(test, off.width, 0);
	KUNIT_EXPECT_EQ(test, off.height, 0);
	KUNIT_EXPECT_TRUE(test, dcp_ind_visible_equal(
		off,
		dcp_ind_visible_from_frame(DCP_IND_MASK_CAMERA, true, DCP_IND_PANEL_BASIC,
					   0, 10, 10, 0, 12)));

	/* Dot on basic panel (Neo) reports exact rect and style "dot". */
	cam_dot = dcp_ind_visible_from_frame(DCP_IND_MASK_CAMERA, true, DCP_IND_PANEL_BASIC,
					     0, 1198, 26, 12, 12);
	KUNIT_EXPECT_STREQ(test, dcp_ind_visible_state_name(cam_dot.state), "camera");
	KUNIT_EXPECT_STREQ(test, dcp_ind_visible_style_name(cam_dot.style), "dot");
	KUNIT_EXPECT_EQ(test, cam_dot.x, 1198);
	KUNIT_EXPECT_EQ(test, cam_dot.y, 26);
	KUNIT_EXPECT_EQ(test, cam_dot.width, 12);
	KUNIT_EXPECT_EQ(test, cam_dot.height, 12);

	/* HQ mic and raw mic both map to "mic" and compare equal when rect/style match. */
	mic_hq = dcp_ind_visible_from_frame(DCP_PRIVACY_HQ_MIC, false, DCP_IND_PANEL_NOTCH,
					    0, 1280, 0, 320, 62);
	mic_raw = dcp_ind_visible_from_frame(DCP_PRIVACY_RAW_MIC, false, DCP_IND_PANEL_NOTCH,
					     0, 1280, 0, 320, 62);
	KUNIT_EXPECT_STREQ(test, dcp_ind_visible_state_name(mic_hq.state), "mic");
	KUNIT_EXPECT_STREQ(test, dcp_ind_visible_style_name(mic_hq.style), "outline");
	KUNIT_EXPECT_TRUE(test, dcp_ind_visible_equal(mic_hq, mic_raw));

	/* PROLED pill outline with camera + mic maps to "both" + "outline". */
	both_pill = dcp_ind_visible_from_frame(DCP_IND_MASK_CAMERA | DCP_PRIVACY_HQ_MIC,
					       false, DCP_IND_PANEL_PILL, 0, 1446, 9, 132, 78);
	KUNIT_EXPECT_STREQ(test, dcp_ind_visible_state_name(both_pill.state), "both");
	KUNIT_EXPECT_STREQ(test, dcp_ind_visible_style_name(both_pill.style), "outline");
	KUNIT_EXPECT_FALSE(test, dcp_ind_visible_equal(both_pill, cam_dot));

	/* Basic panel outline and cropped-notch outline both report style "bar". */
	bar = dcp_ind_visible_from_frame(DCP_IND_MASK_CAMERA, false, DCP_IND_PANEL_BASIC,
					 0, 1044, 0, 320, 3);
	KUNIT_EXPECT_STREQ(test, dcp_ind_visible_style_name(bar.style), "bar");
	cropped = dcp_ind_visible_from_frame(DCP_IND_MASK_CAMERA, false, DCP_IND_PANEL_NOTCH,
					     64, 1280, 0, 320, 3);
	KUNIT_EXPECT_STREQ(test, dcp_ind_visible_style_name(cropped.style), "bar");
}

static void dot_visible_bounds_exclude_min_surface_padding(struct kunit *test)
{
	const struct dcp_privacy_rect pill = { 1453, 16, 118, 64, 32, 32 };
	struct dcp_privacy_dot d;
	int x, y, w, h;

	/* Standard 2x pill dot: 32x32 hardware surface, 14x14 visible bounds (12 px + 1 px rim). */
	KUNIT_ASSERT_TRUE(test, dcp_privacy_dot_layout(3024, 1986, 96, 2, &pill, 0, 0, &d));
	KUNIT_EXPECT_EQ(test, d.width, DCP_PRIVACY_MIN_SURFACE);
	dcp_privacy_dot_bounds(&d, &x, &y, &w, &h);
	KUNIT_EXPECT_EQ(test, x, 1453 + 118 + 10 - 1);
	KUNIT_EXPECT_EQ(test, y, 16 + 32 - 6 - 1);
	KUNIT_EXPECT_EQ(test, w, 14);
	KUNIT_EXPECT_EQ(test, h, 14);

	/* Clamped near the right edge: visible rect follows the circle inside the 32x32 surface. */
	KUNIT_ASSERT_TRUE(test, dcp_privacy_dot_layout(3024, 1964, 74, 2, &test_notch, 900, 0, &d));
	dcp_privacy_dot_bounds(&d, &x, &y, &w, &h);
	KUNIT_EXPECT_EQ(test, x, 3024 - 4 - 12 - 1);
	KUNIT_EXPECT_EQ(test, w, 14);
	KUNIT_EXPECT_EQ(test, h, 14);

	/* Clamped at the top edge: visible bounds never go negative. */
	KUNIT_ASSERT_TRUE(test, dcp_privacy_dot_layout(3024, 1964, 74, 2,
						       &test_notch, 0, -900, &d));
	dcp_privacy_dot_bounds(&d, &x, &y, &w, &h);
	KUNIT_EXPECT_EQ(test, y, 0);
	KUNIT_EXPECT_EQ(test, h, 13);
}

static struct kunit_case indicator_cases[] = {
	KUNIT_CASE(indicator_shape_per_panel_class),
	KUNIT_CASE(indicator_image_matches_request),
	KUNIT_CASE(indicator_geometry_change_redraws),
	KUNIT_CASE(indicator_slot_clears_only_a_shown_image),
	KUNIT_CASE(indicator_present_reports_its_generation),
	KUNIT_CASE(indicator_drawn_at_full_brightness),
	KUNIT_CASE(privacy_layout_tracks_scanout),
	KUNIT_CASE(privacy_colours_blend_only_at_the_seams),
	KUNIT_CASE(privacy_closed_outline_blends_across_the_join),
	KUNIT_CASE(privacy_blend_budget_is_shared_by_all_joins),
	KUNIT_CASE(privacy_backing_covers_the_shape_and_line_has_no_halo),
	KUNIT_CASE(privacy_notch_has_two_sides_and_no_top_line),
	KUNIT_CASE(privacy_fade_keeps_the_backing_opaque),
	KUNIT_CASE(dot_scale_follows_panel_density),
	KUNIT_CASE(dot_sits_next_to_the_notch),
	KUNIT_CASE(dot_sits_next_to_the_pill),
	KUNIT_CASE(dot_sits_top_centre_on_basic_panel),
	KUNIT_CASE(dot_one_source_is_solid),
	KUNIT_CASE(dot_two_sources_split_left_right),
	KUNIT_CASE(dot_three_sources_conic_thirds),
	KUNIT_CASE(dot_conic_angle_is_clockwise_from_up),
	KUNIT_CASE(dot_empty_mask_draws_nothing),
	KUNIT_CASE(dot_position_hint_is_clamped),
	KUNIT_CASE(indicator_image_carries_the_hint),
	KUNIT_CASE(privacy_colour_matrix_cannot_hide_the_indicator),
	KUNIT_CASE(indicator_visible_reports_state_rect_and_style),
	KUNIT_CASE(dot_visible_bounds_exclude_min_surface_padding),
	{}
};

static struct kunit_suite indicator_suite = {
	.name = "apple-dcp-indicator",
	.test_cases = indicator_cases,
};

#ifdef DCP_IND_USERSPACE
KUNIT_SHIM_MAIN(indicator_suite)
#else
kunit_test_suite(indicator_suite);
MODULE_DESCRIPTION("Capture indicator surface tests");
MODULE_LICENSE("Dual MIT/GPL");
#endif
