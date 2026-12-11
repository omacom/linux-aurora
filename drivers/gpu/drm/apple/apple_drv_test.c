// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * KUnit tests for Apple display controller dumb-buffer sizing.
 */

#include <kunit/test.h>
#include <linux/array_size.h>
#include <linux/errno.h>
#include <linux/math.h>
#include <linux/mm.h>

#include <drm/drm_drv.h>
#include <drm/drm_mode.h>

#include "dcp.h"

/* Matches DART_PAGE_SIZE in apple_drv.c. */
#define APPLE_DART_PAGE_SIZE 16384

static void apple_drm_test_dumb_size_normal(struct kunit *test)
{
	struct drm_device drm = {};
	struct drm_mode_create_dumb args = {
		.width = 2560,
		.height = 1600,
		.bpp = 32,
	};

	KUNIT_ASSERT_EQ(test, apple_drm_size_dumb(&drm, &args), 0);
	KUNIT_EXPECT_EQ(test, args.pitch, 10240U);
	KUNIT_EXPECT_EQ(test, args.size, 16384000ULL);

	args = (struct drm_mode_create_dumb) {
		.width = 1,
		.height = 1,
		.bpp = 32,
	};
	KUNIT_ASSERT_EQ(test, apple_drm_size_dumb(&drm, &args), 0);
	KUNIT_EXPECT_EQ(test, args.pitch, 64U);
	KUNIT_EXPECT_EQ(test, args.size, (u64)PAGE_ALIGN(APPLE_DART_PAGE_SIZE));
}

static void apple_drm_test_dumb_size_overflow(struct kunit *test)
{
	static const struct {
		u32 width;
		u32 height;
		u32 bpp;
	} bad[] = {
		/* 64-byte pitch alignment makes height * pitch overflow u32. */
		{ 1, 0x04000001, 32 },
		{ 65535, 16384, 32 },
		/* DART_PAGE_SIZE rounding wraps u32 size to zero. */
		{ 1, 0x03ffff01, 32 },
		/* Raw pitch exceeds u32. */
		{ 0x40000001, 1, 32 },
		/* 8-bpp width * height overflows u32. */
		{ 0x20000001, 8, 8 },
	};
	struct drm_device drm = {};
	size_t i;

	for (i = 0; i < ARRAY_SIZE(bad); i++) {
		struct drm_mode_create_dumb args = {
			.width = bad[i].width,
			.height = bad[i].height,
			.bpp = bad[i].bpp,
		};

		KUNIT_EXPECT_EQ(test, apple_drm_size_dumb(&drm, &args),
				-EINVAL);
	}
}

static void apple_drm_test_dumb_size_no_bit_wrap(struct kunit *test)
{
	struct drm_device drm = {};
	struct drm_mode_create_dumb args = {
		/* width * bpp overflows u32 in bits, but pitch fits in bytes. */
		.width = 0x20000001,
		.height = 1,
		.bpp = 8,
	};
	u64 want_size = round_up(0x20000040ULL,
				 PAGE_ALIGN(APPLE_DART_PAGE_SIZE));

	KUNIT_ASSERT_EQ(test, apple_drm_size_dumb(&drm, &args), 0);
	KUNIT_EXPECT_EQ(test, args.pitch, 0x20000040U);
	KUNIT_EXPECT_EQ(test, args.size, want_size);
}

static struct kunit_case apple_drm_dumb_create_cases[] = {
	KUNIT_CASE(apple_drm_test_dumb_size_normal),
	KUNIT_CASE(apple_drm_test_dumb_size_overflow),
	KUNIT_CASE(apple_drm_test_dumb_size_no_bit_wrap),
	{}
};

static struct kunit_suite apple_drm_dumb_create_suite = {
	.name = "apple-drm-dumb-create",
	.test_cases = apple_drm_dumb_create_cases,
};

kunit_test_suite(apple_drm_dumb_create_suite);
