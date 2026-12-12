// SPDX-License-Identifier: GPL-2.0-only
/*
 * Unit tests for Apple DCP hardware scaling geometry, validation, and virtual
 * HiDPI mode synthesis. Builds as a kernel KUnit module and as a standalone
 * host program (-DDCP_SCALE_USERSPACE):
 *   clang -Wall -Wextra -Werror -fsanitize=address,undefined \
 *         -DDCP_SCALE_USERSPACE -I. -o scale-test dcp_scale_test.c && ./scale-test
 */
#ifdef DCP_SCALE_USERSPACE
#include <limits.h>
#include <linux/types.h>
#include "tests/kunit-shim.h"

#ifndef KUNIT_ASSERT_TRUE
#define KUNIT_ASSERT_TRUE(t, a) KUNIT_EXPECT_TRUE(t, a)
#endif
#ifndef ARRAY_SIZE
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#endif
#ifndef BIT
#define BIT(nr) (1UL << (nr))
#endif

#define DCP_SCALE_HOST
typedef __u8 u8;
typedef __u16 u16;
typedef __u32 u32;
typedef __u64 u64;
typedef __s32 s32;

#ifndef U16_MAX
#define U16_MAX ((u16)~0U)
#endif
#ifndef U32_MAX
#define U32_MAX ((u32)~0U)
#endif
#ifndef U64_MAX
#define U64_MAX ((u64)~0ULL)
#endif

#define DRM_MODE_SCALE_NONE		0
#define DRM_MODE_SCALE_FULLSCREEN	1
#define DRM_MODE_SCALE_CENTER		2
#define DRM_MODE_SCALE_ASPECT		3
#define DRM_MODE_TYPE_DRIVER		BIT(6)
#define DRM_MODE_TYPE_PREFERRED		BIT(3)
#define DRM_MODE_FLAG_PHSYNC		BIT(0)
#define DRM_MODE_FLAG_PVSYNC		BIT(2)
#define DRM_MODE_FLAG_INTERLACE		BIT(4)
#define DRM_MODE_FLAG_DBLSCAN		BIT(5)

#pragma pack(push, 1)
struct dcp_rect {
	u32 x;
	u32 y;
	u32 w;
	u32 h;
};

#pragma pack(pop)

struct drm_display_mode {
	int clock;
	u16 hdisplay;
	u16 hsync_start;
	u16 hsync_end;
	u16 htotal;
	u16 vdisplay;
	u16 vsync_start;
	u16 vsync_end;
	u16 vtotal;
	u16 vscan;
	u32 flags;
	u8 type;
	u16 width_mm;
	u16 height_mm;
};

static inline u64 div_u64(u64 dividend, u32 divisor)
{
	return dividend / divisor;
}

static inline u64 div64_u64(u64 dividend, u64 divisor)
{
	return dividend / divisor;
}

static inline int drm_mode_vrefresh(const struct drm_display_mode *mode)
{
	unsigned int num, den;

	if (!mode || !mode->htotal || !mode->vtotal)
		return 0;
	num = mode->clock;
	den = mode->htotal * mode->vtotal;
	if (mode->flags & DRM_MODE_FLAG_INTERLACE)
		num *= 2;
	if (mode->flags & DRM_MODE_FLAG_DBLSCAN)
		den *= 2;
	if (mode->vscan > 1)
		den *= mode->vscan;
	return (int)(((u64)num * 1000ULL + den / 2) / den);
}
#else
#include <kunit/test.h>
#include <linux/module.h>
#endif

#include "dcp-scale.h"

/* Non-const zero keeps sparse from warning on dead constant-folded div paths. */
static u32 scale_test_zero;

static void scale_limits_derivation(struct kunit *test)
{
	struct dcp_scale_limits lim;

	/* Default single-pipe internal panel (e.g. 2560x1664). */
	lim = dcp_scale_limits_init(0, 2560, 1664);
	KUNIT_EXPECT_EQ(test, lim.max_src_w, 5120U);
	KUNIT_EXPECT_EQ(test, lim.max_src_h, 4320U);
	KUNIT_EXPECT_EQ(test, lim.max_src_pixels, 7680ULL * 4320ULL);

	/* External DPTX advertising 6144-wide single pipe. */
	lim = dcp_scale_limits_init(6144, 3840, 2160);
	KUNIT_EXPECT_EQ(test, lim.max_src_w, 6144U);
	KUNIT_EXPECT_EQ(test, lim.max_src_h, 4320U);

	/* Narrower firmware-reported pipe width is honored; native phys_w still fits. */
	lim = dcp_scale_limits_init(4096, 3840, 2160);
	KUNIT_EXPECT_EQ(test, lim.max_src_w, 4096U);
	lim = dcp_scale_limits_init(3072, 6144, 3456);
	KUNIT_EXPECT_EQ(test, lim.max_src_w, 6144U);

	/* Excessive pipe cap is clamped to 7680 unless physical mode exceeds it. */
	lim = dcp_scale_limits_init(16384, 3840, 2160);
	KUNIT_EXPECT_EQ(test, lim.max_src_w, 7680U);

	/* Native display wider than 7680 stays admissible 1:1. */
	lim = dcp_scale_limits_init(0, 8192, 4608);
	KUNIT_EXPECT_EQ(test, lim.max_src_w, 8192U);
	KUNIT_EXPECT_EQ(test, lim.max_src_h, 4608U);
	KUNIT_EXPECT_EQ(test, lim.max_src_pixels, 8192ULL * 4608ULL);
}

static void scale_viewport_modes_and_snap(struct kunit *test)
{
	struct dcp_scale_viewport vp = {};

	/* Invalid inputs rejected cleanly. */
	KUNIT_EXPECT_EQ(test, dcp_scale_compute_viewport(scale_test_zero, 1080, 1920, 1080,
							 DRM_MODE_SCALE_ASPECT, &vp),
			-EINVAL);
	KUNIT_EXPECT_EQ(test, dcp_scale_compute_viewport(1920, 1080, 1920, scale_test_zero,
							 DRM_MODE_SCALE_ASPECT, &vp),
			-EINVAL);
	KUNIT_EXPECT_EQ(test, dcp_scale_compute_viewport(1920, 1080, 1920, 1080,
							 99, &vp), -EINVAL);
	KUNIT_EXPECT_EQ(test, dcp_scale_compute_viewport(1920, 1080, 1920, 1080,
							 DRM_MODE_SCALE_ASPECT, NULL),
			-EINVAL);

	/* FULLSCREEN always fills physical area regardless of aspect ratio. */
	KUNIT_ASSERT_EQ(test, dcp_scale_compute_viewport(1024, 768, 2560, 1664,
							 DRM_MODE_SCALE_FULLSCREEN, &vp), 0);
	KUNIT_EXPECT_EQ(test, vp.x, 0U);
	KUNIT_EXPECT_EQ(test, vp.y, 0U);
	KUNIT_EXPECT_EQ(test, vp.w, 2560U);
	KUNIT_EXPECT_EQ(test, vp.h, 1664U);

	/* CENTER fits <= physical, rejects > physical. */
	KUNIT_ASSERT_EQ(test, dcp_scale_compute_viewport(1920, 1080, 2560, 1664,
							 DRM_MODE_SCALE_CENTER, &vp), 0);
	KUNIT_EXPECT_EQ(test, vp.x, 320U);
	KUNIT_EXPECT_EQ(test, vp.y, 292U);
	KUNIT_EXPECT_EQ(test, vp.w, 1920U);
	KUNIT_EXPECT_EQ(test, vp.h, 1080U);
	KUNIT_EXPECT_EQ(test, dcp_scale_compute_viewport(2940, 1912, 2560, 1664,
							 DRM_MODE_SCALE_CENTER, &vp), -EINVAL);

	/* Rounded macOS HiDPI modes snap edge-to-edge without 1-2 px bars. */
	KUNIT_ASSERT_EQ(test, dcp_scale_compute_viewport(2940, 1912, 2560, 1664,
							 DRM_MODE_SCALE_ASPECT, &vp), 0);
	KUNIT_EXPECT_EQ(test, vp.x, 0U);
	KUNIT_EXPECT_EQ(test, vp.y, 0U);
	KUNIT_EXPECT_EQ(test, vp.w, 2560U);
	KUNIT_EXPECT_EQ(test, vp.h, 1664U);

	KUNIT_ASSERT_EQ(test, dcp_scale_compute_viewport(3420, 2224, 2560, 1664,
							 DRM_MODE_SCALE_ASPECT, &vp), 0);
	KUNIT_EXPECT_EQ(test, vp.x, 0U);
	KUNIT_EXPECT_EQ(test, vp.y, 0U);
	KUNIT_EXPECT_EQ(test, vp.w, 2560U);
	KUNIT_EXPECT_EQ(test, vp.h, 1664U);

	/* Genuine aspect mismatch still letterboxes/pillarboxes cleanly. */
	KUNIT_ASSERT_EQ(test, dcp_scale_compute_viewport(1920, 1080, 2560, 1664,
							 DRM_MODE_SCALE_ASPECT, &vp), 0);
	KUNIT_EXPECT_EQ(test, vp.x, 0U);
	KUNIT_EXPECT_EQ(test, vp.y, 112U);
	KUNIT_EXPECT_EQ(test, vp.w, 2560U);
	KUNIT_EXPECT_EQ(test, vp.h, 1440U);

	KUNIT_ASSERT_EQ(test, dcp_scale_compute_viewport(1024, 768, 1920, 1080,
							 DRM_MODE_SCALE_ASPECT, &vp), 0);
	KUNIT_EXPECT_EQ(test, vp.x, 240U);
	KUNIT_EXPECT_EQ(test, vp.y, 0U);
	KUNIT_EXPECT_EQ(test, vp.w, 1440U);
	KUNIT_EXPECT_EQ(test, vp.h, 1080U);

	/* Extreme degenerate aspect ratios (wide and tall) that round to 0 px are rejected. */
	KUNIT_EXPECT_EQ(test, dcp_scale_compute_viewport(1000000, 1, 100, 100,
							 DRM_MODE_SCALE_ASPECT, &vp), -EINVAL);
	KUNIT_EXPECT_EQ(test, dcp_scale_compute_viewport(1, 1000000, 100, 100,
							 DRM_MODE_SCALE_ASPECT, &vp), -EINVAL);

	/* DRM_MODE_SCALE_NONE disables driver scaling: exact 1:1 only, scaled modes rejected. */
	KUNIT_EXPECT_EQ(test, dcp_scale_compute_viewport(1920, 1080, 2560, 1664,
							 DRM_MODE_SCALE_NONE, &vp), -EINVAL);
	KUNIT_EXPECT_EQ(test, dcp_scale_compute_viewport(1536, 864, 1920, 1080,
							 DRM_MODE_SCALE_NONE, &vp), -EINVAL);
	KUNIT_ASSERT_EQ(test, dcp_scale_compute_viewport(1920, 1080, 1920, 1080,
							 DRM_MODE_SCALE_NONE, &vp), 0);
	KUNIT_EXPECT_EQ(test, vp.x, 0U);
	KUNIT_EXPECT_EQ(test, vp.y, 0U);
	KUNIT_EXPECT_EQ(test, vp.w, 1920U);
	KUNIT_EXPECT_EQ(test, vp.h, 1080U);
	KUNIT_EXPECT_FALSE(test, dcp_scale_mode_supported(1536, 864, 1920, 1080,
							  DRM_MODE_SCALE_NONE,
							  &(struct dcp_scale_limits){
								.max_src_w = 6144,
								.max_src_h = 4320,
								.max_src_pixels = 7680ULL * 4320ULL,
							  }));

	/* Exact aspect snap thresholds: <= 3 px AND <= 0.5% snaps; > 3 px or > 0.5% does not. */
	KUNIT_ASSERT_EQ(test, dcp_scale_compute_viewport(600, 597, 600, 600,
							 DRM_MODE_SCALE_ASPECT, &vp), 0);
	KUNIT_EXPECT_EQ(test, vp.h, 600U);
	KUNIT_ASSERT_EQ(test, dcp_scale_compute_viewport(599, 596, 599, 599,
							 DRM_MODE_SCALE_ASPECT, &vp), 0);
	KUNIT_EXPECT_EQ(test, vp.h, 596U);
	KUNIT_ASSERT_EQ(test, dcp_scale_compute_viewport(2560, 2556, 2560, 2560,
							 DRM_MODE_SCALE_ASPECT, &vp), 0);
	KUNIT_EXPECT_EQ(test, vp.h, 2556U);

	/* Tiny display does not falsely snap a 5% aspect error. */
	KUNIT_ASSERT_EQ(test, dcp_scale_compute_viewport(64, 61, 64, 64,
							 DRM_MODE_SCALE_ASPECT, &vp), 0);
	KUNIT_EXPECT_EQ(test, vp.h, 61U);
	KUNIT_EXPECT_EQ(test, vp.y, 1U);
}

static void scale_plane_rect_mapping(struct kunit *test)
{
	struct dcp_scale_viewport vp = { .x = 0, .y = 112, .w = 2560, .h = 1440 };
	struct dcp_rect left = {}, right = {}, full = {};

	/* Full-screen plane lands edge-to-edge on viewport. */
	KUNIT_ASSERT_EQ(test, dcp_scale_map_dst_rect(&vp, 1920, 1080,
						     0, 0, 1920, 1080, &full), 0);
	KUNIT_EXPECT_EQ(test, full.x, 0U);
	KUNIT_EXPECT_EQ(test, full.y, 112U);
	KUNIT_EXPECT_EQ(test, full.w, 2560U);
	KUNIT_EXPECT_EQ(test, full.h, 1440U);

	/* Adjacent overlays share an exact boundary with zero gap or overlap. */
	KUNIT_ASSERT_EQ(test, dcp_scale_map_dst_rect(&vp, 2944, 1912,
						     0, 0, 1471, 1912, &left), 0);
	KUNIT_ASSERT_EQ(test, dcp_scale_map_dst_rect(&vp, 2944, 1912,
						     1471, 0, 2944, 1912, &right), 0);
	KUNIT_EXPECT_EQ(test, left.x + left.w, right.x);
	KUNIT_EXPECT_EQ(test, right.x + right.w, vp.x + vp.w);

	/* Out-of-bounds, negative, empty, or sub-pixel collapsed rectangles are rejected. */
	KUNIT_EXPECT_EQ(test, dcp_scale_map_dst_rect(&vp, 1920, 1080,
						     -1, 0, 100, 100, &full), -EINVAL);
	KUNIT_EXPECT_EQ(test, dcp_scale_map_dst_rect(&vp, 1920, 1080,
						     0, 0, 1921, 1080, &full), -EINVAL);
	KUNIT_EXPECT_EQ(test, dcp_scale_map_dst_rect(&vp, 1920, 1080,
						     100, 100, 100, 200, &full), -EINVAL);
	KUNIT_EXPECT_EQ(test, dcp_scale_map_dst_rect(&vp, 6000, 2880,
						     0, 0, 1, 100, &full), -EINVAL);
}

static void scale_hw_rect_boundaries(struct kunit *test)
{
	struct dcp_scale_limits lim = dcp_scale_limits_init(0, 2560, 1664);
	struct dcp_rect src, dst;

	/* Exact 4x upscale passes; 4x + 1 px rejected. */
	src = (struct dcp_rect) { .w = 640, .h = 416 };
	dst = (struct dcp_rect) { .w = 2560, .h = 1664 };
	KUNIT_EXPECT_EQ(test, dcp_scale_validate_hw_rect(&src, &dst, 2560, 1664, &lim), 0);

	src = (struct dcp_rect) { .w = 639, .h = 416 };
	KUNIT_EXPECT_EQ(test, dcp_scale_validate_hw_rect(&src, &dst, 2560, 1664, &lim), -ERANGE);
	src = (struct dcp_rect) { .w = 640, .h = 415 };
	KUNIT_EXPECT_EQ(test, dcp_scale_validate_hw_rect(&src, &dst, 2560, 1664, &lim), -ERANGE);

	/* Exact 2x downscale passes; 2x + 1 px rejected on X and Y. */
	src = (struct dcp_rect) { .w = 5120, .h = 3328 };
	dst = (struct dcp_rect) { .w = 2560, .h = 1664 };
	KUNIT_EXPECT_EQ(test, dcp_scale_validate_hw_rect(&src, &dst, 2560, 1664, &lim), 0);

	src = (struct dcp_rect) { .w = 5121, .h = 3328 };
	KUNIT_EXPECT_EQ(test, dcp_scale_validate_hw_rect(&src, &dst, 2560, 1664, &lim), -ERANGE);
	src = (struct dcp_rect) { .w = 5120, .h = 3329 };
	KUNIT_EXPECT_EQ(test, dcp_scale_validate_hw_rect(&src, &dst, 2560, 1664, &lim), -ERANGE);

	/* Minimum 32x32 dst boundary (31 rejected on X and Y, 32 accepted). */
	src = (struct dcp_rect) { .w = 32, .h = 32 };
	dst = (struct dcp_rect) { .x = 100, .y = 100, .w = 32, .h = 32 };
	KUNIT_EXPECT_EQ(test, dcp_scale_validate_hw_rect(&src, &dst, 2560, 1664, &lim), 0);

	dst.w = 31;
	KUNIT_EXPECT_EQ(test, dcp_scale_validate_hw_rect(&src, &dst, 2560, 1664, &lim), -EINVAL);
	dst.w = 32;
	dst.h = 31;
	KUNIT_EXPECT_EQ(test, dcp_scale_validate_hw_rect(&src, &dst, 2560, 1664, &lim), -EINVAL);

	/* Clipped 4x truncation boundary (8->32 ok, 8->35 rejected). */
	src = (struct dcp_rect) { .w = 8, .h = 8 };
	dst = (struct dcp_rect) { .w = 32, .h = 32 };
	KUNIT_EXPECT_EQ(test, dcp_scale_validate_hw_rect(&src, &dst, 2560, 1664, &lim), 0);
	dst.w = 35;
	KUNIT_EXPECT_EQ(test, dcp_scale_validate_hw_rect(&src, &dst, 2560, 1664, &lim), -ERANGE);

	/* Off-screen and u32 wraparound rejected. */
	src = (struct dcp_rect) { .w = 64, .h = 64 };
	dst = (struct dcp_rect) { .x = 2500, .y = 0, .w = 64, .h = 64 };
	KUNIT_EXPECT_EQ(test, dcp_scale_validate_hw_rect(&src, &dst, 2560, 1664, &lim), -EINVAL);
	dst = (struct dcp_rect) { .x = U32_MAX - 16, .y = 0, .w = 64, .h = 64 };
	KUNIT_EXPECT_EQ(test, dcp_scale_validate_hw_rect(&src, &dst, 2560, 1664, &lim), -EINVAL);

	/* Pipe max source width cap enforced (5120 passes, 5121 rejected on 4K single pipe). */
	lim = dcp_scale_limits_init(0, 3840, 2160);
	src = (struct dcp_rect) { .w = 5120, .h = 2880 };
	dst = (struct dcp_rect) { .w = 3840, .h = 2160 };
	KUNIT_EXPECT_EQ(test, dcp_scale_validate_hw_rect(&src, &dst, 3840, 2160, &lim), 0);
	src = (struct dcp_rect) { .w = 5121, .h = 2880 };
	KUNIT_EXPECT_EQ(test, dcp_scale_validate_hw_rect(&src, &dst, 3840, 2160, &lim), -ERANGE);
	src = (struct dcp_rect) { .w = 5760, .h = 3240 };
	KUNIT_EXPECT_EQ(test, dcp_scale_validate_hw_rect(&src, &dst, 3840, 2160, &lim), -ERANGE);

	/* Same 5760x3240 passes when DPTX advertises 6144-wide pipe. */
	lim = dcp_scale_limits_init(6144, 3840, 2160);
	KUNIT_EXPECT_EQ(test, dcp_scale_validate_hw_rect(&src, &dst, 3840, 2160, &lim), 0);

	/* Max source height and total pixel caps enforced independently. */
	lim = dcp_scale_limits_init(0, 8192, 2160);
	src = (struct dcp_rect) { .w = 8192, .h = 4320 };
	dst = (struct dcp_rect) { .w = 8192, .h = 2160 };
	KUNIT_EXPECT_EQ(test, dcp_scale_validate_hw_rect(&src, &dst, 8192, 2160, &lim), -ERANGE);
	lim = dcp_scale_limits_init(0, 3840, 2160);
	src = (struct dcp_rect) { .w = 3840, .h = 4321 };
	dst = (struct dcp_rect) { .w = 3840, .h = 2160 };
	KUNIT_EXPECT_EQ(test, dcp_scale_validate_hw_rect(&src, &dst, 3840, 2160, &lim), -ERANGE);
}

static void scale_build_mode_timings(struct kunit *test)
{
	struct drm_display_mode phys = {
		.clock = 264440,
		.hdisplay = 2560,
		.hsync_start = 2568,
		.hsync_end = 2600,
		.htotal = 2640,
		.vdisplay = 1664,
		.vsync_start = 1665,
		.vsync_end = 1667,
		.vtotal = 1669,
		.flags = DRM_MODE_FLAG_PHSYNC | DRM_MODE_FLAG_PVSYNC,
		.type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
		.width_mm = 290,
		.height_mm = 189,
	};
	struct drm_display_mode virt = {};

	KUNIT_ASSERT_TRUE(test, dcp_scale_build_mode(&virt, &phys, 2944, 1912));
	KUNIT_EXPECT_EQ(test, virt.hdisplay, 2944U);
	KUNIT_EXPECT_EQ(test, virt.vdisplay, 1912U);
	KUNIT_EXPECT_TRUE(test, virt.hsync_start > virt.hdisplay);
	KUNIT_EXPECT_TRUE(test, virt.hsync_end > virt.hsync_start);
	KUNIT_EXPECT_TRUE(test, virt.htotal > virt.hsync_end);
	KUNIT_EXPECT_TRUE(test, virt.vsync_start > virt.vdisplay);
	KUNIT_EXPECT_TRUE(test, virt.vsync_end > virt.vsync_start);
	KUNIT_EXPECT_TRUE(test, virt.vtotal > virt.vsync_end);
	KUNIT_EXPECT_EQ(test, drm_mode_vrefresh(&virt), drm_mode_vrefresh(&phys));
	KUNIT_EXPECT_EQ(test, virt.type, (u8)DRM_MODE_TYPE_DRIVER);
	KUNIT_EXPECT_EQ(test, virt.width_mm, 290U);
	KUNIT_EXPECT_EQ(test, virt.height_mm, 189U);

	/* In-place aliasing (out == phys) preserves flags, vscan, and dimensions. */
	virt = phys;
	virt.vscan = 2;
	KUNIT_ASSERT_TRUE(test, dcp_scale_build_mode(&virt, &virt, 2944, 1912));
	KUNIT_EXPECT_EQ(test, virt.vscan, 2U);
	KUNIT_EXPECT_EQ(test, virt.flags, phys.flags);
	KUNIT_EXPECT_EQ(test, virt.width_mm, 290U);
	KUNIT_EXPECT_EQ(test, virt.height_mm, 189U);
	KUNIT_EXPECT_EQ(test, drm_mode_vrefresh(&virt), 30);

	/* 100 Hz external monitor preserves 100 Hz refresh rate at 4K virtual. */
	phys = (struct drm_display_mode) {
		.clock = 228800,
		.hdisplay = 1920,
		.hsync_start = 1968,
		.hsync_end = 2000,
		.htotal = 2080,
		.vdisplay = 1080,
		.vsync_start = 1083,
		.vsync_end = 1088,
		.vtotal = 1100,
		.flags = DRM_MODE_FLAG_PHSYNC | DRM_MODE_FLAG_PVSYNC,
	};
	KUNIT_ASSERT_TRUE(test, dcp_scale_build_mode(&virt, &phys, 3840, 2160));
	KUNIT_EXPECT_EQ(test, drm_mode_vrefresh(&virt), 100);

	/* Overflow beyond u16, INT_MAX htotal*vtotal, zero clock, or 0 dims rejected. */
	KUNIT_EXPECT_FALSE(test, dcp_scale_build_mode(&virt, &phys, 65500, 1080));
	KUNIT_EXPECT_FALSE(test, dcp_scale_build_mode(&virt, &phys, 50000, 50000));
	KUNIT_EXPECT_FALSE(test, dcp_scale_build_mode(&virt, &phys, 0, 1080));
	phys.clock = 1;
	KUNIT_EXPECT_FALSE(test, dcp_scale_build_mode(&virt, &phys, 32, 32));
}

static void scale_synth_universal_displays(struct kunit *test)
{
	static const struct {
		u32 phys_w, phys_h, pipe_w;
		u32 expected_min_count;
	} displays[] = {
		{ 2408, 1506, 0, 5 },		/* 13" Neo panel */
		{ 2560, 1664, 0, 5 },		/* 13.6" Retina (notch shown) */
		{ 2560, 1600, 0, 5 },		/* 13.6" Retina (notch hidden) / M1 */
		{ 2880, 1864, 0, 4 },		/* 15.3" Retina */
		{ 3024, 1964, 0, 4 },		/* 14" ProMotion */
		{ 3456, 2234, 0, 3 },		/* 16" ProMotion */
		{ 1920, 1080, 6144, 6 },	/* External 1080p */
		{ 2560, 1440, 6144, 5 },	/* External 1440p */
		{ 3840, 2160, 5120, 3 },	/* External 4K (5120 single pipe) */
		{ 3840, 2160, 6144, 4 },	/* External 4K (6144 pipe) */
		{ 5120, 2880, 6144, 2 },	/* External 5K */
		{ 6016, 3384, 7680, 2 },	/* External 6K */
		{ 7680, 4320, 7680, 1 },	/* External 8K */
	};
	unsigned int d, i;

	for (d = 0; d < ARRAY_SIZE(displays); d++) {
		struct dcp_scale_limits lim = dcp_scale_limits_init(displays[d].pipe_w,
								    displays[d].phys_w,
								    displays[d].phys_h);
		struct dcp_scale_dims dims[DCP_SCALE_MAX_SYNTH_MODES] = {};
		unsigned int n = dcp_scale_synth_hidpi_dims(displays[d].phys_w,
							    displays[d].phys_h,
							    DRM_MODE_SCALE_ASPECT,
							    &lim, dims,
							    DCP_SCALE_MAX_SYNTH_MODES);

		KUNIT_EXPECT_TRUE(test, n >= displays[d].expected_min_count);
		for (i = 0; i < n; i++) {
			struct dcp_scale_viewport vp = {};

			/* Every synthesized mode is mult-of-4, valid, and fills edge-to-edge. */
			KUNIT_EXPECT_EQ(test, dims[i].w & 3U, 0U);
			KUNIT_EXPECT_EQ(test, dims[i].h & 3U, 0U);
			KUNIT_EXPECT_TRUE(test, dcp_scale_mode_supported(dims[i].w, dims[i].h,
									 displays[d].phys_w,
									 displays[d].phys_h,
									 DRM_MODE_SCALE_ASPECT,
									 &lim));
			KUNIT_ASSERT_EQ(test, dcp_scale_compute_viewport(dims[i].w, dims[i].h,
									 displays[d].phys_w,
									 displays[d].phys_h,
									 DRM_MODE_SCALE_ASPECT,
									 &vp), 0);
			KUNIT_EXPECT_EQ(test, vp.x, 0U);
			KUNIT_EXPECT_EQ(test, vp.y, 0U);
			KUNIT_EXPECT_EQ(test, vp.w, displays[d].phys_w);
			KUNIT_EXPECT_EQ(test, vp.h, displays[d].phys_h);
		}
	}

	/* Verify expected HiDPI steps and scaling-mode gating on 1920x1080 external monitor. */
	{
		struct dcp_scale_limits lim = dcp_scale_limits_init(6144, 1920, 1080);
		struct dcp_scale_dims dims[DCP_SCALE_MAX_SYNTH_MODES] = {};
		unsigned int n;

		/* NONE must not synthesize any virtual scaled modes. */
		KUNIT_EXPECT_EQ(test, dcp_scale_synth_hidpi_dims(1920, 1080,
								 DRM_MODE_SCALE_NONE,
								 &lim, dims,
								 DCP_SCALE_MAX_SYNTH_MODES), 0U);

		/* CENTER only synthesizes dimensions <= physical timing. */
		n = dcp_scale_synth_hidpi_dims(1920, 1080, DRM_MODE_SCALE_CENTER,
					       &lim, dims, DCP_SCALE_MAX_SYNTH_MODES);
		KUNIT_ASSERT_EQ(test, n, 1U);
		KUNIT_EXPECT_EQ(test, dims[0].w, 1536U);
		KUNIT_EXPECT_EQ(test, dims[0].h, 864U);

		n = dcp_scale_synth_hidpi_dims(1920, 1080, DRM_MODE_SCALE_ASPECT,
					       &lim, dims, DCP_SCALE_MAX_SYNTH_MODES);
		KUNIT_ASSERT_EQ(test, n, 6U);
		KUNIT_EXPECT_EQ(test, dims[0].w, 1536U);
		KUNIT_EXPECT_EQ(test, dims[0].h, 864U);
		KUNIT_EXPECT_EQ(test, dims[2].w, 2560U);
		KUNIT_EXPECT_EQ(test, dims[2].h, 1440U);
		KUNIT_EXPECT_EQ(test, dims[3].w, 2880U);
		KUNIT_EXPECT_EQ(test, dims[3].h, 1620U);
		KUNIT_EXPECT_EQ(test, dims[4].w, 3200U);
		KUNIT_EXPECT_EQ(test, dims[4].h, 1800U);
		KUNIT_EXPECT_EQ(test, dims[5].w, 3840U);
		KUNIT_EXPECT_EQ(test, dims[5].h, 2160U);
	}
}

static void scale_overflow_and_degenerate_inputs(struct kunit *test)
{
	struct dcp_scale_limits lim = dcp_scale_limits_init(0, 2560, 1664);
	struct dcp_scale_viewport vp = {};
	struct dcp_rect src, dst;
	struct drm_display_mode phys = {
		.clock = 100000,
		.hdisplay = 1920,
		.hsync_start = 1920,
		.hsync_end = 1920,
		.htotal = 1920,
		.vdisplay = 1080,
		.vsync_start = 1080,
		.vsync_end = 1080,
		.vtotal = 1080,
	};
	struct drm_display_mode virt = {};
	struct dcp_scale_dims dims[DCP_SCALE_MAX_SYNTH_MODES];

	/* Zero-blanking physical mode still builds valid synthetic timings. */
	KUNIT_ASSERT_TRUE(test, dcp_scale_build_mode(&virt, &phys, 2560, 1440));
	KUNIT_EXPECT_TRUE(test, virt.htotal > virt.hdisplay);
	KUNIT_EXPECT_TRUE(test, virt.vtotal > virt.vdisplay);
	KUNIT_EXPECT_EQ(test, drm_mode_vrefresh(&virt), drm_mode_vrefresh(&phys));

	/* Negative/zero clock or inverted sync order rejected cleanly. */
	phys.clock = -1;
	KUNIT_EXPECT_FALSE(test, dcp_scale_build_mode(&virt, &phys, 2560, 1440));
	phys.clock = INT_MAX;
	KUNIT_EXPECT_FALSE(test, dcp_scale_build_mode(&virt, &phys, 3840, 2160));
	phys.clock = 100000;
	phys.hsync_start = 1900;
	KUNIT_EXPECT_FALSE(test, dcp_scale_build_mode(&virt, &phys, 2560, 1440));

	/* U32_MAX viewport / rect coordinates never wrap or divide by zero. */
	KUNIT_EXPECT_EQ(test, dcp_scale_compute_viewport(U32_MAX, U32_MAX,
							 U32_MAX, U32_MAX,
							 DRM_MODE_SCALE_ASPECT, &vp), 0);
	vp = (struct dcp_scale_viewport) { .x = U32_MAX - 10, .y = 0, .w = 100, .h = 100 };
	KUNIT_EXPECT_EQ(test, dcp_scale_map_dst_rect(&vp, 100, 100, 0, 0, 100, 100, &dst),
			-EINVAL);

	/* Zero-size source and zero limits rejected cleanly. */
	src = (struct dcp_rect) { .w = 0, .h = 100 };
	dst = (struct dcp_rect) { .w = 100, .h = 100 };
	KUNIT_EXPECT_EQ(test, dcp_scale_validate_hw_rect(&src, &dst, 2560, 1664, &lim),
			-ERANGE);

	/* Degenerate odd physical dimensions stay within 2x downscale cap. */
	lim = dcp_scale_limits_init(0, 2561, 1665);
	KUNIT_EXPECT_TRUE(test, dcp_scale_synth_hidpi_dims(2561, 1665, DRM_MODE_SCALE_ASPECT,
							   &lim, dims,
							   DCP_SCALE_MAX_SYNTH_MODES) > 0);
	KUNIT_EXPECT_EQ(test, dcp_scale_synth_hidpi_dims(scale_test_zero, 1080,
							 DRM_MODE_SCALE_ASPECT, &lim, dims,
							 DCP_SCALE_MAX_SYNTH_MODES), 0U);
	KUNIT_EXPECT_EQ(test, dcp_scale_synth_hidpi_dims(U32_MAX, U32_MAX,
							 DRM_MODE_SCALE_ASPECT, &lim, dims,
							 DCP_SCALE_MAX_SYNTH_MODES), 0U);
}

static void scale_underscan(struct kunit *test)
{
	struct dcp_scale_viewport vp = { 0, 0, 3840, 2160 };
	struct dcp_scale_limits lim = dcp_scale_limits_init(0, 1920, 1080);
	struct dcp_rect dst, full, src;
	u32 virt;

	/* The borders asked for, or 1/32 and 16 pixels, up to 1/8 per side. */
	KUNIT_EXPECT_EQ(test, dcp_scale_underscan_border(3840, 128), 128U);
	KUNIT_EXPECT_EQ(test, dcp_scale_underscan_border(3840, 0), 136U);
	KUNIT_EXPECT_EQ(test, dcp_scale_underscan_border(640, 128), 80U);

	/* A full screen picture gets the borders, and its corners map to theirs. */
	KUNIT_EXPECT_EQ(test, dcp_scale_inset_viewport(&vp, 3840, 2160, 128, 108), 0);
	KUNIT_EXPECT_EQ(test, vp.x, 128U);
	KUNIT_EXPECT_EQ(test, vp.y, 108U);
	KUNIT_EXPECT_EQ(test, vp.w, 3584U);
	KUNIT_EXPECT_EQ(test, vp.h, 1944U);
	KUNIT_EXPECT_EQ(test, dcp_scale_map_dst_rect(&vp, 3840, 2160, 1920, 1080,
						     3840, 2160, &dst), 0);
	KUNIT_EXPECT_EQ(test, dst.x, 1920U);
	KUNIT_EXPECT_EQ(test, dst.y, 1080U);
	KUNIT_EXPECT_EQ(test, dst.x + dst.w, 3712U);
	KUNIT_EXPECT_EQ(test, dst.y + dst.h, 2052U);

	/* A pillarboxed picture keeps its place inside the smaller area. */
	vp = (struct dcp_scale_viewport){ 480, 0, 2880, 2160 };
	KUNIT_EXPECT_EQ(test, dcp_scale_inset_viewport(&vp, 3840, 2160, 120, 0), 0);
	KUNIT_EXPECT_EQ(test, vp.x, 570U);
	KUNIT_EXPECT_EQ(test, vp.w, 2700U);
	KUNIT_EXPECT_EQ(test, vp.h, 2160U);

	/* A picture at the smallest scale already gets no borders. */
	KUNIT_EXPECT_EQ(test, dcp_scale_limit_border(3840, 1920, 1920, 76), 0U);
	KUNIT_EXPECT_EQ(test, dcp_scale_limit_border(3840, 3840, 3840, 128), 128U);
	for (virt = 1920; virt <= 3840; virt++) {
		u32 b = dcp_scale_limit_border(virt, 1440, 1920, 128);

		vp = (struct dcp_scale_viewport){ 240, 0, 1440, 1080 };
		KUNIT_ASSERT_EQ(test, dcp_scale_inset_viewport(&vp, 1920, 1080, b, 0), 0);
		if (virt <= 2880)
			KUNIT_ASSERT_TRUE(test, vp.w * 2 >= virt);
	}

	/* The smallest plane keeps its size, on the display. */
	src = (struct dcp_rect){ .w = 32, .h = 32 };
	full = (struct dcp_rect){ .x = 1888, .y = 100, .w = 32, .h = 32 };
	dst = (struct dcp_rect){ .x = 1900, .y = 100, .w = 29, .h = 29 };
	dcp_scale_keep_min_dst(&dst, &src, &full, 1920, 1080);
	KUNIT_EXPECT_EQ(test, dst.x, 1888U);
	KUNIT_EXPECT_EQ(test, dst.y, 100U);
	KUNIT_EXPECT_EQ(test, dst.w, 32U);
	KUNIT_EXPECT_EQ(test, dst.h, 32U);

	/* A plane at half its source size already keeps that size too. */
	src = (struct dcp_rect){ .w = 640, .h = 360 };
	full = (struct dcp_rect){ .x = 0, .y = 0, .w = 320, .h = 180 };
	dst = (struct dcp_rect){ .x = 76, .y = 49, .w = 295, .h = 164 };
	dcp_scale_keep_min_dst(&dst, &src, &full, 1920, 1080);
	KUNIT_EXPECT_EQ(test, dst.w, 320U);
	KUNIT_EXPECT_EQ(test, dst.h, 180U);
	KUNIT_EXPECT_EQ(test, dcp_scale_validate_hw_rect(&src, &dst, 1920, 1080, &lim), 0);

	/* An upscaled plane is free to shrink. */
	src = (struct dcp_rect){ .w = 320, .h = 180 };
	dst = (struct dcp_rect){ .x = 76, .y = 49, .w = 295, .h = 164 };
	dcp_scale_keep_min_dst(&dst, &src, &full, 1920, 1080);
	KUNIT_EXPECT_EQ(test, dst.w, 295U);
	KUNIT_EXPECT_EQ(test, dst.h, 164U);

	/* No borders change nothing; borders that leave no picture are refused. */
	vp = (struct dcp_scale_viewport){ 0, 0, 1920, 1080 };
	KUNIT_EXPECT_EQ(test, dcp_scale_inset_viewport(&vp, 1920, 1080, 0, 0), 0);
	KUNIT_EXPECT_EQ(test, vp.w, 1920U);
	KUNIT_EXPECT_EQ(test, dcp_scale_inset_viewport(&vp, 1920, 1080, 960, 0), -EINVAL);
	KUNIT_EXPECT_EQ(test, dcp_scale_inset_viewport(&vp, 1280, 1080, 0, 0), -EINVAL);
}

static struct kunit_case dcp_scale_cases[] = {
	KUNIT_CASE(scale_limits_derivation),
	KUNIT_CASE(scale_viewport_modes_and_snap),
	KUNIT_CASE(scale_plane_rect_mapping),
	KUNIT_CASE(scale_hw_rect_boundaries),
	KUNIT_CASE(scale_build_mode_timings),
	KUNIT_CASE(scale_synth_universal_displays),
	KUNIT_CASE(scale_overflow_and_degenerate_inputs),
	KUNIT_CASE(scale_underscan),
	{}
};

static struct kunit_suite dcp_scale_suite = {
	.name = "apple-dcp-scale",
	.test_cases = dcp_scale_cases,
};

#ifdef DCP_SCALE_USERSPACE
KUNIT_SHIM_MAIN(dcp_scale_suite)
#else
kunit_test_suite(dcp_scale_suite);
MODULE_DESCRIPTION("Apple DCP hardware scaling geometry and mode tests");
MODULE_LICENSE("GPL");
#endif
