// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * KUnit tests for T8132 (M4) internal panel frame layout, Apple Interchange
 * surface encoding, and modifier/bounds validation.
 */

#include <kunit/test.h>
#include <linux/build_bug.h>
#include <linux/module.h>
#include <linux/stddef.h>
#include <linux/string.h>
#include <linux/unaligned.h>
#include <drm/drm_fourcc.h>

#include "dcp-edr.h"
#include "dcp-m4-callback.h"
#include "dcp-m4-frame.h"
#include "iomfb_plane.h"

/* Pin dcp_m4_surface_encode() wire offsets against struct dcp_surface. */
static_assert(sizeof(struct dcp_surface) <= DCP_M4_SURFACE_SIZE);
static_assert(offsetof(struct dcp_surface, is_premultiplied) == 0x02);
static_assert(offsetof(struct dcp_surface, plane_cnt) == 0x03);
static_assert(offsetof(struct dcp_surface, plane_cnt2) == 0x07);
static_assert(offsetof(struct dcp_surface, format) == 0x0b);
static_assert(offsetof(struct dcp_surface, xfer_func) == 0x13);
static_assert(offsetof(struct dcp_surface, colorspace) == 0x14);
static_assert(offsetof(struct dcp_surface, stride) == 0x15);
static_assert(offsetof(struct dcp_surface, pix_size) == 0x19);
static_assert(offsetof(struct dcp_surface, pel_w) == 0x1b);
static_assert(offsetof(struct dcp_surface, pel_h) == 0x1c);
static_assert(offsetof(struct dcp_surface, width) == 0x21);
static_assert(offsetof(struct dcp_surface, height) == 0x25);
static_assert(offsetof(struct dcp_surface, buf_size) == 0x29);
static_assert(offsetof(struct dcp_surface, surface_id) == 0x35);
static_assert(offsetof(struct dcp_surface, has_comp) == 0x51);
static_assert(offsetof(struct dcp_surface, planes[0].width) == 0x59);
static_assert(offsetof(struct dcp_surface, planes[0].height) == 0x5d);
static_assert(offsetof(struct dcp_surface, planes[0].stride) == 0x69);
static_assert(offsetof(struct dcp_surface, planes[0].size) == 0x6d);
static_assert(offsetof(struct dcp_surface, planes[0].tile_size) == 0x71);
static_assert(offsetof(struct dcp_surface, planes[0].tile_w) == 0x73);
static_assert(offsetof(struct dcp_surface, planes[0].tile_h) == 0x74);
static_assert(offsetof(struct dcp_surface, planes[0].address_fmt) == 0x82);
static_assert(offsetof(struct dcp_surface, has_planes) == 0x149);
static_assert(offsetof(struct dcp_surface, compression_info[0].tile_w) == 0x151);
static_assert(offsetof(struct dcp_surface, compression_info[0].tile_h) == 0x155);
static_assert(offsetof(struct dcp_surface, compression_info[0].metadata_offset) == 0x159);
static_assert(offsetof(struct dcp_surface, compression_info[0].data_offset) == 0x15d);
static_assert(offsetof(struct dcp_surface, compression_info[0].meta_bytes) == 0x161);
static_assert(offsetof(struct dcp_surface, compression_info[0].tiles_w) == 0x165);
static_assert(offsetof(struct dcp_surface, compression_info[0].tiles_h) == 0x169);
static_assert(offsetof(struct dcp_surface, compression_info[0].compression_type) == 0x171);
static_assert(offsetof(struct dcp_surface, compression_info[0].tile_bytes) == 0x17c);
static_assert(offsetof(struct dcp_surface, compression_info[0].row_stride) == 0x180);
static_assert(offsetof(struct dcp_surface, has_compr_info) == 0x1ed);
static_assert(DCP_M4_ADDR_FMT_LINEAR == DCP_ADDR_FMT_LINEAR);
static_assert(DCP_M4_ADDR_FMT_INTERCHANGE_TILED == DCP_ADDR_FMT_INTERCHANGE_TILED);
static_assert(DCP_M4_COMPRESSION_INTERCHANGE == DCP_COMPRESSION_INTERCHANGE);

/* Apple Interchange layout matches plane.c and firmware verify_uc_surface(). */
static void frame_interchange_layout(struct kunit *test)
{
	struct dcp_m4_ix_layout ix;

	/* J604 3024x1964: 189x123 tiles, 256x128 PoT metadata (256 KiB). */
	KUNIT_ASSERT_EQ(test, dcp_m4_interchange_layout(3024, 1964, &ix), 0);
	KUNIT_EXPECT_EQ(test, ix.tiles_w, 189U);
	KUNIT_EXPECT_EQ(test, ix.tiles_h, 123U);
	KUNIT_EXPECT_EQ(test, ix.row_stride, 189U * 1024U);
	KUNIT_EXPECT_EQ(test, ix.meta_offset, 189U * 1024U * 123U);
	KUNIT_EXPECT_EQ(test, ix.meta_offset & 0x7fU, 0U);
	KUNIT_EXPECT_EQ(test, ix.meta_size, 256U * 128U * 8U);
	KUNIT_EXPECT_EQ(test, ix.size, ix.meta_offset + ix.meta_size);
	KUNIT_EXPECT_EQ(test, ix.size, 24067072U);

	/* J604 notch-free 3024x1890 (dst_y=74): 189x119 tiles, 256 KiB metadata. */
	KUNIT_ASSERT_EQ(test, dcp_m4_interchange_layout(3024, 1890, &ix), 0);
	KUNIT_EXPECT_EQ(test, ix.tiles_w, 189U);
	KUNIT_EXPECT_EQ(test, ix.tiles_h, 119U);
	KUNIT_EXPECT_EQ(test, ix.row_stride, 189U * 1024U);
	KUNIT_EXPECT_EQ(test, ix.meta_offset, 189U * 1024U * 119U);
	KUNIT_EXPECT_EQ(test, ix.meta_offset & 0x7fU, 0U);
	KUNIT_EXPECT_EQ(test, ix.meta_size, 256U * 128U * 8U);
	KUNIT_EXPECT_EQ(test, ix.size, ix.meta_offset + ix.meta_size);

	/* J713 2560x1664: 160x104 tiles, 160->256 x 104->128 PoT metadata. */
	KUNIT_ASSERT_EQ(test, dcp_m4_interchange_layout(2560, 1664, &ix), 0);
	KUNIT_EXPECT_EQ(test, ix.tiles_w, 160U);
	KUNIT_EXPECT_EQ(test, ix.tiles_h, 104U);
	KUNIT_EXPECT_EQ(test, ix.row_stride, 160U * 1024U);
	KUNIT_EXPECT_EQ(test, ix.meta_offset, 160U * 1024U * 104U);
	KUNIT_EXPECT_EQ(test, ix.meta_size, 256U * 128U * 8U);
	KUNIT_EXPECT_EQ(test, ix.size, ix.meta_offset + ix.meta_size);

	/* J715 2880x1864: 180x117 tiles. */
	KUNIT_ASSERT_EQ(test, dcp_m4_interchange_layout(2880, 1864, &ix), 0);
	KUNIT_EXPECT_EQ(test, ix.tiles_w, 180U);
	KUNIT_EXPECT_EQ(test, ix.tiles_h, 117U);
	KUNIT_EXPECT_EQ(test, ix.meta_size, 256U * 128U * 8U);

	/* Zero and overflow dimensions are rejected cleanly. */
	KUNIT_EXPECT_EQ(test, dcp_m4_interchange_layout(0, 1964, &ix), -EINVAL);
	KUNIT_EXPECT_EQ(test, dcp_m4_interchange_layout(3024, 0, &ix), -EINVAL);
	KUNIT_EXPECT_EQ(test, dcp_m4_interchange_layout(BIT(31) + 1U, 16, &ix), -EINVAL);
	KUNIT_EXPECT_EQ(test, dcp_m4_interchange_layout(65536, 65536, &ix), -EINVAL);
}

static void frame_interchange_modifiers(struct kunit *test)
{
	KUNIT_EXPECT_TRUE(test, dcp_m4_modifier_valid(DRM_FORMAT_MOD_LINEAR, false));
	KUNIT_EXPECT_TRUE(test, dcp_m4_modifier_valid(DRM_FORMAT_MOD_LINEAR, true));
	KUNIT_EXPECT_FALSE(test, dcp_m4_modifier_valid(DRM_FORMAT_MOD_APPLE_INTERCHANGE, false));
	KUNIT_EXPECT_TRUE(test, dcp_m4_modifier_valid(DRM_FORMAT_MOD_APPLE_INTERCHANGE, true));
	KUNIT_EXPECT_FALSE(test, dcp_m4_modifier_valid(DRM_FORMAT_MOD_APPLE_GPU_TILED, true));
	KUNIT_EXPECT_FALSE(test,
			   dcp_m4_modifier_valid(DRM_FORMAT_MOD_APPLE_GPU_TILED_COMPRESSED, true));
	KUNIT_EXPECT_FALSE(test, dcp_m4_modifier_valid(DRM_FORMAT_MOD_INVALID, true));
	KUNIT_EXPECT_FALSE(test, dcp_m4_modifier_valid(0xdeadbeefULL, true));
}

/* Encoded Apple Interchange and linear surfaces match struct dcp_surface. */
static void frame_interchange_encoding(struct kunit *test)
{
	static const enum dcp_m4_frame_format fmts[] = {
		DCP_M4_XRGB8888, DCP_M4_ARGB8888,
	};
	struct dcp_m4_ix_layout ix;
	u8 *s = kunit_kzalloc(test, DCP_M4_SURFACE_SIZE, GFP_KERNEL);
	u8 *ref = kunit_kzalloc(test, DCP_M4_SURFACE_SIZE, GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, s);
	KUNIT_ASSERT_NOT_NULL(test, ref);
	KUNIT_ASSERT_EQ(test, dcp_m4_interchange_layout(3024, 1964, &ix), 0);

	for (unsigned int i = 0; i < ARRAY_SIZE(fmts); i++) {
		struct dcp_surface surf = {
			.is_premultiplied = fmts[i] == DCP_M4_XRGB8888,
			.plane_cnt = 1,
			.plane_cnt2 = 1,
			.format = DCP_FORMAT_BGRA,
			.xfer_func = DCP_XFER_FUNC_SRGB,
			.colorspace = DCP_COLORSPACE_P3_D65,
			.stride = 3024 * 4,
			.pix_size = 1,
			.pel_w = 1,
			.pel_h = 1,
			.width = 3024,
			.height = 1964,
			.buf_size = ix.size,
			.surface_id = 1,
			.has_comp = 1,
			.has_planes = 1,
			.has_compr_info = 1,
		};
		struct dcp_m4_frame f = {
			.dva = DCP_M4_SCANOUT_BASE,
			.backing_size = ix.size,
			.width = 3024,
			.height = 1964,
			.stride = 3024 * 4,
			.format = fmts[i],
			.interchange = true,
		};

		surf.planes[0] = (struct dcp_plane_info){
			.width = 3024,
			.height = 1964,
			.stride = ix.row_stride,
			.size = ix.size,
			.tile_size = DCP_M4_IX_TILE_BYTES,
			.tile_w = DCP_M4_IX_TILE_W,
			.tile_h = DCP_M4_IX_TILE_H,
			.address_fmt = DCP_ADDR_FMT_INTERCHANGE_TILED,
		};
		surf.compression_info[0] = (struct dcp_compression_info){
			.tile_w = DCP_M4_IX_TILE_W,
			.tile_h = DCP_M4_IX_TILE_H,
			.metadata_offset = ix.meta_offset,
			.data_offset = 0,
			.meta_bytes = DCP_M4_IX_META_TILE_BYTES,
			.tiles_w = ix.tiles_w,
			.tiles_h = ix.tiles_h,
			.compression_type = DCP_COMPRESSION_INTERCHANGE,
			.tile_bytes = DCP_M4_IX_TILE_BYTES,
			.row_stride = ix.row_stride,
		};

		memset(ref, 0, DCP_M4_SURFACE_SIZE);
		memcpy(ref, &surf, sizeof(surf));
		dcp_m4_surface_encode(s, &f);
		KUNIT_EXPECT_MEMEQ(test, s, ref, DCP_M4_SURFACE_SIZE);
		/* is_tiled must stay 0; address_fmt=5 and has_compr_info=1. */
		KUNIT_EXPECT_EQ(test, s[0], 0);
		KUNIT_EXPECT_EQ(test, s[0x82], DCP_ADDR_FMT_INTERCHANGE_TILED);
		KUNIT_EXPECT_EQ(test, get_unaligned_le64(s + 0x1ed), 1ULL);

		/* Linear encoding stays byte-for-byte identical without compr_info. */
		f.interchange = false;
		f.backing_size = 3024ULL * 4 * 1964;
		dcp_m4_surface_encode(s, &f);
		KUNIT_EXPECT_EQ(test, s[0x82], DCP_ADDR_FMT_LINEAR);
		KUNIT_EXPECT_EQ(test, get_unaligned_le64(s + 0x1ed), 0ULL);
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(s + 0x69), 3024U * 4U);
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(s + 0x6d), 3024U * 4U * 1964U);
	}
}

/* Validation of compressed Interchange, linear fallback, and rejection paths. */
static void frame_interchange_validation(struct kunit *test)
{
	struct dcp_m4_ix_layout ix, ix_notch;
	struct dcp_m4_frame f;
	struct dcp_m4_upper u;
	const u64 linear_size = 3024ULL * 4 * 1964;

	KUNIT_ASSERT_EQ(test, dcp_m4_interchange_layout(3024, 1964, &ix), 0);
	KUNIT_ASSERT_EQ(test, dcp_m4_interchange_layout(3024, 1890, &ix_notch), 0);

	/* Valid compressed Apple Interchange full-panel framebuffer. */
	KUNIT_EXPECT_EQ(test,
			dcp_m4_direct_frame_on(&f, DCP_M4_SCANOUT_BASE, ix.size,
					       3024, 1964, 3024 * 4, false,
					       DRM_FORMAT_MOD_APPLE_INTERCHANGE,
					       0, 3024, 1964),
			0);
	KUNIT_EXPECT_TRUE(test, f.interchange);
	KUNIT_EXPECT_EQ(test, dcp_m4_frame_check_on(&f, 3024, 1964), 0);

	/* Valid compressed Apple Interchange notch-free twin (dst_y=74). */
	KUNIT_EXPECT_EQ(test,
			dcp_m4_direct_frame_on(&f, DCP_M4_SCANOUT_BASE, ix_notch.size,
					       3024, 1890, 3024 * 4, true,
					       DRM_FORMAT_MOD_APPLE_INTERCHANGE,
					       74, 3024, 1964),
			0);
	KUNIT_EXPECT_TRUE(test, f.interchange);
	KUNIT_EXPECT_EQ(test, f.dst_y, 74U);
	KUNIT_EXPECT_EQ(test, dcp_m4_frame_check_on(&f, 3024, 1964), 0);

	/* Linear-sized backing is too small to cover Interchange metadata. */
	KUNIT_EXPECT_EQ(test,
			dcp_m4_direct_frame_on(&f, DCP_M4_SCANOUT_BASE, linear_size,
					       3024, 1964, 3024 * 4, false,
					       DRM_FORMAT_MOD_APPLE_INTERCHANGE,
					       0, 3024, 1964),
			-ERANGE);
	f.backing_size = linear_size;
	KUNIT_EXPECT_EQ(test, dcp_m4_frame_check_on(&f, 3024, 1964), -EINVAL);

	/* Linear fallback passes cleanly with linear-sized backing. */
	KUNIT_EXPECT_EQ(test,
			dcp_m4_direct_frame_on(&f, DCP_M4_SCANOUT_BASE, linear_size,
					       3024, 1964, 3024 * 4, false,
					       DRM_FORMAT_MOD_LINEAR,
					       0, 3024, 1964),
			0);
	KUNIT_EXPECT_FALSE(test, f.interchange);

	/* Invalid or unsupported modifiers are rejected. */
	KUNIT_EXPECT_EQ(test,
			dcp_m4_direct_frame_on(&f, DCP_M4_SCANOUT_BASE, ix.size,
					       3024, 1964, 3024 * 4, false,
					       DRM_FORMAT_MOD_APPLE_GPU_TILED,
					       0, 3024, 1964),
			-EINVAL);
	KUNIT_EXPECT_EQ(test,
			dcp_m4_direct_frame_on(&f, DCP_M4_SCANOUT_BASE, ix.size,
					       3024, 1964, 3024 * 4, false,
					       DRM_FORMAT_MOD_APPLE_GPU_TILED_COMPRESSED,
					       0, 3024, 1964),
			-EINVAL);
	KUNIT_EXPECT_EQ(test,
			dcp_m4_direct_frame_on(&f, DCP_M4_SCANOUT_BASE, ix.size,
					       3024, 1964, 3024 * 4, false,
					       DRM_FORMAT_MOD_INVALID,
					       0, 3024, 1964),
			-EINVAL);

	/* Undersized or unaligned pitch is rejected for Interchange. */
	KUNIT_EXPECT_EQ(test,
			dcp_m4_direct_frame_on(&f, DCP_M4_SCANOUT_BASE, ix.size,
					       3024, 1964, 3024 * 4 - 64, false,
					       DRM_FORMAT_MOD_APPLE_INTERCHANGE,
					       0, 3024, 1964),
			-EINVAL);
	KUNIT_EXPECT_EQ(test,
			dcp_m4_direct_frame_on(&f, DCP_M4_SCANOUT_BASE, ix.size,
					       3024, 1964, 3024 * 4 + 32, false,
					       DRM_FORMAT_MOD_APPLE_INTERCHANGE,
					       0, 3024, 1964),
			-EINVAL);

	/* External outputs and upper/cursor surfaces remain linear-only. */
	f = (struct dcp_m4_frame){
		.dva = DCP_M4_SCANOUT_BASE,
		.backing_size = ix.size,
		.width = 3024,
		.height = 1964,
		.stride = 3024 * 4,
		.format = DCP_M4_XRGB8888,
		.interchange = true,
	};
	KUNIT_EXPECT_EQ(test, dcp_m4_frame_check_ext(&f), -EINVAL);

	f.width = 64;
	f.height = 64;
	f.stride = 64 * 4;
	f.format = DCP_M4_ARGB8888;
	u = (struct dcp_m4_upper){ .frame = &f, .index = 1 };
	KUNIT_EXPECT_EQ(test, dcp_m4_upper_check_on(&u, 3024, 1964), -EINVAL);
}

static void frame_l10r_and_edr_encoding(struct kunit *test)
{
	const struct dcp_m4_abi *abi = &dcp_m4_abi_26_6_2;
	struct dcp_m4_frame f;
	struct dcp_m4_upper u;
	enum dcp_m4_frame_format fmt;
	u8 surface[DCP_M4_SURFACE_SIZE];
	u8 *swap;

	/* DRM 10-bit formats map to M4 panel formats; unknown formats fail. */
	KUNIT_EXPECT_EQ(test, dcp_m4_drm_format(DRM_FORMAT_XRGB2101010, &fmt), 0);
	KUNIT_EXPECT_EQ(test, fmt, DCP_M4_XRGB2101010);
	KUNIT_EXPECT_EQ(test, dcp_m4_drm_format(DRM_FORMAT_ARGB2101010, &fmt), 0);
	KUNIT_EXPECT_EQ(test, fmt, DCP_M4_ARGB2101010);
	KUNIT_EXPECT_EQ(test, dcp_m4_drm_format(DRM_FORMAT_NV12, &fmt), -EINVAL);

	/* 10-bit panel frame encodes 'l10r' with opaque bit matching XRGB/ARGB. */
	KUNIT_ASSERT_EQ(test,
			dcp_m4_direct_frame_fmt_on(&f, DCP_M4_SCANOUT_BASE,
						   3024U * 4U * 1964U, 3024, 1964,
						   3024 * 4, DCP_M4_XRGB2101010,
						   DRM_FORMAT_MOD_LINEAR, 0, 3024, 1964),
			0);
	dcp_m4_surface_encode(surface, &f);
	KUNIT_EXPECT_EQ(test, surface[2], (u8)1);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(surface + 0x0b), DCP_M4_FORMAT_L10R);
	KUNIT_EXPECT_EQ(test, surface[DCP_M4_SURFACE_XFER_FUNC], (u8)DCP_XFER_FUNC_SRGB);
	KUNIT_EXPECT_EQ(test, surface[DCP_M4_SURFACE_COLORSPACE], (u8)DCP_COLORSPACE_P3_D65);

	f.format = DCP_M4_ARGB2101010;
	dcp_m4_surface_encode(surface, &f);
	KUNIT_EXPECT_EQ(test, surface[2], (u8)0);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(surface + 0x0b), DCP_M4_FORMAT_L10R);

	/* External outputs and upper/cursor surfaces remain 8-bit only. */
	KUNIT_EXPECT_EQ(test, dcp_m4_frame_check_ext(&f), -EINVAL);
	f.width = 64;
	f.height = 64;
	f.stride = 64 * 4;
	u = (struct dcp_m4_upper){ .frame = &f, .index = 1 };
	KUNIT_EXPECT_EQ(test, dcp_m4_upper_check_on(&u, 3024, 1964), -EINVAL);

	/* Swap PQ/BT2020 tagging and firmware 26.6.2 EDR wire offsets. */
	swap = kunit_kzalloc(test, abi->swap_size, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, swap);

	dcp_m4_swap_set_xfer_func_abi(swap, abi, true, NULL, DCP_XFER_FUNC_PQ);
	dcp_m4_swap_set_colorspace_abi(swap, abi, true, NULL, DCP_COLORSPACE_BT2020);
	dcp_m4_swap_set_edr_abi(swap, abi, 1600, dcp_binary64_ratio(1000, 16000),
				true, dcp_binary64_ratio(16000, 1000),
				true, dcp_binary64_ratio(1600 * 13, 10));

	KUNIT_EXPECT_EQ(test, swap[abi->swap_surface + DCP_M4_SURFACE_XFER_FUNC],
			(u8)DCP_XFER_FUNC_PQ);
	KUNIT_EXPECT_EQ(test, swap[abi->swap_surface + DCP_M4_SURFACE_COLORSPACE],
			(u8)DCP_COLORSPACE_BT2020);
	KUNIT_EXPECT_EQ(test, swap[DCP_M4_SWAP_BL_UPDATE], (u8)1);
	KUNIT_EXPECT_EQ(test, swap[DCP_M4_SWAP_BL_LIMIT_FLAG], (u8)1);
	KUNIT_EXPECT_EQ(test, swap[DCP_M4_SWAP_EDR_SCALE_FLAG], (u8)1);
	KUNIT_EXPECT_EQ(test, swap[DCP_M4_SWAP_EDR_HEADROOM_FLAG], (u8)1);
	KUNIT_EXPECT_EQ(test, get_unaligned_le64(swap + abi->swap_nits),
			dcp_m4_nits_binary64(1600));
	KUNIT_EXPECT_EQ(test, get_unaligned_le64(swap + DCP_M4_SWAP_BL_LIMIT),
			dcp_binary64_ratio(1600 * 13, 10));
	KUNIT_EXPECT_EQ(test, get_unaligned_le64(swap + DCP_M4_SWAP_EDR_SCALE),
			dcp_binary64_ratio(1000, 16000));
	KUNIT_EXPECT_EQ(test, get_unaligned_le64(swap + DCP_M4_SWAP_EDR_HEADROOM),
			dcp_binary64_ratio(16000, 1000));
}

/* Clear swap winds EDR scale and headroom to 1.0 without setting BL_UPDATE. */
static void edr_clear_swap_winds_down_without_bl_update(struct kunit *test)
{
	const struct dcp_m4_abi *abi = &dcp_m4_abi_26_6_2;
	u8 *swap = kunit_kzalloc(test, abi->swap_size, GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, swap);
	dcp_m4_swap_clear_edr(swap);
	KUNIT_EXPECT_EQ(test, swap[DCP_M4_SWAP_BL_UPDATE], (u8)0);
	KUNIT_EXPECT_EQ(test, get_unaligned_le64(swap + abi->swap_nits), 0ULL);
	KUNIT_EXPECT_EQ(test, swap[DCP_M4_SWAP_BL_LIMIT_FLAG], (u8)0);
	KUNIT_EXPECT_EQ(test, swap[DCP_M4_SWAP_EDR_SCALE_FLAG], (u8)1);
	KUNIT_EXPECT_EQ(test, swap[DCP_M4_SWAP_EDR_HEADROOM_FLAG], (u8)1);
	KUNIT_EXPECT_EQ(test, get_unaligned_le64(swap + DCP_M4_SWAP_EDR_SCALE),
			0x3ff0000000000000ULL);
	KUNIT_EXPECT_EQ(test, get_unaligned_le64(swap + DCP_M4_SWAP_EDR_HEADROOM),
			0x3ff0000000000000ULL);
}

#define DCP_M4_CB_TAG(a, b, c, d) \
	((u32)(a) | ((u32)(b) << 8) | ((u32)(c) << 16) | ((u32)(d) << 24))

struct dcp_m4_d594_ctx {
	unsigned int calls;
	bool last_enabled;
	int ret;
};

static int d594_test_backlight_enable(void *cookie, bool enabled)
{
	struct dcp_m4_d594_ctx *ctx = cookie;

	ctx->calls++;
	ctx->last_enabled = enabled;
	return ctx->ret;
}

/* D594 enable_backlight_message_ap_gated dispatch: enabled=1, 0, absent, errors. */
static void d594_backlight_enable_dispatch(struct kunit *test)
{
	const u32 tag = DCP_M4_CB_TAG('D', '5', '9', '4');
	struct dcp_m4_d594_ctx ctx = {};
	const struct dcp_m4_callback_ops ops = {
		.backlight_enable = d594_test_backlight_enable,
	};
	const struct dcp_m4_callback_ops empty_ops = {};
	u8 in[4];

	put_unaligned_le32(1, in);
	KUNIT_EXPECT_EQ(test,
			dcp_m4_callback_dispatch_panel(&ops, &ctx, tag, false, in, 4, NULL, 0,
						       &dcp_m4_panel_j604),
			0);
	KUNIT_EXPECT_EQ(test, ctx.calls, 1U);
	KUNIT_EXPECT_TRUE(test, ctx.last_enabled);

	put_unaligned_le32(0, in);
	KUNIT_EXPECT_EQ(test,
			dcp_m4_callback_dispatch_panel(&ops, &ctx, tag, false, in, 4, NULL, 0,
						       &dcp_m4_panel_j604),
			0);
	KUNIT_EXPECT_EQ(test, ctx.calls, 2U);
	KUNIT_EXPECT_FALSE(test, ctx.last_enabled);

	/* Optional hook absent: acknowledged as a no-op. */
	put_unaligned_le32(1, in);
	KUNIT_EXPECT_EQ(test,
			dcp_m4_callback_dispatch_panel(&empty_ops, &ctx, tag, false, in, 4, NULL, 0,
						       &dcp_m4_panel_j604),
			0);
	KUNIT_EXPECT_EQ(test, ctx.calls, 2U);

	/* Negative error propagates; positive status becomes -EPROTO. */
	ctx.ret = -EIO;
	KUNIT_EXPECT_EQ(test,
			dcp_m4_callback_dispatch_panel(&ops, &ctx, tag, false, in, 4, NULL, 0,
						       &dcp_m4_panel_j604),
			-EIO);
	ctx.ret = 1;
	KUNIT_EXPECT_EQ(test,
			dcp_m4_callback_dispatch_panel(&ops, &ctx, tag, false, in, 4, NULL, 0,
						       &dcp_m4_panel_j604),
			-EPROTO);

	/* Wrong payload shape is rejected before invoking the hook. */
	ctx.ret = 0;
	ctx.calls = 0;
	KUNIT_EXPECT_EQ(test,
			dcp_m4_callback_dispatch_panel(&ops, &ctx, tag, false, in, 0, NULL, 0,
						       &dcp_m4_panel_j604),
			-EMSGSIZE);
	KUNIT_EXPECT_EQ(test, ctx.calls, 0U);
}

static struct kunit_case m4_frame_cases[] = {
	KUNIT_CASE(frame_interchange_layout),
	KUNIT_CASE(frame_interchange_modifiers),
	KUNIT_CASE(frame_interchange_encoding),
	KUNIT_CASE(frame_interchange_validation),
	KUNIT_CASE(frame_l10r_and_edr_encoding),
	KUNIT_CASE(edr_clear_swap_winds_down_without_bl_update),
	KUNIT_CASE(d594_backlight_enable_dispatch),
	{}
};

static struct kunit_suite m4_frame_suite = {
	.name = "apple-dcp-m4-frame",
	.test_cases = m4_frame_cases,
};

kunit_test_suite(m4_frame_suite);
MODULE_DESCRIPTION("T8132 internal panel frame and Apple Interchange tests");
MODULE_LICENSE("Dual MIT/GPL");
