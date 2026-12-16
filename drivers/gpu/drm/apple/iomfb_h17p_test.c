// SPDX-License-Identifier: GPL-2.0-only OR MIT
/* Copyright 2026 Ryan Murray */

#include <kunit/test.h>
#include <linux/module.h>
#include <linux/unaligned.h>

#include "dcp-internal.h"
#include "iomfb_h17p.h"

static void h17p_surface_wire_test(struct kunit *test)
{
	struct dcp_swap_submit_req_h17p *request;
	struct dcp_present_h17p *wire;
	struct dcp_surface *surface;
	u64 iova = 0x123456789aULL;

	request = kunit_kzalloc(test, sizeof(*request), GFP_KERNEL);
	wire = kunit_kmalloc(test, sizeof(*wire), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, request);
	KUNIT_ASSERT_NOT_NULL(test, wire);
	surface = &request->surf[0].base;
	memset(wire, 0xa5, sizeof(*wire));
	surface->is_premultiplied = 1;
	surface->plane_cnt = 1;
	surface->plane_cnt2 = 1;
	surface->format = DCP_FORMAT_BGRA;
	surface->xfer_func = DCP_XFER_FUNC_SRGB;
	surface->colorspace = DCP_COLORSPACE_P3_D65;
	surface->stride = 10176;
	surface->width = 2408;
	surface->height = 1506;
	surface->buf_size = 10176 * 1506;
	surface->planes[0].width = 2408;
	surface->planes[0].height = 1506;
	surface->planes[0].stride = 10176;
	surface->planes[0].size = 10176 * 1506;
	request->surf_iova[0] = iova;
	request->surf_null[0] = false;
	request->surf_null[1] = true;
	request->surf_null[2] = true;
	request->surf_null[3] = true;

	iomfb_serialize_present_h17p(wire, request);

	KUNIT_EXPECT_MEMEQ(test, wire->swap, &request->swap, sizeof(wire->swap));
	KUNIT_EXPECT_EQ(test, get_unaligned_le32((u8 *)wire + 0x593),
			DCP_FORMAT_BGRA);
	KUNIT_EXPECT_EQ(test, ((u8 *)wire)[0x59b], (u8)DCP_XFER_FUNC_SRGB);
	KUNIT_EXPECT_EQ(test, ((u8 *)wire)[0x59c], (u8)DCP_COLORSPACE_P3_D65);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32((u8 *)wire + 0x59d), 10176U);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32((u8 *)wire + 0x5a9), 2408U);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32((u8 *)wire + 0x5ad), 1506U);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32((u8 *)wire + 0x5b1),
			10176U * 1506U);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32((u8 *)wire + 0x5e1), 2408U);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32((u8 *)wire + 0x5e5), 1506U);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32((u8 *)wire + 0x5f1), 10176U);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32((u8 *)wire + 0x5f5),
			10176U * 1506U);
	KUNIT_EXPECT_EQ(test, get_unaligned_le64((u8 *)wire + 0xe38), iova);
	KUNIT_EXPECT_EQ(test, wire->tail[sizeof(wire->tail) - 2], 0U);
	KUNIT_EXPECT_EQ(test, wire->tail[sizeof(wire->tail) - 1], 0U);

	/* Source-tag changes must reach the wire without changing transfer. */
	surface->colorspace = DCP_COLORSPACE_UNSPECIFIED;
	iomfb_serialize_present_h17p(wire, request);
	KUNIT_EXPECT_EQ(test, ((u8 *)wire)[0x59b], (u8)DCP_XFER_FUNC_SRGB);
	KUNIT_EXPECT_EQ(test, ((u8 *)wire)[0x59c], (u8)DCP_COLORSPACE_UNSPECIFIED);
}

static void h17p_opaque_x_parameter_test(struct kunit *test)
{
	struct dcp_apply_property_h17p property = dcp_opaque_x_property_h17p();

	KUNIT_EXPECT_EQ(test, property.property, 0x49U);
	KUNIT_EXPECT_EQ(test, property.value, 0U);
}

static void h17p_callback_bounds_test(struct kunit *test)
{
	/* Every installed handler is reachable without failing the session. */
	KUNIT_EXPECT_EQ(test, iomfb_h17p_first_unbounded_callback(), -1);

	/* Startup observations stay exact. */
	KUNIT_EXPECT_TRUE(test, iomfb_validate_callback_h17p(114, 0x1044, 0x1004));
	KUNIT_EXPECT_FALSE(test, iomfb_validate_callback_h17p(114, 0x1044, 0x1008));
	KUNIT_EXPECT_FALSE(test, iomfb_validate_callback_h17p(590, 0x734, 0x0));

	/* Runtime callbacks must hold what their handlers read and write. */
	KUNIT_EXPECT_TRUE(test, iomfb_validate_callback_h17p(209, 0x0, 0x8));
	KUNIT_EXPECT_TRUE(test, iomfb_validate_callback_h17p(209, 0x4, 0xc));
	KUNIT_EXPECT_FALSE(test, iomfb_validate_callback_h17p(209, 0x0, 0x4));
	KUNIT_EXPECT_TRUE(test, iomfb_validate_callback_h17p(593, 0x4, 0x0));
	KUNIT_EXPECT_FALSE(test, iomfb_validate_callback_h17p(593, 0x2, 0x0));
	KUNIT_EXPECT_TRUE(test, iomfb_validate_callback_h17p(594, 0x4, 0x0));
	KUNIT_EXPECT_FALSE(test, iomfb_validate_callback_h17p(594, 0x0, 0x0));
	KUNIT_EXPECT_TRUE(test, iomfb_validate_callback_h17p(585, 0xe4, 0xe0));
	KUNIT_EXPECT_FALSE(test, iomfb_validate_callback_h17p(585, 0xe0, 0xe0));

	/* Tags without a handler or out of range never validate. */
	KUNIT_EXPECT_FALSE(test, iomfb_validate_callback_h17p(5, 0x0, 0x0));
	KUNIT_EXPECT_FALSE(test, iomfb_validate_callback_h17p(-1, 0x0, 0x0));
	KUNIT_EXPECT_FALSE(test, iomfb_validate_callback_h17p(IOMFB_MAX_CB, 0x0, 0x0));
}

static void h17p_present_abort_test(struct kunit *test)
{
	struct dcp_present_state_h17p state = {};

	/* An abort after acceptance ends the present without a completion. */
	KUNIT_ASSERT_TRUE(test, dcp_present_begin_h17p(&state, 7));
	KUNIT_ASSERT_TRUE(test, dcp_present_submit_h17p(&state, 7, true));
	KUNIT_EXPECT_FALSE(test, dcp_present_abort_h17p(&state, 6));
	KUNIT_EXPECT_TRUE(test, state.pending);
	KUNIT_EXPECT_FALSE(test, dcp_present_was_aborted_h17p(&state, 7));
	KUNIT_EXPECT_TRUE(test, dcp_present_abort_h17p(&state, 7));
	KUNIT_EXPECT_FALSE(test, state.pending);
	KUNIT_EXPECT_FALSE(test, dcp_present_complete_h17p(&state, 7));
	/* A late completion for it is recognisable as stale, not unexpected. */
	KUNIT_EXPECT_TRUE(test, dcp_present_was_aborted_h17p(&state, 7));
	KUNIT_EXPECT_FALSE(test, dcp_present_was_aborted_h17p(&state, 6));
	KUNIT_EXPECT_FALSE(test, dcp_present_abort_h17p(&state, 7));

	/* An abort before the submit reply leaves the reply to finish it. */
	KUNIT_ASSERT_TRUE(test, dcp_present_begin_h17p(&state, 8));
	KUNIT_EXPECT_TRUE(test, dcp_present_abort_h17p(&state, 8));
	KUNIT_EXPECT_TRUE(test, state.pending);
	KUNIT_EXPECT_TRUE(test, state.aborted);
	KUNIT_ASSERT_TRUE(test, dcp_present_submit_h17p(&state, 8, true));
	KUNIT_EXPECT_FALSE(test, state.pending);
	KUNIT_EXPECT_FALSE(test, dcp_present_complete_h17p(&state, 8));

	/* The next present starts clean and completes normally. */
	KUNIT_ASSERT_TRUE(test, dcp_present_begin_h17p(&state, 9));
	KUNIT_EXPECT_FALSE(test, state.aborted);
	KUNIT_ASSERT_TRUE(test, dcp_present_submit_h17p(&state, 9, true));
	KUNIT_EXPECT_TRUE(test, state.pending);
	/* A stale completion for 8 neither matches nor disturbs present 9. */
	KUNIT_EXPECT_FALSE(test, dcp_present_complete_h17p(&state, 8));
	KUNIT_EXPECT_TRUE(test, dcp_present_was_aborted_h17p(&state, 8));
	KUNIT_EXPECT_TRUE(test, state.pending);
	KUNIT_EXPECT_TRUE(test, dcp_present_complete_h17p(&state, 9));
	KUNIT_EXPECT_FALSE(test, state.pending);
	KUNIT_EXPECT_FALSE(test, dcp_present_was_aborted_h17p(&state, 9));
}

static void h17p_present_retire_test(struct kunit *test)
{
	struct dcp_present_state_h17p state = {};
	u32 id;

	/* Only an accepted present in flight is retired. */
	KUNIT_ASSERT_TRUE(test, dcp_present_begin_h17p(&state, 7));
	KUNIT_EXPECT_FALSE(test, dcp_present_retire_h17p(&state, 7));
	KUNIT_ASSERT_TRUE(test, dcp_present_submit_h17p(&state, 7, true));
	KUNIT_EXPECT_FALSE(test, dcp_present_retire_h17p(&state, 6));
	KUNIT_EXPECT_TRUE(test, dcp_present_retire_h17p(&state, 7));
	KUNIT_EXPECT_FALSE(test, state.pending);
	KUNIT_EXPECT_FALSE(test, dcp_present_complete_h17p(&state, 7));
	/* A late completion for it is recognisable; the firmware did not abort it. */
	KUNIT_EXPECT_TRUE(test, dcp_present_was_retired_h17p(&state, 7));
	KUNIT_EXPECT_FALSE(test, dcp_present_was_aborted_h17p(&state, 7));

	/* A second retirement keeps the first. */
	KUNIT_ASSERT_TRUE(test, dcp_present_begin_h17p(&state, 8));
	KUNIT_ASSERT_TRUE(test, dcp_present_submit_h17p(&state, 8, true));
	KUNIT_EXPECT_TRUE(test, dcp_present_retire_h17p(&state, 8));
	KUNIT_EXPECT_TRUE(test, dcp_present_was_retired_h17p(&state, 7));
	KUNIT_EXPECT_TRUE(test, dcp_present_was_retired_h17p(&state, 8));

	/* An abort is recorded apart from them. */
	KUNIT_ASSERT_TRUE(test, dcp_present_begin_h17p(&state, 9));
	KUNIT_ASSERT_TRUE(test, dcp_present_submit_h17p(&state, 9, true));
	KUNIT_EXPECT_TRUE(test, dcp_present_abort_h17p(&state, 9));
	KUNIT_EXPECT_TRUE(test, dcp_present_was_aborted_h17p(&state, 9));
	KUNIT_EXPECT_FALSE(test, dcp_present_was_retired_h17p(&state, 9));
	KUNIT_EXPECT_TRUE(test, dcp_present_was_retired_h17p(&state, 7));

	/* A late completion of 7 does not complete present 10 in flight. */
	KUNIT_ASSERT_TRUE(test, dcp_present_begin_h17p(&state, 10));
	KUNIT_ASSERT_TRUE(test, dcp_present_submit_h17p(&state, 10, true));
	KUNIT_EXPECT_FALSE(test, dcp_present_complete_h17p(&state, 7));
	KUNIT_EXPECT_TRUE(test, state.pending);
	KUNIT_EXPECT_TRUE(test, dcp_present_was_retired_h17p(&state, 7));

	/* Completing 10 shows the firmware is past 7 and 8; the abort is kept. */
	KUNIT_EXPECT_TRUE(test, dcp_present_complete_h17p(&state, 10));
	KUNIT_EXPECT_FALSE(test, dcp_present_was_retired_h17p(&state, 7));
	KUNIT_EXPECT_FALSE(test, dcp_present_was_retired_h17p(&state, 8));
	KUNIT_EXPECT_TRUE(test, dcp_present_was_aborted_h17p(&state, 9));

	/* At most IOMFB_DROPPED_MAX are kept: the next present stays in flight. */
	for (id = 100; id < 100 + IOMFB_DROPPED_MAX; id++) {
		KUNIT_ASSERT_TRUE(test, dcp_present_begin_h17p(&state, id));
		KUNIT_ASSERT_TRUE(test, dcp_present_submit_h17p(&state, id, true));
		KUNIT_ASSERT_TRUE(test, dcp_present_retire_h17p(&state, id));
	}
	KUNIT_ASSERT_TRUE(test, dcp_present_begin_h17p(&state, id));
	KUNIT_ASSERT_TRUE(test, dcp_present_submit_h17p(&state, id, true));
	KUNIT_EXPECT_FALSE(test, dcp_present_retire_h17p(&state, id));
	KUNIT_EXPECT_TRUE(test, state.pending);
	KUNIT_EXPECT_TRUE(test, dcp_present_was_retired_h17p(&state, 100));
	KUNIT_EXPECT_FALSE(test, dcp_present_was_retired_h17p(&state, id));
	KUNIT_EXPECT_TRUE(test, dcp_present_complete_h17p(&state, id));
}

static void h17p_interchange_surface_wire_test(struct kunit *test)
{
	struct dcp_swap_submit_req_h17p *request;
	struct dcp_present_h17p *wire;
	struct dcp_surface *surface;
	const struct dcp_surface *wire_surf;

	request = kunit_kzalloc(test, sizeof(*request), GFP_KERNEL);
	wire = kunit_kmalloc(test, sizeof(*wire), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, request);
	KUNIT_ASSERT_NOT_NULL(test, wire);
	surface = &request->surf[0].base;
	memset(wire, 0xa5, sizeof(*wire));

	surface->plane_cnt = 2;
	surface->plane_cnt2 = 2;
	surface->format = DCP_FORMAT_P420;
	surface->stride = 25600;
	surface->pix_size = 4;
	surface->pel_w = 3;
	surface->pel_h = 1;
	surface->width = 640;
	surface->height = 360;
	surface->buf_size = 481280;
	surface->has_comp = 1;
	surface->has_planes = 1;
	surface->has_compr_info = 1;

	surface->planes[0].width = 640;
	surface->planes[0].height = 360;
	surface->planes[0].stride = 25600;
	surface->planes[0].size = 323584;
	surface->planes[0].tile_size = 1280;
	surface->planes[0].tile_w = 32;
	surface->planes[0].tile_h = 32;
	surface->planes[0].address_fmt = DCP_ADDR_FMT_INTERCHANGE_TILED;
	surface->compression_info[0] = (struct dcp_compression_info){
		.tile_w = 32,
		.tile_h = 32,
		.metadata_offset = 307200,
		.data_offset = 0,
		.meta_bytes = 32,
		.tiles_w = 20,
		.tiles_h = 12,
		.compression_type = DCP_COMPRESSION_INTERCHANGE,
		.tile_bytes = 1280,
		.row_stride = 25600,
	};

	surface->planes[1].width = 320;
	surface->planes[1].height = 180;
	surface->planes[1].base = 323584;
	surface->planes[1].offset = 323584;
	surface->planes[1].stride = 12800;
	surface->planes[1].size = 157696;
	surface->planes[1].tile_size = 640;
	surface->planes[1].tile_w = 16;
	surface->planes[1].tile_h = 16;
	surface->planes[1].address_fmt = DCP_ADDR_FMT_INTERCHANGE_TILED;
	surface->compression_info[1] = (struct dcp_compression_info){
		.tile_w = 16,
		.tile_h = 16,
		.metadata_offset = 477184,
		.data_offset = 323584,
		.meta_bytes = 8,
		.tiles_w = 20,
		.tiles_h = 12,
		.compression_type = DCP_COMPRESSION_INTERCHANGE,
		.tile_bytes = 640,
		.row_stride = 12800,
	};

	request->surf_iova[0] = 0x100000000ULL;
	request->surf_null[0] = false;
	request->surf_null[1] = true;
	request->surf_null[2] = true;
	request->surf_null[3] = true;

	iomfb_serialize_present_h17p(wire, request);

	wire_surf = &wire->surf[0].base;
	KUNIT_EXPECT_EQ(test, wire_surf->format, DCP_FORMAT_P420);
	KUNIT_EXPECT_EQ(test, wire_surf->pix_size, (u16)4);
	KUNIT_EXPECT_EQ(test, wire_surf->pel_w, (u8)3);
	KUNIT_EXPECT_EQ(test, wire_surf->pel_h, (u8)1);
	KUNIT_EXPECT_EQ(test, wire_surf->has_compr_info, 1ULL);
	KUNIT_EXPECT_EQ(test, wire_surf->planes[0].address_fmt,
			(u8)DCP_ADDR_FMT_INTERCHANGE_TILED);
	KUNIT_EXPECT_EQ(test, wire_surf->planes[1].address_fmt,
			(u8)DCP_ADDR_FMT_INTERCHANGE_TILED);
	KUNIT_EXPECT_EQ(test, wire_surf->compression_info[0].compression_type,
			(u32)DCP_COMPRESSION_INTERCHANGE);
	KUNIT_EXPECT_EQ(test, wire_surf->compression_info[0].metadata_offset,
			307200U);
	KUNIT_EXPECT_EQ(test, wire_surf->compression_info[1].data_offset,
			323584U);
	KUNIT_EXPECT_EQ(test, wire_surf->compression_info[1].metadata_offset,
			477184U);
}

static void h17p_surface_element_geometry_hw_data_test(struct kunit *test)
{
	struct apple_dcp *dcp;

	dcp = kunit_kzalloc(test, sizeof(*dcp), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dcp);

	dcp->fw_compat = DCP_FIRMWARE_H17P;
	KUNIT_EXPECT_FALSE(test, dcp_surface_element_geometry(dcp));

	dcp->hw.surface_element_geometry = true;
	KUNIT_EXPECT_TRUE(test, dcp_surface_element_geometry(dcp));

	dcp->hw.surface_element_geometry = false;
	dcp->fw_compat = DCP_FIRMWARE_V_27_0;
	KUNIT_EXPECT_TRUE(test, dcp_surface_element_geometry(dcp));
}

static void h17p_interchange_policy_test(struct kunit *test)
{
	struct apple_dcp *dcp;

	dcp = kunit_kzalloc(test, sizeof(*dcp), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dcp);

	dcp->fw_compat = DCP_FIRMWARE_H17P;
	set_bit(0, dcp->iomfb_surfaces);
	KUNIT_EXPECT_FALSE(test, dcp_supports_interchange(dcp));

	/* Single-surface H17P opt-in allows Interchange. */
	dcp->hw.supports_interchange = true;
	KUNIT_EXPECT_TRUE(test, dcp_supports_interchange(dcp));

	/* A reserved capture indicator slot adds a second swap surface. */
	dcp->camera_ind.has_surf = true;
	KUNIT_EXPECT_FALSE(test, dcp_supports_interchange(dcp));

	/* Multiple DRM planes on H17P also stay linear-only. */
	dcp->camera_ind.has_surf = false;
	set_bit(1, dcp->iomfb_surfaces);
	KUNIT_EXPECT_FALSE(test, dcp_supports_interchange(dcp));

	/* Non-H17P profiles keep Interchange even with the capture indicator. */
	dcp->camera_ind.has_surf = true;
	dcp->hw.supports_interchange = false;
	dcp->fw_compat = DCP_FIRMWARE_V_27_0;
	KUNIT_EXPECT_TRUE(test, dcp_supports_interchange(dcp));

	dcp->fw_compat = DCP_FIRMWARE_V_13_5;
	KUNIT_EXPECT_TRUE(test, dcp_supports_interchange(dcp));
}

static struct kunit_case h17p_present_cases[] = {
	KUNIT_CASE(h17p_surface_wire_test),
	KUNIT_CASE(h17p_interchange_surface_wire_test),
	KUNIT_CASE(h17p_surface_element_geometry_hw_data_test),
	KUNIT_CASE(h17p_interchange_policy_test),
	KUNIT_CASE(h17p_opaque_x_parameter_test),
	KUNIT_CASE(h17p_callback_bounds_test),
	KUNIT_CASE(h17p_present_abort_test),
	KUNIT_CASE(h17p_present_retire_test),
	{}
};

static struct kunit_suite h17p_present_suite = {
	.name = "apple-dcp-h17p-present",
	.test_cases = h17p_present_cases,
};

kunit_test_suite(h17p_present_suite);

MODULE_LICENSE("Dual MIT/GPL");
