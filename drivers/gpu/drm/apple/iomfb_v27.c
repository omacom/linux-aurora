// SPDX-License-Identifier: GPL-2.0-only
/* Copyright The Asahi Linux Contributors */
/* Copyright 2026 Aurora Silicon */

#include <linux/align.h>
#include <linux/unaligned.h>
#include <linux/spinlock.h>
#include <kunit/visibility.h>

#include "dcp-link.h"
#include "iomfb_v27.h"
#include "iomfb_v12_3.h"
#include "iomfb_v13_3.h"
#include "version_utils.h"
#include "dcp-internal.h"

void iomfb_serialize_present_v27(struct dcp_swap_submit_req_v27 *wire,
				const struct dcp_swap_submit_req_h17p *request)
{
	/*
	 * The common geometry runs from swap_id through bg_color, and the tail
	 * from surf_iova to the end of the request. Both ranges span several
	 * fields, so copy them by offset from the start of each structure.
	 */
	size_t geom_dst = offsetof(struct dcp_swap_submit_req_v27, swap.swap_id);
	size_t geom_src = offsetof(struct dcp_swap_submit_req_h17p, swap.swap_id);
	size_t geom_size = offsetof(struct dcp_swap_v27, reserved_158) -
			   offsetof(struct dcp_swap_v27, swap_id);
	size_t tail_dst = offsetof(struct dcp_swap_submit_req_v27, surf_iova);
	size_t tail_src = offsetof(struct dcp_swap_submit_req_h17p, surf_iova);
	size_t tail_size = sizeof(*request) - tail_src;

	static_assert(offsetof(struct dcp_swap_submit_req_h17p, swap.swap_id) +
		      offsetof(struct dcp_swap_v27, reserved_158) -
		      offsetof(struct dcp_swap_v27, swap_id) <=
		      offsetof(struct dcp_swap_submit_req_h17p, swap) +
		      sizeof(request->swap));
	static_assert(sizeof(struct dcp_swap_submit_req_h17p) -
		      offsetof(struct dcp_swap_submit_req_h17p, surf_iova) <=
		      sizeof(struct dcp_swap_submit_req_v27) -
		      offsetof(struct dcp_swap_submit_req_v27, surf_iova));

	memset(wire, 0, sizeof(*wire));
	memcpy(wire->swap.timestamp, request->swap.timestamp,
	       sizeof(wire->swap.timestamp));
	wire->swap.unk_38 = request->swap.unk_38;
	memcpy((u8 *)wire + geom_dst, (const u8 *)request + geom_src, geom_size);
	memcpy(wire->surf, request->surf, sizeof(wire->surf));
	memcpy((u8 *)wire + tail_dst, (const u8 *)request + tail_src, tail_size);
}

/* The A407 request (dcp->v27_a407): the same fields, six surfaces more before the tail. */
void iomfb_serialize_present_v27_a407(struct dcp_swap_submit_req_v27_a407 *wire,
				      const struct dcp_swap_submit_req_h17p *request)
{
	/*
	 * The common geometry runs from swap_id through bg_color, across
	 * several fields, so copy it by offset from the start of each
	 * structure.  The tail is copied field by field: the A407 request puts
	 * six more surfaces before it, which are never presented.
	 */
	size_t geom_dst = offsetof(struct dcp_swap_submit_req_v27_a407, swap.swap_id);
	size_t geom_src = offsetof(struct dcp_swap_submit_req_h17p, swap.swap_id);
	size_t geom_size = offsetof(struct dcp_swap_v27, reserved_158) -
			   offsetof(struct dcp_swap_v27, swap_id);

	static_assert(offsetof(struct dcp_swap_submit_req_h17p, swap.swap_id) +
		      offsetof(struct dcp_swap_v27, reserved_158) -
		      offsetof(struct dcp_swap_v27, swap_id) <=
		      offsetof(struct dcp_swap_submit_req_h17p, swap) +
		      sizeof(request->swap));
	static_assert(sizeof(wire->surf_iova) == sizeof(request->surf_iova));
	static_assert(sizeof(wire->unk_u64_a) == sizeof(request->unk_u64_a));
	static_assert(sizeof(wire->surf_null) == sizeof(request->surf_null));

	memset(wire, 0, sizeof(*wire));
	memcpy(wire->swap.timestamp, request->swap.timestamp,
	       sizeof(wire->swap.timestamp));
	wire->swap.unk_38 = request->swap.unk_38;
	memcpy((u8 *)wire + geom_dst, (const u8 *)request + geom_src, geom_size);
	memcpy(wire->surf, request->surf, sizeof(wire->surf));
	memcpy(wire->surf_iova, request->surf_iova, sizeof(wire->surf_iova));
	memcpy(wire->unk_u64_a, request->unk_u64_a, sizeof(wire->unk_u64_a));
	wire->unkbool = request->unkbool;
	wire->unkdouble = request->unkdouble;
	wire->unkU64 = request->unkU64;
	wire->unkbool2 = request->unkbool2;
	wire->clear = request->clear;
	wire->unkU32Ptr = request->unkU32Ptr;
	wire->swap_null = request->swap_null;
	memcpy(wire->surf_null, request->surf_null, sizeof(wire->surf_null));
	memset(wire->surf2_null, 1, sizeof(wire->surf2_null));
	wire->unkoutbool_null = request->unkoutbool_null;
	wire->unknown_pointer_null = request->unknown_pointer_null;
	wire->unknown_output_null = request->unknown_output_null;
}

struct dcp_h17p_hotplug_request {
	__le64 connected;
	u8 tiled_display[0x4c];
	u8 tiled_display_null;
	u8 padding[3];
} __packed;

struct dcp_h17p_swap_info_request {
	u8 swap_info[0xe0];
	u8 swap_info_null;
	u8 padding[3];
} __packed;

static_assert(sizeof(struct dcp_h17p_hotplug_request) == 0x58);
static_assert(sizeof(struct dcp_h17p_swap_info_request) == 0xe4);

static_assert(sizeof(struct dc_swap_complete_resp_h17p) == 0x730);
static_assert(offsetof(struct dc_swap_complete_resp_h17p, swap_id) == 0);
static_assert(offsetof(struct dcp_swap_v27, brightness_update) == 0x354);
static_assert(offsetof(struct dcp_swap_v27, brightness_nits) == 0x35e);
static_assert(sizeof(struct dcp_swap_v27) == 0x6e0);

/* Firmware 27.0, the build Aurora's t6050-gpu table was written for. */
static const struct dcp_method_entry dcp_methods_27_0[dcpep_num_methods] = {
	IOMFB_METHOD("A000", dcpep_late_init_signal),
	IOMFB_METHOD("A027", dcpep_setup_video_limits),
	IOMFB_METHOD("A136", iomfbep_a131_pmu_service_matched),
	IOMFB_METHOD("A137", iomfbep_a132_backlight_service_matched),
	IOMFB_METHOD("A389", dcpep_set_create_dfb),
	IOMFB_METHOD("A390", iomfbep_a358_vi_set_temperature_hint),
	IOMFB_METHOD("A401", dcpep_start_signal),
	IOMFB_METHOD("A406", dcpep_swap_start),
	IOMFB_METHOD("A408", dcpep_swap_submit),
	IOMFB_METHOD("A411", dcpep_set_display_device),
	IOMFB_METHOD("A412", dcpep_is_main_display),
	IOMFB_METHOD("A413", dcpep_set_digital_out_mode),
	IOMFB_METHOD("A423", iomfbep_set_matrix),
	IOMFB_METHOD("A427", iomfbep_get_color_remap_mode),
	IOMFB_METHOD("A450", dcpep_set_parameter_dcp),
	IOMFB_METHOD("A454", dcpep_create_default_fb),
	IOMFB_METHOD("A037", dcpep_get_dfb_compression_info),
	IOMFB_METHOD("A036", dcpep_get_dfb_info),
	IOMFB_METHOD("A103", dcpep_get_dfb_layout),
	IOMFB_METHOD("A453", dcpep_get_dfb_state),
	IOMFB_METHOD("A104", dcpep_set_dfb_dimensions),
	IOMFB_METHOD("A105", dcpep_commit_dfb_info),
	IOMFB_METHOD("A035", dcpep_dfb_query),
	IOMFB_METHOD("A384", dcpep_dfb_ready_query),
	IOMFB_METHOD("A353", dcpep_pipe_query_353),
	IOMFB_METHOD("A352", dcpep_pipe_set_352),
	IOMFB_METHOD("A415", dcpep_pipe_cfg_415),
	IOMFB_METHOD("A033", dcpep_pipe_cfg_031),
	IOMFB_METHOD("A414", dcpep_pipe_cfg_414),
	IOMFB_METHOD("A489", dcpep_pipe_query_478),
	IOMFB_METHOD("A485", dcpep_pipe_query_474),
	IOMFB_METHOD("A487", dcpep_pipe_set_476),
	IOMFB_METHOD("A428", iomfbep_set_brightness_correction),
	IOMFB_METHOD("A458", dcpep_enable_disable_video_power_savings),
	IOMFB_METHOD("A466", dcpep_first_client_open),
	IOMFB_METHOD("A467", iomfbep_last_client_close),
	IOMFB_METHOD("A475", dcpep_set_display_refresh_properties),
	IOMFB_METHOD("A478", dcpep_flush_supports_power),
	IOMFB_METHOD("A479", iomfbep_abort_swaps_dcp),
	IOMFB_METHOD("A484", dcpep_set_power_state),
	IOMFB_METHOD("A483", dcpep_register_dfb_surface),
	/*
	 * The AP link's release, unnamed: H17P's and 26.6's A500, (0x4, 0). The 27.0 firmware
	 * still dispatches it as A500 (t8142dcp 1317.1.1: cmp 'A500', then 'A500' | 1), unlike
	 * the IOMFB calls around it; 27.2 moved both to A550/A551.
	 */
	IOMFB_METHOD("A500", dcpep_unnamed_500),
	IOMFB_METHOD("A115", dcpep_v27_sleep_a115),
	IOMFB_METHOD("A442", dcpep_v27_wake_a442),
	IOMFB_METHOD("A360", dcpep_v27_peer_a360),
	IOMFB_METHOD("A361", dcpep_v27_peer_a361),
	IOMFB_METHOD("A362", dcpep_v27_peer_a362),
	IOMFB_METHOD("A364", dcpep_v27_peer_a364),
	IOMFB_METHOD("A365", dcpep_v27_peer_a365),
	IOMFB_METHOD("A366", dcpep_v27_peer_a366),
	IOMFB_METHOD("A367", dcpep_v27_peer_a367),
	IOMFB_METHOD("A368", dcpep_v27_peer_a368),
	IOMFB_METHOD("A369", dcpep_v27_peer_a369),
	IOMFB_METHOD("A370", dcpep_v27_peer_a370),
	IOMFB_METHOD("A371", dcpep_v27_peer_a371),
	IOMFB_METHOD("A372", dcpep_v27_peer_a372),
	IOMFB_METHOD("A373", dcpep_v27_peer_a373),
	IOMFB_METHOD("A449", dcpep_v27_peer_a449),
};

/*
 * Firmware 27.2 renumbered the AP methods: UnifiedPipeline2 grew into
 * A400/A401, so IOMobileFramebufferAP moved up by 50 (start_signal A451,
 * get_color_remap_mode A477), and set_create_DFB and vi_set_temperature_hint
 * up by one. The UPPipe A0xx and A1xx IDs are unchanged. The firmware rejects
 * an unknown tag with a panic ("link_rpc_lookup callback not found").
 * dfb_ready_query is A385, one above its 27.0 ID: the 27.3 trace sends it
 * there, and the J813's DCP answers it at A385 on 27.2.
 */
static const struct dcp_method_entry dcp_methods_27_2[dcpep_num_methods] = {
	IOMFB_METHOD("A000", dcpep_late_init_signal),
	IOMFB_METHOD("A027", dcpep_setup_video_limits),
	IOMFB_METHOD("A136", iomfbep_a131_pmu_service_matched),
	IOMFB_METHOD("A137", iomfbep_a132_backlight_service_matched),
	IOMFB_METHOD("A390", dcpep_set_create_dfb),
	IOMFB_METHOD("A391", iomfbep_a358_vi_set_temperature_hint),
	IOMFB_METHOD("A451", dcpep_start_signal),
	IOMFB_METHOD("A456", dcpep_swap_start),
	IOMFB_METHOD("A458", dcpep_swap_submit),
	IOMFB_METHOD("A461", dcpep_set_display_device),
	IOMFB_METHOD("A462", dcpep_is_main_display),
	IOMFB_METHOD("A463", dcpep_set_digital_out_mode),
	IOMFB_METHOD("A473", iomfbep_set_matrix),
	IOMFB_METHOD("A477", iomfbep_get_color_remap_mode),
	IOMFB_METHOD("A500", dcpep_set_parameter_dcp),
	IOMFB_METHOD("A504", dcpep_create_default_fb),
	IOMFB_METHOD("A037", dcpep_get_dfb_compression_info),
	IOMFB_METHOD("A036", dcpep_get_dfb_info),
	IOMFB_METHOD("A103", dcpep_get_dfb_layout),
	IOMFB_METHOD("A503", dcpep_get_dfb_state),
	IOMFB_METHOD("A104", dcpep_set_dfb_dimensions),
	IOMFB_METHOD("A105", dcpep_commit_dfb_info),
	IOMFB_METHOD("A035", dcpep_dfb_query),
	IOMFB_METHOD("A385", dcpep_dfb_ready_query),
	IOMFB_METHOD("A353", dcpep_pipe_query_353),
	IOMFB_METHOD("A352", dcpep_pipe_set_352),
	IOMFB_METHOD("A465", dcpep_pipe_cfg_415),
	IOMFB_METHOD("A033", dcpep_pipe_cfg_031),
	IOMFB_METHOD("A464", dcpep_pipe_cfg_414),
	IOMFB_METHOD("A539", dcpep_pipe_query_478),
	IOMFB_METHOD("A535", dcpep_pipe_query_474),
	IOMFB_METHOD("A537", dcpep_pipe_set_476),
	IOMFB_METHOD("A478", iomfbep_set_brightness_correction),
	IOMFB_METHOD("A508", dcpep_enable_disable_video_power_savings),
	IOMFB_METHOD("A516", dcpep_first_client_open),
	IOMFB_METHOD("A517", iomfbep_last_client_close),
	IOMFB_METHOD("A525", dcpep_set_display_refresh_properties),
	IOMFB_METHOD("A528", dcpep_flush_supports_power),
	IOMFB_METHOD("A529", iomfbep_abort_swaps_dcp),
	IOMFB_METHOD("A534", dcpep_set_power_state),
	IOMFB_METHOD("A533", dcpep_register_dfb_surface),
	/*
	 * The AP link's release: t8142dcp 26B123 compares 'A550', then 'A550' | 1, in the
	 * dispatch where 26A428's compares 'A500' (0x1df68c vs 0x1de0dc, same code).
	 */
	IOMFB_METHOD("A550", dcpep_unnamed_500),
	IOMFB_METHOD("A115", dcpep_v27_sleep_a115),
	IOMFB_METHOD("A492", dcpep_v27_wake_a442),
	IOMFB_METHOD("A360", dcpep_v27_peer_a360),
	IOMFB_METHOD("A361", dcpep_v27_peer_a361),
	IOMFB_METHOD("A362", dcpep_v27_peer_a362),
	IOMFB_METHOD("A364", dcpep_v27_peer_a364),
	IOMFB_METHOD("A365", dcpep_v27_peer_a365),
	IOMFB_METHOD("A366", dcpep_v27_peer_a366),
	IOMFB_METHOD("A367", dcpep_v27_peer_a367),
	IOMFB_METHOD("A368", dcpep_v27_peer_a368),
	IOMFB_METHOD("A369", dcpep_v27_peer_a369),
	IOMFB_METHOD("A370", dcpep_v27_peer_a370),
	IOMFB_METHOD("A371", dcpep_v27_peer_a371),
	IOMFB_METHOD("A372", dcpep_v27_peer_a372),
	IOMFB_METHOD("A373", dcpep_v27_peer_a373),
	IOMFB_METHOD("A499", dcpep_v27_peer_a449),
	/*
	 * UPPipe A007: 4 bytes in, 0 out. One 32-bit word, the colour
	 * manager mode, and no reply. After a mode set with a PQ EOTF the
	 * firmware runs mode 1; A007(0) sets mode 0 (dcp_v27_set_cm_mode()).
	 */
	IOMFB_METHOD("A007", dcpep_v27_cm_mode_a007),
	/* Block set/get: dcp_panel_clear_layer0_curve(). */
	IOMFB_METHOD("A119", dcpep_v27_set_block_a119),
	IOMFB_METHOD("A120", dcpep_v27_get_block_a120),
};

/*
 * Firmware 27.2 on the H17P display processor (T8140, J700): the 27.2 table
 * above with the platform method range A020-A044 renumbered. The H17P build
 * has three methods fewer there (A020-A022 of the common build have no H17P
 * counterpart) and numbers A023-A044 three lower; every other ID, and the
 * request and reply size of every method, is that of the common 27.2 build.
 * Measured statically on the macOS 27.2 restore image (26B123; 26B131 is the
 * same) for Mac17,5: the request and reply size of each ID, compared with the
 * common build's. iomfb_v27_test checks this table against that rule.
 */
static const struct dcp_method_entry dcp_methods_27_2_h17p[dcpep_num_methods] = {
	IOMFB_METHOD("A000", dcpep_late_init_signal),
	IOMFB_METHOD("A024", dcpep_setup_video_limits),
	IOMFB_METHOD("A136", iomfbep_a131_pmu_service_matched),
	IOMFB_METHOD("A137", iomfbep_a132_backlight_service_matched),
	IOMFB_METHOD("A390", dcpep_set_create_dfb),
	IOMFB_METHOD("A391", iomfbep_a358_vi_set_temperature_hint),
	IOMFB_METHOD("A451", dcpep_start_signal),
	IOMFB_METHOD("A456", dcpep_swap_start),
	IOMFB_METHOD("A458", dcpep_swap_submit),
	IOMFB_METHOD("A461", dcpep_set_display_device),
	IOMFB_METHOD("A462", dcpep_is_main_display),
	IOMFB_METHOD("A463", dcpep_set_digital_out_mode),
	IOMFB_METHOD("A473", iomfbep_set_matrix),
	IOMFB_METHOD("A477", iomfbep_get_color_remap_mode),
	IOMFB_METHOD("A500", dcpep_set_parameter_dcp),
	IOMFB_METHOD("A504", dcpep_create_default_fb),
	IOMFB_METHOD("A034", dcpep_get_dfb_compression_info),
	IOMFB_METHOD("A033", dcpep_get_dfb_info),
	IOMFB_METHOD("A103", dcpep_get_dfb_layout),
	IOMFB_METHOD("A503", dcpep_get_dfb_state),
	IOMFB_METHOD("A104", dcpep_set_dfb_dimensions),
	IOMFB_METHOD("A105", dcpep_commit_dfb_info),
	IOMFB_METHOD("A032", dcpep_dfb_query),
	IOMFB_METHOD("A385", dcpep_dfb_ready_query),
	IOMFB_METHOD("A353", dcpep_pipe_query_353),
	IOMFB_METHOD("A352", dcpep_pipe_set_352),
	IOMFB_METHOD("A465", dcpep_pipe_cfg_415),
	IOMFB_METHOD("A030", dcpep_pipe_cfg_031),
	IOMFB_METHOD("A464", dcpep_pipe_cfg_414),
	IOMFB_METHOD("A539", dcpep_pipe_query_478),
	IOMFB_METHOD("A535", dcpep_pipe_query_474),
	IOMFB_METHOD("A537", dcpep_pipe_set_476),
	IOMFB_METHOD("A478", iomfbep_set_brightness_correction),
	IOMFB_METHOD("A508", dcpep_enable_disable_video_power_savings),
	IOMFB_METHOD("A516", dcpep_first_client_open),
	IOMFB_METHOD("A517", iomfbep_last_client_close),
	IOMFB_METHOD("A525", dcpep_set_display_refresh_properties),
	IOMFB_METHOD("A528", dcpep_flush_supports_power),
	IOMFB_METHOD("A529", iomfbep_abort_swaps_dcp),
	IOMFB_METHOD("A534", dcpep_set_power_state),
	IOMFB_METHOD("A533", dcpep_register_dfb_surface),
	IOMFB_METHOD("A550", dcpep_unnamed_500),
	IOMFB_METHOD("A115", dcpep_v27_sleep_a115),
	IOMFB_METHOD("A492", dcpep_v27_wake_a442),
	IOMFB_METHOD("A360", dcpep_v27_peer_a360),
	IOMFB_METHOD("A361", dcpep_v27_peer_a361),
	IOMFB_METHOD("A362", dcpep_v27_peer_a362),
	IOMFB_METHOD("A364", dcpep_v27_peer_a364),
	IOMFB_METHOD("A365", dcpep_v27_peer_a365),
	IOMFB_METHOD("A366", dcpep_v27_peer_a366),
	IOMFB_METHOD("A367", dcpep_v27_peer_a367),
	IOMFB_METHOD("A368", dcpep_v27_peer_a368),
	IOMFB_METHOD("A369", dcpep_v27_peer_a369),
	IOMFB_METHOD("A370", dcpep_v27_peer_a370),
	IOMFB_METHOD("A371", dcpep_v27_peer_a371),
	IOMFB_METHOD("A372", dcpep_v27_peer_a372),
	IOMFB_METHOD("A373", dcpep_v27_peer_a373),
	IOMFB_METHOD("A499", dcpep_v27_peer_a449),
	IOMFB_METHOD("A007", dcpep_v27_cm_mode_a007),
	IOMFB_METHOD("A119", dcpep_v27_set_block_a119),
	IOMFB_METHOD("A120", dcpep_v27_get_block_a120),
};

/*
 * Firmware 27.3: only the methods seen, with the request and reply sizes this
 * driver uses, in a trace of the calls the macOS 27.3 display driver makes to
 * the DCP of a J716s while it starts. Three are one above their 27.2 IDs
 * (set_display_refresh_properties A526, flush_supports_power A529,
 * register_dfb_surface A534) and create_default_fb is still A504, so 27.3 has
 * one more method somewhere between those. That trace has no display client,
 * so it has no mode set, swap or power state call, and the methods it does not
 * show have no entry here. Until a trace shows them the table is incomplete
 * and the driver does not start this firmware (iomfb_v27_missing_method()).
 */
static const struct dcp_method_entry dcp_methods_27_3[dcpep_num_methods] = {
	IOMFB_METHOD("A000", dcpep_late_init_signal),
	IOMFB_METHOD("A027", dcpep_setup_video_limits),
	IOMFB_METHOD("A136", iomfbep_a131_pmu_service_matched),
	IOMFB_METHOD("A137", iomfbep_a132_backlight_service_matched),
	IOMFB_METHOD("A390", dcpep_set_create_dfb),
	IOMFB_METHOD("A391", iomfbep_a358_vi_set_temperature_hint),
	IOMFB_METHOD("A451", dcpep_start_signal),
	IOMFB_METHOD("A504", dcpep_create_default_fb),
	IOMFB_METHOD("A037", dcpep_get_dfb_compression_info),
	IOMFB_METHOD("A036", dcpep_get_dfb_info),
	IOMFB_METHOD("A103", dcpep_get_dfb_layout),
	IOMFB_METHOD("A503", dcpep_get_dfb_state),
	IOMFB_METHOD("A104", dcpep_set_dfb_dimensions),
	IOMFB_METHOD("A105", dcpep_commit_dfb_info),
	IOMFB_METHOD("A035", dcpep_dfb_query),
	IOMFB_METHOD("A385", dcpep_dfb_ready_query),
	IOMFB_METHOD("A353", dcpep_pipe_query_353),
	IOMFB_METHOD("A526", dcpep_set_display_refresh_properties),
	IOMFB_METHOD("A529", dcpep_flush_supports_power),
	IOMFB_METHOD("A534", dcpep_register_dfb_surface),
};

/*
 * The table of @compat for the method variant of a display processor whose
 * match data names one (struct apple_dcp_hw_data.v27_variant); NULL if the
 * build has no table for that variant, so it is not started.
 */
const struct dcp_method_entry *iomfb_v27_variant_methods(const char *compat,
							 enum dcp_v27_variant variant)
{
	switch (variant) {
	case DCP_V27_VARIANT_COMMON:
		return iomfb_v27_methods(compat);
	case DCP_V27_VARIANT_H17P:
		if (!strcmp(compat, "27.2.0"))
			return dcp_methods_27_2_h17p;
		return NULL;
	case DCP_V27_VARIANT_NONE:
		return NULL;
	}
	return NULL;
}

const struct dcp_method_entry *iomfb_v27_methods(const char *compat)
{
	if (!strcmp(compat, "27.0.0"))
		return dcp_methods_27_0;
	if (!strcmp(compat, "27.2.0"))
		return dcp_methods_27_2;
	if (!strcmp(compat, "27.3.0"))
		return dcp_methods_27_3;
	return NULL;
}

/*
 * The A352 applyProperty id that makes a firmware 27 panel pipe take the
 * fourth byte of an XRGB surface as opaque, for the build of @methods; 0 if
 * not known. Sent with value 0.
 *
 * 27.3: 0x4f. With it sent, an XRGB8888 surface with X = 0 kept the K114c
 * panel lit with the current frame in 41 of 41 camera samples, where
 * 0x49, accepted with status 0, left it dark (linux#1878). The 27.3 table
 * here has no A352 entry, so this driver never sends it on 27.3
 * (iomfb_v27_opaque_x_id()); the id is kept as the measured reference.
 *
 * 27.2, the only build this driver sends it on: 0x4f, as on 27.3. macOS
 * 27.2.1 on the K114s uses A352 0x49 as 27.3 does, not as opaque-X: it
 * sets it to 1 on entering a PQ mode and back to 0 on leaving it (our HV
 * trace of its DCP calls, traces/display/20261129-hv-dcp). Measured on the
 * K114s (T6050) eDP: the firmware accepts it, and XRGB8888/XBGR8888 with
 * X = 0, 0xff or mixed then give the opaque ARGB blend CRC, also after
 * DPMS and s2idle (linux#4663, linux#4453).
 *
 * 27.0 (J714s) has no known id and keeps the alpha-only primary.
 */
u32 iomfb_v27_opaque_x_property(const struct dcp_method_entry *methods)
{
	if (methods == dcp_methods_27_2 || methods == dcp_methods_27_2_h17p ||
	    methods == dcp_methods_27_3)
		return 0x4f;
	return 0;
}

/*
 * Whether the id above is verified for the build of @methods, so that an
 * alpha-only primary (T8142, T6041) offers XRGB8888 and XBGR8888 on its
 * strength (iomfb_v27_opaque_x_offers_xrgb()). 27.2 is: the K114s row
 * (linux#4663) showed the property accepted and XRGB scanned out opaque
 * whatever the X byte. A build is marked only after such a row.
 */
bool iomfb_v27_opaque_x_verified(const struct dcp_method_entry *methods)
{
	return methods && methods == dcp_methods_27_2;
}

/*
 * Translate @tag, a 27.0 ID named directly by sleep or paired-mode callers,
 * into the build of @methods (4 bytes in @out). On 27.0 (including the J714s
 * copy) the tag is sent unchanged. On a renumbered build every ID must come
 * from @methods; a missing entry returns -EOPNOTSUPP instead of sending an
 * unknown tag that would panic the firmware.
 */
int iomfb_v27_tag(const struct dcp_method_entry *methods, const char *tag, char *out)
{
	unsigned int i;
	char in[4];

	if (!methods)
		return -EOPNOTSUPP;
	memcpy(in, tag, 4);
	if (!iomfb_v27_methods_renumbered(methods)) {
		memcpy(out, in, 4);
		return 0;
	}
	for (i = 0; i < dcpep_num_methods; i++) {
		if (dcp_methods_27_0[i].tag[0] && !memcmp(dcp_methods_27_0[i].tag, in, 4)) {
			if (!methods[i].tag[0])
				return -EOPNOTSUPP;
			memcpy(out, methods[i].tag, 4);
			return 0;
		}
	}
	return -EOPNOTSUPP;
}

/* Whether @methods is a build's table whose AP method IDs differ from 27.0's. */
bool iomfb_v27_methods_renumbered(const struct dcp_method_entry *methods)
{
	unsigned int i;

	if (!methods || methods == dcp_methods_27_0)
		return false;
	for (i = 0; i < dcpep_num_methods; i++) {
		if (memcmp(methods[i].tag, dcp_methods_27_0[i].tag, 4) &&
		    !(i == dcpep_swap_submit && !memcmp(methods[i].tag, "A407", 4)))
			return true;
	}
	return false;
}

static const enum dcpep_method iomfb_v27_sleep_methods[] = {
	dcpep_is_main_display,
	dcpep_pipe_cfg_414,
	dcpep_set_power_state,
	dcpep_pipe_set_476,
	dcpep_pipe_query_478,
	dcpep_unnamed_500,
	dcpep_v27_sleep_a115,
	dcpep_v27_wake_a442,
};

/* Whether @methods names an ID for every call the firmware 27 display sleep sends. */
bool iomfb_v27_sleep_methods_complete(const struct dcp_method_entry *methods)
{
	unsigned int i;

	if (!methods)
		return false;
	for (i = 0; i < ARRAY_SIZE(iomfb_v27_sleep_methods); i++) {
		if (!methods[iomfb_v27_sleep_methods[i]].tag[0])
			return false;
	}
	return true;
}

/*
 * The 27.0 table for the J714s, the board the firmware 27 sleep has run on (dcp->v27_j714s): a
 * copy with the sleep's A500 added. The shared table keeps the methods it had, so every other
 * machine sends what it sent, and a 27.2 or 27.3 build is judged against the same list as
 * before (iomfb_v27_missing_method()). NULL if @methods is not the 27.0 table or the copy
 * cannot be made.
 */
const struct dcp_method_entry *iomfb_v27_methods_j714s(struct device *dev,
						       const struct dcp_method_entry *methods)
{
	static const struct dcp_method_entry a500 = { "dcpep_unnamed_500", { 'A', '5', '0', '0' } };
	struct dcp_method_entry *table;

	if (methods != dcp_methods_27_0)
		return NULL;
	table = devm_kmemdup(dev, dcp_methods_27_0, sizeof(dcp_methods_27_0), GFP_KERNEL);
	if (!table)
		return NULL;
	table[dcpep_unnamed_500] = a500;
	/* macOS 27 submits every swap with A407 (the H17P table's A408 is not used). */
	memcpy(table[dcpep_swap_submit].tag, "A407", sizeof(table[dcpep_swap_submit].tag));
	return table;
}

/*
 * The driver sends every method of the 27.0 table. dfb_ready_query is the one
 * it leaves out for a build whose table has no ID for it (boot_5()). Return
 * the name of the first other method @methods has no ID for, with their number
 * in @count, or NULL if the table is complete. A method without an ID would go
 * out with an empty tag, which the firmware answers with a panic, so a build
 * with an incomplete table must not be started.
 */
const char *iomfb_v27_missing_method(const struct dcp_method_entry *methods,
				     unsigned int *count)
{
	const char *first = NULL;
	unsigned int i;

	*count = 0;
	for (i = 0; i < dcpep_num_methods; i++) {
		/*
		 * Only sleep and paired-mode paths send unnamed_500 and the
		 * v27-optional entries; each checks the build's table before
		 * sending.
		 */
		if (!dcp_methods_27_0[i].tag[0] || methods[i].tag[0] ||
		    i == dcpep_dfb_ready_query || i == dcpep_unnamed_500 ||
		    i >= dcpep_v27_sleep_a115)
			continue;
		if (!first)
			first = dcp_methods_27_0[i].name;
		(*count)++;
	}
	return first;
}

/* The template's calls resolve through the table probe chose for this build. */
#define dcp_methods (dcp->v27_methods)

#define iomfb_modeset_h17p iomfb_modeset_v27
#define iomfb_flush_h17p iomfb_flush_v27
#define iomfb_poweron_h17p iomfb_poweron_v27
#define iomfb_poweroff_h17p iomfb_poweroff_v27
#define iomfb_sleep_h17p iomfb_sleep_v27
#define iomfb_shutdown_h17p iomfb_shutdown_v27
#define iomfb_present_backlight_h17p iomfb_present_backlight_v27
#define iomfb_present_matrix_h17p iomfb_present_matrix_v27
#define iomfb_s2r_500_h17p iomfb_s2r_500_v27
#define iomfb_s2r_power_h17p iomfb_s2r_power_v27
#define DCP_FW h17p
#define DCP_FW_VER DCP_FW_VERSION(27, 0, 0)

#include "iomfb_template.c"

static_assert(sizeof(struct dcp_v27_rt_bw_extended_reply) == 0x2c);

/*
 * D003: encode the bandwidth reply into @out. The request must be complete,
 * and only the short (0x14) and extended (0x2c) reply layouts are filled.
 * Without a separate doorbell register, the extended reply also names an
 * 8-byte aligned slot at @offset inside the @window_size bytes mapped; with
 * a separate doorbell (a 4-byte PMGR scratch register), leave the extended
 * slot offset and size clear so firmware does not issue an 8-byte store to
 * a 4-byte register.
 */
VISIBLE_IF_KUNIT int dcp_v27_rt_bw_reply(void *out, u32 out_len,
					 const void *in, u32 in_len,
					 u64 scratch, u32 offset,
					 u64 window_size, bool has_doorbell)
{
	const struct apple_dcp_h17p_rt_bw_request *request = in;
	struct dcp_v27_rt_bw_extended_reply *reply = out;

	if (in_len < sizeof(*request))
		return -EINVAL;

	if (out_len == sizeof(struct apple_dcp_h17p_rt_bw_reply))
		return apple_dcp_h17p_rt_bw_encode_reply(request, out, scratch, 0);

	if (out_len != sizeof(*reply) || le32_to_cpu(request->config_null) & 1)
		return -EINVAL;

	if (has_doorbell) {
		if (!IS_ALIGNED(offset, sizeof(u32)) ||
		    window_size < sizeof(u32) ||
		    offset > window_size - sizeof(u32))
			return -EINVAL;

		memset(reply, 0, sizeof(*reply));
		apple_dcp_h17p_rt_bw_encode(&reply->config, scratch, 0);
		return 0;
	}

	if (!IS_ALIGNED(offset, sizeof(u64)) ||
	    window_size < sizeof(u64) || offset > window_size - sizeof(u64))
		return -EINVAL;

	/* The extended reply also locates the 8-byte slot relative to its window. */
	memset(reply, 0, sizeof(*reply));
	apple_dcp_h17p_rt_bw_encode(&reply->config, scratch, 0);
	reply->scratch_offset = cpu_to_le32(offset);
	reply->scratch_size = cpu_to_le32(sizeof(u64));
	reply->status = cpu_to_le32(0);
	return 0;
}

static bool trampoline_rt_bandwidth_h17p(struct apple_dcp *dcp, int tag,
					 void *out, void *in)
{
	const struct dcp_packet_header *header = in - sizeof(*header);
	u32 offset = dcp->disp_bw_scratch_offset;
	u64 scratch = dcp->disp_firmware_base[dcp->disp_bw_scratch_index] +
		      offset;

	trace_iomfb_callback(dcp, tag, __func__);
	/* On failure the reply stays as cleared before the callback ran. */
	if (dcp_v27_rt_bw_reply(out, header->out_len, in, header->in_len,
				scratch, offset,
				resource_size(&dcp->disp_bw_scratch_res),
				dcp->disp_bw_doorbell_index != 0))
		dev_warn(dcp->dev, "D003 bandwidth request is malformed\n");
	return true;
}

static bool trampoline_get_frequency_v27(struct apple_dcp *dcp, int tag,
					void *out, void *in)
{
	const struct apple_dcp_h17p_clock_request *request = in;
	u32 index = le32_to_cpu(request->clock_id);
	u64 rate = 0;

	if (index < dcp->num_firmware_clocks)
		rate = clk_get_rate(dcp->firmware_clocks[index].clk);
	else if (dcp->num_firmware_clocks)
		dev_err(dcp->dev, "DCP requested undeclared provider clock index %u\n",
			index);
	/* Without a table (most external processors) 0 is the answer it expects. */
	*(__le64 *)out = cpu_to_le64(rate);
	return true;
}

/*
 * D572, as on H17P: the firmware powers the display DART's streams with it, 0 when it's done
 * with the display. Only a sleep's stop acts on it (dcp_s2r_dart_power()).
 */
static bool trampoline_dart_power_v27(struct apple_dcp *dcp, int tag,
				      void *out, void *in)
{
	const struct dcp_packet_header *header = in - sizeof(*header);

	if (header->in_len >= sizeof(u32))
		dcp_s2r_dart_power(dcp, get_unaligned_le32(in));

	return trampoline_zero(dcp, tag, out, in);
}

static bool trampoline_hotplug_h17p(struct apple_dcp *dcp, int tag,
				    void *out, void *in)
{
	const struct dcp_h17p_hotplug_request *request = in;

	/* The opt-in peer allocator needs the firmware's tiling metadata to verify
	 * the VFTG relationship before implementing its framebuffer lifecycle.
	 * Keep both halves: the endpoint IDs are at the end of this payload.
	 */
	if (dcp->peer_reserved || dcp->peer_owner) {
		dev_info(dcp->dev, "peer HPD connected=%llu null=%u head=%*ph\n",
			 le64_to_cpu(request->connected), request->tiled_display_null,
			 40, request->tiled_display);
		dev_info(dcp->dev, "peer HPD tail=%*ph\n", 36,
			 request->tiled_display + 40);
	}
	if (!(request->tiled_display_null & 1) && request->connected &&
	    !(get_unaligned_le32(request->tiled_display + 0xc) & BIT(3)))
		dcp_peer_display_ids_v27(dcp,
			get_unaligned_le32(request->tiled_display + 0x3b),
			get_unaligned_le32(request->tiled_display + 0x47));
	if (!(request->tiled_display_null & 1))
		memcpy(out, request->tiled_display,
		       sizeof(request->tiled_display));
	/* The V27 wake's mode set waits for the firmware's report of the panel */
	if (request->connected && (dcp->v27_j714s || dcp->hw.v27_early_stop))
		complete(&dcp->v27_wake_hotplug);
	return trampoline_hotplug(dcp, tag, out, in);
}

static bool trampoline_swap_info_h17p(struct apple_dcp *dcp, int tag,
				      void *out, void *in)
{
	const struct dcp_h17p_swap_info_request *request = in;

	trace_iomfb_callback(dcp, tag, __func__);
	if (!(request->swap_info_null & 1))
		memcpy(out, request->swap_info, sizeof(request->swap_info));
	return true;
}

static bool iomfbep_cb_video_range_h17p(struct apple_dcp *dcp, int tag,
					void *out, void *in)
{
	__le32 *resp = out;

	resp[0] = cpu_to_le32(0x435b0000);
	resp[1] = 0;
	return true;
}

struct dcp_h17p_get_data_prop_req {
	char obj[4];
	char key[0x40];
	__le32 length;
	u8 data_null;
	u8 length_null;
	u8 padding[2];
} __packed;
static_assert(sizeof(struct dcp_h17p_get_data_prop_req) == 0x4c);

struct dcp_h17p_get_data_prop_resp {
	u8 data[0xc00];
	__le32 length;
} __packed;
static_assert(sizeof(struct dcp_h17p_get_data_prop_resp) == 0xc04);

static bool trampoline_get_data_prop_v27(struct apple_dcp *dcp, int tag,
					void *out, void *in)
{
	const struct dcp_h17p_get_data_prop_req *req = in;
	struct dcp_h17p_get_data_prop_resp *resp = out;
	const struct property *prop;
	u32 cap = min_t(u32, le32_to_cpu(req->length), sizeof(resp->data));

	if (memcmp(req->obj, "VORP", sizeof(req->obj)) ||
	    strnlen(req->key, sizeof(req->key)) == sizeof(req->key))
		return true;

	prop = of_find_property(dcp->dev->of_node, req->key, NULL);
	if (!prop || prop->length < 0 || prop->length > cap)
		return true;
	memcpy(resp->data, prop->value, prop->length);
	resp->length = cpu_to_le32(prop->length);
	return true;
}

struct dcp_allocate_buffer_req_v27 {
	__le32 options;
	__le64 size;
	__le32 alignment;
	u8 dva_null;
	u8 capacity_null;
	u8 padding[2];
} __packed;

struct dcp_allocate_buffer_resp_v27 {
	__le64 dva;
	__le64 capacity;
	__le32 mem_desc_id;
} __packed;

struct dcp_buffer_lifecycle_req_v27 {
	__le32 mem_desc_id;
	__le32 options;
} __packed;

static_assert(sizeof(struct dcp_allocate_buffer_req_v27) == 0x14);
static_assert(sizeof(struct dcp_allocate_buffer_resp_v27) == 0x14);
static_assert(offsetof(struct dcp_allocate_buffer_resp_v27, mem_desc_id) == 0x10);
static_assert(sizeof(struct dcp_buffer_lifecycle_req_v27) == 8);

static bool trampoline_allocate_buffer_v27(struct apple_dcp *dcp, int tag,
					 void *out, void *in)
{
	const struct dcp_allocate_buffer_req_v27 *req = in;
	struct dcp_allocate_buffer_resp_v27 *resp = out;
	struct dcp_allocate_buffer_req allocation = {
		.unk0 = le32_to_cpu(req->options),
		.size = le64_to_cpu(req->size),
		.unk2 = le32_to_cpu(req->alignment),
	};
	struct dcp_allocate_buffer_resp buffer;

	if (!allocation.size || allocation.size > SIZE_MAX - SZ_16K ||
	    allocation.unk2 > PAGE_SIZE ||
	    (allocation.unk2 && !is_power_of_2(allocation.unk2)))
		return true;
	buffer = dcpep_cb_allocate_buffer(dcp, &allocation);
	if (!req->dva_null)
		resp->dva = cpu_to_le64(buffer.dva);
	if (!req->capacity_null)
		resp->capacity = cpu_to_le64(ALIGN(buffer.dva_size, SZ_16K));
	resp->mem_desc_id = cpu_to_le32(buffer.mem_desc_id);
	return true;
}

static bool trampoline_buffer_lifecycle_v27(struct apple_dcp *dcp, int tag,
					  void *out, void *in)
{
	const struct dcp_buffer_lifecycle_req_v27 *req = in;
	__le32 *status = out;
	u32 id = le32_to_cpu(req->mem_desc_id);

	if (!id || id >= DCP_MAX_MAPPINGS ||
	    !test_bit(id, dcp->memdesc_map) || !dcp->memdesc[id].buf) {
		*status = cpu_to_le32(14);
		return true;
	}
	if (tag == 452)
		dma_wmb();
	else
		dma_rmb();
	*status = 0;
	return true;
}

static u32 dcp_v27_ideal_screen_space(const char *dt_gamut,
				      enum dcp_panel_gamut adt_gamut)
{
	if (dt_gamut) {
		if (!strcmp(dt_gamut, "P3"))
			return 2;
		if (!strcmp(dt_gamut, "AdobeRGB"))
			return 3;
		return 1;
	}
	if (adt_gamut == DCP_PANEL_GAMUT_DISPLAY_P3)
		return 2;
	return 1;
}

static bool trampoline_ideal_screen_space_v27(struct apple_dcp *dcp, int tag,
					      void *out, void *in)
{
	const char *gamut = NULL;
	u32 space;

	if (of_property_read_string(dcp->dev->of_node,
				    "apple,artwork-display-gamut", &gamut))
		gamut = NULL;
	space = dcp_v27_ideal_screen_space(gamut, dcp->panel.gamut);
	*(__le32 *)out = cpu_to_le32(space);
	return true;
}

static bool trampoline_tiling_state_v27(struct apple_dcp *dcp, int tag,
				       void *out, void *in)
{
	const struct dcpep_get_tiling_state_req *req = in;
	struct dcpep_get_tiling_state_resp *resp = out;

	resp->value = req->value;
	resp->ret = 0;
	if (!(req->value_null & 1) &&
	    dcp_peer_tiling_state_v27(dcp, false, req->event, req->param,
				      &resp->value)) {
		resp->ret = 1;
		return true;
	}
	if (!req->value_null && (req->param == 1 || req->param == 11) &&
	    dcp->connector && !dcp->connector->base.has_tile) {
		resp->value = 0;
		resp->ret = 1;
	}
	return true;
}

/* D115: same16-byte input as D114, boolean/padded4 output. */
static bool trampoline_set_tiling_state_v27(struct apple_dcp *dcp, int tag,
					   void *out, void *in)
{
	const struct dcpep_get_tiling_state_req *req = in;
	u32 value = req->value;

	*(__le32 *)out = cpu_to_le32(!(req->value_null & 1) &&
		dcp_peer_tiling_state_v27(dcp, true, req->event, req->param, &value));
	return true;
}

#include "iomfb-display-identity-v27.inc"
#include "iomfb-external-counts-v27.inc"
#include "iomfb-boolean-properties-v27.inc"

#define DCP_ANALYTICS_EVENT_SIZE 0x1044
#define DCP_ANALYTICS_NAME_SIZE 0x40
#define DCP_ANALYTICS_DICT_SIZE (DCP_ANALYTICS_EVENT_SIZE - DCP_ANALYTICS_NAME_SIZE)
#define DCP_ANALYTICS_FULL_DUMPS 16

/*
 * D113: the firmware reports an analytics event, its name in the first 0x40
 * bytes and then the event's serialized payload dictionary. The dictionary is
 * an in/out argument: the 0x1004-byte reply area is the dictionary the
 * firmware reads back once the call returns. Hand it back unchanged.
 *
 * Replying with zeroes there made every DCP crash on its first analytics
 * event, which the firmware sends about an hour after it starts; all DCPs
 * start together at boot, so all of them went down within seconds.
 */
static bool dcpep_cb_core_analytics_v27(struct apple_dcp *dcp, int tag,
					void *out, void *in)
{
	const u8 *event = in;
	unsigned int len = DCP_ANALYTICS_EVENT_SIZE;
	char name[128];

	static_assert(DCP_ANALYTICS_DICT_SIZE == 0x1004);

	strscpy(name, event, min(sizeof(name), (size_t)DCP_ANALYTICS_NAME_SIZE));
	dev_dbg_ratelimited(dcp->dev, "CoreAnalytics event %s, reply area %16ph\n",
			    name, out);
	if (dcp->analytics_dumps < DCP_ANALYTICS_FULL_DUMPS) {
		dcp->analytics_dumps++;
		while (len && !event[len - 1])
			len--;
		print_hex_dump_debug("dcp analytics: ", DUMP_PREFIX_OFFSET,
				     32, 1, event, len, true);
	}
	/* The same record and answer as desktop 26.6's analytics event. */
	dcp_dict_passthrough_reply(in, out);
	return true;
}

static bool dcpep_cb_idle_caching_state_v27(struct apple_dcp *dcp, int tag,
					    void *out, void *in)
{
	u32 state = get_unaligned_le32(in);
	u32 mem = get_unaligned_le32((const u8 *)in + 4);
	u8 uses_host = ((const u8 *)in)[8];
	unsigned long flags;
	u64 replays;
	u32 prev;

	spin_lock_irqsave(&dcp->v27_idle_lock, flags);
	prev = dcp->v27_idle_state;
	dcp->v27_idle_state = state;
	dcp->v27_idle_mem_total = mem;
	dcp->v27_idle_uses_host = uses_host;
	if (state == DCP_V27_IDLE_STATE_ACTIVE && prev != DCP_V27_IDLE_STATE_ACTIVE)
		dcp->v27_idle_replays++;
	replays = dcp->v27_idle_replays;
	if (state == DCP_V27_IDLE_STATE_OFF)
		dcp->v27_idle_fences = 0;
	spin_unlock_irqrestore(&dcp->v27_idle_lock, flags);

	if (prev != state) {
		if (state == DCP_V27_IDLE_STATE_ACTIVE && replays == 1)
			dev_info(dcp->dev,
				 "v27 idle cache active (mem=%u host=%u)\n",
				 mem, uses_host);
		else
			dev_dbg(dcp->dev,
				"v27 idle cache state %u -> %u (mem=%u host=%u replays=%llu)\n",
				prev, state, mem, uses_host, replays);
	}
	if (state == DCP_V27_IDLE_STATE_OFF)
		iomfb_v27_idle_cache_retry(dcp);
	return true;
}

static bool dcpep_cb_idle_fence_create_v27(struct apple_dcp *dcp, int tag,
					   void *out, void *in)
{
	u32 state = get_unaligned_le32(in);
	unsigned long flags;
	bool grant;

	spin_lock_irqsave(&dcp->v27_idle_lock, flags);
	grant = (dcp->v27_idle_registered || dcp->v27_idle_submitting) &&
		!dcp->v27_idle_closed && !READ_ONCE(dcp->pipe_off) &&
		(!dcp->v27_idle_fences || state == DCP_V27_IDLE_FENCE_REFRESH);
	if (grant)
		dcp->v27_idle_fences++;
	spin_unlock_irqrestore(&dcp->v27_idle_lock, flags);

	put_unaligned_le32(grant, out);
	return true;
}

static bool dcpep_cb_idle_fence_complete_v27(struct apple_dcp *dcp, int tag,
					     void *out, void *in)
{
	unsigned long flags;

	spin_lock_irqsave(&dcp->v27_idle_lock, flags);
	if (dcp->v27_idle_fences)
		dcp->v27_idle_fences--;
	spin_unlock_irqrestore(&dcp->v27_idle_lock, flags);
	return true;
}

static bool dcpep_cb_idle_surface_release_v27(struct apple_dcp *dcp, int tag,
					      void *out, void *in)
{
	unsigned long flags;

	spin_lock_irqsave(&dcp->v27_idle_lock, flags);
	dcp->v27_idle_release_seq++;
	dcp->v27_idle_registered = false;
	dcp->v27_idle_submitting = false;
	dcp->v27_idle_dma_pinned = false;
	dcp->v27_idle_fences = 0;
	spin_unlock_irqrestore(&dcp->v27_idle_lock, flags);
	iomfb_v27_idle_cache_retry(dcp);
	return true;
}

static const iomfb_cb_handler cb_handlers[IOMFB_MAX_CB] = {
	[0] = dcpep_cb_d000_h17p,
	[1] = trampoline_true,
	[2] = trampoline_nop,
	[3] = trampoline_rt_bandwidth_h17p,
	[6] = trampoline_set_frame_sync_props_h17p,
	[100] = iomfbep_cb_match_pmu_service,
	[101] = trampoline_zero,
	[102] = trampoline_nop,
	[104] = trampoline_nop,
	[106] = trampoline_nop,
	[107] = trampoline_true,
	[108] = trampoline_true,
	[109] = trampoline_true,
	[110] = trampoline_true,
	[111] = trampoline_create_backlight_service,
	[112] = trampoline_true,
	[113] = dcpep_cb_core_analytics_v27,
	[116] = dcpep_cb_idle_caching_state_v27,
	[117] = trampoline_zero,
	[118] = trampoline_zero,
	[119] = trampoline_zero,
	[114] = trampoline_tiling_state_v27,
	[115] = trampoline_set_tiling_state_v27,
	[120] = dcpep_cb_boot_1,
	[121] = trampoline_false,
	[122] = trampoline_false,
	[123] = trampoline_zero,
	[124] = trampoline_read_edt_data,
	[126] = trampoline_prop_start,
	[127] = trampoline_prop_chunk,
	[128] = trampoline_prop_end,
	[129] = trampoline_allocate_bandwidth,
	[130] = trampoline_update_external_counts_v27,
	[131] = trampoline_get_external_counts_v27,
	[132] = trampoline_apply_suppression_v27,
	[133] = trampoline_display_identity_v27,
	[201] = trampoline_map_piodma,
	[202] = trampoline_unmap_piodma,
	[206] = iomfbep_cb_match_pmu_service_2,
	[207] = iomfbep_cb_match_backlight_service,
	[204] = trampoline_ideal_screen_space_v27,
	[208] = trampoline_nop,
	[209] = trampoline_get_time,
	[300] = trampoline_pr_publish,
	[400] = trampoline_get_data_prop_v27,
	[401] = trampoline_get_uint_prop,
	[404] = trampoline_nop,
	[406] = trampoline_set_fx_prop,
	[408] = trampoline_get_frequency_v27,
	[411] = trampoline_map_reg,
	[413] = trampoline_true,
	[414] = trampoline_sr_set_property_int,
	[415] = trampoline_true,
	[451] = trampoline_allocate_buffer_v27,
	[452] = trampoline_buffer_lifecycle_v27,
	[453] = trampoline_buffer_lifecycle_v27,
	[454] = trampoline_release_mem_desc,
	[552] = trampoline_true,
	[561] = trampoline_true,
	[563] = trampoline_true,
	[565] = trampoline_true,
	[567] = trampoline_true,
	[569] = trampoline_set_boolean_property_v27,
	[572] = trampoline_dart_power_v27, /* powerUpDART */
	[574] = iomfbep_cb_video_range_h17p,
	[575] = trampoline_hotplug_h17p,
	[576] = trampoline_nop,
	[577] = trampoline_nop,
	[578] = trampoline_nop,
	[579] = dcpep_cb_idle_fence_create_v27,
	[580] = dcpep_cb_idle_fence_complete_v27,
	[581] = dcpep_cb_idle_surface_release_v27,
	[582] = trampoline_nop,
	[583] = trampoline_nop,
	[584] = trampoline_nop,
	[585] = trampoline_nop,
	[586] = iomfbep_cb_create_dfb_surface,
	[587] = trampoline_nop,
	[588] = trampoline_nop,
	[589] = trampoline_swap_info_h17p,
	/*
	 * 27.2 sends this 20-byte notification with no reply after swaps (the
	 * macOS handler next to swap_info is the buffer-release notification);
	 * nothing here consumes it.
	 */
	[590] = trampoline_nop,

	[592] = trampoline_nop,
	[594] = trampoline_swap_complete,
	[596] = trampoline_swap_complete_intent_gated,
	[597] = trampoline_abort_swap_ap_gated,
	[598] = trampoline_enable_backlight_message_ap_gated,
	[599] = trampoline_nop,
	[601] = trampoline_false,
	[602] = trampoline_false,
	[603] = trampoline_nop,
};

static const struct {
	u16 input, output;
} callback_sizes[IOMFB_MAX_CB] = {
	[0] = { 0x0, 0x4 },
	[1] = { 0x0, 0x4 },
	[2] = { 0x0, 0x0 },
	[3] = { 0x4, 0x14 },
	[6] = { 0x54, 0x50 },
	[300] = { 0x10, 0x0 },
	[100] = { 0x0, 0x0 },
	[101] = { 0x0, 0x4 },
	[102] = { 0x44, 0x0 },
	[104] = { 0x44, 0x0 },
	[106] = { 0x40, 0x0 },
	[107] = { 0x0, 0x4 },
	[108] = { 0x0, 0x4 },
	[109] = { 0x0, 0x4 },
	[110] = { 0x0, 0x4 },
	[111] = { 0x0, 0x4 },
	[112] = { 0x0, 0x4 },
	[113] = { 0x1044, 0x1004 },
	[116] = { 0xc, 0x0 },
	[117] = { 0x14, 0x4 },
	[118] = { 0x3e88, 0x4 },
	[119] = { 0x4, 0x4 },
	[114] = { 0x10, 0x8 },
	[115] = { 0x10, 0x4 },
	[120] = { 0x0, 0x4 },
	[121] = { 0x0, 0x4 },
	[122] = { 0x0, 0x4 },
	[123] = { 0x0, 0x4 },
	[124] = { 0x64, 0x24 },
	[126] = { 0x4, 0x4 },
	[127] = { 0x1008, 0x4 },
	[128] = { 0x40, 0x4 },
	[129] = { 0x1c, 0x14 },
	[130] = { 0x8, 0x0 },
	[131] = { 0x10, 0xc },
	[132] = { 0x4, 0x0 },
	[133] = { 0x0, 0x4 },
	[201] = { 0xc, 0x10 },
	[202] = { 0x18, 0x0 },
	[206] = { 0x0, 0x4 },
	[207] = { 0x0, 0x4 },
	[204] = { 0x0, 0x4 },
	[208] = { 0x4, 0x0 },
	[209] = { 0x0, 0x8 },
	[400] = { 0x4c, 0xc04 },
	[401] = { 0x50, 0xc },
	[404] = { 0x48, 0x0 },
	[406] = { 0x48, 0x0 },
	[408] = { 0x8, 0x8 },
	[411] = { 0x10, 0x1c },
	[413] = { 0x1048, 0x4 },
	[414] = { 0x50, 0x4 },
	[415] = { 0x4c, 0x4 },
	[451] = { 0x14, 0x14 },
	[452] = { 0x8, 0x4 },
	[453] = { 0x8, 0x4 },
	[454] = { 0x4, 0x4 },
	[552] = { 0x1044, 0x4 },
	[561] = { 0x1044, 0x4 },
	[563] = { 0x4c, 0x4 },
	[565] = { 0x48, 0x4 },
	[567] = { 0x80, 0x4 },
	[569] = { 0x44, 0x4 },
	[572] = { 0x4, 0x4 },
	[574] = { 0x4, 0x8 },
	[575] = { 0x58, 0x4c },
	[576] = { 0x4, 0x0 },
	[577] = { 0x8, 0x0 },
	[578] = { 0x0, 0x0 },
	[579] = { 0x4, 0x4 },
	[580] = { 0x0, 0x0 },
	[581] = { 0x0, 0x0 },
	[582] = { 0xc, 0x0 },
	[583] = { 0x4, 0x0 },
	[584] = { 0x0, 0x0 },
	[585] = { 0xc, 0x0 },
	[586] = { 0x8, 0x4 },
	[587] = { 0x0, 0x0 },
	[588] = { 0x18, 0x0 },
	[589] = { 0xe4, 0xe0 },
	[590] = { 0x14, 0x0 },
	[592] = { 0x0, 0x0 },
	[594] = { 0x730, 0x0 },
	[596] = { 0x14, 0x0 },
	[597] = { 0x4, 0x0 },
	[598] = { 0x4, 0x0 },
	[599] = { 0x4, 0x0 },
	[601] = { 0x0, 0x4 },
	[602] = { 0x0, 0x4 },
	[603] = { 0x0, 0x0 },
};

bool iomfb_v27_callback_size_valid(unsigned int tag, u32 input, u32 output)
{
	if (tag >= ARRAY_SIZE(callback_sizes) || !cb_handlers[tag])
		return false;
	return input >= callback_sizes[tag].input &&
	       output >= callback_sizes[tag].output;
}

void iomfb_start_v27(struct apple_dcp *dcp)
{
	dcp->cb_handlers = cb_handlers;
	iomfb_template_start(dcp);
}

#undef DCP_FW_VER
#undef DCP_FW
