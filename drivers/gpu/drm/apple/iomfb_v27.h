/* SPDX-License-Identifier: GPL-2.0-only */
/* Copyright The Asahi Linux Contributors */
/* Copyright 2026 Aurora Silicon */

#ifndef APPLE_IOMFB_V27_H
#define APPLE_IOMFB_V27_H

#include "dcp-link.h"
#include "iomfb_h17p.h"

struct dcp_swap_v27 {

	u64 timestamp[7];
	u64 unk_38;

	u64 debug_info[2];

	u64 event_wait[SWAP_SURFACES];
	u64 event_signal_on_glass;
	u64 event_signal[SWAP_SURFACES];

	u32 swap_id;

	u32 surf_ids[SWAP_SURFACES];
	struct dcp_rect src_rect[SWAP_SURFACES];
	u32 surf_flags[SWAP_SURFACES];
	u32 surf_unk[SWAP_SURFACES];
	struct dcp_rect dst_rect[SWAP_SURFACES];
	u32 swap_enabled;
	u32 swap_completed;

	u32 bg_color;
	u8 reserved_158[0x24];
	u32 swap_intent;
	u8 reserved_180[0x1d4];

	u8 brightness_update;
	u8 reserved_355[3];
	/* As desktop 26.x: [1] limit, [2] EDR scale, [4] headroom used */
	u8 bl_flags[6];
	u64 brightness_nits;
	u8 reserved_366[0x10];
	u64 bl_limit;
	u64 edr_scale;
	u8 reserved_386[0x60];
	u64 edr_headroom;
	u8 reserved_3ee[0x2f2];
} __packed;

struct dcp_surface_v27 {
	struct dcp_surface base;
	u8 padding[47];
} __packed;

struct dcp_swap_submit_req_v27 {
	struct dcp_swap_v27 swap;
	struct dcp_surface_v27 surf[SWAP_SURFACES];
	u64 surf_iova[SWAP_SURFACES];
	u64 unk_u64_a[SWAP_SURFACES];

	u8 unkbool;
	u64 unkdouble;
	u64 unkU64;
	u8 unkbool2;
	u32 clear;
	u32 unkU32Ptr;
	u8 swap_null;
	u8 surf_null[SWAP_SURFACES];
	u8 unkoutbool_null;
	u8 unknown_pointer_null;
	u8 unknown_output_null;
	u8 padding[2];
} __packed;

/* Surfaces past the first four, which the A407 swap also carries. */
#define DCP_V27_SURF2_COUNT 6

/*
 * The A407 swap request, as macOS 27 submits every swap with it, on the
 * internal panel and on external displays: the first four surfaces as
 * in the A408 request above, then six more with their DVAs, then the tail.
 * Sent on the J714s (dcp->v27_a407); every other machine keeps A408.
 */
struct dcp_swap_submit_req_v27_a407 {
	struct dcp_swap_v27 swap;
	struct dcp_surface_v27 surf[SWAP_SURFACES];
	u64 surf_iova[SWAP_SURFACES];
	u64 unk_u64_a[SWAP_SURFACES];
	struct dcp_surface_v27 surf2[DCP_V27_SURF2_COUNT];
	u64 surf2_iova[DCP_V27_SURF2_COUNT];

	u8 unkbool;
	u64 unkdouble;
	u64 unkU64;
	u8 unkbool2;
	u32 clear;
	u32 unkU32Ptr;
	u8 swap_null;
	u8 surf_null[SWAP_SURFACES];
	u8 surf2_null[DCP_V27_SURF2_COUNT];
	u8 unkoutbool_null;
	u8 unknown_pointer_null;
	u8 unknown_output_null;
} __packed;

struct dcp_swap_submit_resp_v27 {
	u8 unkoutbool;
	u32 unkU32out;
	u32 ret;
	u8 padding[3];
} __packed;

static_assert(sizeof(struct dcp_swap_v27) == 0x6e0);
static_assert(sizeof(struct dcp_surface_v27) == 0x22c);
static_assert(sizeof(struct dcp_swap_submit_req_v27) == 0xff4);
static_assert(offsetof(struct dcp_swap_submit_req_v27, surf) == 0x6e0);
static_assert(offsetof(struct dcp_swap_submit_req_v27, surf_iova) == 0xf90);
static_assert(offsetof(struct dcp_swap_submit_req_v27, swap_null) == 0xfea);
static_assert(sizeof(struct dcp_swap_submit_req_v27_a407) == 0x1d30);
static_assert(offsetof(struct dcp_swap_submit_req_v27_a407, surf) == 0x6e0);
static_assert(offsetof(struct dcp_swap_submit_req_v27_a407, surf_iova) == 0xf90);
static_assert(offsetof(struct dcp_swap_submit_req_v27_a407, surf2) == 0xfd0);
static_assert(offsetof(struct dcp_swap_submit_req_v27_a407, surf2_iova) == 0x1cd8);
static_assert(offsetof(struct dcp_swap_submit_req_v27_a407, unkbool) == 0x1d08);
static_assert(offsetof(struct dcp_swap_submit_req_v27_a407, swap_null) == 0x1d22);
static_assert(offsetof(struct dcp_swap_submit_req_v27_a407, surf_null) == 0x1d23);
static_assert(offsetof(struct dcp_swap_submit_req_v27_a407, unknown_output_null) == 0x1d2f);
static_assert(offsetof(struct dcp_swap_v27, swap_intent) == 0x17c);
static_assert(offsetof(struct dcp_swap_v27, brightness_update) == 0x354);
static_assert(offsetof(struct dcp_swap_v27, brightness_nits) == 0x35e);
static_assert(offsetof(struct dcp_swap_v27, bl_flags) == 0x358);
static_assert(offsetof(struct dcp_swap_v27, bl_limit) == 0x376);
static_assert(offsetof(struct dcp_swap_v27, edr_scale) == 0x37e);
static_assert(offsetof(struct dcp_swap_v27, edr_headroom) == 0x3e6);

void iomfb_serialize_present_v27(struct dcp_swap_submit_req_v27 *wire,
				const struct dcp_swap_submit_req_h17p *request);
void iomfb_serialize_present_v27_a407(struct dcp_swap_submit_req_v27_a407 *wire,
				      const struct dcp_swap_submit_req_h17p *request);
/* D003 extended bandwidth reply: the short reply plus its scratch slot */
struct dcp_v27_rt_bw_extended_reply {
	struct apple_dcp_h17p_rt_bw_config config;
	u32 unknown_10;
	__le32 scratch_offset;
	u32 unknown_18;
	__le32 scratch_size;
	u32 unknown_20[2];
	__le32 status;
} __packed;

#if IS_ENABLED(CONFIG_KUNIT)
int dcp_v27_rt_bw_reply(void *out, u32 out_len, const void *in, u32 in_len,
			u64 scratch, u32 offset, u64 window_size,
			bool has_doorbell);
#endif

bool iomfb_v27_callback_size_valid(unsigned int tag, u32 input, u32 output);
void iomfb_firmware_state_cleanup_v27(void *data);
int iomfb_modeset_v27(struct apple_dcp *dcp, struct drm_crtc_state *state);
void iomfb_flush_v27(struct apple_dcp *dcp, struct drm_crtc *crtc,
		     struct drm_atomic_commit *commit);
void iomfb_start_v27(struct apple_dcp *dcp);
void iomfb_shutdown_v27(struct apple_dcp *dcp);
void iomfb_poweron_v27(struct apple_dcp *dcp);
void iomfb_poweroff_v27(struct apple_dcp *dcp);
void iomfb_sleep_v27(struct apple_dcp *dcp);
void iomfb_present_backlight_v27(struct apple_dcp *dcp);
void iomfb_present_matrix_v27(struct apple_dcp *dcp);
int iomfb_s2r_500_v27(struct apple_dcp *dcp);
int iomfb_s2r_power_v27(struct apple_dcp *dcp, bool on, bool named_calls, bool oob);

#define DCP_V27_IDLE_STATE_OFF			0
#define DCP_V27_IDLE_STATE_ACTIVE		4
#define DCP_V27_IDLE_FENCE_REFRESH		6

void iomfb_v27_idle_cache_work(struct work_struct *work);
void iomfb_v27_idle_cache_kick(struct apple_dcp *dcp);
void iomfb_v27_idle_cache_retry(struct apple_dcp *dcp);
void iomfb_v27_idle_cache_cancel(struct apple_dcp *dcp);
void iomfb_v27_idle_cache_reset(struct apple_dcp *dcp);
struct dentry;
struct drm_crtc_state;
struct drm_device;
struct drm_file;
struct drm_format_info;
struct drm_framebuffer;
struct drm_framebuffer_funcs;
struct drm_mode_fb_cmd2;

extern const struct drm_framebuffer_funcs apple_drm_client_fb_funcs;

#if IS_ENABLED(CONFIG_DRM_APPLE_KUNIT_TEST)
struct drm_framebuffer *
apple_test_fb_create(struct drm_device *dev, struct drm_file *file,
		     const struct drm_format_info *info,
		     const struct drm_mode_fb_cmd2 *mode_cmd);
#endif

void iomfb_v27_idle_cache_release_obj(struct apple_dcp *dcp);
bool iomfb_v27_idle_cache_fb_eligible(const struct drm_framebuffer *fb);
bool iomfb_v27_idle_cache_geom_eligible(const struct drm_crtc_state *crtc_state,
					const struct dcp_rect *src_rect,
					const struct dcp_rect *dst_rect);
void iomfb_v27_idle_cache_on_present(struct apple_dcp *dcp,
				     const struct dcp_surface *surf,
				     const struct dcp_rect *src_rect,
				     const struct dcp_rect *dst_rect,
				     bool valid);
void iomfb_v27_idle_cache_on_displayed(struct apple_dcp *dcp);
void iomfb_v27_idle_cache_invalidate(struct apple_dcp *dcp);
bool iomfb_v27_idle_cache_swap_complete(struct apple_dcp *dcp, u32 swap_id);
void iomfb_v27_blm_on_present(struct apple_dcp *dcp,
			      struct drm_framebuffer *fb,
			      dma_addr_t iova,
			      const struct dcp_surface *surf,
			      const struct dcp_rect *src_rect,
			      const struct dcp_rect *dst_rect,
			      u32 refresh_hz, bool valid);
void iomfb_v27_blm_on_displayed(struct apple_dcp *dcp);
void iomfb_v27_blm_kick(struct apple_dcp *dcp);
void iomfb_v27_debugfs_init(struct apple_dcp *dcp, struct dentry *root);

#endif
