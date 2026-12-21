// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Copyright (C) The Asahi Linux Contributors
 */

#ifndef __APPLE_PLANE_H__
#define __APPLE_PLANE_H__

#include <drm/drm_color_mgmt.h>
#include <drm/drm_plane.h>

#include <linux/types.h>

#include "iomfb_plane.h"

struct apple_plane {
	struct drm_plane base;
	u32 iomfb_surf;
};

#define to_apple_plane(x) container_of(x, struct apple_plane, base)

struct dcp_fb_reference;
struct drm_framebuffer;
struct drm_format_info;
struct drm_mode_fb_cmd2;

struct apple_plane_state {
	struct drm_plane_state base;
	struct dcp_surface surf;
	struct dcp_rect src_rect;
	struct dcp_rect dst_rect;
	struct dcp_rect scaled_dst;
	bool has_scaled_dst;
	u64 iova;
	struct dcp_fb_reference *retirement;
};

#define to_apple_plane_state(x) container_of(x, struct apple_plane_state, base)

int apple_surface_describe(struct drm_framebuffer *fb, bool premultiplied,
			   enum drm_color_encoding encoding, enum drm_color_range range,
			   u32 surface_id, bool element_geometry,
			   struct dcp_surface *surf, u64 *iova);

struct drm_plane *apple_plane_init(struct drm_device *dev,
				   unsigned long possible_crtcs,
				   u32 iomfb_surf,
				   bool supports_l10r,
				   bool supports_xrgb2101010,
				   bool xrgb_is_alpha,
				   bool xrgb_opaque_x,
				   enum drm_plane_type type,
				   bool interchange,
				   bool premultiplied, bool native26,
				   bool element_geometry);
struct drm_plane *apple_plane_init_v14_7(struct drm_device *dev,
					 unsigned long possible_crtcs,
					 u32 iomfb_surf,
					 enum drm_plane_type type,
					 bool internal_v14_7);

/* T8132 internal panel: the qualified single-surface firmware profile. */
struct drm_plane *apple_plane_init_v26_6(struct drm_device *dev,
				      unsigned long possible_crtcs, u32 iomfb_surf);

#if IS_ENABLED(CONFIG_KUNIT)
extern const struct drm_plane_helper_funcs apple_primary_plane_helper_funcs;
const u32 *apple_plane_primary_formats(bool supports_l10r,
				       bool supports_xrgb2101010,
				       bool xrgb_is_alpha, bool xrgb_opaque_x,
				       bool native26, u32 *num_fmts);
#endif

int apple_plane_fb_extent(const struct drm_format_info *fmt,
			  const struct drm_mode_fb_cmd2 *mode_cmd, u64 *end);

#endif /* __APPLE_PLANE_H__ */
