// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Copyright (C) The Asahi Linux Contributors
 */

#include <drm/drm_atomic_uapi.h>

#include "plane.h"
#include "dcp.h"

#include "dcp.h"
#include "dcp-internal.h"
#include "dcp-indicator.h"
#include "iomfb_internal.h"

#include "iomfb_plane.h"
#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_blend.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem.h>
#include <drm/drm_gem_atomic_helper.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_plane.h>

#include <kunit/visibility.h>
#include <linux/align.h>
#include <linux/math.h>
#include <linux/minmax.h>
#include <linux/overflow.h>
#include <linux/types.h>

#define APPLE_GPU_CACHELINE	16
/* AVD aligns each region of a P030 (V4L2 AX03) Interchange image to this. */
#define APPLE_IX_P030_ALIGN	128
#define FRAC_16_16(mult, div)    (((mult) << 16) / (div))

struct apple_plane_layout {
	struct dcp_image_layout image;
	u32 width;
	u32 height;
	u32 offset;
	u32 stride;
	u32 size;
	u32 tile_size;
};

/*
 * Bits per pixel of a plane in its Interchange tiles, which hold their
 * pixels without padding. A format block that holds a whole number of
 * bits per pixel gives that number.
 *
 * P030 puts three 10-bit samples and 2 padding bits in each 32-bit
 * block. Its Interchange image, as AVD writes it and DCP reads it as the
 * compressed form of p420, has no padding: 10 bits per Y sample and 20
 * bits per CbCr pair. P230 uses the same block, but its Interchange
 * packing is not known, so it stays linear.
 */
static int apple_plane_ix_bpp(const struct drm_format_info *fmt, u32 plane,
			      u32 *bpp)
{
	u32 bw = drm_format_info_block_width(fmt, plane);
	u32 bh = drm_format_info_block_height(fmt, plane);
	u32 bits = fmt->char_per_block[plane] * 8;
	u32 block_pixels;

	if (fmt->format == DRM_FORMAT_P030) {
		*bpp = plane ? 20 : 10;
		return 0;
	}

	if (!bw || !bh || check_mul_overflow(bw, bh, &block_pixels) || !bits ||
	    bits % block_pixels)
		return -EINVAL;
	*bpp = bits / block_pixels;

	return 0;
}

static bool apple_plane_is_ix_p030(const struct drm_format_info *fmt,
				   u64 modifier)
{
	return fmt->format == DRM_FORMAT_P030 &&
	       modifier == DRM_FORMAT_MOD_APPLE_INTERCHANGE;
}

/*
 * Whether a plane can scan out @fmt as Interchange. P030 goes to DCP as
 * p420 with its element geometry, which only firmware 27 surfaces carry;
 * the surface of older firmware describes it as 1x1 elements of 1 byte,
 * which has not been verified, so P030 Interchange stays off there.
 */
static bool apple_plane_ix_supported(const struct drm_format_info *fmt,
				     bool element_geometry)
{
	u32 bpp;

	if (fmt->format == DRM_FORMAT_P030 && !element_geometry)
		return false;
	for (u32 i = 0; i < fmt->num_planes; i++)
		if (apple_plane_ix_bpp(fmt, i, &bpp))
			return false;

	return true;
}

static bool apple_plane_mod_supported(struct drm_plane *plane, u32 format,
				      u64 modifier, bool element_geometry)
{
	const struct drm_format_info *fmt = drm_format_info(format);
	unsigned int i;

	if (!fmt)
		return false;

	/* The callback replaces DRM's generic modifier-list validation. */
	for (i = 0; i < plane->modifier_count; i++)
		if (modifier == plane->modifiers[i])
			break;
	if (i == plane->modifier_count)
		return false;

	switch (modifier) {
	case DRM_FORMAT_MOD_LINEAR:
	case DRM_FORMAT_MOD_INVALID:
		return true;
	case DRM_FORMAT_MOD_APPLE_INTERCHANGE:
		return apple_plane_ix_supported(fmt, element_geometry);
	default:
		return false;
	}
}

static bool apple_plane_format_mod_supported(struct drm_plane *plane,
					     u32 format, u64 modifier)
{
	return apple_plane_mod_supported(plane, format, modifier, false);
}

/* For a plane whose DCP surface carries element geometry. */
static bool apple_plane_format_mod_supported_eg(struct drm_plane *plane,
						u32 format, u64 modifier)
{
	return apple_plane_mod_supported(plane, format, modifier, true);
}

static int apple_get_ix_layout(u32 width, u32 height,
			       const struct drm_format_info *fmt, u32 plane,
			       struct apple_plane_layout *out)
{
	struct dcp_image_layout *layout = &out->image;
	u32 bpp, tile_bits, meta_tile_w, meta_tile_h, tiles, bytes, align;
	int ret;

	ret = apple_plane_ix_bpp(fmt, plane, &bpp);
	if (ret)
		return ret;

	/*
	 * Compression subtiles are always 16x16 with 8 bytes of metadata,
	 * but IOMFB requires values relative to the image tile dimensions.
	 */
	if (fmt->is_yuv && plane == 0) {
		layout->tile_w = 32;
		layout->tile_h = 32;
		layout->meta_tile_bytes = 32;
	} else {
		layout->tile_w = 16;
		layout->tile_h = 16;
		layout->meta_tile_bytes = 8;
	}

	layout->width_tiles = (width - 1) / layout->tile_w + 1;
	layout->height_tiles = (height - 1) / layout->tile_h + 1;
	/*
	 * A tile is a whole number of bytes: 1280 for a 32x32 P030 Y tile at
	 * 10 bits, 640 for a 16x16 P030 CbCr tile at 20 bits.
	 */
	if (check_mul_overflow(layout->tile_w * layout->tile_h, bpp,
			       &tile_bits) || tile_bits % 8)
		return -EINVAL;
	layout->tile_bytes = tile_bits / 8;
	/*
	 * Each plane's tiles, and then its metadata, start on a region
	 * boundary. AVD writes P030 with 128-byte regions (a 128x64 image
	 * ends at 15744); other Interchange surfaces use the GPU cache line.
	 */
	align = fmt->format == DRM_FORMAT_P030 ? APPLE_IX_P030_ALIGN :
						 APPLE_GPU_CACHELINE;
	if (layout->tile_bytes > U16_MAX ||
	    check_mul_overflow(layout->width_tiles, layout->tile_bytes,
			       &out->stride) ||
	    check_mul_overflow(out->stride, layout->height_tiles, &bytes) ||
	    check_add_overflow(bytes, align - 1, &bytes))
		return -EINVAL;
	layout->meta_offset = bytes & ~(align - 1);

	/* The rounded dimensions and all wire-format sizes must fit u32. */
	if (width > BIT(31) || height > BIT(31))
		return -EINVAL;
	meta_tile_w = DIV_ROUND_UP(roundup_pow_of_two(width), layout->tile_w);
	meta_tile_h = DIV_ROUND_UP(roundup_pow_of_two(height), layout->tile_h);
	if (check_mul_overflow(meta_tile_w, meta_tile_h, &tiles) ||
	    check_mul_overflow(tiles, layout->meta_tile_bytes, &bytes) ||
	    check_add_overflow(bytes, align - 1, &bytes))
		return -EINVAL;
	layout->meta_size = bytes & ~(align - 1);
	if (check_add_overflow(layout->meta_offset, layout->meta_size,
			       &out->size))
		return -EINVAL;
	out->tile_size = layout->tile_bytes;

	return 0;
}

/*
 * The surface stride given to DCP. A P030 pitch counts 4 bytes per 3
 * pixels with padding, which matches no row of the dense Interchange
 * tiles, so P030 Interchange gives the Y tile row stride the planes are
 * built from (307200 bytes at 7680 wide). Other surfaces keep their Y
 * pitch.
 */
static u32 apple_plane_dcp_stride(const struct drm_framebuffer *fb,
				  const struct apple_plane_layout *planes)
{
	if (apple_plane_is_ix_p030(fb->format, fb->modifier))
		return planes[0].stride;

	return fb->pitches[0];
}

static bool apple_plane_element_geometry(struct drm_crtc *crtc)
{
	struct apple_dcp *dcp = platform_get_drvdata(to_apple_crtc(crtc)->dcp);

	return dcp_surface_element_geometry(dcp);
}

/*
 * Lay out every plane relative to plane 0. Framebuffer creation, the
 * atomic check and the surface update all use this, so the buffer that
 * was admitted is the buffer DCP is told about.
 *
 * Interchange planes do not use the pitches: each plane is its tiles
 * followed by its metadata, sized from the tile layout. They must follow
 * each other in plane order without overlap, so no plane's data or
 * metadata is read as part of another plane. *buf_size is the furthest
 * plane end, data and metadata included.
 */
static int apple_plane_layout(const struct drm_format_info *fmt, u32 width,
			      u32 height, u64 modifier, const u32 *pitches,
			      const u32 *offsets, bool element_geometry,
			      struct apple_plane_layout *planes, u32 *buf_size)
{
	u32 end, prev_end = 0;
	int ret;

	if (!width || !height || !fmt->hsub || !fmt->vsub ||
	    !fmt->num_planes || fmt->num_planes > DCP_SURF_MAX_PLANES)
		return -EINVAL;

	*buf_size = 0;
	for (u32 i = 0; i < fmt->num_planes; i++) {
		struct apple_plane_layout *p = &planes[i];

		if (offsets[i] < offsets[0])
			return -EINVAL;
		*p = (struct apple_plane_layout){
			.width = i ? DIV_ROUND_UP_ULL(width, fmt->hsub) : width,
			.height = i ? DIV_ROUND_UP_ULL(height, fmt->vsub) :
				      height,
			.offset = offsets[i] - offsets[0],
		};
		if (!p->width || !p->height)
			return -EINVAL;

		switch (modifier) {
		case DRM_FORMAT_MOD_APPLE_INTERCHANGE:
			ret = apple_get_ix_layout(p->width, p->height, fmt, i,
						  p);
			if (ret)
				return ret;
			if (p->offset < prev_end ||
			    (apple_plane_is_ix_p030(fmt, modifier) &&
			     !IS_ALIGNED(offsets[i], APPLE_IX_P030_ALIGN)))
				return -EINVAL;
			break;
		case DRM_FORMAT_MOD_INVALID:
		case DRM_FORMAT_MOD_LINEAR:
			if (!pitches[i] || pitches[i] & 63 ||
			    check_mul_overflow(p->height, pitches[i], &p->size))
				return -EINVAL;
			p->image.tile_w = drm_format_info_block_width(fmt, i);
			p->image.tile_h = drm_format_info_block_height(fmt, i);
			/* tile_size is bytes per element, not pixels. */
			p->tile_size = element_geometry ? fmt->char_per_block[i] :
				       p->image.tile_w * p->image.tile_h;
			p->stride = pitches[i];
			break;
		default:
			return -EINVAL;
		}

		if (check_add_overflow(p->offset, p->size, &end))
			return -EINVAL;
		prev_end = end;
		*buf_size = max(*buf_size, end);
	}

	return 0;
}

/* The end of the surface in its GEM object, for framebuffer creation. */
int apple_plane_fb_extent(const struct drm_format_info *fmt,
			  const struct drm_mode_fb_cmd2 *mode_cmd, u64 *end)
{
	struct apple_plane_layout layouts[DCP_SURF_MAX_PLANES];
	u32 buf_size;
	int ret;

	ret = apple_plane_layout(fmt, mode_cmd->width, mode_cmd->height,
				 mode_cmd->modifier[0], mode_cmd->pitches,
				 mode_cmd->offsets, false, layouts, &buf_size);
	if (ret)
		return ret;
	*end = (u64)mode_cmd->offsets[0] + buf_size;

	return 0;
}

static int apple_plane_get_fb_layout(struct drm_framebuffer *fb,
				     bool element_geometry,
				     struct apple_plane_layout *planes,
				     u32 *buf_size)
{
	const struct drm_format_info *fmt = fb->format;
	struct drm_gem_dma_object *first;
	int ret;

	if (!fmt->num_planes || fmt->num_planes > DCP_SURF_MAX_PLANES)
		return -EINVAL;
	first = drm_fb_dma_get_gem_obj(fb, 0);
	if (!first)
		return -EINVAL;
	/* DCP currently uses one GEM object for the whole surface. */
	for (u32 i = 1; i < fmt->num_planes; i++)
		if (drm_fb_dma_get_gem_obj(fb, i) != first)
			return -EINVAL;
	if (fb->modifier == DRM_FORMAT_MOD_APPLE_INTERCHANGE &&
	    !apple_plane_ix_supported(fmt, element_geometry))
		return -EINVAL;

	ret = apple_plane_layout(fmt, fb->width, fb->height, fb->modifier,
				 fb->pitches, fb->offsets, element_geometry,
				 planes, buf_size);
	if (ret)
		return ret;

	/*
	 * Keep every DCP read inside the object. *buf_size is the furthest
	 * plane end, so this bounds each plane's data and, for Interchange,
	 * its metadata (which ends the plane), and the surface size DCP is
	 * given.
	 */
	if ((u64)fb->offsets[0] + *buf_size > first->base.size)
		return -EINVAL;

	/* DCP reads every P030 Interchange region from a 128-byte boundary. */
	if (apple_plane_is_ix_p030(fmt, fb->modifier))
		for (u32 i = 0; i < fmt->num_planes; i++)
			if (!IS_ALIGNED(first->dma_addr + fb->offsets[i],
					APPLE_IX_P030_ALIGN))
				return -EINVAL;

	return 0;
}

static bool apple_plane_is_scaled(const struct apple_dcp *target,
				  const struct drm_crtc_state *crtc_state,
				  bool underscan)
{
	const struct drm_display_mode *phys = dcp_crtc_phys_mode(crtc_state);

	return target && dcp_scaling_supported(target) &&
	       phys->hdisplay && phys->vdisplay &&
	       (underscan ||
		crtc_state->mode.hdisplay != phys->hdisplay ||
		crtc_state->mode.vdisplay != phys->vdisplay);
}

static int apple_plane_map_scaled(const struct drm_plane_state *state,
				  const struct drm_crtc_state *crtc_state,
				  const struct dcp_scale_viewport *vp,
				  struct dcp_rect *dst)
{
	return dcp_scale_map_dst_rect(vp, crtc_state->mode.hdisplay,
				      crtc_state->mode.vdisplay,
				      state->dst.x1, state->dst.y1,
				      state->dst.x2, state->dst.y2, dst);
}

static int apple_plane_check_scaled(struct apple_dcp *target,
				    struct drm_plane_state *new_plane_state,
				    const struct drm_crtc_state *crtc_state,
				    struct drm_atomic_commit *commit)
{
	struct apple_plane_state *apple_state = to_apple_plane_state(new_plane_state);
	const struct drm_display_mode *phys = dcp_crtc_phys_mode(crtc_state);
	struct dcp_scale_limits lim = dcp_scale_limits_for_mode(target, phys);
	struct drm_rect src;
	unsigned int scaling_mode =
		dcp_commit_scaling_mode(target, new_plane_state->crtc, commit);
	struct dcp_scale_viewport vp;
	struct dcp_rect src_rect, phys_dst, full_dst;
	u32 hborder, vborder;
	int ret;

	drm_rect_fp_to_int(&src, &new_plane_state->src);
	if (src.x1 < 0 || src.y1 < 0 ||
	    drm_rect_width(&src) <= 0 || drm_rect_height(&src) <= 0)
		return -ERANGE;

	src_rect = (struct dcp_rect){
		.x = src.x1,
		.y = src.y1,
		.w = drm_rect_width(&src),
		.h = drm_rect_height(&src),
	};

	ret = dcp_scale_compute_viewport(crtc_state->mode.hdisplay,
					 crtc_state->mode.vdisplay,
					 phys->hdisplay, phys->vdisplay,
					 scaling_mode, &vp);
	if (ret)
		return ret;

	ret = apple_plane_map_scaled(new_plane_state, crtc_state, &vp, &phys_dst);
	if (ret)
		return ret;

	ret = dcp_scale_validate_hw_rect(&src_rect, &phys_dst,
					 phys->hdisplay, phys->vdisplay, &lim);
	if (ret)
		return ret;

	/* A plane that fits without underscan is then fitted inside the borders. */
	if (apple_commit_underscan(target, new_plane_state->crtc, commit,
				   &hborder, &vborder)) {
		hborder = dcp_scale_underscan_border(phys->hdisplay, hborder);
		hborder = dcp_scale_limit_border(crtc_state->mode.hdisplay, vp.w,
						 phys->hdisplay, hborder);
		vborder = dcp_scale_underscan_border(phys->vdisplay, vborder);
		vborder = dcp_scale_limit_border(crtc_state->mode.vdisplay, vp.h,
						 phys->vdisplay, vborder);
		ret = dcp_scale_inset_viewport(&vp, phys->hdisplay, phys->vdisplay,
					       hborder, vborder);
		if (ret)
			return ret;
		full_dst = phys_dst;
		ret = apple_plane_map_scaled(new_plane_state, crtc_state, &vp, &phys_dst);
		if (ret)
			return ret;
		dcp_scale_keep_min_dst(&phys_dst, &src_rect, &full_dst,
				       phys->hdisplay, phys->vdisplay);
		ret = dcp_scale_validate_hw_rect(&src_rect, &phys_dst,
						 phys->hdisplay, phys->vdisplay, &lim);
		if (ret)
			return ret;
	}

	apple_state->scaled_dst = phys_dst;
	apple_state->has_scaled_dst = true;
	return 0;
}

static int apple_plane_atomic_check(struct drm_plane *plane,
				    struct drm_atomic_commit *commit)
{
	struct drm_plane_state *new_plane_state;
	struct drm_crtc_state *crtc_state;
	struct platform_device *pdev;
	struct apple_dcp *target;
	struct drm_framebuffer *fb;
	struct drm_rect *dst, src;
	struct apple_plane_layout layouts[DCP_SURF_MAX_PLANES];
	u32 buf_size, src_w, src_h, dst_w, dst_h;
	bool scaled;
	int ret;

	new_plane_state = drm_atomic_get_new_plane_state(commit, plane);
	to_apple_plane_state(new_plane_state)->has_scaled_dst = false;

	if (to_apple_plane(plane)->indicator) {
		struct drm_plane_state *old = drm_atomic_get_old_plane_state(commit, plane);
		struct drm_crtc_state *old_crtc_new = old->crtc ?
			drm_atomic_get_new_crtc_state(commit, old->crtc) : NULL;

		switch (dcp_ind_plane_check(old, new_plane_state, old_crtc_new,
					    commit == READ_ONCE(to_apple_plane(plane)->indicator_commit),
					    &dcp_indicator_fb_funcs)) {
		case DCP_IND_PLANE_REJECT:
			return -EINVAL;
		case DCP_IND_PLANE_RESTORE: {
			int ret = drm_atomic_set_crtc_for_plane(new_plane_state, old->crtc);

			if (ret)
				return ret;
			drm_atomic_set_fb_for_plane(new_plane_state, old->fb);
			new_plane_state->crtc_x = old->crtc_x;
			new_plane_state->crtc_y = old->crtc_y;
			new_plane_state->crtc_w = old->crtc_w;
			new_plane_state->crtc_h = old->crtc_h;
			new_plane_state->src_x = old->src_x;
			new_plane_state->src_y = old->src_y;
			new_plane_state->src_w = old->src_w;
			new_plane_state->src_h = old->src_h;
			new_plane_state->alpha = old->alpha;
			new_plane_state->pixel_blend_mode = old->pixel_blend_mode;
			new_plane_state->rotation = old->rotation;
			break;
		}
		case DCP_IND_PLANE_PASS:
			break;
		}
	}

	if (!new_plane_state->crtc)
		return 0;

	crtc_state = drm_atomic_get_crtc_state(commit, new_plane_state->crtc);
	if (IS_ERR(crtc_state))
		return PTR_ERR(crtc_state);

	pdev = to_apple_crtc(new_plane_state->crtc)->dcp;
	target = pdev ? platform_get_drvdata(pdev) : NULL;
	fb = new_plane_state->fb;

	if (target && dcp_is_ext26(target) && fb && !iomfb_ext26_backing_fresh(target, fb))
		return -EINVAL;
	if (target && dcp_is_ext26(target) && fb &&
	    (plane->type != DRM_PLANE_TYPE_PRIMARY || fb->format->format != DRM_FORMAT_XRGB8888 ||
	     fb->modifier != DRM_FORMAT_MOD_LINEAR || fb->offsets[0] ||
	     crtc_state->vrr_enabled || new_plane_state->rotation != DRM_MODE_ROTATE_0 ||
	     new_plane_state->src_x || new_plane_state->src_y ||
	     new_plane_state->src_w != ((u32)crtc_state->mode.hdisplay << 16) ||
	     new_plane_state->src_h != ((u32)crtc_state->mode.vdisplay << 16) ||
	     new_plane_state->crtc_x || new_plane_state->crtc_y ||
	     new_plane_state->crtc_w != crtc_state->mode.hdisplay ||
	     new_plane_state->crtc_h != crtc_state->mode.vdisplay ||
	     fb->width != crtc_state->mode.hdisplay || fb->height != crtc_state->mode.vdisplay))
		return -EINVAL;

	/* Indicator coordinates always refer to native scanout, including in a scaled mode. */
	if (to_apple_plane(plane)->indicator && target) {
		ret = dcp_indicator_check_plane(target, new_plane_state, crtc_state, false);
		if (ret || !new_plane_state->visible)
			return ret;
		return apple_plane_get_fb_layout(new_plane_state->fb,
					apple_plane_element_geometry(new_plane_state->crtc),
					layouts, &buf_size);
	}

	scaled = apple_plane_is_scaled(target, crtc_state,
				       apple_commit_underscan(target, new_plane_state->crtc,
							      commit, NULL, NULL));

	/*
	 * DCP limits downscaling to 2x and upscaling to 4x. Attempting to
	 * scale outside these bounds errors out when swapping.
	 *
	 * This function also takes care of clipping the src/dest rectangles,
	 * which is required for correct operation. Partially off-screen
	 * surfaces may appear corrupted.
	 *
	 * DCP does not distinguish plane types in the hardware, so we set
	 * can_position. If the primary plane does not fill the screen, the
	 * hardware will fill in zeroes (black).
	 */
	ret = drm_atomic_helper_check_plane_state(new_plane_state, crtc_state,
						  scaled ? 1 : FRAC_16_16(1, 4),
						  scaled ? INT_MAX : FRAC_16_16(2, 1),
						  true, true);
	if (ret < 0)
		return ret;

	ret = apple_plane_get_fb_layout(new_plane_state->fb,
					apple_plane_element_geometry(new_plane_state->crtc),
					layouts, &buf_size);
	if (ret)
		return ret;

	if (!new_plane_state->visible)
		return 0;

	if (scaled)
		return apple_plane_check_scaled(target, new_plane_state,
						crtc_state, commit);

	/*
	 * DCP does not allow a surface to clip off the screen, and will crash
	 * if any blended surface is smaller than 32x32. Reject the atomic op
	 * if the plane will crash DCP.
	 *
	 * This is most pertinent to cursors. Userspace should fall back to
	 * software cursors if the plane check is rejected.
	 */
	dst = &new_plane_state->dst;
	if (drm_rect_width(dst) < 32 || drm_rect_height(dst) < 32) {
		dev_err_once(commit->dev->dev,
			"Plane operation would have crashed DCP! Rejected!\n\
			DCP requires 32x32 of every plane to be within screen space.\n\
			Your compositor asked to overlay [%dx%d, %dx%d] on %dx%d.\n\
			This is not supported, and your compositor should have\n\
			switched to software compositing when this operation failed.\n\
			You should not have noticed this at all. If your screen\n\
			froze/hitched, or your compositor crashed, please report\n\
			this to the your compositor's developers. We will not\n\
			throw this error again until you next reboot.\n",
			dst->x1, dst->y1, dst->x2, dst->y2,
			crtc_state->mode.hdisplay, crtc_state->mode.vdisplay);
		return -EINVAL;
	}

	/*
	 * Validate the post-clip integer pixel rectangles that
	 * drm_to_dcp_rect_fp() submits on the wire: clipping or fractional
	 * source coordinates can truncate src below dst / 4 after the helper's
	 * fixed-point scaling check.
	 */
	drm_rect_fp_to_int(&src, &new_plane_state->src);
	if (drm_rect_width(&src) <= 0 || drm_rect_height(&src) <= 0)
		return -ERANGE;

	src_w = drm_rect_width(&src);
	src_h = drm_rect_height(&src);
	dst_w = drm_rect_width(dst);
	dst_h = drm_rect_height(dst);
	if ((u64)dst_w > (u64)src_w * 4 || (u64)dst_h > (u64)src_h * 4 ||
	    (u64)src_w > (u64)dst_w * 2 || (u64)src_h > (u64)dst_h * 2)
		return -ERANGE;

	return 0;
}

/*
 * DRM specifies rectangles as start and end coordinates.  DCP specifies
 * rectangles as a start coordinate and a width/height. Convert a DRM rectangle
 * to a DCP rectangle.
 */
static struct dcp_rect drm_to_dcp_rect(const struct drm_rect *rect)
{
	return (struct dcp_rect){ .x = rect->x1,
				  .y = rect->y1,
				  .w = drm_rect_width(rect),
				  .h = drm_rect_height(rect),
	};
}

static struct dcp_rect drm_to_dcp_rect_fp(const struct drm_rect *fp_rect)
{
	struct drm_rect rect;
	drm_rect_fp_to_int(&rect, fp_rect);
	return drm_to_dcp_rect(&rect);
}

static u32 drm_format_to_dcp(u32 drm, enum drm_color_range range)
{
	bool fr = range == DRM_COLOR_YCBCR_FULL_RANGE;
	switch (drm) {
	case DRM_FORMAT_XRGB8888:
	case DRM_FORMAT_ARGB8888:
		return DCP_FORMAT_BGRA;

	case DRM_FORMAT_XBGR8888:
	case DRM_FORMAT_ABGR8888:
		return DCP_FORMAT_RGBA;

	case DRM_FORMAT_XRGB2101010:
	case DRM_FORMAT_ARGB2101010:
		return DCP_FORMAT_L10R;

	case DRM_FORMAT_ABGR16161616F:
		return DCP_FORMAT_AhGR;

	/* semi planar YCbCr formats, limited and full range */
	case DRM_FORMAT_NV12:
		return fr ? DCP_FORMAT_420F : DCP_FORMAT_420V;
	case DRM_FORMAT_NV16:
		return fr ? DCP_FORMAT_422F : DCP_FORMAT_422V;
	case DRM_FORMAT_NV24:
		return fr ? DCP_FORMAT_444F : DCP_FORMAT_444V;

	/* semi planar 10-bit YCbCr formats, limited and full range */
	case DRM_FORMAT_P010:
		return fr ? DCP_FORMAT_XF20 : DCP_FORMAT_X420;
	case DRM_FORMAT_P210:
		return fr ? DCP_FORMAT_XF22 : DCP_FORMAT_X422;
	/* semi planar 10-bit YCbCr formats, 3x1 blocks, limited and full range */
	case DRM_FORMAT_P030:
		return fr ? DCP_FORMAT_PF20 : DCP_FORMAT_P420;
	case DRM_FORMAT_P230:
		return fr ? DCP_FORMAT_PF22 : DCP_FORMAT_P422;
	/*
	 * TODO: missing DRM fourccs for P410 / P430
	 */
#if defined(DRM_FORMAT_P410)
	case DRM_FORMAT_P410:
		return fr ? DCP_FORMAT_XF44 : DCP_FORMAT_X444;
#endif
#if defined(DRM_FORMAT_P430)
	case DRM_FORMAT_P430:
		return fr ? DCP_FORMAT_PF44 : DCP_FORMAT_P444;
#endif
	}

	pr_warn("DRM format %X not supported in DCP\n", drm);
	return 0;
}

static enum dcp_xfer_func get_xfer_func(bool is_yuv, enum drm_color_encoding enc)
{
	if (!is_yuv)
		return DCP_XFER_FUNC_SRGB;

	switch (enc) {
	case DRM_COLOR_YCBCR_BT601:
		return DCP_XFER_FUNC_BT601;
	case DRM_COLOR_YCBCR_BT709:
	case DRM_COLOR_YCBCR_BT2020:
		return DCP_XFER_FUNC_BT1886;
	default:
		return DCP_XFER_FUNC_SRGB;
	}
}

static enum dcp_colorspace get_colorspace(bool is_yuv,
					  enum drm_color_encoding enc)
{
	if (!is_yuv)
		return DCP_COLORSPACE_P3_D65;

	switch (enc) {
	case DRM_COLOR_YCBCR_BT601:
		return DCP_COLORSPACE_BT601;
	case DRM_COLOR_YCBCR_BT709:
		return DCP_COLORSPACE_BT709;
	case DRM_COLOR_YCBCR_BT2020:
		return DCP_COLORSPACE_BT2020;
	default:
		return DCP_COLORSPACE_P3_D65;
	}
}

static void apple_plane_atomic_update(struct drm_plane *plane,
				      struct drm_atomic_commit *commit)
{
	struct drm_plane_state *base = drm_atomic_get_new_plane_state(commit, plane);
	struct apple_plane_state *new_state;
	struct drm_gem_dma_object *obj;
	struct apple_plane_layout layouts[DCP_SURF_MAX_PLANES];
	u32 buf_size;
	bool is_premultiplied = false;

	if (!base)
		return;

	new_state = to_apple_plane_state(base);

	if (!base->fb) {
		memset(&new_state->surf, 0, sizeof(new_state->surf));
		return;
	}

	struct drm_framebuffer *fb = base->fb;
	const struct drm_format_info *fmt = fb->format;
	bool element_geometry = apple_plane_element_geometry(base->crtc);

	if (WARN_ON_ONCE(apple_plane_get_fb_layout(fb, element_geometry, layouts, &buf_size))) {
		memset(&new_state->surf, 0, sizeof(new_state->surf));
		return;
	}

	/*
	 * DCP doesn't support XBGR8 / XRGB8 / XRGB2101010 natively. Blending as
	 * pre-multiplied alpha with a black background can be used as
	 * workaround for the bottommost plane.
	 */
	if (fmt->format == DRM_FORMAT_XRGB8888 ||
	    fmt->format == DRM_FORMAT_XBGR8888 ||
	    fmt->format == DRM_FORMAT_XRGB2101010 ||
	    base->pixel_blend_mode == DRM_MODE_BLEND_PREMULTI)
		is_premultiplied = true;

	new_state->src_rect = drm_to_dcp_rect_fp(&base->src);
	new_state->dst_rect = new_state->has_scaled_dst ?
			      new_state->scaled_dst :
			      drm_to_dcp_rect(&base->dst);

	new_state->surf = (struct dcp_surface){
		.is_premultiplied = is_premultiplied,
		.plane_cnt = fb->format->num_planes,
		.plane_cnt2 = fb->format->num_planes,
		.format = drm_format_to_dcp(fmt->format, base->color_range),
		.xfer_func = get_xfer_func(fmt->is_yuv, base->color_encoding),
		.colorspace = get_colorspace(fmt->is_yuv, base->color_encoding),
		.stride = apple_plane_dcp_stride(fb, layouts),
		.width = fb->width,
		.height = fb->height,
		.surface_id = plane->base.id,
		.buf_size = buf_size,

		/* Only used for compressed or multiplanar surfaces before firmware 27 */
		.pix_size = 1,
		.pel_w = 1,
		.pel_h = 1,
		.has_comp = 1,
		.has_planes = 1,
		.has_compr_info = 1,
	};

	if (element_geometry) {
		/*
		 * Bytes per element, and the element's width and height in
		 * pixels. Interchange P030 goes to DCP as p420 with P030's own
		 * element, 4 bytes per 3x1 pixels; its dense tiles are
		 * described by the plane and compression info.
		 */
		new_state->surf.pix_size = fmt->char_per_block[0];
		new_state->surf.pel_w = drm_format_info_block_width(fmt, 0);
		new_state->surf.pel_h = drm_format_info_block_height(fmt, 0);
		/* Present only when compression_info describes a compressed plane */
		new_state->surf.has_compr_info =
			fb->modifier == DRM_FORMAT_MOD_APPLE_INTERCHANGE;
	}

	/* Populate plane information for planar formats */
	struct dcp_surface *surf = &new_state->surf;
	for (int i = 0; fb->format->num_planes && i < fb->format->num_planes; i++) {
		const struct apple_plane_layout *p = &layouts[i];
		const struct dcp_image_layout *layout = &p->image;

		surf->planes[i] = (struct dcp_plane_info){
			.width = p->width,
			.height = p->height,
			.base = p->offset,
			.offset = p->offset,
			.tile_w = layout->tile_w,
			.tile_h = layout->tile_h,
			.stride = p->stride,
			.size = p->size,
			.tile_size = p->tile_size,
		};

		switch (fb->modifier) {
		case DRM_FORMAT_MOD_APPLE_INTERCHANGE:
			surf->planes[i].address_fmt = DCP_ADDR_FMT_INTERCHANGE_TILED;

			surf->compression_info[i] = (struct dcp_compression_info) {
				.tile_w = layout->tile_w,
				.tile_h = layout->tile_h,
				.data_offset = surf->planes[i].offset,
				.metadata_offset = surf->planes[i].offset + layout->meta_offset,
				.meta_bytes = layout->meta_tile_bytes,
				.tiles_w = layout->width_tiles,
				.tiles_h = layout->height_tiles,
				.tile_bytes = layout->tile_bytes,
				.row_stride = p->stride,
				.compression_type = DCP_COMPRESSION_INTERCHANGE,
			};
			break;
		case DRM_FORMAT_MOD_INVALID:
		case DRM_FORMAT_MOD_LINEAR:
			surf->planes[i].address_fmt = DCP_ADDR_FMT_LINEAR;
			break;
		default:
			break;
		}
	}

	/* the obvious helper call drm_fb_dma_get_gem_addr() adjusts
	 * the address for source x/y offsets. Since IOMFB has a direct
	 * support source position prefer that.
	 */
	obj = drm_fb_dma_get_gem_obj(base->fb, 0);
	if (obj)
		new_state->iova = obj->dma_addr + base->fb->offsets[0];
}

static void apple_plane_cleanup_fb(struct drm_plane *plane,
				   struct drm_plane_state *state)
{
	struct apple_plane_state *apple_state = to_apple_plane_state(state);
	struct dcp_fb_reference *entry = apple_state->retirement;

	if (!entry)
		return;

	apple_state->retirement = NULL;
	drm_framebuffer_put(entry->fb);
	kfree(entry);
}

static int apple_plane_prepare_fb(struct drm_plane *plane,
				  struct drm_plane_state *state)
{
	struct drm_plane_state *old;
	struct dcp_fb_reference *entry;
	int ret;

	ret = drm_gem_plane_helper_prepare_fb(plane, state);
	if (ret)
		return ret;

	old = drm_atomic_get_old_plane_state(state->state, plane);
	if (!old || !old->crtc || !old->fb || old->fb == state->fb)
		return 0;

	/* The M4 backend retains accepted and uncertain scanout itself. */
	if (iomfb_is_m4(platform_get_drvdata(to_apple_crtc(old->crtc)->dcp)))
		return 0;

	entry = kzalloc_obj(*entry);
	if (!entry)
		return -ENOMEM;

	drm_framebuffer_get(old->fb);
	entry->fb = old->fb;
	to_apple_plane_state(state)->retirement = entry;
	return 0;
}

static const struct drm_plane_helper_funcs apple_primary_plane_helper_funcs = {
	.prepare_fb	= apple_plane_prepare_fb,
	.cleanup_fb	= apple_plane_cleanup_fb,
	.atomic_check	= apple_plane_atomic_check,
	.atomic_update	= apple_plane_atomic_update,
	.get_scanout_buffer = drm_fb_dma_get_scanout_buffer,
};

static const struct drm_plane_helper_funcs apple_plane_helper_funcs = {
	.prepare_fb	= apple_plane_prepare_fb,
	.cleanup_fb	= apple_plane_cleanup_fb,
	.atomic_check	= apple_plane_atomic_check,
	.atomic_update	= apple_plane_atomic_update,
};

// Duplicate drm_atomic_helper_plane_reset but allocate struct apple_plane_state
static void apple_plane_reset(struct drm_plane *plane)
{
	struct apple_plane_state *state = to_apple_plane_state(plane->state);
	if (state) {
		apple_plane_cleanup_fb(plane, &state->base);
		__drm_atomic_helper_plane_destroy_state(&state->base);
	}

	kfree(state);
	plane->state = NULL;
	state = kzalloc(sizeof(*state), GFP_KERNEL);
	if (state)
		__drm_atomic_helper_plane_reset(plane, &state->base);
}

static struct drm_plane_state *
apple_plane_duplicate_state(struct drm_plane *plane)
{
	struct apple_plane_state *apple_plane_state, *old_apple_plane_state;

	if (!plane->state)
		return NULL;

	old_apple_plane_state = to_apple_plane_state(plane->state);
	apple_plane_state = kzalloc(sizeof(*apple_plane_state), GFP_KERNEL);
	if (!apple_plane_state)
		return NULL;

	__drm_atomic_helper_plane_duplicate_state(plane, &apple_plane_state->base);

	apple_plane_state->surf = old_apple_plane_state->surf;
	apple_plane_state->src_rect = old_apple_plane_state->src_rect;
	apple_plane_state->dst_rect = old_apple_plane_state->dst_rect;
	apple_plane_state->scaled_dst = old_apple_plane_state->scaled_dst;
	apple_plane_state->has_scaled_dst = old_apple_plane_state->has_scaled_dst;
	apple_plane_state->iova = old_apple_plane_state->iova;

	return &apple_plane_state->base;
}

static void apple_plane_destroy_state(struct drm_plane *plane,
				      struct drm_plane_state *state)
{
	apple_plane_cleanup_fb(plane, state);
	drm_atomic_helper_plane_destroy_state(plane, state);
}

static const struct drm_plane_funcs apple_plane_funcs = {
	.update_plane		= drm_atomic_helper_update_plane,
	.disable_plane		= drm_atomic_helper_disable_plane,
	.reset			= apple_plane_reset,
	.atomic_duplicate_state = apple_plane_duplicate_state,
	.atomic_destroy_state	= apple_plane_destroy_state,
	.format_mod_supported = apple_plane_format_mod_supported,
};

static const struct drm_plane_funcs apple_plane_funcs_eg = {
	.update_plane		= drm_atomic_helper_update_plane,
	.disable_plane		= drm_atomic_helper_disable_plane,
	.reset			= apple_plane_reset,
	.atomic_duplicate_state = apple_plane_duplicate_state,
	.atomic_destroy_state	= apple_plane_destroy_state,
	.format_mod_supported = apple_plane_format_mod_supported_eg,
};

/*
 * Table of supported formats, mapping from DRM fourccs to DCP fourccs.
 *
 * For future work, DCP supports more formats not listed, including YUV
 * formats, an extra RGBA format, and a biplanar RGB10_A8 format (fourcc b3a8)
 * used for HDR.
 *
 * Note: we don't have non-alpha formats but userspace breaks without XRGB. It
 * doesn't matter for the primary plane, but cursors/overlays must not
 * advertise formats without alpha.
 */
static const u32 dcp_primary_formats[] = {
	DRM_FORMAT_ABGR16161616F,
	DRM_FORMAT_XRGB2101010,
	DRM_FORMAT_ARGB2101010,
	DRM_FORMAT_XRGB8888,
	DRM_FORMAT_ARGB8888,
	DRM_FORMAT_XBGR8888,
	DRM_FORMAT_ABGR8888,
	DRM_FORMAT_NV12,
	DRM_FORMAT_NV16,
	DRM_FORMAT_NV24,
	DRM_FORMAT_P010,
	DRM_FORMAT_P210,
#if defined(DRM_FORMAT_P410)
	DRM_FORMAT_P410,
#endif
	DRM_FORMAT_P030,
	DRM_FORMAT_P230,
#if defined(DRM_FORMAT_P430)
	DRM_FORMAT_P430,
#endif
};

/* The H17P alpha semantics of 10-bit XRGB are unknown. */
static const u32 dcp_primary_formats_h17p[] = {
	DRM_FORMAT_ARGB2101010,
	DRM_FORMAT_XRGB8888,
	DRM_FORMAT_ARGB8888,
	DRM_FORMAT_XBGR8888,
	DRM_FORMAT_ABGR8888,
	DRM_FORMAT_NV12,
	DRM_FORMAT_NV16,
	DRM_FORMAT_NV24,
	DRM_FORMAT_P010,
	DRM_FORMAT_P210,
#if defined(DRM_FORMAT_P410)
	DRM_FORMAT_P410,
#endif
	DRM_FORMAT_P030,
};

static const u32 dcp_overlay_formats[] = {
	DRM_FORMAT_ABGR16161616F,
	DRM_FORMAT_ARGB2101010,
	DRM_FORMAT_ARGB8888,
	DRM_FORMAT_ABGR8888,
	DRM_FORMAT_NV12,
	DRM_FORMAT_NV16,
	DRM_FORMAT_NV24,
	DRM_FORMAT_P010,
	DRM_FORMAT_P210,
#if defined(DRM_FORMAT_P410)
	DRM_FORMAT_P410,
#endif
	DRM_FORMAT_P030,
	DRM_FORMAT_P230,
#if defined(DRM_FORMAT_P430)
	DRM_FORMAT_P430,
#endif
};

/*
 * Firmware 27 that blends XRGB's X byte as alpha, on a panel whose pipe
 * takes it as opaque once the opaque-X property is set, with the id
 * verified for the build (iomfb_v27_opaque_x_offers_xrgb()): the alpha
 * formats, and XRGB8888 and XBGR8888
 * for compositors that ask for them first. What the 2-bit X of 10-bit
 * XRGB does there is unmeasured, so XRGB2101010 stays out.
 */
static const u32 dcp_primary_formats_opaque_x[] = {
	DRM_FORMAT_ABGR16161616F,
	DRM_FORMAT_ARGB2101010,
	DRM_FORMAT_XRGB8888,
	DRM_FORMAT_ARGB8888,
	DRM_FORMAT_XBGR8888,
	DRM_FORMAT_ABGR8888,
	DRM_FORMAT_NV12,
	DRM_FORMAT_NV16,
	DRM_FORMAT_NV24,
	DRM_FORMAT_P010,
	DRM_FORMAT_P210,
#if defined(DRM_FORMAT_P410)
	DRM_FORMAT_P410,
#endif
	DRM_FORMAT_P030,
	DRM_FORMAT_P230,
#if defined(DRM_FORMAT_P430)
	DRM_FORMAT_P430,
#endif
};

/*
 * Formats for the 12.x firmware which does not support "l10r" / ARGB2101010
 */
static const u32 dcp_primary_formats_12_x[] = {
	DRM_FORMAT_XRGB8888,
	DRM_FORMAT_ARGB8888,
	DRM_FORMAT_XBGR8888,
	DRM_FORMAT_ABGR8888,
	DRM_FORMAT_NV12,
	DRM_FORMAT_NV16,
	DRM_FORMAT_NV24,
	DRM_FORMAT_P010,
	DRM_FORMAT_P210,
#if defined(DRM_FORMAT_P410)
	DRM_FORMAT_P410,
#endif
};

static const u32 dcp_overlay_formats_12_x[] = {
	DRM_FORMAT_ARGB8888,
	DRM_FORMAT_ABGR8888,
	DRM_FORMAT_NV12,
	DRM_FORMAT_NV16,
	DRM_FORMAT_NV24,
	DRM_FORMAT_P010,
	DRM_FORMAT_P210,
#if defined(DRM_FORMAT_P410)
	DRM_FORMAT_P410,
#endif
};

static u64 format_modifiers[] = {
	DRM_FORMAT_MOD_APPLE_INTERCHANGE,
	DRM_FORMAT_MOD_LINEAR,
	DRM_FORMAT_MOD_INVALID
};

static u64 format_modifiers_no_ix[] = {
	DRM_FORMAT_MOD_LINEAR,
	DRM_FORMAT_MOD_INVALID
};

/* The formats a primary plane offers; see apple_plane_init(). */
VISIBLE_IF_KUNIT const u32 *apple_plane_primary_formats(bool supports_l10r,
							bool supports_xrgb2101010,
							bool xrgb_is_alpha,
							bool xrgb_opaque_x,
							bool native26,
							u32 *num_fmts)
{
	static const u32 native_formats[] = { DRM_FORMAT_XRGB8888 };

	if (native26) {
		*num_fmts = ARRAY_SIZE(native_formats);
		return native_formats;
	}
	if (xrgb_is_alpha && xrgb_opaque_x) {
		*num_fmts = ARRAY_SIZE(dcp_primary_formats_opaque_x);
		return dcp_primary_formats_opaque_x;
	}
	if (xrgb_is_alpha) {
		/*
		 * The firmware blends the X byte as alpha and this pipe has no
		 * opaque-X property: offer only formats with alpha, so that
		 * compositors write it instead of leaving whatever the
		 * renderer stored there.
		 */
		*num_fmts = ARRAY_SIZE(dcp_overlay_formats);
		return dcp_overlay_formats;
	}
	if (supports_l10r && supports_xrgb2101010) {
		*num_fmts = ARRAY_SIZE(dcp_primary_formats);
		return dcp_primary_formats;
	}
	if (supports_l10r) {
		*num_fmts = ARRAY_SIZE(dcp_primary_formats_h17p);
		return dcp_primary_formats_h17p;
	}
	*num_fmts = ARRAY_SIZE(dcp_primary_formats_12_x);
	return dcp_primary_formats_12_x;
}

/*
 * @xrgb_is_alpha: the firmware blends XRGB's X byte as alpha.
 * @xrgb_opaque_x: the DCP sends the property that makes its pipe take X as
 * opaque, verified for its build (iomfb_v27_opaque_x_offers_xrgb()), so
 * XRGB is offered all the same.
 */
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
				   bool element_geometry)
{
	const struct drm_plane_funcs *funcs = element_geometry ?
		&apple_plane_funcs_eg : &apple_plane_funcs;
	struct apple_plane *plane;
	unsigned int blend_modes;
	const u32 *fmts;
	u32 num_fmts;
	int ret;

	switch (type) {
	case DRM_PLANE_TYPE_PRIMARY:
		fmts = apple_plane_primary_formats(supports_l10r,
						   supports_xrgb2101010,
						   xrgb_is_alpha, xrgb_opaque_x,
						   native26, &num_fmts);
		plane = drmm_universal_plane_alloc(dev, struct apple_plane, base, possible_crtcs,
				       funcs, fmts, num_fmts,
				       interchange ? format_modifiers : format_modifiers_no_ix,
				       type, NULL);
		break;
	case DRM_PLANE_TYPE_OVERLAY:
	case DRM_PLANE_TYPE_CURSOR:
		if (supports_l10r) {
			fmts = dcp_overlay_formats;
			num_fmts = ARRAY_SIZE(dcp_overlay_formats);
		} else {
			fmts = dcp_overlay_formats_12_x;
			num_fmts = ARRAY_SIZE(dcp_overlay_formats_12_x);
		}
		plane = drmm_universal_plane_alloc(dev, struct apple_plane, base, possible_crtcs,
				       funcs, fmts, num_fmts,
				       interchange ? format_modifiers : format_modifiers_no_ix,
				       type, NULL);
		break;
	default:
		return ERR_PTR(-EINVAL);
	}

	if (IS_ERR(plane))
		return ERR_PTR(PTR_ERR(plane));

	/*
	 * The surface flag is_premultiplied selects pre-multiplied blending;
	 * without it DCP applies the alpha channel as coverage. Firmware whose
	 * swap surface has no such flag only blends by coverage.
	 */
	blend_modes = BIT(DRM_MODE_BLEND_COVERAGE);
	if (premultiplied)
		blend_modes |= BIT(DRM_MODE_BLEND_PREMULTI);
	ret = drm_plane_create_blend_mode_property(&plane->base, blend_modes);
	if (ret)
		return ERR_PTR(ret);

	drm_plane_create_color_properties(&plane->base,
					  (1 << DRM_COLOR_ENCODING_MAX) - 1,
					  (1 << DRM_COLOR_RANGE_MAX) - 1,
					  DRM_COLOR_YCBCR_BT709,
					  DRM_COLOR_YCBCR_LIMITED_RANGE);

	if (type == DRM_PLANE_TYPE_PRIMARY)
		drm_plane_helper_add(&plane->base, &apple_primary_plane_helper_funcs);
	else
		drm_plane_helper_add(&plane->base, &apple_plane_helper_funcs);

	plane->iomfb_surf = iomfb_surf;

	return &plane->base;
}

/* The formats the T6030 (14.x firmware) external and 26.6 scanout were qualified with. */
static const u32 dcp_primary_formats_14_7_8bit[] = {
	DRM_FORMAT_XRGB8888,
	DRM_FORMAT_ARGB8888,
};

/* The formats the T6030 (14.7 firmware) internal panel scanout was qualified with. */
static const u32 dcp_primary_formats_14_7[] = {
	DRM_FORMAT_XRGB8888,
	DRM_FORMAT_ARGB8888,
	DRM_FORMAT_XRGB2101010,
	DRM_FORMAT_ARGB2101010,
};

struct drm_plane *apple_plane_init_v14_7(struct drm_device *dev,
					 unsigned long possible_crtcs,
					 u32 iomfb_surf,
					 enum drm_plane_type type,
					 bool internal_v14_7)
{
	const u32 *formats = internal_v14_7 ? dcp_primary_formats_14_7 :
					      dcp_primary_formats_14_7_8bit;
	unsigned int format_count = internal_v14_7 ?
				    ARRAY_SIZE(dcp_primary_formats_14_7) :
				    ARRAY_SIZE(dcp_primary_formats_14_7_8bit);
	struct apple_plane *plane;
	int ret;

	if (type != DRM_PLANE_TYPE_PRIMARY)
		return ERR_PTR(-EINVAL);

	plane = drmm_universal_plane_alloc(dev, struct apple_plane, base, possible_crtcs,
					   &apple_plane_funcs, formats, format_count,
					   format_modifiers_no_ix, type, NULL);
	if (IS_ERR(plane))
		return ERR_CAST(plane);

	/*
	 * v14.7 sets surface[2] (is_premultiplied) only for opaque XRGB
	 * formats; ARGB surfaces pass 0 so DCP blends alpha as coverage.
	 */
	ret = drm_plane_create_blend_mode_property(&plane->base,
						   BIT(DRM_MODE_BLEND_COVERAGE));
	if (ret)
		return ERR_PTR(ret);

	drm_plane_helper_add(&plane->base, &apple_primary_plane_helper_funcs);
	plane->iomfb_surf = iomfb_surf;

	return &plane->base;
}

#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T8132)
#include "iomfb_m4_present.h"

static const u32 dcp_primary_formats_v26_6[] = {
	DRM_FORMAT_XRGB8888,
	DRM_FORMAT_ARGB8888,
};

static int apple_plane_atomic_check_v26_6(struct drm_plane *plane,
					struct drm_atomic_commit *commit)
{
	struct drm_plane_state *new = drm_atomic_get_new_plane_state(commit, plane);
	struct drm_crtc_state *crtc_state;
	struct dcp_m4_frame frame;
	int ret;

	if (!new->crtc)
		return 0;
	crtc_state = drm_atomic_get_crtc_state(commit, new->crtc);
	if (IS_ERR(crtc_state))
		return PTR_ERR(crtc_state);
	ret = drm_atomic_helper_check_plane_state(new, crtc_state,
						DRM_PLANE_NO_SCALING,
						DRM_PLANE_NO_SCALING, false, true);
	if (ret)
		return ret;
	if (!new->visible)
		return crtc_state->active ? -EINVAL : 0;
	return iomfb_m4_plane_frame(new, crtc_state->mode.hdisplay,
				     crtc_state->mode.vdisplay, &frame);
}

static const struct drm_plane_helper_funcs apple_primary_plane_helper_funcs_v26_6 = {
	.prepare_fb = apple_plane_prepare_fb,
	.cleanup_fb = apple_plane_cleanup_fb,
	.atomic_check = apple_plane_atomic_check_v26_6,
	.atomic_update = apple_plane_atomic_update,
	.get_scanout_buffer = drm_fb_dma_get_scanout_buffer,
};

struct drm_plane *apple_plane_init_v26_6(struct drm_device *dev,
				      unsigned long possible_crtcs, u32 iomfb_surf)
{
	struct apple_plane *plane;
	int ret;

	plane = drmm_universal_plane_alloc(dev, struct apple_plane, base,
					   possible_crtcs, &apple_plane_funcs,
					   dcp_primary_formats_v26_6,
					   ARRAY_SIZE(dcp_primary_formats_v26_6),
					   format_modifiers,
					   DRM_PLANE_TYPE_PRIMARY, NULL);
	if (IS_ERR(plane))
		return ERR_CAST(plane);

	/*
	 * v26.6 sets surface[2] (is_premultiplied) only for XRGB8888;
	 * ARGB8888 surfaces pass 0 so DCP blends alpha as coverage.
	 */
	ret = drm_plane_create_blend_mode_property(&plane->base,
						   BIT(DRM_MODE_BLEND_COVERAGE));
	if (ret)
		return ERR_PTR(ret);

	drm_plane_helper_add(&plane->base, &apple_primary_plane_helper_funcs_v26_6);
	plane->iomfb_surf = iomfb_surf;
	return &plane->base;
}
#endif
