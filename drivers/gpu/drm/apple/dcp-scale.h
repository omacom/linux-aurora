/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Hardware scaling geometry, validation, and virtual HiDPI mode helpers
 * for Apple display coprocessors.
 *
 * DCP supports hardware plane scaling up to 4x upscaling and 2x downscaling
 * with a minimum blended destination extent of 32x32 pixels. These pure
 * helpers map virtual CRTC modes onto physical display timings, validate the
 * exact integer rectangles submitted to DCP, and synthesize clean HiDPI
 * virtual dimensions for any physical display geometry.
 */
#ifndef APPLE_DCP_SCALE_H
#define APPLE_DCP_SCALE_H

#ifndef DCP_SCALE_HOST
#include <drm/drm_modes.h>
#include <linux/errno.h>
#include <linux/limits.h>
#include <linux/math64.h>
#include <linux/types.h>
#include "iomfb_plane.h"
#endif

/* Hardware scaler ratio limits: up to 4x upscale, up to 2x downscale. */
#define DCP_SCALE_MAX_UPSCALE		4U
#define DCP_SCALE_MAX_DOWNSCALE		2U

/* Minimum blended destination extent in pixels; smaller crashes DCP. */
#define DCP_SCALE_MIN_DST		32U

/*
 * Default single-pipe source limits (in pixels) used as fallback when
 * firmware DPTX capabilities do not report a pipe width.
 */
#define DCP_SCALE_DEFAULT_MAX_SRC_W	5120U
#define DCP_SCALE_MAX_SRC_W_CAP		7680U
#define DCP_SCALE_MAX_SRC_H		4320U
#define DCP_SCALE_MAX_SRC_PIXELS	(7680ULL * 4320ULL)

/*
 * Snap aspect-fitted viewports within 3 px (and <= 0.5% of panel extent) to
 * the physical panel edge so rounded HiDPI modes (e.g. 2940x1912 or 2944x1912
 * on 2560x1664) fill the display without 1-2 px border seams while genuine
 * aspect-ratio mismatches still preserve letterbox or pillarbox bars.
 */
#define DCP_SCALE_ASPECT_SNAP_PX	3U

/* Maximum number of synthesized HiDPI virtual modes per native timing. */
#define DCP_SCALE_MAX_SYNTH_MODES	6U

struct dcp_scale_limits {
	u32 max_src_w;
	u32 max_src_h;
	u64 max_src_pixels;
};

struct dcp_scale_viewport {
	u32 x;
	u32 y;
	u32 w;
	u32 h;
};

struct dcp_scale_dims {
	u32 w;
	u32 h;
};

/*
 * Derive source-plane capability limits from firmware-reported pipe width
 * (@pipe_w, 0 if unreported) and the active physical timing (@phys_w x @phys_h).
 * Native 1:1 modes are always admissible even if wider than the default cap.
 */
static inline struct dcp_scale_limits
dcp_scale_limits_init(u32 pipe_w, u32 phys_w, u32 phys_h)
{
	u32 cap_w = phys_w > DCP_SCALE_MAX_SRC_W_CAP ?
		    phys_w : DCP_SCALE_MAX_SRC_W_CAP;
	u32 max_w = pipe_w ? pipe_w : DCP_SCALE_DEFAULT_MAX_SRC_W;
	u32 max_h = phys_h > DCP_SCALE_MAX_SRC_H ?
		    phys_h : DCP_SCALE_MAX_SRC_H;
	u64 phys_px = (u64)phys_w * phys_h;
	u64 max_px = phys_px > DCP_SCALE_MAX_SRC_PIXELS ?
		     phys_px : DCP_SCALE_MAX_SRC_PIXELS;

	if (phys_w > max_w)
		max_w = phys_w;
	if (max_w > cap_w)
		max_w = cap_w;

	return (struct dcp_scale_limits){ .max_src_w = max_w,
					  .max_src_h = max_h,
					  .max_src_pixels = max_px };
}

static inline bool dcp_scale_aspect_snaps(u64 fitted, u32 phys)
{
	u64 diff;

	if (!fitted || fitted >= phys)
		return false;
	diff = phys - fitted;
	return diff <= DCP_SCALE_ASPECT_SNAP_PX && diff * 200ULL <= phys;
}

/*
 * Compute the physical destination viewport inside (@phys_w x @phys_h) for a
 * virtual CRTC mode (@virt_w x @virt_h) under @scaling_mode.
 *
 * DRM_MODE_SCALE_NONE disables driver scaling and only accepts exact 1:1
 * physical dimensions, leaving any upscaling of non-native timings to the
 * panel. DRM_MODE_SCALE_CENTER requires the virtual mode to fit inside the
 * physical area without downscaling.
 */
static inline int dcp_scale_compute_viewport(u32 virt_w, u32 virt_h,
					     u32 phys_w, u32 phys_h,
					     unsigned int scaling_mode,
					     struct dcp_scale_viewport *vp)
{
	u64 lhs, rhs;

	if (!vp || !virt_w || !virt_h || !phys_w || !phys_h)
		return -EINVAL;

	switch (scaling_mode) {
	case DRM_MODE_SCALE_NONE:
		if (virt_w != phys_w || virt_h != phys_h)
			return -EINVAL;
		*vp = (struct dcp_scale_viewport){ 0, 0, phys_w, phys_h };
		return 0;

	case DRM_MODE_SCALE_FULLSCREEN:
		*vp = (struct dcp_scale_viewport){ 0, 0, phys_w, phys_h };
		return 0;

	case DRM_MODE_SCALE_CENTER:
		if (virt_w > phys_w || virt_h > phys_h)
			return -EINVAL;
		*vp = (struct dcp_scale_viewport){ (phys_w - virt_w) / 2,
						   (phys_h - virt_h) / 2,
						   virt_w, virt_h };
		return 0;

	case DRM_MODE_SCALE_ASPECT:
		lhs = (u64)virt_w * phys_h;
		rhs = (u64)phys_w * virt_h;
		if (lhs == rhs) {
			*vp = (struct dcp_scale_viewport){ 0, 0, phys_w, phys_h };
		} else if (lhs > rhs) {
			u64 h = div_u64((u64)phys_w * virt_h + virt_w / 2, virt_w);

			if (h > phys_h)
				h = phys_h;
			if (dcp_scale_aspect_snaps(h, phys_h))
				h = phys_h;
			if (!h)
				return -EINVAL;
			*vp = (struct dcp_scale_viewport){ 0, (phys_h - (u32)h) / 2,
							   phys_w, (u32)h };
		} else {
			u64 w = div_u64((u64)phys_h * virt_w + virt_h / 2, virt_h);

			if (w > phys_w)
				w = phys_w;
			if (dcp_scale_aspect_snaps(w, phys_w))
				w = phys_w;
			if (!w)
				return -EINVAL;
			*vp = (struct dcp_scale_viewport){ (phys_w - (u32)w) / 2, 0,
							   (u32)w, phys_h };
		}
		return 0;

	default:
		return -EINVAL;
	}
}

/* Widest "underscan hborder" and "underscan vborder", in pixels per side. */
#define DCP_UNDERSCAN_MAX_BORDER	128U

/*
 * The border per side for "underscan" on: the requested one, or for 0 the
 * default other drivers use, limited to what the scaler can shrink to.
 */
static inline u32 dcp_scale_underscan_border(u32 extent, u32 border)
{
	if (!border)
		border = (extent >> 5) + 16;
	if (border > extent / 8)
		border = extent / 8;
	return border;
}

/*
 * Limit @border to what keeps a picture of @virt pixels, shown on @vp of
 * @phys pixels, within the scaler's smallest size: none at that size already.
 */
static inline u32 dcp_scale_limit_border(u32 virt, u32 vp, u32 phys, u32 border)
{
	u32 min = virt / DCP_SCALE_MAX_DOWNSCALE + virt % DCP_SCALE_MAX_DOWNSCALE;
	u64 need;
	u32 max;

	if (!vp || !phys)
		return 0;
	need = div_u64((u64)min * phys + vp - 1, vp);
	max = need + 1 < phys ? (phys - (u32)need - 1) / 2 : 0;
	return border < max ? border : max;
}

/*
 * A plane shown as @full that shrinks to @dst with the picture around it keeps
 * what the scaler needs for a source of @src: at least DCP_SCALE_MIN_DST and
 * 1/DCP_SCALE_MAX_DOWNSCALE of the source, and on the display.
 */
static inline u32 dcp_scale_min_len(u32 src, u32 full, u32 phys)
{
	u32 min = src / DCP_SCALE_MAX_DOWNSCALE + src % DCP_SCALE_MAX_DOWNSCALE;

	if (min < DCP_SCALE_MIN_DST)
		min = DCP_SCALE_MIN_DST;
	if (min > full)
		min = full;
	return min < phys ? min : phys;
}

static inline void dcp_scale_keep_min_dst(struct dcp_rect *dst,
					  const struct dcp_rect *src,
					  const struct dcp_rect *full,
					  u32 phys_w, u32 phys_h)
{
	u32 min_w = dcp_scale_min_len(src->w, full->w, phys_w);
	u32 min_h = dcp_scale_min_len(src->h, full->h, phys_h);

	if (dst->w < min_w) {
		dst->w = min_w;
		if (dst->x > phys_w - min_w)
			dst->x = phys_w - min_w;
	}
	if (dst->h < min_h) {
		dst->h = min_h;
		if (dst->y > phys_h - min_h)
			dst->y = phys_h - min_h;
	}
}

/*
 * Shrink @vp, the picture inside (@phys_w x @phys_h), so that it keeps its
 * place in a picture area with @hborder and @vborder black pixels per side.
 */
static inline int dcp_scale_inset_viewport(struct dcp_scale_viewport *vp,
					   u32 phys_w, u32 phys_h,
					   u32 hborder, u32 vborder)
{
	u64 w, h, x2, y2;

	if (!vp || !phys_w || !phys_h ||
	    hborder >= phys_w / 2 || vborder >= phys_h / 2 ||
	    (u64)vp->x + vp->w > phys_w || (u64)vp->y + vp->h > phys_h)
		return -EINVAL;

	w = phys_w - 2 * hborder;
	h = phys_h - 2 * vborder;
	x2 = hborder + div_u64((u64)(vp->x + vp->w) * w, phys_w);
	y2 = vborder + div_u64((u64)(vp->y + vp->h) * h, phys_h);
	vp->x = hborder + (u32)div_u64((u64)vp->x * w, phys_w);
	vp->y = vborder + (u32)div_u64((u64)vp->y * h, phys_h);
	vp->w = (u32)x2 - vp->x;
	vp->h = (u32)y2 - vp->y;
	return 0;
}

/*
 * Map a clipped virtual plane destination rectangle [x1, y1, x2, y2) inside
 * [0..virt_w, 0..virt_h) into physical coordinates inside @vp.
 */
static inline int dcp_scale_map_dst_rect(const struct dcp_scale_viewport *vp,
					 u32 virt_w, u32 virt_h,
					 s32 x1, s32 y1, s32 x2, s32 y2,
					 struct dcp_rect *out)
{
	u64 px1, py1, px2, py2;

	if (!vp || !out || !virt_w || !virt_h || !vp->w || !vp->h)
		return -EINVAL;
	if (x1 < 0 || y1 < 0 || x2 <= x1 || y2 <= y1 ||
	    (u32)x2 > virt_w || (u32)y2 > virt_h)
		return -EINVAL;

	px1 = (u64)vp->x + div_u64((u64)(u32)x1 * vp->w + virt_w / 2, virt_w);
	py1 = (u64)vp->y + div_u64((u64)(u32)y1 * vp->h + virt_h / 2, virt_h);
	px2 = (u64)vp->x + div_u64((u64)(u32)x2 * vp->w + virt_w / 2, virt_w);
	py2 = (u64)vp->y + div_u64((u64)(u32)y2 * vp->h + virt_h / 2, virt_h);

	if (px2 <= px1 || py2 <= py1 || px2 > U32_MAX || py2 > U32_MAX)
		return -EINVAL;

	*out = (struct dcp_rect){ .x = (u32)px1, .y = (u32)py1,
				  .w = (u32)(px2 - px1),
				  .h = (u32)(py2 - py1) };
	return 0;
}

/*
 * Validate exact integer wire rectangles @src and @dst against DCP hardware
 * bounds: >= 32x32 destination, completely inside [0..phys_w, 0..phys_h],
 * source within pipe caps, and per-axis scale within [1/4 .. 2/1].
 */
static inline int dcp_scale_validate_hw_rect(const struct dcp_rect *src,
					     const struct dcp_rect *dst,
					     u32 phys_w, u32 phys_h,
					     const struct dcp_scale_limits *limits)
{
	if (!src || !dst || !limits || !phys_w || !phys_h)
		return -EINVAL;
	if (dst->w < DCP_SCALE_MIN_DST || dst->h < DCP_SCALE_MIN_DST)
		return -EINVAL;
	if ((u64)dst->x + dst->w > phys_w || (u64)dst->y + dst->h > phys_h)
		return -EINVAL;
	if (!src->w || !src->h)
		return -ERANGE;
	if (src->w > limits->max_src_w || src->h > limits->max_src_h ||
	    (u64)src->w * src->h > limits->max_src_pixels)
		return -ERANGE;
	if ((u64)dst->w > (u64)src->w * DCP_SCALE_MAX_UPSCALE ||
	    (u64)dst->h > (u64)src->h * DCP_SCALE_MAX_UPSCALE ||
	    (u64)src->w > (u64)dst->w * DCP_SCALE_MAX_DOWNSCALE ||
	    (u64)src->h > (u64)dst->h * DCP_SCALE_MAX_DOWNSCALE)
		return -ERANGE;
	return 0;
}

/* True if a full-screen virtual mode fits on @phys_w x @phys_h within hardware limits. */
static inline bool dcp_scale_mode_supported(u32 virt_w, u32 virt_h,
					    u32 phys_w, u32 phys_h,
					    unsigned int scaling_mode,
					    const struct dcp_scale_limits *limits)
{
	struct dcp_scale_viewport vp;
	struct dcp_rect src, dst;

	if (dcp_scale_compute_viewport(virt_w, virt_h, phys_w, phys_h,
				       scaling_mode, &vp))
		return false;
	src = (struct dcp_rect) { .w = virt_w, .h = virt_h };
	dst = (struct dcp_rect) { .x = vp.x, .y = vp.y, .w = vp.w, .h = vp.h };
	return !dcp_scale_validate_hw_rect(&src, &dst, phys_w, phys_h, limits);
}

/*
 * Build a synthetic DRM display mode of size (@virt_w x @virt_h) carrying the
 * exact refresh rate and physical dimensions of @phys. @out must be an
 * unlinked drm_display_mode; callers in the kernel should follow with
 * drm_mode_set_name().
 */
static inline bool dcp_scale_build_mode(struct drm_display_mode *out,
					const struct drm_display_mode *phys,
					u32 virt_w, u32 virt_h)
{
	struct drm_display_mode tmp = {};
	u32 hfp, hs, hbp, vfp, vs, vbp;
	u64 htotal, vtotal, phys_total, virt_total, clk;

	if (!out || !phys || !virt_w || !virt_h ||
	    phys->clock <= 0 || !phys->hdisplay || !phys->vdisplay ||
	    phys->hsync_start < phys->hdisplay ||
	    phys->hsync_end < phys->hsync_start ||
	    phys->htotal < phys->hsync_end ||
	    phys->vsync_start < phys->vdisplay ||
	    phys->vsync_end < phys->vsync_start ||
	    phys->vtotal < phys->vsync_end)
		return false;

	hfp = phys->hsync_start - phys->hdisplay;
	hs = phys->hsync_end - phys->hsync_start;
	hbp = phys->htotal - phys->hsync_end;
	if (!hfp && !hs && !hbp) {
		hfp = 8;
		hs = 16;
		hbp = 8;
	}

	vfp = phys->vsync_start - phys->vdisplay;
	vs = phys->vsync_end - phys->vsync_start;
	vbp = phys->vtotal - phys->vsync_end;
	if (!vfp && !vs && !vbp) {
		vfp = 1;
		vs = 3;
		vbp = 4;
	}

	htotal = (u64)virt_w + hfp + hs + hbp;
	vtotal = (u64)virt_h + vfp + vs + vbp;
	if (htotal > U16_MAX || vtotal > U16_MAX)
		return false;

	phys_total = (u64)phys->htotal * phys->vtotal;
	virt_total = htotal * vtotal;
	/* drm_mode_vrefresh() computes htotal * vtotal in signed int. */
	if (!phys_total || virt_total > INT_MAX ||
	    virt_total > div64_u64(U64_MAX - phys_total / 2, (u32)phys->clock))
		return false;

	clk = div64_u64(virt_total * (u32)phys->clock + phys_total / 2,
			phys_total);
	if (!clk || clk > INT_MAX)
		return false;

	tmp.clock = (int)clk;
	tmp.hdisplay = (u16)virt_w;
	tmp.hsync_start = (u16)(virt_w + hfp);
	tmp.hsync_end = (u16)(virt_w + hfp + hs);
	tmp.htotal = (u16)htotal;
	tmp.vdisplay = (u16)virt_h;
	tmp.vsync_start = (u16)(virt_h + vfp);
	tmp.vsync_end = (u16)(virt_h + vfp + vs);
	tmp.vtotal = (u16)vtotal;
	tmp.vscan = phys->vscan;
	tmp.flags = phys->flags;
	tmp.type = DRM_MODE_TYPE_DRIVER;
	tmp.width_mm = phys->width_mm;
	tmp.height_mm = phys->height_mm;
	*out = tmp;
	return true;
}

/*
 * Synthesize clean universal HiDPI virtual dimensions (multiples of 4 so
 * integer 2x Wayland logical sizes remain even) from a physical display size.
 * Heights are derived from the rounded width to minimize aspect-ratio drift.
 */
static inline unsigned int
dcp_scale_synth_hidpi_dims(u32 phys_w, u32 phys_h,
			   unsigned int scaling_mode,
			   const struct dcp_scale_limits *limits,
			   struct dcp_scale_dims *out, unsigned int max_out)
{
	static const struct {
		u32 num;
		u32 den;
	} ratios[DCP_SCALE_MAX_SYNTH_MODES] = {
		{ 4, 5 },	/* 0.80x  (larger UI) */
		{ 23, 20 },	/* 1.15x  (default-like HiDPI step) */
		{ 4, 3 },	/* 1.333x (more space / 4K->5K) */
		{ 3, 2 },	/* 1.50x  (1080p->1620p / 1440p->4K) */
		{ 5, 3 },	/* 1.667x (1080p->1800p) */
		{ 2, 1 },	/* 2.00x  (full 2x supersampling) */
	};
	unsigned int i, j, count = 0;

	if (!phys_w || !phys_h || !limits || !out || !max_out ||
	    scaling_mode == DRM_MODE_SCALE_NONE)
		return 0;

	for (i = 0; i < DCP_SCALE_MAX_SYNTH_MODES && count < max_out; i++) {
		u64 w, h;
		u64 max_down_w = (u64)phys_w * DCP_SCALE_MAX_DOWNSCALE;
		u64 max_down_h = (u64)phys_h * DCP_SCALE_MAX_DOWNSCALE;
		bool dup = false;

		w = div_u64((u64)phys_w * ratios[i].num +
			    (u64)ratios[i].den * 2,
			    ratios[i].den * 4) * 4;
		if (w > max_down_w)
			w = max_down_w & ~3ULL;
		if (!w || w > U16_MAX)
			continue;

		h = div64_u64(w * phys_h + (u64)phys_w * 2,
			      (u64)phys_w * 4) * 4;
		if (h > max_down_h)
			h = max_down_h & ~3ULL;
		if (!h || h > U16_MAX)
			continue;

		if (w == phys_w && h == phys_h)
			continue;
		if (!dcp_scale_mode_supported((u32)w, (u32)h, phys_w, phys_h,
					      scaling_mode, limits))
			continue;

		for (j = 0; j < count; j++) {
			if (out[j].w == (u32)w && out[j].h == (u32)h) {
				dup = true;
				break;
			}
		}
		if (dup)
			continue;

		out[count++] = (struct dcp_scale_dims){ .w = (u32)w, .h = (u32)h };
	}

	return count;
}

#endif /* APPLE_DCP_SCALE_H */
