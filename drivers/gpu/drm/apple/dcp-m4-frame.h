/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
#ifndef APPLE_DCP_M4_FRAME_H
#define APPLE_DCP_M4_FRAME_H

#include <drm/drm_fourcc.h>
#include <linux/bits.h>
#include <linux/errno.h>
#include <linux/limits.h>
#include <linux/log2.h>
#include <linux/math.h>
#include <linux/overflow.h>
#include <linux/string.h>
#include <linux/types.h>
#include <linux/unaligned.h>
#include "dcp-m4-profile.h"

/* Qualified firmware-26.6.2 swap and physical panel dimensions. */
#define DCP_M4_SWAP_SIZE		(dcp_m4_abi->swap_size)
#define DCP_M4_SURFACE_SIZE	0x22cU
#define DCP_M4_PANEL_WIDTH	(dcp_m4_panel->panel_width)
#define DCP_M4_PANEL_HEIGHT	(dcp_m4_panel->panel_height)

/* Used only after matching firmware-advertised preferred physical timing. */
enum dcp_m4_frame_format {
	DCP_M4_XRGB8888,
	DCP_M4_ARGB8888,
	DCP_M4_XRGB2101010,
	DCP_M4_ARGB2101010,
};

static inline bool dcp_m4_format_valid_panel(enum dcp_m4_frame_format format)
{
	return format == DCP_M4_XRGB8888 || format == DCP_M4_ARGB8888 ||
	       format == DCP_M4_XRGB2101010 || format == DCP_M4_ARGB2101010;
}

static inline int dcp_m4_drm_format(u32 drm_fmt, enum dcp_m4_frame_format *out)
{
	switch (drm_fmt) {
	case DRM_FORMAT_XRGB8888:
		*out = DCP_M4_XRGB8888;
		return 0;
	case DRM_FORMAT_ARGB8888:
		*out = DCP_M4_ARGB8888;
		return 0;
	case DRM_FORMAT_XRGB2101010:
		*out = DCP_M4_XRGB2101010;
		return 0;
	case DRM_FORMAT_ARGB2101010:
		*out = DCP_M4_ARGB2101010;
		return 0;
	default:
		return -EINVAL;
	}
}

/* Apple Interchange (DRM_FORMAT_MOD_APPLE_INTERCHANGE) 32-bit surface ABI. */
#define DCP_M4_ADDR_FMT_LINEAR			0U
#define DCP_M4_ADDR_FMT_INTERCHANGE_TILED	5U
#define DCP_M4_COMPRESSION_INTERCHANGE		3U
#define DCP_M4_IX_TILE_W			16U
#define DCP_M4_IX_TILE_H			16U
#define DCP_M4_IX_TILE_BYTES			(DCP_M4_IX_TILE_W * DCP_M4_IX_TILE_H * 4U)
#define DCP_M4_IX_META_TILE_BYTES		8U
#define DCP_M4_IX_CACHELINE			16U
#define DCP_M4_IX_OFFSET_ALIGN			128U

struct dcp_m4_ix_layout {
	u32 tiles_w;
	u32 tiles_h;
	u32 row_stride;
	u32 meta_offset;
	u32 meta_size;
	u32 size;
};

/*
 * Single-plane 32-bit Apple Interchange layout (matches apple_get_ix_layout()
 * in plane.c and UPPipe::verify_uc_surface() in firmware 26.6.2):
 * 16x16 pixel tiles (1024 B each) followed by 8 B/tile compression metadata
 * sized to the next power-of-two dimensions.
 */
static inline int dcp_m4_interchange_layout(u32 width, u32 height,
					    struct dcp_m4_ix_layout *out)
{
	u32 tiles_w, tiles_h, row_stride, bytes, meta_offset;
	u32 meta_tiles_w, meta_tiles_h, meta_tiles, meta_size, total;

	if (!width || !height || width > BIT(31) || height > BIT(31))
		return -EINVAL;

	tiles_w = (width - 1) / DCP_M4_IX_TILE_W + 1;
	tiles_h = (height - 1) / DCP_M4_IX_TILE_H + 1;
	if (check_mul_overflow(tiles_w, DCP_M4_IX_TILE_BYTES, &row_stride) ||
	    check_mul_overflow(row_stride, tiles_h, &bytes) ||
	    check_add_overflow(bytes, DCP_M4_IX_CACHELINE - 1, &bytes))
		return -EINVAL;
	meta_offset = bytes & ~(DCP_M4_IX_CACHELINE - 1);
	if (meta_offset & (DCP_M4_IX_OFFSET_ALIGN - 1))
		return -EINVAL;

	meta_tiles_w = DIV_ROUND_UP(roundup_pow_of_two(width), DCP_M4_IX_TILE_W);
	meta_tiles_h = DIV_ROUND_UP(roundup_pow_of_two(height), DCP_M4_IX_TILE_H);
	if (check_mul_overflow(meta_tiles_w, meta_tiles_h, &meta_tiles) ||
	    check_mul_overflow(meta_tiles, DCP_M4_IX_META_TILE_BYTES, &bytes) ||
	    check_add_overflow(bytes, DCP_M4_IX_CACHELINE - 1, &bytes))
		return -EINVAL;
	meta_size = bytes & ~(DCP_M4_IX_CACHELINE - 1);
	if (check_add_overflow(meta_offset, meta_size, &total))
		return -EINVAL;

	*out = (struct dcp_m4_ix_layout){
		.tiles_w = tiles_w,
		.tiles_h = tiles_h,
		.row_stride = row_stride,
		.meta_offset = meta_offset,
		.meta_size = meta_size,
		.size = total,
	};
	return 0;
}

static inline bool dcp_m4_modifier_valid(u64 modifier, bool interchange_enabled)
{
	switch (modifier) {
	case DRM_FORMAT_MOD_LINEAR:
		return true;
	case DRM_FORMAT_MOD_APPLE_INTERCHANGE:
		return interchange_enabled;
	default:
		return false;
	}
}

struct dcp_m4_frame {
	u64 dva;
	u64 backing_size;
	u32 width;
	u32 height;
	u32 stride;
	enum dcp_m4_frame_format format;
	/* DRM_FORMAT_MOD_APPLE_INTERCHANGE (16x16 tiled + compression metadata) */
	bool interchange;
	/* Panel rows above the frame: a notch-free frame starts below the notch. */
	u32 dst_y;
};

/* Most notch rows a panel frame may start below (as MAX_NOTCH_HEIGHT). */
#define DCP_M4_MAX_DST_Y	160U

static inline int dcp_m4_frame_size(const struct dcp_m4_frame *frame, u64 *size_out)
{
	if (!frame->width || !frame->height)
		return -EINVAL;

	if (frame->interchange) {
		struct dcp_m4_ix_layout ix;
		u32 min_stride;

		if (dcp_m4_interchange_layout(frame->width, frame->height, &ix))
			return -EINVAL;
		min_stride = ix.row_stride / DCP_M4_IX_TILE_H;
		if (frame->stride < min_stride || frame->stride % 64)
			return -EINVAL;
		*size_out = ix.size;
		return 0;
	}

	if (frame->stride < frame->width * 4ULL || frame->stride % 64)
		return -EINVAL;
	*size_out = (u64)frame->stride * frame->height;
	if (!*size_out || *size_out > 0xffffffffULL)
		return -EINVAL;
	return 0;
}

static inline int dcp_m4_frame_check_on(const struct dcp_m4_frame *frame,
					u32 panel_w, u32 panel_h)
{
	u64 size;

	if (frame->width != panel_w || frame->dst_y > DCP_M4_MAX_DST_Y ||
	    frame->height + frame->dst_y != panel_h ||
	    dcp_m4_frame_size(frame, &size) || frame->backing_size < size ||
	    !frame->dva || frame->dva % 0x4000 || frame->dva >= (1ULL << 42) ||
	    size > (1ULL << 42) - frame->dva ||
	    !dcp_m4_format_valid_panel(frame->format))
		return -EINVAL;
	return 0;
}

static inline int dcp_m4_frame_check(const struct dcp_m4_frame *frame)
{
	if (!dcp_m4_panel)
		return -ENODEV;
	return dcp_m4_frame_check_on(frame, DCP_M4_PANEL_WIDTH, DCP_M4_PANEL_HEIGHT);
}

/* Display-consumer DMA aperture: the 64-GiB DART range at its 1-TiB alias. */
#define DCP_M4_SCANOUT_BASE	(1ULL << 40)
#define DCP_M4_SCANOUT_SIZE	(1ULL << 36)

/* Accumulate one mapped DMA segment; only one exactly contiguous extent qualifies. */
static inline int dcp_m4_extent_add(u64 *start, u64 *length, u64 addr, u64 size)
{
	if (!size)
		return -EINVAL;
	if (!*length) {
		if (size > U64_MAX - addr)
			return -ERANGE;
		*start = addr;
		*length = size;
		return 0;
	}
	/* Invariant: start + length never wraps. */
	if (addr != *start + *length || size > U64_MAX - addr)
		return -ERANGE;
	*length += size;
	return 0;
}

/* A client mapping must cover the needed bytes inside the SID0 aperture. */
static inline int dcp_m4_direct_extent(u64 dva, u64 mapped, u64 needed)
{
	if (!dva || dva % 0x4000 || !needed || mapped < needed ||
	    dva < DCP_M4_SCANOUT_BASE || dva - DCP_M4_SCANOUT_BASE >= DCP_M4_SCANOUT_SIZE ||
	    mapped > DCP_M4_SCANOUT_SIZE - (dva - DCP_M4_SCANOUT_BASE))
		return -ERANGE;
	return 0;
}

/*
 * Describe a qualified client framebuffer at its SID0 DVA, @dst_y rows down
 * the panel; no CPU access.
 */
static inline int dcp_m4_direct_frame_fmt_on(struct dcp_m4_frame *frame, u64 dva, u64 mapped,
					     u32 width, u32 height, u32 pitch,
					     enum dcp_m4_frame_format format, u64 modifier,
					     u32 dst_y, u32 panel_w, u32 panel_h)
{
	u64 needed;

	if (!dcp_m4_modifier_valid(modifier, true) || !dcp_m4_format_valid_panel(format))
		return -EINVAL;
	*frame = (struct dcp_m4_frame) {
		.dva = dva, .backing_size = mapped, .width = width, .height = height,
		.stride = pitch, .format = format,
		.interchange = modifier == DRM_FORMAT_MOD_APPLE_INTERCHANGE,
		.dst_y = dst_y,
	};
	if (dcp_m4_frame_size(frame, &needed))
		return -EINVAL;
	if (dcp_m4_direct_extent(dva, mapped, needed))
		return -ERANGE;
	return dcp_m4_frame_check_on(frame, panel_w, panel_h);
}

static inline int dcp_m4_direct_frame_fmt_at_mod(struct dcp_m4_frame *frame, u64 dva, u64 mapped,
						 u32 width, u32 height, u32 pitch,
						 enum dcp_m4_frame_format format, u64 modifier,
						 u32 dst_y)
{
	if (!dcp_m4_panel)
		return -ENODEV;
	return dcp_m4_direct_frame_fmt_on(frame, dva, mapped, width, height, pitch, format,
					  modifier, dst_y, DCP_M4_PANEL_WIDTH,
					  DCP_M4_PANEL_HEIGHT);
}

static inline int dcp_m4_direct_frame_on(struct dcp_m4_frame *frame, u64 dva, u64 mapped,
					 u32 width, u32 height, u32 pitch, bool alpha,
					 u64 modifier, u32 dst_y, u32 panel_w, u32 panel_h)
{
	return dcp_m4_direct_frame_fmt_on(frame, dva, mapped, width, height, pitch,
					  alpha ? DCP_M4_ARGB8888 : DCP_M4_XRGB8888,
					  modifier, dst_y, panel_w, panel_h);
}

static inline int dcp_m4_direct_frame_at_mod(struct dcp_m4_frame *frame, u64 dva, u64 mapped,
					     u32 width, u32 height, u32 pitch, bool alpha,
					     u64 modifier, u32 dst_y)
{
	if (!dcp_m4_panel)
		return -ENODEV;
	return dcp_m4_direct_frame_on(frame, dva, mapped, width, height, pitch, alpha,
				      modifier, dst_y, DCP_M4_PANEL_WIDTH, DCP_M4_PANEL_HEIGHT);
}

static inline int dcp_m4_direct_frame_at(struct dcp_m4_frame *frame, u64 dva, u64 mapped,
					 u32 width, u32 height, u32 pitch, bool alpha,
					 u32 dst_y)
{
	return dcp_m4_direct_frame_at_mod(frame, dva, mapped, width, height, pitch, alpha,
					  DRM_FORMAT_MOD_LINEAR, dst_y);
}

/* A full-panel client framebuffer. */
static inline int dcp_m4_direct_frame(struct dcp_m4_frame *frame, u64 dva, u64 mapped,
				      u32 width, u32 height, u32 pitch, bool alpha)
{
	return dcp_m4_direct_frame_at(frame, dva, mapped, width, height, pitch, alpha, 0);
}

/* A surface's transfer function and primaries: sRGB + Display P3 D65 by default. */
#define DCP_M4_SURFACE_XFER_FUNC	0x13
#define DCP_M4_SURFACE_COLORSPACE	0x14

/* 'BGRA': 8-bit linear; 'l10r': 10-bit packed RGB with alpha (ARGB2101010). */
#define DCP_M4_FORMAT_BGRA		0x42475241U
#define DCP_M4_FORMAT_L10R		0x6c313072U

/* Single-layer surface record (struct dcp_surface + 47-byte tail = 0x22c). */
static inline void dcp_m4_surface_encode(u8 *surface, const struct dcp_m4_frame *frame)
{
	struct dcp_m4_ix_layout ix;
	u32 plane_stride, size, fourcc;

	memset(surface, 0, DCP_M4_SURFACE_SIZE);
	if (frame->interchange) {
		if (dcp_m4_interchange_layout(frame->width, frame->height, &ix))
			return;
		plane_stride = ix.row_stride;
		size = ix.size;
	} else {
		plane_stride = frame->stride;
		size = frame->stride * frame->height;
	}
	fourcc = (frame->format == DCP_M4_XRGB2101010 ||
		  frame->format == DCP_M4_ARGB2101010) ?
		 DCP_M4_FORMAT_L10R : DCP_M4_FORMAT_BGRA;
	surface[2] = frame->format == DCP_M4_XRGB8888 ||
		     frame->format == DCP_M4_XRGB2101010;
	put_unaligned_le32(1, surface + 3);
	put_unaligned_le32(1, surface + 7);
	put_unaligned_le32(fourcc, surface + 0x0b);
	surface[DCP_M4_SURFACE_XFER_FUNC] = 13;
	surface[DCP_M4_SURFACE_COLORSPACE] = 12;
	put_unaligned_le32(frame->stride, surface + 0x15);
	put_unaligned_le16(1, surface + 0x19);
	surface[0x1b] = 1;
	surface[0x1c] = 1;
	put_unaligned_le32(frame->width, surface + 0x21);
	put_unaligned_le32(frame->height, surface + 0x25);
	put_unaligned_le32(size, surface + 0x29);
	put_unaligned_le32(1, surface + 0x35);
	put_unaligned_le64(1, surface + 0x51);
	put_unaligned_le32(frame->width, surface + 0x59);
	put_unaligned_le32(frame->height, surface + 0x5d);
	put_unaligned_le32(plane_stride, surface + 0x69);
	put_unaligned_le32(size, surface + 0x6d);
	if (frame->interchange) {
		put_unaligned_le16(DCP_M4_IX_TILE_BYTES, surface + 0x71);
		surface[0x73] = DCP_M4_IX_TILE_W;
		surface[0x74] = DCP_M4_IX_TILE_H;
		surface[0x82] = DCP_M4_ADDR_FMT_INTERCHANGE_TILED;
		put_unaligned_le64(1, surface + 0x149);
		put_unaligned_le32(DCP_M4_IX_TILE_W, surface + 0x151);
		put_unaligned_le32(DCP_M4_IX_TILE_H, surface + 0x155);
		put_unaligned_le32(ix.meta_offset, surface + 0x159);
		put_unaligned_le32(0, surface + 0x15d);
		put_unaligned_le32(DCP_M4_IX_META_TILE_BYTES, surface + 0x161);
		put_unaligned_le32(ix.tiles_w, surface + 0x165);
		put_unaligned_le32(ix.tiles_h, surface + 0x169);
		put_unaligned_le32(DCP_M4_COMPRESSION_INTERCHANGE, surface + 0x171);
		put_unaligned_le32(DCP_M4_IX_TILE_BYTES, surface + 0x17c);
		put_unaligned_le32(ix.row_stride, surface + 0x180);
		put_unaligned_le64(1, surface + 0x1ed);
	} else {
		put_unaligned_le16(4, surface + 0x71);
		surface[0x73] = 1;
		surface[0x74] = 1;
		put_unaligned_le64(1, surface + 0x149);
	}
}

/* Encode an integer development brightness without floating-point operations. */
static inline u64 dcp_m4_nits_binary64(u32 nits)
{
	unsigned int bit = 0;

	if (!nits)
		return 0;
	while ((nits >> bit) > 1)
		bit++;
	return ((u64)(1023 + bit) << 52) | ((u64)(nits - (1U << bit)) << (52 - bit));
}

/* Largest external linear XRGB/ARGB scanout (5120x2880x4 = 56.25 MiB <= 64 MiB). */
#define DCP_M4_EXT_MAX_WIDTH	5120U
#define DCP_M4_EXT_MAX_HEIGHT	2880U

/*
 * External outputs: any qualified size up to 5120x2880, same surface layout.
 * The frame must already be described at its wire DVA in an owned mapping.
 */
static inline int dcp_m4_frame_check_ext(const struct dcp_m4_frame *frame)
{
	u64 size = (u64)frame->stride * frame->height;

	if (frame->interchange || !frame->width || !frame->height ||
	    frame->width > DCP_M4_EXT_MAX_WIDTH || frame->height > DCP_M4_EXT_MAX_HEIGHT ||
	    frame->dst_y ||
	    frame->stride < frame->width * 4 || frame->stride % 64 ||
	    !size || size > 0xffffffffULL || frame->backing_size < size ||
	    !frame->dva || frame->dva % 0x4000 || frame->dva >= (1ULL << 42) ||
	    size > (1ULL << 42) - frame->dva ||
	    (frame->format != DCP_M4_XRGB8888 && frame->format != DCP_M4_ARGB8888))
		return -EINVAL;
	return 0;
}

/*
 * One upper surface of an indexed swap (cursor/overlay contract): firmware
 * surface-array index 1..3, a fully on-panel destination (the caller clips),
 * no scaling. A NULL frame removes the surface.
 */
struct dcp_m4_upper {
	const struct dcp_m4_frame *frame;
	u32 index, x, y;
	u32 id, flags;
};

/* As dcp_m4_upper_check(), on an output of @width x @height. */
static inline int dcp_m4_upper_check_on(const struct dcp_m4_upper *u, u32 width, u32 height)
{
	const struct dcp_m4_frame *f = u->frame;
	u64 size;

	if (u->index < 1 || u->index > 3)
		return -EINVAL;
	if (!f)
		return 0;
	size = (u64)f->stride * f->height;
	/* Firmware rejects (or crashes on) visible surfaces below 32x32. */
	if (f->interchange || f->width < 32 || f->height < 32 ||
	    f->width > 256 || f->height > 256 ||
	    f->stride < f->width * 4 || f->stride % 64 || f->backing_size < size ||
	    !f->dva || f->dva % 0x4000 || f->dva >= (1ULL << 42) ||
	    f->format != DCP_M4_ARGB8888 || f->width > width || f->height > height ||
	    u->x > width - f->width || u->y > height - f->height)
		return -EINVAL;
	return 0;
}

static inline int dcp_m4_upper_check(const struct dcp_m4_upper *u)
{
	if (!dcp_m4_panel)
		return -ENODEV;
	return dcp_m4_upper_check_on(u, DCP_M4_PANEL_WIDTH, DCP_M4_PANEL_HEIGHT);
}

/*
 * Swap request. With primary, surface 0 is presented (frame) or everything is
 * blanked (NULL frame, background colour): mask 0x80000007, less the upper
 * indices in keep while presenting (so a primary flip never removes a live
 * cursor), plus them when blanking. upper adds its own update bit: a swap
 * without primary leaves surface 0 untouched (bit 0 clear, null byte 1).
 * An upper surface must lie on the @width x @height output.
 */
static inline int dcp_m4_swap_encode_on(void *output, size_t length, u32 swap_id,
					bool primary, const struct dcp_m4_frame *frame,
					const struct dcp_m4_upper *upper, u32 keep,
					bool brightness_change, u32 nits,
					int (*check)(const struct dcp_m4_frame *frame),
					u32 width, u32 height)
{
	u8 *data = output;
	u32 mask = 0;

	if (!dcp_m4_abi)
		return -ENODEV;
	if (length != DCP_M4_SWAP_SIZE || !swap_id ||
	    (brightness_change && (!dcp_m4_panel || nits > dcp_m4_panel->brightness_max)) ||
	    (!primary && !upper) || (keep & ~0xeU))
		return -EINVAL;
	if (primary && frame && check(frame))
		return -EINVAL;
	if (upper && dcp_m4_upper_check_on(upper, width, height))
		return -EINVAL;
	if (primary)
		mask = frame ? 0x80000007 & ~keep : 0x80000007 | keep;
	if (upper)
		mask |= BIT(upper->index);
	memset(data, 0, length);
	put_unaligned_le32(swap_id, data + 0x98);
	put_unaligned_le32(mask, data + 0x14c);
	put_unaligned_le32(mask, data + 0x150);
	put_unaligned_le32(primary && !frame ? dcp_m4_abi->disabled_color : 0xff000000,
			   data + 0x154);
	memset(data + dcp_m4_abi->swap_nullable, 1, 10);
	data[dcp_m4_abi->swap_tail] = 1;
	data[dcp_m4_abi->swap_tail + 1] = 1;
	if (brightness_change) {
		data[0x354] = 1;
		put_unaligned_le64(dcp_m4_nits_binary64(nits), data + dcp_m4_abi->swap_nits);
	}
	if (primary && frame) {
		put_unaligned_le32(1, data + 0x9c);
		put_unaligned_le32(frame->width, data + 0xb4);
		put_unaligned_le32(frame->height, data + 0xb8);
		/* Destination x, y, w, h: below the notch for a notch-free frame. */
		put_unaligned_le32(frame->dst_y, data + 0x110);
		put_unaligned_le32(frame->width, data + 0x114);
		put_unaligned_le32(frame->height, data + 0x118);
		dcp_m4_surface_encode(data + dcp_m4_abi->swap_surface, frame);
		put_unaligned_le64(frame->dva, data + dcp_m4_abi->swap_dva);
		data[dcp_m4_abi->swap_nullable] = 0;
	}
	if (upper && upper->frame) {
		const struct dcp_m4_frame *f = upper->frame;
		u32 i = upper->index;

		put_unaligned_le32(upper->id, data + 0x9c + 4 * i);
		/* Source x,y,w,h then destination x,y,w,h. */
		put_unaligned_le32(f->width, data + 0xac + 16 * i + 8);
		put_unaligned_le32(f->height, data + 0xac + 16 * i + 12);
		put_unaligned_le32(upper->flags, data + 0xec + 4 * i);
		put_unaligned_le32(upper->x, data + 0x10c + 16 * i);
		put_unaligned_le32(upper->y, data + 0x10c + 16 * i + 4);
		put_unaligned_le32(f->width, data + 0x10c + 16 * i + 8);
		put_unaligned_le32(f->height, data + 0x10c + 16 * i + 12);
		dcp_m4_surface_encode(data + dcp_m4_abi->swap_surface + DCP_M4_SURFACE_SIZE * i, f);
		put_unaligned_le64(f->dva, data + dcp_m4_abi->swap_dva + 8 * i);
		data[dcp_m4_abi->swap_nullable + i] = 0;
	}
	return 0;
}

/* As dcp_m4_swap_encode_on(), on the panel. */
static inline int dcp_m4_swap_encode_full(void *output, size_t length, u32 swap_id,
					  bool primary, const struct dcp_m4_frame *frame,
					  const struct dcp_m4_upper *upper, u32 keep,
					  bool brightness_change, u32 nits,
					  int (*check)(const struct dcp_m4_frame *frame))
{
	if (!dcp_m4_panel)
		return -ENODEV;
	return dcp_m4_swap_encode_on(output, length, swap_id, primary, frame, upper, keep,
				     brightness_change, nits, check, DCP_M4_PANEL_WIDTH,
				     DCP_M4_PANEL_HEIGHT);
}

/* Swap intent that registers surface 0 as the idle-cache surface. */
#define DCP_M4_SWAP_INTENT_IDLE_CACHE	8

/*
 * Retarget an encoded present: the DCP registers rather than presents its
 * sole surface, which must be a distinct object (surface_id other than
 * the primary's 1) from every surface on screen.
 */
static inline void dcp_m4_swap_set_intent(void *output, u32 intent, u32 surface_id)
{
	u8 *data = output;

	put_unaligned_le32(intent, data + dcp_m4_abi->swap_intent);
	put_unaligned_le32(surface_id, data + 0x9c);
}

/*
 * Give the surfaces of an encoded swap (surface 0 if it presents @primary, and
 * @upper's) another transfer function than sRGB (e.g. PQ for panel EDR).
 */
static inline void dcp_m4_swap_set_xfer_func_abi(void *output,
						 const struct dcp_m4_abi *abi,
						 bool primary,
						 const struct dcp_m4_upper *upper,
						 u8 xfer_func)
{
	u8 *surfaces = (u8 *)output + abi->swap_surface;

	if (primary)
		surfaces[DCP_M4_SURFACE_XFER_FUNC] = xfer_func;
	if (upper && upper->frame)
		surfaces[DCP_M4_SURFACE_SIZE * upper->index + DCP_M4_SURFACE_XFER_FUNC] =
			xfer_func;
}

static inline void dcp_m4_swap_set_xfer_func(void *output, bool primary,
					     const struct dcp_m4_upper *upper, u8 xfer_func)
{
	dcp_m4_swap_set_xfer_func_abi(output, dcp_m4_abi, primary, upper, xfer_func);
}

/*
 * Firmware 26.6.2 swap EDR fields: identical wire offsets to desktop 26.x
 * (bl_update +0x354, bl_flags[1/2/4] +0x359/+0x35a/+0x35c, bl_nits +0x35e,
 * bl_limit +0x376, edr_scale +0x37e, edr_headroom +0x3e6).
 */
#define DCP_M4_SWAP_BL_UPDATE		0x354U
#define DCP_M4_SWAP_BL_LIMIT_FLAG	0x359U
#define DCP_M4_SWAP_EDR_SCALE_FLAG	0x35aU
#define DCP_M4_SWAP_EDR_HEADROOM_FLAG	0x35cU
#define DCP_M4_SWAP_BL_LIMIT		0x376U
#define DCP_M4_SWAP_EDR_SCALE		0x37eU
#define DCP_M4_SWAP_EDR_HEADROOM	0x3e6U

static inline void dcp_m4_swap_set_edr_abi(void *output, const struct dcp_m4_abi *abi,
					   u32 bri_nits, u64 edr_scale_f64,
					   bool set_headroom, u64 edr_headroom_f64,
					   bool set_limit, u64 bl_limit_f64)
{
	u8 *data = output;

	data[DCP_M4_SWAP_BL_UPDATE] = 1;
	put_unaligned_le64(dcp_m4_nits_binary64(bri_nits), data + abi->swap_nits);
	data[DCP_M4_SWAP_EDR_SCALE_FLAG] = 1;
	put_unaligned_le64(edr_scale_f64, data + DCP_M4_SWAP_EDR_SCALE);
	if (set_headroom) {
		data[DCP_M4_SWAP_EDR_HEADROOM_FLAG] = 1;
		put_unaligned_le64(edr_headroom_f64, data + DCP_M4_SWAP_EDR_HEADROOM);
	}
	if (set_limit) {
		data[DCP_M4_SWAP_BL_LIMIT_FLAG] = 1;
		put_unaligned_le64(bl_limit_f64, data + DCP_M4_SWAP_BL_LIMIT);
	}
}

static inline void dcp_m4_swap_set_edr(void *output, u32 bri_nits, u64 edr_scale_f64,
				       bool set_headroom, u64 edr_headroom_f64,
				       bool set_limit, u64 bl_limit_f64)
{
	dcp_m4_swap_set_edr_abi(output, dcp_m4_abi, bri_nits, edr_scale_f64,
				set_headroom, edr_headroom_f64, set_limit, bl_limit_f64);
}

/*
 * Wind EDR scale and headroom to 1.0 on a power-off clear swap without setting
 * BL_UPDATE or BL_NITS (so the clear swap keeps the panel dark).
 */
static inline void dcp_m4_swap_clear_edr(void *output)
{
	u8 *data = output;
	u64 unity = dcp_m4_nits_binary64(1);

	data[DCP_M4_SWAP_EDR_SCALE_FLAG] = 1;
	put_unaligned_le64(unity, data + DCP_M4_SWAP_EDR_SCALE);
	data[DCP_M4_SWAP_EDR_HEADROOM_FLAG] = 1;
	put_unaligned_le64(unity, data + DCP_M4_SWAP_EDR_HEADROOM);
}

/*
 * Give the surfaces of an encoded swap (surface 0 if it presents @primary, and
 * @upper's) other primaries than the panel's.
 */
static inline void dcp_m4_swap_set_colorspace_abi(void *output,
						  const struct dcp_m4_abi *abi,
						  bool primary,
						  const struct dcp_m4_upper *upper,
						  u8 colorspace)
{
	u8 *surfaces = (u8 *)output + abi->swap_surface;

	if (primary)
		surfaces[DCP_M4_SURFACE_COLORSPACE] = colorspace;
	if (upper && upper->frame)
		surfaces[DCP_M4_SURFACE_SIZE * upper->index + DCP_M4_SURFACE_COLORSPACE] =
			colorspace;
}

static inline void dcp_m4_swap_set_colorspace(void *output, bool primary,
					      const struct dcp_m4_upper *upper, u8 colorspace)
{
	dcp_m4_swap_set_colorspace_abi(output, dcp_m4_abi, primary, upper, colorspace);
}

/*
 * Set an encoded swap's presentation deadline: IOMobileFramebuffer timestamp
 * types 1, 2 and 7 (+0x0, +0x8, +0x30), as the firmware 26 desktop path
 * fills them (dcp_desktop_present_deadline()). Left 0 on a 120 Hz panel, the
 * DCP completes a swap only every second vblank.
 */
static inline void dcp_m4_swap_set_deadline(void *output, u64 deadline)
{
	u8 *data = output;

	put_unaligned_le64(deadline, data + 0x0);
	put_unaligned_le64(deadline, data + 0x8);
	put_unaligned_le64(deadline, data + 0x30);
}

/*
 * Retarget surface 0 of an encoded external swap to a horizontal tile
 * [src_x, src_x + tile_w) x [0, height) scanned onto [0, tile_w) x [0, height)
 * of a dual-pipe merged output, keeping the full-frame surface descriptor.
 */
static inline int dcp_m4_swap_set_tile(void *output, size_t length, u32 full_width,
				       u32 src_x, u32 tile_w, u32 height)
{
	u8 *data = output;

	if (!output || length < 0x11c || !tile_w || !height ||
	    tile_w > full_width || src_x > full_width - tile_w)
		return -EINVAL;
	put_unaligned_le32(src_x, data + 0xac);
	put_unaligned_le32(0, data + 0xb0);
	put_unaligned_le32(tile_w, data + 0xb4);
	put_unaligned_le32(height, data + 0xb8);
	put_unaligned_le32(0, data + 0x10c);
	put_unaligned_le32(0, data + 0x110);
	put_unaligned_le32(tile_w, data + 0x114);
	put_unaligned_le32(height, data + 0x118);
	return 0;
}

static inline int dcp_m4_swap_encode_checked(void *output, size_t length, u32 swap_id,
					     const struct dcp_m4_frame *frame,
					     bool brightness_change, u32 nits,
					     int (*check)(const struct dcp_m4_frame *frame))
{
	return dcp_m4_swap_encode_full(output, length, swap_id, true, frame, NULL, 0,
				       brightness_change, nits, check);
}

static inline int dcp_m4_swap_encode(void *output, size_t length, u32 swap_id,
				     const struct dcp_m4_frame *frame,
				     bool brightness_change, u32 nits)
{
	return dcp_m4_swap_encode_checked(output, length, swap_id, frame, brightness_change,
					  nits, dcp_m4_frame_check);
}

static inline int dcp_m4_swap_start_reply(const void *input, size_t size, u32 *swap_id)
{
	const u8 *data = input;
	u32 id;

	if (size != 8)
		return -EMSGSIZE;
	id = get_unaligned_le32(data);
	if (!id || get_unaligned_le32(data + 4))
		return -EPROTO;
	*swap_id = id;
	return 0;
}

/* A407 reply and D590 are independent gates; callers must wait for both. */
static inline int dcp_m4_swap_submit_reply(const void *input, size_t size)
{
	const u8 *data = input;

	if (size != 12)
		return -EMSGSIZE;
	return get_unaligned_le32(data + 5) ? -EPROTO : 0;
}

static inline int dcp_m4_swap_complete(const void *input, size_t size, u32 pending_id)
{
	if (!dcp_m4_abi || size != dcp_m4_abi->done_size)
		return -EMSGSIZE;
	return pending_id && get_unaligned_le32(input) == pending_id ? 0 : -EPROTO;
}

/* Serialized owner only. The caller retains both scanout buffers on any error. */
struct dcp_m4_swap_state {
	u32 id;
	int error;
	bool replied;
	bool completed;
	bool emitted;
};

static inline int dcp_m4_swap_fail(struct dcp_m4_swap_state *swap, int error)
{
	if (!swap->error)
		swap->error = error < 0 ? error : -EPROTO;
	return swap->error;
}

/* Begin after A406 supplies its validated ID, before publishing A407. */
static inline int dcp_m4_swap_begin(struct dcp_m4_swap_state *swap, u32 id)
{
	if (swap->error)
		return swap->error;
	if (!id)
		return dcp_m4_swap_fail(swap, -EINVAL);
	if (swap->id && !swap->emitted)
		return dcp_m4_swap_fail(swap, -EBUSY);
	*swap = (struct dcp_m4_swap_state){.id = id};
	return 0;
}

static inline int dcp_m4_swap_record_reply(struct dcp_m4_swap_state *swap,
					 const void *reply, size_t size)
{
	int ret;

	if (swap->error)
		return swap->error;
	if (!swap->id || swap->replied)
		return dcp_m4_swap_fail(swap, -EPROTO);
	ret = dcp_m4_swap_submit_reply(reply, size);
	if (ret)
		return dcp_m4_swap_fail(swap, ret);
	swap->replied = true;
	return 0;
}

/* Called by the exact-shape-validated D590 hook; callback alone is not a flip. */
static inline int dcp_m4_swap_record_done(struct dcp_m4_swap_state *swap, u32 id)
{
	if (swap->error)
		return swap->error;
	if (!swap->id || id != swap->id || swap->completed)
		return dcp_m4_swap_fail(swap, -EPROTO);
	swap->completed = true;
	return 0;
}

/* One completion event, only after both the A407 reply and matching D590. */
static inline int dcp_m4_swap_take_completion(struct dcp_m4_swap_state *swap)
{
	if (swap->error)
		return swap->error;
	if (!swap->id || !swap->replied || !swap->completed || swap->emitted)
		return 0;
	swap->emitted = true;
	return 1;
}

/*
 * Hand a replied swap over to @to, which tracks it from then on (its D590 may
 * be in already): @swap counts as taken, so that the next swap may begin.
 */
static inline int dcp_m4_swap_hand_off(struct dcp_m4_swap_state *swap,
				       struct dcp_m4_swap_state *to)
{
	if (swap->error)
		return swap->error;
	if (!swap->id || !swap->replied || swap->emitted)
		return dcp_m4_swap_fail(swap, -EPROTO);
	*to = *swap;
	swap->completed = true;
	swap->emitted = true;
	return 0;
}

#endif
