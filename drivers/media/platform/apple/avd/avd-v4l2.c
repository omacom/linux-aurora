/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Apple Video Decoder driver
 *
 * Copyright The Asahi Linux Contributors
 *
 * Based on rkvdec driver by Collabora, Ltd.
 * Copyright (C) 2019 Collabora, Ltd.
 * Based on rkvdec driver by Google LLC. (Tomasz Figa <tfiga@chromium.org>)
 * Based on s5p-mfc driver by Samsung Electronics Co., Ltd.
 * Copyright (C) 2011 Samsung Electronics Co., Ltd.
 */

#include <kunit/visibility.h>
#include <linux/pm_runtime.h>
#include <linux/slab.h>

#include <media/v4l2-event.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>

#include "avd.h"
#include "avd-inst.h"

static bool avd_image_fmt_match(enum avd_image_fmt fmt1,
				enum avd_image_fmt fmt2)
{
	return fmt1 == fmt2 || fmt2 == AVD_IMG_FMT_ANY ||
	       fmt1 == AVD_IMG_FMT_ANY;
}

static bool avd_image_fmt_changed(struct avd_ctx *ctx,
				  enum avd_image_fmt image_fmt)
{
	if (image_fmt == AVD_IMG_FMT_ANY)
		return false;

	return ctx->image_fmt != image_fmt;
}

/*
 * The Apple frame-params backend has no Interchange output path, and only
 * decoders with a measured Interchange layout offer it.
 */
static bool avd_capture_fmt_supported(struct avd_ctx *ctx, u32 fourcc)
{
	return !avd_fmt_is_interchange(fourcc) ||
	       (ctx->dev->variant->interchange &&
		!avd_backend_is_apple(ctx->dev));
}

/*
 * The compressed reference layout of a CAPTURE buffer. Linear formats keep
 * it after the picture (the caller sets start_offset); Interchange formats
 * are that layout, from offset 0, and take their depth from the fourcc.
 */
static void avd_capture_comp(struct avd_comp *comp, u32 fourcc,
			     enum avd_image_fmt image_fmt, u32 width, u32 height)
{
	if (avd_fmt_is_interchange(fourcc))
		fill_ix_comp(comp, fourcc == V4L2_PIX_FMT_APPLE_AX03 ? 10 : 8,
			     width, height);
	else
		fill_comp(comp, image_fmt, width, height);
}

/*
 * Whether the allocated CAPTURE buffers already suit @image_fmt: the
 * negotiated pixel format is the one for it and the compressed reference
 * area after the picture is laid out the same. A request applied when its
 * job starts always finds CAPTURE buffers allocated; its picture format is
 * no change then. (ctx->image_fmt can still say ANY there: a client that
 * set the format control only to its default value never reached s_ctrl,
 * as the control framework skips values that equal the current one.)
 */
static bool avd_image_fmt_fits_capture(struct avd_ctx *ctx,
				       enum avd_image_fmt image_fmt)
{
	const struct avd_coded_fmt_desc *desc = ctx->coded_fmt_desc;
	const struct v4l2_pix_format_mplane *pix = &ctx->decoded_fmt.fmt.pix_mp;
	struct avd_comp comp = {};
	bool fourcc_ok = false;
	unsigned int i;

	for (i = 0; i < desc->num_decoded_fmts; i++)
		if (desc->decoded_fmts[i].image_fmt == image_fmt &&
		    desc->decoded_fmts[i].fourcc == pix->pixelformat)
			fourcc_ok = true;
	if (!fourcc_ok)
		return false;

	avd_capture_comp(&comp, pix->pixelformat, image_fmt, pix->width,
			 pix->height);
	return comp.size == ctx->comp.size &&
	       !memcmp(comp.offsets, ctx->comp.offsets, sizeof(comp.offsets));
}

/*
 * Whether a job may program @image_fmt, the picture format that the current
 * value of the codec's format control describes. The CAPTURE buffers and the
 * per-context scratch were sized for ctx->image_fmt (ANY sizes them as 8-bit
 * 4:2:0), and the control's value can differ from it: it may have been set
 * while another codec was selected, or kept over an OUTPUT format change, and
 * an unchanged value never reaches s_ctrl. Refuse the job unless both are the
 * same and the CAPTURE buffers fit it, and unless the scratch a codec sized at
 * STREAMON has the bit depth of the picture (s_ctrl only refuses a change
 * while CAPTURE buffers are allocated, not while OUTPUT streams).
 */
static bool avd_image_fmt_10bit(enum avd_image_fmt fmt)
{
	return fmt == AVD_IMG_FMT_420_10BIT || fmt == AVD_IMG_FMT_422_10BIT;
}

int avd_check_run_image_fmt(struct avd_ctx *ctx, enum avd_image_fmt image_fmt)
{
	enum avd_image_fmt sized = ctx->image_fmt;

	if (sized == AVD_IMG_FMT_ANY)
		sized = AVD_IMG_FMT_420_8BIT;
	if (image_fmt == AVD_IMG_FMT_ANY)
		image_fmt = AVD_IMG_FMT_420_8BIT;
	if (image_fmt != sized || !avd_image_fmt_fits_capture(ctx, image_fmt) ||
	    (ctx->scratch_sized &&
	     avd_image_fmt_10bit(ctx->scratch_fmt) != avd_image_fmt_10bit(image_fmt))) {
		dev_dbg_ratelimited(ctx->dev->dev,
				    "picture format %d does not fit the buffers (%d)\n",
				    image_fmt, ctx->image_fmt);
		return -EINVAL;
	}
	return 0;
}

static u32 avd_enum_decoded_fmt(struct avd_ctx *ctx, int index,
				enum avd_image_fmt image_fmt)
{
	const struct avd_coded_fmt_desc *desc = ctx->coded_fmt_desc;
	int fmt_idx = -1;
	unsigned int i;

	if (WARN_ON(!desc))
		return 0;

	for (i = 0; i < desc->num_decoded_fmts; i++) {
		if (!avd_capture_fmt_supported(ctx, desc->decoded_fmts[i].fourcc))
			continue;
		if (!avd_image_fmt_match(desc->decoded_fmts[i].image_fmt,
					 image_fmt))
			continue;
		fmt_idx++;
		if (index == fmt_idx)
			return desc->decoded_fmts[i].fourcc;
	}

	return 0;
}

static bool avd_is_valid_fmt(struct avd_ctx *ctx, u32 fourcc,
			     enum avd_image_fmt image_fmt)
{
	const struct avd_coded_fmt_desc *desc = ctx->coded_fmt_desc;
	unsigned int i;

	if (!avd_capture_fmt_supported(ctx, fourcc))
		return false;

	for (i = 0; i < desc->num_decoded_fmts; i++) {
		if (avd_image_fmt_match(desc->decoded_fmts[i].image_fmt,
					image_fmt) &&
		    desc->decoded_fmts[i].fourcc == fourcc)
			return true;
	}

	return false;
}

/*
 * Lay out a decoded buffer: the picture, then the compressed reference area
 * described by @comp, then any codec specific tail. An Interchange picture
 * is the compressed reference area itself: it has no linear rows
 * (bytesperline 0), and the codec tail follows it outside the image. Only
 * @pix_mp and @comp are written, so TRY_FMT can use it on a context that is
 * streaming.
 */
static void avd_fill_decoded_pixfmt(struct avd_ctx *ctx,
				    struct v4l2_pix_format_mplane *pix_mp,
				    struct avd_comp *comp)
{
	if (avd_fmt_is_interchange(pix_mp->pixelformat)) {
		avd_capture_comp(comp, pix_mp->pixelformat, ctx->image_fmt,
				 pix_mp->width, pix_mp->height);
		pix_mp->num_planes = 1;
		pix_mp->plane_fmt[0].bytesperline = 0;
		pix_mp->plane_fmt[0].sizeimage = comp->size;
	} else {
		v4l2_fill_pixfmt_mp(pix_mp, pix_mp->pixelformat, pix_mp->width,
				    pix_mp->height);
		comp->start_offset = pix_mp->plane_fmt[0].sizeimage;
		fill_comp(comp, ctx->image_fmt, pix_mp->width, pix_mp->height);
		pix_mp->plane_fmt[0].sizeimage += comp->size;
	}
	if (ctx->coded_fmt_desc->ops->adjust_decoded_fmt)
		ctx->coded_fmt_desc->ops->adjust_decoded_fmt(ctx, pix_mp);
}

static void avd_reset_fmt(struct avd_ctx *ctx, struct v4l2_format *f,
			  u32 fourcc)
{
	memset(f, 0, sizeof(*f));
	f->fmt.pix_mp.pixelformat = fourcc;
	f->fmt.pix_mp.field = V4L2_FIELD_NONE;
	f->fmt.pix_mp.colorspace = V4L2_COLORSPACE_REC709;
	f->fmt.pix_mp.ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	f->fmt.pix_mp.quantization = V4L2_QUANTIZATION_DEFAULT;
	f->fmt.pix_mp.xfer_func = V4L2_XFER_FUNC_DEFAULT;
}

void avd_reset_decoded_fmt(struct avd_ctx *ctx)
{
	struct v4l2_format *f = &ctx->decoded_fmt;
	u32 fourcc;

	fourcc = avd_enum_decoded_fmt(ctx, 0, ctx->image_fmt);
	avd_reset_fmt(ctx, f, fourcc);
	f->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	f->fmt.pix_mp.width = ctx->coded_fmt.fmt.pix_mp.width;
	f->fmt.pix_mp.height = ctx->coded_fmt.fmt.pix_mp.height;
	avd_fill_decoded_pixfmt(ctx, &f->fmt.pix_mp, &ctx->comp);
}

static int avd_try_ctrl(struct v4l2_ctrl *ctrl)
{
	struct avd_ctx *ctx =
		container_of(ctrl->handler, struct avd_ctx, ctrl_hdl);
	const struct avd_coded_fmt_desc *desc = ctx->coded_fmt_desc;

	if (desc->ops->try_ctrl)
		return desc->ops->try_ctrl(ctx, ctrl);

	return 0;
}

static int avd_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct avd_ctx *ctx =
		container_of(ctrl->handler, struct avd_ctx, ctrl_hdl);
	const struct avd_coded_fmt_desc *desc = ctx->coded_fmt_desc;
	enum avd_image_fmt image_fmt;
	struct vb2_queue *vq;

	/* Check if this change requires a capture format reset */
	if (!desc->ops->get_image_fmt)
		return 0;

	image_fmt = desc->ops->get_image_fmt(ctx, ctrl);
	if (avd_image_fmt_changed(ctx, image_fmt)) {
		vq = v4l2_m2m_get_vq(ctx->fh.m2m_ctx,
				     V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);
		if (vb2_is_busy(vq)) {
			if (!avd_image_fmt_fits_capture(ctx, image_fmt))
				return -EBUSY;
			ctx->image_fmt = image_fmt;
			return 0;
		}

		ctx->image_fmt = image_fmt;
		avd_reset_decoded_fmt(ctx);
	}

	return 0;
}

const struct v4l2_ctrl_ops avd_ctrl_ops = {
	.try_ctrl = avd_try_ctrl,
	.s_ctrl = avd_s_ctrl,
};

static const struct avd_ctrl_desc avd_hevc_ctrl_descs[] = {
	{
		.cfg.id = V4L2_CID_STATELESS_HEVC_SLICE_PARAMS,
		.cfg.flags = V4L2_CTRL_FLAG_DYNAMIC_ARRAY,
		.cfg.type = V4L2_CTRL_TYPE_HEVC_SLICE_PARAMS,
		.cfg.dims = { 600 },
	},
	{
		.cfg.id = V4L2_CID_STATELESS_HEVC_SPS,
		.cfg.ops = &avd_ctrl_ops,
	},
	{
		.cfg.id = V4L2_CID_STATELESS_HEVC_PPS,
	},
	{
		.cfg.id = V4L2_CID_STATELESS_HEVC_SCALING_MATRIX,
	},
	{
		.cfg.id = V4L2_CID_STATELESS_HEVC_DECODE_PARAMS,
	},
	{
		.cfg.id = V4L2_CID_STATELESS_HEVC_DECODE_MODE,
		.cfg.min = V4L2_STATELESS_HEVC_DECODE_MODE_FRAME_BASED,
		.cfg.max = V4L2_STATELESS_HEVC_DECODE_MODE_FRAME_BASED,
		.cfg.def = V4L2_STATELESS_HEVC_DECODE_MODE_FRAME_BASED,
	},
	{
		.cfg.id = V4L2_CID_STATELESS_HEVC_START_CODE,
		.cfg.min = V4L2_STATELESS_HEVC_START_CODE_NONE,
		.cfg.def = V4L2_STATELESS_HEVC_START_CODE_NONE,
		.cfg.max = V4L2_STATELESS_HEVC_START_CODE_NONE,
	},
	{
		.cfg.id = V4L2_CID_STATELESS_HEVC_ENTRY_POINT_OFFSETS,
		.cfg.dims = { 256 },
		.cfg.max = 0xffffffff,
		.cfg.step = 1,
	},
	{
		.cfg.id = V4L2_CID_MPEG_VIDEO_HEVC_PROFILE,
		.cfg.min = V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN,
		.cfg.max = V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN_10,
		.cfg.def = V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN,
	},
	{
		.cfg.id = V4L2_CID_MPEG_VIDEO_HEVC_LEVEL,
		.cfg.min = V4L2_MPEG_VIDEO_HEVC_LEVEL_1,
		.cfg.max = V4L2_MPEG_VIDEO_HEVC_LEVEL_5_1,
	},
};

static const struct avd_ctrls avd_hevc_ctrls = {
	.ctrls = avd_hevc_ctrl_descs,
	.num_ctrls = ARRAY_SIZE(avd_hevc_ctrl_descs),
};

static const struct avd_decoded_fmt_desc avd_hevc_decoded_fmts[] = {
	{
		.fourcc = V4L2_PIX_FMT_NV12,
		.image_fmt = AVD_IMG_FMT_420_8BIT,
	},
	{
		.fourcc = V4L2_PIX_FMT_P010,
		.image_fmt = AVD_IMG_FMT_420_10BIT,
	},
	{
		.fourcc = V4L2_PIX_FMT_NV16,
		.image_fmt = AVD_IMG_FMT_422_8BIT,
	},
	{
		.fourcc = V4L2_PIX_FMT_P210,
		.image_fmt = AVD_IMG_FMT_422_10BIT,
	},
	{
		.fourcc = V4L2_PIX_FMT_APPLE_AX12,
		.image_fmt = AVD_IMG_FMT_420_8BIT,
	},
	{
		.fourcc = V4L2_PIX_FMT_APPLE_AX03,
		.image_fmt = AVD_IMG_FMT_420_10BIT,
	},
};

static const struct avd_ctrl_desc avd_h264_ctrl_descs[] = {
	{
		.cfg.id = V4L2_CID_STATELESS_H264_DECODE_PARAMS,
	},
	{
		.cfg.id = V4L2_CID_STATELESS_H264_SPS,
		.cfg.ops = &avd_ctrl_ops,
	},
	{
		.cfg.id = V4L2_CID_STATELESS_H264_PPS,
		.cfg.ops = &avd_ctrl_ops,
	},
	{
		.cfg.id = V4L2_CID_STATELESS_H264_SCALING_MATRIX,
	},
	{
		.cfg.id = V4L2_CID_STATELESS_H264_PRED_WEIGHTS,
	},
	{
		.cfg.id = V4L2_CID_STATELESS_H264_SLICE_PARAMS,
		.cfg.ops = &avd_ctrl_ops,
	},
	{
		.cfg.id = V4L2_CID_STATELESS_H264_DECODE_MODE,
		.cfg.min = V4L2_STATELESS_H264_DECODE_MODE_SLICE_BASED,
		.cfg.max = V4L2_STATELESS_H264_DECODE_MODE_FRAME_BASED,
		.cfg.def = V4L2_STATELESS_H264_DECODE_MODE_SLICE_BASED,
	},
	{
		.cfg.id = V4L2_CID_STATELESS_H264_START_CODE,
		.cfg.min = V4L2_STATELESS_H264_START_CODE_NONE,
		.cfg.max = V4L2_STATELESS_H264_START_CODE_ANNEX_B,
		.cfg.def = V4L2_STATELESS_H264_START_CODE_NONE,
	},
	{
		.cfg.id = V4L2_CID_MPEG_VIDEO_H264_PROFILE,
		.cfg.min = V4L2_MPEG_VIDEO_H264_PROFILE_CONSTRAINED_BASELINE,
		.cfg.max = V4L2_MPEG_VIDEO_H264_PROFILE_HIGH_422_INTRA,
		.cfg.menu_skip_mask =
			BIT(V4L2_MPEG_VIDEO_H264_PROFILE_EXTENDED) |
			BIT(V4L2_MPEG_VIDEO_H264_PROFILE_HIGH_444_PREDICTIVE),
		.cfg.def = V4L2_MPEG_VIDEO_H264_PROFILE_MAIN,
	},
	{
		.cfg.id = V4L2_CID_MPEG_VIDEO_H264_LEVEL,
		.cfg.min = V4L2_MPEG_VIDEO_H264_LEVEL_1_0,
		.cfg.max = V4L2_MPEG_VIDEO_H264_LEVEL_5_1,
	},
};

static const struct avd_ctrls avd_h264_ctrls = {
	.ctrls = avd_h264_ctrl_descs,
	.num_ctrls = ARRAY_SIZE(avd_h264_ctrl_descs),
};

static const struct avd_decoded_fmt_desc avd_h264_decoded_fmts[] = {
	{
		.fourcc = V4L2_PIX_FMT_NV12,
		.image_fmt = AVD_IMG_FMT_420_8BIT,
	},
	{
		.fourcc = V4L2_PIX_FMT_P010,
		.image_fmt = AVD_IMG_FMT_420_10BIT,
	},
	{
		.fourcc = V4L2_PIX_FMT_NV16,
		.image_fmt = AVD_IMG_FMT_422_8BIT,
	},
	{
		.fourcc = V4L2_PIX_FMT_P210,
		.image_fmt = AVD_IMG_FMT_422_10BIT,
	},
	{
		.fourcc = V4L2_PIX_FMT_APPLE_AX12,
		.image_fmt = AVD_IMG_FMT_420_8BIT,
	},
	{
		.fourcc = V4L2_PIX_FMT_APPLE_AX03,
		.image_fmt = AVD_IMG_FMT_420_10BIT,
	},
};

static const struct avd_ctrl_desc avd_vp9_ctrl_descs[] = {
	{
		.cfg.id = V4L2_CID_STATELESS_VP9_FRAME,
		.cfg.ops = &avd_ctrl_ops,
	},
	{
		.cfg.id = V4L2_CID_STATELESS_VP9_COMPRESSED_HDR,
	},
	{
		.cfg.id = V4L2_CID_MPEG_VIDEO_VP9_PROFILE,
		.cfg.min = V4L2_MPEG_VIDEO_VP9_PROFILE_0,
		.cfg.max = V4L2_MPEG_VIDEO_VP9_PROFILE_2,
		.cfg.menu_skip_mask = BIT(V4L2_MPEG_VIDEO_VP9_PROFILE_1),
		.cfg.def = V4L2_MPEG_VIDEO_VP9_PROFILE_0,
	},
};

static const struct avd_ctrls avd_vp9_ctrls = {
	.ctrls = avd_vp9_ctrl_descs,
	.num_ctrls = ARRAY_SIZE(avd_vp9_ctrl_descs),
};

/* VP9 profiles 0 and 2 only; avd_vp9_try_ctrl() refuses the others. */
static const struct avd_decoded_fmt_desc avd_vp9_decoded_fmts[] = {
	{
		.fourcc = V4L2_PIX_FMT_NV12,
		.image_fmt = AVD_IMG_FMT_420_8BIT,
	},
	{
		.fourcc = V4L2_PIX_FMT_P010,
		.image_fmt = AVD_IMG_FMT_420_10BIT,
	},
	{
		.fourcc = V4L2_PIX_FMT_APPLE_AX12,
		.image_fmt = AVD_IMG_FMT_420_8BIT,
	},
	{
		.fourcc = V4L2_PIX_FMT_APPLE_AX03,
		.image_fmt = AVD_IMG_FMT_420_10BIT,
	},
};

/* AV1 Main profile 4:2:0 only; avd_av1_try_ctrl() refuses the others. */
static const struct avd_decoded_fmt_desc avd_av1_decoded_fmts[] = {
	{
		.fourcc = V4L2_PIX_FMT_NV12,
		.image_fmt = AVD_IMG_FMT_420_8BIT,
	},
	{
		.fourcc = V4L2_PIX_FMT_P010,
		.image_fmt = AVD_IMG_FMT_420_10BIT,
	},
	{
		.fourcc = V4L2_PIX_FMT_APPLE_AX12,
		.image_fmt = AVD_IMG_FMT_420_8BIT,
	},
	{
		.fourcc = V4L2_PIX_FMT_APPLE_AX03,
		.image_fmt = AVD_IMG_FMT_420_10BIT,
	},
};

static const struct avd_ctrl_desc avd_av1_ctrl_descs[] = {
	{
		.cfg.id = V4L2_CID_STATELESS_AV1_SEQUENCE,
		.cfg.ops = &avd_ctrl_ops,
	},
	{
		.cfg.id = V4L2_CID_STATELESS_AV1_TILE_GROUP_ENTRY,
		.cfg.dims = { V4L2_AV1_MAX_TILE_COUNT },
	},
	{
		.cfg.id = V4L2_CID_STATELESS_AV1_FRAME,
		.cfg.ops = &avd_ctrl_ops,
	},
	{
		.cfg.id = V4L2_CID_STATELESS_AV1_FILM_GRAIN,
	},
	{
		/* Kept by avd_av1_ready(), see avd_av1_tail_busy(). */
		.cfg = {
			.id = V4L2_CID_APPLE_AVD_AV1_REF_REUSE,
			.name = "AV1 Reference Reuse Ordered",
			.type = V4L2_CTRL_TYPE_BOOLEAN,
			.flags = V4L2_CTRL_FLAG_READ_ONLY,
			.max = 1,
			.step = 1,
			.def = 1,
		},
	},
	{
		/* Kept by avd-av1.c, see update_dec_buf_info(). */
		.cfg = {
			.id = V4L2_CID_APPLE_AVD_AV1_REFRESH_UNUSED,
			.name = "AV1 Refresh Frame Flags Unused",
			.type = V4L2_CTRL_TYPE_BOOLEAN,
			.flags = V4L2_CTRL_FLAG_READ_ONLY,
			.max = 1,
			.step = 1,
			.def = 1,
		},
	},
};

static const struct avd_ctrls avd_av1_ctrls = {
	.ctrls = avd_av1_ctrl_descs,
	.num_ctrls = ARRAY_SIZE(avd_av1_ctrl_descs),
};

static const struct avd_coded_fmt_desc avd_coded_fmts[] = {
	{
		.fourcc = V4L2_PIX_FMT_HEVC_SLICE,
		.frmsize = {
			.min_width = 64,
			.max_width = 16384,
			.step_width = 64,
			.min_height = 64,
			.max_height = 16384,
			.step_height = 16,
		},
		.ctrls = &avd_hevc_ctrls,
		.ops = &avd_hevc_fmt_ops,
		.num_decoded_fmts = ARRAY_SIZE(avd_hevc_decoded_fmts),
		.subsystem_flags = VB2_V4L2_FL_SUPPORTS_M2M_HOLD_CAPTURE_BUF,
		.decoded_fmts = avd_hevc_decoded_fmts,
		.capability = AVD_CAPABILITY_HEVC,
	},
	{
		.fourcc = V4L2_PIX_FMT_H264_SLICE,
		.frmsize = {
			.min_width = 64,
			.max_width = 4096,
			.step_width = 64,
			.min_height = 64,
			.max_height = 4096,
			.step_height = 16,
		},
		.ctrls = &avd_h264_ctrls,
		.ops = &avd_h264_fmt_ops,
		.num_decoded_fmts = ARRAY_SIZE(avd_h264_decoded_fmts),
		.decoded_fmts = avd_h264_decoded_fmts,
		.subsystem_flags = VB2_V4L2_FL_SUPPORTS_M2M_HOLD_CAPTURE_BUF,
		.capability = AVD_CAPABILITY_H264,
	},
	{
		.fourcc = V4L2_PIX_FMT_VP9_FRAME,
		.frmsize = {
			.min_width = 64,
			.max_width = 4096,
			.step_width = 64,
			.min_height = 64,
			.max_height = 4096,
			.step_height = 16,
		},
		.ctrls = &avd_vp9_ctrls,
		.ops = &avd_vp9_fmt_ops,
		.num_decoded_fmts = ARRAY_SIZE(avd_vp9_decoded_fmts),
		.decoded_fmts = avd_vp9_decoded_fmts,
		.capability = AVD_CAPABILITY_VP9,
	},
	{
		.fourcc = V4L2_PIX_FMT_AV1_FRAME,
		.frmsize = {
			.min_width = 64,
			.max_width = 16384,
			.step_width = 64,
			.min_height = 64,
			.max_height = 16384,
			.step_height = 16,
		},
		.ctrls = &avd_av1_ctrls,
		.ops = &avd_av1_fmt_ops,
		.num_decoded_fmts = ARRAY_SIZE(avd_av1_decoded_fmts),
		.decoded_fmts = avd_av1_decoded_fmts,
		.capability = AVD_CAPABILITY_AV1,
	},
};

static bool avd_is_capable(struct avd_ctx *ctx, unsigned int capability)
{
	return (ctx->dev->capabilities & capability) == capability;
}

static const struct avd_coded_fmt_desc *
avd_enum_coded_fmt_desc(struct avd_ctx *ctx, int index)
{
	int fmt_idx = -1;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(avd_coded_fmts); i++) {
		if (!avd_is_capable(ctx, avd_coded_fmts[i].capability))
			continue;
		fmt_idx++;
		if (index == fmt_idx)
			return &avd_coded_fmts[i];
	}

	return NULL;
}

VISIBLE_IF_KUNIT const struct avd_coded_fmt_desc *
avd_find_coded_fmt_desc(struct avd_ctx *ctx, u32 fourcc)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(avd_coded_fmts); i++) {
		if (avd_is_capable(ctx, avd_coded_fmts[i].capability) &&
		    avd_coded_fmts[i].fourcc == fourcc)
			return &avd_coded_fmts[i];
	}

	return NULL;
}

/*
 * The picture format that @desc's stored format controls (those with
 * avd_ctrl_ops: the H.264/HEVC SPS, the VP9 frame, the AV1 sequence) call
 * for. A format control set while the OUTPUT queue held another codec went
 * through that codec's try_ctrl/s_ctrl, which ignore it, so its picture
 * format was never applied; nor does setting the same value again reach
 * s_ctrl. Called when the OUTPUT format selects @desc.
 *
 * A value @desc refuses gives AVD_IMG_FMT_ANY: the codec refuses the frame
 * when it runs. So does the picture format that ANY selects anyway (the
 * first decoded format), which keeps every CAPTURE format enumerable for a
 * client that has not set its controls yet.
 */
VISIBLE_IF_KUNIT enum avd_image_fmt
avd_stored_image_fmt(struct avd_ctx *ctx, const struct avd_coded_fmt_desc *desc)
{
	enum avd_image_fmt image_fmt = AVD_IMG_FMT_ANY;
	unsigned int i;

	if (!desc->ops->get_image_fmt)
		return AVD_IMG_FMT_ANY;

	for (i = 0; i < desc->ctrls->num_ctrls; i++) {
		const struct v4l2_ctrl_config *cfg = &desc->ctrls->ctrls[i].cfg;
		enum avd_image_fmt fmt = AVD_IMG_FMT_ANY;
		struct v4l2_ctrl *ctrl;

		if (cfg->ops != &avd_ctrl_ops)
			continue;
		ctrl = v4l2_ctrl_find(&ctx->ctrl_hdl, cfg->id);
		if (!ctrl)
			continue;

		/*
		 * The codec ops read the new value. Outside a control operation
		 * it may still hold a value that was only tried; give them the
		 * stored one, as the control framework does before an operation.
		 */
		v4l2_ctrl_lock(ctrl);
		memcpy(ctrl->p_new.p, ctrl->p_cur.p,
		       ctrl->elems * ctrl->elem_size);
		if (!desc->ops->try_ctrl || !desc->ops->try_ctrl(ctx, ctrl))
			fmt = desc->ops->get_image_fmt(ctx, ctrl);
		v4l2_ctrl_unlock(ctrl);

		if (fmt != AVD_IMG_FMT_ANY)
			image_fmt = fmt;
	}

	if (image_fmt == desc->decoded_fmts[0].image_fmt)
		return AVD_IMG_FMT_ANY;
	return image_fmt;
}
EXPORT_SYMBOL_IF_KUNIT(avd_stored_image_fmt);

void avd_reset_coded_fmt(struct avd_ctx *ctx)
{
	struct v4l2_format *f = &ctx->coded_fmt;

	ctx->coded_fmt_desc = avd_enum_coded_fmt_desc(ctx, 0);
	avd_reset_fmt(ctx, f, ctx->coded_fmt_desc->fourcc);

	f->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	f->fmt.pix_mp.width = ctx->coded_fmt_desc->frmsize.min_width;
	f->fmt.pix_mp.height = ctx->coded_fmt_desc->frmsize.min_height;

	f->fmt.pix_mp.num_planes = 1;
	if (!f->fmt.pix_mp.plane_fmt[0].sizeimage)
		f->fmt.pix_mp.plane_fmt[0].sizeimage =
			f->fmt.pix_mp.width * f->fmt.pix_mp.height;
}

static int avd_enum_framesizes(struct file *file, void *priv,
			       struct v4l2_frmsizeenum *fsize)
{
	struct avd_ctx *ctx = file_to_ctx(file);
	const struct avd_coded_fmt_desc *desc;

	if (fsize->index != 0)
		return -EINVAL;

	desc = avd_find_coded_fmt_desc(ctx, fsize->pixel_format);
	if (!desc)
		return -EINVAL;

	fsize->type = V4L2_FRMSIZE_TYPE_CONTINUOUS;
	fsize->stepwise.min_width = 1;
	fsize->stepwise.max_width = desc->frmsize.max_width;
	fsize->stepwise.step_width = 1;
	fsize->stepwise.min_height = 1;
	fsize->stepwise.max_height = desc->frmsize.max_height;
	fsize->stepwise.step_height = 1;

	return 0;
}

static int avd_querycap(struct file *file, void *priv,
			struct v4l2_capability *cap)
{
	struct avd_dev *avd = video_drvdata(file);
	struct video_device *vdev = video_devdata(file);

	strscpy(cap->driver, avd->dev->driver->name, sizeof(cap->driver));
	strscpy(cap->card, vdev->name, sizeof(cap->card));
	return 0;
}

/*
 * The coded end steps widths by 64, so a coded width also stands for
 * pictures up to 63 pixels narrower. An Interchange image is laid out on
 * 32-pixel tile columns: let its width go down to the first column such a
 * picture can end in, so that a 96 pixel wide picture (coded at 128) keeps
 * its 3 columns. Heights step by 16 on both ends, which keeps the tile rows
 * of the picture. Codec tails placed for the coded size are reserved for the
 * larger of the two sizes.
 */
static void avd_apply_ix_size(struct avd_ctx *ctx,
			      const struct v4l2_frmsize_stepwise *coded,
			      struct v4l2_pix_format_mplane *pix_mp)
{
	struct v4l2_frmsize_stepwise ix = *coded;
	u32 coded_w = ctx->coded_fmt.fmt.pix_mp.width;
	u32 min_w = coded->min_width;

	if (coded_w > coded->min_width)
		min_w = max(min_w, ALIGN(coded_w - coded->step_width + 1,
					 AVD_IX_TILE));
	ix.step_width = AVD_IX_TILE;

	pix_mp->width = max(pix_mp->width, min_w);
	pix_mp->height = max(pix_mp->height, ctx->coded_fmt.fmt.pix_mp.height);
	v4l2_apply_frmsize_constraints(&pix_mp->width, &pix_mp->height, &ix);
}

static int avd_try_decoded_fmt(struct avd_ctx *ctx, struct v4l2_format *f,
			       struct avd_comp *comp)
{
	struct v4l2_pix_format_mplane *pix_mp = &f->fmt.pix_mp;
	const struct avd_coded_fmt_desc *coded_desc;

	/*
	 * The codec context should point to a coded format desc, if the format
	 * on the coded end has not been set yet, it should point to the
	 * default value.
	 */
	coded_desc = ctx->coded_fmt_desc;
	if (WARN_ON(!coded_desc)) {
		dev_err(ctx->dev->dev, "no coded desc!");
		return -EINVAL;
	}

	if (!avd_is_valid_fmt(ctx, pix_mp->pixelformat, ctx->image_fmt))
		pix_mp->pixelformat =
			avd_enum_decoded_fmt(ctx, 0, ctx->image_fmt);

	/* Always apply the frmsize constraint of the coded end. */
	if (avd_fmt_is_interchange(pix_mp->pixelformat)) {
		avd_apply_ix_size(ctx, &coded_desc->frmsize, pix_mp);
	} else {
		pix_mp->width = max(pix_mp->width,
				    ctx->coded_fmt.fmt.pix_mp.width);
		pix_mp->height = max(pix_mp->height,
				     ctx->coded_fmt.fmt.pix_mp.height);
		v4l2_apply_frmsize_constraints(&pix_mp->width, &pix_mp->height,
					       &coded_desc->frmsize);
	}

	avd_fill_decoded_pixfmt(ctx, pix_mp, comp);
	pix_mp->field = V4L2_FIELD_NONE;

	return 0;
}

VISIBLE_IF_KUNIT int avd_try_capture_fmt(struct file *file, void *priv,
					 struct v4l2_format *f)
{
	struct avd_comp comp;

	return avd_try_decoded_fmt(file_to_ctx(file), f, &comp);
}
EXPORT_SYMBOL_IF_KUNIT(avd_try_capture_fmt);

static int avd_try_output_fmt(struct file *file, void *priv,
			      struct v4l2_format *f)
{
	struct v4l2_pix_format_mplane *pix_mp = &f->fmt.pix_mp;
	struct avd_ctx *ctx = file_to_ctx(file);
	const struct avd_coded_fmt_desc *desc;

	desc = avd_find_coded_fmt_desc(ctx, pix_mp->pixelformat);
	if (!desc) {
		desc = avd_enum_coded_fmt_desc(ctx, 0);
		pix_mp->pixelformat = desc->fourcc;
	}

	v4l2_apply_frmsize_constraints(&pix_mp->width, &pix_mp->height,
				       &desc->frmsize);

	pix_mp->field = V4L2_FIELD_NONE;
	/* All coded formats are considered single planar for now. */
	pix_mp->num_planes = 1;

	if (!pix_mp->plane_fmt[0].sizeimage)
		pix_mp->plane_fmt[0].sizeimage =
			pix_mp->width * f->fmt.pix_mp.height;

	return 0;
}

VISIBLE_IF_KUNIT int avd_s_capture_fmt(struct file *file, void *priv,
				       struct v4l2_format *f)
{
	struct avd_ctx *ctx = file_to_ctx(file);
	struct avd_comp comp;
	struct vb2_queue *vq;
	int ret;

	/* Change not allowed if queue is busy */
	vq = v4l2_m2m_get_vq(ctx->fh.m2m_ctx,
			     V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);
	if (vb2_is_busy(vq))
		return -EBUSY;

	ret = avd_try_decoded_fmt(ctx, f, &comp);
	if (ret)
		return ret;

	ctx->decoded_fmt = *f;
	ctx->comp = comp;
	return 0;
}
EXPORT_SYMBOL_IF_KUNIT(avd_s_capture_fmt);

static int avd_s_output_fmt(struct file *file, void *priv,
			    struct v4l2_format *f)
{
	struct avd_ctx *ctx = file_to_ctx(file);
	struct v4l2_m2m_ctx *m2m_ctx = ctx->fh.m2m_ctx;
	const struct avd_coded_fmt_desc *desc;
	struct v4l2_format *cap_fmt;
	struct vb2_queue *peer_vq, *vq;
	int ret;

	/*
	 * In order to support dynamic resolution change, the decoder admits
	 * a resolution change, as long as the pixelformat remains. Can't be
	 * done if streaming.
	 */
	vq = v4l2_m2m_get_vq(m2m_ctx, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);
	if (vb2_is_streaming(vq) ||
	    (vb2_is_busy(vq) && f->fmt.pix_mp.pixelformat !=
					ctx->coded_fmt.fmt.pix_mp.pixelformat))
		return -EBUSY;

	/*
	 * Since format change on the OUTPUT queue will reset the CAPTURE
	 * queue, we can't allow doing so when the CAPTURE queue has buffers
	 * allocated.
	 */
	peer_vq = v4l2_m2m_get_vq(m2m_ctx, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);
	if (vb2_is_busy(peer_vq))
		return -EBUSY;

	ret = avd_try_output_fmt(file, priv, f);
	if (ret)
		return ret;

	desc = avd_find_coded_fmt_desc(ctx, f->fmt.pix_mp.pixelformat);
	if (!desc)
		return -EINVAL;
	ctx->coded_fmt_desc = desc;
	ctx->coded_fmt = *f;

	/*
	 * Current decoded format might have become invalid with newly
	 * selected codec, so reset it to default just to be safe and
	 * keep internal driver state sane. User is mandated to set
	 * the decoded format again after we return, so we don't need
	 * anything smarter. The default follows the format controls the
	 * codec already holds, which may have been set before this.
	 *
	 * Note that this will propagates any size changes to the decoded format.
	 */
	ctx->image_fmt = avd_stored_image_fmt(ctx, desc);
	avd_reset_decoded_fmt(ctx);

	/* Propagate colorspace information to capture. */
	cap_fmt = &ctx->decoded_fmt;
	cap_fmt->fmt.pix_mp.colorspace = f->fmt.pix_mp.colorspace;
	cap_fmt->fmt.pix_mp.xfer_func = f->fmt.pix_mp.xfer_func;
	cap_fmt->fmt.pix_mp.ycbcr_enc = f->fmt.pix_mp.ycbcr_enc;
	cap_fmt->fmt.pix_mp.quantization = f->fmt.pix_mp.quantization;

	/* Enable format specific queue features */
	vq->subsystem_flags = desc->subsystem_flags;

	return 0;
}

static int avd_g_output_fmt(struct file *file, void *priv,
			    struct v4l2_format *f)
{
	struct avd_ctx *ctx = file_to_ctx(file);

	*f = ctx->coded_fmt;
	return 0;
}

static int avd_g_capture_fmt(struct file *file, void *priv,
			     struct v4l2_format *f)
{
	struct avd_ctx *ctx = file_to_ctx(file);

	*f = ctx->decoded_fmt;
	return 0;
}

static int avd_enum_output_fmt(struct file *file, void *priv,
			       struct v4l2_fmtdesc *f)
{
	struct avd_ctx *ctx = file_to_ctx(file);
	const struct avd_coded_fmt_desc *desc;

	desc = avd_enum_coded_fmt_desc(ctx, f->index);
	if (!desc)
		return -EINVAL;

	f->pixelformat = desc->fourcc;
	return 0;
}

static int avd_enum_capture_fmt(struct file *file, void *priv,
				struct v4l2_fmtdesc *f)
{
	struct avd_ctx *ctx = file_to_ctx(file);
	u32 fourcc;

	fourcc = avd_enum_decoded_fmt(ctx, f->index, ctx->image_fmt);
	if (!fourcc)
		return -EINVAL;

	f->pixelformat = fourcc;
	if (fourcc == V4L2_PIX_FMT_APPLE_AX12)
		strscpy(f->description, "Apple Interchange 8-bit 4:2:0",
			sizeof(f->description));
	else if (fourcc == V4L2_PIX_FMT_APPLE_AX03)
		strscpy(f->description, "Apple Interchange 10-bit 4:2:0",
			sizeof(f->description));
	return 0;
}

/*
 * FLUSH with no OUTPUT queued makes the generic helper return the held
 * CAPTURE buffer as DONE. A codec whose held buffers hold no decoded picture
 * drops that picture and returns the buffer as ERROR instead, so userspace
 * never takes stale memory for the last frame. Every ioctl and request queue
 * runs under vdev_lock, so no OUTPUT buffer can arrive meanwhile; device_run
 * and retirement change held buffers and codec state only under queue_mutex.
 */
static int avd_decoder_cmd(struct file *file, void *priv,
			   struct v4l2_decoder_cmd *dc)
{
	struct avd_ctx *ctx = file_to_ctx(file);
	const struct avd_coded_fmt_desc *desc = ctx->coded_fmt_desc;
	struct v4l2_m2m_ctx *m2m_ctx = ctx->fh.m2m_ctx;
	struct vb2_v4l2_buffer *cap_vb;
	int ret;

	if (!desc || !desc->ops->flush_held)
		return v4l2_m2m_ioctl_stateless_decoder_cmd(file, priv, dc);

	ret = v4l2_m2m_ioctl_stateless_try_decoder_cmd(file, priv, dc);
	if (ret < 0)
		return ret;

	/*
	 * m2m holds the CAPTURE buffer at the head of the queue, the one the
	 * HOLD slice decoded into, not the last one queued.
	 */
	mutex_lock(&ctx->dev->queue_mutex);
	cap_vb = v4l2_m2m_last_src_buf(m2m_ctx) ? NULL :
		 v4l2_m2m_next_dst_buf(m2m_ctx);
	if (cap_vb && cap_vb->is_held && desc->ops->flush_held(ctx, cap_vb)) {
		/* No picture was decoded into it: no later frame may read it. */
		avd_ref_withdraw(ctx, vb2_to_avd_decoded_buf(&cap_vb->vb2_buf));
		cap_vb->is_held = false;
		v4l2_m2m_dst_buf_remove_by_buf(m2m_ctx, cap_vb);
		v4l2_m2m_buf_done(cap_vb, VB2_BUF_STATE_ERROR);
	} else {
		ret = v4l2_m2m_ioctl_stateless_decoder_cmd(file, priv, dc);
	}
	mutex_unlock(&ctx->dev->queue_mutex);

	return ret;
}

const struct v4l2_ioctl_ops avd_ioctl_ops = {
	.vidioc_querycap = avd_querycap,
	.vidioc_enum_framesizes = avd_enum_framesizes,

	.vidioc_try_fmt_vid_cap_mplane = avd_try_capture_fmt,
	.vidioc_try_fmt_vid_out_mplane = avd_try_output_fmt,
	.vidioc_s_fmt_vid_out_mplane = avd_s_output_fmt,
	.vidioc_s_fmt_vid_cap_mplane = avd_s_capture_fmt,
	.vidioc_g_fmt_vid_out_mplane = avd_g_output_fmt,
	.vidioc_g_fmt_vid_cap_mplane = avd_g_capture_fmt,
	.vidioc_enum_fmt_vid_out = avd_enum_output_fmt,
	.vidioc_enum_fmt_vid_cap = avd_enum_capture_fmt,

	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf = v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_prepare_buf = v4l2_m2m_ioctl_prepare_buf,
	.vidioc_create_bufs = v4l2_m2m_ioctl_create_bufs,
	.vidioc_expbuf = v4l2_m2m_ioctl_expbuf,

	.vidioc_subscribe_event = v4l2_ctrl_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,

	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = v4l2_m2m_ioctl_streamoff,

	.vidioc_decoder_cmd = avd_decoder_cmd,
	.vidioc_try_decoder_cmd = v4l2_m2m_ioctl_stateless_try_decoder_cmd,
};

static int avd_queue_setup(struct vb2_queue *vq, unsigned int *num_buffers,
			   unsigned int *num_planes, unsigned int sizes[],
			   struct device *alloc_devs[])
{
	struct avd_ctx *ctx = vb2_get_drv_priv(vq);
	struct v4l2_format *f;
	unsigned int i;

	if (V4L2_TYPE_IS_OUTPUT(vq->type))
		f = &ctx->coded_fmt;
	else
		f = &ctx->decoded_fmt;

	if (*num_planes) {
		if (*num_planes != f->fmt.pix_mp.num_planes)
			return -EINVAL;

		for (i = 0; i < f->fmt.pix_mp.num_planes; i++) {
			if (sizes[i] < f->fmt.pix_mp.plane_fmt[i].sizeimage)
				return -EINVAL;
		}
	} else {
		*num_planes = f->fmt.pix_mp.num_planes;
		for (i = 0; i < f->fmt.pix_mp.num_planes; i++)
			sizes[i] = f->fmt.pix_mp.plane_fmt[i].sizeimage;
	}

	return 0;
}

static int avd_buf_prepare(struct vb2_buffer *vb)
{
	struct vb2_queue *vq = vb->vb2_queue;
	struct avd_ctx *ctx = vb2_get_drv_priv(vq);
	struct v4l2_format *f;
	unsigned int i;

	if (V4L2_TYPE_IS_OUTPUT(vq->type))
		f = &ctx->coded_fmt;
	else
		f = &ctx->decoded_fmt;

	for (i = 0; i < f->fmt.pix_mp.num_planes; ++i) {
		u32 sizeimage = f->fmt.pix_mp.plane_fmt[i].sizeimage;

		if (vb2_plane_size(vb, i) < sizeimage)
			return -EINVAL;
	}

	/*
	 * Buffer's bytesused must be written by driver for CAPTURE buffers.
	 * (for OUTPUT buffers, if userspace passes 0 bytesused, v4l2-core sets
	 * it to buffer length).
	 */
	if (V4L2_TYPE_IS_CAPTURE(vq->type)) {
		vb2_to_avd_decoded_buf(vb)->grey_chroma_offset = 0;
		vb2_set_plane_payload(vb, 0,
				      f->fmt.pix_mp.plane_fmt[0].sizeimage);
	}

	return 0;
}

static void avd_buf_finish(struct vb2_buffer *vb)
{
	struct avd_decoded_buffer *buf;
	size_t luma;
	u8 *y;

	if (!V4L2_TYPE_IS_CAPTURE(vb->vb2_queue->type))
		return;

	buf = vb2_to_avd_decoded_buf(vb);
	luma = buf->grey_chroma_offset;
	buf->grey_chroma_offset = 0;
	if (!luma || vb->state != VB2_BUF_STATE_DONE)
		return;

	/* VB2 has synchronized the capture buffer for CPU access. */
	y = vb2_plane_vaddr(vb, 0);
	if (!y)
		return;

	if (buf->grey_chroma_10bit) {
		/* P010: 16-bit little-endian samples, 512 << 6. */
		for (size_t i = 0; i + 1 < luma / 2; i += 2) {
			y[luma + i] = 0x00;
			y[luma + i + 1] = 0x80;
		}
	} else {
		memset(y + luma, 0x80, luma / 2);
	}
}

/*
 * vb2 releases the memory of a CAPTURE buffer after this returns: on a new
 * DMA-BUF, a failed prepare or freeing the queue. A failed prepare keeps
 * the timestamp, so forget the picture here, or a later prepare would give
 * new memory the identity of a decoded reference. Then wait for the frames
 * that pinned the buffer as a reference to retire, see avd_find_ref(). They
 * read its compression layout without the lock, so clear it only after.
 */
static void avd_buf_cleanup(struct vb2_buffer *vb)
{
	struct avd_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct avd_decoded_buffer *buf = vb2_to_avd_decoded_buf(vb);

	if (!V4L2_TYPE_IS_CAPTURE(vb->vb2_queue->type))
		return;

	/* vb2's flag; avd_find_ref() looks only at the published timestamp. */
	vb->copied_timestamp = 0;
	avd_ref_forget(ctx, buf);

	wait_event(ctx->ref_wait, !READ_ONCE(buf->pins));
	memset(&buf->comp, 0, sizeof(buf->comp));
	kfree(buf->av1_cdfs);
	buf->av1_cdfs = NULL;
	avd_buf_free(ctx->dev, &buf->av1_seg);
}

static void avd_buf_queue(struct vb2_buffer *vb)
{
	struct avd_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);

	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, vbuf);
}

static int avd_buf_out_validate(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);

	vbuf->field = V4L2_FIELD_NONE;
	return 0;
}

static void avd_buf_request_complete(struct vb2_buffer *vb)
{
	struct avd_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_ctrl_request_complete(vb->req_obj.req, &ctx->ctrl_hdl);
}

static int avd_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct avd_ctx *ctx = vb2_get_drv_priv(q);

	const struct avd_coded_fmt_desc *desc;
	struct vb2_v4l2_buffer *vbuf;
	int ret;

	WRITE_ONCE(ctx->draining, false);
	if (V4L2_TYPE_IS_CAPTURE(q->type))
		return 0;
	/* A new stream gets a fresh hardware error budget. */
	ctx->hw_errors = 0;
	ctx->broken = false;

	desc = ctx->coded_fmt_desc;
	if (WARN_ON(!desc)) {
		ret = -EINVAL;
		goto err_return_buffers;
	}

	/*
	 * The context's instruction FIFO is only used while OUTPUT streams.
	 * Frames are bounded by the CAPTURE format, which can be larger than
	 * the OUTPUT one.
	 */
	ctx->fifo_size = avd_fifo_size(max(ctx->coded_fmt.fmt.pix_mp.width,
					   ctx->decoded_fmt.fmt.pix_mp.width),
				       max(ctx->coded_fmt.fmt.pix_mp.height,
					   ctx->decoded_fmt.fmt.pix_mp.height));
	ret = avd_buf_alloc(ctx->dev, &ctx->inst, ctx->fifo_size);
	if (ret)
		goto err_return_buffers;

	if (desc->ops->start) {
		ret = desc->ops->start(ctx);
		if (ret)
			goto err_free_inst;
	}

	return 0;

err_free_inst:
	avd_buf_free(ctx->dev, &ctx->inst);
err_return_buffers:
	/* Keep requests queued for a later STREAMON retry. */
	while ((vbuf = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx)))
		v4l2_m2m_buf_done(vbuf, VB2_BUF_STATE_QUEUED);
	return ret;
}

static void avd_m2m_queue_cleanup(struct vb2_queue *vq, u32 state)
{
	struct avd_ctx *ctx = vb2_get_drv_priv(vq);

	while (true) {
		struct vb2_v4l2_buffer *vbuf;

		if (V4L2_TYPE_IS_OUTPUT(vq->type))
			vbuf = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
		else
			vbuf = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);

		if (!vbuf)
			break;

		v4l2_ctrl_request_complete(vbuf->vb2_buf.req_obj.req,
					   &ctx->ctrl_hdl);
		v4l2_m2m_buf_done(vbuf, state);
	}
}

static void avd_stop_streaming(struct vb2_queue *q)
{
	struct avd_ctx *ctx = vb2_get_drv_priv(q);

	avd_queue_drain(ctx);
	if (V4L2_TYPE_IS_OUTPUT(q->type)) {
		const struct avd_coded_fmt_desc *desc = ctx->coded_fmt_desc;

		if (WARN_ON(!desc))
			return;

		if (desc->ops->stop)
			desc->ops->stop(ctx);
		avd_buf_free(ctx->dev, &ctx->inst);

		/* Drop a job table left over from a frame that never finished. */
		kvfree(ctx->job.segments);
		ctx->job.segments = NULL;
	} else {
		/* vb2 forgets every CAPTURE timestamp after this returns. */
		avd_ref_withdraw_all(ctx);
		if (ctx->coded_fmt_desc && ctx->coded_fmt_desc->ops->cap_stop) {
			mutex_lock(&ctx->dev->queue_mutex);
			ctx->coded_fmt_desc->ops->cap_stop(ctx);
			mutex_unlock(&ctx->dev->queue_mutex);
		}
	}

	avd_m2m_queue_cleanup(q, VB2_BUF_STATE_ERROR);
}

const struct vb2_ops avd_queue_ops = {
	.queue_setup = avd_queue_setup,
	.buf_prepare = avd_buf_prepare,
	.buf_finish = avd_buf_finish,
	.buf_cleanup = avd_buf_cleanup,
	.buf_queue = avd_buf_queue,
	.buf_out_validate = avd_buf_out_validate,
	.buf_request_complete = avd_buf_request_complete,
	.start_streaming = avd_start_streaming,
	.stop_streaming = avd_stop_streaming,
};

/* Legacy multi-slice codecs finish held OUTPUT requests during prepare. */
void avd_job_finish_no_pm(struct avd_ctx *ctx, enum vb2_buffer_state result)
{
	if (WARN_ON(!ctx->dev->building))
		return;
	ctx->dev->compat_held = true;
	ctx->dev->building->status = result == VB2_BUF_STATE_DONE ? 0 : -EIO;
}

void avd_job_finish(struct avd_ctx *ctx, enum vb2_buffer_state result)
{
	avd_job_finish_no_pm(ctx, result);
}

/*
 * An Interchange CAPTURE buffer is laid out for the tile grid of its format,
 * and the hardware writes the tile grid of the picture. Padding inside the
 * last tile row or column (1080 rows in a 1088 row format) changes nothing;
 * a different grid moves every region, so the format must be renegotiated.
 */
int avd_check_ix_grid(struct avd_ctx *ctx, u32 width, u32 height)
{
	const struct v4l2_pix_format_mplane *pix = &ctx->decoded_fmt.fmt.pix_mp;

	if (!avd_fmt_is_interchange(pix->pixelformat))
		return 0;
	if (DIV_ROUND_UP(width, AVD_IX_TILE) !=
		    DIV_ROUND_UP(pix->width, AVD_IX_TILE) ||
	    DIV_ROUND_UP(height, AVD_IX_TILE) !=
		    DIV_ROUND_UP(pix->height, AVD_IX_TILE)) {
		dev_dbg_ratelimited(ctx->dev->dev,
				    "picture %ux%u is not on the tile grid of the %ux%u buffers\n",
				    width, height, pix->width, pix->height);
		return -EINVAL;
	}
	return 0;
}

void avd_run_preamble(struct avd_ctx *ctx, struct avd_run *run)
{
	struct media_request *src_req;
	struct avd_decoded_buffer *dst;

	memset(run, 0, sizeof(*run));

	run->bufs.src = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
	run->bufs.dst = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);

	run->coded_in =
		vb2_dma_contig_plane_dma_addr(&run->bufs.src->vb2_buf, 0);
	run->y_out = vb2_dma_contig_plane_dma_addr(&run->bufs.dst->vb2_buf, 0);
	run->uv_out = run->y_out +
		      ctx->decoded_fmt.fmt.pix_mp.plane_fmt[0].bytesperline *
			      ctx->decoded_fmt.fmt.pix_mp.height;

	run->comp_out = run->y_out + ctx->comp.start_offset;
	/* Interchange output is the reference image: skip the linear write. */
	ctx->decomp =
		!avd_fmt_is_interchange(ctx->decoded_fmt.fmt.pix_mp.pixelformat);

	dst = vb2_to_avd_decoded_buf(&run->bufs.dst->vb2_buf);
	memcpy(&dst->comp, &ctx->comp, sizeof(ctx->comp));

	/* Apply request(s) controls if needed. */
	src_req = run->bufs.src->vb2_buf.req_obj.req;
	if (src_req)
		run->setup_err = v4l2_ctrl_request_setup(src_req, &ctx->ctrl_hdl);
	/* CAPTURE was set larger after STREAMON: the FIFOs are too small. */
	if (!run->setup_err &&
	    avd_fifo_size(ctx->decoded_fmt.fmt.pix_mp.width,
			  ctx->decoded_fmt.fmt.pix_mp.height) > ctx->fifo_size)
		run->setup_err = -EINVAL;
	if (run->setup_err)
		dev_err_ratelimited(ctx->dev->dev,
				    "request controls not applied (%d), failing the frame\n",
				    run->setup_err);

	v4l2_m2m_buf_copy_metadata(run->bufs.src, run->bufs.dst);
	avd_ref_publish(ctx, dst, run->bufs.src->vb2_buf.timestamp);
}

void avd_run_postamble(struct avd_ctx *ctx, struct avd_run *run)
{
	struct media_request *src_req = run->bufs.src->vb2_buf.req_obj.req;

	if (src_req)
		v4l2_ctrl_request_complete(src_req, &ctx->ctrl_hdl);
}

/*
 * Copy the current value of a fixed-size control for a run. Requests are
 * applied to the controls before a run reads them, but a control can also be
 * set directly at any time, which rewrites its value under the control lock
 * only. A run that checks a value and then reads it again from the control
 * may see two different values. Take one copy under the lock; the run checks
 * and uses that copy. @size must be the size of the control's value.
 */
VISIBLE_IF_KUNIT int avd_ctrl_copy_value(struct v4l2_ctrl *ctrl, void *dst,
					 size_t size)
{
	int ret = -EINVAL;

	v4l2_ctrl_lock(ctrl);
	if ((size_t)ctrl->elems * ctrl->elem_size == size) {
		memcpy(dst, ctrl->p_cur.p, size);
		ret = 0;
	}
	v4l2_ctrl_unlock(ctrl);

	return ret;
}
EXPORT_SYMBOL_IF_KUNIT(avd_ctrl_copy_value);

/* v4l2_ctrl_find() takes the control lock itself, so look up before copying. */
int avd_ctrl_copy(struct avd_ctx *ctx, u32 id, void *dst, size_t size)
{
	struct v4l2_ctrl *ctrl = v4l2_ctrl_find(&ctx->ctrl_hdl, id);

	if (!ctrl)
		return -EINVAL;
	return avd_ctrl_copy_value(ctrl, dst, size);
}

static int avd_add_ctrls(struct avd_ctx *ctx, const struct avd_ctrls *ctrls)
{
	unsigned int i;

	for (i = 0; i < ctrls->num_ctrls; i++) {
		const struct v4l2_ctrl_config *cfg = &ctrls->ctrls[i].cfg;

		v4l2_ctrl_new_custom(&ctx->ctrl_hdl, cfg, ctx);
		if (ctx->ctrl_hdl.error)
			return ctx->ctrl_hdl.error;
	}

	return 0;
}

int avd_init_ctrls(struct avd_ctx *ctx)
{
	unsigned int i, nctrls = 0;
	int ret;

	for (i = 0; i < ARRAY_SIZE(avd_coded_fmts); i++)
		if (avd_is_capable(ctx, avd_coded_fmts[i].capability))
			nctrls += avd_coded_fmts[i].ctrls->num_ctrls;

	v4l2_ctrl_handler_init(&ctx->ctrl_hdl, nctrls);

	for (i = 0; i < ARRAY_SIZE(avd_coded_fmts); i++) {
		if (avd_is_capable(ctx, avd_coded_fmts[i].capability)) {
			ret = avd_add_ctrls(ctx, avd_coded_fmts[i].ctrls);
			if (ret)
				goto err_free_handler;
		}
	}

	ret = v4l2_ctrl_handler_setup(&ctx->ctrl_hdl);
	if (ret)
		goto err_free_handler;

	ctx->fh.ctrl_handler = &ctx->ctrl_hdl;
	return 0;

err_free_handler:
	v4l2_ctrl_handler_free(&ctx->ctrl_hdl);
	return ret;
}
