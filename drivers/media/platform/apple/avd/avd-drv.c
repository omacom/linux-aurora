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

#include <linux/of.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/poll.h>
#include <linux/iommu.h>
#include <linux/reset.h>
#include <linux/delay.h>

#include <media/videobuf2-dma-contig.h>
#include <media/videobuf2-v4l2.h>

#include "../apple-video-nr.h"
#include "avd.h"
#include "avd-inst.h"
#include "avd-regs.h"
#include "avd-apple-protocol.h"

static void calc_tile_meta(u32 w, u32 h, u32 bpb, u32 tile_dim,
			   u32 meta_hdr_bytes, u32 *tile, u32 *meta)
{
	u32 tiles_width, tiles_height, meta_tile_w, meta_tile_h, tile_bytes;
	tiles_width = DIV_ROUND_UP(w, tile_dim);
	tiles_height = DIV_ROUND_UP(h, tile_dim);
	tile_bytes = tile_dim * tile_dim * DIV_ROUND_UP(bpb, 8);
	*tile = ALIGN(tiles_width * tiles_height * tile_bytes, 16);

	meta_tile_w = roundup_pow_of_two(tiles_width);
	meta_tile_h = roundup_pow_of_two(tiles_height);

	*meta = ALIGN(meta_tile_w * meta_tile_h * meta_hdr_bytes, 16);
}

void fill_comp(struct avd_comp *comp, enum avd_image_fmt image_fmt, u32 width,
	       u32 height)
{
	u32 y_meta, y, uv_meta, uv;
	int bit_depth;

	switch (image_fmt) {
	case AVD_IMG_FMT_420_10BIT:
	case AVD_IMG_FMT_422_10BIT:
		bit_depth = 10;
		break;
	default:
		bit_depth = 8;
		break;
	}

	/* y has 32x32 tiles and 32 bytes of metadata per tile */
	calc_tile_meta(width, height, bit_depth, 32, 32, &y, &y_meta);
	/* uv has 16x16 tiles and 8 bytes of metadata per tile; 4:2:2 chroma is full height */
	calc_tile_meta(width / 2,
		       (image_fmt == AVD_IMG_FMT_422_8BIT ||
			image_fmt == AVD_IMG_FMT_422_10BIT) ? height : height / 2,
		       bit_depth * 2, 16, 8, &uv, &uv_meta);

	/* output like DCP driver expects */
	comp->offsets[0] = y;
	comp->offsets[1] = 0;
	comp->offsets[2] = y + y_meta + uv;
	comp->offsets[3] = y + y_meta;

	comp->size = y_meta + y + uv_meta + uv;
}

static void calc_ix_tile_meta(u32 w, u32 h, u32 bits, u32 tile_dim,
			      u32 meta_hdr_bytes, u32 *tile, u32 *meta)
{
	u32 tiles_width = DIV_ROUND_UP(w, tile_dim);
	u32 tiles_height = DIV_ROUND_UP(h, tile_dim);

	/* Multiply before dividing: 10-bit samples are stored dense. */
	*tile = ALIGN(tiles_width * tiles_height *
		      (tile_dim * tile_dim * bits / 8), 128);
	*meta = ALIGN(roundup_pow_of_two(tiles_width) *
		      roundup_pow_of_two(tiles_height) * meta_hdr_bytes, 128);
}

/*
 * Apple Interchange capture: the compressed reference image is the picture
 * and starts at offset 0. The hardware writes Y at 1280 bytes per 32x32 tile
 * and CbCr at 640 bytes per 16x16 pair tile for 10-bit (1024 and 512 for
 * 8-bit), so size the tiles at depth and 2 * depth bits per element. Each
 * plane's metadata directly follows its data, which is the layout a DRM
 * importer derives from the plane offsets. At 7680x4320 10-bit: Y data 0,
 * Y metadata 41472000, CbCr data 43569152, CbCr metadata 64305152, end
 * 64829440.
 */
void fill_ix_comp(struct avd_comp *comp, u32 depth, u32 width, u32 height)
{
	u32 y_meta, y, uv_meta, uv;

	calc_ix_tile_meta(width, height, depth, 32, 32, &y, &y_meta);
	calc_ix_tile_meta(DIV_ROUND_UP(width, 2), DIV_ROUND_UP(height, 2),
			  2 * depth, 16, 8, &uv, &uv_meta);

	comp->start_offset = 0;
	comp->offsets[0] = y;
	comp->offsets[1] = 0;
	comp->offsets[2] = y + y_meta + uv;
	comp->offsets[3] = y + y_meta;
	comp->size = y + y_meta + uv + uv_meta;
}

/*
 * A CAPTURE buffer is published with the timestamp of the picture decoded
 * into it when that decode starts, as vb2 copies the timestamp, and withdrawn
 * when vb2 forgets the timestamp: when the buffer loses its memory
 * (avd_buf_cleanup()) and at CAPTURE STREAMOFF. avd_find_ref() looks only at
 * published buffers, so it never reads vb2 fields that vb2 changes without
 * ref_lock.
 */
void avd_ref_publish(struct avd_ctx *ctx, struct avd_decoded_buffer *buf,
		     u64 timestamp)
{
	spin_lock(&ctx->ref_lock);
	buf->ref_ts = timestamp;
	if (!buf->published) {
		buf->published = true;
		list_add_tail(&buf->ref_node, &ctx->refs);
	}
	spin_unlock(&ctx->ref_lock);
}

static void avd_ref_withdraw_locked(struct avd_decoded_buffer *buf)
{
	if (!buf->published)
		return;
	buf->published = false;
	list_del_init(&buf->ref_node);
}

/* @buf loses its memory: withdraw it and change its generation. */
void avd_ref_forget(struct avd_ctx *ctx, struct avd_decoded_buffer *buf)
{
	spin_lock(&ctx->ref_lock);
	avd_ref_withdraw_locked(buf);
	buf->gen++;
	spin_unlock(&ctx->ref_lock);
}

/* @buf keeps its memory but holds no decoded picture any more. */
void avd_ref_withdraw(struct avd_ctx *ctx, struct avd_decoded_buffer *buf)
{
	spin_lock(&ctx->ref_lock);
	avd_ref_withdraw_locked(buf);
	spin_unlock(&ctx->ref_lock);
}

void avd_ref_withdraw_all(struct avd_ctx *ctx)
{
	struct avd_decoded_buffer *buf, *tmp;

	spin_lock(&ctx->ref_lock);
	list_for_each_entry_safe(buf, tmp, &ctx->refs, ref_node)
		avd_ref_withdraw_locked(buf);
	spin_unlock(&ctx->ref_lock);
}

/* The generation of @buf's memory, see avd_buf_cleanup(). */
u32 avd_ref_buf_gen(struct avd_ctx *ctx, struct avd_decoded_buffer *buf)
{
	u32 gen;

	spin_lock(&ctx->ref_lock);
	gen = buf->gen;
	spin_unlock(&ctx->ref_lock);

	return gen;
}

/*
 * True while the next picture must not start writing @vbuf, its destination,
 * because a frame in flight still reads it as a reference. A codec that
 * orders that reuse itself (dst_reuse_ordered) lets the picture start, but
 * only while the pins are on the memory and the layout the picture writes:
 * the buffer is still published, its compression layout is the context's,
 * and every pinning frame found the buffer's current generation. Caller
 * holds queue_mutex, which keeps the frames' owners stable.
 */
bool avd_dst_reuse_waits(struct avd_ctx *ctx, struct vb2_v4l2_buffer *vbuf)
{
	const struct avd_coded_fmt_ops *ops = ctx->coded_fmt_desc->ops;
	struct avd_decoded_buffer *buf = vb2_to_avd_decoded_buf(&vbuf->vb2_buf);
	struct avd_dev *avd = ctx->dev;
	bool pinned, same;
	unsigned int i, j;

	spin_lock(&ctx->ref_lock);
	pinned = buf->pins;
	same = pinned && ops->dst_reuse_ordered && buf->published &&
	       !memcmp(&buf->comp, &ctx->comp, sizeof(buf->comp));
	for (i = 0; same && i < AVD_MAX_FRAMES; i++) {
		const struct avd_frame *f = &avd->frames[i];

		if (f->ctx != ctx)
			continue;
		for (j = 0; j < f->num_refs; j++)
			if (f->refs[j].buf == buf && f->refs[j].gen != buf->gen)
				same = false;
	}
	spin_unlock(&ctx->ref_lock);

	return pinned && !(same && ops->dst_reuse_ordered(ctx, buf));
}

/*
 * Find the CAPTURE buffer holding the reference picture @timestamp and pin it
 * for the frame being built, which releases it when it retires.
 * avd_buf_cleanup() withdraws a buffer whose memory goes away and waits for
 * its pins, so a buffer found here keeps the memory holding its picture until
 * the frame retires. The frame resolves each timestamp once: every later
 * lookup of it returns the same buffer, or the same miss, and generation,
 * even if the buffer was withdrawn in between. Returns NULL for a missing
 * reference. @gen gets the generation of the buffer's memory.
 */
struct vb2_buffer *avd_find_ref_gen(struct avd_ctx *ctx, u64 timestamp,
				    u32 *gen)
{
	struct avd_frame *f = ctx->dev->building;
	struct avd_decoded_buffer *buf = NULL, *pub;
	unsigned int i;

	*gen = 0;
	if (WARN_ON_ONCE(!f || f->ctx != ctx))
		return NULL;

	spin_lock(&ctx->ref_lock);
	/* A frame names at most AVD_MAX_REFS reference pictures. */
	for (i = 0; i < f->num_refs; i++)
		if (f->refs[i].ts == timestamp)
			break;
	if (i < f->num_refs) {
		buf = f->refs[i].buf;
		*gen = f->refs[i].gen;
	} else if (!WARN_ON_ONCE(i == ARRAY_SIZE(f->refs))) {
		list_for_each_entry(pub, &ctx->refs, ref_node) {
			if (pub->ref_ts == timestamp) {
				buf = pub;
				break;
			}
		}
		f->refs[i].ts = timestamp;
		f->refs[i].buf = buf;
		f->refs[i].gen = buf ? buf->gen : 0;
		f->num_refs++;
		if (buf) {
			buf->pins++;
			*gen = buf->gen;
		}
	}
	spin_unlock(&ctx->ref_lock);

	return buf ? &buf->base.vb.vb2_buf : NULL;
}

struct vb2_buffer *avd_find_ref(struct avd_ctx *ctx, u64 timestamp)
{
	u32 gen;

	return avd_find_ref_gen(ctx, timestamp, &gen);
}

/* A missing reference reads the destination buffer instead. */
struct avd_decoded_buffer *
avd_get_ref_buf(struct avd_ctx *ctx, struct vb2_v4l2_buffer *dst, u64 timestamp)
{
	struct vb2_buffer *buf = avd_find_ref(ctx, timestamp);

	return vb2_to_avd_decoded_buf(buf ?: &dst->vb2_buf);
}

/* Called once @f no longer owns DMA: retired, or never handed over. */
void avd_frame_put_refs(struct avd_frame *f)
{
	struct avd_ctx *ctx = f->ctx;
	bool wake = false;
	unsigned int i;

	if (!f->num_refs)
		return;

	spin_lock(&ctx->ref_lock);
	for (i = 0; i < f->num_refs; i++)
		if (f->refs[i].buf)
			wake |= !--f->refs[i].buf->pins;
	f->num_refs = 0;
	spin_unlock(&ctx->ref_lock);
	if (wake)
		wake_up_all(&ctx->ref_wait);
}

int avd_init_job(struct avd_ctx *ctx, enum avd_codec codec, size_t segments)
{
	struct avd_job *job = &ctx->job;
	size_t i;

	job->codec = codec;
	job->num = 0;
	job->overflow = false;
	if (!job->segments || segments > job->cap) {
		struct avd_segment *buf;

		buf = kvmalloc_array(segments, sizeof(*buf), GFP_KERNEL);
		if (!buf) {
			job->max = 0;
			return -ENOMEM;
		}
		kvfree(job->segments);
		job->segments = buf;
		job->cap = segments;
	}
	for (i = 0; i < segments; i++)
		job->segments[i].num = 0;
	job->max = segments;
	return 0;
}

int avd_submit_job(struct avd_ctx *ctx)
{
	return avd_open_build_program(ctx);
}

static irqreturn_t avd_irq_handler(int irq, void *data)
{
	struct avd_dev *avd = data;
	/* An interrupt raised before a reset or power-off belongs to that instance. */
	unsigned int gen = READ_ONCE(avd->pm.irq_gen);
	irqreturn_t ret;

	mutex_lock(&avd->queue_mutex);
	ret = avd_pm_irq(avd, gen);
	mutex_unlock(&avd->queue_mutex);
	return ret;
}

/*
 * Capture buffers are found by timestamp and handed to the hardware by DMA
 * address, so nothing limits them to VB2_MAX_FRAME. A larger pool lets
 * userspace decode ahead to ride out bitrate spikes the hardware can't
 * decode in real time (e.g. 150+ Mbit/s 4K60 H.264).
 */
static int avd_m2m_queue_init(void *priv, struct vb2_queue *src_vq,
			  struct vb2_queue *dst_vq)
{
	struct avd_ctx *ctx = priv;
	int ret;

	/* TODO: what flags to give to dart */
	src_vq->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	src_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	src_vq->drv_priv = ctx;
	src_vq->ops = &avd_queue_ops;
	src_vq->mem_ops = &vb2_dma_contig_memops;

	src_vq->dma_attrs = 0 /* DMA_ATTR_NO_KERNEL_MAPPING */;
	src_vq->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	src_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	src_vq->lock = &ctx->dev->vdev_lock;
	src_vq->dev = ctx->dev->v4l2_dev.dev;
	src_vq->supports_requests = true;
	src_vq->allow_cache_hints = true;
	/* CREATE_BUFS may probe HOLD support before the first S_FMT. */
	src_vq->subsystem_flags = ctx->coded_fmt_desc->subsystem_flags;

	ret = vb2_queue_init(src_vq);
	if (ret)
		return ret;

	dst_vq->bidirectional = true;
	dst_vq->mem_ops = &vb2_dma_contig_memops;
	dst_vq->dma_attrs = 0;
	dst_vq->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	dst_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	dst_vq->drv_priv = ctx;
	dst_vq->ops = &avd_queue_ops;
	dst_vq->buf_struct_size = sizeof(struct avd_decoded_buffer);
	dst_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	dst_vq->lock = &ctx->dev->vdev_lock;
	dst_vq->dev = ctx->dev->v4l2_dev.dev;
	dst_vq->allow_cache_hints = true;
	dst_vq->max_num_buffers = max(128U, VB2_MAX_FRAME);

	return vb2_queue_init(dst_vq);
}

static int avd_open(struct file *filp)
{
	struct avd_dev *avd = video_drvdata(filp);
	struct avd_ctx *ctx;
	int ret;

	guard(mutex)(&avd->vdev_lock);
	if (!avd->ready)
		return -ENODEV;

	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;

	ctx->dev = avd;

	INIT_LIST_HEAD(&ctx->queue_node);
	ctx->next_dep = AVD_DEP_PREV_DONE;
	spin_lock_init(&ctx->ref_lock);
	init_waitqueue_head(&ctx->ref_wait);
	INIT_LIST_HEAD(&ctx->refs);

	avd_reset_coded_fmt(ctx);
	avd_reset_decoded_fmt(ctx);

	v4l2_fh_init(&ctx->fh, video_devdata(filp));

	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(avd->m2m_dev, ctx, avd_m2m_queue_init);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		goto err_free_ctx;
	}

	ret = avd_init_ctrls(ctx);
	if (ret)
		goto err_cleanup_m2m_ctx;

	avd_queue_add_ctx(ctx);
	v4l2_fh_add(&ctx->fh, filp);

	return 0;

err_cleanup_m2m_ctx:
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);

err_free_ctx:
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);
	return ret;
}

static int avd_release(struct file *filp)
{
	struct avd_ctx *ctx = file_to_ctx(filp);

	v4l2_fh_del(&ctx->fh, filp);
	/* The core holds req_queue_mutex across release and request queueing. */
	if (ctx->dev->ready)
		avd_queue_del_ctx(ctx);
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	cancel_work_sync(&ctx->submit_work);
	v4l2_fh_exit(&ctx->fh);
	v4l2_ctrl_handler_free(&ctx->ctrl_hdl);
	if (ctx->dev->ready)
		avd_buf_free(ctx->dev, &ctx->inst);
	kvfree(ctx->job.segments);
	kfree(ctx);

	return 0;
}

static __poll_t avd_poll(struct file *file, poll_table *wait)
{
	struct v4l2_fh *fh = file_to_v4l2_fh(file);
	struct video_device *vdev = fh->vdev;
	__poll_t events;

	mutex_lock(vdev->lock);
	events = v4l2_m2m_poll(file, fh->m2m_ctx, wait);
	/* Remove may have woken the queues before poll installed its waits. */
	if (!video_is_registered(vdev))
		events |= EPOLLHUP | EPOLLERR;
	mutex_unlock(vdev->lock);

	return events;
}

static const struct v4l2_file_operations avd_fops = {
	.owner = THIS_MODULE,
	.open = avd_open,
	.release = avd_release,
	.poll = avd_poll,
	.unlocked_ioctl = video_ioctl2,
	.mmap = v4l2_m2m_fop_mmap,
};

static const struct v4l2_m2m_ops avd_m2m_ops = {
	.device_run = avd_queue_run,
	.job_ready = avd_queue_ready,
	.job_abort = avd_queue_abort,
};

static int avd_request_validate(struct media_request *req)
{
	struct avd_dev *avd = container_of(req->mdev, struct avd_dev, mdev);

	lockdep_assert_held(&avd->mdev.req_queue_mutex);
	if (!avd->ready)
		return -ENODEV;

	return vb2_request_validate(req);
}

static const struct media_device_ops avd_media_ops = {
	.req_validate = avd_request_validate,
	.req_queue = v4l2_m2m_request_queue,
};

static int avd_v4l2_init(struct avd_dev *avd)
{
	int ret;

	avd->m2m_dev = v4l2_m2m_init(&avd_m2m_ops);
	if (IS_ERR(avd->m2m_dev)) {
		v4l2_err(&avd->v4l2_dev, "Failed to init mem2mem device\n");
		ret = PTR_ERR(avd->m2m_dev);
		avd->m2m_dev = NULL;
		return ret;
	}

	avd->vdev.lock = &avd->vdev_lock;
	avd->vdev.v4l2_dev = &avd->v4l2_dev;
	avd->vdev.fops = &avd_fops;
	avd->vdev.release = video_device_release_empty;
	avd->vdev.vfl_dir = VFL_DIR_M2M;
	avd->vdev.device_caps = V4L2_CAP_STREAMING | V4L2_CAP_VIDEO_M2M_MPLANE;
	avd->vdev.ioctl_ops = &avd_ioctl_ops;
	video_set_drvdata(&avd->vdev, avd);
	strscpy(avd->vdev.name, "avd", sizeof(avd->vdev.name));

	ret = video_register_device(&avd->vdev, VFL_TYPE_VIDEO, APPLE_M2M_VIDEO_NR);
	if (ret) {
		v4l2_err(&avd->v4l2_dev, "Failed to register video device\n");
		return ret;
	}

	ret = v4l2_m2m_register_media_controller(
		avd->m2m_dev, &avd->vdev, MEDIA_ENT_F_PROC_VIDEO_DECODER);
	if (ret) {
		v4l2_err(&avd->v4l2_dev,
			 "Failed to initialize V4L2 M2M media controller\n");
		goto err_unregister_vdev;
	}

	ret = media_device_register(&avd->mdev);
	if (ret) {
		v4l2_err(&avd->v4l2_dev, "Failed to register media device\n");
		goto err_unregister_mc;
	}

	return 0;

err_unregister_mc:
	v4l2_m2m_unregister_media_controller(avd->m2m_dev);

err_unregister_vdev:
	video_unregister_device(&avd->vdev);

	return ret;
}

static void avd_v4l2_release(struct v4l2_device *v4l2_dev)
{
	struct avd_dev *avd = container_of(v4l2_dev, struct avd_dev, v4l2_dev);

	if (avd->m2m_dev)
		v4l2_m2m_release(avd->m2m_dev);
	media_device_cleanup(&avd->mdev);
	v4l2_device_unregister(v4l2_dev);
	kfree(avd);
}

static void avd_put_device(void *data)
{
	struct avd_dev *avd = data;

	v4l2_device_put(&avd->v4l2_dev);
}

static const struct avd_variant avd_t8103_variant = {
	.vp_slots = {
		[AVD_CODEC_HEVC] = 2, /* no sure */
		[AVD_CODEC_H264] = 1,
		[AVD_CODEC_VP9] = 1,
	},
	.fifo_slots = 7,
	.capabilities = AVD_CAPABILITY_HEVC |
			AVD_CAPABILITY_H264 |
			AVD_CAPABILITY_VP9,
	.configure_stream = t8103_configure_stream,
	.fw_name = "apple/avd-fw-v2-t0.bin",
	.revision = 3,
	.quirks = AVD_QUIRK_LSR | AVD_QUIRK_NO_PIPE_STATE,
	.vp_slot_offset = 0x4004,
	.submit_offset = 0x4014,
	.submit_queue_max_offset = 0x4018,
	.submit_queue_status_offset = 0x402c, /* (vp slots + 1) * 4 */
};

static const struct avd_variant avd_t6000_variant = {
	.vp_slots = {
		[AVD_CODEC_HEVC] = 4,
		[AVD_CODEC_H264] = 4,
		[AVD_CODEC_VP9] = 1,
	},
	.fifo_slots = 15,
	.capabilities = AVD_CAPABILITY_HEVC |
			AVD_CAPABILITY_H264 |
			AVD_CAPABILITY_VP9,
	.configure_stream = t8112_configure_stream,
	.fw_name = "apple/avd-fw-v3-t0.bin",
	.revision = 4,
	.quirks = AVD_QUIRK_LSR | AVD_QUIRK_NO_PIPE_STATE,
	.vp_slot_offset = 0xc,
	.submit_offset = 0x30,
	.submit_queue_max_offset = 0x34,
	.submit_queue_status_offset = 0x5c,
};

static const struct avd_variant avd_t8112_variant = {
	.vp_slots = {
		[AVD_CODEC_HEVC] = 4,
		[AVD_CODEC_H264] = 4,
		[AVD_CODEC_VP9] = 1,
	},
	.fifo_slots = 15,
	.capabilities = AVD_CAPABILITY_HEVC |
			AVD_CAPABILITY_H264 |
			AVD_CAPABILITY_VP9,
	.configure_stream = t8112_configure_stream,
	.fw_name = "apple/avd-fw-v3-t1.bin",
	.revision = 4,
	.quirks = AVD_QUIRK_LSR,
	.vp_slot_offset = 0xc,
	.submit_offset = 0x30,
	.submit_queue_max_offset = 0x34,
	.submit_queue_status_offset = 0x5c,
};

static const struct avd_variant avd_t6020_variant = {
	.vp_slots = {
		[AVD_CODEC_HEVC] = 4,
		[AVD_CODEC_H264] = 4,
		[AVD_CODEC_VP9] = 1,
	},
	.fifo_slots = 15,
	.capabilities = AVD_CAPABILITY_HEVC |
			AVD_CAPABILITY_H264 |
			AVD_CAPABILITY_VP9,
	.configure_stream = t8112_configure_stream,
	.fw_name = "apple/avd-fw-v3-t1.bin",
	.revision = 4,
	.vp_slot_offset = 0xc,
	.submit_offset = 0x30,
	.submit_queue_max_offset = 0x34,
	.submit_queue_status_offset = 0x5c,
};

static const struct avd_variant avd_t8122_variant = {
	.vp_slots = {
		[AVD_CODEC_HEVC] = 4,
		[AVD_CODEC_H264] = 4,
		[AVD_CODEC_VP9] = 1,
		[AVD_CODEC_AV1] = 2,
	},
	.fifo_slots = 15,
	.configure_stream = t8122_configure_stream,
	.capabilities = AVD_CAPABILITY_HEVC |
			AVD_CAPABILITY_H264 |
			AVD_CAPABILITY_VP9 |
			AVD_CAPABILITY_AV1,
	.fw_name = "apple/avd-fw-v4-t0.bin",
	.revision = 4,
	.vp_slot_offset = 0xc,
	.submit_offset = 0x40,
	.submit_queue_max_offset = 0x44,
	.submit_queue_status_offset = 0x7c, /* v4 and newer have fixed offsets */
	.interchange = true,
};

static const struct avd_variant avd_t8140_variant = {
	.vp_slots = {
		[AVD_CODEC_HEVC] = 2,
		[AVD_CODEC_H264] = 1,
		[AVD_CODEC_VP9] = 1,
		[AVD_CODEC_AV1] = 1,
	},
	/* Tier 0 has holes between the codec-specific VP blocks. */
	.vp_slot_base = {
		[AVD_CODEC_HEVC] = 0,
		[AVD_CODEC_H264] = 4,
		[AVD_CODEC_VP9] = 8,
		[AVD_CODEC_AV1] = 9,
	},
	.fifo_slots = 7,
	.configure_stream = t8122_configure_stream,
	.capabilities = AVD_CAPABILITY_HEVC |
			AVD_CAPABILITY_H264 |
			AVD_CAPABILITY_VP9 |
			AVD_CAPABILITY_AV1,
	.fw_name = "apple/avd-fw-v5-t0.bin",
	.revision = 4,
	.vp_slot_offset = 0xc,
	.submit_offset = 0x40,
	.submit_queue_max_offset = 0x44,
	.submit_queue_status_offset = 0x7c,
	.quirks = AVD_QUIRK_HEVC_V5_HEADER,
	.interchange = true,
};

static const struct avd_variant avd_t8132_variant = {
	.vp_slots = {
		[AVD_CODEC_HEVC] = 4,
		[AVD_CODEC_H264] = 4,
		[AVD_CODEC_VP9] = 1,
		[AVD_CODEC_AV1] = 3,
	},
	.fifo_slots = 15,
	.configure_stream = t8122_configure_stream,
	.capabilities = AVD_CAPABILITY_HEVC |
			AVD_CAPABILITY_H264 |
			AVD_CAPABILITY_VP9 |
			AVD_CAPABILITY_AV1,
	/*
	 * T8132 requires the tier 1 firmware image whose tunables match its
	 * internal AVD SRAM size (tier 2 allocates larger T6040/T6041 AV1
	 * buffers that overrun T8132 SRAM and fault AFISOCNI2). Current
	 * avd-fw-v5-t1.bin builds also match the 0x1094000 SRAM aperture.
	 */
	.fw_name = "apple/avd-fw-v5-t1.bin",
	.revision = 4,
	.vp_slot_offset = 0xc,
	.submit_offset = 0x40,
	.submit_queue_max_offset = 0x44,
	.submit_queue_status_offset = 0x7c,
	.quirks = AVD_QUIRK_HEVC_V5_HEADER,
	.interchange = true,
};

/*
 * T6040 (M4 Pro): the T8132 decoder. Its first HEVC job stalled the VP when
 * it was sent the pre-v5 header (no DMA configuration words, no reserved
 * scratch slot); T6040 runs the same v5 firmware generation as T8140, so it
 * gets the v5 header. HEVC is advertised only when the loaded firmware
 * names h265 in its CODECS trailer.
 */
static const struct avd_variant avd_t6040_variant = {
	.apple = &avd_borage_hw,
	.fp_size = 0x1130d0,
	.vp_slots = {
		[AVD_CODEC_HEVC] = 4,
		[AVD_CODEC_H264] = 4,
		[AVD_CODEC_VP9] = 1,
		[AVD_CODEC_AV1] = 3,
	},
	.fifo_slots = 15,
	.configure_stream = t8122_configure_stream,
	.capabilities = AVD_CAPABILITY_HEVC |
			AVD_CAPABILITY_H264 |
			AVD_CAPABILITY_VP9 |
			AVD_CAPABILITY_AV1,
	/* HEVC only with firmware whose CODECS trailer lists h265. */
	.fw_caps_required = AVD_CAPABILITY_HEVC,
	/* v5-t2 matches T6040's SRAM aperture, which the queued transport needs. */
	.fw_name = "apple/avd-fw-v5-t2.bin",
	.fw_name_fallback = "apple/avd-fw-v5-t1.bin",
	.revision = 4,
	.vp_slot_offset = 0xc,
	.submit_offset = 0x40,
	.submit_queue_max_offset = 0x44,
	.submit_queue_status_offset = 0x7c,
	.quirks = AVD_QUIRK_HEVC_V5_HEADER,
};

static const struct avd_variant avd_t6041_variant = {
	.apple = &avd_borage_hw,
	.fp_size = 0x1130d0,
	.vp_slots = {
		[AVD_CODEC_HEVC] = 4,
		[AVD_CODEC_H264] = 4,
		[AVD_CODEC_VP9] = 1,
		[AVD_CODEC_AV1] = 3,
	},
	.fifo_slots = 15,
	.configure_stream = t8122_configure_stream,
	.capabilities = AVD_CAPABILITY_HEVC |
			AVD_CAPABILITY_H264 |
			AVD_CAPABILITY_VP9 |
			AVD_CAPABILITY_AV1,
	.fw_name = "apple/avd-fw-v5-t2.bin",
	.fw_name_fallback = "apple/avd-fw-v5-t1.bin",
	.revision = 4,
	.vp_slot_offset = 0xc,
	.submit_offset = 0x40,
	.submit_queue_max_offset = 0x44,
	.submit_queue_status_offset = 0x7c,
	.quirks = AVD_QUIRK_HEVC_V5_HEADER | AVD_QUIRK_NO_RECOVERY_RESET,
};

/*
 * M5 (Hibiscus): AppleAVD (macOS 27.2.1) starts T8142 as device type 0x1a8
 * ("H17", avd-version 4) and moves it to 0x1b0, the Hibiscus classes, when
 * the low half of ctrl+0 (AVD+0x1100000) reads 0x20; the J815 reads
 * 0x40020 there ("booting hw version"). CAvdApCommHibiscus asks for 15
 * instruction FIFOs (7 is T8140's Tansy), and avd-fw's v5 tier 2 build
 * (Hibiscus IMEM layout) reports 15 FIFOs and a 4/4/1/3 VP pool. The VP
 * bases stay at 0/4/8/9. T8140's HEVC header is kept.
 */
static const struct avd_variant avd_t8142_variant = {
	.vp_slots = {
		[AVD_CODEC_HEVC] = 4,
		[AVD_CODEC_H264] = 4,
		[AVD_CODEC_VP9] = 1,
		[AVD_CODEC_AV1] = 3,
	},
	.fifo_slots = 15,
	.configure_stream = t8122_configure_stream,
	.capabilities = AVD_CAPABILITY_HEVC |
			AVD_CAPABILITY_H264 |
			AVD_CAPABILITY_VP9 |
			AVD_CAPABILITY_AV1,
	.fw_name = "apple/avd-fw-v5-t2.bin",
	.revision = 4,
	.vp_slot_offset = 0xc,
	.submit_offset = 0x40,
	.submit_queue_max_offset = 0x44,
	.submit_queue_status_offset = 0x7c,
	.quirks = AVD_QUIRK_HEVC_V5_HEADER | AVD_QUIRK_H264_MV_128,
	.interchange = true,
};

static const struct avd_variant avd_t8152_variant = {
	.vp_slots = {
		[AVD_CODEC_HEVC] = 2,
		[AVD_CODEC_H264] = 1,
		[AVD_CODEC_VP9] = 1,
		[AVD_CODEC_AV1] = 1,
	},
	.vp_slot_base = {
		[AVD_CODEC_HEVC] = 0,
		[AVD_CODEC_H264] = 4,
		[AVD_CODEC_VP9] = 8,
		[AVD_CODEC_AV1] = 9,
	},
	.fifo_slots = 7,
	.configure_stream = t8122_configure_stream,
	.capabilities = AVD_CAPABILITY_H264 | AVD_CAPABILITY_HEVC |
			AVD_CAPABILITY_VP9 | AVD_CAPABILITY_AV1,
	.revision = 4,
	.vp_slot_offset = 0xc,
	.submit_offset = 0x40,
	.submit_queue_max_offset = 0x44,
	.submit_queue_status_offset = 0x7c,
	.quirks = AVD_QUIRK_HEVC_V5_HEADER | AVD_QUIRK_H264_MV_128 |
		  AVD_QUIRK_NO_RECOVERY_RESET | AVD_QUIRK_KOPSIA,
};

/* can also be derived from a version register */
static const struct of_device_id avd_of_match[] = {
	{ .compatible = "apple,t8152-avd", .data = &avd_t8152_variant },
	{
		.compatible = "apple,t8103-avd",
		.data = &avd_t8103_variant
	},
	{
		.compatible = "apple,t6000-avd",
		.data = &avd_t6000_variant
	},
	{
		.compatible = "apple,t8112-avd",
		.data = &avd_t8112_variant
	},
	{
		.compatible = "apple,t6020-avd",
		.data = &avd_t6020_variant
	},
	{
		.compatible = "apple,t8122-avd",
		.data = &avd_t8122_variant
	},
	{
		.compatible = "apple,t6041-max-avd",
		.data = &avd_t6041_variant
	},
	{
		.compatible = "apple,t6041-avd",
		.data = &avd_t6040_variant
	},
	{
		.compatible = "apple,t8132-avd",
		.data = &avd_t8132_variant
	},
	{
		.compatible = "apple,t8140-avd",
		.data = &avd_t8140_variant
	},
	{
		.compatible = "apple,t8142-avd",
		.data = &avd_t8142_variant
	},
	{},
};

MODULE_DEVICE_TABLE(of, avd_of_match);

static void avd_release_open_firmware(void *data)
{
	struct avd_dev *avd = data;

	release_firmware(avd->fw);
}

/*
 * Derive the decoder's DMA address mask from its wire/instruction encodings
 * and its IOMMU aperture:
 *
 * - Open backend with AVD_QUIRK_LSR (T8103, T6000, T8112): compressed-plane
 *   addresses in push_comp() hold (addr + offset) >> 7 in one u32 word
 *   (AVD_LSR_COMP_ADDR_BITS, 39 bits), narrower than instruction-stream and
 *   FIFO base addresses (addr >> 8 in one u32 word, 40 bits) and
 *   AVD_OP_CODED_DATA_ADDR (45 bits).
 * - Open backend without AVD_QUIRK_LSR: instruction-stream and FIFO addresses
 *   are 64-bit, while AVD_OP_CODED_DATA_ADDR carries 13 high bits above the
 *   32-bit low word (AVD_CODED_DATA_ADDR_BITS, 45 bits).
 * - Apple firmware backend: bounded by hw->dma_addr_bits when the protocol
 *   names a wire width, and by the attached DART's enforced input-address
 *   aperture (42 bits on T6040/T6041 dart-avd0). Refuses to guess a width if
 *   neither limit is known.
 *
 * When a translating IOMMU enforces an aperture, intersect with aperture_end
 * so the DMA mask never exceeds what the DART can translate.
 */
static u64 avd_dma_mask(const struct avd_variant *variant, bool apple_backend,
			const struct iommu_domain *domain)
{
	u64 mask;

	if (domain && domain->geometry.force_aperture &&
	    !domain->geometry.aperture_end)
		return 0;

	if (apple_backend) {
		if (variant->apple && variant->apple->dma_addr_bits) {
			if (variant->apple->dma_addr_bits > 64)
				return 0;
			mask = DMA_BIT_MASK(variant->apple->dma_addr_bits);
		} else if (domain && domain->geometry.force_aperture) {
			mask = domain->geometry.aperture_end;
		} else {
			return 0;
		}
	} else if (variant->quirks & AVD_QUIRK_LSR) {
		mask = DMA_BIT_MASK(AVD_LSR_COMP_ADDR_BITS);
	} else {
		mask = DMA_BIT_MASK(AVD_CODED_DATA_ADDR_BITS);
	}

	if (domain && domain->geometry.force_aperture)
		mask = min_t(u64, mask, domain->geometry.aperture_end);

	return mask;
}

static int avd_attach_power_domains(struct avd_dev *avd)
{
	static const char *const core_pd_names[] = { "core" };
	static const struct dev_pm_domain_attach_data core_pd_data = {
		.pd_names = core_pd_names,
		.num_pd_names = ARRAY_SIZE(core_pd_names),
		.pd_flags = PD_FLAG_DEV_LINK_ON,
	};
	static const struct dev_pm_domain_attach_data all_pd_data = {
		.pd_flags = PD_FLAG_DEV_LINK_ON,
	};
	struct device_node *np = avd->dev->of_node;
	int num_pds, perf_idx, ret;

	/*
	 * A node may list a second power domain, "perf": a PMC or PMP
	 * performance floor that raises the SoC rail while the decoder works.
	 * With more than one domain the core attaches none. Link only "core"
	 * to avd->dev's runtime PM so light streams do not hold the floor on
	 * every frame, and manage "perf" separately on demand in avd-pm.c.
	 */
	num_pds = of_count_phandle_with_args(np, "power-domains",
					     "#power-domain-cells");
	if (num_pds <= 1)
		return 0;

	perf_idx = of_property_match_string(np, "power-domain-names", "perf");
	if (perf_idx >= 0 &&
	    of_property_match_string(np, "power-domain-names", "core") >= 0) {
		ret = devm_pm_domain_attach_list(avd->dev, &core_pd_data,
						 &avd->pd_list);
		if (ret < 0)
			return dev_err_probe(avd->dev, ret,
					     "failed to attach core power domain\n");

		ret = avd_pm_attach_perf(avd, perf_idx);
		if (ret)
			return dev_err_probe(avd->dev, ret,
					     "failed to attach perf power domain\n");

		return 0;
	}

	ret = devm_pm_domain_attach_list(avd->dev, &all_pd_data, &avd->pd_list);
	if (ret < 0)
		return dev_err_probe(avd->dev, ret,
				     "failed to attach power domains\n");

	return 0;
}

static void avd_disable_device(struct avd_dev *avd)
{
	avd_pm_disable(avd);
	if (avd->pm.dma_parked)
		iommu_detach_device(avd->empty_domain, avd->dev);
	if (avd->empty_domain)
		iommu_domain_free(avd->empty_domain);
}

static int avd_probe(struct platform_device *pdev)
{
	struct avd_dev *avd;
	const struct of_device_id *match;
	u64 dma_mask;
	int ret, irq;

	avd = kzalloc_obj(*avd);
	if (!avd)
		return -ENOMEM;

	platform_set_drvdata(pdev, avd);
	avd->dev = &pdev->dev;
	avd->pdev = pdev;

	avd->v4l2_dev.release = avd_v4l2_release;
	ret = v4l2_device_register(avd->dev, &avd->v4l2_dev);
	if (ret) {
		kfree(avd);
		return ret;
	}

	avd->mdev.dev = avd->dev;
	strscpy(avd->mdev.model, "avd", sizeof(avd->mdev.model));
	media_device_init(&avd->mdev);
	avd->mdev.ops = &avd_media_ops;
	avd->v4l2_dev.mdev = &avd->mdev;

	/* Release the binding's reference after the IRQ and backend actions. */
	ret = devm_add_action_or_reset(avd->dev, avd_put_device, avd);
	if (ret)
		return ret;

	mutex_init(&avd->vdev_lock);
	avd_pm_init(avd, NULL, &avd_pm_queue_ops);
	ret = avd_queue_init(avd);
	if (ret)
		return ret;

	match = of_match_node(avd_of_match, pdev->dev.of_node);
	avd->variant = match->data;

	avd->rstc = avd->variant->quirks & AVD_QUIRK_KOPSIA ? NULL :
		devm_reset_control_get_exclusive(avd->dev, NULL);
	if (IS_ERR(avd->rstc))
		return PTR_ERR(avd->rstc);

	ret = avd_attach_power_domains(avd);
	if (ret)
		return ret;

	avd->code = devm_platform_ioremap_resource_byname(pdev, "code");
	if (IS_ERR(avd->code))
		return PTR_ERR(avd->code);
	avd->mbox = devm_platform_ioremap_resource_byname(pdev, "mbox");
	if (IS_ERR(avd->mbox))
		return PTR_ERR(avd->mbox);
	avd->ctrl = devm_platform_ioremap_resource_byname(pdev, "ctrl");
	if (IS_ERR(avd->ctrl))
		return PTR_ERR(avd->ctrl);
	ret = avd_pm_map_piodma(avd);
	if (ret)
		return ret;

	avd->domain = iommu_get_domain_for_dev(avd->dev);

	ret = devm_add_action_or_reset(avd->dev, avd_release_open_firmware, avd);
	if (ret)
		return ret;
	ret = avd_backend_select(avd);
	if (ret)
		return ret;

	dma_mask = avd_dma_mask(avd->variant, avd_backend_is_apple(avd),
				avd->domain);
	if (!dma_mask) {
		dev_err(avd->dev, "No DMA address width for decoder\n");
		return -EINVAL;
	}
	ret = dma_set_mask_and_coherent(avd->dev, dma_mask);
	if (ret) {
		dev_err(avd->dev, "Failed to set DMA mask %#llx: %d\n",
			dma_mask, ret);
		return ret;
	}

	/* Kopsia has no described completion interrupt; its backend polls. */
	if (!(avd->variant->quirks & AVD_QUIRK_KOPSIA)) {
		irq = platform_get_irq(pdev, 1);
		if (irq < 0)
			return irq;
		avd->pm.irq = irq;
		ret = devm_request_threaded_irq(&pdev->dev, irq, NULL,
				avd_irq_handler, IRQF_ONESHOT | IRQF_NO_AUTOEN,
				dev_name(&pdev->dev), avd);
		if (ret) {
			dev_err(avd->dev, "Could not request IRQ 1");
			return ret;
		}
	}

	/*
	 * The domain links were added active, but the decoder starts
	 * suspended: settle that before enabling runtime PM, so the attached
	 * domains are not held until the first decode has come and gone.
	 */
	if (avd->pd_list) {
		ret = pm_runtime_set_suspended(avd->dev);
		if (ret)
			return ret;
	}
	if (avd->domain) {
		avd->empty_domain = iommu_paging_domain_alloc(avd->dev);
		if (IS_ERR(avd->empty_domain)) {
			avd->empty_domain = NULL;
			dev_warn(avd->dev, "cannot alloc new empty domain");
		}
	}
	avd_pm_enable(avd);

	/*
	 * Boot the firmware once now: the transport and the codec list depend
	 * on what the loaded image reports, and clients enumerate formats and
	 * size their contexts before the first decode would power it up.
	 */
	ret = pm_runtime_resume_and_get(avd->dev);
	if (ret < 0) {
		if (avd->variant->quirks & AVD_QUIRK_KOPSIA) {
			dev_err_probe(avd->dev, ret, "Kopsia probe boot failed\n");
			goto err_disable_runtime_pm;
		}
		dev_warn(avd->dev, "firmware probe boot failed: %d\n", ret);
	} else {
		pm_runtime_put_autosuspend(avd->dev);
	}

	ret = avd_v4l2_init(avd);
	if (ret)
		goto err_disable_runtime_pm;

	scoped_guard(mutex, &avd->mdev.req_queue_mutex) {
		guard(mutex)(&avd->vdev_lock);
		avd->ready = true;
	}
	device_enable_async_suspend(avd->dev);
	return 0;

err_disable_runtime_pm:
	avd_queue_cleanup(avd);
	avd_disable_device(avd);
	return ret;
}

static void avd_remove(struct platform_device *pdev)
{
	struct avd_dev *avd = platform_get_drvdata(pdev);
	struct avd_ctx *ctx, *next;
	int ret;

	/* Same lock order as STREAMOFF. Keep curr_ctx stable during suspend. */
	guard(mutex)(&avd->mdev.req_queue_mutex);
	guard(mutex)(&avd->vdev_lock);
	avd->ready = false;
	video_unregister_device(&avd->vdev);
	media_device_unregister(&avd->mdev);
	v4l2_m2m_unregister_media_controller(avd->m2m_dev);

	v4l2_m2m_suspend(avd->m2m_dev);
	ret = avd->pm.queue->drain(avd);
	if (ret)
		dev_warn(avd->dev, "queue drain failed, resetting before teardown: %d\n", ret);
	avd_queue_cleanup(avd);

	/*
	 * Keep the queues and their poll waitqueues until file release. Stop
	 * streaming and release their buffers while DMA and PM still work.
	 * Open and close cannot change the context list under these locks.
	 */
	list_for_each_entry_safe(ctx, next, &avd->contexts, queue_node) {
		struct v4l2_m2m_ctx *m2m_ctx = ctx->fh.m2m_ctx;
		struct vb2_queue *src = v4l2_m2m_get_src_vq(m2m_ctx);
		struct vb2_queue *dst = v4l2_m2m_get_dst_vq(m2m_ctx);

		vb2_queue_error(src);
		vb2_queue_error(dst);
		avd_queue_del_ctx(ctx);
		cancel_work_sync(&ctx->submit_work);
		vb2_queue_release(dst);
		vb2_queue_release(src);
		avd_buf_free(avd, &ctx->inst);
	}

	avd_disable_device(avd);
}

static struct platform_driver avd_driver = {
	.probe = avd_probe,
	.remove = avd_remove,
	.driver = {
		.name = "avd",
		.of_match_table = avd_of_match,
		.pm = &avd_pm_ops,
	},
};
module_platform_driver(avd_driver);
#if IS_REACHABLE(CONFIG_VIDEO_APPLE_AVD_KUNIT_TEST)
#include "avd-variant-test.c"
#endif

MODULE_LICENSE("GPL v2");
MODULE_DESCRIPTION("Apple avd v4l2 sl m2m");
MODULE_FIRMWARE("apple/avd-fw-v2-t0.bin");
MODULE_FIRMWARE("apple/avd-fw-v3-t0.bin");
MODULE_FIRMWARE("apple/avd-fw-v3-t1.bin");
MODULE_FIRMWARE("apple/avd-fw-v4-t0.bin");
MODULE_FIRMWARE("apple/avd-fw-v5-t0.bin");
MODULE_FIRMWARE("apple/avd-fw-v5-t1.bin");
MODULE_FIRMWARE("apple/avd-fw-v5-t2.bin");
