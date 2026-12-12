// SPDX-License-Identifier: GPL-2.0-only
/* Copyright 2023 Eileen Yoon <eyn@gmx.com> */

#include <linux/limits.h>
#include <linux/math.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/soc/apple/capture-privacy.h>
#include <linux/soc/apple/display.h>
#include <linux/string.h>
#include <linux/sysfs.h>
#include <linux/unaligned.h>

#include <media/media-device.h>
#include <media/v4l2-common.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-event.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mc.h>
#include <media/videobuf2-dma-sg.h>

#include "isp-ane.h"
#include "isp-cam.h"
#include "isp-cmd.h"
#include "isp-iommu.h"
#include "isp-ipc.h"
#include "isp-fw.h"
#include "isp-v4l2.h"

#define ISP_MIN_FRAMES 2
#define ISP_MAX_PLANES 4
#define ISP_BUFFER_TIMEOUT msecs_to_jiffies(1500)
#define ISP_STRIDE_ALIGNMENT 64

static void isp_vb2_set_min_buffers(struct apple_isp *isp);

/* Capture rates offered to userspace, in frames per second */
static const unsigned int isp_frame_rates[] = { 30, 25, 24, 20, 15 };

static unsigned int isp_num_rates(unsigned int extra)
{
	return ARRAY_SIZE(isp_frame_rates) + !!extra;
}

static unsigned int isp_rate_at(unsigned int extra, unsigned int index)
{
	if (index < ARRAY_SIZE(isp_frame_rates))
		return isp_frame_rates[index];
	return extra;
}

struct isp_buflist_buffer {
	u64 iovas[ISP_MAX_PLANES];
	u32 flags[ISP_MAX_PLANES];
	u32 num_planes;
	u32 pool_type;
	u64 tag;
} __packed;
static_assert(sizeof(struct isp_buflist_buffer) == ISP_BUFLIST_DESC_SIZE);

struct isp_buflist {
	u64 type;
	u64 num_buffers;
	struct isp_buflist_buffer buffers[];
} __packed;
static_assert(sizeof(struct isp_buflist) == ISP_BUFLIST_HDR_SIZE);
/* the firmware reads at least ISP_IPC_BUFEXC_STAT_SIZE bytes of a batch */
static_assert(ISP_CMD_AREA_SIZE(0) >= ISP_IPC_BUFEXC_STAT_SIZE);

/*
 * Buffer list tag of capture metadata buffers. The pool itself is set up
 * as CISP_POOL_TYPE_META_CAPTURE; why the tags differ is not known.
 */
#define ISP_BUFLIST_POOL_CAPTURE_META 2

static bool isp_p010_buffer_matches(const struct isp_format *fmt,
				    const struct isp_buffer *buf,
				    const struct isp_buflist_buffer *desc)
{
	u64 y = buf->surfs[0].iova;
	u64 uv = y + fmt->plane_size[0];
	bool full = desc->iovas[0] == y && desc->iovas[1] == uv;
	bool low = desc->iovas[0] == (u32)y && desc->iovas[1] == (u32)uv;

	/* Accept the submitted pair or the zero-extended pair observed on H17. */
	return desc->num_planes == 2 &&
	       desc->pool_type == CISP_POOL_TYPE_RENDERED_SCL1 && (full || low) &&
	       !desc->iovas[2] && !desc->iovas[3] && desc->tag == buf->tag;
}

/*
 * A metadata buffer starts with a table of section offsets. On H17 firmware
 * the fourth section opens with the frame's exposure: the integration time in
 * microseconds (le32 at 0) and the total sensor gain in 1/256 steps, 256 for
 * unity (le16 at 6). Observed on T6040 and T8140 with AE converging under a
 * fixed scene and with the frame rate capping the integration time, and the
 * same on the T8122 and T6030 running 27.2 firmware.
 */
#define ISP_META_SECTIONS		0x10
#define ISP_META_SECTION_EXPOSURE	3
#define ISP_META_EXPOSURE_TIME		0x0
#define ISP_META_EXPOSURE_GAIN		0x6
#define ISP_META_EXPOSURE_SIZE		0x8

static void isp_meta_read_exposure(struct apple_isp *isp,
				   const struct isp_surf *meta)
{
	const u8 *virt = meta->virt;
	u32 offset, time;
	u16 gain;

	if (!isp->hw->meta_exposure || !virt ||
	    meta->size < ISP_META_SECTIONS + 4 * (ISP_META_SECTION_EXPOSURE + 1))
		return;

	offset = get_unaligned_le32(virt + ISP_META_SECTIONS +
				    4 * ISP_META_SECTION_EXPOSURE);
	if (offset < ISP_META_SECTIONS || offset > meta->size ||
	    meta->size - offset < ISP_META_EXPOSURE_SIZE)
		return;

	time = get_unaligned_le32(virt + offset + ISP_META_EXPOSURE_TIME);
	gain = get_unaligned_le16(virt + offset + ISP_META_EXPOSURE_GAIN);
	/* An unwritten section or one this layout does not describe */
	if (!time || !gain)
		return;

	WRITE_ONCE(isp->frame_exposure_us, time);
	WRITE_ONCE(isp->frame_gain, gain);
}

void ipc_bt_complete(struct apple_isp *isp)
{
	struct isp_buffer *buf, *tmp;
	unsigned long flags, i;

	/* The firmware has received its ACK before userspace can reuse a lease. */
	spin_lock_irqsave(&isp->buf_lock, flags);
	for_each_set_bit(i, &isp->meta_returned, ISP_MAX_BUFFERS)
		isp->meta_surfs[i]->submitted = false;
	isp->meta_returned = 0;
	list_for_each_entry_safe(buf, tmp, &isp->bufs_returned, link) {
		list_del(&buf->link);
		vb2_buffer_done(&buf->vb.vb2_buf, buf->return_state);
	}
	spin_unlock_irqrestore(&isp->buf_lock, flags);
}

/* Only identities currently owned by the firmware may be returned. */
static struct isp_surf *isp_returned_surface(struct apple_isp *isp,
					     const struct isp_buflist_buffer *desc,
					     struct isp_buffer **rendered)
{
	u32 iova = desc->iovas[0];
	struct isp_buffer *buf;

	*rendered = NULL;
	if (desc->pool_type == CISP_POOL_TYPE_META) {
		for (int i = 0; i < ARRAY_SIZE(isp->meta_surfs); i++) {
			struct isp_surf *meta = isp->meta_surfs[i];

			if (meta && meta->submitted && (u32)meta->iova == iova)
				return meta;
		}
	} else if (desc->pool_type == ISP_BUFLIST_POOL_CAPTURE_META &&
		   isp_num_capmeta(isp)) {
		for (int i = 0; i < isp_num_capmeta(isp); i++) {
			struct isp_surf *meta = isp->capmeta_surfs[i];

			if (meta && meta->submitted && (u32)meta->iova == iova)
				return meta;
		}
	} else {
		/* Preserve the existing returned-tag and low-address ABI. */
		list_for_each_entry(buf, &isp->bufs_submitted, link) {
			if (isp_is_p010(isp) ?
			    isp_p010_buffer_matches(isp_get_stream_format(isp), buf, desc) :
			    (u32)buf->surfs[0].iova == iova) {
				*rendered = buf;
				return &buf->surfs[0];
			}
		}
	}

	return NULL;
}

int ipc_bt_handle(struct apple_isp *isp, struct isp_channel *chan)
{
	struct isp_message *req = &chan->req, *rsp = &chan->rsp;
	struct isp_surf *surfaces[ISP_MAX_BUFFERS * 2 + ISP_CAPMETA_BUFFERS];
	struct isp_buffer *rendered[ARRAY_SIZE(surfaces)];
	struct isp_buflist_buffer *buffers;
	struct isp_buflist *bl;
	u64 count;
	int err = 0;

	if (READ_ONCE(isp->ipc_error))
		return READ_ONCE(isp->ipc_error);

	if (!isp->bt_surf || req->arg1 < sizeof(*bl) ||
	    req->arg1 > isp->bt_surf->size) {
		dev_err_ratelimited(isp->dev, "%s: Bad length 0x%llx\n",
				    chan->name, req->arg1);
		return -EIO;
	}

	bl = apple_isp_translate(isp, isp->bt_surf, isp_fw_iova(isp, req->arg0),
				 req->arg1);
	if (!bl)
		return -EIO;

	count = READ_ONCE(bl->num_buffers);
	if (count > (req->arg1 - sizeof(*bl)) / sizeof(*buffers) ||
	    count > ARRAY_SIZE(surfaces)) {
		dev_err_ratelimited(isp->dev, "%s: Bad count 0x%llx\n",
				    chan->name, count);
		return -EIO;
	}

	/* Validate and consume the same snapshot of firmware-writable records. */
	buffers = kmemdup(bl->buffers, array_size(count, sizeof(*buffers)), GFP_KERNEL);
	if (!buffers)
		return -ENOMEM;

	spin_lock(&isp->buf_lock);
	if (READ_ONCE(isp->ipc_error)) {
		err = READ_ONCE(isp->ipc_error);
		goto unlock;
	}
	for (u64 i = 0; i < count; i++) {
		surfaces[i] = isp_returned_surface(isp, &buffers[i], &rendered[i]);
		if (!surfaces[i]) {
			err = -EIO;
			goto unlock;
		}
		for (u64 j = 0; j < i; j++) {
			if (surfaces[i] == surfaces[j]) {
				err = -EIO;
				goto unlock;
			}
		}
	}

	/* No completion or ownership change until the whole list is valid. */
	for (u64 i = 0; i < count; i++) {
		struct isp_buffer *buf = rendered[i];

		if (buf) {
			enum vb2_buffer_state state = VB2_BUF_STATE_ERROR;

			if (test_bit(ISP_STATE_SLEEPING, &isp->state)) {
				list_move_tail(&buf->link, &isp->bufs_pending);
				continue;
			}

			buf->vb.vb2_buf.timestamp = ktime_get_ns();
			buf->vb.sequence = isp->sequence++;
			buf->vb.field = V4L2_FIELD_NONE;
			if (req->arg2 == ISP_IPC_BUFEXC_FLAG_RENDER)
				state = VB2_BUF_STATE_DONE;
			if (isp_is_p010(isp)) {
				buf->return_state = state;
				list_move_tail(&buf->link, &isp->bufs_returned);
			} else {
				list_del(&buf->link);
				vb2_buffer_done(&buf->vb.vb2_buf, state);
			}
		} else {
			if (buffers[i].pool_type == CISP_POOL_TYPE_META) {
				isp_meta_read_exposure(isp, surfaces[i]);
				if (isp_is_p010(isp)) {
					for (int j = 0; j < isp_num_meta(isp); j++)
						if (surfaces[i] == isp->meta_surfs[j])
							__set_bit(j, &isp->meta_returned);
					continue;
				}
			}
			surfaces[i]->submitted = false;
		}
	}
unlock:
	spin_unlock(&isp->buf_lock);
	kfree(buffers);
	if (err) {
		dev_err_ratelimited(isp->dev, "%s: invalid buffer return\n", chan->name);
		return err;
	}

	rsp->arg0 = req->arg0 | ISP_IPC_FLAG_ACK;
	rsp->arg1 = 0x0;
	rsp->arg2 = ISP_IPC_BUFEXC_FLAG_ACK;

	return 0;
}

/*
 * With a capture metadata pool, the firmware takes the metadata buffers
 * before CH_START and the capture metadata and capture buffers after it,
 * so the batch before the start (@pre_start) has only the former.
 */
static int isp_submit_buffers(struct apple_isp *isp, bool pre_start)
{
	struct isp_format *fmt = isp_get_stream_format(isp);
	struct isp_channel *chan = isp->chan_bh;
	struct isp_message *req = &chan->req;
	struct isp_buffer *buf;
	unsigned int num_rendered = 0, num_buffers = 0;
	unsigned long flags;
	size_t offset;
	int err;

	struct isp_buflist *bl = isp->cmd_virt;
	struct isp_buflist_buffer *bufd = &bl->buffers[0];

	/* Before the command area is overwritten */
	err = isp_ipc_resync(isp);
	if (err)
		return err;
	if (READ_ONCE(isp->ipc_error))
		return READ_ONCE(isp->ipc_error);

	/* Clear what earlier commands and batches left in the reserved fields. */
	memset(bl, 0, ISP_CMD_AREA_SIZE(isp_num_capmeta(isp)));
	bl->type = 1;

	spin_lock_irqsave(&isp->buf_lock, flags);
	for (int i = 0; i < isp_num_meta(isp); i++) {
		struct isp_surf *meta = isp->meta_surfs[i];

		if (meta->submitted)
			continue;

		/* printk("Submit: 0x%llx .. 0x%llx (meta)\n", meta->iova,
		       meta->iova + meta->size); */

		bufd->num_planes = 1;
		bufd->pool_type = 0;
		bufd->iovas[0] = meta->iova;
		bufd->flags[0] = 0x40000000;
		bufd++;
		num_buffers++;

		meta->submitted = true;
	}

	if (isp_num_capmeta(isp) && pre_start)
		goto send;

	for (int i = 0; i < isp_num_capmeta(isp); i++) {
		struct isp_surf *meta = isp->capmeta_surfs[i];

		if (meta->submitted)
			continue;

		bufd->num_planes = 1;
		bufd->pool_type = ISP_BUFLIST_POOL_CAPTURE_META;
		bufd->iovas[0] = meta->iova;
		bufd->flags[0] = 0x40000000;
		bufd++;
		num_buffers++;

		meta->submitted = true;
	}

	/* One rendered pool per batch; the rest stays pending for the next. */
	while (num_rendered < isp_num_rendered(isp) &&
	       (buf = list_first_entry_or_null(&isp->bufs_pending,
					       struct isp_buffer, link))) {
		if (isp_is_p010(isp)) {
			buf->tag = ++isp->buffer_tag;
			bufd->tag = buf->tag;
		}
		bufd->num_planes = fmt->num_planes;
		bufd->pool_type = isp->hw->scl1 ? CISP_POOL_TYPE_RENDERED_SCL1 :
						  CISP_POOL_TYPE_RENDERED;
		offset = 0;
		for (int j = 0; j < fmt->num_planes; j++) {
			bufd->iovas[j] = buf->surfs[0].iova + offset;
			bufd->flags[j] = 0x40000000;
			offset += fmt->plane_size[j];
		}

		/* printk("Submit: 0x%llx .. 0x%llx (render)\n",
		       buf->surfs[0].iova,
		       buf->surfs[0].iova + buf->surfs[0].size); */
		bufd++;
		num_buffers++;
		num_rendered++;

		/*
		 * Queue the buffer as submitted and release the lock for now.
		 * We need to do this before actually submitting to avoid a
		 * race with the buffer return codepath.
		 */
		list_move_tail(&buf->link, &isp->bufs_submitted);
	}

send:
	spin_unlock_irqrestore(&isp->buf_lock, flags);

	bl->num_buffers = num_buffers;

	req->arg0 = isp->cmd_iova;
	req->arg1 = max_t(u64, ISP_IPC_BUFEXC_STAT_SIZE,
			  ((uintptr_t)bufd - (uintptr_t)bl));
	req->arg2 = ISP_IPC_BUFEXC_FLAG_COMMAND;

	err = ipc_chan_send(isp, chan, ISP_BUFFER_TIMEOUT);
	/*
	 * The host lists and submitted flags are the ownership record. Once
	 * published, the batch may be consumed even if its ACK never arrives.
	 * Keep all outstanding buffers until return or coprocessor shutdown;
	 * never recover their identity from the firmware-writable batch.
	 */
	if (err)
		dev_err(isp->dev, "%s: failed to send buffers: %d\n",
			chan->name, err);

	return err;
}

/*
 * Videobuf2 section
 */
static int isp_vb2_queue_setup(struct vb2_queue *vq, unsigned int *nbuffers,
			       unsigned int *num_planes, unsigned int sizes[],
			       struct device *alloc_devs[])
{
	struct apple_isp *isp = vb2_get_drv_priv(vq);
	struct isp_format *fmt = isp_get_queue_format(isp, vq);
	unsigned int q_num_bufs = vb2_get_num_buffers(vq);
	unsigned int max_bufs = isp_is_desk_queue(isp, vq) ?
				ISP_MAX_BUFFERS : isp_num_rendered(isp);

	/* This is not strictly neccessary but makes it easy to enforce that
	 * at most 16 buffers are submitted at once. ISP on t6001 (FW 12.3)
	 * times out if more buffers are submitted than set in the buffer pool
	 * config before streaming is started.
	 *
	 * REQBUFS frees the old buffers first, CREATE_BUFS adds to them, so
	 * count the buffers the queue already has.
	 */
	if (q_num_bufs >= max_bufs)
		return -ENOBUFS;
	*nbuffers = min_t(unsigned int, *nbuffers, max_bufs - q_num_bufs);

	if (*num_planes) {
		if (*num_planes != 1 || sizes[0] < fmt->total_size)
			return -EINVAL;

		return 0;
	}

	*num_planes = 1;
	sizes[0] = fmt->total_size;

	return 0;
}

static void __isp_vb2_buf_cleanup(struct vb2_buffer *vb, unsigned int i)
{
	struct apple_isp *isp = vb2_get_drv_priv(vb->vb2_queue);
	struct isp_buffer *buf =
		container_of(vb, struct isp_buffer, vb.vb2_buf);

	while (i--)
		apple_isp_iommu_unmap_sgt(isp, &buf->surfs[i]);
}

static void isp_vb2_buf_cleanup(struct vb2_buffer *vb)
{
	__isp_vb2_buf_cleanup(vb, vb->num_planes);
}

static int isp_vb2_buf_init(struct vb2_buffer *vb)
{
	struct apple_isp *isp = vb2_get_drv_priv(vb->vb2_queue);
	struct isp_buffer *buf =
		container_of(vb, struct isp_buffer, vb.vb2_buf);
	unsigned int i;
	int err;

	for (i = 0; i < vb->num_planes; i++) {
		struct sg_table *sgt = vb2_dma_sg_plane_desc(vb, i);
		err = apple_isp_iommu_map_sgt(isp, &buf->surfs[i], sgt,
					      vb2_plane_size(vb, i));
		if (err)
			goto cleanup;
	}

	return 0;

cleanup:
	__isp_vb2_buf_cleanup(vb, i);
	return err;
}

static int isp_vb2_buf_prepare(struct vb2_buffer *vb)
{
	struct apple_isp *isp = vb2_get_drv_priv(vb->vb2_queue);
	struct isp_format *fmt = isp_get_queue_format(isp, vb->vb2_queue);

	if (vb2_plane_size(vb, 0) < fmt->total_size)
		return -EINVAL;

	vb2_set_plane_payload(vb, 0, fmt->total_size);

	return 0;
}

static void isp_vb2_release_buffers(struct apple_isp *isp,
				    enum vb2_buffer_state state)
{
	struct isp_buffer *buf;
	unsigned long flags;

	spin_lock_irqsave(&isp->buf_lock, flags);
	list_for_each_entry(buf, &isp->bufs_submitted, link)
		vb2_buffer_done(&buf->vb.vb2_buf, state);
	INIT_LIST_HEAD(&isp->bufs_submitted);
	list_for_each_entry(buf, &isp->bufs_pending, link)
		vb2_buffer_done(&buf->vb.vb2_buf, state);
	INIT_LIST_HEAD(&isp->bufs_pending);
	spin_unlock_irqrestore(&isp->buf_lock, flags);
}

/* Serialize error notification with the startup state transition. */
void apple_isp_video_error(struct apple_isp *isp)
{
	unsigned long flags;

	spin_lock_irqsave(&isp->buf_lock, flags);
	if (READ_ONCE(isp->ipc_error) && test_bit(ISP_STATE_STREAMING, &isp->state))
		vb2_queue_error(isp->active_vbq ?: &isp->vbq);
	spin_unlock_irqrestore(&isp->buf_lock, flags);
}

static void isp_vb2_buf_queue(struct vb2_buffer *vb)
{
	struct apple_isp *isp = vb2_get_drv_priv(vb->vb2_queue);
	struct isp_buffer *buf =
		container_of(vb, struct isp_buffer, vb.vb2_buf);
	unsigned long flags;
	bool empty;

	spin_lock_irqsave(&isp->buf_lock, flags);
	empty = list_empty(&isp->bufs_pending) &&
		list_empty(&isp->bufs_submitted);
	list_add_tail(&buf->link, &isp->bufs_pending);
	spin_unlock_irqrestore(&isp->buf_lock, flags);

	/* Restart an empty IMX958 queue when its last returned lease is queued. */
	if (test_bit(ISP_STATE_STREAMING, &isp->state) &&
	    (!isp->active_vbq || isp->active_vbq == vb->vb2_queue) &&
	    (isp_supports_p010(isp) || !empty)) {
		if (isp_submit_buffers(isp, false)) {
			/*
			 * After a timeout the leases stay owned until the
			 * stream stops. Only firmware that did not answer at
			 * all is stopped here, before its leases are released.
			 */
			if (isp->ipc_failed) {
				apple_isp_firmware_halt(isp);
				isp_vb2_release_buffers(isp,
							VB2_BUF_STATE_ERROR);
			}
			vb2_queue_error(vb->vb2_queue);
		}
	}
}

static void apple_isp_capture_notify(struct apple_isp *isp)
{
	sysfs_notify(&isp->dev->kobj, NULL, "capture_active");
	if (!isp->capture_indicator_required)
		return;
	if (video_is_registered(&isp->vdev))
		sysfs_notify(&isp->vdev.dev.kobj, NULL, "capture_privacy_indicator");
	if (video_is_registered(&isp->desk_vdev))
		sysfs_notify(&isp->desk_vdev.dev.kobj, NULL, "capture_privacy_indicator");
}

static int apple_isp_start_streaming(struct apple_isp *isp)
{
	unsigned long flags;
	int err;

	err = apple_isp_start_camera(isp);
	if (err) {
		dev_err(isp->dev, "failed to start camera: %d\n", err);
		isp_ane_stream_failed(isp);
		return err;
	}

	/*
	 * The channel's pools are configured again for every stream after
	 * either a fresh boot or a successful resident stop. Metadata buffers still marked
	 * as submitted to the previous pools would never reach the new ones.
	 */
	spin_lock_irqsave(&isp->buf_lock, flags);
	for (int i = 0; i < ARRAY_SIZE(isp->meta_surfs); i++)
		isp->meta_surfs[i]->submitted = false;
	for (int i = 0; i < isp_num_capmeta(isp); i++)
		isp->capmeta_surfs[i]->submitted = false;
	spin_unlock_irqrestore(&isp->buf_lock, flags);

	err = isp_submit_buffers(isp, true);
	if (err) {
		dev_err(isp->dev, "failed to send initial batch: %d\n", err);
		goto stop_camera;
	}

	err = apple_isp_start_capture(isp);
	if (err) {
		dev_err(isp->dev, "failed to start capture: %d\n", err);
		isp_ane_stream_failed(isp);
		goto stop_camera;
	}

	if (isp_num_capmeta(isp)) {
		err = isp_submit_buffers(isp, false);
		if (err) {
			dev_err(isp->dev, "failed to send the capture batch: %d\n",
				err);
			apple_isp_stop_capture(isp);
			goto stop_camera;
		}
	}

	/* Pair with the receive thread's error notification under buf_lock. */
	spin_lock_irqsave(&isp->buf_lock, flags);
	err = READ_ONCE(isp->ipc_error);
	if (!err)
		set_bit(ISP_STATE_STREAMING, &isp->state);
	spin_unlock_irqrestore(&isp->buf_lock, flags);
	if (err) {
		isp_ane_stream_failed(isp);
		apple_isp_stop_capture(isp);
		goto stop_camera;
	}

	isp_ane_stream_started(isp);
	apple_isp_capture_notify(isp);
	return 0;

stop_camera:
	apple_isp_stop_camera(isp);
	return err;
}

static void apple_isp_stop_streaming(struct apple_isp *isp)
{
	/* Not running if restarting it after system sleep failed. */
	if (!test_and_clear_bit(ISP_STATE_STREAMING, &isp->state))
		return;

	apple_isp_stop_capture(isp);
	apple_isp_stop_camera(isp);
	apple_isp_capture_notify(isp);
}

static int isp_vb2_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct apple_isp *isp = vb2_get_drv_priv(q);
	unsigned long flags;
	int err;

	if (isp->active_vbq && isp->active_vbq != q)
		return -EBUSY;

	spin_lock_irqsave(&isp->buf_lock, flags);
	isp->active_vbq = q;
	spin_unlock_irqrestore(&isp->buf_lock, flags);
	isp->sequence = 0;

	/* The exposure controls are applied when the stream starts. */
	v4l2_ctrl_grab(isp->exposure_priority, true);
	v4l2_ctrl_grab(isp->power_line_frequency, true);
	v4l2_ctrl_grab(isp->face_detect, true);

	err = apple_isp_start_streaming(isp);
	if (err) {
		spin_lock_irqsave(&isp->buf_lock, flags);
		isp->active_vbq = NULL;
		spin_unlock_irqrestore(&isp->buf_lock, flags);
		v4l2_ctrl_grab(isp->exposure_priority, false);
		v4l2_ctrl_grab(isp->power_line_frequency, false);
		v4l2_ctrl_grab(isp->face_detect, false);
		isp_vb2_release_buffers(isp, VB2_BUF_STATE_QUEUED);
	}

	return err;
}

static void isp_vb2_stop_streaming(struct vb2_queue *q)
{
	struct apple_isp *isp = vb2_get_drv_priv(q);
	unsigned long flags;

	if (isp->active_vbq && isp->active_vbq != q)
		return;

	/* A restart still due from a sleep has nothing left to restart. */
	clear_bit(ISP_STATE_SLEEPING, &isp->state);
	apple_isp_stop_streaming(isp);
	isp_vb2_release_buffers(isp, VB2_BUF_STATE_ERROR);
	spin_lock_irqsave(&isp->buf_lock, flags);
	isp->active_vbq = NULL;
	spin_unlock_irqrestore(&isp->buf_lock, flags);
	v4l2_ctrl_grab(isp->exposure_priority, false);
	v4l2_ctrl_grab(isp->power_line_frequency, false);
	v4l2_ctrl_grab(isp->face_detect, false);
}

int apple_isp_video_suspend(struct apple_isp *isp)
{
	unsigned long flags;

	mutex_lock(&isp->video_lock);

	/* Keep outstanding identities until their return or the stop boundary. */
	if (test_bit(ISP_STATE_STREAMING, &isp->state)) {
		spin_lock_irqsave(&isp->buf_lock, flags);
		set_bit(ISP_STATE_SLEEPING, &isp->state);
		spin_unlock_irqrestore(&isp->buf_lock, flags);

		apple_isp_stop_streaming(isp);

		/* Unreturned buffers can be resubmitted only after camera stop. */
		spin_lock_irqsave(&isp->buf_lock, flags);
		list_splice_init(&isp->bufs_submitted, &isp->bufs_pending);
		spin_unlock_irqrestore(&isp->buf_lock, flags);
	}

	mutex_unlock(&isp->video_lock);

	return 0;
}

int apple_isp_video_resume(struct apple_isp *isp)
{
	int err;

	mutex_lock(&isp->video_lock);

	if (test_and_clear_bit(ISP_STATE_SLEEPING, &isp->state)) {
		err = apple_isp_start_streaming(isp);
		if (err) {
			dev_err(isp->dev,
				"failed to restart streaming after resume: %d\n",
				err);
			isp_vb2_release_buffers(isp, VB2_BUF_STATE_ERROR);
			vb2_queue_error(isp->active_vbq ?: &isp->vbq);
		}
	}

	mutex_unlock(&isp->video_lock);

	return 0;
}

static const struct vb2_ops isp_vb2_ops = {
	.queue_setup = isp_vb2_queue_setup,
	.buf_init = isp_vb2_buf_init,
	.buf_cleanup = isp_vb2_buf_cleanup,
	.buf_prepare = isp_vb2_buf_prepare,
	.buf_queue = isp_vb2_buf_queue,
	.start_streaming = isp_vb2_start_streaming,
	.stop_streaming = isp_vb2_stop_streaming,
};

static int isp_set_preset(struct apple_isp *isp, struct isp_format *fmt,
			  struct isp_preset *preset, u32 pixelformat)
{
	unsigned int bytes_per_sample;
	int i;
	size_t total_size;

	fmt->preset = preset;

	/* P010 has MSB-aligned 10-bit samples in little-endian 16-bit words. */
	fmt->pixelformat = pixelformat == V4L2_PIX_FMT_P010 &&
			   isp_supports_p010(isp) && preset->p010 ?
			   V4L2_PIX_FMT_P010 : V4L2_PIX_FMT_NV12;
	bytes_per_sample = fmt->pixelformat == V4L2_PIX_FMT_P010 ? 2 : 1;
	fmt->num_planes = 2;
	fmt->strides[0] = ALIGN(preset->output_dim.x * bytes_per_sample,
				ISP_STRIDE_ALIGNMENT);
	fmt->strides[1] = fmt->strides[0];
	fmt->plane_size[0] = fmt->strides[0] * preset->output_dim.y;
	fmt->plane_size[1] = fmt->strides[1] * preset->output_dim.y / 2;

	total_size = 0;
	for (i = 0; i < fmt->num_planes; i++)
		total_size += fmt->plane_size[i];
	fmt->total_size = total_size;

	return 0;
}

static struct isp_preset *isp_select_preset(struct apple_isp *isp, u32 width,
					    u32 height, u32 pixelformat)
{
	struct isp_preset *preset, *best = &isp->presets[0];
	u64 score, best_score = U64_MAX;
	int i;

	bool p010 = pixelformat == V4L2_PIX_FMT_P010 && isp_has_p010(isp);

	/* An unspecified P010 size selects the processed 720p preview first. */
	if (width == 0 || height == 0) {
		if (!p010)
			return &isp->presets[0];
		width = 1280;
		height = 720;
	}

	for (i = 0; i < isp->num_presets; i++) {
		preset = &isp->presets[i];
		if (p010 && !preset->p010)
			continue;
		score = abs_diff((u64)preset->output_dim.x, (u64)width) +
			abs_diff((u64)preset->output_dim.y, (u64)height);
		if (score < best_score) {
			best = preset;
			best_score = score;
		}
	}

	return best;
}

/*
 * macOS labels older FaceTime HD cameras "FaceTime HD Camera" and newer
 * Center Stage cameras "<Mac model> Camera" (for example "MacBook Pro
 * Camera" or "MacBook Air Camera"), derived from the machine's model family.
 */
static void apple_isp_format_card_name(const char *model, bool center_stage,
				       char *out, size_t len)
{
	static const char prefix[] = "Apple ";
	static const char suffix[] = " Camera";
	const char *paren;
	size_t n;

	if (!center_stage || !model || !*model) {
		strscpy(out, APPLE_ISP_CARD_NAME, len);
		return;
	}

	if (!strncmp(model, prefix, sizeof(prefix) - 1))
		model += sizeof(prefix) - 1;
	while (*model == ' ')
		model++;

	paren = strchr(model, '(');
	n = paren ? (size_t)(paren - model) : strlen(model);
	while (n > 0 && model[n - 1] == ' ')
		n--;

	if (!n || n + sizeof(suffix) > len) {
		strscpy(out, APPLE_ISP_CARD_NAME, len);
		return;
	}

	snprintf(out, len, "%.*s%s", (int)n, model, suffix);
}

static bool apple_isp_is_center_stage(struct apple_isp *isp)
{
	return isp->center_stage ||
	       (isp->camera_detected &&
		isp_get_current_format(isp)->version == 0x958);
}

/*
 * V4L2 ioctl section
 */
static bool isp_is_desk_file(struct file *file)
{
	struct apple_isp *isp = video_drvdata(file);

	return video_devdata(file) == &isp->desk_vdev;
}

static struct vb2_queue *isp_vbq_from_file(struct file *file)
{
	return video_devdata(file)->queue;
}

static struct vb2_queue *isp_other_vbq(struct apple_isp *isp,
				       const struct vb2_queue *vq)
{
	if (vq == &isp->desk_vbq)
		return &isp->vbq;
	return isp->has_desk_view ? &isp->desk_vbq : NULL;
}

static int isp_vidioc_querycap(struct file *file, void *priv,
			       struct v4l2_capability *cap)
{
	struct apple_isp *isp = video_drvdata(file);

	if (isp_is_desk_file(file)) {
		strscpy(cap->card, APPLE_ISP_DESK_CARD_NAME, sizeof(cap->card));
		if (isp->dev)
			snprintf(cap->bus_info, sizeof(cap->bus_info),
				 "platform:%s:desk", dev_name(isp->dev));
	} else {
		struct device_node *root = NULL;
		const char *model = NULL;
		bool center_stage = apple_isp_is_center_stage(isp);

		if (center_stage) {
			root = of_find_node_by_path("/");
			if (root)
				of_property_read_string(root, "model", &model);
		}

		apple_isp_format_card_name(model, center_stage,
					   cap->card, sizeof(cap->card));
		of_node_put(root);
	}
	strscpy(cap->driver, APPLE_ISP_DEVICE_NAME, sizeof(cap->driver));

	return 0;
}

static int isp_enum_pixelformat(struct apple_isp *isp, struct v4l2_fmtdesc *f)
{
	/* Browser/WebRTC compatibility: the shipped first format remains NV12. */
	if (!f->index)
		f->pixelformat = V4L2_PIX_FMT_NV12;
	else if (f->index == 1 && isp_has_p010(isp))
		f->pixelformat = V4L2_PIX_FMT_P010;
	else
		return -EINVAL;
	return 0;
}

static int isp_vidioc_enum_format(struct file *file, void *fh,
				  struct v4l2_fmtdesc *f)
{
	if (isp_is_desk_file(file)) {
		if (f->index)
			return -EINVAL;
		f->pixelformat = V4L2_PIX_FMT_NV12;
		return 0;
	}
	return isp_enum_pixelformat(video_drvdata(file), f);
}

static int isp_vidioc_enum_framesizes(struct file *file, void *fh,
				      struct v4l2_frmsizeenum *f)
{
	struct apple_isp *isp = video_drvdata(file);
	struct isp_preset *preset = NULL;
	u32 index = 0;

	if (isp_is_desk_file(file)) {
		if (f->pixel_format != V4L2_PIX_FMT_NV12 || f->index)
			return -EINVAL;
		f->discrete.width = isp->desk_preset.output_dim.x;
		f->discrete.height = isp->desk_preset.output_dim.y;
		f->type = V4L2_FRMSIZE_TYPE_DISCRETE;
		return 0;
	}

	if (f->pixel_format != V4L2_PIX_FMT_NV12 &&
	    !(f->pixel_format == V4L2_PIX_FMT_P010 && isp_has_p010(isp)))
		return -EINVAL;

	for (int i = 0; i < isp->num_presets; i++) {
		if (f->pixel_format == V4L2_PIX_FMT_P010 && !isp->presets[i].p010)
			continue;
		if (index++ == f->index) {
			preset = &isp->presets[i];
			break;
		}
	}
	if (!preset)
		return -EINVAL;
	f->discrete.width = preset->output_dim.x;
	f->discrete.height = preset->output_dim.y;
	f->type = V4L2_FRMSIZE_TYPE_DISCRETE;

	return 0;
}

static int isp_vidioc_enum_frameintervals(struct file *file, void *fh,
					  struct v4l2_frmivalenum *interval)
{
	struct apple_isp *isp = video_drvdata(file);
	unsigned int extra;
	int i;

	if (isp_is_desk_file(file)) {
		if (interval->index >= ARRAY_SIZE(isp_frame_rates))
			return -EINVAL;
		if (interval->pixel_format != V4L2_PIX_FMT_NV12 ||
		    interval->width != isp->desk_preset.output_dim.x ||
		    interval->height != isp->desk_preset.output_dim.y)
			return -EINVAL;
		interval->type = V4L2_FRMIVAL_TYPE_DISCRETE;
		interval->discrete.numerator = 1;
		interval->discrete.denominator = isp_frame_rates[interval->index];
		return 0;
	}

	if (interval->pixel_format != V4L2_PIX_FMT_NV12 &&
	    !(interval->pixel_format == V4L2_PIX_FMT_P010 && isp_has_p010(isp)))
		return -EINVAL;

	for (i = 0; i < isp->num_presets; i++) {
		if (interval->pixel_format == V4L2_PIX_FMT_P010 && !isp->presets[i].p010)
			continue;
		if (isp->presets[i].output_dim.x == interval->width &&
		    isp->presets[i].output_dim.y == interval->height)
			break;
	}
	if (i == isp->num_presets)
		return -EINVAL;

	extra = interval->pixel_format == V4L2_PIX_FMT_P010 ? 0 :
		apple_isp_fast_rate(isp, isp->presets[i].output_dim);
	if (interval->index >= isp_num_rates(extra))
		return -EINVAL;

	interval->type = V4L2_FRMIVAL_TYPE_DISCRETE;
	interval->discrete.numerator = 1;
	interval->discrete.denominator = isp_rate_at(extra, interval->index);
	return 0;
}

/* Returns the supported rate whose frame interval is closest to @tpf. */
static unsigned int isp_closest_frame_rate(const struct v4l2_fract *tpf,
					   unsigned int extra)
{
	unsigned int n = isp_num_rates(extra);
	unsigned int best = isp_rate_at(extra, 0);

	/*
	 * |n/d - 1/r| = |n * r - d| / (d * r), so the closest rate has the
	 * smallest |n * r - d| / r; compare those by cross-multiplying.
	 */
	for (unsigned int i = 1; i < n; i++) {
		unsigned int rate = isp_rate_at(extra, i);
		u64 err = abs_diff((u64)tpf->numerator * rate,
				   (u64)tpf->denominator);
		u64 best_err = abs_diff((u64)tpf->numerator * best,
					(u64)tpf->denominator);

		if (err * best < best_err * rate)
			best = rate;
	}

	return best;
}

static inline void isp_get_sp_pix_format(struct apple_isp *isp,
					 struct v4l2_format *f,
					 struct isp_format *fmt)
{
	f->fmt.pix.width = fmt->preset->output_dim.x;
	f->fmt.pix.height = fmt->preset->output_dim.y;
	f->fmt.pix.bytesperline = fmt->strides[0];
	f->fmt.pix.sizeimage = fmt->total_size;

	f->fmt.pix.field = V4L2_FIELD_NONE;
	f->fmt.pix.pixelformat = fmt->pixelformat;
	f->fmt.pix.colorspace = V4L2_COLORSPACE_REC709;
	f->fmt.pix.ycbcr_enc = V4L2_YCBCR_ENC_709;
	f->fmt.pix.xfer_func = V4L2_XFER_FUNC_709;
	f->fmt.pix.quantization = V4L2_QUANTIZATION_LIM_RANGE;
}

static int isp_vidioc_get_format(struct file *file, void *fh,
				 struct v4l2_format *f)
{
	struct apple_isp *isp = video_drvdata(file);
	struct isp_format *fmt = isp_is_desk_file(file) ?
				 &isp->desk_fmt : isp_get_current_format(isp);

	isp_get_sp_pix_format(isp, f, fmt);

	return 0;
}

static int isp_vidioc_set_format(struct file *file, void *fh,
				 struct v4l2_format *f)
{
	struct apple_isp *isp = video_drvdata(file);
	struct isp_format *fmt;
	struct isp_preset *preset;
	int err;

	if (isp_is_desk_file(file)) {
		if (vb2_is_busy(&isp->desk_vbq))
			return -EBUSY;
		err = isp_set_preset(isp, &isp->desk_fmt, &isp->desk_preset,
				     V4L2_PIX_FMT_NV12);
		if (err)
			return err;
		isp_get_sp_pix_format(isp, f, &isp->desk_fmt);
		isp->desk_vbq.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
		return 0;
	}

	/* The buffers and the queue type depend on the format. */
	if (vb2_is_busy(&isp->vbq))
		return -EBUSY;

	fmt = isp_get_current_format(isp);
	preset = isp_select_preset(isp, f->fmt.pix.width, f->fmt.pix.height,
				   f->fmt.pix.pixelformat);
	err = isp_set_preset(isp, fmt, preset, f->fmt.pix.pixelformat);
	if (err)
		return err;

	isp_get_sp_pix_format(isp, f, fmt);

	/* A rate above 30 holds only for the sizes that offer it. */
	if (isp->frame_rate > ISP_FRAME_RATE_DEFAULT &&
	    (fmt->pixelformat == V4L2_PIX_FMT_P010 ||
	     isp->frame_rate != apple_isp_fast_rate(isp, preset->output_dim)))
		isp->frame_rate = ISP_FRAME_RATE_DEFAULT;

	isp->vbq.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	isp_vb2_set_min_buffers(isp);

	return 0;
}

static int isp_vidioc_try_format(struct file *file, void *fh,
				 struct v4l2_format *f)
{
	struct apple_isp *isp = video_drvdata(file);
	struct isp_format fmt;
	struct isp_preset *preset;
	int err;

	if (isp_is_desk_file(file)) {
		fmt = isp->desk_fmt;
		err = isp_set_preset(isp, &fmt, &isp->desk_preset,
				     V4L2_PIX_FMT_NV12);
		if (err)
			return err;
		isp_get_sp_pix_format(isp, f, &fmt);
		return 0;
	}

	fmt = *isp_get_current_format(isp);
	preset = isp_select_preset(isp, f->fmt.pix.width, f->fmt.pix.height,
				   f->fmt.pix.pixelformat);
	err = isp_set_preset(isp, &fmt, preset, f->fmt.pix.pixelformat);
	if (err)
		return err;

	isp_get_sp_pix_format(isp, f, &fmt);

	return 0;
}

static int isp_vidioc_enum_input(struct file *file, void *fh,
				 struct v4l2_input *inp)
{
	if (inp->index)
		return -EINVAL;

	strscpy(inp->name,
		isp_is_desk_file(file) ? APPLE_ISP_DESK_CARD_NAME :
					 APPLE_ISP_DEVICE_NAME,
		sizeof(inp->name));
	inp->type = V4L2_INPUT_TYPE_CAMERA;

	return 0;
}

static int isp_vidioc_get_input(struct file *file, void *fh, unsigned int *i)
{
	*i = 0;

	return 0;
}

static int isp_vidioc_set_input(struct file *file, void *fh, unsigned int i)
{
	if (i)
		return -EINVAL;

	return 0;
}

static int isp_vidioc_get_param(struct file *file, void *fh,
				struct v4l2_streamparm *a)
{
	struct apple_isp *isp = video_drvdata(file);

	if (a->type != V4L2_BUF_TYPE_VIDEO_CAPTURE)
		return -EINVAL;

	a->parm.capture.capability = V4L2_CAP_TIMEPERFRAME;
	a->parm.capture.timeperframe.numerator = 1;
	a->parm.capture.timeperframe.denominator =
		isp_is_desk_file(file) ? isp->desk_frame_rate : isp->frame_rate;

	return 0;
}

static int isp_vidioc_set_param(struct file *file, void *fh,
				struct v4l2_streamparm *a)
{
	struct apple_isp *isp = video_drvdata(file);
	struct v4l2_fract *tpf = &a->parm.capture.timeperframe;
	struct vb2_queue *vq = isp_vbq_from_file(file);
	unsigned int *rate = isp_is_desk_file(file) ? &isp->desk_frame_rate :
						      &isp->frame_rate;

	if (a->type != V4L2_BUF_TYPE_VIDEO_CAPTURE)
		return -EINVAL;

	/* The rate is configured when the stream starts. */
	if (vb2_is_streaming(vq))
		return -EBUSY;

	/* A zero interval selects the nominal rate. */
	if (!tpf->numerator || !tpf->denominator) {
		*rate = ISP_FRAME_RATE_DEFAULT;
	} else {
		unsigned int extra = 0;

		if (!isp_is_desk_file(file)) {
			struct isp_format *fmt = isp_get_current_format(isp);

			if (fmt->pixelformat != V4L2_PIX_FMT_P010)
				extra = apple_isp_fast_rate(isp, fmt->preset->output_dim);
		}
		*rate = isp_closest_frame_rate(tpf, extra);
	}

	a->parm.capture.capability = V4L2_CAP_TIMEPERFRAME;
	a->parm.capture.readbuffers = 0;
	tpf->numerator = 1;
	tpf->denominator = *rate;

	return 0;
}

static int isp_vidioc_streamon(struct file *file, void *priv,
			       enum v4l2_buf_type type)
{
	struct apple_isp *isp = video_drvdata(file);
	struct vb2_queue *vq = isp_vbq_from_file(file);
	struct vb2_queue *other = isp_other_vbq(isp, vq);

	if ((isp->active_vbq && isp->active_vbq != vq) ||
	    (other && vb2_is_streaming(other)))
		return -EBUSY;

	return vb2_ioctl_streamon(file, priv, type);
}

static int isp_vidioc_log_status(struct file *file, void *fh)
{
	struct apple_isp *isp = video_drvdata(file);

	v4l2_ctrl_log_status(file, fh);
	for (unsigned int i = 0; i < isp->num_sensor_configs; i++) {
		const struct isp_sensor_config *config = &isp->sensor_configs[i];

		v4l2_info(&isp->v4l2_dev,
			  "sensor config %u: input %ux%u output %ux%u clock %u%s\n",
			  i, config->input_dim.x, config->input_dim.y,
			  config->output_dim.x, config->output_dim.y,
			  config->sensor_clk,
			  config->usable ? "" : " (unverified geometry)");
		/* This explicit diagnostic ioctl replaces a probe-time parameter. */
		print_hex_dump(KERN_INFO, "apple-isp config: ", DUMP_PREFIX_OFFSET,
			       16, 4, config->reply, sizeof(config->reply), false);
	}
	return 0;
}

static const struct v4l2_ioctl_ops isp_v4l2_ioctl_ops = {
	.vidioc_querycap = isp_vidioc_querycap,

	.vidioc_enum_fmt_vid_cap = isp_vidioc_enum_format,
	.vidioc_g_fmt_vid_cap = isp_vidioc_get_format,
	.vidioc_s_fmt_vid_cap = isp_vidioc_set_format,
	.vidioc_try_fmt_vid_cap = isp_vidioc_try_format,

	.vidioc_enum_framesizes = isp_vidioc_enum_framesizes,
	.vidioc_enum_frameintervals = isp_vidioc_enum_frameintervals,
	.vidioc_enum_input = isp_vidioc_enum_input,
	.vidioc_g_input = isp_vidioc_get_input,
	.vidioc_s_input = isp_vidioc_set_input,
	.vidioc_g_parm = isp_vidioc_get_param,
	.vidioc_s_parm = isp_vidioc_set_param,

	.vidioc_reqbufs = vb2_ioctl_reqbufs,
	.vidioc_querybuf = vb2_ioctl_querybuf,
	.vidioc_create_bufs = vb2_ioctl_create_bufs,
	.vidioc_qbuf = vb2_ioctl_qbuf,
	.vidioc_expbuf = vb2_ioctl_expbuf,
	.vidioc_dqbuf = vb2_ioctl_dqbuf,
	.vidioc_prepare_buf = vb2_ioctl_prepare_buf,
	.vidioc_streamon = isp_vidioc_streamon,
	.vidioc_streamoff = vb2_ioctl_streamoff,

	.vidioc_log_status = isp_vidioc_log_status,
	.vidioc_subscribe_event = v4l2_ctrl_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};

static int isp_v4l2_open(struct file *file)
{
	struct apple_isp *isp = video_drvdata(file);
	int ret;

	ret = v4l2_fh_open(file);
	if (!ret && apple_isp_indicator_unsupported(isp))
		dev_warn(isp->dev, "privacy indicator unavailable on this display path\n");

	return ret;
}

static const struct v4l2_file_operations isp_v4l2_fops = {
	.owner = THIS_MODULE,
	.open = isp_v4l2_open,
	.release = vb2_fop_release,
	.read = vb2_fop_read,
	.poll = vb2_fop_poll,
	.mmap = vb2_fop_mmap,
	.unlocked_ioctl = video_ioctl2,
};

static const struct media_device_ops isp_media_device_ops = {
	.link_notify = v4l2_pipeline_link_notify,
};

/*
 * The video device's file operations can run until its last open file is
 * closed, after the driver has been unbound, so the state they reach is freed
 * only with the last reference to the v4l2_device: the one remove drops, or
 * the one the video device holds while it is open.
 */
static void apple_isp_release(struct v4l2_device *v4l2_dev)
{
	struct apple_isp *isp = container_of(v4l2_dev, struct apple_isp,
					     v4l2_dev);

	v4l2_ctrl_handler_free(&isp->ctrl_handler);
	media_device_cleanup(&isp->mdev);
	kfree(isp->sensor_configs);
	kfree(isp);
}

static void isp_free_meta_surfaces(struct apple_isp *isp)
{
	for (int i = 0; i < ARRAY_SIZE(isp->capmeta_surfs); i++) {
		if (isp->capmeta_surfs[i])
			isp_free_surface(isp, isp->capmeta_surfs[i]);
		isp->capmeta_surfs[i] = NULL;
	}

	for (int i = 0; i < ARRAY_SIZE(isp->meta_surfs); i++) {
		if (isp->meta_surfs[i])
			isp_free_surface(isp, isp->meta_surfs[i]);
		isp->meta_surfs[i] = NULL;
	}
}

/*
 * vb2 allocates at least min_queued_buffers + 1 buffers, and the queue may
 * hold no more than the rendered pool (isp_vb2_queue_setup()). The P010 pool
 * has two slots, so a P010 stream starts with one queued buffer; otherwise
 * REQBUFS can never get the three buffers vb2 asks for and fails with ENOMEM.
 * Only called while the queue has no buffers.
 */
static void isp_vb2_set_min_buffers(struct apple_isp *isp)
{
	struct vb2_queue *vbq = &isp->vbq;

	vbq->min_queued_buffers = min_t(unsigned int, ISP_MIN_FRAMES,
					 isp_num_rendered(isp) - 1);
	vbq->min_reqbufs_allocation = vbq->min_queued_buffers + 1;
}

static int isp_vb2_init_queue(struct apple_isp *isp, struct vb2_queue *vbq)
{
	vbq->drv_priv = isp;
	vbq->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	vbq->io_modes = VB2_MMAP;
	vbq->dev = isp->dev;
	vbq->ops = &isp_vb2_ops;
	vbq->mem_ops = &vb2_dma_sg_memops;
	vbq->buf_struct_size = sizeof(struct isp_buffer);
	vbq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
	vbq->min_queued_buffers = ISP_MIN_FRAMES;
	vbq->lock = &isp->video_lock;

	return vb2_queue_init(vbq);
}

static int isp_vb2_queue_init(struct apple_isp *isp)
{
	return isp_vb2_init_queue(isp, &isp->vbq);
}

static int isp_g_volatile_ctrl(struct v4l2_ctrl *ctrl)
{
	struct apple_isp *isp =
		container_of(ctrl->handler, struct apple_isp, ctrl_handler);

	switch (ctrl->id) {
	case V4L2_CID_GAIN:
		ctrl->val = READ_ONCE(isp->frame_gain);
		return 0;
	case V4L2_CID_EXPOSURE_ABSOLUTE:
		/* in 100 us units */
		ctrl->val = DIV_ROUND_CLOSEST(READ_ONCE(isp->frame_exposure_us),
					      100);
		return 0;
	}

	return -EINVAL;
}

static const struct v4l2_ctrl_ops isp_exposure_ctrl_ops = {
	.g_volatile_ctrl = isp_g_volatile_ctrl,
};

/*
 * Auto exposure picks the gain and exposure of each frame. Report the last
 * frame's values read-only, so that userspace can follow the scene light, for
 * example to decide when to denoise. The gain is the firmware's total sensor
 * gain in 1/256 steps.
 */
/*
 * Face detection, applied when a stream starts. The H17 firmware runs it on
 * the ANE, so only an ISP that can link to the ANE offers it.
 */
static const struct v4l2_ctrl_config isp_face_detect_ctrl = {
	.id = V4L2_CID_APPLE_ISP_FACE_DETECTION,
	.name = "Face Detection",
	.type = V4L2_CTRL_TYPE_BOOLEAN,
	.min = 0,
	.max = 1,
	.step = 1,
	.def = 1,
};

static void isp_init_exposure_ctrls(struct apple_isp *isp)
{
	if (!isp->hw->meta_exposure)
		return;

	isp->frame_gain = 256;
	isp->gain = v4l2_ctrl_new_std(&isp->ctrl_handler,
				      &isp_exposure_ctrl_ops, V4L2_CID_GAIN,
				      0, U16_MAX, 1, 256);
	isp->exposure = v4l2_ctrl_new_std(&isp->ctrl_handler,
					  &isp_exposure_ctrl_ops,
					  V4L2_CID_EXPOSURE_ABSOLUTE,
					  0, 10000, 1, 0);
	if (isp->gain)
		isp->gain->flags |= V4L2_CTRL_FLAG_READ_ONLY |
				    V4L2_CTRL_FLAG_VOLATILE;
	if (isp->exposure)
		isp->exposure->flags |= V4L2_CTRL_FLAG_READ_ONLY |
					V4L2_CTRL_FLAG_VOLATILE;
}

/*
 * Present on the capture nodes of a camera that the board gates on the
 * display's indicator. During capture, "kernel" requires confirmed coverage
 * on the built-in panel. See
 * Documentation/ABI/testing/sysfs-capture-privacy-indicator.
 */
static ssize_t capture_privacy_indicator_show(struct device *dev,
					      struct device_attribute *attr, char *buf)
{
	struct apple_isp *isp = video_get_drvdata(to_video_device(dev));

	if (apple_capture_privacy_bypassed() || apple_isp_indicator_unsupported(isp))
		return sysfs_emit(buf, "none\n");

	if (test_bit(ISP_STATE_STREAMING, &isp->state) &&
	    !apple_dcp_capture_indicator_visible(READ_ONCE(isp->dcp), APPLE_DCP_CAPTURE_CAMERA))
		return sysfs_emit(buf, "none\n");

	return sysfs_emit(buf, "kernel\n");
}
static DEVICE_ATTR_RO(capture_privacy_indicator);

static struct attribute *apple_isp_owner_attrs[] = {
	&dev_attr_capture_privacy_indicator.attr,
	NULL
};

static const struct attribute_group apple_isp_owner_group = {
	.attrs = apple_isp_owner_attrs,
};

static const struct attribute_group *apple_isp_owner_groups[] = {
	&apple_isp_owner_group,
	NULL
};

static bool apple_isp_indicator_owned(struct apple_isp *isp)
{
	return isp->capture_indicator_required &&
	       apple_dcp_capture_owned_of(isp->dev->of_node, "apple,camera-indicator");
}

int apple_isp_setup_video(struct apple_isp *isp)
{
	struct video_device *vdev = &isp->vdev;
	struct vb2_queue *vbq = &isp->vbq;
	struct isp_format *fmt = isp_get_current_format(isp);
	bool desk_ready = false;
	int err;

	err = isp_set_preset(isp, fmt, &isp->presets[0], V4L2_PIX_FMT_NV12);
	if (err) {
		dev_err(isp->dev, "failed to set default preset: %d\n", err);
		return err;
	}

	isp->frame_rate = ISP_FRAME_RATE_DEFAULT;

	for (int i = 0; i < ARRAY_SIZE(isp->meta_surfs); i++) {
		isp->meta_surfs[i] =
			isp_alloc_surface_vmap(isp, isp_has_p010(isp) ? 0x8000 :
						   isp->hw->meta_size);
		if (!isp->meta_surfs[i]) {
			isp_err(isp, "failed to alloc meta surface\n");
			err = -ENOMEM;
			goto surf_cleanup;
		}
	}

	/* Only the firmware reads and writes these, so they need no vmap. */
	for (int i = 0; i < isp_num_capmeta(isp); i++) {
		isp->capmeta_surfs[i] =
			isp_alloc_surface(isp, isp->hw->capture_meta_size);
		if (!isp->capmeta_surfs[i]) {
			isp_err(isp, "failed to alloc capture meta surface\n");
			err = -ENOMEM;
			goto surf_cleanup;
		}
	}

	isp->mdev.dev = isp->dev;
	strscpy(isp->mdev.model, APPLE_ISP_DEVICE_NAME,
		sizeof(isp->mdev.model));
	media_device_init(&isp->mdev);
	isp->v4l2_dev.mdev = &isp->mdev;
	isp->mdev.ops = &isp_media_device_ops;

	err = media_device_register(&isp->mdev);
	if (err) {
		dev_err(isp->dev, "failed to register media device: %d\n", err);
		goto media_cleanup;
	}

	/*
	 * Auto exposure is always on. V4L2 has it hold the frame rate by
	 * default. On H17 firmware it may by default slow the frame rate down
	 * to 15 fps in low light rather than raise the gain, which lowers
	 * the noise; clearing exposure priority holds the frame rate.
	 */
	v4l2_ctrl_handler_init(&isp->ctrl_handler, 5);
	isp->exposure_priority =
		v4l2_ctrl_new_std(&isp->ctrl_handler, NULL,
				  V4L2_CID_EXPOSURE_AUTO_PRIORITY, 0, 1, 1,
				  isp->hw->fw_abi == ISP_FW_ABI_H17);
	/*
	 * The H17 firmware's auto exposure avoids mains flicker at the given
	 * frequency. 50 Hz is the default, as on macOS when it does not know
	 * the country; userspace sets 60 Hz where the mains runs at 60 Hz.
	 */
	if (isp->hw->fw_abi == ISP_FW_ABI_H17)
		isp->power_line_frequency =
			v4l2_ctrl_new_std_menu(&isp->ctrl_handler, NULL,
					       V4L2_CID_POWER_LINE_FREQUENCY,
					       V4L2_CID_POWER_LINE_FREQUENCY_60HZ,
					       BIT(V4L2_CID_POWER_LINE_FREQUENCY_DISABLED),
					       V4L2_CID_POWER_LINE_FREQUENCY_50HZ);
	if (isp->hw->meta_exposure)
		isp_init_exposure_ctrls(isp);
	if (isp->hw->fw_abi == ISP_FW_ABI_H17 && isp->hw->peer_doorbell &&
	    IS_REACHABLE(CONFIG_DRM_ACCEL_ANE) &&
	    of_property_present(isp->dev->of_node, "apple,ane"))
		isp->face_detect = v4l2_ctrl_new_custom(&isp->ctrl_handler,
							&isp_face_detect_ctrl, NULL);
	if (isp->ctrl_handler.error) {
		err = isp->ctrl_handler.error;
		dev_err(isp->dev, "failed to create controls: %d\n", err);
		goto ctrl_free;
	}
	isp->v4l2_dev.ctrl_handler = &isp->ctrl_handler;

	err = v4l2_device_register(isp->dev, &isp->v4l2_dev);
	if (err) {
		dev_err(isp->dev, "failed to register v4l2 device: %d\n", err);
		goto ctrl_free;
	}

	err = isp_vb2_queue_init(isp);
	if (err) {
		dev_err(isp->dev, "failed to init vb2 queue: %d\n", err);
		goto v4l2_unregister;
	}

	desk_ready = apple_isp_init_desk_view(isp);
	if (desk_ready) {
		err = isp_set_preset(isp, &isp->desk_fmt, &isp->desk_preset,
				     V4L2_PIX_FMT_NV12);
		if (err) {
			dev_err(isp->dev, "failed to set desk view preset: %d\n",
				err);
			goto vbq_release;
		}
		isp->desk_frame_rate = ISP_FRAME_RATE_DEFAULT;

		err = isp_vb2_init_queue(isp, &isp->desk_vbq);
		if (err) {
			dev_err(isp->dev, "failed to init desk view vb2 queue: %d\n",
				err);
			goto vbq_release;
		}
	}

	vdev->queue = vbq;
	vdev->fops = &isp_v4l2_fops;
	vdev->ioctl_ops = &isp_v4l2_ioctl_ops;
	vdev->device_caps = V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_STREAMING;
	vdev->entity.flags = MEDIA_ENT_FL_DEFAULT;
	vdev->v4l2_dev = &isp->v4l2_dev;
	vdev->vfl_type = VFL_TYPE_VIDEO;
	vdev->vfl_dir = VFL_DIR_RX;
	vdev->release = video_device_release_empty;
	vdev->lock = &isp->video_lock;
	strscpy(vdev->name, APPLE_ISP_DEVICE_NAME, sizeof(vdev->name));
	video_set_drvdata(vdev, isp);
	if (apple_isp_indicator_owned(isp))
		vdev->dev.groups = apple_isp_owner_groups;

	err = video_register_device(vdev, VFL_TYPE_VIDEO, 0);
	if (err) {
		dev_err(isp->dev, "failed to register video device: %d\n", err);
		goto desk_vbq_release;
	}

	/* From here on, the last v4l2_device reference frees the state. */
	isp->v4l2_dev.release = apple_isp_release;

	if (desk_ready) {
		struct video_device *desk_vdev = &isp->desk_vdev;

		desk_vdev->queue = &isp->desk_vbq;
		desk_vdev->fops = &isp_v4l2_fops;
		desk_vdev->ioctl_ops = &isp_v4l2_ioctl_ops;
		desk_vdev->device_caps = V4L2_CAP_VIDEO_CAPTURE |
					 V4L2_CAP_STREAMING;
		desk_vdev->v4l2_dev = &isp->v4l2_dev;
		desk_vdev->vfl_type = VFL_TYPE_VIDEO;
		desk_vdev->vfl_dir = VFL_DIR_RX;
		desk_vdev->release = video_device_release_empty;
		desk_vdev->lock = &isp->video_lock;
		strscpy(desk_vdev->name, APPLE_ISP_DESK_CARD_NAME,
			sizeof(desk_vdev->name));
		video_set_drvdata(desk_vdev, isp);
		if (apple_isp_indicator_owned(isp))
			desk_vdev->dev.groups = apple_isp_owner_groups;

		err = video_register_device(desk_vdev, VFL_TYPE_VIDEO, -1);
		if (err) {
			dev_warn(isp->dev,
				 "failed to register desk view video device: %d\n",
				 err);
			vb2_queue_release(&isp->desk_vbq);
		} else {
			mutex_lock(&isp->video_lock);
			isp->has_desk_view = true;
			isp->desk_registered = true;
			mutex_unlock(&isp->video_lock);
		}
	}

	return 0;

desk_vbq_release:
	if (desk_ready)
		vb2_queue_release(&isp->desk_vbq);
vbq_release:
	vb2_queue_release(&isp->vbq);
v4l2_unregister:
	v4l2_device_unregister(&isp->v4l2_dev);
ctrl_free:
	v4l2_ctrl_handler_free(&isp->ctrl_handler);
	media_device_unregister(&isp->mdev);
media_cleanup:
	media_device_cleanup(&isp->mdev);
surf_cleanup:
	isp_free_meta_surfaces(isp);

	return err;
}

/*
 * Unregister the device nodes. An open file keeps the video device, and
 * with it the driver state, until it is closed: see apple_isp_release().
 */
void apple_isp_remove_video(struct apple_isp *isp)
{
	if (isp->desk_registered) {
		vb2_video_unregister_device(&isp->desk_vdev);
		isp->desk_registered = false;
	}
	vb2_video_unregister_device(&isp->vdev);
	v4l2_device_unregister(&isp->v4l2_dev);
	media_device_unregister(&isp->mdev);
}

/* After apple_isp_remove_video() and with the firmware stopped */
void apple_isp_free_video(struct apple_isp *isp)
{
	isp_free_meta_surfaces(isp);
}

#if IS_ENABLED(CONFIG_VIDEO_APPLE_ISP_KUNIT_TEST)
#include "isp-v4l2-test.c"
#endif
