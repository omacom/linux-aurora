// SPDX-License-Identifier: GPL-2.0-only
/*
 * KUnit tests for the videobuf2 queue of the Apple ISP driver, built into
 * isp-v4l2.c. They check queue parameters, buffer limits and suspended
 * return ownership and error wakeups without any hardware.
 */

#include <kunit/device.h>
#include <kunit/test.h>
#include <kunit/static_stub.h>
#include <linux/bitmap.h>
#include <linux/completion.h>
#include <linux/kthread.h>

#define ISP_TEST_FRAME_SIZE 0x1000

static struct apple_isp *isp_test_alloc(struct kunit *test)
{
	struct apple_isp *isp;

	isp = kunit_kzalloc(test, sizeof(*isp), GFP_KERNEL);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, isp);

	mutex_init(&isp->video_lock);
	spin_lock_init(&isp->buf_lock);
	INIT_LIST_HEAD(&isp->bufs_returned);
	isp_get_current_format(isp)->total_size = ISP_TEST_FRAME_SIZE;

	return isp;
}

/* Exercise the memory checks on the actual REQBUFS path, before any QBUF. */
static void isp_test_import_slots(struct kunit *test, struct vb2_queue *q)
{
	struct v4l2_requestbuffers req = {
		.type = V4L2_BUF_TYPE_VIDEO_CAPTURE,
		.memory = V4L2_MEMORY_DMABUF,
		.count = 4,
	};

	KUNIT_EXPECT_EQ(test, vb2_reqbufs(q, &req), 0);
	KUNIT_EXPECT_EQ(test, vb2_get_num_buffers(q), 4U);
	KUNIT_EXPECT_TRUE(test, req.capabilities & V4L2_BUF_CAP_SUPPORTS_DMABUF);
	KUNIT_EXPECT_TRUE(test, req.capabilities & V4L2_BUF_CAP_SUPPORTS_MMAP);
	KUNIT_EXPECT_FALSE(test, req.capabilities & V4L2_BUF_CAP_SUPPORTS_USERPTR);

	req.count = 0;
	KUNIT_EXPECT_EQ(test, vb2_reqbufs(q, &req), 0);
	KUNIT_EXPECT_EQ(test, vb2_get_num_buffers(q), 0U);
	KUNIT_EXPECT_EQ(test, vb2_verify_memory_type(q, VB2_MEMORY_MMAP, q->type), 0);
}

/* The queue must initialise with the parameters the driver probes with. */
static void isp_test_queue_init(struct kunit *test)
{
	struct apple_isp *isp = isp_test_alloc(test);

	isp->dev = kunit_device_register(test, "apple-isp-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, isp->dev);

	KUNIT_ASSERT_EQ(test, isp_vb2_queue_init(isp), 0);
	KUNIT_EXPECT_GE(test, isp->vbq.max_num_buffers, VB2_MAX_FRAME);
	KUNIT_EXPECT_EQ(test, isp->vbq.type, V4L2_BUF_TYPE_VIDEO_CAPTURE);
	KUNIT_EXPECT_FALSE(test, isp->vbq.is_multiplanar);
	isp_test_import_slots(test, &isp->vbq);
	vb2_queue_release(&isp->vbq);
}

/* Pretend the queue already has @num buffers, as vb2_get_num_buffers() sees. */
static void isp_test_set_num_buffers(struct kunit *test, struct vb2_queue *q,
				     unsigned int num)
{
	q->max_num_buffers = VB2_MAX_FRAME;
	q->bufs_bitmap = kunit_kzalloc(test,
				       BITS_TO_LONGS(VB2_MAX_FRAME) *
					       sizeof(unsigned long),
				       GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, q->bufs_bitmap);
	bitmap_set(q->bufs_bitmap, 0, num);
}

static int isp_test_setup(struct kunit *test, unsigned int existing,
			  unsigned int *nbuffers, unsigned int *num_planes,
			  unsigned int sizes[])
{
	struct apple_isp *isp = isp_test_alloc(test);

	isp->vbq.drv_priv = isp;
	isp_test_set_num_buffers(test, &isp->vbq, existing);

	return isp_vb2_queue_setup(&isp->vbq, nbuffers, num_planes, sizes,
				   NULL);
}

/* REQBUFS: an empty queue gets at most one pool of buffers. */
static void isp_test_reqbufs_limit(struct kunit *test)
{
	unsigned int sizes[VB2_MAX_PLANES] = {};
	unsigned int nbuffers = VB2_MAX_FRAME, num_planes = 0;

	KUNIT_ASSERT_EQ(test, isp_test_setup(test, 0, &nbuffers, &num_planes,
					     sizes), 0);
	KUNIT_EXPECT_EQ(test, nbuffers, ISP_MAX_BUFFERS);
	KUNIT_EXPECT_EQ(test, num_planes, 1);
	KUNIT_EXPECT_EQ(test, sizes[0], ISP_TEST_FRAME_SIZE);

	nbuffers = 4;
	num_planes = 0;
	KUNIT_ASSERT_EQ(test, isp_test_setup(test, 0, &nbuffers, &num_planes,
					     sizes), 0);
	KUNIT_EXPECT_EQ(test, nbuffers, 4);
}

/* CREATE_BUFS: the buffers the queue has count against the pool. */
static void isp_test_create_bufs_limit(struct kunit *test)
{
	unsigned int sizes[VB2_MAX_PLANES] = { ISP_TEST_FRAME_SIZE };
	unsigned int nbuffers, num_planes;

	nbuffers = 10;
	num_planes = 1;
	KUNIT_ASSERT_EQ(test, isp_test_setup(test, 10, &nbuffers, &num_planes,
					     sizes), 0);
	KUNIT_EXPECT_EQ(test, nbuffers, ISP_MAX_BUFFERS - 10);

	nbuffers = 1;
	num_planes = 1;
	KUNIT_EXPECT_EQ(test, isp_test_setup(test, ISP_MAX_BUFFERS, &nbuffers,
					     &num_planes, sizes), -ENOBUFS);

	/* The contiguous API must refuse a second independent memory plane. */
	nbuffers = 1;
	num_planes = 2;
	KUNIT_EXPECT_EQ(test, isp_test_setup(test, 0, &nbuffers, &num_planes,
					     sizes), -EINVAL);

	/* A plane smaller than a frame is still refused. */
	nbuffers = 1;
	num_planes = 1;
	sizes[0] = ISP_TEST_FRAME_SIZE - 1;
	KUNIT_EXPECT_EQ(test, isp_test_setup(test, 0, &nbuffers, &num_planes,
					     sizes), -EINVAL);
}

static const struct apple_isp_hw isp_test_t6040 = {
	.gen = ISP_GEN_T6040,
	.fw_abi = ISP_FW_ABI_H17,
};

static void isp_test_p010_format(struct kunit *test)
{
	struct apple_isp *isp = isp_test_alloc(test);
	struct isp_format *fmt = isp_get_current_format(isp);
	struct isp_preset preset = { .output_dim = { 1920, 1080 }, .p010 = true };
	struct v4l2_format f = {};
	unsigned int sizes[VB2_MAX_PLANES] = {};
	unsigned int nbuffers = 16, num_planes = 0;

	isp->hw = &isp_test_t6040;
	fmt->version = 0x958;
	KUNIT_ASSERT_EQ(test, isp_set_preset(isp, fmt, &preset, V4L2_PIX_FMT_P010), 0);
	isp_get_sp_pix_format(isp, &f, fmt);
	KUNIT_EXPECT_EQ(test, f.fmt.pix.pixelformat, V4L2_PIX_FMT_P010);
	KUNIT_EXPECT_EQ(test, f.fmt.pix.bytesperline, 3840);
	KUNIT_EXPECT_EQ(test, f.fmt.pix.sizeimage, 6220800);
	KUNIT_EXPECT_EQ(test, fmt->plane_size[0], (size_t)4147200);
	KUNIT_EXPECT_EQ(test, fmt->plane_size[1], (size_t)2073600);
	KUNIT_EXPECT_EQ(test, f.fmt.pix.quantization, V4L2_QUANTIZATION_LIM_RANGE);

	isp->vbq.drv_priv = isp;
	isp_test_set_num_buffers(test, &isp->vbq, 0);
	KUNIT_ASSERT_EQ(test,
			isp_vb2_queue_setup(&isp->vbq, &nbuffers, &num_planes, sizes, NULL), 0);
	KUNIT_EXPECT_EQ(test, nbuffers, 2);
	KUNIT_EXPECT_EQ(test, num_planes, 1);
	KUNIT_EXPECT_EQ(test, sizes[0], 6220800);
	KUNIT_EXPECT_EQ(test, isp_num_meta(isp), 8);

	preset.output_dim = (struct coord){1280, 720};
	KUNIT_ASSERT_EQ(test, isp_set_preset(isp, fmt, &preset, V4L2_PIX_FMT_P010), 0);
	KUNIT_EXPECT_EQ(test, fmt->strides[0], 2560);
	KUNIT_EXPECT_EQ(test, fmt->total_size, (size_t)2764800);
	/* NV12 remains the default and restores the existing pool capacity. */
	f.fmt.pix.quantization = V4L2_QUANTIZATION_FULL_RANGE;
	KUNIT_ASSERT_EQ(test, isp_set_preset(isp, fmt, &preset, V4L2_PIX_FMT_NV12), 0);
	isp_get_sp_pix_format(isp, &f, fmt);
	KUNIT_EXPECT_EQ(test, fmt->pixelformat, V4L2_PIX_FMT_NV12);
	KUNIT_EXPECT_EQ(test, f.fmt.pix.quantization, V4L2_QUANTIZATION_LIM_RANGE);
	KUNIT_EXPECT_EQ(test, fmt->total_size, (size_t)1382400);
	KUNIT_EXPECT_EQ(test, isp_num_rendered(isp), ISP_MAX_BUFFERS);
	KUNIT_EXPECT_EQ(test, isp_num_meta(isp), ISP_MAX_BUFFERS);

}

static void isp_test_p010_admission(struct kunit *test)
{
	static const struct apple_isp_hw neo = { .gen = ISP_GEN_T8140 };
	struct apple_isp *isp = isp_test_alloc(test);
	struct isp_format *fmt = isp_get_current_format(isp);
	struct isp_preset preset = { .output_dim = {1280, 720}, .p010 = true };
	struct v4l2_fmtdesc desc = { .index = 0 };

	isp->presets = &preset;
	isp->num_presets = 1;
	isp->hw = &isp_test_t6040;
	fmt->version = 0x958;
	KUNIT_ASSERT_EQ(test, isp_enum_pixelformat(isp, &desc), 0);
	KUNIT_EXPECT_EQ(test, desc.pixelformat, V4L2_PIX_FMT_NV12);
	desc.index = 1;
	KUNIT_ASSERT_EQ(test, isp_enum_pixelformat(isp, &desc), 0);
	KUNIT_EXPECT_EQ(test, desc.pixelformat, V4L2_PIX_FMT_P010);
	desc.index = 2;
	KUNIT_EXPECT_EQ(test, isp_enum_pixelformat(isp, &desc), -EINVAL);
	desc.index = 1;
	isp->hw = &neo;
	KUNIT_EXPECT_EQ(test, isp_enum_pixelformat(isp, &desc), -EINVAL);
	KUNIT_ASSERT_EQ(test, isp_set_preset(isp, fmt, &preset, V4L2_PIX_FMT_P010), 0);
	KUNIT_EXPECT_EQ(test, fmt->pixelformat, V4L2_PIX_FMT_NV12);
	KUNIT_EXPECT_EQ(test, fmt->strides[0], 1280);
}

static void isp_test_p010_completion_identity(struct kunit *test)
{
	struct isp_format fmt = { .plane_size = {4147200, 2073600} };
	struct isp_buffer buf = { .surfs = {{ .iova = 0x10020000000ULL }}, .tag = 42 };
	struct isp_buflist_buffer desc = {
		.iovas = {0x20000000, 0x203f4800},
		.num_planes = 2, .pool_type = CISP_POOL_TYPE_RENDERED_SCL1, .tag = 42,
	};

	KUNIT_EXPECT_TRUE(test, isp_p010_buffer_matches(&fmt, &buf, &desc));
	desc.tag--;
	KUNIT_EXPECT_FALSE(test, isp_p010_buffer_matches(&fmt, &buf, &desc));
	desc.tag++;
	desc.iovas[1]++;
	KUNIT_EXPECT_FALSE(test, isp_p010_buffer_matches(&fmt, &buf, &desc));
	desc.iovas[1]--;
	desc.iovas[0] |= BIT_ULL(40);
	/* Reject mixed encodings, accept both exact full submitted addresses. */
	KUNIT_EXPECT_FALSE(test, isp_p010_buffer_matches(&fmt, &buf, &desc));
	desc.iovas[1] |= BIT_ULL(40);
	KUNIT_EXPECT_TRUE(test, isp_p010_buffer_matches(&fmt, &buf, &desc));
	desc.iovas[0] |= BIT_ULL(41);
	desc.iovas[1] |= BIT_ULL(41);
	KUNIT_EXPECT_FALSE(test, isp_p010_buffer_matches(&fmt, &buf, &desc));
	desc.iovas[0] = (u32)desc.iovas[0];
	desc.iovas[1] = (u32)desc.iovas[1];
	desc.pool_type = CISP_POOL_TYPE_RENDERED;
	KUNIT_EXPECT_FALSE(test, isp_p010_buffer_matches(&fmt, &buf, &desc));
	desc.pool_type = CISP_POOL_TYPE_RENDERED_SCL1;
	desc.num_planes = 1;
	KUNIT_EXPECT_FALSE(test, isp_p010_buffer_matches(&fmt, &buf, &desc));
}

static void isp_test_p010_report_defers_completion(struct kunit *test)
{
	struct apple_isp *isp = isp_test_alloc(test);
	struct isp_format *fmt = isp_get_current_format(isp);
	struct isp_buffer *buf = kunit_kzalloc(test, sizeof(*buf), GFP_KERNEL);
	struct {
		u64 type, count;
		struct isp_buflist_buffer desc;
	} report = {
		.type = 2, .count = 1,
		.desc = { .iovas = {0x20000000, 0x203f4800},
			  .num_planes = 2, .pool_type = 9, .tag = 42 },
	};
	struct isp_surf report_surf = {
		.iova = 0x30000000, .size = sizeof(report), .virt = &report,
	};
	struct isp_channel chan = {
		.req = { .arg0 = report_surf.iova, .arg1 = sizeof(report),
			 .arg2 = ISP_IPC_BUFEXC_FLAG_RENDER },
	};

	KUNIT_ASSERT_NOT_NULL(test, buf);
	fmt->pixelformat = V4L2_PIX_FMT_P010;
	fmt->plane_size[0] = 4147200;
	isp->fw_iova_mask = U64_MAX;
	isp->bt_surf = &report_surf;
	buf->surfs[0].iova = 0x10020000000ULL;
	buf->tag = 42;
	INIT_LIST_HEAD(&isp->bufs_submitted);
	list_add(&buf->link, &isp->bufs_submitted);
	/* There is no vb2 queue: completing it before the ACK would fault. */
	KUNIT_ASSERT_EQ(test, ipc_bt_handle(isp, &chan), 0);
	KUNIT_EXPECT_TRUE(test, list_empty(&isp->bufs_submitted));
	KUNIT_EXPECT_PTR_EQ(test,
			    list_first_entry(&isp->bufs_returned, struct isp_buffer, link), buf);
	KUNIT_EXPECT_EQ(test, buf->return_state, VB2_BUF_STATE_DONE);
	KUNIT_EXPECT_EQ(test, chan.rsp.arg0, report_surf.iova | ISP_IPC_FLAG_ACK);
}

static void isp_test_p010_mode_selection(struct kunit *test)
{
	struct apple_isp *isp = isp_test_alloc(test);
	struct isp_preset presets[] = {
		{ .index = 5, .output_dim = {1920, 1080} },
		{ .index = 5, .output_dim = {1280, 720}, .p010 = true },
		{ .index = 1, .output_dim = {4096, 3072} },
	};

	isp->hw = &isp_test_t6040;
	isp_get_current_format(isp)->version = 0x958;
	isp->presets = presets;
	isp->num_presets = ARRAY_SIZE(presets);
	KUNIT_EXPECT_PTR_EQ(test, isp_select_preset(isp, 0, 0, V4L2_PIX_FMT_P010), &presets[1]);
	KUNIT_EXPECT_PTR_EQ(test, isp_select_preset(isp, 1920, 1080, V4L2_PIX_FMT_P010),
			    &presets[1]);
	KUNIT_EXPECT_PTR_EQ(test, isp_select_preset(isp, 4096, 3072, V4L2_PIX_FMT_P010),
			    &presets[1]);
	KUNIT_EXPECT_PTR_EQ(test, isp_select_preset(isp, 1920, 1080, V4L2_PIX_FMT_NV12),
			    &presets[0]);
	/* Only a matching firmware output enables the larger P010 size. */
	presets[2].p010 = true;
	KUNIT_EXPECT_PTR_EQ(test, isp_select_preset(isp, 4096, 3072, V4L2_PIX_FMT_P010),
			    &presets[2]);
}

static int isp_test_buffer_ack(struct apple_isp *isp, struct isp_channel *chan,
			       unsigned long timeout)
{
	unsigned int *calls = kunit_get_current_test()->priv;

	(*calls)++;
	return 0;
}

static void isp_test_imx958_last_lease_requeue(struct kunit *test)
{
	struct apple_isp *isp = isp_test_alloc(test);
	struct isp_format *fmt = isp_get_current_format(isp);
	struct isp_buffer *buf = kunit_kzalloc(test, sizeof(*buf), GFP_KERNEL);
	struct isp_buffer *submitted;
	unsigned int calls = 0;

	KUNIT_ASSERT_NOT_NULL(test, buf);
	isp->hw = &isp_test_t6040;
	fmt->version = 0x958;
	fmt->pixelformat = V4L2_PIX_FMT_P010;
	fmt->num_planes = 2;
	fmt->plane_size[0] = 1843200;
	fmt->plane_size[1] = 921600;
	INIT_LIST_HEAD(&isp->bufs_pending);
	INIT_LIST_HEAD(&isp->bufs_submitted);
	isp->cmd_virt = kunit_kzalloc(test, ISP_CMD_AREA_SIZE(0), GFP_KERNEL);
	isp->chan_bh = kunit_kzalloc(test, sizeof(*isp->chan_bh), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, isp->cmd_virt);
	KUNIT_ASSERT_NOT_NULL(test, isp->chan_bh);
	for (unsigned int i = 0; i < ISP_MAX_BUFFERS; i++) {
		isp->meta_surfs[i] = kunit_kzalloc(test, sizeof(struct isp_surf), GFP_KERNEL);
		KUNIT_ASSERT_NOT_NULL(test, isp->meta_surfs[i]);
		isp->meta_surfs[i]->submitted = true;
	}
	isp->vbq.drv_priv = isp;
	buf->vb.vb2_buf.vb2_queue = &isp->vbq;
	buf->surfs[0].iova = 0x20000000;
	set_bit(ISP_STATE_STREAMING, &isp->state);
	test->priv = &calls;
	kunit_activate_static_stub(test, ipc_chan_send, isp_test_buffer_ack);
	for (unsigned int format = 0; format < 2; format++) {
		fmt->pixelformat = format ? V4L2_PIX_FMT_NV12 : V4L2_PIX_FMT_P010;
		calls = 0;
		for (unsigned int i = 1; i <= 10000; i++) {
			/* Both lists empty, as after the last completion was dequeued. */
			isp_vb2_buf_queue(&buf->vb.vb2_buf);
			KUNIT_ASSERT_EQ(test, calls, i);
			if (!format)
				KUNIT_ASSERT_EQ(test, buf->tag, (u64)i);
			KUNIT_ASSERT_TRUE(test, list_empty(&isp->bufs_pending));
			submitted = list_first_entry(&isp->bufs_submitted, struct isp_buffer, link);
			KUNIT_ASSERT_PTR_EQ(test, submitted, buf);
			list_del(&buf->link);
		}
	}
}

/* The exposure report is found through the section table, never past it. */
static void isp_test_meta_exposure(struct kunit *test)
{
	static const struct apple_isp_hw hw = { .meta_exposure = true };
	static const struct apple_isp_hw hw_none = { };
	struct apple_isp *isp = isp_test_alloc(test);
	struct isp_surf meta = { .size = 0x2000 };
	u8 *virt = kunit_kzalloc(test, meta.size, GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, virt);
	meta.virt = virt;
	isp->hw = &hw;
	isp->frame_gain = 256;

	/* fourth table entry: the section at 0x1870 */
	put_unaligned_le32(0x1870, virt + 0x1c);
	put_unaligned_le32(32475, virt + 0x1870);
	put_unaligned_le16(0x0800, virt + 0x1874);
	put_unaligned_le16(3253, virt + 0x1876);
	isp_meta_read_exposure(isp, &meta);
	KUNIT_EXPECT_EQ(test, isp->frame_exposure_us, 32475);
	KUNIT_EXPECT_EQ(test, isp->frame_gain, 3253);

	/* A short header cannot supply the section-table entry. */
	put_unaligned_le16(700, virt + 0x1876);
	meta.size = 0x1f;
	isp_meta_read_exposure(isp, &meta);
	KUNIT_EXPECT_EQ(test, isp->frame_gain, 3253);
	meta.size = 0x2000;
	put_unaligned_le16(3253, virt + 0x1876);

	/* a section that would end past the buffer is ignored */
	put_unaligned_le32(meta.size - 4, virt + 0x1c);
	put_unaligned_le32(1000, virt + meta.size - 4);
	isp_meta_read_exposure(isp, &meta);
	KUNIT_EXPECT_EQ(test, isp->frame_gain, 3253);

	/* so is an unwritten section */
	put_unaligned_le32(0x1000, virt + 0x1c);
	isp_meta_read_exposure(isp, &meta);
	KUNIT_EXPECT_EQ(test, isp->frame_exposure_us, 32475);

	/* and firmware without the report */
	put_unaligned_le32(0x1870, virt + 0x1c);
	put_unaligned_le16(600, virt + 0x1876);
	isp->hw = &hw_none;
	isp_meta_read_exposure(isp, &meta);
	KUNIT_EXPECT_EQ(test, isp->frame_gain, 3253);
	isp->hw = &hw;
	isp_meta_read_exposure(isp, &meta);
	KUNIT_EXPECT_EQ(test, isp->frame_gain, 600);
}

/* Returned suspended buffers remain queued, but no longer outstanding. */
static void isp_test_suspended_return(struct kunit *test)
{
	struct apple_isp *isp = isp_test_alloc(test);
	struct apple_isp_hw hw = {};
	struct isp_surf surface = {};
	struct isp_channel chan = {};
	struct isp_buffer *buf;
	struct isp_buflist *bl;

	isp->hw = &hw;
	isp->fw_iova_mask = U64_MAX;
	spin_lock_init(&isp->buf_lock);
	INIT_LIST_HEAD(&isp->bufs_pending);
	INIT_LIST_HEAD(&isp->bufs_submitted);
	buf = kunit_kzalloc(test, sizeof(*buf), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, buf);
	buf->surfs[0].iova = 0x300000;
	list_add_tail(&buf->link, &isp->bufs_submitted);
	bl = kunit_kzalloc(test, sizeof(*bl) + sizeof(bl->buffers[0]), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, bl);
	bl->num_buffers = 1;
	bl->buffers[0].iovas[0] = buf->surfs[0].iova;
	bl->buffers[0].pool_type = CISP_POOL_TYPE_RENDERED;
	surface.iova = 0x1000;
	surface.virt = bl;
	surface.size = sizeof(*bl) + sizeof(bl->buffers[0]);
	isp->bt_surf = &surface;
	chan.req.arg0 = surface.iova;
	chan.req.arg1 = surface.size;
	set_bit(ISP_STATE_SLEEPING, &isp->state);
	KUNIT_EXPECT_EQ(test, ipc_bt_handle(isp, &chan), 0);
	KUNIT_EXPECT_TRUE(test, list_empty(&isp->bufs_submitted));
	KUNIT_EXPECT_PTR_EQ(test, isp->bufs_pending.next, &buf->link);
	KUNIT_EXPECT_EQ(test, isp->sequence, 0);
}

struct isp_test_wait {
	struct vb2_queue *queue;
	struct completion entered;
	struct completion exited;
	long remaining;
};

static int isp_test_queue_waiter(void *arg)
{
	struct isp_test_wait *w = arg;
	DEFINE_WAIT(wait);

	prepare_to_wait(&w->queue->done_wq, &wait, TASK_UNINTERRUPTIBLE);
	complete(&w->entered);
	w->remaining = schedule_timeout(5 * HZ);
	finish_wait(&w->queue->done_wq, &wait);
	complete(&w->exited);
	while (!kthread_should_stop())
		schedule_timeout_interruptible(HZ);
	return 0;
}

/* Use the real vb2 error wakeup, waitqueue and startup notification lock. */
static void isp_test_error_wakeup(struct kunit *test)
{
	struct apple_isp *isp = isp_test_alloc(test);
	struct isp_test_wait w = { .queue = &isp->vbq };
	struct task_struct *task;

	spin_lock_init(&isp->buf_lock);
	init_waitqueue_head(&isp->vbq.done_wq);
	isp->ipc_error = -EIO;
	apple_isp_video_error(isp);
	KUNIT_EXPECT_FALSE(test, isp->vbq.error);
	set_bit(ISP_STATE_STREAMING, &isp->state);
	isp->ipc_error = 0;
	apple_isp_video_error(isp);
	KUNIT_EXPECT_FALSE(test, isp->vbq.error);
	init_completion(&w.entered);
	init_completion(&w.exited);
	task = kthread_run(isp_test_queue_waiter, &w, "isp-test-wait");
	KUNIT_ASSERT_FALSE(test, IS_ERR(task));
	wait_for_completion(&w.entered);
	isp->ipc_error = -EIO;
	apple_isp_video_error(isp);
	wait_for_completion(&w.exited);
	kthread_stop(task);
	KUNIT_EXPECT_TRUE(test, isp->vbq.error);
	KUNIT_EXPECT_GT(test, w.remaining, 0L);
}

static void isp_test_exposure_control_gate(struct kunit *test)
{
	static const struct apple_isp_hw hw_none = { };
	static const struct apple_isp_hw hw = { .meta_exposure = true };
	struct apple_isp *isp = isp_test_alloc(test);

	v4l2_ctrl_handler_init(&isp->ctrl_handler, 3);
	isp->hw = &hw_none;
	isp_init_exposure_ctrls(isp);
	KUNIT_EXPECT_PTR_EQ(test, isp->gain, NULL);
	KUNIT_EXPECT_PTR_EQ(test, isp->exposure, NULL);
	isp->hw = &hw;
	isp_init_exposure_ctrls(isp);
	KUNIT_EXPECT_EQ(test, isp->ctrl_handler.error, 0);
	KUNIT_EXPECT_NOT_ERR_OR_NULL(test, isp->gain);
	KUNIT_EXPECT_NOT_ERR_OR_NULL(test, isp->exposure);
	if (isp->gain)
		KUNIT_EXPECT_EQ(test, isp->gain->flags &
			(V4L2_CTRL_FLAG_READ_ONLY | V4L2_CTRL_FLAG_VOLATILE),
			(u32)(V4L2_CTRL_FLAG_READ_ONLY | V4L2_CTRL_FLAG_VOLATILE));
	v4l2_ctrl_handler_free(&isp->ctrl_handler);
}

static void isp_test_card_name(struct kunit *test)
{
	struct apple_isp *isp = isp_test_alloc(test);
	char card[32];

	/* Older FaceTime HD Macs (and MacBook Neo) keep "FaceTime HD Camera". */
	apple_isp_format_card_name("Apple MacBook Air (13-inch, M2, 2022)",
				   false, card, sizeof(card));
	KUNIT_EXPECT_STREQ(test, card, "FaceTime HD Camera");

	apple_isp_format_card_name("Apple MacBook Neo (A18 Pro, 2026)",
				   false, card, sizeof(card));
	KUNIT_EXPECT_STREQ(test, card, "FaceTime HD Camera");

	/* Center Stage Macs derive "<Mac model> Camera" from DT root /model. */
	apple_isp_format_card_name("Apple MacBook Pro (14-inch, M5 Pro, 2026)",
				   true, card, sizeof(card));
	KUNIT_EXPECT_STREQ(test, card, "MacBook Pro Camera");

	apple_isp_format_card_name("Apple MacBook Air (13-inch, M4, 2025)",
				   true, card, sizeof(card));
	KUNIT_EXPECT_STREQ(test, card, "MacBook Air Camera");

	apple_isp_format_card_name("Apple iMac (24-inch, M4, 2024)",
				   true, card, sizeof(card));
	KUNIT_EXPECT_STREQ(test, card, "iMac Camera");

	/* Missing, empty, or over-long model falls back safely. */
	apple_isp_format_card_name(NULL, true, card, sizeof(card));
	KUNIT_EXPECT_STREQ(test, card, "FaceTime HD Camera");
	apple_isp_format_card_name("Apple ", true, card, sizeof(card));
	KUNIT_EXPECT_STREQ(test, card, "FaceTime HD Camera");
	apple_isp_format_card_name("Apple (2025)", true, card, sizeof(card));
	KUNIT_EXPECT_STREQ(test, card, "FaceTime HD Camera");
	apple_isp_format_card_name("Apple VeryLongModelNameThatExceedsCard",
				   true, card, sizeof(card));
	KUNIT_EXPECT_STREQ(test, card, "FaceTime HD Camera");

	/* Both DT apple,center-stage and detected IMX958 trigger Center Stage. */
	KUNIT_EXPECT_FALSE(test, apple_isp_is_center_stage(isp));
	isp->center_stage = true;
	KUNIT_EXPECT_TRUE(test, apple_isp_is_center_stage(isp));
	isp->center_stage = false;
	isp_get_current_format(isp)->version = 0x958;
	KUNIT_EXPECT_FALSE(test, apple_isp_is_center_stage(isp));
	isp->camera_detected = true;
	KUNIT_EXPECT_TRUE(test, apple_isp_is_center_stage(isp));
}

static void isp_test_select_preset_large_dims(struct kunit *test)
{
	struct apple_isp *isp = isp_test_alloc(test);
	struct isp_preset presets[] = {
		{ .index = 0, .output_dim = { 320, 180 } },
		{ .index = 1, .output_dim = { 640, 480 } },
		{ .index = 2, .output_dim = { 1280, 720 } },
	};

	isp->presets = presets;
	isp->num_presets = ARRAY_SIZE(presets);

	KUNIT_EXPECT_PTR_EQ(test, isp_select_preset(isp, 320, 180, V4L2_PIX_FMT_NV12),
			    &presets[0]);
	KUNIT_EXPECT_PTR_EQ(test, isp_select_preset(isp, 640, 480, V4L2_PIX_FMT_NV12),
			    &presets[1]);
	KUNIT_EXPECT_PTR_EQ(test, isp_select_preset(isp, 1280, 720, V4L2_PIX_FMT_NV12),
			    &presets[2]);

	/* U32_MAX must pick the largest preset, not wrap to -1 near 320x180. */
	KUNIT_EXPECT_PTR_EQ(test, isp_select_preset(isp, U32_MAX, U32_MAX, V4L2_PIX_FMT_NV12),
			    &presets[2]);
	/* Sum of two >0x40000000 deltas must not overflow signed int. */
	KUNIT_EXPECT_PTR_EQ(test, isp_select_preset(isp, 0x40000500U, 0x40000500U,
						    V4L2_PIX_FMT_NV12),
			    &presets[2]);
	/* Difference of 0x80000000 must not hit abs(INT_MIN) undefined behaviour. */
	KUNIT_EXPECT_PTR_EQ(test, isp_select_preset(isp, 0x80000000U + 320,
						    0x80000000U + 180, V4L2_PIX_FMT_NV12),
			    &presets[2]);
	KUNIT_EXPECT_PTR_EQ(test, isp_select_preset(isp, 0x80000000U + 1280,
						    0x80000000U + 720, V4L2_PIX_FMT_NV12),
			    &presets[2]);
}

static void isp_test_desk_view_queue(struct kunit *test)
{
	struct apple_isp *isp = isp_test_alloc(test);
	struct isp_format *main_fmt = isp_get_current_format(isp);
	struct isp_preset main_preset = { .output_dim = { 640, 480 } };
	unsigned int sizes[VB2_MAX_PLANES] = {};
	unsigned int nbuffers = VB2_MAX_FRAME, num_planes = 0;

	isp->dev = kunit_device_register(test, "apple-isp-desk-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, isp->dev);
	isp->hw = &isp_test_t6040;
	isp->has_desk_view = true;
	isp->desk_preset = (struct isp_preset){
		.index = 6,
		.input_dim = { 3040, 5760 },
		.crop_offset = { 240, 960 },
		.crop_size = { 2560, 1920 },
		.output_dim = { 1920, 1440 },
	};
	isp->frame_rate = 30;
	isp->desk_frame_rate = 25;

	KUNIT_ASSERT_EQ(test, isp_set_preset(isp, main_fmt, &main_preset,
					     V4L2_PIX_FMT_NV12), 0);
	KUNIT_ASSERT_EQ(test, isp_set_preset(isp, &isp->desk_fmt,
					     &isp->desk_preset,
					     V4L2_PIX_FMT_NV12), 0);
	KUNIT_ASSERT_EQ(test, isp_vb2_queue_init(isp), 0);
	KUNIT_ASSERT_EQ(test, isp_vb2_init_queue(isp, &isp->desk_vbq), 0);
	isp_test_import_slots(test, &isp->desk_vbq);

	/* Desk queue uses its own 1920x1440 NV12 format without touching main. */
	KUNIT_EXPECT_PTR_EQ(test, isp_get_queue_format(isp, &isp->vbq), main_fmt);
	KUNIT_EXPECT_PTR_EQ(test, isp_get_queue_format(isp, &isp->desk_vbq),
			    &isp->desk_fmt);
	KUNIT_EXPECT_PTR_EQ(test, isp_other_vbq(isp, &isp->vbq), &isp->desk_vbq);
	KUNIT_EXPECT_PTR_EQ(test, isp_other_vbq(isp, &isp->desk_vbq), &isp->vbq);

	KUNIT_ASSERT_EQ(test, isp_vb2_queue_setup(&isp->desk_vbq, &nbuffers,
						  &num_planes, sizes, NULL), 0);
	KUNIT_EXPECT_EQ(test, nbuffers, ISP_MAX_BUFFERS);
	KUNIT_EXPECT_EQ(test, num_planes, 1);
	KUNIT_EXPECT_EQ(test, sizes[0], 1920U * 1440U * 3U / 2U);
	KUNIT_EXPECT_EQ(test, main_fmt->total_size, (size_t)(640U * 480U * 3U / 2U));

	/* Active queue selects stream format/rate and excludes the other node. */
	isp->active_vbq = &isp->vbq;
	KUNIT_EXPECT_FALSE(test, isp_stream_is_desk(isp));
	KUNIT_EXPECT_PTR_EQ(test, isp_get_stream_format(isp), main_fmt);
	KUNIT_EXPECT_EQ(test, isp_get_stream_frame_rate(isp), 30U);
	KUNIT_EXPECT_EQ(test, isp_vb2_start_streaming(&isp->desk_vbq, 2), -EBUSY);

	isp->active_vbq = &isp->desk_vbq;
	KUNIT_EXPECT_TRUE(test, isp_stream_is_desk(isp));
	KUNIT_EXPECT_PTR_EQ(test, isp_get_stream_format(isp), &isp->desk_fmt);
	KUNIT_EXPECT_EQ(test, isp_get_stream_frame_rate(isp), 25U);
	KUNIT_EXPECT_EQ(test, isp_vb2_start_streaming(&isp->vbq, 2), -EBUSY);

	isp->active_vbq = NULL;
	vb2_queue_release(&isp->desk_vbq);
	vb2_queue_release(&isp->vbq);
}

static void isp_test_frame_rate_order(struct kunit *test)
{
	static const unsigned int expected[] = { 30, 25, 24, 20, 15, 60 };
	struct v4l2_fract tpf;

	KUNIT_ASSERT_EQ(test, isp_num_rates(60), ARRAY_SIZE(expected));
	for (unsigned int i = 0; i < ARRAY_SIZE(expected); i++)
		KUNIT_EXPECT_EQ(test, isp_rate_at(60, i), expected[i]);

	tpf = (struct v4l2_fract){ 1, 30 };
	KUNIT_EXPECT_EQ(test, isp_closest_frame_rate(&tpf, 60), 30U);
	tpf = (struct v4l2_fract){ 1, 60 };
	KUNIT_EXPECT_EQ(test, isp_closest_frame_rate(&tpf, 60), 60U);
}

static struct kunit_case isp_v4l2_test_cases[] = {
	KUNIT_CASE(isp_test_card_name),
	KUNIT_CASE(isp_test_meta_exposure),
	KUNIT_CASE(isp_test_exposure_control_gate),
	KUNIT_CASE(isp_test_imx958_last_lease_requeue),
	KUNIT_CASE(isp_test_p010_report_defers_completion),
	KUNIT_CASE(isp_test_p010_mode_selection),
	KUNIT_CASE(isp_test_select_preset_large_dims),
	KUNIT_CASE(isp_test_p010_format),
	KUNIT_CASE(isp_test_p010_admission),
	KUNIT_CASE(isp_test_p010_completion_identity),

	KUNIT_CASE(isp_test_suspended_return),
	KUNIT_CASE(isp_test_error_wakeup),
	KUNIT_CASE(isp_test_queue_init),
	KUNIT_CASE(isp_test_reqbufs_limit),
	KUNIT_CASE(isp_test_create_bufs_limit),
	KUNIT_CASE(isp_test_desk_view_queue),
	KUNIT_CASE(isp_test_frame_rate_order),
	{}
};

static struct kunit_suite isp_v4l2_test_suite = {
	.name = "apple-isp-v4l2",
	.test_cases = isp_v4l2_test_cases,
};

kunit_test_suite(isp_v4l2_test_suite);
