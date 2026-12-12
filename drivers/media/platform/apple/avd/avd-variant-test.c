// SPDX-License-Identifier: GPL-2.0-only
/* Included by avd-drv.c for its OF table and file operations. */
#include <kunit/test.h>
#include <linux/anon_inodes.h>
#include <linux/file.h>

static void avd_t8112_of_variant(struct kunit *test)
{
	static const char compatible[] = "apple,t8112-avd";
	struct property prop = {
		.name = "compatible",
		.length = sizeof(compatible),
		.value = (void *)compatible,
	};
	struct device_node node = { .properties = &prop };
	const struct of_device_id *match;
	const struct avd_variant *variant;

	match = of_match_node(avd_of_match, &node);
	KUNIT_ASSERT_NOT_NULL(test, match);
	variant = match->data;
	KUNIT_ASSERT_NOT_NULL(test, variant);

	/* Both stubs use the same independently supplied decoder image. */
	KUNIT_EXPECT_STREQ(test, variant->fw_name, "apple/avd-fw-v3-t1.bin");
	KUNIT_EXPECT_NULL(test, variant->fw_name_fallback);
	KUNIT_EXPECT_NULL(test, variant->apple);
	KUNIT_EXPECT_PTR_EQ(test, variant->configure_stream, &t8112_configure_stream);
	KUNIT_EXPECT_EQ(test, variant->revision, 4);
	KUNIT_EXPECT_EQ(test, variant->quirks, (u32)AVD_QUIRK_LSR);
	KUNIT_EXPECT_EQ(test, variant->capabilities,
			(u32)(AVD_CAPABILITY_H264 | AVD_CAPABILITY_HEVC | AVD_CAPABILITY_VP9));
}

static void avd_t8132_of_variant(struct kunit *test)
{
	static const char compatible[] = "apple,t8132-avd";
	struct property prop = {
		.name = "compatible",
		.length = sizeof(compatible),
		.value = (void *)compatible,
	};
	struct device_node node = { .properties = &prop };
	const struct of_device_id *match;
	const struct avd_variant *variant;

	match = of_match_node(avd_of_match, &node);
	KUNIT_ASSERT_NOT_NULL(test, match);
	variant = match->data;
	KUNIT_ASSERT_NOT_NULL(test, variant);

	KUNIT_EXPECT_STREQ(test, variant->fw_name, "apple/avd-fw-v5-t1.bin");
	KUNIT_EXPECT_NULL(test, variant->fw_name_fallback);
	KUNIT_EXPECT_EQ(test, variant->fifo_slots, 15U);
	KUNIT_EXPECT_TRUE(test, variant->interchange);
}

static void avd_dma_mask_open_lsr(struct kunit *test)
{
	struct iommu_domain dart32 = {
		.geometry = {
			.aperture_end = DMA_BIT_MASK(32),
			.force_aperture = true,
		},
	};
	struct iommu_domain dart36 = {
		.geometry = {
			.aperture_end = DMA_BIT_MASK(36),
			.force_aperture = true,
		},
	};
	struct iommu_domain dart42 = {
		.geometry = {
			.aperture_end = DMA_BIT_MASK(42),
			.force_aperture = true,
		},
	};

	KUNIT_EXPECT_EQ(test, AVD_LSR_COMP_ADDR_BITS, 39U);
	KUNIT_EXPECT_EQ(test, AVD_LSR_ADDR_BITS, 40U);
	KUNIT_EXPECT_EQ(test, avd_dma_mask(&avd_t8103_variant, false, NULL),
			DMA_BIT_MASK(39));
	KUNIT_EXPECT_EQ(test, avd_dma_mask(&avd_t6000_variant, false, NULL),
			DMA_BIT_MASK(39));
	KUNIT_EXPECT_EQ(test, avd_dma_mask(&avd_t8112_variant, false, NULL),
			DMA_BIT_MASK(39));
	/* DART aperture narrows below 39 bits (T8103 32-bit, T8112 36-bit). */
	KUNIT_EXPECT_EQ(test, avd_dma_mask(&avd_t8103_variant, false, &dart32),
			DMA_BIT_MASK(32));
	KUNIT_EXPECT_EQ(test, avd_dma_mask(&avd_t8112_variant, false, &dart36),
			DMA_BIT_MASK(36));
	/* A wider 42-bit DART stays clamped by the 39-bit LSR plane encoding. */
	KUNIT_EXPECT_EQ(test, avd_dma_mask(&avd_t6000_variant, false, &dart42),
			DMA_BIT_MASK(39));
}

static void avd_dma_mask_open_non_lsr(struct kunit *test)
{
	struct iommu_domain dart42 = {
		.geometry = {
			.aperture_end = DMA_BIT_MASK(42),
			.force_aperture = true,
		},
	};
	struct iommu_domain dart48 = {
		.geometry = {
			.aperture_end = DMA_BIT_MASK(48),
			.force_aperture = true,
		},
	};
	struct iommu_domain empty = {
		.geometry = {
			.aperture_end = 0,
			.force_aperture = true,
		},
	};

	KUNIT_EXPECT_EQ(test, AVD_CODED_DATA_ADDR_BITS, 45U);
	/* AVD_OP_CODED_DATA_ADDR has 13 high bits above the 32-bit low word. */
	KUNIT_EXPECT_EQ(test, avd_dma_mask(&avd_t6020_variant, false, NULL),
			DMA_BIT_MASK(45));
	KUNIT_EXPECT_EQ(test, avd_dma_mask(&avd_t8122_variant, false, &dart42),
			DMA_BIT_MASK(42));
	KUNIT_EXPECT_EQ(test, avd_dma_mask(&avd_t6040_variant, false, &dart42),
			DMA_BIT_MASK(42));
	KUNIT_EXPECT_EQ(test, avd_dma_mask(&avd_t8152_variant, false, &dart42),
			DMA_BIT_MASK(42));
	KUNIT_EXPECT_EQ(test, avd_dma_mask(&avd_t8142_variant, false, &dart48),
			DMA_BIT_MASK(45));
	KUNIT_EXPECT_EQ(test, avd_dma_mask(&avd_t8142_variant, false, &empty), 0ULL);
}

static void avd_dma_mask_apple_backend(struct kunit *test)
{
	struct iommu_domain dart42 = {
		.geometry = {
			.aperture_end = DMA_BIT_MASK(42),
			.force_aperture = true,
		},
	};
	struct iommu_domain no_aperture = {
		.geometry = {
			.aperture_end = DMA_BIT_MASK(42),
			.force_aperture = false,
		},
	};
	struct avd_apple_hw hw_narrow = { .dma_addr_bits = 39 };
	struct avd_apple_hw hw_wide = { .dma_addr_bits = 48 };
	struct avd_apple_hw hw_invalid = { .dma_addr_bits = 65 };
	struct avd_variant var_narrow = { .apple = &hw_narrow };
	struct avd_variant var_wide = { .apple = &hw_wide };
	struct avd_variant var_invalid = { .apple = &hw_invalid };

	/* Borage has no narrower wire limit; it derives 42 bits from dart-avd0. */
	KUNIT_EXPECT_EQ(test, avd_dma_mask(&avd_t6040_variant, true, &dart42),
			DMA_BIT_MASK(42));
	KUNIT_EXPECT_EQ(test, avd_dma_mask(&avd_t6041_variant, true, &dart42),
			DMA_BIT_MASK(42));
	/* Never guess a width when neither the protocol nor the IOMMU gives one. */
	KUNIT_EXPECT_EQ(test, avd_dma_mask(&avd_t6040_variant, true, NULL), 0ULL);
	KUNIT_EXPECT_EQ(test, avd_dma_mask(&avd_t6040_variant, true, &no_aperture),
			0ULL);
	/* Explicit protocol width narrows against DART aperture and rejects >64. */
	KUNIT_EXPECT_EQ(test, avd_dma_mask(&var_narrow, true, &dart42),
			DMA_BIT_MASK(39));
	KUNIT_EXPECT_EQ(test, avd_dma_mask(&var_wide, true, &dart42),
			DMA_BIT_MASK(42));
	KUNIT_EXPECT_EQ(test, avd_dma_mask(&var_wide, true, NULL),
			DMA_BIT_MASK(48));
	KUNIT_EXPECT_EQ(test, avd_dma_mask(&var_invalid, true, &dart42), 0ULL);
}

static void avd_inst_addressability(struct kunit *test)
{
	struct avd_segment *seg;
	struct avd_dev *dev;
	struct avd_ctx *ctx;
	u32 offsets[4] = { 0, 0x80, 0x100, 0x180 };
	u32 zero_offsets[4] = { 0, 0, 0, 0 };
	dma_addr_t max_comp = (DMA_BIT_MASK(AVD_LSR_COMP_ADDR_BITS) & ~0x7fULL) - 0x180;
	dma_addr_t max_lsr = DMA_BIT_MASK(AVD_LSR_ADDR_BITS) & ~0xffULL;
	dma_addr_t max_coded = DMA_BIT_MASK(AVD_CODED_DATA_ADDR_BITS);

	seg = kunit_kzalloc(test, sizeof(*seg), GFP_KERNEL);
	dev = kunit_kzalloc(test, sizeof(*dev), GFP_KERNEL);
	ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, seg);
	KUNIT_ASSERT_NOT_NULL(test, dev);
	KUNIT_ASSERT_NOT_NULL(test, ctx);
	dev->variant = &avd_t8112_variant;
	ctx->dev = dev;
	ctx->job.segments = seg;
	ctx->job.max = 1;

	/* LSR compressed-plane boundary: 39 bits round-trips, bit 39 overflows. */
	push_comp(ctx, max_comp, offsets);
	KUNIT_EXPECT_FALSE(test, ctx->job.overflow);
	KUNIT_EXPECT_EQ(test, seg->num, 4U);
	KUNIT_EXPECT_EQ(test, seg->instructions[3], U32_MAX);

	seg->num = 0;
	push_comp(ctx, BIT_ULL(AVD_LSR_COMP_ADDR_BITS), zero_offsets);
	KUNIT_EXPECT_TRUE(test, ctx->job.overflow);

	/* LSR instruction-stream boundary: 40 bits round-trips, bit 40 overflows. */
	ctx->job.overflow = false;
	seg->num = 0;
	push_address(ctx, max_lsr);
	KUNIT_EXPECT_FALSE(test, ctx->job.overflow);
	KUNIT_EXPECT_EQ(test, seg->num, 1U);
	KUNIT_EXPECT_EQ(test, seg->instructions[0], U32_MAX);

	seg->num = 0;
	push_address(ctx, BIT_ULL(AVD_LSR_ADDR_BITS));
	KUNIT_EXPECT_TRUE(test, ctx->job.overflow);

	/* Coded bitstream boundary (LSR and non-LSR): 45 bits fits, bit 45 overflows. */
	dev->variant = &avd_t8122_variant;
	ctx->job.overflow = false;
	seg->num = 0;
	push_coded_data(ctx, max_coded, AVD_OP_CODED_DATA_FLAG0(1));
	KUNIT_EXPECT_FALSE(test, ctx->job.overflow);
	KUNIT_EXPECT_EQ(test, seg->num, 2U);
	{
		u32 expected = AVD_OP_CODED_DATA | AVD_OP_CODED_DATA_FLAG0(1) |
			       AVD_OP_CODED_DATA_ADDR(0x1fff);

		KUNIT_EXPECT_EQ(test, seg->instructions[0], expected);
	}
	KUNIT_EXPECT_EQ(test, seg->instructions[1], U32_MAX);

	seg->num = 0;
	push_coded_data(ctx, BIT_ULL(AVD_CODED_DATA_ADDR_BITS), 0);
	KUNIT_EXPECT_TRUE(test, ctx->job.overflow);

	/* Non-LSR two-word address encoding carries full 64-bit addresses. */
	ctx->job.overflow = false;
	seg->num = 0;
	push_address(ctx, 0x123456789abcdef0ULL);
	KUNIT_EXPECT_FALSE(test, ctx->job.overflow);
	KUNIT_EXPECT_EQ(test, seg->num, 2U);
	KUNIT_EXPECT_EQ(test, seg->instructions[0], 0x9abcdef0U);
	KUNIT_EXPECT_EQ(test, seg->instructions[1], 0x12345678U);
}

static void avd_interchange_variants(struct kunit *test)
{
	static const char compatible[] = "apple,t8122-avd";
	struct property prop = {
		.name = "compatible",
		.length = sizeof(compatible),
		.value = (void *)compatible,
	};
	struct device_node node = { .properties = &prop };
	const struct of_device_id *match;
	const struct avd_variant *variant;

	match = of_match_node(avd_of_match, &node);
	KUNIT_ASSERT_NOT_NULL(test, match);
	variant = match->data;
	KUNIT_ASSERT_NOT_NULL(test, variant);
	KUNIT_EXPECT_TRUE(test, variant->interchange);

	KUNIT_EXPECT_TRUE(test, avd_t8122_variant.interchange);
	KUNIT_EXPECT_TRUE(test, avd_t8142_variant.interchange);
	KUNIT_EXPECT_FALSE(test, avd_t8103_variant.interchange);
	KUNIT_EXPECT_FALSE(test, avd_t8112_variant.interchange);
	KUNIT_EXPECT_TRUE(test, avd_t8132_variant.interchange);
}

static struct kunit_case avd_variant_cases[] = {
	KUNIT_CASE(avd_t8112_of_variant),
	KUNIT_CASE(avd_t8132_of_variant),
	KUNIT_CASE(avd_dma_mask_open_lsr),
	KUNIT_CASE(avd_dma_mask_open_non_lsr),
	KUNIT_CASE(avd_dma_mask_apple_backend),
	KUNIT_CASE(avd_inst_addressability),
	KUNIT_CASE(avd_interchange_variants),
	{}
};

static struct kunit_suite avd_variant_suite = {
	.name = "apple-avd-variant",
	.test_cases = avd_variant_cases,
};

static void avd_request_admission(struct kunit *test)
{
	struct media_request req = {};
	struct avd_dev *avd;

	avd = kunit_kzalloc(test, sizeof(*avd), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, avd);
	mutex_init(&avd->mdev.req_queue_mutex);
	INIT_LIST_HEAD(&req.objects);
	spin_lock_init(&req.lock);
	req.mdev = &avd->mdev;

	guard(mutex)(&avd->mdev.req_queue_mutex);
	KUNIT_EXPECT_EQ(test, avd_request_validate(&req), -ENODEV);
	avd->ready = true;
	KUNIT_EXPECT_EQ(test, avd_request_validate(&req), -ENOENT);
	avd->ready = false;
	KUNIT_EXPECT_EQ(test, avd_request_validate(&req), -ENODEV);
}

KUNIT_DEFINE_ACTION_WRAPPER(avd_test_m2m_release, v4l2_m2m_release,
			    struct v4l2_m2m_dev *);

static void avd_disconnected_file_release(struct kunit *test)
{
	static const struct avd_coded_fmt_desc fmt = {};
	struct v4l2_m2m_ctx *m2m_ctx;
	struct file file = {};
	struct avd_dev *avd;
	struct avd_ctx *ctx;
	int ret;

	avd = kunit_kzalloc(test, sizeof(*avd), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, avd);
	mutex_init(&avd->mdev.req_queue_mutex);
	mutex_init(&avd->vdev_lock);
	mutex_init(&avd->queue_mutex);
	INIT_LIST_HEAD(&avd->contexts);
	spin_lock_init(&avd->vdev.fh_lock);
	INIT_LIST_HEAD(&avd->vdev.fh_list);
	avd->vdev.prio = &avd->v4l2_dev.prio;
	avd->m2m_dev = v4l2_m2m_init(&avd_m2m_ops);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, avd->m2m_dev);
	ret = kunit_add_action_or_reset(test, avd_test_m2m_release, avd->m2m_dev);
	KUNIT_ASSERT_EQ(test, ret, 0);

	/* release() owns ctx. There is no platform device or hardware here. */
	ctx = kzalloc_obj(*ctx);
	KUNIT_ASSERT_NOT_NULL(test, ctx);
	ctx->dev = avd;
	ctx->coded_fmt_desc = &fmt;
	m2m_ctx = v4l2_m2m_ctx_init(avd->m2m_dev, ctx, avd_m2m_queue_init);
	if (IS_ERR(m2m_ctx)) {
		kfree(ctx);
		KUNIT_FAIL(test, "queue init failed: %ld", PTR_ERR(m2m_ctx));
		return;
	}

	v4l2_fh_init(&ctx->fh, &avd->vdev);
	ctx->fh.m2m_ctx = m2m_ctx;
	v4l2_fh_add(&ctx->fh, &file);
	avd_queue_add_ctx(ctx);

	/* State handed to the last close after remove drained an idle file. */
	list_del_init(&ctx->queue_node);
	vb2_queue_release(v4l2_m2m_get_dst_vq(m2m_ctx));
	vb2_queue_release(v4l2_m2m_get_src_vq(m2m_ctx));
	guard(mutex)(&avd->mdev.req_queue_mutex);
	KUNIT_EXPECT_EQ(test, avd_release(&file), 0);
	KUNIT_EXPECT_NULL(test, file.private_data);
	KUNIT_EXPECT_TRUE(test, list_empty(&avd->vdev.fh_list));
}

static void avd_event_poll_disconnect(struct kunit *test)
{
	static const struct file_operations fops = {};
	struct v4l2_fh fh = {};
	struct poll_wqueues wait;
	struct vb2_queue *src;
	struct file *file;
	/* Serialize poll and disconnect as in the driver. */
	struct mutex lock;

	fh.vdev = kunit_kzalloc(test, sizeof(*fh.vdev), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, fh.vdev);
	fh.m2m_ctx = kunit_kzalloc(test, sizeof(*fh.m2m_ctx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, fh.m2m_ctx);
	mutex_init(&lock);
	fh.vdev->lock = &lock;
	src = v4l2_m2m_get_src_vq(fh.m2m_ctx);
	init_waitqueue_head(&src->done_wq);
	init_waitqueue_head(&v4l2_m2m_get_dst_vq(fh.m2m_ctx)->done_wq);
	init_waitqueue_head(&fh.wait);
	file = anon_inode_getfile("avd-poll", &fops, &fh, O_RDONLY);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, file);

	set_bit(V4L2_FL_REGISTERED, &fh.vdev->flags);
	poll_initwait(&wait);
	wait.pt._key = EPOLLPRI;
	KUNIT_EXPECT_EQ(test, avd_fops.poll(file, &wait.pt), 0);
	clear_bit(V4L2_FL_REGISTERED, &fh.vdev->flags);
	vb2_queue_error(src);
	KUNIT_EXPECT_TRUE(test, wait.triggered);
	poll_freewait(&wait);

	/* A new poll arrives after the disconnect wakeup. */
	poll_initwait(&wait);
	wait.pt._key = EPOLLPRI;
	KUNIT_EXPECT_EQ(test, avd_fops.poll(file, &wait.pt), EPOLLHUP | EPOLLERR);
	poll_freewait(&wait);
	fput(file);
}

static struct kunit_case avd_lifetime_cases[] = {
	KUNIT_CASE(avd_disconnected_file_release),
	KUNIT_CASE(avd_event_poll_disconnect),
	KUNIT_CASE(avd_request_admission),
	{}
};

static struct kunit_suite avd_lifetime_suite = {
	.name = "apple-avd-lifetime",
	.test_cases = avd_lifetime_cases,
};

kunit_test_suites(&avd_variant_suite, &avd_lifetime_suite);
