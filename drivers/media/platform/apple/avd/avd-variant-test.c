// SPDX-License-Identifier: GPL-2.0-only
/* Included by avd-drv.c to use the same OF table as avd_probe(). */
#include <kunit/test.h>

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

static struct kunit_case avd_variant_cases[] = {
	KUNIT_CASE(avd_t8112_of_variant),
	KUNIT_CASE(avd_dma_mask_open_lsr),
	KUNIT_CASE(avd_dma_mask_open_non_lsr),
	KUNIT_CASE(avd_dma_mask_apple_backend),
	KUNIT_CASE(avd_inst_addressability),
	{}
};

static struct kunit_suite avd_variant_suite = {
	.name = "apple-avd-variant",
	.test_cases = avd_variant_cases,
};

kunit_test_suite(avd_variant_suite);
