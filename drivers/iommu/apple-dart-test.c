// SPDX-License-Identifier: GPL-2.0-only
/* Included by apple-dart.c to exercise domain and command lifecycles. */
#include <kunit/device.h>
#include <kunit/static_stub.h>
#include <kunit/test.h>
#include <linux/vmalloc.h>

struct apple_dart_test_window {
	const char *soc;
	u32 ias;
	u32 sid;
	u64 base;
	u64 size;
};

/* PARAMS read back from a window that is not a DART must not probe. */
static void apple_dart_test_topology(struct kunit *test)
{
	/* T8112 DARTs: 16 KiB pages, 36-bit address space, 16 streams. */
	KUNIT_EXPECT_TRUE(test, apple_dart_topology_valid(SZ_16K, 36, 36, 16));
	/* T6020 PCIe-C fixed topology and the T8020 32-bit IOVA. */
	KUNIT_EXPECT_TRUE(test, apple_dart_topology_valid(SZ_16K, 42, 42, 64));
	KUNIT_EXPECT_TRUE(test, apple_dart_topology_valid(SZ_4K, 32, 36, 16));
	/* A zero address width would make DMA_BIT_MASK(0). */
	KUNIT_EXPECT_FALSE(test, apple_dart_topology_valid(SZ_16K, 0, 36, 16));
	KUNIT_EXPECT_FALSE(test, apple_dart_topology_valid(SZ_16K, 36, 0, 16));
	KUNIT_EXPECT_FALSE(test, apple_dart_topology_valid(SZ_16K, 65, 36, 16));
	KUNIT_EXPECT_FALSE(test, apple_dart_topology_valid(SZ_16K, 36, 36, 0));
	/* A page shift of 0 reads as a 1-byte page. */
	KUNIT_EXPECT_FALSE(test, apple_dart_topology_valid(1, 36, 36, 16));
	KUNIT_EXPECT_FALSE(test, apple_dart_topology_valid(SZ_64K, 36, 36, 16));
	KUNIT_EXPECT_FALSE(test, apple_dart_topology_valid(0, 0, 0, 0));
}

static void apple_dart_test_iommu_specifiers(struct kunit *test)
{
	static const struct apple_dart_test_window windows[] = {
		{ "t6000", 32, 0, 0, 0xfc000000 },
		{ "t6020", 42, 5, 0x10000000000, 0x1000000000 },
		{ "t8112", 36, 5, 0x800000000, 0x7ffff0000 },
	};
	struct device *dev;
	int i;

	dev = kunit_device_register(test, "apple-dart-window-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);

	for (i = 0; i < ARRAY_SIZE(windows); i++) {
		const struct apple_dart_test_window *window = &windows[i];
		struct of_phandle_args args = { .args_count = 1 };
		struct apple_dart *dart;
		dma_addr_t dma_min;
		dma_addr_t dma_max;
		int ret;

		dart = kunit_kzalloc(test, sizeof(*dart), GFP_KERNEL);
		KUNIT_ASSERT_NOT_NULL(test, dart);
		dart->ias = window->ias;
		dart->pgsize = SZ_16K;
		dart->dma_min = window->base;
		dart->dma_max = window->base + window->size - 1;

		args.args[0] = window->sid;
		ret = apple_dart_parse_dma_window(dev, dart, &args,
						  &dma_min, &dma_max);
		KUNIT_ASSERT_EQ_MSG(test, ret, 0, "%s legacy specifier",
				    window->soc);
		KUNIT_EXPECT_EQ_MSG(test, dma_min, (dma_addr_t)window->base,
				    "%s legacy window start", window->soc);
		KUNIT_EXPECT_EQ_MSG(test, dma_max,
				    (dma_addr_t)(window->base + window->size - 1),
				    "%s legacy window end", window->soc);

		dart->dma_min = 0;
		dart->dma_max = DMA_BIT_MASK(dart->ias);
		args.args_count = 5;
		args.args[1] = upper_32_bits(window->base);
		args.args[2] = lower_32_bits(window->base);
		args.args[3] = upper_32_bits(window->size);
		args.args[4] = lower_32_bits(window->size);
		ret = apple_dart_parse_dma_window(dev, dart, &args,
						  &dma_min, &dma_max);
		KUNIT_ASSERT_EQ_MSG(test, ret, 0, "%s 5-cell specifier",
				    window->soc);
		KUNIT_EXPECT_EQ_MSG(test, dma_min, (dma_addr_t)window->base,
				    "%s 5-cell window start", window->soc);
		KUNIT_EXPECT_EQ_MSG(test, dma_max,
				    (dma_addr_t)(window->base + window->size - 1),
				    "%s 5-cell window end", window->soc);
	}
}

static void apple_dart_test_consumer_window(struct kunit *test)
{
	__be32 value[] = { cpu_to_be32(0x100), 0, cpu_to_be32(0x10), 0 };
	struct property property = {
		.name = "apple,dma-range",
		.length = sizeof(value),
		.value = value,
	};
	struct device_node node = { .properties = &property };
	struct of_phandle_args args = { .args_count = 1 };
	struct apple_dart *dart;
	struct device *dev;
	dma_addr_t dma_min, dma_max;
	int i, ret;

	dev = kunit_device_register(test, "apple-dart-consumer-window-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	dart = kunit_kzalloc(test, sizeof(*dart), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dart);
	dart->ias = 36;
	dart->pgsize = SZ_16K;
	dev->of_node = &node;

	/*
	 * On a 36-bit DART the 1 TiB scanout alias lies above the translated
	 * bits. It survives both DART defaults, but only inside each stream's
	 * own window: the second DART excludes its top 64 KiB, so the shared
	 * aperture must too.
	 */
	for (i = 0; i < 2; i++) {
		dart->dma_min = i ? 0 : 0x10000000000;
		dart->dma_max = i ? 0xffffeffff : 0x10fffffffff;
		ret = apple_dart_parse_dma_window(dev, dart, &args,
						  &dma_min, &dma_max);
		KUNIT_EXPECT_EQ(test, ret, 0);
		KUNIT_EXPECT_EQ(test, dma_min, (dma_addr_t)0x10000000000);
		KUNIT_EXPECT_EQ(test, dma_max,
				(dma_addr_t)(i ? 0x10ffffeffff : 0x10fffffffff));
	}

	/* A five-cell stream window narrows the consumer aperture the same way. */
	args.args_count = 5;
	args.args[3] = 0xf;
	args.args[4] = 0xffff0000;
	ret = apple_dart_parse_dma_window(dev, dart, &args, &dma_min, &dma_max);
	KUNIT_EXPECT_EQ(test, ret, 0);
	KUNIT_EXPECT_EQ(test, dma_min, (dma_addr_t)0x10000000000);
	KUNIT_EXPECT_EQ(test, dma_max, (dma_addr_t)0x10ffffeffff);

	/* An override must not make a malformed stream specifier acceptable. */
	args.args[3] = 0;
	args.args[4] = 0;
	KUNIT_EXPECT_EQ(test, apple_dart_parse_dma_window(dev, dart, &args,
							 &dma_min, &dma_max), -EINVAL);

	/* PIODMA is a different consumer of the same external display DART. */
	dev->of_node = NULL;
	args.args_count = 1;
	args.args[0] = 4;
	ret = apple_dart_parse_dma_window(dev, dart, &args, &dma_min, &dma_max);
	KUNIT_EXPECT_EQ(test, ret, 0);
	KUNIT_EXPECT_EQ(test, dma_min, (dma_addr_t)0);
	KUNIT_EXPECT_EQ(test, dma_max, (dma_addr_t)0xffffeffff);
}

/*
 * The T8122 display DARTs translate 42 bits, so the 1 TiB scanout window is no
 * alias there: it is disjoint from a low window on the DART, and a DART that
 * serves both must have none, with each consumer naming its own.
 */
static void apple_dart_test_t8122_consumer_window(struct kunit *test)
{
	static const struct {
		u64 dart_min, dart_max, base, size;
		int ret;
		u64 min, max;
	} windows[] = {
		/* Scanout: the panel's DART, the external one with a low window. */
		{ 0x10000000000, 0x10fffffffff, 0x10000000000, 0x1000000000,
		  0, 0x10000000000, 0x10fffffffff },
		{ 0, 0xffffeffff, 0x10000000000, 0x1000000000, -EINVAL },
		/* The external DART without one: scanout, then PIODMA. */
		{ 0, DMA_BIT_MASK(42), 0x10000000000, 0x1000000000,
		  0, 0x10000000000, 0x10fffffffff },
		{ 0, DMA_BIT_MASK(42), 0, 0xfffff0000, 0, 0, 0xffffeffff },
	};
	__be64 value[2];
	struct property property = {
		.name = "apple,dma-range",
		.length = sizeof(value),
		.value = value,
	};
	struct device_node node = { .properties = &property };
	struct of_phandle_args args = { .args_count = 1 };
	struct apple_dart *dart;
	struct device *dev;
	dma_addr_t dma_min, dma_max;
	int i;

	dev = kunit_device_register(test, "apple-dart-t8122-window-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	dart = kunit_kzalloc(test, sizeof(*dart), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dart);
	dart->ias = 42;
	dart->pgsize = SZ_16K;
	dev->of_node = &node;

	for (i = 0; i < ARRAY_SIZE(windows); i++) {
		value[0] = cpu_to_be64(windows[i].base);
		value[1] = cpu_to_be64(windows[i].size);
		dart->dma_min = windows[i].dart_min;
		dart->dma_max = windows[i].dart_max;
		KUNIT_EXPECT_EQ_MSG(test, apple_dart_parse_dma_window(dev, dart, &args, &dma_min,
								      &dma_max),
				    windows[i].ret, "window %d", i);
		if (windows[i].ret)
			continue;
		KUNIT_EXPECT_EQ_MSG(test, dma_min, (dma_addr_t)windows[i].min, "window %d", i);
		KUNIT_EXPECT_EQ_MSG(test, dma_max, (dma_addr_t)windows[i].max, "window %d", i);
	}
	dev->of_node = NULL;
}

static void apple_dart_test_disjoint_consumer_window(struct kunit *test)
{
	/* 2 GiB at the 1 TiB alias; its low bits start at 2 GiB. */
	__be64 value[] = { cpu_to_be64(0x10080000000), cpu_to_be64(SZ_2G) };
	struct property property = {
		.name = "apple,dma-range",
		.length = sizeof(value),
		.value = value,
	};
	struct device_node node = { .properties = &property };
	struct of_phandle_args args = { .args_count = 1 };
	struct apple_dart *dart;
	struct device *dev;
	dma_addr_t dma_min, dma_max;

	dev = kunit_device_register(test, "apple-dart-disjoint-window-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	dart = kunit_kzalloc(test, sizeof(*dart), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dart);
	dart->ias = 36;
	dart->pgsize = SZ_16K;
	dev->of_node = &node;

	/* The stream's window ends where the consumer's low bits begin. */
	dart->dma_min = 0;
	dart->dma_max = SZ_2G - 1;
	KUNIT_EXPECT_EQ(test, apple_dart_parse_dma_window(dev, dart, &args,
							 &dma_min, &dma_max), -EINVAL);

	/* The same holds for a stream window given by a five-cell specifier. */
	dart->dma_max = DMA_BIT_MASK(dart->ias);
	args.args_count = 5;
	args.args[1] = 0x100;
	args.args[2] = 0;
	args.args[3] = 0;
	args.args[4] = 0x80000000;
	KUNIT_EXPECT_EQ(test, apple_dart_parse_dma_window(dev, dart, &args,
							 &dma_min, &dma_max), -EINVAL);

	/* One page of overlap is enough, and only that page is returned. */
	args.args[4] = 0x80004000;
	KUNIT_EXPECT_EQ(test, apple_dart_parse_dma_window(dev, dart, &args,
							 &dma_min, &dma_max), 0);
	KUNIT_EXPECT_EQ(test, dma_min, (dma_addr_t)0x10080000000);
	KUNIT_EXPECT_EQ(test, dma_max, (dma_addr_t)0x10080003fff);
	dev->of_node = NULL;
}

static void apple_dart_test_invalid_consumer_window(struct kunit *test)
{
	static const struct {
		u64 base, size;
	} windows[] = {
		{ 0, 0 },
		{ U64_MAX - SZ_16K + 1, 2 * SZ_16K },
		{ 1, SZ_16K },
		{ 0, SZ_16K + 1 },
		{ 0, BIT_ULL(37) },
	};
	__be64 value[2];
	struct property property = {
		.name = "apple,dma-range",
		.length = sizeof(value),
		.value = value,
	};
	struct device_node node = { .properties = &property };
	struct of_phandle_args args = { .args_count = 1 };
	struct apple_dart *dart;
	struct device *dev;
	dma_addr_t dma_min, dma_max;
	int i;

	dev = kunit_device_register(test, "apple-dart-invalid-window-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	dart = kunit_kzalloc(test, sizeof(*dart), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dart);
	dart->ias = 36;
	dart->pgsize = SZ_16K;
	dev->of_node = &node;
	for (i = 0; i < ARRAY_SIZE(windows); i++) {
		value[0] = cpu_to_be64(windows[i].base);
		value[1] = cpu_to_be64(windows[i].size);
		KUNIT_EXPECT_EQ(test, apple_dart_parse_dma_window(dev, dart, &args,
							 &dma_min, &dma_max), -EINVAL);
	}
	property.length = sizeof(__be32);
	KUNIT_EXPECT_LT(test, apple_dart_parse_dma_window(dev, dart, &args,
							 &dma_min, &dma_max), 0);
	dev->of_node = NULL;
}

static void apple_dart_test_before_attach(struct kunit *test)
{
	struct apple_dart_master_cfg master = {};
	struct apple_dart_domain *domain;
	struct apple_dart *dart;
	struct io_pgtable_ops *ops;
	size_t mapped = 0;
	int ret;

	dart = kunit_kzalloc(test, sizeof(*dart), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dart);
	domain = kunit_kzalloc(test, sizeof(*domain), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, domain);
	dart->dev = kunit_device_register(test, "apple-dart-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dart->dev);
	dart->hw = &apple_dart_hw_t8103;
	dart->pgsize = PAGE_SIZE;
	dart->ias = 32;
	dart->oas = 36;
	dart->dma_max = DMA_BIT_MASK(32);
	dart->num_streams = 16;
	dart->locked = true;
	dart->regs = (__force void __iomem *)kunit_kzalloc(test, SZ_16K, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dart->regs);
	spin_lock_init(&dart->lock);
	mutex_init(&domain->init_lock);
	master.stream_maps[0].dart = dart;
	__set_bit(0, master.stream_maps[0].sidmap);
	/* of_xlate() starts each master with the window of its DART. */
	master.dma_min = dart->dma_min;
	master.dma_max = dart->dma_max;
	writel(dart->hw->ttbr_valid, dart->regs + DART_TTBR(dart, 0, 0));
	KUNIT_ASSERT_EQ(test, apple_dart_finalize_domain(domain, &master), 0);
	ops = domain->pgtbl_ops;
	pm_runtime_set_active(dart->dev);
	pm_runtime_enable(dart->dev);

	/* The IOMMU core installs firmware reservations before attach_dev(). */
	ret = apple_dart_map_pages(&domain->domain, 0, SZ_1M, PAGE_SIZE, 1,
				   IOMMU_READ | IOMMU_WRITE, GFP_KERNEL, &mapped);
	KUNIT_EXPECT_EQ(test, ret, 0);
	KUNIT_EXPECT_EQ(test, mapped, (size_t)PAGE_SIZE);
	KUNIT_EXPECT_EQ(test, apple_dart_iotlb_sync_map(&domain->domain, 0, PAGE_SIZE), 0);
	KUNIT_EXPECT_EQ(test, ops->iova_to_phys(ops, 0), (phys_addr_t)SZ_1M);
	KUNIT_EXPECT_EQ(test, atomic_long_read(&domain->stream_maps[0].sidmap[0]), 0L);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_T8020_STREAM_COMMAND), 0U);

	/*
	 * A stream whose locked roots are not mapped yet is left to attach,
	 * which publishes the complete page table.
	 */
	KUNIT_EXPECT_EQ(test, apple_dart_domain_add_streams(domain, &master), 0);
	KUNIT_EXPECT_EQ(test, apple_dart_iotlb_sync_map(&domain->domain, 0, PAGE_SIZE), 0);

	pm_runtime_disable(dart->dev);
	free_io_pgtable_ops(ops);
}

static void apple_dart_test_locked_handoff(struct kunit *test)
{
	struct apple_dart_stream_map stream = {};
	struct io_pgtable_cfg cfg = {};
	struct apple_dart *dart;
	u64 live[] = { 0x1001, 0, 0x3001, 0 };
	u64 owned[ARRAY_SIZE(live)] = {};
	u64 ours[] = { 0x4001, 0x5001, 0, 0 };

	dart = kunit_kzalloc(test, sizeof(*dart), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dart);
	dart->hw = &apple_dart_hw_t8103;
	dart->num_streams = 1;
	dart->pgsize = sizeof(live);
	spin_lock_init(&dart->lock);
	dart->locked_ttbr[0][0] = live;
	dart->locked_owned[0][0] = owned;
	stream.dart = dart;
	__set_bit(0, stream.sidmap);
	cfg.apple_dart_cfg.n_ttbrs = 1;
	cfg.apple_dart_cfg.ttbr[0] = ours;

	/* Legacy firmware mappings are rebuilt by the IOMMU core at handoff. */
	KUNIT_EXPECT_EQ(test, apple_dart_hw_sync_locked(&cfg, &stream, false), 0);
	KUNIT_EXPECT_MEMEQ(test, live, ours, sizeof(live));
	KUNIT_EXPECT_MEMEQ(test, owned, ours, sizeof(owned));
	apple_dart_retire_root(live, owned, ARRAY_SIZE(live));
	KUNIT_EXPECT_EQ(test, live[0], 0ULL);
	KUNIT_EXPECT_EQ(test, live[1], 0ULL);

	/* Older T8110 instances also use the legacy display handoff. */
	dart->hw = &apple_dart_hw_t8110;
	dart->version = 0x0200;
	live[0] = 0x1001;
	KUNIT_EXPECT_EQ(test, apple_dart_hw_sync_locked(&cfg, &stream, false), 0);
	KUNIT_EXPECT_MEMEQ(test, live, ours, sizeof(live));
}

static void apple_dart_test_sync_unknown_roots(struct kunit *test)
{
	struct apple_dart_stream_map stream = {};
	struct io_pgtable_cfg cfg = {};
	struct apple_dart *dart;
	u64 live[] = { 0x1001, 0, 0, 0 };
	u64 ours[] = { 0, 0x2001, 0, 0 };

	dart = kunit_kzalloc(test, sizeof(*dart), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dart);
	dart->hw = &apple_dart_hw_t8110;
	dart->version = 0x0202;
	dart->num_streams = 1;
	dart->pgsize = sizeof(live);
	spin_lock_init(&dart->lock);
	/* The live root is mapped, its ownership shadow is not yet. */
	dart->locked_ttbr[0][0] = live;
	stream.dart = dart;
	__set_bit(0, stream.sidmap);
	cfg.apple_dart_cfg.n_ttbrs = 1;
	cfg.apple_dart_cfg.ttbr[0] = ours;

	/* An early TLB sync skips the stream and leaves the root alone... */
	KUNIT_EXPECT_EQ(test, apple_dart_hw_sync_locked(&cfg, &stream, true), 0);
	KUNIT_EXPECT_EQ(test, live[0], 0x1001ULL);
	KUNIT_EXPECT_EQ(test, live[1], 0ULL);
	/* ...but publishing at attach still requires both. */
	KUNIT_EXPECT_EQ(test, apple_dart_hw_sync_locked(&cfg, &stream, false), -EIO);
	KUNIT_EXPECT_EQ(test, live[1], 0ULL);
}

static void apple_dart_test_firmware_roots(struct kunit *test)
{
	struct apple_dart_stream_map stream = {};
	struct io_pgtable_cfg cfg = {};
	struct apple_dart *dart;
	u64 live[] = { 0x1001, 0, 0, 0 };
	u64 owned[ARRAY_SIZE(live)] = {};
	u64 ours[] = { 0, 0x2001, 0, 0 };

	dart = kunit_kzalloc(test, sizeof(*dart), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dart);
	dart->hw = &apple_dart_hw_t8110;
	dart->version = 0x0202;
	dart->num_streams = 1;
	dart->pgsize = sizeof(live);
	spin_lock_init(&dart->lock);
	dart->locked_ttbr[0][0] = live;
	dart->locked_owned[0][0] = owned;
	stream.dart = dart;
	__set_bit(0, stream.sidmap);
	cfg.apple_dart_cfg.n_ttbrs = 1;
	cfg.apple_dart_cfg.ttbr[0] = ours;

	KUNIT_ASSERT_EQ(test, apple_dart_hw_sync_locked(&cfg, &stream, false), 0);
	KUNIT_EXPECT_EQ(test, live[0], 0x1001ULL);
	KUNIT_EXPECT_EQ(test, live[1], 0x2001ULL);
	ours[0] = 0x3001;
	KUNIT_EXPECT_EQ(test, apple_dart_hw_sync_locked(&cfg, &stream, false), -EBUSY);
	dart->version = 0x0203;
	KUNIT_EXPECT_EQ(test, apple_dart_hw_sync_locked(&cfg, &stream, false), -EBUSY);
	KUNIT_EXPECT_EQ(test, live[0], 0x1001ULL);
	/* Teardown must preserve a root which firmware has since replaced. */
	live[1] = 0x4001;
	apple_dart_retire_root(live, owned, ARRAY_SIZE(live));
	KUNIT_EXPECT_EQ(test, live[0], 0x1001ULL);
	KUNIT_EXPECT_EQ(test, live[1], 0x4001ULL);
}

static struct apple_dart *apple_dart_test_t8110(struct kunit *test, const char *name)
{
	struct apple_dart *dart;

	dart = kunit_kzalloc(test, sizeof(*dart), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dart);
	dart->dev = kunit_device_register(test, name);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dart->dev);
	dart->regs = (__force void __iomem *)kunit_kzalloc(test, SZ_16K, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dart->regs);
	dart->hw = &apple_dart_hw_t8110;
	dart->version = 0x0202;
	dart->num_streams = 1;
	spin_lock_init(&dart->lock);
	pm_runtime_set_active(dart->dev);
	pm_runtime_enable(dart->dev);
	return dart;
}

static void apple_dart_test_unmap_flush_after_publish_failure(struct kunit *test)
{
	struct iommu_iotlb_gather gather = { .start = 0, .end = SZ_16K - 1 };
	struct apple_dart_stream_map stream = {};
	struct apple_dart_domain *domain;
	struct apple_dart *locked, *other;
	struct io_pgtable *iop;
	u64 live[] = { 0x1001, 0, 0, 0 };
	u64 owned[ARRAY_SIZE(live)] = {};
	u64 ours[] = { 0x3001, 0, 0, 0 };
	u32 sentinel = 0x40;

	/* A locked stream whose root slot firmware holds: publishing fails. */
	locked = apple_dart_test_t8110(test, "apple-dart-flush-locked");
	locked->locked = true;
	locked->pgsize = sizeof(live);
	locked->locked_ttbr[0][0] = live;
	locked->locked_owned[0][0] = owned;
	other = apple_dart_test_t8110(test, "apple-dart-flush-other");
	other->pgsize = SZ_16K;

	iop = kunit_kzalloc(test, sizeof(*iop), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, iop);
	iop->cfg.apple_dart_cfg.n_ttbrs = 1;
	iop->cfg.apple_dart_cfg.ttbr[0] = ours;
	domain = kunit_kzalloc(test, sizeof(*domain), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, domain);
	domain->pgtbl_ops = &iop->ops;
	domain->stream_maps[0].dart = locked;
	atomic_long_set(&domain->stream_maps[0].sidmap[0], 1);
	domain->stream_maps[1].dart = other;
	atomic_long_set(&domain->stream_maps[1].sidmap[0], 1);

	writel(sentinel, locked->regs + DART_T8110_TLB_CMD);
	writel(sentinel, other->regs + DART_T8110_TLB_CMD);
	stream.dart = locked;
	__set_bit(0, stream.sidmap);
	KUNIT_ASSERT_EQ(test, apple_dart_hw_sync_locked(&iop->cfg, &stream, true),
			-EBUSY);

	/* The pages are freed after this: both DARTs must drop them. */
	apple_dart_iotlb_sync(&domain->domain, &gather);
	KUNIT_EXPECT_NE(test, readl(locked->regs + DART_T8110_TLB_CMD), sentinel);
	KUNIT_EXPECT_NE(test, readl(other->regs + DART_T8110_TLB_CMD), sentinel);
	KUNIT_EXPECT_EQ(test, live[0], 0x1001ULL);
	KUNIT_EXPECT_EQ(test, atomic_read(&locked->dev->power.usage_count), 0);
	KUNIT_EXPECT_EQ(test, atomic_read(&other->dev->power.usage_count), 0);
	pm_runtime_disable(locked->dev);
	pm_runtime_disable(other->dev);
}

static void apple_dart_test_gated_commands(struct kunit *test)
{
	struct apple_dart_stream_map stream = {};
	struct apple_dart *dart;
	u32 sentinel = 0x40;
	int ret;

	dart = kunit_kzalloc(test, sizeof(*dart), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dart);
	dart->dev = kunit_device_register(test, "apple-dart-gated-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dart->dev);
	dev_set_drvdata(dart->dev, dart);
	dart->regs = (__force void __iomem *)kunit_kzalloc(test, SZ_16K, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dart->regs);
	dart->hw = &apple_dart_hw_t8110;
	dart->num_streams = 1;
	dart->pgsize = SZ_16K;
	dart->version = 0x0202;
	spin_lock_init(&dart->lock);
	stream.dart = dart;
	__set_bit(0, stream.sidmap);
	pm_runtime_set_active(dart->dev);
	pm_runtime_enable(dart->dev);

	writel(sentinel, dart->regs + DART_T8020_STREAM_SELECT);
	writel(sentinel, dart->regs + DART_T8020_STREAM_COMMAND);
	writel(sentinel, dart->regs + DART_T8110_TLB_CMD);
	writel(sentinel, dart->regs + DART_T8110_TLB_START);
	writel(sentinel, dart->regs + DART_T8110_TLB_END);
	apple_dart_quiesce_commands(dart->dev);

	/* Neither engine may touch its command registers after quiesce. */
	KUNIT_EXPECT_EQ(test, apple_dart_t8020_hw_invalidate_tlb(&stream), -EHOSTDOWN);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_T8020_STREAM_SELECT), sentinel);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_T8020_STREAM_COMMAND), sentinel);
	ret = apple_dart_t8110_hw_tlb_command_range(&stream,
						    DART_T8110_TLB_CMD_OP_FLUSH_SID,
						    true, 0, SZ_16K - 1);
	KUNIT_EXPECT_EQ(test, ret, -EHOSTDOWN);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_T8110_TLB_CMD), sentinel);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_T8110_TLB_START), sentinel);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_T8110_TLB_END), sentinel);

	/* A restored port may submit commands again. */
	apple_dart_resume_commands(dart->dev);
	KUNIT_EXPECT_EQ(test, apple_dart_t8020_hw_invalidate_tlb(&stream), 0);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_T8020_STREAM_COMMAND),
			(u32)DART_T8020_STREAM_COMMAND_INVALIDATE);
	KUNIT_EXPECT_EQ(test, apple_dart_t8110_hw_invalidate_tlb(&stream), 0);
	KUNIT_EXPECT_NE(test, readl(dart->regs + DART_T8110_TLB_CMD), sentinel);
	pm_runtime_disable(dart->dev);
}

static void apple_dart_test_resume_commands_failure(struct kunit *test)
{
	struct apple_dart *dart;

	dart = kunit_kzalloc(test, sizeof(*dart), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dart);
	dart->dev = kunit_device_register(test, "apple-dart-resume-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dart->dev);
	dev_set_drvdata(dart->dev, dart);
	spin_lock_init(&dart->lock);
	pm_runtime_set_active(dart->dev);
	pm_runtime_enable(dart->dev);
	apple_dart_quiesce_commands(dart->dev);

	/* A prior runtime-PM error must leave commands gated and report failure. */
	scoped_guard(spinlock_irqsave, &dart->dev->power.lock)
		dart->dev->power.runtime_error = -EIO;
	KUNIT_EXPECT_EQ(test, apple_dart_resume_commands(dart->dev), -EINVAL);
	KUNIT_EXPECT_TRUE(test, dart->commands_gated);
	KUNIT_EXPECT_EQ(test, atomic_read(&dart->dev->power.usage_count), 0);

	/* Clearing the PM error permits a later retry without leaking a reference. */
	KUNIT_EXPECT_EQ(test, pm_runtime_set_active(dart->dev), 0);
	KUNIT_EXPECT_EQ(test, apple_dart_resume_commands(dart->dev), 0);
	KUNIT_EXPECT_FALSE(test, dart->commands_gated);
	KUNIT_EXPECT_EQ(test, atomic_read(&dart->dev->power.usage_count), 0);
	pm_runtime_disable(dart->dev);
}

/*
 * Large enough for the T8110 layout, whose exception records reach up to SID
 * 255 below 0xc000. The page after it is vmalloc's guard, so an access beyond
 * any layout faults instead of reaching other memory.
 */
#define APPLE_DART_TEST_REGS_SIZE SZ_64K

KUNIT_DEFINE_ACTION_WRAPPER(apple_dart_test_vfree, vfree, const void *);

static struct apple_dart *apple_dart_test_tunnel(struct kunit *test)
{
	struct apple_dart *dart;
	void *regs;

	dart = kunit_kzalloc(test, sizeof(*dart), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dart);
	dart->dev = kunit_device_register(test, "apple-dart-tunnel-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dart->dev);
	regs = vzalloc(APPLE_DART_TEST_REGS_SIZE);
	KUNIT_ASSERT_NOT_NULL(test, regs);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, apple_dart_test_vfree, regs), 0);
	dart->regs = (__force void __iomem *)regs;
	dart->hw = &apple_dart_hw_t8103_usb4;
	dart->num_streams = dart->hw->max_sid_count;
	dart->tunneled = true;
	spin_lock_init(&dart->lock);
	dev_set_drvdata(dart->dev, dart);
	return dart;
}

static void apple_dart_test_tunnel_restore(struct kunit *test)
{
	struct apple_dart *dart = apple_dart_test_tunnel(test);
	unsigned int sid, idx;
	u32 sentinel = 0x40;

	/* M1 tunnel DART nodes have no retained power-domain attachment. */
	KUNIT_ASSERT_FALSE(test, dart->power_retained);
	for (sid = 0; sid < dart->num_streams; sid++) {
		writel(0x80 + sid, dart->regs + DART_TCR(dart, sid));
		for (idx = 0; idx < dart->hw->ttbr_count; idx++)
			writel(0x1000 + 0x10 * sid + idx,
			       dart->regs + DART_TTBR(dart, sid, idx));
	}
	KUNIT_ASSERT_EQ(test, apple_dart_save_tunnel_state(dart->dev), 0);
	memset_io(dart->regs, 0, APPLE_DART_TEST_REGS_SIZE);
	KUNIT_ASSERT_EQ(test, apple_dart_restore_tunnel_state(dart->dev), 0);
	for (sid = 0; sid < dart->num_streams; sid++) {
		KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TCR(dart, sid)),
				0x80 + sid);
		for (idx = 0; idx < dart->hw->ttbr_count; idx++)
			KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TTBR(dart, sid, idx)),
					0x1000 + 0x10 * sid + idx);
	}
	KUNIT_EXPECT_FALSE(test, dart->tunnel_state_saved);
	KUNIT_EXPECT_TRUE(test, dart->tunnel_state_restored);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_T8020_STREAM_SELECT), U32_MAX);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_T8020_STREAM_SELECT + 4), U32_MAX);

	/* Normal resume must not reset translations after the link is live. */
	writel(sentinel, dart->regs + DART_T8020_STREAM_COMMAND);
	KUNIT_EXPECT_EQ(test, apple_dart_resume(dart->dev), 0);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_T8020_STREAM_COMMAND), sentinel);
	KUNIT_EXPECT_FALSE(test, dart->tunnel_state_restored);
	KUNIT_EXPECT_EQ(test, apple_dart_restore_tunnel_state(dart->dev), -EINVAL);
}

static void apple_dart_test_tunnel_reject_unsafe(struct kunit *test)
{
	struct apple_dart *dart = apple_dart_test_tunnel(test);
	u32 sentinel = 0x40;

	writel(sentinel, dart->regs + DART_T8020_STREAM_COMMAND);
	KUNIT_EXPECT_EQ(test, apple_dart_restore_tunnel_state(dart->dev), -EINVAL);
	dart->locked = true;
	KUNIT_EXPECT_EQ(test, apple_dart_save_tunnel_state(dart->dev), -EOPNOTSUPP);
	dart->locked = false;
	dart->commands_gated = true;
	KUNIT_EXPECT_EQ(test, apple_dart_save_tunnel_state(dart->dev), -EBUSY);
	KUNIT_EXPECT_FALSE(test, dart->tunnel_state_saved);
	dart->commands_gated = false;
	dart->hw = &apple_dart_hw_t8110;
	KUNIT_EXPECT_EQ(test, apple_dart_save_tunnel_state(dart->dev), -EOPNOTSUPP);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_T8020_STREAM_COMMAND), sentinel);
}

static int apple_dart_test_tlb_failure(struct apple_dart_stream_map *stream_map)
{
	return -EIO;
}

static void apple_dart_test_tunnel_reset_failure(struct kunit *test)
{
	struct apple_dart *dart = apple_dart_test_tunnel(test);
	struct apple_dart_hw hw = apple_dart_hw_t8103_usb4;

	hw.invalidate_tlb = apple_dart_test_tlb_failure;
	dart->hw = &hw;
	KUNIT_ASSERT_EQ(test, apple_dart_save_tunnel_state(dart->dev), 0);
	KUNIT_EXPECT_EQ(test, apple_dart_restore_tunnel_state(dart->dev), -EIO);
	KUNIT_EXPECT_FALSE(test, dart->tunnel_state_restored);
	KUNIT_EXPECT_TRUE(test, dart->tunnel_state_saved);

	/* A later successful reset can still restore the saved mappings. */
	dart->hw = &apple_dart_hw_t8103_usb4;
	KUNIT_EXPECT_EQ(test, apple_dart_restore_tunnel_state(dart->dev), 0);
	KUNIT_EXPECT_TRUE(test, dart->tunnel_state_restored);
	KUNIT_EXPECT_EQ(test, apple_dart_suspend(dart->dev), 0);
	KUNIT_EXPECT_FALSE(test, dart->tunnel_state_restored);
}

static void apple_dart_test_failed_host_pm(struct kunit *test)
{
	struct apple_dart *dart = apple_dart_test_tunnel(test);
	u32 sentinel = 0x40;

	writel(0x80, dart->regs + DART_TCR(dart, 0));
	KUNIT_ASSERT_EQ(test, apple_dart_save_tunnel_state(dart->dev), 0);
	apple_dart_quiesce_commands(dart->dev);
	writel(sentinel, dart->regs + DART_T8020_STREAM_COMMAND);
	writel(sentinel, dart->regs + DART_TCR(dart, 0));

	/* PM still resumes dependents after the host's noirq callback fails. */
	KUNIT_EXPECT_EQ(test, apple_dart_resume(dart->dev), 0);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_T8020_STREAM_COMMAND), sentinel);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TCR(dart, 0)), sentinel);
	KUNIT_EXPECT_TRUE(test, dart->commands_gated);

	/* Another sleep must neither access the failed port nor lose its snapshot. */
	KUNIT_EXPECT_EQ(test, apple_dart_suspend(dart->dev), 0);
	KUNIT_EXPECT_EQ(test, dart->save_tcr[0], 0x80U);
	KUNIT_EXPECT_EQ(test, apple_dart_save_tunnel_state(dart->dev), -EBUSY);
	KUNIT_EXPECT_TRUE(test, dart->tunnel_state_saved);
	KUNIT_EXPECT_EQ(test, dart->save_tcr[0], 0x80U);
}

static irqreturn_t apple_dart_test_irq_handler(int irq, void *data)
{
	struct apple_dart *dart = data;

	writel(0x1234, dart->regs + DART_TCR(dart, 0));
	return IRQ_HANDLED;
}

static void apple_dart_test_gated_irq(struct kunit *test)
{
	struct apple_dart *dart = apple_dart_test_tunnel(test);
	struct apple_dart_hw hw = apple_dart_hw_t8103_usb4;

	hw.irq_handler = apple_dart_test_irq_handler;
	dart->hw = &hw;
	pm_runtime_set_active(dart->dev);
	pm_runtime_enable(dart->dev);
	apple_dart_quiesce_commands(dart->dev);
	KUNIT_EXPECT_EQ(test, apple_dart_irq(0, dart), IRQ_NONE);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TCR(dart, 0)), 0U);
	KUNIT_EXPECT_EQ(test, atomic_read(&dart->dev->power.usage_count), 0);

	KUNIT_ASSERT_EQ(test, apple_dart_resume_commands(dart->dev), 0);
	KUNIT_EXPECT_EQ(test, apple_dart_irq(0, dart), IRQ_HANDLED);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TCR(dart, 0)), 0x1234U);
	KUNIT_EXPECT_EQ(test, atomic_read(&dart->dev->power.usage_count), 0);

	/* Drain the work queued by the successful IRQ's pm_runtime_put(). */
	pm_runtime_barrier(dart->dev);

	/* Failed runtime resume must not run the handler or leak its reference. */
	writel(0, dart->regs + DART_TCR(dart, 0));
	scoped_guard(spinlock_irqsave, &dart->dev->power.lock)
		dart->dev->power.runtime_error = -EIO;
	KUNIT_EXPECT_EQ(test, apple_dart_irq(0, dart), IRQ_NONE);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TCR(dart, 0)), 0U);
	KUNIT_EXPECT_EQ(test, atomic_read(&dart->dev->power.usage_count), 0);
	KUNIT_EXPECT_EQ(test, pm_runtime_set_active(dart->dev), 0);
	pm_runtime_disable(dart->dev);
}

struct apple_dart_test_commands {
	DECLARE_BITMAP(sids, DART_MAX_STREAMS);
	unsigned int count;
};

static void apple_dart_test_record_write(struct apple_dart *dart, u32 value,
					 u32 offset)
{
	struct kunit *test = kunit_get_current_test();
	struct apple_dart_test_commands *commands = test->priv;

	if (offset == DART_T8110_TLB_CMD) {
		__set_bit(FIELD_GET(DART_T8110_TLB_CMD_STREAM, value), commands->sids);
		commands->count++;
	}
	writel(value, dart->regs + offset);
}

/* Separate masters on one DART need not share a remap target. */
static void apple_dart_test_independent_remap_roots(struct kunit *test)
{
	struct apple_dart_master_cfg masters[2] = {};
	struct apple_dart_test_commands commands = {};
	struct iommu_iotlb_gather gather;
	struct apple_dart_domain *domain;
	struct apple_dart *dart;
	size_t mapped = 0;
	unsigned int i;

	/* T8110 table pointers must be aligned to its 16 KiB granule. */
	if (PAGE_SIZE < SZ_16K) {
		kunit_skip(test, "T8110 needs kernel pages of at least 16 KiB");
		return;
	}

	dart = kunit_kzalloc(test, sizeof(*dart), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dart);
	domain = kunit_kzalloc(test, sizeof(*domain), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, domain);
	dart->dev = kunit_device_register(test, "apple-dart-remap-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dart->dev);
	dart->hw = &apple_dart_hw_t8110;
	dart->num_streams = 16;
	dart->pgsize = SZ_16K;
	dart->ias = 32;
	dart->oas = 42;
	dart->regs = (__force void __iomem *)kunit_kzalloc(test, SZ_16K, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dart->regs);
	spin_lock_init(&dart->lock);
	mutex_init(&domain->init_lock);
	domain->domain.type = IOMMU_DOMAIN_UNMANAGED;
	test->priv = &commands;
	kunit_activate_static_stub(test, apple_dart_writel, apple_dart_test_record_write);
	pm_runtime_set_active(dart->dev);
	pm_runtime_enable(dart->dev);

	for (i = 0; i < ARRAY_SIZE(masters); i++) {
		struct device *dev;
		unsigned int sid = 3 + 2 * i;
		int ret;

		dev = kunit_device_register(test, i ? "dart-master-5" : "dart-master-3");
		KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
		dev->iommu = kunit_kzalloc(test, sizeof(*dev->iommu), GFP_KERNEL);
		KUNIT_ASSERT_NOT_NULL(test, dev->iommu);
		masters[i].dma_max = DMA_BIT_MASK(32);
		masters[i].stream_maps[0].dart = dart;
		__set_bit(sid, masters[i].stream_maps[0].sidmap);
		dev->iommu->priv = &masters[i];
		ret = apple_dart_attach_dev_paging(&domain->domain, dev, NULL);
		dev->iommu = NULL;
		KUNIT_ASSERT_EQ(test, ret, 0);
		KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TCR(dart, sid)),
				dart->hw->tcr_enabled);
	}

	KUNIT_ASSERT_EQ(test, apple_dart_map_pages(&domain->domain, 0, SZ_1M,
						   SZ_16K, 1, IOMMU_READ | IOMMU_WRITE,
						   GFP_KERNEL, &mapped), 0);
	KUNIT_ASSERT_EQ(test, mapped, (size_t)SZ_16K);
	KUNIT_ASSERT_EQ(test, apple_dart_iotlb_sync_map(&domain->domain, 0, SZ_16K), 0);
	KUNIT_EXPECT_EQ(test, apple_dart_iova_to_phys(&domain->domain, 0), (phys_addr_t)SZ_1M);

	bitmap_zero(commands.sids, DART_MAX_STREAMS);
	commands.count = 0;
	iommu_iotlb_gather_init(&gather);
	KUNIT_EXPECT_EQ(test, apple_dart_unmap_pages(&domain->domain, 0, SZ_16K, 1,
						     &gather), (size_t)SZ_16K);
	apple_dart_iotlb_sync(&domain->domain, &gather);
	KUNIT_EXPECT_EQ(test, apple_dart_iova_to_phys(&domain->domain, 0), (phys_addr_t)0);
	KUNIT_EXPECT_EQ(test, commands.count, 2U);
	KUNIT_EXPECT_EQ(test, commands.sids[0], BIT(3) | BIT(5));

	pm_runtime_disable(dart->dev);
	free_io_pgtable_ops(domain->pgtbl_ops);
	kunit_deactivate_static_stub(test, apple_dart_writel);
	test->priv = NULL;
}

static struct apple_dart *apple_dart_test_sleeping(struct kunit *test)
{
	struct apple_dart *dart = apple_dart_test_tunnel(test);
	unsigned int sid;

	dart->tunneled = false;
	dart->hw = &apple_dart_hw_t8103;
	dart->num_streams = 16;
	for (sid = 0; sid < dart->num_streams; sid++)
		writel(0x80 + sid, dart->regs + DART_TCR(dart, sid));
	writel(dart->hw->ttbr_valid | 0x1000, dart->regs + DART_TTBR(dart, 2, 0));
	KUNIT_ASSERT_EQ(test, apple_dart_suspend(dart->dev), 0);
	return dart;
}

static void apple_dart_test_resume_retained(struct kunit *test)
{
	struct apple_dart *dart = apple_dart_test_sleeping(test);
	u32 enable = dart->hw->enable_streams;

	/* The domain stayed on and a consumer may still be doing DMA: no reset. */
	writel(0, dart->regs + enable);
	KUNIT_EXPECT_EQ(test, apple_dart_resume(dart->dev), 0);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + enable), 0U);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TCR(dart, 2)), 0x82U);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TTBR(dart, 2, 0)),
			dart->hw->ttbr_valid | 0x1000);
}

static void apple_dart_test_resume_lost(struct kunit *test)
{
	struct apple_dart *dart = apple_dart_test_sleeping(test);

	/* Power was cut: reset and restore the saved translations. */
	memset_io(dart->regs, 0, APPLE_DART_TEST_REGS_SIZE);
	KUNIT_EXPECT_EQ(test, apple_dart_resume(dart->dev), 0);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + dart->hw->enable_streams), U32_MAX);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TCR(dart, 2)), 0x82U);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TTBR(dart, 2, 0)),
			dart->hw->ttbr_valid | 0x1000);
}

static void apple_dart_test_resume_unused(struct kunit *test)
{
	struct apple_dart *dart = apple_dart_test_tunnel(test);

	/* Matching registers without any page table prove nothing: reset. */
	dart->tunneled = false;
	dart->hw = &apple_dart_hw_t8103;
	dart->num_streams = 16;
	KUNIT_ASSERT_EQ(test, apple_dart_suspend(dart->dev), 0);
	KUNIT_EXPECT_EQ(test, apple_dart_resume(dart->dev), 0);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + dart->hw->enable_streams), U32_MAX);
}

/*
 * A DART that kept its state is flushed stream by stream. Where the streams of
 * a map are remapped onto its first stream, as on DARTs that program only that
 * stream, a single flush of all streams would reach stream 0 and nothing else.
 */
static void apple_dart_test_resume_retained_each_stream(struct kunit *test)
{
	struct apple_dart *dart = apple_dart_test_tunnel(test);
	unsigned int sid;
	u32 cmd;

	dart->tunneled = false;
	dart->hw = &apple_dart_hw_t8110;
	dart->num_streams = 16;
	for (sid = 0; sid < dart->num_streams; sid++)
		writel(dart->hw->tcr_enabled, dart->regs + DART_TCR(dart, sid));
	writel(dart->hw->ttbr_valid | 0x1000, dart->regs + DART_TTBR(dart, 0, 0));
	writel(dart->hw->ttbr_valid | 0x2000, dart->regs + DART_TTBR(dart, 5, 0));
	KUNIT_ASSERT_EQ(test, apple_dart_suspend(dart->dev), 0);

	writel(0, dart->regs + DART_T8110_TLB_CMD);
	KUNIT_EXPECT_EQ(test, apple_dart_resume(dart->dev), 0);
	/* Commands go out in stream order: the last one names the last stream. */
	cmd = readl(dart->regs + DART_T8110_TLB_CMD);
	KUNIT_EXPECT_EQ(test, FIELD_GET(DART_T8110_TLB_CMD_STREAM, cmd), dart->num_streams - 1);
	KUNIT_EXPECT_EQ(test, FIELD_GET(DART_T8110_TLB_CMD_OP, cmd),
			(u32)DART_T8110_TLB_CMD_OP_FLUSH_SID);
	/* Nothing was reset. */
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TTBR(dart, 5, 0)),
			dart->hw->ttbr_valid | 0x2000);
}

/*
 * A stream of an identity domain bypasses the DART without a page table. Its
 * consumer may still be doing DMA, so a DART that kept that state is not reset.
 */
static void apple_dart_test_resume_retained_bypass_hw(struct kunit *test,
						      const struct apple_dart_hw *hw)
{
	struct apple_dart *dart = apple_dart_test_tunnel(test);
	u32 enable;

	dart->tunneled = false;
	dart->hw = hw;
	dart->num_streams = 16;
	dart->supports_bypass = true;
	enable = dart->hw->enable_streams;
	writel(dart->hw->tcr_bypass, dart->regs + DART_TCR(dart, 3));
	KUNIT_ASSERT_EQ(test, apple_dart_suspend(dart->dev), 0);

	writel(0, dart->regs + enable);
	KUNIT_EXPECT_EQ(test, apple_dart_resume(dart->dev), 0);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + enable), 0U);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TCR(dart, 3)), dart->hw->tcr_bypass);
}

static void apple_dart_test_resume_retained_bypass_t8103(struct kunit *test)
{
	apple_dart_test_resume_retained_bypass_hw(test, &apple_dart_hw_t8103);
}

static void apple_dart_test_resume_retained_bypass_t8110(struct kunit *test)
{
	apple_dart_test_resume_retained_bypass_hw(test, &apple_dart_hw_t8110);
}

/*
 * The PCIe DART of the J700 radio: two streams translating for a function
 * that keeps running in suspend-to-idle.
 */
static struct apple_dart *apple_dart_test_radio(struct kunit *test)
{
	struct apple_dart *dart = apple_dart_test_tunnel(test);
	unsigned int sid;

	dart->tunneled = false;
	dart->hw = &apple_dart_hw_t8110;
	dart->num_streams = 16;
	dart->version = 0x0202;
	for (sid = 1; sid <= 2; sid++) {
		writel(dart->hw->tcr_enabled, dart->regs + DART_TCR(dart, sid));
		writel(dart->hw->ttbr_valid | (0x1000 * sid),
		       dart->regs + DART_TTBR(dart, sid, 0));
	}
	KUNIT_ASSERT_EQ(test, apple_dart_suspend(dart->dev), 0);
	return dart;
}

static void apple_dart_test_radio_flush_timeout(struct kunit *test)
{
	struct apple_dart *dart = apple_dart_test_radio(test);
	u32 busy = DART_T8110_TLB_CMD_BUSY |
		   FIELD_PREP(DART_T8110_TLB_CMD_OP, DART_T8110_TLB_CMD_OP_FLUSH_SID);

	/* A flush that never completes must not cost the streams their tables. */
	writel(busy, dart->regs + DART_T8110_TLB_CMD);
	KUNIT_EXPECT_EQ(test, apple_dart_resume(dart->dev), -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TCR(dart, 1)), dart->hw->tcr_enabled);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TTBR(dart, 2, 0)),
			dart->hw->ttbr_valid | 0x2000);

	/* The same after a power loss, where the DART is reset first. */
	memset_io(dart->regs, 0, APPLE_DART_TEST_REGS_SIZE);
	writel(busy, dart->regs + DART_T8110_TLB_CMD);
	KUNIT_EXPECT_EQ(test, apple_dart_resume(dart->dev), -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TCR(dart, 2)), dart->hw->tcr_enabled);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TTBR(dart, 1, 0)),
			dart->hw->ttbr_valid | 0x1000);
}

/* The radio DART after a power loss, set to lock on errors. */
static struct apple_dart *apple_dart_test_radio_lost(struct kunit *test)
{
	struct apple_dart *dart = apple_dart_test_radio(test);

	memset_io(dart->regs, 0, APPLE_DART_TEST_REGS_SIZE);
	writel(DART_T8110_DIAG_LOCK_ON_ERR, dart->regs + DART_T8110_DIAG_LOCK);
	/* The reset unmasks the error interrupt only after the unlock. */
	writel(0x55, dart->regs + DART_T8110_ERROR_MASK);
	return dart;
}

/* The last command flushed the last stream, and nothing is pending. */
static void apple_dart_test_expect_flushed(struct kunit *test, struct apple_dart *dart)
{
	u32 cmd = readl(dart->regs + DART_T8110_TLB_CMD);

	KUNIT_EXPECT_FALSE(test, cmd & DART_T8110_TLB_CMD_BUSY);
	KUNIT_EXPECT_EQ(test, FIELD_GET(DART_T8110_TLB_CMD_OP, cmd),
			(u32)DART_T8110_TLB_CMD_OP_FLUSH_SID);
	KUNIT_EXPECT_EQ(test, FIELD_GET(DART_T8110_TLB_CMD_STREAM, cmd), dart->num_streams - 1);
}

static int apple_dart_test_unlocks;

/*
 * The command engine is still busy when the reset unlocks the DART, and goes
 * idle just after the unlock gave up waiting for it.
 */
static int apple_dart_test_unlock_late(struct apple_dart *dart)
{
	struct kunit *test = kunit_get_current_test();
	bool first = !apple_dart_test_unlocks++;
	int ret;

	if (first)
		writel(DART_T8110_TLB_CMD_BUSY, dart->regs + DART_T8110_TLB_CMD);
	kunit_deactivate_static_stub(test, apple_dart_t8110_v2_unlock);
	ret = apple_dart_t8110_v2_unlock(dart);
	kunit_activate_static_stub(test, apple_dart_t8110_v2_unlock,
				   apple_dart_test_unlock_late);
	if (first)
		writel(0, dart->regs + DART_T8110_TLB_CMD);
	return ret;
}

static void apple_dart_test_radio_unlock_timeout(struct kunit *test)
{
	struct apple_dart *dart = apple_dart_test_radio_lost(test);

	apple_dart_test_unlocks = 0;
	kunit_activate_static_stub(test, apple_dart_t8110_v2_unlock,
				   apple_dart_test_unlock_late);

	/* The stream flushes after the failed unlock complete... */
	KUNIT_EXPECT_EQ(test, apple_dart_resume(dart->dev), 0);
	apple_dart_test_expect_flushed(test, dart);
	/* ...but the reset only ends once the unlock and the error mask are done. */
	KUNIT_EXPECT_EQ(test, apple_dart_test_unlocks, 2);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_T8110_ERROR_MASK), 0U);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TCR(dart, 1)), dart->hw->tcr_enabled);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TTBR(dart, 2, 0)),
			dart->hw->ttbr_valid | 0x2000);
}

static void apple_dart_test_radio_unlock_stuck(struct kunit *test)
{
	struct apple_dart *dart = apple_dart_test_radio_lost(test);

	/* An unlock that never gets through fails resume, with the tables back. */
	writel(DART_T8110_TLB_CMD_BUSY, dart->regs + DART_T8110_TLB_CMD);
	KUNIT_EXPECT_EQ(test, apple_dart_resume(dart->dev), -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_T8110_ERROR_MASK), 0x55U);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TCR(dart, 2)), dart->hw->tcr_enabled);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TTBR(dart, 1, 0)),
			dart->hw->ttbr_valid | 0x1000);

	/*
	 * The next resume finds the tables as they were saved, and must still
	 * unlock the DART and unmask its errors, not only flush the TLBs.
	 */
	writel(0, dart->regs + DART_T8110_TLB_CMD);
	KUNIT_EXPECT_EQ(test, apple_dart_resume(dart->dev), 0);
	apple_dart_test_expect_flushed(test, dart);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_T8110_ERROR_MASK), 0U);
}

static int apple_dart_test_flush_calls;

static int apple_dart_test_flush_once_late(struct apple_dart_stream_map *stream_map)
{
	return apple_dart_test_flush_calls++ ? 0 : -ETIMEDOUT;
}

static void apple_dart_test_resume_reset_retry(struct kunit *test)
{
	struct apple_dart *dart = apple_dart_test_sleeping(test);
	struct apple_dart_hw hw = apple_dart_hw_t8103;

	/* The reset's flush times out once; the second flush completes. */
	hw.invalidate_tlb = apple_dart_test_flush_once_late;
	dart->hw = &hw;
	apple_dart_test_flush_calls = 0;
	memset_io(dart->regs, 0, APPLE_DART_TEST_REGS_SIZE);
	KUNIT_EXPECT_EQ(test, apple_dart_resume(dart->dev), 0);
	KUNIT_EXPECT_GT(test, apple_dart_test_flush_calls, 1);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TCR(dart, 2)), 0x82U);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TTBR(dart, 2, 0)),
			dart->hw->ttbr_valid | 0x1000);
}

static void apple_dart_test_strict_engines(struct kunit *test)
{
	static const char * const strict[] = {
		"apple,t8103-avd", "apple,t6000-avd", "apple,t8112-avd", "apple,t6041-avd",
		"apple,t8132-avd", "apple,t8140-avd", "apple,t6000-ave", "apple,t8112-ave",
		"apple,t6041-ave", "apple,t8103-ane", "apple,t6021-ane", "apple,t6041-ane",
		"apple,t8112-isp", "apple,t6041-isp", "apple,isp",
	};
	static const char * const lazy[] = {
		"apple,t6021-ane-mailbox", "apple,asc-mailbox-v4", "apple,t8103-display-pipe",
		"apple,nvme-ans2", "apple,t8103-dart", "apple,t6000-display-crossbar",
		"brcm,bcm4378-fmac", "apple,", "avd", "foo,t8112-avd", "apple,t8112-avdx",
	};
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(strict); i++)
		KUNIT_EXPECT_TRUE_MSG(test, apple_dart_compat_is_strict_engine(strict[i]),
				      "%s", strict[i]);
	for (i = 0; i < ARRAY_SIZE(lazy); i++)
		KUNIT_EXPECT_FALSE_MSG(test, apple_dart_compat_is_strict_engine(lazy[i]),
				       "%s", lazy[i]);
}

#if IS_ENABLED(CONFIG_APPLE_DART_J713_DCP)
#define APPLE_DART_TEST_PS_SLICE 42

static void apple_dart_test_regmap_exit(void *map)
{
	regmap_exit(map);
}

/* An internal display DART with one live stream and a PS_PROT bank in RAM. */
static struct apple_dart *apple_dart_test_host_dart(struct kunit *test)
{
	static const struct regmap_config cfg = {
		.reg_bits = 32, .val_bits = 32, .reg_stride = 4,
		.max_register = APPLE_PS_PROT_SLICE(APPLE_PS_PROT_SLICES - 1),
	};
	static atomic_t instance = ATOMIC_INIT(0);
	struct apple_dart *dart;
	char name[40];
	void *bank;

	dart = kunit_kzalloc(test, sizeof(*dart), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dart);
	/* Device names must be unique: a test may set up several. */
	snprintf(name, sizeof(name), "apple-dart-host-power-%d", atomic_inc_return(&instance));
	dart->dev = kunit_device_register(test, name);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dart->dev);
	dev_set_drvdata(dart->dev, dart);
	/* Up to the exception registers at 0x4000, which a 0x0203 DART reads. */
	dart->regs = (__force void __iomem *)kunit_kzalloc(test, APPLE_DART_TEST_REGS_SIZE,
							   GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dart->regs);
	dart->hw = &apple_dart_hw_t8110;
	dart->num_streams = 2;
	dart->pgsize = SZ_16K;
	dart->version = 0x0203;
	dart->power_gated = true;
	spin_lock_init(&dart->lock);
	spin_lock_init(&dart->pm_gate_lock);
	init_waitqueue_head(&dart->pm_wq);
	pm_runtime_set_active(dart->dev);
	pm_runtime_enable(dart->dev);

	bank = kunit_kzalloc(test, APPLE_PS_PROT_SLICE(APPLE_PS_PROT_SLICES), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, bank);
	dart->ps_prot = regmap_init_mmio(NULL, (__force void __iomem *)bank, &cfg);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dart->ps_prot);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, apple_dart_test_regmap_exit,
							dart->ps_prot), 0);
	dart->ps_prot_slice = APPLE_DART_TEST_PS_SLICE;
	regmap_write(dart->ps_prot, APPLE_PS_PROT_ENABLE, 1);
	regmap_write(dart->ps_prot, APPLE_PS_PROT_SLICE(APPLE_DART_TEST_PS_SLICE), 0x12);

	writel(1 << 16, dart->regs + DART_PARAMS2);	/* one port */
	writel(DART_T8110_TCR_TRANSLATE_ENABLE, dart->regs + DART_TCR(dart, 1));
	writel(dart->hw->ttbr_valid | 0x1234, dart->regs + DART_TTBR(dart, 1, 0));
	writel(DART_T8110_PROTECT_TTBR_TCR, dart->regs + DART_T8110_PROTECT);
	writel(DART_T8110_PROTECT_TTBR_TCR, dart->regs + DART_T8110_PROTECT_LOCK);
	return dart;
}

static u32 apple_dart_test_slice(struct apple_dart *dart)
{
	u32 value = 0;

	regmap_read(dart->ps_prot, APPLE_PS_PROT_SLICE(dart->ps_prot_slice), &value);
	return value;
}

static void apple_dart_test_host_power_cycle(struct kunit *test)
{
	struct apple_dart *dart = apple_dart_test_host_dart(test);

	KUNIT_ASSERT_EQ(test, apple_dart_host_power_off(dart), 0);
	KUNIT_EXPECT_TRUE(test, READ_ONCE(dart->host_off));
	KUNIT_EXPECT_TRUE(test, READ_ONCE(dart->commands_gated));
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_T8110_TLB_CMD), DART_T8110_TLB_CMD_POWERDOWN);
	KUNIT_EXPECT_EQ(test, apple_dart_test_slice(dart), 0x2U);
	/* Its registers are not used until power-up. */
	KUNIT_EXPECT_FALSE(test, apple_dart_pm_get(dart));
	KUNIT_EXPECT_EQ(test, apple_dart_host_power_off(dart), -EALREADY);

	KUNIT_ASSERT_EQ(test, apple_dart_host_power_on(dart), 0);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(dart->host_off));
	KUNIT_EXPECT_FALSE(test, READ_ONCE(dart->commands_gated));
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_T8110_TLB_CMD), DART_T8110_TLB_CMD_V2);
	KUNIT_EXPECT_EQ(test, apple_dart_test_slice(dart), 0x12U);
	KUNIT_EXPECT_TRUE(test, apple_dart_pm_get(dart));
	apple_dart_pm_put(dart);
	KUNIT_EXPECT_EQ(test, apple_dart_host_power_on(dart), -EALREADY);
}

static void apple_dart_test_host_power_lost(struct kunit *test)
{
	struct apple_dart *dart = apple_dart_test_host_dart(test);

	KUNIT_ASSERT_EQ(test, apple_dart_host_power_off(dart), 0);
	/* Power came back with a reset DART: not rebuilt, not used. */
	writel(0, dart->regs + DART_TTBR(dart, 1, 0));
	KUNIT_EXPECT_EQ(test, apple_dart_host_power_on(dart), -EIO);
	KUNIT_EXPECT_TRUE(test, READ_ONCE(dart->host_off));
	KUNIT_EXPECT_FALSE(test, apple_dart_pm_get(dart));
}

static void apple_dart_test_host_power_refused(struct kunit *test)
{
	struct apple_dart *dart = apple_dart_test_host_dart(test);

	regmap_write(dart->ps_prot, APPLE_PS_PROT_LOCK, 1);
	KUNIT_EXPECT_EQ(test, apple_dart_host_power_off(dart), -EPERM);
	KUNIT_EXPECT_EQ(test, apple_dart_test_slice(dart), 0x12U);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_T8110_TLB_CMD), 0U);

	dart = apple_dart_test_host_dart(test);
	/* A stream that stays enabled: the flush and the slice are left alone. */
	writel(BIT(1), dart->regs + DART_T8110_ENABLE_STREAMS);
	KUNIT_EXPECT_EQ(test, apple_dart_host_power_off(dart), -EIO);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_T8110_DISABLE_STREAMS), BIT(1));
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_T8110_TLB_CMD), 0U);
	KUNIT_EXPECT_EQ(test, apple_dart_test_slice(dart), 0x12U);

	/* An outstanding transaction that does not drain in time. */
	dart = apple_dart_test_host_dart(test);
	writel(1, dart->regs + DART_T8110_OUTSTANDING(0));
	KUNIT_EXPECT_EQ(test, apple_dart_host_power_off(dart), -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, apple_dart_test_slice(dart), 0x12U);

	/* A pending fault is not waited for. */
	dart = apple_dart_test_host_dart(test);
	writel(1, dart->regs + DART_T8110_EXCEPTION(0));
	KUNIT_EXPECT_EQ(test, apple_dart_host_power_off(dart), -EIO);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_T8110_TLB_CMD), 0U);
	KUNIT_EXPECT_EQ(test, apple_dart_test_slice(dart), 0x12U);
}

/*
 * Power-up after a real sleep, with the values a J604 read (1.926 boot 57fd7070, 1.928 boot
 * ed446d35): the wake left SID6 TTBR0 0x03200000 (0x01200000 on 1.923 boot 87d1369e) where the
 * power-down state had 0. The internal display DART is TTBR/TCR protected and locked.
 */
static const u32 apple_dart_test_wake_ttbr[] = { 0x03200000, 0x01200000 };

struct apple_dart_test_sleep {
	u32 drop_offset;	/* a register write the DART does not take, 0 for none */
};

static void apple_dart_test_sleep_writel(struct apple_dart *dart, u32 value, u32 offset)
{
	struct kunit *test = kunit_get_current_test();
	struct apple_dart_test_sleep *sleep = test ? test->priv : NULL;

	if (sleep && sleep->drop_offset && offset == sleep->drop_offset)
		return;
	/* DISABLE_STREAMS clears ENABLE_STREAMS bits, as the hardware does. */
	if (offset == DART_T8110_DISABLE_STREAMS)
		writel(readl(dart->regs + DART_T8110_ENABLE_STREAMS) & ~value,
		       dart->regs + DART_T8110_ENABLE_STREAMS);
	writel(value, dart->regs + offset);
}

static struct apple_dart *apple_dart_test_slept_dart(struct kunit *test, bool locked, u32 tcr6,
						     bool on6, u32 wake_ttbr6)
{
	struct apple_dart *dart = apple_dart_test_host_dart(test);
	struct apple_dart_test_sleep *sleep;

	sleep = kunit_kzalloc(test, sizeof(*sleep), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, sleep);
	test->priv = sleep;
	kunit_activate_static_stub(test, apple_dart_writel, apple_dart_test_sleep_writel);
	dart->num_streams = 8;
	if (!locked) {
		writel(0, dart->regs + DART_T8110_PROTECT);
		writel(0, dart->regs + DART_T8110_PROTECT_LOCK);
	}
	writel(tcr6, dart->regs + DART_TCR(dart, 6));
	KUNIT_ASSERT_EQ(test, apple_dart_host_power_off(dart), 0);
	/* SID6 on at power-down with nothing in it. */
	if (on6)
		dart->off_streams |= BIT(6);
	/* The wake, as the J604 read it. */
	dart->host_off_slept = true;
	writel(wake_ttbr6, dart->regs + DART_TTBR(dart, 6, 0));
	return dart;
}

/* The J604 case: a TTBR without its valid bit is no loss, on or off, TCR 0 or not. */
static void apple_dart_test_host_power_slept_invalid_ttbr(struct kunit *test)
{
	unsigned int i, variant;

	for (i = 0; i < ARRAY_SIZE(apple_dart_test_wake_ttbr); i++) {
		for (variant = 0; variant < 4; variant++) {
			u32 tcr6 = variant & 1 ? DART_T8110_TCR_TRANSLATE_ENABLE : 0;
			bool on6 = variant & 2;
			struct apple_dart *dart;

			dart = apple_dart_test_slept_dart(test, true, tcr6, on6,
							  apple_dart_test_wake_ttbr[i]);
			KUNIT_EXPECT_EQ_MSG(test, apple_dart_host_power_on(dart), 0,
					    "TTBR0 %08x tcr %08x on %d",
					    apple_dart_test_wake_ttbr[i], tcr6, on6);
			KUNIT_EXPECT_FALSE(test, READ_ONCE(dart->host_off));
			/* Locked: nothing written. */
			KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TTBR(dart, 6, 0)),
					apple_dart_test_wake_ttbr[i]);
			KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_T8110_ENABLE_STREAMS),
					on6 ? BIT(6) : 0U);
		}
	}
}

/* Unlocked, the saved state goes back, and a stream the wake turned on goes off. */
static void apple_dart_test_host_power_slept_write_back(struct kunit *test)
{
	struct apple_dart *dart = apple_dart_test_slept_dart(test, false, 0, false, 0x03200000);

	writel(BIT(6), dart->regs + DART_T8110_ENABLE_STREAMS);
	KUNIT_EXPECT_EQ(test, apple_dart_host_power_on(dart), 0);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TTBR(dart, 6, 0)), 0U);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_T8110_ENABLE_STREAMS), 0U);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(dart->host_off));
}

/* A valid saved TTBR that comes back different: restored if the DART takes it, else lost. */
static void apple_dart_test_host_power_slept_valid_ttbr(struct kunit *test)
{
	const u32 saved = apple_dart_hw_t8110.ttbr_valid | 0x1234;
	const u32 other = apple_dart_hw_t8110.ttbr_valid | 0x5678;
	struct apple_dart_test_sleep *sleep;
	struct apple_dart *dart;

	dart = apple_dart_test_slept_dart(test, true, 0, false, 0);
	writel(other, dart->regs + DART_TTBR(dart, 1, 0));
	KUNIT_EXPECT_EQ(test, apple_dart_host_power_on(dart), -EIO);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TTBR(dart, 1, 0)), other);
	KUNIT_EXPECT_TRUE(test, READ_ONCE(dart->host_off));

	dart = apple_dart_test_slept_dart(test, false, 0, false, 0);
	writel(other, dart->regs + DART_TTBR(dart, 1, 0));
	KUNIT_EXPECT_EQ(test, apple_dart_host_power_on(dart), 0);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TTBR(dart, 1, 0)), saved);

	dart = apple_dart_test_slept_dart(test, false, 0, false, 0);
	sleep = test->priv;
	sleep->drop_offset = DART_TTBR(dart, 1, 0);
	writel(other, dart->regs + DART_TTBR(dart, 1, 0));
	KUNIT_EXPECT_EQ(test, apple_dart_host_power_on(dart), -EIO);
	KUNIT_EXPECT_TRUE(test, READ_ONCE(dart->host_off));
}

/*
 * A valid TTBR the wake gave a stream with no table of ours (J604 1.929 boot 4554d16a: SID6 TCR
 * 0x1 kept, TTBR0 0x01000000, saved 0): on the locked DART it is iBoot's and stays, not written;
 * on an unlocked one it is put back to the saved state. Either way the power-up goes on, unless
 * the stream was on at power-down on the locked DART: power-up would enable it through that
 * table.
 */
static void apple_dart_test_host_power_slept_foreign_valid(struct kunit *test)
{
	const u32 wake = apple_dart_hw_t8110.ttbr_valid | 0x01000000;
	struct apple_dart *dart;

	dart = apple_dart_test_slept_dart(test, true, DART_T8110_TCR_TRANSLATE_ENABLE, false,
					  wake);
	KUNIT_EXPECT_EQ(test, apple_dart_host_power_on(dart), 0);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TTBR(dart, 6, 0)), wake);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(dart->host_off));

	dart = apple_dart_test_slept_dart(test, false, DART_T8110_TCR_TRANSLATE_ENABLE, false,
					  wake);
	KUNIT_EXPECT_EQ(test, apple_dart_host_power_on(dart), 0);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TTBR(dart, 6, 0)), 0U);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(dart->host_off));

	dart = apple_dart_test_slept_dart(test, true, DART_T8110_TCR_TRANSLATE_ENABLE, true, wake);
	KUNIT_EXPECT_EQ(test, apple_dart_host_power_on(dart), -EIO);
	KUNIT_EXPECT_TRUE(test, READ_ONCE(dart->host_off));
}

/* Without a sleep an invalid TTBR that differs is no loss either (a valid one: host_power_lost). */
static void apple_dart_test_host_power_invalid_ttbr_no_sleep(struct kunit *test)
{
	struct apple_dart *dart = apple_dart_test_host_dart(test);

	dart->num_streams = 8;
	KUNIT_ASSERT_EQ(test, apple_dart_host_power_off(dart), 0);
	writel(0x03200000, dart->regs + DART_TTBR(dart, 6, 0));
	KUNIT_EXPECT_EQ(test, apple_dart_host_power_on(dart), 0);
}

/*
 * Generic SID0 DMA while the DCP has the DART powered down: translations,
 * flushes and unmaps use the page tables only, and the power-up flushes.
 */
static void apple_dart_test_host_power_tables(struct kunit *test)
{
	const u64 iova = DCP_DART_ALIAS + 3 * DCP_DART_SLICE + 5 * DCP_DART_PAGE;
	const unsigned int root = (iova >> 25) & 2047, leaf = (iova >> 14) & 2047;
	const u64 pte = (0x12340000ULL >> 4) | 1 | (0xfffULL << 40);
	struct apple_dart *dart = apple_dart_test_host_dart(test);
	struct iommu_iotlb_gather gather;
	struct apple_dart_domain *domain;
	struct apple_dart_dcp *dcp;

	dcp = kunit_kzalloc(test, sizeof(*dcp), GFP_KERNEL);
	domain = kunit_kzalloc(test, sizeof(*domain), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dcp);
	KUNIT_ASSERT_NOT_NULL(test, domain);
	dcp->dart = dart;
	spin_lock_init(&dcp->lock);
	dcp->root = kunit_kzalloc(test, DCP_DART_ENTRIES * sizeof(u64), GFP_KERNEL);
	dcp->table[root] = kunit_kzalloc(test, DCP_DART_ENTRIES * sizeof(u64), GFP_KERNEL);
	dcp->expected[root] = kunit_kzalloc(test, DCP_DART_ENTRIES * sizeof(u64), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dcp->root);
	KUNIT_ASSERT_NOT_NULL(test, dcp->table[root]);
	KUNIT_ASSERT_NOT_NULL(test, dcp->expected[root]);
	dcp->root[root] = 0x5670001;
	dcp->entry[root] = dcp->root[root];
	dcp->table[root][leaf] = pte;
	dcp->expected[root][leaf] = pte;
	dart->frontend[0] = dcp;
	domain->dcp = dcp;

	KUNIT_ASSERT_EQ(test, apple_dart_host_power_off(dart), 0);
	writel(0, dart->regs + DART_T8110_TLB_CMD);	/* Any later command shows here. */

	KUNIT_EXPECT_EQ(test, apple_dart_dcp_translate(dcp, iova + 0x123),
			dcp_dart_pte_phys(pte) | 0x123);
	KUNIT_EXPECT_EQ(test, apple_dart_dcp_domain_flush(domain), 0);
	iommu_iotlb_gather_init(&gather);
	KUNIT_EXPECT_EQ(test, apple_dart_dcp_unmap(dcp, iova, DCP_DART_PAGE, 1, &gather),
			(size_t)DCP_DART_PAGE);
	KUNIT_EXPECT_EQ(test, dcp->table[root][leaf], 0ULL);
	KUNIT_EXPECT_EQ(test, dcp->expected[root][leaf], 0ULL);
	KUNIT_EXPECT_EQ(test, apple_dart_dcp_translate(dcp, iova), (phys_addr_t)0);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(dcp->failed));
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_T8110_TLB_CMD), 0U);

	KUNIT_ASSERT_EQ(test, apple_dart_host_power_on(dart), 0);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_T8110_TLB_CMD), DART_T8110_TLB_CMD_V2);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(dart->host_off));
}
#endif

/* A zeroed 16 KiB page marked reserved, as the firmware's tables are. */
static void apple_dart_test_free_reserved(void *data)
{
	struct page *page = data;

	ClearPageReserved(page);
	__free_pages(page, get_order(SZ_16K));
}

static u64 *apple_dart_test_reserved_table(struct kunit *test)
{
	struct page *page = alloc_pages(GFP_KERNEL | __GFP_ZERO, get_order(SZ_16K));

	KUNIT_ASSERT_NOT_NULL(test, page);
	SetPageReserved(page);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, apple_dart_test_free_reserved, page),
			0);
	return page_address(page);
}

/*
 * fw_mirror from the DART's own state: a T8132 DART its handed-over internal
 * DCP names mirrors when locked without reserved tables and not borrowed; any
 * other locked T8132 DART (the PMP's) keeps the retained-root path.
 */
static void apple_dart_test_t8132_fw_mirror_selection(struct kunit *test)
{
	struct apple_dart dart = { .locked = true };

	KUNIT_EXPECT_TRUE(test, apple_dart_selects_fw_mirror(&dart, NULL, true));
	/* A locked T8132 DART no display processor names: the PMP's. */
	KUNIT_EXPECT_FALSE(test, apple_dart_selects_fw_mirror(&dart, NULL, false));

	dart.locked = false;
	KUNIT_EXPECT_FALSE(test, apple_dart_selects_fw_mirror(&dart, NULL, true));
	dart.locked = true;
	dart.fw_handoff = true;
	KUNIT_EXPECT_FALSE(test, apple_dart_selects_fw_mirror(&dart, NULL, true));
	dart.fw_handoff = false;
	dart.preserve_display = true;
	KUNIT_EXPECT_FALSE(test, apple_dart_selects_fw_mirror(&dart, NULL, true));
}

/*
 * A fw_mirror DART (here a T8132 internal display DART's layout): re-exported
 * firmware segments take the protection of the live leaves that map them
 * (read-only text, cacheable data); a region whose leaf maps another page
 * keeps what it asked for. Any DART that is not fw_mirror is left alone.
 */
static void apple_dart_test_fw_mirror_prot(struct kunit *test)
{
	const u64 fields = GENMASK_ULL(51, 40) | BIT_ULL(0);
	const phys_addr_t text_pa = 0x80000000ULL, data_pa = 0x80100000ULL;
	const u64 dva = 0x10000000000ULL + (3ULL << 25);
	struct iommu_resv_region text = {}, data = {}, moved = {}, mixed = {}, outside = {};
	struct apple_dart_master_cfg master = {};
	struct apple_dart *dart;
	LIST_HEAD(head);
	u64 *root, *leaf;
	void *regs;

	if (PAGE_SIZE < SZ_16K)
		kunit_skip(test, "needs kernel pages of at least 16 KiB");
	dart = kunit_kzalloc(test, sizeof(*dart), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dart);
	dart->dev = kunit_device_register(test, "apple-dart-fw-mirror-prot-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dart->dev);
	regs = vzalloc(APPLE_DART_TEST_REGS_SIZE);
	KUNIT_ASSERT_NOT_NULL(test, regs);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, apple_dart_test_vfree, regs), 0);
	dart->regs = (__force void __iomem *)regs;
	dart->hw = &apple_dart_hw_t8110;
	dart->pgsize = SZ_16K;
	dart->num_streams = 32;
	dart->oas = 42;
	dart->locked = true;
	dart->fw_mirror = true;
	/* The display DARTs' window: 64 GiB at 1 TiB. */
	dart->locked_window[23] = 0x10000000000ULL;
	root = apple_dart_test_reserved_table(test);
	leaf = apple_dart_test_reserved_table(test);
	KUNIT_ASSERT_TRUE(test, IS_ALIGNED(virt_to_phys(root) | virt_to_phys(leaf), SZ_16K));
	writel(((virt_to_phys(root) >> dart->hw->ttbr_shift) << dart->hw->ttbr_addr_field_shift) |
	       dart->hw->ttbr_valid, dart->regs + DART_TTBR(dart, 23, 0));
	root[3] = (virt_to_phys(leaf) >> 4) | BIT_ULL(0);
	/* Text: two read-only pages; data: one read-write page; all cacheable. */
	leaf[0] = fields | (text_pa >> 4) | BIT_ULL(2);
	leaf[1] = fields | ((text_pa + SZ_16K) >> 4) | BIT_ULL(2);
	leaf[2] = fields | (data_pa >> 4);
	/* Two pages that disagree: one read-only, one read-write. */
	leaf[4] = fields | ((data_pa + SZ_32K) >> 4) | BIT_ULL(2);
	leaf[5] = fields | ((data_pa + SZ_32K + SZ_16K) >> 4);
	text = (struct iommu_resv_region){ .start = text_pa, .dva = dva, .length = SZ_32K,
		.prot = IOMMU_READ | IOMMU_WRITE, .type = IOMMU_RESV_TRANSLATED };
	data = (struct iommu_resv_region){ .start = data_pa, .dva = dva + SZ_32K, .length = SZ_16K,
		.prot = IOMMU_READ | IOMMU_WRITE, .type = IOMMU_RESV_TRANSLATED };
	moved = (struct iommu_resv_region){ .start = data_pa + SZ_16K, .dva = dva + SZ_32K,
		.length = SZ_16K, .prot = IOMMU_READ | IOMMU_WRITE, .type = IOMMU_RESV_TRANSLATED };
	mixed = (struct iommu_resv_region){ .start = data_pa + SZ_32K, .dva = dva + SZ_64K,
		.length = SZ_32K, .prot = IOMMU_READ | IOMMU_WRITE, .type = IOMMU_RESV_TRANSLATED };
	/* 64 GiB higher: the same slot bits, outside the window. */
	outside = (struct iommu_resv_region){ .start = text_pa, .dva = dva + SZ_64G,
		.length = SZ_32K, .prot = IOMMU_READ | IOMMU_WRITE, .type = IOMMU_RESV_TRANSLATED };
	list_add_tail(&text.list, &head);
	list_add_tail(&data.list, &head);
	list_add_tail(&moved.list, &head);
	list_add_tail(&mixed.list, &head);
	list_add_tail(&outside.list, &head);
	master.stream_maps[0].dart = dart;
	__set_bit(23, master.stream_maps[0].sidmap);
	pm_runtime_set_active(dart->dev);
	pm_runtime_enable(dart->dev);

	__apple_dart_fw_mirror_prot(&master, dart->dev, &head);
	KUNIT_EXPECT_EQ(test, text.prot, IOMMU_READ | IOMMU_CACHE);
	KUNIT_EXPECT_EQ(test, data.prot, IOMMU_READ | IOMMU_WRITE | IOMMU_CACHE);
	KUNIT_EXPECT_EQ(test, moved.prot, IOMMU_READ | IOMMU_WRITE);
	KUNIT_EXPECT_EQ(test, mixed.prot, IOMMU_READ | IOMMU_WRITE);
	KUNIT_EXPECT_EQ(test, outside.prot, IOMMU_READ | IOMMU_WRITE);

	/* A leaf table outside reserved RAM is never mapped: nothing changes. */
	text.prot = IOMMU_READ | IOMMU_WRITE;
	ClearPageReserved(virt_to_page(leaf));
	__apple_dart_fw_mirror_prot(&master, dart->dev, &head);
	SetPageReserved(virt_to_page(leaf));
	KUNIT_EXPECT_EQ(test, text.prot, IOMMU_READ | IOMMU_WRITE);

	/* A four-level root is not walked: nothing changes. */
	text.prot = IOMMU_READ | IOMMU_WRITE;
	writel(dart->hw->tcr_4level, dart->regs + DART_TCR(dart, 23));
	__apple_dart_fw_mirror_prot(&master, dart->dev, &head);
	writel(0, dart->regs + DART_TCR(dart, 23));
	KUNIT_EXPECT_EQ(test, text.prot, IOMMU_READ | IOMMU_WRITE);

	/*
	 * Not fw_mirror (a locked DART on the retained-root path, such as the
	 * T8132 PMP's), with reserved tables, or unlocked: nothing changes.
	 */
	text.prot = IOMMU_READ | IOMMU_WRITE;
	dart->fw_mirror = false;
	__apple_dart_fw_mirror_prot(&master, dart->dev, &head);
	KUNIT_EXPECT_EQ(test, text.prot, IOMMU_READ | IOMMU_WRITE);
	dart->fw_mirror = true;
	dart->fw_handoff = true;
	__apple_dart_fw_mirror_prot(&master, dart->dev, &head);
	KUNIT_EXPECT_EQ(test, text.prot, IOMMU_READ | IOMMU_WRITE);
	dart->fw_handoff = false;
	dart->locked = false;
	__apple_dart_fw_mirror_prot(&master, dart->dev, &head);
	KUNIT_EXPECT_EQ(test, text.prot, IOMMU_READ | IOMMU_WRITE);
	dart->locked = true;

	/* The same DART back on fw_mirror takes the leaves' protection again. */
	__apple_dart_fw_mirror_prot(&master, dart->dev, &head);
	KUNIT_EXPECT_EQ(test, text.prot, IOMMU_READ | IOMMU_CACHE);
	pm_runtime_disable(dart->dev);
}

static struct apple_dart *apple_dart_test_keep_dart(struct kunit *test, const char *name)
{
	struct apple_dart *dart;

	dart = kunit_kzalloc(test, sizeof(*dart), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dart);
	dart->dev = kunit_device_register(test, name);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dart->dev);
	dev_set_drvdata(dart->dev, dart);
	dart->regs = (__force void __iomem *)kunit_kzalloc(test, SZ_16K, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dart->regs);
	dart->hw = &apple_dart_hw_t8110;
	dart->num_streams = 2;
	return dart;
}

static void apple_dart_test_display_keep(struct kunit *test)
{
	struct device *no_data;
	struct apple_dart *unsaved;
	struct apple_dart *darts[11];
	char name[32];
	unsigned int i;

	no_data = kunit_device_register(test, "apple-dart-keep-none");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, no_data);
	KUNIT_EXPECT_EQ(test, apple_dart_display_keep(no_data, BIT(1), true), -ENODEV);

	unsaved = apple_dart_test_keep_dart(test, "apple-dart-keep-unsaved");
	KUNIT_EXPECT_EQ(test, apple_dart_display_keep(unsaved->dev, BIT(1), false), -ENOENT);

	for (i = 0; i < ARRAY_SIZE(darts); i++) {
		snprintf(name, sizeof(name), "apple-dart-keep-%u", i);
		darts[i] = apple_dart_test_keep_dart(test, name);
		writel(DART_T8110_TCR_TRANSLATE_ENABLE,
		       darts[i]->regs + DART_TCR(darts[i], 1));
		writel(darts[i]->hw->ttbr_valid | (0x1000 + i),
		       darts[i]->regs + DART_TTBR(darts[i], 1, 0));
	}

	/* All 10 display DARTs (5 display processors x 2 DARTs) fit in keep[]. */
	for (i = 0; i < 10; i++)
		KUNIT_ASSERT_EQ(test, apple_dart_display_keep(darts[i]->dev, BIT(1), true), 0);

	/* An 11th DART exceeds the table. */
	KUNIT_EXPECT_EQ(test, apple_dart_display_keep(darts[10]->dev, BIT(1), true), -ENOSPC);

	/* Clobber saved words and confirm every slot restores them cleanly. */
	for (i = 0; i < 10; i++) {
		writel(0, darts[i]->regs + DART_TCR(darts[i], 1));
		writel(0, darts[i]->regs + DART_TTBR(darts[i], 1, 0));
		KUNIT_EXPECT_EQ(test, apple_dart_display_keep(darts[i]->dev, BIT(1), false), 2);
		KUNIT_EXPECT_EQ(test, readl(darts[i]->regs + DART_TCR(darts[i], 1)),
				DART_T8110_TCR_TRANSLATE_ENABLE);
		KUNIT_EXPECT_EQ(test, readl(darts[i]->regs + DART_TTBR(darts[i], 1, 0)),
				darts[i]->hw->ttbr_valid | (0x1000 + i));
		KUNIT_EXPECT_EQ(test, apple_dart_display_keep(darts[i]->dev, BIT(1), false), 0);
	}
}

static struct kunit_case apple_dart_test_cases[] = {
	KUNIT_CASE(apple_dart_test_strict_engines),
	KUNIT_CASE(apple_dart_test_topology),
	KUNIT_CASE(apple_dart_test_iommu_specifiers),
	KUNIT_CASE(apple_dart_test_consumer_window),
	KUNIT_CASE(apple_dart_test_t8122_consumer_window),
	KUNIT_CASE(apple_dart_test_disjoint_consumer_window),
	KUNIT_CASE(apple_dart_test_invalid_consumer_window),
	KUNIT_CASE(apple_dart_test_independent_remap_roots),
	KUNIT_CASE(apple_dart_test_before_attach),
	KUNIT_CASE(apple_dart_test_locked_handoff),
	KUNIT_CASE(apple_dart_test_sync_unknown_roots),
	KUNIT_CASE(apple_dart_test_firmware_roots),
	KUNIT_CASE(apple_dart_test_t8132_fw_mirror_selection),
	KUNIT_CASE(apple_dart_test_fw_mirror_prot),
	KUNIT_CASE(apple_dart_test_display_keep),
	KUNIT_CASE(apple_dart_test_unmap_flush_after_publish_failure),
	KUNIT_CASE(apple_dart_test_gated_commands),
	KUNIT_CASE(apple_dart_test_resume_commands_failure),
	KUNIT_CASE(apple_dart_test_tunnel_restore),
	KUNIT_CASE(apple_dart_test_tunnel_reject_unsafe),
	KUNIT_CASE(apple_dart_test_tunnel_reset_failure),
	KUNIT_CASE(apple_dart_test_failed_host_pm),
	KUNIT_CASE(apple_dart_test_gated_irq),
	KUNIT_CASE(apple_dart_test_resume_retained),
	KUNIT_CASE(apple_dart_test_resume_lost),
	KUNIT_CASE(apple_dart_test_resume_unused),
	KUNIT_CASE(apple_dart_test_resume_retained_each_stream),
	KUNIT_CASE(apple_dart_test_radio_flush_timeout),
	KUNIT_CASE(apple_dart_test_radio_unlock_timeout),
	KUNIT_CASE(apple_dart_test_radio_unlock_stuck),
	KUNIT_CASE(apple_dart_test_resume_reset_retry),
	KUNIT_CASE(apple_dart_test_resume_retained_bypass_t8103),
	KUNIT_CASE(apple_dart_test_resume_retained_bypass_t8110),
#if IS_ENABLED(CONFIG_APPLE_DART_J713_DCP)
	KUNIT_CASE(apple_dart_test_host_power_cycle),
	KUNIT_CASE(apple_dart_test_host_power_lost),
	KUNIT_CASE(apple_dart_test_host_power_refused),
	KUNIT_CASE(apple_dart_test_host_power_tables),
	KUNIT_CASE(apple_dart_test_host_power_slept_invalid_ttbr),
	KUNIT_CASE(apple_dart_test_host_power_slept_write_back),
	KUNIT_CASE(apple_dart_test_host_power_slept_valid_ttbr),
	KUNIT_CASE(apple_dart_test_host_power_slept_foreign_valid),
	KUNIT_CASE(apple_dart_test_host_power_invalid_ttbr_no_sleep),
#endif
	{}
};

static struct kunit_suite apple_dart_test_suite = {
	.name = "apple-dart",
	.test_cases = apple_dart_test_cases,
};

kunit_test_suite(apple_dart_test_suite);
