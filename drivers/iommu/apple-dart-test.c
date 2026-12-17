// SPDX-License-Identifier: GPL-2.0-only
/* Included by apple-dart.c to exercise domain and command lifecycles. */
#include <kunit/device.h>
#include <kunit/of.h>
#include <kunit/static_stub.h>
#include <kunit/test.h>
#include <linux/unaligned.h>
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
	spin_lock_init(&dart->managed_lock);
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
	KUNIT_EXPECT_EQ(test, apple_dart_hw_sync_locked(&cfg, &stream, false, false), 0);
	KUNIT_EXPECT_MEMEQ(test, live, ours, sizeof(live));
	KUNIT_EXPECT_MEMEQ(test, owned, ours, sizeof(owned));
	apple_dart_retire_root(live, owned, ARRAY_SIZE(live));
	KUNIT_EXPECT_EQ(test, live[0], 0ULL);
	KUNIT_EXPECT_EQ(test, live[1], 0ULL);

	/* Older T8110 instances also use the legacy display handoff. */
	dart->hw = &apple_dart_hw_t8110;
	dart->version = 0x0200;
	live[0] = 0x1001;
	KUNIT_EXPECT_EQ(test, apple_dart_hw_sync_locked(&cfg, &stream, false, false), 0);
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
	KUNIT_EXPECT_EQ(test, apple_dart_hw_sync_locked(&cfg, &stream, true, false), 0);
	KUNIT_EXPECT_EQ(test, live[0], 0x1001ULL);
	KUNIT_EXPECT_EQ(test, live[1], 0ULL);
	/* ...but publishing at attach still requires both. */
	KUNIT_EXPECT_EQ(test, apple_dart_hw_sync_locked(&cfg, &stream, false, false), -EIO);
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

	KUNIT_ASSERT_EQ(test, apple_dart_hw_sync_locked(&cfg, &stream, false, false), 0);
	KUNIT_EXPECT_EQ(test, live[0], 0x1001ULL);
	KUNIT_EXPECT_EQ(test, live[1], 0x2001ULL);
	ours[0] = 0x3001;
	KUNIT_EXPECT_EQ(test, apple_dart_hw_sync_locked(&cfg, &stream, false, false), -EBUSY);
	dart->version = 0x0203;
	KUNIT_EXPECT_EQ(test, apple_dart_hw_sync_locked(&cfg, &stream, false, false), -EBUSY);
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
	spin_lock_init(&dart->managed_lock);
	pm_runtime_set_active(dart->dev);
	pm_runtime_enable(dart->dev);
	return dart;
}

static void apple_dart_test_stream_bounds(struct kunit *test)
{
	struct of_phandle_args args = { .args_count = 1 };
	struct apple_dart_master_cfg *cfg;
	struct apple_dart *dart;
	struct device *dev;

	dart = apple_dart_test_t8110(test, "apple-dart-bounds");
	dart->num_streams = 32;
	dart->ias = 36;
	dart->pgsize = SZ_16K;
	dart->dma_max = DMA_BIT_MASK(36);
	dev = kunit_device_register(test, "apple-dart-bounds-master");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	dev->iommu = kunit_kzalloc(test, sizeof(*dev->iommu), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dev->iommu);

	scoped_guard(mutex, &iommu_probe_device_lock) {
		args.args[0] = 32;
		KUNIT_EXPECT_EQ(test, apple_dart_configure_stream(dev, dart, &args), -EINVAL);
		KUNIT_EXPECT_PTR_EQ(test, dev_iommu_priv_get(dev), NULL);
		args.args[0] = U32_MAX;
		KUNIT_EXPECT_EQ(test, apple_dart_configure_stream(dev, dart, &args), -EINVAL);
		KUNIT_EXPECT_PTR_EQ(test, dev_iommu_priv_get(dev), NULL);

		args.args[0] = 31;
		KUNIT_EXPECT_EQ(test, apple_dart_configure_stream(dev, dart, &args), 0);
		cfg = dev_iommu_priv_get(dev);
		KUNIT_EXPECT_NOT_NULL(test, cfg);
		if (cfg) {
			/* Reject a five-cell specifier before narrowing the aperture. */
			args.args_count = 5;
			args.args[0] = 32;
			args.args[4] = SZ_16K;
			KUNIT_EXPECT_EQ(test, apple_dart_configure_stream(dev, dart, &args),
					-EINVAL);
			KUNIT_EXPECT_EQ(test, cfg->dma_max, dart->dma_max);
			KUNIT_EXPECT_EQ(test, cfg->stream_maps[0].sidmap[0], BIT(31));
			apple_dart_free_master(cfg);
		}
	}
	dev->iommu = NULL;
	pm_runtime_disable(dart->dev);
}

static void apple_dart_test_paired_groups(struct kunit *test)
{
	struct apple_dart_master_cfg cfg = {};
	struct iommu_group *group, *found;
	struct apple_dart *first, *second;
	struct device *dev;

	first = apple_dart_test_t8110(test, "apple-dart-group-a");
	second = apple_dart_test_t8110(test, "apple-dart-group-b");
	dev = kunit_device_register(test, "apple-dart-group-master");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	dev->iommu = kunit_kzalloc(test, sizeof(*dev->iommu), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dev->iommu);
	dev->iommu->priv = &cfg;
	cfg.stream_maps[0].dart = first;
	cfg.stream_maps[1].dart = second;
	__set_bit(0, cfg.stream_maps[0].sidmap);
	__set_bit(0, cfg.stream_maps[1].sidmap);

	group = iommu_group_alloc();
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, group);
	second->sid2group[0] = group;
	found = apple_dart_device_group(dev);
	KUNIT_EXPECT_PTR_EQ(test, found, ERR_PTR(-EINVAL));
	if (!IS_ERR(found))
		iommu_group_put(found);

	first->sid2group[0] = group;
	found = apple_dart_device_group(dev);
	KUNIT_EXPECT_PTR_EQ(test, found, group);
	if (!IS_ERR(found))
		iommu_group_put(found);

	second->sid2group[0] = NULL;
	found = apple_dart_device_group(dev);
	KUNIT_EXPECT_PTR_EQ(test, found, ERR_PTR(-EINVAL));
	if (!IS_ERR(found))
		iommu_group_put(found);

	first->sid2group[0] = NULL;
	iommu_group_put(group);
	dev->iommu = NULL;
	pm_runtime_disable(second->dev);
	pm_runtime_disable(first->dev);
}

static void apple_dart_test_multi_dart_pm(struct kunit *test)
{
	struct of_phandle_args args = { .args_count = 1 };
	struct iommu_domain *old = &apple_dart_identity_domain;
	struct iommu_domain *paging = NULL;
	struct apple_dart *darts[3];
	struct device *dev;
	int i, ret = 0;

	dev = kunit_device_register(test, "apple-dart-pm-master");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	darts[0] = apple_dart_test_t8110(test, "apple-dart-pm-a");
	darts[1] = apple_dart_test_t8110(test, "apple-dart-pm-b");
	darts[2] = apple_dart_test_t8110(test, "apple-dart-pm-c");
	dev->iommu = kunit_kzalloc(test, sizeof(*dev->iommu), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dev->iommu);

	/* Each provider contributes its own SID 0, as on the T6031 ANE. */
	scoped_guard(mutex, &iommu_probe_device_lock) {
		for (i = 0; i < ARRAY_SIZE(darts); i++) {
			darts[i]->ias = 36;
			darts[i]->oas = 42;
			darts[i]->pgsize = SZ_16K;
			darts[i]->dma_max = DMA_BIT_MASK(36);
			darts[i]->supports_bypass = true;
			ret = apple_dart_configure_stream(dev, darts[i], &args);
			if (ret)
				break;
		}
	}
	KUNIT_EXPECT_EQ(test, ret, 0);
	if (ret)
		goto out;

	/* A failure on the last provider must unwind both earlier gets. */
	scoped_guard(spinlock_irqsave, &darts[2]->dev->power.lock)
		darts[2]->dev->power.runtime_error = -EIO;
	ret = apple_dart_attach_dev_identity(&apple_dart_identity_domain, dev, NULL);
	KUNIT_EXPECT_EQ(test, ret, -EINVAL);
	for (i = 0; i < ARRAY_SIZE(darts); i++) {
		KUNIT_EXPECT_EQ(test, atomic_read(&darts[i]->dev->power.usage_count), 0);
		KUNIT_EXPECT_EQ(test, readl(darts[i]->regs + DART_TCR(darts[i], 0)), 0U);
	}

	KUNIT_EXPECT_EQ(test, pm_runtime_set_active(darts[2]->dev), 0);
	ret = apple_dart_attach_dev_identity(&apple_dart_identity_domain, dev, NULL);
	KUNIT_EXPECT_EQ(test, ret, 0);
	for (i = 0; i < ARRAY_SIZE(darts); i++) {
		KUNIT_EXPECT_EQ(test, atomic_read(&darts[i]->dev->power.usage_count), 0);
		KUNIT_EXPECT_EQ(test, readl(darts[i]->regs + DART_TCR(darts[i], 0)),
				darts[i]->hw->tcr_bypass);
	}

	/* A T8110 root requires a kernel allocation of at least 16 KiB. */
	if (PAGE_SIZE >= SZ_16K) {
		u32 root;

		paging = apple_dart_domain_alloc_paging(dev);
		KUNIT_EXPECT_NOT_ERR_OR_NULL(test, paging);
		if (IS_ERR_OR_NULL(paging))
			goto out;
		ret = apple_dart_attach_dev_paging(paging, dev, old);
		KUNIT_EXPECT_EQ(test, ret, 0);
		root = readl(darts[0]->regs + DART_TTBR(darts[0], 0, 0));
		KUNIT_EXPECT_TRUE(test, root & DART_T8110_TTBR_VALID);
		for (i = 0; i < ARRAY_SIZE(darts); i++) {
			struct apple_dart *dart = darts[i];

			KUNIT_EXPECT_EQ(test, atomic_read(&dart->dev->power.usage_count), 0);
			KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TCR(dart, 0)),
					dart->hw->tcr_enabled);
			KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TTBR(dart, 0, 0)), root);
		}
		old = paging;
	}

	ret = apple_dart_attach_dev_blocked(&apple_dart_blocked_domain, dev, old);
	KUNIT_EXPECT_EQ(test, ret, 0);
	for (i = 0; i < ARRAY_SIZE(darts); i++) {
		KUNIT_EXPECT_EQ(test, atomic_read(&darts[i]->dev->power.usage_count), 0);
		KUNIT_EXPECT_EQ(test, readl(darts[i]->regs + DART_TCR(darts[i], 0)), 0U);
	}
out:
	if (!IS_ERR_OR_NULL(paging))
		apple_dart_domain_free(paging);
	if (dev_iommu_priv_get(dev))
		apple_dart_release_device(dev);
	dev->iommu = NULL;
	for (i = 0; i < ARRAY_SIZE(darts); i++)
		pm_runtime_disable(darts[i]->dev);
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
	KUNIT_ASSERT_EQ(test, apple_dart_hw_sync_locked(&iop->cfg, &stream, true, false),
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

/*
 * A display DART whose hibernation .restore waits for its display's power-up:
 * its registers aren't touched, while the domain's other DARTs still flush.
 */
static void apple_dart_test_restore_deferred(struct kunit *test)
{
	struct iommu_iotlb_gather gather = { .start = 0, .end = SZ_16K - 1 };
	struct apple_dart_domain *domain;
	struct apple_dart *pending, *other;
	struct io_pgtable *iop;
	u64 ours[] = { 0x3001, 0, 0, 0 };
	u32 sentinel = 0x40;

	if (!IS_ENABLED(CONFIG_HIBERNATION))
		kunit_skip(test, "needs CONFIG_HIBERNATION");
	pending = apple_dart_test_t8110(test, "apple-dart-restore-pending");
	pending->pgsize = SZ_16K;
	pending->restore_pending = true;
	other = apple_dart_test_t8110(test, "apple-dart-restore-other");
	other->pgsize = SZ_16K;

	iop = kunit_kzalloc(test, sizeof(*iop), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, iop);
	iop->cfg.apple_dart_cfg.n_ttbrs = 1;
	iop->cfg.apple_dart_cfg.ttbr[0] = ours;
	domain = kunit_kzalloc(test, sizeof(*domain), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, domain);
	domain->pgtbl_ops = &iop->ops;
	domain->stream_maps[0].dart = pending;
	atomic_long_set(&domain->stream_maps[0].sidmap[0], 1);
	domain->stream_maps[1].dart = other;
	atomic_long_set(&domain->stream_maps[1].sidmap[0], 1);

	writel(sentinel, pending->regs + DART_T8110_TLB_CMD);
	writel(sentinel, other->regs + DART_T8110_TLB_CMD);
	apple_dart_iotlb_sync(&domain->domain, &gather);
	KUNIT_EXPECT_EQ(test, readl(pending->regs + DART_T8110_TLB_CMD), sentinel);
	KUNIT_EXPECT_NE(test, readl(other->regs + DART_T8110_TLB_CMD), sentinel);

	/* A map that would need the loader's live roots fails without a read. */
	pending->fw_mirror = true;
	KUNIT_EXPECT_EQ(test, apple_dart_check_fw_map(domain, 0, 0x80000000ULL,
						      SZ_16K, IOMMU_READ),
			-EBUSY);
	KUNIT_EXPECT_EQ(test, readl(pending->regs + DART_T8110_TLB_CMD), sentinel);

	KUNIT_EXPECT_EQ(test, atomic_read(&pending->dev->power.usage_count), 0);
	KUNIT_EXPECT_EQ(test, atomic_read(&other->dev->power.usage_count), 0);
	pending->restore_pending = false;
	pm_runtime_disable(pending->dev);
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
	spin_lock_init(&dart->managed_lock);
	dev_set_drvdata(dart->dev, dart);
	return dart;
}

static void apple_dart_test_remap_target(struct kunit *test)
{
	struct apple_dart *dart = apple_dart_test_tunnel(test);
	struct apple_dart_stream_map map = { .dart = dart };
	u32 remap = DART_T8110_TCR_REMAP_ENABLE | FIELD_PREP(DART_T8110_TCR_REMAP, 15);
	u32 root = DART_T8110_TTBR_VALID | BIT(8);

	dart->tunneled = false;
	dart->hw = &apple_dart_hw_t8110;
	dart->num_streams = DART_MAX_STREAMS;

	/* A high source can still use the last encodable target. */
	__set_bit(15, map.sidmap);
	__set_bit(255, map.sidmap);
	apple_dart_hw_set_ttbr(&map, 0, SZ_1M);
	apple_dart_hw_enable_translation(&map, 3);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TTBR(dart, 15, 0)), root);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TCR(dart, 15)), dart->hw->tcr_enabled);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TTBR(dart, 255, 0)), 0U);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TCR(dart, 255)), remap);

	/* Target 16 must not wrap to stream 0. Both streams need roots. */
	__clear_bit(15, map.sidmap);
	__set_bit(16, map.sidmap);
	apple_dart_hw_set_ttbr(&map, 0, SZ_1M);
	apple_dart_hw_enable_translation(&map, 3);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TTBR(dart, 16, 0)), root);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TCR(dart, 16)), dart->hw->tcr_enabled);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TTBR(dart, 255, 0)), root);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TCR(dart, 255)), dart->hw->tcr_enabled);

	KUNIT_ASSERT_EQ(test, apple_dart_suspend(dart->dev), 0);
	memset_io(dart->regs, 0, APPLE_DART_TEST_REGS_SIZE);
	KUNIT_ASSERT_EQ(test, apple_dart_resume(dart->dev), 0);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TTBR(dart, 255, 0)), root);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TCR(dart, 255)), dart->hw->tcr_enabled);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TCR(dart, 0)), 0U);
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

static void apple_dart_test_deferred_restore_irq(struct kunit *test)
{
	struct apple_dart *dart = apple_dart_test_tunnel(test);
	struct apple_dart_hw hw = apple_dart_hw_t8103_usb4;

	hw.irq_handler = apple_dart_test_irq_handler;
	dart->hw = &hw;
	pm_runtime_set_active(dart->dev);
	pm_runtime_enable(dart->dev);

	/* display_unpowered gates the fault handler without touching hardware. */
	apple_dart_display_unpowered(dart->dev);
	KUNIT_EXPECT_TRUE(test, dart->display_unpowered);
	KUNIT_EXPECT_EQ(test, apple_dart_irq(0, dart), IRQ_NONE);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TCR(dart, 0)), 0U);
	KUNIT_EXPECT_EQ(test, atomic_read(&dart->dev->power.usage_count), 0);

	/* Thaw / consumer restore clears display_unpowered and re-opens IRQ handling. */
	KUNIT_ASSERT_EQ(test, apple_dart_display_restore(dart->dev), 0);
	KUNIT_EXPECT_FALSE(test, dart->display_unpowered);
	KUNIT_EXPECT_EQ(test, apple_dart_irq(0, dart), IRQ_HANDLED);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TCR(dart, 0)), 0x1234U);
	pm_runtime_barrier(dart->dev);

	if (IS_ENABLED(CONFIG_HIBERNATION)) {
		writel(0, dart->regs + DART_TCR(dart, 0));
		dart->restore_pending = true;
		KUNIT_EXPECT_EQ(test, apple_dart_irq(0, dart), IRQ_NONE);
		KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TCR(dart, 0)), 0U);
		dart->restore_pending = false;
	}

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
	spin_lock_init(&dart->managed_lock);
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

static void apple_dart_test_prores_rpm_link(struct kunit *test)
{
	static const char prores_compat[] = "apple,t6041-prores\0apple,prores";
	static const char t8140_compat[] = "apple,t8140-prores";
	static const char other_compat[] = "apple,t6041-sep";
	struct property prores_prop = {
		.name = "compatible",
		.length = sizeof(prores_compat),
		.value = (void *)prores_compat,
	};
	struct property t8140_prop = {
		.name = "compatible",
		.length = sizeof(t8140_compat),
		.value = (void *)t8140_compat,
	};
	struct property other_prop = {
		.name = "compatible",
		.length = sizeof(other_compat),
		.value = (void *)other_compat,
	};
	struct device_node prores_node = { .properties = &prores_prop };
	struct device_node t8140_node = { .properties = &t8140_prop };
	struct device_node other_node = { .properties = &other_prop };
	struct of_phandle_args args = { .args_count = 1 };
	struct iommu_fwspec prores_fwspec = {};
	struct iommu_fwspec other_fwspec = {};
	struct apple_dart *prores_dart, *other_dart;
	struct device *prores_dev, *other_dev;
	struct iommu_device *iommu;
	int ret;

	prores_dart = apple_dart_test_t8110(test, "apple-dart-prores-rpm");
	prores_dart->ias = 36;
	prores_dart->pgsize = SZ_16K;
	prores_dart->dma_max = DMA_BIT_MASK(36);
	other_dart = apple_dart_test_t8110(test, "apple-dart-other-rpm");
	other_dart->ias = 36;
	other_dart->pgsize = SZ_16K;
	other_dart->dma_max = DMA_BIT_MASK(36);

	prores_dev = kunit_device_register(test, "apple-dart-prores-consumer");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, prores_dev);
	other_dev = kunit_device_register(test, "apple-dart-other-consumer");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, other_dev);

	prores_dev->iommu = kunit_kzalloc(test, sizeof(*prores_dev->iommu), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, prores_dev->iommu);
	prores_dev->iommu->fwspec = &prores_fwspec;
	other_dev->iommu = kunit_kzalloc(test, sizeof(*other_dev->iommu), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, other_dev->iommu);
	other_dev->iommu->fwspec = &other_fwspec;

	/* No OF node keeps DL_FLAG_RPM_ACTIVE. */
	KUNIT_EXPECT_EQ(test, apple_dart_consumer_link_flags(other_dev, other_dart),
			(u32)(DL_FLAG_PM_RUNTIME | DL_FLAG_AUTOREMOVE_SUPPLIER |
			      DL_FLAG_RPM_ACTIVE));

	prores_dev->of_node = &t8140_node;
	KUNIT_EXPECT_EQ(test, apple_dart_consumer_link_flags(prores_dev, prores_dart),
			(u32)(DL_FLAG_PM_RUNTIME | DL_FLAG_AUTOREMOVE_SUPPLIER));

	prores_dev->of_node = &prores_node;
	other_dev->of_node = &other_node;

	KUNIT_EXPECT_EQ(test, apple_dart_consumer_link_flags(prores_dev, prores_dart),
			(u32)(DL_FLAG_PM_RUNTIME | DL_FLAG_AUTOREMOVE_SUPPLIER));
	KUNIT_EXPECT_EQ(test, apple_dart_consumer_link_flags(other_dev, other_dart),
			(u32)(DL_FLAG_PM_RUNTIME | DL_FLAG_AUTOREMOVE_SUPPLIER |
			      DL_FLAG_RPM_ACTIVE));
	other_dart->isp_host = true;
	KUNIT_EXPECT_EQ(test, apple_dart_consumer_link_flags(other_dev, other_dart),
			(u32)DL_FLAG_PM_RUNTIME);
	other_dart->isp_host = false;

	scoped_guard(mutex, &iommu_probe_device_lock) {
		ret = apple_dart_configure_stream(prores_dev, prores_dart, &args);
		KUNIT_EXPECT_EQ(test, ret, 0);
		if (!ret) {
			iommu = apple_dart_probe_device(prores_dev);
			KUNIT_EXPECT_PTR_EQ(test, iommu, &prores_dart->iommu);
		}
		ret = apple_dart_configure_stream(other_dev, other_dart, &args);
		KUNIT_EXPECT_EQ(test, ret, 0);
		if (!ret) {
			iommu = apple_dart_probe_device(other_dev);
			KUNIT_EXPECT_PTR_EQ(test, iommu, &other_dart->iommu);
		}
	}

	/*
	 * ProRes omits DL_FLAG_RPM_ACTIVE so IOMMU probe does not pin its DART
	 * active, while non-RPM consumers keep DL_FLAG_RPM_ACTIVE.
	 */
	KUNIT_EXPECT_EQ(test, atomic_read(&prores_dart->dev->power.usage_count), 0);
	KUNIT_EXPECT_EQ(test, atomic_read(&other_dart->dev->power.usage_count), 1);

	/* Driver core supplier get/put around a failed probe returns usage to 0. */
	pm_runtime_get_suppliers(prores_dev);
	KUNIT_EXPECT_EQ(test, atomic_read(&prores_dart->dev->power.usage_count), 1);
	pm_runtime_put_suppliers(prores_dev);
	KUNIT_EXPECT_EQ(test, atomic_read(&prores_dart->dev->power.usage_count), 0);

	if (dev_iommu_priv_get(prores_dev))
		apple_dart_release_device(prores_dev);
	if (dev_iommu_priv_get(other_dev))
		apple_dart_release_device(other_dev);
	prores_dev->iommu = NULL;
	other_dev->iommu = NULL;
	prores_dev->of_node = NULL;
	other_dev->of_node = NULL;
	kunit_device_unregister(test, prores_dev);
	kunit_device_unregister(test, other_dev);
	KUNIT_EXPECT_EQ(test, atomic_read(&other_dart->dev->power.usage_count), 0);
	pm_runtime_disable(prores_dart->dev);
	pm_runtime_disable(other_dart->dev);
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
	spin_lock_init(&dart->managed_lock);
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

static void apple_dart_test_cache_coherency(struct kunit *test)
{
	struct apple_dart_master_cfg cfg = {};
	struct apple_dart *primary, *secondary;
	struct apple_dart_dcp *dummy_dcp;
	struct device *dev;

	dev = kunit_device_register(test, "apple-dart-coherency-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	dev->iommu = kunit_kzalloc(test, sizeof(*dev->iommu), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dev->iommu);

	primary = kunit_kzalloc(test, sizeof(*primary), GFP_KERNEL);
	secondary = kunit_kzalloc(test, sizeof(*secondary), GFP_KERNEL);
	dummy_dcp = kunit_kzalloc(test, sizeof(*dummy_dcp), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, primary);
	KUNIT_ASSERT_NOT_NULL(test, secondary);
	KUNIT_ASSERT_NOT_NULL(test, dummy_dcp);
	primary->pgsize = PAGE_SIZE;
	secondary->pgsize = PAGE_SIZE;

	dev_assign_dma_coherent(dev, true);

	/* Missing or empty master config cannot advertise cache coherency. */
	KUNIT_EXPECT_FALSE(test, apple_dart_capable(dev, IOMMU_CAP_CACHE_COHERENCY));
	dev->iommu->priv = &cfg;
	KUNIT_EXPECT_FALSE(test, apple_dart_capable(dev, IOMMU_CAP_CACHE_COHERENCY));

	/* Coherent device behind ordinary unlocked DARTs (including per_stream/tunneled). */
	cfg.stream_maps[0].dart = primary;
	cfg.stream_maps[1].dart = secondary;
	KUNIT_EXPECT_TRUE(test, apple_dart_capable(dev, IOMMU_CAP_CACHE_COHERENCY));
	primary->per_stream = true;
	secondary->tunneled = true;
	KUNIT_EXPECT_TRUE(test, apple_dart_capable(dev, IOMMU_CAP_CACHE_COHERENCY));
	KUNIT_EXPECT_FALSE(test,
			   apple_dart_capable(dev, IOMMU_CAP_ENFORCE_CACHE_COHERENCY));

	/* Non-coherent devices must never advertise cache coherency. */
	dev_assign_dma_coherent(dev, false);
	if (!dev_is_dma_coherent(dev))
		KUNIT_EXPECT_FALSE(test,
				   apple_dart_capable(dev, IOMMU_CAP_CACHE_COHERENCY));
	dev_assign_dma_coherent(dev, true);

	/* Any ineligible DART in a multi-DART stream map must reject the device. */
	secondary->pgsize = PAGE_SIZE * 2;
	KUNIT_EXPECT_FALSE(test, apple_dart_capable(dev, IOMMU_CAP_CACHE_COHERENCY));
	secondary->pgsize = PAGE_SIZE;

	secondary->locked = true;
	KUNIT_EXPECT_FALSE(test, apple_dart_capable(dev, IOMMU_CAP_CACHE_COHERENCY));
	secondary->locked = false;

	secondary->managed_sids = BIT(1) | BIT(2);
	KUNIT_EXPECT_FALSE(test, apple_dart_capable(dev, IOMMU_CAP_CACHE_COHERENCY));
	secondary->managed_sids = 0;

	secondary->retained = true;
	KUNIT_EXPECT_FALSE(test, apple_dart_capable(dev, IOMMU_CAP_CACHE_COHERENCY));
	secondary->retained = false;

	secondary->retained_mtp = true;
	KUNIT_EXPECT_FALSE(test, apple_dart_capable(dev, IOMMU_CAP_CACHE_COHERENCY));
	secondary->retained_mtp = false;

	secondary->live_mtp = true;
	KUNIT_EXPECT_FALSE(test, apple_dart_capable(dev, IOMMU_CAP_CACHE_COHERENCY));
	secondary->live_mtp = false;

	secondary->cold_ane = true;
	KUNIT_EXPECT_FALSE(test, apple_dart_capable(dev, IOMMU_CAP_CACHE_COHERENCY));
	secondary->cold_ane = false;

	secondary->isp_host = true;
	KUNIT_EXPECT_FALSE(test, apple_dart_capable(dev, IOMMU_CAP_CACHE_COHERENCY));
	secondary->isp_host = false;

	secondary->preserve_display = true;
	KUNIT_EXPECT_FALSE(test, apple_dart_capable(dev, IOMMU_CAP_CACHE_COHERENCY));
	secondary->preserve_display = false;

	secondary->v27_provider = true;
	KUNIT_EXPECT_FALSE(test, apple_dart_capable(dev, IOMMU_CAP_CACHE_COHERENCY));
	secondary->v27_provider = false;

	secondary->dcp = dummy_dcp;
	KUNIT_EXPECT_FALSE(test, apple_dart_capable(dev, IOMMU_CAP_CACHE_COHERENCY));
	secondary->dcp = NULL;

	secondary->frontend[0] = dummy_dcp;
	KUNIT_EXPECT_FALSE(test, apple_dart_capable(dev, IOMMU_CAP_CACHE_COHERENCY));
	secondary->frontend[0] = NULL;

	KUNIT_EXPECT_TRUE(test, apple_dart_capable(dev, IOMMU_CAP_CACHE_COHERENCY));
	dev->iommu = NULL;
}

/*
 * Unmap retirement. Each source of a failed flush leaves the domain refusing
 * mappings. A DART that can be reached has the domain's streams stopped; one
 * that cannot, or whose streams do not stop, is stuck.
 */
struct apple_dart_test_retire {
	struct apple_dart *stuck;
	int err;
	unsigned int calls;
};

static void apple_dart_test_stuck(struct apple_dart *dart, int err)
{
	struct apple_dart_test_retire *retire = kunit_get_current_test()->priv;

	retire->stuck = dart;
	retire->err = err;
	retire->calls++;
}

static int apple_dart_test_tlb_timeout(struct apple_dart_stream_map *stream_map)
{
	return -ETIMEDOUT;
}

static int apple_dart_test_fw_invalidate_failure(struct apple_dart_stream_map *stream_map,
						 u64 lo, u64 hi)
{
	return -EIO;
}

/* Writes reach everything but the TCRs, as on a DART that does not take them. */
static void apple_dart_test_keep_tcr(struct apple_dart *dart, u32 value, u32 offset)
{
	if (offset >= DART_TCR(dart, 0) && offset <= DART_TCR(dart, dart->num_streams - 1))
		return;
	writel(value, dart->regs + offset);
}

/* A T8110 DART whose streams 0 and 1 translate for a strict domain. */
static struct apple_dart_domain *
apple_dart_test_retire_domain(struct kunit *test, struct apple_dart_test_retire *retire,
			      struct apple_dart **dartp)
{
	struct apple_dart_domain *domain;
	struct apple_dart *dart;
	struct io_pgtable *iop;
	int sid;

	dart = apple_dart_test_t8110(test, "apple-dart-retire");
	dart->num_streams = 2;
	dart->pgsize = SZ_16K;
	dev_set_drvdata(dart->dev, dart);
	for (sid = 0; sid < 2; sid++)
		writel(dart->hw->tcr_enabled, dart->regs + DART_TCR(dart, sid));

	iop = kunit_kzalloc(test, sizeof(*iop), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, iop);
	iop->cfg.apple_dart_cfg.n_ttbrs = 1;
	domain = kunit_kzalloc(test, sizeof(*domain), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, domain);
	domain->pgtbl_ops = &iop->ops;
	domain->domain.type = IOMMU_DOMAIN_DMA;
	domain->stream_maps[0].dart = dart;
	atomic_long_set(&domain->stream_maps[0].sidmap[0], BIT(0) | BIT(1));

	test->priv = retire;
	kunit_activate_static_stub(test, apple_dart_retire_stuck, apple_dart_test_stuck);
	*dartp = dart;
	return domain;
}

/* An unmap of the domain's first 16 KiB: the pages are freed after this. */
static void apple_dart_test_unmap_sync(struct apple_dart_domain *domain)
{
	struct iommu_iotlb_gather gather = { .start = 0, .end = SZ_16K - 1 };

	apple_dart_iotlb_sync(&domain->domain, &gather);
}

static int apple_dart_test_map(struct apple_dart_domain *domain)
{
	size_t mapped = 0;

	return apple_dart_map_pages_unguarded(&domain->domain, 0, 0x10000, SZ_16K, 1,
					      IOMMU_READ | IOMMU_WRITE, GFP_KERNEL, &mapped);
}

/* The domain's streams were stopped, and it takes no mapping any more. */
static void apple_dart_test_expect_fenced(struct kunit *test, struct apple_dart_domain *domain,
					  struct apple_dart *dart,
					  struct apple_dart_test_retire *retire)
{
	KUNIT_EXPECT_EQ(test, retire->calls, 0U);
	KUNIT_EXPECT_TRUE(test, domain->retire_failed);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TCR(dart, 0)), dart->hw->tcr_disabled);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TCR(dart, 1)), dart->hw->tcr_disabled);
	KUNIT_EXPECT_EQ(test, apple_dart_test_map(domain), -EIO);
	KUNIT_EXPECT_EQ(test, atomic_read(&dart->dev->power.usage_count), 0);
}

/* A hardware TLB invalidate that times out */
static void apple_dart_test_retire_tlb_timeout(struct kunit *test)
{
	struct apple_dart_test_retire retire = {};
	struct apple_dart_hw hw = apple_dart_hw_t8110;
	struct apple_dart_domain *domain;
	struct apple_dart *dart;

	domain = apple_dart_test_retire_domain(test, &retire, &dart);
	hw.invalidate_tlb = apple_dart_test_tlb_timeout;
	dart->hw = &hw;
	apple_dart_test_unmap_sync(domain);
	apple_dart_test_expect_fenced(test, domain, dart, &retire);
	pm_runtime_disable(dart->dev);
}

/* A firmware-coordinated range invalidate that fails */
static void apple_dart_test_retire_fw_invalidate(struct kunit *test)
{
	struct apple_dart_test_retire retire = {};
	struct apple_dart_domain *domain;
	struct apple_dart *dart;

	domain = apple_dart_test_retire_domain(test, &retire, &dart);
	dart->fw_mirror = true;
	kunit_activate_static_stub(test, apple_dart_fw_invalidate,
				   apple_dart_test_fw_invalidate_failure);
	apple_dart_test_unmap_sync(domain);
	apple_dart_test_expect_fenced(test, domain, dart, &retire);
	pm_runtime_disable(dart->dev);
}

/*
 * A locked root that cannot be published: live, the streams are stopped; dark,
 * the tables its power-up walks still map the pages, and the DART is stuck.
 */
static void apple_dart_test_retire_publish(struct kunit *test)
{
	struct apple_dart_test_retire retire = {};
	struct apple_dart_domain *domain;
	struct apple_dart *dart;
	struct io_pgtable *iop;
	u64 live[] = { 0x1001, 0, 0, 0 };
	u64 owned[ARRAY_SIZE(live)] = {};
	u64 ours[] = { 0x3001, 0, 0, 0 };

	domain = apple_dart_test_retire_domain(test, &retire, &dart);
	iop = io_pgtable_ops_to_pgtable(domain->pgtbl_ops);
	iop->cfg.apple_dart_cfg.ttbr[0] = ours;
	dart->locked = true;
	dart->pgsize = sizeof(live);
	dart->locked_ttbr[0][0] = live;
	dart->locked_owned[0][0] = owned;

	apple_dart_test_unmap_sync(domain);
	apple_dart_test_expect_fenced(test, domain, dart, &retire);
	KUNIT_EXPECT_EQ(test, live[0], 0x1001ULL);

	domain->retire_failed = false;
	dart->display_dark = true;
	apple_dart_test_unmap_sync(domain);
	KUNIT_EXPECT_EQ(test, retire.calls, 1U);
	KUNIT_EXPECT_PTR_EQ(test, retire.stuck, dart);
	KUNIT_EXPECT_EQ(test, retire.err, -EBUSY);
	KUNIT_EXPECT_TRUE(test, domain->retire_failed);
	pm_runtime_disable(dart->dev);
}

/* A DART runtime PM cannot resume: its registers are not touched, and it is stuck. */
static void apple_dart_test_retire_pm(struct kunit *test)
{
	struct apple_dart_test_retire retire = {};
	struct apple_dart_domain *domain;
	struct apple_dart *dart;

	domain = apple_dart_test_retire_domain(test, &retire, &dart);
	scoped_guard(spinlock_irqsave, &dart->dev->power.lock)
		dart->dev->power.runtime_error = -EIO;
	apple_dart_test_unmap_sync(domain);
	KUNIT_EXPECT_EQ(test, retire.calls, 1U);
	KUNIT_EXPECT_PTR_EQ(test, retire.stuck, dart);
	KUNIT_EXPECT_LT(test, retire.err, 0);
	KUNIT_EXPECT_TRUE(test, domain->retire_failed);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TCR(dart, 0)), dart->hw->tcr_enabled);
	KUNIT_EXPECT_EQ(test, apple_dart_test_map(domain), -EIO);
	KUNIT_EXPECT_EQ(test, atomic_read(&dart->dev->power.usage_count), 0);
	KUNIT_EXPECT_EQ(test, pm_runtime_set_active(dart->dev), 0);
	pm_runtime_disable(dart->dev);
}

/* Streams that do not take the disable: the DART is stuck. */
static void apple_dart_test_retire_unfenced(struct kunit *test)
{
	struct apple_dart_test_retire retire = {};
	struct apple_dart_hw hw = apple_dart_hw_t8110;
	struct apple_dart_domain *domain;
	struct apple_dart *dart;

	domain = apple_dart_test_retire_domain(test, &retire, &dart);
	hw.invalidate_tlb = apple_dart_test_tlb_timeout;
	dart->hw = &hw;
	kunit_activate_static_stub(test, apple_dart_writel, apple_dart_test_keep_tcr);
	apple_dart_test_unmap_sync(domain);
	KUNIT_EXPECT_EQ(test, retire.calls, 1U);
	KUNIT_EXPECT_PTR_EQ(test, retire.stuck, dart);
	KUNIT_EXPECT_EQ(test, retire.err, -ETIMEDOUT);
	KUNIT_EXPECT_TRUE(test, domain->retire_failed);
	pm_runtime_disable(dart->dev);
}

/*
 * Gated commands: the sleep list stopped the streams and flushed the TLB, so
 * nothing fails, and the DART is not touched. A working flush changes
 * nothing either.
 */
static void apple_dart_test_retire_gated_and_clean(struct kunit *test)
{
	struct apple_dart_test_retire retire = {};
	struct apple_dart_domain *domain;
	struct apple_dart *dart;

	domain = apple_dart_test_retire_domain(test, &retire, &dart);
	apple_dart_quiesce_commands(dart->dev);
	apple_dart_test_unmap_sync(domain);
	KUNIT_EXPECT_EQ(test, retire.calls, 0U);
	KUNIT_EXPECT_FALSE(test, domain->retire_failed);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TCR(dart, 0)), dart->hw->tcr_enabled);

	KUNIT_EXPECT_EQ(test, apple_dart_resume_commands(dart->dev), 0);
	apple_dart_test_unmap_sync(domain);
	KUNIT_EXPECT_EQ(test, retire.calls, 0U);
	KUNIT_EXPECT_FALSE(test, domain->retire_failed);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TCR(dart, 1)), dart->hw->tcr_enabled);
	KUNIT_EXPECT_EQ(test, atomic_read(&dart->dev->power.usage_count), 0);
	pm_runtime_disable(dart->dev);
}

/*
 * A full flush retires the queued unmaps of a flush-queue domain only: there a
 * failure stops the streams; in a strict domain it does not.
 */
static void apple_dart_test_retire_flush_queue(struct kunit *test)
{
	struct apple_dart_test_retire retire = {};
	struct apple_dart_hw hw = apple_dart_hw_t8110;
	struct apple_dart_domain *domain;
	struct apple_dart *dart;

	domain = apple_dart_test_retire_domain(test, &retire, &dart);
	hw.invalidate_tlb = apple_dart_test_tlb_timeout;
	dart->hw = &hw;
	apple_dart_flush_iotlb_all(&domain->domain);
	KUNIT_EXPECT_FALSE(test, domain->retire_failed);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TCR(dart, 0)), dart->hw->tcr_enabled);

	domain->domain.type = IOMMU_DOMAIN_DMA_FQ;
	apple_dart_flush_iotlb_all(&domain->domain);
	apple_dart_test_expect_fenced(test, domain, dart, &retire);
	pm_runtime_disable(dart->dev);
}

/*
 * The J313 encoder CPU DART's filter as its loader programs it: TEXT at its physical
 * address (control 0x11) and the window into the DART (0x33). After a deep sleep the
 * ranges read back unchanged and the control words as 0x10 and 0x30.
 */
static const struct apple_dart_dapf_entry apple_dart_test_m1_dapf[] = {
	{ .ctrl = 0x11, .r4 = 1, .start = 0x800a20000ULL, .end = 0x800b33ffcULL },
	{ .ctrl = 0x33, .r4 = 1, .start = 0xf00000000ULL, .end = 0xffffffffcULL },
};

static void apple_dart_test_dapf_t8020_used(struct kunit *test)
{
	struct apple_dart_dapf_entry e[DART_T8020_DAPF_ENTRIES] = {};

	KUNIT_EXPECT_EQ(test, apple_dart_dapf_t8020_used(e, ARRAY_SIZE(e)), 0U);
	memcpy(e, apple_dart_test_m1_dapf, sizeof(apple_dart_test_m1_dapf));
	KUNIT_EXPECT_EQ(test, apple_dart_dapf_t8020_used(e, ARRAY_SIZE(e)), 2U);
	/* A sleep's leftovers: ranges without enable bits keep nothing. */
	e[0].ctrl = 0x10;
	e[1].ctrl = 0x30;
	KUNIT_EXPECT_EQ(test, apple_dart_dapf_t8020_used(e, ARRAY_SIZE(e)), 0U);
	/* A hole before the last enabled entry is kept, so slots stay where they were. */
	e[3] = apple_dart_test_m1_dapf[1];
	KUNIT_EXPECT_EQ(test, apple_dart_dapf_t8020_used(e, ARRAY_SIZE(e)), 4U);
}

static void apple_dart_test_dapf_t8020_same(struct kunit *test)
{
	struct apple_dart_dapf_entry live[2];

	memcpy(live, apple_dart_test_m1_dapf, sizeof(live));
	KUNIT_EXPECT_TRUE(test, apple_dart_dapf_t8020_same(apple_dart_test_m1_dapf, live, 2));
	/* Ends whose low two bits read back set are the same end. */
	live[0].end |= 3;
	KUNIT_EXPECT_TRUE(test, apple_dart_dapf_t8020_same(apple_dart_test_m1_dapf, live, 2));
	/* Control bits above the low byte do not read back. */
	live[1].ctrl |= 0x100;
	KUNIT_EXPECT_TRUE(test, apple_dart_dapf_t8020_same(apple_dart_test_m1_dapf, live, 2));
	/* After a sleep: the same ranges, the enable bits gone. Not the same filter. */
	live[0].ctrl = 0x10;
	KUNIT_EXPECT_FALSE(test, apple_dart_dapf_t8020_same(apple_dart_test_m1_dapf, live, 2));
	memcpy(live, apple_dart_test_m1_dapf, sizeof(live));
	live[1].start = 0;
	KUNIT_EXPECT_FALSE(test, apple_dart_dapf_t8020_same(apple_dart_test_m1_dapf, live, 2));
	memcpy(live, apple_dart_test_m1_dapf, sizeof(live));
	live[0].r4 = 0;
	KUNIT_EXPECT_FALSE(test, apple_dart_dapf_t8020_same(apple_dart_test_m1_dapf, live, 2));
}

/* The write-back on a memory-backed filter window, as a sleep leaves it. */
static void apple_dart_test_dapf_t8020_replay(struct kunit *test)
{
	struct apple_dart_dapf_entry live[2];
	struct apple_dart *dart;
	u8 *win;

	dart = kunit_kzalloc(test, sizeof(*dart), GFP_KERNEL);
	win = kunit_kzalloc(test, DART_T8020_DAPF_ENTRIES * DART_DAPF_STRIDE, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dart);
	KUNIT_ASSERT_NOT_NULL(test, win);
	dart->dev = kunit_device_register(test, "apple-dart-dapf-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dart->dev);
	dart->dapf = (__force void __iomem *)win;

	for (unsigned int i = 0; i < 2; i++) {
		u8 *entry = win + i * DART_DAPF_STRIDE;

		put_unaligned_le32(apple_dart_test_m1_dapf[i].ctrl & 0xf0, entry + 0x00);
		put_unaligned_le32(apple_dart_test_m1_dapf[i].r4, entry + 0x04);
		put_unaligned_le64(apple_dart_test_m1_dapf[i].start, entry + 0x08);
		put_unaligned_le64(apple_dart_test_m1_dapf[i].end, entry + 0x10);
	}
	/* Nothing kept: the filter stays as it is. */
	apple_dart_dapf_replay(dart, false);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(win), 0x10U);

	dart->dapf_saved = kunit_kzalloc(test, sizeof(apple_dart_test_m1_dapf), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dart->dapf_saved);
	memcpy(dart->dapf_saved, apple_dart_test_m1_dapf, sizeof(apple_dart_test_m1_dapf));
	dart->dapf_saved_count = ARRAY_SIZE(apple_dart_test_m1_dapf);
	apple_dart_dapf_replay(dart, false);
	apple_dart_dapf_t8020_read(dart, live, 2);
	KUNIT_EXPECT_TRUE(test, apple_dart_dapf_t8020_same(apple_dart_test_m1_dapf, live, 2));
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(win), 0x11U);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(win + DART_DAPF_STRIDE), 0x33U);

	/*
	 * An intact filter is left alone. Control bits above the low byte are not compared,
	 * so a write would show as them gone.
	 */
	put_unaligned_le32(0x111, win);
	apple_dart_dapf_replay(dart, false);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(win), 0x111U);
	/* Unless asked to always write it. */
	apple_dart_dapf_replay(dart, true);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(win), 0x11U);
}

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
	/* struct apple_dart is larger than a kernel stack: allocate it. */
	struct apple_dart *dart = kunit_kzalloc(test, sizeof(*dart), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, dart);
	dart->locked = true;
	KUNIT_EXPECT_TRUE(test, apple_dart_selects_fw_mirror(dart, NULL, true));
	/* A locked T8132 DART no display processor names: the PMP's. */
	KUNIT_EXPECT_FALSE(test, apple_dart_selects_fw_mirror(dart, NULL, false));

	dart->locked = false;
	KUNIT_EXPECT_FALSE(test, apple_dart_selects_fw_mirror(dart, NULL, true));
	dart->locked = true;
	dart->fw_handoff = true;
	KUNIT_EXPECT_FALSE(test, apple_dart_selects_fw_mirror(dart, NULL, true));
	dart->fw_handoff = false;
	dart->preserve_display = true;
	KUNIT_EXPECT_FALSE(test, apple_dart_selects_fw_mirror(dart, NULL, true));
}

/*
 * Per-DCP handoff classification for T8132 display DARTs: keyed on the owning
 * DCP node's own properties (apple,clock-ids, apple,t8132-dcp-firmware-ready,
 * apple,t8132-dcpext-firmware-ready, apple,dcp-index, and the 26.6.2 fallback
 * when the internal marker is absent), never on MMIO addresses or board checks.
 */
static void apple_dart_test_t8132_dcp_handoff(struct kunit *test)
{
	static const char dcp_compat[] = "apple,t8132-dcp";
	static const char ext_compat[] = "apple,t8132-dcpext";
	static const char status_ok[] = "okay";
	static const char status_dis[] = "disabled";
	__be32 fw_26_5_1[] = { cpu_to_be32(26), cpu_to_be32(5), cpu_to_be32(1) };
	__be32 fw_26_6_2[] = { cpu_to_be32(26), cpu_to_be32(6), cpu_to_be32(2) };
	__be32 fw_27_2[] = { cpu_to_be32(27), cpu_to_be32(2), 0 };
	__be32 ready_1 = cpu_to_be32(1);
	__be32 ready_0 = cpu_to_be32(0);
	__be32 clk_ids[] = { cpu_to_be32(1), cpu_to_be32(2) };
	__be32 idx_0 = cpu_to_be32(0);
	__be32 idx_1 = cpu_to_be32(1);
	__be32 idx_2 = cpu_to_be32(2);
	__be32 idx_3 = cpu_to_be32(3);
	struct property prop_compat = { .name = "compatible" };
	struct property prop_status = { .name = "status" };
	struct property prop_fw = { .name = "apple,firmware-version" };
	struct property prop_ready = { .name = "apple,t8132-dcp-firmware-ready" };
	struct property prop_clocks = { .name = "apple,clock-ids",
					.length = sizeof(clk_ids),
					.value = clk_ids };
	struct property prop_idx = { .name = "apple,dcp-index",
				     .length = sizeof(idx_1) };
	struct device_node np = {};

	/* Non-DCP DARTs are unaffected. */
	KUNIT_EXPECT_EQ(test,
			apple_dart_classify_t8132_dcp(APPLE_DART_T8132_DCP_NONE, NULL),
			APPLE_DART_T8132_DCP_MODE_NONE);

	/* Internal DCP: explicit ready=1 without clocks -> borrowed M4 path. */
	prop_compat.value = (void *)dcp_compat;
	prop_compat.length = sizeof(dcp_compat);
	prop_status.value = (void *)status_ok;
	prop_status.length = sizeof(status_ok);
	prop_fw.value = fw_26_6_2;
	prop_fw.length = sizeof(fw_26_6_2);
	prop_ready.name = "apple,t8132-dcp-firmware-ready";
	prop_ready.value = &ready_1;
	prop_ready.length = sizeof(ready_1);
	prop_compat.next = &prop_status;
	prop_status.next = &prop_fw;
	prop_fw.next = &prop_ready;
	prop_ready.next = NULL;
	np.properties = &prop_compat;

	KUNIT_EXPECT_EQ(test,
			apple_dart_classify_t8132_dcp(APPLE_DART_T8132_DCP_INT_FW, &np),
			APPLE_DART_T8132_DCP_MODE_M4_BORROWED);
	KUNIT_EXPECT_EQ(test,
			apple_dart_classify_t8132_dcp(APPLE_DART_T8132_DCP_INT_DISP, &np),
			APPLE_DART_T8132_DCP_MODE_M4_BORROWED);
	KUNIT_EXPECT_TRUE(test, apple_dart_dcp_firmware(&np));

	/* Internal DCP: explicit ready=0 refuses even with 26.6.2 firmware. */
	prop_ready.value = &ready_0;
	KUNIT_EXPECT_EQ(test,
			apple_dart_classify_t8132_dcp(APPLE_DART_T8132_DCP_INT_FW, &np),
			APPLE_DART_T8132_DCP_MODE_REFUSED);
	KUNIT_EXPECT_FALSE(test, apple_dart_dcp_firmware(&np));

	/*
	 * Internal DCP: clockless non-26.6.2 firmware (e.g. 26.5.1 or 27.2)
	 * with ready=1 must still be refused so it never enters the borrowed
	 * 26.6.2 DART path that iomfb_m4_init() rejects.
	 */
	prop_ready.value = &ready_1;
	prop_fw.value = fw_26_5_1;
	KUNIT_EXPECT_EQ(test,
			apple_dart_classify_t8132_dcp(APPLE_DART_T8132_DCP_INT_FW, &np),
			APPLE_DART_T8132_DCP_MODE_REFUSED);
	KUNIT_EXPECT_EQ(test,
			apple_dart_classify_t8132_dcp(APPLE_DART_T8132_DCP_INT_DISP, &np),
			APPLE_DART_T8132_DCP_MODE_REFUSED);
	KUNIT_EXPECT_FALSE(test, apple_dart_dcp_firmware(&np));
	prop_fw.value = fw_27_2;
	KUNIT_EXPECT_EQ(test,
			apple_dart_classify_t8132_dcp(APPLE_DART_T8132_DCP_INT_FW, &np),
			APPLE_DART_T8132_DCP_MODE_REFUSED);
	KUNIT_EXPECT_FALSE(test, apple_dart_dcp_firmware(&np));
	prop_fw.value = fw_26_6_2;

	/* Internal DCP: absent marker falls back to 26.6.2 (older loader). */
	prop_fw.next = NULL;
	KUNIT_EXPECT_EQ(test,
			apple_dart_classify_t8132_dcp(APPLE_DART_T8132_DCP_INT_FW, &np),
			APPLE_DART_T8132_DCP_MODE_M4_BORROWED);
	KUNIT_EXPECT_TRUE(test, apple_dart_dcp_firmware(&np));

	/* Internal DCP: absent marker with 27.2 and no clocks is refused. */
	prop_fw.value = fw_27_2;
	KUNIT_EXPECT_EQ(test,
			apple_dart_classify_t8132_dcp(APPLE_DART_T8132_DCP_INT_FW, &np),
			APPLE_DART_T8132_DCP_MODE_REFUSED);
	KUNIT_EXPECT_FALSE(test, apple_dart_dcp_firmware(&np));

	/* Internal DCP: v27 clocks with ready=1 (Aura #562) selects fw_mirror. */
	prop_ready.value = &ready_1;
	prop_fw.next = &prop_ready;
	prop_ready.next = &prop_clocks;
	prop_clocks.next = NULL;
	KUNIT_EXPECT_EQ(test,
			apple_dart_classify_t8132_dcp(APPLE_DART_T8132_DCP_INT_FW, &np),
			APPLE_DART_T8132_DCP_MODE_V27_MIRROR);
	KUNIT_EXPECT_EQ(test,
			apple_dart_classify_t8132_dcp(APPLE_DART_T8132_DCP_INT_DISP, &np),
			APPLE_DART_T8132_DCP_MODE_V27_MIRROR);
	KUNIT_EXPECT_FALSE(test, apple_dart_dcp_firmware(&np));

	/* Internal DCP: v27 clocks without marker (older loader) selects fw_mirror. */
	prop_fw.next = &prop_clocks;
	KUNIT_EXPECT_EQ(test,
			apple_dart_classify_t8132_dcp(APPLE_DART_T8132_DCP_INT_FW, &np),
			APPLE_DART_T8132_DCP_MODE_V27_MIRROR);

	/* Internal DCP: v27 clocks with explicit ready=0 is refused. */
	prop_ready.value = &ready_0;
	prop_fw.next = &prop_ready;
	prop_ready.next = &prop_clocks;
	KUNIT_EXPECT_EQ(test,
			apple_dart_classify_t8132_dcp(APPLE_DART_T8132_DCP_INT_FW, &np),
			APPLE_DART_T8132_DCP_MODE_REFUSED);

	/* Disabled internal DCP is always refused. */
	prop_ready.value = &ready_1;
	prop_status.value = (void *)status_dis;
	prop_status.length = sizeof(status_dis);
	KUNIT_EXPECT_EQ(test,
			apple_dart_classify_t8132_dcp(APPLE_DART_T8132_DCP_INT_FW, &np),
			APPLE_DART_T8132_DCP_MODE_REFUSED);

	/* External DCP: dcpext-firmware-ready=1 without clocks -> borrowed M4 path. */
	prop_compat.value = (void *)ext_compat;
	prop_compat.length = sizeof(ext_compat);
	prop_status.value = (void *)status_ok;
	prop_status.length = sizeof(status_ok);
	prop_fw.value = fw_26_6_2;
	prop_ready.name = "apple,t8132-dcpext-firmware-ready";
	prop_ready.value = &ready_1;
	prop_fw.next = &prop_ready;
	prop_ready.next = &prop_idx;
	prop_idx.next = NULL;
	prop_idx.value = &idx_1;
	KUNIT_EXPECT_EQ(test,
			apple_dart_classify_t8132_dcp(APPLE_DART_T8132_DCP_EXT_FW, &np),
			APPLE_DART_T8132_DCP_MODE_M4_BORROWED);
	KUNIT_EXPECT_EQ(test,
			apple_dart_classify_t8132_dcp(APPLE_DART_T8132_DCP_EXT_DISP, &np),
			APPLE_DART_T8132_DCP_MODE_M4_BORROWED);
	KUNIT_EXPECT_TRUE(test, apple_dart_dcp_firmware(&np));
	KUNIT_EXPECT_PTR_EQ(test, apple_dart_t8132_ext_instance(&np), &dcp_adt_external[0]);

	prop_idx.value = &idx_2;
	KUNIT_EXPECT_PTR_EQ(test, apple_dart_t8132_ext_instance(&np), &dcp_adt_external[1]);
	prop_idx.value = &idx_0;
	KUNIT_EXPECT_NULL(test, apple_dart_t8132_ext_instance(&np));
	prop_idx.value = &idx_3;
	KUNIT_EXPECT_NULL(test, apple_dart_t8132_ext_instance(&np));

	/* External DCP: clockless 26.5.1 with ready=1 is refused. */
	prop_fw.value = fw_26_5_1;
	KUNIT_EXPECT_EQ(test,
			apple_dart_classify_t8132_dcp(APPLE_DART_T8132_DCP_EXT_FW, &np),
			APPLE_DART_T8132_DCP_MODE_REFUSED);
	KUNIT_EXPECT_EQ(test,
			apple_dart_classify_t8132_dcp(APPLE_DART_T8132_DCP_EXT_DISP, &np),
			APPLE_DART_T8132_DCP_MODE_REFUSED);
	KUNIT_EXPECT_FALSE(test, apple_dart_dcp_firmware(&np));
	prop_fw.value = fw_26_6_2;

	/* External DCP: missing or zero marker is refused even on 26.6.2. */
	prop_ready.value = &ready_0;
	KUNIT_EXPECT_EQ(test,
			apple_dart_classify_t8132_dcp(APPLE_DART_T8132_DCP_EXT_FW, &np),
			APPLE_DART_T8132_DCP_MODE_REFUSED);
	prop_fw.next = NULL;
	KUNIT_EXPECT_EQ(test,
			apple_dart_classify_t8132_dcp(APPLE_DART_T8132_DCP_EXT_FW, &np),
			APPLE_DART_T8132_DCP_MODE_REFUSED);

	/* External DCP: v27 clocks select fw_mirror even if ready=1 is present. */
	prop_ready.value = &ready_1;
	prop_fw.next = &prop_ready;
	prop_ready.next = &prop_clocks;
	prop_clocks.next = NULL;
	KUNIT_EXPECT_EQ(test,
			apple_dart_classify_t8132_dcp(APPLE_DART_T8132_DCP_EXT_FW, &np),
			APPLE_DART_T8132_DCP_MODE_V27_MIRROR);
	KUNIT_EXPECT_FALSE(test, apple_dart_dcp_firmware(&np));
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
	spin_lock_init(&dart->lock);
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
	pm_runtime_get_noresume(dart->dev);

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

	/*
	 * Gated or runtime-suspended DARTs must never touch MMIO when neither
	 * the locked root physical address nor TCR_4LEVEL is cached.
	 */
	text.prot = IOMMU_READ | IOMMU_WRITE;
	dart->commands_gated = true;
	__apple_dart_fw_mirror_prot(&master, dart->dev, &head);
	dart->commands_gated = false;
	KUNIT_EXPECT_EQ(test, text.prot, IOMMU_READ | IOMMU_WRITE);

	dart->pmp_wake_gated = true;
	__apple_dart_fw_mirror_prot(&master, dart->dev, &head);
	dart->pmp_wake_gated = false;
	KUNIT_EXPECT_EQ(test, text.prot, IOMMU_READ | IOMMU_WRITE);

	dart->host_off = true;
	__apple_dart_fw_mirror_prot(&master, dart->dev, &head);
	dart->host_off = false;
	KUNIT_EXPECT_EQ(test, text.prot, IOMMU_READ | IOMMU_WRITE);

	dart->display_dark = true;
	__apple_dart_fw_mirror_prot(&master, dart->dev, &head);
	dart->display_dark = false;
	KUNIT_EXPECT_EQ(test, text.prot, IOMMU_READ | IOMMU_WRITE);

	dart->display_unpowered = true;
	__apple_dart_fw_mirror_prot(&master, dart->dev, &head);
	dart->display_unpowered = false;
	KUNIT_EXPECT_EQ(test, text.prot, IOMMU_READ | IOMMU_WRITE);

	dart->m5_sleep_owner = dart->dev;
	__apple_dart_fw_mirror_prot(&master, dart->dev, &head);
	dart->m5_sleep_owner = NULL;
	KUNIT_EXPECT_EQ(test, text.prot, IOMMU_READ | IOMMU_WRITE);

	pm_runtime_put_noidle(dart->dev);
	pm_runtime_disable(dart->dev);
	pm_runtime_set_suspended(dart->dev);
	pm_runtime_enable(dart->dev);
	__apple_dart_fw_mirror_prot(&master, dart->dev, &head);
	KUNIT_EXPECT_EQ(test, text.prot, IOMMU_READ | IOMMU_WRITE);

	/*
	 * Once locked_phys and display_tcr_cached are populated, reconciliation
	 * uses cached RAM state without touching MMIO even while suspended and gated.
	 */
	dart->regs = NULL;
	dart->host_off = true;
	dart->locked_phys[23][0] = virt_to_phys(root);
	dart->display_tcr_cached = true;
	__apple_dart_fw_mirror_prot(&master, dart->dev, &head);
	KUNIT_EXPECT_EQ(test, text.prot, IOMMU_READ | IOMMU_CACHE);

	/* A cached four-level stream returns early without MMIO. */
	text.prot = IOMMU_READ | IOMMU_WRITE;
	__set_bit(23, dart->display_tcr_four);
	__apple_dart_fw_mirror_prot(&master, dart->dev, &head);
	KUNIT_EXPECT_EQ(test, text.prot, IOMMU_READ | IOMMU_WRITE);

	pm_runtime_disable(dart->dev);
}

static size_t apple_dart_test_count_and_free_resv(struct list_head *head)
{
	struct iommu_resv_region *r, *tmp;
	size_t count = 0;

	list_for_each_entry_safe(r, tmp, head, list) {
		list_del(&r->list);
		kfree(r);
		count++;
	}
	return count;
}

static void apple_dart_test_fw_resv_regions_pm_guard(struct kunit *test)
{
	struct apple_dart_master_cfg master = {};
	struct dev_iommu iommu = { .priv = &master };
	struct apple_dart *dart;
	struct device *client;
	LIST_HEAD(head);
	u64 *live, *owned;
	void *regs;

	if (PAGE_SIZE < SZ_16K)
		kunit_skip(test, "needs kernel pages of at least 16 KiB");

	dart = kunit_kzalloc(test, sizeof(*dart), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dart);
	spin_lock_init(&dart->lock);
	dart->dev = kunit_device_register(test, "apple-dart-fw-resv-pm-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dart->dev);
	client = kunit_kzalloc(test, sizeof(*client), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, client);
	client->iommu = &iommu;

	dart->hw = &apple_dart_hw_t8110;
	dart->pgsize = SZ_16K;
	dart->num_streams = 32;
	dart->ias = 42;
	dart->oas = 42;
	dart->locked = true;
	dart->fw_mirror = true;
	dart->fw_tree = true;
	dart->locked_window[0] = 0x10000000000ULL;

	master.stream_maps[0].dart = dart;
	__set_bit(0, master.stream_maps[0].sidmap);

	/*
	 * Stream with locked_ttbr == NULL and NULL regs (unattached / idle DART):
	 * must never touch MMIO and must return cleanly with zero regions.
	 */
	pm_runtime_set_suspended(dart->dev);
	pm_runtime_enable(dart->dev);
	apple_dart_get_fw_resv_regions(client, &head);
	KUNIT_EXPECT_EQ(test, apple_dart_test_count_and_free_resv(&head), 0UL);

	live = kunit_kzalloc(test, SZ_16K, GFP_KERNEL);
	owned = kunit_kzalloc(test, SZ_16K, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, live);
	KUNIT_ASSERT_NOT_NULL(test, owned);
	/* Foreign firmware slot at root index 1 (second 64 GiB slot). */
	live[1] = BIT_ULL(0) | (0x80000000ULL >> 4);
	dart->locked_ttbr[0][0] = live;
	dart->locked_owned[0][0] = owned;

	/*
	 * Cached TCR_4LEVEL returns the exact firmware-reserved slot with zero
	 * MMIO even when the DART is runtime-suspended and all gating flags are set.
	 */
	__set_bit(0, dart->display_tcr_four);
	dart->display_tcr_cached = true;
	dart->commands_gated = true;
	dart->pmp_wake_gated = true;
	dart->host_off = true;
	dart->display_dark = true;
	dart->display_unpowered = true;
	dart->m5_sleep_owner = dart->dev;
	apple_dart_get_fw_resv_regions(client, &head);
	KUNIT_EXPECT_EQ(test, apple_dart_test_count_and_free_resv(&head), 1UL);

	/*
	 * Uncached TCR_4LEVEL path: must never read MMIO while runtime-suspended
	 * or while any MMIO gating flag is set.
	 */
	regs = vzalloc(APPLE_DART_TEST_REGS_SIZE);
	KUNIT_ASSERT_NOT_NULL(test, regs);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, apple_dart_test_vfree, regs), 0);
	dart->regs = (__force void __iomem *)regs;
	writel(dart->hw->tcr_4level, dart->regs + DART_TCR(dart, 0));

	dart->display_tcr_cached = false;
	__clear_bit(0, dart->display_tcr_four);
	dart->commands_gated = false;
	dart->pmp_wake_gated = false;
	dart->host_off = false;
	dart->display_dark = false;
	dart->display_unpowered = false;
	dart->m5_sleep_owner = NULL;

	/* Still runtime-suspended -> zero MMIO, zero regions. */
	apple_dart_get_fw_resv_regions(client, &head);
	KUNIT_EXPECT_EQ(test, apple_dart_test_count_and_free_resv(&head), 0UL);

	/* Runtime-active but gated -> zero MMIO, zero regions. */
	pm_runtime_disable(dart->dev);
	pm_runtime_set_active(dart->dev);
	pm_runtime_enable(dart->dev);
	pm_runtime_get_noresume(dart->dev);

	dart->commands_gated = true;
	apple_dart_get_fw_resv_regions(client, &head);
	dart->commands_gated = false;
	KUNIT_EXPECT_EQ(test, apple_dart_test_count_and_free_resv(&head), 0UL);

	dart->pmp_wake_gated = true;
	apple_dart_get_fw_resv_regions(client, &head);
	dart->pmp_wake_gated = false;
	KUNIT_EXPECT_EQ(test, apple_dart_test_count_and_free_resv(&head), 0UL);

	dart->display_dark = true;
	apple_dart_get_fw_resv_regions(client, &head);
	dart->display_dark = false;
	KUNIT_EXPECT_EQ(test, apple_dart_test_count_and_free_resv(&head), 0UL);

	dart->host_off = true;
	apple_dart_get_fw_resv_regions(client, &head);
	dart->host_off = false;
	KUNIT_EXPECT_EQ(test, apple_dart_test_count_and_free_resv(&head), 0UL);

	/* Runtime-active and ungated -> reads DART_TCR safely outside lock-with-PM. */
	apple_dart_get_fw_resv_regions(client, &head);
	KUNIT_EXPECT_EQ(test, apple_dart_test_count_and_free_resv(&head), 1UL);

	pm_runtime_put_noidle(dart->dev);
	pm_runtime_disable(dart->dev);
}

struct apple_dart_test_t8020_inv {
	bool dark;
	u32 tcr0;
	u32 ttbr0;
};

struct apple_dart_test_t8020_ctx {
	struct apple_dart_test_t8020_inv inv[8];
	unsigned int count;
};

static int apple_dart_test_t8020_record_inv(struct apple_dart_stream_map *stream_map)
{
	struct apple_dart *dart = stream_map->dart;
	struct kunit *test = kunit_get_current_test();
	struct apple_dart_test_t8020_ctx *ctx = test ? test->priv : NULL;

	KUNIT_ASSERT_NOT_NULL(test, ctx);
	KUNIT_ASSERT_LT(test, ctx->count, (unsigned int)ARRAY_SIZE(ctx->inv));
	ctx->inv[ctx->count++] = (struct apple_dart_test_t8020_inv){
		.dark = READ_ONCE(dart->display_dark),
		.tcr0 = readl(dart->regs + DART_TCR(dart, 0)),
		.ttbr0 = readl(dart->regs + DART_TTBR(dart, 0, 0)),
	};
	return 0;
}

/*
 * T8020 display DARTs marked dark before stream stop (dcp_ext_idle_off_work())
 * must still save TTBR/TCR/enable state, and on wake must restore TTBR/TCR
 * before display_dark exits so the post-restore TLB invalidation runs.
 */
static void apple_dart_test_t8020_display_streams_dark_order(struct kunit *test)
{
	const u32 streams = BIT(0) | BIT(4);
	const u32 saved_tcr = DART_T8020_TCR_TRANSLATE_ENABLE;
	const u32 saved_ttbr = DART_T8020_TTBR_VALID | 0x4200;
	struct apple_dart_test_t8020_ctx *ctx;
	struct apple_dart_hw hw = apple_dart_hw_t8103;
	struct apple_dart *dart;
	void *regs;

	ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctx);
	dart = kunit_kzalloc(test, sizeof(*dart), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dart);
	dart->dev = kunit_device_register(test, "apple-dart-t8020-dark-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dart->dev);
	regs = vzalloc(APPLE_DART_TEST_REGS_SIZE);
	KUNIT_ASSERT_NOT_NULL(test, regs);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, apple_dart_test_vfree, regs), 0);

	hw.invalidate_tlb = apple_dart_test_t8020_record_inv;
	dart->regs = (__force void __iomem *)regs;
	dart->hw = &hw;
	dart->num_streams = 8;
	spin_lock_init(&dart->lock);
	spin_lock_init(&dart->managed_lock);
	dev_set_drvdata(dart->dev, dart);
	test->priv = ctx;

	writel(saved_tcr, dart->regs + DART_TCR(dart, 0));
	writel(saved_ttbr, dart->regs + DART_TTBR(dart, 0, 0));
	writel(saved_tcr, dart->regs + DART_TCR(dart, 4));
	writel(saved_ttbr | 0x10, dart->regs + DART_TTBR(dart, 4, 0));
	writel(streams, dart->regs + dart->hw->enable_streams);

	/* Mark dark before stopping streams (as dcp_ext_idle_off_work() does). */
	KUNIT_ASSERT_EQ(test, apple_dart_power_dark(dart->dev, true), 0);
	KUNIT_ASSERT_TRUE(test, READ_ONCE(dart->display_dark));
	KUNIT_ASSERT_EQ(test, apple_dart_display_streams(dart->dev, streams, false, true), 0);
	KUNIT_EXPECT_TRUE(test, dart->display_saved);
	KUNIT_EXPECT_TRUE(test, READ_ONCE(dart->host_off));
	KUNIT_EXPECT_EQ(test, dart->display_enable, streams);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + dart->hw->enable_streams), 0U);
	KUNIT_EXPECT_EQ(test, ctx->count, 1U);

	/* Power loss clears registers; wake must restore TTBR/TCR before dark exit. */
	memset_io(dart->regs, 0, APPLE_DART_TEST_REGS_SIZE);
	ctx->count = 0;
	KUNIT_ASSERT_EQ(test, apple_dart_display_streams(dart->dev, streams, true, false), 0);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(dart->display_dark));
	KUNIT_EXPECT_FALSE(test, READ_ONCE(dart->display_tlb_stale));
	KUNIT_EXPECT_FALSE(test, READ_ONCE(dart->host_off));
	KUNIT_EXPECT_FALSE(test, dart->display_saved);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TCR(dart, 0)), saved_tcr);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TTBR(dart, 0, 0)), saved_ttbr);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + dart->hw->enable_streams) & streams, streams);
	/* First invalidation is hw_reset() (pre-restore); second is dark exit (post-restore). */
	KUNIT_ASSERT_EQ(test, ctx->count, 2U);
	KUNIT_EXPECT_EQ(test, ctx->inv[0].tcr0, 0U);
	KUNIT_EXPECT_EQ(test, ctx->inv[0].ttbr0, 0U);
	KUNIT_EXPECT_TRUE(test, ctx->inv[1].dark);
	KUNIT_EXPECT_EQ(test, ctx->inv[1].tcr0, saved_tcr);
	KUNIT_EXPECT_EQ(test, ctx->inv[1].ttbr0, saved_ttbr);

	/*
	 * Clearing display_dark prematurely before display_streams(..., true, false)
	 * would skip the post-restore invalidation and leave display_tlb_stale set.
	 */
	KUNIT_ASSERT_EQ(test, apple_dart_power_dark(dart->dev, true), 0);
	KUNIT_ASSERT_EQ(test, apple_dart_display_streams(dart->dev, streams, false, true), 0);
	memset_io(dart->regs, 0, APPLE_DART_TEST_REGS_SIZE);
	ctx->count = 0;
	KUNIT_ASSERT_EQ(test, apple_dart_power_dark(dart->dev, false), 0);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(dart->display_dark));
	KUNIT_EXPECT_EQ(test, ctx->count, 0U);
	KUNIT_ASSERT_EQ(test, apple_dart_display_streams(dart->dev, streams, true, false), 0);
	KUNIT_EXPECT_EQ(test, ctx->count, 1U);
	KUNIT_EXPECT_TRUE(test, READ_ONCE(dart->display_tlb_stale));
}

/*
 * T6000 display DARTs share the T8020 register layout (42-bit OAS) and must
 * route through apple_dart_t8020_display_streams() so stream 0 (scanout) and
 * stream 4 (PIODMA) TTBR/TCR/enable state are saved before power-down and
 * restored on wake instead of writing T8110 offsets.
 */
static void apple_dart_test_t6000_display_streams_restore(struct kunit *test)
{
	const u32 streams = BIT(0) | BIT(4);
	const u32 saved_tcr = DART_T8020_TCR_TRANSLATE_ENABLE;
	const u32 saved_ttbr0 = DART_T8020_TTBR_VALID | 0x4200;
	const u32 saved_ttbr4 = DART_T8020_TTBR_VALID | 0x4300;
	struct apple_dart_test_t8020_ctx *ctx;
	struct apple_dart_hw hw = apple_dart_hw_t6000;
	struct apple_dart *dart;
	void *regs;

	ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctx);
	dart = kunit_kzalloc(test, sizeof(*dart), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dart);
	dart->dev = kunit_device_register(test, "apple-dart-t6000-disp-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dart->dev);
	regs = vzalloc(APPLE_DART_TEST_REGS_SIZE);
	KUNIT_ASSERT_NOT_NULL(test, regs);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, apple_dart_test_vfree, regs), 0);

	hw.invalidate_tlb = apple_dart_test_t8020_record_inv;
	dart->regs = (__force void __iomem *)regs;
	dart->hw = &hw;
	dart->num_streams = 16;
	spin_lock_init(&dart->lock);
	spin_lock_init(&dart->managed_lock);
	dev_set_drvdata(dart->dev, dart);
	test->priv = ctx;

	writel(saved_tcr, dart->regs + DART_TCR(dart, 0));
	writel(saved_ttbr0, dart->regs + DART_TTBR(dart, 0, 0));
	writel(saved_tcr, dart->regs + DART_TCR(dart, 4));
	writel(saved_ttbr4, dart->regs + DART_TTBR(dart, 4, 0));
	writel(streams, dart->regs + dart->hw->enable_streams);

	KUNIT_ASSERT_EQ(test, apple_dart_display_streams(dart->dev, streams, false, true), 0);
	KUNIT_EXPECT_TRUE(test, dart->display_saved);
	KUNIT_EXPECT_TRUE(test, READ_ONCE(dart->host_off));
	KUNIT_EXPECT_TRUE(test, READ_ONCE(dart->display_dark));
	KUNIT_EXPECT_EQ(test, readl(dart->regs + dart->hw->enable_streams), 0U);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TCR(dart, 0)), saved_tcr);
	KUNIT_EXPECT_EQ(test, ctx->count, 1U);

	/* Power loss clears registers; wake must restore both stream 0 and stream 4. */
	memset_io(dart->regs, 0, APPLE_DART_TEST_REGS_SIZE);
	ctx->count = 0;
	KUNIT_ASSERT_EQ(test, apple_dart_display_streams(dart->dev, streams, true, false), 0);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(dart->display_dark));
	KUNIT_EXPECT_FALSE(test, READ_ONCE(dart->host_off));
	KUNIT_EXPECT_FALSE(test, dart->display_saved);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TCR(dart, 0)), saved_tcr);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TTBR(dart, 0, 0)), saved_ttbr0);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TCR(dart, 4)), saved_tcr);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TTBR(dart, 4, 0)), saved_ttbr4);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + dart->hw->enable_streams) & streams, streams);
	KUNIT_ASSERT_EQ(test, ctx->count, 2U);
	KUNIT_EXPECT_TRUE(test, ctx->inv[1].dark);
	KUNIT_EXPECT_EQ(test, ctx->inv[1].tcr0, saved_tcr);
	KUNIT_EXPECT_EQ(test, ctx->inv[1].ttbr0, saved_ttbr0);
}

/*
 * A locked T6000 DCP DART whose wake boot object keeps the requested active
 * stream (stream 0) intact while an unused stream differs must resume cleanly,
 * whereas a locked DART whose requested active stream lost its translations
 * must still fail with -EIO and keep the stream off.
 */
static void apple_dart_test_t6000_locked_display_streams(struct kunit *test)
{
	const u32 streams = BIT(0);
	const u32 saved_tcr = DART_T8020_TCR_TRANSLATE_ENABLE;
	const u32 saved_ttbr0 = DART_T8020_TTBR_VALID | 0x5100;
	struct apple_dart_test_t8020_ctx *ctx;
	struct apple_dart_hw hw = apple_dart_hw_t6000;
	struct apple_dart *dart;
	void *regs;

	ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctx);
	dart = kunit_kzalloc(test, sizeof(*dart), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dart);
	dart->dev = kunit_device_register(test, "apple-dart-t6000-locked-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dart->dev);
	regs = vzalloc(APPLE_DART_TEST_REGS_SIZE);
	KUNIT_ASSERT_NOT_NULL(test, regs);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, apple_dart_test_vfree, regs), 0);

	hw.invalidate_tlb = apple_dart_test_t8020_record_inv;
	dart->regs = (__force void __iomem *)regs;
	dart->hw = &hw;
	dart->num_streams = 16;
	dart->locked = true;
	spin_lock_init(&dart->lock);
	spin_lock_init(&dart->managed_lock);
	dev_set_drvdata(dart->dev, dart);
	test->priv = ctx;

	writel(DART_T8020_CONFIG_LOCK, dart->regs + DART_T8020_CONFIG);
	writel(saved_tcr, dart->regs + DART_TCR(dart, 0));
	writel(saved_ttbr0, dart->regs + DART_TTBR(dart, 0, 0));
	writel(saved_tcr, dart->regs + DART_TCR(dart, 1));
	writel(streams, dart->regs + dart->hw->enable_streams);

	/* Unused stream 1 changes across power-down while stream 0 stays intact. */
	KUNIT_ASSERT_EQ(test, apple_dart_display_streams(dart->dev, streams, false, true), 0);
	writel(0, dart->regs + DART_TCR(dart, 1));
	KUNIT_ASSERT_EQ(test, apple_dart_display_streams(dart->dev, streams, true, false), 0);
	KUNIT_EXPECT_FALSE(test, READ_ONCE(dart->host_off));
	KUNIT_EXPECT_FALSE(test, READ_ONCE(dart->display_dark));
	KUNIT_EXPECT_EQ(test, readl(dart->regs + dart->hw->enable_streams) & streams, streams);

	/* Active stream 0 itself losing its TTBR while locked must still fail with -EIO. */
	KUNIT_ASSERT_EQ(test, apple_dart_display_streams(dart->dev, streams, false, true), 0);
	writel(0, dart->regs + DART_TTBR(dart, 0, 0));
	KUNIT_ASSERT_EQ(test, apple_dart_display_streams(dart->dev, streams, true, false), -EIO);
	KUNIT_EXPECT_TRUE(test, READ_ONCE(dart->host_off));
	KUNIT_EXPECT_EQ(test, readl(dart->regs + dart->hw->enable_streams) & streams, 0U);
}

/* A locked four-level stream with one firmware page, as a T6050 boot loader hands it over. */
struct apple_dart_test_four {
	struct apple_dart_master_cfg master;
	struct apple_dart *dart;
	u64 *root;
};

static const u64 apple_dart_test_four_dva = 0x10000000000ULL + SZ_16K;
static const phys_addr_t apple_dart_test_four_pa = 0x80200000ULL;

static void apple_dart_test_four_setup(struct kunit *test, struct apple_dart_test_four *four)
{
	const u64 fields = GENMASK_ULL(51, 40) | BIT_ULL(0);
	struct apple_dart *dart;
	u64 *mid, *leaf;
	void *regs;

	dart = kunit_kzalloc(test, sizeof(*dart), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dart);
	dart->dev = kunit_device_register(test, "apple-dart-four-level-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dart->dev);
	regs = vzalloc(APPLE_DART_TEST_REGS_SIZE);
	KUNIT_ASSERT_NOT_NULL(test, regs);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, apple_dart_test_vfree, regs), 0);
	dart->regs = (__force void __iomem *)regs;
	dart->hw = &apple_dart_hw_t8110;
	dart->version = 0x0204;
	dart->pgsize = SZ_16K;
	dart->ias = 42;
	dart->oas = 42;
	dart->num_streams = 32;
	dart->locked = true;
	dart->fw_mirror = true;
	dart->fw_tree = true;
	spin_lock_init(&dart->lock);
	spin_lock_init(&dart->managed_lock);

	/* Root entry 16 (1 TiB) -> table entry 0 -> page 1: the firmware's buffer. */
	four->root = apple_dart_test_reserved_table(test);
	mid = apple_dart_test_reserved_table(test);
	leaf = apple_dart_test_reserved_table(test);
	four->root[16] = (virt_to_phys(mid) >> 4) | BIT_ULL(0);
	mid[0] = (virt_to_phys(leaf) >> 4) | BIT_ULL(0);
	leaf[1] = fields | (apple_dart_test_four_pa >> 4);
	writel(((virt_to_phys(four->root) >> dart->hw->ttbr_shift) <<
		dart->hw->ttbr_addr_field_shift) | dart->hw->ttbr_valid,
	       dart->regs + DART_TTBR(dart, 23, 0));
	writel(dart->hw->tcr_4level, dart->regs + DART_TCR(dart, 23));

	four->dart = dart;
	four->master.stream_maps[0].dart = dart;
	__set_bit(23, four->master.stream_maps[0].sidmap);
	/* The display DCPs' window: 3 TiB at 1 TiB. */
	four->master.dma_min = 0x10000000000ULL;
	four->master.dma_max = 0x3ffffffffffULL;
}

static void apple_dart_test_four_teardown(struct apple_dart_test_four *four,
					  struct apple_dart_domain *domain)
{
	apple_dart_free_fw_tree(four->dart, four->dart->locked_fw_tree[23]);
	four->dart->locked_fw_tree[23] = NULL;
	free_io_pgtable_ops(domain->pgtbl_ops);
}

/*
 * A running co-processor handed over on a locked four-level stream (a T6050
 * external DCP with its live RTKit session): the boot loader re-exports the
 * firmware's buffers as iommu-addresses inside the root slot firmware holds.
 * The domain imports that root when it is finalized, so the firmware's page
 * already resolves and the core does not copy it into Linux's table, and the
 * attach then publishes nothing into the firmware slot. A copy there is what
 * the attach refuses with -EBUSY.
 */
static void apple_dart_test_four_level_live_import(struct kunit *test)
{
	struct apple_dart_test_four four = {};
	struct apple_dart_domain *domain;
	struct io_pgtable_cfg *cfg;
	struct apple_dart_stream_map stream = {};
	size_t mapped = 0;
	u64 slot;
	int ret;

	if (PAGE_SIZE < SZ_16K)
		kunit_skip(test, "needs kernel pages of at least 16 KiB");
	apple_dart_test_four_setup(test, &four);
	slot = four.root[16];
	domain = kunit_kzalloc(test, sizeof(*domain), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, domain);
	mutex_init(&domain->init_lock);

	KUNIT_ASSERT_EQ(test, apple_dart_finalize_domain(domain, &four.master), 0);
	cfg = &io_pgtable_ops_to_pgtable(domain->pgtbl_ops)->cfg;
	KUNIT_EXPECT_EQ(test, cfg->apple_dart_cfg.n_levels, 4U);
	KUNIT_EXPECT_NOT_NULL(test, four.dart->locked_ttbr[23][0]);
	KUNIT_EXPECT_NOT_NULL(test, four.dart->locked_fw_tree[23]);
	KUNIT_EXPECT_TRUE(test, test_bit(23, domain->fw_sidmap[0]));
	/* What iommu_create_device_fw_mappings() asks before it maps a region. */
	KUNIT_EXPECT_EQ(test, apple_dart_iova_to_phys(&domain->domain, apple_dart_test_four_dva),
			apple_dart_test_four_pa);

	/* The attach publishes nothing into the slot firmware holds. */
	stream.dart = four.dart;
	__set_bit(23, stream.sidmap);
	KUNIT_EXPECT_EQ(test, apple_dart_hw_sync_locked(cfg, &stream, false, false), 0);
	KUNIT_EXPECT_EQ(test, four.root[16], slot);

	/* A Linux copy of the same page in that slot is refused, the slot kept. */
	ret = domain->pgtbl_ops->map_pages(domain->pgtbl_ops, apple_dart_test_four_dva,
					   apple_dart_test_four_pa, SZ_16K, 1,
					   IOMMU_READ | IOMMU_WRITE, GFP_KERNEL, &mapped);
	KUNIT_ASSERT_EQ(test, ret, 0);
	KUNIT_EXPECT_EQ(test, apple_dart_hw_sync_locked(cfg, &stream, false, false), -EBUSY);
	KUNIT_EXPECT_EQ(test, four.root[16], slot);

	apple_dart_test_four_teardown(&four, domain);
}

/* A four-level stream whose firmware subtrees are not recorded keeps its root until attach. */
static void apple_dart_test_four_level_no_tree(struct kunit *test)
{
	struct apple_dart_test_four four = {};
	struct apple_dart_domain *domain;

	if (PAGE_SIZE < SZ_16K)
		kunit_skip(test, "needs kernel pages of at least 16 KiB");
	apple_dart_test_four_setup(test, &four);
	four.dart->fw_tree = false;
	domain = kunit_kzalloc(test, sizeof(*domain), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, domain);
	mutex_init(&domain->init_lock);

	KUNIT_ASSERT_EQ(test, apple_dart_finalize_domain(domain, &four.master), 0);
	KUNIT_EXPECT_NULL(test, four.dart->locked_ttbr[23][0]);
	KUNIT_EXPECT_FALSE(test, test_bit(23, domain->fw_sidmap[0]));
	KUNIT_EXPECT_EQ(test, apple_dart_iova_to_phys(&domain->domain, apple_dart_test_four_dva),
			(phys_addr_t)0);
	apple_dart_test_four_teardown(&four, domain);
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

struct apple_dart_test_dark_writer_ctx {
	struct delayed_work work;
	struct apple_dart *dart;
	bool published;
};

static struct apple_dart_test_dark_writer_ctx *apple_dart_test_v27_writer_ctx;
static unsigned int apple_dart_test_v27_flush_calls;
static bool apple_dart_test_v27_flush_saw_published;
static unsigned int apple_dart_test_v27_flush_saw_dark_writers;

static void apple_dart_test_dark_writer_fn(struct work_struct *work)
{
	struct apple_dart_test_dark_writer_ctx *ctx =
		container_of(to_delayed_work(work), struct apple_dart_test_dark_writer_ctx, work);
	unsigned long flags;

	WRITE_ONCE(ctx->published, true);
	spin_lock_irqsave(&ctx->dart->managed_lock, flags);
	WRITE_ONCE(ctx->dart->display_tlb_stale, true);
	ctx->dart->display_dark_writers--;
	spin_unlock_irqrestore(&ctx->dart->managed_lock, flags);
}

static int apple_dart_test_v27_cycle_flush_record(struct apple_dart *d)
{
	unsigned long flags;

	spin_lock_irqsave(&d->managed_lock, flags);
	apple_dart_test_v27_flush_saw_dark_writers = d->display_dark_writers;
	spin_unlock_irqrestore(&d->managed_lock, flags);
	apple_dart_test_v27_flush_saw_published =
		apple_dart_test_v27_writer_ctx &&
		READ_ONCE(apple_dart_test_v27_writer_ctx->published);
	apple_dart_test_v27_flush_calls++;
	return 0;
}

static int apple_dart_test_v27_cycle_flush_timeout(struct apple_dart *d)
{
	return -ETIMEDOUT;
}

static int apple_dart_test_v27_cycle_off(struct apple_dart *dart,
					 struct device *owner,
					 struct apple_dart_v27_cycle **cycle)
{
	struct device *dev = dart->dev;
	struct device_driver *driver;
	int ret;

	guard(device)(dev);
	driver = dev->driver;
	dev->driver = &apple_dart_driver.driver;
	ret = apple_dart_v27_cycle_off(dev, owner, cycle);
	dev->driver = driver;

	return ret;
}

static void apple_dart_test_v27_cycle_errors(struct kunit *test)
{
	struct apple_dart_test_dark_writer_ctx *writer_ctx;
	struct apple_dart_v27_cycle *cycle = NULL;
	struct apple_dart *dart;
	struct device *owner;
	const u32 busy_cmd = DART_T8110_TLB_CMD_BUSY |
			     FIELD_PREP(DART_T8110_TLB_CMD_OP, DART_T8110_TLB_CMD_OP_FLUSH_SID);

	owner = kunit_device_register(test, "apple-dart-v27-cycle-owner");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, owner);

	dart = apple_dart_test_keep_dart(test, "apple-dart-v27-cycle-test");
	dart->version = 0x0200;
	spin_lock_init(&dart->lock);
	spin_lock_init(&dart->managed_lock);

	writer_ctx = kunit_kzalloc(test, sizeof(*writer_ctx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, writer_ctx);

	/* Failed dark-mode entry must abort before gating commands. */
	dart->display_writers = 1;
	KUNIT_EXPECT_EQ(test, apple_dart_test_v27_cycle_off(dart, owner, &cycle), -EBUSY);
	KUNIT_EXPECT_NULL(test, cycle);
	KUNIT_EXPECT_FALSE(test, dart->display_dark);
	KUNIT_EXPECT_FALSE(test, dart->commands_gated);
	dart->display_writers = 0;

	/*
	 * Busy TLB command port during cycle_off() rollback must wait for idle
	 * before issuing FLUSH_ALL, leave the busy command register untouched,
	 * and keep the DART dark, gated, and marked stale.
	 */
	writel(FIELD_PREP(DART_T8110_PARAMS2_READ_PORTS, 1), dart->regs + DART_PARAMS2);
	writel(busy_cmd, dart->regs + DART_T8110_TLB_CMD);
	KUNIT_EXPECT_EQ(test, apple_dart_test_v27_cycle_off(dart, owner, &cycle), -ETIMEDOUT);
	KUNIT_EXPECT_NULL(test, cycle);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_T8110_TLB_CMD), busy_cmd);
	KUNIT_EXPECT_TRUE(test, dart->display_dark);
	KUNIT_EXPECT_TRUE(test, dart->commands_gated);
	KUNIT_EXPECT_TRUE(test, dart->display_tlb_stale);

	/*
	 * In-flight dark writer during cycle_on() release must drain before the
	 * final TLB flush runs and before display_dark/commands_gated clear.
	 */
	writel(0, dart->regs + DART_T8110_TLB_CMD);
	dart->display_dark = false;
	dart->commands_gated = false;
	dart->display_tlb_stale = false;
	KUNIT_ASSERT_EQ(test, apple_dart_test_v27_cycle_off(dart, owner, &cycle), 0);
	KUNIT_ASSERT_NOT_NULL(test, cycle);
	writer_ctx->dart = dart;
	writer_ctx->published = false;
	INIT_DELAYED_WORK(&writer_ctx->work, apple_dart_test_dark_writer_fn);
	apple_dart_test_v27_writer_ctx = writer_ctx;
	apple_dart_test_v27_flush_calls = 0;
	apple_dart_test_v27_flush_saw_published = false;
	apple_dart_test_v27_flush_saw_dark_writers = 99;
	dart->display_dark_writers = 1;
	dart->display_tlb_stale = true;
	kunit_activate_static_stub(test, apple_dart_v27_cycle_flush,
				   apple_dart_test_v27_cycle_flush_record);
	schedule_delayed_work(&writer_ctx->work, usecs_to_jiffies(2000));
	KUNIT_EXPECT_EQ(test, apple_dart_v27_cycle_on(cycle), 0);
	flush_delayed_work(&writer_ctx->work);
	apple_dart_test_v27_writer_ctx = NULL;
	KUNIT_EXPECT_EQ(test, apple_dart_test_v27_flush_calls, 1U);
	KUNIT_EXPECT_TRUE(test, apple_dart_test_v27_flush_saw_published);
	KUNIT_EXPECT_EQ(test, apple_dart_test_v27_flush_saw_dark_writers, 0U);
	KUNIT_EXPECT_FALSE(test, dart->display_dark);
	KUNIT_EXPECT_FALSE(test, dart->commands_gated);
	KUNIT_EXPECT_FALSE(test, dart->display_tlb_stale);

	/*
	 * A dark writer that fails to drain must leave the DART dark, gated,
	 * and stale without running the final flush.
	 */
	apple_dart_test_v27_flush_calls = 0;
	KUNIT_ASSERT_EQ(test, apple_dart_test_v27_cycle_off(dart, owner, &cycle), 0);
	KUNIT_ASSERT_NOT_NULL(test, cycle);
	dart->display_dark_writers = 1;
	KUNIT_EXPECT_EQ(test, apple_dart_v27_cycle_on(cycle), -EBUSY);
	KUNIT_EXPECT_EQ(test, apple_dart_test_v27_flush_calls, 0U);
	KUNIT_EXPECT_TRUE(test, dart->display_dark);
	KUNIT_EXPECT_TRUE(test, dart->commands_gated);
	KUNIT_EXPECT_TRUE(test, dart->display_tlb_stale);
	dart->display_dark_writers = 0;

	/*
	 * Idle-check rollback whose TLB flush times out must leave the DART
	 * dark, gated, and marked stale rather than live with a dirty TLB.
	 */
	dart->display_dark = false;
	dart->commands_gated = false;
	dart->display_tlb_stale = false;
	kunit_activate_static_stub(test, apple_dart_v27_cycle_flush,
				   apple_dart_test_v27_cycle_flush_timeout);
	writel(0, dart->regs + DART_PARAMS2);
	KUNIT_EXPECT_EQ(test, apple_dart_test_v27_cycle_off(dart, owner, &cycle), -ETIMEDOUT);
	KUNIT_EXPECT_NULL(test, cycle);
	KUNIT_EXPECT_TRUE(test, dart->display_dark);
	KUNIT_EXPECT_TRUE(test, dart->commands_gated);
	KUNIT_EXPECT_TRUE(test, dart->display_tlb_stale);

	/*
	 * Same invariant on cycle_on(): if the post-lit TLB flush fails, the
	 * DART returns to dark and gated with display_tlb_stale set.
	 */
	dart->display_dark = false;
	dart->commands_gated = false;
	dart->display_tlb_stale = false;
	writel(FIELD_PREP(DART_T8110_PARAMS2_READ_PORTS, 1), dart->regs + DART_PARAMS2);
	KUNIT_ASSERT_EQ(test, apple_dart_test_v27_cycle_off(dart, owner, &cycle), 0);
	KUNIT_ASSERT_NOT_NULL(test, cycle);
	KUNIT_EXPECT_EQ(test, apple_dart_v27_cycle_on(cycle), -ETIMEDOUT);
	KUNIT_EXPECT_TRUE(test, dart->display_dark);
	KUNIT_EXPECT_TRUE(test, dart->commands_gated);
	KUNIT_EXPECT_TRUE(test, dart->display_tlb_stale);
}

/* Exercise the firmware-reservation callback, including the OF default prot. */
static void apple_dart_test_ave_text_prot(struct kunit *test)
{
	struct iommu_fwspec fwspec = {};
	struct dev_iommu iommu = { .fwspec = &fwspec };
	struct device_node *np __free(device_node) = NULL;
	struct iommu_resv_region *region;
	struct device *dev;
	LIST_HEAD(regions);
	unsigned int count = 0;
	u32 na, ns;

	/* The fixture describes a 64-bit root bus like the AVE's. */
	if (of_property_read_u32(of_root, "#address-cells", &na) || na != 2 ||
	    of_property_read_u32(of_root, "#size-cells", &ns) || ns != 2)
		kunit_skip(test, "requires a root bus with 64-bit address and size cells");

	KUNIT_ASSERT_EQ(test, of_overlay_apply_kunit(test, apple_dart_ave_text_test), 0);
	np = of_find_node_by_path("/kunit-ave-bus/encoder");
	KUNIT_ASSERT_NOT_NULL(test, np);
	dev = kunit_kzalloc(test, sizeof(*dev), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dev);
	dev->of_node = np;
	dev->iommu = &iommu;
	fwspec.iommu_fwnode = of_fwnode_handle(np);

	apple_dart_get_resv_regions(dev, &regions);
	list_for_each_entry(region, &regions, list) {
		int prot = IOMMU_READ | IOMMU_CACHE;

		if (region->dva == 0x10000000000ULL) {
			KUNIT_EXPECT_EQ(test, region->start, 0x120000000ULL);
			KUNIT_EXPECT_EQ(test, region->length, 0x154000);
		} else {
			KUNIT_EXPECT_EQ(test, region->dva, 0x10000154000ULL);
			KUNIT_EXPECT_EQ(test, region->start, 0x120154000ULL);
			KUNIT_EXPECT_EQ(test, region->length, 0x134000);
			prot |= IOMMU_WRITE;
		}
		KUNIT_EXPECT_EQ(test, region->type, IOMMU_RESV_TRANSLATED);
		KUNIT_EXPECT_EQ(test, region->prot, prot);
		count++;
	}
	KUNIT_EXPECT_EQ(test, count, 2);
	iommu_put_resv_regions(dev, &regions);
}

static void apple_dart_test_hib_defer_probe(struct kunit *test)
{
	KUNIT_EXPECT_FALSE(test, apple_dart_hib_defer_probe(false, false));
	KUNIT_EXPECT_FALSE(test, apple_dart_hib_defer_probe(false, true));
	KUNIT_EXPECT_FALSE(test, apple_dart_hib_defer_probe(true, false));
	KUNIT_EXPECT_TRUE(test, apple_dart_hib_defer_probe(true, true));
}

static void apple_dart_test_streams_translated(struct kunit *test)
{
	struct apple_dart *dart = apple_dart_test_tunnel(test);
	u32 tcr_4l = DART_T8110_TCR_TRANSLATE_ENABLE | DART_T8110_TCR_FOUR_LEVEL;
	unsigned int sid;

	dart->tunneled = false;
	dart->hw = &apple_dart_hw_t8110;
	dart->num_streams = 16;
	dart->four_level = true;
	dart->version = 0x0204;

	/* Zeroed registers (or non-readback bypass) must not match translated. */
	KUNIT_EXPECT_FALSE(test, apple_dart_streams_translated(dart));

	/* All streams in 4-level translation with valid TTBR must match. */
	for (sid = 0; sid < dart->num_streams; sid++) {
		writel(tcr_4l, dart->regs + DART_TCR(dart, sid));
		writel(DART_T8110_TTBR_VALID | 0x10000004U,
		       dart->regs + DART_TTBR(dart, sid, 0));
	}
	KUNIT_EXPECT_TRUE(test, apple_dart_streams_translated(dart));

	/* Missing FOUR_LEVEL bit on a four-level DART must not match. */
	writel(DART_T8110_TCR_TRANSLATE_ENABLE, dart->regs + DART_TCR(dart, 1));
	KUNIT_EXPECT_FALSE(test, apple_dart_streams_translated(dart));
	writel(tcr_4l, dart->regs + DART_TCR(dart, 1));

	/* Invalid TTBR on any stream must not match. */
	writel(0, dart->regs + DART_TTBR(dart, 0, 0));
	KUNIT_EXPECT_FALSE(test, apple_dart_streams_translated(dart));
}

static void apple_dart_test_cold_sep_handoff(struct kunit *test)
{
	struct apple_dart *dart = apple_dart_test_tunnel(test);

	dart->tunneled = false;
	dart->hw = &apple_dart_hw_gen3;
	dart->cold_gen3 = true;
	dart->cold_gen3_sids = BIT(0);
	dart->cold_gen3_4level = true;
	dart->num_streams = 3;
	dart->four_level = true;
	dart->version = 0x300;

	/* Stage 2 enabled SID 0 with TRANSLATE_ENABLE and valid TTBR. */
	writel(BIT(0), dart->regs + dart->hw->enable_streams);
	writel(DART_T8110_TCR_TRANSLATE_ENABLE, dart->regs + DART_TCR(dart, 0));
	writel(DART_T8110_TTBR_VALID | 0x10000004U,
	       dart->regs + DART_TTBR(dart, 0, 0));

	/* Without /chosen/aurora,sep-handoff, enabled SID 0 must be rejected. */
	KUNIT_EXPECT_FALSE(test, apple_dart_cold_sep_handoff_valid(dart, false));

	/* With /chosen/aurora,sep-handoff, both 3-level and 4-level TCR match. */
	KUNIT_EXPECT_TRUE(test, apple_dart_cold_sep_handoff_valid(dart, true));
	writel(DART_T8110_TCR_TRANSLATE_ENABLE | DART_T8110_TCR_FOUR_LEVEL,
	       dart->regs + DART_TCR(dart, 0));
	KUNIT_EXPECT_TRUE(test, apple_dart_cold_sep_handoff_valid(dart, true));

	/* Bypass TCR must be rejected. */
	writel(DART_T8110_TCR_BYPASS_DART | DART_T8110_TCR_BYPASS_DAPF,
	       dart->regs + DART_TCR(dart, 0));
	KUNIT_EXPECT_FALSE(test, apple_dart_cold_sep_handoff_valid(dart, true));
	writel(DART_T8110_TCR_TRANSLATE_ENABLE, dart->regs + DART_TCR(dart, 0));

	/* Invalid TTBR must be rejected. */
	writel(0, dart->regs + DART_TTBR(dart, 0, 0));
	KUNIT_EXPECT_FALSE(test, apple_dart_cold_sep_handoff_valid(dart, true));
	writel(DART_T8110_TTBR_VALID | 0x10000004U,
	       dart->regs + DART_TTBR(dart, 0, 0));

	/* Unenabled SID 0 does not match handoff (normal cold path applies). */
	writel(0, dart->regs + dart->hw->enable_streams);
	KUNIT_EXPECT_FALSE(test, apple_dart_cold_sep_handoff_valid(dart, true));
	writel(BIT(0), dart->regs + dart->hw->enable_streams);

	/* Non-SEP cold_gen3 instances (e.g. AVD) must never match. */
	dart->cold_gen3_sids = 0x7;
	KUNIT_EXPECT_FALSE(test, apple_dart_cold_sep_handoff_valid(dart, true));
}

static void apple_dart_test_mtp_narrow_validation(struct kunit *test)
{
	struct apple_dart *dart = apple_dart_test_tunnel(test);
	struct apple_dart_master_cfg cfg = {};
	struct dev_iommu iommu = { .priv = &cfg };
	struct device dev = { .iommu = &iommu };

	dart->tunneled = false;
	dart->hw = &apple_dart_hw_t8110;
	dart->num_streams = 16;
	dart->pgsize = PAGE_SIZE;
	dart->ias = 42;
	dart->four_level = true;
	dart->dma_min = 0x10000004000ULL;
	dart->dma_max = 0x100ffff3fffULL;
	dart->dma_offset = 0;

	/* Valid J616s-shaped 16 KiB-aligned no-map carveouts inside window. */
	KUNIT_EXPECT_TRUE(test, apple_dart_mtp_region_valid(dart, 0x100fffe0000ULL, 0x8000));
	KUNIT_EXPECT_TRUE(test, apple_dart_mtp_region_valid(dart, 0x100fffe8000ULL, 0x4000));
	KUNIT_EXPECT_TRUE(test, apple_dart_mtp_region_valid(dart, 0x100fffec000ULL, 0x4000));

	/* Unaligned, zero-size, out-of-window, non-zero offset, or too narrow IAS refused. */
	KUNIT_EXPECT_FALSE(test, apple_dart_mtp_region_valid(dart, 0x100fffe0000ULL, 0));
	KUNIT_EXPECT_FALSE(test, apple_dart_mtp_region_valid(dart, 0x100fffe1000ULL, 0x4000));
	KUNIT_EXPECT_FALSE(test, apple_dart_mtp_region_valid(dart, 0x100fffe0000ULL, 0x2000));
	KUNIT_EXPECT_FALSE(test, apple_dart_mtp_region_valid(dart, 0x10000000000ULL, 0x4000));
	KUNIT_EXPECT_FALSE(test, apple_dart_mtp_region_valid(dart, 0x100ffff0000ULL, 0x8000));
	dart->dma_offset = 0x4000;
	KUNIT_EXPECT_FALSE(test, apple_dart_mtp_region_valid(dart, 0x100fffe0000ULL, 0x4000));
	dart->dma_offset = 0;
	dart->ias = 36;
	KUNIT_EXPECT_FALSE(test, apple_dart_mtp_region_valid(dart, 0x100fffe0000ULL, 0x4000));
	dart->ias = 42;

	/* Default domain type selects strict DMA once retained_mtp_narrow is set. */
	cfg.stream_maps[0].dart = dart;
	dart->retained_mtp_narrow = true;
	KUNIT_EXPECT_EQ(test, apple_dart_def_domain_type(&dev), IOMMU_DOMAIN_DMA);
	KUNIT_EXPECT_FALSE(test, apple_dart_supports_cache_coherency(dart));
}

static void apple_dart_test_mtp_narrow_transition(struct kunit *test)
{
	struct apple_dart *dart = apple_dart_test_tunnel(test);
	struct apple_dart_stream_map stream_map = { .dart = dart };
	u32 tcr_4l = DART_T8110_TCR_TRANSLATE_ENABLE | DART_T8110_TCR_FOUR_LEVEL;
	unsigned int sid;

	dart->tunneled = false;
	dart->hw = &apple_dart_hw_t8110;
	dart->num_streams = 16;
	dart->four_level = true;
	dart->version = 0x0202;
	dart->retained_mtp_narrow = true;

	/* Pre-seed all 16 streams in bypass, plus stale TTBRs on unused streams. */
	for (sid = 0; sid < dart->num_streams; sid++) {
		writel(DART_T8110_TCR_BYPASS_DART, dart->regs + DART_TCR(dart, sid));
		writel(DART_T8110_TTBR_VALID | 0x1234U, dart->regs + DART_TTBR(dart, sid, 0));
	}
	/* Mirror T6040/T6041 dart-mtp static remaps: SID 1..3 -> SID 0. */
	for (sid = 1; sid <= 3; sid++) {
		__set_bit(sid, dart->remapped);
		dart->remap_target[sid] = 0;
	}
	__set_bit(0, stream_map.sidmap);

	KUNIT_ASSERT_EQ(test, apple_dart_narrow_live_mtp_streams(dart, &stream_map, 4), 0);
	KUNIT_EXPECT_TRUE(test, dart->retained_mtp_narrowed);

	/* SID 0 translates in 4-level mode; SID 1..3 remap to SID 0; SID 4..15 disabled. */
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TCR(dart, 0)), tcr_4l);
	for (sid = 1; sid <= 3; sid++) {
		KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TCR(dart, sid)),
				DART_T8110_TCR_REMAP_ENABLE | FIELD_PREP(DART_T8110_TCR_REMAP, 0));
	}
	for (sid = 4; sid < dart->num_streams; sid++) {
		KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TCR(dart, sid)),
				dart->hw->tcr_disabled);
		KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TTBR(dart, sid, 0)), 0U);
	}

	/*
	 * Verify deep-sleep S2R restore: save narrowed registers, clobber hardware
	 * back to boot-loader bypass, and confirm apple_dart_resume() restores
	 * translation, remaps, and disabled unused streams cleanly.
	 */
	dev_set_drvdata(dart->dev, dart);
	KUNIT_ASSERT_EQ(test, apple_dart_suspend(dart->dev), 0);
	for (sid = 0; sid < dart->num_streams; sid++) {
		writel(DART_T8110_TCR_BYPASS_DART, dart->regs + DART_TCR(dart, sid));
		writel(0, dart->regs + DART_TTBR(dart, sid, 0));
	}
	KUNIT_ASSERT_EQ(test, apple_dart_resume(dart->dev), 0);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TTBR(dart, 0, 0)),
			DART_T8110_TTBR_VALID | 0x1234U);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TCR(dart, 0)),
			DART_T8110_TCR_TRANSLATE_ENABLE | DART_T8110_TCR_FOUR_LEVEL);
	for (sid = 1; sid <= 3; sid++) {
		KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TCR(dart, sid)),
				DART_T8110_TCR_REMAP_ENABLE | FIELD_PREP(DART_T8110_TCR_REMAP, 0));
	}
	for (sid = 4; sid < dart->num_streams; sid++) {
		KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TCR(dart, sid)),
				dart->hw->tcr_disabled);
		KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TTBR(dart, sid, 0)), 0U);
	}
}

static void apple_dart_test_mtp_narrow_dapf_range(struct kunit *test)
{
	const struct resource dram[] = {
		{ .start = 0x100fffe4000ULL, .end = 0x100fffe7fffULL },
		{ .start = 0x100fffe8000ULL, .end = 0x100fffeffffULL },
	};
	struct apple_dart *dart = kunit_kzalloc(test, sizeof(*dart), GFP_KERNEL);
	phys_addr_t pstart = 0;
	size_t plen = 0;

	if (PAGE_SIZE != SZ_16K)
		kunit_skip(test, "needs 16 KiB kernel pages");
	KUNIT_ASSERT_NOT_NULL(test, dart);
	dart->pgsize = SZ_16K;
	dart->ias = 42;
	dart->oas = 42;
	dart->four_level = true;
	dart->dma_min = 0x10000004000ULL;
	dart->dma_max = 0x100ffff3fffULL;

	/* Single-page MMIO window below dma_min rounds outward to one 16 KiB page. */
	KUNIT_EXPECT_TRUE(test,
			  apple_dart_mtp_dapf_page_range(dart, 0x3882d0018ULL, 0x3882d0113ULL,
							 dram, ARRAY_SIZE(dram), &pstart, &plen));
	KUNIT_EXPECT_EQ(test, pstart, (phys_addr_t)0x3882d0000ULL);
	KUNIT_EXPECT_EQ(test, plen, (size_t)SZ_16K);

	/* Window ending inside the same 16 KiB page stays 16 KiB; crossing becomes 32 KiB. */
	KUNIT_EXPECT_TRUE(test,
			  apple_dart_mtp_dapf_page_range(dart, 0x390eec000ULL, 0x390eee000ULL,
							 dram, ARRAY_SIZE(dram), &pstart, &plen));
	KUNIT_EXPECT_EQ(test, plen, (size_t)SZ_16K);
	KUNIT_EXPECT_TRUE(test,
			  apple_dart_mtp_dapf_page_range(dart, 0x390eec000ULL, 0x390ef0000ULL,
							 dram, ARRAY_SIZE(dram), &pstart, &plen));
	KUNIT_EXPECT_EQ(test, plen, (size_t)(2 * SZ_16K));

	/* Reversed order and ranges rounding down to page 0 are rejected. */
	KUNIT_EXPECT_FALSE(test,
			   apple_dart_mtp_dapf_page_range(dart, 0x3882d0100ULL, 0x3882d00ffULL,
							  dram, ARRAY_SIZE(dram), NULL, NULL));
	KUNIT_EXPECT_FALSE(test,
			   apple_dart_mtp_dapf_page_range(dart, 0x0ULL, 0x3ULL,
							  dram, ARRAY_SIZE(dram), NULL, NULL));
	KUNIT_EXPECT_FALSE(test,
			   apple_dart_mtp_dapf_page_range(dart, 0x1000ULL, 0x2000ULL,
							  dram, ARRAY_SIZE(dram), NULL, NULL));

	/* Overlap with reserved DRAM (even after page rounding) is rejected. */
	KUNIT_EXPECT_FALSE(test,
			   apple_dart_mtp_dapf_page_range(dart, 0x100fffe4000ULL, 0x100fffe4003ULL,
							  dram, ARRAY_SIZE(dram), NULL, NULL));
	KUNIT_EXPECT_FALSE(test,
			   apple_dart_mtp_dapf_page_range(dart, 0x100fffe0000ULL, 0x100fffe4000ULL,
							  dram, ARRAY_SIZE(dram), NULL, NULL));
	KUNIT_EXPECT_FALSE(test,
			   apple_dart_mtp_dapf_page_range(dart, 0x100fffefffcULL, 0x100ffff0003ULL,
							  dram, ARRAY_SIZE(dram), NULL, NULL));

	/* Outside [dma_min, dma_max] requires a 4-level table. */
	dart->four_level = false;
	KUNIT_EXPECT_FALSE(test,
			   apple_dart_mtp_dapf_page_range(dart, 0x3882d0018ULL, 0x3882d0113ULL,
							  dram, ARRAY_SIZE(dram), NULL, NULL));
	KUNIT_EXPECT_TRUE(test,
			  apple_dart_mtp_dapf_page_range(dart, 0x10000008000ULL, 0x10000008003ULL,
							 dram, ARRAY_SIZE(dram), NULL, NULL));
	dart->four_level = true;

	/* Address-width, offset, and zero dma_max bounds are enforced. */
	KUNIT_EXPECT_FALSE(test,
			   apple_dart_mtp_dapf_page_range(dart, BIT_ULL(41), BIT_ULL(41) + 3,
							  dram, ARRAY_SIZE(dram), NULL, NULL));
	/*
	 * Top-of-u64-space window: rejected by the IAS/OAS width check (not
	 * overflow, because raw_end | mask cannot overflow and pstart >= pgsize).
	 */
	KUNIT_EXPECT_FALSE(test,
			   apple_dart_mtp_dapf_page_range(dart, U64_MAX - 3, U64_MAX,
							  dram, ARRAY_SIZE(dram), NULL, NULL));
	dart->oas = 36;
	dart->dma_min = 0;
	dart->dma_max = DMA_BIT_MASK(42);
	KUNIT_EXPECT_FALSE(test,
			   apple_dart_mtp_dapf_page_range(dart, BIT_ULL(36), BIT_ULL(36) + 3,
							  dram, ARRAY_SIZE(dram), NULL, NULL));
	dart->oas = 42;
	dart->dma_offset = SZ_16K;
	KUNIT_EXPECT_FALSE(test,
			   apple_dart_mtp_dapf_page_range(dart, 0x3882d0018ULL, 0x3882d0113ULL,
							  dram, ARRAY_SIZE(dram), NULL, NULL));
	dart->dma_offset = 0;
	dart->dma_max = 0;
	KUNIT_EXPECT_FALSE(test,
			   apple_dart_mtp_dapf_page_range(dart, 0x3882d0018ULL, 0x3882d0113ULL,
							  dram, ARRAY_SIZE(dram), NULL, NULL));
}

static void apple_dart_test_mtp_narrow_dapf_policy(struct kunit *test)
{
	static const __be64 valid_j713[] = {
		cpu_to_be64(0x38828c000ULL), cpu_to_be64(0x38828c06fULL),
		cpu_to_be64(0x38829c800ULL), cpu_to_be64(0x38829c9a7ULL),
		cpu_to_be64(0x3882d0018ULL), cpu_to_be64(0x3882d0113ULL),
		cpu_to_be64(0x3882bc020ULL), cpu_to_be64(0x3882bc023ULL),
		cpu_to_be64(0x388240324ULL), cpu_to_be64(0x388240327ULL),
		cpu_to_be64(0x39060c110ULL), cpu_to_be64(0x39060c81fULL),
		cpu_to_be64(0x390668000ULL), cpu_to_be64(0x390668003ULL),
		cpu_to_be64(0x390eec000ULL), cpu_to_be64(0x390eee000ULL),
		cpu_to_be64(0x3881f006cULL), cpu_to_be64(0x3881f007bULL),
	};
	static const __be64 odd[] = { cpu_to_be64(0x3882d0018ULL) };
	static const __be64 reversed[] = {
		cpu_to_be64(0x3882d0113ULL), cpu_to_be64(0x3882d0018ULL),
	};
	static const char handoff_mtp[] = "/arm-io/aop\0/arm-io/mtp\0/arm-io/pmp";
	static const char handoff_other[] = "/arm-io/aop\0/arm-io/pmp";
	static const char compat_mtp[] = "apple,mtp";
	static const char compat_other[] = "apple,aop";
	static const __be32 ctrl[] = { cpu_to_be32(0x31) };
	struct resource dram = { .start = 0x100fffe4000ULL, .end = 0x100fffe7fffULL };
	struct property prop_ranges = { .name = "apple,dapf-ranges" };
	struct property prop_ctrl = {
		.name = "apple,dapf-ctrl",
		.length = sizeof(ctrl),
		.value = (void *)ctrl,
	};
	struct property prop_handoff = {
		.name = "linux-enablement-mac,dapf-handoff",
		.length = sizeof(handoff_mtp),
		.value = (void *)handoff_mtp,
	};
	struct property prop_compat = {
		.name = "compatible",
		.length = sizeof(compat_mtp),
		.value = (void *)compat_mtp,
	};
	struct device_node dart_np = {};
	struct device_node client_np = { .properties = &prop_compat };
	struct device_node chosen_np = { .properties = &prop_handoff };
	struct platform_device *pdev;
	struct apple_dart *dart;
	const char *reason = NULL;
	__be64 *too_many;

	if (PAGE_SIZE != SZ_16K)
		kunit_skip(test, "needs 16 KiB kernel pages");
	pdev = kunit_kzalloc(test, sizeof(*pdev), GFP_KERNEL);
	dart = kunit_kzalloc(test, sizeof(*dart), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, pdev);
	KUNIT_ASSERT_NOT_NULL(test, dart);
	pdev->dev.init_name = "apple-dart-mtp-dapf-test";
	pdev->dev.of_node = &dart_np;
	dart->dev = &pdev->dev;
	dart->pgsize = SZ_16K;
	dart->ias = 42;
	dart->oas = 42;
	dart->four_level = true;
	dart->dma_min = 0x10000004000ULL;
	dart->dma_max = 0x100ffff3fffULL;

	/* No DAPF handoff and no ranges: narrowing allowed (unchanged). */
	prop_handoff.value = (void *)handoff_other;
	prop_handoff.length = sizeof(handoff_other);
	KUNIT_EXPECT_FALSE(test, apple_dart_mtp_needs_dapf(dart, &client_np, &chosen_np));
	KUNIT_EXPECT_TRUE(test,
			  apple_dart_mtp_dapf_valid(dart, &client_np, &chosen_np,
						    &dram, 1, &reason));

	/* Active MTP DAPF handoff without apple,dapf-ranges: refuse and name property. */
	prop_handoff.value = (void *)handoff_mtp;
	prop_handoff.length = sizeof(handoff_mtp);
	KUNIT_EXPECT_TRUE(test, apple_dart_mtp_needs_dapf(dart, &client_np, &chosen_np));
	KUNIT_EXPECT_FALSE(test,
			   apple_dart_mtp_dapf_valid(dart, &client_np, &chosen_np,
						     &dram, 1, &reason));
	KUNIT_ASSERT_NOT_NULL(test, reason);
	KUNIT_EXPECT_NOT_NULL(test, strstr(reason, "apple,dapf-ranges"));

	/* Non-MTP client ignores /arm-io/mtp handoff; mapped dart->dapf requires ranges. */
	prop_compat.value = (void *)compat_other;
	prop_compat.length = sizeof(compat_other);
	KUNIT_EXPECT_FALSE(test, apple_dart_mtp_needs_dapf(dart, &client_np, &chosen_np));
	dart->dapf = (__force void __iomem *)0x1000;
	KUNIT_EXPECT_TRUE(test, apple_dart_mtp_needs_dapf(dart, &client_np, NULL));
	dart->dapf = NULL;
	prop_compat.value = (void *)compat_mtp;
	prop_compat.length = sizeof(compat_mtp);

	/* Valid nine J713 ranges satisfy both narrowing validation and mapping-only parse. */
	prop_ranges.value = (void *)valid_j713;
	prop_ranges.length = sizeof(valid_j713);
	dart_np.properties = &prop_ranges;
	KUNIT_EXPECT_TRUE(test,
			  apple_dart_mtp_dapf_valid(dart, &client_np, &chosen_np,
						    &dram, 1, &reason));
	KUNIT_EXPECT_EQ(test, apple_dart_dapf_parse(pdev, dart), 0);
	KUNIT_EXPECT_NULL(test, dart->dapf);
	KUNIT_EXPECT_EQ(test, dart->dapf_count, 0U);

	/* Replay properties without a "dapf" register window are still rejected. */
	prop_ranges.next = &prop_ctrl;
	KUNIT_EXPECT_EQ(test, apple_dart_dapf_parse(pdev, dart), -EINVAL);
	prop_ranges.next = NULL;

	/* Empty, odd, oversized, and malformed properties are rejected with or without handoff. */
	reason = NULL;
	prop_ranges.length = 0;
	KUNIT_EXPECT_FALSE(test,
			   apple_dart_mtp_dapf_valid(dart, &client_np, &chosen_np,
						     &dram, 1, &reason));
	KUNIT_ASSERT_NOT_NULL(test, reason);
	KUNIT_EXPECT_NOT_NULL(test, strstr(reason, "count"));

	reason = NULL;
	prop_ranges.value = (void *)odd;
	prop_ranges.length = sizeof(odd);
	KUNIT_EXPECT_FALSE(test,
			   apple_dart_mtp_dapf_valid(dart, &client_np, &chosen_np,
						     &dram, 1, &reason));
	KUNIT_ASSERT_NOT_NULL(test, reason);
	KUNIT_EXPECT_NOT_NULL(test, strstr(reason, "count"));

	reason = NULL;
	prop_ranges.value = (void *)reversed;
	prop_ranges.length = sizeof(reversed);
	KUNIT_EXPECT_FALSE(test,
			   apple_dart_mtp_dapf_valid(dart, &client_np, NULL, &dram, 1, &reason));
	KUNIT_ASSERT_NOT_NULL(test, reason);
	KUNIT_EXPECT_NOT_NULL(test, strstr(reason, "window"));

	/* Fill with distinct, valid non-zero ranges so only the count bound rejects it. */
	too_many = kunit_kcalloc(test, 2 * (DART_MTP_MAX_DAPF_RANGES + 1),
				 sizeof(*too_many), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, too_many);
	for (unsigned int i = 0; i <= DART_MTP_MAX_DAPF_RANGES; i++) {
		u64 base = 0x388000000ULL + (u64)i * SZ_16K;

		too_many[2 * i] = cpu_to_be64(base);
		too_many[2 * i + 1] = cpu_to_be64(base + 3);
	}
	prop_ranges.value = too_many;
	prop_ranges.length = 2 * DART_MTP_MAX_DAPF_RANGES * sizeof(*too_many);
	KUNIT_EXPECT_TRUE(test,
			  apple_dart_mtp_dapf_valid(dart, &client_np, &chosen_np,
						    &dram, 1, &reason));
	reason = NULL;
	prop_ranges.length = 2 * (DART_MTP_MAX_DAPF_RANGES + 1) * sizeof(*too_many);
	KUNIT_EXPECT_FALSE(test,
			   apple_dart_mtp_dapf_valid(dart, &client_np, &chosen_np,
						     &dram, 1, &reason));
	KUNIT_ASSERT_NOT_NULL(test, reason);
	KUNIT_EXPECT_NOT_NULL(test, strstr(reason, "count"));

	/* Direct reserved-region helper records DRAM/MMIO prot and collapses same-page pairs. */
	{
		struct iommu_resv_region *region;
		LIST_HEAD(regions);
		phys_addr_t pstart;
		size_t plen;
		unsigned int count = 0;

		KUNIT_ASSERT_EQ(test,
				apple_dart_mtp_add_resv_region(&regions, dram.start,
							       resource_size(&dram),
							       IOMMU_READ | IOMMU_WRITE),
				0);
		KUNIT_ASSERT_TRUE(test,
				  apple_dart_mtp_dapf_page_range(dart, 0x3882d0018ULL,
								 0x3882d001bULL, &dram, 1,
								 &pstart, &plen));
		KUNIT_ASSERT_EQ(test,
				apple_dart_mtp_add_resv_region(&regions, pstart, plen,
							       IOMMU_READ | IOMMU_WRITE |
							       IOMMU_MMIO),
				0);
		KUNIT_ASSERT_TRUE(test,
				  apple_dart_mtp_dapf_page_range(dart, 0x3882d0100ULL,
								 0x3882d0113ULL, &dram, 1,
								 &pstart, &plen));
		KUNIT_ASSERT_EQ(test,
				apple_dart_mtp_add_resv_region(&regions, pstart, plen,
							       IOMMU_READ | IOMMU_WRITE |
							       IOMMU_MMIO),
				0);
		KUNIT_ASSERT_TRUE(test,
				  apple_dart_mtp_dapf_page_range(dart, 0x390668000ULL,
								 0x390668003ULL, &dram, 1,
								 &pstart, &plen));
		KUNIT_ASSERT_EQ(test,
				apple_dart_mtp_add_resv_region(&regions, pstart, plen,
							       IOMMU_READ | IOMMU_WRITE |
							       IOMMU_MMIO),
				0);
		list_for_each_entry(region, &regions, list) {
			KUNIT_EXPECT_EQ(test, region->type, IOMMU_RESV_DIRECT);
			KUNIT_EXPECT_EQ(test, region->length, (size_t)SZ_16K);
			if (region->start == dram.start)
				KUNIT_EXPECT_EQ(test, region->prot, IOMMU_READ | IOMMU_WRITE);
			else
				KUNIT_EXPECT_EQ(test, region->prot,
						IOMMU_READ | IOMMU_WRITE | IOMMU_MMIO);
			count++;
		}
		KUNIT_EXPECT_EQ(test, count, 3U);
		iommu_put_resv_regions(dart->dev, &regions);
	}
}

static int apple_dart_test_unlock_etimedout(struct apple_dart *dart)
{
	return -ETIMEDOUT;
}

static void apple_dart_test_sleep_passthrough_cleanup(void *data)
{
	apple_dart_sleep_passthrough_unregister(data);
}

static struct apple_dart *apple_dart_test_mtp_narrowed_dart(struct kunit *test)
{
	struct apple_dart *dart = apple_dart_test_tunnel(test);
	u32 tcr_4l = DART_T8110_TCR_TRANSLATE_ENABLE | DART_T8110_TCR_FOUR_LEVEL;
	unsigned int sid;

	dart->tunneled = false;
	dart->hw = &apple_dart_hw_t8110;
	dart->num_streams = 16;
	dart->four_level = true;
	dart->supports_bypass = true;
	dart->version = 0x0202;
	dart->retained_mtp_narrow = true;
	dart->retained_mtp_narrowed = true;
	dev_set_drvdata(dart->dev, dart);

	memset_io(dart->regs, 0, APPLE_DART_TEST_REGS_SIZE);
	writel(tcr_4l, dart->regs + DART_TCR(dart, 0));
	writel(DART_T8110_TTBR_VALID | 0x1234U, dart->regs + DART_TTBR(dart, 0, 0));
	for (sid = 1; sid <= 3; sid++) {
		__set_bit(sid, dart->remapped);
		dart->remap_target[sid] = 0;
		writel(DART_T8110_TCR_REMAP_ENABLE | FIELD_PREP(DART_T8110_TCR_REMAP, 0),
		       dart->regs + DART_TCR(dart, sid));
	}
	return dart;
}

static void apple_dart_test_sleep_passthrough_balance(struct kunit *test)
{
	struct apple_dart *dart = apple_dart_test_mtp_narrowed_dart(test);
	struct apple_dart *extras[DART_MAX_SLEEP_PASSTHROUGH] = {};
	u32 tcr_4l = DART_T8110_TCR_TRANSLATE_ENABLE | DART_T8110_TCR_FOUR_LEVEL;
	u32 remap0 = DART_T8110_TCR_REMAP_ENABLE | FIELD_PREP(DART_T8110_TCR_REMAP, 0);
	u32 busy = DART_T8110_TLB_CMD_BUSY |
		   FIELD_PREP(DART_T8110_TLB_CMD_OP, DART_T8110_TLB_CMD_OP_FLUSH_SID);
	unsigned int i, sid, filled = 0;

	/* Registration is idempotent and bounded by DART_MAX_SLEEP_PASSTHROUGH. */
	KUNIT_ASSERT_EQ(test, apple_dart_sleep_passthrough_register(dart), 0);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test,
							apple_dart_test_sleep_passthrough_cleanup,
							dart), 0);
	KUNIT_EXPECT_EQ(test, apple_dart_sleep_passthrough_register(dart), 0);

	for (i = 0; i < DART_MAX_SLEEP_PASSTHROUGH; i++) {
		extras[i] = kunit_kzalloc(test, sizeof(*extras[i]), GFP_KERNEL);
		KUNIT_ASSERT_NOT_NULL(test, extras[i]);
	}
	/*
	 * Register only after every allocation succeeded: a fatal assertion
	 * above would skip the unregister loop and leave the registry pointing
	 * at test-managed memory.
	 */
	for (i = 0; i < DART_MAX_SLEEP_PASSTHROUGH; i++) {
		if (apple_dart_sleep_passthrough_register(extras[i]) == 0)
			filled++;
		else
			break;
	}
	if (filled < DART_MAX_SLEEP_PASSTHROUGH)
		KUNIT_EXPECT_EQ(test,
				apple_dart_sleep_passthrough_register(extras[filled]),
				-ENOSPC);
	KUNIT_EXPECT_LT(test, filled, (unsigned int)DART_MAX_SLEEP_PASSTHROUGH);
	for (i = 0; i < filled; i++)
		apple_dart_sleep_passthrough_unregister(extras[i]);

	/*
	 * Exercise the per-DART helpers directly instead of the global
	 * enter()/exit() entry points so booting with KUnit built in can never
	 * toggle a live DART in the real registry.
	 */

	/* Exit without enter and enter before narrowing are no-ops. */
	apple_dart_sleep_passthrough_exit_one(dart);
	KUNIT_EXPECT_FALSE(test, dart->sleep_passthrough_active);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TCR(dart, 0)), tcr_4l);

	dart->retained_mtp_narrowed = false;
	apple_dart_sleep_passthrough_enter_one(dart);
	KUNIT_EXPECT_FALSE(test, dart->sleep_passthrough_active);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TCR(dart, 0)), tcr_4l);
	dart->retained_mtp_narrowed = true;

	/* Enter switches translating and remapped streams to pass-through without BYPASS_DAPF. */
	writel(tcr_4l, dart->regs + DART_TCR(dart, 5));
	apple_dart_sleep_passthrough_enter_one(dart);
	KUNIT_EXPECT_TRUE(test, dart->sleep_passthrough_active);
	KUNIT_EXPECT_FALSE(test, dart->sleep_passthrough_entry_err);
	for (sid = 0; sid <= 3; sid++)
		KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TCR(dart, sid)),
				DART_T8110_TCR_BYPASS_DART);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TCR(dart, 4)), dart->hw->tcr_disabled);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TCR(dart, 5)),
			DART_T8110_TCR_BYPASS_DART);
	for (sid = 6; sid < dart->num_streams; sid++)
		KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TCR(dart, sid)),
				dart->hw->tcr_disabled);

	/* Duplicate enter is a no-op and preserves the saved translating TCR. */
	apple_dart_sleep_passthrough_enter_one(dart);
	KUNIT_EXPECT_EQ(test, dart->save_tcr[0], tcr_4l);

	/* Exit restores exact narrowed state and verifies readback. */
	apple_dart_sleep_passthrough_exit_one(dart);
	KUNIT_EXPECT_FALSE(test, dart->sleep_passthrough_active);
	KUNIT_EXPECT_FALSE(test, dart->sleep_passthrough_failed);
	KUNIT_EXPECT_FALSE(test, dart->sleep_passthrough_lost);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TCR(dart, 0)), tcr_4l);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TTBR(dart, 0, 0)),
			DART_T8110_TTBR_VALID | 0x1234U);
	for (sid = 1; sid <= 3; sid++)
		KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TCR(dart, sid)), remap0);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TCR(dart, 4)), dart->hw->tcr_disabled);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TCR(dart, 5)), tcr_4l);
	for (sid = 6; sid < dart->num_streams; sid++)
		KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TCR(dart, sid)),
				dart->hw->tcr_disabled);
	writel(dart->hw->tcr_disabled, dart->regs + DART_TCR(dart, 5));
	dart->save_tcr[5] = dart->hw->tcr_disabled;

	/* Retained resume skips TLB flush on a narrowed live DART even if BUSY is set. */
	writel(busy, dart->regs + DART_T8110_TLB_CMD);
	KUNIT_EXPECT_EQ(test, apple_dart_resume(dart->dev), 0);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_T8110_TLB_CMD), busy);

	/* If pass-through state was lost across sleep, exit flags it for non-retained resume. */
	writel(0, dart->regs + DART_T8110_TLB_CMD);
	apple_dart_sleep_passthrough_enter_one(dart);
	writel(0, dart->regs + DART_TCR(dart, 0));
	writel(0, dart->regs + DART_TTBR(dart, 0, 0));
	apple_dart_sleep_passthrough_exit_one(dart);
	KUNIT_EXPECT_TRUE(test, dart->sleep_passthrough_lost);
	KUNIT_EXPECT_FALSE(test, dart->sleep_passthrough_failed);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TCR(dart, 0)), tcr_4l);
	KUNIT_EXPECT_EQ(test, apple_dart_resume(dart->dev), 0);
	KUNIT_EXPECT_FALSE(test, dart->sleep_passthrough_lost);

	/* On v2.4+ (TCR bypass does not read back), TTBR(0,0) change still flags state loss. */
	dart->version = 0x0204;
	apple_dart_sleep_passthrough_enter_one(dart);
	writel(0, dart->regs + DART_TTBR(dart, 0, 0));
	apple_dart_sleep_passthrough_exit_one(dart);
	KUNIT_EXPECT_TRUE(test, dart->sleep_passthrough_lost);
	KUNIT_EXPECT_EQ(test, apple_dart_resume(dart->dev), 0);
	KUNIT_EXPECT_FALSE(test, dart->sleep_passthrough_lost);
}

static void apple_dart_test_sleep_passthrough_failure(struct kunit *test)
{
	struct apple_dart *dart = apple_dart_test_mtp_narrowed_dart(test);
	u32 tcr_4l = DART_T8110_TCR_TRANSLATE_ENABLE | DART_T8110_TCR_FOUR_LEVEL;
	u32 busy = DART_T8110_TLB_CMD_BUSY |
		   FIELD_PREP(DART_T8110_TLB_CMD_OP, DART_T8110_TLB_CMD_OP_FLUSH_SID);

	KUNIT_ASSERT_EQ(test, apple_dart_sleep_passthrough_register(dart), 0);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test,
							apple_dart_test_sleep_passthrough_cleanup,
							dart), 0);
	apple_dart_save_state(dart);

	/* Invalid-to-invalid TTBR differences on unused streams are ignored. */
	writel(0x5554U, dart->regs + DART_TTBR(dart, 4, 0));
	KUNIT_EXPECT_TRUE(test, apple_dart_sleep_passthrough_verify(dart));
	writel(0, dart->regs + DART_TTBR(dart, 4, 0));

	/* Valid TTBR mismatch marks failure with TTBR diagnostics. */
	writel(DART_T8110_TTBR_VALID | 0x9998U, dart->regs + DART_TTBR(dart, 0, 0));
	KUNIT_EXPECT_FALSE(test, apple_dart_sleep_passthrough_verify(dart));
	KUNIT_EXPECT_TRUE(test, dart->sleep_passthrough_failed);
	KUNIT_EXPECT_TRUE(test, dart->sleep_passthrough_err_ttbr);
	KUNIT_EXPECT_EQ(test, dart->sleep_passthrough_err_sid, (u16)0);
	writel(DART_T8110_TTBR_VALID | 0x1234U, dart->regs + DART_TTBR(dart, 0, 0));
	dart->sleep_passthrough_failed = false;
	dart->sleep_passthrough_log_err = false;

	/*
	 * End-to-end exit_one() readback failure: drop TCR writes during exit
	 * and verify failure latching, left-as-is TCR0, and -EIO on next sleep.
	 */
	apple_dart_sleep_passthrough_enter_one(dart);
	KUNIT_ASSERT_TRUE(test, dart->sleep_passthrough_active);
	kunit_activate_static_stub(test, apple_dart_writel, apple_dart_test_keep_tcr);
	apple_dart_sleep_passthrough_exit_one(dart);
	kunit_deactivate_static_stub(test, apple_dart_writel);
	KUNIT_EXPECT_FALSE(test, dart->sleep_passthrough_active);
	KUNIT_EXPECT_TRUE(test, dart->sleep_passthrough_failed);
	KUNIT_EXPECT_TRUE(test, dart->sleep_passthrough_log_err);
	KUNIT_EXPECT_FALSE(test, dart->sleep_passthrough_err_ttbr);
	KUNIT_EXPECT_EQ(test, dart->sleep_passthrough_err_sid, (u16)0);
	KUNIT_EXPECT_EQ(test, dart->sleep_passthrough_err_got, DART_T8110_TCR_BYPASS_DART);
	KUNIT_EXPECT_EQ(test, dart->sleep_passthrough_err_want, tcr_4l);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TCR(dart, 0)),
			DART_T8110_TCR_BYPASS_DART);

	if (pm_suspend_target_state != PM_SUSPEND_TO_IDLE)
		KUNIT_EXPECT_EQ(test, apple_dart_system_suspend(dart->dev), -EIO);

	/* Failed DART is skipped by subsequent enter calls (never touches global registry). */
	writel(tcr_4l, dart->regs + DART_TCR(dart, 0));
	apple_dart_sleep_passthrough_enter_one(dart);
	KUNIT_EXPECT_FALSE(test, dart->sleep_passthrough_active);
	KUNIT_EXPECT_EQ(test, readl(dart->regs + DART_TCR(dart, 0)), tcr_4l);

	/* Resume reports once (clearing log_err) while keeping failed set. */
	KUNIT_EXPECT_EQ(test, apple_dart_resume(dart->dev), 0);
	KUNIT_EXPECT_FALSE(test, dart->sleep_passthrough_log_err);
	KUNIT_EXPECT_TRUE(test, dart->sleep_passthrough_failed);

	/* An unlock timeout must still propagate even if TLB_CMD_BUSY is set. */
	dart->reset_incomplete = true;
	writel(busy, dart->regs + DART_T8110_TLB_CMD);
	kunit_activate_static_stub(test, apple_dart_t8110_v2_unlock,
				   apple_dart_test_unlock_etimedout);
	KUNIT_EXPECT_EQ(test, apple_dart_resume(dart->dev), -ETIMEDOUT);
	KUNIT_EXPECT_TRUE(test, dart->reset_incomplete);
	kunit_deactivate_static_stub(test, apple_dart_t8110_v2_unlock);

	/* A post-unlock stuck TLB_CMD does not leave resume returning -ETIMEDOUT. */
	KUNIT_EXPECT_EQ(test, apple_dart_resume(dart->dev), 0);
	KUNIT_EXPECT_FALSE(test, dart->reset_incomplete);
}

static struct kunit_case apple_dart_test_cases[] = {
	KUNIT_CASE(apple_dart_test_ave_text_prot),
	KUNIT_CASE(apple_dart_test_cache_coherency),
	KUNIT_CASE(apple_dart_test_dapf_t8020_used),
	KUNIT_CASE(apple_dart_test_dapf_t8020_same),
	KUNIT_CASE(apple_dart_test_dapf_t8020_replay),
	KUNIT_CASE(apple_dart_test_strict_engines),
	KUNIT_CASE(apple_dart_test_prores_rpm_link),
	KUNIT_CASE(apple_dart_test_topology),
	KUNIT_CASE(apple_dart_test_iommu_specifiers),
	KUNIT_CASE(apple_dart_test_stream_bounds),
	KUNIT_CASE(apple_dart_test_paired_groups),
	KUNIT_CASE(apple_dart_test_multi_dart_pm),
	KUNIT_CASE(apple_dart_test_consumer_window),
	KUNIT_CASE(apple_dart_test_t8122_consumer_window),
	KUNIT_CASE(apple_dart_test_disjoint_consumer_window),
	KUNIT_CASE(apple_dart_test_invalid_consumer_window),
	KUNIT_CASE(apple_dart_test_remap_target),
	KUNIT_CASE(apple_dart_test_independent_remap_roots),
	KUNIT_CASE(apple_dart_test_before_attach),
	KUNIT_CASE(apple_dart_test_locked_handoff),
	KUNIT_CASE(apple_dart_test_sync_unknown_roots),
	KUNIT_CASE(apple_dart_test_firmware_roots),
	KUNIT_CASE(apple_dart_test_t8132_fw_mirror_selection),
	KUNIT_CASE(apple_dart_test_t8132_dcp_handoff),
	KUNIT_CASE(apple_dart_test_fw_mirror_prot),
	KUNIT_CASE(apple_dart_test_fw_resv_regions_pm_guard),
	KUNIT_CASE(apple_dart_test_four_level_live_import),
	KUNIT_CASE(apple_dart_test_four_level_no_tree),
	KUNIT_CASE(apple_dart_test_display_keep),
	KUNIT_CASE(apple_dart_test_v27_cycle_errors),
	KUNIT_CASE(apple_dart_test_unmap_flush_after_publish_failure),
	KUNIT_CASE(apple_dart_test_restore_deferred),
	KUNIT_CASE(apple_dart_test_hib_defer_probe),
	KUNIT_CASE(apple_dart_test_retire_tlb_timeout),
	KUNIT_CASE(apple_dart_test_retire_fw_invalidate),
	KUNIT_CASE(apple_dart_test_retire_publish),
	KUNIT_CASE(apple_dart_test_retire_pm),
	KUNIT_CASE(apple_dart_test_retire_unfenced),
	KUNIT_CASE(apple_dart_test_retire_gated_and_clean),
	KUNIT_CASE(apple_dart_test_retire_flush_queue),
	KUNIT_CASE(apple_dart_test_gated_commands),
	KUNIT_CASE(apple_dart_test_resume_commands_failure),
	KUNIT_CASE(apple_dart_test_tunnel_restore),
	KUNIT_CASE(apple_dart_test_tunnel_reject_unsafe),
	KUNIT_CASE(apple_dart_test_tunnel_reset_failure),
	KUNIT_CASE(apple_dart_test_failed_host_pm),
	KUNIT_CASE(apple_dart_test_gated_irq),
	KUNIT_CASE(apple_dart_test_deferred_restore_irq),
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
	KUNIT_CASE(apple_dart_test_t8020_display_streams_dark_order),
	KUNIT_CASE(apple_dart_test_t6000_display_streams_restore),
	KUNIT_CASE(apple_dart_test_t6000_locked_display_streams),
	KUNIT_CASE(apple_dart_test_streams_translated),
	KUNIT_CASE(apple_dart_test_cold_sep_handoff),
	KUNIT_CASE(apple_dart_test_mtp_narrow_validation),
	KUNIT_CASE(apple_dart_test_mtp_narrow_transition),
	KUNIT_CASE(apple_dart_test_mtp_narrow_dapf_range),
	KUNIT_CASE(apple_dart_test_mtp_narrow_dapf_policy),
	KUNIT_CASE(apple_dart_test_sleep_passthrough_balance),
	KUNIT_CASE(apple_dart_test_sleep_passthrough_failure),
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
