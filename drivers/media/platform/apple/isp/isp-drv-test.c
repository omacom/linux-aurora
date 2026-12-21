// SPDX-License-Identifier: GPL-2.0-only
/*
 * KUnit tests for the per-SoC data of the Apple ISP driver, built into
 * isp-drv.c: the DART address filter windows and the firmware start. They
 * need no hardware.
 */

#include <kunit/device.h>
#include <kunit/test.h>
#include <linux/unaligned.h>

/* Every address filter window must lie inside a window the firmware is mapped. */
static void isp_test_dapf_in_fw_mmio(struct kunit *test)
{
	const struct of_device_id *match;

	for (match = apple_isp_of_match; match->compatible[0]; match++) {
		const struct apple_isp_hw *hw = match->data;

		for (unsigned int i = 0; i < hw->num_dapf; i++) {
			const struct isp_dapf_window *w = &hw->dapf[i];
			bool inside = false;

			KUNIT_EXPECT_LE_MSG(test, w->start, w->end, "%s window %u",
					    match->compatible, i);
			for (unsigned int j = 0; j < hw->num_fw_mmio; j++) {
				const struct isp_mmio_window *m = &hw->fw_mmio[j];

				if (w->start >= m->base && w->end < m->base + m->size)
					inside = true;
			}
			KUNIT_EXPECT_TRUE_MSG(test, inside,
					      "%s window %u 0x%llx-0x%llx is not in fw_mmio",
					      match->compatible, i, w->start, w->end);
		}
	}
}

#define ISP_TEST_DAPF_FILL	0xa5

/*
 * Each window fills its own 0x40-byte slot with exactly these words, and
 * leaves every other byte alone. The bank is plain memory here: the driver
 * is arm64 only, where the MMIO accessors work on it unchanged.
 */
static void isp_test_dapf_program_mask(struct kunit *test, u32 sidmask)
{
	static const struct isp_dapf_window windows[] = {
		{ 0x380704000, 0x380704063 },
		{ 0x382824000, 0x382824004 },
	};
	const struct apple_isp_hw hw = {
		.dapf = windows,
		.num_dapf = ARRAY_SIZE(windows),
		.dapf_sidmask = sidmask,
	};
	size_t size = (ARRAY_SIZE(windows) + 1) * DAPF_WINDOW_STRIDE;
	u8 expect[DAPF_WINDOW_STRIDE];
	struct apple_isp *isp;
	u8 *bank;

	isp = kunit_kzalloc(test, sizeof(*isp), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, isp);
	isp->dev = kunit_device_register(test, "apple-isp-dapf-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, isp->dev);
	bank = kunit_kmalloc(test, size, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, bank);
	memset(bank, ISP_TEST_DAPF_FILL, size);
	isp->hw = &hw;
	isp->dapf = (__force void __iomem *)bank;

	KUNIT_ASSERT_EQ(test, apple_isp_program_dapf(isp), 0);

	for (unsigned int i = 0; i < ARRAY_SIZE(windows); i++) {
		memset(expect, ISP_TEST_DAPF_FILL, sizeof(expect));
		put_unaligned_le32(0x31, &expect[0x00]);
		put_unaligned_le32(0, &expect[0x04]);
		put_unaligned_le64(windows[i].start, &expect[0x08]);
		put_unaligned_le64(windows[i].end, &expect[0x10]);
		put_unaligned_le32(sidmask ?: 1, &expect[0x20]);
		KUNIT_EXPECT_MEMEQ_MSG(test, bank + i * DAPF_WINDOW_STRIDE, expect,
				       sizeof(expect), "window %u", i);
	}

	/* The slot after the last window is untouched. */
	KUNIT_EXPECT_NULL(test, memchr_inv(bank + ARRAY_SIZE(windows) * DAPF_WINDOW_STRIDE,
					   ISP_TEST_DAPF_FILL, DAPF_WINDOW_STRIDE));
}

static void isp_test_dapf_program(struct kunit *test)
{
	isp_test_dapf_program_mask(test, 0);
}

static void isp_test_dapf_program_t6050(struct kunit *test)
{
	isp_test_dapf_program_mask(test, 0xcc3);
}

/* The J713 ADT's ISP DART address filter, as the boot loader copies it */
static const struct isp_dapf_window isp_test_dapf_j713[] = {
	{ 0x380704000, 0x380704063 },
	{ 0x380730000, 0x380733fff },
	{ 0x380e3c000, 0x380e3c003 },
	{ 0x39062c000, 0x390648003 },
	{ 0x501660000, 0x501660003 },
	{ 0x220004000, 0x2200162fc },
	{ 0x220044000, 0x2200562fc },
	{ 0x2201c4000, 0x2201d62fc },
	{ 0x222004000, 0x2220162fc },
	{ 0x222044000, 0x2220562fc },
	{ 0x2221c4000, 0x2221d62fc },
	{ 0x3803c0000, 0x3803e4000 },
	{ 0x382824000, 0x382824004 },
};

/*
 * The MMIO windows made from the address filter are whole 16 KiB pages,
 * sorted and apart from each other, and hold every filter window.
 */
static void isp_test_dapf_mmio_windows(struct kunit *test)
{
	const unsigned int num = ARRAY_SIZE(isp_test_dapf_j713);
	struct isp_mmio_window mmio[ARRAY_SIZE(isp_test_dapf_j713)];
	unsigned int used = isp_dapf_mmio_windows(isp_test_dapf_j713, num, mmio);

	/* None of the J713's windows share a page. */
	KUNIT_EXPECT_EQ(test, used, num);
	for (unsigned int i = 0; i < used; i++) {
		KUNIT_EXPECT_EQ(test, mmio[i].base % SZ_16K, 0);
		KUNIT_EXPECT_EQ(test, mmio[i].size % SZ_16K, 0);
		KUNIT_EXPECT_GT(test, mmio[i].size, 0);
		if (i)
			KUNIT_EXPECT_GT(test, mmio[i].base,
					mmio[i - 1].base + mmio[i - 1].size);
	}
	for (unsigned int i = 0; i < num; i++) {
		const struct isp_dapf_window *w = &isp_test_dapf_j713[i];
		bool inside = false;

		for (unsigned int j = 0; j < used; j++)
			if (w->start >= mmio[j].base &&
			    w->end < mmio[j].base + mmio[j].size)
				inside = true;
		KUNIT_EXPECT_TRUE_MSG(test, inside, "window %u 0x%llx-0x%llx",
				      i, w->start, w->end);
	}
	/* The PMGR window ends on a page boundary, inclusively. */
	KUNIT_EXPECT_EQ(test, mmio[6].base, 0x3803c0000);
	KUNIT_EXPECT_EQ(test, mmio[6].size, 0x28000);
}

/* Windows in one page, or in adjacent pages, are mapped as one. */
static void isp_test_dapf_mmio_merge(struct kunit *test)
{
	static const struct isp_dapf_window dapf[] = {
		{ 0x108000, 0x108003 },
		{ 0x101000, 0x101003 },
		{ 0x103ffc, 0x104003 },
		{ 0x200000, 0x200003 },
	};
	struct isp_mmio_window mmio[ARRAY_SIZE(dapf)];
	unsigned int used = isp_dapf_mmio_windows(dapf, ARRAY_SIZE(dapf), mmio);

	KUNIT_ASSERT_EQ(test, used, 2);
	KUNIT_EXPECT_EQ(test, mmio[0].base, 0x100000);
	KUNIT_EXPECT_EQ(test, mmio[0].size, 0xc000);
	KUNIT_EXPECT_EQ(test, mmio[1].base, 0x200000);
	KUNIT_EXPECT_EQ(test, mmio[1].size, 0x4000);
}

/*
 * J516s ISP DART DAPF entries derive the seven 16 KiB-aligned MMIO windows and
 * exclude the broad 0x0..0xa0000000 non-MMIO record (ctrl 0x33).
 */
static void isp_test_dart_dapf_mmio(struct kunit *test)
{
	static const u64 ranges[] = {
		0x350704000ULL, 0x35070402bULL,
		0x350730000ULL, 0x350733fffULL,
		0x350c3c000ULL, 0x350c3c003ULL,
		0x37442c000ULL, 0x37442c003ULL,
		0x374448000ULL, 0x374448003ULL,
		0x309460000ULL, 0x309460003ULL,
		0x000000000ULL, 0x0a0000000ULL,
		0x3503c0000ULL, 0x3503e0000ULL,
	};
	static const u32 ctrl[] = { 0x31, 0x31, 0x31, 0x31, 0x31, 0x31, 0x33, 0x31 };
	static const struct isp_mmio_window expect[] = {
		{ 0x309460000ULL, SZ_16K },
		{ 0x3503c0000ULL, 0x24000 },
		{ 0x350704000ULL, SZ_16K },
		{ 0x350730000ULL, SZ_16K },
		{ 0x350c3c000ULL, SZ_16K },
		{ 0x37442c000ULL, SZ_16K },
		{ 0x374448000ULL, SZ_16K },
	};
	static const u64 bad[] = { 0x35070402bULL, 0x350704000ULL };
	struct isp_mmio_window mmio[ARRAY_SIZE(ctrl)];
	int used;

	used = isp_dart_dapf_mmio_windows(ranges, ctrl, ARRAY_SIZE(ctrl), mmio);
	KUNIT_ASSERT_EQ(test, used, (int)ARRAY_SIZE(expect));
	for (unsigned int i = 0; i < ARRAY_SIZE(expect); i++) {
		KUNIT_EXPECT_EQ(test, mmio[i].base, expect[i].base);
		KUNIT_EXPECT_EQ(test, mmio[i].size, expect[i].size);
	}
	KUNIT_EXPECT_EQ(test, isp_dart_dapf_mmio_windows(bad, ctrl, 1, mmio), -EINVAL);
}

/* A two-cell address and size, as on the ISP's parent bus. */
static void isp_test_iommu_addresses(struct kunit *test)
{
	__be32 cells = cpu_to_be32(2);
	__be32 maps[] = {
		cpu_to_be32(1), cpu_to_be32(0x100), 0, 0, cpu_to_be32(SZ_16K),
		cpu_to_be32(1), cpu_to_be32(0x100), cpu_to_be32(SZ_16K), 0, cpu_to_be32(SZ_32K),
	};
	struct property ns = {
		.name = "#size-cells", .value = &cells, .length = sizeof(cells),
	};
	struct property na = {
		.name = "#address-cells", .value = &cells, .length = sizeof(cells), .next = &ns,
	};
	struct property prop = { .name = "iommu-addresses", .value = maps };
	struct device_node bus = { .name = "soc", .full_name = "soc", .properties = &na };
	struct device_node isp = {
		.name = "isp", .full_name = "isp", .parent = &bus, .phandle = 1,
	};
	struct device_node region = {
		.name = "heap", .full_name = "heap", .properties = &prop,
	};
	phys_addr_t base;
	size_t size;

	of_node_init(&bus);
	of_node_init(&isp);
	of_node_init(&region);

	/* Include partial cells and a complete tuple followed by a short one. */
	for (int len = 0; len <= sizeof(maps); len++) {
		prop.length = len;
		if (len == sizeof(maps) / 2 || len == sizeof(maps)) {
			KUNIT_ASSERT_EQ(test, isp_of_iova(&isp, &region, &base, &size), 0);
			KUNIT_EXPECT_EQ(test, base, len == sizeof(maps) ?
					0x10000004000ULL : 0x10000000000ULL);
			KUNIT_EXPECT_EQ(test, size, len == sizeof(maps) ? SZ_32K : SZ_16K);
		} else {
			KUNIT_EXPECT_LT_MSG(test, isp_of_iova(&isp, &region, &base, &size),
					    0, "length %d", len);
		}
	}

	maps[0] = 0;
	KUNIT_EXPECT_LT(test, isp_of_iova(&isp, &region, &base, &size), 0);
	isp.phandle = 0;
	KUNIT_EXPECT_LT(test, isp_of_iova(&isp, &region, &base, &size), 0);
	prop.length = sizeof(maps) / 2;
	KUNIT_EXPECT_EQ(test, isp_of_iova(&isp, &region, &base, &size), 0);
	maps[4] = 0;
	KUNIT_EXPECT_LT(test, isp_of_iova(&isp, &region, &base, &size), 0);
	maps[1] = cpu_to_be32(U32_MAX);
	maps[2] = cpu_to_be32(0xffffc000);
	maps[4] = cpu_to_be32(SZ_16K);
	KUNIT_EXPECT_LT(test, isp_of_iova(&isp, &region, &base, &size), 0);
}

static void isp_test_iova_window(struct kunit *test)
{
	const u64 start = 0x10000000000ULL;
	const u64 vm_size = 0xa0000000;
	struct apple_isp *isp = kunit_kzalloc(test, sizeof(*isp), GFP_KERNEL);
	struct iommu_domain_geometry *geometry;

	KUNIT_ASSERT_NOT_NULL(test, isp);
	isp->domain = kunit_kzalloc(test, sizeof(*isp->domain), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, isp->domain);
	geometry = &isp->domain->geometry;
	geometry->force_aperture = true;
	geometry->aperture_start = start;
	geometry->aperture_end = start + SZ_4G - 1;
	isp->fw_iova_mask = U64_MAX;
	isp->shift = 14;
	isp->fw.heap_base = start + SZ_1M;
	isp->fw.heap_top = isp->fw.heap_base + SZ_16K;
	KUNIT_ASSERT_EQ(test, isp_iova_window(isp, vm_size), 0);
	KUNIT_EXPECT_EQ(test, isp->iova_size, vm_size - SZ_1M - SZ_16K);
	KUNIT_EXPECT_LT(test, isp_iova_window(isp, 0), 0);
	KUNIT_EXPECT_LT(test, isp_iova_window(isp, SZ_4G + SZ_16K), 0);

	isp->fw.heap_top = start + vm_size - SZ_16K;
	KUNIT_ASSERT_EQ(test, isp_iova_window(isp, vm_size), 0);
	KUNIT_EXPECT_EQ(test, isp->iova_size, SZ_16K);
	isp->fw.heap_top++;
	KUNIT_EXPECT_LT(test, isp_iova_window(isp, vm_size), 0);
	isp->fw.heap_top = start + vm_size;
	KUNIT_EXPECT_LT(test, isp_iova_window(isp, vm_size), 0);
	isp->fw.heap_top += SZ_16K;
	KUNIT_EXPECT_LT(test, isp_iova_window(isp, vm_size), 0);

	/* T8140 ignores the high firmware address bits. */
	geometry->aperture_start = 0;
	geometry->aperture_end = SZ_32G - 1;
	isp->fw.heap_top = start + SZ_2M;
	KUNIT_EXPECT_LT(test, isp_iova_window(isp, vm_size), 0);
	isp->fw_iova_mask = GENMASK_ULL(35, 0);
	KUNIT_EXPECT_EQ(test, isp_iova_window(isp, vm_size), 0);
}

static struct kunit_case isp_dapf_test_cases[] = {
	KUNIT_CASE(isp_test_iommu_addresses),
	KUNIT_CASE(isp_test_iova_window),
	KUNIT_CASE(isp_test_dapf_in_fw_mmio),
	KUNIT_CASE(isp_test_dapf_mmio_windows),
	KUNIT_CASE(isp_test_dapf_mmio_merge),
	KUNIT_CASE(isp_test_dart_dapf_mmio),
	KUNIT_CASE(isp_test_dapf_program),
	KUNIT_CASE(isp_test_dapf_program_t6050),
	{}
};

static struct kunit_suite isp_dapf_test_suite = {
	.name = "apple-isp-dapf",
	.test_cases = isp_dapf_test_cases,
};

kunit_test_suite(isp_dapf_test_suite);

/*
 * A deferred start detects the camera once: its firmware must keep running
 * or start again. Only firmware that starts again, from a restored copy or
 * from its own memory, is quiesced before the power-down.
 */
static void isp_test_firmware_lifetime(struct kunit *test)
{
	const struct of_device_id *match;

	for (match = apple_isp_of_match; match->compatible[0]; match++) {
		const struct apple_isp_hw *hw = match->data;

		if (hw->deferred_start)
			KUNIT_EXPECT_TRUE_MSG(test, hw->resident_fw || hw->fw_restore,
					      "%s", match->compatible);
		KUNIT_EXPECT_FALSE_MSG(test, hw->resident_fw && hw->fw_restore, "%s",
				       match->compatible);
		if (hw->coproc_quiesce)
			KUNIT_EXPECT_TRUE_MSG(test, hw->fw_restore || hw->fw_restart, "%s",
					      match->compatible);
		/* Only firmware that starts again idles before it stops. */
		if (hw->fw_idle_ms)
			KUNIT_EXPECT_TRUE_MSG(test, hw->fw_restore || hw->fw_restart, "%s",
					      match->compatible);
		/* The fallback keeps restartable firmware resident. */
		if (hw->resident_fallback)
			KUNIT_EXPECT_TRUE_MSG(test, hw->fw_restore && hw->num_dapf,
					      "%s", match->compatible);
	}
}

static void isp_test_sensor_sysfs(struct kunit *test)
{
	struct device *dev = kunit_device_register(test, "apple-isp-sensor-test");
	struct apple_isp *isp;
	/* sysfs_emit() wants the page-aligned buffer sysfs hands to show(). */
	char *buf = kunit_kzalloc(test, PAGE_SIZE, GFP_KERNEL);

	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	KUNIT_ASSERT_NOT_NULL(test, buf);
	KUNIT_EXPECT_EQ(test, sensor_show(dev, &dev_attr_sensor, buf), -ENODATA);

	isp = kunit_kzalloc(test, sizeof(*isp), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, isp);
	mutex_init(&isp->video_lock);
	dev_set_drvdata(dev, isp);

	/* Before detection on deferred-start hardware, report -ENODATA. */
	KUNIT_EXPECT_EQ(test, sensor_show(dev, &dev_attr_sensor, buf), -ENODATA);

	isp_get_current_format(isp)->id = ISP_IMX958_2224_01;
	isp->camera_detected = true;
	KUNIT_EXPECT_EQ(test, sensor_show(dev, &dev_attr_sensor, buf),
			(ssize_t)strlen("imx958-uw\n"));
	KUNIT_EXPECT_STREQ(test, buf, "imx958-uw\n");
}

static unsigned int isp_test_suspends;
static unsigned int isp_test_restarts;

static void isp_test_pm_suspend_stream(struct apple_isp *isp)
{
	isp_test_suspends++;
}

static void isp_test_pm_restart(struct apple_isp *isp)
{
	isp_test_restarts++;
}

/*
 * A refused system sleep sends PM_POST_SUSPEND only to the notifiers before
 * the one that refused (pm_notifier_call_chain_robust()). Replay the ISP's
 * two notifiers, before (priority 1) and after (priority -1) the ANE's, for
 * a sleep that went through and for refusals before and after the late one:
 * the stream a prepare stopped restarts exactly once in each.
 */
static void isp_test_pm_refused_sleep(struct kunit *test)
{
	static const struct apple_isp_hw hw = {};
	struct apple_isp *isp = kunit_kzalloc(test, sizeof(*isp), GFP_KERNEL);
	static const struct {
		const char *name;
		/* +1/-1: that notifier gets prepare or post, in chain order. */
		int prepare[2], post[2];
	} runs[] = {
		{ "sleep", { 1, -1 }, { 1, -1 } },
		{ "refused between the two", { 1, 0 }, { 1, 0 } },
		{ "refused after the late one", { 1, -1 }, { 1, -1 } },
	};

	KUNIT_ASSERT_NOT_NULL(test, isp);
	isp->hw = &hw;
	apple_isp_firmware_init(isp);
	kunit_activate_static_stub(test, apple_isp_pm_restart, isp_test_pm_restart);
	for (unsigned int r = 0; r < ARRAY_SIZE(runs); r++) {
		isp_test_restarts = 0;
		for (unsigned int i = 0; i < 2; i++) {
			if (runs[r].prepare[i] > 0)
				apple_isp_pm_notify(&isp->pm_nb, PM_SUSPEND_PREPARE, NULL);
			else if (runs[r].prepare[i] < 0)
				apple_isp_pm_post_notify(&isp->pm_post_nb,
							 PM_SUSPEND_PREPARE, NULL);
		}
		for (unsigned int i = 0; i < 2; i++) {
			if (runs[r].post[i] > 0)
				apple_isp_pm_notify(&isp->pm_nb, PM_POST_SUSPEND, NULL);
			else if (runs[r].post[i] < 0)
				apple_isp_pm_post_notify(&isp->pm_post_nb, PM_POST_SUSPEND, NULL);
		}
		KUNIT_EXPECT_EQ_MSG(test, isp_test_restarts, 1, "%s", runs[r].name);
		KUNIT_EXPECT_FALSE_MSG(test, isp->pm_post_armed, "%s", runs[r].name);
	}
}

/*
 * Hibernation and restore transitions coordinate with the ANE peer the same
 * way as suspend: pm_nb (priority 1) suspends an active stream ahead of the
 * ANE's notifier, pm_post_nb (priority -1) arms and restarts after the ANE
 * wakes, and a refusal between the two restarts from pm_nb. Also verify that
 * apple_isp_pm_restart() clears fw_sleep_stopped when idle resident firmware
 * was halted across sleep/hibernation with an ANE peer attached.
 */
static void isp_test_pm_hibernation(struct kunit *test)
{
	static const struct apple_isp_hw hw = {};
	struct apple_isp *isp = kunit_kzalloc(test, sizeof(*isp), GFP_KERNEL);
	static const struct {
		const char *name;
		unsigned long prep;
		unsigned long post;
		bool refused_between;
	} runs[] = {
		{ "hibernation", PM_HIBERNATION_PREPARE, PM_POST_HIBERNATION, false },
		{ "hibernation refused between", PM_HIBERNATION_PREPARE,
		  PM_POST_HIBERNATION, true },
		{ "restore", PM_RESTORE_PREPARE, PM_POST_RESTORE, false },
		{ "restore refused between", PM_RESTORE_PREPARE,
		  PM_POST_RESTORE, true },
	};

	KUNIT_ASSERT_NOT_NULL(test, isp);
	isp->hw = &hw;
	isp->ane = kunit_kzalloc(test, sizeof(int), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, isp->ane);
	mutex_init(&isp->video_lock);
	INIT_WORK(&isp->resume_work, apple_isp_resume_work);
	apple_isp_firmware_init(isp);

	kunit_activate_static_stub(test, apple_isp_pm_suspend_stream,
				   isp_test_pm_suspend_stream);
	kunit_activate_static_stub(test, apple_isp_pm_restart,
				   isp_test_pm_restart);

	for (unsigned int r = 0; r < ARRAY_SIZE(runs); r++) {
		isp_test_suspends = 0;
		isp_test_restarts = 0;

		apple_isp_pm_notify(&isp->pm_nb, runs[r].prep, NULL);
		if (!runs[r].refused_between)
			apple_isp_pm_post_notify(&isp->pm_post_nb,
						 runs[r].prep, NULL);

		apple_isp_pm_notify(&isp->pm_nb, runs[r].post, NULL);
		if (!runs[r].refused_between)
			apple_isp_pm_post_notify(&isp->pm_post_nb,
						 runs[r].post, NULL);

		KUNIT_EXPECT_EQ_MSG(test, isp_test_suspends, 1, "%s",
				    runs[r].name);
		KUNIT_EXPECT_EQ_MSG(test, isp_test_restarts, 1, "%s",
				    runs[r].name);
		KUNIT_EXPECT_FALSE_MSG(test, isp->pm_post_armed, "%s",
				       runs[r].name);
	}

	/*
	 * Idle resident firmware stopped for hibernation sets fw_sleep_stopped
	 * without ISP_STATE_SLEEPING; apple_isp_resume() defers to the post
	 * notifier when an ANE peer is attached, so apple_isp_pm_restart()
	 * must schedule resume_work to clear fw_sleep_stopped.
	 */
	kunit_deactivate_static_stub(test, apple_isp_pm_restart);
	isp->fw_sleep_stopped = true;
	apple_isp_pm_post_notify(&isp->pm_post_nb, PM_HIBERNATION_PREPARE, NULL);
	apple_isp_pm_post_notify(&isp->pm_post_nb, PM_POST_HIBERNATION, NULL);
	flush_work(&isp->resume_work);
	KUNIT_EXPECT_FALSE(test, isp->fw_sleep_stopped);
	KUNIT_EXPECT_FALSE(test, isp->pm_post_armed);
}

static void isp_test_t8122_peer_doorbell(struct kunit *test)
{
	KUNIT_EXPECT_EQ(test, apple_isp_hw_t8122.peer_doorbell, 0x2a5468000ULL);
	KUNIT_EXPECT_EQ(test, apple_isp_hw_t8122.peer_doorbell_value, 0x10U);
}

static void isp_test_t6030_peer_doorbell(struct kunit *test)
{
	KUNIT_EXPECT_EQ(test, apple_isp_hw_t6030.peer_doorbell, 0x2c9468000ULL);
	KUNIT_EXPECT_EQ(test, apple_isp_hw_t6030.peer_doorbell_value, 0x10U);
}

static void isp_test_t8140_peer_doorbell(struct kunit *test)
{
	KUNIT_EXPECT_EQ(test, apple_isp_hw_t8140.peer_doorbell, 0x321668000ULL);
	KUNIT_EXPECT_EQ(test, apple_isp_hw_t8140.peer_doorbell_value, 0x10U);
}

/*
 * T8132's PMP clock and bandwidth scratch registers must match the established
 * 64-bit MMIO addresses and lie inside the J604/J713 ISP DART DAPF windows
 * (0x3803c0000..0x3803e4000 and 0x382824000..0x382824004) and their derived
 * 16 KiB firmware MMIO mappings.
 */
static void isp_test_t8132_pmp_scratch(struct kunit *test)
{
	const unsigned int num = ARRAY_SIZE(isp_test_dapf_j713);
	struct isp_mmio_window mmio[ARRAY_SIZE(isp_test_dapf_j713)];
	unsigned int used = isp_dapf_mmio_windows(isp_test_dapf_j713, num, mmio);
	bool clk_dapf = false, bw_dapf = false;
	bool clk_mmio = false, bw_mmio = false;

	KUNIT_EXPECT_EQ(test, apple_isp_hw_t8132.clock_scratch, 0x3803d0ce0ULL);
	KUNIT_EXPECT_EQ(test, apple_isp_hw_t8132.clock_base, 0ULL);
	KUNIT_EXPECT_EQ(test, apple_isp_hw_t8132.clock_bit, 0U);
	KUNIT_EXPECT_EQ(test, apple_isp_hw_t8132.clock_size, 8U);
	KUNIT_EXPECT_EQ(test, apple_isp_hw_t8132.bandwidth_scratch, 0x382824000ULL);
	KUNIT_EXPECT_EQ(test, apple_isp_hw_t8132.bandwidth_base, 0ULL);
	KUNIT_EXPECT_EQ(test, apple_isp_hw_t8132.bandwidth_bit, 0U);
	KUNIT_EXPECT_EQ(test, apple_isp_hw_t8132.bandwidth_size, 8U);

	for (unsigned int i = 0; i < num; i++) {
		const struct isp_dapf_window *w = &isp_test_dapf_j713[i];

		if (apple_isp_hw_t8132.clock_scratch >= w->start &&
		    apple_isp_hw_t8132.clock_scratch +
		    apple_isp_hw_t8132.clock_size - 1 <= w->end)
			clk_dapf = true;
		/*
		 * The ADT DAPF bandwidth window (0x382824000..0x382824004)
		 * records the inclusive start address of both 32-bit halves
		 * of the 8-byte register.
		 */
		if (apple_isp_hw_t8132.bandwidth_scratch >= w->start &&
		    apple_isp_hw_t8132.bandwidth_scratch + 4 <= w->end)
			bw_dapf = true;
	}
	KUNIT_EXPECT_TRUE(test, clk_dapf);
	KUNIT_EXPECT_TRUE(test, bw_dapf);

	for (unsigned int i = 0; i < used; i++) {
		if (apple_isp_hw_t8132.clock_scratch >= mmio[i].base &&
		    apple_isp_hw_t8132.clock_scratch +
		    apple_isp_hw_t8132.clock_size <= mmio[i].base + mmio[i].size)
			clk_mmio = true;
		if (apple_isp_hw_t8132.bandwidth_scratch >= mmio[i].base &&
		    apple_isp_hw_t8132.bandwidth_scratch +
		    apple_isp_hw_t8132.bandwidth_size <= mmio[i].base + mmio[i].size)
			bw_mmio = true;
	}
	KUNIT_EXPECT_TRUE(test, clk_mmio);
	KUNIT_EXPECT_TRUE(test, bw_mmio);
}

static struct kunit_case isp_hw_test_cases[] = {
	KUNIT_CASE(isp_test_firmware_lifetime),
	KUNIT_CASE(isp_test_sensor_sysfs),
	KUNIT_CASE(isp_test_pm_refused_sleep),
	KUNIT_CASE(isp_test_pm_hibernation),
	KUNIT_CASE(isp_test_t8122_peer_doorbell),
	KUNIT_CASE(isp_test_t6030_peer_doorbell),
	KUNIT_CASE(isp_test_t8140_peer_doorbell),
	KUNIT_CASE(isp_test_t8132_pmp_scratch),
	{}
};

static struct kunit_suite isp_hw_test_suite = {
	.name = "apple-isp-hw",
	.test_cases = isp_hw_test_cases,
};

kunit_test_suite(isp_hw_test_suite);

MODULE_IMPORT_NS("EXPORTED_FOR_KUNIT_TESTING");
