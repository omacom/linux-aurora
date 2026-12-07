// SPDX-License-Identifier: GPL-2.0-only
/* KUnit tests for Apple AVE auxiliary DMA fault counter registry and IRQ path. */
#include <kunit/device.h>
#include <kunit/test.h>

static void ave_dma_faults_registry_test(struct kunit *test)
{
	struct device_node *pd0, *pd1;
	struct apple_ave_dma_faults *f0_dma, *f0_ave, *f1_dma, *f0_fresh;

	KUNIT_EXPECT_NULL(test, apple_ave_dma_faults_get(NULL));
	KUNIT_EXPECT_EQ(test, apple_ave_dma_fault_count(NULL), 0ULL);

	pd0 = kunit_kzalloc(test, sizeof(*pd0), GFP_KERNEL);
	pd1 = kunit_kzalloc(test, sizeof(*pd1), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, pd0);
	KUNIT_ASSERT_NOT_NULL(test, pd1);
	of_node_init(pd0);
	of_node_init(pd1);

	/* Both sides share one counter regardless of probe order. */
	f0_ave = apple_ave_dma_faults_get(pd0);
	KUNIT_ASSERT_FALSE(test, IS_ERR_OR_NULL(f0_ave));
	f0_dma = apple_ave_dma_faults_get(pd0);
	KUNIT_ASSERT_PTR_EQ(test, f0_dma, f0_ave);

	/* A sibling AVE instance with a distinct power domain is isolated. */
	f1_dma = apple_ave_dma_faults_get(pd1);
	KUNIT_ASSERT_FALSE(test, IS_ERR_OR_NULL(f1_dma));
	KUNIT_EXPECT_PTR_NE(test, f1_dma, f0_dma);

	apple_ave_dma_fault_record_impl(f0_dma);
	KUNIT_EXPECT_EQ(test, apple_ave_dma_fault_count(f0_ave), 1ULL);
	KUNIT_EXPECT_EQ(test, apple_ave_dma_fault_count(f1_dma), 0ULL);

	/* Dropping one holder keeps the counter alive for the remaining one. */
	apple_ave_dma_faults_put(f0_dma);
	KUNIT_EXPECT_EQ(test, apple_ave_dma_fault_count(f0_ave), 1ULL);

	apple_ave_dma_faults_put(f0_ave);
	apple_ave_dma_faults_put(f1_dma);

	/* Re-acquiring after the last put starts from a fresh zero counter. */
	f0_fresh = apple_ave_dma_faults_get(pd0);
	KUNIT_ASSERT_FALSE(test, IS_ERR_OR_NULL(f0_fresh));
	KUNIT_EXPECT_EQ(test, apple_ave_dma_fault_count(f0_fresh), 0ULL);
	apple_ave_dma_faults_put(f0_fresh);
}

static void ave_dma_irq_counts_faults_test(struct kunit *test)
{
	struct device *dev;
	struct device_node *pd;
	struct apple_ave_dma dma = {};
	u32 *regs;

	dev = kunit_device_register(test, "ave-dma-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	pd = kunit_kzalloc(test, sizeof(*pd), GFP_KERNEL);
	regs = kunit_kcalloc(test, 32, sizeof(*regs), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, pd);
	KUNIT_ASSERT_NOT_NULL(test, regs);
	of_node_init(pd);

	raw_spin_lock_init(&dma.lock);
	dma.dev = dev;
	dma.base = (void __iomem *)regs;
	dma.powered = true;
	dma.faults = apple_ave_dma_faults_get(pd);
	KUNIT_ASSERT_FALSE(test, IS_ERR_OR_NULL(dma.faults));
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test, apple_ave_dma_put_faults,
						  dma.faults),
			0);

	/* Spurious / shared IRQ with PENDING clear does not count. */
	regs[AVE_DMA_ERROR_STATUS / 4] = 0x10;
	KUNIT_EXPECT_EQ(test, apple_ave_dma_irq(0, &dma), IRQ_NONE);
	KUNIT_EXPECT_EQ(test, apple_ave_dma_fault_count(dma.faults), 0ULL);

	/* Powered-off or stopping device ignores register reads and does not count. */
	regs[AVE_DMA_ERROR_STATUS / 4] = AVE_DMA_ERROR_PENDING | 0x4;
	dma.powered = false;
	KUNIT_EXPECT_EQ(test, apple_ave_dma_irq(0, &dma), IRQ_NONE);
	KUNIT_EXPECT_EQ(test, apple_ave_dma_fault_count(dma.faults), 0ULL);

	dma.powered = true;
	dma.stopping = true;
	KUNIT_EXPECT_EQ(test, apple_ave_dma_irq(0, &dma), IRQ_NONE);
	KUNIT_EXPECT_EQ(test, apple_ave_dma_fault_count(dma.faults), 0ULL);
	dma.stopping = false;

	/* Real pending DMA fault is acknowledged and increments the fault count. */
	KUNIT_EXPECT_EQ(test, apple_ave_dma_irq(0, &dma), IRQ_HANDLED);
	KUNIT_EXPECT_EQ(test, apple_ave_dma_fault_count(dma.faults), 1ULL);
	KUNIT_EXPECT_EQ(test, regs[AVE_DMA_ERROR_STATUS / 4], 0x4U);

	/* A second fault advances the counter again. */
	regs[AVE_DMA_ERROR_STATUS / 4] = AVE_DMA_ERROR_PENDING | 0x40;
	KUNIT_EXPECT_EQ(test, apple_ave_dma_irq(0, &dma), IRQ_HANDLED);
	KUNIT_EXPECT_EQ(test, apple_ave_dma_fault_count(dma.faults), 2ULL);
	KUNIT_EXPECT_EQ(test, regs[AVE_DMA_ERROR_STATUS / 4], 0x40U);

	/*
	 * apple_ave_dma_fault_sync() drains a pending hardware fault bit even
	 * before the IRQ handler runs, so a mailbox reply cannot race ahead.
	 */
	INIT_LIST_HEAD(&dma.faults_node);
	mutex_lock(&dma.faults->dmas_lock);
	list_add_tail(&dma.faults_node, &dma.faults->dmas);
	mutex_unlock(&dma.faults->dmas_lock);
	regs[AVE_DMA_ERROR_STATUS / 4] = AVE_DMA_ERROR_PENDING | 0x8;
	KUNIT_EXPECT_EQ(test, apple_ave_dma_fault_sync(dma.faults), 3ULL);
	KUNIT_EXPECT_EQ(test, apple_ave_dma_fault_count(dma.faults), 3ULL);
	apple_ave_dma_detach(&dma);
}

static struct kunit_case ave_dma_irq_test_cases[] = {
	KUNIT_CASE(ave_dma_faults_registry_test),
	KUNIT_CASE(ave_dma_irq_counts_faults_test),
	{}
};

static struct kunit_suite ave_dma_irq_test_suite = {
	.name = "apple-ave-dma-irq",
	.test_cases = ave_dma_irq_test_cases,
};

kunit_test_suite(ave_dma_irq_test_suite);
MODULE_IMPORT_NS("EXPORTED_FOR_KUNIT_TESTING");
