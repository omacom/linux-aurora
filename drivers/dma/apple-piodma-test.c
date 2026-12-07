// SPDX-License-Identifier: GPL-2.0-only
/*
 * KUnit tests for the Apple PCIe PIODMA stop handling, included from
 * apple-piodma.c.
 *
 * The engine is a plain memory register file: it is seen stopped once
 * FIFO_STATUS reports the whole FIFO available, and an engine whose FIFO
 * never drains does not stop.
 *
 * Copyright The Aurora Silicon Contributors
 */

#include <kunit/device.h>
#include <kunit/test.h>
#include <linux/completion.h>
#include <linux/irq.h>
#include <linux/irq_sim.h>
#include <linux/kthread.h>
#include <linux/platform_device.h>

/* Up to the last map register */
#define PIODMA_TEST_ENGINE_SIZE		(APPLE_PIODMA_REG_MAP_BASE + \
					 APPLE_PIODMA_ROUTE_COUNT * \
					 APPLE_PIODMA_REG_MAP_STRIDE)
#define PIODMA_TEST_FABRIC_SIZE		0x10
#define PIODMA_TEST_WAIT_MS		2000

struct piodma_test {
	struct apple_piodma piodma;
	atomic_t freed;
	atomic_t callbacks;
	enum dmaengine_tx_result result;
	struct completion synchronized;
	bool sync_started;
};

static struct piodma_test *to_piodma_test(struct virt_dma_desc *vd)
{
	return container_of(to_apple_piodma(vd->tx.chan), struct piodma_test,
			    piodma);
}

static void piodma_test_desc_free(struct virt_dma_desc *vd)
{
	atomic_inc(&to_piodma_test(vd)->freed);
	apple_piodma_desc_free(vd);
}

static void piodma_test_callback(void *param,
				 const struct dmaengine_result *result)
{
	struct piodma_test *t = param;

	t->result = result->result;
	atomic_inc(&t->callbacks);
}

static u32 piodma_test_reg(struct piodma_test *t, u32 reg)
{
	return readl(t->piodma.engine + reg);
}

static void piodma_test_set_stuck(struct piodma_test *t, bool stuck)
{
	writel(stuck ? 0 : APPLE_PIODMA_FIFO_DEPTH,
	       t->piodma.engine + APPLE_PIODMA_REG_FIFO_STATUS);
}

static struct piodma_test *piodma_test_alloc(struct kunit *test)
{
	struct apple_piodma *piodma;
	struct piodma_test *t;
	struct device *dev;

	dev = kunit_device_register(test, "apple-piodma-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	t = kunit_kzalloc(test, sizeof(*t), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, t);
	piodma = &t->piodma;
	piodma->dev = dev;
	piodma->engine = (void __iomem *)kunit_kzalloc(test,
			PIODMA_TEST_ENGINE_SIZE, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, (void __force *)piodma->engine);
	piodma->fabric = (void __iomem *)kunit_kzalloc(test,
			PIODMA_TEST_FABRIC_SIZE, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, (void __force *)piodma->fabric);
	piodma->slot = kunit_kzalloc(test, sizeof(*piodma->slot), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, piodma->slot);
	piodma->irq = 0;

	mutex_init(&piodma->reset_lock);
	INIT_DELAYED_WORK(&piodma->reset_work, apple_piodma_reset_work);
	piodma->vc.desc_free = piodma_test_desc_free;
	piodma->dma.dev = dev;
	INIT_LIST_HEAD(&piodma->dma.channels);
	vchan_init(&piodma->vc, &piodma->dma);
	init_completion(&t->synchronized);

	/* As after runtime resume: configured and running. */
	piodma_test_set_stuck(t, false);
	KUNIT_ASSERT_EQ(test, apple_piodma_hw_init(piodma), 0);
	test->priv = t;
	return t;
}

static void piodma_test_cleanup_t(struct piodma_test *t)
{
	unsigned long flags;

	if (!t)
		return;
	piodma_test_set_stuck(t, false);
	spin_lock_irqsave(&t->piodma.vc.lock, flags);
	t->piodma.suspended = false;
	if (t->piodma.stopping)
		mod_delayed_work(system_dfl_wq, &t->piodma.reset_work, 0);
	spin_unlock_irqrestore(&t->piodma.vc.lock, flags);
	if (t->sync_started)
		wait_for_completion(&t->synchronized);
	apple_piodma_terminate_all(&t->piodma.vc.chan);
	apple_piodma_synchronize(&t->piodma.vc.chan);
	cancel_delayed_work_sync(&t->piodma.reset_work);
	vchan_free_chan_resources(&t->piodma.vc);
	tasklet_kill(&t->piodma.vc.task);
	mutex_destroy(&t->piodma.reset_lock);
}

static void piodma_test_exit(struct kunit *test)
{
	piodma_test_cleanup_t(test->priv);
}

static void piodma_test_cleanup_action(void *data)
{
	piodma_test_cleanup_t(data);
}

static struct piodma_test *piodma_test_alloc_managed(struct kunit *test)
{
	struct piodma_test *t = piodma_test_alloc(test);

	test->priv = NULL;
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test,
						  piodma_test_cleanup_action,
						  t),
			0);
	return t;
}

static void piodma_test_submit(struct kunit *test, struct piodma_test *t,
			       dma_addr_t dst, dma_addr_t src)
{
	struct dma_async_tx_descriptor *tx;

	tx = apple_piodma_prep_memcpy(&t->piodma.vc.chan, dst, src, SZ_64,
				      DMA_PREP_INTERRUPT);
	KUNIT_ASSERT_NOT_NULL(test, tx);
	tx->callback_result = piodma_test_callback;
	tx->callback_param = t;
	KUNIT_ASSERT_GE(test, dmaengine_submit(tx), 0);
}

static int piodma_test_synchronize_fn(void *data)
{
	struct piodma_test *t = data;

	apple_piodma_synchronize(&t->piodma.vc.chan);
	complete_all(&t->synchronized);
	return 0;
}

static bool piodma_test_synced(struct piodma_test *t, unsigned int ms)
{
	return wait_for_completion_timeout(&t->synchronized,
					   msecs_to_jiffies(ms));
}

static bool piodma_test_wait(atomic_t *counter, int value)
{
	unsigned long timeout = jiffies + msecs_to_jiffies(PIODMA_TEST_WAIT_MS);

	while (atomic_read(counter) < value) {
		if (time_after(jiffies, timeout))
			return false;
		msleep(20);
	}
	return true;
}

/* A stopped engine: synchronize returns and the request is freed. */
static void piodma_terminate_stopped_test(struct kunit *test)
{
	struct piodma_test *t = piodma_test_alloc(test);

	piodma_test_submit(test, t, SZ_8K, SZ_4K);
	apple_piodma_issue_pending(&t->piodma.vc.chan);
	KUNIT_EXPECT_TRUE(test, piodma_test_reg(t, APPLE_PIODMA_REG_COMMAND) &
			  APPLE_PIODMA_COMMAND_RUN);

	apple_piodma_terminate_all(&t->piodma.vc.chan);
	apple_piodma_synchronize(&t->piodma.vc.chan);
	KUNIT_EXPECT_FALSE(test, t->piodma.stopping);
	KUNIT_EXPECT_FALSE(test, t->piodma.halted);
	KUNIT_EXPECT_EQ(test, atomic_read(&t->freed), 1);
	KUNIT_EXPECT_EQ(test, atomic_read(&t->callbacks), 0);
}

/*
 * An engine that does not stop: synchronize waits, and keeps the request,
 * until the engine is seen stopped.
 */
static void piodma_terminate_unconfirmed_test(struct kunit *test)
{
	struct piodma_test *t = piodma_test_alloc(test);
	struct task_struct *task;

	piodma_test_submit(test, t, SZ_8K, SZ_4K);
	apple_piodma_issue_pending(&t->piodma.vc.chan);
	piodma_test_set_stuck(t, true);
	apple_piodma_terminate_all(&t->piodma.vc.chan);
	KUNIT_EXPECT_TRUE(test, t->piodma.stopping);

	task = kthread_run(piodma_test_synchronize_fn, t, "piodma-test-sync");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, task);
	t->sync_started = true;
	/* Several stop attempts, each failing. */
	KUNIT_EXPECT_FALSE(test, piodma_test_synced(t, 5 * APPLE_PIODMA_RESET_RETRY_MS));
	KUNIT_EXPECT_TRUE(test, t->piodma.stopping);
	KUNIT_EXPECT_TRUE(test, t->piodma.halted);
	KUNIT_EXPECT_EQ(test, atomic_read(&t->freed), 0);

	piodma_test_set_stuck(t, false);
	KUNIT_EXPECT_TRUE(test, piodma_test_synced(t, PIODMA_TEST_WAIT_MS));
	KUNIT_EXPECT_FALSE(test, t->piodma.stopping);
	KUNIT_EXPECT_EQ(test, atomic_read(&t->freed), 1);
	KUNIT_EXPECT_EQ(test, atomic_read(&t->callbacks), 0);
}

/*
 * A request that failed on an engine that does not stop: its client is not
 * told before the engine is seen stopped, and the next request waits.
 */
static void piodma_failed_unconfirmed_test(struct kunit *test)
{
	struct piodma_test *t = piodma_test_alloc(test);
	struct apple_piodma *piodma = &t->piodma;
	struct apple_piodma_desc *first;
	u32 packet1;

	piodma_test_submit(test, t, SZ_8K, SZ_4K);
	piodma_test_submit(test, t, SZ_16K, SZ_4K);
	apple_piodma_issue_pending(&piodma->vc.chan);
	first = piodma->active;
	KUNIT_ASSERT_NOT_NULL(test, first);
	packet1 = le32_to_cpu(piodma->slot->packet[1]);

	/* An error interrupt, and the engine does not stop. */
	piodma_test_set_stuck(t, true);
	writel(BIT(1), piodma->engine + APPLE_PIODMA_REG_IRQ_STATUS);
	KUNIT_EXPECT_EQ(test, apple_piodma_irq(0, piodma), IRQ_HANDLED);
	writel(0, piodma->engine + APPLE_PIODMA_REG_IRQ_STATUS);
	KUNIT_EXPECT_PTR_EQ(test, piodma->failed, first);
	KUNIT_EXPECT_NULL(test, piodma->active);
	KUNIT_EXPECT_TRUE(test, piodma->stopping);

	flush_delayed_work(&piodma->reset_work);
	msleep(2 * APPLE_PIODMA_RESET_RETRY_MS);
	KUNIT_EXPECT_TRUE(test, piodma->stopping);
	KUNIT_EXPECT_PTR_EQ(test, piodma->failed, first);
	KUNIT_EXPECT_NULL(test, piodma->active);
	KUNIT_EXPECT_FALSE(test, piodma_test_reg(t, APPLE_PIODMA_REG_COMMAND) &
			   APPLE_PIODMA_COMMAND_RUN);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(piodma->slot->packet[1]), packet1);
	KUNIT_EXPECT_EQ(test, atomic_read(&t->callbacks), 0);
	KUNIT_EXPECT_EQ(test, atomic_read(&t->freed), 0);

	/* Seen stopped: the failure is reported and the next request runs. */
	piodma_test_set_stuck(t, false);
	flush_delayed_work(&piodma->reset_work);
	KUNIT_EXPECT_FALSE(test, piodma->stopping);
	KUNIT_EXPECT_NULL(test, piodma->failed);
	KUNIT_EXPECT_NOT_NULL(test, piodma->active);
	KUNIT_EXPECT_PTR_NE(test, piodma->active, first);
	KUNIT_EXPECT_TRUE(test, piodma_test_reg(t, APPLE_PIODMA_REG_COMMAND) &
			  APPLE_PIODMA_COMMAND_RUN);
	KUNIT_EXPECT_TRUE(test, piodma_test_wait(&t->callbacks, 1));
	KUNIT_EXPECT_EQ(test, t->result, DMA_TRANS_ABORTED);
	KUNIT_EXPECT_TRUE(test, piodma_test_wait(&t->freed, 1));
}

/* Terminating a failed request on an engine that does not stop holds it. */
static void piodma_failed_terminate_test(struct kunit *test)
{
	struct piodma_test *t = piodma_test_alloc(test);
	struct apple_piodma *piodma = &t->piodma;
	struct task_struct *task;

	piodma_test_submit(test, t, SZ_8K, SZ_4K);
	apple_piodma_issue_pending(&piodma->vc.chan);
	piodma_test_set_stuck(t, true);
	writel(BIT(1), piodma->engine + APPLE_PIODMA_REG_IRQ_STATUS);
	apple_piodma_irq(0, piodma);
	writel(0, piodma->engine + APPLE_PIODMA_REG_IRQ_STATUS);
	apple_piodma_terminate_all(&piodma->vc.chan);
	KUNIT_EXPECT_NULL(test, piodma->failed);

	task = kthread_run(piodma_test_synchronize_fn, t, "piodma-test-sync");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, task);
	t->sync_started = true;
	KUNIT_EXPECT_FALSE(test, piodma_test_synced(t, 3 * APPLE_PIODMA_RESET_RETRY_MS));
	KUNIT_EXPECT_EQ(test, atomic_read(&t->freed), 0);

	piodma_test_set_stuck(t, false);
	KUNIT_EXPECT_TRUE(test, piodma_test_synced(t, PIODMA_TEST_WAIT_MS));
	KUNIT_EXPECT_EQ(test, atomic_read(&t->freed), 1);
	/* A terminated request's client is not called back. */
	KUNIT_EXPECT_EQ(test, atomic_read(&t->callbacks), 0);
}

struct piodma_link_mock {
	struct device dev;
	struct apple_piodma *piodma;
	atomic_t *irq_requested;
	int holds;
	int gets;
	int puts;
	int running_on_put;
	int irq_enabled_on_put;
	int irq_requested_on_put;
	int fail_ret;
};

static int piodma_test_link_get(struct device *host)
{
	struct piodma_link_mock *m = container_of(host, struct piodma_link_mock, dev);

	m->gets++;
	if (m->fail_ret)
		return m->fail_ret;
	m->holds++;
	return 0;
}

static void piodma_test_link_put(struct device *host)
{
	struct piodma_link_mock *m = container_of(host, struct piodma_link_mock, dev);

	if (m->piodma &&
	    (readl(m->piodma->engine + APPLE_PIODMA_REG_COMMAND) &
	     APPLE_PIODMA_COMMAND_RUN))
		m->running_on_put++;
	if (m->piodma && m->piodma->irq > 0) {
		struct irq_data *d = irq_get_irq_data(m->piodma->irq);

		if (d && !irqd_irq_disabled(d))
			m->irq_enabled_on_put++;
	}
	if (m->irq_requested && atomic_read(m->irq_requested))
		m->irq_requested_on_put++;
	m->puts++;
	m->holds--;
}

/*
 * Address-width parsing and IOMMU aperture validation:
 * - T8132's 1 TiB+ PCIe DART window is refused cleanly with -EOPNOTSUPP;
 * - low 36-bit windows (T8122, T6041) and unforced apertures pass;
 * - out-of-range apple,address-bits values are rejected with -EINVAL.
 */
static void piodma_aperture_validation_test(struct kunit *test)
{
	__be32 bits_35 = cpu_to_be32(35);
	__be32 bits_36 = cpu_to_be32(36);
	__be32 bits_42 = cpu_to_be32(42);
	__be32 bits_43 = cpu_to_be32(43);
	struct property prop = { .name = "apple,address-bits",
				 .length = sizeof(bits_36) };
	struct device_node np = {};
	struct device dev = { .of_node = &np };
	u32 addr_bits = 0;

	/* Absent property defaults to the 36-bit packet width. */
	KUNIT_EXPECT_EQ(test, apple_piodma_parse_addr_bits(&dev, &addr_bits), 0);
	KUNIT_EXPECT_EQ(test, addr_bits, APPLE_PIODMA_PACKET_BITS);

	/* Valid 36-bit and 42-bit hardware widths are accepted. */
	np.properties = &prop;
	prop.value = &bits_36;
	KUNIT_EXPECT_EQ(test, apple_piodma_parse_addr_bits(&dev, &addr_bits), 0);
	KUNIT_EXPECT_EQ(test, addr_bits, 36);

	prop.value = &bits_42;
	KUNIT_EXPECT_EQ(test, apple_piodma_parse_addr_bits(&dev, &addr_bits), 0);
	KUNIT_EXPECT_EQ(test, addr_bits, 42);

	/* Out-of-range widths are rejected. */
	prop.value = &bits_35;
	KUNIT_EXPECT_EQ(test, apple_piodma_parse_addr_bits(&dev, &addr_bits), -EINVAL);
	prop.value = &bits_43;
	KUNIT_EXPECT_EQ(test, apple_piodma_parse_addr_bits(&dev, &addr_bits), -EINVAL);

	/* Unforced aperture passes. */
	KUNIT_EXPECT_EQ(test,
			apple_piodma_validate_aperture(false, 0x10000100000ULL,
						       0x1003fefffffULL,
						       APPLE_PIODMA_PACKET_MASK),
			0);
	/* T8122/T6041 low aperture passes. */
	KUNIT_EXPECT_EQ(test,
			apple_piodma_validate_aperture(true, 0, 0x3fffffffULL,
						       APPLE_PIODMA_PACKET_MASK),
			0);
	/* T8132 J713 1 TiB+ aperture is refused cleanly with -EOPNOTSUPP. */
	KUNIT_EXPECT_EQ(test,
			apple_piodma_validate_aperture(true, 0x10000100000ULL,
						       0x1003fefffffULL,
						       APPLE_PIODMA_PACKET_MASK),
			-EOPNOTSUPP);
	/* Aperture too small for the 16 KiB arena is refused. */
	KUNIT_EXPECT_EQ(test,
			apple_piodma_validate_aperture(true, 0, APPLE_PIODMA_ARENA_SIZE - 2,
						       APPLE_PIODMA_PACKET_MASK),
			-EOPNOTSUPP);
	/* Unaligned 16 KiB window starting at 4 KiB holds no 16 KiB-aligned arena. */
	KUNIT_EXPECT_EQ(test,
			apple_piodma_validate_aperture(true, SZ_4K,
						       SZ_4K + APPLE_PIODMA_ARENA_SIZE - 1,
						       APPLE_PIODMA_PACKET_MASK),
			-EOPNOTSUPP);
	/* Unaligned start with a full 16 KiB-aligned arena inside passes. */
	KUNIT_EXPECT_EQ(test,
			apple_piodma_validate_aperture(true, SZ_4K,
						       2 * APPLE_PIODMA_ARENA_SIZE - 1,
						       APPLE_PIODMA_PACKET_MASK),
			0);
	/* Aperture starting at the top edge of 36-bit reach overflows the mask. */
	KUNIT_EXPECT_EQ(test,
			apple_piodma_validate_aperture(true,
						       APPLE_PIODMA_PACKET_MASK - SZ_4K + 1,
						       APPLE_PIODMA_PACKET_MASK + SZ_16K,
						       APPLE_PIODMA_PACKET_MASK),
			-EOPNOTSUPP);
}

/*
 * Runtime PM holds the PCIe host out of ASPM L1 substates while the engine is
 * active, releases the hold on hw_init failure or suspend, and never leaks or
 * double-releases.
 */
static void piodma_pcie_link_hold_test(struct kunit *test)
{
	struct piodma_test *t = piodma_test_alloc(test);
	struct apple_piodma *piodma = &t->piodma;
	struct piodma_link_mock *mock;

	mock = kunit_kzalloc(test, sizeof(*mock), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, mock);
	mock->piodma = piodma;
	dev_set_drvdata(piodma->dev, piodma);
	piodma->pcie_host = &mock->dev;
	piodma->link_get = piodma_test_link_get;
	piodma->link_put = piodma_test_link_put;

	/* Normal runtime resume acquires the hold; suspend releases it. */
	KUNIT_EXPECT_EQ(test, apple_piodma_runtime_resume(piodma->dev), 0);
	KUNIT_EXPECT_TRUE(test, piodma->link_held);
	KUNIT_EXPECT_EQ(test, mock->holds, 1);
	KUNIT_EXPECT_EQ(test, mock->gets, 1);

	/* A second resume while already held does not double-acquire. */
	KUNIT_EXPECT_EQ(test, apple_piodma_runtime_resume(piodma->dev), 0);
	KUNIT_EXPECT_EQ(test, mock->holds, 1);
	KUNIT_EXPECT_EQ(test, mock->gets, 1);

	KUNIT_EXPECT_EQ(test, apple_piodma_runtime_suspend(piodma->dev), 0);
	KUNIT_EXPECT_FALSE(test, piodma->link_held);
	KUNIT_EXPECT_EQ(test, mock->holds, 0);
	KUNIT_EXPECT_EQ(test, mock->puts, 1);

	/* Repeated suspend does not underflow. */
	KUNIT_EXPECT_EQ(test, apple_piodma_runtime_suspend(piodma->dev), 0);
	KUNIT_EXPECT_EQ(test, mock->holds, 0);
	KUNIT_EXPECT_EQ(test, mock->puts, 1);

	/* If hw_init fails during resume, the link hold is unwound. */
	piodma_test_set_stuck(t, true);
	KUNIT_EXPECT_EQ(test, apple_piodma_runtime_resume(piodma->dev), -ETIMEDOUT);
	KUNIT_EXPECT_FALSE(test, piodma->link_held);
	KUNIT_EXPECT_EQ(test, mock->holds, 0);
	piodma_test_set_stuck(t, false);

	/* If link_get fails, resume fails without touching the engine. */
	mock->fail_ret = -EBUSY;
	KUNIT_EXPECT_EQ(test, apple_piodma_runtime_resume(piodma->dev), -EBUSY);
	KUNIT_EXPECT_FALSE(test, piodma->link_held);
	KUNIT_EXPECT_EQ(test, mock->holds, 0);
	mock->fail_ret = 0;

	/*
	 * Forced suspend with an active request stops the engine before
	 * releasing the L1SS hold, refuses suspend (-EBUSY) while keeping the
	 * hold if the engine does not become idle, and replays the cut-off
	 * chunk on resume once stopped.
	 */
	KUNIT_EXPECT_EQ(test, apple_piodma_runtime_resume(piodma->dev), 0);
	{
		struct apple_piodma_desc desc = {
			.src = SZ_64K,
			.dst = SZ_128K,
			.len = SZ_4K,
		};

		piodma->active = &desc;
		piodma_test_set_stuck(t, true);
		KUNIT_EXPECT_EQ(test, apple_piodma_runtime_suspend(piodma->dev), -EBUSY);
		KUNIT_EXPECT_TRUE(test, piodma->link_held);
		KUNIT_EXPECT_EQ(test, mock->holds, 1);

		piodma_test_set_stuck(t, false);
		cancel_delayed_work_sync(&piodma->reset_work);
		KUNIT_EXPECT_EQ(test, apple_piodma_runtime_suspend(piodma->dev), 0);
		KUNIT_EXPECT_FALSE(test, piodma->link_held);
		KUNIT_EXPECT_EQ(test, mock->holds, 0);
		KUNIT_EXPECT_PTR_EQ(test, piodma->active, &desc);

		KUNIT_EXPECT_EQ(test, apple_piodma_runtime_resume(piodma->dev), 0);
		KUNIT_EXPECT_TRUE(test, piodma->link_held);
		KUNIT_EXPECT_EQ(test, mock->holds, 1);
		KUNIT_EXPECT_EQ(test,
				readl(piodma->engine + APPLE_PIODMA_REG_COMMAND) &
				APPLE_PIODMA_COMMAND_RUN,
				APPLE_PIODMA_COMMAND_RUN);

		piodma->active = NULL;
		writel(0, piodma->engine + APPLE_PIODMA_REG_COMMAND);
		KUNIT_EXPECT_EQ(test, apple_piodma_runtime_suspend(piodma->dev), 0);
		KUNIT_EXPECT_EQ(test, mock->running_on_put, 0);
	}
}

/*
 * Forced suspend timeout with an active request returns -EBUSY, keeps the L1SS
 * hold, and queues reset_work. Once the engine stops and reset_work succeeds,
 * the retained active chunk is replayed instead of stalling with active set.
 */
static void piodma_suspend_timeout_replay_test(struct kunit *test)
{
	struct piodma_test *t = piodma_test_alloc(test);
	struct apple_piodma *piodma = &t->piodma;
	struct piodma_link_mock *mock;
	struct apple_piodma_desc *active;
	u8 initial_tag;

	mock = kunit_kzalloc(test, sizeof(*mock), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, mock);
	mock->piodma = piodma;
	dev_set_drvdata(piodma->dev, piodma);
	piodma->pcie_host = &mock->dev;
	piodma->link_get = piodma_test_link_get;
	piodma->link_put = piodma_test_link_put;

	KUNIT_ASSERT_EQ(test, apple_piodma_runtime_resume(piodma->dev), 0);
	piodma_test_submit(test, t, SZ_8K, SZ_4K);
	apple_piodma_issue_pending(&piodma->vc.chan);
	active = piodma->active;
	KUNIT_ASSERT_NOT_NULL(test, active);
	initial_tag = piodma->tag;
	KUNIT_EXPECT_TRUE(test, piodma_test_reg(t, APPLE_PIODMA_REG_COMMAND) &
			  APPLE_PIODMA_COMMAND_RUN);

	/* Stuck engine: suspend refuses (-EBUSY), keeps hold, queues reset_work. */
	piodma_test_set_stuck(t, true);
	KUNIT_EXPECT_EQ(test, apple_piodma_runtime_suspend(piodma->dev), -EBUSY);
	KUNIT_EXPECT_TRUE(test, piodma->link_held);
	KUNIT_EXPECT_EQ(test, mock->holds, 1);
	KUNIT_EXPECT_FALSE(test, piodma->suspended);
	KUNIT_EXPECT_TRUE(test, piodma->halted);
	KUNIT_EXPECT_TRUE(test, piodma->stopping);
	KUNIT_EXPECT_PTR_EQ(test, piodma->active, active);

	/* Engine becomes idle: reset_work re-inits and replays the retained chunk. */
	piodma_test_set_stuck(t, false);
	flush_delayed_work(&piodma->reset_work);
	KUNIT_EXPECT_FALSE(test, piodma->halted);
	KUNIT_EXPECT_FALSE(test, piodma->stopping);
	KUNIT_EXPECT_PTR_EQ(test, piodma->active, active);
	KUNIT_EXPECT_TRUE(test, piodma_test_reg(t, APPLE_PIODMA_REG_COMMAND) &
			  APPLE_PIODMA_COMMAND_RUN);
	KUNIT_EXPECT_NE(test, piodma->tag, initial_tag);

	/* Completion IRQ for the replayed chunk completes the descriptor normally. */
	writel(FIELD_PREP(APPLE_PIODMA_TAG, piodma->tag),
	       piodma->engine + APPLE_PIODMA_REG_COMPLETED_TAG);
	writel(0, piodma->engine + APPLE_PIODMA_REG_COMMAND);
	writel(APPLE_PIODMA_IRQ_COMPLETION,
	       piodma->engine + APPLE_PIODMA_REG_IRQ_STATUS);
	KUNIT_EXPECT_EQ(test, apple_piodma_irq(0, piodma), IRQ_HANDLED);
	writel(0, piodma->engine + APPLE_PIODMA_REG_IRQ_STATUS);
	KUNIT_EXPECT_NULL(test, piodma->active);
	KUNIT_EXPECT_TRUE(test, piodma_test_wait(&t->callbacks, 1));
	KUNIT_EXPECT_EQ(test, t->result, DMA_TRANS_NOERROR);
	KUNIT_EXPECT_TRUE(test, piodma_test_wait(&t->freed, 1));
	KUNIT_EXPECT_EQ(test, mock->running_on_put, 0);
}

/*
 * Reset work queued behind a failed request must not restart a queued
 * descriptor during or after a successful suspend window before resume
 * re-acquires the PCIe L1SS hold.
 */
static void piodma_suspend_reset_interleaving_test(struct kunit *test)
{
	struct piodma_test *t = piodma_test_alloc(test);
	struct apple_piodma *piodma = &t->piodma;
	struct piodma_link_mock *mock;
	struct apple_piodma_desc *first;

	mock = kunit_kzalloc(test, sizeof(*mock), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, mock);
	mock->piodma = piodma;
	dev_set_drvdata(piodma->dev, piodma);
	piodma->pcie_host = &mock->dev;
	piodma->link_get = piodma_test_link_get;
	piodma->link_put = piodma_test_link_put;

	KUNIT_ASSERT_EQ(test, apple_piodma_runtime_resume(piodma->dev), 0);
	piodma_test_submit(test, t, SZ_8K, SZ_4K);
	piodma_test_submit(test, t, SZ_16K, SZ_4K);
	apple_piodma_issue_pending(&piodma->vc.chan);
	first = piodma->active;
	KUNIT_ASSERT_NOT_NULL(test, first);

	/*
	 * Error IRQ fails the first request and queues reset_work while a
	 * second descriptor is waiting. Keep stuck briefly so reset_work
	 * reschedules, then make the engine idle before suspend runs.
	 */
	piodma_test_set_stuck(t, true);
	writel(BIT(1), piodma->engine + APPLE_PIODMA_REG_IRQ_STATUS);
	KUNIT_EXPECT_EQ(test, apple_piodma_irq(0, piodma), IRQ_HANDLED);
	writel(0, piodma->engine + APPLE_PIODMA_REG_IRQ_STATUS);
	KUNIT_EXPECT_PTR_EQ(test, piodma->failed, first);
	KUNIT_EXPECT_NULL(test, piodma->active);
	flush_delayed_work(&piodma->reset_work);

	/* Suspend observes idle, marks suspended, releases L1SS, cancels work. */
	piodma_test_set_stuck(t, false);
	KUNIT_EXPECT_EQ(test, apple_piodma_runtime_suspend(piodma->dev), 0);
	KUNIT_EXPECT_TRUE(test, piodma->suspended);
	KUNIT_EXPECT_TRUE(test, piodma->halted);
	KUNIT_EXPECT_FALSE(test, piodma->link_held);
	KUNIT_EXPECT_EQ(test, mock->holds, 0);
	KUNIT_EXPECT_EQ(test, mock->running_on_put, 0);
	KUNIT_EXPECT_NULL(test, piodma->active);
	KUNIT_EXPECT_FALSE(test, piodma_test_reg(t, APPLE_PIODMA_REG_COMMAND) &
			   APPLE_PIODMA_COMMAND_RUN);

	/*
	 * Even if an already-dispatched reset_work callback executes after
	 * suspend released L1SS, the suspended gate prevents re-init or queue
	 * restart while the link hold is dropped.
	 */
	apple_piodma_reset_work(&piodma->reset_work.work);
	KUNIT_EXPECT_TRUE(test, piodma->suspended);
	KUNIT_EXPECT_TRUE(test, piodma->halted);
	KUNIT_EXPECT_FALSE(test, piodma->link_held);
	KUNIT_EXPECT_NULL(test, piodma->active);
	KUNIT_EXPECT_PTR_EQ(test, piodma->failed, first);
	KUNIT_EXPECT_FALSE(test, piodma_test_reg(t, APPLE_PIODMA_REG_COMMAND) &
			   APPLE_PIODMA_COMMAND_RUN);
	KUNIT_EXPECT_EQ(test, atomic_read(&t->callbacks), 0);

	/* Resume re-acquires L1SS, completes the failed request, and runs the second. */
	KUNIT_EXPECT_EQ(test, apple_piodma_runtime_resume(piodma->dev), 0);
	KUNIT_EXPECT_FALSE(test, piodma->suspended);
	KUNIT_EXPECT_FALSE(test, piodma->halted);
	KUNIT_EXPECT_FALSE(test, piodma->stopping);
	KUNIT_EXPECT_TRUE(test, piodma->link_held);
	KUNIT_EXPECT_EQ(test, mock->holds, 1);
	KUNIT_EXPECT_NULL(test, piodma->failed);
	KUNIT_EXPECT_NOT_NULL(test, piodma->active);
	KUNIT_EXPECT_PTR_NE(test, piodma->active, first);
	KUNIT_EXPECT_TRUE(test, piodma_test_reg(t, APPLE_PIODMA_REG_COMMAND) &
			  APPLE_PIODMA_COMMAND_RUN);
	KUNIT_EXPECT_TRUE(test, piodma_test_wait(&t->callbacks, 1));
	KUNIT_EXPECT_EQ(test, t->result, DMA_TRANS_ABORTED);
	KUNIT_EXPECT_TRUE(test, piodma_test_wait(&t->freed, 1));
	KUNIT_EXPECT_EQ(test, mock->running_on_put, 0);
}

struct piodma_sync_worker {
	struct piodma_test *t;
	struct task_struct *task;
	struct completion done;
};

static int piodma_sync_worker_fn(void *data)
{
	struct piodma_sync_worker *w = data;

	apple_piodma_synchronize(&w->t->piodma.vc.chan);
	complete_all(&w->done);
	while (!kthread_should_stop())
		schedule_timeout_interruptible(msecs_to_jiffies(10));
	return 0;
}

static void piodma_sync_worker_cleanup(void *data)
{
	struct piodma_sync_worker *w = data;
	struct apple_piodma *piodma = &w->t->piodma;
	unsigned long flags;

	/* Unblock a wedged synchronize() on failure before joining the worker. */
	piodma_test_set_stuck(w->t, false);
	spin_lock_irqsave(&piodma->vc.lock, flags);
	piodma->suspended = false;
	if (piodma->stopping)
		mod_delayed_work(system_dfl_wq, &piodma->reset_work, 0);
	spin_unlock_irqrestore(&piodma->vc.lock, flags);
	wait_for_completion_timeout(&w->done, msecs_to_jiffies(PIODMA_TEST_WAIT_MS));
	kthread_stop(w->task);
}

static struct piodma_sync_worker *
piodma_spawn_sync_worker(struct kunit *test, struct piodma_test *t)
{
	struct piodma_sync_worker *w;

	w = kunit_kzalloc(test, sizeof(*w), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, w);
	w->t = t;
	init_completion(&w->done);
	w->task = kthread_run(piodma_sync_worker_fn, w, "piodma-sync-w");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, w->task);
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test,
						  piodma_sync_worker_cleanup,
						  w),
			0);
	return w;
}

/*
 * Once runtime suspend confirms the engine is idle, stopping must be cleared:
 * otherwise a terminate/synchronize issued while suspended livelocks forever
 * because reset_work skips re-init while suspended.
 */
static void piodma_suspend_clears_stopping_test(struct kunit *test)
{
	struct piodma_test *t = piodma_test_alloc_managed(test);
	struct apple_piodma *piodma = &t->piodma;
	struct piodma_link_mock *mock;
	struct piodma_sync_worker *w;

	mock = kunit_kzalloc(test, sizeof(*mock), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, mock);
	mock->piodma = piodma;
	dev_set_drvdata(piodma->dev, piodma);
	piodma->pcie_host = &mock->dev;
	piodma->link_get = piodma_test_link_get;
	piodma->link_put = piodma_test_link_put;

	KUNIT_ASSERT_EQ(test, apple_piodma_runtime_resume(piodma->dev), 0);
	piodma_test_submit(test, t, SZ_8K, SZ_4K);
	apple_piodma_issue_pending(&piodma->vc.chan);

	/* Fail the active request on a stuck engine so stopping becomes true. */
	piodma_test_set_stuck(t, true);
	writel(BIT(1), piodma->engine + APPLE_PIODMA_REG_IRQ_STATUS);
	KUNIT_EXPECT_EQ(test, apple_piodma_irq(0, piodma), IRQ_HANDLED);
	writel(0, piodma->engine + APPLE_PIODMA_REG_IRQ_STATUS);
	KUNIT_ASSERT_TRUE(test, piodma->stopping);
	flush_delayed_work(&piodma->reset_work);

	/* Engine becomes idle and runtime suspend succeeds. */
	piodma_test_set_stuck(t, false);
	KUNIT_ASSERT_EQ(test, apple_piodma_runtime_suspend(piodma->dev), 0);
	KUNIT_EXPECT_TRUE(test, piodma->suspended);
	KUNIT_EXPECT_FALSE(test, piodma->stopping);

	/* Terminate + synchronize while suspended must return promptly. */
	apple_piodma_terminate_all(&piodma->vc.chan);
	w = piodma_spawn_sync_worker(test, t);
	KUNIT_EXPECT_NE(test,
			wait_for_completion_timeout(&w->done,
						    msecs_to_jiffies(500)),
			0UL);
	KUNIT_EXPECT_EQ(test, atomic_read(&t->freed), 1);
	KUNIT_EXPECT_EQ(test, atomic_read(&t->callbacks), 0);
}

/*
 * Terminating a retained active request while runtime-suspended must not touch
 * engine MMIO (which is power-gated with L1SS released) and must not set
 * stopping or deadlock synchronize().
 */
static void piodma_terminate_while_suspended_test(struct kunit *test)
{
	struct piodma_test *t = piodma_test_alloc_managed(test);
	struct apple_piodma *piodma = &t->piodma;
	struct piodma_link_mock *mock;
	struct piodma_sync_worker *w;

	mock = kunit_kzalloc(test, sizeof(*mock), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, mock);
	mock->piodma = piodma;
	dev_set_drvdata(piodma->dev, piodma);
	piodma->pcie_host = &mock->dev;
	piodma->link_get = piodma_test_link_get;
	piodma->link_put = piodma_test_link_put;

	KUNIT_ASSERT_EQ(test, apple_piodma_runtime_resume(piodma->dev), 0);
	piodma_test_submit(test, t, SZ_8K, SZ_4K);
	apple_piodma_issue_pending(&piodma->vc.chan);
	KUNIT_ASSERT_NOT_NULL(test, piodma->active);

	/* Suspend stops the idle engine and retains active for resume replay. */
	KUNIT_ASSERT_EQ(test, apple_piodma_runtime_suspend(piodma->dev), 0);
	KUNIT_ASSERT_TRUE(test, piodma->suspended);
	KUNIT_ASSERT_NOT_NULL(test, piodma->active);
	KUNIT_ASSERT_FALSE(test, piodma->link_held);

	/* Canary in COMMAND detects any MMIO write while suspended. */
	writel(0xdeadbeefU, piodma->engine + APPLE_PIODMA_REG_COMMAND);
	apple_piodma_terminate_all(&piodma->vc.chan);
	KUNIT_EXPECT_NULL(test, piodma->active);
	KUNIT_EXPECT_EQ(test, piodma_test_reg(t, APPLE_PIODMA_REG_COMMAND),
			0xdeadbeefU);
	KUNIT_EXPECT_FALSE(test, piodma->stopping);

	w = piodma_spawn_sync_worker(test, t);
	KUNIT_EXPECT_NE(test,
			wait_for_completion_timeout(&w->done,
						    msecs_to_jiffies(500)),
			0UL);
	KUNIT_EXPECT_EQ(test, atomic_read(&t->freed), 1);
	KUNIT_EXPECT_EQ(test, atomic_read(&t->callbacks), 0);

	/* Later resume must succeed without replaying the terminated request. */
	KUNIT_EXPECT_EQ(test, apple_piodma_runtime_resume(piodma->dev), 0);
	KUNIT_EXPECT_NULL(test, piodma->active);
	KUNIT_EXPECT_FALSE(test, piodma_test_reg(t, APPLE_PIODMA_REG_COMMAND) &
			   APPLE_PIODMA_COMMAND_RUN);
}

struct piodma_irq_sim_ctx {
	atomic_t requested;
};

static int piodma_irq_sim_requested(struct irq_domain *domain,
				    irq_hw_number_t hwirq, void *data)
{
	struct piodma_irq_sim_ctx *ictx = data;

	atomic_inc(&ictx->requested);
	return 0;
}

static void piodma_irq_sim_released(struct irq_domain *domain,
				    irq_hw_number_t hwirq, void *data)
{
	struct piodma_irq_sim_ctx *ictx = data;

	atomic_dec(&ictx->requested);
}

static const struct irq_sim_ops piodma_irq_sim_ops = {
	.irq_sim_irq_requested = piodma_irq_sim_requested,
	.irq_sim_irq_released = piodma_irq_sim_released,
};

struct piodma_irq_poke_worker {
	int irq;
	struct completion ready;
	struct task_struct *task;
};

static int piodma_irq_poke_fn(void *data)
{
	struct piodma_irq_poke_worker *w = data;

	complete(&w->ready);
	while (!kthread_should_stop()) {
		irq_set_irqchip_state(w->irq, IRQCHIP_STATE_PENDING, true);
		usleep_range(500, 1000);
	}
	return 0;
}

static void piodma_irq_poke_cleanup(void *data)
{
	struct piodma_irq_poke_worker *w = data;

	kthread_stop(w->task);
	put_task_struct(w->task);
}

static void piodma_test_dispose_irq_action(void *data)
{
	irq_dispose_mapping((unsigned long)data);
}

static void piodma_test_free_irq_action(void *data)
{
	struct apple_piodma *piodma = data;

	if (piodma->irq > 0)
		devm_free_irq(piodma->dev, piodma->irq, piodma);
}

/*
 * Runtime suspend must disable and synchronize the threaded IRQ before
 * releasing the PCIe L1SS link hold so no IRQ handler touches engine MMIO
 * while suspended, and repeated suspend/resume/failure cycles must stay
 * balanced without triggering unbalanced-IRQ warnings.
 */
static void piodma_suspend_disables_irq_test(struct kunit *test)
{
	struct piodma_test *t = piodma_test_alloc_managed(test);
	struct apple_piodma *piodma = &t->piodma;
	struct piodma_link_mock *mock;
	struct piodma_irq_sim_ctx *ictx;
	struct piodma_irq_poke_worker *poker;
	struct irq_domain *sim;
	struct irq_data *irqd;
	int irq;

	ictx = devm_kzalloc(piodma->dev, sizeof(*ictx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ictx);
	sim = devm_irq_domain_create_sim_full(piodma->dev, NULL, 1,
					      &piodma_irq_sim_ops, ictx);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, sim);
	irq = irq_create_mapping(sim, 0);
	KUNIT_ASSERT_GT(test, irq, 0);
	KUNIT_ASSERT_EQ(test,
			devm_add_action_or_reset(piodma->dev,
						 piodma_test_dispose_irq_action,
						 (void *)(unsigned long)irq),
			0);
	piodma->irq = irq;

	KUNIT_ASSERT_EQ(test,
			devm_request_threaded_irq(piodma->dev, irq, NULL,
						  apple_piodma_irq,
						  IRQF_ONESHOT,
						  "piodma-test", piodma),
			0);
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test,
						  piodma_test_free_irq_action,
						  piodma),
			0);
	KUNIT_ASSERT_EQ(test, atomic_read(&ictx->requested), 1);

	mock = kunit_kzalloc(test, sizeof(*mock), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, mock);
	mock->piodma = piodma;
	mock->irq_requested = &ictx->requested;
	dev_set_drvdata(piodma->dev, piodma);
	piodma->pcie_host = &mock->dev;
	piodma->link_get = piodma_test_link_get;
	piodma->link_put = piodma_test_link_put;

	KUNIT_ASSERT_EQ(test, apple_piodma_runtime_resume(piodma->dev), 0);

	/* Poke the real simulated IRQ from CPU 1 across suspend/resume. */
	poker = kunit_kzalloc(test, sizeof(*poker), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, poker);
	poker->irq = irq;
	init_completion(&poker->ready);
	poker->task = kthread_create(piodma_irq_poke_fn, poker, "piodma-irq-poke");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, poker->task);
	get_task_struct(poker->task);
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test,
						  piodma_irq_poke_cleanup,
						  poker),
			0);
	wake_up_process(poker->task);
	KUNIT_ASSERT_NE(test,
			wait_for_completion_timeout(&poker->ready,
						    msecs_to_jiffies(500)),
			0UL);

	/* Suspend must disable the IRQ before link_put() drops L1SS. */
	KUNIT_ASSERT_EQ(test, apple_piodma_runtime_suspend(piodma->dev), 0);
	irqd = irq_get_irq_data(irq);
	KUNIT_ASSERT_NOT_NULL(test, irqd);
	KUNIT_EXPECT_EQ(test, mock->irq_enabled_on_put, 0);
	KUNIT_EXPECT_TRUE(test, irqd_irq_disabled(irqd));

	/* Repeated suspend must stay balanced (no double-disable). */
	KUNIT_EXPECT_EQ(test, apple_piodma_runtime_suspend(piodma->dev), 0);
	KUNIT_EXPECT_TRUE(test, irqd_irq_disabled(irqd));

	/* Failed resume must keep the IRQ disabled. */
	piodma_test_set_stuck(t, true);
	KUNIT_EXPECT_EQ(test, apple_piodma_runtime_resume(piodma->dev), -ETIMEDOUT);
	KUNIT_EXPECT_TRUE(test, irqd_irq_disabled(irqd));
	piodma_test_set_stuck(t, false);

	/* Successful resume re-enables the IRQ exactly once. */
	KUNIT_EXPECT_EQ(test, apple_piodma_runtime_resume(piodma->dev), 0);
	KUNIT_EXPECT_FALSE(test, irqd_irq_disabled(irqd));

	/* Repeated resume must not trigger an unbalanced enable warning. */
	KUNIT_EXPECT_EQ(test, apple_piodma_runtime_resume(piodma->dev), 0);
	KUNIT_EXPECT_FALSE(test, irqd_irq_disabled(irqd));
}

static void piodma_test_pdev_unregister(void *data)
{
	platform_device_unregister(data);
}

/*
 * apple_piodma_remove() must free/synchronize the threaded IRQ before
 * cancelling reset_work, releasing the PCIe link hold, and killing vc.task;
 * relying on post-remove devm teardown leaves the IRQ live across teardown.
 */
static void piodma_remove_frees_irq_before_teardown_test(struct kunit *test)
{
	struct platform_device *pdev;
	struct piodma_irq_sim_ctx *ictx;
	struct piodma_link_mock *mock;
	struct apple_piodma *piodma;
	struct irq_domain *sim;
	void *engine, *fabric;
	int irq;

	pdev = platform_device_register_simple("apple-piodma-rm-test",
					       PLATFORM_DEVID_AUTO, NULL, 0);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, pdev);
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test,
						  piodma_test_pdev_unregister,
						  pdev),
			0);

	piodma = devm_kzalloc(&pdev->dev, sizeof(*piodma), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, piodma);
	piodma->dev = &pdev->dev;
	engine = devm_kzalloc(&pdev->dev, PIODMA_TEST_ENGINE_SIZE, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, engine);
	piodma->engine = (__force void __iomem *)engine;
	fabric = devm_kzalloc(&pdev->dev, PIODMA_TEST_FABRIC_SIZE, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, fabric);
	piodma->fabric = (__force void __iomem *)fabric;
	piodma->slot = devm_kzalloc(&pdev->dev, sizeof(*piodma->slot),
				    GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, piodma->slot);

	mutex_init(&piodma->reset_lock);
	INIT_DELAYED_WORK(&piodma->reset_work, apple_piodma_reset_work);
	piodma->vc.desc_free = apple_piodma_desc_free;
	piodma->dma.dev = &pdev->dev;
	INIT_LIST_HEAD(&piodma->dma.channels);
	dma_cap_set(DMA_MEMCPY, piodma->dma.cap_mask);
	piodma->dma.device_alloc_chan_resources =
		apple_piodma_alloc_chan_resources;
	piodma->dma.device_free_chan_resources =
		apple_piodma_free_chan_resources;
	piodma->dma.device_prep_dma_memcpy = apple_piodma_prep_memcpy;
	piodma->dma.device_issue_pending = apple_piodma_issue_pending;
	piodma->dma.device_tx_status = dma_cookie_status;
	piodma->dma.device_terminate_all = apple_piodma_terminate_all;
	piodma->dma.device_synchronize = apple_piodma_synchronize;
	vchan_init(&piodma->vc, &piodma->dma);

	ictx = devm_kzalloc(&pdev->dev, sizeof(*ictx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ictx);
	sim = devm_irq_domain_create_sim_full(&pdev->dev, NULL, 1,
					      &piodma_irq_sim_ops, ictx);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, sim);
	irq = irq_create_mapping(sim, 0);
	KUNIT_ASSERT_GT(test, irq, 0);
	KUNIT_ASSERT_EQ(test,
			devm_add_action_or_reset(&pdev->dev,
						 piodma_test_dispose_irq_action,
						 (void *)(unsigned long)irq),
			0);
	piodma->irq = irq;

	KUNIT_ASSERT_EQ(test,
			devm_request_threaded_irq(&pdev->dev, irq, NULL,
						  apple_piodma_irq,
						  IRQF_ONESHOT,
						  "piodma-rm-test", piodma),
			0);
	KUNIT_ASSERT_EQ(test, atomic_read(&ictx->requested), 1);

	mock = kunit_kzalloc(test, sizeof(*mock), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, mock);
	mock->piodma = piodma;
	mock->irq_requested = &ictx->requested;
	piodma->pcie_host = &mock->dev;
	piodma->link_get = piodma_test_link_get;
	piodma->link_put = piodma_test_link_put;
	KUNIT_ASSERT_EQ(test, apple_piodma_link_hold(piodma), 0);

	writel(APPLE_PIODMA_FIFO_DEPTH,
	       piodma->engine + APPLE_PIODMA_REG_FIFO_STATUS);
	platform_set_drvdata(pdev, piodma);
	pm_runtime_set_active(&pdev->dev);
	pm_runtime_enable(&pdev->dev);
	{
		static struct device_driver dummy_drv = {
			.name = "apple-piodma-rm-test",
			.owner = THIS_MODULE,
		};
		int reg_ret;

		pdev->dev.driver = &dummy_drv;
		reg_ret = dma_async_device_register(&piodma->dma);
		pdev->dev.driver = NULL;
		KUNIT_ASSERT_EQ(test, reg_ret, 0);
	}

	/*
	 * remove() must disable runtime PM, free the IRQ, cancel reset_work,
	 * and apply the final IRQ mask/ack before dropping the PCIe link hold
	 * and killing the tasklet.
	 */
	writel(APPLE_PIODMA_IRQ_ALL,
	       piodma->engine + APPLE_PIODMA_REG_IRQ_ENABLE);
	schedule_delayed_work(&piodma->reset_work, 0);
	apple_piodma_remove(pdev);
	KUNIT_EXPECT_FALSE(test, pm_runtime_enabled(&pdev->dev));
	KUNIT_EXPECT_EQ(test, mock->irq_requested_on_put, 0);
	KUNIT_EXPECT_EQ(test, mock->irq_enabled_on_put, 0);
	KUNIT_EXPECT_EQ(test, readl(piodma->engine + APPLE_PIODMA_REG_IRQ_ENABLE),
			0U);
	KUNIT_EXPECT_EQ(test, atomic_read(&ictx->requested), 0);
	KUNIT_EXPECT_EQ(test, mock->holds, 0);
}

static struct kunit_case apple_piodma_stop_test_cases[] = {
	KUNIT_CASE(piodma_terminate_stopped_test),
	KUNIT_CASE_SLOW(piodma_terminate_unconfirmed_test),
	KUNIT_CASE_SLOW(piodma_failed_unconfirmed_test),
	KUNIT_CASE_SLOW(piodma_failed_terminate_test),
	KUNIT_CASE(piodma_aperture_validation_test),
	KUNIT_CASE(piodma_pcie_link_hold_test),
	KUNIT_CASE(piodma_suspend_timeout_replay_test),
	KUNIT_CASE_SLOW(piodma_suspend_reset_interleaving_test),
	KUNIT_CASE(piodma_suspend_clears_stopping_test),
	KUNIT_CASE(piodma_terminate_while_suspended_test),
	KUNIT_CASE(piodma_suspend_disables_irq_test),
	KUNIT_CASE(piodma_remove_frees_irq_before_teardown_test),
	{}
};

static struct kunit_suite apple_piodma_stop_test_suite = {
	.name = "apple-piodma-stop",
	.exit = piodma_test_exit,
	.test_cases = apple_piodma_stop_test_cases,
};

kunit_test_suite(apple_piodma_stop_test_suite);
