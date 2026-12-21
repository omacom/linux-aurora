// SPDX-License-Identifier: GPL-2.0-only
/* Apple AVE auxiliary DMA fault reporting. */

#include <linux/atomic.h>
#include <linux/bitops.h>
#include <linux/err.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/list.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/slab.h>
#include <linux/spinlock.h>

#include "ave-dma.h"

#define AVE_DMA_ERROR_STATUS		0x40
#define AVE_DMA_ERROR_PENDING		BIT(31)
#define AVE_DMA_ERROR_ACK_MASK		0x27c
#define AVE_DMA_ERROR_INFO0		0x44
#define AVE_DMA_ERROR_INFO1		0x48
#define AVE_DMA_ERROR_INFO2		0x4c
#define AVE_DMA_ERROR_ADDRESS		0x50
#define AVE_DMA_ERROR_INFO3		0x58
#define AVE_DMA_ERROR_INFO4		0x60
#define AVE_DMA_ERROR_INFO5		0x64

struct apple_ave_dma;

struct apple_ave_dma_faults {
	struct list_head node;
	struct device_node *pd_node;
	unsigned int refs;
	atomic64_t count;
	struct mutex dmas_lock;	/* serializes dmas list during fault sync/detach */
	struct list_head dmas;
};

static DEFINE_MUTEX(apple_ave_dma_faults_lock);
static LIST_HEAD(apple_ave_dma_faults_list);

struct apple_ave_dma_faults *
apple_ave_dma_faults_get(struct device_node *sys_pd)
{
	struct apple_ave_dma_faults *entry;

	if (!sys_pd)
		return NULL;

	mutex_lock(&apple_ave_dma_faults_lock);
	list_for_each_entry(entry, &apple_ave_dma_faults_list, node) {
		if (entry->pd_node == sys_pd) {
			entry->refs++;
			mutex_unlock(&apple_ave_dma_faults_lock);
			return entry;
		}
	}

	entry = kzalloc(sizeof(*entry), GFP_KERNEL);
	if (!entry) {
		mutex_unlock(&apple_ave_dma_faults_lock);
		return ERR_PTR(-ENOMEM);
	}
	entry->pd_node = of_node_get(sys_pd);
	entry->refs = 1;
	atomic64_set(&entry->count, 0);
	mutex_init(&entry->dmas_lock);
	INIT_LIST_HEAD(&entry->dmas);
	list_add_tail(&entry->node, &apple_ave_dma_faults_list);
	mutex_unlock(&apple_ave_dma_faults_lock);
	return entry;
}
EXPORT_SYMBOL_GPL(apple_ave_dma_faults_get);

void apple_ave_dma_faults_put(struct apple_ave_dma_faults *faults)
{
	bool free_entry;

	if (IS_ERR_OR_NULL(faults))
		return;

	mutex_lock(&apple_ave_dma_faults_lock);
	free_entry = !--faults->refs;
	if (free_entry)
		list_del(&faults->node);
	mutex_unlock(&apple_ave_dma_faults_lock);

	if (free_entry) {
		mutex_destroy(&faults->dmas_lock);
		of_node_put(faults->pd_node);
		kfree(faults);
	}
}
EXPORT_SYMBOL_GPL(apple_ave_dma_faults_put);

u64 apple_ave_dma_fault_count(const struct apple_ave_dma_faults *faults)
{
	if (IS_ERR_OR_NULL(faults))
		return 0;
	return (u64)atomic64_read_acquire(&faults->count);
}
EXPORT_SYMBOL_GPL(apple_ave_dma_fault_count);

static void apple_ave_dma_fault_record_impl(struct apple_ave_dma_faults *faults)
{
	if (!IS_ERR_OR_NULL(faults))
		atomic64_add_return_release(1, &faults->count);
}

#if IS_ENABLED(CONFIG_VIDEO_APPLE_AVE_CMD_KUNIT_TEST)
void apple_ave_dma_fault_record(struct apple_ave_dma_faults *faults)
{
	apple_ave_dma_fault_record_impl(faults);
}
EXPORT_SYMBOL_GPL(apple_ave_dma_fault_record);
#endif

struct apple_ave_dma {
	struct device *dev;
	void __iomem *base;
	int irq;
	struct list_head faults_node;
	struct apple_ave_dma_faults *faults;
	struct notifier_block pd_nb;
	/*
	 * Held by the handler from its check through its last register access
	 * and by the domain's PRE_OFF notification, so no read can outlive the
	 * domain, threaded handlers (threadirqs) included. Raw: the notification
	 * comes under the irq-safe PMGR domain's lock.
	 */
	raw_spinlock_t lock;
	/* ps_venc_sys is on: the apertures answer */
	bool powered;
	/* free_irq() has started; CONFIG_DEBUG_SHIRQ calls the handler there */
	bool stopping;
};

/*
 * The device itself stays runtime-suspended even while the encoder runs, so
 * the domain's own on/off notifications tell the handler when it may read.
 */
static int apple_ave_dma_pd_notify(struct notifier_block *nb,
				   unsigned long action, void *data)
{
	struct apple_ave_dma *dma = container_of(nb, struct apple_ave_dma, pd_nb);
	unsigned long flags;

	if (action != GENPD_NOTIFY_ON && action != GENPD_NOTIFY_PRE_OFF)
		return NOTIFY_OK;

	/* A handler already reading finishes before the domain goes off */
	raw_spin_lock_irqsave(&dma->lock, flags);
	dma->powered = action == GENPD_NOTIFY_ON;
	raw_spin_unlock_irqrestore(&dma->lock, flags);
	return NOTIFY_OK;
}

static void apple_ave_dma_remove_notifier(void *data)
{
	dev_pm_genpd_remove_notifier(data);
}

static void apple_ave_dma_put_faults(void *data)
{
	apple_ave_dma_faults_put(data);
}

static void apple_ave_dma_stop(void *data)
{
	struct apple_ave_dma *dma = data;
	unsigned long flags;

	raw_spin_lock_irqsave(&dma->lock, flags);
	dma->stopping = true;
	raw_spin_unlock_irqrestore(&dma->lock, flags);
}

static irqreturn_t apple_ave_dma_irq(int irq, void *data)
{
	struct apple_ave_dma *dma = data;
	unsigned long flags;
	u32 status, info[7];

	raw_spin_lock_irqsave(&dma->lock, flags);
	/* A sharer's interrupt, a spurious one or teardown: no MMIO while off */
	if (dma->stopping || !dma->powered) {
		raw_spin_unlock_irqrestore(&dma->lock, flags);
		return IRQ_NONE;
	}

	status = readl(dma->base + AVE_DMA_ERROR_STATUS);
	if (!(status & AVE_DMA_ERROR_PENDING)) {
		raw_spin_unlock_irqrestore(&dma->lock, flags);
		return IRQ_NONE;
	}

	info[0] = readl(dma->base + AVE_DMA_ERROR_INFO0);
	info[1] = readl(dma->base + AVE_DMA_ERROR_INFO1);
	info[2] = readl(dma->base + AVE_DMA_ERROR_INFO2);
	info[3] = readl(dma->base + AVE_DMA_ERROR_ADDRESS);
	info[4] = readl(dma->base + AVE_DMA_ERROR_INFO3);
	info[5] = readl(dma->base + AVE_DMA_ERROR_INFO4);
	info[6] = readl(dma->base + AVE_DMA_ERROR_INFO5);

	/* The implemented error bits are write-one-to-clear. */
	writel(status & AVE_DMA_ERROR_ACK_MASK,
	       dma->base + AVE_DMA_ERROR_STATUS);
	readl(dma->base + AVE_DMA_ERROR_STATUS);
	apple_ave_dma_fault_record_impl(dma->faults);
	raw_spin_unlock_irqrestore(&dma->lock, flags);

	dev_err_ratelimited(dma->dev,
			    "DMA fault: status %08x info %08x %08x %08x address %08x info %08x %08x %08x\n",
			    status, info[0], info[1], info[2], info[3], info[4],
			    info[5], info[6]);
	return IRQ_HANDLED;
}

u64 apple_ave_dma_fault_sync(struct apple_ave_dma_faults *faults)
{
	struct apple_ave_dma *dma;

	if (IS_ERR_OR_NULL(faults))
		return 0;

	mutex_lock(&faults->dmas_lock);
	list_for_each_entry(dma, &faults->dmas, faults_node) {
		apple_ave_dma_irq(dma->irq, dma);
		if (dma->irq > 0)
			synchronize_irq(dma->irq);
	}
	mutex_unlock(&faults->dmas_lock);
	return apple_ave_dma_fault_count(faults);
}
EXPORT_SYMBOL_GPL(apple_ave_dma_fault_sync);

static void apple_ave_dma_detach(void *data)
{
	struct apple_ave_dma *dma = data;

	mutex_lock(&dma->faults->dmas_lock);
	list_del_init(&dma->faults_node);
	mutex_unlock(&dma->faults->dmas_lock);
}

static int apple_ave_dma_probe(struct platform_device *pdev)
{
	struct apple_ave_dma *dma;
	struct device_node *sys_pd;
	int irq, ret;

	dma = devm_kzalloc(&pdev->dev, sizeof(*dma), GFP_KERNEL);
	if (!dma)
		return -ENOMEM;

	dma->dev = &pdev->dev;
	dma->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(dma->base))
		return PTR_ERR(dma->base);

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;
	dma->irq = irq;
	INIT_LIST_HEAD(&dma->faults_node);

	sys_pd = of_parse_phandle(pdev->dev.of_node, "power-domains", 0);
	dma->faults = apple_ave_dma_faults_get(sys_pd);
	of_node_put(sys_pd);
	if (IS_ERR(dma->faults))
		return PTR_ERR(dma->faults);
	if (dma->faults) {
		ret = devm_add_action_or_reset(&pdev->dev,
					       apple_ave_dma_put_faults,
					       dma->faults);
		if (ret)
			return ret;
	}

	/*
	 * The domain is on here: genpd powered it for the probe, and with
	 * runtime PM still disabled it counts this device as active. Watch
	 * it from now on, before runtime PM can let it go.
	 */
	raw_spin_lock_init(&dma->lock);
	dma->powered = true;
	dma->pd_nb.notifier_call = apple_ave_dma_pd_notify;
	ret = dev_pm_genpd_add_notifier(&pdev->dev, &dma->pd_nb);
	if (ret)
		return dev_err_probe(&pdev->dev, ret,
				     "can't watch the power domain\n");
	ret = devm_add_action_or_reset(&pdev->dev,
				       apple_ave_dma_remove_notifier, &pdev->dev);
	if (ret)
		return ret;

	/*
	 * The apertures only report faults; nothing here needs the block
	 * powered. Stay runtime-suspended so the encoder and its DARTs alone
	 * decide when ps_venc_sys is on: the firmware needs the domain
	 * power-cycled between sessions, and deep sleep needs it off.
	 */
	ret = devm_pm_runtime_enable(&pdev->dev);
	if (ret)
		return ret;

	ret = devm_request_irq(&pdev->dev, irq, apple_ave_dma_irq,
			       IRQF_SHARED, dev_name(&pdev->dev), dma);
	if (ret)
		return ret;

	/* Released first, so the handler stops reading before free_irq() */
	ret = devm_add_action_or_reset(&pdev->dev, apple_ave_dma_stop, dma);
	if (ret)
		return ret;

	if (dma->faults) {
		mutex_lock(&dma->faults->dmas_lock);
		list_add_tail(&dma->faults_node, &dma->faults->dmas);
		mutex_unlock(&dma->faults->dmas_lock);
		ret = devm_add_action_or_reset(&pdev->dev, apple_ave_dma_detach,
					       dma);
		if (ret)
			return ret;
	}

	device_enable_async_suspend(&pdev->dev);
	return 0;
}

static const struct of_device_id apple_ave_dma_of_match[] = {
	{ .compatible = "apple,ave-dma" },
	{}
};
MODULE_DEVICE_TABLE(of, apple_ave_dma_of_match);

static struct platform_driver apple_ave_dma_driver = {
	.probe = apple_ave_dma_probe,
	.driver = {
		.name = "apple-ave-dma",
		.of_match_table = apple_ave_dma_of_match,
	},
};
module_platform_driver(apple_ave_dma_driver);

MODULE_DESCRIPTION("Apple AVE auxiliary DMA fault handler");
MODULE_LICENSE("GPL");

#if IS_ENABLED(CONFIG_VIDEO_APPLE_AVE_CMD_KUNIT_TEST)
#include "ave-dma-irq-test.c"
#endif
