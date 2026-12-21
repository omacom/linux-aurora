// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Apple DockChannel FIFO driver
 * Copyright The Asahi Linux Contributors
 */

#include <linux/device.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/ioport.h>
#include <linux/irq.h>
#include <linux/irqchip/chained_irq.h>
#include <linux/irqdomain.h>
#include <linux/list.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/soc/apple/dockchannel.h>
#include <linux/spinlock.h>
#include <linux/unaligned.h>
#include <linux/of.h>
#include <linux/of_platform.h>

#if IS_ENABLED(CONFIG_APPLE_DOCKCHANNEL_KUNIT_TEST)
#include <kunit/static_stub.h>
#endif

#define DOCKCHANNEL_MAX_IRQ	32

#define DOCKCHANNEL_TX_TIMEOUT_MS 1000
#define DOCKCHANNEL_RX_TIMEOUT_MS 1000

#define IRQ_MASK		0x0
#define IRQ_FLAG		0x4

#define IRQ_TX			BIT(0)
#define IRQ_RX			BIT(1)

#define CONFIG_TX_THRESH	0x0
#define CONFIG_RX_THRESH	0x4

#define DATA_TX8		0x4
#define DATA_TX16		0x8
#define DATA_TX24		0xc
#define DATA_TX32		0x10
#define DATA_TX_FREE		0x14
#define DATA_RX8		0x1c
#define DATA_RX16		0x20
#define DATA_RX24		0x24
#define DATA_RX32		0x28
#define DATA_RX_COUNT		0x2c

struct dockchannel_common;

struct dockchannel {
	struct device *dev;
	struct dockchannel_common *common;
	struct list_head node;
	int tx_irq;
	int rx_irq;
	raw_spinlock_t irq_lock;
	bool tx_irq_enabled;
	bool rx_irq_enabled;
	unsigned int rx_disarm_waiters;
	unsigned int rx_rearm_waiters;
	struct task_struct *rx_thread;

	void __iomem *config_base;
	void __iomem *data_base;

	u32 fifo_size;
	bool awaiting;
	struct completion tx_comp;
	struct completion rx_comp;

	/*
	 * Receive threshold last programmed, post-restore spurious check window,
	 * and below-threshold interrupts in a row.
	 */
	u32 rx_thresh;
	bool rx_restore_pending;
	unsigned int rx_spurious;

	void *cookie;
	void (*data_available)(void *cookie, size_t avail);
};

struct dockchannel_common {
	struct device *dev;
	struct irq_domain *domain;
	int irq;

	raw_spinlock_t lock;
	struct list_head channels;
	void __iomem *irq_base;
};

static const struct irq_chip dockchannel_irqchip;

/* Receive interrupts below the threshold in a row before they are handled anyway. */
#define DOCKCHANNEL_RX_SPURIOUS_MAX	16

/*
 * FIFO register accesses. They are functions so that the KUnit test can model
 * the FIFO behind them.
 */
static u32 dockchannel_readl(void __iomem *addr)
{
#if IS_ENABLED(CONFIG_APPLE_DOCKCHANNEL_KUNIT_TEST)
	KUNIT_STATIC_STUB_REDIRECT(dockchannel_readl, addr);
#endif
	return readl_relaxed(addr);
}

static void dockchannel_writel(u32 val, void __iomem *addr)
{
#if IS_ENABLED(CONFIG_APPLE_DOCKCHANNEL_KUNIT_TEST)
	KUNIT_STATIC_STUB_REDIRECT(dockchannel_writel, val, addr);
#endif
	writel_relaxed(val, addr);
}

static void dockchannel_writeb(u8 val, void __iomem *addr)
{
#if IS_ENABLED(CONFIG_APPLE_DOCKCHANNEL_KUNIT_TEST)
	KUNIT_STATIC_STUB_REDIRECT(dockchannel_writeb, val, addr);
#endif
	writeb_relaxed(val, addr);
}

/* Dockchannel FIFO functions */

static void dockchannel_enable_irq(struct dockchannel *dockchannel, int irq,
				   bool *enabled)
{
	unsigned long flags;

	raw_spin_lock_irqsave(&dockchannel->irq_lock, flags);
	if (!*enabled) {
		*enabled = true;
		enable_irq(irq);
	}
	raw_spin_unlock_irqrestore(&dockchannel->irq_lock, flags);
}

static void dockchannel_disable_irq_nosync(struct dockchannel *dockchannel,
					   int irq, bool *enabled)
{
	unsigned long flags;

	raw_spin_lock_irqsave(&dockchannel->irq_lock, flags);
	if (*enabled) {
		*enabled = false;
		disable_irq_nosync(irq);
	}
	raw_spin_unlock_irqrestore(&dockchannel->irq_lock, flags);
}

static void dockchannel_disable_irq(struct dockchannel *dockchannel, int irq,
				    bool *enabled)
{
	dockchannel_disable_irq_nosync(dockchannel, irq, enabled);
	synchronize_irq(irq);
}

static void dockchannel_disable_hardirq(struct dockchannel *dockchannel,
					int irq, bool *enabled)
{
	dockchannel_disable_irq_nosync(dockchannel, irq, enabled);
	synchronize_hardirq(irq);
}

static irqreturn_t dockchannel_tx_irq(int irq, void *data)
{
	struct dockchannel *dockchannel = data;

	dockchannel_disable_irq_nosync(dockchannel, irq,
				       &dockchannel->tx_irq_enabled);
	complete(&dockchannel->tx_comp);

	return IRQ_HANDLED;
}

/*
 * An interrupt with less data than the threshold that was programmed means
 * that the FIFO does not hold that threshold: after a resume from disk the
 * configuration registers hold what the boot loader or the boot kernel left,
 * while the restored interrupt state says that receive is armed. Program it
 * again and keep waiting (the interrupt stays enabled), instead of waking a
 * client to read data that is not there. Scope this strictly to the restore
 * window armed by dockchannel_restore_noirq() and end it once real data arrives,
 * the threshold is reprogrammed, or the spurious budget is exhausted.
 */
static bool dockchannel_rx_spurious(struct dockchannel *dockchannel)
{
	u32 thresh = READ_ONCE(dockchannel->rx_thresh);

	/* Pairs with smp_store_release() in dockchannel_restore_noirq(). */
	if (!smp_load_acquire(&dockchannel->rx_restore_pending))
		return false;
	if (dockchannel_readl(dockchannel->data_base + DATA_RX_COUNT) >= thresh)
		goto real;
	dockchannel_writel(thresh, dockchannel->config_base + CONFIG_RX_THRESH);
	if (dockchannel_readl(dockchannel->data_base + DATA_RX_COUNT) >= thresh)
		goto real;
	if (++dockchannel->rx_spurious <= DOCKCHANNEL_RX_SPURIOUS_MAX)
		return true;
	dev_warn_once(dockchannel->dev,
		      "receive interrupt keeps firing below its threshold (%u)\n", thresh);
real:
	dockchannel->rx_spurious = 0;
	WRITE_ONCE(dockchannel->rx_restore_pending, false);
	return false;
}

static irqreturn_t dockchannel_rx_irq(int irq, void *data)
{
	struct dockchannel *dockchannel = data;

	if (dockchannel_rx_spurious(dockchannel))
		return IRQ_HANDLED;
	dockchannel_disable_irq_nosync(dockchannel, irq,
				       &dockchannel->rx_irq_enabled);

	if (READ_ONCE(dockchannel->awaiting)) {
		return IRQ_WAKE_THREAD;
	} else {
		complete(&dockchannel->rx_comp);
		return IRQ_HANDLED;
	}
}

static irqreturn_t dockchannel_rx_irq_thread(int irq, void *data)
{
	struct dockchannel *dockchannel = data;
	size_t avail = dockchannel_readl(dockchannel->data_base + DATA_RX_COUNT);
	void (*cb)(void *cookie, size_t avail);
	void *cookie;
	unsigned long flags;

	WRITE_ONCE(dockchannel->rx_thread, current);
	raw_spin_lock_irqsave(&dockchannel->irq_lock, flags);
	WRITE_ONCE(dockchannel->awaiting, false);
	cb = dockchannel->data_available;
	cookie = dockchannel->cookie;
	raw_spin_unlock_irqrestore(&dockchannel->irq_lock, flags);

	if (cb)
		cb(cookie, avail);
	WRITE_ONCE(dockchannel->rx_thread, NULL);

	return IRQ_HANDLED;
}

int dockchannel_send(struct dockchannel *dockchannel, const void *buf, size_t count)
{
	size_t left = count;
	const u8 *p = buf;

	while (left > 0) {
		size_t avail = dockchannel_readl(dockchannel->data_base + DATA_TX_FREE);
		size_t block = min(left, avail);

		if (avail == 0) {
			size_t threshold = min((size_t)(dockchannel->fifo_size / 2), left);

			dockchannel_writel(threshold, dockchannel->config_base + CONFIG_TX_THRESH);
			reinit_completion(&dockchannel->tx_comp);
			dockchannel_enable_irq(dockchannel, dockchannel->tx_irq,
					       &dockchannel->tx_irq_enabled);

			if (!wait_for_completion_timeout(&dockchannel->tx_comp,
						 msecs_to_jiffies(DOCKCHANNEL_TX_TIMEOUT_MS))) {
				dockchannel_disable_irq(dockchannel,
							dockchannel->tx_irq,
							&dockchannel->tx_irq_enabled);
				return -ETIMEDOUT;
			}

			continue;
		}

		while (block >= 4) {
			dockchannel_writel(get_unaligned_le32(p),
					   dockchannel->data_base + DATA_TX32);
			p += 4;
			left -= 4;
			block -= 4;
		}
		while (block > 0) {
			dockchannel_writeb(*p++, dockchannel->data_base + DATA_TX8);
			left--;
			block--;
		}
	}

	return count;
}
EXPORT_SYMBOL(dockchannel_send);

int dockchannel_recv(struct dockchannel *dockchannel, void *buf, size_t count)
{
	size_t left = count;
	u8 *p = buf;

	while (left > 0) {
		size_t avail = dockchannel_readl(dockchannel->data_base + DATA_RX_COUNT);
		size_t block = min(left, avail);

		if (avail == 0) {
			size_t threshold = min((size_t)(dockchannel->fifo_size / 2), left);

			WRITE_ONCE(dockchannel->rx_thresh, threshold);
			dockchannel->rx_spurious = 0;
			WRITE_ONCE(dockchannel->rx_restore_pending, false);
			dockchannel_writel(threshold, dockchannel->config_base + CONFIG_RX_THRESH);
			reinit_completion(&dockchannel->rx_comp);
			dockchannel_enable_irq(dockchannel, dockchannel->rx_irq,
					       &dockchannel->rx_irq_enabled);

			if (!wait_for_completion_timeout(&dockchannel->rx_comp,
						 msecs_to_jiffies(DOCKCHANNEL_RX_TIMEOUT_MS))) {
				/*
				 * Clients may call dockchannel_recv() from the
				 * threaded RX IRQ callback. Wait only for the
				 * hardirq handler so a timeout does not
				 * deadlock waiting for our own IRQ thread.
				 */
				dockchannel_disable_hardirq(dockchannel,
							    dockchannel->rx_irq,
							    &dockchannel->rx_irq_enabled);
				return -ETIMEDOUT;
			}

			continue;
		}

		while (block >= 4) {
			put_unaligned_le32(dockchannel_readl(dockchannel->data_base + DATA_RX32),
					   p);
			p += 4;
			left -= 4;
			block -= 4;
		}
		while (block > 0) {
			*p++ = dockchannel_readl(dockchannel->data_base + DATA_RX8) >> 8;
			left--;
			block--;
		}
	}

	return count;
}
EXPORT_SYMBOL(dockchannel_recv);

int dockchannel_await(struct dockchannel *dockchannel,
			    void (*callback)(void *cookie, size_t avail),
			    void *cookie, size_t count)
{
	size_t threshold = min((size_t)dockchannel->fifo_size, count);
	bool in_rx_thread = READ_ONCE(dockchannel->rx_thread) == current;
	unsigned long flags;
	bool was_enabled;

	if (!count) {
		raw_spin_lock_irqsave(&dockchannel->irq_lock, flags);
		dockchannel->rx_disarm_waiters++;
		WRITE_ONCE(dockchannel->awaiting, false);
		if (dockchannel->rx_irq_enabled) {
			dockchannel->rx_irq_enabled = false;
			disable_irq_nosync(dockchannel->rx_irq);
		}
		raw_spin_unlock_irqrestore(&dockchannel->irq_lock, flags);

		if (in_rx_thread)
			synchronize_hardirq(dockchannel->rx_irq);
		else
			synchronize_irq(dockchannel->rx_irq);

		raw_spin_lock_irqsave(&dockchannel->irq_lock, flags);
		dockchannel->rx_disarm_waiters--;
		raw_spin_unlock_irqrestore(&dockchannel->irq_lock, flags);
		return 0;
	}

	raw_spin_lock_irqsave(&dockchannel->irq_lock, flags);
	if (dockchannel->rx_disarm_waiters ||
	    (in_rx_thread && dockchannel->rx_rearm_waiters)) {
		raw_spin_unlock_irqrestore(&dockchannel->irq_lock, flags);
		return 0;
	}
	if (!in_rx_thread)
		dockchannel->rx_rearm_waiters++;
	was_enabled = dockchannel->rx_irq_enabled;
	if (was_enabled) {
		dockchannel->rx_irq_enabled = false;
		disable_irq_nosync(dockchannel->rx_irq);
	}
	raw_spin_unlock_irqrestore(&dockchannel->irq_lock, flags);

	if (!in_rx_thread)
		synchronize_irq(dockchannel->rx_irq);
	else if (was_enabled)
		synchronize_hardirq(dockchannel->rx_irq);

	/*
	 * Write CONFIG_RX_THRESH outside raw irq_lock while rx_irq is disabled
	 * (KUnit static stubs take a regular spinlock inside dockchannel_writel).
	 */
	dockchannel_writel(threshold, dockchannel->config_base + CONFIG_RX_THRESH);

	raw_spin_lock_irqsave(&dockchannel->irq_lock, flags);
	if (!in_rx_thread)
		dockchannel->rx_rearm_waiters--;
	if (dockchannel->rx_disarm_waiters ||
	    (in_rx_thread && dockchannel->rx_rearm_waiters)) {
		raw_spin_unlock_irqrestore(&dockchannel->irq_lock, flags);
		return 0;
	}
	dockchannel->data_available = callback;
	dockchannel->cookie = cookie;
	WRITE_ONCE(dockchannel->rx_thresh, threshold);
	dockchannel->rx_spurious = 0;
	WRITE_ONCE(dockchannel->rx_restore_pending, false);
	WRITE_ONCE(dockchannel->awaiting, true);
	if (!dockchannel->rx_irq_enabled) {
		dockchannel->rx_irq_enabled = true;
		enable_irq(dockchannel->rx_irq);
	}
	raw_spin_unlock_irqrestore(&dockchannel->irq_lock, flags);

	return threshold;
}
EXPORT_SYMBOL(dockchannel_await);

static void dockchannel_detach_common(void *data)
{
	struct dockchannel *dockchannel = data;
	struct dockchannel_common *dcc = dockchannel->common;
	unsigned long flags;

	if (!dcc)
		return;

	raw_spin_lock_irqsave(&dcc->lock, flags);
	list_del_init(&dockchannel->node);
	dockchannel->common = NULL;
	raw_spin_unlock_irqrestore(&dcc->lock, flags);
}

struct dockchannel *dockchannel_init(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct dockchannel *dockchannel;
	struct irq_data *irq_data;
	int ret;

	dockchannel = devm_kzalloc(dev, sizeof(*dockchannel), GFP_KERNEL);
	if (!dockchannel)
		return ERR_PTR(-ENOMEM);

	dockchannel->dev = dev;
	INIT_LIST_HEAD(&dockchannel->node);
	dockchannel->config_base = devm_platform_ioremap_resource_byname(pdev, "config");
	if (IS_ERR(dockchannel->config_base))
		return (__force void *)dockchannel->config_base;

	dockchannel->data_base = devm_platform_ioremap_resource_byname(pdev, "data");
	if (IS_ERR(dockchannel->data_base))
		return (__force void *)dockchannel->data_base;

	ret = of_property_read_u32(dev->of_node, "apple,fifo-size", &dockchannel->fifo_size);
	if (ret)
		return ERR_PTR(dev_err_probe(dev, ret, "Missing apple,fifo-size property"));

	raw_spin_lock_init(&dockchannel->irq_lock);
	init_completion(&dockchannel->tx_comp);
	init_completion(&dockchannel->rx_comp);

	dockchannel->tx_irq = platform_get_irq_byname(pdev, "tx");
	if (dockchannel->tx_irq < 0) {
		return ERR_PTR(dev_err_probe(dev, dockchannel->tx_irq,
				     "Failed to get TX IRQ"));
	}

	dockchannel->rx_irq = platform_get_irq_byname(pdev, "rx");
	if (dockchannel->rx_irq < 0) {
		return ERR_PTR(dev_err_probe(dev, dockchannel->rx_irq,
				     "Failed to get RX IRQ"));
	}

	irq_data = irq_get_irq_data(dockchannel->rx_irq);
	if (irq_data && irq_data->chip == &dockchannel_irqchip) {
		struct dockchannel_common *dcc = irq_data_get_irq_chip_data(irq_data);

		if (dcc) {
			unsigned long flags;

			raw_spin_lock_irqsave(&dcc->lock, flags);
			dockchannel->common = dcc;
			list_add_tail(&dockchannel->node, &dcc->channels);
			raw_spin_unlock_irqrestore(&dcc->lock, flags);

			ret = devm_add_action_or_reset(dev, dockchannel_detach_common,
						       dockchannel);
			if (ret)
				return ERR_PTR(ret);
		}
	}

	ret = devm_request_irq(dev, dockchannel->tx_irq, dockchannel_tx_irq, IRQF_NO_AUTOEN,
			       "apple-dockchannel-tx", dockchannel);
	if (ret)
		return ERR_PTR(dev_err_probe(dev, ret, "Failed to request TX IRQ"));

	/*
	 * Received data keeps being handled through system sleep, so that the
	 * client can tell input that should wake the system from other traffic.
	 */
	ret = devm_request_threaded_irq(dev, dockchannel->rx_irq, dockchannel_rx_irq,
					dockchannel_rx_irq_thread,
					IRQF_NO_AUTOEN | IRQF_NO_SUSPEND,
					"apple-dockchannel-rx", dockchannel);
	if (ret)
		return ERR_PTR(dev_err_probe(dev, ret, "Failed to request RX IRQ"));

	return dockchannel;
}
EXPORT_SYMBOL(dockchannel_init);

/**
 * dockchannel_init_wakeup() - Make the FIFO's device a wakeup source
 * @dockchannel: FIFO returned by dockchannel_init()
 *
 * Make the FIFO's device a wakeup source, enabled by default. The receive
 * interrupt is not a wake interrupt: it stays enabled through system sleep
 * and the client keeps receiving data, so that any traffic does not end a
 * suspend-to-idle. The client decides which data wakes the system and
 * reports it with pm_wakeup_hard_event() on the FIFO's device, which does
 * nothing while wakeup is disabled for the device.
 *
 * Return: 0 on success, or a negative error code.
 */
int dockchannel_init_wakeup(struct dockchannel *dockchannel)
{
	return devm_device_init_wakeup(dockchannel->dev);
}
EXPORT_SYMBOL(dockchannel_init_wakeup);


/* Dockchannel IRQchip */

static void dockchannel_irq(struct irq_desc *desc)
{
	unsigned int irq = irq_desc_get_irq(desc);
	struct irq_chip *chip = irq_desc_get_chip(desc);
	struct dockchannel_common *dcc = irq_get_handler_data(irq);
	unsigned long flags = readl_relaxed(dcc->irq_base + IRQ_FLAG);
	int bit;

	chained_irq_enter(chip, desc);

	for_each_set_bit(bit, &flags, DOCKCHANNEL_MAX_IRQ)
		generic_handle_domain_irq(dcc->domain, bit);

	chained_irq_exit(chip, desc);
}

static void dockchannel_irq_ack(struct irq_data *data)
{
	struct dockchannel_common *dcc = irq_data_get_irq_chip_data(data);
	unsigned int hwirq = data->hwirq;

	writel_relaxed(BIT(hwirq), dcc->irq_base + IRQ_FLAG);
}

static void dockchannel_irq_mask(struct irq_data *data)
{
	struct dockchannel_common *dcc = irq_data_get_irq_chip_data(data);
	unsigned int hwirq = data->hwirq;
	unsigned long flags;
	u32 val;

	raw_spin_lock_irqsave(&dcc->lock, flags);
	val = readl_relaxed(dcc->irq_base + IRQ_MASK);
	writel_relaxed(val & ~BIT(hwirq), dcc->irq_base + IRQ_MASK);
	raw_spin_unlock_irqrestore(&dcc->lock, flags);
}

static void dockchannel_irq_unmask(struct irq_data *data)
{
	struct dockchannel_common *dcc = irq_data_get_irq_chip_data(data);
	unsigned int hwirq = data->hwirq;
	unsigned long flags;
	u32 val;

	raw_spin_lock_irqsave(&dcc->lock, flags);
	val = readl_relaxed(dcc->irq_base + IRQ_MASK);
	writel_relaxed(val | BIT(hwirq), dcc->irq_base + IRQ_MASK);
	raw_spin_unlock_irqrestore(&dcc->lock, flags);
}

/*
 * The controller hangs off a single chained AIC interrupt, which the IRQ core
 * never disables for system sleep and which keeps being delivered in
 * suspend-to-idle. A FIFO interrupt left unmasked can therefore end a
 * suspend-to-idle without configuring anything, here or in the AIC.
 */
static const struct irq_chip dockchannel_irqchip = {
	.name = "dockchannel-irqc",
	.irq_ack = dockchannel_irq_ack,
	.irq_mask = dockchannel_irq_mask,
	.irq_unmask = dockchannel_irq_unmask,
	.flags = IRQCHIP_SKIP_SET_WAKE,
};

static int dockchannel_irq_domain_map(struct irq_domain *d, unsigned int virq,
				      irq_hw_number_t hw)
{
	irq_set_chip_data(virq, d->host_data);
	irq_set_chip_and_handler(virq, &dockchannel_irqchip, handle_level_irq);

	return 0;
}

static const struct irq_domain_ops dockchannel_irq_domain_ops = {
	.xlate	= irq_domain_xlate_twocell,
	.map	= dockchannel_irq_domain_map,
};

static void dockchannel_teardown(struct device *dev,
				 struct dockchannel_common *dcc)
{
	int hwirq;

	of_platform_depopulate(dev);

	irq_set_chained_handler_and_data(dcc->irq, NULL, NULL);

	for (hwirq = 0; hwirq < DOCKCHANNEL_MAX_IRQ; hwirq++)
		irq_dispose_mapping(irq_find_mapping(dcc->domain, hwirq));

	irq_domain_remove(dcc->domain);

	writel_relaxed(0, dcc->irq_base + IRQ_MASK);
	writel_relaxed(~0, dcc->irq_base + IRQ_FLAG);
}

/*
 * After a resume from disk the interrupt mask register holds what the boot
 * kernel left in it (nothing, if it never loaded this driver), while the
 * restored interrupt descriptors still describe the image's state. Write the
 * image's state back before the channel clients restore; an unmasked receive
 * interrupt that the hardware has masked would never fire.
 */
static int dockchannel_restore_noirq(struct device *dev)
{
	struct dockchannel_common *dcc = dev_get_drvdata(dev);
	struct dockchannel *dc;
	unsigned long flags;
	u32 mask = 0;
	int hwirq;

	for (hwirq = 0; hwirq < DOCKCHANNEL_MAX_IRQ; hwirq++) {
		unsigned int virq = irq_find_mapping(dcc->domain, hwirq);

		if (virq && !irqd_irq_masked(irq_get_irq_data(virq)))
			mask |= BIT(hwirq);
	}

	raw_spin_lock_irqsave(&dcc->lock, flags);
	list_for_each_entry(dc, &dcc->channels, node) {
		WRITE_ONCE(dc->rx_spurious, 0);
		/* Order rx_spurious reset before arming the restore window. */
		smp_store_release(&dc->rx_restore_pending, true);
	}
	writel(mask, dcc->irq_base + IRQ_MASK);
	raw_spin_unlock_irqrestore(&dcc->lock, flags);
	return 0;
}

static const struct dev_pm_ops dockchannel_pm_ops = {
	.restore_noirq = pm_sleep_ptr(dockchannel_restore_noirq),
};

static int dockchannel_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct dockchannel_common *dcc;
	int ret;

	dcc = devm_kzalloc(dev, sizeof(*dcc), GFP_KERNEL);
	if (!dcc)
		return -ENOMEM;

	dcc->dev = dev;
	raw_spin_lock_init(&dcc->lock);
	INIT_LIST_HEAD(&dcc->channels);
	platform_set_drvdata(pdev, dcc);

	dcc->irq_base = devm_platform_ioremap_resource_byname(pdev, "irq");
	if (IS_ERR(dcc->irq_base))
		return PTR_ERR(dcc->irq_base);

	dcc->irq = platform_get_irq(pdev, 0);
	if (dcc->irq < 0)
		return dev_err_probe(dev, dcc->irq, "Failed to get IRQ");

	writel_relaxed(0, dcc->irq_base + IRQ_MASK);
	writel_relaxed(~0, dcc->irq_base + IRQ_FLAG);

	dcc->domain = irq_domain_create_linear(dev_fwnode(dev), DOCKCHANNEL_MAX_IRQ,
					       &dockchannel_irq_domain_ops, dcc);
	if (!dcc->domain)
		return -ENOMEM;

	irq_set_handler_data(dcc->irq, dcc);
	irq_set_chained_handler(dcc->irq, dockchannel_irq);

	ret = devm_of_platform_populate(dev);
	if (ret) {
		dockchannel_teardown(dev, dcc);
		return ret;
	}

	device_enable_async_suspend(dev);
	return 0;
}

static void dockchannel_remove(struct platform_device *pdev)
{
	struct dockchannel_common *dcc = platform_get_drvdata(pdev);

	dockchannel_teardown(&pdev->dev, dcc);
}

static const struct of_device_id dockchannel_of_match[] = {
	{ .compatible = "apple,dockchannel" },
	{},
};
MODULE_DEVICE_TABLE(of, dockchannel_of_match);

static struct platform_driver dockchannel_driver = {
	.driver = {
		.name = "dockchannel",
		.of_match_table = dockchannel_of_match,
		.pm = pm_sleep_ptr(&dockchannel_pm_ops),
	},
	.probe = dockchannel_probe,
	.remove = dockchannel_remove,
};
module_platform_driver(dockchannel_driver);

MODULE_AUTHOR("Hector Martin <marcan@marcan.st>");
MODULE_LICENSE("Dual MIT/GPL");
MODULE_DESCRIPTION("Apple DockChannel driver");

#if IS_ENABLED(CONFIG_APPLE_DOCKCHANNEL_KUNIT_TEST)
#include "dockchannel-test.c"
#endif
