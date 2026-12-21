// SPDX-License-Identifier: GPL-2.0
/*
 * Apple SoC SPMI device driver
 *
 * Copyright The Asahi Linux Contributors
 *
 * Inspired by:
 *		OpenBSD support Copyright (c) 2021 Mark Kettenis <kettenis@openbsd.org>
 *		Correllium support Copyright (C) 2021 Corellium LLC
 *		hisi-spmi-controller.c
 *		spmi-pmic-arb.c Copyright (c) 2021, The Linux Foundation.
 */

#include <linux/bitfield.h>
#include <linux/bitmap.h>
#include <linux/bits.h>
#include <linux/cleanup.h>
#include <linux/completion.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/irq.h>
#include <linux/irqchip/chained_irq.h>
#include <linux/irqdomain.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/rcupdate.h>
#include <linux/soc/apple/spmi-fifo.h>
#include <linux/spinlock.h>
#include <linux/spmi.h>
#include <linux/suspend.h>
#if IS_ENABLED(CONFIG_SPMI_APPLE_KUNIT_TEST) && IS_REACHABLE(CONFIG_KUNIT)
#include <kunit/static_stub.h>
#endif

#include "spmi-apple-irq.h"

/* SPMI Controller Registers */
#define SPMI_STATUS_REG 0
#define SPMI_CMD_REG 0x4
#define SPMI_RSP_REG 0x8
#define SPMI_ACT_REG 0xa4

/*
 * Peripheral interrupts come first. The RX FIFO notification sits right
 * after them, followed by the controller's own fault interrupts, so the
 * notification index is the number of peripheral interrupts.
 */
#define SPMI_MAX_PERIPHERAL_IRQS 256

/* SPMI_RSP_REG reply word */
#define SPMI_REPLY_FRAME_PARITY_STATUS GENMASK(31, 16)
#define SPMI_REPLY_ACK BIT(15)
#define SPMI_REPLY_SLAVE_ID GENMASK(14, 8)
#define SPMI_REPLY_CMD GENMASK(7, 0)

#define SPMI_ACT_FIFO_FLUSH BIT(0)
#define SPMI_RX_FIFO_EMPTY BIT(24)

/*
 * Generation 4 queues fault records in its second register window, a FIFO laid out as the
 * reply FIFO. macOS acks the controller's fault interrupt (source 263, after the 256
 * peripheral sources; ack words from 0x600) and empties the queue when the controller starts.
 */
#define SPMI_FAULT_QUEUE_MAX 64
/* More than the reply FIFO holds: the bound of a recovery's read-out. */
#define SPMI_GEN4_REPLY_DRAIN_MAX 64

#define REG_POLL_INTERVAL_US 10000
#define REG_POLL_TIMEOUT_US (REG_POLL_INTERVAL_US * 5)

struct apple_spmi_hw {
	u32 status;
	u32 command;
	u32 reply;
	u32 rx_empty;
	bool legacy_irqs;
	u32 num_irqs;
	u32 irq_mask;
	u32 irq_ack;
};

static const struct apple_spmi_hw apple_spmi_gen1 = {
	.status = SPMI_STATUS_REG,
	.command = SPMI_CMD_REG,
	.reply = SPMI_RSP_REG,
	.rx_empty = SPMI_RX_FIFO_EMPTY,
	.legacy_irqs = true,
	.num_irqs = 256,
	.irq_mask = APPLE_SPMI_GEN1_IRQ_MASK,
	.irq_ack = APPLE_SPMI_GEN1_IRQ_ACK,
};

/* M1 Pro, Max and Ultra: 192 peripheral interrupts, notification at 192 */
static const struct apple_spmi_hw apple_spmi_t6000 = {
	.status = SPMI_STATUS_REG,
	.command = SPMI_CMD_REG,
	.reply = SPMI_RSP_REG,
	.rx_empty = SPMI_RX_FIFO_EMPTY,
	.legacy_irqs = true,
	.num_irqs = 192,
	.irq_mask = APPLE_SPMI_GEN1_IRQ_MASK,
	.irq_ack = APPLE_SPMI_GEN1_IRQ_ACK,
};

static const struct apple_spmi_hw apple_spmi_gen4 = {
	.status = 0x200,
	.command = 0x210,
	.reply = 0x220,
	.rx_empty = BIT(30),
	.num_irqs = 256,
	.irq_mask = APPLE_SPMI_GEN4_IRQ_MASK,
	.irq_ack = APPLE_SPMI_GEN4_IRQ_ACK,
};

struct apple_spmi {
	void __iomem *regs;
	void __iomem *faults;
	unsigned int nfaults;
	struct device *dev;
	const struct apple_spmi_hw *hw;
	u32 num_irqs;
	struct mutex fifo_lock;
	struct completion fifo_rx;
	struct irq_domain *irqd;
	raw_spinlock_t irq_mask_lock;
	raw_spinlock_t fault_lock;
	DECLARE_BITMAP(irq_mask_cache, SPMI_MAX_PERIPHERAL_IRQS);
	/* The sources a driver uses, enabled or not. */
	DECLARE_BITMAP(irq_used, SPMI_MAX_PERIPHERAL_IRQS);
	int irq;
	bool keep_pending;
	bool notify_irq;
	bool notify_parked;
	bool prev_fail;
	unsigned int held_spurious;
};

static void apple_spmi_irq_ack_raw(struct apple_spmi *spmi, u32 irq)
{
	u32 __iomem *reg = spmi->regs + spmi->hw->irq_ack + (irq / 32) * 4;

	writel(BIT(irq % 32), reg);
}

static void apple_spmi_irq_mask_raw(struct apple_spmi *spmi, u32 irq)
{
	u32 __iomem *reg = spmi->regs + spmi->hw->irq_mask + (irq / 32) * 4;

	writel(readl(reg) & ~BIT(irq % 32), reg);
}

static void apple_spmi_irq_unmask_raw(struct apple_spmi *spmi, u32 irq)
{
	u32 __iomem *reg = spmi->regs + spmi->hw->irq_mask + (irq / 32) * 4;

	writel(readl(reg) | BIT(irq % 32), reg);
}

static void apple_spmi_irq_ack(struct irq_data *d)
{
	struct apple_spmi *spmi = irq_data_get_irq_chip_data(d);

	apple_spmi_irq_ack_raw(spmi, d->hwirq);
}

static void apple_spmi_irq_mask(struct irq_data *d)
{
	struct apple_spmi *spmi = irq_data_get_irq_chip_data(d);
	unsigned long flags;

	raw_spin_lock_irqsave(&spmi->irq_mask_lock, flags);
	apple_spmi_irq_mask_raw(spmi, d->hwirq);
	clear_bit(d->hwirq, spmi->irq_mask_cache);
	raw_spin_unlock_irqrestore(&spmi->irq_mask_lock, flags);
}

static void apple_spmi_irq_unmask(struct irq_data *d)
{
	struct apple_spmi *spmi = irq_data_get_irq_chip_data(d);
	unsigned long flags;

	raw_spin_lock_irqsave(&spmi->irq_mask_lock, flags);
	set_bit(d->hwirq, spmi->irq_mask_cache);
	apple_spmi_irq_unmask_raw(spmi, d->hwirq);
	raw_spin_unlock_irqrestore(&spmi->irq_mask_lock, flags);
}

static inline u32 apple_spmi_pack_cmd(u8 opc, u8 sid, u16 param)
{
	return opc | sid << 8 | (u32)param << 16 | (1 << 15);
}

static u32 apple_spmi_fault_readl(void __iomem *reg)
{
#if IS_ENABLED(CONFIG_SPMI_APPLE_KUNIT_TEST) && IS_REACHABLE(CONFIG_KUNIT)
	KUNIT_STATIC_STUB_REDIRECT(apple_spmi_fault_readl, reg);
#endif
	return readl(reg);
}

/* Ack the fault interrupt, then pop and log every queued fault record */
static void apple_spmi_drain_faults(struct device *dev, struct apple_spmi *spmi)
{
	void __iomem *ack = spmi->regs + APPLE_SPMI_GEN4_IRQ_ACK + (APPLE_SPMI_GEN4_FAULT_IRQ / 32) * 4;
	u32 bit = BIT(APPLE_SPMI_GEN4_FAULT_IRQ % 32);
	u32 faults[SPMI_FAULT_QUEUE_MAX];
	unsigned int count = 0, first_seq;
	unsigned long flags;
	unsigned int i;

	if (!spmi->faults)
		return;

	raw_spin_lock_irqsave(&spmi->fault_lock, flags);
	if (readl(ack) & bit)
		writel(bit, ack);
	first_seq = spmi->nfaults;
	for (i = 0; i < SPMI_FAULT_QUEUE_MAX; i++) {
		if (apple_spmi_fault_readl(spmi->faults + spmi->hw->status) & spmi->hw->rx_empty)
			break;
		faults[count++] = apple_spmi_fault_readl(spmi->faults + spmi->hw->reply);
		spmi->nfaults++;
	}
	raw_spin_unlock_irqrestore(&spmi->fault_lock, flags);

	for (i = 0; i < count; i++)
		dev_warn_ratelimited(dev, "fault %#010x (%u so far)\n",
				     faults[i], first_seq + i + 1);
}

/* Wait for Rx FIFO to have something */
static int apple_spmi_wait_rx_not_empty(struct spmi_controller *ctrl)
{
	struct apple_spmi *spmi = spmi_controller_get_drvdata(ctrl);
	int ret;
	u32 status;

	if (spmi->notify_irq) {
		ret = wait_for_completion_timeout(&spmi->fifo_rx,
			usecs_to_jiffies(REG_POLL_TIMEOUT_US));
		if (!ret)
			ret = -ETIMEDOUT;
		else if (readl(spmi->regs + spmi->hw->status) & spmi->hw->rx_empty)
			ret = -EIO;
		else
			ret = 0;
	} else {
		ret = readl_poll_timeout(spmi->regs + spmi->hw->status, status,
					 !(status & spmi->hw->rx_empty), 10,
					 REG_POLL_TIMEOUT_US);
	}

	if (ret) {
		spmi->prev_fail = true;
		dev_err(&ctrl->dev,
			"failed to wait for RX FIFO not empty\n");
		return ret;
	}

	return 0;
}

/*
 * Generation 4 after a failed exchange. Its FIFO flush is not known, so the reply that came
 * late, or the stray one that was read in a reply's place, is read out instead: the bus gets a
 * command's whole timeout to finish, then the reply FIFO is read until it is empty. Nothing of
 * an old exchange can then answer a new command. A FIFO that does not empty keeps the failure.
 * This is the controller's own reply FIFO, so it applies to every generation 4 controller
 * (apple,t8142-spmi: T8142 and T6050), on every board.
 */
static int apple_spmi_gen4_recover(struct spmi_controller *ctrl, struct apple_spmi *spmi)
{
	unsigned int i;

	usleep_range(REG_POLL_TIMEOUT_US, 2 * REG_POLL_TIMEOUT_US);
	for (i = 0; i < SPMI_GEN4_REPLY_DRAIN_MAX; i++) {
		if (readl(spmi->regs + spmi->hw->status) & spmi->hw->rx_empty) {
			dev_warn(&ctrl->dev,
				 "recovered from a failed exchange, %u stale words dropped\n", i);
			return 0;
		}
		readl(spmi->regs + spmi->hw->reply);
	}
	dev_err_ratelimited(&ctrl->dev, "reply FIFO does not empty\n");
	return -EIO;
}

static int __spmi_raw_cmd(struct spmi_controller *ctrl, u8 opc, u8 sid, u16 param,
			  const u8 *buf_wr, size_t len_wr, u8 *buf_rd, size_t len_rd)
{
	struct apple_spmi *spmi = spmi_controller_get_drvdata(ctrl);
	u32 spmi_cmd = apple_spmi_pack_cmd(opc, sid, param);
	u32 reply, rsp;
	size_t i = 0, j;
	int ret;

	if (len_wr > 16 || len_rd > 16)
		return -EINVAL;

	if (spmi->prev_fail) {
		/* Do not consume a late reply as the reply to a new command. */
		if (!spmi->hw->legacy_irqs) {
			ret = apple_spmi_gen4_recover(ctrl, spmi);
			if (ret)
				return ret;
		} else {
			writel(SPMI_ACT_FIFO_FLUSH, spmi->regs + SPMI_ACT_REG);
			apple_spmi_irq_ack_raw(spmi, spmi->num_irqs);
		}
		spmi->prev_fail = false;
	}
	reinit_completion(&spmi->fifo_rx);

	writel(spmi_cmd, spmi->regs + spmi->hw->command);

	while (i < len_wr) {
		j = min_t(size_t, sizeof(spmi_cmd), len_wr - i);
		spmi_cmd = 0;
		memcpy(&spmi_cmd, buf_wr + i, j);
		writel(spmi_cmd, spmi->regs + spmi->hw->command);
		i += j;
	}

	ret = apple_spmi_wait_rx_not_empty(ctrl);
	if (ret)
		return ret;

	reply = readl(spmi->regs + spmi->hw->reply);
	if (FIELD_GET(SPMI_REPLY_CMD, reply) != opc ||
	    FIELD_GET(SPMI_REPLY_SLAVE_ID, reply) != sid) {
		spmi->prev_fail = true;
		dev_err(&ctrl->dev, "unexpected SPMI response 0x%x\n", reply);
		return -EIO;
	}

	/* Read SPMI data reply */
	i = 0;
	while (i < len_rd) {
		if (readl(spmi->regs + spmi->hw->status) & spmi->hw->rx_empty) {
			spmi->prev_fail = true;
			dev_err_ratelimited(&ctrl->dev,
					    "FIFO lacks reply data, controller stuck?\n");
			return -EIO;
		}
		rsp = readl(spmi->regs + spmi->hw->reply);
		j = min_t(size_t, sizeof(spmi_cmd), len_rd - i);
		memcpy(buf_rd + i, &rsp, j);
		i += j;
	}

	if (!(readl(spmi->regs + spmi->hw->status) & spmi->hw->rx_empty)) {
		dev_warn(&ctrl->dev, "FIFO has extra data\n");
		spmi->prev_fail = true;
	}

	if (!len_rd && !FIELD_GET(SPMI_REPLY_ACK, reply)) {
		dev_err(&ctrl->dev, "command not acknowledged\n");
		return -EIO;
	}
	if (len_rd &&
	    (~FIELD_GET(SPMI_REPLY_FRAME_PARITY_STATUS, reply) & GENMASK(len_rd - 1, 0))) {
		dev_err(&ctrl->dev, "some frames failed parity check\n");
		return -EIO;
	}
	return 0;
}

/* Logs the fault queue's records after a failed command */
static int spmi_raw_cmd(struct spmi_controller *ctrl, u8 opc, u8 sid, u16 param,
			const u8 *buf_wr, size_t len_wr, u8 *buf_rd, size_t len_rd)
{
	struct apple_spmi *spmi = spmi_controller_get_drvdata(ctrl);
	int ret;

	guard(mutex)(&spmi->fifo_lock);
	ret = __spmi_raw_cmd(ctrl, opc, sid, param, buf_wr, len_wr, buf_rd, len_rd);
	if (ret)
		apple_spmi_drain_faults(&ctrl->dev, spmi);
	return ret;
}

/* Send a raw command with 1..16 input data frames */
static int spmi_raw_cmd_input(struct spmi_controller *ctrl, u8 opc, u8 sid,
			 u16 param, u8 *buf, size_t len)
{
	return spmi_raw_cmd(ctrl, opc, sid, param, NULL, 0, buf, len);
}

/* Send a raw command with (optional) body and an input ACK */
static int spmi_raw_cmd_ack(struct spmi_controller *ctrl, u8 opc, u8 sid,
			  u16 param, const u8 *buf, size_t len)
{
	return spmi_raw_cmd(ctrl, opc, sid, param, buf, len, NULL, 0);
}

static int spmi_read_cmd(struct spmi_controller *ctrl, u8 opc, u8 sid,
			 u16 saddr, u8 *buf, size_t len)
{
	if (!buf)
		return -EINVAL;

	switch (opc) {
	case SPMI_CMD_EXT_READ:
		if (!len || len > 16 || saddr > 0xff)
			return -EINVAL;
		return spmi_raw_cmd_input(ctrl, opc | (len - 1), sid, saddr, buf, len);
	case SPMI_CMD_EXT_READL:
		if (!len || len > 8)
			return -EINVAL;
		return spmi_raw_cmd_input(ctrl, opc | (len - 1), sid, saddr, buf, len);
	case SPMI_CMD_READ:
		if (len != 1 || saddr > 0x1f)
			return -EINVAL;
		return spmi_raw_cmd_input(ctrl, opc | saddr, sid, saddr, buf, len);
	}
	return -EINVAL;
}

static int spmi_write_cmd(struct spmi_controller *ctrl, u8 opc, u8 sid,
			  u16 saddr, const u8 *buf, size_t len)
{
	if (!buf)
		return -EINVAL;

	switch (opc) {
	case SPMI_CMD_WRITE:
		if (len != 1 || saddr > 0x1f)
			return -EINVAL;
		return spmi_raw_cmd_ack(ctrl, opc | saddr, sid, buf[0] << 8 | saddr, NULL, 0);
	case SPMI_CMD_ZERO_WRITE:
		if (len != 1 || saddr || buf[0] > 0x7f)
			return -EINVAL;
		return spmi_raw_cmd_ack(ctrl, opc | buf[0], sid, buf[0] << 8 | saddr, NULL, 0);
	case SPMI_CMD_EXT_WRITE:
		if (!len || len > 16 || saddr > 0xff)
			return -EINVAL;
		return spmi_raw_cmd_ack(ctrl, opc | (len - 1), sid, saddr, buf, len);
	case SPMI_CMD_EXT_WRITEL:
		if (!len || len > 8)
			return -EINVAL;
		return spmi_raw_cmd_ack(ctrl, opc | (len - 1), sid, saddr, buf, len);
	}
	return -EINVAL;
}

static int spmi_cmd(struct spmi_controller *ctrl, u8 opc, u8 sid)
{
	switch (opc) {
	case SPMI_CMD_RESET:
	case SPMI_CMD_SLEEP:
	case SPMI_CMD_SHUTDOWN:
	case SPMI_CMD_WAKEUP:
		return spmi_raw_cmd_ack(ctrl, opc, sid, 0, NULL, 0);
	}
	return -EINVAL;
}

static int apple_spmi_irq_set_type(struct irq_data *d, unsigned int type)
{
	/* all interrupts have MSI semantics */
	return type == IRQ_TYPE_EDGE_RISING ? 0 : -EINVAL;
}

static struct irq_chip apple_spmi_irq_chip = {
	.name = "apple_spmi",
	.irq_mask = apple_spmi_irq_mask,
	.irq_unmask = apple_spmi_irq_unmask,
	.irq_ack = apple_spmi_irq_ack,
	.irq_set_type = apple_spmi_irq_set_type,
	/*
	 * The controller sits in an always-on block and its parent interrupt is
	 * chained, so it stays live through suspend: a wake-armed peripheral
	 * interrupt needs nothing more from the chip to wake the system.
	 */
	.flags = IRQCHIP_ONESHOT_SAFE | IRQCHIP_SKIP_SET_WAKE,
};

static int apple_spmi_irq_domain_map(struct irq_domain *irqd,
					unsigned int irq, irq_hw_number_t hw)
{
	struct apple_spmi *spmi = irqd->host_data;

	irq_domain_set_info(irqd, irq, hw, &apple_spmi_irq_chip, irqd->host_data,
				handle_edge_irq, NULL, NULL);
	set_bit(hw, spmi->irq_used);
	return 0;
}

static int apple_spmi_irq_domain_translate(struct irq_domain *irqd,
					struct irq_fwspec *fwspec,
					unsigned long *hwirq,
					unsigned int *type)
{
	struct apple_spmi *spmi = irqd->host_data;
	u32 *args = fwspec->param;

	if (fwspec->param_count != 2)
		return -EINVAL;

	if (args[0] >= spmi->num_irqs)
		return -EINVAL;
	*hwirq = args[0];
	*type = args[1] & IRQ_TYPE_SENSE_MASK;
	return 0;
}

static int apple_spmi_irq_domain_alloc(struct irq_domain *irqd, unsigned int virq,
				unsigned int nr_irqs, void *arg)
{
	unsigned int type = IRQ_TYPE_NONE;
	struct irq_fwspec *fwspec = arg;
	struct apple_spmi *spmi = irqd->host_data;
	irq_hw_number_t hwirq;
	int i, ret;

	ret = apple_spmi_irq_domain_translate(irqd, fwspec, &hwirq, &type);
	if (ret)
		return ret;

	if (hwirq + nr_irqs > spmi->num_irqs)
		return -EINVAL;

	for (i = 0; i < nr_irqs; i++) {
		ret = apple_spmi_irq_domain_map(irqd, virq + i, hwirq + i);
		if (ret)
			return ret;
	}

	return 0;
}

static void apple_spmi_irq_domain_free(struct irq_domain *irqd, unsigned int virq,
				unsigned int nr_irqs)
{
	int i;

	for (i = 0; i < nr_irqs; i++) {
		struct irq_data *d = irq_domain_get_irq_data(irqd, virq + i);
		struct apple_spmi *spmi = irqd->host_data;

		clear_bit(d->hwirq, spmi->irq_used);
		irq_set_handler(virq + i, NULL);
		irq_domain_reset_irq_data(d);
	}
}

static const struct irq_domain_ops apple_spmi_irq_domain_ops = {
	.translate	= apple_spmi_irq_domain_translate,
	.alloc		= apple_spmi_irq_domain_alloc,
	.free		= apple_spmi_irq_domain_free,
};

static void apple_spmi_irq_handler(struct irq_desc *desc)
{
	struct apple_spmi *spmi = irq_desc_get_handler_data(desc);
	struct irq_chip *chip = irq_desc_get_chip(desc);
	u32 notify = spmi->num_irqs;
	bool handled = false, held = false, raw_pending = false;
	unsigned long val, offset, bit;

	chained_irq_enter(chip, desc);
	val = readl(spmi->regs + spmi->hw->irq_ack + (notify / 32) * 4);
	/*
	 * On gen4 the controller's own fault source shares this last ack word
	 * (0x620, bit 7). Its queued records must be read before the source is
	 * acked, or drain_faults() never sees them.
	 */
	if (!spmi->hw->legacy_irqs && spmi->faults &&
	    (val & BIT(APPLE_SPMI_GEN4_FAULT_IRQ % 32))) {
		apple_spmi_drain_faults(spmi->dev, spmi);
		val &= ~BIT(APPLE_SPMI_GEN4_FAULT_IRQ % 32);
		handled = true;
	}
	raw_pending |= !!val;
	if (val & BIT(notify % 32)) {
		apple_spmi_irq_ack_raw(spmi, notify);
		complete(&spmi->fifo_rx);
		handled = true;
	}
	/* Other queues' responses, such as the sleep's own commands at the debug link's cut. */
	val &= ~BIT(notify % 32);
	if (val && spmi->keep_pending) {
		u32 enabled = readl(spmi->regs + spmi->hw->irq_mask + (notify / 32) * 4);

		/* The sleep driver can enable controller sources outside this driver. */
		held |= !!(val & ~enabled);
		val &= enabled;
	}
	if (val) {
		writel(val, spmi->regs + spmi->hw->irq_ack + (notify / 32) * 4);
		handled = true;
	}

	for (offset = 0; offset < notify / 8; offset += sizeof(val)) {
		unsigned long stray;

		val = readq(spmi->regs + spmi->hw->irq_ack + offset);
		raw_pending |= !!val;
		/*
		 * After a real sleep, sources no driver uses come up pending (on the Neo the
		 * USB-PD controllers' even lines, latched by the debug link's cut), and the
		 * interrupt fires for them with nothing of ours to run. Clear them, as probe does.
		 * A used source that is masked, as all are until the resume enables them, stays
		 * pending for its unmask: it isn't a bad interrupt either.
		 */
		stray = val & ~spmi->irq_used[offset / sizeof(val)];
		if (stray && spmi->keep_pending) {
			void __iomem *mask = spmi->regs + spmi->hw->irq_mask + offset;
			u64 enabled = readl(mask);

			enabled |= (u64)readl(mask + 4) << 32;
			held |= !!(stray & ~enabled);
			stray &= enabled;
		}
		if (stray) {
			writel(lower_32_bits(stray), spmi->regs + spmi->hw->irq_ack + offset);
			writel(upper_32_bits(stray), spmi->regs + spmi->hw->irq_ack + offset + 4);
			handled = true;
		}
		if (val & spmi->irq_used[offset / sizeof(val)] &
		    ~spmi->irq_mask_cache[offset / sizeof(val)])
			held = true;
		/**
		 * because of other masters in the bus, we're going to get a multitude of
		 * interrupts we're not interested in. irq_resolve_mapping isn't very
		 * optimized for the nonexistent path, so instead we mask with (a locally
		 * cached version of) the IRQ mask
		 */
		val &= spmi->irq_mask_cache[offset / sizeof(val)];
		for_each_set_bit(bit, &val, 64) {
			generic_handle_domain_irq(spmi->irqd, offset * 8 + bit);
			handled = true;
		}
	}
	/*
	 * Native dispatch completes normally when every sampled bank is empty.
	 * Keep the diagnostic for unclassified nonempty samples, including a
	 * mask transition; an empty parent needs no invented controller ACK.
	 */
	if (handled) {
		spmi->held_spurious = 0;
	} else if (held && spmi->keep_pending) {
		/*
		 * Masked pending bits should not re-assert the parent IRQ; if they
		 * ever do, bound retries and ack stuck unowned masked bits without
		 * dropping driver-requested interrupts or the RX notify vector.
		 */
		if (++spmi->held_spurious >= 8) {
			u32 used_words[SPMI_MAX_PERIPHERAL_IRQS / 32];

			dev_warn_once(spmi->dev,
				      "stuck masked pending SPMI interrupt; acknowledging unowned bits\n");
			bitmap_to_arr32(used_words, spmi->irq_used, notify);
			for (offset = 0; offset <= (notify / 32) * 4; offset += 4) {
				u32 pend = readl(spmi->regs + spmi->hw->irq_ack + offset);
				u32 mask = readl(spmi->regs + spmi->hw->irq_mask + offset);
				u32 owned = (offset < (notify / 32) * 4) ?
					    used_words[offset / 4] : BIT(notify % 32);
				u32 stuck = pend & ~mask & ~owned;

				if (stuck)
					writel(stuck, spmi->regs + spmi->hw->irq_ack + offset);
			}
			spmi->held_spurious = 0;
			handled = true;
		}
	} else if (!held && raw_pending) {
		handle_bad_irq(desc);
	}
	/*
	 * The acks are posted writes: let them reach the controller before the parent is
	 * unmasked, or it fires again for what was just cleared.
	 */
	if (handled)
		readl(spmi->regs + spmi->hw->irq_ack);
	chained_irq_exit(chip, desc);
}

static void apple_spmi_irq_detach_handler(unsigned int irq)
{
#if IS_ENABLED(CONFIG_SPMI_APPLE_KUNIT_TEST) && IS_REACHABLE(CONFIG_KUNIT)
	KUNIT_STATIC_STUB_REDIRECT(apple_spmi_irq_detach_handler, irq);
#endif
	irq_set_chained_handler(irq, NULL);
}

static void apple_spmi_irq_sync(unsigned int irq)
{
#if IS_ENABLED(CONFIG_SPMI_APPLE_KUNIT_TEST) && IS_REACHABLE(CONFIG_KUNIT)
	KUNIT_STATIC_STUB_REDIRECT(apple_spmi_irq_sync, irq);
#endif
	synchronize_irq(irq);
}

static void apple_spmi_irq_clear_data(unsigned int irq)
{
#if IS_ENABLED(CONFIG_SPMI_APPLE_KUNIT_TEST) && IS_REACHABLE(CONFIG_KUNIT)
	KUNIT_STATIC_STUB_REDIRECT(apple_spmi_irq_clear_data, irq);
#endif
	irq_set_handler_data(irq, NULL);
}

static void apple_spmi_teardown_irq(void *data)
{
	struct apple_spmi *spmi = data;
	unsigned long flags;

	raw_spin_lock_irqsave(&spmi->irq_mask_lock, flags);
	for (size_t offset = 0; offset < spmi->num_irqs / 8 + (spmi->hw->legacy_irqs ? 4 : 0);
	     offset += 4)
		writel(0, spmi->regs + spmi->hw->irq_mask + offset);
	/* Flush posted mask writes before detaching the parent IRQ. */
	readl(spmi->regs + spmi->hw->irq_mask);
	bitmap_zero(spmi->irq_mask_cache, SPMI_MAX_PERIPHERAL_IRQS);
	spmi->notify_irq = false;
	spmi->notify_parked = false;
	raw_spin_unlock_irqrestore(&spmi->irq_mask_lock, flags);

	/*
	 * Detach the chained handler first (leaving handler_data valid for any
	 * in-flight invocation), drain any running handler, and only then clear
	 * handler_data before devm tears down the IRQ domain and spmi state.
	 *
	 * Chained flow handlers run in hardirq context (IRQ_NOTHREAD) without
	 * setting IRQD_IRQ_INPROGRESS, and Apple AIC does not implement
	 * IRQCHIP_STATE_ACTIVE, so synchronize_irq() alone cannot join a CPU
	 * already executing apple_spmi_irq_handler(). Wait for an RCU grace
	 * period after detaching the handler so every CPU already inside
	 * hardirq dispatch finishes before handler_data, the IRQ domain, or
	 * MMIO mappings are torn down.
	 */
	apple_spmi_irq_detach_handler(spmi->irq);
	apple_spmi_irq_sync(spmi->irq);
	synchronize_rcu();
	apple_spmi_irq_clear_data(spmi->irq);
}

static int apple_spmi_init_irq(struct platform_device *pdev,
			       struct apple_spmi *spmi, int irq)
{
	int ret;
	struct irq_domain_info info = {
		.fwnode		= pdev->dev.fwnode,
		.hwirq_max	= ~0U,
		.ops		= &apple_spmi_irq_domain_ops,
		.host_data	= spmi,
	};

	raw_spin_lock_init(&spmi->irq_mask_lock);

	for (size_t offset = 0; offset < spmi->num_irqs / 8 + (spmi->hw->legacy_irqs ? 4 : 0);
	     offset += 4) {
		writel(0, spmi->regs + spmi->hw->irq_mask + offset);
		if (!spmi->keep_pending)
			writel(U32_MAX, spmi->regs + spmi->hw->irq_ack + offset);
	}
	if (spmi->keep_pending)
		apple_spmi_irq_ack_raw(spmi, spmi->num_irqs);

	spmi->irqd = devm_irq_domain_instantiate(&pdev->dev, &info);
	if (IS_ERR(spmi->irqd))
		return PTR_ERR(spmi->irqd);

	ret = devm_add_action(&pdev->dev, apple_spmi_teardown_irq, spmi);
	if (ret)
		return ret;

	irq_set_chained_handler_and_data(spmi->irq, apple_spmi_irq_handler, spmi);
	if (spmi->hw->legacy_irqs) {
		apple_spmi_irq_unmask_raw(spmi, spmi->num_irqs);
		spmi->notify_irq = true;
	}

	return 0;
}

/*
 * Every command asks for an interrupt on its response, on the vector this
 * driver waits on. The system's wake logic watches this queue's interrupt line
 * for the PMU's RTC alarm, so that vector has to be quiet and clear before a
 * firmware-driven suspend, or the commit may read our own traffic as a wake.
 * macOS clears the same enable bit at about the same point (measured under aura).
 * Any command sent from here on polls for its response.
 */
static int apple_spmi_suspend_noirq(struct device *dev)
{
	struct apple_spmi *spmi = dev_get_drvdata(dev);
	unsigned long flags;

	if (!spmi->notify_irq || !pm_suspend_via_firmware())
		return 0;

	guard(mutex)(&spmi->fifo_lock);
	spmi->notify_irq = false;
	spmi->notify_parked = true;
	raw_spin_lock_irqsave(&spmi->irq_mask_lock, flags);
	apple_spmi_irq_mask_raw(spmi, spmi->num_irqs);
	apple_spmi_irq_ack_raw(spmi, spmi->num_irqs);
	raw_spin_unlock_irqrestore(&spmi->irq_mask_lock, flags);

	return 0;
}

static int apple_spmi_resume_noirq(struct device *dev)
{
	struct apple_spmi *spmi = dev_get_drvdata(dev);
	u32 words[SPMI_MAX_PERIPHERAL_IRQS / 32];
	unsigned long flags;
	size_t i;

	if (!spmi->notify_parked) {
		/* Gen 4 never parks the notification, but a firmware sleep entry writes the mask bank itself. */
		if (spmi->hw->legacy_irqs || !spmi->irqd || !pm_resume_via_firmware())
			return 0;
		raw_spin_lock_irqsave(&spmi->irq_mask_lock, flags);
		bitmap_to_arr32(words, spmi->irq_mask_cache, spmi->num_irqs);
		for (i = 0; i < spmi->num_irqs / 32; i++)
			writel(words[i], spmi->regs + spmi->hw->irq_mask + i * 4);
		raw_spin_unlock_irqrestore(&spmi->irq_mask_lock, flags);
		return 0;
	}

	guard(mutex)(&spmi->fifo_lock);
	/*
	 * Firmware and the platform's sleep code use this queue while Linux is
	 * away. Every command of ours was answered before the suspend, so any
	 * reply waiting now is someone else's, and would be read as the reply
	 * to our next command.
	 */
	if (pm_resume_via_firmware()) {
		unsigned int stale = 0;

		while (!(readl(spmi->regs + spmi->hw->status) & spmi->hw->rx_empty) &&
		       stale < 64) {
			readl(spmi->regs + spmi->hw->reply);
			stale++;
		}
		if (stale)
			dev_info(dev, "dropped %u stale reply words after the wake\n", stale);
	}
	raw_spin_lock_irqsave(&spmi->irq_mask_lock, flags);
	/* Whether the enables survive a real sleep has not been measured. */
	if (pm_resume_via_firmware()) {
		bitmap_to_arr32(words, spmi->irq_mask_cache, spmi->num_irqs);
		for (i = 0; i < spmi->num_irqs / 32; i++)
			writel(words[i], spmi->regs + spmi->hw->irq_mask + i * 4);
	}
	apple_spmi_irq_ack_raw(spmi, spmi->num_irqs);
	apple_spmi_irq_unmask_raw(spmi, spmi->num_irqs);
	raw_spin_unlock_irqrestore(&spmi->irq_mask_lock, flags);
	spmi->notify_parked = false;
	spmi->notify_irq = true;

	return 0;
}

/*
 * A restored hibernation image finds the controller as the kernel that loaded
 * the image left it: its mask bank is that kernel's, and replies it did not
 * read may be queued. Put this kernel's enables back and drop the replies.
 */
static int apple_spmi_restore_noirq(struct device *dev)
{
	struct apple_spmi *spmi = dev_get_drvdata(dev);
	u32 words[SPMI_MAX_PERIPHERAL_IRQS / 32];
	unsigned int stale = 0;
	unsigned long flags;
	size_t i;

	guard(mutex)(&spmi->fifo_lock);
	while (!(readl(spmi->regs + spmi->hw->status) & spmi->hw->rx_empty) && stale < 64) {
		readl(spmi->regs + spmi->hw->reply);
		stale++;
	}
	if (stale)
		dev_info(dev, "dropped %u stale reply words after the restore\n", stale);
	if (!spmi->irqd)
		return 0;
	raw_spin_lock_irqsave(&spmi->irq_mask_lock, flags);
	bitmap_to_arr32(words, spmi->irq_mask_cache, spmi->num_irqs);
	for (i = 0; i < spmi->num_irqs / 32; i++)
		writel(words[i], spmi->regs + spmi->hw->irq_mask + i * 4);
	if (spmi->notify_irq) {
		apple_spmi_irq_ack_raw(spmi, spmi->num_irqs);
		apple_spmi_irq_unmask_raw(spmi, spmi->num_irqs);
	}
	raw_spin_unlock_irqrestore(&spmi->irq_mask_lock, flags);

	return 0;
}

static const struct dev_pm_ops apple_spmi_pm_ops = {
	.suspend_noirq = pm_sleep_ptr(apple_spmi_suspend_noirq),
	.resume_noirq = pm_sleep_ptr(apple_spmi_resume_noirq),
	.freeze_noirq = pm_sleep_ptr(apple_spmi_suspend_noirq),
	.thaw_noirq = pm_sleep_ptr(apple_spmi_resume_noirq),
	.poweroff_noirq = pm_sleep_ptr(apple_spmi_suspend_noirq),
	.restore_noirq = pm_sleep_ptr(apple_spmi_restore_noirq),
};

static int apple_spmi_probe(struct platform_device *pdev)
{
	struct apple_spmi *spmi;
	struct spmi_controller *ctrl;
	int ret;

	ctrl = devm_spmi_controller_alloc(&pdev->dev, sizeof(*spmi));
	if (IS_ERR(ctrl))
		return PTR_ERR(ctrl);

	spmi = spmi_controller_get_drvdata(ctrl);
	spmi->dev = &pdev->dev;
	spmi->hw = device_get_match_data(&pdev->dev);
	if (!spmi->hw)
		return -EINVAL;
	spmi->keep_pending = of_property_read_bool(pdev->dev.of_node,
						   "apple,keep-pending-irqs");
	spmi->num_irqs = spmi->hw->num_irqs;
	if (spmi->hw->legacy_irqs) {
		u32 response_vector;

		ret = of_property_read_u32(pdev->dev.of_node,
					   "apple,response-vector",
					   &response_vector);
		if (!ret) {
			if (!response_vector ||
			    response_vector > SPMI_MAX_PERIPHERAL_IRQS ||
			    response_vector % 64)
				return dev_err_probe(&pdev->dev, -EINVAL,
						     "invalid apple,response-vector %u\n",
						     response_vector);
			spmi->num_irqs = response_vector;
		} else if (ret != -EINVAL) {
			return dev_err_probe(&pdev->dev, ret,
					     "failed to read apple,response-vector\n");
		}
	} else if (of_property_present(pdev->dev.of_node,
				       "apple,response-vector")) {
		dev_warn(&pdev->dev,
			 "ignoring apple,response-vector on generation 4 controller\n");
	}
	mutex_init(&spmi->fifo_lock);
	raw_spin_lock_init(&spmi->fault_lock);
	init_completion(&spmi->fifo_rx);
	platform_set_drvdata(pdev, spmi);

	spmi->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(spmi->regs))
		return PTR_ERR(spmi->regs);

	if (!spmi->hw->legacy_irqs && platform_get_resource(pdev, IORESOURCE_MEM, 1)) {
		spmi->faults = devm_platform_ioremap_resource(pdev, 1);
		if (IS_ERR(spmi->faults))
			return PTR_ERR(spmi->faults);
		apple_spmi_drain_faults(&pdev->dev, spmi);
	}

	ctrl->dev.of_node = pdev->dev.of_node;

	ctrl->read_cmd = spmi_read_cmd;
	ctrl->write_cmd = spmi_write_cmd;
	ctrl->cmd = spmi_cmd;

	spmi->irq = platform_get_irq_optional(pdev, 0);
	if (spmi->irq < 0 && spmi->irq != -ENXIO)
		return spmi->irq;
	if (spmi->irq >= 0) {
		ret = apple_spmi_init_irq(pdev, spmi, spmi->irq);
		if (ret)
			return ret;
	}

	ret = devm_spmi_controller_add(&pdev->dev, ctrl);
	if (ret)
		return dev_err_probe(&pdev->dev, ret,
				     "spmi_controller_add failed\n");

	device_enable_async_suspend(&pdev->dev);
	return 0;
}

static const struct of_device_id apple_spmi_match_table[] = {
	{ .compatible = "apple,t8142-spmi", .data = &apple_spmi_gen4 },
	{ .compatible = "apple,t8103-spmi", .data = &apple_spmi_gen1 },
	{ .compatible = "apple,t6000-spmi", .data = &apple_spmi_t6000 },
	{ .compatible = "apple,spmi", .data = &apple_spmi_gen1 },
	{}
};
MODULE_DEVICE_TABLE(of, apple_spmi_match_table);

static struct platform_driver apple_spmi_driver = {
	.probe		= apple_spmi_probe,
	.driver		= {
		.name	= "apple-spmi",
		.of_match_table = apple_spmi_match_table,
		.pm	= pm_sleep_ptr(&apple_spmi_pm_ops),
	},
};

/*
 * For the sleep controller's by-hand PMU commands, sent where this driver's own exchange (a
 * mutex, a sleeping poll) can't run. The lock is only tried: a holder means an exchange of
 * ours is under way, and the caller keeps off the bus.
 */
int apple_spmi_fifo_trylock(struct device *dev)
{
	struct apple_spmi *spmi;

	if (dev->driver != &apple_spmi_driver.driver)
		return -ENODEV;
	spmi = dev_get_drvdata(dev);
	return mutex_trylock(&spmi->fifo_lock) ? 0 : -EBUSY;
}
EXPORT_SYMBOL_GPL(apple_spmi_fifo_trylock);

void apple_spmi_fifo_unlock(struct device *dev)
{
	struct apple_spmi *spmi = dev_get_drvdata(dev);

	mutex_unlock(&spmi->fifo_lock);
}
EXPORT_SYMBOL_GPL(apple_spmi_fifo_unlock);

/* Only called during the platform's noirq resume with secondary CPUs offline. */
bool apple_spmi_irq_wake_armed(struct device *dev, unsigned int hwirq)
{
	struct apple_spmi *spmi;
	struct irq_data *data;
	unsigned int irq;

	if (!dev || dev->driver != &apple_spmi_driver.driver)
		return false;
	spmi = dev_get_drvdata(dev);
	if (!spmi->irqd || hwirq >= spmi->num_irqs ||
	    !test_bit(hwirq, spmi->irq_mask_cache))
		return false;

	irq = irq_find_mapping(spmi->irqd, hwirq);
	data = irq ? irq_get_irq_data(irq) : NULL;
	return data && irqd_is_wakeup_armed(data) && !irqd_irq_disabled(data);
}
EXPORT_SYMBOL_GPL(apple_spmi_irq_wake_armed);

module_platform_driver(apple_spmi_driver);

MODULE_AUTHOR("Jean-Francois Bortolotti <jeff@borto.fr>");
MODULE_DESCRIPTION("Apple SoC SPMI driver");
MODULE_LICENSE("GPL");

#if IS_ENABLED(CONFIG_SPMI_APPLE_KUNIT_TEST) && IS_REACHABLE(CONFIG_KUNIT)
#include <kunit/device.h>
#include <kunit/test.h>
#include <linux/atomic.h>
#include <linux/cpumask.h>
#include <linux/delay.h>
#include <linux/ktime.h>
#include <linux/smp.h>

#define APPLE_SPMI_TEST_REGS_SIZE	0x800
#define APPLE_SPMI_TEST_FAULTS_SIZE	0x400

enum apple_spmi_teardown_step {
	APPLE_SPMI_STEP_DETACH = 1,
	APPLE_SPMI_STEP_SYNC = 2,
	APPLE_SPMI_STEP_CLEAR_DATA = 3,
};

struct apple_spmi_teardown_ctx {
	int target_irq;
	u32 *regs;
	const struct apple_spmi_hw *hw;
	u32 num_irqs;
	enum apple_spmi_teardown_step steps[8];
	bool masks_zero_at_detach;
	unsigned int nsteps;
	call_single_data_t csd;
	atomic_t handler_entered;
	atomic_t detach_seen;
	atomic_t data_cleared;
	atomic_t handler_exited;
	atomic_t saw_cleared_in_handler;
	bool handler_exited_at_clear;
};

static bool apple_spmi_test_masks_zero(const struct apple_spmi_teardown_ctx *ctx)
{
	size_t end = ctx->num_irqs / 8 + (ctx->hw->legacy_irqs ? 4 : 0);

	for (size_t off = 0; off < end; off += 4) {
		if (ctx->regs[(ctx->hw->irq_mask + off) / 4])
			return false;
	}
	return true;
}

static void apple_spmi_test_detach_stub(unsigned int irq)
{
	struct kunit *test = kunit_get_current_test();
	struct apple_spmi_teardown_ctx *ctx = test ? test->priv : NULL;

	if (!ctx || (int)irq != ctx->target_irq) {
		irq_set_chained_handler(irq, NULL);
		return;
	}
	ctx->masks_zero_at_detach = apple_spmi_test_masks_zero(ctx);
	atomic_set_release(&ctx->detach_seen, 1);
	if (ctx->nsteps < ARRAY_SIZE(ctx->steps))
		ctx->steps[ctx->nsteps++] = APPLE_SPMI_STEP_DETACH;
}

static void apple_spmi_test_sync_stub(unsigned int irq)
{
	struct kunit *test = kunit_get_current_test();
	struct apple_spmi_teardown_ctx *ctx = test ? test->priv : NULL;

	if (!ctx || (int)irq != ctx->target_irq) {
		synchronize_irq(irq);
		return;
	}
	if (ctx->nsteps < ARRAY_SIZE(ctx->steps))
		ctx->steps[ctx->nsteps++] = APPLE_SPMI_STEP_SYNC;
}

static void apple_spmi_test_clear_data_stub(unsigned int irq)
{
	struct kunit *test = kunit_get_current_test();
	struct apple_spmi_teardown_ctx *ctx = test ? test->priv : NULL;

	if (!ctx || (int)irq != ctx->target_irq) {
		irq_set_handler_data(irq, NULL);
		return;
	}
	ctx->handler_exited_at_clear = atomic_read_acquire(&ctx->handler_exited);
	atomic_set_release(&ctx->data_cleared, 1);
	if (ctx->nsteps < ARRAY_SIZE(ctx->steps))
		ctx->steps[ctx->nsteps++] = APPLE_SPMI_STEP_CLEAR_DATA;
}

static void apple_spmi_teardown_irq_order_test(struct kunit *test)
{
	struct apple_spmi_teardown_ctx *ctx;
	struct apple_spmi *spmi;

	ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctx);
	ctx->regs = kunit_kzalloc(test, APPLE_SPMI_TEST_REGS_SIZE, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctx->regs);
	spmi = kunit_kzalloc(test, sizeof(*spmi), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, spmi);

	spmi->regs = (__force void __iomem *)ctx->regs;
	spmi->hw = &apple_spmi_gen1;
	spmi->num_irqs = 256;
	spmi->irq = 777;
	spmi->notify_irq = true;
	spmi->notify_parked = true;
	raw_spin_lock_init(&spmi->irq_mask_lock);
	set_bit(5, spmi->irq_mask_cache);
	ctx->regs[apple_spmi_gen1.irq_mask / 4] = BIT(5);
	ctx->regs[(apple_spmi_gen1.irq_mask + 32) / 4] = BIT(0);

	ctx->target_irq = spmi->irq;
	ctx->hw = spmi->hw;
	ctx->num_irqs = spmi->num_irqs;
	test->priv = ctx;

	kunit_activate_static_stub(test, apple_spmi_irq_detach_handler,
				   apple_spmi_test_detach_stub);
	kunit_activate_static_stub(test, apple_spmi_irq_sync,
				   apple_spmi_test_sync_stub);
	kunit_activate_static_stub(test, apple_spmi_irq_clear_data,
				   apple_spmi_test_clear_data_stub);

	apple_spmi_teardown_irq(spmi);

	KUNIT_EXPECT_TRUE(test, ctx->masks_zero_at_detach);
	KUNIT_EXPECT_EQ(test, ctx->nsteps, 3U);
	if (ctx->nsteps >= 3) {
		KUNIT_EXPECT_EQ(test, ctx->steps[0], APPLE_SPMI_STEP_DETACH);
		KUNIT_EXPECT_EQ(test, ctx->steps[1], APPLE_SPMI_STEP_SYNC);
		KUNIT_EXPECT_EQ(test, ctx->steps[2], APPLE_SPMI_STEP_CLEAR_DATA);
	}
	KUNIT_EXPECT_FALSE(test, spmi->notify_irq);
	KUNIT_EXPECT_FALSE(test, spmi->notify_parked);
	KUNIT_EXPECT_FALSE(test, test_bit(5, spmi->irq_mask_cache));
}

static void apple_spmi_test_inflight_ipi(void *data)
{
	struct apple_spmi_teardown_ctx *ctx = data;
	u64 deadline = ktime_get_mono_fast_ns() + 100ULL * NSEC_PER_MSEC;

	/*
	 * Execute in hardirq context on another CPU, matching a chained flow
	 * handler on Apple AIC (IRQ_NOTHREAD, no IRQD_IRQ_INPROGRESS).
	 */
	atomic_set_release(&ctx->handler_entered, 1);
	while (!atomic_read_acquire(&ctx->detach_seen) &&
	       ktime_get_mono_fast_ns() < deadline)
		cpu_relax();
	/*
	 * Hold hardirq context briefly past detach so a teardown that does not
	 * wait for in-flight chained flows races ahead to clear handler_data.
	 */
	deadline = ktime_get_mono_fast_ns() + 5ULL * NSEC_PER_MSEC;
	while (ktime_get_mono_fast_ns() < deadline)
		cpu_relax();
	if (atomic_read_acquire(&ctx->data_cleared))
		atomic_set(&ctx->saw_cleared_in_handler, 1);
	atomic_set_release(&ctx->handler_exited, 1);
}

static void apple_spmi_teardown_irq_drains_inflight_test(struct kunit *test)
{
	struct apple_spmi_teardown_ctx *ctx;
	struct apple_spmi *spmi;
	unsigned int cpu, other_cpu = nr_cpu_ids;
	u64 deadline;
	int ret;

	if (num_online_cpus() < 2)
		kunit_skip(test, "requires >= 2 online CPUs for cross-CPU hardirq drain test");

	ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctx);
	ctx->regs = kunit_kzalloc(test, APPLE_SPMI_TEST_REGS_SIZE, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctx->regs);
	spmi = kunit_kzalloc(test, sizeof(*spmi), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, spmi);

	spmi->regs = (__force void __iomem *)ctx->regs;
	spmi->hw = &apple_spmi_gen1;
	spmi->num_irqs = 256;
	spmi->irq = 778;
	raw_spin_lock_init(&spmi->irq_mask_lock);

	ctx->target_irq = spmi->irq;
	ctx->hw = spmi->hw;
	ctx->num_irqs = spmi->num_irqs;
	INIT_CSD(&ctx->csd, apple_spmi_test_inflight_ipi, ctx);
	test->priv = ctx;

	kunit_activate_static_stub(test, apple_spmi_irq_detach_handler,
				   apple_spmi_test_detach_stub);
	kunit_activate_static_stub(test, apple_spmi_irq_sync,
				   apple_spmi_test_sync_stub);
	kunit_activate_static_stub(test, apple_spmi_irq_clear_data,
				   apple_spmi_test_clear_data_stub);

	migrate_disable();
	for_each_online_cpu(cpu) {
		if (cpu != smp_processor_id()) {
			other_cpu = cpu;
			break;
		}
	}
	if (other_cpu >= nr_cpu_ids) {
		migrate_enable();
		kunit_skip(test, "no peer online CPU found");
	}

	ret = smp_call_function_single_async(other_cpu, &ctx->csd);
	if (ret) {
		migrate_enable();
		KUNIT_FAIL_AND_ABORT(test, "smp_call_function_single_async failed: %d", ret);
	}

	deadline = ktime_get_mono_fast_ns() + 500ULL * NSEC_PER_MSEC;
	while (!atomic_read_acquire(&ctx->handler_entered) &&
	       ktime_get_mono_fast_ns() < deadline)
		cpu_relax();

	apple_spmi_teardown_irq(spmi);

	/* Ensure the peer IPI finishes before freeing ctx even on failure. */
	deadline = ktime_get_mono_fast_ns() + 500ULL * NSEC_PER_MSEC;
	while (!atomic_read_acquire(&ctx->handler_exited) &&
	       ktime_get_mono_fast_ns() < deadline)
		cpu_relax();
	migrate_enable();

	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->handler_entered), 1);
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->handler_exited), 1);
	KUNIT_EXPECT_TRUE(test, ctx->handler_exited_at_clear);
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->saw_cleared_in_handler), 0);
}

struct apple_spmi_fault_test_ctx {
	struct apple_spmi *spmi;
	struct device *dev;
	u32 *regs;
	u32 *fault_regs;
	unsigned int queued;
	unsigned int underflows;
	bool injected_reentry;
	bool saw_irqs_disabled;
};

static u32 apple_spmi_test_fault_readl(void __iomem *reg)
{
	struct kunit *test = kunit_get_current_test();
	struct apple_spmi_fault_test_ctx *ctx = test ? test->priv : NULL;
	uintptr_t addr = (uintptr_t)(__force const void *)reg;
	uintptr_t base;
	u32 off;

	if (!ctx)
		return readl(reg);
	base = (uintptr_t)ctx->fault_regs;
	if (addr < base || addr >= base + APPLE_SPMI_TEST_FAULTS_SIZE)
		return readl(reg);

	off = addr - base;
	if (off == ctx->spmi->hw->status) {
		u32 st = ctx->queued ? 0 : ctx->spmi->hw->rx_empty;

		if (irqs_disabled())
			ctx->saw_irqs_disabled = true;
		/*
		 * If local IRQs are still enabled while draining, simulate a
		 * hardirq (apple_spmi_irq_handler) preempting between the
		 * non-empty status check and the reply FIFO pop.
		 */
		if (ctx->queued && !ctx->injected_reentry && !irqs_disabled()) {
			ctx->injected_reentry = true;
			apple_spmi_drain_faults(ctx->dev, ctx->spmi);
		}
		return st;
	}
	if (off == ctx->spmi->hw->reply) {
		if (!ctx->queued) {
			ctx->underflows++;
			return 0xdeadbeef;
		}
		ctx->queued--;
		return 0x12340001;
	}
	return readl(reg);
}

static void apple_spmi_drain_faults_serialized_test(struct kunit *test)
{
	struct apple_spmi_fault_test_ctx *ctx;
	struct apple_spmi *spmi;
	struct device *dev;

	ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctx);
	ctx->regs = kunit_kzalloc(test, APPLE_SPMI_TEST_REGS_SIZE, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctx->regs);
	ctx->fault_regs = kunit_kzalloc(test, APPLE_SPMI_TEST_FAULTS_SIZE,
					GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctx->fault_regs);
	spmi = kunit_kzalloc(test, sizeof(*spmi), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, spmi);

	dev = kunit_device_register(test, "apple-spmi-fault-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);

	spmi->dev = dev;
	spmi->regs = (__force void __iomem *)ctx->regs;
	spmi->faults = (__force void __iomem *)ctx->fault_regs;
	spmi->hw = &apple_spmi_gen4;
	spmi->num_irqs = 256;
	raw_spin_lock_init(&spmi->fault_lock);

	ctx->spmi = spmi;
	ctx->dev = dev;
	ctx->queued = 1;
	test->priv = ctx;

	kunit_activate_static_stub(test, apple_spmi_fault_readl,
				   apple_spmi_test_fault_readl);

	apple_spmi_drain_faults(dev, spmi);

	KUNIT_EXPECT_TRUE(test, ctx->saw_irqs_disabled);
	KUNIT_EXPECT_EQ(test, ctx->underflows, 0U);
	KUNIT_EXPECT_EQ(test, spmi->nfaults, 1U);
	KUNIT_EXPECT_EQ(test, ctx->queued, 0U);
}

struct apple_spmi_wake_test_ctx {
	struct device *dev;
	struct device_driver *orig_driver;
	struct irq_domain *irqd;
	unsigned int virq_valid;
	unsigned int virq_oob;
};

static int apple_spmi_test_wake_domain_map(struct irq_domain *d,
					   unsigned int virq,
					   irq_hw_number_t hw)
{
	irq_domain_set_info(d, virq, hw, &apple_spmi_irq_chip, d->host_data,
			    handle_edge_irq, NULL, NULL);
	return 0;
}

static const struct irq_domain_ops apple_spmi_test_wake_domain_ops = {
	.map = apple_spmi_test_wake_domain_map,
};

static void apple_spmi_test_wake_cleanup(void *data)
{
	struct apple_spmi_wake_test_ctx *wctx = data;

	if (wctx->virq_oob)
		irq_dispose_mapping(wctx->virq_oob);
	if (wctx->virq_valid)
		irq_dispose_mapping(wctx->virq_valid);
	if (wctx->irqd)
		irq_domain_remove(wctx->irqd);
	wctx->dev->driver = wctx->orig_driver;
}

static void apple_spmi_wake_armed_respects_num_irqs_test(struct kunit *test)
{
	struct apple_spmi_wake_test_ctx *wctx;
	struct apple_spmi *spmi;
	struct irq_data *d_valid, *d_oob;
	struct device *dev;

	wctx = kunit_kzalloc(test, sizeof(*wctx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, wctx);
	spmi = kunit_kzalloc(test, sizeof(*spmi), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, spmi);

	dev = kunit_device_register(test, "apple-spmi-wake-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);

	wctx->dev = dev;
	wctx->orig_driver = dev->driver;
	dev->driver = &apple_spmi_driver.driver;
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test,
						  apple_spmi_test_wake_cleanup,
						  wctx),
			0);

	spmi->dev = dev;
	spmi->hw = &apple_spmi_gen1;
	spmi->num_irqs = 192;
	dev_set_drvdata(dev, spmi);

	wctx->irqd = irq_domain_create_linear(NULL, 256,
					      &apple_spmi_test_wake_domain_ops,
					      spmi);
	KUNIT_ASSERT_NOT_NULL(test, wctx->irqd);
	spmi->irqd = wctx->irqd;

	wctx->virq_valid = irq_create_mapping(wctx->irqd, 191);
	wctx->virq_oob = irq_create_mapping(wctx->irqd, 192);
	KUNIT_ASSERT_NE(test, wctx->virq_valid, 0U);
	KUNIT_ASSERT_NE(test, wctx->virq_oob, 0U);

	d_valid = irq_get_irq_data(wctx->virq_valid);
	d_oob = irq_get_irq_data(wctx->virq_oob);
	KUNIT_ASSERT_NOT_NULL(test, d_valid);
	KUNIT_ASSERT_NOT_NULL(test, d_oob);

	*(unsigned int __force *)&d_valid->common->state_use_accessors |=
		IRQD_WAKEUP_ARMED;
	*(unsigned int __force *)&d_valid->common->state_use_accessors &=
		~IRQD_IRQ_DISABLED;
	*(unsigned int __force *)&d_oob->common->state_use_accessors |=
		IRQD_WAKEUP_ARMED;
	*(unsigned int __force *)&d_oob->common->state_use_accessors &=
		~IRQD_IRQ_DISABLED;
	set_bit(191, spmi->irq_mask_cache);
	set_bit(192, spmi->irq_mask_cache);

	KUNIT_EXPECT_TRUE(test, apple_spmi_irq_wake_armed(dev, 191));
	KUNIT_EXPECT_FALSE(test, apple_spmi_irq_wake_armed(dev, 192));
}

static struct spmi_controller *apple_spmi_test_alloc_ctrl(struct kunit *test,
							  u32 **regs_out)
{
	struct spmi_controller *ctrl;
	struct apple_spmi *spmi;
	struct device *dev;
	u32 *regs;

	regs = kunit_kzalloc(test, APPLE_SPMI_TEST_REGS_SIZE, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, regs);
	dev = kunit_device_register(test, "apple-spmi-cmd-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);

	ctrl = devm_spmi_controller_alloc(dev, sizeof(*spmi));
	KUNIT_ASSERT_FALSE(test, IS_ERR(ctrl));
	spmi = spmi_controller_get_drvdata(ctrl);
	spmi->dev = dev;
	spmi->hw = &apple_spmi_gen1;
	spmi->num_irqs = 256;
	spmi->regs = (__force void __iomem *)regs;
	mutex_init(&spmi->fifo_lock);
	raw_spin_lock_init(&spmi->fault_lock);
	init_completion(&spmi->fifo_rx);

	/* Seed reply word and non-empty status so bad commands would otherwise succeed. */
	regs[apple_spmi_gen1.status / 4] = 0;
	regs[apple_spmi_gen1.command / 4] = 0xa5a5a5a5;
	*regs_out = regs;
	return ctrl;
}

static void apple_spmi_cmd_bounds_validation_test(struct kunit *test)
{
	u32 *regs;
	struct spmi_controller *ctrl = apple_spmi_test_alloc_ctrl(test, &regs);
	u8 buf[20] = { 0x80 };
	const u32 sentinel = 0xa5a5a5a5;

	/* Invalid lengths and addresses must return -EINVAL without MMIO writes. */
	KUNIT_EXPECT_EQ(test, spmi_read_cmd(ctrl, SPMI_CMD_EXT_READ, 1, 0, buf, 0),
			-EINVAL);
	KUNIT_EXPECT_EQ(test, spmi_read_cmd(ctrl, SPMI_CMD_EXT_READ, 1, 0, buf, 17),
			-EINVAL);
	KUNIT_EXPECT_EQ(test, spmi_read_cmd(ctrl, SPMI_CMD_EXT_READ, 1, 0x100, buf, 1),
			-EINVAL);
	KUNIT_EXPECT_EQ(test, spmi_read_cmd(ctrl, SPMI_CMD_EXT_READL, 1, 0, buf, 0),
			-EINVAL);
	KUNIT_EXPECT_EQ(test, spmi_read_cmd(ctrl, SPMI_CMD_EXT_READL, 1, 0, buf, 9),
			-EINVAL);
	KUNIT_EXPECT_EQ(test, spmi_read_cmd(ctrl, SPMI_CMD_READ, 1, 0x20, buf, 1),
			-EINVAL);
	KUNIT_EXPECT_EQ(test, spmi_read_cmd(ctrl, SPMI_CMD_READ, 1, 0, buf, 2),
			-EINVAL);

	KUNIT_EXPECT_EQ(test, spmi_write_cmd(ctrl, SPMI_CMD_WRITE, 1, 0x20, buf, 1),
			-EINVAL);
	KUNIT_EXPECT_EQ(test, spmi_write_cmd(ctrl, SPMI_CMD_WRITE, 1, 0, buf, 2),
			-EINVAL);
	KUNIT_EXPECT_EQ(test, spmi_write_cmd(ctrl, SPMI_CMD_ZERO_WRITE, 1, 0, buf, 1),
			-EINVAL);
	buf[0] = 0x55;
	KUNIT_EXPECT_EQ(test, spmi_write_cmd(ctrl, SPMI_CMD_ZERO_WRITE, 1, 1, buf, 1),
			-EINVAL);
	KUNIT_EXPECT_EQ(test, spmi_write_cmd(ctrl, SPMI_CMD_EXT_WRITE, 1, 0, buf, 0),
			-EINVAL);
	KUNIT_EXPECT_EQ(test, spmi_write_cmd(ctrl, SPMI_CMD_EXT_WRITE, 1, 0, buf, 17),
			-EINVAL);
	KUNIT_EXPECT_EQ(test, spmi_write_cmd(ctrl, SPMI_CMD_EXT_WRITE, 1, 0x100, buf, 1),
			-EINVAL);
	KUNIT_EXPECT_EQ(test, spmi_write_cmd(ctrl, SPMI_CMD_EXT_WRITEL, 1, 0, buf, 0),
			-EINVAL);
	KUNIT_EXPECT_EQ(test, spmi_write_cmd(ctrl, SPMI_CMD_EXT_WRITEL, 1, 0, buf, 9),
			-EINVAL);
	KUNIT_EXPECT_EQ(test, regs[apple_spmi_gen1.command / 4], sentinel);
}

static void apple_spmi_cmd_null_buf_test(struct kunit *test)
{
	u32 *regs;
	struct spmi_controller *ctrl = apple_spmi_test_alloc_ctrl(test, &regs);

	KUNIT_EXPECT_EQ(test, spmi_read_cmd(ctrl, SPMI_CMD_READ, 1, 0, NULL, 1),
			-EINVAL);
	KUNIT_EXPECT_EQ(test, spmi_write_cmd(ctrl, SPMI_CMD_WRITE, 1, 0, NULL, 1),
			-EINVAL);
	KUNIT_EXPECT_EQ(test, spmi_write_cmd(ctrl, SPMI_CMD_ZERO_WRITE, 1, 0, NULL, 1),
			-EINVAL);
	KUNIT_EXPECT_EQ(test, regs[apple_spmi_gen1.command / 4], 0xa5a5a5a5U);
}

static void apple_spmi_valid_ext_read_16_test(struct kunit *test)
{
	u32 *regs;
	struct spmi_controller *ctrl = apple_spmi_test_alloc_ctrl(test, &regs);
	u8 buf[16] = {};
	const u8 sid = 3;
	const u8 expected_opc = SPMI_CMD_EXT_READ | 15;

	/* Reply header with matching opcode, sid, and all 16 parity bits set. */
	regs[apple_spmi_gen1.reply / 4] =
		FIELD_PREP(SPMI_REPLY_FRAME_PARITY_STATUS, 0xffff) |
		FIELD_PREP(SPMI_REPLY_SLAVE_ID, sid) |
		FIELD_PREP(SPMI_REPLY_CMD, expected_opc);

	KUNIT_EXPECT_EQ(test,
			spmi_read_cmd(ctrl, SPMI_CMD_EXT_READ, sid, 0x42, buf, 16),
			0);
	KUNIT_EXPECT_EQ(test, regs[apple_spmi_gen1.command / 4],
			apple_spmi_pack_cmd(expected_opc, sid, 0x42));
}

static struct kunit_case apple_spmi_test_cases[] = {
	KUNIT_CASE(apple_spmi_teardown_irq_order_test),
	KUNIT_CASE(apple_spmi_teardown_irq_drains_inflight_test),
	KUNIT_CASE(apple_spmi_drain_faults_serialized_test),
	KUNIT_CASE(apple_spmi_wake_armed_respects_num_irqs_test),
	KUNIT_CASE(apple_spmi_cmd_bounds_validation_test),
	KUNIT_CASE(apple_spmi_cmd_null_buf_test),
	KUNIT_CASE(apple_spmi_valid_ext_read_16_test),
	{}
};

static struct kunit_suite apple_spmi_test_suite = {
	.name = "apple-spmi",
	.test_cases = apple_spmi_test_cases,
};

kunit_test_suite(apple_spmi_test_suite);
#endif
