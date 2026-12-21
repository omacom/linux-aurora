// SPDX-License-Identifier: GPL-2.0-only
/*
 * Apple PCIe PIODMA dmaengine provider
 *
 * Copyright The Aurora Silicon Contributors
 */

#include <linux/align.h>
#include <linux/bitfield.h>
#include <linux/bitops.h>
#include <linux/build_bug.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/dmaengine.h>
#include <linux/iommu.h>
#include <linux/iommu-dma.h>
#include <linux/iopoll.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/overflow.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/soc/apple/pci-apple-piodma.h>
#include <linux/string.h>
#include <linux/workqueue.h>

#include "../pci/controller/pcie-apple-t8140-bootstrap.h"
#include "virt-dma.h"

#define APPLE_PIODMA_ARENA_SIZE		SZ_16K
#define APPLE_PIODMA_COMPLETION_OFFSET	SZ_4K
#define APPLE_PIODMA_IDLE_TIMEOUT_US	50000
/* How often an engine that did not stop is told to stop again */
#define APPLE_PIODMA_RESET_RETRY_MS	100

static_assert(APPLE_PIODMA_PACKET_SOURCE_LO_BITS ==
	      __const_hweight32(APPLE_PIODMA_PACKET0_SOURCE_LO));
static_assert(APPLE_PIODMA_PACKET_DEST_LO_BITS ==
	      __const_hweight32(APPLE_PIODMA_PACKET1_DEST_LO));
static_assert(APPLE_PIODMA_COPY_ALIGN == 1 << DMAENGINE_ALIGN_4_BYTES);

struct apple_piodma_hw_slot {
	__le32 packet[4];
	u8 reserved[APPLE_PIODMA_COMPLETION_OFFSET - sizeof(__le32) * 4];
	__le32 completion[4];
};

struct apple_piodma_desc {
	struct virt_dma_desc vd;
	dma_addr_t dst;
	dma_addr_t src;
	size_t len;
	size_t done;
};

struct apple_piodma {
	struct dma_device dma;
	struct virt_dma_chan vc;
	struct device *dev;
	void __iomem *engine;
	void __iomem *fabric;
	struct apple_piodma_hw_slot *slot;
	dma_addr_t slot_dma;
	u64 dma_mask;
	int irq;

	/* Optional parent PCIe host held out of ASPM L1SS while active. */
	struct device *pcie_host;
	int (*link_get)(struct device *host);
	void (*link_put)(struct device *host);
	bool link_held;

	/* Serialises engine re-initialisation after a stop or an error. */
	struct mutex reset_lock;
	struct delayed_work reset_work;
	bool irq_disabled;

	/* Protected by vc.lock. */
	struct apple_piodma_desc *active;
	/*
	 * A request that failed while the engine may still be copying it; it
	 * completes once the engine is seen stopped.
	 */
	struct apple_piodma_desc *failed;
	size_t chunk;
	unsigned int generation;
	u8 tag;
	bool halted;
	/*
	 * The engine was told to stop with a request on it, and has not yet
	 * been seen stopped: until it has, it may still read the request's
	 * source and write its destination.
	 */
	bool stopping;
	/*
	 * Runtime suspend has confirmed the engine idle and released the PCIe
	 * L1SS hold: reset_work must not re-initialise or restart the queue
	 * until runtime resume brings the link and engine back.
	 */
	bool suspended;

	bool allocated;
};

static inline struct apple_piodma *to_apple_piodma(struct dma_chan *chan)
{
	return container_of(chan->device, struct apple_piodma, dma);
}

static inline struct apple_piodma_desc *to_apple_piodma_desc(struct virt_dma_desc *vd)
{
	return container_of(vd, struct apple_piodma_desc, vd);
}

static int apple_piodma_link_hold(struct apple_piodma *piodma)
{
	int ret;

	if (!piodma->pcie_host || !piodma->link_get || piodma->link_held)
		return 0;

	ret = piodma->link_get(piodma->pcie_host);
	if (!ret)
		piodma->link_held = true;
	return ret;
}

static void apple_piodma_link_release(struct apple_piodma *piodma)
{
	if (!piodma->link_held)
		return;

	piodma->link_held = false;
	if (piodma->pcie_host && piodma->link_put)
		piodma->link_put(piodma->pcie_host);
}

static int apple_piodma_parse_addr_bits(struct device *dev, u32 *bits)
{
	u32 val;
	int ret;

	ret = of_property_read_u32(dev->of_node, "apple,address-bits", &val);
	if (ret == -EINVAL) {
		*bits = APPLE_PIODMA_PACKET_BITS;
		return 0;
	}
	if (ret)
		return ret;
	if (val < APPLE_PIODMA_PACKET_BITS || val > APPLE_PIODMA_POINTER_BITS)
		return -EINVAL;

	*bits = val;
	return 0;
}

static int apple_piodma_validate_aperture(bool force_aperture,
					  dma_addr_t aperture_start,
					  dma_addr_t aperture_end,
					  u64 dma_mask)
{
	u64 aligned_start, effective_end;

	if (!force_aperture)
		return 0;
	if (aperture_start > aperture_end || aperture_start > dma_mask)
		return -EOPNOTSUPP;
	if (check_add_overflow((u64)aperture_start,
			       (u64)(APPLE_PIODMA_ARENA_SIZE - 1),
			       &aligned_start))
		return -EOPNOTSUPP;
	aligned_start &= ~(u64)(APPLE_PIODMA_ARENA_SIZE - 1);

	effective_end = min_t(u64, aperture_end, dma_mask);
	if (aligned_start > effective_end ||
	    effective_end - aligned_start < APPLE_PIODMA_ARENA_SIZE - 1)
		return -EOPNOTSUPP;

	return 0;
}

static void apple_piodma_put_host(void *data)
{
	put_device(data);
}

static int apple_piodma_prep_pcie_host(struct apple_piodma *piodma)
{
	struct device *dev = piodma->dev;
	struct platform_device *host_pdev;
	struct device_node *host_np;
	struct device_link *link;
	int ret;

	host_np = of_parse_phandle(dev->of_node, "apple,pcie-host", 0);
	if (!host_np)
		return 0;
	if (!of_device_is_available(host_np)) {
		of_node_put(host_np);
		return 0;
	}

	host_pdev = of_find_device_by_node(host_np);
	of_node_put(host_np);
	if (!host_pdev)
		return -EPROBE_DEFER;

	if (IS_ENABLED(CONFIG_PCIE_APPLE) && !device_is_bound(&host_pdev->dev)) {
		put_device(&host_pdev->dev);
		return -EPROBE_DEFER;
	}

	ret = devm_add_action_or_reset(dev, apple_piodma_put_host,
				       &host_pdev->dev);
	if (ret)
		return ret;

	link = device_link_add(dev, &host_pdev->dev,
			       DL_FLAG_PM_RUNTIME |
			       DL_FLAG_AUTOREMOVE_CONSUMER);
	if (!link)
		return -EPROBE_DEFER;

	piodma->pcie_host = &host_pdev->dev;
	piodma->link_get = apple_pcie_piodma_link_get;
	piodma->link_put = apple_pcie_piodma_link_put;
	return 0;
}

static int apple_piodma_wait_idle(struct apple_piodma *piodma)
{
	u32 value;
	int ret;

	ret = readl_poll_timeout(piodma->engine + APPLE_PIODMA_REG_COMMAND,
				 value, !(value & APPLE_PIODMA_COMMAND_RUN), 10,
				 APPLE_PIODMA_IDLE_TIMEOUT_US);
	if (ret)
		return ret;

	return readl_poll_timeout(piodma->engine + APPLE_PIODMA_REG_FIFO_STATUS,
				  value,
				  FIELD_GET(APPLE_PIODMA_FIFO_AVAILABLE, value) ==
					APPLE_PIODMA_FIFO_DEPTH,
				  10, APPLE_PIODMA_IDLE_TIMEOUT_US);
}

static void apple_piodma_ack_irqs(struct apple_piodma *piodma)
{
	u32 value;

	value = readl(piodma->fabric + APPLE_PIODMA_FABRIC_REG_IRQ_STATUS);
	writel(value, piodma->fabric + APPLE_PIODMA_FABRIC_REG_IRQ_STATUS);
	value = readl(piodma->engine + APPLE_PIODMA_REG_IRQ_STATUS);
	writel(value, piodma->engine + APPLE_PIODMA_REG_IRQ_STATUS);
}

static int apple_piodma_hw_init(struct apple_piodma *piodma)
{
	static const struct {
		u32 reg;
		u32 mask;
		u32 class;
	} windows[] = {
		{ APPLE_PIODMA_REG_TUNE0, APPLE_PIODMA_TUNE_WIDE_MASK,
		  APPLE_PIODMA_TUNE_CLASS_REQUEST },
		{ APPLE_PIODMA_REG_TUNE1, APPLE_PIODMA_TUNE_WIDE_MASK,
		  APPLE_PIODMA_TUNE_CLASS_REQUEST },
		{ APPLE_PIODMA_REG_TUNE2, APPLE_PIODMA_TUNE_WIDE_MASK,
		  APPLE_PIODMA_TUNE_CLASS_COMPLETION },
		{ APPLE_PIODMA_REG_TUNE3, APPLE_PIODMA_TUNE_NARROW_MASK,
		  APPLE_PIODMA_TUNE_CLASS_NONE },
		{ APPLE_PIODMA_REG_TUNE4, APPLE_PIODMA_TUNE_NARROW_MASK,
		  APPLE_PIODMA_TUNE_CLASS_NONE },
	};
	u32 value;
	int i, ret;

	writel(0, piodma->engine + APPLE_PIODMA_REG_COMMAND);
	ret = readl_poll_timeout(piodma->engine + APPLE_PIODMA_REG_COMMAND,
				 value, !(value & APPLE_PIODMA_COMMAND_RUN), 10,
				 APPLE_PIODMA_IDLE_TIMEOUT_US);
	if (ret)
		return ret;

	apple_piodma_ack_irqs(piodma);
	writel(APPLE_PIODMA_IRQ_ALL,
	       piodma->engine + APPLE_PIODMA_REG_IRQ_ENABLE);
	writel(0, piodma->fabric + APPLE_PIODMA_FABRIC_REG_IRQ_ENABLE);

	value = readl(piodma->engine + APPLE_PIODMA_REG_CONTROL);
	value &= ~APPLE_PIODMA_CONTROL_HOLD;
	writel(value, piodma->engine + APPLE_PIODMA_REG_CONTROL);

	for (i = 0; i < ARRAY_SIZE(windows); i++) {
		value = readl(piodma->engine + windows[i].reg);
		value &= ~windows[i].mask;
		value |= APPLE_PIODMA_TUNE_WINDOWS |
			 FIELD_PREP(APPLE_PIODMA_TUNE_CLASS, windows[i].class);
		writel(value, piodma->engine + windows[i].reg);
	}

	value = readl(piodma->engine + APPLE_PIODMA_REG_CONTROL);
	value &= ~APPLE_PIODMA_CONTROL_ENABLE;
	writel(value, piodma->engine + APPLE_PIODMA_REG_CONTROL);

	for (i = 0; i < APPLE_PIODMA_ROUTE_COUNT; i++) {
		writel(0, piodma->engine + APPLE_PIODMA_REG_ROUTE_BASE +
		       i * APPLE_PIODMA_REG_ROUTE_STRIDE);
		writel(i == APPLE_PIODMA_MAP_DESCRIPTOR_INDEX ?
		       APPLE_PIODMA_MAP_DESCRIPTOR : 0,
		       piodma->engine + APPLE_PIODMA_REG_MAP_BASE +
		       i * APPLE_PIODMA_REG_MAP_STRIDE);
	}

	/* Make every route and window write visible before the readback. */
	wmb();
	if (readl(piodma->engine + APPLE_PIODMA_REG_CONTROL) ||
	    readl(piodma->engine + APPLE_PIODMA_REG_IRQ_ENABLE) !=
		APPLE_PIODMA_IRQ_ALL ||
	    readl(piodma->engine + APPLE_PIODMA_REG_MAP_BASE +
		  APPLE_PIODMA_MAP_DESCRIPTOR_INDEX *
		  APPLE_PIODMA_REG_MAP_STRIDE) != APPLE_PIODMA_MAP_DESCRIPTOR) {
		dev_err(piodma->dev, "request engine configuration did not stick\n");
		return -EIO;
	}

	return apple_piodma_wait_idle(piodma);
}

static void apple_piodma_start_locked(struct apple_piodma *piodma)
{
	struct apple_piodma_desc *desc = piodma->active;
	dma_addr_t descriptor, completion, src, dst;
	u32 packet[4];
	int i;

	lockdep_assert_held(&piodma->vc.lock);

	src = desc->src + desc->done;
	dst = desc->dst + desc->done;
	piodma->chunk = min_t(size_t, desc->len - desc->done,
			      APPLE_PIODMA_MAX_TRANSFER);

	packet[0] = FIELD_PREP(APPLE_PIODMA_PACKET0_FRAME_LO,
			       APPLE_PIODMA_PACKET0_FRAME_LO_VALUE) |
		    FIELD_PREP(APPLE_PIODMA_PACKET0_FRAME_HI,
			       APPLE_PIODMA_PACKET0_FRAME_HI_VALUE) |
		    FIELD_PREP(APPLE_PIODMA_PACKET0_SOURCE_LO, src);
	packet[1] = FIELD_PREP(APPLE_PIODMA_PACKET1_SOURCE_HI,
			       src >> APPLE_PIODMA_PACKET_SOURCE_LO_BITS) |
		    FIELD_PREP(APPLE_PIODMA_PACKET1_DEST_LO, dst);
	packet[2] = FIELD_PREP(APPLE_PIODMA_PACKET2_DEST_HI,
			       dst >> APPLE_PIODMA_PACKET_DEST_LO_BITS);
	packet[3] = FIELD_PREP(APPLE_PIODMA_PACKET3_LENGTH, piodma->chunk);
	for (i = 0; i < ARRAY_SIZE(packet); i++)
		piodma->slot->packet[i] = cpu_to_le32(packet[i]);
	memset(piodma->slot->completion, 0,
	       sizeof(piodma->slot->completion));
	/* Publish the packet before the doorbell; writel() orders the rest. */
	dma_wmb();

	piodma->tag++;
	if (!FIELD_FIT(APPLE_PIODMA_TAG, piodma->tag) || !piodma->tag)
		piodma->tag = 1;
	/*
	 * Behind a DART that translates the full pointer width the descriptor
	 * and completion pointers are plain DMA addresses; the bit-40 prefix
	 * the T8140 bootstrap uses only works behind its IAS36 DART.
	 */
	descriptor = piodma->slot_dma;
	completion = descriptor + APPLE_PIODMA_COMPLETION_OFFSET;

	writel(FIELD_PREP(APPLE_PIODMA_TAG, piodma->tag),
	       piodma->engine + APPLE_PIODMA_REG_TAG);
	writel(FIELD_PREP(APPLE_PIODMA_POINTER_HI, upper_32_bits(descriptor)),
	       piodma->engine + APPLE_PIODMA_REG_DESCRIPTOR_HI);
	writel(lower_32_bits(descriptor),
	       piodma->engine + APPLE_PIODMA_REG_DESCRIPTOR_LO);
	writel(FIELD_PREP(APPLE_PIODMA_POINTER_HI, upper_32_bits(completion)),
	       piodma->engine + APPLE_PIODMA_REG_COMPLETION_HI);
	writel(lower_32_bits(completion),
	       piodma->engine + APPLE_PIODMA_REG_COMPLETION_LO);
	writel(APPLE_PIODMA_COMMAND_DESCRIPTOR | APPLE_PIODMA_COMMAND_IRQ |
	       APPLE_PIODMA_COMMAND_RUN,
	       piodma->engine + APPLE_PIODMA_REG_COMMAND);
}

static void apple_piodma_start_next_locked(struct apple_piodma *piodma)
{
	struct virt_dma_desc *vd;

	lockdep_assert_held(&piodma->vc.lock);

	if (piodma->active || piodma->halted)
		return;
	vd = vchan_next_desc(&piodma->vc);
	if (!vd)
		return;
	piodma->active = to_apple_piodma_desc(vd);
	apple_piodma_start_locked(piodma);
}

/* Stop the engine; vc.lock held. The reset work brings it back. */
static void apple_piodma_halt_locked(struct apple_piodma *piodma)
{
	lockdep_assert_held(&piodma->vc.lock);

	writel(0, piodma->engine + APPLE_PIODMA_REG_COMMAND);
	piodma->halted = true;
	piodma->stopping = true;
	mod_delayed_work(system_dfl_wq, &piodma->reset_work, 0);
}

/*
 * apple_piodma_hw_init() saw the engine stopped and idle; vc.lock held.
 * A request that failed is complete now that nothing copies it any more.
 */
static void apple_piodma_restart_locked(struct apple_piodma *piodma)
{
	lockdep_assert_held(&piodma->vc.lock);

	/* Any IRQ that sampled the engine before the reset is now stale. */
	WRITE_ONCE(piodma->generation, piodma->generation + 1);
	piodma->halted = false;
	piodma->stopping = false;
	if (piodma->failed) {
		vchan_cookie_complete(&piodma->failed->vd);
		piodma->failed = NULL;
	}
}

static bool apple_piodma_stopping(struct apple_piodma *piodma)
{
	unsigned long flags;
	bool stopping;

	spin_lock_irqsave(&piodma->vc.lock, flags);
	stopping = piodma->stopping;
	spin_unlock_irqrestore(&piodma->vc.lock, flags);

	return stopping;
}

static void apple_piodma_resume_queue_locked(struct apple_piodma *piodma)
{
	lockdep_assert_held(&piodma->vc.lock);

	/* A chunk cut off by suspend is copied again from the start. */
	if (piodma->active)
		apple_piodma_start_locked(piodma);
	else
		apple_piodma_start_next_locked(piodma);
}

static void apple_piodma_reset_work(struct work_struct *work)
{
	struct apple_piodma *piodma =
		container_of(to_delayed_work(work), struct apple_piodma,
			     reset_work);
	unsigned long flags;
	bool run;
	int ret;

	mutex_lock(&piodma->reset_lock);
	spin_lock_irqsave(&piodma->vc.lock, flags);
	run = piodma->halted && !piodma->suspended;
	spin_unlock_irqrestore(&piodma->vc.lock, flags);
	if (!run)
		goto out;

	ret = apple_piodma_hw_init(piodma);
	if (ret) {
		/* Stay halted, and keep what it may still copy, until it stops. */
		dev_err_ratelimited(piodma->dev,
				    "request engine did not restart: %d\n", ret);
		mod_delayed_work(system_dfl_wq, &piodma->reset_work,
				 msecs_to_jiffies(APPLE_PIODMA_RESET_RETRY_MS));
		goto out;
	}

	spin_lock_irqsave(&piodma->vc.lock, flags);
	if (!piodma->suspended) {
		apple_piodma_restart_locked(piodma);
		apple_piodma_resume_queue_locked(piodma);
	}
	spin_unlock_irqrestore(&piodma->vc.lock, flags);
out:
	mutex_unlock(&piodma->reset_lock);
}

static irqreturn_t apple_piodma_irq(int irq, void *data)
{
	struct apple_piodma *piodma = data;
	struct apple_piodma_desc *desc;
	unsigned int generation;
	unsigned long flags;
	u32 fabric, status, tag;
	bool error;

	generation = READ_ONCE(piodma->generation);
	fabric = readl(piodma->fabric + APPLE_PIODMA_FABRIC_REG_IRQ_STATUS);
	writel(fabric, piodma->fabric + APPLE_PIODMA_FABRIC_REG_IRQ_STATUS);
	status = readl(piodma->engine + APPLE_PIODMA_REG_IRQ_STATUS);
	writel(status, piodma->engine + APPLE_PIODMA_REG_IRQ_STATUS);
	if (!status)
		return fabric ? IRQ_HANDLED : IRQ_NONE;

	tag = FIELD_GET(APPLE_PIODMA_TAG,
			readl(piodma->engine + APPLE_PIODMA_REG_COMPLETED_TAG));
	error = (status & ~APPLE_PIODMA_IRQ_COMPLETION) ||
		!(status & APPLE_PIODMA_IRQ_COMPLETION);
	if (!error && apple_piodma_wait_idle(piodma))
		error = true;

	spin_lock_irqsave(&piodma->vc.lock, flags);
	desc = piodma->active;
	if (!desc || piodma->halted || generation != piodma->generation ||
	    (!error && tag != piodma->tag)) {
		/* Spurious, or left over from a terminated request. */
		spin_unlock_irqrestore(&piodma->vc.lock, flags);
		return IRQ_HANDLED;
	}

	if (error) {
		dev_err_ratelimited(piodma->dev,
				    "request failed: status %#x tag %u/%u\n",
				    status, tag, piodma->tag);
		desc->vd.tx_result.result = DMA_TRANS_ABORTED;
		desc->vd.tx_result.residue = desc->len - desc->done;
		/* The engine may still be copying it: complete it once stopped. */
		list_del(&desc->vd.node);
		piodma->active = NULL;
		piodma->failed = desc;
		apple_piodma_halt_locked(piodma);
		spin_unlock_irqrestore(&piodma->vc.lock, flags);
		return IRQ_HANDLED;
	}

	desc->done += piodma->chunk;
	if (desc->done < desc->len) {
		apple_piodma_start_locked(piodma);
		spin_unlock_irqrestore(&piodma->vc.lock, flags);
		return IRQ_HANDLED;
	}

	list_del(&desc->vd.node);
	piodma->active = NULL;
	vchan_cookie_complete(&desc->vd);
	apple_piodma_start_next_locked(piodma);
	spin_unlock_irqrestore(&piodma->vc.lock, flags);

	return IRQ_HANDLED;
}

static struct dma_async_tx_descriptor *
apple_piodma_prep_memcpy(struct dma_chan *chan, dma_addr_t dst,
			 dma_addr_t src, size_t len, unsigned long flags)
{
	struct apple_piodma *piodma = to_apple_piodma(chan);
	struct apple_piodma_desc *desc;
	u64 mask = piodma->dma_mask ?: APPLE_PIODMA_PACKET_MASK;
	dma_addr_t last;

	if (!len || !IS_ALIGNED(src | dst | len, APPLE_PIODMA_COPY_ALIGN) ||
	    check_add_overflow(src, len - 1, &last) ||
	    last > mask ||
	    check_add_overflow(dst, len - 1, &last) ||
	    last > mask)
		return NULL;

	desc = kzalloc_obj(*desc, GFP_NOWAIT);
	if (!desc)
		return NULL;
	desc->src = src;
	desc->dst = dst;
	desc->len = len;

	return vchan_tx_prep(&piodma->vc, &desc->vd, flags);
}

static void apple_piodma_issue_pending(struct dma_chan *chan)
{
	struct apple_piodma *piodma = to_apple_piodma(chan);
	unsigned long flags;

	spin_lock_irqsave(&piodma->vc.lock, flags);
	if (vchan_issue_pending(&piodma->vc))
		apple_piodma_start_next_locked(piodma);
	spin_unlock_irqrestore(&piodma->vc.lock, flags);
}

/* Callable from atomic context; device_synchronize waits for the stop. */
static int apple_piodma_terminate_all(struct dma_chan *chan)
{
	struct apple_piodma *piodma = to_apple_piodma(chan);
	unsigned long flags;
	LIST_HEAD(head);

	spin_lock_irqsave(&piodma->vc.lock, flags);
	/*
	 * Free only the requests the engine never saw: what it was given is
	 * freed by device_synchronize once the engine is seen stopped, so
	 * desc_terminated is left alone.
	 */
	if (piodma->active)
		list_del(&piodma->active->vd.node);
	list_splice_tail_init(&piodma->vc.desc_allocated, &head);
	list_splice_tail_init(&piodma->vc.desc_submitted, &head);
	list_splice_tail_init(&piodma->vc.desc_issued, &head);
	list_splice_tail_init(&piodma->vc.desc_completed, &head);
	if (piodma->active) {
		if (!piodma->suspended)
			apple_piodma_halt_locked(piodma);
		vchan_terminate_vdesc(&piodma->active->vd);
		piodma->active = NULL;
	}
	/* Its client is not called back. */
	if (piodma->failed) {
		vchan_terminate_vdesc(&piodma->failed->vd);
		piodma->failed = NULL;
	}
	spin_unlock_irqrestore(&piodma->vc.lock, flags);
	vchan_dma_desc_free_list(&piodma->vc, &head);

	return 0;
}

/*
 * Returns once the engine is seen stopped, so that the memory of every
 * request it was given may be freed. An engine that does not stop is told to
 * stop again every APPLE_PIODMA_RESET_RETRY_MS, for as long as it takes:
 * returning earlier would hand the client memory the engine may still write.
 */
static void apple_piodma_synchronize(struct dma_chan *chan)
{
	struct apple_piodma *piodma = to_apple_piodma(chan);
	bool warned = false;

	for (;;) {
		synchronize_irq(piodma->irq);
		flush_delayed_work(&piodma->reset_work);
		if (!apple_piodma_stopping(piodma))
			break;
		if (!warned) {
			dev_warn(piodma->dev,
				 "waiting for the request engine to stop\n");
			warned = true;
		}
		msleep(APPLE_PIODMA_RESET_RETRY_MS);
	}
	vchan_synchronize(&piodma->vc);
}

static int apple_piodma_alloc_chan_resources(struct dma_chan *chan)
{
	struct apple_piodma *piodma = to_apple_piodma(chan);
	int ret;

	if (piodma->allocated)
		return 0;

	ret = pm_runtime_resume_and_get(piodma->dev);
	if (ret < 0)
		return ret;
	/* Runtime resume configured the engine; this covers !CONFIG_PM. */
	if (!IS_ENABLED(CONFIG_PM)) {
		ret = apple_piodma_link_hold(piodma);
		if (ret) {
			pm_runtime_put_sync(piodma->dev);
			return ret;
		}
		ret = apple_piodma_hw_init(piodma);
		if (ret) {
			apple_piodma_link_release(piodma);
			pm_runtime_put_sync(piodma->dev);
			return ret;
		}
	}
	piodma->allocated = true;
	return 0;
}

static void apple_piodma_free_chan_resources(struct dma_chan *chan)
{
	struct apple_piodma *piodma = to_apple_piodma(chan);

	apple_piodma_terminate_all(chan);
	apple_piodma_synchronize(chan);
	vchan_free_chan_resources(&piodma->vc);
	if (piodma->allocated) {
		piodma->allocated = false;
		if (!IS_ENABLED(CONFIG_PM))
			apple_piodma_link_release(piodma);
		pm_runtime_mark_last_busy(piodma->dev);
		pm_runtime_put_autosuspend(piodma->dev);
	}
}

static void apple_piodma_desc_free(struct virt_dma_desc *vd)
{
	kfree(to_apple_piodma_desc(vd));
}

static int apple_piodma_runtime_resume(struct device *dev)
{
	struct apple_piodma *piodma = dev_get_drvdata(dev);
	unsigned long flags;
	int ret;

	mutex_lock(&piodma->reset_lock);

	ret = apple_piodma_link_hold(piodma);
	if (ret)
		goto out;

	ret = apple_piodma_hw_init(piodma);
	if (ret) {
		apple_piodma_link_release(piodma);
		goto out;
	}

	spin_lock_irqsave(&piodma->vc.lock, flags);
	piodma->suspended = false;
	apple_piodma_restart_locked(piodma);
	apple_piodma_resume_queue_locked(piodma);
	spin_unlock_irqrestore(&piodma->vc.lock, flags);

	if (piodma->irq > 0 && piodma->irq_disabled) {
		piodma->irq_disabled = false;
		enable_irq(piodma->irq);
	}
out:
	mutex_unlock(&piodma->reset_lock);
	return ret;
}

static int apple_piodma_runtime_suspend(struct device *dev)
{
	struct apple_piodma *piodma = dev_get_drvdata(dev);
	unsigned long flags;
	bool in_flight;
	int ret;

	/*
	 * Serialise with apple_piodma_reset_work() and mark suspended under
	 * reset_lock so a queued worker on system_dfl_wq cannot re-initialise
	 * the engine or restart the queue after we confirm idle and drop the
	 * PCIe L1SS hold. Keep piodma->active intact so resume (or timeout
	 * recovery) replays a cut-off chunk from the start.
	 */
	mutex_lock(&piodma->reset_lock);

	spin_lock_irqsave(&piodma->vc.lock, flags);
	in_flight = piodma->active || piodma->stopping;
	piodma->halted = true;
	writel(0, piodma->engine + APPLE_PIODMA_REG_COMMAND);
	spin_unlock_irqrestore(&piodma->vc.lock, flags);

	ret = apple_piodma_wait_idle(piodma);
	if (ret) {
		if (in_flight) {
			spin_lock_irqsave(&piodma->vc.lock, flags);
			piodma->stopping = true;
			spin_unlock_irqrestore(&piodma->vc.lock, flags);
		}
		mod_delayed_work(system_dfl_wq, &piodma->reset_work, 0);
		mutex_unlock(&piodma->reset_lock);
		return -EBUSY;
	}

	spin_lock_irqsave(&piodma->vc.lock, flags);
	piodma->stopping = false;
	piodma->suspended = true;
	spin_unlock_irqrestore(&piodma->vc.lock, flags);

	writel(0, piodma->engine + APPLE_PIODMA_REG_IRQ_ENABLE);
	apple_piodma_ack_irqs(piodma);
	if (piodma->irq > 0 && !piodma->irq_disabled) {
		disable_irq(piodma->irq);
		piodma->irq_disabled = true;
	}
	apple_piodma_link_release(piodma);
	mutex_unlock(&piodma->reset_lock);
	cancel_delayed_work_sync(&piodma->reset_work);
	return 0;
}

static int apple_piodma_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct iommu_domain *domain;
	struct apple_piodma *piodma;
	u64 pointer_last;
	u32 addr_bits;
	int ret;

	piodma = devm_kzalloc(dev, sizeof(*piodma), GFP_KERNEL);
	if (!piodma)
		return -ENOMEM;
	piodma->dev = dev;
	piodma->engine = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(piodma->engine))
		return PTR_ERR(piodma->engine);
	piodma->fabric = devm_platform_ioremap_resource(pdev, 2);
	if (IS_ERR(piodma->fabric))
		return PTR_ERR(piodma->fabric);
	piodma->irq = platform_get_irq(pdev, 0);
	if (piodma->irq < 0)
		return piodma->irq;

	ret = apple_piodma_parse_addr_bits(dev, &addr_bits);
	if (ret)
		return dev_err_probe(dev, ret, "invalid apple,address-bits\n");
	/*
	 * The 4-word packet carries 36-bit source and destination addresses
	 * even when the engine pointer registers are wider (up to 42 bits).
	 */
	piodma->dma_mask = min_t(u64, DMA_BIT_MASK(addr_bits),
				 APPLE_PIODMA_PACKET_MASK);

	domain = iommu_get_domain_for_dev(dev);
	/* OF can fall back to direct DMA when the DART rejects a stream. */
	if (of_property_present(dev->of_node, "iommus") &&
	    (!domain || !iommu_is_dma_domain(domain) || !use_dma_iommu(dev))) {
		dev_info(dev, "no DMA translation for the PIODMA stream\n");
		return -ENODEV;
	}

	if (domain) {
		ret = apple_piodma_validate_aperture(domain->geometry.force_aperture,
						     domain->geometry.aperture_start,
						     domain->geometry.aperture_end,
						     piodma->dma_mask);
		if (ret) {
			dev_info(dev,
				 "IOMMU aperture [%pad-%pad] exceeds %u-bit packet reach (hw %u-bit)\n",
				 &domain->geometry.aperture_start,
				 &domain->geometry.aperture_end,
				 APPLE_PIODMA_PACKET_BITS, addr_bits);
			return ret;
		}
	}

	ret = apple_piodma_prep_pcie_host(piodma);
	if (ret)
		return dev_err_probe(dev, ret, "failed to acquire PCIe host\n");

	ret = dma_set_mask_and_coherent(dev, piodma->dma_mask);
	if (ret)
		return ret;
	piodma->slot = dmam_alloc_coherent(dev, APPLE_PIODMA_ARENA_SIZE,
					   &piodma->slot_dma, GFP_KERNEL);
	if (!piodma->slot)
		return -ENOMEM;
	if (!IS_ALIGNED(piodma->slot_dma, APPLE_PIODMA_ARENA_SIZE) ||
	    check_add_overflow((u64)piodma->slot_dma,
			       APPLE_PIODMA_ARENA_SIZE - 1, &pointer_last) ||
	    pointer_last > piodma->dma_mask)
		return -ERANGE;

	ret = devm_mutex_init(dev, &piodma->reset_lock);
	if (ret)
		return ret;
	INIT_DELAYED_WORK(&piodma->reset_work, apple_piodma_reset_work);
	/* Start halted: runtime resume configures the engine. */
	piodma->halted = true;

	piodma->vc.desc_free = apple_piodma_desc_free;
	piodma->dma.dev = dev;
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
	piodma->dma.directions = BIT(DMA_MEM_TO_MEM);
	piodma->dma.copy_align = DMAENGINE_ALIGN_4_BYTES;
	piodma->dma.residue_granularity = DMA_RESIDUE_GRANULARITY_DESCRIPTOR;
	vchan_init(&piodma->vc, &piodma->dma);

	/* The handler takes vc.lock, so it is only installed after vchan_init. */
	ret = devm_request_threaded_irq(dev, piodma->irq, NULL,
					apple_piodma_irq, IRQF_ONESHOT,
					dev_name(dev), piodma);
	if (ret)
		goto err_tasklet;

	platform_set_drvdata(pdev, piodma);
	pm_runtime_set_autosuspend_delay(dev, 100);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_enable(dev);

	ret = dma_async_device_register(&piodma->dma);
	if (ret) {
		pm_runtime_disable(dev);
		pm_runtime_dont_use_autosuspend(dev);
		devm_free_irq(dev, piodma->irq, piodma);
		cancel_delayed_work_sync(&piodma->reset_work);
		goto err_tasklet;
	}

	device_enable_async_suspend(dev);
	dev_dbg(dev, "registered memory-copy DMA channel\n");
	return 0;

err_tasklet:
	tasklet_kill(&piodma->vc.task);
	return ret;
}

static void apple_piodma_remove(struct platform_device *pdev)
{
	struct apple_piodma *piodma = platform_get_drvdata(pdev);
	int ret;

	ret = pm_runtime_resume_and_get(&pdev->dev);
	dma_async_device_unregister(&piodma->dma);
	if (piodma->allocated)
		apple_piodma_free_chan_resources(&piodma->vc.chan);
	pm_runtime_disable(&pdev->dev);
	pm_runtime_dont_use_autosuspend(&pdev->dev);
	if (piodma->irq > 0)
		devm_free_irq(&pdev->dev, piodma->irq, piodma);
	cancel_delayed_work_sync(&piodma->reset_work);
	if (ret >= 0) {
		writel(0, piodma->engine + APPLE_PIODMA_REG_IRQ_ENABLE);
		apple_piodma_ack_irqs(piodma);
	}
	apple_piodma_link_release(piodma);
	if (ret >= 0)
		pm_runtime_put_noidle(&pdev->dev);
	pm_runtime_set_suspended(&pdev->dev);
	tasklet_kill(&piodma->vc.task);
}

/*
 * Bind only to native PCIe PIODMA engines. Tunneled PCIe-C PIODMA engines
 * ("apple,pciec-piodma") live under USB4 PCIe tunnels whose port clock is
 * stopped before ACIO depopulates its children, and require tunnel-side
 * bring-up that this driver does not implement yet; binding them causes
 * driver-core runtime resume during unbind/teardown to fault in hw_init.
 */
static const struct of_device_id apple_piodma_of_match[] = {
	{ .compatible = "apple,pcie-piodma" },
	{ }
};
MODULE_DEVICE_TABLE(of, apple_piodma_of_match);

static const struct dev_pm_ops apple_piodma_pm_ops = {
	SYSTEM_SLEEP_PM_OPS(pm_runtime_force_suspend, pm_runtime_force_resume)
	RUNTIME_PM_OPS(apple_piodma_runtime_suspend,
		       apple_piodma_runtime_resume, NULL)
};

static struct platform_driver apple_piodma_driver = {
	.probe = apple_piodma_probe,
	.remove = apple_piodma_remove,
	.driver = {
		.name = "apple-piodma",
		.of_match_table = apple_piodma_of_match,
		.pm = pm_ptr(&apple_piodma_pm_ops),
	},
};
module_platform_driver(apple_piodma_driver);

#if IS_ENABLED(CONFIG_APPLE_PIODMA_KUNIT_TEST)
#include "apple-piodma-test.c"
#endif

MODULE_DESCRIPTION("Apple PCIe PIODMA engine driver");
MODULE_LICENSE("GPL");
