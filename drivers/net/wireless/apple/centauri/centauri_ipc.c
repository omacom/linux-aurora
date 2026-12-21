// SPDX-License-Identifier: GPL-2.0-only
/* Apple N1 Control and Alpha ACIPC bootstrap and DMA resource management. */
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/list.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/sizes.h>
#include <linux/unaligned.h>
#include "centauri.h"

struct cen_buffer {
	struct list_head list;
	struct device *dev;
	void *cpu;
	dma_addr_t dma;
	size_t size;
};

struct cen_context {
	struct cen_buffer *buffer, *messages;
	u32 index[4], mtr, mcr;
	u16 tr_count, cr_count, message_head;
};

struct centauri_ipc {
	struct list_head buffers;
	struct pci_dev *function[3];
	void __iomem *bar[3];
	bool enabled[3];
	struct cen_context control, alpha;
	struct cen_buffer *secondary, *window, *cchi_rx, *cchi_tx, *debug_rx;
	struct cen_buffer *alpha_log;
	struct cen_buffer *msi[3];
	unsigned int vectors[3];
	/* Function 0 holding another function's vectors: what that function's devres frees. */
	struct centauri_vector_ref {
		struct centauri *c;
		unsigned int function;
	} vector_ref[3];
	u16 cchi_head, cchi_tail;
};

/* Each function has its own IOMMU stream on the J873 (RID2SID entries 1, 2, 3 and separate DART
 * domains), so a buffer a function's firmware reads or writes has to be mapped through that
 * function's own struct device. Function 0 is the Control firmware, 1 Alpha (Wi-Fi), 2 Beta.
 */
static struct cen_buffer *buffer_alloc(struct centauri *c, unsigned int function, size_t size)
{
	struct cen_buffer *buffer = kzalloc(sizeof(*buffer), GFP_KERNEL);
	struct pci_dev *owner = function ? c->ipc->function[function] : c->pdev;

	if (!buffer)
		return NULL;
	if (!owner) {
		kfree(buffer);
		return NULL;
	}
	buffer->dev = &owner->dev;
	buffer->size = PAGE_ALIGN(size);
	buffer->cpu = dma_alloc_coherent(buffer->dev, buffer->size, &buffer->dma, GFP_KERNEL);
	if (!buffer->cpu) {
		kfree(buffer);
		return NULL;
	}
	memset(buffer->cpu, 0, buffer->size);
	dev_dbg(&c->pdev->dev, "dma buffer fn%u %#llx..%#llx (%zu bytes)\n", function,
		(u64)buffer->dma, (u64)buffer->dma + buffer->size, buffer->size);
	list_add_tail(&buffer->list, &c->ipc->buffers);
	return buffer;
}

static int ftab_entry(const void *image, size_t size, const char tag[4],
		     u32 *offset, u32 *length, bool sparse)
{
	u32 count, i, off, len;
	const u8 *table = image;

	if (size < 0x30 || memcmp(table + 0x24, "ftab", 4))
		return -EINVAL;
	count = get_unaligned_le32(table + 0x28);
	if (!count || count > 256 || 0x30 + count * 16 > size)
		return -EINVAL;
	for (i = 0; i < count; i++) {
		const u8 *entry = table + 0x30 + 16 * i;

		if (memcmp(entry, tag, 4))
			continue;
		off = get_unaligned_le32(entry + 4);
		len = get_unaligned_le32(entry + 8);
		if (off < 0x30 + count * 16 || !len || (u64)off + len > (sparse ? SZ_64M : size))
			return -EINVAL;
		*offset = off;
		*length = len;
		return 0;
	}
	return -ENOENT;
}

/* The native secondary FTAB reserves a bounded "cras" region. Capture it
 * after a firmware abort; these private diagnostics may contain device data.
 */
static ssize_t firmware_crash_read(struct file *file, char __user *buffer,
				   size_t count, loff_t *pos)
{
	struct centauri *c = file->private_data;
	struct cen_buffer *secondary;
	u32 offset, length;
	ssize_t ret;

	mutex_lock(&c->boot_lock);
	if (!c->ipc || !c->ipc->secondary) {
		ret = -ENODEV;
		goto unlock;
	}
	secondary = c->ipc->secondary;
	ret = ftab_entry(secondary->cpu, secondary->size, "cras", &offset, &length, false);
	if (ret)
		goto unlock;
	dma_rmb();
	ret = simple_read_from_buffer(buffer, count, pos, secondary->cpu + offset, length);
unlock:
	mutex_unlock(&c->boot_lock);
	return ret;
}

static const struct file_operations firmware_crash_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.read = firmware_crash_read,
	.llseek = default_llseek,
};

/* Replace *@saved with a copy of @len bytes at @src; false without memory. */
static bool centauri_keep(void **saved, u32 *saved_len, const void *src, u32 len)
{
	void *copy = kvmalloc(len, GFP_KERNEL);

	if (!copy)
		return false;
	dma_rmb();
	memcpy(copy, src, len);
	kvfree(*saved);
	*saved = copy;
	*saved_len = len;
	return true;
}

/*
 * A restart frees the secondary memory and the Alpha DRAM log, and with them
 * the crash region and the log of the firmware that stopped. Keep copies,
 * read through "firmware_crash_saved" and "firmware_log_saved". Called with
 * boot_lock held, before the restart frees anything.
 */
void centauri_save_crash(struct centauri *c)
{
	struct cen_buffer *secondary, *log;
	u32 offset, length;

	lockdep_assert_held(&c->boot_lock);
	if (!c->ipc)
		return;
	secondary = c->ipc->secondary;
	if (secondary &&
	    !ftab_entry(secondary->cpu, secondary->size, "cras", &offset, &length, false) &&
	    centauri_keep(&c->crash_saved, &c->crash_saved_len, secondary->cpu + offset, length))
		dev_info(&c->pdev->dev, "recovery: kept the firmware crash region (%u bytes%s)\n",
			 length, memchr_inv(c->crash_saved, 0, length) ? "" : ", all zero");
	/* Only a log the firmware set up: its header starts with version 0x201 */
	log = c->ipc->alpha_log;
	if (log && get_unaligned_le16(log->cpu) == 0x201 &&
	    centauri_keep(&c->log_saved, &c->log_saved_len, log->cpu, log->size))
		dev_info(&c->pdev->dev,
			 "recovery: kept the firmware log (%u bytes, consumer %u producer %u)\n",
			 c->log_saved_len, get_unaligned_le32(c->log_saved + 0x10),
			 get_unaligned_le32(c->log_saved + 0xb0));
}

static ssize_t firmware_crash_saved_read(struct file *file, char __user *buffer,
					 size_t count, loff_t *pos)
{
	struct centauri *c = file->private_data;
	ssize_t ret;

	mutex_lock(&c->boot_lock);
	ret = c->crash_saved ?
	      simple_read_from_buffer(buffer, count, pos, c->crash_saved,
				      c->crash_saved_len) : -ENODATA;
	mutex_unlock(&c->boot_lock);
	return ret;
}

static const struct file_operations firmware_crash_saved_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.read = firmware_crash_saved_read,
	.llseek = default_llseek,
};

static ssize_t firmware_log_saved_read(struct file *file, char __user *buffer,
				       size_t count, loff_t *pos)
{
	struct centauri *c = file->private_data;
	ssize_t ret;

	mutex_lock(&c->boot_lock);
	ret = c->log_saved ?
	      simple_read_from_buffer(buffer, count, pos, c->log_saved,
				      c->log_saved_len) : -ENODATA;
	mutex_unlock(&c->boot_lock);
	return ret;
}

static const struct file_operations firmware_log_saved_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.read = firmware_log_saved_read,
	.llseek = default_llseek,
};

static int secondary_init(struct centauri *c)
{
	u32 offset, length, count, i, required;
	const u8 *seed;
	int ret;

	ret = ftab_entry(c->firmware, c->firmware_size, "2ftb", &offset, &length, false);
	if (ret)
		return ret;
	seed = c->firmware + offset;
	if (length < 0x30 || memcmp(seed + 0x24, "ftab", 4))
		return -EINVAL;
	count = get_unaligned_le32(seed + 0x28);
	if (!count || count > 256 || 0x30 + 16 * count != length)
		return -EINVAL;
	required = length;
	for (i = 0; i < count; i++) {
		u64 end = (u64)get_unaligned_le32(seed + 0x34 + i * 16) +
			  get_unaligned_le32(seed + 0x38 + i * 16);

		if (end > SZ_64M)
			return -EINVAL;
		required = max_t(u32, required, end);
	}
	c->ipc->secondary = buffer_alloc(c, 0, required);
	if (!c->ipc->secondary)
		return -ENOMEM;
	memcpy(c->ipc->secondary->cpu, seed, length);
	dma_wmb();
	pci_write_config_dword(c->pdev, 0xf88, lower_32_bits(c->ipc->secondary->dma));
	pci_write_config_dword(c->pdev, 0xf8c, upper_32_bits(c->ipc->secondary->dma));
	pci_write_config_dword(c->pdev, 0xf90, required);
	dev_info(&c->pdev->dev, "secondary memory: seed=%u required=%u\n", length, required);
	/*
	 * Created once and kept across restarts: its reader looks up c->ipc under boot_lock,
	 * and removing it here, under boot_lock, would wait for a reader blocked on that lock.
	 */
	if (!c->crash_file)
		c->crash_file = debugfs_create_file("firmware_crash", 0400, c->debug, c,
						    &firmware_crash_fops);
	if (!c->crash_saved_file)
		c->crash_saved_file = debugfs_create_file("firmware_crash_saved", 0400,
							  c->debug, c,
							  &firmware_crash_saved_fops);
	if (!c->log_saved_file)
		c->log_saved_file = debugfs_create_file("firmware_log_saved", 0400,
							c->debug, c,
							&firmware_log_saved_fops);
	return 0;
}

static int context_init(struct centauri *c, unsigned int function, struct cen_context *ctx,
			u16 tr, u16 cr, dma_addr_t scratch, size_t scratch_size)
{
	u8 *header;
	dma_addr_t dma;
	int i;

	ctx->buffer = buffer_alloc(c, function, SZ_32K);
	ctx->messages = buffer_alloc(c, function, SZ_16K);
	if (!ctx->buffer || !ctx->messages)
		return -ENOMEM;
	ctx->tr_count = tr;
	ctx->cr_count = cr;
	ctx->index[0] = 0x78;
	ctx->index[1] = ctx->index[0] + cr * 2;
	ctx->index[2] = ctx->index[1] + tr * 2;
	ctx->index[3] = ctx->index[2] + cr * 2;
	ctx->mtr = ALIGN(ctx->index[3] + tr * 2, tr == 192 ? 16 : 2);
	ctx->mcr = ALIGN(ctx->mtr + 256, 4);
	header = ctx->buffer->cpu;
	dma = ctx->buffer->dma;
	put_unaligned_le16(768, header);
	put_unaligned_le16(0x68, header + 2);
	put_unaligned_le64(dma + 0x68, header + 8);
	for (i = 0; i < 4; i++)
		put_unaligned_le64(dma + ctx->index[i], header + 0x10 + 8 * i);
	put_unaligned_le16(cr, header + 0x30);
	put_unaligned_le16(tr, header + 0x32);
	put_unaligned_le64(dma + ctx->mcr, header + 0x34);
	put_unaligned_le64(dma + ctx->mtr, header + 0x3c);
	put_unaligned_le16(16, header + 0x44);
	put_unaligned_le16(16, header + 0x46);
	put_unaligned_le64(scratch ?: dma + ALIGN(ctx->mcr + 256, 8), header + 0x58);
	put_unaligned_le64(scratch_size, header + 0x60);
	dma_wmb();
	return 0;
}

static int handshake(void __iomem *bar, struct cen_context *ctx,
		     u32 status, u32 address, u32 control)
{
	u32 value;
	int ret;

	writel(1, bar + control);
	ret = readl_poll_timeout(bar + status, value, value == 1, 100, 2000000);
	if (ret)
		return ret;
	writel(lower_32_bits(ctx->buffer->dma), bar + address);
	writel(upper_32_bits(ctx->buffer->dma), bar + address + 4);
	dma_wmb();
	writel(2, bar + control);
	return readl_poll_timeout(bar + status, value, value == 2, 100, 2000000);
}

static int message(struct cen_context *ctx, void __iomem *doorbell,
		   const void *payload, size_t length)
{
	u16 head = ctx->message_head;
	u8 *descriptor;
	__le16 tail;
	int ret;

	if (head >= 15 || !length || length > 512)
		return -ENOSPC;
	memcpy(ctx->messages->cpu + 512 * (head + 1), payload, length);
	descriptor = ctx->buffer->cpu + ctx->mtr + head * 16;
	put_unaligned_le32(1 | (length << 8), descriptor);
	put_unaligned_le64(ctx->messages->dma + 512 * (head + 1), descriptor + 4);
	put_unaligned_le32(head + 1, descriptor + 12);
	dma_wmb();
	writel(head + 1, doorbell);
	ret = read_poll_timeout(READ_ONCE, tail, le16_to_cpu(tail) == head + 1,
		100, 1200000, false, *(__le16 *)(ctx->buffer->cpu + ctx->index[1]));
	dma_rmb();
	ctx->message_head++;
	return ret;
}

static int open_transfer(struct centauri *c, u16 id, struct cen_buffer *buffer,
			 u16 footer)
{
	u8 msg[0x34] = { 1 };
	u32 words = footer >> 2, shift = min_t(u32, __ffs(words), 4);

	msg[2] = words >> shift;
	msg[3] = shift << 4;
	put_unaligned_le16(id, msg + 4);
	put_unaligned_le64(buffer->dma, msg + 8);
	put_unaligned_le64(~0ULL, msg + 0x10);
	put_unaligned_le16(16, msg + 0x18);
	put_unaligned_le16(0xffff, msg + 0x1a);
	put_unaligned_le16(id, msg + 0x1c);
	put_unaligned_le16(0x40, msg + 0x1e);
	return message(&c->ipc->control, c->bar + 0x9000, msg, sizeof(msg));
}

static int cchi_init(struct centauri *c)
{
	struct centauri_ipc *ipc = c->ipc;
	u8 config[4] = {9, 0, 0xff, 0xff}, *entry;
	__le16 tail;
	int i, ret;

	ipc->cchi_rx = buffer_alloc(c, 0, SZ_32K);
	ipc->cchi_tx = buffer_alloc(c, 0, SZ_32K);
	ipc->debug_rx = buffer_alloc(c, 0, SZ_16K);
	if (!ipc->cchi_rx || !ipc->cchi_tx || !ipc->debug_rx)
		return -ENOMEM;
	ret = message(&ipc->control, c->bar + 0x9000, config, sizeof(config));
	if (ret)
		return ret;
	ret = open_transfer(c, 4, ipc->cchi_rx, 1024);
	if (!ret)
		ret = open_transfer(c, 3, ipc->cchi_tx, 1024);
	if (!ret)
		ret = open_transfer(c, 5, ipc->debug_rx, 256);
	if (ret)
		return ret;
	for (i = 0; i < 15; i++) {
		entry = ipc->cchi_rx->cpu + i * 1040;
		put_unaligned_le32(1 | (1024 << 8), entry);
		put_unaligned_le32(i + 1, entry + 12);
		entry = ipc->debug_rx->cpu + i * 272;
		put_unaligned_le32(1 | (256 << 8), entry);
		put_unaligned_le32(i + 1, entry + 12);
	}
	dma_wmb();
	writel(15, c->bar + 0x9010);
	writel(15, c->bar + 0x9014);
	entry = ipc->cchi_tx->cpu;
	put_unaligned_le32(1 | (64 << 8), entry);
	put_unaligned_le32(1, entry + 12);
	put_unaligned_le16(64, entry + 16); /* CCHI gid 0, oid 0, seq 0 hello. */
	dma_wmb();
	writel(1, c->bar + 0x900c);
	ret = read_poll_timeout(READ_ONCE, tail, le16_to_cpu(tail) != 0,
		100, 2000000, false,
		*(__le16 *)(ipc->control.buffer->cpu + ipc->control.index[1] + 4 * 2));
	dma_rmb();
	if (ret)
		return ret;
	entry = ipc->cchi_rx->cpu;
	if ((get_unaligned_le32(entry) >> 8) < 8 || entry[18] || entry[19])
		return -EPROTO;
	ipc->cchi_head = ipc->cchi_tail = 1;
	dev_info(&c->pdev->dev, "Control CCHI hello response received\n");
	return 0;
}

static int memswap_handoff(struct centauri *c, unsigned int function, const char tag[4])
{
	struct cen_buffer *secondary = c->ipc->secondary, *working;
	u32 offset, size;
	int ret;

	ret = ftab_entry(secondary->cpu, secondary->size, tag, &offset, &size, false);
	if (ret)
		return ret;
	working = buffer_alloc(c, function, size);
	if (!working)
		return -ENOMEM;
	dma_rmb();
	memcpy(working->cpu, secondary->cpu + offset, size);
	dma_wmb();
	pci_write_config_dword(c->ipc->function[function], 0xf88, lower_32_bits(working->dma));
	pci_write_config_dword(c->ipc->function[function], 0xf8c, upper_32_bits(working->dma));
	pci_write_config_dword(c->ipc->function[function], 0xf90, size);
	dev_info(&c->pdev->dev, "memswap function %u: %.4s %u bytes\n", function, tag, size);
	return 0;
}

static irqreturn_t function_irq(int irq, void *data)
{
	centauri_wifi_kick(data);
	return IRQ_HANDLED;
}

static irqreturn_t alpha_irq(int irq, void *data)
{
	struct centauri *c = data;

	if (READ_ONCE(c->wowlan_irq_wake)) {
		dev_dbg_ratelimited(&c->pdev->dev,
				    "WoWLAN: Alpha MSI irq=%d woke host\n", irq);
		pm_wakeup_hard_event(&c->pdev->dev);
	}
	centauri_wifi_kick(c);
	return IRQ_HANDLED;
}

/* Real MSIs need an MSI controller on the port (pcie-apple, pcie-apple-msi). The data rings
 * name Alpha vectors 3 and 8, so a function gets all 16 vectors or none; one that gets none
 * keeps the DMA mailbox below (polled). Alpha asks first: on the J873 the 10GbE NIC shares
 * the controller's 32 vectors and only one block of 16 is left.
 */
/*
 * The handlers on another function's vectors go before that function's devres frees the
 * vectors (pcim): removing the PCIe host removes function 1 first, which freed its MSIs
 * under function 0's handlers ("removing non-empty directory 'irq/96', leaking at least
 * 'centauri'", J815 radio host unbind) and left function 0 freeing IRQs that were gone.
 */
static void release_foreign_vectors(void *data)
{
	struct centauri_vector_ref *ref = data;
	struct centauri_ipc *ipc = ref->c->ipc;
	struct pci_dev *pdev = ipc->function[ref->function];

	while (ipc->vectors[ref->function])
		free_irq(pci_irq_vector(pdev, --ipc->vectors[ref->function]), ref->c);
}

static int request_vectors(struct centauri *c, unsigned int function)
{
	struct pci_dev *pdev = c->ipc->function[function];
	int count, i, ret;

	count = pci_alloc_irq_vectors(pdev, 16, 16, PCI_IRQ_MSI);
	if (count < 0)
		return count;
	for (i = 0; i < count; i++) {
		ret = request_irq(pci_irq_vector(pdev, i),
				  function == 1 ? alpha_irq : function_irq,
				  0, "centauri", c);
		if (ret) {
			while (i--)
				free_irq(pci_irq_vector(pdev, i), c);
			pci_free_irq_vectors(pdev);
			return ret;
		}
	}
	c->ipc->vectors[function] = count;
	if (pdev != c->pdev) {
		c->ipc->vector_ref[function].c = c;
		c->ipc->vector_ref[function].function = function;
		ret = devm_add_action(&pdev->dev, release_foreign_vectors,
				      &c->ipc->vector_ref[function]);
		if (ret) {
			release_foreign_vectors(&c->ipc->vector_ref[function]);
			pci_free_irq_vectors(pdev);
			return ret;
		}
	}
	return 0;
}

static void free_vectors(struct centauri *c, unsigned int function)
{
	struct pci_dev *pdev = c->ipc->function[function];

	if (pdev != c->pdev)
		devm_remove_action(&pdev->dev, release_foreign_vectors,
				   &c->ipc->vector_ref[function]);
	while (c->ipc->vectors[function])
		free_irq(pci_irq_vector(pdev, --c->ipc->vectors[function]), c);
	pci_free_irq_vectors(pdev);
}

static int enumerate_functions(struct centauri *c)
{
	struct centauri_ipc *ipc = c->ipc;
	u16 control;
	int i, cap, ret;
	dma_addr_t msi;

	pci_lock_rescan_remove();
	/* The ROM personality was single-function; boot exposes Alpha and Beta. */
	c->pdev->multifunction = 1;
	pci_rescan_bus(c->pdev->bus);
	pci_unlock_rescan_remove();
	for (i = 2; i >= 0; i--) {
		ipc->function[i] = pci_get_domain_bus_and_slot(pci_domain_nr(c->pdev->bus),
				c->pdev->bus->number, PCI_DEVFN(0, i));
		if (!ipc->function[i] || ipc->function[i]->vendor != PCI_VENDOR_ID_APPLE ||
		    (i && ipc->function[i]->device != 0x1901 + i))
			return -ENODEV;
		if (!(pci_resource_flags(ipc->function[i], 0) & IORESOURCE_MEM))
			return -ENODEV;
		if (i) {
			device_lock(&ipc->function[i]->dev);
			ret = pci_enable_device_mem(ipc->function[i]);
			device_unlock(&ipc->function[i]->dev);
			if (ret)
				return ret;
			ipc->enabled[i] = true;
		}
		ipc->bar[i] = pci_iomap(ipc->function[i], 0, 0);
		if (!ipc->bar[i])
			return -ENOMEM;
		cap = pci_find_capability(ipc->function[i], PCI_CAP_ID_MSI);
		if (!cap)
			return -ENODEV;
		pci_read_config_word(ipc->function[i], cap + PCI_MSI_FLAGS, &control);
		if (!(control & PCI_MSI_FLAGS_64BIT))
			return -EOPNOTSUPP;
		if (i < 2 && !request_vectors(c, i)) {
			dev_info(&c->pdev->dev, "function %d: %u MSIs\n", i, ipc->vectors[i]);
			pci_set_master(ipc->function[i]);
			continue;
		}
		if (i) {
			ipc->msi[i] = buffer_alloc(c, i, SZ_16K);
			if (!ipc->msi[i])
				return -ENOMEM;
		}
		msi = i ? ipc->msi[i]->dma : c->msi_dma;
		pci_write_config_dword(ipc->function[i], cap + PCI_MSI_ADDRESS_LO,
				       lower_32_bits(msi));
		pci_write_config_dword(ipc->function[i], cap + PCI_MSI_ADDRESS_HI,
				       upper_32_bits(msi));
		pci_write_config_word(ipc->function[i], cap + PCI_MSI_DATA_64, 0xa5a0 + 0x100 * i);
		pci_write_config_word(ipc->function[i], cap + PCI_MSI_FLAGS,
			(control & ~PCI_MSI_FLAGS_QSIZE) | (5 << 4) | PCI_MSI_FLAGS_ENABLE);
		pci_set_master(ipc->function[i]);
	}
	return 0;
}

int centauri_start_ipc(struct centauri *c)
{
	struct centauri_ipc *ipc;
	u32 stage;
	int ret;

	if (!c->firmware || !c->link_ready || c->ipc || readl(c->bar + 0x8000) != 1)
		return -EBUSY;
	ipc = kzalloc(sizeof(*ipc), GFP_KERNEL);
	if (!ipc)
		return -ENOMEM;
	INIT_LIST_HEAD(&ipc->buffers);
	c->ipc = ipc;
	ret = enumerate_functions(c);
	if (ret)
		goto failed;
	ret = secondary_init(c);
	if (ret)
		goto failed;
	ret = context_init(c, 0, &ipc->control, 13, 1, 0, 0);
	if (ret)
		goto failed;
	writel(lower_32_bits(c->descriptor_dma), c->bar + 0x8044);
	writel(upper_32_bits(c->descriptor_dma), c->bar + 0x8048);
	writel(0x20, c->bar + 0x804c);
	writel(0x62746632, c->bar + 0x8074); /* 2ftb */
	dma_wmb();
	writel(1, c->bar + 0x9070);
	ret = readl_poll_timeout(c->bar + 0x8000, stage, stage == 2 || stage == 3, 100, 3000000);
	if (ret || stage != 2) {
		ret = ret ?: -EIO;
		goto failed;
	}
	dev_info(&c->pdev->dev, "Control firmware reached OS stage\n");
	ret = handshake(c->bar, &ipc->control, 0x8050, 0x8054, 0x907c);
	if (ret)
		goto failed;
	dev_info(&c->pdev->dev, "Control IPC handshake complete\n");
	ret = memswap_handoff(c, 0, "mswc");
	if (!ret)
		ret = memswap_handoff(c, 2, "mswb");
	if (!ret)
		ret = memswap_handoff(c, 1, "msww");
	if (ret)
		goto failed;
	ret = cchi_init(c);
	if (ret)
		goto failed;
	ret = readl_poll_timeout(ipc->bar[1] + 8, stage, stage == 2 || stage == 3, 100, 2000000);
	if (ret || stage != 2) {
		ret = ret ?: -EIO;
		goto failed;
	}
	ipc->window = buffer_alloc(c, 1, SZ_16M);
	if (!ipc->window) {
		ret = -ENOMEM;
		goto failed;
	}
	ret = context_init(c, 1, &ipc->alpha, 192, 234,
			   ipc->window->dma + CEN_ALPHA_SCRATCH_OFFSET,
			   CEN_ALPHA_SCRATCH_SIZE);
	if (ret)
		goto failed;
	writel(lower_32_bits(ipc->window->dma), ipc->bar[1] + 0x18);
	writel(upper_32_bits(ipc->window->dma), ipc->bar[1] + 0x1c);
	writel(SZ_16M, ipc->bar[1] + 0x20);
	ret = handshake(ipc->bar[1], &ipc->alpha, 0xc, 0x10, 0x1028);
	if (ret)
		goto failed;
	dev_info(&c->pdev->dev, "Alpha Wi-Fi firmware running; IPC handshake complete\n");
	return centauri_wifi_register(c);
failed:
	dev_err(&c->pdev->dev, "IPC bootstrap failed: %d (Control stage=%#x)\n",
		ret, readl(c->bar + 0x8000));
	/* Published DMA stays pinned until every function is stopped at removal. */
	return ret;
}

/*
 * Whether Beta's (Bluetooth's) firmware runs with its IPC still unowned: the state
 * btcentauri needs to take function 2. Called with the boot lock held.
 */
bool centauri_beta_running(struct centauri *c)
{
	struct centauri_ipc *ipc = c->ipc;

	if (!ipc || !ipc->enabled[2] || !ipc->bar[2])
		return false;
	return readl(ipc->bar[2] + 0x18) == 2 && !readl(ipc->bar[2]);
}

/*
 * Clearing Bus Master stops new requests only. The read back of the command
 * register returns after the function's earlier posted writes, and the wait
 * covers its requests still in flight.
 */
bool centauri_stop_dma(struct pci_dev *pdev)
{
	u16 command;

	pci_clear_master(pdev);
	if (pci_read_config_word(pdev, PCI_COMMAND, &command) ||
	    (command & PCI_COMMAND_MASTER))
		return false;
	return pci_wait_for_pending_transaction(pdev);
}

/* Wait for any running function_irq() handlers to finish after c->wifi is cleared. */
void centauri_sync_irqs(struct centauri *c)
{
	struct centauri_ipc *ipc = c->ipc;
	int i, v;

	if (!ipc)
		return;
	for (i = 0; i < 3; i++) {
		int count = READ_ONCE(ipc->vectors[i]);

		if (!ipc->function[i])
			continue;
		for (v = 0; v < count; v++)
			synchronize_irq(pci_irq_vector(ipc->function[i], v));
	}
}

/*
 * Stop the IPC's interrupts and every function's DMA. Returns false if a
 * function's DMA could not be stopped; a later call (a retried restart, or
 * removal) tries again.
 */
bool centauri_stop_ipc(struct centauri *c)
{
	struct centauri_ipc *ipc = c->ipc;
	bool stopped = true;
	int i, cap;
	u16 control;

	if (!ipc)
		return true;
	for (i = 0; i < 3; i++)
		if (ipc->vectors[i])
			free_vectors(c, i);
	centauri_wifi_unregister(c);
	for (i = 0; i < 3; i++) {
		if (!ipc->function[i])
			continue;
		cap = pci_find_capability(ipc->function[i], PCI_CAP_ID_MSI);
		if (cap) {
			pci_read_config_word(ipc->function[i], cap + PCI_MSI_FLAGS, &control);
			pci_write_config_word(ipc->function[i], cap + PCI_MSI_FLAGS,
				control & ~PCI_MSI_FLAGS_ENABLE);
		}
		pci_clear_master(ipc->function[i]);
	}
	for (i = 0; i < 3; i++)
		if (ipc->function[i] && !centauri_stop_dma(ipc->function[i]))
			stopped = false;
	return stopped;
}

/* Only after centauri_stop_ipc() and the boot DMA's stop both succeeded. */
void centauri_free_ipc(struct centauri *c)
{
	struct centauri_ipc *ipc = c->ipc;
	struct cen_buffer *buffer, *next;
	int i;

	if (!ipc)
		return;
	list_for_each_entry_safe(buffer, next, &ipc->buffers, list) {
		dma_free_coherent(buffer->dev, buffer->size, buffer->cpu, buffer->dma);
		list_del(&buffer->list);
		kfree(buffer);
	}
	for (i = 0; i < 3; i++) {
		if (ipc->bar[i])
			pci_iounmap(ipc->function[i], ipc->bar[i]);
		if (ipc->enabled[i]) {
			device_lock(&ipc->function[i]->dev);
			pci_disable_device(ipc->function[i]);
			device_unlock(&ipc->function[i]->dev);
		}
		pci_dev_put(ipc->function[i]);
	}
	kfree(ipc);
	c->ipc = NULL;
}

bool centauri_alpha_has_msi(struct centauri *c)
{
	return c->ipc && c->ipc->function[1] && c->ipc->vectors[1] > 0;
}

int centauri_alpha_set_irq_wake(struct centauri *c, bool enable)
{
	struct centauri_ipc *ipc = c->ipc;
	struct pci_dev *fn1;
	unsigned int i, armed = 0;
	int ret;

	if (!ipc || !ipc->function[1] || !ipc->vectors[1])
		return -ENODEV;
	fn1 = ipc->function[1];
	if (enable) {
		/*
		 * Drain any trailing command-reply MSI from host-sleep setup
		 * before arming wake, so it cannot immediately abort s2idle.
		 */
		centauri_sync_irqs(c);
		for (i = 0; i < ipc->vectors[1]; i++) {
			ret = enable_irq_wake(pci_irq_vector(fn1, i));
			if (ret) {
				while (armed--)
					disable_irq_wake(pci_irq_vector(fn1, armed));
				return ret;
			}
			armed++;
		}
		WRITE_ONCE(c->wowlan_irq_wake, true);
		/* Order wake flag visible to alpha_irq() before rechecking rings. */
		smp_mb();
		if (centauri_wifi_wowlan_event_pending(c)) {
			WRITE_ONCE(c->wowlan_irq_wake, false);
			for (i = 0; i < ipc->vectors[1]; i++)
				disable_irq_wake(pci_irq_vector(fn1, i));
			pm_wakeup_hard_event(&c->pdev->dev);
			return -EBUSY;
		}
	} else if (READ_ONCE(c->wowlan_irq_wake)) {
		WRITE_ONCE(c->wowlan_irq_wake, false);
		for (i = 0; i < ipc->vectors[1]; i++)
			disable_irq_wake(pci_irq_vector(fn1, i));
	}
	return 0;
}

int centauri_alpha_resources(struct centauri *c, struct cen_alpha_resources *resources)
{
	struct centauri_ipc *ipc = c->ipc;

	if (!ipc || !ipc->window || !ipc->alpha.buffer || !ipc->alpha.messages)
		return -ENODEV;
	resources->context = ipc->alpha.buffer->cpu;
	resources->context_dma = ipc->alpha.buffer->dma;
	resources->messages = ipc->alpha.messages->cpu;
	resources->messages_dma = ipc->alpha.messages->dma;
	resources->window = ipc->window->cpu;
	resources->window_dma = ipc->window->dma;
	resources->bar = ipc->bar[1];
	memcpy(resources->index, ipc->alpha.index, sizeof(resources->index));
	resources->mtr = ipc->alpha.mtr;
	resources->mcr = ipc->alpha.mcr;
	return 0;
}

/* Called once under the Wi-Fi lock. Published logging memory stays owned by
 * IPC until every function's DMA has stopped in centauri_stop_ipc.
 */
int centauri_alpha_log_buffer(struct centauri *c, void **cpu, dma_addr_t *dma, size_t *size)
{
	struct centauri_ipc *ipc = c->ipc;

	if (!ipc || !ipc->window)
		return -ENODEV;
	if (!ipc->alpha_log)
		ipc->alpha_log = buffer_alloc(c, 1, SZ_4M);
	if (!ipc->alpha_log)
		return -ENOMEM;
	*cpu = ipc->alpha_log->cpu;
	*dma = ipc->alpha_log->dma;
	*size = ipc->alpha_log->size;
	return 0;
}
