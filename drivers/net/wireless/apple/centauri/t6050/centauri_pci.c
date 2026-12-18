// SPDX-License-Identifier: GPL-2.0-only

#include <linux/delay.h>
#include <linux/apple-centauri.h>
#include <linux/dma-mapping.h>
#include <linux/firmware.h>
#include <linux/mfd/macsmc.h>
#include <linux/of_platform.h>
#include <linux/io.h>
#include <linux/iommu.h>
#include <linux/kref.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/property.h>
#include <linux/pci.h>
#include <linux/pci-apple.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/reboot.h>
#include <linux/sizes.h>
#include <linux/soc/apple/sleep.h>
#include <linux/suspend.h>
#include <linux/unaligned.h>

#include "../centauri_ftab.h"
#include "centauri_t6050.h"

/* Registry owns one reference, registrations and queued work own additional ones. */
struct centauri_t6050_rewake {
	struct list_head node;
	struct kref ref;
	struct work_struct work;
	struct delayed_work fault_work;
	struct pci_dev *bridge;
	unsigned int slot;
	bool active, rerun, force_recycle, fault_only, fault_gave_up, teardown_active;
	unsigned int fault_count, fault_gen;
	unsigned long fault_at[3];
	unsigned int generation, work_generation;
	int error;
	struct pci_dev *control;
	bool control_lease;
	struct centauri_t6050_ipc *ipc;
	void *firmware, *descriptor;
	dma_addr_t firmware_dma, descriptor_dma;
	size_t firmware_size;
	struct pci_dev *beta;
	const struct apple_centauri_sleep_ops *ops;
	void *data, *arena;
	dma_addr_t arena_dma;
	size_t arena_size;
	bool beta_lease;
	bool beta_fallback;
	/* The host's reset of the last wake already went to an enumeration. */
	bool host_reset_used;
};

static LIST_HEAD(cen_recovery_owners);
static DEFINE_MUTEX(cen_recovery_lock);
/* Held by recovery workers inside lock_system_sleep() so reboot_notify can drain active work. */
static DEFINE_MUTEX(cen_active_lock);
static struct workqueue_struct *cen_rewake_wq;
static bool cen_exiting;
static void centauri_t6050_rewake_worker(struct work_struct *work);
static void centauri_t6050_fault_worker(struct work_struct *work);
static int centauri_t6050_quiesce(struct centauri_t6050 *c);

static void centauri_t6050_owner_free(struct kref *ref)
{
	struct centauri_t6050_rewake *rw = container_of(ref, struct centauri_t6050_rewake, ref);

	pci_dev_put(rw->bridge);
	kfree(rw);
}

/* Called before address publication; never allocated by a recovery request. */
static struct centauri_t6050_rewake *centauri_t6050_owner_get(struct pci_dev *fn)
{
	struct centauri_t6050_rewake *rw;

	if (!fn->bus->self)
		return ERR_PTR(-ENODEV);
	guard(mutex)(&cen_recovery_lock);
	if (cen_exiting)
		return ERR_PTR(-ESHUTDOWN);
	list_for_each_entry(rw, &cen_recovery_owners, node) {
		if (rw->bridge == fn->bus->self && rw->slot == PCI_SLOT(fn->devfn)) {
			kref_get(&rw->ref);
			return rw;
		}
	}
	rw = kzalloc(sizeof(*rw), GFP_KERNEL);
	if (!rw)
		return ERR_PTR(-ENOMEM);
	kref_init(&rw->ref);
	INIT_WORK(&rw->work, centauri_t6050_rewake_worker);
	INIT_DELAYED_WORK(&rw->fault_work, centauri_t6050_fault_worker);
	rw->bridge = pci_dev_get(fn->bus->self);
	rw->slot = PCI_SLOT(fn->devfn);
	/*
	 * A new owner (first probe, or a module reload in the middle of a
	 * wake) cannot know whether this wake's host warm reset was already
	 * used: take it as used, so the next recovery cycles the port. The
	 * suspend-prepare notifier clears it for the first sleep it sees.
	 */
	rw->host_reset_used = true;
	list_add_tail(&rw->node, &cen_recovery_owners);
	kref_get(&rw->ref);
	return rw;
}

int apple_centauri_sleep_register(struct pci_dev *fn,
				  const struct apple_centauri_sleep_ops *ops, void *data,
				  void *arena, dma_addr_t dma, size_t size)
{
	struct centauri_t6050_rewake *rw;
	int ret;

	if (IS_ENABLED(CONFIG_ARCH_HAS_TEARDOWN_DMA_OPS))
		return -EOPNOTSUPP;
	if (PCI_FUNC(fn->devfn) != 2 || !ops || !ops->quiesce ||
	    !ops->release || !ops->retained || !arena || !size)
		return -EINVAL;
	rw = centauri_t6050_owner_get(fn);
	if (IS_ERR(rw))
		return PTR_ERR(rw);
	/* fn's device lock also serializes the worker and unregister. */
	if (rw->beta) {
		ret = -EBUSY;
		goto put;
	}
	ret = iommu_device_use_default_domain(&fn->dev);
	if (ret)
		goto put;
	rw->beta = pci_dev_get(fn);
	rw->beta_lease = true;
	rw->ops = ops;
	rw->data = data;
	rw->arena = arena;
	rw->arena_dma = dma;
	rw->arena_size = size;
	return 0;
put:
	kref_put(&rw->ref, centauri_t6050_owner_free);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_centauri_sleep_register);

void apple_centauri_sleep_unregister(struct pci_dev *fn)
{
	struct centauri_t6050_rewake *rw, *found = NULL;

	mutex_lock(&cen_recovery_lock);
	list_for_each_entry(rw, &cen_recovery_owners, node) {
		if (rw->bridge == fn->bus->self && rw->slot == PCI_SLOT(fn->devfn)) {
			found = rw;
			break;
		}
	}
	mutex_unlock(&cen_recovery_lock);
	if (!found || found->beta != fn || !found->ops)
		return;
	rw = found;
	if (!rw->ops->retained(rw->data)) {
		rw->arena = NULL;
		if (rw->beta_lease)
			iommu_device_unuse_default_domain(&fn->dev);
		rw->beta_lease = false;
		pci_dev_put(rw->beta);
		rw->beta = NULL;
	}
	/* No callback or devm data survives driver unbind. A retained tuple does. */
	rw->ops = NULL;
	rw->data = NULL;
	kref_put(&rw->ref, centauri_t6050_owner_free);
}
EXPORT_SYMBOL_GPL(apple_centauri_sleep_unregister);

void apple_centauri_sleep_recovery_needed(struct pci_dev *fn, int error)
{
	struct centauri_t6050_rewake *rw;

	guard(mutex)(&cen_recovery_lock);
	if (cen_exiting || !fn->bus->self)
		return;
	list_for_each_entry(rw, &cen_recovery_owners, node) {
		if (rw->bridge != fn->bus->self || rw->slot != PCI_SLOT(fn->devfn))
			continue;
		rw->force_recycle = false;
		rw->fault_only = false;
		rw->fault_gave_up = false;
		if (error && !rw->error)
			rw->error = error;
		/* One owner and one work reference even while the work is running. */
		if (rw->active && rw->generation != rw->work_generation)
			rw->rerun = true;
		if (!rw->active) {
			rw->active = true;
			rw->work_generation = rw->generation;
			kref_get(&rw->ref);
			queue_work(cen_rewake_wq, &rw->work);
		}
		return;
	}
}
EXPORT_SYMBOL_GPL(apple_centauri_sleep_recovery_needed);

static struct pci_driver centauri_t6050_driver;

bool apple_centauri_control_ready(struct pci_dev *pdev)
{
	struct centauri_t6050 *c;

	if (pdev->driver != &centauri_t6050_driver)
		return false;
	c = pci_get_drvdata(pdev);
	return c && !READ_ONCE(c->removing) && smp_load_acquire(&c->ready);
}
EXPORT_SYMBOL_GPL(apple_centauri_control_ready);

/* No DMA backing is released without verified bus-master shutdown. */
bool centauri_t6050_stop_dma(struct pci_dev *pdev)
{
	u16 command;
	int ret;

	pci_clear_master(pdev);
	ret = pci_read_config_word(pdev, PCI_COMMAND, &command);
	if (ret || (command & PCI_COMMAND_MASTER))
		return false;
	return pci_wait_for_pending_transaction(pdev);
}

void centauri_t6050_free_irqs(struct centauri_t6050_irqs *irqs)
{
	if (!irqs->pdev)
		return;
	while (irqs->count)
		free_irq(pci_irq_vector(irqs->pdev, --irqs->count), irqs->data);
	pci_free_irq_vectors(irqs->pdev);
	irqs->pdev = NULL;
}

int centauri_t6050_request_irqs(struct centauri_t6050_irqs *irqs, struct pci_dev *pdev,
			 unsigned int count, irq_handler_t handler, void *data)
{
	int ret;

	ret = pci_alloc_irq_vectors(pdev, count, count, PCI_IRQ_MSI);
	if (ret < 0)
		return ret;
	irqs->pdev = pdev;
	irqs->data = data;
	for (irqs->count = 0; irqs->count < count; irqs->count++) {
		ret = request_irq(pci_irq_vector(pdev, irqs->count), handler, 0,
				  "centauri_t6050", data);
		if (ret) {
			centauri_t6050_free_irqs(irqs);
			return ret;
		}
	}
	return 0;
}

static irqreturn_t centauri_t6050_control_irq(int irq, void *data)
{
	return IRQ_HANDLED;
}

static void centauri_t6050_free_boot(struct centauri_t6050 *c)
{
	struct device *dev = &c->pdev->dev;

	if (!c->link_ready && c->boot_attempted) {
		while (c->alpha_irqs.count)
			free_irq(pci_irq_vector(c->alpha_irqs.pdev, --c->alpha_irqs.count), c);
		while (c->irqs.count)
			free_irq(pci_irq_vector(c->pdev, --c->irqs.count), c);
		dev_warn(dev, "retaining DMA buffers after failed link transition; reboot required\n");
		return;
	}

	/* Already released for a deep sleep: the function may be off the bus by now */
	if (c->firmware_sleep && !c->ipc && !c->irqs.pdev && !c->firmware && !c->descriptor)
		return;
	centauri_t6050_free_ipc(c);
	centauri_t6050_free_irqs(&c->irqs);
	if (c->ipc || !centauri_t6050_stop_dma(c->pdev)) {
		dev_warn(dev, "retaining boot DMA until outstanding transactions stop\n");
		return;
	}
	if (c->firmware)
		dma_free_coherent(dev, c->firmware_size, c->firmware, c->firmware_dma);
	if (c->descriptor)
		dma_free_coherent(dev, SZ_16K, c->descriptor, c->descriptor_dma);
	c->firmware = NULL;
	c->descriptor = NULL;
}

/*
 * A failed or stopped startup may sleep only with no boot DMA possible: every
 * buffer released and a fence verified on THIS attempt. There is no fast path
 * on a cleared MASTER bit: an earlier fence can clear MASTER and still time
 * out draining, so each suspend attempt drains again.
 */
static bool centauri_t6050_failed_sleep_ok(bool released, bool (*fence)(void *ctx), void *ctx)
{
	return released && fence(ctx);
}

/* Fence for the failed-start sleep: clear MASTER and drain, on a live function. */
static bool centauri_t6050_failed_sleep_fence(void *ctx)
{
	struct pci_dev *pdev = ctx;
	u16 command;

	/* All ones: the function is off the bus and cannot master. */
	if (!pci_read_config_word(pdev, PCI_COMMAND, &command) && command == (u16)~0)
		return true;
	return centauri_t6050_stop_dma(pdev);
}

static int centauri_t6050_rom_boot(struct centauri_t6050 *c)
{
	const struct firmware *fw;
	struct device *dev = &c->pdev->dev;
	const char *reason = NULL;
	u32 stage;
	int ret;

	if (c->pdev->device != 0x1900 && c->pdev->device != 0x1901)
		return -ENODEV;
	if (!c->link_ready || c->boot_attempted)
		return -EBUSY;
	stage = readl(c->bar + 0x8000);
	if (stage != 0) {
		/*
		 * Past the ROM: an earlier binding's firmware (a module reload)
		 * still runs. Only a warm reset gets the ROM back, so hand this to
		 * the fault recovery as a failed boot.
		 */
		if (!c->warm_reset)
			return -EBUSY;
		dev_info(dev, "N1 not in its ROM (stage %#x); warm reset\n", stage);
		c->boot_hw_failed = true;
		return -EIO;
	}

	ret = request_firmware_direct(&fw, c->firmware_name, dev);
	if (ret) {
		dev_err(dev, "required firmware %s unavailable: %d\n", c->firmware_name, ret);
		return ret;
	}
	if (READ_ONCE(c->removing)) {
		ret = -ECANCELED;
		goto release;
	}
	ret = centauri_ftab_validate(fw->data, fw->size, true, &reason);
	if (ret) {
		dev_err(dev, "ROM boot: %s: %s\n", c->firmware_name, reason);
		goto release;
	}
	c->firmware_size = PAGE_ALIGN(fw->size);
	c->firmware = dma_alloc_coherent(dev, c->firmware_size, &c->firmware_dma, GFP_KERNEL);
	c->descriptor = dma_alloc_coherent(dev, SZ_16K, &c->descriptor_dma, GFP_KERNEL);
	if (!c->firmware || !c->descriptor) {
		ret = -ENOMEM;
		goto free_buffers;
	}
	memset(c->firmware, 0, c->firmware_size);
	memcpy(c->firmware, fw->data, fw->size);
	memset(c->descriptor, 0, SZ_16K);

	put_unaligned_le64(c->firmware_dma, c->descriptor);
	put_unaligned_le32(ALIGN(fw->size, SZ_4K), c->descriptor + 8);
	ret = centauri_t6050_request_irqs(&c->irqs, c->pdev, 4,
				    centauri_t6050_control_irq, c);
	if (ret)
		goto free_buffers;
	pci_set_master(c->pdev);
	writel(c->platform_id, c->bar + 0x807c);
	writel(0, c->bar + 0x803c);
	writel(lower_32_bits(c->descriptor_dma), c->bar + 0x8044);
	writel(upper_32_bits(c->descriptor_dma), c->bar + 0x8048);
	writel(0x20, c->bar + 0x804c);
	dma_wmb();
	c->boot_attempted = true;
	writel(1, c->bar + 0x9000);
	ret = readl_poll_timeout(c->bar + 0x8040, c->image_response,
				READ_ONCE(c->removing) || c->image_response != 0, 20000, 20000000);
	if (READ_ONCE(c->removing)) {
		ret = -ECANCELED;
		goto release;
	}
	if (!ret && c->image_response != 1)
		ret = -EIO;
	if (!ret)
		ret = readl_poll_timeout(c->bar + 0x8000, stage,
				READ_ONCE(c->removing) || stage != 0, 20000, 20000000);
	else
		stage = readl(c->bar + 0x8000);
	if (READ_ONCE(c->removing))
		ret = -ECANCELED;
	dma_rmb();

	if (!ret && stage != 4)
		ret = -EIO;
	if (ret == -EIO || ret == -ETIMEDOUT) {
		dev_err(dev, "ROM firmware failed: response=%#x stage=%#x ret=%d\n",
			c->image_response, stage, ret);
		c->boot_hw_failed = true;
	}
	goto release;
free_buffers:
	centauri_t6050_free_boot(c);
release:
	release_firmware(fw);
	return ret;
}

/*
 * After the ROM boot the N1 runs its firmware from host memory and must come back on a
 * retrained link: the isolated function 0 is quiesced, put in D3hot with PME enabled
 * (the host's PME_Turn_Off then takes the link to L2), the host resets and retrains the
 * root port (PERST# asserted and released around it; the firmware keeps running), and the
 * root port's and the endpoint's state are restored.
 */
static int centauri_t6050_port_cycle(struct pci_dev *endpoint)
{
	struct pci_host_bridge *host = pci_find_host_bridge(endpoint->bus);
	struct pci_dev *bridge = endpoint->bus->self, *sibling;
	u16 command, pmctrl;
	u32 identity;
	int ret, pm;

	if (!host->reset_root_port || !bridge || !pci_is_root_bus(bridge->bus))
		return -EOPNOTSUPP;
	pm = endpoint->pm_cap;
	if (!pm)
		return -ENODEV;
	if (!pci_trylock_rescan_remove())
		return -EAGAIN;
	list_for_each_entry(sibling, &endpoint->bus->devices, bus_list) {
		if (sibling != endpoint) {
			ret = -EBUSY;
			goto out;
		}
	}
	ret = pci_save_state(bridge) ?: pci_save_state(endpoint);
	if (ret)
		goto out;
	ret = pcibios_err_to_errno(pci_read_config_word(endpoint, PCI_COMMAND, &command));
	if (ret)
		goto out;
	if (!centauri_t6050_stop_dma(endpoint)) {
		ret = -EBUSY;
		goto stopped;
	}
	ret = pcibios_err_to_errno(pci_read_config_word(endpoint, pm + PCI_PM_CTRL, &pmctrl));
	if (ret)
		goto stopped;
	ret = pcibios_err_to_errno(pci_write_config_word(endpoint, pm + PCI_PM_CTRL,
		(pmctrl & ~PCI_PM_CTRL_STATE_MASK) | (__force u16)PCI_D3hot |
		PCI_PM_CTRL_PME_ENABLE));
	if (ret)
		goto stopped;
	usleep_range(10000, 11000);

	ret = host->reset_root_port(host, bridge);
	if (ret)
		goto stopped;
	pci_restore_state(bridge);
	ret = pcibios_err_to_errno(pci_read_config_dword(endpoint, PCI_VENDOR_ID, &identity));
	if (!ret && identity != 0x1900106b && identity != 0x1901106b)
		ret = -ENODEV;
	if (ret)
		goto stopped;
	pci_restore_state(endpoint);
	ret = pcibios_err_to_errno(pci_write_config_word(endpoint, pm + PCI_PM_CTRL,
		pmctrl & ~PCI_PM_CTRL_STATE_MASK));
	if (ret)
		goto stopped;
	usleep_range(10000, 11000);
	ret = pcibios_err_to_errno(pci_write_config_word(endpoint, PCI_COMMAND, command));
	if (!ret)
		goto out;
stopped:
	/* A partial transition never restores endpoint DMA or bridge decoding. */
	pci_clear_master(endpoint);
	pci_write_config_word(bridge, PCI_COMMAND, 0);
	pci_err(endpoint, "N1 port cycle stopped: %d\n", ret);
out:
	pci_unlock_rescan_remove();
	return ret;
}

static int centauri_t6050_cycle(struct centauri_t6050 *c)
{
	int ret;

	if (!c->firmware || !c->link_ready || readl(c->bar + 0x8000) != 4)
		return -EBUSY;
	c->link_ready = false;
	ret = centauri_t6050_port_cycle(c->pdev);
	if (ret == -EAGAIN) {
		c->link_ready = true;
	} else if (!ret) {
		pci_restore_msi_state(c->pdev);
		c->link_ready = true;
	}
	return ret;
}

static void centauri_t6050_boot_worker(struct work_struct *work)
{
	struct centauri_t6050 *c = container_of(to_delayed_work(work), struct centauri_t6050, boot_work);
	struct pci_dev *beta = NULL;
	bool retry = false, fault = false;
	int ret;

	mutex_lock(&c->boot_lock);
	while (!READ_ONCE(c->removing)) {
		switch (c->boot_phase) {
		case CEN_BOOT_ROM:
			ret = centauri_t6050_rom_boot(c);
			if (!ret)
				c->boot_phase = readl(c->bar + 0x8000) == 1 ?
					CEN_BOOT_IPC : CEN_BOOT_CYCLE;
			break;
		case CEN_BOOT_CYCLE:
			ret = centauri_t6050_cycle(c);
			if (!ret)
				c->boot_phase = CEN_BOOT_IPC;
			break;
		case CEN_BOOT_IPC:
			ret = centauri_t6050_start_ipc(c, &beta);
			if (!ret)
				c->boot_phase = CEN_BOOT_READY;
			break;
		default:
			goto out;
		}
		if (ret == -EAGAIN && (c->boot_phase == CEN_BOOT_CYCLE ||
		    (c->boot_phase == CEN_BOOT_IPC && !c->ipc))) {
			retry = true;
			break;
		}
		if (ret) {
			dev_err(&c->pdev->dev, "N1 automatic startup failed in phase%u: %d\n",
				c->boot_phase, ret);
			c->boot_phase = CEN_BOOT_FAILED;
			break;
		}
	}
out:
	if (READ_ONCE(c->removing))
		c->boot_phase = CEN_BOOT_STOPPED;
	fault = c->boot_phase == CEN_BOOT_FAILED && c->boot_hw_failed && c->link_ready;
	mutex_unlock(&c->boot_lock);
	if (beta)
		centauri_t6050_attach_beta(c, beta);
	if (fault)
		centauri_t6050_fault_report(c, "startup failed");
	if (retry && !READ_ONCE(c->removing))
		queue_delayed_work(system_long_wq, &c->boot_work, msecs_to_jiffies(20));
}

static bool centauri_t6050_warm_reset_described(struct pci_dev *bridge)
{
	struct device_node *np = bridge ? pci_device_to_OF_node(bridge) : NULL;

	if (!IS_REACHABLE(CONFIG_MFD_MACSMC) || !np)
		return false;
	return of_property_present(np, "apple,function-warm-reset") &&
	       of_property_present(np, "apple,warm-reset-writes");
}

static int centauri_t6050_probe(struct pci_dev *pdev, const struct pci_device_id *id)
{
	struct centauri_t6050 *c;
	int ret;
	struct pci_host_bridge *bridge = pci_find_host_bridge(pdev->bus);

	if (!bridge || !bridge->dev.parent ||
	    !of_device_is_compatible(bridge->dev.parent->of_node, "apple,t6050-pcie"))
		return -ENODEV;
	if (PCI_FUNC(pdev->devfn) != 0)
		return -ENODEV;
	/* Retention across driver unbind requires the DMA ops to survive it. */
	if (IS_ENABLED(CONFIG_ARCH_HAS_TEARDOWN_DMA_OPS))
		return -EOPNOTSUPP;
	c = devm_kzalloc(&pdev->dev, sizeof(*c), GFP_KERNEL);
	if (!c)
		return -ENOMEM;
	c->pdev = pdev;
	c->link_ready = true;
	c->warm_reset = centauri_t6050_warm_reset_described(pdev->bus->self);
	mutex_init(&c->boot_lock);
	INIT_DELAYED_WORK(&c->boot_work, centauri_t6050_boot_worker);
	c->boot_phase = CEN_BOOT_ROM;
	ret = device_property_read_string(&pdev->dev, "firmware-name", &c->firmware_name);
	if (ret)
		return dev_err_probe(&pdev->dev, ret, "missing personalized firmware name\n");
	ret = device_property_read_u32(&pdev->dev, "apple,centauri-platform-id", &c->platform_id);
	if (ret)
		return ret;
	ret = device_property_read_u32(&pdev->dev, "apple,centauri-protocol", &c->protocol);
	if (ret || c->protocol != 27)
		return -EINVAL;
	ret = pcim_enable_device(pdev);
	if (ret)
		return ret;
	c->size = pci_resource_len(pdev, 0);
	if (!(pci_resource_flags(pdev, 0) & IORESOURCE_MEM) ||
	    c->size < 0x9080)
		return dev_err_probe(&pdev->dev, -ENODEV, "invalid ACIPC BAR0\n");
	ret = pcim_iomap_regions(pdev, BIT(0), "apple_centauri_t6050");
	if (ret)
		return ret;
	c->bar = pcim_iomap_table(pdev)[0];
	ret = dma_set_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(40));
	if (ret)
		return dev_err_probe(&pdev->dev, ret, "40-bit DMA unavailable\n");

	c->recovery = centauri_t6050_owner_get(pdev);
	if (IS_ERR(c->recovery))
		return PTR_ERR(c->recovery);
	mutex_lock(&cen_recovery_lock);
	if (c->recovery->control || c->recovery->teardown_active) {
		mutex_unlock(&cen_recovery_lock);
		kref_put(&c->recovery->ref, centauri_t6050_owner_free);
		return -EBUSY;
	}
	mutex_unlock(&cen_recovery_lock);
	ret = iommu_device_use_default_domain(&pdev->dev);
	if (ret) {
		kref_put(&c->recovery->ref, centauri_t6050_owner_free);
		return ret;
	}
	mutex_lock(&cen_recovery_lock);
	if (c->recovery->control || c->recovery->teardown_active) {
		mutex_unlock(&cen_recovery_lock);
		iommu_device_unuse_default_domain(&pdev->dev);
		kref_put(&c->recovery->ref, centauri_t6050_owner_free);
		return -EBUSY;
	}
	c->recovery->control = pci_dev_get(pdev);
	c->recovery->control_lease = true;
	c->generation = ++c->recovery->generation;
	mutex_unlock(&cen_recovery_lock);
	pci_clear_master(pdev);
	pci_set_drvdata(pdev, c);
	queue_delayed_work(system_long_wq, &c->boot_work, 0);
	return 0;
}

static void centauri_t6050_remove(struct pci_dev *pdev)
{
	struct centauri_t6050 *c = pci_get_drvdata(pdev);
	struct centauri_t6050_rewake *rw = c->recovery;
	int ret;

	ret = centauri_t6050_quiesce(c);
	/* Independent ownership before devm c is destroyed, including failed fences. */
	centauri_t6050_detach_ipc(c->ipc);
	rw->ipc = c->ipc;
	rw->firmware = c->firmware;
	rw->firmware_dma = c->firmware_dma;
	rw->firmware_size = c->firmware_size;
	rw->descriptor = c->descriptor;
	rw->descriptor_dma = c->descriptor_dma;
	c->ipc = NULL;
	c->firmware = NULL;
	c->descriptor = NULL;
	if (!rw->ipc && !rw->firmware && !rw->descriptor) {
		iommu_device_unuse_default_domain(&pdev->dev);
		rw->control_lease = false;
		pci_dev_put(rw->control);
		rw->control = NULL;
	}
	if (ret)
		apple_centauri_sleep_recovery_needed(pdev, ret);
	kref_put(&rw->ref, centauri_t6050_owner_free);
}

/*
 * On a healthy firmware sleep (WoWLAN-armed or unassociated), Beta (fn 2), Alpha (fn 1),
 * and Control (fn 0) enter ACIPC host-sleep, save PCI config state, enter D3hot (with
 * PME_En only when wake is armed), and ask pcie-apple to skip the wake warm reset so the
 * N1 firmware, Bluetooth, and (when armed) Wi-Fi association survive across PERST#.
 *
 * If any function fails host-sleep or wake, or firmware is unhealthy, the driver falls back
 * to teardown and warm-reset recovery:
 * - Bluetooth tears itself down, then Control tears Wi-Fi and IPC/boot resources down. DMA
 *   buffers are retained if DMA shutdown cannot be verified. The root port's
 *   "apple,endpoint-sleep-smc-writes", if any, are written after that, and pcie-apple
 *   replays the warm-reset sequence after link shutdown and again before the link trains on
 *   wake.
 * - On resume after a teardown sleep, Control writes "apple,endpoint-wake-smc-writes", if
 *   any, and queues a work item to remove the three functions and re-enumerate from ROM.
 * - After a suspend that was abandoned before the host's shutdown the link never went down;
 *   the work item has the host take the port down and up around the reset instead.
 * Only when the root port names the warm reset ("apple,function-warm-reset") and the SMC is
 * bound. Each SMC write is four cells: the key, the eight value bytes as two cells, each from
 * its most significant byte down, and the wait after the write in microseconds.
 */
#define CEN_SMC_WRITES_MAX 4

/*
 * The root port's "apple,function-warm-reset" names the SMC: the SMC, if bound (a reference on
 * its device in *smc_pdev).
 */
static struct apple_smc *centauri_t6050_smc(struct pci_dev *bridge,
					    struct platform_device **smc_pdev)
{
	struct of_phandle_args fn;
	struct apple_smc *smc;

	*smc_pdev = NULL;
	if (!IS_REACHABLE(CONFIG_MFD_MACSMC))
		return NULL;
	if (!bridge || of_parse_phandle_with_fixed_args(pci_device_to_OF_node(bridge),
							"apple,function-warm-reset", 2, 0, &fn))
		return NULL;
	*smc_pdev = of_find_device_by_node(fn.np);
	of_node_put(fn.np);
	if (!*smc_pdev)
		return NULL;
	smc = platform_get_drvdata(*smc_pdev);
	if (!smc) {
		put_device(&(*smc_pdev)->dev);
		*smc_pdev = NULL;
		return NULL;
	}
	return smc;
}

/* The root port's list @name of SMC writes, in order; no list is no error. */
static int centauri_t6050_smc_writes(struct pci_dev *bridge, const char *name)
{
	struct device_node *np = bridge ? pci_device_to_OF_node(bridge) : NULL;
	u32 cells[4 * CEN_SMC_WRITES_MAX];
	struct platform_device *smc_pdev;
	struct apple_smc *smc;
	int count, i, ret = 0;

	count = np ? of_property_count_u32_elems(np, name) : -EINVAL;
	if (count == -EINVAL)
		return 0;
	if (count <= 0 || count % 4 || count > ARRAY_SIZE(cells) ||
	    of_property_read_u32_array(np, name, cells, count))
		return -EINVAL;
	smc = centauri_t6050_smc(bridge, &smc_pdev);
	if (!smc)
		return -ENODEV;
	for (i = 0; i < count && !ret; i += 4) {
		__be32 value[2] = { cpu_to_be32(cells[i + 1]), cpu_to_be32(cells[i + 2]) };

		ret = apple_smc_write(smc, cells[i], value, sizeof(value));
		if (!ret && cells[i + 3])
			fsleep(cells[i + 3]);
	}
	put_device(&smc_pdev->dev);
	return ret;
}

bool apple_centauri_sleep_reboot(struct pci_dev *fn)
{
	struct platform_device *smc_pdev;

	if (!pm_suspend_via_firmware() || !fn->bus->self)
		return false;
	if (!centauri_t6050_smc(fn->bus->self, &smc_pdev))
		return false;
	put_device(&smc_pdev->dev);
	return true;
}
EXPORT_SYMBOL_GPL(apple_centauri_sleep_reboot);

static bool centauri_t6050_link_active(struct pci_dev *bridge)
{
	u16 lnksta;

	return !pcie_capability_read_word(bridge, PCI_EXP_LNKSTA, &lnksta) &&
	       (lnksta & PCI_EXP_LNKSTA_DLLLA);
}

/*
 * A suspend given up after Bluetooth's teardown and before this function's own suspend leaves
 * function 0 as it ran: Wi-Fi registered, and its IPC holding interrupt vectors and DMA buffers
 * of functions 1 and 2. Removed in that state, function 1 goes with those vectors still
 * allocated, and function 0's removal then frees them on a device that no longer has any: a
 * NULL dereference under the rescan lock, which the PCI host's resume notifier then waits for
 * without end. So function 0 is taken down here first, as its suspend takes it down, while all
 * three functions exist; its removal then finds nothing left, as after a completed suspend.
 */
/* Stop producers while Beta is still bound, then fence the complete DMA domain. */
static int centauri_t6050_beta_call(struct centauri_t6050_rewake *rw, bool release)
{
	struct pci_dev *fn = pci_get_slot(rw->bridge->subordinate, PCI_DEVFN(rw->slot, 2));
	const struct apple_centauri_sleep_ops *ops;
	int ret = 0;

	if (!fn)
		return rw->arena ? -ENODEV : 0;
	device_lock(&fn->dev);
	if (rw->beta && rw->beta != fn) {
		ret = -ENODEV;
		goto unlock;
	}
	ops = rw->ops;
	if (ops) {
		if (!try_module_get(ops->owner)) {
			ret = -ENODEV;
		} else {
			ret = release ? ops->release(rw->data) : ops->quiesce(rw->data);
			if (release && !ops->retained(rw->data))
				rw->arena = NULL;
			module_put(ops->owner);
		}
	} else if (release && rw->arena && rw->beta == fn) {
		/* Original DMA setup is held by the explicit default-domain lease. */
		memzero_explicit(rw->arena, rw->arena_size);
		dma_free_coherent(&fn->dev, rw->arena_size, rw->arena, rw->arena_dma);
		rw->arena = NULL;
		iommu_device_unuse_default_domain(&fn->dev);
		rw->beta_lease = false;
		pci_dev_put(rw->beta);
		rw->beta = NULL;
	}
unlock:
	device_unlock(&fn->dev);
	pci_dev_put(fn);
	return ret;
}

static bool centauri_t6050_domain_fence(struct centauri_t6050_rewake *rw)
{
	struct pci_dev *fn[3];
	bool stopped = true;
	int i;

	for (i = 0; i < 3; i++) {
		fn[i] = pci_get_slot(rw->bridge->subordinate, PCI_DEVFN(rw->slot, i));
		if ((i == 0 && rw->control && fn[i] != rw->control) ||
		    (i == 2 && rw->beta && fn[i] != rw->beta))
			stopped = false;
		if (fn[i])
			pci_clear_master(fn[i]);
	}
	for (i = 0; i < 3; i++) {
		bool fn_stopped = !fn[i] || centauri_t6050_stop_dma(fn[i]);

		if (!fn_stopped)
			stopped = false;
		/*
		 * Refresh any keep-alive PCI state saved before Control fell
		 * back to teardown so an aborted suspend cannot restore Bus
		 * Master or the old header onto a quiesced function whose DMA
		 * arena was freed. Never save an unreadable/gone function
		 * (which would snapshot 0xffff); clearing state_saved hands
		 * suspend_noirq state save and power-state selection back to
		 * the PCI core.
		 */
		if (fn[i] && i > 0 && fn[i]->state_saved &&
		    (!fn_stopped || pci_save_state(fn[i])))
			fn[i]->state_saved = false;
		pci_dev_put(fn[i]);
	}
	return stopped;
}

static int centauri_t6050_quiesce(struct centauri_t6050 *c)
{
	int ret;

	WRITE_ONCE(c->removing, true);
	/* Pairs with control_ready: no new consumer can attach. */
	smp_store_release(&c->ready, false);
	cancel_delayed_work_sync(&c->boot_work);
	/* Never hold boot_lock over an HCI close or Bluetooth work cancellation. */
	ret = centauri_t6050_beta_call(c->recovery, false);
	mutex_lock(&c->boot_lock);
	centauri_t6050_wifi_unregister(c);
	centauri_t6050_free_irqs(&c->alpha_irqs);
	centauri_t6050_free_irqs(&c->irqs);
	c->firmware_sleep = true;
	c->boot_phase = CEN_BOOT_STOPPED;
	/*
	 * A completed teardown already released every published DMA tuple. After
	 * the host resets N1, the old Alpha/Beta PCI devices can still exist in
	 * software while only Control is visible in ROM. Do not fence those
	 * retired functions again unless there is backing left to release.
	 */
	if (!ret && (c->ipc || c->firmware || c->descriptor || c->recovery->arena) &&
	    (!centauri_t6050_domain_fence(c->recovery) ||
	     !centauri_t6050_ipc_fenced(c->ipc)))
		ret = -EBUSY;
	mutex_unlock(&c->boot_lock);
	if (!ret)
		ret = centauri_t6050_beta_call(c->recovery, true);
	if (!ret) {
		mutex_lock(&c->boot_lock);
		centauri_t6050_free_boot(c);
		if (c->ipc || c->firmware || c->descriptor)
			ret = -EBUSY;
		mutex_unlock(&c->boot_lock);
	}
	return ret;
}

static int centauri_t6050_rewake_teardown(struct centauri_t6050_rewake *rw)
{
	struct pci_dev *fn = pci_get_slot(rw->bridge->subordinate, PCI_DEVFN(rw->slot, 0));
	struct centauri_t6050 *c;
	int ret = 0;

	if (!fn)
		return -ENODEV;
	/*
	 * sysfs unbind does not take the rescan lock. Keep the original F0
	 * locked through tuple fencing and release: .remove transfers these
	 * same tuples before its devm data and DMA setup can disappear.
	 */
	device_lock(&fn->dev);
	if (rw->control && rw->control != fn) {
		ret = -ENODEV;
		goto out;
	}
	c = fn->dev.driver == &centauri_t6050_driver.driver ? pci_get_drvdata(fn) : NULL;
	mutex_lock(&cen_recovery_lock);
	if (rw->fault_only) {
		unsigned int expected = rw->fault_gen;
		bool stalled = false;

		mutex_unlock(&cen_recovery_lock);
		if (!c) {
			ret = -ECANCELED;
			goto out;
		}
		mutex_lock(&c->boot_lock);
		if (!READ_ONCE(c->removing) && !c->pm_prepared &&
		    !c->firmware_sleep && !c->firmware_kept)
			stalled = (c->boot_hw_failed && c->link_ready) ||
				  centauri_t6050_wifi_stalled(c);
		mutex_unlock(&c->boot_lock);
		if (!stalled) {
			ret = -ECANCELED;
			goto out;
		}
		mutex_lock(&cen_recovery_lock);
		if (rw->fault_only) {
			unsigned long now = jiffies;

			if (rw->generation != expected || c->generation != expected ||
			    rw->fault_gave_up) {
				mutex_unlock(&cen_recovery_lock);
				ret = -ECANCELED;
				goto out;
			}
			if (rw->fault_count >= ARRAY_SIZE(rw->fault_at) &&
			    time_before(now, rw->fault_at[0] + 30 * 60 * HZ)) {
				rw->fault_gave_up = true;
				mutex_unlock(&cen_recovery_lock);
				pci_err(rw->bridge,
					"N1 firmware stopped again after 3 restarts in 30 min; leaving Wi-Fi down\n");
				ret = -ECANCELED;
				goto out;
			}
			if (rw->fault_count < ARRAY_SIZE(rw->fault_at)) {
				rw->fault_at[rw->fault_count++] = now;
			} else {
				memmove(rw->fault_at, rw->fault_at + 1,
					sizeof(rw->fault_at) - sizeof(rw->fault_at[0]));
				rw->fault_at[ARRAY_SIZE(rw->fault_at) - 1] = now;
			}
		}
	}
	mutex_unlock(&cen_recovery_lock);
	if (c)
		ret = centauri_t6050_quiesce(c);
	/* F0 may have unbound already; the independent owner holds its resources. */
	if (!ret)
		ret = centauri_t6050_beta_call(rw, false);
	/* The independent owner needs a fence only for tuples it still holds. */
	if (!ret && (rw->ipc || rw->firmware || rw->descriptor || rw->arena) &&
	    (!centauri_t6050_domain_fence(rw) ||
	     !centauri_t6050_ipc_fenced(rw->ipc)))
		ret = -EBUSY;
	if (!ret)
		ret = centauri_t6050_beta_call(rw, true);
	if (ret)
		goto out;
	centauri_t6050_release_ipc(rw->ipc);
	rw->ipc = NULL;
	if (rw->control) {
		if (rw->firmware)
			dma_free_coherent(&fn->dev, rw->firmware_size,
					  rw->firmware, rw->firmware_dma);
		if (rw->descriptor)
			dma_free_coherent(&fn->dev, SZ_16K,
					  rw->descriptor, rw->descriptor_dma);
		rw->firmware = NULL;
		rw->descriptor = NULL;
		/* A still-bound control registration keeps its lease until remove. */
		if (fn->dev.driver != &centauri_t6050_driver.driver) {
			iommu_device_unuse_default_domain(&fn->dev);
			rw->control_lease = false;
			pci_dev_put(rw->control);
			rw->control = NULL;
		}
	}
	ret = rw->arena ? -EBUSY : 0;
	if (!ret) {
		mutex_lock(&cen_recovery_lock);
		rw->teardown_active = true;
		mutex_unlock(&cen_recovery_lock);
	}
out:
	device_unlock(&fn->dev);
	pci_dev_put(fn);
	return ret;
}

/*
 * The functions are removed while their link is still up, then the warm reset, then the link
 * (if it went down, until it is back), then a new enumeration, all under the rescan lock: no
 * device exists below the bridge meanwhile, so nothing reads one while a link is down (a read
 * then latches pcie-apple's link_failed).
 */
static void centauri_t6050_rewake_worker(struct work_struct *work)
{
	struct centauri_t6050_rewake *rw = container_of(work, struct centauri_t6050_rewake, work);
	struct pci_dev *bridge = rw->bridge, *fn;
	struct pci_bus *bus;
	s64 down_ms = -1, up_ms = -1, wait_ms;
	ktime_t begin, start, up_at;
	unsigned int sleep_flags;
	u16 lnksta = 0, first = 0;
	bool force_recycle, reset_used, need_recycle, smc_locked = false, exiting;
	int i, ret;

	sleep_flags = lock_system_sleep();
	mutex_lock(&cen_active_lock);
	mutex_lock(&cen_recovery_lock);
	exiting = cen_exiting;
	mutex_unlock(&cen_recovery_lock);
	if (exiting) {
		mutex_unlock(&cen_active_lock);
		unlock_system_sleep(sleep_flags);
		goto out;
	}
	/*
	 * The bridge stays active to the new enumeration: with its functions removed it is
	 * idle, and a runtime suspend that starts while the host has the port down for the
	 * reset finds the bridge unreachable and leaves the link down after it.
	 */
	pm_runtime_get_sync(&bridge->dev);
	pci_lock_rescan_remove();
	bus = bridge->subordinate;
	if (!bus)
		goto unlock;
	mutex_lock(&cen_recovery_lock);
	force_recycle = rw->force_recycle;
	reset_used = rw->host_reset_used;
	mutex_unlock(&cen_recovery_lock);
	/*
	 * The host's flag stays set until the next suspend: once a new enumeration has run on
	 * this wake's reset (or a port cycle since), a later recovery needs its own reset.
	 */
	need_recycle = force_recycle || reset_used ||
		       !apple_pcie_t6050_warm_reset_done(bridge);
	if (need_recycle) {
		smc_locked = apple_pcie_t6050_recycle_lock(bridge);
		if (!smc_locked) {
			pci_warn(bridge, "N1 recovery skipped: host cannot recycle port\n");
			goto unlock;
		}
	}
	ret = centauri_t6050_rewake_teardown(rw);
	if (ret == -ECANCELED)
		goto unlock;
	if (ret) {
		pci_err(bridge, "N1 recovery refused: DMA resources retained (%d, original %d)\n",
			ret, READ_ONCE(rw->error));
		goto unlock;
	}
	for (i = 2; i >= 0; i--) {
		fn = pci_get_slot(bus, PCI_DEVFN(rw->slot, i));
		if (fn)
			pci_stop_and_remove_bus_device(fn);
		pci_dev_put(fn);
	}
	mutex_lock(&cen_recovery_lock);
	rw->teardown_active = false;
	rw->force_recycle = false;
	rw->fault_only = false;
	rw->host_reset_used = true;
	mutex_unlock(&cen_recovery_lock);
	/*
	 * The host resets the N1 in its noirq resume, while the port is still down. A reset given
	 * here, on a trained link, would take the link down for good: after a suspend that kept the
	 * link the host takes the port down and up around the reset instead.
	 */
	if (!need_recycle) {
		pci_dbg(bridge, "N1 after the sleep: reset by the host before its port came up\n");
		ret = 0;
	} else {
		ret = apple_pcie_t6050_port_recycle(bridge);
		if (!ret)
			pci_dbg(bridge, "N1 port cycled by the host for the warm reset\n");
	}
	if (smc_locked) {
		apple_pcie_t6050_recycle_unlock(bridge);
		smc_locked = false;
	}
	if (ret) {
		if (ret != -ENOLINK && centauri_t6050_link_active(bridge)) {
			pci_err(bridge, "N1 warm reset failed (%d); rescanning active link\n", ret);
			pci_rescan_bus(bus);
		} else {
			pci_err(bridge, "N1 after the sleep: no warm reset (%d); Wi-Fi and Bluetooth stay down\n",
				ret);
		}
		goto unlock;
	}
	/*
	 * The watch's times are from the host's bring-up of the port: in the wake's noirq resume
	 * the link trained long before this work runs, once tasks run again. A host that can't
	 * say: from now.
	 */
	begin = ktime_get();
	start = apple_pcie_t6050_link_up_time(bridge) ?: begin;
	up_at = start;
	pcie_capability_read_word(bridge, PCI_EXP_LNKSTA, &first);
	/*
	 * The link is normally up and stays up: the reset came before it trained. A link that
	 * still goes down in the first second after it trained must train again by itself. It is
	 * looked at once at least, however late this work runs.
	 */
	for (;;) {
		if (!centauri_t6050_link_active(bridge)) {
			down_ms = ktime_ms_delta(ktime_get(), start);
			break;
		}
		if (ktime_ms_delta(ktime_get(), start) >= 1000)
			break;
		usleep_range(1000, 2000);
	}
	if (down_ms >= 0) {
		while (!centauri_t6050_link_active(bridge)) {
			/* 10 s in all from this work's start: a later suspend's freezer waits for it */
			if (ktime_ms_delta(ktime_get(), begin) > 10000) {
				pcie_capability_read_word(bridge, PCI_EXP_LNKSTA, &lnksta);
				pci_err(bridge, "N1 after the warm reset: LNKSTA %#x then down at %lld ms, not back in 10 s (LNKSTA %#x)\n",
					first, down_ms, lnksta);
				goto unlock;
			}
			usleep_range(5000, 6000);
		}
		up_ms = ktime_ms_delta(ktime_get(), start);
		up_at = ktime_get();
	}
	/* The PCIe wait from link up to configuration requests (the ADT's perst-to-config): its rest */
	wait_ms = 100 - ktime_ms_delta(ktime_get(), up_at);
	if (wait_ms > 0)
		msleep(wait_ms);
	pcie_capability_read_word(bridge, PCI_EXP_LNKSTA, &lnksta);
	pci_rescan_bus(bus);
	fn = pci_get_slot(bus, PCI_DEVFN(rw->slot, 0));
	if (fn)
		pci_dbg(bridge, "N1 reset after the sleep: LNKSTA %#x, link down at %lld ms, up at %lld ms (-1: not seen), LNKSTA %#x; enumerated again: %s\n",
			first, down_ms, up_ms, lnksta, pci_name(fn));
	else
		pci_err(bridge, "N1 reset after the sleep: nothing enumerated (LNKSTA %#x); Wi-Fi and Bluetooth stay down\n",
			lnksta);
	pci_dev_put(fn);
unlock:
	if (smc_locked)
		apple_pcie_t6050_recycle_unlock(bridge);
	mutex_lock(&cen_recovery_lock);
	rw->teardown_active = false;
	mutex_unlock(&cen_recovery_lock);
	pci_unlock_rescan_remove();
	pm_runtime_put(&bridge->dev);
	mutex_unlock(&cen_active_lock);
	unlock_system_sleep(sleep_flags);
out:
	mutex_lock(&cen_recovery_lock);
	if (rw->rerun && !cen_exiting) {
		rw->rerun = false;
		rw->work_generation = rw->generation;
		/* Requeue transfers this work reference to the next generation. */
		queue_work(cen_rewake_wq, &rw->work);
		mutex_unlock(&cen_recovery_lock);
		return;
	}
	rw->teardown_active = false;
	rw->force_recycle = false;
	rw->fault_only = false;
	rw->active = false;
	rw->error = 0;
	mutex_unlock(&cen_recovery_lock);
	kref_put(&rw->ref, centauri_t6050_owner_free);
}

static void centauri_t6050_queue_rewake(struct pci_dev *fn)
{
	apple_centauri_sleep_recovery_needed(fn, 0);
}

/*
 * The Wi-Fi transport saw a sign of a stopped firmware: Alpha left execution
 * stage 2, the command ring filled, or a command timed out. Re-check 2 s later
 * on the ordered, freezable recovery workqueue and warm-reset the N1 only if
 * the firmware is still stopped outside system sleep.
 */
void centauri_t6050_fault_report(struct centauri_t6050 *c, const char *why)
{
	struct centauri_t6050_rewake *rw = c ? c->recovery : NULL;
	bool queued;

	if (!rw || !c->warm_reset || READ_ONCE(c->removing))
		return;
	guard(mutex)(&cen_recovery_lock);
	if (cen_exiting || rw->fault_gave_up ||
	    (rw->active && c->generation == rw->work_generation))
		return;
	kref_get(&rw->ref);
	queued = queue_delayed_work(cen_rewake_wq, &rw->fault_work, 2 * HZ);
	if (!queued) {
		kref_put(&rw->ref, centauri_t6050_owner_free);
		return;
	}
	dev_warn(&c->pdev->dev, "N1 firmware fault (%s); checking again in 2 s\n", why);
}

static void centauri_t6050_fault_worker(struct work_struct *work)
{
	struct centauri_t6050_rewake *rw =
		container_of(to_delayed_work(work), struct centauri_t6050_rewake, fault_work);
	struct pci_bus *bus;
	struct pci_dev *fn;
	struct centauri_t6050 *c;
	bool stalled = false, active_driver = false, exiting;
	unsigned int checked_gen = 0, sleep_flags;

	sleep_flags = lock_system_sleep();
	mutex_lock(&cen_active_lock);
	mutex_lock(&cen_recovery_lock);
	exiting = cen_exiting;
	mutex_unlock(&cen_recovery_lock);
	if (exiting)
		goto put_sleep;
	pci_lock_rescan_remove();
	bus = rw->bridge->subordinate;
	fn = bus ? pci_get_slot(bus, PCI_DEVFN(rw->slot, 0)) : NULL;
	pci_unlock_rescan_remove();
	if (!fn)
		goto put_sleep;
	device_lock(&fn->dev);
	if (rw->control == fn && fn->dev.driver == &centauri_t6050_driver.driver) {
		c = pci_get_drvdata(fn);
		if (c) {
			mutex_lock(&c->boot_lock);
			if (!READ_ONCE(c->removing) && !c->pm_prepared &&
			    !c->firmware_sleep && !c->firmware_kept) {
				active_driver = true;
				checked_gen = c->generation;
				stalled = (c->boot_hw_failed && c->link_ready) ||
					  centauri_t6050_wifi_stalled(c);
			}
			mutex_unlock(&c->boot_lock);
		}
	}
	device_unlock(&fn->dev);
	if (!active_driver)
		goto put_fn;
	if (!stalled) {
		dev_info(&fn->dev, "N1 firmware fault cleared; no restart\n");
		goto put_fn;
	}
	if (!apple_pcie_t6050_can_recycle(rw->bridge)) {
		pci_warn(rw->bridge, "N1 firmware stopped; host cannot recycle port for warm reset\n");
		goto put_fn;
	}

	mutex_lock(&cen_recovery_lock);
	if (cen_exiting || rw->active || rw->fault_gave_up ||
	    rw->generation != checked_gen) {
		mutex_unlock(&cen_recovery_lock);
		goto put_fn;
	}
	rw->force_recycle = true;
	rw->fault_only = true;
	rw->fault_gen = checked_gen;
	rw->active = true;
	rw->work_generation = rw->generation;
	kref_get(&rw->ref);
	queue_work(cen_rewake_wq, &rw->work);
	mutex_unlock(&cen_recovery_lock);
	pci_warn(rw->bridge, "N1 firmware stopped; restarting via warm reset\n");
put_fn:
	pci_dev_put(fn);
put_sleep:
	mutex_unlock(&cen_active_lock);
	unlock_system_sleep(sleep_flags);
	kref_put(&rw->ref, centauri_t6050_owner_free);
}

/* Bluetooth's resume: a suspend stopped after Bluetooth's teardown, before this function's */
void apple_centauri_sleep_rewake(struct pci_dev *fn)
{
	centauri_t6050_queue_rewake(fn);
}
EXPORT_SYMBOL_GPL(apple_centauri_sleep_rewake);

void apple_centauri_sleep_mark_fallback(struct pci_dev *fn)
{
	struct centauri_t6050_rewake *rw;

	guard(mutex)(&cen_recovery_lock);
	if (cen_exiting || !fn->bus->self)
		return;
	list_for_each_entry(rw, &cen_recovery_owners, node) {
		if (rw->bridge == fn->bus->self && rw->slot == PCI_SLOT(fn->devfn)) {
			rw->beta_fallback = true;
			return;
		}
	}
}
EXPORT_SYMBOL_GPL(apple_centauri_sleep_mark_fallback);

static void centauri_t6050_set_d3hot(struct pci_dev *pdev, bool pme_enable)
{
	u16 pmctrl;

	if (!pdev || !pdev->pm_cap)
		return;
	if (!pci_read_config_word(pdev, pdev->pm_cap + PCI_PM_CTRL, &pmctrl)) {
		pmctrl &= ~(PCI_PM_CTRL_STATE_MASK | PCI_PM_CTRL_PME_ENABLE);
		pmctrl |= (__force u16)PCI_D3hot;
		if (pme_enable)
			pmctrl |= PCI_PM_CTRL_PME_ENABLE;
		pci_write_config_word(pdev, pdev->pm_cap + PCI_PM_CTRL, pmctrl);
		mdelay(pdev->d3hot_delay);
	}
}

static void centauri_t6050_ensure_d0(struct pci_dev *pdev)
{
	u16 pmctrl;

	if (!pdev || !pdev->pm_cap)
		return;
	if (!pci_read_config_word(pdev, pdev->pm_cap + PCI_PM_CTRL, &pmctrl) &&
	    (pmctrl & PCI_PM_CTRL_STATE_MASK) != (__force u16)PCI_D0) {
		pci_write_config_word(pdev, pdev->pm_cap + PCI_PM_CTRL,
				      pmctrl & ~PCI_PM_CTRL_STATE_MASK);
		mdelay(pdev->d3hot_delay);
	}
}

static void centauri_t6050_save_memswap(struct pci_dev *pdev, u32 saved[3])
{
	pci_read_config_dword(pdev, 0xf88, &saved[0]);
	pci_read_config_dword(pdev, 0xf8c, &saved[1]);
	pci_read_config_dword(pdev, 0xf90, &saved[2]);
}

static void centauri_t6050_verify_memswap(struct pci_dev *pdev, const u32 saved[3])
{
	u32 cur[3];

	pci_read_config_dword(pdev, 0xf88, &cur[0]);
	pci_read_config_dword(pdev, 0xf8c, &cur[1]);
	pci_read_config_dword(pdev, 0xf90, &cur[2]);
	if (cur[0] != saved[0] || cur[1] != saved[1] || cur[2] != saved[2]) {
		pci_info(pdev, "restoring memswap after sleep (%#x/%#x/%#x -> %#x/%#x/%#x)\n",
			 cur[0], cur[1], cur[2], saved[0], saved[1], saved[2]);
		pci_write_config_dword(pdev, 0xf88, saved[0]);
		pci_write_config_dword(pdev, 0xf8c, saved[1]);
		pci_write_config_dword(pdev, 0xf90, saved[2]);
	}
}

static int centauri_t6050_prepare(struct device *dev)
{
	struct centauri_t6050 *c = pci_get_drvdata(to_pci_dev(dev));

	if (!apple_centauri_sleep_reboot(c->pdev))
		return 0;
	/* No destructive progress unless the independent owner already exists. */
	if (!c->recovery)
		return -ENODEV;
	mutex_lock(&cen_recovery_lock);
	c->recovery->beta_fallback = false;
	mutex_unlock(&cen_recovery_lock);
	mutex_lock(&c->boot_lock);
	centauri_t6050_wifi_pm_prepare(c);
	c->pm_prepared = true;
	mutex_unlock(&c->boot_lock);
	return 0;
}

static void centauri_t6050_complete(struct device *dev)
{
	struct centauri_t6050 *c = pci_get_drvdata(to_pci_dev(dev));
	int error;

	mutex_lock(&c->boot_lock);
	if (!c->pm_prepared) {
		mutex_unlock(&c->boot_lock);
		return;
	}
	error = centauri_t6050_wifi_pm_error(c);
	centauri_t6050_wifi_pm_complete(c);
	c->pm_prepared = false;
	mutex_unlock(&c->boot_lock);
	/* Complete also runs if cfg80211 refused suspend before F0 suspend ran. */
	if (error || c->firmware_sleep)
		apple_centauri_sleep_recovery_needed(c->pdev, error);
}

static int centauri_t6050_alpha_set_irq_wake(struct centauri_t6050 *c, bool enable)
{
	struct pci_dev *fn1 = c->alpha_irqs.pdev;
	unsigned int i, armed = 0;
	int ret;

	if (!fn1 || !c->alpha_irqs.count)
		return enable ? -ENODEV : 0;
	if (enable) {
		if (c->alpha_irq_wake)
			return 0;
		for (i = 0; i < c->alpha_irqs.count; i++)
			synchronize_irq(pci_irq_vector(fn1, i));
		for (i = 0; i < c->alpha_irqs.count; i++) {
			ret = enable_irq_wake(pci_irq_vector(fn1, i));
			if (ret) {
				while (armed--)
					disable_irq_wake(pci_irq_vector(fn1, armed));
				return ret;
			}
			armed++;
		}
		WRITE_ONCE(c->alpha_irq_wake, true);
		return 0;
	}
	if (!READ_ONCE(c->alpha_irq_wake))
		return 0;
	WRITE_ONCE(c->alpha_irq_wake, false);
	for (i = 0; i < c->alpha_irqs.count; i++)
		disable_irq_wake(pci_irq_vector(fn1, i));
	return 0;
}

static int centauri_t6050_suspend(struct device *dev)
{
	struct pci_dev *pdev = to_pci_dev(dev);
	struct centauri_t6050 *c = pci_get_drvdata(pdev);
	struct pci_dev *fn1;
	bool beta_fallback, idle;
	int ret;

	if (!apple_centauri_sleep_reboot(pdev)) {
		switch (READ_ONCE(c->boot_phase)) {
		case CEN_BOOT_READY:
			if (pm_suspend_target_state == PM_SUSPEND_TO_IDLE &&
			    device_may_wakeup(dev) &&
			    centauri_t6050_wifi_wowlan_armed(c)) {
				ret = centauri_t6050_alpha_set_irq_wake(c, true);
				if (ret)
					return ret;
				device_set_awake_path(dev);
			}
			ret = pci_save_state(pdev);
			if (ret)
				centauri_t6050_alpha_set_irq_wake(c, false);
			return ret;
		case CEN_BOOT_FAILED:
		case CEN_BOOT_STOPPED:
			/*
			 * The startup gave up (no firmware, say) or was stopped, so
			 * nothing will run on the N1 and it must not hold off a system
			 * sleep. A ROM boot that timed out may still have bus mastering
			 * on and its descriptor published, though, and a stopped startup
			 * may not have fenced its DMA. Release the boot DMA the usual
			 * verified way, then fence again on every attempt; if no fence
			 * is verified now, keep the function out of D3 by refusing the
			 * sleep (a retry drains again, it never trusts a cleared bit).
			 */
			mutex_lock(&c->boot_lock);
			if (c->ipc || c->firmware || c->descriptor)
				centauri_t6050_free_boot(c);
			idle = centauri_t6050_failed_sleep_ok(!c->ipc && !c->firmware &&
							      !c->descriptor,
							      centauri_t6050_failed_sleep_fence,
							      c->pdev);
			mutex_unlock(&c->boot_lock);
			if (!idle) {
				dev_warn(dev, "N1 boot DMA still live after a failed startup: refusing sleep\n");
				return -EBUSY;
			}
			/* The PCI core saves the config space. */
			return 0;
		default:
			/* A startup in progress finishes first. */
			return -EBUSY;
		}
	}

	mutex_lock(&cen_recovery_lock);
	beta_fallback = c->recovery && c->recovery->beta_fallback;
	mutex_unlock(&cen_recovery_lock);

	c->firmware_kept = false;
	c->control_sleep_sent = false;
	c->keep_alive_pme = false;
	/*
	 * The N1 stays up only for a WoWLAN-armed sleep, which cfg80211 arms only while
	 * associated. Kept up without an association it has nothing to keep, and can wake
	 * the AP about half a second into the sleep and again after every re-entry.
	 */
	if (!beta_fallback && c->boot_phase == CEN_BOOT_READY && c->ipc && c->wifi &&
	    !centauri_t6050_wifi_pm_error(c) &&
	    !centauri_t6050_wifi_pm_disconnected(c) &&
	    centauri_t6050_wifi_wowlan_armed(c) &&
	    readl(c->bar + 0x8000) == 2 && readl(c->bar + 0x8050) == 2) {
		bool wifi_sleep_sent = false;
		int unwind_err = 0, wake_ret;
		u32 id0 = 0, id1 = 0;

		fn1 = centauri_t6050_ipc_alpha_dev(c);
		if (!fn1 || pci_read_config_dword(pdev, PCI_VENDOR_ID, &id0) ||
		    pci_read_config_dword(fn1, PCI_VENDOR_ID, &id1) ||
		    (id0 & 0xffff) != pdev->vendor || (id1 & 0xffff) != fn1->vendor ||
		    id0 == ~0U || id1 == ~0U) {
			ret = -ENODEV;
		} else {
			ret = centauri_t6050_wifi_suspend(c);
			if (!ret)
				wifi_sleep_sent = true;
		}
		if (!ret) {
			ret = centauri_t6050_ipc_control_sleep(c, true);
			if (!ret)
				c->control_sleep_sent = true;
		}
		if (!ret)
			ret = pci_save_state(fn1);
		if (!ret)
			ret = pci_save_state(pdev);
		if (!ret) {
			c->saved_pci_id[0] = id0;
			c->saved_pci_id[1] = id1;
			centauri_t6050_save_memswap(pdev, c->saved_memswap[0]);
			centauri_t6050_save_memswap(fn1, c->saved_memswap[1]);
			apple_pcie_t6050_sleep_keep_alive(pdev->bus->self);
			apple_sleep_radio_wake_set(APPLE_SLEEP_RADIO_WAKE_WIFI, true);
			c->keep_alive_pme = true;
			c->firmware_kept = true;
			dev_dbg(dev, "N1 kept alive for firmware sleep\n");
			return 0;
		}
		dev_warn(dev, "N1 keep-alive suspend failed (%d); falling back to warm-reset sleep\n",
			 ret);
		if (c->control_sleep_sent) {
			wake_ret = centauri_t6050_ipc_control_sleep(c, false);
			if (wake_ret) {
				dev_warn(dev,
					 "Control ACIPC host wake failed during fallback (%d)\n",
					 wake_ret);
				unwind_err = wake_ret;
			}
			c->control_sleep_sent = false;
		}
		if (wifi_sleep_sent) {
			wake_ret = centauri_t6050_wifi_resume(c);
			if (wake_ret) {
				dev_warn(dev,
					 "Alpha host wake failed during fallback (%d)\n",
					 wake_ret);
				if (!unwind_err)
					unwind_err = wake_ret;
			}
		}
		if (unwind_err) {
			centauri_t6050_wifi_mark_failed(c);
			/* Also covers an aborted suspend where resume/rewake may not run. */
			apple_centauri_sleep_recovery_needed(pdev, unwind_err);
		}
	}

	ret = centauri_t6050_quiesce(c);
	if (ret)
		goto recover;
	ret = centauri_t6050_smc_writes(pdev->bus->self, "apple,endpoint-sleep-smc-writes");
	if (ret)
		goto recover;
	/* Only Control survives in ROM until the rewake worker rescans. */
	apple_pcie_t6050_sleep_reset(pdev, BIT(1) | BIT(2));
	ret = pci_save_state(pdev);
	if (!ret)
		return 0;
recover:
	apple_centauri_sleep_recovery_needed(pdev, ret);
	return ret;
}

static int centauri_t6050_suspend_noirq(struct device *dev)
{
	struct pci_dev *pdev = to_pci_dev(dev);
	struct centauri_t6050 *c = pci_get_drvdata(pdev);
	struct pci_dev *fn1;

	if (!c->firmware_kept || !pm_suspend_via_firmware())
		return 0;
	fn1 = centauri_t6050_ipc_alpha_dev(c);
	centauri_t6050_set_d3hot(fn1, c->keep_alive_pme);
	centauri_t6050_set_d3hot(pdev, c->keep_alive_pme);
	return 0;
}

static int centauri_t6050_resume_noirq(struct device *dev)
{
	struct pci_dev *pdev = to_pci_dev(dev);
	struct centauri_t6050 *c = pci_get_drvdata(pdev);
	struct pci_dev *fn1;
	u32 id0 = 0, id1 = 0;
	u16 cmd0 = 0, cmd1 = 0, pm0 = 0, pm1 = 0;

	if (!c->firmware_kept)
		return 0;
	fn1 = centauri_t6050_ipc_alpha_dev(c);
	pci_read_config_dword(pdev, PCI_VENDOR_ID, &id0);
	if (fn1)
		pci_read_config_dword(fn1, PCI_VENDOR_ID, &id1);
	if (!fn1 || id0 != c->saved_pci_id[0] || id1 != c->saved_pci_id[1]) {
		dev_err(dev, "N1 noirq wake: unexpected ids fn0=%#x fn1=%#x\n", id0, id1);
		return 0;
	}
	centauri_t6050_ensure_d0(pdev);
	pci_set_master(pdev);
	centauri_t6050_verify_memswap(pdev, c->saved_memswap[0]);

	centauri_t6050_ensure_d0(fn1);
	pci_restore_state(fn1);
	pci_set_master(fn1);
	centauri_t6050_verify_memswap(fn1, c->saved_memswap[1]);

	pci_read_config_word(pdev, PCI_COMMAND, &cmd0);
	pci_read_config_word(fn1, PCI_COMMAND, &cmd1);
	if (pdev->pm_cap)
		pci_read_config_word(pdev, pdev->pm_cap + PCI_PM_CTRL, &pm0);
	if (fn1->pm_cap)
		pci_read_config_word(fn1, fn1->pm_cap + PCI_PM_CTRL, &pm1);
	dev_dbg(dev, "N1 noirq wake: fn0=%#x(cmd=%#x pm=%#x exec=%u ipc=%u) fn1=%#x(cmd=%#x pm=%#x msi=%d)\n",
		id0, cmd0, pm0, readl(c->bar + 0x8000), readl(c->bar + 0x8050),
		id1, cmd1, pm1, fn1->msi_enabled);
	return 0;
}

static int centauri_t6050_resume(struct device *dev)
{
	struct pci_dev *pdev = to_pci_dev(dev);
	struct centauri_t6050 *c = pci_get_drvdata(pdev);
	int ret = 0;

	if (c->firmware_kept) {
		struct pci_dev *fn1 = centauri_t6050_ipc_alpha_dev(c);
		u32 id0 = 0, id1 = 0;
		bool ctrl_sleep = c->control_sleep_sent;

		c->firmware_kept = false;
		c->control_sleep_sent = false;
		apple_sleep_radio_wake_set(APPLE_SLEEP_RADIO_WAKE_WIFI, false);
		pci_read_config_dword(pdev, PCI_VENDOR_ID, &id0);
		if (fn1)
			pci_read_config_dword(fn1, PCI_VENDOR_ID, &id1);
		if (!fn1 || id0 != c->saved_pci_id[0] || id1 != c->saved_pci_id[1])
			ret = -ENODEV;
		else if (ctrl_sleep)
			ret = centauri_t6050_ipc_control_sleep(c, false);
		else if (readl(c->bar + 0x8000) != 2 || readl(c->bar + 0x8050) != 2)
			ret = -EIO;
		if (!ret)
			ret = centauri_t6050_wifi_resume(c);
		if (!ret) {
			dev_dbg(dev, "N1 resumed alive after firmware sleep\n");
			return 0;
		}
		dev_err(dev, "N1 keep-alive wake failed (%d, fn0=%#x fn1=%#x ctrl exec=%#x ipc=%#x); scheduling warm-reset recovery\n",
			ret, id0, id1,
			id0 == c->saved_pci_id[0] ? readl(c->bar + 0x8000) : ~0U,
			id0 == c->saved_pci_id[0] ? readl(c->bar + 0x8050) : ~0U);
		apple_centauri_sleep_recovery_needed(pdev, ret);
		return 0;
	}

	if (!c->firmware_sleep) {
		centauri_t6050_alpha_set_irq_wake(c, false);
		/*
		 * Across s2idle Alpha stays running while suspend_device_irqs()
		 * disables its MSI vectors. Kick NAPI and the link worker on
		 * wake so completions whose interrupts fired while masked are
		 * drained promptly.
		 */
		if (READ_ONCE(c->boot_phase) == CEN_BOOT_READY && c->wifi)
			centauri_t6050_wifi_s2idle_resume(c);
		return 0;
	}
	ret = centauri_t6050_smc_writes(pdev->bus->self, "apple,endpoint-wake-smc-writes");
	if (ret)
		dev_warn(dev, "N1 after the sleep: SMC writes: %d\n", ret);
	/* The removal, the warm reset and the new enumeration run once tasks run again */
	centauri_t6050_queue_rewake(pdev);
	return 0;
}

static void centauri_t6050_shutdown(struct pci_dev *pdev)
{
	struct centauri_t6050 *c = pci_get_drvdata(pdev);

	mutex_lock(&cen_recovery_lock);
	cen_exiting = true;
	mutex_unlock(&cen_recovery_lock);
	if (c)
		centauri_t6050_quiesce(c);
}

static void centauri_t6050_stop_recovery(void)
{
	struct centauri_t6050_rewake *rw;

	mutex_lock(&cen_recovery_lock);
	cen_exiting = true;
	mutex_unlock(&cen_recovery_lock);
	/* Cancel pending delayed fault checks before draining queued recovery work. */
	list_for_each_entry(rw, &cen_recovery_owners, node)
		if (cancel_delayed_work_sync(&rw->fault_work))
			kref_put(&rw->ref, centauri_t6050_owner_free);
	flush_workqueue(cen_rewake_wq);
}

static int centauri_t6050_reboot_notify(struct notifier_block *nb,
					unsigned long action, void *data)
{
	/*
	 * Under sys_reboot(), system_transition_mutex is already held, so no
	 * worker holds cen_active_lock (which is only taken inside
	 * lock_system_sleep()). Under direct restart paths such as
	 * deferred_cad(), taking cen_active_lock drains any worker already
	 * inside recovery without blocking on queued workers waiting on
	 * system_transition_mutex.
	 */
	mutex_lock(&cen_recovery_lock);
	cen_exiting = true;
	mutex_unlock(&cen_recovery_lock);
	mutex_lock(&cen_active_lock);
	mutex_unlock(&cen_active_lock);
	return NOTIFY_DONE;
}

static struct notifier_block cen_reboot_nb = {
	.notifier_call = centauri_t6050_reboot_notify,
};

/* The host clears its warm-reset flag here too; the next wake's reset is unused. */
static int centauri_t6050_pm_notify(struct notifier_block *nb,
				    unsigned long action, void *data)
{
	struct centauri_t6050_rewake *rw;

	if (action != PM_SUSPEND_PREPARE)
		return NOTIFY_DONE;
	guard(mutex)(&cen_recovery_lock);
	list_for_each_entry(rw, &cen_recovery_owners, node)
		rw->host_reset_used = false;
	return NOTIFY_DONE;
}

static struct notifier_block cen_pm_nb = {
	.notifier_call = centauri_t6050_pm_notify,
	/* Let the PCIe host invalidate its previous warm reset first. */
	.priority = -1,
};

static const struct dev_pm_ops centauri_t6050_pm_ops = {
	.prepare = centauri_t6050_prepare,
	.complete = centauri_t6050_complete,
	SYSTEM_SLEEP_PM_OPS(centauri_t6050_suspend, centauri_t6050_resume)
	NOIRQ_SYSTEM_SLEEP_PM_OPS(centauri_t6050_suspend_noirq, centauri_t6050_resume_noirq)
};

static const struct pci_device_id centauri_t6050_ids[] = {
	{ PCI_DEVICE(PCI_VENDOR_ID_APPLE, 0x1900) },
	{ PCI_DEVICE(PCI_VENDOR_ID_APPLE, 0x1901) },
	{ }
};
MODULE_DEVICE_TABLE(pci, centauri_t6050_ids);

static struct pci_driver centauri_t6050_driver = {
	.name = "apple_centauri_t6050",
	.id_table = centauri_t6050_ids,
	.probe = centauri_t6050_probe,
	.remove = centauri_t6050_remove,
	.shutdown = centauri_t6050_shutdown,
	.driver.pm = pm_sleep_ptr(&centauri_t6050_pm_ops),
};

static int __init centauri_t6050_init(void)
{
	int ret;

	/*
	 * Workers serialize against suspend/reboot via lock_system_sleep()
	 * rather than WQ_FREEZABLE, avoiding deadlock between the freezer and
	 * system_transition_mutex (and between pci_rescan_remove_lock and the
	 * PM notifier chain during PM_SUSPEND_PREPARE).
	 */
	cen_rewake_wq = alloc_ordered_workqueue("centauri_t6050_rewake", 0);
	if (!cen_rewake_wq)
		return -ENOMEM;
	ret = register_reboot_notifier(&cen_reboot_nb);
	if (ret) {
		destroy_workqueue(cen_rewake_wq);
		return ret;
	}
	ret = register_pm_notifier(&cen_pm_nb);
	if (ret) {
		unregister_reboot_notifier(&cen_reboot_nb);
		destroy_workqueue(cen_rewake_wq);
		return ret;
	}
	ret = pci_register_driver(&centauri_t6050_driver);
	if (ret) {
		unregister_pm_notifier(&cen_pm_nb);
		unregister_reboot_notifier(&cen_reboot_nb);
		destroy_workqueue(cen_rewake_wq);
	}
	return ret;
}
module_init(centauri_t6050_init);

static void __exit centauri_t6050_exit(void)
{
	struct centauri_t6050_rewake *rw, *next;

	unregister_pm_notifier(&cen_pm_nb);
	unregister_reboot_notifier(&cen_reboot_nb);
	/* Drain before unregister: no worker can race callback data destruction. */
	centauri_t6050_stop_recovery();
	pci_unregister_driver(&centauri_t6050_driver);
	/* Drains a pending rewake before the module's code goes */
	destroy_workqueue(cen_rewake_wq);
	list_for_each_entry_safe(rw, next, &cen_recovery_owners, node) {
		list_del(&rw->node);
		/* Retained DMA must keep its device/domain ownership even at unload. */
		if (rw->arena || rw->ipc || rw->firmware || rw->descriptor) {
			pci_warn(rw->bridge, "N1 unload retaining unfenced DMA; reboot required\n");
			continue;
		}
		kref_put(&rw->ref, centauri_t6050_owner_free);
	}
}
module_exit(centauri_t6050_exit);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Apple N1 Centauri PCI firmware and ACIPC transport");

#if IS_ENABLED(CONFIG_APPLE_CENTAURI_T6050_KUNIT_TEST)
#include "centauri_pci_test.c"
#endif
