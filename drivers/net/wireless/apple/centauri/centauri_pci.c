// SPDX-License-Identifier: GPL-2.0-only
/* Apple N1 PCI/ACIPC transport backend. */
#include <linux/debugfs.h>
#include <linux/dma-mapping.h>
#include <linux/firmware.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pci.h>
#include <linux/property.h>
#include <linux/seq_file.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/suspend.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

#include "centauri.h"
#include "centauri_ftab.h"

static struct dentry *centauri_debug;

static unsigned int board_word;
module_param(board_word, uint, 0644);
MODULE_PARM_DESC(board_word, "Diagnostic: word written to BAR0+0x807c before the ROM boot, 0 = per-machine table value");

static int centauri_status_show(struct seq_file *s, void *unused)
{
	struct centauri *c = s->private;

	/* A restart cycles the link: no BAR read while it runs */
	mutex_lock(&c->boot_lock);
	seq_printf(s, "pci=%s vendor=%04x device=%04x\n",
		   pci_name(c->pdev), c->pdev->vendor, c->pdev->device);
	if (c->link_ready)
		seq_printf(s, "bar0_size=%pa exec_stage=%#x\n", &c->size,
			   readl(c->bar + c->stage_offset));
	else
		seq_puts(s, "link unavailable; endpoint reads disabled\n");
	seq_printf(s, "transport=hardware-pci firmware_boot=%s image_response=%#x wifi=%s\n",
		   c->boot_attempted ? "attempted" : "not-started", c->image_response,
		   READ_ONCE(c->wifi) ? "registered" : "not-owned-by-this-function");
	mutex_unlock(&c->boot_lock);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(centauri_status);

/* Returns false, with the buffers kept, if the N1's DMA could not be stopped. */
static bool centauri_free_boot(struct centauri *c)
{
	struct device *dev = &c->pdev->dev;
	bool stopped;

	if (!c->link_ready && c->boot_attempted) {
		dev_warn(dev, "retaining DMA buffers after failed link transition; reboot required\n");
		return false;
	}
	/* Stop all device writes before any DMA storage is released. */
	stopped = centauri_stop_ipc(c);
	if (c->msi_cap)
		pci_write_config_word(c->pdev, c->msi_cap + PCI_MSI_FLAGS,
				      c->msi_original & ~PCI_MSI_FLAGS_ENABLE);
	if (!centauri_stop_dma(c->pdev) || !stopped) {
		dev_err(dev, "retaining DMA buffers: the N1's DMA did not stop\n");
		return false;
	}
	centauri_free_ipc(c);
	if (c->firmware)
		dma_free_coherent(dev, c->firmware_size, c->firmware, c->firmware_dma);
	if (c->descriptor)
		dma_free_coherent(dev, SZ_16K, c->descriptor, c->descriptor_dma);
	if (c->msi_page)
		dma_free_coherent(dev, SZ_16K, c->msi_page, c->msi_dma);
	c->firmware = c->descriptor = c->msi_page = NULL;
	return true;
}

static int centauri_request_firmware(struct device *dev,
				     const struct centauri_board *board,
				     const struct firmware **fw_out,
				     const char **name_out)
{
	const char *dt_fw = NULL;
	const char *fallback = board->firmware;
	bool has_distinct_fallback;
	int ret;

	if (!device_property_read_string(dev, "firmware-name", &dt_fw) &&
	    dt_fw && *dt_fw) {
		has_distinct_fallback = fallback && *fallback &&
					strcmp(fallback, dt_fw);
		if (has_distinct_fallback)
			ret = firmware_request_nowarn(fw_out, dt_fw, dev);
		else
			ret = request_firmware(fw_out, dt_fw, dev);
		if (!ret) {
			*name_out = dt_fw;
			return 0;
		}
		if (ret != -ENOENT || !has_distinct_fallback)
			return ret;
		dev_warn(dev, "firmware %s not found, falling back to %s\n",
			 dt_fw, fallback);
	}

	if (!fallback || !*fallback) {
		dev_err(dev, "missing firmware-name in device tree\n");
		return -ENOENT;
	}
	ret = request_firmware(fw_out, fallback, dev);
	if (!ret)
		*name_out = fallback;
	return ret;
}

static int centauri_rom_boot(struct centauri *c)
{
	const struct firmware *fw;
	const struct centauri_board *board = centauri_board();
	struct device *dev = &c->pdev->dev;
	const char *fw_name = NULL, *reason = NULL;
	u32 stage;
	int ret;

	if ((c->pdev->device != 0x1900 && c->pdev->device != 0x1901) || !board)
		return -ENODEV;
	if (!c->link_ready || c->boot_attempted)
		return -EBUSY;
	stage = readl(c->bar + 0x8000);
	if (stage != 0 && stage != 4 && stage != 1)
		return -EBUSY;
	ret = centauri_request_firmware(dev, board, &fw, &fw_name);
	if (ret)
		return ret;
	ret = centauri_ftab_validate(fw->data, fw->size, stage == 0, &reason);
	if (ret) {
		dev_err(dev, "ROM boot: %s: %s\n", fw_name, reason);
		goto release;
	}
	c->firmware_size = PAGE_ALIGN(fw->size);
	c->firmware = dma_alloc_coherent(dev, c->firmware_size, &c->firmware_dma, GFP_KERNEL);
	c->descriptor = dma_alloc_coherent(dev, SZ_16K, &c->descriptor_dma, GFP_KERNEL);
	c->msi_page = dma_alloc_coherent(dev, SZ_16K, &c->msi_dma, GFP_KERNEL);
	if (!c->firmware || !c->descriptor || !c->msi_page) {
		ret = -ENOMEM;
		goto free_buffers;
	}
	memset(c->firmware, 0, c->firmware_size);
	memcpy(c->firmware, fw->data, fw->size);
	memset(c->descriptor, 0, SZ_16K);
	memset(c->msi_page, 0, SZ_16K);
	/* Measured ROM scatter entry: u64 DMA, u32 length, u32 flags, u64 x2 zero. */
	put_unaligned_le64(c->firmware_dma, c->descriptor);
	put_unaligned_le32(ALIGN(fw->size, SZ_4K), c->descriptor + 8);
	c->msi_cap = pci_find_capability(c->pdev, PCI_CAP_ID_MSI);
	if (!c->msi_cap) {
		ret = -ENODEV;
		goto free_buffers;
	}
	pci_read_config_word(c->pdev, c->msi_cap + PCI_MSI_FLAGS, &c->msi_original);
	if (!(c->msi_original & PCI_MSI_FLAGS_64BIT)) {
		ret = -EOPNOTSUPP;
		goto free_buffers;
	}
	/* Poll the measured DMA-backed MSI mailbox until native IRQ support exists. */
	pci_write_config_dword(c->pdev, c->msi_cap + PCI_MSI_ADDRESS_LO, lower_32_bits(c->msi_dma));
	pci_write_config_dword(c->pdev, c->msi_cap + PCI_MSI_ADDRESS_HI, upper_32_bits(c->msi_dma));
	pci_write_config_word(c->pdev, c->msi_cap + PCI_MSI_DATA_64, 0xa5a0);
	pci_write_config_word(c->pdev, c->msi_cap + PCI_MSI_FLAGS,
		(c->msi_original & ~PCI_MSI_FLAGS_QSIZE) | PCI_MSI_FLAGS_ENABLE);
	pci_set_master(c->pdev);
	dev_info(dev, "ROM boot: %s, %zu bytes, board word %#x\n", fw_name, fw->size,
		 board_word ?: board->board_word);
	writel(board_word ?: board->board_word, c->bar + 0x807c);
	writel(0, c->bar + 0x803c);
	writel(lower_32_bits(c->descriptor_dma), c->bar + 0x8044);
	writel(upper_32_bits(c->descriptor_dma), c->bar + 0x8048);
	writel(0x20, c->bar + 0x804c);
	dma_wmb();
	c->boot_attempted = true;
	if (stage == 4 || stage == 1) {
		c->image_response = readl(c->bar + 0x8040);
		dev_info(dev, "adopted firmware stage %u; native DMA buffers ready\n", stage);
		ret = 0;
		goto release;
	}
	writel(1, c->bar + 0x9000);
	ret = readl_poll_timeout(c->bar + 0x8040, c->image_response,
				c->image_response != 0, 20000, 20000000);
	if (!ret && c->image_response != 1)
		ret = -EIO;
	if (!ret)
		ret = readl_poll_timeout(c->bar + 0x8000, stage, stage != 0, 20000, 20000000);
	else
		stage = readl(c->bar + 0x8000);
	dma_rmb();
	dev_info(dev, "ROM firmware result: response=%#x stage=%#x mailbox=%#x poll=%d\n",
		 c->image_response, stage, READ_ONCE(*(u32 *)c->msi_page), ret);
	/* Keep DMA buffers owned until device removal, even on timeout. */
	if (!ret && stage != 4)
		ret = -EIO;
	goto release;
free_buffers:
	centauri_free_boot(c);
release:
	release_firmware(fw);
	return ret;
}

/*
 * Restart the N1 from a running or stopped firmware, without the bootloader: release
 * everything the firmware could write to, then a port cycle with the SMC warm reset
 * (PERST# alone leaves the firmware running), which leaves the chip in its ROM (stage 0),
 * then the boot steps 1-3 as at probe. btcentauri is released first: it drives function 2
 * over the IPC that is freed here.
 *
 * Not safe against function 0 being removed under the PCI rescan lock (sysfs remove, host
 * unbind, hot unplug) while a restart runs: remove waits for the restart, which waits for the
 * rescan lock. The debugfs boot steps have the same limit.
 */
static int centauri_recover(struct centauri *c)
{
	struct device *dev = &c->pdev->dev;
	u32 stage = readl(c->bar + 0x8000);
	struct pci_dev *beta;
	int ret, reset_ret, i;

	if (!c->warm_reset)
		return -EOPNOTSUPP;
	if (!c->link_ready || PCI_FUNC(c->pdev->devfn))
		return -EBUSY;
	dev_info(dev, "recovery: stage %#x, releasing the firmware's buffers\n", stage);
	centauri_save_crash(c);
	beta = pci_get_slot(c->pdev->bus, PCI_DEVFN(PCI_SLOT(c->pdev->devfn), 2));
	if (beta)
		device_release_driver(&beta->dev);
	pci_dev_put(beta);
	/* Nothing is reset while the firmware's buffers are still its own. */
	if (!centauri_free_boot(c))
		return -EBUSY;
	/*
	 * The warm reset puts the chip back in its single-function ROM personality and wipes
	 * functions 1 and 2. Remove them now; the IPC start's rescan adds them again, as at
	 * probe. A stale function's BAR read after the reset hangs the fabric.
	 */
	pci_lock_rescan_remove();
	for (i = 2; i >= 1; i--) {
		struct pci_dev *fn = pci_get_slot(c->pdev->bus,
						  PCI_DEVFN(PCI_SLOT(c->pdev->devfn), i));

		if (fn)
			pci_stop_and_remove_bus_device(fn);
		pci_dev_put(fn);
	}
	pci_unlock_rescan_remove();
	c->boot_attempted = false;
	c->image_response = 0;
	c->link_ready = false;
	ret = centauri_port_cycle(c->pdev, &reset_ret);
	if (ret) {
		dev_err(dev, "recovery: reset port cycle failed: %d\n", ret);
		return ret;
	}
	c->link_ready = true;
	if (reset_ret) {
		dev_err(dev, "recovery: warm reset failed: %d\n", reset_ret);
		return reset_ret;
	}
	stage = readl(c->bar + 0x8000);
	dev_info(dev, "recovery: stage %#x after the warm reset\n", stage);
	if (stage != 0)
		return -EIO;
	/* Returns once the ROM reports the image loaded (stage 4), as the boot step does. */
	ret = centauri_rom_boot(c);
	if (ret) {
		dev_err(dev, "recovery: ROM boot failed: %d\n", ret);
		return ret;
	}
	c->link_ready = false;
	ret = centauri_port_cycle(c->pdev, NULL);
	if (ret) {
		dev_err(dev, "recovery: boot port cycle failed: %d\n", ret);
		return ret;
	}
	c->link_ready = true;
	/* The IPC start needs the image's first stage (1) after the port cycle. */
	ret = readl_poll_timeout(c->bar + 0x8000, stage, stage == 1, 20 * USEC_PER_MSEC,
				 5 * USEC_PER_SEC);
	dev_info(dev, "recovery: post-reset execution stage=%#x\n", stage);
	if (ret)
		return ret;
	ret = centauri_start_ipc(c);
	dev_info(dev, "recovery: IPC start %d\n", ret);
	return ret;
}

/* Ordered and freezable: a restart never runs during a system sleep or beside another one. */
static struct workqueue_struct *centauri_wq;

static void centauri_defer_recovery_locked(struct centauri *c, unsigned long delay)
{
	if (!c->recover_deferred || delay < c->recover_deferred_delay)
		c->recover_deferred_delay = delay;
	c->recover_deferred = true;
}

static bool centauri_queue_recovery(struct centauri *c, unsigned long delay)
{
	bool queued = false;

	spin_lock(&c->recover_lock);
	if (READ_ONCE(c->removing)) {
		/* Do not queue or defer recovery during teardown. */
	} else if (c->pm_sleeping) {
		centauri_defer_recovery_locked(c, delay);
	} else if (centauri_wq) {
		queued = queue_delayed_work(centauri_wq, &c->recover_work, delay);
		if (queued)
			c->recover_deadline = jiffies + delay;
	}
	spin_unlock(&c->recover_lock);
	return queued;
}

static bool centauri_recover_begin(struct centauri *c, bool defer_on_sleep,
				   unsigned long defer_delay, bool defer_boot)
{
	bool ok = false;

	spin_lock(&c->recover_lock);
	if (READ_ONCE(c->removing)) {
		/* Refuse new recovery or debugfs boot steps during teardown. */
	} else if (c->pm_sleeping) {
		if (defer_on_sleep)
			centauri_defer_recovery_locked(c, defer_delay);
		if (defer_boot)
			c->boot_deferred = true;
	} else {
		c->recover_active++;
		ok = true;
	}
	spin_unlock(&c->recover_lock);
	return ok;
}

static void centauri_recover_end(struct centauri *c)
{
	spin_lock(&c->recover_lock);
	c->recover_active--;
	spin_unlock(&c->recover_lock);
}

/*
 * Keep N1 recovery out of system sleep and hibernation transitions. A recovery
 * removes and rescans PCI functions 1/2, registers wiphy/netdev, and attaches
 * Beta (btcentauri). Running it across dpm_prepare() (which hibernation runs
 * before freeze_kernel_threads()) adds devices under already-prepared parents
 * ("PM: parent ... should not be sleeping") that stay off dpm_prepared_list
 * with a single-use completion, deadlocking dpm_wait_for_subordinate() in
 * dpm_suspend().
 *
 * Refuse sleep with -EBUSY rather than flushing recover_work here: the worker
 * detaches and reattaches btcentauri, whose hci_unregister_dev() and
 * hci_register_dev() take the PM notifier rwsem for writing while this
 * callback holds it for reading.
 */
static int centauri_pm_notify(struct notifier_block *nb, unsigned long action,
			      void *unused)
{
	struct centauri *c = container_of(nb, struct centauri, pm_nb);
	unsigned long delay;
	bool requeue;

	switch (action) {
	case PM_HIBERNATION_PREPARE:
	case PM_SUSPEND_PREPARE:
	case PM_RESTORE_PREPARE:
		spin_lock(&c->recover_lock);
		if (c->recover_active) {
			spin_unlock(&c->recover_lock);
			if (c->pdev)
				dev_warn(&c->pdev->dev,
					 "N1 restart in progress; refusing system sleep\n");
			return notifier_from_errno(-EBUSY);
		}
		c->pm_sleeping = true;
		spin_unlock(&c->recover_lock);
		if (cancel_delayed_work(&c->recover_work)) {
			unsigned long now = jiffies;
			unsigned long remaining;

			spin_lock(&c->recover_lock);
			remaining = time_after(c->recover_deadline, now) ?
				    c->recover_deadline - now : 0;
			centauri_defer_recovery_locked(c, remaining);
			spin_unlock(&c->recover_lock);
		}
		/* A pending one-shot boot must survive the transition too. */
		if (cancel_delayed_work(&c->boot_work)) {
			spin_lock(&c->recover_lock);
			c->boot_deferred = true;
			spin_unlock(&c->recover_lock);
		}
		break;
	case PM_POST_HIBERNATION:
	case PM_POST_SUSPEND:
	case PM_POST_RESTORE:
		spin_lock(&c->recover_lock);
		c->pm_sleeping = false;
		requeue = c->recover_deferred && !READ_ONCE(c->removing);
		delay = c->recover_deferred_delay;
		c->recover_deferred = false;
		c->recover_deferred_delay = 0;
		if (requeue && centauri_wq &&
		    queue_delayed_work(centauri_wq, &c->recover_work, delay))
			c->recover_deadline = jiffies + delay;
		requeue = c->boot_deferred && !READ_ONCE(c->removing);
		c->boot_deferred = false;
		if (requeue && centauri_wq)
			queue_delayed_work(centauri_wq, &c->boot_work, 0);
		spin_unlock(&c->recover_lock);
		break;
	}
	return NOTIFY_DONE;
}

/*
 * The Wi-Fi code saw a sign of a stopped firmware: an Alpha execution stage other than 2,
 * a command ring the firmware no longer drains, or a command timeout. The worker looks
 * again 2 s later and restarts the chip only if the firmware is still stopped.
 */
void centauri_recovery_request(struct centauri *c, const char *why)
{
	if (!c->warm_reset || READ_ONCE(c->removing) || READ_ONCE(c->recover_gave_up))
		return;
	if (centauri_queue_recovery(c, 2 * HZ) && c->pdev)
		dev_warn(&c->pdev->dev, "firmware fault (%s); checking again in 2 s\n", why);
}

static bool centauri_beta_up(struct centauri *c)
{
	bool up;

	mutex_lock(&c->boot_lock);
	up = READ_ONCE(c->removing) || centauri_beta_running(c);
	mutex_unlock(&c->boot_lock);
	return up;
}

/*
 * The IPC start's rescan adds the Beta (Bluetooth) function before Beta's firmware runs,
 * so btcentauri cannot take it then. Wait for that firmware and attach the function.
 * Called without the boot lock and outside the PCI rescan lock. Returns 1 when
 * function 2 has a driver, 0 when none took it, or a negative error.
 */
static int centauri_attach_beta(struct centauri *c)
{
	struct pci_dev *beta;
	bool up;
	int ret;

	beta = pci_get_slot(c->pdev->bus, PCI_DEVFN(PCI_SLOT(c->pdev->devfn), 2));
	if (!beta)
		return -ENODEV;
	ret = 1;
	if (!READ_ONCE(beta->dev.driver)) {
		ret = read_poll_timeout(centauri_beta_up, up, up, 20 * USEC_PER_MSEC,
					10 * USEC_PER_SEC, false, c);
		if (!ret)
			ret = READ_ONCE(c->removing) ? -ENODEV : device_attach(&beta->dev);
	}
	pci_dev_put(beta);
	return ret;
}

static void centauri_recover_worker(struct work_struct *work)
{
	struct centauri *c = container_of(to_delayed_work(work), struct centauri, recover_work);
	struct device *dev;
	unsigned long now = jiffies;
	int ret;

	if (!centauri_recover_begin(c, true, 0, false))
		return;
	dev = &c->pdev->dev;
	mutex_lock(&c->boot_lock);
	if (READ_ONCE(c->removing) || (!c->ipc && !c->restart_failed)) {
		mutex_unlock(&c->boot_lock);
		goto out;
	}
	if (!xchg(&c->inject_stall, false) && !c->restart_failed && !centauri_wifi_stalled(c)) {
		mutex_unlock(&c->boot_lock);
		dev_info(dev, "firmware fault cleared; no restart\n");
		goto out;
	}
	/* Three restarts in 30 minutes: the chip is left down rather than reset in a loop. */
	if (c->recover_at[0] && time_before(now, c->recover_at[0] + 30 * 60 * HZ)) {
		WRITE_ONCE(c->recover_gave_up, true);
		mutex_unlock(&c->boot_lock);
		dev_err(dev, "firmware stopped again after 3 restarts in 30 min; leaving Wi-Fi down until the driver is reloaded\n");
		goto out;
	}
	memmove(c->recover_at, c->recover_at + 1, sizeof(c->recover_at) - sizeof(c->recover_at[0]));
	c->recover_at[ARRAY_SIZE(c->recover_at) - 1] = now;
	dev_warn(dev, "firmware stopped; restarting the N1\n");
	ret = centauri_recover(c);
	/* With the link up the chip can be reset again; without it nothing more can be done. */
	c->restart_failed = ret && c->link_ready;
	mutex_unlock(&c->boot_lock);
	if (ret && !c->restart_failed) {
		dev_err(dev, "restart failed: %d, and the link is down; Wi-Fi stays down until a reboot\n",
			ret);
		goto out;
	}
	if (ret) {
		/* Counts against the same limit: at most three attempts in 30 minutes. */
		dev_err(dev, "restart failed: %d; trying again in 10 s\n", ret);
		if (!READ_ONCE(c->removing))
			centauri_queue_recovery(c, 10 * HZ);
		goto out;
	}
	dev_info(dev, "restarted; Bluetooth function attach: %d\n", centauri_attach_beta(c));
out:
	centauri_recover_end(c);
}

static int centauri_boot_step(struct centauri *c, u32 value)
{
	int ret;

	if (READ_ONCE(c->removing))
		return -ENODEV;
	if (value == 5 || value == 6) {
		/* Test the fault path: 5 as a stopped firmware, 6 as a fault that clears. */
		WRITE_ONCE(c->inject_stall, value == 5);
		centauri_recovery_request(c, value == 5 ? "debugfs: stopped" : "debugfs: spurious");
		return 0;
	}
	if (!centauri_recover_begin(c, false, 0, false))
		return READ_ONCE(c->removing) ? -ENODEV : -EBUSY;
	mutex_lock(&c->boot_lock);
	if (READ_ONCE(c->removing)) {
		ret = -ENODEV;
	} else if (value == 1) {
		ret = centauri_rom_boot(c);
	} else if (value == 3) {
		ret = centauri_start_ipc(c);
	} else if (value == 4) {
		ret = centauri_recover(c);
	} else if (!c->firmware || !c->link_ready || readl(c->bar + 0x8000) != 4) {
		ret = -EBUSY;
	} else {
		c->link_ready = false;
		ret = centauri_port_cycle(c->pdev, NULL);
		if (!ret) {
			c->link_ready = true;
			dev_info(&c->pdev->dev, "post-reset execution stage=%#x\n",
				 readl(c->bar + 0x8000));
		}
	}
	mutex_unlock(&c->boot_lock);
	/* A restart (4) ends with the IPC started (3): Bluetooth comes back the same way */
	if ((value == 3 || value == 4) && !ret && !READ_ONCE(c->removing)) {
		int attached = centauri_attach_beta(c);

		if (attached == 1)
			dev_info(&c->pdev->dev, "Bluetooth function attached\n");
		else
			dev_warn(&c->pdev->dev, "Bluetooth function not attached: %d\n", attached);
	}
	centauri_recover_end(c);
	return ret;
}

static ssize_t centauri_boot_write(struct file *file, const char __user *buffer,
				   size_t count, loff_t *pos)
{
	struct centauri *c = file->private_data;
	u32 value;
	int ret = kstrtou32_from_user(buffer, count, 0, &value);

	if (ret || value < 1 || value > 6)
		return ret ?: -EINVAL;
	ret = centauri_boot_step(c, value);
	return ret ?: count;
}

static const struct file_operations centauri_boot_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.write = centauri_boot_write,
};

/*
 * The N1's bring-up is three debugfs writes unless it is driven automatically:
 * ROM boot (load the FTAB image), a port cycle (stage 4 -> 1), then the IPC
 * start that enumerates functions 1 and 2 and registers the Wi-Fi netdev.
 * Run that sequence once from probe so the radio comes up without a
 * user-space helper. Failures leave the debugfs steps usable, as before, and
 * the status file keeps reporting the firmware state the Wi-Fi code reads.
 */
static void centauri_boot_worker(struct work_struct *work)
{
	struct centauri *c = container_of(to_delayed_work(work), struct centauri,
					  boot_work);
	struct device *dev = NULL;
	u32 stage;
	int ret = 0, attached;

	if (READ_ONCE(c->removing))
		return;

	/*
	 * A deferred recovery cannot stand in for the one-shot boot (it exits
	 * early while no IPC exists), so keep the boot for PM_POST_* instead.
	 * defer_boot records boot_deferred under recover_lock so an aborted
	 * suspend's PM_POST_* cannot slip into the gap and lose the boot.
	 */
	if (!centauri_recover_begin(c, false, 0, true))
		return;

	mutex_lock(&c->boot_lock);
	if (READ_ONCE(c->removing))
		goto out;
	dev = &c->pdev->dev;
	ret = centauri_rom_boot(c);
	if (ret)
		goto out;
	if (READ_ONCE(c->removing))
		goto out;

	/*
	 * The port cycle takes the image from stage 4 to stage 1 (as step 2
	 * does); a firmware already running at stage 1 needs neither the
	 * cycle nor the wait.
	 */
	stage = readl(c->bar + 0x8000);
	if (stage != 1) {
		c->link_ready = false;
		ret = centauri_port_cycle(c->pdev, NULL);
		if (ret) {
			dev_err(dev, "autoboot: boot port cycle failed: %d\n", ret);
			goto out;
		}
		c->link_ready = true;
		/* The link can return before the firmware reaches stage 1. */
		ret = readl_poll_timeout(c->bar + 0x8000, stage, stage == 1,
					 20 * USEC_PER_MSEC,
					 5 * USEC_PER_SEC);
		if (ret) {
			dev_err(dev, "autoboot: stage 1 wait failed: %d (stage %#x)\n",
				ret, stage);
			goto out;
		}
	}
	if (READ_ONCE(c->removing))
		goto out;

	ret = centauri_start_ipc(c);
	if (ret) {
		dev_err(dev, "autoboot: IPC start failed: %d\n", ret);
		goto out;
	}
	mutex_unlock(&c->boot_lock);

	/* Without the boot lock, as the recovery and debugfs paths attach. */
	attached = centauri_attach_beta(c);
	if (attached == 1)
		dev_info(dev, "autoboot: Bluetooth function attached\n");
	else
		dev_warn(dev, "autoboot: Bluetooth function not attached: %d\n",
			 attached);
	goto end;

out:
	mutex_unlock(&c->boot_lock);
	/*
	 * Only the firmware request can recover on its own: a built-in
	 * driver or an initramfs without the FTAB reaches this before the
	 * image is installed, so retry a bounded number of times.
	 */
	if (!READ_ONCE(c->removing) && ret == -ENOENT &&
	    c->boot_retries++ < 30 && centauri_wq) {
		dev_warn(dev, "autoboot: firmware not present yet; retrying in 2 s\n");
		queue_delayed_work(centauri_wq, &c->boot_work, 2 * HZ);
	}
end:
	centauri_recover_end(c);
}

static int centauri_probe(struct pci_dev *pdev, const struct pci_device_id *id)
{
	struct centauri *c;
	dma_addr_t dma;
	void *page;
	int ret;
	struct pci_host_bridge *bridge = pci_find_host_bridge(pdev->bus);

	/* The T6050 transport owns every function behind an adopted host. */
	if (bridge && bridge->dev.parent &&
	    of_device_is_compatible(bridge->dev.parent->of_node, "apple,t6050-pcie"))
		return -ENODEV;

	c = devm_kzalloc(&pdev->dev, sizeof(*c), GFP_KERNEL);
	if (!c)
		return -ENOMEM;
	c->pdev = pdev;
	c->link_ready = true;
	mutex_init(&c->boot_lock);
	spin_lock_init(&c->recover_lock);
	INIT_DELAYED_WORK(&c->recover_work, centauri_recover_worker);
	INIT_DELAYED_WORK(&c->boot_work, centauri_boot_worker);
	c->warm_reset = centauri_warm_reset_described(pdev);
	c->stage_offset = id->driver_data;
	ret = pcim_enable_device(pdev);
	if (ret)
		return ret;
	c->size = pci_resource_len(pdev, 0);
	if (!(pci_resource_flags(pdev, 0) & IORESOURCE_MEM) ||
	    c->size < c->stage_offset + sizeof(u32))
		return dev_err_probe(&pdev->dev, -ENODEV, "invalid ACIPC BAR0\n");
	ret = pcim_iomap_regions(pdev, BIT(0), "apple_centauri");
	if (ret)
		return ret;
	c->bar = pcim_iomap_table(pdev)[0];
	ret = dma_set_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(40));
	if (ret)
		return dev_err_probe(&pdev->dev, ret, "40-bit DMA unavailable\n");
	/* Test Linux's DART allocation without publishing it to the device. */
	page = dma_alloc_coherent(&pdev->dev, SZ_16K, &dma, GFP_KERNEL);
	if (!page)
		return dev_err_probe(&pdev->dev, -ENOMEM, "DART DMA allocation failed\n");
	memset(page, 0, SZ_16K);
	dev_info(&pdev->dev, "ACIPC endpoint reachable: stage=%#x, 40-bit DMA mapping=%pad\n",
		 readl(c->bar + c->stage_offset), &dma);
	dma_free_coherent(&pdev->dev, SZ_16K, page, dma);
	/* Bus mastering remains disabled until the firmware transport owns buffers. */
	pci_clear_master(pdev);
	pci_set_drvdata(pdev, c);
	if (!PCI_FUNC(pdev->devfn)) {
		c->pm_nb.notifier_call = centauri_pm_notify;
		ret = register_pm_notifier(&c->pm_nb);
		if (ret)
			return ret;
		c->pm_nb_registered = true;
	}
	c->debug = debugfs_create_dir(pci_name(pdev), centauri_debug);
	debugfs_create_file("status", 0400, c->debug, c, &centauri_status_fops);
	c->boot_file = debugfs_create_file("rom_boot", 0200, c->debug, c, &centauri_boot_fops);
	if (!PCI_FUNC(pdev->devfn)) {
		/* The radio's bring-up runs once, automatically (see
		 * centauri_boot_worker), on the ordered workqueue so it
		 * serializes with recovery and system sleep.
		 */
		queue_delayed_work(centauri_wq, &c->boot_work, 0);
	}
	return 0;
}

static void centauri_remove(struct pci_dev *pdev)
{
	struct centauri *c = pci_get_drvdata(pdev);

	/* Disabled, not only cancelled: a request racing this remove can no longer queue it */
	WRITE_ONCE(c->removing, true);
	if (c->pm_nb_registered) {
		unregister_pm_notifier(&c->pm_nb);
		c->pm_nb_registered = false;
	}
	/*
	 * Remove rom_boot before tearing down Wi-Fi and IPC so no concurrent
	 * debugfs boot/recovery step can race centauri_wifi_unregister() or
	 * centauri_free_boot(), while keeping c->debug alive until
	 * centauri_wifi_unregister() removes its own child dentries.
	 */
	debugfs_remove(c->boot_file);
	c->boot_file = NULL;
	disable_delayed_work_sync(&c->boot_work);
	disable_delayed_work_sync(&c->recover_work);
	centauri_wifi_unregister(c);
	debugfs_remove_recursive(c->debug);
	c->debug = NULL;
	centauri_free_boot(c);
	kvfree(c->crash_saved);
	kvfree(c->log_saved);
}

/*
 * The N1 firmware keeps running across s2idle: it cannot be restarted without
 * the bootloader's link training. Without PM callbacks the PCI core disables a
 * function at suspend, which turns bus mastering off under the running
 * firmware and leaves every ring dead (each scan then fails with -EIO). Save
 * the state ourselves so the core keeps the function enabled and in D0, and
 * keep the PCIe host's power domains up through the noirq phase.
 */
static int centauri_suspend(struct device *dev)
{
	struct pci_dev *pdev = to_pci_dev(dev);
	struct centauri *c = pci_get_drvdata(pdev);
	int ret;

	/* Keep a pending one-shot boot for PM_POST_*, as the notifier does. */
	if (cancel_delayed_work_sync(&c->boot_work)) {
		spin_lock(&c->recover_lock);
		c->boot_deferred = true;
		spin_unlock(&c->recover_lock);
	}
	cancel_delayed_work_sync(&c->recover_work);
	ret = centauri_wifi_suspend(c);
	if (ret)
		return ret;
#ifdef CONFIG_PM_SLEEP
	if (pm_suspend_target_state == PM_SUSPEND_TO_IDLE &&
	    centauri_wifi_wowlan_sleeping(c)) {
		ret = centauri_alpha_set_irq_wake(c, true);
		if (ret) {
			centauri_wifi_resume(c);
			return ret;
		}
	}
#endif
	device_set_awake_path(dev);
	ret = pci_save_state(pdev);
	if (ret) {
		centauri_alpha_set_irq_wake(c, false);
		centauri_wifi_resume(c);
	}
	return ret;
}

static int centauri_resume(struct device *dev)
{
	struct centauri *c = pci_get_drvdata(to_pci_dev(dev));

	centauri_alpha_set_irq_wake(c, false);
	return centauri_wifi_resume(c);
}

static DEFINE_SIMPLE_DEV_PM_OPS(centauri_pm_ops, centauri_suspend, centauri_resume);

/* 0x1903 is the Beta (Bluetooth) function: btcentauri claims it. This driver binds functions
 * 0 and 1 (1 is enabled here, its BAR is used by the Wi-Fi code) and enables function 2's
 * memory space during IPC bootstrap so centauri_beta_running() can poll Beta's BAR0 safely
 * even when btcentauri has not probed yet.
 */
static const struct pci_device_id centauri_ids[] = {
	{ PCI_DEVICE(PCI_VENDOR_ID_APPLE, 0x1900), .driver_data = 0x8000 },
	{ PCI_DEVICE(PCI_VENDOR_ID_APPLE, 0x1901), .driver_data = 0x8000 },
	{ PCI_DEVICE(PCI_VENDOR_ID_APPLE, 0x1902), .driver_data = 0x0008 },
	{ }
};
MODULE_DEVICE_TABLE(pci, centauri_ids);

static struct pci_driver centauri_driver = {
	.name = "apple_centauri",
	.id_table = centauri_ids,
	.probe = centauri_probe,
	.remove = centauri_remove,
	.driver.pm = pm_sleep_ptr(&centauri_pm_ops),
};

static int __init centauri_init(void)
{
	int ret;

	centauri_wq = alloc_ordered_workqueue("apple_centauri", WQ_FREEZABLE);
	if (!centauri_wq)
		return -ENOMEM;
	centauri_debug = debugfs_create_dir("apple_centauri", NULL);
	ret = pci_register_driver(&centauri_driver);
	if (ret) {
		debugfs_remove_recursive(centauri_debug);
		destroy_workqueue(centauri_wq);
	}
	return ret;
}

static void __exit centauri_exit(void)
{
	pci_unregister_driver(&centauri_driver);
	debugfs_remove_recursive(centauri_debug);
	destroy_workqueue(centauri_wq);
}
module_init(centauri_init);
module_exit(centauri_exit);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Apple N1 Centauri native PCI and ACIPC bring-up backend");
MODULE_FIRMWARE("apple/centauri/j813-ftab.bin");
MODULE_FIRMWARE("apple/centauri/j815-ftab.bin");
MODULE_FIRMWARE("apple/centauri/j873g-ftab.bin");
MODULE_FIRMWARE("apple/centauri/j873-ftab.bin");
MODULE_FIRMWARE("apple/centauri/j804-ftab.bin");

#if IS_ENABLED(CONFIG_APPLE_CENTAURI_KUNIT_TEST)
#include "centauri_pci_test.c"
#endif
