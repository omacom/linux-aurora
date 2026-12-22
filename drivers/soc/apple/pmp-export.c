// SPDX-License-Identifier: GPL-2.0-only OR MIT
#include <linux/device.h>
#include <linux/export.h>
#include <linux/io.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/soc/apple/dart.h>
#include <linux/soc/apple/pmp.h>
#include <linux/soc/apple/pmp-display.h>
#include <linux/soc/apple/pmp-report.h>
#include <linux/soc/apple/rtkit.h>
#include <linux/soc/apple/sleep.h>
#include <linux/suspend.h>
#include <linux/unaligned.h>

/* Join removal and serialize the firmware's untagged power reply stream. */
static DEFINE_MUTEX(pmp_lock);
static const void *pmp_data;
static struct device *pmp_device;
/* The firmware is stopped for a system sleep. */
static bool pmp_asleep;
/* Terminal hibernation restore failure: keep the bridge failed closed. */
static bool pmp_restore_failed;
/* The firmware has crashed. Nothing restarts it before a reboot. */
static bool pmp_crashed;

/* From the RTKit crash callback, so without pmp_lock. */
void apple_pmp_firmware_crashed(void)
{
	WRITE_ONCE(pmp_crashed, true);
}

/*
 * After a hibernation restore the boot loader has cold-restarted the PMP
 * (image resident in PMS_SRAM, ASC CPU halted) and nothing replays the
 * probe-time bring-up, so the firmware stays down (the display gate and
 * cpufreq both wait on a PMP that never reports running). The module cannot be
 * reloaded (the power-vote bridge is retained until reboot), so rebuild the
 * firmware session in place.
 *
 * The restored kernel resumes inside hibernate() with in_suspend == 0 and
 * sends PM_POST_HIBERNATION, not PM_POST_RESTORE (that one only reaches the
 * boot kernel when it fails to restore). PM_POST_HIBERNATION also ends an
 * aborted hibernation, where the firmware never stopped: restore() reads the
 * ASC CPU run bit and leaves a running firmware alone.
 */
static struct device *pmp_dart(struct device *pmp)
{
	struct device_node *np;
	struct platform_device *pdev;

	if (!pmp || !pmp->of_node)
		return NULL;
	np = of_parse_phandle(pmp->of_node, "iommus", 0);
	if (!np)
		return NULL;
	pdev = of_find_device_by_node(np);
	of_node_put(np);
	return pdev ? &pdev->dev : NULL;
}

static int apple_pmp_pm_notify(struct notifier_block *nb, unsigned long action,
			       void *unused)
{
	/*
	 * A crashed PMP can't take part in a deep sleep: on T6050 the next one after a crash
	 * reset the SoC. Refuse it here, before tasks freeze and devices suspend, so nothing
	 * has to be brought back. Suspend-to-idle leaves the PMP alone and stays available.
	 */
	if (action == PM_SUSPEND_PREPARE && READ_ONCE(pmp_crashed) &&
	    !pm_suspend_default_s2idle() && !pm_suspend_no_platform()) {
		guard(mutex)(&pmp_lock);
		if (pmp_device)
			dev_warn(pmp_device,
				 "firmware has crashed: deep sleep refused until a reboot\n");
		return notifier_from_errno(-EBUSY);
	}
	if (action == PM_HIBERNATION_PREPARE) {
		/* The boot loader relocks this DART; reimport at POST_HIBERNATION. */
		scoped_guard(mutex, &pmp_lock) {
			if (pmp_device && !pmp_restore_failed) {
				struct device *dart = pmp_dart(pmp_device);

				if (dart) {
					apple_dart_display_unpowered(dart);
					put_device(dart);
				}
			}
		}
		return NOTIFY_DONE;
	}
	if (action != PM_POST_HIBERNATION && action != PM_POST_RESTORE)
		return NOTIFY_DONE;
	/* Serialize against unregister in Drop, as the power-command path does. */
	guard(mutex)(&pmp_lock);
	if (pmp_data && !pmp_restore_failed) {
		struct device *dart = pmp_dart(pmp_device);
		int ret;

		if (dart) {
			ret = apple_dart_display_restore(dart);
			if (ret && pmp_device)
				dev_err(pmp_device,
					"hibernation: DART restore failed: %d\n", ret);
			put_device(dart);
		} else {
			if (pmp_device)
				dev_err(pmp_device,
					"hibernation: PMP DART unavailable\n");
			ret = -ENODEV;
		}
		if (ret) {
			pmp_restore_failed = true;
			apple_pmp_fail_restore(pmp_data, ret);
		} else if (apple_pmp_restore(pmp_data)) {
			pmp_restore_failed = true;
		} else if (pm_hibernate_restored_cold()) {
			apple_pmp_report_wake(pmp_device, false);
		}
	}
	return NOTIFY_DONE;
}

static struct notifier_block apple_pmp_pm_nb = {
	.notifier_call = apple_pmp_pm_notify,
	/* Ahead of every consumer's restore at priority 0 or below (ANE, DCP, GPU). */
	.priority = 10,
};

int apple_pmp_register(struct device *dev, const void *data)
{
	scoped_guard(mutex, &pmp_lock) {
		if (pmp_data)
			return -EBUSY;
		pmp_data = data;
		pmp_device = dev;
		pmp_restore_failed = false;
		WRITE_ONCE(pmp_crashed, false);
	}
	/*
	 * Outside pmp_lock: the notifier chain's lock is taken around the
	 * callback, which takes pmp_lock, so nesting them here would invert the
	 * order. The callback re-checks pmp_data under the lock.
	 */
	register_pm_notifier(&apple_pmp_pm_nb);
	return 0;
}

void apple_pmp_unregister(const void *data)
{
	bool was_registered = false;

	scoped_guard(mutex, &pmp_lock) {
		if (pmp_data == data) {
			pmp_data = NULL;
			pmp_device = NULL;
			pmp_restore_failed = false;
			was_registered = true;
		}
	}
	if (was_registered)
		unregister_pm_notifier(&apple_pmp_pm_nb);
}

int apple_pmp_link_device(struct device *consumer)
{
	struct device_node *node;
	struct device *supplier = NULL;
	bool bound;
	int ret;

	node = of_parse_phandle(consumer->of_node, "apple,pmp", 0);
	if (!node)
		return -EINVAL;
	scoped_guard(mutex, &pmp_lock) {
		if (pmp_device && pmp_device->of_node == node)
			supplier = get_device(pmp_device);
	}
	of_node_put(node);
	if (!supplier)
		return -EPROBE_DEFER;
	if (consumer == supplier) {
		put_device(supplier);
		return -EINVAL;
	}
	device_lock(supplier);
	bound = device_is_bound(supplier) &&
		READ_ONCE(supplier->links.status) == DL_DEV_DRIVER_BOUND;
	if (bound) {
		scoped_guard(mutex, &pmp_lock)
			bound = pmp_device == supplier;
	}
	if (!bound) {
		device_unlock(supplier);
		put_device(supplier);
		return -EPROBE_DEFER;
	}
	ret = device_link_add(consumer, supplier, DL_FLAG_AUTOREMOVE_CONSUMER) ? 0 : -EINVAL;
	device_unlock(supplier);
	put_device(supplier);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_pmp_link_device);

int apple_pmp_set_device_power(u8 command, u16 device_id, u32 enabled)
{
	bool report_gfx;
	int ret;

	if ((command != 0x0e && command != 0x0f) || device_id > 15 || enabled > 1)
		return -EINVAL;
	guard(mutex)(&pmp_lock);
	if (!pmp_data)
		return -ENODEV;
	if (pmp_restore_failed)
		return -EIO;
	if (pmp_asleep)
		return -EAGAIN;
	/* The matched native report must be ready; never use an elapsed-time fallback. */
	ret = apple_pmp_report_wait_supplier_ready(pmp_device, 5000);
	if (ret)
		return ret;
	/* T6030 needs both the RTKit power vote and the PTD bandwidth report. */
	report_gfx = IS_ENABLED(CONFIG_APPLE_T6030_GPU_PMP_LINK) &&
		     command == 0x0f && device_id == 5 &&
		     of_device_is_compatible(pmp_device->of_node, "apple,t6030-pmp-v2");
	if (report_gfx) {
		ret = apple_pmp_report_check_t6030_gfx(pmp_device);
		if (ret)
			return ret;
	}
	if (report_gfx && !enabled) {
		ret = apple_pmp_report_set_t6030_gfx(pmp_device, false);
		if (ret) {
			/* Clearing was written before the ACK timed out. Restore it. */
			apple_pmp_report_set_t6030_gfx(pmp_device, true);
			return ret;
		}
	}
	ret = apple_pmp_send_power_command(pmp_data, command, device_id, enabled);
	/* Power is unknown after a lost reply; assert the report conservatively. */
	if (report_gfx && !enabled && ret)
		apple_pmp_report_set_t6030_gfx(pmp_device, true);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_pmp_set_device_power);

/* The ADT's iop-pmp-nub soc-device records: u32 ID at 0, the device's name at 116. */
#define PMP_SOC_DEVICE_BYTES	0x7c
#define PMP_SOC_DEVICE_NAME	116

/* The ID of the first soc-device record named @name in the PMP's apple,tunable-soc-device. */
static int apple_pmp_soc_device_id(const struct device_node *np, const char *name, u16 *id)
{
	char want[8] = {};
	const u8 *table;
	int len, i;

	if (strlen(name) > sizeof(want))
		return -EINVAL;
	memcpy(want, name, strlen(name));
	table = of_get_property(np, "apple,tunable-soc-device", &len);
	if (!table || len <= 0 || len % PMP_SOC_DEVICE_BYTES)
		return -ENODEV;
	for (i = 0; i < len; i += PMP_SOC_DEVICE_BYTES) {
		u32 rec_id;

		if (memcmp(table + i + PMP_SOC_DEVICE_NAME, want, sizeof(want)))
			continue;
		rec_id = get_unaligned_le32(table + i);
		/* The device-power command carries a four-bit ID. */
		if (rec_id > 15)
			return -ERANGE;
		*id = rec_id;
		return 0;
	}
	return -ENODEV;
}

/*
 * T602x (M2 Pro, Max and Ultra) GPU firmware 27.2: the PMP grants the GPU clusters on the RTKit
 * device-power vote for the soc-device record named AGX (ID 11 on T6020/T6021, the record whose
 * PTD request bit the pmp-gfx report entry sets), as T6030's firmware needs its AGX vote. The
 * caller owns the vote. Returns -EPROBE_DEFER until an available PMP has registered.
 */
int apple_pmp_t602x_agx_vote(bool enable)
{
	struct device_node *np;
	bool available;
	u16 id;
	int ret;

	scoped_guard(mutex, &pmp_lock) {
		if (pmp_data) {
			if (pmp_restore_failed)
				return -EIO;
			if (pmp_asleep)
				return -EAGAIN;
			if (!of_device_is_compatible(pmp_device->of_node, "apple,t6020-pmp-v2"))
				return -ENODEV;
			ret = apple_pmp_soc_device_id(pmp_device->of_node, "AGX", &id);
			if (ret)
				return ret;
			return apple_pmp_send_power_command(pmp_data, 0x0f, id, enable);
		}
	}
	np = of_find_compatible_node(NULL, NULL, "apple,t6020-pmp-v2");
	available = np && of_device_is_available(np);
	of_node_put(np);
	return available ? -EPROBE_DEFER : -ENODEV;
}
EXPORT_SYMBOL_GPL(apple_pmp_t602x_agx_vote);

/* Reassert after startup, including a report left set by an earlier failure. */
int apple_pmp_t6030_gpu_ready(void)
{
	int ret;

	guard(mutex)(&pmp_lock);
	if (!pmp_data)
		return -ENODEV;
	if (pmp_restore_failed)
		return -EIO;
	if (pmp_asleep)
		return -EAGAIN;
	ret = apple_pmp_report_set_t6030_gfx(pmp_device, false);
	if (ret)
		return ret;
	return apple_pmp_report_set_t6030_gfx(pmp_device, true);
}
EXPORT_SYMBOL_GPL(apple_pmp_t6030_gpu_ready);

/*
 * The PMP's idle is a point of no return: an idled PMP doesn't come back with its power kept,
 * and only a real sleep restarts it. Where the sleep driver can take them, its idle
 * and stop move to the sleep's last step, after every refusal: a refused sleep then finds it
 * still running, and the GPU's request, withdrawn at the commit, reaches a running PMP.
 */
static struct apple_pmp_commit_stop pmp_commit;
static bool pmp_commit_registered, pmp_commit_used, pmp_rx_held;

/* Interrupts off, one CPU: what apple_pmp_sleep() does, through pointers taken before. */
static int apple_pmp_commit_stop_fn(void *unused)
{
	struct apple_pmp_commit_stop *c = &pmp_commit;
	unsigned int us;
	size_t i;
	int ret;

	ret = apple_rtkit_sleep_idle_polled(c->rtk, c->control, &us);
	apple_rtkit_mailbox_recv_off(c->rtk);
	if (!c->control)
		apple_rtkit_mailbox_status(c->rtk);
	for (i = 0; c->sram && i < c->count; i++)
		c->words[i] = readl_relaxed(c->sram + 4 * i);
	/* Told to idle, it can't carry on whatever it answered: the sleep goes on. The value is
	 * reported before the timer.
	 */
	return ret;
}

/*
 * Whether the PMP's stop can go to the sleep's last step: the sleep driver is built and the
 * DT has a sleep controller for it (apple_pmp_commit_available() registers there).
 */
static bool apple_pmp_sleep_controller(void)
{
	struct device_node *np;

	if (!IS_ENABLED(CONFIG_APPLE_SOC_SLEEP))
		return false;
	for_each_node_by_name(np, "sleep-controller") {
		if (of_device_is_available(np)) {
			of_node_put(np);
			return true;
		}
	}
	return false;
}

/*
 * Retained J713 power votes have no teardown. Where the PMP registers with the sleep driver,
 * an unbind leaves the firmware running, and a commit with it running reset the SoC (seen on
 * T8140): its sleep registration is what refuses then, every sleep until reboot, since a
 * rebind can't register again. Nothing in that is particular to one SoC.
 */
bool apple_pmp_keep_bound(void)
{
	return apple_pmp_display_retained_board() || apple_pmp_sleep_controller();
}

/* Whether the sleep's last step takes the PMP: registered with the sleep driver, once. */
static bool apple_pmp_commit_available(struct device *dev)
{
	void __iomem *asc = NULL;
	int idx;

	if (pmp_commit_registered)
		return true;
	/*
	 * On T6030 macOS never reads ASC CPU_STATUS or clears CPU_CONTROL_RUN
	 * at the PMP's commit stop (t29-mac-t331cap-8B9ClHbz, HV recs 1397438..1397459);
	 * it sends the idle pair, disables mailbox receive, reads mailbox +0x0 once,
	 * and lowers the PMP power word.
	 */
	if (!of_device_is_compatible(dev->of_node, "apple,t6030-pmp-v2") &&
	    !of_device_is_compatible(dev->of_node, "apple,t6031-pmp-v2")) {
		idx = of_property_match_string(dev->of_node, "reg-names", "asc");
		asc = idx >= 0 ? of_iomap(dev->of_node, idx) : NULL;
		if (!asc)
			return false;
	}
	if (apple_sleep_coproc_register(dev, asc, false, apple_pmp_commit_stop_fn, NULL)) {
		if (asc)
			iounmap(asc);
		return false;
	}
	if (of_device_is_compatible(dev->of_node, "apple,t6030-pmp-v2") ||
	    of_device_is_compatible(dev->of_node, "apple,t6031-pmp-v2")) {
		struct device_node *dart_np = of_parse_phandle(dev->of_node, "iommus", 0);

		if (dart_np) {
			int ret = apple_dart_set_pmp_sleep(dart_np);

			of_node_put(dart_np);
			if (ret)
				dev_warn(dev, "could not mark PMP DART for sleep gating: %d\n",
					 ret);
		}
	}
	pmp_commit_registered = true;

	return true;
}

static int apple_pmp_commit_prepare(struct device *dev)
{
	int ret;

	ret = apple_pmp_sleep_prepare(pmp_data, &pmp_commit);
	if (ret)
		return ret;
	/*
	 * Hold RX across T6030 sleep so an early HELLO stays queued until
	 * apple-dart restores pmp_dart and RTKit is ready for a warm restart.
	 */
	if ((of_device_is_compatible(dev->of_node, "apple,t6030-pmp-v2") ||
	     of_device_is_compatible(dev->of_node, "apple,t6031-pmp-v2")) &&
	    pmp_commit.rtk) {
		apple_rtkit_hold_rx(pmp_commit.rtk);
		pmp_rx_held = true;
	}
	apple_sleep_coproc_set_ready(dev, true);
	pmp_commit_used = true;
	dev_dbg(dev, "idle and stop left for the sleep's commit\n");

	return 0;
}

/*
 * T6020: at the sleep's commit, interrupts off, the firmware answers no idle request
 * (SET_AP_PWR_STATE(IDLE) unanswered for 200 ms on two J414s, aurora-silicon/linux#3336),
 * and the commit after it never reaches the sleep. The same stop here, interrupts on, idles
 * it in about 22 ms, and both units slept and woke with it. Its stop stays in suspend_late:
 * a sleep refused after this leaves the firmware stopped until the next real sleep.
 */
static bool apple_pmp_stop_late(struct device *dev)
{
	return of_device_is_compatible(dev->of_node, "apple,t6020-pmp-v2");
}

static int apple_pmp_suspend_late(struct device *dev)
{
	bool at_commit = false;
	int ret;

	if (!pm_suspend_via_firmware())
		return 0;

	guard(mutex)(&pmp_lock);
	if (pmp_device != dev)
		return 0;
	if (pmp_restore_failed)
		return -EIO;
	/* Crashed since the sleep began, or in the dark wake that this suspend follows. */
	if (READ_ONCE(pmp_crashed))
		return dev_err_probe(dev, -EIO, "firmware has crashed: refusing the sleep\n");
	if (pmp_asleep)
		return 0;
	if (apple_pmp_stop_late(dev)) {
		/*
		 * A dry run stops before the commit, and nothing restarts a stopped firmware
		 * without a real sleep: it stays running, and what its stop needs is checked.
		 */
		if (apple_sleep_dry_run()) {
			ret = apple_pmp_sleep_prepare(pmp_data, &pmp_commit);
			if (ret)
				return dev_err_probe(dev, ret, "firmware can't stop for sleep\n");
			dev_info(dev, "dry run: firmware left running, %zu bytes of SRAM to keep\n",
				 pmp_commit.count * sizeof(u32));
			return 0;
		}
	} else {
		at_commit = apple_pmp_commit_available(dev);
		/* Idled any earlier, a refusal after it would leave it stopped. */
		if (!at_commit && apple_sleep_commit_stops_coprocs()) {
			dev_err(dev, "no stop at the sleep's commit: refusing the sleep\n");
			return -EBUSY;
		}
	}
	apple_pmp_report_sleep(dev, at_commit);
	ret = at_commit ? apple_pmp_commit_prepare(dev) : apple_pmp_sleep(pmp_data);
	if (ret) {
		apple_pmp_report_wake(dev, false);
		return dev_err_probe(dev, ret, "firmware did not go idle for sleep\n");
	}
	pmp_asleep = true;

	return 0;
}

static int apple_pmp_resume_early(struct device *dev)
{
	int ret;

	guard(mutex)(&pmp_lock);
	if (!pmp_asleep || pmp_restore_failed)
		return 0;
	/* Left for the commit: if the sleep was refused before it, the firmware never idled. */
	if (pmp_commit_used) {
		bool stopped = apple_sleep_coproc_stopped(dev);
		int wake_err = apple_sleep_coproc_wake_error(dev);

		/* Keep the coprocessor stopped and RX held until a real wake restores power. */
		if (wake_err)
			return pm_resume_via_firmware() ? wake_err : 0;

		pmp_commit_used = false;
		apple_sleep_coproc_set_ready(dev, false);
		if (!pm_resume_via_firmware() && !stopped) {
			if (pmp_rx_held) {
				pmp_rx_held = false;
				apple_rtkit_resume_rx(pmp_commit.rtk);
			}
			pmp_asleep = false;
			apple_pmp_report_wake(dev, true);
			dev_info(dev, "sleep refused before the commit: firmware never stopped\n");
			return 0;
		}
	}
	/* A stopped firmware doesn't restart with its power kept: the next real sleep does. */
	if (!pm_resume_via_firmware()) {
		if (pmp_rx_held) {
			pmp_rx_held = false;
			apple_rtkit_resume_rx(pmp_commit.rtk);
		}
		dev_warn(dev, "sleep refused: firmware stays stopped until a real sleep\n");
		return 0;
	}
	pmp_asleep = false;
	pmp_rx_held = false;
	ret = apple_pmp_wake(pmp_data);
	if (ret)
		dev_err(dev, "firmware did not come back from sleep: %d\n", ret);
	else
		dev_dbg(dev, "firmware back from sleep\n");
	/* Requests go back either way: consumers read them from the report too. */
	apple_pmp_report_wake(dev, true);

	return 0;
}

const struct dev_pm_ops apple_pmp_pm_ops = {
	LATE_SYSTEM_SLEEP_PM_OPS(apple_pmp_suspend_late, apple_pmp_resume_early)
};
