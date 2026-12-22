// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Apple SMC Reboot/Poweroff Handler
 * Copyright The Asahi Linux Contributors
 */

#include <linux/delay.h>
#include <linux/mfd/core.h>
#include <linux/mfd/macsmc.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/nvmem-consumer.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/reboot.h>
#include <linux/slab.h>
#include <linux/sysfs.h>

#define CREATE_TRACE_POINTS
#include <trace/events/macsmc_reboot.h>

struct macsmc_reboot_nvmem {
	struct nvmem_cell *shutdown_flag;
	struct nvmem_cell *boot_stage;
	struct nvmem_cell *boot_error_count;
	struct nvmem_cell *panic_count;
};

static const char * const nvmem_names[] = {
	"shutdown_flag",
	"boot_stage",
	"boot_error_count",
	"panic_count",
};

enum boot_stage {
	BOOT_STAGE_SHUTDOWN		= 0x00, /* Clean shutdown */
	BOOT_STAGE_IBOOT_DONE		= 0x2f, /* Last stage of bootloader */
	BOOT_STAGE_KERNEL_STARTED	= 0x30, /* Normal OS booting */
};

/*
 * The PMU's power-on policy byte: bit 0 set keeps the machine off when power returns after a
 * loss, bit 5 set keeps it off when power is connected (bit 5 clear powers it on at connect
 * whatever bit 0 says). Changes are read-modify-write: the other bits are the PMU's.
 */
#define PM_SETTING_NO_RESTORE		BIT(0)
#define PM_SETTING_NO_POWER_ON_CONNECT	BIT(5)
#define PM_SETTING_AC_POWER_MASK	(PM_SETTING_NO_RESTORE | PM_SETTING_NO_POWER_ON_CONNECT)

enum ac_power_mode {
	AC_POWER_OFF,		/* stay off */
	AC_POWER_RESTORE,	/* power on after a power loss if it was on */
	AC_POWER_ALWAYS,	/* power on whenever power is connected */
};

static const char * const ac_power_modes[] = {
	[AC_POWER_OFF]		= "off",
	[AC_POWER_RESTORE]	= "restore",
	[AC_POWER_ALWAYS]	= "always",
};

static const u8 ac_power_mode_bits[] = {
	[AC_POWER_OFF]		= PM_SETTING_NO_RESTORE | PM_SETTING_NO_POWER_ON_CONNECT,
	[AC_POWER_RESTORE]	= PM_SETTING_NO_POWER_ON_CONNECT,
	[AC_POWER_ALWAYS]	= PM_SETTING_NO_RESTORE,
};

struct macsmc_reboot {
	struct device *dev;
	struct apple_smc *smc;
	bool smc_restart_first;
	struct notifier_block reboot_notify;
	struct nvmem_cell *pm_setting;
	struct mutex pm_setting_lock;

	union {
		struct macsmc_reboot_nvmem nvm;
		struct nvmem_cell *nvm_cells[ARRAY_SIZE(nvmem_names)];
	};
};

/* Helpers to read/write a u8 given a struct nvmem_cell */
static int nvmem_cell_get_u8(struct nvmem_cell *cell)
{
	size_t len;
	void *bfr;
	u8 val;

	bfr = nvmem_cell_read(cell, &len);
	if (IS_ERR(bfr))
		return PTR_ERR(bfr);

	if (len < 1) {
		kfree(bfr);
		return -EINVAL;
	}

	val = *(u8 *)bfr;
	kfree(bfr);
	return val;
}

static int nvmem_cell_set_u8(struct nvmem_cell *cell, u8 val)
{
	int ret = nvmem_cell_write(cell, &val, sizeof(val));

	return ret < 0 ? ret : 0;
}

/*
 * SMC 'MBSE' key actions:
 *
 * 'offw' - shutdown warning
 * 'slpw' - sleep warning
 * 'rest' - restart warning
 * 'off1' - shutdown (needs PMU bit set to stay on)
 * 'susp' - suspend
 * 'phra' - restart ("PE Halt Restart Action"?)
 * 'panb' - panic beginning
 * 'pane' - panic end
 */

static int macsmc_prepare_atomic(struct sys_off_data *data)
{
	struct macsmc_reboot *reboot = data->cb_data;

	dev_info(reboot->dev, "Preparing SMC for atomic mode\n");

	apple_smc_enter_atomic(reboot->smc);
	return NOTIFY_OK;
}

static int macsmc_power_off(struct sys_off_data *data)
{
	struct macsmc_reboot *reboot = data->cb_data;
	int ret, i;

	dev_info(reboot->dev, "Issuing power off (off1)\n");

	/*
	 * The next handler is PSCI SYSTEM_OFF. Under a monitor that has no
	 * power-off path it resets the machine instead, so a slow or refused
	 * off1 must not hand over to it after only 100 ms: retry a refused
	 * command and give an accepted one time to take effect.
	 */
	for (i = 0; i < 3; i++) {
		ret = apple_smc_write_u32_atomic(reboot->smc, SMC_KEY(MBSE), SMC_KEY(off1));
		if (ret >= 0)
			break;
		dev_warn(reboot->dev, "MBSE = off1 refused (%d), attempt %d\n", ret, i + 1);
		mdelay(100);
	}
	if (ret < 0) {
		dev_err(reboot->dev, "Failed to issue MBSE = off1 (power_off)\n");
		return NOTIFY_OK;
	}
	for (i = 0; i < 50; i++)
		mdelay(100);
	WARN_ONCE(1, "Unable to power off system: off1 accepted, power still on after 5 s\n");

	return NOTIFY_OK;
}

/*
 * On the M4 Pro and M5 Pro a watchdog reset is recorded as a crash: the PMU
 * panic count is set at the next boot and iBoot adds the time to its crash list.
 * The fifth ordinary restart in a few minutes then ends on the "needs to be
 * reinstalled" screen. A restart through the SMC is not counted.
 *
 * Limited to the M4 Pro and M5 Pro laptops. The M4 Max and M5 Max and the
 * desktops with these SoCs may need it too, but have not been tested.
 */
static const char * const macsmc_smc_restart_boards[] = {
	"apple,j614s",
	"apple,j616s",
	"apple,j714s",
	"apple,j716s",
	"apple,k114s",
	"apple,k116s",
	NULL
};

static bool macsmc_wants_smc_restart(const struct device_node *root)
{
	return of_device_compatible_match(root, macsmc_smc_restart_boards);
}

static int macsmc_restart(struct sys_off_data *data)
{
	struct macsmc_reboot *reboot = data->cb_data;

	dev_info(reboot->dev, "Issuing restart (phra)\n");

	if (apple_smc_write_u32_atomic(reboot->smc, SMC_KEY(MBSE), SMC_KEY(phra)) < 0) {
		dev_err(reboot->dev, "Failed to issue MBSE = phra (restart)\n");
	} else {
		/*
		 * The watchdog is next; do not let it cut an accepted restart
		 * short. It only helps if the SMC did nothing: a Mac that went
		 * down and stayed down is out of its reach.
		 */
		mdelay(reboot->smc_restart_first ? 3000 : 100);
		WARN_ONCE(1, "Unable to restart system\n");
	}

	return NOTIFY_OK;
}

static int macsmc_reboot_notify(struct notifier_block *this, unsigned long action, void *data)
{
	struct macsmc_reboot *reboot = container_of(this, struct macsmc_reboot, reboot_notify);
	u8 shutdown_flag;
	u32 val;

	switch (action) {
	case SYS_RESTART:
		val = SMC_KEY(rest);
		shutdown_flag = 0;
		break;
	case SYS_POWER_OFF:
		val = SMC_KEY(offw);
		shutdown_flag = 1;
		break;
	default:
		return NOTIFY_DONE;
	}

	dev_info(reboot->dev, "Preparing for reboot (%p4ch)\n", &val);

	/* On the Mac Mini, this will turn off the LED for power off */
	if (apple_smc_write_u32(reboot->smc, SMC_KEY(MBSE), val) < 0)
		dev_err(reboot->dev, "Failed to issue MBSE = %p4ch (reboot_prepare)\n", &val);

	/* Set the boot_stage to 0, which means we're doing a clean shutdown/reboot. */
	if (reboot->nvm.boot_stage &&
	    nvmem_cell_set_u8(reboot->nvm.boot_stage, BOOT_STAGE_SHUTDOWN) < 0)
		dev_err(reboot->dev, "Failed to write boot_stage\n");

	/*
	 * Set the PMU flag to actually reboot into the off state.
	 * Without this, the device will just reboot. We make it optional in case it is no longer
	 * necessary on newer hardware.
	 */
	if (reboot->nvm.shutdown_flag &&
	    nvmem_cell_set_u8(reboot->nvm.shutdown_flag, shutdown_flag) < 0)
		dev_err(reboot->dev, "Failed to write shutdown_flag\n");

	return NOTIFY_OK;
}

static void macsmc_power_init_error_counts(struct macsmc_reboot *reboot)
{
	int boot_error_count, panic_count;

	if (!reboot->nvm.boot_error_count || !reboot->nvm.panic_count)
		return;

	boot_error_count = nvmem_cell_get_u8(reboot->nvm.boot_error_count);
	if (boot_error_count < 0) {
		dev_err(reboot->dev, "Failed to read boot_error_count (%d)\n", boot_error_count);
		return;
	}

	panic_count = nvmem_cell_get_u8(reboot->nvm.panic_count);
	if (panic_count < 0) {
		dev_err(reboot->dev, "Failed to read panic_count (%d)\n", panic_count);
		return;
	}

	if (!boot_error_count && !panic_count)
		return;

	dev_warn(reboot->dev, "PMU logged %d boot error(s) and %d panic(s)\n",
		 boot_error_count, panic_count);

	if (nvmem_cell_set_u8(reboot->nvm.panic_count, 0) < 0)
		dev_err(reboot->dev, "Failed to reset panic_count\n");
	if (nvmem_cell_set_u8(reboot->nvm.boot_error_count, 0) < 0)
		dev_err(reboot->dev, "Failed to reset boot_error_count\n");
}

static enum ac_power_mode macsmc_ac_power_mode(u8 val)
{
	if (!(val & PM_SETTING_NO_POWER_ON_CONNECT))
		return AC_POWER_ALWAYS;
	if (val & PM_SETTING_NO_RESTORE)
		return AC_POWER_OFF;
	return AC_POWER_RESTORE;
}

static ssize_t ac_power_mode_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct macsmc_reboot *reboot = dev_get_drvdata(dev);
	enum ac_power_mode mode;
	int val, i, len = 0;

	val = nvmem_cell_get_u8(reboot->pm_setting);
	if (val < 0)
		return val;
	mode = macsmc_ac_power_mode(val);

	for (i = 0; i < ARRAY_SIZE(ac_power_modes); i++)
		len += sysfs_emit_at(buf, len, i == mode ? "[%s] " : "%s ", ac_power_modes[i]);
	buf[len - 1] = '\n';

	return len;
}

static ssize_t ac_power_mode_store(struct device *dev, struct device_attribute *attr,
				   const char *buf, size_t n)
{
	struct macsmc_reboot *reboot = dev_get_drvdata(dev);
	int mode, val, ret;
	u8 new;

	mode = sysfs_match_string(ac_power_modes, buf);
	if (mode < 0)
		return mode;

	mutex_lock(&reboot->pm_setting_lock);
	val = nvmem_cell_get_u8(reboot->pm_setting);
	if (val < 0) {
		ret = val;
		goto out;
	}
	new = (val & ~PM_SETTING_AC_POWER_MASK) | ac_power_mode_bits[mode];
	ret = new == val ? 0 : nvmem_cell_set_u8(reboot->pm_setting, new);
	if (!ret && new != val)
		dev_info(dev, "PM setting %02x => %02x (ac_power_mode %s)\n", val, new,
			 ac_power_modes[mode]);
out:
	mutex_unlock(&reboot->pm_setting_lock);

	return ret < 0 ? ret : n;
}
static DEVICE_ATTR_RW(ac_power_mode);

static struct attribute *macsmc_reboot_attrs[] = {
	&dev_attr_ac_power_mode.attr,
	NULL
};

static umode_t macsmc_reboot_attr_visible(struct kobject *kobj, struct attribute *attr, int n)
{
	struct macsmc_reboot *reboot = dev_get_drvdata(kobj_to_dev(kobj));

	return reboot && reboot->pm_setting ? attr->mode : 0;
}

static const struct attribute_group macsmc_reboot_group = {
	.attrs = macsmc_reboot_attrs,
	.is_visible = macsmc_reboot_attr_visible,
};
__ATTRIBUTE_GROUPS(macsmc_reboot);

struct macsmc_mess {
	int error;
	u8 raw_value;
	bool valid;
	bool read_attempted;
};

static struct macsmc_mess macsmc_read_mess(struct apple_smc *smc)
{
	struct apple_smc_key_info info;
	struct macsmc_mess mess = {};
	u8 value;
	int ret;

	ret = apple_smc_get_key_info(smc, SMC_KEY(MESS), &info);
	if (ret < 0)
		return (struct macsmc_mess) { .error = ret };
	if (!(info.flags & APPLE_SMC_READABLE))
		return (struct macsmc_mess) { .error = -EACCES };
	if (info.type_code != _SMC_KEY("ui8 "))
		return (struct macsmc_mess) { .error = -EINVAL };
	if (info.size != sizeof(value))
		return (struct macsmc_mess) { .error = -EMSGSIZE };

	mess.read_attempted = true;
	mess.error = apple_smc_read_u8(smc, SMC_KEY(MESS), &value);
	if (!mess.error) {
		mess.valid = true;
		mess.raw_value = value;
	}

	return mess;
}

struct macsmc_reboot_ops {
	int (*register_handler)(struct device *dev, enum sys_off_mode mode, int priority,
				int (*callback)(struct sys_off_data *data), void *cb_data);
	int (*register_notifier)(struct device *dev, struct notifier_block *nb);
	const struct device_node *root;
};

static int macsmc_reboot_probe_with_ops(struct platform_device *pdev,
					const struct macsmc_reboot_ops *ops)
{
	struct apple_smc *smc = dev_get_drvdata(pdev->dev.parent);
	struct macsmc_reboot *reboot;
	struct macsmc_mess mess;
	int ret, i;

	/*
	 * MFD will probe this device even without a node in the device tree,
	 * thus bail out early if the SMC on the current machines does not
	 * support reboot and has no node in the device tree.
	 */
	if (!pdev->dev.of_node)
		return -ENODEV;

	reboot = devm_kzalloc(&pdev->dev, sizeof(*reboot), GFP_KERNEL);
	if (!reboot)
		return -ENOMEM;

	reboot->dev = &pdev->dev;
	reboot->smc = smc;
	reboot->smc_restart_first = macsmc_wants_smc_restart(ops->root);

	platform_set_drvdata(pdev, reboot);

	for (i = 0; i < ARRAY_SIZE(nvmem_names); i++) {
		struct nvmem_cell *cell;

		cell = devm_nvmem_cell_get(&pdev->dev,
					   nvmem_names[i]);
		if (IS_ERR(cell)) {
			if (PTR_ERR(cell) == -EPROBE_DEFER)
				return -EPROBE_DEFER;
			dev_warn(&pdev->dev, "Missing NVMEM cell %s (%ld)\n",
				 nvmem_names[i], PTR_ERR(cell));
			/* Non fatal, we'll deal with it */
			cell = NULL;
		}
		reboot->nvm_cells[i] = cell;
	}

	/* Optional: the power-on policy byte, for ac_power_mode */
	mutex_init(&reboot->pm_setting_lock);
	reboot->pm_setting = devm_nvmem_cell_get(&pdev->dev, "pm_setting");
	if (IS_ERR(reboot->pm_setting)) {
		ret = PTR_ERR(reboot->pm_setting);
		if (ret == -EPROBE_DEFER)
			return ret;
		if (ret != -ENOENT)
			dev_warn(&pdev->dev, "Missing NVMEM cell pm_setting (%d)\n", ret);
		reboot->pm_setting = NULL;
	}

	/* Set the boot_stage to indicate we're running the OS kernel */
	if (reboot->nvm.boot_stage &&
	    nvmem_cell_set_u8(reboot->nvm.boot_stage, BOOT_STAGE_KERNEL_STARTED) < 0)
		dev_err(reboot->dev, "Failed to write boot_stage\n");

	/* Display and clear the error counts */
	macsmc_power_init_error_counts(reboot);

	reboot->reboot_notify.notifier_call = macsmc_reboot_notify;

	ret = ops->register_handler(&pdev->dev, SYS_OFF_MODE_POWER_OFF_PREPARE,
				    SYS_OFF_PRIO_HIGH, macsmc_prepare_atomic, reboot);
	if (ret)
		return dev_err_probe(&pdev->dev, ret,
				     "Failed to register power-off prepare handler\n");
	ret = ops->register_handler(&pdev->dev, SYS_OFF_MODE_POWER_OFF, SYS_OFF_PRIO_HIGH,
				    macsmc_power_off, reboot);
	if (ret)
		return dev_err_probe(&pdev->dev, ret,
				     "Failed to register power-off handler\n");

	ret = ops->register_handler(&pdev->dev, SYS_OFF_MODE_RESTART_PREPARE,
				    SYS_OFF_PRIO_HIGH, macsmc_prepare_atomic, reboot);
	if (ret)
		return dev_err_probe(&pdev->dev, ret,
				     "Failed to register restart prepare handler\n");
	/*
	 * Restart through the SoC watchdog first (apple_wdt registers its
	 * restart handler at priority 128) and keep the SMC as the fallback.
	 * An SMC restart (MBSE = phra) intermittently never completes: the
	 * SMC takes the machine down but it does not come back, and the
	 * hardware watchdog that systemd-shutdown armed for the reboot never
	 * fires either, so the Mac stays off until it is power-cycled or
	 * reset over USB-C. On an M2 Mac mini that was 5 of 68 warm reboots;
	 * restarting through the watchdog bite instead, 0 of 70. The SMC is
	 * still told a restart is coming (macsmc_reboot_notify()) and still
	 * handles power-off.
	 *
	 * Where a watchdog reset counts as a crash the order is the other way
	 * round, see macsmc_wants_smc_restart().
	 */
	ret = ops->register_handler(&pdev->dev, SYS_OFF_MODE_RESTART,
				    reboot->smc_restart_first ? SYS_OFF_PRIO_HIGH :
								SYS_OFF_PRIO_DEFAULT,
				    macsmc_restart, reboot);
	if (ret)
		return dev_err_probe(&pdev->dev, ret, "Failed to register restart handler\n");

	ret = ops->register_notifier(&pdev->dev, &reboot->reboot_notify);
	if (ret)
		return dev_err_probe(&pdev->dev, ret, "Failed to register reboot notifier\n");

	mess = macsmc_read_mess(smc);
	trace_macsmc_reboot_mess(mess.valid, mess.error, mess.raw_value, mess.read_attempted);
	if (mess.valid && mess.raw_value)
		dev_info(&pdev->dev, "Last shutdown cause (MESS): 0x%02x\n", mess.raw_value);

	device_enable_async_suspend(&pdev->dev);
	dev_info(&pdev->dev, "Handling reboot and poweroff requests via SMC\n");

	return 0;
}

static int macsmc_reboot_probe(struct platform_device *pdev)
{
	struct device_node *root __free(device_node) = of_find_node_by_path("/");
	const struct macsmc_reboot_ops ops = {
		.register_handler = devm_register_sys_off_handler,
		.register_notifier = devm_register_reboot_notifier,
		.root = root,
	};

	return macsmc_reboot_probe_with_ops(pdev, &ops);
}

static const struct of_device_id macsmc_reboot_of_table[] = {
	{ .compatible = "apple,smc-reboot", },
	{}
};
MODULE_DEVICE_TABLE(of, macsmc_reboot_of_table);

static struct platform_driver macsmc_reboot_driver = {
	.driver = {
		.name = "macsmc-reboot",
		.of_match_table = macsmc_reboot_of_table,
		.dev_groups = macsmc_reboot_groups,
	},
	.probe = macsmc_reboot_probe,
};
module_platform_driver(macsmc_reboot_driver);

MODULE_LICENSE("Dual MIT/GPL");
MODULE_DESCRIPTION("Apple SMC reboot/poweroff driver");
MODULE_AUTHOR("Hector Martin <marcan@marcan.st>");

#if IS_ENABLED(CONFIG_POWER_RESET_MACSMC_KUNIT_TEST)
#include "macsmc-reboot-test.c"
#endif
