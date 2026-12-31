// SPDX-License-Identifier: (GPL-2.0-only OR MIT) AND GPL-2.0-only
/*
 * Apple SMC (System Management Controller) MFD driver
 *
 * Copyright The Asahi Linux Contributors
 */

#include <kunit/static_stub.h>

#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/hex.h>
#include <linux/io.h>
#include <linux/ioport.h>
#include <linux/iopoll.h>
#include <linux/ktime.h>
#include <linux/math.h>
#include <linux/mfd/core.h>
#include <linux/mfd/macsmc.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/overflow.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/soc/apple/rtkit.h>
#include <linux/soc/apple/sleep.h>
#include <linux/string.h>
#include <linux/suspend.h>
#include <clocksource/arm_arch_timer.h>
#include <asm/arch_timer.h>
#include <linux/unaligned.h>

#define SMC_ENDPOINT			0x20

/* We don't actually know the true size here but this seem reasonable */
#define SMC_SHMEM_SIZE			0x1000
#define SMC_MAX_SIZE			255

#define SMC_MSG_READ_KEY		0x10
#define SMC_MSG_WRITE_KEY		0x11
#define SMC_MSG_GET_KEY_BY_INDEX	0x12
#define SMC_MSG_GET_KEY_INFO		0x13
#define SMC_MSG_INITIALIZE		0x17
#define SMC_MSG_NOTIFICATION		0x18
#define SMC_MSG_RW_KEY			0x20

#define SMC_DATA			GENMASK_ULL(63, 32)
#define SMC_WSIZE			GENMASK_ULL(31, 24)
#define SMC_SIZE			GENMASK_ULL(23, 16)
#define SMC_ID				GENMASK_ULL(15, 12)
#define SMC_MSG				GENMASK_ULL(7, 0)
#define SMC_RESULT			SMC_MSG

#define SMC_TIMEOUT_MS		500
/* Restart and power-off go through atomic writes; give the SMC time. */
#define SMC_ATOMIC_TIMEOUT_MS	5000

/* WKTP wake type: 0 exits Silent Running / Power Nap for a full wake. */
#define SMC_WAKE_TYPE_FULL	0U

static const struct mfd_cell apple_smc_devs[] = {
	MFD_CELL_NAME("macsmc-input"),
	MFD_CELL_NAME("macsmc-power"),
	MFD_CELL_OF("macsmc-gpio", NULL, NULL, 0, 0, "apple,smc-gpio"),
	MFD_CELL_OF("macsmc-hwmon", NULL, NULL, 0, 0, "apple,smc-hwmon"),
	MFD_CELL_OF("macsmc-reboot", NULL, NULL, 0, 0, "apple,smc-reboot"),
	MFD_CELL_OF("macsmc-rtc", NULL, NULL, 0, 0, "apple,smc-rtc"),
};

/*
 * This profile (T6050, and T8152 when apple,notifications is set) exposes
 * notifications and the explicitly described outputs. It has no 'gP' GPIO cell:
 * its GPIOs are pcIO outputs, registered as "macsmc-gpio" from
 * apple_smc_described_devs.
 */
static const struct mfd_cell apple_smc_t6050_devs[] = {
	MFD_CELL_NAME("macsmc-input"),
	MFD_CELL_NAME("macsmc-power"),
	MFD_CELL_OF("macsmc-hwmon", NULL, NULL, 0, 0, "apple,smc-hwmon"),
};

/*
 * Cells registered only where the device tree describes them: the MFD core would otherwise
 * create an unbound device and warn that it found no node on every SMC without one. The pcIO
 * outputs and the second GPIO bank ('gp' keys) only exist on some SMCs.
 */
static const struct mfd_cell apple_smc_described_devs[] = {
	MFD_CELL_OF("macsmc-gpio", NULL, NULL, 0, 0, "apple,smc-pcio-gpio"),
	MFD_CELL_OF("macsmc-low-gpio", NULL, NULL, 0, 0, "apple,smc-low-gpio"),
};

/*
 * T6050's reboot/power-off and RTC, for a kernel that owns the machine (J775D, booted bare
 * metal), and the gP GPIO bank, which carries the J716s's N1 power line (gP13, the pwren-gpios
 * of its Wi-Fi/Bluetooth port). Registered only where the device tree describes them, so a T6050
 * device tree without them registers what it did before. The gP bank has a cell name of its own:
 * "macsmc-gpio" is the PCIO bank's, and the driver binds both by compatible.
 */
static const struct mfd_cell apple_smc_t6050_described_devs[] = {
	MFD_CELL_OF("macsmc-reboot", NULL, NULL, 0, 0, "apple,smc-reboot"),
	MFD_CELL_OF("macsmc-rtc", NULL, NULL, 0, 0, "apple,smc-rtc"),
	MFD_CELL_OF("macsmc-gp-gpio", NULL, NULL, 0, 0, "apple,smc-gpio"),
};

static int apple_smc_add_described_devices(struct apple_smc *smc, const struct mfd_cell *cells,
					   size_t count)
{
	struct device_node *np;
	size_t i;
	int ret;

	for (i = 0; i < count; i++) {
		np = of_get_compatible_child(smc->dev->of_node, cells[i].of_compatible);
		if (!np)
			continue;
		of_node_put(np);
		ret = devm_mfd_add_devices(smc->dev, PLATFORM_DEVID_NONE, &cells[i], 1,
					   NULL, 0, NULL);
		if (ret)
			return dev_err_probe(smc->dev, ret, "Failed to register %s\n",
					     cells[i].name);
	}

	return 0;
}

/*
 * T8152: temperatures and fans (hwmon; the fan keys are read-only unless the
 * unsafe fan_control parameter is set), power off/restart (reboot, which only
 * writes the MBSE key), and the wall clock (rtc, which reads CLKT and the
 * PMU rtc_offset cell). Notifications, GPIO and the power supply are not
 * qualified there yet.
 */
static const struct mfd_cell apple_smc_telemetry_devs[] = {
	MFD_CELL_OF("macsmc-hwmon", NULL, NULL, 0, 0, "apple,smc-hwmon"),
	MFD_CELL_OF("macsmc-reboot", NULL, NULL, 0, 0, "apple,smc-reboot"),
	MFD_CELL_OF("macsmc-rtc", NULL, NULL, 0, 0, "apple,smc-rtc"),
};

static void apple_smc_read_sram(struct apple_smc *smc, void *buf, size_t size)
{
	if (IS_ENABLED(CONFIG_MFD_MACSMC_KUNIT_TEST))
		KUNIT_STATIC_STUB_REDIRECT(apple_smc_read_sram, smc, buf, size);
	memcpy_fromio(buf, smc->shmem.iomem, size);
}

/* In a noirq phase the mailbox's interrupt is off, so its reply has to be fetched. */
static bool apple_smc_reply_arrived(struct apple_smc *smc)
{
	apple_rtkit_poll(smc->rtk);

	return completion_done(&smc->cmd_done);
}

/* Must precede SRAM writes as well as command publication. Other profiles
 * retain their original method; this is not permanent reboot atomic_mode.
 */
static int apple_smc_saved_guard(struct apple_smc *smc)
{
	if (!smc->saved_enabled)
		return 0;
	if (READ_ONCE(smc->saved_fault))
		return READ_ONCE(smc->saved_fault);
	if (smc->saved_blocked || smp_load_acquire(&smc->saved_pending) || smc->saved_recovery)
		return -EBUSY;
	if (smc->ap_notified)
		return -EAGAIN;
	return 0;
}

static int apple_smc_cmd_locked(struct apple_smc *smc, u64 cmd, u64 arg,
				  u64 size, u64 wsize, u32 *ret_data)
{
	u8 result;
	int ret;
	u64 msg;

	lockdep_assert_held(&smc->mutex);
	if (IS_ENABLED(CONFIG_MFD_MACSMC_KUNIT_TEST))
		KUNIT_STATIC_STUB_REDIRECT(apple_smc_cmd_locked, smc, cmd, arg, size, wsize,
					   ret_data);

	ret = apple_smc_saved_guard(smc);
	if (ret)
		return ret;
	if (smc->boot_stage != APPLE_SMC_INITIALIZED)
		return -EIO;
	if (smc->atomic_mode)
		return -EIO;
	/* Between the AP power notices the firmware expects no commands. */
	if (smc->ap_notified)
		return -EAGAIN;

	reinit_completion(&smc->cmd_done);

	smc->msg_id = (smc->msg_id + 1) & 0xf;
	msg = (FIELD_PREP(SMC_MSG, cmd) |
	       FIELD_PREP(SMC_SIZE, size) |
	       FIELD_PREP(SMC_WSIZE, wsize) |
	       FIELD_PREP(SMC_ID, smc->msg_id) |
	       FIELD_PREP(SMC_DATA, arg));

	if (smc->saved_enabled)
		smp_store_release(&smc->saved_pending, true);
	ret = apple_rtkit_send_message(smc->rtk, SMC_ENDPOINT, msg, NULL, false);
	if (ret) {
		if (smc->saved_enabled)
			smp_store_release(&smc->saved_pending, false); /* definitely never posted */
		dev_err(smc->dev, "Failed to send command\n");
		return ret;
	}

	if (smc->polled) {
		bool done;

		ret = read_poll_timeout(apple_smc_reply_arrived, done, done, 100,
					SMC_TIMEOUT_MS * USEC_PER_MSEC, false, smc);
	} else {
		ret = wait_for_completion_timeout(&smc->cmd_done,
						  msecs_to_jiffies(SMC_TIMEOUT_MS)) > 0 ?
		      0 : -ETIMEDOUT;
	}
	if (ret) {
		dev_err(smc->dev, "Command timed out (%llx)", msg);
		return -ETIMEDOUT;
	}

	if (FIELD_GET(SMC_ID, smc->cmd_ret) != smc->msg_id) {
		dev_err(smc->dev, "Command sequence mismatch (expected %d, got %d)\n",
			smc->msg_id, (unsigned int)FIELD_GET(SMC_ID, smc->cmd_ret));
		return -EIO;
	}

	result = FIELD_GET(SMC_RESULT, smc->cmd_ret);
	if (result)
		return -EIO;

	if (ret_data)
		*ret_data = FIELD_GET(SMC_DATA, smc->cmd_ret);

	return FIELD_GET(SMC_SIZE, smc->cmd_ret);
}

static int apple_smc_cmd(struct apple_smc *smc, u64 cmd, u64 arg,
			 u64 size, u64 wsize, u32 *ret_data)
{
	guard(mutex)(&smc->mutex);

	return apple_smc_cmd_locked(smc, cmd, arg, size, wsize, ret_data);
}

static int apple_smc_rw_locked(struct apple_smc *smc, smc_key key,
				const void *wbuf, size_t wsize,
				void *rbuf, size_t rsize)
{
	u64 smc_size, smc_wsize;
	u32 rdata;
	int ret;
	u64 cmd;

	lockdep_assert_held(&smc->mutex);

	ret = apple_smc_saved_guard(smc);
	if (ret)
		return ret;
	if (rsize > SMC_MAX_SIZE)
		return -EINVAL;
	if (wsize > SMC_MAX_SIZE)
		return -EINVAL;

	if (rsize && wsize) {
		cmd = SMC_MSG_RW_KEY;
		memcpy_toio(smc->shmem.iomem, wbuf, wsize);
		smc_size = rsize;
		smc_wsize = wsize;
	} else if (wsize && !rsize) {
		cmd = SMC_MSG_WRITE_KEY;
		memcpy_toio(smc->shmem.iomem, wbuf, wsize);
		/*
		 * Setting size to the length we want to write and wsize to 0
		 * looks silly but that's how the SMC protocol works ¯\_(ツ)_/¯
		 */
		smc_size = wsize;
		smc_wsize = 0;
	} else if (!wsize && rsize) {
		cmd = SMC_MSG_READ_KEY;
		smc_size = rsize;
		smc_wsize = 0;
	} else {
		return -EINVAL;
	}

	ret = apple_smc_cmd_locked(smc, cmd, key, smc_size, smc_wsize, &rdata);
	if (ret < 0)
		return ret;

	if (rsize && ret > rsize)
		return -EIO;

	if (rsize) {
		/*
		 * Small data <= 4 bytes is returned as part of the reply
		 * message which is sent over the mailbox FIFO. Everything
		 * bigger has to be copied from SRAM which is mapped as
		 * Device memory.
		 */
		if (rsize <= 4)
			memcpy(rbuf, &rdata, ret);
		else
			apple_smc_read_sram(smc, rbuf, ret);
	}

	return ret;
}

int apple_smc_read(struct apple_smc *smc, smc_key key, void *buf, size_t size)
{
	if (IS_ENABLED(CONFIG_MFD_MACSMC_KUNIT_TEST))
		KUNIT_STATIC_STUB_REDIRECT(apple_smc_read, smc, key, buf, size);

	guard(mutex)(&smc->mutex);

	return apple_smc_rw_locked(smc, key, NULL, 0, buf, size);
}
EXPORT_SYMBOL(apple_smc_read);

int apple_smc_write(struct apple_smc *smc, smc_key key, const void *buf, size_t size)
{
	if (IS_ENABLED(CONFIG_MFD_MACSMC_KUNIT_TEST))
		KUNIT_STATIC_STUB_REDIRECT(apple_smc_write, smc, key, buf, size);

	guard(mutex)(&smc->mutex);

	return apple_smc_rw_locked(smc, key, buf, size, NULL, 0);
}
EXPORT_SYMBOL(apple_smc_write);

int apple_smc_rw(struct apple_smc *smc, smc_key key, const void *wbuf, size_t wsize,
		 void *rbuf, size_t rsize)
{
	guard(mutex)(&smc->mutex);

	return apple_smc_rw_locked(smc, key, wbuf, wsize, rbuf, rsize);
}
EXPORT_SYMBOL(apple_smc_rw);

int apple_smc_get_key_by_index(struct apple_smc *smc, int index, smc_key *key)
{
	u32 data;
	int ret;

	if (index < 0 || index >= smc->key_count)
		return -EINVAL;

	ret = apple_smc_cmd(smc, SMC_MSG_GET_KEY_BY_INDEX, index, 0, 0, &data);
	if (ret < 0)
		return ret;

	*key = swab32(data);
	return ret;
}
EXPORT_SYMBOL(apple_smc_get_key_by_index);

int apple_smc_get_key_info(struct apple_smc *smc, smc_key key, struct apple_smc_key_info *info)
{
	u8 key_info[6];
	int ret;

	if (IS_ENABLED(CONFIG_MFD_MACSMC_KUNIT_TEST))
		KUNIT_STATIC_STUB_REDIRECT(apple_smc_get_key_info, smc, key, info);

	/* Keep the shared reply buffer stable until its metadata is copied. */
	guard(mutex)(&smc->mutex);
	ret = apple_smc_cmd_locked(smc, SMC_MSG_GET_KEY_INFO, key, 0, 0, NULL);
	if (ret >= 0 && info) {
		apple_smc_read_sram(smc, key_info, sizeof(key_info));
		info->size = key_info[0];
		info->type_code = get_unaligned_be32(&key_info[1]);
		info->flags = key_info[5];
	}
	return ret;
}
EXPORT_SYMBOL(apple_smc_get_key_info);

int apple_smc_enter_atomic(struct apple_smc *smc)
{
	guard(mutex)(&smc->mutex);
	int ret = apple_smc_saved_guard(smc);

	if (ret)
		return ret;

	/*
	 * Disable notifications since this is called before shutdown and no
	 * notification handler will be able to handle the notification
	 * using atomic operations only. Also ignore any failure here
	 * because we're about to shut down or reboot anyway.
	 * We can't use apple_smc_write_flag here since that would try to lock
	 * smc->mutex again.
	 */
	const u8 flag = 0;

	apple_smc_rw_locked(smc, SMC_KEY(NTAP), &flag, sizeof(flag), NULL, 0);

	smc->atomic_mode = true;

	return 0;
}
EXPORT_SYMBOL(apple_smc_enter_atomic);

int apple_smc_write_atomic(struct apple_smc *smc, smc_key key, const void *buf, size_t size)
{
	guard(spinlock_irqsave)(&smc->lock);
	u8 result;
	int ret, poll_ret;
	u64 msg;
	ktime_t t0;
	s64 us;

	ret = apple_smc_saved_guard(smc);
	if (ret)
		return ret;
	if (size > SMC_MAX_SIZE || size == 0)
		return -EINVAL;

	if (smc->boot_stage != APPLE_SMC_INITIALIZED)
		return -EIO;
	if (!smc->atomic_mode)
		return -EIO;
	/*
	 * A poll timeout or a mismatched reply does not cancel the command or
	 * release its SRAM. Its late reply does: take it if it has arrived.
	 */
	if (smc->atomic_pending) {
		/* Wait for the earlier command's late reply instead of giving up. */
		ret = read_poll_timeout_atomic(apple_rtkit_poll, poll_ret,
					       poll_ret < 0 || !smc->atomic_pending,
					       100, SMC_ATOMIC_TIMEOUT_MS * USEC_PER_MSEC,
					       false, smc->rtk);
		if (poll_ret < 0 || smc->atomic_pending) {
			dev_err(smc->dev, "atomic: earlier command still pending (%d/%d)\n",
				ret, poll_ret);
			return -EBUSY;
		}
		dev_warn(smc->dev, "atomic: earlier command's reply arrived late\n");
	}

	memcpy_toio(smc->shmem.iomem, buf, size);
	smc->msg_id = (smc->msg_id + 1) & 0xf;
	msg = (FIELD_PREP(SMC_MSG, SMC_MSG_WRITE_KEY) |
	       FIELD_PREP(SMC_SIZE, size) |
	       FIELD_PREP(SMC_ID, smc->msg_id) |
	       FIELD_PREP(SMC_DATA, key));
	smc->atomic_pending = true;

	ret = apple_rtkit_send_message(smc->rtk, SMC_ENDPOINT, msg, NULL, true);
	if (ret < 0) {
		/* Never sent, so no reply will release the buffer. */
		smc->atomic_pending = false;
		dev_err(smc->dev, "Failed to send command (%d)\n", ret);
		return ret;
	}

	t0 = ktime_get();
	ret = read_poll_timeout_atomic(apple_rtkit_poll, poll_ret,
				       poll_ret < 0 || !smc->atomic_pending,
				       100, SMC_ATOMIC_TIMEOUT_MS * USEC_PER_MSEC,
				       false, smc->rtk);
	us = ktime_us_delta(ktime_get(), t0);
	if (us > 100 * USEC_PER_MSEC || ret < 0 || smc->atomic_pending)
		dev_warn(smc->dev, "atomic: key %p4ch reply after %lld us (ret %d)\n",
			 &key, us, ret);
	if (poll_ret < 0) {
		dev_err(smc->dev, "RTKit poll failed (%llx)", msg);
		return poll_ret;
	}
	if (ret < 0 || smc->atomic_pending) {
		dev_err(smc->dev, "Atomic SMC command timed out (%llx)\n", msg);
		return -ETIMEDOUT;
	}

	if (FIELD_GET(SMC_ID, smc->cmd_ret) != smc->msg_id) {
		/* This response cannot resolve ownership of the published command. */
		smc->atomic_pending = true;
		dev_err(smc->dev, "Command sequence mismatch (expected %d, got %d)\n",
			smc->msg_id, (unsigned int)FIELD_GET(SMC_ID, smc->cmd_ret));
		return -EIO;
	}

	result = FIELD_GET(SMC_RESULT, smc->cmd_ret);
	if (result)
		return -EIO;

	return FIELD_GET(SMC_SIZE, smc->cmd_ret);
}
EXPORT_SYMBOL(apple_smc_write_atomic);

static void apple_smc_rtkit_crashed(void *cookie, const void *bfr, size_t bfr_len)
{
	struct apple_smc *smc = cookie;

	smc->boot_stage = APPLE_SMC_ERROR_CRASHED;
	dev_err(smc->dev, "SMC crashed! Your system will reboot in a few seconds...\n");
}

static int apple_smc_rtkit_shmem_setup(void *cookie, struct apple_rtkit_shmem *bfr)
{
	struct apple_smc *smc = cookie;
	size_t bfr_end;

	if (!bfr->iova) {
		dev_err(smc->dev, "RTKit wants a RAM buffer\n");
		return -EIO;
	}

	if (check_add_overflow(bfr->iova, bfr->size - 1, &bfr_end))
		return -EFAULT;

	if (bfr->iova < smc->sram->start || bfr->iova > smc->sram->end ||
	    bfr_end > smc->sram->end) {
		dev_err(smc->dev, "RTKit buffer request outside SRAM region: [0x%llx, 0x%llx]\n",
			(unsigned long long)bfr->iova,
			(unsigned long long)bfr_end);
		return -EFAULT;
	}

	bfr->iomem = smc->sram_base + (bfr->iova - smc->sram->start);
	bfr->is_mapped = true;

	return 0;
}

static bool apple_smc_rtkit_recv_early(void *cookie, u8 endpoint, u64 message)
{
	struct apple_smc *smc = cookie;

	if (endpoint != SMC_ENDPOINT) {
		dev_warn(smc->dev, "Received message for unknown endpoint 0x%x\n", endpoint);
		return false;
	}

	if (smc->boot_stage == APPLE_SMC_BOOTING) {
		int ret;

		smc->shmem.iova = message;
		smc->shmem.size = SMC_SHMEM_SIZE;
		ret = apple_smc_rtkit_shmem_setup(smc, &smc->shmem);
		if (ret < 0) {
			smc->boot_stage = APPLE_SMC_ERROR_NO_SHMEM;
			dev_err(smc->dev, "Failed to initialize shared memory (%d)\n", ret);
		} else {
			smc->boot_stage = APPLE_SMC_INITIALIZED;
		}
		complete(&smc->init_done);
	} else if (FIELD_GET(SMC_MSG, message) == SMC_MSG_NOTIFICATION) {
		atomic_inc(&smc->notifications);
		/* Handle these in the RTKit worker thread */
		return false;
	} else {
		if (smc->saved_enabled && (!smc->atomic_mode ||
					 smp_load_acquire(&smc->saved_pending))) {
			if (!smp_load_acquire(&smc->saved_pending) ||
			    FIELD_GET(SMC_ID, message) != smc->msg_id) {
				if (!smc->saved_fault)
					smc->saved_unexpected = message;
				WRITE_ONCE(smc->saved_fault, -EPROTO);
				return true; /* preserve pending ID/SRAM and first evidence */
			}
			smc->cmd_ret = message;
			smp_store_release(&smc->saved_pending, false);
			if (!smc->saved_scope)
				complete(&smc->cmd_done);
			return true;
		}
		smc->cmd_ret = message;
		if (smc->atomic_pending)
			smc->atomic_pending = false;
		else
			complete(&smc->cmd_done);
	}

	return true;
}

static void apple_smc_rtkit_recv(void *cookie, u8 endpoint, u64 message,
				 u64 received_ns)
{
	struct apple_smc *smc = cookie;

	if (endpoint != SMC_ENDPOINT) {
		dev_warn(smc->dev, "Received message for unknown endpoint 0x%x\n", endpoint);
		return;
	}

	if (FIELD_GET(SMC_MSG, message) != SMC_MSG_NOTIFICATION) {
		dev_warn(smc->dev, "Received unknown message from worker: 0x%llx\n", message);
		return;
	}

	blocking_notifier_call_chain(&smc->event_handlers, FIELD_GET(SMC_DATA, message),
				     &received_ns);
}

static const struct apple_rtkit_ops apple_smc_rtkit_ops = {
	.crashed = apple_smc_rtkit_crashed,
	.recv_message_timed = apple_smc_rtkit_recv,
	.recv_message_early = apple_smc_rtkit_recv_early,
	.shmem_setup = apple_smc_rtkit_shmem_setup,
};

static void apple_smc_rtkit_shutdown(void *data)
{
	struct apple_smc *smc = data;

	/* Shut down SMC firmware, if it's not completely wedged */
	if (!apple_smc_saved_guard(smc) && apple_rtkit_is_running(smc->rtk))
		apple_rtkit_quiesce(smc->rtk);
}

static void apple_smc_disable_notifications(void *data)
{
	struct apple_smc *smc = data;

	apple_smc_write_flag(smc, SMC_KEY(NTAP), false);
}

struct apple_smc_wake_reason {
	u8 bit;
	const char *name;
};

/*
 * MBSW's bits, as the smc-pmu node's event_name properties number them, each list ending at an
 * entry without a name. Only the SoCs with a deep sleep read MBSW.
 */
static const struct apple_smc_wake_reason apple_smc_t8140_wake_reasons[] = {
	{ 0, "pwrbtn" }, { 9, "ipd_touch" }, { 10, "lid" }, { 16, "ipd_kbd" },
	{ 18, "charger" }, { 23, "wifibt" }, { 40, "acattach" }, { 41, "acdetach" },
	{ 42, "USB-C_plug" }, { 43, "USB2_plug" }, { 44, "USB2_wake" }, { 45, "aupo" },
	{ 48, "rtc" }, { }
};

/* The J713's */
static const struct apple_smc_wake_reason apple_smc_t8132_wake_reasons[] = {
	{ 0, "pwrbtn" }, { 8, "lid" }, { 11, "charger" }, { 12, "ipd" }, { 13, "wifibt" },
	{ 40, "acattach" }, { 41, "acdetach" }, { 42, "USB-C_plug" }, { 43, "USB2_plug" },
	{ 44, "USB2_wake" }, { 45, "aupo" }, { 48, "rtc" }, { }
};

/* The T6000's (M1 Pro) */
static const struct apple_smc_wake_reason apple_smc_t6000_wake_reasons[] = {
	{ 0, "pwrbtn" }, { 8, "lid" }, { 9, "charger" }, { 10, "codec" }, { 11, "wifibt" },
	{ 12, "trackpadkeyboard" }, { 14, "sdconn" }, { 40, "acattach" }, { 41, "acdetach" },
	{ 42, "USB-C_plug" }, { 43, "USB2_plug" }, { 44, "USB2_wake" }, { 45, "aupo" },
	{ 48, "rtc" }, { }
};
/*
 * The state the RTKit callbacks use. A message can arrive as soon as the
 * RTKit is initialised, so this is set up before that.
 */
static void apple_smc_init_state(struct apple_smc *smc)
{
	mutex_init(&smc->mutex);
	spin_lock_init(&smc->lock);
	init_completion(&smc->init_done);
	init_completion(&smc->cmd_done);
	BLOCKING_INIT_NOTIFIER_HEAD(&smc->event_handlers);
	smc->boot_stage = APPLE_SMC_BOOTING;
}

/* A board's own numbering, from its device tree (apple,wake-reasons and their names) */
static const struct apple_smc_wake_reason *apple_smc_dt_wake_reasons(struct device *dev)
{
	struct device_node *np = dev->of_node;
	struct apple_smc_wake_reason *r;
	int i, n;

	n = of_property_count_u32_elems(np, "apple,wake-reasons");
	if (n <= 0 || n != of_property_count_strings(np, "apple,wake-reason-names"))
		return NULL;
	r = devm_kcalloc(dev, n + 1, sizeof(*r), GFP_KERNEL);
	if (!r)
		return NULL;
	for (i = 0; i < n; i++) {
		u32 bit;

		if (of_property_read_u32_index(np, "apple,wake-reasons", i, &bit) || bit > 63 ||
		    of_property_read_string_index(np, "apple,wake-reason-names", i, &r[i].name))
			return NULL;
		r[i].bit = bit;
	}
	return r;
}

static int apple_smc_wake_reason_bit(const struct apple_smc *smc, const char *name);
static bool apple_smc_radio_wake_relay(const struct apple_smc *smc);

/* The wake reasons, alone in a wake record, that the board takes as a dark wake. */
static u64 apple_smc_dt_dark_wakes(struct apple_smc *smc)
{
	struct device_node *np = smc->dev->of_node;
	const char *name;
	u64 mask = 0;
	int i, n, bit;

	n = of_property_count_strings(np, "apple,dark-wake-reasons");
	for (i = 0; i < n; i++) {
		if (of_property_read_string_index(np, "apple,dark-wake-reasons", i, &name))
			return 0;
		bit = apple_smc_wake_reason_bit(smc, name);
		if (bit < 0) {
			dev_warn(smc->dev, "dark wake reason %s is not a wake reason here: no dark wakes\n",
				 name);
			return 0;
		}
		mask |= BIT_ULL(bit);
	}
	return mask;
}

static void apple_smc_write_full_wake(struct apple_smc *smc)
{
	int ret;

	ret = apple_smc_write_u8(smc, SMC_KEY(WKTP), SMC_WAKE_TYPE_FULL);
	if (ret < 0)
		dev_warn(smc->dev, "Failed to write WKTP = %u: %d\n",
			 SMC_WAKE_TYPE_FULL, ret);
}

static void apple_smc_probe_wktp(struct apple_smc *smc)
{
	struct apple_smc_key_info info;
	int ret;

	ret = apple_smc_get_key_info(smc, SMC_KEY(WKTP), &info);
	if (ret < 0 || info.size != sizeof(u8) ||
	    !(info.flags & APPLE_SMC_WRITABLE))
		return;

	smc->has_wktp = true;
	apple_smc_write_full_wake(smc);
}

/* Whether the device tree has the sleep controller @compatible and leaves it enabled. */
static bool apple_smc_sleep_controller_available(const char *compatible)
{
	struct device_node *np = of_find_compatible_node(NULL, NULL, compatible);
	bool available = np && of_device_is_available(np);

	of_node_put(np);
	return available;
}

/* pmVC as the boot left it, next to what apple,sleep-pmvc has the sleep commit write. */
static void apple_smc_sleep_pmvc_report(struct apple_smc *smc)
{
	u32 cur;
	int ret = apple_smc_read_u32(smc, SMC_KEY(pmVC), &cur);

	if (ret)
		dev_dbg(smc->dev, "pmVC unreadable (%d); the sleep commit writes %#x\n", ret,
			smc->sleep_pmvc);
	else
		dev_dbg(smc->dev, "pmVC %#x at boot; the sleep commit writes %#x\n", cur,
			smc->sleep_pmvc);
}

static atomic64_t apple_smc_bind_gen;
static int apple_smc_pm_notify(struct notifier_block *nb, unsigned long action, void *data);
static void apple_smc_unregister_pm_notifier(void *data);

/* The SMC endpoint started and initialised after the RTKit wake: probe, hibernation restore. */
static int apple_smc_start(struct apple_smc *smc)
{
	int ret;

	ret = apple_rtkit_start_ep(smc->rtk, SMC_ENDPOINT);
	if (ret)
		return dev_err_probe(smc->dev, ret, "Failed to start SMC endpoint");

	reinit_completion(&smc->init_done);
	ret = apple_rtkit_send_message(smc->rtk, SMC_ENDPOINT,
				       FIELD_PREP(SMC_MSG, SMC_MSG_INITIALIZE), NULL, false);
	if (ret)
		return dev_err_probe(smc->dev, ret, "Failed to send init message");

	if (wait_for_completion_timeout(&smc->init_done, msecs_to_jiffies(SMC_TIMEOUT_MS)) == 0) {
		dev_err(smc->dev, "Timed out initializing SMC");
		return -ETIMEDOUT;
	}

	if (smc->boot_stage != APPLE_SMC_INITIALIZED) {
		dev_err(smc->dev, "SMC failed to boot successfully, boot stage=%d\n",
			smc->boot_stage);
		return -EIO;
	}

	/* Restore reuses the device but starts a new session with its own key table. */
	smc->bind_gen = atomic64_inc_return(&apple_smc_bind_gen);
	return 0;
}

static int apple_smc_read_key_count(struct apple_smc *smc)
{
	__be32 count;
	int ret;

	ret = apple_smc_read(smc, SMC_KEY(#KEY), &count, sizeof(count));
	if (ret >= 0 && ret != sizeof(count))
		ret = -EIO;
	if (ret < 0)
		return dev_err_probe(smc->dev, ret, "Failed to get key count");
	smc->key_count = be32_to_cpu(count);
	return 0;
}

static bool apple_smc_saved_late_notice(const struct device_node *np)
{
	const char *compat;

	if (of_property_read_bool(np, "apple,sleep-late-notice"))
		return true;

	/*
	 * Legacy gen-1 DTBs (e.g. J413 fw27) omit apple,sleep-late-notice while
	 * still deferring the SMC sleep notice via smc_gen1_keys. Match only the
	 * most-specific compatible (index 0) so newer SoCs that list
	 * "apple,t8103-smc" solely as a fallback stay on the standard transport.
	 */
	if (of_property_read_string_index(np, "compatible", 0, &compat))
		return false;

	return !strcmp(compat, "apple,t8103-smc") ||
	       !strcmp(compat, "apple,t8112-smc") ||
	       !strcmp(compat, "apple,t6020-smc");
}

static bool apple_smc_telemetry_only(const struct device_node *np)
{
	return of_device_is_compatible(np, "apple,t8152-smc") &&
	       !of_property_read_bool(np, "apple,notifications");
}

static int apple_smc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct apple_smc *smc;
	bool described;
	int ret;

	smc = devm_kzalloc(dev, sizeof(*smc), GFP_KERNEL);
	if (!smc)
		return -ENOMEM;
	smc->wake_reasons = apple_smc_dt_wake_reasons(dev);
	smc->wake_reasons_described = !!smc->wake_reasons;
	if (!smc->wake_reasons) {
		dev_warn_once(dev,
			      "DT missing apple,wake-reasons; using legacy fallback wake table\n");
		if (of_device_is_compatible(dev->of_node, "apple,t6000-smc"))
			smc->wake_reasons = apple_smc_t6000_wake_reasons;
		else if (of_device_is_compatible(dev->of_node, "apple,t8132-smc"))
			smc->wake_reasons = apple_smc_t8132_wake_reasons;
		else
			smc->wake_reasons = apple_smc_t8140_wake_reasons;
	}
	smc->sleep_wake_type = of_property_read_bool(dev->of_node, "apple,sleep-wake-type");
	smc->sleep_pmvc_set = !of_property_read_u32(dev->of_node, "apple,sleep-pmvc",
						    &smc->sleep_pmvc);
	ret = of_property_read_variable_u32_array(dev->of_node, "apple,sleep-low-pins",
						  smc->sleep_low_pins, 1,
						  ARRAY_SIZE(smc->sleep_low_pins));
	smc->sleep_low_pin_count = ret > 0 ? ret : 0;

	apple_smc_init_state(smc);
	smc->dev = &pdev->dev;
	smc->saved_enabled = (apple_t6050_sleep_described() &&
		of_device_is_compatible(dev->of_node, "apple,t6050-smc")) ||
		apple_sleep_smc_policy_described();
	smc->dark_wake_mask = apple_smc_dt_dark_wakes(smc);
	/*
	 * A late notice (apple,sleep-late-notice) needs the bounded, IRQ-independent
	 * transport too: the SMC hears last, after SEP and the other coprocessors stopped.
	 */
	if (apple_smc_saved_late_notice(dev->of_node))
		smc->saved_enabled = true;
	/*
	 * As is T6000's, on a board whose device tree enables its sleep controller.
	 * T6001 shares the T6000 SMC and its sleep operations.
	 */
	if (of_device_is_compatible(dev->of_node, "apple,t6000-smc") &&
	    (apple_smc_sleep_controller_available("apple,t6000-sleep") ||
	     apple_smc_sleep_controller_available("apple,t6001-sleep")))
		smc->saved_enabled = true;
	smc->sram_base = devm_platform_get_and_ioremap_resource(pdev, 1, &smc->sram);
	if (IS_ERR(smc->sram_base))
		return dev_err_probe(dev, PTR_ERR(smc->sram_base), "Failed to map SRAM region");

	if (smc->saved_enabled)
		smc->rtk = devm_apple_rtkit_init_m5_saved(dev, smc, NULL, 0, &apple_smc_rtkit_ops);
	else
		smc->rtk = devm_apple_rtkit_init(dev, smc, NULL, 0, &apple_smc_rtkit_ops);
	if (IS_ERR(smc->rtk))
		return dev_err_probe(dev, PTR_ERR(smc->rtk), "Failed to initialize RTKit");

	ret = apple_rtkit_wake(smc->rtk);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to wake up SMC");

	ret = devm_add_action_or_reset(dev, apple_smc_rtkit_shutdown, smc);
	if (ret)
		return ret;

	ret = apple_smc_start(smc);
	if (ret)
		return ret;

	dev_set_drvdata(&pdev->dev, smc);

	ret = apple_smc_read_key_count(smc);
	if (ret)
		return ret;

	if (smc->sleep_pmvc_set)
		apple_smc_sleep_pmvc_report(smc);

	/*
	 * T8152: key reads, writes, and DT-described pcIO outputs are
	 * qualified by default; notifications, power supply and input are
	 * opted in via apple,notifications on the SMC node.
	 */
	if (apple_smc_telemetry_only(dev->of_node)) {
		ret = devm_mfd_add_devices(smc->dev, PLATFORM_DEVID_NONE,
					   apple_smc_telemetry_devs,
					   ARRAY_SIZE(apple_smc_telemetry_devs),
					   NULL, 0, NULL);
		if (ret)
			return dev_err_probe(smc->dev, ret, "Failed to register sub-devices");

		return apple_smc_add_described_devices(smc, apple_smc_described_devs,
						       ARRAY_SIZE(apple_smc_described_devs));
	}

	ret = devm_device_init_wakeup(dev);
	if (ret)
		return ret;

	/* Enable notifications */
	apple_smc_write_flag(smc, SMC_KEY(NTAP), true);
	ret = devm_add_action_or_reset(dev, apple_smc_disable_notifications, smc);
	if (ret)
		return ret;

	apple_smc_probe_wktp(smc);

	smc->pm_nb.notifier_call = apple_smc_pm_notify;
	ret = register_pm_notifier(&smc->pm_nb);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, apple_smc_unregister_pm_notifier, smc);
	if (ret)
		return ret;

	described = of_device_is_compatible(dev->of_node, "apple,t6050-smc") ||
		    of_device_is_compatible(dev->of_node, "apple,t8152-smc");
	if (described)
		ret = devm_mfd_add_devices(smc->dev, PLATFORM_DEVID_NONE,
					 apple_smc_t6050_devs,
					 ARRAY_SIZE(apple_smc_t6050_devs), NULL, 0, NULL);
	else
		ret = devm_mfd_add_devices(smc->dev, PLATFORM_DEVID_NONE,
					 apple_smc_devs, ARRAY_SIZE(apple_smc_devs),
					 NULL, 0, NULL);
	if (ret)
		return dev_err_probe(smc->dev, ret, "Failed to register sub-devices");

	ret = apple_smc_add_described_devices(smc, apple_smc_described_devs,
					      ARRAY_SIZE(apple_smc_described_devs));
	if (!ret && described)
		ret = apple_smc_add_described_devices(smc, apple_smc_t6050_described_devs,
						      ARRAY_SIZE(apple_smc_t6050_described_devs));
	if (ret)
		return ret;
	/* The SMC relays the radios' wake in a firmware sleep: apple_sleep_radio_wake_relayed() */
	apple_sleep_set_radio_wake_relay(apple_smc_radio_wake_relay(smc));
	return 0;
}

static const struct of_device_id apple_smc_of_match[] = {
	{ .compatible = "apple,t8152-smc" },
	{ .compatible = "apple,t6050-smc" },
	{ .compatible = "apple,t8103-smc" },
	{ .compatible = "apple,smc" },
	{},
};
MODULE_DEVICE_TABLE(of, apple_smc_of_match);

/*
 * The SMC keeps running through a firmware-driven suspend. It is told first and
 * stops last, and on a wake it hears first. In order, measured on T8140 and
 * unverified on other SoCs: MBSE = slpw before any other coprocessor is told;
 * MBSE = slpa and the AP power notice after all the others; on a wake the notice,
 * MBSE and MBSW read, MBSE = waka. The noirq phases give that order whatever the
 * device order is, so these commands poll. What the values mean is inferred
 * from their letters.
 *
 * SMC.OutboxNotEmpty wakes the SoC while anything waits in the outbox. An event that arrives
 * during the sleep's entry (the lid, a key) is left there, so the sleep returns at once.
 *
 * The debug link's cut, on a debug cable only, makes the SMC see a cable pulled and plugged
 * back. With the cut after slpw, the SMC woke the AP right after the commit, for USB-C_plug
 * or acdetach, in every such sleep (J700, 223 of 223), even with its outbox quiet for 500 ms
 * before the notice. A sleep that cuts the link warns the SMC only after the cut.
 */

/* The gaps macOS leaves before the AP idle notice and after it. */
#define SMC_SLEEP_ARM_MS	6
#define SMC_SLEEP_IDLE_MS	30
/*
 * Between a late warning (a sleep that cut the debug link) and slpa. macOS's shortest gap
 * was 770 ms; the warning at .prepare leaves 150-500 ms, and those sleeps run to the alarm.
 */
#define SMC_SLEEP_WARN_MS	200

/* After the debug link's cut. No message came in it in any logged sleep. */
#define SMC_OUTBOX_QUIET_MS	100
#define SMC_OUTBOX_SETTLE_MS	5000

static int apple_smc_ap_power(struct apple_smc *smc, bool on)
{
	if (IS_ENABLED(CONFIG_MFD_MACSMC_KUNIT_TEST))
		KUNIT_STATIC_STUB_REDIRECT(apple_smc_ap_power, smc, on);

	return smc->polled ? apple_rtkit_ap_power_noirq(smc->rtk, on) :
			     apple_rtkit_ap_power(smc->rtk, on);
}

static void apple_smc_set_ap_notified(struct apple_smc *smc, bool notified)
{
	guard(mutex)(&smc->mutex);

	smc->ap_notified = notified;
}

static void apple_smc_set_polled(struct apple_smc *smc, bool polled)
{
	guard(mutex)(&smc->mutex);

	smc->polled = polled;
}

/*
 * A key write from another driver's noirq callbacks. SMC traffic is interrupt driven everywhere
 * else; this is the one exception, for a write that has to be made while a device's PCIe port is
 * down in the noirq phase (an endpoint's reset given before the PCI core restores the port, or
 * one replayed after the port's shutdown before sleep). The mailbox's interrupt is off there, so
 * the reply is fetched, as this driver fetches its own in its noirq callbacks. A device link
 * orders the caller's noirq suspend before this device's and its noirq resume after it; the
 * caller must not sleep around the call.
 */
int apple_smc_write_noirq(struct apple_smc *smc, smc_key key, const void *buf, size_t size)
{
	int ret;

	apple_smc_set_polled(smc, true);
	ret = apple_smc_write(smc, key, buf, size);
	apple_smc_set_polled(smc, false);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_smc_write_noirq);

int apple_smc_warm_reset_parse(struct device_node *np, struct apple_smc_warm_reset *wr)
{
	struct of_phandle_args fn;
	int count, i;

	memset(wr, 0, sizeof(*wr));
	if (!np || of_parse_phandle_with_fixed_args(np, "apple,function-warm-reset", 2, 0, &fn))
		return -ENODEV;
	wr->smc = of_find_device_by_node(fn.np);
	of_node_put(fn.np);
	if (!wr->smc)
		return -ENODEV;
	count = of_property_count_u32_elems(np, "apple,warm-reset-writes");
	if (count < 2 || count % 2 || count > ARRAY_SIZE(wr->writes) ||
	    of_property_read_u32_array(np, "apple,warm-reset-writes", wr->writes, count))
		goto bad;
	for (i = 1; i < count; i += 2)
		if (wr->writes[i] > 100 * USEC_PER_MSEC)
			goto bad;
	wr->key = fn.args[0];
	wr->count = count / 2;
	return 0;
bad:
	apple_smc_warm_reset_put(wr);
	return -EINVAL;
}
EXPORT_SYMBOL_GPL(apple_smc_warm_reset_parse);

void apple_smc_warm_reset_put(struct apple_smc_warm_reset *wr)
{
	if (wr->smc)
		put_device(&wr->smc->dev);
	memset(wr, 0, sizeof(*wr));
}
EXPORT_SYMBOL_GPL(apple_smc_warm_reset_put);

bool apple_smc_warm_reset_lock(const struct apple_smc_warm_reset *wr)
{
	if (!wr || !wr->smc || !wr->count)
		return false;
	device_lock(&wr->smc->dev);
	if (!device_is_bound(&wr->smc->dev) || !platform_get_drvdata(wr->smc)) {
		device_unlock(&wr->smc->dev);
		return false;
	}
	return true;
}
EXPORT_SYMBOL_GPL(apple_smc_warm_reset_lock);

void apple_smc_warm_reset_unlock(const struct apple_smc_warm_reset *wr)
{
	if (wr && wr->smc)
		device_unlock(&wr->smc->dev);
}
EXPORT_SYMBOL_GPL(apple_smc_warm_reset_unlock);

bool apple_smc_warm_reset_ready(const struct apple_smc_warm_reset *wr)
{
	if (!apple_smc_warm_reset_lock(wr))
		return false;
	apple_smc_warm_reset_unlock(wr);
	return true;
}
EXPORT_SYMBOL_GPL(apple_smc_warm_reset_ready);

int apple_smc_warm_reset_locked(const struct apple_smc_warm_reset *wr, bool noirq)
{
	struct apple_smc *smc;
	unsigned int i;
	int ret = 0;

	if (!wr || !wr->smc || !wr->count)
		return -ENODEV;
	smc = device_is_bound(&wr->smc->dev) ? platform_get_drvdata(wr->smc) : NULL;
	if (!smc)
		return -ENODEV;
	for (i = 0; i < wr->count && !ret; i++) {
		__be32 value = cpu_to_be32(wr->writes[2 * i]);
		u32 wait = wr->writes[2 * i + 1];

		if (noirq) {
			ret = apple_smc_write_noirq(smc, wr->key, &value, sizeof(value));
			if (!ret) {
				mdelay(wait / USEC_PER_MSEC);
				udelay(wait % USEC_PER_MSEC);
			}
		} else {
			ret = apple_smc_write(smc, wr->key, &value, sizeof(value));
			if (!ret)
				fsleep(wait);
		}
	}
	return ret;
}
EXPORT_SYMBOL_GPL(apple_smc_warm_reset_locked);

int apple_smc_warm_reset(const struct apple_smc_warm_reset *wr, bool noirq)
{
	int ret;

	if (noirq)
		return apple_smc_warm_reset_locked(wr, true);
	if (!apple_smc_warm_reset_lock(wr))
		return -ENODEV;
	ret = apple_smc_warm_reset_locked(wr, false);
	apple_smc_warm_reset_unlock(wr);
	return ret;
}
EXPORT_SYMBOL_GPL(apple_smc_warm_reset);

static void apple_smc_write_mbse(struct apple_smc *smc, smc_key value)
{
	int ret;

	ret = apple_smc_write_u32(smc, SMC_KEY(MBSE), value);
	if (ret)
		dev_err(smc->dev, "Failed to issue MBSE = %p4ch: %d\n", &value, ret);
}

static void apple_smc_sleep_warn(struct apple_smc *smc)
{
	apple_smc_write_mbse(smc, SMC_KEY(slpw));
	smc->sleep_warned = true;
}

static int apple_smc_notice_idle(struct apple_smc *smc)
{
	int ret;

	/*
	 * Commands fail from here on. The mutex isn't held across the notice: the
	 * answer comes through the same worker as the notifications, and those can
	 * be waiting for this mutex.
	 */
	apple_smc_set_ap_notified(smc, true);

	ret = apple_smc_ap_power(smc, false);
	if (ret) {
		/* Taken and not answered, perhaps, so undo it. */
		apple_smc_ap_power(smc, true);
		apple_smc_set_ap_notified(smc, false);
		dev_err(smc->dev, "SMC did not take the sleep notice: %d\n", ret);
	} else {
		dev_dbg(smc->dev, "AP idle notice answered\n");
	}

	return ret;
}

/*
 * WKTP, one byte: 2 at the sleep commit, 0 again once a wake is a full one. With the
 * key left at 2 the SMC treats all the time awake as a power nap: it keeps its own fan
 * policy against a fan request (the write times out and the fans stay at its idle
 * speed), and under thermal load it requests a sleep once a second. #1910 does the same
 * on the M4 Pro.
 */
#define SMC_WKTP_SLEEP		2
#define SMC_WKTP_AWAKE		0
#define SMC_KEY_PMVC		__SMC_KEY('p', 'm', 'V', 'C')
#define SMC_PMVC_AWAKE		0U

static void apple_smc_sleep_pmvc_restore(struct apple_smc *smc)
{
	int ret;

	if (!smc->sleep_pmvc_written)
		return;
	if (pm_resume_via_firmware()) {
		smc->sleep_pmvc_written = false;
		return;
	}
	ret = apple_smc_write_u32(smc, SMC_KEY_PMVC, SMC_PMVC_AWAKE);
	if (ret) {
		dev_err(smc->dev, "Failed to restore pmVC = %#x: %d\n",
			SMC_PMVC_AWAKE, ret);
		return;
	}
	smc->sleep_pmvc_written = false;
}

/* WKTP and refused-sleep pmVC back to 0 after a full wake or a refused sleep. */
static void apple_smc_wake_full(struct apple_smc *smc)
{
	int ret;

	apple_smc_sleep_pmvc_restore(smc);
	if (!smc->wake_silent)
		return;
	smc->wake_silent = false;
	ret = apple_smc_write_u8(smc, SMC_KEY(WKTP), SMC_WKTP_AWAKE);
	if (ret)
		dev_err(smc->dev, "Failed to write WKTP = %u: %d\n", SMC_WKTP_AWAKE, ret);
}

static int apple_smc_sleep_commit(struct apple_smc *smc)
{
	int ret;

	/*
	 * apple,sleep-wake-type and apple,sleep-pmvc (T6041): macOS writes WKTP = 2, going to
	 * sleep, and pmVC, the VDD_CIO rail mask (bit 8 set, bit n keeping port n's CIO rail
	 * powered across sleep so rails the sleep engine polls active remain up), before its
	 * sleep notice. Either failing refuses the sleep before slpa; .complete then tells the
	 * SMC the sleep is off and writes WKTP back.
	 */
	if (smc->sleep_wake_type) {
		/* Whatever came of the write, the SMC may run silent until it is told. */
		smc->wake_silent = true;
		ret = apple_smc_write_u8(smc, SMC_KEY(WKTP), SMC_WKTP_SLEEP);
		if (ret) {
			dev_err(smc->dev, "Failed to write WKTP = %u: %d\n", SMC_WKTP_SLEEP, ret);
			return ret;
		}
	}
	if (smc->sleep_pmvc_set) {
		ret = apple_smc_write_u32(smc, SMC_KEY(pmVC), smc->sleep_pmvc);
		if (ret) {
			dev_err(smc->dev, "Failed to write pmVC = %#x: %d\n", smc->sleep_pmvc, ret);
			return ret;
		}
		smc->sleep_pmvc_written = true;
	}
	apple_smc_write_mbse(smc, SMC_KEY(slpa));
	/* Device interrupts are off here. */
	mdelay(SMC_SLEEP_ARM_MS);

	ret = apple_smc_notice_idle(smc);
	if (!ret)
		mdelay(SMC_SLEEP_IDLE_MS);

	return ret;
}

static int apple_smc_wake_reason_names(const struct apple_smc *smc, u64 record, char *buf,
				       size_t size)
{
	const struct apple_smc_wake_reason *r;
	int len = 0;

	buf[0] = 0;
	for (r = smc->wake_reasons; r->name; r++)
		if (record & BIT_ULL(r->bit))
			len += scnprintf(buf + len, size - len, "%s%s", len ? " " : "", r->name);

	return len;
}

/*
 * Returns the first error reading the wake record; *mbsw: whether MBSW was read. With @later, a
 * failed read logs nothing; the noirq resume logs the record if it reads one.
 */
static int apple_smc_notice_on(struct apple_smc *smc, bool *mbsw, bool later)
{
	u8 record[8] = {};
	char names[128];
	u32 event = 0;
	int ret, error = 0;

	if (!smc->saved_wake) {
		ret = apple_smc_ap_power(smc, true);
		if (ret)
			dev_err(smc->dev, "SMC did not take the wake notice: %d\n", ret);
		apple_smc_set_ap_notified(smc, false);
	}

	ret = apple_smc_read_u32(smc, SMC_KEY(MBSE), &event);
	if (ret) {
		error = ret < 0 ? ret : -EPROTO;
		if (!later)
			dev_warn(smc->dev, "Failed to read MBSE after a wake: %d\n", ret);
	}
	ret = apple_smc_read(smc, SMC_KEY(MBSW), record, sizeof(record));
	if (ret < 0) {
		error = error ?: ret;
		if (!later)
			dev_warn(smc->dev, "Failed to read MBSW after a wake: %d\n", ret);
	} else if (ret != sizeof(record)) {
		error = error ?: -EIO;
	}

	smc->wake_record = get_unaligned_le64(record);
	*mbsw = ret >= 0;
	if (error && later)
		return error;
	apple_smc_wake_reason_names(smc, smc->wake_record, names, sizeof(names));
	dev_info(smc->dev, "wake record: MBSE %#x, MBSW %8ph%s%s\n", event, record,
		 names[0] ? ": " : "", names);

	return error;
}

/* MBSW's bit for a wake reason, by its name, or -1. */
static int apple_smc_wake_reason_bit(const struct apple_smc *smc, const char *name)
{
	const struct apple_smc_wake_reason *r;

	for (r = smc->wake_reasons; r->name; r++)
		if (!strcmp(r->name, name))
			return r->bit;

	return -1;
}

/*
 * The SMC relays the radios' wake when the board's own table (apple,wake-reason-names)
 * names wifibt. A built-in fallback table only numbers the bits for the log: it says
 * nothing about this board's radio.
 */
static bool apple_smc_radio_wake_relay(const struct apple_smc *smc)
{
	return smc->wake_reasons_described && apple_smc_wake_reason_bit(smc, "wifibt") >= 0;
}

static bool apple_smc_wake_reason_set(const struct apple_smc *smc,
				      u64 record, const char *name)
{
	int bit = apple_smc_wake_reason_bit(smc, name);

	return bit >= 0 && bit < 64 && (record & BIT_ULL(bit));
}

static unsigned int apple_smc_wake_irq(const struct apple_smc *smc)
{
	return apple_rtkit_rx_irq(smc->rtk);
}

/*
 * One until the cause is known: an M5 Pro that sleeps again after its second dark wake in a row
 * resets some seconds later, also with minutes between the two. No other chip has been seen doing
 * a second one at all. The next wake is a full one, which starts the count again.
 */
#define SMC_DARK_WAKES_MAX		1
#define SMC_RADIO_DARK_WAKES_MAX	8

/*
 * Tell the sleep driver where the lid is now, for the display. Woken for the lid alone,
 * which the SMC reports for the lid opening and for it closing: also if it's closed now.
 */
static void apple_smc_lid_wake(struct apple_smc *smc)
{
	int bit = apple_smc_wake_reason_bit(smc, "lid");
	bool lid_alone = bit >= 0 && smc->wake_record == BIT_ULL(bit);
	u8 lid = 0;
	int ret;

	/* No MSLD on a machine without a lid: the display then isn't told either way. */
	if (smc->wake_lid_read) {
		smc->wake_lid_read = false;
		lid = smc->wake_lid;
		ret = smc->wake_lid_ret;
	} else {
		ret = apple_smc_read_u8(smc, SMC_KEY(MSLD), &lid);
	}
	if (ret < 0) {
		if (lid_alone)
			dev_warn(smc->dev, "Failed to read the lid after a wake: %d\n", ret);
		return;
	}
	apple_sleep_lid_at_wake(lid);
	if (!lid_alone)
		return;
	dev_info(smc->dev, "woken for the lid, which is %s\n", lid ? "closed" : "open");
	if (lid) {
		if (smc->dark_wakes >= SMC_DARK_WAKES_MAX)
			dev_warn(smc->dev, "woken for the lid closed, %u dark wakes in a row: a full wake\n",
				 smc->dark_wakes);
		else
			apple_sleep_lid_closed_wake(apple_smc_wake_irq(smc));
	}
}

/* Only what a cable pulled and plugged back reports: what the debug link's cut makes. */
static bool apple_smc_port_reasons_only(const struct apple_smc *smc, u64 record)
{
	static const char * const names[] = { "acattach", "acdetach", "USB-C_plug" };
	u64 port = 0;
	int i, bit;

	for (i = 0; i < ARRAY_SIZE(names); i++) {
		bit = apple_smc_wake_reason_bit(smc, names[i]);
		if (bit >= 0)
			port |= BIT_ULL(bit);
	}

	return record && !(record & ~port);
}

static void apple_smc_sleep_wait(u64 acknowledged, u32 minimum_us);

/*
 * Wakes that need nothing from user space are dark ones: the system sleeps again with user space
 * frozen and the outputs off. The device tree names them (apple,dark-wake-reasons): the J714s
 * both of these, the K116s the radio's.
 *
 * - USB-C_plug alone (MBSW bit 42): the SMC wakes the AP for it about 31 s into many sleeps with a
 *   display, a dock and a charger on the ports (36 of 45 sleeps on 11-18, none of them a cable
 *   plugged or pulled), and nothing changes on any port.
 * - wifibt alone (MBSW bit 13): the radio asking for the AP when neither Wi-Fi WoWLAN
 *   nor Bluetooth wake was armed for this sleep. Without an armed radio wake such a wake
 *   is never one a user asked for; it comes within about a second of the entry in some
 *   sleeps, most of them the first after a boot. macOS takes the same SMC wake as a
 *   DarkWake. When a radio driver has armed WoWLAN or Bluetooth wake
 *   (apple_sleep_radio_wake_armed()), wifibt is promoted to a full wake instead. Each
 *   re-entry resets an unarmed radio again, so at most SMC_RADIO_DARK_WAKES_MAX in a row.
 *
 * Only a named bit alone: any other bit (the lid, the power button, the keyboard and trackpad, a
 * charger or a plug change of another kind, one this table doesn't name), more than one, or none
 * at all (the PMU's RTC alarm) is a full wake, and so is the wake after SMC_DARK_WAKES_MAX dark
 * ones in a row. The alarm the sleep was admitted with stays armed: the sleep controller checks it
 * at every entry, and an entry too close to it is refused, which ends the dark wakes with a full one.
 */
static void apple_smc_dark_wake(struct apple_smc *smc)
{
	int radio = apple_smc_wake_reason_bit(smc, "wifibt");
	bool is_radio = radio >= 0 && smc->wake_record == BIT_ULL(radio);
	const struct apple_smc_wake_reason *r;
	const char *why = "?";
	s64 asleep_ms;

	/* Already dark (a port's wake with the lid closed): counted, so the re-entry waits as after ours. */
	if (pm_dark_wake()) {
		smc->dark_wakes++;
		return;
	}
	/*
	 * Honor the sleep driver's PMGR classification, with or without a sleep policy: a reason
	 * in the SMC's record makes no dark wake when another armed source woke the SoC, such as
	 * the PMU's RTC alarm. The record can still name a port event from before (a USB-C plug
	 * that already woke the last sleep), and that RTC wake has to reach user space.
	 */
	if (!apple_sleep_wake_smc_only())
		return;
	/* One reason alone, and one the board names */
	if (!smc->wake_record || !is_power_of_2(smc->wake_record) ||
	    !(smc->wake_record & smc->dark_wake_mask))
		return;
	/* Never swallow a wifibt wake when Wi-Fi WoWLAN or Bluetooth wake is armed. */
	if (is_radio && apple_sleep_radio_wake_armed())
		return;
	for (r = smc->wake_reasons; r->name; r++)
		if (smc->wake_record == BIT_ULL(r->bit))
			why = r->name;
	asleep_ms = ktime_ms_delta(ktime_get_boottime(), smc->sleep_entry_boot) -
		    ktime_ms_delta(ktime_get(), smc->sleep_entry_mono);
	if (smc->dark_wakes >= SMC_DARK_WAKES_MAX ||
	    (is_radio && smc->radio_dark_wakes >= SMC_RADIO_DARK_WAKES_MAX)) {
		dev_warn(smc->dev, "woken for %s alone after %lld.%03lld s asleep, %u dark wakes in a row (%u for wifibt): a full wake\n",
			 why, asleep_ms / 1000, asleep_ms % 1000, smc->dark_wakes, smc->radio_dark_wakes);
		return;
	}
	smc->dark_wakes++;
	if (is_radio)
		smc->radio_dark_wakes++;
	dev_info(smc->dev, "woken for %s alone after %lld.%03lld s asleep: dark wake %u (at most %u in a row)\n",
		 why, asleep_ms / 1000, asleep_ms % 1000, smc->dark_wakes,
		 is_radio ? min(SMC_RADIO_DARK_WAKES_MAX, SMC_DARK_WAKES_MAX) : SMC_DARK_WAKES_MAX);
	pm_set_dark_wake_irq(apple_smc_wake_irq(smc));
}

/*
 * apple,sleep-low-pins: key "gP" plus the GPIO number as two hex digits. Written 0 before
 * the sleep notice, as macOS does, and switched on again with the SMC GPIO output command.
 */
#define SMC_GPIO_CMD_OUTPUT	BIT(24)

static smc_key apple_smc_gpio_key(u32 gpio)
{
	return __SMC_KEY('g', 'P', hex_asc_hi(gpio), hex_asc_lo(gpio));
}

/* After waka: the ones this sleep lowered, on again. */
static void apple_smc_sleep_gpios_high(struct apple_smc *smc)
{
	unsigned long lowered = smc->sleep_low_pins_lowered;
	unsigned int i;
	int ret;

	smc->sleep_low_pins_lowered = 0;
	for_each_set_bit(i, &lowered, ARRAY_SIZE(smc->sleep_low_pins)) {
		ret = apple_smc_write_u32(smc, apple_smc_gpio_key(smc->sleep_low_pins[i]),
					  SMC_GPIO_CMD_OUTPUT | 1);
		if (ret)
			dev_err(smc->dev, "Failed to switch SMC GPIO %u back on: %d\n",
				smc->sleep_low_pins[i], ret);
	}
}

/*
 * The SMC's first wake commands after AP ON: MBSE and MBSW read, then MBSE = waka. With a sleep
 * policy, waka only after a clean read, and when it was answered for the pmVC that follows.
 */
static int apple_smc_wake_record(struct apple_smc *smc, bool *mbsw, bool later)
{
	int ret = apple_smc_notice_on(smc, mbsw, later);

	smc->wake_lid_read = false;
	if (!smc->sleep_policy) {
		apple_smc_write_mbse(smc, SMC_KEY(waka));
		apple_smc_sleep_gpios_high(smc);
		return ret;
	}
	if (!ret)
		ret = apple_smc_write_u32(smc, SMC_KEY(MBSE), SMC_KEY(waka));
	smc->waka_at = __arch_counter_get_cntpct();
	/* The lid right after waka, as macOS reads it; apple_smc_lid_wake() acts on it */
	if (!ret) {
		smc->wake_lid_ret = apple_smc_read_u8(smc, SMC_KEY(MSLD), &smc->wake_lid);
		smc->wake_lid_read = true;
	}
	apple_smc_sleep_gpios_high(smc);
	return ret;
}

/* @woken: this wake's record and waka were taken at the platform wake (.woken) */
static void apple_smc_sleep_wake(struct apple_smc *smc, bool woken)
{
	bool mbsw;
	int ret;

	if (woken) {
		mbsw = smc->woken_mbsw;
		ret = 0;
	} else {
		ret = apple_smc_wake_record(smc, &mbsw, false);
	}
	/* Zero when nothing the SMC watches woke the AP: the PMU's RTC, for one. */
	if (mbsw && !smc->sleep_policy)
		apple_sleep_radio_at_wake(apple_smc_wake_reason_set(smc,
								    smc->wake_record,
								    "wifibt"));
	if (smc->sleep_policy) {
		if (!ret) {
			apple_smc_sleep_wait(smc->waka_at, smc->sleep_policy->waka_to_pmvc_us);
			ret = apple_smc_write_u32(smc, SMC_KEY(pmVC), smc->sleep_policy->pmvc);
		}
		if (ret) {
			smc->saved_recovery = true;
			smc->saved_restore_error = ret;
			dev_err(smc->dev, "SMC wake policy failed: %d\n", ret);
			return;
		}
	}
	smc->sleep_warned = false;
	apple_smc_lid_wake(smc);
	if (apple_smc_port_reasons_only(smc, smc->wake_record) &&
	    apple_sleep_lid_closed_at_wake() > 0) {
		if (smc->dark_wakes >= SMC_DARK_WAKES_MAX)
			dev_warn(smc->dev, "woken for a port with the lid closed, %u dark wakes in a row: a full wake\n",
				 smc->dark_wakes);
		else
			apple_sleep_port_wake(true, apple_smc_wake_irq(smc));
	}
	if (!smc->sleep_policy && !pm_dark_wake() && smc->dark_wakes < SMC_DARK_WAKES_MAX &&
	    apple_smc_port_reasons_only(smc, smc->wake_record))
		apple_sleep_debug_link_cut_wake(apple_smc_wake_irq(smc));
	apple_smc_dark_wake(smc);
	if (smc->sleep_policy)
		return;
	/* A dark wake sleeps again (WKTP stays armed), so only clear/restore pmVC state there. */
	if (pm_dark_wake())
		apple_smc_sleep_pmvc_restore(smc);
	else
		apple_smc_wake_full(smc);
	/* A dark wake isn't one: with wakeup_count in use, it would abort the sleep after it. */
	if (smc->wake_record && !pm_dark_wake())
		pm_wakeup_event(smc->dev, 0);
}

/* The M5 Pro's sleep policy, supplied by the firmware-sleep profile.
 * Timestamps acknowledge actual protocol progress. Floors do not assert native
 * interval invariance; the sleep owner computes the final timer target.
 */
static void apple_smc_sleep_wait(u64 acknowledged, u32 minimum_us)
{
	u64 deadline = acknowledged + arch_timer_get_cntfrq() * (u64)minimum_us / USEC_PER_SEC;

	while (__arch_counter_get_cntpct() < deadline)
		cpu_relax();
}

#define SMC_SAVED_STEP_US	10
#define SMC_SAVED_LOOPS		50000

static int apple_smc_saved_poll(struct apple_smc *smc)
{
	int ret = apple_rtkit_m5_saved_poll(smc->rtk);

	if (ret < 0)
		return ret;
	if (smc->boot_stage != APPLE_SMC_INITIALIZED || apple_rtkit_is_crashed(smc->rtk))
		return -EIO;
	return READ_ONCE(smc->saved_fault);
}

static int apple_smc_saved_wait_reply(struct apple_smc *smc)
{
	int i, ret;

	for (i = 0; i < SMC_SAVED_LOOPS; i++) {
		ret = apple_smc_saved_poll(smc);
		if (ret)
			return ret;
		if (!smp_load_acquire(&smc->saved_pending))
			return 0;
		udelay(SMC_SAVED_STEP_US);
	}
	return -ETIMEDOUT;
}

#define SMC_IN_FLIGHT_US	200000

/*
 * An ordinary command's reply can wait in the mailbox with the interrupt off at the wake (a
 * notification handler's, posted before the polled mode is on). Poll it in, for up to
 * SMC_IN_FLIGHT_US. Returns whether nothing is in flight now. The acquire loads pair with the
 * reply path's smp_store_release() that clears saved_pending.
 */
static bool apple_smc_poll_in_flight(struct apple_smc *smc)
{
	unsigned int i;

	for (i = 0; i < SMC_IN_FLIGHT_US / SMC_SAVED_STEP_US &&
		    smp_load_acquire(&smc->saved_pending); i++) {
		apple_rtkit_poll(smc->rtk);
		udelay(SMC_SAVED_STEP_US);
	}
	return !smp_load_acquire(&smc->saved_pending);
}

static int apple_smc_saved_drain(struct apple_smc *smc)
{
	int i, ret;

	for (i = 0; i < 64; i++) {
		ret = apple_rtkit_m5_saved_poll(smc->rtk);
		if (ret < 0)
			return ret;
		if (smc->saved_fault)
			return smc->saved_fault;
		if (!smc->saved_committed &&
		    apple_rtkit_m5_saved_notification_pending(smc->rtk))
			return -ECANCELED; /* replay in process context; not protocol poison */
		if (!ret)
			return 0;
	}
	return -ENOBUFS;
}

static int apple_smc_saved_write(struct apple_smc *smc, smc_key key, const void *buf,
				 size_t size)
{
	u64 msg;
	int ret;

	/* The suspend task already owns this mutex; never acquire it here. */
	lockdep_assert_held(&smc->mutex);
	if (!smc->saved_scope || smc->atomic_mode || smc->ap_notified ||
	    smc->boot_stage != APPLE_SMC_INITIALIZED)
		return -EIO;
	if (smc->saved_fault || smc->saved_pending)
		return smc->saved_fault ?: -EBUSY;
	ret = apple_smc_saved_drain(smc);
	if (ret)
		return ret;
	/* Guard precedes the copy. Timeout keeps both this ID and this SRAM. */
	memcpy_toio(smc->shmem.iomem, buf, size);
	smc->msg_id = (smc->msg_id + 1) & 0xf;
	msg = FIELD_PREP(SMC_MSG, SMC_MSG_WRITE_KEY) |
		FIELD_PREP(SMC_SIZE, size) |
		FIELD_PREP(SMC_ID, smc->msg_id) | FIELD_PREP(SMC_DATA, key);
	smp_store_release(&smc->saved_pending, true);
	ret = apple_rtkit_m5_saved_send(smc->rtk, msg);
	if (ret) {
		smp_store_release(&smc->saved_pending, false); /* negative TX: never posted */
		return ret;
	}
	ret = apple_smc_saved_wait_reply(smc);
	if (ret)
		return ret;
	if (FIELD_GET(SMC_RESULT, smc->cmd_ret))
		return -EIO;
	/* The existing write_u32 callers require a zero-length write ACK. */
	return FIELD_GET(SMC_SIZE, smc->cmd_ret) ? -EPROTO : 0;
}

static int apple_smc_saved_write_u32(struct apple_smc *smc, smc_key key, u32 value)
{
	return apple_smc_saved_write(smc, key, &value, sizeof(value));
}

static u64 apple_smc_saved_stamp(void)
{
	return __arch_counter_get_cntpct();
}

static int apple_smc_sleep_saved_begin(void *data)
{
	struct apple_smc *smc = data;
	int ret;

	/* A new attempt: nothing of an earlier wake's is taken for this one's */
	smc->woken_done = false;
	smc->saved_wake = false;
	if (!smc->saved_enabled ||
	    (!smc->sleep_policy && !apple_sleep_smc_defer_notice()))
		return -EOPNOTSUPP;
	if (!mutex_trylock(&smc->mutex))
		return -EBUSY;
	ret = apple_smc_saved_guard(smc);
	if (!ret && (smc->atomic_mode || smc->ap_notified))
		ret = -EBUSY;
	if (ret) {
		mutex_unlock(&smc->mutex);
		return ret;
	}
	/* Gate new commands before synchronizing RX/worker callbacks. Never
	 * flush a worker while holding the mutex its notifier might acquire.
	 */
	smc->saved_blocked = true;
	mutex_unlock(&smc->mutex);
	ret = apple_rtkit_m5_saved_begin(smc->rtk, SMC_ENDPOINT, apple_smc_saved_stamp);
	if (ret)
		goto unblock;
	if (!mutex_trylock(&smc->mutex)) {
		ret = -EBUSY;
		goto end;
	}
	smc->saved_scope = true;
	smc->saved_committed = false;
	smc->saved_pmvc_sent = false;
	/* Drain only a bounded prefix before reserving any ID. An old reply
	 * cannot satisfy a fresh command or a stale AP completion a new post.
	 */
	ret = apple_smc_saved_drain(smc);
	if (!ret)
		return 0; /* held until platform wake in the SAME suspend task */
	smc->saved_scope = false;
	mutex_unlock(&smc->mutex);
end:
	apple_rtkit_m5_saved_end(smc->rtk);
unblock:
	/* Begin never posts a command or AP notice. A clean setup refusal must
	 * not poison normal SMC or suppress the earlier slpw/waka rollback.
	 * The closed gate makes every intervening normal mutex holder return
	 * before SRAM/TX; no callback/work flush is awaited under this lock.
	 */
	mutex_lock(&smc->mutex);
	smc->saved_recovery = smc->saved_pending || smc->saved_fault ||
		smc->ap_notified || apple_rtkit_m5_saved_unresolved(smc->rtk);
	smc->saved_blocked = false;
	smc->saved_restore_error = smc->saved_recovery ? ret : 0;
	smc->saved_notice_error = ret;
	mutex_unlock(&smc->mutex);
	return ret;
}

static int apple_smc_sleep_saved_release(void *data, bool wake_ap)
{
	struct apple_smc *smc = data;
	int ret, restore = 0;

	lockdep_assert_held(&smc->mutex);
	/* Poll also exposes a latched RTKit crash/report/protocol refusal when
	 * no SMC command remains pending. Never reopen the normal lane over it.
	 */
	ret = apple_smc_saved_poll(smc);
	/* Bounded reconciliation; never release pending ownership on timeout. */
	if (!ret && smc->saved_pending)
		ret = apple_smc_saved_wait_reply(smc);
	if (wake_ap && smc->ap_notified) {
		restore = apple_rtkit_m5_saved_ap_power(smc->rtk, true, NULL, NULL);
		if (!restore) {
			smc->ap_notified = false;
			smc->saved_wake = true;
		}
	}
	if (!ret)
		ret = restore ?: smc->saved_fault;
	if (!ret && smc->saved_pending)
		ret = -EBUSY;
	smc->saved_restore_error = ret;
	smc->saved_recovery = !!ret;
	smc->saved_scope = false;
	smc->saved_committed = false;
	smc->saved_blocked = false;
	mutex_unlock(&smc->mutex);
	apple_rtkit_m5_saved_end(smc->rtk);
	/* Original refusal stays a refusal; this result describes restoration. */
	return ret;
}

static int apple_smc_sleep_saved_end(void *data)
{
	return apple_smc_sleep_saved_release(data, true);
}

/*
 * Right after .end's AP ON at the platform wake, before the SoC's other wake steps: the wake
 * record, waka and the lid, polled, in macOS's order. In the macOS-HV traces mxt4 and dk1, AP ON
 * goes out 63 ms into the wake, MBSE and MBSW are read at 66-68 ms, waka is answered at 68.5 ms,
 * MSLD is read at 68.6-69.0 ms, and the PMU's RTC control and boot stage follow from 95 ms.
 * Linux took the record in its noirq resume, after the sleep driver had put the PMU's boot stage
 * back, so MBSE read 0x106fe where macOS's reads 0x10650. The noirq resume does the rest: pmVC
 * (macOS's came 55-62 ms after waka; the policy's floor is kept), the lid's handling, a dark wake.
 *
 * Only a clean record is kept for it. An ordinary command released with the scope (a
 * notification handler's, posted before the polled mode is on) can make one of these fail for
 * the moment; the noirq resume then polls that reply in and takes the record itself, as it did
 * before this ran, instead of acting on the failure.
 */
static void apple_smc_sleep_saved_woken(void *data)
{
	struct apple_smc *smc = data;
	int ret;

	smc->woken_done = false;
	if (!smc->sleep_policy || !smc->saved_wake || smc->saved_recovery || smc->saved_fault)
		return;
	/* As the noirq resume: an ordinary command in flight has its reply polled in first */
	if (!apple_smc_poll_in_flight(smc))
		return;
	apple_smc_set_polled(smc, true);
	ret = apple_smc_wake_record(smc, &smc->woken_mbsw, true);
	apple_smc_set_polled(smc, false);
	smc->woken_done = !ret;
}

/*
 * J813's ordinary wake notice belongs in macsmc's resume_noirq, after the
 * device dependencies have resumed. Platform wake precedes every noirq
 * device callback; an AP ON there can wake the radio before its DMA path.
 * Release the bounded transport here, retaining ap_notified for the usual
 * noirq wake callback. A refused entry never posted AP IDLE.
 */
static int apple_smc_j813_saved_end(void *data)
{
	return apple_smc_sleep_saved_release(data, false);
}

/* Readiness is a returning operation BEFORE SEP/ANS/PMP stop. A drained
 * notification remains retained and can cancel only on this side of the boundary.
 */
static int apple_smc_sleep_saved_check(void *data)
{
	struct apple_smc *smc = data;

	lockdep_assert_held(&smc->mutex);
	if (!irqs_disabled() || !smc->saved_enabled || !smc->saved_scope ||
	    smc->saved_committed || !smc->sleep_policy || !smc->sleep_warned ||
	    smc->atomic_mode || smc->ap_notified || smc->saved_recovery ||
	    smc->boot_stage != APPLE_SMC_INITIALIZED)
		return -EBUSY;
	if (smc->saved_fault || smp_load_acquire(&smc->saved_pending))
		return smc->saved_fault ?: -EBUSY;
	return apple_smc_saved_drain(smc);
}

static int apple_smc_sleep_gpios_low(struct apple_smc *smc);

static int apple_smc_sleep_late_notice(void *data, u64 *sent, u64 *ack)
{
	struct apple_smc *smc = data;
	const struct apple_sleep_smc_policy *p = smc->sleep_policy;
	u64 began = __arch_counter_get_cntpct(), asked = began, answered;
	const char *step = "pmVC";
	int ret;

	*sent = *ack = 0;
	if (!p || !smc->saved_scope || !irqs_disabled() ||
	    !smc->sleep_warned || smc->ap_notified)
		return -EINVAL;
	if (smc->saved_pmvc_sent) {
		answered = smc->saved_pmvc_at;
	} else {
		ret = apple_smc_saved_write_u32(smc, SMC_KEY(pmVC), p->pmvc);
		answered = __arch_counter_get_cntpct();
		if (ret)
			goto out;
	}
	if (smc->sleep_low_pin_count) {
		u64 gpio_at;

		step = "sleep-low-pins";
		asked = __arch_counter_get_cntpct();
		ret = apple_smc_sleep_gpios_low(smc);
		if (ret)
			goto out;
		gpio_at = __arch_counter_get_cntpct();
		apple_smc_sleep_wait(gpio_at, p->pmvc_to_slpa_us);
	} else {
		apple_smc_sleep_wait(answered, p->pmvc_to_slpa_us);
	}
	step = "MBSE = slpa";
	asked = __arch_counter_get_cntpct();
	ret = apple_smc_saved_write_u32(smc, SMC_KEY(MBSE), SMC_KEY(slpa));
	answered = __arch_counter_get_cntpct();
	if (ret)
		goto out;
	apple_smc_sleep_wait(answered, p->slpa_to_idle_us);
	step = "messages before AP IDLE";
	asked = __arch_counter_get_cntpct();
	ret = apple_smc_saved_drain(smc);
	if (ret)
		goto out;
	/* Even a failed ACK may mean AP IDLE took effect. End must reconcile. */
	smc->ap_notified = true;
	step = "AP IDLE";
	asked = __arch_counter_get_cntpct();
	ret = apple_rtkit_m5_saved_ap_power(smc->rtk, false, sent, ack);
	if (!ret) {
		step = "messages after AP IDLE";
		ret = apple_smc_saved_drain(smc);
	}
out:
	smc->saved_notice_error = ret;
	/* Which of the notice's steps the SMC did not take, and how long it was given. */
	if (ret) {
		u64 now = __arch_counter_get_cntpct();
		u32 hz = arch_timer_get_cntfrq();

		dev_err(smc->dev, "sleep notice: %s: %d after %llu us, %llu us into the notice (last reply 0x%llx)\n",
			step, ret, div_u64((now - asked) * USEC_PER_SEC, hz),
			div_u64((now - began) * USEC_PER_SEC, hz), (u64)smc->cmd_ret);
	}
	return ret;
}

/* All returning checks and the irreversible peer stops are behind us.
 * A newly arriving wake notification is retained for replay, not a cancellation.
 * Actual transport/protocol errors still reach the caller's fatal disposition.
 */
static int apple_smc_sleep_commit_notice(void *data, u64 *sent, u64 *ack)
{
	struct apple_smc *smc = data;

	lockdep_assert_held(&smc->mutex);
	if (!smc->saved_scope || smc->saved_committed)
		return -EINVAL;
	smc->saved_committed = true;
	return apple_smc_sleep_late_notice(data, sent, ack);
}

/*
 * pmVC again after ANS's stop, once after each USB_AON power-down, before slpa. Only after
 * the irreversible stops; slpa's wait counts from the last one.
 */
static int apple_smc_sleep_saved_pmvc(void *data)
{
	struct apple_smc *smc = data;
	int ret;

	lockdep_assert_held(&smc->mutex);
	if (!smc->sleep_policy || !smc->saved_scope || smc->saved_committed ||
	    !irqs_disabled() || !smc->sleep_warned || smc->ap_notified)
		return -EINVAL;
	ret = apple_smc_saved_write_u32(smc, SMC_KEY(pmVC), smc->sleep_policy->pmvc);
	if (ret)
		return ret;
	smc->saved_pmvc_at = __arch_counter_get_cntpct();
	smc->saved_pmvc_sent = true;
	return 0;
}

/* In the saved lane, after the peers stopped. The ones lowered are raised after the wake. */
static int apple_smc_sleep_gpios_low(struct apple_smc *smc)
{
	unsigned int i;
	int ret;

	for (i = 0; i < smc->sleep_low_pin_count; i++) {
		ret = apple_smc_saved_write_u32(smc, apple_smc_gpio_key(smc->sleep_low_pins[i]),
						0);
		if (ret)
			return ret;
		smc->sleep_low_pins_lowered |= BIT(i);
	}
	return 0;
}

static void apple_smc_sleep_until_before_slpa(void *data, u32 us)
{
	struct apple_smc *smc = data;
	const struct apple_sleep_smc_policy *p = smc->sleep_policy;
	u64 answered;

	if (!p || !smc->sleep_warned)
		return;
	answered = smc->saved_pmvc_sent ? smc->saved_pmvc_at : smc->sleep_pmvc_at;
	if (p->pmvc_to_slpa_us > us)
		apple_smc_sleep_wait(answered, p->pmvc_to_slpa_us - us);
}

static const struct apple_sleep_smc_saved_ops apple_smc_saved_ops = {
	.begin = apple_smc_sleep_saved_begin,
	.check = apple_smc_sleep_saved_check,
	.commit_notice = apple_smc_sleep_commit_notice,
	.late_notice = apple_smc_sleep_late_notice,
	.end = apple_smc_sleep_saved_end,
	.woken = apple_smc_sleep_saved_woken,
	.pmvc = apple_smc_sleep_saved_pmvc,
	.until_before_slpa = apple_smc_sleep_until_before_slpa,
};

/*
 * J813 and T8103 retain their existing MBSE/AP sequence and delay floors. The
 * transport is the saved lane: no scheduler, jiffies, IRQ worker or SRAM reuse
 * is needed after the peer stops. Unrelated notifications are retained until
 * resume, except on gen 1, whose are drained once the AP's power-down is
 * answered.
 */
static int apple_smc_sleep_after_peers(void *data, u64 *sent, u64 *ack)
{
	struct apple_smc *smc = data;
	int ret;

	lockdep_assert_held(&smc->mutex);
	*sent = *ack = 0;
	if (!irqs_disabled() || !smc->saved_scope || !smc->sleep_warned ||
	    smc->ap_notified)
		return -EINVAL;

	smc->saved_committed = true;
	/* apple,sleep-low-pins: off before the keys below, as macOS has them. */
	ret = apple_smc_sleep_gpios_low(smc);
	if (ret)
		goto out;
	/*
	 * Gen 1: WKTP between slpw and slpa. T8103's SMC has no pmVC; T6000's takes it
	 * before WKTP (apple,sleep-pmvc).
	 */
	if (apple_sleep_smc_gen1_keys()) {
		u8 wktp = 2;

		if (smc->sleep_pmvc_set) {
			ret = apple_smc_saved_write_u32(smc, SMC_KEY(pmVC), smc->sleep_pmvc);
			if (ret)
				goto out;
		}
		ret = apple_smc_saved_write(smc, SMC_KEY(WKTP), &wktp, sizeof(wktp));
		if (ret)
			goto out;
	}
	ret = apple_smc_saved_write_u32(smc, SMC_KEY(MBSE), SMC_KEY(slpa));
	if (ret)
		goto out;
	mdelay(SMC_SLEEP_ARM_MS);
	smc->ap_notified = true;
	ret = apple_rtkit_m5_saved_ap_power(smc->rtk, false, sent, ack);
	if (!ret) {
		/* Gen 1: what the SMC posted with its answer, out of the mailbox first */
		if (apple_sleep_smc_gen1_keys())
			apple_smc_saved_drain(smc);
		mdelay(apple_sleep_smc_settle_ms() ?: SMC_SLEEP_IDLE_MS);
	}
out:
	smc->saved_notice_error = ret;
	return ret;
}

static int apple_smc_sleep_saved_write_u32(void *data, u32 key, u32 value)
{
	struct apple_smc *smc = data;

	lockdep_assert_held(&smc->mutex);
	if (!irqs_disabled() || !smc->saved_scope || smc->ap_notified)
		return -EINVAL;
	/* Past irreversible commit: notifications are retained, not cancellations. */
	smc->saved_committed = true;
	return apple_smc_saved_write_u32(smc, key, value);
}

static const struct apple_sleep_smc_saved_ops apple_smc_j813_saved_ops = {
	.begin = apple_smc_sleep_saved_begin,
	.late_notice = apple_smc_sleep_after_peers,
	.end = apple_smc_j813_saved_end,
	.write_u32 = apple_smc_sleep_saved_write_u32,
};

static int apple_smc_prepare_policy(struct apple_smc *smc)
{
	const struct apple_sleep_smc_policy *p = smc->sleep_policy;
	struct apple_smc_key_info info;
	int ret;

	/* A timed-out warning may have taken effect. Keep rollback ownership
	 * even when its ACK never arrives; the command guard preserves SRAM.
	 */
	smc->sleep_warned = true;
	ret = apple_smc_write_u32(smc, SMC_KEY(MBSE), SMC_KEY(slpw));
	if (ret)
		return ret;
	smc->sleep_warn_ack = __arch_counter_get_cntpct();
	/* Process context: let the minimum pass without stretching the noirq tail. */
	usleep_range(p->warn_to_pmvc_us, p->warn_to_pmvc_us + 1000);
	if (!smc->sleep_pmvc_info) {
		ret = apple_smc_get_key_info(smc, SMC_KEY(pmVC), &info);
		if (ret < 0)
			return ret;
		if (info.size != sizeof(u32))
			return -EINVAL;
		smc->sleep_pmvc_info = true;
	}
	ret = apple_smc_write_u32(smc, SMC_KEY(pmVC), p->pmvc);
	if (ret)
		return ret;
	smc->sleep_pmvc_at = __arch_counter_get_cntpct();
	if (smc->sleep_wake_type && smc->has_wktp) {
		smc->wake_silent = true;
		ret = apple_smc_write_u8(smc, SMC_KEY(WKTP), SMC_WKTP_SLEEP);
		if (ret)
			return ret;
	}
	return apple_sleep_smc_register_saved(smc->dev, &apple_smc_saved_ops, smc);
}

/*
 * The saved-context guard, under the command mutex, without waiting for it: a sleep a user asks
 * for doesn't wait on a stuck command. The re-entry right after a counted dark wake does, for at
 * most SMC_DARK_REENTRY_MS: the notification of the event that woke it is still being handled
 * then, its ordinary command in flight, and refusing ended every dark wake in a full one.
 */
#define SMC_DARK_REENTRY_MS	2000

static int apple_smc_prepare_guard(struct apple_smc *smc)
{
	unsigned int ms = 0, limit = smc->dark_wakes ? SMC_DARK_REENTRY_MS : 0;
	int ret;

	for (;;) {
		ret = -EBUSY;
		if (mutex_trylock(&smc->mutex)) {
			ret = apple_smc_saved_guard(smc);
			mutex_unlock(&smc->mutex);
		}
		if (ret != -EBUSY || ms >= limit)
			break;
		msleep(10);
		ms += 10;
	}
	if (ms)
		dev_info(smc->dev, "dark wake's re-entry: the SMC was busy for %u ms (%d)\n", ms, ret);
	return ret;
}

/*
 * A Mac on the cable that restarts brings its port up in several steps, seconds apart. The first
 * one wakes this Mac darkly, and without a pause the next sleep's last steps, where nothing can
 * be refused, can meet the second. So such a sleep starts once the SMC has reported nothing for
 * SMC_PORT_QUIET_MS. A port that doesn't settle within SMC_PORT_SETTLE_MS gets a full wake.
 */
#define SMC_PORT_QUIET_MS	1500
#define SMC_PORT_SETTLE_MS	5000
#define SMC_PORT_STEP_MS	20

static void apple_smc_port_step(struct apple_smc *smc)
{
	if (IS_ENABLED(CONFIG_MFD_MACSMC_KUNIT_TEST))
		KUNIT_STATIC_STUB_REDIRECT(apple_smc_port_step, smc);

	msleep(SMC_PORT_STEP_MS);
}

static int apple_smc_port_settle(struct apple_smc *smc)
{
	unsigned int ms, quiet = 0, events = 0;
	int now, last;

	if (!smc->dark_wakes || !apple_smc_port_reasons_only(smc, smc->wake_record))
		return 0;
	last = atomic_read(&smc->notifications);
	for (ms = 0; quiet < SMC_PORT_QUIET_MS; ms += SMC_PORT_STEP_MS) {
		if (ms >= SMC_PORT_SETTLE_MS || pm_wakeup_pending()) {
			dev_info(smc->dev, "no sleep after a port's dark wake: %u SMC events in %u ms\n",
				 events, ms);
			return -EBUSY;
		}
		apple_smc_port_step(smc);
		quiet += SMC_PORT_STEP_MS;
		now = atomic_read(&smc->notifications);
		if (now != last) {
			events += now - last;
			last = now;
			quiet = 0;
		}
	}
	if (events)
		dev_info(smc->dev, "port settled %u ms after its dark wake, %u SMC events\n",
			 ms, events);
	return 0;
}

static int apple_smc_sleep_prepare(struct apple_smc *smc)
{
	int settled = apple_smc_port_settle(smc);

	if (settled)
		return settled; /* Before the SMC is warned: nothing to take back. */
	if (smc->saved_enabled) {
		int ret = apple_smc_prepare_guard(smc);

		if (ret)
			return ret; /* Do not replace a quarantined policy with NULL. */
	}
	smc->sleep_policy = apple_sleep_smc_policy();
	if (smc->sleep_policy) {
		int ret;

		if (apple_sleep_debug_link_up()) {
			smc->sleep_warn_late = true;
			return 0;
		}
		ret = apple_smc_prepare_policy(smc);

		if (ret && smc->sleep_warned) {
			int rollback = apple_smc_write_u32(smc, SMC_KEY(MBSE), SMC_KEY(waka));

			if (rollback) {
				smc->saved_recovery = true;
				smc->saved_restore_error = rollback;
			} else {
				smc->sleep_warned = false;
			}
		}
		if (ret && !smc->saved_recovery)
			smc->sleep_policy = NULL;
		return ret;
	}
	/*
	 * T8152 desktop boards with SMC-managed LOM (10GbE): enable LOM
	 * sleep/wake rail management (MSME = 1) once so SMC deasserts
	 * LOM_PMU_RESET_EN after deep sleep and pcie-apple can retrain the NIC.
	 */
	if (of_device_is_compatible(smc->dev->of_node, "apple,t8152-smc")) {
		u8 msme = 0;

		if (apple_smc_read_u8(smc, SMC_KEY(MSME), &msme) == 0 && !msme)
			apple_smc_write_u8(smc, SMC_KEY(MSME), 1);
	}
	if (apple_sleep_debug_link_up())
		smc->sleep_warn_late = true;
	else
		apple_smc_sleep_warn(smc);

	if (apple_sleep_smc_defer_notice())
		return apple_sleep_smc_register_saved(smc->dev, &apple_smc_j813_saved_ops, smc);
	return 0;
}

/*
 * A saved-context policy (the M5) is warned at .suspend, after the HID packets and well
 * before the commit; .prepare only checks the guard.
 */
static int apple_smc_prepare(struct device *dev)
{
	struct apple_smc *smc = dev_get_drvdata(dev);

	if (!pm_suspend_via_firmware())
		return 0;
	if (apple_sleep_smc_policy()) {
		int ret = 0;

		if (smc->saved_enabled) {
			/* A sleep right after a dark wake finds the wake's commands in flight */
			mutex_lock(&smc->mutex);
			ret = apple_smc_saved_guard(smc);
			mutex_unlock(&smc->mutex);
		}
		return ret;
	}
	return apple_smc_sleep_prepare(smc);
}

static int apple_smc_suspend(struct device *dev)
{
	struct apple_smc *smc = dev_get_drvdata(dev);

	if (!pm_suspend_via_firmware() || !apple_sleep_smc_policy())
		return 0;
	return apple_smc_sleep_prepare(smc);
}

/* Warned, and a refusal came before the notice: tell it the sleep is off. */
static void apple_smc_complete(struct device *dev)
{
	struct apple_smc *smc = dev_get_drvdata(dev);

	apple_sleep_smc_unregister(dev);
	/* A full wake ends the run of dark ones. */
	if (!pm_dark_wake())
		smc->dark_wakes = smc->radio_dark_wakes = 0;

	/* Not saved_pending: an ordinary command may be in flight here, and it is read without the mutex. */
	if (smc->saved_enabled && (smc->saved_recovery || smc->saved_fault)) {
		dev_err(dev, "SMC quarantined after the sleep: notice=%d restore=%d fault=%d pending=%d\n",
			smc->saved_notice_error, smc->saved_restore_error,
			smc->saved_fault, smc->saved_pending);
		return; /* Keep warning, policy and ownership for diagnosis/recovery. */
	}
	smc->sleep_warn_late = false;
	if (smc->sleep_low_pins_lowered)
		apple_smc_sleep_gpios_high(smc);
	if (smc->sleep_warned) {
		if (smc->sleep_policy) {
			int ret = apple_smc_write_u32(smc, SMC_KEY(MBSE), SMC_KEY(waka));

			if (!ret) {
				apple_smc_sleep_wait(__arch_counter_get_cntpct(), smc->sleep_policy->waka_to_pmvc_us);
				ret = apple_smc_write_u32(smc, SMC_KEY(pmVC), smc->sleep_policy->pmvc);
			}
			if (ret) {
				smc->saved_recovery = true;
				smc->saved_restore_error = ret;
				dev_err(smc->dev, "SMC sleep warning rollback failed: %d\n", ret);
				return;
			}
		} else {
			apple_smc_write_mbse(smc, SMC_KEY(waka));
		}
		smc->sleep_warned = false;
	}
	smc->sleep_policy = NULL;
	if (smc->has_wktp) {
		if (pm_dark_wake()) {
			smc->wktp_dark_pending = true;
		} else {
			smc->wktp_dark_pending = false;
			smc->wake_silent = false;
			apple_smc_write_full_wake(smc);
		}
	}
	/* A commit the SMC refused, or dark wakes that ended in a refusal. */
	if (!pm_dark_wake())
		apple_smc_wake_full(smc);
}

/*
 * If dark-wake re-entry aborts in an earlier device's ->prepare(), SMC does
 * not receive a second ->complete() once the PM core clears dark wake and
 * fires PM_POST_SUSPEND. Unwind any deferred WKTP restore and dark-wake
 * counters here.
 */
static void apple_smc_pm_post_suspend(struct apple_smc *smc)
{
	if (pm_dark_wake())
		return;

	apple_sleep_radio_wake_set(APPLE_SLEEP_RADIO_WAKE_ALL, false);
	smc->dark_wakes = 0;
	smc->radio_dark_wakes = 0;

	if (smc->saved_enabled && (smc->saved_recovery || smc->saved_fault))
		return;

	if (smc->wktp_dark_pending) {
		smc->wktp_dark_pending = false;
		smc->wake_silent = false;
		apple_smc_write_full_wake(smc);
	}
	apple_smc_wake_full(smc);
}

static int apple_smc_pm_notify(struct notifier_block *nb, unsigned long action, void *data)
{
	struct apple_smc *smc = container_of(nb, struct apple_smc, pm_nb);

	if (action == PM_POST_SUSPEND)
		apple_smc_pm_post_suspend(smc);
	return NOTIFY_DONE;
}

static void apple_smc_unregister_pm_notifier(void *data)
{
	struct apple_smc *smc = data;

	unregister_pm_notifier(&smc->pm_nb);
}

/*
 * For at least @min_ms, then until the outbox is quiet for @quiet_ms. The events go to their
 * handlers as usual, through the RTKit worker.
 */
static void apple_smc_outbox_poll(struct apple_smc *smc, const char *after,
				  unsigned int min_ms, unsigned int quiet_ms)
{
	unsigned int ms, quiet = 0, count = 0, last = 0;
	int ret;

	if (IS_ENABLED(CONFIG_MFD_MACSMC_KUNIT_TEST))
		KUNIT_STATIC_STUB_REDIRECT(apple_smc_outbox_poll, smc, after, min_ms, quiet_ms);

	for (ms = 0; ms < SMC_OUTBOX_SETTLE_MS && (ms < min_ms || quiet < quiet_ms); ms++) {
		ret = apple_rtkit_poll(smc->rtk);
		if (ret > 0) {
			count += ret;
			last = ms;
			quiet = 0;
		} else {
			quiet++;
		}
		usleep_range(1000, 1200);
	}
	/* A debug cable only. */
	dev_info(smc->dev, "%s: %u messages in %u ms, the last at %u ms%s\n", after, count, ms,
		 last, ms >= SMC_OUTBOX_SETTLE_MS ? ", still busy" : "");
}

/* The noirq suspend's part, polled: the cut, a late warning, the commit's notices. */
static int apple_smc_sleep_enter(struct apple_smc *smc)
{
	if (apple_sleep_debug_link_cut())
		apple_smc_outbox_poll(smc, "debug link cut", 0, SMC_OUTBOX_QUIET_MS);
	if (smc->sleep_warn_late) {
		smc->sleep_warn_late = false;
		apple_smc_sleep_warn(smc);
		apple_smc_outbox_poll(smc, "late sleep warning", SMC_SLEEP_WARN_MS, 0);
	}

	/* Warning and debug-link handling stay in noirq; only the notice moves. */
	if (apple_sleep_smc_defer_notice())
		return 0;
	return apple_smc_sleep_commit(smc);
}

static int apple_smc_suspend_noirq(struct device *dev)
{
	struct apple_smc *smc = dev_get_drvdata(dev);
	int ret;

	if (!pm_suspend_via_firmware())
		return 0;

	/* For the time asleep a dark wake logs: boot time counts the sleep, monotonic doesn't. */
	smc->sleep_entry_boot = ktime_get_boottime();
	smc->sleep_entry_mono = ktime_get();
	if (smc->sleep_policy) {
		if (!smc->sleep_warn_late)
			return 0; /* Deferred to shared final returning check, before last_stop. */
		smc->sleep_warn_late = false;
		apple_smc_set_polled(smc, true);
		if (apple_sleep_debug_link_cut())
			apple_smc_outbox_poll(smc, "debug link cut (policy)", 0, 250);
		ret = apple_smc_prepare_policy(smc);
		if (ret && smc->sleep_warned) {
			int rollback = apple_smc_write_u32(smc, SMC_KEY(MBSE), SMC_KEY(waka));

			if (rollback) {
				smc->saved_recovery = true;
				smc->saved_restore_error = rollback;
			} else {
				smc->sleep_warned = false;
			}
		}
		apple_smc_set_polled(smc, false);
		if (ret && !smc->saved_recovery)
			smc->sleep_policy = NULL;
		return ret;
	}
	if (!smc->sleep_warned && !smc->sleep_warn_late)
		return 0;

	apple_smc_set_polled(smc, true);
	ret = apple_smc_sleep_enter(smc);
	apple_smc_set_polled(smc, false);

	return ret;
}

static int apple_smc_resume_noirq(struct device *dev)
{
	struct apple_smc *smc = dev_get_drvdata(dev);
	bool woken;

	if (!pm_suspend_via_firmware())
		return 0;

	woken = smc->woken_done;

	/* This wake's own: never left for another attempt's resume */
	smc->woken_done = false;
	/*
	 * A wake by something the SMC reports (a port's plug or unplug) brings a notification
	 * right behind it, and its handler's ordinary command can be in flight here: posted, its
	 * reply waiting in the mailbox with the interrupt still off. That is no unresolved saved
	 * command. Take the reply in by polling before judging the lane; refusing here left the
	 * SMC without its AP ON notice and ANS waiting for its topology ("timed out waiting for
	 * topology from SMC", ANS crashed 10 s into the wake).
	 */
	if (smc->saved_enabled && !smc->saved_recovery && !smc->saved_fault)
		apple_smc_poll_in_flight(smc);

	if (smc->saved_enabled && (smc->saved_recovery || smc->saved_pending ||
				   smc->saved_fault)) {
		/* Never taken by a later resume that had no scope of its own */
		smc->saved_wake = false;
		return smc->saved_restore_error ?: smc->saved_fault ?: -EBUSY;
	}
	if (smc->saved_enabled && (smc->sleep_policy || smc->saved_wake)) {
		if (smc->saved_wake) {
			apple_smc_set_polled(smc, true);
			apple_smc_sleep_wake(smc, woken);
			apple_smc_set_polled(smc, false);
			smc->saved_wake = false;
		}
		return smc->saved_recovery ? smc->saved_restore_error : 0;
	}
	if (smc->ap_notified) {
		apple_smc_set_polled(smc, true);
		apple_smc_sleep_wake(smc, false);
		apple_smc_set_polled(smc, false);
	}

	return 0;
}

#ifdef CONFIG_HIBERNATION
/*
 * Hibernation. The image is written with the SMC left running: the driver keeps no state that
 * has to survive in it, and thermal and power management go on while it is written. The kernel
 * that loads an image binds this driver like any boot and holds a live session; the firmware
 * would never answer the restored kernel's new start (IOP power INIT) with a HELLO from there.
 * So that kernel's .freeze, right before the jump, quiesces it, the state the teardown leaves
 * it in and from which a wake starts a new session, and .restore always starts one: the same
 * state whether the loading kernel is the one that wrote the image (test_resume) or one started
 * by a boot.
 */
static bool apple_smc_handed_over;

static int apple_smc_freeze(struct device *dev)
{
	struct apple_smc *smc = dev_get_drvdata(dev);
	int ret;

	if (!pm_hibernate_is_loading() || !smc || !apple_rtkit_is_running(smc->rtk))
		return 0;

	apple_smc_write_flag(smc, SMC_KEY(NTAP), false);
	ret = apple_rtkit_quiesce(smc->rtk);
	if (ret) {
		/*
		 * Failing here would abandon the image, whose signature is already gone, and leave
		 * this kernel without a session: enter the image anyway, its restore tries a new
		 * session.
		 */
		dev_err(dev, "could not quiesce the SMC for the image: %d\n", ret);
		return 0;
	}
	apple_smc_handed_over = true;
	dev_dbg(dev, "SMC quiesced for the restored kernel\n");
	return 0;
}

static int apple_smc_restore(struct device *dev)
{
	struct apple_smc *smc = dev_get_drvdata(dev);
	int ret;

	/* Even a failed restart must invalidate metadata saved in the image. */
	smc->bind_gen = 0;

	/*
	 * The RTKit bookkeeping restored from the image still marks the session running, in which
	 * state a wake is refused: back to the state probe starts from first.
	 */
	ret = apple_rtkit_reinit(smc->rtk);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to reinit RTKit on restore");

	smc->boot_stage = APPLE_SMC_BOOTING;
	ret = apple_rtkit_wake(smc->rtk);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to wake up SMC on restore");

	ret = apple_smc_start(smc);
	if (ret)
		return ret;

	/* A new firmware instance: nothing says its key table is the same. */
	ret = apple_smc_read_key_count(smc);
	if (ret)
		return ret;

	/* The notifier chain and the sub-devices on it are in the image; only the flag is not. */
	apple_smc_write_flag(smc, SMC_KEY(NTAP), true);
	return 0;
}

/* The hand-over above, but the image could not be entered: a new session the same way. */
static int apple_smc_thaw(struct device *dev)
{
	if (!apple_smc_handed_over)
		return 0;
	apple_smc_handed_over = false;
	return apple_smc_restore(dev);
}
#endif

static const struct dev_pm_ops apple_smc_pm_ops = {
	.prepare = pm_sleep_ptr(apple_smc_prepare),
	.suspend = pm_sleep_ptr(apple_smc_suspend),
	.complete = pm_sleep_ptr(apple_smc_complete),
#ifdef CONFIG_HIBERNATION
	.freeze = apple_smc_freeze,
	.thaw = apple_smc_thaw,
	.poweroff = apple_smc_freeze,
	.restore = apple_smc_restore,
#endif
	NOIRQ_SYSTEM_SLEEP_PM_OPS(apple_smc_suspend_noirq, apple_smc_resume_noirq)
};

static void apple_smc_remove(struct platform_device *pdev)
{
	/* Driver core holds device_lock: the sleep's PM scope must have ended
	 * before this can run, and unregister excludes future scope setup.
	 */
	apple_sleep_smc_unregister(&pdev->dev);
	apple_sleep_set_radio_wake_relay(false);
}

static struct platform_driver apple_smc_driver = {
	.driver = {
		.name = "macsmc",
		.of_match_table = apple_smc_of_match,
		.pm = pm_sleep_ptr(&apple_smc_pm_ops),
	},
	.probe = apple_smc_probe,
	.remove = apple_smc_remove,
};
module_platform_driver(apple_smc_driver);

MODULE_AUTHOR("Hector Martin <marcan@marcan.st>");
MODULE_AUTHOR("Sven Peter <sven@kernel.org>");
MODULE_LICENSE("Dual MIT/GPL");
MODULE_DESCRIPTION("Apple SMC driver");

#if IS_ENABLED(CONFIG_MFD_MACSMC_KUNIT_TEST)
#include "macsmc-test.c"
#endif
