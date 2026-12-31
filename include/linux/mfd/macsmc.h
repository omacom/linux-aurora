/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/*
 * Apple SMC (System Management Controller) core definitions
 *
 * Copyright (C) The Asahi Linux Contributors
 */

#ifndef _LINUX_MFD_MACSMC_H
#define _LINUX_MFD_MACSMC_H

#include <linux/soc/apple/rtkit.h>

/**
 * typedef smc_key - Alias for u32 to be used for SMC keys
 *
 * SMC keys are 32bit integers containing packed ASCII characters in natural
 * integer order, i.e. 0xAABBCCDD, which represent the FourCC ABCD.
 * The SMC driver is designed with this assumption and ensures the right
 * endianness is used when these are stored to memory and sent to or received
 * from the actual SMC firmware (which can be done in either shared memory or
 * as 64bit mailbox message on Apple Silicon).
 * Internally, SMC stores these keys in a table sorted lexicographically and
 * allows resolving an index into this table to the corresponding SMC key.
 * Thus, storing keys as u32 is very convenient as it allows to e.g. use
 * normal comparison operators which directly map to the natural order used
 * by SMC firmware.
 *
 * This simple type alias is introduced to allow easy recognition of SMC key
 * variables and arguments.
 */
typedef u32 smc_key;

/**
 * SMC_KEY - Convert FourCC SMC keys in source code to smc_key
 *
 * This macro can be used to easily define FourCC SMC keys in source code
 * and convert these to u32 / smc_key, e.g. SMC_KEY(NTAP) will expand to
 * 0x4e544150.
 *
 * @s: FourCC SMC key to be converted
 */
#define SMC_KEY(s) (smc_key)(_SMC_KEY(#s))
#define _SMC_KEY(s) (((s)[0] << 24) | ((s)[1] << 16) | ((s)[2] << 8) | (s)[3])
#define __SMC_KEY(a, b, c, d) (((u32)(a) << 24) | ((u32)(b) << 16) | ((u32)(c) << 8) | ((u32)(d)))

#define APPLE_SMC_READABLE BIT(7)
#define APPLE_SMC_WRITABLE BIT(6)
#define APPLE_SMC_FUNCTION BIT(4)

/**
 * struct apple_smc_key_info - Information for a SMC key as returned by SMC
 * @type_code: FourCC code indicating the type for this key.
 *             Known types:
 *              ch8*: ASCII string
 *              flag: Boolean, 1 or 0
 *              flt: 32-bit single-precision IEEE 754 float
 *              hex: Binary data
 *              ioft: 64bit Unsigned fixed-point intger (48.16)
 *              {si,ui}{8,16,32,64}: Signed/Unsigned 8-/16-/32-/64-bit integer
 * @size: Size of the buffer associated with this key
 * @flags: Bitfield encoding flags (APPLE_SMC_{READABLE,WRITABLE,FUNCTION})
 */
struct apple_smc_key_info {
	u32 type_code;
	u8 size;
	u8 flags;
};

/**
 * enum apple_smc_boot_stage - SMC boot stage
 * @APPLE_SMC_BOOTING: SMC is booting
 * @APPLE_SMC_INITIALIZED: SMC is initialized and ready to use
 * @APPLE_SMC_ERROR_NO_SHMEM: Shared memory could not be initialized during boot
 * @APPLE_SMC_ERROR_CRASHED: SMC has crashed
 */
enum apple_smc_boot_stage {
	APPLE_SMC_BOOTING,
	APPLE_SMC_INITIALIZED,
	APPLE_SMC_ERROR_NO_SHMEM,
	APPLE_SMC_ERROR_CRASHED
};

struct apple_smc_wake_reason;

/**
 * struct apple_smc
 * @dev: Underlying device struct for the physical backend device
 * @bind_gen: Generation of the initialized SMC session, zero before startup
 * @key_count: Number of available SMC keys
 * @first_key: First valid SMC key
 * @last_key: Last valid SMC key
 * @event_handlers: Notifier call chain for events received from SMC; when
 *                  non-NULL, the notifier data pointer points to a u64
 *                  CLOCK_MONOTONIC receive timestamp in nanoseconds (0 for
 *                  sleep-buffered notifications)
 * @rtk: Pointer to Apple RTKit instance
 * @init_done: Completion for initialization
 * @boot_stage: Current boot stage of SMC
 * @sram: Pointer to SRAM resource
 * @sram_base: SRAM base address
 * @shmem: RTKit shared memory structure for SRAM
 * @msg_id: Current message id for commands, will be incremented for each command
 * @atomic_mode: Flag set when atomic mode is entered
 * @atomic_pending: Flag indicating pending atomic command
 * @cmd_done: Completion for command execution in non-atomic mode
 * @cmd_ret: Return value from SMC for last command
 * @mutex: Mutex for non-atomic mode
 * @lock: Spinlock for atomic mode
 */
struct apple_sleep_smc_policy;

struct apple_smc {
	struct device *dev;
	u64 bind_gen;

	u32 key_count;
	smc_key first_key;
	smc_key last_key;

	struct blocking_notifier_head event_handlers;

	struct apple_rtkit *rtk;

	/* Between the AP power notices of a firmware-driven suspend. */
	bool ap_notified;
	/* Told of a coming sleep, and not yet of its end. */
	bool sleep_warned;
	/* Notifications taken out of the outbox. */
	atomic_t notifications;
	const struct apple_sleep_smc_policy *sleep_policy;
	u64 sleep_warn_ack;
	u64 sleep_pmvc_at;
	bool sleep_pmvc_info;
	/* WKTP (1-byte writable) supported: notify SMC on full wake. */
	bool has_wktp;
	/* Full-wake WKTP restore deferred across a dark wake; unwind on PM_POST_SUSPEND. */
	bool wktp_dark_pending;
	struct notifier_block pm_nb;
	/* The saved scope's pmVC after ANS, and when it was answered. */
	bool saved_pmvc_sent;
	u64 saved_pmvc_at;
	/* T6050's saved-context ownership over a sleep. Protected by the
	 * command mutex, or by the exclusive synchronized RX/PM scope. RX may
	 * resolve only the matching pending ID; timeout never cancels SRAM use.
	 */
	bool saved_enabled, saved_blocked, saved_scope, saved_committed;
	bool saved_pending, saved_recovery, saved_wake;
	int saved_fault, saved_notice_error, saved_restore_error;
	/*
	 * T6050: the wake record and waka, taken cleanly right after AP ON at the platform
	 * wake (the sleep driver's .woken), for the noirq resume; when waka was answered.
	 */
	bool woken_done, woken_mbsw;
	u64 waka_at;
	/* T6050: MSLD as read right after waka, for the noirq resume's lid handling */
	bool wake_lid_read;
	u8 wake_lid;
	int wake_lid_ret;
	u64 saved_unexpected;
	/* WKTP left at its sleep value: written back once a wake is a full one. */
	bool wake_silent;
	/* apple,sleep-wake-type: WKTP written at the sleep commit. */
	bool sleep_wake_type;
	/* apple,sleep-pmvc: when set, the pmVC value written at the sleep commit. */
	bool sleep_pmvc_set;
	u32 sleep_pmvc;
	/* pmVC was written at sleep commit without sleep_policy and must be restored on refusal. */
	bool sleep_pmvc_written;
	/* apple,sleep-low-pins: SMC GPIOs low from the sleep notice to after waka. */
	u32 sleep_low_pins[4];
	unsigned int sleep_low_pin_count;
	/* Bit n: sleep_low_pins[n] was lowered for this sleep. */
	unsigned long sleep_low_pins_lowered;
	/* To be told at the noirq suspend, after the debug link's cut. */
	bool sleep_warn_late;
	/* In a noirq phase: replies are polled for. */
	bool polled;
	/* MBSW at the last wake: what the SMC had woken the AP for. */
	u64 wake_record;
	/*
	 * J714s: dark wakes since the last full wake (for a port or the radio alone), those for the
	 * radio alone among them, and when the last sleep began.
	 */
	unsigned int dark_wakes, radio_dark_wakes;
	/* MBSW bits that, alone, are a dark wake (apple,dark-wake-reasons) */
	u64 dark_wake_mask;
	ktime_t sleep_entry_boot, sleep_entry_mono;
	/* MBSW's bits as this SoC numbers them, from the probe. */
	const struct apple_smc_wake_reason *wake_reasons;
	/* wake_reasons came from the board's device tree, not a built-in table */
	bool wake_reasons_described;

	struct completion init_done;
	enum apple_smc_boot_stage boot_stage;

	struct resource *sram;
	void __iomem *sram_base;
	struct apple_rtkit_shmem shmem;

	unsigned int msg_id;

	bool atomic_mode;
	bool atomic_pending;
	struct completion cmd_done;
	u64 cmd_ret;

	struct mutex mutex;
	spinlock_t lock;
};

/**
 * apple_smc_read - Read size bytes from given SMC key into buf
 * @smc: Pointer to apple_smc struct
 * @key: smc_key to be read
 * @buf: Buffer into which size bytes of data will be read from SMC
 * @size: Number of bytes to be read into buf
 *
 * Return: Zero on success, negative errno on error
 */
int apple_smc_read(struct apple_smc *smc, smc_key key, void *buf, size_t size);

/**
 * apple_smc_write - Write size bytes into given SMC key from buf
 * @smc: Pointer to apple_smc struct
 * @key: smc_key data will be written to
 * @buf: Buffer from which size bytes of data will be written to SMC
 * @size: Number of bytes to be written
 *
 * Return: Zero on success, negative errno on error
 */
int apple_smc_write(struct apple_smc *smc, smc_key key, const void *buf, size_t size);

/**
 * apple_smc_write_noirq - apple_smc_write() from another device's noirq callbacks
 * @smc: Pointer to apple_smc struct
 * @key: smc_key data will be written to
 * @buf: Buffer from which size bytes of data will be written to SMC
 * @size: Number of bytes to be written
 *
 * The reply is polled for: device interrupts are off. Only for a caller that a
 * device link orders before the SMC's noirq suspend and after its noirq resume.
 *
 * Return: Zero on success, negative errno on error
 */
int apple_smc_write_noirq(struct apple_smc *smc, smc_key key, const void *buf, size_t size);

struct device_node;
struct platform_device;

#define APPLE_SMC_WARM_RESET_WRITES	4

/**
 * struct apple_smc_warm_reset - a PCIe endpoint's reset through an SMC key
 * @smc: the SMC's device (a reference, dropped by apple_smc_warm_reset_put())
 * @key: the key to write
 * @count: how many writes
 * @writes: per write, the key's value (its bytes from the cell's most significant down)
 *	and the wait after it in microseconds
 *
 * Read from a PCIe root port's "apple,function-warm-reset" and "apple,warm-reset-writes"
 * (bindings/pci/apple,pcie.yaml).
 */
struct apple_smc_warm_reset {
	struct platform_device *smc;
	smc_key key;
	unsigned int count;
	u32 writes[2 * APPLE_SMC_WARM_RESET_WRITES];
};

/**
 * apple_smc_warm_reset_parse - read a root port's warm reset
 * @np: the root port's node
 * @wr: filled in on success
 *
 * Return: Zero on success, -ENODEV when the port describes none or its SMC has no device,
 * -EINVAL when the writes are malformed.
 */
int apple_smc_warm_reset_parse(struct device_node *np, struct apple_smc_warm_reset *wr);

/**
 * apple_smc_warm_reset_put - drop the reference apple_smc_warm_reset_parse() took
 * @wr: the parsed reset; cleared
 */
void apple_smc_warm_reset_put(struct apple_smc_warm_reset *wr);

/**
 * apple_smc_warm_reset_ready - report whether the SMC for @wr is bound
 * @wr: the parsed reset
 *
 * Return: True when @wr has a parsed reset and its SMC device is bound.
 */
bool apple_smc_warm_reset_ready(const struct apple_smc_warm_reset *wr);

/**
 * apple_smc_warm_reset_lock - pin the SMC binding across a runtime warm reset
 * @wr: the parsed reset
 *
 * Acquires the SMC device lock and verifies that the SMC driver is bound.
 * Callers must pair a true return with apple_smc_warm_reset_unlock() and call
 * apple_smc_warm_reset_locked() while holding it.
 *
 * Return: True when locked and bound, false otherwise (unlocked).
 */
bool apple_smc_warm_reset_lock(const struct apple_smc_warm_reset *wr);

/**
 * apple_smc_warm_reset_unlock - release the lock taken by apple_smc_warm_reset_lock()
 * @wr: the parsed reset
 */
void apple_smc_warm_reset_unlock(const struct apple_smc_warm_reset *wr);

/**
 * apple_smc_warm_reset_locked - give a parsed warm reset with the SMC binding pinned
 * @wr: the parsed reset
 * @noirq: from another device's noirq callbacks
 *
 * Return: Zero on success, -ENODEV when the SMC isn't bound, or the first write's error.
 */
int apple_smc_warm_reset_locked(const struct apple_smc_warm_reset *wr, bool noirq);

/**
 * apple_smc_warm_reset - give a parsed warm reset
 * @wr: the parsed reset
 * @noirq: from another device's noirq callbacks: the replies are polled for and the waits
 *	busy-wait, as for apple_smc_write_noirq()
 *
 * Return: Zero on success, -ENODEV when the SMC isn't bound, or the first write's error.
 */
int apple_smc_warm_reset(const struct apple_smc_warm_reset *wr, bool noirq);

/**
 * apple_smc_enter_atomic - Enter atomic mode to be able to use apple_smc_write_atomic
 * @smc: Pointer to apple_smc struct
 *
 * This function switches the SMC backend to atomic mode which allows the
 * use of apple_smc_write_atomic while disabling *all* other functions.
 * This is only used for shutdown/reboot which requires writing to a SMC
 * key from atomic context.
 *
 * Return: Zero on success, negative errno on error
 */
int apple_smc_enter_atomic(struct apple_smc *smc);

/**
 * apple_smc_write_atomic - Write size bytes into given SMC key from buf without sleeping
 * @smc: Pointer to apple_smc struct
 * @key: smc_key data will be written to
 * @buf: Buffer from which size bytes of data will be written to SMC
 * @size: Number of bytes to be written
 *
 * Note that this function will fail if apple_smc_enter_atomic hasn't been
 * called before.
 *
 * Return: Zero on success, negative errno on error
 */
int apple_smc_write_atomic(struct apple_smc *smc, smc_key key, const void *buf, size_t size);

/**
 * apple_smc_rw - Write and then read using the given SMC key
 * @smc: Pointer to apple_smc struct
 * @key: smc_key data will be written to
 * @wbuf: Buffer from which size bytes of data will be written to SMC
 * @wsize: Number of bytes to be written
 * @rbuf: Buffer to which size bytes of data will be read from SMC
 * @rsize: Number of bytes to be read
 *
 * Return: Zero on success, negative errno on error
 */
int apple_smc_rw(struct apple_smc *smc, smc_key key, const void *wbuf, size_t wsize,
		 void *rbuf, size_t rsize);

/**
 * apple_smc_get_key_by_index - Given an index return the corresponding SMC key
 * @smc: Pointer to apple_smc struct
 * @index: Index to be resolved
 * @key: Buffer for SMC key to be returned
 *
 * Return: Zero on success, negative errno on error
 */
int apple_smc_get_key_by_index(struct apple_smc *smc, int index, smc_key *key);

/**
 * apple_smc_get_key_info - Get key information from SMC
 * @smc: Pointer to apple_smc struct
 * @key: Key to acquire information for
 * @info: Pointer to struct apple_smc_key_info which will be filled
 *
 * Return: Zero on success, negative errno on error
 */
int apple_smc_get_key_info(struct apple_smc *smc, smc_key key, struct apple_smc_key_info *info);

/**
 * apple_smc_key_exists - Check if the given SMC key exists
 * @smc: Pointer to apple_smc struct
 * @key: smc_key to be checked
 *
 * Return: True if the key exists, false otherwise
 */
static inline bool apple_smc_key_exists(struct apple_smc *smc, smc_key key)
{
	return apple_smc_get_key_info(smc, key, NULL) >= 0;
}

#define APPLE_SMC_TYPE_OPS(type) \
	static inline int apple_smc_read_##type(struct apple_smc *smc, smc_key key, type *p) \
	{ \
		int ret = apple_smc_read(smc, key, p, sizeof(*p)); \
		if (ret < 0) \
			return ret; \
		if (ret != sizeof(*p)) { \
			*p = 0; \
			return -EIO; \
		} \
		return 0; \
	} \
	static inline int apple_smc_write_##type(struct apple_smc *smc, smc_key key, type p) \
	{ \
		return apple_smc_write(smc, key, &p, sizeof(p)); \
	} \
	static inline int apple_smc_write_##type##_atomic(struct apple_smc *smc, smc_key key, type p) \
	{ \
		return apple_smc_write_atomic(smc, key, &p, sizeof(p)); \
	} \
	static inline int apple_smc_rw_##type(struct apple_smc *smc, smc_key key, \
					      type w, type *r) \
	{ \
		int ret = apple_smc_rw(smc, key, &w, sizeof(w), r, sizeof(*r)); \
		if (ret < 0) \
			return ret; \
		if (ret != sizeof(*r)) { \
			*r = 0; \
			return -EIO; \
		} \
		return 0; \
	}

APPLE_SMC_TYPE_OPS(u64)
APPLE_SMC_TYPE_OPS(u32)
APPLE_SMC_TYPE_OPS(u16)
APPLE_SMC_TYPE_OPS(u8)
APPLE_SMC_TYPE_OPS(s64)
APPLE_SMC_TYPE_OPS(s32)
APPLE_SMC_TYPE_OPS(s16)
APPLE_SMC_TYPE_OPS(s8)

struct device;

/*
 * Hotspot fan-assistance thresholds read from the machine's SMC hwmon device
 * tree node (macsmc_soc_die active trip temperature, hysteresis-derived
 * release temperature, and minimum hold time).
 */
struct macsmc_hwmon_fan_assist {
	int trigger_mc;
	int release_mc;
	unsigned int hold_ms;
};

/*
 * The SMC hwmon cell's fan control for a kernel thermal policy (a GPU
 * governor): see drivers/hwmon/macsmc-hwmon.c.
 */
#if IS_REACHABLE(CONFIG_SENSORS_MACSMC_HWMON)
int macsmc_hwmon_fans_request(struct device *dev, unsigned int permille,
			      unsigned int min_step_rpm);
int macsmc_hwmon_fans_request_manual(struct device *dev, unsigned int permille,
				     unsigned int min_step_rpm);
bool macsmc_hwmon_hotspot_assist_available(void);
int macsmc_hwmon_hotspot_assist_policy(struct device *dev,
				       struct macsmc_hwmon_fan_assist *policy);
#else
static inline int macsmc_hwmon_fans_request(struct device *dev, unsigned int permille,
					    unsigned int min_step_rpm)
{
	return -ENODEV;
}
static inline int macsmc_hwmon_fans_request_manual(struct device *dev, unsigned int permille,
						   unsigned int min_step_rpm)
{
	return -ENODEV;
}
static inline bool macsmc_hwmon_hotspot_assist_available(void)
{
	return false;
}
static inline int macsmc_hwmon_hotspot_assist_policy(struct device *dev,
						     struct macsmc_hwmon_fan_assist *policy)
{
	return -ENODEV;
}
#endif

static inline int apple_smc_read_flag(struct apple_smc *smc, smc_key key, bool *flag)
{
	u8 val;
	int ret = apple_smc_read_u8(smc, key, &val);

	if (ret < 0)
		return ret;

	*flag = val ? true : false;
	return ret;
}

static inline int apple_smc_write_flag(struct apple_smc *smc, smc_key key, bool state)
{
	return apple_smc_write_u8(smc, key, state ? 1 : 0);
}

static inline int apple_smc_write_flag_atomic(struct apple_smc *smc, smc_key key, bool state)
{
	return apple_smc_write_u8_atomic(smc, key, state ? 1 : 0);
}

#endif
