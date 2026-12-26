// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Apple SMC Power/Battery Management Driver
 *
 * This driver exposes battery telemetry (voltage, current, temperature, health)
 * and AC adapter status provided by the Apple SMC (System Management Controller)
 * on Apple Silicon systems.
 *
 * Copyright The Asahi Linux Contributors
 */

#include <linux/bitfield.h>
#include <linux/ctype.h>
#include <linux/delay.h>
#include <linux/devm-helpers.h>
#include <linux/limits.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/mfd/macsmc.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/reboot.h>
#include <linux/seq_buf.h>
#include <linux/suspend.h>
#include <linux/sysfs.h>
#include <linux/umh.h>
#include <linux/workqueue.h>

#include <kunit/static_stub.h>

#define MAX_STRING_LENGTH 256

/*
 * The SMC reports charge in mAh (Coulombs) but energy in mWh (Joules).
 * We lack a register for "Nominal Voltage" or "Energy Accumulator".
 * We use a fixed 3.8V/cell constant to approximate energy stats for userspace,
 * derived from empirical data across supported MacBook models.
 */
#define MACSMC_NOMINAL_CELL_VOLTAGE_MV 3800

/* SMC Key Flags */
#define CHNC_BATTERY_FULL	BIT(0)
#define CHNC_NO_CHARGER		BIT(7)
#define CHNC_NOCHG_CH0C		BIT(14)
#define CHNC_NOCHG_CH0B_CH0K	BIT(15)
#define CHNC_BATTERY_FULL_2	BIT(18)
#define CHNC_BMS_BUSY		BIT(23)
#define CHNC_CHLS_LIMIT		BIT(24)
#define CHNC_NOAC_CH0J		BIT(53)
#define CHNC_NOAC_CH0I		BIT(54)

#define CH0R_LOWER_FLAGS	GENMASK(15, 0)
#define CH0R_NOAC_CH0I		BIT(0)
#define CH0R_NOAC_DISCONNECTED	BIT(4)
#define CH0R_NOAC_CH0J		BIT(5)
#define CH0R_BMS_BUSY		BIT(8)
#define CH0R_NOAC_CH0K		BIT(9)
#define CH0R_NOAC_CHWA		BIT(11)

#define CH0X_CH0C		BIT(0)
#define CH0X_CH0B		BIT(1)

#define ACSt_CAN_BOOT_AP	BIT(2)
#define ACSt_CAN_BOOT_IBOOT	BIT(1)

#define CHWA_CHLS_FIXED_START_OFFSET	5
#define CHLS_MIN_END_THRESHOLD		10
#define CHLS_FORCE_DISCHARGE		0x100
/* Hold the charge at the CHLS limit instead of charging through to full */
#define CHLS_HOLD			0x200
#define CHLS_LIMIT_MASK			0xff
#define CHLS_MAX_HOLD_LIMIT		99
/* CH0J: 1 cuts external power inflow, the system runs from the battery */
#define CH0J_INFLOW_OFF			1
/* CHIE: bit 3 (0x08) cuts external power inflow on modern Apple Silicon SMC */
#define CHIE_INFLOW_OFF			BIT(3)
#define CHWA_FIXED_END_THRESHOLD	80
/* Round to the nearer of the fixed limit and 100%. Keep the limit on a tie. */
#define CHWA_END_MIDPOINT		((CHWA_FIXED_END_THRESHOLD + 100) / 2)

#define MACSMC_MAX_BATT_PROPS		50
#define MACSMC_MAX_AC_PROPS		10

struct macsmc_power {
	struct device *dev;
	struct apple_smc *smc;

	/*
	 * Serializes the charge settings: the CHLS threshold and behaviour
	 * setters each read, modify and write bits of the same key.
	 */
	struct mutex charge_lock;

	struct power_supply_desc ac_desc;
	struct power_supply_desc batt_desc;

	struct power_supply *batt;
	struct power_supply *ac;

	char model_name[MAX_STRING_LENGTH];
	char serial_number[MAX_STRING_LENGTH];
	char mfg_date[MAX_STRING_LENGTH];

	/* Supported feature flags based on SMC key presence */
	bool has_chwa; /* Charge limit (Modern firmware) */
	bool has_chls; /* Charge limit (Older firmware) */
	bool has_ch0i; /* Force discharge (Older firmware) */
	bool has_ch0c; /* Inhibit charge (Older firmware) */
	bool has_chte; /* Inhibit charge (Modern firmware) */
	bool has_ch0j; /* Inflow off: force discharge where CH0I is absent */
	bool has_chie; /* External inflow enable/disable key (0x08 cuts inflow) */
	/*
	 * Where neither CHTE nor CH0C exists, inhibit-charge holds the charge
	 * at the current level with CHLS_HOLD; the user's own CHLS limit is
	 * kept here meanwhile and restored when the hold ends. It is kept in
	 * RAM only: the SMC has no spare key for it. If the driver binds while
	 * a hold from an earlier boot or binding is still set, the earlier
	 * limit is unknown, so the end threshold reads 100 and ending the hold
	 * leaves no limit. Userspace that sets both should set the limit again.
	 */
	u8 chls_user_limit;
	/* Battery critical key (BCF0) is 1 byte (Modern firmware) */
	bool fw_ge_27;
	/*
	 * Remaining charge key (B0RM) is in native byte order rather than the
	 * gas gauge's big-endian pass-through. This comes with the 1-byte BCF0
	 * firmware, but J700 firmware has a native B0RM and a 4-byte BCF0.
	 */
	bool b0rm_native;
	/* B0AC is a signed 16-bit current: a negative one while charging is net discharge */
	bool status_from_current;

	u8 num_cells;
	int nominal_voltage_mv;

	struct notifier_block nb;
	struct work_struct critical_work;
	struct delayed_work critical_retry;
	bool emergency_shutdown_triggered;
	bool orderly_shutdown_triggered;

	struct delayed_work dbg_log_work;
#ifdef CONFIG_HIBERNATION
	struct {
		bool chls_valid;
		u16 chls;
		bool chwa_valid;
		bool chwa;
	} hib_saved;
#endif
};

static int macsmc_log_power_set(const char *val, const struct kernel_param *kp);
static int macsmc_log_power_get(char *buf, const struct kernel_param *kp);

static const struct kernel_param_ops macsmc_log_power_ops = {
	.set = macsmc_log_power_set,
	.get = macsmc_log_power_get,
};

static DEFINE_MUTEX(macsmc_power_dbg_lock);
static bool log_power;
module_param_cb(log_power, &macsmc_log_power_ops, &log_power, 0644);
MODULE_PARM_DESC(log_power, "Periodically log power consumption for debugging");

#define POWER_LOG_INTERVAL (HZ)

static struct macsmc_power *g_power;

#define FLT_EXP_BIAS	127
#define FLT_EXP_MASK	GENMASK(30, 23)
#define FLT_MANT_BIAS	23
#define FLT_MANT_MASK	GENMASK(22, 0)
#define FLT_SIGN_MASK	BIT(31)
/*
 * Many sensors report their data as IEEE-754 floats. No other SMC function uses
 * them.
 */
static int apple_smc_read_f32_scaled(struct apple_smc *smc, smc_key key,
				     int *p, int scale)
{
	u32 fval;
	u64 val;
	int ret, exp;

	BUILD_BUG_ON(scale <= 0);

	ret = apple_smc_read_u32(smc, key, &fval);
	if (ret < 0)
		return ret;

	exp = FIELD_GET(FLT_EXP_MASK, fval);
	if (exp == 0xff)
		return -ENODATA;

	val = fval & FLT_MANT_MASK;
	if (exp)
		val |= BIT(23);
	else
		exp = 1;
	exp -= FLT_EXP_BIAS + FLT_MANT_BIAS;
	val *= scale;

	if (exp > 63)
		val = U64_MAX;
	else if (exp < -63)
		val = 0;
	else if (exp < 0)
		val >>= -exp;
	else if (exp != 0 && (val & ~((1ULL << (64 - exp)) - 1))) /* overflow */
		val = U64_MAX;
	else
		val <<= exp;

	if (fval & FLT_SIGN_MASK) {
		if (val >= (u64)INT_MAX + 1)
			*p = INT_MIN;
		else
			*p = -(int)val;
	} else {
		if (val > INT_MAX)
			*p = INT_MAX;
		else
			*p = (int)val;
	}

	return 0;
}

static void macsmc_dbg_value(struct seq_buf *log, const char *name, bool valid,
			     int value, const char *unit)
{
	if (seq_buf_used(log))
		seq_buf_putc(log, ' ');
	if (valid)
		seq_buf_printf(log, "%s %d%s", name, value, unit);
	else
		seq_buf_printf(log, "%s NA", name);
}

static void macsmc_dbg_format(struct macsmc_power *power, struct seq_buf *log)
{
	static const struct {
		smc_key key;
		const char *name;
	} rails[] = {
		{ SMC_KEY(PDTR), "In" },
		{ SMC_KEY(PSTR), "Sys" },
		{ SMC_KEY(PMVR), "3V8" },
		{ SMC_KEY(PHPC), "PHPC" },
		{ SMC_KEY(PSVR), "CLVR" },
		{ SMC_KEY(PPMC), "MPMU" },
		{ SMC_KEY(PPSC), "SPMU" },
	};
	int ret, mw = 0;
	u16 minutes = 0;
	u8 charge = 0;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(rails); i++) {
		ret = apple_smc_read_f32_scaled(power->smc, rails[i].key, &mw, 1000);
		macsmc_dbg_value(log, rails[i].name, !ret, mw, "mW");
	}

	ret = apple_smc_read_s32(power->smc, SMC_KEY(B0AP), &mw);
	macsmc_dbg_value(log, "Batt", !ret, mw, "mW");
	ret = apple_smc_read_u8(power->smc, SMC_KEY(BUIC), &charge);
	macsmc_dbg_value(log, "Charge", !ret, charge, "%");
	ret = apple_smc_read_u16(power->smc, SMC_KEY(B0TE), &minutes);
	macsmc_dbg_value(log, "Tempty", !ret && minutes != U16_MAX, minutes, "m");
	ret = apple_smc_read_u16(power->smc, SMC_KEY(B0TF), &minutes);
	macsmc_dbg_value(log, "Tfull", !ret && minutes != U16_MAX, minutes, "m");
}

static void macsmc_do_dbg(struct macsmc_power *power)
{
	DECLARE_SEQ_BUF(log, 256);

	macsmc_dbg_format(power, &log);
	dev_info(power->dev, "%s\n", seq_buf_str(&log));
}

/*
 * The status to report where the SMC flags say the battery is charging. A
 * charge-capable adapter can be online while the system draws more than it
 * supplies (a low-power USB-C source, or a heavy load on a small adapter),
 * and the battery then drains: B0AC, the battery current, is negative.
 * CHCE and CHCC describe the adapter, not the battery, so the battery
 * current decides.
 */
static int macsmc_battery_charging_status(struct macsmc_power *power)
{
	s16 current_ma;

	if (power->status_from_current &&
	    !apple_smc_read_s16(power->smc, SMC_KEY(B0AC), &current_ma) &&
	    current_ma < 0)
		return POWER_SUPPLY_STATUS_DISCHARGING;

	return POWER_SUPPLY_STATUS_CHARGING;
}

static int macsmc_battery_get_status(struct macsmc_power *power)
{
	u64 nocharge_flags;
	u32 nopower_flags;
	u16 ac_current;
	int charge_limit = 0;
	bool limited = false;
	bool flag;
	int ret;

	/*
	 * B0AV (Voltage) is fundamental. If we can't read it, we assume the
	 * battery is gone. CHCE (Hardware charger present) / CHCC (Hardware
	 * charger capable) are fundamental status flags.
	 * BSFC (System full charge) / CHSC (System charging) are fundamental
	 * status flags.
	 */

	/* Check if power input is inhibited (e.g. BMS balancing cycle) */
	ret = apple_smc_read_u32(power->smc, SMC_KEY(CH0R), &nopower_flags);
	if (!ret && (nopower_flags & CH0R_LOWER_FLAGS & ~CH0R_BMS_BUSY))
		return POWER_SUPPLY_STATUS_DISCHARGING;

	/* Check if charger is present */
	ret = apple_smc_read_flag(power->smc, SMC_KEY(CHCE), &flag);
	if (ret < 0)
		return ret;
	if (!flag)
		return POWER_SUPPLY_STATUS_DISCHARGING;

	/* Check if AC is charge capable */
	ret = apple_smc_read_flag(power->smc, SMC_KEY(CHCC), &flag);
	if (ret < 0)
		return ret;
	if (!flag)
		return POWER_SUPPLY_STATUS_DISCHARGING;

	/* Check if AC input limit is too low */
	ret = apple_smc_read_u16(power->smc, SMC_KEY(AC-i), &ac_current);
	if (!ret && ac_current < 100)
		return POWER_SUPPLY_STATUS_DISCHARGING;

	/* Check if battery is full */
	ret = apple_smc_read_flag(power->smc, SMC_KEY(BSFC), &flag);
	if (ret < 0)
		return ret;
	if (flag)
		return POWER_SUPPLY_STATUS_FULL;

	/* Check for user-defined charge limits */
	if (power->has_chls) {
		u16 vu16;

		scoped_guard(mutex, &power->charge_lock)
			ret = apple_smc_read_u16(power->smc, SMC_KEY(CHLS), &vu16);
		if (ret == 0 && (vu16 & 0xff) >= CHLS_MIN_END_THRESHOLD)
			charge_limit = (vu16 & 0xff) - CHWA_CHLS_FIXED_START_OFFSET;
	} else if (power->has_chwa) {
		scoped_guard(mutex, &power->charge_lock)
			ret = apple_smc_read_flag(power->smc, SMC_KEY(CHWA), &flag);
		if (ret == 0 && flag)
			charge_limit = CHWA_FIXED_END_THRESHOLD - CHWA_CHLS_FIXED_START_OFFSET;
	}

	if (charge_limit > 0) {
		u8 buic = 0;

		if (apple_smc_read_u8(power->smc, SMC_KEY(BUIC), &buic) >= 0 &&
		    buic >= charge_limit)
			limited = true;
	}

	/* Check charging inhibitors */
	ret = apple_smc_read_u64(power->smc, SMC_KEY(CHNC), &nocharge_flags);
	if (!ret) {
		if (nocharge_flags & CHNC_BATTERY_FULL)
			return POWER_SUPPLY_STATUS_FULL;
		/* BMS busy shows up as inhibit, but we treat it as charging */
		else if (nocharge_flags == CHNC_BMS_BUSY && !limited)
			return macsmc_battery_charging_status(power);
		else if (nocharge_flags)
			return POWER_SUPPLY_STATUS_NOT_CHARGING;
		else
			return macsmc_battery_charging_status(power);
	}

	/* Fallback: System charging flag */
	ret = apple_smc_read_flag(power->smc, SMC_KEY(CHSC), &flag);
	if (ret < 0)
		return ret;
	if (!flag)
		return POWER_SUPPLY_STATUS_NOT_CHARGING;

	return macsmc_battery_charging_status(power);
}

static int macsmc_power_read_chte(struct macsmc_power *power, u8 *buf)
{
	if (IS_ENABLED(CONFIG_MACSMC_POWER_KUNIT_TEST))
		KUNIT_STATIC_STUB_REDIRECT(macsmc_power_read_chte, power, buf);

	return apple_smc_read(power->smc, SMC_KEY(CHTE), buf, 4);
}

/*
 * Whether a CHLS value holds a charge limit, as the threshold getter reads
 * it. Force discharge is only ever written together with a limit: without
 * one there is nothing to discharge to.
 */
static bool macsmc_chls_has_limit(u16 chls)
{
	u8 limit = chls & 0xff;

	return limit >= CHLS_MIN_END_THRESHOLD && limit < 100;
}

/* CHLS_HOLD is this driver's inhibit-charge only where no other key does it */
static bool macsmc_chls_holds(const struct macsmc_power *power, u16 chls)
{
	return !power->has_chte && !power->has_ch0c && (chls & CHLS_HOLD);
}

static unsigned int macsmc_battery_charge_behaviours(struct macsmc_power *power)
{
	unsigned int behaviours = 0;

	if (power->has_ch0i || power->has_ch0j || power->has_chie)
		behaviours |= BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE);
	if (power->has_chte || power->has_ch0c || power->has_chls)
		behaviours |= BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE);
	if (power->has_chls)
		behaviours |= BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO_DISCHARGE);

	/* Every supported override can be released by selecting auto. */
	if (behaviours)
		behaviours |= BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO);

	return behaviours;
}

static int macsmc_battery_get_charge_behaviour(struct macsmc_power *power)
{
	int ret;
	u8 val8;
	u8 chte_buf[4];
	u16 vu16;

	guard(mutex)(&power->charge_lock);

	if (power->has_chie) {
		ret = apple_smc_read_u8(power->smc, SMC_KEY(CHIE), &val8);
		if (ret)
			return ret;
		if (val8 & CHIE_INFLOW_OFF)
			return POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE;
	}

	if (power->has_ch0i) {
		ret = apple_smc_read_u8(power->smc, SMC_KEY(CH0I), &val8);
		if (ret)
			return ret;
		if (val8 & CH0R_NOAC_CH0I)
			return POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE;
	} else if (power->has_ch0j) {
		u32 nopower_flags;

		/* CH0J is a command key: its state is reported in CH0R */
		ret = apple_smc_read_u32(power->smc, SMC_KEY(CH0R), &nopower_flags);
		if (ret)
			return ret;
		if (nopower_flags & CH0R_NOAC_CH0J)
			return POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE;
	}

	if (power->has_chte) {
		ret = macsmc_power_read_chte(power, chte_buf);
		if (ret < 0)
			return ret;
		if (ret != sizeof(chte_buf)) {
			memset(chte_buf, 0, sizeof(chte_buf));
			return -EIO;
		}

		if (chte_buf[0] == 0x01)
			return POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE;
	} else if (power->has_ch0c) {
		ret = apple_smc_read_u8(power->smc, SMC_KEY(CH0C), &val8);
		if (ret)
			return ret;
		if (val8 & CH0X_CH0C)
			return POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE;
	}

	if (power->has_chls) {
		ret = apple_smc_read_u16(power->smc, SMC_KEY(CHLS), &vu16);
		if (ret)
			return ret;
		if (macsmc_chls_holds(power, vu16))
			return POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE;
		/* The bit without a limit discharges to nothing: report auto */
		if ((vu16 & CHLS_FORCE_DISCHARGE) && macsmc_chls_has_limit(vu16))
			return POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO_DISCHARGE;
	}

	return POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO;
}

/*
 * Let external power in again: clear every key that can cut it. Try them all,
 * so that a fault on one does not leave another set, and report the first error.
 */
static int macsmc_battery_inflow_on(struct macsmc_power *power)
{
	int ret, err = 0;

	lockdep_assert_held(&power->charge_lock);

	if (power->has_chie) {
		ret = apple_smc_write_u8(power->smc, SMC_KEY(CHIE), 0);
		if (ret < 0)
			err = ret;
	}
	if (power->has_ch0i) {
		ret = apple_smc_write_u8(power->smc, SMC_KEY(CH0I), 0);
		if (ret < 0 && !err)
			err = ret;
	} else if (power->has_ch0j) {
		ret = apple_smc_write_u8(power->smc, SMC_KEY(CH0J), 0);
		if (ret < 0 && !err)
			err = ret;
	}
	return err;
}

static bool macsmc_chie_key_usable(const struct apple_smc_key_info *info)
{
	return info->size == sizeof(u8) &&
	       (info->flags & (APPLE_SMC_READABLE | APPLE_SMC_WRITABLE)) ==
	       (APPLE_SMC_READABLE | APPLE_SMC_WRITABLE);
}

static bool macsmc_b0nc_key_usable(const struct apple_smc_key_info *info)
{
	return info->type_code == __SMC_KEY('u', 'i', '1', '6') &&
	       info->size == sizeof(u16) &&
	       (info->flags & APPLE_SMC_READABLE);
}

/*
 * Stop charging where the SMC has no plain inhibit key: hold the charge at
 * its current level (CHLS limit = the reported charge, CHLS_HOLD set, no
 * drain). The user's own limit is kept and restored when the hold ends.
 */
static int macsmc_battery_hold_charge(struct macsmc_power *power)
{
	u16 chls;
	u8 level;
	int ret;

	lockdep_assert_held(&power->charge_lock);

	ret = apple_smc_read_u16(power->smc, SMC_KEY(CHLS), &chls);
	if (ret)
		return ret;
	ret = apple_smc_read_u8(power->smc, SMC_KEY(BUIC), &level);
	if (ret)
		return ret;
	ret = macsmc_battery_inflow_on(power);
	if (ret < 0)
		return ret;
	if (!(chls & CHLS_HOLD))
		power->chls_user_limit = chls & CHLS_LIMIT_MASK;
	level = clamp_t(u8, level, CHLS_MIN_END_THRESHOLD, CHLS_MAX_HOLD_LIMIT);
	return apple_smc_write_u16(power->smc, SMC_KEY(CHLS), CHLS_HOLD | level);
}

static int macsmc_battery_set_charge_behaviour(struct macsmc_power *power, int val)
{
	u16 vu16 = 0;
	int ret;

	lockdep_assert_held(&power->charge_lock);

	switch (val) {
	case POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO_DISCHARGE:
		if (!power->has_chls)
			return -EOPNOTSUPP;
		fallthrough;
	case POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO:
		/*
		 * Read the shared limit before changing any inhibitor, so that a
		 * refusal leaves every setting as it was.
		 */
		if (power->has_chls) {
			ret = apple_smc_read_u16(power->smc, SMC_KEY(CHLS), &vu16);
			if (ret)
				return ret;
			/* Ending a hold gives the user's own limit back */
			if (macsmc_chls_holds(power, vu16))
				vu16 = (vu16 & ~(CHLS_HOLD | CHLS_LIMIT_MASK)) |
				       power->chls_user_limit;
			if (val == POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO_DISCHARGE &&
			    !macsmc_chls_has_limit(vu16))
				return -EINVAL;
		}

		/*
		 * Reset all inhibitors to a known-good 'auto' state. A write
		 * reply carries the SMC's response size, which may echo the
		 * request length: only a negative value is a failure.
		 */
		ret = macsmc_battery_inflow_on(power);
		if (ret < 0)
			return ret;

		if (power->has_chte) {
			ret = apple_smc_write_u32(power->smc, SMC_KEY(CHTE), 0);
			if (ret < 0)
				return ret;
		} else if (power->has_ch0c) {
			ret = apple_smc_write_u8(power->smc, SMC_KEY(CH0C), 0);
			if (ret < 0)
				return ret;
		}

		/* Set or clear force-discharge to the CHLS charge limit */
		if (power->has_chls) {
			if (val == POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO_DISCHARGE)
				vu16 |= CHLS_FORCE_DISCHARGE;
			else
				vu16 &= ~CHLS_FORCE_DISCHARGE;
			return apple_smc_write_u16(power->smc, SMC_KEY(CHLS), vu16);
		}
		return 0;

	case POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE:
		if (power->has_chte || power->has_ch0c) {
			ret = macsmc_battery_inflow_on(power);
			if (ret < 0)
				return ret;
		}
		if (power->has_chte)
			return apple_smc_write_u32(power->smc, SMC_KEY(CHTE), 1);
		else if (power->has_ch0c)
			return apple_smc_write_u8(power->smc, SMC_KEY(CH0C), 1);
		else if (power->has_chls)
			return macsmc_battery_hold_charge(power);
		else
			return -EOPNOTSUPP;

	case POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE:
		if (power->has_chie) {
			if (power->has_ch0i) {
				ret = apple_smc_write_u8(power->smc, SMC_KEY(CH0I), 0);
				if (ret < 0)
					return ret;
			} else if (power->has_ch0j) {
				ret = apple_smc_write_u8(power->smc, SMC_KEY(CH0J), 0);
				if (ret < 0)
					return ret;
			}
			return apple_smc_write_u8(power->smc, SMC_KEY(CHIE),
						  CHIE_INFLOW_OFF);
		}
		if (power->has_ch0i)
			return apple_smc_write_u8(power->smc, SMC_KEY(CH0I), 1);
		if (power->has_ch0j)
			return apple_smc_write_u8(power->smc, SMC_KEY(CH0J),
						  CH0J_INFLOW_OFF);
		return -EOPNOTSUPP;

	default:
		return -EINVAL;
	}
}

static int macsmc_battery_get_date(const char *s, int *out)
{
	if (!isdigit(s[0]) || !isdigit(s[1]))
		return -ENODATA;

	*out = (s[0] - '0') * 10 + s[1] - '0';
	return 0;
}

static int macsmc_battery_read_bcf0(struct macsmc_power *power, u32 *val)
{
	u8 tval = 0;
	int ret;

	if (power->fw_ge_27) {
		ret = apple_smc_read_u8(power->smc, SMC_KEY(BCF0), &tval);
		*val = tval;
		return ret;
	}

	return apple_smc_read_u32(power->smc, SMC_KEY(BCF0), val);
}

static int macsmc_battery_get_capacity_level(struct macsmc_power *power)
{
	bool flag;
	u32 val;
	int ret;

	/* Check for emergency shutdown condition */
	if (macsmc_battery_read_bcf0(power, &val) >= 0 && val)
		return POWER_SUPPLY_CAPACITY_LEVEL_CRITICAL;

	/* Check AC status for whether we could boot in this state */
	if (apple_smc_read_u32(power->smc, SMC_KEY(ACSt), &val) >= 0) {
		if (!(val & ACSt_CAN_BOOT_IBOOT))
			return POWER_SUPPLY_CAPACITY_LEVEL_CRITICAL;

		if (!(val & ACSt_CAN_BOOT_AP))
			return POWER_SUPPLY_CAPACITY_LEVEL_LOW;
	}

	/* BSFC = Battery System Full Charge */
	ret = apple_smc_read_flag(power->smc, SMC_KEY(BSFC), &flag);
	if (ret < 0)
		return POWER_SUPPLY_CAPACITY_LEVEL_UNKNOWN;

	if (flag)
		return POWER_SUPPLY_CAPACITY_LEVEL_FULL;
	else
		return POWER_SUPPLY_CAPACITY_LEVEL_NORMAL;
}

static void macsmc_battery_init_cells(struct macsmc_power *power)
{
	u8 cells;

	if (apple_smc_read_u8(power->smc, SMC_KEY(BNCB), &cells) || !cells)
		return;

	power->num_cells = cells;
	power->nominal_voltage_mv = MACSMC_NOMINAL_CELL_VOLTAGE_MV * cells;
}

static u16 macsmc_b0rm_to_mah(struct macsmc_power *power, u16 b0rm)
{
	return power->b0rm_native ? b0rm : swab16(b0rm);
}

/*
 * BAAC is an accumulated battery current counter in mA*s (millicoulombs),
 * while POWER_SUPPLY_PROP_CHARGE_COUNTER is in uAh (1 mA*s = 5/18 uAh).
 */
static int macsmc_baac_to_uah(s64 baac)
{
	s32 rem;
	s64 q = div_s64_rem(baac, 18, &rem);
	s64 uah = q * 5 + (rem * 5) / 18;

	return clamp_t(s64, uah, INT_MIN, INT_MAX);
}

static int macsmc_battery_read_charge_counter(struct macsmc_power *power,
					      int *uah)
{
	s64 vs64;
	int ret;

	ret = apple_smc_read_s64(power->smc, SMC_KEY(BAAC), &vs64);
	if (ret < 0)
		return ret;

	*uah = macsmc_baac_to_uah(vs64);
	return 0;
}

/* Scale the SMC reading before narrowing to the power supply ABI. */
static int macsmc_power_scale(s64 value, int scale)
{
	return clamp_t(s64, value * scale, INT_MIN, INT_MAX);
}

static int macsmc_battery_get_property(struct power_supply *psy,
				       enum power_supply_property psp,
				       union power_supply_propval *val)
{
	struct macsmc_power *power = power_supply_get_drvdata(psy);
	int ret = 0;
	u8 vu8;
	u16 vu16;
	s16 vs16;
	s32 vs32;
	bool flag;

	if (!power->num_cells &&
	    (psp == POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN ||
	     psp == POWER_SUPPLY_PROP_ENERGY_FULL_DESIGN ||
	     psp == POWER_SUPPLY_PROP_ENERGY_FULL ||
	     psp == POWER_SUPPLY_PROP_ENERGY_NOW))
		return -ENODATA;

	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		ret = macsmc_battery_get_status(power);
		if (ret < 0)
			break;
		val->intval = ret;
		ret = 0;
		break;
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = 1;
		break;
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		ret = macsmc_battery_get_charge_behaviour(power);
		if (ret < 0)
			break;
		val->intval = ret;
		ret = 0;
		break;
	case POWER_SUPPLY_PROP_TIME_TO_EMPTY_NOW:
		ret = apple_smc_read_u16(power->smc, SMC_KEY(B0TE), &vu16);
		if (ret < 0)
			break;
		if (vu16 == U16_MAX)
			return -ENODATA;
		val->intval = vu16 * 60;
		break;
	case POWER_SUPPLY_PROP_TIME_TO_FULL_NOW:
		ret = apple_smc_read_u16(power->smc, SMC_KEY(B0TF), &vu16);
		if (ret < 0)
			break;
		if (vu16 == U16_MAX)
			return -ENODATA;
		val->intval = vu16 * 60;
		break;
	case POWER_SUPPLY_PROP_CAPACITY:
		ret = apple_smc_read_u8(power->smc, SMC_KEY(BUIC), &vu8);
		if (ret < 0)
			break;
		val->intval = vu8;
		break;
	case POWER_SUPPLY_PROP_CAPACITY_LEVEL:
		ret = macsmc_battery_get_capacity_level(power);
		if (ret < 0)
			break;
		val->intval = ret;
		ret = 0;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		ret = apple_smc_read_u16(power->smc, SMC_KEY(B0AV), &vu16);
		if (ret < 0)
			break;
		val->intval = vu16 * 1000;
		break;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		ret = apple_smc_read_s16(power->smc, SMC_KEY(B0AC), &vs16);
		if (ret < 0)
			break;
		val->intval = vs16 * 1000;
		break;
	case POWER_SUPPLY_PROP_POWER_NOW:
		ret = apple_smc_read_s32(power->smc, SMC_KEY(B0AP), &vs32);
		if (ret < 0)
			break;
		val->intval = macsmc_power_scale(vs32, 1000);
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_MIN_DESIGN:
		ret = apple_smc_read_u16(power->smc, SMC_KEY(BITV), &vu16);
		if (ret < 0)
			break;
		val->intval = vu16 * 1000;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN:
		/* Calculate total max design voltage from per-cell maximum voltage */
		ret = apple_smc_read_u16(power->smc, SMC_KEY(BVVN), &vu16);
		if (ret < 0)
			break;
		val->intval = macsmc_power_scale(vu16, 1000 * power->num_cells);
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_MIN:
		/* Lifetime min */
		ret = apple_smc_read_s16(power->smc, SMC_KEY(BLPM), &vs16);
		if (ret < 0)
			break;
		val->intval = vs16 * 1000;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_MAX:
		/* Lifetime max */
		ret = apple_smc_read_s16(power->smc, SMC_KEY(BLPX), &vs16);
		if (ret < 0)
			break;
		val->intval = vs16 * 1000;
		break;
	case POWER_SUPPLY_PROP_CHARGE_TERM_CURRENT:
		ret = apple_smc_read_u16(power->smc, SMC_KEY(B0RC), &vu16);
		if (ret < 0)
			break;
		val->intval = vu16 * 1000;
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX:
		ret = apple_smc_read_u16(power->smc, SMC_KEY(B0RI), &vu16);
		if (ret < 0)
			break;
		val->intval = vu16 * 1000;
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		ret = apple_smc_read_u16(power->smc, SMC_KEY(B0RV), &vu16);
		if (ret < 0)
			break;
		val->intval = vu16 * 1000;
		break;
	case POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN:
		ret = apple_smc_read_u16(power->smc, SMC_KEY(B0DC), &vu16);
		if (ret < 0)
			break;
		val->intval = vu16 * 1000;
		break;
	case POWER_SUPPLY_PROP_CHARGE_FULL:
		ret = apple_smc_read_u16(power->smc, SMC_KEY(B0FC), &vu16);
		if (ret < 0)
			break;
		val->intval = vu16 * 1000;
		break;
	case POWER_SUPPLY_PROP_CHARGE_NOW:
		ret = apple_smc_read_u16(power->smc, SMC_KEY(B0RM), &vu16);
		if (ret < 0)
			break;
		val->intval = macsmc_b0rm_to_mah(power, vu16) * 1000;
		break;
	case POWER_SUPPLY_PROP_ENERGY_FULL_DESIGN:
		ret = apple_smc_read_u16(power->smc, SMC_KEY(B0DC), &vu16);
		if (ret < 0)
			break;
		val->intval = macsmc_power_scale(vu16, power->nominal_voltage_mv);
		break;
	case POWER_SUPPLY_PROP_ENERGY_FULL:
		ret = apple_smc_read_u16(power->smc, SMC_KEY(B0FC), &vu16);
		if (ret < 0)
			break;
		val->intval = macsmc_power_scale(vu16, power->nominal_voltage_mv);
		break;
	case POWER_SUPPLY_PROP_ENERGY_NOW:
		ret = apple_smc_read_u16(power->smc, SMC_KEY(B0RM), &vu16);
		if (ret < 0)
			break;
		vu16 = macsmc_b0rm_to_mah(power, vu16);
		val->intval = macsmc_power_scale(vu16, power->nominal_voltage_mv);
		break;
	case POWER_SUPPLY_PROP_TEMP:
		ret = apple_smc_read_u16(power->smc, SMC_KEY(B0AT), &vu16);
		if (ret < 0)
			break;
		val->intval = vu16 - 2732; /* Kelvin x10 to Celsius x10 */
		break;
	case POWER_SUPPLY_PROP_CHARGE_COUNTER:
		ret = macsmc_battery_read_charge_counter(power, &val->intval);
		break;
	case POWER_SUPPLY_PROP_CYCLE_COUNT:
		ret = apple_smc_read_u16(power->smc, SMC_KEY(B0CT), &vu16);
		if (ret < 0)
			break;
		val->intval = vu16;
		break;
	case POWER_SUPPLY_PROP_SCOPE:
		val->intval = POWER_SUPPLY_SCOPE_SYSTEM;
		break;
	case POWER_SUPPLY_PROP_HEALTH:
		flag = false;
		ret = apple_smc_read_flag(power->smc, SMC_KEY(BBAD), &flag);
		if (ret < 0)
			break;
		val->intval = flag ? POWER_SUPPLY_HEALTH_DEAD : POWER_SUPPLY_HEALTH_GOOD;
		break;
	case POWER_SUPPLY_PROP_MODEL_NAME:
		val->strval = power->model_name;
		break;
	case POWER_SUPPLY_PROP_SERIAL_NUMBER:
		val->strval = power->serial_number;
		break;
	case POWER_SUPPLY_PROP_MANUFACTURE_YEAR:
		ret = macsmc_battery_get_date(&power->mfg_date[0], &val->intval);
		/* The SMC reports the manufacture year as an offset from 1992. */
		if (!ret)
			val->intval += 1992;
		break;
	case POWER_SUPPLY_PROP_MANUFACTURE_MONTH:
		ret = macsmc_battery_get_date(&power->mfg_date[2], &val->intval);
		break;
	case POWER_SUPPLY_PROP_MANUFACTURE_DAY:
		ret = macsmc_battery_get_date(&power->mfg_date[4], &val->intval);
		break;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD:
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
		if (power->has_chls) {
			guard(mutex)(&power->charge_lock);
			ret = apple_smc_read_u16(power->smc, SMC_KEY(CHLS), &vu16);
			if (ret < 0)
				return ret;
			val->intval = vu16 & CHLS_LIMIT_MASK;
			if (macsmc_chls_holds(power, vu16))
				val->intval = power->chls_user_limit;
			if (val->intval < CHLS_MIN_END_THRESHOLD || val->intval >= 100)
				val->intval = 100;
		} else if (power->has_chwa) {
			guard(mutex)(&power->charge_lock);
			flag = false;
			ret = apple_smc_read_flag(power->smc, SMC_KEY(CHWA), &flag);
			if (ret < 0)
				return ret;
			val->intval = flag ? CHWA_FIXED_END_THRESHOLD : 100;
		} else {
			return -EINVAL;
		}
		if (psp == POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD &&
		    ret >= 0 && val->intval < 100 && val->intval >= CHLS_MIN_END_THRESHOLD)
			val->intval -= CHWA_CHLS_FIXED_START_OFFSET;
		break;
	default:
		return -EINVAL;
	}

	return ret;
}

static int macsmc_battery_set_charge_property(struct macsmc_power *power,
					      enum power_supply_property psp,
					      const union power_supply_propval *val)
{
	lockdep_assert_held(&power->charge_lock);

	switch (psp) {
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		return macsmc_battery_set_charge_behaviour(power, val->intval);
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
		if (val->intval < 0 || val->intval > 100)
			return -EINVAL;

		if (power->has_chls) {
			u16 kval;
			int ret;

			/* Preserve the force-discharge (auto-discharge) charge_behaviour */
			ret = apple_smc_read_u16(power->smc, SMC_KEY(CHLS), &kval);
			if (ret)
				return ret;
			if (macsmc_chls_holds(power, kval)) {
				/* Applied when the hold ends */
				if (val->intval < CHLS_MIN_END_THRESHOLD)
					power->chls_user_limit = CHLS_MIN_END_THRESHOLD;
				else if (val->intval < 100)
					power->chls_user_limit = val->intval;
				else
					power->chls_user_limit = 0;
				return 0;
			}
			kval &= CHLS_FORCE_DISCHARGE;
			if (val->intval < CHLS_MIN_END_THRESHOLD)
				kval |= CHLS_MIN_END_THRESHOLD;
			else if (val->intval < 100)
				kval |= val->intval & 0xff;
			else
				kval = 0; /* No limit: auto-discharge ends with it */
			return apple_smc_write_u16(power->smc, SMC_KEY(CHLS), kval);
		} else if (power->has_chwa) {
			return apple_smc_write_flag(power->smc, SMC_KEY(CHWA),
						    val->intval <= CHWA_END_MIDPOINT);
		} else {
			return -EINVAL;
		}
	default:
		return -EINVAL;
	}
}

static int macsmc_battery_set_property(struct power_supply *psy,
				       enum power_supply_property psp,
				       const union power_supply_propval *val)
{
	struct macsmc_power *power = power_supply_get_drvdata(psy);
	int ret;

	guard(mutex)(&power->charge_lock);
	ret = macsmc_battery_set_charge_property(power, psp, val);
	/* A write's reply size is not an error, and nothing for sysfs to see */
	return ret < 0 ? ret : 0;
}

static int macsmc_battery_property_is_writeable(struct power_supply *psy,
						enum power_supply_property psp)
{
	struct macsmc_power *power = power_supply_get_drvdata(psy);

	switch (psp) {
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		return true;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
		/* The start threshold follows the end threshold on both keys. */
		return power->has_chwa || power->has_chls;
	default:
		return false;
	}
}

static const struct power_supply_desc macsmc_battery_desc_template = {
	.name			= "macsmc-battery",
	.type			= POWER_SUPPLY_TYPE_BATTERY,
	.get_property		= macsmc_battery_get_property,
	.set_property		= macsmc_battery_set_property,
	.property_is_writeable	= macsmc_battery_property_is_writeable,
};

static int macsmc_battery_read_nominal(struct macsmc_power *power, u32 *uah)
{
	u16 vu16;
	int ret;

	ret = apple_smc_read_u16(power->smc, SMC_KEY(B0NC), &vu16);
	if (ret < 0)
		return ret;

	*uah = (u32)vu16 * 1000;
	return 0;
}

static ssize_t charge_full_nominal_show(struct device *dev,
					struct device_attribute *attr,
					char *buf)
{
	struct power_supply *psy = to_power_supply(dev);
	struct macsmc_power *power = power_supply_get_drvdata(psy);
	u32 uah;
	int ret;

	ret = macsmc_battery_read_nominal(power, &uah);
	if (ret < 0)
		return ret;

	return sysfs_emit(buf, "%u\n", uah);
}
static DEVICE_ATTR_RO(charge_full_nominal);

static struct attribute *macsmc_battery_attrs[] = {
	&dev_attr_charge_full_nominal.attr,
	NULL,
};
ATTRIBUTE_GROUPS(macsmc_battery);

/*
 * PDTR is the power the system takes from the adapter (DC in) now, in watts.
 * With ACPW (what the adapter may deliver) it tells how much of the adapter is
 * in use; the battery's own power_now tells how much of that goes to charging.
 */
static int macsmc_ac_read_power_now(struct macsmc_power *power, int *uw)
{
	return apple_smc_read_f32_scaled(power->smc, SMC_KEY(PDTR), uw, 1000000);
}

static int macsmc_ac_get_property(struct power_supply *psy,
				  enum power_supply_property psp,
				  union power_supply_propval *val)
{
	struct macsmc_power *power = power_supply_get_drvdata(psy);
	int ret = 0;
	u16 vu16;
	u32 vu32;

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		ret = apple_smc_read_u32(power->smc, SMC_KEY(CHIS), &vu32);
		if (ret < 0)
			break;
		val->intval = !!vu32;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		ret = apple_smc_read_u16(power->smc, SMC_KEY(AC-n), &vu16);
		if (ret < 0)
			break;
		val->intval = vu16 * 1000;
		break;
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		ret = apple_smc_read_u16(power->smc, SMC_KEY(AC-i), &vu16);
		if (ret < 0)
			break;
		val->intval = vu16 * 1000;
		break;
	case POWER_SUPPLY_PROP_INPUT_POWER_LIMIT:
		ret = apple_smc_read_u32(power->smc, SMC_KEY(ACPW), &vu32);
		if (ret < 0)
			break;
		val->intval = macsmc_power_scale(vu32, 1000);
		break;
	case POWER_SUPPLY_PROP_POWER_NOW:
		ret = macsmc_ac_read_power_now(power, &val->intval);
		break;
	default:
		return -EINVAL;
	}

	return ret;
}

static const struct power_supply_desc macsmc_ac_desc_template = {
	.name			= "macsmc-ac",
	.type			= POWER_SUPPLY_TYPE_MAINS,
	.get_property		= macsmc_ac_get_property,
};

static int macsmc_log_power_get(char *buf, const struct kernel_param *kp)
{
	guard(mutex)(&macsmc_power_dbg_lock);
	return param_get_bool(buf, kp);
}

static int macsmc_log_power_set(const char *val, const struct kernel_param *kp)
{
	bool enabled;
	int ret;

	ret = kstrtobool(val, &enabled);
	if (ret < 0)
		return ret;

	guard(mutex)(&macsmc_power_dbg_lock);
	WRITE_ONCE(log_power, enabled);
	if (g_power) {
		if (enabled)
			schedule_delayed_work(&g_power->dbg_log_work, 0);
		else
			cancel_delayed_work(&g_power->dbg_log_work);
	}

	return 0;
}

static void macsmc_dbg_work(struct work_struct *wrk)
{
	struct macsmc_power *power = container_of(to_delayed_work(wrk),
						  struct macsmc_power, dbg_log_work);

	if (!READ_ONCE(log_power))
		return;

	macsmc_do_dbg(power);

	guard(mutex)(&macsmc_power_dbg_lock);
	if (READ_ONCE(log_power) && g_power == power)
		schedule_delayed_work(&power->dbg_log_work, POWER_LOG_INTERVAL);
}

/*
 * From the freezer to the thaw no helper can run: orderly_poweroff() would fail
 * to start /sbin/poweroff and cut the power at once. The event ended the sleep,
 * so user space is back shortly. Go on without it if it is not.
 */
#define MACSMC_USERSPACE_WAIT	(10 * HZ)

static bool macsmc_power_wait_userspace(void)
{
	if (usermodehelper_read_lock_wait(MACSMC_USERSPACE_WAIT) <= 0)
		return false;
	usermodehelper_read_unlock();
	return true;
}

static void macsmc_power_orderly_poweroff(void)
{
	KUNIT_STATIC_STUB_REDIRECT(macsmc_power_orderly_poweroff);
	orderly_poweroff(true);
}

/*
 * The kernel learns only that /sbin/poweroff started, not that the shutdown
 * was accepted, and logind can refuse one while its suspend job is still
 * finishing after a wake: when the critical work asks. So look again every
 * 10 s while the empty flag stays set, and ask again only when the charge
 * still reads at most 5% and no charger reads attached: when the flag clears
 * during charging isn't known, and a Mac charged meanwhile, awake or asleep,
 * must not be shut down by a flag still set. This start isn't forced: if it
 * fails, as while a sleep starts or ends, nothing happens until the next look.
 */
#define MACSMC_POWEROFF_RETRY		(10 * HZ)
#define MACSMC_POWEROFF_MAX_CHARGE	5

static void macsmc_power_ask_again(void)
{
	static char *argv[] = { "/sbin/poweroff", NULL };
	static char *envp[] = { "HOME=/", "PATH=/sbin:/bin:/usr/sbin:/usr/bin", NULL };

	KUNIT_STATIC_STUB_REDIRECT(macsmc_power_ask_again);
	call_usermodehelper(argv[0], argv, envp, UMH_WAIT_EXEC);
}

static void macsmc_power_critical_retry(struct work_struct *wrk)
{
	struct macsmc_power *power = container_of(to_delayed_work(wrk), struct macsmc_power,
						  critical_retry);
	u32 bcf0, chis;
	u8 charge;
	int ret;

	/* Shutting down, or the low-voltage path is cutting the power. */
	if (system_state > SYSTEM_RUNNING || READ_ONCE(power->emergency_shutdown_triggered))
		return;
	ret = macsmc_battery_read_bcf0(power, &bcf0);
	if (!ret && !bcf0) {
		/* Charged again: a later empty battery asks afresh. */
		WRITE_ONCE(power->orderly_shutdown_triggered, false);
		return;
	}
	/* Each read must succeed: a failed one means no request this time. */
	if (!ret && !apple_smc_read_u8(power->smc, SMC_KEY(BUIC), &charge) &&
	    charge <= MACSMC_POWEROFF_MAX_CHARGE &&
	    !apple_smc_read_u32(power->smc, SMC_KEY(CHIS), &chis) && !chis) {
		dev_crit(power->dev, "Battery empty at %u%%: still running, asking for the shutdown again\n",
			 charge);
		macsmc_power_ask_again();
	}
	mod_delayed_work(system_freezable_wq, &power->critical_retry, MACSMC_POWEROFF_RETRY);
}

static void macsmc_power_critical_work(struct work_struct *wrk)
{
	struct macsmc_power *power = container_of(wrk, struct macsmc_power, critical_work);
	bool userspace = true;
	u16 bitv, b0av;
	u32 bcf0;

	if (!power->batt)
		return;

	/* Not when shutting down: helpers are off for good then. */
	if (system_state <= SYSTEM_RUNNING || system_state == SYSTEM_SUSPEND)
		userspace = macsmc_power_wait_userspace();

	/*
	 * Avoid duplicate atempts at emergency shutdown
	 */
	if (power->emergency_shutdown_triggered || system_state > SYSTEM_RUNNING)
		return;

	/*
	 * EMERGENCY: Check voltage vs design minimum.
	 * If we are below BITV, the battery is physically exhausted.
	 * We must shut down NOW to protect the filesystem.
	 */
	if (apple_smc_read_u16(power->smc, SMC_KEY(BITV), &bitv) >= 0 &&
	    apple_smc_read_u16(power->smc, SMC_KEY(B0AV), &b0av) >= 0 &&
	    b0av < bitv) {
		WRITE_ONCE(power->emergency_shutdown_triggered, true);
		dev_emerg(power->dev,
			  "Battery voltage (%d mV) below design minimum (%d mV)! Emergency shutdown.\n",
			  b0av, bitv);

		/*
		 * Shutdown is now imminent. Kick userspace again and give it some
		 * brief time to (hopefully) flush what's needed, before forcing.
		 */
		hw_protection_trigger("Battery voltage below design minimum", 1500);
	}

	/*
	 * Avoid duplicate attempts at orderly shutdown.
	 * Voltage check is above this as we may want to
	 * "upgrade" an orderly shutdown to a critical power
	 * off if voltage drops.
	 */
	if (power->orderly_shutdown_triggered || system_state > SYSTEM_RUNNING)
		return;

	/*
	 * Check if SMC flagged the battery as empty.
	 * We trigger a graceful shutdown to let the OS save data.
	 */
	if (macsmc_battery_read_bcf0(power, &bcf0) == 0 && bcf0 != 0) {
		power->orderly_shutdown_triggered = true;
		/*
		 * Still frozen after the wait, as in a long hibernation or a slow
		 * sleep, a forced request would cut the power at once: leave it
		 * to the retry after the thaw. A hibernation that completes powers
		 * the Mac off by itself.
		 */
		if (userspace) {
			dev_crit(power->dev, "Battery critical (empty flag set). Triggering orderly shutdown.\n");
			macsmc_power_orderly_poweroff();
		} else {
			dev_crit(power->dev, "Battery critical (empty flag set), user space still frozen: asking after the thaw.\n");
		}
		mod_delayed_work(system_freezable_wq, &power->critical_retry,
				 MACSMC_POWEROFF_RETRY);
	}
}

static int macsmc_power_event(struct notifier_block *nb, unsigned long event, void *data)
{
	struct macsmc_power *power = container_of(nb, struct macsmc_power, nb);

	/*
	 * SMC Event IDs are correlated to physical events (e.g. charger
	 * connect/disconnect) but the exact meaning of each ID is predicted.
	 * 0x71... indicates power/battery events.
	 */
	if ((event & 0xffffff00) == 0x71010100 || /* Charger status change */
	    (event & 0xffff0000) == 0x71060000 || /* Port charge state change */
	    (event & 0xffff0000) == 0x71130000) { /* Connector insert/remove event */
		if (power->batt)
			power_supply_changed(power->batt);
		if (power->ac)
			power_supply_changed(power->ac);
		return NOTIFY_OK;
	} else if (event == 0x71020000) {
		/* Critical battery warning. It ends a sleep, to shut down properly. */
		if (power->batt) {
			pm_system_wakeup();
			schedule_work(&power->critical_work);
		}
		return NOTIFY_OK;
	} else if ((event & 0xffff0000) == 0x72010000) {
		/* Button event handled by macsmc-hid, but let's do a debug print */
		if (READ_ONCE(log_power))
			macsmc_do_dbg(power);
		return NOTIFY_OK;
	}

	return NOTIFY_DONE;
}

static int macsmc_read_identity(struct apple_smc *smc, smc_key key,
			       char *out, size_t capacity)
{
	struct apple_smc_key_info info;
	int ret;

	if (!capacity)
		return -EINVAL;
	out[0] = '\0';
	ret = apple_smc_get_key_info(smc, key, &info);
	if (ret < 0)
		return ret;
	if (!info.size || info.size >= capacity || !(info.flags & APPLE_SMC_READABLE))
		return -EINVAL;
	/* SMC read requests must describe this key, not the destination buffer. */
	ret = apple_smc_read(smc, key, out, info.size);
	if (ret != info.size) {
		out[0] = '\0';
		return ret < 0 ? ret : -EIO;
	}
	out[info.size] = '\0';
	return 0;
}

static int macsmc_power_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct apple_smc *smc;
	struct power_supply_config psy_cfg = {};
	struct apple_smc_key_info info;
	struct macsmc_power *power;
	bool has_battery = false;
	bool has_ac_adapter = false;
	int ret = -ENODEV;
	bool flag;
	u16 vu16;
	u32 val32;
	enum power_supply_property *props;
	size_t nprops;

	if (!dev->parent)
		return dev_err_probe(dev, -ENODEV, "Missing SMC parent\n");
	smc = dev_get_drvdata(dev->parent);
	if (!smc)
		return -ENODEV;

	power = devm_kzalloc(dev, sizeof(*power), GFP_KERNEL);
	if (!power)
		return -ENOMEM;

	power->dev = dev;
	power->smc = smc;
	ret = devm_mutex_init(dev, &power->charge_lock);
	if (ret)
		return ret;
	dev_set_drvdata(dev, power);

	/* Released after the critical work's, which can arm it. */
	ret = devm_delayed_work_autocancel(dev, &power->critical_retry,
					   macsmc_power_critical_retry);
	if (ret)
		return ret;
	ret = devm_work_autocancel(dev, &power->critical_work, macsmc_power_critical_work);
	if (ret)
		return ret;
	INIT_DELAYED_WORK(&power->dbg_log_work, macsmc_dbg_work);

	/*
	 * Check for battery presence.
	 * B0AV is a fundamental key.
	 */
	if (apple_smc_read_u16(power->smc, SMC_KEY(B0AV), &vu16) == 0 &&
	    macsmc_battery_get_status(power) > POWER_SUPPLY_STATUS_UNKNOWN)
		has_battery = true;

	/*
	 * Check for AC adapter presence.
	 * CHIS is a fundamental key.
	 */
	if (apple_smc_key_exists(smc, SMC_KEY(CHIS)))
		has_ac_adapter = true;

	if (!has_battery && !has_ac_adapter)
		return -ENODEV;

	if (has_battery) {
		power->batt_desc = macsmc_battery_desc_template;
		props = devm_kcalloc(dev, MACSMC_MAX_BATT_PROPS,
				     sizeof(enum power_supply_property),
				     GFP_KERNEL);
		if (!props)
			return -ENOMEM;

		nprops = 0;

		/* Fundamental properties */
		props[nprops++] = POWER_SUPPLY_PROP_STATUS;
		props[nprops++] = POWER_SUPPLY_PROP_PRESENT;
		props[nprops++] = POWER_SUPPLY_PROP_VOLTAGE_NOW;
		props[nprops++] = POWER_SUPPLY_PROP_CURRENT_NOW;
		props[nprops++] = POWER_SUPPLY_PROP_POWER_NOW;
		props[nprops++] = POWER_SUPPLY_PROP_CAPACITY;
		props[nprops++] = POWER_SUPPLY_PROP_CAPACITY_LEVEL;
		props[nprops++] = POWER_SUPPLY_PROP_TEMP;
		props[nprops++] = POWER_SUPPLY_PROP_CYCLE_COUNT;
		props[nprops++] = POWER_SUPPLY_PROP_HEALTH;
		props[nprops++] = POWER_SUPPLY_PROP_SCOPE;
		props[nprops++] = POWER_SUPPLY_PROP_MODEL_NAME;
		props[nprops++] = POWER_SUPPLY_PROP_SERIAL_NUMBER;
		/*
		 * BMDT is the manufacture date as YYMMDD from 1992. On the
		 * J700 it does not follow that layout (it decodes to 2082) and
		 * macOS reports no manufacture date for the battery: leave the
		 * date out there rather than report a wrong one.
		 *
		 * This is the battery's data format, not a driver policy. On
		 * the J700 BMDT still reads as six ASCII digits, the same form
		 * as on other Macs, so the value does not tell the layouts
		 * apart, and no difference in the key's reported type or size
		 * has been recorded: the J700 stays matched by machine. If the
		 * SMC key inventory (hwmon debugfs "keys") shows BMDT with a
		 * different type or size there, key it on that instead.
		 */
		if (!of_machine_is_compatible("apple,j700")) {
			props[nprops++] = POWER_SUPPLY_PROP_MANUFACTURE_YEAR;
			props[nprops++] = POWER_SUPPLY_PROP_MANUFACTURE_MONTH;
			props[nprops++] = POWER_SUPPLY_PROP_MANUFACTURE_DAY;
		}

		/* Extended properties usually present */
		props[nprops++] = POWER_SUPPLY_PROP_TIME_TO_EMPTY_NOW;
		props[nprops++] = POWER_SUPPLY_PROP_TIME_TO_FULL_NOW;
		if (apple_smc_key_exists(smc, SMC_KEY(BITV)))
			props[nprops++] = POWER_SUPPLY_PROP_VOLTAGE_MIN_DESIGN;
		props[nprops++] = POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN;
		props[nprops++] = POWER_SUPPLY_PROP_VOLTAGE_MIN;
		props[nprops++] = POWER_SUPPLY_PROP_VOLTAGE_MAX;
		if (apple_smc_key_exists(smc, SMC_KEY(B0RC)))
			props[nprops++] = POWER_SUPPLY_PROP_CHARGE_TERM_CURRENT;
		if (apple_smc_key_exists(smc, SMC_KEY(B0RI)))
			props[nprops++] = POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX;
		if (apple_smc_key_exists(smc, SMC_KEY(B0RV)))
			props[nprops++] = POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE;
		props[nprops++] = POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN;
		props[nprops++] = POWER_SUPPLY_PROP_CHARGE_FULL;
		props[nprops++] = POWER_SUPPLY_PROP_CHARGE_NOW;
		props[nprops++] = POWER_SUPPLY_PROP_ENERGY_FULL_DESIGN;
		props[nprops++] = POWER_SUPPLY_PROP_ENERGY_FULL;
		props[nprops++] = POWER_SUPPLY_PROP_ENERGY_NOW;
		props[nprops++] = POWER_SUPPLY_PROP_CHARGE_COUNTER;

		/* Detect features based on key availability */
		if (apple_smc_key_exists(smc, SMC_KEY(CHTE)))
			power->has_chte = true;
		if (apple_smc_key_exists(smc, SMC_KEY(CH0C)))
			power->has_ch0c = true;
		if (apple_smc_key_exists(smc, SMC_KEY(CH0I)))
			power->has_ch0i = true;
		else if (apple_smc_key_exists(smc, SMC_KEY(CH0J)))
			power->has_ch0j = true;
		if (!power->has_ch0i &&
		    apple_smc_get_key_info(smc, SMC_KEY(CHIE), &info) >= 0 &&
		    macsmc_chie_key_usable(&info))
			power->has_chie = true;

		ret = apple_smc_get_key_info(power->smc, SMC_KEY(BCF0), &info);
		if (ret) {
			dev_err(&pdev->dev, "Failed to determine BCF0 key size\n");
			return ret;
		}
		if (info.size == 1)
			power->fw_ge_27 = true;
		else if (info.size == 4)
			power->fw_ge_27 = false;
		else {
			dev_err(&pdev->dev, "Unexpected BCF0 key size %d\n", info.size);
			return -EIO;
		}

		power->b0rm_native = power->fw_ge_27 ||
				     of_machine_is_compatible("apple,j700");
		/*
		 * CURRENT_NOW reports B0AC as a signed 16-bit mA value, negative
		 * while the battery discharges. Let its sign decide the
		 * charging status wherever the SMC reports B0AC with that type.
		 */
		power->status_from_current =
			!apple_smc_get_key_info(power->smc, SMC_KEY(B0AC), &info) &&
			info.type_code == __SMC_KEY('s', 'i', '1', '6') &&
			info.size == sizeof(s16);

		/*
		 * Preserve firmware charge policy until userspace changes it:
		 * the inhibitors (CHTE, CH0C, CH0I) and CH0K/CH0B persist in the
		 * SMC, and binding the driver is not a request to reset them.
		 */
		/* Detect charge limit method (CHWA vs CHLS) */
		if (apple_smc_read_flag(power->smc, SMC_KEY(CHWA), &flag) == 0)
			power->has_chwa = true;
		else if (apple_smc_read_u16(power->smc, SMC_KEY(CHLS), &vu16) >= 0)
			power->has_chls = true;

		if (power->has_chls && (vu16 & CHLS_FORCE_DISCHARGE) &&
		    !macsmc_chls_has_limit(vu16))
			dev_warn(dev, "CHLS force-discharge without a limit; select charge_behaviour=auto to clear\n");
		if (power->has_chls && macsmc_chls_holds(power, vu16))
			dev_info(dev, "CHLS holds the charge from an earlier boot; the charge limit before it is not known\n");

		/*
		 * CHLS carries auto-discharge, so a CHLS-only Mac can select auto
		 * to leave it as well.
		 */
		power->batt_desc.charge_behaviours =
			macsmc_battery_charge_behaviours(power);
		if (power->batt_desc.charge_behaviours)
			props[nprops++] = POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR;

		if (power->has_chwa || power->has_chls) {
			props[nprops++] = POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD;
			props[nprops++] = POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD;
		}

		if (nprops > MACSMC_MAX_BATT_PROPS)
			return -ENOMEM;

		power->batt_desc.properties = props;
		power->batt_desc.num_properties = nprops;

		/* Fetch identity strings */
		macsmc_read_identity(smc, SMC_KEY(BMDN), power->model_name,
				     sizeof(power->model_name));
		macsmc_read_identity(smc, SMC_KEY(BMSN), power->serial_number,
				     sizeof(power->serial_number));
		macsmc_read_identity(smc, SMC_KEY(BMDT), power->mfg_date,
				     sizeof(power->mfg_date));

		macsmc_battery_init_cells(power);

		/* Enable critical shutdown notifications by reading status once */
		macsmc_battery_read_bcf0(power, &val32);

		psy_cfg = (struct power_supply_config){
			.drv_data = power,
		};
		/*
		 * Only expose B0NC where gas-gauge capacities are known to be
		 * native little-endian; older 4-byte-BCF0 firmware has not been
		 * checked for B0NC byte order.
		 */
		if (power->b0rm_native &&
		    apple_smc_get_key_info(power->smc, SMC_KEY(B0NC), &info) >= 0 &&
		    macsmc_b0nc_key_usable(&info))
			psy_cfg.attr_grp = macsmc_battery_groups;

		power->batt = devm_power_supply_register(dev, &power->batt_desc, &psy_cfg);
		if (IS_ERR(power->batt)) {
			dev_err_probe(dev, PTR_ERR(power->batt),
				      "Failed to register battery\n");
			/* Don't return failure yet; try AC registration first */
			power->batt = NULL;
		}
	}

	if (has_ac_adapter) {
		power->ac_desc = macsmc_ac_desc_template;
		props = devm_kcalloc(dev, MACSMC_MAX_AC_PROPS,
				     sizeof(enum power_supply_property),
				     GFP_KERNEL);
		if (!props)
			return -ENOMEM;

		nprops = 0;

		/* Online status is fundamental */
		props[nprops++] = POWER_SUPPLY_PROP_ONLINE;

		/* Input power limits are usually available */
		if (apple_smc_key_exists(power->smc, SMC_KEY(ACPW)))
			props[nprops++] = POWER_SUPPLY_PROP_INPUT_POWER_LIMIT;

		if (apple_smc_key_exists(power->smc, SMC_KEY(PDTR)))
			props[nprops++] = POWER_SUPPLY_PROP_POWER_NOW;

		/* macOS 15.4+ firmware dropped legacy AC keys (AC-n, AC-i) */
		if (apple_smc_read_u16(power->smc, SMC_KEY(AC-n), &vu16) >= 0) {
			props[nprops++] = POWER_SUPPLY_PROP_VOLTAGE_NOW;
			props[nprops++] = POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT;
		}

		if (nprops > MACSMC_MAX_AC_PROPS)
			return -ENOMEM;

		power->ac_desc.properties = props;
		power->ac_desc.num_properties = nprops;

		psy_cfg = (struct power_supply_config){
			.drv_data = power,
		};
		power->ac = devm_power_supply_register(dev, &power->ac_desc, &psy_cfg);
		if (IS_ERR(power->ac)) {
			dev_err_probe(dev, PTR_ERR(power->ac),
				      "Failed to register AC adapter\n");
			power->ac = NULL;
		}
	}

	/* Final check: did we register anything? */
	if (!power->batt && !power->ac)
		return -ENODEV;

	/* Both work items were set up above, before anything can queue them. */
	power->nb.notifier_call = macsmc_power_event;
	blocking_notifier_chain_register(&smc->event_handlers, &power->nb);

	mutex_lock(&macsmc_power_dbg_lock);
	g_power = power;
	if (log_power)
		schedule_delayed_work(&power->dbg_log_work, 0);
	mutex_unlock(&macsmc_power_dbg_lock);

	device_enable_async_suspend(dev);
	return 0;
}

static void macsmc_power_remove(struct platform_device *pdev)
{
	struct macsmc_power *power = dev_get_drvdata(&pdev->dev);

	/*
	 * Stop new work first: the notifier queues the critical work and the
	 * log_power parameter queues the log through g_power. The debug work
	 * re-arms itself, so disable it and wait, as devm frees power next.
	 */
	blocking_notifier_chain_unregister(&power->smc->event_handlers, &power->nb);
	mutex_lock(&macsmc_power_dbg_lock);
	if (g_power == power)
		g_power = NULL;
	mutex_unlock(&macsmc_power_dbg_lock);

	disable_delayed_work_sync(&power->dbg_log_work);
	cancel_work_sync(&power->critical_work);
	/* The critical work (stopped above) and the retry itself arm it. */
	disable_delayed_work_sync(&power->critical_retry);
}

/*
 * The charge moved while asleep, and an event's uevent that ran before the SMC
 * was back found nothing to report.
 */
static void macsmc_power_complete(struct device *dev)
{
	struct macsmc_power *power = dev_get_drvdata(dev);

	if (power->batt)
		power_supply_changed(power->batt);
	if (power->ac)
		power_supply_changed(power->ac);
}

#ifdef CONFIG_HIBERNATION
static int macsmc_power_freeze(struct device *dev)
{
	struct macsmc_power *power = dev_get_drvdata(dev);
	u16 chls;
	bool chwa;

	guard(mutex)(&power->charge_lock);
	power->hib_saved.chls_valid = false;
	power->hib_saved.chwa_valid = false;

	if (power->has_chls &&
	    apple_smc_read_u16(power->smc, SMC_KEY(CHLS), &chls) == 0) {
		power->hib_saved.chls = chls;
		power->hib_saved.chls_valid = true;
	} else if (power->has_chwa &&
		   apple_smc_read_flag(power->smc, SMC_KEY(CHWA), &chwa) == 0) {
		power->hib_saved.chwa = chwa;
		power->hib_saved.chwa_valid = true;
	}
	return 0;
}

static int macsmc_power_restore(struct device *dev)
{
	struct macsmc_power *power = dev_get_drvdata(dev);
	int ret;

	if (!pm_hibernate_restored_cold())
		return 0;

	guard(mutex)(&power->charge_lock);
	if (power->hib_saved.chls_valid) {
		ret = apple_smc_write_u16(power->smc, SMC_KEY(CHLS),
					  power->hib_saved.chls);
		if (ret < 0)
			dev_warn(dev, "hibernation restore: failed to restore CHLS (%#x): %d\n",
				 power->hib_saved.chls, ret);
		power->hib_saved.chls_valid = false;
	} else if (power->hib_saved.chwa_valid) {
		ret = apple_smc_write_flag(power->smc, SMC_KEY(CHWA),
					   power->hib_saved.chwa);
		if (ret < 0)
			dev_warn(dev, "hibernation restore: failed to restore CHWA (%u): %d\n",
				 power->hib_saved.chwa, ret);
		power->hib_saved.chwa_valid = false;
	}
	return 0;
}
#endif

static const struct dev_pm_ops macsmc_power_pm_ops = {
#ifdef CONFIG_HIBERNATION
	.freeze = macsmc_power_freeze,
	.poweroff = macsmc_power_freeze,
	.restore = macsmc_power_restore,
#endif
	.complete = pm_sleep_ptr(macsmc_power_complete),
};

static const struct platform_device_id macsmc_power_id[] = {
	{ .name = "macsmc-power" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(platform, macsmc_power_id);

static struct platform_driver macsmc_power_driver = {
	.driver = {
		.name = "macsmc-power",
		.pm = pm_sleep_ptr(&macsmc_power_pm_ops),
	},
	.id_table = macsmc_power_id,
	.probe = macsmc_power_probe,
	.remove = macsmc_power_remove,
};
module_platform_driver(macsmc_power_driver);

MODULE_LICENSE("Dual MIT/GPL");
MODULE_DESCRIPTION("Apple SMC battery and power management driver");
MODULE_AUTHOR("Hector Martin <marcan@marcan.st>");
MODULE_AUTHOR("Michael Reeves <michael.reeves077@gmail.com>");

#if IS_ENABLED(CONFIG_MACSMC_POWER_KUNIT_TEST)
#include "macsmc-power-test.c"
#endif
