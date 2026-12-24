// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Apple SMC hwmon driver for Apple Silicon platforms
 *
 * The System Management Controller on Apple Silicon devices is responsible for
 * measuring data from sensors across the SoC and machine. These include power,
 * temperature, voltage and current sensors. Some "sensors" actually expose
 * derived values. An example of this is the key PHPC, which is an estimate
 * of the heat energy being dissipated by the SoC.
 *
 * While each SoC only has one SMC variant, each platform exposes a different
 * set of sensors. For example, M1 MacBooks expose battery telemetry sensors
 * which are not present on the M1 Mac mini. For this reason, the available
 * sensors for a given platform are described in the device tree in a child
 * node of the SMC device. We must walk this list of available sensors and
 * populate the required hwmon data structures at runtime.
 *
 * Originally based on a concept by Jean-Francois Bortolotti <jeff@borto.fr>
 *
 * Copyright The Asahi Linux Contributors
 */

#include <linux/bitfield.h>
#include <linux/cpufreq.h>
#include <linux/cpumask.h>
#include <linux/ctype.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/hwmon.h>
#include <linux/jiffies.h>
#include <linux/math64.h>
#include <linux/mfd/macsmc.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/seq_file.h>
#include <linux/soc/apple/clpc.h>
#include <linux/soc/apple/cpufreq-thermal.h>
#include <linux/soc/apple/pmp-telemetry.h>
#include <linux/string.h>
#include <linux/sysfs.h>
#include <linux/thermal.h>
#include <linux/workqueue.h>

#define MAX_LABEL_LENGTH	32

/* Temperature, voltage, current, power, fan(s) */
#define NUM_SENSOR_TYPES	5

#define FLT_EXP_BIAS	127
#define FLT_EXP_MASK	GENMASK(30, 23)
#define FLT_MANT_BIAS	23
#define FLT_MANT_MASK	GENMASK(22, 0)
#define FLT_SIGN_MASK	BIT(31)

/*
 * A userspace fan target is a lease, not a setting: it lapses unless the writer
 * repeats it, so a crashed fan tool cannot leave a fan at a fixed speed. The
 * SMC does no thermal management of a fan in manual mode, so while a fan is
 * manual the driver also watches the guard temperatures (apple,fan-guard-keys).
 * At the limit the device tree gives (apple,fan-guard-millicelsius; the machine
 * reports none itself) it does not hand the fans back: on machines whose SMC
 * leaves its fans at their minimum under Linux that would take the cooling away
 * when it is needed most. It runs every fan it may set at its maximum instead,
 * holds them there until the hottest guard temperature is
 * apple,fan-guard-hysteresis-millicelsius below the limit, and only then hands
 * them back to the SMC. There is no built-in limit or margin: guard keys without
 * both refuse manual control. The lease is clamped to a sane range and cannot be
 * switched off; fan_guard_c can only lower the limit.
 */
#define MACSMC_FAN_LEASE_MIN_S		10U
#define MACSMC_FAN_LEASE_MAX_S		3600U
#define MACSMC_FAN_WATCH_MS		2000
/* A kernel request lowers a fan from its maximum to its minimum in this time. */
#define MACSMC_FAN_RAMP_DOWN_MS		30000

static unsigned int fan_lease_s = 120;
module_param(fan_lease_s, uint, 0644);
MODULE_PARM_DESC(fan_lease_s,
		 "Seconds a userspace fan target lasts without being written again, 10-3600 (default 120)");

static unsigned int fan_guard_c;
module_param(fan_guard_c, uint, 0644);
MODULE_PARM_DESC(fan_guard_c,
		 "Lower the device tree's fan guard limit to this many degrees Celsius (default 0: the device tree's limit)");

struct macsmc_hwmon_sensor {
	struct apple_smc_key_info info;
	smc_key macsmc_key;
	char label[MAX_LABEL_LENGTH];
	u32 attrs;
	/* Part of the SoC die temperature zone. */
	bool die;
	/* Latched once this die sensor has produced a valid in-range reading. */
	bool die_seen;
	/* One-shot log guard while a never-valid die sensor is skipped. */
	bool die_warned;
	/* Watched while a fan is in manual mode (apple,fan-guard-keys). */
	bool guard;
	/* Latched once this guard sensor has produced a valid in-range reading. */
	bool guard_seen;
	/* One-shot log guard while a never-valid guard sensor is skipped. */
	bool guard_warned;
	/* Readings below no_data_below are powered-down placeholders, not temperatures. */
	bool has_no_data_below;
	s32 no_data_below;
};

/* The binding limits apple,soc-die-keys to 32 entries. */
#define MACSMC_MAX_DIE_KEYS	32

struct macsmc_hwmon_die_group {
	char label[MAX_LABEL_LENGTH];
	unsigned int count;
	struct macsmc_hwmon_sensor *members[MACSMC_MAX_DIE_KEYS];
};

struct macsmc_hwmon_fan {
	struct macsmc_hwmon_sensor now;
	struct macsmc_hwmon_sensor min;
	struct macsmc_hwmon_sensor max;
	struct macsmc_hwmon_sensor set;
	struct macsmc_hwmon_sensor mode;
	char label[MAX_LABEL_LENGTH];
	u32 attrs;
	/* Keep ownership until AUTO or a verified global release succeeds. */
	bool manual;
	/* The request ended, but the hardware mode is uncertain. */
	bool release_pending;
	/* The device tree says that the SMC takes a manual speed for this fan. */
	bool manual_control;
	/* Userspace may set it: manual_control, on a machine with guard keys. */
	bool user_control;
	/* Manual for a kernel thermal policy (macsmc_hwmon_fans_request()). */
	bool kernel;
	/* Both GPU request APIs address the same policy, with different masks. */
	unsigned int gpu_permille;
	/* Its step in rpm: a target that moves by less is kept, also by the watch. */
	unsigned int gpu_step;
	/* SMC target/speed floor captured before taking manual control. */
	long smc_floor;
	/* A userspace target lapses here unless it is written again. */
	unsigned long lease_until;
	/* Held at its maximum by the fan guard until it is cool again. */
	bool guard_held;
	/* Direct manual request has not shown manual mode yet; watch looks until then. */
	bool late;
	unsigned long late_until;
	/* The kernel's demand (permille) as of ramp_jiffies; it falls from there. */
	unsigned int ramp_permille;
	unsigned long ramp_jiffies;
};

struct macsmc_hwmon_sensors {
	struct hwmon_channel_info channel_info;
	struct macsmc_hwmon_sensor *sensors;
	u32 count;
};

/* Fan mode key values */
#define MACSMC_FAN_MODE_AUTO	0
#define MACSMC_FAN_MODE_MANUAL	1
/* The firmware's own fan policy; with an unlock key it refuses manual mode. */
#define MACSMC_FAN_MODE_SYSTEM	3

/* How long the firmware gets to leave or re-enter its system mode */
#define MACSMC_FAN_MODE_TIMEOUT_MS	10000
/* How long an individual fan gets to leave manual mode after AUTO */
#define MACSMC_FAN_AUTO_SETTLE_MS	3000
/* How long it gets to leave system mode after a manual request without an unlock */
#define MACSMC_FAN_MANUAL_SETTLE_MS	3000
/* How long the watch looks for such a request that took effect after that */
#define MACSMC_FAN_LATE_MS		60000
#define MACSMC_FAN_MODE_POLL_MS		100

#define MACSMC_DIE_MIN_MC		-40000
#define MACSMC_DIE_MAX_MC		150000
#define MACSMC_DIE_CACHE_MS		200

struct macsmc_hwmon_fans {
	struct hwmon_channel_info channel_info;
	struct macsmc_hwmon_fan *fans;
	u32 count;
	/* Serialises manual fan control and its unlock. */
	struct mutex lock;
	/*
	 * Firmware that keeps its fans in system mode releases them to the
	 * OS only while this key is 1. Zero if the SMC has no such key.
	 */
	smc_key unlock_key;
	bool unlock_readable;
	bool unlocked;
	/* Owned fans, including pending releases. */
	u32 manual;
	/* Suspended, shut down or going away: every fan stays with the SMC. */
	bool stopped;
	/* apple,fan-guard-keys: listed, and how many of them this SMC has. */
	bool guard_listed;
	u32 guard_count;
	/* apple,fan-guard-millicelsius; 0 without one (manual control is then refused). */
	u32 guard_limit;
	/* apple,fan-guard-hysteresis-millicelsius: the hold ends this far below the limit. */
	u32 guard_hyst;
	/* The guard tripped: the fans it may set run at their maximum until it is cool. */
	bool guard_hot;
	/* Thermal demand is independent of GPU activity and userspace leases. */
	unsigned long cooling_state;
	/* Filtered temperature for active fan cooling (smooths brief rise spikes). */
	bool temp_valid;
	int temp_mc;
	/* Profile ceiling on the thermal request only, in permille. */
	unsigned int profile_limit;
	/* MACSMC_FAN_RAMP_DOWN_MS; 0 lowers the fans at once. */
	unsigned int ramp_ms;
	/* Apply thermal requests, enforce the guard and expire leases. */
	struct delayed_work watch;
};

struct macsmc_hwmon {
	struct device *dev;
	struct apple_smc *smc;
	struct device *hwmon_dev;
	struct hwmon_chip_info chip_info;
	/* Chip + sensor types + NULL */
	const struct hwmon_channel_info *channel_infos[1 + NUM_SENSOR_TYPES + 1];
	struct macsmc_hwmon_sensors temp;
	/* Reporting channels follow all physical temperature channels. */
	struct macsmc_hwmon_die_group *groups;
	unsigned int group_count;
	struct macsmc_hwmon_sensors volt;
	struct macsmc_hwmon_sensors curr;
	struct macsmc_hwmon_sensors power;
	struct macsmc_hwmon_fans fan;
	struct macsmc_hwmon_sensor pressure;
	bool register_thermal_zones;
	/* Serialises SoC die sampling, its TTL cache, and die_seen/die_warned state. */
	struct mutex die_lock;
	/* Cached hottest SoC die temperature (mC) and timestamp (MACSMC_DIE_CACHE_MS). */
	int die_cache_temp;
	unsigned long die_cache_jiffies;
	bool die_cache_valid;
	/* SoC die temperature keys listed, and the ones present. */
	u32 die_listed;
	u32 die_count;
	/* DT-supplied hotspot fan-assistance trip on macsmc_soc_die. */
	struct macsmc_hwmon_fan_assist fan_assist;
	bool fan_assist_valid;
	/* DT-supplied passive and hot trips on macsmc_soc_die. */
	int die_passive_mc;
	int die_hot_mc;
	bool die_limits_valid;
	/*
	 * The device tree die zone's latest reading, whether a trend was
	 * taken from it, and the reading the trend before that was taken
	 * from (die_lock).
	 */
	int die_sample;
	bool die_sample_valid;
	bool die_sample_judged;
	int die_trend_ref;
	bool die_trend_ref_valid;
	/* CPU clusters (policy->cpu) whose higher states these zones own */
	struct delayed_work cpu_owner_work;
	cpumask_t cpu_owned;
	cpumask_t cpu_refused;
	unsigned int cpu_owner_tries;
};

static ssize_t thermal_pressure_level_show(struct device *dev,
					   struct device_attribute *attr,
					   char *buf)
{
	struct macsmc_hwmon *hwmon = dev_get_drvdata(dev);
	s32 val;
	int ret;

	ret = apple_smc_read_s32(hwmon->smc, hwmon->pressure.macsmc_key, &val);
	if (ret)
		return ret;

	return sysfs_emit(buf, "%d\n", val);
}
static DEVICE_ATTR_RO(thermal_pressure_level);

static umode_t macsmc_hwmon_extra_is_visible(struct kobject *kobj,
					     struct attribute *attr, int index)
{
	struct device *dev = kobj_to_dev(kobj);
	struct macsmc_hwmon *hwmon = dev_get_drvdata(dev);

	return hwmon->pressure.macsmc_key ? 0444 : 0;
}

static struct attribute *macsmc_hwmon_extra_attrs[] = {
	&dev_attr_thermal_pressure_level.attr,
	NULL,
};

static const struct attribute_group macsmc_hwmon_extra_group = {
	.attrs = macsmc_hwmon_extra_attrs,
	.is_visible = macsmc_hwmon_extra_is_visible,
};

static const struct attribute_group *macsmc_hwmon_extra_groups[] = {
	&macsmc_hwmon_extra_group,
	NULL,
};

static int macsmc_hwmon_read_label(struct device *dev,
				   enum hwmon_sensor_types type, u32 attr,
				   int channel, const char **str)
{
	struct macsmc_hwmon *hwmon = dev_get_drvdata(dev);

	switch (type) {
	case hwmon_temp:
		if (channel >= hwmon->temp.count + hwmon->group_count)
			return -EOPNOTSUPP;
		if (channel >= hwmon->temp.count)
			*str = hwmon->groups[channel - hwmon->temp.count].label;
		else
			*str = hwmon->temp.sensors[channel].label;
		break;
	case hwmon_in:
		*str = hwmon->volt.sensors[channel].label;
		break;
	case hwmon_curr:
		*str = hwmon->curr.sensors[channel].label;
		break;
	case hwmon_power:
		*str = hwmon->power.sensors[channel].label;
		break;
	case hwmon_fan:
		*str = hwmon->fan.fans[channel].label;
		break;
	default:
		return -EOPNOTSUPP;
	}

	return 0;
}

/*
 * A number of sensors report data in a 48.16 fixed-point decimal format that is
 * not used by any other function of the SMC.
 */
static int macsmc_hwmon_read_ioft_scaled(struct apple_smc *smc, smc_key key,
					 u64 *p, int scale)
{
	u64 val;
	int ret;

	ret = apple_smc_read_u64(smc, key, &val);
	if (ret < 0)
		return ret;

	*p = mul_u64_u32_div(val, scale, 65536);

	return 0;
}

/*
 * Many sensors report their data as IEEE-754 floats. No other SMC function uses
 * them.
 */
static int macsmc_hwmon_read_f32_scaled(struct apple_smc *smc, smc_key key,
					long *p, int scale)
{
	u32 fval;
	u64 val;
	int ret, exp;

	ret = apple_smc_read_u32(smc, key, &fval);
	if (ret < 0)
		return ret;

	exp = FIELD_GET(FLT_EXP_MASK, fval);
	/* NaN and infinity are unavailable readings, not extreme temperatures. */
	if (exp == 0xff)
		return -ENODATA;

	val = fval & FLT_MANT_MASK;
	if (exp)
		val |= BIT(23);
	else
		exp = 1; /* Zero and subnormal values have no implicit leading one. */
	exp -= FLT_EXP_BIAS + FLT_MANT_BIAS;

	/* We never have negatively scaled SMC floats */
	val *= scale;

	if (exp > 63)
		return -ERANGE;
	else if (exp < -63)
		val = 0;
	else if (exp < 0)
		val >>= -exp;
	else if (exp != 0 && (val & ~((1ULL << (64 - exp)) - 1))) /* overflow */
		return -ERANGE;
	else
		val <<= exp;

	if (fval & FLT_SIGN_MASK) {
		if (val > (u64)LONG_MAX + 1)
			return -ERANGE;
		if (val == (u64)LONG_MAX + 1)
			*p = LONG_MIN;
		else
			*p = -(long)val;
	} else {
		if (val > (u64)LONG_MAX)
			return -ERANGE;
		else
			*p = (long)val;
	}

	return 0;
}

/*
 * The SMC has keys of multiple types, denoted by a FourCC of the same format
 * as the key ID. We don't know what data type a key encodes until we poke at it.
 */
static int macsmc_hwmon_read_key(struct apple_smc *smc,
				 struct macsmc_hwmon_sensor *sensor, int scale,
				 long *val)
{
	int ret;

	switch (sensor->info.type_code) {
	/* 32-bit IEEE 754 float */
	case __SMC_KEY('f', 'l', 't', ' '): {
		long flt_ = 0;

		ret = macsmc_hwmon_read_f32_scaled(smc, sensor->macsmc_key,
						   &flt_, scale);
		if (ret)
			return ret;

		*val = flt_;
		break;
	}
	/* 48.16 fixed point decimal */
	case __SMC_KEY('i', 'o', 'f', 't'): {
		u64 ioft = 0;

		ret = macsmc_hwmon_read_ioft_scaled(smc, sensor->macsmc_key,
						    &ioft, scale);
		if (ret)
			return ret;

		if (ioft > LONG_MAX)
			*val = LONG_MAX;
		else
			*val = (long)ioft;
		break;
	}
	default:
		return -EOPNOTSUPP;
	}

	return 0;
}

static int macsmc_hwmon_write_f32(struct apple_smc *smc, smc_key key, long value)
{
	u64 val;
	u32 fval = 0;
	int exp, neg;

	neg = value < 0;
	val = abs(value);

	if (val) {
		exp = __fls(val);

		if (exp > 23)
			val >>= exp - 23;
		else
			val <<= 23 - exp;

		fval = FIELD_PREP(FLT_SIGN_MASK, neg) |
		       FIELD_PREP(FLT_EXP_MASK, exp + FLT_EXP_BIAS) |
		       FIELD_PREP(FLT_MANT_MASK, val & FLT_MANT_MASK);
	}

	return apple_smc_write_u32(smc, key, fval);
}

static int macsmc_hwmon_write_key(struct apple_smc *smc,
				  struct macsmc_hwmon_sensor *sensor, long val)
{
	switch (sensor->info.type_code) {
	/* 32-bit IEEE 754 float */
	case __SMC_KEY('f', 'l', 't', ' '):
		return macsmc_hwmon_write_f32(smc, sensor->macsmc_key, val);
	/* unsigned 8-bit integer */
	case __SMC_KEY('u', 'i', '8', ' '):
		return apple_smc_write_u8(smc, sensor->macsmc_key, val);
	default:
		return -EOPNOTSUPP;
	}
}

static int macsmc_hwmon_read_fan(struct macsmc_hwmon *hwmon, u32 attr, int chan,
				 long *val)
{
	switch (attr) {
	case hwmon_fan_input:
		return macsmc_hwmon_read_key(hwmon->smc,
					     &hwmon->fan.fans[chan].now, 1, val);
	case hwmon_fan_min:
		return macsmc_hwmon_read_key(hwmon->smc,
					     &hwmon->fan.fans[chan].min, 1, val);
	case hwmon_fan_max:
		return macsmc_hwmon_read_key(hwmon->smc,
					     &hwmon->fan.fans[chan].max, 1, val);
	case hwmon_fan_target:
		return macsmc_hwmon_read_key(hwmon->smc,
					     &hwmon->fan.fans[chan].set, 1, val);
	default:
		return -EOPNOTSUPP;
	}
}

static int macsmc_hwmon_fan_read_mode(struct macsmc_hwmon *hwmon,
				      struct macsmc_hwmon_fan *fan, u8 *mode)
{
	int ret = apple_smc_read_u8(hwmon->smc, fan->mode.macsmc_key, mode);

	if (!ret && *mode == MACSMC_FAN_MODE_MANUAL)
		fan->late = false;
	return ret;
}

static void macsmc_hwmon_fan_released(struct macsmc_hwmon *hwmon,
				      struct macsmc_hwmon_fan *fan)
{
	fan->manual = false;
	fan->release_pending = false;
	fan->kernel = false;
	fan->guard_held = false;
	fan->smc_floor = 0;
	fan->ramp_permille = 0;
	hwmon->fan.manual--;
}

/* A pending release retains ownership without needing the unlock. */
static bool macsmc_hwmon_fans_active(struct macsmc_hwmon *hwmon)
{
	u32 i;

	for (i = 0; i < hwmon->fan.count; i++) {
		struct macsmc_hwmon_fan *fan = &hwmon->fan.fans[i];

		if (fan->manual && !fan->release_pending)
			return true;
	}
	return false;
}

/* Clear the unlock and verify firmware ownership before forgetting failed AUTO. */
static int macsmc_hwmon_fans_relock(struct macsmc_hwmon *hwmon)
{
	unsigned long timeout;
	u32 i;
	u8 val;
	int ret;

	ret = apple_smc_write_u8(hwmon->smc, hwmon->fan.unlock_key, 0);
	if (ret < 0) {
		dev_err(hwmon->dev, "cannot hand the fans back to the SMC (%d)\n", ret);
		return ret;
	}

	timeout = jiffies + msecs_to_jiffies(MACSMC_FAN_MODE_TIMEOUT_MS);
	if (hwmon->fan.unlock_readable) {
		for (;;) {
			ret = apple_smc_read_u8(hwmon->smc, hwmon->fan.unlock_key, &val);
			if (ret)
				return ret;
			if (!val)
				break;
			if (time_after(jiffies, timeout)) {
				dev_warn(hwmon->dev, "fan unlock stays %u after release\n",
					 val);
				return -ETIMEDOUT;
			}
			msleep(MACSMC_FAN_MODE_POLL_MS);
		}
	}

	for (i = 0; i < hwmon->fan.count; i++) {
		struct macsmc_hwmon_fan *fan = &hwmon->fan.fans[i];

		if (!fan->mode.macsmc_key ||
		    !(fan->mode.info.flags & APPLE_SMC_READABLE))
			continue;
		for (;;) {
			ret = macsmc_hwmon_fan_read_mode(hwmon, fan, &val);
			if (ret)
				return ret;
			if (val == MACSMC_FAN_MODE_SYSTEM ||
			    val == MACSMC_FAN_MODE_AUTO)
				break;
			if (time_after(jiffies, timeout)) {
				dev_warn(hwmon->dev, "%s stays in mode %u after release\n",
					 fan->label, val);
				return -ETIMEDOUT;
			}
			msleep(MACSMC_FAN_MODE_POLL_MS);
		}
	}

	for (i = 0; i < hwmon->fan.count; i++)
		if (hwmon->fan.fans[i].release_pending)
			macsmc_hwmon_fan_released(hwmon, &hwmon->fan.fans[i]);
	hwmon->fan.unlocked = false;
	return 0;
}

/* A failed first request may have no lease to arm the watch. */
static void macsmc_hwmon_fans_retry(struct macsmc_hwmon *hwmon)
{
	if (!hwmon->fan.stopped)
		schedule_delayed_work(&hwmon->fan.watch, msecs_to_jiffies(MACSMC_FAN_WATCH_MS));
}

static void macsmc_hwmon_fan_pending(struct macsmc_hwmon_fan *fan)
{
	fan->release_pending = true;
	fan->kernel = false;
	fan->guard_held = false;
}

static int macsmc_hwmon_fan_set_auto(struct macsmc_hwmon *hwmon,
				     struct macsmc_hwmon_fan *fan)
{
	bool no_relock = !hwmon->fan.unlock_key &&
			 (fan->mode.info.flags & APPLE_SMC_READABLE);
	unsigned long timeout;
	int refused;
	u8 mode;
	int ret;

	if (!fan->manual) {
		if (!fan->late)
			return 0;
		ret = macsmc_hwmon_fan_read_mode(hwmon, fan, &mode);
		if (!ret && mode != MACSMC_FAN_MODE_MANUAL)
			return 0;
		/* The manual request took effect after all, or may have. */
		fan->manual = true;
		hwmon->fan.manual++;
	}

	/* No relock verifies this fan's mode later: do it below. */
	if (no_relock)
		macsmc_hwmon_fan_pending(fan);

	/*
	 * Firmware can return a manual fan to SYSTEM on its own. Writing AUTO
	 * while in SYSTEM is refused with -EIO; recognize firmware ownership
	 * and drop ours so relock can still run. When mode reads AUTO, still
	 * write AUTO in case a just-written MANUAL transition has not latched
	 * in readback yet.
	 */
	if ((fan->mode.info.flags & APPLE_SMC_READABLE) &&
	    !macsmc_hwmon_fan_read_mode(hwmon, fan, &mode) &&
	    mode == MACSMC_FAN_MODE_SYSTEM) {
		macsmc_hwmon_fan_released(hwmon, fan);
		return 0;
	}

	ret = macsmc_hwmon_write_key(hwmon->smc, &fan->mode, MACSMC_FAN_MODE_AUTO);
	/* A lost reply means neither manual mode nor a guard hold is certain. */
	if (ret == -ETIMEDOUT)
		macsmc_hwmon_fan_pending(fan);
	/* Firmware already back in system mode may refuse AUTO: look at the mode. */
	if (ret < 0 && (ret == -ETIMEDOUT || !no_relock))
		return ret;
	refused = min(ret, 0);

	/* A sibling may still need the unlock. Verify this fan separately. */
	if (fan->release_pending && (fan->mode.info.flags & APPLE_SMC_READABLE)) {
		fan->guard_held = false;
		timeout = jiffies + msecs_to_jiffies(MACSMC_FAN_AUTO_SETTLE_MS);
		for (;;) {
			ret = macsmc_hwmon_fan_read_mode(hwmon, fan, &mode);
			if (ret)
				return ret;
			if (mode == MACSMC_FAN_MODE_AUTO || mode == MACSMC_FAN_MODE_SYSTEM)
				break;
			if (refused)
				return refused;
			if (time_after(jiffies, timeout))
				return -EBUSY;
			msleep(MACSMC_FAN_MODE_POLL_MS);
		}
	}
	macsmc_hwmon_fan_released(hwmon, fan);
	return 0;
}

/* Return a fan to firmware control. Called with the fan lock held. */
static int macsmc_hwmon_fan_auto(struct macsmc_hwmon *hwmon,
				 struct macsmc_hwmon_fan *fan)
{
	int ret;

	if (fan->manual)
		macsmc_hwmon_fan_pending(fan);
	ret = macsmc_hwmon_fan_set_auto(hwmon, fan);
	if (!ret && hwmon->fan.unlocked && !hwmon->fan.manual)
		ret = macsmc_hwmon_fans_relock(hwmon);
	if (ret)
		macsmc_hwmon_fans_retry(hwmon);
	return ret;
}

/*
 * Read the SMC target before taking manual control so kernel cooling never
 * slows a fan below what the SMC requested (e.g. for charging, PSU, SSD or
 * case thermals).
 */
static long macsmc_hwmon_fan_read_floor(struct macsmc_hwmon *hwmon,
					struct macsmc_hwmon_fan *fan)
{
	long smc_set = 0;

	if ((fan->attrs & HWMON_F_TARGET) &&
	    !macsmc_hwmon_read_key(hwmon->smc, &fan->set, 1, &smc_set) &&
	    smc_set > 0)
		return smc_set;
	return 0;
}

/*
 * Ask a fan in system mode for manual mode on an SMC without an unlock key. The
 * mode can follow the accepted request with a delay, so manual mode counts only
 * once it is read back. On any error the fan is ours and the caller must undo
 * the request; the watch keeps looking for a late effect.
 * Called with the fan lock held.
 */
static int macsmc_hwmon_fan_manual_direct(struct macsmc_hwmon *hwmon,
					  struct macsmc_hwmon_fan *fan)
{
	long smc_floor = macsmc_hwmon_fan_read_floor(hwmon, fan);
	unsigned long timeout;
	u8 mode;
	int ret;

	/* -EIO is a refusal or a mismatched reply to a request that applied. */
	ret = macsmc_hwmon_write_key(hwmon->smc, &fan->mode, MACSMC_FAN_MODE_MANUAL);
	fan->manual = true;
	fan->smc_floor = smc_floor;
	hwmon->fan.manual++;
	fan->late = true;

	timeout = jiffies + msecs_to_jiffies(MACSMC_FAN_MANUAL_SETTLE_MS);
	while (ret >= 0) {
		ret = macsmc_hwmon_fan_read_mode(hwmon, fan, &mode);
		if (ret)
			break;
		if (mode == MACSMC_FAN_MODE_MANUAL)
			return 0;
		if (time_after(jiffies, timeout))
			ret = -ETIMEDOUT;
		else
			msleep(MACSMC_FAN_MODE_POLL_MS);
	}

	fan->late_until = jiffies + msecs_to_jiffies(MACSMC_FAN_LATE_MS);
	macsmc_hwmon_fans_retry(hwmon);
	return ret;
}

/*
 * Put a fan in manual mode. Firmware with an unlock key refuses that in system
 * mode until the key is set; it then leaves system mode and accepts the request.
 * Firmware without one is asked directly, if @direct allows it.
 * Called with the fan lock held.
 */
static int macsmc_hwmon_fan_manual(struct macsmc_hwmon *hwmon,
				   struct macsmc_hwmon_fan *fan, bool direct)
{
	unsigned long timeout;
	long smc_floor = 0;
	u8 mode;
	int ret;

	/* An unconfirmed release may already have ended manual mode. */
	if (fan->release_pending) {
		ret = macsmc_hwmon_fan_set_auto(hwmon, fan);
		if (ret)
			return ret;
	}

	/* Older firmware may expose a write-only mode key. */
	if (!(fan->mode.info.flags & APPLE_SMC_READABLE)) {
		if (fan->manual)
			return 0;
		goto set_manual;
	}

	/*
	 * Verify the live mode even when fan->manual is set: firmware can
	 * reclaim a fan to AUTO or SYSTEM on its own, and writing F*Tg while
	 * not in MANUAL is silently ignored by the SMC.
	 */
	ret = macsmc_hwmon_fan_read_mode(hwmon, fan, &mode);
	if (ret)
		return ret;

	if (fan->manual) {
		if (mode == MACSMC_FAN_MODE_MANUAL)
			return 0;
		macsmc_hwmon_fan_released(hwmon, fan);
	}

	if (mode == MACSMC_FAN_MODE_SYSTEM) {
		if (!hwmon->fan.unlock_key)
			return direct && fan->manual_control ?
			       macsmc_hwmon_fan_manual_direct(hwmon, fan) : -EOPNOTSUPP;

		smc_floor = macsmc_hwmon_fan_read_floor(hwmon, fan);

		/*
		 * Always assert the unlock key when the fan reads SYSTEM:
		 * firmware may have relocked on its own, or a prior relock
		 * may have written 0 and failed readback, even if unlocked
		 * or another fan's cached manual flag is still set.
		 */
		ret = apple_smc_write_u8(hwmon->smc, hwmon->fan.unlock_key, 1);
		if (ret < 0) {
			/* A posted unlock still needs a verified release. */
			if (ret == -ETIMEDOUT)
				hwmon->fan.unlocked = true;
			else if (!macsmc_hwmon_fans_active(hwmon))
				apple_smc_write_u8(hwmon->smc, hwmon->fan.unlock_key, 0);
			return ret;
		}
		hwmon->fan.unlocked = true;

		timeout = jiffies + msecs_to_jiffies(MACSMC_FAN_MODE_TIMEOUT_MS);
		for (;;) {
			ret = macsmc_hwmon_fan_read_mode(hwmon, fan, &mode);
			if (ret)
				return ret;
			if (mode != MACSMC_FAN_MODE_SYSTEM) {
				/* Leaving system mode need not mean writes are ready. */
				ret = macsmc_hwmon_write_key(hwmon->smc, &fan->mode,
							     MACSMC_FAN_MODE_MANUAL);
				if (ret != -EIO && ret != -EBUSY)
					goto mode_result;
			}
			if (time_after(jiffies, timeout)) {
				if (mode == MACSMC_FAN_MODE_SYSTEM)
					ret = -ETIMEDOUT;
				return ret;
			}
			msleep(MACSMC_FAN_MODE_POLL_MS);
		}
	}

set_manual:
	smc_floor = macsmc_hwmon_fan_read_floor(hwmon, fan);
	ret = macsmc_hwmon_write_key(hwmon->smc, &fan->mode, MACSMC_FAN_MODE_MANUAL);

mode_result:
	/* A timed-out mode write may have applied. The caller must undo it. */
	if (ret < 0 && ret != -ETIMEDOUT)
		return ret;
	fan->manual = true;
	fan->smc_floor = smc_floor;
	hwmon->fan.manual++;
	return ret < 0 ? ret : 0;
}

/*
 * Whether userspace may set this fan's speed: only fans whose device tree
 * node has apple,fan-manual-control, and only with apple,fan-guard-keys. On
 * other fans fanX_target is read-only.
 */
static bool macsmc_hwmon_fan_user_control(const struct macsmc_hwmon_fan *fan)
{
	return fan->mode.macsmc_key && fan->user_control;
}

/*
 * The SMC does no thermal management of a manual fan, so without guard keys
 * nothing would raise a fan that userspace holds low on a hot machine. Kernel
 * requests only ever add cooling and don't need the guard.
 */
static void macsmc_hwmon_fans_init_user_control(struct macsmc_hwmon *hwmon)
{
	bool refused = false;
	u32 i;

	for (i = 0; i < hwmon->fan.count; i++) {
		struct macsmc_hwmon_fan *fan = &hwmon->fan.fans[i];

		fan->user_control = fan->manual_control && hwmon->fan.guard_listed;
		refused |= fan->manual_control && !fan->user_control;
	}
	if (refused)
		dev_info(hwmon->dev, "no apple,fan-guard-keys: fan speeds are read-only\n");
}

/*
 * The guard temperature in millidegrees Celsius: the device tree's limit, or a
 * lower one from fan_guard_c. 0 when the device tree gave none.
 */
static long macsmc_hwmon_guard_limit(const struct macsmc_hwmon *hwmon)
{
	long limit = hwmon->fan.guard_limit;

	if (limit && fan_guard_c && fan_guard_c < limit / 1000)
		limit = fan_guard_c * 1000L;
	return limit;
}

static unsigned long macsmc_hwmon_lease_jiffies(void)
{
	return (unsigned long)clamp(fan_lease_s, MACSMC_FAN_LEASE_MIN_S,
				    MACSMC_FAN_LEASE_MAX_S) * HZ;
}

/* The temperature below which the guard hands its fans back, in millidegrees Celsius. */
static long macsmc_hwmon_guard_release(const struct macsmc_hwmon *hwmon)
{
	return macsmc_hwmon_guard_limit(hwmon) - hwmon->fan.guard_hyst;
}

/*
 * The hottest guard temperature: 0 and *hottest, -ENODEV when the device tree
 * lists guard keys this SMC does not have or gives no limit or hysteresis, and
 * the read error when a guard temperature cannot be read or is implausible.
 * Called with the fan lock held.
 */
static int macsmc_hwmon_guard_hottest(struct macsmc_hwmon *hwmon, long *hottest)
{
	bool found = false;
	int first_err = 0;
	long value;
	u32 i;
	int ret;

	if (!hwmon->fan.guard_count || !hwmon->fan.guard_limit || !hwmon->fan.guard_hyst)
		return -ENODEV;

	*hottest = LONG_MIN;
	for (i = 0; i < hwmon->temp.count; i++) {
		struct macsmc_hwmon_sensor *sensor = &hwmon->temp.sensors[i];

		if (!sensor->guard)
			continue;
		ret = macsmc_hwmon_read_key(hwmon->smc, sensor, 1000, &value);
		if (!ret) {
			/* A powered-down sensor reads a placeholder, not a temperature. */
			if (sensor->has_no_data_below && value < sensor->no_data_below)
				continue;
			if (value < MACSMC_DIE_MIN_MC || value > MACSMC_DIE_MAX_MC)
				ret = -ERANGE;
		}
		if (ret) {
			if (sensor->guard_seen)
				return ret;
			if (!first_err)
				first_err = ret;
			if (hwmon->dev && !sensor->guard_warned) {
				sensor->guard_warned = true;
				dev_info(hwmon->dev,
					 "fan guard key %c%c%c%c unavailable (%d); skipping until valid\n",
					 sensor->macsmc_key >> 24,
					 (sensor->macsmc_key >> 16) & 0xff,
					 (sensor->macsmc_key >> 8) & 0xff,
					 sensor->macsmc_key & 0xff, ret);
			}
			continue;
		}
		sensor->guard_seen = true;
		found = true;
		*hottest = max(*hottest, value);
	}
	if (!found)
		return first_err ? first_err : -ENODATA;
	return 0;
}

/*
 * Whether a fan may be in manual mode now: 0 if so, -EAGAIN when the hottest
 * guard temperature is at the limit, and the error of
 * macsmc_hwmon_guard_hottest() otherwise. Everything but 0 fails closed.
 * Without apple,fan-guard-keys the machine has no guard and this returns 0.
 * Called with the fan lock held.
 */
static int macsmc_hwmon_fan_guard(struct macsmc_hwmon *hwmon)
{
	long hottest;
	int ret;

	if (!hwmon->fan.guard_listed)
		return 0;
	ret = macsmc_hwmon_guard_hottest(hwmon, &hottest);
	if (ret)
		return ret;
	return hottest >= macsmc_hwmon_guard_limit(hwmon) ? -EAGAIN : 0;
}

/* The guard sets the fans the OS may set, and any fan already out of the SMC's loop. */
static bool macsmc_hwmon_fan_guarded(const struct macsmc_hwmon_fan *fan)
{
	return fan->mode.macsmc_key && (fan->manual_control || fan->manual);
}

/*
 * Whether a fan is in manual mode for us, as far as the SMC tells. Firmware can
 * reclaim one on its own, and a pending release may have ended manual mode.
 */
static bool macsmc_hwmon_fan_held(struct macsmc_hwmon *hwmon, struct macsmc_hwmon_fan *fan)
{
	u8 mode;

	if (!fan->manual || fan->release_pending)
		return false;
	return !(fan->mode.info.flags & APPLE_SMC_READABLE) ||
	       macsmc_hwmon_fan_read_mode(hwmon, fan, &mode) ||
	       mode == MACSMC_FAN_MODE_MANUAL;
}

/* One fan to its maximum for the guard. Called with the fan lock held. */
static int macsmc_hwmon_fan_guard_max(struct macsmc_hwmon *hwmon,
				      struct macsmc_hwmon_fan *fan)
{
	u8 mode = MACSMC_FAN_MODE_AUTO;
	long max;
	int ret;

	ret = macsmc_hwmon_read_key(hwmon->smc, &fan->max, 1, &max);
	if (!ret && max <= 0)
		ret = -EIO;
	/* A pending fan may still accept its maximum even if AUTO fails. */
	if (!ret && fan->release_pending && (fan->mode.info.flags & APPLE_SMC_READABLE))
		ret = macsmc_hwmon_fan_read_mode(hwmon, fan, &mode);
	if (!ret && mode != MACSMC_FAN_MODE_MANUAL)
		ret = macsmc_hwmon_fan_manual(hwmon, fan, true);
	if (ret)
		return ret;
	/* The guard takes the fan from userspace, a pending release, or a kernel policy. */
	fan->release_pending = false;
	fan->kernel = false;
	fan->guard_held = true;
	ret = macsmc_hwmon_write_key(hwmon->smc, &fan->set, max);
	return ret < 0 ? ret : 0;
}

/*
 * The guard tripped, or cannot read its temperatures while a fan is out of the
 * SMC's loop: every fan it may set goes to its maximum and stays there until
 * the watch finds the hottest guard temperature below the release temperature.
 * A fan that refuses its maximum is handed back to the SMC rather than left at
 * an earlier target, and tried again on the next tick. Called with the fan lock
 * held.
 */
static void macsmc_hwmon_fans_guard_hold(struct macsmc_hwmon *hwmon, int why)
{
	u32 i;

	if (!hwmon->fan.guard_hot)
		dev_warn(hwmon->dev, "fan guard: %s, every fan at its maximum until below %ld mC\n",
			 why == -EAGAIN ? "guard temperature reached" :
					  "guard temperature unreadable",
			 macsmc_hwmon_guard_release(hwmon));
	hwmon->fan.guard_hot = true;

	for (i = 0; i < hwmon->fan.count; i++) {
		struct macsmc_hwmon_fan *fan = &hwmon->fan.fans[i];
		int ret;

		if (!macsmc_hwmon_fan_guarded(fan))
			continue;
		/* Firmware may have reclaimed a held fan: it ignores the maximum then. */
		if (fan->guard_held && macsmc_hwmon_fan_held(hwmon, fan))
			continue;
		ret = macsmc_hwmon_fan_guard_max(hwmon, fan);
		if (ret) {
			dev_warn_ratelimited(hwmon->dev, "%s: cannot run at its maximum for the guard (%d)\n",
					     fan->label, ret);
			fan->guard_held = false;
			macsmc_hwmon_fan_auto(hwmon, fan);
		}
	}
	schedule_delayed_work(&hwmon->fan.watch, msecs_to_jiffies(MACSMC_FAN_WATCH_MS));
}

static bool macsmc_hwmon_fan_controllable(const struct macsmc_hwmon_fan *fan)
{
	return fan->mode.macsmc_key &&
	       (fan->attrs & (HWMON_F_TARGET | HWMON_F_MIN | HWMON_F_MAX)) ==
	       (HWMON_F_TARGET | HWMON_F_MIN | HWMON_F_MAX);
}

#define MACSMC_FAN_STATES	10

static unsigned int macsmc_fan_thermal_demand(const struct macsmc_hwmon *hwmon)
{
	const struct macsmc_hwmon_fans *fans = &hwmon->fan;
	unsigned int demand = fans->cooling_state * (1000 / MACSMC_FAN_STATES);

	return fans->temp_valid ? min(demand, fans->profile_limit) : demand;
}

/* What the kernel policies ask of a fan now. */
static unsigned int macsmc_hwmon_fan_wanted(const struct macsmc_hwmon *hwmon,
					    const struct macsmc_hwmon_fan *fan)
{
	unsigned int thermal = fan->manual_control ? macsmc_fan_thermal_demand(hwmon) : 0;

	return max(thermal, fan->gpu_permille);
}

/*
 * The demand to apply. It follows the policies up at once, but falls no faster
 * than from full speed to the minimum in ramp_ms. A load that comes and goes
 * within seconds moves the die by 10 to 20 C, and both the GPU governor and the
 * end of the guard's hold would otherwise make the fans follow it.
 */
static unsigned int macsmc_hwmon_fan_demand(struct macsmc_hwmon *hwmon,
					    struct macsmc_hwmon_fan *fan)
{
	unsigned int wanted = macsmc_hwmon_fan_wanted(hwmon, fan);
	unsigned int ramp_ms = hwmon->fan.ramp_ms;

	if (ramp_ms) {
		unsigned int ms = min(jiffies_to_msecs(jiffies - fan->ramp_jiffies), ramp_ms);
		unsigned int fallen = ms * 1000 / ramp_ms;

		if (wanted + fallen < fan->ramp_permille)
			return fan->ramp_permille - fallen;
	}
	fan->ramp_permille = wanted;
	fan->ramp_jiffies = jiffies;
	return wanted;
}

/*
 * Change what the GPU policy asks of a fan. The old request counts until now: a
 * governor holds it for longer than the ramp, and on a machine without a guard
 * nothing calls macsmc_hwmon_fan_demand() meanwhile.
 */
static void macsmc_hwmon_fan_set_gpu(struct macsmc_hwmon *hwmon,
				     struct macsmc_hwmon_fan *fan, unsigned int permille)
{
	if (fan->kernel)
		macsmc_hwmon_fan_demand(hwmon, fan);
	fan->gpu_permille = permille;
}

/*
 * Whether the watch has to go on: a fan is still on its way down, or nothing is
 * asked of it any more and the SMC has not taken it back yet.
 */
static bool macsmc_hwmon_fan_ramping(const struct macsmc_hwmon *hwmon,
				     const struct macsmc_hwmon_fan *fan)
{
	unsigned int wanted = macsmc_hwmon_fan_wanted(hwmon, fan);

	return fan->kernel && (!wanted || fan->ramp_permille > wanted);
}

/* Called under fan.lock, only after resolving leases and guard ownership. */
static int macsmc_hwmon_fan_apply(struct macsmc_hwmon *hwmon,
				   struct macsmc_hwmon_fan *fan, unsigned int step)
{
	long min, max, now, target, thermal;
	unsigned int demand;
	int ret;

	/* The ramp lowers a fan that is still ours. It takes none back. */
	if (!macsmc_hwmon_fan_wanted(hwmon, fan) && !macsmc_hwmon_fan_held(hwmon, fan))
		fan->ramp_permille = 0;
	demand = macsmc_hwmon_fan_demand(hwmon, fan);
	if (!demand)
		return macsmc_hwmon_fan_set_auto(hwmon, fan);

	ret = macsmc_hwmon_read_key(hwmon->smc, &fan->min, 1, &min);
	if (!ret)
		ret = macsmc_hwmon_read_key(hwmon->smc, &fan->max, 1, &max);
	if (!ret && (min <= 0 || max < min))
		ret = -EIO;
	if (ret)
		return ret;

	/* Verify live mode before suppressing a write after firmware reclaim. */
	ret = macsmc_hwmon_fan_manual(hwmon, fan, hwmon->fan.cooling_state != 0);
	if (!ret) {
		long floor = clamp(fan->smc_floor, 0L, max);

		thermal = min + (max - min) * macsmc_fan_thermal_demand(hwmon) / 1000;
		target = clamp(max_t(long, min + (max - min) * demand / 1000, floor),
			       min, max);
		if (fan->kernel &&
		    !macsmc_hwmon_read_key(hwmon->smc, &fan->set, 1, &now) &&
		    (now == target ||
		     (abs(now - target) < (long)step &&
		      now >= max(thermal, floor))))
			return target;
		fan->kernel = true;
		fan->guard_held = false;
		ret = macsmc_hwmon_write_key(hwmon->smc, &fan->set, target);
	}
	if (ret < 0) {
		dev_warn_ratelimited(hwmon->dev, "%s: kernel fan request refused (%d)\n",
				     fan->label, ret);
		macsmc_hwmon_fan_auto(hwmon, fan);
		return ret;
	}
	return target;
}

/* Resume outstanding cooling directly, without cycling the global unlock. */
static void macsmc_hwmon_fans_guard_release(struct macsmc_hwmon *hwmon, long hottest)
{
	bool held = false;
	u32 i;

	for (i = 0; i < hwmon->fan.count; i++) {
		struct macsmc_hwmon_fan *fan = &hwmon->fan.fans[i];

		if (!fan->guard_held && !fan->release_pending)
			continue;
		if (fan->guard_held && hwmon->fan.ramp_ms) {
			fan->ramp_permille = 1000;
			fan->ramp_jiffies = jiffies;
		}
		if (macsmc_hwmon_fan_apply(hwmon, fan, 0) < 0) {
			dev_warn_ratelimited(hwmon->dev, "%s: cannot hand back to the SMC, retrying\n",
					     fan->label);
			held = true;
		}
	}
	if (hwmon->fan.unlocked && !macsmc_hwmon_fans_active(hwmon))
		held = macsmc_hwmon_fans_relock(hwmon) != 0;
	if (held) {
		schedule_delayed_work(&hwmon->fan.watch, msecs_to_jiffies(MACSMC_FAN_WATCH_MS));
		return;
	}
	hwmon->fan.guard_hot = false;
	dev_info(hwmon->dev, "fan guard released at %ld mC\n", hottest);
	if (hwmon->fan.manual || hwmon->fan.cooling_state)
		macsmc_hwmon_fans_retry(hwmon);
}

/*
 * Run potentially slow mode changes outside thermal core locks. Keep watching
 * even at a steady state: the governor only signals changes, and the SMC may
 * reclaim a fan or a previously accepted target may need retrying.
 */
static void macsmc_hwmon_fans_watch(struct work_struct *work)
{
	struct macsmc_hwmon *hwmon = container_of(to_delayed_work(work),
						  struct macsmc_hwmon, fan.watch);
	bool retry = false;
	long hottest;
	int unsafe;
	u32 i;

	guard(mutex)(&hwmon->fan.lock);

	if (hwmon->fan.stopped)
		return;

	/* A manual request that takes effect late must not leave a fan behind. */
	for (i = 0; i < hwmon->fan.count; i++) {
		struct macsmc_hwmon_fan *fan = &hwmon->fan.fans[i];

		if (fan->manual || !fan->late || time_after(jiffies, fan->late_until))
			continue;
		/* If this fails, the fan is ours again and retried like any other. */
		macsmc_hwmon_fan_set_auto(hwmon, fan);
		macsmc_hwmon_fans_retry(hwmon);
	}

	if (hwmon->fan.guard_hot) {
		unsafe = macsmc_hwmon_guard_hottest(hwmon, &hottest);
		if (!unsafe && hottest < macsmc_hwmon_guard_release(hwmon))
			macsmc_hwmon_fans_guard_release(hwmon, hottest);
		else
			/* Still hot or unreadable: keep every fan at its maximum. */
			macsmc_hwmon_fans_guard_hold(hwmon, unsafe ? unsafe : -EAGAIN);
		return;
	}

	if (hwmon->fan.manual || hwmon->fan.cooling_state) {
		unsafe = macsmc_hwmon_fan_guard(hwmon);
		if (unsafe) {
			if (unsafe == -EAGAIN || hwmon->fan.manual)
				macsmc_hwmon_fans_guard_hold(hwmon, unsafe);
			else
				macsmc_hwmon_fans_retry(hwmon);
			return;
		}
	}

	for (i = 0; i < hwmon->fan.count; i++) {
		struct macsmc_hwmon_fan *fan = &hwmon->fan.fans[i];

		if (fan->manual && !fan->kernel && !fan->release_pending &&
		    !time_after(jiffies, fan->lease_until)) {
			retry = true;
			continue;
		}
		if (!fan->manual && !macsmc_hwmon_fan_wanted(hwmon, fan))
			continue;
		if (macsmc_hwmon_fan_apply(hwmon, fan, fan->gpu_permille ? fan->gpu_step : 0) < 0 ||
		    macsmc_hwmon_fan_ramping(hwmon, fan))
			retry = true;
	}

	/* Retry a global release even after all individual writes succeeded. */
	if (hwmon->fan.unlocked && !macsmc_hwmon_fans_active(hwmon) &&
	    macsmc_hwmon_fans_relock(hwmon))
		retry = true;
	if (retry || hwmon->fan.cooling_state ||
	    (hwmon->fan.guard_listed && hwmon->fan.manual))
		macsmc_hwmon_fans_retry(hwmon);
}

static int macsmc_hwmon_set_fan(struct macsmc_hwmon *hwmon, int channel, long val)
{
	struct macsmc_hwmon_fan *fan = &hwmon->fan.fans[channel];
	long min, max;
	int ret;

	if (!macsmc_hwmon_fan_user_control(fan))
		return -EOPNOTSUPP;
	if (val < 0)
		return -EINVAL;

	guard(mutex)(&hwmon->fan.lock);

	/* While the guard holds the fans at their maximum, only it hands them back. */
	if (hwmon->fan.guard_hot)
		return -EAGAIN;
	if (!val && !macsmc_hwmon_fan_wanted(hwmon, fan))
		return macsmc_hwmon_fan_auto(hwmon, fan);
	if (hwmon->fan.stopped)
		return -EBUSY;

	/*
	 * No new manual target while hot: the guard runs every fan at its
	 * maximum instead. None the guard cannot vouch for either; if a fan is
	 * already out of the SMC's loop then, the guard holds the fans too.
	 */
	ret = macsmc_hwmon_fan_guard(hwmon);
	if (ret == -EAGAIN || (ret && ret != -ENODEV && hwmon->fan.manual)) {
		macsmc_hwmon_fans_guard_hold(hwmon, ret);
		return ret;
	}
	if (ret)
		return ret;

	if (!val) {
		fan->lease_until = jiffies - 1;
		ret = macsmc_hwmon_fan_apply(hwmon, fan, 0);
		if (ret < 0)
			macsmc_hwmon_fans_retry(hwmon);
		return min(ret, 0);
	}

	/* The SMC does no sanity checks on requested fan speeds. */
	ret = macsmc_hwmon_read_key(hwmon->smc, &fan->min, 1, &min);
	if (!ret)
		ret = macsmc_hwmon_read_key(hwmon->smc, &fan->max, 1, &max);
	if (!ret && (min <= 0 || max < min))
		ret = -EIO;
	if (!ret)
		ret = macsmc_hwmon_fan_manual(hwmon, fan, true);
	if (!ret) {
		/* Userspace takes the fan over from a kernel policy, and its ramp ends. */
		fan->kernel = false;
		fan->ramp_permille = 0;
		ret = macsmc_hwmon_write_key(hwmon->smc, &fan->set, clamp(val, min, max));
		if (ret >= 0) {
			fan->lease_until = jiffies + macsmc_hwmon_lease_jiffies();
			schedule_delayed_work(&hwmon->fan.watch,
					      msecs_to_jiffies(MACSMC_FAN_WATCH_MS));
			return 0;
		}
	}
	macsmc_hwmon_fan_auto(hwmon, fan);

	return ret;
}

static int __macsmc_hwmon_fans_request(struct device *dev, unsigned int permille,
				       unsigned int min_step_rpm, bool manual_only)
{
	struct macsmc_hwmon *hwmon = dev_get_drvdata(dev);
	long first = permille ? -ENODEV : 0;
	int ret = 0;
	u32 i;

	if (!hwmon)
		return -ENODEV;
	permille = min(permille, 1000U);

	guard(mutex)(&hwmon->fan.lock);

	/* Even while hot: the guard hands the fans back to what is still requested. */
	for (i = 0; !permille && i < hwmon->fan.count; i++)
		if (!manual_only || hwmon->fan.fans[i].manual_control)
			macsmc_hwmon_fan_set_gpu(hwmon, &hwmon->fan.fans[i], 0);

	if (hwmon->fan.guard_hot)
		return permille ? -ENODEV : 0;
	if (permille && hwmon->fan.stopped)
		return -EBUSY;

	for (i = 0; i < hwmon->fan.count; i++) {
		struct macsmc_hwmon_fan *fan = &hwmon->fan.fans[i];
		int err;

		if (!macsmc_hwmon_fan_controllable(fan))
			continue;
		if (manual_only && !fan->manual_control)
			continue;

		if (hwmon->fan.guard_hot || (fan->manual && !fan->kernel))
			continue;

		macsmc_hwmon_fan_set_gpu(hwmon, fan, permille);
		fan->gpu_step = min_step_rpm;
		err = macsmc_hwmon_fan_apply(hwmon, fan, min_step_rpm);
		if (err < 0) {
			fan->gpu_permille = 0;
			if (!permille && err == -EBUSY)
				macsmc_hwmon_fan_pending(fan);
			if (fan->release_pending || hwmon->fan.cooling_state ||
			    macsmc_hwmon_fan_ramping(hwmon, fan))
				macsmc_hwmon_fans_retry(hwmon);
			if (!ret)
				ret = err;
		} else {
			if (first < 0)
				first = err;
			if (macsmc_hwmon_fan_ramping(hwmon, fan))
				macsmc_hwmon_fans_retry(hwmon);
		}
	}

	if (hwmon->fan.guard_listed && hwmon->fan.manual)
		macsmc_hwmon_fans_retry(hwmon);

	if (!permille && hwmon->fan.unlocked && !hwmon->fan.manual) {
		int err = macsmc_hwmon_fans_relock(hwmon);

		if (err)
			macsmc_hwmon_fans_retry(hwmon);
		if (err && !ret)
			ret = err;
	}

	return ret ? ret : first;
}

/**
 * macsmc_hwmon_fans_request() - set the fans for a kernel thermal policy
 * @dev: the bound macsmc-hwmon device; the caller holds its device lock
 * @permille: each fan's target as a share of its minimum-to-maximum range;
 *	0 hands the fans this interface set back to the SMC, once they have
 *	slowed down to their minimum (MACSMC_FAN_RAMP_DOWN_MS)
 * @min_step_rpm: a fan already set by this interface whose target is closer
 *	than this to the new one keeps its target
 *
 * The fans go through the same manual mode as a userspace request, so the
 * mode key has one owner: fans userspace holds are left alone, and every fan
 * returns to the SMC at suspend, shutdown and unbind. Only fans whose device
 * tree node names their mode, target, minimum and maximum keys take part.
 *
 * Return: the first such fan's target in rpm for a non-zero @permille, or 0
 * when @permille is 0 (even when no fan is kernel-owned); -ENODEV if @dev is
 * unbound or for a non-zero @permille without such a fan; -EBUSY while
 * stopped for a non-zero @permille; or the first error.
 */
int macsmc_hwmon_fans_request(struct device *dev, unsigned int permille,
			      unsigned int min_step_rpm)
{
	return __macsmc_hwmon_fans_request(dev, permille, min_step_rpm, false);
}
EXPORT_SYMBOL_GPL(macsmc_hwmon_fans_request);

/**
 * macsmc_hwmon_fans_request_manual() - set DT-manual fans for a kernel policy
 * @dev: the bound macsmc-hwmon device; the caller holds its device lock
 * @permille: each fan's target as a share of its minimum-to-maximum range;
 *	0 hands the fans this interface set back to the SMC, once they have
 *	slowed down to their minimum (MACSMC_FAN_RAMP_DOWN_MS)
 * @min_step_rpm: minimum delta before updating an already kernel-owned target
 *
 * Like macsmc_hwmon_fans_request(), but only drives fans whose device tree
 * node carries apple,fan-manual-control. Fans without apple,fan-manual-control
 * are left alone.
 */
int macsmc_hwmon_fans_request_manual(struct device *dev, unsigned int permille,
				     unsigned int min_step_rpm)
{
	return __macsmc_hwmon_fans_request(dev, permille, min_step_rpm, true);
}
EXPORT_SYMBOL_GPL(macsmc_hwmon_fans_request_manual);

static bool macsmc_hwmon_fan_settable(const struct device_node *fan)
{
	return of_property_present(fan, "apple,fan-mode") &&
	       of_property_present(fan, "apple,fan-target") &&
	       of_property_present(fan, "apple,fan-minimum") &&
	       of_property_present(fan, "apple,fan-maximum");
}

/*
 * Parse the DT-supplied hotspot fan-assistance thresholds for macsmc_soc_die:
 * a single key in apple,soc-die-keys plus valid trigger temperature,
 * hysteresis, and hold duration.
 */
static bool macsmc_hwmon_parse_fan_assist(const struct device_node *np,
					  struct macsmc_hwmon_fan_assist *policy)
{
	u32 trip, hyst, hold_ms;

	if (!np || of_property_count_strings(np, "apple,soc-die-keys") != 1)
		return false;
	if (of_property_read_u32(np, "apple,soc-die-fan-trip-millicelsius", &trip) ||
	    of_property_read_u32(np, "apple,soc-die-fan-hysteresis-millicelsius", &hyst) ||
	    of_property_read_u32(np, "apple,soc-die-fan-hold-ms", &hold_ms))
		return false;
	if (!trip || trip > MACSMC_DIE_MAX_MC || !hyst || hyst >= trip || !hold_ms)
		return false;

	if (policy) {
		policy->trigger_mc = (int)trip;
		policy->release_mc = (int)(trip - hyst);
		policy->hold_ms = hold_ms;
	}
	return true;
}

/*
 * Parse the DT-supplied SoC die limits for macsmc_soc_die: the temperature
 * from which power consumers shed performance (passive trip) and the one at
 * which they hold their lowest state (hot trip). Both are required, and the
 * hot trip must lie above the passive one.
 */
static bool macsmc_hwmon_parse_die_limits(const struct device_node *np,
					  int *passive_mc, int *hot_mc)
{
	u32 passive, hot;

	if (!np ||
	    of_property_read_u32(np, "apple,soc-die-passive-millicelsius", &passive) ||
	    of_property_read_u32(np, "apple,soc-die-hot-millicelsius", &hot))
		return false;
	if (!passive || hot <= passive || hot > MACSMC_DIE_MAX_MC)
		return false;

	*passive_mc = (int)passive;
	*hot_mc = (int)hot;
	return true;
}

static bool macsmc_hwmon_node_hotspot_assist(const struct device_node *np,
					     struct macsmc_hwmon_fan_assist *policy)
{
	if (!macsmc_hwmon_parse_fan_assist(np, policy))
		return false;
	for_each_child_of_node_with_prefix(np, child, "fan-") {
		if (of_property_read_bool(child, "apple,fan-manual-control") &&
		    macsmc_hwmon_fan_settable(child))
			return true;
	}
	return false;
}

static bool macsmc_hwmon_node_path_available(const struct device_node *np)
{
	struct device_node *node = of_node_get((struct device_node *)np);

	while (node) {
		struct device_node *parent;

		if (!of_device_is_available(node)) {
			of_node_put(node);
			return false;
		}
		parent = of_get_parent(node);
		of_node_put(node);
		node = parent;
	}
	return true;
}

/**
 * macsmc_hwmon_hotspot_assist_available() - whether the DT configures hotspot fan assistance
 *
 * Scans available apple,smc-hwmon nodes (with all parents available) for one
 * describing a single SoC die key, valid hotspot fan-assistance trip
 * thresholds and hold duration, and at least one settable fan with
 * apple,fan-manual-control.
 */
bool macsmc_hwmon_hotspot_assist_available(void)
{
	struct device_node *np;

	for_each_compatible_node(np, NULL, "apple,smc-hwmon") {
		if (macsmc_hwmon_node_path_available(np) &&
		    macsmc_hwmon_node_hotspot_assist(np, NULL)) {
			of_node_put(np);
			return true;
		}
	}
	return false;
}
EXPORT_SYMBOL_GPL(macsmc_hwmon_hotspot_assist_available);

/**
 * macsmc_hwmon_hotspot_assist_policy() - read hotspot fan-assistance policy from @dev
 * @dev: the bound macsmc-hwmon device; the caller holds its device lock
 * @policy: optional destination for trigger/release temperatures and hold time
 *
 * Return: 0 if @dev has a single present SoC die sensor, DT-supplied active
 * trip thresholds and hold time, and at least one probed fan with
 * apple,fan-manual-control; -ENODEV otherwise.
 */
int macsmc_hwmon_hotspot_assist_policy(struct device *dev,
				       struct macsmc_hwmon_fan_assist *policy)
{
	struct macsmc_hwmon *hwmon = dev_get_drvdata(dev);
	bool has_manual = false;
	u32 i;

	if (!hwmon || !hwmon->fan_assist_valid)
		return -ENODEV;
	for (i = 0; i < hwmon->fan.count; i++) {
		const struct macsmc_hwmon_fan *fan = &hwmon->fan.fans[i];

		if (fan->manual_control && macsmc_hwmon_fan_controllable(fan)) {
			has_manual = true;
			break;
		}
	}
	if (!has_manual)
		return -ENODEV;
	if (policy)
		*policy = hwmon->fan_assist;
	return 0;
}
EXPORT_SYMBOL_GPL(macsmc_hwmon_hotspot_assist_policy);

static int macsmc_hwmon_write_fan(struct device *dev, u32 attr, int channel,
				  long val)
{
	struct macsmc_hwmon *hwmon = dev_get_drvdata(dev);
	int ret;

	/*
	 * Unlocking or releasing system fan control polls the SMC for up to
	 * MACSMC_FAN_MODE_TIMEOUT_MS. Drop the chip-wide hwmon lock so thermal
	 * zones and sensor reads are not stalled while waiting on the SMC;
	 * hwmon->fan.lock and smc->mutex serialize fan state and SMC accesses.
	 */
	hwmon_unlock(dev);
	ret = macsmc_hwmon_set_fan(hwmon, channel, val);
	hwmon_lock(dev);

	return ret;
}

/* Hand every manual fan back to the firmware. */
static int macsmc_hwmon_fans_restore(struct macsmc_hwmon *hwmon)
{
	int ret = 0;
	u32 i;

	guard(mutex)(&hwmon->fan.lock);
	for (i = 0; i < hwmon->fan.count; i++) {
		struct macsmc_hwmon_fan *fan = &hwmon->fan.fans[i];
		int err = macsmc_hwmon_fan_set_auto(hwmon, fan);

		if (!err)
			continue;
		macsmc_hwmon_fan_pending(fan);
		if (!ret)
			ret = err;
	}
	hwmon->fan.guard_hot = false;
	if (hwmon->fan.unlocked)
		return macsmc_hwmon_fans_relock(hwmon);

	return ret;
}

static int macsmc_hwmon_fans_stop(struct macsmc_hwmon *hwmon)
{
	scoped_guard(mutex, &hwmon->fan.lock) {
		hwmon->fan.stopped = true;
		hwmon->fan.cooling_state = 0;
		for (u32 i = 0; i < hwmon->fan.count; i++)
			hwmon->fan.fans[i].gpu_permille = 0;
	}
	/* Not under the lock: the watch takes it. Stopped keeps it from rearming. */
	cancel_delayed_work_sync(&hwmon->fan.watch);
	return macsmc_hwmon_fans_restore(hwmon);
}

static void macsmc_hwmon_fans_restore_action(void *data)
{
	macsmc_hwmon_fans_stop(data);
}

/*
 * A partial maximum can hide the hottest member. Require every sample,
 * including on the first read, without changing the thermal zone's history.
 */
static int macsmc_hwmon_read_group(struct apple_smc *smc,
				   const struct macsmc_hwmon_die_group *group, long *val)
{
	long hottest = LONG_MIN;
	unsigned int i;

	for (i = 0; i < group->count; i++) {
		struct macsmc_hwmon_sensor *sensor = group->members[i];
		long value;
		int ret;

		ret = macsmc_hwmon_read_key(smc, sensor, 1000, &value);
		if (ret)
			return ret;
		if (sensor->has_no_data_below && value < sensor->no_data_below)
			return -ENODATA;
		if (value < MACSMC_DIE_MIN_MC || value > MACSMC_DIE_MAX_MC)
			return -ERANGE;
		hottest = max(hottest, value);
	}

	*val = hottest;
	return 0;
}

static int macsmc_hwmon_read(struct device *dev, enum hwmon_sensor_types type,
			     u32 attr, int channel, long *val)
{
	struct macsmc_hwmon *hwmon = dev_get_drvdata(dev);
	int ret = 0;

	switch (type) {
	case hwmon_temp: {
		struct macsmc_hwmon_sensor *sensor;

		if (channel >= hwmon->temp.count) {
			channel -= hwmon->temp.count;
			if (channel >= hwmon->group_count || attr != hwmon_temp_input)
				return -EOPNOTSUPP;
			return macsmc_hwmon_read_group(hwmon->smc, &hwmon->groups[channel], val);
		}
		sensor = &hwmon->temp.sensors[channel];

		if (attr == hwmon_temp_crit) {
			/* The guard limit, on the guard channels only (see is_visible). */
			*val = macsmc_hwmon_guard_limit(hwmon);
			return 0;
		}
		if (attr == hwmon_temp_crit_hyst) {
			/* Where the guard hands the fans back after a hold. */
			*val = macsmc_hwmon_guard_release(hwmon);
			return 0;
		}
		ret = macsmc_hwmon_read_key(hwmon->smc, sensor, 1000, val);
		/* A powered-down sensor's placeholder is not a temperature. */
		if (!ret && sensor->has_no_data_below && *val < sensor->no_data_below)
			ret = -ENODATA;
		break;
	}
	case hwmon_in:
		ret = macsmc_hwmon_read_key(hwmon->smc,
					    &hwmon->volt.sensors[channel], 1000, val);
		break;
	case hwmon_curr:
		ret = macsmc_hwmon_read_key(hwmon->smc,
					    &hwmon->curr.sensors[channel], 1000, val);
		break;
	case hwmon_power:
		/* SMC returns power in Watts with acceptable precision to scale to uW */
		ret = macsmc_hwmon_read_key(hwmon->smc,
					    &hwmon->power.sensors[channel],
					    1000000, val);
		break;
	case hwmon_fan:
		ret = macsmc_hwmon_read_fan(hwmon, attr, channel, val);
		break;
	default:
		return -EOPNOTSUPP;
	}

	return ret;
}

static int macsmc_hwmon_write(struct device *dev, enum hwmon_sensor_types type,
			      u32 attr, int channel, long val)
{
	switch (type) {
	case hwmon_fan:
		return macsmc_hwmon_write_fan(dev, attr, channel, val);
	default:
		return -EOPNOTSUPP;
	}
}

static umode_t macsmc_hwmon_fan_is_visible(const struct macsmc_hwmon_fan *fan,
					   u32 attr)
{
	if (fan->attrs & BIT(attr)) {
		if (attr == hwmon_fan_target && macsmc_hwmon_fan_user_control(fan))
			return 0644;

		return 0444;
	}

	return 0;
}

static umode_t macsmc_hwmon_is_visible(const void *data,
				       enum hwmon_sensor_types type, u32 attr,
				       int channel)
{
	const struct macsmc_hwmon *hwmon = data;
	struct macsmc_hwmon_sensor *sensor;

	switch (type) {
	case hwmon_in:
		sensor = &hwmon->volt.sensors[channel];
		break;
	case hwmon_curr:
		sensor = &hwmon->curr.sensors[channel];
		break;
	case hwmon_power:
		sensor = &hwmon->power.sensors[channel];
		break;
	case hwmon_temp:
		if (channel >= hwmon->temp.count + hwmon->group_count)
			return 0;
		if (channel >= hwmon->temp.count)
			return attr == hwmon_temp_input || attr == hwmon_temp_label ? 0444 : 0;
		sensor = &hwmon->temp.sensors[channel];
		break;
	case hwmon_fan:
		return macsmc_hwmon_fan_is_visible(&hwmon->fan.fans[channel], attr);
	default:
		return 0;
	}

	/* A sensor without a key could not be set up; see macsmc_hwmon_add_temp_channel(). */
	if (!sensor->macsmc_key)
		return 0;

	/* Sensors only register ro attributes */
	if (sensor->attrs & BIT(attr))
		return 0444;

	return 0;
}

static const struct hwmon_ops macsmc_hwmon_ops = {
	.is_visible = macsmc_hwmon_is_visible,
	.read = macsmc_hwmon_read,
	.read_string = macsmc_hwmon_read_label,
	.write = macsmc_hwmon_write,
};

/*
 * Get the key metadata, including key data type, from the SMC.
 */
static int macsmc_hwmon_parse_key(struct device *dev, struct apple_smc *smc,
				  struct macsmc_hwmon_sensor *sensor,
				  const char *key)
{
	int ret;

	ret = apple_smc_get_key_info(smc, _SMC_KEY(key), &sensor->info);
	if (ret) {
		dev_dbg(dev, "Failed to retrieve key info for %s\n", key);
		return ret;
	}

	sensor->macsmc_key = _SMC_KEY(key);

	return 0;
}

/*
 * A sensor is a single key-value pair as made available by the SMC.
 * The devicetree gives us the SMC key ID and a friendly name where the
 * purpose of the sensor is known.
 */
static int macsmc_hwmon_create_sensor(struct device *dev, struct apple_smc *smc,
				      struct device_node *sensor_node,
				      struct macsmc_hwmon_sensor *sensor)
{
	const char *key, *label;
	int ret;

	ret = of_property_read_string(sensor_node, "apple,key-id", &key);
	if (ret) {
		dev_dbg(dev, "Could not find apple,key-id in sensor node\n");
		return ret;
	}

	ret = macsmc_hwmon_parse_key(dev, smc, sensor, key);
	if (ret)
		return ret;

	/*
	 * macsmc_hwmon_read_key() decodes only these two types, so a key of any
	 * other type, or one the SMC does not let us read, could only ever
	 * return an error: do not set up a channel for it.
	 */
	if (!(sensor->info.flags & APPLE_SMC_READABLE))
		return -EACCES;

	switch (sensor->info.type_code) {
	case __SMC_KEY('f', 'l', 't', ' '):
		if (sensor->info.size != sizeof(u32))
			return -EINVAL;
		break;
	case __SMC_KEY('i', 'o', 'f', 't'):
		if (sensor->info.size != sizeof(u64))
			return -EINVAL;
		break;
	default:
		return -EOPNOTSUPP;
	}

	ret = of_property_read_string(sensor_node, "label", &label);
	if (ret)
		dev_dbg(dev, "No label found for sensor %s\n", key);
	else
		strscpy_pad(sensor->label, label, sizeof(sensor->label));

	sensor->has_no_data_below =
		!of_property_read_s32(sensor_node, "apple,no-data-below-millicelsius",
				      &sensor->no_data_below);

	return 0;
}

/*
 * A SoC die temperature sensor: a readable float temperature key, labelled
 * "SoC die <key>".
 */
/* The temperature channel set up so far for @key, if any. */
static struct macsmc_hwmon_sensor *macsmc_hwmon_find_temp(struct macsmc_hwmon *hwmon,
							  smc_key key)
{
	u32 i;

	for (i = 0; i < hwmon->temp.count; i++)
		if (hwmon->temp.sensors[i].macsmc_key == key)
			return &hwmon->temp.sensors[i];
	return NULL;
}

static int macsmc_hwmon_create_die_sensor(struct macsmc_hwmon *hwmon, const char *key,
					  struct macsmc_hwmon_sensor *sensor)
{
	int ret;

	ret = macsmc_hwmon_parse_key(hwmon->dev, hwmon->smc, sensor, key);
	if (ret)
		return ret;
	if (!(sensor->info.flags & APPLE_SMC_READABLE) ||
	    sensor->info.type_code != __SMC_KEY('f', 'l', 't', ' ') ||
	    sensor->info.size != sizeof(u32)) {
		dev_info(hwmon->dev, "SoC die key %s is not a readable float; ignored\n", key);
		return -EINVAL;
	}
	snprintf(sensor->label, sizeof(sensor->label), "SoC die %s", key);
	sensor->attrs = HWMON_T_INPUT | HWMON_T_LABEL;
	sensor->die = true;
	return 0;
}

static int macsmc_hwmon_create_pressure(struct macsmc_hwmon *hwmon,
					struct device_node *hwmon_node)
{
	struct macsmc_hwmon_sensor pressure = {};
	const char *key;
	s32 val;
	int ret;

	ret = of_property_read_string(hwmon_node, "apple,thermal-pressure-key",
				      &key);
	if (ret == -EINVAL)
		return 0;
	if (ret)
		return ret;

	ret = macsmc_hwmon_parse_key(hwmon->dev, hwmon->smc, &pressure, key);
	if (ret)
		goto invalid;

	if (pressure.info.size != sizeof(s32) ||
	    pressure.info.type_code != __SMC_KEY('s', 'i', '3', '2') ||
	    !(pressure.info.flags & APPLE_SMC_READABLE)) {
		ret = -EINVAL;
		goto invalid;
	}

	ret = apple_smc_read_s32(hwmon->smc, pressure.macsmc_key, &val);
	if (ret)
		goto invalid;

	hwmon->pressure = pressure;
	return 0;

invalid:
	dev_warn(hwmon->dev, "Ignoring invalid thermal pressure key %s (%d)\n",
		 key, ret);
	return 0;
}

/*
 * Account for the temperature sensor just set up at the end of @temp.
 *
 * Thermal zones refer to a temperature channel by the index of its node
 * among the temperature-* nodes, so every node takes a channel. A sensor
 * that could not be set up keeps its channel with no key, which hides it:
 * hwmon creates no attributes and no thermal sensor for it, and only the
 * zones that use it fail to register, instead of every later channel
 * moving onto the wrong sensor.
 */
static void macsmc_hwmon_add_temp_channel(struct macsmc_hwmon_sensors *temp,
					  int create_ret)
{
	struct macsmc_hwmon_sensor *sensor = &temp->sensors[temp->count++];

	if (create_ret)
		memset(sensor, 0, sizeof(*sensor));

	/* A zero entry would end the list of channels here. */
	sensor->attrs = HWMON_T_INPUT;
	if (*sensor->label)
		sensor->attrs |= HWMON_T_LABEL;
}

static void macsmc_hwmon_label_discovered_temperatures(struct macsmc_hwmon *hwmon)
{
	struct device_node *np = hwmon->dev->of_node;
	struct macsmc_hwmon_sensor *sensor;
	const struct property *prop;
	const char *entry, *label;

	if (of_property_count_strings(np, "apple,temperature-labels") <= 0)
		return;

	of_property_for_each_string(np, "apple,temperature-labels", prop, entry) {
		label = strchr(entry, ':');
		if (!label || label - entry != 4)
			continue;
		label++;
		if (!*label || strlen(label) >= MAX_LABEL_LENGTH)
			continue;

		sensor = macsmc_hwmon_find_temp(hwmon, _SMC_KEY(entry));
		if (sensor)
			strscpy(sensor->label, label, sizeof(sensor->label));
	}
}

/* Discover reporting-only temperatures without a board-specific key table. */
static int macsmc_hwmon_discover_temperatures(struct macsmc_hwmon *hwmon)
{
	struct apple_smc *smc = hwmon->smc;
	struct macsmc_hwmon_sensor *sensor;
	struct apple_smc_key_info info;
	smc_key key, previous = 0;
	u32 i, lo, hi;
	int ret;

	if (!of_property_read_bool(hwmon->dev->of_node, "apple,discover-temperatures"))
		return 0;

	/* Dynamic channel numbers must not replace DT-described channels. */
	if (hwmon->temp.count)
		return -EINVAL;

	/* Bound both allocation and mailbox transactions for invalid firmware data. */
	if (!smc->key_count || smc->key_count > U16_MAX)
		return -EINVAL;

	ret = of_property_count_strings(hwmon->dev->of_node, "apple,soc-die-keys");
	hwmon->die_listed = ret > 0 ? ret : 0;

	hwmon->temp.sensors = devm_kcalloc(hwmon->dev, smc->key_count,
					   sizeof(*sensor), GFP_KERNEL);
	if (!hwmon->temp.sensors)
		return -ENOMEM;

	/*
	 * SMC key tables are strictly sorted by FourCC; binary-search for the
	 * first key with leading byte >= 'T' instead of reading every earlier
	 * key synchronously over the SMC mailbox.
	 */
	lo = 0;
	hi = smc->key_count;
	while (lo < hi) {
		u32 mid = lo + (hi - lo) / 2;

		ret = apple_smc_get_key_by_index(smc, mid, &key);
		if (ret < 0)
			return ret;
		if ((key >> 24) < 'T')
			lo = mid + 1;
		else
			hi = mid;
	}

	if (lo > 0) {
		ret = apple_smc_get_key_by_index(smc, lo - 1, &previous);
		if (ret < 0)
			return ret;
		if ((previous >> 24) >= 'T')
			return -EINVAL;
	}

	for (i = lo; i < smc->key_count; i++) {
		ret = apple_smc_get_key_by_index(smc, i, &key);
		if (ret < 0)
			return ret;
		/* SMC key tables are strictly ordered; reject duplicates as well. */
		if ((i > lo || lo > 0) && key <= previous)
			return -EINVAL;
		previous = key;
		if ((key >> 24) < 'T')
			return -EINVAL;
		if ((key >> 24) > 'T')
			break;

		ret = apple_smc_get_key_info(smc, key, &info);
		if (ret < 0)
			return ret;
		if (!(info.flags & APPLE_SMC_READABLE) ||
		    (info.flags & APPLE_SMC_FUNCTION) ||
		    info.type_code != __SMC_KEY('f', 'l', 't', ' ') || info.size != 4)
			continue;

		sensor = &hwmon->temp.sensors[hwmon->temp.count++];
		sensor->macsmc_key = key;
		sensor->info = info;
		sensor->attrs = HWMON_T_INPUT | HWMON_T_LABEL;
		/* Key identity only: do not invent locations or calibration. */
		snprintf(sensor->label, sizeof(sensor->label), "%c%c%c%c",
			 key >> 24, (key >> 16) & 0xff, (key >> 8) & 0xff, key & 0xff);
		/* A listed SoC die key keeps its discovered channel and joins the die zone. */
		if (of_property_match_string(hwmon->dev->of_node, "apple,soc-die-keys",
					     sensor->label) >= 0) {
			sensor->die = true;
			hwmon->die_count++;
		}
	}

	macsmc_hwmon_label_discovered_temperatures(hwmon);

	return 0;
}

/*
 * apple,fan-guard-keys: temperature channels (discovered or described) watched
 * while a fan is in manual mode. Keys this SMC lacks are skipped; if the
 * property is there and none is left, manual control is refused (fail closed).
 */
static void macsmc_hwmon_parse_guard_keys(struct macsmc_hwmon *hwmon)
{
	struct device_node *np = hwmon->dev->of_node;
	int i, n = of_property_count_strings(np, "apple,fan-guard-keys");

	if (n <= 0)
		return;
	hwmon->fan.guard_listed = true;
	if (of_property_read_u32(np, "apple,fan-guard-millicelsius", &hwmon->fan.guard_limit) ||
	    !hwmon->fan.guard_limit) {
		hwmon->fan.guard_limit = 0;
		dev_warn(hwmon->dev, "apple,fan-guard-millicelsius is missing: manual fan control is refused\n");
	}
	if (hwmon->fan.guard_limit &&
	    (of_property_read_u32(np, "apple,fan-guard-hysteresis-millicelsius",
				  &hwmon->fan.guard_hyst) ||
	     !hwmon->fan.guard_hyst || hwmon->fan.guard_hyst >= hwmon->fan.guard_limit)) {
		hwmon->fan.guard_hyst = 0;
		dev_warn(hwmon->dev, "apple,fan-guard-hysteresis-millicelsius is missing or not below the limit: manual fan control is refused\n");
	}

	for (i = 0; i < n; i++) {
		struct macsmc_hwmon_sensor *sensor;
		const char *key;

		if (of_property_read_string_index(np, "apple,fan-guard-keys", i, &key) ||
		    strlen(key) != 4) {
			dev_warn(hwmon->dev, "ignoring an invalid fan guard key\n");
			continue;
		}
		sensor = macsmc_hwmon_find_temp(hwmon, _SMC_KEY(key));
		if (!sensor) {
			dev_info(hwmon->dev,
				 "fan guard key %s is not a temperature channel here; ignored\n",
				 key);
			continue;
		}
		if (!sensor->guard) {
			sensor->guard = true;
			/* tempN_crit: the limit; tempN_crit_hyst: the release. */
			if (hwmon->fan.guard_limit && hwmon->fan.guard_hyst)
				sensor->attrs |= HWMON_T_CRIT | HWMON_T_CRIT_HYST;
			hwmon->fan.guard_count++;
		}
	}
	if (!hwmon->fan.guard_count)
		dev_warn(hwmon->dev, "none of the fan guard keys is present: manual fan control is refused\n");
}

/*
 * Fan data is exposed by the SMC as multiple sensors.
 *
 * The devicetree schema reuses apple,key-id for the actual fan speed sensor.
 * Min, max and target keys do not need labels, so we can reuse label
 * for naming the entire fan.
 */
static int macsmc_hwmon_create_fan(struct device *dev, struct apple_smc *smc,
				   struct device_node *fan_node,
				   struct macsmc_hwmon_fan *fan)
{
	const char *label, *now, *min, *max, *set, *mode;
	char missing[64] = "";
	int len = 0;
	int ret;

	ret = of_property_read_string(fan_node, "apple,key-id", &now);
	if (ret) {
		dev_err(dev, "apple,key-id not found in fan node!\n");
		return ret;
	}

	ret = macsmc_hwmon_parse_key(dev, smc, &fan->now, now);
	if (ret)
		return ret;

	fan->attrs = HWMON_F_INPUT;

	ret = of_property_read_string(fan_node, "label", &label);
	if (ret) {
		dev_dbg(dev, "No label found for fan %s\n", now);
	} else {
		strscpy_pad(fan->label, label, sizeof(fan->label));
		fan->attrs |= HWMON_F_LABEL;
	}

	/*
	 * The following keys are not required to simply monitor fan speed.
	 * A key the firmware lacks (the T6050 SMC spells the mode key F0md,
	 * not F0Md) drops only that attribute, not the whole fan; the missing
	 * keys are reported together below.
	 */
	if (!of_property_read_string(fan_node, "apple,fan-minimum", &min)) {
		if (macsmc_hwmon_parse_key(dev, smc, &fan->min, min))
			len += scnprintf(missing + len, sizeof(missing) - len,
					 " minimum %s", min);
		else
			fan->attrs |= HWMON_F_MIN;
	}

	if (!of_property_read_string(fan_node, "apple,fan-maximum", &max)) {
		if (macsmc_hwmon_parse_key(dev, smc, &fan->max, max))
			len += scnprintf(missing + len, sizeof(missing) - len,
					 " maximum %s", max);
		else
			fan->attrs |= HWMON_F_MAX;
	}

	if (!of_property_read_string(fan_node, "apple,fan-target", &set)) {
		if (macsmc_hwmon_parse_key(dev, smc, &fan->set, set))
			len += scnprintf(missing + len, sizeof(missing) - len,
					 " target %s", set);
		else
			fan->attrs |= HWMON_F_TARGET;
	}

	if (!of_property_read_string(fan_node, "apple,fan-mode", &mode)) {
		if (macsmc_hwmon_parse_key(dev, smc, &fan->mode, mode))
			len += scnprintf(missing + len, sizeof(missing) - len,
					 " mode %s", mode);
	}

	if (len)
		dev_info(dev, "Fan %s: optional keys not found:%s\n", now, missing);

	/* Manual control needs the minimum, maximum and target keys too */
	if ((fan->attrs & (HWMON_F_MIN | HWMON_F_MAX | HWMON_F_TARGET)) !=
	    (HWMON_F_MIN | HWMON_F_MAX | HWMON_F_TARGET))
		fan->mode.macsmc_key = 0;

	if (of_property_read_bool(fan_node, "apple,fan-manual-control")) {
		if (fan->mode.macsmc_key && (fan->attrs & HWMON_F_TARGET))
			fan->manual_control = true;
		else
			dev_warn(dev, "%s: apple,fan-manual-control needs apple,fan-target and apple,fan-mode\n",
				 fan->label);
	}

	/* Initialise fan control mode to automatic */
	fan->manual = false;

	return 0;
}

static int macsmc_hwmon_populate_sensors(struct macsmc_hwmon *hwmon,
					 struct device_node *hwmon_node)
{
	struct device_node *key_node __maybe_unused;
	struct macsmc_hwmon_sensor *sensor;
	u32 n_current = 0, n_fan = 0, n_power = 0, n_temperature = 0, n_voltage = 0;
	const char *key;
	bool indexed;
	int n_die_keys, i, ret;

	n_die_keys = of_property_count_strings(hwmon_node, "apple,soc-die-keys");
	if (n_die_keys == -EINVAL)
		n_die_keys = 0;
	else if (n_die_keys < 0)
		return n_die_keys;

	for_each_child_of_node_with_prefix(hwmon_node, key_node, "current-") {
		n_current++;
	}

	if (n_current) {
		hwmon->curr.sensors = devm_kcalloc(hwmon->dev, n_current,
						   sizeof(struct macsmc_hwmon_sensor), GFP_KERNEL);
		if (!hwmon->curr.sensors)
			return -ENOMEM;

		for_each_child_of_node_with_prefix(hwmon_node, key_node, "current-") {
			sensor = &hwmon->curr.sensors[hwmon->curr.count];
			if (!macsmc_hwmon_create_sensor(hwmon->dev, hwmon->smc, key_node, sensor)) {
				sensor->attrs = HWMON_C_INPUT;

				if (*sensor->label)
					sensor->attrs |= HWMON_C_LABEL;

				hwmon->curr.count++;
			}
		}
	}

	for_each_child_of_node_with_prefix(hwmon_node, key_node, "fan-") {
		n_fan++;
	}

	if (n_fan) {
		hwmon->fan.fans = devm_kcalloc(hwmon->dev, n_fan,
					       sizeof(struct macsmc_hwmon_fan), GFP_KERNEL);
		if (!hwmon->fan.fans)
			return -ENOMEM;

		n_fan = 0;
		for_each_child_of_node_with_prefix(hwmon_node, key_node, "fan-") {
			struct macsmc_hwmon_fan *fan = &hwmon->fan.fans[hwmon->fan.count];

			if (!macsmc_hwmon_create_fan(hwmon->dev, hwmon->smc, key_node, fan))
				hwmon->fan.count++;
		}
	}

	for_each_child_of_node_with_prefix(hwmon_node, key_node, "power-") {
		n_power++;
	}

	if (n_power) {
		hwmon->power.sensors = devm_kcalloc(hwmon->dev, n_power,
						    sizeof(struct macsmc_hwmon_sensor), GFP_KERNEL);
		if (!hwmon->power.sensors)
			return -ENOMEM;

		for_each_child_of_node_with_prefix(hwmon_node, key_node, "power-") {
			sensor = &hwmon->power.sensors[hwmon->power.count];
			if (!macsmc_hwmon_create_sensor(hwmon->dev, hwmon->smc, key_node, sensor)) {
				sensor->attrs = HWMON_P_INPUT;

				if (*sensor->label)
					sensor->attrs |= HWMON_P_LABEL;

				hwmon->power.count++;
			}
		}
	}

	for_each_child_of_node_with_prefix(hwmon_node, key_node, "temperature-") {
		n_temperature++;
	}
	/* With discovery, listed die keys mark discovered channels instead (see there). */
	if (!of_property_read_bool(hwmon_node, "apple,discover-temperatures"))
		n_temperature += n_die_keys;
	else
		n_die_keys = 0;

	if (n_temperature) {
		hwmon->temp.sensors = devm_kcalloc(hwmon->dev, n_temperature,
						   sizeof(struct macsmc_hwmon_sensor), GFP_KERNEL);
		if (!hwmon->temp.sensors)
			return -ENOMEM;

		/*
		 * Only a node that is a thermal sensor provider (T8140) has zones
		 * referring to its temperature channels by index: there a node
		 * that fails to set up keeps its channel. Elsewhere it is skipped.
		 */
		indexed = of_property_present(hwmon_node, "#thermal-sensor-cells");
		for_each_child_of_node_with_prefix(hwmon_node, key_node, "temperature-") {
			sensor = &hwmon->temp.sensors[hwmon->temp.count];
			ret = macsmc_hwmon_create_sensor(hwmon->dev, hwmon->smc,
							 key_node, sensor);
			if (ret && !indexed)
				continue;
			if (ret)
				dev_warn(hwmon->dev, "%pOFn unavailable (%d), temp%u hidden\n",
					 key_node, ret, hwmon->temp.count + 1);
			macsmc_hwmon_add_temp_channel(&hwmon->temp, ret);
		}

		for (i = 0; i < n_die_keys; i++) {
			ret = of_property_read_string_index(hwmon_node, "apple,soc-die-keys",
							    i, &key);
			if (ret)
				return ret;
			if (strlen(key) != 4) {
				dev_warn(hwmon->dev, "Ignoring invalid SoC die key %s\n", key);
				continue;
			}
			hwmon->die_listed++;
			/*
			 * A key whose temperature node has a no-data threshold
			 * joins the zone through that channel instead of a
			 * second channel without the threshold.
			 */
			sensor = macsmc_hwmon_find_temp(hwmon, _SMC_KEY(key));
			if (sensor && sensor->has_no_data_below) {
				if (!sensor->die) {
					sensor->die = true;
					hwmon->die_count++;
				}
				continue;
			}
			sensor = &hwmon->temp.sensors[hwmon->temp.count];
			if (!macsmc_hwmon_create_die_sensor(hwmon, key, sensor)) {
				hwmon->die_count++;
				hwmon->temp.count++;
			}
		}
	}

	for_each_child_of_node_with_prefix(hwmon_node, key_node, "voltage-") {
		n_voltage++;
	}

	if (n_voltage) {
		hwmon->volt.sensors = devm_kcalloc(hwmon->dev, n_voltage,
						   sizeof(struct macsmc_hwmon_sensor), GFP_KERNEL);
		if (!hwmon->volt.sensors)
			return -ENOMEM;

		for_each_child_of_node_with_prefix(hwmon_node, key_node, "voltage-") {
			sensor = &hwmon->volt.sensors[hwmon->volt.count];
			if (!macsmc_hwmon_create_sensor(hwmon->dev, hwmon->smc, key_node, sensor)) {
				sensor->attrs = HWMON_I_INPUT;

				if (*sensor->label)
					sensor->attrs |= HWMON_I_LABEL;

				hwmon->volt.count++;
			}
		}
	}

	return 0;
}

/* Create NULL-terminated config arrays */
static void macsmc_hwmon_populate_configs(u32 *configs, const struct macsmc_hwmon_sensors *sensors)
{
	int idx;

	for (idx = 0; idx < sensors->count; idx++)
		configs[idx] = sensors->sensors[idx].attrs;
}

static void macsmc_hwmon_populate_fan_configs(u32 *configs, const struct macsmc_hwmon_fans *fans)
{
	int idx;

	for (idx = 0; idx < fans->count; idx++)
		configs[idx] = fans->fans[idx].attrs;
}

/*
 * The SoC die temperature zone: the hottest of the SoC die temperature
 * sensors, for in-kernel users that limit SoC power by temperature (they look
 * the zone up by name). It is not polled; a read queries every SoC die
 * sensor and caches a valid result for MACSMC_DIE_CACHE_MS to absorb short
 * polling bursts. Its trips come from the DT: the hotspot fan-assistance active trip
 * and the SoC die passive and hot limits, each only when configured. Once a
 * sensor has produced a valid reading in -40..150 degrees Celsius, any later
 * read error or out-of-range value fails the zone read so users never act on a
 * partial or implausible view. A sensor that has never returned a valid
 * reading since boot (such as a fused-off core key still registered by a
 * binned SKU's SMC, or a sensor briefly unavailable at boot) is skipped while
 * other die sensors are live and joins automatically as soon as it reads
 * validly. A sensor below its no-data threshold is powered down and left out.
 */
#if IS_ENABLED(CONFIG_THERMAL)
#define MACSMC_SOC_DIE_ZONE	"macsmc_soc_die"
/* Discovery reserves this DT sensor ID for the aggregate die temperature. */
#define MACSMC_SOC_DIE_SENSOR_ID	1000

static int macsmc_hwmon_die_hottest(struct macsmc_hwmon *hwmon, int *temp)
{
	bool found = false;
	long hottest = 0, value;
	int first_err = 0;
	u32 i;
	int ret;

	guard(mutex)(&hwmon->die_lock);

	if (hwmon->die_cache_valid &&
	    time_before(jiffies,
			hwmon->die_cache_jiffies + msecs_to_jiffies(MACSMC_DIE_CACHE_MS))) {
		*temp = hwmon->die_cache_temp;
		return 0;
	}
	hwmon->die_cache_valid = false;

	for (i = 0; i < hwmon->temp.count; i++) {
		struct macsmc_hwmon_sensor *sensor = &hwmon->temp.sensors[i];

		if (!sensor->die)
			continue;
		ret = macsmc_hwmon_read_key(hwmon->smc, sensor, 1000, &value);
		if (!ret) {
			/* A powered-down sensor (a GPU key while the GPU is off) has no say. */
			if (sensor->has_no_data_below && value < sensor->no_data_below)
				continue;
			if (value < MACSMC_DIE_MIN_MC || value > MACSMC_DIE_MAX_MC)
				ret = -ERANGE;
		}
		if (ret) {
			if (sensor->die_seen)
				return ret;
			if (!first_err)
				first_err = ret;
			if (hwmon->dev && !sensor->die_warned) {
				sensor->die_warned = true;
				dev_info(hwmon->dev,
					 "SoC die key %c%c%c%c unavailable (%d); skipping until valid\n",
					 sensor->macsmc_key >> 24,
					 (sensor->macsmc_key >> 16) & 0xff,
					 (sensor->macsmc_key >> 8) & 0xff,
					 sensor->macsmc_key & 0xff, ret);
			}
			continue;
		}
		sensor->die_seen = true;
		if (!found || value > hottest)
			hottest = value;
		found = true;
	}
	if (!found)
		return first_err ?: -ENODATA;

	hwmon->die_cache_temp = hottest;
	hwmon->die_cache_jiffies = jiffies;
	hwmon->die_cache_valid = true;
	*temp = hottest;
	return 0;
}

static int macsmc_hwmon_die_get_temp(struct thermal_zone_device *tz, int *temp)
{
	return macsmc_hwmon_die_hottest(thermal_zone_device_priv(tz), temp);
}

static const struct thermal_zone_device_ops macsmc_hwmon_die_ops = {
	.get_temp = macsmc_hwmon_die_get_temp,
};

/*
 * The SMC refreshes the die keys about once a second, and each refresh moves
 * the hottest key by a few tenths of a degree either way. One cooling state
 * moves the die by several degrees, a second or two after it is set. Compared
 * reading to reading, step_wise added and removed states at random around the
 * trip; judged against the trip alone, it kept stepping until the die swung
 * far past the trip both ways, and released every state at once whenever a
 * swing reached the trip less its hysteresis. So judge each new reading
 * against the trip, and step only while it still moves the wrong way:
 *
 *  - more than MACSMC_DIE_TREND_URGENT_MC above the trip the trend is raising
 *    whatever the direction, and step_wise adds one state per poll;
 *  - more than MACSMC_DIE_TREND_ABOVE_MC above the trip and still rising, it
 *    is raising, and step_wise adds one state;
 *  - more than MACSMC_DIE_TREND_BELOW_MC below the trip and still falling, it
 *    is dropping, and step_wise removes one state, or releases the instances
 *    once the zone is under the trip less its hysteresis;
 *  - otherwise, including a poll without a new reading, it is stable and the
 *    cooling states hold.
 *
 * The reading is the one the core took for this update: the zone lock spans
 * the core's get_temp and the governor's get_trend calls. The governor asks
 * once per trip, and every trip has to see the same step, so a reading becomes
 * the reference when the next one replaces it, and only if a trend was taken
 * from it: reads of the zone from user space do not change the trend.
 */
#define MACSMC_DIE_TREND_URGENT_MC	5000
#define MACSMC_DIE_TREND_ABOVE_MC	1000
#define MACSMC_DIE_TREND_BELOW_MC	3000

static enum thermal_trend macsmc_hwmon_die_trend_rule(int temp, int ref, bool ref_valid,
						      int trip)
{
	s64 t = temp, r = ref;

	if (t > (s64)trip + MACSMC_DIE_TREND_URGENT_MC)
		return THERMAL_TREND_RAISING;
	if (!ref_valid || t == r)
		return THERMAL_TREND_STABLE;
	if (t > (s64)trip + MACSMC_DIE_TREND_ABOVE_MC)
		return t > r ? THERMAL_TREND_RAISING : THERMAL_TREND_STABLE;
	if (t < (s64)trip - MACSMC_DIE_TREND_BELOW_MC)
		return t < r ? THERMAL_TREND_DROPPING : THERMAL_TREND_STABLE;
	return THERMAL_TREND_STABLE;
}

static void macsmc_hwmon_die_store(struct macsmc_hwmon *hwmon, int ret, int temp)
{
	guard(mutex)(&hwmon->die_lock);
	hwmon->die_sample_valid = !ret;
	if (ret)
		return;
	if (hwmon->die_sample_judged) {
		hwmon->die_trend_ref = hwmon->die_sample;
		hwmon->die_trend_ref_valid = true;
		hwmon->die_sample_judged = false;
	}
	hwmon->die_sample = temp;
}

static int macsmc_hwmon_die_trend(struct macsmc_hwmon *hwmon, int trip,
				  enum thermal_trend *trend)
{
	guard(mutex)(&hwmon->die_lock);
	if (!hwmon->die_sample_valid)
		return -ENODATA;

	*trend = macsmc_hwmon_die_trend_rule(hwmon->die_sample, hwmon->die_trend_ref,
					     hwmon->die_trend_ref_valid, trip);
	hwmon->die_sample_judged = true;
	return 0;
}

static int macsmc_hwmon_die_of_get_temp(struct thermal_zone_device *tz, int *temp)
{
	struct macsmc_hwmon *hwmon = thermal_zone_device_priv(tz);
	int ret;

	ret = macsmc_hwmon_die_hottest(hwmon, temp);
	macsmc_hwmon_die_store(hwmon, ret, ret ? 0 : *temp);
	return ret;
}

static int macsmc_hwmon_die_get_trend(struct thermal_zone_device *tz,
				      const struct thermal_trip *trip,
				      enum thermal_trend *trend)
{
	return macsmc_hwmon_die_trend(thermal_zone_device_priv(tz), trip->temperature, trend);
}

static const struct thermal_zone_device_ops macsmc_hwmon_die_of_ops = {
	.get_temp = macsmc_hwmon_die_of_get_temp,
	.get_trend = macsmc_hwmon_die_get_trend,
};

static void macsmc_hwmon_die_unregister(void *data)
{
	thermal_zone_device_unregister(data);
}

/*
 * Keep the full step-wise curve in the highest available profile and
 * when inputs are missing. Otherwise start balanced at the GPU policy's
 * ten-degree lead. In low power reserve the last four degrees (the GPU
 * power limiter's lead) for CPU and package cooling even with an idle GPU.
 * Lift the ceiling at the earlier of the passive trip and the fan guard.
 * Neither GPU requests nor the independent guard are subject to this limit.
 */
#define MACSMC_FAN_BALANCED_LEAD_MC	10000
#define MACSMC_FAN_LOW_POWER_LEAD_MC	4000

static unsigned int macsmc_fan_profile_limit(struct macsmc_hwmon *hwmon, int profile,
					     bool high_power, int temp)
{
	int target, lead;

	if (!hwmon->die_limits_valid)
		return 1000;

	switch (profile) {
	case PLATFORM_PROFILE_BALANCED:
		if (!high_power)
			return 1000;
		lead = MACSMC_FAN_BALANCED_LEAD_MC;
		break;
	case PLATFORM_PROFILE_LOW_POWER:
		lead = MACSMC_FAN_LOW_POWER_LEAD_MC;
		break;
	default:
		return 1000;
	}

	target = min_t(long, hwmon->die_passive_mc, macsmc_hwmon_guard_limit(hwmon));
	return clamp(temp - (target - lead), 0, lead) * 1000 / lead;
}

/*
 * Keep fan trips separate from macsmc_soc_die. GPU backstops interpret its
 * lowest active trip as a power limit. The OF die zone has its own CPU maps
 * and may not exist. Neither should depend on the fan governor or vice versa.
 */
static int macsmc_fan_get_temp(struct thermal_zone_device *tz, int *temp)
{
	struct macsmc_hwmon *hwmon = thermal_zone_device_priv(tz);
	long hottest;
	bool high_power = false;
	int profile = -ENODEV;
	int ret;

	if (hwmon->die_count) {
		ret = macsmc_hwmon_die_hottest(hwmon, temp);
	} else {
		/* Older boards describe individual CPU/GPU zones and guard keys. */
		guard(mutex)(&hwmon->fan.lock);
		ret = macsmc_hwmon_guard_hottest(hwmon, &hottest);
		if (!ret)
			*temp = hottest;
	}
	if (ret)
		return ret;

	/* Some SMCs report placeholders for the GPU while Linux drives it. */
	if (IS_REACHABLE(CONFIG_APPLE_PMP)) {
		struct device_node *pmp __free(device_node) =
			of_parse_phandle(hwmon->dev->of_node, "apple,pmp", 0);

		if (pmp && !apple_pmp_telemetry_get_hotspot(pmp, &hottest))
			*temp = max_t(long, *temp, hottest);
	}

	if (hwmon->die_limits_valid)
		profile = apple_clpc_smc_profile(hwmon->dev->parent->of_node, &high_power);

	/*
	 * Smooth rising readings below 95 C so brief spikes (e.g. app launches)
	 * do not ramp fans abruptly, while sustained loads converge and >= 95 C
	 * responds immediately.
	 */
	guard(mutex)(&hwmon->fan.lock);
	if (!hwmon->fan.temp_valid || *temp >= 95000 ||
	    *temp <= hwmon->fan.temp_mc || *temp - hwmon->fan.temp_mc <= 500)
		hwmon->fan.temp_mc = *temp;
	else
		hwmon->fan.temp_mc += (*temp - hwmon->fan.temp_mc) / 3;
	*temp = hwmon->fan.temp_mc;
	/* The watch reapplies demand even when the trip state stays fixed. */
	hwmon->fan.profile_limit = macsmc_fan_profile_limit(hwmon, profile, high_power, *temp);
	hwmon->fan.temp_valid = true;
	return 0;
}

static int macsmc_fan_max_state(struct thermal_cooling_device *cdev, unsigned long *state)
{
	*state = MACSMC_FAN_STATES;
	return 0;
}

static int macsmc_fan_get_state(struct thermal_cooling_device *cdev, unsigned long *state)
{
	struct macsmc_hwmon *hwmon = cdev->devdata;

	guard(mutex)(&hwmon->fan.lock);
	*state = hwmon->fan.cooling_state;
	return 0;
}

static int macsmc_fan_set_state(struct thermal_cooling_device *cdev, unsigned long state)
{
	struct macsmc_hwmon *hwmon = cdev->devdata;

	if (state > MACSMC_FAN_STATES)
		return -EINVAL;

	guard(mutex)(&hwmon->fan.lock);
	if (hwmon->fan.stopped)
		return -EBUSY;
	if (hwmon->fan.cooling_state != state) {
		hwmon->fan.cooling_state = state;
		mod_delayed_work(system_dfl_wq, &hwmon->fan.watch, 0);
	}
	return 0;
}

static const struct thermal_cooling_device_ops macsmc_fan_ops = {
	.get_max_state = macsmc_fan_max_state,
	.get_cur_state = macsmc_fan_get_state,
	.set_cur_state = macsmc_fan_set_state,
};

static bool macsmc_fan_should_bind(struct thermal_zone_device *tz,
				   const struct thermal_trip *trip,
				   struct thermal_cooling_device *cdev,
				   struct cooling_spec *spec)
{
	if (cdev->ops != &macsmc_fan_ops || cdev->devdata != thermal_zone_device_priv(tz))
		return false;

	/* One fixed state per trip. The core takes the highest reached state. */
	spec->lower = spec->upper = THERMAL_TRIP_PRIV_TO_INT(trip->priv);
	return true;
}

static const struct thermal_zone_device_ops macsmc_fan_zone_ops = {
	.get_temp = macsmc_fan_get_temp,
	.should_bind = macsmc_fan_should_bind,
};

static struct thermal_zone_device *macsmc_fan_register(struct macsmc_hwmon *hwmon)
{
	static const struct thermal_zone_params params = {
		.governor_name = "step_wise",
		.no_hwmon = true,
	};
	struct thermal_trip trips[MACSMC_FAN_STATES];
	struct thermal_cooling_device *cdev;
	struct thermal_zone_device *tz;
	unsigned int i;
	int ret;

	if (!hwmon->fan.guard_count || !hwmon->fan.guard_limit || !hwmon->fan.guard_hyst)
		return NULL;
	for (i = 0; i < hwmon->fan.count; i++)
		if (hwmon->fan.fans[i].manual_control &&
		    macsmc_hwmon_fan_controllable(&hwmon->fan.fans[i]))
			break;
	if (i == hwmon->fan.count)
		return NULL;

	cdev = devm_thermal_cooling_device_register(hwmon->dev, "macsmc-fans",
						    hwmon, &macsmc_fan_ops);
	if (IS_ERR(cdev))
		return ERR_CAST(cdev);

	/* 10% of the RPM range at 65 C, full speed at 92 C. Release below 59 C. */
	for (i = 0; i < ARRAY_SIZE(trips); i++)
		trips[i] = (struct thermal_trip) {
			.type = THERMAL_TRIP_ACTIVE,
			.temperature = 65000 + 3000 * i,
			.hysteresis = i ? 3000 : 6000,
			.priv = THERMAL_INT_TO_TRIP_PRIV(i + 1),
		};

	tz = thermal_zone_device_register_with_trips("macsmc_fans", trips,
						     ARRAY_SIZE(trips), hwmon,
						     &macsmc_fan_zone_ops, &params, 0, 3000);
	if (IS_ERR(tz))
		return tz;
	ret = devm_add_action_or_reset(hwmon->dev, macsmc_hwmon_die_unregister, tz);
	if (!ret)
		ret = thermal_zone_device_enable(tz);
	return ret ? ERR_PTR(ret) : tz;
}

static int macsmc_hwmon_die_register(struct macsmc_hwmon *hwmon)
{
	struct thermal_trip trips[3];
	struct thermal_zone_device *tz;
	char keys[16 * 5] = "";
	unsigned int n_trips = 0;
	size_t len = 0;
	u32 i;

	if (!hwmon->die_listed)
		return 0;
	if (!hwmon->die_count) {
		dev_info(hwmon->dev, "no SoC die temperature zone: none of the %u listed keys is present\n",
			 hwmon->die_listed);
		return 0;
	}

	for (i = 0; i < hwmon->temp.count && len + 6 <= sizeof(keys); i++) {
		smc_key key = hwmon->temp.sensors[i].macsmc_key;

		if (hwmon->temp.sensors[i].die)
			len += scnprintf(keys + len, sizeof(keys) - len, " %c%c%c%c",
					 key >> 24, (key >> 16) & 0xff, (key >> 8) & 0xff, key & 0xff);
	}

	/*
	 * A board with a device tree zone on the die sensor gets that zone, with its trips and
	 * cooling maps. Its lifetime is managed by the OF helper. The named zone below
	 * is registered either way: the GPU drivers' governors look it up by its name.
	 */
	if (of_property_present(hwmon->dev->of_node, "#thermal-sensor-cells") &&
	    hwmon->register_thermal_zones && hwmon->temp.count > MACSMC_SOC_DIE_SENSOR_ID) {
		dev_warn(hwmon->dev, "%u temperature channels reach the SoC die sensor ID %u\n",
			 hwmon->temp.count, MACSMC_SOC_DIE_SENSOR_ID);
	} else if (of_property_present(hwmon->dev->of_node, "#thermal-sensor-cells")) {
		/* A cpufreq cooling device can expose states without a power model. */
		tz = devm_thermal_of_zone_register_with_governor(hwmon->dev,
								 MACSMC_SOC_DIE_SENSOR_ID, hwmon,
								 &macsmc_hwmon_die_of_ops,
								 "step_wise");
		if (!IS_ERR(tz))
			dev_info(hwmon->dev, "SoC die zone %s (device tree): hottest of%s (%u of %u keys)\n",
				 thermal_zone_device_type(tz), keys, hwmon->die_count,
				 hwmon->die_listed);
		else if (PTR_ERR(tz) != -ENODEV)
			dev_warn(hwmon->dev,
				 "cannot register the device tree SoC die zone (%pe)\n", tz);
	}

	if (hwmon->fan_assist_valid)
		trips[n_trips++] = (struct thermal_trip) {
			.temperature = hwmon->fan_assist.trigger_mc,
			.hysteresis = hwmon->fan_assist.trigger_mc -
				      hwmon->fan_assist.release_mc,
			.type = THERMAL_TRIP_ACTIVE,
		};
	/*
	 * The hot trip only reports: the zone has no hot callback, so nothing
	 * here shuts the machine down. Consumers that read the trips (the GPU
	 * thermal backstop) shed performance from the passive trip and hold
	 * their lowest state at the hot one.
	 */
	if (hwmon->die_limits_valid) {
		trips[n_trips++] = (struct thermal_trip) {
			.temperature = hwmon->die_passive_mc,
			.type = THERMAL_TRIP_PASSIVE,
		};
		trips[n_trips++] = (struct thermal_trip) {
			.temperature = hwmon->die_hot_mc,
			.type = THERMAL_TRIP_HOT,
		};
	}

	if (n_trips)
		tz = thermal_zone_device_register_with_trips(MACSMC_SOC_DIE_ZONE,
							     trips, n_trips, hwmon,
							     &macsmc_hwmon_die_ops,
							     NULL, 0, 0);
	else
		tz = thermal_tripless_zone_device_register(MACSMC_SOC_DIE_ZONE, hwmon,
							   &macsmc_hwmon_die_ops, NULL);
	if (IS_ERR(tz)) {
		dev_warn(hwmon->dev, "cannot register the SoC die temperature zone (%pe)\n", tz);
		return 0;
	}
	if (hwmon->die_limits_valid)
		dev_info(hwmon->dev, "SoC die temperature zone %s: hottest of%s (%u of %u listed keys present), passive %d mC, hot %d mC\n",
			 MACSMC_SOC_DIE_ZONE, keys, hwmon->die_count, hwmon->die_listed,
			 hwmon->die_passive_mc, hwmon->die_hot_mc);
	else
		dev_info(hwmon->dev, "SoC die temperature zone %s: hottest of%s (%u of %u listed keys present)\n",
			 MACSMC_SOC_DIE_ZONE, keys, hwmon->die_count, hwmon->die_listed);
	return devm_add_action_or_reset(hwmon->dev, macsmc_hwmon_die_unregister, tz);
}
#else
static struct thermal_zone_device *macsmc_fan_register(struct macsmc_hwmon *hwmon)
{
	return NULL;
}

static int macsmc_hwmon_die_register(struct macsmc_hwmon *hwmon)
{
	return 0;
}
#endif

#if IS_ENABLED(CONFIG_THERMAL_OF) && IS_ENABLED(CONFIG_CPU_THERMAL) && \
	IS_REACHABLE(CONFIG_ARM_APPLE_SOC_CPUFREQ)
/*
 * CPU cluster ownership
 *
 * A SoC whose cpufreq driver holds each cluster below its higher states until
 * a board thermal policy protects it (T8152) gets that policy from this
 * device's thermal zones: DT zones fed by these sensors whose cooling maps
 * throttle a cluster's cpufreq cooling device. A cluster is handed over only
 * when every such map is live: its zone is registered, the map's trip is
 * passive, and the thermal core has bound that trip to the cluster's cooling
 * device. Any map that is not keeps the cluster at its ceiling. Ownership is
 * given back before the zones go away.
 */
#define MACSMC_CPU_OWNER_TRIES	120

struct macsmc_hwmon_cpu_map {
	struct thermal_zone_device *tz;
	struct device_node *trip_np;
	struct thermal_cooling_device *cdev;
	int ret;
};

static int macsmc_hwmon_cpu_map_trip(struct thermal_trip *trip, void *data)
{
	struct macsmc_hwmon_cpu_map *map = data;

	if (trip->priv != map->trip_np)
		return 0;
	if (trip->type != THERMAL_TRIP_PASSIVE)
		map->ret = -EINVAL;
	else if (!thermal_trip_is_bound_to_cdev(map->tz, trip, map->cdev))
		map->ret = -ENOLINK;
	else
		map->ret = 0;
	return 1;
}

/*
 * The clusters (by policy->cpu) that the CPU cooling maps of this device's
 * zones protect, in @ready, and those with a map that is not live, in
 * @refused. -EPROBE_DEFER while a named cluster has no cpufreq policy or
 * cooling device yet.
 */
static int macsmc_hwmon_cpu_maps(struct macsmc_hwmon *hwmon, struct cpumask *ready,
				 struct cpumask *refused)
{
	struct device_node *zones __free(device_node) =
		of_find_node_by_path("/thermal-zones");
	int ret = 0;

	cpumask_clear(ready);
	cpumask_clear(refused);
	if (!zones)
		return 0;

	for_each_available_child_of_node_scoped(zones, zone) {
		struct device_node *maps __free(device_node) = NULL;
		struct thermal_zone_device *tz;
		struct of_phandle_args sensor;

		if (of_parse_phandle_with_args(zone, "thermal-sensors",
					       "#thermal-sensor-cells", 0, &sensor))
			continue;
		of_node_put(sensor.np);
		if (sensor.np != hwmon->dev->of_node)
			continue;
		maps = of_get_child_by_name(zone, "cooling-maps");
		if (!maps)
			continue;
		/* thermal_of registers a zone under its node name. */
		tz = thermal_zone_get_zone_by_name(zone->name);

		for_each_child_of_node_scoped(maps, map) {
			struct device_node *trip_np __free(device_node) =
				of_parse_phandle(map, "trip", 0);
			struct of_phandle_args cooling;
			int i;

			for (i = 0; !of_parse_phandle_with_args(map, "cooling-device",
								 "#cooling-cells", i, &cooling); i++) {
				struct macsmc_hwmon_cpu_map check = { .ret = -ENOENT };
				struct cpufreq_policy *policy;
				int cpu = of_cpu_node_to_id(cooling.np);

				of_node_put(cooling.np);
				if (cpu < 0)
					continue;
				policy = cpufreq_cpu_get(cpu);
				if (!policy || !policy->cdev) {
					if (policy)
						cpufreq_cpu_put(policy);
					ret = -EPROBE_DEFER;
					continue;
				}
				if (!IS_ERR(tz) && trip_np) {
					check.tz = tz;
					check.trip_np = trip_np;
					check.cdev = policy->cdev;
					for_each_thermal_trip(tz, macsmc_hwmon_cpu_map_trip, &check);
				}
				cpumask_set_cpu(policy->cpu, check.ret ? refused : ready);
				cpufreq_cpu_put(policy);
			}
		}
	}
	cpumask_andnot(ready, ready, refused);
	return ret;
}

static void macsmc_hwmon_cpu_owner_work(struct work_struct *work)
{
	struct macsmc_hwmon *hwmon = container_of(to_delayed_work(work), struct macsmc_hwmon,
						  cpu_owner_work);
	cpumask_t ready, refused;
	int cpu, ret, pending;

	pending = macsmc_hwmon_cpu_maps(hwmon, &ready, &refused);

	for_each_cpu(cpu, &refused) {
		if (cpumask_test_and_set_cpu(cpu, &hwmon->cpu_refused))
			continue;
		dev_warn(hwmon->dev,
			 "CPU%d cluster keeps its cpufreq ceiling: a cooling map of its thermal zones is not bound\n",
			 cpu);
	}

	for_each_cpu(cpu, &ready) {
		struct cpufreq_policy *policy;

		if (cpumask_test_cpu(cpu, &hwmon->cpu_owned))
			continue;
		policy = cpufreq_cpu_get(cpu);
		if (!policy)
			continue;
		ret = apple_soc_cpufreq_set_thermal_owner(policy, true);
		cpufreq_cpu_put(policy);
		/* -ENODEV: this SoC does not hold the cluster back. */
		if (!ret) {
			cpumask_set_cpu(cpu, &hwmon->cpu_owned);
			dev_info(hwmon->dev,
				 "CPU%d cluster: higher states handed to its thermal zones\n", cpu);
		} else if (ret != -ENODEV) {
			dev_warn(hwmon->dev, "CPU%d cluster: ownership refused: %d\n", cpu, ret);
		}
	}

	if (pending != -EPROBE_DEFER)
		return;
	if (++hwmon->cpu_owner_tries < MACSMC_CPU_OWNER_TRIES)
		schedule_delayed_work(&hwmon->cpu_owner_work, HZ);
	else
		dev_warn(hwmon->dev,
			 "CPU clusters without a cpufreq cooling device keep their ceiling\n");
}

static void macsmc_hwmon_cpu_release(void *data)
{
	struct macsmc_hwmon *hwmon = data;
	int cpu;

	cancel_delayed_work_sync(&hwmon->cpu_owner_work);
	for_each_cpu(cpu, &hwmon->cpu_owned) {
		struct cpufreq_policy *policy = cpufreq_cpu_get(cpu);

		if (policy) {
			apple_soc_cpufreq_set_thermal_owner(policy, false);
			cpufreq_cpu_put(policy);
		}
	}
	cpumask_clear(&hwmon->cpu_owned);
}

/* Called once the zones are registered; released before they are removed. */
static int macsmc_hwmon_cpu_owner_init(struct macsmc_hwmon *hwmon)
{
	INIT_DELAYED_WORK(&hwmon->cpu_owner_work, macsmc_hwmon_cpu_owner_work);
	schedule_delayed_work(&hwmon->cpu_owner_work, 0);
	return devm_add_action_or_reset(hwmon->dev, macsmc_hwmon_cpu_release, hwmon);
}
#else
static int macsmc_hwmon_cpu_owner_init(struct macsmc_hwmon *hwmon)
{
	return 0;
}
#endif

/*
 * debugfs "keys": every key the SMC reports, with its type, size and flags, and the value of
 * each readable plain data key: 32-bit floats times 1000 (millidegrees Celsius for 'T' keys,
 * milliwatts for 'P', millivolts for 'V', milliamps for 'I') and integers of up to 32 bits in
 * the byte order the SMC returns them. #KEY, which is big-endian, prints the key count; a few
 * keys that some firmware returns big-endian, such as B0RM, print byte-swapped there. Which
 * keys a machine has differs even between machines with the same SoC, so this list is how
 * sensors for the device tree are found. Keys flagged as functions are never read, because
 * reading one can run an action in the SMC; nothing is written.
 */
static void macsmc_hwmon_seq_fourcc(struct seq_file *m, u32 code)
{
	int shift;

	for (shift = 24; shift >= 0; shift -= 8) {
		char c = (code >> shift) & 0xff;

		seq_putc(m, isprint(c) ? c : '.');
	}
}

static void macsmc_hwmon_seq_value(struct seq_file *m, struct apple_smc *smc, smc_key key,
				   const struct apple_smc_key_info *info)
{
	long value;
	int ret;

	if (!(info->flags & APPLE_SMC_READABLE) || (info->flags & APPLE_SMC_FUNCTION))
		return;

	/* The key count is big-endian, unlike the other integer keys. */
	if (key == SMC_KEY(#KEY)) {
		seq_printf(m, " %u", smc->key_count);
		return;
	}

	switch (info->type_code) {
	case __SMC_KEY('f', 'l', 't', ' '):
		if (info->size != sizeof(u32))
			return;
		ret = macsmc_hwmon_read_f32_scaled(smc, key, &value, 1000);
		break;
	case __SMC_KEY('s', 'i', '8', ' '): {
		s8 v = 0;

		ret = apple_smc_read_s8(smc, key, &v);
		value = v;
		break;
	}
	case __SMC_KEY('s', 'i', '1', '6'): {
		s16 v = 0;

		ret = apple_smc_read_s16(smc, key, &v);
		value = v;
		break;
	}
	case __SMC_KEY('s', 'i', '3', '2'): {
		s32 v = 0;

		ret = apple_smc_read_s32(smc, key, &v);
		value = v;
		break;
	}
	case __SMC_KEY('u', 'i', '8', ' '): {
		u8 v = 0;

		ret = apple_smc_read_u8(smc, key, &v);
		value = v;
		break;
	}
	case __SMC_KEY('u', 'i', '1', '6'): {
		u16 v = 0;

		ret = apple_smc_read_u16(smc, key, &v);
		value = v;
		break;
	}
	case __SMC_KEY('u', 'i', '3', '2'): {
		u32 v = 0;

		ret = apple_smc_read_u32(smc, key, &v);
		value = v;
		break;
	}
	default:
		return;
	}

	if (ret < 0)
		seq_printf(m, " read error %d", ret);
	else
		seq_printf(m, " %ld", value);
}

static int macsmc_hwmon_keys_show(struct seq_file *m, void *unused)
{
	struct macsmc_hwmon *hwmon = m->private;
	struct apple_smc *smc = hwmon->smc;
	struct apple_smc_key_info info;
	smc_key key;
	u32 i;
	int ret;

	seq_printf(m, "# %u keys: index key type size flags [value: flt x1000, integers as is]\n",
		   smc->key_count);
	for (i = 0; i < smc->key_count; i++) {
		if (fatal_signal_pending(current))
			return -EINTR;
		ret = apple_smc_get_key_by_index(smc, i, &key);
		if (ret < 0) {
			seq_printf(m, "%4u error %d\n", i, ret);
			continue;
		}
		seq_printf(m, "%4u ", i);
		macsmc_hwmon_seq_fourcc(m, key);
		ret = apple_smc_get_key_info(smc, key, &info);
		if (ret < 0) {
			seq_printf(m, " info error %d\n", ret);
			continue;
		}
		seq_putc(m, ' ');
		macsmc_hwmon_seq_fourcc(m, info.type_code);
		seq_printf(m, " %3u %02x", info.size, info.flags);
		macsmc_hwmon_seq_value(m, smc, key, &info);
		seq_putc(m, '\n');
	}

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(macsmc_hwmon_keys);

static void macsmc_hwmon_debugfs_remove(void *data)
{
	debugfs_remove_recursive(data);
}

static void macsmc_hwmon_debugfs_init(struct macsmc_hwmon *hwmon)
{
	struct dentry *dir;

	dir = debugfs_create_dir(dev_name(hwmon->dev), NULL);
	if (IS_ERR(dir))
		return;
	debugfs_create_file("keys", 0400, dir, hwmon, &macsmc_hwmon_keys_fops);
	devm_add_action_or_reset(hwmon->dev, macsmc_hwmon_debugfs_remove, dir);
}

static const struct hwmon_channel_info *const macsmc_chip_channel_info =
	HWMON_CHANNEL_INFO(chip, HWMON_C_REGISTER_TZ);
static const struct hwmon_channel_info *const macsmc_chip_channel_info_no_tz =
	HWMON_CHANNEL_INFO(chip, 0);

/* Resolve explicit keys, never the order or spelling of the channel labels. */
static bool macsmc_hwmon_init_group(struct macsmc_hwmon *hwmon, const char *label,
				    const char * const *keys, unsigned int count)
{
	struct macsmc_hwmon_die_group *group = &hwmon->groups[hwmon->group_count];
	unsigned int i, j;

	if (!count || count > ARRAY_SIZE(group->members) || !*label || isspace(*label) ||
	    strlen(label) + sizeof(" max") > sizeof(group->label))
		return false;
	for (i = 0; label[i]; i++)
		if (!isprint(label[i]))
			return false;
	snprintf(group->label, sizeof(group->label), "%s max", label);
	for (i = 0; i < hwmon->group_count; i++)
		if (!strcmp(group->label, hwmon->groups[i].label))
			return false;

	for (i = 0; i < count; i++) {
		struct macsmc_hwmon_sensor *sensor;

		if (strlen(keys[i]) != 4)
			return false;
		for (j = 0; j < 4; j++)
			if (!isalnum(keys[i][j]))
				return false;
		/* A temperature child can also expose this key outside the die zone. */
		for (j = 0; j < hwmon->temp.count; j++) {
			sensor = &hwmon->temp.sensors[j];
			if (sensor->die && sensor->macsmc_key == _SMC_KEY(keys[i]))
				break;
		}
		if (j == hwmon->temp.count || !(sensor->info.flags & APPLE_SMC_READABLE) ||
		    (sensor->info.flags & APPLE_SMC_FUNCTION) ||
		    sensor->info.type_code != __SMC_KEY('f', 'l', 't', ' ') ||
		    sensor->info.size != sizeof(u32))
			return false;
		for (j = 0; j < i; j++)
			if (group->members[j] == sensor)
				return false;
		group->members[i] = sensor;
	}

	group->count = count;
	hwmon->group_count++;
	return true;
}

static void macsmc_hwmon_parse_groups(struct macsmc_hwmon *hwmon)
{
	struct device_node *np = hwmon->dev->of_node;
	const char *keys[MACSMC_MAX_DIE_KEYS], *label;
	unsigned int groups = 0;
	int count;

	for_each_child_of_node_with_prefix(np, child, "die-group-")
		groups++;
	if (!groups || !hwmon->die_count)
		return;
#if IS_ENABLED(CONFIG_THERMAL)
	if (of_property_present(np, "#thermal-sensor-cells") &&
	    hwmon->temp.count + groups > MACSMC_SOC_DIE_SENSOR_ID) {
		dev_warn(hwmon->dev, "Die groups would overlap the SoC die sensor ID\n");
		return;
	}
#endif

	hwmon->groups = devm_kcalloc(hwmon->dev, groups, sizeof(*hwmon->groups), GFP_KERNEL);
	if (!hwmon->groups)
		return;

	for_each_child_of_node_with_prefix(np, child, "die-group-") {
		if (hwmon->group_count >= groups)
			break;
		if (!of_device_is_available(child))
			continue;
		count = of_property_count_strings(child, "apple,sensor-keys");
		if (count <= 0 || count > ARRAY_SIZE(keys) ||
		    of_property_read_string_array(child, "apple,sensor-keys",
						  keys, count) != count ||
		    of_property_count_strings(child, "label") != 1 ||
		    of_property_read_string(child, "label", &label) ||
		    !macsmc_hwmon_init_group(hwmon, label, keys, count))
			dev_warn(hwmon->dev, "Skipping invalid or incomplete %pOFn\n", child);
	}
}

static int macsmc_hwmon_create_infos(struct macsmc_hwmon *hwmon)
{
	struct hwmon_channel_info *channel_info;
	int i = 0;

	/* chip */
	hwmon->channel_infos[i++] = hwmon->register_thermal_zones ?
		macsmc_chip_channel_info : macsmc_chip_channel_info_no_tz;

	if (hwmon->curr.count) {
		channel_info = &hwmon->curr.channel_info;
		channel_info->type = hwmon_curr;
		channel_info->config = devm_kcalloc(hwmon->dev, hwmon->curr.count + 1,
						    sizeof(u32), GFP_KERNEL);
		if (!channel_info->config)
			return -ENOMEM;

		macsmc_hwmon_populate_configs((u32 *)channel_info->config, &hwmon->curr);
		hwmon->channel_infos[i++] = channel_info;
	}

	if (hwmon->fan.count) {
		channel_info = &hwmon->fan.channel_info;
		channel_info->type = hwmon_fan;
		channel_info->config = devm_kcalloc(hwmon->dev, hwmon->fan.count + 1,
						    sizeof(u32), GFP_KERNEL);
		if (!channel_info->config)
			return -ENOMEM;

		macsmc_hwmon_populate_fan_configs((u32 *)channel_info->config, &hwmon->fan);
		hwmon->channel_infos[i++] = channel_info;
	}

	if (hwmon->power.count) {
		channel_info = &hwmon->power.channel_info;
		channel_info->type = hwmon_power;
		channel_info->config = devm_kcalloc(hwmon->dev, hwmon->power.count + 1,
						    sizeof(u32), GFP_KERNEL);
		if (!channel_info->config)
			return -ENOMEM;

		macsmc_hwmon_populate_configs((u32 *)channel_info->config, &hwmon->power);
		hwmon->channel_infos[i++] = channel_info;
	}

	if (hwmon->temp.count) {
		unsigned int count = hwmon->temp.count + hwmon->group_count;
		unsigned int j;
		u32 *configs;

		configs = devm_kcalloc(hwmon->dev, count + 1, sizeof(*configs), GFP_KERNEL);
		if (!configs)
			return -ENOMEM;

		macsmc_hwmon_populate_configs(configs, &hwmon->temp);
		for (j = hwmon->temp.count; j < count; j++)
			configs[j] = HWMON_T_INPUT | HWMON_T_LABEL;

		channel_info = &hwmon->temp.channel_info;
		channel_info->type = hwmon_temp;
		channel_info->config = configs;
		hwmon->channel_infos[i++] = channel_info;
	}

	if (hwmon->volt.count) {
		channel_info = &hwmon->volt.channel_info;
		channel_info->type = hwmon_in;
		channel_info->config = devm_kcalloc(hwmon->dev, hwmon->volt.count + 1,
						    sizeof(u32), GFP_KERNEL);
		if (!channel_info->config)
			return -ENOMEM;

		macsmc_hwmon_populate_configs((u32 *)channel_info->config, &hwmon->volt);
		hwmon->channel_infos[i++] = channel_info;
	}

	return 0;
}

static u32 macsmc_hwmon_fan_fault_mask(struct apple_smc *smc)
{
	struct apple_smc_key_info info;
	__le32 mask = 0;
	smc_key uint_type;

	if (apple_smc_get_key_info(smc, SMC_KEY(FBAD), &info) < 0 ||
	    !(info.flags & APPLE_SMC_READABLE))
		return 0;

	switch (info.size) {
	case 1:
		uint_type = __SMC_KEY('u', 'i', '8', ' ');
		break;
	case 2:
		uint_type = SMC_KEY(ui16);
		break;
	case 4:
		uint_type = SMC_KEY(ui32);
		break;
	default:
		return 0;
	}

	if (info.type_code != uint_type && info.type_code != SMC_KEY(hex_))
		return 0;
	if (apple_smc_read(smc, SMC_KEY(FBAD), &mask, info.size) != info.size)
		return 0;

	return le32_to_cpu(mask);
}

/* No worker may outlive teardown. Give a posted write time to finish. */
static void macsmc_hwmon_fans_teardown(void *data)
{
	struct macsmc_hwmon *hwmon = data;
	unsigned int delay;
	int ret = 0;

	macsmc_hwmon_fans_restore_action(hwmon);
	scoped_guard(mutex, &hwmon->fan.lock) {
		if (!hwmon->fan.manual && !hwmon->fan.unlocked)
			return;
	}
	for (delay = 100; delay <= 800; delay *= 2) {
		msleep(delay);
		ret = macsmc_hwmon_fans_restore(hwmon);
		if (!ret)
			return;
	}
	dev_err(hwmon->dev, "Fan release unconfirmed at teardown (%d)\n", ret);
}

static int macsmc_hwmon_probe(struct platform_device *pdev)
{
	struct apple_smc *smc = dev_get_drvdata(pdev->dev.parent);
	struct macsmc_hwmon *hwmon;
	int ret;

	/*
	 * The MFD driver will try to probe us unconditionally. Some devices
	 * with the SMC do not have hwmon capabilities. Only probe if we have
	 * a hwmon node.
	 */
	if (!pdev->dev.of_node)
		return -ENODEV;

	hwmon = devm_kzalloc(&pdev->dev, sizeof(*hwmon),
			     GFP_KERNEL);
	if (!hwmon)
		return -ENOMEM;

	hwmon->dev = &pdev->dev;
	hwmon->smc = smc;
	hwmon->register_thermal_zones = !of_property_read_bool(pdev->dev.of_node,
							       "apple,discover-temperatures");
	platform_set_drvdata(pdev, hwmon);

	ret = devm_mutex_init(&pdev->dev, &hwmon->fan.lock);
	if (ret)
		return ret;
	hwmon->fan.ramp_ms = MACSMC_FAN_RAMP_DOWN_MS;
	INIT_DELAYED_WORK(&hwmon->fan.watch, macsmc_hwmon_fans_watch);

	ret = devm_mutex_init(&pdev->dev, &hwmon->die_lock);
	if (ret)
		return ret;

	ret = macsmc_hwmon_populate_sensors(hwmon, hwmon->dev->of_node);
	if (ret) {
		dev_err(hwmon->dev, "Could not parse sensors\n");
		return ret;
	}

	ret = macsmc_hwmon_create_pressure(hwmon, hwmon->dev->of_node);
	if (ret)
		return ret;

	ret = macsmc_hwmon_discover_temperatures(hwmon);
	if (ret)
		return dev_err_probe(hwmon->dev, ret, "Temperature discovery failed\n");

	if (hwmon->die_listed == 1 && hwmon->die_count == 1 &&
	    macsmc_hwmon_parse_fan_assist(hwmon->dev->of_node, &hwmon->fan_assist))
		hwmon->fan_assist_valid = true;

	if (hwmon->die_count) {
		if (macsmc_hwmon_parse_die_limits(hwmon->dev->of_node,
						  &hwmon->die_passive_mc,
						  &hwmon->die_hot_mc))
			hwmon->die_limits_valid = true;
		else
			dev_warn_once(hwmon->dev,
				      "DT missing apple,soc-die-{passive,hot}-millicelsius; macsmc_soc_die has no thermal trips\n");
	}

	if (!hwmon->curr.count && !hwmon->fan.count &&
	    !hwmon->power.count && !hwmon->temp.count &&
	    !hwmon->volt.count && !hwmon->pressure.macsmc_key) {
		dev_err(hwmon->dev,
			"No valid sensors found of any supported type\n");
		return -ENODEV;
	}

	/* Before the channels are described: the guard keys gain a tempN_crit. */
	if (hwmon->fan.count) {
		macsmc_hwmon_parse_guard_keys(hwmon);
		macsmc_hwmon_fans_init_user_control(hwmon);
	}

	macsmc_hwmon_parse_groups(hwmon);
	ret = macsmc_hwmon_create_infos(hwmon);
	if (ret)
		return ret;

	if (hwmon->fan.count) {
		struct apple_smc_key_info info;
		u32 fault_mask = macsmc_hwmon_fan_fault_mask(smc);

		if (fault_mask)
			dev_warn(hwmon->dev, "Fan fault mask (FBAD): %#x\n", fault_mask);

		if (!apple_smc_get_key_info(smc, SMC_KEY(Ftst), &info) &&
		    info.type_code == __SMC_KEY('u', 'i', '8', ' ') &&
		    (info.flags & APPLE_SMC_WRITABLE)) {
			hwmon->fan.unlock_key = SMC_KEY(Ftst);
			hwmon->fan.unlock_readable = !!(info.flags & APPLE_SMC_READABLE);
		}

		/* Runs after the hwmon device is gone, so no write races it. */
		ret = devm_add_action_or_reset(&pdev->dev,
					       macsmc_hwmon_fans_teardown, hwmon);
		if (ret)
			return ret;
	}

	hwmon->chip_info.ops = &macsmc_hwmon_ops;
	hwmon->chip_info.info =
		(const struct hwmon_channel_info *const *)&hwmon->channel_infos;

	hwmon->hwmon_dev = devm_hwmon_device_register_with_info(&pdev->dev,
								"macsmc_hwmon", hwmon,
								&hwmon->chip_info,
								macsmc_hwmon_extra_groups);
	if (IS_ERR(hwmon->hwmon_dev))
		return dev_err_probe(hwmon->dev, PTR_ERR(hwmon->hwmon_dev),
				     "Probing SMC hwmon device failed\n");

	macsmc_hwmon_debugfs_init(hwmon);

	ret = macsmc_hwmon_die_register(hwmon);
	if (ret)
		return ret;

	ret = PTR_ERR_OR_ZERO(macsmc_fan_register(hwmon));
	if (ret)
		return dev_err_probe(hwmon->dev, ret, "Registering active fan cooling failed\n");

	ret = macsmc_hwmon_cpu_owner_init(hwmon);
	if (ret)
		return ret;

	device_enable_async_suspend(hwmon->dev);

	dev_dbg(hwmon->dev, "Registered SMC hwmon device. Sensors:\n");
	dev_dbg(hwmon->dev,
		"Current: %d, Fans: %d, Power: %d, Temperature: %d, Voltage: %d",
		hwmon->curr.count, hwmon->fan.count,
		hwmon->power.count, hwmon->temp.count,
		hwmon->volt.count);

	return 0;
}

static const struct of_device_id macsmc_hwmon_of_table[] = {
	{ .compatible = "apple,smc-hwmon" },
	{}
};
MODULE_DEVICE_TABLE(of, macsmc_hwmon_of_table);

static void macsmc_hwmon_shutdown(struct platform_device *pdev)
{
	struct macsmc_hwmon *hwmon = platform_get_drvdata(pdev);

	if (hwmon)
		macsmc_hwmon_fans_teardown(hwmon);
}

static int macsmc_hwmon_suspend(struct device *dev)
{
	struct macsmc_hwmon *hwmon = dev_get_drvdata(dev);
	int ret;

	ret = macsmc_hwmon_fans_stop(hwmon);
	if (!ret)
		return 0;

	/* PM will not resume the device that vetoed suspend. */
	guard(mutex)(&hwmon->fan.lock);
	hwmon->fan.stopped = false;
	schedule_delayed_work(&hwmon->fan.watch, msecs_to_jiffies(MACSMC_FAN_WATCH_MS));
	return ret;
}

/* Manual requests end at suspend; resume never writes fan keys. */
static int macsmc_hwmon_resume(struct device *dev)
{
	struct macsmc_hwmon *hwmon = dev_get_drvdata(dev);

	scoped_guard(mutex, &hwmon->die_lock)
		hwmon->die_cache_valid = false;

	guard(mutex)(&hwmon->fan.lock);
	hwmon->fan.stopped = false;
	hwmon->fan.temp_valid = false;
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(macsmc_hwmon_pm_ops, macsmc_hwmon_suspend,
				macsmc_hwmon_resume);

static struct platform_driver macsmc_hwmon_driver = {
	.probe = macsmc_hwmon_probe,
	.shutdown = macsmc_hwmon_shutdown,
	.driver = {
		.name = "macsmc-hwmon",
		.of_match_table = macsmc_hwmon_of_table,
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
		.pm = pm_sleep_ptr(&macsmc_hwmon_pm_ops),
	},
};
module_platform_driver(macsmc_hwmon_driver);

#if IS_ENABLED(CONFIG_SENSORS_MACSMC_HWMON_KUNIT_TEST)
#include "macsmc-hwmon-test.c"
#endif

MODULE_DESCRIPTION("Apple Silicon SMC hwmon driver");
MODULE_AUTHOR("James Calligeros <jcalligeros99@gmail.com>");
MODULE_LICENSE("Dual MIT/GPL");
