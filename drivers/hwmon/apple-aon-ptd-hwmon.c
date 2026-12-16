// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Apple always-on power telemetry (AON PTD).
 *
 * Firmware publishes battery measurements and a package thermal budget in
 * separate records. Read only the records named by the device tree through
 * the fourth (peek) aperture, which does not consume updates.
 */

#include <linux/align.h>
#include <linux/bitfield.h>
#include <linux/hwmon.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/ktime.h>
#include <linux/limits.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/string.h>
#include <linux/units.h>

#define PTD_PEEK_WINDOW		3
#define PTD_SLOT_SIZE		16

/* The battery record: "IFtb", layout version 1, four slots. */
#define PTD_BATT_ID		0x49467462
#define PTD_BATT_MIN_SLOTS	4

#define PTD_BUDGET_ID		0x32504352 /* directory bytes "2PCR" */
#define PTD_BUDGET_VALID	BIT_ULL(1)

/* Words read, from byte 0x10 of the record; see enum ptd_batt_word. */
#define PTD_BATT_FIRST		0x10
#define PTD_BATT_WORDS		2

/* Two identical back-to-back reads make a sample; give up after this many. */
#define PTD_READ_TRIES		8
/* Serve repeated sysfs reads from one sample instead of polling MMIO. */
#define PTD_CACHE_NS		(10 * NSEC_PER_MSEC)

enum ptd_batt_word {
	PTD_BATT_VOLT,		/* 0x10: unsigned Q16.16 millivolts */
	PTD_SYS_POWER,		/* 0x14: unsigned Q16.16 watts */
};

struct apple_ptd_sample {
	u64 word[2];
};

typedef void (*apple_ptd_read_fn)(void *ctx, struct apple_ptd_sample *out);

struct apple_ptd {
	void __iomem *battery;
	void __iomem *budget;
	struct mutex lock;	/* protects sample, valid and stamp */
	struct apple_ptd_sample sample;
	bool valid;
	ktime_t stamp;
};

struct apple_ptd_record {
	u32 id;
	u32 version;
	u32 start;
	u32 slots;
};

static int apple_ptd_validate(const struct apple_ptd_record *battery,
			      const struct apple_ptd_record *budget,
			      resource_size_t window)
{
	u64 capacity = window / PTD_SLOT_SIZE;
	u64 battery_end = 0;

	if (!battery && !budget)
		return -ENODEV;

	if (battery) {
		battery_end = (u64)battery->start + battery->slots;
		if (battery->id != PTD_BATT_ID || battery->version != 1 ||
		    battery->slots < PTD_BATT_MIN_SLOTS ||
		    battery_end > capacity ||
		    (u64)battery->start * PTD_SLOT_SIZE > U32_MAX)
			return -EINVAL;
	}

	if (budget) {
		if (budget->id != PTD_BUDGET_ID || budget->version != 1 ||
		    budget->slots != 1 || budget->start >= capacity ||
		    (u64)budget->start * PTD_SLOT_SIZE > U32_MAX)
			return -EINVAL;
		if (battery && budget->start >= battery->start && budget->start < battery_end)
			return -EINVAL;
	}

	return 0;
}

/*
 * The producer updates the record while we read it, and nothing orders a
 * multi-word read against that. Take a sample only when two back-to-back
 * reads agree.
 */
static int apple_ptd_stable_read(apple_ptd_read_fn read, void *ctx,
				 struct apple_ptd_sample *out)
{
	struct apple_ptd_sample a, b;
	unsigned int i;

	for (i = 0; i < PTD_READ_TRIES; i++) {
		read(ctx, &a);
		read(ctx, &b);
		if (!memcmp(&a, &b, sizeof(a))) {
			*out = a;
			return 0;
		}
	}
	return -EAGAIN;
}

/* Unsigned Q16.16 to @scale units per unit, truncated. */
static int apple_ptd_uq16(u32 raw, u32 scale, long *val)
{
	u64 v = ((u64)raw * scale) >> 16;

	if (v > LONG_MAX)
		return -EOVERFLOW;
	*val = v;
	return 0;
}

static int apple_ptd_convert(const struct apple_ptd_sample *s,
			     enum hwmon_sensor_types type, int channel,
			     long *val)
{
	if (channel)
		return -EOPNOTSUPP;

	switch (type) {
	case hwmon_in:
		/* The voltage word is already in millivolts. */
		return apple_ptd_uq16(s->word[PTD_BATT_VOLT], 1, val);
	case hwmon_power:
		return apple_ptd_uq16(s->word[PTD_SYS_POWER], MICRO, val);
	default:
		return -EOPNOTSUPP;
	}
}

static void apple_ptd_peek(void *ctx, struct apple_ptd_sample *out)
{
	struct apple_ptd *ptd = ctx;
	void __iomem *base = ptd->battery + PTD_BATT_FIRST;
	unsigned int i;

	for (i = 0; i < PTD_BATT_WORDS; i++)
		out->word[i] = readl(base + 4 * i);
}

static void apple_ptd_peek_budget(void *ctx, struct apple_ptd_sample *out)
{
	struct apple_ptd *ptd = ctx;

	out->word[0] = readq(ptd->budget);
	out->word[1] = readq(ptd->budget + sizeof(u64));
}

/* Convert positive finite binary16 watts to whole microwatts. */
static int apple_ptd_budget_uw(const struct apple_ptd_sample *s, u64 *value)
{
	u16 raw = s->word[0];
	int exponent = FIELD_GET(GENMASK(14, 10), raw);
	u64 mantissa = FIELD_GET(GENMASK(9, 0), raw);
	int shift;

	if (!(s->word[1] & PTD_BUDGET_VALID) || !raw ||
	    (raw & BIT(15)) || exponent == 31)
		return -ENODATA;

	if (exponent)
		mantissa += BIT(10);
	shift = max(exponent, 1) - 25;
	mantissa *= MICRO;
	*value = shift < 0 ? mantissa >> -shift : mantissa << shift;
	return 0;
}

static int apple_ptd_read(struct device *dev, enum hwmon_sensor_types type,
			  u32 attr, int channel, long *val)
{
	struct apple_ptd *ptd = dev_get_drvdata(dev);
	ktime_t now = ktime_get_boottime();
	struct apple_ptd_sample sample;
	u64 budget;
	int ret = 0;

	if (type == hwmon_power && attr == hwmon_power_cap) {
		ret = apple_ptd_stable_read(apple_ptd_peek_budget, ptd, &sample);
		if (ret)
			return ret;
		ret = apple_ptd_budget_uw(&sample, &budget);
		if (!ret)
			*val = budget;
		return ret;
	}

	mutex_lock(&ptd->lock);
	if (!ptd->valid || ktime_to_ns(ktime_sub(now, ptd->stamp)) >= PTD_CACHE_NS) {
		ret = apple_ptd_stable_read(apple_ptd_peek, ptd, &ptd->sample);
		ptd->valid = !ret;
		ptd->stamp = now;
	}
	if (!ret)
		ret = apple_ptd_convert(&ptd->sample, type, channel, val);
	mutex_unlock(&ptd->lock);
	return ret;
}

static int apple_ptd_read_string(struct device *dev,
				 enum hwmon_sensor_types type, u32 attr,
				 int channel, const char **str)
{
	const struct apple_ptd *ptd = dev_get_drvdata(dev);

	if (type == hwmon_in)
		*str = "Battery";
	else if (ptd->battery && !channel)
		*str = "Battery power";
	else
		*str = "Package Thermal Budget";
	return 0;
}

static umode_t apple_ptd_is_visible(const void *data,
				    enum hwmon_sensor_types type, u32 attr,
				    int channel)
{
	const struct apple_ptd *ptd = data;

	if (type == hwmon_in)
		return ptd->battery ? 0444 : 0;
	if (type != hwmon_power)
		return 0;
	if (!channel && ptd->battery)
		return attr == hwmon_power_cap ? 0 : 0444;
	if (ptd->budget && channel == !!ptd->battery && attr != hwmon_power_input)
		return 0444;
	return 0;
}

static const struct hwmon_channel_info * const apple_ptd_info[] = {
	HWMON_CHANNEL_INFO(in, HWMON_I_INPUT | HWMON_I_LABEL),
	HWMON_CHANNEL_INFO(power, HWMON_P_INPUT | HWMON_P_CAP | HWMON_P_LABEL,
			   HWMON_P_CAP | HWMON_P_LABEL),
	NULL
};

static const struct hwmon_ops apple_ptd_ops = {
	.is_visible = apple_ptd_is_visible,
	.read = apple_ptd_read,
	.read_string = apple_ptd_read_string,
};

static const struct hwmon_chip_info apple_ptd_chip = {
	.ops = &apple_ptd_ops,
	.info = apple_ptd_info,
};

static int apple_ptd_parse(struct device_node *np, const char *name,
			   struct apple_ptd_record *record)
{
	u32 row[4];
	int ret;

	ret = of_property_read_variable_u32_array(np, name, row, ARRAY_SIZE(row),
						  ARRAY_SIZE(row));
	if (ret < 0)
		return -EINVAL;

	record->id = row[0];
	record->version = row[1];
	record->start = row[2];
	record->slots = row[3];
	return 0;
}

static int apple_ptd_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct apple_ptd_record battery, budget;
	struct device_node *np = dev->of_node;
	bool has_battery, has_budget;
	void __iomem *peek;
	struct device *hwmon;
	struct apple_ptd *ptd;
	struct resource *res;
	int ret;

	has_battery = of_property_present(np, "apple,battery-record");
	has_budget = of_property_present(np, "apple,power-budget-record");
	if (!has_budget && !has_battery)
		return -ENODEV;
	if (has_battery && apple_ptd_parse(np, "apple,battery-record", &battery))
		return dev_err_probe(dev, -EINVAL, "invalid battery record row\n");
	if (has_budget && apple_ptd_parse(np, "apple,power-budget-record", &budget))
		return dev_err_probe(dev, -EINVAL, "invalid budget record row\n");

	ptd = devm_kzalloc(dev, sizeof(*ptd), GFP_KERNEL);
	if (!ptd)
		return -ENOMEM;

	res = platform_get_resource(pdev, IORESOURCE_MEM, PTD_PEEK_WINDOW);
	if (!res)
		return dev_err_probe(dev, -EINVAL, "no peek window\n");
	if (has_budget && !IS_ALIGNED(res->start, sizeof(u64)))
		return dev_err_probe(dev, -EINVAL, "misaligned peek window\n");

	ret = apple_ptd_validate(has_battery ? &battery : NULL,
				 has_budget ? &budget : NULL, resource_size(res));
	if (ret)
		return dev_err_probe(dev, ret, "invalid telemetry record layout\n");

	peek = devm_ioremap_resource(dev, res);
	if (IS_ERR(peek))
		return PTR_ERR(peek);
	if (has_battery)
		ptd->battery = peek + (u64)battery.start * PTD_SLOT_SIZE;
	if (has_budget)
		ptd->budget = peek + (u64)budget.start * PTD_SLOT_SIZE;

	ret = devm_mutex_init(dev, &ptd->lock);
	if (ret)
		return ret;

	hwmon = devm_hwmon_device_register_with_info(dev, "apple_aon_ptd", ptd,
						     &apple_ptd_chip, NULL);
	if (IS_ERR(hwmon))
		return PTR_ERR(hwmon);

	device_enable_async_suspend(dev);
	return 0;
}

static const struct of_device_id apple_ptd_of_match[] = {
	{ .compatible = "apple,t6041-aon-ptd" },
	{ .compatible = "apple,t6050-aon-ptd" },
	{ .compatible = "apple,t8132-aon-ptd" },
	{ .compatible = "apple,t8142-aon-ptd" },
	{ .compatible = "apple,t8152-aon-ptd" },
	{}
};
MODULE_DEVICE_TABLE(of, apple_ptd_of_match);

static struct platform_driver apple_ptd_driver = {
	.probe = apple_ptd_probe,
	.driver = {
		.name = "apple-aon-ptd-hwmon",
		.of_match_table = apple_ptd_of_match,
	},
};
module_platform_driver(apple_ptd_driver);

#if IS_ENABLED(CONFIG_SENSORS_APPLE_AON_PTD_KUNIT_TEST)
#include "apple-aon-ptd-hwmon-test.c"
#endif

MODULE_DESCRIPTION("Apple AON PTD read-only power telemetry");
MODULE_LICENSE("Dual MIT/GPL");
