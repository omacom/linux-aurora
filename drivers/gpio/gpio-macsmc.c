// SPDX-License-Identifier: (GPL-2.0-only OR MIT) AND GPL-2.0-only
/*
 * Apple SMC GPIO driver
 * Copyright The Asahi Linux Contributors
 *
 * This driver implements basic SMC PMU GPIO support that can read inputs
 * and write outputs. Mode changes and IRQ config are not yet implemented.
 */

#include <kunit/static_stub.h>
#include <linux/bitmap.h>
#include <linux/device.h>
#include <linux/gpio/driver.h>
#include <linux/hex.h>
#include <linux/mfd/core.h>
#include <linux/mfd/macsmc.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/soc/apple/t8132.h>
#include <linux/unaligned.h>

#define MAX_GPIO 64

/*
 * J700 resets its trackpad analog front end through the SMC "pcIO" key
 * rather than a gPxx GPIO key. The Apple device tree describes the reset as
 * the platform function pKW8("pcIO", 0x10000, 0x130000): an eight-byte write
 * with 0x10000 in the low word, 0x130000 in the high word and the requested
 * level in bits 15:0. Bits 23:16 of the high word hold the pin number.
 */
#define MACSMC_J700_AFE_RESET_GPIO	19
#define MACSMC_J700_AFE_RESET_LO	0x10000
#define MACSMC_J700_AFE_RESET_HI	0x130000

/* J700 amfm-sunrise function-reg_on: pKW8("pcIO", 0x800000, 0x80000). */
#define MACSMC_J700_RADIO_REG_ON_GPIO	8
#define MACSMC_J700_RADIO_REG_ON_LO	0x800000
#define MACSMC_J700_RADIO_REG_ON_HI	0x80000

/*
 * Fallback for device trees that predate apple,output-templates on gP13: on
 * the T8132 boards (apple_t8132_managed_radio()) and the J716s, gP13 is the
 * radio's power line (ADT /amfm/function-reg_on, on the J716s the N1's
 * pci-bridge0 function-reset), written as this template with the level in its
 * low bits and with no readback. A tree that lists gP13 in
 * apple,output-templates always wins. Remove once a boot loader release that
 * ships the DTB with the property is the oldest one supported.
 */
#define MACSMC_LEGACY_RADIO_REG_ON_GPIO		0x13
#define MACSMC_LEGACY_RADIO_REG_ON_TEMPLATE	0x00800000

/*
 * Commands 0-6 are, presumably, the intended API.
 * Command 0xff lets you get/set the pin configuration in detail directly,
 * but the bit meanings seem not to be stable between devices/PMU hardware
 * versions.
 *
 * We're going to try to make do with the low commands for now.
 * We don't implement pin mode changes at this time.
 */

#define CMD_ACTION	(0 << 24)
#define CMD_OUTPUT	(1 << 24)
#define CMD_INPUT	(2 << 24)
#define CMD_PINMODE	(3 << 24)
#define CMD_IRQ_ENABLE	(4 << 24)
#define CMD_IRQ_ACK	(5 << 24)
#define CMD_IRQ_MODE	(6 << 24)
#define CMD_CONFIG	(0xff << 24)

#define MODE_INPUT	0
#define MODE_OUTPUT	1
#define MODE_VALUE_0	0
#define MODE_VALUE_1	2

#define IRQ_MODE_HIGH		0
#define IRQ_MODE_LOW		1
#define IRQ_MODE_RISING		2
#define IRQ_MODE_FALLING	3
#define IRQ_MODE_BOTH		4

#define CONFIG_MASK	GENMASK(23, 16)
#define CONFIG_VAL	GENMASK(7, 0)

#define CONFIG_OUTMODE	GENMASK(7, 6)
#define CONFIG_IRQMODE	GENMASK(5, 3)
#define CONFIG_PULLDOWN	BIT(2)
#define CONFIG_PULLUP	BIT(1)
#define CONFIG_OUTVAL	BIT(0)

/*
 * Output modes seem to differ depending on the PMU in use... ?
 * j274 / M1 (Sera PMU):
 *   0 = input
 *   1 = output
 *   2 = open drain
 *   3 = disable
 * j314 / M1Pro (Maverick PMU):
 *   0 = input
 *   1 = open drain
 *   2 = output
 *   3 = ?
 */

struct macsmc_gpio {
	struct device *dev;
	struct apple_smc *smc;
	struct gpio_chip gc;

	u64 *output_commands;
	int first_index;
	smc_key base_key;

	bool j700_pcio;
	DECLARE_BITMAP(j700_pcio_level, MAX_GPIO);
	DECLARE_BITMAP(pcio_template_valid, MAX_GPIO);
	u32 pcio_template_lo[MAX_GPIO];
	u32 pcio_template_hi[MAX_GPIO];
	DECLARE_BITMAP(output_template_valid, MAX_GPIO);
	u32 output_template[MAX_GPIO];

	/*
	 * Templated outputs the device tree lists in apple,write-only-outputs:
	 * no readback of the output latch is established for them, so a read
	 * reports the level of the last successful write (output_level, valid
	 * where output_level_known is set). output_lock orders those writes
	 * with the cache.
	 */
	DECLARE_BITMAP(output_write_only, MAX_GPIO);
	DECLARE_BITMAP(output_level_known, MAX_GPIO);
	DECLARE_BITMAP(output_level, MAX_GPIO);
	struct mutex output_lock;
};

static bool macsmc_gpio_is_j700_pcio(struct macsmc_gpio *smcgp,
				     unsigned int offset)
{
	return smcgp->j700_pcio &&
	       (offset == MACSMC_J700_AFE_RESET_GPIO ||
		offset == MACSMC_J700_RADIO_REG_ON_GPIO ||
		test_bit(offset, smcgp->pcio_template_valid));
}

static bool macsmc_gpio_has_output_template(struct macsmc_gpio *smcgp,
					     unsigned int offset)
{
	return test_bit(offset, smcgp->output_template_valid);
}

static bool macsmc_gpio_is_write_only(struct macsmc_gpio *smcgp,
				      unsigned int offset)
{
	return offset < MAX_GPIO && test_bit(offset, smcgp->output_write_only);
}

static int macsmc_gpio_nr(smc_key key)
{
	int low = hex_to_bin(key & 0xff);
	int high = hex_to_bin((key >> 8) & 0xff);

	if (low < 0 || high < 0)
		return -1;

	return low | (high << 4);
}

static int macsmc_gpio_key(smc_key base_key, unsigned int offset)
{
	return base_key | hex_asc_hi(offset) << 8 | hex_asc_lo(offset);
}

static int macsmc_gpio_find_first_gpio_index(struct macsmc_gpio *smcgp)
{
	struct apple_smc *smc = smcgp->smc;
	smc_key key = macsmc_gpio_key(smcgp->base_key, 0);
	smc_key first_key, last_key;
	int start, count, ret;

	/* Return early if the key is out of bounds */
	ret = apple_smc_get_key_by_index(smc, 0, &first_key);
	if (ret)
		return ret;
	if (key <= first_key)
		return -ENODEV;

	ret = apple_smc_get_key_by_index(smc, smc->key_count - 1, &last_key);
	if (ret)
		return ret;
	if (key > last_key)
		return -ENODEV;

	/* Binary search to find index of first SMC key bigger or equal to key */
	start = 0;
	count = smc->key_count;
	while (count > 1) {
		smc_key pkey;
		int pivot = start + ((count - 1) >> 1);

		ret = apple_smc_get_key_by_index(smc, pivot, &pkey);
		if (ret < 0)
			return ret;

		if (pkey == key)
			return pivot;

		pivot++;

		if (pkey < key) {
			count -= pivot - start;
			start = pivot;
		} else {
			count = pivot - start;
		}
	}

	return start;
}

static int macsmc_gpio_get_direction(struct gpio_chip *gc, unsigned int offset)
{
	struct macsmc_gpio *smcgp = gpiochip_get_data(gc);
	smc_key key = macsmc_gpio_key(smcgp->base_key, offset);
	u32 val;
	int ret;

	if (macsmc_gpio_is_j700_pcio(smcgp, offset) ||
	    macsmc_gpio_has_output_template(smcgp, offset))
		return GPIO_LINE_DIRECTION_OUT;

	/* First try reading the explicit pin mode register */
	ret = apple_smc_rw_u32(smcgp->smc, key, CMD_PINMODE, &val);
	if (!ret)
		return (val & MODE_OUTPUT) ? GPIO_LINE_DIRECTION_OUT : GPIO_LINE_DIRECTION_IN;

	/*
	 * Less common IRQ configs cause CMD_PINMODE to fail, and so does open drain mode.
	 * Fall back to reading IRQ mode, which will only succeed for inputs.
	 */
	ret = apple_smc_rw_u32(smcgp->smc, key, CMD_IRQ_MODE, &val);
	return ret ? GPIO_LINE_DIRECTION_OUT : GPIO_LINE_DIRECTION_IN;
}

static int macsmc_gpio_get(struct gpio_chip *gc, unsigned int offset)
{
	struct macsmc_gpio *smcgp = gpiochip_get_data(gc);
	smc_key key = macsmc_gpio_key(smcgp->base_key, offset);
	u32 cmd, val;
	int ret;

	/* No established readback: report only the last successful write. */
	if (macsmc_gpio_is_write_only(smcgp, offset)) {
		mutex_lock(&smcgp->output_lock);
		ret = test_bit(offset, smcgp->output_level_known) ?
		      test_bit(offset, smcgp->output_level) : -EOPNOTSUPP;
		mutex_unlock(&smcgp->output_lock);
		return ret;
	}

	/* Query the SMC output latch; CMD_OUTPUT does not change the line. */
	if (macsmc_gpio_has_output_template(smcgp, offset)) {
		ret = apple_smc_rw_u32(smcgp->smc, key, CMD_OUTPUT, &val);
		if (ret < 0)
			return ret;

		return !!val;
	}

	/* pcIO cannot be read back; report the last level written. */
	if (macsmc_gpio_is_j700_pcio(smcgp, offset))
		return test_bit(offset, smcgp->j700_pcio_level);

	ret = macsmc_gpio_get_direction(gc, offset);
	if (ret < 0)
		return ret;

	if (ret == GPIO_LINE_DIRECTION_OUT)
		cmd = CMD_OUTPUT;
	else
		cmd = CMD_INPUT;

	ret = apple_smc_rw_u32(smcgp->smc, key, cmd, &val);
	if (ret < 0)
		return ret;

	return val ? 1 : 0;
}

static int macsmc_gpio_set(struct gpio_chip *gc, unsigned int offset, int value)
{
	struct macsmc_gpio *smcgp = gpiochip_get_data(gc);
	smc_key key = macsmc_gpio_key(smcgp->base_key, offset);
	int ret;

	if (macsmc_gpio_has_output_template(smcgp, offset)) {
		bool write_only = macsmc_gpio_is_write_only(smcgp, offset);

		if (write_only)
			mutex_lock(&smcgp->output_lock);
		ret = apple_smc_write_u32(smcgp->smc, key,
					  smcgp->output_template[offset] |
					  (value ? 1 : 0));
		if (write_only) {
			/* A failed write keeps the last known level. */
			if (!ret) {
				assign_bit(offset, smcgp->output_level, value);
				assign_bit(offset, smcgp->output_level_known, true);
			}
			mutex_unlock(&smcgp->output_lock);
		}
		if (ret < 0)
			dev_err_ratelimited(smcgp->dev,
					    "templated GPIO %u set to %u failed: %d\n",
					    offset, !!value, ret);
		return ret;
	}

	if (macsmc_gpio_is_j700_pcio(smcgp, offset)) {
		u32 lo, hi;
		u64 payload;

		if (offset == MACSMC_J700_RADIO_REG_ON_GPIO) {
			lo = MACSMC_J700_RADIO_REG_ON_LO;
			hi = MACSMC_J700_RADIO_REG_ON_HI;
		} else if (test_bit(offset, smcgp->pcio_template_valid)) {
			lo = smcgp->pcio_template_lo[offset];
			hi = smcgp->pcio_template_hi[offset];
		} else {
			lo = MACSMC_J700_AFE_RESET_LO;
			hi = MACSMC_J700_AFE_RESET_HI;
		}
		payload = ((u64)hi << 32) | lo | (value ? 1 : 0);

		ret = apple_smc_write_u64(smcgp->smc, SMC_KEY(pcIO), payload);
		if (ret < 0) {
			dev_err_ratelimited(smcgp->dev,
					    "pcIO GPIO %u set to %u failed: %d\n",
					    offset, !!value, ret);
			return ret;
		}
		assign_bit(offset, smcgp->j700_pcio_level, value);
		return 0;
	}

	value |= CMD_OUTPUT;
	ret = apple_smc_write_u32(smcgp->smc, key, CMD_OUTPUT | value);
	if (ret < 0)
		dev_err(smcgp->dev, "GPIO set failed %p4ch = 0x%x\n",
			&key, value);

	return ret;
}

static int macsmc_gpio_get_key_by_index(struct apple_smc *smc, int index,
					smc_key *key)
{
	if (IS_ENABLED(CONFIG_GPIO_MACSMC_KUNIT_TEST))
		KUNIT_STATIC_STUB_REDIRECT(macsmc_gpio_get_key_by_index, smc,
					   index, key);

	return apple_smc_get_key_by_index(smc, index, key);
}

static int macsmc_gpio_init_valid_mask(struct gpio_chip *gc,
				       unsigned long *valid_mask, unsigned int ngpios)
{
	struct macsmc_gpio *smcgp = gpiochip_get_data(gc);
	int count;
	int i;

	count = smcgp->first_index >= 0 &&
		(u32)smcgp->first_index < smcgp->smc->key_count ?
		min_t(u32, smcgp->smc->key_count - smcgp->first_index,
		      MAX_GPIO) : 0;

	bitmap_zero(valid_mask, ngpios);
	if (smcgp->j700_pcio) {
		set_bit(MACSMC_J700_AFE_RESET_GPIO, valid_mask);
		set_bit(MACSMC_J700_RADIO_REG_ON_GPIO, valid_mask);
		bitmap_or(valid_mask, valid_mask, smcgp->pcio_template_valid,
			  ngpios);
	}
	bitmap_or(valid_mask, valid_mask, smcgp->output_template_valid, ngpios);

	for (i = 0; i < count; i++) {
		int ret, gpio_nr;
		smc_key key;

		ret = macsmc_gpio_get_key_by_index(smcgp->smc,
						   smcgp->first_index + i, &key);
		if (ret < 0)
			return ret;

		if (key > macsmc_gpio_key(smcgp->base_key, MAX_GPIO - 1))
			break;

		gpio_nr = macsmc_gpio_nr(key);
		if (gpio_nr < 0 || gpio_nr >= MAX_GPIO) {
			dev_err(smcgp->dev, "Bad GPIO key %p4ch\n", &key);
			continue;
		}

		set_bit(gpio_nr, valid_mask);
	}

	return 0;
}

/* Each DT template identifies one output; its low 16 bits carry the value. */
static int macsmc_pcio_set(struct gpio_chip *gc, unsigned int offset, int value)
{
	struct macsmc_gpio *smcgp = gpiochip_get_data(gc);
	u8 command[8];
	int ret;

	put_unaligned_le64(smcgp->output_commands[offset] | (value ? 1 : 0), command);
	ret = apple_smc_write(smcgp->smc, SMC_KEY(pcIO), command, sizeof(command));
	/* SMC writes return status, not a byte count. */
	return ret < 0 ? ret : 0;
}

static int macsmc_pcio_get(struct gpio_chip *gc, unsigned int offset)
{
	/* The native output command has no established input/readback operation. */
	return -EOPNOTSUPP;
}

static int macsmc_pcio_get_direction(struct gpio_chip *gc, unsigned int offset)
{
	return GPIO_LINE_DIRECTION_OUT;
}

static int macsmc_pcio_probe(struct macsmc_gpio *smcgp)
{
	struct device *dev = smcgp->dev;
	struct apple_smc_key_info info;
	int count, ret;

	/* A board that uses none of the outputs leaves the list out. */
	if (!of_property_present(dev->of_node, "apple,output-commands"))
		return -ENODEV;

	ret = apple_smc_get_key_info(smcgp->smc, SMC_KEY(pcIO), &info);
	if (ret < 0)
		return ret;
	if (info.size != 8 || !(info.flags & APPLE_SMC_WRITABLE))
		return dev_err_probe(dev, -EINVAL, "pcIO is not an eight-byte output key\n");
	count = of_property_count_u64_elems(dev->of_node, "apple,output-commands");
	if (count <= 0 || count > MAX_GPIO)
		return -EINVAL;
	smcgp->output_commands = devm_kcalloc(dev, count, sizeof(u64), GFP_KERNEL);
	if (!smcgp->output_commands)
		return -ENOMEM;
	ret = of_property_read_u64_array(dev->of_node, "apple,output-commands",
					smcgp->output_commands, count);
	if (ret)
		return ret;
	for (int i = 0; i < count; i++) {
		if (smcgp->output_commands[i] & 0xffff)
			return -EINVAL;
		for (int j = 0; j < i; j++)
			if (smcgp->output_commands[i] == smcgp->output_commands[j])
				return -EINVAL;
	}

	smcgp->gc.label = "macsmc-pcio-output";
	smcgp->gc.owner = THIS_MODULE;
	smcgp->gc.get = macsmc_pcio_get;
	smcgp->gc.set = macsmc_pcio_set;
	smcgp->gc.direction_output = macsmc_pcio_set;
	smcgp->gc.get_direction = macsmc_pcio_get_direction;
	smcgp->gc.can_sleep = true;
	smcgp->gc.ngpio = count;
	smcgp->gc.base = -1;
	smcgp->gc.parent = dev;
	return devm_gpiochip_add_data(dev, &smcgp->gc, smcgp);
}

struct macsmc_gpio_of_match_data {
	smc_key base_key;
};

static int macsmc_gpio_parse_templates(struct macsmc_gpio *smcgp)
{
	struct device *dev = smcgp->dev;
	u32 *values;
	int count, i, ret;

	count = device_property_count_u32(dev, "apple,output-templates");
	if (count > 0) {
		if (count % 2)
			return -EINVAL;
		values = devm_kcalloc(dev, count, sizeof(*values), GFP_KERNEL);
		if (!values)
			return -ENOMEM;
		ret = device_property_read_u32_array(dev, "apple,output-templates",
						     values, count);
		if (ret)
			return ret;
		for (i = 0; i < count; i += 2) {
			if (values[i] >= MAX_GPIO)
				return -EINVAL;
			smcgp->output_template[values[i]] = values[i + 1];
			set_bit(values[i], smcgp->output_template_valid);
		}
	}

	count = device_property_count_u32(dev, "apple,pcio-templates");
	if (count > 0) {
		if (count % 3)
			return -EINVAL;
		values = devm_kcalloc(dev, count, sizeof(*values), GFP_KERNEL);
		if (!values)
			return -ENOMEM;
		ret = device_property_read_u32_array(dev, "apple,pcio-templates",
						     values, count);
		if (ret)
			return ret;
		for (i = 0; i < count; i += 3) {
			if (values[i] >= MAX_GPIO)
				return -EINVAL;
			smcgp->pcio_template_lo[values[i]] = values[i + 1];
			smcgp->pcio_template_hi[values[i]] = values[i + 2];
			set_bit(values[i], smcgp->pcio_template_valid);
		}
	}

	/* Write-only outputs: a subset of the templated outputs above. */
	count = device_property_count_u32(dev, "apple,write-only-outputs");
	if (count > 0) {
		if (count > MAX_GPIO)
			return -EINVAL;
		values = devm_kcalloc(dev, count, sizeof(*values), GFP_KERNEL);
		if (!values)
			return -ENOMEM;
		ret = device_property_read_u32_array(dev, "apple,write-only-outputs",
						     values, count);
		if (ret)
			return ret;
		for (i = 0; i < count; i++) {
			if (values[i] >= MAX_GPIO ||
			    !test_bit(values[i], smcgp->output_template_valid))
				return -EINVAL;
			set_bit(values[i], smcgp->output_write_only);
		}
	}

	return 0;
}

static int macsmc_gpio_probe(struct platform_device *pdev)
{
	struct macsmc_gpio *smcgp;
	struct apple_smc *smc = dev_get_drvdata(pdev->dev.parent);
	const struct macsmc_gpio_of_match_data *data = of_device_get_match_data(&pdev->dev);
	smc_key key;
	int ret;

	smcgp = devm_kzalloc(&pdev->dev, sizeof(*smcgp), GFP_KERNEL);
	if (!smcgp)
		return -ENOMEM;

	smcgp->dev = &pdev->dev;
	smcgp->smc = smc;
	if (device_is_compatible(&pdev->dev, "apple,smc-pcio-gpio"))
		return macsmc_pcio_probe(smcgp);
	smcgp->base_key = data ? data->base_key : _SMC_KEY("gP\0\0");
	smcgp->j700_pcio = of_machine_is_compatible("apple,j700") &&
				device_is_compatible(&pdev->dev, "apple,smc-gpio");
	mutex_init(&smcgp->output_lock);
	ret = macsmc_gpio_parse_templates(smcgp);
	if (ret)
		return dev_err_probe(&pdev->dev, ret,
				     "invalid GPIO command templates\n");

	if (smcgp->base_key == (smc_key)_SMC_KEY("gP\0\0") &&
	    !macsmc_gpio_has_output_template(smcgp, MACSMC_LEGACY_RADIO_REG_ON_GPIO) &&
	    (apple_t8132_managed_radio() || of_machine_is_compatible("apple,j716s"))) {
		smcgp->output_template[MACSMC_LEGACY_RADIO_REG_ON_GPIO] =
			MACSMC_LEGACY_RADIO_REG_ON_TEMPLATE;
		set_bit(MACSMC_LEGACY_RADIO_REG_ON_GPIO, smcgp->output_template_valid);
		set_bit(MACSMC_LEGACY_RADIO_REG_ON_GPIO, smcgp->output_write_only);
		dev_info(&pdev->dev, "gP13: no template in the device tree, using the built-in one\n");
	}

	smcgp->first_index = macsmc_gpio_find_first_gpio_index(smcgp);
	if (smcgp->first_index < 0)
		return smcgp->first_index;

	ret = apple_smc_get_key_by_index(smc, smcgp->first_index, &key);
	if (ret < 0)
		return ret;

	if (key > macsmc_gpio_key(smcgp->base_key, MAX_GPIO - 1))
		return -ENODEV;

	dev_info(smcgp->dev, "First GPIO key: %p4ch\n", &key);

	if (device_is_compatible(&pdev->dev, "apple,smc-low-gpio"))
		smcgp->gc.label = "macsmc-pmu-low-gpio";
	else
		smcgp->gc.label = "macsmc-pmu-gpio";
	smcgp->gc.owner = THIS_MODULE;
	smcgp->gc.get = macsmc_gpio_get;
	smcgp->gc.set = macsmc_gpio_set;
	smcgp->gc.get_direction = macsmc_gpio_get_direction;
	smcgp->gc.init_valid_mask = macsmc_gpio_init_valid_mask;
	smcgp->gc.can_sleep = true;
	smcgp->gc.ngpio = MAX_GPIO;
	smcgp->gc.base = -1;
	smcgp->gc.parent = &pdev->dev;

	ret = devm_gpiochip_add_data(&pdev->dev, &smcgp->gc, smcgp);
	if (ret)
		return ret;

	device_enable_async_suspend(&pdev->dev);
	return 0;
}

static const struct macsmc_gpio_of_match_data macsmc_gpio_up_data = {
	.base_key = _SMC_KEY("gP\0\0"),
};

static const struct macsmc_gpio_of_match_data macsmc_gpio_low_data = {
	.base_key = _SMC_KEY("gp\0\0"),
};

static const struct of_device_id macsmc_gpio_of_table[] = {
	{ .compatible = "apple,smc-pcio-gpio" },
	{
		.compatible = "apple,smc-gpio",
		.data = &macsmc_gpio_up_data,
	},
	{
		.compatible = "apple,smc-low-gpio",
		.data = &macsmc_gpio_low_data,
	},
	{}
};
MODULE_DEVICE_TABLE(of, macsmc_gpio_of_table);

static struct platform_driver macsmc_gpio_driver = {
	.driver = {
		.name = "macsmc-gpio",
		.of_match_table = macsmc_gpio_of_table,
	},
	.probe = macsmc_gpio_probe,
};
module_platform_driver(macsmc_gpio_driver);

MODULE_AUTHOR("Hector Martin <marcan@marcan.st>");
MODULE_LICENSE("Dual MIT/GPL");
MODULE_DESCRIPTION("Apple SMC GPIO driver");

#if IS_ENABLED(CONFIG_GPIO_MACSMC_KUNIT_TEST)
#include "gpio-macsmc-test.c"
#endif
