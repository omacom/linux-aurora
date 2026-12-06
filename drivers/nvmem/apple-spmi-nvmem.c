// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Apple SPMI NVMEM driver
 *
 * Copyright The Asahi Linux Contributors
 */

#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/nvmem-provider.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/spmi.h>
#include <linux/regmap.h>

static const struct regmap_config apple_spmi_regmap_config = {
	.reg_bits	= 16,
	.val_bits	= 8,
	.max_register	= 0xffff,
};

static int apple_spmi_nvmem_read(void *priv, unsigned int offset, void *val,
				 size_t bytes)
{
	struct regmap *map = priv;

	return regmap_bulk_read(map, offset, val, bytes);
}

static int apple_spmi_nvmem_write(void *priv, unsigned int offset, void *val,
				  size_t bytes)
{
	struct regmap *map = priv;

	return regmap_bulk_write(map, offset, val, bytes);
}

/*
 * The PMIC's register file. Its kernel consumers (the RTC, the reboot and boot
 * state) write the cells the device tree declares; through sysfs, only root may
 * read the registers, and nobody may write them.
 */
static struct nvmem_device *apple_spmi_nvmem_register(struct device *dev, struct regmap *regmap)
{
	struct nvmem_config nvmem_cfg = {
		.dev = dev,
		.name = "spmi_nvmem",
		.id = NVMEM_DEVID_AUTO,
		.word_size = 1,
		.stride = 1,
		.size = 0xffff,
		.root_only = true,
		.sysfs_read_only = true,
		.reg_read = apple_spmi_nvmem_read,
		.reg_write = apple_spmi_nvmem_write,
		.priv = regmap,
	};

	return devm_nvmem_register(dev, &nvmem_cfg);
}

static int apple_spmi_nvmem_probe(struct spmi_device *sdev)
{
	struct regmap *regmap;
	struct nvmem_device *provider;

	regmap = devm_regmap_init_spmi_ext(sdev, &apple_spmi_regmap_config);
	if (IS_ERR(regmap))
		return PTR_ERR(regmap);

	provider = apple_spmi_nvmem_register(&sdev->dev, regmap);
	if (IS_ERR(provider))
		return PTR_ERR(provider);
	if (!of_device_is_compatible(sdev->dev.of_node, "apple,baku-pmic") &&
	    !of_device_is_compatible(sdev->dev.of_node, "apple,abbey-pmic") &&
	    !of_device_is_compatible(sdev->dev.of_node, "apple,chapel-pmic") &&
	    !of_device_is_compatible(sdev->dev.of_node, "apple,maverick-pmic") &&
	    !of_device_is_compatible(sdev->dev.of_node, "apple,stowe-pmic") &&
	    !of_device_is_compatible(sdev->dev.of_node, "apple,sera-pmic") &&
	    !of_device_is_compatible(sdev->dev.of_node, "apple,woodcote-pmic"))
		return 0;

	return devm_of_platform_populate(&sdev->dev);
}

static const struct of_device_id apple_spmi_nvmem_id_table[] = {
	{ .compatible = "apple,spmi-nvmem" },
	{ },
};
MODULE_DEVICE_TABLE(of, apple_spmi_nvmem_id_table);

static struct spmi_driver apple_spmi_nvmem_driver = {
	.probe = apple_spmi_nvmem_probe,
	.driver = {
		.name = "apple-spmi-nvmem",
		.of_match_table	= apple_spmi_nvmem_id_table,
	},
};

module_spmi_driver(apple_spmi_nvmem_driver);

MODULE_LICENSE("Dual MIT/GPL");
MODULE_AUTHOR("Hector Martin <marcan@marcan.st>");
MODULE_DESCRIPTION("Apple SPMI NVMEM driver");

#if IS_ENABLED(CONFIG_NVMEM_APPLE_SPMI_KUNIT_TEST)
#include "apple-spmi-nvmem-test.c"
#endif
