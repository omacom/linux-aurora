// SPDX-License-Identifier: GPL-2.0
/*
 * Simple Power-Managed Bus Driver
 *
 * Copyright (C) 2014-2015 Glider bvba
 *
 * This file is subject to the terms and conditions of the GNU General Public
 * License.  See the file "COPYING" in the main directory of this archive
 * for more details.
 */

#include <linux/clk.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_device.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>

struct simple_pm_bus {
	struct clk_bulk_data *clks;
	int num_clks;
};

static int simple_pm_bus_probe(struct platform_device *pdev)
{
	const struct device *dev = &pdev->dev;
	const struct of_dev_auxdata *lookup = dev_get_platdata(dev);
	struct device_node *np = dev->of_node;
	const struct of_device_id *match;
	struct simple_pm_bus *bus;

	/*
	 * Allow user to use driver_override to bind this driver to a
	 * transparent bus device which has a different compatible string
	 * that's not listed in simple_pm_bus_of_match. We don't want to do any
	 * of the simple-pm-bus tasks for these devices, so return early.
	 */
	if (device_has_driver_override(&pdev->dev))
		return 0;

	match = of_match_device(dev->driver->of_match_table, dev);
	/*
	 * These are transparent bus devices (not simple-pm-bus matches) that
	 * have their child nodes populated automatically.  So, don't need to
	 * do anything more. We only match with the device if this driver is
	 * the most specific match because we don't want to incorrectly bind to
	 * a device that has a more specific driver.
	 */
	if (match && match->data) {
		if (of_property_match_string(np, "compatible", match->compatible) == 0)
			return 0;
		else
			return -ENODEV;
	}

	bus = devm_kzalloc(&pdev->dev, sizeof(*bus), GFP_KERNEL);
	if (!bus)
		return -ENOMEM;

	bus->num_clks = devm_clk_bulk_get_all(&pdev->dev, &bus->clks);
	if (bus->num_clks < 0)
		return dev_err_probe(&pdev->dev, bus->num_clks, "failed to get clocks\n");

	dev_set_drvdata(&pdev->dev, bus);

	dev_dbg(&pdev->dev, "%s\n", __func__);

	pm_runtime_enable(&pdev->dev);

	if (np)
		of_platform_populate(np, NULL, lookup, &pdev->dev);

	return 0;
}

static void simple_pm_bus_remove(struct platform_device *pdev)
{
	const void *data = of_device_get_match_data(&pdev->dev);

	if (device_has_driver_override(&pdev->dev) || data)
		return;

	dev_dbg(&pdev->dev, "%s\n", __func__);

	pm_runtime_disable(&pdev->dev);
}

static int simple_pm_bus_runtime_suspend(struct device *dev)
{
	struct simple_pm_bus *bus = dev_get_drvdata(dev);

	clk_bulk_disable_unprepare(bus->num_clks, bus->clks);

	return 0;
}

static int simple_pm_bus_runtime_resume(struct device *dev)
{
	struct simple_pm_bus *bus = dev_get_drvdata(dev);
	int ret;

	ret = clk_bulk_prepare_enable(bus->num_clks, bus->clks);
	if (ret) {
		dev_err(dev, "failed to enable clocks: %d\n", ret);
		return ret;
	}

	return 0;
}

static int simple_pm_bus_suspend(struct device *dev)
{
	struct simple_pm_bus *bus = dev_get_drvdata(dev);

	if (!bus)
		return 0;

	return pm_runtime_force_suspend(dev);
}

static int simple_pm_bus_resume(struct device *dev)
{
	struct simple_pm_bus *bus = dev_get_drvdata(dev);

	if (!bus)
		return 0;

	return pm_runtime_force_resume(dev);
}

static const struct dev_pm_ops simple_pm_bus_pm_ops = {
	RUNTIME_PM_OPS(simple_pm_bus_runtime_suspend, simple_pm_bus_runtime_resume, NULL)
	NOIRQ_SYSTEM_SLEEP_PM_OPS(simple_pm_bus_suspend, simple_pm_bus_resume)
};

#define ONLY_BUS	((void *) 1) /* Match if the device is only a bus. */

static const struct of_device_id simple_pm_bus_of_match[] = {
	{ .compatible = "simple-pm-bus", },
	{ .compatible = "simple-bus",	.data = ONLY_BUS },
	{ .compatible = "simple-mfd",	.data = ONLY_BUS },
	{ .compatible = "isa",		.data = ONLY_BUS },
	{ .compatible = "arm,amba-bus",	.data = ONLY_BUS },
	{ .compatible = "apple,s5l8960x-pmgr",	.data = ONLY_BUS },
	{ .compatible = "apple,t7000-pmgr",	.data = ONLY_BUS },
	{ .compatible = "apple,s8000-pmgr",	.data = ONLY_BUS },
	{ .compatible = "apple,t8010-pmgr",	.data = ONLY_BUS },
	{ .compatible = "apple,t8015-pmgr",	.data = ONLY_BUS },
	{ .compatible = "apple,t8103-pmgr",	.data = ONLY_BUS },
	{ .compatible = "apple,t8112-pmgr",	.data = ONLY_BUS },
	{ .compatible = "apple,t8122-pmgr",	.data = ONLY_BUS },
	{ .compatible = "apple,t8132-pmgr",	.data = ONLY_BUS },
	{ .compatible = "apple,t8140-pmgr",	.data = ONLY_BUS },
	{ .compatible = "apple,t8142-pmgr",	.data = ONLY_BUS },
	{ .compatible = "apple,t8152-pmgr",	.data = ONLY_BUS },
	{ .compatible = "apple,t6000-pmgr",	.data = ONLY_BUS },
	{ .compatible = "apple,t6020-pmgr",	.data = ONLY_BUS },
	{ .compatible = "apple,t6030-pmgr",	.data = ONLY_BUS },
	{ .compatible = "apple,t6031-pmgr",	.data = ONLY_BUS },
	{ .compatible = "apple,t6041-pmgr",	.data = ONLY_BUS },
	{ .compatible = "apple,t6050-pmgr",	.data = ONLY_BUS },
	{ .compatible = "fsl,ls1021a-scfg", },
	{ .compatible = "fsl,ls1043a-scfg", },
	{ .compatible = "fsl,ls1046a-scfg", },
	{ .compatible = "fsl,ls1088a-isc", },
	{ .compatible = "fsl,ls2080a-isc", },
	{ .compatible = "fsl,lx2160a-isc", },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, simple_pm_bus_of_match);

static struct platform_driver simple_pm_bus_driver = {
	.probe = simple_pm_bus_probe,
	.remove = simple_pm_bus_remove,
	.driver = {
		.name = "simple-pm-bus",
		.of_match_table = simple_pm_bus_of_match,
		.pm = pm_ptr(&simple_pm_bus_pm_ops),
	},
};

module_platform_driver(simple_pm_bus_driver);

MODULE_DESCRIPTION("Simple Power-Managed Bus Driver");
MODULE_AUTHOR("Geert Uytterhoeven <geert+renesas@glider.be>");

#if IS_BUILTIN(CONFIG_KUNIT) && !defined(MODULE)
#include <kunit/test.h>

static int simple_pm_bus_kunit_probe(struct kunit *test, const char *compat,
				     size_t compat_len, const char *override)
{
	char compat_name[] = "compatible";
	struct property prop = {
		.name = compat_name,
		.length = compat_len,
	};
	struct device_node *np;
	struct platform_device *pdev;
	int ret;

	prop.value = kunit_kzalloc(test, compat_len, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, prop.value);
	memcpy(prop.value, compat, compat_len);

	np = kunit_kzalloc(test, sizeof(*np), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, np);
	np->properties = &prop;

	pdev = kunit_kzalloc(test, sizeof(*pdev), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, pdev);
	spin_lock_init(&pdev->dev.driver_override.lock);
	pdev->dev.of_node = np;
	pdev->dev.driver = &simple_pm_bus_driver.driver;
	pdev->dev.driver_override.name = override;

	ret = simple_pm_bus_probe(pdev);
	KUNIT_EXPECT_NULL(test, dev_get_drvdata(&pdev->dev));
	return ret;
}

static void simple_pm_bus_test_apple_pmgr_compat(struct kunit *test)
{
	static const char t6050[] =
		"apple,t6050-pmgr\0apple,t8103-pmgr\0syscon\0simple-mfd";
	static const char t8142[] =
		"apple,t8142-pmgr\0apple,t8103-pmgr\0syscon\0simple-mfd";
	static const char t8152[] =
		"apple,t8152-pmgr\0apple,t8103-pmgr\0syscon\0simple-mfd";
	static const char t8103[] =
		"apple,t8103-pmgr\0apple,pmgr\0syscon\0simple-mfd";

	KUNIT_EXPECT_EQ(test,
			simple_pm_bus_kunit_probe(test, t6050, sizeof(t6050),
						  NULL),
			0);
	KUNIT_EXPECT_EQ(test,
			simple_pm_bus_kunit_probe(test, t8142, sizeof(t8142),
						  NULL),
			0);
	KUNIT_EXPECT_EQ(test,
			simple_pm_bus_kunit_probe(test, t8152, sizeof(t8152),
						  NULL),
			0);
	KUNIT_EXPECT_EQ(test,
			simple_pm_bus_kunit_probe(test, t8103, sizeof(t8103),
						  NULL),
			0);
}

static void simple_pm_bus_test_specific_driver_guard(struct kunit *test)
{
	static const char future[] =
		"apple,future-pmgr\0apple,t8103-pmgr\0syscon\0simple-mfd";
	static const char dedicated[] =
		"vendor,dedicated\0simple-mfd";

	KUNIT_EXPECT_EQ(test,
			simple_pm_bus_kunit_probe(test, future, sizeof(future),
						  NULL),
			-ENODEV);
	KUNIT_EXPECT_EQ(test,
			simple_pm_bus_kunit_probe(test, dedicated,
						  sizeof(dedicated), NULL),
			-ENODEV);
	KUNIT_EXPECT_EQ(test,
			simple_pm_bus_kunit_probe(test, dedicated,
						  sizeof(dedicated),
						  "simple-pm-bus"),
			0);
}

static struct kunit_case simple_pm_bus_test_cases[] = {
	KUNIT_CASE(simple_pm_bus_test_apple_pmgr_compat),
	KUNIT_CASE(simple_pm_bus_test_specific_driver_guard),
	{}
};

static struct kunit_suite simple_pm_bus_test_suite = {
	.name = "simple_pm_bus_apple_pmgr",
	.test_cases = simple_pm_bus_test_cases,
};

kunit_test_suite(simple_pm_bus_test_suite);
#endif
