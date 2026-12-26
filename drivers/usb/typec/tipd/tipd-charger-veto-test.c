// SPDX-License-Identifier: GPL-2.0-only
/*
 * KUnit tests for the deep sleep veto of a port whose charger a deep sleep loses
 * (apple,charger-lost-in-deep-sleep).
 */

#include <kunit/device.h>
#include <kunit/static_stub.h>
#include <kunit/test.h>
#include <linux/device.h>
#include <linux/module.h>
#include <linux/property.h>

#include "tps6598x.h"

#define TEST_CONNECTED	FIELD_PREP(TPS_POWER_STATUS_CONNECTION_MASK, 1)
#define TEST_SINK	FIELD_PREP(TPS_POWER_STATUS_SOURCESINK_MASK, 1)

struct tipd_charger_veto_calls {
	unsigned int n;
	struct device *dev;
	bool (*vetoes)(struct device *dev);
	int ret;
};

static int tipd_charger_veto_stub(struct device *dev, bool (*vetoes)(struct device *dev))
{
	struct tipd_charger_veto_calls *calls = kunit_get_current_test()->priv;

	calls->n++;
	calls->dev = dev;
	calls->vetoes = vetoes;
	return calls->ret;
}

/* Each device of a test needs its own name: the name is its driver's. */
static struct device *tipd_charger_veto_device(struct kunit *test, const char *name,
					       bool property)
{
	static const struct property_entry props[] = {
		PROPERTY_ENTRY_BOOL("apple,charger-lost-in-deep-sleep"),
		{ }
	};
	struct device *dev;

	dev = kunit_device_register(test, name);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	if (property)
		KUNIT_ASSERT_EQ(test, device_create_managed_software_node(dev, props, NULL), 0);
	return dev;
}

/* A charger: a partner, with the Mac the sink. Not one the Mac powers, not an empty port. */
static void tipd_charger_attached_test(struct kunit *test)
{
	KUNIT_EXPECT_TRUE(test, tipd_charger_attached(TEST_CONNECTED | TEST_SINK));
	KUNIT_EXPECT_FALSE(test, tipd_charger_attached(TEST_CONNECTED));
	KUNIT_EXPECT_FALSE(test, tipd_charger_attached(TEST_SINK));
	KUNIT_EXPECT_FALSE(test, tipd_charger_attached(0));
}

/* The veto reads the power status the last interrupt left; no driver data yet, no veto. */
static void tipd_charger_veto_answer_test(struct kunit *test)
{
	struct device *dev = tipd_charger_veto_device(test, "tipd-charger-veto-port", true);
	struct tps6598x *tps;

	tps = kunit_kzalloc(test, sizeof(*tps), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, tps);
	tps->dev = dev;

	KUNIT_EXPECT_FALSE(test, cd321x_deep_sleep_loses_charger(dev));

	dev_set_drvdata(dev, tps);
	tps->pwr_status = TEST_CONNECTED | TEST_SINK;
	KUNIT_EXPECT_TRUE(test, cd321x_deep_sleep_loses_charger(dev));
	tps->pwr_status = TEST_CONNECTED;
	KUNIT_EXPECT_FALSE(test, cd321x_deep_sleep_loses_charger(dev));
	tps->pwr_status = 0;
	KUNIT_EXPECT_FALSE(test, cd321x_deep_sleep_loses_charger(dev));
	dev_set_drvdata(dev, NULL);
}

/* Registered only with the property, for this device, with this veto; its error comes back. */
static void tipd_charger_veto_register_test(struct kunit *test)
{
	struct tipd_charger_veto_calls calls = {};
	struct tps6598x tps = {};

	test->priv = &calls;
	kunit_activate_static_stub(test, cd321x_deep_veto_register, tipd_charger_veto_stub);

	tps.dev = tipd_charger_veto_device(test, "tipd-charger-veto-plain", false);
	KUNIT_EXPECT_EQ(test, cd321x_charger_veto_init(&tps), 0);
	KUNIT_EXPECT_EQ(test, calls.n, 0U);

	tps.dev = tipd_charger_veto_device(test, "tipd-charger-veto-port", true);
	KUNIT_EXPECT_EQ(test, cd321x_charger_veto_init(&tps), 0);
	KUNIT_EXPECT_EQ(test, calls.n, 1U);
	KUNIT_EXPECT_PTR_EQ(test, calls.dev, tps.dev);
	KUNIT_EXPECT_TRUE(test, calls.vetoes == cd321x_deep_sleep_loses_charger);

	calls.ret = -ENOMEM;
	KUNIT_EXPECT_EQ(test, cd321x_charger_veto_init(&tps), -ENOMEM);
	KUNIT_EXPECT_EQ(test, calls.n, 2U);
}

static struct kunit_case tipd_charger_veto_test_cases[] = {
	KUNIT_CASE(tipd_charger_attached_test),
	KUNIT_CASE(tipd_charger_veto_answer_test),
	KUNIT_CASE(tipd_charger_veto_register_test),
	{ }
};

static struct kunit_suite tipd_charger_veto_test_suite = {
	.name = "tipd-charger-veto",
	.test_cases = tipd_charger_veto_test_cases,
};
kunit_test_suite(tipd_charger_veto_test_suite);

MODULE_IMPORT_NS("EXPORTED_FOR_KUNIT_TESTING");
MODULE_DESCRIPTION("KUnit tests for the CD321x deep sleep veto for a charger");
MODULE_LICENSE("GPL");
