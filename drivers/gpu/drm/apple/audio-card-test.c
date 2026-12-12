// SPDX-License-Identifier: GPL-2.0-only OR MIT
/* Included by audio.c: what the DCP reports reaches the card until it is unbound. */
#include <kunit/device.h>
#include <kunit/platform_device.h>
#include <kunit/test.h>

static void dcpaud_card_unbound_test(struct kunit *test)
{
	struct dcp_audio *dcpaud = kunit_kzalloc(test, sizeof(*dcpaud), GFP_KERNEL);
	struct platform_device *pdev;

	KUNIT_ASSERT_NOT_NULL(test, dcpaud);
	pdev = kunit_platform_device_alloc(test, "dcpaud-card", PLATFORM_DEVID_AUTO);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, pdev);
	KUNIT_ASSERT_EQ(test, kunit_platform_device_add(test, pdev), 0);
	platform_set_drvdata(pdev, dcpaud);
	dcpaud->dev = &pdev->dev;
	dcpaud->port_name = "Test";
	dcpaud->port_id = "Test";
	mutex_init(&dcpaud->data_lock);
#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T6030_AUDIO)
	mutex_init(&dcpaud->link_lock);
	INIT_WORK(&dcpaud->stale_work, dcpaud_stale_work);
	dcpaud->native_link = true;
#endif
	INIT_DELAYED_WORK(&dcpaud->void_work, dcpaud_void_work);
	KUNIT_ASSERT_EQ(test, dcpaud_init_snd_card(dcpaud), 0);

	dcpaud_connect(pdev, true);
	KUNIT_EXPECT_TRUE(test, dcpaud->connected);
	dcpaud_disconnect(pdev);
	KUNIT_EXPECT_FALSE(test, dcpaud->connected);
	dcpaud_connect(pdev, true);

	dcpaud_comp_unbind(&pdev->dev, NULL, NULL);
	KUNIT_EXPECT_NULL(test, dcpaud->card);
	KUNIT_EXPECT_FALSE(test, dcpaud->connected);
	/* The DCP, unbound after it, still reports. */
	dcpaud_disconnect(pdev);
	dcpaud_connect(pdev, true);
	KUNIT_EXPECT_FALSE(test, dcpaud->connected);
	dcpaud_refresh_eld(pdev);
#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T6030_AUDIO)
	KUNIT_EXPECT_FALSE(test, work_pending(&dcpaud->stale_work));
#endif
}

struct dcpaud_void_free_probe {
	struct dcp_audio *dcpaud;
	bool freed;
	bool pending_at_free;
};

static void dcpaud_void_card_free(struct snd_card *card)
{
	struct dcpaud_void_free_probe *probe = card->private_data;

	probe->freed = true;
	probe->pending_at_free = delayed_work_pending(&probe->dcpaud->void_work);
}

static struct dcp_audio *dcpaud_card_test_setup(struct kunit *test,
						struct platform_device **pdev_out)
{
	struct dcp_audio *dcpaud = kunit_kzalloc(test, sizeof(*dcpaud), GFP_KERNEL);
	struct platform_device *pdev;

	KUNIT_ASSERT_NOT_NULL(test, dcpaud);
	pdev = kunit_platform_device_alloc(test, "dcpaud-card", PLATFORM_DEVID_AUTO);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, pdev);
	KUNIT_ASSERT_EQ(test, kunit_platform_device_add(test, pdev), 0);
	platform_set_drvdata(pdev, dcpaud);
	dcpaud->dev = &pdev->dev;
	dcpaud->port_name = "Test";
	dcpaud->port_id = "Test";
	mutex_init(&dcpaud->data_lock);
#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T6030_AUDIO)
	mutex_init(&dcpaud->link_lock);
	INIT_WORK(&dcpaud->stale_work, dcpaud_stale_work);
	dcpaud->native_link = true;
#endif
	INIT_DELAYED_WORK(&dcpaud->void_work, dcpaud_void_work);
	KUNIT_ASSERT_EQ(test, dcpaud_init_snd_card(dcpaud), 0);
	*pdev_out = pdev;
	return dcpaud;
}

static void dcpaud_unbind_cancels_void_work_test(struct kunit *test)
{
	struct platform_device *pdev;
	struct dcp_audio *dcpaud = dcpaud_card_test_setup(test, &pdev);
	struct dcpaud_void_free_probe probe = { .dcpaud = dcpaud };

	dcpaud->card->private_data = &probe;
	dcpaud->card->private_free = dcpaud_void_card_free;
	schedule_delayed_work(&dcpaud->void_work, msecs_to_jiffies(60000));
	KUNIT_ASSERT_TRUE(test, delayed_work_pending(&dcpaud->void_work));

	dcpaud_comp_unbind(&pdev->dev, NULL, NULL);

	KUNIT_EXPECT_TRUE(test, probe.freed);
	KUNIT_EXPECT_FALSE(test, probe.pending_at_free);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&dcpaud->void_work));
	cancel_delayed_work_sync(&dcpaud->void_work);
}

static void dcpaud_quiesce_standalone_cancels_void_work_before_free_test(struct kunit *test)
{
	struct platform_device *pdev;
	struct dcp_audio *dcpaud = dcpaud_card_test_setup(test, &pdev);
	struct dcpaud_void_free_probe probe = { .dcpaud = dcpaud };

	dcpaud->card->private_data = &probe;
	dcpaud->card->private_free = dcpaud_void_card_free;
	schedule_delayed_work(&dcpaud->void_work, msecs_to_jiffies(60000));
	KUNIT_ASSERT_TRUE(test, delayed_work_pending(&dcpaud->void_work));

	dcpaud_quiesce_standalone(dcpaud, pdev, true);

	KUNIT_EXPECT_TRUE(test, probe.freed);
	KUNIT_EXPECT_FALSE(test, probe.pending_at_free);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&dcpaud->void_work));
	KUNIT_EXPECT_NULL(test, dcpaud->card);
	cancel_delayed_work_sync(&dcpaud->void_work);
}

static struct kunit_case dcpaud_card_cases[] = {
	KUNIT_CASE(dcpaud_card_unbound_test),
	KUNIT_CASE(dcpaud_unbind_cancels_void_work_test),
	KUNIT_CASE(dcpaud_quiesce_standalone_cancels_void_work_before_free_test),
	{}
};

static struct kunit_suite dcpaud_card_suite = {
	.name = "apple-dcpaud-card",
	.test_cases = dcpaud_card_cases,
};

kunit_test_suite(dcpaud_card_suite);
