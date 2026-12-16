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
	kref_init(&dcpaud->refcount);
	dcpaud->dev = &pdev->dev;
	dcpaud->port_name = "Test";
	dcpaud->port_id = "Test";
	mutex_init(&dcpaud->data_lock);
	mutex_init(&dcpaud->runtime_lock);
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
	void (*orig_free)(struct snd_card *card);
	void *orig_data;
	bool freed;
	bool pending_at_free;
};

static void dcpaud_void_card_free(struct snd_card *card)
{
	struct dcpaud_void_free_probe *probe = card->private_data;

	probe->freed = true;
	probe->pending_at_free = delayed_work_pending(&probe->dcpaud->void_work);
	card->private_data = probe->orig_data;
	if (probe->orig_free)
		probe->orig_free(card);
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
	kref_init(&dcpaud->refcount);
	dcpaud->dev = &pdev->dev;
	dcpaud->port_name = "Test";
	dcpaud->port_id = "Test";
	mutex_init(&dcpaud->data_lock);
	mutex_init(&dcpaud->runtime_lock);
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

static void dcpaud_disconnect_after_close_test(struct kunit *test)
{
	struct platform_device *pdev;
	struct dcp_audio *dcpaud = dcpaud_card_test_setup(test, &pdev);
	struct snd_pcm_substream *sub = dcpaud->substream;
	struct snd_pcm_runtime *runtime;

	runtime = kunit_kzalloc(test, sizeof(*runtime), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, runtime);
	runtime->status = kunit_kzalloc(test, sizeof(*runtime->status), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, runtime->status);
	init_waitqueue_head(&runtime->sleep);
	init_waitqueue_head(&runtime->tsleep);
	sub->runtime = runtime;
	KUNIT_EXPECT_EQ(test, dcp_pcm_open(sub), 0);

	dcpaud_connect(pdev, true);
	__snd_pcm_set_state(runtime, SNDRV_PCM_STATE_SETUP);
	dcpaud_disconnect(pdev);
	KUNIT_EXPECT_EQ(test, runtime->state, SNDRV_PCM_STATE_DISCONNECTED);

	/* ALSA leaves runtime attached between .close and detach. */
	dcpaud_connect(pdev, true);
	__snd_pcm_set_state(runtime, SNDRV_PCM_STATE_SETUP);
	KUNIT_EXPECT_EQ(test, dcp_pcm_close(sub), 0);
	dcpaud_disconnect(pdev);
	KUNIT_EXPECT_EQ(test, runtime->state, SNDRV_PCM_STATE_SETUP);

	sub->runtime = NULL;
	dcpaud_comp_unbind(&pdev->dev, NULL, NULL);
}

static void dcpaud_unbind_cancels_void_work_test(struct kunit *test)
{
	struct platform_device *pdev;
	struct dcp_audio *dcpaud = dcpaud_card_test_setup(test, &pdev);
	struct dcpaud_void_free_probe probe = { .dcpaud = dcpaud };

	probe.orig_data = dcpaud->card->private_data;
	probe.orig_free = dcpaud->card->private_free;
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

	probe.orig_data = dcpaud->card->private_data;
	probe.orig_free = dcpaud->card->private_free;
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

struct dcpaud_bind_test_ctx {
	struct platform_device *dcp_pdev;
	struct platform_device *dma_pdev;
};

static struct dcpaud_bind_test_ctx *dcpaud_bind_current;

static int dcpaud_test_lookup_devices(struct device *dev,
				      struct dcp_audio *dcpaud,
				      struct platform_device **dcp_pdev_out,
				      struct platform_device **dma_pdev_out)
{
	dcpaud->port_name = "Test";
	dcpaud->port_id = "Test";
	get_device(&dcpaud_bind_current->dcp_pdev->dev);
	get_device(&dcpaud_bind_current->dma_pdev->dev);
	*dcp_pdev_out = dcpaud_bind_current->dcp_pdev;
	*dma_pdev_out = dcpaud_bind_current->dma_pdev;
	return 0;
}

static int dcpaud_test_enable_rpm_fail(struct dcp_audio *dcpaud)
{
	return -ENOMEM;
}

static void dcpaud_restore_hdmi_audio(void *data)
{
	hdmi_audio = (bool)(unsigned long)data;
}

static void dcpaud_bind_test_setup_devs(struct kunit *test,
					struct dcpaud_bind_test_ctx *ctx,
					struct platform_device **pdev_out)
{
	struct apple_dcp *dcp;
	struct platform_device *pdev;

	pdev = kunit_platform_device_alloc(test, "dcpaud-bind",
					   PLATFORM_DEVID_AUTO);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, pdev);
	KUNIT_ASSERT_EQ(test, kunit_platform_device_add(test, pdev), 0);

	ctx->dcp_pdev = kunit_platform_device_alloc(test, "dcpaud-dcp",
						    PLATFORM_DEVID_AUTO);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, ctx->dcp_pdev);
	KUNIT_ASSERT_EQ(test, kunit_platform_device_add(test, ctx->dcp_pdev), 0);

	dcp = kunit_kzalloc(test, sizeof(*dcp), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dcp);
	platform_set_drvdata(ctx->dcp_pdev, dcp);

	ctx->dma_pdev = kunit_platform_device_alloc(test, "dcpaud-dma",
						    PLATFORM_DEVID_AUTO);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, ctx->dma_pdev);
	KUNIT_ASSERT_EQ(test, kunit_platform_device_add(test, ctx->dma_pdev), 0);

	dcpaud_bind_current = ctx;
	kunit_activate_static_stub(test, dcpaud_lookup_devices,
				   dcpaud_test_lookup_devices);
	*pdev_out = pdev;
}

static void dcpaud_bind_unbind_device_refs_test(struct kunit *test)
{
	struct dcpaud_bind_test_ctx ctx = { };
	struct platform_device *pdev;
	struct dcp_audio *dcpaud;
	bool saved_hdmi_audio = hdmi_audio;
	unsigned int dcp_base, dma_base;
	void *group;

	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test,
						  dcpaud_restore_hdmi_audio,
						  (void *)(unsigned long)saved_hdmi_audio),
			0);
	dcpaud_bind_test_setup_devs(test, &ctx, &pdev);

	group = devres_open_group(&pdev->dev, NULL, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, group);
	dcpaud = dcpaud_alloc(&pdev->dev);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dcpaud);
	platform_set_drvdata(pdev, dcpaud);

	dcp_base = kref_read(&ctx.dcp_pdev->dev.kobj.kref);
	dma_base = kref_read(&ctx.dma_pdev->dev.kobj.kref);

	/* Component bind + unbind must drop both device refs cleanly. */
	KUNIT_ASSERT_EQ(test, dcpaud_bind(&pdev->dev), 0);
	KUNIT_ASSERT_NOT_NULL(test, dcpaud->card);
	dcpaud_comp_unbind(&pdev->dev, NULL, NULL);
	device_link_wait_removal();
	KUNIT_EXPECT_NULL(test, dcpaud->dcp_dev);
	KUNIT_EXPECT_NULL(test, dcpaud->dma_dev);
	KUNIT_EXPECT_EQ(test, kref_read(&ctx.dcp_pdev->dev.kobj.kref),
			dcp_base);
	KUNIT_EXPECT_EQ(test, kref_read(&ctx.dma_pdev->dev.kobj.kref),
			dma_base);

	/* Component bind with card init failure must not leak device refs. */
	hdmi_audio = false;
	KUNIT_ASSERT_EQ(test, dcpaud_bind(&pdev->dev), 0);
	device_link_wait_removal();
	KUNIT_EXPECT_NULL(test, dcpaud->card);
	KUNIT_EXPECT_NULL(test, dcpaud->dcp_dev);
	KUNIT_EXPECT_NULL(test, dcpaud->dma_dev);
	KUNIT_EXPECT_EQ(test, kref_read(&ctx.dcp_pdev->dev.kobj.kref),
			dcp_base);
	KUNIT_EXPECT_EQ(test, kref_read(&ctx.dma_pdev->dev.kobj.kref),
			dma_base);
	dcpaud_comp_unbind(&pdev->dev, NULL, NULL);
	KUNIT_EXPECT_EQ(test, kref_read(&ctx.dcp_pdev->dev.kobj.kref),
			dcp_base);
	KUNIT_EXPECT_EQ(test, kref_read(&ctx.dma_pdev->dev.kobj.kref),
			dma_base);

	/* Standalone bind failure and standalone remove must stay balanced. */
	dcpaud->standalone = true;
	KUNIT_EXPECT_EQ(test, dcpaud_bind(&pdev->dev), -ENODEV);
	device_link_wait_removal();
	KUNIT_EXPECT_EQ(test, kref_read(&ctx.dcp_pdev->dev.kobj.kref),
			dcp_base);
	KUNIT_EXPECT_EQ(test, kref_read(&ctx.dma_pdev->dev.kobj.kref),
			dma_base);

	hdmi_audio = true;
	KUNIT_ASSERT_EQ(test, dcpaud_bind(&pdev->dev), 0);
	KUNIT_ASSERT_NOT_NULL(test, dcpaud->card);
	dcpaud_remove(pdev);
	device_link_wait_removal();
	KUNIT_EXPECT_EQ(test, kref_read(&ctx.dcp_pdev->dev.kobj.kref),
			dcp_base);
	KUNIT_EXPECT_EQ(test, kref_read(&ctx.dma_pdev->dev.kobj.kref),
			dma_base);

	devres_release_group(&pdev->dev, group);
}

static void dcpaud_unbind_open_card_lifetime_test(struct kunit *test)
{
	struct dcpaud_bind_test_ctx ctx = { };
	struct platform_device *pdev;
	struct dcp_audio *dcpaud;
	struct snd_card *card;
	struct snd_pcm_substream *substream;
	struct snd_kcontrol *eld_ctl;
	struct snd_pcm_runtime *runtime;
	struct snd_ctl_elem_value *ucontrol;
	unsigned int dcp_base, dma_base;
	void *group;

	dcpaud_bind_test_setup_devs(test, &ctx, &pdev);

	group = devres_open_group(&pdev->dev, NULL, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, group);
	dcpaud = dcpaud_alloc(&pdev->dev);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dcpaud);
	platform_set_drvdata(pdev, dcpaud);

	((u8 *)dcpaud->elements)[0] = 0x5a;
	((u8 *)dcpaud->elements)[DCPAUD_ELEMENTS_MAXSIZE - 1] = 0xa5;
	((u8 *)dcpaud->productattrs)[0] = 0x3c;

	dcp_base = kref_read(&ctx.dcp_pdev->dev.kobj.kref);
	dma_base = kref_read(&ctx.dma_pdev->dev.kobj.kref);

	KUNIT_ASSERT_EQ(test, dcpaud_bind(&pdev->dev), 0);
	card = dcpaud->card;
	KUNIT_ASSERT_NOT_NULL(test, card);
	substream = dcpaud->substream;
	eld_ctl = dcpaud->eld_ctl;
	KUNIT_ASSERT_NOT_NULL(test, substream);
	KUNIT_ASSERT_NOT_NULL(test, eld_ctl);

	/* Keep the ALSA card alive across unbind and devm release. */
	KUNIT_EXPECT_EQ(test, kref_read(&dcpaud->refcount), 2);
	get_device(&card->card_dev);
	dcpaud_comp_unbind(&pdev->dev, NULL, NULL);
	KUNIT_EXPECT_EQ(test, kref_read(&dcpaud->refcount), 2);
	devres_release_group(&pdev->dev, group);
	device_link_wait_removal();

	/*
	 * While the ALSA reference is held, dcpaud and its buffers must remain
	 * valid and usable by late control/PCM close callbacks.
	 */
	KUNIT_EXPECT_EQ(test, kref_read(&dcpaud->refcount), 1);
	KUNIT_EXPECT_PTR_EQ(test, card->private_free, &dcpaud_card_free);
	KUNIT_EXPECT_PTR_EQ(test, dcpaud->dev, &pdev->dev);
	KUNIT_EXPECT_EQ(test, ((u8 *)dcpaud->elements)[0], 0x5a);
	KUNIT_EXPECT_EQ(test,
			((u8 *)dcpaud->elements)[DCPAUD_ELEMENTS_MAXSIZE - 1],
			0xa5);
	KUNIT_EXPECT_EQ(test, ((u8 *)dcpaud->productattrs)[0], 0x3c);

	ucontrol = kunit_kzalloc(test, sizeof(*ucontrol), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ucontrol);
	KUNIT_EXPECT_EQ(test, dcpaud_eld_get(eld_ctl, ucontrol), 0);

	runtime = kunit_kzalloc(test, sizeof(*runtime), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, runtime);
	substream->runtime = runtime;
	KUNIT_EXPECT_EQ(test, dcp_pcm_close(substream), 0);
	substream->runtime = NULL;

	KUNIT_EXPECT_EQ(test, kref_read(&ctx.dcp_pdev->dev.kobj.kref),
			dcp_base + 1);
	KUNIT_EXPECT_EQ(test, kref_read(&ctx.dma_pdev->dev.kobj.kref),
			dma_base + 1);

	/* Dropping the last ALSA reference frees card, dcpaud, and dev refs. */
	put_device(&card->card_dev);
	KUNIT_EXPECT_EQ(test, kref_read(&ctx.dcp_pdev->dev.kobj.kref),
			dcp_base);
	KUNIT_EXPECT_EQ(test, kref_read(&ctx.dma_pdev->dev.kobj.kref),
			dma_base);
}

static void dcpaud_bind_pm_runtime_balance_test(struct kunit *test)
{
	struct dcpaud_bind_test_ctx ctx = { };
	struct platform_device *pdev;
	struct dcp_audio *dcpaud;
	void *probe_group, *bind_group;
#ifdef CONFIG_PM
	int base_usage;
#endif

	dcpaud_bind_test_setup_devs(test, &ctx, &pdev);

	probe_group = devres_open_group(&pdev->dev, NULL, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, probe_group);
	dcpaud = dcpaud_alloc(&pdev->dev);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dcpaud);
	platform_set_drvdata(pdev, dcpaud);

#ifdef CONFIG_PM
	base_usage = atomic_read(&pdev->dev.power.usage_count);
#endif

	/* Failed runtime PM enable must put the usage count taken in bind. */
	kunit_activate_static_stub(test, dcpaud_enable_rpm,
				   dcpaud_test_enable_rpm_fail);
	KUNIT_EXPECT_EQ(test, dcpaud_bind(&pdev->dev), -ENOMEM);
	KUNIT_EXPECT_FALSE(test, dcpaud->rpm_enabled);
#ifdef CONFIG_PM
	KUNIT_EXPECT_EQ(test, atomic_read(&pdev->dev.power.usage_count),
			base_usage);
#endif
	kunit_deactivate_static_stub(test, dcpaud_enable_rpm);

	/* Direct rebind without intermediate devres release stays balanced. */
	bind_group = devres_open_group(&pdev->dev, NULL, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, bind_group);
	KUNIT_ASSERT_EQ(test, dcpaud_bind(&pdev->dev), 0);
	dcpaud_comp_unbind(&pdev->dev, NULL, NULL);
	KUNIT_ASSERT_EQ(test, dcpaud_bind(&pdev->dev), 0);
	dcpaud_comp_unbind(&pdev->dev, NULL, NULL);
	device_link_wait_removal();
	KUNIT_EXPECT_TRUE(test, dcpaud->rpm_enabled);
#ifdef CONFIG_PM
	KUNIT_EXPECT_EQ(test, atomic_read(&pdev->dev.power.usage_count),
			base_usage);
	KUNIT_EXPECT_EQ(test, (unsigned int)pdev->dev.power.disable_depth, 0);
#endif
	devres_release_group(&pdev->dev, bind_group);
	KUNIT_EXPECT_FALSE(test, dcpaud->rpm_enabled);
#ifdef CONFIG_PM
	KUNIT_EXPECT_EQ(test, (unsigned int)pdev->dev.power.disable_depth, 1);
#endif

	/* Component-style rebind with devres group release re-enables cleanly. */
	bind_group = devres_open_group(&pdev->dev, NULL, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, bind_group);
	KUNIT_ASSERT_EQ(test, dcpaud_bind(&pdev->dev), 0);
	KUNIT_EXPECT_TRUE(test, dcpaud->rpm_enabled);
#ifdef CONFIG_PM
	KUNIT_EXPECT_EQ(test, (unsigned int)pdev->dev.power.disable_depth, 0);
	KUNIT_EXPECT_EQ(test, atomic_read(&pdev->dev.power.usage_count),
			base_usage);
#endif
	dcpaud_comp_unbind(&pdev->dev, NULL, NULL);
	devres_release_group(&pdev->dev, bind_group);
	device_link_wait_removal();
	KUNIT_EXPECT_FALSE(test, dcpaud->rpm_enabled);
#ifdef CONFIG_PM
	KUNIT_EXPECT_EQ(test, (unsigned int)pdev->dev.power.disable_depth, 1);
	KUNIT_EXPECT_EQ(test, atomic_read(&pdev->dev.power.usage_count),
			base_usage);
#endif

	devres_release_group(&pdev->dev, probe_group);
}

struct dcpaud_close_test_ctx {
	struct dma_device dma;
	struct dma_chan channel;
	struct dcp_audio *dcpaud;
	struct device *dma_get_dev;
	struct device *dma_put_dev;
	unsigned int dma_get_calls;
	unsigned int dma_put_calls;
	unsigned int ext_idle_audio_users;
	struct device *get_elements_dev;
	unsigned int get_elements_calls;
	int get_elements_ret;
#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T6030_AUDIO)
	struct device *srv_open_dev;
	struct device *srv_close_dev;
	struct device *link_complete_dev;
	unsigned int srv_open_calls;
	unsigned int srv_close_calls;
	unsigned int link_complete_calls;
	bool clear_dcp_dev_on_read;
#endif
};

static struct dcpaud_close_test_ctx *dcpaud_close_current;

static int dcpaud_card_dma_terminate(struct dma_chan *chan)
{
	return 0;
}

static void dcpaud_card_dma_sync(struct dma_chan *chan)
{
}

static enum dma_status dcpaud_card_dma_status(struct dma_chan *chan,
					      dma_cookie_t cookie,
					      struct dma_tx_state *state)
{
	return DMA_COMPLETE;
}

static struct dma_async_tx_descriptor *
dcpaud_card_dma_prep(struct dma_chan *chan, dma_addr_t buf, size_t len,
		     size_t period, enum dma_transfer_direction dir,
		     unsigned long flags)
{
	return NULL;
}

static void dcpaud_card_dma_issue(struct dma_chan *chan)
{
}

static void dcpaud_card_init_runtime(struct kunit *test,
				     struct snd_pcm_runtime *runtime)
{
	memset(runtime, 0, sizeof(*runtime));
	runtime->status = kunit_kzalloc(test, sizeof(*runtime->status),
					GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, runtime->status);
	runtime->status->state = SNDRV_PCM_STATE_OPEN;
	init_waitqueue_head(&runtime->sleep);
	init_waitqueue_head(&runtime->tsleep);
}

static int dcpaud_card_dma_get_stub(struct device *dev)
{
	struct dcpaud_close_test_ctx *t = dcpaud_close_current;

	t->dma_get_dev = dev;
	t->dma_get_calls++;
	if (dev)
		t->ext_idle_audio_users++;
	return 0;
}

static void dcpaud_card_dma_put_stub(struct device *dev)
{
	struct dcpaud_close_test_ctx *t = dcpaud_close_current;

	t->dma_put_dev = dev;
	t->dma_put_calls++;
	if (dev && t->ext_idle_audio_users)
		t->ext_idle_audio_users--;
}

static int dcpaud_card_legacy_get_elements_stub(struct device *dev,
						void *elements, size_t maxsize)
{
	struct dcpaud_close_test_ctx *t = dcpaud_close_current;

	t->get_elements_dev = dev;
	t->get_elements_calls++;
	return t->get_elements_ret;
}

#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T6030_AUDIO)
static int dcpaud_card_srv_open_stub(struct device *dev)
{
	struct dcpaud_close_test_ctx *t = dcpaud_close_current;

	t->srv_open_dev = dev;
	t->srv_open_calls++;
	return 0;
}

static void dcpaud_card_srv_close_stub(struct device *dev)
{
	struct dcpaud_close_test_ctx *t = dcpaud_close_current;

	t->srv_close_dev = dev;
	t->srv_close_calls++;
}

static bool dcpaud_card_link_live_stub(struct device *dev)
{
	return !!dev;
}

static int dcpaud_card_link_stub(struct device *dev, enum dcp_audio_link op,
				 const struct dcp_sound_cookie *cookie)
{
	struct dcpaud_close_test_ctx *t = dcpaud_close_current;

	if (op == DCP_AUDIO_LINK_COMPLETE) {
		t->link_complete_dev = dev;
		t->link_complete_calls++;
	}
	return 0;
}

#if IS_ENABLED(CONFIG_DMADEVICES)
static int dcpaud_card_dma_probe(struct platform_device *pdev)
{
	return 0;
}

static struct platform_driver dcpaud_card_dma_driver = {
	.probe = dcpaud_card_dma_probe,
	.driver = {
		.name = "dcpaud-card-dma",
	},
};

static void dcpaud_card_dma_unreg(void *data)
{
	dma_async_device_unregister(data);
}

static void dcpaud_card_dma_release(void *data)
{
	struct dcp_audio *dcpaud = data;

	if (dcpaud->chan) {
		dma_release_channel(dcpaud->chan);
		dcpaud->chan = NULL;
	}
}

static bool dcpaud_card_dma_filter(struct dma_chan *chan, void *param)
{
	return chan == param;
}

static u64 dcpaud_card_instance_stub(struct device *dev)
{
	return 1;
}

static int dcpaud_card_get_elements_stub(struct device *dev, void *elements,
					 size_t maxsize)
{
	return 0;
}

static int dcpaud_card_get_attrs_stub(struct device *dev, void *attrs,
				      size_t maxsize)
{
	struct dcpaud_close_test_ctx *t = dcpaud_close_current;

	if (t->clear_dcp_dev_on_read) {
		scoped_guard(mutex, &t->dcpaud->data_lock)
			t->dcpaud->dcp_dev = NULL;
	}
	return 0;
}

static void dcpaud_card_free_rules(void *data)
{
	struct snd_pcm_runtime *runtime = data;

	kfree(runtime->hw_constraints.rules);
	runtime->hw_constraints.rules = NULL;
}
#endif
#endif

static void dcpaud_unbind_legacy_pcm_close_puts_dma_test(struct kunit *test)
{
	struct dcpaud_bind_test_ctx ctx = { };
	struct dcpaud_close_test_ctx *t;
	struct platform_device *pdev;
	struct dcp_audio *dcpaud;
	struct snd_card *card;
	struct dcpaud_card *cpriv;
	struct snd_pcm_substream *substream;
	struct snd_pcm_runtime *runtime;
	unsigned int dcp_base, dma_base;
	void *group;

	t = kunit_kzalloc(test, sizeof(*t), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, t);
	runtime = kunit_kzalloc(test, sizeof(*runtime), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, runtime);

	dcpaud_bind_test_setup_devs(test, &ctx, &pdev);

	group = devres_open_group(&pdev->dev, NULL, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, group);
	dcpaud = dcpaud_alloc(&pdev->dev);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dcpaud);
	platform_set_drvdata(pdev, dcpaud);

	dcp_base = kref_read(&ctx.dcp_pdev->dev.kobj.kref);
	dma_base = kref_read(&ctx.dma_pdev->dev.kobj.kref);

	KUNIT_ASSERT_EQ(test, dcpaud_bind(&pdev->dev), 0);
	card = dcpaud->card;
	KUNIT_ASSERT_NOT_NULL(test, card);
	cpriv = card->private_data;
	KUNIT_ASSERT_NOT_NULL(test, cpriv);
	KUNIT_ASSERT_PTR_EQ(test, cpriv->dcp_dev, &ctx.dcp_pdev->dev);
	substream = dcpaud->substream;
	KUNIT_ASSERT_NOT_NULL(test, substream);

	t->dcpaud = dcpaud;
	t->channel.device = &t->dma;
	t->dma.device_terminate_all = dcpaud_card_dma_terminate;
	t->dma.device_synchronize = dcpaud_card_dma_sync;
	t->dma.device_tx_status = dcpaud_card_dma_status;
	t->dma.device_prep_dma_cyclic = dcpaud_card_dma_prep;
	t->dma.device_issue_pending = dcpaud_card_dma_issue;
	dcpaud_close_current = t;
	kunit_activate_static_stub(test, dcp_audio_dma_get,
				   dcpaud_card_dma_get_stub);
	kunit_activate_static_stub(test, dcp_audio_dma_put,
				   dcpaud_card_dma_put_stub);

	/* Open legacy PCM with DMA, then unbind while the PCM stays open. */
	KUNIT_ASSERT_EQ(test, dcp_audio_dma_get(dcpaud->dcp_dev), 0);
	KUNIT_ASSERT_EQ(test, t->ext_idle_audio_users, 1U);
	dcpaud_card_init_runtime(test, runtime);
	substream->runtime = runtime;
	KUNIT_ASSERT_EQ(test, snd_dmaengine_pcm_open(substream, &t->channel), 0);

	get_device(&card->card_dev);
	dcpaud_comp_unbind(&pdev->dev, NULL, NULL);
	devres_release_group(&pdev->dev, group);
	device_link_wait_removal();

	KUNIT_ASSERT_NULL(test, dcpaud->dcp_dev);
	KUNIT_ASSERT_PTR_EQ(test, cpriv->dcp_dev, &ctx.dcp_pdev->dev);

	/* Closing after unbind must still put DMA on card-owned cpriv->dcp_dev. */
	KUNIT_EXPECT_EQ(test, dcp_pcm_close(substream), 0);
	KUNIT_EXPECT_EQ(test, t->dma_put_calls, 1U);
	KUNIT_EXPECT_PTR_EQ(test, t->dma_put_dev, &ctx.dcp_pdev->dev);
	KUNIT_EXPECT_EQ(test, t->ext_idle_audio_users, 0U);

	substream->runtime = NULL;
	put_device(&card->card_dev);
	KUNIT_EXPECT_EQ(test, kref_read(&ctx.dcp_pdev->dev.kobj.kref), dcp_base);
	KUNIT_EXPECT_EQ(test, kref_read(&ctx.dma_pdev->dev.kobj.kref), dma_base);
}

/*
 * Opening a legacy PCM after dcpaud_unbind() cleared dcpaud->dcp_dev must
 * resolve card-owned cpriv->dcp_dev for DMA and audiosrv calls rather than
 * passing NULL.
 */
static void dcpaud_unbind_legacy_pcm_open_uses_card_dcp_dev_test(struct kunit *test)
{
	struct dcpaud_bind_test_ctx ctx = { };
	struct dcpaud_close_test_ctx *t;
	struct platform_device *pdev;
	struct dcp_audio *dcpaud;
	struct snd_card *card;
	struct dcpaud_card *cpriv;
	struct snd_pcm_substream *substream;
	struct snd_pcm_runtime *runtime;
	unsigned int dcp_base, dma_base;
	void *group;

	t = kunit_kzalloc(test, sizeof(*t), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, t);
	runtime = kunit_kzalloc(test, sizeof(*runtime), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, runtime);

	dcpaud_bind_test_setup_devs(test, &ctx, &pdev);

	group = devres_open_group(&pdev->dev, NULL, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, group);
	dcpaud = dcpaud_alloc(&pdev->dev);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dcpaud);
	platform_set_drvdata(pdev, dcpaud);

	dcp_base = kref_read(&ctx.dcp_pdev->dev.kobj.kref);
	dma_base = kref_read(&ctx.dma_pdev->dev.kobj.kref);

	KUNIT_ASSERT_EQ(test, dcpaud_bind(&pdev->dev), 0);
	card = dcpaud->card;
	KUNIT_ASSERT_NOT_NULL(test, card);
	cpriv = card->private_data;
	KUNIT_ASSERT_NOT_NULL(test, cpriv);
	substream = dcpaud->substream;
	KUNIT_ASSERT_NOT_NULL(test, substream);

	t->get_elements_ret = -ENODEV;
	dcpaud_close_current = t;
	kunit_activate_static_stub(test, dcp_audio_dma_get,
				   dcpaud_card_dma_get_stub);
	kunit_activate_static_stub(test, dcp_audio_dma_put,
				   dcpaud_card_dma_put_stub);
	kunit_activate_static_stub(test, dcp_audiosrv_get_elements,
				   dcpaud_card_legacy_get_elements_stub);

	get_device(&card->card_dev);
	dcpaud_comp_unbind(&pdev->dev, NULL, NULL);
	devres_release_group(&pdev->dev, group);
	device_link_wait_removal();

	KUNIT_ASSERT_NULL(test, dcpaud->dcp_dev);
	KUNIT_ASSERT_PTR_EQ(test, cpriv->dcp_dev, &ctx.dcp_pdev->dev);

	dcpaud->connected = true;
	dcpaud_card_init_runtime(test, runtime);
	substream->runtime = runtime;

	/*
	 * dcpaud_init_dma() fails with -ENODEV once dma_dev is gone, so
	 * dcp_pcm_open() exercises dcp_audio_dma_get() and its err_put_dma
	 * unwind on card-owned cpriv->dcp_dev.
	 */
	KUNIT_EXPECT_EQ(test, dcp_pcm_open(substream), -ENODEV);
	KUNIT_EXPECT_EQ(test, t->dma_get_calls, 1U);
	KUNIT_EXPECT_PTR_EQ(test, t->dma_get_dev, &ctx.dcp_pdev->dev);
	KUNIT_EXPECT_EQ(test, t->dma_put_calls, 1U);
	KUNIT_EXPECT_PTR_EQ(test, t->dma_put_dev, &ctx.dcp_pdev->dev);

	/* With a real requested channel, dcp_pcm_open() reaches dcpaud_read_remote_info_dev(). */
#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T6030_AUDIO) && IS_ENABLED(CONFIG_DMADEVICES)
	{
		struct platform_device *dma_pdev;

		t->channel.device = &t->dma;
		t->dma.device_terminate_all = dcpaud_card_dma_terminate;
		t->dma.device_synchronize = dcpaud_card_dma_sync;
		t->dma.device_tx_status = dcpaud_card_dma_status;
		t->dma.device_prep_dma_cyclic = dcpaud_card_dma_prep;
		t->dma.device_issue_pending = dcpaud_card_dma_issue;
		dma_pdev = kunit_platform_device_alloc(test, "dcpaud-card-dma",
						       PLATFORM_DEVID_AUTO);
		KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dma_pdev);
		KUNIT_ASSERT_EQ(test,
				dma_coerce_mask_and_coherent(&dma_pdev->dev,
							     DMA_BIT_MASK(64)),
				0);
		t->dma.dev = &dma_pdev->dev;
		KUNIT_ASSERT_EQ(test,
				kunit_platform_driver_register(test,
							       &dcpaud_card_dma_driver),
				0);
		KUNIT_ASSERT_EQ(test, kunit_platform_device_add(test, dma_pdev), 0);
		dma_cap_set(DMA_PRIVATE, t->dma.cap_mask);
		dma_cap_set(DMA_SLAVE, t->dma.cap_mask);
		dma_cap_set(DMA_CYCLIC, t->dma.cap_mask);
		t->dma.directions = BIT(DMA_MEM_TO_DEV);
		t->dma.dst_addr_widths = BIT(DMA_SLAVE_BUSWIDTH_4_BYTES);
		t->dma.residue_granularity = DMA_RESIDUE_GRANULARITY_BURST;
		INIT_LIST_HEAD(&t->dma.channels);
		list_add_tail(&t->channel.device_node, &t->dma.channels);
		KUNIT_ASSERT_EQ(test, dma_async_device_register(&t->dma), 0);
		KUNIT_ASSERT_EQ(test,
				kunit_add_action_or_reset(test,
							  dcpaud_card_dma_unreg,
							  &t->dma),
				0);
		KUNIT_ASSERT_EQ(test,
				kunit_add_action_or_reset(test,
							  dcpaud_card_dma_release,
							  dcpaud),
				0);
		dcpaud->chan = dma_request_channel(t->dma.cap_mask,
						   dcpaud_card_dma_filter,
						   &t->channel);
		KUNIT_ASSERT_PTR_EQ(test, dcpaud->chan, &t->channel);

		KUNIT_EXPECT_EQ(test, dcp_pcm_open(substream), 0);
		KUNIT_EXPECT_EQ(test, t->get_elements_calls, 1U);
		KUNIT_EXPECT_PTR_EQ(test, t->get_elements_dev, &ctx.dcp_pdev->dev);
		KUNIT_EXPECT_EQ(test, t->dma_put_calls, 2U);
		KUNIT_EXPECT_PTR_EQ(test, t->dma_put_dev, &ctx.dcp_pdev->dev);
		KUNIT_EXPECT_TRUE(test, dcpaud->open_unplugged);
		dcpaud_free_void_buffer(substream);
	}
#endif

	substream->runtime = NULL;
	put_device(&card->card_dev);
	KUNIT_EXPECT_EQ(test, kref_read(&ctx.dcp_pdev->dev.kobj.kref), dcp_base);
	KUNIT_EXPECT_EQ(test, kref_read(&ctx.dma_pdev->dev.kobj.kref), dma_base);
}

#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T6030_AUDIO)
static void dcpaud_unbind_native_pcm_close_test(struct kunit *test)
{
	struct dcpaud_bind_test_ctx ctx = { };
	struct dcpaud_close_test_ctx *t;
	struct platform_device *pdev;
	struct apple_dcp *dcp;
	struct dcp_audio *dcpaud;
	struct snd_card *card;
	struct dcpaud_card *cpriv;
	struct snd_pcm_substream *substream;
	struct snd_pcm_runtime *runtime;
	unsigned int dcp_base, dma_base;
	void *group;

	t = kunit_kzalloc(test, sizeof(*t), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, t);
	runtime = kunit_kzalloc(test, sizeof(*runtime), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, runtime);

	dcpaud_bind_test_setup_devs(test, &ctx, &pdev);
	dcp = platform_get_drvdata(ctx.dcp_pdev);
	dcp->fw_compat = DCP_FIRMWARE_IBOOT;

	group = devres_open_group(&pdev->dev, NULL, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, group);
	dcpaud = dcpaud_alloc(&pdev->dev);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dcpaud);
	platform_set_drvdata(pdev, dcpaud);

	dcp_base = kref_read(&ctx.dcp_pdev->dev.kobj.kref);
	dma_base = kref_read(&ctx.dma_pdev->dev.kobj.kref);

	KUNIT_ASSERT_EQ(test, dcpaud_bind(&pdev->dev), 0);
	KUNIT_ASSERT_TRUE(test, dcpaud->native_link);
	card = dcpaud->card;
	KUNIT_ASSERT_NOT_NULL(test, card);
	cpriv = card->private_data;
	KUNIT_ASSERT_NOT_NULL(test, cpriv);
	KUNIT_ASSERT_PTR_EQ(test, cpriv->dcp_dev, &ctx.dcp_pdev->dev);
	substream = dcpaud->substream;
	KUNIT_ASSERT_NOT_NULL(test, substream);

	t->dcpaud = dcpaud;
	t->channel.device = &t->dma;
	t->dma.device_terminate_all = dcpaud_card_dma_terminate;
	t->dma.device_synchronize = dcpaud_card_dma_sync;
	t->dma.device_tx_status = dcpaud_card_dma_status;
	t->dma.device_prep_dma_cyclic = dcpaud_card_dma_prep;
	t->dma.device_issue_pending = dcpaud_card_dma_issue;
	dcpaud_close_current = t;
	kunit_activate_static_stub(test, dcp_audio_dma_get,
				   dcpaud_card_dma_get_stub);
	kunit_activate_static_stub(test, dcp_audio_dma_put,
				   dcpaud_card_dma_put_stub);
	kunit_activate_static_stub(test, dcp_audiosrv_open,
				   dcpaud_card_srv_open_stub);
	kunit_activate_static_stub(test, dcp_audiosrv_close,
				   dcpaud_card_srv_close_stub);
	kunit_activate_static_stub(test, dcp_audiosrv_link_live,
				   dcpaud_card_link_live_stub);
	kunit_activate_static_stub(test, dcp_audiosrv_link,
				   dcpaud_card_link_stub);

#if IS_ENABLED(CONFIG_DMADEVICES)
	/*
	 * 1. Native open error unwind: if dcpaud->dcp_dev is cleared before
	 * cleanup, both dcp_audiosrv_close() and dcp_audio_dma_put() must
	 * still target card-owned cpriv->dcp_dev.
	 */
	{
		struct platform_device *dma_pdev;
		struct device *saved_dcp_dev = dcpaud->dcp_dev;

		dma_pdev = kunit_platform_device_alloc(test, "dcpaud-card-dma",
						       PLATFORM_DEVID_AUTO);
		KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dma_pdev);
		KUNIT_ASSERT_EQ(test,
				dma_coerce_mask_and_coherent(&dma_pdev->dev,
							     DMA_BIT_MASK(64)),
				0);
		t->dma.dev = &dma_pdev->dev;
		KUNIT_ASSERT_EQ(test,
				kunit_platform_driver_register(test,
							       &dcpaud_card_dma_driver),
				0);
		KUNIT_ASSERT_EQ(test, kunit_platform_device_add(test, dma_pdev), 0);
		dma_cap_set(DMA_PRIVATE, t->dma.cap_mask);
		dma_cap_set(DMA_SLAVE, t->dma.cap_mask);
		dma_cap_set(DMA_CYCLIC, t->dma.cap_mask);
		t->dma.directions = BIT(DMA_MEM_TO_DEV);
		t->dma.dst_addr_widths = BIT(DMA_SLAVE_BUSWIDTH_4_BYTES);
		t->dma.residue_granularity = DMA_RESIDUE_GRANULARITY_BURST;
		INIT_LIST_HEAD(&t->dma.channels);
		list_add_tail(&t->channel.device_node, &t->dma.channels);
		KUNIT_ASSERT_EQ(test, dma_async_device_register(&t->dma), 0);
		KUNIT_ASSERT_EQ(test,
				kunit_add_action_or_reset(test,
							  dcpaud_card_dma_unreg,
							  &t->dma),
				0);
		KUNIT_ASSERT_EQ(test,
				kunit_add_action_or_reset(test,
							  dcpaud_card_dma_release,
							  dcpaud),
				0);
		dcpaud->chan = dma_request_channel(t->dma.cap_mask,
						   dcpaud_card_dma_filter,
						   &t->channel);
		KUNIT_ASSERT_PTR_EQ(test, dcpaud->chan, &t->channel);

		kunit_activate_static_stub(test, dcp_audiosrv_instance,
					   dcpaud_card_instance_stub);
		kunit_activate_static_stub(test, dcp_audiosrv_get_elements,
					   dcpaud_card_get_elements_stub);
		kunit_activate_static_stub(test, dcp_audiosrv_get_product_attrs,
					   dcpaud_card_get_attrs_stub);
		KUNIT_ASSERT_EQ(test,
				kunit_add_action_or_reset(test,
							  dcpaud_card_free_rules,
							  runtime),
				0);

		dcpaud->connected = true;
		t->clear_dcp_dev_on_read = true;
		substream->runtime = runtime;
		substream->dma_buffer.dev.type = SNDRV_DMA_TYPE_CONTINUOUS;
		KUNIT_EXPECT_EQ(test, dcp_pcm_native_open(substream), -EINVAL);
		substream->dma_buffer.dev.type = 0;
		substream->runtime = NULL;
		t->clear_dcp_dev_on_read = false;

		KUNIT_EXPECT_EQ(test, t->srv_open_calls, 1U);
		KUNIT_EXPECT_EQ(test, t->srv_close_calls, 1U);
		KUNIT_EXPECT_PTR_EQ(test, t->srv_close_dev, &ctx.dcp_pdev->dev);
		KUNIT_EXPECT_EQ(test, t->dma_get_calls, 1U);
		KUNIT_EXPECT_EQ(test, t->dma_put_calls, 1U);
		KUNIT_EXPECT_PTR_EQ(test, t->dma_put_dev, &ctx.dcp_pdev->dev);
		KUNIT_EXPECT_EQ(test, t->ext_idle_audio_users, 0U);
		KUNIT_EXPECT_NULL(test, dcpaud->chan);
		kunit_release_action(test, dcpaud_card_dma_release, dcpaud);

		/* Restore dcpaud->dcp_dev so unbind drops its own device ref cleanly. */
		scoped_guard(mutex, &dcpaud->data_lock)
			dcpaud->dcp_dev = saved_dcp_dev;
	}
#endif

	/*
	 * 2. Normal native close after dcpaud_unbind(): both hw_free link
	 * completion, dcp_audiosrv_close(), and dcp_audio_dma_put() must use
	 * card-owned cpriv->dcp_dev when dcpaud->dcp_dev is NULL.
	 */
	t->dma_get_calls = 0;
	t->dma_put_calls = 0;
	t->dma_put_dev = NULL;
	t->srv_open_calls = 0;
	t->srv_close_calls = 0;
	t->srv_close_dev = NULL;
	t->link_complete_calls = 0;
	t->link_complete_dev = NULL;
	t->ext_idle_audio_users = 0;

	KUNIT_ASSERT_EQ(test, dcp_audiosrv_open(dcpaud->dcp_dev), 0);
	KUNIT_ASSERT_EQ(test, dcp_audio_dma_get(dcpaud->dcp_dev), 0);
	KUNIT_ASSERT_EQ(test, t->ext_idle_audio_users, 1U);
	kfree(runtime->hw_constraints.rules);
	runtime->hw_constraints.rules = NULL;
	dcpaud_card_init_runtime(test, runtime);
	substream->runtime = runtime;
	KUNIT_ASSERT_EQ(test, snd_dmaengine_pcm_open(substream, &t->channel), 0);
	dcpaud->link_prepared = true;

	get_device(&card->card_dev);
	dcpaud_comp_unbind(&pdev->dev, NULL, NULL);
	devres_release_group(&pdev->dev, group);
	device_link_wait_removal();

	KUNIT_ASSERT_NULL(test, dcpaud->dcp_dev);
	KUNIT_ASSERT_PTR_EQ(test, cpriv->dcp_dev, &ctx.dcp_pdev->dev);

	KUNIT_EXPECT_EQ(test, dcp_pcm_native_hw_free(substream), 0);
	KUNIT_EXPECT_EQ(test, t->link_complete_calls, 1U);
	KUNIT_EXPECT_PTR_EQ(test, t->link_complete_dev, &ctx.dcp_pdev->dev);

	KUNIT_EXPECT_EQ(test, dcp_pcm_native_close(substream), 0);
	KUNIT_EXPECT_EQ(test, t->srv_close_calls, 1U);
	KUNIT_EXPECT_PTR_EQ(test, t->srv_close_dev, &ctx.dcp_pdev->dev);
	KUNIT_EXPECT_EQ(test, t->dma_put_calls, 1U);
	KUNIT_EXPECT_PTR_EQ(test, t->dma_put_dev, &ctx.dcp_pdev->dev);
	KUNIT_EXPECT_EQ(test, t->ext_idle_audio_users, 0U);

	substream->runtime = NULL;
	put_device(&card->card_dev);
	KUNIT_EXPECT_EQ(test, kref_read(&ctx.dcp_pdev->dev.kobj.kref), dcp_base);
	KUNIT_EXPECT_EQ(test, kref_read(&ctx.dma_pdev->dev.kobj.kref), dma_base);
}
#endif

static struct kunit_case dcpaud_card_cases[] = {
	KUNIT_CASE(dcpaud_card_unbound_test),
	KUNIT_CASE(dcpaud_disconnect_after_close_test),
	KUNIT_CASE(dcpaud_unbind_cancels_void_work_test),
	KUNIT_CASE(dcpaud_quiesce_standalone_cancels_void_work_before_free_test),
	KUNIT_CASE(dcpaud_bind_unbind_device_refs_test),
	KUNIT_CASE(dcpaud_unbind_open_card_lifetime_test),
	KUNIT_CASE(dcpaud_bind_pm_runtime_balance_test),
	KUNIT_CASE(dcpaud_unbind_legacy_pcm_close_puts_dma_test),
	KUNIT_CASE(dcpaud_unbind_legacy_pcm_open_uses_card_dcp_dev_test),
#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T6030_AUDIO)
	KUNIT_CASE(dcpaud_unbind_native_pcm_close_test),
#endif
	{}
};

static struct kunit_suite dcpaud_card_suite = {
	.name = "apple-dcpaud-card",
	.test_cases = dcpaud_card_cases,
};

kunit_test_suite(dcpaud_card_suite);
