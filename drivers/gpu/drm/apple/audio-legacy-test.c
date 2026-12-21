// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Included by audio.c: on the legacy (pre-14.7) audio service a stopped
 * stream keeps its runtime PM reference until sync_stop has waited for the
 * DMA terminate, a failed START leaves exactly one reference to put, and the
 * element catalog is asked for with the full 256 KiB capacity.
 * The production trigger and sync_stop run; the audio service's link calls
 * and the DMA channel are stubbed.
 */
#include <kunit/platform_device.h>
#include <kunit/static_stub.h>
#include <kunit/test.h>

struct dcpaud_legacy_test {
	struct dma_device dma;
	struct dma_chan channel;
	struct dma_async_tx_descriptor desc;
	char sequence[32];
	unsigned int nsequence;
	/* The runtime PM usage count when the terminate was waited for */
	int usage_at_drain;
	int startlink_err;
	/* The published service instance, as dcp_audiosrv_instance() reports it */
	u64 instance;
	size_t elements_asked;
	size_t catalog;
	struct device *dev;
};

static struct dcpaud_legacy_test *dcpaud_legacy_current;

static void dcpaud_legacy_record(char step)
{
	struct dcpaud_legacy_test *t = dcpaud_legacy_current;

	if (t->nsequence < sizeof(t->sequence) - 1)
		t->sequence[t->nsequence++] = step;
}

static int dcpaud_legacy_terminate(struct dma_chan *chan)
{
	dcpaud_legacy_record('X');
	return 0;
}

static void dcpaud_legacy_drain(struct dma_chan *chan)
{
	struct dcpaud_legacy_test *t = dcpaud_legacy_current;

	t->usage_at_drain = atomic_read(&t->dev->power.usage_count);
	dcpaud_legacy_record('D');
}

static dma_cookie_t dcpaud_legacy_submit(struct dma_async_tx_descriptor *tx)
{
	return 1;
}

static struct dma_async_tx_descriptor *
dcpaud_legacy_prep(struct dma_chan *chan, dma_addr_t buf, size_t len, size_t period,
		   enum dma_transfer_direction dir, unsigned long flags)
{
	struct dcpaud_legacy_test *t = dcpaud_legacy_current;

	dcpaud_legacy_record('Q');
	t->desc.chan = chan;
	t->desc.tx_submit = dcpaud_legacy_submit;
	return &t->desc;
}

static void dcpaud_legacy_issue(struct dma_chan *chan)
{
}

static enum dma_status dcpaud_legacy_status(struct dma_chan *chan, dma_cookie_t cookie,
					    struct dma_tx_state *state)
{
	return DMA_COMPLETE;
}

static int dcpaud_legacy_startlink(struct device *dev, struct dcp_sound_cookie *cookie, u64 *gen)
{
	if (gen)
		*gen = dcpaud_legacy_current->instance;
	dcpaud_legacy_record('T');
	return dcpaud_legacy_current->startlink_err;
}

static int dcpaud_legacy_stoplink(struct device *dev)
{
	dcpaud_legacy_record('S');
	return 0;
}

static void dcpaud_legacy_rpm_disable(void *data)
{
	pm_runtime_disable(data);
}

static void dcpaud_legacy_close(void *data)
{
	snd_dmaengine_pcm_close(data);
}

/* A legacy service instance with a sink, and a configured stream on it */
static struct snd_pcm_substream *dcpaud_legacy_setup(struct kunit *test,
						     struct dcp_audio **audio)
{
	struct dcpaud_legacy_test *t = kunit_kzalloc(test, sizeof(*t), GFP_KERNEL);
	struct dcp_audio *dcpaud = kunit_kzalloc(test, sizeof(*dcpaud), GFP_KERNEL);
	struct snd_pcm_substream *sub = kunit_kzalloc(test, sizeof(*sub), GFP_KERNEL);
	struct snd_pcm_runtime *runtime = kunit_kzalloc(test, sizeof(*runtime), GFP_KERNEL);
	struct snd_pcm *pcm = kunit_kzalloc(test, sizeof(*pcm), GFP_KERNEL);
	struct platform_device *pdev;

	KUNIT_ASSERT_NOT_NULL(test, t);
	KUNIT_ASSERT_NOT_NULL(test, dcpaud);
	KUNIT_ASSERT_NOT_NULL(test, sub);
	KUNIT_ASSERT_NOT_NULL(test, runtime);
	KUNIT_ASSERT_NOT_NULL(test, pcm);
	pdev = kunit_platform_device_alloc(test, "dcpaud-legacy", PLATFORM_DEVID_AUTO);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, pdev);
	platform_set_drvdata(pdev, dcpaud);
	dcpaud->dev = &pdev->dev;
	dcpaud->dcp_dev = &pdev->dev;
	mutex_init(&dcpaud->data_lock);
	mutex_init(&dcpaud->runtime_lock);
	dcpaud->runtime_live = true;
	INIT_DELAYED_WORK(&dcpaud->void_work, dcpaud_void_work);
	dcpaud->connected = true;
	dcpaud->substream = sub;

	/* Runtime PM on, without callbacks: only the usage count matters */
	pm_runtime_no_callbacks(dcpaud->dev);
	pm_runtime_enable(dcpaud->dev);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, dcpaud_legacy_rpm_disable,
							dcpaud->dev), 0);

	dcpaud_legacy_current = t;
	t->dev = dcpaud->dev;
	t->usage_at_drain = -1;
	t->channel.device = &t->dma;
	t->dma.device_terminate_all = dcpaud_legacy_terminate;
	t->dma.device_synchronize = dcpaud_legacy_drain;
	t->dma.device_tx_status = dcpaud_legacy_status;
	t->dma.device_prep_dma_cyclic = dcpaud_legacy_prep;
	t->dma.device_issue_pending = dcpaud_legacy_issue;
	kunit_activate_static_stub(test, dcp_audiosrv_startlink, dcpaud_legacy_startlink);
	kunit_activate_static_stub(test, dcp_audiosrv_stoplink, dcpaud_legacy_stoplink);

	pcm->private_data = dcpaud;
	pcm->nonatomic = true;
	sub->pcm = pcm;
	sub->runtime = runtime;
	mutex_init(&sub->self_group.mutex);
	spin_lock_init(&sub->self_group.lock);
	sub->group = &sub->self_group;
	runtime->frame_bits = 64;
	runtime->rate = 48000;
	runtime->buffer_size = 8192;
	runtime->period_size = 512;
	KUNIT_ASSERT_EQ(test, snd_dmaengine_pcm_open(sub, &t->channel), 0);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, dcpaud_legacy_close, sub), 0);

	*audio = dcpaud;
	return sub;
}

static int dcpaud_legacy_usage(struct dcp_audio *dcpaud)
{
	return atomic_read(&dcpaud->dev->power.usage_count);
}

static void dcpaud_legacy_stop_waits_for_dma(struct kunit *test)
{
	struct dcp_audio *audio;
	struct snd_pcm_substream *sub = dcpaud_legacy_setup(test, &audio);

	KUNIT_ASSERT_EQ(test, dcp_pcm_trigger(sub, SNDRV_PCM_TRIGGER_START), 0);
	KUNIT_EXPECT_EQ(test, dcpaud_legacy_usage(audio), 1);

	/* The terminate is only started: the DPA stays powered */
	KUNIT_ASSERT_EQ(test, dcp_pcm_trigger(sub, SNDRV_PCM_TRIGGER_STOP), 0);
	KUNIT_EXPECT_STREQ(test, dcpaud_legacy_current->sequence, "TQXS");
	KUNIT_EXPECT_EQ(test, dcpaud_legacy_usage(audio), 1);

	/* The reference goes once the terminate was waited for */
	KUNIT_ASSERT_EQ(test, dcp_pcm_sync_stop(sub), 0);
	KUNIT_EXPECT_STREQ(test, dcpaud_legacy_current->sequence, "TQXSD");
	KUNIT_EXPECT_EQ(test, dcpaud_legacy_current->usage_at_drain, 1);
	KUNIT_EXPECT_EQ(test, dcpaud_legacy_usage(audio), 0);
	KUNIT_EXPECT_FALSE(test, audio->pm_held);

	/* A second sync_stop (close after prepare) has nothing to put */
	KUNIT_ASSERT_EQ(test, dcp_pcm_sync_stop(sub), 0);
	KUNIT_EXPECT_EQ(test, dcpaud_legacy_usage(audio), 0);
}

static void dcpaud_legacy_suspend_waits_for_dma(struct kunit *test)
{
	struct dcp_audio *audio;
	struct snd_pcm_substream *sub = dcpaud_legacy_setup(test, &audio);

	KUNIT_ASSERT_EQ(test, dcp_pcm_trigger(sub, SNDRV_PCM_TRIGGER_START), 0);
	KUNIT_ASSERT_EQ(test, dcp_pcm_trigger(sub, SNDRV_PCM_TRIGGER_SUSPEND), 0);
	KUNIT_EXPECT_EQ(test, dcpaud_legacy_usage(audio), 1);
	KUNIT_ASSERT_EQ(test, dcp_pcm_sync_stop(sub), 0);
	KUNIT_EXPECT_STREQ(test, dcpaud_legacy_current->sequence, "TQXSD");
	KUNIT_EXPECT_EQ(test, dcpaud_legacy_current->usage_at_drain, 1);
	KUNIT_EXPECT_EQ(test, dcpaud_legacy_usage(audio), 0);
}

static void dcpaud_legacy_failed_start(struct kunit *test)
{
	struct dcp_audio *audio;
	struct snd_pcm_substream *sub = dcpaud_legacy_setup(test, &audio);

	/* START fails at the link; ALSA undoes it with a STOP */
	dcpaud_legacy_current->startlink_err = -EIO;
	KUNIT_ASSERT_EQ(test, dcp_pcm_trigger(sub, SNDRV_PCM_TRIGGER_START), -EIO);
	KUNIT_ASSERT_EQ(test, dcp_pcm_trigger(sub, SNDRV_PCM_TRIGGER_STOP), 0);
	KUNIT_EXPECT_EQ(test, dcpaud_legacy_usage(audio), 1);

	/* Retried before sync_stop ran: still one reference */
	dcpaud_legacy_current->startlink_err = 0;
	KUNIT_ASSERT_EQ(test, dcp_pcm_trigger(sub, SNDRV_PCM_TRIGGER_START), 0);
	KUNIT_EXPECT_EQ(test, dcpaud_legacy_usage(audio), 1);
	KUNIT_ASSERT_EQ(test, dcp_pcm_trigger(sub, SNDRV_PCM_TRIGGER_STOP), 0);
	KUNIT_ASSERT_EQ(test, dcp_pcm_sync_stop(sub), 0);
	KUNIT_EXPECT_STREQ(test, dcpaud_legacy_current->sequence, "TXSTQXSD");
	KUNIT_EXPECT_EQ(test, dcpaud_legacy_usage(audio), 0);
}

static void dcpaud_legacy_void_takes_no_reference(struct kunit *test)
{
	struct dcp_audio *audio;
	struct snd_pcm_substream *sub = dcpaud_legacy_setup(test, &audio);

	/* No sink: the stream plays into the void; a 10 s period never elapses here */
	audio->open_unplugged = true;
	sub->runtime->period_size = 480000;
	KUNIT_ASSERT_EQ(test, dcp_pcm_trigger(sub, SNDRV_PCM_TRIGGER_START), 0);
	KUNIT_EXPECT_TRUE(test, audio->void_running);
	KUNIT_ASSERT_EQ(test, dcp_pcm_trigger(sub, SNDRV_PCM_TRIGGER_STOP), 0);
	KUNIT_ASSERT_EQ(test, dcp_pcm_sync_stop(sub), 0);
	KUNIT_EXPECT_STREQ(test, dcpaud_legacy_current->sequence, "D");
	KUNIT_EXPECT_EQ(test, dcpaud_legacy_usage(audio), 0);
}

#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T6030_AUDIO)
static u64 dcpaud_legacy_instance(struct device *dev)
{
	return dcpaud_legacy_current->instance;
}

/* A started stream, RUNNING as the PCM core has it, on service instance 5 */
static struct snd_pcm_substream *dcpaud_legacy_running(struct kunit *test,
						       struct dcp_audio **audio)
{
	struct snd_pcm_substream *sub = dcpaud_legacy_setup(test, audio);
	struct snd_pcm_runtime *runtime = sub->runtime;

	runtime->status = kunit_kzalloc(test, sizeof(*runtime->status), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, runtime->status);
	init_waitqueue_head(&runtime->sleep);
	init_waitqueue_head(&runtime->tsleep);
	sub->ops = &dcp_playback_ops;
	INIT_WORK(&(*audio)->replaced_work, dcpaud_replaced_work);
	dcpaud_legacy_current->instance = 5;
	kunit_activate_static_stub(test, dcp_audiosrv_instance, dcpaud_legacy_instance);
	KUNIT_ASSERT_EQ(test, dcp_pcm_trigger(sub, SNDRV_PCM_TRIGGER_START), 0);
	runtime->state = SNDRV_PCM_STATE_RUNNING;
	runtime->status->state = SNDRV_PCM_STATE_RUNNING;
	return sub;
}

/*
 * The firmware published a successor of the service with the sink still
 * connected: the stream's link went with the old instance. The connect that
 * follows the successor's Open ends the stream as an xrun (DMA terminate and
 * link stop, as on any STOP); sync_stop then puts the PM reference.
 */
static void dcpaud_legacy_replaced_instance_ends_stream(struct kunit *test)
{
	struct dcp_audio *audio;
	struct snd_pcm_substream *sub = dcpaud_legacy_running(test, &audio);

	KUNIT_EXPECT_EQ(test, audio->start_gen, 5ULL);
	dcpaud_legacy_current->instance = 6;
	dcpaud_replaced_work(&audio->replaced_work);
	KUNIT_EXPECT_EQ(test, (int)sub->runtime->state, (int)SNDRV_PCM_STATE_XRUN);
	KUNIT_EXPECT_STREQ(test, dcpaud_legacy_current->sequence, "TQXS");
	KUNIT_ASSERT_EQ(test, dcp_pcm_sync_stop(sub), 0);
	KUNIT_EXPECT_EQ(test, dcpaud_legacy_usage(audio), 0);

	/* Prepared again by userspace, the next START is the successor's */
	KUNIT_ASSERT_EQ(test, dcp_pcm_trigger(sub, SNDRV_PCM_TRIGGER_START), 0);
	KUNIT_EXPECT_EQ(test, audio->start_gen, 6ULL);
	KUNIT_ASSERT_EQ(test, dcp_pcm_trigger(sub, SNDRV_PCM_TRIGGER_STOP), 0);
	KUNIT_ASSERT_EQ(test, dcp_pcm_sync_stop(sub), 0);
}

/* A connect with the stream's own instance still published leaves it playing */
static void dcpaud_legacy_same_instance_keeps_stream(struct kunit *test)
{
	struct dcp_audio *audio;
	struct snd_pcm_substream *sub = dcpaud_legacy_running(test, &audio);

	dcpaud_replaced_work(&audio->replaced_work);
	KUNIT_EXPECT_EQ(test, (int)sub->runtime->state, (int)SNDRV_PCM_STATE_RUNNING);
	KUNIT_EXPECT_STREQ(test, dcpaud_legacy_current->sequence, "TQ");
	KUNIT_ASSERT_EQ(test, dcp_pcm_trigger(sub, SNDRV_PCM_TRIGGER_STOP), 0);
	KUNIT_ASSERT_EQ(test, dcp_pcm_sync_stop(sub), 0);
	KUNIT_EXPECT_EQ(test, dcpaud_legacy_usage(audio), 0);
}

/* A stream playing into the void has no link to lose */
static void dcpaud_legacy_replaced_instance_keeps_void(struct kunit *test)
{
	struct dcp_audio *audio;
	struct snd_pcm_substream *sub = dcpaud_legacy_setup(test, &audio);

	sub->runtime->status = kunit_kzalloc(test, sizeof(*sub->runtime->status), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, sub->runtime->status);
	sub->ops = &dcp_playback_ops;
	INIT_WORK(&audio->replaced_work, dcpaud_replaced_work);
	kunit_activate_static_stub(test, dcp_audiosrv_instance, dcpaud_legacy_instance);
	audio->open_unplugged = true;
	sub->runtime->period_size = 480000;
	KUNIT_ASSERT_EQ(test, dcp_pcm_trigger(sub, SNDRV_PCM_TRIGGER_START), 0);
	sub->runtime->state = SNDRV_PCM_STATE_RUNNING;
	dcpaud_legacy_current->instance = 6;
	dcpaud_replaced_work(&audio->replaced_work);
	KUNIT_EXPECT_EQ(test, (int)sub->runtime->state, (int)SNDRV_PCM_STATE_RUNNING);
	KUNIT_ASSERT_EQ(test, dcp_pcm_trigger(sub, SNDRV_PCM_TRIGGER_STOP), 0);
	KUNIT_ASSERT_EQ(test, dcp_pcm_sync_stop(sub), 0);
}
#endif

static int dcpaud_legacy_get_elements(struct device *dev, void *elements, size_t maxsize)
{
	struct dcpaud_legacy_test *t = dcpaud_legacy_current;

	t->elements_asked = maxsize;
	/* What the service returns: cut off at the buffer's end */
	memset(elements, 0xa5, min(t->catalog, maxsize));
	return 0;
}

static int dcpaud_legacy_get_attrs(struct device *dev, void *attrs, size_t maxsize)
{
	return 0;
}

static void dcpaud_legacy_free(void *data)
{
	kvfree(data);
}

static void dcpaud_legacy_elements_capacity(struct kunit *test)
{
	struct dcp_audio *audio;
	u8 *elements;

	dcpaud_legacy_setup(test, &audio);
	elements = kvzalloc(DCPAUD_ELEMENTS_MAXSIZE, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, elements);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, dcpaud_legacy_free, elements), 0);
	audio->elements = elements;
	audio->productattrs = kunit_kzalloc(test, DCPAUD_PRODUCTATTRS_MAXSIZE, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, audio->productattrs);
	kunit_activate_static_stub(test, dcp_audiosrv_get_elements, dcpaud_legacy_get_elements);
	kunit_activate_static_stub(test, dcp_audiosrv_get_product_attrs, dcpaud_legacy_get_attrs);

	/* A TV behind a USB-C to HDMI adapter: 17312 bytes of elements */
	dcpaud_legacy_current->catalog = 17312;
	KUNIT_ASSERT_FALSE(test, dcpaud_native_link(audio));
	KUNIT_ASSERT_EQ(test, dcpaud_read_remote_info(audio), 0);
	KUNIT_EXPECT_EQ(test, dcpaud_legacy_current->elements_asked, (size_t)SZ_256K);
	KUNIT_EXPECT_EQ(test, elements[17311], 0xa5);
	KUNIT_EXPECT_EQ(test, elements[17312], 0);
}

/*
 * Free the buffer snd_pcm_set_managed_buffer() preallocated. The ALSA helper
 * for this, snd_pcm_lib_preallocate_free(), is not exported to modules, and
 * the test PCM has no substream list for the _for_all() variant to walk.
 */
static void dcpaud_legacy_prealloc_free(void *data)
{
	struct snd_pcm_substream *sub = data;

	if (sub->dma_buffer.area)
		snd_dma_free_pages(&sub->dma_buffer);
}

/*
 * Unplugged opens allocate an uncounted vmalloc void buffer without
 * snd_pcm_set_managed_buffer(): hw_params re-entry and hw_free must free it
 * symmetrically without calling snd_pcm_lib_free_pages(), so card memory
 * accounting does not underflow and subsequent plugged hw_params succeeds.
 */
static void dcpaud_legacy_unplugged_void_buffer(struct kunit *test)
{
	struct snd_card *card = kunit_kzalloc(test, sizeof(*card), GFP_KERNEL);
	struct dcp_audio *dcpaud = kunit_kzalloc(test, sizeof(*dcpaud), GFP_KERNEL);
	struct snd_pcm *pcm = kunit_kzalloc(test, sizeof(*pcm), GFP_KERNEL);
	struct snd_pcm_substream *sub = kunit_kzalloc(test, sizeof(*sub), GFP_KERNEL);
	struct snd_pcm_runtime *runtime = kunit_kzalloc(test, sizeof(*runtime), GFP_KERNEL);
	struct snd_pcm_hw_params *params = kunit_kzalloc(test, sizeof(*params), GFP_KERNEL);
	struct snd_interval *buf_bytes;

	KUNIT_ASSERT_NOT_NULL(test, card);
	KUNIT_ASSERT_NOT_NULL(test, dcpaud);
	KUNIT_ASSERT_NOT_NULL(test, pcm);
	KUNIT_ASSERT_NOT_NULL(test, sub);
	KUNIT_ASSERT_NOT_NULL(test, runtime);
	KUNIT_ASSERT_NOT_NULL(test, params);

	mutex_init(&card->memory_mutex);
	pcm->card = card;
	pcm->private_data = dcpaud;
	sub->pcm = pcm;
	sub->runtime = runtime;
	sub->stream = SNDRV_PCM_STREAM_PLAYBACK;
	dcpaud->substream = sub;
	mutex_init(&dcpaud->data_lock);
	mutex_init(&dcpaud->runtime_lock);
	INIT_DELAYED_WORK(&dcpaud->void_work, dcpaud_void_work);
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test, dcpaud_legacy_prealloc_free, sub),
			0);

	/* Unplugged open: no managed buffer, no card allocation accounting. */
	dcpaud->connected = false;
	KUNIT_ASSERT_EQ(test, dcp_pcm_open(sub), 0);
	KUNIT_EXPECT_TRUE(test, dcpaud->open_unplugged);
	KUNIT_EXPECT_EQ(test, (int)sub->managed_buffer_alloc, 0);

	buf_bytes = hw_param_interval(params, SNDRV_PCM_HW_PARAM_BUFFER_BYTES);
	buf_bytes->min = SZ_8K;
	buf_bytes->max = SZ_8K;
	KUNIT_ASSERT_EQ(test, dcp_pcm_hw_params(sub, params), 0);
	KUNIT_EXPECT_NOT_NULL(test, runtime->dma_area);
	KUNIT_EXPECT_NOT_NULL(test, runtime->dma_buffer_p);
	KUNIT_EXPECT_EQ(test, runtime->dma_buffer_p->dev.type,
			SNDRV_DMA_TYPE_VMALLOC);
	KUNIT_EXPECT_PTR_EQ(test, runtime->dma_buffer_p, dcpaud->void_dmab);
	KUNIT_EXPECT_EQ(test, card->total_pcm_alloc_bytes, (size_t)0);

	/* Re-entering hw_params with a larger buffer frees the prior void buffer cleanly. */
	buf_bytes->min = SZ_16K;
	buf_bytes->max = SZ_16K;
	KUNIT_ASSERT_EQ(test, dcp_pcm_hw_params(sub, params), 0);
	KUNIT_EXPECT_NOT_NULL(test, runtime->dma_area);
	KUNIT_EXPECT_EQ(test, runtime->dma_bytes, (size_t)SZ_16K);
	KUNIT_EXPECT_PTR_EQ(test, runtime->dma_buffer_p, dcpaud->void_dmab);
	KUNIT_EXPECT_EQ(test, card->total_pcm_alloc_bytes, (size_t)0);

	KUNIT_ASSERT_EQ(test, dcp_pcm_hw_free(sub), 0);
	KUNIT_EXPECT_NULL(test, runtime->dma_area);
	KUNIT_EXPECT_NULL(test, runtime->dma_buffer_p);
	KUNIT_EXPECT_NULL(test, dcpaud->void_dmab);
	KUNIT_EXPECT_EQ(test, card->total_pcm_alloc_bytes, (size_t)0);
	KUNIT_ASSERT_EQ(test, dcp_pcm_close(sub), 0);

	/* Subsequent plugged hw_params must succeed without underflow. */
	dcpaud->connected = true;
	dcpaud->open_unplugged = false;
	KUNIT_ASSERT_EQ(test,
			snd_pcm_set_managed_buffer(sub, SNDRV_DMA_TYPE_VMALLOC,
						   NULL, SZ_1M, SIZE_MAX),
			0);
	KUNIT_EXPECT_EQ(test, card->total_pcm_alloc_bytes, (size_t)SZ_1M);
	KUNIT_EXPECT_GE(test, snd_pcm_lib_malloc_pages(sub, SZ_64K), 0);
	KUNIT_EXPECT_NOT_NULL(test, runtime->dma_area);
	/* Keep managed buffer intact in dcpaud_alloc_void_buffer/dcp_pcm_hw_free. */
	dcpaud->open_cookie = dcpaud->connection_cookie + 1;
	KUNIT_ASSERT_EQ(test, dcpaud_alloc_void_buffer(sub, SZ_64K), 0);
	KUNIT_EXPECT_NULL(test, dcpaud->void_dmab);
	KUNIT_ASSERT_EQ(test, dcp_pcm_hw_free(sub), 0);
	KUNIT_EXPECT_NOT_NULL(test, runtime->dma_area);
	KUNIT_ASSERT_EQ(test, snd_pcm_lib_free_pages(sub), 0);
	KUNIT_EXPECT_NULL(test, runtime->dma_area);
	KUNIT_EXPECT_EQ(test, card->total_pcm_alloc_bytes, (size_t)SZ_1M);
}

/*
 * Hotplugging a monitor (and running dcpaud_before_modeset -> dcpaud_init_dma)
 * while an unplugged PCM is open with a void buffer must never arm managed
 * buffers mid-open, and dcpaud_free_void_buffer() must only free void_dmab.
 */
static void dcpaud_legacy_unplugged_hotplug_managed_buffer(struct kunit *test)
{
	struct snd_card *card = kunit_kzalloc(test, sizeof(*card), GFP_KERNEL);
	struct dcp_audio *dcpaud = kunit_kzalloc(test, sizeof(*dcpaud), GFP_KERNEL);
	struct snd_pcm *pcm = kunit_kzalloc(test, sizeof(*pcm), GFP_KERNEL);
	struct snd_pcm_substream *sub = kunit_kzalloc(test, sizeof(*sub), GFP_KERNEL);
	struct snd_pcm_runtime *runtime = kunit_kzalloc(test, sizeof(*runtime), GFP_KERNEL);
	struct snd_pcm_hw_params *params = kunit_kzalloc(test, sizeof(*params), GFP_KERNEL);
	struct dma_device *dma = kunit_kzalloc(test, sizeof(*dma), GFP_KERNEL);
	struct dma_chan *chan = kunit_kzalloc(test, sizeof(*chan), GFP_KERNEL);
	struct device *dma_dev = kunit_kzalloc(test, sizeof(*dma_dev), GFP_KERNEL);
	struct snd_interval *buf_bytes;

	KUNIT_ASSERT_NOT_NULL(test, card);
	KUNIT_ASSERT_NOT_NULL(test, dcpaud);
	KUNIT_ASSERT_NOT_NULL(test, pcm);
	KUNIT_ASSERT_NOT_NULL(test, sub);
	KUNIT_ASSERT_NOT_NULL(test, runtime);
	KUNIT_ASSERT_NOT_NULL(test, params);
	KUNIT_ASSERT_NOT_NULL(test, dma);
	KUNIT_ASSERT_NOT_NULL(test, chan);
	KUNIT_ASSERT_NOT_NULL(test, dma_dev);

	mutex_init(&card->memory_mutex);
	pcm->card = card;
	pcm->private_data = dcpaud;
	sub->pcm = pcm;
	sub->runtime = runtime;
	sub->stream = SNDRV_PCM_STREAM_PLAYBACK;
	dcpaud->substream = sub;
	mutex_init(&dcpaud->data_lock);
	mutex_init(&dcpaud->runtime_lock);
	INIT_DELAYED_WORK(&dcpaud->void_work, dcpaud_void_work);
	dma->dev = dma_dev;
	chan->device = dma;
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test, dcpaud_legacy_prealloc_free, sub),
			0);

	/* 1. Unplugged open -> hw_params 8K. */
	dcpaud->connected = false;
	KUNIT_ASSERT_EQ(test, dcp_pcm_open(sub), 0);
	KUNIT_EXPECT_TRUE(test, dcpaud->open_unplugged);
	KUNIT_EXPECT_EQ(test, (int)sub->managed_buffer_alloc, 0);

	buf_bytes = hw_param_interval(params, SNDRV_PCM_HW_PARAM_BUFFER_BYTES);
	buf_bytes->min = SZ_8K;
	buf_bytes->max = SZ_8K;
	KUNIT_ASSERT_EQ(test, dcp_pcm_hw_params(sub, params), 0);
	KUNIT_EXPECT_NOT_NULL(test, dcpaud->void_dmab);
	KUNIT_EXPECT_PTR_EQ(test, runtime->dma_buffer_p, dcpaud->void_dmab);
	KUNIT_EXPECT_EQ(test, card->total_pcm_alloc_bytes, (size_t)0);

	/* 2. Simulate hotplug + dcpaud_before_modeset() calling dcpaud_init_dma(). */
	dcpaud->connected = true;
	dcpaud->connection_cookie++;
	dcpaud->chan = chan;
	KUNIT_ASSERT_EQ(test, dcpaud_init_dma(dcpaud), 0);
	KUNIT_EXPECT_EQ(test, (int)sub->managed_buffer_alloc, 0);
	KUNIT_EXPECT_EQ(test, sub->dma_buffer.dev.type, SNDRV_DMA_TYPE_UNKNOWN);

	/* 3. hw_params 16K -> hw_free -> close without underflow or freeing &sub->dma_buffer. */
	buf_bytes->min = SZ_16K;
	buf_bytes->max = SZ_16K;
	KUNIT_ASSERT_EQ(test, dcp_pcm_hw_params(sub, params), 0);
	KUNIT_EXPECT_NOT_NULL(test, dcpaud->void_dmab);
	KUNIT_EXPECT_PTR_EQ(test, runtime->dma_buffer_p, dcpaud->void_dmab);
	KUNIT_EXPECT_PTR_NE(test, runtime->dma_buffer_p, &sub->dma_buffer);
	KUNIT_EXPECT_EQ(test, runtime->dma_bytes, (size_t)SZ_16K);
	KUNIT_EXPECT_EQ(test, card->total_pcm_alloc_bytes, (size_t)0);

	KUNIT_ASSERT_EQ(test, dcp_pcm_hw_free(sub), 0);
	KUNIT_EXPECT_NULL(test, dcpaud->void_dmab);
	KUNIT_EXPECT_NULL(test, runtime->dma_buffer_p);
	KUNIT_EXPECT_EQ(test, card->total_pcm_alloc_bytes, (size_t)0);
	KUNIT_ASSERT_EQ(test, dcp_pcm_close(sub), 0);
	KUNIT_EXPECT_EQ(test, card->total_pcm_alloc_bytes, (size_t)0);

	/* 4. Structural guard: dcpaud_free_void_buffer() never frees &sub->dma_buffer. */
	buf_bytes->min = SZ_8K;
	buf_bytes->max = SZ_8K;
	dcpaud->open_unplugged = true;
	KUNIT_ASSERT_EQ(test, dcp_pcm_hw_params(sub, params), 0);
	KUNIT_ASSERT_NOT_NULL(test, dcpaud->void_dmab);
	runtime->dma_buffer_p = &sub->dma_buffer;
	dcpaud_free_void_buffer(sub);
	KUNIT_EXPECT_NULL(test, dcpaud->void_dmab);
	KUNIT_EXPECT_PTR_EQ(test, runtime->dma_buffer_p, &sub->dma_buffer);
	dcpaud_free_void_buffer(sub);
	KUNIT_EXPECT_PTR_EQ(test, runtime->dma_buffer_p, &sub->dma_buffer);
	runtime->dma_buffer_p = NULL;
	runtime->dma_area = NULL;
	runtime->dma_bytes = 0;
}

static int dcpaud_legacy_dma_get_stub(struct device *dev)
{
	dcpaud_legacy_record('G');
	return 0;
}

static void dcpaud_legacy_dma_put_stub(struct device *dev)
{
	dcpaud_legacy_record('P');
}

static int dcpaud_legacy_unprepare_stub(struct device *dev)
{
	return 0;
}

#if IS_ENABLED(CONFIG_DMADEVICES)
static int dcpaud_legacy_dma_probe(struct platform_device *pdev)
{
	return 0;
}

static struct platform_driver dcpaud_legacy_dma_driver = {
	.probe = dcpaud_legacy_dma_probe,
	.driver = {
		.name = "dcpaud-legacy-dma",
		.owner = THIS_MODULE,
	},
};

static void dcpaud_legacy_dma_unreg(void *data)
{
	dma_async_device_unregister(data);
}

static void dcpaud_legacy_dma_release(void *data)
{
	struct dcp_audio *dcpaud = data;

	if (dcpaud->chan) {
		dma_release_channel(dcpaud->chan);
		dcpaud->chan = NULL;
	}
}

static bool dcpaud_legacy_dma_filter(struct dma_chan *chan, void *param)
{
	return chan == param;
}
#endif

/*
 * playback -> close -> unplug -> idle-off -> reopen -> hw_params:
 * a plugged open arms managed_buffer_alloc on the persistent substream, and a
 * subsequent unplugged reopen after close + unplug + idle-off must clear it so
 * ALSA does not allocate or reuse the managed DMA buffer before hw_params and
 * instead takes the uncounted vmalloc void buffer path. Re-plugging re-arms it.
 */
static void dcpaud_legacy_plugged_close_unplug_reopen_vmalloc(struct kunit *test)
{
	struct dcpaud_legacy_test *t = kunit_kzalloc(test, sizeof(*t), GFP_KERNEL);
	struct snd_card *card = kunit_kzalloc(test, sizeof(*card), GFP_KERNEL);
	struct dcp_audio *dcpaud = kunit_kzalloc(test, sizeof(*dcpaud), GFP_KERNEL);
	struct snd_pcm *pcm = kunit_kzalloc(test, sizeof(*pcm), GFP_KERNEL);
	struct snd_pcm_substream *sub = kunit_kzalloc(test, sizeof(*sub), GFP_KERNEL);
	struct snd_pcm_runtime *runtime = kunit_kzalloc(test, sizeof(*runtime), GFP_KERNEL);
	struct snd_pcm_hw_params *params = kunit_kzalloc(test, sizeof(*params), GFP_KERNEL);
	struct platform_device *dcp_pdev, *dma_pdev;
	struct snd_interval *buf_bytes;
	u8 *elements;

	KUNIT_ASSERT_NOT_NULL(test, t);
	KUNIT_ASSERT_NOT_NULL(test, card);
	KUNIT_ASSERT_NOT_NULL(test, dcpaud);
	KUNIT_ASSERT_NOT_NULL(test, pcm);
	KUNIT_ASSERT_NOT_NULL(test, sub);
	KUNIT_ASSERT_NOT_NULL(test, runtime);
	KUNIT_ASSERT_NOT_NULL(test, params);

	elements = kvzalloc(DCPAUD_ELEMENTS_MAXSIZE, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, elements);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, dcpaud_legacy_free, elements), 0);

	dcp_pdev = kunit_platform_device_alloc(test, "dcpaud-legacy-dcp", PLATFORM_DEVID_AUTO);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dcp_pdev);
	dma_pdev = kunit_platform_device_alloc(test, "dcpaud-legacy-dma", PLATFORM_DEVID_AUTO);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dma_pdev);
	KUNIT_ASSERT_EQ(test, dma_coerce_mask_and_coherent(&dma_pdev->dev, DMA_BIT_MASK(64)), 0);

	t->dma.dev = &dma_pdev->dev;
	t->dma.device_terminate_all = dcpaud_legacy_terminate;
	t->dma.device_synchronize = dcpaud_legacy_drain;
	t->dma.device_tx_status = dcpaud_legacy_status;
	t->dma.device_prep_dma_cyclic = dcpaud_legacy_prep;
	t->dma.device_issue_pending = dcpaud_legacy_issue;
	t->channel.device = &t->dma;
	dcpaud_legacy_current = t;

#if IS_ENABLED(CONFIG_DMADEVICES)
	KUNIT_ASSERT_EQ(test, kunit_platform_driver_register(test, &dcpaud_legacy_dma_driver), 0);
	KUNIT_ASSERT_EQ(test, kunit_platform_device_add(test, dma_pdev), 0);
	/* As on apple-sio: keeps dmaengine_get() users (async_tx) off the channel */
	dma_cap_set(DMA_PRIVATE, t->dma.cap_mask);
	dma_cap_set(DMA_SLAVE, t->dma.cap_mask);
	dma_cap_set(DMA_CYCLIC, t->dma.cap_mask);
	t->dma.directions = BIT(DMA_MEM_TO_DEV);
	t->dma.dst_addr_widths = BIT(DMA_SLAVE_BUSWIDTH_4_BYTES);
	t->dma.residue_granularity = DMA_RESIDUE_GRANULARITY_BURST;
	INIT_LIST_HEAD(&t->dma.channels);
	list_add_tail(&t->channel.device_node, &t->dma.channels);
	KUNIT_ASSERT_EQ(test, dma_async_device_register(&t->dma), 0);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, dcpaud_legacy_dma_unreg, &t->dma), 0);
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test, dcpaud_legacy_dma_release, dcpaud), 0);
	dcpaud->chan = dma_request_channel(t->dma.cap_mask, dcpaud_legacy_dma_filter,
					   &t->channel);
	KUNIT_ASSERT_PTR_EQ(test, dcpaud->chan, &t->channel);
#endif

	mutex_init(&card->memory_mutex);
	pcm->card = card;
	pcm->private_data = dcpaud;
	pcm->nonatomic = true;
	sub->pcm = pcm;
	sub->runtime = runtime;
	sub->stream = SNDRV_PCM_STREAM_PLAYBACK;
	dcpaud->dev = &dcp_pdev->dev;
	dcpaud->dcp_dev = &dcp_pdev->dev;
	t->dev = dcpaud->dev;
	dcpaud->substream = sub;
	dcpaud->elements = elements;
	dcpaud->productattrs = kunit_kzalloc(test, DCPAUD_PRODUCTATTRS_MAXSIZE, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dcpaud->productattrs);
	mutex_init(&dcpaud->data_lock);
	mutex_init(&dcpaud->runtime_lock);
#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T6030_AUDIO)
	mutex_init(&dcpaud->link_lock);
#endif
	INIT_DELAYED_WORK(&dcpaud->void_work, dcpaud_void_work);
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test, dcpaud_legacy_prealloc_free, sub),
			0);

	kunit_activate_static_stub(test, dcp_audio_dma_get, dcpaud_legacy_dma_get_stub);
	kunit_activate_static_stub(test, dcp_audio_dma_put, dcpaud_legacy_dma_put_stub);
#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T6030_AUDIO)
	kunit_activate_static_stub(test, dcp_audiosrv_instance, dcpaud_legacy_instance);
#endif
	kunit_activate_static_stub(test, dcp_audiosrv_get_elements, dcpaud_legacy_get_elements);
	kunit_activate_static_stub(test, dcp_audiosrv_get_product_attrs, dcpaud_legacy_get_attrs);
	kunit_activate_static_stub(test, dcp_audiosrv_unprepare, dcpaud_legacy_unprepare_stub);
	kunit_activate_static_stub(test, dcp_audiosrv_startlink, dcpaud_legacy_startlink);
	kunit_activate_static_stub(test, dcp_audiosrv_stoplink, dcpaud_legacy_stoplink);

	/* 1. Plugged playback -> hw_params -> hw_free -> close. */
	dcpaud->connected = true;
	dcpaud->connection_cookie = 1;
	if (!IS_ENABLED(CONFIG_DMADEVICES))
		dcpaud->chan = &t->channel;
	if (IS_ENABLED(CONFIG_DMADEVICES)) {
		KUNIT_ASSERT_EQ(test, dcp_pcm_open(sub), 0);
		KUNIT_EXPECT_FALSE(test, dcpaud->open_unplugged);
		KUNIT_EXPECT_STREQ(test, t->sequence, "G");
	} else {
		KUNIT_ASSERT_EQ(test, snd_dmaengine_pcm_open(sub, &t->channel), 0);
		KUNIT_ASSERT_EQ(test,
				snd_pcm_set_managed_buffer(sub, SNDRV_DMA_TYPE_DEV_IRAM,
							   &dma_pdev->dev, SZ_1M, SIZE_MAX),
				0);
	}
	KUNIT_EXPECT_EQ(test, (int)sub->managed_buffer_alloc, 1);
	KUNIT_EXPECT_EQ(test, card->total_pcm_alloc_bytes, (size_t)SZ_1M);

	buf_bytes = hw_param_interval(params, SNDRV_PCM_HW_PARAM_BUFFER_BYTES);
	buf_bytes->min = SZ_8K;
	buf_bytes->max = SZ_8K;
	if (sub->managed_buffer_alloc)
		KUNIT_ASSERT_GE(test,
				snd_pcm_lib_malloc_pages(sub, params_buffer_bytes(params)), 0);
	KUNIT_EXPECT_PTR_EQ(test, runtime->dma_buffer_p, &sub->dma_buffer);
	KUNIT_ASSERT_EQ(test, dcp_pcm_hw_free(sub), 0);
	if (sub->managed_buffer_alloc)
		KUNIT_ASSERT_EQ(test, snd_pcm_lib_free_pages(sub), 0);
	KUNIT_ASSERT_EQ(test, dcp_pcm_close(sub), 0);
	KUNIT_EXPECT_EQ(test, (int)sub->managed_buffer_alloc, 1);
	KUNIT_EXPECT_NULL(test, dcpaud->chan);
	if (IS_ENABLED(CONFIG_DMADEVICES))
		KUNIT_EXPECT_STREQ(test, t->sequence, "GXDP");

	/* 2. Unplug -> idle-off -> reopen -> hw_params must use vmalloc, not DMA. */
	dcpaud->connected = false;
	t->nsequence = 0;
	t->sequence[0] = '\0';
	memset(runtime, 0, sizeof(*runtime));

	KUNIT_ASSERT_EQ(test, dcp_pcm_open(sub), 0);
	KUNIT_EXPECT_TRUE(test, dcpaud->open_unplugged);
	KUNIT_EXPECT_EQ(test, (int)sub->managed_buffer_alloc, 0);
	KUNIT_EXPECT_STREQ(test, t->sequence, "");

	if (sub->managed_buffer_alloc)
		KUNIT_ASSERT_GE(test,
				snd_pcm_lib_malloc_pages(sub, params_buffer_bytes(params)), 0);
	KUNIT_ASSERT_EQ(test, dcp_pcm_hw_params(sub, params), 0);
	KUNIT_EXPECT_NOT_NULL(test, runtime->dma_area);
	KUNIT_EXPECT_NOT_NULL(test, runtime->dma_buffer_p);
	KUNIT_EXPECT_PTR_EQ(test, runtime->dma_buffer_p, dcpaud->void_dmab);
	KUNIT_EXPECT_PTR_NE(test, runtime->dma_buffer_p, &sub->dma_buffer);
	KUNIT_EXPECT_EQ(test, runtime->dma_buffer_p->dev.type, SNDRV_DMA_TYPE_VMALLOC);
	KUNIT_EXPECT_EQ(test, card->total_pcm_alloc_bytes, (size_t)SZ_1M);

	KUNIT_ASSERT_EQ(test, dcp_pcm_hw_free(sub), 0);
	if (sub->managed_buffer_alloc)
		KUNIT_ASSERT_EQ(test, snd_pcm_lib_free_pages(sub), 0);
	KUNIT_EXPECT_NULL(test, dcpaud->void_dmab);
	KUNIT_EXPECT_NULL(test, runtime->dma_buffer_p);
	KUNIT_ASSERT_EQ(test, dcp_pcm_close(sub), 0);
	KUNIT_EXPECT_EQ(test, card->total_pcm_alloc_bytes, (size_t)SZ_1M);

	/* 3. Re-plug re-arms managed_buffer_alloc cleanly. */
	if (IS_ENABLED(CONFIG_DMADEVICES)) {
		dcpaud->connected = true;
		dcpaud->connection_cookie++;
#if IS_ENABLED(CONFIG_DMADEVICES)
		dcpaud->chan = dma_request_channel(t->dma.cap_mask, dcpaud_legacy_dma_filter,
						   &t->channel);
		KUNIT_ASSERT_PTR_EQ(test, dcpaud->chan, &t->channel);
#endif
		memset(runtime, 0, sizeof(*runtime));
		KUNIT_ASSERT_EQ(test, dcp_pcm_open(sub), 0);
		KUNIT_EXPECT_FALSE(test, dcpaud->open_unplugged);
		KUNIT_EXPECT_EQ(test, (int)sub->managed_buffer_alloc, 1);
		if (sub->managed_buffer_alloc)
			KUNIT_ASSERT_GE(test,
					snd_pcm_lib_malloc_pages(sub, params_buffer_bytes(params)),
					0);
		KUNIT_EXPECT_PTR_EQ(test, runtime->dma_buffer_p, &sub->dma_buffer);
		KUNIT_ASSERT_EQ(test, dcp_pcm_hw_free(sub), 0);
		if (sub->managed_buffer_alloc)
			KUNIT_ASSERT_EQ(test, snd_pcm_lib_free_pages(sub), 0);
		KUNIT_ASSERT_EQ(test, dcp_pcm_close(sub), 0);
		KUNIT_EXPECT_EQ(test, (int)sub->managed_buffer_alloc, 1);
		KUNIT_EXPECT_EQ(test, card->total_pcm_alloc_bytes, (size_t)SZ_1M);
	}
}

#if IS_ENABLED(CONFIG_DMADEVICES)
static int dcpaud_legacy_get_elements_enodev(struct device *dev, void *elements,
					     size_t maxsize)
{
	return -ENODEV;
}

static struct snd_pcm_substream *
dcpaud_legacy_open_enodev_setup(struct kunit *test, struct dcpaud_legacy_test **tp,
				struct dcp_audio **audiop, struct snd_card **cardp)
{
	struct dcpaud_legacy_test *t = kunit_kzalloc(test, sizeof(*t), GFP_KERNEL);
	struct snd_card *card = kunit_kzalloc(test, sizeof(*card), GFP_KERNEL);
	struct dcp_audio *dcpaud = kunit_kzalloc(test, sizeof(*dcpaud), GFP_KERNEL);
	struct snd_pcm *pcm = kunit_kzalloc(test, sizeof(*pcm), GFP_KERNEL);
	struct snd_pcm_substream *sub = kunit_kzalloc(test, sizeof(*sub), GFP_KERNEL);
	struct snd_pcm_runtime *runtime = kunit_kzalloc(test, sizeof(*runtime), GFP_KERNEL);
	struct platform_device *dcp_pdev, *dma_pdev;

	KUNIT_ASSERT_NOT_NULL(test, t);
	KUNIT_ASSERT_NOT_NULL(test, card);
	KUNIT_ASSERT_NOT_NULL(test, dcpaud);
	KUNIT_ASSERT_NOT_NULL(test, pcm);
	KUNIT_ASSERT_NOT_NULL(test, sub);
	KUNIT_ASSERT_NOT_NULL(test, runtime);

	dcp_pdev = kunit_platform_device_alloc(test, "dcpaud-legacy-dcp", PLATFORM_DEVID_AUTO);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dcp_pdev);
	dma_pdev = kunit_platform_device_alloc(test, "dcpaud-legacy-dma", PLATFORM_DEVID_AUTO);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dma_pdev);
	KUNIT_ASSERT_EQ(test, dma_coerce_mask_and_coherent(&dma_pdev->dev, DMA_BIT_MASK(64)), 0);

	t->dma.dev = &dma_pdev->dev;
	t->dma.device_terminate_all = dcpaud_legacy_terminate;
	t->dma.device_synchronize = dcpaud_legacy_drain;
	t->dma.device_tx_status = dcpaud_legacy_status;
	t->dma.device_prep_dma_cyclic = dcpaud_legacy_prep;
	t->dma.device_issue_pending = dcpaud_legacy_issue;
	t->channel.device = &t->dma;
	dcpaud_legacy_current = t;

	KUNIT_ASSERT_EQ(test, kunit_platform_driver_register(test, &dcpaud_legacy_dma_driver), 0);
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
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, dcpaud_legacy_dma_unreg, &t->dma), 0);
	KUNIT_ASSERT_EQ(test,
			kunit_add_action_or_reset(test, dcpaud_legacy_dma_release, dcpaud), 0);
	dcpaud->chan = dma_request_channel(t->dma.cap_mask, dcpaud_legacy_dma_filter,
					   &t->channel);
	KUNIT_ASSERT_PTR_EQ(test, dcpaud->chan, &t->channel);

	mutex_init(&card->memory_mutex);
	pcm->card = card;
	pcm->private_data = dcpaud;
	pcm->nonatomic = true;
	sub->pcm = pcm;
	sub->runtime = runtime;
	sub->stream = SNDRV_PCM_STREAM_PLAYBACK;
	dcpaud->dev = &dcp_pdev->dev;
	dcpaud->dcp_dev = &dcp_pdev->dev;
	t->dev = dcpaud->dev;
	dcpaud->substream = sub;
	dcpaud->connected = true;
	dcpaud->connection_cookie = 5;
	mutex_init(&dcpaud->data_lock);
	mutex_init(&dcpaud->runtime_lock);
#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T6030_AUDIO)
	mutex_init(&dcpaud->link_lock);
#endif
	INIT_DELAYED_WORK(&dcpaud->void_work, dcpaud_void_work);

	kunit_activate_static_stub(test, dcp_audio_dma_get, dcpaud_legacy_dma_get_stub);
	kunit_activate_static_stub(test, dcp_audio_dma_put, dcpaud_legacy_dma_put_stub);
#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T6030_AUDIO)
	kunit_activate_static_stub(test, dcp_audiosrv_instance, dcpaud_legacy_instance);
#endif
	kunit_activate_static_stub(test, dcp_audiosrv_get_elements,
				   dcpaud_legacy_get_elements_enodev);
	kunit_activate_static_stub(test, dcp_audiosrv_get_product_attrs, dcpaud_legacy_get_attrs);

	*tp = t;
	*audiop = dcpaud;
	*cardp = card;
	return sub;
}

/*
 * When dcp_pcm_open() starts plugged, acquires DMA and dcp_audio_dma_get(),
 * and then falls back to an unplugged open on -ENODEV, it must release DMA,
 * put the DMA reference, install the integer periods constraint, and leave
 * runtime->private_data NULL so the unplugged stream runs purely on the void
 * path.
 */
static void dcpaud_legacy_open_enodev_releases_dma(struct kunit *test)
{
	struct snd_pcm_hw_params *params = kunit_kzalloc(test, sizeof(*params), GFP_KERNEL);
	struct dcpaud_legacy_test *t;
	struct dcp_audio *dcpaud;
	struct snd_card *card;
	struct snd_pcm_substream *sub;
	struct snd_interval *buf_bytes;

	KUNIT_ASSERT_NOT_NULL(test, params);
	sub = dcpaud_legacy_open_enodev_setup(test, &t, &dcpaud, &card);

	KUNIT_ASSERT_EQ(test, dcp_pcm_open(sub), 0);
	KUNIT_EXPECT_TRUE(test, dcpaud->open_unplugged);
	KUNIT_EXPECT_NE(test, dcpaud->open_cookie, dcpaud->connection_cookie);
	KUNIT_EXPECT_NULL(test, dcpaud->chan);
	KUNIT_EXPECT_STREQ(test, t->sequence, "GP");
	KUNIT_EXPECT_NULL(test, sub->runtime->private_data);
	KUNIT_EXPECT_EQ(test, (int)sub->managed_buffer_alloc, 0);
	KUNIT_EXPECT_EQ(test,
			(unsigned int)constrs_interval(&sub->runtime->hw_constraints,
						       SNDRV_PCM_HW_PARAM_PERIODS)->integer,
			1U);
	KUNIT_EXPECT_EQ(test, sub->runtime->hw.formats, dcp_pcm_hw_unplugged.formats);
	KUNIT_EXPECT_EQ(test, sub->runtime->hw.rates, dcp_pcm_hw_unplugged.rates);

	buf_bytes = hw_param_interval(params, SNDRV_PCM_HW_PARAM_BUFFER_BYTES);
	buf_bytes->min = SZ_8K;
	buf_bytes->max = SZ_8K;
	KUNIT_ASSERT_EQ(test, dcp_pcm_hw_params(sub, params), 0);
	KUNIT_EXPECT_NOT_NULL(test, dcpaud->void_dmab);
	KUNIT_EXPECT_PTR_EQ(test, sub->runtime->dma_buffer_p, dcpaud->void_dmab);
	KUNIT_EXPECT_EQ(test, card->total_pcm_alloc_bytes, (size_t)0);

	KUNIT_ASSERT_EQ(test, dcp_pcm_hw_free(sub), 0);
	KUNIT_EXPECT_NULL(test, dcpaud->void_dmab);
	KUNIT_ASSERT_EQ(test, dcp_pcm_close(sub), 0);
	/* No double dcp_audio_dma_put() on close. */
	KUNIT_EXPECT_STREQ(test, t->sequence, "GP");
}

#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T6030_AUDIO)
/*
 * On the same -ENODEV fallback while a native link is held with silence,
 * dcpaud_release_dma() preserves the channel for the held link while still
 * dropping the open's DMA reference and leaving the stream unplugged without
 * DMA attached.
 */
static void dcpaud_legacy_open_enodev_keeps_held_link(struct kunit *test)
{
	struct dcpaud_legacy_test *t;
	struct dcp_audio *dcpaud;
	struct snd_card *card;
	struct snd_pcm_substream *sub =
		dcpaud_legacy_open_enodev_setup(test, &t, &dcpaud, &card);

	dcpaud->native_link = true;
	dcpaud->silence = kunit_kzalloc(test, DCPAUD_SILENCE_BYTES, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dcpaud->silence);
	dcpaud->silence_running = true;
	dcpaud->idle_set = true;
	dcpaud->link_prepared = true;
	dcpaud->link_started = true;

	KUNIT_ASSERT_EQ(test, dcp_pcm_open(sub), 0);
	KUNIT_EXPECT_TRUE(test, dcpaud->open_unplugged);
	KUNIT_EXPECT_PTR_EQ(test, dcpaud->chan, &t->channel);
	KUNIT_EXPECT_STREQ(test, t->sequence, "GP");
	KUNIT_EXPECT_NULL(test, sub->runtime->private_data);
	KUNIT_EXPECT_EQ(test,
			(unsigned int)constrs_interval(&sub->runtime->hw_constraints,
						       SNDRV_PCM_HW_PARAM_PERIODS)->integer,
			1U);
	KUNIT_ASSERT_EQ(test, dcp_pcm_close(sub), 0);
	KUNIT_EXPECT_PTR_EQ(test, dcpaud->chan, &t->channel);
	KUNIT_EXPECT_STREQ(test, t->sequence, "GP");

	dcpaud->silence_running = false;
	dcpaud->idle_set = false;
	dcpaud->link_prepared = false;
	dcpaud->link_started = false;
	dcpaud->silence = NULL;
}
#endif
#endif

static noinline void dcpaud_legacy_poison_stack(void)
{
	u8 poison[256];

	memset(poison, 0xff, sizeof(poison));
	barrier_data(poison);
}

static void dcpaud_legacy_refine_fmt_mask_zeroes_upper_bits(struct kunit *test)
{
	const u64 mask = SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S32_LE |
			 BIT_ULL(40);
	struct snd_mask m;
	unsigned int i;

	snd_mask_any(&m);
	dcpaud_legacy_poison_stack();
	KUNIT_ASSERT_EQ(test, dcpaud_refine_fmt_mask(&m, mask), 1);
	KUNIT_EXPECT_EQ(test, m.bits[0], lower_32_bits(mask));
	KUNIT_EXPECT_EQ(test, m.bits[1], upper_32_bits(mask));
	for (i = 2; i < ARRAY_SIZE(m.bits); i++)
		KUNIT_EXPECT_EQ(test, m.bits[i], 0U);

	snd_mask_any(&m);
	KUNIT_EXPECT_EQ(test, dcpaud_refine_fmt_mask(&m, 0), -EINVAL);
}

static struct kunit_case dcpaud_legacy_cases[] = {
	KUNIT_CASE(dcpaud_legacy_stop_waits_for_dma),
	KUNIT_CASE(dcpaud_legacy_suspend_waits_for_dma),
	KUNIT_CASE(dcpaud_legacy_failed_start),
	KUNIT_CASE(dcpaud_legacy_void_takes_no_reference),
	KUNIT_CASE(dcpaud_legacy_elements_capacity),
	KUNIT_CASE(dcpaud_legacy_refine_fmt_mask_zeroes_upper_bits),
	KUNIT_CASE(dcpaud_legacy_unplugged_void_buffer),
	KUNIT_CASE(dcpaud_legacy_unplugged_hotplug_managed_buffer),
	KUNIT_CASE(dcpaud_legacy_plugged_close_unplug_reopen_vmalloc),
#if IS_ENABLED(CONFIG_DMADEVICES)
	KUNIT_CASE(dcpaud_legacy_open_enodev_releases_dma),
#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T6030_AUDIO)
	KUNIT_CASE(dcpaud_legacy_open_enodev_keeps_held_link),
#endif
#endif
#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T6030_AUDIO)
	KUNIT_CASE(dcpaud_legacy_replaced_instance_ends_stream),
	KUNIT_CASE(dcpaud_legacy_same_instance_keeps_stream),
	KUNIT_CASE(dcpaud_legacy_replaced_instance_keeps_void),
#endif
	{}
};

static struct kunit_suite dcpaud_legacy_suite = {
	.name = "apple-dcpaud-legacy",
	.test_cases = dcpaud_legacy_cases,
};

kunit_test_suite(dcpaud_legacy_suite);
