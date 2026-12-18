// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * DCP Audio Bits
 *
 * Copyright (C) The Asahi Linux Contributors
 *
 * TODO:
 *  - figure some nice identification of the sound card (in case
 *    there's many DCP instances)
 */

#include <kunit/static_stub.h>
#include <linux/component.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/dma/apple-sio.h>
#include <linux/dma-mapping.h>
#include <linux/kref.h>
#include <linux/of_dma.h>
#include <linux/of_graph.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/suspend.h>
#include <drm/drm_connector.h>
#include <drm/drm_eld.h>
#include <linux/hdmi.h>
#include <sound/control.h>
#include <sound/dmaengine_pcm.h>
#include <sound/memalloc.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>
#include <sound/initval.h>
#include <sound/jack.h>

#include "av.h"
#include "dcp.h"
#include "audio.h"
#include "parser.h"

/*
 * The element catalog capacity, on every firmware. Elements that do not
 * fit come back cut off at the buffer's end with a used size of 0: a TV
 * behind a USB-C to HDMI adapter has 17312 bytes of them. macOS 13 asks
 * for up to 256 KiB.
 */
#define DCPAUD_ELEMENTS_MAXSIZE		SZ_256K
#define DCPAUD_PRODUCTATTRS_MAXSIZE	1024
#define DCPAUD_ELD_SIZE			MAX_ELD_BYTES

/*
 * SIO takes one of its 64 descriptor slots per period, shared by all its
 * channels, and up to three DP audio outputs use one SIO. A stream with
 * more periods fails START with -ENOMEM.
 */
#define DCPAUD_PERIODS_MAX		16

/*
 * The silence a held link plays between streams, as the SIO channel's idle
 * transfer: SIO keeps up to four periods in flight, and a stream's first
 * period follows those (about 85 ms). Its four descriptor slots stay taken
 * while the link is held, next to a stream's sixteen at most.
 */
#define DCPAUD_SILENCE_PERIOD		SZ_4K
#define DCPAUD_SILENCE_BYTES		(4 * DCPAUD_SILENCE_PERIOD)

/*
 * A stream that ends into the held link's silence leaves up to four periods
 * issued, and dmaengine_synchronize() waits 500 ms for them before it stops
 * the channel. Streams on a port that holds links keep to 50 ms periods.
 */
#define DCPAUD_HELD_PERIOD_MAX_US	50000

struct dcp_audio {
	struct kref refcount;
	/* The display output the processor drives, from its device tree node */
	const char *port_name;
	const char *port_id;
	struct device *dev;
	struct device *dcp_dev;
	struct device *dma_dev;
	struct device_link *dma_link;
	struct dma_chan *chan;
	struct snd_card *card;
	struct snd_jack *jack;
	struct snd_kcontrol *eld_ctl;
	struct snd_pcm_substream *substream;
	/*
	 * ALSA detaches runtime after .close without the stream lock. Keep
	 * asynchronous stops inside the driver's open interval. Do not take
	 * pcm->open_mutex from a service callback: open and close can wait
	 * for that service. Take runtime_lock before the stream lock.
	 */
	struct mutex runtime_lock;
	bool runtime_live;
	unsigned int open_cookie;
	bool open_unplugged;
	/* Suspended for a system sleep and kept when its sink went, see dcpaud_take_kept() */
	bool kept;

	struct mutex data_lock;
	bool dcp_connected; /// dcp status keep for delayed initialization
	bool connected;
	unsigned int connection_cookie;
	/* The connected sink's ELD, zero while none is; data_lock */
	u8 eld[DCPAUD_ELD_SIZE];
	/* When the sink was last connected */
	ktime_t connected_at;

	struct snd_pcm_chmap_elem selected_chmap;
	struct dcp_sound_cookie selected_cookie;
	/* stream runs without a sink, see dcpaud_void_start() */
	bool void_running;
	struct snd_dma_buffer *void_dmab;
	ktime_t void_start;
	u64 void_periods;
	struct delayed_work void_work;
	/* The stream holds a runtime PM reference, put in sync_stop; stream lock */
	bool pm_held;
	/* The service instance the stream's link started on; stream lock */
	u64 start_gen;
#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T6030_AUDIO)
	/* Ends a stream on a replaced instance, see dcpaud_replaced_work() */
	struct work_struct replaced_work;
	/* replaced_work is enabled: the card is bound, see dcpaud_comp_unbind() */
	bool replaced_enabled;
#endif
	void *elements;
	void *productattrs;

	struct snd_pcm_chmap *chmap_info;
#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T6030_AUDIO)
	/*
	 * DCP firmware 14.7, external role (T6030 external processor): the
	 * native link lifecycle, one link per stream start
	 * (dcp_native_playback_ops).
	 */
	bool native_link;
	struct mutex link_lock;
	bool link_prepared;
	bool link_started;
	/* The element the link was prepared with */
	struct dcp_sound_cookie link_cookie;
	/* START issued the stream's DMA */
	bool stream_dma;
	/* STOP left the DMA playing the cleared buffer, see dcp_pcm_native_sync_stop() */
	bool dma_cleared;
	/* Drops a held link whose service went, see dcpaud_disconnect() */
	struct work_struct stale_work;
	/* The held link's silence, see dcpaud_silence_start() */
	void *silence;
	dma_addr_t silence_addr;
	bool silence_running;
	/* The silence is the channel's idle transfer, see dcpaud_idle() */
	bool idle_set;
	/* It holds a PM reference: its removal failed, see dcpaud_silence_stop() */
	bool idle_pm;
#endif
	/* Runtime PM was enabled at bind, see dcpaud_hold_link_locked() */
	bool rpm_enabled;
	/* Bound directly without a display-subsystem component master (T8152 iBoot) */
	bool standalone;
};

struct dcpaud_card {
	struct dcp_audio *dcpaud;
	struct device *dcp_dev;
	struct device *dma_dev;
};

static void dcpaud_release(struct kref *kref)
{
	struct dcp_audio *dcpaud = container_of(kref, struct dcp_audio, refcount);

	kfree(dcpaud->productattrs);
	kvfree(dcpaud->elements);
	kfree(dcpaud);
}

static void dcpaud_get(struct dcp_audio *dcpaud)
{
	kref_get(&dcpaud->refcount);
}

static void dcpaud_put(struct dcp_audio *dcpaud)
{
	kref_put(&dcpaud->refcount, dcpaud_release);
}

static void dcpaud_put_action(void *data)
{
	dcpaud_put(data);
}

static void dcpaud_card_free(struct snd_card *card)
{
	struct dcpaud_card *cpriv = card->private_data;

	if (!cpriv)
		return;
	put_device(cpriv->dma_dev);
	put_device(cpriv->dcp_dev);
	if (cpriv->dcpaud)
		dcpaud_put(cpriv->dcpaud);
}

/*
 * PCM close and teardown callbacks can run after dcpaud_unbind() has cleared
 * dcpaud->dcp_dev. Prefer the card-owned reference held until dcpaud_card_free().
 */
static struct device *dcpaud_substream_dcp_dev(struct snd_pcm_substream *substream)
{
	struct dcp_audio *dcpaud = substream->pcm->private_data;
	struct snd_card *card = substream->pcm->card;
	struct dcpaud_card *cpriv = card ? card->private_data : NULL;

	return cpriv && cpriv->dcp_dev ? cpriv->dcp_dev : READ_ONCE(dcpaud->dcp_dev);
}

static struct apple_dcp *dcpaud_get_dcp(struct dcp_audio *dcpaud)
{
	struct device *dcp_dev = READ_ONCE(dcpaud->dcp_dev);

	return dcp_dev ? dev_get_drvdata(dcp_dev) : NULL;
}

/* Native external audio service (DRM_APPLE_DCP_T6030_AUDIO only). */
static inline bool dcpaud_native_link(struct dcp_audio *dcpaud)
{
#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T6030_AUDIO)
	return dcpaud->native_link;
#else
	return false;
#endif
}

static const struct snd_pcm_hardware dcp_pcm_hw = {
	.info	 = SNDRV_PCM_INFO_MMAP | SNDRV_PCM_INFO_MMAP_VALID |
		   SNDRV_PCM_INFO_INTERLEAVED,
	.formats = SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S20_LE |
		   SNDRV_PCM_FMTBIT_S24_LE | SNDRV_PCM_FMTBIT_S32_LE,
	.rates			= SNDRV_PCM_RATE_CONTINUOUS,
	.rate_min		= 0,
	.rate_max		= UINT_MAX,
	.channels_min		= 1,
	.channels_max		= 16,
	.buffer_bytes_max	= SIZE_MAX,
	.period_bytes_min	= 4096, /* TODO */
	.period_bytes_max	= SIZE_MAX,
	.periods_min		= 2,
	.periods_max		= DCPAUD_PERIODS_MAX,
};

/*
 * Without a sink the DCP has no audio elements to derive constraints from.
 * Offer a plain stereo format so that the PCM can still be opened and
 * configured, as HDMI PCMs on other platforms can. Userspace (PipeWire,
 * PulseAudio) probes the PCM once when the card appears and drops the
 * output for good if that fails, so a monitor attached later would never
 * show up. The stream then plays into the void, see dcpaud_void_start().
 */
static const struct snd_pcm_hardware dcp_pcm_hw_unplugged = {
	.info	 = SNDRV_PCM_INFO_MMAP | SNDRV_PCM_INFO_MMAP_VALID |
		   SNDRV_PCM_INFO_INTERLEAVED,
	.formats = SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S24_LE |
		   SNDRV_PCM_FMTBIT_S32_LE,
	.rates			= SNDRV_PCM_RATE_32000 | SNDRV_PCM_RATE_44100 |
				  SNDRV_PCM_RATE_48000,
	.rate_min		= 32000,
	.rate_max		= 48000,
	.channels_min		= 2,
	.channels_max		= 2,
	.buffer_bytes_max	= SIZE_MAX,
	.period_bytes_min	= 4096,
	.period_bytes_max	= SIZE_MAX,
	.periods_min		= 2,
	.periods_max		= DCPAUD_PERIODS_MAX,
};

static int dcpaud_read_remote_info_dev(struct dcp_audio *dcpaud,
				       struct device *dcp_dev)
{
	int ret;

	ret = dcp_audiosrv_get_elements(dcp_dev, dcpaud->elements,
					DCPAUD_ELEMENTS_MAXSIZE);
	if (ret < 0)
		return ret;

	ret = dcp_audiosrv_get_product_attrs(dcp_dev, dcpaud->productattrs,
					     DCPAUD_PRODUCTATTRS_MAXSIZE);
	if (ret < 0)
		return ret;

	return 0;
}

static int dcpaud_read_remote_info(struct dcp_audio *dcpaud)
{
	return dcpaud_read_remote_info_dev(dcpaud, READ_ONCE(dcpaud->dcp_dev));
}

static int dcpaud_interval_bitmask(struct snd_interval *i,
				   unsigned int mask)
{
	struct snd_interval range;
	if (!mask)
		return -EINVAL;

	snd_interval_any(&range);
	range.min = __ffs(mask);
	range.max = __fls(mask);
	return snd_interval_refine(i, &range);
}

extern const struct snd_pcm_hw_constraint_list snd_pcm_known_rates;

static void dcpaud_fill_fmt_sieve(struct snd_pcm_hw_params *params,
				  struct dcp_sound_format_mask *sieve)
{
	struct snd_interval *c = hw_param_interval(params,
				SNDRV_PCM_HW_PARAM_CHANNELS);
	struct snd_interval *r = hw_param_interval(params,
				SNDRV_PCM_HW_PARAM_RATE);
	struct snd_mask *f = hw_param_mask(params,
				SNDRV_PCM_HW_PARAM_FORMAT);
	int i;

	sieve->nchans = GENMASK(c->max, c->min);
	sieve->formats = f->bits[0] | ((u64) f->bits[1]) << 32; /* TODO: don't open-code */

	sieve->rates = 0;
	for (i = 0; i < snd_pcm_known_rates.count; i++) {
		unsigned int rate = snd_pcm_known_rates.list[i];

		if (snd_interval_test(r, rate))
			sieve->rates |= 1u << i;
	}
}

static void dcpaud_consult_elements(struct dcp_audio *dcpaud,
				    struct snd_pcm_hw_params *params,
				    struct dcp_sound_format_mask *hits)
{
	struct dcp_sound_format_mask sieve;
	struct dcp_parse_ctx elements = {
		.dcp = dcpaud_get_dcp(dcpaud),
		.blob = dcpaud->elements + 4,
		.len = DCPAUD_ELEMENTS_MAXSIZE - 4,
		.pos = 0,
#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T6030_AUDIO)
		.v14_7_audio = dcpaud->native_link,
#endif
	};

	dcpaud_fill_fmt_sieve(params, &sieve);
	dev_dbg(dcpaud->dev, "elements in: %llx %x %x\n", sieve.formats, sieve.nchans, sieve.rates);
	parse_sound_constraints(&elements, &sieve, hits);
	dev_dbg(dcpaud->dev, "elements out: %llx %x %x\n", hits->formats, hits->nchans, hits->rates);
}

#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T6030_AUDIO)
/*
 * Firmware 27's external role takes the stream's format as its link data,
 * not the element's ElementData: macOS 27 links stereo 24-bit 48 kHz on
 * the M5 Pro as (1, 2, 24, 48000). @sieve is the selected element's: one
 * channel count, sample format and rate.
 */
static void dcpaud_link_format(struct dcp_audio *dcpaud,
			       const struct dcp_sound_format_mask *sieve)
{
	struct dcp_audio_link_format *f = (void *)&dcpaud->selected_cookie;
	unsigned long rate_bit;
	int width;

	if (!dcp_audiosrv_link_by_format(dcpaud->dcp_dev) || !sieve->formats ||
	    !sieve->nchans || !sieve->rates)
		return;
	width = snd_pcm_format_width((__force snd_pcm_format_t)__ffs64(sieve->formats));
	rate_bit = __ffs(sieve->rates);
	if (width < 0 || rate_bit >= snd_pcm_known_rates.count)
		return;
	memset(&dcpaud->selected_cookie, 0, sizeof(dcpaud->selected_cookie));
	f->format = cpu_to_le32(1);
	f->channels = cpu_to_le32(__ffs(sieve->nchans));
	f->sample_size = cpu_to_le32(width);
	f->rate = cpu_to_le32(snd_pcm_known_rates.list[rate_bit]);
}
#else
static void dcpaud_link_format(struct dcp_audio *dcpaud,
			       const struct dcp_sound_format_mask *sieve)
{
}
#endif

static int dcpaud_select_cookie(struct dcp_audio *dcpaud,
				 struct snd_pcm_hw_params *params)
{
	struct dcp_sound_format_mask sieve;
	struct dcp_parse_ctx elements = {
		.dcp = dcpaud_get_dcp(dcpaud),
		.blob = dcpaud->elements + 4,
		.len = DCPAUD_ELEMENTS_MAXSIZE - 4,
		.pos = 0,
#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T6030_AUDIO)
		.v14_7_audio = dcpaud->native_link,
#endif
	};
	int ret;

	dcpaud_fill_fmt_sieve(params, &sieve);
	ret = parse_sound_mode(&elements, &sieve, &dcpaud->selected_chmap,
			       &dcpaud->selected_cookie);
	if (ret > 0)
		dcpaud_link_format(dcpaud, &sieve);
	return ret;
}

static int dcpaud_rule_channels(struct snd_pcm_hw_params *params,
				struct snd_pcm_hw_rule *rule)
{
	struct dcp_audio *dcpaud = rule->private;
	struct snd_interval *c = hw_param_interval(params,
				SNDRV_PCM_HW_PARAM_CHANNELS);
	struct dcp_sound_format_mask hits = {0, 0, 0};

	dcpaud_consult_elements(dcpaud, params, &hits);

	return dcpaud_interval_bitmask(c, hits.nchans);
}

static int dcpaud_refine_fmt_mask(struct snd_mask *m, u64 mask)
{
	struct snd_mask mask_mask = { };

	if (!mask)
		return -EINVAL;
	mask_mask.bits[0] = mask;
	mask_mask.bits[1] = mask >> 32;

	return snd_mask_refine(m, &mask_mask);
}

static int dcpaud_rule_format(struct snd_pcm_hw_params *params,
			       struct snd_pcm_hw_rule *rule)
{
	struct dcp_audio *dcpaud = rule->private;
	struct snd_mask *f = hw_param_mask(params,
				SNDRV_PCM_HW_PARAM_FORMAT);
	struct dcp_sound_format_mask hits;

	dcpaud_consult_elements(dcpaud, params, &hits);

	return dcpaud_refine_fmt_mask(f, hits.formats);
}

static int dcpaud_rule_rate(struct snd_pcm_hw_params *params,
			     struct snd_pcm_hw_rule *rule)
{
	struct dcp_audio *dcpaud = rule->private;
	struct snd_interval *r = hw_param_interval(params,
				SNDRV_PCM_HW_PARAM_RATE);
	struct dcp_sound_format_mask hits;

	dcpaud_consult_elements(dcpaud, params, &hits);

	return snd_interval_rate_bits(r, hits.rates);
}

static int dcpaud_init_dma(struct dcp_audio *dcpaud)
{
	struct dma_chan *chan;
	if (dcpaud->chan)
		goto silence;

	chan = of_dma_request_slave_channel(dcpaud->dev->of_node, "tx");
	/* squelch dma channel request errors, the driver will try again alter */
	if (!chan) {
		dev_warn(dcpaud->dev, "audio TX DMA channel request failed\n");
		return -ENXIO;
	} else if (chan == ERR_PTR(-EPROBE_DEFER)) {
		dev_info(dcpaud->dev, "audio TX DMA channel is not ready yet\n");
		return -ENXIO;
	} else if (IS_ERR(chan)) {
		dev_warn(dcpaud->dev, "audio TX DMA channel request failed: %ld\n", PTR_ERR(chan));
		return PTR_ERR(chan);
	}
	dcpaud->chan = chan;

silence:
#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T6030_AUDIO)
	/* Without it a stopped link is not held, see dcpaud_silence_start(). */
	if (dcpaud_native_link(dcpaud) && !dcpaud->silence)
		dcpaud->silence = dma_alloc_coherent(dcpaud->chan->device->dev,
						     DCPAUD_SILENCE_BYTES,
						     &dcpaud->silence_addr, GFP_KERNEL);
#endif
	return 0;
}

static void dcpaud_release_dma_locked(struct dcp_audio *dcpaud)
{
	struct dma_chan *chan;
#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T6030_AUDIO)
	void *silence = NULL;
	dma_addr_t silence_addr = 0;

	lockdep_assert_held(&dcpaud->link_lock);
	if (dcpaud->silence_running || dcpaud->idle_set ||
	    dcpaud->link_prepared || dcpaud->link_started ||
	    READ_ONCE(dcpaud->stream_dma))
		return;
#endif

	mutex_lock(&dcpaud->data_lock);
	chan = dcpaud->chan;
	if (!chan) {
		mutex_unlock(&dcpaud->data_lock);
		return;
	}
#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T6030_AUDIO)
	silence = dcpaud->silence;
	silence_addr = dcpaud->silence_addr;
	dcpaud->silence = NULL;
#endif
	dcpaud->chan = NULL;
	mutex_unlock(&dcpaud->data_lock);

#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T6030_AUDIO)
	if (silence)
		dma_free_coherent(chan->device->dev, DCPAUD_SILENCE_BYTES,
				  silence, silence_addr);
#endif
	dma_release_channel(chan);
}

static void dcpaud_release_dma(struct dcp_audio *dcpaud)
{
#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T6030_AUDIO)
	guard(mutex)(&dcpaud->link_lock);
#endif
	dcpaud_release_dma_locked(dcpaud);
}

static void dcpaud_free_void_buffer(struct snd_pcm_substream *substream)
{
	struct dcp_audio *dcpaud = substream->pcm->private_data;
	struct snd_pcm_runtime *runtime = substream->runtime;
	struct snd_dma_buffer *dmab = dcpaud->void_dmab;

	if (!dmab)
		return;

	dcpaud->void_dmab = NULL;
	if (runtime && runtime->dma_buffer_p == dmab)
		snd_pcm_set_runtime_buffer(substream, NULL);
	snd_dma_free_pages(dmab);
	kfree(dmab);
}

static int dcp_pcm_open(struct snd_pcm_substream *substream)
{
	struct dcp_audio *dcpaud = substream->pcm->private_data;
	struct device *dcp_dev = dcpaud_substream_dcp_dev(substream);
	struct snd_dmaengine_dai_dma_data dma_data = {
		.flags = SND_DMAENGINE_PCM_DAI_FLAG_PACK,
	};
	struct snd_pcm_hardware hw;
#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T6030_AUDIO)
	u64 gen;
#endif
	bool have_dma;
	int ret;

	mutex_lock(&dcpaud->data_lock);
	dcpaud->open_unplugged = !dcpaud->connected;
	dcpaud->open_cookie = dcpaud->connection_cookie;
	mutex_unlock(&dcpaud->data_lock);

	/*
	 * Buffer ownership is per open: an unplugged open uses the uncounted
	 * vmalloc void buffer instead of ALSA's pre-hw_params managed DMA
	 * allocation, even after an earlier plugged open armed managed buffers
	 * on this persistent substream.
	 */
	substream->managed_buffer_alloc = 0;

	have_dma = !dcpaud->open_unplugged;
	if (!have_dma) {
		hw = dcp_pcm_hw_unplugged;
		goto refine;
	}

	if (!dcp_dev)
		return -ENODEV;

	ret = dcp_audio_dma_get(dcp_dev);
	if (ret < 0)
		return ret;

	mutex_lock(&dcpaud->data_lock);
	ret = dcpaud_init_dma(dcpaud);
	mutex_unlock(&dcpaud->data_lock);
	if (ret < 0)
		goto err_put_dma;

#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T6030_AUDIO)
	gen = dcp_audiosrv_instance(dcp_dev);
#endif
	ret = dcpaud_read_remote_info_dev(dcpaud, dcp_dev);
#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T6030_AUDIO)
	/*
	 * The firmware announces the audio service again while the display
	 * link is set up again (a modeset, at boot), and refuses calls to the
	 * instance it is replacing meanwhile. Userspace probes the PCM once
	 * and drops an output whose open fails, so read from the successor.
	 * The sink is taken as the successor reports it. A refusal is -EINVAL
	 * (a non-zero retcode); a missing service, a timeout or no memory is
	 * not waited out.
	 */
	if (ret == -EINVAL && dcp_audiosrv_replaced(dcp_dev, gen)) {
		dev_dbg(dcpaud->dev, "sink info read failed on a replaced instance (%d), retrying\n",
			ret);
		mutex_lock(&dcpaud->data_lock);
		dcpaud->open_unplugged = !dcpaud->connected;
		dcpaud->open_cookie = dcpaud->connection_cookie;
		mutex_unlock(&dcpaud->data_lock);
		if (dcpaud->open_unplugged)
			goto fallback_unplugged;
		ret = dcpaud_read_remote_info_dev(dcpaud, dcp_dev);
	}
#endif
	if (ret == -ENODEV) {
		/*
		 * No instance answers: the service went and its unplug is on the
		 * way. Open as unplugged, as before the plug, and with a cookie
		 * no connection has, so that no stream op of this open takes the
		 * sink as connected.
		 */
		mutex_lock(&dcpaud->data_lock);
		dcpaud->open_unplugged = true;
		dcpaud->open_cookie = dcpaud->connection_cookie - 1;
		mutex_unlock(&dcpaud->data_lock);
		goto fallback_unplugged;
	}
	if (ret < 0)
		goto err_release_dma;

	snd_pcm_hw_rule_add(substream->runtime, 0, SNDRV_PCM_HW_PARAM_FORMAT,
			    dcpaud_rule_format, dcpaud,
			    SNDRV_PCM_HW_PARAM_CHANNELS, SNDRV_PCM_HW_PARAM_RATE, -1);
	snd_pcm_hw_rule_add(substream->runtime, 0, SNDRV_PCM_HW_PARAM_CHANNELS,
			    dcpaud_rule_channels, dcpaud,
			    SNDRV_PCM_HW_PARAM_FORMAT, SNDRV_PCM_HW_PARAM_RATE, -1);
	snd_pcm_hw_rule_add(substream->runtime, 0, SNDRV_PCM_HW_PARAM_RATE,
			    dcpaud_rule_rate, dcpaud,
			    SNDRV_PCM_HW_PARAM_FORMAT, SNDRV_PCM_HW_PARAM_CHANNELS, -1);

	hw = dcp_pcm_hw;
	goto refine;

fallback_unplugged:
	dcpaud_release_dma(dcpaud);
	dcp_audio_dma_put(dcp_dev);
	have_dma = false;
	hw = dcp_pcm_hw_unplugged;
refine:
	hw.info = SNDRV_PCM_INFO_MMAP | SNDRV_PCM_INFO_MMAP_VALID |
			  SNDRV_PCM_INFO_INTERLEAVED;
	hw.periods_min = 2;
	hw.periods_max = DCPAUD_PERIODS_MAX;
	hw.period_bytes_min = 256;
	hw.period_bytes_max = SIZE_MAX; // TODO dma_get_max_seg_size(dma_dev);
	hw.buffer_bytes_max = SIZE_MAX;
	hw.fifo_size = 16;
	if (have_dma) {
		ret = snd_dmaengine_pcm_refine_runtime_hwparams(substream, &dma_data,
								&hw, dcpaud->chan);
		if (ret)
			goto err_release_dma;
	}
	/*
	 * A system sleep ends the stream's link and DMA (dcpaud_sleep_quiesce()):
	 * a suspended stream is prepared again, it cannot resume where it was.
	 */
	hw.info &= ~SNDRV_PCM_INFO_RESUME;
	substream->runtime->hw = hw;

	if (!have_dma) {
		ret = snd_pcm_hw_constraint_integer(substream->runtime,
						    SNDRV_PCM_HW_PARAM_PERIODS);
		if (ret < 0)
			return ret;
		goto opened;
	}

	ret = snd_dmaengine_pcm_open(substream, dcpaud->chan);
	if (ret)
		goto err_release_dma;

	if (!dcpaud->open_unplugged) {
		if (!substream->dma_buffer.dev.type) {
			ret = snd_pcm_set_managed_buffer(substream, SNDRV_DMA_TYPE_DEV_IRAM,
							 dcpaud->chan->device->dev,
							 1024 * 1024, SIZE_MAX);
			if (ret) {
				snd_dmaengine_pcm_close(substream);
				goto err_release_dma;
			}
		} else {
			substream->managed_buffer_alloc = 1;
		}
	}
opened:
	mutex_lock(&dcpaud->runtime_lock);
	dcpaud->runtime_live = true;
	mutex_unlock(&dcpaud->runtime_lock);
	return 0;

err_release_dma:
	dcpaud_release_dma(dcpaud);
err_put_dma:
	dcp_audio_dma_put(dcp_dev);
	return ret;
}

static int dcp_pcm_close(struct snd_pcm_substream *substream)
{
	struct dcp_audio *dcpaud = substream->pcm->private_data;
	struct device *dcp_dev = dcpaud_substream_dcp_dev(substream);
	int ret;

	mutex_lock(&dcpaud->runtime_lock);
	dcpaud->runtime_live = false;
	mutex_unlock(&dcpaud->runtime_lock);

	dcpaud->selected_chmap.channels = 0;
	dcpaud->open_unplugged = false;
	WRITE_ONCE(dcpaud->kept, false);
	dcpaud_free_void_buffer(substream);

	if (!substream->runtime->private_data)
		return 0;

	ret = snd_dmaengine_pcm_close(substream);
	if (!dcpaud_native_link(dcpaud)) {
		dcpaud_release_dma(dcpaud);
		dcp_audio_dma_put(dcp_dev);
	}

	return ret;
}

static int dcpaud_connection_up(struct dcp_audio *dcpaud)
{
	bool ret;
	mutex_lock(&dcpaud->data_lock);
	ret = dcpaud->connected &&
	      dcpaud->open_cookie == dcpaud->connection_cookie;
	mutex_unlock(&dcpaud->data_lock);
	return ret;
}

/*
 * A stream suspended for a system sleep is kept when the display drops its
 * sink for the sleep (dcpaud_report_hotplug()), and goes on with the sink
 * connected after the wake: its next hw_params or prepare reads that sink's
 * elements and takes its connection. A prepare (userspace recovering the
 * suspended stream) selects the stream's element anew from its parameters.
 * Without a sink, or with one that does not take the stream's format, the
 * stream fails and userspace opens a new one.
 */
static int dcpaud_take_kept(struct dcp_audio *dcpaud, struct snd_pcm_runtime *runtime)
{
	struct snd_pcm_hw_params params = { };
	struct snd_interval *i;
	unsigned int cookie;
	int ret;

	if (!READ_ONCE(dcpaud->kept))
		return 0;
	scoped_guard(mutex, &dcpaud->data_lock) {
		if (!dcpaud->connected)
			return -ENXIO;
		cookie = dcpaud->connection_cookie;
	}
#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T6030_AUDIO)
	/* The display closed the stream's audio service with its sink. */
	if (dcpaud->native_link) {
		ret = dcp_audiosrv_open(dcpaud->dcp_dev);
		if (ret)
			return ret;
	}
#endif
	ret = dcpaud_read_remote_info(dcpaud);
	if (ret < 0)
		return ret;
	if (runtime) {
		snd_mask_set_format(hw_param_mask(&params, SNDRV_PCM_HW_PARAM_FORMAT),
				    runtime->format);
		i = hw_param_interval(&params, SNDRV_PCM_HW_PARAM_CHANNELS);
		i->min = i->max = runtime->channels;
		i = hw_param_interval(&params, SNDRV_PCM_HW_PARAM_RATE);
		i->min = i->max = runtime->rate;
		ret = dcpaud_select_cookie(dcpaud, &params);
		if (ret <= 0)
			return ret ? ret : -EINVAL;
	}
	scoped_guard(mutex, &dcpaud->data_lock)
		dcpaud->open_cookie = cookie;
	WRITE_ONCE(dcpaud->kept, false);
	dev_dbg(dcpaud->dev, "suspended stream goes on with the sink connected now\n");
	return 0;
}

static int dcpaud_alloc_void_buffer(struct snd_pcm_substream *substream,
				    size_t size)
{
	struct dcp_audio *dcpaud = substream->pcm->private_data;
	struct snd_dma_buffer *dmab;
	int ret;

	if (substream->runtime->dma_area &&
	    ((substream->runtime->dma_buffer_p &&
	      substream->runtime->dma_buffer_p->bytes >= size) ||
	     substream->runtime->dma_bytes >= size)) {
		substream->runtime->dma_bytes = size;
		return 0;
	}

	if (dcpaud->void_dmab)
		dcpaud_free_void_buffer(substream);
	else if (substream->managed_buffer_alloc)
		snd_pcm_lib_free_pages(substream);

	dmab = kzalloc_obj(*dmab);
	if (!dmab)
		return -ENOMEM;

	ret = snd_dma_alloc_pages(SNDRV_DMA_TYPE_VMALLOC, NULL, size, dmab);
	if (ret < 0) {
		kfree(dmab);
		return ret;
	}
	snd_pcm_set_runtime_buffer(substream, dmab);
	substream->runtime->dma_bytes = size;
	dcpaud->void_dmab = dmab;
	return 0;
}

static int dcp_pcm_hw_params(struct snd_pcm_substream *substream,
			     struct snd_pcm_hw_params *params)
{
	struct dcp_audio *dcpaud = substream->pcm->private_data;
	struct dma_slave_config slave_config;
	struct dma_chan *chan;
	int ret;

	ret = dcpaud_take_kept(dcpaud, NULL);
	if (ret)
		return ret;

	/* no sink: the stream runs without DMA, see dcpaud_void_start() */
	if (dcpaud->open_unplugged || !dcpaud_connection_up(dcpaud))
		return dcpaud_alloc_void_buffer(substream,
						params_buffer_bytes(params));

	chan = snd_dmaengine_pcm_get_chan(substream);

	ret = dcpaud_select_cookie(dcpaud, params);
	if (ret < 0)
		return ret;
	if (!ret)
		return -EINVAL;

	memset(&slave_config, 0, sizeof(slave_config));
	ret = snd_hwparams_to_dma_slave_config(substream, params, &slave_config);
	dev_info(dcpaud->dev, "snd_hwparams_to_dma_slave_config: %d\n", ret);
	if (ret < 0)
		return ret;

	slave_config.direction = DMA_MEM_TO_DEV;
	/*
	 * The data entry from the DMA controller to the DPA peripheral
	 * is 32-bit wide no matter the actual sample size.
	 */
	slave_config.dst_addr_width = DMA_SLAVE_BUSWIDTH_4_BYTES;

	ret = dmaengine_slave_config(chan, &slave_config);
	dev_info(dcpaud->dev, "dmaengine_slave_config: %d\n", ret);
	return ret;
}

static int dcp_pcm_hw_free(struct snd_pcm_substream *substream)
{
	struct dcp_audio *dcpaud = substream->pcm->private_data;

	dcpaud_free_void_buffer(substream);

	if (!dcpaud_connection_up(dcpaud))
		return 0;

	return dcp_audiosrv_unprepare(dcpaud->dcp_dev);
}

static int dcp_pcm_prepare(struct snd_pcm_substream *substream)
{
	struct dcp_audio *dcpaud = substream->pcm->private_data;
	int ret;

	ret = dcpaud_take_kept(dcpaud, substream->runtime);
	if (ret)
		return ret;

	/* alsa-lib prepares right after hw_params; see dcp_pcm_hw_unplugged */
	if (dcpaud->open_unplugged || !dcpaud_connection_up(dcpaud))
		return 0;

	return dcp_audiosrv_prepare(dcpaud->dcp_dev,
				    &dcpaud->selected_cookie);
}

static u64 dcpaud_void_period_ns(struct snd_pcm_runtime *runtime)
{
	return div_u64((u64)runtime->period_size * NSEC_PER_SEC, runtime->rate);
}

static void dcpaud_void_work(struct work_struct *work)
{
	struct dcp_audio *dcpaud = container_of(to_delayed_work(work),
						struct dcp_audio, void_work);
	struct snd_pcm_substream *substream = dcpaud->substream;
	ktime_t next;
	s64 delay;

	snd_pcm_period_elapsed(substream);

	snd_pcm_stream_lock_irq(substream);
	if (dcpaud->void_running) {
		/* the next period boundary, so that periods do not drift */
		next = ktime_add_ns(dcpaud->void_start,
				    ++dcpaud->void_periods *
				    dcpaud_void_period_ns(substream->runtime));
		delay = ktime_to_ns(ktime_sub(next, ktime_get()));
		schedule_delayed_work(&dcpaud->void_work,
				      delay > 0 ? nsecs_to_jiffies(delay) : 0);
	}
	snd_pcm_stream_unlock_irq(substream);
}

/*
 * Without a sink, DCP has no audio link to start. Failing START does not
 * stop userspace from trying: PipeWire retries it on every wakeup, and a
 * stream that never starts never makes it wait, so it retries at about
 * 130000 times a second for as long as something plays (a monitor
 * without audio, or none attached). Play into the void instead, as HDMI
 * PCMs elsewhere do: the stream runs on the clock, without DMA, and its
 * samples are dropped. A sink attached later gets the next stream opened.
 */
static int dcpaud_void_start(struct snd_pcm_substream *substream)
{
	struct dcp_audio *dcpaud = substream->pcm->private_data;
	u64 period_ns = dcpaud_void_period_ns(substream->runtime);

	dev_dbg(dcpaud->dev, "no sink, playing into the void\n");
	dcpaud->void_running = true;
	dcpaud->void_start = ktime_get();
	dcpaud->void_periods = 0;
	schedule_delayed_work(&dcpaud->void_work, nsecs_to_jiffies(period_ns));

	return 0;
}

static snd_pcm_uframes_t dcp_pcm_pointer(struct snd_pcm_substream *substream)
{
	struct dcp_audio *dcpaud = substream->pcm->private_data;
	struct snd_pcm_runtime *runtime = substream->runtime;
	u64 frames;

	if (!dcpaud->void_running) {
		if (!substream->runtime->private_data)
			return 0;
		return snd_dmaengine_pcm_pointer(substream);
	}

	frames = mul_u64_u32_div(ktime_to_ns(ktime_sub(ktime_get(),
						       dcpaud->void_start)),
				 runtime->rate, NSEC_PER_SEC);
	return do_div(frames, runtime->buffer_size);
}

static int dcp_pcm_trigger(struct snd_pcm_substream *substream, int cmd)
{
	struct dcp_audio *dcpaud = substream->pcm->private_data;
	int ret;

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
		if (dcpaud->open_unplugged || !dcpaud_connection_up(dcpaud))
			return dcpaud_void_start(substream);

		/* A START can follow a failed one before sync_stop ran */
		if (!dcpaud->pm_held) {
			WARN_ON(pm_runtime_get_sync(dcpaud->dev) < 0);
			dcpaud->pm_held = true;
		}
		ret = dcp_audiosrv_startlink(dcpaud->dcp_dev,
					     &dcpaud->selected_cookie, &dcpaud->start_gen);
		if (ret < 0)
			return ret;
		break;

	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_SUSPEND:
		if (dcpaud->void_running) {
			/* sync_stop waits for the work */
			dcpaud->void_running = false;
			return 0;
		}
		break;

	default:
		return -EINVAL;
	}

	/* A suspended stream's DMA ends, as on STOP: the SIO firmware stops in the sleep. */
	ret = snd_dmaengine_pcm_trigger(substream, cmd == SNDRV_PCM_TRIGGER_SUSPEND ?
					SNDRV_PCM_TRIGGER_STOP : cmd);
	if (ret < 0)
		return ret;

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
		break;

	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_SUSPEND:
		/* The runtime PM reference goes in sync_stop */
		ret = dcp_audiosrv_stoplink(dcpaud->dcp_dev);
		if (ret < 0)
			return ret;
		break;
	}

	return 0;
}

/*
 * ALSA calls this once a stream has stopped (STOP, SUSPEND, or the STOP that
 * undoes a failed START), outside the stream lock, before the next
 * hw_params, prepare or hw_free, at close, at system suspend and at
 * disconnect. The DMA terminate STOP started is asynchronous: putting the
 * runtime PM reference in STOP powered the DPA's domain (ps_dpa*) down while
 * SIO still ran DMA towards it, and SIO crashed ("Shim DMA unavailable", the
 * TERMINATE timing out after it), taking DP audio down on every output until
 * a reboot. Wait for the terminate first.
 */
static int dcp_pcm_sync_stop(struct snd_pcm_substream *substream)
{
	struct dcp_audio *dcpaud = substream->pcm->private_data;
	bool held;

	cancel_delayed_work_sync(&dcpaud->void_work);
	if (substream->runtime->private_data)
		snd_dmaengine_pcm_sync_stop(substream);

	snd_pcm_stream_lock_irq(substream);
	held = dcpaud->pm_held;
	dcpaud->pm_held = false;
	snd_pcm_stream_unlock_irq(substream);

	if (held) {
		pm_runtime_mark_last_busy(dcpaud->dev);
		__pm_runtime_put_autosuspend(dcpaud->dev);
	}

	return 0;
}

static const struct snd_pcm_ops dcp_playback_ops = {
	.open = dcp_pcm_open,
	.close = dcp_pcm_close,
	.hw_params = dcp_pcm_hw_params,
	.hw_free = dcp_pcm_hw_free,
	.prepare = dcp_pcm_prepare,
	.trigger = dcp_pcm_trigger,
	.sync_stop = dcp_pcm_sync_stop,
	.pointer = dcp_pcm_pointer,
};

#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T6030_AUDIO)
/*
 * DCP firmware 14.7, external role (the T6030 external processor, J514S
 * built-in HDMI): the link lifecycle of the native audio driver:
 *
 *   prepare:   the DMA channel configured, then the link prepared, once;
 *   START:     the cyclic DMA issued, then the link started;
 *   STOP:      the DMA terminated, or for a held link (below) left playing
 *              the cleared buffer;
 *   sync_stop: the DMA drained, then the link stopped and completed, or the
 *              held link's silence taking over from the DMA;
 *   hw_free:   a link prepared but never started, completed.
 *
 * Every link method carries its element's link data. A link of an earlier
 * connection went with its service: its state is dropped unsent. The audio
 * service itself is open while the PCM is, or while its link is held.
 */
/*
 * The sinks behind the J514S HDMI port (PS190 converter and TV) and its
 * Type-C ports mute the audio of a link that stops and starts again with an
 * unchanged format, until the DP link trains again: only a different channel
 * layout brings it back. So a stereo link, once started, is held between
 * streams, as macOS holds it: silence follows the stopped stream's DMA and
 * the link keeps running until the format changes or the display goes off
 * (dcpaud_release_link()).
 *
 * The link must not run dry either: a gap of 20 ms in its samples mutes the
 * sink the same way. The silence is the SIO channel's idle transfer, which
 * the channel issues whenever no stream's DMA does, in descriptor order:
 * a stream's DMA takes over from it and hands back to it without a gap.
 */
/*
 * A change of sample rate or sample size with an unchanged channel layout
 * replaces the link with a new one, which this sink mutes just as it does a
 * same-format restart. PipeWire changes the rate to follow its streams
 * (44.1 kHz music, 48 kHz video). macOS runs the link at one nominal rate
 * and format and converts the streams to it; so does this driver while it
 * holds links: the PCM offers one rate (48 kHz, else 44.1 or 32 kHz) and one
 * sample size (24 bits, else 16), both of one element that takes them in
 * stereo, and userspace resamples. Channel layouts stay free: a layout
 * change is heard.
 *
 * The pair covers every layout, not only the stereo that links are held in:
 * userspace commonly sets the sample format before the channel count, and a
 * pair applied only once a stream is stereo let it set a format that then
 * ruled stereo out (PipeWire built no HDMI sink).
 */
static int dcpaud_pin_rate_format(struct dcp_audio *dcpaud,
				  struct snd_pcm_runtime *runtime)
{
	static const unsigned int rates[] = { 48000, 44100, 32000 };
	/* The 24-bit element only: a 16-bit one would need a widening path (see open). */
	static const snd_pcm_format_t formats[] = {
		SNDRV_PCM_FORMAT_S24_LE,
	};
	struct dcp_sound_format_mask sieve = {
		.formats = SNDRV_PCM_FMTBIT_S24_LE,
		.rates = GENMASK(snd_pcm_known_rates.count - 1, 0),
		.nchans = BIT(2),
	};
	struct dcp_sound_format_mask hits = { 0, 0, 0 };
	struct dcp_parse_ctx elements = {
		.dcp = dcpaud_get_dcp(dcpaud),
		.blob = dcpaud->elements + 4,
		.len = DCPAUD_ELEMENTS_MAXSIZE - 4,
		.pos = 0,
		.v14_7_audio = dcpaud->native_link,
	};
	unsigned int rate = 0, rate_bit = 0, i, j;
	int ret;

	parse_sound_constraints(&elements, &sieve, &hits);
	for (i = 0; i < ARRAY_SIZE(rates) && !rate; i++)
		for (j = 0; j < snd_pcm_known_rates.count; j++)
			if (snd_pcm_known_rates.list[j] == rates[i] && (hits.rates & BIT(j))) {
				rate = rates[i];
				rate_bit = j;
			}
	if (!rate)
		return 0;	/* no stereo LPCM element: the sink decides */

	/* The sample size of an element that takes that rate in stereo */
	sieve.rates = BIT(rate_bit);
	elements.pos = 0;
	parse_sound_constraints(&elements, &sieve, &hits);
	for (i = 0; i < ARRAY_SIZE(formats); i++)
		if (hits.formats & pcm_format_to_bits(formats[i]))
			break;
	if (i == ARRAY_SIZE(formats))
		return 0;

	dev_dbg(dcpaud->dev, "held links run at %u Hz, format %d\n", rate,
		(__force int)formats[i]);
	ret = snd_pcm_hw_constraint_single(runtime, SNDRV_PCM_HW_PARAM_RATE, rate);
	if (ret < 0)
		return ret;
	ret = snd_pcm_hw_constraint_mask64(runtime, SNDRV_PCM_HW_PARAM_FORMAT,
					   pcm_format_to_bits(formats[i]));
	return ret < 0 ? ret : 0;
}

/*
 * Seen once, at boot: a link started about 0.2 s after the display came on
 * was not heard, and holding it kept it silent; the next connection's first
 * link, started later, was heard. While links are held, the first link of a
 * connection starts once the sink has been up this long, a margin rather
 * than a measured bound. One link per stream needs no wait: the next stream
 * starts a new link.
 */
#define DCPAUD_SINK_SETTLE_MS		1500

/*
 * Sets or removes the silence as the channel's idle transfer. Removed, it
 * stops the channel unless a stream's DMA runs, once its periods played.
 */
static int dcpaud_idle(struct dcp_audio *dcpaud, bool on)
{
	struct apple_sio_idle idle = {
		.addr = dcpaud->silence_addr,
		.len = on ? DCPAUD_SILENCE_BYTES : 0,
		.period_len = DCPAUD_SILENCE_PERIOD,
	};
	struct dma_slave_config config = {
		.direction = DMA_MEM_TO_DEV,
		.peripheral_config = &idle,
		.peripheral_size = sizeof(idle),
	};
	int ret;

	ret = dmaengine_slave_config(dcpaud->chan, &config);
	/* Not removed: the channel may still read the silence. */
	if (ret)
		return ret;
	dcpaud->idle_set = on;
	if (!on && dcpaud->idle_pm) {
		dcpaud->idle_pm = false;
		pm_runtime_mark_last_busy(dcpaud->dev);
		pm_runtime_put_autosuspend(dcpaud->dev);
	}
	return 0;
}

/*
 * The held link's silence carries the PM reference of the stream. It is set
 * before the stream's DMA ends, which it then follows without a gap.
 */
static int dcpaud_silence_start(struct dcp_audio *dcpaud)
{
	int ret;

	lockdep_assert_held(&dcpaud->link_lock);
	if (!dcpaud->silence)
		return -ENOMEM;
	if (!dcpaud->idle_set) {
		ret = dcpaud_idle(dcpaud, true);
		if (ret)
			return ret;
	}
	dcpaud->silence_running = true;
	dev_dbg(dcpaud->dev, "link held, playing silence\n");
	return 0;
}

/* The link ends: so does its silence, which a stream may have taken over from. */
static void dcpaud_silence_stop(struct dcp_audio *dcpaud)
{
	lockdep_assert_held(&dcpaud->link_lock);
	if (dcpaud->idle_set)
		dcpaud_idle(dcpaud, false);
	if (!dcpaud->silence_running)
		return;
	dcpaud->silence_running = false;
	/* A channel that may still read the silence keeps the device up. */
	if (dcpaud->idle_set && !dcpaud->idle_pm) {
		dcpaud->idle_pm = true;
		return;
	}
	pm_runtime_mark_last_busy(dcpaud->dev);
	pm_runtime_put_autosuspend(dcpaud->dev);
	dev_dbg(dcpaud->dev, "held link's silence stopped\n");
}

static void dcpaud_link_teardown_dev(struct dcp_audio *dcpaud,
				     struct device *dcp_dev);

/*
 * A held link went with its audio service (sink change, unplug): its silence
 * stops and its state is dropped unsent, so that a new service's stream
 * prepares and starts its own link.
 */
static void dcpaud_drop_stale_dev(struct dcp_audio *dcpaud,
				  struct device *dcp_dev)
{
	lockdep_assert_held(&dcpaud->link_lock);
	if ((dcpaud->silence_running || dcpaud->link_prepared || dcpaud->link_started) &&
	    (!dcp_dev || !dev_get_drvdata(dcp_dev) || !dcp_audiosrv_link_live(dcp_dev))) {
		dev_dbg(dcpaud->dev, "held link went with its service\n");
		dcpaud_link_teardown_dev(dcpaud, dcp_dev);
	}
}

static void dcpaud_drop_stale(struct dcp_audio *dcpaud)
{
	dcpaud_drop_stale_dev(dcpaud, dcpaud->dcp_dev);
}

static void dcpaud_stale_work(struct work_struct *work)
{
	struct dcp_audio *dcpaud = container_of(work, struct dcp_audio, stale_work);

	guard(mutex)(&dcpaud->link_lock);
	if (!dcpaud->dma_cleared)
		dcpaud_drop_stale(dcpaud);
}

static int dcp_pcm_native_open(struct snd_pcm_substream *substream)
{
	struct dcp_audio *dcpaud = substream->pcm->private_data;
	struct device *dcp_dev = dcpaud_substream_dcp_dev(substream);
	bool open_ok = false, had_dma = false;
	bool live;
	int ret;

	scoped_guard(mutex, &dcpaud->data_lock)
		live = dcpaud->connected;
	if (live) {
		ret = dcp_audiosrv_open(dcp_dev);
		if (ret)
			return ret;
	}

	ret = dcp_pcm_open(substream);
	/*
	 * The DPA takes one 32-bit entry per channel sample whatever the
	 * link's sample size: packed S16_LE (one word per stereo frame) plays
	 * as silence, so native links take 32-bit containers only.
	 */
	if (!ret) {
		open_ok = true;
		had_dma = !!substream->runtime->private_data;
		ret = snd_pcm_hw_constraint_mask64(substream->runtime, SNDRV_PCM_HW_PARAM_FORMAT,
						   SNDRV_PCM_FMTBIT_S20_LE | SNDRV_PCM_FMTBIT_S24_LE |
						   SNDRV_PCM_FMTBIT_S32_LE);
		if (ret > 0)
			ret = 0;
	}
	if (!ret && live && !dcpaud->open_unplugged) {
		ret = dcpaud_pin_rate_format(dcpaud, substream->runtime);
		if (!ret)
			ret = snd_pcm_hw_constraint_minmax(substream->runtime,
							   SNDRV_PCM_HW_PARAM_PERIOD_TIME, 0,
							   DCPAUD_HELD_PERIOD_MAX_US);
		/* Positive: the constraint narrowed the period time. */
		if (ret > 0)
			ret = 0;
	}
	if (ret) {
		bool held = false;

		if (open_ok)
			dcp_pcm_close(substream);
		if (open_ok || live) {
			/* A held link keeps its service and DMA open. */
			scoped_guard(mutex, &dcpaud->link_lock) {
				held = dcpaud->silence_running;
				if (open_ok && had_dma && !held)
					dcpaud_release_dma_locked(dcpaud);
			}
		}
		if (live && !held && dcp_dev && dev_get_drvdata(dcp_dev))
			dcp_audiosrv_close(dcp_dev);
		if (open_ok && had_dma)
			dcp_audio_dma_put(dcp_dev);
	}

	return ret;
}

static int dcp_pcm_native_close(struct snd_pcm_substream *substream)
{
	struct dcp_audio *dcpaud = substream->pcm->private_data;
	struct device *dcp_dev = dcpaud_substream_dcp_dev(substream);
	bool had_dma = !!substream->runtime->private_data;
	int ret = dcp_pcm_close(substream);
	bool held;

	/*
	 * A held link keeps its service open. Closing the PCM terminated the
	 * channel's transfer, which leaves the idle one, the silence, running.
	 */
	scoped_guard(mutex, &dcpaud->link_lock) {
		dcpaud_drop_stale_dev(dcpaud, dcp_dev);
		held = dcpaud->silence_running;
		if (!held)
			dcpaud_release_dma_locked(dcpaud);
	}
	if (!held && dcp_dev && dev_get_drvdata(dcp_dev))
		dcp_audiosrv_close(dcp_dev);
	if (had_dma)
		dcp_audio_dma_put(dcp_dev);

	return ret;
}

/*
 * A PCM disconnect does not end its firmware service. Complete the link on
 * that instance while it is published; a removed instance took it along.
 * The service can disappear after the check, so -ENODEV during teardown is normal.
 */
static void dcpaud_link_teardown_dev(struct dcp_audio *dcpaud,
				     struct device *dcp_dev)
{
	bool live;
	int ret;

	lockdep_assert_held(&dcpaud->link_lock);
	/* A held link's silence ends with it. */
	dcpaud_silence_stop(dcpaud);
	live = (dcpaud->link_prepared || dcpaud->link_started) &&
	       dcp_dev && dev_get_drvdata(dcp_dev) &&
	       dcp_audiosrv_link_live(dcp_dev);
	if (dcpaud->link_started && live) {
		/* Firmware 27, as macOS: the link's state as the stream stops. */
		ret = dcp_audiosrv_link(dcp_dev, DCP_AUDIO_LINK_QUERY,
					&dcpaud->link_cookie);
		if (ret && ret != -ENODEV)
			dev_err(dcpaud->dev, "audio link query failed: %d\n", ret);
		/* As macOS: the stopping notification, then STOP, same link data. */
		ret = dcp_audiosrv_link(dcp_dev, DCP_AUDIO_LINK_WILL_STOP,
					&dcpaud->link_cookie);
		if (ret && ret != -ENODEV)
			dev_err(dcpaud->dev, "audio link will-stop failed: %d\n", ret);
		ret = dcp_audiosrv_link(dcp_dev, DCP_AUDIO_LINK_STOP,
					&dcpaud->link_cookie);
		if (ret && ret != -ENODEV)
			dev_err(dcpaud->dev, "audio link stop failed: %d\n", ret);
	}
	dcpaud->link_started = false;
	if (dcpaud->link_prepared && live) {
		ret = dcp_audiosrv_link(dcp_dev, DCP_AUDIO_LINK_COMPLETE,
					&dcpaud->link_cookie);
		if (ret && ret != -ENODEV)
			dev_err(dcpaud->dev, "audio link complete failed: %d\n", ret);
	}
	dcpaud->link_prepared = false;
}

static void dcpaud_link_teardown(struct dcp_audio *dcpaud)
{
	dcpaud_link_teardown_dev(dcpaud, dcpaud->dcp_dev);
}

/*
 * New parameters select a new element: the link of the old one ends first.
 * A held link stays until a stream of another element starts (it may be
 * userspace probing), and its channel stays configured.
 */
static int dcp_pcm_native_hw_params(struct snd_pcm_substream *substream,
				    struct snd_pcm_hw_params *params)
{
	struct dcp_audio *dcpaud = substream->pcm->private_data;
	bool up;
	int ret;

	ret = dcpaud_take_kept(dcpaud, NULL);
	if (ret)
		return ret;
	up = !dcpaud->open_unplugged && dcpaud_connection_up(dcpaud);
	scoped_guard(mutex, &dcpaud->link_lock) {
		dcpaud_drop_stale(dcpaud);
		if (up && dcpaud->silence_running) {
			ret = dcpaud_select_cookie(dcpaud, params);
			return ret < 0 ? ret : ret ? 0 : -EINVAL;
		}
		dcpaud_link_teardown(dcpaud);
	}

	return dcp_pcm_hw_params(substream, params);
}

static int dcp_pcm_native_hw_free(struct snd_pcm_substream *substream)
{
	struct dcp_audio *dcpaud = substream->pcm->private_data;
	struct device *dcp_dev = dcpaud_substream_dcp_dev(substream);

	dcpaud_free_void_buffer(substream);

	guard(mutex)(&dcpaud->link_lock);
	if (!dcpaud->silence_running)
		dcpaud_link_teardown_dev(dcpaud, dcp_dev);

	return 0;
}

/* The SIO channel is configured again before every link prepare. */
static int dcpaud_link_prepare(struct dcp_audio *dcpaud, struct snd_pcm_substream *substream)
{
	struct dma_slave_config slave_config = {
		.direction = DMA_MEM_TO_DEV,
		/* One 32-bit DPA entry per sample word, as in hw_params. */
		.dst_addr_width = DMA_SLAVE_BUSWIDTH_4_BYTES,
	};
	int ret;

	lockdep_assert_held(&dcpaud->link_lock);
	ret = dmaengine_slave_config(snd_dmaengine_pcm_get_chan(substream), &slave_config);
	if (ret)
		return ret;
	ret = dcp_audiosrv_link(dcpaud->dcp_dev, DCP_AUDIO_LINK_PREPARE,
				&dcpaud->selected_cookie);
	if (ret)
		return ret;
	dcpaud->link_prepared = true;
	dcpaud->link_cookie = dcpaud->selected_cookie;
	return 0;
}

static int dcp_pcm_native_prepare(struct snd_pcm_substream *substream)
{
	struct dcp_audio *dcpaud = substream->pcm->private_data;
	int ret;

	if (dcpaud->open_unplugged)
		return 0;

	ret = dcpaud_take_kept(dcpaud, substream->runtime);
	if (ret)
		return ret;

	if (!dcpaud_connection_up(dcpaud))
		return -ENXIO;

	guard(mutex)(&dcpaud->link_lock);
	dcpaud_drop_stale(dcpaud);
	if (dcpaud->link_prepared)
		return 0;
	return dcpaud_link_prepare(dcpaud, substream);
}

static int dcp_pcm_native_start(struct snd_pcm_substream *substream, int cmd)
{
	struct dcp_audio *dcpaud = substream->pcm->private_data;
	s64 up_ms;
	bool held;
	int ret;

	if (!dcpaud_connection_up(dcpaud))
		return -ENXIO;

	/* The first link of the connection waits for the sink to settle. */
	scoped_guard(mutex, &dcpaud->data_lock)
		up_ms = ktime_ms_delta(ktime_get(), dcpaud->connected_at);
	if (!READ_ONCE(dcpaud->link_started) && up_ms >= 0 &&
	    up_ms < DCPAUD_SINK_SETTLE_MS) {
		dev_dbg(dcpaud->dev, "sink up %lld ms, link waits\n", up_ms);
		msleep(DCPAUD_SINK_SETTLE_MS - up_ms);
	}

	guard(mutex)(&dcpaud->link_lock);
	dcpaud_drop_stale(dcpaud);
	/*
	 * The stream's DMA follows the held link's silence, which stays the
	 * channel's idle transfer, and takes over the PM reference.
	 */
	held = dcpaud->silence_running;
	if (held) {
		dcpaud->silence_running = false;
		pm_runtime_mark_last_busy(dcpaud->dev);
		pm_runtime_put_autosuspend(dcpaud->dev);
	}

	/*
	 * A held link of another element ends, its silence with it, and the
	 * stream's is prepared; so is a stream's whose prepare found a link that
	 * has gone since.
	 */
	if (!dcpaud->link_prepared ||
	    memcmp(&dcpaud->link_cookie, &dcpaud->selected_cookie, sizeof(dcpaud->link_cookie))) {
		if (dcpaud->link_prepared)
			dcpaud_link_teardown(dcpaud);
		ret = dcpaud_link_prepare(dcpaud, substream);
		if (ret)
			return ret;
		dev_dbg(dcpaud->dev, "link prepared at START\n");
	} else if (held) {
		dev_dbg(dcpaud->dev, "stream follows the held link's silence\n");
	}

	/* The first period descriptor is issued before the link starts. */
	ret = snd_dmaengine_pcm_trigger(substream, cmd);
	if (ret)
		return ret;
	WRITE_ONCE(dcpaud->stream_dma, true);

	if (!dcpaud->link_prepared)
		return -EBADFD;
	if (!dcpaud->link_started) {
		ret = dcp_audiosrv_link(dcpaud->dcp_dev, DCP_AUDIO_LINK_START,
					&dcpaud->link_cookie);
		if (ret)
			return ret;
		/* As macOS: START, then the started notification with the same link data. */
		ret = dcp_audiosrv_link(dcpaud->dcp_dev, DCP_AUDIO_LINK_DID_START,
					&dcpaud->link_cookie);
		if (ret) {
			dev_err(dcpaud->dev, "audio link did-start failed: %d\n", ret);
			dcp_audiosrv_link(dcpaud->dcp_dev, DCP_AUDIO_LINK_STOP,
					  &dcpaud->link_cookie);
			return ret;
		}
		dcpaud->link_started = true;
	}
	/* Firmware 27, as macOS: the link's state as the stream starts. */
	ret = dcp_audiosrv_link(dcpaud->dcp_dev, DCP_AUDIO_LINK_QUERY, &dcpaud->link_cookie);
	if (ret)
		dev_err(dcpaud->dev, "audio link query failed: %d\n", ret);
	return 0;
}

static int dcp_pcm_native_trigger(struct snd_pcm_substream *substream, int cmd)
{
	struct dcp_audio *dcpaud = substream->pcm->private_data;
	int ret;

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
		/*
		 * Balanced by STOP, which the PCM core also sends after a
		 * failed start; sync_stop then drains the DMA and completes
		 * the link.
		 */
		WARN_ON(pm_runtime_get_sync(dcpaud->dev) < 0);
		return dcp_pcm_native_start(substream, cmd);

	case SNDRV_PCM_TRIGGER_STOP:
		/*
		 * The DMA plays the cleared buffer on, with the stream's PM
		 * reference, until sync_stop hands over to the held link's
		 * silence: the link must not run dry meanwhile.
		 */
		if (READ_ONCE(dcpaud->stream_dma) && substream->runtime->channels == 2 &&
		    substream->runtime->dma_area) {
			memset(substream->runtime->dma_area, 0, substream->runtime->dma_bytes);
			WRITE_ONCE(dcpaud->dma_cleared, true);
			return 0;
		}
		fallthrough;
	case SNDRV_PCM_TRIGGER_SUSPEND:
		/*
		 * A START that issued no DMA leaves a held link's silence alone.
		 * SUSPEND ends the DMA as STOP does (a paused channel stays busy
		 * for the sleep); sync_stop then drains it and ends the link.
		 */
		ret = READ_ONCE(dcpaud->stream_dma) ?
		      snd_dmaengine_pcm_trigger(substream, SNDRV_PCM_TRIGGER_STOP) : 0;
		pm_runtime_mark_last_busy(dcpaud->dev);
		__pm_runtime_put_autosuspend(dcpaud->dev);
		return ret;

	default:
		return -EINVAL;
	}
}

static int dcp_pcm_native_sync_stop(struct snd_pcm_substream *substream)
{
	struct dcp_audio *dcpaud = substream->pcm->private_data;
	int ret = 0;

	WRITE_ONCE(dcpaud->stream_dma, false);
	if (READ_ONCE(dcpaud->dma_cleared)) {
		scoped_guard(mutex, &dcpaud->link_lock) {
			WRITE_ONCE(dcpaud->dma_cleared, false);
			/*
			 * The silence set first, the channel hands over to it
			 * in descriptor order when the stream's DMA ends;
			 * synchronize returns once the stream's issued periods
			 * have played. Bounded under the lock the display's
			 * unplug takes.
			 */
			if (dcpaud->silence_running || !dcpaud->link_started ||
			    !dcp_audiosrv_link_live(dcpaud->dcp_dev) ||
			    dcpaud_silence_start(dcpaud)) {
				dmaengine_terminate_async(dcpaud->chan);
				ret = apple_sio_synchronize_bounded(dcpaud->chan);
				dcpaud_link_teardown(dcpaud);
				pm_runtime_mark_last_busy(dcpaud->dev);
				pm_runtime_put_autosuspend(dcpaud->dev);
			} else {
				dmaengine_terminate_async(dcpaud->chan);
				ret = apple_sio_synchronize_bounded(dcpaud->chan);
			}
		}
		/*
		 * The buffer may be freed next: a stream's DMA the firmware has
		 * not stopped yet is waited for here, without the link lock.
		 */
		if (ret)
			dmaengine_synchronize(dcpaud->chan);
		return 0;
	}

	/* SIO TERMINATE acknowledged and the issued periods reported back. */
	if (substream->runtime->private_data)
		ret = snd_dmaengine_pcm_sync_stop(substream);

	guard(mutex)(&dcpaud->link_lock);
	dcpaud_link_teardown(dcpaud);

	return ret;
}

/*
 * The default element of a held link: stereo at the rate and sample size
 * dcpaud_pin_rate_format() gives a stream, so that the first stream follows
 * the link instead of replacing it. 0 if the sink has none.
 */
static int dcpaud_select_default_cookie(struct dcp_audio *dcpaud)
{
	static const unsigned int rates[] = { 48000, 44100, 32000 };
	struct dcp_sound_format_mask sieve = {
		.formats = SNDRV_PCM_FMTBIT_S24_LE,
		.rates = GENMASK(snd_pcm_known_rates.count - 1, 0),
		.nchans = BIT(2),
	};
	struct dcp_sound_format_mask hits = { 0, 0, 0 };
	struct dcp_parse_ctx elements = {
		.dcp = dcpaud_get_dcp(dcpaud),
		.blob = dcpaud->elements + 4,
		.len = DCPAUD_ELEMENTS_MAXSIZE - 4,
		.pos = 0,
		.v14_7_audio = dcpaud->native_link,
	};
	unsigned int i, j;

	parse_sound_constraints(&elements, &sieve, &hits);
	for (i = 0; i < ARRAY_SIZE(rates); i++)
		for (j = 0; j < snd_pcm_known_rates.count; j++)
			if (snd_pcm_known_rates.list[j] == rates[i] && (hits.rates & BIT(j))) {
				int ret;

				sieve.rates = BIT(j);
				elements.pos = 0;
				ret = parse_sound_mode(&elements, &sieve, &dcpaud->selected_chmap,
						       &dcpaud->selected_cookie);
				if (ret > 0)
					dcpaud_link_format(dcpaud, &sieve);
				return ret;
			}
	return 0;
}

/*
 * Holds a link of the selected element with silence, as one a stream left:
 * PREPARE, the silence as the channel's idle transfer, START and the
 * started notification. The link then carries the PM reference.
 */
static int dcpaud_hold_link_locked(struct dcp_audio *dcpaud)
{
	struct dma_slave_config slave_config = {
		.direction = DMA_MEM_TO_DEV,
		.dst_addr_width = DMA_SLAVE_BUSWIDTH_4_BYTES,
	};
	int ret;

	lockdep_assert_held(&dcpaud->link_lock);
	if (!dcpaud->chan || !dcpaud->silence)
		return -ENODEV;
	/*
	 * The SIO channel feeds the DisplayPort audio block, in this device's
	 * power domain: no link without it powered. Runtime PM enabled at bind
	 * and off now is a system sleep in progress, where the device cannot be
	 * resumed; the display holds the link again at its next mode set.
	 */
	ret = pm_runtime_get_sync(dcpaud->dev);
	if (ret < 0 && (pm_runtime_enabled(dcpaud->dev) || dcpaud->rpm_enabled)) {
		pm_runtime_put_noidle(dcpaud->dev);
		return ret == -EACCES ? -EAGAIN : -EIO;
	}
	ret = dmaengine_slave_config(dcpaud->chan, &slave_config);
	if (!ret)
		ret = dcp_audiosrv_link(dcpaud->dcp_dev, DCP_AUDIO_LINK_PREPARE,
					&dcpaud->selected_cookie);
	if (ret)
		goto put;
	dcpaud->link_prepared = true;
	dcpaud->link_cookie = dcpaud->selected_cookie;
	/* The silence first, as a stream's first period: the link must not start dry. */
	ret = dcpaud_silence_start(dcpaud);
	if (ret) {
		dcpaud_link_teardown(dcpaud);
		goto put;
	}
	ret = dcp_audiosrv_link(dcpaud->dcp_dev, DCP_AUDIO_LINK_START, &dcpaud->link_cookie);
	if (!ret) {
		ret = dcp_audiosrv_link(dcpaud->dcp_dev, DCP_AUDIO_LINK_DID_START,
					&dcpaud->link_cookie);
		if (ret)
			dcp_audiosrv_link(dcpaud->dcp_dev, DCP_AUDIO_LINK_STOP,
					  &dcpaud->link_cookie);
	}
	if (ret) {
		/* The silence carries the PM reference: teardown drops it. */
		dcpaud_link_teardown(dcpaud);
		return ret;
	}
	dcpaud->link_started = true;
	return 0;
put:
	pm_runtime_mark_last_busy(dcpaud->dev);
	pm_runtime_put_autosuspend(dcpaud->dev);
	return ret;
}

/* A link is held, or a stream runs or is about to start its own. */
static bool dcpaud_link_busy_locked(struct dcp_audio *dcpaud)
{
	lockdep_assert_held(&dcpaud->link_lock);
	return dcpaud->link_prepared || dcpaud->link_started || dcpaud->silence_running ||
	       READ_ONCE(dcpaud->stream_dma);
}

/*
 * As macOS: the connection gets its default link before the display's mode
 * is set, held with silence until a stream takes it over, so the link runs
 * through the mode set. A link first started after the mode set left a
 * monitor recovering a clock ~1500 ppm fast (one repeated sample every ~680
 * frames); one running through it did not. Called by the display just
 * before it sets the mode, once the sink's elements are known; a link
 * already held or a running stream stay as they are.
 */
void dcpaud_before_modeset(struct platform_device *pdev)
{
	struct dcp_audio *dcpaud = platform_get_drvdata(pdev);
	unsigned int cookie;
	bool held;
	int ret;

	if (!dcpaud || !dcpaud->native_link || !dcpaud->card)
		return;
	scoped_guard(mutex, &dcpaud->data_lock) {
		if (!dcpaud->connected)
			return;
		cookie = dcpaud->connection_cookie;
	}
	scoped_guard(mutex, &dcpaud->link_lock) {
		dcpaud_drop_stale(dcpaud);
		if (dcpaud_link_busy_locked(dcpaud))
			return;
	}

	ret = dcp_audiosrv_open(dcpaud->dcp_dev);
	if (ret)
		goto out;
	/* The sink's elements, as a PCM open reads them. */
	scoped_guard(mutex, &dcpaud->substream->pcm->open_mutex)
		ret = dcpaud_read_remote_info(dcpaud);
	held = false;
	if (!ret) {
		guard(mutex)(&dcpaud->substream->pcm->open_mutex);
		guard(mutex)(&dcpaud->link_lock);
		if (dcpaud_link_busy_locked(dcpaud)) {
			ret = -EBUSY;
		} else {
			scoped_guard(mutex, &dcpaud->data_lock) {
				ret = dcpaud_init_dma(dcpaud);
				if (!ret)
					ret = dcpaud->connected &&
					      dcpaud->connection_cookie == cookie ?
						dcpaud_select_default_cookie(dcpaud) : -ENODEV;
			}
			if (ret > 0)
				ret = dcpaud_hold_link_locked(dcpaud);
			else if (!ret)
				ret = -ENOENT;
			held = !ret;
			if (!held && !dcpaud->substream->ref_count)
				dcpaud_release_dma_locked(dcpaud);
		}
	}
	/* A held link keeps its service open, as one a stream left. */
	if (!held) {
		scoped_guard(mutex, &dcpaud->substream->pcm->open_mutex) {
			if (!dcpaud->substream->ref_count)
				dcpaud_release_dma(dcpaud);
		}
		dcp_audiosrv_close(dcpaud->dcp_dev);
	}
out:
	if (ret && ret != -EBUSY)
		dev_dbg(dcpaud->dev, "no link held before the mode set: %d\n", ret);
	else if (!ret)
		dev_dbg(dcpaud->dev, "link held before the mode set\n");
}

/*
 * The card was disconnected (its stream stopped) while the audio service
 * stays: the display was powered off or the sink released, and the service
 * is about to be closed. Its link is completed first, the DMA drained
 * before: the firmware keeps a link prepared by a client that closes without
 * completing it, and refuses every later link prepare of that service
 * (0xe00002ea), so every later open failed.
 */
void dcpaud_release_link(struct platform_device *pdev, const u64 *gen)
{
	struct dcp_audio *dcpaud;

	KUNIT_STATIC_STUB_REDIRECT(dcpaud_release_link, pdev, gen);
	dcpaud = platform_get_drvdata(pdev);
	if (!dcpaud->native_link)
		return;
	guard(mutex)(&dcpaud->link_lock);
	if (!dcpaud->link_prepared && !dcpaud->link_started)
		return;
	/* Only that instance's link: a later instance's PCM keeps its own. */
	if (gen && (!dcpaud->dcp_dev || !dev_get_drvdata(dcpaud->dcp_dev) ||
		    !dcp_audiosrv_link_on(dcpaud->dcp_dev, *gen)))
		return;
	dcpaud_silence_stop(dcpaud);
	/* A stopped stream still playing its cleared buffer: sync_stop finishes it. */
	if (dcpaud->chan && READ_ONCE(dcpaud->dma_cleared))
		dmaengine_terminate_async(dcpaud->chan);
	/*
	 * Bounded: this runs under the link lock, from the display's unplug and
	 * the sleep, and frees no buffer. A DMA the firmware did not stop stays
	 * with the channel, and the stream's sync_stop waits for it.
	 */
	if (dcpaud->chan)
		apple_sio_synchronize_bounded(dcpaud->chan);
	dcpaud_link_teardown(dcpaud);
}

static const struct snd_pcm_ops dcp_native_playback_ops = {
	.open = dcp_pcm_native_open,
	.close = dcp_pcm_native_close,
	.hw_params = dcp_pcm_native_hw_params,
	.hw_free = dcp_pcm_native_hw_free,
	.prepare = dcp_pcm_native_prepare,
	.trigger = dcp_pcm_native_trigger,
	.sync_stop = dcp_pcm_native_sync_stop,
	.pointer = dcp_pcm_pointer,
};
#endif

// Transitional workaround: for the chmap control TLV, advertise options
// copied from hdmi-codec.c
#include "hdmi-codec-chmap.h"

static int dcpaud_chmap_ctl_get(struct snd_kcontrol *kcontrol,
				struct snd_ctl_elem_value *ucontrol)
{
	struct snd_pcm_chmap *info = snd_kcontrol_chip(kcontrol);
	struct dcp_audio *dcpaud = info->private_data;
	unsigned int i;

	for (i = 0; i < info->max_channels; i++)
		ucontrol->value.integer.value[i] = \
				(i < dcpaud->selected_chmap.channels) ?
				dcpaud->selected_chmap.map[i] : SNDRV_CHMAP_UNKNOWN;

	return 0;
}


static int dcpaud_create_chmap_ctl(struct dcp_audio *dcpaud)
{
	struct snd_pcm *pcm = dcpaud->substream->pcm;
	struct snd_pcm_chmap *chmap_info;
	int ret;

	ret = snd_pcm_add_chmap_ctls(pcm, SNDRV_PCM_STREAM_PLAYBACK, NULL,
				     dcp_pcm_hw.channels_max, 0, &chmap_info);
	if (ret < 0)
		return ret;

	chmap_info->kctl->get = dcpaud_chmap_ctl_get;
	chmap_info->chmap = hdmi_codec_8ch_chmaps;
	chmap_info->private_data = dcpaud;

	return 0;
}

static int dcpaud_create_pcm(struct dcp_audio *dcpaud)
{
	struct snd_card *card = dcpaud->card;
	struct snd_pcm *pcm;
	int ret;

#define NUM_PLAYBACK 1
#define NUM_CAPTURE 0

	ret = snd_pcm_new(card, card->shortname, 0, NUM_PLAYBACK, NUM_CAPTURE, &pcm);
	if (ret)
		return ret;

#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T6030_AUDIO)
	if (dcpaud_native_link(dcpaud))
		snd_pcm_set_ops(pcm, SNDRV_PCM_STREAM_PLAYBACK, &dcp_native_playback_ops);
	else
#endif
	snd_pcm_set_ops(pcm, SNDRV_PCM_STREAM_PLAYBACK, &dcp_playback_ops);
	dcpaud->substream = pcm->streams[SNDRV_PCM_STREAM_PLAYBACK].substream;
	pcm->nonatomic = true;
	pcm->private_data = dcpaud;
	strscpy(pcm->name, card->shortname, sizeof(pcm->name));

	return 0;
}

/*
 * The sink's ELD, so that userspace names the output after the display, as
 * macOS does, and sees its formats. drm builds it from the EDID. An EDID
 * without a CTA-861 audio block (the firmware may provide one rebuilt from
 * its display metadata, which has none) gets the basic audio CTA-861 makes
 * every sink with audio take: two-channel LPCM at 32, 44.1 and 48 kHz. A
 * sink is connected here only once the firmware reports it takes audio.
 */
static void dcpaud_finish_eld(u8 *eld)
{
	u8 *sad;

	if (!eld[DRM_ELD_VER]) {
		memset(eld, 0, DCPAUD_ELD_SIZE);
		eld[DRM_ELD_VER] = DRM_ELD_VER_CEA861D;
	}
	if (!drm_eld_sad_count(eld)) {
		sad = eld + DRM_ELD_CEA_SAD(drm_eld_mnl(eld), 0);
		sad[0] = (HDMI_AUDIO_CODING_TYPE_PCM << 3) | (2 - 1);
		sad[1] = BIT(0) | BIT(1) | BIT(2);	/* 32, 44.1, 48 kHz */
		sad[2] = BIT(0) | BIT(1) | BIT(2);	/* 16, 20, 24 bits */
		eld[DRM_ELD_SAD_COUNT_CONN_TYPE] |= 1 << DRM_ELD_SAD_COUNT_SHIFT;
		if (!(eld[DRM_ELD_SPEAKER] & DRM_ELD_SPEAKER_MASK))
			eld[DRM_ELD_SPEAKER] = DRM_ELD_SPEAKER_FLR;
	}
	eld[DRM_ELD_BASELINE_ELD_LEN] =
		DIV_ROUND_UP(drm_eld_calc_baseline_block_size(eld), 4);
}

static struct device *dcpaud_dcp_dev_get(struct dcp_audio *dcpaud)
{
	guard(mutex)(&dcpaud->data_lock);
	return get_device(dcpaud->dcp_dev);
}

static void dcpaud_build_eld(struct dcp_audio *dcpaud, u8 *eld)
{
	struct device *dcp_dev __free(put_device) = dcpaud_dcp_dev_get(dcpaud);

	if (!dcp_dev) {
		memset(eld, 0, DCPAUD_ELD_SIZE);
		return;
	}
	if (dcp_audio_sink_eld(dcp_dev, eld, DCPAUD_ELD_SIZE))
		memset(eld, 0, DCPAUD_ELD_SIZE);
	dcpaud_finish_eld(eld);
}

/*
 * The card, while dcpaud_comp_unbind() has not taken it. The reference keeps it
 * with its controls, jack and PCM should it be freed meanwhile; ALSA ignores
 * what is reported to a disconnected card. Called with data_lock held.
 */
static struct snd_card *dcpaud_card_get(struct dcp_audio *dcpaud)
{
	lockdep_assert_held(&dcpaud->data_lock);
	if (dcpaud->card)
		get_device(&dcpaud->card->card_dev);
	return dcpaud->card;
}

/* expects to be called with data_lock locked and unlocks it */
static void dcpaud_report_hotplug(struct dcp_audio *dcpaud, bool connected,
				  const u8 *eld)
{
	struct snd_card *card __free(snd_card_unref) = dcpaud_card_get(dcpaud);
	struct snd_pcm_substream *substream = dcpaud->substream;

	if (!card) {
		mutex_unlock(&dcpaud->data_lock);
		return;
	}
	/*
	 * A sink the firmware reports before its EDID is read (a display
	 * plugged in, or brought up on another processor) is connected again
	 * once the mode is set: its ELD then has the monitor name.
	 */
	if (dcpaud->connected == connected) {
		bool changed = connected && eld && memcmp(dcpaud->eld, eld, DCPAUD_ELD_SIZE);

		if (changed)
			memcpy(dcpaud->eld, eld, DCPAUD_ELD_SIZE);
		mutex_unlock(&dcpaud->data_lock);
		if (changed)
			snd_ctl_notify(card, SNDRV_CTL_EVENT_MASK_VALUE, &dcpaud->eld_ctl->id);
		return;
	}

	dcpaud->connected = connected;
	if (connected) {
		dcpaud->connection_cookie++;
		dcpaud->connected_at = ktime_get();
	}
	if (connected && eld)
		memcpy(dcpaud->eld, eld, DCPAUD_ELD_SIZE);
	else
		memset(dcpaud->eld, 0, DCPAUD_ELD_SIZE);
	mutex_unlock(&dcpaud->data_lock);

	/* The name first: the jack makes the output available. */
	snd_ctl_notify(card, SNDRV_CTL_EVENT_MASK_VALUE, &dcpaud->eld_ctl->id);
	snd_jack_report(dcpaud->jack, connected ? SND_JACK_AVOUT : 0);

	if (!connected) {
		guard(mutex)(&dcpaud->runtime_lock);
		if (!dcpaud->runtime_live)
			return;

		snd_pcm_stream_lock(substream);
		/*
		 * A stream without a sink plays on, see dcpaud_void_start(). One
		 * suspended for a system sleep is kept: the display drops its sink
		 * for the sleep, and the stream goes on with the sink connected
		 * after the wake, see dcpaud_take_kept().
		 */
		if (substream->runtime->state == SNDRV_PCM_STATE_SUSPENDED &&
		    !dcpaud->open_unplugged)
			WRITE_ONCE(dcpaud->kept, true);
		else if (!dcpaud->void_running)
			snd_pcm_stop(substream, SNDRV_PCM_STATE_DISCONNECTED);
		snd_pcm_stream_unlock(substream);
	}
}

static int dcpaud_eld_info(struct snd_kcontrol *kcontrol,
			   struct snd_ctl_elem_info *uinfo)
{
	uinfo->type = SNDRV_CTL_ELEM_TYPE_BYTES;
	uinfo->count = DCPAUD_ELD_SIZE;
	return 0;
}

static int dcpaud_eld_get(struct snd_kcontrol *kcontrol,
			  struct snd_ctl_elem_value *ucontrol)
{
	struct dcp_audio *dcpaud = snd_kcontrol_chip(kcontrol);

	guard(mutex)(&dcpaud->data_lock);
	memcpy(ucontrol->value.bytes.data, dcpaud->eld, DCPAUD_ELD_SIZE);
	return 0;
}

/* The ELD control of HDMI codecs, which PipeWire and PulseAudio read. */
static int dcpaud_create_eld_ctl(struct dcp_audio *dcpaud)
{
	struct snd_kcontrol_new tmpl = {
		.access = SNDRV_CTL_ELEM_ACCESS_READ | SNDRV_CTL_ELEM_ACCESS_VOLATILE,
		.iface = SNDRV_CTL_ELEM_IFACE_PCM,
		.name = "ELD",
		.device = dcpaud->substream->pcm->device,
		.info = dcpaud_eld_info,
		.get = dcpaud_eld_get,
	};

	dcpaud->eld_ctl = snd_ctl_new1(&tmpl, dcpaud);
	if (!dcpaud->eld_ctl)
		return -ENOMEM;
	return snd_ctl_add(dcpaud->card, dcpaud->eld_ctl);
}

static int dcpaud_create_jack(struct dcp_audio *dcpaud)
{
	struct snd_card *card = dcpaud->card;

	return snd_jack_new(card, "HDMI/DP", SND_JACK_AVOUT,
			    &dcpaud->jack, true, false);
}

/*
 * Names the card after the output its processor drives, as the device tree
 * describes it, so that each display's card is told apart: "Apple HDMI"
 * (card id HDMI), "Apple USB-C DisplayPort" (USBC), "Apple DisplayPort".
 * ALSA makes a repeated id unique.
 */
static void dcpaud_port_names(struct dcp_audio *dcpaud, struct device_node *dcp_node)
{
	dcpaud->port_name = "DisplayPort";
	dcpaud->port_id = "DisplayPort";
	if (of_property_match_string(dcp_node, "apple,connector-type", "HDMI-A") >= 0) {
		dcpaud->port_name = "HDMI";
		dcpaud->port_id = "HDMI";
	} else if (of_property_match_string(dcp_node, "apple,connector-type", "USB-C") >= 0) {
		dcpaud->port_name = "USB-C DisplayPort";
		dcpaud->port_id = "USBC";
	}
}

static void dcpaud_set_card_names(struct dcp_audio *dcpaud)
{
	struct snd_card *card = dcpaud->card;

	strscpy(card->driver, "apple_dcp", sizeof(card->driver));
	snprintf(card->shortname, sizeof(card->shortname), "Apple %s", dcpaud->port_name);
	snprintf(card->longname, sizeof(card->longname), "Apple %s audio", dcpaud->port_name);
}

#ifdef CONFIG_SND_DEBUG
static void dcpaud_expose_debugfs_blob(struct dcp_audio *dcpaud, const char *name, void *base, size_t size)
{
	struct debugfs_blob_wrapper *wrapper;
	wrapper = devm_kzalloc(dcpaud->dev, sizeof(*wrapper), GFP_KERNEL);
	if (!wrapper)
		return;
	wrapper->data = base;
	wrapper->size = size;
	debugfs_create_blob(name, 0600, dcpaud->card->debugfs_root, wrapper);
}
#else
static void dcpaud_expose_debugfs_blob(struct dcp_audio *dcpaud, const char *name, void *base, size_t size) {}
#endif

extern bool hdmi_audio;

/*
 * The DCPs probe before the built-in audio (speakers, headphone jack,
 * microphones), and a display card in the first free slot would move
 * those. Display cards take the slots from DCPAUD_FIRST_SLOT up, so the
 * built-in cards keep their numbers whether or not display audio is on.
 * A negative index is a mask of acceptable slots, see snd_card_new().
 */
#define DCPAUD_FIRST_SLOT	8
#define DCPAUD_CARD_SLOTS	(SNDRV_CARDS > DCPAUD_FIRST_SLOT ? \
				 (int)~(BIT(DCPAUD_FIRST_SLOT) - 1) : SNDRV_DEFAULT_IDX1)

static int dcpaud_init_snd_card(struct dcp_audio *dcpaud)
{
	struct dcpaud_card *cpriv;
	int ret;

	if (!hdmi_audio)
		return -ENODEV;

	ret = snd_card_new(dcpaud->dev, DCPAUD_CARD_SLOTS, dcpaud->port_id,
			   THIS_MODULE, sizeof(*cpriv), &dcpaud->card);
	if (ret)
		return ret;

	cpriv = dcpaud->card->private_data;
	dcpaud_get(dcpaud);
	cpriv->dcpaud = dcpaud;
	cpriv->dcp_dev = get_device(dcpaud->dcp_dev);
	cpriv->dma_dev = get_device(dcpaud->dma_dev);
	dcpaud->card->private_free = dcpaud_card_free;

	dcpaud_set_card_names(dcpaud);

	ret = dcpaud_create_pcm(dcpaud);
	if (ret)
		goto err_free_card;

	ret = dcpaud_create_chmap_ctl(dcpaud);
	if (ret)
		goto err_free_card;

	ret = dcpaud_create_eld_ctl(dcpaud);
	if (ret)
		goto err_free_card;

	ret = dcpaud_create_jack(dcpaud);
	if (ret)
		goto err_free_card;

	ret = snd_card_register(dcpaud->card);
	if (ret)
		goto err_free_card;

	return 0;
err_free_card:
	dev_warn(dcpaud->dev, "Failed to initialize sound card: %d\n", ret);
	snd_card_free(dcpaud->card);
	dcpaud->card = NULL;
	return ret;
}

#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T6030_AUDIO)
/*
 * The firmware publishes a successor of the audio service while the display
 * link is set up again, also with the sink connected throughout (after a
 * wake, the monitor's HPD pulse). The successor comes up plugged, so the card
 * sees no unplug; the link a running stream started on went with the old
 * instance, its DMA stops and the stream would wait forever. It ends as an
 * xrun instead, and userspace prepares it again on the successor.
 */
static void dcpaud_replaced_work(struct work_struct *work)
{
	struct dcp_audio *dcpaud = container_of(work, struct dcp_audio, replaced_work);
	struct snd_pcm_substream *substream = dcpaud->substream;

	if (!substream || !dcpaud->dcp_dev)
		return;

	guard(mutex)(&dcpaud->runtime_lock);
	if (!dcpaud->runtime_live)
		return;

	/*
	 * Under the stream lock (a mutex: the PCM is nonatomic), as START
	 * takes the instance under it: no START completes in between.
	 */
	snd_pcm_stream_lock_irq(substream);
	if (snd_pcm_running(substream) && !dcpaud->void_running &&
	    dcpaud->start_gen != dcp_audiosrv_instance(dcpaud->dcp_dev)) {
		dev_dbg(dcpaud->dev, "stream's link went with its service\n");
		snd_pcm_stop(substream, SNDRV_PCM_STATE_XRUN);
	}
	snd_pcm_stream_unlock_irq(substream);
}
#endif

void dcpaud_connect(struct platform_device *pdev, bool connected)
{
	struct dcp_audio *dcpaud = platform_get_drvdata(pdev);
	u8 eld[DCPAUD_ELD_SIZE];

	if (connected)
		dcpaud_build_eld(dcpaud, eld);
	else
		memset(eld, 0, sizeof(eld));

	mutex_lock(&dcpaud->data_lock);

	dcpaud_report_hotplug(dcpaud, connected, eld);
#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T6030_AUDIO)
	/* A connect follows each newly opened instance; see dcpaud_replaced_work() */
	if (connected && !dcpaud->native_link && dcpaud->card)
		schedule_work(&dcpaud->replaced_work);
#endif
}

/*
 * The connected sink's ELD, built again from the connector's EDID. The ELD is
 * built as the audio service connects, which on a Type-C processor can come
 * before its route is up and the display's EDID is read (at boot, and as the
 * service is published again after a sleep): the card would keep the basic
 * fallback without the monitor's name. A card that is not connected stays so.
 * Returns whether the stored ELD changed.
 */
static bool dcpaud_eld_update(struct dcp_audio *dcpaud, const u8 *eld)
{
	bool changed;

	mutex_lock(&dcpaud->data_lock);
	changed = dcpaud->connected && memcmp(dcpaud->eld, eld, DCPAUD_ELD_SIZE);
	if (changed)
		memcpy(dcpaud->eld, eld, DCPAUD_ELD_SIZE);
	mutex_unlock(&dcpaud->data_lock);
	return changed;
}

/*
 * Only an ELD built from an EDID replaces the stored one unless the display
 * side reports a confirmed sink loss (-ENOLINK), in which case the stored ELD
 * is reset to the basic fallback without the previous monitor's name. On an
 * ordinary EDID retry or empty EDID read (0 with DRM_ELD_VER == 0), the card
 * keeps what it has rather than dropping the monitor's name.
 */
static bool dcpaud_refresh_eld_from_edid(struct dcp_audio *dcpaud)
{
	struct device *dcp_dev __free(put_device) = dcpaud_dcp_dev_get(dcpaud);
	u8 eld[DCPAUD_ELD_SIZE];
	int ret;

	if (!dcp_dev)
		return false;
	ret = dcp_audio_sink_eld(dcp_dev, eld, DCPAUD_ELD_SIZE);
	if (ret == -ENOLINK) {
		memset(eld, 0, sizeof(eld));
		dcpaud_finish_eld(eld);
		return dcpaud_eld_update(dcpaud, eld);
	}
	if (ret || !eld[DRM_ELD_VER])
		return false;
	dcpaud_finish_eld(eld);
	return dcpaud_eld_update(dcpaud, eld);
}

#if IS_ENABLED(CONFIG_DRM_APPLE_DISPLAY_KUNIT_TEST)
bool dcpaud_kunit_refresh_eld(struct device *dcp_dev, u8 *stored_eld,
			      bool connected)
{
	struct dcp_audio *dcpaud;
	bool changed;

	dcpaud = kzalloc_obj(*dcpaud);
	if (!dcpaud)
		return false;
	dcpaud->dcp_dev = dcp_dev;
	dcpaud->connected = connected;
	mutex_init(&dcpaud->data_lock);
	memcpy(dcpaud->eld, stored_eld, DCPAUD_ELD_SIZE);
	changed = dcpaud_refresh_eld_from_edid(dcpaud);
	memcpy(stored_eld, dcpaud->eld, DCPAUD_ELD_SIZE);
	mutex_destroy(&dcpaud->data_lock);
	kfree(dcpaud);
	return changed;
}
#endif

void dcpaud_refresh_eld(struct platform_device *pdev)
{
	struct dcp_audio *dcpaud = platform_get_drvdata(pdev);
	struct snd_card *card __free(snd_card_unref) = NULL;

	if (!dcpaud)
		return;
	scoped_guard(mutex, &dcpaud->data_lock) {
		if (dcpaud->dcp_dev)
			card = dcpaud_card_get(dcpaud);
	}
	if (card && dcpaud_refresh_eld_from_edid(dcpaud))
		snd_ctl_notify(card, SNDRV_CTL_EVENT_MASK_VALUE, &dcpaud->eld_ctl->id);
}

void dcpaud_disconnect(struct platform_device *pdev)
{
	struct dcp_audio *dcpaud;

	KUNIT_STATIC_STUB_REDIRECT(dcpaud_disconnect, pdev);
	dcpaud = platform_get_drvdata(pdev);
	mutex_lock(&dcpaud->data_lock);

	dcpaud_report_hotplug(dcpaud, false, NULL);
#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T6030_AUDIO)
	/*
	 * The service may go without a release, and a held link with it. Not
	 * once dcpaud_comp_unbind() took the card: it cancels this and ends the
	 * link itself.
	 */
	scoped_guard(mutex, &dcpaud->data_lock) {
		if (dcpaud->native_link && dcpaud->card)
			schedule_work(&dcpaud->stale_work);
	}
#endif
}

static void dcpaud_rpm_disable(void *data)
{
	struct dcp_audio *dcpaud = data;

	dcpaud->rpm_enabled = false;
	pm_runtime_disable(dcpaud->dev);
}

static int dcpaud_enable_rpm(struct dcp_audio *dcpaud)
{
	KUNIT_STATIC_STUB_REDIRECT(dcpaud_enable_rpm, dcpaud);
	pm_runtime_enable(dcpaud->dev);
	dcpaud->rpm_enabled = true;
	return devm_add_action_or_reset(dcpaud->dev, dcpaud_rpm_disable, dcpaud);
}

static void dcpaud_put_devices(struct dcp_audio *dcpaud)
{
	struct device *dma_dev, *dcp_dev;

	if (dcpaud->dma_link) {
		device_link_del(dcpaud->dma_link);
		dcpaud->dma_link = NULL;
	}
	scoped_guard(mutex, &dcpaud->data_lock) {
		dma_dev = dcpaud->dma_dev;
		dcpaud->dma_dev = NULL;
		dcp_dev = dcpaud->dcp_dev;
		WRITE_ONCE(dcpaud->dcp_dev, NULL);
	}
	put_device(dma_dev);
	put_device(dcp_dev);
}

static int dcpaud_lookup_devices(struct device *dev, struct dcp_audio *dcpaud,
				 struct platform_device **dcp_pdev_out,
				 struct platform_device **dma_pdev_out)
{
	struct device_node *endpoint, *dcp_node = NULL;
	struct platform_device *dcp_pdev, *dma_pdev;
	struct of_phandle_args dma_spec;
	int index;

	KUNIT_STATIC_STUB_REDIRECT(dcpaud_lookup_devices, dev, dcpaud,
				   dcp_pdev_out, dma_pdev_out);

	/* find linked DCP instance */
	endpoint = of_graph_get_endpoint_by_regs(dev->of_node, 0, 0);
	if (endpoint) {
		dcp_node = of_graph_get_remote_port_parent(endpoint);
		of_node_put(endpoint);
	}
	if (!dcp_node || !of_device_is_available(dcp_node)) {
		of_node_put(dcp_node);
		dev_info(dev, "No audio support\n");
		return -ENODEV;
	}
	dcpaud_port_names(dcpaud, dcp_node);

	index = of_property_match_string(dev->of_node, "dma-names", "tx");
	if (index < 0) {
		dev_err(dev, "No dma-names property\n");
		of_node_put(dcp_node);
		return index;
	}

	if (of_parse_phandle_with_args(dev->of_node, "dmas", "#dma-cells", index,
				       &dma_spec) || !dma_spec.np) {
		dev_err(dev, "Failed to parse dmas property\n");
		of_node_put(dcp_node);
		return -ENODEV;
	}

	dcp_pdev = of_find_device_by_node(dcp_node);
	of_node_put(dcp_node);
	if (!dcp_pdev) {
		of_node_put(dma_spec.np);
		dev_info(dev, "No DP/HDMI audio device, dcp not ready\n");
		return -EPROBE_DEFER;
	}

	dma_pdev = of_find_device_by_node(dma_spec.np);
	of_node_put(dma_spec.np);
	if (!dma_pdev) {
		put_device(&dcp_pdev->dev);
		dev_info(dev, "No DMA device\n");
		return -EPROBE_DEFER;
	}

	*dcp_pdev_out = dcp_pdev;
	*dma_pdev_out = dma_pdev;
	return 0;
}

static int dcpaud_bind(struct device *dev)
{
	struct dcp_audio *dcpaud = dev_get_drvdata(dev);
	struct platform_device *dcp_pdev, *dma_pdev;
	int ret;

	pm_runtime_get_noresume(dev);
	if (!dcpaud->rpm_enabled) {
		pm_runtime_set_active(dev);
		ret = dcpaud_enable_rpm(dcpaud);
		if (ret) {
			pm_runtime_put_noidle(dev);
			return dev_err_probe(dev, ret,
					     "Failed to enable runtime PM: %d\n",
					     ret);
		}
	}

	ret = dcpaud_lookup_devices(dev, dcpaud, &dcp_pdev, &dma_pdev);
	if (ret)
		goto rpm_put;

	scoped_guard(mutex, &dcpaud->data_lock) {
		dcpaud->dcp_dev = &dcp_pdev->dev;
		dcpaud->dma_dev = &dma_pdev->dev;
	}

#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T6030_AUDIO)
	/* Native external roles share the link lifecycle. */
	dcpaud->native_link = dcp_audiosrv_native_link(dcpaud->dcp_dev);
#endif

	dcpaud->dma_link = device_link_add(dev, dcpaud->dma_dev,
					   DL_FLAG_PM_RUNTIME |
					   DL_FLAG_RPM_ACTIVE |
					   DL_FLAG_STATELESS);

	/*
	 * Component-bound audio ignores errors so audio issues do not fail
	 * display bring-up; standalone audio propagates them (including
	 * -EPROBE_DEFER when the display ADMAC has not probed yet).
	 */
	ret = dcpaud_init_snd_card(dcpaud);

	if (!ret) {
#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T6030_AUDIO)
		/* Connects may queue it from now on, with a card to act on. */
		enable_work(&dcpaud->replaced_work);
		dcpaud->replaced_enabled = true;
#endif
		dcpaud_expose_debugfs_blob(dcpaud, "selected_cookie", &dcpaud->selected_cookie,
					sizeof(dcpaud->selected_cookie));
		dcpaud_expose_debugfs_blob(dcpaud, "elements", dcpaud->elements,
					DCPAUD_ELEMENTS_MAXSIZE);
		dcpaud_expose_debugfs_blob(dcpaud, "product_attrs", dcpaud->productattrs,
					DCPAUD_PRODUCTATTRS_MAXSIZE);
	} else {
		dcpaud_put_devices(dcpaud);
	}

rpm_put:
	pm_runtime_put(dev);

	return dcpaud->standalone ? ret : 0;
}

static int dcpaud_comp_bind(struct device *dev, struct device *main, void *data)
{
	return dcpaud_bind(dev);
}

static void dcpaud_unbind(struct device *dev)
{
	struct dcp_audio *dcpaud = dev_get_drvdata(dev);
	struct snd_card *card;

#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T6030_AUDIO)
	/*
	 * The DCP unbinds after its audio and may still connect: a connect
	 * from now on queues nothing, and a queued or running work ends
	 * before the card goes.
	 */
	if (dcpaud->replaced_enabled) {
		disable_work_sync(&dcpaud->replaced_work);
		dcpaud->replaced_enabled = false;
	}
#endif

	/*
	 * The DCP unbinds after its audio device: what it still reports must
	 * not reach the card. The sink goes with it, so that a card made again
	 * gets its jack and ELD from the next report.
	 */
	scoped_guard(mutex, &dcpaud->data_lock) {
		card = dcpaud->card;
		dcpaud->card = NULL;
		dcpaud->connected = false;
		memset(dcpaud->eld, 0, DCPAUD_ELD_SIZE);
	}
	if (card)
		snd_card_disconnect(card);
	cancel_delayed_work_sync(&dcpaud->void_work);
	/* snd_card_free_when_closed() checks for NULL */
	snd_card_free_when_closed(card);

#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T6030_AUDIO)
	if (dcpaud->native_link) {
		bool held;

		cancel_work_sync(&dcpaud->stale_work);
		/* A held link ends with the card; an open PCM's close finds it gone. */
		scoped_guard(mutex, &dcpaud->link_lock) {
			held = dcpaud->silence_running;
			if (held)
				dcpaud_link_teardown(dcpaud);
			else if (dcpaud->idle_set)
				dcpaud_idle(dcpaud, false);
			if (dcpaud->silence && dcpaud->idle_set)
				dev_err(dcpaud->dev, "silence kept: its DMA channel did not stop\n");
			else if (dcpaud->silence)
				dma_free_coherent(dcpaud->chan->device->dev, DCPAUD_SILENCE_BYTES,
						  dcpaud->silence, dcpaud->silence_addr);
			dcpaud->silence = NULL;
		}
		if (held && dcpaud->dcp_dev)
			dcp_audiosrv_close(dcpaud->dcp_dev);
	}
#endif

	dcpaud_put_devices(dcpaud);
}

static void dcpaud_quiesce_standalone(struct dcp_audio *dcpaud,
				      struct platform_device *pdev,
				      bool wait_close)
{
	struct snd_card *card;

	if (dcpaud->dcp_dev)
		av_detach_audio_dev(dcpaud->dcp_dev, pdev);
#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T6030_AUDIO)
	if (dcpaud->replaced_enabled) {
		disable_work_sync(&dcpaud->replaced_work);
		dcpaud->replaced_enabled = false;
	}
#endif
	scoped_guard(mutex, &dcpaud->data_lock) {
		card = dcpaud->card;
		if (wait_close) {
			dcpaud->card = NULL;
			dcpaud->connected = false;
			memset(dcpaud->eld, 0, DCPAUD_ELD_SIZE);
		}
	}
	if (card)
		snd_card_disconnect(card);
	cancel_delayed_work_sync(&dcpaud->void_work);
	if (card && wait_close)
		snd_card_free(card);
#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T6030_AUDIO)
	if (dcpaud->native_link) {
		bool held;

		cancel_work_sync(&dcpaud->stale_work);
		scoped_guard(mutex, &dcpaud->link_lock) {
			held = dcpaud->silence_running;
			if (held)
				dcpaud_link_teardown(dcpaud);
			else if (dcpaud->idle_set)
				dcpaud_idle(dcpaud, false);
			if (dcpaud->silence && dcpaud->idle_set)
				dev_err(dcpaud->dev, "silence kept: its DMA channel did not stop\n");
			else if (dcpaud->silence)
				dma_free_coherent(dcpaud->chan->device->dev, DCPAUD_SILENCE_BYTES,
						  dcpaud->silence, dcpaud->silence_addr);
			dcpaud->silence = NULL;
		}
		if (held && dcpaud->dcp_dev)
			dcp_audiosrv_close(dcpaud->dcp_dev);
	}
#endif
}

static void dcpaud_comp_unbind(struct device *dev, struct device *main,
			       void *data)
{
	dcpaud_unbind(dev);
}

static const struct component_ops dcpaud_comp_ops = {
	.bind	= dcpaud_comp_bind,
	.unbind	= dcpaud_comp_unbind,
};

static struct dcp_audio *dcpaud_alloc(struct device *dev)
{
	struct dcp_audio *dcpaud;
	int ret;

	dcpaud = kzalloc_obj(*dcpaud);
	if (!dcpaud)
		return ERR_PTR(-ENOMEM);

	kref_init(&dcpaud->refcount);
	ret = devm_add_action_or_reset(dev, dcpaud_put_action, dcpaud);
	if (ret)
		return ERR_PTR(ret);

	dcpaud->elements = kvzalloc(DCPAUD_ELEMENTS_MAXSIZE, GFP_KERNEL);
	if (!dcpaud->elements)
		return ERR_PTR(-ENOMEM);

	dcpaud->productattrs = kzalloc(DCPAUD_PRODUCTATTRS_MAXSIZE, GFP_KERNEL);
	if (!dcpaud->productattrs)
		return ERR_PTR(-ENOMEM);

	dcpaud->dev = dev;
	mutex_init(&dcpaud->data_lock);
	mutex_init(&dcpaud->runtime_lock);
#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T6030_AUDIO)
	mutex_init(&dcpaud->link_lock);
	INIT_WORK(&dcpaud->stale_work, dcpaud_stale_work);
	INIT_WORK(&dcpaud->replaced_work, dcpaud_replaced_work);
	/* Enabled once the card is bound, see dcpaud_comp_bind() */
	disable_work(&dcpaud->replaced_work);
#endif
	INIT_DELAYED_WORK(&dcpaud->void_work, dcpaud_void_work);
	return dcpaud;
}

static int dcpaud_probe(struct platform_device *pdev)
{
	struct device_node *endpoint, *dcp_node = NULL;
	struct dcp_audio *dcpaud;
	int ret;

	dcpaud = dcpaud_alloc(&pdev->dev);
	if (IS_ERR(dcpaud))
		return PTR_ERR(dcpaud);

	platform_set_drvdata(pdev, dcpaud);

	endpoint = of_graph_get_endpoint_by_regs(pdev->dev.of_node, 0, 0);
	if (endpoint) {
		dcp_node = of_graph_get_remote_port_parent(endpoint);
		of_node_put(endpoint);
	}
	if (dcp_node && of_device_is_compatible(dcp_node, "apple,t8152-dcp-iboot")) {
		struct platform_device *dcp_pdev;
		struct device_link *link;

		if (!hdmi_audio) {
			of_node_put(dcp_node);
			return -ENODEV;
		}
		dcp_pdev = of_find_device_by_node(dcp_node);
		of_node_put(dcp_node);
		if (!dcp_pdev)
			return -EPROBE_DEFER;
		/*
		 * Wait until the iBoot DCP is bound before upgrading the
		 * OF-graph fw_devlink cycle link; calling device_link_add()
		 * while the supplier is unbound clears DL_FLAG_SYNC_STATE_ONLY
		 * and triggers a WARN_ON in __device_links_no_driver() when
		 * probe defers. Once bound, an iBoot DCP without a live AV
		 * audio service will not gain one later, so exit cleanly.
		 */
		if (!device_is_bound(&dcp_pdev->dev)) {
			put_device(&dcp_pdev->dev);
			return -EPROBE_DEFER;
		}
		if (!av_audiosrv_ready(&dcp_pdev->dev)) {
			put_device(&dcp_pdev->dev);
			return -ENODEV;
		}
		link = device_link_add(&pdev->dev, &dcp_pdev->dev,
				       DL_FLAG_AUTOREMOVE_CONSUMER |
				       DL_FLAG_PM_RUNTIME);
		if (!link) {
			put_device(&dcp_pdev->dev);
			return -EPROBE_DEFER;
		}
		if (!av_audiosrv_ready(&dcp_pdev->dev)) {
			put_device(&dcp_pdev->dev);
			return -ENODEV;
		}
		dcpaud->standalone = true;
		device_enable_async_suspend(&pdev->dev);
		ret = dcpaud_bind(&pdev->dev);
		if (ret) {
			dcpaud->standalone = false;
			put_device(&dcp_pdev->dev);
			return ret;
		}
		av_attach_audio_dev(&dcp_pdev->dev, pdev);
		put_device(&dcp_pdev->dev);
		return 0;
	}
	of_node_put(dcp_node);

	device_enable_async_suspend(&pdev->dev);
	return component_add(&pdev->dev, &dcpaud_comp_ops);
}

static void dcpaud_remove(struct platform_device *pdev)
{
	struct dcp_audio *dcpaud = platform_get_drvdata(pdev);

	if (dcpaud->standalone) {
		dcpaud_quiesce_standalone(dcpaud, pdev, true);
		if (dcpaud->chan) {
#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T6030_AUDIO)
			if (!dcpaud->idle_set)
				dma_release_channel(dcpaud->chan);
#else
			dma_release_channel(dcpaud->chan);
#endif
			dcpaud->chan = NULL;
		}
		dcpaud_put_devices(dcpaud);
		dcpaud->standalone = false;
		return;
	}
	component_del(&pdev->dev, &dcpaud_comp_ops);
}

static void dcpaud_shutdown(struct platform_device *pdev)
{
	struct dcp_audio *dcpaud = platform_get_drvdata(pdev);

	if (dcpaud->standalone) {
		dcpaud_quiesce_standalone(dcpaud, pdev, false);
		return;
	}
	component_del(&pdev->dev, &dcpaud_comp_ops);
}

static __maybe_unused int dcpaud_suspend(struct device *dev)
{
	/*
	 * Using snd_power_change_state() does not work since the sound card
	 * is what resumes runtime PM.
	 */

	return 0;
}

static __maybe_unused int dcpaud_resume(struct device *dev)
{
	return 0;
}

/*
 * A system sleep suspends an open stream the ALSA way: the PCM core triggers
 * SUSPEND, which ends the stream's DMA, then sync_stop, which drains it and
 * ends the link (stopped and completed on a native link). A link held with
 * silence is then released as when the display goes off. The SIO channel is
 * idle before the SIO firmware stops for the sleep, which a busy channel
 * refuses (sio_suspend_late()). This runs at the sleep's prepare, before
 * any device suspends: the display drops its sink in its own suspend, and
 * finds the stream suspended, which it keeps (dcpaud_take_kept()). The PCM
 * does not claim SNDRV_PCM_INFO_RESUME, so userspace prepares the stream
 * again after the wake.
 */
static void dcpaud_sleep_quiesce(struct dcp_audio *dcpaud)
{
	if (!dcpaud->substream)
		return;
	snd_pcm_suspend_all(dcpaud->substream->pcm);
#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T6030_AUDIO)
	if (dcpaud->native_link)
		dcpaud_release_link(to_platform_device(dcpaud->dev), NULL);
#endif
}

static __maybe_unused int dcpaud_pm_prepare(struct device *dev)
{
	dcpaud_sleep_quiesce(dev_get_drvdata(dev));
	return 0;
}

/* Nothing is left to stop unless a link was held again since the prepare. */
static __maybe_unused int dcpaud_system_suspend(struct device *dev)
{
	dcpaud_sleep_quiesce(dev_get_drvdata(dev));
	return 0;
}

/*
 * The DCP's firmware drives this block. A DCP that keeps its coprocessor
 * running through a sleep keeps its own power domains for it, and this
 * block's domain must stay with them: cutting it at noirq under running DCP
 * firmware resets the machine. A DCP that stops its firmware for the sleep
 * needs nothing held here, so the domain goes down as before. A DCP device
 * without a driver may still run firmware that a boot stage or an earlier
 * bind left running, so its block is kept too. Every device's .suspend has
 * run before this late phase, so the DCP's choice is known
 * (dcp_sleep_keeps_firmware()).
 */
static __maybe_unused int dcpaud_suspend_late(struct device *dev)
{
	struct device_node *endpoint, *dcp_node = NULL;
	struct platform_device *dcp_pdev = NULL;

	endpoint = of_graph_get_endpoint_by_regs(dev->of_node, 0, 0);
	if (endpoint) {
		dcp_node = of_graph_get_remote_port_parent(endpoint);
		of_node_put(endpoint);
	}
	if (dcp_node && of_device_is_available(dcp_node))
		dcp_pdev = of_find_device_by_node(dcp_node);
	of_node_put(dcp_node);
	if (dcp_pdev) {
		if (dcp_sleep_keeps_firmware(&dcp_pdev->dev))
			device_set_wakeup_path(dev);
		put_device(&dcp_pdev->dev);
	}

	return pm_runtime_force_suspend(dev);
}

/*
 * Runtime PM stops in the late phase and comes back in the early one, so it
 * works through every device's .suspend and .resume. The display resumes
 * before this device and holds its link again in its own resume, before
 * the mode set (dcpaud_before_modeset()): the link's PM reference must
 * power this device's domain then. A sleep entered with no link held finds
 * the device idle, and pm_runtime_force_resume() leaves it suspended, so
 * nothing else powers the domain.
 */
static const struct dev_pm_ops dcpaud_pm_ops = {
	.prepare = pm_sleep_ptr(dcpaud_pm_prepare),
	SYSTEM_SLEEP_PM_OPS(dcpaud_system_suspend, NULL)
	LATE_SYSTEM_SLEEP_PM_OPS(dcpaud_suspend_late, pm_runtime_force_resume)
	RUNTIME_PM_OPS(dcpaud_suspend, dcpaud_resume, NULL)
};

static const struct of_device_id dcpaud_of_match[] = {
	{ .compatible = "apple,dpaudio" },
	{}
};

static struct platform_driver dcpaud_driver = {
	.driver = {
		.name = "dcp-dp-audio",
		.of_match_table	= dcpaud_of_match,
		.pm		= pm_ptr(&dcpaud_pm_ops),
	},
	.probe		= dcpaud_probe,
	.remove		= dcpaud_remove,
	.shutdown	= dcpaud_shutdown,
};

int __init dcp_audio_register(void)
{
	return platform_driver_register(&dcpaud_driver);
}

void dcp_audio_unregister(void)
{
	platform_driver_unregister(&dcpaud_driver);
}

#if IS_ENABLED(CONFIG_DRM_APPLE_DISPLAY_KUNIT_TEST)
#include "audio-card-test.c"
#include "audio-no-sio-test.c"
#include "audio-legacy-test.c"
#if IS_ENABLED(CONFIG_DRM_APPLE_DCP_T6030_AUDIO)
#include "audio-link-test.c"
#endif
#endif
