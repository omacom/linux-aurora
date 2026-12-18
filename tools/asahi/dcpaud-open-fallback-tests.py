#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Run the real dcp_pcm_open() over plugged, unplugged, replaced and gone sinks.

PipeWire and PulseAudio probe a PCM once when its card appears and drop the
output for good if the open fails. dcp_pcm_open() opens an unplugged sink
with a fixed hardware description for that reason. The firmware refuses
calls to an audio service instance it is replacing (it announces the service
again while the display link is set up again): the open then reads from the
successor. A service that is gone opens as unplugged with a cookie no
connection has, so no later stream op (hw_free, native start) takes the sink as
connected. Any other failure still fails the open.

The fixture compiles dcp_pcm_open() from drivers/gpu/drm/apple/audio.c against
mocks of the ALSA and DMA calls. --mutation names a change to the production
function that the matrix must kill.
"""
import argparse
import re
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
AUDIO = 'drivers/gpu/drm/apple/audio.c'

MUTATIONS = {
    # Fail the open when the instance is being replaced.
    'no-retry': ('\tif (ret == -EINVAL && dcp_audiosrv_replaced(dcp_dev, gen)) {',
                 '\tif (0 && gen) {'),
    # Wait for a successor on any failure, not only a refusal.
    'wait-any': ('\tif (ret == -EINVAL && dcp_audiosrv_replaced(dcp_dev, gen)) {',
                 '\tif (ret < 0 && dcp_audiosrv_replaced(dcp_dev, gen)) {'),
    # Fail the open when the service is gone.
    'gone-fails': ('\tif (ret == -ENODEV) {\n\t\t/*\n\t\t * No instance answers',
                   '\tif (0) {\n\t\t/*\n\t\t * No instance answers'),
    # Keep the live cookie on a gone service: later ops take it as connected.
    'keep-cookie': ('\t\tdcpaud->open_cookie = dcpaud->connection_cookie - 1;\n', ''),
    # Turn every failure into an unplugged open.
    'mask-all': ('\tif (ret == -ENODEV) {\n\t\t/*\n\t\t * No instance answers',
                 '\tif (ret < 0) {\n\t\t/*\n\t\t * No instance answers'),
    # Leave the DMA channel pinned when an open falls back to unplugged.
    'keep-fallback-dma': ('fallback_unplugged:\n\tdcpaud_release_dma(dcpaud);\n'
                          '\tdcp_audio_dma_put(dcpaud->dcp_dev);\n\thave_dma = false;\n',
                          'fallback_unplugged:\n'),
    # Drop the DCP idle pin release on open failure.
    'drop-put-dma': ('err_put_dma:\n\tdcp_audio_dma_put(dcp_dev);\n',
                     'err_put_dma:\n'),
    # Free the uncounted void buffer through snd_pcm_lib_free_pages in hw_free.
    'void-lib-free': ('static void dcpaud_free_void_buffer(struct snd_pcm_substream *substream)\n'
                      '{\n'
                      '\tstruct dcp_audio *dcpaud = substream->pcm->private_data;\n'
                      '\tstruct snd_pcm_runtime *runtime = substream->runtime;\n'
                      '\tstruct snd_dma_buffer *dmab = dcpaud->void_dmab;\n\n'
                      '\tif (!dmab)\n'
                      '\t\treturn;\n\n'
                      '\tdcpaud->void_dmab = NULL;\n'
                      '\tif (runtime && runtime->dma_buffer_p == dmab)\n'
                      '\t\tsnd_pcm_set_runtime_buffer(substream, NULL);\n'
                      '\tsnd_dma_free_pages(dmab);\n'
                      '\tkfree(dmab);\n'
                      '}\n',
                      'static void dcpaud_free_void_buffer(struct snd_pcm_substream *substream)\n'
                      '{\n'
                      '\tif (!substream->managed_buffer_alloc)\n'
                      '\t\tsnd_pcm_lib_free_pages(substream);\n'
                      '}\n'),
    # Free the previous uncounted void buffer through snd_pcm_lib_free_pages on re-entry.
    'void-alloc-lib-free': ('\tif (dcpaud->void_dmab)\n'
                            '\t\tdcpaud_free_void_buffer(substream);\n',
                            '\tif (dcpaud->void_dmab)\n'
                            '\t\tsnd_pcm_lib_free_pages(substream);\n'),
    # Set managed_buffer_alloc inside dcpaud_init_dma (runs mid-open on hotplug).
    'managed-in-init-dma': ('\tdcpaud->chan = chan;\n\nsilence:',
                            '\tdcpaud->chan = chan;\n\n'
                            '\tif (!dcpaud->substream->dma_buffer.dev.dev)\n'
                            '\t\tsnd_pcm_set_managed_buffer(dcpaud->substream, SNDRV_DMA_TYPE_DEV_IRAM,\n'
                            '\t\t\t\t\t   dcpaud->chan->device->dev, 1024 * 1024,\n'
                            '\t\t\t\t\t   SIZE_MAX);\n\nsilence:'),
    # Free runtime->dma_buffer_p directly instead of only dcpaud->void_dmab.
    'void-free-runtime-dmab': ('\tstruct snd_dma_buffer *dmab = dcpaud->void_dmab;\n\n'
                               '\tif (!dmab)\n'
                               '\t\treturn;\n\n'
                               '\tdcpaud->void_dmab = NULL;\n'
                               '\tif (runtime && runtime->dma_buffer_p == dmab)\n'
                               '\t\tsnd_pcm_set_runtime_buffer(substream, NULL);\n'
                               '\tsnd_dma_free_pages(dmab);\n'
                               '\tkfree(dmab);',
                               '\tstruct snd_dma_buffer *dmab = runtime ? runtime->dma_buffer_p : NULL;\n\n'
                               '\tif (!dcpaud->void_dmab)\n'
                               '\t\treturn;\n\n'
                               '\tdcpaud->void_dmab = NULL;\n'
                               '\tsnd_pcm_set_runtime_buffer(substream, NULL);\n'
                               '\tif (dmab) {\n'
                               '\t\tsnd_dma_free_pages(dmab);\n'
                               '\t\tkfree(dmab);\n'
                               '\t}'),
    # Leave managed_buffer_alloc set from an earlier plugged open on unplugged reopen.
    'stale-managed-on-unplug': ('\tsubstream->managed_buffer_alloc = 0;\n\n'
                                '\thave_dma = !dcpaud->open_unplugged;',
                                '\thave_dma = !dcpaud->open_unplugged;'),
    # Fail to re-arm managed_buffer_alloc when reopening plugged after an unplugged open.
    'no-rearm-managed-on-plug': ('\t\t} else {\n'
                                 '\t\t\tsubstream->managed_buffer_alloc = 1;\n'
                                 '\t\t}',
                                 '\t\t}'),
}

def block(text, start):
    opening = text.index('{', start)
    depth = 0
    for end in range(opening, len(text)):
        depth += text[end] == '{'
        depth -= text[end] == '}'
        if not depth:
            return text[start:end + 1]
    raise AssertionError('unbalanced production block')

def function(text, name):
    match = re.search(r'\n(static [^\n;]*\b' + name + r'\([^;{}]*\)\n)\{', text)
    assert match, name
    return block(text, match.start(1))

HARNESS = r'''
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#define dev_dbg(...) ((void)0)
#define dev_info(...) ((void)0)
#define dev_warn(...) ((void)0)
#define IS_ENABLED(x) 1
#define READ_ONCE(x) (x)
#define WRITE_ONCE(x, v) ((x) = (v))
#define GFP_KERNEL 0
#define DCPAUD_SILENCE_BYTES 16384
#define EPROBE_DEFER 517
#define ERR_PTR(err) ((void *)(intptr_t)(err))
#define IS_ERR(ptr) ((uintptr_t)(ptr) >= (uintptr_t)-4095)
#define PTR_ERR(ptr) ((long)(intptr_t)(ptr))
#define kzalloc_obj(x) calloc(1, sizeof(x))
static void *guarded_substream_dmab;
#define kfree(p) do { void *__p = (p); if (__p) { assert(__p != guarded_substream_dmab); dmab_live--; free(__p); } } while (0)
typedef unsigned long long u64;
typedef unsigned long dma_addr_t;
#define SNDRV_PCM_INFO_MMAP 1u
#define SNDRV_PCM_INFO_MMAP_VALID 2u
#define SNDRV_PCM_INFO_INTERLEAVED 4u
#define SNDRV_PCM_INFO_RESUME 8u
#define SNDRV_PCM_HW_PARAM_FORMAT 0
#define SNDRV_PCM_HW_PARAM_CHANNELS 1
#define SNDRV_PCM_HW_PARAM_RATE 2
#define SNDRV_PCM_HW_PARAM_PERIODS 3
#define SND_DMAENGINE_PCM_DAI_FLAG_PACK 1
#define SNDRV_DMA_TYPE_UNKNOWN 0
#define SNDRV_DMA_TYPE_VMALLOC 1
#define SNDRV_DMA_TYPE_DEV_IRAM 2
#define DMA_MEM_TO_DEV 1
#define DMA_SLAVE_BUSWIDTH_4_BYTES 4
#define DCPAUD_PERIODS_MAX 64
#define UNPLUGGED_FORMATS 0x700u
#define PLUGGED_FORMATS 0x7u
#define MAX_ALLOC_PER_CARD (32UL * 1024UL * 1024UL)
struct device { void *of_node; };
struct mutex { int held; };
static void mutex_lock(struct mutex *m) { m->held++; }
static void mutex_unlock(struct mutex *m) { m->held--; }
struct snd_dma_device { int type; struct device *dev; };
struct snd_dma_buffer {
	struct snd_dma_device dev;
	unsigned char *area;
	dma_addr_t addr;
	size_t bytes;
};
struct snd_card { size_t total_pcm_alloc_bytes; void *private_data; };
struct snd_pcm_hardware { unsigned int info; unsigned long long formats; unsigned int channels_min, channels_max;
	unsigned int periods_min, periods_max; size_t period_bytes_min, period_bytes_max, buffer_bytes_max, fifo_size; };
struct snd_pcm_runtime {
	struct snd_pcm_hardware hw;
	void *private_data;
	struct snd_dma_buffer *dma_buffer_p;
	unsigned char *dma_area;
	dma_addr_t dma_addr;
	size_t dma_bytes;
};
struct snd_pcm { void *private_data; struct snd_card *card; };
struct snd_pcm_substream {
	struct snd_pcm *pcm;
	struct snd_pcm_runtime *runtime;
	struct snd_dma_buffer dma_buffer;
	unsigned int managed_buffer_alloc:1;
};
struct snd_pcm_hw_params { size_t buffer_bytes; };
struct snd_pcm_chmap_elem { unsigned char channels; };
struct snd_dmaengine_dai_dma_data { unsigned int flags; };
struct dma_device { struct device *dev; };
struct dma_chan { struct dma_device *device; };
struct dma_slave_config { int direction; unsigned int dst_addr_width; };
struct dcp_sound_cookie { int unused; };
struct dcp_audio {
	struct device *dev, *dcp_dev;
	struct mutex data_lock, runtime_lock;
	bool runtime_live;
	bool connected, open_unplugged, kept;
	struct snd_dma_buffer *void_dmab;
	struct snd_pcm_substream *substream;
	unsigned int open_cookie, connection_cookie;
	struct dma_chan *chan;
	void *silence;
	dma_addr_t silence_addr;
	struct snd_pcm_chmap_elem selected_chmap;
};
struct dcpaud_card {
	struct dcp_audio *dcpaud;
	struct device *dcp_dev;
	struct device *dma_dev;
};
static const struct snd_pcm_hardware dcp_pcm_hw = { .formats = PLUGGED_FORMATS };
static const struct snd_pcm_hardware dcp_pcm_hw_unplugged = { .formats = UNPLUGGED_FORMATS };
static int init_error, info_errors[2], reads, rules, dma_opens, dma_releases, dma_inits, dma_pins;
static int vmalloc_live, dmab_live, lib_free_calls, lib_free_underflows;
static bool replaced, successor_connected;
static struct dcp_audio *cur;
static struct device mock_dma_dev;
/* The display coprocessor the audio device is linked to (dcpaud->dcp_dev). */
static struct device mock_dcp_dev;
static struct dma_device mock_dma_device = { .dev = &mock_dma_dev };
static struct dma_chan mock_chan = { .device = &mock_dma_device };
static struct dma_chan *of_dma_request_slave_channel(void *np, const char *name)
{
	dma_inits++;
	return init_error ? ERR_PTR(init_error) : &mock_chan;
}
static void *dma_alloc_coherent(struct device *dev, size_t size, dma_addr_t *addr, int gfp)
{
	*addr = 0x1000;
	return malloc(size);
}
static void dcpaud_release_dma(struct dcp_audio *d) { dma_releases++; d->chan = NULL; }
static int dcp_audio_dma_get(struct device *d) { dma_pins++; return 0; }
static void dcp_audio_dma_put(struct device *d) { dma_pins--; }
static int dcpaud_read_remote_info_dev(struct dcp_audio *d, struct device *dcp_dev)
{ assert(dcp_dev); return info_errors[reads++ ? 1 : 0]; }
static int dcpaud_read_remote_info(struct dcp_audio *d) { return dcpaud_read_remote_info_dev(d, d->dcp_dev); }
static int dcp_audiosrv_unprepare(struct device *d) { return 0; }
static bool dcpaud_native_link(struct dcp_audio *d) { return false; }
static u64 dcp_audiosrv_instance(struct device *d) { return 4; }
static bool dcp_audiosrv_replaced(struct device *d, u64 gen)
{
	if (gen != 4)
		return false;
	if (replaced) {
		/* the teardown reported the unplug, the successor its sink (or not yet) */
		cur->connected = successor_connected;
		cur->connection_cookie += successor_connected ? 1 : 0;
	}
	return replaced;
}
static int dcpaud_rule_format(void *p, void *r) { return 0; }
static int dcpaud_rule_channels(void *p, void *r) { return 0; }
static int dcpaud_rule_rate(void *p, void *r) { return 0; }
static int snd_pcm_hw_rule_add(struct snd_pcm_runtime *r, unsigned int c, int v, void *f, void *p, ...)
{ rules++; return 0; }
static int snd_pcm_hw_constraint_integer(struct snd_pcm_runtime *r, int v) { return 0; }
static int snd_dmaengine_pcm_refine_runtime_hwparams(struct snd_pcm_substream *s,
	struct snd_dmaengine_dai_dma_data *d, struct snd_pcm_hardware *h, struct dma_chan *c) { return 0; }
static int snd_dmaengine_pcm_open(struct snd_pcm_substream *s, struct dma_chan *c)
{
	dma_opens++;
	s->runtime->private_data = (void *)0x1;
	return 0;
}
static int snd_dmaengine_pcm_close(struct snd_pcm_substream *s)
{
	s->runtime->private_data = NULL;
	return 0;
}
static int snd_pcm_set_managed_buffer(struct snd_pcm_substream *substream, int type,
				      struct device *data, size_t size, size_t max)
{
	if (substream->dma_buffer.dev.type)
		return -EINVAL;
	substream->dma_buffer.dev.type = type;
	substream->dma_buffer.dev.dev = data;
	if (size > 0) {
		substream->dma_buffer.area = malloc(size);
		if (!substream->dma_buffer.area)
			return -ENOMEM;
		substream->dma_buffer.bytes = size;
		if (substream->pcm && substream->pcm->card)
			substream->pcm->card->total_pcm_alloc_bytes += size;
	}
	substream->managed_buffer_alloc = 1;
	return 0;
}
static struct dma_chan *snd_dmaengine_pcm_get_chan(struct snd_pcm_substream *s) { return cur->chan; }
static int dcpaud_take_kept(struct dcp_audio *d, struct snd_pcm_runtime *r) { return 0; }
static int dcpaud_select_cookie(struct dcp_audio *d, struct snd_pcm_hw_params *p) { return 1; }
static size_t params_buffer_bytes(const struct snd_pcm_hw_params *p) { return p->buffer_bytes; }
static int snd_hwparams_to_dma_slave_config(struct snd_pcm_substream *s,
	struct snd_pcm_hw_params *p, struct dma_slave_config *c) { return 0; }
static int dmaengine_slave_config(struct dma_chan *c, struct dma_slave_config *cfg) { return 0; }
static void snd_pcm_set_runtime_buffer(struct snd_pcm_substream *substream,
				       struct snd_dma_buffer *bufp)
{
	struct snd_pcm_runtime *runtime = substream->runtime;

	if (bufp) {
		runtime->dma_buffer_p = bufp;
		runtime->dma_area = bufp->area;
		runtime->dma_addr = bufp->addr;
		runtime->dma_bytes = bufp->bytes;
	} else {
		runtime->dma_buffer_p = NULL;
		runtime->dma_area = NULL;
		runtime->dma_addr = 0;
		runtime->dma_bytes = 0;
	}
}
static int snd_dma_alloc_pages(int type, struct device *dev, size_t size,
			       struct snd_dma_buffer *dmab)
{
	dmab->dev.type = type;
	dmab->dev.dev = dev;
	dmab->area = malloc(size);
	if (!dmab->area)
		return -ENOMEM;
	dmab->bytes = size;
	dmab_live++;
	if (type == SNDRV_DMA_TYPE_VMALLOC)
		vmalloc_live++;
	return 0;
}
static void snd_dma_free_pages(struct snd_dma_buffer *dmab)
{
	if (!dmab || !dmab->area)
		return;
	if (dmab->dev.type == SNDRV_DMA_TYPE_VMALLOC)
		vmalloc_live--;
	free(dmab->area);
	dmab->area = NULL;
}
static int snd_pcm_lib_free_pages(struct snd_pcm_substream *substream);
static int snd_pcm_lib_malloc_pages(struct snd_pcm_substream *substream, size_t size)
{
	struct snd_card *card = substream->pcm->card;
	struct snd_pcm_runtime *runtime = substream->runtime;
	struct snd_dma_buffer *dmab;

	if (runtime->dma_buffer_p) {
		if (runtime->dma_buffer_p->bytes >= size) {
			runtime->dma_bytes = size;
			return 0;
		}
		snd_pcm_lib_free_pages(substream);
	}
	if (substream->dma_buffer.area && substream->dma_buffer.bytes >= size) {
		dmab = &substream->dma_buffer;
	} else {
		if (card->total_pcm_alloc_bytes + size > MAX_ALLOC_PER_CARD)
			return -ENOMEM;
		dmab = calloc(1, sizeof(*dmab));
		if (!dmab)
			return -ENOMEM;
		dmab->dev.type = SNDRV_DMA_TYPE_DEV_IRAM;
		dmab->area = malloc(size);
		if (!dmab->area) {
			free(dmab);
			return -ENOMEM;
		}
		dmab->bytes = size;
		dmab_live++;
		card->total_pcm_alloc_bytes += size;
	}
	snd_pcm_set_runtime_buffer(substream, dmab);
	runtime->dma_bytes = size;
	return 1;
}
static int snd_pcm_lib_free_pages(struct snd_pcm_substream *substream)
{
	struct snd_pcm_runtime *runtime = substream->runtime;
	struct snd_card *card = substream->pcm->card;

	lib_free_calls++;
	if (!runtime->dma_area)
		return 0;
	if (runtime->dma_buffer_p != &substream->dma_buffer) {
		if (card->total_pcm_alloc_bytes < runtime->dma_buffer_p->bytes)
			lib_free_underflows++;
		card->total_pcm_alloc_bytes -= runtime->dma_buffer_p->bytes;
		snd_dma_free_pages(runtime->dma_buffer_p);
		free(runtime->dma_buffer_p);
		dmab_live--;
	}
	snd_pcm_set_runtime_buffer(substream, NULL);
	return 0;
}
'''

CHECKS = r'''
static int failures;
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d (%s: %s)\n", __LINE__, name, #c); fflush(stdout); failures++; } } while (0)

static int run(bool connected, int ierr, int e0, int e1, bool repl, bool succ,
	       struct dcp_audio *d, struct snd_pcm_runtime *rt,
	       struct snd_pcm_substream *sub_out)
{
	static struct snd_pcm pcm;
	static struct device dev;
	struct snd_pcm_substream s = { .pcm = &pcm, .runtime = rt };
	int ret;

	*d = (struct dcp_audio){ .dev = &dev, .dcp_dev = &mock_dcp_dev, .substream = &s,
				 .connected = connected, .connection_cookie = 7 };
	*rt = (struct snd_pcm_runtime){ 0 };
	pcm.private_data = d;
	pcm.card = NULL;
	cur = d;
	init_error = ierr; info_errors[0] = e0; info_errors[1] = e1;
	replaced = repl; successor_connected = succ;
	reads = rules = dma_opens = dma_releases = dma_inits = dma_pins = 0;
	const char *name = "runtime lifetime";
	ret = dcp_pcm_open(&s);
	CHECK(d->runtime_live == (ret == 0) && !d->runtime_lock.held);
	free(s.dma_buffer.area);
	s.dma_buffer.area = NULL;
	if (sub_out)
		*sub_out = s;
	return ret;
}

int main(void)
{
	struct dcp_audio d;
	struct snd_pcm_runtime rt;
	struct snd_pcm_substream sub;
	const char *name;

	name = "plugged";
	CHECK(run(true, 0, 0, 0, false, false, &d, &rt, &sub) == 0);
	CHECK(!d.open_unplugged && rules == 3 && dma_inits == 1 && dma_pins == 1 && dma_opens == 1 && !dma_releases && reads == 1);
	CHECK(sub.managed_buffer_alloc && sub.dma_buffer.dev.type == SNDRV_DMA_TYPE_DEV_IRAM);
	CHECK(rt.hw.formats == PLUGGED_FORMATS && dcpaud_connection_up(&d) && !d.data_lock.held);

	name = "unplugged";
	CHECK(run(false, -ENODEV, 0, 0, false, false, &d, &rt, &sub) == 0);
	CHECK(d.open_unplugged && !sub.managed_buffer_alloc && !rules && !reads && !dma_inits && !dma_pins && !dma_opens && !dma_releases);
	CHECK(rt.hw.formats == UNPLUGGED_FORMATS && !dcpaud_connection_up(&d));

	name = "replaced, successor plugged";
	CHECK(run(true, 0, -EINVAL, 0, true, true, &d, &rt, &sub) == 0);
	CHECK(!d.open_unplugged && sub.managed_buffer_alloc && reads == 2 && rules == 3 && dma_opens == 1 && !dma_releases);
	CHECK(rt.hw.formats == PLUGGED_FORMATS && dcpaud_connection_up(&d) && d.open_cookie == 8);

	name = "replaced, successor not yet plugged";
	CHECK(run(true, 0, -EINVAL, 0, true, false, &d, &rt, &sub) == 0);
	CHECK(d.open_unplugged && !sub.managed_buffer_alloc && reads == 1 && !rules && !dcpaud_connection_up(&d));
	CHECK(dma_inits == 1 && dma_releases == 1 && !dma_pins && !dma_opens && !rt.private_data);

	name = "replaced, successor refuses too";
	CHECK(run(true, 0, -EINVAL, -EINVAL, true, true, &d, &rt, NULL) == -EINVAL);
	CHECK(!dma_opens && dma_releases == 1 && !dma_pins);

	name = "stable service refuses";
	CHECK(run(true, 0, -EINVAL, 0, false, false, &d, &rt, NULL) == -EINVAL);
	CHECK(!dma_opens && dma_releases == 1 && !dma_pins && reads == 1);

	name = "persistent error";
	CHECK(run(true, 0, -ENOMEM, 0, false, false, &d, &rt, NULL) == -ENOMEM);
	CHECK(!dma_opens && dma_releases == 1 && !dma_pins);

	name = "no memory, a successor published: not waited for";
	CHECK(run(true, 0, -ENOMEM, 0, true, true, &d, &rt, NULL) == -ENOMEM);
	CHECK(!dma_opens && dma_releases == 1 && !dma_pins && reads == 1);

	name = "service gone";
	CHECK(run(true, 0, -ENODEV, 0, false, false, &d, &rt, &sub) == 0);
	CHECK(d.open_unplugged && !sub.managed_buffer_alloc && !rules && rt.hw.formats == UNPLUGGED_FORMATS);
	CHECK(dma_inits == 1 && dma_releases == 1 && !dma_pins && !dma_opens && !rt.private_data);
	/* hw_free and native start test only this: the sink is not this open's */
	CHECK(!dcpaud_connection_up(&d) && !d.data_lock.held);

	name = "no-dma-defer";
	CHECK(run(true, -EPROBE_DEFER, 0, 0, false, false, &d, &rt, NULL) == -ENXIO);
	CHECK(!dma_opens && !dma_releases && !dma_pins && !d.data_lock.held);

	name = "no-dma-err";
	CHECK(run(true, -EIO, 0, 0, false, false, &d, &rt, NULL) == -EIO);
	CHECK(!dma_opens && !dma_releases && !dma_pins && !d.data_lock.held);

	name = "unplugged void buffer 8K -> hotplug dcpaud_init_dma -> 16K -> hw_free -> close -> plugged";
	{
		struct device dev = { 0 };
		struct snd_card card = { 0 };
		struct snd_pcm pcm = { .private_data = &d, .card = &card };
		struct snd_pcm_substream s = { .pcm = &pcm, .runtime = &rt };
		struct snd_pcm_hw_params p1 = { .buffer_bytes = 8192 };
		struct snd_pcm_hw_params p2 = { .buffer_bytes = 16384 };
		struct snd_pcm_hw_params p3 = { .buffer_bytes = 65536 };
		void *dma_prtd = (void *)0x1;

		guarded_substream_dmab = &s.dma_buffer;
		d = (struct dcp_audio){ .dev = &dev, .dcp_dev = &mock_dcp_dev, .substream = &s,
					.connected = false, .connection_cookie = 7 };
		rt = (struct snd_pcm_runtime){ 0 };
		cur = &d;
		init_error = 0; info_errors[0] = 0; info_errors[1] = 0;
		replaced = false; successor_connected = false;
		reads = rules = dma_opens = dma_releases = dma_inits = dma_pins = 0;
		vmalloc_live = dmab_live = lib_free_calls = lib_free_underflows = 0;

		CHECK(dcp_pcm_open(&s) == 0);
		CHECK(d.runtime_live && !d.runtime_lock.held);
		CHECK(d.open_unplugged && !s.managed_buffer_alloc);
		if (s.managed_buffer_alloc)
			CHECK(snd_pcm_lib_malloc_pages(&s, p1.buffer_bytes) >= 0);
		CHECK(dcp_pcm_hw_params(&s, &p1) == 0);
		CHECK(rt.dma_area && rt.dma_buffer_p == d.void_dmab && rt.dma_bytes == 8192);
		CHECK(d.void_dmab && vmalloc_live == 1 && dmab_live == 1);
		CHECK(!lib_free_calls && !card.total_pcm_alloc_bytes);

		/* Simulate monitor hotplug + dcpaud_before_modeset() -> dcpaud_init_dma() mid-open. */
		d.connected = true;
		d.connection_cookie++;
		CHECK(dcpaud_init_dma(&d) == 0);
		CHECK(!s.managed_buffer_alloc && !s.dma_buffer.dev.type);

		/* Second hw_params with 16K must not underflow or adopt &s.dma_buffer. */
		if (s.managed_buffer_alloc)
			CHECK(snd_pcm_lib_malloc_pages(&s, p2.buffer_bytes) >= 0);
		CHECK(dcp_pcm_hw_params(&s, &p2) == 0);
		CHECK(rt.dma_area && rt.dma_buffer_p == d.void_dmab && rt.dma_buffer_p != &s.dma_buffer);
		CHECK(rt.dma_bytes == 16384 && vmalloc_live == 1 && dmab_live == 1);
		CHECK(!lib_free_calls && !lib_free_underflows && !card.total_pcm_alloc_bytes);

		CHECK(dcp_pcm_hw_free(&s) == 0);
		if (s.managed_buffer_alloc)
			CHECK(snd_pcm_lib_free_pages(&s) == 0);
		CHECK(!rt.dma_area && !rt.dma_buffer_p && !d.void_dmab);
		CHECK(!vmalloc_live && !dmab_live && !lib_free_calls && !lib_free_underflows);
		CHECK(card.total_pcm_alloc_bytes == 0);
		CHECK(dcp_pcm_close(&s) == 0);
		CHECK(!d.runtime_live && !d.runtime_lock.held);

		/* Structural guard: dcpaud_free_void_buffer() never frees &s.dma_buffer. */
		CHECK(dcp_pcm_hw_params(&s, &p1) == 0);
		CHECK(d.void_dmab && dmab_live == 1);
		rt.dma_buffer_p = &s.dma_buffer;
		dcpaud_free_void_buffer(&s);
		CHECK(!d.void_dmab && !vmalloc_live && !dmab_live && rt.dma_buffer_p == &s.dma_buffer);
		rt = (struct snd_pcm_runtime){ 0 };

		/* Subsequent plugged open arms managed buffer (1 MiB) and succeeds without underflow. */
		CHECK(dcp_pcm_open(&s) == 0);
		CHECK(d.runtime_live && !d.runtime_lock.held);
		CHECK(s.managed_buffer_alloc && s.dma_buffer.dev.type == SNDRV_DMA_TYPE_DEV_IRAM);
		CHECK(card.total_pcm_alloc_bytes == 1048576);
		CHECK(snd_pcm_lib_malloc_pages(&s, p3.buffer_bytes) == 1);
		CHECK(rt.dma_buffer_p == &s.dma_buffer && card.total_pcm_alloc_bytes == 1048576);
		CHECK(dcp_pcm_hw_params(&s, &p3) == 0);
		CHECK(!d.void_dmab);
		CHECK(dcp_pcm_hw_free(&s) == 0);
		CHECK(rt.dma_area != NULL);
		CHECK(snd_pcm_lib_free_pages(&s) == 0);
		CHECK(!rt.dma_area && card.total_pcm_alloc_bytes == 1048576 && !lib_free_underflows && !dmab_live);
		CHECK(dcp_pcm_close(&s) == 0);
		CHECK(!d.runtime_live && !d.runtime_lock.held);
		CHECK(s.managed_buffer_alloc && !d.chan && !dma_pins);

		/*
		 * playback -> close -> unplug -> idle-off -> reopen -> hw_params:
		 * unplugged reopen must clear managed_buffer_alloc so ALSA does not
		 * allocate or reuse &s.dma_buffer before dcp_pcm_hw_params(), and
		 * must use the vmalloc void buffer without touching DMA or DCP power.
		 */
		d.connected = false;
		rt = (struct snd_pcm_runtime){ 0 };
		dma_inits = dma_pins = dma_opens = dma_releases = lib_free_calls = 0;
		CHECK(dcp_pcm_open(&s) == 0);
		CHECK(d.runtime_live && !d.runtime_lock.held);
		CHECK(d.open_unplugged && !s.managed_buffer_alloc);
		CHECK(!dma_inits && !dma_pins && !dma_opens && !d.chan);
		if (s.managed_buffer_alloc)
			CHECK(snd_pcm_lib_malloc_pages(&s, p1.buffer_bytes) >= 0);
		CHECK(dcp_pcm_hw_params(&s, &p1) == 0);
		CHECK(rt.dma_area && rt.dma_buffer_p == d.void_dmab && rt.dma_buffer_p != &s.dma_buffer);
		CHECK(rt.dma_buffer_p->dev.type == SNDRV_DMA_TYPE_VMALLOC);
		CHECK(vmalloc_live == 1 && dmab_live == 1 && card.total_pcm_alloc_bytes == 1048576);
		CHECK(dcp_pcm_hw_free(&s) == 0);
		if (s.managed_buffer_alloc)
			CHECK(snd_pcm_lib_free_pages(&s) == 0);
		CHECK(!rt.dma_area && !rt.dma_buffer_p && !d.void_dmab && !vmalloc_live && !dmab_live);
		CHECK(!lib_free_calls && !lib_free_underflows && card.total_pcm_alloc_bytes == 1048576);
		CHECK(dcp_pcm_close(&s) == 0);
		CHECK(!d.runtime_live && !d.runtime_lock.held);

		/* Re-plugging re-arms managed_buffer_alloc on the persistent substream. */
		d.connected = true;
		d.connection_cookie++;
		rt = (struct snd_pcm_runtime){ 0 };
		CHECK(dcp_pcm_open(&s) == 0);
		CHECK(d.runtime_live && !d.runtime_lock.held);
		CHECK(!d.open_unplugged && s.managed_buffer_alloc);
		CHECK(snd_pcm_lib_malloc_pages(&s, p3.buffer_bytes) == 1);
		CHECK(rt.dma_buffer_p == &s.dma_buffer && card.total_pcm_alloc_bytes == 1048576);
		CHECK(dcp_pcm_hw_params(&s, &p3) == 0);
		CHECK(!d.void_dmab);
		CHECK(dcp_pcm_hw_free(&s) == 0);
		CHECK(snd_pcm_lib_free_pages(&s) == 0);
		CHECK(dcp_pcm_close(&s) == 0);
		CHECK(!d.runtime_live && !d.runtime_lock.held);

		free(s.dma_buffer.area);
		guarded_substream_dmab = NULL;
		(void)dma_prtd;
	}

	if (failures)
		return 1;
	puts("PASS dcp_pcm_open: plugged, unplugged, replaced instance (successor plugged, not yet, "
	     "refusing), stable refusal and persistent error fail, gone service opens unplugged "
	     "and never connected, DMA failure fails, void buffer hw_params/hw_free symmetrical");
	return 0;
}
'''

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--mutation', choices=sorted(MUTATIONS))
    args = parser.parse_args()

    source = (ROOT / AUDIO).read_text()
    if args.mutation:
        old, new = MUTATIONS[args.mutation]
        assert source.count(old) == 1, args.mutation
        source = source.replace(old, new)

    code = (HARNESS +
            function(source, 'dcpaud_substream_dcp_dev') +
            function(source, 'dcpaud_init_dma') +
            function(source, 'dcpaud_connection_up') +
            function(source, 'dcpaud_free_void_buffer') +
            function(source, 'dcpaud_alloc_void_buffer') +
            function(source, 'dcp_pcm_open') +
            function(source, 'dcp_pcm_close') +
            function(source, 'dcp_pcm_hw_params') +
            function(source, 'dcp_pcm_hw_free') + CHECKS)
    with tempfile.TemporaryDirectory() as directory:
        path = Path(directory) / 'check.c'
        path.write_text(code)
        subprocess.run(['clang', '-std=gnu11', '-Wall', '-Werror', '-Wno-unused-function',
                        '-Wno-unreachable-code', '-fsanitize=address,undefined', str(path),
                        '-o', str(path.with_suffix(''))], check=True)
        sys.exit(subprocess.run([str(path.with_suffix(''))]).returncode)

if __name__ == '__main__':
    main()
