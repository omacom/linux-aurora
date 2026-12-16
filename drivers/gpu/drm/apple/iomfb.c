// SPDX-License-Identifier: GPL-2.0-only OR MIT
/* Copyright 2021 Alyssa Rosenzweig */

#include <kunit/static_stub.h>
#include <clocksource/arm_arch_timer.h>
#include <kunit/visibility.h>
#include <linux/align.h>
#include <linux/bitfield.h>
#include <linux/bitmap.h>
#include <linux/cacheflush.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/crc32.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/dma-map-ops.h>
#include <linux/dma-mapping.h>
#include <linux/iommu.h>
#include <linux/kref.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/of_device.h>
#include <linux/power_supply.h>
#include <linux/ratelimit.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/sched.h>
#include <linux/soc/apple/dp-tunnel.h>
#include <linux/soc/apple/rtkit.h>
#include <linux/string_choices.h>
#include <linux/unaligned.h>
#include <linux/vmalloc.h>

#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_color_mgmt.h>
#include <drm/drm_drv.h>
#include <drm/drm_edid.h>
#include "dcp-sdr-edid.h"
#include "dcp-m4-ioreport.h"
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_modeset_lock.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_print.h>
#include <drm/drm_vblank.h>

#include "av.h"
#include "cec.h"
#include "dcp.h"
#include "dcp-hdr-metadata.h"
#include "dcp-hdcp-drv.h"
#include "dcp-edr.h"
#include "dcp-internal.h"
#include "iomfb.h"
#include "iomfb_internal.h"
#include "iomfb_m4.h"
#include "iomfb_v27.h"
#include "dcpext26-lifecycle.h"
#include "parser.h"
#include "dcp-refresh.h"
#include "trace.h"

struct dcp_identity_trace {
	struct apple_dcp *dcp;
	atomic_t *count;
};

/*
 * DCP asks the AP for "PMUS"/"Temperature" once at start-up and uses it as
 * the initial panel temperature when no 2D panel temperature has been set.
 * macOS answers with the system battery's gas gauge temperature in units of
 * 0.1 K (the AppleSmartBattery "Temperature" property, the SMC B0AT key);
 * the firmware takes off 273.2 K itself. Observed on the J700 under macOS
 * 26.6: a reply of 2997 gave an InitialPanelTemperature of 26.5 C, equal to
 * the battery temperature at that boot.
 *
 * Linux power supplies report temperature in 0.1 C, so add the 273.2 K back.
 */
struct dcp_battery_temp {
	u64 value;
	bool found;
};

static int dcp_battery_temp_cb(struct power_supply *psy, void *data)
{
	struct dcp_battery_temp *bt = data;
	union power_supply_propval val;

	if (psy->desc->type != POWER_SUPPLY_TYPE_BATTERY)
		return 0;
	if (!power_supply_get_property(psy, POWER_SUPPLY_PROP_SCOPE, &val) &&
	    val.intval == POWER_SUPPLY_SCOPE_DEVICE)
		return 0;
	if (power_supply_get_property(psy, POWER_SUPPLY_PROP_TEMP, &val))
		return 0;
	if (val.intval <= -2732)
		return 0;

	bt->value = val.intval + 2732;
	bt->found = true;
	return 1;
}

u64 dcp_pmu_temperature(struct device *dev)
{
	struct dcp_battery_temp bt = { 0 };

	if (IS_REACHABLE(CONFIG_POWER_SUPPLY))
		power_supply_for_each_psy(&bt, dcp_battery_temp_cb);

	if (bt.found) {
		dev_dbg(dev, "PMU temperature from the battery: %llu (0.1 K)\n",
			bt.value);
		return bt.value;
	}

	/*
	 * No system battery (desktops, or the battery driver is not bound):
	 * keep the reply Linux has always sent, 302.9 K.
	 */
	dev_dbg(dev, "no system battery, PMU temperature fallback\n");
	return DCP_PMU_TEMPERATURE_FALLBACK;
}

/*
 * set_matrix coefficients for @ctm, the identity when @ctm is NULL. DRM
 * carries S31.32 sign-magnitude; the firmware takes signed (two's
 * complement) Q32.32, so positive values are identical and only negative
 * coefficients need converting.
 */
void dcp_ctm_to_fw(u64 fw[9], const struct drm_color_ctm *ctm)
{
	for (unsigned int i = 0; i < 9; i++) {
		if (ctm)
			fw[i] = drm_color_ctm_s31_32_to_qm_n(ctm->matrix[i], 32, 32);
		else
			fw[i] = (i % 4 == 0) ? 1ULL << 32 : 0;
	}
}

static void dcp_identity_key_log(void *data, const char *key, u32 key_len,
				 u32 type, u32 size, u32 depth)
{
	struct dcp_identity_trace *trace = data;
	struct apple_dcp *dcp = trace->dcp;
	char safe[65];
	u32 i;

	if (!atomic_add_unless(trace->count, 1, 128))
		return;
	for (i = 0; i < min_t(u32, key_len, sizeof(safe) - 1); i++)
		safe[i] = key[i] >= 0x20 && key[i] <= 0x7e ? key[i] : '?';
	safe[i] = 0;
	dev_info(dcp->dev, "panel identity depth=%u key=%s type=%u size=%u\n",
		 depth, safe, type, size);
}

void dcp_trace_panel_property(struct apple_dcp *dcp, int tag, const char *key,
			      size_t key_len, const void *blob, size_t len)
{
	struct dcp_identity_trace trace;
	u32 slot = tag == 552 ? 0 : tag == 561 ? 1 : tag == 114 ? 2 : 3;
	int ret;

	if (!drm_debug_enabled(DRM_UT_KMS) ||
	    dcp->fw_compat != DCP_FIRMWARE_V_26_6_DESKTOP || !dcp_has_panel(dcp))
		return;
	trace.dcp = dcp;
	trace.count = &dcp->desktop->identity_log_count[slot];
	/* Periodic statistics cannot consume the panel setters' budget. */
	if (!atomic_add_unless(trace.count, 1, 128))
		return;
	dev_info(dcp->dev, "panel identity callback=D%03d bytes=%zu null=%d\n",
		 tag, len, !blob);
	dcp_identity_key_log(&trace, key, key_len, 0, len, 0);
	if (!blob)
		return;
	ret = parse_identity_keys(blob, len, dcp_identity_key_log, &trace);
	if (ret)
		dev_info(dcp->dev, "panel identity inspection stopped: %d\n", ret);
}

/* Other property setters use fixed scalar records, not serialization. */
static void dcp_trace_panel_setter(struct apple_dcp *dcp, int tag,
				   const void *data, size_t len)
{
	struct dcp_identity_trace trace = { .dcp = dcp };
	const char *in = data;
	u32 offset = 0, type, size, expected;
	bool is_null = false;

	if (!drm_debug_enabled(DRM_UT_KMS) ||
	    dcp->fw_compat != DCP_FIRMWARE_V_26_6_DESKTOP || !dcp_has_panel(dcp))
		return;
	switch (tag) {
	case 414:
		offset = 4;
		fallthrough;
	case 563:
		type = 4;
		size = 8;
		expected = offset + 76;
		break;
	case 415:
		offset = 4;
		fallthrough;
	case 565:
		type = 11;
		size = 4;
		expected = offset + 72;
		break;
	case 567:
		type = 9;
		size = 64;
		expected = 128;
		break;
	case 102:
		type = 4;
		size = 4;
		expected = 68;
		break;
	case 104:
		type = 11;
		size = 1;
		expected = 68;
		break;
	default:
		return;
	}
	/* Inspect only the public wire shape, without changing its handler. */
	if (len != expected)
		return;
	if (tag == 414 || tag == 415 || tag == 563 || tag == 565)
		is_null = in[offset + 64 + size] & 1;
	if (tag == 567)
		size = strnlen(in + 64, 64);
	/* Scalar/service setters share the bounded miscellaneous-property budget. */
	trace.count = &dcp->desktop->identity_log_count[3];
	if (!atomic_add_unless(trace.count, 1, 128))
		return;
	dev_info(dcp->dev, "panel identity callback=D%03d bytes=%zu null=%d\n",
		 tag, len, is_null);
	dcp_identity_key_log(&trace, in + offset, strnlen(in + offset, 64),
			     type, is_null ? 0 : size, 0);
}

static int dcp_tx_offset(enum dcp_context_id id)
{
	switch (id) {
	case DCP_CONTEXT_CB:
	case DCP_CONTEXT_CMD:
		return 0x00000;
	case DCP_CONTEXT_OOBCB:
	case DCP_CONTEXT_OOBCMD:
		return 0x08000;
	case DCP_CONTEXT_ASYNC_CB:
		return 0x20000;
	case DCP_CONTEXT_OOBASYNC_CB:
		return 0x28000;
	default:
		return -EINVAL;
	}
}

static int dcp_channel_offset(enum dcp_context_id id)
{
	switch (id) {
	case DCP_CONTEXT_ASYNC_CB:
	case DCP_CONTEXT_ASYNC:
		return 0x40000;
	case DCP_CONTEXT_OOBASYNC_CB:
	case DCP_CONTEXT_OOBASYNC:
		return 0x48000;
	case DCP_CONTEXT_CB:
		return 0x60000;
	case DCP_CONTEXT_OOBCB:
		return 0x68000;
	default:
		return dcp_tx_offset(id);
	}
}

static inline u64 dcpep_set_shmem(u64 dart_va)
{
	return FIELD_PREP(IOMFB_MESSAGE_TYPE, IOMFB_MESSAGE_TYPE_SET_SHMEM) |
	       FIELD_PREP(IOMFB_SHMEM_FLAG, IOMFB_SHMEM_FLAG_VALUE) |
	       FIELD_PREP(IOMFB_SHMEM_DVA, dart_va);
}

static inline u64 dcpep_msg(enum dcp_context_id id, u32 length, u16 offset)
{
	return FIELD_PREP(IOMFB_MESSAGE_TYPE, IOMFB_MESSAGE_TYPE_MSG) |
		FIELD_PREP(IOMFB_MSG_CONTEXT, id) |
		FIELD_PREP(IOMFB_MSG_OFFSET, offset) |
		FIELD_PREP(IOMFB_MSG_LENGTH, length);
}

static inline u64 dcpep_ack(enum dcp_context_id id)
{
	return dcpep_msg(id, 0, 0) | IOMFB_MSG_ACK;
}

/*
 * A channel is busy if we have sent a message that has yet to be
 * acked. The driver must not sent a message to a busy channel.
 */
static bool dcp_channel_busy(struct dcp_channel *ch)
{
	return (ch->depth != 0);
}

/*
 * Get the context ID passed to the DCP for a command we push. The rule is
 * simple: callback contexts are used when replying to the DCP, command
 * contexts are used otherwise. That corresponds to a non/zero call stack
 * depth. This rule frees the caller from tracking the call context manually.
 */
static enum dcp_context_id dcp_call_context(struct apple_dcp *dcp, bool oob)
{
	u8 depth = oob ? dcp->ch_oobcmd.depth : dcp->ch_cmd.depth;

	if (depth)
		return oob ? DCP_CONTEXT_OOBCB : DCP_CONTEXT_CB;
	else
		return oob ? DCP_CONTEXT_OOBCMD : DCP_CONTEXT_CMD;
}

/* Get a channel for a context */
static struct dcp_channel *dcp_get_channel(struct apple_dcp *dcp,
					   enum dcp_context_id context)
{
	switch (context) {
	case DCP_CONTEXT_CB:
		return &dcp->ch_cb;
	case DCP_CONTEXT_CMD:
		return &dcp->ch_cmd;
	case DCP_CONTEXT_OOBCB:
		return &dcp->ch_oobcb;
	case DCP_CONTEXT_OOBCMD:
		return &dcp->ch_oobcmd;
	case DCP_CONTEXT_ASYNC_CB:
	case DCP_CONTEXT_ASYNC:
		return &dcp->ch_async;
	case DCP_CONTEXT_OOBASYNC_CB:
	case DCP_CONTEXT_OOBASYNC:
		return &dcp->ch_oobasync;
	default:
		return NULL;
	}
}

/* Get the start of a packet: after the end of the previous packet */
static u16 dcp_packet_start(struct dcp_channel *ch, u8 depth)
{
	if (depth > 0)
		return ch->end[depth - 1];
	else
		return 0;
}

/* Pushes and pops the depth of the call stack with safety checks */
static u8 dcp_push_depth(u8 *depth)
{
	u8 ret = *depth;

	WARN_ON(ret >= DCP_MAX_CALL_DEPTH);
	WRITE_ONCE(*depth, ret + 1);
	return ret;
}

static u8 dcp_pop_depth(u8 *depth)
{
	u8 val = *depth;

	WARN_ON(val == 0);
	val--;
	/* Pair with iomfb_channels_idle() so callers observe prior ACK sends. */
	smp_store_release(depth, val);
	return val;
}

/*
 * Callback records arrive in a DCP_CB_AREA window of each receive channel.
 * Each outstanding callback owns a private slot until its reply is acked.
 * A nested callback can therefore use any valid offset in the shared window.
 */
#define DCP_CB_AREA 0x8000

/*
 * Bytes after a record that are zeroed in the copy before its handler runs,
 * so that a handler whose fixed structures reach past the declared lengths
 * reads zeros rather than what earlier records left there. The largest
 * structures a callback handler reads or writes are the dictionary
 * passthrough request and reply; the tail covers either, starting at the
 * header, which is where a record with zero declared lengths puts them.
 */
#define DCP_CB_TAIL 0x2000
#define DCP_CB_FRAME_SIZE (DCP_CB_AREA + DCP_CB_TAIL)
#define DCP_CB_SHADOW_SIZE (DCP_MAX_CALL_DEPTH * DCP_CB_FRAME_SIZE)
static_assert(sizeof(struct dcp_packet_header) +
	      sizeof(struct dcp_dict_passthrough_req) <= DCP_CB_TAIL);
static_assert(sizeof(struct dcp_packet_header) +
	      sizeof(struct dcp_dict_passthrough_resp) <= DCP_CB_TAIL);

static void dcp_cb_shadow_free(void *buf)
{
	kvfree(buf);
}

static int dcp_cb_shadow_alloc(struct apple_dcp *dcp)
{
	struct dcp_channel *channels[] = {
		&dcp->ch_cb, &dcp->ch_oobcb, &dcp->ch_async, &dcp->ch_oobasync,
	};
	u8 *buf;
	int ret;

	if (dcp->ch_cb.cb_shadow)
		return 0;
	buf = kvzalloc(ARRAY_SIZE(channels) * DCP_CB_SHADOW_SIZE, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;
	ret = devm_add_action_or_reset(dcp->dev, dcp_cb_shadow_free, buf);
	if (ret)
		return ret;
	for (unsigned int i = 0; i < ARRAY_SIZE(channels); i++)
		channels[i]->cb_shadow = buf + i * DCP_CB_SHADOW_SIZE;
	return 0;
}

/* Write the reply of the callback at @depth back to its shared record, once. */
static void dcp_cb_reply_commit(struct dcp_channel *ch, u8 depth)
{
	void *reply;

	if (depth >= DCP_MAX_CALL_DEPTH)
		return;
	reply = ch->cb_reply[depth];
	if (!reply)
		return;
	if (ch->cb_reply_len[depth])
		memcpy(reply, ch->output[depth], ch->cb_reply_len[depth]);
	ch->cb_reply[depth] = NULL;
	ch->cb_reply_len[depth] = 0;
}

/* Older firmware and the H17G method profile retain their existing transport. */
static u64 ext26_scanout_bytes(struct iomfb_scanout_h17p *scanout);

bool iomfb_uses_queue(struct apple_dcp *dcp)
{
	return (dcp->fw_compat == DCP_FIRMWARE_H17P || dcp->fw_compat == DCP_FIRMWARE_V_27_0) &&
	       dcp->hw.iomfb_method_profile != DCP_IOMFB_METHODS_H17G;
}

bool iomfb_channels_idle(struct apple_dcp *dcp)
{
	/* Pair with dcp_pop_depth() / dcp_ack() pending_acks ordering. */
	return !smp_load_acquire(&dcp->ch_cmd.depth) &&
	       !smp_load_acquire(&dcp->ch_cb.depth) &&
	       !smp_load_acquire(&dcp->ch_oobcmd.depth) &&
	       !smp_load_acquire(&dcp->ch_oobcb.depth) &&
	       !smp_load_acquire(&dcp->ch_async.depth) &&
	       !smp_load_acquire(&dcp->ch_oobasync.depth) &&
	       !atomic_read_acquire(&dcp->pending_acks);
}

static void iomfb_channels_idle_wake(struct apple_dcp *dcp)
{
	/* The barrier in wq_has_sleeper() orders the depth and ACK updates before the check. */
	if (wq_has_sleeper(&dcp->channels_idle_wq))
		wake_up_all(&dcp->channels_idle_wq);
}

/* 0 once every channel is idle, -ETIMEDOUT if one is still busy after @timeout_ms. */
int iomfb_wait_channels_idle(struct apple_dcp *dcp, unsigned int timeout_ms)
{
	if (!wait_event_timeout(dcp->channels_idle_wq, iomfb_channels_idle(dcp),
				msecs_to_jiffies(timeout_ms)))
		return -ETIMEDOUT;
	return 0;
}

struct iomfb_opaque_x_transaction {
	struct iomfb_transaction transaction;
};

static void iomfb_opaque_x_start(struct apple_dcp *dcp,
				 struct iomfb_transaction *transaction);
static void iomfb_opaque_x_release(struct iomfb_transaction *transaction);

/*
 * The opaque-X property id of a firmware 27 panel DCP, 0 if this DCP does
 * not send one. The one predicate for the send and for offering XRGB on an
 * alpha-only primary (apple_drv.c): panels only, as on H17P, whose firmware
 * is known to blend X as alpha (dcp->xrgb_x_alpha), on a build whose id is
 * known (iomfb_v27_opaque_x_property()) and whose table names A352. It is
 * sent on the IOMFB queue, so a queueless (H17G) pipe has none; no
 * firmware 27 DCP runs H17G (T8142 takes the default profile there).
 */
u32 iomfb_v27_opaque_x_id(const struct apple_dcp *dcp)
{
	if (dcp->fw_compat != DCP_FIRMWARE_V_27_0 || !dcp->xrgb_x_alpha ||
	    !dcp->panel_identity ||
	    dcp->hw.iomfb_method_profile == DCP_IOMFB_METHODS_H17G ||
	    dcp->hw.iomfb_method_profile == DCP_IOMFB_METHODS_H17P_EXTERNAL ||
	    dcp_is_ext26(dcp) || !dcp->v27_methods ||
	    !dcp->v27_methods[dcpep_pipe_set_352].tag[0])
		return 0;
	return iomfb_v27_opaque_x_property(dcp->v27_methods);
}

/*
 * Whether this DCP's alpha-only primary offers XRGB8888 and XBGR8888 on the
 * strength of the opaque-X property: only where the property is sent and
 * its id is verified for the build (iomfb_v27_opaque_x_verified()). Until
 * then the property is sent all the same, so its "set" or "refused" line
 * is there to verify it with.
 */
bool iomfb_v27_opaque_x_offers_xrgb(const struct apple_dcp *dcp)
{
	return iomfb_v27_opaque_x_id(dcp) &&
	       iomfb_v27_opaque_x_verified(dcp->v27_methods);
}

VISIBLE_IF_KUNIT int iomfb_enqueue_opaque_x(struct apple_dcp *dcp)
{
	struct iomfb_opaque_x_transaction *opaque;

	lockdep_assert_held(&dcp->iomfb.lock);
	/*
	 * H17P blends the X byte of an XRGB surface as alpha; this property
	 * makes the panel pipe take it as opaque. It is sent to panels only:
	 * the H17P external controller answers it with status 4, which
	 * iomfb_opaque_x_complete() treats as fatal, and native26 external
	 * pipes keep their own presentation path.
	 */
	if (dcp->hw.iomfb_method_profile ==
	    DCP_IOMFB_METHODS_H17P_EXTERNAL || dcp_is_ext26(dcp))
		return 0;
	/* Firmware 27 sends its own id, where one is known. */
	if ((dcp->fw_compat == DCP_FIRMWARE_V_27_0 && !iomfb_v27_opaque_x_id(dcp)) ||
	    atomic_read(&dcp->iomfb.opaque_x_state) != IOMFB_OPAQUE_X_NEEDED)
		return 0;
	/*
	 * Firmware 27 leaves the property NEEDED and tries again at the next
	 * queue advance; H17P keeps failing the queue as before.
	 */
	if (dcp->iomfb.queued >= 32)
		return dcp->fw_compat == DCP_FIRMWARE_V_27_0 ? 0 : -EBUSY;
	opaque = kzalloc_obj(*opaque);
	if (!opaque)
		return dcp->fw_compat == DCP_FIRMWARE_V_27_0 ? 0 : -ENOMEM;
	if (atomic_cmpxchg(&dcp->iomfb.opaque_x_state, IOMFB_OPAQUE_X_NEEDED,
			   IOMFB_OPAQUE_X_QUEUED) != IOMFB_OPAQUE_X_NEEDED) {
		kfree(opaque);
		return 0;
	}

	opaque->transaction.start = iomfb_opaque_x_start;
	opaque->transaction.release = iomfb_opaque_x_release;
	dcp->iomfb.queued++;
	list_add(&opaque->transaction.link, &dcp->iomfb.pending);
	return 0;
}

static void iomfb_discard_pending(struct apple_dcp *dcp)
{
	struct iomfb_transaction *transaction, *next;

	lockdep_assert_held(&dcp->iomfb.lock);
	list_for_each_entry_safe(transaction, next, &dcp->iomfb.pending, link) {
		list_del(&transaction->link);
		dcp->iomfb.queued--;
		if (transaction->brightness_only)
			dcp->iomfb.backlight_queued = false;
		transaction->release(transaction);
	}
}

static void iomfb_queue_advance(struct apple_dcp *dcp)
{
	struct iomfb_transaction *transaction = dcp->iomfb.active;

	lockdep_assert_held(&dcp->iomfb.lock);
	if (READ_ONCE(dcp->crashed) || dcp->iomfb.stopped) {
		iomfb_discard_pending(dcp);
		/* The active operation may still be visible to firmware. */
		return;
	}
	if (!iomfb_channels_idle(dcp) || dcp->present_state_h17p.pending ||
	    dcp->ext26_control_pending ||
	    READ_ONCE(dcp->iomfb.callback_count))
		return;

	if (transaction) {
		dcp->iomfb.active = NULL;
		cancel_delayed_work(&dcp->iomfb.timeout);
		if (transaction->brightness_only)
			dcp->iomfb.backlight_queued = false;
		/* A new level requested during a successful present stays pending. */
		if (dcp_backlight_pending(dcp)) {
			if (transaction->completed) {
				schedule_work(&dcp->bl_update_wq);
			} else if (transaction->backlight_failed) {
				unsigned int delay = dcp_backlight_retry_delay(dcp);

				if (delay)
					mod_delayed_work(system_dfl_wq, &dcp->iomfb.backlight_retry,
							 msecs_to_jiffies(delay));
			}
		}
		transaction->release(transaction);
	}
	if (iomfb_enqueue_opaque_x(dcp)) {
		WRITE_ONCE(dcp->crashed, true);
		iomfb_discard_pending(dcp);
		schedule_work(&dcp->vblank_wq);
		return;
	}
	if (!list_empty(&dcp->iomfb.pending))
		queue_work(apple_iomfb_wq(), &dcp->iomfb.work);
}

/* Sent this early, a swap makes the panel's tick at its due time. */
#define IOMFB_PACE_LEAD_NS	(2 * NSEC_PER_MSEC)

static enum hrtimer_restart iomfb_pace_fire(struct hrtimer *timer)
{
	struct apple_dcp *dcp = container_of(timer, struct apple_dcp, iomfb.pace_timer);

	queue_work(apple_iomfb_wq(), &dcp->iomfb.work);
	return HRTIMER_NORESTART;
}

/*
 * Whether a paced swap waits for its due time (dcp_paced_rates()).  The due
 * times are whole periods apart, so a rate that is no whole number of panel
 * ticks keeps its average; a swap a period or more late starts them again from
 * the last swap shown.  Other transactions leave the schedule alone.
 */
static bool iomfb_pace_hold(struct apple_dcp *dcp, struct iomfb_transaction *transaction)
{
	ktime_t now = ktime_get(), due, last;

	if (!transaction->presentation)
		return false;
	if (!transaction->pace_ns) {
		dcp->iomfb.pace_next = 0;
		return false;
	}
	due = dcp->iomfb.pace_next;
	if (!due || ktime_before(ktime_add_ns(due, transaction->pace_ns), now)) {
		last = READ_ONCE(dcp->iomfb.last_complete);
		due = last ? ktime_add_ns(last, transaction->pace_ns) : now;
	}
	if (ktime_before(now, ktime_sub_ns(due, IOMFB_PACE_LEAD_NS))) {
		dcp->iomfb.pace_next = due;
		hrtimer_start(&dcp->iomfb.pace_timer,
			      ktime_sub_ns(due, IOMFB_PACE_LEAD_NS), HRTIMER_MODE_ABS);
		return true;
	}
	dcp->iomfb.pace_next = ktime_add_ns(due, transaction->pace_ns);
	return false;
}

/* Start the first pending transaction if nothing holds the queue; true if one started. */
static bool iomfb_start_next_locked(struct apple_dcp *dcp)
{
	struct iomfb_transaction *transaction;

	lockdep_assert_held(&dcp->iomfb.lock);
	if (dcp->iomfb.active || !iomfb_channels_idle(dcp) ||
	    dcp->present_state_h17p.pending || READ_ONCE(dcp->iomfb.callback_count) ||
	    list_empty(&dcp->iomfb.pending))
		return false;

	transaction = list_first_entry(&dcp->iomfb.pending,
				       struct iomfb_transaction, link);
	/* A paced swap not yet due: iomfb_pace_fire() schedules the worker. */
	if (iomfb_pace_hold(dcp, transaction))
		return false;
	list_del(&transaction->link);
	dcp->iomfb.queued--;
	dcp->iomfb.active = transaction;
	WRITE_ONCE(dcp->iomfb.owner, current);
	dcp->iomfb.deadline = jiffies + msecs_to_jiffies(10000);
	mod_delayed_work(system_dfl_wq, &dcp->iomfb.timeout, msecs_to_jiffies(10000));
	transaction->start(dcp, transaction);
	WRITE_ONCE(dcp->iomfb.owner, NULL);
	iomfb_queue_advance(dcp);
	return true;
}

static void iomfb_queue_work(struct work_struct *work)
{
	struct apple_dcp *dcp = container_of(work, struct apple_dcp, iomfb.work);

	mutex_lock(&dcp->iomfb.lock);
	if (READ_ONCE(dcp->crashed) || dcp->iomfb.stopped)
		iomfb_discard_pending(dcp);
	else
		iomfb_start_next_locked(dcp);
	mutex_unlock(&dcp->iomfb.lock);
}

static void iomfb_queue_timeout(struct work_struct *work)
{
	struct apple_dcp *dcp = container_of(to_delayed_work(work),
					  struct apple_dcp, iomfb.timeout);

	mutex_lock(&dcp->iomfb.lock);
	if (dcp->iomfb.active && time_before(jiffies, dcp->iomfb.deadline)) {
		mod_delayed_work(system_dfl_wq, &dcp->iomfb.timeout,
				 dcp->iomfb.deadline - jiffies);
	} else if (dcp->iomfb.active) {
		WRITE_ONCE(dcp->crashed, true);
		dev_err(dcp->dev,
			"IOMFB transaction timed out: cmd=%u oob=%u present=%u accepted=%u swap=%u\n",
			dcp->ch_cmd.depth, dcp->ch_oobcmd.depth,
			dcp->present_state_h17p.pending, dcp->present_state_h17p.accepted,
			dcp->present_state_h17p.swap_id);
		if (dcp->ch_cmd.depth && dcp->ch_cmd.depth <= DCP_MAX_CALL_DEPTH) {
			const struct dcp_packet_header *h =
				&dcp->ch_cmd.header[dcp->ch_cmd.depth - 1];

			dev_err(dcp->dev, "pending IOMFB %c%c%c%c in=%u out=%u\n",
				h->tag[3], h->tag[2], h->tag[1], h->tag[0],
				h->in_len, h->out_len);
		}
		iomfb_discard_pending(dcp);
		schedule_work(&dcp->vblank_wq);
	}
	mutex_unlock(&dcp->iomfb.lock);
}

/*
 * Record the firmware's answer to the opaque-X property. H17P accepts it on
 * every panel, so a refusal there is fatal.
 *
 * On firmware 27 (0x4f, measured on the K114s at 27.2) a non-zero status
 * leaves the pipe as it was, with XRGB's X byte blended as alpha, until the next
 * power-on or firmware restart (REFUSED). A call that ends without a
 * status (the transport went away) is tried again (WAITING). Only the
 * send this answers moves the state: a restart in between has already put
 * it back to WAITING and wins.
 */
VISIBLE_IF_KUNIT void iomfb_opaque_x_complete(struct apple_dcp *dcp, void *out,
					      void *cookie)
{
	u32 status = out ? *(u32 *)out : ~0U;

	(void)cookie;

	if (dcp->fw_compat == DCP_FIRMWARE_V_27_0) {
		u32 id = iomfb_v27_opaque_x_id(dcp);
		int next = !out ? IOMFB_OPAQUE_X_WAITING :
			   status ? IOMFB_OPAQUE_X_REFUSED : IOMFB_OPAQUE_X_READY;

		if (atomic_cmpxchg(&dcp->iomfb.opaque_x_state,
				   IOMFB_OPAQUE_X_QUEUED, next) !=
		    IOMFB_OPAQUE_X_QUEUED)
			return;
		if (!out)
			dev_dbg(dcp->dev,
				"opaque X property %#x: no status, sent again later\n",
				id);
		else if (status)
			dev_warn(dcp->dev,
				 "opaque X property %#x refused: %#x; XRGB X stays alpha\n",
				 id, status);
		else
			/* Once per power-on: the line a hardware row looks for. */
			dev_info(dcp->dev, "opaque X property %#x set\n", id);
		return;
	}

	if (status) {
		dev_err(dcp->dev, "opaque X property failed: %u\n", status);
		WRITE_ONCE(dcp->crashed, true);
		schedule_work(&dcp->vblank_wq);
		return;
	}

	atomic_set(&dcp->iomfb.opaque_x_state, IOMFB_OPAQUE_X_READY);
}

static int dcp_push_context(struct apple_dcp *dcp, enum dcp_context_id context,
			    const struct dcp_method_entry *call, u32 in_len,
			    u32 out_len, void *data, dcp_callback_t cb,
			    void *cookie, bool unwind_on_err);

/*
 * A352 applyProperty(id, 0) through this firmware 27 build's method table.
 * A failed send is unwound from the channel (unwind_on_err): no reply and
 * no callback follow it.
 */
static int iomfb_v27_apply_opaque_x(struct apple_dcp *dcp,
				    dcp_callback_t callback, void *cookie)
{
	struct dcp_apply_property_h17p property = {
		.property = iomfb_v27_opaque_x_id(dcp),
		.value = 0,
	};

	return dcp_push_context(dcp, dcp_call_context(dcp, false),
				&dcp->v27_methods[dcpep_pipe_set_352],
				sizeof(property), sizeof(u32), &property,
				callback, cookie, true);
}

/* A send that did not go out is tried again, after the next present. */
static void iomfb_v27_opaque_x_send_failed(struct apple_dcp *dcp, int ret)
{
	dev_dbg(dcp->dev, "opaque X property send failed: %d, sent again later\n", ret);
	atomic_cmpxchg(&dcp->iomfb.opaque_x_state, IOMFB_OPAQUE_X_QUEUED,
		       IOMFB_OPAQUE_X_WAITING);
}

static void iomfb_opaque_x_start(struct apple_dcp *dcp,
				 struct iomfb_transaction *transaction)
{
	int ret;

	(void)transaction;
	if (dcp->fw_compat != DCP_FIRMWARE_V_27_0) {
		iomfb_apply_opaque_x_h17p(dcp, iomfb_opaque_x_complete, NULL);
		return;
	}
	ret = iomfb_v27_apply_opaque_x(dcp, iomfb_opaque_x_complete, NULL);
	if (ret)
		iomfb_v27_opaque_x_send_failed(dcp, ret);
}

static void iomfb_opaque_x_release(struct iomfb_transaction *transaction)
{
	kfree(container_of(transaction, struct iomfb_opaque_x_transaction,
			   transaction));
}

void iomfb_opaque_x_reset_h17p(struct apple_dcp *dcp)
{
	atomic_set(&dcp->iomfb.opaque_x_state, IOMFB_OPAQUE_X_WAITING);
}

/*
 * The firmware was restarted or the pipe powered on outside
 * iomfb_poweron() (warm restart, sleep wake, DPMS on the running
 * firmware): the property it had is gone, so it is sent again. A send
 * still out is left to its reply, which then no longer moves the state
 * (iomfb_opaque_x_complete()). Only firmware 27 panels that send the
 * property: H17P keeps its resend on iomfb_poweron() alone.
 */
void iomfb_opaque_x_restarted(struct apple_dcp *dcp)
{
	if (!iomfb_v27_opaque_x_id(dcp))
		return;
	iomfb_opaque_x_reset_h17p(dcp);
}

#if IS_ENABLED(CONFIG_KUNIT)
int iomfb_opaque_x_state(struct apple_dcp *dcp)
{
	return atomic_read(&dcp->iomfb.opaque_x_state);
}
#endif

static void iomfb_backlight_retry(struct work_struct *work)
{
	struct apple_dcp *dcp = container_of(to_delayed_work(work), struct apple_dcp,
					  iomfb.backlight_retry);

	if (!READ_ONCE(dcp->crashed) && !READ_ONCE(dcp->iomfb.stopped) &&
	    dcp_backlight_pending(dcp))
		schedule_work(&dcp->bl_update_wq);
}

/* A peer endpoint may finish a dependency while this endpoint has an active
 * transaction. Continue on its serialized owner, not by taking another
 * endpoint's IOMFB mutex from a receive callback. */
struct iomfb_callback {
	struct list_head link;
	dcp_callback_t callback;
	void *cookie;
	u8 data[];
};

int iomfb_queue_callback(struct apple_dcp *dcp, dcp_callback_t callback,
			 const void *data, size_t size, void *cookie)
{
	struct iomfb_callback *item;
	unsigned long flags;
	int ret = 0;

	/* This queue carries control replies and completion watermarks only. */
	if (!callback || size > 64 || (size && !data))
		return -EINVAL;
	item = kzalloc(struct_size(item, data, size), GFP_KERNEL);
	if (!item)
		return -ENOMEM;
	item->callback = callback;
	item->cookie = cookie;
	if (size)
		memcpy(item->data, data, size);
	spin_lock_irqsave(&dcp->iomfb.callback_lock, flags);
	if (READ_ONCE(dcp->iomfb.stopped) || READ_ONCE(dcp->crashed)) {
		ret = -ESHUTDOWN;
	} else if (dcp->iomfb.callback_count >= 64) {
		ret = -EBUSY;
	} else {
		list_add_tail(&item->link, &dcp->iomfb.callbacks);
		dcp->iomfb.callback_count++;
		/* Stop takes this lock before cancelling work, closing enqueue/stop. */
		queue_work(system_highpri_wq, &dcp->iomfb.callback_work);
	}
	spin_unlock_irqrestore(&dcp->iomfb.callback_lock, flags);
	if (ret)
		kfree(item);
	return ret;
}

static struct iomfb_callback *iomfb_pop_callback(struct apple_dcp *dcp)
{
	struct iomfb_callback *item = NULL;
	unsigned long flags;

	spin_lock_irqsave(&dcp->iomfb.callback_lock, flags);
	if (!list_empty(&dcp->iomfb.callbacks)) {
		item = list_first_entry(&dcp->iomfb.callbacks, struct iomfb_callback, link);
		list_del(&item->link);
		dcp->iomfb.callback_count--;
	}
	spin_unlock_irqrestore(&dcp->iomfb.callback_lock, flags);
	return item;
}

static void iomfb_callback_work(struct work_struct *work)
{
	struct apple_dcp *dcp = container_of(work, struct apple_dcp, iomfb.callback_work);
	struct iomfb_callback *item;

	mutex_lock(&dcp->iomfb.lock);
	while ((item = iomfb_pop_callback(dcp))) {
		if (!dcp->iomfb.stopped && !READ_ONCE(dcp->crashed)) {
			WRITE_ONCE(dcp->iomfb.owner, current);
			item->callback(dcp, item->data, item->cookie);
			WRITE_ONCE(dcp->iomfb.owner, NULL);
		}
		kfree(item);
	}
	iomfb_queue_advance(dcp);
	mutex_unlock(&dcp->iomfb.lock);
}

static void iomfb_edr_tick(struct work_struct *work);
static void iomfb_v27_idle_tx_release(struct iomfb_transaction *transaction);
static int dcp_push_context(struct apple_dcp *dcp, enum dcp_context_id context,
			    const struct dcp_method_entry *call, u32 in_len,
			    u32 out_len, void *data, dcp_callback_t cb,
			    void *cookie, bool unwind_on_err);

void iomfb_queue_init(struct apple_dcp *dcp)
{
	mutex_init(&dcp->iomfb.lock);
	INIT_LIST_HEAD(&dcp->iomfb.pending);
	INIT_LIST_HEAD(&dcp->iomfb.dropped);
	INIT_WORK(&dcp->iomfb.work, iomfb_queue_work);
	spin_lock_init(&dcp->iomfb.callback_lock);
	INIT_LIST_HEAD(&dcp->iomfb.callbacks);
	INIT_WORK(&dcp->iomfb.callback_work, iomfb_callback_work);
	INIT_DELAYED_WORK(&dcp->iomfb.timeout, iomfb_queue_timeout);
	INIT_DELAYED_WORK(&dcp->iomfb.backlight_retry, iomfb_backlight_retry);
	INIT_DELAYED_WORK(&dcp->iomfb.edr_tick, iomfb_edr_tick);
	init_waitqueue_head(&dcp->channels_idle_wq);
	spin_lock_init(&dcp->v27_idle_lock);
	INIT_DELAYED_WORK(&dcp->v27_idle_cache_work, iomfb_v27_idle_cache_work);
	hrtimer_setup(&dcp->iomfb.pace_timer, iomfb_pace_fire, CLOCK_MONOTONIC,
		      HRTIMER_MODE_ABS);
	atomic_set(&dcp->iomfb.opaque_x_state, IOMFB_OPAQUE_X_WAITING);
}

/*
 * For firmware stopped cold and started again: the calls and the transaction the old
 * one never answered went with it, and would hold the channels and the queue forever.
 */
void iomfb_reset_transport(struct apple_dcp *dcp)
{
	struct iomfb_transaction *transaction;

	if (!iomfb_uses_queue(dcp))
		return;

	cancel_delayed_work_sync(&dcp->iomfb.timeout);
	mutex_lock(&dcp->iomfb.lock);
	transaction = dcp->iomfb.active;
	dcp->iomfb.active = NULL;
	if (transaction) {
		if (transaction->brightness_only)
			dcp->iomfb.backlight_queued = false;
		transaction->release(transaction);
	}
	iomfb_discard_pending(dcp);
	dcp->ch_cmd.depth = 0;
	dcp->ch_oobcmd.depth = 0;
	dcp->ch_cb.depth = 0;
	dcp->ch_oobcb.depth = 0;
	dcp->ch_async.depth = 0;
	dcp->ch_oobasync.depth = 0;
	/* Frames discarded here never send their callback replies. */
	memset(dcp->ch_cb.cb_reply, 0, sizeof(dcp->ch_cb.cb_reply));
	memset(dcp->ch_oobcb.cb_reply, 0, sizeof(dcp->ch_oobcb.cb_reply));
	memset(dcp->ch_async.cb_reply, 0, sizeof(dcp->ch_async.cb_reply));
	memset(dcp->ch_oobasync.cb_reply, 0, sizeof(dcp->ch_oobasync.cb_reply));
	dcp->present_state_h17p.pending = false;
	dcp->present_state_h17p.accepted = false;
	mutex_unlock(&dcp->iomfb.lock);
	iomfb_v27_idle_cache_reset(dcp);
	iomfb_opaque_x_restarted(dcp);
	iomfb_channels_idle_wake(dcp);
}

/*
 * The call stacks of a firmware without the queue, emptied before it starts again, with its
 * mailbox off. A call the last session left unanswered would stay on its channel: every
 * command after it then goes out on the callback context (dcp_call_context()), and an ack
 * can be paired with a slot whose record is gone. Its callback is not run, as that may send
 * the next call of a sequence: what waited for it has timed out, and its cookie is not
 * released.
 */
void iomfb_channels_reset(struct apple_dcp *dcp)
{
	struct dcp_channel *channels[] = {
		&dcp->ch_cmd, &dcp->ch_oobcmd, &dcp->ch_cb,
		&dcp->ch_oobcb, &dcp->ch_async, &dcp->ch_oobasync,
	};
	unsigned int i, dropped = 0;

	if (iomfb_uses_queue(dcp))
		return;

	for (i = 0; i < ARRAY_SIZE(channels); i++) {
		struct dcp_channel *ch = channels[i];

		dropped += ch->depth;
		memset(ch->callbacks, 0, sizeof(ch->callbacks));
		memset(ch->cookies, 0, sizeof(ch->cookies));
		memset(ch->output, 0, sizeof(ch->output));
		WRITE_ONCE(ch->depth, 0);
		ch->warned_busy = false;
	}
	if (dropped)
		dev_warn(dcp->dev, "%u calls the firmware never answered dropped at its restart\n",
			 dropped);
}

void iomfb_queue_stop(struct apple_dcp *dcp)
{
	struct iomfb_callback *item;
	unsigned long flags;

	if (!iomfb_uses_queue(dcp))
		return;

	mutex_lock(&dcp->iomfb.lock);
	spin_lock_irqsave(&dcp->iomfb.callback_lock, flags);
	WRITE_ONCE(dcp->iomfb.stopped, true);
	spin_unlock_irqrestore(&dcp->iomfb.callback_lock, flags);
	iomfb_discard_pending(dcp);
	mutex_unlock(&dcp->iomfb.lock);
	hrtimer_cancel(&dcp->iomfb.pace_timer);
	cancel_work_sync(&dcp->iomfb.work);
	cancel_work_sync(&dcp->iomfb.callback_work);
	while ((item = iomfb_pop_callback(dcp)))
		kfree(item);
	cancel_delayed_work_sync(&dcp->iomfb.timeout);
	cancel_delayed_work_sync(&dcp->iomfb.backlight_retry);
	cancel_delayed_work_sync(&dcp->iomfb.edr_tick);
	iomfb_v27_idle_cache_cancel(dcp);
	/*
	 * Reply delivery is fenced (iomfb.stopped is set and all queue/callback
	 * workers are drained), so release an active idle-cache transaction
	 * here to drop any uncommitted session retention and clear in-flight.
	 */
	mutex_lock(&dcp->iomfb.lock);
	if (dcp->iomfb.active &&
	    dcp->iomfb.active->release == iomfb_v27_idle_tx_release) {
		struct iomfb_transaction *active = dcp->iomfb.active;

		dcp->iomfb.active = NULL;
		iomfb_v27_idle_tx_release(active);
	}
	mutex_unlock(&dcp->iomfb.lock);
}

#define IOMFB_POLL_MIN_US	100
#define IOMFB_POLL_MAX_US	2000

static unsigned int iomfb_poll_sleep(unsigned int delay_us)
{
	usleep_range(delay_us, delay_us * 2);
	return min_t(unsigned int, delay_us * 2, IOMFB_POLL_MAX_US);
}

/*
 * Wait until every queued transaction, including a present's completion, has
 * finished.  A stopped or crashed queue has nothing left to deliver.
 */
bool iomfb_queue_drain(struct apple_dcp *dcp, unsigned long timeout)
{
	unsigned long deadline = jiffies + timeout;
	unsigned int delay_us = IOMFB_POLL_MIN_US;
	bool idle;

	if (!iomfb_uses_queue(dcp))
		return true;

	for (;;) {
		mutex_lock(&dcp->iomfb.lock);
		idle = READ_ONCE(dcp->crashed) || dcp->iomfb.stopped ||
		       (!dcp->iomfb.active && list_empty(&dcp->iomfb.pending) &&
			!dcp->present_state_h17p.pending && !READ_ONCE(dcp->iomfb.callback_count));
		mutex_unlock(&dcp->iomfb.lock);
		if (idle)
			return true;
		if (time_after(jiffies, deadline))
			return false;
		delay_us = iomfb_poll_sleep(delay_us);
	}
}

/* Admission is independent of transport: replies and control RPCs remain live. */
void iomfb_pause_presentation(struct apple_dcp *dcp, bool pause)
{
	guard(mutex)(&dcp->iomfb.lock);
	dcp->iomfb.presentation_paused = pause;
	if (!pause && dcp->external_hotplug_pending) {
		unsigned int action;

		dcp->external_hotplug_pending = false;
		action = dcp_mode_hotplug(&dcp->mode_state, dcp->external_hotplug_connected,
					  dcp->connector ? &dcp->connector->connected : NULL);
		dcp_handle_hotplug_actions(dcp, action);
	}
}

/*
 * Pause presentation independently of sleep/DPMS presentation_paused while a
 * firmware-27 paired stop or modeset quiesces both engines.
 */
void iomfb_pause_peer(struct apple_dcp *dcp, bool pause)
{
	guard(mutex)(&dcp->iomfb.lock);
	WRITE_ONCE(dcp->iomfb.peer_paused, pause);
}

/*
 * What a queue that did not settle waits for, for the refusal it causes. The
 * channel depths, ACKs and callbacks change outside the IOMFB lock: they are
 * samples from the settle's last pass.
 */
static void iomfb_queue_report_locked(struct apple_dcp *dcp)
{
	lockdep_assert_held(&dcp->iomfb.lock);
	dev_info_ratelimited(dcp->dev,
			     "IOMFB queue not settled: active %d, queued %u, pending %d, present %d/%d swap %u; sampled: channels cmd %u oobcmd %u cb %u oobcb %u async %u oobasync %u, acks %d, callbacks %u\n",
			     !!dcp->iomfb.active, dcp->iomfb.queued, !list_empty(&dcp->iomfb.pending),
			     dcp->present_state_h17p.pending, dcp->present_state_h17p.accepted,
			     dcp->present_state_h17p.swap_id, READ_ONCE(dcp->ch_cmd.depth),
			     READ_ONCE(dcp->ch_oobcmd.depth), READ_ONCE(dcp->ch_cb.depth),
			     READ_ONCE(dcp->ch_oobcb.depth), READ_ONCE(dcp->ch_async.depth),
			     READ_ONCE(dcp->ch_oobasync.depth), atomic_read(&dcp->pending_acks),
			     READ_ONCE(dcp->iomfb.callback_count));
}

/* A dead transport is not proof that DMA or a pending present has stopped. */
int iomfb_queue_settle(struct apple_dcp *dcp, unsigned long timeout)
{
	unsigned long deadline = jiffies + timeout;
	unsigned int delay_us = IOMFB_POLL_MIN_US;
	bool idle, expired;

	for (;;) {
		mutex_lock(&dcp->iomfb.lock);
		if (READ_ONCE(dcp->crashed) || dcp->iomfb.stopped) {
			mutex_unlock(&dcp->iomfb.lock);
			return -EIO;
		}
		idle = !dcp->iomfb.active && !dcp->iomfb.queued &&
		       list_empty(&dcp->iomfb.pending) &&
		       !dcp->present_state_h17p.pending && iomfb_channels_idle(dcp) &&
		       ((!READ_ONCE(dcp->sleep_v27_closed) && !dcp->iomfb.peer_paused) ||
			!READ_ONCE(dcp->iomfb.callback_count));
		expired = !idle && time_after_eq(jiffies, deadline);
		if (expired)
			iomfb_queue_report_locked(dcp);
		mutex_unlock(&dcp->iomfb.lock);
		if (idle)
			return 0;
		if (expired)
			return -ETIMEDOUT;
		delay_us = iomfb_poll_sleep(delay_us);
	}
}

static void iomfb_v27_sleep_start(struct apple_dcp *dcp,
				  struct iomfb_transaction *transaction);

/*
 * With @direct the caller may sleep and holds no lock the start can wait on:
 * a transaction that finds the queue empty and idle starts in the caller,
 * without the round trip through the queue's worker.
 */
static int iomfb_queue_admit(struct apple_dcp *dcp, struct iomfb_transaction *transaction,
			     bool direct)
{
	int ret = 0;

	mutex_lock(&dcp->iomfb.lock);
	if (READ_ONCE(dcp->crashed) || dcp->iomfb.stopped) {
		ret = -EIO;
	} else if (READ_ONCE(dcp->sleep_v27_closed) &&
		   transaction->start != iomfb_v27_sleep_start) {
		ret = -EBUSY;
	} else if (transaction->presentation &&
		   (dcp->iomfb.presentation_paused || dcp->iomfb.peer_paused)) {
		ret = -EAGAIN;
	} else if (transaction->brightness_only && dcp->iomfb.backlight_queued) {
		ret = -EALREADY;
	} else if (dcp->iomfb.queued >= 32) {
		ret = -EBUSY;
	} else {
		direct = direct && list_empty(&dcp->iomfb.pending);
		if (transaction->brightness_only)
			dcp->iomfb.backlight_queued = true;
		dcp->iomfb.queued++;
		list_add_tail(&transaction->link, &dcp->iomfb.pending);
		/* The worker of the commit tail's priority (apple_iomfb_wq()). */
		if (!direct || !iomfb_start_next_locked(dcp))
			queue_work(apple_iomfb_wq(), &dcp->iomfb.work);
	}
	mutex_unlock(&dcp->iomfb.lock);
	return ret;
}

int iomfb_queue(struct apple_dcp *dcp, struct iomfb_transaction *transaction)
{
	return iomfb_queue_admit(dcp, transaction, false);
}

/* Firmware 27 sleep RPCs have no callback chain after a timed-out wait. The queue
 * owns one reference until actual completion or teardown; the waiter owns one.
 * No stack completion and no resetting stacks/rings on timeout.
 */
struct iomfb_v27_sleep_rpc {
	struct iomfb_transaction transaction;
	struct kref ref;
	struct completion done;
	struct dcp_method_entry method;
	u8 data[16];
	u32 input, output, status, power_state;
	bool oob, flags_form, any_reply, inout, a442;
	u8 a442_key;	/* an external processor's A442 rides this call, with this key */
};

static void iomfb_v27_sleep_free(struct kref *ref)
{
	kfree(container_of(ref, struct iomfb_v27_sleep_rpc, ref));
}

static void iomfb_v27_sleep_release(struct iomfb_transaction *transaction)
{
	struct iomfb_v27_sleep_rpc *rpc = container_of(transaction,
		struct iomfb_v27_sleep_rpc, transaction);

	kref_put(&rpc->ref, iomfb_v27_sleep_free);
}

static void iomfb_v27_sleep_done(struct apple_dcp *dcp, void *out, void *cookie)
{
	struct iomfb_v27_sleep_rpc *rpc = cookie;

	rpc->status = rpc->any_reply ? 0 :
		      rpc->output ? (out ? get_unaligned_le32(out + 4) : ~0U) : 0;
	/* With the sleep's flags the reply's first word is not the state. */
	if (rpc->output && !rpc->status && !rpc->flags_form) {
		if (get_unaligned_le32(out) != rpc->power_state)
			rpc->status = ~0U;
	}
	complete(&rpc->done);
}

static void iomfb_v27_a442_done(struct apple_dcp *dcp, void *out, void *cookie)
{
}

static void iomfb_v27_sleep_start(struct apple_dcp *dcp,
				  struct iomfb_transaction *transaction)
{
	struct iomfb_v27_sleep_rpc *rpc = container_of(transaction,
		struct iomfb_v27_sleep_rpc, transaction);

	if (rpc->inout)
		dcp->push_out_prefill = rpc->data;
	dcp_push(dcp, rpc->oob, &rpc->method, rpc->input, rpc->output,
		 rpc->data, iomfb_v27_sleep_done, rpc);
	dcp->push_out_prefill = NULL;
	if ((rpc->a442 || rpc->a442_key) && !rpc->oob) {
		struct dcp_method_entry a442 = { .name = "v27_a442" };
		u8 in[92];

		if (iomfb_v27_tag(dcp->v27_methods, "A442", a442.tag)) {
			dev_warn_once(dcp->dev, "skipping v27 wake A442: unmapped method tag\n");
			return;
		}

		memset(in, 0xaa, sizeof(in));
		memset(in, 0, 16);
		in[8] = rpc->a442_key ?: 0x41;
		/* An external processor's wake: no indexes, and the block's size word. */
		if (rpc->a442_key) {
			memset(in + 80, 0, 12);
			in[84] = 0x20;
		} else if (iomfb_v27_methods_renumbered(dcp->v27_methods)) {
			/* 27.2 reads the filler as an index count and a block size. */
			memset(in + 16, 0, sizeof(in) - 16);
		}
		dcp_push(dcp, true, &a442, sizeof(in), 4100, in, iomfb_v27_a442_done, NULL);
	}
}

/*
 * The sleep RPCs' argument bytes, from the DT: A484's eight after the power state, or A500's
 * four for the sleep followed by its four for the wake.
 */
#define IOMFB_V27_SLEEP_ARGS	8

static int iomfb_v27_sleep_args(struct apple_dcp *dcp, bool a500, u8 *args)
{
	return of_property_read_u8_array(dcp->dev->of_node,
					 a500 ? "apple,sleep-a500-args" : "apple,sleep-power-args",
					 args, IOMFB_V27_SLEEP_ARGS);
}

/* Whether the DT gives both sleep RPCs' arguments; without them neither is sent. */
bool iomfb_v27_sleep_described(struct apple_dcp *dcp)
{
	u8 args[IOMFB_V27_SLEEP_ARGS];

	return !iomfb_v27_sleep_args(dcp, false, args) &&
	       !iomfb_v27_sleep_args(dcp, true, args);
}

/*
 * The display's own power state around the sleep, from the DT: the eight bytes after the
 * power state in A484's plain form, which moves that state without the sleep's hard one; or
 * the display stage's arguments made before it, A414's eight followed by A487's four.
 */
int iomfb_v27_display_args(struct apple_dcp *dcp, bool stage, u8 *args)
{
	return of_property_read_u8_array(dcp->dev->of_node,
					 stage ? "apple,sleep-display-stage-args" :
						 "apple,sleep-display-power-args",
					 args, stage ? IOMFB_V27_STAGE_ARGS : IOMFB_V27_SLEEP_ARGS);
}

/* Whether the DT gives both; without them the display's own power state is left alone. */
bool iomfb_v27_display_described(struct apple_dcp *dcp)
{
	u8 args[IOMFB_V27_STAGE_ARGS];

	return !iomfb_v27_display_args(dcp, false, args) &&
	       !iomfb_v27_display_args(dcp, true, args);
}

/*
 * macOS sends every A484 of a V27 sleep and wake, both forms, on the command context, and its
 * power-on callbacks come back on the callback context.
 */
static bool v27_sleep_power_oob;
module_param(v27_sleep_power_oob, bool, 0644);
MODULE_PARM_DESC(v27_sleep_power_oob, "V27 sleep: the power state calls on the out-of-band context (0, default: the command context)");

/* macOS's A442 (key 0x41) on the out-of-band context alongside the display's power-on. */
static bool v27_a442 = true;
module_param(v27_a442, bool, 0644);
MODULE_PARM_DESC(v27_a442, "Firmware 27 wake: macOS's out-of-band A442 alongside the plain A484(1)");

static int iomfb_v27_rpc(struct apple_dcp *dcp, bool a500, bool on, bool flags);

int iomfb_v27_sleep_rpc(struct apple_dcp *dcp, bool a500, bool on)
{
	KUNIT_STATIC_STUB_REDIRECT(iomfb_v27_sleep_rpc, dcp, a500, on);

	return iomfb_v27_rpc(dcp, a500, on, true);
}

/* A484's plain form: the display's own (soft) power state, off and on. */
int iomfb_v27_sleep_plain(struct apple_dcp *dcp, bool on)
{
	return iomfb_v27_rpc(dcp, false, on, false);
}

static int iomfb_v27_rpc(struct apple_dcp *dcp, bool a500, bool on, bool flags)
{
	struct dcp_method_entry method = {
		.name = a500 ? "v27_sleep_500" : "v27_sleep_power",
	};
	struct iomfb_v27_sleep_rpc *rpc;
	u8 args[IOMFB_V27_SLEEP_ARGS];
	int ret;

	if (!IS_ENABLED(CONFIG_APPLE_SOC_SLEEP) ||
	    dcp->fw_compat != DCP_FIRMWARE_V_27_0 ||
	    dcp->hw.iomfb_method_profile == DCP_IOMFB_METHODS_H17G ||
	    (a500 || flags ? iomfb_v27_sleep_args(dcp, a500, args) :
			     iomfb_v27_display_args(dcp, false, args)))
		return -EOPNOTSUPP;
	ret = iomfb_v27_tag(dcp->v27_methods, a500 ? "A500" : "A484", method.tag);
	if (ret)
		return ret;
	rpc = kzalloc_obj(*rpc);
	if (!rpc)
		return -ENOMEM;
	kref_init(&rpc->ref);
	init_completion(&rpc->done);
	rpc->status = ~0U;
	rpc->transaction.start = iomfb_v27_sleep_start;
	rpc->transaction.release = iomfb_v27_sleep_release;
	rpc->method = method;
	/*
	 * Off, before each DCP's and DCPEXT's sleep idle: A484 with the sleep's flags, then
	 * A500's sleep form. On, after the wake: A500's wake form, then A484 with the flags.
	 */
	if (a500) {
		rpc->input = 4;
		memcpy(rpc->data, args + (on ? 4 : 0), 4);
	} else {
		rpc->input = 16;
		rpc->output = sizeof(struct dcp_set_power_state_resp);
		rpc->oob = READ_ONCE(v27_sleep_power_oob);
		rpc->power_state = on;
		rpc->a442 = on && !flags && READ_ONCE(v27_a442);
		put_unaligned_le64(on, rpc->data);
		/*
		 * The firmware keeps a hard and a soft power state, and the flags move the hard one,
		 * so both directions carry them; the plain form moves the soft one. The plain form
		 * after a flagged off answers ok and changes nothing: the panel stays dark and the
		 * next swap times out.
		 */
		memcpy(rpc->data + 8, args, sizeof(args));
		rpc->flags_form = flags;
	}
	kref_get(&rpc->ref);
	ret = iomfb_queue(dcp, &rpc->transaction);
	if (ret)
		iomfb_v27_sleep_release(&rpc->transaction);
	else if (!wait_for_completion_timeout(&rpc->done, msecs_to_jiffies(1000)))
		ret = -ETIMEDOUT;
	else if (rpc->status)
		ret = -EREMOTEIO;
	else if (rpc->output) {
		WRITE_ONCE(dcp->pipe_enabled_h17p, !!rpc->power_state);
		if (!rpc->power_state)
			iomfb_edr_poweroff_v27(dcp);
	}
	kref_put(&rpc->ref, iomfb_v27_sleep_free);
	return ret;
}

static int iomfb_v27_call(struct apple_dcp *dcp, const char *tag, const void *in,
			  u32 in_len, u32 out_len, bool inout, u8 a442_key);

/* One call of the display stage around a V27 sleep, by tag; any reply is accepted. */
int iomfb_v27_sleep_call(struct apple_dcp *dcp, const char *tag, const void *in,
			 u32 in_len, u32 out_len)
{
	KUNIT_STATIC_STUB_REDIRECT(iomfb_v27_sleep_call, dcp, tag, in, in_len, out_len);

	return iomfb_v27_call(dcp, tag, in, in_len, out_len, false, 0);
}

/*
 * A call without input, and macOS's A442 with @key on the out-of-band context right behind
 * it, before the call's answer: an external processor's wake sends A489 so.
 * A442's own answer is not waited for.
 */
int iomfb_v27_sleep_call_a442(struct apple_dcp *dcp, const char *tag, u32 out_len, u8 key)
{
	KUNIT_STATIC_STUB_REDIRECT(iomfb_v27_sleep_call_a442, dcp, tag, out_len, key);

	return iomfb_v27_call(dcp, tag, NULL, 0, out_len, false, key);
}

/*
 * A115, an in/out word: 0 after the sleep's flags-form A484(0), 1 after the wake's flags-form
 * A484(1), as macOS.
 */
int iomfb_v27_sleep_a115(struct apple_dcp *dcp, bool awake)
{
	u32 v = awake;

	KUNIT_STATIC_STUB_REDIRECT(iomfb_v27_sleep_a115, dcp, awake);

	return iomfb_v27_call(dcp, "A115", &v, 0, sizeof(v), true, 0);
}

static int iomfb_v27_call(struct apple_dcp *dcp, const char *tag, const void *in,
			  u32 in_len, u32 out_len, bool inout, u8 a442_key)
{
	struct dcp_method_entry method = { .name = "v27_display_stage" };
	struct iomfb_v27_sleep_rpc *rpc;
	int ret;

	if (!IS_ENABLED(CONFIG_APPLE_SOC_SLEEP) ||
	    dcp->fw_compat != DCP_FIRMWARE_V_27_0 || in_len > sizeof(rpc->data) ||
	    (inout && out_len > sizeof(rpc->data)))
		return -EOPNOTSUPP;
	ret = iomfb_v27_tag(dcp->v27_methods, tag, method.tag);
	if (ret)
		return ret;
	rpc = kzalloc_obj(*rpc);
	if (!rpc)
		return -ENOMEM;
	kref_init(&rpc->ref);
	init_completion(&rpc->done);
	rpc->status = ~0U;
	rpc->any_reply = true;
	rpc->transaction.start = iomfb_v27_sleep_start;
	rpc->transaction.release = iomfb_v27_sleep_release;
	rpc->method = method;
	rpc->input = in_len;
	rpc->output = out_len;
	rpc->inout = inout;
	rpc->a442_key = a442_key;
	if (in)
		memcpy(rpc->data, in, inout ? out_len : in_len);
	kref_get(&rpc->ref);
	ret = iomfb_queue(dcp, &rpc->transaction);
	if (ret)
		iomfb_v27_sleep_release(&rpc->transaction);
	else if (!wait_for_completion_timeout(&rpc->done, msecs_to_jiffies(1000)))
		ret = -ETIMEDOUT;
	kref_put(&rpc->ref, iomfb_v27_sleep_free);
	return ret;
}

#define DCP_V27_IDLE_CACHING_METHOD		138
#define DCP_V27_IDLE_CACHING_METHOD_REPLAY	2
#define DCP_V27_SWAP_INTENT_IDLE_CACHE		8
#define DCP_V27_IDLE_SURFACE_ID			2
#define DCP_V27_IDLE_CACHE_DELAY_MS		1000U
#define DCP_V27_IDLE_CACHE_RETRY_MS		10000U
#define DCP_V27_TIMEBASE_HZ			24000000U

struct iomfb_v27_idle_tx {
	struct iomfb_transaction transaction;
	struct apple_dcp *dcp;
	struct dcp_session_ref *pending_session;
	struct drm_framebuffer *blm_fb;
	struct dcp_surface surf;
	struct dcp_rect src_rect;
	struct dcp_rect dst_rect;
	dma_addr_t dma_addr;
	u64 gen;
	u64 release_seq;
	bool had_dma_pin;
	bool negotiate_only;
	bool blm_settle;
	bool requeue;
};

static unsigned int iomfb_v27_blm_step_ms(const struct apple_dcp *dcp)
{
	u32 hz = dcp->v27_blm_hz ?: READ_ONCE(dcp->boot_rate);

	if (!hz)
		return 17;
	return max_t(unsigned int, DIV_ROUND_UP(1000U, hz), 1U);
}

static u64 iomfb_v27_swap_time(void)
{
#ifdef CONFIG_ARM_ARCH_TIMER
	u64 now = arch_timer_read_counter();
	u32 rate = arch_timer_get_cntfrq();

	if (rate && rate != DCP_V27_TIMEBASE_HZ)
		return mul_u64_u32_div(now, DCP_V27_TIMEBASE_HZ, rate);
	return now;
#else
	return mul_u64_u32_div(ktime_get_ns(), DCP_V27_TIMEBASE_HZ, NSEC_PER_SEC);
#endif
}

static u64 iomfb_v27_swap_prev_time(u64 now, u64 prev)
{
	if (!prev || prev > now || now - prev > DCP_V27_TIMEBASE_HZ)
		return now;
	return prev;
}

static bool iomfb_v27_idle_surface_span(const struct dcp_surface *surf,
					size_t *out_span)
{
	u64 max_end, end;
	u32 i, planes;

	if (!surf->buf_size || !surf->width || !surf->height || !surf->stride)
		return false;
	if (surf->plane_cnt > DCP_SURF_MAX_PLANES ||
	    surf->plane_cnt2 > DCP_SURF_MAX_PLANES)
		return false;
	/*
	 * A surface spans stride * height bytes when its stride is a pixel
	 * row, as for linear surfaces and for RGB and NV12 Interchange. A
	 * compressed p420 surface, dense 10-bit Interchange, gives DCP the
	 * stride of a row of tiles instead, so stride * height overstates
	 * it by the tile height. Bound that one by buf_size, the extent of
	 * its tiles and metadata that the plane check bounded, and by its
	 * plane and compression extents below.
	 */
	max_end = surf->buf_size;
	if (!surf->has_compr_info ||
	    (surf->format != DCP_FORMAT_P420 &&
	     surf->format != DCP_FORMAT_PF20)) {
		if (check_mul_overflow((u64)surf->stride, (u64)surf->height,
				       &end) ||
		    check_add_overflow((u64)surf->offset, end, &end))
			return false;
		max_end = max(max_end, end);
	}

	planes = max(surf->plane_cnt, surf->plane_cnt2);
	if (surf->has_planes) {
		for (i = 0; i < planes; i++) {
			const struct dcp_plane_info *p = &surf->planes[i];
			u64 pspan;

			if (!p->size)
				return false;
			if (check_add_overflow((u64)p->offset, (u64)p->size,
					       &pspan))
				return false;
			max_end = max(max_end, pspan);
		}
	}
	if (surf->has_compr_info) {
		for (i = 0; i < planes; i++) {
			const struct dcp_compression_info *c =
				&surf->compression_info[i];
			u64 cend;

			if (c->meta_bytes) {
				if (check_add_overflow((u64)c->metadata_offset,
						       (u64)c->meta_bytes, &cend))
					return false;
				max_end = max(max_end, cend);
			}
			if (c->tiles_w && c->tiles_h && c->tile_bytes) {
				u64 tiles;

				if (check_mul_overflow((u64)c->tiles_w,
						       (u64)c->tiles_h, &tiles) ||
				    check_mul_overflow(tiles, (u64)c->tile_bytes,
						       &cend) ||
				    check_add_overflow((u64)c->data_offset,
						       cend, &cend))
					return false;
				max_end = max(max_end, cend);
			}
		}
	}
	if (!max_end || max_end > SIZE_MAX - PAGE_SIZE)
		return false;
	if (out_span)
		*out_span = PAGE_ALIGN((size_t)max_end);
	return true;
}

bool iomfb_v27_idle_cache_fb_eligible(const struct drm_framebuffer *fb)
{
	if (!fb)
		return false;
	if (fb->funcs && fb->funcs->dirty)
		return true;
	return fb->funcs != &apple_drm_client_fb_funcs;
}

bool iomfb_v27_idle_cache_geom_eligible(const struct drm_crtc_state *crtc_state,
					const struct dcp_rect *src_rect,
					const struct dcp_rect *dst_rect)
{
	const struct drm_display_mode *phys;

	if (!crtc_state || !src_rect || !dst_rect)
		return false;
	phys = dcp_crtc_phys_mode(crtc_state);
	if (!phys->hdisplay || !phys->vdisplay)
		return false;
	return crtc_state->mode.hdisplay == phys->hdisplay &&
	       crtc_state->mode.vdisplay == phys->vdisplay &&
	       src_rect->w && src_rect->h &&
	       src_rect->w == dst_rect->w &&
	       src_rect->h == dst_rect->h;
}

void iomfb_v27_idle_cache_kick(struct apple_dcp *dcp)
{
	unsigned long delay = msecs_to_jiffies(DCP_V27_IDLE_CACHE_DELAY_MS);
	unsigned long flags;

	if (!dcp_v27_idle_cache_supported(dcp) ||
	    READ_ONCE(dcp->v27_idle_unavailable))
		return;
	spin_lock_irqsave(&dcp->v27_idle_lock, flags);
	dcp->v27_idle_gen++;
	dcp->v27_idle_pending_valid = false;
	dcp->v27_idle_deadline = jiffies + delay;
	if (!dcp->v27_idle_closed && dcp->v27_idle_template_valid)
		mod_delayed_work(system_dfl_wq, &dcp->v27_idle_cache_work,
				 delay);
	spin_unlock_irqrestore(&dcp->v27_idle_lock, flags);
}

void iomfb_v27_idle_cache_retry(struct apple_dcp *dcp)
{
	unsigned long flags;

	if (!dcp_v27_idle_cache_supported(dcp) ||
	    READ_ONCE(dcp->v27_idle_unavailable))
		return;
	spin_lock_irqsave(&dcp->v27_idle_lock, flags);
	if (!dcp->v27_idle_closed && dcp->v27_idle_template_valid)
		queue_delayed_work(system_dfl_wq, &dcp->v27_idle_cache_work,
				   msecs_to_jiffies(DCP_V27_IDLE_CACHE_RETRY_MS));
	spin_unlock_irqrestore(&dcp->v27_idle_lock, flags);
}

void iomfb_v27_idle_cache_on_present(struct apple_dcp *dcp,
				     const struct dcp_surface *surf,
				     const struct dcp_rect *src_rect,
				     const struct dcp_rect *dst_rect,
				     bool valid)
{
	unsigned long flags;
	bool armed;

	if (!dcp_v27_idle_cache_supported(dcp))
		return;
	spin_lock_irqsave(&dcp->v27_idle_lock, flags);
	dcp->v27_idle_gen++;
	dcp->v27_idle_closed = false;
	dcp->v27_idle_template_valid = false;
	armed = valid && iomfb_v27_idle_surface_span(surf, NULL);
	if (armed) {
		dcp->v27_idle_pending_surf = *surf;
		dcp->v27_idle_pending_src = *src_rect;
		dcp->v27_idle_pending_dst = *dst_rect;
		dcp->v27_idle_pending_valid = true;
	} else {
		dcp->v27_idle_pending_valid = false;
	}
	spin_unlock_irqrestore(&dcp->v27_idle_lock, flags);
	if (!armed)
		cancel_delayed_work(&dcp->v27_idle_cache_work);
}

void iomfb_v27_idle_cache_on_displayed(struct apple_dcp *dcp)
{
	unsigned long delay = msecs_to_jiffies(DCP_V27_IDLE_CACHE_DELAY_MS);
	unsigned long flags;

	if (!dcp_v27_idle_cache_supported(dcp))
		return;
	spin_lock_irqsave(&dcp->v27_idle_lock, flags);
	if (!dcp->v27_idle_closed && dcp->v27_idle_pending_valid) {
		dcp->v27_idle_template_surf = dcp->v27_idle_pending_surf;
		dcp->v27_idle_src_rect = dcp->v27_idle_pending_src;
		dcp->v27_idle_dst_rect = dcp->v27_idle_pending_dst;
		dcp->v27_idle_pending_valid = false;
		dcp->v27_idle_template_valid = true;
		dcp->v27_idle_gen++;
		dcp->v27_idle_deadline = jiffies + delay;
		if (!READ_ONCE(dcp->v27_idle_unavailable))
			mod_delayed_work(system_dfl_wq, &dcp->v27_idle_cache_work,
					 delay);
	}
	spin_unlock_irqrestore(&dcp->v27_idle_lock, flags);
}

/*
 * Each slot owns a reference, even if two slots point at the same fb.
 * Detach under v27_idle_lock and put after unlocking. A submitted swap
 * owns its reference independently until completion, abort or reset.
 */
struct iomfb_v27_blm_refs {
	struct drm_framebuffer *pending;
	struct drm_framebuffer *active;
	struct drm_framebuffer *inflight;
};

static void iomfb_v27_blm_detach_locked(struct apple_dcp *dcp,
					struct iomfb_v27_blm_refs *refs)
{
	lockdep_assert_held(&dcp->v27_idle_lock);

	refs->pending = dcp->v27_blm_pending_fb;
	refs->active = dcp->v27_blm_fb;
	dcp->v27_blm_pending_fb = NULL;
	dcp->v27_blm_fb = NULL;
	dcp->v27_blm_pending_iova = 0;
	dcp->v27_blm_iova = 0;
	dcp->v27_blm_pending_valid = false;
	dcp->v27_blm_valid = false;
	dcp->v27_blm_rem = 0;
}

static void iomfb_v27_blm_put_refs(const struct iomfb_v27_blm_refs *refs)
{
	if (refs->pending)
		drm_framebuffer_put(refs->pending);
	if (refs->active)
		drm_framebuffer_put(refs->active);
	if (refs->inflight)
		drm_framebuffer_put(refs->inflight);
}

void iomfb_v27_blm_on_present(struct apple_dcp *dcp,
			      struct drm_framebuffer *fb,
			      dma_addr_t iova,
			      const struct dcp_surface *surf,
			      const struct dcp_rect *src_rect,
			      const struct dcp_rect *dst_rect,
			      u32 refresh_hz, bool valid)
{
	struct iomfb_v27_blm_refs refs = {};
	unsigned long flags;
	bool armed;

	if (!dcp_v27_blm_settle_supported(dcp))
		return;
	/* A frame presented with EDR off may be settled again. */
	if (!dcp->output_edr && !dcp->edr_hm)
		WRITE_ONCE(dcp->v27_blm_edr, false);
	armed = valid && fb && iova && iomfb_v27_idle_surface_span(surf, NULL);
	if (armed)
		drm_framebuffer_get(fb);
	spin_lock_irqsave(&dcp->v27_idle_lock, flags);
	dcp->v27_idle_gen++;
	dcp->v27_idle_closed = false;
	iomfb_v27_blm_detach_locked(dcp, &refs);
	if (armed) {
		dcp->v27_blm_pending_fb = fb;
		dcp->v27_blm_pending_iova = iova;
		dcp->v27_blm_pending_surf = *surf;
		dcp->v27_blm_pending_src = *src_rect;
		dcp->v27_blm_pending_dst = *dst_rect;
		dcp->v27_blm_pending_hz = refresh_hz;
		dcp->v27_blm_pending_valid = true;
	}
	spin_unlock_irqrestore(&dcp->v27_idle_lock, flags);
	iomfb_v27_blm_put_refs(&refs);
	if (!armed)
		cancel_delayed_work(&dcp->v27_idle_cache_work);
}

/*
 * Arm the settle for the frame the firmware just displayed, but not for a
 * frame shown with EDR (dcp->v27_blm_edr): re-presenting it after the EDR
 * headroom has come back to 1.0 leaves the mini-LED backlight above the
 * level the frame needs for as long as it stands. Such a frame is left to
 * the firmware, as before the settle; the next frame presented with EDR
 * off is settled again.
 */
void iomfb_v27_blm_on_displayed(struct apple_dcp *dcp)
{
	unsigned long delay = msecs_to_jiffies(DCP_V27_IDLE_CACHE_DELAY_MS);
	struct drm_framebuffer *old_active = NULL;
	unsigned long flags;

	if (!dcp_v27_blm_settle_supported(dcp) || READ_ONCE(dcp->v27_blm_edr))
		return;
	spin_lock_irqsave(&dcp->v27_idle_lock, flags);
	if (!dcp->v27_idle_closed && dcp->v27_blm_pending_valid) {
		old_active = dcp->v27_blm_fb;
		dcp->v27_blm_fb = dcp->v27_blm_pending_fb;
		dcp->v27_blm_pending_fb = NULL;
		dcp->v27_blm_iova = dcp->v27_blm_pending_iova;
		dcp->v27_blm_pending_iova = 0;
		dcp->v27_blm_surf = dcp->v27_blm_pending_surf;
		dcp->v27_blm_src_rect = dcp->v27_blm_pending_src;
		dcp->v27_blm_dst_rect = dcp->v27_blm_pending_dst;
		dcp->v27_blm_hz = dcp->v27_blm_pending_hz;
		dcp->v27_blm_pending_valid = false;
		dcp->v27_blm_valid = true;
		dcp->v27_blm_rem = DCP_V27_PCC_STABILITY_THRESHOLD;
		dcp->v27_idle_gen++;
		dcp->v27_idle_deadline = jiffies + delay;
		mod_delayed_work(system_dfl_wq, &dcp->v27_idle_cache_work,
				 delay);
	}
	spin_unlock_irqrestore(&dcp->v27_idle_lock, flags);
	if (old_active)
		drm_framebuffer_put(old_active);
}

void iomfb_v27_blm_kick(struct apple_dcp *dcp)
{
	unsigned long delay = msecs_to_jiffies(DCP_V27_IDLE_CACHE_DELAY_MS);
	struct drm_framebuffer *old_pending;
	unsigned long flags;

	if (!dcp_v27_blm_settle_supported(dcp))
		return;
	spin_lock_irqsave(&dcp->v27_idle_lock, flags);
	dcp->v27_idle_gen++;
	old_pending = dcp->v27_blm_pending_fb;
	dcp->v27_blm_pending_fb = NULL;
	dcp->v27_blm_pending_iova = 0;
	dcp->v27_blm_pending_valid = false;
	dcp->v27_idle_deadline = jiffies + delay;
	if (!dcp->v27_idle_closed && dcp->v27_blm_valid && dcp->v27_blm_fb) {
		dcp->v27_blm_rem = DCP_V27_PCC_STABILITY_THRESHOLD;
		mod_delayed_work(system_dfl_wq, &dcp->v27_idle_cache_work,
				 delay);
	}
	spin_unlock_irqrestore(&dcp->v27_idle_lock, flags);
	if (old_pending)
		drm_framebuffer_put(old_pending);
}

static void iomfb_v27_idle_invalidate_locked(struct apple_dcp *dcp,
					     struct iomfb_v27_blm_refs *refs)
{
	lockdep_assert_held(&dcp->v27_idle_lock);

	dcp->v27_idle_gen++;
	dcp->v27_idle_pending_valid = false;
	dcp->v27_idle_template_valid = false;
	iomfb_v27_blm_detach_locked(dcp, refs);
}

void iomfb_v27_idle_cache_invalidate(struct apple_dcp *dcp)
{
	struct iomfb_v27_blm_refs refs = {};
	unsigned long flags;

	if (dcp->fw_compat != DCP_FIRMWARE_V_27_0)
		return;
	spin_lock_irqsave(&dcp->v27_idle_lock, flags);
	iomfb_v27_idle_invalidate_locked(dcp, &refs);
	spin_unlock_irqrestore(&dcp->v27_idle_lock, flags);
	iomfb_v27_blm_put_refs(&refs);
	cancel_delayed_work(&dcp->v27_idle_cache_work);
}

/*
 * Close replay admission and drain pending work without discarding the
 * outstanding swap_id: a late completion or abort for an already-submitted
 * replay swap must still be filtered until consumed or until firmware reset.
 */
void iomfb_v27_idle_cache_cancel(struct apple_dcp *dcp)
{
	struct iomfb_v27_blm_refs refs = {};
	unsigned long flags;

	if (dcp->fw_compat != DCP_FIRMWARE_V_27_0)
		return;
	spin_lock_irqsave(&dcp->v27_idle_lock, flags);
	dcp->v27_idle_closed = true;
	iomfb_v27_idle_invalidate_locked(dcp, &refs);
	spin_unlock_irqrestore(&dcp->v27_idle_lock, flags);
	iomfb_v27_blm_put_refs(&refs);
	cancel_delayed_work_sync(&dcp->v27_idle_cache_work);
	if (iomfb_uses_queue(dcp)) {
		mutex_lock(&dcp->iomfb.lock);
		mutex_unlock(&dcp->iomfb.lock);
	}
}

static struct drm_framebuffer *
iomfb_v27_blm_retire_inflight_locked(struct apple_dcp *dcp)
{
	struct drm_framebuffer *old;

	lockdep_assert_held(&dcp->v27_idle_lock);

	dcp->v27_idle_swap_pending = false;
	dcp->v27_blm_swap_pending = false;
	dcp->v27_idle_swap_id = 0;
	old = dcp->v27_blm_inflight_fb;
	dcp->v27_blm_inflight_fb = NULL;
	return old;
}

static unsigned long iomfb_v27_delay_until(unsigned long target)
{
	unsigned long now = jiffies;

	return time_before(now, target) ? target - now : 0;
}

static void iomfb_v27_blm_rearm_locked(struct apple_dcp *dcp)
{
	lockdep_assert_held(&dcp->v27_idle_lock);

	if ((dcp->v27_blm_rem && dcp->v27_blm_valid && dcp->v27_blm_fb) ||
	    (!dcp->v27_blm_rem && dcp_v27_idle_cache_supported(dcp) &&
	     dcp->v27_idle_template_valid &&
	     !READ_ONCE(dcp->v27_idle_unavailable)))
		mod_delayed_work(system_dfl_wq, &dcp->v27_idle_cache_work,
				 iomfb_v27_delay_until(dcp->v27_blm_next));
}

static void iomfb_v27_idle_unwind_pin_locked(struct apple_dcp *dcp,
					     const struct iomfb_v27_idle_tx *tx)
{
	lockdep_assert_held(&dcp->v27_idle_lock);

	dcp->v27_idle_swap_pending = false;
	dcp->v27_idle_swap_id = 0;
	if (!tx->had_dma_pin &&
	    dcp->v27_idle_release_seq == tx->release_seq &&
	    !dcp->v27_idle_registered &&
	    dcp->v27_idle_state == DCP_V27_IDLE_STATE_OFF &&
	    !dcp->v27_idle_fences)
		dcp->v27_idle_dma_pinned = false;
}

static void iomfb_v27_fill_replay_swap(struct apple_dcp *dcp,
				       struct dcp_swap_v27 *swap,
				       const struct iomfb_v27_idle_tx *tx,
				       u32 swap_id)
{
	if (tx->blm_settle && (dcp->use_timestamps || dcp->vrr_enabled)) {
		u64 ts = iomfb_v27_swap_time();
		u64 prev = iomfb_v27_swap_prev_time(ts, dcp->swap_submit_timestamp);

		swap->timestamp[0] = ts;
		swap->timestamp[1] = prev;
		swap->timestamp[6] = ts;
	}
	swap->swap_id = swap_id;
	swap->swap_enabled = BIT(0);
	swap->swap_completed = BIT(0);
	swap->src_rect[0] = tx->src_rect;
	swap->dst_rect[0] = tx->dst_rect;
	if (!tx->blm_settle) {
		swap->surf_ids[0] = DCP_V27_IDLE_SURFACE_ID;
		swap->swap_intent = DCP_V27_SWAP_INTENT_IDLE_CACHE;
	}
}

static int iomfb_v27_submit_replay_swap(struct apple_dcp *dcp,
					struct iomfb_v27_idle_tx *tx,
					u32 swap_id, dcp_callback_t cb)
{
	void *req_ptr;
	u32 req_len;

	if (dcp->v27_a407) {
		struct dcp_swap_submit_req_v27_a407 *req = &dcp->present_v27_a407;

		memset(req, 0, sizeof(*req));
		memset(req->surf_null, 1, sizeof(req->surf_null));
		memset(req->surf2_null, 1, sizeof(req->surf2_null));
		req->unknown_pointer_null = true;
		req->unknown_output_null = true;
		iomfb_v27_fill_replay_swap(dcp, &req->swap, tx, swap_id);
		req->surf_null[0] = false;
		req->surf[0].base = tx->surf;
		req->surf_iova[0] = tx->dma_addr;
		req_ptr = req;
		req_len = sizeof(*req);
	} else {
		struct dcp_swap_submit_req_v27 *req = &dcp->present_v27;

		memset(req, 0, sizeof(*req));
		memset(req->surf_null, 1, sizeof(req->surf_null));
		req->unknown_pointer_null = true;
		req->unknown_output_null = true;
		iomfb_v27_fill_replay_swap(dcp, &req->swap, tx, swap_id);
		req->surf_null[0] = false;
		req->surf[0].base = tx->surf;
		req->surf_iova[0] = tx->dma_addr;
		req_ptr = req;
		req_len = sizeof(*req);
	}

	return dcp_push_context(dcp, dcp_call_context(dcp, false),
				&dcp->v27_methods[dcpep_swap_submit],
				req_len, sizeof(struct dcp_swap_submit_resp_v27),
				req_ptr, cb, tx, true);
}

/* Confirmed firmware stop or transport reset: no prior RPCs can complete. */
void iomfb_v27_idle_cache_reset(struct apple_dcp *dcp)
{
	struct iomfb_v27_blm_refs refs = {};
	unsigned long flags;

	if (dcp->fw_compat != DCP_FIRMWARE_V_27_0)
		return;
	spin_lock_irqsave(&dcp->v27_idle_lock, flags);
	iomfb_v27_idle_invalidate_locked(dcp, &refs);
	dcp->v27_idle_release_seq++;
	dcp->v27_idle_state = DCP_V27_IDLE_STATE_OFF;
	dcp->v27_idle_fences = 0;
	dcp->v27_idle_registered = false;
	dcp->v27_idle_submitting = false;
	dcp->v27_idle_dma_pinned = false;
	dcp->v27_idle_in_flight = false;
	dcp->v27_idle_method_set = false;
	dcp->v27_idle_closed = false;
	refs.inflight = iomfb_v27_blm_retire_inflight_locked(dcp);
	spin_unlock_irqrestore(&dcp->v27_idle_lock, flags);
	iomfb_v27_blm_put_refs(&refs);
}

static bool iomfb_v27_idle_cache_fw_pinned_locked(struct apple_dcp *dcp)
{
	return dcp->v27_idle_dma_pinned || dcp->v27_idle_registered ||
	       dcp->v27_idle_submitting ||
	       dcp->v27_idle_state != DCP_V27_IDLE_STATE_OFF ||
	       dcp->v27_idle_fences;
}

static bool iomfb_v27_idle_cache_dma_pinned(struct apple_dcp *dcp)
{
	unsigned long flags;
	bool pinned;

	if (dcp->fw_compat != DCP_FIRMWARE_V_27_0 || !dcp->v27_idle_obj)
		return false;
	spin_lock_irqsave(&dcp->v27_idle_lock, flags);
	pinned = iomfb_v27_idle_cache_fw_pinned_locked(dcp) ||
		 dcp->v27_idle_in_flight;
	spin_unlock_irqrestore(&dcp->v27_idle_lock, flags);
	return pinned;
}

/*
 * Drop the cache GEM object only when the firmware has released it (D581) or
 * a confirmed stop/reset cleared ownership; otherwise unbind retains DMA.
 */
void iomfb_v27_idle_cache_release_obj(struct apple_dcp *dcp)
{
	struct iomfb_v27_blm_refs refs = {};
	unsigned long flags;

	if (dcp->fw_compat == DCP_FIRMWARE_V_27_0) {
		spin_lock_irqsave(&dcp->v27_idle_lock, flags);
		iomfb_v27_blm_detach_locked(dcp, &refs);
		if (!dcp->retain_dma && !dcp->v27_blm_swap_pending) {
			refs.inflight = dcp->v27_blm_inflight_fb;
			dcp->v27_blm_inflight_fb = NULL;
		}
		spin_unlock_irqrestore(&dcp->v27_idle_lock, flags);
		iomfb_v27_blm_put_refs(&refs);
	}
	if (!dcp->v27_idle_obj || dcp->retain_dma ||
	    iomfb_v27_idle_cache_dma_pinned(dcp))
		return;
	drm_gem_object_put(&dcp->v27_idle_obj->base);
	dcp->v27_idle_obj = NULL;
	dcp->v27_idle_obj_size = 0;
}

bool iomfb_v27_idle_cache_swap_complete(struct apple_dcp *dcp, u32 swap_id)
{
	struct drm_framebuffer *old_inflight = NULL;
	unsigned long flags;
	bool matched;

	if (dcp->fw_compat != DCP_FIRMWARE_V_27_0)
		return false;
	spin_lock_irqsave(&dcp->v27_idle_lock, flags);
	matched = dcp->v27_idle_swap_pending && swap_id == dcp->v27_idle_swap_id;
	if (matched) {
		if (dcp->v27_blm_swap_pending) {
			old_inflight = iomfb_v27_blm_retire_inflight_locked(dcp);
			if (!dcp->v27_idle_closed)
				iomfb_v27_blm_rearm_locked(dcp);
		} else {
			dcp->v27_idle_swap_pending = false;
			dcp->v27_idle_swap_id = 0;
		}
	}
	spin_unlock_irqrestore(&dcp->v27_idle_lock, flags);
	if (old_inflight)
		drm_framebuffer_put(old_inflight);
	return matched;
}

static void iomfb_v27_blm_swapped(struct apple_dcp *dcp, void *data, void *cookie)
{
	struct iomfb_v27_idle_tx *tx = cookie;
	struct dcp_swap_submit_resp_v27 *resp = data;
	struct drm_framebuffer *old_inflight = NULL;
	unsigned long flags;

	spin_lock_irqsave(&dcp->v27_idle_lock, flags);
	if (!resp || resp->ret) {
		dcp->v27_blm_rem = 0;
		/*
		 * Explicit firmware rejection means the swap did not enter
		 * firmware. On a NULL or unwritten (U32_MAX) reply, keep the
		 * inflight framebuffer and swap ID pinned until completion or
		 * a confirmed reset.
		 */
		if (resp && resp->ret != U32_MAX && dcp->v27_blm_swap_pending)
			old_inflight = iomfb_v27_blm_retire_inflight_locked(dcp);
		spin_unlock_irqrestore(&dcp->v27_idle_lock, flags);
		if (old_inflight)
			drm_framebuffer_put(old_inflight);
		dev_warn_ratelimited(dcp->dev, "v27 BLM settle swap failed: %u\n",
				     resp ? resp->ret : ~0U);
		return;
	}
	dcp->v27_blm_swaps++;
	if (dcp->v27_blm_rem)
		dcp->v27_blm_rem--;
	dcp->v27_blm_next = jiffies + msecs_to_jiffies(iomfb_v27_blm_step_ms(dcp));
	if (!dcp->v27_blm_swap_pending)
		tx->requeue = true;
	spin_unlock_irqrestore(&dcp->v27_idle_lock, flags);
}

static void iomfb_v27_blm_swap_started(struct apple_dcp *dcp, void *data, void *cookie)
{
	struct iomfb_v27_idle_tx *tx = cookie;
	struct dcp_swap_start_resp_h17p *resp = data;
	struct drm_framebuffer *old_inflight = NULL;
	unsigned long flags;
	int ret;

	if (!resp || resp->ret) {
		spin_lock_irqsave(&dcp->v27_idle_lock, flags);
		dcp->v27_blm_rem = 0;
		spin_unlock_irqrestore(&dcp->v27_idle_lock, flags);
		dev_warn_ratelimited(dcp->dev, "v27 BLM settle swap_start rejected: %u\n",
				     resp ? resp->ret : ~0U);
		return;
	}

	spin_lock_irqsave(&dcp->v27_idle_lock, flags);
	if (dcp->v27_idle_closed || !dcp->v27_blm_valid || !dcp->v27_blm_rem ||
	    tx->gen != dcp->v27_idle_gen || dcp->v27_idle_swap_pending ||
	    READ_ONCE(dcp->pipe_off) || !tx->blm_fb) {
		spin_unlock_irqrestore(&dcp->v27_idle_lock, flags);
		return;
	}
	dcp->v27_idle_swap_pending = true;
	dcp->v27_blm_swap_pending = true;
	dcp->v27_idle_swap_id = resp->swap_id;
	old_inflight = dcp->v27_blm_inflight_fb;
	dcp->v27_blm_inflight_fb = tx->blm_fb;
	tx->blm_fb = NULL;
	spin_unlock_irqrestore(&dcp->v27_idle_lock, flags);
	if (old_inflight)
		drm_framebuffer_put(old_inflight);

	ret = iomfb_v27_submit_replay_swap(dcp, tx, resp->swap_id,
					   iomfb_v27_blm_swapped);
	if (ret) {
		spin_lock_irqsave(&dcp->v27_idle_lock, flags);
		dcp->v27_blm_rem = 0;
		old_inflight = iomfb_v27_blm_retire_inflight_locked(dcp);
		spin_unlock_irqrestore(&dcp->v27_idle_lock, flags);
		if (old_inflight)
			drm_framebuffer_put(old_inflight);
		dev_warn_ratelimited(dcp->dev, "v27 BLM settle submit send failed: %d\n",
				     ret);
	} else {
		dcp->swap_submit_timestamp = iomfb_v27_swap_time();
	}
}

static void iomfb_v27_blm_send_swap_start(struct apple_dcp *dcp,
					  struct iomfb_v27_idle_tx *tx)
{
	struct dcp_swap_start_req_h17p start_req = { 0 };
	unsigned long flags;
	bool valid;
	int ret;

	spin_lock_irqsave(&dcp->v27_idle_lock, flags);
	valid = !dcp->v27_idle_closed && dcp->v27_blm_valid && dcp->v27_blm_rem &&
		tx->gen == dcp->v27_idle_gen && !dcp->v27_idle_swap_pending;
	spin_unlock_irqrestore(&dcp->v27_idle_lock, flags);

	if (!valid || !READ_ONCE(dcp->mode_state.valid) || !dcp->connector ||
	    !READ_ONCE(dcp->connector->connected) || READ_ONCE(dcp->pipe_off))
		return;

	ret = dcp_push_context(dcp, dcp_call_context(dcp, false),
			       &dcp->v27_methods[dcpep_swap_start],
			       sizeof(start_req),
			       sizeof(struct dcp_swap_start_resp_h17p),
			       &start_req, iomfb_v27_blm_swap_started, tx,
			       true);
	if (ret) {
		spin_lock_irqsave(&dcp->v27_idle_lock, flags);
		dcp->v27_blm_rem = 0;
		spin_unlock_irqrestore(&dcp->v27_idle_lock, flags);
		dev_warn_ratelimited(dcp->dev, "v27 BLM settle swap_start send failed: %d\n",
				     ret);
	}
}

static void iomfb_v27_idle_swapped(struct apple_dcp *dcp, void *data, void *cookie)
{
	struct iomfb_v27_idle_tx *tx = cookie;
	struct dcp_swap_submit_resp_v27 *resp = data;
	unsigned long flags;

	spin_lock_irqsave(&dcp->v27_idle_lock, flags);
	dcp->v27_idle_submitting = false;
	if (!resp || resp->ret) {
		/*
		 * Explicit firmware rejection means this submission did not
		 * enter firmware and no D594/D597 will follow. Only release
		 * the DMA pin if no prior registration is still held.
		 */
		if (resp && resp->ret && resp->ret != U32_MAX)
			iomfb_v27_idle_unwind_pin_locked(dcp, tx);
		spin_unlock_irqrestore(&dcp->v27_idle_lock, flags);
		dev_warn_ratelimited(dcp->dev, "v27 idle-cache registration failed: %u\n",
				     resp ? resp->ret : ~0U);
		iomfb_v27_idle_cache_retry(dcp);
		return;
	}
	if (dcp->v27_idle_release_seq == tx->release_seq)
		dcp->v27_idle_registered = true;
	spin_unlock_irqrestore(&dcp->v27_idle_lock, flags);
	dcp->v27_idle_entries++;
}

static void iomfb_v27_idle_swap_started(struct apple_dcp *dcp, void *data, void *cookie)
{
	struct iomfb_v27_idle_tx *tx = cookie;
	struct dcp_swap_start_resp_h17p *resp = data;
	unsigned long flags;
	int ret;

	if (!resp || resp->ret) {
		dev_warn_ratelimited(dcp->dev, "v27 idle-cache swap_start rejected: %u\n",
				     resp ? resp->ret : ~0U);
		iomfb_v27_idle_cache_retry(dcp);
		return;
	}

	/* D579 can arrive before the swap_submit reply. */
	spin_lock_irqsave(&dcp->v27_idle_lock, flags);
	if (dcp->v27_idle_closed || !dcp->v27_idle_template_valid ||
	    tx->gen != dcp->v27_idle_gen || dcp->v27_idle_swap_pending ||
	    READ_ONCE(dcp->pipe_off)) {
		spin_unlock_irqrestore(&dcp->v27_idle_lock, flags);
		return;
	}
	tx->release_seq = dcp->v27_idle_release_seq;
	tx->had_dma_pin = dcp->v27_idle_dma_pinned;
	dcp->v27_idle_submitting = true;
	dcp->v27_idle_dma_pinned = true;
	dcp->v27_idle_swap_pending = true;
	dcp->v27_idle_swap_id = resp->swap_id;
	spin_unlock_irqrestore(&dcp->v27_idle_lock, flags);

	ret = iomfb_v27_submit_replay_swap(dcp, tx, resp->swap_id,
					   iomfb_v27_idle_swapped);
	spin_lock_irqsave(&dcp->v27_idle_lock, flags);
	if (!ret) {
		if (tx->pending_session &&
		    dcp_retain_live_session_commit(dcp, tx->pending_session))
			tx->pending_session = NULL;
	} else {
		dcp->v27_idle_submitting = false;
		iomfb_v27_idle_unwind_pin_locked(dcp, tx);
	}
	spin_unlock_irqrestore(&dcp->v27_idle_lock, flags);
	if (ret) {
		dev_warn_ratelimited(dcp->dev, "v27 idle-cache submit send failed: %d\n",
				     ret);
		if (ret != -ESHUTDOWN && ret != -EIO)
			iomfb_v27_idle_cache_retry(dcp);
	}
}

static void iomfb_v27_idle_send_swap_start(struct apple_dcp *dcp,
					   struct iomfb_v27_idle_tx *tx)
{
	struct dcp_swap_start_req_h17p start_req = { 0 };
	unsigned long flags;
	bool valid;
	int ret;

	spin_lock_irqsave(&dcp->v27_idle_lock, flags);
	valid = !dcp->v27_idle_closed && dcp->v27_idle_template_valid &&
		tx->gen == dcp->v27_idle_gen && !dcp->v27_idle_swap_pending;
	spin_unlock_irqrestore(&dcp->v27_idle_lock, flags);

	if (!valid || !READ_ONCE(dcp->mode_state.valid) || !dcp->connector ||
	    !READ_ONCE(dcp->connector->connected) || READ_ONCE(dcp->pipe_off))
		return;

	ret = dcp_push_context(dcp, dcp_call_context(dcp, false),
			       &dcp->v27_methods[dcpep_swap_start],
			       sizeof(start_req),
			       sizeof(struct dcp_swap_start_resp_h17p),
			       &start_req, iomfb_v27_idle_swap_started, tx,
			       true);
	if (ret) {
		dev_warn_ratelimited(dcp->dev, "v27 idle-cache swap_start send failed: %d\n",
				     ret);
		if (ret != -ESHUTDOWN && ret != -EIO)
			iomfb_v27_idle_cache_retry(dcp);
	}
}

static void iomfb_v27_idle_method_done(struct apple_dcp *dcp, void *out, void *cookie)
{
	struct iomfb_v27_idle_tx *tx = cookie;
	u32 status = out ? get_unaligned_le32(out) : ~0U;
	unsigned long flags;

	/* applyProperty status: a refused method stays refused. */
	if (status) {
		dev_warn(dcp->dev, "v27 idle caching refused: %#x\n", status);
		WRITE_ONCE(dcp->v27_idle_unavailable, true);
		return;
	}
	spin_lock_irqsave(&dcp->v27_idle_lock, flags);
	dcp->v27_idle_method_set = true;
	spin_unlock_irqrestore(&dcp->v27_idle_lock, flags);
	tx->requeue = true;
}

static void iomfb_v27_idle_tx_start(struct apple_dcp *dcp,
				    struct iomfb_transaction *transaction)
{
	struct iomfb_v27_idle_tx *tx = container_of(transaction,
						    struct iomfb_v27_idle_tx,
						    transaction);
	__le32 prop[2] = {
		cpu_to_le32(DCP_V27_IDLE_CACHING_METHOD),
		cpu_to_le32(DCP_V27_IDLE_CACHING_METHOD_REPLAY),
	};
	unsigned long flags;
	bool valid;

	if (tx->blm_settle) {
		spin_lock_irqsave(&dcp->v27_idle_lock, flags);
		valid = !dcp->v27_idle_closed && dcp->v27_blm_valid &&
			dcp->v27_blm_rem && tx->gen == dcp->v27_idle_gen &&
			dcp->v27_idle_state == DCP_V27_IDLE_STATE_OFF &&
			!dcp->v27_idle_fences && !dcp->v27_idle_swap_pending;
		spin_unlock_irqrestore(&dcp->v27_idle_lock, flags);
		if (!valid || READ_ONCE(dcp->pipe_off))
			return;
		iomfb_v27_blm_send_swap_start(dcp, tx);
		return;
	}

	spin_lock_irqsave(&dcp->v27_idle_lock, flags);
	valid = !dcp->v27_idle_closed && dcp->v27_idle_template_valid &&
		tx->gen == dcp->v27_idle_gen &&
		dcp->v27_idle_state == DCP_V27_IDLE_STATE_OFF &&
		!dcp->v27_idle_fences && !dcp->v27_idle_swap_pending &&
		(tx->negotiate_only ? !dcp->v27_idle_method_set :
				      dcp->v27_idle_method_set);
	spin_unlock_irqrestore(&dcp->v27_idle_lock, flags);

	if (!valid || READ_ONCE(dcp->pipe_off) ||
	    READ_ONCE(dcp->v27_idle_unavailable))
		return;

	/*
	 * Firmware 27 negotiates replay support through applyProperty(138, 2)
	 * on A352, returning non-zero when unsupported (latched above).
	 */
	if (tx->negotiate_only) {
		int ret;

		ret = dcp_push_context(dcp, dcp_call_context(dcp, false),
				       &dcp->v27_methods[dcpep_pipe_set_352],
				       sizeof(prop), sizeof(u32), prop,
				       iomfb_v27_idle_method_done, tx, true);
		if (ret) {
			dev_warn_ratelimited(dcp->dev, "v27 idle-cache negotiate send failed: %d\n",
					     ret);
			if (ret != -ESHUTDOWN && ret != -EIO)
				iomfb_v27_idle_cache_retry(dcp);
		}
	} else {
		iomfb_v27_idle_send_swap_start(dcp, tx);
	}
}

static void iomfb_v27_idle_tx_release(struct iomfb_transaction *transaction)
{
	struct iomfb_v27_idle_tx *tx = container_of(transaction,
						    struct iomfb_v27_idle_tx,
						    transaction);
	struct apple_dcp *dcp = tx->dcp;
	unsigned long flags;

	spin_lock_irqsave(&dcp->v27_idle_lock, flags);
	dcp->v27_idle_submitting = false;
	dcp->v27_idle_in_flight = false;
	if (tx->requeue && !dcp->v27_idle_closed) {
		if (tx->blm_settle) {
			iomfb_v27_blm_rearm_locked(dcp);
		} else if (dcp->v27_idle_template_valid &&
			   !READ_ONCE(dcp->v27_idle_unavailable)) {
			mod_delayed_work(system_dfl_wq,
					 &dcp->v27_idle_cache_work,
					 iomfb_v27_delay_until(dcp->v27_idle_deadline));
		}
	}
	spin_unlock_irqrestore(&dcp->v27_idle_lock, flags);
	if (tx->blm_fb)
		drm_framebuffer_put(tx->blm_fb);
	dcp_retain_live_session_abort(tx->pending_session);
	kfree(tx);
}

static bool iomfb_v27_idle_build_linear_surface(struct dcp_surface *dst,
						const struct dcp_surface *src)
{
	u32 width = src->width;
	u32 height = src->height;
	u32 format = src->format;
	u32 ycbcr_matrix = src->ycbcr_matrix;
	u16 pix_size = src->pix_size;
	u8 pel_w = src->pel_w ?: 1;
	u8 pel_h = src->pel_h ?: 1;
	u8 is_premultiplied = src->is_premultiplied;
	u8 xfer_func = src->xfer_func;
	u8 colorspace = src->colorspace;
	u64 row_bytes, size;
	u32 stride;

	if (!width || !height || !format || !pix_size || pix_size > 16 ||
	    src->plane_cnt > 1)
		return false;
	if (check_mul_overflow((u64)width, (u64)pix_size, &row_bytes) ||
	    row_bytes > U32_MAX - 63)
		return false;
	stride = ALIGN((u32)row_bytes, 64);
	if (check_mul_overflow((u64)stride, (u64)height, &size) ||
	    size > U32_MAX)
		return false;

	memset(dst, 0, sizeof(*dst));
	dst->is_premultiplied = is_premultiplied;
	dst->plane_cnt = 1;
	dst->plane_cnt2 = 1;
	dst->format = format;
	dst->ycbcr_matrix = ycbcr_matrix;
	dst->xfer_func = xfer_func;
	dst->colorspace = colorspace;
	dst->stride = stride;
	dst->pix_size = pix_size;
	dst->pel_w = pel_w;
	dst->pel_h = pel_h;
	dst->width = width;
	dst->height = height;
	dst->buf_size = (u32)size;
	dst->has_planes = 1;
	dst->planes[0] = (struct dcp_plane_info){
		.width = width,
		.height = height,
		.stride = stride,
		.size = (u32)size,
		.address_fmt = DCP_ADDR_FMT_LINEAR,
	};
	return true;
}

void iomfb_v27_idle_cache_work(struct work_struct *work)
{
	struct apple_dcp *dcp = container_of(to_delayed_work(work),
					  struct apple_dcp,
					  v27_idle_cache_work);
	struct iomfb_v27_idle_tx *tx;
	struct dcp_session_ref *session;
	struct drm_framebuffer *blm_fb = NULL;
	struct dcp_surface surf;
	struct dcp_rect src_rect, dst_rect;
	dma_addr_t blm_iova = 0;
	unsigned long flags;
	bool method_set, still_valid, do_blm = false;
	size_t needed;
	u64 gen;
	int ret;

	if (!dcp_v27_idle_work_supported(dcp) ||
	    !dcp->v27_methods || !dcp->active || !dcp->crtc || !dcp->connector ||
	    !READ_ONCE(dcp->connector->connected) ||
	    !READ_ONCE(dcp->mode_state.valid) ||
	    READ_ONCE(dcp->crashed) || READ_ONCE(dcp->pipe_off))
		return;

	spin_lock_irqsave(&dcp->v27_idle_lock, flags);
	if (dcp->v27_idle_closed ||
	    dcp->v27_idle_state != DCP_V27_IDLE_STATE_OFF ||
	    dcp->v27_idle_fences || dcp->v27_idle_in_flight ||
	    dcp->v27_idle_swap_pending) {
		spin_unlock_irqrestore(&dcp->v27_idle_lock, flags);
		return;
	}

	/*
	 * On mini-LED internal panels, re-present the standing frame
	 * PCCStabilityThreshold (9) times paced by one nominal frame period so
	 * the DCP BLM/PCC2D sloper converges before entering idle cache (and
	 * even when idle cache is disabled or unavailable).
	 */
	if (dcp_v27_blm_settle_supported(dcp) && dcp->v27_blm_rem &&
	    dcp->v27_blm_valid && dcp->v27_blm_fb &&
	    !READ_ONCE(dcp->v27_blm_edr)) {
		unsigned long target =
			dcp->v27_blm_rem == DCP_V27_PCC_STABILITY_THRESHOLD ?
			dcp->v27_idle_deadline : dcp->v27_blm_next;
		unsigned long delay = iomfb_v27_delay_until(target);

		if (delay) {
			mod_delayed_work(system_dfl_wq,
					 &dcp->v27_idle_cache_work, delay);
			spin_unlock_irqrestore(&dcp->v27_idle_lock, flags);
			return;
		}
		blm_fb = dcp->v27_blm_fb;
		drm_framebuffer_get(blm_fb);
		blm_iova = dcp->v27_blm_iova;
		surf = dcp->v27_blm_surf;
		src_rect = dcp->v27_blm_src_rect;
		dst_rect = dcp->v27_blm_dst_rect;
		gen = dcp->v27_idle_gen;
		dcp->v27_idle_in_flight = true;
		do_blm = true;
		spin_unlock_irqrestore(&dcp->v27_idle_lock, flags);
	} else {
		if (!dcp_v27_idle_cache_supported(dcp) ||
		    !dcp->v27_methods[dcpep_pipe_set_352].tag[0] ||
		    !dcp->v27_idle_template_valid ||
		    READ_ONCE(dcp->v27_idle_unavailable)) {
			spin_unlock_irqrestore(&dcp->v27_idle_lock, flags);
			return;
		}
		unsigned long delay = iomfb_v27_delay_until(dcp->v27_idle_deadline);

		if (delay) {
			mod_delayed_work(system_dfl_wq,
					 &dcp->v27_idle_cache_work, delay);
			spin_unlock_irqrestore(&dcp->v27_idle_lock, flags);
			return;
		}
		surf = dcp->v27_idle_template_surf;
		src_rect = dcp->v27_idle_src_rect;
		dst_rect = dcp->v27_idle_dst_rect;
		gen = dcp->v27_idle_gen;
		method_set = dcp->v27_idle_method_set;
		dcp->v27_idle_in_flight = true;
		spin_unlock_irqrestore(&dcp->v27_idle_lock, flags);
	}

	if (do_blm) {
		tx = kzalloc_obj(*tx);
		if (!tx) {
			drm_framebuffer_put(blm_fb);
			goto err_unlock_flag;
		}
		tx->dcp = dcp;
		tx->blm_fb = blm_fb;
		tx->blm_settle = true;
		tx->surf = surf;
		tx->src_rect = src_rect;
		tx->dst_rect = dst_rect;
		tx->dma_addr = blm_iova;
		tx->gen = gen;
		tx->transaction.start = iomfb_v27_idle_tx_start;
		tx->transaction.release = iomfb_v27_idle_tx_release;
		tx->transaction.presentation = true;

		ret = iomfb_queue(dcp, &tx->transaction);
		if (ret) {
			spin_lock_irqsave(&dcp->v27_idle_lock, flags);
			dcp->v27_blm_rem = 0;
			spin_unlock_irqrestore(&dcp->v27_idle_lock, flags);
			iomfb_v27_idle_tx_release(&tx->transaction);
		}
		return;
	}

	if (!iomfb_v27_idle_build_linear_surface(&surf, &surf) ||
	    !iomfb_v27_idle_surface_span(&surf, &needed))
		goto err_unlock_flag;

	/*
	 * Negotiate replay support before allocating the cache surface or
	 * retaining the live session, so unsupported panels stay rebindable.
	 */
	if (!method_set) {
		tx = kzalloc_obj(*tx);
		if (!tx)
			goto err_unlock_flag;
		tx->dcp = dcp;
		tx->gen = gen;
		tx->negotiate_only = true;
		tx->transaction.start = iomfb_v27_idle_tx_start;
		tx->transaction.release = iomfb_v27_idle_tx_release;
		tx->transaction.presentation = true;

		ret = iomfb_queue(dcp, &tx->transaction);
		if (ret) {
			iomfb_v27_idle_tx_release(&tx->transaction);
			if (ret != -EIO)
				iomfb_v27_idle_cache_retry(dcp);
		}
		return;
	}

	if (!dcp->v27_idle_obj || dcp->v27_idle_obj_size < needed) {
		struct drm_gem_dma_object *obj, *old;
		bool fw_pinned = false;

		if (dcp->v27_idle_obj) {
			spin_lock_irqsave(&dcp->v27_idle_lock, flags);
			fw_pinned = iomfb_v27_idle_cache_fw_pinned_locked(dcp);
			spin_unlock_irqrestore(&dcp->v27_idle_lock, flags);
		}
		if (fw_pinned)
			goto err_unlock_flag;

		obj = drm_gem_dma_create(dcp->crtc->base.dev, needed);
		if (IS_ERR(obj)) {
			dev_warn(dcp->dev, "v27 idle-cache surface alloc failed: %ld\n",
				 PTR_ERR(obj));
			WRITE_ONCE(dcp->v27_idle_unavailable, true);
			goto err_unlock_flag;
		}
		old = dcp->v27_idle_obj;
		dcp->v27_idle_obj = obj;
		dcp->v27_idle_obj_size = needed;
		if (old)
			drm_gem_object_put(&old->base);
	}

	tx = kzalloc_obj(*tx);
	if (!tx)
		goto err_unlock_flag;

	spin_lock_irqsave(&dcp->v27_idle_lock, flags);
	still_valid = !dcp->v27_idle_closed && dcp->v27_idle_template_valid &&
		      dcp->v27_idle_method_set && gen == dcp->v27_idle_gen &&
		      !time_before(jiffies, dcp->v27_idle_deadline);
	spin_unlock_irqrestore(&dcp->v27_idle_lock, flags);
	if (!still_valid || READ_ONCE(dcp->pipe_off) ||
	    READ_ONCE(dcp->v27_idle_unavailable)) {
		kfree(tx);
		goto err_unlock_flag;
	}

	/*
	 * Pre-acquire the live-session retention references here (process
	 * context), but only commit retention under v27_idle_lock right at the
	 * swap_submit IOVA boundary so an unbind closing admission before then
	 * never retains an unused session.
	 */
	session = dcp_retain_live_session_prepare(dcp);
	if (IS_ERR(session)) {
		dev_warn(dcp->dev, "v27 idle-cache session retention failed: %ld\n",
			 PTR_ERR(session));
		WRITE_ONCE(dcp->v27_idle_unavailable, true);
		kfree(tx);
		goto err_unlock_flag;
	}

	tx->dcp = dcp;
	tx->pending_session = session;
	tx->surf = surf;
	tx->src_rect = src_rect;
	tx->dst_rect = dst_rect;
	tx->dma_addr = dcp->v27_idle_obj->dma_addr;
	tx->gen = gen;
	tx->transaction.start = iomfb_v27_idle_tx_start;
	tx->transaction.release = iomfb_v27_idle_tx_release;
	tx->transaction.presentation = true;

	ret = iomfb_queue(dcp, &tx->transaction);
	if (ret) {
		iomfb_v27_idle_tx_release(&tx->transaction);
		if (ret != -EIO)
			iomfb_v27_idle_cache_retry(dcp);
	}
	return;

err_unlock_flag:
	spin_lock_irqsave(&dcp->v27_idle_lock, flags);
	dcp->v27_idle_in_flight = false;
	spin_unlock_irqrestore(&dcp->v27_idle_lock, flags);
}

void iomfb_ioreport_show(struct seq_file *m,
			 const struct dcp_m4_ioreport_sample *sample)
{
	unsigned int i;

	seq_printf(m, "timestamp=%llu\n", sample->timestamp);
	seq_printf(m, "channels=%u\n", sample->channels);
	seq_printf(m, "frame_count=%llu\n", sample->frame_count);
	seq_printf(m, "bl_frame_count=%llu\n", sample->bl_frame_count);
	seq_printf(m, "duration_exp=%llu\n", sample->duration_exp);
	seq_puts(m, "scanout_subframes=");
	for (i = 0; i < sample->scanout_count; i++)
		seq_printf(m, "%s%llu", i ? "," : "", sample->scanout_subframes[i]);
	seq_putc(m, '\n');
	seq_puts(m, "swap_subframes=");
	for (i = 0; i < sample->swap_count; i++)
		seq_printf(m, "%s%llu", i ? "," : "", sample->swap_subframes[i]);
	seq_putc(m, '\n');
}

static int iomfb_v27_ioreport_show(struct seq_file *m, void *unused)
{
	struct apple_dcp *dcp = m->private;
	struct dcp_m4_ioreport_sample sample;
	void *buf;
	size_t size, len = 0;
	int ret;

	if (!dcp)
		return -ENODEV;

	mutex_lock(&dcp->s2r_prewarm_lock);
	if (!dcp->rtk) {
		mutex_unlock(&dcp->s2r_prewarm_lock);
		return -ENODEV;
	}

	if (READ_ONCE(dcp->crashed) || READ_ONCE(dcp->pipe_off) ||
	    READ_ONCE(dcp->s2r_fw_down) || READ_ONCE(dcp->quiescing) ||
	    dcp->dpms_powered_off || READ_ONCE(dcp->v27_dpms_soft_off)) {
		mutex_unlock(&dcp->s2r_prewarm_lock);
		return -EAGAIN;
	}

	size = apple_rtkit_ioreport_size(dcp->rtk);
	if (size < DCP_M4_IOREPORT_HDR_SIZE || size > SZ_1M) {
		mutex_unlock(&dcp->s2r_prewarm_lock);
		return -ENODEV;
	}

	buf = kvmalloc(size, GFP_KERNEL);
	if (!buf) {
		mutex_unlock(&dcp->s2r_prewarm_lock);
		return -ENOMEM;
	}

	ret = apple_rtkit_ioreport_snapshot(dcp->rtk, buf, size, &len);
	mutex_unlock(&dcp->s2r_prewarm_lock);
	if (!ret)
		ret = dcp_m4_ioreport_parse(buf, len, &sample);
	kvfree(buf);
	if (ret)
		return ret;

	iomfb_ioreport_show(m, &sample);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(iomfb_v27_ioreport);

static int iomfb_v27_status_show(struct seq_file *s, void *unused)
{
	struct apple_dcp *dcp = s->private;
	unsigned long flags;
	u32 state, mem;
	u8 uses_host;
	unsigned int fences, blm_rem;
	bool registered, unavailable;
	u64 entries, replays, blm_swaps;

	spin_lock_irqsave(&dcp->v27_idle_lock, flags);
	state = dcp->v27_idle_state;
	mem = dcp->v27_idle_mem_total;
	uses_host = dcp->v27_idle_uses_host;
	fences = dcp->v27_idle_fences;
	registered = dcp->v27_idle_registered;
	entries = dcp->v27_idle_entries;
	replays = dcp->v27_idle_replays;
	blm_rem = dcp->v27_blm_rem;
	blm_swaps = dcp->v27_blm_swaps;
	spin_unlock_irqrestore(&dcp->v27_idle_lock, flags);
	unavailable = READ_ONCE(dcp->v27_idle_unavailable);

	seq_printf(s, "idle_cache=%u state=%u mem=%u host=%u fences=%u registered=%u entries=%llu replays=%llu blm_rem=%u blm_swaps=%llu\n",
		   dcp_v27_idle_cache_supported(dcp) && !unavailable,
		   state, mem, uses_host, fences, registered,
		   entries, replays, blm_rem, blm_swaps);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(iomfb_v27_status);

void iomfb_v27_debugfs_init(struct apple_dcp *dcp, struct dentry *root)
{
	if (!dcp || !root)
		return;
	debugfs_create_file("dcp_ioreport", 0400, root, dcp,
			    &iomfb_v27_ioreport_fops);

	debugfs_create_file("iomfb_v27", 0400, root, dcp,
			    &iomfb_v27_status_fops);
}

struct iomfb_crc_transaction {
	struct iomfb_transaction transaction;
	u32 swap_id;
};

static void iomfb_crc_complete(struct apple_dcp *dcp, void *out, void *cookie)
{
	struct iomfb_crc_transaction *crc = cookie;
	struct dcp_packet_header *header;
	u32 value;

	/* A106 has no input and a single little-endian blend-output CRC. */
	if (!out)
		goto invalid;
	header = out - sizeof(*header);
	if (header->in_len || header->out_len != sizeof(__le32))
		goto invalid;
	value = get_unaligned_le32(out);
	if (READ_ONCE(dcp->crc_enabled))
		drm_crtc_add_crc_entry(&dcp->crtc->base, true, crc->swap_id, &value);
	return;

invalid:
	dev_err(dcp->dev, "invalid blend CRC response\n");
	WRITE_ONCE(dcp->crashed, true);
}

static void iomfb_crc_start(struct apple_dcp *dcp,
			    struct iomfb_transaction *transaction)
{
	static const struct dcp_method_entry method = {
		.tag = { 'A', '1', '0', '6' },
		.name = "read_blend_crc",
	};
	struct iomfb_crc_transaction *crc = container_of(transaction,
						       struct iomfb_crc_transaction,
						       transaction);

	if (READ_ONCE(dcp->crc_enabled))
		dcp_push(dcp, false, &method, 0, sizeof(__le32), NULL,
			 iomfb_crc_complete, crc);
}

static void iomfb_crc_release(struct iomfb_transaction *transaction)
{
	kfree(container_of(transaction, struct iomfb_crc_transaction, transaction));
}

void iomfb_queue_crc_h17p(struct apple_dcp *dcp, u32 swap_id)
{
	struct iomfb_crc_transaction *crc;

	lockdep_assert_held(&dcp->iomfb.lock);
	if (!READ_ONCE(dcp->crc_enabled) || READ_ONCE(dcp->crashed) ||
	    dcp->iomfb.stopped || dcp->iomfb.presentation_paused ||
	    dcp->iomfb.peer_paused || dcp->iomfb.queued >= 32)
		return;
	crc = kzalloc_obj(*crc);
	if (!crc)
		return;
	crc->swap_id = swap_id;
	crc->transaction.start = iomfb_crc_start;
	crc->transaction.release = iomfb_crc_release;
	/* Read the completed frame before another queued present changes it. */
	list_add(&crc->transaction.link, &dcp->iomfb.pending);
	dcp->iomfb.queued++;
	/* The receiver advances the queue only after acknowledging completion. */
}

struct iomfb_command {
	struct iomfb_transaction transaction;
	struct dcp_method_entry method;
	dcp_callback_t callback;
	void *cookie;
	u32 in_len;
	u32 out_len;
	bool oob;
	u8 data[];
};

static void iomfb_command_start(struct apple_dcp *dcp,
				struct iomfb_transaction *transaction)
{
	struct iomfb_command *command = container_of(transaction,
						    struct iomfb_command, transaction);

	dcp_push(dcp, command->oob, &command->method, command->in_len,
		 command->out_len, command->data, command->callback, command->cookie);
}

static void iomfb_command_release(struct iomfb_transaction *transaction)
{
	kfree(container_of(transaction, struct iomfb_command, transaction));
}

static int iomfb_queue_command(struct apple_dcp *dcp, bool oob,
			       const struct dcp_method_entry *method,
			       u32 in_len, u32 out_len, void *data,
			       dcp_callback_t callback, void *cookie)
{
	struct iomfb_command *command;
	int ret;

	if ((u64)sizeof(struct dcp_packet_header) + in_len + out_len > 0x8000)
		return -EMSGSIZE;
	command = kzalloc(struct_size(command, data, in_len), GFP_KERNEL);
	if (!command)
		return -ENOMEM;
	command->transaction.start = iomfb_command_start;
	command->transaction.release = iomfb_command_release;
	command->method = *method;
	command->callback = callback;
	command->cookie = cookie;
	command->in_len = in_len;
	command->out_len = out_len;
	command->oob = oob;
	if (in_len)
		memcpy(command->data, data, in_len);
	ret = iomfb_queue(dcp, &command->transaction);
	if (ret)
		iomfb_command_release(&command->transaction);
	return ret;
}

/* Call a DCP function given by a tag */
static int dcp_push_context(struct apple_dcp *dcp, enum dcp_context_id context,
			    const struct dcp_method_entry *call, u32 in_len,
			    u32 out_len, void *data, dcp_callback_t cb,
			    void *cookie, bool unwind_on_err)
{
	struct dcp_method_entry resolved = *call;
	int ret;

#if IS_ENABLED(CONFIG_DRM_APPLE_KUNIT_TEST)
	/* A KUnit test answers for the firmware. */
	if (dcp->test_push) {
		dcp->test_push(dcp, call, cb, cookie);
		return 0;
	}
#endif

	if (dcp_fail_stop(dcp) && READ_ONCE(dcp->crashed))
		return -EIO;

	if (dcp->hw.iomfb_method_profile == DCP_IOMFB_METHODS_H17G &&
	    call->tag_h17g[0])
		memcpy(resolved.tag, call->tag_h17g, sizeof(resolved.tag));
	if (dcp_is_ext26(dcp) && call->tag_ext26[0])
		memcpy(resolved.tag, call->tag_ext26, sizeof(resolved.tag));
	call = &resolved;

	struct dcp_channel *ch = dcp_get_channel(dcp, context);

	struct dcp_packet_header header = {
		.in_len = in_len,
		.out_len = out_len,

		/* Tag is reversed due to endianness of the fourcc */
		.tag[0] = call->tag[3],
		.tag[1] = call->tag[2],
		.tag[2] = call->tag[1],
		.tag[3] = call->tag[0],
	};

	u8 depth;
	u16 offset;

	/*
	 * Every transport: a full call stack has no slot for this frame, and
	 * pushing anyway writes past the channel's per-depth arrays. Firmware
	 * that stopped answering (a desktop 26.6 external DCP in its suspend
	 * power-off) otherwise stacks up its unanswered calls until that
	 * happens. Without the queue the call is refused and nothing else
	 * changes: its caller times out as it does for any unanswered call.
	 */
	if (!ch || ch->depth >= DCP_MAX_CALL_DEPTH ||
	    (u64)sizeof(header) + in_len + out_len > 0x8000 ||
	    dcp_packet_start(ch, ch->depth) >
		0x8000 - ALIGN(sizeof(header) + in_len + out_len,
			       DCP_PACKET_ALIGNMENT)) {
		if (!iomfb_uses_queue(dcp)) {
			dev_err_ratelimited(dcp->dev,
					    "IOMFB call %.4s refused: call stack %u deep, %u+%u bytes\n",
					    call->tag, ch ? ch->depth : 0, in_len, out_len);
			return -EBUSY;
		}
		dev_err(dcp->dev, "invalid IOMFB command envelope\n");
		WRITE_ONCE(dcp->crashed, true);
		return -EINVAL;
	}
	depth = dcp_push_depth(&ch->depth);
	offset = dcp_packet_start(ch, depth);

	void *out = dcp->shmem + dcp_tx_offset(context) + offset;
	void *out_data = out + sizeof(header);
	size_t data_len = sizeof(header) + in_len + out_len;

	memcpy(out, &header, sizeof(header));

	if (in_len > 0)
		memcpy(out_data, data, in_len);
	/* An unwritten status must not look like a successful response. */
	if (out_len && dcp->push_out_prefill)
		memcpy(out_data + in_len, dcp->push_out_prefill, out_len);
	else if (out_len)
		memset(out_data + in_len, dcp_is_ext26(dcp) ? 0 : 0xff, out_len);

	trace_iomfb_push(dcp, call, context, offset, depth);

	ch->callbacks[depth] = cb;
	ch->cookies[depth] = cookie;
	ch->output[depth] = out + sizeof(header) + in_len;
	ch->cb_reply[depth] = NULL;
	ch->cb_reply_len[depth] = 0;
	ch->header[depth] = header;
	ch->end[depth] = offset + ALIGN(data_len, DCP_PACKET_ALIGNMENT);
	ch->command[depth] = true;

	if (dcp_is_ext26(dcp))
		dma_wmb();
	ret = dcp_send_message_ret(dcp, IOMFB_ENDPOINT,
				       dcpep_msg(context, data_len, offset));
	if (ret && unwind_on_err && ch->depth == depth + 1) {
		ch->callbacks[depth] = NULL;
		ch->cookies[depth] = NULL;
		ch->output[depth] = NULL;
		ch->end[depth] = 0;
		smp_store_release(&ch->depth, depth);
		iomfb_channels_idle_wake(dcp);
	}
	/* Only a successful transport send can establish the readiness boundary. */
	if (dcp_is_ext26(dcp) && !memcmp(call->tag, "A473", 4) && in_len == 16 &&
	    get_unaligned_le64(data) == 1) {
		bool sent = !READ_ONCE(dcp->crashed) && !READ_ONCE(dcp->quiescing) &&
			    !READ_ONCE(dcp->ext26_blocked);

		WRITE_ONCE(dcp->ext26_power_ns, sent ? ktime_get_ns() : 0);
		WRITE_ONCE(dcp->ext26_power_sent, sent);
	}
	return ret;
}

int dcp_push_try(struct apple_dcp *dcp, bool oob,
		 const struct dcp_method_entry *call, u32 in_len, u32 out_len,
		 void *data, dcp_callback_t cb, void *cookie)
{
	/* Reply chains stay on the serialized receiver; callers enqueue copies. */
	if (iomfb_uses_queue(dcp) && READ_ONCE(dcp->iomfb.owner) != current)
		return iomfb_queue_command(dcp, oob, call, in_len, out_len,
					   data, cb, cookie);

	dcp_push_context(dcp, dcp_call_context(dcp, oob), call,
			 in_len, out_len, data, cb, cookie, false);
	return 0;
}

#if IS_ENABLED(CONFIG_DRM_APPLE_KUNIT_TEST)
int iomfb_test_push_context(struct apple_dcp *dcp, enum dcp_context_id context,
			    const struct dcp_method_entry *call, u32 in_len,
			    u32 out_len, void *data, dcp_callback_t cb,
			    void *cookie, bool unwind_on_err)
{
	return dcp_push_context(dcp, context, call, in_len, out_len, data, cb,
				cookie, unwind_on_err);
}
#endif

void dcp_push(struct apple_dcp *dcp, bool oob,
	      const struct dcp_method_entry *call, u32 in_len, u32 out_len,
	      void *data, dcp_callback_t cb, void *cookie)
{
	if (dcp_push_try(dcp, oob, call, in_len, out_len, data, cb, cookie))
		WRITE_ONCE(dcp->crashed, true);
}

/*
 * Push one command on the independent OOB command stream while a transaction
 * on the command stream is still pending (dcp_push() would queue it behind
 * that transaction). For queries the firmware serves concurrently, such as a
 * paired modeset's DSC handoff while the primary's A413 waits for its peer.
 */
int dcp_push_oob_concurrent(struct apple_dcp *dcp, const struct dcp_method_entry *call,
			    u32 in_len, u32 out_len, void *data, dcp_callback_t cb,
			    void *cookie)
{
	int ret = 0;

	mutex_lock(&dcp->iomfb.lock);
	if (READ_ONCE(dcp->crashed) || dcp->iomfb.stopped) {
		ret = -ESHUTDOWN;
	} else if (dcp->ch_oobcmd.depth || dcp->ch_oobcb.depth || dcp->ch_oobasync.depth ||
		   READ_ONCE(dcp->iomfb.owner)) {
		ret = -EBUSY;
	} else {
		WRITE_ONCE(dcp->iomfb.owner, current);
		dcp_push_context(dcp, dcp_call_context(dcp, true), call,
				 in_len, out_len, data, cb, cookie, false);
		WRITE_ONCE(dcp->iomfb.owner, NULL);
	}
	mutex_unlock(&dcp->iomfb.lock);
	return ret;
}

/* A nested query must return on the firmware-initiated stream it answers. */
int dcp_push_nested(struct apple_dcp *dcp, enum dcp_context_id origin,
		    const struct dcp_method_entry *call, u32 in_len, u32 out_len,
		    void *data, dcp_callback_t cb, void *cookie)
{
	enum dcp_context_id context;
	struct dcp_channel *ch;

	if (READ_ONCE(dcp->iomfb.owner) != current || READ_ONCE(dcp->crashed))
		return -ESHUTDOWN;
	switch (origin) {
	case DCP_CONTEXT_CB:
	case DCP_CONTEXT_OOBCB:
		context = origin;
		break;
	case DCP_CONTEXT_ASYNC:
		context = DCP_CONTEXT_ASYNC_CB;
		break;
	case DCP_CONTEXT_OOBASYNC:
		context = DCP_CONTEXT_OOBASYNC_CB;
		break;
	default:
		return -EINVAL;
	}
	ch = dcp_get_channel(dcp, context);
	if (!ch || !ch->depth || ch->depth >= DCP_MAX_CALL_DEPTH ||
	    (u64)sizeof(struct dcp_packet_header) + in_len + out_len > 0x8000)
		return -EINVAL;
	dcp_push_context(dcp, context, call, in_len, out_len, data, cb, cookie,
			 false);
	return READ_ONCE(dcp->crashed) ? -EPROTO : 0;
}

/* Parse a callback tag "D123" into the ID 123. Returns -EINVAL on failure. */
int dcp_parse_tag(char tag[4])
{
	u32 d[3];
	int i;

	if (tag[3] != 'D')
		return -EINVAL;

	for (i = 0; i < 3; ++i) {
		d[i] = (u32)(tag[i] - '0');

		if (d[i] > 9)
			return -EINVAL;
	}

	return d[0] + (d[1] * 10) + (d[2] * 100);
}

/* Ack a callback from the DCP */
void dcp_ack(struct apple_dcp *dcp, enum dcp_context_id context)
{
	struct dcp_channel *ch = dcp_get_channel(dcp, context);

	/* A reset may have discarded the callback before a deferred ack. */
	if (!ch || !ch->depth || ch->depth > DCP_MAX_CALL_DEPTH ||
	    ch->command[ch->depth - 1])
		return;

	/*
	 * Track the in-flight ACK before popping ch->depth so a concurrent
	 * iomfb_channels_idle() poll cannot see idle before the ACK is queued
	 * to RTKit, while popping ch->depth before sending so DCP's next
	 * callback cannot race ch->depth.
	 */
	atomic_inc(&dcp->pending_acks);
	dcp_cb_reply_commit(ch, dcp_pop_depth(&ch->depth));
	if (dcp_is_ext26(dcp))
		dma_wmb();
	dcp_send_message(dcp, IOMFB_ENDPOINT,
			 dcpep_ack(context));
	/* Order dcp_send_message() before publishing pending_acks == 0. */
	smp_mb__before_atomic();
	atomic_dec(&dcp->pending_acks);
	iomfb_channels_idle_wake(dcp);
}

/*
 * Helper to send a DRM hotplug event. The DCP is accessed from a single
 * (RTKit) thread. To handle hotplug callbacks, we need to call
 * drm_kms_helper_hotplug_event, which does an atomic commit (via DCP) and
 * waits for vblank (a DCP callback). That means we deadlock if we call from
 * the RTKit thread! Instead, move the call to another thread via a workqueue.
 */
bool dcp_crtc_can_retrain(struct drm_crtc *crtc, struct apple_connector *connector)
{
	struct platform_device *pdev = READ_ONCE(connector->dcp);
	struct apple_dcp_typec_route *route;
	struct apple_dcp *dcp;

	if (!connector->port_encoder)
		return true;
	if (!pdev)
		return false;
	dcp = platform_get_drvdata(pdev);
	route = READ_ONCE(dcp->active_typec_route);
	if (!dcp_typec_follows_crtc(dcp) || (route && READ_ONCE(route->tunnel)))
		return true;
	/* Rollback HPD must not retry the same failed crossing from another reset. */
	return to_apple_crtc(crtc)->dcp == pdev;
}

/*
 * A Type-C port whose pipelines do not follow their CRTC is driven by the
 * pipeline its route is on; @crtc belonging to another one has lost it.
 */
static bool dcp_crtc_lost_route(struct drm_crtc *crtc, struct apple_connector *connector)
{
	struct platform_device *pdev = READ_ONCE(connector->dcp);

	return connector->port_encoder && pdev &&
	       !dcp_typec_follows_crtc(platform_get_drvdata(pdev)) &&
	       to_apple_crtc(crtc)->dcp != pdev;
}

static int dcp_set_crtc_active(struct apple_connector *connector,
			       struct drm_crtc *crtc,
			       struct drm_modeset_acquire_ctx *ctx, bool active)
{
	struct drm_connector_state *conn_state;
	struct drm_crtc_state *crtc_state;
	struct drm_atomic_commit *state;
	int ret;

	state = drm_atomic_commit_alloc(crtc->dev);
	if (!state)
		return -ENOMEM;
	state->acquire_ctx = ctx;
	crtc_state = drm_atomic_get_crtc_state(state, crtc);
	if (IS_ERR(crtc_state)) {
		ret = PTR_ERR(crtc_state);
		goto out;
	}
	if (active && connector) {
		conn_state = drm_atomic_get_connector_state(state, &connector->base);
		if (IS_ERR(conn_state)) {
			ret = PTR_ERR(conn_state);
			goto out;
		}
		conn_state->link_status = DRM_LINK_STATUS_GOOD;
	}
	crtc_state->active = active;
	ret = drm_atomic_commit(state);
out:
	drm_atomic_commit_put(state);
	return ret;
}

static bool dcp_mode_settable(struct apple_dcp *dcp,
			      const struct drm_display_mode *mode);
static int dcp_external_commit_relink(struct apple_connector *connector,
				      struct drm_crtc *crtc,
				      struct drm_modeset_acquire_ctx *ctx);

static int dcp_release_crtc(struct drm_crtc *crtc, struct drm_modeset_acquire_ctx *ctx)
{
	struct drm_mode_set set = { .crtc = crtc };

	return drm_atomic_helper_set_config(&set, ctx);
}

/*
 * @power_cycle: the firmware powered the pipe down with the lost link, so a
 * modeset alone cannot bring it back. Turn the CRTC off and on instead, which
 * reconnects the DPTX and powers the pipe on before the mode is set.
 */
static int dcp_retrain_active_crtc(struct apple_connector *connector,
				   struct apple_dcp *dcp, bool power_cycle)
{
	struct drm_device *dev = connector->base.dev;
	struct drm_modeset_acquire_ctx ctx;
	struct drm_crtc *crtc;
	int ret;

	DRM_MODESET_LOCK_ALL_BEGIN(dev, ctx, 0, ret);

	/*
	 * A queued READY can wait here behind a layout-changing commit. That
	 * commit withdraws the native26 catalogue and queues rediscovery; the
	 * reconnect can already have cleared external_stopped again. Recheck
	 * catalogue admission under the modeset locks, before resetting a CRTC
	 * against a mode that mode_fixup must reject. A completed modeset also
	 * needs no replay. Rediscovery's READY will retry when modes are admitted.
	 */
	crtc = connector->base.state ? connector->base.state->crtc : NULL;
	if (crtc && crtc->state && crtc->state->active &&
	    dcp_crtc_lost_route(crtc, connector)) {
		/*
		 * The port's route moved to another pipeline (an HDMI display
		 * took the hybrid): this CRTC cannot drive the display any
		 * more, and a reset would only be refused.  Release it, so the
		 * hotplug that follows lets the compositor pair the display
		 * with the pipeline that now drives it, and this pipeline's
		 * own display with this CRTC.
		 */
		ret = dcp_release_crtc(crtc, &ctx);
	} else if (dcp_is_ext26(dcp) && crtc && crtc->state &&
		   (READ_ONCE(dcp->mode_state.valid) ||
		    !dcp_has_mode(dcp, &crtc->state->mode))) {
		if (READ_ONCE(dcp->mode_state.valid))
			connector->base.state->link_status = DRM_LINK_STATUS_GOOD;
		ret = 0;
	} else if (dcp_ext_relinks(dcp) && crtc && crtc->state && crtc->state->active &&
		   !dcp_mode_settable(dcp, dcp_crtc_phys_mode(crtc->state)) &&
		   !dcp_typec_follows_crtc(dcp)) {
		/*
		 * The display's mode list lacks the CRTC's mode: a sink just woken
		 * lists its base modes first. Its own HPD pulse or the link recovery
		 * reads the full list; until then a reset is refused by mode_fixup.
		 */
		ret = -ENOENT;
	} else if (crtc && crtc->state && crtc->state->active &&
		   dcp_crtc_can_retrain(crtc, connector) && power_cycle) {
		/* A commit that held the locks first may have set the mode. */
		if (READ_ONCE(dcp->mode_state.valid)) {
			connector->base.state->link_status = DRM_LINK_STATUS_GOOD;
			ret = 0;
		} else {
			ret = dcp_set_crtc_active(NULL, crtc, &ctx, false);
			if (!ret && !crtc->state->active)
				ret = dcp_set_crtc_active(connector, crtc, &ctx, true);
			if (!ret && !READ_ONCE(dcp->mode_state.valid))
				connector->base.state->link_status = DRM_LINK_STATUS_BAD;
		}
	} else if (crtc && crtc->state && crtc->state->active &&
		   dcp_crtc_can_retrain(crtc, connector)) {
		ret = dcp_external_commit_relink(connector, crtc, &ctx);
		if (!ret && !READ_ONCE(dcp->mode_state.valid))
			connector->base.state->link_status = DRM_LINK_STATUS_BAD;
	} else {
		ret = 0;
	}

	DRM_MODESET_LOCK_ALL_END(dev, ctx, ret);

	return ret;
}

void dcp_handle_hotplug_actions(struct apple_dcp *dcp, unsigned int action)
{
	if (action & DCP_HOTPLUG_VBLANK)
		schedule_work(&dcp->vblank_wq);
	if ((action & DCP_HOTPLUG_NOTIFY) && dcp->connector)
		dcp_queue_hotplug(dcp->connector);
}

void dcp_retrain_oob(struct apple_connector *connector)
{
	struct platform_device *pdev = READ_ONCE(connector->dcp);
	struct apple_dcp *dcp;

	/* a Type-C port with no pipeline behind it has nothing to retrain */
	if (!pdev || !READ_ONCE(connector->connected))
		return;
	dcp = platform_get_drvdata(pdev);

	/*
	 * Bringing up another high-speed Type-C route can disturb an active DPTX
	 * stream without changing its HPD state.  Invalidate the IOMFB mode and
	 * use the normal hotplug worker to replay the active CRTC from process
	 * context; sending a synthetic disconnect would tear down the connector.
	 */
	dcp_mode_invalidate(&dcp->mode_state);
	dcp_queue_hotplug(connector);
}

static void dcp_clear_connector_edid(struct apple_connector *connector)
{
	lockdep_assert_held(&connector->base.dev->mode_config.mutex);
	drm_edid_connector_update(&connector->base, NULL);
	drm_edid_free(connector->drm_edid);
	connector->drm_edid = NULL;
	connector->drm_edid_firmware_derived = false;
}

static void dcp_consume_edid_invalidation(struct apple_connector *connector)
{
	lockdep_assert_held(&connector->base.dev->mode_config.mutex);
	/* Preserve a disconnect even if the port reconnected before probing. */
	if (xchg(&connector->edid_invalidation_pending, false))
		dcp_clear_connector_edid(connector);
}

/*
 * The external H17P pipeline learns the modes of each cable connection from
 * firmware messages that can lag the link; see dcp-announce.h.
 */
static bool dcp_announce_gated(struct apple_dcp *dcp,
			       struct apple_connector *connector)
{
	return dcp->hw.iomfb_method_profile == DCP_IOMFB_METHODS_H17P_EXTERNAL &&
	       READ_ONCE(dcp->connector) == connector;
}

/*
 * Queue the timeout work of a held connection: at once for a hold whose
 * timeout has not started for the current cable generation, as only that
 * work starts it.
 */
void dcp_announce_arm(struct apple_dcp *dcp)
{
	struct dcp_announce *a = &dcp->announce;
	unsigned long now = jiffies, delay = 0;

	lockdep_assert_held(&dcp->hpd_mutex);
	if (a->stopped || !a->holding)
		return;
	if (a->timed && a->generation == dcp->typec_generation &&
	    time_before(now, a->deadline))
		delay = a->deadline - now;
	mod_delayed_work(system_freezable_wq, &dcp->announce_wq, delay);
}

/*
 * Evaluate what DRM is to report for the connection.  @start starts the
 * timeout of a held connection; only the timeout work does that.
 */
static enum dcp_announce_status
dcp_announce_eval(struct apple_dcp *dcp, struct apple_connector *connector,
		  bool start)
{
	struct dcp_announce *a = &dcp->announce;
	struct dcp_announce_facts facts = {
		.generation = dcp->typec_generation,
		.connected = READ_ONCE(connector->connected),
		.present = !READ_ONCE(dcp->external_physically_absent),
		.failed = READ_ONCE(dcp->external_error) || READ_ONCE(dcp->crashed),
		.lost = dcp_announce_lost(a, dcp->typec_generation),
	};
	enum dcp_announce_status status;
	unsigned long now = jiffies;
	bool held = a->holding, announced = a->announced;

	lockdep_assert_held(&dcp->hpd_mutex);
	if (facts.connected && facts.present && !facts.failed)
		facts.ready = dcp_external_modes_ready(dcp);
	status = dcp_announce_update(a, &facts, now);
	if (status == DCP_ANNOUNCE_HOLD) {
		if (start)
			dcp_announce_start(a, now);
		dcp_announce_arm(dcp);
	} else if (held) {
		/* The hold ended: its timeout work has nothing left to do. */
		cancel_delayed_work(&dcp->announce_wq);
		if (status == DCP_ANNOUNCE_CONNECTED && !facts.ready && !facts.failed)
			dev_info(dcp->dev, "display modes not ready after %u ms\n",
				 announced ? DCP_ANNOUNCE_RESUME_TIMEOUT_MS :
				 DCP_ANNOUNCE_TIMEOUT_MS);
	}
	return status;
}

/*
 * Evaluate the connection outside the hotplug worker.  An event that this
 * makes owed is the worker's to send, so queue it, unless the announcement
 * is stopped: dcp_enable_typec_work() queues it then.
 */
static void dcp_announce_poll(struct apple_dcp *dcp, struct apple_connector *connector,
			      bool start)
{
	bool owed = dcp_announce_owed(&dcp->announce);

	dcp_announce_eval(dcp, connector, start);
	if (!owed && dcp_announce_owed(&dcp->announce) && !dcp->announce.stopped)
		schedule_work(&connector->hotplug_wq);
}

/*
 * The timeout of a held connection.  It runs on the freezable workqueue, as
 * the link work does, so the timeout of a hold starts here, once the link
 * can come back for the hold's generation.  Everything it does is under
 * hpd_mutex: a hold that ended meanwhile, or an announcement stopped for
 * teardown or sleep, gets nothing more from here.
 */
void dcp_announce_work(struct work_struct *work)
{
	struct apple_dcp *dcp = container_of(to_delayed_work(work), struct apple_dcp,
					     announce_wq);
	struct apple_connector *con = READ_ONCE(dcp->connector);

	scoped_guard(mutex, &dcp->hpd_mutex) {
		if (dcp->announce.holding && !dcp->announce.stopped && con &&
		    dcp_announce_gated(dcp, con) &&
		    READ_ONCE(con->dcp) == to_platform_device(dcp->dev))
			dcp_announce_poll(dcp, con, true);
	}
	dcp_test_point(dcp, DCP_TEST_ANNOUNCE_TIMER_DONE);
}

/* The connection state DRM reports for @connector. */
bool dcp_connector_connected(struct apple_connector *connector)
{
	struct platform_device *pdev = READ_ONCE(connector->dcp);
	struct apple_dcp *dcp = pdev ? platform_get_drvdata(pdev) : NULL;

	if (!dcp || !dcp_announce_gated(dcp, connector)) {
		/*
		 * A display behind a Thunderbolt tunnel whose catalog has no
		 * usable timing (every colour element virtual: no pixel clock
		 * yet) is not reported: compositors abort on a connected output
		 * without a mode. The catalog that brings modes ends with the
		 * firmware's hotplug notification, which probes again.
		 */
		if (dcp && READ_ONCE(connector->connected) && dcp_is_usb4_output(dcp) &&
		    !READ_ONCE(dcp->nr_modes)) {
			dev_dbg_ratelimited(dcp->dev,
					    "tunnel display without usable modes: reported disconnected\n");
			return false;
		}
		return READ_ONCE(connector->connected);
	}

	guard(mutex)(&dcp->hpd_mutex);
	dcp_announce_poll(dcp, connector, false);
	return dcp->announce.announced;
}

/* The CRTC userspace keeps active on @connector while its link is down. */
static struct drm_crtc *dcp_external_unlinked_crtc(struct apple_dcp *dcp,
						   struct apple_connector *connector)
{
	struct drm_connector_state *conn_state = connector->base.state;
	struct drm_crtc *crtc = conn_state ? conn_state->crtc : NULL;

	drm_modeset_lock_assert_held(&connector->base.dev->mode_config.connection_mutex);
	if (!crtc || !crtc->state || !crtc->state->active ||
	    READ_ONCE(dcp->mode_state.valid))
		return NULL;
	return crtc;
}

static bool dcp_external_needs_relink(struct apple_dcp *dcp,
				      struct apple_connector *connector)
{
	struct drm_device *dev = connector->base.dev;
	struct drm_modeset_acquire_ctx ctx;
	bool unlinked = false;
	int ret;

	DRM_MODESET_LOCK_ALL_BEGIN(dev, ctx, 0, ret);
	unlinked = !!dcp_external_unlinked_crtc(dcp, connector);
	DRM_MODESET_LOCK_ALL_END(dev, ctx, ret);

	return unlinked;
}

/* Commit @crtc with its mode set again and the link of @connector good. */
static int dcp_external_commit_relink(struct apple_connector *connector,
				      struct drm_crtc *crtc,
				      struct drm_modeset_acquire_ctx *ctx)
{
	struct drm_connector_state *conn_state;
	struct drm_crtc_state *crtc_state;
	struct drm_atomic_commit *state;
	int ret;

	state = drm_atomic_commit_alloc(crtc->dev);
	if (!state)
		return -ENOMEM;
	state->acquire_ctx = ctx;
	crtc_state = drm_atomic_get_crtc_state(state, crtc);
	if (IS_ERR(crtc_state)) {
		ret = PTR_ERR(crtc_state);
		goto out;
	}
	conn_state = drm_atomic_get_connector_state(state, &connector->base);
	if (IS_ERR(conn_state)) {
		ret = PTR_ERR(conn_state);
		goto out;
	}
	crtc_state->connectors_changed = true;
	conn_state->link_status = DRM_LINK_STATUS_GOOD;
	ret = drm_atomic_commit(state);
out:
	drm_atomic_commit_put(state);

	return ret;
}

/*
 * Set the mode of the CRTC userspace keeps active on @connector again.  If
 * that fails, or leaves the link down, mark the link bad and lose the
 * connection of cable generation @generation.  Both are decided under the
 * modeset locks, so a CRTC that userspace switches off is either switched
 * off first and left alone, or found lost by dcp_external_crtc_released().
 *
 * Returns the error that lost the connection, or 0.
 */
static int dcp_external_reset_crtc(struct apple_dcp *dcp,
				   struct apple_connector *connector, u64 generation)
{
	struct drm_device *dev = connector->base.dev;
	struct drm_modeset_acquire_ctx ctx;
	struct drm_crtc *crtc;
	int ret, err = 0;

	DRM_MODESET_LOCK_ALL_BEGIN(dev, ctx, 0, ret);

	err = 0;
	crtc = dcp_external_unlinked_crtc(dcp, connector);
	if (!crtc)
		goto unlock;
	ret = dcp_external_commit_relink(connector, crtc, &ctx);
	if (ret == -EDEADLK)
		goto unlock;
	if (!ret && READ_ONCE(dcp->mode_state.valid))
		goto unlock;

	err = ret ?: -EIO;
	ret = 0;
	scoped_guard(mutex, &dcp->hpd_mutex) {
		if (generation == dcp->typec_generation) {
			connector->base.state->link_status = DRM_LINK_STATUS_BAD;
			dcp_announce_lose(&dcp->announce, generation);
			/* The caller's event is the one this owes. */
			dcp_announce_notify(&dcp->announce,
					    dcp_announce_eval(dcp, connector, false));
		} else {
			/* A newer connection gets a link of its own. */
			err = 0;
		}
	}
unlock:
	DRM_MODESET_LOCK_ALL_END(dev, ctx, ret);

	return ret ?: err;
}

/*
 * The link of an external display came back, or was disturbed, under a CRTC
 * that userspace keeps active.  Userspace sees the display it had and need
 * not set its mode again, so set it here.  A mode that needs its link
 * proven, such as the 180 Hz exception mode, is admitted only against the
 * EDID a probe read for the current cable generation (see
 * dcp_180hz_mode_current()), so probe first, as userspace would.
 *
 * A link that cannot be set up again is marked bad, and the connection is
 * lost: reported gone until userspace releases the CRTC, see
 * dcp-announce.h.  The caller sends the hotplug event.
 */
static void dcp_external_relink(struct apple_dcp *dcp,
				struct apple_connector *connector)
{
	struct drm_device *dev = connector->base.dev;
	u64 generation;
	int ret;

	if (!dcp_external_needs_relink(dcp, connector))
		return;

	scoped_guard(mutex, &dcp->hpd_mutex)
		generation = dcp->typec_generation;
	scoped_guard(mutex, &dev->mode_config.mutex)
		connector->base.funcs->fill_modes(&connector->base,
						  dev->mode_config.max_width,
						  dev->mode_config.max_height);

	ret = dcp_external_reset_crtc(dcp, connector, generation);
	if (ret)
		dev_warn(dcp->dev, "display link not restored (%d), reporting it disconnected\n",
			 ret);
}

/*
 * The CRTC of the external display was switched off.  If its connection was
 * lost, report the display again, as a new connection, once per cable
 * generation (see dcp_announce_retry()).
 */
void dcp_external_crtc_released(struct apple_dcp *dcp)
{
	struct apple_connector *con = READ_ONCE(dcp->connector);

	guard(mutex)(&dcp->hpd_mutex);
	if (dcp_announce_retry(&dcp->announce, dcp->typec_generation) &&
	    !dcp->announce.stopped && con &&
	    READ_ONCE(con->dcp) == to_platform_device(dcp->dev))
		schedule_work(&con->hotplug_wq);
}

static void dcp_notify_hotplug(struct apple_connector *connector)
{
	/* Same-state retrains also need a notification after refreshing status. */
	if (!(connector->base.polled & DRM_CONNECTOR_POLL_HPD) ||
	    !drm_connector_helper_hpd_irq_event(&connector->base))
		drm_kms_helper_connector_hotplug_event(&connector->base);
}

void apple_connector_release_crtc(struct work_struct *work)
{
	struct apple_connector *connector =
		container_of(work, struct apple_connector, release_crtc_wq);
	struct drm_connector *conn = &connector->base;
	struct drm_device *dev = conn->dev;
	struct drm_modeset_acquire_ctx ctx;
	struct drm_crtc *crtc = NULL;
	struct platform_device *pdev;
	struct apple_dcp *dcp;
	int ret;

	/*
	 * A DRM master, a compositor, owns the configuration and has been sent
	 * the hotplug: the CRTC is its to turn off. Turned off here, behind its
	 * back, the frame it has in flight asks for a flip event on a CRTC that
	 * is off now, which drm_atomic_crtc_check() refuses. That commit carries
	 * every CRTC of the device, so all of its displays stay dark. A commit
	 * that gives the CRTC to another port takes it from this one
	 * (apple_drm_take_unplugged_crtcs()). Without a master the CRTC is
	 * released here; the master lock, held as drm_master_internal_acquire()
	 * does, keeps one from starting meanwhile.
	 */
	mutex_lock(&dev->master_mutex);
	if (dev->master) {
		mutex_unlock(&dev->master_mutex);
		return;
	}

	DRM_MODESET_LOCK_ALL_BEGIN(dev, ctx, 0, ret);

	pdev = READ_ONCE(connector->dcp);
	dcp = pdev ? platform_get_drvdata(pdev) : NULL;
	crtc = NULL;
	if (!READ_ONCE(connector->connected) &&
	    !(dcp && READ_ONCE(dcp->connector) == connector &&
	      READ_ONCE(dcp->typec_cable_connected)) && conn->state)
		crtc = conn->state->crtc;
	if (crtc)
		ret = dcp_release_crtc(crtc, &ctx);

	DRM_MODESET_LOCK_ALL_END(dev, ctx, ret);
	mutex_unlock(&dev->master_mutex);

	if (ret)
		drm_dbg_kms(dev, "[CONNECTOR:%d:%s] could not release its CRTC: %d\n",
			    conn->base.id, conn->name, ret);
	else if (crtc)
		dcp_notify_hotplug(connector);
}

enum dcp_hotplug_reason {
	DCP_HOTPLUG_READY = BIT(0),
	DCP_HOTPLUG_ROUTE_FAILURE = BIT(1),
};

void dcp_queue_hotplug(struct apple_connector *connector)
{
	atomic_or(DCP_HOTPLUG_READY, &connector->hotplug_reasons);
	schedule_work(&connector->hotplug_wq);
}

void dcp_route_failure_notify(struct apple_connector *connector)
{
	/* A failed reset queues notification only; real readiness wins coalescing. */
	atomic_or(DCP_HOTPLUG_ROUTE_FAILURE, &connector->hotplug_reasons);
	schedule_work(&connector->hotplug_wq);
}

/*
 * A sink that drops its link and raises IRQ_HPD after every training (seen
 * with a dual-pipe monitor after a modeset from the kernel console during a
 * hibernation entry) turns each hotplug into a retrain and each
 * retrain into a hotplug, every 0.4-1.2 s, until the Type-C controller gives
 * up on the cable.  The worker retrains at most DCP_HOTPLUG_RETRAIN_MAX times
 * in a DCP_HOTPLUG_RETRAIN_WINDOW that starts with its first retrain and is
 * not extended by refused requests, so a storm is bounded to that rate and
 * never stops the retrains for good.  Past the limit the link status stays
 * BAD (userspace still gets every hotplug event and may set a mode); when the
 * window ends, one more retrain is tried if the sink is still connected.
 *
 * A disconnect lasting DCP_HOTPLUG_REPLUG_GAP or longer is a real replug and
 * starts a fresh window.  A completed modeset does not: in the storm every
 * compositor modeset completed before the sink dropped the link again.
 */
#define DCP_HOTPLUG_RETRAIN_MAX		5
#define DCP_HOTPLUG_RETRAIN_WINDOW	(30 * HZ)
#define DCP_HOTPLUG_REPLUG_GAP		(3 * HZ)

static void dcp_hotplug_retrain_reset(struct apple_dcp *dcp, const char *why)
{
	if (dcp->hotplug_retrain_stopped)
		dev_dbg(dcp->dev, "hotplug: link retrains resumed (%s)\n", why);
	dcp->hotplug_retrain_stopped = false;
	dcp->hotplug_retrains = 0;
}

/* Called from the connector's hotplug work only, which serializes it. */
static void dcp_hotplug_retrain_note(struct apple_dcp *dcp, bool connected)
{
	unsigned long now = jiffies;

	if (!connected) {
		if (!dcp->hotplug_disconnect_at)
			dcp->hotplug_disconnect_at = now ?: 1;
		return;
	}
	if (dcp->hotplug_disconnect_at &&
	    time_after_eq(now, dcp->hotplug_disconnect_at + DCP_HOTPLUG_REPLUG_GAP))
		dcp_hotplug_retrain_reset(dcp, "replug");
	dcp->hotplug_disconnect_at = 0;
}

static bool dcp_hotplug_retrain_allowed(struct apple_dcp *dcp)
{
	unsigned long now = jiffies;

	if (dcp->hotplug_retrains &&
	    time_after_eq(now, dcp->hotplug_retrain_since + DCP_HOTPLUG_RETRAIN_WINDOW))
		dcp_hotplug_retrain_reset(dcp, "window over");
	if (dcp->hotplug_retrain_stopped)
		return false;
	if (!dcp->hotplug_retrains)
		dcp->hotplug_retrain_since = now;
	if (++dcp->hotplug_retrains > DCP_HOTPLUG_RETRAIN_MAX) {
		dcp->hotplug_retrain_stopped = true;
		dev_warn(dcp->dev,
			 "hotplug: %u link retrains within %u s, the sink keeps dropping the link; next kernel retrain when the window ends\n",
			 DCP_HOTPLUG_RETRAIN_MAX,
			 jiffies_to_msecs(DCP_HOTPLUG_RETRAIN_WINDOW) / 1000);
		mod_delayed_work(system_freezable_wq, &dcp->hotplug_retrain_retry_wq,
				 dcp->hotplug_retrain_since + DCP_HOTPLUG_RETRAIN_WINDOW - now);
		return false;
	}
	return true;
}

static bool dcp_hotplug_mark_bad(struct apple_dcp *dcp, struct apple_connector *connector)
{
	struct drm_connector *conn = &connector->base;
	struct drm_modeset_lock *lock = &conn->dev->mode_config.connection_mutex;
	bool retrain;

	if (connector != dcp->fixed_connector ||
	    dcp->fixed_connector_type != DRM_MODE_CONNECTOR_HDMIA) {
		drm_connector_set_link_status_property(conn, DRM_MODE_LINK_STATUS_BAD);
		return true;
	}

	/*
	 * The HDMI sink can announce its modes before the first modeset.
	 * Until a CRTC is assigned there is no link to lose. A spurious BAD
	 * here would be inherited by the first atomic commit. Check the
	 * assignment and update link status under the same lock, since a
	 * modeset may have completed while the hotplug worker waited.
	 */
	drm_modeset_lock(lock, NULL);
	retrain = conn->state && conn->state->crtc &&
		  !READ_ONCE(dcp->mode_state.valid) && !READ_ONCE(dcp->mode_state.changing);
	if (retrain)
		conn->state->link_status = DRM_LINK_STATUS_BAD;
	drm_modeset_unlock(lock);

	return retrain;
}

void dcp_hotplug(struct work_struct *work)
{
	struct apple_connector *connector;
	struct platform_device *pdev;
	struct apple_dcp *dcp;
	bool connected, gated;
	bool notify_only;
	unsigned int reasons;
	int ret;

	connector = container_of(work, struct apple_connector, hotplug_wq);
	reasons = atomic_xchg(&connector->hotplug_reasons, 0);
	notify_only = (reasons & DCP_HOTPLUG_ROUTE_FAILURE) &&
		      !(reasons & DCP_HOTPLUG_READY);
	scoped_guard(mutex, &connector->base.dev->mode_config.mutex)
		dcp_consume_edid_invalidation(connector);

	pdev = READ_ONCE(connector->dcp);
	if (!pdev) {	/* a Type-C port unrouted after this was queued */
		scoped_guard(mutex, &connector->base.dev->mode_config.mutex) {
			if (!READ_ONCE(connector->dcp) && connector->drm_edid_firmware_derived) {
				drm_edid_connector_update(&connector->base, NULL);
				connector->drm_edid_firmware_derived = false;
			}
		}
		dcp_notify_hotplug(connector);
		apple_connector_backlight_sync(connector);
		/* The display left: another may get its pair back. */
		dcp_peer_limit_update_v27(connector->base.dev);
		return;
	}
	dcp = platform_get_drvdata(pdev);
	dev_dbg(dcp->dev, "%s() connected:%d valid_mode:%d nr_modes:%u\n", __func__,
		 connector->connected, READ_ONCE(dcp->mode_state.valid), dcp->nr_modes);
	if (READ_ONCE(dcp->mode_state.valid))
		dcp->tunnel_power_cycles = 0;
	/*
	 * T604x: HPD went low, as when a sink just woken asserts it again with its full
	 * mode list: the plug that follows reads that list, so a link recovery
	 * pending for the old one would only take the new link down.
	 */
	if (!READ_ONCE(connector->connected) && dcp_ext_relinks(dcp))
		cancel_delayed_work(&dcp->link_recovery_wq);

	/* An unplugged sink ends its HDCP session; a new link brings another. */
	if (!READ_ONCE(connector->connected)) {
		WRITE_ONCE(dcp->hdmi_hpd_retrain, false);
		dcp_hdcp_link_changed(dcp);
	}

	scoped_guard(mutex, &connector->base.dev->mode_config.mutex) {
		if (READ_ONCE(connector->dcp) == pdev)
			dcp_update_connector_dimensions(dcp, &connector->base);
		if (!READ_ONCE(connector->connected))
			dcp_clear_connector_edid(connector);
	}
	dcp_hotplug_retrain_note(dcp, READ_ONCE(connector->connected));

	gated = dcp_announce_gated(dcp, connector);
	if (gated) {
		enum dcp_announce_status status;
		bool notify;

		scoped_guard(mutex, &dcp->hpd_mutex) {
			status = dcp_announce_eval(dcp, connector, false);
			notify = dcp_announce_notify(&dcp->announce, status);
			connected = dcp->announce.announced;
		}
		/* The last missing fact or the timeout queues this work again. */
		if (!notify)
			return;
	} else {
		connected = READ_ONCE(connector->connected);
	}

	/*
	 * DCP defers link training until we set a display mode. But we set
	 * display modes from atomic_flush, so userspace needs to trigger a
	 * flush, or the CRTC gets no signal.
	 */
	if (gated) {
		if (!notify_only && connector->base.state &&
		    !READ_ONCE(dcp->mode_state.valid) && connected)
			dcp_external_relink(dcp, connector);
	} else if (!notify_only && connector->base.state &&
		   !READ_ONCE(dcp->mode_state.valid) && connected &&
		   /*
		    * Not for a Type-C CRTC powered off with the display
		    * attached: it has no link, and dcp_poweron() retrains one
		    * on wake. A link reported bad then makes wlroots replace
		    * the output on wake, which powers the CRTC off and on
		    * again, and that wake does the same, forever.
		    */
		   !READ_ONCE(dcp->typec_crtc_off) &&
		   /*
		    * Nor while a Type-C CRTC enable runs: dcp_poweron() reconnects
		    * the link, and the HPD that answers it comes before the mode
		    * set of that enable, not after a failed one. A bad link there
		    * makes wlroots destroy the output it is enabling, which
		    * disables the CRTC, and the next enable does the same, forever.
		    */
		   !READ_ONCE(dcp->typec_enable_pending) &&
		   !READ_ONCE(dcp->mode_state.changing) &&
		   /*
		    * Nor for a panel back with the lid open, after its pipe
		    * drove a Type-C display: it has no link to retrain, and
		    * its compositor sets its mode anew.
		    */
		   !(dcp->clamshell && connector == dcp->fixed_connector) &&
		   /* T6040 S2R: applied again once the link work is through. */
		   !READ_ONCE(dcp->ext_relinking) &&
		   (!dcp_uses_t6020_tunnel_flow(dcp) ||
		    dcp->tunnel_power_cycles < DCP_TUNNEL_POWER_CYCLES)) {
		bool tunnel_cycle = dcp_uses_t6020_tunnel_flow(dcp);
		bool hdmi_cycle = xchg(&dcp->hdmi_hpd_retrain, false);
		bool power_cycle = tunnel_cycle || hdmi_cycle;

		/*
		 * A rebuilt T6020 tunnel is power cycled here; a link reported
		 * bad would only have userspace retry the modeset that fails.
		 * A fixed HDMI display whose HPD returned while DCP kept its
		 * link active also needs a CRTC power cycle: a modeset alone
		 * hits DCP's "Already set" fast path and never retrains the
		 * DP-to-HDMI converter, while marking the link bad triggers a
		 * redundant userspace modeset.
		 */
		if (tunnel_cycle)
			dcp->tunnel_power_cycles++;
		else if (!hdmi_cycle && !dcp_hotplug_mark_bad(dcp, connector))
			goto notify;

		/*
		 * A short Type-C route interruption can leave the DRM CRTC active
		 * while DCP has discarded its display mode.  Userspace is then free
		 * to keep submitting plane-only commits, none of which retrains the
		 * link.  Re-apply the active CRTC state once the DPTX link-config
		 * callback has completed.
		 */
		ret = dcp_hotplug_retrain_allowed(dcp) ?
		      dcp_retrain_active_crtc(connector, dcp, power_cycle) : 0;
		if (ret == -ENOENT) {
			dev_dbg(dcp->dev, "active CRTC mode not listed yet, retrain deferred\n");
			dcp_link_recovery_schedule(dcp);
		} else if (ret) {
			dev_warn(dcp->dev,
				 "failed to retrain active CRTC after hotplug: %d\n",
				 ret);
			dcp_link_recovery_schedule(dcp);
		}
	}

notify:
	dcp_test_point(dcp, DCP_TEST_HOTPLUG_EVENT);
	if (connected && connector == dcp->fixed_connector)
		dcp_cec_poll_edid(dcp);
	/* The announcement already decided what an H17P external reports. */
	if (gated)
		drm_kms_helper_connector_hotplug_event(&connector->base);
	else
		dcp_notify_hotplug(connector);
	/* after the event, so registering a backlight cannot delay it */
	apple_connector_backlight_sync(connector);
	/* A display came or went: the platform limit may now differ for another. */
	dcp_peer_limit_update_v27(connector->base.dev);
}

/*
 * The H17P external firmware (26.6.2) asks D134 after publishing its
 * external video interface. The observed async record has no input and a
 * four-byte result. Use the existing zero reply for this record only; its
 * feature remains unsupported. The record belongs to the firmware ABI: the
 * method profile is only set for that firmware, which probe has already
 * checked against apple,firmware-version (dcp_h17p_external_supported()).
 */
static bool dcp_external_zero_reply(struct apple_dcp *dcp, int tag,
				    enum dcp_context_id context,
				    u32 in_len, u32 out_len)
{
	return tag == 134 && context == DCP_CONTEXT_ASYNC &&
	       in_len == 0 && out_len == sizeof(u32) &&
	       dcp->hw.iomfb_method_profile ==
	       DCP_IOMFB_METHODS_H17P_EXTERNAL;
}

/*
 * @data points at the record in the shared buffer, which the firmware can
 * rewrite at any time. It is read exactly once, by the copy into the channel's
 * private window; everything below, including every handler, sees only that
 * copy. Handlers build their reply in the copy, and dcp_ack() writes the
 * validated number of reply bytes back to the shared record.
 */
static void dcpep_handle_cb(struct apple_dcp *dcp, enum dcp_context_id context,
			    const void *data, u32 length, u16 offset)
{
	struct device *dev = dcp->dev;
	struct dcp_packet_header *hdr;
	void *record, *in, *out, *shared_out;
	u32 in_len, out_len;
	int tag;
	struct dcp_channel *ch = dcp_get_channel(dcp, context);
	u8 depth;
	bool handled, zero_reply;

	/* The record must lie in the channel window before anything reads it. */
	if (length < sizeof(*hdr) || !ch || !ch->cb_shadow ||
	    ch->depth >= DCP_MAX_CALL_DEPTH ||
	    offset >= DCP_CB_AREA || length > DCP_CB_AREA - offset) {
		dev_err(dev, "invalid IOMFB callback envelope\n");
		dcp->crashed = true;
		return;
	}

	record = ch->cb_shadow + ch->depth * DCP_CB_FRAME_SIZE;
	memcpy(record, data, length);
	memset(record + length, 0, DCP_CB_TAIL);
	hdr = record;
	in_len = hdr->in_len;
	out_len = hdr->out_len;

	if ((u64)sizeof(*hdr) + in_len + out_len > length) {
		dev_err(dev, "short IOMFB callback (%u, %u, length %u)\n",
			in_len, out_len, length);
		dcp->crashed = true;
		return;
	}

	tag = dcp_parse_tag(hdr->tag);

	if (dcp->fw_compat == DCP_FIRMWARE_V_26_6_DESKTOP &&
	    (!iomfb_check_callback_v26_6_desktop(tag, in_len, out_len) ||
	     (u64)sizeof(*hdr) + in_len + out_len != length)) {
		dev_err(dev, "invalid desktop IOMFB callback %d (%u, %u)\n",
			tag, in_len, out_len);
		dcp->crashed = true;
		return;
	}

	handled = tag >= 0 && tag < IOMFB_MAX_CB && dcp->cb_handlers &&
		  dcp->cb_handlers[tag];
	if ((dcp->fw_compat == DCP_FIRMWARE_H17P || dcp->fw_compat == DCP_FIRMWARE_V_27_0) &&
	    (tag < 0 || tag >= IOMFB_MAX_CB ||
	     (u64)sizeof(*hdr) + in_len + out_len != length ||
	     (dcp->hw.iomfb_method_profile != DCP_IOMFB_METHODS_H17G &&
	      handled &&
	      !(dcp->fw_compat == DCP_FIRMWARE_V_27_0 ?
		iomfb_v27_callback_size_valid(tag, in_len, out_len) :
		iomfb_check_callback_h17p(dcp, tag, in_len, out_len))))) {
		dev_err(dev, "unqualified IOMFB callback %d (%u, %u)\n",
			tag, in_len, out_len);
		dcp->crashed = true;
		return;
	}

	in = record + sizeof(*hdr);
	out = in + in_len;
	shared_out = (void *)data + sizeof(*hdr) + in_len;

	dcp_trace_panel_setter(dcp, tag, in, in_len);

	if (!handled) {
		if (dcp_is_ext26(dcp)) {
			dev_err(dev, "native26 unsupported callback D%03d (%u/%u); session retained\n",
				tag, in_len, out_len);
			WRITE_ONCE(dcp->crashed, true);
			complete(&dcp->start_done);
			return;
		}
		zero_reply = dcp_external_zero_reply(dcp, tag, context,
						     in_len, out_len);
		if (!zero_reply &&
		    (!iomfb_uses_queue(dcp) ||
		     !test_and_set_bit(tag, dcp->unknown_callbacks)))
			dev_warn(dev, "received unknown callback %c%c%c%c (%u, %u) context=%u\n",
				 hdr->tag[3], hdr->tag[2], hdr->tag[1], hdr->tag[0],
				 in_len, out_len, context);
		if (dcp->hw.iomfb_method_profile ==
		    DCP_IOMFB_METHODS_H17P_EXTERNAL && !zero_reply) {
			/* Retain the failed session without inventing a successful reply. */
			dcp->crashed = true;
			complete(&dcp->start_done);
			return;
		}
		/*
		 * Drain an unsupported desktop callback too. The outer modeset
		 * must see an error even if firmware accepts the zero reply;
		 * never pop its command before its real ACK arrives.
		 */
		if (dcp->fw_compat == DCP_FIRMWARE_V_26_6_DESKTOP &&
		    READ_ONCE(dcp->desktop->modeset_active))
			WRITE_ONCE(dcp->desktop->modeset_callback_error, true);
		if (dcp->fw_compat == DCP_FIRMWARE_H17P ||
		    dcp->fw_compat == DCP_FIRMWARE_V_27_0 ||
		    dcp->fw_compat == DCP_FIRMWARE_V_26_6_DESKTOP) {
			memset(out, 0, out_len);
			depth = dcp_push_depth(&ch->depth);
			ch->output[depth] = out;
			ch->cb_reply[depth] = shared_out;
			ch->cb_reply_len[depth] = out_len;
			ch->end[depth] = offset +
					 ALIGN(length, DCP_PACKET_ALIGNMENT);
			ch->command[depth] = false;
			dcp_ack(dcp, context);
		}
		return;
	}

	/* The reply starts zeroed; only out_len bytes of it go back. */
	memset(out, 0, out_len);

	depth = dcp_push_depth(&ch->depth);
	ch->output[depth] = out;
	ch->cb_reply[depth] = shared_out;
	ch->cb_reply_len[depth] = out_len;
	ch->end[depth] = offset + ALIGN(length, DCP_PACKET_ALIGNMENT);
	ch->command[depth] = false;

	if (dcp->cb_handlers[tag](dcp, tag, out, in))
		dcp_ack(dcp, context);
}

static void dcpep_handle_ack(struct apple_dcp *dcp, enum dcp_context_id context)
{
	struct dcp_channel *ch = dcp_get_channel(dcp, context);
	const struct dcp_packet_header *record, *sent;
	void *cookie, *out;
	dcp_callback_t cb;

	if (!ch) {
		dev_warn(dcp->dev, "ignoring ack on context %X\n", context);
		return;
	}

	if (!ch->depth) {
		dev_warn(dcp->dev, "ignoring ack on idle context %X\n", context);
		return;
	}
	/* Its slot would be past the call stack. */
	if (ch->depth > DCP_MAX_CALL_DEPTH) {
		dev_err(dcp->dev, "call stack of context %X is %u deep: ack dropped\n",
			context, ch->depth);
		WRITE_ONCE(dcp->crashed, true);
		return;
	}

	/*
	 * Only a command this driver sent can be acked. The innermost frame
	 * may instead be a callback that is still waiting for our reply; its
	 * output points into the private copy, not into a command record.
	 */
	if (!ch->command[ch->depth - 1]) {
		dev_err(dcp->dev, "ack for a pending callback on context %X\n",
			context);
		WRITE_ONCE(dcp->crashed, true);
		return;
	}

	dcp_pop_depth(&ch->depth);
	iomfb_channels_idle_wake(dcp);

	cb = ch->callbacks[ch->depth];
	cookie = ch->cookies[ch->depth];
	out = ch->output[ch->depth];
	sent = &ch->header[ch->depth];

	ch->callbacks[ch->depth] = NULL;
	ch->cookies[ch->depth] = NULL;
	ch->output[ch->depth] = NULL;

	/*
	 * dcp_push() saves a record's address with every command: this slot holds none.
	 * A callback it still has is run without an output, as for a corrupt record below.
	 */
	if (!out) {
		dev_warn(dcp->dev, "ack for an empty call slot on context %X\n", context);
		if (cb)
			cb(dcp, NULL, cookie);
		return;
	}

	/*
	 * An ack completes the innermost pending command on its context.  The
	 * firmware writes the reply in place into that AP command record, whose
	 * address dcp_push() saved; the ack itself carries neither offset nor
	 * length on any firmware.  A command sent from within a callback is
	 * acked on the callback context, whose receive area holds the callback
	 * record rather than the reply, so the ack cannot be used to find it.
	 *
	 * Native26 preserves the command header, including its tag. Validate it
	 * before using the reply. Older firmware keeps its length-only check;
	 * other H17 profiles retain their existing admission policy.
	 */
	if ((dcp->fw_compat != DCP_FIRMWARE_H17P &&
	     dcp->fw_compat != DCP_FIRMWARE_V_27_0) || dcp_is_ext26(dcp)) {
		record = out - sent->in_len - sizeof(*record);
		if (record->in_len != sent->in_len ||
		    record->out_len != sent->out_len ||
		    (dcp_is_ext26(dcp) &&
		     memcmp(record->tag, sent->tag, sizeof(record->tag)))) {
			dev_err(dcp->dev,
				"corrupt %c%c%c%c command record on context %X\n",
				sent->tag[3], sent->tag[2], sent->tag[1],
				sent->tag[0], context);
			WRITE_ONCE(dcp->crashed, true);
			/*
			 * Still complete the command, without an output, so
			 * that its callback drops the cookie reference and
			 * wakes the waiter instead of leaving it to time out.
			 */
			out = NULL;
		}
	}

	if (cb)
		cb(dcp, out, cookie);
	/* The reply may have ended a present a waiter checks for. */
	iomfb_channels_idle_wake(dcp);
}

static void dcpep_got_msg(struct apple_dcp *dcp, u64 message)
{
	enum dcp_context_id ctx_id;
	u16 offset;
	u32 length;
	int channel_offset;
	void *data;

	ctx_id = FIELD_GET(IOMFB_MSG_CONTEXT, message);
	offset = FIELD_GET(IOMFB_MSG_OFFSET, message);
	length = FIELD_GET(IOMFB_MSG_LENGTH, message);

	channel_offset = dcp_channel_offset(ctx_id);

	if (channel_offset < 0) {
		dev_warn(dcp->dev, "invalid context received %u\n", ctx_id);
		return;
	}

	data = dcp->shmem + channel_offset + offset;
	if (dcp_is_ext26(dcp))
		dma_rmb();

	if (FIELD_GET(IOMFB_MSG_ACK, message))
		dcpep_handle_ack(dcp, ctx_id);
	else
		dcpep_handle_cb(dcp, ctx_id, data, length, offset);
}

static void dcp_modes_dimensions_work(struct work_struct *work)
{
	struct apple_dcp *dcp = container_of(work, struct apple_dcp, dimensions_wq);
	u64 generation;

	scoped_guard(mutex, &dcp->modes_lock)
		generation = dcp->dimensions_generation;
	dcp_set_dimensions(dcp, generation);
}

void dcp_modes_init(struct apple_dcp *dcp)
{
	mutex_init(&dcp->modes_lock);
	INIT_WORK(&dcp->dimensions_wq, dcp_modes_dimensions_work);
	disable_work(&dcp->dimensions_wq);
}

bool dcp_modes_for_connector(struct apple_dcp *dcp,
			     struct apple_connector *connector)
{
	lockdep_assert_held(&dcp->modes_lock);
	return dcp->modes_admitted && READ_ONCE(dcp->connector) == connector;
}

/*
 * Retained arrays are not freed while mode readers can still refer to them.
 * With @connector, only the connector that owns the admitted catalog sees it.
 */
static struct dcp_display_mode *dcp_modes_snapshot(struct apple_dcp *dcp,
						 struct apple_connector *connector,
						 unsigned int *count)
{
	struct dcp_display_mode *modes;
	unsigned long flags;

	/* An attachment sees no catalog until one is admitted for it. */
	guard(mutex)(&dcp->modes_lock);
	if (!dcp->modes_admitted ||
	    (connector && !dcp_modes_for_connector(dcp, connector))) {
		*count = 0;
		return NULL;
	}
	spin_lock_irqsave(&dcp->metadata.lock, flags);
	modes = dcp->modes;
	*count = dcp->nr_modes;
	spin_unlock_irqrestore(&dcp->metadata.lock, flags);
	return modes;
}
void dcp_modes_begin_attachment(struct apple_dcp *dcp)
{
	/* H17P external catalogs are fenced by their connection receipt. */
	if (dcp->hw.iomfb_method_profile == DCP_IOMFB_METHODS_H17P_EXTERNAL)
		return;
	guard(mutex)(&dcp->modes_lock);
	dcp->modes_generation++;
	dcp->modes_admitted = false;
	dcp->modes_provisional = false;
}

bool dcp_modes_end_typec(struct apple_dcp *dcp, struct apple_dcp_typec_route *route)
{
	guard(mutex)(&dcp->modes_lock);
	if (READ_ONCE(dcp->active_typec_route) != route)
		return false;
	/* H17P external catalogs are fenced by their connection receipt. */
	if (dcp->hw.iomfb_method_profile != DCP_IOMFB_METHODS_H17P_EXTERNAL) {
		dcp->modes_generation++;
		dcp->modes_admitted = false;
		dcp->modes_provisional = false;
	}
	return true;
}

/* A copy of the modes @dcp knows for @connector's display, or NULL. */
struct dcp_display_mode *dcp_modes_dup(struct apple_dcp *dcp,
				       struct apple_connector *connector,
				       unsigned int *count, u64 *generation)
{
	struct dcp_display_mode *modes;

	guard(mutex)(&dcp->modes_lock);
	*count = 0;
	if (!connector || !dcp->nr_modes || !dcp->modes_admitted ||
	    READ_ONCE(dcp->connector) != connector)
		return ERR_PTR(-ENODATA);
	*generation = dcp->modes_generation;
	modes = kmemdup_array(dcp->modes, dcp->nr_modes, sizeof(*dcp->modes),
			      GFP_KERNEL);
	if (!modes)
		return ERR_PTR(-ENOMEM);
	*count = dcp->nr_modes;
	return modes;
}

/* Notch-free twins in a catalogue; dcp_notch_add_twins() puts them last. */
static unsigned int dcp_notch_twin_count(const struct dcp_display_mode *modes,
					 unsigned int count)
{
	unsigned int i, twins = 0;

	for (i = 0; modes && i < count; i++)
		twins += modes[i].notch_free;
	return twins;
}

/*
 * Give every full-panel timing of a panel with @rows notch rows its
 * notch-free twin (dcp-notch.h), after the full ones, and report the full
 * panel's active rows in @panel_rows.  The automatic 180 Hz exception is an
 * external display's and gets none.
 */
static int dcp_notch_add_twins(struct dcp_display_mode **modes, unsigned int *count,
			       u32 rows, u32 *panel_rows)
{
	struct dcp_display_mode *all;
	unsigned int i, n = *count, twins = 0;

	*panel_rows = 0;
	if (!rows || !n)
		return 0;
	all = krealloc_array(*modes, 2 * n, sizeof(**modes), GFP_KERNEL | __GFP_NOWARN);
	if (!all)
		return -ENOMEM;
	*modes = all;
	for (i = 0; i < n; i++) {
		struct dcp_display_mode *twin = &all[n + twins];

		if (all[i].notch_free || all[i].automatic_rgb8_quirk)
			continue;
		if (all[i].mode.vdisplay > *panel_rows)
			*panel_rows = all[i].mode.vdisplay;
		*twin = all[i];
		if (!dcp_notch_free_mode(&twin->mode, rows))
			continue;
		twin->notch_free = true;
		drm_mode_set_name(&twin->mode);
		all[i].notch_twin = true;
		twins++;
	}
	*count = n + twins;
	return 0;
}

/*
 * A display came to @dcp from another pipeline without being unplugged:
 * offer the modes it had there until the firmware here describes it.
 * Takes @modes.
 */
void dcp_modes_adopt(struct apple_dcp *dcp, struct apple_connector *connector,
		     u64 generation, struct dcp_display_mode *modes,
		     unsigned int count)
{
	unsigned long flags;

	if (!modes)
		return;
	guard(mutex)(&dcp->modes_lock);
	/* Never overwrite a fresh catalog or lend it to a different attachment. */
	if (generation != dcp->modes_generation ||
	    READ_ONCE(dcp->connector) != connector || dcp->modes_admitted) {
		kfree(modes);
		return;
	}
	/* The replaced array is retained, as for dcp_modes_replace(). */
	spin_lock_irqsave(&dcp->metadata.lock, flags);
	dcp->modes = modes;
	dcp->nr_modes = count;
	dcp->nr_notch_twins = dcp_notch_twin_count(modes, count);
	spin_unlock_irqrestore(&dcp->metadata.lock, flags);
	dcp->modes_admitted = true;
	dcp->modes_provisional = true;
}

u64 dcp_modes_transfer_begin(struct apple_dcp *dcp)
{
	guard(mutex)(&dcp->modes_lock);
	return dcp->modes_generation;
}

/*
 * Publish a TimingElements catalog. Replaced arrays stay allocated, as
 * readers may still hold a snapshot. A failed parse keeps an admitted
 * catalog, except on H17P external, which publishes an empty one. A
 * transfer started before the current attachment is never published.
 */
static bool dcp_sdr_default_rgb(struct apple_dcp *dcp)
{
	return dcp->fw_compat == DCP_FIRMWARE_V_27_0 && !dcp_has_panel(dcp);
}

static const struct dcp_display_mode *
dcp_find_mode(struct apple_dcp *dcp, const struct drm_display_mode *mode);
static bool dcp_ext_unclocked(struct apple_dcp *dcp);

int dcp_modes_replace(struct apple_dcp *dcp, struct dcp_parse_ctx *ctx,
		      u64 generation)
{
	bool h17p_external = dcp->hw.iomfb_method_profile ==
		DCP_IOMFB_METHODS_H17P_EXTERNAL;
	struct apple_connector *ready = NULL;
	struct dcp_display_mode *modes;
	struct dcp_metadata_ticket rate_ticket = {};
	u64 rate_service_epoch = 0;
	unsigned int nr_modes = 0, i;
	unsigned long flags;
	bool provisional;
	u32 entries = 0, panel_rows = 0;
	bool panel;
	int ret = 0;

	/* A stale transfer is refused before it is parsed, as it is published. */
	scoped_guard(mutex, &dcp->modes_lock) {
		if (generation != dcp->modes_generation)
			return -ESTALE;
	}

	if (h17p_external && dcp->chunks.payload_complete &&
	    dcp->chunks.mode_ticket.associated) {
		ctx->automatic_1080p180_rgb8 = true;
		rate_ticket = dcp->chunks.mode_ticket;
		rate_service_epoch = dcp->chunks.av_service_epoch;
	}
	if (!h17p_external) {
		ret = parse_array_count(ctx, &entries);
		if (ret)
			return ret;
		ctx->metadata_timing = dcp_firmware_metadata_enabled(dcp);
		ctx->sdr_default_rgb = dcp_sdr_default_rgb(dcp);
		/*
		 * The template sends a timing and colour ID to DCP. It can
		 * select an entry the timing lists as needing DSC, just as
		 * for SDR. The parser still rejects unsafe PQ entries.
		 */
		ctx->pq_dsc = READ_ONCE(dcp->iomfb_template_pq) &&
			      !dcp_has_panel(dcp);
		ctx->dsc_default = ctx->pq_dsc && !dcp_ext_unclocked(dcp);
	}
	/*
	 * Desktop 26.6 and 13.5 (J314s) publish both range fields as zero for
	 * an internal ProMotion panel that runs adaptive at up to 120 Hz.
	 */
	ctx->zero_vrr_range_fallback = dcp_fw_vrr_live(dcp);
	ctx->internal_present_deadline = dcp->fw_compat == DCP_FIRMWARE_V_26_6_DESKTOP;
	if (dcp->fixed_connector_type != DRM_MODE_CONNECTOR_eDP &&
	    smp_load_acquire(&dcp->dptxport[0].tile_hint)) {
		ctx->tiled_width = dcp->dptxport[0].tile_width;
		ctx->tiled_height = dcp->dptxport[0].tile_height;
	}
	/* Not the panel's notch and rules while its pipe drives a Type-C display. */
	panel = dcp->fixed_connector_type == DRM_MODE_CONNECTOR_eDP &&
		!(dcp->clamshell && dcp->connector_type == DRM_MODE_CONNECTOR_USB);
	modes = enumerate_modes(ctx, &nr_modes, dcp->width_mm, dcp->height_mm,
				panel ? dcp->notch_height : 0, panel,
				h17p_external);
	if (IS_ERR(modes)) {
		ret = PTR_ERR(modes);
		if (!h17p_external)
			return ret;
		modes = NULL;
		nr_modes = 0;
	} else if (!h17p_external && entries && !nr_modes) {
		/* No valid record: keep an admitted catalog, as for a parse error. */
		kfree(modes);
		return -EINVAL;
	} else {
		/* A notched panel offers both geometries of its timings. */
		if (dcp->fixed_connector_type == DRM_MODE_CONNECTOR_eDP &&
		    dcp->notch_rows && dcp_notch_dynamic(dcp)) {
			ret = dcp_notch_add_twins(&modes, &nr_modes, dcp->notch_rows,
						  &panel_rows);
			if (ret) {
				kfree(modes);
				return ret;
			}
		}
		for (i = 0; i < nr_modes; i++)
			if (modes[i].automatic_rgb8_quirk) {
				modes[i].unsafe_rgb8_ticket = rate_ticket;
				modes[i].unsafe_rgb8_service_epoch = rate_service_epoch;
				modes[i].automatic_connection_sequence = dcp->chunks.automatic_connection_sequence;
				modes[i].automatic_service_pending = dcp->chunks.automatic_service_pending;
			}
	}

	mutex_lock(&dcp->modes_lock);
	if (generation != dcp->modes_generation) {
		mutex_unlock(&dcp->modes_lock);
		kfree(modes);
		return -ESTALE;
	}
	provisional = dcp->modes_provisional;
	/* Publish one catalog revision with its immutable receipt tickets. */
	spin_lock_irqsave(&dcp->metadata.lock, flags);
	dcp->rate_proof.catalog_sequence++;
	for (i = 0; i < nr_modes; i++)
		if (modes[i].automatic_rgb8_quirk)
			modes[i].automatic_catalog_sequence = dcp->rate_proof.catalog_sequence;
	dcp->modes = modes;
	dcp->nr_modes = nr_modes;
	dcp->nr_notch_twins = dcp_notch_twin_count(modes, nr_modes);
	if (panel_rows)
		WRITE_ONCE(dcp->notch_panel_rows, panel_rows);
	/* Only a complete receipt for a current cable is that cable's catalogue. */
	dcp->metadata.catalog_ticket = rate_ticket;
	dcp->metadata.catalog_ticket.associated &= nr_modes > 0;
	dcp->metadata.catalog_connection_sequence =
		dcp->chunks.automatic_connection_sequence;
	spin_unlock_irqrestore(&dcp->metadata.lock, flags);
	dcp->modes_admitted = !ret;
	dcp->modes_provisional = false;
	/* A fresh catalog replaced one adopted across a route move. */
	if (!ret && provisional && dcp->connector && dcp->dev &&
	    dcp_modes_for_connector(dcp, dcp->connector) &&
	    READ_ONCE(dcp->connector->dcp) == to_platform_device(dcp->dev))
		ready = dcp->connector;
	mutex_unlock(&dcp->modes_lock);

	/*
	 * Described again after a withdrawal it was kept connected through,
	 * the same display keeps its EDID, unless that is a placeholder being
	 * retried.
	 */
	if (!ret && !h17p_external &&
	    (!atomic_read(&dcp->external_held) || READ_ONCE(dcp->placeholder_retried)))
		apple_connector_invalidate_edid(dcp->connector);
	/* Notify removals as well as newly eligible modes, outside the lock. */
	dcp_180hz_catalog_changed(dcp);
	/* RX lifetime is drained before connector cleanup; work rechecks ownership. */
	if (ready)
		dcp_queue_hotplug(ready);
	return ret;
}

/*
 * The catalog no longer describes the display, though no replacement
 * parsed: its mode ids refer to a description since changed or withdrawn.
 * It stays allocated for readers holding a snapshot, but is no longer
 * offered or matched. A transfer started before the current attachment
 * changes nothing (-ESTALE).
 */
int dcp_modes_withdraw(struct apple_dcp *dcp, u64 generation)
{
	guard(mutex)(&dcp->modes_lock);
	if (generation != dcp->modes_generation)
		return -ESTALE;
	dcp->modes_admitted = false;
	dcp->modes_provisional = false;
	return 0;
}

/* Caller holds hpd_mutex -> dcpavserv.lock -> metadata.lock. */
static bool dcp_exception_mode_current_locked(struct apple_dcp *dcp,
					     const struct dcp_display_mode *mode)
{
	if (!mode->automatic_rgb8_quirk)
		return true;
	return dcp_180hz_mode_current(dcp, mode);
}

static bool dcp_publish_mode(struct apple_dcp *dcp, struct drm_connector *connector,
			     const struct dcp_display_mode *source,
			     struct drm_display_mode *copy)
{
	unsigned long flags;
	bool eligible;

	/* Ordinary modes keep their existing publication policy. */
	if (!source->automatic_rgb8_quirk) {
		drm_mode_probed_add(connector, copy);
		return true;
	}
	/* External get_modes holds hpd_mutex after its final EDID generation check. */
	/* Allocation happened outside metadata.lock; recheck before linking. */
	spin_lock_irqsave(&dcp->metadata.lock, flags);
	eligible = dcp->connector && &dcp->connector->base == connector &&
		dcp_exception_mode_current_locked(dcp, source);
	if (eligible) {
		/* drm_mode_probed_add only links a list under mode_config.mutex. */
		drm_mode_probed_add(connector, copy);
		/* A retry waiting for hpd_mutex must not queue another hotplug. */
		dcp->rate_proof.retry_needed = false;
	}
	spin_unlock_irqrestore(&dcp->metadata.lock, flags);
	if (!eligible)
		drm_mode_destroy(connector->dev, copy);
	return eligible;
}

/* Apply DisplayAttributes only for the attachment its transfer started on. */
int dcp_attributes_replace(struct apple_dcp *dcp, struct dcp_parse_ctx *handle,
			   u64 generation)
{
	int width_mm, height_mm, ret, i;
	bool backlight_control = false, ext;
	u32 bl_min, bl_max;

	scoped_guard(mutex, &dcp->modes_lock) {
		if (generation != dcp->modes_generation)
			return -ESTALE;
		ret = parse_display_attributes(handle, &width_mm, &height_mm,
					       &backlight_control, &bl_min, &bl_max);
		if (!ret) {
			dcp->width_mm = width_mm;
			dcp->height_mm = height_mm;
			WRITE_ONCE(dcp->ext_bl_min, bl_min);
			WRITE_ONCE(dcp->ext_bl_max, bl_max);
			if (!width_mm || !height_mm) {
				width_mm = dcp->panel.width_mm;
				height_mm = dcp->panel.height_mm;
			}
			for (i = 0; i < dcp->nr_modes; ++i) {
				dcp->modes[i].mode.width_mm = width_mm;
				dcp->modes[i].mode.height_mm = height_mm;
			}
			dcp->dimensions_generation = generation;
			schedule_work(&dcp->dimensions_wq);
		}
	}

	/* Malformed attributes keep the display's previous description. */
	if (ret)
		return ret;

	/*
	 * Written once, so the hotplug work never sees a working display
	 * without its backlight. The attributes can arrive after the
	 * hotplug work has run, so sync the backlight when the answer
	 * changes. 14.7 swaps carry no external backlight level.
	 */
	ext = backlight_control && !dcp_has_panel(dcp) && !dcp_fw_is_14_7(dcp);
	if (ext != READ_ONCE(dcp->ext_backlight)) {
		WRITE_ONCE(dcp->ext_backlight, ext);
		if (dcp->connector)
			schedule_work(&dcp->connector->bl_sync_wq);
	}

	/*
	 * This callback runs on the ordered RTKit RX worker. A mode probe
	 * can hold mode_config.mutex while waiting for an AFK reply which
	 * that same worker still has to dispatch. The hotplug work
	 * publishes the connector dimensions.
	 */
	if (dcp->connector && !READ_ONCE(dcp->quiescing))
		schedule_work(&dcp->connector->hotplug_wq);
	return 0;
}

void dcp_modes_release(void *data)
{
	struct apple_dcp *dcp = data;

	disable_work_sync(&dcp->dimensions_wq);
	guard(mutex)(&dcp->modes_lock);
	dcp->modes_generation++;
	dcp->modes_admitted = false;
	kfree(dcp->modes);
	dcp->modes = NULL;
	dcp->nr_modes = 0;
	dcp->nr_notch_twins = 0;
}
/* Under mode_config.mutex, in get_modes: the identity of the EDID being published. */
static void dcp_note_edid(struct apple_connector *connector, const struct drm_edid *drm_edid)
{
	const struct edid *edid = drm_edid_raw(drm_edid);

	if (!edid)
		return;
	WRITE_ONCE(connector->edid_maker, get_unaligned_be16(edid->mfg_id));
	WRITE_ONCE(connector->edid_product, get_unaligned_le16(edid->prod_code));
	WRITE_ONCE(connector->edid_crc, crc32_le(~0, (const u8 *)edid, EDID_LENGTH));
}

/*
 * An external display after a mode set: the link the firmware trained (the rate and lane count
 * of its last link configuration), whether its mode set used DSC (its own line says so; "?"
 * before the first), the size of its mode list, the published EDID's maker, product and CRC,
 * and the mode. Printed once per connection and again when any of it changes, so that a
 * display that returns from a sleep with another link, list or mode shows in the log.
 * Only for a processor whose hardware description asks for it (T6050's external ones).
 */
void dcp_link_report(struct apple_dcp *dcp, const struct drm_display_mode *mode)
{
	static const char dsc[] = { '?', 'y', 'n' };
	struct apple_connector *connector = dcp->connector;
	u32 code = 0, lanes = 0, rate;
	char line[sizeof(dcp->link_line)];
	u64 generation;
	unsigned int i;

	if (!dcp->hw.link_report || !connector || dcp_has_panel(dcp))
		return;
	for (i = 0; i < ARRAY_SIZE(dcp->dptxport); i++) {
		if (!READ_ONCE(dcp->dptxport[i].link_rate))
			continue;
		code = READ_ONCE(dcp->dptxport[i].link_rate);
		lanes = READ_ONCE(dcp->dptxport[i].lane_count);
		break;
	}
	switch (code) {
	case LINK_RATE_UHBR10:
		rate = 10000;
		break;
	case LINK_RATE_UHBR20:
		rate = 20000;
		break;
	default:
		/* The DPCD code: units of 270 Mb/s per lane */
		rate = code * 270;
	}
	generation = READ_ONCE(connector->drm_edid_generation);
	scnprintf(line, sizeof(line),
		  "link %u Mb/s x %u, DSC %c, %u modes, EDID %04x:%04x crc %08x%s, mode %ux%u@%d",
		  rate, lanes, dsc[READ_ONCE(dcp->link_dsc) % ARRAY_SIZE(dsc)],
		  READ_ONCE(dcp->nr_modes), READ_ONCE(connector->edid_maker),
		  READ_ONCE(connector->edid_product), READ_ONCE(connector->edid_crc),
		  READ_ONCE(connector->drm_edid_firmware_derived) ? " (from the firmware's metadata)" : "",
		  mode->hdisplay, mode->vdisplay, drm_mode_vrefresh(mode));
	if (generation == dcp->link_line_generation && !strcmp(line, dcp->link_line))
		return;
	strscpy(dcp->link_line, line, sizeof(dcp->link_line));
	dcp->link_line_generation = generation;
	dev_info(dcp->dev, "ext %u: %s\n", dcp->index ? dcp->index - 1 : 0, line);
}

/*
 * The EDID of an M4 internal panel: the identity and colour target of every
 * internal panel, with the firmware's one timing.
 */
static void dcp_m4_panel_edid(struct apple_dcp *dcp, struct drm_connector *connector,
			      const struct drm_display_mode *timing)
{
	struct dcp_display_mode mode = { .mode = *timing };
	const struct drm_edid *edid;
	u64 generation;

	edid = dcp_panel_edid_snapshot(dcp, &mode, 1, &generation);
	if (IS_ERR(edid)) {
		dev_warn(dcp->dev, "panel EDID generation failed: %pe\n", edid);
		edid = NULL;
	}
	drm_edid_connector_update(connector, edid);
	drm_edid_free(edid);
}

int dcp_get_modes(struct drm_connector *connector)
{
	struct apple_connector *apple_connector = to_apple_connector(connector);
	struct platform_device *pdev = READ_ONCE(apple_connector->dcp);
	struct apple_dcp *dcp;

	struct drm_device *dev = connector->dev;
	struct drm_display_mode *mode;
	struct dcp_display_mode *modes;
	unsigned int nr_modes, published = 0;
	u16 min_vfreq = 0, max_vfreq = 0;
	bool vrr_capable = false, adaptive, fw27_panel;
	u32 low, high;
	bool physical_edid;
	bool pending_180hz = false, published_180hz = false;
	enum dcp_notch_policy effective;
	bool full_fits;
	u64 edid_generation = 0;
	u64 service_epoch = 0;
	unsigned int i;

	dcp_consume_edid_invalidation(apple_connector);

	/* A Type-C port has no pipeline while the fabric is moving it. */
	if (!pdev) {
		if (apple_connector->drm_edid_firmware_derived) {
			drm_edid_connector_update(connector, NULL);
			apple_connector->drm_edid_firmware_derived = false;
		}
		return 0;
	}
	dcp = platform_get_drvdata(pdev);
	fw27_panel = dcp->fw_compat == DCP_FIRMWARE_V_27_0 && dcp_has_panel(dcp);
	if (iomfb_is_m4(dcp)) {
		struct drm_display_mode fixed, free;
		bool preferred;
		int n = 0;

		if (iomfb_m4_get_mode(dcp, &fixed))
			return 0;
		/* Its panel timing, in both notch geometries (dcp-notch.h). */
		free = fixed;
		if (dcp->notch_rows && dcp_notch_free_mode(&free, dcp->notch_rows)) {
			WRITE_ONCE(dcp->notch_panel_rows, fixed.vdisplay);
			drm_mode_set_name(&free);
			effective = dcp_notch_effective(READ_ONCE(dcp->notch_policy),
							READ_ONCE(dcp->notch_owned));
			full_fits = dcp_notch_full_fits(apple_connector->probe_max_y,
							fixed.vdisplay);
			preferred = true;
			if (dcp_notch_offer(false, effective, full_fits, &preferred)) {
				mode = drm_mode_duplicate(dev, &fixed);
				if (mode) {
					drm_mode_probed_add(connector, mode);
					n++;
				}
			}
			preferred = true;
			mode = NULL;
			if (dcp_notch_offer(true, effective, full_fits, &preferred)) {
				if (!preferred)
					free.type &= ~DRM_MODE_TYPE_PREFERRED;
				mode = drm_mode_duplicate(dev, &free);
			}
		} else {
			mode = drm_mode_duplicate(dev, &fixed);
		}
		if (mode) {
			drm_mode_probed_add(connector, mode);
			n++;
		}
		/* The panel's EDID lists its timing, not its notch-free twin. */
		dcp_m4_panel_edid(dcp, connector, &fixed);
		/* The EDID's size is in whole centimetres. */
		of_property_read_u32(dcp->dev->of_node, "apple,panel-width-mm",
				     &connector->display_info.width_mm);
		of_property_read_u32(dcp->dev->of_node, "apple,panel-height-mm",
				     &connector->display_info.height_mm);
		/* The physical size follows the geometry this probe offers. */
		if (free.vdisplay < fixed.vdisplay &&
		    dcp_notch_free_only(effective, full_fits))
			connector->display_info.height_mm =
				dcp_notch_free_mm(connector->display_info.height_mm,
						  dcp->panel.adj_height_mm, fixed.vdisplay,
						  free.vdisplay);
		return n;
	}
	modes = dcp_modes_snapshot(dcp, apple_connector, &nr_modes);

	physical_edid = dcp_is_ext26(dcp) || dcp->hw.iomfb_method_profile ==
		DCP_IOMFB_METHODS_H17P_EXTERNAL;
	/* get_modes holds mode_config.mutex; HPD paths never acquire it. */
	if (physical_edid) {
		mutex_lock(&dcp->hpd_mutex);
		edid_generation = dcp->typec_generation;
	}
	mutex_lock(&dcp->dcpavserv.lock);
	/* Consume CLOSE invalidation under the publication/retirement lock. */
	dcp_consume_edid_invalidation(apple_connector);
	if (apple_connector->drm_edid &&
	    (!dcpavserv_edid_service_current(dcp, apple_connector->drm_edid_service_epoch) ||
	     (physical_edid && apple_connector->drm_edid_generation != edid_generation)))
		dcp_clear_connector_edid(apple_connector);
	if (physical_edid) {
		if (!dcpavserv_edid_current(dcp, edid_generation)) {
			dcp_clear_connector_edid(apple_connector);
			goto edid_done;
		}
	}

	/* Internal H17P still has no supported EDID command transport. */
	if (nr_modes && !apple_connector->drm_edid &&
	    (!dcp_is_ext26(dcp) || !dcp->ext26_edid_tried ||
	     dcp->ext26_edid_generation != edid_generation) &&
	    (dcp->fw_compat != DCP_FIRMWARE_H17P ||
	     (dcp->dcpavservep && dcp->dcpavservep->wire_v2))) {
		const struct drm_edid *edid;
		/* Let physical disconnect advance the generation during the request. */
		mutex_unlock(&dcp->dcpavserv.lock);
		if (physical_edid)
			mutex_unlock(&dcp->hpd_mutex);
		if (dcp_is_ext26(dcp)) {
			dcp->ext26_edid_tried = true;
			dcp->ext26_edid_generation = edid_generation;
		}
		edid = dcpavserv_copy_edid(dcp, edid_generation, &service_epoch);
		if (physical_edid)
			mutex_lock(&dcp->hpd_mutex);
		mutex_lock(&dcp->dcpavserv.lock);
		if (physical_edid) {
			if (!dcpavserv_edid_current(dcp, edid_generation) ||
			    READ_ONCE(apple_connector->dcp) != pdev) {
				if (!IS_ERR_OR_NULL(edid))
					drm_edid_free(edid);
				dcp_clear_connector_edid(apple_connector);
				goto edid_done;
			}
		}
		if (!IS_ERR_OR_NULL(edid) &&
		    !dcpavserv_edid_service_current(dcp, service_epoch)) {
			drm_edid_free(edid);
			dcp_clear_connector_edid(apple_connector);
			goto edid_done;
		}
		/* Retirement may have queued cleanup while this request waited. */
		dcp_consume_edid_invalidation(apple_connector);
		if (IS_ERR_OR_NULL(edid)) {
			if (dcp_is_ext26(dcp) && IS_ERR(edid) &&
			    PTR_ERR(edid) != -ENODEV && PTR_ERR(edid) != -ESTALE) {
				WRITE_ONCE(dcp->ext26_blocked, true);
				WRITE_ONCE(dcp->crashed, true);
				apple_connector->connected = false;
				nr_modes = 0;
				dev_err(dcp->dev, "native26 initial EDID discovery failed: %pe; session retained\n", edid);
				goto edid_done;
			}
			/*
			 * There is no AV service for an internal panel, nor
			 * for an external display while its link is down;
			 * do not report that on every mode probe.
			 */
			if (PTR_ERR(edid) == -ENODEV)
				dev_dbg(dcp->dev, "no EDID source\n");
			/*
			 * After resume the firmware publishes the AV service
			 * before its link to the sink is back, and answers a
			 * read then without data; probe again once it has read
			 * the sink.
			 */
			else if (PTR_ERR(edid) == -ENODATA &&
				 dcpavserv_edid_retry(dcp, service_epoch))
				dev_dbg(dcp->dev, "sink EDID not read yet, probing again\n");
			else
				dev_warn(dcp->dev, "copy_edid failed: %pe\n", edid);
		} else {
			dcpavserv_edid_retry_reset(dcp);
			drm_edid_free(apple_connector->drm_edid);
			apple_connector->drm_edid = edid;
			apple_connector->drm_edid_generation = edid_generation;
			apple_connector->drm_edid_service_epoch = service_epoch;
			/* A native T6030 pipe: its audio, after the first EDID. */
			dcp_external_audio_start(dcp);
		}
	}
	if (nr_modes && apple_connector->drm_edid) {
		const struct drm_edid *published = apple_connector->drm_edid;
		const struct drm_edid *sdr = NULL;
		int update;

		if (dcp_is_ext26(dcp)) {
			const struct edid *raw = drm_edid_raw(published);
			size_t size = (raw->extensions + 1) * EDID_LENGTH;
			u8 *copy = kmemdup(raw, size, GFP_KERNEL);

			if (!copy) {
				drm_edid_connector_update(connector, NULL);
				goto edid_done;
			}
			size = dcp_edid_sdr(copy, size);
			if (size)
				sdr = drm_edid_alloc(copy, size);
			kfree(copy);
			if (!sdr) {
				drm_edid_connector_update(connector, NULL);
				goto edid_done;
			}
			published = sdr;
		}
		update = drm_edid_connector_update(connector, published);
		drm_edid_free(sdr);

		if (update) {
			dev_warn(dcp->dev, "raw EDID publication failed: %d\n", update);
			dcp_clear_connector_edid(apple_connector);
		} else {
			apple_connector->drm_edid_firmware_derived = false;
			if (dcp->hw.link_report)
				dcp_note_edid(apple_connector, apple_connector->drm_edid);
		}
	} else {
		u64 generation = 0;
		u32 defaults = 0;
		/* Not the panel's identity for a Type-C display its pipe drives. */
		bool panel = dcp->panel_identity && dcp_has_panel(dcp) &&
			     !(dcp->clamshell && apple_connector != dcp->fixed_connector);
		const struct drm_edid *derived = nr_modes ?
			/* The panel's EDID lists its timings, not their notch-free twins. */
			(panel ? dcp_panel_edid_snapshot(dcp, modes, nr_modes -
							 dcp_notch_twin_count(modes, nr_modes),
							 &generation) :
			 dcp_firmware_edid(dcp, &generation, &defaults)) : ERR_PTR(-ENODATA);

		if (!IS_ERR(derived)) {
			bool log = !apple_connector->drm_edid_firmware_derived ||
				apple_connector->drm_edid_generation != generation;
			int update;

			apple_connector->drm_edid_firmware_derived = true;
			apple_connector->drm_edid_generation = generation;
			update = drm_edid_connector_update(connector, derived);
			if (!update && dcp->hw.link_report)
				dcp_note_edid(apple_connector, derived);
			drm_edid_free(derived);
			if (update || !(panel ? dcp_panel_metadata_current(dcp, generation) :
				       dcp_firmware_metadata_current(dcp, generation))) {
				drm_edid_connector_update(connector, NULL);
				apple_connector->drm_edid_firmware_derived = false;
			} else if (log) {
				dev_dbg(dcp->dev, "using firmware-derived EDID metadata for connection %llu%s%s%s%s%s%s%s\n",
					 generation, defaults ? "; not reported:" : "",
					 defaults & DCP_METADATA_DEFAULT_SIZE ? " size" : "",
					 defaults & DCP_METADATA_DEFAULT_COLOR ? " colour" : "",
					 defaults & DCP_METADATA_DEFAULT_NAME ? " name" : "",
					 defaults & DCP_METADATA_DEFAULT_SERIAL ? " serial" : "",
					 defaults & DCP_METADATA_DEFAULT_DATE ? " date" : "",
					 defaults & DCP_METADATA_DEFAULT_TIMING ? " timing" : "");
			}
		} else {
			if (panel && nr_modes)
				dev_dbg(dcp->dev, "panel EDID generation failed: %pe\n", derived);
			if (apple_connector->drm_edid_firmware_derived) {
				drm_edid_connector_update(connector, NULL);
				apple_connector->drm_edid_firmware_derived = false;
			}
		}
	}

edid_done:
	/*
	 * The connector's ELD follows its EDID: a card connected before this
	 * EDID was published (a Type-C route's service opens first) takes it now.
	 */
	av_audio_sink_changed(dcp);
	/* Discovery can replace the catalogue while the OOB read waits. */
	if (dcp_is_ext26(dcp)) {
		if (READ_ONCE(dcp->crashed) || READ_ONCE(dcp->ext26_blocked))
			nr_modes = 0;
		else
			modes = dcp_modes_snapshot(dcp, apple_connector, &nr_modes);
	}
	/* Publish after a possibly delayed raw read, under its physical generation. */
	effective = dcp_notch_effective(READ_ONCE(dcp->notch_policy),
					READ_ONCE(dcp->notch_owned));
	full_fits = dcp_notch_full_fits(apple_connector->probe_max_y,
					READ_ONCE(dcp->notch_panel_rows));
	/* What this probe offers sets the reported physical size. */
	if (dcp->notch_rows && dcp_notch_dynamic(dcp))
		WRITE_ONCE(dcp->notch_free_offered,
			   dcp_notch_free_only(effective, full_fits));
	for (i = 0; i < nr_modes; ++i) {
		bool preferred = modes[i].mode.type & DRM_MODE_TYPE_PREFERRED;

		/* A timing without a twin is offered as it is. */
		if ((modes[i].notch_free || modes[i].notch_twin) &&
		    !dcp_notch_offer(modes[i].notch_free, effective, full_fits, &preferred))
			continue;

		mode = drm_mode_duplicate(dev, &modes[i].mode);
		if (!mode) {
			dev_err(dev->dev, "Failed to duplicate display mode\n");
			published = 0;
			goto modes_done;
		}
		if (!preferred)
			mode->type &= ~DRM_MODE_TYPE_PREFERRED;
		/* The notch-free geometry is physically shorter too. */
		if (modes[i].notch_free)
			mode->height_mm = dcp_notch_free_mm(mode->height_mm,
							    dcp->panel.adj_height_mm,
							    READ_ONCE(dcp->notch_panel_rows),
							    mode->vdisplay);
		pending_180hz |= modes[i].automatic_rgb8_quirk &&
			dcp_180hz_pending(dcp, &modes[i]);
		if (!dcp_publish_mode(dcp, connector, &modes[i], mode))
			continue;
		published_180hz |= modes[i].automatic_rgb8_quirk;
		published++;
		adaptive = modes[i].vrr;
		low = modes[i].min_vrr;
		high = modes[i].max_vrr;
		/* @mode belongs to the connector now: use the driver's copy. */
		if (!adaptive)
			adaptive = dcp_refresh_swap_paced(
				(u32)drm_mode_vrefresh(&modes[i].mode) << 16,
				false, fw27_panel, &low, &high);
		if (adaptive) {
			u16 lo = DIV_ROUND_UP(low, 1U << 16);
			u16 hi = high >> 16;

			if (!min_vfreq || lo < min_vfreq)
				min_vfreq = lo;
			if (hi > max_vfreq)
				max_vfreq = hi;
		}
		vrr_capable |= adaptive;
	}
	drm_connector_set_vrr_capable_property(connector, vrr_capable);
modes_done:
	mutex_unlock(&dcp->dcpavserv.lock);
	if (physical_edid)
		mutex_unlock(&dcp->hpd_mutex);
	if (pending_180hz && !published_180hz)
		dcp_180hz_retry(dcp);
	if (apple_connector->drm_edid)
		dcp_retry_placeholder_edid(dcp, apple_connector->drm_edid);

	/* EDID updates clear display_info even for panels without an EDID. */
	if (published && dcp_has_panel(dcp))
		dcp_update_connector_dimensions(dcp, connector);

	/*
	 * An internal panel has no EDID, so nothing fills in the refresh range
	 * that userspace needs before it will drive VRR. Supply the range DCP
	 * reported for the mode. This has to follow the EDID update, which
	 * resets display_info.
	 */
	if (vrr_capable && max_vfreq &&
	    !connector->display_info.monitor_range.max_vfreq) {
		connector->display_info.monitor_range.min_vfreq = min_vfreq;
		connector->display_info.monitor_range.max_vfreq = max_vfreq;
	}

	/* EDID base dimensions are rounded to cm; the panel's OF/ADT size is exact. */
	if (dcp->fw_compat == DCP_FIRMWARE_V_26_6_DESKTOP && dcp_has_panel(dcp))
		dcp_update_connector_dimensions(dcp, connector);

	return published;
}

static unsigned int dcp_connector_scaling_mode(struct drm_connector *connector,
					       struct apple_dcp *dcp)
{
	if (connector->scaling_mode_property)
		return READ_ONCE(to_apple_connector(connector)->scaling_mode);
	return dcp ? READ_ONCE(dcp->scaling_mode) : DRM_MODE_SCALE_NONE;
}

int dcp_add_scaled_modes(struct drm_connector *connector)
{
	struct apple_connector *apple_connector = to_apple_connector(connector);
	struct platform_device *pdev = READ_ONCE(apple_connector->dcp);
	struct apple_dcp *dcp = pdev ? platform_get_drvdata(pdev) : NULL;
	struct drm_display_mode *anchors[16];
	struct drm_display_mode *m, *mode, synth;
	u32 anchor_w = 0, anchor_h = 0;
	u64 best_area = 0;
	bool have_pref = false;
	unsigned int scaling_mode, nr_anchors = 0, i, j;
	int added = 0;

	if (!dcp || !dcp_scaling_supported(dcp))
		return 0;

	scaling_mode = dcp_connector_scaling_mode(connector, dcp);
	if (scaling_mode == DRM_MODE_SCALE_NONE)
		return 0;

	list_for_each_entry(m, &connector->probed_modes, head) {
		bool pref = !!(m->type & DRM_MODE_TYPE_PREFERRED);
		u64 area = (u64)m->hdisplay * m->vdisplay;

		if (dcp_mode_valid(connector, m) != MODE_OK)
			continue;
		if (pref && !have_pref) {
			anchor_w = m->hdisplay;
			anchor_h = m->vdisplay;
			best_area = area;
			have_pref = true;
		} else if (!have_pref && area > best_area) {
			anchor_w = m->hdisplay;
			anchor_h = m->vdisplay;
			best_area = area;
		}
	}
	if (!anchor_w || !anchor_h)
		return 0;

	list_for_each_entry(m, &connector->probed_modes, head) {
		int vrefresh = drm_mode_vrefresh(m);
		bool dup = false;

		if (m->hdisplay != anchor_w || m->vdisplay != anchor_h ||
		    vrefresh <= 0 || dcp_mode_valid(connector, m) != MODE_OK)
			continue;
		for (i = 0; i < nr_anchors; i++) {
			if (drm_mode_vrefresh(anchors[i]) == vrefresh) {
				dup = true;
				break;
			}
		}
		if (!dup && nr_anchors < ARRAY_SIZE(anchors))
			anchors[nr_anchors++] = m;
	}

	if (!have_pref && nr_anchors) {
		struct drm_display_mode *best_anchor = anchors[0];

		for (i = 1; i < nr_anchors; i++) {
			if (drm_mode_vrefresh(anchors[i]) >
			    drm_mode_vrefresh(best_anchor))
				best_anchor = anchors[i];
		}
		/* Prevent drm_mode_sort() from promoting a 2x virtual mode ahead of native. */
		best_anchor->type |= DRM_MODE_TYPE_PREFERRED;
	}

	for (i = 0; i < nr_anchors; i++) {
		const struct drm_display_mode *base = anchors[i];
		struct dcp_scale_limits lim = dcp_scale_limits_for_mode(dcp, base);
		struct dcp_scale_dims dims[DCP_SCALE_MAX_SYNTH_MODES];
		int vrefresh = drm_mode_vrefresh(base);
		unsigned int n;

		n = dcp_scale_synth_hidpi_dims(base->hdisplay, base->vdisplay,
					       scaling_mode, &lim, dims,
					       ARRAY_SIZE(dims));
		for (j = 0; j < n; j++) {
			bool exists = false;

			list_for_each_entry(m, &connector->probed_modes, head) {
				if (m->hdisplay == dims[j].w &&
				    m->vdisplay == dims[j].h &&
				    drm_mode_vrefresh(m) == vrefresh &&
				    dcp_mode_valid(connector, m) == MODE_OK) {
					exists = true;
					break;
				}
			}
			if (exists)
				continue;
			if (!dcp_scale_build_mode(&synth, base,
						  dims[j].w, dims[j].h))
				continue;
			mode = drm_mode_duplicate(connector->dev, &synth);
			if (!mode)
				return added;
			drm_mode_set_name(mode);
			drm_mode_probed_add(connector, mode);
			added++;
		}
	}

	return added;
}

/* The pixel clock of the J616s boot loader's panel mode. */
#define DCP_DESKTOP_BOOT_PIXEL_CLOCK_KHZ	521065
#define DCP_DESKTOP_TRIAL_MAX_CAND		2

/* Reuses the mode the takeover trial set, once; see dcp_takeover_trial(). */
static int dcp_desktop_modeset(struct apple_dcp *dcp,
			       struct drm_crtc_state *crtc_state)
{
	struct dcp_desktop_state *d = dcp->desktop;
	const struct dcp_display_mode *matched;

	if (d->trial_modeset_ok) {
		const struct drm_display_mode *phys = dcp_crtc_phys_mode(crtc_state);

		d->trial_modeset_ok = false;
		/* The trial installed a VRR timing variable too (see the mode set). */
		if (d->mode_live &&
		    (matched = dcp_find_mode(dcp, phys)) &&
		    matched->timing_mode_id == d->trial_timing_mode_id &&
		    matched->color_mode_id == d->trial_color_mode_id) {
			dev_dbg(dcp->dev, "keeping the takeover mode " DRM_MODE_FMT "\n",
				DRM_MODE_ARG(phys));
			return 0;
		}
	}
	return iomfb_modeset_v26_6_desktop(dcp, crtc_state);
}

/*
 * The loader leaves the panel running, and the firmware keeps that pipe when
 * it restarts.  Setting the same mode again blanks the panel for ~200 ms, so
 * adopt it: record the candidate's timing and colour element as the live
 * mode without set_digital_out_mode.  The swap watchdog follows the swaps
 * until one completes; if none does, it sets the mode after all
 * (dcp_swap_watchdog()).
 */
static int dcp_takeover_adopt(struct apple_dcp *dcp, const struct drm_display_mode *m)
{
	struct dcp_desktop_state *d = dcp->desktop;
	const struct dcp_display_mode *sel = dcp_find_mode(dcp, m);

	if (!sel)
		return -ENOENT;
	scoped_guard(spinlock_irqsave, &dcp->hdr.lock) {
		dcp->mode = (struct dcp_set_digital_out_mode_req) {
			.color_mode_id = sel->color_mode_id,
			.timing_mode_id = sel->timing_mode_id,
		};
		if (dcp_default_sdr_color(sel, &dcp->active_color))
			dcp->active_color.score = -1;
		dcp->output_pq = false;
		dcp->output_hdr = false;
		dcp->vrr_enabled = false;
	}
	dcp->use_timestamps = sel->needs_timestamps;
	d->mode_live = true;
	d->takeover_adopted = true;
	dev_info(dcp->dev, "takeover: adopting the live mode (color:%u timing:%u) " DRM_MODE_FMT "\n",
		 sel->color_mode_id, sel->timing_mode_id, DRM_MODE_ARG(m));
	return 0;
}

/*
 * Takeover gate of a desktop 26.x panel, called after the DCP started and
 * before the boot framebuffer is evicted.  Everything that can still be
 * refused is tried while the boot framebuffer owns the screen: DCP ready,
 * modes known, panel connected, power on, one mode set.  Returns 0 when it
 * is safe to evict, otherwise a negative errno and a short reason.  A
 * failure leaves the DCP running: its shutdown sequence can crash it.
 */
int dcp_takeover_trial(struct platform_device *pdev, const char **reason)
{
	struct apple_dcp *dcp = platform_get_drvdata(pdev);
	struct drm_display_mode cand[DCP_DESKTOP_TRIAL_MAX_CAND];
	unsigned int i, k, n = 0, pref = UINT_MAX, boot = UINT_MAX;
	u32 best = U32_MAX;
	struct dcp_desktop_state *d;
	struct drm_crtc_state *st;
	int win = -1, ret = -EIO;

	*reason = "none";
	if (!dcp || dcp->fw_compat != DCP_FIRMWARE_V_26_6_DESKTOP ||
	    !dcp_has_panel(dcp))
		return 0;
	d = dcp->desktop;
	if (dcp->crashed) {
		*reason = "dcp-crashed";
		return -ENODEV;
	}
	if (!dcp->active) {
		*reason = "dcp-not-ready";
		return -ETIMEDOUT;
	}
	if (!READ_ONCE(dcp->nr_modes)) {
		*reason = "no-modes";
		return -ENODEV;
	}
	if (!dcp->connector || !dcp->connector->connected) {
		*reason = "not-connected";
		return -ENODEV;
	}
	/*
	 * The preferred mode first, the one the firmware ranks highest (the
	 * panel's native refresh), then the boot-like one: the mode that works
	 * stays the preferred one, which is also what a desktop picks.
	 */
	mutex_lock(&dcp->modes_lock);
	for (i = 0; i < dcp->nr_modes; i++) {
		const struct dcp_display_mode *m = &dcp->modes[i];

		if ((m->mode.type & DRM_MODE_TYPE_PREFERRED) && pref == UINT_MAX)
			pref = i;
		if (!m->vrr) {
			u32 delta = abs((int)m->mode.clock -
					DCP_DESKTOP_BOOT_PIXEL_CLOCK_KHZ);

			if (delta < best) {
				best = delta;
				boot = i;
			}
		}
	}
	if (pref == UINT_MAX)
		pref = 0;
	cand[n++] = dcp->modes[pref].mode;
	/* Only a mode within 1% of the boot loader's clock counts as boot-like. */
	if (boot != UINT_MAX && best <= DCP_DESKTOP_BOOT_PIXEL_CLOCK_KHZ / 100 &&
	    boot != pref)
		cand[n++] = dcp->modes[boot].mode;
	mutex_unlock(&dcp->modes_lock);

	st = kzalloc_obj(*st);
	if (!st) {
		*reason = "no-memory";
		return -ENOMEM;
	}

	if (dcp_poweron(pdev) || dcp->crashed || d->poweron_result) {
		*reason = dcp->crashed ? "dcp-crashed-in-poweron" : "poweron-failed";
		goto out;
	}

	for (k = 0; k < n; k++) {
		if (!dcp_takeover_adopt(dcp, &cand[k])) {
			win = k;
			break;
		}
	}
	for (k = 0; win < 0 && k < n; k++) {
		int r;

		st->mode = cand[k];
		dev_dbg(dcp->dev, "takeover trial mode set " DRM_MODE_FMT "\n",
			DRM_MODE_ARG(&st->mode));
		r = iomfb_modeset_v26_6_desktop(dcp, st);
		if (!r && d->mode_live) {
			win = k;
			break;
		}
		if (dcp->crashed)
			break;
	}
	if (win < 0) {
		*reason = dcp->crashed ? "dcp-crashed-in-modeset" : "modeset-failed";
		goto out;
	}

	d->trial_timing_mode_id = dcp->mode.timing_mode_id;
	d->trial_color_mode_id = dcp->mode.color_mode_id;
	d->trial_powered = true;
	d->trial_modeset_ok = true;

	/* Make the mode that worked the one the console client picks. */
	mutex_lock(&dcp->modes_lock);
	for (i = 0; i < dcp->nr_modes; i++) {
		struct dcp_display_mode *m = &dcp->modes[i];

		if (m->timing_mode_id == d->trial_timing_mode_id &&
		    m->color_mode_id == d->trial_color_mode_id)
			m->mode.type |= DRM_MODE_TYPE_PREFERRED;
		else
			m->mode.type &= ~DRM_MODE_TYPE_PREFERRED;
	}
	mutex_unlock(&dcp->modes_lock);
	dev_info(dcp->dev, "takeover trial mode " DRM_MODE_FMT " accepted\n",
		 DRM_MODE_ARG(&cand[win]));
	ret = 0;
out:
	kfree(st);
	return ret;
}

/*
 * The template chooses a PQ colour ID and tags the surfaces. The caller
 * checks for that ID in the current timing catalogue. Panels keep their
 * existing SDR/EDR path, with the desktop template retaining PQ support.
 */
static bool dcp_hdr_output_supported(struct apple_dcp *dcp)
{
	return READ_ONCE(dcp->iomfb_template_pq) &&
	       (!dcp_has_panel(dcp) || dcp->desktop);
}

/*
 * A firmware 13.5, desktop 26.x, or firmware 27 panel with EDR headroom
 * (dcp_panel_edr()) keeps its SDR link and shows PQ content as EDR, given
 * the panel's peak (ADT LmaxProduct on 13.5/27, res_max_panel_brightness()
 * on desktop 26.x).
 */
static bool dcp_panel_edr_supported(struct apple_dcp *dcp)
{
	return dcp_fw_swap_has_edr(dcp) && dcp_has_panel(dcp) &&
	       dcp->panel.edr_ceiling && READ_ONCE(dcp->panel.peak_nits);
}

/* The state of the connector on @crtc that @commit sets up. */
static const struct drm_connector_state *
dcp_crtc_connector_state(struct apple_dcp *dcp, struct drm_crtc *crtc,
			 struct drm_atomic_commit *commit)
{
	const struct drm_connector_state *conn_state = NULL;
	struct drm_connector_state *state;
	struct drm_connector *connector;
	int i;

	for_each_new_connector_in_state(commit, connector, state, i)
		if (state->crtc == crtc)
			conn_state = state;
	/* A mode set the driver starts itself keeps the connector's state. */
	if (!conn_state && dcp->connector && dcp->connector->base.state &&
	    dcp->connector->base.state->crtc == crtc)
		conn_state = dcp->connector->base.state;
	return conn_state;
}

static unsigned int dcp_active_scaling_mode(struct apple_dcp *dcp)
{
	struct apple_connector *conn;

	if (!dcp)
		return DRM_MODE_SCALE_NONE;
	conn = READ_ONCE(dcp->connector);
	if (conn && conn->base.scaling_mode_property)
		return READ_ONCE(conn->scaling_mode);
	return READ_ONCE(dcp->scaling_mode);
}

unsigned int dcp_commit_scaling_mode(struct apple_dcp *dcp,
				     struct drm_crtc *crtc,
				     struct drm_atomic_commit *commit)
{
	if (commit) {
		struct drm_connector *conn;
		struct drm_connector_state *conn_state;
		int i;

		for_each_new_connector_in_state(commit, conn, conn_state, i) {
			if (conn_state->crtc == crtc &&
			    conn->scaling_mode_property)
				return conn_state->scaling_mode;
		}
	}
	return dcp_active_scaling_mode(dcp);
}

/* The EOTF the compositor asks of the display on @crtc, an HDMI_EOTF_* value. */
u8 dcp_crtc_eotf(struct apple_dcp *dcp, struct drm_crtc *crtc,
		 struct drm_atomic_commit *commit)
{
	const struct drm_connector_state *conn_state =
		dcp_crtc_connector_state(dcp, crtc, commit);
	const struct hdr_output_metadata *hdr;

	if (!conn_state || !conn_state->hdr_output_metadata)
		return HDMI_EOTF_TRADITIONAL_GAMMA_SDR;
	hdr = conn_state->hdr_output_metadata->data;
	return hdr->hdmi_metadata_type1.eotf;
}

/*
 * A panel shows PQ content as EDR only while BT.2020 RGB is asked for too.
 * Hyprland 0.56, going from HDR to a wide-gamut SDR mode, sets Colorspace back
 * to Default but leaves the PQ metadata; on that alone the panel showed SDR
 * frames as PQ at its peak.
 */
static bool dcp_crtc_bt2020(struct apple_dcp *dcp, struct drm_crtc *crtc,
			    struct drm_atomic_commit *commit)
{
	const struct drm_connector_state *conn_state =
		dcp_crtc_connector_state(dcp, crtc, commit);

	return conn_state && conn_state->colorspace == DRM_MODE_COLORIMETRY_BT2020_RGB;
}

static void dcp_hdr_reset_locked(struct apple_dcp *dcp)
{
	lockdep_assert_held(&dcp->hdr.lock);
	dcp->hdr.generation++;
	dcp->hdr.sent_valid = false;
	dcp->hdr.infoframe = false;
}

void dcp_hdr_service_bind(struct apple_epic_service *service)
{
	struct apple_dcp *dcp = service->ep->dcp;
	struct apple_epic_service *old;

	service = afk_service_get(service);
	if (!service)
		return;
	scoped_guard(spinlock_irqsave, &dcp->hdr.lock) {
		old = dcp->hdr.service;
		WRITE_ONCE(dcp->hdr.service, service);
		dcp_hdr_reset_locked(dcp);
	}
	if (old)
		afk_service_put(old);
}

void dcp_hdr_service_unbind(struct apple_epic_service *service)
{
	struct apple_dcp *dcp = service->ep->dcp;
	bool owned;

	scoped_guard(spinlock_irqsave, &dcp->hdr.lock) {
		owned = dcp->hdr.service == service;
		if (owned) {
			WRITE_ONCE(dcp->hdr.service, NULL);
			dcp_hdr_reset_locked(dcp);
		}
	}
	if (owned)
		afk_service_put(service);
}

/* A link set up again starts without the previous HDR10 metadata. */
void dcp_hdr_metadata_forget(struct apple_dcp *dcp)
{
	guard(spinlock_irqsave)(&dcp->hdr.lock);
	dcp_hdr_reset_locked(dcp);
}

static int dcp_hdr_send(struct apple_epic_service *service,
			const void *msg, size_t msg_len,
			void *reply, size_t reply_len,
			u32 *retcode, size_t *received)
{
	if (service->ep->wire_v2)
		return afk_send_command_len(service, EPIC_SUBTYPE_STD_SERVICE,
					    msg, msg_len, reply, reply_len,
					    retcode, received);
	return afk_send_command_with_reply_len(service, EPIC_SUBTYPE_STD_SERVICE,
					       msg, msg_len, reply, reply_len,
					       retcode, received);
}

/*
 * Clear the Dynamic Range and Mastering InfoFrame of a live link before it
 * leaves PQ, as macOS does: DCPAV selector 0x14 first, then the SDR colour
 * mode.  Setting the SDR colour mode alone would leave the sink an HDR
 * InfoFrame for an SDR signal.
 */
static void dcp_hdr_infoframe_stop(struct apple_dcp *dcp)
{
	struct apple_epic_service *service = NULL;
	u8 msg[DCP_HDR_STOP_SIZE], reply[DCP_HDR_STOP_SIZE] = {};
	size_t received = 0;
	u64 generation;
	u32 retcode = 0;
	int ret;

	if (READ_ONCE(dcp->crashed))
		return;
	scoped_guard(spinlock_irqsave, &dcp->hdr.lock) {
		generation = dcp->hdr.generation;
		if (dcp->hdr.infoframe)
			service = afk_service_get(dcp->hdr.service);
	}
	if (!service)
		return;

	dcp_hdr_stop_message(msg);
	ret = dcp_hdr_send(service, msg, sizeof(msg), reply, sizeof(reply),
			   &retcode, &received);
	ret = dcp_hdr_stop_reply(ret, retcode, reply, received);
	if (ret)
		dev_warn(dcp->dev, "HDR InfoFrame not stopped: %d\n", ret);
	else
		dev_dbg(dcp->dev, "HDR InfoFrame stopped\n");
	scoped_guard(spinlock_irqsave, &dcp->hdr.lock)
		if (dcp->hdr.service == service && dcp->hdr.generation == generation)
			dcp->hdr.infoframe = false;
	afk_service_put(service);
}

/* Whether @pdev takes a change of HDR_OUTPUT_METADATA without a mode set. */
bool dcp_hdr_metadata_live(struct platform_device *pdev)
{
	struct apple_dcp *dcp = platform_get_drvdata(pdev);

	return READ_ONCE(dcp->iomfb_template_pq) && !dcp_has_panel(dcp) &&
	       (dcp->desktop || READ_ONCE(dcp->hdr.service));
}

/*
 * Whether @pdev switches between SDR and PQ shown as EDR without a mode set:
 * a firmware 13.5, desktop 26.x, or firmware 27 panel keeps its SDR link
 * either way, and PQ changes how the swaps tag their surfaces and the EDR
 * values they carry (plus the v13.5 ColorManager block sync).  macOS turns
 * EDR on and off on a live panel too.
 */
bool dcp_edr_live(struct platform_device *pdev)
{
	return dcp_panel_edr_supported(platform_get_drvdata(pdev));
}

#define DCP_IOMFB_BLOCK_COLOR_CURVE	0x34U
#define DCP_IOMFB_COLOR_CURVE_SIZE	0x290U
#define DCP_IOMFB_COLOR_CURVE_VERSION	1U
#define DCP_IOMFB_BLOCK_MAX_DATA	4096U

/* The arguments the IOMFB block get and set calls both start with. */
struct dcp_iomfb_block_args {
	__le64 task;
	__le32 block_type;
	__le32 block_index;
	__le64 params[8];
	__le32 param_count;
} __packed;

struct dcp_iomfb_get_block_req {
	struct dcp_iomfb_block_args args;
	__le64 data_size;
} __packed;

struct dcp_iomfb_get_block_resp {
	u8 data[DCP_IOMFB_BLOCK_MAX_DATA];
	__le32 status;
} __packed;

struct dcp_iomfb_set_block_req {
	struct dcp_iomfb_block_args args;
	u8 data[DCP_IOMFB_BLOCK_MAX_DATA];
	__le64 data_size;
	u8 reserved[16];
} __packed;

static_assert(sizeof(struct dcp_iomfb_get_block_req) == 0x5c);
static_assert(sizeof(struct dcp_iomfb_get_block_resp) == 0x1004);
static_assert(sizeof(struct dcp_iomfb_set_block_req) == 0x106c);
static_assert(offsetof(struct dcp_iomfb_set_block_req, data_size) == 0x1054);

/*
 * One block call on its own IOMFB transaction, with the references of
 * dcp_v27_set_cm_mode(): the transaction's release owns one and the caller
 * the other, so a reply that comes after the wait gave up lands in memory
 * the transaction still owns.  @buf holds the request, then the reply.
 */
struct dcp_block_rpc {
	struct iomfb_transaction transaction;
	struct kref ref;
	struct completion done;
	const struct dcp_method_entry *method;
	u32 in_len;
	u32 out_len;
	bool replied;
	u8 buf[];
};

static void dcp_block_rpc_free(struct kref *ref)
{
	kfree(container_of(ref, struct dcp_block_rpc, ref));
}

static void dcp_block_rpc_release(struct iomfb_transaction *transaction)
{
	struct dcp_block_rpc *rpc =
		container_of(transaction, struct dcp_block_rpc, transaction);

	kref_put(&rpc->ref, dcp_block_rpc_free);
}

static void dcp_block_rpc_done(struct apple_dcp *dcp, void *out, void *cookie)
{
	struct dcp_block_rpc *rpc = cookie;

	if (out) {
		memcpy(rpc->buf + rpc->in_len, out, rpc->out_len);
		WRITE_ONCE(rpc->replied, true);
	}
	complete(&rpc->done);
}

static void dcp_block_rpc_start(struct apple_dcp *dcp,
				struct iomfb_transaction *transaction)
{
	struct dcp_block_rpc *rpc =
		container_of(transaction, struct dcp_block_rpc, transaction);

	/* A send that did not go out is unwound and gets no callback. */
	if (dcp_push_context(dcp, dcp_call_context(dcp, false), rpc->method,
			     rpc->in_len, rpc->out_len, rpc->buf,
			     dcp_block_rpc_done, rpc, true))
		complete(&rpc->done);
}

static int dcp_block_call(struct apple_dcp *dcp, enum dcpep_method method,
			  const void *in, u32 in_len, void *out, u32 out_len)
{
	struct dcp_block_rpc *rpc;
	int ret;

	rpc = kzalloc_flex(*rpc, buf, in_len + out_len);
	if (!rpc)
		return -ENOMEM;
	kref_init(&rpc->ref);
	init_completion(&rpc->done);
	rpc->transaction.start = dcp_block_rpc_start;
	rpc->transaction.release = dcp_block_rpc_release;
	rpc->method = &dcp->v27_methods[method];
	rpc->in_len = in_len;
	rpc->out_len = out_len;
	memcpy(rpc->buf, in, in_len);
	kref_get(&rpc->ref);
	ret = iomfb_queue(dcp, &rpc->transaction);
	if (ret)
		dcp_block_rpc_release(&rpc->transaction);
	else if (!wait_for_completion_timeout(&rpc->done, msecs_to_jiffies(500)))
		ret = -ETIMEDOUT;
	else if (!READ_ONCE(rpc->replied))
		ret = -EIO;
	else
		memcpy(out, rpc->buf + in_len, out_len);
	kref_put(&rpc->ref, dcp_block_rpc_free);
	return ret;
}

/* Layer 0, slot 0 of the colour curve block, for the channels in @mask. */
static void dcp_layer0_curve_args(struct dcp_iomfb_block_args *args, u64 mask)
{
	args->block_type = cpu_to_le32(DCP_IOMFB_BLOCK_COLOR_CURVE);
	args->params[2] = cpu_to_le64(mask);
	args->param_count = cpu_to_le32(4);
}

/* Write an empty curve, its version word alone, to the channels in @mask. */
static int dcp_set_layer0_curve(struct apple_dcp *dcp, u64 mask)
{
	struct dcp_iomfb_set_block_req *req __free(kfree) = kzalloc_obj(*req);
	__le32 status;
	int ret;

	if (!req)
		return -ENOMEM;
	dcp_layer0_curve_args(&req->args, mask);
	put_unaligned_le32(DCP_IOMFB_COLOR_CURVE_VERSION, req->data);
	req->data_size = cpu_to_le64(DCP_IOMFB_COLOR_CURVE_SIZE);
	ret = dcp_block_call(dcp, dcpep_v27_set_block_a119, req, sizeof(*req),
			     &status, sizeof(status));
	if (ret)
		return ret;
	return status ? -EREMOTEIO : 0;
}

/*
 * A built-in panel with EDR headroom can come up with a colour curve on
 * layer 0, restored from persistent display settings.  While it is active
 * the firmware runs PQ surfaces through that SDR curve scaled by 100
 * instead of its own PQ EOTF, and HDR output above about 10 nits clips to
 * white.  Read layer 0 slot 0 of the curve block; if it holds an active
 * curve (version 1, non-zero type), write an empty curve to all three
 * channels (mask 7) and then to the first alone (mask 1).  The firmware
 * then treats the layer as having no curve and uses the surface's own
 * EOTF; the panel's calibration is left alone.
 *
 * Done once per firmware session (dcp->panel_curve_checked), so a failing
 * call is not repeated on every frame.  Only queue pipes serialise the
 * calls against swaps, and only the 27.2 table names them.
 */
VISIBLE_IF_KUNIT int dcp_panel_clear_layer0_curve(struct apple_dcp *dcp)
{
	struct dcp_iomfb_get_block_resp *resp __free(kfree) = NULL;
	struct dcp_iomfb_get_block_req *req __free(kfree) = NULL;
	u32 curve_type;
	int ret;

	if (!dcp_panel_edr_supported(dcp) || !iomfb_uses_queue(dcp) ||
	    !dcp->v27_methods ||
	    !dcp->v27_methods[dcpep_v27_get_block_a120].tag[0] ||
	    READ_ONCE(dcp->panel_curve_checked))
		return 0;
	WRITE_ONCE(dcp->panel_curve_checked, true);

	req = kzalloc_obj(*req);
	resp = kzalloc_obj(*resp);
	if (!req || !resp)
		return -ENOMEM;
	dcp_layer0_curve_args(&req->args, 7);
	req->data_size = cpu_to_le64(DCP_IOMFB_COLOR_CURVE_SIZE);
	ret = dcp_block_call(dcp, dcpep_v27_get_block_a120, req, sizeof(*req),
			     resp, sizeof(*resp));
	if (!ret && resp->status)
		ret = -EREMOTEIO;
	if (ret)
		goto fail;

	curve_type = get_unaligned_le32(resp->data + 8);
	if (get_unaligned_le32(resp->data) != DCP_IOMFB_COLOR_CURVE_VERSION ||
	    !curve_type)
		return 0;
	ret = dcp_set_layer0_curve(dcp, 7) ?: dcp_set_layer0_curve(dcp, 1);
	if (ret)
		goto fail;
	dev_info(dcp->dev,
		 "cleared inherited layer-0 color curve (type %u) for panel EDR\n",
		 curve_type);
	return 0;

fail:
	dev_warn(dcp->dev, "layer-0 color curve not cleared: %d\n", ret);
	return ret;
}

#define DCP_V13_BLOCK_COLOR_MATRIX	0x32U
#define DCP_V13_BLOCK_COLOR_CURVE	0x33U
#define DCP_V13_BLOCK_DATA_SIZE		0x40U
#define DCP_V13_CURVE_TYPE_PQ_EOTF	7U
#define DCP_V13_CURVE_CHANNEL_MASK	7U	/* all 3 RGB channels */
#define DCP_V13_COLOR_CURVE_EDR		BIT(0)
#define DCP_V13_COLOR_MATRIX_EDR	BIT(1)
#define DCP_V13_COLOR_CURVE_UNKNOWN	BIT(2)
#define DCP_V13_COLOR_MATRIX_UNKNOWN	BIT(3)
#define DCP_V13_COLOR_UNKNOWN_SHIFT	2U
#define DCP_V13_COLOR_KNOWN_MASK	(DCP_V13_COLOR_CURVE_EDR | \
					 DCP_V13_COLOR_MATRIX_EDR)
#define DCP_V13_COLOR_UNKNOWN_MASK	(DCP_V13_COLOR_CURVE_UNKNOWN | \
					 DCP_V13_COLOR_MATRIX_UNKNOWN)
#define DCP_V13_COLOR_MAX_FAILS		3U

/*
 * ITU-R BT.2020 (D65) -> ICC XYZ (D50, Bradford chromatic adaptation),
 * row-major IEEE-754 binary32.  Composed by firmware 13.5 with its inherited
 * slot-1 XYZ(D50)->Display P3 matrix to yield exact BT.2020->Display P3.
 */
static const u32 dcp_v13_bt2020_to_xyz_d50[9] = {
	0x3f2c6933U, 0x3e29a5b6U, 0x3e000cbeU,
	0x3e8edeabU, 0x3f2ce360U, 0x3d3ad49dU,
	0xbafd6cebU, 0x3cf59e98U, 0x3f4bfe67U,
};

struct dcp_v13_color {
	struct dcp_iomfb_set_block_req req;
	u8 sdr_curve[DCP_V13_BLOCK_DATA_SIZE];
	u8 sdr_matrix[DCP_V13_BLOCK_DATA_SIZE];
	dcp_callback_t done;
	u32 chain_epoch;
	u32 applied_epoch;
	u32 reset_gen;
	u32 retry_gen;
	u8 applied;
	u8 read_mask;
	u8 fail_count;
	bool saved;
	bool has_curve;
	bool has_matrix;
	bool target_edr;
};

static const struct dcp_method_entry dcp_v13_set_block_method = {
	.name = "iomfbep_set_block",
	.tag = { 'A', '1', '1', '9' },
};

static const struct dcp_method_entry dcp_v13_get_block_method = {
	.name = "iomfbep_get_block",
	.tag = { 'A', '1', '2', '0' },
};

static void dcp_v13_fill_block_args(struct dcp_iomfb_block_args *args,
				    u32 block_type)
{
	args->block_type = cpu_to_le32(block_type);
	args->params[0] = 0;
	args->params[1] = 0;
	if (block_type == DCP_V13_BLOCK_COLOR_MATRIX) {
		args->params[2] = 0;
		args->param_count = cpu_to_le32(3);
	} else {
		args->params[2] = cpu_to_le64(DCP_V13_CURVE_CHANNEL_MASK);
		args->params[3] = 0;
		args->param_count = cpu_to_le32(4);
	}
}

static bool dcp_v13_matrix_is_bt2020(const u8 data[DCP_V13_BLOCK_DATA_SIZE])
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(dcp_v13_bt2020_to_xyz_d50); i++) {
		if (get_unaligned_le32(data + 16 + i * 4) !=
		    dcp_v13_bt2020_to_xyz_d50[i])
			return false;
	}
	return true;
}

static u8 dcp_v13_color_dirty(const struct dcp_v13_color *c, bool edr)
{
	u8 avail = (c->has_curve ? DCP_V13_COLOR_CURVE_EDR : 0) |
		   (c->has_matrix ? DCP_V13_COLOR_MATRIX_EDR : 0);
	u8 want = edr ? avail : 0;

	return (((c->applied & DCP_V13_COLOR_KNOWN_MASK) ^ want) |
		((c->applied & DCP_V13_COLOR_UNKNOWN_MASK) >>
		 DCP_V13_COLOR_UNKNOWN_SHIFT)) & avail;
}

static u32 dcp_v13_color_normalize(const struct apple_dcp *dcp,
				   struct dcp_v13_color *c)
{
	u32 epoch = (u32)atomic_read(&dcp->v13_color_epoch);
	u32 reset_gen, retry_gen;

	smp_rmb();
	reset_gen = (u32)atomic_read(&dcp->v13_color_reset_gen);
	retry_gen = (u32)atomic_read(&dcp->v13_color_retry_gen);
	if (c->reset_gen != reset_gen) {
		c->saved = false;
		c->has_curve = false;
		c->has_matrix = false;
		c->read_mask = 0;
		c->applied = 0;
		c->fail_count = 0;
		c->reset_gen = reset_gen;
		c->applied_epoch = epoch;
		c->retry_gen = retry_gen;
	} else if (c->applied_epoch != epoch) {
		if (c->saved)
			c->applied = DCP_V13_COLOR_UNKNOWN_MASK;
		c->fail_count = 0;
		c->applied_epoch = epoch;
		c->retry_gen = retry_gen;
	} else if (c->retry_gen != retry_gen) {
		c->fail_count = 0;
		c->retry_gen = retry_gen;
	}
	return epoch;
}

static bool dcp_v13_color_needs_sync(struct apple_dcp *dcp,
				     const struct dcp_v13_color *c, bool edr)
{
	if (!dcp_panel_edr_supported(dcp) || dcp->fw_compat != DCP_FIRMWARE_V_13_5)
		return false;
	if (c->fail_count >= DCP_V13_COLOR_MAX_FAILS)
		return false;
	if (!c->saved)
		return edr;
	return dcp_v13_color_dirty(c, edr) != 0;
}

void dcp_v13_color_mark_unknown(struct apple_dcp *dcp)
{
	atomic_inc(&dcp->v13_color_epoch);
}

void dcp_v13_color_reset(struct apple_dcp *dcp)
{
	atomic_inc(&dcp->v13_color_reset_gen);
	smp_wmb();
	atomic_inc(&dcp->v13_color_epoch);
}

void dcp_v13_color_retry(struct apple_dcp *dcp)
{
	atomic_inc(&dcp->v13_color_retry_gen);
}

/* Lazily allocate v13.5 color state in sleepable flush context on first EDR. */
void dcp_v13_color_prepare(struct apple_dcp *dcp)
{
	struct dcp_v13_color *c;
	u32 epoch, reset_gen, retry_gen;

	if (smp_load_acquire(&dcp->v13_color) || !READ_ONCE(dcp->output_edr) ||
	    !dcp_panel_edr_supported(dcp) || dcp->fw_compat != DCP_FIRMWARE_V_13_5)
		return;
	c = devm_kzalloc(dcp->dev, sizeof(*c), GFP_KERNEL);
	if (!c)
		return;
	epoch = (u32)atomic_read(&dcp->v13_color_epoch);
	smp_rmb();
	reset_gen = (u32)atomic_read(&dcp->v13_color_reset_gen);
	retry_gen = (u32)atomic_read(&dcp->v13_color_retry_gen);
	c->applied_epoch = epoch;
	c->reset_gen = reset_gen;
	c->retry_gen = retry_gen;
	smp_store_release(&dcp->v13_color, c);
}

static void dcp_v13_color_advance(struct apple_dcp *dcp,
				  struct dcp_v13_color *c, bool rollback);

static void dcp_v13_color_finish(struct apple_dcp *dcp, struct dcp_v13_color *c)
{
	dcp_callback_t done = c->done;

	c->done = NULL;
	if (done)
		done(dcp, NULL, NULL);
}

static bool dcp_v13_color_abort_if_stale(struct apple_dcp *dcp,
					 struct dcp_v13_color *c)
{
	bool had_done;

	if ((u32)atomic_read(&dcp->v13_color_epoch) == c->chain_epoch)
		return false;
	had_done = c->done != NULL;
	c->done = NULL;
	if (had_done)
		schedule_work(&dcp->vblank_wq);
	return true;
}

static void dcp_v13_color_fail(struct apple_dcp *dcp, struct dcp_v13_color *c,
			       const char *what, int err)
{
	if (c->fail_count <= DCP_V13_COLOR_MAX_FAILS)
		c->fail_count++;
	dev_warn_ratelimited(dcp->dev, "v13.5 %s failed: %d\n", what, err);
	if (c->fail_count == DCP_V13_COLOR_MAX_FAILS)
		dev_err(dcp->dev,
			"v13.5 color sync disabled after %u failures; will retry on next EDR toggle or modeset\n",
			c->fail_count);
}

static bool dcp_v13_color_maybe_rollback(struct apple_dcp *dcp,
					 struct dcp_v13_color *c, u8 bit)
{
	if (bit != DCP_V13_COLOR_MATRIX_EDR || !c->target_edr ||
	    !(c->applied & DCP_V13_COLOR_CURVE_EDR) ||
	    c->fail_count != DCP_V13_COLOR_MAX_FAILS)
		return false;
	/*
	 * Matrix write failed permanently after curve write succeeded: roll
	 * the curve back to SDR once so the panel is not left with PQ EOTF +
	 * P3 primaries.
	 */
	c->target_edr = false;
	dcp_v13_color_advance(dcp, c, true);
	return true;
}

static void dcp_v13_get_done(struct apple_dcp *dcp, void *out, void *cookie)
{
	struct dcp_v13_color *c = smp_load_acquire(&dcp->v13_color);
	const struct dcp_iomfb_get_block_resp *resp = out;
	u8 bit = (u8)(uintptr_t)cookie;
	bool is_curve = bit == DCP_V13_COLOR_CURVE_EDR;

	if (!c || dcp_v13_color_abort_if_stale(dcp, c))
		return;
	if (!resp || le32_to_cpu(resp->status)) {
		dcp_v13_color_fail(dcp, c,
				   is_curve ? "SDR curve read" : "SDR matrix read",
				   resp ? -EREMOTEIO : -EIO);
		dcp_v13_color_finish(dcp, c);
		return;
	}
	if (is_curve) {
		u32 type = get_unaligned_le32(resp->data + 8);

		if (get_unaligned_le32(resp->data) == DCP_IOMFB_COLOR_CURVE_VERSION &&
		    type && type != DCP_V13_CURVE_TYPE_PQ_EOTF) {
			memcpy(c->sdr_curve, resp->data, sizeof(c->sdr_curve));
			c->has_curve = true;
		}
	} else {
		if (get_unaligned_le32(resp->data) == DCP_IOMFB_COLOR_CURVE_VERSION &&
		    !dcp_v13_matrix_is_bt2020(resp->data)) {
			memcpy(c->sdr_matrix, resp->data, sizeof(c->sdr_matrix));
			c->has_matrix = true;
		}
	}
	c->read_mask |= bit;
	if ((c->read_mask & DCP_V13_COLOR_KNOWN_MASK) == DCP_V13_COLOR_KNOWN_MASK)
		c->saved = true;
	c->fail_count = 0;
	dcp_v13_color_advance(dcp, c, false);
}

static void dcp_v13_set_done(struct apple_dcp *dcp, void *out, void *cookie)
{
	struct dcp_v13_color *c = smp_load_acquire(&dcp->v13_color);
	const __le32 *status = out;
	u8 bit = (u8)(uintptr_t)cookie;
	bool is_curve = bit == DCP_V13_COLOR_CURVE_EDR;

	if (!c || dcp_v13_color_abort_if_stale(dcp, c))
		return;
	if (!status || le32_to_cpu(*status)) {
		dcp_v13_color_fail(dcp, c,
				   is_curve ? (c->target_edr ? "EDR PQ curve set" :
							       "SDR curve restore") :
					      (c->target_edr ? "EDR BT.2020 matrix set" :
							       "SDR matrix restore"),
				   status ? -EREMOTEIO : -EIO);
		if (dcp_v13_color_maybe_rollback(dcp, c, bit))
			return;
		dcp_v13_color_finish(dcp, c);
		return;
	}
	c->applied &= ~(bit | (bit << DCP_V13_COLOR_UNKNOWN_SHIFT));
	if (c->target_edr)
		c->applied |= bit;
	if (c->fail_count < DCP_V13_COLOR_MAX_FAILS)
		c->fail_count = 0;
	dcp_v13_color_advance(dcp, c, false);
}

static void dcp_v13_color_push(struct apple_dcp *dcp, struct dcp_v13_color *c,
			       const struct dcp_method_entry *method,
			       void *in, u32 in_len, u32 out_len,
			       dcp_callback_t cb, u8 bit)
{
	u32 depth;
	int ret;

	if (READ_ONCE(dcp->crashed) || READ_ONCE(dcp->quiescing)) {
		dcp_v13_color_finish(dcp, c);
		return;
	}
	depth = smp_load_acquire(&dcp->ch_cmd.depth);
	if (depth) {
		dev_dbg_ratelimited(dcp->dev,
				    "v13.5 color sync deferred: ch_cmd busy (depth=%u)\n",
				    depth);
		dcp_v13_color_finish(dcp, c);
		return;
	}

	ret = dcp_push_context(dcp, DCP_CONTEXT_CMD, method, in_len, out_len,
			       in, cb, (void *)(uintptr_t)bit, true);
	if (ret) {
		dcp_v13_color_fail(dcp, c, method->name, ret);
		if (!smp_load_acquire(&dcp->ch_cmd.depth)) {
			if (method == &dcp_v13_set_block_method &&
			    dcp_v13_color_maybe_rollback(dcp, c, bit))
				return;
			dcp_v13_color_finish(dcp, c);
		} else {
			c->done = NULL;
			schedule_work(&dcp->vblank_wq);
		}
	}
}

static void dcp_v13_color_advance(struct apple_dcp *dcp,
				  struct dcp_v13_color *c, bool rollback)
{
	bool edr = c->target_edr;
	u8 dirty, bit;

	if (dcp_v13_color_abort_if_stale(dcp, c))
		return;
	if (!rollback && !dcp_v13_color_needs_sync(dcp, c, edr)) {
		dcp_v13_color_finish(dcp, c);
		return;
	}

	if (edr && !c->saved) {
		struct dcp_iomfb_get_block_req req = {};
		u32 block_type;

		bit = !(c->read_mask & DCP_V13_COLOR_CURVE_EDR) ?
			DCP_V13_COLOR_CURVE_EDR : DCP_V13_COLOR_MATRIX_EDR;
		block_type = bit == DCP_V13_COLOR_CURVE_EDR ?
			DCP_V13_BLOCK_COLOR_CURVE : DCP_V13_BLOCK_COLOR_MATRIX;
		dcp_v13_fill_block_args(&req.args, block_type);
		req.data_size = cpu_to_le64(DCP_V13_BLOCK_DATA_SIZE);
		dcp_v13_color_push(dcp, c, &dcp_v13_get_block_method,
				   &req, sizeof(req),
				   sizeof(struct dcp_iomfb_get_block_resp),
				   dcp_v13_get_done, bit);
		return;
	}

	dirty = dcp_v13_color_dirty(c, edr);
	if (!dirty) {
		dcp_v13_color_finish(dcp, c);
		return;
	}

	bit = (dirty & DCP_V13_COLOR_CURVE_EDR) ?
		DCP_V13_COLOR_CURVE_EDR : DCP_V13_COLOR_MATRIX_EDR;
	memset(&c->req, 0, sizeof(c->req));
	c->req.data_size = cpu_to_le64(DCP_V13_BLOCK_DATA_SIZE);
	if (bit == DCP_V13_COLOR_CURVE_EDR) {
		dcp_v13_fill_block_args(&c->req.args, DCP_V13_BLOCK_COLOR_CURVE);
		if (edr) {
			put_unaligned_le32(DCP_IOMFB_COLOR_CURVE_VERSION, c->req.data);
			put_unaligned_le32(DCP_V13_CURVE_TYPE_PQ_EOTF, c->req.data + 8);
		} else {
			memcpy(c->req.data, c->sdr_curve, sizeof(c->sdr_curve));
		}
	} else {
		dcp_v13_fill_block_args(&c->req.args, DCP_V13_BLOCK_COLOR_MATRIX);
		if (edr) {
			unsigned int i;

			put_unaligned_le32(DCP_IOMFB_COLOR_CURVE_VERSION, c->req.data);
			for (i = 0; i < ARRAY_SIZE(dcp_v13_bt2020_to_xyz_d50); i++)
				put_unaligned_le32(dcp_v13_bt2020_to_xyz_d50[i],
						   c->req.data + 16 + i * 4);
		} else {
			memcpy(c->req.data, c->sdr_matrix, sizeof(c->sdr_matrix));
		}
	}
	dcp_v13_color_push(dcp, c, &dcp_v13_set_block_method,
			   &c->req, sizeof(c->req), sizeof(__le32),
			   dcp_v13_set_done, bit);
}

/*
 * Firmware 13.5 boots with iBoot's Display P3 / sRGB layer-0 degamma curve
 * (block 0x33 slot 0, 64 bytes) and P3->XYZ(D50) matrix (block 0x32 slot 0,
 * 64 bytes) active in ColorManager, overriding GenPipe's per-surface PQ EOTF
 * and BT.2020 CSC.  Unlike firmware 27.2, A119 rejects zero-length clears and
 * setting curve type 0 makes GenPipe skip degamma completely; switch layer-0
 * slot 0 to PQ EOTF (type 7) + BT.2020->XYZ(D50) while panel EDR is active and
 * restore the saved SDR blocks when returning to SDR.
 *
 * Runs inline on the v13.5 swap command chain before do_swap(), using the
 * non-queued ch_cmd stream without blocking the DRM commit thread.
 */
void dcp_v13_color_chain(struct apple_dcp *dcp, dcp_callback_t done)
{
	struct dcp_v13_color *c = smp_load_acquire(&dcp->v13_color);
	bool edr = READ_ONCE(dcp->output_edr);
	u32 epoch;

	if (!c) {
		done(dcp, NULL, NULL);
		return;
	}
	WARN_ON_ONCE(c->done);
	epoch = dcp_v13_color_normalize(dcp, c);
	if (!dcp_v13_color_needs_sync(dcp, c, edr)) {
		done(dcp, NULL, NULL);
		return;
	}
	c->chain_epoch = epoch;
	c->target_edr = edr;
	c->done = done;
	dcp_v13_color_advance(dcp, c, false);
}

#if IS_ENABLED(CONFIG_DRM_APPLE_KUNIT_TEST)
void iomfb_test_v13_color_state(const struct apple_dcp *dcp,
				bool *saved, u8 *applied, u8 *fail_count)
{
	struct dcp_v13_color *c = smp_load_acquire(&dcp->v13_color);

	if (!c) {
		if (saved)
			*saved = false;
		if (applied)
			*applied = 0;
		if (fail_count)
			*fail_count = 0;
		return;
	}
	dcp_v13_color_normalize(dcp, c);
	if (saved)
		*saved = c->saved;
	if (applied)
		*applied = c->applied;
	if (fail_count)
		*fail_count = c->fail_count;
}
#endif

/* Follow a colour state change that dcp_edr_live() let through without a mode set. */
static void dcp_edr_sync(struct apple_dcp *dcp, struct drm_crtc *crtc,
			 struct drm_atomic_commit *commit)
{
	bool edr;

	if (!dcp_panel_edr_supported(dcp))
		return;
	edr = dcp_crtc_eotf(dcp, crtc, commit) == HDMI_EOTF_SMPTE_ST2084 &&
	      dcp_crtc_bt2020(dcp, crtc, commit);
	if (edr)
		dcp_panel_clear_layer0_curve(dcp);
	if (edr == dcp->output_edr)
		return;
	dcp_v13_color_retry(dcp);
	dev_dbg(dcp->dev, "EDR %s without a mode set\n", edr ? "on" : "off");
	WRITE_ONCE(dcp->output_edr, edr);
}

/*
 * Send the connector's HDR10 static metadata to the DCPAV service once the
 * link carries PQ: after the mode set that selected a PQ colour mode, and
 * whenever the metadata changes on it.  Never per frame, and never on an
 * SDR link (the firmware would build a DRM InfoFrame with the SDR EOTF).
 * Going back to SDR is a mode set that first stops the InfoFrame
 * (dcp_hdr_infoframe_stop()).
 */
static void dcp_hdr_metadata_sync(struct apple_dcp *dcp, struct drm_crtc *crtc,
				  struct drm_atomic_commit *commit)
{
	const struct drm_connector_state *conn_state;
	struct apple_epic_service *service;
	u8 data[DCP_HDR_DATA_SIZE], msg[DCP_HDR_MSG_SIZE];
	u8 reply[DCP_HDR_MSG_SIZE] = {};
	size_t received = 0;
	u64 generation;
	u32 retcode = 0;
	bool same;
	int transport, ret;

	if (!dcp->output_hdr || READ_ONCE(dcp->crashed) ||
	    !dcp_hdr_metadata_live(to_apple_crtc(crtc)->dcp))
		return;
	conn_state = dcp_crtc_connector_state(dcp, crtc, commit);
	if (!conn_state || !conn_state->hdr_output_metadata ||
	    conn_state->hdr_output_metadata->length != sizeof(struct hdr_output_metadata))
		return;
	if (((const struct hdr_output_metadata *)conn_state->hdr_output_metadata->data)
		    ->hdmi_metadata_type1.eotf == HDMI_EOTF_TRADITIONAL_GAMMA_SDR ||
	    dcp_hdr_data(data, conn_state->hdr_output_metadata->data))
		return;

	/* Most frames change nothing: compare before pinning the service. */
	scoped_guard(spinlock_irqsave, &dcp->hdr.lock) {
		generation = dcp->hdr.generation;
		same = dcp->hdr.sent_valid && !memcmp(dcp->hdr.sent, data, sizeof(data));
		service = same ? NULL : afk_service_get(dcp->hdr.service);
	}
	if (!service)
		return;

	dcp_hdr_message(msg, data);
	transport = dcp_hdr_send(service, msg, sizeof(msg), reply, sizeof(reply),
				 &retcode, &received);
	ret = dcp_hdr_reply(transport, retcode, reply, received);
	if (ret)
		dev_warn_ratelimited(dcp->dev, "HDR static metadata not taken: %d\n", ret);
	else
		dev_dbg(dcp->dev, "HDR static metadata: MaxCLL %u MaxFALL %u mastering %u/%u\n",
			get_unaligned_le16(data + 20), get_unaligned_le16(data + 22),
			get_unaligned_le16(data + 16), get_unaligned_le16(data + 18));
	scoped_guard(spinlock_irqsave, &dcp->hdr.lock) {
		if (dcp->hdr.service == service && dcp->hdr.generation == generation) {
			/* Without a valid reply, the previous block may no longer be active. */
			dcp->hdr.sent_valid = !transport && ret != -EPROTO;
			if (dcp->hdr.sent_valid)
				memcpy(dcp->hdr.sent, data, sizeof(data));
			if (!ret)
				dcp->hdr.infoframe = true;
		}
	}
	afk_service_put(service);
}

/*
 * A T6050 external engine leaves a mode black when its firmware compresses it
 * with DSC: on the J716s (firmware 27.3) a USB-C display at 2560x1600@240 and
 * @260, which the firmware lists as DSC required for every color element,
 * while the same display runs uncompressed up to 180 Hz. Why is not known
 * (#5409). It is not the missing provider clock alone: the T6041 external
 * engines have no clock-ids either (in the ADT and here, num_firmware_clocks
 * 0), and a J616s runs a USB-C display at 2560x1440@280 with DSC. So the
 * check stays on the T6050 external engine, where the black picture was seen,
 * until the cause is found. Such an engine never selects a color element the
 * firmware lists in DSCRequiredColorElementIDs, the list it sends with each
 * timing of the connected display (dcp_color_request.no_dsc), and offers a
 * timing only when one of its SDR elements is not on it. Over HDMI at
 * 2560x1600@165 that keeps the timing on 8-bit RGB, where 10-bit RGB needs
 * DSC; no link rate or lane count is assumed. The fixed HDMI port is left
 * out (dcp_unclocked_refuses_dsc()).
 */
static bool dcp_ext_unclocked(struct apple_dcp *dcp)
{
	return dcp_unclocked_refuses_dsc(!dcp->num_firmware_clocks &&
					 dcp->hw.external_processor && dcp->dev &&
					 of_device_is_compatible(dcp->dev->of_node,
								 "apple,t6050-dcpext"),
					 dcp->fixed_connector_type ==
						DRM_MODE_CONNECTOR_HDMIA,
					 dcp->active_typec_route);
}

static void dcp_crtc_color_request(struct apple_dcp *dcp, struct drm_crtc *crtc,
				   struct drm_atomic_commit *commit,
				   struct dcp_color_request *req)
{
	const struct drm_connector_state *conn_state =
		dcp_crtc_connector_state(dcp, crtc, commit);

	*req = (struct dcp_color_request) {
		.eotf = dcp_crtc_eotf(dcp, crtc, commit),
		.colorspace = conn_state ? conn_state->colorspace :
					   DRM_MODE_COLORIMETRY_DEFAULT,
		.color_format = conn_state ? conn_state->color_format :
					     DRM_CONNECTOR_COLOR_FORMAT_AUTO,
		.broadcast_rgb = conn_state ? conn_state->hdmi.broadcast_rgb :
					      DRM_HDMI_BROADCAST_RGB_AUTO,
		.max_bpc = conn_state ? conn_state->max_requested_bpc : 0,
		.allow_hdr = dcp_hdr_output_supported(dcp),
		.allow_dsc = READ_ONCE(dcp->iomfb_template_pq) && !dcp_has_panel(dcp),
		.allow_unsafe_sdr = dcp->hw.iomfb_method_profile !=
				    DCP_IOMFB_METHODS_H17P_EXTERNAL,
		.default_rgb = dcp_sdr_default_rgb(dcp),
		.no_dsc = dcp_ext_unclocked(dcp),
	};
}

/* Validate requested EOTF, colorspace, format, range and bpc against the timing. */
int dcp_crtc_check_hdr(struct apple_dcp *dcp, struct drm_crtc *crtc,
		       struct drm_atomic_commit *commit)
{
	struct drm_crtc_state *crtc_state = drm_atomic_get_new_crtc_state(commit, crtc);
	struct dcp_color_request req;
	struct dcp_color_mode selected;
	const struct dcp_display_mode *mode;
	int ret;

	if (!crtc_state || !crtc_state->enable ||
	    !drm_atomic_crtc_needs_modeset(crtc_state))
		return 0;
	dcp_crtc_color_request(dcp, crtc, commit, &req);
	if (dcp_panel_edr_supported(dcp)) {
		if (req.eotf == HDMI_EOTF_TRADITIONAL_GAMMA_SDR ||
		    req.eotf == HDMI_EOTF_SMPTE_ST2084)
			return 0;
		return -EINVAL;
	}
	if (dcp_color_request_is_default(&req) &&
	    req.eotf == HDMI_EOTF_TRADITIONAL_GAMMA_SDR &&
	    req.colorspace == DRM_MODE_COLORIMETRY_DEFAULT)
		return 0;
	if (!READ_ONCE(dcp->iomfb_template_pq) || dcp_is_ext26(dcp)) {
		/* Fixed 8-bit SDR pipes satisfy default or auto BT.2020 SDR with max_bpc >= 8. */
		if (req.eotf == HDMI_EOTF_TRADITIONAL_GAMMA_SDR &&
		    (req.colorspace == DRM_MODE_COLORIMETRY_DEFAULT ||
		     req.colorspace == DRM_MODE_COLORIMETRY_BT2020_RGB) &&
		    req.color_format == DRM_CONNECTOR_COLOR_FORMAT_AUTO &&
		    req.broadcast_rgb == DRM_HDMI_BROADCAST_RGB_AUTO &&
		    (!req.max_bpc || req.max_bpc >= 8))
			return 0;
		return -EINVAL;
	}
	mode = dcp_find_mode(dcp, dcp_crtc_phys_mode(crtc_state));
	if (!mode)
		return -EINVAL;
	ret = dcp_select_color_mode(mode, &req, &selected);
	/*
	 * A compositor that gets this at startup may never recover (it keeps
	 * flipping against a mode that was never set), so say why.
	 */
	if (ret)
		drm_dbg_kms(crtc->dev,
			    "[CRTC:%d:%s] no colour element for timing %u: eotf %u colorspace %u format %u max_bpc %u: %d\n",
			    crtc->base.id, crtc->name, mode->timing_mode_id, req.eotf,
			    req.colorspace, req.color_format, req.max_bpc, ret);
	return ret;
}

/*
 * Panel rows above a frame of @mode on the M4 pipe: the notch rows for the
 * notch-free twin of the panel timing, else 0.  From the timing the firmware
 * reports, as iomfb_m4_plane_frame() checks the frame against.
 */
static u32 dcp_m4_notch_y(struct apple_dcp *dcp, const struct drm_display_mode *mode)
{
	struct drm_display_mode fixed;

	if (!dcp->notch_rows || iomfb_m4_get_mode(dcp, &fixed))
		return 0;
	WRITE_ONCE(dcp->notch_panel_rows, fixed.vdisplay);
	return dcp_notch_twin_of(&fixed, mode, dcp->notch_rows) ? dcp->notch_rows : 0;
}

/* @mode is one of the panel's own, in either notch geometry (dcp-notch.h). */
bool dcp_notch_mode_known(struct apple_dcp *dcp, const struct drm_display_mode *mode)
{
	struct drm_display_mode fixed;

	if (!iomfb_is_m4(dcp))
		return lookup_mode(dcp, mode, NULL);
	if (iomfb_m4_get_mode(dcp, &fixed))
		return false;
	return drm_mode_match(mode, &fixed, DRM_MODE_MATCH_TIMINGS | DRM_MODE_MATCH_CLOCK) ||
	       dcp_notch_twin_of(&fixed, mode, dcp->notch_rows);
}

/*
 * Firmware 27 lists the ProMotion panel's fixed rates (60, 59.94, 50, 48 and
 * 47.95 Hz, each "IsPromoted") with its 120 Hz timing: the set macOS offers.
 * A mode set to one of them crashes the T6050 internal DCP (see
 * dcp_mode_settable()), but the panel shows each swap on the first 240 Hz tick
 * after it arrives (dcp_refresh_swap_paced()).  So such a rate is offered as a
 * mode that keeps the DCP on the 120 Hz timing of its size, and the swaps are
 * paced to the rate (iomfb_pace_hold()): 60 and 48 Hz are whole ticks, the
 * others land on the nearest tick and keep their average.  Only while the
 * panel runs that 120 Hz timing: a panel iBoot left at 60 Hz keeps just that.
 */
bool dcp_paced_rates(struct apple_dcp *dcp)
{
	u32 boot = READ_ONCE(dcp->boot_rate);

	return dcp->hw.only_120hz_modes && dcp->fw_compat == DCP_FIRMWARE_V_27_0 &&
	       (!boot || boot == 120) && dcp_has_panel(dcp);
}

static bool dcp_mode_is_promotion(const struct drm_display_mode *mode)
{
	return dcp_refresh_is_promotion((u32)drm_mode_vrefresh(mode) << 16);
}

/* The timing the DCP runs for @found: its own, or for a paced rate the 120 Hz one. */
static const struct dcp_display_mode *
dcp_paced_base(struct apple_dcp *dcp, const struct dcp_display_mode *modes,
	       unsigned int count, const struct dcp_display_mode *found)
{
	unsigned int i;

	if (!dcp_paced_rates(dcp) || dcp_mode_is_promotion(&found->mode))
		return found;
	for (i = 0; i < count; i++)
		if (!modes[i].automatic_rgb8_quirk &&
		    modes[i].mode.hdisplay == found->mode.hdisplay &&
		    modes[i].mode.vdisplay == found->mode.vdisplay &&
		    dcp_mode_is_promotion(&modes[i].mode))
			return &modes[i];
	/* No 120 Hz timing of its size: dcp_mode_settable() refuses it. */
	return found;
}

static const struct dcp_display_mode *
dcp_find_mode(struct apple_dcp *dcp, const struct drm_display_mode *mode)
{
	struct dcp_display_mode *modes;
	unsigned int count, i;
	unsigned long flags;
	bool eligible;

	modes = dcp_modes_snapshot(dcp, NULL, &count);
	for (i = 0; i < count; ++i) {
		if (drm_mode_match(mode, &modes[i].mode,
				   DRM_MODE_MATCH_TIMINGS |
					   DRM_MODE_MATCH_CLOCK)) {
			if (!modes[i].automatic_rgb8_quirk)
				return dcp_paced_base(dcp, modes, count, &modes[i]);
			mutex_lock(&dcp->hpd_mutex);
			mutex_lock(&dcp->dcpavserv.lock);
			spin_lock_irqsave(&dcp->metadata.lock, flags);
			eligible = dcp_exception_mode_current_locked(dcp, &modes[i]);
			spin_unlock_irqrestore(&dcp->metadata.lock, flags);
			mutex_unlock(&dcp->dcpavserv.lock);
			mutex_unlock(&dcp->hpd_mutex);
			if (eligible)
				return &modes[i];
		}
	}

	return NULL;
}

/* The user may own drm_display_mode, so we need to search for our copy */
bool lookup_mode(struct apple_dcp *dcp, const struct drm_display_mode *mode,
		 struct dcp_display_mode *out)
{
	const struct dcp_display_mode *found = dcp_find_mode(dcp, mode);

	if (!found)
		return false;
	/* Callers keep a copy, never a pointer into the catalog. */
	if (out)
		*out = *found;
	return true;
}

/* Two modes the DCP runs as one timing: paced rates of the same size. */
bool dcp_paced_fastset(struct apple_dcp *dcp, const struct drm_display_mode *old,
		       const struct drm_display_mode *new)
{
	const struct dcp_display_mode *a, *b;

	if (!dcp_paced_rates(dcp))
		return false;
	a = dcp_find_mode(dcp, old);
	b = dcp_find_mode(dcp, new);
	return a && a == b;
}

/* A paced rate's frame time in ns, 0 for a mode the swaps need no pacing for. */
static u32 dcp_pace_ns(struct apple_dcp *dcp, const struct drm_crtc_state *state)
{
	const struct drm_display_mode *mode = &state->mode;

	if (!state->active || state->vrr_enabled || !dcp_paced_rates(dcp) ||
	    mode->clock <= 0 || !mode->htotal || !mode->vtotal ||
	    dcp_mode_is_promotion(mode))
		return 0;
	return div_u64((u64)mode->htotal * mode->vtotal * 1000000ULL, mode->clock);
}

/*
 * H17P keeps the mode the bootloader programmed and never sends
 * set_digital_out_mode (see DCP_INHERIT_BOOT_MODE in iomfb_template.c), so a
 * modeset to any other mode would silently not be applied.  The bootloader
 * brings the panel up in its native timing, which is the mode the firmware
 * scores highest and enumerate_modes() marks preferred; offer only that one.
 */
static bool dcp_mode_settable(struct apple_dcp *dcp,
			      const struct drm_display_mode *mode)
{
	const struct dcp_display_mode *dcp_mode = dcp_find_mode(dcp, mode);

	if (!dcp_mode)
		return false;

	if (dcp->fw_compat == DCP_FIRMWARE_H17P && !dcp_is_ext26(dcp) &&
	    dcp->hw.iomfb_method_profile !=
	    DCP_IOMFB_METHODS_H17P_EXTERNAL)
		return dcp_mode->mode.type & DRM_MODE_TYPE_PREFERRED;

	/*
	 * The T6050 (M5 Max, K114s) and firmware-27 T6030 (M3 Pro) internal
	 * DCPs crash on a mode set away from the timing iBoot left the panel
	 * at: 120 -> 60 Hz, and 60 -> 120 Hz when macOS left it at 60 Hz.
	 * Offer only the rate the firmware reported at start
	 * (dcp_rtk_syslog_boot_rate()), 120 Hz when it reported none.  A paced
	 * rate runs that timing (dcp_paced_rates()): dcp_find_mode() gave its
	 * 120 Hz entry.
	 */
	if (dcp->hw.only_120hz_modes &&
	    dcp->fw_compat == DCP_FIRMWARE_V_27_0 &&
	    drm_mode_vrefresh(&dcp_mode->mode) != (READ_ONCE(dcp->boot_rate) ?: 120))
		return false;

	return true;
}

/*
 * Firmware 27 compares a mode's video clock, half its pixel clock (it logs
 * "getClockFrequency(0) (C) < videoClock V" with V = pixel clock / 2 at every
 * rate), with the provider clock it asks for by index 0.  When the clock is
 * below the video clock it gives up scaling ("Giving up on frequencies") and
 * relies on the SoC's power manager to raise the display clock from the
 * pipe's bandwidth vote.  Linux runs no power manager that acts on that vote,
 * so the pipe stays at the provider clock.  On an M2 mini (T8112) an external
 * 2560x1440 display then shows only a strip at the top of the frame at 240 and
 * 280 Hz (video clock 485/565 MHz, provider clock 360 MHz), while 144 Hz
 * (292 MHz) is whole.
 *
 * Offer an external display only the modes the provider clock scans, unless
 * a running PMP acknowledged this processor's display request when it
 * started (pmp_display_acked, set by the start paths that verify it): the
 * PMP then scales the clock.  This reads only that recorded state, so a mode
 * query never starts or waits on the PMP.  The
 * provider clock is the one the boot loader published for this processor
 * and that the driver already answers the firmware with; a processor without
 * a provider clock table, and internal panels, are not limited here.
 */
static bool dcp_mode_beyond_provider_clock(struct apple_dcp *dcp,
					   struct drm_connector *connector,
					   const struct drm_display_mode *mode)
{
	unsigned long rate;

	if (dcp->fw_compat != DCP_FIRMWARE_V_27_0 || !dcp->num_firmware_clocks ||
	    !dcp->firmware_clocks || !dcp->firmware_clocks[0].clk ||
	    connector->connector_type == DRM_MODE_CONNECTOR_eDP)
		return false;

	rate = clk_get_rate(dcp->firmware_clocks[0].clk);
	return dcp_provider_clock_limits(mode->clock, rate,
					 READ_ONCE(dcp->pmp_display_acked));
}

static bool dcp_ext_mode_needs_unclocked_dsc(struct apple_dcp *dcp,
					     const struct drm_display_mode *mode)
{
	const struct dcp_display_mode *dcp_mode;

	if (!dcp_ext_unclocked(dcp))
		return false;
	/* A timing with an uncompressed SDR element stays: the mode set picks it (no_dsc). */
	dcp_mode = dcp_find_mode(dcp, mode);
	return dcp_mode && !dcp_mode_has_dsc_free_sdr(dcp_mode);
}

static bool dcp_phys_mode_admissible(struct apple_dcp *dcp,
				     const struct dcp_display_mode *cand)
{
	if (dcp->fw_compat == DCP_FIRMWARE_H17P && !dcp_is_ext26(dcp) &&
	    dcp->hw.iomfb_method_profile != DCP_IOMFB_METHODS_H17P_EXTERNAL &&
	    !(cand->mode.type & DRM_MODE_TYPE_PREFERRED))
		return false;

	if (dcp->hw.only_120hz_modes && dcp->fw_compat == DCP_FIRMWARE_V_27_0 &&
	    drm_mode_vrefresh(&cand->mode) != (READ_ONCE(dcp->boot_rate) ?: 120))
		return false;

	if (dcp_peer_mode_limited_v27(dcp, cand->mode.clock))
		return false;

	if (dcp->fw_compat == DCP_FIRMWARE_V_27_0 && dcp->num_firmware_clocks &&
	    dcp->firmware_clocks && dcp->firmware_clocks[0].clk &&
	    dcp->fixed_connector_type != DRM_MODE_CONNECTOR_eDP) {
		unsigned long rate = clk_get_rate(dcp->firmware_clocks[0].clk);

		if (dcp_provider_clock_limits(cand->mode.clock, rate,
					      READ_ONCE(dcp->pmp_display_acked)))
			return false;
	}

	if (dcp_ext_unclocked(dcp) && !dcp_mode_has_dsc_free_sdr(cand))
		return false;

	if (cand->automatic_rgb8_quirk) {
		unsigned long flags;
		bool eligible;

		mutex_lock(&dcp->hpd_mutex);
		mutex_lock(&dcp->dcpavserv.lock);
		spin_lock_irqsave(&dcp->metadata.lock, flags);
		eligible = dcp_exception_mode_current_locked(dcp, cand);
		spin_unlock_irqrestore(&dcp->metadata.lock, flags);
		mutex_unlock(&dcp->dcpavserv.lock);
		mutex_unlock(&dcp->hpd_mutex);
		if (!eligible)
			return false;
	}

	return true;
}

struct dcp_scale_cand {
	bool exact_vrefresh;
	bool fills_phys;
	bool notch_match;
	bool preferred;
	bool native_dims;
	u64 area;
};

static bool dcp_scale_cand_better(const struct dcp_scale_cand *a,
				  const struct dcp_scale_cand *b,
				  bool internal)
{
	if (a->exact_vrefresh != b->exact_vrefresh)
		return a->exact_vrefresh;
	if (internal) {
		if (a->fills_phys != b->fills_phys)
			return a->fills_phys;
		if (a->notch_match != b->notch_match)
			return a->notch_match;
		if (a->preferred != b->preferred)
			return a->preferred;
		return a->area > b->area;
	}
	if (a->preferred != b->preferred)
		return a->preferred;
	if (a->native_dims != b->native_dims)
		return a->native_dims;
	if (a->area != b->area)
		return a->area > b->area;
	return a->fills_phys && !b->fills_phys;
}

bool dcp_resolve_phys_mode_for_notch(struct apple_dcp *dcp,
				     const struct drm_display_mode *mode,
				     unsigned int scaling_mode,
				     enum dcp_notch_policy notch_policy,
				     struct drm_display_mode *out_phys)
{
	const struct dcp_display_mode *exact, *modes, *best = NULL;
	struct dcp_scale_cand best_score = {};
	enum dcp_notch_policy effective;
	bool internal, notch_dyn, notch_free_pref;
	unsigned int count, i;
	int target_vrefresh, pref_w = 0, pref_h = 0;

	if (!dcp || !mode || !mode->hdisplay || !mode->vdisplay)
		return false;

	internal = dcp_has_panel(dcp);
	modes = dcp_modes_snapshot(dcp, NULL, &count);
	if (!internal) {
		u64 best_area = 0;
		bool have_pref = false;

		for (i = 0; i < count; i++) {
			bool pref;
			u64 area;

			if (!dcp_phys_mode_admissible(dcp, &modes[i]))
				continue;
			pref = !!(modes[i].mode.type & DRM_MODE_TYPE_PREFERRED);
			area = (u64)modes[i].mode.hdisplay * modes[i].mode.vdisplay;
			if (pref && !have_pref) {
				pref_w = modes[i].mode.hdisplay;
				pref_h = modes[i].mode.vdisplay;
				best_area = area;
				have_pref = true;
			} else if (!have_pref && area > best_area) {
				pref_w = modes[i].mode.hdisplay;
				pref_h = modes[i].mode.vdisplay;
				best_area = area;
			}
		}
	}

	exact = dcp_find_mode(dcp, mode);
	if (exact) {
		u64 exact_area = (u64)exact->mode.hdisplay * exact->mode.vdisplay;
		u64 pref_area = (u64)pref_w * pref_h;

		if (!dcp_phys_mode_admissible(dcp, exact))
			return false;
		/*
		 * Never downgrade an exact admissible external timing to a
		 * smaller or non-native resolution; only upscale a smaller
		 * exact mode onto a strictly larger preferred native timing.
		 */
		if (scaling_mode == DRM_MODE_SCALE_NONE ||
		    !dcp_scaling_supported(dcp) || internal ||
		    (exact->mode.type & DRM_MODE_TYPE_PREFERRED) ||
		    !pref_w || exact_area >= pref_area) {
			if (out_phys)
				*out_phys = exact->mode;
			return true;
		}
	}

	target_vrefresh = drm_mode_vrefresh(mode);
	if (scaling_mode == DRM_MODE_SCALE_NONE || !dcp_scaling_supported(dcp) ||
	    mode->clock <= 0 || target_vrefresh <= 0)
		return false;

	effective = dcp_notch_effective(notch_policy,
					READ_ONCE(dcp->notch_owned));
	notch_dyn = dcp->notch_rows && dcp_notch_dynamic(dcp);
	notch_free_pref = notch_dyn && dcp_notch_free_only(effective, true);

	for (i = 0; i < count; i++) {
		const struct dcp_display_mode *cand = &modes[i];
		const struct dcp_display_mode *phys;
		struct dcp_scale_limits lim;
		struct dcp_scale_viewport vp;
		struct dcp_rect src, dst;
		struct dcp_scale_cand score;
		bool native_dims;
		int cand_vrefresh;

		cand_vrefresh = drm_mode_vrefresh(&cand->mode);
		if (cand_vrefresh <= 0 ||
		    abs(cand_vrefresh - target_vrefresh) > 1)
			continue;

		phys = dcp_paced_base(dcp, modes, count, cand);
		native_dims = pref_w && phys->mode.hdisplay == pref_w &&
			      phys->mode.vdisplay == pref_h;
		/* When upscaling a smaller exact external mode, target only native dims. */
		if (exact && !internal && !native_dims)
			continue;
		if (notch_free_pref && !phys->notch_free && phys->notch_twin)
			continue;

		lim = dcp_scale_limits_for_mode(dcp, &phys->mode);
		if (dcp_scale_compute_viewport(mode->hdisplay, mode->vdisplay,
					       phys->mode.hdisplay,
					       phys->mode.vdisplay,
					       scaling_mode, &vp))
			continue;
		src = (struct dcp_rect){ .w = mode->hdisplay, .h = mode->vdisplay };
		dst = (struct dcp_rect){ .x = vp.x, .y = vp.y, .w = vp.w, .h = vp.h };
		if (dcp_scale_validate_hw_rect(&src, &dst, phys->mode.hdisplay,
					       phys->mode.vdisplay, &lim))
			continue;
		if (!dcp_phys_mode_admissible(dcp, phys))
			continue;

		score = (struct dcp_scale_cand){
			.exact_vrefresh = cand_vrefresh == target_vrefresh,
			.fills_phys = vp.w == phys->mode.hdisplay &&
				      vp.h == phys->mode.vdisplay,
			.notch_match = !notch_dyn ||
				       (!phys->notch_free && !phys->notch_twin) ||
				       phys->notch_free == notch_free_pref,
			.preferred = !!(phys->mode.type & DRM_MODE_TYPE_PREFERRED),
			.native_dims = native_dims,
			.area = (u64)phys->mode.hdisplay * phys->mode.vdisplay,
		};
		if (!best || dcp_scale_cand_better(&score, &best_score, internal)) {
			best = phys;
			best_score = score;
		}
	}

	if (!best) {
		if (exact) {
			if (out_phys)
				*out_phys = exact->mode;
			return true;
		}
		return false;
	}
	if (out_phys)
		*out_phys = best->mode;
	return true;
}

bool dcp_resolve_phys_mode(struct apple_dcp *dcp,
			   const struct drm_display_mode *mode,
			   unsigned int scaling_mode,
			   struct drm_display_mode *out_phys)
{
	if (!dcp)
		return false;
	return dcp_resolve_phys_mode_for_notch(dcp, mode, scaling_mode,
					       READ_ONCE(dcp->notch_policy),
					       out_phys);
}

enum drm_mode_status dcp_mode_valid(struct drm_connector *connector,
				    const struct drm_display_mode *mode)
{
	struct apple_connector *apple_connector = to_apple_connector(connector);
	struct platform_device *pdev = READ_ONCE(apple_connector->dcp);
	struct apple_dcp *dcp;

	if (!pdev)
		return MODE_ERROR;
	dcp = platform_get_drvdata(pdev);
	if (iomfb_is_m4(dcp)) {
		struct drm_display_mode fixed;

		/* The panel's timing, full or notch-free (dcp-notch.h). */
		return !iomfb_m4_get_mode(dcp, &fixed) && dcp_notch_mode_known(dcp, mode) ?
			MODE_OK : MODE_BAD;
	}

	scoped_guard(mutex, &dcp->modes_lock)
		if (!dcp_modes_for_connector(dcp, apple_connector))
			return MODE_BAD;
	if (dcp_find_mode(dcp, mode)) {
		/*
		 * A mode only a pair drives is not offered while the platform limit
		 * leaves this display no pair; dcp_peer_limit_update_v27() has the
		 * connector probed again when that changes.
		 */
		if (dcp_peer_mode_limited_v27(dcp, mode->clock))
			return MODE_CLOCK_HIGH;
		if (dcp_mode_beyond_provider_clock(dcp, connector, mode) ||
		    dcp_ext_mode_needs_unclocked_dsc(dcp, mode))
			return MODE_CLOCK_HIGH;
		return dcp_mode_settable(dcp, mode) ? MODE_OK : MODE_BAD;
	}
	if (connector->scaling_mode_property && dcp_scaling_supported(dcp)) {
		unsigned int scaling_mode = dcp_connector_scaling_mode(connector, dcp);

		if (scaling_mode != DRM_MODE_SCALE_NONE &&
		    dcp_resolve_phys_mode(dcp, mode, scaling_mode, NULL))
			return MODE_OK;
	}
	return MODE_BAD;
}

/*
 * A PQ element set straight onto an HDMI link that was set up again, as on
 * wake from s2idle or after the DP-to-HDMI converter dropped HPD, reaches
 * the display with the wrong colours (J473 and the Acer QG270 S3: YCbCr PQ
 * shown magenta and yellow).  The same element set on a link that already
 * runs an SDR mode shows correctly, and that is how a compositor turning
 * HDR on reaches it.  Take that path on a link not yet settled (boot, wake,
 * HPD low) or whose mode the firmware dropped when it set the link up again
 * itself: SDR first, then PQ.
 */
VISIBLE_IF_KUNIT bool dcp_hdmi_pq_from_sdr(struct apple_dcp *dcp, bool mode_lost)
{
	return dcp->fw_compat == DCP_FIRMWARE_V_27_0 && dcp->hdmi_hpd &&
	       !dcp_is_typec_output(dcp) && dcp->pq_requested &&
	       (mode_lost || !READ_ONCE(dcp->hdmi_link_settled));
}

static void dcp_hdmi_sdr_before_pq(struct apple_dcp *dcp,
				   struct drm_crtc_state *crtc_state)
{
	struct dcp_color_request pq = dcp->color_req;
	int ret;

	dcp->color_req.eotf = HDMI_EOTF_TRADITIONAL_GAMMA_SDR;
	dcp->color_req.colorspace = DRM_MODE_COLORIMETRY_DEFAULT;
	dcp->pq_requested = false;
	dev_info(dcp->dev, "HDMI link set up again: SDR mode set before PQ\n");
	ret = iomfb_modeset_v27(dcp, crtc_state);
	if (ret)
		dev_warn(dcp->dev, "SDR mode set before PQ failed: %d\n", ret);
	dcp->color_req = pq;
	dcp->pq_requested = true;
}

/* @again: set the mode of a CRTC whose commit needs no mode set. */
static int dcp_crtc_modeset(struct drm_crtc *crtc,
			    struct drm_atomic_commit *commit, bool again)
{
	struct apple_crtc *apple_crtc = to_apple_crtc(crtc);
	struct apple_dcp *dcp = platform_get_drvdata(apple_crtc->dcp);
	struct drm_crtc_state *crtc_state;
	unsigned int action;
	int ret = -EIO;
	bool modeset, mode_lost;

	if (iomfb_is_m4(dcp)) {
		struct drm_display_mode fixed;

		crtc_state = drm_atomic_get_new_crtc_state(commit, crtc);
		if (!crtc_state || !crtc_state->active)
			return 0;
		ret = iomfb_m4_get_mode(dcp, &fixed);
		return ret ? ret : dcp_notch_mode_known(dcp, &crtc_state->mode) ? 0 : -EINVAL;
	}

	/*
	 * T6040 S2R: the external link is not back yet, and a mode set now
	 * leaves the pipe off ("Modeset done, but pipe not enabled") and
	 * fails.  dcp_poweron() and the flips leave the firmware alone until
	 * then too; the hotplug worker sets the mode of the CRTC that is
	 * still active once the link work is through (dcp_ext_plug_done()).
	 */
	if (READ_ONCE(dcp->ext_relinking))
		return 0;

	/* Resume from disk: the restart sets the mode (see dcp_hib_recommit()). */
	if (dcp_hib_gated(dcp))
		return 0;

	if (READ_ONCE(dcp->ext272_pipe_off)) {
		crtc_state = drm_atomic_get_new_crtc_state(commit, crtc);
		if (crtc_state && crtc_state->active) {
			int err = dcp_poweron(to_apple_crtc(crtc)->dcp);

			if (err)
				return err;
		}
	}

	/* Disconnect cannot pass the admission check before these RPCs finish. */
	guard(mutex)(&dcp->external_lock);
	if (dcp_is_retained_external(dcp) &&
	    (!dcp->external_running || dcp->external_error || READ_ONCE(dcp->quiescing) ||
	     READ_ONCE(dcp->crashed) || READ_ONCE(dcp->iomfb.presentation_paused))) {
		/*
		 * The pipe of this CRTC did not start, so it has no link and its
		 * old mode is gone with it: the hotplug worker sets it up again
		 * or reports the display lost.  A pipe that runs with its
		 * presentation paused on purpose keeps its mode.
		 */
		if (!dcp->external_running || dcp->external_error) {
			dcp_mode_invalidate(&dcp->mode_state);
			dcp_handle_hotplug_actions(dcp, DCP_HOTPLUG_NOTIFY);
		}
		return -EPIPE;
	}

	crtc_state = drm_atomic_get_new_crtc_state(commit, crtc);
	if (!crtc_state)
		return 0;

	mode_lost = !READ_ONCE(dcp->mode_state.valid);
	modeset = drm_atomic_crtc_needs_modeset(crtc_state) || mode_lost || again;

	if (!modeset)
		return 0;

	/* ignore no mode, poweroff is handled elsewhere */
	if (crtc_state->mode.hdisplay == 0 && crtc_state->mode.vdisplay == 0)
		return 0;

	/*
	 * The DCP of an HDMI output plugs the display in only some time after
	 * its link came up (dcp_poweron() connects it): a second or more after
	 * a system resume, as the converter and the display wake up. A mode set
	 * before that fails in the firmware ("setmode failed", the pipe not
	 * enabled) after a 200 ms wait. Leave the mode unset instead: the
	 * hotplug that connects the display finds the mode invalid with the
	 * CRTC active, and sets it again (dcp_hotplug()).
	 */
	if (dcp->hdmi_hpd && !dcp_is_typec_output(dcp) && dcp->connector &&
	    !READ_ONCE(dcp->connector->connected)) {
		dev_dbg(dcp->dev, "HDMI display not plugged in yet: mode set deferred to its hotplug\n");
		dcp_mode_set_valid(&dcp->mode_state, false);
		return -EAGAIN;
	}

	dcp_crtc_color_request(dcp, crtc, commit, &dcp->color_req);
	dcp->pq_requested = dcp->color_req.eotf == HDMI_EOTF_SMPTE_ST2084;
	WRITE_ONCE(dcp->output_edr,
		   dcp->pq_requested && dcp_panel_edr_supported(dcp) &&
		   dcp_crtc_bt2020(dcp, crtc, commit));
	dcp->pq_requested &= dcp_hdr_output_supported(dcp);
	if (dcp->color_req.eotf == HDMI_EOTF_TRADITIONAL_GAMMA_SDR ||
	    !dcp_hdr_output_supported(dcp))
		dcp_hdr_infoframe_stop(dcp);
	dcp_hdr_metadata_forget(dcp);
	if (dcp->fw_compat == DCP_FIRMWARE_V_27_0)
		iomfb_edr_wind_down_v27(dcp);
	iomfb_v27_idle_cache_invalidate(dcp);
	dcp_mode_begin(&dcp->mode_state);
	switch (dcp->fw_compat) {
	case DCP_FIRMWARE_V_12_3:
		ret = iomfb_modeset_v12_3(dcp, crtc_state);
		break;
	case DCP_FIRMWARE_V_13_5:
		ret = iomfb_modeset_v13_3(dcp, crtc_state);
		if (!ret)
			dcp_v13_color_retry(dcp);
		break;
	case DCP_FIRMWARE_V_14_7_TEMPLATE:
		ret = iomfb_modeset_v14_7_0(dcp, crtc_state);
		break;
	case DCP_FIRMWARE_V_26_6_DESKTOP:
		ret = dcp_desktop_modeset(dcp, crtc_state);
		break;
	case DCP_FIRMWARE_V_26_6:
		ret = iomfb_v26_6_modeset(dcp, crtc_state);
		break;
	case DCP_FIRMWARE_V_14_7:
		ret = iomfb_v14_7_modeset(dcp, crtc_state);
		break;
	case DCP_FIRMWARE_H17P:
		ret = iomfb_modeset_h17p(dcp, crtc_state,
			drm_atomic_get_new_plane_state(commit, crtc->primary));
		break;
	case DCP_FIRMWARE_V_27_0:
		if (dcp_hdmi_pq_from_sdr(dcp, mode_lost))
			dcp_hdmi_sdr_before_pq(dcp, crtc_state);
		ret = iomfb_modeset_v27(dcp, crtc_state);
		break;
	default:
		WARN_ONCE(true, "Unexpected firmware version: %u\n",
			  dcp->fw_compat);
		break;
	}
	if (!ret) {
		WRITE_ONCE(dcp->hdmi_link_settled, true);
		WRITE_ONCE(dcp->hdmi_hpd_dropped, false);
		WRITE_ONCE(dcp->hdmi_hpd_retrain, false);
		if (dcp->output_edr)
			dcp_panel_clear_layer0_curve(dcp);
	}

	action = dcp_mode_finish(&dcp->mode_state, !ret, dcp->connector ?
				&dcp->connector->connected : NULL);
	/* A successful mode set makes the CRTC owner of this Type-C session. */
	if (!ret && dcp_is_typec_output(dcp))
		dcp_typec_claim(dcp);
	/* An external mode set that failed leaves the CRTC without a link too. */
	if (ret && dcp->hw.iomfb_method_profile == DCP_IOMFB_METHODS_H17P_EXTERNAL)
		action |= DCP_HOTPLUG_NOTIFY;
	dcp_handle_hotplug_actions(dcp, action);

	return ret;
}

int dcp_crtc_atomic_modeset(struct drm_crtc *crtc,
			    struct drm_atomic_commit *commit)
{
	return dcp_crtc_modeset(crtc, commit, false);
}

bool dcp_crtc_needs_route_start(struct apple_dcp *dcp)
{
	struct apple_dcp_typec_route *route = READ_ONCE(dcp->active_typec_route);

	return dcp_typec_follows_crtc(dcp) && route &&
	       READ_ONCE(dcp->typec_crtc_off) && READ_ONCE(dcp->typec_follow_start) &&
	       READ_ONCE(dcp->typec_follow_gen) == READ_ONCE(dcp->typec_generation);
}

bool dcp_crtc_route_ready(struct drm_crtc *crtc, struct drm_atomic_commit *state,
			  bool fresh)
{
	struct apple_dcp *dcp = platform_get_drvdata(to_apple_crtc(crtc)->dcp);
	struct drm_connector_list_iter iter;
	struct drm_crtc_state *crtc_state;
	struct drm_connector *conn;
	u64 mask, seen = 0;
	bool ready = true, owned = false;

	if (!dcp_typec_follows_crtc(dcp))
		return true;
	guard(mutex)(&dcp->modes_lock);
	crtc_state = drm_atomic_get_new_crtc_state(state, crtc);
	if (!crtc_state)
		crtc_state = crtc->state;
	mask = crtc_state ? crtc_state->connector_mask : 0;
	if (!mask)
		return !dcp->connector || !dcp->connector->port_encoder;
	/* The mask is the complete assignment, even on a plane-only commit. */
	drm_connector_list_iter_begin(crtc->dev, &iter);
	drm_for_each_connector_iter(conn, &iter) {
		struct apple_connector *connector = to_apple_connector(conn);
		struct platform_device *owner;
		struct drm_connector_state *assignment;

		if (!(mask & drm_connector_mask(conn)))
			continue;
		seen |= drm_connector_mask(conn);
		owner = READ_ONCE(connector->dcp);
		/* Preserve the unrouted, disconnected resume/deferred-flush path. */
		if (!owner && !READ_ONCE(connector->connected))
			continue;
		owned = true;
		assignment = drm_atomic_get_new_connector_state(state, conn);
		if (!assignment)
			assignment = conn->state;
		if (!assignment || assignment->crtc != crtc ||
		    owner != to_apple_crtc(crtc)->dcp || dcp->connector != connector)
			ready = false;
	}
	drm_connector_list_iter_end(&iter);
	if (!ready || seen != mask)
		return false;
	if (fresh && dcp->modes_provisional)
		return false;
	if (fresh && owned && READ_ONCE(dcp->typec_follow_start) &&
	    READ_ONCE(dcp->typec_follow_gen) == READ_ONCE(dcp->typec_generation))
		return dcp_modes_for_connector(dcp, dcp->connector);
	return true;
}

/* Does the display @dcp drives offer @mode? */
bool dcp_has_mode(struct apple_dcp *dcp, const struct drm_display_mode *mode)
{
	return lookup_mode(dcp, mode, NULL);
}

bool dcp_crtc_mode_fixup(struct drm_crtc *crtc,
			 const struct drm_display_mode *mode,
			 struct drm_display_mode *adjusted_mode)
{
	struct apple_crtc *apple_crtc = to_apple_crtc(crtc);
	struct platform_device *pdev = apple_crtc->dcp;
	struct apple_dcp *dcp = platform_get_drvdata(pdev);

	/* Can't be lit: a resume then restores its CRTC disabled, not failing every output. */
	if (READ_ONCE(dcp->crashed))
		return false;
	/* Likewise the CRTC of a display released for a firmware sleep, until it is back. */
	if (READ_ONCE(dcp->sleep_v27_torn))
		return false;

	if (iomfb_is_m4(dcp)) {
		struct drm_display_mode fixed;

		return !iomfb_m4_get_mode(dcp, &fixed) && dcp_notch_mode_known(dcp, mode);
	}

	if (adjusted_mode && adjusted_mode->hdisplay &&
	    adjusted_mode->vdisplay) {
		const struct dcp_display_mode *adj =
			dcp_find_mode(dcp, adjusted_mode);

		if (adj && (dcp_scaling_supported(dcp) ?
			    dcp_phys_mode_admissible(dcp, adj) :
			    dcp_mode_settable(dcp, adjusted_mode)))
			return true;
	}

	/*
	 * A pipeline whose Type-C routes follow their CRTC may be given a
	 * display that another pipeline still drives: apple_encoder_atomic_check()
	 * already resolved adjusted_mode from the owner's catalog and
	 * dcp_crtc_atomic_check() checks it against that pipeline.
	 */
	if (dcp_typec_follows_crtc(dcp))
		return true;

	{
		struct drm_display_mode phys;

		if (dcp_resolve_phys_mode(dcp, mode,
					  dcp_active_scaling_mode(dcp), &phys)) {
			if (adjusted_mode)
				drm_mode_copy(adjusted_mode, &phys);
			return true;
		}
	}

	return false;
}


/*
 * Desktop 26.x external display replugged while the compositor kept its CRTC
 * active: no atomic enable follows, and the firmware, which powered the pipe
 * off with the unplug, swallows every swap.  Run the power-on and mode set the
 * enable would have run, once.
 *
 * Only for a mode the display lists again: a mode whose link has to be proven
 * first, such as the 180 Hz exception mode, is missing from the list for a
 * while after the link comes back, and setting it then fails with no match.
 * The hotplug that lists it sets it (dcp_retrain_active_crtc()), and
 * userspace may pick another mode meanwhile.
 */
static void dcp_desktop_ext_repower(struct apple_dcp *dcp, struct drm_crtc *crtc,
				    struct drm_atomic_commit *commit)
{
	const struct drm_display_mode *phys;
	struct drm_crtc_state *cs;

	bool pipe_off = (dcp->fw_compat == DCP_FIRMWARE_V_26_6_DESKTOP &&
			 dcp->desktop->ext_pipe_off) ||
			READ_ONCE(dcp->ext272_pipe_off);

	if (!pipe_off || dcp->main_display ||
	    READ_ONCE(dcp->mode_state.valid) || !dcp->connector ||
	    !READ_ONCE(dcp->connector->connected))
		return;
	cs = drm_atomic_get_new_crtc_state(commit, crtc);
	if (!cs || !cs->active)
		return;
	phys = dcp_crtc_phys_mode(cs);
	if (!phys->hdisplay)
		return;
	if (!dcp_mode_settable(dcp, phys)) {
		dev_dbg(dcp->dev, "external pipe stays off until " DRM_MODE_FMT " is listed\n",
			DRM_MODE_ARG(phys));
		return;
	}
	dev_dbg(dcp->dev, "re-powering the external pipe of an active CRTC\n");
	if (dcp_poweron(to_apple_crtc(crtc)->dcp))
		return;
	dcp_crtc_atomic_modeset(crtc, commit);
}

/*
 * Does the commit from @old to @new change adaptive sync alone, on an output
 * that takes it only with a mode set (dcp_vrr_reselects())?  A commit that is
 * a mode set anyway applies it there.
 */
VISIBLE_IF_KUNIT bool dcp_vrr_reselect_due(struct apple_dcp *dcp,
					   const struct drm_crtc_state *old,
					   const struct drm_crtc_state *new)
{
	return dcp_vrr_reselects(dcp) && old && new && new->active &&
	       old->vrr_enabled != new->vrr_enabled &&
	       !drm_atomic_crtc_needs_modeset(new) &&
	       READ_ONCE(dcp->mode_state.valid) && dcp->connector &&
	       READ_ONCE(dcp->connector->connected);
}

/*
 * Compositors turn VRR_ENABLED on and off in page flips that do not allow a
 * mode set, as when a game goes fullscreen.  Set the mode the display already
 * runs once more, with the new adaptive sync, ahead of the flip's frame.  The
 * link is down for about 300 ms.
 */
static void dcp_vrr_reselect(struct apple_dcp *dcp, struct drm_crtc *crtc,
			     struct drm_atomic_commit *commit)
{
	struct drm_crtc_state *new = drm_atomic_get_new_crtc_state(commit, crtc);
	int ret;

	if (!dcp_vrr_reselect_due(dcp, drm_atomic_get_old_crtc_state(commit, crtc), new))
		return;

	/* A timing without adaptive sync has none to change. */
	struct dcp_display_mode *mode __free(kfree) = kmalloc_obj(*mode);

	if (!mode || !lookup_mode(dcp, dcp_crtc_phys_mode(new), mode) || !mode->vrr)
		return;

	ret = dcp_crtc_modeset(crtc, commit, true);
	if (ret) {
		dev_warn(dcp->dev, "adaptive sync %s: mode not set again: %d\n",
			 str_on_off(new->vrr_enabled), ret);
		/* The output has no mode now: the hotplug worker sets it again. */
		dcp_mode_invalidate(&dcp->mode_state);
		dcp_queue_hotplug(dcp->connector);
	}
}

static void iomfb_scanout_release_h17p(struct iomfb_scanout_h17p *scanout)
{
	unsigned int i;

	if (!scanout)
		return;
	for (i = 0; i < SWAP_SURFACES; i++)
		if (scanout->fb[i])
			drm_framebuffer_put(scanout->fb[i]);
	kfree(scanout);
}

static struct iomfb_scanout_h17p *
iomfb_scanout_prepare_h17p(struct apple_dcp *dcp, struct drm_crtc *crtc,
			   struct drm_atomic_commit *state)
{
	struct iomfb_scanout_h17p *scanout;
	struct drm_plane *plane;
	struct drm_plane_state *old_state, *new_state;
	unsigned int i, slot;
	int index;

	lockdep_assert_held(&dcp->iomfb.lock);
	scanout = kzalloc_obj(*scanout);
	if (!scanout)
		return NULL;
	INIT_LIST_HEAD(&scanout->link);
	if (dcp->iomfb.scanout) {
		scanout->request = dcp->iomfb.scanout->request;
		for (i = 0; i < SWAP_SURFACES; i++) {
			scanout->fb[i] = dcp->iomfb.scanout->fb[i];
			if (scanout->fb[i])
				drm_framebuffer_get(scanout->fb[i]);
		}
	}

	for_each_oldnew_plane_in_state(state, plane, old_state, new_state, index) {
		if (old_state->crtc != crtc && new_state->crtc != crtc)
			continue;
		slot = to_apple_plane(plane)->iomfb_surf;
		if (slot >= SWAP_SURFACES) {
			iomfb_scanout_release_h17p(scanout);
			return NULL;
		}
		if (scanout->fb[slot])
			drm_framebuffer_put(scanout->fb[slot]);
		scanout->fb[slot] = NULL;
		if (new_state->crtc == crtc && new_state->visible && new_state->fb) {
			scanout->fb[slot] = new_state->fb;
			drm_framebuffer_get(new_state->fb);
		}
	}
	if (dcp->boot_surface_pending && scanout->fb[0]) {
		struct drm_plane_state *primary = crtc->primary ?
			drm_atomic_get_new_plane_state(state, crtc->primary) : NULL;

		/*
		 * Match the explicit slot-zero clear in iomfb_flush() when the
		 * primary plane is disabled; dcp->iomfb.scanout keeps its own
		 * reference pinned until completion replaces it.
		 */
		if (!primary || primary->crtc != crtc || !primary->visible || !primary->fb) {
			drm_framebuffer_put(scanout->fb[0]);
			scanout->fb[0] = NULL;
		}
	}
	if (dcp_is_ext26(dcp)) {
		struct iomfb_scanout_h17p *dropped;
		u64 bytes = ext26_scanout_bytes(scanout);

		/* Reserve every exposed object, including an unsuccessful present. */
		if (dcp->iomfb.scanout)
			bytes = dcpext26_backing_add(bytes,
						   ext26_scanout_bytes(dcp->iomfb.scanout));
		list_for_each_entry(dropped, &dcp->iomfb.dropped, link)
			bytes = dcpext26_backing_add(bytes, ext26_scanout_bytes(dropped));
		if (!dcpext26_backing_fits(dcp->ext26_retained_bytes, bytes)) {
			dev_warn_ratelimited(dcp->dev,
				"native26 backing budget exhausted; new present refused\n");
			/* This scanout has not been exposed to firmware. */
			iomfb_scanout_release_h17p(scanout);
			return NULL;
		}
	}
	return scanout;
}

/*
 * The swap being built carries @frame (NULL: no indicator) in the indicator
 * slot. The snapshot of this present takes the reference, so the image stays
 * alive while the firmware may scan it out, and replays (brightness) keep it.
 * Returns false when there is no snapshot to hold it: the swap must then not
 * carry it. *@was_shown: the panel shows an indicator image now.
 */
bool iomfb_scanout_set_indicator_h17p(struct apple_dcp *dcp,
				       struct dcp_indicator_frame *frame, bool *was_shown)
{
	struct iomfb_scanout_h17p *next = dcp->iomfb.next_scanout;
	struct iomfb_scanout_h17p *shown = dcp->iomfb.scanout;
	unsigned int slot = dcp->camera_ind.surf;

	*was_shown = dcp->camera_ind.has_surf && shown && shown->fb[slot];
	if (!dcp->camera_ind.has_surf || !next) {
		/* Not carried: this swap goes out without the indicator. */
		if (frame)
			dcp_indicator_uncovered(dcp);
		dcp_indicator_frame_put(frame);
		return false;
	}
	if (next->fb[slot])
		drm_framebuffer_put(next->fb[slot]);
	next->fb[slot] = frame ? &frame->fb : NULL;
	return frame;
}

void iomfb_scanout_complete_h17p(struct apple_dcp *dcp, bool shown)
{
	struct iomfb_scanout_h17p *scanout = dcp->iomfb.next_scanout;
	struct iomfb_scanout_h17p *previous = dcp->iomfb.scanout;
	struct dcp_swap_submit_req_h17p *request = &dcp->swap.h17p;
	unsigned int i;

	lockdep_assert_held(&dcp->iomfb.lock);
	if (!scanout)
		return;

	/* Keep common present arguments, including the null output pointers. */
	scanout->request = *request;
	/* Preserve unchanged planes when only a subset was presented. */
	for (i = 0; i < SWAP_SURFACES; i++) {
		if (!(request->swap.swap_enabled & BIT(i)) && previous) {
			scanout->request.surf[i] = previous->request.surf[i];
			scanout->request.surf_iova[i] = previous->request.surf_iova[i];
			scanout->request.swap.src_rect[i] = previous->request.swap.src_rect[i];
			scanout->request.swap.dst_rect[i] = previous->request.swap.dst_rect[i];
			scanout->request.swap.surf_ids[i] = previous->request.swap.surf_ids[i];
			scanout->request.swap.surf_flags[i] = previous->request.swap.surf_flags[i];
			scanout->request.swap.surf_unk[i] = previous->request.swap.surf_unk[i];
		}
		scanout->request.surf_null[i] = !scanout->fb[i];
	}
	/* Brightness re-presents all pinned surfaces with a fresh swap ID. */
	/* Replay only a background established by a completed present. */
	scanout->request.swap.swap_enabled =
		request->swap.swap_enabled & IOMFB_SET_BACKGROUND;
	if (previous)
		scanout->request.swap.swap_enabled |=
			previous->request.swap.swap_enabled & IOMFB_SET_BACKGROUND;
	for (i = 0; i < SWAP_SURFACES; i++)
		if (scanout->fb[i])
			scanout->request.swap.swap_enabled |= BIT(i);
	scanout->request.swap.swap_completed = scanout->request.swap.swap_enabled;
	if (!(request->swap.swap_enabled & IOMFB_SET_BACKGROUND) && previous)
		scanout->request.swap.bg_color = previous->request.swap.bg_color;
	dcp->iomfb.scanout = scanout;
	dcp->iomfb.next_scanout = NULL;
	if (shown && dcp->camera_ind.has_surf)
		dcp_indicator_swap_done(dcp, scanout->fb[dcp->camera_ind.surf]);
	iomfb_scanout_release_h17p(previous);
}

bool iomfb_present_brightness_only_h17p(struct apple_dcp *dcp)
{
	return dcp->iomfb.active && dcp->iomfb.active->brightness_only;
}

bool iomfb_present_has_surface_h17p(const struct dcp_swap_submit_req_h17p *request)
{
	unsigned int i;

	for (i = 0; i < SWAP_SURFACES; i++)
		if (!request->surf_null[i])
			return true;
	return false;
}

bool iomfb_apply_backlight_h17p(struct apple_dcp *dcp,
				const struct dcp_swap_submit_req_h17p *request,
				struct dcp_present_h17p *wire)
{
	struct iomfb_transaction *transaction = dcp->iomfb.active;
	struct dcp_backlight_present present;
	bool have_surface;
	int ret;

	lockdep_assert_held(&dcp->iomfb.lock);
	if (!dcp_backlight_active(dcp)) {
		if (!dcp_has_panel(dcp)) {
			u64 nits;

			if (dcp->fw_compat != DCP_FIRMWARE_V_27_0)
				return true;
			wire->swap[0x354] = 0;
			put_unaligned_le64(0, wire->swap + 0x35e);
			if (!iomfb_present_has_surface_h17p(request))
				return true;
			if (xchg(&dcp->brightness.update, false)) {
				if (dcp_ext_backlight_nits(dcp, &nits)) {
					wire->swap[0x354] = 1;
					put_unaligned_le64(nits,
							   wire->swap + 0x35e);
				} else if (dcp->connector &&
					   READ_ONCE(dcp->connector->bl_level) >= 0) {
					/* DisplayAttributes may still be on their way. */
					smp_store_release(&dcp->brightness.update,
							  true);
				}
			}
			return true;
		}
		if (!dcp->brightness.maximum)
			return false;
		dcp->edr_present_sdr = 0;
		iomfb_encode_backlight_h17p(wire, 0,
					    dcp->brightness.maximum, false);
		return true;
	}
	if (!transaction || !dcp->brightness.maximum) {
		/* The caller drops this present ("swap failed"): say why. */
		dev_warn_ratelimited(dcp->dev,
				     "present dropped: transaction %d brightness maximum %u\n",
				     !!transaction, dcp->brightness.maximum);
		return false;
	}
	have_surface = iomfb_present_has_surface_h17p(request);
	/*
	 * Firmware 27 takes a swap with no surface of its own (a plane removed
	 * alone, every plane off) with the brightness block idle, as macOS sends
	 * its cursor and clear swaps. The level waits for a present of a surface.
	 */
	if (!have_surface && dcp->fw_compat == DCP_FIRMWARE_V_27_0) {
		dcp->edr_present_sdr = 0;
		iomfb_encode_backlight_h17p(wire, 0, dcp->brightness.maximum, false);
		return true;
	}
	ret = dcp_backlight_prepare(dcp, have_surface, &present);
	if (ret && ret != -EALREADY) {
		dev_warn_ratelimited(dcp->dev,
				     "present dropped: backlight prepare %d\n", ret);
		return false;
	}
	if (!ret) {
		transaction->backlight = present;
		transaction->backlight_reserved = true;
	}
	dcp->edr_present_sdr = present.nits;
	iomfb_encode_backlight_h17p(wire, present.nits,
				    dcp->brightness.maximum, !ret);
	return true;
}

void iomfb_present_failed_h17p(struct apple_dcp *dcp)
{
	struct iomfb_transaction *transaction = dcp->iomfb.active;

	if (transaction && transaction->backlight_reserved) {
		dcp_backlight_complete(dcp, transaction->backlight.sequence, false);
		transaction->backlight_reserved = false;
		transaction->backlight_failed = true;
	}
}

bool iomfb_present_complete_h17p(struct apple_dcp *dcp, bool shown)
{
	struct iomfb_transaction *transaction = dcp->iomfb.active;
	struct iomfb_scanout_h17p *dropped, *next;

	lockdep_assert_held(&dcp->iomfb.lock);
	/* The firmware is past every present before this one. */
	list_for_each_entry_safe(dropped, next, &dcp->iomfb.dropped, link) {
		list_del(&dropped->link);
		iomfb_scanout_release_h17p(dropped);
	}
	if (transaction) {
		transaction->completed = true;
		if (transaction->backlight_reserved) {
			dcp_backlight_complete(dcp, transaction->backlight.sequence, true);
			transaction->backlight_reserved = false;
		}
		if (transaction->brightness_only)
			return false;
	}
	if (dcp->fw_compat != DCP_FIRMWARE_V_27_0 || iomfb_v27_opaque_x_id(dcp))
		atomic_cmpxchg(&dcp->iomfb.opaque_x_state, IOMFB_OPAQUE_X_WAITING,
			       IOMFB_OPAQUE_X_NEEDED);
	iomfb_scanout_complete_h17p(dcp, shown);
	return true;
}

enum iomfb_retire_result {
	IOMFB_RETIRE_NONE,
	IOMFB_RETIRE_FULL,
	IOMFB_RETIRE_DONE,
};

/*
 * The firmware accepts presents while an external pipe is not enabled, for
 * instance after a mode set that failed because the sink went away, and then
 * drops them: neither a completion nor an abort follows.  Such a present
 * would hold the queue until its timeout declares the coprocessor crashed,
 * and a teardown waiting for the queue to settle would fail.
 *
 * Shared retirement path for the swap watchdog, paired-stop quiesce, and
 * unplugged-session teardown.  The firmware might still complete or read a
 * retired present: until the firmware completes a later present, a completion
 * of it is ignored, and the framebuffers of the present and those it displaced
 * stay referenced.  Without a completed present for IOMFB_DROPPED_MAX retired
 * ones, returns IOMFB_RETIRE_FULL without modifying queue or watchdog state.
 */
static enum iomfb_retire_result
iomfb_retire_present_locked_h17p(struct apple_dcp *dcp,
				 bool check_deadline,
				 bool check_channels_idle,
				 bool cancel_watchdog,
				 u32 *retired_swap_id)
{
	struct dcp_present_state_h17p *state = &dcp->present_state_h17p;
	u32 swap_id;

	lockdep_assert_held(&dcp->iomfb.lock);
	swap_id = state->swap_id;
	if (READ_ONCE(dcp->crashed) || dcp->iomfb.stopped ||
	    !state->pending || !state->accepted)
		return IOMFB_RETIRE_NONE;
	if (check_deadline && time_before(jiffies, dcp->swap_watchdog_deadline))
		return IOMFB_RETIRE_NONE;
	if (check_channels_idle && !iomfb_channels_idle(dcp))
		return IOMFB_RETIRE_NONE;
	if (!dcp_present_retire_h17p(state, swap_id))
		return IOMFB_RETIRE_FULL;

	*retired_swap_id = swap_id;
	/*
	 * Cancel the retired present's watchdog before the queue moves on: the
	 * next transaction starts from the queue's work under this lock, and
	 * the acceptance of a present it sends may arm the watchdog again.
	 */
	if (cancel_watchdog)
		dcp_swap_watchdog_cancel(dcp);
	iomfb_present_failed_h17p(dcp);
	if (!iomfb_present_brightness_only_h17p(dcp)) {
		dcp_unarm_retained_framebuffers(dcp, swap_id);
		if (dcp->iomfb.next_scanout) {
			list_add_tail(&dcp->iomfb.next_scanout->link,
				      &dcp->iomfb.dropped);
			dcp->iomfb.next_scanout = NULL;
		}
	}
	iomfb_queue_advance(dcp);
	return IOMFB_RETIRE_DONE;
}

/*
 * Called by the swap watchdog: retire the present.  *@attachment receives the
 * Type-C attachment the present was begun for (iomfb_present_begun_h17p()),
 * or the current unplug count on firmware without the queue.
 */
bool iomfb_retire_dropped_present_h17p(struct apple_dcp *dcp, u64 *attachment)
{
	enum iomfb_retire_result res;
	u32 swap_id = 0;

	*attachment = READ_ONCE(dcp->typec_unplugs);
	if (!iomfb_uses_queue(dcp))
		return true;

	scoped_guard(mutex, &dcp->iomfb.lock) {
		/* The display it was started for (iomfb_present_begun_h17p()). */
		*attachment = dcp->present_state_h17p.attachment;
		res = iomfb_retire_present_locked_h17p(dcp, true, false, false,
						       &swap_id);
	}
	if (res == IOMFB_RETIRE_DONE)
		dcp_peer_record_retired_v27(dcp, swap_id);
	return res != IOMFB_RETIRE_NONE;
}

/*
 * Retire an accepted present whose completion was lost after a sink went away
 * while the swap watchdog was already cancelled (for example during CRTC
 * power-off). Scanout DMA references stay pinned on dcp->iomfb.dropped until
 * the pair stops and the pipe is shut down. When the retired-present table is
 * full, leave the present in flight (without recording a peer retired ID or
 * signalling vblank) but still return true so the caller can run its follow-up
 * settle in case a late completion arrives and clears the table.
 */
bool iomfb_retire_stalled_present_h17p(struct apple_dcp *dcp)
{
	enum iomfb_retire_result res;
	u32 swap_id = 0;

	if (!iomfb_uses_queue(dcp))
		return false;

	scoped_guard(mutex, &dcp->iomfb.lock)
		res = iomfb_retire_present_locked_h17p(dcp, false, true, true,
						       &swap_id);
	if (res == IOMFB_RETIRE_DONE) {
		dcp_peer_record_retired_v27(dcp, swap_id);
		dcp_drm_crtc_vblank(dcp->crtc);
	}
	return res != IOMFB_RETIRE_NONE;
}

/*
 * A present begins (the firmware's answer to its swap start): it is for the
 * display attached when the host started it (@attachment, the detaches
 * before it as typec_unplugs counted them, carried by its SwapStart). Its
 * watchdog compares that with the count when it retires the present
 * (dcp_swap_watchdog()): a present started before a detach, whenever the
 * firmware answers its start or accepts it, belongs to the display that
 * went, not to one attached since. Outputs without Type-C detaches keep
 * their first count. In the IOMFB receive thread, as the present's state.
 */
void iomfb_present_begun_h17p(struct apple_dcp *dcp, u64 attachment)
{
	dcp->present_state_h17p.attachment = attachment;
}

/*
 * The display a present was taken for went: its Type-C attachment ended
 * (dcp_dptx_disconnect_oob()), or its CRTC is turned off after that
 * (@poweroff, dcp_poweroff()). On firmware with the IOMFB queue a present
 * the firmware accepted and has not completed may never complete now, and
 * the queue waits behind it: its swap watchdog is kept to retire it
 * (dcp_swap_watchdog_keep()). Under the queue's lock, as the firmware's
 * acceptance (which arms the watchdog) and completion are, so a present
 * accepted meanwhile is either seen here or armed after. A power-off with
 * no such present stops the watchdog, as before. Whether a present is the
 * lost display's is decided by the attachment it was begun for
 * (iomfb_present_begun_h17p()), not by whether it was accepted by now: one
 * accepted after this is retired without a retrain too. Returns whether
 * one was in flight.
 */
bool iomfb_present_lost(struct apple_dcp *dcp, bool poweroff)
{
	struct dcp_present_state_h17p *state = &dcp->present_state_h17p;

	if (!iomfb_uses_queue(dcp)) {
		if (poweroff)
			cancel_delayed_work(&dcp->swap_watchdog_wq);
		return false;
	}
	guard(mutex)(&dcp->iomfb.lock);
	if (state->pending && state->accepted) {
		dcp_swap_watchdog_keep(dcp);
		return true;
	}
	if (poweroff)
		cancel_delayed_work(&dcp->swap_watchdog_wq);
	return false;
}

/* Release a present's scanout unless it is displayed or was dropped. */
VISIBLE_IF_KUNIT void iomfb_scanout_put_h17p(struct apple_dcp *dcp,
					     struct iomfb_scanout_h17p *scanout)
{
	/* A transaction that never started is released without the lock. */
	if (!scanout)
		return;
	lockdep_assert_held(&dcp->iomfb.lock);
	if (scanout == dcp->iomfb.scanout || !list_empty(&scanout->link))
		return;
	if (dcp->iomfb.next_scanout == scanout)
		dcp->iomfb.next_scanout = NULL;
	if (dcp_is_ext26(dcp)) {
		/* An unsuccessful present can still have exposed its IOVAs. */
		list_add_tail(&scanout->link, &dcp->ext26_retained);
		dcp->ext26_retained_bytes = dcpext26_backing_add(
			dcp->ext26_retained_bytes, ext26_scanout_bytes(scanout));
		return;
	}
	iomfb_scanout_release_h17p(scanout);
}

static void iomfb_backlight_start(struct apple_dcp *dcp,
				  struct iomfb_transaction *transaction)
{
	struct iomfb_scanout_h17p *scanout = dcp->iomfb.scanout;
	bool have_surface = false;
	unsigned int i;

	if ((!dcp_backlight_pending(dcp) && !READ_ONCE(dcp->edr_ramping) &&
	     !READ_ONCE(dcp->edr_wind_down)) ||
	    !READ_ONCE(dcp->mode_state.valid) || !scanout ||
	    !dcp->connector || !dcp->connector->connected)
		return;
	for (i = 0; i < SWAP_SURFACES; i++)
		have_surface |= !!scanout->fb[i];
	if (!have_surface)
		return;
	/*
	 * That surface is the frame from before the sleep. With hold, the level waits for
	 * the compositor's first frame, which then carries it, as macOS lights its backlight
	 * after the first frame.
	 */
	if (READ_ONCE(dcp->s2r_scanout_stale)) {
		WRITE_ONCE(dcp->s2r_scanout_stale, false);
		dev_info(dcp->dev, "wake: brightness present %s\n",
			 READ_ONCE(dcp->s2r_scanout_hold) ? "held for the first new frame" :
			 "on the frame from before the sleep");
	}
	if (READ_ONCE(dcp->s2r_scanout_hold))
		return;

	dcp->swap.h17p = scanout->request;
	if (dcp->fw_compat == DCP_FIRMWARE_V_27_0) {
		if (dcp_v27_idle_cache_supported(dcp))
			iomfb_v27_idle_cache_kick(dcp);
		if (dcp_v27_blm_settle_supported(dcp))
			iomfb_v27_blm_kick(dcp);
		iomfb_present_backlight_v27(dcp);
	} else {
		iomfb_present_backlight_h17p(dcp);
	}
}

static void iomfb_backlight_release(struct iomfb_transaction *transaction)
{
	kfree(transaction);
}

static void iomfb_backlight_kick(struct apple_dcp *dcp)
{
	struct iomfb_transaction *transaction;

	transaction = kzalloc_obj(*transaction);
	if (!transaction)
		return;
	transaction->start = iomfb_backlight_start;
	transaction->release = iomfb_backlight_release;
	transaction->brightness_only = true;
	transaction->presentation = true;
	if (iomfb_queue(dcp, transaction))
		kfree(transaction);
}

/*
 * A firmware 27 panel's EDR ramp short of its target with no frame for a
 * while: present the frame again, brightness only, and its swap takes the
 * next step (dcp_edr_prepare_v27()).  A compositor that presents a still
 * HDR frame once reaches the full headroom as on macOS.
 */
static void iomfb_edr_tick(struct work_struct *work)
{
	struct apple_dcp *dcp = container_of(to_delayed_work(work), struct apple_dcp,
					  iomfb.edr_tick);

	if (READ_ONCE(dcp->edr_ramping))
		iomfb_backlight_kick(dcp);
}

/*
 * Wind firmware 27 panel EDR down to 1.0 at SDR white before a power-off
 * or mode set. Firmware 27 restores the last non-zero swap brightness when
 * it enables the backlight again; if that level was boosted (SDR white x H),
 * the panel keeps the 1 / H EDR scale without the boost until the next power
 * cycle. Present the standing surface once at SDR white with scale and
 * headroom 1.0 and settle the queue before blanking, A484(0), or mode set.
 */
void iomfb_edr_wind_down_v27(struct apple_dcp *dcp)
{
	if (!dcp || dcp->fw_compat != DCP_FIRMWARE_V_27_0 ||
	    !dcp_has_panel(dcp) || !iomfb_uses_queue(dcp) ||
	    READ_ONCE(dcp->crashed))
		return;
	WRITE_ONCE(dcp->edr_ramping, false);
	if (dcp->iomfb.edr_tick.work.func)
		cancel_delayed_work_sync(&dcp->iomfb.edr_tick);
	if (dcp->edr_restart ||
	    (dcp->edr_hm <= DCP_EDR_UNITY && !dcp->edr_sent))
		return;
	WRITE_ONCE(dcp->edr_wind_down, true);
	iomfb_backlight_kick(dcp);
	if (iomfb_queue_settle(dcp, msecs_to_jiffies(500)))
		dev_warn(dcp->dev, "V27 EDR wind-down did not settle\n");
	WRITE_ONCE(dcp->edr_wind_down, false);
}

/*
 * Record that a firmware 27 panel's pipe powered off: hold EDR at 1.0 on
 * wake presents until the firmware reports the backlight on again (D598),
 * then restart the ramp from 1.0.
 */
void iomfb_edr_poweroff_v27(struct apple_dcp *dcp)
{
	if (!dcp || dcp->fw_compat != DCP_FIRMWARE_V_27_0 ||
	    !dcp_has_panel(dcp))
		return;
	dcp->edr_restart = true;
	WRITE_ONCE(dcp->edr_bl_off, true);
	WRITE_ONCE(dcp->edr_ramping, false);
	if (dcp->iomfb.edr_tick.work.func)
		cancel_delayed_work(&dcp->iomfb.edr_tick);
}

/*
 * After a V27 sleep's power-on: the last frame again at once. macOS has
 * frames queued before the panel's plug; the firmware brings the
 * link up and exports the panel's modes only with one pending.
 */
static void iomfb_wake_present_start(struct apple_dcp *dcp,
				     struct iomfb_transaction *transaction)
{
	struct iomfb_scanout_h17p *scanout = dcp->iomfb.scanout;
	bool have_surface = false;
	unsigned int i;

	if (!READ_ONCE(dcp->mode_state.valid) || !scanout || !dcp->connector)
		return;
	for (i = 0; i < SWAP_SURFACES; i++)
		have_surface |= !!scanout->fb[i];
	if (!have_surface)
		return;
	dev_info(dcp->dev, "presenting the last frame again after the power-on\n");
	/*
	 * This present comes before DRM's DPMS-on and the backlight core's resume, so it carries
	 * the panel's level rather than the blanked 0 (dcp_backlight_wake_lit()). It is not a
	 * resend either: the once-a-second resend budget stays for the firmware's enable-backlight
	 * request after the power-on, which must be answered by a present before the firmware
	 * enables its stage-1 blocks.
	 */
	if (dcp_has_panel(dcp) && dcp_backlight_active(dcp)) {
		int nits = dcp_backlight_wake_lit(dcp);

		dev_dbg(dcp->dev, "the first frame after the power-on carries %d nits\n", nits);
	}
	dcp->swap.h17p = scanout->request;
	/* macOS sends the colour matrix and its correction before the first swap. */
	iomfb_present_matrix_v27(dcp);
}

void iomfb_v27_wake_present(struct apple_dcp *dcp)
{
	struct iomfb_transaction *transaction;

	transaction = kzalloc_obj(*transaction);
	if (!transaction)
		return;
	transaction->start = iomfb_wake_present_start;
	transaction->release = iomfb_backlight_release;
	transaction->brightness_only = true;
	transaction->presentation = true;
	if (iomfb_queue(dcp, transaction))
		kfree(transaction);
}

int iomfb_configure_backlight_h17p(struct apple_dcp *dcp, u32 maximum,
				   bool inherited_valid, u32 inherited,
				   bool default_valid, u32 default_nits)
{
	if (!iomfb_uses_queue(dcp))
		return -EINVAL;
	return dcp_backlight_configure(dcp, maximum, inherited_valid, inherited,
				       default_valid, default_nits, iomfb_backlight_kick);
}

struct iomfb_atomic_transaction {
	struct iomfb_transaction transaction;
	struct drm_atomic_commit *state;
	struct drm_crtc *crtc;
	struct apple_dcp *dcp;
	struct iomfb_scanout_h17p *scanout;
};

static void iomfb_atomic_start(struct apple_dcp *dcp,
			       struct iomfb_transaction *transaction)
{
	struct iomfb_atomic_transaction *atomic = container_of(transaction,
					 struct iomfb_atomic_transaction, transaction);

	if (!READ_ONCE(dcp->mode_state.valid) || !dcp->connector || !dcp->connector->connected) {
		schedule_work(&dcp->vblank_wq);
		return;
	}
	atomic->scanout = iomfb_scanout_prepare_h17p(dcp, atomic->crtc, atomic->state);
	if (!atomic->scanout) {
		/* Only native26 admission refuses unexposed backing nonfatally. */
		if (!dcp_is_ext26(dcp))
			WRITE_ONCE(dcp->crashed, true);
		schedule_work(&dcp->vblank_wq);
		return;
	}
	dcp->iomfb.next_scanout = atomic->scanout;
	/* The first frame since the wake, the compositor's: the held level goes with it. */
	WRITE_ONCE(dcp->s2r_scanout_stale, false);
	if (READ_ONCE(dcp->s2r_scanout_hold)) {
		WRITE_ONCE(dcp->s2r_scanout_hold, false);
		dev_info(dcp->dev, "wake: first new frame, backlight back with it\n");
	}
	if (dcp->fw_compat == DCP_FIRMWARE_V_27_0)
		iomfb_flush_v27(dcp, atomic->crtc, atomic->state);
	else
		iomfb_flush_h17p(dcp, atomic->crtc, atomic->state);
}

static void iomfb_atomic_release(struct iomfb_transaction *transaction)
{
	struct iomfb_atomic_transaction *atomic = container_of(transaction,
					 struct iomfb_atomic_transaction, transaction);

	iomfb_scanout_put_h17p(atomic->dcp, atomic->scanout);
	drm_atomic_commit_put(atomic->state);
	kfree(atomic);
}

/*
 * How long the firmware may take to answer a present already sent when its
 * display's unplug powered the pipe off. It answers calls then; a present
 * still unanswered by this time is left to the swap watchdog and the queue's
 * timeout.
 */
#define IOMFB_UNPLUG_REPLY_MS	500

/* A present on its way to the firmware, or its reply still to be handled. */
static bool iomfb_present_unanswered(struct apple_dcp *dcp)
{
	return !iomfb_channels_idle(dcp) ||
	       (READ_ONCE(dcp->present_state_h17p.pending) &&
		!READ_ONCE(dcp->present_state_h17p.accepted));
}

/* The commit of the compositor's present in flight, referenced, if it is one. */
static struct drm_crtc_commit *iomfb_active_commit_locked(struct apple_dcp *dcp)
{
	struct iomfb_transaction *transaction = dcp->iomfb.active;
	struct iomfb_atomic_transaction *atomic;
	struct drm_crtc_state *state;

	lockdep_assert_held(&dcp->iomfb.lock);
	if (!transaction || transaction->start != iomfb_atomic_start)
		return NULL;
	atomic = container_of(transaction, struct iomfb_atomic_transaction, transaction);
	state = drm_atomic_get_new_crtc_state(atomic->state, atomic->crtc);
	return state && state->commit ? drm_crtc_commit_get(state->commit) : NULL;
}

/*
 * The firmware reported the unplug of the CRTC's display, and powered the
 * pipe off with it (dcp_typec_fw_display()). It still answers calls, but it
 * completes no present of that display any more. A present it accepted stays
 * in flight, and the queue holds every later call behind it until the
 * queue's timeout declares the coprocessor crashed: a clear swap and the
 * power-off behind it, or a sleep.
 *
 * End the departing session's present: one already sent gets its reply first.
 * One the firmware accepted is retired as the swap watchdog would retire it
 * (iomfb_retire_dropped_present_h17p()), its framebuffers kept until a later
 * present completes, and its own flip is finished as failed. Presents still
 * queued are not sent to the gone display (iomfb_atomic_start()).
 *
 * Returns true when the pipe is to be sent nothing: no scanout of ours is
 * left to stop. False when it is powered off as before: on firmware without
 * the queue, for another display the firmware reported on the pipe since,
 * and for a pair, which stops through its own sequence. A present that still
 * holds the queue keeps the swap watchdog armed, which retires it in turn.
 */
bool iomfb_end_unplugged_session_h17p(struct apple_dcp *dcp)
{
	unsigned long deadline = jiffies + msecs_to_jiffies(IOMFB_UNPLUG_REPLY_MS);
	struct dcp_present_state_h17p *state = &dcp->present_state_h17p;
	struct drm_crtc_commit *commit = NULL;
	enum iomfb_retire_result res = IOMFB_RETIRE_NONE;
	enum dcp_typec_fw_display display;
	bool held = false, gone;
	u32 swap_id = 0;

	if (!iomfb_uses_queue(dcp))
		return false;

	for (;;) {
		long left = deadline - jiffies;

		if (left > 0)
			wait_event_timeout(dcp->channels_idle_wq,
					   !iomfb_present_unanswered(dcp), left);
		mutex_lock(&dcp->iomfb.lock);
		/* A reply's callback can send the next call of its present. */
		if (!iomfb_present_unanswered(dcp) || time_after_eq(jiffies, deadline))
			break;
		mutex_unlock(&dcp->iomfb.lock);
	}

	if (READ_ONCE(dcp->crashed) || dcp->iomfb.stopped) {
		mutex_unlock(&dcp->iomfb.lock);
		return true;
	}
	display = dcp_typec_fw_display(dcp);
	swap_id = state->swap_id;
	/*
	 * A present accepted for a display that went: with none on the pipe
	 * any more, or begun before the firmware's last unplug report. One
	 * begun for a display reported on the pipe since is that display's,
	 * and completes as usual.
	 */
	gone = display == DCP_TYPEC_FW_UNPLUGGED ||
	       READ_ONCE(dcp->present_fw_unplugs) != dcp_typec_fw_unplugs(dcp);
	if (state->pending && gone) {
		if (state->accepted && iomfb_channels_idle(dcp)) {
			commit = iomfb_active_commit_locked(dcp);
			res = iomfb_retire_present_locked_h17p(dcp, false, true,
							       true, &swap_id);
			if (res != IOMFB_RETIRE_DONE) {
				if (res == IOMFB_RETIRE_FULL)
					dev_warn(dcp->dev,
						 "present %u of the unplugged display not retired: no room\n",
						 swap_id);
				if (commit)
					drm_crtc_commit_put(commit);
				commit = NULL;
				held = true;
			}
		} else {
			dev_warn(dcp->dev, "present %u of the unplugged display unanswered\n",
				 swap_id);
			held = true;
		}
	}
	mutex_unlock(&dcp->iomfb.lock);

	/* The swap watchdog stays the recovery of a present still held. */
	if (held) {
		dcp_swap_watchdog_arm(dcp);
	} else if (res == IOMFB_RETIRE_DONE) {
		dcp_peer_record_retired_v27(dcp, swap_id);
		if (commit && dcp->crtc)
			dcp_drm_crtc_flip_lost(dcp->crtc, &commit->flip_done, -ENODEV);
		if (commit)
			drm_crtc_commit_put(commit);
	}
	/*
	 * Another display's pipe, and a pair (active or transitioning), are
	 * powered off as before.
	 */
	if (smp_load_acquire(&dcp->peer_transition_active) ||
	    smp_load_acquire(&dcp->peer_frames.active) ||
	    display == DCP_TYPEC_FW_REPLACED)
		return false;
	return true;
}

/*
 * The firmware reported the Type-C display unplugged (dcp_typec_fw_hotplug()),
 * having powered its pipe off: a present it accepted will not complete, even
 * if the CRTC never turns off. Have the swap watchdog retire it.
 */
void iomfb_watch_unplugged_present_h17p(struct apple_dcp *dcp)
{
	if (iomfb_uses_queue(dcp) && dcp_is_typec_output(dcp) &&
	    READ_ONCE(dcp->present_state_h17p.pending) &&
	    READ_ONCE(dcp->present_state_h17p.accepted))
		dcp_swap_watchdog_arm(dcp);
}

/*
 * A nonblocking commit's own worker may sleep and holds no DRM lock. A start
 * can wait for mailbox space, which would hold back every later CRTC's flush,
 * so only a commit that flushes one active CRTC starts its present directly.
 */
static bool iomfb_commit_starts_direct(struct drm_atomic_commit *state)
{
	struct drm_crtc_state *new;
	struct drm_crtc *crtc;
	unsigned int active = 0;
	int i;

	if (current_work() != &state->commit_work)
		return false;
	for_each_new_crtc_in_state(state, crtc, new, i)
		active += new->active;
	return active == 1;
}

static void iomfb_queue_atomic(struct apple_dcp *dcp, struct drm_crtc *crtc,
			       struct drm_atomic_commit *state)
{
	struct iomfb_atomic_transaction *atomic;
	struct drm_crtc_state *crtc_state;
	int ret;

	if (READ_ONCE(dcp->iomfb.presentation_paused) ||
	    READ_ONCE(dcp->iomfb.peer_paused)) {
		schedule_work(&dcp->vblank_wq);
		return;
	}
	atomic = kzalloc_obj(*atomic);
	if (!atomic)
		goto failed;
	atomic->transaction.start = iomfb_atomic_start;
	atomic->transaction.presentation = true;
	atomic->transaction.release = iomfb_atomic_release;
	atomic->state = drm_atomic_commit_get(state);
	atomic->crtc = crtc;
	atomic->dcp = dcp;
	crtc_state = drm_atomic_get_new_crtc_state(state, crtc);
	atomic->transaction.pace_ns = crtc_state ? dcp_pace_ns(dcp, crtc_state) : 0;
	ret = iomfb_queue_admit(dcp, &atomic->transaction,
				iomfb_commit_starts_direct(state));
	if (!ret)
		return;
	iomfb_atomic_release(&atomic->transaction);
	if (ret == -EAGAIN) {
		schedule_work(&dcp->vblank_wq);
		return;
	}
failed:
	WRITE_ONCE(dcp->crashed, true);
	schedule_work(&dcp->vblank_wq);
}

void dcp_flush(struct drm_crtc *crtc, struct drm_atomic_commit *commit)
{
	struct platform_device *pdev = to_apple_crtc(crtc)->dcp;
	struct apple_dcp *dcp = platform_get_drvdata(pdev);
	bool route_ready;

	if (iomfb_is_m4(dcp)) {
		struct drm_plane_state *plane = drm_atomic_get_new_plane_state(commit,
									     crtc->primary);
		struct drm_crtc_state *new = drm_atomic_get_new_crtc_state(commit, crtc);
		struct drm_gem_dma_object *obj;
		bool prev_edr = READ_ONCE(dcp->output_edr);
		ktime_t presented = KTIME_MIN;
		int ret;

		if (!new || !new->active)
			return;
		dcp_edr_sync(dcp, crtc, commit);
		ret = iomfb_m4_error(dcp);
		/* The colour matrix goes with this commit's frame, else the one shown. */
		if (!ret && new->color_mgmt_changed && iomfb_m4_has_ctm(dcp))
			ret = iomfb_m4_set_ctm(dcp, new->ctm ? new->ctm->data : NULL,
					       !plane, &presented);
		/* A CRTC-only commit publishes no new framebuffer. */
		if (!ret && plane) {
			/* A notch-free mode is scanned out below the notch rows. */
			u32 dst_y = dcp_m4_notch_y(dcp, &new->mode);

			obj = plane->fb ? drm_fb_dma_get_gem_obj(plane->fb, 0) : NULL;
			ret = obj ? iomfb_m4_present_at(dcp, plane->fb, obj->dma_addr,
							obj->base.size, dst_y, &presented) :
				    -EINVAL;
			if (!ret)
				dcp_notch_scanned_out(dcp, dst_y);
		} else if (!ret && READ_ONCE(dcp->output_edr) != prev_edr &&
			   presented == KTIME_MIN) {
			/* Re-present the standing frame so EDR toggles live without a flip. */
			ret = iomfb_m4_sync_edr(dcp, &presented);
		}
		if (ret) {
			dcp_drm_crtc_error(to_apple_crtc(crtc), new, -EIO);
		} else if (presented != KTIME_MIN) {
			/*
			 * The flip completed when the firmware's D590 message
			 * came in, not when this worker got to run: stamp the
			 * event with that time as it is (no swap_start correction),
			 * matching iomfb_v26_6_flush().
			 */
			dcp->swap_start = KTIME_MIN;
			dcp_drm_crtc_page_flip(dcp, presented);
		} else {
			/*
			 * No swap was sent (a CRTC-only commit): complete now,
			 * with the flip sequence as it stands rather than 0.
			 */
			dcp_drm_crtc_no_swap(dcp, ktime_get());
		}
		return;
	}

	if (dcp->fw_compat == DCP_FIRMWARE_V_26_6) {
		iomfb_v26_6_flush(dcp, crtc, commit);
		return;
	}

	/* T6040 S2R: no swap until the external link work is through. */
	if (READ_ONCE(dcp->ext_relinking)) {
		schedule_work(&dcp->vblank_wq);
		return;
	}

	/*
	 * Resume from disk: the firmware session the flip would go to is gone
	 * and the new one is not up yet (or never came up).  Complete the
	 * flip without a swap; the restart re-commits the mode and the frame.
	 */
	if (dcp_hib_gated(dcp)) {
		schedule_work(&dcp->vblank_wq);
		return;
	}

	dcp_desktop_ext_repower(dcp, crtc, commit);
	if (dcp->fw_compat == DCP_FIRMWARE_V_14_7) {
		if (READ_ONCE(dcp->mode_state.valid) && dcp->connector &&
		    READ_ONCE(dcp->connector->connected) &&
		    !(to_apple_atomic_state(commit)->failed_routes & drm_crtc_mask(crtc)))
			dcp_edr_sync(dcp, crtc, commit);
		iomfb_v14_7_flush(dcp, crtc, commit);
		return;
	}

	route_ready = dcp_crtc_route_ready(crtc, commit, true);
	if (route_ready &&
	    !(to_apple_atomic_state(commit)->failed_routes & drm_crtc_mask(crtc)))
		dcp_vrr_reselect(dcp, crtc, commit);
	if (READ_ONCE(dcp->mode_state.valid) && dcp->connector &&
	    READ_ONCE(dcp->connector->connected) &&
	    !(to_apple_atomic_state(commit)->failed_routes & drm_crtc_mask(crtc))) {
		/* A panel's EDR switches without a mode set (dcp_edr_live()). */
		dcp_edr_sync(dcp, crtc, commit);
		if (route_ready)
			dcp_hdr_metadata_sync(dcp, crtc, commit);
	}

	if (iomfb_uses_queue(dcp)) {
		iomfb_queue_atomic(dcp, crtc, commit);
		return;
	}
	/*
	 * DCP does not complete swaps after a link loss.  A plane-only commit
	 * arriving between the reconnect callback and the required modeset
	 * would otherwise leave an unsignalled flip event in front of the
	 * recovery commit.  Modesets set valid_mode before reaching flush.
	 *
	 * The same applies while a connector is still disconnected: resume
	 * re-runs the modeset, which marks the mode valid again, before the
	 * firmware has reported the display back.
	 */
	if ((to_apple_atomic_state(commit)->failed_routes & drm_crtc_mask(crtc)) ||
	    !route_ready ||
	    !READ_ONCE(dcp->mode_state.valid) || !dcp->connector || !dcp->connector->connected) {
		schedule_work(&dcp->vblank_wq);
		return;
	}

	if (dcp_channel_busy(&dcp->ch_cmd))
	{
		if (!dcp->ch_cmd.warned_busy) {
			dev_err(dcp->dev, "unexpected busy command channel\n");
			dcp->ch_cmd.warned_busy = true;
		}
		/* HACK: issue a delayed vblank event to avoid timeouts in
		 * drm_atomic_helper_wait_for_vblanks().
		 */
		schedule_work(&dcp->vblank_wq);
		return;
	} else if (dcp->ch_cmd.warned_busy) {
		dcp->ch_cmd.warned_busy = false;
	}

	switch (dcp->fw_compat) {
	case DCP_FIRMWARE_V_12_3:
		iomfb_flush_v12_3(dcp, crtc, commit);
		break;
	case DCP_FIRMWARE_V_13_5:
		iomfb_flush_v13_3(dcp, crtc, commit);
		break;
	case DCP_FIRMWARE_V_14_7_TEMPLATE:
		iomfb_flush_v14_7_0(dcp, crtc, commit);
		break;
	case DCP_FIRMWARE_V_26_6_DESKTOP:
		iomfb_flush_v26_6_desktop(dcp, crtc, commit);
		break;
	case DCP_FIRMWARE_H17P:
		iomfb_flush_h17p(dcp, crtc, commit);
		break;
	case DCP_FIRMWARE_V_27_0:
		iomfb_flush_v27(dcp, crtc, commit);
		break;
	default:
		WARN_ONCE(true, "Unexpected firmware version: %u\n", dcp->fw_compat);
		break;
	}
}

static void iomfb_start(struct apple_dcp *dcp)
{
	switch (dcp->fw_compat) {
	case DCP_FIRMWARE_V_12_3:
		iomfb_start_v12_3(dcp);
		break;
	case DCP_FIRMWARE_V_13_5:
		iomfb_start_v13_3(dcp);
		break;
	case DCP_FIRMWARE_V_14_7_TEMPLATE:
		iomfb_start_v14_7_0(dcp);
		break;
	case DCP_FIRMWARE_V_26_6_DESKTOP:
		iomfb_start_v26_6_desktop(dcp);
		break;
	case DCP_FIRMWARE_H17P:
		iomfb_start_h17p(dcp);
		break;
	case DCP_FIRMWARE_V_27_0:
		iomfb_start_v27(dcp);
		break;
	default:
		WARN_ONCE(true, "Unexpected firmware version: %u\n", dcp->fw_compat);
		break;
	}
}

bool dcp_boot_surface_pending(struct platform_device *pdev)
{
	struct apple_dcp *dcp = pdev ? platform_get_drvdata(pdev) : NULL;

	return dcp && READ_ONCE(dcp->boot_surface_pending);
}

bool dcp_is_initialized(struct platform_device *pdev)
{
	struct apple_dcp *dcp = platform_get_drvdata(pdev);

	return dcp->active;
}

static void iomfb_recv_message(struct apple_dcp *dcp, u64 message)
{
	enum dcpep_type type = FIELD_GET(IOMFB_MESSAGE_TYPE, message);

	if (dcp_fail_stop(dcp) && READ_ONCE(dcp->crashed))
		return;

	if (type == IOMFB_MESSAGE_TYPE_INITIALIZED) {
		/*
		 * H17P reports its interface version (bits 63:48) and a
		 * firmware hash in the high half of the InitComplete word.
		 * The transport below it is unchanged.
		 */
		if (dcp->fw_compat == DCP_FIRMWARE_H17P)
			dev_info(dcp->dev,
				 "IOMFB: init complete %#llx (version %llu)\n",
				 message,
				 FIELD_GET(GENMASK_ULL(63, 48), message));
		if (dcp_is_ext26(dcp)) {
			dev_dbg(dcp->dev, "native26 DCPLink ready before AFK startup\n");
			complete_all(&dcp->ext26_link_ready);
		} else {
			iomfb_start(dcp);
		}
	} else if (type == IOMFB_MESSAGE_TYPE_MSG)
		dcpep_got_msg(dcp, message);
	else
		dev_warn(dcp->dev, "Ignoring unknown message %llx\n", message);
}

void iomfb_recv_msg(struct apple_dcp *dcp, u64 message)
{
	if (!iomfb_uses_queue(dcp)) {
		iomfb_recv_message(dcp, message);
		return;
	}

	mutex_lock(&dcp->iomfb.lock);
	WRITE_ONCE(dcp->iomfb.owner, current);
	if (!dcp->iomfb.stopped)
		iomfb_recv_message(dcp, message);
	WRITE_ONCE(dcp->iomfb.owner, NULL);
	iomfb_queue_advance(dcp);
	mutex_unlock(&dcp->iomfb.lock);
}

void iomfb_ext26_start(struct apple_dcp *dcp)
{
	guard(mutex)(&dcp->iomfb.lock);
	WRITE_ONCE(dcp->iomfb.owner, current);
	iomfb_start(dcp);
	WRITE_ONCE(dcp->iomfb.owner, NULL);
	iomfb_queue_advance(dcp);
}

/*
 * Resume from disk: the image restore wrote the arena's pages through the
 * cacheable linear map and cleaned them only to the PoU
 * (arch/arm64/kernel/hibernate-asm.S).  The DCP is not DMA-coherent (no
 * dma-coherent in its node), its arena is mapped non-cacheable, and a dirty
 * line of the linear alias could be written back over what the host writes
 * through that mapping, or hold what the firmware should read.  Clean the
 * linear alias to the PoC before the arena is cleared and handed over.
 */
static void iomfb_hib_clean_shmem(struct apple_dcp *dcp)
{
	size_t off;

	if (dev_is_dma_coherent(dcp->dev))
		return;
	for (off = 0; off < DCP_SHMEM_SIZE; off += PAGE_SIZE) {
		void *va = dcp->shmem + off;
		struct page *page = is_vmalloc_addr(va) ? vmalloc_to_page(va) :
							  virt_to_page(va);
		unsigned long lin;

		if (!page)
			continue;
		lin = (unsigned long)page_address(page);
		dcache_clean_poc(lin, lin + PAGE_SIZE);
	}
}

int iomfb_start_rtkit(struct apple_dcp *dcp)
{
	dma_addr_t shmem_iova;
	int ret;

	if (iomfb_uses_queue(dcp)) {
		mutex_lock(&dcp->iomfb.lock);
		if (dcp->iomfb.active || dcp->iomfb.scanout) {
			mutex_unlock(&dcp->iomfb.lock);
			return -EBUSY;
		}
		dcp->iomfb.stopped = false;
		mutex_unlock(&dcp->iomfb.lock);
	}

	/*
	 * H17P firmware expects the remote allocator endpoint to be started
	 * before IOMFB.  A firmware subsystem whose endpoint was never started
	 * has nothing answering it on the AP side, and without this one the
	 * display DART faults.
	 */
	if ((dcp->fw_compat == DCP_FIRMWARE_H17P ||
	     dcp->fw_compat == DCP_FIRMWARE_V_27_0) &&
	    dcp->hw.iomfb_method_profile != DCP_IOMFB_METHODS_H17P_EXTERNAL &&
	    !dcp_is_ext26(dcp)) {
		/*
		 * Firmware 27 lists the endpoints its application uses. Some
		 * builds (T8112's 27.2 DCP) have no remote allocator there, and
		 * starting an endpoint the firmware does not advertise fails.
		 */
		if (dcp->fw_compat == DCP_FIRMWARE_V_27_0 &&
		    !apple_rtkit_has_endpoint(dcp->rtk, REMOTE_ALLOC_ENDPOINT)) {
			dev_dbg(dcp->dev, "remote allocator not advertised; IOMFB endpoint %sadvertised\n",
				 apple_rtkit_has_endpoint(dcp->rtk, IOMFB_ENDPOINT) ? "" : "not ");
		} else {
			ret = apple_rtkit_start_ep(dcp->rtk, REMOTE_ALLOC_ENDPOINT);
			if (ret)
				return ret;
		}
	}
	/* Desktop 26.x started the transport with its auxiliary endpoints. */
	if (dcp->fw_compat != DCP_FIRMWARE_V_26_6_DESKTOP) {
		ret = apple_rtkit_start_ep(dcp->rtk, IOMFB_ENDPOINT);
		if (ret)
			return ret;
	}

	ret = dcp_cb_shadow_alloc(dcp);
	if (ret)
		return ret;

	/*
	 * Firmware restarted in place after a resume from disk: the arena and
	 * its mapping are in the restored image, only the firmware's binding
	 * is gone.  Give it the same arena, cleared as a new one would be.
	 */
	if (IS_ENABLED(CONFIG_HIBERNATION) && dcp->shmem &&
	    READ_ONCE(dcp->hib_phase) == DCP_HIB_RESTARTING) {
		iomfb_hib_clean_shmem(dcp);
		memset(dcp->shmem, 0, DCP_SHMEM_SIZE);
		/* The firmware reads the arena only after set_shmem. */
		wmb();
		dcp_send_message(dcp, IOMFB_ENDPOINT,
				 dcpep_set_shmem(dcp->shmem_iova));
		return 0;
	}

	dcp->shmem = dma_alloc_coherent(dcp->dev, DCP_SHMEM_SIZE, &shmem_iova,
					GFP_KERNEL);
	if (!dcp->shmem)
		return -ENOMEM;
	dcp->shmem_iova = shmem_iova;

	dcp_send_message(dcp, IOMFB_ENDPOINT, dcpep_set_shmem(shmem_iova));

	return 0;
}

void iomfb_shutdown(struct apple_dcp *dcp)
{
	/* We're going down */
	dcp->active = false;
	dcp_mode_invalidate(&dcp->mode_state);

	switch (dcp->fw_compat) {
	case DCP_FIRMWARE_V_12_3:
		iomfb_shutdown_v12_3(dcp);
		break;
	case DCP_FIRMWARE_V_13_5:
		iomfb_shutdown_v13_3(dcp);
		break;
	case DCP_FIRMWARE_V_14_7_TEMPLATE:
		iomfb_shutdown_v14_7_0(dcp);
		break;
	case DCP_FIRMWARE_V_26_6_DESKTOP:
		iomfb_shutdown_v26_6_desktop(dcp);
		break;
	case DCP_FIRMWARE_H17P:
		iomfb_shutdown_h17p(dcp);
		break;
	case DCP_FIRMWARE_V_27_0:
		iomfb_shutdown_v27(dcp);
		break;
	default:
		WARN_ONCE(true, "Unexpected firmware version: %u\n", dcp->fw_compat);
		break;
	}
}

/*
 * The IOMFB parameters macOS sends to an external display after each mode set,
 * in 16.16 fixed point: parameter 3 at 1.0, and parameter 6 at 1.0 for an SDR
 * colour mode or 2.0 for a PQ (HDR) one.  Fills @out[0] and @out[1].
 */
void iomfb_external_hdr_hint_values(bool pq, struct iomfb_property out[2])
{
	out[0].id = 3;
	out[0].value = 1U << 16;			/* 1.0 */
	out[1].id = 6;
	out[1].value = pq ? (2U << 16) : (1U << 16);	/* 2.0 PQ, 1.0 SDR */
}

#if IS_ENABLED(CONFIG_DRM_APPLE_PARSER_KUNIT_TEST)
#include "iomfb-parser-test.c"
#endif

static u64 ext26_scanout_bytes(struct iomfb_scanout_h17p *scanout)
{
	u64 bytes = 0;
	unsigned int i;

	for (i = 0; i < SWAP_SURFACES; i++)
		if (scanout->fb[i] && scanout->fb[i]->obj[0])
			bytes = dcpext26_backing_add(bytes, scanout->fb[i]->obj[0]->size);
	return bytes;
}

/* A release/transport boundary is not a backing-retirement witness. */
int iomfb_ext26_retain_epoch(struct apple_dcp *dcp)
{
	struct iomfb_scanout_h17p *scanout;
	u64 bytes = 0;

	guard(mutex)(&dcp->iomfb.lock);
	if (!iomfb_channels_idle(dcp) || dcp->present_state_h17p.pending ||
	    dcp->iomfb.active || dcp->iomfb.next_scanout || dcp->chunks.data ||
	    dcp->ext26_control_pending)
		return -EBUSY;
	if (dcp->iomfb.scanout)
		bytes = dcpext26_backing_add(bytes, ext26_scanout_bytes(dcp->iomfb.scanout));
	list_for_each_entry(scanout, &dcp->iomfb.dropped, link)
		bytes = dcpext26_backing_add(bytes, ext26_scanout_bytes(scanout));
	/*
	 * Admission reserved this backing before exposure. Retaining it here
	 * allocates nothing: a quota refusal after power/link withdrawal would
	 * incorrectly latch external_error and strand the shared Type-C route.
	 */
	if (dcp->iomfb.scanout) {
		list_add_tail(&dcp->iomfb.scanout->link, &dcp->ext26_retained);
		dcp->iomfb.scanout = NULL;
	}
	list_splice_tail_init(&dcp->iomfb.dropped, &dcp->ext26_retained);
	dcp->ext26_retained_bytes = dcpext26_backing_add(dcp->ext26_retained_bytes, bytes);
	if (bytes)
		dcp->ext26_epochs++;
	dcp->ext26_blanked = false;
	dcp->ext26_normal = false;
	dcp->ext26_early_complete = false;
	dev_dbg(dcp->dev, "native26 retained epoch %u: %llu backing bytes; remote/DMA fence unproved\n",
		 dcp->ext26_epochs, dcp->ext26_retained_bytes);
	return 0;
}

/* A retained old attachment may still address this GEM object. */
bool iomfb_ext26_backing_fresh(struct apple_dcp *dcp, struct drm_framebuffer *fb)
{
	struct iomfb_scanout_h17p *scanout;
	unsigned int i;

	guard(mutex)(&dcp->iomfb.lock);
	list_for_each_entry(scanout, &dcp->ext26_retained, link)
		for (i = 0; i < SWAP_SURFACES; i++)
			if (scanout->fb[i] && scanout->fb[i]->obj[0] == fb->obj[0])
				return false;
	return true;
}

/*
 * Release one allocated firmware memory descriptor slot. Tear down any
 * standing PIODMA DART translation first so freed pages cannot be read by the
 * display engine; if unmapping fails, retain both the pages and allocation bit.
 */
bool iomfb_release_mem_desc_slot(struct apple_dcp *dcp, u32 id, bool warn_piodma)
{
	struct dcp_mem_descriptor *memdesc = &dcp->memdesc[id];
	size_t size = ALIGN(memdesc->size, SZ_16K);

	if (memdesc->piodma_mapped) {
		size_t unmapped;

		if (warn_piodma)
			dev_warn(dcp->dev,
				 "releasing buffer %u while still mapped for piodma; unmapping first\n",
				 id);
		if (!dcp->iommu_dom)
			return false;
		unmapped = iommu_unmap(dcp->iommu_dom, memdesc->dva, size);
		if (unmapped != size) {
			if (warn_piodma)
				dev_err(dcp->dev,
					"failed to unmap buffer %u before release: %zu of %zu\n",
					id, unmapped, size);
			return false;
		}
		memdesc->piodma_mapped = false;
	}
	clear_bit(id, dcp->memdesc_map);

	if (memdesc->buf) {
		sg_free_table(&memdesc->map);
		dma_free_coherent(dcp->dev, size, memdesc->buf, memdesc->dva);
		memdesc->buf = NULL;
		memset(&memdesc->map, 0, sizeof(memdesc->map));
	} else if (memdesc->size) {
		/* A register range mapped by map_physical */
		dma_unmap_resource(dcp->dev, memdesc->dva, memdesc->size,
				   DMA_BIDIRECTIONAL, 0);
		memdesc->reg = 0;
	}
	memdesc->dva = 0;
	memdesc->size = 0;
	return true;
}

/* Register defines used in bandwidth setup structure */
#define REG_DOORBELL_BIT(idx) (2 + (idx))

struct dcp_get_uint_prop_resp
dcpep_cb_get_uint_prop(struct apple_dcp *dcp, struct dcp_get_uint_prop_req *req)
{
	struct dcp_get_uint_prop_resp resp = {
		.value = 0,
	};

	/*
	 * "PMUS"/"Temperature": the battery temperature in 0.1 K.  Every
	 * firmware with a panel asks for it from TableCompensator::
	 * set_PMU_service(), mini-LED or not: the OLED firmware (27.x on the
	 * K116s) uses it as the panel's initial temperature guess and logs
	 * "failed to read PMU temperature property!" when the reply is
	 * false.  The H17P table already answers it unconditionally.
	 */
	if (memcmp(req->obj, "SUMP", sizeof(req->obj)) == 0 &&
	    strncmp(req->key, "Temperature", sizeof(req->key)) == 0) {
		resp.value = dcp_pmu_temperature(dcp->dev);
		resp.ret = true;
	}

	return resp;
}

u8 iomfbep_cb_sr_set_property_int(struct apple_dcp *dcp,
				  struct iomfb_sr_set_property_int_req *req)
{
	if (memcmp(req->obj, "FMOI", sizeof(req->obj)) == 0 &&
	    strncmp(req->key, "Brightness_Scale", sizeof(req->key)) == 0 &&
	    !req->value_null)
		dcp->brightness.scale = req->value;

	return 1;
}

u64 dcpep_cb_get_frequency(struct apple_dcp *dcp)
{
	return clk_get_rate(dcp->clk);
}

struct dcp_allocate_bandwidth_resp
dcpep_cb_allocate_bandwidth(struct apple_dcp *dcp,
			    struct dcp_allocate_bandwidth_req *req)
{
	return (struct dcp_allocate_bandwidth_resp){
		.unk1 = req->unk1,
		.unk2 = req->unk2,
		.ret = 1,
	};
}

struct dcp_rt_bandwidth dcpep_cb_rt_bandwidth(struct apple_dcp *dcp)
{
	struct dcp_rt_bandwidth rt_bw = {
		.reg_scratch = 0,
		.reg_doorbell = 0,
		.doorbell_bit = 0,
	};

	if (dcp->disp_bw_scratch_index) {
		u32 offset = dcp->disp_bw_scratch_offset;
		u32 index = dcp->disp_bw_scratch_index;

		rt_bw.reg_scratch = dcp->disp_registers[index]->start + offset;
	}

	if (dcp->disp_bw_doorbell_index) {
		u32 index = dcp->disp_bw_doorbell_index;

		rt_bw.reg_doorbell = dcp->disp_registers[index]->start;
		rt_bw.doorbell_bit = REG_DOORBELL_BIT(dcp->index);
		/*
		 * This is most certainly not padding. t8103-dcp crashes without
		 * setting this immediately during modeset on 12.3 and 13.5
		 * firmware.
		 */
		rt_bw.padding[3] = 0x4;
	}

	return rt_bw;
}

/* Callback to get the current time as milliseconds since the UNIX epoch */
u64 dcpep_cb_get_time(struct apple_dcp *dcp)
{
	return ktime_to_ms(ktime_get_real());
}
