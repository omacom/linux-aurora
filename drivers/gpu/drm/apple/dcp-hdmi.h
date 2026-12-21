/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
#ifndef __APPLE_DCP_HDMI_H__
#define __APPLE_DCP_HDMI_H__

#include <linux/jiffies.h>
#include <linux/time64.h>
#include <linux/types.h>

struct apple_connector;
struct apple_dcp;

/*
 * HDMI hotplug often blinks: a monitor waking up or switching inputs drops
 * HPD for a second or so.  A Thunderbolt tunnel never moves once it has a
 * pipeline, so without dual-stream docks one may not take the hybrid until
 * HDMI has been quiet for this long, or a tunnel waiting for a pipeline
 * would take it in the blink and keep the returning HDMI display dark.
 */
#define DCP_HDMI_HOLD_MS	10000

/* Longest HPD low time still taken as a service request (DP: at most 1 ms). */
#define DCP_HDMI_IRQ_HPD_MAX_NS		(2 * NSEC_PER_MSEC)

enum dcp_hdmi_pulse_action {
	/* Pass edge to the threaded HPD presence handler (IRQ_WAKE_THREAD). */
	DCP_HDMI_PULSE_PASS,
	/* Falling edge: arm 2 ms timer and return IRQ_HANDLED. */
	DCP_HDMI_PULSE_ARM_TIMER,
	/* Timer already counted this short pulse: return IRQ_HANDLED. */
	DCP_HDMI_PULSE_CLAIMED,
	/* Valid short IRQ_HPD pulse: cancel timer, forward sink IRQ, IRQ_HANDLED. */
	DCP_HDMI_PULSE_SHORT,
};

/*
 * Classify an HPD GPIO edge observed while the HDMI link is up.
 * Caller serializes @falling_ns, @late_rising, and @claimed_ns.
 */
static inline enum dcp_hdmi_pulse_action
dcp_hdmi_classify_edge(u64 *falling_ns, bool *late_rising, u64 *claimed_ns,
		       u64 now_ns, int level)
{
	u64 dt;

	if (level < 0)
		return DCP_HDMI_PULSE_PASS;

	if (!level) {
		*late_rising = false;
		*claimed_ns = 0;
		if (!*falling_ns)
			*falling_ns = now_ns ?: 1;
		return DCP_HDMI_PULSE_ARM_TIMER;
	}

	if (!*falling_ns) {
		if (*claimed_ns) {
			u64 since = now_ns >= *claimed_ns ?
				    now_ns - *claimed_ns : 0;

			*claimed_ns = 0;
			if (since <= DCP_HDMI_IRQ_HPD_MAX_NS)
				return DCP_HDMI_PULSE_CLAIMED;
		}
		if (*late_rising) {
			*late_rising = false;
			return DCP_HDMI_PULSE_PASS;
		}
		/* Pulse started and ended before GPIO was sampled in hardirq. */
		return DCP_HDMI_PULSE_SHORT;
	}

	dt = now_ns >= *falling_ns ? now_ns - *falling_ns : 0;
	*falling_ns = 0;
	*late_rising = false;
	*claimed_ns = 0;

	if (dt <= DCP_HDMI_IRQ_HPD_MAX_NS)
		return DCP_HDMI_PULSE_SHORT;

	return DCP_HDMI_PULSE_PASS;
}

/*
 * The converter's power-up blink.  When dcp_poweron() lights the HDMI
 * display, the DP-to-HDMI converter powers up and drops HPD for a second or
 * two.  The DCP firmware loses the link with it and, about ten seconds after
 * HPD fell, reports the display unplugged and plugged again within a second.
 * A compositor that sees that unplug can take the display down for good.
 * While HPD is high again after such a blink, an unplug from the firmware
 * is held instead: it is reported once HPD is still low after the debounce
 * interval, or once the firmware has not plugged the display again within
 * DCP_HDMI_HOLD_MS.  Any other unplug is reported at once, as before.
 *
 * A hold belongs to the attachment it was taken on: the HDMI display's
 * connector on the DCP's attachment generation.  Once the DCP drives
 * anything else (the HDMI display yielded, a Type-C display took the
 * pipeline, any new attachment), the hold is dropped: neither its report
 * nor a later replug may act on the new sink.  The yield already reported
 * the HDMI display gone.
 *
 * The caller serializes these with the HDMI port's lock; times are jiffies.
 */
struct dcp_hdmi_attachment {
	struct apple_connector *sink;	/* the HDMI connector driven, NULL: none */
	u64 generation;		/* the DCP's attachment generation */
};

struct dcp_hdmi_blink {
	unsigned long poweron;	/* when dcp_poweron() last lit the display, 0: never */
	unsigned long until;	/* a firmware unplug is held before this, 0: none */
	unsigned long held;	/* when a firmware unplug was held, 0: none is */
	struct dcp_hdmi_attachment attachment;	/* what the held unplug is for */
	bool low;		/* HPD fell within DCP_HDMI_HOLD_MS of the power-on */
};

enum dcp_hdmi_blink_action {
	DCP_HDMI_BLINK_NONE,	/* no unplug is held */
	DCP_HDMI_BLINK_WAIT,	/* HPD is high: check again after the debounce */
	DCP_HDMI_BLINK_REPORT,	/* report the held unplug now */
};

static inline unsigned long dcp_hdmi_blink_stamp(unsigned long now)
{
	return now ?: 1;
}

/*
 * dcp_poweron() lit the HDMI display, @now. A window an earlier blink opened
 * stays open: the firmware's unplug for that blink may still come.
 */
static inline void dcp_hdmi_blink_poweron(struct dcp_hdmi_blink *b,
					  unsigned long now)
{
	b->poweron = dcp_hdmi_blink_stamp(now);
	b->low = false;
}

/*
 * HPD fell (@high false), or rose and held for the debounce interval
 * (@high true), @now.  A fall shortly after a power-on starts a blink; the
 * debounced rise that ends it opens the window in which a firmware unplug
 * is held.  A fall at any other time closes that window.
 */
static inline void dcp_hdmi_blink_hpd(struct dcp_hdmi_blink *b, bool high,
				      unsigned long now)
{
	unsigned long window = msecs_to_jiffies(DCP_HDMI_HOLD_MS);

	if (!high) {
		b->low = b->poweron && time_before(now, b->poweron + window);
		b->until = 0;
		return;
	}
	if (b->low)
		b->until = dcp_hdmi_blink_stamp(now + window);
	b->low = false;
}

/* Drop a hold and the window: the DCP left the attachment. True: one was held. */
static inline bool dcp_hdmi_blink_drop(struct dcp_hdmi_blink *b)
{
	bool held = b->held;

	b->held = 0;
	b->until = 0;
	b->low = false;
	b->attachment = (struct dcp_hdmi_attachment){};
	return held;
}

/*
 * A hold taken on another attachment than @cur, the one the DCP drives now,
 * is dropped. True: no hold is left, or the one left belongs to @cur.
 */
static inline bool dcp_hdmi_blink_current(struct dcp_hdmi_blink *b,
					  const struct dcp_hdmi_attachment *cur)
{
	if (!b->held)
		return true;
	if (cur->sink && b->attachment.sink == cur->sink &&
	    b->attachment.generation == cur->generation)
		return true;
	dcp_hdmi_blink_drop(b);
	return false;
}

/*
 * The firmware reports the display of @cur unplugged, @now. True: hold the
 * unplug (it is already held, or HPD blinked after a power-on and is high
 * again). False: report it, as before.
 */
static inline bool dcp_hdmi_blink_unplug(struct dcp_hdmi_blink *b,
					 unsigned long now,
					 const struct dcp_hdmi_attachment *cur)
{
	if (!cur->sink || !dcp_hdmi_blink_current(b, cur))
		return false;
	if (b->held)
		return true;
	if (!b->until || !time_before(now, b->until))
		return false;
	b->until = 0;
	b->held = dcp_hdmi_blink_stamp(now);
	b->attachment = *cur;
	return true;
}

/*
 * The firmware plugs a display again, on @cur. True: that ends a held
 * unplug of the same attachment.
 */
static inline bool dcp_hdmi_blink_replug(struct dcp_hdmi_blink *b,
					 const struct dcp_hdmi_attachment *cur)
{
	if (!dcp_hdmi_blink_current(b, cur) || !b->held)
		return false;
	b->held = 0;
	b->attachment = (struct dcp_hdmi_attachment){};
	return true;
}

/*
 * A held unplug, the debounce interval after it was held or last checked,
 * with HPD read as @level (negative: the read failed), @now, while the DCP
 * drives @cur.
 */
static inline enum dcp_hdmi_blink_action
dcp_hdmi_blink_check(struct dcp_hdmi_blink *b, int level, unsigned long now,
		     const struct dcp_hdmi_attachment *cur)
{
	if (!dcp_hdmi_blink_current(b, cur) || !b->held)
		return DCP_HDMI_BLINK_NONE;
	if (level > 0 &&
	    time_before(now, b->held + msecs_to_jiffies(DCP_HDMI_HOLD_MS)))
		return DCP_HDMI_BLINK_WAIT;
	b->held = 0;
	b->attachment = (struct dcp_hdmi_attachment){};
	return DCP_HDMI_BLINK_REPORT;
}

/* Nothing is held or pending across a stop of the port's work. */
static inline void dcp_hdmi_blink_reset(struct dcp_hdmi_blink *b)
{
	*b = (struct dcp_hdmi_blink){};
}

/*
 * Service requests of the DP-to-HDMI converter behind a built-in HDMI port,
 * and its power-up blink. Every call is a no-op for any other DCP.
 */
int dcp_hdmi_init(struct apple_dcp *dcp);
void dcp_hdmi_enable(struct apple_dcp *dcp);
void dcp_hdmi_disable(struct apple_dcp *dcp);
bool dcp_hdmi_hpd_edge(struct apple_dcp *dcp);
void dcp_hdmi_link_configured(struct apple_dcp *dcp, u32 link_rate);
void dcp_hdmi_powered_on(struct apple_dcp *dcp);
void dcp_hdmi_hpd_observed(struct apple_dcp *dcp, bool high, bool debounced);
bool dcp_hdmi_hold_unplug(struct apple_dcp *dcp);
bool dcp_hdmi_replugged(struct apple_dcp *dcp);
void dcp_hdmi_drop_hold(struct apple_dcp *dcp, const char *why);
/* dcp.c: the unplug held for a powered-off HDMI output is over. */
void dcp_hdmi_off_hold_end(struct apple_dcp *dcp);

/*
 * Fixed HDMI HPD dropped for >2 ms and held high again while dptxport[0] stayed
 * connected and DCP kept its mode valid (for example, a sink input switch on an
 * HDMI 2.1 FRL display). Because dcp_dptx_connect_raw() returns early when
 * dptxport[0].connected is already set, DCP never retrains the DP-to-HDMI
 * converter unless the driver invalidates the stale mode and queues a retrain.
 */
static inline bool dcp_hdmi_hpd_retrain_needed(bool was_connected,
					       bool hpd_dropped,
					       bool mode_valid,
					       bool mode_changing,
					       bool fixed_connected,
					       bool typec_borrowed)
{
	return was_connected && hpd_dropped && mode_valid && !mode_changing &&
	       fixed_connected && !typec_borrowed;
}

#endif /* __APPLE_DCP_HDMI_H__ */
