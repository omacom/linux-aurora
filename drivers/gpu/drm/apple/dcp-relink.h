/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
#ifndef __APPLE_DCP_RELINK_H__
#define __APPLE_DCP_RELINK_H__

#include <linux/jiffies.h>
#include <linux/types.h>

/*
 * Relinking a Type-C sink: replaying an unplug and a replug of a sink that
 * DCP dropped right after its link came up, although it still asserts HPD,
 * see dcp_typec_relink(). These decisions take the state under the DCP's
 * relink lock.
 */

/* relinks per attachment or DPMS wake */
#define DCP_RELINK_RETRIES	3
#define DCP_RELINK_UNPLUG_MS	1000
/*
 * DCP drops such a sink about 2 s after HPD was asserted for it. A sink it
 * drops later, with HPD still high (a TV behind a DP-to-HDMI adapter that
 * goes to standby, or a DP KVM switched away), is handled as unplugged, as
 * before, but tracked as dropped so bounded background probes and later
 * forced DRM detect probes can re-establish the link once the sink returns
 * without a cable replug.
 */
#define DCP_RELINK_LINKUP_MS		10000
#define DCP_RELINK_DROP_PROBES		3
#define DCP_RELINK_DROP_DELAY_MS	2000
#define DCP_RELINK_PROBE_COOLDOWN_MS	2000

struct dcp_relink_state {
	u64 generation;		/* the Type-C attachment described */
	unsigned long linked;	/* when HPD was last asserted for it, 0: unknown */
	unsigned long probe_at;	/* when a dropped-sink probe was last queued */
	u32 tries;
	u32 drop_probes;	/* bounded auto-probes attempted since drop */
	bool active;		/* a relink is queued or runs */
	bool dropped;		/* DCP dropped this sink with HPD still high */
	bool probing;		/* a dropped-sink recovery probe is queued/running */
	bool probe_auto;	/* running probe belongs to the bounded auto sequence */
	bool enabled;		/* relinks may be queued */
};

static inline unsigned long dcp_relink_stamp(unsigned long now)
{
	return now ?: 1;
}

/*
 * Another attachment starts afresh. A running relink or probe stays marked:
 * its own unplug/replug or recovery bumps the generation.
 */
static inline void dcp_relink_sync(struct dcp_relink_state *s, u64 generation)
{
	if (s->generation == generation)
		return;
	s->generation = generation;
	s->linked = 0;
	s->probe_at = 0;
	s->tries = 0;
	s->drop_probes = 0;
	s->dropped = false;
}

/* A display was attached as @generation. */
static inline void dcp_relink_attach(struct dcp_relink_state *s, u64 generation)
{
	dcp_relink_sync(s, generation);
}

/*
 * HPD is asserted for attachment @generation, @now: its link comes up. Not
 * for a reconnect that made a new generation without an attachment.
 */
static inline void dcp_relink_link_up(struct dcp_relink_state *s,
				      u64 generation, unsigned long now)
{
	if (s->generation == generation)
		s->linked = dcp_relink_stamp(now);
}

/*
 * Revoke dropped-sink recovery when cancelling typec_dropped_wq (park,
 * unplug, new attach, or sink reconnected). Always clears @dropped so a
 * worker that is already running will not re-arm on exit; clears @probing
 * only when the caller actually cancelled pending work before the worker
 * started, preserving ownership for a running worker.
 */
static inline void dcp_relink_probe_cancel(struct dcp_relink_state *s,
					   bool pending_cancelled)
{
	s->dropped = false;
	s->drop_probes = 0;
	if (pending_cancelled) {
		s->probing = false;
		s->probe_auto = false;
	}
}

/*
 * DCP reported the sink connected again: clear any dropped-sink tracking so
 * pending probes stop and future late drops start afresh.
 */
static inline void dcp_relink_connected(struct dcp_relink_state *s,
					bool pending_cancelled)
{
	dcp_relink_probe_cancel(s, pending_cancelled);
}

/*
 * DCP dropped a sink that still asserts HPD, @now. True: queue a relink.
 * False: handle the drop as an unplug, as before. One relink runs at a time.
 * A declined drop while enabled and idle marks @dropped so recovery probes
 * can re-establish the link if the sink comes back while HPD stays high.
 */
static inline bool dcp_relink_unplug(struct dcp_relink_state *s, u64 generation,
				     unsigned long now)
{
	if (s->active || s->probing || !s->enabled)
		return false;
	dcp_relink_sync(s, generation);
	if (!s->linked ||
	    !time_before(now, s->linked + msecs_to_jiffies(DCP_RELINK_LINKUP_MS)) ||
	    s->tries >= DCP_RELINK_RETRIES) {
		s->dropped = true;
		s->drop_probes = 0;
		return false;
	}
	s->dropped = false;
	s->drop_probes = 0;
	s->tries++;
	s->active = true;
	return true;
}

/*
 * Schedule one of the bounded automatic recovery probes after DCP dropped
 * a sink with HPD still high. Returns true and fills @delay_ms with an
 * exponential backoff (2 s, 4 s, 8 s) while budget remains.
 */
static inline bool dcp_relink_drop_schedule(struct dcp_relink_state *s,
					    u64 generation, unsigned long now,
					    unsigned int *delay_ms)
{
	if (!s->enabled || !s->dropped || s->active || s->probing ||
	    s->generation != generation ||
	    s->drop_probes >= DCP_RELINK_DROP_PROBES)
		return false;
	*delay_ms = DCP_RELINK_DROP_DELAY_MS << s->drop_probes;
	s->drop_probes++;
	s->probing = true;
	s->probe_auto = true;
	s->probe_at = dcp_relink_stamp(now);
	return true;
}

/*
 * Forced DRM detect probe for a sink that DCP dropped while HPD stayed high.
 * Rate-limited so repeated connector polls do not hammer DCP.
 */
static inline bool dcp_relink_probe(struct dcp_relink_state *s, u64 generation,
				    unsigned long now)
{
	if (!s->enabled || !s->dropped || s->active || s->probing ||
	    s->generation != generation)
		return false;
	if (s->probe_at &&
	    time_before(now, s->probe_at +
			msecs_to_jiffies(DCP_RELINK_PROBE_COOLDOWN_MS)))
		return false;
	s->probing = true;
	s->probe_auto = false;
	s->probe_at = dcp_relink_stamp(now);
	return true;
}

/*
 * Track the generation advance made by a recovery probe without clearing
 * @dropped: if the sink is still absent, a later forced detect still recovers.
 */
static inline void dcp_relink_probe_reattach(struct dcp_relink_state *s,
					     u64 generation)
{
	if (s->dropped || s->probing)
		s->generation = generation;
}

/*
 * Finish a recovery probe. If the sink is still dropped and this was an
 * automatic probe with remaining budget, arm the next backoff probe.
 */
static inline bool dcp_relink_probe_end(struct dcp_relink_state *s,
					unsigned long now,
					unsigned int *next_delay_ms)
{
	bool auto_retry = s->probe_auto;

	s->probing = false;
	s->probe_auto = false;
	if (!auto_retry || !s->enabled || !s->dropped || s->active ||
	    s->drop_probes >= DCP_RELINK_DROP_PROBES)
		return false;
	*next_delay_ms = DCP_RELINK_DROP_DELAY_MS << s->drop_probes;
	s->drop_probes++;
	s->probing = true;
	s->probe_auto = true;
	s->probe_at = dcp_relink_stamp(now);
	return true;
}

/*
 * The relink attached the sink again, as @generation, @now. It keeps the
 * retries of the attachment it replays.
 */
static inline void dcp_relink_reattach(struct dcp_relink_state *s,
				       u64 generation, unsigned long now)
{
	s->generation = generation;
	s->linked = dcp_relink_stamp(now);
	s->dropped = false;
	s->drop_probes = 0;
}

static inline void dcp_relink_end(struct dcp_relink_state *s)
{
	s->active = false;
}

/* A DPMS wake of @generation, @now, trains the link anew as a replug does. */
static inline void dcp_relink_wake(struct dcp_relink_state *s, u64 generation,
				   unsigned long now)
{
	dcp_relink_sync(s, generation);
	s->tries = 0;
	s->dropped = false;
	s->drop_probes = 0;
	s->linked = dcp_relink_stamp(now);
}

/* Relinks may (not) be queued; nothing runs once they may not. */
static inline void dcp_relink_enable(struct dcp_relink_state *s, bool enable)
{
	s->enabled = enable;
	if (!enable) {
		s->active = false;
		s->probing = false;
		s->probe_auto = false;
		s->dropped = false;
		s->drop_probes = 0;
	}
}

#endif /* __APPLE_DCP_RELINK_H__ */
