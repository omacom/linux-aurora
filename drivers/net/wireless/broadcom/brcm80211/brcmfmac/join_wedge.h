/* SPDX-License-Identifier: ISC */
/*
 * Detect a firmware whose join engine has wedged.
 *
 * On BCM4387 (and BCM4378, see omacom/linux-aurora#353) the firmware can get
 * into a state, typically after the AP deauthenticates it following a
 * firmware-driven roam, where it joins nothing until it is reloaded. Two
 * shapes have been seen:
 *
 *  - every escan is refused with BCME_BUSY although no interface is joining,
 *    connected or running an AP, so userspace never sees a scan result again
 *    and never tries to join (hours, across interface down/up cycles). iwd
 *    takes -EBUSY to mean someone else's scan is running and waits for its
 *    end, which never comes, so it asks only once: the driver takes such a
 *    request and reports it aborted instead (BRCMF_WEDGE_BUSY_ABORT_MS),
 *    which keeps userspace retrying and the refusals coming;
 *  - every join fails within a few tens of milliseconds, too fast for any
 *    frame to have been exchanged with the AP, while scans keep working.
 *
 * Neither clears on retry, on an rfkill or interface cycle, or on a
 * supplicant restart; reloading the firmware does. This tracker only decides
 * when the firmware is wedged; the caller resets the chip.
 *
 * Only joins on the primary interface are timed, so joins on other
 * interfaces cannot lend each other their start times. A reload takes every
 * interface down, so no join decides one while another interface is in use.
 *
 * Callers serialise access. Times are jiffies, passed in so that the logic
 * can be tested without a clock.
 */
#ifndef BRCMF_JOIN_WEDGE_H
#define BRCMF_JOIN_WEDGE_H

#include <linux/jiffies.h>
#include <linux/types.h>

/* Escan refusals while idle: at least this many, over at least this long. */
#define BRCMF_WEDGE_SCAN_BUSY_MIN	3
#define BRCMF_WEDGE_SCAN_BUSY_MS	30000
/*
 * A scan refused as busy while idle is reported aborted after this long. It is
 * a deadline, not a wait for a race: the driver took a request the firmware
 * will never complete, and cfg80211 needs it ended, though not from inside the
 * scan op. Any value in this order leaves userspace's own backoff in charge of
 * the retry rate; the reload decision above does not depend on it.
 */
#define BRCMF_WEDGE_BUSY_ABORT_MS	2000
/* A join that fails sooner than this never reached the air. */
#define BRCMF_WEDGE_JOIN_FAST_MS	100
/* Fast join failures in a row: at least this many, over at least this long. */
#define BRCMF_WEDGE_JOIN_FAIL_MIN	5
#define BRCMF_WEDGE_JOIN_FAIL_MS	10000

enum brcmf_wedge_kind {
	BRCMF_WEDGE_NONE,
	BRCMF_WEDGE_SCAN_BUSY,
	BRCMF_WEDGE_JOIN_FAST_FAIL,
};

struct brcmf_join_wedge {
	unsigned long busy_since;
	u32 busy_count;
	unsigned long fail_since;
	u32 fail_count;
	unsigned long join_start;
	bool join_pending;
};

static inline void brcmf_wedge_init(struct brcmf_join_wedge *w)
{
	*w = (struct brcmf_join_wedge){};
}

/* The firmware accepted a scan: it is not refusing scans. */
static inline void brcmf_wedge_scan_started(struct brcmf_join_wedge *w)
{
	w->busy_count = 0;
}

/*
 * The firmware refused an escan with BCME_BUSY. @idle is true when no
 * interface is joining, connected, disconnecting or running an AP, so
 * nothing on the host side explains the firmware being busy.
 */
static inline enum brcmf_wedge_kind
brcmf_wedge_scan_busy(struct brcmf_join_wedge *w, unsigned long now, bool idle)
{
	if (!idle) {
		w->busy_count = 0;
		return BRCMF_WEDGE_NONE;
	}
	if (!w->busy_count)
		w->busy_since = now;
	w->busy_count++;
	if (w->busy_count >= BRCMF_WEDGE_SCAN_BUSY_MIN &&
	    time_after_eq(now, w->busy_since +
			  msecs_to_jiffies(BRCMF_WEDGE_SCAN_BUSY_MS)))
		return BRCMF_WEDGE_SCAN_BUSY;
	return BRCMF_WEDGE_NONE;
}

/* A join was handed to the firmware. */
static inline void brcmf_wedge_join_started(struct brcmf_join_wedge *w,
					    unsigned long now)
{
	w->join_start = now;
	w->join_pending = true;
}

/* The firmware did not take the join after all. */
static inline void brcmf_wedge_join_aborted(struct brcmf_join_wedge *w)
{
	w->join_pending = false;
}

/*
 * The firmware reported the outcome of a join. A success clears every
 * streak. A failure that took BRCMF_WEDGE_JOIN_FAST_MS or longer went over
 * the air and says nothing about the firmware, so it ends the streak too.
 * @peer_busy is true when another interface is connected, joining, leaving
 * or running an AP: a reload would take it down for a failure it does not
 * share, so the streak ends there as well.
 */
static inline enum brcmf_wedge_kind
brcmf_wedge_join_done(struct brcmf_join_wedge *w, unsigned long now,
		      bool success, bool peer_busy)
{
	bool fast;

	if (success) {
		brcmf_wedge_init(w);
		return BRCMF_WEDGE_NONE;
	}
	if (peer_busy) {
		w->join_pending = false;
		w->fail_count = 0;
		return BRCMF_WEDGE_NONE;
	}
	fast = w->join_pending &&
	       time_before(now, w->join_start +
			   msecs_to_jiffies(BRCMF_WEDGE_JOIN_FAST_MS));
	w->join_pending = false;
	if (!fast) {
		w->fail_count = 0;
		return BRCMF_WEDGE_NONE;
	}
	if (!w->fail_count)
		w->fail_since = now;
	w->fail_count++;
	if (w->fail_count >= BRCMF_WEDGE_JOIN_FAIL_MIN &&
	    time_after_eq(now, w->fail_since +
			  msecs_to_jiffies(BRCMF_WEDGE_JOIN_FAIL_MS)))
		return BRCMF_WEDGE_JOIN_FAST_FAIL;
	return BRCMF_WEDGE_NONE;
}

static inline const char *brcmf_wedge_reason(enum brcmf_wedge_kind kind)
{
	switch (kind) {
	case BRCMF_WEDGE_SCAN_BUSY:
		return "every scan refused as busy while idle";
	case BRCMF_WEDGE_JOIN_FAST_FAIL:
		return "every join fails before reaching the air";
	default:
		return "unknown cause";
	}
}

#endif /* BRCMF_JOIN_WEDGE_H */
