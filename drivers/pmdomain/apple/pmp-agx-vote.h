/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/*
 * When the T6001 AGX request (PS-REQ bit 9 of the PMP report) is set and cleared.
 *
 * The GPU driver counts operations in flight (begin/end). The request is set when the first operation starts and cleared
 * idle_ms after the last one ends, so a decode stream (a burst every ~10 ms) holds one vote and an idle GPU drops it. All state
 * changes are in these functions; the caller serializes them with one spinlock and does the register write between
 * agx_vote_decide() and agx_vote_applied(). Times are milliseconds from any wrapping clock.
 */
#ifndef PMP_AGX_VOTE_H
#define PMP_AGX_VOTE_H

#ifdef __KERNEL__
#include <linux/bits.h>
#include <linux/types.h>
/* jiffies_to_msecs() returns u32: the clock wraps every 49.7 days, and every compare below is done in 32 bits. */
typedef u32 agx_ms_t;
typedef s32 agx_sms_t;
#else
#include <stdbool.h>
#include <stdint.h>
#ifndef BIT
#define BIT(nr) (1U << (nr))
#endif
typedef uint32_t agx_ms_t;
typedef int32_t agx_sms_t;
#endif

/* How long the request is held after the last operation ends. w7X measured idle gaps of up to 111.5 ms inside one 9B generation, so 100 ms
 * was not enough; 250 ms is about 2.2 times the largest gap seen. The parameter pmp_report.agx_vote_idle_ms overrides it at run time. */
#define AGX_VOTE_IDLE_MS_DEFAULT 250

/* Cap effective idle hold well below half the 32-bit wrapping millisecond range. */
#define AGX_VOTE_IDLE_MS_MAX (3600U * 1000U)

/* After a set that was not acknowledged (or a PMP that is not running), wait this long before trying again. */
#define AGX_VOTE_RETRY_MS 1000

/*
 * Return encoding for agx_vote_{begin,end,next,resume}():
 *   AGX_VOTE_DELAY_NONE: no reconcile work needed
 *   AGX_VOTE_DELAY_NOW:  run reconcile immediately (0 ms delay)
 *   >= 1:                wait this many ms before reconciling
 */
#define AGX_VOTE_DELAY_NONE (~(agx_ms_t)0)
#define AGX_VOTE_DELAY_NOW 0

/* Independent stop reasons; voting resumes only when all bits are clear. */
#define AGX_VOTE_STOP_GPU	BIT(0)
#define AGX_VOTE_STOP_REPORT	BIT(1)
#define AGX_VOTE_STOP_PM	BIT(2)

struct agx_vote {
	bool enabled;		/* the module parameter */
	bool voted;		/* bit 9 is set and was acknowledged */
	unsigned int stop_mask;	/* active AGX_VOTE_STOP_* reasons */
	bool timer_armed;	/* a reconcile work item is pending for timer_at */
	bool timer_immediate;	/* pending work item was armed for immediate execution */
	unsigned int users;	/* GPU operations in flight */
	agx_ms_t idle_ms;	/* keep the vote this long after the last operation ends */
	agx_ms_t idle_at;	/* when users last fell to 0 */
	agx_ms_t timer_at;	/* earliest pending reconcile deadline while timer_armed is true */
	unsigned int failures;	/* consecutive failed sets; the backoff applies only while this is nonzero */
	agx_ms_t retry_at;	/* with failures: no new set before this */
};

enum agx_vote_action {
	AGX_VOTE_NONE,
	AGX_VOTE_SET,
	AGX_VOTE_CLEAR,
};

static inline bool agx_vote_stopped(const struct agx_vote *v)
{
	return v->stop_mask != 0;
}

/*
 * Effective idle hold in ms: at least 1 ms so zero idle_ms still waits one
 * tick consistently across end(), decide(), and next(), and capped well below
 * half the 32-bit wrapping millisecond range.
 */
static inline agx_ms_t agx_vote_idle_hold(agx_ms_t idle_ms)
{
	if (!idle_ms)
		return 1;
	return idle_ms > AGX_VOTE_IDLE_MS_MAX ? AGX_VOTE_IDLE_MS_MAX : idle_ms;
}

static inline bool agx_vote_reached(agx_ms_t now, agx_ms_t t)
{
	return (agx_sms_t)(now - t) >= 0;
}

/*
 * Record the earliest pending reconcile deadline at now + delay_ms under the
 * caller's vote spinlock. Returns true when the caller must arm or pull
 * earlier the delayed work with delay_ms; never pushes an earlier deadline out
 * and never arms while stopped.
 *
 * Immediate (AGX_VOTE_DELAY_NOW) kicks always promote an outstanding delayed
 * arm once, even if timer-wheel rounding left that delayed timer overdue
 * (now >= timer_at), while coalescing when immediate work is already armed.
 */
static inline bool agx_vote_arm(struct agx_vote *v, agx_ms_t now, agx_ms_t delay_ms)
{
	bool immediate = delay_ms == AGX_VOTE_DELAY_NOW;
	agx_ms_t at;

	if (delay_ms == AGX_VOTE_DELAY_NONE || agx_vote_stopped(v))
		return false;
	at = now + delay_ms;
	if (v->timer_armed) {
		if (v->timer_immediate)
			return false;
		if (!immediate && (agx_sms_t)(at - v->timer_at) >= 0)
			return false;
	}
	v->timer_armed = true;
	v->timer_immediate = immediate;
	v->timer_at = at;
	return true;
}

static inline void agx_vote_disarm(struct agx_vote *v)
{
	v->timer_armed = false;
	v->timer_immediate = false;
}

/* A retry deadline more than one backoff window in the future cannot be real: an idle gap beyond half the
 * 32-bit millisecond range makes the wrapped arithmetic read an expired deadline as future. Treat it as expired. */
static inline bool agx_vote_retry_reached(const struct agx_vote *v, agx_ms_t now)
{
	return agx_vote_reached(now, v->retry_at)
	       || (agx_ms_t)(v->retry_at - now) > AGX_VOTE_RETRY_MS;
}

/*
 * An operation starts. @now is the start time in ms on a wrapping 32-bit clock
 * read under the caller's lock. Returns AGX_VOTE_DELAY_NONE when nothing is
 * pending, AGX_VOTE_DELAY_NOW when reconcile must run immediately, or the
 * remaining ms until retry_at during failed-set backoff.
 */
static inline agx_ms_t agx_vote_begin(struct agx_vote *v, agx_ms_t now)
{
	v->users++;
	if (!v->enabled || agx_vote_stopped(v))
		return AGX_VOTE_DELAY_NONE;
	if (v->voted)
		return AGX_VOTE_DELAY_NONE;
	return (!v->failures || agx_vote_retry_reached(v, now)) ?
		AGX_VOTE_DELAY_NOW : v->retry_at - now;
}

/*
 * An operation ends. Returns AGX_VOTE_DELAY_NONE when no timer is needed,
 * otherwise the idle hold delay in ms.
 */
static inline agx_ms_t agx_vote_end(struct agx_vote *v, agx_ms_t now)
{
	if (!v->users)		/* unbalanced end: ignored */
		return AGX_VOTE_DELAY_NONE;
	if (--v->users)
		return AGX_VOTE_DELAY_NONE;
	v->idle_at = now;
	if (!v->enabled || !v->voted)
		return AGX_VOTE_DELAY_NONE;
	return agx_vote_idle_hold(v->idle_ms);
}

/* What the reconcile step must do now. */
static inline enum agx_vote_action agx_vote_decide(const struct agx_vote *v, agx_ms_t now)
{
	if (!v->enabled || agx_vote_stopped(v))
		return v->voted ? AGX_VOTE_CLEAR : AGX_VOTE_NONE;
	if (v->users)
		return !v->voted && (!v->failures || agx_vote_retry_reached(v, now)) ? AGX_VOTE_SET : AGX_VOTE_NONE;
	if (v->voted && agx_vote_reached(now, v->idle_at + agx_vote_idle_hold(v->idle_ms)))
		return AGX_VOTE_CLEAR;
	return AGX_VOTE_NONE;
}

/*
 * Delay in ms until the reconcile step must run again, AGX_VOTE_DELAY_NONE
 * when no timer is needed, or AGX_VOTE_DELAY_NOW when work is due immediately
 * (an operation began during a clear write, an end landed inside a SET write
 * with an already-reached idle deadline, or the parameter was disabled while
 * voted).
 */
static inline agx_ms_t agx_vote_next(const struct agx_vote *v, agx_ms_t now)
{
	agx_ms_t at;

	if (agx_vote_stopped(v))
		return AGX_VOTE_DELAY_NONE;
	if (!v->enabled)
		return v->voted ? AGX_VOTE_DELAY_NOW : AGX_VOTE_DELAY_NONE;
	if (v->users && !v->voted && !v->failures)
		return AGX_VOTE_DELAY_NOW;
	if (v->users && !v->voted && v->failures)
		at = agx_vote_retry_reached(v, now) ? now : v->retry_at;
	else if (!v->users && v->voted)
		at = v->idle_at + agx_vote_idle_hold(v->idle_ms);
	else if (!v->users && !v->voted && v->failures)
		/* The write outlasted the operation: arm the retry from the failure state
		 * itself. The caller clears failures when this reconcile finds nobody waiting
		 * (decide returns NONE), so it fires once. */
		at = agx_vote_retry_reached(v, now) ? now : v->retry_at;
	else
		return AGX_VOTE_DELAY_NONE;
	/*
	 * An already-reached deadline returns AGX_VOTE_DELAY_NOW: work is due
	 * immediately. The SET-write race leaves this exact state (voted, no
	 * user, deadline passed), and NONE here would strand the vote set.
	 */
	return agx_vote_reached(now, at) ? AGX_VOTE_DELAY_NOW : at - now;
}

/* Record the outcome of the register write for `action` (ret 0: acknowledged). */
static inline void agx_vote_applied(struct agx_vote *v, enum agx_vote_action action, int ret, agx_ms_t now)
{
	if (action == AGX_VOTE_SET) {
		if (ret) {
			v->failures++;
			v->retry_at = now + AGX_VOTE_RETRY_MS;
		} else {
			v->voted = true;
			v->failures = 0;
		}
	} else if (action == AGX_VOTE_CLEAR) {
		v->voted = false;	/* the write was made; the caller logs an unacknowledged clear */
	}
}

/*
 * The GPU driver unbinds, the report goes away, or the system sleeps: drop the vote now and refuse new ones. True when bit 9 is set and the caller must
 * write the clear. An operation that begins afterwards (an ioctl already past the unplug check) counts as a user but does not vote.
 */
static inline bool agx_vote_release(struct agx_vote *v, unsigned int reason)
{
	bool was_voted = v->voted;

	v->voted = false;
	v->stop_mask |= reason;
	return was_voted;
}

/* Refuse new votes for @reason without touching a set vote (before draining work). */
static inline void agx_vote_refuse(struct agx_vote *v, unsigned int reason)
{
	v->stop_mask |= reason;
}

/*
 * Clear @reason; voting resumes once all stop reasons are cleared. Returns the
 * delay until the next reconcile, evaluating both in-flight users and any
 * outstanding backoff.
 */
static inline agx_ms_t agx_vote_resume(struct agx_vote *v, unsigned int reason,
				       agx_ms_t now)
{
	v->stop_mask &= ~reason;
	return agx_vote_next(v, now);
}

#endif /* PMP_AGX_VOTE_H */
