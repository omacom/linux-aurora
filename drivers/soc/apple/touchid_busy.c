// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Touch ID sensor busy state.
 *
 * On MacBooks the Touch ID sensor is the cap of the power key, so a finger
 * pressed a little too hard during a match also presses the power key. macOS
 * ignores the key while Touch ID reads and for a moment after. The SEP driver
 * marks each sensor capture here (verify, identify, enrolment, a security key
 * touch), and the SMC input driver drops a power key press received during
 * one or within APPLE_TOUCHID_GRACE_MS of its end, so the desktop never sees
 * it and does not lock, suspend or power off.
 *
 * Built in, so that the SEP and SMC input drivers, either of which may be a
 * module, use it without depending on each other.
 */

#include <kunit/static_stub.h>
#include <linux/apple-touchid.h>
#include <linux/bug.h>
#include <linux/export.h>
#include <linux/ktime.h>
#include <linux/spinlock.h>

/**
 * struct touchid_busy - captures running now, and the last busy period
 * @captures: captures running; the current period lasts while it is nonzero
 * @since_ns: when @captures last went from 0 to 1 (the current period's start)
 * @last_begin_ns: start of the last period that ended
 * @last_end_ns: end of that period, or 0 if none has ended yet
 *
 * Times are CLOCK_MONOTONIC, the clock of the SMC's mailbox receive stamps.
 */
struct touchid_busy {
	int captures;
	u64 since_ns;
	u64 last_begin_ns;
	u64 last_end_ns;
};

static DEFINE_SPINLOCK(touchid_lock);
static struct touchid_busy touchid_state;

void apple_touchid_busy_begin(void)
{
	u64 now = ktime_get_ns();
	unsigned long flags;

	spin_lock_irqsave(&touchid_lock, flags);
	if (!touchid_state.captures++)
		touchid_state.since_ns = now;
	spin_unlock_irqrestore(&touchid_lock, flags);
}
EXPORT_SYMBOL_GPL(apple_touchid_busy_begin);

void apple_touchid_busy_end(void)
{
	u64 now = ktime_get_ns();
	unsigned long flags;

	spin_lock_irqsave(&touchid_lock, flags);
	if (!WARN_ON_ONCE(touchid_state.captures <= 0) && !--touchid_state.captures) {
		touchid_state.last_begin_ns = touchid_state.since_ns;
		touchid_state.last_end_ns = now;
	}
	spin_unlock_irqrestore(&touchid_lock, flags);
}
EXPORT_SYMBOL_GPL(apple_touchid_busy_end);

/*
 * A press belongs to Touch ID if it was received while a capture ran or
 * within the grace time after: in the current period, or in the last one
 * (received during it and handled after it ended). A press received before a
 * period started is never that period's, however late it is handled.
 */
static bool touchid_busy_at(const struct touchid_busy *st, u64 at_ns)
{
	u64 grace = (u64)APPLE_TOUCHID_GRACE_MS * NSEC_PER_MSEC;

	if (st->captures > 0 && at_ns >= st->since_ns)
		return true;
	return st->last_end_ns && at_ns >= st->last_begin_ns &&
	       at_ns < st->last_end_ns + grace;
}

/**
 * apple_touchid_busy - whether a power key press at @at_ns belongs to Touch ID
 * @at_ns: CLOCK_MONOTONIC time the press was received
 *
 * Return: true if a sensor capture was running at @at_ns or had ended less
 * than APPLE_TOUCHID_GRACE_MS before it.
 */
bool apple_touchid_busy(u64 at_ns)
{
	struct touchid_busy st;
	unsigned long flags;

	KUNIT_STATIC_STUB_REDIRECT(apple_touchid_busy, at_ns);

	spin_lock_irqsave(&touchid_lock, flags);
	st = touchid_state;
	spin_unlock_irqrestore(&touchid_lock, flags);
	return touchid_busy_at(&st, at_ns);
}
EXPORT_SYMBOL_GPL(apple_touchid_busy);

#if IS_ENABLED(CONFIG_APPLE_TOUCHID_BUSY_KUNIT_TEST)
#include "touchid_busy_test.c"
#endif
