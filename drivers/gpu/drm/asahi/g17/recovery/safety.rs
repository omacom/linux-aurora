// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! Fail closed on repeated watchdog/restart traffic, even across client loss.

use core::sync::atomic::{AtomicU64, Ordering};

const WINDOW_NS: u64 = 30_000_000_000;
const LIMIT: u8 = 8;
/// Default restarts forgiven per window: one per group a default-depth render pair holds.
/// Devices with deeper queues pass their active depth via [`Storm::with_forgive_limit`].
/// Leftover work of a failed VM ends on its own, but an unknown firmware loop must still reach
/// the limit.
const DEFAULT_FORGIVE_LIMIT: u8 = crate::hw::t8140::queues::RENDER_DEPTH;

/// Commands retired successfully. A watchdog storm means the GPU stopped making progress;
/// timeouts of overloaded clients while other work keeps retiring are not one.
static RETIRED: AtomicU64 = AtomicU64::new(0);
/// [`crate::g17::now_ns`] of the latest successful retirement, zero before the first.
static LAST_RETIRED_NS: AtomicU64 = AtomicU64::new(0);

/// The newest publication ordinal among the commands that retired without error, and
/// [`crate::g17::now_ns`] of the retirement that raised it (zero before the first).
static NEWEST_RETIRED: AtomicU64 = AtomicU64::new(0);
static NEWEST_RETIRED_NS: AtomicU64 = AtomicU64::new(0);

/// Called for every command that retires without error, with its publication ordinal.
pub(crate) fn note_retired(published: u64) {
    let now = crate::g17::now_ns();
    RETIRED.fetch_add(1, Ordering::Relaxed);
    LAST_RETIRED_NS.store(now, Ordering::Relaxed);
    if NEWEST_RETIRED.fetch_max(published, Ordering::Relaxed) < published {
        NEWEST_RETIRED_NS.store(now, Ordering::Relaxed);
    }
}

/// The newest retired publication ordinal and the nanoseconds since a retirement last raised
/// it, or `None` before the first. Work published later than a waiting command keeps raising
/// it while that command is overtaken ([`crate::g17::timeout::overtaken`]).
pub(crate) fn newest_retired(now: u64) -> (u64, Option<u64>) {
    let newest = NEWEST_RETIRED.load(Ordering::Relaxed);
    match NEWEST_RETIRED_NS.load(Ordering::Relaxed) {
        0 => (newest, None),
        at => (newest, Some(now.saturating_sub(at))),
    }
}

pub(super) fn retired() -> u64 {
    RETIRED.load(Ordering::Relaxed)
}

/// Nanoseconds since any command last retired successfully, or `None` before the first.
pub(crate) fn since_retired(now: u64) -> Option<u64> {
    match LAST_RETIRED_NS.load(Ordering::Relaxed) {
        0 => None,
        last => Some(now.saturating_sub(last)),
    }
}

pub(super) struct Storm {
    start: Option<u64>,
    count: u8,
    forgiven: u8,
    forgive_limit: u8,
    stopped: bool,
    progress: u64,
}
impl Storm {
    pub(super) const fn new() -> Self {
        Self::with_forgive_limit(DEFAULT_FORGIVE_LIMIT)
    }
    pub(super) const fn with_forgive_limit(forgive_limit: u8) -> Self {
        Self {
            start: None,
            count: 0,
            forgiven: 0,
            forgive_limit,
            stopped: false,
            progress: 0,
        }
    }
    /// Like [`Self::note`], but work retired since the previous event starts a new window.
    pub(super) fn note_unless_progress(&mut self, now: u64, progress: u64) -> bool {
        if !self.stopped && progress != self.progress {
            self.progress = progress;
            self.start = None;
        }
        self.note(now)
    }
    pub(super) fn note(&mut self, now: u64) -> bool {
        if self.stopped { return true; }
        if self.start.is_none_or(|start| now.saturating_sub(start) >= WINDOW_NS) {
            self.start = Some(now);
            self.count = 0;
            self.forgiven = 0;
        }
        self.count += 1;
        self.stopped = self.count >= LIMIT;
        self.stopped
    }
    /// Takes back the latest event, at most `forgive_limit` times per window. A stop stays.
    pub(super) fn forgive(&mut self) -> bool {
        if self.stopped || self.count == 0 || self.forgiven >= self.forgive_limit {
            return false;
        }
        self.count -= 1;
        self.forgiven += 1;
        true
    }
}

#[kernel::macros::kunit_tests(asahi_g17_timeout_recovery_safety)]
mod tests {
    use super::*;
    use crate::g17::{preparation::Gate, recovery::State};
    use kernel::prelude::*;

    #[test]
    fn consecutive_timeouts_during_recovery_are_bounded_and_lock_ordered() {
        let gate = Gate::new().unwrap();
        let lease = gate.try_enter().unwrap();
        let state = KBox::pin_init(kernel::new_mutex!(State::new()), GFP_KERNEL).unwrap();
        gate.close();
        for n in 0..64 {
            let stopped = {
                let mut state = state.lock();
                state.request(0, -1).unwrap();
                assert!(state.pending());
                let stopped = state.timeout_limit(n * 2_000_000_000);
                if stopped { gate.fail(); } // production state -> gate order
                stopped
            };
            assert_eq!(stopped, n >= u64::from(LIMIT - 1));
        }
        // Recovery/stop must release state before joining the retained builder.
        assert!(matches!(gate.wait_drained_until(crate::g17::now_ns() + 2_000_000),
            Err(error) if error == ETIMEDOUT));
        assert!(!gate.reopen()); // failure never gives back an owned reservation
        drop(lease);
        gate.wait_drained_until(crate::g17::now_ns() + 100_000_000).unwrap();
        assert!(!gate.reopen());
    }
    #[test]
    fn successful_handshakes_do_not_reset_a_restart_storm() {
        let mut state = State::new();
        for n in 0..64 {
            assert_eq!(state.restart_limit(n), n >= u64::from(LIMIT - 1));
        }
        assert!(state.restart_limit(u64::MAX));
    }
    #[test]
    fn restarts_with_work_retired_between_them_do_not_accumulate() {
        let mut storm = Storm::new();
        for n in 0..64 { assert!(!storm.note_unless_progress(0, n)); }
        for _ in 1..LIMIT { assert!(!storm.note_unless_progress(0, 64)); }
        assert!(storm.note_unless_progress(0, 64));
        assert!(storm.note_unless_progress(0, 65));
    }
    #[test]
    fn separated_faults_do_not_accumulate_and_latched_loss_cannot_wrap() {
        let mut storm = Storm::new();
        for n in 0..64 { assert!(!storm.note(n * WINDOW_NS)); }
        for _ in 1..LIMIT { storm.note(64 * WINDOW_NS); }
        assert!(storm.note(64 * WINDOW_NS));
        for _ in 0..1024 { assert!(storm.note(u64::MAX)); }
    }
    #[test]
    fn forgiven_restarts_are_bounded_per_window() {
        for limit in [
            crate::hw::t8140::queues::RENDER_DEPTH,
            crate::hw::t8140::queues::RENDER_DEPTH_MAX,
        ] {
            let mut storm = Storm::with_forgive_limit(limit);
            for _ in 0..limit {
                assert!(!storm.note(0));
                assert!(storm.forgive());
            }
            // The (limit + 1)-th restart is un-forgiven and counts toward LIMIT.
            assert!(!storm.note(0));
            assert!(!storm.forgive());
            for _ in 2..LIMIT {
                assert!(!storm.note(0));
            }
            // Reaching LIMIT latches the stop permanently, even past WINDOW_NS.
            assert!(storm.note(0));
            assert!(!storm.forgive());
            assert!(storm.note(WINDOW_NS));
            assert!(!storm.forgive());

            // Before latching, a new window resets the forgiveness budget.
            let mut storm = Storm::with_forgive_limit(limit);
            for _ in 0..limit {
                assert!(!storm.note(0));
                assert!(storm.forgive());
            }
            assert!(!storm.note(WINDOW_NS));
            assert!(storm.forgive());
        }
    }
    #[test]
    fn replay_dependency_checks_never_wait_for_event_service() {
        use crate::g17::dependency::replay_status;
        assert_eq!(replay_status(0), Err(EBUSY));
        assert_eq!(replay_status(1), Ok(()));
        assert_eq!(replay_status(EIO.to_errno()), Err(ECANCELED));
        assert_eq!(replay_status(ETIMEDOUT.to_errno()), Err(ECANCELED));
        assert_eq!(replay_status(ENODATA.to_errno()), Err(ECANCELED));
    }
}
