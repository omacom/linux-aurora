// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! Capacity hint for the blocking syncobj waits of a client that feeds the GPU back to back.
//!
//! A client that submits and then waits for each submission sleeps between its submissions. To
//! schedutil that sleep looks like a light load, so the CPU the client wakes on runs at a low
//! clock while the GPU waits for the next submission. `drm_syncobj_set_wait_hint()` lets the
//! client's blocking waits carry a utilisation floor for a few milliseconds after a submission.
//!
//! The hint is given the way the G16 and G17 backends give it: only after [`STREAK_ON`]
//! submissions that each followed the previous one within [`GAP_NS`], and for [`LINGER_NS`]
//! after the last of them. Each client (DRM file) keeps its own arming state, so paced clients,
//! such as a compositor at 60 or 120 Hz, never arm it, alone or interleaved with each other.
//!
//! The floor is half of the capacity scale, capped at the capacity of the smallest CPU. A floor
//! that fits on every core raises the clock of the core the waiter wakes on and never moves the
//! waiter to another cluster.

use core::sync::atomic::{AtomicU32, AtomicU64, Ordering};
#[cfg(not(test))]
use kernel::time::{ClockSource, Monotonic};

/// Half of the CPU capacity scale (0..1024), as for the G17 feed.
const UTIL_MIN: u32 = 512;
/// How long each hint stays valid after a submission.
const HINT_MS: u32 = 8;
/// Longest gap between two submissions that still counts as back to back.
const GAP_NS: u64 = 4_000_000;
/// Back-to-back submissions that arm the hint.
const STREAK_ON: u32 = 8;
/// How long the hint stays armed after the last back-to-back submission.
const LINGER_NS: u64 = 8_000_000;

#[cfg(not(test))]
extern "C" {
    fn asahi_min_cpu_capacity() -> u32;
}

/// The arming state of one client's syncobj wait hint.
pub(crate) struct WaitHint {
    /// Monotonic time (ns) of the last successful submission.
    last_ns: AtomicU64,
    /// Consecutive submissions that each followed the previous one within [`GAP_NS`].
    streak: AtomicU32,
    /// Monotonic deadline (ns) until which the hint is given (0: never armed).
    until_ns: AtomicU64,
}

impl WaitHint {
    pub(crate) const fn new() -> Self {
        Self {
            last_ns: AtomicU64::new(0),
            streak: AtomicU32::new(0),
            until_ns: AtomicU64::new(0),
        }
    }

    /// Records a successful submission at `now_ns` and returns the hint
    /// (`util_min`, validity in ms) to give the submitting client, if armed.
    fn note_submit(&self, now_ns: u64, smallest_capacity: u32) -> Option<(u32, u32)> {
        let prev = self.last_ns.swap(now_ns, Ordering::Relaxed);
        // Two threads of one client may swap in their times out of order: count that as back to
        // back rather than as a gap.
        if prev != 0 && now_ns.saturating_sub(prev) <= GAP_NS {
            let streak = self
                .streak
                .fetch_add(1, Ordering::Relaxed)
                .saturating_add(1);
            if streak >= STREAK_ON {
                self.until_ns
                    .store(now_ns.saturating_add(LINGER_NS), Ordering::Relaxed);
            }
        } else {
            self.streak.store(1, Ordering::Relaxed);
        }
        let until = self.until_ns.load(Ordering::Relaxed);
        if until == 0 || now_ns > until {
            return None;
        }
        let util_min = UTIL_MIN.min(smallest_capacity);
        (util_min > 0).then_some((util_min, HINT_MS))
    }

    /// Records a successful submission and returns the hint for the submitting client, if armed.
    /// Call once per successful submission.
    #[cfg(not(test))]
    pub(crate) fn after_submit(&self) -> Option<(u32, u32)> {
        if !cfg!(CONFIG_UCLAMP_TASK) {
            return None;
        }
        let now = <Monotonic as ClockSource>::ktime_get() as u64;
        // SAFETY: The helper only reads the per-CPU capacity table.
        let smallest = unsafe { asahi_min_cpu_capacity() };
        self.note_submit(now, smallest)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const MS: u64 = 1_000_000;
    /// T6000: Icestorm cores report 456, Firestorm 1024.
    const M1_SMALLEST: u32 = 456;

    /// Submits every `period_ns` from `start`, `n` times; returns the last hint.
    fn run(h: &WaitHint, start: u64, period_ns: u64, n: u32, cap: u32) -> Option<(u32, u32)> {
        let mut last = None;
        for i in 0..n {
            last = h.note_submit(start + u64::from(i) * period_ns, cap);
        }
        last
    }

    #[test]
    fn arms_on_the_eighth_back_to_back_submission() {
        let h = WaitHint::new();
        assert_eq!(run(&h, 1, MS, STREAK_ON - 1, M1_SMALLEST), None);
        assert_eq!(
            h.note_submit(1 + u64::from(STREAK_ON - 1) * MS, M1_SMALLEST),
            Some((M1_SMALLEST, HINT_MS))
        );
    }

    #[test]
    fn capped_at_the_smallest_cpu() {
        let h = WaitHint::new();
        assert_eq!(run(&h, 1, MS, 10, M1_SMALLEST), Some((456, HINT_MS)));
        let h = WaitHint::new();
        assert_eq!(run(&h, 1, MS, 10, 1024), Some((UTIL_MIN, HINT_MS)));
        let h = WaitHint::new();
        assert_eq!(run(&h, 1, MS, 10, 0), None);
    }

    #[test]
    fn paced_clients_never_arm_it() {
        // 60 Hz and 120 Hz compositors.
        for period in [16_667_000, 8_333_000] {
            let h = WaitHint::new();
            assert_eq!(run(&h, 1, period, 1000, M1_SMALLEST), None);
        }
    }

    #[test]
    fn lingers_then_expires() {
        let h = WaitHint::new();
        let last = 1 + 9 * MS;
        assert!(run(&h, 1, MS, 10, M1_SMALLEST).is_some());
        // One isolated submission inside the linger still gets the hint, and resets the streak.
        assert!(h.note_submit(last + LINGER_NS - MS, M1_SMALLEST).is_some());
        // After the linger it does not, until a new streak forms.
        let later = last + LINGER_NS + 20 * MS;
        assert_eq!(h.note_submit(later, M1_SMALLEST), None);
        assert_eq!(
            run(&h, later + GAP_NS + 1, MS, STREAK_ON - 1, M1_SMALLEST),
            None
        );
        assert!(run(&h, later + GAP_NS + 1 + 7 * MS, MS, 2, M1_SMALLEST).is_some());
    }

    #[test]
    fn interleaved_paced_clients_never_arm_it() {
        // Three clients at about 120 Hz, staggered by 2.8 ms: together they submit every 2.8 ms,
        // but each keeps its own state and none is back to back.
        let clients = [WaitHint::new(), WaitHint::new(), WaitHint::new()];
        let period = 8_400_000;
        for i in 0..1000u64 {
            for (n, c) in clients.iter().enumerate() {
                let t = 1 + i * period + n as u64 * 2_800_000;
                assert_eq!(c.note_submit(t, M1_SMALLEST), None);
            }
        }
    }

    #[test]
    fn out_of_order_times_count_as_back_to_back() {
        let h = WaitHint::new();
        assert_eq!(run(&h, 10 * MS, MS, STREAK_ON - 1, M1_SMALLEST), None);
        // A concurrent submission that read the clock before the last one swaps in after it.
        let last = 10 * MS + u64::from(STREAK_ON - 2) * MS;
        assert!(h.note_submit(last - 500_000, M1_SMALLEST).is_some());
    }

    #[test]
    fn a_long_gap_restarts_the_streak() {
        let h = WaitHint::new();
        assert_eq!(run(&h, 1, MS, STREAK_ON - 1, M1_SMALLEST), None);
        let t = 1 + u64::from(STREAK_ON - 2) * MS + GAP_NS + 1;
        assert_eq!(h.note_submit(t, M1_SMALLEST), None);
        assert_eq!(run(&h, t + MS, MS, STREAK_ON - 2, M1_SMALLEST), None);
        assert!(h
            .note_submit(t + u64::from(STREAK_ON - 1) * MS, M1_SMALLEST)
            .is_some());
    }
}
