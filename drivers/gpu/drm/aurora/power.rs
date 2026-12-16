// SPDX-License-Identifier: GPL-2.0-only

//! The Classic utilization governor, as stock drm/asahi's (`g16/power/policy.rs`, driven by
//! `g16/power.rs` `service_power`). The Classic firmware runs the GPU at the performance state
//! the host publishes in three GLOBALS selectors, busy or not, so the host requests one from the
//! GPU's busy share of each window: up to the top state under load, down to the floor when idle.

/// Highest selector any Classic table can have: S10 on the eleven-row J773g table (stock
/// policy.rs:11).
pub(crate) const PSTATE_MAX: u32 = 10;
/// Utilization window (the slow decay cadence) and the fast upward ramp window (policy.rs:15-21).
pub(crate) const WINDOW_NS: u64 = 20_000_000;
pub(crate) const RAMP_WINDOW_NS: u64 = 5_000_000;
/// Lowest governed state, S2 (policy.rs:32).
pub(crate) const FLOOR: u32 = 2;
/// Submissions closer than this count as one burst; four in a row count their gaps as busy
/// (policy.rs:208-210).
const BURST_GAP_NS: u64 = 2_000_000;
const BURST_STREAK_ON: u32 = 4;

/// The board's top state, from its table's row count (row 0 is off) (policy.rs:46).
pub(crate) fn top_of(rows: u32) -> u32 {
    rows.saturating_sub(1).clamp(FLOOR, PSTATE_MAX)
}

/// Percentage of `window` ns the GPU was busy for (policy.rs:77).
pub(crate) fn utilization(busy: u64, window: u64) -> u32 {
    if window == 0 {
        100
    } else {
        let busy = busy.min(window);
        let util = match busy.checked_mul(100) {
            Some(scaled) => scaled / window,
            None => busy / (window / 100),
        };
        util.min(100) as u32
    }
}

/// Utilization averaged over about four windows; a longer gap restarts it (policy.rs:92).
pub(crate) fn smooth(average: u32, util: u32, window: u64) -> u32 {
    if window >= 4 * WINDOW_NS {
        util
    } else {
        (3 * average.min(100) + util.min(100)) / 4
    }
}

/// The state to request from the `current` published one: up on the last window's utilization,
/// to the top state under heavy load, and down on the smoothed average, to the floor when idle
/// (policy.rs:103).
pub(crate) fn demand(current: u32, util: u32, average: u32, top: u32) -> u32 {
    let top = top.clamp(FLOOR, PSTATE_MAX);
    let next = if util >= 70 {
        top
    } else if util >= 40 {
        current.saturating_add(1)
    } else if average < 10 {
        FLOOR
    } else if average < 25 {
        current.saturating_sub(1)
    } else {
        current
    };
    next.clamp(FLOOR, top)
}

/// Fast upward-only step for a partial window: `demand`'s upward thresholds, never down
/// (policy.rs:123).
pub(crate) fn ramp_demand(current: u32, util: u32, top: u32) -> u32 {
    let top = top.clamp(FLOOR, PSTATE_MAX);
    let next = if util >= 70 {
        top
    } else if util >= 40 {
        current.saturating_add(1)
    } else {
        current
    };
    next.max(current).clamp(FLOOR, top)
}

/// Busy-time accounting over the governor's windows (policy.rs:411-537). The engine reports each
/// publication and drain; each service closes the window once it is due.
pub(crate) struct Governor {
    /// The requested state and the smoothed utilization.
    pub(crate) demand: u32,
    pub(crate) average: u32,
    /// The board's top state.
    pub(crate) top: u32,
    window_ns: u64,
    busy_since: Option<u64>,
    idle_since: Option<u64>,
    burst_streak: u32,
    busy_ns: u64,
}

impl Governor {
    pub(crate) const fn new(top: u32) -> Self {
        Self {
            demand: FLOOR,
            average: 0,
            top,
            window_ns: 0,
            busy_since: None,
            idle_since: None,
            burst_streak: 0,
            busy_ns: 0,
        }
    }

    /// Whether work is outstanding (between `busy` and `idle`).
    pub(crate) fn is_busy(&self) -> bool {
        self.busy_since.is_some()
    }

    /// The engine published work; it stays busy until [`Governor::idle`].
    pub(crate) fn busy(&mut self, now: u64) {
        if self.busy_since.is_none() {
            if let Some(idle_at) = self.idle_since.take() {
                let gap = now.saturating_sub(idle_at);
                if gap < BURST_GAP_NS {
                    self.burst_streak = self.burst_streak.saturating_add(1);
                    if self.burst_streak >= BURST_STREAK_ON {
                        self.busy_ns = self.busy_ns.saturating_add(gap);
                    }
                } else {
                    self.burst_streak = 0;
                }
            }
            self.busy_since = Some(now);
        }
    }

    /// The engine drained.
    pub(crate) fn idle(&mut self, now: u64) {
        if let Some(since) = self.busy_since.take() {
            self.busy_ns += now.saturating_sub(since);
            self.idle_since = Some(now);
        }
    }

    /// Whether an idle engine still has a state above the floor to give back.
    pub(crate) fn decaying(&self) -> bool {
        self.busy_since.is_none() && self.demand > FLOOR
    }

    /// Closes the window once it is due and returns the state to publish under the ceiling
    /// `limit`; `busy` is whether work is outstanding.
    pub(crate) fn govern(&mut self, now: u64, limit: u32, busy: bool) -> u32 {
        if !busy {
            self.idle(now);
            if self
                .idle_since
                .is_some_and(|at| now.saturating_sub(at) >= BURST_GAP_NS)
            {
                self.burst_streak = 0;
            }
        }
        let window = now.wrapping_sub(self.window_ns);
        if window >= WINDOW_NS {
            if let Some(since) = self.busy_since.as_mut() {
                self.busy_ns += now.saturating_sub(*since);
                *since = now;
            }
            let util = utilization(self.busy_ns, window);
            self.average = smooth(self.average, util, window);
            self.demand = demand(self.demand.min(limit), util, self.average, self.top);
            self.window_ns = now;
            self.busy_ns = 0;
        } else if busy && window >= RAMP_WINDOW_NS && self.demand < self.top.min(limit) {
            let active = self.busy_since.map_or(0, |since| now.saturating_sub(since));
            let util = utilization(self.busy_ns.saturating_add(active), window);
            let next = ramp_demand(self.demand.min(limit), util, self.top).min(limit);
            if next > self.demand {
                self.demand = next;
            }
        }
        self.demand.min(limit)
    }

    /// When the next [`Governor::govern`] can change anything, in ns from `now`: stock polls a
    /// busy engine every pass (100 us) and its housekeeping every 5 ms, and an idle one once a
    /// window while it decays (g16/poll.rs:134-150). Here: busy below `limit`, each 1 ms from the
    /// ramp window on; busy at `limit`, at the window's close; decaying, a window on; else never.
    /// While busy at its top state (`limit`), the end of the current window: until then
    /// `govern` and `busy` change nothing and `next_check` asks for the window's close, so a
    /// publication before it can skip the service. `None` in any other state.
    pub(crate) fn steady_until(&self, limit: u32) -> Option<u64> {
        (self.is_busy() && self.demand >= self.top.min(limit))
            .then(|| self.window_ns.wrapping_add(WINDOW_NS))
    }

    pub(crate) fn next_check(&self, now: u64, limit: u32) -> Option<u64> {
        let into = now.wrapping_sub(self.window_ns);
        if self.is_busy() {
            if self.demand < self.top.min(limit) {
                return Some(RAMP_WINDOW_NS.saturating_sub(into).max(1_000_000));
            }
            return Some(WINDOW_NS.saturating_sub(into).max(1_000_000));
        }
        self.decaying().then_some(WINDOW_NS)
    }
}

/// CLPC GPU busy-share measurement window (200 ms).
pub(crate) const CLPC_BUSY_WINDOW_NS: u64 = 200_000_000;
/// Maximum window span before discarding a stale gap and clearing any cached share.
pub(crate) const CLPC_BUSY_WINDOW_MAX_NS: u64 = 2_000_000_000;
/// Idle gap after drain long enough to forget the prior busy share so a new burst
/// after genuine idle starts at the top column, while paced streams preserve their window.
pub(crate) const CLPC_BUSY_IDLE_RESET_NS: u64 = 100_000_000;
/// Continuous busy run duration (or partial-window high-duty span) that lifts CLPC
/// immediately to 1000 permille while below the top column.
pub(crate) const CLPC_BUSY_LONG_NS: u64 = 50_000_000;
/// Measured busy share required over at least `CLPC_BUSY_LONG_NS` for an early lift.
const CLPC_BUSY_LIFT_PERMILLE: u32 = 800;

/// Action to apply to the CLPC GPU busy-share input strictly outside `classic_power.lock()`.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(crate) enum ClpcBusyAction {
    /// Publish a measured or lifted busy share (0..=1000 permille).
    Set(u32),
    /// Clear any cached busy share so active work starts at the top column.
    Clear,
}

/// Permille of `window` ns the GPU spent busy (0..=1000).
pub(crate) fn permille_of(busy: u64, window: u64) -> u32 {
    if window == 0 {
        1000
    } else {
        let busy = busy.min(window);
        let share = match busy.checked_mul(1000) {
            Some(scaled) => scaled / window,
            None => busy / (window / 1000),
        };
        share.min(1000) as u32
    }
}

/// Combine governor and CLPC busy-share delayed-work deadlines.
#[inline]
pub(crate) const fn classic_next_check(
    gov_next: Option<u64>, clpc_next: Option<u64>,
) -> Option<u64> {
    match (gov_next, clpc_next) {
        (Some(a), Some(b)) => Some(if a < b { a } else { b }),
        (Some(a), None) => Some(a),
        (None, Some(b)) => Some(b),
        (None, None) => None,
    }
}

/// Per-window Classic GPU busy-share tracker (0..=1000 permille) driving CLPC's
/// GPU memory/fabric ladder on publication, periodic service, drain, and fail-stop.
pub(crate) struct ClpcBusyShare {
    window_start: Option<u64>,
    busy_since: Option<u64>,
    continuous_since: Option<u64>,
    idle_since: Option<u64>,
    busy_ns: u64,
    below_top: bool,
}

impl ClpcBusyShare {
    pub(crate) const fn new() -> Self {
        Self {
            window_start: None,
            busy_since: None,
            continuous_since: None,
            idle_since: None,
            busy_ns: 0,
            below_top: false,
        }
    }

    pub(crate) fn clear_active(&mut self) {
        self.window_start = None;
        self.busy_since = None;
        self.continuous_since = None;
        self.idle_since = None;
        self.busy_ns = 0;
        self.below_top = false;
    }

    fn is_long_run(&self, now: u64) -> bool {
        self.continuous_since
            .is_some_and(|start| now.saturating_sub(start) >= CLPC_BUSY_LONG_NS)
    }

    fn resume_if_stale(&mut self, now: u64) -> bool {
        if self.busy_since.is_some() {
            return false;
        }
        let Some(since) = self.idle_since else {
            return false;
        };
        if now.saturating_sub(since) >= CLPC_BUSY_IDLE_RESET_NS {
            self.clear_active();
            true
        } else {
            false
        }
    }

    fn busy(&mut self, now: u64) -> Option<u32> {
        if self.busy_since.is_none() {
            self.idle_since = None;
            if self.window_start.is_none() {
                self.window_start = Some(now);
                self.busy_ns = 0;
            }
            self.busy_since = Some(now);
            self.continuous_since = Some(now);
        }
        if self.below_top && self.is_long_run(now) {
            self.below_top = false;
            Some(1000)
        } else {
            None
        }
    }

    fn idle(&mut self, now: u64) {
        if let Some(since) = self.busy_since.take() {
            self.busy_ns = self.busy_ns.saturating_add(now.saturating_sub(since));
            self.continuous_since = None;
            self.idle_since = Some(now);
        }
    }

    fn sample(&mut self, now: u64, active: bool) -> Option<ClpcBusyAction> {
        if !active {
            self.idle(now);
        } else if self.busy_since.is_none() {
            let _ = self.busy(now);
        }
        let long_run = self.is_long_run(now);
        let start = self.window_start?;
        let elapsed = now.saturating_sub(start);
        if elapsed < CLPC_BUSY_WINDOW_NS {
            if self.below_top && active {
                let in_flight = self.busy_since.map_or(0, |s| now.saturating_sub(s));
                let actual_busy = self.busy_ns.saturating_add(in_flight);
                let high_duty = elapsed >= CLPC_BUSY_LONG_NS
                    && permille_of(actual_busy, elapsed) >= CLPC_BUSY_LIFT_PERMILLE;
                if long_run || high_duty {
                    self.below_top = false;
                    return Some(ClpcBusyAction::Set(1000));
                }
            }
            return None;
        }
        if let Some(since) = self.busy_since.as_mut() {
            self.busy_ns = self.busy_ns.saturating_add(now.saturating_sub(*since));
            *since = now;
        }
        let busy = self.busy_ns;
        self.busy_ns = 0;
        self.window_start = Some(now);
        if elapsed > CLPC_BUSY_WINDOW_MAX_NS && !long_run {
            self.below_top = false;
            return Some(ClpcBusyAction::Clear);
        }
        let permille = if long_run { 1000 } else { permille_of(busy, elapsed) };
        self.below_top = permille < 1000;
        Some(ClpcBusyAction::Set(permille))
    }

    /// Record a Classic work publication at `now`.
    pub(crate) fn on_publish(&mut self, now: u64) -> Option<ClpcBusyAction> {
        let cleared = self.resume_if_stale(now);
        let lifted = self.busy(now).map(ClpcBusyAction::Set);
        let sampled = self.sample(now, true);
        sampled.or(lifted).or(cleared.then_some(ClpcBusyAction::Clear))
    }

    /// Record Classic drain at `now`.
    pub(crate) fn on_drain(&mut self, now: u64) -> Option<ClpcBusyAction> {
        self.idle(now);
        self.sample(now, false)
    }

    /// Periodic Classic power-service tick at `now`.
    pub(crate) fn on_service(&mut self, now: u64, active: bool) -> Option<ClpcBusyAction> {
        if !active
            && self
                .idle_since
                .is_some_and(|since| now.saturating_sub(since) >= CLPC_BUSY_IDLE_RESET_NS)
        {
            self.clear_active();
            return Some(ClpcBusyAction::Clear);
        }
        self.sample(now, active)
    }

    /// Deadline in ns from `now` for the next window close, early lift, or idle clear.
    pub(crate) fn next_check(&self, now: u64) -> Option<u64> {
        if self.busy_since.is_some() {
            let start = self.window_start?;
            let win_rem = CLPC_BUSY_WINDOW_NS
                .saturating_sub(now.saturating_sub(start))
                .max(1_000_000);
            if self.below_top {
                let ref_start = self.continuous_since.unwrap_or(start).min(start);
                let lift_rem = CLPC_BUSY_LONG_NS
                    .saturating_sub(now.saturating_sub(ref_start))
                    .max(1_000_000);
                return Some(win_rem.min(lift_rem));
            }
            return Some(win_rem);
        }
        let idle_at = self.idle_since?;
        let idle_rem = CLPC_BUSY_IDLE_RESET_NS
            .saturating_sub(now.saturating_sub(idle_at))
            .max(1_000_000);
        if let Some(start) = self.window_start {
            let win_rem = CLPC_BUSY_WINDOW_NS
                .saturating_sub(now.saturating_sub(start))
                .max(1_000_000);
            Some(idle_rem.min(win_rem))
        } else {
            Some(idle_rem)
        }
    }

    /// Timestamp until which hot-path publication can skip taking `classic_power.lock()`.
    pub(crate) fn steady_until(&self) -> Option<u64> {
        if self.busy_since.is_some() && !self.below_top {
            self.window_start.map(|s| s.wrapping_add(CLPC_BUSY_WINDOW_NS))
        } else {
            None
        }
    }
}
