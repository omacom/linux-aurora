// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! State transitions for the M3 commit-time deep-sleep stop.
//!
//! Like G16 and G17, once the M3 GPU firmware has idled it does not answer a warm RTKit handshake
//! without iBoot's firmware wake path. To avoid losing GPU submission on an aborted suspend,
//! `.prepare()` only drains active work, closes publication, and registers the commit-time stop
//! with `apple-sleep`. A suspend aborted before commit unwinds through `.complete()` with the
//! firmware still running and reopens submission immediately on the same boot.
//!
//! Only a real firmware wake (`real_wake`) restarts a stopped firmware. If a sleep ever unwinds
//! without a firmware wake after the commit stop ran, `.complete()` re-raises `PS_GFX` and keeps
//! submission held until the next real deep sleep lowers `PS_GFX` and restarts the firmware on
//! wake.
//!
//! The module has no kernel dependencies so the same code runs in the host tests
//! (`tools/asahi/m3-sleep-steps-tests.py`).

/// What `.prepare()` must do for the current hold state and target sleep mode.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum PrepareAction {
    /// Firmware is running: drain active work, close publication, and (when `deep`) arm the
    /// commit-time stop.
    DrainAndArm,
    /// Firmware is already stopped and held from a prior post-commit abort, and this is a
    /// firmware-driven deep sleep: lower `PS_GFX` so the sleep gate sees the domain off.
    LowerHeldDomain,
    /// Firmware is already stopped and held, and this is suspend-to-idle: keep submission held
    /// without touching `PS_GFX`.
    KeepHeld,
}

/// Whether a firmware-driven (deep) sleep can work at all: only the T8122 on the extended
/// firmware profile has the commit-time stop. Both are fixed at probe, so `.prepare()` refuses
/// a deep sleep on the same answer that the GPU gives the sleep driver before the freeze.
pub(crate) fn deep_sleep_supported(t8122: bool, extended: bool) -> bool {
    t8122 && extended
}

/// Decides `.prepare()` work from whether the firmware is already held stopped and whether the
/// target sleep is firmware-driven (`deep`).
pub(crate) fn prepare_action(held: bool, deep: bool) -> PrepareAction {
    if !held {
        PrepareAction::DrainAndArm
    } else if deep {
        PrepareAction::LowerHeldDomain
    } else {
        PrepareAction::KeepHeld
    }
}

/// What `.complete()` must do once the suspend path unwinds or resumes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum CompleteAction {
    /// Firmware was never stopped (suspend-to-idle, or deep sleep refused before commit):
    /// reopen submission immediately on the same boot.
    Reopen,
    /// Firmware is stopped and no real firmware wake occurred (`!real_wake`): keep submission
    /// held until the next real deep sleep, raising `PS_GFX` first if it was lowered.
    Hold { raise_ps: bool },
    /// Real firmware wake (`real_wake`) after a firmware-driven deep sleep: raise `PS_GFX`,
    /// warm-restart the firmware, and reopen submission.
    Restart,
}

/// Decides `.complete()` recovery from:
/// - `commit_armed`: `.prepare()` armed the commit-time stop on this cycle
/// - `held`: firmware was already held stopped from a prior post-commit abort
/// - `stopped`: `asahi_g17_commit_finish()` reported that the commit stop ran
/// - `domain_lowered`: `.prepare()` lowered `PS_GFX` directly for a held deep sleep
/// - `real_wake`: `pm_resume_via_firmware()` reported a real firmware wake
pub(crate) fn complete_action(
    commit_armed: bool,
    held: bool,
    stopped: bool,
    domain_lowered: bool,
    real_wake: bool,
) -> CompleteAction {
    if !commit_armed && !held {
        return CompleteAction::Reopen;
    }
    if real_wake {
        return CompleteAction::Restart;
    }
    if held || stopped {
        return CompleteAction::Hold {
            raise_ps: stopped || domain_lowered,
        };
    }
    CompleteAction::Reopen
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Hardware-accurate M3 GPU model: the firmware only stops at commit, and once stopped it
    /// can only warm-restart after a real firmware wake (`real_wake`).
    struct Gpu {
        firmware_running: bool,
        ps_on: bool,
        submission_open: bool,
        held: bool,
        commit_armed: bool,
        domain_lowered: bool,
        calls: Vec<&'static str>,
    }

    impl Gpu {
        fn running() -> Self {
            Self {
                firmware_running: true,
                ps_on: true,
                submission_open: true,
                held: false,
                commit_armed: false,
                domain_lowered: false,
                calls: Vec::new(),
            }
        }

        fn prepare(&mut self, deep: bool) {
            match prepare_action(self.held, deep) {
                PrepareAction::DrainAndArm => {
                    self.calls.push("drain");
                    self.submission_open = false;
                    if deep {
                        self.calls.push("arm_commit");
                        self.commit_armed = true;
                    }
                }
                PrepareAction::LowerHeldDomain => {
                    self.calls.push("lower_ps");
                    self.ps_on = false;
                    self.domain_lowered = true;
                }
                PrepareAction::KeepHeld => {
                    self.calls.push("keep_held");
                }
            }
        }

        fn commit_stop(&mut self) -> bool {
            assert!(self.commit_armed);
            self.calls.push("commit_stop");
            self.firmware_running = false;
            self.ps_on = false;
            true
        }

        fn complete(&mut self, stopped: bool, real_wake: bool) {
            let armed = core::mem::replace(&mut self.commit_armed, false);
            let lowered = core::mem::replace(&mut self.domain_lowered, false);
            match complete_action(armed, self.held, stopped, lowered, real_wake) {
                CompleteAction::Reopen => {
                    assert!(self.firmware_running, "cannot reopen with stopped firmware");
                    assert!(self.ps_on, "cannot reopen with PS_GFX lowered");
                    self.calls.push("reopen");
                    self.held = false;
                    self.submission_open = true;
                }
                CompleteAction::Hold { raise_ps } => {
                    assert!(!self.firmware_running, "holding only applies to stopped firmware");
                    if raise_ps {
                        self.calls.push("raise_ps");
                        self.ps_on = true;
                    }
                    self.calls.push("hold");
                    self.held = true;
                    self.submission_open = false;
                }
                CompleteAction::Restart => {
                    assert!(real_wake, "warm restart requires a real firmware wake");
                    self.calls.push("raise_ps");
                    self.ps_on = true;
                    self.calls.push("warm_restart");
                    self.firmware_running = true;
                    self.calls.push("reopen");
                    self.held = false;
                    self.submission_open = true;
                }
            }
        }
    }

    #[test]
    fn deep_sleep_needs_the_t8122_on_extended_firmware() {
        assert!(deep_sleep_supported(true, true));
        // A T8122 on 14.x firmware (the legacy profile), or another chip on this backend.
        assert!(!deep_sleep_supported(true, false));
        assert!(!deep_sleep_supported(false, true));
        assert!(!deep_sleep_supported(false, false));
    }

    #[test]
    fn abort_before_commit_reopens_immediately_then_real_sleep_works() {
        let mut gpu = Gpu::running();

        // Cycle 1: deep sleep aborted before commit (e.g. another device or PM gate fails).
        gpu.prepare(true);
        assert!(gpu.firmware_running && gpu.ps_on && !gpu.submission_open);
        gpu.complete(false, false);
        assert!(gpu.firmware_running && gpu.ps_on && gpu.submission_open && !gpu.held);

        // Cycle 2: real deep sleep commits and resumes cleanly.
        gpu.prepare(true);
        let stopped = gpu.commit_stop();
        assert!(!gpu.firmware_running && !gpu.ps_on);
        gpu.complete(stopped, true);
        assert!(gpu.firmware_running && gpu.ps_on && gpu.submission_open && !gpu.held);
        assert_eq!(
            gpu.calls,
            [
                "drain",
                "arm_commit",
                "reopen",
                "drain",
                "arm_commit",
                "commit_stop",
                "raise_ps",
                "warm_restart",
                "reopen",
            ]
        );
    }

    #[test]
    fn abort_after_commit_holds_then_s2idle_keeps_held_then_next_deep_sleep_recovers() {
        let mut gpu = Gpu::running();

        // Cycle 1: commit stop ran, then sleep unwound without a firmware wake.
        gpu.prepare(true);
        let stopped = gpu.commit_stop();
        gpu.complete(stopped, false);
        assert!(!gpu.firmware_running && gpu.ps_on && !gpu.submission_open && gpu.held);

        // Intervening s2idle while held: keeps held without lowering or re-raising PS_GFX.
        gpu.prepare(false);
        assert!(gpu.ps_on);
        gpu.complete(false, false);
        assert!(!gpu.firmware_running && gpu.ps_on && !gpu.submission_open && gpu.held);

        // Aborted second deep sleep while held: lowers PS_GFX, then raises it back and stays held.
        gpu.prepare(true);
        assert!(!gpu.ps_on);
        gpu.complete(false, false);
        assert!(!gpu.firmware_running && gpu.ps_on && !gpu.submission_open && gpu.held);

        // Cycle 3: real deep sleep while held lowers PS_GFX and warm-restarts on real wake.
        gpu.prepare(true);
        assert!(!gpu.ps_on);
        gpu.complete(false, true);
        assert!(gpu.firmware_running && gpu.ps_on && gpu.submission_open && !gpu.held);
        assert_eq!(
            gpu.calls,
            [
                "drain",
                "arm_commit",
                "commit_stop",
                "raise_ps",
                "hold",
                "keep_held",
                "hold",
                "lower_ps",
                "raise_ps",
                "hold",
                "lower_ps",
                "raise_ps",
                "warm_restart",
                "reopen",
            ]
        );
    }

    #[test]
    fn s2idle_never_arms_commit_and_reopens_directly() {
        let mut gpu = Gpu::running();
        gpu.prepare(false);
        assert!(!gpu.commit_armed && gpu.firmware_running && gpu.ps_on);
        gpu.complete(false, false);
        assert!(gpu.firmware_running && gpu.ps_on && gpu.submission_open && !gpu.held);
        assert_eq!(gpu.calls, ["drain", "reopen"]);
    }

    #[test]
    fn complete_action_truth_table() {
        // Healthy s2idle (never armed, never held): always Reopen.
        for stopped in [false, true] {
            for lowered in [false, true] {
                for real in [false, true] {
                    assert_eq!(
                        complete_action(false, false, stopped, lowered, real),
                        CompleteAction::Reopen
                    );
                }
            }
        }
        // Deep sleep armed, aborted before commit: Reopen.
        assert_eq!(
            complete_action(true, false, false, false, false),
            CompleteAction::Reopen
        );
        // Deep sleep armed, stopped at commit, aborted without real wake: Hold + raise_ps.
        assert_eq!(
            complete_action(true, false, true, false, false),
            CompleteAction::Hold { raise_ps: true }
        );
        // Deep sleep armed, real wake: Restart.
        assert_eq!(
            complete_action(true, false, true, false, true),
            CompleteAction::Restart
        );
        // Already held, s2idle (!domain_lowered, !real): Hold without touching PS_GFX.
        assert_eq!(
            complete_action(false, true, false, false, false),
            CompleteAction::Hold { raise_ps: false }
        );
        // Already held, deep sleep aborted (domain_lowered, !real): Hold + raise_ps.
        assert_eq!(
            complete_action(false, true, false, true, false),
            CompleteAction::Hold { raise_ps: true }
        );
        // Already held, real wake: Restart.
        assert_eq!(
            complete_action(false, true, false, true, true),
            CompleteAction::Restart
        );
    }
}
