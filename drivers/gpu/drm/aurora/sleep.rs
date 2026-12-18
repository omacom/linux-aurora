// SPDX-License-Identifier: GPL-2.0-only

//! Stage A controlled same-driver warm firmware restart across true deep sleep (S2R).
//!
//! Keeps `drm_aurora` pinned (`retain_module`, `suppress_bind_attrs`) and never drops live pins
//! or forces unload. Eligible HAL200 devices require an explicit
//! privileged one-shot arm, strict zero-client / zero-quarantine quiescence, and affirmative
//! physical-wake evidence (`pm_resume_via_firmware()` plus boot-object resume counter advance).

use kernel::prelude::*;

use crate::chip::{
    ChipSpec, SleepSram, SleepStop, CHIP_F_AXI2AF, CHIP_F_DUAL_ASC, CHIP_F_FABRIC_BRIDGE,
    CHIP_F_M5_FW_PREP,
};
use crate::regs;

/* Sleep-policy flags passed to the C shim (must match sleep.h AURORA_SLEEP_F_*). */
pub(crate) const SLEEP_F_CLASSIC: u32 = 1 << 0;
pub(crate) const SLEEP_F_DUAL_ASC: u32 = 1 << 1;
pub(crate) const SLEEP_F_FABRIC_BRIDGE: u32 = 1 << 2;
pub(crate) const SLEEP_F_COMMIT_RAISES: u32 = 1 << 3;
pub(crate) const SLEEP_F_STRICT_RAISE_POLL: u32 = 1 << 4;
pub(crate) const SLEEP_F_BUSY_TOLERANT_LOWER: u32 = 1 << 5;

/// Derive the C shim sleep-policy bitmask from `spec` architectural capabilities.
pub(crate) const fn policy_flags(spec: &ChipSpec) -> u32 {
    let mut flags = 0u32;
    if spec.is_classic() {
        flags |= SLEEP_F_CLASSIC | SLEEP_F_STRICT_RAISE_POLL;
        if spec.is_classic_g16() && spec.has_flag(CHIP_F_AXI2AF) {
            flags |= SLEEP_F_BUSY_TOLERANT_LOWER;
        }
    } else {
        if spec.has_flag(CHIP_F_DUAL_ASC) {
            flags |= SLEEP_F_DUAL_ASC;
        }
        if spec.has_flag(CHIP_F_FABRIC_BRIDGE) {
            flags |= SLEEP_F_FABRIC_BRIDGE;
        } else if spec.is_m5_family() {
            flags |= SLEEP_F_COMMIT_RAISES;
        }
    }
    flags
}

/// Whether deep-sleep warm firmware restart is supported on `spec`.
pub(crate) fn supported(spec: &ChipSpec) -> bool {
    if spec.is_classic() {
        if spec.has_flag(CHIP_F_DUAL_ASC | CHIP_F_FABRIC_BRIDGE) {
            return false;
        }
        (spec.hal_gen == 200 && spec.is_classic_g16() && spec.has_flag(CHIP_F_AXI2AF))
            || (spec.sleep_stop == SleepStop::Prepare && spec.sleep_sram.is_some())
    } else if spec.has_flag(CHIP_F_FABRIC_BRIDGE) {
        spec.hal_gen == 200
            && (spec.sched_tier == kernel::uapi::drm_aurora_sched_tier_DRM_AURORA_TIER_SKSM_HAL200
                || spec.is_g17p_silicon())
            && spec.has_flag(CHIP_F_DUAL_ASC)
    } else {
        spec.is_m5_family()
            && spec.sched_tier == kernel::uapi::drm_aurora_sched_tier_DRM_AURORA_TIER_SKSM_HAL300
            && spec.has_flag(CHIP_F_DUAL_ASC)
            && spec.has_flag(CHIP_F_M5_FW_PREP)
    }
}

/// Whether automatic live-client deep sleep (Stage C) is supported on `spec`.
/// Both Classic HAL200 (G16G) and SKSM HAL200 (G17P) preserve UAT page tables and per-VM
/// queues in DRAM across warm RTKit restart, requiring only submission quiescence and
/// post-wake pool / render-pair registration invalidation.
pub(crate) fn live_clients_supported(spec: &ChipSpec) -> bool {
    supported(spec)
}

/// Missing mappings have size zero. Dual ASC CPU control lives in the mailbox providers.
pub(crate) fn mmio_supported(spec: &ChipSpec, asc: u64, sgx: u64) -> bool {
    if spec.is_classic() {
        let asc_ok = asc >= (regs::ASC_CPU_STATUS + 4) as u64;
        if let Some(sram) = spec.sleep_sram {
            asc_ok && sram.is_valid(sgx)
        } else {
            asc_ok && FabricSnapshot::supported(spec, sgx)
        }
    } else {
        let last = if spec.has_flag(CHIP_F_FABRIC_BRIDGE) {
            regs::SGX_G17_BRIDGE_CTRL_1.max(regs::SGX_G17_GATING_CTRL)
        } else {
            regs::SGX_G17_GATING_CTRL
        };
        sgx >= (last + 4) as u64
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Asc {
    Gfx,
    Gfx1,
}

/// The commit polls both peers, then stops both in this order. GFX needs GFX1 for IOP IDLE.
pub(crate) const STOP_ORDER: [Asc; 2] = [Asc::Gfx, Asc::Gfx1];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum WakeStep {
    Raise,
    Bridge,
    Auto,
    Pmp,
    Gating,
    Rings,
    Restart(Asc),
    PowerOnDone(Asc),
}

/// Both RTKit handshakes must complete before either POWER_ON_DONE notification.
pub(crate) fn wake_sksm(spec: &ChipSpec, mut run: impl FnMut(WakeStep) -> Result) -> Result {
    use WakeStep::*;
    let bridge = spec.has_flag(CHIP_F_FABRIC_BRIDGE);

    run(Raise)?;
    if bridge {
        run(Bridge)?;
    }
    run(Auto)?;
    run(Pmp)?;
    run(Gating)?;
    if bridge {
        run(Rings)?;
    }
    run(Restart(Asc::Gfx1))?;
    run(Restart(Asc::Gfx))?;
    run(PowerOnDone(Asc::Gfx))?;
    run(PowerOnDone(Asc::Gfx1))
}

const FABRIC_BASE: usize = 0x0100_0000;
const FABRIC_SIZE: usize = 0x1000;

// GFXCAXI2AF tunables lost when ps_gfx powers off. Restore global control last.
const FABRIC_OFFSETS: [usize; 29] = [
    // Credit and QoS tables.
    0x200, 0x204, 0x208, 0x20c, 0x210, 0x240, 0x244, 0x248, 0x24c, 0x250, 0x254,
    0x280, 0x284, 0x288, 0x28c, 0x290, 0x2c0, 0x2c4, 0x2c8, 0x2cc, 0x2d0, 0x2d4,
    // Timeouts and bridge enables.
    0x034, 0x038, 0x104, 0x108,
    // Auto-gating, PM and global control.
    0x600, 0xc00, 0x000,
];

/// A boot-time snapshot shared by all subsequent deep sleeps. Accessors take SGX byte offsets.
#[derive(Clone, Copy, Debug)]
pub(crate) struct FabricSnapshot(Option<[u32; FABRIC_OFFSETS.len()]>);

impl FabricSnapshot {
    pub(crate) const EMPTY: Self = Self(None);

    pub(crate) fn is_valid(&self) -> bool {
        self.0.is_some()
    }

    pub(crate) fn supported(spec: &ChipSpec, size: u64) -> bool {
        spec.is_classic() && size >= (FABRIC_BASE + FABRIC_SIZE) as u64
    }

    pub(crate) fn capture(spec: &ChipSpec, size: u64, mut read: impl FnMut(usize) -> u32) -> Self {
        if !Self::supported(spec, size) {
            return Self::EMPTY;
        }
        Self(Some(FABRIC_OFFSETS.map(|off| read(FABRIC_BASE + off))))
    }

    pub(crate) fn restore(
        &self,
        spec: &ChipSpec,
        size: u64,
        mut read: impl FnMut(usize) -> u32,
        mut write: impl FnMut(usize, u32),
    ) {
        let Some(words) = &self.0 else { return };
        if !Self::supported(spec, size) {
            return;
        }
        let mut changed = false;
        for (off, &saved) in FABRIC_OFFSETS.into_iter().zip(words) {
            let reg = FABRIC_BASE + off;
            if read(reg) != saved {
                write(reg, saved);
                changed = true;
            }
        }
        if changed {
            // Drain posted writes before automatic power management can gate the fabric.
            read(FABRIC_BASE);
        }
    }
}

/// Per-device SGX SRAM snapshot for `SleepStop::Prepare` devices (e.g. T6030).
pub(crate) struct SramSnapshot {
    words: KVVec<u64>,
    restore_words: usize,
}

impl SramSnapshot {
    pub(crate) fn save(
        sgx_size: u64,
        sram: SleepSram,
        mut read64: impl FnMut(usize) -> u64,
    ) -> Result<Self> {
        if !sram.is_valid(sgx_size) {
            return Err(EINVAL);
        }
        let n_save = sram.save_len / 8;
        let mut words = KVVec::with_capacity(n_save, GFP_KERNEL)?;
        for i in 0..n_save {
            words.push(read64(sram.offset + i * 8), GFP_KERNEL)?;
        }
        Ok(Self {
            words,
            restore_words: sram.restore_len / 8,
        })
    }

    pub(crate) fn restore(
        &self,
        sgx_size: u64,
        sram: SleepSram,
        mut write64: impl FnMut(usize, u64),
    ) -> Result {
        if !sram.is_valid(sgx_size) || self.restore_words > self.words.len() {
            return Err(EINVAL);
        }
        for i in 0..self.restore_words {
            write64(sram.offset + i * 8, self.words[i]);
        }
        Ok(())
    }
}

/// Point-in-time quiescence snapshot required before arming or committing a Stage A restart.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) struct StageAQuiescence {
    pub(crate) open_files: u32,
    pub(crate) live_vms: u32,
    pub(crate) active_kicks: u32,
    pub(crate) quarantined_classic_comp: u32,
    pub(crate) quarantined_classic_render: u32,
    pub(crate) quarantined_sksm_comp: u32,
    pub(crate) quarantined_sksm_render: u32,
    pub(crate) held_kills: u32,
    pub(crate) address_space_leaked: bool,
    pub(crate) recovery_active: bool,
    pub(crate) healthy: bool,
    pub(crate) stopped: bool,
}

impl StageAQuiescence {
    /// Total quarantined pipes/graphs and held kills across all firmware pools.
    #[inline]
    pub(crate) const fn quarantined_total(&self) -> u32 {
        self.quarantined_classic_comp
            + self.quarantined_classic_render
            + self.quarantined_sksm_comp
            + self.quarantined_sksm_render
            + self.held_kills
    }

    /// True only when zero active/quarantined work, no leaked address spaces, no active
    /// recovery, and live healthy firmware are confirmed (live DRM clients and VMs allowed).
    #[inline]
    pub(crate) const fn is_quiescent_live(&self) -> bool {
        self.active_kicks == 0
            && self.quarantined_total() == 0
            && !self.address_space_leaked
            && !self.recovery_active
            && self.healthy
            && !self.stopped
    }

    /// True only when zero clients, zero VMs, zero active/quarantined work, no leaked address
    /// spaces, no active recovery, and live healthy firmware are confirmed.
    #[inline]
    pub(crate) const fn is_quiescent(&self) -> bool {
        self.open_files == 0 && self.live_vms == 0 && self.is_quiescent_live()
    }
}

/// Device-owned Stage A/C controlled-restart state machine.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum StageAState {
    /// Normal operation: client opens allowed.
    Running,
    /// Privileged one-shot restart armed; new client opens refused until cancel or S2R completion.
    Armed {
        generation: u64,
        pre_resume_count: u64,
    },
    /// `.prepare` verified quiescence and registered the commit-time stop hook.
    Quiesced {
        generation: u64,
        pre_resume_count: u64,
        auto_live: bool,
    },
    /// Commit-time stop ran; dark wake deferred restart until a full physical resume.
    Stopped {
        generation: u64,
        pre_resume_count: u64,
        auto_live: bool,
    },
    /// Physical wake verified; warm RTKit restart + ASC RUN handshake in flight.
    Restarting { generation: u64 },
    /// Uncertain stop or failed wake/handshake: admission stays closed and module stays pinned.
    FailedPinned { reason: &'static str },
}

/// Outcome returned by [`StageAController::begin_prepare`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum PrepareAction {
    /// Non-firmware sleep (`s2idle`) while unarmed: leave firmware running and hold genpd.
    SkipNonFirmware,
    /// Armed firmware-driven sleep verified quiescent: register commit-time stop.
    ArmCommitStop { generation: u64 },
    /// Already parked from a dark wake: keep GFX lowered for the next sleep.
    KeepParked,
}

/// Outcome returned by [`StageAController::on_complete`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum CompleteAction {
    /// No Stage A suspend was active.
    Noop,
    /// Suspend aborted before commit-time stop ran: firmware stayed alive, restore `Running`.
    AbortedBeforeStop,
    /// Commit-time stop ran, but wake is a dark wake: stay parked without restarting yet.
    DeferDarkWake,
    /// Commit-time stop ran, but physical wake evidence is missing or commit stop failed: pin.
    PinFailed { reason: &'static str },
    /// Verified physical S2R wake after clean commit stop: perform warm RTKit restart.
    WarmRestart { generation: u64 },
}

/// Pure state-machine controller synchronized under a lock on [`crate::fw::Firmware`].
#[derive(Clone, Copy, Debug)]
pub(crate) struct StageAController {
    pub(crate) fabric: FabricSnapshot,
    state: StageAState,
    next_generation: u64,
    restart_count: u64,
    epoch: u64,
    last_outcome: &'static str,
}

impl StageAController {
    pub(crate) const fn new() -> Self {
        Self {
            fabric: FabricSnapshot::EMPTY,
            state: StageAState::Running,
            next_generation: 1,
            restart_count: 0,
            epoch: 0,
            last_outcome: "init",
        }
    }

    #[cfg(CONFIG_KUNIT = "y")]
    #[inline]
    pub(crate) const fn state(&self) -> StageAState {
        self.state
    }

    #[inline]
    pub(crate) const fn state_name(&self) -> &'static str {
        match self.state {
            StageAState::Running => "running",
            StageAState::Armed { .. } => "armed",
            StageAState::Quiesced { .. } => "quiesced",
            StageAState::Stopped { .. } => "stopped",
            StageAState::Restarting { .. } => "restarting",
            StageAState::FailedPinned { .. } => "failed_pinned",
        }
    }

    #[inline]
    pub(crate) const fn restart_count(&self) -> u64 {
        self.restart_count
    }

    #[inline]
    pub(crate) const fn epoch(&self) -> u64 {
        self.epoch
    }

    #[inline]
    pub(crate) const fn last_outcome(&self) -> &'static str {
        self.last_outcome
    }

    /// True only while normal DRM client admission is open.
    #[inline]
    pub(crate) const fn allows_open(&self) -> bool {
        matches!(self.state, StageAState::Running)
    }

    /// True while the current suspend cycle entered via automatic live-client Stage C.
    #[inline]
    pub(crate) const fn is_auto_live(&self) -> bool {
        matches!(
            self.state,
            StageAState::Quiesced {
                auto_live: true,
                ..
            } | StageAState::Stopped {
                auto_live: true,
                ..
            }
        )
    }

    /// True while firmware remains live past `suspend_noirq` and its genpd must be held on.
    #[cfg(CONFIG_KUNIT = "y")]
    #[inline]
    pub(crate) const fn holds_genpd_noirq(&self, via_firmware: bool) -> bool {
        self.holds_genpd_noirq_for(via_firmware, false)
    }

    /// True while firmware remains live past `suspend_noirq` and its genpd must be held on.
    /// Devices that stop firmware in `.prepare()` already lowered GFX and do not hold genpd.
    #[inline]
    pub(crate) const fn holds_genpd_noirq_for(
        &self,
        via_firmware: bool,
        stop_in_prepare: bool,
    ) -> bool {
        if !via_firmware {
            return true;
        }
        !stop_in_prepare && matches!(self.state, StageAState::Quiesced { .. })
    }

    pub(crate) fn can_restart(&self, spec: &ChipSpec) -> bool {
        supported(spec)
            && (!spec.is_classic() || spec.sleep_sram.is_some() || self.fabric.is_valid())
    }

    /// Arm a one-shot controlled restart across the next genuine deep sleep.
    pub(crate) fn arm(
        &mut self,
        supported: bool,
        q: StageAQuiescence,
        cur_resume_count: u64,
    ) -> Result<u64> {
        if !supported {
            return Err(EOPNOTSUPP);
        }
        if !matches!(self.state, StageAState::Running) || !q.is_quiescent() {
            return Err(EBUSY);
        }
        let generation = self.next_generation;
        self.next_generation = self.next_generation.wrapping_add(1).max(1);
        self.state = StageAState::Armed {
            generation,
            pre_resume_count: cur_resume_count,
        };
        self.last_outcome = "armed";
        Ok(generation)
    }

    /// Cancel an armed restart before `.prepare` begins. Idempotent in `Running`.
    pub(crate) fn cancel(&mut self) -> Result {
        match self.state {
            StageAState::Running => Ok(()),
            StageAState::Armed { .. } => {
                self.state = StageAState::Running;
                self.last_outcome = "cancelled";
                Ok(())
            }
            StageAState::Quiesced { .. }
            | StageAState::Stopped { .. }
            | StageAState::Restarting { .. }
            | StageAState::FailedPinned { .. } => Err(EBUSY),
        }
    }

    /// Called from `.prepare`: enforce true deep sleep and strict zero-client quiescence.
    #[cfg(CONFIG_KUNIT = "y")]
    pub(crate) fn begin_prepare(
        &mut self,
        via_firmware: bool,
        q: StageAQuiescence,
        cur_resume_count: u64,
    ) -> Result<PrepareAction> {
        self.begin_prepare_live(via_firmware, q, cur_resume_count, false)
    }

    /// Called from `.prepare`: when `allow_auto_live` is true on `Running` during genuine
    /// firmware-driven sleep, allow live clients/VMs once active work has drained.
    pub(crate) fn begin_prepare_live(
        &mut self,
        via_firmware: bool,
        q: StageAQuiescence,
        cur_resume_count: u64,
        allow_auto_live: bool,
    ) -> Result<PrepareAction> {
        match self.state {
            StageAState::Running => {
                if !via_firmware {
                    Ok(PrepareAction::SkipNonFirmware)
                } else if allow_auto_live {
                    if !q.is_quiescent_live() {
                        self.last_outcome = "refused_busy";
                        return Err(EBUSY);
                    }
                    let generation = self.next_generation;
                    self.next_generation = self.next_generation.wrapping_add(1).max(1);
                    self.state = StageAState::Quiesced {
                        generation,
                        pre_resume_count: cur_resume_count,
                        auto_live: true,
                    };
                    self.last_outcome = "quiesced_live";
                    Ok(PrepareAction::ArmCommitStop { generation })
                } else {
                    /* Unarmed firmware-driven sleep is refused so live firmware is never cut. */
                    self.last_outcome = "refused_unarmed";
                    Err(EBUSY)
                }
            }
            StageAState::Armed { generation, .. } => {
                if !via_firmware {
                    /* Armed Stage A requires genuine firmware S2R, never s2idle. */
                    self.last_outcome = "refused_s2idle";
                    return Err(EBUSY);
                }
                if !q.is_quiescent() {
                    self.last_outcome = "refused_busy";
                    return Err(EBUSY);
                }
                self.state = StageAState::Quiesced {
                    generation,
                    pre_resume_count: cur_resume_count,
                    auto_live: false,
                };
                self.last_outcome = "quiesced";
                Ok(PrepareAction::ArmCommitStop { generation })
            }
            StageAState::Stopped {
                generation,
                auto_live,
                ..
            } => {
                if via_firmware {
                    // A previous dark wake cannot vouch for the next sleep.
                    self.state = StageAState::Stopped {
                        generation,
                        pre_resume_count: cur_resume_count,
                        auto_live,
                    };
                    Ok(PrepareAction::KeepParked)
                } else {
                    Err(EBUSY)
                }
            }
            StageAState::Quiesced { .. }
            | StageAState::Restarting { .. }
            | StageAState::FailedPinned { .. } => Err(EBUSY),
        }
    }

    /// The domain could not be lowered again after a dark wake.
    pub(crate) fn park_failed(&mut self) {
        if matches!(self.state, StageAState::Stopped { .. }) {
            let reason = "park_failed";
            self.state = StageAState::FailedPinned { reason };
            self.last_outcome = reason;
        }
    }

    /// Roll back `Quiesced` if registering the commit-time stop hook failed in `.prepare`:
    /// back to `Running` for automatic live-client sleep, or `Armed` for explicit one-shot arm.
    pub(crate) fn abort_prepare_before_commit(&mut self) {
        if let StageAState::Quiesced {
            generation,
            pre_resume_count,
            auto_live,
        } = self.state
        {
            self.state = if auto_live {
                StageAState::Running
            } else {
                StageAState::Armed {
                    generation,
                    pre_resume_count,
                }
            };
            self.last_outcome = "prepare_failed";
        }
    }

    /// Called from `.complete` (or post-dark-wake completion) with commit-stop and wake evidence.
    #[cfg(CONFIG_KUNIT = "y")]
    pub(crate) fn on_complete(
        &mut self,
        commit_ran: bool,
        commit_ok: bool,
        resumed_via_firmware: bool,
        post_resume_count: u64,
        dark_wake: bool,
    ) -> CompleteAction {
        self.on_complete_for(
            commit_ran,
            commit_ok,
            resumed_via_firmware,
            post_resume_count,
            dark_wake,
            false,
        )
    }

    /// Called from `.complete` (or post-dark-wake completion) with stop and wake evidence.
    /// When `stop_in_prepare` is true, firmware was already stopped in `.prepare()` before any
    /// later device could abort suspend, so a non-dark `.complete()` must warm-restart even if
    /// the sleep aborted before reaching hardware.
    pub(crate) fn on_complete_for(
        &mut self,
        commit_ran: bool,
        commit_ok: bool,
        resumed_via_firmware: bool,
        post_resume_count: u64,
        dark_wake: bool,
        stop_in_prepare: bool,
    ) -> CompleteAction {
        let (generation, pre_resume_count, already_stopped, auto_live) = match self.state {
            StageAState::Quiesced {
                generation,
                pre_resume_count,
                auto_live,
            } => (generation, pre_resume_count, false, auto_live),
            StageAState::Stopped {
                generation,
                pre_resume_count,
                auto_live,
            } => (generation, pre_resume_count, true, auto_live),
            _ => return CompleteAction::Noop,
        };

        let stopped = already_stopped || commit_ran;
        if !stopped && (resumed_via_firmware || post_resume_count > pre_resume_count) {
            let reason = "missing_commit";
            self.state = StageAState::FailedPinned { reason };
            self.last_outcome = reason;
            return CompleteAction::PinFailed { reason };
        }
        if !stopped {
            /* Sleep aborted before the commit-time stop ran: firmware was never stopped. */
            self.state = StageAState::Running;
            self.last_outcome = "aborted_before_stop";
            return CompleteAction::AbortedBeforeStop;
        }

        if !already_stopped && !commit_ok {
            let reason = "commit_stop_failed";
            self.state = StageAState::FailedPinned { reason };
            self.last_outcome = reason;
            return CompleteAction::PinFailed { reason };
        }

        if dark_wake {
            self.state = StageAState::Stopped {
                generation,
                pre_resume_count,
                auto_live,
            };
            self.last_outcome = "dark_wake_parked";
            return CompleteAction::DeferDarkWake;
        }

        if !stop_in_prepare && (!resumed_via_firmware || post_resume_count <= pre_resume_count) {
            let reason = "no_physical_wake";
            self.state = StageAState::FailedPinned { reason };
            self.last_outcome = reason;
            return CompleteAction::PinFailed { reason };
        }

        self.state = StageAState::Restarting { generation };
        self.last_outcome = "restarting";
        CompleteAction::WarmRestart { generation }
    }

    /// Complete the warm firmware restart attempt.
    pub(crate) fn finish_restart(&mut self, ok: bool) {
        if !matches!(self.state, StageAState::Restarting { .. }) {
            return;
        }
        if ok {
            self.restart_count = self.restart_count.saturating_add(1);
            self.epoch = self.epoch.saturating_add(1);
            self.state = StageAState::Running;
            self.last_outcome = "restarted";
        } else {
            let reason = "warm_restart_failed";
            self.state = StageAState::FailedPinned { reason };
            self.last_outcome = reason;
        }
    }
}

/// Hibernation lifecycle state for `drm/aurora` (atomic-safe representation).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub(crate) enum HibState {
    Running = 0,
    Frozen = 1,
    Contained = 2,
}

impl HibState {
    pub(crate) const fn from_u8(v: u8) -> Self {
        match v {
            1 => Self::Frozen,
            2 => Self::Contained,
            _ => Self::Running,
        }
    }
}

/// Outcome decided for hibernation freeze/poweroff.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum HibFreezeAction {
    Noop,
    Quiesce,
}

/// Outcome decided for hibernation thaw or restore.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum HibRestoreAction {
    Noop,
    ThawInPlace,
    ContainCold,
}

/// Decide hibernation freeze/poweroff action from current state and firmware health.
pub(crate) const fn hib_freeze_action(state: HibState, healthy: bool) -> HibFreezeAction {
    match state {
        HibState::Running if healthy => HibFreezeAction::Quiesce,
        HibState::Running | HibState::Frozen | HibState::Contained => HibFreezeAction::Noop,
    }
}

/// Whether `freeze_noirq` must hold the GPU power domain so firmware stays live across snapshot.
pub(crate) const fn hib_holds_genpd_noirq(state: HibState, healthy: bool) -> bool {
    matches!(state, HibState::Frozen) && healthy
}

/// Decide hibernation thaw action; never revives a contained or unhealthy GPU.
pub(crate) const fn hib_thaw_action(state: HibState, healthy: bool) -> HibRestoreAction {
    match state {
        HibState::Frozen if healthy => HibRestoreAction::ThawInPlace,
        HibState::Running | HibState::Frozen | HibState::Contained => HibRestoreAction::Noop,
    }
}

/// Decide hibernation restore action from `pm_hibernate_restored_cold()`.
/// Any non-zero return (cold restore `> 0` or `-ENODATA` from KASLR relocation) fails safe to
/// cold containment; only `0` permits in-place `test_resume` thaw, and containment is sticky.
pub(crate) const fn hib_restore_action(
    state: HibState,
    restored_cold: i32,
    healthy: bool,
) -> HibRestoreAction {
    if matches!(state, HibState::Contained) || restored_cold != 0 {
        return HibRestoreAction::ContainCold;
    }
    hib_thaw_action(state, healthy)
}
