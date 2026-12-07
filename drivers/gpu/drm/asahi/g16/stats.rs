// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! Sysfs qualified statistics reader for the G16 backend (T8132 G16G and 27.2 classic chips).
//!
//! Owns the shared session handle and the ADT performance-state frequency table. Reads acquire
//! `Shared::state`, observe idle power gating safely through the PPL handoff guard, drain the
//! statistics ring without waking the GPU or servicing work, and return a qualified `Readout`.

use core::sync::atomic::Ordering;
use kernel::sync::Arc;

use super::{engine, hw, Shared};
use crate::g17::{
    stats::{qualify, StateFrequencies},
    telemetry::{Readout, VALID},
};

/// Two nominal 8 ms utilisation periods (matching `g17::stats::max_age_ns(V25G83)`).
pub(super) const MAX_AGE_NS: u64 = 16_000_000;

/// The device's shared state, chip config, and performance-state frequency table.
pub(crate) struct Reader(
    pub(super) Arc<Shared>,
    pub(super) &'static hw::Config,
    pub(super) Option<StateFrequencies>,
);

impl Reader {
    pub(crate) fn read(&self) -> Readout {
        let mut view = self.read_firmware();
        if view.pstate_status == VALID {
            view.achieved_frequency_hz = self
                .2
                .as_ref()
                .and_then(|states| states.hz(view.pstate))
                .unwrap_or(0);
        }
        view
    }

    /// Current GPU frequency (when firmware reports a valid state) and maximum frequency, in Hz.
    pub(crate) fn frequency(&self) -> Option<(Option<u64>, u64)> {
        let max = self.2.as_ref()?.max_hz()?;
        let view = self.read();
        // State 0 is off: the gated GPU runs at no frequency.
        let current = (view.pstate_status == VALID
            && (view.achieved_frequency_hz != 0 || view.pstate == 0))
            .then_some(view.achieved_frequency_hz);
        Some((current, max))
    }

    fn read_firmware(&self) -> Readout {
        let protocol = self.1.telemetry_protocol;
        let mut state = self.0.state.lock();
        let Some(firmware) = state.as_deref_mut() else {
            return qualify(protocol, Readout::default());
        };
        // Never touch SGX MMIO or firmware rings while the GPU domain may be powered down for sleep.
        if self.0.sleeping.load(Ordering::Acquire) {
            return qualify(protocol, firmware.events.read_statistics(engine::now_ns()));
        }
        let unhealthy = self.0.crashed.load(Ordering::Acquire)
            || self.0.orphaned.load(Ordering::Acquire)
            || firmware.recovery.failed().is_some()
            || firmware.recovery_pending().unwrap_or(true);
        if unhealthy {
            firmware.events.invalidate_statistics();
        } else {
            // Observe power state before and after draining so samples never cross an
            // idle power-gate boundary.
            firmware.observe_statistics_power();
            let _ = firmware.drain_statistics_only();
            firmware.observe_statistics_power();
        }
        qualify(protocol, firmware.events.read_statistics(engine::now_ns()))
    }

    pub(crate) fn suspend(&self, suspended: bool) {
        if let Some(firmware) = self.0.state.lock().as_deref_mut() {
            firmware.events.suspend_statistics(suspended);
        }
    }
}
