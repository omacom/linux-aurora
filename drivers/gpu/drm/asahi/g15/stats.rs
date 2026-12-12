// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! Sysfs qualified statistics reader for the G15 (M3 Pro/Max: T6030/T6031/T6034) backend.
//!
//! Owns the shared session handle and DVFS table-A frequencies. Reads acquire
//! `Shared::state`, drain the statistics ring without waking the GPU or servicing
//! submissions, and return a qualified `Readout`.

use core::sync::atomic::Ordering;
use kernel::sync::Arc;

use super::{board, engine, power::pstate, Shared};
use crate::{
    g17::telemetry::Readout,
    stats_m3::{self, FreqTable, HwPstateSnapshot},
};

const _: () = assert!(pstate::STATES == board::DVFS_STATES);

pub(crate) struct Reader(pub(super) Arc<Shared>, pub(super) FreqTable);

impl Reader {
    pub(crate) fn read(&self) -> Readout {
        let mut state = self.0.state.lock();
        let Some(firmware) = state.as_deref_mut() else {
            return Readout {
                util_source: stats_m3::UTIL_SOURCE_TAG_04,
                ..Readout::default()
            };
        };
        let now_ns = engine::now_ns();
        let unhealthy = self.0.crashed.load(Ordering::Acquire)
            || self.0.orphaned.load(Ordering::Acquire)
            || firmware.recovery.failed().is_some();
        if unhealthy {
            firmware.channels.telemetry.invalidate();
            return firmware.channels.telemetry.read(now_ns, None, &self.1);
        }
        if firmware.channels.drain_stats(now_ns).is_err() {
            firmware.channels.telemetry.invalidate();
            return firmware.channels.telemetry.read(now_ns, None, &self.1);
        }
        let hw = firmware.pstate_words().ok().map(|w| HwPstateSnapshot {
            actual: w.actual,
            current: w.current,
            freq_mhz_bits: w.freq_mhz,
            sgx_pstate: None,
        });
        let out = firmware.channels.telemetry.read(now_ns, hw, &self.1);
        if out.pstate_status == stats_m3::VALID {
            firmware.channels.telemetry.note_valid_pstate();
        }
        out
    }

    pub(crate) fn suspend(&self, suspended: bool) {
        let mut state = self.0.state.lock();
        let Some(firmware) = state.as_deref_mut() else {
            return;
        };
        let unhealthy = self.0.crashed.load(Ordering::Acquire)
            || self.0.orphaned.load(Ordering::Acquire)
            || firmware.recovery.failed().is_some();
        if unhealthy {
            firmware.channels.telemetry.suspend(suspended);
        } else {
            firmware
                .channels
                .stats_boundary(suspended, engine::now_ns());
        }
    }

    pub(crate) fn frequency(&self) -> Option<(Option<u64>, u64)> {
        let view = self.read();
        stats_m3::frequency_pair(&view, &self.1)
    }
}
