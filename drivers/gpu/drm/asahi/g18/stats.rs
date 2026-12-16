// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! Qualified firmware statistics reader for the G18 backend (T8152 / J873).
//!
//! Both G18G firmware roles continuously emit 72-byte records into their
//! 256-slot statistics ring (`status_a[role] + 0xafac0`, state at `+0x280`).
//! Records are drained both from the per-role `MSG_EVENTS` early RX callback
//! and on demand from sysfs/fdinfo reads under an IRQ-safe spinlock so the
//! ring never fills and sysfs never wakes the GPU or touches MMIO.
//!
//! On J873 G18G 26B123 (macOS 27.2), firmware emits tags `0x11`, `0x12`,
//! `0x19` (pstate interval), `0x1a`, and `0x1b` (achieved pstate `1..=13`),
//! plus 8 ms tag-`0x13` records whose utilisation fields (`words[3..17]`) read
//! zero even at saturated P13 load. Only `0x19`/`0x1b` pstate telemetry is
//! therefore qualified on 26B123; utilisation and `busy_ns` fail closed to
//! `unsupported`. Unmeasured builds (26A428) stay on `Protocol::NONE`.

use core::sync::atomic::{fence, Ordering};
use kernel::{
    prelude::*,
    sync::{new_spinlock_irq, Arc, SpinLockIrq},
    time::{ClockSource, Monotonic},
};

use crate::g17::{
    fw::channels::{EVENT_RECORD_SIZE, EVENT_WORDS},
    stats::{qualify, StateFrequencies},
    telemetry::{
        Protocol, Readout, Telemetry, STATISTICS_RING_RECORDS, STALE, UNAVAILABLE, UNSUPPORTED,
        VALID,
    },
};
use crate::g18::fw::initdata::{RootProfile, J873_GPU_NUM_PERF_STATES, J873_GPU_PERF_STATES};

/// Capacity of each role's firmware statistics ring (256 slots, identical to G17).
pub(crate) const STATS_CAPACITY: u32 = STATISTICS_RING_RECORDS;
/// Byte offset of the firmware-owned producer cursor inside `status_a[role] + 0x280`.
pub(crate) const STATS_PRODUCER_OFFSET: usize = 0x20;
/// Two nominal 8 ms utilisation periods (matching `g17` / `g16` policy).
pub(crate) const MAX_AGE_NS: u64 = 16_000_000;
/// Allowed statistics record tags (matching `g17::fw::m5::STATISTICS_TYPES`).
pub(crate) const ALLOWED_TAGS: u64 = crate::g17::fw::m5::STATISTICS_TYPES;
/// `Readout::util_source` selector for `sysfs.c`: `2` = unsupported.
const UTIL_SOURCE_UNSUPPORTED: u32 = 2;

/// Performance-state reports (tags `0x19` and `0x1b`) without qualified
/// tag-`0x13` utilisation counters, as measured on J873 G18G 26B123.
pub(crate) const PSTATE_ONLY: Protocol = Protocol {
    reports_pstate: true,
    util_period_ticks: 0,
};

const _: () = {
    assert!(STATS_CAPACITY.is_power_of_two());
    assert!(EVENT_RECORD_SIZE == EVENT_WORDS * core::mem::size_of::<u32>());
};

fn now_ns() -> u64 {
    <Monotonic as ClockSource>::ktime_get() as u64
}

/// Telemetry protocol qualified for each admitted G18G firmware build.
///
/// Unmeasured builds (such as 26A428) fail closed on pstate and busy-time
/// integration (`Protocol::NONE`), matching the G17 qualification policy.
pub(crate) const fn protocol_for_profile(profile: RootProfile) -> Protocol {
    match profile {
        RootProfile::J873G18G26B123 => PSTATE_ONLY,
        _ => Protocol::NONE,
    }
}

/// Performance-state frequency table for J873 (state 0 = off, states 1..=13 in MHz).
pub(crate) fn j873_state_frequencies() -> Option<StateFrequencies> {
    let count = (J873_GPU_NUM_PERF_STATES as usize + 1).min(J873_GPU_PERF_STATES.len());
    StateFrequencies::new(J873_GPU_PERF_STATES[..count].iter().map(|&(mhz, _)| mhz))
}

/// Bounds- and alignment-checked kernel virtual addresses of one role's
/// statistics ring state (`+0x280`) and ring buffer (`+0xafac0`) inside the
/// retained write-combined firmware vmap.
#[derive(Clone, Copy)]
pub(crate) struct StatsRingPtrs {
    pub(crate) state: usize,
    pub(crate) ring: usize,
}

struct G18StatsInner {
    protocol: Protocol,
    rings: [Option<StatsRingPtrs>; 2],
    telemetry: [Telemetry; 2],
    role_interval_end: [u64; 2],
    pstate_view: Readout,
    latest_pstate_ts: u64,
    has_pstate: bool,
    suspended: bool,
    crashed: bool,
    quarantined: [bool; 2],
}

impl G18StatsInner {
    fn new(protocol: Protocol, max_pstate: u32) -> Self {
        Self {
            protocol,
            rings: [None, None],
            telemetry: [
                Telemetry::new(protocol, max_pstate),
                Telemetry::new(protocol, max_pstate),
            ],
            role_interval_end: [0, 0],
            pstate_view: Readout::default(),
            latest_pstate_ts: 0,
            has_pstate: false,
            suspended: false,
            crashed: false,
            quarantined: [false, false],
        }
    }

    fn any_quarantined(&self) -> bool {
        self.quarantined[0] || self.quarantined[1]
    }

    /// Immediately advance a role's consumer cursor past records already queued
    /// at an epoch boundary (recovery, suspend, resume, quarantine) without
    /// leaving a deferred discard latch that could drop the first new post-
    /// boundary record on an already-empty ring.
    fn discard_queued_now(&mut self, role: usize) {
        let Some(ptrs) = self.rings[role] else {
            return;
        };
        let consumer_ptr = ptrs.state as *mut u32;
        let producer_ptr = (ptrs.state + STATS_PRODUCER_OFFSET) as *const u32;
        fence(Ordering::Acquire);
        // SAFETY: `ptrs.state` was bounds- and alignment-checked in
        // `G18FirmwareMemory::stats_rings` and stays valid until `detach()`
        // clears `self.rings` under this same spinlock before unmapping.
        let consumer = u32::from_le(unsafe { core::ptr::read_volatile(consumer_ptr) });
        // SAFETY: as above; `+0x20` lies inside the checked `0x24`-byte span.
        let producer = u32::from_le(unsafe { core::ptr::read_volatile(producer_ptr) });
        fence(Ordering::Acquire);

        if consumer >= STATS_CAPACITY || producer >= STATS_CAPACITY {
            if !self.quarantined[role] {
                self.quarantined[role] = true;
                pr_err!(
                    "G18_STATS role={} quarantined: invalid cursors consumer={} producer={}\n",
                    role,
                    consumer,
                    producer
                );
            }
            return;
        }
        if consumer != producer {
            fence(Ordering::SeqCst);
            // SAFETY: host owns the consumer cursor word at `ptrs.state + 0x00`.
            unsafe { core::ptr::write_volatile(consumer_ptr, producer.to_le()) };
            fence(Ordering::SeqCst);
        }
    }

    fn invalidate(&mut self) {
        self.telemetry[0].invalidate();
        self.telemetry[1].invalidate();
        self.role_interval_end = [0, 0];
        self.latest_pstate_ts = 0;
        self.has_pstate = false;
        if self.pstate_view.pstate_status != UNAVAILABLE {
            self.pstate_view.pstate_status = STALE;
        }
        self.discard_queued_now(0);
        self.discard_queued_now(1);
    }

    /// Drain one role's statistics ring.
    ///
    /// Uses plain volatile 32-bit accesses (never RMW atomics) because the
    /// backing GEM vmap is write-combined. Even when suspended, crashed, or
    /// quarantined, valid cursors are still advanced so firmware does not
    /// re-emit `MSG_EVENTS` (`0x0042`) thousands of times per second.
    fn drain_role(&mut self, role: usize) {
        let Some(ptrs) = self.rings[role] else {
            return;
        };
        let consumer_ptr = ptrs.state as *mut u32;
        let producer_ptr = (ptrs.state + STATS_PRODUCER_OFFSET) as *const u32;
        fence(Ordering::Acquire);
        // SAFETY: `ptrs.state` was bounds- and alignment-checked in
        // `G18FirmwareMemory::stats_rings` and stays valid until `detach()`
        // clears `self.rings` under this same spinlock before unmapping.
        let mut consumer = u32::from_le(unsafe { core::ptr::read_volatile(consumer_ptr) });
        // SAFETY: as above; `+0x20` lies inside the checked `0x24`-byte span.
        let producer = u32::from_le(unsafe { core::ptr::read_volatile(producer_ptr) });
        fence(Ordering::Acquire);

        if consumer >= STATS_CAPACITY || producer >= STATS_CAPACITY {
            if !self.quarantined[role] {
                self.quarantined[role] = true;
                self.invalidate();
                pr_err!(
                    "G18_STATS role={} quarantined: invalid cursors consumer={} producer={}\n",
                    role,
                    consumer,
                    producer
                );
            }
            return;
        }
        if consumer == producer {
            return;
        }

        if self.suspended || self.crashed || self.any_quarantined() {
            fence(Ordering::SeqCst);
            // SAFETY: host owns the consumer cursor word at `ptrs.state + 0x00`.
            unsafe { core::ptr::write_volatile(consumer_ptr, producer.to_le()) };
            fence(Ordering::SeqCst);
            return;
        }

        let host_ns = now_ns();
        let reports_pstate = self.protocol.reports_pstate();
        while consumer != producer {
            let entry_base = ptrs.ring + (consumer as usize) * EVENT_RECORD_SIZE;
            // Read only the tag word first so high-rate records ignored by
            // `Telemetry::record` (0x11/0x12/0x1a) avoid 17 wasted WC reads.
            // SAFETY: `ptrs.ring` covers `STATS_CAPACITY * EVENT_RECORD_SIZE`
            // bytes in the retained WC vmap and is 4-byte aligned.
            let tag = u32::from_le(unsafe { core::ptr::read_volatile(entry_base as *const u32) });
            if tag >= u64::BITS || (ALLOWED_TAGS & (1u64 << tag)) == 0 {
                self.quarantined[role] = true;
                self.invalidate();
                pr_warn!(
                    "G18_STATS role={} quarantined: unexpected tag={:#x}\n",
                    role,
                    tag
                );
                return;
            }
            // Tag 0x13 utilisation counters read zero on G18G 26B123 even at
            // saturated P13 load; decode only qualified 0x19/0x1b pstate
            // records so agx_stats never publishes bogus 0% utilisation.
            let max_word = match tag {
                0x19 if reports_pstate => 3,
                0x1b if reports_pstate => 4,
                _ => 0,
            };
            if max_word != 0 {
                let mut words = [0u32; EVENT_WORDS];
                words[0] = tag;
                for (i, dst) in words.iter_mut().enumerate().take(max_word).skip(1) {
                    let word_ptr = (entry_base + i * core::mem::size_of::<u32>()) as *const u32;
                    // SAFETY: `i < EVENT_WORDS`, inside the checked WC ring span.
                    *dst = u32::from_le(unsafe { core::ptr::read_volatile(word_ptr) });
                }
                self.telemetry[role].record(&words, host_ns, MAX_AGE_NS);
                if tag == 0x19 {
                    self.role_interval_end[role] =
                        u64::from(words[1]) | (u64::from(words[2]) << 32);
                } else if tag == 0x1b {
                    let ts = self.role_interval_end[role];
                    let view = self.telemetry[role].read(host_ns, MAX_AGE_NS);
                    if !self.has_pstate || ts > self.latest_pstate_ts {
                        self.has_pstate = true;
                        self.latest_pstate_ts = ts;
                        self.pstate_view = view;
                    } else if ts == self.latest_pstate_ts {
                        if view.pstate_status != VALID {
                            self.pstate_view = view;
                        } else if self.pstate_view.pstate_status == VALID
                            && view.pstate != self.pstate_view.pstate
                        {
                            self.pstate_view.pstate_status = UNAVAILABLE;
                            self.pstate_view.pstate = 0;
                        }
                    }
                }
            }
            consumer = (consumer + 1) & (STATS_CAPACITY - 1);
        }

        fence(Ordering::SeqCst);
        // SAFETY: host owns the consumer cursor word at `ptrs.state + 0x00`.
        unsafe { core::ptr::write_volatile(consumer_ptr, consumer.to_le()) };
        fence(Ordering::SeqCst);
    }

    fn read_qualified(&mut self, frequencies: Option<&StateFrequencies>) -> Readout {
        if self.crashed {
            self.invalidate();
        } else if !self.suspended {
            self.drain_role(0);
            self.drain_role(1);
        }
        let mut view = self.pstate_view;
        if view.busy_status == VALID && self.any_quarantined() {
            view.busy_status = STALE;
        }
        let mut view = qualify(self.protocol, view);
        if self.protocol.util_period_ticks == 0 {
            view.util_status = UNSUPPORTED;
            view.util_source = UTIL_SOURCE_UNSUPPORTED;
            view.busy_status = UNSUPPORTED;
        }
        if view.pstate_status == VALID {
            view.achieved_frequency_hz = frequencies
                .and_then(|states| states.hz(view.pstate))
                .unwrap_or(0);
        }
        view
    }
}

/// Shared G18 firmware statistics collector owned by the session, per-role
/// RTKit callbacks, and the sysfs/fdinfo [`Reader`].
#[pin_data]
pub(crate) struct G18Stats {
    #[pin]
    inner: SpinLockIrq<G18StatsInner>,
}

impl G18Stats {
    pub(crate) fn new(profile: RootProfile) -> Result<Arc<Self>> {
        let protocol = protocol_for_profile(profile);
        let max_pstate = j873_state_frequencies().map_or(0, |f| f.max_pstate());
        Arc::pin_init(
            try_pin_init!(Self {
                inner <- new_spinlock_irq!(G18StatsInner::new(protocol, max_pstate), "G18Stats::inner"),
            }),
            GFP_KERNEL,
        )
    }

    pub(crate) fn attach(&self, rings: [StatsRingPtrs; 2]) {
        let mut inner = self.inner.lock();
        inner.rings = [Some(rings[0]), Some(rings[1])];
    }

    pub(crate) fn detach(&self) {
        let mut inner = self.inner.lock();
        inner.rings = [None, None];
        inner.invalidate();
    }

    pub(crate) fn note_crash(&self) {
        let mut inner = self.inner.lock();
        inner.crashed = true;
        inner.invalidate();
    }

    pub(crate) fn note_recovery(&self) {
        let mut inner = self.inner.lock();
        inner.invalidate();
    }

    pub(crate) fn drain_role(&self, role: usize) {
        if role < 2 {
            self.inner.lock().drain_role(role);
        }
    }

    fn read_qualified(&self, frequencies: Option<&StateFrequencies>) -> Readout {
        self.inner.lock().read_qualified(frequencies)
    }

    pub(crate) fn suspend(&self, suspended: bool) {
        let mut inner = self.inner.lock();
        inner.suspended = suspended;
        inner.invalidate();
    }
}

/// Qualified sysfs/fdinfo statistics reader for G18.
pub(crate) struct Reader {
    stats: Arc<G18Stats>,
    frequencies: Option<StateFrequencies>,
}

impl Reader {
    pub(crate) fn new(stats: Arc<G18Stats>) -> Self {
        Self {
            stats,
            frequencies: j873_state_frequencies(),
        }
    }

    pub(crate) fn read(&self) -> Readout {
        self.stats.read_qualified(self.frequencies.as_ref())
    }

    /// Current GPU frequency (when firmware reports a valid state) and maximum
    /// frequency, in Hz, for DRM fdinfo (`drm-curfreq-*`, `drm-maxfreq-*`).
    pub(crate) fn frequency(&self) -> Option<(Option<u64>, u64)> {
        let max = self.frequencies.as_ref()?.max_hz()?;
        let view = self.read();
        let current = (view.pstate_status == VALID
            && (view.achieved_frequency_hz != 0 || view.pstate == 0))
            .then_some(view.achieved_frequency_hz);
        Some((current, max))
    }

    pub(crate) fn suspend(&self, suspended: bool) {
        self.stats.suspend(suspended);
    }
}
