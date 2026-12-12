// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! M4 receive records. Events and statistics use complete 0x48-byte records.
//!
//! Type 1 carries 128 completion bits. The native runtime holds events 0x70
//! (TA), 0x71 (fragment) and 15/16 (compute pipes 0/1). Type 4 and statistics type 0x16
//! announce the firmware's generation-based recovery; neither is a job receipt.

use kernel::{bindings, device, prelude::*};

use super::channel::Ring;
use super::fw::channels::{RING_SLOTS, STATE_READ, STATE_WRITE};
use super::fw::work::{compute, render_pair};
use super::hw::{rings, sizes};
use super::regs::{mb, rmb, wmb};
use crate::g17::telemetry::{Protocol, Readout, Telemetry, STALE, VALID};

pub(crate) const RECORD_WORDS: usize = 18;
pub(crate) const STAGE_COUNT: usize = sizes::STAGES;
const COMPUTE_EVENT_MASK: u32 = ((1u32 << sizes::COMPUTE_PIPES) - 1) << compute::EVENT;
/// TA/FS events of every render pair, in type-1 word 4.
const RENDER_EVENT_MASK: u32 =
    ((1u32 << (2 * sizes::RENDER_PAIRS)) - 1) << (render_pair::TA_EVENT % 32);
const _: () = assert!(render_pair::TA_EVENT / 32 == 3);
const _: () = assert!(sizes::RENDER_PAIRS <= render_pair::MAX_PAIRS);
const _: () = assert!(compute::EVENTS.len() == sizes::COMPUTE_PIPES);
const _: () = assert!(compute::EVENT as usize + sizes::COMPUTE_PIPES <= 32);
/// Retained only for the allocator's pending-growth container. M4 does not
/// interpret a G15 type-7 record as an allocator request.
pub(crate) const GROW_QUEUE: usize = 8;

/// A complete recovery event copied before the consumer is advanced.
#[derive(Copy, Clone, Default)]
pub(crate) struct ErrorEvent {
    #[allow(dead_code)]
    pub(crate) kind: u32,
    pub(crate) raw: [u32; RECORD_WORDS],
    pub(crate) slot: i32,
}

impl ErrorEvent {
    pub(crate) fn generation(&self) -> u64 {
        u64::from(self.raw[1]) | (u64::from(self.raw[2]) << 32)
    }
}

pub(crate) struct Events {
    pub(crate) compute_events: u32,
    pub(crate) fs_events: u32,
    pub(crate) stage_events: u32,
    pub(crate) stats_events: u32,
    pub(crate) errors: u32,
    pub(crate) last_error: Option<ErrorEvent>,
    pub(crate) recovery_statistics: u32,
    pub(crate) last_statistics: Option<[u32; RECORD_WORDS]>,
    /// First notification of the pending recovery, for its absolute deadline.
    pub(crate) recovery_started_ns: Option<u64>,
    pub(crate) channel_errors: u32,
    pub(crate) event_ns: [u64; STAGE_COUNT],
    pub(crate) grow: KVec<[u32; 14]>,
    #[allow(dead_code)]
    pub(crate) grow_lost: u32,
    pub(crate) telemetry: Telemetry,
    pub(crate) stats_max_age_ns: u64,
    pub(crate) stats_suspended: bool,
    pub(crate) stats_powered: bool,
    pub(crate) stats_epoch: u64,
    pub(crate) stats_discard: bool,
    pub(crate) stats_cutoff: Option<u32>,
    pub(crate) stats_quarantined: bool,
    pub(crate) stats_seen_tags: u64,
    pub(crate) stats_last_util_ticks: Option<u64>,
    pub(crate) stats_util_delta_ticks: Option<u64>,
}

impl Events {
    pub(crate) fn new() -> Self {
        Self {
            compute_events: 0,
            fs_events: 0,
            stage_events: 0,
            stats_events: 0,
            errors: 0,
            last_error: None,
            recovery_statistics: 0,
            last_statistics: None,
            recovery_started_ns: None,
            channel_errors: 0,
            event_ns: [0; STAGE_COUNT],
            grow: KVec::new(),
            grow_lost: 0,
            telemetry: Telemetry::default(),
            stats_max_age_ns: super::stats::MAX_AGE_NS,
            stats_suspended: false,
            stats_powered: true,
            stats_epoch: 0,
            stats_discard: false,
            stats_cutoff: None,
            stats_quarantined: false,
            stats_seen_tags: 0,
            stats_last_util_ticks: None,
            stats_util_delta_ticks: None,
        }
    }

    pub(crate) fn configure_telemetry(
        &mut self,
        protocol: Protocol,
        max_pstate: u32,
        max_age_ns: u64,
    ) {
        self.telemetry = Telemetry::new(protocol, max_pstate);
        self.stats_max_age_ns = max_age_ns;
        self.invalidate_statistics();
    }

    pub(crate) fn invalidate_statistics(&mut self) {
        self.telemetry.invalidate();
        self.stats_discard = true;
        self.stats_cutoff = None;
    }

    pub(crate) fn suspend_statistics(&mut self, suspended: bool) {
        self.stats_suspended = suspended;
        self.invalidate_statistics();
    }

    pub(crate) fn statistics_suspended(&self) -> bool {
        self.stats_suspended
    }

    pub(crate) fn observe_statistics_power(&mut self, ring: &Ring, powered: bool, epoch: u64) {
        if !powered || !self.stats_powered || epoch != self.stats_epoch {
            if powered {
                self.telemetry.invalidate();
            } else {
                self.telemetry.gate();
            }
            if !self.stats_quarantined {
                match ring.state.r32(STATE_WRITE) {
                    Ok(producer) if producer < RING_SLOTS => {
                        self.stats_cutoff = Some(producer);
                    }
                    _ => {
                        self.stats_quarantined = true;
                        self.invalidate_statistics();
                    }
                }
            }
        }
        self.stats_powered = powered;
        self.stats_epoch = epoch;
    }

    pub(crate) fn read_statistics(&self, now_ns: u64) -> Readout {
        let mut view = self.telemetry.read(now_ns, self.stats_max_age_ns);
        if view.busy_status == VALID && self.stats_quarantined {
            view.busy_status = STALE;
        }
        view
    }

    pub(crate) fn reserve(&mut self) -> Result {
        self.grow.reserve(GROW_QUEUE, GFP_KERNEL)?;
        Ok(())
    }

    fn words(ring: &Ring, index: u32) -> Result<[u32; RECORD_WORDS]> {
        let mut words = [0; RECORD_WORDS];
        let base = index as usize * rings::EVENT_RECORD;
        for (i, word) in words.iter_mut().enumerate() {
            *word = ring.ring.r32(base + i * 4)?;
        }
        Ok(words)
    }

    fn indices(ring: &Ring) -> Result<(u32, u32)> {
        let producer = ring.state.r32(STATE_WRITE)?;
        let consumer = ring.state.r32(STATE_READ)?;
        if producer >= RING_SLOTS || consumer >= RING_SLOTS {
            return Err(super::boot::eproto());
        }
        if consumer != producer {
            rmb();
        }
        Ok((consumer, producer))
    }

    /// Decode notifications, copying every record before returning its slot.
    pub(crate) fn drain(&mut self, dev: &device::Device, ring: &Ring) -> Result {
        let (mut read, producer) = Self::indices(ring)?;
        if read == producer {
            return Ok(());
        }
        // SAFETY: ktime_get has no preconditions.
        let now = unsafe { bindings::ktime_get() } as u64;
        let mut error = None;
        let mut drained = false;
        let flush_read = |ring: &Ring, read: u32| -> Result {
            mb();
            ring.state.w32(STATE_READ, read)?;
            wmb();
            Ok(())
        };
        while read != producer {
            let base = read as usize * rings::EVENT_RECORD;
            let kind = match ring.ring.r32(base) {
                Ok(kind) => kind,
                Err(err) => {
                    if drained {
                        let _ = flush_read(ring, read);
                    }
                    return Err(err);
                }
            };
            match kind {
                1 => {
                    // Type 1 carries 128 completion bits across words 1..=4; compute pipe events
                    // (15..15+COMPUTE_PIPES) live in word 1 and the TA/FS events of every render
                    // pair (0x70 + 2p, 0x71 + 2p) live in word 4.
                    let (w1, w4) = match ring.ring.r32(base + 4).and_then(|w1| {
                        Ok((w1, ring.ring.r32(base + 16)?))
                    }) {
                        Ok(pair) => pair,
                        Err(err) => {
                            if drained {
                                let _ = flush_read(ring, read);
                            }
                            return Err(err);
                        }
                    };
                    let mut rbits = w4 & RENDER_EVENT_MASK;
                    while rbits != 0 {
                        let bit = rbits.trailing_zeros();
                        rbits &= rbits - 1;
                        let i = (bit - render_pair::TA_EVENT % 32) as usize;
                        let (pair, stage) = (i / 2, i % 2);
                        self.event_ns[sizes::render_stage(pair, stage)] = now;
                        self.stage_events = self.stage_events.wrapping_add(1);
                        if stage == 1 {
                            self.fs_events = self.fs_events.wrapping_add(1);
                        }
                    }
                    let mut cbits = w1 & COMPUTE_EVENT_MASK;
                    while cbits != 0 {
                        let bit = cbits.trailing_zeros();
                        cbits &= cbits - 1;
                        let pipe = (bit - compute::EVENT) as usize;
                        self.event_ns[2 + pipe] = now;
                        self.stage_events = self.stage_events.wrapping_add(1);
                        self.compute_events = self.compute_events.wrapping_add(1);
                    }
                }
                4 => {
                    let words = match Self::words(ring, read) {
                        Ok(words) => words,
                        Err(err) => {
                            if drained {
                                let _ = flush_read(ring, read);
                            }
                            return Err(err);
                        }
                    };
                    self.recovery_started_ns.get_or_insert(now);
                    self.last_error = Some(ErrorEvent {
                        kind: 4,
                        raw: words,
                        slot: words[3] as i32,
                    });
                    self.errors = self.errors.wrapping_add(1);
                    dev_warn!(dev, "M4 firmware recovery event: {:08x?}\n", words);
                }
                kind => {
                    let words = match Self::words(ring, read) {
                        Ok(words) => words,
                        Err(err) => {
                            if drained {
                                let _ = flush_read(ring, read);
                            }
                            return Err(err);
                        }
                    };
                    // The qualified M4 provider accepts only stage and recovery events.
                    // Do not apply another firmware's context-kill or PB-growth protocol.
                    dev_err!(
                        dev,
                        "unexpected M4 firmware event {}: {:08x?}\n",
                        kind,
                        words
                    );
                    self.channel_errors = self.channel_errors.wrapping_add(1);
                    error = Some(super::boot::eproto());
                }
            }
            read = (read + 1) % RING_SLOTS;
            drained = true;
        }
        flush_read(ring, read)?;
        error.map_or(Ok(()), Err)
    }

    /// Preserve recovery statistics instead of silently discarding their notification, and
    /// feed complete copied telemetry records into the qualified decoder.
    pub(crate) fn drain_statistics(&mut self, dev: &device::Device, ring: &Ring) -> Result {
        let (mut read, producer) = Self::indices(ring)?;
        if read == producer {
            if self.stats_cutoff == Some(read) {
                self.stats_cutoff = None;
            }
            if !self.stats_suspended {
                self.stats_discard = false;
            }
            return Ok(());
        }
        // SAFETY: ktime_get has no preconditions.
        let host_ns = unsafe { bindings::ktime_get() } as u64;
        let accept_busy =
            !self.stats_suspended && !self.stats_discard && !self.stats_quarantined;
        let accept_base = accept_busy && self.stats_powered;
        let mut drained = false;
        let flush_read = |ring: &Ring, read: u32| -> Result {
            mb();
            ring.state.w32(STATE_READ, read)?;
            wmb();
            Ok(())
        };
        while read != producer {
            if self.stats_cutoff == Some(read) {
                self.stats_cutoff = None;
            }
            let words = match Self::words(ring, read) {
                Ok(words) => words,
                Err(err) => {
                    if drained {
                        let _ = flush_read(ring, read);
                    }
                    self.stats_quarantined = true;
                    self.invalidate_statistics();
                    return Err(err);
                }
            };
            let kind = words[0];
            if kind < u64::BITS {
                self.stats_seen_tags |= 1u64 << kind;
            }
            if kind == 0x16 {
                self.recovery_started_ns.get_or_insert(host_ns);
                self.last_statistics = Some(words);
                self.recovery_statistics = self.recovery_statistics.wrapping_add(1);
                self.invalidate_statistics();
                dev_warn!(dev, "M4 firmware recovery statistics: {:08x?}\n", words);
            } else {
                self.stats_events = self.stats_events.wrapping_add(1);
                if kind == 0x13 {
                    let ts = u64::from(words[1]) | (u64::from(words[2]) << 32);
                    if let Some(prev) = self.stats_last_util_ticks {
                        if ts > prev {
                            self.stats_util_delta_ticks = Some(ts - prev);
                        }
                    }
                    self.stats_last_util_ticks = Some(ts);
                }
                let admitted = accept_base && self.stats_cutoff.is_none();
                if admitted {
                    self.telemetry.record(&words, host_ns, self.stats_max_age_ns);
                } else if accept_busy {
                    self.telemetry.record_busy(&words);
                }
            }
            read = (read + 1) % RING_SLOTS;
            drained = true;
        }
        flush_read(ring, read)?;
        if self.stats_cutoff == Some(read) {
            self.stats_cutoff = None;
        }
        if !self.stats_suspended {
            self.stats_discard = false;
        }
        Ok(())
    }
}
