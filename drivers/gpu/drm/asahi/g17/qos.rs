// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! Shared QoS publication and exact-completion accounting for every engine.
//!
//! The port's QoS lock serializes this host state. Publishing identity
//! precedes submitted counters; retiring a final owner clears only its two row
//! bytes. Cancellation balances host references without rewinding shared counts.

use super::fw::{
    qos as fw,
    queue::{DataMaster, Policy},
};
use crate::hw::t8140::qos as cfg;
use core::{
    mem::offset_of,
    sync::atomic::{fence, AtomicU32, AtomicU64, AtomicU8, Ordering},
};
use kernel::prelude::*;

const _: () = {
    assert!(fw::QUEUES <= 128);
    assert!(DataMaster::Tiling as usize == crate::usage::Engine::Vertex as usize);
    assert!(DataMaster::Fragment as usize == crate::usage::Engine::Fragment as usize);
    assert!(DataMaster::Compute as usize == crate::usage::Engine::Compute as usize);
};

/// Atomic views retain the allocation borrow and never borrow firmware words
/// as ordinary mutable memory. The arrays are disjoint apart from the explicit
/// data-master time/count indexing in `times_and_counts`.
pub(crate) struct View<'a> {
    rows: &'a [[AtomicU8; 8]; fw::QUEUES],
    queue_submitted: &'a [AtomicU32; fw::QUEUES],
    owner_submitted: &'a [AtomicU32; fw::QUEUES],
    scheduler: &'a [AtomicU64; fw::QUEUES],
    share: &'a [AtomicU32; fw::QUEUES],
    intervals: &'a AtomicU64,
    times_and_counts: &'a [AtomicU64; 7],
}
impl<'a> View<'a> {
    /// # Safety
    ///
    /// `ptr` must span a complete QoS table that stays mapped for `'a`.
    pub(crate) unsafe fn from_raw(ptr: *mut u8) -> Result<Self> {
        if ptr as usize & 7 != 0 {
            return Err(EINVAL);
        }
        // SAFETY: pointer spans the complete layout, whose asserted offsets
        // and size bound every array below. Integer atomics have their integer
        // representation and alignment. The caller keeps every shared
        // reference alive; accesses use each field's fixed width.
        Ok(unsafe {
            Self {
                rows: &*ptr.add(offset_of!(fw::Qos, rows)).cast(),
                queue_submitted: &*ptr.add(offset_of!(fw::Qos, queue_submitted)).cast(),
                owner_submitted: &*ptr.add(offset_of!(fw::Qos, owner_submitted)).cast(),
                scheduler: &*ptr.add(offset_of!(fw::Qos, scheduler)).cast(),
                share: &*ptr.add(offset_of!(fw::Qos, share)).cast(),
                intervals: &*ptr.add(offset_of!(fw::Qos, intervals)).cast(),
                times_and_counts: &*ptr.add(offset_of!(fw::Qos, busy_start)).cast(),
            }
        })
    }
    fn row(&self, qid: usize) -> [u8; 8] {
        core::array::from_fn(|index| self.rows[qid][index].load(Ordering::Relaxed))
    }
}

#[derive(Clone, Copy, Debug)]
pub(crate) struct Owner {
    pub(crate) qid: u8,
    pub(crate) qos: u8,
    pub(crate) data_master: u8,
}
impl Owner {
    fn indices(self) -> Result<(usize, usize, usize)> {
        let (qid, qos, dm) = (
            usize::from(self.qid),
            usize::from(self.qos),
            usize::from(self.data_master),
        );
        if qid >= fw::QUEUES || qos >= fw::QUEUES || dm >= fw::DATA_MASTERS {
            return Err(EINVAL);
        }
        Ok((qid, qos, dm))
    }
}

/// Retained until completion, or cancellation before the producer is exposed.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Publication {
    pub(crate) record: [u8; 8],
    owner: Owner,
    dm_submitted: u64,
}

pub(crate) struct Accounting {
    in_flight: [u32; fw::QUEUES],
    dm_in_flight: [u64; fw::DATA_MASTERS],
    dm_by_qid: [u8; fw::QUEUES],
    /// Bitmask of QIDs with `in_flight[qid] > 0`.
    active_qids: u128,
    /// Monotonic start timestamp (ns) of each active QID's oldest unretired command,
    /// advanced when a command completes with more work still in flight on that QID.
    qid_since_ns: [u64; fw::QUEUES],
    /// The table's rows and counts as last stored, indexed as in [`View`]. Only the host
    /// writes them, so a publication counts on from these instead of reading them back.
    rows: [[u8; 8]; fw::QUEUES],
    queue_submitted: [u32; fw::QUEUES],
    owner_submitted: [u32; fw::QUEUES],
    intervals: u64,
    times_and_counts: [u64; 7],
}
impl Accounting {
    pub(crate) const fn new() -> Self {
        Self {
            in_flight: [0; fw::QUEUES],
            dm_in_flight: [0; fw::DATA_MASTERS],
            dm_by_qid: [0; fw::QUEUES],
            active_qids: 0,
            qid_since_ns: [0; fw::QUEUES],
            rows: [[0; 8]; fw::QUEUES],
            queue_submitted: [0; fw::QUEUES],
            owner_submitted: [0; fw::QUEUES],
            intervals: 0,
            times_and_counts: [0; 7],
        }
    }

    /// Called under the device publication lock immediately before exposing
    /// the work record. The clock is sampled only when its engine becomes busy,
    /// and `now_ns` only when the queue becomes active.
    /// The row's class and the owner's share come from the owner's `policy`.
    pub(crate) fn publish(
        &mut self,
        view: &View<'_>,
        owner: Owner,
        scheduler: u64,
        policy: Policy,
        clock: impl FnOnce() -> (u64, u64),
        now_ns: impl FnOnce() -> u64,
    ) -> Result<Publication> {
        let [publication] = self.publish_owners(view, [owner], scheduler, policy, clock, now_ns)?;
        Ok(publication)
    }

    /// Publishes the owners of one command's queues, in order, with the same
    /// firmware-visible values as one `publish` per owner. The owners use
    /// distinct queues and data masters. Every check precedes the first store,
    /// so a refusal changes nothing. The rows and counts come from the host's
    /// copy: nothing is read back from the uncached table.
    pub(crate) fn publish_owners<const N: usize>(
        &mut self,
        view: &View<'_>,
        owners: [Owner; N],
        scheduler: u64,
        policy: Policy,
        clock: impl FnOnce() -> (u64, u64),
        now_ns: impl FnOnce() -> u64,
    ) -> Result<[Publication; N]> {
        if scheduler == 0 {
            return Err(EINVAL);
        }
        let mut indices = [(0, 0, 0); N];
        for (index, owner) in owners.iter().enumerate() {
            indices[index] = owner.indices()?;
            let (qid, _, dm) = indices[index];
            if indices[..index]
                .iter()
                .any(|&(other_qid, _, other_dm)| other_qid == qid || other_dm == dm)
            {
                return Err(EINVAL);
            }
            self.in_flight[qid].checked_add(1).ok_or(EOVERFLOW)?;
            self.dm_in_flight[dm].checked_add(1).ok_or(EOVERFLOW)?;
        }
        let rows = indices.map(|(qid, _, _)| self.rows[qid]);
        let queue_submitted = indices.map(|(qid, _, _)| self.queue_submitted[qid]);
        let owner_submitted = indices.map(|(_, qos, _)| self.owner_submitted[qos]);
        let dm_submitted = indices.map(|(_, _, dm)| self.times_and_counts[3 + dm]);
        let starts_busy = indices.map(|(_, _, dm)| self.dm_in_flight[dm] == 0);
        let busy = starts_busy.iter().any(|&starts| starts);
        let intervals = if busy { self.intervals } else { 0 };
        for (index, owner) in owners.iter().enumerate() {
            let (qid, _, _) = indices[index];
            if self.in_flight[qid] != 0
                && (rows[index][0] != owner.qos || self.dm_by_qid[qid] != owner.data_master)
            {
                return Err(EBUSY);
            }
        }
        let time = if busy {
            let (counter, frequency) = clock();
            time_from_host(counter, frequency)?
        } else {
            0
        };
        let class = policy.qos_class();
        let mut first = false;
        for (index, owner) in owners.iter().enumerate() {
            let (qid, qos, _) = indices[index];
            view.rows[qid][0].store(owner.qos, Ordering::Relaxed);
            view.rows[qid][1].store(class, Ordering::Relaxed);
            self.rows[qid][..2].copy_from_slice(&[owner.qos, class]);
            view.scheduler[qos].store(scheduler, Ordering::Relaxed);
            view.share[qos].store(policy.qos_share(), Ordering::Relaxed);
            first |= self.in_flight[qid] == 0;
        }
        if first {
            fence(Ordering::SeqCst);
        }
        let now_ns = if first { now_ns().max(1) } else { 0 };
        let mut publications = [Publication {
            record: [0; 8],
            owner: owners[0],
            dm_submitted: 0,
        }; N];
        let mut intervals = intervals;
        for (index, owner) in owners.iter().enumerate() {
            let (qid, qos, dm) = indices[index];
            let queued = queue_submitted[index].wrapping_add(1);
            view.queue_submitted[qid].store(queued, Ordering::Relaxed);
            self.queue_submitted[qid] = queued;
            // Owners of one logical queue share their submission count.
            let earlier = indices[..index].iter().filter(|&&(_, other, _)| other == qos).count();
            let owned = owner_submitted[index].wrapping_add(earlier as u32 + 1);
            view.owner_submitted[qos].store(owned, Ordering::Relaxed);
            self.owner_submitted[qos] = owned;
            if starts_busy[index] {
                view.times_and_counts[dm].store(time, Ordering::Relaxed);
                self.times_and_counts[dm] = time;
            }
            let submitted = dm_submitted[index].wrapping_add(1);
            view.times_and_counts[3 + dm].store(submitted, Ordering::Relaxed);
            self.times_and_counts[3 + dm] = submitted;
            if starts_busy[index] {
                intervals = intervals.wrapping_add(1);
                view.intervals.store(intervals, Ordering::Relaxed);
                self.intervals = intervals;
            }
            let mut record = rows[index];
            record[0] = owner.qos;
            record[1] = class;
            if self.in_flight[qid] == 0 {
                self.qid_since_ns[qid] = now_ns;
                self.active_qids |= 1u128 << qid;
            }
            self.in_flight[qid] += 1;
            self.dm_in_flight[dm] += 1;
            self.dm_by_qid[qid] = owner.data_master;
            publications[index] = Publication {
                record,
                owner: *owner,
                dm_submitted: submitted,
            };
        }
        fence(Ordering::SeqCst);
        Ok(publications)
    }

    /// A possibly exposed producer must retain its reference until completion.
    /// A newer submission on the same engine makes an old ticket uncancellable.
    pub(crate) fn cancel(&mut self, view: &View<'_>, ticket: Publication) -> Result {
        let (qid, _, dm) = ticket.owner.indices()?;
        if self.in_flight[qid] == 0
            || self.dm_in_flight[dm] == 0
            || view.row(qid) != ticket.record
            || view.times_and_counts[3 + dm].load(Ordering::Relaxed) != ticket.dm_submitted
        {
            return Err(EIO);
        }
        self.complete_inner(view, &[ticket.owner], || 0, true)
    }

    /// Clears the scheduler and share rows of the QoS IDs in `ids`, which no context holds: a
    /// released context's row otherwise keeps naming its scheduler page, which the pool may
    /// already have given to another process's context. Rows of IDs with work in flight are
    /// left alone and returned, for a later call once that work completed.
    pub(crate) fn forget(&self, view: &View<'_>, ids: u128) -> u128 {
        let mut left = 0;
        for qos in 0..fw::QUEUES.min(128) {
            if ids & (1u128 << qos) == 0 {
                continue;
            }
            if self.in_flight.iter().zip(self.rows.iter())
                .any(|(&count, row)| count != 0 && usize::from(row[0]) == qos)
            {
                left |= 1u128 << qos;
                continue;
            }
            view.scheduler[qos].store(0, Ordering::Relaxed);
            view.share[qos].store(0, Ordering::Relaxed);
        }
        fence(Ordering::SeqCst);
        left
    }

    /// Preflights the entire set before clearing any final row. QID membership,
    /// scheduler mappings and monotonically increasing counts remain intact.
    pub(crate) fn complete(
        &mut self,
        view: &View<'_>,
        owners: &[Owner],
        now_ns: impl FnOnce() -> u64,
    ) -> Result {
        self.complete_inner(view, owners, now_ns, false)
    }

    fn complete_inner(
        &mut self,
        view: &View<'_>,
        owners: &[Owner],
        now_ns: impl FnOnce() -> u64,
        cancelled: bool,
    ) -> Result {
        let mut completed = [0u64; fw::DATA_MASTERS];
        for (index, owner) in owners.iter().copied().enumerate() {
            let (qid, _, dm) = owner.indices()?;
            if owners[..index].iter().any(|other| other.qid == owner.qid) {
                return Err(EINVAL);
            }
            if self.in_flight[qid] == 0
                || self.rows[qid][0] != owner.qos
                || self.dm_by_qid[qid] != owner.data_master
            {
                return Err(EIO);
            }
            completed[dm] += 1;
        }
        for (dm, count) in completed.iter().enumerate() {
            if *count > self.dm_in_flight[dm] {
                return Err(EIO);
            }
        }
        for owner in owners {
            let qid = usize::from(owner.qid);
            if self.in_flight[qid] == 1 {
                view.rows[qid][0].store(0xff, Ordering::Relaxed);
                view.rows[qid][1].store(0, Ordering::Relaxed);
                self.rows[qid][..2].copy_from_slice(&[0xff, 0]);
            }
        }
        let mut now_ns = Some(now_ns);
        let mut sampled_now = 0u64;
        for owner in owners {
            let qid = usize::from(owner.qid);
            self.in_flight[qid] -= 1;
            if self.in_flight[qid] == 0 {
                self.qid_since_ns[qid] = 0;
                self.active_qids &= !(1u128 << qid);
            } else if !cancelled {
                if let Some(sample) = now_ns.take() {
                    sampled_now = sample().max(1);
                }
                self.qid_since_ns[qid] = sampled_now;
            }
        }
        for (dm, count) in completed.iter().enumerate() {
            self.dm_in_flight[dm] -= count;
        }
        fence(Ordering::SeqCst);
        Ok(())
    }

    /// Oldest unretired command timestamp (monotonic ns) per engine
    /// (vertex, fragment, compute), or 0 when that engine has none in flight.
    pub(crate) fn oldest_in_flight(&self) -> [u64; crate::usage::NUM_ENGINES] {
        let mut oldest = [0u64; crate::usage::NUM_ENGINES];
        let mut mask = self.active_qids;
        while mask != 0 {
            let qid = mask.trailing_zeros() as usize;
            mask &= mask - 1;
            let dm = usize::from(self.dm_by_qid[qid]);
            let since = self.qid_since_ns[qid];
            if dm < oldest.len() && since != 0 && (oldest[dm] == 0 || since < oldest[dm]) {
                oldest[dm] = since;
            }
        }
        oldest
    }

    /// Oldest unretired command timestamp across all engines, or 0 if idle.
    pub(crate) fn oldest_in_flight_any(&self) -> u64 {
        self.oldest_in_flight()
            .into_iter()
            .filter(|&since| since != 0)
            .min()
            .unwrap_or(0)
    }
}

/// Firmware accounting uses a 24 MHz domain independent of host timer speed.
pub(crate) fn time_from_host(counter: u64, frequency: u64) -> Result<u64> {
    if frequency == 0 || frequency > u64::from(u32::MAX) {
        return Err(EINVAL);
    }
    let whole = (counter / frequency)
        .checked_mul(cfg::CLOCK_HZ)
        .ok_or(EOVERFLOW)?;
    let fraction = (counter % frequency) * cfg::CLOCK_HZ / frequency;
    whole.checked_add(fraction).ok_or(EOVERFLOW)
}

pub(crate) fn clock() -> (u64, u64) {
    let counter: u64;
    let frequency: u64;
    // SAFETY: Both timer registers are readable at EL1 and have no memory effects.
    unsafe {
        core::arch::asm!("mrs {counter}, CNTPCT_EL0", "mrs {frequency}, CNTFRQ_EL0",
        counter=out(reg)counter, frequency=out(reg)frequency, options(nomem,nostack,preserves_flags));
    }
    (counter, frequency)
}

#[kunit_tests(asahi_g17_qos_lazy_clock)]
mod tests {
    use super::*;

    fn zeroed_qos() -> KBox<fw::Qos> {
        let mut table = KBox::<fw::Qos>::new_uninit(GFP_KERNEL).unwrap();
        // SAFETY: `fw::Qos` implements `Zeroable` and all-zero bytes are valid.
        unsafe { core::ptr::write_bytes(table.as_mut_ptr(), 0, 1) };
        // SAFETY: `table` was zero-initialized above.
        unsafe { table.assume_init() }
    }

    #[test]
    fn samples_now_ns_only_when_queue_transitions_or_stays_active() {
        let mut table = zeroed_qos();
        // SAFETY: `table` owns a complete aligned `fw::Qos` for the lifetime of `view`.
        let view = unsafe { View::from_raw((&mut *table as *mut fw::Qos).cast()) }.unwrap();
        let mut acc = KBox::new(Accounting::new(), GFP_KERNEL).unwrap();
        let owner = Owner { qid: 3, qos: 5, data_master: 2 };

        let mut clock_calls = 0usize;
        let mut now_calls = 0usize;
        let first = acc
            .publish(
                &view,
                owner,
                0x1000,
                Policy::new(1, 0, 20, 8192),
                || {
                    clock_calls += 1;
                    (24, 24)
                },
                || {
                    now_calls += 1;
                    100
                },
            )
            .unwrap();
        assert_eq!(clock_calls, 1);
        assert_eq!(now_calls, 1);
        assert_eq!(acc.oldest_in_flight_any(), 100);

        // Steady-state publish on an active queue must skip both clock and now_ns.
        let _second = acc
            .publish(
                &view,
                owner,
                0x1000,
                Policy::new(1, 0, 20, 8192),
                || {
                    clock_calls += 1;
                    (48, 24)
                },
                || {
                    now_calls += 1;
                    200
                },
            )
            .unwrap();
        assert_eq!(clock_calls, 1);
        assert_eq!(now_calls, 1);
        assert_eq!(acc.oldest_in_flight_any(), 100);

        // Completing while another kick remains in flight advances oldest_in_flight.
        acc.complete(&view, &[owner], || {
            now_calls += 1;
            300
        })
        .unwrap();
        assert_eq!(now_calls, 2);
        assert_eq!(acc.oldest_in_flight_any(), 300);

        // Final completion draining to idle must skip now_ns.
        acc.complete(&view, &[owner], || {
            now_calls += 1;
            400
        })
        .unwrap();
        assert_eq!(now_calls, 2);
        assert_eq!(acc.oldest_in_flight_any(), 0);
        let _ = first;
    }

    #[test]
    fn pair_publish_and_complete_sample_now_ns_at_most_once() {
        let mut table = zeroed_qos();
        // SAFETY: `table` owns a complete aligned `fw::Qos` for the lifetime of `view`.
        let view = unsafe { View::from_raw((&mut *table as *mut fw::Qos).cast()) }.unwrap();
        let mut acc = KBox::new(Accounting::new(), GFP_KERNEL).unwrap();
        let owners = [
            Owner { qid: 1, qos: 2, data_master: 1 },
            Owner { qid: 2, qos: 2, data_master: 0 },
        ];

        let mut now_calls = 0usize;
        acc.publish_owners(
            &view,
            owners,
            0x2000,
            Policy::new(1, 0, 20, 8192),
            || (24, 24),
            || {
                now_calls += 1;
                500
            },
        )
        .unwrap();
        assert_eq!(now_calls, 1);

        acc.publish_owners(
            &view,
            owners,
            0x2000,
            Policy::new(1, 0, 20, 8192),
            || (48, 24),
            || {
                now_calls += 1;
                600
            },
        )
        .unwrap();
        assert_eq!(now_calls, 1);

        acc.complete(&view, &owners, || {
            now_calls += 1;
            700
        })
        .unwrap();
        assert_eq!(now_calls, 2);
        assert_eq!(acc.oldest_in_flight()[0], 700);
        assert_eq!(acc.oldest_in_flight()[1], 700);

        acc.complete(&view, &owners, || {
            now_calls += 1;
            800
        })
        .unwrap();
        assert_eq!(now_calls, 2);
        assert_eq!(acc.oldest_in_flight_any(), 0);
    }
}
