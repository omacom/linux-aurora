// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! Device-wide references to render free lists. Two physical pairs bound to
//! one logical context share one registration and one final release witness.
//! The device mutex serializes every transition and descriptor-table access.

use crate::g17::{
    channel::Rings,
    freelist::{Lease, Owner, RenderPool, LINGER_NS},
    fw::{
        channels::{ControlRecord, FreeListCompletion},
        initdata::PagePoolDescriptor,
    },
    initdata::InitData,
    object::KernelObject,
};
use core::sync::atomic::{fence, AtomicU64, Ordering};
use kernel::prelude::*;

const POOLS: usize = 256;
const FIRST_RENDER_POOL: usize = 129;

pub(super) struct Pools {
    leases: KVec<Option<Lease>>,
    /// Bit `slot - FIRST_RENDER_POOL` is set while `leases[slot]` has a pending final release.
    pending_mask: u128,
    /// Bit `slot - FIRST_RENDER_POOL` is set while `leases[slot]` awaits control-ring observation.
    awaiting_mask: u128,
    /// Bit `slot - FIRST_RENDER_POOL` is set while `leases[slot]` is lingering idle.
    lingering_mask: u128,
}

/// Undo handle for one unpublished `prepare()` call. Rollback undoes only
/// this preparation's references, preserving any sibling completions or
/// control-ring release observations that occurred while lent.
pub(super) struct Preparation {
    slot: usize,
    pub(super) generation: u64,
}

impl Pools {

    /// The firmware is stopped and every pair that named a lease is gone.
    pub(super) fn abandon_for_cold_boot(&mut self) {
        for lease in self.leases.iter_mut() {
            *lease = None;
        }
    }
    pub(super) fn new() -> Result<Self> {
        let mut leases = KVec::with_capacity(POOLS, GFP_KERNEL)?;
        for _ in 0..POOLS {
            leases.push(None, GFP_KERNEL)?;
        }
        Ok(Self {
            leases,
            pending_mask: 0,
            awaiting_mask: 0,
            lingering_mask: 0,
        })
    }

    fn sync_masks(&mut self, slot: usize) {
        let Some(offset) = slot.checked_sub(FIRST_RENDER_POOL) else {
            return;
        };
        let bit = 1u128 << offset;
        let (pending, awaiting, lingering) = match self.leases[slot].as_ref() {
            Some(lease) => (
                lease.pending_release().is_some(),
                lease.awaits_release(),
                lease.lingering().is_some(),
            ),
            None => (false, false, false),
        };
        if pending {
            self.pending_mask |= bit;
        } else {
            self.pending_mask &= !bit;
        }
        if awaiting {
            self.awaiting_mask |= bit;
        } else {
            self.awaiting_mask &= !bit;
        }
        if lingering {
            self.lingering_mask |= bit;
        } else {
            self.lingering_mask &= !bit;
        }
    }

    fn slot(id: u16) -> Result<usize> {
        let slot = usize::from(id);
        if !(FIRST_RENDER_POOL..POOLS).contains(&slot) {
            return Err(EINVAL);
        }
        Ok(slot)
    }

    pub(super) fn owner(pool: &RenderPool) -> Owner {
        Owner {
            serial: pool.serial(),
            epoch: pool.epoch(),
            buffer_slot: u32::from(pool.id()),
            control_va: pool.control_va(),
            ring_va: pool.run_list_va(),
            cookie: pool.end_va(),
        }
    }

    /// The pool's registration has a consumed final release and no references:
    /// the firmware holds nothing of its backing.
    pub(super) fn idle(&self, id: u16) -> bool {
        Self::slot(id)
            .ok()
            .and_then(|slot| self.leases[slot])
            .is_some_and(|lease| lease.released())
    }

    pub(super) fn released(&self, id: u32, _control: u64) -> bool {
        self.leases
            .get(id as usize)
            .is_none_or(|lease| lease.as_ref().is_none_or(|lease| lease.released()))
    }

    /// Install both engine references before either inner queue becomes
    /// visible. Warm overlap keeps the existing generation and pool contents.
    pub(super) fn prepare(&mut self, init: &InitData, pool: &RenderPool) -> Result<Preparation> {
        // A vacated pool is re-armed by the submission path before it retries.
        if pool.vacant() {
            return Err(EAGAIN);
        }
        self.observe(init)?;
        let slot = Self::slot(pool.id())?;
        let owner = Self::owner(pool);
        let previous = self.leases[slot];
        if previous.is_some_and(|lease| lease.owner() != owner && !lease.released()) {
            return Err(EBUSY);
        }
        // Pools arrive fully populated. There is no asynchronous initial grow.
        let next = Lease::acquire(previous.as_ref(), owner)?;
        if previous.is_none_or(|lease| lease.owner() != owner) {
            self.stage(init, pool)?;
        }
        let generation = next.generation();
        self.leases[slot] = Some(next);
        self.sync_masks(slot);
        Ok(Preparation { slot, generation })
    }

    /// Warming validates the incoming owner and stages its descriptor without
    /// acquiring command references or publishing an asynchronous request.
    pub(super) fn warm(&self, init: &InitData, pool: &RenderPool) -> Result {
        if pool.vacant() {
            return Err(EAGAIN);
        }
        let previous = self.leases[Self::slot(pool.id())?];
        let owner = Self::owner(pool);
        if previous.is_some_and(|lease| lease.owner() == owner) {
            return Ok(());
        }
        if previous.is_some_and(|lease| !lease.released()) {
            return Err(EBUSY);
        }
        Lease::acquire(previous.as_ref(), owner)?;
        self.stage(init, pool)
    }

    fn stage(&self, init: &InitData, pool: &RenderPool) -> Result {
        if pool.is_m5() && crate::g17::fw::m5::pool::j813_pools() {
            // The J813's rows are the descriptor's first four words, 0x20 apart.
            // G17P silicon leaves word 3 firmware-owned on reload.
            let words = descriptor_words::<4>(init.page_pool_descriptor_table()?, pool.id())?;
            pool.repopulate()?;
            let descriptor = pool.m5_descriptor()?;
            let count = if crate::g17::fw::m5::pool::g17p_pools() { 3 } else { 4 };
            for (word, value) in words.into_iter().zip(descriptor).take(count) {
                word.store(value, Ordering::Relaxed);
            }
            fence(Ordering::SeqCst);
            return Ok(());
        }
        if pool.is_m5() {
            let words = descriptor_words::<8>(init.page_pool_descriptor_table()?, pool.id())?;
            pool.repopulate()?;
            let descriptor = pool.m5_descriptor()?;
            for (word, value) in words.into_iter().zip(descriptor) {
                word.store(value, Ordering::Relaxed);
            }
            fence(Ordering::SeqCst);
            return Ok(());
        }
        let words = descriptor_words::<4>(init.page_pool_descriptor_table()?, pool.id())?;
        pool.repopulate()?;
        let descriptor = pool
            .page_pool_state()?
            .descriptor(words[3].load(Ordering::Relaxed));
        for (word, value) in words.into_iter().zip([
            descriptor.page_list,
            descriptor.counters,
            descriptor.page_count,
            descriptor.unk_18,
        ]) {
            word.store(value, Ordering::Relaxed);
        }
        fence(Ordering::SeqCst);
        Ok(())
    }

    /// Retire preparation only after both deferred outer bodies and their
    /// inner commands exist, before publishing either outer producer.
    pub(super) fn activate(&mut self, id: u16, generation: u64) -> Result {
        let slot = Self::slot(id)?;
        let lease = self.leases[slot].as_mut().ok_or(EIO)?;
        if lease.generation() != generation {
            return Err(EIO);
        }
        let result = lease.retire_prepare();
        self.sync_masks(slot);
        result
    }

    /// Rolls back one unpublished preparation without disturbing sibling
    /// completions or release observations that occurred while it was lent.
    /// Returns whether a final release is now pending on this pool.
    pub(super) fn rollback(&mut self, preparation: Preparation) -> Result<bool> {
        let slot = preparation.slot;
        let lease = self.leases[slot].as_mut().ok_or(EIO)?;
        if lease.generation() != preparation.generation {
            return Err(EIO);
        }
        let pending = lease.cancel_prepare()?.is_some();
        self.sync_masks(slot);
        Ok(pending)
    }

    /// Preflight a paired retirement before QoS or PB reference accounting.
    pub(super) fn completed(&self, id: u16, generation: u64, linger: bool) -> Result<Lease> {
        let mut next = self.leases[Self::slot(id)?].ok_or(EIO)?;
        if next.generation() != generation {
            return Err(EIO);
        }
        next.complete_render(linger)?;
        Ok(next)
    }

    /// The matching completed() result and other accounting preflights were
    /// accepted under the same device mutex, so this assignment cannot fail.
    pub(super) fn commit_completed(&mut self, id: u16, next: Lease) {
        let slot = usize::from(id);
        self.leases[slot] = Some(next);
        self.sync_masks(slot);
    }

    /// Ends the linger of every idle registration that `keep` (an open owner
    /// still bound to the pool) does not retain or whose linger has elapsed.
    /// Returns whether a release became pending, and the next expiry delay.
    pub(super) fn expire_lingers(
        &mut self,
        now: u64,
        keep: impl Fn(&Owner) -> bool,
    ) -> (bool, Option<u64>) {
        let mut ended = false;
        let mut next: Option<u64> = None;
        let mut mask = self.lingering_mask;
        while mask != 0 {
            let offset = mask.trailing_zeros() as usize;
            mask &= mask - 1;
            let slot = FIRST_RENDER_POOL + offset;
            let Some(lease) = self.leases[slot].as_mut() else {
                self.sync_masks(slot);
                continue;
            };
            let Some(since) = lease.lingering() else {
                self.sync_masks(slot);
                continue;
            };
            let age = now.saturating_sub(since);
            if age >= LINGER_NS || !keep(&lease.owner()) {
                lease.end_linger();
                self.sync_masks(slot);
                ended = true;
            } else {
                let delay = LINGER_NS - age;
                next = Some(next.map_or(delay, |next| next.min(delay)));
            }
        }
        (ended, next)
    }

    pub(super) fn pending(&self) -> bool {
        self.pending_mask != 0
    }

    pub(super) fn complete_grow(&mut self, event: FreeListCompletion) -> Result {
        let id = u16::try_from(event.buffer_slot).map_err(|_| EINVAL)?;
        let slot = Self::slot(id)?;
        let lease = self.leases[slot].as_mut().ok_or(EIO)?;
        let result = lease.complete_grow(event);
        self.sync_masks(slot);
        result
    }

    pub(super) fn observe(&mut self, init: &InitData) -> Result {
        // Every render publication observes: with no release in flight there is nothing to
        // witness, and no reason to read the control ring's cursors from shared memory.
        let mut mask = self.awaiting_mask;
        if mask == 0 {
            return Ok(());
        }
        fence(Ordering::Acquire);
        let consumer = init.control_consumer()?.load(Ordering::Relaxed);
        let producer = init.control_producer()?.load(Ordering::Relaxed);
        while mask != 0 {
            let offset = mask.trailing_zeros() as usize;
            mask &= mask - 1;
            let slot = FIRST_RENDER_POOL + offset;
            if let Some(lease) = self.leases[slot].as_mut() {
                let result = lease.observe_releases(consumer, producer);
                self.sync_masks(slot);
                result?;
            } else {
                self.sync_masks(slot);
            }
        }
        Ok(())
    }

    /// Store the release witness immediately after the ring producer. A failed
    /// mailbox announcement must never cause the same release to be replayed.
    pub(super) fn publish_releases(
        &mut self,
        init: &InitData,
        mut announce: impl FnMut() -> Result,
    ) -> Result {
        let mut mask = self.pending_mask;
        while mask != 0 {
            let offset = mask.trailing_zeros() as usize;
            mask &= mask - 1;
            let slot = FIRST_RENDER_POOL + offset;
            let Some(release) = self.leases[slot]
                .as_ref()
                .and_then(|lease| lease.pending_release())
            else {
                self.sync_masks(slot);
                continue;
            };
            let cursor = Rings::publish_control(init, &ControlRecord::FreeListRelease(release))?;
            if let Some(lease) = self.leases[slot].as_mut() {
                let result = lease.mark_release_sent(cursor);
                self.sync_masks(slot);
                result?;
            }
            fence(Ordering::SeqCst);
            announce()?;
        }
        self.observe(init)
    }

    /// A detached pool may capture firmware counters only after its last pair
    /// stopped using this registration. Callers check all retained pair owners.
    pub(super) fn save(&self, init: &InitData, pool: &RenderPool) -> Result {
        if pool.is_m5() && crate::g17::fw::m5::pool::j813_pools() {
            let words = descriptor_words::<4>(init.page_pool_descriptor_table()?, pool.id())?;
            fence(Ordering::Acquire);
            // The row carries only the first four words; the rest are the pool's own.
            let mut descriptor = pool.m5_descriptor()?;
            for (value, word) in descriptor.iter_mut().zip(words) {
                *value = word.load(Ordering::Relaxed);
            }
            return pool.store_m5_descriptor(descriptor);
        }
        if pool.is_m5() {
            let words = descriptor_words::<8>(init.page_pool_descriptor_table()?, pool.id())?;
            fence(Ordering::Acquire);
            return pool.store_m5_descriptor(words.map(|word| word.load(Ordering::Relaxed)));
        }
        let state = pool.page_pool_state()?;
        let words = descriptor_words::<4>(init.page_pool_descriptor_table()?, pool.id())?;
        fence(Ordering::Acquire);
        let descriptor = PagePoolDescriptor {
            page_list: words[0].load(Ordering::Relaxed),
            counters: words[1].load(Ordering::Relaxed),
            page_count: words[2].load(Ordering::Relaxed),
            unk_18: words[3].load(Ordering::Relaxed),
        };
        if descriptor.page_list != state.descriptor(descriptor.unk_18).page_list {
            return Err(EIO);
        }
        pool.store_page_pool_state(state.updated(&descriptor))
    }
}

/// The `N` descriptor words of pool `id`: four on G17P, eight on M5.
fn descriptor_words<const N: usize>(table: &KernelObject, id: u16) -> Result<[&AtomicU64; N]> {
    let offset = Pools::slot(id)? * N * size_of::<u64>();
    // Check the full row before constructing the infallible array of views.
    table.pointer(offset, N * size_of::<u64>())?;
    Ok(core::array::from_fn(|i| table.dword(offset + i * 8).unwrap()))
}

impl Pools {
    pub(super) fn write_capacity(&self, f: &mut kernel::fmt::Formatter<'_>) -> kernel::fmt::Result {
        writeln!(f, "render_pool_leases used={} total={} retained={}",
                 self.leases.iter().flatten().filter(|lease| !lease.released()).count(),
                 POOLS - FIRST_RENDER_POOL, self.leases.iter().flatten().count())
    }
}
