// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! Physical kick-ring backing, queue identities and entry publication.
//!
//! The device mutex serializes identities and publication. Installed identities
//! and their ring backing stay owned until both firmware processors stop;
//! command completion alone does not detach a hardware queue.

use core::{
    mem::ManuallyDrop,
    sync::atomic::{fence, Ordering},
};
use kernel::{
    new_mutex,
    prelude::*,
    sync::{Arc, Mutex},
};

use super::{
    fw::{kick::*, queue::DataMaster},
    object::{Allocator, CpuMap, KernelObject},
};
use crate::{mem, mmu};

pub(super) const QID_COUNT: usize = QID_MAX as usize + 1;

/// Render identities that must stay reachable for `queues` logical queues:
/// one tiling/fragment pair each, plus the two bootstrap reservations.
///
/// Installed identities never change engine before processor stop, so a
/// compute channel permanently narrows what render can still install. Compute
/// may take a free QID only while every open logical queue, and
/// [`RENDER_HEADROOM`] queues opened later, can still install a dedicated
/// pair; logical-queue admission refuses a queue whose pair no longer fits.
pub(super) const fn render_reserve(queues: usize) -> usize {
    let queues = queues + RENDER_HEADROOM;
    let max = crate::mmu::MAX_EXECUTION_CONTEXTS as usize;
    2 * if queues < max { queues } else { max } + 2
}
/// Logical queues that may still open after compute growth without losing a
/// dedicated render pair.
const RENDER_HEADROOM: usize = 24;
/// The render reserve with every execution context open.
const FULL_RENDER_RESERVE: usize = render_reserve(crate::mmu::MAX_EXECUTION_CONTEXTS as usize);
/// Compute channels that stay reachable with every execution context open.
#[cfg(CONFIG_KUNIT = "y")]
pub(super) const COMPUTE_FLOOR: usize = QID_COUNT - FULL_RENDER_RESERVE;
/// Upper bound on distinct physical compute channels named by one kick.
pub(super) const COMPUTE_CHANNELS: usize = QID_COUNT;
/// Maximum logical queues after firmware-owned QIDs are excluded.
pub(super) const fn queue_limit(floor: usize) -> u32 {
    ((FULL_RENDER_RESERVE - 2 - floor) / 2) as u32
}

const _: () = {
    assert!(queue_limit(0) == crate::mmu::MAX_EXECUTION_CONTEXTS);
    // Compute keeps this many channels even with every execution context open.
    assert!(QID_COUNT - FULL_RENDER_RESERVE >= 4);
    // Future queue headroom caps at one pair per execution context; compute
    // reservation still protects current pair demand (including live siblings
    // and teardown-held released pairs) above that cap.
    assert!(FULL_RENDER_RESERVE == 2 * crate::mmu::MAX_EXECUTION_CONTEXTS as usize + 2);
};

/// Stable physical-channel identity. The owner must not be reused within a
/// device lifetime, including after an unpublished allocation is cancelled.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub(crate) struct Id {
    qid: u8,
    owner: u64,
    engine: DataMaster,
}

impl Id {
    pub(crate) fn qid(self) -> u8 {
        self.qid
    }
    pub(crate) fn engine(self) -> DataMaster {
        self.engine
    }
}

#[derive(Copy, Clone)]
struct Identity {
    id: Id,
    published: bool,
}

/// One shared namespace for tiling, fragment and compute queues.
pub(crate) struct QueueIds {
    entries: [Option<Identity>; QID_COUNT],
    initial_render: [Option<Id>; 2],
    leased: usize,
    /// First QID the host may use ([`crate::g17::fw::Variant::qid_floor`]).
    floor: usize,
    /// Floor at probe; restored by [`Self::reset_to_probe`].
    probe_floor: usize,
}

impl QueueIds {
    pub(crate) fn new(floor: usize) -> impl Init<Self, Error> {
        let probe_floor = floor;
        kernel::try_init!(Self {
            entries <- pin_init::init_array_from_fn(|_| None),
            initial_render: [None; 2],
            leased: 0,
            // The reserve must keep render capacity above the floor.
            floor: if probe_floor < FULL_RENDER_RESERVE { probe_floor } else { return Err(EINVAL) },
            probe_floor,
        })
    }

    /// Keep the initial render reservations until another engine needs their
    /// capacity. No graph receives these tokens, so an unpublished reservation
    /// can be replaced without changing an installed physical channel.
    /// Release every identity, then take the same bootstrap reservations as
    /// [`QueueIds::new`] followed by [`Self::reserve_initial_render`].
    pub(crate) fn reset_to_probe(&mut self) -> Result {
        for slot in self.entries.iter_mut() {
            *slot = None;
        }
        self.initial_render = [None; 2];
        self.leased = 0;
        self.floor = self.probe_floor;
        self.reserve_initial_render()
    }

    pub(crate) fn reserve_initial_render(&mut self) -> Result {
        if self.leased != 0 {
            return Err(EINVAL);
        }
        for (qid, engine) in [DataMaster::Tiling, DataMaster::Fragment]
            .into_iter()
            .enumerate()
        {
            let id = self.reserve(qid as u64 + 1, engine, Some(qid as u8))?;
            self.initial_render[qid] = Some(id);
        }
        Ok(())
    }

    /// Reuses only an exact owner/engine match. Preferred placement is for
    /// bootstrapping; it does not reserve a partition for an engine.
    pub(crate) fn reserve(
        &mut self,
        owner: u64,
        engine: DataMaster,
        preferred: Option<u8>,
    ) -> Result<Id> {
        self.reserve_for(owner, engine, preferred, queue_limit(self.floor) as usize)
    }

    fn render_ids(&self) -> usize {
        self.entries
            .iter()
            .flatten()
            .filter(|entry| matches!(entry.id.engine, DataMaster::Tiling | DataMaster::Fragment))
            .count()
    }

    /// Total dedicated render pairs the QID table can hold beside the
    /// bootstrap reservations and installed compute channels.
    pub(crate) fn render_pair_capacity(&self) -> usize {
        (self.render_ids() + (QID_COUNT - self.floor - self.leased))
            .saturating_sub(2)
            / 2
    }

    /// Whether `queues` open logical queues can each still install a dedicated
    /// render pair, beside the bootstrap reservations and installed compute.
    pub(crate) fn render_fits(&self, queues: usize) -> bool {
        self.render_pair_capacity() >= queues
    }

    /// Whether a render pair not yet built can still reserve both of its identities.
    pub(crate) fn render_pair_fits(&self) -> bool {
        QID_COUNT - self.floor - self.leased >= 2
    }

    /// Whether a fresh compute identity fits beside the render reserve of
    /// `queues` open logical queues, without reserving it.
    pub(crate) fn compute_fits(&self, queues: usize) -> bool {
        self.compute_fits_with_reclaim(queues, 0)
    }

    /// Whether a fresh compute identity fits once `reclaim_render_ids`
    /// unpublished render identities are cancelled first.
    pub(crate) fn compute_fits_with_reclaim(
        &self,
        queues: usize,
        reclaim_render_ids: usize,
    ) -> bool {
        let initial = self.leased == QID_COUNT - self.floor
            && self.initial_render.iter().flatten().any(|id| self.can_cancel_unpublished(*id));
        self.compute_room(queues, usize::from(initial).max(reclaim_render_ids))
    }

    fn compute_room(&self, pairs: usize, replacement: usize) -> bool {
        // Existing render identities already satisfy this reservation. Counting
        // them twice can refuse compute even while physical QIDs remain free.
        // Replacing an initial reservation consumes one render identity.
        // Include that transition when protecting render's minimum, and
        // count the replacement as available compute capacity.
        //
        // Cap future queue headroom at `FULL_RENDER_RESERVE - self.floor`, but
        // always protect every pair in current demand (`2 * pairs + 2`) so
        // compute cannot strand an open queue when live siblings or
        // teardown-held pairs push demand above `queue_limit(self.floor)`.
        let render = self.render_ids();
        let current = 2 * pairs + 2;
        let with_headroom = render_reserve(pairs).min(FULL_RENDER_RESERVE - self.floor);
        let reserve = current.max(with_headroom);
        QID_COUNT - self.floor - self.leased + replacement
            > reserve.saturating_sub(render.saturating_sub(replacement))
    }

    /// As [`Self::reserve`], with the compute reserve sized for `queues` open
    /// logical queues instead of every possible execution context.
    pub(crate) fn reserve_for(
        &mut self,
        owner: u64,
        engine: DataMaster,
        preferred: Option<u8>,
        queues: usize,
    ) -> Result<Id> {
        if owner == 0 {
            return Err(EINVAL);
        }
        if let Some(entry) = self
            .entries
            .iter()
            .flatten()
            .find(|entry| entry.id.owner == owner)
        {
            return if entry.id.engine == engine {
                Ok(entry.id)
            } else {
                Err(EINVAL)
            };
        }
        // The QIDs below the floor are never available to the host.
        let total = QID_COUNT - self.floor;
        let initial = if engine == DataMaster::Compute && self.leased == total {
            self.initial_render
                .iter()
                .copied()
                .enumerate()
                .find_map(|(slot, id)| {
                    id.filter(|id| self.can_cancel_unpublished(*id))
                        .map(|id| (slot, id))
                })
        } else {
            None
        };
        // Published identities always retain their original lifetime rules.
        if engine == DataMaster::Compute && !self.compute_room(queues, usize::from(initial.is_some())) {
            return Err(crate::g17::capacity::refused(crate::g17::capacity::Site::ComputeReserve));
        }
        let index = preferred
            .map(|index| usize::from(index) + self.floor)
            .filter(|index| self.entries.get(*index).is_some_and(Option::is_none))
            .or_else(|| {
                self.entries
                    .iter()
                    .skip(self.floor)
                    .position(Option::is_none)
                    .map(|index| index + self.floor)
            })
            .or_else(|| initial.map(|(_, id)| usize::from(id.qid)))
            .ok_or_else(|| crate::g17::capacity::refused(crate::g17::capacity::Site::PhysicalQids))?;
        let id = Id {
            qid: index as u8,
            owner,
            engine,
        };
        self.entries[index] = Some(Identity {
            id,
            published: false,
        });
        if let Some((slot, _)) = initial {
            self.initial_render[slot] = None;
        } else {
            self.leased += 1;
        }
        Ok(id)
    }

    /// Call after preflighting the complete installation, before any address
    /// becomes firmware-visible. A failed or partial installation retains it.
    pub(crate) fn publish(&mut self, id: Id) -> Result {
        let entry = self
            .entries
            .get_mut(usize::from(id.qid))
            .and_then(Option::as_mut)
            .ok_or(EINVAL)?;
        if entry.id != id {
            return Err(EINVAL);
        }
        entry.published = true;
        Ok(())
    }

    pub(crate) fn can_cancel_unpublished(&self, id: Id) -> bool {
        self.entries
            .get(usize::from(id.qid))
            .and_then(Option::as_ref)
            .is_some_and(|entry| entry.id == id && !entry.published)
    }

    pub(crate) fn cancel_unpublished(&mut self, id: Id) -> Result {
        let slot = self.entries.get_mut(usize::from(id.qid)).ok_or(EINVAL)?;
        match slot {
            Some(entry) if entry.id == id && !entry.published => {
                *slot = None;
                self.leased -= 1;
                Ok(())
            }
            _ => Err(EINVAL),
        }
    }

    /// Frees a physical identity, published or not, so a cold firmware boot can
    /// allocate the slot again for a new queue. Idempotent if the slot is already empty.
    pub(crate) fn release(&mut self, id: Id) -> Result {
        let index = usize::from(id.qid);
        let slot = self.entries.get_mut(index).ok_or(EINVAL)?;
        match slot {
            Some(entry) if entry.id == id => {
                *slot = None;
                self.leased = self.leased.saturating_sub(1);
                for token in &mut self.initial_render {
                    if token.is_some_and(|token| token == id) {
                        *token = None;
                    }
                }
                Ok(())
            }
            None => Ok(()),
            _ => Err(EINVAL),
        }
    }
}

#[kunit_tests(asahi_g17_qid_accounting)]
mod accounting_tests {
    use super::*;

    fn table() -> KBox<QueueIds> {
        KBox::init(QueueIds::new(0), GFP_KERNEL).unwrap()
    }

    #[test]
    fn render_identities_satisfy_the_compute_reserve() {
        let mut ids = table();
        for owner in 1..=FULL_RENDER_RESERVE as u64 {
            ids.reserve(owner, DataMaster::Tiling, None).unwrap();
        }
        for owner in FULL_RENDER_RESERVE as u64 + 1..=QID_COUNT as u64 {
            ids.reserve(owner, DataMaster::Compute, None).unwrap();
        }
        assert_eq!(ids.leased, QID_COUNT);
        assert_eq!(ids.reserve(1000, DataMaster::Compute, None), Err(ENOSPC));
        assert_eq!(ids.leased, QID_COUNT);
    }

    #[test]
    fn compute_cannot_consume_the_render_minimum() {
        let mut ids = table();
        for owner in 1..=(QID_COUNT - FULL_RENDER_RESERVE) as u64 {
            ids.reserve(owner, DataMaster::Compute, None).unwrap();
        }
        assert_eq!(ids.reserve(1000, DataMaster::Compute, None), Err(ENOSPC));
        let tiling = ids.reserve(1001, DataMaster::Tiling, None).unwrap();
        assert_eq!(ids.reserve(1000, DataMaster::Compute, None), Err(ENOSPC));
        ids.cancel_unpublished(tiling).unwrap();
        assert_eq!(ids.leased, QID_COUNT - FULL_RENDER_RESERVE);
    }

    #[test]
    fn dynamic_compute_growth_preserves_render_headroom_above_firmware_floor() {
        for floor in [0, 4, 32] {
            let mut ids = KBox::init(QueueIds::new(floor), GFP_KERNEL).unwrap();
            let queues = 2;
            let mut owner = 1;
            while ids.compute_fits(queues) {
                let id = ids.reserve_for(owner, DataMaster::Compute, None, queues).unwrap();
                assert!(usize::from(id.qid()) >= floor);
                ids.publish(id).unwrap();
                owner += 1;
            }
            assert_eq!(ids.leased, QID_COUNT - floor - render_reserve(queues));
            assert_eq!(ids.reserve_for(owner, DataMaster::Compute, None, queues), Err(ENOSPC));
            assert!(ids.render_fits(queues + RENDER_HEADROOM));
            assert!(!ids.render_fits(queues + RENDER_HEADROOM + 1));
        }
    }

    #[test]
    fn full_logical_queue_budget_keeps_compute_floor_and_excludes_firmware_ids() {
        for floor in [0, 4, 32] {
            let mut ids = KBox::init(QueueIds::new(floor), GFP_KERNEL).unwrap();
            let queues = queue_limit(floor) as usize;
            for owner in 1..=COMPUTE_FLOOR as u64 {
                let id = ids.reserve_for(owner, DataMaster::Compute, None, queues).unwrap();
                assert!(usize::from(id.qid()) >= floor);
                ids.publish(id).unwrap();
            }
            assert!(!ids.compute_fits(queues));
            assert!(ids.render_fits(queues));
            assert!(!ids.render_fits(queues + 1));
        }
    }

    #[test]
    fn initial_reservations_yield_but_published_ids_do_not() {
        let mut ids = table();
        ids.reserve_initial_render().unwrap();
        for owner in 3..=QID_COUNT as u64 {
            ids.reserve(owner, DataMaster::Tiling, None).unwrap();
        }
        let first = ids.reserve(1000, DataMaster::Compute, None).unwrap();
        let second = ids.reserve(1001, DataMaster::Compute, None).unwrap();
        assert_ne!(first.qid(), second.qid());
        assert!(ids.initial_render.iter().all(Option::is_none));
        assert_eq!(ids.leased, QID_COUNT);
        ids.publish(first).unwrap();
        assert_eq!(ids.cancel_unpublished(first), Err(EINVAL));
        assert_eq!(ids.leased, QID_COUNT);
        ids.cancel_unpublished(second).unwrap();
        assert_eq!(ids.leased, QID_COUNT - 1);
        assert_eq!(ids.cancel_unpublished(second), Err(EINVAL));
        assert_eq!(ids.leased, QID_COUNT - 1);
    }

    #[test]
    fn failed_second_render_id_returns_only_the_unpublished_first() {
        let mut ids = table();
        for owner in 1..QID_COUNT as u64 {
            let id = ids.reserve(owner, DataMaster::Tiling, None).unwrap();
            ids.publish(id).unwrap();
        }
        let first = ids.reserve(1000, DataMaster::Tiling, None).unwrap();
        assert_eq!(ids.reserve(1001, DataMaster::Fragment, None), Err(ENOSPC));
        ids.cancel_unpublished(first).unwrap();
        assert_eq!(ids.leased, QID_COUNT - 1);
        let replacement = ids.reserve(1002, DataMaster::Compute, None).unwrap();
        assert_eq!(replacement.qid(), first.qid());
        assert_ne!(replacement, first);
        assert_eq!(ids.reserve(1002, DataMaster::Compute, None), Ok(replacement));
        assert_eq!(ids.leased, QID_COUNT);
        assert_eq!(ids.reserve(1002, DataMaster::Fragment, None), Err(EINVAL));
    }

    #[test]
    fn compute_reserve_protects_sibling_demand_above_context_limit() {
        let mut ids = table();
        ids.reserve_initial_render().unwrap();
        let max = crate::mmu::MAX_EXECUTION_CONTEXTS as usize;
        // 58 open queues + 1 live sibling = 59 pairs demand (above MAX_EXECUTION_CONTEXTS).
        let demand = max + 1;
        // Install 57 first pairs + 1 sibling = 58 pairs (116 render IDs) plus 2 bootstrap IDs.
        let mut owner = 100u64;
        for _ in 0..max {
            let t = ids.reserve_for(owner, DataMaster::Tiling, None, demand).unwrap();
            ids.publish(t).unwrap();
            owner += 1;
            let f = ids.reserve_for(owner, DataMaster::Fragment, None, demand).unwrap();
            ids.publish(f).unwrap();
            owner += 1;
        }
        // Compute takes all remaining QIDs except the 2 needed for the 58th queue's first pair.
        let compute_budget = QID_COUNT - (2 * demand + 2);
        for _ in 0..compute_budget {
            let c = ids.reserve_for(owner, DataMaster::Compute, None, demand).unwrap();
            ids.publish(c).unwrap();
            owner += 1;
        }
        assert_eq!(ids.render_pair_capacity(), demand);
        assert!(!ids.compute_fits(demand));
        assert_eq!(
            ids.reserve_for(owner, DataMaster::Compute, None, demand),
            Err(ENOSPC)
        );
        // The last open queue can still install its first pair.
        assert!(ids.render_pair_fits());
        let t = ids.reserve_for(owner, DataMaster::Tiling, None, demand).unwrap();
        let f = ids
            .reserve_for(owner + 1, DataMaster::Fragment, None, demand)
            .unwrap();
        ids.publish(t).unwrap();
        ids.publish(f).unwrap();
    }
}

// Aliases drop before their backing. A compute queue is allocated low first;
// a render queue is allocated high first.
enum Backing {
    Compute {
        high: mmu::KernelMapping,
        low: KernelObject,
    },
    Render(RenderRing),
}

/// A client VM's view of a kick ring. The host writes the entries through the kernel's mapping
/// and the firmware reads them through its own; a client's GPU work only reads them, so its
/// view is read-only: a client cannot rewrite an entry after the kernel built and checked it.
const CLIENT_KICK_PROT: mmu::Prot = mmu::PROT_GPU_SHARED_RO;

/// A render ring's pages and the shared lower reservation clients alias.
struct RenderStorage {
    // The lower alias drops before its backing.
    low: mmu::KernelMapping,
    high: KernelObject,
    /// The client VM the storage was created for, or last handed to.
    vm: u64,
    /// That VM's status, which tells when its client closed it.
    status: Option<Arc<super::status::VmStatus>>,
}

impl RenderStorage {
    /// The client closed the VM this storage was created for.
    fn closed(&self) -> bool {
        self.status.as_ref().is_some_and(|status| status.client_closed())
    }
}

/// Render ring storage outlives its rings for the life of the device.
///
/// An installed pair whose identities were never published can be reclaimed
/// and its rings dropped. Retired storage is kept and reused by later rings, so
/// a ring's shared lower address keeps naming the same pages. A client's views
/// of a ring belong to the render pair holding it (`Pair::client_kicks`),
/// which drops them before the ring, so no VM has a view of retired storage.
#[pin_data]
pub(crate) struct RenderRings {
    #[pin]
    stock: Mutex<RingStock>,
}

struct RingStock {
    /// Retired storage; `true` marks storage of a ring that never wrote an
    /// entry, which a later ring may reuse. Written rings stay retired.
    retired: KVec<(bool, RenderStorage)>,
    /// Storage created so far; `retired` keeps capacity for all of it, so a
    /// dropped ring always returns its storage without allocating.
    created: usize,
}

impl RenderRings {
    pub(crate) fn new() -> Result<Arc<Self>> {
        Arc::pin_init(
            pin_init!(Self {
                stock <- new_mutex!(
                    RingStock { retired: KVec::new(), created: 0 },
                    "G17 render kick rings"
                ),
            }),
            GFP_KERNEL,
        )
    }

    /// Reusable storage created for `client`, else storage whose VM its client has closed,
    /// which then belongs to `client`. Storage of another open VM is never handed out.
    fn take(&self, client: &mmu::Vm) -> Option<RenderStorage> {
        let vm = client.id();
        let mut stock = self.stock.lock();
        let reusable = |own: bool| {
            stock.retired.iter().rposition(|(reusable, storage)| {
                *reusable && if own { storage.vm == vm } else { storage.closed() }
            })
        };
        let index = reusable(true).or_else(|| reusable(false))?;
        let last = stock.retired.len() - 1;
        stock.retired.swap(index, last);
        let (_, mut storage) = stock.retired.pop()?;
        drop(stock);
        if storage.vm != vm {
            storage.vm = vm;
            storage.status = client.status().cloned();
        }
        Some(storage)
    }

    /// Reserves the return of one more, just created storage.
    fn admit(&self) -> Result {
        let mut stock = self.stock.lock();
        let created = stock.created.checked_add(1).ok_or(EOVERFLOW)?;
        let additional = created.saturating_sub(stock.retired.len());
        stock.retired.reserve(additional, GFP_KERNEL)?;
        stock.created = created;
        Ok(())
    }

    fn put(&self, storage: RenderStorage, reusable: bool) {
        let mut stock = self.stock.lock();
        if let Err(rejected) = stock.retired.push_within_capacity((reusable, storage)) {
            // `admit` reserved room for every created storage. Never free it.
            core::mem::forget(rejected);
        }
    }

    /// Local-only release after `retire_for_cold_boot`: drop every stocked
    /// kick ring so its lower alias, range and backing are freed. The firmware
    /// is already stopped, so no teardown command is sent. Written rings
    /// otherwise stay mapped in the kernel-lower window for the life of the
    /// device, and a new `Queue::render` hits EBUSY on the occupied alias.
    pub(crate) fn release_for_cold_boot(&self) {
        let mut stock = self.stock.lock();
        let retired = core::mem::replace(&mut stock.retired, KVec::new());
        stock.created = 0;
        drop(stock);
        // Firmware is already stopped: unmap + TLBI (via KernelMapping::drop)
        // before the drm_mm node is freed.
        drop(retired);
    }
}

/// Storage lent to one render ring; returned to the stock when the ring drops.
struct RenderRing {
    storage: ManuallyDrop<RenderStorage>,
    rings: Arc<RenderRings>,
    /// Set once an entry was written: such storage is never reused.
    written: bool,
}

impl Drop for RenderRing {
    fn drop(&mut self) {
        // SAFETY: `storage` is taken exactly once, here, and not used afterwards.
        let storage = unsafe { ManuallyDrop::take(&mut self.storage) };
        self.rings.put(storage, !self.written);
    }
}

/// An installed queue's permanent ring. A render ring's client views are held by its pair
/// for its time in their VM and must be dropped before this object.
pub(crate) struct Queue {
    backing: Backing,
    id: Id,
    timestamp: KickTimestamp,
    previous: Option<KickTimestamp>,
}

/// A checked entry and destination held without changing the shared ring.
/// Discarding it leaves both the slot and the next timestamp unchanged.
pub(crate) struct PreparedKick<'a> {
    queue: &'a mut Queue,
    timestamp: KickTimestamp,
    entry: KickEntry,
    destination: *mut KickEntry,
}

impl PreparedKick<'_> {
    /// Publish translation updates after the queue configuration pointer and before its entry.
    pub(crate) fn prepare_compute_install(&self) -> Result {
        self.queue.prepare_compute_install()
    }

    /// Writes and fences the complete entry, then advances host state. The
    /// caller invokes this between the queue configuration and announcement.
    pub(crate) fn commit(self) -> KickTimestamp {
        // SAFETY: prepare_entry checked the complete destination range and
        // this token exclusively borrows the queue and retains its mapping.
        // The caller only prepares retired ring slots; no firmware access to
        // the new entry starts before the outer command is published.
        unsafe { self.destination.write_unaligned(self.entry) };
        fence(Ordering::SeqCst);
        if let Backing::Render(ring) = &mut self.queue.backing {
            ring.written = true;
        }
        self.queue.previous = Some(self.timestamp);
        self.queue.timestamp = self.timestamp.next();
        self.timestamp
    }
}

/// Storage of a compute queue's kick ring, allocated before a QID is reserved for it.
pub(crate) struct ComputeRing {
    high: mmu::KernelMapping,
    low: KernelObject,
}

impl ComputeRing {
    pub(crate) fn new(alloc: &Allocator<'_>) -> Result<Self> {
        let low = alloc.lower(
            KICK_RING_SIZE,
            mmu::UAT_PGSZ as u64,
            mmu::PROT_GPU_SHARED_RW,
            CpuMap::WriteCombined,
        )?;
// The UAT reserves the boot graph and firmware register aperture.
        let high = low.alias_in(
            alloc.uat.kernel_vm(),
            alloc.uat.kernel_dynamic_range(),
            mmu::UAT_PGSZ as u64,
            mmu::PROT_FW_SHARED_RW,
        )?;
        fence(Ordering::SeqCst);
        Ok(Self { high, low })
    }

    pub(crate) fn map_client(&self, vm: &mmu::Vm) -> Result<mmu::KernelMapping> {
        self.low.map_alias(vm, self.low.gpu_va(), CLIENT_KICK_PROT)
    }
}

impl Queue {
    /// Binds `ring` to the QID of `id`: stores only.
    pub(crate) fn compute(ring: ComputeRing, id: Id) -> Self {
        let ComputeRing { high, low } = ring;
        Self {
            backing: Backing::Compute { high, low },
            id,
            timestamp: KickTimestamp::FIRST,
            previous: None,
        }
    }

    /// Retired storage of a never-written ring is reused first. The returned view of the ring
    /// in `client` is new: views belong to the pair that holds the ring, which drops them before
    /// the ring, so retired storage has none.
    pub(crate) fn render(
        alloc: &Allocator<'_>,
        id: Id,
        client: &mmu::Vm,
        rings: &Arc<RenderRings>,
    ) -> Result<(Self, Option<mmu::KernelMapping>)> {
        if id.engine == DataMaster::Compute {
            return Err(EINVAL);
        }
        if let Some(storage) = rings.take(client) {
            let mut ring = RenderRing {
                storage: ManuallyDrop::new(storage),
                rings: rings.clone(),
                written: false,
            };
            // A fresh ring is zeroed; no firmware ever read this one.
            ring.storage.high.bytes_mut().fill(0);
            fence(Ordering::SeqCst);
            let address = ring.storage.low.iova();
            let alias =
                ring.storage
                    .high
                    .prepare_alias(client, address, CLIENT_KICK_PROT, false);
            // On failure, or if `client` still had a view of the pages, the storage returns to
            // the stock and a fresh ring is built.
            match alias {
                Ok(Some(alias)) => {
                    return Ok((
                        Self {
                            backing: Backing::Render(ring),
                            id,
                            timestamp: KickTimestamp::FIRST,
                            previous: None,
                        },
                        Some(alias),
                    ));
                }
                Ok(None) | Err(_) => {}
            }
        }
        let (vm, status) = (client.id(), client.status().cloned());
        // The firmware's mapping sits in the upper half, which every execution context includes,
        // so it is firmware-only, as a compute ring's is: the GPU reads the ring at its lower
        // address.
        let high = alloc.kernel(
            KICK_RING_SIZE,
            mmu::UAT_PGSZ as u64,
            mmu::PROT_FW_SHARED_RW,
            CpuMap::WriteCombined,
        )?;
        let mut range = alloc.uat.kernel_lower_dynamic_range();
        let (low, client) = loop {
            let low = high.alias_in_highest(
                alloc.uat.kernel_lower_vm(),
                range.clone(),
                mmu::UAT_PGSZ as u64,
                mmu::PROT_GPU_SHARED_RW,
            )?;
            let address = low.iova();
            match high.map_alias(client, address, CLIENT_KICK_PROT) {
                Ok(client) => break (low, client),
                Err(error) if error == ENOSPC && address > range.start => {
                    drop(low);
                    range.end = address;
                }
                Err(error) => {
                    return Err(error);
                }
            }
        };
        let storage = RenderStorage { low, high, vm, status };
        // Count the storage only once it exists. Without room to return it,
        // nothing has aliased it but `client`, which drops first.
        if let Err(error) = rings.admit() {
            drop(client);
            drop(storage);
            return Err(error);
        }
        Ok((
            Self {
                backing: Backing::Render(RenderRing {
                    storage: ManuallyDrop::new(storage),
                    rings: rings.clone(),
                    written: false,
                }),
                id,
                timestamp: KickTimestamp::FIRST,
                previous: None,
            },
            Some(client),
        ))
    }

    pub(crate) fn id(&self) -> Id {
        self.id
    }
    pub(crate) fn low_va(&self) -> u64 {
        match &self.backing {
            Backing::Compute { low, .. } => low.gpu_va(),
            Backing::Render(ring) => ring.storage.low.iova(),
        }
    }
    pub(crate) fn firmware_va(&self) -> u64 {
        match &self.backing {
            Backing::Compute { high, .. } => high.iova(),
            Backing::Render(ring) => ring.storage.high.gpu_va(),
        }
    }
    /// The dependency words of the entry `timestamp` selects as the ring now holds them, for a
    /// timeout report: the dependency control word, the dependencies and their two-bit types.
    /// Host reads of shared memory only; a torn read is possible and nothing acts on it.
    pub(crate) fn report_dependencies(
        &self,
        timestamp: KickTimestamp,
    ) -> Result<(u64, [u64; KICK_DEPENDENCIES], u64)> {
        let object = match &self.backing {
            Backing::Compute { low, .. } => low,
            Backing::Render(ring) => &ring.storage.high,
        };
        let entry = object
            .pointer(timestamp.entry_offset(), size_of::<KickEntry>())?
            .cast::<KickEntry>();
        fence(Ordering::Acquire);
        // SAFETY: `pointer` checked that the whole entry lies inside the live ring mapping; the
        // unaligned reads copy plain words and create no reference to the shared memory.
        Ok(unsafe {
            (
                core::ptr::addr_of!((*entry).dependency_control).read_unaligned(),
                core::ptr::addr_of!((*entry).dependencies).read_unaligned(),
                core::ptr::addr_of!((*entry).dependency_types).read_unaligned(),
            )
        })
    }

    fn object(&mut self) -> &mut KernelObject {
        match &mut self.backing {
            Backing::Compute { low, .. } => low,
            Backing::Render(ring) => &mut ring.storage.high,
        }
    }
    pub(crate) fn map_client(&mut self, vm: &mmu::Vm) -> Result<mmu::KernelMapping> {
        let address = self.low_va();
        self.object()
            .map_alias(vm, address, CLIENT_KICK_PROT)
    }

    /// Clears an idle compute ring before another VM is given a view of it, so the new owner
    /// cannot read the entries the previous owner's commands left. The firmware has consumed
    /// every entry; the host's position in the ring is kept.
    pub(crate) fn clear_ring(&mut self) -> Result {
        let Backing::Compute { low, .. } = &mut self.backing else {
            return Err(EINVAL);
        };
        low.bytes_mut().fill(0);
        fence(Ordering::SeqCst);
        Ok(())
    }

    /// Clears an idle render ring before a context of another VM is given a view of it, so the
    /// new owner cannot read the entries earlier owners' commands left. The firmware has
    /// consumed every entry; the host's position in the ring is kept.
    pub(crate) fn clear_render_ring(&mut self) -> Result {
        let Backing::Render(ring) = &mut self.backing else {
            return Err(EINVAL);
        };
        ring.storage.high.bytes_mut().fill(0);
        fence(Ordering::SeqCst);
        Ok(())
    }

    /// Reuse the pair's client view only when every page names this ring.
    pub(crate) fn prepare_client_alias(&self, vm: &mmu::Vm) -> Result<Option<mmu::KernelMapping>> {
        let object = match &self.backing {
            Backing::Compute { low, .. } => low,
            Backing::Render(ring) => &ring.storage.high,
        };
        object.prepare_alias(vm, self.low_va(), CLIENT_KICK_PROT, false)
    }

    /// Both aliases are owned mappings of the same full ring. Publish their
    /// page-table updates to each live translation regime before installation.
    ///
    /// With published roots each alias reaches every context whose lower or
    /// upper half names its VM's root: the low alias lives in the kernel lower
    /// VM, the firmware alias in the kernel upper VM, whose root sits in the
    /// upper half of every execution context. Under the handoff the first four
    /// contexts are invalidated.
    pub(crate) fn prepare_compute_install(&self) -> Result {
        let Backing::Compute { high, low } = &self.backing else {
            return Err(EINVAL);
        };
        if high.tracks_contexts() {
            low.publish_to_contexts()?;
            high.publish_to_contexts();
            return Ok(());
        }
        mem::sync();
        for asid in 0..4 {
            mem::tlbi_range_or_asid(asid, self.low_va() as usize, KICK_RING_SIZE);
            mem::tlbi_range_or_asid(asid, self.firmware_va() as usize, KICK_RING_SIZE);
        }
        mem::sync();
        Ok(())
    }

    /// Detaches the implicit dependency after firmware recovery, retaining
    /// the monotonically advancing 40-bit producer.
    pub(crate) fn clear_parent_after_recovery(&mut self) {
        self.previous = None;
    }

    pub(crate) fn timestamp(&self) -> KickTimestamp {
        self.timestamp
    }
    pub(crate) fn parent(&self) -> KickTimestamp {
        self.previous.unwrap_or_else(|| match self.id.engine {
            DataMaster::Compute => KickTimestamp::ZERO,
            _ => self.timestamp.prev(),
        })
    }
    /// The parent's predecessor, while this queue remembers a previous kick: a G17D fragment
    /// kick names it after its pipelined self-parent. Never on the first kick's synthetic
    /// parent; recovery clears the history, and with it this.
    pub(crate) fn ancestor(&self) -> Option<KickTimestamp> {
        self.previous.map(KickTimestamp::prev)
    }
    pub(crate) fn prepare_entry(&mut self, args: &KickArgs<'_>) -> Result<PreparedKick<'_>> {
        if args.qid != self.id.qid
            || args.timestamp != self.timestamp
            || args.parent != self.parent()
            || args.ancestor.is_some_and(|ancestor| Some(ancestor) != self.ancestor())
        {
            return Err(EINVAL);
        }
        let entry = KickEntry::new(args)?;
        let destination = self
            .object()
            .pointer(args.timestamp.entry_offset(), size_of::<KickEntry>())?
            .cast();
        let timestamp = self.timestamp;
        Ok(PreparedKick {
            queue: self,
            timestamp,
            entry,
            destination,
        })
    }
}

impl QueueIds {
    pub(crate) fn write_capacity(&self, f: &mut kernel::fmt::Formatter<'_>) -> kernel::fmt::Result {
        let mut engines = [0usize; 3];
        let mut published = 0;
        for entry in self.entries.iter().flatten() {
            engines[match entry.id.engine {
                DataMaster::Tiling => 0,
                DataMaster::Fragment => 1,
                DataMaster::Compute => 2,
            }] += 1;
            published += usize::from(entry.published);
        }
        writeln!(f, "physical_qids used={} total={} published={} tiling={} fragment={} compute={}",
                 self.leased, QID_COUNT, published, engines[0], engines[1], engines[2])
    }
}
