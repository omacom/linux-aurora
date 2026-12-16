// SPDX-License-Identifier: GPL-2.0-only OR MIT
// Copyright (C) 2026 Eryk Wieliczko

//! Lazy per-VM command backing. Allocation runs only in SUBMIT, before accepting a fence, but for
//! [`Cache::add_late_pb`] and [`Cache::grow_ext`].
//! The completion path reads prepared references and never takes the construction mutex.
//! Normal-NC maps are reclaimed only after all physical-slot leases have been displaced.

use super::{
    command::Command,
    object::{Factory, FwObject, Objects},
    pools::{idle_ext, PbEpoch, PoolSet},
    slots::{ComputeSlot, PassCmds, PassSlot, Placement, UnitCmds},
    vm::VmState,
    Shared,
};
use crate::mmu;
use core::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, AtomicU8, Ordering};
use kernel::{
    new_condvar, new_mutex, new_spinlock, new_spinlock_irq,
    prelude::*,
    sync::{Arc, CondVar, CondVarTimeoutResult, Mutex, SetOnce, SpinLock, SpinLockIrq, UniqueArc},
    workqueue,
};

/// One pass slot index's device-lifetime render command records and the allocator that maps
/// them. The allocator is never dropped: an ASC-cached M4 mapping has no qualified teardown
/// (`mmu::KernelMapping::drop` refuses it), so even a failed construction keeps its mappings.
struct PersistentPassCmds {
    objects: core::mem::ManuallyDrop<Objects>,
    cmds: Option<PassCmds>,
}

/// The firmware-cached render command records (work images, microsequences and barrier records)
/// of every pass slot index (`0..RENDER_SLOTS`), created on first use and kept until reboot. A
/// pass slot index is device-global and claimed by one flight at a time, so every VM's
/// [`PassSlot`] of an index shares its records, and closing a VM drops no firmware-cached
/// mapping.
#[pin_data]
pub(crate) struct RenderCmds {
    #[pin]
    sets: Mutex<[Option<KBox<PersistentPassCmds>>; super::hw::sizes::RENDER_SLOTS]>,
}

impl RenderCmds {
    pub(crate) fn new() -> Result<Arc<Self>> {
        Arc::pin_init(
            pin_init!(Self {
                sets <- new_mutex!(
                    [const { None }; super::hw::sizes::RENDER_SLOTS],
                    "g16::render_cmds"
                ),
            }),
            GFP_KERNEL,
        )
    }

    /// The records of pass slot index `k`, allocated from `factory` on first use.
    pub(crate) fn get(&self, factory: &Factory, k: usize) -> Result<PassCmds> {
        let mut sets = self.sets.lock();
        let entry = sets.get_mut(k).ok_or(EINVAL)?;
        if let Some(cmds) = entry.as_ref().and_then(|set| set.cmds.as_ref()) {
            return Ok(cmds.clone());
        }
        let mut set = KBox::new(
            PersistentPassCmds {
                objects: core::mem::ManuallyDrop::new(factory.persistent_objects()),
                cmds: None,
            },
            GFP_KERNEL,
        )?;
        // From here on a failure leaks the allocator with whatever it mapped.
        let cmds = PassCmds::new(&mut set.objects, k as u64)?;
        set.objects.finish_private()?;
        set.cmds = Some(cmds.clone());
        *entry = Some(set);
        Ok(cmds)
    }
}

/// One hardware compute unit's device-lifetime command records and the allocator that maps
/// them. The allocator is never dropped for the same reason as [`PersistentPassCmds`]; partial
/// allocations are retained in place so a retry finishes without leaking or duplicating pages.
struct PersistentUnitCmds {
    objects: core::mem::ManuallyDrop<Objects>,
    work: Option<Arc<FwObject>>,
    seq: Option<Arc<FwObject>>,
    barrier: Option<Arc<FwObject>>,
    finished: bool,
}

/// One hardware compute UMA slot's device-lifetime manager records and the allocator that maps
/// them, never dropped for the same reason as [`PersistentPassCmds`].
struct PersistentUmaRecords {
    objects: core::mem::ManuallyDrop<Objects>,
    records: [Option<Arc<FwObject>>; super::slots::UMA_RECORDS],
    finished: bool,
}

/// The firmware-cached compute command records (work image, microsequence, and barrier records)
/// of every hardware compute unit (`0..COMPUTE_UNITS`), created on first use and kept until
/// reboot. A hardware compute unit is device-global and claimed by one flight at a time, so every
/// VM's [`ComputeSlot`] bound to hardware unit `k` shares its records, and closing a VM drops no
/// firmware-cached mapping.
#[pin_data]
pub(crate) struct ComputeCmds {
    #[pin]
    sets: Mutex<[Option<KBox<PersistentUnitCmds>>; super::hw::sizes::COMPUTE_UNITS]>,
    /// The ASC-cached UMA manager records of every hardware compute UMA slot.
    #[pin]
    uma: Mutex<[Option<KBox<PersistentUmaRecords>>; super::hw::sizes::COMPUTE_UMA_SLOTS]>,
}

impl ComputeCmds {
    pub(crate) fn new() -> Result<Arc<Self>> {
        Arc::pin_init(
            pin_init!(Self {
                sets <- new_mutex!(
                    [const { None }; super::hw::sizes::COMPUTE_UNITS],
                    "g16::compute_cmds"
                ),
                uma <- new_mutex!(
                    [const { None }; super::hw::sizes::COMPUTE_UMA_SLOTS],
                    "g16::compute_uma_records"
                ),
            }),
            GFP_KERNEL,
        )
    }

    /// The records of hardware compute unit `k`, allocated from `factory` on first use.
    pub(crate) fn get(&self, factory: &Factory, k: usize) -> Result<UnitCmds> {
        let mut sets = self.sets.lock();
        let entry = sets.get_mut(k).ok_or(EINVAL)?;
        if entry.is_none() {
            let slot = KBox::<PersistentUnitCmds>::new_uninit(GFP_KERNEL)?;
            *entry = Some(KBox::write(
                slot,
                PersistentUnitCmds {
                    objects: core::mem::ManuallyDrop::new(factory.persistent_objects()),
                    work: None,
                    seq: None,
                    barrier: None,
                    finished: false,
                },
            ));
        }
        let set: &mut PersistentUnitCmds = &mut **entry.as_mut().ok_or(EINVAL)?;
        if set.finished {
            if let (Some(work), Some(seq), Some(barrier)) = (&set.work, &set.seq, &set.barrier) {
                return Ok(UnitCmds {
                    work: work.clone(),
                    seq: seq.clone(),
                    barrier: barrier.clone(),
                });
            }
        }
        let cmds = UnitCmds::init_into(
            &mut set.objects,
            k as u64,
            &mut set.work,
            &mut set.seq,
            &mut set.barrier,
        )?;
        set.objects.finish_private()?;
        set.finished = true;
        Ok(cmds)
    }

    /// The manager records of hardware compute UMA slot `slot`, allocated from `factory` on
    /// first use: each alone on its own ASC-cached page (`Class::FwCoherent`, leaf 0x443).
    pub(crate) fn uma_records(
        &self,
        factory: &Factory,
        slot: usize,
    ) -> Result<[Arc<FwObject>; super::slots::UMA_RECORDS]> {
        let mut sets = self.uma.lock();
        let entry = sets.get_mut(slot).ok_or(EINVAL)?;
        if entry.is_none() {
            let set = KBox::<PersistentUmaRecords>::new_uninit(GFP_KERNEL)?;
            *entry = Some(KBox::write(
                set,
                PersistentUmaRecords {
                    objects: core::mem::ManuallyDrop::new(factory.persistent_objects()),
                    records: [const { None }; super::slots::UMA_RECORDS],
                    finished: false,
                },
            ));
        }
        let set: &mut PersistentUmaRecords = &mut **entry.as_mut().ok_or(EINVAL)?;
        if !set.finished {
            // A partial failure keeps what was mapped; a retry finishes the set.
            for record in set.records.iter_mut() {
                if record.is_none() {
                    *record = Some(super::graph::alloc(
                        &mut set.objects,
                        super::fw::work::compute::DESCRIPTOR_SIZE,
                        super::object::Class::FwCoherent,
                        None,
                        0,
                        false,
                    )?);
                }
            }
            set.objects.finish_private()?;
            set.finished = true;
        }
        Ok([
            set.records[0].clone().ok_or(EINVAL)?,
            set.records[1].clone().ok_or(EINVAL)?,
        ])
    }
}

/// Never-exposed PB epochs an open VM keeps on standby after bursts drain.
///
/// With PB epoch reuse most renders never expose a fresh epoch; keeping a
/// shared per-VM standby pool instead of attaching one epoch per queued job
/// avoids allocating and mapping fresh epochs whenever submission depth rises.
/// Sized to 64 (1/4 of `budget::LIMIT`) so deep d=64 render pipelines retain
/// their standby epochs in steady state without per-submit eviction and
/// client-VA remap churn while shallow VMs still allocate only their actual
/// depth and `Cache::close()` drains all surplus epochs immediately.
const SPARE_EPOCHS: usize = 64;
const _: () = assert!(SPARE_EPOCHS <= super::budget::LIMIT as usize);

/// Per-VM shared compute UMA manager: submission counter, freelist and backing pool of the
/// chip's [`super::hw::Config::compute_seeds`] (32 MiB, 128 MiB on the T6031).
///
/// All non-SCS compute units (`0..COMPUTE_UNITS`) of a VM use one manager in one hardware UMA
/// slot (`COMPUTE_UMA_SLOT + uma_slot_idx`), matching macOS 26B123, so the firmware keeps the
/// slot bound across consecutive and multi-pipe compute dispatches while `*counter > COMPLETED`
/// instead of tearing down and rebinding UMA on every dispatch.
///
/// The manager words themselves live in the slot's device-lifetime ASC-cached records
/// ([`super::slots::Slots::bind_compute_uma`]), as macOS 26B123 maps its compute managers: in the
/// J773g procs-d8 snapshot every manager is alone on its own page with leaf 0x443 and its counter
/// is on a separate page. The host-written counter stays on an uncached page of its own.
pub(crate) struct SharedComputeUma(crate::cleanup::Deferred<SharedComputeUmaInner>);

/// Identity of a [`SharedComputeUma`] in the slot records it was initialised in (0: none).
static NEXT_SHARED_UMA_ID: AtomicU64 = AtomicU64::new(1);
impl core::ops::Deref for SharedComputeUma {
    type Target = SharedComputeUmaInner;
    fn deref(&self) -> &Self::Target {
        &self.0
    }
}
pub(crate) struct SharedComputeUmaInner {
    /// The device-lifetime manager records of hardware slot `uma_slot_idx`.
    pub(crate) records: [Arc<FwObject>; super::slots::UMA_RECORDS],
    /// This manager's identity in those records.
    pub(crate) id: u64,
    /// Set once a record was first initialised for this manager.
    bound: AtomicBool,
    /// The slot ledger's seed generation when `init_record` last seeded or checked the
    /// freelist.
    seed_gen: AtomicU64,
    pub(crate) counter: Arc<FwObject>,
    pub(crate) pool: Arc<FwObject>,
    pub(crate) pool_state: Arc<FwObject>,
    pub(crate) page_list: Arc<FwObject>,
    pub(crate) uma_lease: Arc<super::object::FwLease>,
    pub(crate) uma_slot: u32,
    pub(crate) uma_slot_idx: usize,
    pub(crate) seeds: u32,
    pub(crate) submitted: AtomicU64,
    /// Commands published and not yet cleanly retired (changed under the device lock).
    outstanding: AtomicU32,
    _objects: Objects,
    _bind: mmu::VmBind,
    _live: Arc<super::vm::LiveToken>,
}

impl SharedComputeUma {
    fn new(
        factory: &Factory,
        bind: &mmu::VmBind,
        vm: &mmu::Vm,
        live: &Arc<super::vm::LiveToken>,
        uma_slot_idx: usize,
        pool_va_idx: usize,
        seeds: u32,
    ) -> Result<Arc<Self>> {
        if uma_slot_idx >= super::hw::sizes::COMPUTE_UMA_SLOTS
            || pool_va_idx >= super::hw::sizes::compute_uma_windows(seeds)
        {
            return Err(EIO);
        }
        let placement = Placement::shared_compute(seeds);
        placement.check()?;
        let sh = super::object::Class::Shared;
        let va_idx = pool_va_idx as u64;
        let seeds = placement.seeds();
        let uma_slot = super::hw::engine::COMPUTE_UMA_SLOT + uma_slot_idx as u32;
        let records = factory.compute_uma_records(uma_slot_idx)?;
        let mut fw = factory.fw_objects();
        let counter = super::graph::alloc(&mut fw, 8, super::object::Class::Fw, None, 0, false)?;
        let uma_lease = super::object::FwLease::new(fw)?;
        let mut objects = factory.objects(vm);
        let pool = objects.alloc(super::object::Request {
            size: placement.pool_bytes(),
            class: sh,
            placement: super::object::Placement::Anywhere,
            offset: 0,
            client: Some((placement.pool(va_idx), super::hw::pte::LEAF_NC)),
            lower: None,
            cpu: false,
        })?;
        let pool_state = super::graph::alloc(
            &mut objects,
            placement.freelist_bytes(),
            sh,
            super::graph::Client::nc(placement.freelist(va_idx)),
            0,
            false,
        )?;
        let page_list = super::graph::alloc(
            &mut objects,
            0x4000,
            sh,
            super::graph::Client::nc(placement.list(va_idx)),
            0,
            false,
        )?;
        objects.finish_private()?;
        super::slots::init_uma_pool(&pool_state, &page_list, pool.gva.ok_or(EINVAL)?, seeds)?;
        Ok(Arc::new(
            Self(crate::cleanup::Deferred::new(SharedComputeUmaInner {
                records,
                id: NEXT_SHARED_UMA_ID.fetch_add(1, Ordering::Relaxed),
                bound: AtomicBool::new(false),
                seed_gen: AtomicU64::new(0),
                counter,
                pool,
                pool_state,
                page_list,
                uma_lease,
                uma_slot,
                uma_slot_idx,
                seeds,
                submitted: AtomicU64::new(0),
                outstanding: AtomicU32::new(0),
                _objects: objects,
                _bind: bind.clone(),
                _live: live.clone(),
            })?),
            GFP_KERNEL,
        )?)
    }
}

/// Firmware-cached descriptor and uncached submission counter of one render UMA allocator slot
/// ([`super::pools::Allocator`]), kept for the device lifetime because ASC-cached mappings have
/// no qualified teardown.
pub(crate) struct RenderUmaRecordSet {
    pub(crate) descriptor: Arc<FwObject>,
    /// Uncached submission counter written by the host at every render publication.
    pub(crate) submitted: Arc<FwObject>,
}

struct RenderUmaEntry {
    set: RenderUmaRecordSet,
    in_use: AtomicBool,
}

/// Partially constructed or unsynced render UMA record set retained inside [`RenderUmaPool`] so
/// neither mid-set allocation failure nor `finish_private()` failure can strand mapped
/// `FwCoherent` records.
struct PendingRenderUma {
    objects: core::mem::ManuallyDrop<Objects>,
    submitted: Option<Arc<FwObject>>,
    descriptor: Option<Arc<FwObject>>,
    finished: bool,
}

struct RenderUmaPoolInner {
    entries: KVec<Arc<RenderUmaEntry>>,
    pending: Option<PendingRenderUma>,
}

/// Device-lifetime pool of ASC-cached render UMA descriptor/counter record sets.
///
/// A set returns to the pool only when every flight published on it retired normally (firmware
/// advances `COMPLETED` strictly before storing the flight's uncached FS service stamp), it was
/// never quarantined, and the last holder (the VM's [`super::pools::Allocator`] and
/// [`super::pools::Pools`]'s hardware-slot retention lease) drops. A set that carried an aborted
/// or quarantined flight stays out of the pool forever.
#[pin_data]
pub(crate) struct RenderUmaPool {
    #[pin]
    inner: Mutex<RenderUmaPoolInner>,
}

impl RenderUmaPool {
    pub(crate) fn new() -> Result<Arc<Self>> {
        Arc::pin_init(
            pin_init!(Self {
                inner <- new_mutex!(
                    RenderUmaPoolInner {
                        entries: KVec::new(),
                        pending: None,
                    },
                    "g16::RenderUmaPool"
                ),
            }),
            GFP_KERNEL,
        )
    }

    pub(crate) fn take(&self, factory: &Factory) -> Result<(Arc<RenderUmaLease>, bool)> {
        // Pre-allocate the lease wrapper before claiming any idle entry so reuse is
        // infallible after taking ownership and can never double-release on OOM.
        let lease_slot = UniqueArc::<RenderUmaLease>::new_uninit(GFP_KERNEL)?;
        let mut inner = self.inner.lock();
        if let Some(entry) = inner
            .entries
            .iter()
            .find(|entry| {
                entry
                    .in_use
                    .compare_exchange(false, true, Ordering::Acquire, Ordering::Relaxed)
                    .is_ok()
            })
            .cloned()
        {
            drop(inner);
            let lease = Arc::from(lease_slot.write(RenderUmaLease {
                entry,
                published_flights: AtomicU64::new(0),
                retired_flights: AtomicU64::new(0),
                quarantined: AtomicBool::new(false),
            }));
            return Ok((lease, true));
        }
        // Reserve tracking storage and pre-allocate the entry wrapper before creating or
        // publishing any permanent ASC-cached mapping so insertion is infallible afterwards.
        inner.entries.reserve(1, GFP_KERNEL)?;
        let entry_slot = UniqueArc::<RenderUmaEntry>::new_uninit(GFP_KERNEL)?;
        let pending = inner.pending.get_or_insert_with(|| PendingRenderUma {
            objects: core::mem::ManuallyDrop::new(factory.persistent_objects()),
            submitted: None,
            descriptor: None,
            finished: false,
        });
        if pending.submitted.is_none() {
            pending.submitted = Some(super::graph::alloc(
                &mut pending.objects,
                0x40,
                super::object::Class::Fw,
                None,
                0,
                false,
            )?);
        }
        if pending.descriptor.is_none() {
            pending.descriptor = Some(super::graph::alloc(
                &mut pending.objects,
                super::fw::buffer::uma_manager::SIZE,
                super::object::Class::FwCoherent,
                None,
                0,
                false,
            )?);
        }
        if !pending.finished {
            pending.objects.finish_private()?;
            pending.finished = true;
        }
        let Some(pending) = inner.pending.take() else {
            return Err(EINVAL);
        };
        let (Some(submitted), Some(descriptor)) = (pending.submitted, pending.descriptor) else {
            return Err(EINVAL);
        };
        let _ = pending.objects;
        let entry = Arc::from(entry_slot.write(RenderUmaEntry {
            set: RenderUmaRecordSet {
                descriptor,
                submitted,
            },
            in_use: AtomicBool::new(true),
        }));
        let _ = inner.entries.push_within_capacity(entry.clone());
        let lease = Arc::from(lease_slot.write(RenderUmaLease {
            entry,
            published_flights: AtomicU64::new(0),
            retired_flights: AtomicU64::new(0),
            quarantined: AtomicBool::new(false),
        }));
        Ok((lease, false))
    }
}

/// Lease on one [`RenderUmaPool`] record set, shared by [`super::pools::Allocator`] and
/// [`super::pools::Pools`] until firmware's hardware UMA slot is overwritten by another owner.
pub(crate) struct RenderUmaLease {
    entry: Arc<RenderUmaEntry>,
    published_flights: AtomicU64,
    retired_flights: AtomicU64,
    quarantined: AtomicBool,
}

impl RenderUmaLease {
    /// Records a published render flight using this descriptor.
    pub(crate) fn publish(&self) {
        self.published_flights.fetch_add(1, Ordering::AcqRel);
    }

    /// Records a normal full retirement of a render flight using this descriptor.
    pub(crate) fn retire(&self) {
        self.retired_flights.fetch_add(1, Ordering::AcqRel);
    }

    /// Permanently prevents this record set from returning to [`RenderUmaPool`].
    pub(crate) fn quarantine(&self) {
        self.quarantined.store(true, Ordering::Release);
    }

    /// Whether every flight published on this descriptor retired normally and it was never
    /// quarantined.
    pub(crate) fn settled(&self) -> bool {
        !self.quarantined.load(Ordering::Acquire)
            && self.published_flights.load(Ordering::Acquire)
                == self.retired_flights.load(Ordering::Acquire)
    }
}

impl core::ops::Deref for RenderUmaLease {
    type Target = RenderUmaRecordSet;
    fn deref(&self) -> &Self::Target {
        &self.entry.set
    }
}

impl Drop for RenderUmaLease {
    fn drop(&mut self) {
        if self.settled() {
            self.entry.in_use.store(false, Ordering::Release);
        }
    }
}

/// One detachable 4 MiB render UMA piece and the heap-allocated object set that maps it into the
/// client VM's render UMA pool window.
pub(crate) struct UmaPiece {
    pub(crate) _pool: Arc<FwObject>,
    pub(crate) _objects: KBox<Objects>,
}

/// The detachable pieces of a full pool, all absent while it is shrunk.
pub(crate) type UmaPieces = [Option<KBox<UmaPiece>>; super::pools::uma_shrink::DETACH_PIECES];

/// Heap-allocated shrinkable render UMA pool state (`2048`-page permanent base +
/// `6 x 1024`-page detachable pieces = `8192` pages / 32 MiB). Changed under `Cache::ready`.
#[pin_data]
pub(crate) struct UmaPoolState {
    pub(crate) pool_va: u64,
    /// Pages the descriptor offers: `FULL_PAGES`, or `BASE_PAGES` while shrunk.
    pub(crate) backed: AtomicU32,
    #[pin]
    pub(crate) pieces: Mutex<UmaPieces>,
}

impl UmaPoolState {
    #[inline(never)]
    pub(crate) fn new(pool_va: u64, pieces: UmaPieces) -> Result<Arc<Self>> {
        Arc::pin_init(
            pin_init!(Self {
                pool_va,
                backed: AtomicU32::new(super::pools::uma_shrink::FULL_PAGES),
                pieces <- new_mutex!(pieces, "g16::uma_pool"),
            }),
            GFP_KERNEL,
        )
    }
}

/// Stride between per-slot ASC-cached `pb_mgr` records inside [`PbRecordSet::cached_records`].
/// 256 bytes keeps every hardware PB slot (`0..PB_SLOTS`) on disjoint 128-byte M4 cache lines.
pub(crate) const PB_MANAGER_STRIDE: usize = 0x100;
const PB_INITBM_OFF: usize = super::hw::sizes::PB_SLOTS * PB_MANAGER_STRIDE;
const PB_CACHED_SIZE: usize = PB_INITBM_OFF + 0x100;
const PB_PAGES_GPU_STRIDE: u64 = super::fw::buffer::PAGE_LIST_SIZE as u64 + super::hw::PAGE;
const _: () = assert!(PB_MANAGER_STRIDE >= super::fw::buffer::pb_manager::SIZE);
const _: () = assert!(super::hw::client::SCENE_LIST + super::fw::buffer::SCENE_LIST_SIZE as u64 <= super::hw::client::CT_META);
const _: () = assert!(PB_MANAGER_STRIDE % 128 == 0);
const _: () = assert!(PB_CACHED_SIZE <= super::hw::PAGE as usize);

/// Device-lifetime PB record set of one [`super::pools::PbEpoch`], kept for the device lifetime
/// because ASC-cached mappings have no qualified teardown.
///
/// `cached_records` (`Class::FwCoherent`, `0x443`) packs one immutable-after-first-exposure
/// `pb_mgr` slot per hardware PB slot (`0..PB_SLOTS`, 256-byte stride) plus firmware-read-only
/// `initbm`. `blocks` (`Class::FwCoherent`) is firmware-read-only; `pages` (`Class::Shared`) has
/// a permanent context-0 firmware alias and a globally unique client `pages_gpu` address in
/// [`super::hw::client::DYNAMIC`] mapped only into the owning VM while the epoch is live;
/// `nc_records` (`Class::Fw`, `0x44b`) holds `ring`, `counter`, and `misc`.
pub(crate) struct PbRecordSet {
    pub(crate) cached_records: Arc<FwObject>,
    pub(crate) nc_records: Arc<FwObject>,
    pub(crate) pages: Arc<FwObject>,
    pub(crate) pages_gpu: u64,
    pub(crate) blocks: Arc<FwObject>,
    pub(crate) ring: Arc<FwObject>,
    pub(crate) counter: Arc<FwObject>,
    pub(crate) misc: Arc<FwObject>,
    pub(crate) initbm: Arc<FwObject>,
}

impl PbRecordSet {
    /// Byte offset of hardware PB slot `k`'s `pb_mgr` record inside [`Self::cached_records`].
    pub(crate) fn manager_offset(k: usize) -> Result<usize> {
        if k >= super::hw::sizes::PB_SLOTS {
            return Err(EINVAL);
        }
        Ok(k * PB_MANAGER_STRIDE)
    }

    /// Firmware VA of hardware PB slot `k`'s ASC-cached `pb_mgr` record.
    pub(crate) fn manager_va(&self, k: usize) -> Result<u64> {
        Ok(self.cached_records.va + Self::manager_offset(k)? as u64)
    }
}

struct PbRecordEntry {
    set: PbRecordSet,
    in_use: AtomicBool,
    /// Bit `k` is set once hardware PB slot `k`'s `pb_mgr` in `cached_records` has been exposed
    /// to firmware; after that, the host never writes to slot `k`'s `pb_mgr` again.
    slot_exposed: AtomicU32,
    /// Permanent `heap_blocks` binding once any slot has been exposed (`0` while unbound).
    bound_blocks: AtomicU32,
    /// Permanent `heap_gva` binding once any slot has been exposed (`0` while unbound).
    bound_heap_gva: AtomicU64,
    /// Permanent `pb_manager::Layout::id_a` binding once any slot has been exposed.
    bound_layout_id_a: AtomicU32,
}

/// Partially constructed or unsynced PB record set retained inside [`PbRecordPool`] so neither
/// mid-set allocation, sub-view allocation, nor `finish_private()` failure can strand mapped
/// `FwCoherent` records or burn a `DYNAMIC` slot.
struct PendingPbRecord {
    objects: core::mem::ManuallyDrop<Objects>,
    nc_records: Option<Arc<FwObject>>,
    pages: Option<Arc<FwObject>>,
    cached_records: Option<Arc<FwObject>>,
    blocks: Option<Arc<FwObject>>,
    pages_gpu: u64,
    set: Option<PbRecordSet>,
    finished: bool,
}

struct PbRecordPoolInner {
    entries: KVec<Arc<PbRecordEntry>>,
    pending: Option<PendingPbRecord>,
    next_pages_slot: u64,
}

/// Device-lifetime pool of PB record sets (ASC-cached per-slot `pb_mgr`, `initbm`, and `blocks`
/// paired with persistent `Class::Shared` `pages` and uncached `ring`/`counter`/`misc`).
///
/// A set returns to the pool only when every flight published on it retired normally, it was
/// never quarantined, and every owner ([`super::pools::PbEpoch`], `Pools::owners`,
/// `Pools::retained_pb`, and `Pools::vm_last`) has dropped after a newer epoch replaced the
/// hardware slot.
#[pin_data]
pub(crate) struct PbRecordPool {
    #[pin]
    inner: Mutex<PbRecordPoolInner>,
}

impl PbRecordPool {
    pub(crate) fn new() -> Result<Arc<Self>> {
        Arc::pin_init(
            pin_init!(Self {
                inner <- new_mutex!(
                    PbRecordPoolInner {
                        entries: KVec::new(),
                        pending: None,
                        next_pages_slot: 0,
                    },
                    "g16::PbRecordPool"
                ),
            }),
            GFP_KERNEL,
        )
    }

    #[allow(dead_code)]
    pub(crate) fn take(&self, factory: &Factory) -> Result<(Arc<PbRecordLease>, bool)> {
        self.take_for(factory, None)
    }

    pub(crate) fn take_for(
        &self,
        factory: &Factory,
        target_heap_blocks: Option<u32>,
    ) -> Result<(Arc<PbRecordLease>, bool)> {
        // Pre-allocate the lease wrapper before claiming any idle entry so reuse is
        // infallible after taking ownership and can never double-release on OOM.
        let lease_slot = UniqueArc::<PbRecordLease>::new_uninit(GFP_KERNEL)?;
        let mut inner = self.inner.lock();
        let try_claim = |entry: &PbRecordEntry, expected: u32| -> bool {
            if entry.bound_blocks.load(Ordering::Acquire) != expected {
                return false;
            }
            if entry
                .in_use
                .compare_exchange(false, true, Ordering::Acquire, Ordering::Relaxed)
                .is_err()
            {
                return false;
            }
            let actual = entry.bound_blocks.load(Ordering::Acquire);
            if actual == expected || (expected == 0 && target_heap_blocks == Some(actual)) {
                true
            } else {
                entry.in_use.store(false, Ordering::Release);
                false
            }
        };
        let idle = target_heap_blocks
            .filter(|&blocks| blocks != 0)
            .and_then(|blocks| {
                inner
                    .entries
                    .iter()
                    .find(|entry| try_claim(entry, blocks))
                    .cloned()
            })
            .or_else(|| {
                inner
                    .entries
                    .iter()
                    .find(|entry| try_claim(entry, 0))
                    .cloned()
            });
        if let Some(entry) = idle {
            drop(inner);
            let lease = Arc::from(lease_slot.write(PbRecordLease {
                entry,
                published_flights: AtomicU64::new(0),
                retired_flights: AtomicU64::new(0),
                quarantined: AtomicBool::new(false),
            }));
            return Ok((lease, true));
        }
        let pages_gpu = match inner.pending.as_ref() {
            Some(pending) => pending.pages_gpu,
            None => {
                let offset = inner
                    .next_pages_slot
                    .checked_mul(PB_PAGES_GPU_STRIDE)
                    .ok_or(ENOMEM)?;
                let dynamic = super::hw::client::dynamic(factory.wide_render_scs);
                let gva = dynamic
                    .start
                    .checked_add(offset)
                    .ok_or(ENOMEM)?;
                let end = gva.checked_add(PB_PAGES_GPU_STRIDE).ok_or(ENOMEM)?;
                if end > dynamic.end {
                    return Err(ENOMEM);
                }
                gva
            }
        };
        // Reserve tracking storage and pre-allocate the entry wrapper before creating or
        // publishing any permanent ASC-cached mapping so insertion is infallible afterwards.
        inner.entries.reserve(1, GFP_KERNEL)?;
        let entry_slot = UniqueArc::<PbRecordEntry>::new_uninit(GFP_KERNEL)?;
        let pending = inner.pending.get_or_insert_with(|| PendingPbRecord {
            objects: core::mem::ManuallyDrop::new(factory.persistent_objects()),
            nc_records: None,
            pages: None,
            cached_records: None,
            blocks: None,
            pages_gpu,
            set: None,
            finished: false,
        });
        // Keep `pb_mgr` (per-slot array, immutable to the host after first exposure), `initbm`,
        // and `blocks` ASC-cached (`0x443`) while keeping `ring` (`BLOCK_CTL`), `counter`, `misc`
        // (`Class::Fw`, `0x44b`) and `pages` (`Class::Shared`) uncached. Because every static
        // `pb_mgr` field (`parameter_id`, `pages_fw`, `pages_gpu`, `blocks_fw`, `ring_fw`,
        // `counter_fw`, `heap_blocks`) stays invariant per set and slot, firmware's `InitBM`
        // resets live cursors on the ASC-cached line itself without host overwrites or per-flight
        // PB unloads.
        if pending.nc_records.is_none() {
            pending.nc_records = Some(super::graph::alloc(
                &mut pending.objects,
                0x300,
                super::object::Class::Fw,
                None,
                0,
                false,
            )?);
        }
        if pending.pages.is_none() {
            pending.pages = Some(super::graph::alloc(
                &mut pending.objects,
                super::fw::buffer::PAGE_LIST_SIZE,
                super::object::Class::Shared,
                None,
                0,
                false,
            )?);
        }
        if pending.cached_records.is_none() {
            pending.cached_records = Some(super::graph::alloc(
                &mut pending.objects,
                PB_CACHED_SIZE,
                super::object::Class::FwCoherent,
                None,
                0,
                false,
            )?);
        }
        if pending.blocks.is_none() {
            pending.blocks = Some(super::graph::alloc(
                &mut pending.objects,
                super::fw::buffer::BLOCK_LIST_SIZE,
                super::object::Class::FwCoherent,
                None,
                0,
                false,
            )?);
        }
        if pending.set.is_none() {
            let nc_records = pending.nc_records.as_ref().ok_or(EINVAL)?;
            let pages = pending.pages.as_ref().ok_or(EINVAL)?;
            let cached_records = pending.cached_records.as_ref().ok_or(EINVAL)?;
            let blocks = pending.blocks.as_ref().ok_or(EINVAL)?;
            pending.set = Some(PbRecordSet {
                initbm: FwObject::view(cached_records, PB_INITBM_OFF, 0x20)?,
                ring: FwObject::view(nc_records, 0, 8)?,
                counter: FwObject::view(nc_records, 0x100, 0x40)?,
                misc: FwObject::view(nc_records, 0x200, 0x40)?,
                cached_records: cached_records.clone(),
                nc_records: nc_records.clone(),
                pages: pages.clone(),
                pages_gpu: pending.pages_gpu,
                blocks: blocks.clone(),
            });
        }
        if !pending.finished {
            pending.objects.finish_private()?;
            pending.finished = true;
        }
        let Some(pending) = inner.pending.take() else {
            return Err(EINVAL);
        };
        let Some(set) = pending.set else {
            return Err(EINVAL);
        };
        let _ = pending.objects;
        inner.next_pages_slot = inner.next_pages_slot.saturating_add(1);
        let entry = Arc::from(entry_slot.write(PbRecordEntry {
            set,
            in_use: AtomicBool::new(true),
            slot_exposed: AtomicU32::new(0),
            bound_blocks: AtomicU32::new(0),
            bound_heap_gva: AtomicU64::new(0),
            bound_layout_id_a: AtomicU32::new(0),
        }));
        let _ = inner.entries.push_within_capacity(entry.clone());
        let lease = Arc::from(lease_slot.write(PbRecordLease {
            entry,
            published_flights: AtomicU64::new(0),
            retired_flights: AtomicU64::new(0),
            quarantined: AtomicBool::new(false),
        }));
        Ok((lease, false))
    }
}

/// Lease on one [`PbRecordPool`] record set, shared by [`super::pools::PbEpoch`] and
/// [`super::pools::Pools`] until a newer `InitBM` overwrites `pb_mgr_table[parameter_id]`.
pub(crate) struct PbRecordLease {
    entry: Arc<PbRecordEntry>,
    published_flights: AtomicU64,
    retired_flights: AtomicU64,
    quarantined: AtomicBool,
}

impl PbRecordLease {
    /// Permanent heap-block binding of the underlying record set (`0` while unbound).
    pub(crate) fn bound_blocks(&self) -> u32 {
        self.entry.bound_blocks.load(Ordering::Acquire)
    }

    /// Whether any hardware PB slot of this record set has ever been exposed to firmware.
    pub(crate) fn is_bound(&self) -> bool {
        self.bound_blocks() != 0
    }

    /// Whether this record set can legally serve `(layout_id_a, heap_gva, heap_blocks)`.
    pub(crate) fn matches_binding(
        &self,
        layout_id_a: u32,
        heap_gva: u64,
        heap_blocks: u32,
    ) -> bool {
        let bound = self.bound_blocks();
        bound == 0
            || (bound == heap_blocks
                && self.entry.bound_heap_gva.load(Ordering::Acquire) == heap_gva
                && self.entry.bound_layout_id_a.load(Ordering::Acquire) == layout_id_a)
    }

    /// Whether hardware PB slot `k`'s `pb_mgr` in `cached_records` has already been exposed.
    pub(crate) fn slot_is_exposed(&self, k: usize) -> bool {
        k < super::hw::sizes::PB_SLOTS
            && (self.entry.slot_exposed.load(Ordering::Acquire) & (1u32 << k)) != 0
    }

    /// Permanently binds this record set to `(layout_id_a, heap_gva, heap_blocks)` and marks
    /// hardware PB slot `k`'s ASC-cached `pb_mgr` immutable to host writes.
    pub(crate) fn mark_slot_exposed(
        &self,
        k: usize,
        layout_id_a: u32,
        heap_gva: u64,
        heap_blocks: u32,
    ) {
        if k >= super::hw::sizes::PB_SLOTS || heap_blocks == 0 {
            return;
        }
        if self.entry.bound_blocks.load(Ordering::Acquire) == 0 {
            self.entry
                .bound_heap_gva
                .store(heap_gva, Ordering::Relaxed);
            self.entry
                .bound_layout_id_a
                .store(layout_id_a, Ordering::Relaxed);
            self.entry
                .bound_blocks
                .store(heap_blocks, Ordering::Release);
        }
        self.entry
            .slot_exposed
            .fetch_or(1u32 << k, Ordering::AcqRel);
    }

    /// Records a published render flight using this PB record set.
    pub(crate) fn publish(&self) {
        self.published_flights.fetch_add(1, Ordering::AcqRel);
    }

    /// Records a normal full retirement of a render flight using this PB record set.
    pub(crate) fn retire(&self) {
        self.retired_flights.fetch_add(1, Ordering::AcqRel);
    }

    /// Permanently prevents this record set from returning to [`PbRecordPool`].
    pub(crate) fn quarantine(&self) {
        self.quarantined.store(true, Ordering::Release);
    }

    /// Whether every flight published on this record set retired normally and it was never
    /// quarantined.
    pub(crate) fn settled(&self) -> bool {
        !self.quarantined.load(Ordering::Acquire)
            && self.published_flights.load(Ordering::Acquire)
                == self.retired_flights.load(Ordering::Acquire)
    }
}

impl core::ops::Deref for PbRecordLease {
    type Target = PbRecordSet;
    fn deref(&self) -> &Self::Target {
        &self.entry.set
    }
}

impl Drop for PbRecordLease {
    fn drop(&mut self) {
        if self.settled() {
            self.entry.in_use.store(false, Ordering::Release);
        }
    }
}

impl SharedComputeUmaInner {
    /// Commands of this manager published and not yet cleanly retired.
    pub(crate) fn outstanding(&self) -> u32 {
        self.outstanding.load(Ordering::Acquire)
    }

    /// `count` commands were published.
    pub(crate) fn note_published(&self, count: u32) {
        self.outstanding.fetch_add(count, Ordering::AcqRel);
    }

    /// `count` commands retired cleanly.
    pub(crate) fn note_retired(&self, count: u32) {
        let left = self.outstanding().saturating_sub(count);
        self.outstanding.store(left, Ordering::Release);
    }

    /// Initialises slot record `rec` for this manager, which has no command in flight: the
    /// manager image with the allocator cursors at their seed and COMPLETED at the host's
    /// submission count, so the firmware's next completion lines up with the next submission.
    /// The cursors the firmware saved into a record another manager displaced since are not
    /// host-readable, so they are not carried over. The pool is drained, and cursors
    /// at their seed describe its freelist exactly while the freelist still holds the seed
    /// ([`super::slots::uma_seed_intact`]) and the slot ledger's seed generation `seed_gen`
    /// has not advanced since the last seed or check. Otherwise seed the freelist afresh with
    /// the cursors. The pool rows are rewritten either way. Returns whether the freelist was
    /// seeded.
    pub(crate) fn init_record(&self, rec: usize, seed_gen: u64) -> Result<bool> {
        let record = self.records.get(rec).ok_or(EINVAL)?;
        let pool_state = self.pool_state.gva.ok_or(EINVAL)?;
        let page_list = self.page_list.gva.ok_or(EINVAL)?;
        let pool = self.pool.gva.ok_or(EINVAL)?;
        let reseed = if !self.bound.swap(true, Ordering::AcqRel) {
            // `new` seeded the freelist and pool rows, and nothing ran on them since.
            false
        } else if self.seed_gen.load(Ordering::Acquire) == seed_gen
            && super::slots::uma_seed_intact(&self.pool_state, pool, self.seeds)?
        {
            super::slots::init_uma_rows(&self.page_list, pool, self.seeds)?;
            false
        } else {
            super::slots::reseed_uma_pool(&self.pool_state, &self.page_list, pool, self.seeds)?;
            true
        };
        self.seed_gen.store(seed_gen, Ordering::Release);
        let mut image = super::fw::buffer::compute_uma_manager_image(
            record.va,
            self.uma_slot,
            pool_state,
            page_list,
            self.counter.va,
            self.seeds,
            super::rt::freelist_records(self.seeds),
        );
        let completed = super::fw::graph::manager::COMPLETED;
        image[completed..completed + 8]
            .copy_from_slice(&self.submitted.load(Ordering::Acquire).to_le_bytes());
        record.write(0, &image)?;
        Ok(reseed)
    }
}

/// Backing for one physical compute unit (`k`) of a VM, deferred-dropped independently so an
/// undisplaced last-retired owner lease on one CDM pipe never pins the VM's other compute units.
pub(crate) struct ComputeArena(crate::cleanup::Deferred<ComputeInner>);
impl core::ops::Deref for ComputeArena {
    type Target = ComputeInner;
    fn deref(&self) -> &Self::Target {
        &self.0
    }
}
pub(crate) struct ComputeInner {
    pub(crate) unit: ComputeSlot,
    _objects: Objects,
    // Mappings must disappear while their root still owns its ASID.
    _bind: mmu::VmBind,
    _live: Arc<super::vm::LiveToken>,
}
/// Compute units every VM gets with its first compute command; more are added
/// ([`Cache::prepare`]) once it submits compute back to back.
pub(crate) const BASE_COMPUTE_UNITS: usize = 2;

/// Back-to-back compute submissions (each within [`BURST_GAP_NS`] of the previous) after
/// which a VM gets its extension units; a single submission with [`BURST_COMMANDS`] compute
/// commands qualifies at once.
const BURST_SUBMITS: u32 = 3;
const BURST_GAP_NS: u64 = 2_000_000;
const BURST_COMMANDS: usize = 3;

impl ComputeArena {
    /// Freelist entries of the unit's UMA pool.
    pub(crate) fn seeds(&self) -> u32 {
        self.unit
            .private_uma
            .as_ref()
            .map_or(Placement::Base.seeds(), |u| u.seeds)
    }
    /// Allocates one self-contained compute unit at local VA index `local` bound to device-wide
    /// hardware ledger slot `hw_slot` (`local` and `placement` fix its client addresses; `hw_slot`
    /// selects its shared device-lifetime command records).
    #[expect(
        clippy::too_many_arguments,
        reason = "Constructs one per-unit compute arena with optional VM-shared UMA mode."
    )]
    fn new(
        factory: &Factory,
        bind: &mmu::VmBind,
        vm: &mmu::Vm,
        live: &Arc<super::vm::LiveToken>,
        local: usize,
        hw_slot: usize,
        placement: Placement,
        shared_uma: bool,
    ) -> Result<Arc<Self>> {
        let cmds = factory.compute_cmds(hw_slot)?;
        let mut objects = factory.objects(vm);
        let unit = if shared_uma {
            ComputeSlot::new_shared_in(&mut objects, factory, local as u64, &cmds)?
        } else {
            ComputeSlot::new_in(
                &mut objects,
                factory,
                local as u64,
                hw_slot as u32,
                placement,
                &cmds,
            )?
        };
        objects.finish_private()?;
        Ok(Arc::new(
            Self(crate::cleanup::Deferred::new(ComputeInner {
                unit,
                _objects: objects,
                _bind: bind.clone(),
                _live: live.clone(),
            })?),
            GFP_KERNEL,
        )?)
    }
}

/// Contiguous range of independently reference-counted [`ComputeArena`] units owned by a VM.
///
/// Each unit `k` owns its own `Arc<ComputeArena>` so `Cache::close()` and
/// `Slots::reclaim_closed()` release all unused or displaced units immediately even while a
/// CDM pipe retains one undisplaced last-retired unit until displacement.
pub(crate) struct ComputeUnitSet {
    units: KVec<Arc<ComputeArena>>,
    /// Device-wide compute ledger indices bound to local SCS units `0..SCS_COMPUTE_UNITS`, or
    /// `None` for contiguous base/extension sets whose local index equals the ledger index.
    hw_slots: Option<[usize; super::hw::sizes::SCS_COMPUTE_UNITS]>,
}
impl ComputeUnitSet {
    /// Units `range` in shared-UMA mode (`shared_uma == true`) or owning per-unit UMA pools.
    fn new(
        factory: &Factory,
        bind: &mmu::VmBind,
        vm: &mmu::Vm,
        live: &Arc<super::vm::LiveToken>,
        range: core::ops::Range<usize>,
        placement: Placement,
        shared_uma: bool,
    ) -> Result<Arc<Self>> {
        let mut units = KVec::with_capacity(range.len(), GFP_KERNEL)?;
        for k in range {
            units.push(
                ComputeArena::new(factory, bind, vm, live, k, k, placement, shared_uma)?,
                GFP_KERNEL,
            )?;
        }
        Ok(Arc::new(
            Self {
                units,
                hw_slots: None,
            },
            GFP_KERNEL,
        )?)
    }
    /// SCS-capable compute units mapped at local VA indices `0..SCS_COMPUTE_UNITS` and bound to
    /// device-wide healthy compute ledger indices `hw_slots`.
    fn new_scs(
        factory: &Factory,
        bind: &mmu::VmBind,
        vm: &mmu::Vm,
        live: &Arc<super::vm::LiveToken>,
        hw_slots: [usize; super::hw::sizes::SCS_COMPUTE_UNITS],
        seeds: u32,
    ) -> Result<Arc<Self>> {
        let mut units = KVec::with_capacity(super::hw::sizes::SCS_COMPUTE_UNITS, GFP_KERNEL)?;
        for (local, &hw_slot) in hw_slots.iter().enumerate() {
            units.push(
                ComputeArena::new(
                    factory,
                    bind,
                    vm,
                    live,
                    local,
                    hw_slot,
                    Placement::Scs { seeds },
                    false,
                )?,
                GFP_KERNEL,
            )?;
        }
        Ok(Arc::new(
            Self {
                units,
                hw_slots: Some(hw_slots),
            },
            GFP_KERNEL,
        )?)
    }
    fn len(&self) -> usize {
        self.units.len()
    }
    /// Freelist entries of the set's UMA pools (all its units share a placement).
    pub(crate) fn seeds(&self) -> u32 {
        self.units.first().map_or(0, |arena| arena.seeds())
    }
    fn unit(&self, idx: usize) -> Option<&ComputeSlot> {
        self.units.get(idx).map(|arena| &arena.unit)
    }
    fn arena(&self, idx: usize) -> Option<Arc<ComputeArena>> {
        self.units.get(idx).cloned()
    }
}

/// Render pass slots every VM gets with its first render command; extension slots
/// (`BASE_RENDER_SLOTS..hw::sizes::RENDER_SLOTS`) are grown lazily in bounded tiers once the VM
/// pipelines renders or submits multi-pass/burst frames.
pub(crate) const BASE_RENDER_SLOTS: usize = super::hw::sizes::BASE_RENDER_SLOTS;
/// Demand-grown extension render pass slot tiers (`BASE_RENDER_SLOTS..hw::sizes::RENDER_SLOTS`).
///
/// Each extension `PassSlot` backs 3.44 MiB (2 MiB TPC + 1 MiB tilemap + 448 KiB metadata and
/// scratch; its work images, microsequences and barriers are the device-lifetime [`RenderCmds`]
/// of its index). Growing in four bounded chunks keeps compositor and shallow desktop VMs on
/// Tier 0 (~20.6 MiB), keeps 20-31 pass workloads on Tier 2 without paying for 48 slots, and
/// keeps every tier's client-object batch well below `MAX_CLIENT` (512):
/// - Tier 0 (`2..8`, 6 slots, +20.63 MiB / 20.63 MiB cum): compositors, 2-6 pass frames.
/// - Tier 1 (`8..18`, 10 slots, +34.38 MiB / 55.00 MiB cum): moderate multi-pass bursts.
/// - Tier 2 (`18..32`, 14 slots, +48.13 MiB / 103.13 MiB cum): 20-31 pass pipelined frames.
/// - Tier 3 (`32..RENDER_SLOTS`, 16 slots, +55.00 MiB / 158.13 MiB cum at 48 slots): deep
///   multi-pass bursts (160 client mappings <= `MAX_CLIENT`).
pub(crate) const EXT_RENDER_TIERS: [(usize, usize); 4] = [
    (BASE_RENDER_SLOTS, 8),
    (8, 18),
    (18, 32),
    (32, super::hw::sizes::RENDER_SLOTS),
];
/// How many of [`EXT_RENDER_TIERS`] an idle VM keeps: without them, the frames it renders while a
/// worker backs the rest again ([`Cache::grow_ext`]) barely overlap.
const IDLE_RENDER_TIERS: usize = 1;
const _: () = assert!(EXT_RENDER_TIERS[0].0 == BASE_RENDER_SLOTS);
const _: () = assert!(EXT_RENDER_TIERS[0].1 == EXT_RENDER_TIERS[1].0);
const _: () = assert!(EXT_RENDER_TIERS[1].1 == EXT_RENDER_TIERS[2].0);
const _: () = assert!(EXT_RENDER_TIERS[2].1 == EXT_RENDER_TIERS[3].0);
const _: () = assert!(EXT_RENDER_TIERS[3].1 == super::hw::sizes::RENDER_SLOTS);
const BASE_PB_SLOTS: usize = super::hw::sizes::BASE_PB_SLOTS;
const EXT_PB_SLOTS: usize = super::hw::sizes::EXT_PB_SLOTS;
/// Demand-grown contiguous PB heap extensions within the 256 MiB
/// [`super::hw::client::PB_HEAP_SIZE`] window so steady 60/120 Hz single-pass clients stay on
/// the 64 MiB base heap while multi-pass and heavy 3D workloads expand to 128 MiB (Tier 0) and
/// 256 MiB (Tier 1) without TVB partial-render spills.
pub(crate) const PB_HEAP_EXT_TIERS: [(u32, u32); 2] =
    [(512, 1024), (1024, super::fw::buffer::MAX_BLOCKS)];
const _: () = assert!(PB_HEAP_EXT_TIERS[0].1 == PB_HEAP_EXT_TIERS[1].0);
const _: () = assert!(PB_HEAP_EXT_TIERS[1].1 == super::fw::buffer::MAX_BLOCKS);
const _: () = assert!(
    (PB_HEAP_EXT_TIERS[1].1 as u64) * super::fw::buffer::BLOCK_BYTES
        <= super::hw::client::PB_HEAP_SIZE
);
/// Single-submission render command count that expands Tier 0 extension slots immediately:
/// `BASE_RENDER_SLOTS` holds only one active render once displacement occupies a slot.
const RENDER_BURST_COMMANDS: usize = BASE_RENDER_SLOTS;
/// Minimum unreclaimable admission reserve (bytes) kept clear of best-effort render and PB heap
/// extensions so concurrent VMs and user buffer allocations are not crowded into `ENOMEM`.
const OPTIONAL_EXT_MEM_RESERVE_MIN: u64 = 512 * 1024 * 1024;
/// Minimum private `FW_ALLOC` VA headroom (bytes) kept clear of best-effort render and PB heap
/// extensions so new VMs and recovery PB slots do not exhaust the firmware aperture.
const OPTIONAL_EXT_FW_VA_RESERVE: u64 = 512 * 1024 * 1024;
/// Mapped backing bytes of one extension [`PassSlot`] (`k >= BASE_RENDER_SLOTS`): 2 MiB TPC,
/// 1 MiB tilemap, and 448 KiB of page-aligned metadata and scratch objects.
const EXT_PASS_SLOT_BYTES: u64 = super::hw::client::TPC_SLOT_SIZE
    + super::hw::client::TILEMAP_SLOT_SIZE
    + 0x20000
    + 3 * super::hw::PAGE
    + super::hw::PAGE
    + 0x10000
    + ((super::fw::buffer::SCENE_LIST_SIZE as u64 + super::hw::PAGE - 1) & !(super::hw::PAGE - 1))
    + 0x10000
    + 0x10000
    + ((super::fw::work::scene::SIZE as u64 + super::hw::PAGE - 1) & !(super::hw::PAGE - 1))
    + 2 * super::hw::PAGE;
/// `FW_ALLOC` VA span of one extension [`PassSlot`]: its 14 mapped objects plus a guard page each.
const EXT_PASS_SLOT_FW_VA_BYTES: u64 = EXT_PASS_SLOT_BYTES + 14 * super::hw::PAGE;
const _: () = assert!(EXT_PASS_SLOT_BYTES == 3_604_480);

/// Device-wide hints read locklessly in `SUBMIT` to size per-VM extension backing.
#[derive(Copy, Clone)]
pub(crate) struct PrepareHints<'a> {
    /// A base compute unit (`0..BASE_COMPUTE_UNITS`) is quarantined: allocate extension units.
    pub(crate) expand_compute_ext: bool,
    /// Bitmask of permanently quarantined device-wide compute units (`0..COMPUTE_UNITS`).
    pub(crate) quarantined_compute_mask: u64,
    /// Bitmask of permanently quarantined device-wide compute UMA slots (`0..COMPUTE_UMA_SLOTS`).
    pub(crate) quarantined_compute_uma_mask: u32,
    /// Round-robin cursor assigning a VM's shared compute UMA slot in `0..COMPUTE_UMA_SLOTS`.
    pub(crate) next_compute_uma_slot: &'a AtomicU32,
    /// Live open VMs currently holding each hardware compute UMA slot (`0..COMPUTE_UMA_SLOTS`).
    pub(crate) compute_uma_slot_users: &'a Arc<[AtomicU32; super::hw::sizes::COMPUTE_UMA_SLOTS]>,
    /// Bitmask of permanently quarantined device-wide render pass slots (`0..RENDER_SLOTS`): back
    /// extension tiers until enough slots outside it are backed.
    pub(crate) quarantined_render_mask: u64,
    /// Bitmask of permanently quarantined device-wide PB/UMA allocator slots (`0..PB_SLOTS`).
    pub(crate) quarantined_pb_mask: u32,
    /// Round-robin cursor assigning a VM's `[home, alt]` base PB/UMA slots in `0..WARM_PB_SLOTS`.
    pub(crate) next_pb_slot: &'a AtomicU32,
    /// Live open VMs owning a `RenderArena`, used for multi-VM pass-slot headroom.
    pub(crate) active_render_vms: &'a Arc<AtomicU32>,
    /// Pages of a new shared compute UMA pool ([`super::hw::Config::compute_seeds`]).
    pub(crate) compute_seeds: u32,
}

/// Live-VM occupancy lease on one hardware compute UMA slot (`0..COMPUTE_UMA_SLOTS`).
///
/// Held only by an open VM's [`Ready`] cache and released immediately on [`Cache::close`],
/// [`Ready::drop`], or quarantine migration so closed or migrated VMs never pin slot occupancy.
struct ComputeUmaOccupancy {
    users: Arc<[AtomicU32; super::hw::sizes::COMPUTE_UMA_SLOTS]>,
    slot_idx: usize,
}
impl ComputeUmaOccupancy {
    fn acquire(
        users: &Arc<[AtomicU32; super::hw::sizes::COMPUTE_UMA_SLOTS]>,
        slot_idx: usize,
    ) -> Self {
        users[slot_idx].fetch_add(1, Ordering::AcqRel);
        Self {
            users: users.clone(),
            slot_idx,
        }
    }
}
impl Drop for ComputeUmaOccupancy {
    fn drop(&mut self) {
        let prev = self.users[self.slot_idx].fetch_sub(1, Ordering::AcqRel);
        debug_assert!(prev != 0);
    }
}

/// Picks one non-quarantined hardware compute UMA slot in `0..COMPUTE_UMA_SLOTS`, rotating from
/// `start`. Prefers an unoccupied healthy slot (`slot_users[slot] == 0`) so live compute VMs never
/// share a hardware UMA slot while any healthy slot is free; when more than
/// `COMPUTE_UMA_SLOTS - quarantined` live compute VMs are open concurrently, selects the
/// least-loaded healthy slot.
fn pick_compute_uma_slot(
    start: usize,
    quarantined_mask: u32,
    slot_users: &[AtomicU32; super::hw::sizes::COMPUTE_UMA_SLOTS],
) -> Result<usize> {
    let n = super::hw::sizes::COMPUTE_UMA_SLOTS;
    let mut best: Option<(usize, u32)> = None;
    for offset in 0..n {
        let slot = (start + offset) % n;
        if (quarantined_mask & (1u32 << slot)) != 0 {
            continue;
        }
        let users = slot_users[slot].load(Ordering::Acquire);
        if users == 0 {
            return Ok(slot);
        }
        if best.is_none_or(|(_, prev)| users < prev) {
            best = Some((slot, users));
        }
    }
    best.map(|(slot, _)| slot).ok_or(EIO)
}

/// Selects `SCS_COMPUTE_UNITS` distinct hardware compute ledger indices for a VM's SCS compute
/// set, skipping held or permanently quarantined compute units and compute UMA slots. Scans from
/// `0` up so pipe-0-exclusive units (`0..PIPE1_COMPUTE_START`) are preferred before falling back
/// to `PIPE1_COMPUTE_START..limit`.
fn pick_scs_compute_slots(
    quarantined_compute_mask: u64,
    quarantined_compute_uma_mask: u32,
    max_units: usize,
) -> [usize; super::hw::sizes::SCS_COMPUTE_UNITS] {
    let blocked = quarantined_compute_mask | u64::from(quarantined_compute_uma_mask);
    let limit = max_units
        .min(super::hw::sizes::COMPUTE_UNITS)
        .min(super::hw::sizes::COMPUTE_UMA_SLOTS)
        .max(super::hw::sizes::SCS_COMPUTE_UNITS);
    let mut out = [0usize; super::hw::sizes::SCS_COMPUTE_UNITS];
    let mut found = 0usize;
    for k in 0..limit {
        if (blocked & (1u64 << k)) == 0 {
            out[found] = k;
            found += 1;
            if found == out.len() {
                return out;
            }
        }
    }
    for k in 0..limit {
        if !out[..found].contains(&k) {
            out[found] = k;
            found += 1;
            if found == out.len() {
                return out;
            }
        }
    }
    out
}

/// Selects `[home, alt]` distinct physical PB/UMA allocator slots for a new `RenderArena`,
/// starting round-robin from `start % WARM_PB_SLOTS` and skipping permanently quarantined slots
/// in `quarantined_mask`. Scans `0..WARM_PB_SLOTS` first, then `WARM_PB_SLOTS..PB_SLOTS`, so
/// both base and `render_scs` VMs always start with two healthy PB slots after recovery.
fn pick_base_pb_slots(start: usize, quarantined_mask: u32) -> [usize; BASE_PB_SLOTS] {
    let warm = super::hw::sizes::WARM_PB_SLOTS;
    let total = super::hw::sizes::PB_SLOTS;
    let mut out = [0usize; BASE_PB_SLOTS];
    let mut found = 0usize;
    for i in 0..warm {
        let slot = (start + i) % warm;
        if (quarantined_mask & (1u32 << slot)) == 0 {
            out[found] = slot;
            found += 1;
            if found == out.len() {
                return out;
            }
        }
    }
    for slot in warm..total {
        if (quarantined_mask & (1u32 << slot)) == 0 {
            out[found] = slot;
            found += 1;
            if found == out.len() {
                return out;
            }
        }
    }
    for i in 0..total {
        let slot = (start + i) % total;
        if !out[..found].contains(&slot) {
            out[found] = slot;
            found += 1;
            if found == out.len() {
                return out;
            }
        }
    }
    out
}

/// Updates the consecutive-compute burst counter and reports whether this submission
/// qualifies to allocate extension compute units (`compute_ext`).
///
/// If a base compute unit (`0..BASE_COMPUTE_UNITS`) has been permanently quarantined, fresh
/// single-command VMs must expand immediately so they can claim a healthy extension unit and
/// displace the remaining retired base unit rather than hitting `compute_exhausted_within(2)`.
fn should_expand_compute_ext(
    last_compute_ns: &mut u64,
    burst: &mut u32,
    now: u64,
    computes: usize,
    base_quarantined: bool,
) -> bool {
    *burst = if *last_compute_ns != 0 && now.wrapping_sub(*last_compute_ns) < BURST_GAP_NS {
        burst.saturating_add(1)
    } else {
        0
    };
    *last_compute_ns = now;
    base_quarantined || *burst >= BURST_SUBMITS || computes >= BURST_COMMANDS
}

/// Updates the consecutive-render burst counter and returns the target render pass slot count
/// (`BASE_RENDER_SLOTS..=hw::sizes::RENDER_SLOTS`) this VM should have backed before admission.
///
/// Steady 60/120 Hz single-pass depth-1 clients finish each frame before the next arrives
/// (`active_passes == 0`, `render_count == 1`, inter-frame gap >= `BURST_GAP_NS`) and stay
/// on the two base pass slots (~48.9 MiB). Extension tiers grow on demand: Tier 0 (`2..8`,
/// +20.6 MiB) allocates when a base pass slot is quarantined, a VM overlaps an in-flight render,
/// submits a multi-pass command stream (`render_count >= BASE_RENDER_SLOTS`), or sustains a
/// sub-2 ms back-to-back burst; higher tiers allocate only when live passes plus this submission
/// and one displacement slot exceed the currently backed capacity.
fn target_render_slots(
    last_render_ns: &mut u64,
    render_burst: &mut u32,
    now: u64,
    render_count: usize,
    active_passes: u32,
    base_quarantined: bool,
    current_slots: usize,
) -> usize {
    *render_burst = if *last_render_ns != 0 && now.wrapping_sub(*last_render_ns) < BURST_GAP_NS {
        render_burst.saturating_add(1)
    } else {
        0
    };
    *last_render_ns = now;
    let live_need = (active_passes as usize)
        .saturating_add(render_count)
        .saturating_add(1);
    let want = if current_slots <= BASE_RENDER_SLOTS {
        if base_quarantined
            || active_passes != 0
            || *render_burst >= BURST_SUBMITS
            || render_count >= RENDER_BURST_COMMANDS
        {
            live_need.max(BASE_RENDER_SLOTS + 1)
        } else {
            BASE_RENDER_SLOTS
        }
    } else {
        live_need
    };
    let mut target = current_slots.max(BASE_RENDER_SLOTS);
    for &(start, end) in &EXT_RENDER_TIERS {
        if target >= want {
            break;
        }
        if target < end && want > start {
            target = end;
        }
    }
    target.min(super::hw::sizes::RENDER_SLOTS)
}

/// The fewest backed render pass slots, `backed` or a higher tier's end, of which `want` are not in
/// `quarantined`; when no tier gets there, the fewest that hold the most such slots.
///
/// A quarantined slot is never claimed again: it only stops counting as capacity here. Without
/// this, a VM backed up to a tier whose slots are all quarantined could never render
/// (`Slots::render_exhausted_within`), though higher tiers have free slots.
fn skip_quarantined_render_slots(backed: usize, want: usize, quarantined: u64) -> usize {
    if quarantined == 0 {
        return backed;
    }
    let healthy = |n: usize| (0..n).filter(|&k| quarantined & (1u64 << k) == 0).count();
    let mut target = backed;
    for &(_, end) in &EXT_RENDER_TIERS {
        if healthy(target) >= want {
            break;
        }
        if healthy(end) > healthy(target) {
            target = end;
        }
    }
    target
}

/// Minimum render pass slot backing needed to keep [`BASE_RENDER_SLOTS`] healthy
/// (non-quarantined) pass slots for forward progress under memory or `FW_ALLOC` VA pressure.
///
/// Only extension tiers strictly below this ceiling bypass [`optional_ext_admitted`];
/// quarantining slots that do not reduce the healthy base slot count never exempts normal
/// overlapping or multi-pass render growth from the admission reserves.
fn quarantine_required_render_slots(quarantined: u64) -> usize {
    skip_quarantined_render_slots(BASE_RENDER_SLOTS, BASE_RENDER_SLOTS, quarantined)
}

/// Like [`target_render_slots`], returning `(effective_target, single_vm_target)`.
///
/// When `active_render_vms` reaches Tier 0's pass-slot ceiling (`EXT_RENDER_TIERS[0].1 == 8`)
/// and this VM is already bursting (`single_vm_target > BASE_RENDER_SLOTS`), `effective_target`
/// expands up to Tier 1 (`EXT_RENDER_TIERS[1].1 == 18`) so up to 16 concurrent render VMs each
/// keep a warm pass slot without cross-VM full-scrub thrashing. Steady 60/120 Hz single-pass
/// clients stay at `BASE_RENDER_SLOTS`, and `single_vm_target` keeps `PB_HEAP_EXT_TIERS` gated
/// on actual single-VM pass demand so multi-VM light renders do not expand to 256 MiB PB heaps.
///
/// `effective_target` then counts only the slots outside `quarantined` against the live passes,
/// this submission and one displacement slot ([`skip_quarantined_render_slots`]): two slots outside
/// it are enough for one of them to become claimable once the engine drains.
fn target_render_slots_for(
    last_render_ns: &mut u64,
    render_burst: &mut u32,
    now: u64,
    render_count: usize,
    active_passes: u32,
    quarantined: u64,
    current_slots: usize,
    single_vm_slots: usize,
    active_render_vms: u32,
) -> (usize, usize) {
    let base_quarantined = quarantined & ((1u64 << BASE_RENDER_SLOTS) - 1) != 0;
    let single = target_render_slots(
        last_render_ns,
        render_burst,
        now,
        render_count,
        active_passes,
        base_quarantined,
        single_vm_slots.max(BASE_RENDER_SLOTS),
    );
    let mut target = current_slots.max(single);
    if single > BASE_RENDER_SLOTS && (active_render_vms as usize) >= EXT_RENDER_TIERS[0].1 {
        let multi_need = (active_render_vms as usize)
            .saturating_add(1)
            .min(EXT_RENDER_TIERS[1].1);
        for &(start, end) in &EXT_RENDER_TIERS[..2] {
            if target >= multi_need {
                break;
            }
            if target < end && multi_need > start {
                target = end;
            }
        }
    }
    let live_need = (active_passes as usize)
        .saturating_add(render_count)
        .saturating_add(1);
    let target = skip_quarantined_render_slots(
        target.min(super::hw::sizes::RENDER_SLOTS),
        live_need,
        quarantined,
    );
    (target, single)
}

/// Unreclaimable admission reserve kept free for mandatory base arenas and user allocations under
/// an active memory `limit`: 25% of `limit`, floored at [`OPTIONAL_EXT_MEM_RESERVE_MIN`] and
/// capped at half of `limit`.
const fn optional_ext_mem_reserve(limit: u64) -> u64 {
    let quarter = limit / 4;
    let floor = if quarter < OPTIONAL_EXT_MEM_RESERVE_MIN {
        OPTIONAL_EXT_MEM_RESERVE_MIN
    } else {
        quarter
    };
    let half = limit / 2;
    if floor > half {
        half
    } else {
        floor
    }
}

/// Mapped backing bytes and `FW_ALLOC` VA span for a `slots`-wide [`RenderExtArena`] tier.
const fn render_ext_tier_bytes(slots: usize) -> (u64, u64) {
    (
        slots as u64 * EXT_PASS_SLOT_BYTES,
        slots as u64 * EXT_PASS_SLOT_FW_VA_BYTES,
    )
}

/// Mapped backing bytes and `FW_ALLOC` VA span for a `blocks`-wide [`PbHeapExtArena`] chunk.
const fn pb_heap_ext_tier_bytes(blocks: u32) -> (u64, u64) {
    let bytes = blocks as u64 * super::fw::buffer::BLOCK_BYTES;
    (bytes, bytes + super::hw::PAGE)
}

/// Whether a best-effort render or PB heap extension of `(mem_bytes, fw_va_bytes)` fits within
/// the remaining unreclaimable admission headroom and private `FW_ALLOC` VA reserve.
fn optional_ext_admitted(
    mem_headroom: crate::memacct::Headroom,
    fw_va_remaining: u64,
    mem_bytes: u64,
    fw_va_bytes: u64,
) -> bool {
    if fw_va_remaining < fw_va_bytes.saturating_add(OPTIONAL_EXT_FW_VA_RESERVE) {
        return false;
    }
    for (remaining, limit) in [mem_headroom.device, mem_headroom.client]
        .into_iter()
        .flatten()
    {
        if remaining < mem_bytes.saturating_add(optional_ext_mem_reserve(limit)) {
            return false;
        }
    }
    true
}

/// Whether a VM should expand `PB_HEAP_EXT_TIERS[tier_idx]`.
///
/// Low-concurrency workloads keep the tier pairing (`single_slots >= EXT_RENDER_TIERS[tier_idx].1`)
/// so heavy 3D scenes and single-pass TVB workloads expand to 128 MiB / 256 MiB without partial
/// render spills. Once `active_render_vms` reaches Tier 0's pass-slot ceiling (`8`), single-pass
/// light renders stay on their 64 MiB base PB heap unless the VM has submitted overlapping or
/// multi-pass renders.
fn pb_heap_ext_eligible(
    single_slots: usize,
    tier_idx: usize,
    active_render_vms: u32,
    has_multipass_demand: bool,
) -> bool {
    if single_slots < EXT_RENDER_TIERS[tier_idx].1 {
        return false;
    }
    if (active_render_vms as usize) >= EXT_RENDER_TIERS[0].1 && !has_multipass_demand {
        return false;
    }
    true
}

pub(crate) struct RenderArena(crate::cleanup::Deferred<RenderInner>);
impl core::ops::Deref for RenderArena {
    type Target = RenderInner;
    fn deref(&self) -> &Self::Target {
        &self.0
    }
}
/// The SCS-capable render allocators of a render arena and the mappings they own.
pub(crate) struct ScsPools {
    pub(crate) pools: PoolSet,
    _objects: Objects,
}

pub(crate) struct RenderInner {
    pub(crate) passes: KVec<PassSlot>,
    pub(crate) ct: Option<Arc<super::object::FwObject>>,
    pub(crate) pools: PoolSet,
    /// Device-wide physical PB/UMA allocator slots `[home, alt]` bound to `pools.unit(0..2)`.
    pub(crate) base_pb_slots: [usize; BASE_PB_SLOTS],
    /// [`PoolSet::scs`], with the VM's first render that has scratch. Held with the arena, so
    /// a pass slot's owner lease keeps it too. Dropped before the arena's own mappings.
    pub(crate) scs: SetOnce<ScsPools>,
    pub(crate) tpc_dirty: [AtomicU64; BASE_RENDER_SLOTS],
    pub(crate) tilemap_dirty: [AtomicU64; BASE_RENDER_SLOTS],
    pub(crate) tilemap_last: [AtomicU64; BASE_RENDER_SLOTS],
    pub(crate) tilemap_clean: [AtomicU64; BASE_RENDER_SLOTS],
    pub(crate) heap_dirty: [AtomicU64; BASE_RENDER_SLOTS],
    pub(crate) ct_meta_dirty: [AtomicU64; BASE_RENDER_SLOTS],
    _objects: Objects,
    _bind: mmu::VmBind,
    _live: Arc<super::vm::LiveToken>,
}
/// Per-pass dirty and pre-cleaned WC byte spans for one render pass slot.
#[derive(Copy, Clone)]
pub(crate) struct PassDirty<'a> {
    pub(crate) tpc: &'a AtomicU64,
    pub(crate) tilemap: &'a AtomicU64,
    pub(crate) tilemap_last: &'a AtomicU64,
    pub(crate) tilemap_clean: &'a AtomicU64,
    pub(crate) heap: &'a AtomicU64,
    pub(crate) ct_meta: &'a AtomicU64,
}
impl RenderArena {
    fn new(
        factory: &Factory,
        bind: &mmu::VmBind,
        vm: &mmu::Vm,
        live: &Arc<super::vm::LiveToken>,
        base_pb_slots: [usize; BASE_PB_SLOTS],
    ) -> Result<Arc<Self>> {
        let mut objects = factory.objects(vm);
        let mut passes = KVec::with_capacity(BASE_RENDER_SLOTS, GFP_KERNEL)?;
        for k in 0..BASE_RENDER_SLOTS {
            let cmds = factory.pass_cmds(k)?;
            passes.push(
                PassSlot::new(&mut objects, k as u64, 1, &cmds, factory.cluster_meta_size)?,
                GFP_KERNEL,
            )?;
        }
        let ct = if factory.cluster_meta_size > 0 {
            Some(super::graph::alloc(
                &mut objects,
                super::hw::client::CT_SIZE as usize,
                super::object::Class::Shared,
                super::graph::Client::nc(super::hw::client::CT),
                0,
                false,
            )?)
        } else {
            None
        };
        let pools = PoolSet::new_with_slots_shrinkable(&mut objects, factory, vm, base_pb_slots)?;
        objects.finish_private()?;
        Ok(Arc::new(
            Self(crate::cleanup::Deferred::new(RenderInner {
                passes,
                ct,
                pools,
                base_pb_slots,
                scs: SetOnce::new(),
                tpc_dirty: [const { AtomicU64::new(0) }; BASE_RENDER_SLOTS],
                tilemap_dirty: [const { AtomicU64::new(0) }; BASE_RENDER_SLOTS],
                tilemap_last: [const { AtomicU64::new(0) }; BASE_RENDER_SLOTS],
                tilemap_clean: [const { AtomicU64::new(0) }; BASE_RENDER_SLOTS],
                heap_dirty: [const { AtomicU64::new(0) }; BASE_RENDER_SLOTS],
                ct_meta_dirty: [const { AtomicU64::new(0) }; BASE_RENDER_SLOTS],
                _objects: objects,
                _bind: bind.clone(),
                _live: live.clone(),
            })?),
            GFP_KERNEL,
        )?)
    }
    /// Creates the SCS-capable render allocators with pools of `seeds.pool` entries unless
    /// they exist. Existing ones must hold `seeds.needed`: once the hardware may hold them they
    /// cannot grow (E2BIG). Called under the VM cache's construction mutex, before any job uses
    /// them.
    fn ensure_scs(&self, factory: &Factory, vm: &mmu::Vm, seeds: super::rt::ScsSeeds) -> Result {
        if let Some(scs) = self.scs.as_ref() {
            return if scs.pools.seeds() >= seeds.needed {
                Ok(())
            } else {
                Err(E2BIG)
            };
        }
        let mut objects = factory.objects(vm);
        let pools = self.pools.scs(&mut objects, factory, seeds.pool)?;
        objects.finish_private()?;
        // The construction mutex excludes a second populate.
        if !self.scs.populate(ScsPools {
            pools,
            _objects: objects,
        }) {
            return Err(EBUSY);
        }
        Ok(())
    }
    pub(crate) fn set_dirty(&self, k: usize, tpc: u64, tilemap: u64) -> Result {
        let pass = self.passes.get(k).ok_or(EINVAL)?;
        if tpc > pass.tpc.size as u64 || tilemap > pass.tilemap.size as u64 {
            return Err(E2BIG);
        }
        self.tpc_dirty[k].fetch_max(tpc, Ordering::Relaxed);
        self.tilemap_dirty[k].fetch_max(tilemap, Ordering::Relaxed);
        self.tilemap_last[k].store(tilemap, Ordering::Relaxed);
        self.tilemap_clean[k].store(0, Ordering::Relaxed);
        self.heap_dirty[k].fetch_max(0x200, Ordering::Relaxed);
        Ok(())
    }
    /// True when any base allocator unit owns a shrinkable render UMA pool currently above 8 MiB.
    pub(crate) fn uma_can_shrink(&self) -> bool {
        (0..BASE_PB_SLOTS)
            .any(|k| self.pools.unit(k).is_some_and(|u| u.uma_can_shrink()))
    }
    /// Shrinks every firmware-cache-safe shrinkable base render UMA pool on this arena from
    /// 32 MiB down to 8 MiB. Caller holds `Cache::ready`.
    #[inline(never)]
    fn shrink_uma(
        &self,
        shared: &Shared,
        active_render_passes: &AtomicU32,
        preparing_renders: &AtomicU32,
        renders_unpublished: bool,
    ) {
        for k in 0..BASE_PB_SLOTS {
            let Some(unit) = self.pools.unit(k) else {
                continue;
            };
            let result = unit.uma_shrink_idle(
                active_render_passes,
                preparing_renders,
                renders_unpublished,
                |f| shared.with_uma_fw_safe(unit, f),
            );
            if result.is_err() {
                super::pools::UMA_SHRINK.fails.fetch_add(1, Ordering::Relaxed);
            }
        }
    }
    /// Restores every shrunk base render UMA pool. Caller holds `Cache::ready` and accepts no
    /// render after an error. Out of line so `Cache::prepare` keeps its stack frame small.
    #[inline(never)]
    fn regrow_uma(&self, shared: &Shared, factory: &Factory, vm: &mmu::Vm) -> Result {
        for k in 0..BASE_PB_SLOTS {
            let Some(unit) = self.pools.unit(k) else {
                continue;
            };
            unit.uma_regrow(factory, vm, |f| shared.with_uma_fw_safe(unit, f))
                .inspect_err(|_| {
                    super::pools::UMA_SHRINK
                        .fails
                        .fetch_add(1, Ordering::Relaxed);
                })?;
        }
        Ok(())
    }
}

/// One demand-grown tier of extension render pass slots (`slots`), allocated lazily so idle,
/// single-pass, and shallow multi-pass VMs back only the tiers their concurrency requires.
pub(crate) struct RenderExtArena(crate::cleanup::Deferred<RenderExtInner>);
impl core::ops::Deref for RenderExtArena {
    type Target = RenderExtInner;
    fn deref(&self) -> &Self::Target {
        &self.0
    }
}
pub(crate) struct RenderExtInner {
    pub(crate) start: usize,
    pub(crate) passes: KVec<PassSlot>,
    pub(crate) tpc_dirty: KVec<AtomicU64>,
    pub(crate) tilemap_dirty: KVec<AtomicU64>,
    pub(crate) tilemap_last: KVec<AtomicU64>,
    pub(crate) tilemap_clean: KVec<AtomicU64>,
    pub(crate) heap_dirty: KVec<AtomicU64>,
    pub(crate) ct_meta_dirty: KVec<AtomicU64>,
    _objects: Objects,
    _bind: mmu::VmBind,
    _live: Arc<super::vm::LiveToken>,
}
impl RenderExtArena {
    fn new(
        factory: &Factory,
        bind: &mmu::VmBind,
        vm: &mmu::Vm,
        live: &Arc<super::vm::LiveToken>,
        slots: core::ops::Range<usize>,
    ) -> Result<Arc<Self>> {
        let count = slots.len();
        let mut objects = factory.objects(vm);
        let mut passes = KVec::with_capacity(count, GFP_KERNEL)?;
        let mut tpc_dirty = KVec::with_capacity(count, GFP_KERNEL)?;
        let mut tilemap_dirty = KVec::with_capacity(count, GFP_KERNEL)?;
        let mut tilemap_last = KVec::with_capacity(count, GFP_KERNEL)?;
        let mut tilemap_clean = KVec::with_capacity(count, GFP_KERNEL)?;
        let mut heap_dirty = KVec::with_capacity(count, GFP_KERNEL)?;
        let mut ct_meta_dirty = KVec::with_capacity(count, GFP_KERNEL)?;
        for k in slots.clone() {
            let cmds = factory.pass_cmds(k)?;
            passes.push(
                PassSlot::new(&mut objects, k as u64, 1, &cmds, factory.cluster_meta_size)?,
                GFP_KERNEL,
            )?;
            tpc_dirty.push(AtomicU64::new(0), GFP_KERNEL)?;
            tilemap_dirty.push(AtomicU64::new(0), GFP_KERNEL)?;
            tilemap_last.push(AtomicU64::new(0), GFP_KERNEL)?;
            tilemap_clean.push(AtomicU64::new(0), GFP_KERNEL)?;
            heap_dirty.push(AtomicU64::new(0), GFP_KERNEL)?;
            ct_meta_dirty.push(AtomicU64::new(0), GFP_KERNEL)?;
        }
        objects.finish_private()?;
        Ok(Arc::new(
            Self(crate::cleanup::Deferred::new(RenderExtInner {
                start: slots.start,
                passes,
                tpc_dirty,
                tilemap_dirty,
                tilemap_last,
                tilemap_clean,
                heap_dirty,
                ct_meta_dirty,
                _objects: objects,
                _bind: bind.clone(),
                _live: live.clone(),
            })?),
            GFP_KERNEL,
        )?)
    }
}

/// One lazily allocated recovery PB/UMA allocator slot (`WARM_PB_SLOTS..PB_SLOTS`),
/// mapped at per-VM local VA index `BASE_PB_SLOTS..MAX_VM_PB_SLOTS` and sharing the VM's base PB
/// heap so non-fault VMs pay zero extra allocator memory.
pub(crate) struct PoolExtArena(crate::cleanup::Deferred<PoolExtInner>);
impl core::ops::Deref for PoolExtArena {
    type Target = PoolExtInner;
    fn deref(&self) -> &Self::Target {
        &self.0
    }
}
pub(crate) struct PoolExtInner {
    pub(crate) allocator: super::pools::Allocator,
    _objects: Objects,
    _bind: mmu::VmBind,
    _live: Arc<super::vm::LiveToken>,
}
impl PoolExtArena {
    fn new(
        factory: &Factory,
        bind: &mmu::VmBind,
        vm: &mmu::Vm,
        live: &Arc<super::vm::LiveToken>,
        local_idx: usize,
        hw_slot: usize,
        heap: &Arc<super::object::FwObject>,
    ) -> Result<Arc<Self>> {
        let mut objects = factory.objects(vm);
        let allocator = super::pools::Allocator::new_at(
            &mut objects,
            factory,
            local_idx as u64,
            hw_slot as u32,
            heap,
            Placement::Base,
        )?;
        objects.finish_private()?;
        Ok(Arc::new(
            Self(crate::cleanup::Deferred::new(PoolExtInner {
                allocator,
                _objects: objects,
                _bind: bind.clone(),
                _live: live.clone(),
            })?),
            GFP_KERNEL,
        )?)
    }
}

/// One demand-grown contiguous PB heap chunk extending the VM's base [`PoolSet`] heap within the
/// 256 MiB `PB_HEAP_SIZE` GPU VA window without unmapping any in-flight lower range.
pub(crate) struct PbHeapExtArena(crate::cleanup::Deferred<PbHeapExtInner>);
impl core::ops::Deref for PbHeapExtArena {
    type Target = PbHeapExtInner;
    fn deref(&self) -> &Self::Target {
        &self.0
    }
}
pub(crate) struct PbHeapExtInner {
    pub(crate) blocks: u32,
    _heap: Arc<super::object::FwObject>,
    _objects: Objects,
    _bind: mmu::VmBind,
    _live: Arc<super::vm::LiveToken>,
}
impl PbHeapExtArena {
    fn new(
        factory: &Factory,
        bind: &mmu::VmBind,
        vm: &mmu::Vm,
        live: &Arc<super::vm::LiveToken>,
        start_block: u32,
        blocks: u32,
    ) -> Result<Arc<Self>> {
        let mut objects = factory.objects(vm);
        let heap = super::pools::alloc_pb_heap_chunk(&mut objects, start_block, blocks)?;
        objects.finish_private()?;
        Ok(Arc::new(
            Self(crate::cleanup::Deferred::new(PbHeapExtInner {
                blocks,
                _heap: heap,
                _objects: objects,
                _bind: bind.clone(),
                _live: live.clone(),
            })?),
            GFP_KERNEL,
        )?)
    }
}

/// Keeps the arenas owning a retained PB/UMA allocator slot and its backed PB heap tiers alive
/// through displacement. The wrapped `Arc`s are held solely for their `Drop` lifetime and never
/// read back.
#[derive(Clone)]
#[allow(dead_code)]
pub(crate) enum PbOwnerArena {
    Base(
        Arc<RenderArena>,
        [Option<Arc<PbHeapExtArena>>; PB_HEAP_EXT_TIERS.len()],
    ),
    Ext(
        Arc<RenderArena>,
        Arc<PoolExtArena>,
        [Option<Arc<PbHeapExtArena>>; PB_HEAP_EXT_TIERS.len()],
    ),
}

/// Keeps the arena owning a retained pass slot alive through displacement.
#[derive(Clone)]
pub(crate) enum PassOwnerArena {
    Base(Arc<RenderArena>),
    Ext(Arc<RenderExtArena>),
}

impl PassOwnerArena {
    /// Returns the pass slot and its dirty/clean WC span trackers for global slot `k`.
    pub(crate) fn pass_and_dirty(&self, k: usize) -> Option<(&PassSlot, PassDirty<'_>)> {
        match self {
            Self::Base(arena) => Some((
                arena.passes.get(k)?,
                PassDirty {
                    tpc: arena.tpc_dirty.get(k)?,
                    tilemap: arena.tilemap_dirty.get(k)?,
                    tilemap_last: arena.tilemap_last.get(k)?,
                    tilemap_clean: arena.tilemap_clean.get(k)?,
                    heap: arena.heap_dirty.get(k)?,
                    ct_meta: arena.ct_meta_dirty.get(k)?,
                },
            )),
            Self::Ext(arena) => {
                let idx = k.checked_sub(arena.start)?;
                Some((
                    arena.passes.get(idx)?,
                    PassDirty {
                        tpc: arena.tpc_dirty.get(idx)?,
                        tilemap: arena.tilemap_dirty.get(idx)?,
                        tilemap_last: arena.tilemap_last.get(idx)?,
                        tilemap_clean: arena.tilemap_clean.get(idx)?,
                        heap: arena.heap_dirty.get(idx)?,
                        ct_meta: arena.ct_meta_dirty.get(idx)?,
                    },
                ))
            }
        }
    }
}

#[derive(Default)]
struct Ready {
    compute: Option<Arc<ComputeUnitSet>>,
    /// Units from [`BASE_COMPUTE_UNITS`] on, for a VM that keeps compute queued.
    compute_ext: Option<Arc<ComputeUnitSet>>,
    /// Single VM-shared compute UMA descriptor, counter, and 32 MiB pool for non-SCS compute.
    compute_uma: Option<Arc<SharedComputeUma>>,
    /// Live-VM occupancy lease for `compute_uma`; released on close, drop, or quarantine migration.
    compute_uma_occ: Option<ComputeUmaOccupancy>,
    /// Next per-VM client VA window index (`0..COMPUTE_UNITS`) for `SharedComputeUma` allocation.
    compute_uma_va_idx: usize,
    /// SCS-capable units, for jobs with compute scratch.
    compute_scs: Option<Arc<ComputeUnitSet>>,
    render: Option<Arc<RenderArena>>,
    /// Demand-grown extension render pass tiers (`EXT_RENDER_TIERS`).
    render_ext: [Option<Arc<RenderExtArena>>; EXT_RENDER_TIERS.len()],
    /// Demand-grown contiguous PB heap extension tiers (`PB_HEAP_EXT_TIERS`).
    pb_heap_ext: [Option<Arc<PbHeapExtArena>>; PB_HEAP_EXT_TIERS.len()],
    /// How many of the tiers in `render_ext` and `pb_heap_ext` new renders may use. An idle VM
    /// stops using all of them; those that can't be released yet stay here until they can or
    /// until the VM needs them again.
    render_tiers: usize,
    heap_tiers: usize,
    /// Hold the pass slots and the PB heap at the base ones for the first renders after an idle
    /// time.
    slot_hold: idle_ext::SlotHold,
    heap_hold: idle_ext::HeapHold,
    /// How a VM that gave tiers back gets them again ([`Cache::grow_ext`]).
    grow: idle_ext::Grow,
    /// Single-VM render pass slot target (excluding multi-VM Tier 1 expansion), gating
    /// `PB_HEAP_EXT_TIERS` so concurrent light-render VMs do not allocate 256 MiB PB heaps.
    single_vm_render_slots: usize,
    /// True once this VM has submitted overlapping or multi-pass renders, used to gate optional
    /// PB heap expansion under high multi-VM concurrency.
    has_multipass_demand: bool,
    /// Device-wide count of open rendering VMs; decremented once on `Cache::close()` or drop.
    render_vm_counter: Option<Arc<AtomicU32>>,
    /// Last compute submission and the back-to-back run it continues.
    last_compute_ns: u64,
    burst: u32,
    /// Last render submission and the back-to-back run it continues.
    last_render_ns: u64,
    render_burst: u32,
}
impl Ready {
    fn base_heap_blocks(&self) -> u32 {
        self.render.as_ref().map_or(0, |base| base.pools.heap_blocks())
    }
    /// The backed tiers of pass slots and of the PB heap.
    fn backed_tiers(&self) -> [usize; 2] {
        let base = self.base_heap_blocks();
        let heap = self.pb_heap_ext.iter().zip(&PB_HEAP_EXT_TIERS);
        [
            self.render_ext.iter().take_while(|t| t.is_some()).count(),
            heap.take_while(|(t, &(_, end))| t.is_some() || base >= end)
                .count(),
        ]
    }
}
/// A tier of demand-grown render memory that [`Cache::grow_ext`] built.
enum GrownTier {
    Slots(Arc<RenderExtArena>),
    Heap(Arc<PbHeapExtArena>),
}
impl Drop for Ready {
    fn drop(&mut self) {
        if let Some(counter) = self.render_vm_counter.take() {
            counter.fetch_sub(1, Ordering::AcqRel);
        }
    }
}
const MAX_PB_HEAP_SIZES: usize = 4;
/// [`Cache::late_pb`] states.
const LATE_PB_IDLE: u8 = 0;
const LATE_PB_ADDING: u8 = 1;
const LATE_PB_FAILED: u8 = 2;
const _: () = assert!(1 + PB_HEAP_EXT_TIERS.len() <= MAX_PB_HEAP_SIZES);

struct Standby {
    /// Never-exposed epochs kept on standby for this VM's queued renders.
    /// Invariant: while open or while `reserved > 0`, `epochs.len() >= reserved as usize`,
    /// and every reserved heap size is satisfied by matching bound or unbound epochs.
    epochs: KVec<Arc<PbEpoch>>,
    /// Accepted, not-yet-published render commands of this VM.
    reserved: u32,
    /// Per-`pb_heap_blocks` breakdown of `reserved` across the VM's monotonic heap-growth tiers.
    reserved_sizes: [(u32, u32); MAX_PB_HEAP_SIZES],
    /// `SUBMIT` callers currently sleeping on `standby_available`.
    waiters: u32,
}

impl Standby {
    fn reserved_for(&self, heap_blocks: u32) -> u32 {
        self.reserved_sizes
            .iter()
            .find_map(|&(sz, count)| (sz == heap_blocks && heap_blocks != 0).then_some(count))
            .unwrap_or(0)
    }

    #[allow(dead_code)]
    fn add_reserved(&mut self, heap_blocks: u32, count: u32) {
        self.reserved += count;
        if heap_blocks == 0 || count == 0 {
            return;
        }
        if let Some(slot) = self
            .reserved_sizes
            .iter_mut()
            .find(|(sz, _)| *sz == heap_blocks)
        {
            slot.1 += count;
        } else if let Some(slot) = self.reserved_sizes.iter_mut().find(|(_, c)| *c == 0) {
            *slot = (heap_blocks, count);
        }
    }

    fn sub_reserved(&mut self, heap_blocks: u32, count: u32) {
        self.reserved = self.reserved.saturating_sub(count);
        if heap_blocks == 0 || count == 0 {
            return;
        }
        if let Some(slot) = self
            .reserved_sizes
            .iter_mut()
            .find(|(sz, _)| *sz == heap_blocks)
        {
            slot.1 = slot.1.saturating_sub(count);
            if slot.1 == 0 {
                slot.0 = 0;
            }
        }
    }

    fn bound_count(&self, heap_blocks: u32) -> usize {
        self.epochs
            .iter()
            .filter(|e| e.unexposed() && e.bound_blocks() == heap_blocks)
            .count()
    }

    fn unbound_deficit(&self, exclude: u32) -> usize {
        let mut need = 0usize;
        for &(sz, count) in &self.reserved_sizes {
            if sz != 0 && sz != exclude && count != 0 {
                need += (count as usize).saturating_sub(self.bound_count(sz));
            }
        }
        need
    }

    #[allow(dead_code)]
    fn compat_deficit(&self, target_heap_blocks: u32, add_count: u32) -> usize {
        let b_target = self.bound_count(target_heap_blocks);
        let r_target = self.reserved_for(target_heap_blocks) as usize;
        let unbound = self.bound_count(0);
        let other_unbound_need = self.unbound_deficit(target_heap_blocks);
        let free_unbound = unbound.saturating_sub(other_unbound_need);
        (r_target + add_count as usize).saturating_sub(b_target + free_unbound)
    }

    fn pop_evictable(&mut self, only_incompatible_with: Option<u32>) -> Option<Arc<PbEpoch>> {
        if let Some(target) = only_incompatible_with {
            let idx = self.epochs.iter().position(|e| {
                let b = e.bound_blocks();
                b != 0 && b != target && self.bound_count(b) > self.reserved_for(b) as usize
            })?;
            return Some(self.epochs.swap_remove(idx));
        }
        if let Some(idx) = self.epochs.iter().position(|e| !e.unexposed()) {
            return Some(self.epochs.swap_remove(idx));
        }
        if let Some(idx) = self.epochs.iter().position(|e| {
            let b = e.bound_blocks();
            b != 0 && self.bound_count(b) > self.reserved_for(b) as usize
        }) {
            return Some(self.epochs.swap_remove(idx));
        }
        if self.bound_count(0) > self.unbound_deficit(0) {
            if let Some(idx) = self.epochs.iter().position(|e| e.bound_blocks() == 0) {
                return Some(self.epochs.swap_remove(idx));
            }
        }
        None
    }
}

#[pin_data]
pub(crate) struct Cache {
    #[pin]
    ready: Mutex<Ready>,
    /// Shared per-VM standby pool of never-exposed PB epochs. Each holds the VM, which
    /// holds this cache: [`Self::close`] drains surplus epochs immediately and the remaining
    /// reserved epochs as accepted renders finish.
    #[pin]
    standby: SpinLockIrq<Standby>,
    /// Wakes `SUBMIT` callers waiting for standby reservation headroom.
    #[pin]
    standby_available: CondVar,
    /// The VM's client closed: no arena or surplus spare is kept here any more.
    closed: AtomicBool,
    /// Recovery PB/UMA allocator slots (`WARM_PB_SLOTS..PB_SLOTS`), added under `ready` after
    /// hangs. The engine takes them from here for renders it accepted before they were added.
    #[pin]
    pb_ext: SpinLock<[Option<Arc<PoolExtArena>>; EXT_PB_SLOTS]>,
    /// [`LATE_PB_IDLE`], [`LATE_PB_ADDING`] (a recovery slot for an accepted render is being
    /// added off the device lock) or [`LATE_PB_FAILED`] (none could be added).
    late_pb: AtomicU8,
    /// [`Self::grow_ext`] ended.
    #[pin]
    grow_ended: CondVar,
    /// Render passes across prepared jobs on this VM that have not yet retired and dropped.
    active_render_passes: AtomicU32,
    /// `Cache::prepare` render calls that have exited `ready` and not yet incremented
    /// `active_render_passes`, preventing idle UMA shrink from racing in that window.
    preparing_renders: AtomicU32,
    /// Monotonic timestamp (ns) when `active_render_passes` last drained to zero (0 if active).
    render_idle_since_ns: AtomicU64,
    pub(crate) factory: Factory,
    bind: mmu::VmBind,
    live: Arc<super::vm::LiveToken>,
    budget: Arc<super::budget::Budget>,
    shared: Arc<Shared>,
}
struct RenderPrepGuard<'a>(&'a Cache);
impl<'a> RenderPrepGuard<'a> {
    fn enter(cache: &'a Cache) -> Self {
        cache.preparing_renders.fetch_add(1, Ordering::AcqRel);
        Self(cache)
    }
}
impl Drop for RenderPrepGuard<'_> {
    fn drop(&mut self) {
        self.0.preparing_renders.fetch_sub(1, Ordering::AcqRel);
    }
}
impl Cache {
    pub(crate) fn new(
        factory: Factory,
        bind: mmu::VmBind,
        live: Arc<super::vm::LiveToken>,
        shared: Arc<Shared>,
    ) -> Result<Arc<Self>> {
        let budget = super::budget::Budget::new()?;
        let epochs = KVec::with_capacity(super::budget::LIMIT as usize, GFP_KERNEL)?;
        Arc::pin_init(
            pin_init!(Self { ready <- new_mutex!(Ready::default(), "g16::resources"),
            standby <- new_spinlock_irq!(
                Standby {
                    epochs,
                    reserved: 0,
                    reserved_sizes: [(0, 0); MAX_PB_HEAP_SIZES],
                    waiters: 0,
                },
                "g16::spare_epochs"
            ),
            standby_available <- new_condvar!(),
            closed: AtomicBool::new(false),
            pb_ext <- new_spinlock!([const { None }; EXT_PB_SLOTS], "g16::pb_ext"),
            late_pb: AtomicU8::new(LATE_PB_IDLE),
            grow_ended <- new_condvar!(),
            active_render_passes: AtomicU32::new(0),
            preparing_renders: AtomicU32::new(0),
            render_idle_since_ns: AtomicU64::new(0),
            factory, bind, live, budget, shared }),
            GFP_KERNEL,
        )
    }

    /// Pops one never-exposed standby epoch compatible with `heap_blocks` for a fresh InitBM
    /// publication, preferring an exact bound match before taking an unbound epoch.
    fn take_standby_for(&self, heap_blocks: u32) -> Result<Arc<PbEpoch>> {
        let mut standby = self.standby.lock();
        if let Some(idx) = standby
            .epochs
            .iter()
            .rposition(|e| e.unexposed() && e.bound_blocks() == heap_blocks)
        {
            return Ok(standby.epochs.swap_remove(idx));
        }
        if let Some(idx) = standby
            .epochs
            .iter()
            .rposition(|e| e.unexposed() && e.bound_blocks() == 0)
        {
            return Ok(standby.epochs.swap_remove(idx));
        }
        Err(EINVAL)
    }

    /// Returns a never-exposed epoch whose publication was deferred or failed before visibility.
    fn return_standby(&self, epoch: Arc<PbEpoch>) {
        if !epoch.unexposed() {
            return;
        }
        let overflow = {
            let mut standby = self.standby.lock();
            let keep = if self.closed.load(Ordering::Acquire) {
                standby.reserved as usize
            } else {
                super::budget::LIMIT as usize
            };
            if standby.epochs.len() < keep {
                standby.epochs.push_within_capacity(epoch).err().map(|e| e.0)
            } else {
                Some(epoch)
            }
        };
        drop(overflow);
    }

    /// Releases `count` reserved render credits and trims any surplus standby epochs outside
    /// the spinlock (each `PbEpoch` defers its own unmap, so dropping here never sleeps).
    fn release_reserved(&self, count: u32, heap_blocks: u32) {
        if count == 0 {
            return;
        }
        let (mut wake, reclaim, excess) = {
            let mut standby = self.standby.lock();
            standby.sub_reserved(heap_blocks, count);
            let wake = standby.waiters != 0;
            let closed = self.closed.load(Ordering::Acquire);
            let reclaim = closed && standby.reserved == 0;
            let keep = if closed {
                standby.reserved as usize
            } else {
                (standby.reserved as usize).max(SPARE_EPOCHS)
            };
            let excess = if standby.epochs.len() > keep {
                standby.pop_evictable(None)
            } else {
                None
            };
            (wake, reclaim, excess)
        };
        if let Some(excess) = excess {
            drop(excess);
            // Subsequent iterations only trim remaining surplus; count was already subtracted.
            loop {
                let more = {
                    let mut standby = self.standby.lock();
                    wake |= standby.waiters != 0;
                    let keep = if self.closed.load(Ordering::Acquire) {
                        standby.reserved as usize
                    } else {
                        (standby.reserved as usize).max(SPARE_EPOCHS)
                    };
                    if standby.epochs.len() > keep {
                        standby.pop_evictable(None)
                    } else {
                        None
                    }
                };
                if more.is_none() {
                    break;
                }
                drop(more);
            }
        }
        if wake {
            self.standby_available.notify_all();
        }
        if reclaim {
            self.shared.wake_closed_vm_reclaim();
        }
    }

    fn release_render_passes(&self, count: u32) {
        let previous = self.active_render_passes.fetch_sub(count, Ordering::AcqRel);
        debug_assert!(previous >= count);
        if previous == count {
            self.render_idle_since_ns
                .store(super::engine::now_ns(), Ordering::Release);
        }
    }

    /// Shrinks this VM's full (`8192`-page / 32 MiB) base render UMA pools to `2048` pages (8 MiB)
    /// once it has been render-idle for `shrink_ms`, where firmware can't reach the descriptor,
    /// and releases its demand-grown render memory ([`Self::release_idle_ext`]).
    /// Returns the milliseconds left of that time if the VM is still counting it down. A pool
    /// that can't shrink yet is tried again `shrink_ms` after later GPU work (`run_poll()`).
    ///
    /// Lock order: `self.ready` -> `shared.state` (matching `prepare()`).
    #[inline(never)]
    pub(crate) fn shrink_idle_uma(
        &self,
        vm: &Arc<VmState>,
        shared: &Shared,
        now: u64,
        shrink_ms: u32,
    ) -> Option<u32> {
        let mut ready = self.ready.lock();
        if vm.status.get() != 0 || vm.vm.is_closed() || self.closed.load(Ordering::Acquire) {
            return None;
        }
        let arena = ready.render.clone()?;
        let has_ext = ready.render_ext[IDLE_RENDER_TIERS..]
            .iter()
            .any(Option::is_some)
            || ready.pb_heap_ext.iter().any(Option::is_some);
        if !has_ext && !ready.grow.running() && !arena.uma_can_shrink() {
            return None;
        }
        let renders_unpublished = self.renders_unpublished();
        // Zero until the VM's first render retires.
        let since = self.render_idle_since_ns.load(Ordering::Acquire);
        if since == 0
            || self.active_render_passes.load(Ordering::Acquire) != 0
            || self.preparing_renders.load(Ordering::Acquire) != 0
            || renders_unpublished
        {
            return None;
        }
        if !super::pools::uma_shrink::idle_long(since, now, shrink_ms) {
            return Some(
                super::pools::uma_shrink::remaining_idle_ms(since, now, shrink_ms).max(50),
            );
        }
        ready.grow.cancel();
        arena.shrink_uma(
            shared,
            &self.active_render_passes,
            &self.preparing_renders,
            renders_unpublished,
        );
        if has_ext {
            self.release_idle_ext(&mut ready, vm, shared, arena.pools.heap_blocks());
        }
        None
    }

    /// Stops this idle VM's next renders from using its demand-grown pass slot tiers (beyond the
    /// first [`IDLE_RENDER_TIERS`]) and PB heap,
    /// and releases what the hardware is done with: pass slot tiers, highest first, once another
    /// render displaced each of their slots, and the PB heap beyond `base_blocks` once
    /// [`super::pools::Pools::release_idle_heap`] allows. What the VM needs again
    /// [`Self::prepare`] takes back, or has allocated anew ([`Self::grow_ext`]).
    ///
    /// The caller holds `Cache::ready` and saw no render prepared, accepted or in flight, so none
    /// can start before this returns.
    #[inline(never)]
    fn release_idle_ext(
        &self,
        ready: &mut Ready,
        vm: &Arc<VmState>,
        shared: &Shared,
        base_blocks: u32,
    ) {
        let heap_grown = ready.pb_heap_ext.iter().any(Option::is_some);
        let backed = ready.render_ext.each_ref().map(Option::is_some);
        let Some((keep_tiers, heap_free)) = shared.with_unharmed_firmware(|fw| {
            let mut keep = EXT_RENDER_TIERS.len();
            while keep > IDLE_RENDER_TIERS {
                let (start, end) = EXT_RENDER_TIERS[keep - 1];
                if backed[keep - 1] && !fw.slots.release_idle_passes(vm.id, start..end) {
                    break;
                }
                keep -= 1;
            }
            let heap_free = heap_grown && fw.pools.release_idle_heap(vm, base_blocks);
            (keep, heap_free)
        }) else {
            return;
        };
        ready.render_tiers = ready.render_tiers.min(IDLE_RENDER_TIERS);
        ready.heap_tiers = 0;
        ready.single_vm_render_slots = 0;
        ready.has_multipass_demand = false;
        ready.render_burst = 0;
        ready.grow.gave_back();
        ready.slot_hold.start();
        if heap_grown {
            ready.heap_hold.start();
        }
        let mut released = 0;
        for tier in ready.render_ext[keep_tiers..].iter_mut() {
            if let Some(tier) = tier.take() {
                released += render_ext_tier_bytes(tier.passes.len()).0;
            }
        }
        if heap_free {
            for tier in ready.pb_heap_ext.iter_mut() {
                if let Some(tier) = tier.take() {
                    released += pb_heap_ext_tier_bytes(tier.blocks).0;
                }
            }
        }
        super::pools::UMA_SHRINK
            .ext_released
            .fetch_add(released, Ordering::Relaxed);
    }

    /// Whether accepted renders still hold standby reservations, that is, are not yet
    /// published ([`Prepared::commit_render`]) or dropped.
    pub(crate) fn renders_unpublished(&self) -> bool {
        self.standby.lock().reserved != 0
    }

    /// The VM's client closed. Lets go of the arenas and surplus standby epochs: accepted
    /// renders keep only the exact standby count they reserved until they finish, and hardware
    /// slots hold their own last-owner leases.
    pub(crate) fn close(&self) {
        self.closed.store(true, Ordering::Release);
        loop {
            let excess = {
                let mut standby = self.standby.lock();
                let keep = standby.reserved as usize;
                if standby.epochs.len() > keep {
                    standby.pop_evictable(None)
                } else {
                    None
                }
            };
            if excess.is_none() {
                break;
            }
            drop(excess);
        }
        self.standby_available.notify_all();
        let ready = {
            let mut ready = self.ready.lock();
            if let Some(counter) = ready.render_vm_counter.take() {
                counter.fetch_sub(1, Ordering::AcqRel);
            }
            let pb_ext = core::mem::take(&mut *self.pb_ext.lock());
            (
                ready.compute.take(),
                ready.compute_ext.take(),
                ready.compute_uma.take(),
                ready.compute_uma_occ.take(),
                ready.compute_scs.take(),
                ready.render.take(),
                core::mem::take(&mut ready.render_ext),
                core::mem::take(&mut ready.pb_heap_ext),
                pb_ext,
            )
        };
        drop(ready);
    }

    /// Adds recovery PB/UMA allocator slots (`WARM_PB_SLOTS..PB_SLOTS`) outside `quarantined`
    /// until `base`'s and their healthy slots number [`BASE_PB_SLOTS`]. Callers hold `ready`.
    /// Best effort: returns how many it added.
    fn grow_pb_ext(&self, base: &RenderArena, vm: &mmu::Vm, quarantined: u32) -> usize {
        let healthy_slot = |slot: usize| (quarantined & (1u32 << slot)) == 0;
        let present = self.pb_ext.lock().each_ref().map(Option::is_some);
        let mut healthy = base
            .base_pb_slots
            .iter()
            .filter(|&&slot| healthy_slot(slot))
            .count()
            + (0..EXT_PB_SLOTS)
                .filter(|&idx| present[idx] && healthy_slot(super::hw::sizes::WARM_PB_SLOTS + idx))
                .count();
        let mut added = 0;
        for idx in 0..EXT_PB_SLOTS {
            let hw_slot = super::hw::sizes::WARM_PB_SLOTS + idx;
            if healthy >= BASE_PB_SLOTS {
                break;
            }
            if present[idx] || !healthy_slot(hw_slot) {
                continue;
            }
            // Best effort: without recovery slots, keep prior PB slots.
            let Ok(ext) = PoolExtArena::new(
                &self.factory,
                &self.bind,
                vm,
                &self.live,
                BASE_PB_SLOTS + idx,
                hw_slot,
                base.pools.heap(),
            ) else {
                break;
            };
            self.pb_ext.lock()[idx] = Some(ext);
            healthy += 1;
            added += 1;
        }
        added
    }

    /// Adds a recovery PB/UMA allocator slot for a render of `vm` that the engine accepted
    /// before a quarantine left it none to take ([`Prepared::pb_stranded`]), then has the engine
    /// look at it again. Runs off the device lock. A strand leaves the VM at most one healthy
    /// slot (of two healthy idle slots one is displaced), so this adds one at least, if any.
    fn add_late_pb(&self, vm: &VmState) {
        let added = {
            let ready = self.ready.lock();
            match ready.render.as_ref() {
                Some(base)
                    if vm.status.get() == 0
                        && !vm.vm.is_closed()
                        && !self.closed.load(Ordering::Acquire) =>
                {
                    let quarantined = self.shared.quarantined_pb_mask.load(Ordering::Acquire);
                    self.grow_pb_ext(base, &vm.vm, quarantined)
                }
                _ => 0,
            }
        };
        let state = if added != 0 {
            LATE_PB_IDLE
        } else {
            LATE_PB_FAILED
        };
        self.late_pb.store(state, Ordering::Release);
        self.shared.wake_publish();
    }

    /// Whether VM `vm` may be given more memory off its submits.
    fn may_grow(&self, vm: &VmState) -> bool {
        vm.status.get() == 0
            && !vm.vm.is_closed()
            && !self.closed.load(Ordering::Acquire)
            && !self.shared.crashed.load(Ordering::Acquire)
            && !self.shared.sleeping.load(Ordering::Acquire)
    }

    /// Whether `vm` may have a best-effort extension of `(mem_bytes, fw_va_bytes)`.
    fn ext_admitted(&self, vm: &VmState, (mem_bytes, fw_va_bytes): (u64, u64)) -> bool {
        optional_ext_admitted(
            crate::memacct::LEDGER
                .unreclaimable_headroom(vm.vm.memory_client().map(core::ops::Deref::deref)),
            self.factory.fw_va_remaining(),
            mem_bytes,
            fw_va_bytes,
        )
    }

    /// Starts [`Self::grow_ext`] for a VM that wants back what it released. `false` if that is
    /// not possible now.
    fn start_grow_ext(self: &Arc<Self>, vm: &Arc<VmState>) -> bool {
        if !self.may_grow(vm) {
            return false;
        }
        let (owner, vm) = (self.clone(), vm.clone());
        self.shared
            .grow_wq
            .try_spawn(GFP_KERNEL, move || owner.grow_ext(&vm))
            .is_ok()
    }

    /// Gives a VM that released demand-grown tiers while idle the ones it wants again. Runs in a
    /// worker, one per VM, as building one takes several milliseconds: `ready` is not held
    /// meanwhile, and the VM's renders use what it has. A tier no longer wanted once it is built
    /// (the VM closed, failed or went idle again) is dropped, and unmapped before the VM goes.
    fn grow_ext(&self, vm: &VmState) {
        let mut added = false;
        loop {
            let (tier, base_blocks) = {
                let mut ready = self.ready.lock();
                let next = ready.grow.next(ready.backed_tiers());
                let Some(next) = next.filter(|_| self.may_grow(vm)) else {
                    ready.grow.stopped();
                    break;
                };
                (next, ready.base_heap_blocks())
            };
            let built = self.build_ext(vm, tier, base_blocks);
            let mut ready = self.ready.lock();
            if !self.may_grow(vm) || ready.grow.next(ready.backed_tiers()) != Some(tier) {
                drop(ready);
                continue;
            }
            let bytes = match built {
                Some(GrownTier::Slots(arena)) => {
                    let bytes = render_ext_tier_bytes(arena.passes.len()).0;
                    ready.render_ext[tier.1] = Some(arena);
                    bytes
                }
                Some(GrownTier::Heap(arena)) => {
                    let bytes = pb_heap_ext_tier_bytes(arena.blocks).0;
                    ready.pb_heap_ext[tier.1] = Some(arena);
                    bytes
                }
                None => {
                    ready.grow.refused(super::engine::now_ns());
                    continue;
                }
            };
            drop(ready);
            added = true;
            super::pools::UMA_SHRINK
                .ext_regrown
                .fetch_add(bytes, Ordering::Relaxed);
        }
        self.grow_ended.notify_all();
        if added {
            // The VM may have rendered for the last time meanwhile.
            self.shared
                .arm_uma_shrink(super::pools::uma_shrink::IDLE_SHRINK_MS);
        }
    }

    /// Allocates and maps `tier` of `vm`, a kind and an index ([`idle_ext::Grow::next`]), charged
    /// to the VM's client as in its submits. `None` if it can't be had.
    fn build_ext(&self, vm: &VmState, tier: (usize, usize), base_blocks: u32) -> Option<GrownTier> {
        let build = || match tier {
            (idle_ext::SLOTS, idx) => {
                let (start, end) = EXT_RENDER_TIERS[idx];
                if !self.ext_admitted(vm, render_ext_tier_bytes(end - start)) {
                    return None;
                }
                let slots = start..end;
                RenderExtArena::new(&self.factory, &self.bind, &vm.vm, &self.live, slots)
                    .ok()
                    .map(GrownTier::Slots)
            }
            (_, idx) => {
                let (start, end) = PB_HEAP_EXT_TIERS[idx];
                let start = start.max(base_blocks);
                let blocks = end - start;
                if !self.ext_admitted(vm, pb_heap_ext_tier_bytes(blocks)) {
                    return None;
                }
                PbHeapExtArena::new(
                    &self.factory,
                    &self.bind,
                    &vm.vm,
                    &self.live,
                    start,
                    blocks,
                )
                .ok()
                .map(GrownTier::Heap)
            }
        };
        match vm.vm.memory_client() {
            Some(client) => client.charging(build),
            None => build(),
        }
    }

    pub(crate) fn prepare(
        self: &Arc<Self>,
        vm: &Arc<VmState>,
        commands: &[Command],
        hints: PrepareHints<'_>,
    ) -> Result<Prepared> {
        let computes = commands
            .iter()
            .filter(|c| matches!(c, Command::Compute(_)))
            .count();
        let compute = computes != 0;
        let render_count: u32 = commands
            .iter()
            .filter(|c| matches!(c, Command::Render(_)))
            .count()
            .try_into()?;
        let render = render_count != 0;
        let has_mesh_output = commands
            .iter()
            .any(|c| matches!(c, Command::Render(r) if r.mesh_output()));
        // Scratch is sized on top of a pool's base pages: such a job runs on SCS-capable
        // storage, for all its commands of that engine, whose pools hold the largest of them.
        let scs = |engine: fn(&Command) -> bool| {
            commands
                .iter()
                .filter(|&c| engine(c))
                .map(Command::scs)
                .fold(super::rt::ScsSeeds::NONE, |a, b| super::rt::ScsSeeds {
                    needed: a.needed.max(b.needed),
                    pool: a.pool.max(b.pool).max(b.needed),
                })
        };
        let compute_seeds = scs(|c| matches!(c, Command::Compute(_)));
        let render_seeds = scs(|c| matches!(c, Command::Render(_)));
        let compute_scs = compute_seeds.needed != 0;
        let render_scs = render_seeds.needed != 0;
        let mut _render_prep: Option<RenderPrepGuard<'_>> = None;
        let (compute, compute_ext, compute_uma, render_arena, render_ext, pb_heap_ext, pb_ext) = {
            // Never held by publication, completion, recovery or standby waits, so close() and
            // SUBMITs never block. A held render waits for it (add_late_pb): no GPU wait under it.
            let mut ready = self.ready.lock();
            // After a hang the VM may need the tier being built to render at all: end that, and
            // build the tier here.
            while render
                && ready.grow.running()
                && quarantine_required_render_slots(hints.quarantined_render_mask)
                    > BASE_RENDER_SLOTS
            {
                ready.grow.cancel();
                self.grow_ended.wait(&mut ready);
            }
            if vm.status.get() != 0 || vm.vm.is_closed() || self.closed.load(Ordering::Acquire) {
                return Err(EIO);
            }
            if compute && !compute_scs {
                let needs_uma = ready.compute_uma.as_ref().is_none_or(|u| {
                    (hints.quarantined_compute_uma_mask & (1u32 << u.uma_slot_idx)) != 0
                });
                if needs_uma {
                    let pool_va_idx = ready.compute_uma_va_idx;
                    if pool_va_idx >= super::hw::sizes::compute_uma_windows(hints.compute_seeds) {
                        return Err(EIO);
                    }
                    let start =
                        hints.next_compute_uma_slot.fetch_add(1, Ordering::Relaxed) as usize;
                    let slot_idx = pick_compute_uma_slot(
                        start,
                        hints.quarantined_compute_uma_mask,
                        hints.compute_uma_slot_users,
                    )?;
                    let fresh = SharedComputeUma::new(
                        &self.factory,
                        &self.bind,
                        &vm.vm,
                        &self.live,
                        slot_idx,
                        pool_va_idx,
                        hints.compute_seeds,
                    )?;
                    let occ = ComputeUmaOccupancy::acquire(hints.compute_uma_slot_users, slot_idx);
                    ready.compute_uma_va_idx = pool_va_idx + 1;
                    ready.compute_uma = Some(fresh);
                    ready.compute_uma_occ = Some(occ);
                }
                if ready.compute.is_none() {
                    ready.compute = Some(ComputeUnitSet::new(
                        &self.factory,
                        &self.bind,
                        &vm.vm,
                        &self.live,
                        0..BASE_COMPUTE_UNITS,
                        Placement::Base,
                        true,
                    )?);
                }
            }
            if compute_scs {
                match ready.compute_scs.as_ref().map(|set| set.seeds()) {
                    None => {
                        let hw_slots = pick_scs_compute_slots(
                            hints.quarantined_compute_mask,
                            hints.quarantined_compute_uma_mask,
                            super::params::compute_units(),
                        );
                        ready.compute_scs = Some(ComputeUnitSet::new_scs(
                            &self.factory,
                            &self.bind,
                            &vm.vm,
                            &self.live,
                            hw_slots,
                            compute_seeds.pool,
                        )?);
                    }
                    // The units cannot grow once the hardware may hold them.
                    Some(seeds) if seeds < compute_seeds.needed => return Err(E2BIG),
                    Some(_) => {}
                }
            }
            if compute && !compute_scs && ready.compute_ext.is_none() {
                let units = super::params::compute_units();
                if units > BASE_COMPUTE_UNITS {
                    // SAFETY: ktime_get has no preconditions.
                    let now = unsafe { kernel::bindings::ktime_get() } as u64;
                    let state = &mut *ready;
                    if should_expand_compute_ext(
                        &mut state.last_compute_ns,
                        &mut state.burst,
                        now,
                        computes,
                        hints.expand_compute_ext,
                    ) {
                        // Best effort: without them the VM keeps the base compute units.
                        state.compute_ext = ComputeUnitSet::new(
                            &self.factory,
                            &self.bind,
                            &vm.vm,
                            &self.live,
                            BASE_COMPUTE_UNITS..units,
                            Placement::Base,
                            true,
                        )
                        .ok();
                    }
                }
            }
            if render && ready.render.is_none() {
                let start = hints.next_pb_slot.fetch_add(1, Ordering::Relaxed) as usize;
                let base_pb_slots = pick_base_pb_slots(start, hints.quarantined_pb_mask);
                ready.render = Some(RenderArena::new(
                    &self.factory,
                    &self.bind,
                    &vm.vm,
                    &self.live,
                    base_pb_slots,
                )?);
                if ready.render_vm_counter.is_none() {
                    hints.active_render_vms.fetch_add(1, Ordering::AcqRel);
                    ready.render_vm_counter = Some(hints.active_render_vms.clone());
                }
            }
            if render_scs {
                ready.render.as_ref().ok_or(EINVAL)?.ensure_scs(
                    &self.factory,
                    &vm.vm,
                    render_seeds,
                )?;
            }
            if render {
                if let Some(base) = ready.render.as_ref() {
                    self.grow_pb_ext(base, &vm.vm, hints.quarantined_pb_mask);
                }
                let active_passes = self.active_render_passes.load(Ordering::Acquire);
                let active_vms = hints.active_render_vms.load(Ordering::Acquire);
                if active_passes != 0
                    || (render_count as usize) >= RENDER_BURST_COMMANDS
                    || has_mesh_output
                {
                    ready.has_multipass_demand = true;
                }
                let idle = super::pools::uma_shrink::idle_long(
                    self.render_idle_since_ns.load(Ordering::Acquire),
                    super::engine::now_ns(),
                    super::pools::uma_shrink::IDLE_SHRINK_MS,
                );
                ready.slot_hold.note_renders(render_count, idle);
                ready.heap_hold.note_renders(render_count, idle);
                let quarantine_min_slots =
                    quarantine_required_render_slots(hints.quarantined_render_mask);
                let current_slots = BASE_RENDER_SLOTS
                    + ready
                        .render_ext
                        .iter()
                        .take(ready.render_tiers)
                        .take_while(|tier| tier.is_some())
                        .flatten()
                        .map(|tier| tier.passes.len())
                        .sum::<usize>();
                if current_slots < super::hw::sizes::RENDER_SLOTS {
                    // SAFETY: ktime_get has no preconditions.
                    let now = unsafe { kernel::bindings::ktime_get() } as u64;
                    let state = &mut *ready;
                    let (target, single_target) = target_render_slots_for(
                        &mut state.last_render_ns,
                        &mut state.render_burst,
                        now,
                        render_count as usize,
                        active_passes,
                        hints.quarantined_render_mask,
                        current_slots,
                        state.single_vm_render_slots,
                        active_vms,
                    );
                    state.single_vm_render_slots = state.single_vm_render_slots.max(single_target);
                    for (idx, &(start, end)) in EXT_RENDER_TIERS.iter().enumerate() {
                        if start >= target {
                            break;
                        }
                        let required_for_quarantine = start < quarantine_min_slots;
                        if state.slot_hold.active() && !required_for_quarantine {
                            break;
                        }
                        if state.render_ext[idx].is_none() {
                            if state.grow.background() && !required_for_quarantine {
                                let tiers = EXT_RENDER_TIERS.iter().filter(|t| t.0 < target);
                                state.grow.want(idle_ext::SLOTS, tiers.count());
                                break;
                            }
                            if !required_for_quarantine
                                && !self.ext_admitted(vm, render_ext_tier_bytes(end - start))
                            {
                                break;
                            }
                            // Best effort: stop on allocation failure, keeping lower tiers.
                            state.render_ext[idx] = RenderExtArena::new(
                                &self.factory,
                                &self.bind,
                                &vm.vm,
                                &self.live,
                                start..end,
                            )
                            .ok();
                            if state.render_ext[idx].is_none() {
                                break;
                            }
                        }
                        state.render_tiers = state.render_tiers.max(idx + 1);
                    }
                }
                if let Some(base) = ready.render.as_ref() {
                    let base_blocks = base.pools.heap_blocks();
                    let single_slots = ready.single_vm_render_slots;
                    let has_multipass = ready.has_multipass_demand;
                    for (idx, &(start, end)) in PB_HEAP_EXT_TIERS.iter().enumerate() {
                        if !pb_heap_ext_eligible(single_slots, idx, active_vms, has_multipass)
                            || ready.render_ext[idx].is_none()
                            || ready.heap_hold.active()
                        {
                            break;
                        }
                        if base_blocks >= end {
                            continue;
                        }
                        if ready.pb_heap_ext[idx].is_none() {
                            if ready.grow.background() {
                                ready.grow.want(idle_ext::HEAP, idx + 1);
                                break;
                            }
                            let chunk_start = start.max(base_blocks);
                            let chunk_blocks = end - chunk_start;
                            if !self.ext_admitted(vm, pb_heap_ext_tier_bytes(chunk_blocks)) {
                                break;
                            }
                            // Best effort: stop on failure so the backed PB VA stays contiguous.
                            ready.pb_heap_ext[idx] = PbHeapExtArena::new(
                                &self.factory,
                                &self.bind,
                                &vm.vm,
                                &self.live,
                                chunk_start,
                                chunk_blocks,
                            )
                            .ok();
                            if ready.pb_heap_ext[idx].is_none() {
                                break;
                            }
                        }
                        ready.heap_tiers = ready.heap_tiers.max(idx + 1);
                    }
                }
                let backed = ready.backed_tiers();
                if ready.grow.start(backed, super::engine::now_ns()) && !self.start_grow_ext(vm) {
                    ready.grow.refused(super::engine::now_ns());
                    ready.grow.stopped();
                }
                // Not only for heavy renders: once published the pool can't grow, and this job may
                // be the last chance before that. SCS renders use their own allocators.
                if !render_scs {
                    if let Some(base) = ready.render.as_ref() {
                        base.regrow_uma(&self.shared, &self.factory, &vm.vm)?;
                    }
                }
                _render_prep = Some(RenderPrepGuard::enter(self));
            }
            let render_ext = if render {
                core::array::from_fn(|idx| {
                    ready.render_ext[idx]
                        .clone()
                        .filter(|_| idx < ready.render_tiers)
                })
            } else {
                [const { None }; EXT_RENDER_TIERS.len()]
            };
            let pb_heap_ext = if render {
                core::array::from_fn(|idx| {
                    ready.pb_heap_ext[idx]
                        .clone()
                        .filter(|_| idx < ready.heap_tiers)
                })
            } else {
                [const { None }; PB_HEAP_EXT_TIERS.len()]
            };
            let pb_ext = if render {
                self.pb_ext.lock().clone()
            } else {
                [const { None }; EXT_PB_SLOTS]
            };
            (
                match (compute, compute_scs) {
                    (true, true) => ready.compute_scs.clone(),
                    (true, false) => ready.compute.clone(),
                    (false, _) => None,
                },
                if compute && !compute_scs {
                    ready.compute_ext.clone()
                } else {
                    None
                },
                if compute && !compute_scs {
                    ready.compute_uma.clone()
                } else {
                    None
                },
                if render { ready.render.clone() } else { None },
                render_ext,
                pb_heap_ext,
                pb_ext,
            )
        };
        let target_heap_blocks = if let Some(base) = render_arena.as_ref() {
            let ext: u32 = pb_heap_ext
                .iter()
                .take_while(|tier| tier.is_some())
                .flatten()
                .map(|tier| tier.blocks)
                .sum();
            base.pools
                .heap_blocks()
                .saturating_add(ext)
                .min(super::fw::buffer::MAX_BLOCKS)
        } else {
            0
        };
        if render {
            if render_count > super::budget::LIMIT {
                return Err(E2BIG);
            }
            enum StandbyStep {
                Done,
                Evict(Arc<PbEpoch>),
                Alloc(u32),
            }
            let mut remaining = kernel::time::msecs_to_jiffies(10_000);
            loop {
                let step = {
                    let mut standby = self.standby.lock();
                    if vm.status.get() != 0
                        || vm.vm.is_closed()
                        || self.closed.load(Ordering::Acquire)
                    {
                        return Err(EIO);
                    }
                    let needed = match standby
                        .reserved
                        .checked_add(render_count)
                        .filter(|&n| n <= super::budget::LIMIT)
                    {
                        Some(n) => n,
                        None => {
                            standby.waiters += 1;
                            let waited = self
                                .standby_available
                                .wait_interruptible_timeout(&mut standby, remaining);
                            standby.waiters -= 1;
                            match waited {
                                CondVarTimeoutResult::Woken { jiffies } => {
                                    remaining = jiffies;
                                    continue;
                                }
                                CondVarTimeoutResult::Signal { .. } => return Err(ERESTARTSYS),
                                CondVarTimeoutResult::Timeout => {
                                    if vm.status.get() != 0
                                        || vm.vm.is_closed()
                                        || self.closed.load(Ordering::Acquire)
                                    {
                                        return Err(EIO);
                                    }
                                    standby
                                        .reserved
                                        .checked_add(render_count)
                                        .filter(|&n| n <= super::budget::LIMIT)
                                        .ok_or(EBUSY)?
                                }
                            }
                        }
                    };
                    let deficit = standby
                        .compat_deficit(target_heap_blocks, render_count)
                        .max((needed as usize).saturating_sub(standby.epochs.len()));
                    if deficit == 0 {
                        standby.add_reserved(target_heap_blocks, render_count);
                        StandbyStep::Done
                    } else if let Some(stale) = standby.pop_evictable(Some(target_heap_blocks)) {
                        StandbyStep::Evict(stale)
                    } else {
                        StandbyStep::Alloc(deficit as u32)
                    }
                };
                match step {
                    StandbyStep::Done => break,
                    StandbyStep::Evict(stale) => {
                        drop(stale);
                        continue;
                    }
                    StandbyStep::Alloc(deficit) => {
                        let mut epochs = super::budget::Budget::reserve(&self.budget, deficit)?;
                        let mut fresh = KVec::with_capacity(deficit as usize, GFP_KERNEL)?;
                        for _ in 0..deficit {
                            fresh.push(
                                PbEpoch::new_for(
                                    &self.factory,
                                    vm,
                                    epochs.take()?,
                                    Some(target_heap_blocks),
                                )?,
                                GFP_KERNEL,
                            )?;
                        }
                        let mut overflow = KVec::with_capacity(fresh.len(), GFP_KERNEL)?;
                        {
                            let mut standby = self.standby.lock();
                            let closed = self.closed.load(Ordering::Acquire);
                            for epoch in fresh {
                                if closed {
                                    let _ = overflow.push_within_capacity(epoch);
                                } else if let Err(err) = standby.epochs.push_within_capacity(epoch)
                                {
                                    let _ = overflow.push_within_capacity(err.0);
                                }
                            }
                        }
                        drop(overflow);
                    }
                }
            }
        }
        // A concurrent fault or close retains even newly constructed backing in this VM cache.
        if vm.status.get() != 0 || vm.vm.is_closed() || self.closed.load(Ordering::Acquire) {
            if render {
                self.release_reserved(render_count, target_heap_blocks);
            }
            return Err(EIO);
        }
        let cache = if render_count != 0 {
            self.active_render_passes
                .fetch_add(render_count, Ordering::AcqRel);
            self.render_idle_since_ns.store(0, Ordering::Release);
            Some(self.clone())
        } else {
            None
        };
        Ok(Prepared {
            compute,
            compute_ext,
            compute_uma,
            compute_scs,
            render: render_arena,
            render_scs,
            render_ext,
            pb_heap_ext,
            pb_ext: pb_ext.map(|ext| {
                let cell = SetOnce::new();
                if let Some(ext) = ext {
                    cell.populate(ext);
                }
                cell
            }),
            active_renders: AtomicU32::new(render_count),
            unpublished_renders: AtomicU32::new(render_count),
            pb_heap_blocks: target_heap_blocks,
            cache,
        })
    }
}

/// Immutable references carried by an accepted job. No fallible lazy work in the engine.
pub(crate) struct Prepared {
    pub(crate) compute: Option<Arc<ComputeUnitSet>>,
    /// The VM's extension compute units when the job was prepared.
    pub(crate) compute_ext: Option<Arc<ComputeUnitSet>>,
    /// The VM's shared non-SCS compute UMA descriptor/pool when the job was prepared.
    pub(crate) compute_uma: Option<Arc<SharedComputeUma>>,
    /// The job's computes use the VM's SCS-capable compute arena (`0..SCS_COMPUTE_UNITS`).
    compute_scs: bool,
    pub(crate) render: Option<Arc<RenderArena>>,
    /// The job's renders use the arena's SCS-capable allocators (`render.scs`).
    render_scs: bool,
    /// The VM's demand-grown extension render pass tiers when the job was prepared.
    pub(crate) render_ext: [Option<Arc<RenderExtArena>>; EXT_RENDER_TIERS.len()],
    /// The VM's demand-grown contiguous PB heap extension tiers when the job was prepared.
    pub(crate) pb_heap_ext: [Option<Arc<PbHeapExtArena>>; PB_HEAP_EXT_TIERS.len()],
    /// The VM's recovery PB/UMA allocator slots: those it had when the job was prepared, and
    /// those added later for it ([`Self::pb_stranded`]).
    pb_ext: [SetOnce<Arc<PoolExtArena>>; EXT_PB_SLOTS],
    /// Render commands still accounted against `Cache::active_render_passes`.
    active_renders: AtomicU32,
    /// Render commands of this job whose standby reservation has not yet been committed.
    unpublished_renders: AtomicU32,
    /// Backed PB heap block count reserved for this job's standby epochs.
    pb_heap_blocks: u32,
    /// The VM cache holding the standby PB epoch pool.
    cache: Option<Arc<Cache>>,
}

impl Drop for Prepared {
    fn drop(&mut self) {
        let Some(cache) = &self.cache else {
            return;
        };
        cache.release_render_passes(*self.active_renders.get_mut());
        cache.release_reserved(*self.unpublished_renders.get_mut(), self.pb_heap_blocks);
    }
}
impl Prepared {
    /// Returns canceled render credits even if the job stays retained for its published work.
    /// The device lock serializes suffix discard with publication.
    pub(crate) fn discard_unpublished_renders(&self) {
        let Some(cache) = &self.cache else {
            return;
        };
        let remaining = self.unpublished_renders.swap(0, Ordering::AcqRel);
        if remaining != 0 {
            self.active_renders.fetch_sub(remaining, Ordering::AcqRel);
            cache.release_render_passes(remaining);
            cache.release_reserved(remaining, self.pb_heap_blocks);
        }
    }

    pub(crate) fn compute(&self) -> Result<&ComputeUnitSet> {
        self.compute.as_deref().ok_or(EINVAL)
    }
    /// Compute units this job can use.
    #[allow(dead_code)]
    pub(crate) fn compute_units(&self) -> Result<usize> {
        Ok(self.compute()?.len() + self.compute_ext.as_deref().map_or(0, ComputeUnitSet::len))
    }
    /// Hardware compute ledger bitmask (bit `k` -> unit `k`) this job can use.
    pub(crate) fn compute_slot_mask(&self) -> Result<u64> {
        let base = self.compute()?;
        if let Some(slots) = base.hw_slots {
            let mut mask = 0u64;
            for slot in slots {
                mask |= 1u64 << slot;
            }
            return Ok(mask);
        }
        let total = self.compute_units()?.min(super::hw::sizes::COMPUTE_UNITS);
        Ok(if total >= 64 {
            u64::MAX
        } else {
            (1u64 << total) - 1
        })
    }
    /// The per-unit arena holding compute unit `k`.
    pub(crate) fn compute_arena(&self, k: usize) -> Option<Arc<ComputeArena>> {
        let base = self.compute.as_ref()?;
        if let Some(slots) = base.hw_slots {
            let local = slots.iter().position(|&slot| slot == k)?;
            return base.arena(local);
        }
        if k < base.len() {
            base.arena(k)
        } else {
            self.compute_ext
                .as_ref()
                .and_then(|ext| ext.arena(k - base.len()))
        }
    }
    /// Whether this job's computes use SCS-capable compute units.
    pub(crate) fn compute_scs(&self) -> bool {
        self.compute_scs
    }
    /// The VM's shared compute UMA descriptor/pool for non-SCS compute jobs.
    pub(crate) fn shared_compute_uma(&self) -> Option<&Arc<SharedComputeUma>> {
        self.compute_uma.as_ref()
    }
    /// Whether this compute job uses the VM's shared compute UMA descriptor.
    pub(crate) fn has_shared_compute_uma(&self) -> bool {
        self.compute_uma.is_some()
    }
    /// Hardware compute UMA slot index (`0..COMPUTE_UMA_SLOTS`) bound to compute unit `k`.
    pub(crate) fn compute_uma_slot_for(&self, k: usize) -> Option<usize> {
        if let Some(uma) = &self.compute_uma {
            Some(uma.uma_slot_idx)
        } else {
            self.compute_unit(k)
                .ok()
                .and_then(|u| u.private_uma.as_ref())
                .map(super::slots::PrivateComputeUma::uma_slot_idx)
        }
    }
    /// Hardware compute UMA slot bitmask (`0..COMPUTE_UMA_SLOTS`) used by this job's compute work.
    pub(crate) fn compute_uma_mask(&self) -> u32 {
        if let Some(uma) = &self.compute_uma {
            1u32 << uma.uma_slot_idx
        } else {
            self.compute_slot_mask().unwrap_or(0) as u32
        }
    }
    /// Whether this job's renders use SCS-capable render allocators.
    pub(crate) fn render_scs(&self) -> bool {
        self.render_scs
    }
    /// Physical PB/UMA allocator slot bitmask and preferred home slot this job can use.
    pub(crate) fn pb_slot_mask(&self) -> Result<(u32, usize)> {
        let base = self.render()?;
        let mut mask = 0u32;
        for &slot in &base.base_pb_slots {
            mask |= 1u32 << slot;
        }
        if !self.render_scs {
            for (idx, ext) in self.pb_ext.iter().enumerate() {
                if ext.as_ref().is_some() {
                    mask |= 1u32 << (super::hw::sizes::WARM_PB_SLOTS + idx);
                }
            }
        }
        Ok((mask, base.base_pb_slots[0]))
    }
    /// The engine, drained, found no PB/UMA allocator slot this render can take: a quarantine
    /// left its VM only a slot that another render has to displace first. Takes the VM's
    /// recovery slots added since the job was prepared, or has one added off the device lock.
    /// `Ok(true)`: look again now. `Ok(false)`: wait; the addition repolls publication.
    /// `Err`: none can be added (an SCS render takes base slots only).
    pub(crate) fn pb_stranded(&self, vm: &Arc<VmState>) -> Result<bool> {
        let cache = self
            .cache
            .as_ref()
            .filter(|_| !self.render_scs)
            .ok_or(ENOSPC)?;
        // Only the engine leaves IDLE and FAILED, under the device lock.
        let state = cache.late_pb.load(Ordering::Acquire);
        let mut adopted = false;
        for (cell, ext) in self.pb_ext.iter().zip(cache.pb_ext.lock().iter()) {
            if let (None, Some(ext)) = (cell.as_ref(), ext) {
                adopted |= cell.populate(ext.clone());
            }
        }
        if state == LATE_PB_FAILED {
            cache.late_pb.store(LATE_PB_IDLE, Ordering::Release);
        }
        match state {
            _ if adopted => Ok(true),
            LATE_PB_ADDING => Ok(false),
            LATE_PB_FAILED => Err(ENOSPC),
            _ => {
                cache.late_pb.store(LATE_PB_ADDING, Ordering::Release);
                let (owner, vm) = (cache.clone(), vm.clone());
                if workqueue::system_dfl()
                    .try_spawn(GFP_NOWAIT, move || owner.add_late_pb(&vm))
                    .is_err()
                {
                    cache.late_pb.store(LATE_PB_IDLE, Ordering::Release);
                    return Err(ENOMEM);
                }
                Ok(false)
            }
        }
    }
    fn pb_allocator(&self, k: usize) -> Result<&super::pools::Allocator> {
        let base = self.render()?;
        if let Some(local) = base.base_pb_slots.iter().position(|&slot| slot == k) {
            return if self.render_scs {
                base.scs
                    .as_ref()
                    .and_then(|scs| scs.pools.unit(local))
                    .ok_or(EINVAL)
            } else {
                base.pools.unit(local).ok_or(EINVAL)
            };
        }
        if self.render_scs {
            return Err(EINVAL);
        }
        let idx = k.checked_sub(super::hw::sizes::WARM_PB_SLOTS).ok_or(EINVAL)?;
        self.pb_ext
            .get(idx)
            .and_then(SetOnce::as_ref)
            .map(|arena| &arena.allocator)
            .ok_or(EINVAL)
    }
    pub(crate) fn prepare_pb_in_flight(
        &self,
        k: usize,
        draw: u64,
        pipelined: bool,
    ) -> Result<super::pools::AllocatorRefs> {
        self.pb_allocator(k)?.prepare_in_flight(draw, pipelined)
    }
    pub(crate) fn pb_allocator_refs(&self, k: usize) -> Result<super::pools::AllocatorRefs> {
        self.pb_allocator(k)?.refs()
    }
    pub(crate) fn publish_pb_batch(&self, k: usize, submitted: u64, renders: u32) -> Result {
        self.pb_allocator(k)?.publish_batch(submitted, renders)
    }
    pub(crate) fn pb_flight_retired(
        &self,
        k: usize,
        target: u64,
        renders: u32,
        idle: bool,
    ) -> Result<bool> {
        self.pb_allocator(k)?.flight_retired(target, renders, idle)
    }
    pub(crate) fn note_pb_retired(&self, k: usize, target: u64, renders: u32) -> Result {
        self.pb_allocator(k)?.note_retired(target, renders)
    }
    pub(crate) fn pb_heap_gva(&self, k: usize) -> Result<u64> {
        self.pb_allocator(k)?.heap_gva()
    }
    pub(crate) fn pb_heap_blocks(&self) -> Result<u32> {
        let base = self.render()?.pools.heap_blocks();
        let ext: u32 = self
            .pb_heap_ext
            .iter()
            .take_while(|tier| tier.is_some())
            .flatten()
            .map(|tier| tier.blocks)
            .sum();
        Ok(base.saturating_add(ext).min(super::fw::buffer::MAX_BLOCKS))
    }
    /// The arenas owning PB/UMA allocator slot `k` and its backed PB heap tiers.
    pub(crate) fn pb_owner_arena(&self, k: usize) -> Option<PbOwnerArena> {
        let base = self.render.as_ref()?;
        let heap_ext = core::array::from_fn(|idx| self.pb_heap_ext[idx].clone());
        if base.base_pb_slots.contains(&k) {
            Some(PbOwnerArena::Base(base.clone(), heap_ext))
        } else {
            let idx = k.checked_sub(super::hw::sizes::WARM_PB_SLOTS)?;
            self.pb_ext
                .get(idx)
                .and_then(SetOnce::as_ref)
                .map(|ext| PbOwnerArena::Ext(base.clone(), ext.clone(), heap_ext))
        }
    }
    /// Device-lifetime firmware lease keeping PB/UMA allocator slot `k`'s `descriptor` +
    /// `submitted` pages mapped in context-0 UAT across closed-VM reclaim.
    pub(crate) fn pb_uma_lease(&self, k: usize) -> Option<Arc<RenderUmaLease>> {
        self.pb_allocator(k)
            .ok()
            .map(super::pools::Allocator::uma_lease)
    }
    fn render_ext_for(&self, k: usize) -> Option<(&Arc<RenderExtArena>, usize)> {
        for tier in self.render_ext.iter().take_while(|t| t.is_some()).flatten() {
            if let Some(idx) = k.checked_sub(tier.start) {
                if idx < tier.passes.len() {
                    return Some((tier, idx));
                }
            }
        }
        None
    }
    /// Render pass slots this job can use.
    pub(crate) fn render_passes(&self) -> Result<usize> {
        let ext: usize = self
            .render_ext
            .iter()
            .take_while(|tier| tier.is_some())
            .flatten()
            .map(|tier| tier.passes.len())
            .sum();
        Ok(self.render()?.passes.len() + ext)
    }
    /// Render pass slot `k`: the VM's base slots, then its demand-grown extension tiers.
    pub(crate) fn render_pass(&self, k: usize) -> Result<&PassSlot> {
        let base = &self.render()?.passes;
        match base.get(k) {
            Some(pass) => Ok(pass),
            None => self
                .render_ext_for(k)
                .and_then(|(tier, idx)| tier.passes.get(idx))
                .ok_or(EINVAL),
        }
    }
    /// The dirty high-water marks and clean prefix trackers for pass slot `k`.
    pub(crate) fn render_pass_dirty(&self, k: usize) -> Result<PassDirty<'_>> {
        let base = self.render()?;
        if k < base.passes.len() {
            Ok(PassDirty {
                tpc: &base.tpc_dirty[k],
                tilemap: &base.tilemap_dirty[k],
                tilemap_last: &base.tilemap_last[k],
                tilemap_clean: &base.tilemap_clean[k],
                heap: &base.heap_dirty[k],
                ct_meta: &base.ct_meta_dirty[k],
            })
        } else {
            let (tier, idx) = self.render_ext_for(k).ok_or(EINVAL)?;
            Ok(PassDirty {
                tpc: &tier.tpc_dirty[idx],
                tilemap: &tier.tilemap_dirty[idx],
                tilemap_last: &tier.tilemap_last[idx],
                tilemap_clean: &tier.tilemap_clean[idx],
                heap: &tier.heap_dirty[idx],
                ct_meta: &tier.ct_meta_dirty[idx],
            })
        }
    }
    /// The VM's shared 64-segment clustered tilemap buffer, if vertex clustering is supported.
    pub(crate) fn render_ct(&self) -> Option<&super::object::FwObject> {
        self.render.as_ref()?.ct.as_deref()
    }
    /// Updates dirty high-water marks and last-used spans for pass slot `k` (base or extension).
    pub(crate) fn set_pass_dirty(
        &self,
        k: usize,
        tpc: u64,
        tilemap: u64,
        heap: u64,
        ct_meta: u64,
    ) -> Result {
        let pass = self.render_pass(k)?;
        if tpc > pass.tpc.size as u64
            || tilemap > pass.tilemap.size as u64
            || heap > pass.heap.size as u64
            || (ct_meta != 0 && pass.ct_meta.as_deref().is_none_or(|m| ct_meta > m.size as u64))
        {
            return Err(E2BIG);
        }
        let dirty = self.render_pass_dirty(k)?;
        dirty.tpc.fetch_max(tpc, Ordering::Relaxed);
        dirty.tilemap.fetch_max(tilemap, Ordering::Relaxed);
        dirty.tilemap_last.store(tilemap, Ordering::Relaxed);
        dirty.tilemap_clean.store(0, Ordering::Relaxed);
        dirty.heap.fetch_max(heap, Ordering::Relaxed);
        dirty.ct_meta.fetch_max(ct_meta, Ordering::Relaxed);
        Ok(())
    }
    /// The arena owning render pass slot `k`.
    pub(crate) fn pass_owner_arena(&self, k: usize) -> Option<PassOwnerArena> {
        let base = self.render.as_ref()?;
        if k < base.passes.len() {
            Some(PassOwnerArena::Base(base.clone()))
        } else {
            self.render_ext_for(k)
                .map(|(tier, _)| PassOwnerArena::Ext(tier.clone()))
        }
    }
    /// Compute unit `k`: the VM's base/SCS units, then its extension units.
    pub(crate) fn compute_unit(&self, k: usize) -> Result<&ComputeSlot> {
        let base = self.compute()?;
        if let Some(slots) = base.hw_slots {
            let local = slots.iter().position(|&slot| slot == k).ok_or(EINVAL)?;
            return base.unit(local).ok_or(EINVAL);
        }
        match base.unit(k) {
            Some(unit) => Ok(unit),
            None => self
                .compute_ext
                .as_deref()
                .and_then(|e| e.unit(k - base.len()))
                .ok_or(EINVAL),
        }
    }
    pub(crate) fn render(&self) -> Result<&RenderArena> {
        self.render.as_deref().ok_or(EINVAL)
    }
    pub(crate) fn take_pb_for(&self, heap_blocks: u32) -> Result<Arc<PbEpoch>> {
        self.cache
            .as_ref()
            .ok_or(EINVAL)?
            .take_standby_for(heap_blocks)
    }
    pub(crate) fn return_pb(&self, epoch: Arc<PbEpoch>) {
        if let Some(cache) = &self.cache {
            cache.return_standby(epoch);
        }
    }
    /// Commits `count` render commands' standby reservations once they reach firmware visibility.
    pub(crate) fn commit_render(&self, count: u32) {
        if count == 0 {
            return;
        }
        if let Some(cache) = &self.cache {
            if let Ok(prev) = self.unpublished_renders.fetch_update(
                Ordering::AcqRel,
                Ordering::Acquire,
                |n| Some(n.saturating_sub(count)),
            ) {
                let released = prev.min(count);
                if released != 0 {
                    cache.release_reserved(released, self.pb_heap_blocks);
                }
            }
        }
    }
}
