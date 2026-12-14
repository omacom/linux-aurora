// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! Private render UMA/heap backing and device-wide PB-slot leases.
//!
//! Each VM keeps two persistent UMA units and one PB heap they share: a render is published
//! only while no other command is in flight and retires with its blocks returned, so the two
//! pass slots' PB managers never hand out heap blocks at the same time. A render reuses its
//! pass slot's lease, its VM's last successfully retired epoch of the slot, while the slot is
//! still bound to it, unchanged (the host writes nothing to it, no InitBM). Otherwise it
//! installs a fresh PB manager with full InitBM and never reinitializes exposed cursors. The
//! previous PB-slot lease survives until the replacement's complete normal retirement.

#[path = "pools/lifetime.rs"]
pub(crate) mod lifetime;

#[path = "pools/uma_shrink.rs"]
pub(crate) mod uma_shrink;

#[path = "pools/idle_ext.rs"]
pub(crate) mod idle_ext;

use super::fw::buffer::{self, uma_manager};
use super::hw::{client, engine, pte, sizes};
use super::object::{Class, Factory, FwObject, Objects, Request};
use super::resources::{PbRecordLease, RenderUmaLease, UmaPiece, UmaPoolState};
use super::slots::Placement;
use super::Firmware;
use crate::driver::AsahiDrmDevice;
use core::{
    fmt,
    sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering},
};
use kernel::{
    device,
    prelude::*,
    sync::{aref::ARef, Arc},
};

/// Start-full + 5 s idle-shrink render UMA counters.
pub(crate) struct UmaShrinkStats {
    /// Shrinkable base render pools built (started full at 8192 = 2048 + 6x1024).
    pub(crate) built: AtomicU64,
    /// Successful idle shrinks (8192 -> 2048).
    pub(crate) shrunk: AtomicU64,
    /// 4 MiB pieces detached and returned to the kernel.
    pub(crate) detached: AtomicU64,
    /// Pools restored before a render (2048 -> 8192).
    pub(crate) regrown: AtomicU64,
    /// 4 MiB pieces added back with them.
    pub(crate) readded: AtomicU64,
    /// Failed allocations, descriptor/list stores, or restores refused by the device.
    pub(crate) fails: AtomicU64,
    /// Shrinks skipped while renders were in flight/preparing/unpublished or the ring unsettled.
    pub(crate) unsettled: AtomicU64,
    /// Shrinks skipped while the published FwCoherent descriptor was retained in firmware.
    pub(crate) unsafe_skip: AtomicU64,
    /// Longest shrink or restore in nanoseconds.
    pub(crate) max_ns: AtomicU64,
    /// Last observed circular ring free count `(w24 - w20) & 0x3fff`.
    pub(crate) last_free: AtomicU64,
    /// Bytes of demand-grown pass slots and PB heap released by idle VMs.
    pub(crate) ext_released: AtomicU64,
    /// Bytes of it that a worker gave back to a VM that renders again.
    pub(crate) ext_regrown: AtomicU64,
}

impl UmaShrinkStats {
    const fn new() -> Self {
        Self {
            built: AtomicU64::new(0),
            shrunk: AtomicU64::new(0),
            detached: AtomicU64::new(0),
            regrown: AtomicU64::new(0),
            readded: AtomicU64::new(0),
            fails: AtomicU64::new(0),
            unsettled: AtomicU64::new(0),
            unsafe_skip: AtomicU64::new(0),
            max_ns: AtomicU64::new(0),
            last_free: AtomicU64::new(0),
            ext_released: AtomicU64::new(0),
            ext_regrown: AtomicU64::new(0),
        }
    }
}

pub(crate) static UMA_SHRINK: UmaShrinkStats = UmaShrinkStats::new();

/// Outcome of an idle render UMA shrink attempt on one base allocator unit.
#[derive(Copy, Clone, Debug, Eq, PartialEq)]
pub(crate) enum UmaUnitShrink {
    /// Already shrunk or non-shrinkable.
    AlreadyShrunk,
    /// Successfully shrunk from 32 MiB to 8 MiB and detached 6 x 4 MiB pieces.
    Shrunk,
    /// Skipped because renders were active/preparing/unpublished or ring was unsettled.
    Unsettled,
    /// Skipped because the published FwCoherent descriptor is still retained in firmware.
    FwRetained,
}

/// Formats the `uma_shrink:` stats line in decimal.
#[allow(dead_code)]
#[inline(never)]
pub(crate) fn write_uma_shrink_stats(f: &mut impl fmt::Write) -> fmt::Result {
    writeln!(
        f,
        "uma_shrink: ms {} built {} shrunk {} detached {} regrown {} readded {} fails {} unsettled {} unsafe_skip {} max_ns {} last_free {} ext_released {} ext_regrown {}",
        uma_shrink::IDLE_SHRINK_MS,
        UMA_SHRINK.built.load(Ordering::Relaxed),
        UMA_SHRINK.shrunk.load(Ordering::Relaxed),
        UMA_SHRINK.detached.load(Ordering::Relaxed),
        UMA_SHRINK.regrown.load(Ordering::Relaxed),
        UMA_SHRINK.readded.load(Ordering::Relaxed),
        UMA_SHRINK.fails.load(Ordering::Relaxed),
        UMA_SHRINK.unsettled.load(Ordering::Relaxed),
        UMA_SHRINK.unsafe_skip.load(Ordering::Relaxed),
        UMA_SHRINK.max_ns.load(Ordering::Relaxed),
        UMA_SHRINK.last_free.load(Ordering::Relaxed),
        UMA_SHRINK.ext_released.load(Ordering::Relaxed),
        UMA_SHRINK.ext_regrown.load(Ordering::Relaxed),
    )
}

#[derive(Copy, Clone, Default)]
pub(crate) struct AllocatorRefs {
    pub(crate) uma_mgr: [u64; 2],
    /// Firmware aliases of GPU-writable per-engine auxiliary state, separate from the manager.
    pub(crate) uma_aux: [u64; 2],
    pub(crate) uma_gpu: u64,
    pub(crate) pb_mgr: u64,
    pub(crate) mgr_misc: u64,
    pub(crate) init_blocks: u32,
    pub(crate) parameter_id: u32,
    #[allow(dead_code)]
    pub(crate) submitted_fw: u64,
    #[allow(dead_code)]
    pub(crate) counter_completed_fw: u64,
    pub(crate) uma_submitted: u64,
    pub(crate) init_buffer: bool,
}

pub(crate) struct Allocator {
    descriptor: Arc<FwObject>,
    auxiliary: Arc<FwObject>,
    #[allow(dead_code)]
    pool: Arc<FwObject>,
    #[allow(dead_code)]
    state: Arc<FwObject>,
    #[allow(dead_code)]
    list: Arc<FwObject>,
    submitted: Arc<FwObject>,
    heap: Arc<FwObject>,
    /// Device-lifetime firmware lease retaining ASC-cached `descriptor` (`FwCoherent`) and
    /// uncached `submitted` (`Fw`) across closed-VM reclaim until a later render overwrites
    /// this hardware UMA slot in firmware RAM.
    uma_lease: Arc<RenderUmaLease>,
    /// Detachable `6 x 4 MiB` render UMA pieces above the permanent 8 MiB base (`None` on SCS
    /// or non-shrinkable recovery allocators).
    uma: Option<Arc<UmaPoolState>>,
    published: AtomicBool,
    retired_submitted: AtomicU64,
    id: u32,
}

#[derive(Copy, Clone, Default)]
pub(crate) struct PbStats {
    pub(crate) requests: u64,
    #[allow(dead_code)]
    pub(crate) grown: u64,
    #[allow(dead_code)]
    pub(crate) refused: u64,
    pub(crate) bad: u64,
    /// Pass slot bindings that reused a retired epoch / started a fresh one (a deferred
    /// render counts again when it is retried).
    pub(crate) reused: u64,
    pub(crate) fresh: u64,
    /// Retirements that replaced an open VM's owner epoch still kept as that VM's last epoch.
    pub(crate) kept: u64,
    /// Allocator slots quarantined by a passed abort and released by a later render.
    pub(crate) released: u64,
    /// Allocator slots quarantined now (filled by [`Pools::stats`]).
    pub(crate) quarantined: u64,
}

pub(crate) struct PoolSet {
    units: KVec<Allocator>,
    heap: Arc<FwObject>,
    /// Blocks of the shared heap (the PB managers' lists cover the whole 256 MiB window).
    heap_blocks: u32,
    /// Freelist entries of every allocator's UMA pool.
    seeds: u32,
}

fn alloc(
    o: &mut Objects,
    size: usize,
    class: Class,
    client: Option<(u64, u64)>,
    cpu: bool,
) -> Result<Arc<FwObject>> {
    o.alloc(Request {
        size,
        class,
        placement: super::object::Placement::Anywhere,
        offset: 0,
        client,
        lower: None,
        cpu,
    })
}
fn gva(o: &FwObject) -> Result<u64> {
    o.gva.ok_or(EINVAL)
}
fn read64(o: &FwObject, at: usize) -> Result<u64> {
    // Stable high/low/high observation of an unaligned firmware-owned u64.
    for _ in 0..4 {
        let high = o.r32(at + 4)?;
        let low = o.r32(at)?;
        if high == o.r32(at + 4)? {
            return Ok(u64::from(high) << 32 | u64::from(low));
        }
    }
    Err(EAGAIN)
}
fn write_records<const N: usize>(
    o: &FwObject,
    count: usize,
    record: impl Fn(usize) -> [u8; N],
) -> Result {
    let mut chunk = [0u8; 512];
    let mut first = 0;
    while first < count {
        let n = (count - first).min(512 / N);
        for j in 0..n {
            chunk[j * N..(j + 1) * N].copy_from_slice(&record(first + j));
        }
        o.write(first * N, &chunk[..n * N])?;
        first += n;
    }
    Ok(())
}
impl Allocator {
    /// Render allocator at per-VM VA index `k` and matching device-wide hardware slot `k`.
    pub(crate) fn new(
        o: &mut Objects,
        fw_factory: &Factory,
        k: u64,
        heap: &Arc<FwObject>,
        placement: Placement,
    ) -> Result<Self> {
        Self::new_at(o, fw_factory, k, k as u32, heap, placement)
    }
    /// Render allocator mapped at per-VM local VA index `local_idx` (`0..MAX_VM_PB_SLOTS`)
    /// and bound to device-wide hardware slot `hw_slot` (`parameter_id`, UMA slot
    /// `RENDER_UMA_SLOT + hw_slot`).
    pub(crate) fn new_at(
        o: &mut Objects,
        fw_factory: &Factory,
        local_idx: u64,
        hw_slot: u32,
        heap: &Arc<FwObject>,
        placement: Placement,
    ) -> Result<Self> {
        Self::new_at_inner(o, fw_factory, None, local_idx, hw_slot, heap, placement)
    }
    /// Base render allocator backed as a permanent 8 MiB (`2048`-page) base plus six detachable
    /// 4 MiB (`1024`-page) pieces (32 MiB full at creation) for 5 s idle shrink.
    pub(crate) fn new_at_shrinkable(
        o: &mut Objects,
        fw_factory: &Factory,
        vm: &crate::mmu::Vm,
        local_idx: u64,
        hw_slot: u32,
        heap: &Arc<FwObject>,
    ) -> Result<Self> {
        Self::new_at_inner(
            o,
            fw_factory,
            Some(vm),
            local_idx,
            hw_slot,
            heap,
            Placement::Base,
        )
    }
    fn new_at_inner(
        o: &mut Objects,
        fw_factory: &Factory,
        shrink_vm: Option<&crate::mmu::Vm>,
        local_idx: u64,
        hw_slot: u32,
        heap: &Arc<FwObject>,
        placement: Placement,
    ) -> Result<Self> {
        placement.check_render(fw_factory.wide_render_scs)?;
        if local_idx >= sizes::MAX_VM_PB_SLOTS as u64 || (hw_slot as usize) >= sizes::PB_SLOTS {
            return Err(EINVAL);
        }
        let (pool_va, state_va, freelist_va) = match placement {
            Placement::Base => (
                client::render_pool(local_idx),
                client::render_state(local_idx),
                client::render_state(local_idx),
            ),
            // A render pool is 32 MiB or SCS-sized; large pools are compute-only.
            Placement::Large { .. } => return Err(EINVAL),
            Placement::Scs { .. } => {
                if local_idx >= sizes::BASE_PB_SLOTS as u64 {
                    return Err(EINVAL);
                }
                let pool = client::render_scs_pool(local_idx, fw_factory.wide_render_scs);
                (
                    pool,
                    client::scs_render_records(local_idx),
                    pool + placement.pool_bytes() as u64,
                )
            }
        };
        let nc = |va| Some((va, pte::LEAF_NC));
        // Native UMA software metadata is ASC-owned and never needs a client GPU alias.
        // Keep descriptor (FwCoherent) + submitted (Fw) in a device-lifetime RenderUmaLease so
        // firmware caches the descriptor like macOS 26B123 (`0x443`) while keeping the global
        // UMA table mapped across closed-VM reclaim without pinning the VM's ASID or pools.
        let (uma_lease, used) = fw_factory.render_uma_pool().take(fw_factory)?;
        let descriptor = uma_lease.descriptor.clone();
        let submitted = uma_lease.submitted.clone();
        if used {
            submitted.fill(0, 0, submitted.size)?;
            descriptor.fill(0, 0, uma_manager::SIZE)?;
        }
        let auxiliary = alloc(
            o,
            0x4000,
            Class::Shared,
            nc(state_va + client::RENDER_DESCRIPTOR_OFF),
            false,
        )?;
        let shrink_vm = shrink_vm.filter(|_| {
            matches!(placement, Placement::Base) && placement.seeds() == uma_shrink::FULL_PAGES
        });
        let base_bytes = if shrink_vm.is_some() {
            uma_shrink::BASE_BYTES
        } else {
            placement.pool_bytes()
        };
        let pool = alloc(o, base_bytes, Class::Shared, nc(pool_va), false)?;
        let uma = if let Some(vm) = shrink_vm {
            let pieces = Self::alloc_full_detachable_pieces(fw_factory, vm, pool_va)?;
            UMA_SHRINK.built.fetch_add(1, Ordering::Relaxed);
            Some(UmaPoolState::new(pool_va, pieces)?)
        } else {
            None
        };
        let state = alloc(
            o,
            placement.freelist_bytes(),
            Class::Shared,
            nc(freelist_va),
            true,
        )?;
        let list = alloc(
            o,
            0x4000,
            Class::Shared,
            nc(state_va + client::RENDER_LIST_OFF),
            true,
        )?;
        let heap = heap.clone();
        super::slots::init_uma_pool(&state, &list, gva(&pool)?, placement.seeds())?;
        descriptor.write(
            0,
            &buffer::uma_manager_image(
                descriptor.va,
                engine::RENDER_UMA_SLOT + hw_slot,
                gva(&state)?,
                gva(&list)?,
                submitted.va,
                placement.seeds(),
                super::rt::freelist_records(placement.seeds()),
            ),
        )?;
        Ok(Self {
            descriptor,
            auxiliary,
            pool,
            state,
            list,
            submitted,
            heap,
            uma_lease,
            uma,
            published: AtomicBool::new(false),
            retired_submitted: AtomicU64::new(0),
            id: hw_slot,
        })
    }
    /// Whether this allocator has ever been published to firmware.
    pub(crate) fn published(&self) -> bool {
        self.published.load(Ordering::Acquire)
    }
    /// Device-lifetime lease retaining this allocator's UMA descriptor and submitted counter.
    pub(crate) fn uma_lease(&self) -> Arc<RenderUmaLease> {
        self.uma_lease.clone()
    }
    /// Device-wide hardware PB/UMA slot (`parameter_id`) owned by this allocator unit.
    pub(crate) fn id(&self) -> u32 {
        self.id
    }
    pub(crate) fn refs(&self) -> Result<AllocatorRefs> {
        let prior = read64(&self.submitted, 0)?;
        if prior & 1 != 0 {
            return Err(EINVAL);
        }
        let next = prior.checked_add(2).ok_or(EOVERFLOW)?;
        Ok(AllocatorRefs {
            uma_mgr: [self.descriptor.va; 2],
            uma_aux: [self.auxiliary.va + 0x100, self.auxiliary.va + 0x200],
            uma_gpu: gva(&self.auxiliary)?,
            pb_mgr: 0,
            mgr_misc: 0,
            init_blocks: buffer::MAX_BLOCKS,
            parameter_id: self.id,
            submitted_fw: self.submitted.va,
            counter_completed_fw: self.descriptor.va + 0x54,
            uma_submitted: next,
            init_buffer: true,
        })
    }
    /// Prepares this UMA/PB allocator slot. When `pipelined` is true, earlier same-VM renders
    /// are still in flight on the same active descriptor and PB manager, so the submitted
    /// counter advances cumulatively.
    pub(crate) fn prepare_in_flight(&self, _draw: u64, pipelined: bool) -> Result<AllocatorRefs> {
        let published = self.published.load(Ordering::Acquire);
        if !pipelined && published && !self.retired()? {
            return Err(EBUSY);
        }
        // Descriptor pointer/counter and slot must identify this retained unit before first
        // publication; once firmware owns the ASC-cached descriptor, avoid snooping it on every
        // render.
        if !published
            && (read64(&self.descriptor, 0)? != self.descriptor.va
                || self.descriptor.r32(8)? != engine::RENDER_UMA_SLOT + self.id
                || read64(&self.descriptor, 0x4c)? != self.submitted.va)
        {
            return Err(EINVAL);
        }
        self.refs()
    }
    pub(crate) fn publish_batch(&self, submitted: u64, renders: u32) -> Result {
        if renders == 0 {
            return Err(EINVAL);
        }
        let delta = u64::from(renders).checked_mul(2).ok_or(EOVERFLOW)?;
        if submitted
            != read64(&self.submitted, 0)?
                .checked_add(delta)
                .ok_or(EOVERFLOW)?
        {
            return Err(EINVAL);
        }
        self.uma_lease.publish();
        self.submitted.w64(0, submitted)?;
        self.published.store(true, Ordering::Release);
        Ok(())
    }
    pub(crate) fn retired(&self) -> Result<bool> {
        let submitted = read64(&self.submitted, 0)?;
        Ok(submitted != 0 && submitted == self.retired_submitted.load(Ordering::Acquire))
    }
    /// Whether the uncached submission counter accounts for `renders` additional renders
    /// reaching `target` beyond previously retired flights, and matches exact host conservation
    /// when `idle` drains render flights. The descriptor itself is ASC-cached (`FwCoherent`) so
    /// `COMPLETED` is not read by the host: firmware advances `COMPLETED` strictly before
    /// storing the flight's uncached FS service stamp.
    pub(crate) fn flight_retired(&self, target: u64, renders: u32, idle: bool) -> Result<bool> {
        if target == 0 || renders == 0 {
            return Ok(false);
        }
        let delta = u64::from(renders).checked_mul(2).ok_or(EOVERFLOW)?;
        let needed = self
            .retired_submitted
            .load(Ordering::Acquire)
            .checked_add(delta)
            .ok_or(EOVERFLOW)?;
        let submitted = read64(&self.submitted, 0)?;
        Ok(target == needed && submitted >= target && (!idle || submitted == target))
    }
    /// Records a normal full retirement of `renders` render passes reaching `target`.
    pub(crate) fn note_retired(&self, target: u64, renders: u32) -> Result {
        if target == 0 || renders == 0 {
            return Err(EINVAL);
        }
        let delta = u64::from(renders).checked_mul(2).ok_or(EOVERFLOW)?;
        let expected = self
            .retired_submitted
            .load(Ordering::Acquire)
            .checked_add(delta)
            .ok_or(EOVERFLOW)?;
        if target != expected {
            return Err(EINVAL);
        }
        self.retired_submitted.store(target, Ordering::Release);
        self.uma_lease.retire();
        Ok(())
    }
    pub(crate) fn heap_gva(&self) -> Result<u64> {
        gva(&self.heap)
    }
    /// True while this unit owns a shrinkable render UMA pool that is full.
    pub(crate) fn uma_can_shrink(&self) -> bool {
        self.uma
            .as_deref()
            .is_some_and(|u| u.backed.load(Ordering::Acquire) == uma_shrink::FULL_PAGES)
    }
    /// True while this unit owns a shrinkable render UMA pool that is at its base.
    pub(crate) fn uma_is_shrunk(&self) -> bool {
        self.uma
            .as_deref()
            .is_some_and(|u| u.backed.load(Ordering::Acquire) != uma_shrink::FULL_PAGES)
    }
    /// Allocates and maps one 4 MiB render UMA piece at client GVA `piece_va`.
    /// Out of line and heap-initialized via `objects_into` so `Objects` never sits on the stack.
    #[inline(never)]
    fn new_uma_piece(
        factory: &Factory,
        vm: &crate::mmu::Vm,
        piece_va: u64,
    ) -> Result<KBox<UmaPiece>> {
        let mut objects = KBox::<Objects>::new_uninit(GFP_KERNEL)?;
        factory.objects_into(vm, &mut objects);
        // SAFETY: `objects_into` initialized every field of `objects`.
        let mut objects = unsafe { objects.assume_init() };
        let pool = alloc(
            &mut objects,
            uma_shrink::PIECE_BYTES,
            Class::Shared,
            Some((piece_va, pte::LEAF_NC)),
            false,
        )?;
        objects.finish_private()?;
        Ok(KBox::new(
            UmaPiece {
                _pool: pool,
                _objects: objects,
            },
            GFP_KERNEL,
        )?)
    }
    /// Allocates the `6 x 4 MiB` detachable pieces at `[pool_va + 8 MiB, pool_va + 32 MiB)` of a
    /// full (`8192`-page) shrinkable render UMA pool.
    #[inline(never)]
    fn alloc_full_detachable_pieces(
        factory: &Factory,
        vm: &crate::mmu::Vm,
        pool_va: u64,
    ) -> Result<[Option<KBox<UmaPiece>>; uma_shrink::DETACH_PIECES]> {
        let mut pieces: [Option<KBox<UmaPiece>>; uma_shrink::DETACH_PIECES] =
            [const { None }; uma_shrink::DETACH_PIECES];
        for (i, slot) in pieces.iter_mut().enumerate() {
            let piece_va = pool_va
                + u64::from(uma_shrink::BASE_PAGES + (i as u32) * uma_shrink::PIECE_PAGES) * 0x1000;
            *slot = Some(Self::new_uma_piece(factory, vm, piece_va)?);
        }
        Ok(pieces)
    }
    /// Puts the pool back to its state at creation with its first `pages` pages: free list, pool
    /// table and the whole descriptor, but for COMPLETED, which stays level with `submitted`.
    /// Firmware must not be able to reach the descriptor.
    fn reseed_uma(&self, pool_va: u64, pages: u32) -> Result {
        super::slots::init_uma_pool(&self.state, &self.list, pool_va, pages)?;
        for row in (pages / uma_shrink::ROW_PAGES) as usize..uma_shrink::FULL_ROWS {
            self.list
                .w64(row * buffer::uma_pools::POOL_TABLE_STRIDE, 0)?;
        }
        let mut image = buffer::uma_manager_image(
            self.descriptor.va,
            engine::RENDER_UMA_SLOT + self.id,
            gva(&self.state)?,
            gva(&self.list)?,
            self.submitted.va,
            pages,
            super::rt::freelist_records(uma_shrink::FULL_PAGES),
        );
        let completed = self.retired_submitted.load(Ordering::Acquire);
        image[uma_manager::COMPLETED..uma_manager::COMPLETED + 8]
            .copy_from_slice(&completed.to_le_bytes());
        super::regs::wmb();
        self.descriptor.write(0, &image)?;
        super::regs::wmb();
        self.descriptor.sync_for_cpu(0, uma_manager::SIZE)
    }
    /// Shrinks a quiescent, ring-settled, firmware-cache-safe full render UMA pool from `8192`
    /// pages (32 MiB) down to `2048` pages (8 MiB), detaching and dropping `pieces[0..6]` to
    /// return 24 MiB of kernel-resident memory per shrunk allocator.
    ///
    /// Caller holds `Cache::ready`. `with_fw_safe` holds the device state lock and verifies
    /// `Pools::uma_slot_fw_safe` across the entire descriptor check and rewrite. Detached pieces
    /// are dropped after it releases the device state lock.
    #[inline(never)]
    pub(crate) fn uma_shrink_idle<G>(
        &self,
        active_render_passes: &AtomicU32,
        preparing_renders: &AtomicU32,
        renders_unpublished: bool,
        with_fw_safe: G,
    ) -> Result<UmaUnitShrink>
    where
        G: FnOnce(&mut dyn FnMut() -> Result<UmaUnitShrink>) -> Result<Option<UmaUnitShrink>>,
    {
        let Some(uma) = self.uma.as_deref() else {
            return Ok(UmaUnitShrink::AlreadyShrunk);
        };
        if uma.backed.load(Ordering::Acquire) != uma_shrink::FULL_PAGES {
            return Ok(UmaUnitShrink::AlreadyShrunk);
        }
        if renders_unpublished || preparing_renders.load(Ordering::Acquire) != 0 {
            UMA_SHRINK.unsettled.fetch_add(1, Ordering::Relaxed);
            return Ok(UmaUnitShrink::Unsettled);
        }
        let start = super::engine::now_ns();
        let mut detached: [Option<KBox<UmaPiece>>; uma_shrink::DETACH_PIECES] =
            [const { None }; uma_shrink::DETACH_PIECES];
        let mut freed_pieces = 0u64;
        let outcome = with_fw_safe(&mut || {
            let mut pieces = uma.pieces.lock();
            let submitted = read64(&self.submitted, 0)?;
            let retired = self.retired_submitted.load(Ordering::Acquire);
            let render_out = active_render_passes
                .load(Ordering::Acquire)
                .saturating_add(preparing_renders.load(Ordering::Acquire));
            if renders_unpublished || !uma_shrink::is_quiescent(submitted, retired, render_out) {
                UMA_SHRINK.unsettled.fetch_add(1, Ordering::Relaxed);
                return Ok(UmaUnitShrink::Unsettled);
            }
            // Safe to inspect and rewrite FwCoherent descriptor: held under device state lock
            // while verified unpublished or displaced from firmware's global UMA table.
            super::regs::rmb();
            self.descriptor.sync_for_cpu(0, uma_manager::SIZE)?;
            let completed = read64(&self.descriptor, uma_manager::COMPLETED)?;
            if !uma_shrink::is_quiescent(submitted, completed, render_out) {
                UMA_SHRINK.unsettled.fetch_add(1, Ordering::Relaxed);
                return Ok(UmaUnitShrink::Unsettled);
            }
            let w20 = self.descriptor.r32(0x20)?;
            let w24 = self.descriptor.r32(0x24)?;
            let w2c = self.descriptor.r32(0x2c)?;
            UMA_SHRINK
                .last_free
                .store(u64::from(uma_shrink::ring_free(w20, w24)), Ordering::Relaxed);
            if !uma_shrink::can_shrink(w20, w24, w2c) {
                UMA_SHRINK.unsettled.fetch_add(1, Ordering::Relaxed);
                return Ok(UmaUnitShrink::Unsettled);
            }

            self.reseed_uma(uma.pool_va, uma_shrink::BASE_PAGES)?;
            uma.backed.store(uma_shrink::BASE_PAGES, Ordering::Release);

            // Take the pieces so UAT unmaps and page drops run outside the state and piece locks.
            for (dst, src) in detached.iter_mut().zip(pieces.iter_mut()) {
                if let Some(piece) = src.take() {
                    *dst = Some(piece);
                    freed_pieces += 1;
                }
            }
            Ok(UmaUnitShrink::Shrunk)
        })?;
        drop(detached);
        let Some(outcome) = outcome else {
            UMA_SHRINK.unsafe_skip.fetch_add(1, Ordering::Relaxed);
            return Ok(UmaUnitShrink::FwRetained);
        };
        if outcome == UmaUnitShrink::Shrunk {
            let ns = super::engine::now_ns().wrapping_sub(start);
            UMA_SHRINK.shrunk.fetch_add(1, Ordering::Relaxed);
            UMA_SHRINK
                .detached
                .fetch_add(freed_pieces, Ordering::Relaxed);
            UMA_SHRINK.max_ns.fetch_max(ns, Ordering::Relaxed);
        }
        Ok(outcome)
    }
    /// Restores a shrunk render UMA pool to its full 32 MiB before a render may use this unit.
    ///
    /// Caller holds `Cache::ready` and fails its SUBMIT on an error: firmware takes the descriptor
    /// with the render's publication and the pool can't grow after that. `with_fw_safe` is as for
    /// [`Self::uma_shrink_idle`]. A pool only shrinks once firmware can't reach its descriptor, and
    /// nothing publishes on the unit before this call, so it normally holds.
    #[inline(never)]
    pub(crate) fn uma_regrow<G>(
        &self,
        factory: &Factory,
        vm: &crate::mmu::Vm,
        with_fw_safe: G,
    ) -> Result
    where
        G: FnOnce(&mut dyn FnMut() -> Result) -> Result<Option<()>>,
    {
        let Some(uma) = self.uma.as_deref().filter(|_| self.uma_is_shrunk()) else {
            return Ok(());
        };
        let start = super::engine::now_ns();
        let mut fresh = Self::alloc_full_detachable_pieces(factory, vm, uma.pool_va)?;
        let grown = with_fw_safe(&mut || {
            let mut pieces = uma.pieces.lock();
            if read64(&self.submitted, 0)? != self.retired_submitted.load(Ordering::Acquire) {
                return Err(EBUSY);
            }
            self.reseed_uma(uma.pool_va, uma_shrink::FULL_PAGES)?;
            for (dst, src) in pieces.iter_mut().zip(fresh.iter_mut()) {
                *dst = src.take();
            }
            uma.backed.store(uma_shrink::FULL_PAGES, Ordering::Release);
            Ok(())
        })?;
        // Refused: the pieces unmap here, outside the state and piece locks.
        drop(fresh);
        grown.ok_or(EIO)?;
        UMA_SHRINK.regrown.fetch_add(1, Ordering::Relaxed);
        UMA_SHRINK
            .readded
            .fetch_add(uma_shrink::DETACH_PIECES as u64, Ordering::Relaxed);
        UMA_SHRINK.max_ns.fetch_max(
            super::engine::now_ns().wrapping_sub(start),
            Ordering::Relaxed,
        );
        Ok(())
    }
}
/// Maps one contiguous PB heap extension chunk (`start_block..start_block + blocks`) inside the
/// VM's 256 MiB [`client::PB_HEAP_SIZE`] window so demand-grown heaps extend seamlessly after the
/// base [`PoolSet`] allocation without unmapping any in-flight base range.
#[allow(dead_code)]
pub(crate) fn alloc_pb_heap_chunk(
    o: &mut Objects,
    start_block: u32,
    blocks: u32,
) -> Result<Arc<FwObject>> {
    if blocks == 0
        || start_block
            .checked_add(blocks)
            .is_none_or(|end| end > buffer::MAX_BLOCKS)
    {
        return Err(EINVAL);
    }
    let gva = client::pb_heap(0) + u64::from(start_block) * buffer::BLOCK_BYTES;
    alloc(
        o,
        blocks as usize * buffer::BLOCK_BYTES as usize,
        Class::Shared,
        Some((gva, pte::LEAF_NC)),
        false,
    )
}

impl PoolSet {
    pub(crate) fn new(o: &mut Objects, fw_factory: &Factory) -> Result<Self> {
        Self::new_with_slots(o, fw_factory, [0, 1])
    }
    /// Base render allocator units mapped at per-VM local VA indices `0..BASE_PB_SLOTS` and
    /// bound to device-wide physical PB/UMA slots `slots`.
    #[allow(dead_code)]
    pub(crate) fn new_with_slots(
        o: &mut Objects,
        fw_factory: &Factory,
        slots: [usize; sizes::BASE_PB_SLOTS],
    ) -> Result<Self> {
        Self::new_with_slots_inner(o, fw_factory, None, slots)
    }
    /// Base render allocator units started full at 32 MiB (`8 MiB` base + `6 x 4 MiB` detachable
    /// pieces) so idle VMs can shrink to 8 MiB per base allocator after 5 s of render quiescence.
    pub(crate) fn new_with_slots_shrinkable(
        o: &mut Objects,
        fw_factory: &Factory,
        vm: &crate::mmu::Vm,
        slots: [usize; sizes::BASE_PB_SLOTS],
    ) -> Result<Self> {
        Self::new_with_slots_inner(o, fw_factory, Some(vm), slots)
    }
    fn new_with_slots_inner(
        o: &mut Objects,
        fw_factory: &Factory,
        shrink_vm: Option<&crate::mmu::Vm>,
        slots: [usize; sizes::BASE_PB_SLOTS],
    ) -> Result<Self> {
        // The firmware copes with a full PB without the host (its overflow counters move and
        // the scene completes), so the heap is sized well below the 256 MiB window.
        let heap_blocks = super::params::pb_heap_blocks().min(buffer::MAX_BLOCKS);
        let heap = alloc(
            o,
            heap_blocks as usize * buffer::BLOCK_BYTES as usize,
            Class::Shared,
            Some((client::pb_heap(0), pte::LEAF_NC)),
            false,
        )?;
        let mut units = KVec::with_capacity(sizes::BASE_PB_SLOTS, GFP_KERNEL)?;
        for (local, &hw_slot) in slots.iter().enumerate() {
            let unit = if let Some(vm) = shrink_vm {
                Allocator::new_at_shrinkable(
                    o,
                    fw_factory,
                    vm,
                    local as u64,
                    hw_slot as u32,
                    &heap,
                )?
            } else {
                Allocator::new_at(
                    o,
                    fw_factory,
                    local as u64,
                    hw_slot as u32,
                    &heap,
                    Placement::Base,
                )?
            };
            units.push(unit, GFP_KERNEL)?;
        }
        Ok(Self {
            units,
            heap,
            heap_blocks,
            seeds: Placement::Base.seeds(),
        })
    }
    /// The SCS-capable allocators of this set's VM (ray-query scratch): one per base PB slot,
    /// sharing this set's PB heap and hardware slot IDs, each with a pool of `seeds` entries
    /// ([`crate::rt_scs::pool_seeds`]). PB epochs keep base and SCS bindings disjoint.
    pub(crate) fn scs(&self, o: &mut Objects, fw_factory: &Factory, seeds: u32) -> Result<Self> {
        let heap = self.heap.clone();
        let placement = Placement::Scs { seeds };
        let mut units = KVec::with_capacity(sizes::BASE_PB_SLOTS, GFP_KERNEL)?;
        for (local, unit) in self.units.iter().enumerate() {
            units.push(
                Allocator::new_at(o, fw_factory, local as u64, unit.id(), &heap, placement)?,
                GFP_KERNEL,
            )?;
        }
        Ok(Self {
            units,
            heap,
            heap_blocks: self.heap_blocks,
            seeds,
        })
    }
    /// Freelist entries of the set's UMA pools.
    pub(crate) fn seeds(&self) -> u32 {
        self.seeds
    }
    #[allow(dead_code)]
    pub(crate) fn unit(&self, k: usize) -> Option<&Allocator> {
        self.units.get(k)
    }
    #[allow(dead_code)]
    pub(crate) fn heap(&self) -> &Arc<FwObject> {
        &self.heap
    }
    #[allow(dead_code)]
    pub(crate) fn allocator_refs_for(&self, k: usize) -> Result<AllocatorRefs> {
        self.units.get(k).ok_or(EINVAL)?.refs()
    }
    #[allow(dead_code)]
    pub(crate) fn prepare(&self, k: usize, draw: u64) -> Result<AllocatorRefs> {
        self.prepare_in_flight(k, draw, false)
    }
    /// Prepares base UMA/PB allocator slot `k` (`0..BASE_PB_SLOTS`).
    #[allow(dead_code)]
    pub(crate) fn prepare_in_flight(
        &self,
        k: usize,
        draw: u64,
        pipelined: bool,
    ) -> Result<AllocatorRefs> {
        self.units
            .get(k)
            .ok_or(EINVAL)?
            .prepare_in_flight(draw, pipelined)
    }
    #[allow(dead_code)]
    pub(crate) fn publish_batch(&self, k: usize, submitted: u64, renders: u32) -> Result {
        self.units
            .get(k)
            .ok_or(EINVAL)?
            .publish_batch(submitted, renders)
    }
    #[allow(dead_code)]
    pub(crate) fn retired(&self, k: usize) -> Result<bool> {
        self.units.get(k).ok_or(EINVAL)?.retired()
    }
    #[allow(dead_code)]
    pub(crate) fn flight_retired(
        &self,
        k: usize,
        target: u64,
        renders: u32,
        idle: bool,
    ) -> Result<bool> {
        self.units
            .get(k)
            .ok_or(EINVAL)?
            .flight_retired(target, renders, idle)
    }
    #[allow(dead_code)]
    pub(crate) fn note_retired(&self, k: usize, target: u64, renders: u32) -> Result {
        self.units
            .get(k)
            .ok_or(EINVAL)?
            .note_retired(target, renders)
    }
    #[allow(dead_code)]
    pub(crate) fn heap_gva(&self, k: usize) -> Result<u64> {
        self.units.get(k).ok_or(EINVAL)?.heap_gva()
    }
    pub(crate) fn heap_blocks(&self) -> u32 {
        self.heap_blocks
    }
}

/// Device-wide physical PB-slot leases (`parameter_id` `0..PB_SLOTS`, hardware UMA slot 33).
///
/// Decoupled from per-pass storage (`PassSlot 0..RENDER_SLOTS`): same-VM renders stay on one
/// active `pb_slot` and reuse its exposed `PbEpoch` (including pipelined renders in flight),
/// while cross-VM switches or post-recovery/error renders drain and switch to a displaced or
/// fresh alternate `pb_slot` so the previous VM's UMA/PB storage remains mapped through
/// displacement. Under normal non-fault operation the working set stays on the two base slots;
/// recovery slots `BASE_PB_SLOTS..PB_SLOTS` are claimed only while a render hang keeps a slot
/// quarantined.
pub(crate) struct Pools {
    pub(crate) dev: ARef<device::Device>,
    pub(crate) stats: PbStats,
    /// The epoch whose manager `pb_mgr_table[k]` names, kept until a newer epoch retires on
    /// slot `k`, also after its VM closed: it maps the manager's page and block lists and keeps
    /// the VM's TTBAT slot bound, the context through which those lists are written.
    owners: [Option<Arc<PbEpoch>>; sizes::PB_SLOTS],
    /// Device-lifetime firmware leases keeping each `parameter_id`'s PB manager, misc, InitBM,
    /// block-list, and uncached control/counter records mapped for firmware's global
    /// `pb_mgr_table[parameter_id]` across closed-VM reclaim until a newer `InitBM` retires on
    /// that exact slot.
    retained_pb: [Option<Arc<PbRecordLease>>; sizes::PB_SLOTS],
    #[allow(dead_code)]
    owner_vms: [Option<Arc<super::vm::VmState>>; sizes::PB_SLOTS],
    #[allow(dead_code)]
    owner_arenas: [Option<super::resources::PbOwnerArena>; sizes::PB_SLOTS],
    /// Device-lifetime firmware leases keeping each render UMA slot's `descriptor` + `submitted`
    /// records mapped for firmware's global `uma_mgr_table[RENDER_UMA_SLOT + k]` across
    /// closed-VM reclaim until a newer render retires on that exact slot.
    retained_uma: [Option<Arc<RenderUmaLease>>; sizes::PB_SLOTS],
    pending_vms: [Option<Arc<super::vm::VmState>>; sizes::PB_SLOTS],
    pending_arenas: [Option<super::resources::PbOwnerArena>; sizes::PB_SLOTS],
    pending_uma: [Option<Arc<RenderUmaLease>>; sizes::PB_SLOTS],
    /// Per allocator slot, a binding count, bumped by each fresh epoch (its InitBM rebinds the
    /// slot) and by a firmware recovery or sleep restart. It identifies a binding without
    /// holding the epoch.
    binds: [u64; sizes::PB_SLOTS],
    /// Per allocator slot: `owners[k]` may serve the next render of its VM without InitBM.
    keep: [bool; sizes::PB_SLOTS],
    /// Most recently published allocator slot (`0..PB_SLOTS`).
    active: Option<usize>,
    /// Publication sequence of the newest render, and per allocator slot the sequence of its
    /// newest render and whether a later render of another slot has yet to retire
    /// ([`Self::retire_flight`]).
    pub_seq: u64,
    slot_seq: [u64; sizes::PB_SLOTS],
    undisplaced: [bool; sizes::PB_SLOTS],
    /// Live in-flight render count per allocator slot.
    inflight: [u32; sizes::PB_SLOTS],
    /// Allocator slots quarantined after a passed abort: until reboot, or while
    /// [`Self::abandoned`] until a later render retires.
    quarantined: [bool; sizes::PB_SLOTS],
    /// Per allocator slot quarantined by a passed abort, the publication sequence then
    /// ([`Self::quarantine_flight`]): a render published after it that retires normally on
    /// another slot releases the slot ([`Self::retire_flight`]).
    abandoned: [Option<u64>; sizes::PB_SLOTS],
    /// Fresh PB epoch retained when an aborted render had not yet replaced `owners[k]`.
    quarantined_epochs: [Option<Arc<PbEpoch>>; sizes::PB_SLOTS],
    /// Per TTBAT slot, the epoch of the last render its VM retired, kept until a newer render
    /// of the same VM retires. The parameter manager writes back to the page list of the
    /// manager a context used last, through that context, when the context's next InitBM
    /// runs, also after another VM's epoch replaced `owners[k]` on the old slot. An entry
    /// holds its VM and so the TTBAT slot that indexes it.
    vm_last: [Option<Arc<PbEpoch>>; VM_LAST_ENTRIES],
    /// A closed VM's [`Self::vm_last`] entry was recorded since the last reclaim pass.
    closed_vm_last: bool,
}
/// Entries of [`Pools::vm_last`]: one per TTBAT user slot (ASIDs `1..=MAX_VMS`).
const VM_LAST_ENTRIES: usize = sizes::MAX_VMS as usize + 1;
impl Pools {
    #[allow(dead_code)]
    pub(crate) fn new(dev: &AsahiDrmDevice) -> Self {
        Self {
            dev: dev.as_ref().as_ref().into(),
            stats: PbStats::default(),
            owners: [const { None }; sizes::PB_SLOTS],
            retained_pb: [const { None }; sizes::PB_SLOTS],
            owner_vms: [const { None }; sizes::PB_SLOTS],
            owner_arenas: [const { None }; sizes::PB_SLOTS],
            retained_uma: [const { None }; sizes::PB_SLOTS],
            pending_vms: [const { None }; sizes::PB_SLOTS],
            pending_arenas: [const { None }; sizes::PB_SLOTS],
            pending_uma: [const { None }; sizes::PB_SLOTS],
            binds: [0; sizes::PB_SLOTS],
            keep: [false; sizes::PB_SLOTS],
            active: None,
            pub_seq: 0,
            slot_seq: [0; sizes::PB_SLOTS],
            undisplaced: [false; sizes::PB_SLOTS],
            inflight: [0; sizes::PB_SLOTS],
            quarantined: [false; sizes::PB_SLOTS],
            abandoned: [None; sizes::PB_SLOTS],
            quarantined_epochs: [const { None }; sizes::PB_SLOTS],
            vm_last: [const { None }; VM_LAST_ENTRIES],
            closed_vm_last: false,
        }
    }
    /// Allocates [`Pools`] directly on the heap so probe/backend bring-up does not stage the
    /// per-slot lease arrays on the kernel stack.
    #[allow(dead_code)]
    #[inline(never)]
    pub(crate) fn new_boxed(dev: &AsahiDrmDevice) -> Result<KBox<Self>> {
        Ok(KBox::init(
            init!(Self {
                dev: dev.as_ref().as_ref().into(),
                stats: PbStats::default(),
                owners: [const { None }; sizes::PB_SLOTS],
                retained_pb: [const { None }; sizes::PB_SLOTS],
                owner_vms: [const { None }; sizes::PB_SLOTS],
                owner_arenas: [const { None }; sizes::PB_SLOTS],
                retained_uma: [const { None }; sizes::PB_SLOTS],
                pending_vms: [const { None }; sizes::PB_SLOTS],
                pending_arenas: [const { None }; sizes::PB_SLOTS],
                pending_uma: [const { None }; sizes::PB_SLOTS],
                binds: [0; sizes::PB_SLOTS],
                keep: [false; sizes::PB_SLOTS],
                active: None,
                pub_seq: 0,
                slot_seq: [0; sizes::PB_SLOTS],
                undisplaced: [false; sizes::PB_SLOTS],
                inflight: [0; sizes::PB_SLOTS],
                quarantined: [false; sizes::PB_SLOTS],
                abandoned: [None; sizes::PB_SLOTS],
                quarantined_epochs: [const { None }; sizes::PB_SLOTS],
                vm_last: [const { None }; VM_LAST_ENTRIES],
                closed_vm_last: false,
            }),
            GFP_KERNEL,
        )?)
    }
    /// Bitmask of permanently quarantined device-wide PB/UMA allocator slots (`0..PB_SLOTS`).
    pub(crate) fn quarantined_mask(&self) -> u32 {
        let mut mask = 0u32;
        for k in 0..sizes::PB_SLOTS {
            if self.quarantined[k] {
                mask |= 1u32 << k;
            }
        }
        mask
    }
    /// Number of contiguous PB/UMA allocator slots (`0..n`) each rendering VM should prepare
    /// so at least [`sizes::BASE_PB_SLOTS`] healthy slots remain available across quarantines.
    #[allow(dead_code)]
    pub(crate) fn needed_slots(&self) -> usize {
        let quarantined = self.quarantined.iter().filter(|&&q| q).count();
        sizes::BASE_PB_SLOTS
            .saturating_add(quarantined)
            .min(sizes::PB_SLOTS)
    }
    /// Number of in-flight render prefixes currently active on allocator slot `k`.
    #[allow(dead_code)]
    pub(crate) fn slot_inflight(&self, k: usize) -> u32 {
        self.inflight.get(k).copied().unwrap_or(0)
    }
    /// Whether firmware can't reach `uma_lease`'s `FwCoherent` descriptor through slot `k`, so the
    /// host may read and rewrite it: it was never published, or another lease has retired on the
    /// slot since and no publication holds it. Other VMs' renders on the slot name their own
    /// descriptors, so they don't matter, nor does a quarantine the lease isn't part of.
    #[allow(dead_code)]
    pub(crate) fn uma_slot_fw_safe(
        &self,
        k: usize,
        uma_lease: &Arc<RenderUmaLease>,
        published: bool,
    ) -> bool {
        if k >= sizes::PB_SLOTS {
            return false;
        }
        !published
            || (self.retained_uma[k]
                .as_ref()
                .is_some_and(|retained| !Arc::ptr_eq(retained, uma_lease))
                && !self.pending_uma[k]
                    .as_ref()
                    .is_some_and(|pending| Arc::ptr_eq(pending, uma_lease)))
    }
    /// Whether slot `k` is healthy, idle, and either fresh or displaced: a render of another
    /// slot published after `k`'s newest render retired normally ([`Self::retire_flight`]).
    fn slot_displaced(&self, k: usize) -> bool {
        !self.quarantined[k]
            && self.inflight[k] == 0
            && (self.owners[k].is_none() || !self.undisplaced[k])
    }
    /// Whether at least one displaced physical PB allocator slot exists in `0..limit`.
    fn has_displaced_slot_within(&self, limit: usize) -> bool {
        let n = limit.min(sizes::PB_SLOTS);
        (0..n).any(|k| self.slot_displaced(k))
    }
    /// Whether at least one displaced physical PB allocator slot exists in `slot_mask`.
    fn has_displaced_slot_in_mask(&self, slot_mask: u32) -> bool {
        (0..sizes::PB_SLOTS).any(|k| (slot_mask & (1u32 << k)) != 0 && self.slot_displaced(k))
    }
    /// Allocator slot `k`'s owner epoch, if its render retired normally while the slot was still
    /// bound to it, it belongs to `vm` and was exposed (its InitBM ran). InitBM binds the
    /// device-wide slot to one epoch and VM; a fresh epoch handed to the slot rebinds it, so
    /// the owner is then stale and the render starts fresh. Adds no reference beyond the owner
    /// lease itself.
    pub(crate) fn reusable(&self, k: usize, vm: &Arc<super::vm::VmState>) -> Option<Arc<PbEpoch>> {
        if *self.quarantined.get(k)? || !*self.keep.get(k)? {
            return None;
        }
        let owner = self.owners.get(k)?.as_ref()?;
        (Arc::ptr_eq(&owner._vm, vm) && owner.exposed.load(Ordering::Acquire))
            .then(|| owner.clone())
    }
    /// Like [`Self::reusable`], but also requires the retired epoch's SCS mode to match
    /// `want_scs` so a base render and an SCS render never share an active UMA descriptor slot.
    pub(crate) fn reusable_mode(
        &self,
        k: usize,
        vm: &Arc<super::vm::VmState>,
        want_scs: bool,
    ) -> Option<Arc<PbEpoch>> {
        self.reusable(k, vm)
            .filter(|owner| owner.scs() == want_scs)
    }
    /// Like [`Self::reusable_mode`], but forces a fresh `InitBM` epoch when the VM's PB heap grew
    /// past the retired epoch's `heap_blocks` and a displaced slot in `slot_mask` is available
    /// to rotate onto safely.
    pub(crate) fn reusable_for_mask_mode(
        &self,
        k: usize,
        vm: &Arc<super::vm::VmState>,
        slot_mask: u32,
        min_blocks: u32,
        want_scs: bool,
    ) -> Option<Arc<PbEpoch>> {
        if k >= sizes::PB_SLOTS || (slot_mask & (1u32 << k)) == 0 {
            return None;
        }
        let owner = self.reusable_mode(k, vm, want_scs)?;
        if owner.heap_blocks() >= min_blocks || !self.has_displaced_slot_in_mask(slot_mask) {
            Some(owner)
        } else {
            None
        }
    }
    /// Like [`Self::reusable_mode`], but forces a fresh `InitBM` epoch when the VM's PB heap grew
    /// past the retired epoch's `heap_blocks` and a displaced slot within `0..limit` is available
    /// to rotate onto safely.
    #[allow(dead_code)]
    pub(crate) fn reusable_for_within_mode(
        &self,
        k: usize,
        vm: &Arc<super::vm::VmState>,
        limit: usize,
        min_blocks: u32,
        want_scs: bool,
    ) -> Option<Arc<PbEpoch>> {
        let owner = self.reusable_mode(k, vm, want_scs)?;
        if owner.heap_blocks() >= min_blocks || !self.has_displaced_slot_within(limit) {
            Some(owner)
        } else {
            None
        }
    }
    /// Like [`Self::reusable`], but forces a fresh `InitBM` epoch when the VM's PB heap grew
    /// past the retired epoch's `heap_blocks` and a displaced slot within `0..limit` is available
    /// to rotate onto safely.
    #[allow(dead_code)]
    pub(crate) fn reusable_for_within(
        &self,
        k: usize,
        vm: &Arc<super::vm::VmState>,
        limit: usize,
        min_blocks: u32,
    ) -> Option<Arc<PbEpoch>> {
        self.reusable_for_within_mode(k, vm, limit, min_blocks, false)
    }
    /// Selects a physical PB/UMA allocator slot in `slot_mask` for `vm` and `want_scs`,
    /// preferring `home` when claiming an unused warm slot (`0..WARM_PB_SLOTS`) so up to
    /// `WARM_PB_SLOTS` concurrent VMs bind disjoint warm slots regardless of arrival order.
    pub(crate) fn pick_slot_in_mask_blocks_mode(
        &self,
        vm: &Arc<super::vm::VmState>,
        behind: bool,
        slot_mask: u32,
        home: usize,
        min_blocks: u32,
        want_scs: bool,
    ) -> Option<usize> {
        let in_mask = |k: usize| k < sizes::PB_SLOTS && (slot_mask & (1u32 << k)) != 0;
        if let Some(a) = self.active {
            if in_mask(a)
                && self
                    .reusable_for_mask_mode(a, vm, slot_mask, min_blocks, want_scs)
                    .is_some()
            {
                return Some(a);
            }
        }
        if let Some(k) = (0..sizes::PB_SLOTS).find(|&k| {
            in_mask(k)
                && self
                    .reusable_for_mask_mode(k, vm, slot_mask, min_blocks, want_scs)
                    .is_some()
        }) {
            return Some(k);
        }
        if behind {
            return None;
        }
        // Cold (drained): claim the VM's unused home slot first, then any unused warm slot,
        // then a displaced warm slot (preferring home), and finally recovery spares.
        if home < sizes::WARM_PB_SLOTS
            && in_mask(home)
            && self.slot_displaced(home)
            && self.owners[home].is_none()
        {
            return Some(home);
        }
        if let Some(k) = (0..sizes::WARM_PB_SLOTS)
            .find(|&k| in_mask(k) && self.slot_displaced(k) && self.owners[k].is_none())
        {
            return Some(k);
        }
        if home < sizes::WARM_PB_SLOTS && in_mask(home) && self.slot_displaced(home) {
            return Some(home);
        }
        if let Some(k) =
            (0..sizes::WARM_PB_SLOTS).find(|&k| in_mask(k) && self.slot_displaced(k))
        {
            return Some(k);
        }
        (sizes::WARM_PB_SLOTS..sizes::PB_SLOTS)
            .find(|&k| in_mask(k) && self.slot_displaced(k) && self.owners[k].is_some())
            .or_else(|| {
                (sizes::WARM_PB_SLOTS..sizes::PB_SLOTS)
                    .find(|&k| in_mask(k) && self.slot_displaced(k))
            })
    }
    /// Whether `vm` has a warm reusable PB slot in `slot_mask` matching `want_scs` and
    /// covering `min_blocks` so it can pipeline without InitBM.
    pub(crate) fn can_pipeline_in_mask_blocks_mode(
        &self,
        vm: &Arc<super::vm::VmState>,
        slot_mask: u32,
        home: usize,
        min_blocks: u32,
        want_scs: bool,
    ) -> bool {
        self.pick_slot_in_mask_blocks_mode(vm, true, slot_mask, home, min_blocks, want_scs)
            .is_some()
    }
    /// Whether no allocator slot in `slot_mask` can accept a render for `vm` and `want_scs`
    /// once drained.
    pub(crate) fn exhausted_for_mask_mode(
        &self,
        vm: &Arc<super::vm::VmState>,
        slot_mask: u32,
        home: usize,
        want_scs: bool,
    ) -> bool {
        self.inflight.iter().all(|&c| c == 0)
            && self
                .pick_slot_in_mask_blocks_mode(vm, false, slot_mask, home, 0, want_scs)
                .is_none()
    }
    /// Selects a physical PB/UMA allocator slot within `0..limit` for `vm` and `want_scs`,
    /// requiring any reused epoch to match `want_scs` and cover at least `min_blocks` when a
    /// displaced slot is available for rotation.
    ///
    /// When `behind` is true (pipelining behind active flights), only a healthy warm reusable
    /// slot already bound to `vm` with matching SCS mode (preferring `self.active`, then any
    /// other slot in `0..limit`) is eligible; cold VMs, base<->SCS transitions, or VMs whose PB
    /// heap expanded return `None` so the engine drains once before rotating onto a fresh
    /// `InitBM` epoch.
    /// When `behind` is false (engine drained), a qualifying warm reusable slot for `vm` is
    /// preferred; otherwise an already-used displaced slot is chosen first (preserving the 2-slot
    /// working set) or the lowest fresh slot is claimed.
    #[allow(dead_code)]
    pub(crate) fn pick_slot_within_blocks_mode(
        &self,
        vm: &Arc<super::vm::VmState>,
        behind: bool,
        limit: usize,
        min_blocks: u32,
        want_scs: bool,
    ) -> Option<usize> {
        let n = limit.min(sizes::PB_SLOTS);
        if let Some(a) = self.active {
            if a < n
                && self
                    .reusable_for_within_mode(a, vm, n, min_blocks, want_scs)
                    .is_some()
            {
                return Some(a);
            }
        }
        if let Some(k) = (0..n).find(|&k| {
            self.reusable_for_within_mode(k, vm, n, min_blocks, want_scs)
                .is_some()
        }) {
            return Some(k);
        }
        if behind {
            return None;
        }
        // Prefer reusing a displaced slot over claiming a fresh recovery slot.
        (0..n)
            .find(|&k| self.slot_displaced(k) && self.owners[k].is_some())
            .or_else(|| (0..n).find(|&k| self.slot_displaced(k)))
    }
    /// Selects a physical PB/UMA allocator slot within `0..limit` for `vm`, requiring any reused
    /// epoch to cover at least `min_blocks` when a displaced slot is available for rotation.
    #[allow(dead_code)]
    pub(crate) fn pick_slot_within_blocks(
        &self,
        vm: &Arc<super::vm::VmState>,
        behind: bool,
        limit: usize,
        min_blocks: u32,
    ) -> Option<usize> {
        self.pick_slot_within_blocks_mode(vm, behind, limit, min_blocks, false)
    }
    /// Selects a physical PB/UMA allocator slot within `0..limit` for `vm`.
    #[allow(dead_code)]
    pub(crate) fn pick_slot_within(
        &self,
        vm: &Arc<super::vm::VmState>,
        behind: bool,
        limit: usize,
    ) -> Option<usize> {
        self.pick_slot_within_blocks(vm, behind, limit, 0)
    }
    /// Selects a physical PB/UMA allocator slot across all `0..PB_SLOTS` for `vm`.
    #[allow(dead_code)]
    pub(crate) fn pick_slot(&self, vm: &Arc<super::vm::VmState>, behind: bool) -> Option<usize> {
        self.pick_slot_within(vm, behind, sizes::PB_SLOTS)
    }
    /// Whether `vm` has a warm reusable PB slot within `0..limit` matching `want_scs` and
    /// covering `min_blocks` so it can pipeline without InitBM.
    #[allow(dead_code)]
    pub(crate) fn can_pipeline_within_blocks_mode(
        &self,
        vm: &Arc<super::vm::VmState>,
        limit: usize,
        min_blocks: u32,
        want_scs: bool,
    ) -> bool {
        self.pick_slot_within_blocks_mode(vm, true, limit, min_blocks, want_scs)
            .is_some()
    }
    /// Whether `vm` has a warm reusable PB slot within `0..limit` covering `min_blocks` and can
    /// pipeline without InitBM.
    #[allow(dead_code)]
    pub(crate) fn can_pipeline_within_blocks(
        &self,
        vm: &Arc<super::vm::VmState>,
        limit: usize,
        min_blocks: u32,
    ) -> bool {
        self.can_pipeline_within_blocks_mode(vm, limit, min_blocks, false)
    }
    /// Whether `vm` has a warm reusable PB slot within `0..limit` and can pipeline without InitBM.
    #[allow(dead_code)]
    pub(crate) fn can_pipeline_within(&self, vm: &Arc<super::vm::VmState>, limit: usize) -> bool {
        self.can_pipeline_within_blocks(vm, limit, 0)
    }
    /// Whether `vm` has a warm reusable PB slot and can pipeline without InitBM.
    #[allow(dead_code)]
    pub(crate) fn can_pipeline(&self, vm: &Arc<super::vm::VmState>) -> bool {
        self.can_pipeline_within(vm, sizes::PB_SLOTS)
    }
    /// Whether no allocator slot can ever accept another render (even after draining).
    #[allow(dead_code)]
    pub(crate) fn exhausted(&self) -> bool {
        if self.inflight.iter().any(|&c| c != 0) {
            return false;
        }
        if (0..sizes::PB_SLOTS).any(|k| {
            !self.quarantined[k]
                && self.keep[k]
                && self.owners[k]
                    .as_ref()
                    .is_some_and(|o| o.exposed.load(Ordering::Acquire))
        }) {
            return false;
        }
        !(0..sizes::PB_SLOTS).any(|k| self.slot_displaced(k))
    }
    /// Whether no allocator slot within `0..limit` can accept a render for `vm` and `want_scs`
    /// once drained.
    #[allow(dead_code)]
    pub(crate) fn exhausted_for_within_mode(
        &self,
        vm: &Arc<super::vm::VmState>,
        limit: usize,
        want_scs: bool,
    ) -> bool {
        self.inflight.iter().all(|&c| c == 0)
            && self
                .pick_slot_within_blocks_mode(vm, false, limit, 0, want_scs)
                .is_none()
    }
    /// Whether no allocator slot within `0..limit` can accept a render for `vm` once drained.
    ///
    /// When a VM prepared fewer PB slots than needed after a render hang (or when only one
    /// surviving slot remains and belongs to another VM), that job must cancel immediately
    /// instead of spinning on `EAGAIN` until the administrative publication deadline fails the GPU.
    #[allow(dead_code)]
    pub(crate) fn exhausted_for_within(&self, vm: &Arc<super::vm::VmState>, limit: usize) -> bool {
        self.exhausted_for_within_mode(vm, limit, false)
    }
    /// Whether no allocator slot can accept a render for `vm` once the engine is drained.
    #[allow(dead_code)]
    pub(crate) fn exhausted_for(&self, vm: &Arc<super::vm::VmState>) -> bool {
        self.exhausted_for_within(vm, sizes::PB_SLOTS)
    }
    /// Retains the candidate VM, owning render/recovery arena, and firmware UMA descriptor lease
    /// before publication visibility.
    #[allow(dead_code)]
    pub(crate) fn hold_alloc(
        &mut self,
        k: usize,
        vm: &Arc<super::vm::VmState>,
        arena: Option<super::resources::PbOwnerArena>,
        uma_lease: Option<Arc<RenderUmaLease>>,
    ) -> Result {
        if k >= sizes::PB_SLOTS || self.quarantined[k] {
            return Err(EINVAL);
        }
        self.pending_vms[k] = Some(vm.clone());
        self.pending_arenas[k] = arena;
        self.pending_uma[k] = uma_lease;
        Ok(())
    }
    /// Cancels unpublished candidate retention for allocator slot `k`. Renders still in flight on
    /// the slot are of the same VM and descriptor and retire through it, so it stays for them.
    #[allow(dead_code)]
    pub(crate) fn cancel_alloc(&mut self, k: usize) {
        if k < sizes::PB_SLOTS && self.inflight[k] == 0 {
            self.pending_vms[k] = None;
            self.pending_arenas[k] = None;
            self.pending_uma[k] = None;
        }
    }
    /// Records a render reaching firmware visibility on allocator slot `k`. Returns its
    /// publication sequence, which the render retires with ([`Self::retire_flight`]).
    #[allow(dead_code)]
    pub(crate) fn publish_flight(&mut self, k: usize) -> u64 {
        if k >= sizes::PB_SLOTS {
            return 0;
        }
        self.pub_seq += 1;
        self.active = Some(k);
        self.slot_seq[k] = self.pub_seq;
        self.undisplaced[k] = true;
        self.inflight[k] = self.inflight[k].saturating_add(1);
        self.pub_seq
    }
    /// Retires one render flight on allocator slot `k`, published as `seq`, after a full normal
    /// receipt.
    ///
    /// After its last render retires a slot stays the TA and FS engines' current allocator
    /// (UMA slot `RENDER_UMA_SLOT + k`, `pb_mgr_table[k]`) until they run a render of another
    /// slot: until then no other VM's fresh epoch may rebind it, and its closed owner's arena
    /// stays mapped. Renders run on those engines in publication order, so this retirement
    /// displaces every other slot whose newest render was published before it. Retirements are
    /// observed in publication order only within one render queue pair; the sequence, not the
    /// order they are observed in, decides.
    #[allow(dead_code)]
    pub(crate) fn retire_flight(
        &mut self,
        k: usize,
        seq: u64,
        epoch: &Arc<PbEpoch>,
        binding: u64,
        completed: bool,
    ) -> Result {
        if k >= sizes::PB_SLOTS {
            return Err(EINVAL);
        }
        self.inflight[k] = self.inflight[k].saturating_sub(1);
        if self.quarantined[k] {
            return Ok(());
        }
        if self.owners[k].as_ref().is_some_and(|old| {
            !Arc::ptr_eq(&old._vm, &epoch._vm) && !old._vm.vm.is_closed() && self.is_vm_last(old)
        }) {
            self.stats.kept += 1;
        }
        if completed {
            self.note_vm_last(epoch);
        }
        self.owners[k] = Some(epoch.clone());
        self.retained_pb[k] = Some(epoch.records_lease());
        if let Some(vm) = self.pending_vms[k].take() {
            self.owner_vms[k] = Some(vm);
        }
        if let Some(arena) = self.pending_arenas[k].take() {
            self.owner_arenas[k] = Some(arena);
        }
        if let Some(uma) = self.pending_uma[k].take() {
            self.retained_uma[k] = Some(uma);
        }
        for j in 0..sizes::PB_SLOTS {
            if j != k && self.slot_seq[j] < seq {
                self.undisplaced[j] = false;
            }
            // Published after slot `j`'s passed abort, whose render never runs again: the
            // engines ran a render of another slot after it.
            if j != k && self.inflight[j] == 0 && self.abandoned[j].is_some_and(|at| seq > at) {
                self.release(j);
            }
        }
        self.retire_epoch(k, binding, completed);
        Ok(())
    }
    /// Allocator slot `k`, quarantined by a passed abort, is displaced ([`Self::retire_flight`])
    /// and healthy again. The aborted flight's leases become its last owners, as its retirement
    /// would have made them; their firmware records stay quarantined and never recycle. The
    /// aborted epoch stays retained, and the slot's next render starts a fresh epoch.
    fn release(&mut self, k: usize) {
        self.quarantined[k] = false;
        self.abandoned[k] = None;
        self.undisplaced[k] = false;
        self.keep[k] = false;
        if let Some(vm) = self.pending_vms[k].take() {
            self.owner_vms[k] = Some(vm);
        }
        if let Some(arena) = self.pending_arenas[k].take() {
            self.owner_arenas[k] = Some(arena);
        }
        if let Some(uma) = self.pending_uma[k].take() {
            self.retained_uma[k] = Some(uma);
        }
        self.stats.released += 1;
    }
    /// Whether `epoch` is the last retired epoch of its VM ([`Self::vm_last`]).
    fn is_vm_last(&self, epoch: &Arc<PbEpoch>) -> bool {
        self.vm_last
            .get(epoch._vm.slot as usize)
            .and_then(Option::as_ref)
            .is_some_and(|last| Arc::ptr_eq(last, epoch))
    }
    /// A render of `epoch` retired normally: its VM's context has run that render's InitBM (or
    /// reused the epoch), so the VM's earlier epoch is no longer written and may go. A closed
    /// VM keeps an entry only until [`Self::reclaim_closed`] finds nothing of it pending.
    fn note_vm_last(&mut self, epoch: &Arc<PbEpoch>) {
        let vm = &epoch._vm;
        let closed = vm.vm.is_closed();
        let Some(entry) = self.vm_last.get_mut(vm.slot as usize) else {
            return;
        };
        if entry.as_ref().is_some_and(|last| Arc::ptr_eq(last, epoch)) {
            return;
        }
        *entry = Some(epoch.clone());
        self.closed_vm_last |= closed;
    }
    /// Whether a closed VM's entry was recorded since the last call: [`Self::reclaim_closed`]
    /// must run again to release it.
    pub(crate) fn take_closed_vm_last(&mut self) -> bool {
        core::mem::take(&mut self.closed_vm_last)
    }
    /// Quarantines allocator slot `k` after a passed abort, retaining all leases including any
    /// fresh epoch published on the aborted flight alongside `owners[k]`, until a render
    /// published after this retires normally on another slot ([`Self::retire_flight`]).
    #[allow(dead_code)]
    pub(crate) fn quarantine_flight(&mut self, k: usize, pb: Option<Arc<PbEpoch>>) {
        if k < sizes::PB_SLOTS {
            self.inflight[k] = self.inflight[k].saturating_sub(1);
            self.quarantined[k] = true;
            self.abandoned[k] = Some(self.pub_seq);
            self.keep[k] = false;
            if let Some(uma) = &self.pending_uma[k] {
                uma.quarantine();
            }
            if let Some(uma) = &self.retained_uma[k] {
                uma.quarantine();
            }
            if let Some(records) = &self.retained_pb[k] {
                records.quarantine();
            }
            if let Some(owner) = &self.owners[k] {
                owner.quarantine();
            }
            if let Some(epoch) = pb {
                epoch.quarantine();
                if self.quarantined_epochs[k].is_none() {
                    self.quarantined_epochs[k] = Some(epoch);
                } else {
                    // Already retaining an aborted epoch on this slot; never unmap an exposed
                    // epoch or allocate under the device lock.
                    core::mem::forget(epoch);
                }
            }
        } else if let Some(epoch) = pb {
            epoch.quarantine();
            core::mem::forget(epoch);
        }
    }
    /// Slot `k` is handed to a render's epoch, `reused` or fresh (with InitBM). Returns the
    /// binding the render retires with.
    pub(crate) fn bind(&mut self, k: usize, reused: bool) -> u64 {
        let (Some(binds), Some(keep)) = (self.binds.get_mut(k), self.keep.get_mut(k)) else {
            return 0;
        };
        if !reused {
            *binds = binds.wrapping_add(1);
            *keep = false;
        }
        *binds
    }
    /// A render on slot `k` with `binding` retired, after its `retire_binding`. If no other
    /// epoch was bound and no recovery or sleep restart happened since, the next render of the
    /// same VM may reuse
    /// its epoch after a `completed` render; after a failed one it starts fresh.
    pub(crate) fn retire_epoch(&mut self, k: usize, binding: u64, completed: bool) {
        if self.binds.get(k) == Some(&binding) {
            if let Some(keep) = self.keep.get_mut(k) {
                *keep = completed && !self.quarantined[k];
            }
        }
    }
    /// Reuse nothing on slot `k` (its render was aborted).
    #[allow(dead_code)]
    pub(crate) fn forget(&mut self, k: usize) {
        if let Some(keep) = self.keep.get_mut(k) {
            *keep = false;
        }
    }
    /// A firmware recovery started: no epoch bound so far is reused, also not by a render that
    /// retires after it (its binding no longer matches); each slot's next render starts fresh.
    pub(crate) fn invalidate(&mut self) {
        for (binds, keep) in self.binds.iter_mut().zip(self.keep.iter_mut()) {
            *binds = binds.wrapping_add(1);
            *keep = false;
        }
    }
    /// Releases the displaced render arenas and PB heaps of closed VMs while preserving active,
    /// in-flight, undisplaced, and quarantined slots. Returns `true` if any non-quarantined
    /// slot still holds such a closed-VM lease awaiting retirement or displacement.
    ///
    /// The owner epoch itself stays until a newer epoch retires on its slot
    /// ([`Self::retire_flight`]): `pb_mgr_table[k]` keeps naming its manager, and the parameter
    /// manager can still write that manager's page list through the context of the epoch's VM.
    /// Also releases a closed VM's [`Self::vm_last`] entry once nothing of that VM is pending.
    pub(crate) fn reclaim_closed(&mut self) -> bool {
        let mut remaining = false;
        for k in 0..sizes::PB_SLOTS {
            if self.quarantined[k] {
                continue;
            }
            let pending = self.pending_vms[k].is_some()
                || self.pending_arenas[k].is_some()
                || self.pending_uma[k].is_some();
            // Only the owner epoch is left; the next epoch to retire on the slot releases it.
            if !pending && self.owner_vms[k].is_none() && self.owner_arenas[k].is_none() {
                continue;
            }
            let closed = self.owner_vms[k]
                .as_ref()
                .is_some_and(|vm| vm.vm.is_closed())
                || self.owners[k]
                    .as_ref()
                    .is_some_and(|epoch| epoch._vm.vm.is_closed())
                || self.pending_vms[k]
                    .as_ref()
                    .is_some_and(|vm| vm.vm.is_closed());
            if !closed {
                continue;
            }
            if self.slot_displaced(k) && !pending {
                self.owner_vms[k] = None;
                self.owner_arenas[k] = None;
                self.keep[k] = false;
                self.binds[k] = self.binds[k].wrapping_add(1);
            } else {
                remaining = true;
            }
        }
        // A closed VM accepts no new render. Once none it accepted waits for publication or
        // retirement, its context runs no further InitBM and its last epoch may go. A render
        // left on a quarantined slot keeps its VM there anyway.
        for i in 0..VM_LAST_ENTRIES {
            let Some(vm) = self.vm_last[i].as_ref().map(|last| &last._vm) else {
                continue;
            };
            if !vm.vm.is_closed() {
                continue;
            }
            let pending = (0..sizes::PB_SLOTS).any(|k| {
                !self.quarantined[k]
                    && self.pending_vms[k].as_ref().is_some_and(|p| Arc::ptr_eq(p, vm))
            });
            if pending || vm.renders_unpublished() {
                remaining = true;
            } else {
                self.vm_last[i] = None;
            }
        }
        remaining
    }
    /// Lets go of the PB heap of `vm` above its first `base_blocks` blocks, while the VM has no
    /// render left. From now on its next render starts a fresh epoch instead of reusing one of a
    /// larger heap.
    ///
    /// Returns whether that part of the heap may be unmapped: every epoch that names it was
    /// displaced from its slot, as [`Self::reclaim_closed`] needs, and is not the last one the
    /// VM's own context ran ([`Self::vm_last`]), which that context's next InitBM still writes
    /// back. If not, it is safe once the VM has rendered with a smaller heap.
    pub(crate) fn release_idle_heap(
        &mut self,
        vm: &Arc<super::vm::VmState>,
        base_blocks: u32,
    ) -> bool {
        let grown = |epoch: &Option<Arc<PbEpoch>>| {
            epoch
                .as_ref()
                .is_some_and(|e| Arc::ptr_eq(&e._vm, vm) && e.heap_blocks() > base_blocks)
        };
        let of_vm = |lease: &Option<Arc<super::vm::VmState>>| {
            lease.as_ref().is_some_and(|v| Arc::ptr_eq(v, vm))
        };
        let last = self.vm_last.get(vm.slot as usize).and_then(Option::as_ref);
        // When the VM's last epoch was published. Retirements of different render queue pairs may
        // be observed out of order, so a grown heap must also have been published before it.
        let last_seq = (0..sizes::PB_SLOTS)
            .find(|&k| {
                last.zip(self.owners[k].as_ref())
                    .is_some_and(|(last, owner)| Arc::ptr_eq(last, owner))
            })
            .map(|k| self.slot_seq[k]);
        let mut in_use = last.is_none_or(|e| e.heap_blocks() > base_blocks);
        for k in 0..sizes::PB_SLOTS {
            in_use |= of_vm(&self.pending_vms[k]) || grown(&self.quarantined_epochs[k]);
            if grown(&self.owners[k]) {
                self.keep[k] = false;
                self.binds[k] = self.binds[k].wrapping_add(1);
                in_use |= !self.slot_displaced(k)
                    || last_seq.is_none_or(|seq| seq < self.slot_seq[k]);
            }
        }
        if in_use {
            return false;
        }
        for k in 0..sizes::PB_SLOTS {
            if of_vm(&self.owner_vms[k]) && self.slot_displaced(k) {
                self.owner_arenas[k] = None;
            }
        }
        true
    }
    #[allow(dead_code)]
    pub(crate) fn retire_binding(&mut self, k: usize, epoch: &Arc<PbEpoch>) -> Result {
        *self.owners.get_mut(k).ok_or(EINVAL)? = Some(epoch.clone());
        *self.retained_pb.get_mut(k).ok_or(EINVAL)? = Some(epoch.records_lease());
        Ok(())
    }
    pub(crate) fn stats(&self) -> PbStats {
        PbStats {
            quarantined: self.quarantined.iter().filter(|&&q| q).count() as u64,
            ..self.stats
        }
    }

    pub(crate) fn write_pb_stats(stats: &PbStats, f: &mut impl fmt::Write) -> fmt::Result {
        writeln!(
            f,
            "pb: M4 private allocators blocks {} requests {} bad {} reused {} fresh {} kept {} quarantined {} released {}",
            buffer::MAX_BLOCKS,
            stats.requests,
            stats.bad,
            stats.reused,
            stats.fresh,
            stats.kept,
            stats.quarantined,
            stats.released
        )
    }
}

/// One never-reinitialized PB manager installation. Unless a same-VM command reuses its
/// slot's retired epoch, every command gets a fresh manager and full InitBM; no host reset of
/// exposed firmware cursors is required.
pub(crate) struct PbEpoch(crate::cleanup::Deferred<PbEpochInner>);
impl core::ops::Deref for PbEpoch {
    type Target = PbEpochInner;
    fn deref(&self) -> &Self::Target {
        &self.0
    }
}
pub(crate) struct PbEpochInner {
    pages: Arc<FwObject>,
    pages_gpu: u64,
    blocks: Arc<FwObject>,
    ring: Arc<FwObject>,
    counter: Arc<FwObject>,
    pub(crate) misc: Arc<FwObject>,
    pub(crate) initbm: Arc<FwObject>,
    assigned: AtomicU32,
    heap_blocks: AtomicU32,
    prepared_heap_gva: AtomicU64,
    prepared_layout_id_a: AtomicU32,
    /// High-water block count previously written into the zero-allocated `pages`/`blocks` lists,
    /// so fresh `InitBM` seeding writes only the active prefix (plus any shrink tail).
    seeded_blocks: AtomicU32,
    scs: AtomicBool,
    exposed: AtomicBool,
    // Unmap the private `pages_gpu` client alias BEFORE releasing `records_lease` (so no VM
    // retains a client mapping when the record set returns to `PbRecordPool`) and BEFORE
    // releasing the VM's aliases and ASID.
    _objects: Objects,
    /// Device-lifetime firmware lease keeping `cached_records` (`managers[0..PB_SLOTS]`,
    /// `initbm`), `blocks` (`FwCoherent`), `pages` (`Shared`), and `nc_records` (`ring`,
    /// `counter`, `misc`, `Fw`) mapped across closed-VM reclaim until a newer `InitBM`
    /// overwrites `pb_mgr_table[k]`.
    records_lease: Arc<PbRecordLease>,
    _vm: Arc<super::vm::VmState>,
    // Return admission credit only after deferred unmap and binding release.
    _permit: super::budget::Permit,
}
impl PbEpoch {
    #[allow(dead_code)]
    pub(crate) fn new(
        factory: &super::object::Factory,
        vm: &Arc<super::vm::VmState>,
        permit: super::budget::Permit,
    ) -> Result<Arc<Self>> {
        Self::new_for(factory, vm, permit, None)
    }

    /// Allocates or recycles a PB epoch compatible with `target_heap_blocks` (`None` accepts
    /// only unbound record sets).
    pub(crate) fn new_for(
        factory: &super::object::Factory,
        vm: &Arc<super::vm::VmState>,
        permit: super::budget::Permit,
        target_heap_blocks: Option<u32>,
    ) -> Result<Arc<Self>> {
        let (records_lease, used) = factory
            .pb_record_pool()
            .take_for(factory, target_heap_blocks)?;
        if used {
            records_lease.pages.fill(0, 0, records_lease.pages.size)?;
            records_lease
                .nc_records
                .fill(0, 0, records_lease.nc_records.size)?;
            records_lease.initbm.fill(0, 0, records_lease.initbm.size)?;
            // Once a persistent record set has been exposed to firmware, its ASC-cached
            // `pb_mgr` slot images and read-only `blocks` table stay untouched by the host;
            // only never-exposed entries are cleared on reuse.
            if !records_lease.is_bound() {
                records_lease
                    .cached_records
                    .fill(0, 0, records_lease.cached_records.size)?;
                records_lease.blocks.fill(0, 0, records_lease.blocks.size)?;
            }
        }
        let mut o = factory.objects(&vm.vm);
        o.map_client_at(&records_lease.pages, records_lease.pages_gpu)?;
        let mut inner = PbEpochInner {
            pages: records_lease.pages.clone(),
            pages_gpu: records_lease.pages_gpu,
            blocks: records_lease.blocks.clone(),
            ring: records_lease.ring.clone(),
            counter: records_lease.counter.clone(),
            misc: records_lease.misc.clone(),
            initbm: records_lease.initbm.clone(),
            assigned: AtomicU32::new(u32::MAX),
            heap_blocks: AtomicU32::new(0),
            prepared_heap_gva: AtomicU64::new(0),
            prepared_layout_id_a: AtomicU32::new(0),
            seeded_blocks: AtomicU32::new(0),
            scs: AtomicBool::new(false),
            exposed: AtomicBool::new(false),
            _objects: o,
            records_lease,
            _vm: vm.clone(),
            _permit: permit,
        };
        inner._objects.finish_private()?;
        Ok(Arc::new(
            Self(crate::cleanup::Deferred::new(inner)?),
            GFP_KERNEL,
        )?)
    }

    /// Device-lifetime lease retaining this epoch's PB manager, block-list, and control records.
    pub(crate) fn records_lease(&self) -> Arc<PbRecordLease> {
        self.records_lease.clone()
    }

    /// Permanent heap-block binding of this epoch's underlying record set (`0` if unbound).
    pub(crate) fn bound_blocks(&self) -> u32 {
        self.records_lease.bound_blocks()
    }

    /// Firmware VA of the assigned slot's ASC-cached `pb_mgr` record.
    pub(crate) fn manager_va(&self) -> Result<u64> {
        let k = self.assigned.load(Ordering::Acquire) as usize;
        self.records_lease.manager_va(k)
    }

    /// Records a published render flight using this PB epoch's firmware records.
    ///
    /// Leaves the uncached PB `counter` at its initial `1` rather than advancing it per flight:
    /// on 26B123, matching `pb_mgr->completed_passes == *counter_ptr` triggers hardware PB slot
    /// unload (`[SGX+0x1c860]`) on every flight, forcing a costly reload on the next render.
    /// Because exposed per-slot `pb_mgr` records in `cached_records` are never overwritten by the
    /// host after first exposure, epoch recycling never depends on firmware write-back.
    #[allow(dead_code)]
    pub(crate) fn publish_flight(&self) {
        self.records_lease.publish();
    }

    /// Records a normal full retirement of a render flight using this PB epoch's firmware records.
    #[allow(dead_code)]
    pub(crate) fn retire_flight(&self) {
        self.records_lease.retire();
    }

    /// Permanently prevents this PB epoch's firmware records from recycling.
    pub(crate) fn quarantine(&self) {
        self.records_lease.quarantine();
    }

    /// Seed only unpublished storage. A retry may choose another physical slot; after
    /// exposure neither the manager nor any of its firmware-mutated lists is reset.
    #[allow(dead_code)]
    pub(crate) fn prepare(&self, k: usize, heap: u64, heap_blocks: u32) -> Result {
        self.prepare_with_scs(k, heap, heap_blocks, false)
    }

    /// Like [`Self::prepare`], recording whether this epoch is bound to the VM's SCS-capable
    /// render allocators (`scs == true`) or its base allocators (`scs == false`).
    #[allow(dead_code)]
    pub(crate) fn prepare_with_scs(
        &self,
        k: usize,
        heap: u64,
        heap_blocks: u32,
        scs: bool,
    ) -> Result {
        self.prepare_with_scs_for(&buffer::pb_manager::V25G83, k, heap, heap_blocks, scs)
    }

    /// Like [`Self::prepare_with_scs`], encoding the PB manager with `layout` for the active
    /// firmware ABI.
    pub(crate) fn prepare_with_scs_for(
        &self,
        layout: &buffer::pb_manager::Layout,
        k: usize,
        heap: u64,
        heap_blocks: u32,
        scs: bool,
    ) -> Result {
        if k >= sizes::PB_SLOTS
            || self.exposed.load(Ordering::Acquire)
            || heap_blocks == 0
            || heap_blocks > buffer::MAX_BLOCKS
            || !self
                .records_lease
                .matches_binding(layout.id_a as u32, heap, heap_blocks)
        {
            return Err(EINVAL);
        }
        // Only the backed part of the heap is named; the rest of the zero-allocated lists stays
        // zero. On an unpublished retry with fewer blocks, clear the previously seeded tail.
        let prev_blocks = self.seeded_blocks.load(Ordering::Acquire);
        let write_blocks = heap_blocks.max(prev_blocks);
        self.seeded_blocks.store(write_blocks, Ordering::Release);
        let pages = heap_blocks * buffer::PAGES_PER_BLOCK;
        let write_pages = write_blocks * buffer::PAGES_PER_BLOCK;
        write_records(&self.pages, write_pages as usize, |i| {
            let i = i as u32;
            (if i < pages {
                buffer::page_record(heap, i)
            } else {
                0
            })
            .to_le_bytes()
        })?;
        // Firmware never mutates the block list; once this persistent record set has been
        // exposed for `(heap, heap_blocks)`, its `blocks` list already holds the exact table.
        if !self.records_lease.is_bound() {
            write_records(&self.blocks, write_blocks as usize, |i| {
                let b = i as u32;
                u64::from(if b < heap_blocks {
                    buffer::block_record(heap, b)
                } else {
                    0
                })
                .to_le_bytes()
            })?;
        }
        let posted = super::params::pb_posted_blocks(heap_blocks);
        self.ring.w32(0, posted)?;
        self.ring.w32(4, posted)?;
        self.counter.w64(0, 1)?;
        // Once slot `k`'s ASC-cached `pb_mgr` has been exposed to firmware, the host never
        // writes to it again: every static field (`parameter_id`, `pages_fw`, `pages_gpu`,
        // `blocks_fw`, `ring_fw`, `counter_fw`, `heap_blocks`) is invariant for this set and
        // slot, and firmware's `InitBM` resets the live cursors on the ASC-cached line itself.
        if !self.records_lease.slot_is_exposed(k) {
            let off = super::resources::PbRecordSet::manager_offset(k)?;
            self.records_lease.cached_records.write(
                off,
                &buffer::pb_manager_image_for(
                    layout,
                    k as u32,
                    self.pages.va,
                    self.pages_gpu,
                    self.blocks.va,
                    self.ring.va,
                    self.counter.va,
                    heap_blocks,
                ),
            )?;
        }
        self.seeded_blocks.store(heap_blocks, Ordering::Release);
        self.assigned.store(k as u32, Ordering::Release);
        self.heap_blocks.store(heap_blocks, Ordering::Release);
        self.prepared_heap_gva.store(heap, Ordering::Release);
        self.prepared_layout_id_a
            .store(layout.id_a as u32, Ordering::Release);
        self.scs.store(scs, Ordering::Release);
        Ok(())
    }
    pub(crate) fn heap_blocks(&self) -> u32 {
        self.heap_blocks.load(Ordering::Acquire)
    }
    pub(crate) fn scs(&self) -> bool {
        self.scs.load(Ordering::Acquire)
    }
    pub(crate) fn check_assignment(&self, k: usize) -> Result {
        if self.assigned.load(Ordering::Acquire) != k as u32 {
            return Err(EINVAL);
        }
        Ok(())
    }
    pub(crate) fn expose(&self) {
        let k = self.assigned.load(Ordering::Acquire) as usize;
        let blocks = self.heap_blocks.load(Ordering::Acquire);
        let heap = self.prepared_heap_gva.load(Ordering::Acquire);
        let layout_id_a = self.prepared_layout_id_a.load(Ordering::Acquire);
        self.records_lease
            .mark_slot_exposed(k, layout_id_a, heap, blocks);
        self.exposed.store(true, Ordering::Release);
    }
    /// Never handed to the firmware: its storage may serve another render of its VM.
    pub(crate) fn unexposed(&self) -> bool {
        !self.exposed.load(Ordering::Acquire)
    }
}

impl Firmware {
    pub(crate) fn init_render_pools(&mut self, rebuild: bool) -> Result {
        // An abort must quarantine its allocation set. M4 has no qualified allocator reset.
        if rebuild {
            return Err(EIO);
        }
        Ok(())
    }
    pub(crate) fn answer_growth(&mut self) -> Result {
        // M4 publishes its entire bounded heap up front; G15's event-7/device-control
        // protocol is not an M4 ABI. Never synthesize an unqualified firmware reply.
        if !self.events.grow.is_empty() {
            self.pools.stats.requests += self.events.grow.len() as u64;
            self.pools.stats.bad += self.events.grow.len() as u64;
            return Err(super::boot::eproto());
        }
        Ok(())
    }
}
