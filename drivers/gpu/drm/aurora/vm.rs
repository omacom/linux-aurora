// SPDX-License-Identifier: GPL-2.0-only

//! Per-VM virtual address space with single-lock, single-TLBI batched VM_BIND
//! and lockless atomic read-only status page updates.
//!

use core::mem::ManuallyDrop;
use core::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, AtomicU8, Ordering};
use kernel::alloc::kvec::PushError;
use kernel::bindings;
use kernel::device::{Bound, Device};
use kernel::dma_fence::Fence;
use kernel::drm::gem::{BaseObject, IntoGEMObject};
use kernel::prelude::*;
use kernel::rbtree::{RBTree, RBTreeNodeReservation};
use kernel::sync::aref::ARef;
use kernel::sync::{new_mutex, new_spinlock, Arc, Mutex, MutexGuard, SpinLock};
use kernel::time::{Delta, Instant, Monotonic};
use kernel::uapi;

use crate::abi::{put_u32, put_u64};
use crate::chip::{ChipSpec, PAGE_SIZE};
use crate::driver::AuroraDrmDevice;
use crate::fence::{EngineTime, FwTimes, StampSlot};
use crate::file::{FileQuota, QuotaClaim, QuotaKind};
use crate::fw::{
    ClassicRenderPipe, Firmware, FwObj,
    CL_R_FS_QSTATE_OFF, CL_R_FS_USER_STAMP_OFF, CL_R_TA_QSTATE_OFF, CL_R_TA_USER_STAMP_OFF,
};
use crate::gem::{self, AuroraBo};
use crate::shim::{self, PinnedPages};
use crate::target::{target_arena_end, target_arena_start, VaArena};
use crate::uat::{
    encode_user_pte, PgTable, Uat, CONST_SCRATCH, CONST_ZERO,
    PTE_GPU_FW_SHARED_RW, PTE_GPU_SHARED_RO, PTE_GPU_SHARED_RW, PTE_NG,
};

const DEFAULT_KERNEL_HOLE_START: u64 = 0x70_0000_0000;
const DEFAULT_KERNEL_HOLE_END: u64 = 0x71_0000_0000;
const SKSM_COMPACT_RESV_START: u64 = 0x10_0200_0000;
const M5_COMP_RESV_START: u64 = 0x11_0400_0000;
const M5_COMP_RESV_END: u64 = 0x11_8400_0000;
const M5_REND_RESV_START: u64 = 0x12_0000_0000;
const M5_REND_RESV_END: u64 = 0x13_0000_0000;
pub(crate) const M5_CANONICAL_RESV_START: u64 = 0x80_0000_0000;
pub(crate) const M5_CANONICAL_RESV_END: u64 = 0x90_0000_0000;

const VALID_VM_PROT: u32 = uapi::drm_aurora_vm_bind_prot_DRM_AURORA_VM_PROT_READ
    | uapi::drm_aurora_vm_bind_prot_DRM_AURORA_VM_PROT_WRITE
    | uapi::drm_aurora_vm_bind_prot_DRM_AURORA_VM_PROT_CACHED;

const COMPUTE_POOL_BYTES: usize = 0x0200_0000;
pub(crate) const COMPUTE_STATE_BYTES: usize = 0x0002_0000;
pub(crate) const COMPUTE_LIST_BYTES: usize = 0x0000_4000;
const UMA_SEEDS: usize = COMPUTE_POOL_BYTES / 0x1000;
const COMPUTE_PREEMPT_BYTES: usize = 0x0000_4000;
const MAX_COMPUTE_PREEMPT_BYTES: usize = 0x0000_8000; /* 32 KiB (8 clusters, G15D) */
const COMPUTE_AUX_BYTES: usize = 0x0000_4000;
const COMPUTE_CTX_STORE_BYTES: usize = 0x0004_0000; /* 256 KiB (<=2 clusters) */
const MAX_COMPUTE_CTX_STORE_BYTES: usize = 0x0010_0000; /* 1 MiB (8 clusters, G15D) */
const C_POOL_GVA: u64 = 0x70_0400_0000;
const C_STATE_GVA: u64 = 0x70_0600_0000;
const C_LIST_GVA: u64 = 0x70_0602_0000;
const C_PREEMPT_GVA: u64 = 0x70_0603_0000;
const C_AUX_GVA: u64 = 0x70_0604_0000;
const C_CTX_STORE_GVA: u64 = 0x70_0608_0000;

pub(crate) const CLASSIC_RENDER_SLOTS: usize = 16;
pub(crate) const CLASSIC_TPC_BYTES: usize = 0x0020_0000;
pub(crate) const CLASSIC_TILEMAP_BYTES: usize = 0x0010_0000;
const PB_HEAP_BLOCKS: u32 = 512;
pub(crate) const PB_HEAP_BYTES: usize = (PB_HEAP_BLOCKS as usize) * 0x20000;
const PB_HEAP_GVA: u64 = 0x70_c000_0000;
/// Shared per-pool 64-segment clustered tilemap buffer for multi-cluster Classic G15 GPUs
/// (`0x70_8000_0000..0x70_8100_0000`, between SCS compute pools and SCS compute records).
const CLASSIC_CT_GVA: u64 = 0x70_8000_0000;
pub(crate) const CLASSIC_CT_BYTES: usize = 0x0100_0000;
pub(crate) const CLASSIC_CT_PTE: u64 = PTE_GPU_SHARED_RW;
const CLASSIC_CT_RANGE: (u64, u64) = (CLASSIC_CT_GVA, CLASSIC_CT_BYTES as u64);
const R_POOL_GVA: u64 = 0x70_1000_0000;
const R_STATE_GVA: u64 = 0x70_1200_0000;
const R_LIST_GVA: u64 = 0x70_1202_0000;
const R_AUX_GVA: u64 = 0x70_1203_0000;
const R_PB_PAGES_GVA: u64 = 0x70_1204_0000;
const R_PASS_BASE_GVA: u64 = 0x70_2000_0000;
const R_PASS_STRIDE_GVA: u64 = 0x0080_0000;
pub(crate) const CLASSIC_REINIT_IDLE: Delta = Delta::from_millis(50);
const CLASSIC_PASS_SLOT_BOS: [usize; 8] = [
    0x4000,
    0x4000,
    0x4000,
    0x4000,
    0x20000,
    0x4000,
    CLASSIC_TPC_BYTES,
    CLASSIC_TILEMAP_BYTES,
];

pub(crate) const CLASSIC_RENDER_POOL_BYTES: usize = {
    let mut slot = 0;
    let mut i = 0;
    while i < CLASSIC_PASS_SLOT_BOS.len() {
        slot += CLASSIC_PASS_SLOT_BOS[i];
        i += 1;
    }
    PB_HEAP_BYTES
        + COMPUTE_POOL_BYTES
        + COMPUTE_STATE_BYTES
        + COMPUTE_LIST_BYTES
        + CLASSIC_RENDER_SLOTS * slot
};

/// Shmem bytes of one VM's Classic compute pool for a given seed count, preemption buffer,
/// and context-store size.
const fn classic_compute_vm_bytes(seeds: u32, preempt_bytes: usize, ctx_bytes: usize) -> usize {
    let pool_bytes = (seeds as u64 * crate::rt::classic::SEED_BYTES) as usize;
    let state_bytes = crate::rt::classic::freelist_bytes(seeds) as usize;
    pool_bytes + state_bytes + COMPUTE_LIST_BYTES + preempt_bytes + ctx_bytes
}

const R_PASS_SPAN_BYTES: u64 = 0x28_0000 + CLASSIC_TILEMAP_BYTES as u64;

pub(crate) const CLASSIC_RENDER_CLIENT_RANGES: [(u64, u64); 6 + CLASSIC_RENDER_SLOTS] = {
    let mut r = [(0u64, 0u64); 6 + CLASSIC_RENDER_SLOTS];
    r[0] = (PB_HEAP_GVA, PB_HEAP_BYTES as u64);
    r[1] = (R_POOL_GVA, COMPUTE_POOL_BYTES as u64);
    r[2] = (R_STATE_GVA, COMPUTE_STATE_BYTES as u64);
    r[3] = (R_LIST_GVA, COMPUTE_LIST_BYTES as u64);
    r[4] = (R_AUX_GVA, PAGE_SIZE as u64);
    r[5] = (R_PB_PAGES_GVA, 0x8000);
    let mut s = 0;
    while s < CLASSIC_RENDER_SLOTS {
        r[6 + s] = (R_PASS_BASE_GVA + (s as u64) * R_PASS_STRIDE_GVA, R_PASS_SPAN_BYTES);
        s += 1;
    }
    r
};

const _: () = {
    assert!(CLASSIC_RENDER_SLOTS >= 16);
    assert!(CLASSIC_RENDER_SLOTS.is_power_of_two());
    assert!(R_PASS_SPAN_BYTES <= R_PASS_STRIDE_GVA);
    assert!(
        R_PASS_BASE_GVA + (CLASSIC_RENDER_SLOTS as u64) * R_PASS_STRIDE_GVA <= 0x70_6000_0000
    );
    assert!(CLASSIC_RENDER_SLOTS * 4 < 0x80);
};

/// Every client-VM range of a VM's private Classic compute pool (`ensure_classic_compute_mapped`),
/// parameterized by the family's base UMA pool seeds (8192 = 32 MiB on 1/2 clusters; 32768 =
/// 128 MiB on G15C/G15D), preemption buffer size (16 KiB on <=4 clusters; 32 KiB on 8 clusters),
/// and context-store size (256 KiB on 1/2 clusters; 512 KiB on 4 clusters; 1 MiB on 8 clusters).
pub(crate) const fn classic_compute_client_ranges(
    seeds: u32,
    preempt_bytes: usize,
    ctx_bytes: usize,
) -> [(u64, u64); 6] {
    let pool_bytes = seeds as u64 * crate::rt::classic::SEED_BYTES;
    let state_gva = C_POOL_GVA + pool_bytes;
    let state_bytes = crate::rt::classic::freelist_bytes(seeds);
    let list_gva = state_gva + state_bytes;
    let preempt_gva = list_gva + 0x1_0000;
    let aux_gva = list_gva + 0x2_0000;
    let ctx_gva = list_gva + 0x6_0000;
    [
        (C_POOL_GVA, pool_bytes),
        (state_gva, state_bytes),
        (list_gva, COMPUTE_LIST_BYTES as u64),
        (preempt_gva, preempt_bytes as u64),
        (ctx_gva, ctx_bytes as u64),
        (aux_gva, COMPUTE_AUX_BYTES as u64),
    ]
}

const _: () = {
    let base = classic_compute_client_ranges(
        UMA_SEEDS as u32,
        COMPUTE_PREEMPT_BYTES,
        COMPUTE_CTX_STORE_BYTES,
    );
    assert!(
        base[0].0 == C_POOL_GVA
            && base[1].0 == C_STATE_GVA
            && base[2].0 == C_LIST_GVA
            && base[3].0 == C_PREEMPT_GVA
            && base[4].0 == C_CTX_STORE_GVA
            && base[5].0 == C_AUX_GVA
    );
    let g15d = classic_compute_client_ranges(
        32768,
        MAX_COMPUTE_PREEMPT_BYTES,
        MAX_COMPUTE_CTX_STORE_BYTES,
    );
    assert!(g15d[3].0 + g15d[3].1 <= g15d[5].0);
    assert!(g15d[4].0 + g15d[4].1 <= R_POOL_GVA);
};

#[derive(Copy, Clone)]
pub(crate) struct ClassicRenderAcquire {
    pub(crate) uma_mgr_fw: u64,
    pub(crate) uma_aux_fw: [u64; 2],
    pub(crate) uma_gpu: u64,
    pub(crate) pb_mgr_fw: u64,
    pub(crate) pb_init_blocks: u32,
    pub(crate) parameter_id: u32,
    pub(crate) uma_submitted: u64,
    pub(crate) init_buffer: bool,
    pub(crate) scene_cpu: *mut u8,
    pub(crate) scene_fw: u64,
    pub(crate) tpc_gva: u64,
    pub(crate) tpc_fw: u64,
    pub(crate) tilemap_gva: u64,
    pub(crate) heap_gva: u64,
    pub(crate) scene_user_gva: u64,
    pub(crate) scene_list_gva: u64,
    pub(crate) scratch_fw: u64,
    pub(crate) pre_gva: [u64; 3],
    pub(crate) aux_gva: u64,
    pub(crate) ct_gva: u64,
    pub(crate) ct_bytes: u64,
    pub(crate) ct_meta_gva: u64,
    pub(crate) ct_meta_bytes: u64,
}

struct ClassicTpcFwMapping {
    fw: Arc<Firmware>,
    gpu_va: u64,
    size: usize,
}

impl Drop for ClassicTpcFwMapping {
    fn drop(&mut self) {
        self.fw.unmap_fw_pages(self.gpu_va, self.size);
    }
}

struct ClassicRenderPassSlot {
    pre0: PinnedPages,
    pre1: PinnedPages,
    pre2: PinnedPages,
    heap_meta: PinnedPages,
    aux: PinnedPages,
    scene_list: PinnedPages,
    ct_meta: Option<PinnedPages>,
    _tpc_fw_map: Option<ClassicTpcFwMapping>,
    tpc: PinnedPages,
    tilemap: PinnedPages,
    scene_user_fw: FwObj,
    scene_fw: FwObj,
    tpc_fw: u64,
    tpc_gva: u64,
    tilemap_gva: u64,
    heap_gva: u64,
    scene_user_gva: u64,
    scene_list_gva: u64,
    pre_gva: [u64; 3],
    aux_gva: u64,
    ct_meta_gva: u64,
    ct_meta_bytes: usize,
}

pub(crate) struct ClassicRenderPool {
    fw: Arc<Firmware>,
    pb_heap: PinnedPages,
    uma_pool: PinnedPages,
    uma_state: PinnedPages,
    uma_list: PinnedPages,
    uma_aux_fw: FwObj,
    uma_desc_fw: FwObj,
    uma_submitted_fw: FwObj,
    pb_pages_fw: FwObj,
    pb_blocks_fw: FwObj,
    pb_ring_fw: FwObj,
    pb_counter_fw: FwObj,
    pb_mgr_fw: FwObj,
    parameter_id: u32,
    is_g15_abi: bool,
    uma_submitted: AtomicU64,
    last_reset_gen: AtomicU64,
    scrubbed_rgen: AtomicU64,
    last_vm_id: AtomicU32,
    owner_vm_uid: AtomicU64,
    ct: Option<PinnedPages>,
    ct_meta_dirty: [AtomicU64; CLASSIC_RENDER_SLOTS],
    slots: KVec<ClassicRenderPassSlot>,
    _charge: gem::MemReservation,
}

pub(crate) fn prepare_unlocked<T>(
    lock: &Mutex<Option<T>>, preparing: &AtomicBool, needed: impl FnOnce(Option<&T>) -> bool,
    prepare: impl FnOnce(Option<T>) -> (Option<T>, Result),
    finish: impl FnOnce(&mut Option<T>) -> Result,
) -> Result {
    let taken = {
        let mut g = lock.lock();
        if !needed((*g).as_ref()) {
            return finish(&mut g);
        }
        preparing.store(true, Ordering::Release);
        g.take()
    };
    let (back, res) = prepare(taken);
    let mut g = lock.lock();
    if let Some(b) = back {
        if kernel::warn_on!(g.is_some()) {
            core::mem::forget(b);
        } else {
            *g = Some(b);
        }
    }
    let res = res.and_then(|()| finish(&mut g));
    preparing.store(false, Ordering::Release);
    res
}

pub(crate) fn kick_lease<T, R>(
    lock: &Mutex<Option<T>>,
    preparing: &AtomicBool,
    f: impl FnOnce(&mut Option<T>) -> R,
) -> Option<R> {
    let mut g = lock.lock();
    if preparing.load(Ordering::Acquire) {
        return None;
    }
    Some(f(&mut g))
}

pub(crate) const fn classic_ready_inline(pool: bool, mapped: bool, recovery_scrub: bool) -> bool {
    pool && mapped && !recovery_scrub
}

pub(crate) const fn classic_uma_seed_qword(list: bool, q: usize, pool_gva: u64) -> u64 {
    classic_uma_qword(list, q, pool_gva, UMA_SEEDS as u32)
}

pub(crate) const fn classic_uma_qword(list: bool, q: usize, pool_gva: u64, seeds: u32) -> u64 {
    let rows = (seeds / crate::rt::classic::SEEDS_PER_ROW) as usize;
    if !list {
        if q < seeds as usize {
            pool_gva + (q as u64) * 0x1000
        } else {
            0
        }
    } else if q % 8 == 0 && q / 8 < rows {
        (1u64 << 61) | (pool_gva + ((q / 8) as u64) * 0x20_0000)
    } else {
        0
    }
}

pub(crate) const fn classic_recovery_scrub(
    rendered_rgen: u64,
    scrubbed_rgen: u64,
    cur_rgen: u64,
) -> bool {
    rendered_rgen != cur_rgen && scrubbed_rgen != cur_rgen
}

impl ClassicRenderPool {
    pub(crate) fn recovery_scrub_pending(&self) -> bool {
        classic_recovery_scrub(
            self.last_reset_gen.load(Ordering::Acquire),
            self.scrubbed_rgen.load(Ordering::Acquire),
            self.fw.reset_generation(),
        )
    }

    pub(crate) fn owner(&self) -> u64 {
        self.owner_vm_uid.load(Ordering::Acquire)
    }

    /// Zeroes any bytes dirtied by a previous clustered render on pass slot `rslot` and records
    /// `next_dirty` bytes for the upcoming clustered render without sleeping under locks.
    pub(crate) fn prepare_ct_meta(&self, rslot: usize, next_dirty: u64) -> Result {
        let sidx = rslot % CLASSIC_RENDER_SLOTS;
        let prev = self.ct_meta_dirty[sidx].swap(next_dirty, Ordering::AcqRel);
        if prev > 0 {
            if let Some(sl) = self.slots.get(sidx) {
                if let Some(ref ct_meta) = sl.ct_meta {
                    let len = (prev as usize).min(sl.ct_meta_bytes);
                    if len > 0 {
                        if let Some(cpu) = ct_meta.cpu() {
                            // SAFETY: `len <= sl.ct_meta_bytes <= ct_meta.size()` and `cpu` is a
                            // live WC vmap owned by `sl.ct_meta`; slot `sidx` is retired/exclusive.
                            unsafe { core::ptr::write_bytes(cpu, 0, len); }
                            shim::dsb_sy();
                        } else {
                            ct_meta.zero(0, len)?;
                        }
                    }
                }
            }
        }
        Ok(())
    }

    pub(crate) fn pass_ticks(&self, rslot: usize) -> FwTimes {
        let Some(sl) = self.slots.get(rslot % CLASSIC_RENDER_SLOTS) else {
            return FwTimes::None;
        };
        // SAFETY: a pass slot's scene is 16 KiB, mapped for the pool's lifetime.
        let ticks = unsafe { sl.scene_fw.cpu.add(0x600) };
        FwTimes::ClassicRender(ticks)
    }
}

#[derive(Copy, Clone)]
pub(crate) struct ClassicComputePoolRefs {
    pub(crate) pool_state_gva: u64,
    pub(crate) page_list_gva: u64,
    pub(crate) preempt_gva: u64,
    pub(crate) aux_gva: u64,
    pub(crate) context_store_gva: u64,
    pub(crate) aux_fw: u64,
    pub(crate) descriptor_fw: u64,
    pub(crate) counter_fw: u64,
    pub(crate) its_fw: u64,
    pub(crate) uma_slot: u32,
}

struct VmClassicComputeState {
    manager: Arc<ClassicScsFw>,
    its_fw: FwObj,
    submitted: u64,
    _charge: gem::MemReservation,
    pool: PinnedPages,
    pool_state: PinnedPages,
    page_list: PinnedPages,
    preempt: PinnedPages,
    context_store: PinnedPages,
    aux_fw: FwObj,
}

pub(crate) const CLASSIC_SCS_UNITS: usize = 2;

pub(crate) const fn classic_scs_pool_gva(k: usize) -> u64 {
    0x70_6000_0000 + (k as u64) * crate::rt::classic::POOL_WINDOW
}

pub(crate) const fn classic_scs_records_gva(k: usize) -> u64 {
    0x70_b800_0000 + (k as u64) * 0x400_0000
}
const C_LIST_OFF: u64 = C_LIST_GVA - C_STATE_GVA;
const C_PREEMPT_OFF: u64 = C_PREEMPT_GVA - C_STATE_GVA;
const C_AUX_OFF: u64 = C_AUX_GVA - C_STATE_GVA;
const C_CTX_STORE_OFF: u64 = C_CTX_STORE_GVA - C_STATE_GVA;
const _: () = assert!(
    C_LIST_OFF == 0x2_0000
        && C_PREEMPT_OFF == 0x3_0000
        && C_AUX_OFF == 0x4_0000
        && C_CTX_STORE_OFF == 0x8_0000
);
const _: () = assert!(
    classic_scs_pool_gva(CLASSIC_SCS_UNITS) <= 0x70_8000_0000
        && C_PREEMPT_OFF + MAX_COMPUTE_PREEMPT_BYTES as u64 <= C_AUX_OFF
        && classic_scs_records_gva(CLASSIC_SCS_UNITS - 1)
            + C_CTX_STORE_OFF
            + MAX_COMPUTE_CTX_STORE_BYTES as u64
            <= PB_HEAP_GVA
);

/// Every client-VM range of SCS unit `k` with a pool of `seeds`, preemption buffer
/// `preempt_bytes`, and context store `ctx_bytes`.
pub(crate) const fn classic_scs_ranges_with_sizes(
    k: usize,
    seeds: u32,
    preempt_bytes: usize,
    ctx_bytes: usize,
) -> [(u64, u64); 6] {
    let pool = classic_scs_pool_gva(k);
    let pool_bytes = seeds as u64 * crate::rt::classic::SEED_BYTES;
    let r = classic_scs_records_gva(k);
    [
        (pool, pool_bytes),
        (pool + pool_bytes, crate::rt::classic::freelist_bytes(seeds)),
        (r + C_LIST_OFF, COMPUTE_LIST_BYTES as u64),
        (r + C_PREEMPT_OFF, preempt_bytes as u64),
        (r + C_CTX_STORE_OFF, ctx_bytes as u64),
        (r + C_AUX_OFF, COMPUTE_AUX_BYTES as u64),
    ]
}

/// Every client-VM range of SCS unit `k` with a pool of `seeds` and context store `ctx_bytes`.
pub(crate) const fn classic_scs_ranges_with_ctx(
    k: usize,
    seeds: u32,
    ctx_bytes: usize,
) -> [(u64, u64); 6] {
    classic_scs_ranges_with_sizes(k, seeds, COMPUTE_PREEMPT_BYTES, ctx_bytes)
}

/// Every client-VM range of SCS unit `k` with a pool of `seeds` and the default 256 KiB context store.
pub(crate) const fn classic_scs_ranges(k: usize, seeds: u32) -> [(u64, u64); 6] {
    classic_scs_ranges_with_ctx(k, seeds, COMPUTE_CTX_STORE_BYTES)
}

/// Encode a Classic compute UMA manager (`d`, at least 0xa0 bytes) at `desc_va` for UMA slot
/// `uma_slot`: its freelist at `state_gva` of `records`, `seeds` seeds, its page list at
/// `list_gva` and their valid rows, its submission counter at `counter_va` (stock
/// `compute_uma_manager_image`, g16/fw/buffer.rs:210-258). +0x00 names the manager itself, as
/// the slot can outlive any work descriptor.
#[allow(clippy::too_many_arguments)]
pub(crate) fn encode_classic_compute_uma_manager(
    d: &mut [u8], desc_va: u64, uma_slot: u32, state_gva: u64, list_gva: u64, counter_va: u64,
    seeds: u32, records: u32,
) {
    d.fill(0);
    put_u64(d, 0x00, desc_va);
    put_u32(d, 0x08, uma_slot);
    put_u32(d, 0x10, 2);
    put_u64(d, 0x14, state_gva);
    put_u32(d, 0x1c, records);
    put_u32(d, 0x24, seeds);
    put_u32(d, 0x2c, seeds);
    put_u64(d, 0x30, list_gva);
    put_u32(d, 0x40, 4);
    put_u32(d, 0x48, crate::rt::classic::row_words(seeds));
    put_u64(d, 0x4c, counter_va);
    put_u32(d, 0x5c, 1);
    put_u32(d, 0x84, 1);
    put_u32(d, 0x94, 2);
}

pub(crate) struct ClassicScsFw {
    desc: FwObj,
    counter: FwObj,
}

const UMA_COUNTER_OFF: usize = 0x100;

pub(crate) fn init_classic_base_manager_with_counter(
    bytes: &mut [u8], desc_va: u64, counter_va: u64,
) {
    encode_classic_compute_uma_manager(
        bytes,
        desc_va,
        1,
        C_STATE_GVA,
        C_LIST_GVA,
        counter_va,
        UMA_SEEDS as u32,
        crate::rt::classic::freelist_records(UMA_SEEDS as u32),
    );
}

#[cfg(CONFIG_KUNIT = "y")]
pub(crate) fn init_classic_base_manager(bytes: &mut [u8], va: u64) {
    init_classic_base_manager_with_counter(bytes, va, va + UMA_COUNTER_OFF as u64);
}

struct ClassicScsUnit {
    fw: Arc<ClassicScsFw>,
    its_fw: FwObj,
    aux_fw: FwObj,
    pool: PinnedPages,
    freelist: PinnedPages,
    page_list: PinnedPages,
    preempt: PinnedPages,
    context_store: PinnedPages,
    submitted: u64,
}

struct VmClassicScs {
    _charge: gem::MemReservation,
    seeds: u32,
    units: KVec<ClassicScsUnit>,
    next: usize,
}

const CLASSIC_SCS_RENDER_POOL_GVA: u64 = 0x70_d000_0000;
const CLASSIC_SCS_RENDER_RECORDS_GVA: u64 = R_POOL_GVA + 0x210_0000;
const R_LIST_OFF: u64 = R_LIST_GVA - R_STATE_GVA;
const R_AUX_OFF: u64 = R_AUX_GVA - R_STATE_GVA;
const _: () = assert!(
    R_LIST_OFF == 0x2_0000
        && R_AUX_OFF == 0x3_0000
        && CLASSIC_SCS_RENDER_POOL_GVA == PB_HEAP_GVA + 0x1000_0000
        && CLASSIC_SCS_RENDER_POOL_GVA + crate::rt::classic::WIDE_RENDER_WINDOW
            <= DEFAULT_KERNEL_HOLE_END
        && CLASSIC_SCS_RENDER_RECORDS_GVA > R_PB_PAGES_GVA + 0x8000
        && CLASSIC_SCS_RENDER_RECORDS_GVA + R_AUX_OFF + PAGE_SIZE as u64 <= R_PASS_BASE_GVA
);

pub(crate) const fn classic_scs_render_ranges(seeds: u32) -> [(u64, u64); 4] {
    let pool_bytes = seeds as u64 * crate::rt::classic::SEED_BYTES;
    let r = CLASSIC_SCS_RENDER_RECORDS_GVA;
    [
        (CLASSIC_SCS_RENDER_POOL_GVA, pool_bytes),
        (CLASSIC_SCS_RENDER_POOL_GVA + pool_bytes, crate::rt::classic::freelist_bytes(seeds)),
        (r + R_LIST_OFF, COMPUTE_LIST_BYTES as u64),
        (r + R_AUX_OFF, PAGE_SIZE as u64),
    ]
}

pub(crate) struct ClassicScsRender {
    _charge: gem::MemReservation,
    seeds: u32,
    fw: Arc<ClassicScsFw>,
    aux_fw: FwObj,
    pool: PinnedPages,
    freelist: PinnedPages,
    page_list: PinnedPages,
    submitted: u64,
    param: Option<u32>,
}

pub(crate) struct VmMapping {
    pub(crate) size: u64,
    pub(crate) bo_offset: u64,
    pub(crate) prot: u32,
    pub(crate) single_page: bool,
    pub(crate) _bo: Option<ARef<AuroraBo>>,
}

impl VmMapping {
    fn tail_from(&self, start: u64, end: u64, at: u64) -> Self {
        Self {
            size: end - at,
            bo_offset: if self.single_page {
                self.bo_offset
            } else {
                self.bo_offset.saturating_add(at - start)
            },
            prot: self.prot,
            single_page: self.single_page,
            _bo: self._bo.clone(),
        }
    }
}

type MapNode = RBTreeNodeReservation<u64, VmMapping>;

const SPARE_MAP_NODES: usize = 16;

pub(crate) struct Mappings {
    tree: RBTree<u64, VmMapping>,
    spare: KVec<MapNode>,
}

impl Mappings {
    pub(crate) fn new() -> Self {
        Self {
            tree: RBTree::new(),
            spare: KVec::new(),
        }
    }

    pub(crate) fn reserve(&mut self, inserts: usize, gfp: kernel::alloc::Flags) -> Result {
        if self.spare.len() >= inserts {
            return Ok(());
        }
        self.spare.reserve(inserts.max(SPARE_MAP_NODES) - self.spare.len(), gfp)?;
        while self.spare.len() < inserts {
            let node = MapNode::new(gfp)?;
            if let Err(PushError(node)) = self.spare.push_within_capacity(node) {
                drop(node);
                return Err(ENOMEM);
            }
        }
        Ok(())
    }

    pub(crate) fn trim(&mut self) {
        self.spare.truncate(SPARE_MAP_NODES);
    }

    fn last_at_or_before(&self, va: u64) -> Option<u64> {
        match self.tree.cursor_lower_bound(&va) {
            Some(c) if *c.current().0 == va => Some(va),
            Some(c) => c.peek_prev().map(|(k, _)| *k),
            None => self.tree.cursor_back().map(|c| *c.current().0),
        }
    }

    #[inline]
    fn start_before(&self, va: u64) -> Option<u64> {
        self.last_at_or_before(va.checked_sub(1)?)
    }

    pub(crate) fn find(&self, va: u64) -> Option<(u64, &VmMapping)> {
        let start = self.last_at_or_before(va)?;
        let m = self.tree.get(&start)?;
        (start.saturating_add(m.size) > va).then_some((start, m))
    }

    pub(crate) fn for_each_overlapping(
        &mut self, va: u64, size: u64, mut f: impl FnMut(u64, &VmMapping),
    ) {
        if self.tree.is_empty() || size == 0 {
            return;
        }
        let end = va.saturating_add(size);
        let mut cur = self.tree.cursor_lower_bound_mut(&va);
        match cur {
            Some(ref c) => {
                if let Some((&prev_va, prev_m)) = c.peek_prev() {
                    if prev_va.saturating_add(prev_m.size) > va {
                        f(prev_va, prev_m);
                    }
                }
            }
            None => {
                if let Some(c) = self.tree.cursor_back_mut() {
                    let (&prev_va, prev_m) = c.current();
                    if prev_va.saturating_add(prev_m.size) > va {
                        f(prev_va, prev_m);
                    }
                }
                return;
            }
        }
        while let Some(c) = cur {
            let (&start, m) = c.current();
            if start >= end {
                break;
            }
            f(start, m);
            cur = c.move_next();
        }
    }

    pub(crate) fn count_overlapping_cached(&mut self, va: u64, size: u64) -> (usize, bool) {
        let cached = uapi::drm_aurora_vm_bind_prot_DRM_AURORA_VM_PROT_CACHED;
        let mut n = 0usize;
        let mut any_cached = false;
        self.for_each_overlapping(va, size, |_, m| {
            n += 1;
            if m.prot & cached != 0 {
                any_cached = true;
            }
        });
        (n, any_cached)
    }

    #[cfg(CONFIG_KUNIT = "y")]
    pub(crate) fn count_overlapping(&mut self, va: u64, size: u64) -> usize {
        self.count_overlapping_cached(va, size).0
    }

    pub(crate) fn insert(&mut self, va: u64, m: VmMapping) {
        match self.spare.pop() {
            Some(node) => {
                self.tree.insert(node.into_node(va, m));
            }
            None => {
                kernel::pr_warn_once!(
                    "drm_aurora: no reserved mapping node, leaking a BO reference\n"
                );
                core::mem::forget(m);
            }
        }
    }

    pub(crate) fn clear(&mut self, va: u64, size: u64, dead: &mut KVVec<ARef<AuroraBo>>) -> bool {
        let end = va.saturating_add(size);
        let mut hit = false;
        if let Some(start) = self.start_before(va) {
            let mut split = None;
            if let Some(m) = self.tree.get_mut(&start) {
                let m_end = start.saturating_add(m.size);
                if m_end > va {
                    hit = true;
                    if m_end > end {
                        split = Some(m.tail_from(start, m_end, end));
                    }
                    m.size = va - start;
                }
            }
            if let Some(right) = split {
                self.insert(end, right);
                return true;
            }
        }
        let mut cur = self.tree.cursor_lower_bound_mut(&va);
        while let Some(mut c) = cur {
            let start = *c.current().0;
            if start < va || start >= end {
                break;
            }
            hit = true;
            let m_end = start.saturating_add(c.current().1.size);
            if m_end > end {
                let tail = c.current().1.tail_from(start, m_end, end);
                let (_, node) = c.remove_current();
                self.tree.insert(node.into_reservation().into_node(end, tail));
                break;
            }
            let bo = c.current_mut().1._bo.take();
            let (next, node) = c.remove_current();
            if let Some(bo) = bo {
                if let Err(PushError(bo)) = dead.push_within_capacity(bo) {
                    kernel::pr_warn_once!("drm_aurora: unbind list full, leaking a BO reference\n");
                    core::mem::forget(bo);
                }
            }
            let _ = self.spare.push_within_capacity(node.into_reservation());
            cur = next;
        }
        hit
    }

    #[cfg(CONFIG_KUNIT = "y")]
    pub(crate) fn iter(&self) -> impl Iterator<Item = (u64, &VmMapping)> {
        self.tree.iter().map(|(k, m)| (*k, m))
    }

    #[cfg(CONFIG_KUNIT = "y")]
    pub(crate) fn is_empty(&self) -> bool {
        self.tree.is_empty()
    }

    pub(crate) fn take_all(&mut self) -> RBTree<u64, VmMapping> {
        core::mem::take(&mut self.tree)
    }
}

#[derive(Default)]
pub(crate) struct BindBreaks {
    pending: Option<(u64, u64)>,
}

impl BindBreaks {
    pub(crate) fn clear(
        &mut self, pt: &mut PgTable, va: u64, size: u64, unmap: bool,
    ) -> Option<(u64, u64)> {
        let end = va + size;
        if pt.clear_range(va, size) != 0 {
            self.pending = Some(match self.pending {
                Some((lo, hi)) => (lo.min(va), hi.max(end)),
                None => (va, end),
            });
        }
        let (lo, hi) = self.pending?;
        if unmap || end <= lo || va >= hi {
            return None;
        }
        self.pending = None;
        Some((lo, hi - lo))
    }
}

pub(crate) fn downgrade_cached_range(
    pt: &mut PgTable, mappings: &mut Mappings, va: u64, size: u64,
) -> Option<(u64, u64)> {
    let cached = uapi::drm_aurora_vm_bind_prot_DRM_AURORA_VM_PROT_CACHED;
    let end = va.saturating_add(size);
    let mut lo = u64::MAX;
    let mut hi = 0u64;
    mappings.for_each_overlapping(va, size, |m_va, m| {
        if m.prot & cached == 0 {
            return;
        }
        let ov_lo = va.max(m_va);
        let ov_hi = end.min(m_va.saturating_add(m.size));
        if ov_lo < ov_hi {
            pt.reprot_user(ov_lo, ov_hi - ov_lo, m.prot & !cached);
            lo = lo.min(ov_lo);
            hi = hi.max(ov_hi);
        }
    });
    (lo < hi).then_some((lo, hi))
}

struct RenderPairClaim {
    leased: bool,
    kept: Option<QuotaClaim>,
}

pub(crate) enum ClassicRenderLock<'a> {
    Locked(MutexGuard<'a, Option<VmClassicRenderState>>, u64),
    Kept(Option<Fence>),
}

pub(crate) const fn classic_initbm(
    submitted: u64, reset_changed: bool, last_vm: u32, vm: u32,
) -> bool {
    submitted == 0 || reset_changed || last_vm != vm
}

pub(crate) const CLASSIC_SLOT_SPIN_ITERS: u32 = 8;
pub(crate) const CLASSIC_SLOT_SPIN_US: i64 = 2;
pub(crate) const CLASSIC_SLOT_SETTLE_LIMIT_NS: u64 = 500_000_000;

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub(crate) enum ClassicSlotSettle {
    Spin,
    Keep,
    TimedOut,
}

pub(crate) const fn classic_slot_settle_step(
    spins: u32,
    waited_ns: u64,
    limit_ns: u64,
) -> ClassicSlotSettle {
    if spins < CLASSIC_SLOT_SPIN_ITERS {
        ClassicSlotSettle::Spin
    } else if waited_ns >= limit_ns {
        ClassicSlotSettle::TimedOut
    } else {
        ClassicSlotSettle::Keep
    }
}

pub(crate) fn classic_slot_gate(oldest: Option<Fence>, from_kick: bool) -> Option<Option<Fence>> {
    match oldest {
        Some(f) => Some(Some(f)),
        None if from_kick => Some(None),
        None => None,
    }
}

pub(crate) struct VmClassicRenderState {
    pub(crate) fw: Arc<Firmware>,
    pub(crate) pipe: KBox<ClassicRenderPipe>,
    pub(crate) stamp_slot: Arc<StampSlot>,
    pub(crate) last_render_had_initbm: bool,
    claim: QuotaClaim,
}

struct VmInner {
    pt: ManuallyDrop<PgTable>,
    mappings: Mappings,
    binding: AsidBinding,
    binding_claim: Option<QuotaClaim>,
}

#[derive(Debug)]
pub(crate) struct AsidBinding {
    asid: u32,
    queues: u32,
}

impl AsidBinding {
    pub(crate) const fn new() -> Self {
        Self { asid: 0, queues: 0 }
    }

    #[inline]
    pub(crate) const fn asid(&self) -> u32 {
        self.asid
    }

    pub(crate) fn attach(&mut self, bind: impl FnOnce() -> Result<u32>) -> Result<u32> {
        if self.asid == 0 {
            self.asid = bind()?;
        }
        self.queues += 1;
        Ok(self.asid)
    }

    pub(crate) fn detach(&mut self, pinned: bool, unbind: impl FnOnce(u32) -> bool) -> Option<u32> {
        self.queues = self.queues.saturating_sub(1);
        if self.queues != 0 || pinned || self.asid == 0 || !unbind(self.asid) {
            return None;
        }
        Some(core::mem::replace(&mut self.asid, 0))
    }
}

pub(crate) struct QueueAttach(Option<Arc<Vm>>);

impl QueueAttach {
    pub(crate) fn new(vm: Arc<Vm>, witnessed: u64, names: u64) -> Result<Self> {
        vm.attach_queue(witnessed, names)?;
        Ok(Self(Some(vm)))
    }

    pub(crate) fn keep(mut self) {
        self.0 = None;
    }
}

impl Drop for QueueAttach {
    fn drop(&mut self) {
        if let Some(vm) = self.0.take() {
            Vm::note_queue_detached(&vm, false);
        }
    }
}

static NEXT_VM_UID: AtomicU64 = AtomicU64::new(1);

pub(crate) const SKSM_WN_COUNT: usize = 63;

#[derive(Clone, Copy)]
pub(crate) struct WnLease {
    pub(crate) slot: *const StampSlot,
    pub(crate) stamp: u64,
    pub(crate) comp: *const u32,
    pub(crate) min_comp: u32,
    pub(crate) open: bool,
}

impl WnLease {
    fn completed(&self) -> bool {
        if self.open {
            return false;
        }
        // SAFETY: a queue gives back its leases (`release_sksm_wns_of`) before its stamp slot
        unsafe {
            let slot = &*self.slot;
            slot.settled_unfinished(self.stamp)
                || (slot.retired_lockless() >= self.stamp
                    && u32::from_le(core::ptr::read_volatile(self.comp)) >= self.min_comp)
        }
    }
}

pub(crate) struct WnTable {
    claimed: u64,
    lease: [Option<WnLease>; SKSM_WN_COUNT],
}

impl WnTable {
    pub(crate) const fn new() -> Self {
        Self {
            claimed: 0,
            lease: [None; SKSM_WN_COUNT],
        }
    }

    pub(crate) fn claim(&mut self, wn_next: &mut u32) -> Option<(usize, u32)> {
        for _ in 0..64 {
            let word = *wn_next;
            let next = word.wrapping_add(1);
            *wn_next = if next < 0x40 { 0x40 } else { next };
            let idx = (word & 63) as usize;
            if idx >= SKSM_WN_COUNT {
                continue;
            }
            let bit = 1u64 << idx;
            if self.claimed & bit != 0 {
                if !self.lease[idx].is_some_and(|l| l.completed()) {
                    continue;
                }
                self.lease[idx] = None;
            }
            self.claimed |= bit;
            return Some((idx, word));
        }
        None
    }

    pub(crate) fn release(&mut self, idx: usize) {
        if idx < SKSM_WN_COUNT {
            self.claimed &= !(1u64 << idx);
            self.lease[idx] = None;
        }
    }
}

// SAFETY: the leases' pointers stay valid while held (`WnLease::completed`); the table is only
unsafe impl Send for WnTable {}

#[pin_data(PinnedDrop)]
pub(crate) struct Vm {
    pub(crate) id: u32,
    uid: u64,
    asid: AtomicU32,
    asid_generation: AtomicU8,
    binding_generation: AtomicU8,
    pub(crate) kernel_start: u64,
    pub(crate) kernel_end: u64,
    raw_dev: *mut bindings::device,
    spec: &'static ChipSpec,
    uat: Arc<Uat>,
    quota: Arc<FileQuota>,
    scratch_page_cpu: *mut u8,
    scratch_page_dma: u64,
    pub(crate) status_bo: ARef<AuroraBo>,
    pub(crate) status_mmap_offset: u64,
    status_vmap: kernel::drm::gem::shmem::VMapOwned<gem::AuroraGemData, PAGE_SIZE>,
    _reservation: gem::MemReservation,
    _vm_claim: QuotaClaim,
    owner_file: *mut bindings::drm_file,
    active_queues: AtomicU32,
    quarantined: AtomicBool,
    asid_fence: AtomicU64,
    user_released: AtomicBool,
    #[pin]
    sksm_wn: SpinLock<WnTable>,
    #[pin]
    ts_vmaps: Mutex<KVec<Arc<crate::fence::TsVmap>>>,
    classic_render_mapped_pair: AtomicU32,
    #[pin]
    target_window: Mutex<VaArena>,
    #[pin]
    classic_compute_state: Mutex<Option<KBox<VmClassicComputeState>>>,
    classic_compute_mapped: AtomicBool,
    #[pin]
    classic_scs: Mutex<Option<KBox<VmClassicScs>>>,
    classic_scs_seeds: AtomicU32,
    #[pin]
    classic_scs_render: Mutex<Option<KBox<ClassicScsRender>>>,
    classic_scs_render_seeds: AtomicU32,
    classic_scs_render_param: AtomicU32,
    #[pin]
    pub(crate) classic_render_pipe: Mutex<Option<VmClassicRenderState>>,
    classic_render_preparing: AtomicBool,
    #[pin]
    classic_render_prep: Mutex<()>,
    #[pin]
    classic_render_claim: Mutex<RenderPairClaim>,
    #[pin]
    inner: Mutex<VmInner>,
}

// SAFETY: `Vm` synchronizes page tables via per-VM `Mutex` and status page via volatile atomics.
unsafe impl Send for Vm {}
// SAFETY: All interior state is synchronized.
unsafe impl Sync for Vm {}

#[inline]
pub(crate) const fn should_evict_abandoned_vm(
    is_classic: bool, user_released: bool, quarantined: bool, active_queues: u32,
) -> bool {
    !is_classic && user_released && quarantined && active_queues == 0
}

impl Vm {
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn new(
        ddev: &AuroraDrmDevice, raw_dev: *mut bindings::device,
        owner_file: *mut bindings::drm_file, spec: &'static ChipSpec, uat: Arc<Uat>,
        quota: Arc<FileQuota>, vm_claim: QuotaClaim, ledger: &Arc<gem::Ledger>,
        file_mem: &Arc<gem::FileMem>, id: u32, req_kstart: u64, req_kend: u64,
    ) -> Result<Arc<Self>> {
        let mask = (PAGE_SIZE as u64) - 1;
        let (kstart, kend) = if req_kstart == 0 && req_kend == 0 {
            if DEFAULT_KERNEL_HOLE_END <= spec.vm_end
                && DEFAULT_KERNEL_HOLE_START >= spec.vm_start
                && (DEFAULT_KERNEL_HOLE_END - DEFAULT_KERNEL_HOLE_START) >= spec.vm_kernel_min_size
            {
                (DEFAULT_KERNEL_HOLE_START, DEFAULT_KERNEL_HOLE_END)
            } else {
                let ks = spec.vm_end.saturating_sub(spec.vm_kernel_min_size) & !mask;
                (ks, spec.vm_end & !mask)
            }
        } else {
            if (req_kstart & mask) != 0
                || (req_kend & mask) != 0
                || req_kend <= req_kstart
                || req_kstart < spec.vm_start
                || req_kend > spec.vm_end
                || (req_kend - req_kstart) < spec.vm_kernel_min_size
            {
                return Err(EINVAL);
            }
            (req_kstart, req_kend)
        };

        let reservation =
            gem::MemReservation::user_pinned(ledger, (3 * PAGE_SIZE) as u64, file_mem)?;

        let status_bo = gem::create_internal_bo(ddev, PAGE_SIZE, true)?;
        let status_mmap_offset = status_bo.create_mmap_offset()?;
        let status_vmap = status_bo.owned_vmap::<PAGE_SIZE>()?;

        let ptr = status_vmap.addr.cast::<uapi::drm_aurora_vm_status_page>();
        // SAFETY: `status_vmap` is a 16 KiB pinned mapping owned by `Vm`.
        unsafe {
            core::ptr::write_bytes(ptr.cast::<u8>(), 0, PAGE_SIZE);
            core::ptr::write_volatile(&raw mut (*ptr).deferred_ok, 1);
            core::ptr::write_volatile(
                &raw mut (*ptr).status,
                uapi::drm_aurora_vm_status_code_DRM_AURORA_VM_STATUS_OK,
            );
        }

        let (scratch_page_cpu, scratch_page_dma) = shim::pt_alloc(raw_dev).ok_or(ENOMEM)?;
        shim::clean_range(scratch_page_cpu, PAGE_SIZE);
        let pt = match PgTable::new_user(raw_dev) {
            Ok(mut pt) => {
                pt.native_gpu = spec.has_flag(crate::chip::CHIP_F_NATIVE_GPU_PERMS);
                pt
            }
            Err(e) => {
                shim::dma_free(raw_dev, PAGE_SIZE, scratch_page_cpu, scratch_page_dma);
                return Err(e);
            }
        };

        let uid = NEXT_VM_UID.fetch_add(1, Ordering::Relaxed);
        let vm = match Arc::pin_init(
            pin_init!(Self {
                id,
                uid,
                asid: AtomicU32::new(0),
                asid_generation: AtomicU8::new(0),
                binding_generation: AtomicU8::new(0),
                kernel_start: kstart,
                kernel_end: kend,
                raw_dev,
                spec,
                uat,
                quota,
                scratch_page_cpu,
                scratch_page_dma,
                status_bo,
                status_mmap_offset,
                status_vmap,
                _reservation: reservation,
                _vm_claim: vm_claim,
                owner_file,
                active_queues: AtomicU32::new(0),
                quarantined: AtomicBool::new(false),
                asid_fence: AtomicU64::new(0),
                user_released: AtomicBool::new(false),
                sksm_wn <- new_spinlock!(WnTable::new()),
                ts_vmaps <- new_mutex!(KVec::new()),
                classic_render_mapped_pair: AtomicU32::new(u32::MAX),
                target_window <- new_mutex!(VaArena::new(
                    target_arena_start(true, spec.is_g17p_silicon()),
                    target_arena_end(true, spec.is_g17p_silicon()),
                )),
                classic_compute_state <- new_mutex!(None),
                classic_compute_mapped: AtomicBool::new(false),
                classic_scs <- new_mutex!(None),
                classic_scs_seeds: AtomicU32::new(0),
                classic_scs_render <- new_mutex!(None),
                classic_scs_render_seeds: AtomicU32::new(0),
                classic_scs_render_param: AtomicU32::new(u32::MAX),
                classic_render_pipe <- new_mutex!(None),
                classic_render_preparing: AtomicBool::new(false),
                classic_render_prep <- new_mutex!(()),
                classic_render_claim <- new_mutex!(RenderPairClaim {
                    leased: false,
                    kept: None,
                }),
                inner <- new_mutex!(VmInner {
                    pt: ManuallyDrop::new(pt),
                    mappings: Mappings::new(),
                    binding: AsidBinding::new(),
                    binding_claim: None,
                }),
            }),
            GFP_KERNEL,
        ) {
            Ok(vm) => vm,
            Err(e) => {
                shim::dma_free(raw_dev, PAGE_SIZE, scratch_page_cpu, scratch_page_dma);
                return Err(e);
            }
        };
        vm.uat.note_vm_created();
        crate::shim::vma_allow(vm.status_bo.as_raw(), owner_file)?;
        Ok(vm)
    }

    pub(crate) fn alloc_window_va(&self, bytes: u64, align: u64) -> Result<u64> {
        self.target_window.lock().alloc(bytes, align)
    }

    pub(crate) fn free_window_va(&self, gva: u64) {
        self.target_window.lock().free(gva);
    }

    pub(crate) fn window_bytes(&self) -> u64 {
        self.target_window.lock().bytes()
    }

    pub(crate) fn window_free(&self) -> u64 {
        self.target_window.lock().largest_free()
    }

    #[inline]
    pub(crate) fn asid(&self) -> u32 {
        self.asid.load(Ordering::Acquire)
    }

    #[inline]
    pub(crate) fn asid_generation(&self) -> u8 {
        self.asid_generation.load(Ordering::Acquire)
    }

    #[inline]
    pub(crate) fn binding_generation(&self) -> u8 {
        self.binding_generation.load(Ordering::Acquire)
    }

    #[inline]
    pub(crate) fn mark_binding_published(&self) {
        self.uat.mark_binding_published(self.asid());
    }

    #[inline]
    fn tlbi_bound(&self, asid: u32) {
        if asid != 0 {
            self.uat.tlbi_asid(asid);
        }
    }

    #[inline]
    fn tlbi_range_or_dsb(&self, asid: u32, va: u64, size: u64) {
        if asid != 0 {
            self.uat.tlbi_range(asid, va, size);
        } else {
            shim::dsb_sy();
        }
    }

    pub(crate) fn attach_queue(&self, witnessed: u64, names: u64) -> Result {
        let mut g = self.inner.lock();
        let VmInner {
            pt,
            binding,
            binding_claim,
            ..
        } = &mut *g;
        let mut generation = None;
        let asid = binding.attach(|| {
            let claim = self.quota.claim(QuotaKind::Vm)?;
            let (asid, asid_generation, binding_generation) =
                self.uat.alloc_asid(pt.l1_dma, witnessed, names, self.uid)?;
            *binding_claim = Some(claim);
            generation = Some((asid_generation, binding_generation));
            Ok(asid)
        })?;
        if let Some((asid_generation, binding_generation)) = generation {
            self.asid_generation.store(asid_generation, Ordering::Release);
            self.binding_generation.store(binding_generation, Ordering::Release);
        }
        self.asid.store(asid, Ordering::Release);
        self.active_queues.fetch_add(1, Ordering::AcqRel);
        Ok(())
    }

    fn detach_binding(&self) {
        let claim = {
            let mut g = self.inner.lock();
            let pinned = self.quarantined.load(Ordering::Acquire);
            let fence = self.asid_fence.load(Ordering::Acquire);
            if g.binding
                .detach(pinned, |asid| self.uat.free_asid(asid, fence))
                .is_none()
            {
                return;
            }
            self.asid.store(0, Ordering::Release);
            g.binding_claim.take()
        };
        drop(claim);
    }

    pub(crate) fn claim_sksm_wn(&self, wn_next: &mut u32) -> Option<(usize, u32)> {
        self.sksm_wn.lock().claim(wn_next)
    }

    pub(crate) fn release_sksm_wn(&self, idx: usize) {
        self.sksm_wn.lock().release(idx);
    }

    pub(crate) fn lease_sksm_wn(&self, idx: usize, lease: WnLease) {
        if idx < SKSM_WN_COUNT {
            self.sksm_wn.lock().lease[idx] = Some(lease);
        }
    }

    pub(crate) fn extend_sksm_wn(&self, idx: usize, stamp: u64, min_comp: u32) {
        if let Some(lease) = self
            .sksm_wn
            .lock()
            .lease
            .get_mut(idx)
            .and_then(Option::as_mut)
        {
            lease.stamp = stamp;
            lease.min_comp = min_comp;
        }
    }

    pub(crate) fn close_sksm_wn(&self, idx: usize) {
        if let Some(lease) = self
            .sksm_wn
            .lock()
            .lease
            .get_mut(idx)
            .and_then(Option::as_mut)
        {
            lease.open = false;
        }
    }

    pub(crate) fn sksm_wn_holder_fence(&self) -> Option<Fence> {
        let t = self.sksm_wn.lock();
        let ahead = |l: &WnLease| {
            // SAFETY: as in `WnLease::completed`.
            l.stamp
                .saturating_sub(unsafe { &*l.slot }.retired_lockless())
        };
        let lease = t
            .lease
            .iter()
            .flatten()
            .filter(|l| !l.open && !l.completed())
            .min_by_key(|l| ahead(l))?;
        // SAFETY: as in `WnLease::completed`.
        unsafe { &*lease.slot }.pending_fence(lease.stamp)
    }

    pub(crate) fn release_sksm_wns_of(&self, slot: &StampSlot) {
        let mut t = self.sksm_wn.lock();
        for idx in 0..SKSM_WN_COUNT {
            if t.lease[idx].is_some_and(|l| core::ptr::eq(l.slot, slot)) {
                t.lease[idx] = None;
                t.claimed &= !(1u64 << idx);
            }
        }
    }

    pub(crate) fn note_queue_detached(vm: &Arc<Vm>, quarantine_vm: bool) {
        if quarantine_vm {
            vm.quarantined.store(true, Ordering::Release);
        }
        let prev = vm.active_queues.fetch_sub(1, Ordering::AcqRel);
        if prev == 1 {
            Self::release_classic_render(vm);
            vm.evict_if_abandoned();
        }
        vm.detach_binding();
    }

    pub(crate) fn note_asid_fence(&self, fence: u64) {
        self.asid_fence.fetch_max(fence, Ordering::AcqRel);
    }

    pub(crate) fn note_quarantine(&self) {
        self.quarantined.store(true, Ordering::Release);
    }

    pub(crate) fn note_user_released(vm: &Arc<Vm>) {
        vm.user_released.store(true, Ordering::Release);
        vm.evict_if_abandoned();
    }

    fn evict_if_abandoned(&self) {
        if should_evict_abandoned_vm(
            self.spec.is_classic(),
            self.user_released.load(Ordering::Acquire),
            self.quarantined.load(Ordering::Acquire),
            self.active_queues.load(Ordering::Acquire),
        ) {
            self.evict_user_mappings_to_scratch();
        }
    }

    fn wait_classic_recovery(fw: &Firmware) {
        if fw.is_classic_recovering() {
            for _ in 0..12_000 {
                if !fw.is_classic_recovering() || !fw.is_healthy() {
                    break;
                }
                kernel::time::delay::fsleep(kernel::time::Delta::from_millis(1));
            }
        }
    }

    fn classic_render_idle(st: &VmClassicRenderState) -> bool {
        // SAFETY: offsets lie within `rgraph` (`CL_R_GRAPH_BYTES` = 0x9000).
        unsafe {
            let ta = st.fw.classic_qstate_idle(
                st.pipe.rgraph.cpu.add(CL_R_TA_QSTATE_OFF),
                st.pipe.rgraph.cpu.add(CL_R_TA_USER_STAMP_OFF),
                st.pipe.last_target,
            );
            let fs = st.fw.classic_qstate_idle(
                st.pipe.rgraph.cpu.add(CL_R_FS_QSTATE_OFF),
                st.pipe.rgraph.cpu.add(CL_R_FS_USER_STAMP_OFF),
                st.pipe.last_target,
            );
            ta && fs
        }
    }

    fn retire_classic_render_slot(st: &mut VmClassicRenderState) {
        st.fw.finish_slot(st.pipe.fs_event_id);
        st.stamp_slot.detach_pages();
        st.pipe.stamp_base = st.stamp_slot.current_stamp();
    }

    fn release_classic_render(vm: &Arc<Vm>) {
        let _prep = vm.classic_render_prep.lock();
        let st = {
            let mut guard = vm.classic_render_pipe.lock();
            if vm.active_queues.load(Ordering::Acquire) != 0 {
                return;
            }
            {
                let mut c = vm.classic_render_claim.lock();
                c.leased = false;
                drop(c.kept.take());
            }
            guard.take()
        };
        let Some(mut st) = st else {
            return;
        };
        let drained = Self::classic_render_idle(&st);
        if drained {
            Self::retire_classic_render_slot(&mut st);
        } else {
            st.pipe.stamp_base = st.stamp_slot.current_stamp();
        }
        let VmClassicRenderState {
            fw, pipe, claim, ..
        } = st;
        if drained {
            if vm.classic_render_mapped_pair.load(Ordering::Acquire) != u32::MAX {
                vm.unmap_classic_render_ranges();
                vm.classic_render_mapped_pair.store(u32::MAX, Ordering::Release);
            }
            fw.return_classic_render_pipe(pipe);
        } else {
            vm.quarantined.store(true, Ordering::Release);
            fw.quarantine_classic_render_pipe(pipe, vm.clone(), claim);
        }
    }

    fn reclaim_before_lease(&self, fw: &Firmware) -> Result {
        fw.reclaim_quarantined_classic();
        while self.classic_render_mapped_pair.load(Ordering::Acquire) != u32::MAX {
            if !fw.is_healthy() {
                return Err(EIO);
            }
            if shim::cond_resched_or_fatal() {
                return Err(EINTR);
            }
            kernel::time::delay::fsleep(Delta::from_micros(crate::fw::CLASSIC_DRAIN_POLL_US));
            if !fw.is_classic_recovering() {
                fw.reclaim_quarantined_classic();
            }
        }
        Ok(())
    }

    pub(crate) fn release_quarantined_classic_render(&self, pair_id: u32) {
        if self.classic_render_mapped_pair.load(Ordering::Acquire) == pair_id {
            self.unmap_classic_render_ranges();
            let _ = self.classic_render_mapped_pair.compare_exchange(
                pair_id,
                u32::MAX,
                Ordering::AcqRel,
                Ordering::Acquire,
            );
        }
    }

    #[inline]
    fn check_user_reachable(&self) -> Result {
        if self.user_released.load(Ordering::Acquire) {
            return Err(ENOENT);
        }
        Ok(())
    }

    pub(crate) fn evict_user_mappings_to_scratch(&self) {
        let rw = uapi::drm_aurora_vm_bind_prot_DRM_AURORA_VM_PROT_READ
            | uapi::drm_aurora_vm_bind_prot_DRM_AURORA_VM_PROT_WRITE;
        let cached = uapi::drm_aurora_vm_bind_prot_DRM_AURORA_VM_PROT_CACHED;
        let (evicted, asid) = {
            let mut g = self.inner.lock();
            let old = g.mappings.take_all();
            let asid = g.binding.asid();
            let mut downgraded = false;
            for (&va, m) in old.iter() {
                if m.prot & cached != 0 {
                    g.pt.reprot_user(va, m.size, m.prot & !cached);
                    downgraded = true;
                }
            }
            if downgraded {
                self.tlbi_bound(asid);
                if asid == 0 {
                    shim::dsb_sy();
                }
            }
            let scratch = self.scratch_page_dma;
            for (&va, m) in old.iter() {
                g.pt.write_user(va, m.size, rw, |_| scratch);
            }
            (old, asid)
        };
        if !evicted.is_empty() {
            self.tlbi_bound(asid);
            drop(evicted);
        }
    }

    #[inline]
    pub(crate) fn va_overlaps_reserved(
        spec: &ChipSpec, kstart: u64, kend: u64, va: u64, end: u64,
    ) -> bool {
        if va < kend && end > kstart {
            return true;
        }
        if !spec.is_m5_family() && va < DEFAULT_KERNEL_HOLE_END && end > DEFAULT_KERNEL_HOLE_START {
            return true;
        }
        if !spec.is_classic()
            && va < target_arena_end(spec.is_m5_family(), spec.is_g17p_silicon())
            && end > SKSM_COMPACT_RESV_START
        {
            return true;
        }
        if spec.is_m5_family()
            && ((va < M5_COMP_RESV_END && end > M5_COMP_RESV_START)
                || (va < M5_REND_RESV_END && end > M5_REND_RESV_START)
                || (va < M5_CANONICAL_RESV_END && end > M5_CANONICAL_RESV_START))
        {
            return true;
        }
        false
    }

    #[inline]
    pub(crate) fn validate_user_prot(prot: u32, require_access: bool) -> Result {
        if (prot & !VALID_VM_PROT) != 0 {
            return Err(EINVAL);
        }
        if require_access
            && (prot
                & (uapi::drm_aurora_vm_bind_prot_DRM_AURORA_VM_PROT_READ
                    | uapi::drm_aurora_vm_bind_prot_DRM_AURORA_VM_PROT_WRITE))
                == 0
        {
            return Err(EINVAL);
        }
        Ok(())
    }

    #[inline]
    fn validate_va(&self, va: u64, size: u64) -> Result {
        let mask = (PAGE_SIZE as u64) - 1;
        if size == 0 || (va & mask) != 0 || (size & mask) != 0 {
            return Err(EINVAL);
        }
        let end = va.checked_add(size).ok_or(EINVAL)?;
        if va < self.spec.vm_start || end > self.spec.vm_end {
            return Err(EINVAL);
        }
        if Self::va_overlaps_reserved(self.spec, self.kernel_start, self.kernel_end, va, end) {
            return Err(EINVAL);
        }
        Ok(())
    }

    #[inline]
    fn free_reclaimed_l3(&self, freed: &mut KVec<(*mut u8, u64)>) {
        for &(cpu, dma) in freed.iter() {
            shim::dma_free(self.raw_dev, PAGE_SIZE, cpu, dma);
        }
        freed.clear();
    }

    #[inline]
    fn validate_bo_prot(bo: &AuroraBo, prot: u32) -> Result {
        if (bo.flags & uapi::drm_aurora_gem_flags_DRM_AURORA_GEM_USERPTR_RO) != 0
            && (prot & uapi::drm_aurora_vm_bind_prot_DRM_AURORA_VM_PROT_WRITE) != 0
        {
            return Err(EACCES);
        }
        Ok(())
    }

    #[inline]
    fn effective_bo_prot(bo: &AuroraBo, prot: u32) -> u32 {
        if (bo.flags & uapi::drm_aurora_gem_flags_DRM_AURORA_GEM_VM_PRIVATE) == 0
            || bo.userptr.is_some()
        {
            prot & !uapi::drm_aurora_vm_bind_prot_DRM_AURORA_VM_PROT_CACHED
        } else {
            prot
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn bind_bo(
        &self, bound_dev: &Device<Bound>, bo: &ARef<AuroraBo>, va: u64, bo_offset: u64, size: u64,
        prot: u32, single_page: bool,
    ) -> Result {
        let op = uapi::drm_aurora_vm_bind_op {
            op: if single_page {
                uapi::drm_aurora_vm_bind_op_type_DRM_AURORA_VM_BIND_OP_MAP_SINGLE_PAGE
            } else {
                uapi::drm_aurora_vm_bind_op_type_DRM_AURORA_VM_BIND_OP_MAP
            },
            prot,
            bo_offset,
            va,
            size,
            ..Default::default()
        };
        self.bind_batch(bound_dev, &[(op, Some(bo.clone()))])
    }

    pub(crate) fn bind_batch(
        &self,
        bound_dev: &Device<Bound>,
        ops: &[(uapi::drm_aurora_vm_bind_op, Option<ARef<AuroraBo>>)],
    ) -> Result {
        if ops.is_empty() {
            return Ok(());
        }
        let trace = shim::trace_vm_bind_enabled();
        const STACK_OPS: usize = 8;
        let mut stack: [Option<gem::BoPages<'_>>; STACK_OPS] = core::array::from_fn(|_| None);
        let mut heap: KVVec<Option<gem::BoPages<'_>>> = KVVec::new();
        let pages = if ops.len() <= STACK_OPS {
            stack.get_mut(..ops.len()).ok_or(EINVAL)?
        } else {
            heap.reserve(ops.len(), GFP_KERNEL)?;
            for _ in 0..ops.len() {
                heap.push(None, GFP_KERNEL)?;
            }
            &mut heap[..]
        };
        for ((op, bo_opt), slot) in ops.iter().zip(pages.iter_mut()) {
            self.validate_va(op.va, op.size)?;
            *slot = match op.op {
                uapi::drm_aurora_vm_bind_op_type_DRM_AURORA_VM_BIND_OP_MAP
                | uapi::drm_aurora_vm_bind_op_type_DRM_AURORA_VM_BIND_OP_MAP_SINGLE_PAGE => {
                    let single_page = op.op
                        == uapi::drm_aurora_vm_bind_op_type_DRM_AURORA_VM_BIND_OP_MAP_SINGLE_PAGE;
                    Self::validate_user_prot(op.prot, true)?;
                    let bo = bo_opt.as_ref().ok_or(EINVAL)?;
                    Self::validate_bo_prot(bo, op.prot)?;
                    Some(gem::bo_pages(bo, bound_dev, op.bo_offset, op.size, single_page)?)
                }
                uapi::drm_aurora_vm_bind_op_type_DRM_AURORA_VM_BIND_OP_MAP_ZERO
                | uapi::drm_aurora_vm_bind_op_type_DRM_AURORA_VM_BIND_OP_MAP_SCRATCH
                | uapi::drm_aurora_vm_bind_op_type_DRM_AURORA_VM_BIND_OP_UNMAP => {
                    Self::validate_user_prot(op.prot, false)?;
                    None
                }
                _ => return Err(EINVAL),
            };
        }

        let total_pages = ops.iter().fold(0u64, |n, (op, _)| {
            n.saturating_add(op.size / PAGE_SIZE as u64)
        });
        let stage = |phase: u8, value: u64, res: Option<&Result>| {
            if trace {
                let err = res.and_then(|r| r.as_ref().err()).map_or(0, |e| e.to_errno());
                shim::trace_vm_bind(phase, ops.len() as u32, total_pages, value, err);
            }
        };
        stage(2, total_pages.saturating_mul(PAGE_SIZE as u64), None);

        let mut dropped: KVVec<ARef<AuroraBo>> = KVVec::new();
        let (res, mut freed_l3) = {
            let mut g = self.inner.lock();
            stage(3, 0, None);
            g.pt.trace_clean = trace;
            let res = self.apply_batch(&mut g, ops, pages, &mut dropped, &stage);
            g.pt.trace_clean = false;
            g.mappings.trim();
            for (op, _) in ops {
                g.pt.reclaim_empty(op.va, op.size);
            }
            stage(6, 0, None);
            let asid = g.binding.asid();
            if asid != 0 {
                if ops.len() > 16 || total_pages > 2048 {
                    self.uat.tlbi_asid(asid);
                } else {
                    for (op, _) in ops {
                        self.uat.tlbi_range(asid, op.va, op.size);
                    }
                }
            }
            stage(7, u64::from(asid), None);
            let freed = g.pt.take_freed_pt();
            (res, g.pt.keep_spare(freed))
        };
        self.free_reclaimed_l3(&mut freed_l3);
        self.evict_ts_vmaps(&dropped);
        drop(dropped);
        stage(8, 0, Some(&res));
        res
    }

    fn apply_batch(
        &self, g: &mut VmInner, ops: &[(uapi::drm_aurora_vm_bind_op, Option<ARef<AuroraBo>>)],
        pages: &[Option<gem::BoPages<'_>>], dropped: &mut KVVec<ARef<AuroraBo>>,
        stage: &dyn Fn(u8, u64, Option<&Result>),
    ) -> Result {
        self.check_user_reachable()?;
        let mut maps = 0usize;
        let mut removable = 0usize;
        let mut any_cached = false;
        for (op, _) in ops {
            maps += usize::from(matches!(
                op.op,
                uapi::drm_aurora_vm_bind_op_type_DRM_AURORA_VM_BIND_OP_MAP
                    | uapi::drm_aurora_vm_bind_op_type_DRM_AURORA_VM_BIND_OP_MAP_SINGLE_PAGE
            ));
            let (ov, ov_cached) = g.mappings.count_overlapping_cached(op.va, op.size);
            removable = removable.saturating_add(ov);
            any_cached |= ov_cached;
        }
        let inserts = ops.len().saturating_add(maps);
        let later = if ops.len() > 1 { inserts } else { 0 };
        dropped.reserve(removable.saturating_add(later), GFP_KERNEL)?;
        g.mappings.reserve(inserts, GFP_KERNEL_ACCOUNT)?;

        let zero_pte = encode_user_pte(
            self.uat.zero_page_dma,
            uapi::drm_aurora_vm_bind_prot_DRM_AURORA_VM_PROT_READ,
        );
        let scratch_pte = encode_user_pte(
            self.scratch_page_dma,
            uapi::drm_aurora_vm_bind_prot_DRM_AURORA_VM_PROT_READ
                | uapi::drm_aurora_vm_bind_prot_DRM_AURORA_VM_PROT_WRITE,
        );
        let batch = ops.len() > 1;
        ops.iter().try_for_each(|(op, _)| {
            if shim::cond_resched_or_fatal() {
                return Err(EINTR);
            }
            match op.op {
                uapi::drm_aurora_vm_bind_op_type_DRM_AURORA_VM_BIND_OP_UNMAP => {
                    g.pt.prepare_clear(op.va, op.size, batch)
                }
                uapi::drm_aurora_vm_bind_op_type_DRM_AURORA_VM_BIND_OP_MAP_ZERO => {
                    g.pt.prepare_const(op.va, op.size, CONST_ZERO, zero_pte)
                }
                uapi::drm_aurora_vm_bind_op_type_DRM_AURORA_VM_BIND_OP_MAP_SCRATCH => {
                    g.pt.prepare_const(op.va, op.size, CONST_SCRATCH, scratch_pte)
                }
                _ => g.pt.prepare(op.va, op.size),
            }
        })?;
        stage(4, 0, None);
        g.pt.clean_ticks = 0;

        let cached_bit = uapi::drm_aurora_vm_bind_prot_DRM_AURORA_VM_PROT_CACHED;
        let asid = g.binding.asid();
        if any_cached {
            let mut dg_lo = u64::MAX;
            let mut dg_hi = 0u64;
            for (op, _) in ops {
                if let Some((lo, hi)) =
                    downgrade_cached_range(&mut g.pt, &mut g.mappings, op.va, op.size)
                {
                    dg_lo = dg_lo.min(lo);
                    dg_hi = dg_hi.max(hi);
                }
            }
            if dg_lo < dg_hi {
                self.tlbi_range_or_dsb(asid, dg_lo, dg_hi - dg_lo);
            }
        }

        let mut batch_cached: Option<(u64, u64)> = None;
        let mut breaks = BindBreaks::default();
        for ((op, bo_opt), pages) in ops.iter().zip(pages) {
            if let Some((bc_lo, bc_hi)) = batch_cached {
                let op_end = op.va + op.size;
                if op.va < bc_hi && op_end > bc_lo {
                    if let Some((lo, hi)) =
                        downgrade_cached_range(&mut g.pt, &mut g.mappings, op.va, op.size)
                    {
                        self.tlbi_range_or_dsb(asid, lo, hi - lo);
                    }
                }
            }
            let unmap = op.op == uapi::drm_aurora_vm_bind_op_type_DRM_AURORA_VM_BIND_OP_UNMAP;
            if let Some((va, size)) = breaks.clear(&mut g.pt, op.va, op.size, unmap) {
                self.tlbi_range_or_dsb(asid, va, size);
            }
            let mapped_bo = match op.op {
                uapi::drm_aurora_vm_bind_op_type_DRM_AURORA_VM_BIND_OP_MAP => {
                    let prot = bo_opt
                        .as_ref()
                        .map_or(op.prot, |b| Self::effective_bo_prot(b, op.prot));
                    if let Some(pages) = pages {
                        let mut stream = pages.stream();
                        g.pt.write_user(op.va, op.size, prot, |i| stream.page(i));
                    }
                    Some((prot, false))
                }
                uapi::drm_aurora_vm_bind_op_type_DRM_AURORA_VM_BIND_OP_MAP_SINGLE_PAGE => {
                    let prot = bo_opt
                        .as_ref()
                        .map_or(op.prot, |b| Self::effective_bo_prot(b, op.prot));
                    if let Some(pages) = pages {
                        let page = pages.stream().page(0);
                        g.pt.write_user(op.va, op.size, prot, |_| page);
                    }
                    Some((prot, true))
                }
                uapi::drm_aurora_vm_bind_op_type_DRM_AURORA_VM_BIND_OP_MAP_ZERO => {
                    g.pt.write_const(op.va, op.size, CONST_ZERO);
                    None
                }
                uapi::drm_aurora_vm_bind_op_type_DRM_AURORA_VM_BIND_OP_MAP_SCRATCH => {
                    g.pt.write_const(op.va, op.size, CONST_SCRATCH);
                    None
                }
                _ => None,
            };
            g.mappings.clear(op.va, op.size, dropped);
            if let Some((prot, single_page)) = mapped_bo {
                if prot & cached_bit != 0 {
                    let op_end = op.va + op.size;
                    batch_cached = Some(match batch_cached {
                        Some((lo, hi)) => (lo.min(op.va), hi.max(op_end)),
                        None => (op.va, op_end),
                    });
                }
                g.mappings.insert(
                    op.va,
                    VmMapping {
                        size: op.size,
                        bo_offset: op.bo_offset,
                        prot,
                        single_page,
                        _bo: bo_opt.clone(),
                    },
                );
            }
        }
        stage(5, g.pt.clean_ticks, None);
        Ok(())
    }

    fn zero_internal(mem: &PinnedPages, len: usize) -> Result {
        mem.zero(0, len)
    }

    pub(crate) fn seed_uma_tables(
        state: &PinnedPages,
        list: &PinnedPages,
        pool_gva: u64,
    ) -> Result {
        const CHUNK: usize = 0x1000;
        let mut chunk: KVec<u8> = KVec::with_capacity(CHUNK, GFP_KERNEL)?;
        chunk.resize(CHUNK, 0, GFP_KERNEL)?;
        for (mem, bytes, is_list) in [
            (state, COMPUTE_STATE_BYTES, false),
            (list, COMPUTE_LIST_BYTES, true),
        ] {
            let mut at = 0usize;
            while at < bytes {
                let n = (bytes - at).min(CHUNK);
                for i in 0..n / 8 {
                    put_u64(
                        &mut chunk,
                        i * 8,
                        classic_uma_seed_qword(is_list, at / 8 + i, pool_gva),
                    );
                }
                mem.write(at, &chunk[..n])?;
                at += n;
            }
        }
        Ok(())
    }

    pub(crate) fn encode_classic_uma_manager(
        d: &mut [u8], desc_va: u64, uma_slot: u32, counter_va: u64,
    ) {
        d.fill(0);
        put_u64(d, 0x00, desc_va);
        put_u32(d, 0x08, uma_slot);
        put_u32(d, 0x10, 2);
        put_u64(d, 0x14, R_STATE_GVA);
        put_u32(d, 0x1c, (COMPUTE_STATE_BYTES / 8) as u32);
        put_u32(d, 0x24, UMA_SEEDS as u32);
        put_u32(d, 0x2c, UMA_SEEDS as u32);
        put_u64(d, 0x30, R_LIST_GVA);
        put_u32(d, 0x40, 4);
        put_u32(d, 0x48, 128);
        put_u64(d, 0x4c, counter_va);
        put_u32(d, 0x84, 1);
        put_u32(d, 0x94, 2);
    }

    pub(crate) fn encode_classic_pb_block_list(bb: &mut [u8]) {
        let pb_compact = PB_HEAP_GVA - 0x10_0000_0000;
        bb.fill(0);
        for b in 0..PB_HEAP_BLOCKS {
            let rec = (pb_compact + u64::from(b) * 0x20000) / 0x8000;
            put_u64(bb, (b as usize) * 8, rec);
        }
    }

    fn init_classic_render_allocators(rp: &ClassicRenderPool) -> Result {
        Self::seed_uma_tables(&rp.uma_state, &rp.uma_list, R_POOL_GVA)?;
        Self::seed_pb_page_list(&rp.pb_pages_fw);
        // SAFETY: `pb_blocks_fw` is a 0x8000-byte and every other object a 16 KiB coherent DMA
        unsafe {
            Self::encode_classic_uma_manager(
                core::slice::from_raw_parts_mut(rp.uma_desc_fw.cpu, PAGE_SIZE),
                rp.uma_desc_fw.gpu_va,
                33 + rp.parameter_id,
                rp.uma_submitted_fw.gpu_va,
            );
            core::ptr::write_bytes(rp.uma_submitted_fw.cpu, 0, PAGE_SIZE);
            core::ptr::write_bytes(rp.uma_aux_fw.cpu, 0, PAGE_SIZE);
            Self::encode_classic_pb_block_list(core::slice::from_raw_parts_mut(
                rp.pb_blocks_fw.cpu,
                0x8000,
            ));
            let rr = core::slice::from_raw_parts_mut(rp.pb_ring_fw.cpu, PAGE_SIZE);
            rr.fill(0);
            put_u32(rr, 0, PB_HEAP_BLOCKS);
            put_u32(rr, 4, PB_HEAP_BLOCKS);
            let cc = core::slice::from_raw_parts_mut(rp.pb_counter_fw.cpu, PAGE_SIZE);
            cc.fill(0);
            put_u64(cc, 0, 1);
            let mm = core::slice::from_raw_parts_mut(rp.pb_mgr_fw.cpu, PAGE_SIZE);
            mm.fill(0);
            crate::cmd::encode_classic_pb_manager(
                mm,
                rp.is_g15_abi,
                rp.parameter_id,
                rp.pb_pages_fw.gpu_va,
                R_PB_PAGES_GVA,
                rp.pb_blocks_fw.gpu_va,
                rp.pb_ring_fw.gpu_va,
                rp.pb_counter_fw.gpu_va,
                PB_HEAP_BLOCKS,
            );
        }
        for obj in [
            &rp.uma_desc_fw,
            &rp.uma_submitted_fw,
            &rp.uma_aux_fw,
            &rp.pb_blocks_fw,
            &rp.pb_ring_fw,
            &rp.pb_counter_fw,
            &rp.pb_mgr_fw,
        ] {
            obj.clean_all();
        }
        rp.uma_submitted.store(0, Ordering::Release);
        rp.last_vm_id.store(0, Ordering::Release);
        shim::dsb_sy();
        Ok(())
    }

    pub(crate) fn wait_classic_reinit_idle(since: Option<Instant<Monotonic>>) {
        if let Some(since) = since {
            let left = CLASSIC_REINIT_IDLE - since.elapsed();
            if left > Delta::ZERO {
                kernel::time::delay::fsleep(left);
            }
        }
    }

    fn seed_pb_page_list(pb_pages_fw: &FwObj) {
        let pb_compact = PB_HEAP_GVA - 0x10_0000_0000;
        // SAFETY: `pb_pages_fw.cpu` is a 0x8000-byte coherent DMA object.
        let pp = unsafe { core::slice::from_raw_parts_mut(pb_pages_fw.cpu, 0x8000) };
        pp.fill(0);
        for i in 0..(PB_HEAP_BLOCKS * 4) {
            let rec = ((pb_compact + u64::from(i) * 0x8000) / 0x8000) as u32;
            put_u32(pp, (i as usize) * 4, rec);
        }
        pb_pages_fw.clean_all();
    }

    fn map_internal_ranges(&self, ranges: &[(u64, u64)], pages: &[&[u64]]) -> Result {
        let map_res: Result<u32> = (|| {
            let mut g = self.inner.lock();
            for (&range, p) in ranges.iter().zip(pages.iter()) {
                Self::map_within(&mut g.pt, range, range.0, p)?;
            }
            Ok(g.binding.asid())
        })();
        match map_res {
            Ok(asid) => {
                self.tlbi_bound(asid);
                Ok(())
            }
            Err(e) => {
                self.unmap_internal_ranges(ranges);
                Err(e)
            }
        }
    }

    pub(crate) fn ensure_classic_compute_mapped(
        &self,
        ddev: &AuroraDrmDevice<kernel::drm::Registered>,
        fw: &Arc<Firmware>,
    ) -> Result {
        let _prep = self.classic_render_prep.lock();
        if self.classic_compute_ready() {
            return Ok(());
        }
        let seeds = self.spec.classic_compute_seeds();
        let preempt_bytes = self.spec.classic_compute_preempt_bytes();
        let ctx_bytes = self.spec.classic_compute_ctx_bytes();
        let ranges = classic_compute_client_ranges(seeds, preempt_bytes, ctx_bytes);
        let pool_bytes = usize::try_from(ranges[0].1)?;
        let state_bytes = usize::try_from(ranges[1].1)?;
        let bound_dev: &Device<Bound> = ddev.as_ref().as_ref();
        let charge = ddev.registration_data_with(|reg| {
            gem::MemReservation::kernel(
                &reg.ledger,
                classic_compute_vm_bytes(seeds, preempt_bytes, ctx_bytes) as u64,
            )
        });
        let dev = bound_dev.as_raw();
        let pool = PinnedPages::new(dev, pool_bytes)?;
        let pool_state = PinnedPages::new(dev, state_bytes)?;
        let page_list = PinnedPages::new(dev, COMPUTE_LIST_BYTES)?;
        let preempt = PinnedPages::new(dev, preempt_bytes)?;
        let context_store = PinnedPages::new(dev, ctx_bytes)?;

        /* Seed this VM's private pool_state (`seeds` x 4 KiB freelist entries) & page_list. */
        Self::seed_uma_pool(&pool_state, &page_list, ranges[0].0, seeds)?;

        let aux_fw = fw.alloc_fw_obj_wc_nosync(COMPUTE_AUX_BYTES, true)?;
        let desc = fw.alloc_fw_obj_wb_fw_cached_nosync(PAGE_SIZE)?;
        let counter = fw.alloc_fw_obj_wc_nosync(PAGE_SIZE, false)?;
        let its_fw = fw.alloc_fw_obj_wc_nosync(PAGE_SIZE, false)?;
        fw.sync_and_tlbi_fw();
        // SAFETY: these fresh DMA pages are private until the first submission.
        unsafe {
            encode_classic_compute_uma_manager(
                core::slice::from_raw_parts_mut(desc.cpu, 0xa0),
                desc.gpu_va,
                1,
                ranges[1].0,
                ranges[2].0,
                counter.gpu_va,
                seeds,
                crate::rt::classic::freelist_records(seeds),
            );
        }
        desc.clean_range(0, 0x200);
        its_fw.clean_all();
        aux_fw.clean_all();
        shim::dsb_sy();

        let state = KBox::new(
            VmClassicComputeState {
                manager: Arc::new(ClassicScsFw { desc, counter }, GFP_KERNEL)?,
                its_fw,
                submitted: 0,
                _charge: charge,
                pool,
                pool_state,
                page_list,
                preempt,
                context_store,
                aux_fw,
            },
            GFP_KERNEL,
        )?;

        self.map_internal_ranges(
            &ranges,
            &[
                state.pool.pages(), state.pool_state.pages(), state.page_list.pages(),
                state.preempt.pages(), state.context_store.pages(), state.aux_fw.pages.as_slice(),
            ],
        )?;
        *self.classic_compute_state.lock() = Some(state);
        self.classic_compute_mapped.store(true, Ordering::Release);
        Ok(())
    }

    pub(crate) fn classic_compute_ready(&self) -> bool {
        self.classic_compute_mapped.load(Ordering::Acquire)
    }

    pub(crate) fn commit_classic_compute_pool(
        &self,
    ) -> Result<(ClassicComputePoolRefs, Arc<ClassicScsFw>)> {
        let mut guard = self.classic_compute_state.lock();
        let p = (*guard).as_mut().ok_or(ENODEV)?;
        p.submitted = p.submitted.wrapping_add(1);
        let counter = &p.manager.counter;
        // SAFETY: `counter.cpu` is a dedicated uncached WC page, serialized by this lock.
        unsafe {
            core::ptr::write_volatile(counter.cpu.cast::<u64>(), p.submitted.to_le());
        }
        let ranges = classic_compute_client_ranges(
            self.spec.classic_compute_seeds(),
            self.spec.classic_compute_preempt_bytes(),
            self.spec.classic_compute_ctx_bytes(),
        );
        Ok((
            ClassicComputePoolRefs {
                pool_state_gva: ranges[1].0,
                page_list_gva: ranges[2].0,
                preempt_gva: ranges[3].0,
                aux_gva: ranges[5].0,
                context_store_gva: ranges[4].0,
                aux_fw: p.aux_fw.gpu_va,
                descriptor_fw: p.manager.desc.gpu_va,
                counter_fw: counter.gpu_va,
                its_fw: p.its_fw.gpu_va,
                uma_slot: 1,
            },
            p.manager.clone(),
        ))
    }

    pub(crate) fn classic_scs_seeds(&self) -> u32 {
        self.classic_scs_seeds.load(Ordering::Acquire)
    }

    pub(crate) fn ensure_classic_scs(
        &self, ddev: &AuroraDrmDevice<kernel::drm::Registered>, fw: &Arc<Firmware>, seeds: u32,
    ) -> Result {
        use crate::rt::classic;
        let _prep = self.classic_render_prep.lock();
        if self.classic_scs_seeds() != 0 {
            return Ok(());
        }
        if seeds <= classic::BASE_SEEDS
            || seeds % classic::SEEDS_PER_ROW != 0
            || seeds > classic::MAX_SCS_SEEDS
        {
            return Err(E2BIG);
        }
        let preempt_bytes = self.spec.classic_compute_preempt_bytes();
        let ctx_bytes = self.spec.classic_compute_ctx_bytes();
        let pool_bytes = usize::try_from(u64::from(seeds) * classic::SEED_BYTES)?;
        let freelist_bytes = usize::try_from(classic::freelist_bytes(seeds))?;
        let unit_bytes = pool_bytes
            + freelist_bytes
            + COMPUTE_LIST_BYTES
            + preempt_bytes
            + ctx_bytes;
        /* A kernel object: counted towards the device's limit, never refused (`gem::Ledger`). */
        let charge = ddev.registration_data_with(|reg| {
            gem::MemReservation::kernel(&reg.ledger, (unit_bytes * CLASSIC_SCS_UNITS) as u64)
        });
        let bound_dev: &Device<Bound> = ddev.as_ref().as_ref();
        let dev = bound_dev.as_raw();
        let mut units = KVec::with_capacity(CLASSIC_SCS_UNITS, GFP_KERNEL)?;
        for k in 0..CLASSIC_SCS_UNITS {
            let [(pool_gva, _), (state_gva, _), (list_gva, _), ..] =
                classic_scs_ranges_with_sizes(k, seeds, preempt_bytes, ctx_bytes);
            let pool = PinnedPages::new(dev, pool_bytes)?;
            let freelist = PinnedPages::new(dev, freelist_bytes)?;
            let page_list = PinnedPages::new(dev, COMPUTE_LIST_BYTES)?;
            let preempt = PinnedPages::new(dev, preempt_bytes)?;
            let context_store = PinnedPages::new(dev, ctx_bytes)?;
            Self::seed_uma_pool(&freelist, &page_list, pool_gva, seeds)?;
            let aux_fw = fw.alloc_fw_obj_wc_nosync(COMPUTE_AUX_BYTES, true)?;
            let desc = fw.alloc_fw_obj_wb_fw_cached_nosync(PAGE_SIZE)?;
            let counter = fw.alloc_fw_obj_wc_nosync(PAGE_SIZE, false)?;
            let its_fw = fw.alloc_fw_obj_wc_nosync(PAGE_SIZE, false)?;
            fw.sync_and_tlbi_fw();
            // SAFETY: `desc.cpu` is a whole page of coherent DMA memory nothing else uses yet.
            unsafe {
                encode_classic_compute_uma_manager(
                    core::slice::from_raw_parts_mut(desc.cpu, 0xa0),
                    desc.gpu_va,
                    1 + k as u32,
                    state_gva,
                    list_gva,
                    counter.gpu_va,
                    seeds,
                    classic::freelist_records(seeds),
                );
            }
            desc.clean_range(0, 0x200);
            aux_fw.clean_all();
            its_fw.clean_all();
            shim::dsb_sy();
            units.push(
                ClassicScsUnit {
                    fw: Arc::new(ClassicScsFw { desc, counter }, GFP_KERNEL)?,
                    its_fw,
                    aux_fw,
                    pool,
                    freelist,
                    page_list,
                    preempt,
                    context_store,
                    submitted: 0,
                },
                GFP_KERNEL,
            )?;
        }
        let set = KBox::new(
            VmClassicScs {
                _charge: charge,
                seeds,
                units,
                next: 0,
            },
            GFP_KERNEL,
        )?;
        let map_res: Result<u32> = (|| {
            let mut g = self.inner.lock();
            for (k, u) in set.units.iter().enumerate() {
                for (&range, pages) in
                    classic_scs_ranges_with_sizes(k, seeds, preempt_bytes, ctx_bytes)
                        .iter()
                        .zip([
                    u.pool.pages(),
                    u.freelist.pages(),
                    u.page_list.pages(),
                    u.preempt.pages(),
                    u.context_store.pages(),
                    u.aux_fw.pages.as_slice(),
                ]) {
                    Self::map_within(&mut g.pt, range, range.0, pages)?;
                }
            }
            Ok(g.binding.asid())
        })();
        match map_res {
            Ok(asid) => self.tlbi_bound(asid),
            Err(e) => {
                self.unmap_classic_scs(seeds);
                return Err(e);
            }
        }
        *self.classic_scs.lock() = Some(set);
        self.classic_scs_seeds.store(seeds, Ordering::Release);
        Ok(())
    }

    fn unmap_classic_scs(&self, seeds: u32) {
        let preempt_bytes = self.spec.classic_compute_preempt_bytes();
        let ctx_bytes = self.spec.classic_compute_ctx_bytes();
        let mut ranges = [(0u64, 0u64); 6 * CLASSIC_SCS_UNITS];
        for (k, chunk) in ranges.chunks_mut(6).enumerate() {
            chunk.copy_from_slice(&classic_scs_ranges_with_sizes(
                k,
                seeds,
                preempt_bytes,
                ctx_bytes,
            ));
        }
        self.unmap_internal_ranges(&ranges);
    }

    pub(crate) fn commit_classic_scs(
        &self,
    ) -> Result<(ClassicComputePoolRefs, u32, usize, Arc<ClassicScsFw>)> {
        let mut guard = self.classic_scs.lock();
        let set = (*guard).as_mut().ok_or(ENODEV)?;
        let seeds = set.seeds;
        let k = set.next % CLASSIC_SCS_UNITS;
        set.next = (k + 1) % CLASSIC_SCS_UNITS;
        let u = set.units.get_mut(k).ok_or(ENODEV)?;
        u.submitted = u.submitted.wrapping_add(1);
        // SAFETY: `u.fw.counter.cpu` is a dedicated uncached WC page under this lock.
        unsafe {
            core::ptr::write_volatile(u.fw.counter.cpu.cast::<u64>(), u.submitted.to_le());
        }
        let [_, (state_gva, _), (list_gva, _), (preempt_gva, _), (ctx_gva, _), (aux_gva, _)] =
            classic_scs_ranges(k, seeds);
        Ok((
            ClassicComputePoolRefs {
                pool_state_gva: state_gva,
                page_list_gva: list_gva,
                preempt_gva,
                aux_gva,
                context_store_gva: ctx_gva,
                aux_fw: u.aux_fw.gpu_va,
                descriptor_fw: u.fw.desc.gpu_va,
                counter_fw: u.fw.counter.gpu_va,
                its_fw: u.its_fw.gpu_va,
                uma_slot: 1 + k as u32,
            },
            seeds,
            k,
            u.fw.clone(),
        ))
    }

    pub(crate) fn seed_uma_pool(
        state: &PinnedPages, list: &PinnedPages, pool_gva: u64, seeds: u32,
    ) -> Result {
        const CHUNK: usize = 512;
        let rows = (seeds / crate::rt::classic::SEEDS_PER_ROW) as usize;
        let mut chunk = [0u8; CHUNK];
        for (mem, bytes, is_list) in [
            (state, seeds as usize * 8, false),
            (list, rows * crate::rt::classic::ROW_STRIDE as usize, true),
        ] {
            if bytes > mem.size() {
                return Err(EINVAL);
            }
            let mut at = 0usize;
            while at < bytes {
                let n = (bytes - at).min(CHUNK);
                for i in 0..n / 8 {
                    put_u64(
                        &mut chunk,
                        i * 8,
                        classic_uma_qword(is_list, at / 8 + i, pool_gva, seeds),
                    );
                }
                mem.write(at, &chunk[..n])?;
                at += n;
            }
        }
        Ok(())
    }

    pub(crate) fn classic_scs_render_seeds(&self) -> u32 {
        self.classic_scs_render_seeds.load(Ordering::Acquire)
    }

    pub(crate) fn classic_scs_render_ready(&self, needed: u32, param: u32) -> Result<bool> {
        let seeds = self.classic_scs_render_seeds.load(Ordering::Acquire);
        if seeds != 0 && seeds < needed {
            return Err(E2BIG);
        }
        Ok(seeds != 0 && self.classic_scs_render_param.load(Ordering::Acquire) == param)
    }

    pub(crate) fn ensure_classic_scs_render(
        &self, ddev: &AuroraDrmDevice<kernel::drm::Registered>, fw: &Arc<Firmware>, seeds: u32,
    ) -> Result {
        use crate::rt::classic;
        let _prep = self.classic_render_prep.lock();
        if self.classic_scs_render_seeds() != 0 {
            return Ok(());
        }
        let clusters = ddev.registration_data_with(|reg| reg.topo.num_clusters_total);
        let max_seeds = classic::render_max_seeds(clusters);
        if seeds <= classic::BASE_SEEDS
            || seeds % classic::SEEDS_PER_ROW != 0
            || seeds > max_seeds
        {
            return Err(E2BIG);
        }
        let [(pool_gva, pool_bytes), (_, freelist_bytes), ..] = classic_scs_render_ranges(seeds);
        let pool_bytes = usize::try_from(pool_bytes)?;
        let freelist_bytes = usize::try_from(freelist_bytes)?;
        let charge = ddev.registration_data_with(|reg| {
            gem::MemReservation::kernel(
                &reg.ledger,
                (pool_bytes + freelist_bytes + COMPUTE_LIST_BYTES) as u64,
            )
        });
        let bound_dev: &Device<Bound> = ddev.as_ref().as_ref();
        let dev = bound_dev.as_raw();
        let pool = PinnedPages::new(dev, pool_bytes)?;
        let freelist = PinnedPages::new(dev, freelist_bytes)?;
        let page_list = PinnedPages::new(dev, COMPUTE_LIST_BYTES)?;
        Self::seed_uma_pool(&freelist, &page_list, pool_gva, seeds)?;
        let aux_fw = fw.alloc_fw_obj_wc_nosync(PAGE_SIZE, true)?;
        let desc = fw.alloc_fw_obj_wc_nosync(PAGE_SIZE, false)?;
        let counter = fw.alloc_fw_obj_wc_nosync(PAGE_SIZE, false)?;
        fw.sync_and_tlbi_fw();
        aux_fw.clean_all();
        let set = KBox::new(
            ClassicScsRender {
                _charge: charge,
                seeds,
                fw: Arc::new(ClassicScsFw { desc, counter }, GFP_KERNEL)?,
                aux_fw,
                pool,
                freelist,
                page_list,
                submitted: 0,
                param: None,
            },
            GFP_KERNEL,
        )?;
        self.map_internal_ranges(
            &classic_scs_render_ranges(seeds),
            &[
                set.pool.pages(), set.freelist.pages(),
                set.page_list.pages(), set.aux_fw.pages.as_slice(),
            ],
        )?;
        *self.classic_scs_render.lock() = Some(set);
        self.classic_scs_render_seeds.store(seeds, Ordering::Release);
        Ok(())
    }

    pub(crate) fn prepare_classic_scs_render(&self, param: u32) -> Result {
        use crate::rt::classic;
        let mut guard = self.classic_scs_render.lock();
        let set = (*guard).as_mut().ok_or(ENODEV)?;
        if set.param == Some(param) {
            return Ok(());
        }
        let [(pool_gva, _), (state_gva, _), (list_gva, _), _] =
            classic_scs_render_ranges(set.seeds);
        if set.param.is_some() {
            Self::seed_uma_pool(&set.freelist, &set.page_list, pool_gva, set.seeds)?;
            let last = (classic::freelist_records(set.seeds) as usize - 1) * 8;
            set.freelist.zero(last & !(PAGE_SIZE - 1), PAGE_SIZE)?;
        }
        // SAFETY: `desc`, `counter`, and `aux_fw` are whole DMA pages no command uses:
        unsafe {
            let d = core::slice::from_raw_parts_mut(set.fw.desc.cpu, PAGE_SIZE);
            d.fill(0);
            encode_classic_compute_uma_manager(
                d,
                set.fw.desc.gpu_va,
                33 + param,
                state_gva,
                list_gva,
                set.fw.counter.gpu_va,
                set.seeds,
                classic::freelist_records(set.seeds),
            );
            put_u32(d, 0x5c, 0);
            core::ptr::write_volatile(set.fw.counter.cpu.cast::<u64>(), 0u64.to_le());
            core::ptr::write_bytes(set.aux_fw.cpu, 0, PAGE_SIZE);
        }
        set.fw.desc.clean_all();
        set.aux_fw.clean_all();
        shim::dsb_sy();
        set.submitted = 0;
        set.param = Some(param);
        self.classic_scs_render_param.store(param, Ordering::Release);
        Ok(())
    }

    pub(crate) fn lock_classic_scs_render(&self) -> MutexGuard<'_, Option<KBox<ClassicScsRender>>> {
        self.classic_scs_render.lock()
    }

    pub(crate) fn classic_scs_render_submitted(&self) -> u64 {
        self.classic_scs_render
            .lock()
            .as_ref()
            .map_or(0, |set| set.submitted)
    }

    pub(crate) fn classic_scs_render_page(set: &ClassicScsRender) -> Arc<ClassicScsFw> {
        set.fw.clone()
    }

    pub(crate) fn claim_classic_render_at_kick(&self) -> Result {
        let mut c = self.classic_render_claim.lock();
        if crate::queue::classic_render_claim_at_kick(c.leased, c.kept.is_some()) {
            c.kept = Some(self.quota.claim(QuotaKind::ClassicRenderPair)?);
        }
        Ok(())
    }

    pub(crate) fn ensure_classic_render_ready(
        &self, ddev: &AuroraDrmDevice<kernel::drm::Registered>, fw: &Arc<Firmware>,
        usage: &Arc<EngineTime>, inline: bool,
    ) -> Result<bool> {
        if inline {
            return Ok(self.lease_classic_render_inline());
        }
        let _prep = self.classic_render_prep.lock();
        if self.classic_render_pipe.lock().is_none() {
            self.reclaim_before_lease(fw)?;
        }
        prepare_unlocked(
            &self.classic_render_pipe,
            &self.classic_render_preparing,
            |st| !st.is_some_and(|st| self.classic_ready_here(st)),
            |taken| self.prepare_classic_pair(ddev, fw, usage, taken),
            |_| Ok(()),
        )?;
        Ok(true)
    }

    fn classic_ready_here(&self, st: &VmClassicRenderState) -> bool {
        let pool = st.pipe.pool.as_deref();
        classic_ready_inline(
            pool.is_some(),
            self.classic_render_mapped_pair.load(Ordering::Acquire) == st.pipe.pair_id,
            pool.is_some_and(ClassicRenderPool::recovery_scrub_pending),
        )
    }

    fn lease_classic_render_inline(&self) -> bool {
        kick_lease(
            &self.classic_render_pipe,
            &self.classic_render_preparing,
            |guard| guard.as_ref().is_some_and(|st| self.classic_ready_here(st)),
        )
        .unwrap_or(false)
    }

    fn lease_classic_pair(
        &self,
        fw: &Arc<Firmware>,
        usage: &Arc<EngineTime>,
    ) -> Result<VmClassicRenderState> {
        let kept = self.classic_render_claim.lock().kept.take();
        let claim = match kept {
            Some(claim) => claim,
            None => self.quota.claim(QuotaKind::ClassicRenderPair)?,
        };
        let pipe = fw.checkout_classic_render_pipe(self.uid)?;
        let pair_id = pipe.pair_id;
        let slot = match Arc::pin_init(
            StampSlot::new_with_base(pair_id, pipe.stamp_base, self.status_page_ptr()),
            GFP_KERNEL,
        ) {
            Ok(s) => s,
            Err(e) => {
                fw.return_classic_render_pipe(pipe);
                return Err(e);
            }
        };
        slot.set_usage(usage.clone());
        let fs_stamp_cpu = (pipe.rgraph.cpu as usize) + CL_R_FS_USER_STAMP_OFF;
        let watch = crate::fw::ProgressWatch {
            timeout_ms: crate::module_parameters::hang_timeout_ms.value(),
            tiling_stamp_cpu: (pipe.rgraph.cpu as usize) + CL_R_TA_USER_STAMP_OFF,
            unit: pipe.pair_id,
            sksm: None,
        };
        fw.register_slot(
            pipe.fs_event_id,
            slot.clone(),
            fs_stamp_cpu,
            self.asid(),
            pipe.ta_event_id,
            Some(watch),
        );
        Ok(VmClassicRenderState {
            fw: fw.clone(),
            pipe,
            stamp_slot: slot,
            last_render_had_initbm: false,
            claim,
        })
    }

    fn note_classic_leased(&self) {
        let mut c = self.classic_render_claim.lock();
        c.leased = true;
        drop(c.kept.take());
    }

    fn prepare_classic_pair(
        &self, ddev: &AuroraDrmDevice<kernel::drm::Registered>, fw: &Arc<Firmware>,
        usage: &Arc<EngineTime>, taken: Option<VmClassicRenderState>,
    ) -> (Option<VmClassicRenderState>, Result) {
        let mut st = match taken {
            Some(st) => st,
            None => {
                if self.classic_render_mapped_pair.load(Ordering::Acquire) != u32::MAX {
                    return (None, Err(EBUSY));
                }
                match self.lease_classic_pair(fw, usage) {
                    Ok(st) => {
                        self.note_classic_leased();
                        st
                    }
                    Err(e) => return (None, Err(e)),
                }
            }
        };
        if st.pipe.pool.is_none() {
            match Self::create_classic_render_pool(ddev, fw, self.spec, st.pipe.pair_id) {
                Ok(pool) => st.pipe.pool = Some(pool),
                Err(e) => return (Some(st), Err(e)),
            }
        }
        if self.classic_render_mapped_pair.load(Ordering::Acquire) != st.pipe.pair_id {
            if let Some(rp) = st.pipe.pool.as_deref() {
                let owner = rp.owner();
                if owner != 0 && owner != self.uid {
                    Self::wait_classic_reinit_idle(st.pipe.idle_since);
                    Self::wait_classic_recovery(fw);
                    if let Err(e) = Self::scrub_classic_render_slots(rp, true) {
                        return (Some(st), Err(e));
                    }
                    rp.owner_vm_uid.store(self.uid, Ordering::Release);
                }
            }
        }
        if let Some(rp) = st.pipe.pool.as_deref() {
            if rp.recovery_scrub_pending() {
                if let Err(e) = Self::scrub_classic_render_slots(rp, false) {
                    return (Some(st), Err(e));
                }
            }
        }
        let mapped = self.map_classic_pair(&st);
        (Some(st), mapped)
    }

    fn map_classic_pair(&self, st: &VmClassicRenderState) -> Result {
        let pair_id = st.pipe.pair_id;
        if self.classic_render_mapped_pair.load(Ordering::Acquire) == pair_id {
            return Ok(());
        }
        let rp = st.pipe.pool.as_deref().ok_or(ENODEV)?;
        match rp.owner() {
            0 => rp.owner_vm_uid.store(self.uid, Ordering::Release),
            owner if owner == self.uid => {}
            _ => return Err(EBUSY),
        }
        let map_res: Result<u32> = (|| {
            let mut g = self.inner.lock();
            for (&range, pages) in CLASSIC_RENDER_CLIENT_RANGES.iter().zip([
                rp.pb_heap.pages(),
                rp.uma_pool.pages(),
                rp.uma_state.pages(),
                rp.uma_list.pages(),
                rp.uma_aux_fw.pages.as_slice(),
                rp.pb_pages_fw.pages.as_slice(),
            ]) {
                Self::map_within(&mut g.pt, range, range.0, pages)?;
            }
            for (sl, &span) in rp
                .slots
                .iter()
                .zip(CLASSIC_RENDER_CLIENT_RANGES[6..].iter())
            {
                for (base_va, pages) in [
                    (sl.pre_gva[0], sl.pre0.pages()),
                    (sl.pre_gva[1], sl.pre1.pages()),
                    (sl.pre_gva[2], sl.pre2.pages()),
                    (sl.heap_gva, sl.heap_meta.pages()),
                    (sl.aux_gva, sl.aux.pages()),
                    (sl.scene_list_gva, sl.scene_list.pages()),
                    (sl.tpc_gva, sl.tpc.range(0, CLASSIC_TPC_BYTES)?),
                    (sl.tilemap_gva, sl.tilemap.range(0, CLASSIC_TILEMAP_BYTES)?),
                    (sl.scene_user_gva, sl.scene_user_fw.pages.as_slice()),
                ] {
                    Self::map_within(&mut g.pt, span, base_va, pages)?;
                }
                if let Some(ref ct_meta) = sl.ct_meta {
                    /* Keep ct_meta GPU-uncached: prepare_ct_meta() zeroes it from CPU via WC. */
                    Self::map_within(&mut g.pt, span, sl.ct_meta_gva, ct_meta.pages())?;
                }
            }
            if let Some(ref ct) = rp.ct {
                Self::map_within_attr(
                    &mut g.pt,
                    CLASSIC_CT_RANGE,
                    CLASSIC_CT_GVA,
                    ct.pages(),
                    CLASSIC_CT_PTE,
                )?;
            }
            Ok(g.binding.asid())
        })();
        match map_res {
            Ok(asid) => self.tlbi_bound(asid),
            Err(e) => {
                self.unmap_classic_render_ranges();
                return Err(e);
            }
        }
        self.classic_render_mapped_pair.store(pair_id, Ordering::Release);
        Ok(())
    }

    fn classic_pass_slot_retired(pipe: &ClassicRenderPipe, rslot: usize) -> bool {
        let target = pipe.slot_target[rslot];
        let rg = pipe.rgraph.cpu;
        // SAFETY: offsets lie within `rgraph` (`CL_R_GRAPH_BYTES`).
        let (ta_st, fs_st, ta_rd, fs_rd) = unsafe {
            let rd = |off: usize| u32::from_le(core::ptr::read_volatile(rg.add(off).cast::<u32>()));
            (
                rd(CL_R_TA_USER_STAMP_OFF),
                rd(CL_R_FS_USER_STAMP_OFF),
                rd(CL_R_TA_QSTATE_OFF + 0x30),
                rd(CL_R_FS_QSTATE_OFF + 0x30),
            )
        };
        ta_st.wrapping_sub(target) < 0x8000_0000
            && fs_st.wrapping_sub(target) < 0x8000_0000
            && (ta_rd.wrapping_sub(pipe.slot_ta_head[rslot]) & 0xff) < 0x80
            && (fs_rd.wrapping_sub(pipe.slot_fs_head[rslot]) & 0xff) < 0x80
    }

    pub(crate) fn lock_classic_render_noalloc(
        &self,
        fw: &Arc<Firmware>,
        inline: bool,
        slot_since: &mut Option<u64>,
        mut on_busy: impl FnMut(),
    ) -> Result<ClassicRenderLock<'_>> {
        let mut spins = 0u32;
        let mut flushed = false;
        loop {
            if !fw.is_healthy() {
                *slot_since = None;
                return Err(EIO);
            }
            let guard = self.classic_render_pipe.lock();
            if self.classic_render_preparing.load(Ordering::Acquire) {
                drop(guard);
                if !flushed {
                    on_busy();
                }
                *slot_since = None;
                return Ok(ClassicRenderLock::Kept(None));
            }
            let Some(st) = guard.as_ref() else {
                *slot_since = None;
                return Err(ENOMEM);
            };
            if self.classic_render_mapped_pair.load(Ordering::Acquire) != st.pipe.pair_id {
                *slot_since = None;
                return Err(ENOMEM);
            }
            let rp = st.pipe.pool.as_deref().ok_or(ENOMEM)?;
            let rslot = (st.pipe.submitted as usize) % CLASSIC_RENDER_SLOTS;
            let busy = st.pipe.slot_target[rslot] != 0
                && rp.last_reset_gen.load(Ordering::Acquire) == fw.reset_generation()
                && !Self::classic_pass_slot_retired(&st.pipe, rslot);
            if !busy {
                let prepared_rgen = Self::classic_render_prepare(rp)?;
                *slot_since = None;
                return Ok(ClassicRenderLock::Locked(guard, prepared_rgen));
            }
            let oldest = st.stamp_slot.oldest_pending();
            let pair = st.pipe.pair_id;
            drop(guard);
            if !flushed {
                on_busy();
                flushed = true;
            }
            if let Some(gate) = classic_slot_gate(oldest, inline) {
                *slot_since = None;
                return Ok(ClassicRenderLock::Kept(gate));
            }
            let now = shim::timer_ns();
            let start = slot_since.unwrap_or(now);
            match classic_slot_settle_step(
                spins,
                now.saturating_sub(start),
                CLASSIC_SLOT_SETTLE_LIMIT_NS,
            ) {
                ClassicSlotSettle::Spin => {
                    spins += 1;
                    kernel::time::delay::udelay(Delta::from_micros(CLASSIC_SLOT_SPIN_US));
                }
                ClassicSlotSettle::Keep => {
                    *slot_since = Some(start);
                    return Ok(ClassicRenderLock::Kept(None));
                }
                ClassicSlotSettle::TimedOut => {
                    *slot_since = None;
                    fw.log_kick_timeout(
                        "classic_pass_slot",
                        pair,
                        self.asid(),
                        0,
                        (CLASSIC_SLOT_SETTLE_LIMIT_NS / 1_000_000) as u32,
                    );
                    return Err(ETIMEDOUT);
                }
            }
        }
    }

    pub(crate) fn classic_render_mapped_pair_id(&self) -> Option<u32> {
        let id = self.classic_render_mapped_pair.load(Ordering::Acquire);
        (id != u32::MAX).then_some(id)
    }

    pub(crate) fn drain_classic_render_timestamps(&self) {
        let slot = self.classic_render_pipe.lock().as_ref().map(|st| st.stamp_slot.clone());
        if let Some(slot) = slot {
            slot.drain_retired_timestamps();
        }
    }

    pub(crate) fn classic_render_barrier_info(&self) -> Option<(u64, u32, u32, bool)> {
        let guard = self.classic_render_pipe.lock();
        guard.as_ref().and_then(|st| {
            if st.pipe.submitted > 0 && st.stamp_slot.in_flight() > 0 {
                Some((
                    st.pipe.rgraph.gpu_va + CL_R_FS_USER_STAMP_OFF as u64,
                    st.pipe.last_target,
                    st.pipe.fs_event_id,
                    st.last_render_had_initbm,
                ))
            } else {
                None
            }
        })
    }

    pub(crate) fn classic_render_barrier_through(
        &self, pair_id: u32, target: u32, initbm: bool,
    ) -> Option<(u64, u32, u32, bool)> {
        let guard = self.classic_render_pipe.lock();
        guard.as_ref().and_then(|st| {
            let live = st.pipe.submitted > 0 && st.stamp_slot.in_flight() > 0;
            let reached = st.pipe.last_target.wrapping_sub(target) < 0x8000_0000;
            (live && st.pipe.pair_id == pair_id && reached).then_some((
                st.pipe.rgraph.gpu_va + CL_R_FS_USER_STAMP_OFF as u64,
                target,
                st.pipe.fs_event_id,
                initbm,
            ))
        })
    }

    pub(crate) fn latest_classic_render_fence(&self) -> Option<Fence> {
        let guard = self.classic_render_pipe.lock();
        guard.as_ref().and_then(|st| st.stamp_slot.latest_pending())
    }

    pub(crate) fn classic_render_ts_writer(&self) -> Option<Fence> {
        let guard = self.classic_render_pipe.lock();
        guard.as_ref().and_then(|st| st.stamp_slot.host_timestamps_writer())
    }

    pub(crate) fn scrub_classic_render_pair(rp: &ClassicRenderPool) -> Result {
        Self::scrub_classic_render_slots(rp, true)?;
        rp.owner_vm_uid.store(0, Ordering::Release);
        Ok(())
    }

    fn scrub_classic_render_slots(rp: &ClassicRenderPool, full_handover: bool) -> Result {
        let rgen = rp.fw.reset_generation();
        if full_handover {
            Self::zero_internal(&rp.pb_heap, PB_HEAP_BYTES)?;
            Self::zero_internal(&rp.uma_pool, COMPUTE_POOL_BYTES)?;
            Self::init_classic_render_allocators(rp)?;
            for sl in rp.slots.iter() {
                Self::zero_internal(&sl.pre0, CLASSIC_PASS_SLOT_BOS[0])?;
                Self::zero_internal(&sl.pre1, CLASSIC_PASS_SLOT_BOS[1])?;
                Self::zero_internal(&sl.pre2, CLASSIC_PASS_SLOT_BOS[2])?;
                Self::zero_internal(&sl.heap_meta, CLASSIC_PASS_SLOT_BOS[3])?;
                Self::zero_internal(&sl.aux, CLASSIC_PASS_SLOT_BOS[4])?;
                Self::zero_internal(&sl.scene_list, CLASSIC_PASS_SLOT_BOS[5])?;
                Self::zero_internal(&sl.tilemap, CLASSIC_TILEMAP_BYTES)?;
                if let Some(ref ct_meta) = sl.ct_meta {
                    Self::zero_internal(ct_meta, sl.ct_meta_bytes)?;
                }
            }
            if let Some(ref ct) = rp.ct {
                Self::zero_internal(ct, CLASSIC_CT_BYTES)?;
            }
            for dirty in rp.ct_meta_dirty.iter() {
                dirty.store(0, Ordering::Release);
            }
        }
        for sl in rp.slots.iter() {
            Self::zero_internal(&sl.tpc, CLASSIC_TPC_BYTES)?;
            // SAFETY: `scene_user_fw` (0x10000) and `scene_fw` (0x4000) are valid DMA pages.
            unsafe {
                core::ptr::write_bytes(sl.scene_user_fw.cpu, 0, 0x10000);
                core::ptr::write_bytes(sl.scene_fw.cpu, 0, 0x4000);
            }
            sl.scene_user_fw.clean_all();
            sl.scene_fw.clean_all();
        }
        shim::dsb_sy();
        rp.scrubbed_rgen.store(rgen, Ordering::Release);
        Ok(())
    }

    fn classic_render_prepare(rp: &ClassicRenderPool) -> Result<u64> {
        let cur_rgen = rp.fw.reset_generation();
        if rp.recovery_scrub_pending() {
            Self::scrub_classic_render_slots(rp, false)?;
        }
        Ok(cur_rgen)
    }

    pub(crate) fn classic_render_initbm(
        rp: &ClassicRenderPool, vm_id: u32, prepared_rgen: u64, mode_changed: bool,
        scs_submitted: Option<u64>,
    ) -> bool {
        classic_initbm(
            scs_submitted.unwrap_or_else(|| rp.uma_submitted.load(Ordering::Relaxed)),
            rp.last_reset_gen.load(Ordering::Acquire) != prepared_rgen,
            rp.last_vm_id.load(Ordering::Acquire),
            vm_id,
        ) || mode_changed
    }

    #[inline]
    pub(crate) fn classic_render_acquire(
        rp: &ClassicRenderPool, vm_id: u32, rslot: usize, prepared_rgen: u64, mode_changed: bool,
        mut scs: Option<&mut ClassicScsRender>,
    ) -> (ClassicRenderAcquire, bool) {
        let reset_changed =
            rp.last_reset_gen.swap(prepared_rgen, Ordering::AcqRel) != prepared_rgen;
        let prev_vm = rp.last_vm_id.swap(vm_id, Ordering::AcqRel);
        let (prev, counter) = match scs.as_deref_mut() {
            Some(s) => {
                let prev = s.submitted;
                s.submitted = prev + 2;
                (prev, s.fw.counter.cpu)
            }
            None => (rp.uma_submitted.fetch_add(2, Ordering::Relaxed), rp.uma_submitted_fw.cpu),
        };
        let sub = prev + 2;
        let init_buffer = classic_initbm(prev, reset_changed, prev_vm, vm_id) || mode_changed;
        if init_buffer {
            // SAFETY: `pb_ring_fw`/`pb_counter_fw` are 16 KiB coherent DMA buffers.
            unsafe {
                let rr = core::slice::from_raw_parts_mut(rp.pb_ring_fw.cpu, 0x40);
                rr.fill(0);
                put_u32(rr, 0, PB_HEAP_BLOCKS);
                put_u32(rr, 4, PB_HEAP_BLOCKS);
                let cc = core::slice::from_raw_parts_mut(rp.pb_counter_fw.cpu, 0x40);
                cc.fill(0);
                put_u64(cc, 0, 1);
            }
        }
        // SAFETY: `counter` is the 8-byte counter of a manager page, serialized by
        unsafe {
            core::ptr::write_volatile(counter.cast::<u64>(), sub.to_le());
        }
        let (uma_mgr_fw, aux_fw, uma_gpu) = match scs {
            Some(s) => (
                s.fw.desc.gpu_va,
                s.aux_fw.gpu_va,
                CLASSIC_SCS_RENDER_RECORDS_GVA + R_AUX_OFF,
            ),
            None => (rp.uma_desc_fw.gpu_va, rp.uma_aux_fw.gpu_va, R_AUX_GVA),
        };

        let sidx = rslot % CLASSIC_RENDER_SLOTS;
        let sl = &rp.slots[sidx];
        (
            ClassicRenderAcquire {
                uma_mgr_fw,
                uma_aux_fw: [aux_fw + 0x100, aux_fw + 0x200],
                uma_gpu,
                pb_mgr_fw: rp.pb_mgr_fw.gpu_va,
                pb_init_blocks: PB_HEAP_BLOCKS,
                parameter_id: rp.parameter_id,
                uma_submitted: sub,
                init_buffer,
                scene_cpu: sl.scene_fw.cpu,
                scene_fw: sl.scene_fw.gpu_va,
                tpc_gva: sl.tpc_gva,
                tpc_fw: sl.tpc_fw,
                tilemap_gva: sl.tilemap_gva,
                heap_gva: sl.heap_gva,
                scene_user_gva: sl.scene_user_gva,
                scene_list_gva: sl.scene_list_gva,
                scratch_fw: sl.scene_user_fw.gpu_va,
                pre_gva: sl.pre_gva,
                aux_gva: sl.aux_gva,
                ct_gva: if rp.ct.is_some() { CLASSIC_CT_GVA } else { 0 },
                ct_bytes: if rp.ct.is_some() { CLASSIC_CT_BYTES as u64 } else { 0 },
                ct_meta_gva: sl.ct_meta_gva,
                ct_meta_bytes: sl.ct_meta_bytes as u64,
            },
            reset_changed,
        )
    }

    fn create_classic_render_pool(
        ddev: &AuroraDrmDevice<kernel::drm::Registered>, fw: &Arc<Firmware>,
        spec: &'static ChipSpec, pair_id: u32,
    ) -> Result<KBox<ClassicRenderPool>> {
        let bound_dev: &Device<Bound> = ddev.as_ref().as_ref();

        let is_g15_abi = spec.is_classic_g15();
        let param_id = pair_id;

        let (ct_meta_cap, charge) = ddev.registration_data_with(|reg| {
            let cap = if is_g15_abi {
                crate::cmd::classic_cluster_meta_capacity(reg.topo.num_clusters_total)
            } else {
                0
            };
            let extra = if cap > 0 {
                CLASSIC_CT_BYTES + CLASSIC_RENDER_SLOTS * cap
            } else {
                0
            };
            (
                cap,
                gem::MemReservation::kernel(
                    &reg.ledger,
                    (CLASSIC_RENDER_POOL_BYTES + extra) as u64,
                ),
            )
        });

        let dev = bound_dev.as_raw();
        let pb_heap = PinnedPages::new(dev, PB_HEAP_BYTES)?;
        let ct = if ct_meta_cap > 0 {
            Some(PinnedPages::new(dev, CLASSIC_CT_BYTES)?)
        } else {
            None
        };
        let uma_pool = PinnedPages::new(dev, COMPUTE_POOL_BYTES)?;
        let uma_state = PinnedPages::new(dev, COMPUTE_STATE_BYTES)?;
        let uma_list = PinnedPages::new(dev, COMPUTE_LIST_BYTES)?;

        let uma_aux_fw = fw.alloc_fw_obj_wc_nosync(PAGE_SIZE, true)?;
        /* Keep uma_desc_fw and pb_mgr_fw uncached: VM handover reseeds them from CPU. */
        let uma_desc_fw = fw.alloc_fw_obj_wc_nosync(PAGE_SIZE, false)?;
        let uma_submitted_fw = fw.alloc_fw_obj_wc_nosync(PAGE_SIZE, false)?;
        let pb_pages_fw = fw.alloc_fw_obj_wc_nosync(0x8000, true)?;
        let pb_blocks_fw = fw.alloc_fw_obj_wb_fw_cached_nosync(0x8000)?;
        let pb_ring_fw = fw.alloc_fw_obj_wc_nosync(PAGE_SIZE, false)?;
        let pb_counter_fw = fw.alloc_fw_obj_wc_nosync(PAGE_SIZE, false)?;
        let pb_mgr_fw = fw.alloc_fw_obj_wc_nosync(PAGE_SIZE, false)?;

        let mut slots: KVec<ClassicRenderPassSlot> =
            KVec::with_capacity(CLASSIC_RENDER_SLOTS, GFP_KERNEL)?;

        for s in 0..CLASSIC_RENDER_SLOTS {
            let base = R_PASS_BASE_GVA + (s as u64) * R_PASS_STRIDE_GVA;
            let pre_gva = [base, base + 0x4000, base + 0x8000];
            let heap_gva = base + 0x10000;
            let scene_user_gva = base + 0x20000;
            let aux_gva = base + 0x30000;
            let scene_list_gva = base + 0x50000;
            let ct_meta_gva = if ct_meta_cap > 0 { base + 0x60000 } else { 0 };
            let tpc_gva = base + 0x080000;
            let tilemap_gva = base + 0x280000;

            let pre0 = PinnedPages::new(dev, CLASSIC_PASS_SLOT_BOS[0])?;
            let pre1 = PinnedPages::new(dev, CLASSIC_PASS_SLOT_BOS[1])?;
            let pre2 = PinnedPages::new(dev, CLASSIC_PASS_SLOT_BOS[2])?;
            let heap_meta = PinnedPages::new(dev, CLASSIC_PASS_SLOT_BOS[3])?;
            let aux = PinnedPages::new(dev, CLASSIC_PASS_SLOT_BOS[4])?;
            let scene_list = PinnedPages::new(dev, CLASSIC_PASS_SLOT_BOS[5])?;
            let ct_meta = if ct_meta_cap > 0 {
                Some(PinnedPages::new_mapped(dev, ct_meta_cap)?)
            } else {
                None
            };
            let tpc = PinnedPages::new(dev, CLASSIC_PASS_SLOT_BOS[6])?;
            let tilemap = PinnedPages::new(dev, CLASSIC_PASS_SLOT_BOS[7])?;

            let (tpc_fw, tpc_fw_map) = if is_g15_abi {
                (0, None)
            } else {
                let va = fw.map_fw_pages(tpc.range(0, CLASSIC_TPC_BYTES)?, true)?;
                (
                    va,
                    Some(ClassicTpcFwMapping {
                        fw: fw.clone(),
                        gpu_va: va,
                        size: CLASSIC_TPC_BYTES,
                    }),
                )
            };
            let scene_user_fw = fw.alloc_fw_obj_wc_nosync(0x10000, true)?;
            let scene_fw = fw.alloc_fw_obj_wc_nosync(0x4000, true)?;
            scene_user_fw.clean_all();
            scene_fw.clean_all();

            slots.push(
                ClassicRenderPassSlot {
                    pre0,
                    pre1,
                    pre2,
                    heap_meta,
                    aux,
                    scene_list,
                    ct_meta,
                    _tpc_fw_map: tpc_fw_map,
                    tpc,
                    tilemap,
                    scene_user_fw,
                    scene_fw,
                    tpc_fw,
                    tpc_gva,
                    tilemap_gva,
                    heap_gva,
                    scene_user_gva,
                    scene_list_gva,
                    pre_gva,
                    aux_gva,
                    ct_meta_gva,
                    ct_meta_bytes: ct_meta_cap,
                },
                GFP_KERNEL,
            )?;
        }

        fw.sync_and_tlbi_fw();

        let pool = KBox::new(
            ClassicRenderPool {
                fw: fw.clone(),
                pb_heap,
                uma_pool,
                uma_state,
                uma_list,
                uma_aux_fw,
                uma_desc_fw,
                uma_submitted_fw,
                pb_pages_fw,
                pb_blocks_fw,
                pb_ring_fw,
                pb_counter_fw,
                pb_mgr_fw,
                parameter_id: param_id,
                is_g15_abi,
                uma_submitted: AtomicU64::new(0),
                last_reset_gen: AtomicU64::new(fw.reset_generation()),
                scrubbed_rgen: AtomicU64::new(fw.reset_generation()),
                last_vm_id: AtomicU32::new(0),
                owner_vm_uid: AtomicU64::new(0),
                ct,
                ct_meta_dirty: [const { AtomicU64::new(0) }; CLASSIC_RENDER_SLOTS],
                slots,
                _charge: charge,
            },
            GFP_KERNEL,
        )?;
        Self::init_classic_render_allocators(&pool)?;
        Ok(pool)
    }

    pub(crate) fn map_internal_pages_with_prot(
        &self, gva: u64, pages: &[u64], attrs: u64,
    ) -> Result {
        let (res, mut freed_l3, asid) = {
            let mut g = self.inner.lock();
            let res = g.pt.map_fw_pages(gva, pages, attrs);
            (res, g.pt.take_freed_pt(), g.binding.asid())
        };
        self.tlbi_bound(asid);
        self.free_reclaimed_l3(&mut freed_l3);
        res
    }

    pub(crate) fn map_internal_pages(&self, gva: u64, pages: &[u64]) -> Result {
        self.map_internal_pages_with_prot(gva, pages, PTE_GPU_SHARED_RW)
    }

    pub(crate) fn map_internal_ro_pages(&self, gva: u64, pages: &[u64]) -> Result {
        self.map_internal_pages_with_prot(gva, pages, PTE_GPU_SHARED_RO)
    }

    pub(crate) fn map_internal_fw_pages(&self, gva: u64, pages: &[u64]) -> Result {
        self.map_internal_pages_with_prot(gva, pages, PTE_GPU_FW_SHARED_RW | PTE_NG)
    }

    pub(crate) fn unmap_internal_ranges(&self, ranges: &[(u64, u64)]) {
        let mut freed_l3: KVec<(*mut u8, u64)>;
        let mut any = false;
        let asid;
        {
            let mut g = self.inner.lock();
            asid = g.binding.asid();
            for &(va, size) in ranges {
                if size != 0 && g.pt.unmap_range(va, size) != 0 {
                    any = true;
                }
            }
            if any {
                shim::dsb_sy();
            }
            freed_l3 = g.pt.take_freed_pt();
        }
        if any || !freed_l3.is_empty() {
            self.tlbi_bound(asid);
        }
        self.free_reclaimed_l3(&mut freed_l3);
    }

    fn map_within_attr(
        pt: &mut PgTable, (r_va, r_size): (u64, u64), va: u64, pages: &[u64], attr: u64,
    ) -> Result {
        let span = (pages.len() as u64).checked_mul(PAGE_SIZE as u64).ok_or(EINVAL)?;
        let end = va.checked_add(span).ok_or(EINVAL)?;
        if va < r_va || end > r_va.saturating_add(r_size) {
            return Err(EINVAL);
        }
        pt.map_fw_pages(va, pages, attr)
    }

    fn map_within(pt: &mut PgTable, range: (u64, u64), va: u64, pages: &[u64]) -> Result {
        Self::map_within_attr(pt, range, va, pages, PTE_GPU_SHARED_RW)
    }

    fn unmap_classic_render_ranges(&self) {
        self.unmap_internal_ranges(&CLASSIC_RENDER_CLIENT_RANGES);
        if self.spec.is_classic_g15() {
            self.unmap_internal_ranges(&[CLASSIC_CT_RANGE]);
        }
    }

    #[inline]
    pub(crate) fn status_page_ptr(&self) -> *mut uapi::drm_aurora_vm_status_page {
        self.status_vmap
            .addr
            .cast::<uapi::drm_aurora_vm_status_page>()
    }

    #[inline]
    pub(crate) fn is_faulted(&self) -> bool {
        let ptr = self.status_page_ptr();
        // SAFETY: `status_vmap` is valid for the lifetime of `Vm`.
        let st = unsafe { core::ptr::read_volatile(&raw const (*ptr).status) };
        st != uapi::drm_aurora_vm_status_code_DRM_AURORA_VM_STATUS_OK
    }

    pub(crate) fn check_attachments(&self, ranges: &[(u64, u64)]) -> Result {
        let rw = uapi::drm_aurora_vm_bind_prot_DRM_AURORA_VM_PROT_READ
            | uapi::drm_aurora_vm_bind_prot_DRM_AURORA_VM_PROT_WRITE;
        let g = self.inner.lock();
        for &(start, end) in ranges {
            if end > u64::MAX - 127 {
                return Err(EINVAL);
            }
            let first = start & !127;
            let last = (end + 127) & !127;
            if (last - first) / 128 > u64::from(u32::MAX) {
                return Err(EINVAL);
            }
            let mut denied = false;
            let mut va = first;
            while va < last {
                let (m_va, m) = g.mappings.find(va).ok_or(ENOENT)?;
                denied |= m.prot & rw != rw;
                va = m_va.saturating_add(m.size);
            }
            if denied {
                return Err(EACCES);
            }
        }
        Ok(())
    }

    fn evict_ts_vmaps(&self, dropped: &[ARef<AuroraBo>]) {
        if dropped.is_empty() {
            return;
        }
        let mut evicted: [Option<Arc<crate::fence::TsVmap>>; 8] = [const { None }; 8];
        let mut n = 0usize;
        {
            let mut cache = self.ts_vmaps.lock();
            let mut i = 0usize;
            while i < cache.len() {
                let raw = cache[i].bo_raw();
                if dropped.iter().any(|bo| bo.as_raw() == raw) {
                    let v = cache.swap_remove(i);
                    if n < evicted.len() {
                        evicted[n] = Some(v);
                        n += 1;
                    }
                } else {
                    i += 1;
                }
            }
        }
        drop(evicted);
    }

    /// Resolves a writable non-userptr timestamp VA to a cached persistent [`crate::fence::TsVmap`]
    /// and BO byte offset, avoiding per-submit `gem_vmap`/`gem_vunmap` churn.
    pub(crate) fn lookup_ts_vmap_at_va(
        &self,
        va: u64,
    ) -> Result<Option<(Arc<crate::fence::TsVmap>, usize)>> {
        const MAX_TS_VMAPS: usize = 8;
        let Some((bo, off)) = self.lookup_bo_at_va(va) else {
            return Ok(None);
        };
        let raw = bo.as_raw();
        {
            let cache = self.ts_vmaps.lock();
            if let Some(hit) = cache.iter().find(|e| e.bo_raw() == raw) {
                return Ok(Some((hit.clone(), off)));
            }
        }
        let fresh = crate::fence::TsVmap::new(bo)?;
        let mut evicted: Option<Arc<crate::fence::TsVmap>> = None;
        let chosen = {
            let mut cache = self.ts_vmaps.lock();
            if let Some(hit) = cache.iter().find(|e| e.bo_raw() == raw) {
                evicted = Some(fresh);
                hit.clone()
            } else {
                if cache.len() >= MAX_TS_VMAPS {
                    evicted = cache.remove(0).ok();
                }
                let _ = cache.push(fresh.clone(), GFP_KERNEL);
                fresh
            }
        };
        drop(evicted);
        Ok(Some((chosen, off)))
    }

    pub(crate) fn lookup_bo_at_va(&self, va: u64) -> Option<(ARef<AuroraBo>, usize)> {
        let end = va.checked_add(8)?;
        let g = self.inner.lock();
        let (m_va, m) = g.mappings.find(va)?;
        if end > m_va.saturating_add(m.size)
            || (m.prot & uapi::drm_aurora_vm_bind_prot_DRM_AURORA_VM_PROT_WRITE) == 0
        {
            return None;
        }
        let bo = m._bo.as_ref()?;
        if bo.userptr.is_some() {
            return None;
        }
        let bo_off = if m.single_page {
            let page_off = (va - m_va) & ((PAGE_SIZE as u64) - 1);
            if page_off + 8 > PAGE_SIZE as u64 {
                return None;
            }
            m.bo_offset.checked_add(page_off)?
        } else {
            m.bo_offset.checked_add(va - m_va)?
        };
        let off_usize = usize::try_from(bo_off).ok()?;
        if off_usize.checked_add(8)? <= bo.size() {
            return Some((bo.clone(), off_usize));
        }
        None
    }
}

#[pinned_drop]
impl PinnedDrop for Vm {
    fn drop(self: Pin<&mut Self>) {
        let mut keep_address_space = false;
        let classic_render = self.classic_render_pipe.lock().take();
        if let Some(mut st) = classic_render {
            kernel::warn_on!(true);
            let drained = Self::classic_render_idle(&st);
            if drained {
                Self::retire_classic_render_slot(&mut st);
            } else {
                st.stamp_slot.detach_pages();
            }
            let VmClassicRenderState {
                fw, pipe, claim, ..
            } = st;
            if drained {
                if self
                    .classic_render_mapped_pair
                    .swap(u32::MAX, Ordering::AcqRel)
                    != u32::MAX
                {
                    self.unmap_classic_render_ranges();
                }
                fw.return_classic_render_pipe(pipe);
                drop(claim);
            } else {
                keep_address_space = true;
                core::mem::forget(claim);
                let _ = KBox::into_raw(pipe);
            }
        }
        let classic_comp = self.classic_compute_state.lock().take();
        if let Some(_comp) = classic_comp {
            self.unmap_internal_ranges(&classic_compute_client_ranges(
                self.spec.classic_compute_seeds(),
                self.spec.classic_compute_preempt_bytes(),
                self.spec.classic_compute_ctx_bytes(),
            ));
        }
        let classic_scs = self.classic_scs.lock().take();
        if let Some(scs) = classic_scs {
            self.unmap_classic_scs(scs.seeds);
        }
        let classic_scs_render = self.classic_scs_render.lock().take();
        if let Some(scs) = classic_scs_render {
            self.unmap_internal_ranges(&classic_scs_render_ranges(scs.seeds));
        }
        crate::shim::vma_revoke(self.status_bo.as_raw(), self.owner_file);
        let asid = self.inner.lock().binding.asid();
        if keep_address_space {
            kernel::pr_warn_once!(
                "drm_aurora: VM {} freed with GPU work still running; keeping its address space\n",
                self.id
            );
        } else if asid != 0
            && !self
                .uat
                .free_asid(asid, self.asid_fence.load(Ordering::Acquire))
        {
            kernel::pr_warn_once!(
                "drm_aurora: could not detach ASID {} from its page tables; keeping them\n",
                asid
            );
            keep_address_space = true;
        }
        if keep_address_space {
            self.uat.note_address_space_leaked();
            self.evict_user_mappings_to_scratch();
            self.uat.note_vm_dropped();
            return;
        }
        shim::dma_free(self.raw_dev, PAGE_SIZE, self.scratch_page_cpu, self.scratch_page_dma);
        // SAFETY: the ASID no longer points at the page tables and nothing else uses them.
        unsafe { ManuallyDrop::drop(&mut self.inner.lock().pt) };
        self.uat.note_vm_dropped();
    }
}
