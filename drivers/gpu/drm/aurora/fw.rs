// SPDX-License-Identifier: GPL-2.0-only

//! Firmware memory pool, RTKit dual-ASC / Classic 27.2 boot runtime,
//! direct lockless doorbell submission, and hard-IRQ event retirement.

use core::ffi::c_void;
use core::sync::atomic::{AtomicBool, AtomicI32, AtomicU32, AtomicU64, AtomicU8, Ordering};
use kernel::bindings;
use kernel::dma_fence::{Fence, FenceContexts, FenceObject, FenceOps, RawDmaFence};
use kernel::error::to_result;
use kernel::prelude::*;
use kernel::sync::aref::ARef;
use kernel::sync::{new_mutex, new_spinlock_irq, Arc, Mutex, SpinLockIrq};
use kernel::time::{delay::fsleep, Delta, Instant, Monotonic};

use crate::abi::{
    self, put_u32, put_u64, AbiProfile, FwDevctlRec, FwEventRecord, FwRingState, SksmWorkSlot,
};
use crate::admission::{Admission, Job, Ticket};
use crate::chip::{
    ChipSpec, HostBlockMode, OppTable, Topology, UatMode, CHIP_F_AXI2AF, CHIP_F_DUAL_ASC,
    CHIP_F_FABRIC_BRIDGE, CHIP_F_IDLE_POWER_OFF, CHIP_F_M5_FW_PREP, CHIP_F_SKSM_AWAIT_ACK,
    CLASSIC_HANDOFF_POWERED, MAX_QIDS, PAGE_SIZE,
};
use crate::fence::StampSlot;
use crate::file::QuotaClaim;
use crate::initdata::{self, FwBuf, InitData};
use crate::power::{self, Governor};
use crate::qos::{QosOwner, SksmQos};
use crate::regs;
use crate::shim::{self, AppleMbox, IoRegion};
use crate::t6040_v26b123 as v26;
use crate::target::{
    target_arena_end, target_arena_start, tvb, VaArena, G17P_POOL_WINDOW, M5_POOL_ARENA_START,
};
use crate::uat::{
    Uat, PTE_FW_CACHED_RW, PTE_FW_MMIO_RO, PTE_FW_MMIO_RW, PTE_FW_SHARED_RW, PTE_GPU_FW_SHARED_RW,
    PTE_GPU_SHARED_RW,
};

const FW_ADDR_LOW44_MASK: u64 = 0x0000_0fff_ffff_ffff;
const CLASSIC_DOORBELL_PREFIX: u64 = 0x0083_0000_0000_0000;
const CLASSIC_DEVCTL_DB: u64 = 0x0084_0000_0000_0011;

#[inline(always)]
fn load_ptr<T>(a: &AtomicU64) -> *mut T { a.load(Ordering::Acquire) as usize as *mut T }
#[inline(always)]
fn store_ptr<T>(a: &AtomicU64, p: *mut T) { a.store(p as usize as u64, Ordering::Release); }
#[inline(always)]
fn swap_ptr<T>(a: &AtomicU64) -> *mut T { a.swap(0, Ordering::AcqRel) as usize as *mut T }
#[inline(always)]
fn queue_work(a: &AtomicU64) { let _ = shim::work_queue(load_ptr(a)); }
#[inline(always)]
fn qid_mask(qid: u32) -> (u64, u64) {
    let bit = 1u64 << (qid & 63);
    if qid < 64 { (bit, 0) } else { (0, bit) }
}
#[inline(always)]
fn ksm_prio_term(prio: u8) -> u64 { (3u64 * (4 - u64::from(prio)) + 0x3fe).wrapping_shl(54) }
/// # Safety
/// `p` is valid for a volatile 32-bit read.
#[inline(always)]
unsafe fn rd_u32(p: *const u8) -> u32 {
    // SAFETY: caller guarantees `p` is valid for a volatile u32 read.
    u32::from_le(unsafe { core::ptr::read_volatile(p.cast::<u32>()) })
}
/// # Safety
/// `p` is valid for a volatile 64-bit read.
#[inline(always)]
unsafe fn rd_u64(p: *const u8) -> u64 {
    // SAFETY: caller guarantees `p` is valid for a volatile u64 read.
    u64::from_le(unsafe { core::ptr::read_volatile(p.cast::<u64>()) })
}
/// # Safety
/// `p` is valid for a volatile 32-bit write.
#[inline(always)]
unsafe fn wr_u32(p: *mut u8, val: u32) {
    // SAFETY: caller guarantees `p` is valid for a volatile u32 write.
    unsafe { core::ptr::write_volatile(p.cast::<u32>(), val.to_le()) };
}
/// # Safety
/// `rtk` is a live `apple_rtkit` instance.
#[inline(always)]
unsafe fn rtkit_send_raw(rtk: *mut bindings::apple_rtkit, ep: u8, msg: u64) -> core::ffi::c_int {
    // SAFETY: caller guarantees `rtk` is live.
    unsafe { bindings::apple_rtkit_send_message(rtk, ep, msg, core::ptr::null_mut(), false) }
}
/// # Safety
/// `rtk` is a live `apple_rtkit` instance.
#[inline(always)]
unsafe fn rtkit_send(rtk: *mut bindings::apple_rtkit, ep: u8, msg: u64) -> Result {
    // SAFETY: caller guarantees `rtk` is live.
    to_result(unsafe { rtkit_send_raw(rtk, ep, msg) })
}

macro_rules! fw_work_cb {
    ($($name:ident => |$fw:ident| $body:expr;)*) => {
        $(extern "C" fn $name(ctx: *mut c_void) {
            if ctx.is_null() { return; }
            // SAFETY: `ctx` is `&Firmware`; shutdown/drop disables or cancels before free.
            let $fw = unsafe { &*(ctx.cast::<Firmware>()) };
            $body
        })*
    };
}

/* Classic compute pipe: uncached WC status page vs ASC-cached (0x443) work/queue graph. */
pub(crate) const CL_PIPE_SCRATCH_BYTES: usize = 0x4000;
pub(crate) const CL_USER_STAMP_OFF: usize = 0x0000;
pub(crate) const CL_THRESHOLD_OFF: usize = 0x0080;
pub(crate) const CL_QSTATE_OFF: usize = 0x0100;
pub(crate) const CL_PIPE_CACHED_BYTES: usize = 0x8000;
pub(crate) const CL_FW_STAMP_OFF: usize = 0x0000;
pub(crate) const CL_JOB_LIST_OFF: usize = 0x0100;
pub(crate) const CL_RING_OFF: usize = 0x0200;
pub(crate) const CL_NOTIFIER_OFF: usize = 0x1000;
pub(crate) const CL_QINFO_OFF: usize = 0x2000;
const _: () = assert!(CL_QSTATE_OFF + 0x80 <= CL_PIPE_SCRATCH_BYTES);
const _: () = assert!(CL_RING_OFF + 256 * 8 <= CL_NOTIFIER_OFF);
const _: () = assert!(CL_QINFO_OFF + 0x24c0 <= CL_PIPE_CACHED_BYTES);
pub(crate) const CL_WORK_SLOTS: usize = 32;
pub(crate) const CL_WORK_SLOT_STRIDE: usize = 0x4000;
pub(crate) const CL_WORK_TOTAL_BYTES: usize = CL_WORK_SLOTS * CL_WORK_SLOT_STRIDE;

/* Classic render pipe: uncached WC status/TA-notifier page vs ASC-cached (0x443) graph. */
pub(crate) const CL_R_GRAPH_BYTES: usize = 0x4000;
pub(crate) const CL_R_TA_USER_STAMP_OFF: usize = 0x0000;
pub(crate) const CL_R_FS_USER_STAMP_OFF: usize = 0x0040;
pub(crate) const CL_R_TA_FW_STAMP_OFF: usize = 0x0080;
pub(crate) const CL_R_THRESHOLD_OFF: usize = 0x0100;
pub(crate) const CL_R_TA_QSTATE_OFF: usize = 0x0140;
pub(crate) const CL_R_FS_QSTATE_OFF: usize = 0x01c0;
pub(crate) const CL_R_TA_NOTIFIER_OFF: usize = 0x2000;
pub(crate) const CL_R_CACHED_BYTES: usize = 0x8000;
pub(crate) const CL_R_FS_FW_STAMP_OFF: usize = 0x0000;
pub(crate) const CL_R_TA_JOB_LIST_OFF: usize = 0x0100;
pub(crate) const CL_R_FS_JOB_LIST_OFF: usize = 0x0180;
pub(crate) const CL_R_TA_RING_OFF: usize = 0x0800;
pub(crate) const CL_R_FS_RING_OFF: usize = 0x1000;
pub(crate) const CL_R_FS_NOTIFIER_OFF: usize = 0x2000;
pub(crate) const CL_R_TA_QINFO_OFF: usize = 0x3000;
pub(crate) const CL_R_FS_QINFO_OFF: usize = 0x5800;
const _: () = assert!(CL_R_TA_NOTIFIER_OFF + 0x1000 <= CL_R_GRAPH_BYTES);
const _: () = assert!(CL_R_FS_RING_OFF + 256 * 8 <= CL_R_FS_NOTIFIER_OFF);
const _: () = assert!(CL_R_TA_QINFO_OFF + 0x24c0 <= CL_R_FS_QINFO_OFF);
const _: () = assert!(CL_R_FS_QINFO_OFF + 0x24c0 <= CL_R_CACHED_BYTES);
pub(crate) const CL_R_WORK_BASE_GVA: u64 = 0x70_0200_0000;
pub(crate) const CL_R_WORK_SLOT_STRIDE: usize = 0x8000;
pub(crate) const CL_R_WORK_TOTAL_BYTES: usize =
    crate::vm::CLASSIC_RENDER_SLOTS * CL_R_WORK_SLOT_STRIDE;

pub(crate) const CLASSIC_ACTIVITY_PAGE: usize = 0x2c000 / PAGE_SIZE;

#[inline]
pub(crate) const fn classic_priv_cluster_pte(page: usize) -> u64 {
    if page == CLASSIC_ACTIVITY_PAGE { PTE_FW_CACHED_RW } else { PTE_FW_SHARED_RW }
}

#[inline]
pub(crate) const fn classic_boot_reg_pte(page: usize) -> u64 {
    if page == 0 { PTE_FW_CACHED_RW } else { PTE_FW_SHARED_RW }
}

pub(crate) const CLASSIC_DRAIN_POLL_US: i64 = 250;

pub(crate) struct ClassicCompPipe {
    pub(crate) qid: u32,
    pub(crate) event_id: u32,
    pub(crate) fw_scratch: FwObj,
    pub(crate) fw_cached: FwObj,
    pub(crate) work_obj: FwObj,
    pub(crate) work_gva: u64,
    pub(crate) head: u32,
    pub(crate) submitted: u64,
    pub(crate) stamp_base: u64,
    pub(crate) last_target: u32,
    pub(crate) last_rgen: u64,
    pub(crate) registered: bool,
}

pub(crate) struct ClassicRenderPipe {
    pub(crate) pair_id: u32,
    pub(crate) ta_event_id: u32,
    pub(crate) fs_event_id: u32,
    pub(crate) rgraph: FwObj,
    pub(crate) rgraph_cached: FwObj,
    pub(crate) rwork: FwObj,
    pub(crate) rwork_gva: u64,
    pub(crate) ta_head: u32,
    pub(crate) fs_head: u32,
    pub(crate) submitted: u64,
    pub(crate) stamp_base: u64,
    pub(crate) last_target: u32,
    pub(crate) last_clustered_ta_target: u32,
    pub(crate) last_rgen: u64,
    pub(crate) slot_target: [u32; crate::vm::CLASSIC_RENDER_SLOTS],
    pub(crate) slot_ta_head: [u32; crate::vm::CLASSIC_RENDER_SLOTS],
    pub(crate) slot_fs_head: [u32; crate::vm::CLASSIC_RENDER_SLOTS],
    pub(crate) registered: bool,
    pub(crate) pool: Option<KBox<crate::vm::ClassicRenderPool>>,
    pub(crate) idle_since: Option<Instant<Monotonic>>,
    pub(crate) scs_mode: bool,
    pub(crate) scs_bound: ScsBinding,
}

pub(crate) const CLASSIC_RENDER_MAX_PAIRS: usize = 20;
const _: () = {
    assert!(
        CL_R_WORK_BASE_GVA
            + (CLASSIC_RENDER_MAX_PAIRS as u64) * (CL_R_WORK_TOTAL_BYTES as u64)
            <= 0x70_0400_0000
    );
};
pub(crate) const CLASSIC_COMP_MAX_PIPES: usize = 32;
pub(crate) const SKSM_COMP_QID_BASE: u32 = 32;
pub(crate) const SKSM_COMP_GRAPH_SLOTS: usize = 32;

pub(crate) struct KilledSchedPages {
    pages: KVec<(u128, FwObj)>,
}

impl KilledSchedPages {
    pub(crate) const fn new() -> Self {
        Self { pages: KVec::new() }
    }

    pub(crate) fn park(&mut self, qids: u128, page: FwObj) {
        if self.pages.reserve(1, GFP_KERNEL).is_err() {
            core::mem::forget(page);
            return;
        }
        if let Err(e) = self.pages.push_within_capacity((qids, page)) { core::mem::forget(e); }
    }

    pub(crate) fn release(&mut self, qid: u32) {
        if qid < u128::BITS {
            for (qids, _) in self.pages.iter_mut() {
                *qids &= !(1u128 << qid);
            }
        }
    }

    pub(crate) fn take_released(&mut self) -> Option<FwObj> {
        let i = self.pages.iter().position(|(qids, _)| *qids == 0)?;
        Some(self.pages.swap_remove(i).1)
    }

    pub(crate) fn holds_va(&self, va: u64) -> bool {
        self.pages.iter().any(|(_, p)| p.gpu_va == va)
    }

    pub(crate) fn killed_mask(&self) -> u128 { self.pages.iter().fold(0, |m, (qids, _)| m | qids) }
}

pub(crate) fn avoid_mask(killed: u128, is_m5: bool) -> u128 {
    if is_m5 { 0 } else { killed }
}

pub(crate) fn pick_qid(
    bitmap: &[u64; 2],
    candidates: impl Iterator<Item = u32> + Clone,
    avoid: u128,
) -> Option<u32> {
    let free = |q: u32| bitmap[(q / 64) as usize] & (1u64 << (q % 64)) == 0;
    let mut all = candidates.clone();
    let mut clean = candidates;
    clean.find(|&q| free(q) && avoid & (1u128 << q) == 0).or_else(|| all.find(|&q| free(q)))
}

pub(crate) const SKSM_RENDER_GRAPH_SLOTS: usize = SKSM_COMP_GRAPH_SLOTS;

const SKSM_LOW_RENDER_PAIRS: u32 = SKSM_COMP_QID_BASE / 2;

pub(crate) const fn sksm_render_pair_qids(pair: u32) -> (u32, u32) {
    let ta = if pair < SKSM_LOW_RENDER_PAIRS {
        2 * pair
    } else {
        SKSM_COMP_QID_BASE + SKSM_COMP_GRAPH_SLOTS as u32 + 2 * (pair - SKSM_LOW_RENDER_PAIRS)
    };
    (ta, ta + 1)
}

pub(crate) const fn sksm_render_pair_of(ta_qid: u32) -> u32 {
    if ta_qid < SKSM_COMP_QID_BASE {
        ta_qid / 2
    } else {
        SKSM_LOW_RENDER_PAIRS + (ta_qid - SKSM_COMP_QID_BASE - SKSM_COMP_GRAPH_SLOTS as u32) / 2
    }
}

const _: () = {
    assert!(SKSM_RENDER_GRAPH_SLOTS <= u32::BITS as usize);
    assert!(sksm_render_pair_qids(SKSM_RENDER_GRAPH_SLOTS as u32 - 1).1 < MAX_QIDS);
    assert!(SKSM_COMP_GRAPH_SLOTS <= 32 && SKSM_RENDER_GRAPH_SLOTS <= 32);
};

pub(crate) const fn render_checkout_slot(in_use: u32, warm: u32, pooled: u32) -> Option<u32> {
    let free = !in_use & (u32::MAX >> (u32::BITS - SKSM_RENDER_GRAPH_SLOTS as u32));
    let pick = if free & warm != 0 {
        free & warm
    } else if free & pooled != 0 { free & pooled } else { free };
    if pick == 0 { None } else { Some(pick.trailing_zeros()) }
}

pub(crate) const SKSM_GRAPH_IDLE_SHRINK: Delta = Delta::from_millis(5000);

const M5_GATING_IDLE_MS: u32 = 16;

pub(crate) trait PooledGraph {
    fn warm(&self) -> bool;
    fn named_asid(&self) -> u32 { 0 }
    fn firmware_done(&self) -> bool;
    fn shrink(&mut self);
    fn ready(&self) -> bool { self.warm() }
    fn scrub_pending(&self) -> bool { false }
    fn begin_scrub(&mut self) -> Option<crate::queue::BulkScrubJob> { None }
    fn finish_scrub(&mut self, _gen: u32, _ok: bool) {}
}

impl<T: PooledGraph> PooledGraph for KBox<T> {
    fn warm(&self) -> bool { (**self).warm() }
    fn named_asid(&self) -> u32 { (**self).named_asid() }
    fn firmware_done(&self) -> bool { (**self).firmware_done() }
    fn shrink(&mut self) { (**self).shrink() }
    fn ready(&self) -> bool { (**self).ready() }
    fn scrub_pending(&self) -> bool { (**self).scrub_pending() }
    fn begin_scrub(&mut self) -> Option<crate::queue::BulkScrubJob> { (**self).begin_scrub() }
    fn finish_scrub(&mut self, gen: u32, ok: bool) { (**self).finish_scrub(gen, ok) }
}

struct Idle<G> {
    graph: G,
    since: Instant<Monotonic>,
}

pub(crate) struct IdlePool<G, const N: usize> {
    slots: [Option<Idle<G>>; N],
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub(crate) enum ShrinkStep {
    Shrunk(usize),
    Wait(Option<Delta>),
}

impl<G: PooledGraph, const N: usize> IdlePool<G, N> {
    pub(crate) const fn new() -> Self {
        const_assert!(N <= u64::BITS as usize);
        Self {
            slots: [const { None }; N],
        }
    }

    pub(crate) fn put(&mut self, i: usize, graph: G, now: Instant<Monotonic>) {
        if let Some(slot) = self.slots.get_mut(i) {
            *slot = Some(Idle { graph, since: now });
        }
    }

    pub(crate) fn take(&mut self, i: usize) -> Option<G> {
        self.slots.get_mut(i)?.take().map(|e| e.graph)
    }

    pub(crate) fn occupied(&self) -> u64 { self.slots_where(|_| true) }

    pub(crate) fn warm(&self) -> u64 { self.slots_where(PooledGraph::warm) }

    pub(crate) fn ready(&self) -> u64 { self.slots_where(PooledGraph::ready) }

    pub(crate) fn scrub_pending(&self) -> u64 { self.slots_where(PooledGraph::scrub_pending) }

    pub(crate) fn named_asids(&self) -> u64 {
        self.slots.iter().flatten().map(|e| e.graph.named_asid())
            .filter(|&a| a != 0 && a < u64::BITS).fold(0, |m, a| m | (1u64 << a))
    }

    fn slots_where(&self, f: impl Fn(&G) -> bool) -> u64 {
        let mut mask = 0u64;
        for (i, slot) in self.slots.iter().enumerate() {
            if slot.as_ref().is_some_and(|e| f(&e.graph)) { mask |= 1u64 << i; }
        }
        mask
    }

    pub(crate) fn begin_scrub(&mut self, skip: u64) -> Option<(usize, crate::queue::BulkScrubJob)> {
        for (i, slot) in self.slots.iter_mut().enumerate() {
            if skip & (1u64 << i) != 0 { continue; }
            if let Some(job) = slot.as_mut().and_then(|e| e.graph.begin_scrub()) {
                return Some((i, job));
            }
        }
        None
    }

    pub(crate) fn finish_scrub(&mut self, i: usize, gen: u32, ok: bool) {
        if let Some(e) = self.slots.get_mut(i).and_then(Option::as_mut) {
            e.graph.finish_scrub(gen, ok);
        }
    }

    pub(crate) fn clear(&mut self) {
        for slot in self.slots.iter_mut() {
            *slot = None;
        }
    }

    pub(crate) fn shrink_step(&mut self, now: Instant<Monotonic>, held: u64) -> ShrinkStep {
        let unheld = self.warm() & !held;
        let mut rest = unheld & unheld.wrapping_sub(1);
        let mut next: Option<Delta> = None;
        while rest != 0 {
            let i = rest.trailing_zeros() as usize;
            rest &= rest - 1;
            let Some(e) = self.slots.get_mut(i).and_then(Option::as_mut) else { continue; };
            let left = SKSM_GRAPH_IDLE_SHRINK - (now - e.since);
            if left.is_negative() || left.is_zero() {
                if e.graph.firmware_done() {
                    e.graph.shrink();
                    return ShrinkStep::Shrunk(i);
                }
            } else { next = Some(next.map_or(left, |n| n.min(left))); }
        }
        ShrinkStep::Wait(next)
    }
}

struct ClassicCompQuarantine {
    pipe: KBox<ClassicCompPipe>,
    vm: Arc<crate::vm::Vm>,
    _claim: Option<QuotaClaim>,
}

struct ClassicRenderQuarantine {
    pipe: KBox<ClassicRenderPipe>,
    vm: Arc<crate::vm::Vm>,
    _claim: Option<QuotaClaim>,
}

pub(crate) struct QuarantineWaiting(AtomicU32);

impl QuarantineWaiting {
    pub(crate) const fn new() -> Self { Self(AtomicU32::new(0)) }

    pub(crate) fn entered(&self, held_until_stop: bool) {
        if !held_until_stop { self.0.fetch_add(1, Ordering::Relaxed); }
    }

    pub(crate) fn left(&self, held_until_stop: bool) {
        if !held_until_stop { self.0.fetch_sub(1, Ordering::Relaxed); }
    }

    pub(crate) fn sweep_due(&self) -> bool { self.0.load(Ordering::Relaxed) != 0 }

    pub(crate) fn clear(&self) { self.0.store(0, Ordering::Relaxed); }
}

const SKSM_KILL_WAIT_LIMIT_NS: u64 = 5_000_000_000;
const SKSM_KILL_BESIDE_INTERVAL_NS: u64 = 250_000_000;
const SKSM_KILL_RECOVERY_WAIT_NS: u64 = 26_000_000_000;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum KillNow {
    Now,
    Beside,
    Hold,
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn sksm_kill_now(
    m5: bool, failed: bool, foreign_compute: bool, foreign_render: bool, stalled: bool,
    held_ns: u64, token: bool, pressed: bool,
) -> KillNow {
    if stalled { return KillNow::Now; }
    if failed {
        if m5 || !foreign_compute {
            KillNow::Now
        } else if token && (pressed || held_ns >= SKSM_KILL_WAIT_LIMIT_NS) {
            KillNow::Beside
        } else { KillNow::Hold }
    } else if (m5 && held_ns >= SKSM_KILL_RECOVERY_WAIT_NS) || !(foreign_compute || foreign_render)
    {
        KillNow::Now
    } else { KillNow::Hold }
}

struct HeldKill {
    ctx: Arc<crate::queue::SksmContext>,
    cookie: u64,
    failed: bool,
    since: u64,
}

fn reclaim_ready<T, const N: usize>(
    slots: &Mutex<[Option<T>; N]>,
    ready: impl Fn(&T) -> bool,
    mut release: impl FnMut(T),
) {
    const_assert!(N <= 64);
    let mut candidates = 0u64;
    {
        let q = slots.lock();
        for (i, e) in q.iter().enumerate() {
            if e.as_ref().is_some_and(&ready) { candidates |= 1u64 << i; }
        }
    }
    while candidates != 0 {
        let i = candidates.trailing_zeros() as usize;
        candidates &= candidates - 1;
        let taken = {
            let mut q = slots.lock();
            match q.get_mut(i) {
                Some(e) if e.as_ref().is_some_and(&ready) => e.take(),
                _ => None,
            }
        };
        if let Some(e) = taken { release(e); }
    }
}

pub(crate) fn classic_pipe_reclaimable(
    ring_done: bool, stamp_done: bool, last_rgen: u64, cur_rgen: u64,
) -> bool { ring_done && (stamp_done || cur_rgen > last_rgen) }

struct ClassicRenderPipePool {
    in_use: u32,
    pipes: [Option<KBox<ClassicRenderPipe>>; CLASSIC_RENDER_MAX_PAIRS],
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum PairLease {
    Taken,
    New,
    Owned(u64),
}

pub(crate) const fn pair_lease(pool_owner: Option<u64>) -> PairLease {
    match pool_owner {
        Some(o) => PairLease::Owned(o),
        None => PairLease::New,
    }
}

pub(crate) fn classic_pair_ready(pairs: &[PairLease], uid: u64) -> Option<usize> {
    pairs.iter().position(|p| matches!(*p, PairLease::Owned(o) if o == 0 || o == uid))
}

pub(crate) fn classic_pair_pick(pairs: &[PairLease], uid: u64) -> Option<(usize, bool)> {
    if let Some(i) = classic_pair_ready(pairs, uid) { return Some((i, false)); }
    pairs.iter()
        .position(|p| *p != PairLease::Taken).map(|i| (i, matches!(pairs[i], PairLease::Owned(_))))
}

#[derive(Copy, Clone, Default, PartialEq, Eq)]
pub(crate) struct TvbGrowReq {
    pub(crate) token: u64,
    pub(crate) vm_slot: i32,
    pub(crate) buffer_slot: u32,
    pub(crate) counter: u32,
    pub(crate) subpipe: u32,
    pub(crate) halt_count: u64,
}

impl TvbGrowReq {
    pub(crate) fn current(self, healthy: bool, generation: u64) -> bool {
        healthy && self.halt_count == generation
    }

    pub(crate) fn matches(self, token: u64, asid: u32) -> bool {
        self.token != 0 && self.token == token && self.subpipe < 64 && asid != 0
            && (self.vm_slot == -1 || self.vm_slot as u32 == asid)
    }

    pub(crate) fn reply(self, r: &mut [u8], grew: bool) {
        put_u32(r, 0x00, abi::DEVCTL_TVB_GROW_REPLY);
        put_u32(r, 0x04, u32::from(grew));
        put_u32(r, 0x08, self.buffer_slot);
        put_u32(r, 0x0c, self.vm_slot as u32);
        put_u32(r, 0x10, self.counter);
        put_u32(r, 0x14, self.subpipe);
        put_u64(r, 0x18, self.halt_count);
    }
}

pub(crate) struct TvbGrowQueue {
    owners: [Option<tvb::Owner>; SKSM_RENDER_GRAPH_SLOTS],
    ring: [TvbGrowReq; 32],
    head: usize,
    tail: usize,
    blocked: bool,
}

impl TvbGrowQueue {
    pub(crate) fn new() -> Self {
        Self {
            owners: [const { None }; SKSM_RENDER_GRAPH_SLOTS], ring: [TvbGrowReq::default(); 32],
            blocked: false, head: 0, tail: 0,
        }
    }

    pub(crate) fn owner(&self, req: TvbGrowReq) -> Option<&tvb::Owner> {
        self.owners[tvb::pair(req.buffer_slot)?].as_ref().filter(|o| {
                req.matches(o.token, o.asid) && o.vm.asid() == o.asid
                    && o.vm.asid_generation() == o.generation
            })
    }

    pub(crate) fn enqueue(&mut self, mut req: TvbGrowReq) -> bool {
        req.token = tvb::pair(req.buffer_slot).and_then(|i| self.owners[i].as_ref())
            .map_or(0, |o| o.token);
        let mut i = self.tail;
        while i != self.head {
            if self.ring[i] == req { return true; }
            i = (i + 1) % self.ring.len();
        }
        let next = (self.head + 1) % self.ring.len();
        if next == self.tail {
            self.blocked = true;
            return false;
        }
        self.ring[self.head] = req;
        self.head = next;
        true
    }

    pub(crate) fn finish(&mut self) -> bool {
        self.tail = (self.tail + 1) % self.ring.len();
        core::mem::take(&mut self.blocked)
    }
}

#[derive(Copy, Clone, Default, PartialEq, Eq)]
struct ChannelAck {
    engine: u32,
    queue_va: u64,
    stamp: u32,
}

#[derive(Copy, Clone, Default)]
struct ChannelAckEntry {
    ack: ChannelAck,
    qid: u32,
    cursor: Option<u32>,
    refused: bool,
}

struct ChannelAcks {
    ring: [ChannelAckEntry; CHANNEL_ACK_RING],
    head: usize,
    tail: usize,
    overflow: [u64; MAX_QIDS as usize],
    consumed_at: u64,
    next_report_s: u64,
}

const CHANNEL_ACK_RING: usize = 32;
const CHANNEL_ACK_RETRY_MS: u32 = 10;
const CHANNEL_ACK_IDLE_POLL_MS: u32 = 1000;
const CHANNEL_ACK_IDLE_LIMIT_S: u64 = 600;

struct SksmRenderGraphPool {
    in_use: u32,
    graphs: IdlePool<KBox<crate::queue::SksmRenderGraph>, SKSM_RENDER_GRAPH_SLOTS>,
}

struct ClassicGateData;

#[vtable]
impl FenceOps for ClassicGateData {
    fn get_driver_name<'a>(self: &'a FenceObject<Self>) -> &'a CStr {
        c"aurora-agx"
    }

    fn get_timeline_name<'a>(self: &'a FenceObject<Self>) -> &'a CStr {
        c"aurora-classic-turn"
    }
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub(crate) enum ClassicWaitKind {
    Compute { rt: bool },
    Render { mesh: bool, initbm: bool },
}

impl ClassicWaitKind {
    #[inline]
    const fn concurrent_render(self) -> bool {
        matches!(self, Self::Render { mesh: false, initbm: false })
    }
}

struct ClassicDrain {
    queue: u32,
    waits: Option<Fence>,
    since: u64,
}

pub(crate) struct ClassicEngineTrack {
    active_comps: KVec<(u32, Fence)>,
    active_rt: KVec<(u32, Fence)>,
    pub_rt: KVec<u32>,
    active_renders: KVec<(u32, Fence)>,
    active_mesh: KVec<(u32, Fence)>,
    pub_comps: KVec<u32>,
    pub_renders: KVec<u32>,
    pub_mesh: KVec<u32>,
    waiting: KVec<ClassicWaiter>,
    initbm: Option<Fence>,
    drain_for: Option<ClassicDrain>,
    next_waiter_seq: u64,
    gate_ctx: FenceContexts,
}

#[derive(Copy, Clone)]
pub(crate) struct ClassicTurn {
    pub(crate) queue: u32,
    pub(crate) prio: u8,
}

struct ClassicWaiter {
    queue: u32,
    vm_id: u32,
    prio: u8,
    seq: u64,
    kind: ClassicWaitKind,
    gate: Option<Fence>,
    since: u64,
}

pub(crate) const CLASSIC_WAITER_GRACE_NS: u64 = 20_000_000;

pub(crate) const fn classic_waiter_live(waits: Option<bool>, since: u64, now: u64) -> bool {
    match waits {
        Some(false) => true,
        _ => now.saturating_sub(since) < CLASSIC_WAITER_GRACE_NS,
    }
}

pub(crate) fn classic_outranked(
    vm_id: u32, prio: u8, waiters: impl IntoIterator<Item = (u32, u8)>,
) -> bool { waiters.into_iter().any(|(v, p)| v != vm_id && p < prio) }

fn sweep_signaled(list: &mut KVec<(u32, Fence)>) {
    let mut i = 0usize;
    while i < list.len() {
        if shim::fence_is_signaled(list[i].1.raw()) {
            let _ = list.swap_remove(i);
        } else {
            i += 1;
        }
    }
}

fn other_vms_fences(list: &mut KVec<(u32, Fence)>, vm_id: u32, to_wait: &mut Option<Fence>) {
    let mut i = 0usize;
    while i < list.len() {
        if shim::fence_is_signaled(list[i].1.raw()) {
            let _ = list.swap_remove(i);
        } else {
            if list[i].0 != vm_id {
                *to_wait = Some(list[i].1.clone());
            }
            i += 1;
        }
    }
}

fn note_newest(list: &mut KVec<(u32, Fence)>, vm_id: u32, fence: &Fence) {
    let mut updated = false;
    let mut i = 0usize;
    while i < list.len() {
        if list[i].0 == vm_id {
            list[i].1 = fence.clone();
            updated = true;
            i += 1;
        } else if shim::fence_is_signaled(list[i].1.raw()) {
            let _ = list.swap_remove(i);
        } else { i += 1; }
    }
    if !updated { let _ = list.push_within_capacity((vm_id, fence.clone())); }
}

impl ClassicEngineTrack {
    pub(crate) fn new() -> Result<Self> {
        Ok(Self {
            active_comps: KVec::new(),
            active_rt: KVec::new(),
            pub_rt: KVec::new(),
            active_renders: KVec::new(),
            active_mesh: KVec::new(),
            pub_comps: KVec::new(),
            pub_renders: KVec::new(),
            pub_mesh: KVec::new(),
            waiting: KVec::with_capacity(16, GFP_KERNEL)?,
            initbm: None,
            drain_for: None,
            next_waiter_seq: 1,
            gate_ctx: FenceContexts::new(
                1,
                c"aurora-classic-turn",
                kernel::static_lock_class!(),
            )?,
        })
    }

    fn alloc_gate(gate_ctx: &FenceContexts) -> Option<Fence> {
        gate_ctx
            .new_fence_with_flags(0, ClassicGateData, GFP_NOWAIT)
            .ok()
            .map(|f| Fence::from_fence(&f))
    }

    fn sweep_active(&mut self) {
        sweep_signaled(&mut self.active_comps);
        sweep_signaled(&mut self.active_rt);
        sweep_signaled(&mut self.active_renders);
        sweep_signaled(&mut self.active_mesh);
        if self.initbm.as_ref().is_some_and(|f| shim::fence_is_signaled(f.raw())) {
            self.initbm = None;
        }
    }

    fn prune_drain(&mut self, now: u64) {
        let Some(d) = self.drain_for.as_mut() else { return; };
        if d.waits.as_ref().is_some_and(|f| shim::fence_is_signaled(f.raw())) {
            d.waits = None;
            d.since = now;
        }
        let sleeping = self.waiting.iter().any(|w| w.queue == d.queue && w.gate.is_some());
        if !sleeping && !classic_waiter_live(d.waits.as_ref().map(|_| false), d.since, now) {
            self.drain_for = None;
        }
    }

    pub(crate) fn drain_holder(&mut self, queue: u32, now: u64) -> bool {
        self.prune_drain(now);
        self.drain_for.as_ref().is_some_and(|d| d.queue != queue)
    }

    fn is_drain_owner(&self, queue: u32) -> bool {
        self.drain_for.as_ref().is_some_and(|d| d.queue == queue)
    }

    pub(crate) fn hold_drain(&mut self, turn: ClassicTurn, waits: Option<Fence>, now: u64) {
        self.drain_for = Some(ClassicDrain {
            queue: turn.queue,
            waits,
            since: now,
        });
    }

    pub(crate) fn release_drain(&mut self, queue: u32) {
        if self.drain_for.as_ref().is_some_and(|w| w.queue == queue) { self.drain_for = None; }
    }

    pub(crate) fn initbm_blocker(&mut self) -> Option<Fence> {
        if self.initbm.as_ref().is_some_and(|f| shim::fence_is_signaled(f.raw())) {
            self.initbm = None;
        }
        self.initbm.clone()
    }

    pub(crate) fn engine_busy(&mut self, to_wait: &mut Option<Fence>) -> bool {
        for list in [&mut self.active_comps, &mut self.active_renders] {
            let mut i = 0usize;
            while i < list.len() {
                if shim::fence_is_signaled(list[i].1.raw()) {
                    let _ = list.swap_remove(i);
                } else {
                    *to_wait = Some(list[i].1.clone());
                    i += 1;
                }
            }
        }
        to_wait.is_some() || !self.pub_comps.is_empty() || !self.pub_renders.is_empty()
    }

    fn prune_waiters(&mut self, now: u64) {
        let mut i = 0usize;
        while i < self.waiting.len() {
            let w = &self.waiting[i];
            // Never drop a waiter still sleeping on its directed gate fence.
            if w.gate.is_some() || classic_waiter_live(None, w.since, now) {
                i += 1;
            } else {
                let _ = self.waiting.swap_remove(i);
            }
        }
    }

    /// Register or refresh `turn.queue` and return its directed wake gate fence
    /// (falling back to `fallback` only on atomic OOM).
    pub(crate) fn register_waiter(
        &mut self,
        turn: ClassicTurn,
        vm_id: u32,
        kind: ClassicWaitKind,
        fallback: Option<Fence>,
        now: u64,
    ) -> Option<Fence> {
        if let Some(w) = self.waiting.iter_mut().find(|w| w.queue == turn.queue) {
            w.vm_id = vm_id;
            w.prio = turn.prio;
            w.kind = kind;
            w.since = now;
            if w.gate
                .as_ref()
                .is_some_and(|f| !shim::fence_is_signaled(f.raw()))
            {
                return w.gate.clone();
            }
            let gate = Self::alloc_gate(&self.gate_ctx);
            w.gate = gate.clone();
            return gate.or(fallback);
        }
        let Some(gate) = Self::alloc_gate(&self.gate_ctx) else {
            return fallback;
        };
        let seq = self.next_waiter_seq;
        self.next_waiter_seq = self.next_waiter_seq.wrapping_add(1).max(1);
        if self
            .waiting
            .push(
                ClassicWaiter {
                    queue: turn.queue,
                    vm_id,
                    prio: turn.prio,
                    seq,
                    kind,
                    gate: Some(gate.clone()),
                    since: now,
                },
                GFP_NOWAIT,
            )
            .is_ok()
        {
            Some(gate)
        } else {
            gate.signal();
            fallback
        }
    }

    fn remove_waiter(&mut self, queue: u32) -> Option<Fence> {
        let mut own = None;
        let mut i = 0usize;
        while i < self.waiting.len() {
            if self.waiting[i].queue == queue {
                own = self.waiting.swap_remove(i).gate;
            } else {
                i += 1;
            }
        }
        own
    }

    fn waiter_blocked(&self, w: &ClassicWaiter, now: u64) -> bool {
        if self.initbm.is_some() {
            return true;
        }
        if self.drain_for.as_ref().is_some_and(|d| d.queue != w.queue) {
            return true;
        }
        if !self.is_drain_owner(w.queue) && self.outranked(w.vm_id, w.prio) {
            return true;
        }
        let woken_conflict = self.waiting.iter().any(|o| {
            o.queue != w.queue
                && o.gate.is_none()
                && now.saturating_sub(o.since) < CLASSIC_WAITER_GRACE_NS
                && !(o.kind.concurrent_render() && w.kind.concurrent_render())
        });
        if woken_conflict {
            return true;
        }
        let other_fences = |list: &KVec<(u32, Fence)>| list.iter().any(|(id, _)| *id != w.vm_id);
        let other_pub = |list: &KVec<u32>| list.iter().any(|&id| id != w.vm_id);
        match w.kind {
            ClassicWaitKind::Compute { rt } => {
                if other_fences(&self.active_comps)
                    || other_fences(&self.active_renders)
                    || other_pub(&self.pub_comps)
                    || other_pub(&self.pub_renders)
                {
                    return true;
                }
                if rt {
                    self.active_comps.iter().any(|(id, _)| *id == w.vm_id)
                } else {
                    self.active_rt.iter().any(|(id, _)| *id == w.vm_id)
                        || self.pub_rt.contains(&w.vm_id)
                }
            }
            ClassicWaitKind::Render { mesh, initbm } => {
                if initbm
                    && (!self.active_comps.is_empty()
                        || !self.active_renders.is_empty()
                        || !self.pub_comps.is_empty()
                        || !self.pub_renders.is_empty())
                {
                    return true;
                }
                if other_fences(&self.active_comps) || other_pub(&self.pub_comps) {
                    return true;
                }
                if mesh {
                    other_fences(&self.active_renders) || other_pub(&self.pub_renders)
                } else {
                    other_fences(&self.active_mesh) || other_pub(&self.pub_mesh)
                }
            }
        }
    }

    /// Returns true while at least one waiter is parked on its directed gate.
    pub(crate) fn has_pending_waiters(&self) -> bool {
        self.waiting.iter().any(|w| w.gate.is_some())
    }

    /// Returns the remaining nanoseconds until the earliest grace reservation
    /// expires while at least one waiter is sleeping on its directed gate, or
    /// `Some(0)` if a sleeping waiter is already unblocked (for example after a
    /// bounded wake batch). Returns `None` when no waiter is sleeping on a gate
    /// or every sleeping waiter is blocked solely by active hardware/publish work.
    pub(crate) fn next_grace_delay_ns(&self, now: u64) -> Option<u64> {
        if !self.has_pending_waiters() {
            return None;
        }
        let mut min_rem: Option<u64> = None;
        let mut note = |since: u64| {
            let rem = since
                .saturating_add(CLASSIC_WAITER_GRACE_NS)
                .saturating_sub(now);
            min_rem = Some(min_rem.map_or(rem, |cur| cur.min(rem)));
        };
        for w in self.waiting.iter() {
            if w.gate.is_none() {
                note(w.since);
            }
        }
        if let Some(d) = self.drain_for.as_ref() {
            let sleeping = self
                .waiting
                .iter()
                .any(|w| w.queue == d.queue && w.gate.is_some());
            if !sleeping && d.waits.as_ref().is_none_or(|f| shim::fence_is_signaled(f.raw())) {
                note(d.since);
            }
        }
        if min_rem.is_some() {
            return min_rem;
        }
        if self
            .waiting
            .iter()
            .any(|w| w.gate.is_some() && !self.waiter_blocked(w, now))
        {
            return Some(0);
        }
        None
    }

    fn take_one_wake_locked(&mut self, now: u64) -> Option<Fence> {
        let mut best: Option<(usize, u8, u64)> = None;
        for (idx, w) in self.waiting.iter().enumerate() {
            if w.gate.is_none() || self.waiter_blocked(w, now) {
                continue;
            }
            if best.is_none_or(|(_, bp, bs)| (w.prio, w.seq) < (bp, bs)) {
                best = Some((idx, w.prio, w.seq));
            }
        }
        let (idx, _, _) = best?;
        let w = &mut self.waiting[idx];
        w.since = now;
        w.gate.take()
    }

    /// Select and pop directed gate fences for all mutually compatible
    /// highest-priority, earliest-queued eligible waiters (up to `out.len()`),
    /// returning `(count, next_grace_delay_ns)`. Caller signals `out[..count]`
    /// and arms the grace-expiry timer after releasing the lock.
    pub(crate) fn take_next_wakes(
        &mut self,
        now: u64,
        out: &mut [Option<Fence>],
    ) -> (usize, Option<u64>) {
        self.sweep_active();
        self.prune_drain(now);
        self.prune_waiters(now);
        let mut n = 0usize;
        while n < out.len() {
            let Some(gate) = self.take_one_wake_locked(now) else {
                break;
            };
            out[n] = Some(gate);
            n += 1;
        }
        (n, self.next_grace_delay_ns(now))
    }

    /// Select and pop the directed gate fence of the single highest-priority,
    /// earliest-queued eligible waiter. Caller signals the returned fence
    /// after releasing the lock.
    #[cfg(CONFIG_KUNIT = "y")]
    pub(crate) fn take_next_wake(&mut self, now: u64) -> Option<Fence> {
        self.sweep_active();
        self.prune_drain(now);
        self.prune_waiters(now);
        self.take_one_wake_locked(now)
    }

    /// Broadcast drain for error/reset/recovery/S2R/shutdown: clears `drain_for`
    /// and drains up to `out.len()` waiter gates without allocating.
    pub(crate) fn drain_all_gates(&mut self, out: &mut [Option<Fence>]) -> usize {
        self.drain_for = None;
        let mut n = 0usize;
        while n < out.len() {
            let Some(w) = self.waiting.pop() else { break; };
            if let Some(gate) = w.gate {
                out[n] = Some(gate);
                n += 1;
            }
        }
        n
    }

    pub(crate) fn forget_waiter_batch(
        &mut self,
        queue: u32,
        now: u64,
        out: &mut [Option<Fence>],
    ) -> (Option<Fence>, usize, Option<u64>) {
        self.release_drain(queue);
        let own = self.remove_waiter(queue);
        let (n, delay) = self.take_next_wakes(now, out);
        (own, n, delay)
    }

    #[cfg(CONFIG_KUNIT = "y")]
    pub(crate) fn forget_waiter(&mut self, queue: u32, now: u64) -> (Option<Fence>, Option<Fence>) {
        self.release_drain(queue);
        let own = self.remove_waiter(queue);
        let next = self.take_next_wake(now);
        (own, next)
    }

    /// Check same-VM compute blockers (`rt_compute_blocker`, `pub_rt`,
    /// `vm_pipe_blocker`) that do not park on a `ClassicEngineTrack` gate.
    pub(crate) fn compute_local_blocker(
        &mut self,
        vm_id: u32,
        pipe: u64,
        rt: bool,
        limit: usize,
    ) -> Option<Option<Fence>> {
        sweep_signaled(&mut self.active_comps);
        self.active_rt.retain(|(_, f)| !shim::fence_is_signaled(f.raw()));
        if let Some(f) = rt_compute_blocker(&self.active_comps, &self.active_rt, vm_id, rt) {
            return Some(Some(f));
        }
        if !rt && self.pub_rt.contains(&vm_id) {
            return Some(None);
        }
        vm_pipe_blocker(&self.active_comps, &self.pub_comps, vm_id, pipe, limit)
    }

    #[cfg(CONFIG_KUNIT = "y")]
    pub(crate) fn note_compute_for_test(&mut self, vm_id: u32, fence: Fence, rt: bool) -> Result {
        if rt {
            self.active_rt.push((vm_id, fence.clone()), GFP_KERNEL)?;
        }
        self.active_comps.push((vm_id, fence), GFP_KERNEL)?;
        Ok(())
    }

    #[cfg(CONFIG_KUNIT = "y")]
    pub(crate) fn note_render_for_test(
        &mut self, vm_id: u32, fence: Fence, mesh: bool, initbm: bool,
    ) -> Result {
        self.active_renders.reserve(1, GFP_KERNEL)?;
        if mesh {
            self.active_mesh.reserve(1, GFP_KERNEL)?;
        }
        self.note_render(vm_id, &fence, mesh, initbm);
        Ok(())
    }

    #[cfg(CONFIG_KUNIT = "y")]
    pub(crate) fn waiter_count_for_test(&self) -> usize {
        self.waiting.len()
    }

    fn outranked(&self, vm_id: u32, prio: u8) -> bool {
        classic_outranked(vm_id, prio, self.waiting.iter().map(|w| (w.vm_id, w.prio)))
    }

    pub(crate) fn render_blockers(
        &mut self, vm_id: u32, mesh: bool, to_wait: &mut Option<Fence>,
    ) -> bool {
        other_vms_fences(&mut self.active_comps, vm_id, to_wait);
        if mesh {
            other_vms_fences(&mut self.active_renders, vm_id, to_wait);
        } else { other_vms_fences(&mut self.active_mesh, vm_id, to_wait); }
        let other = |list: &KVec<u32>| list.iter().any(|&id| id != vm_id);
        other(&self.pub_comps) || other(&self.pub_mesh) || (mesh && other(&self.pub_renders))
    }

    pub(crate) fn claim_render(&mut self, vm_id: u32, mesh: bool) -> Result {
        let pending = self.pub_renders.len() + 1;
        self.active_renders.reserve(pending, GFP_NOWAIT)?;
        if mesh {
            let pending = self.pub_mesh.len() + 1;
            self.active_mesh.reserve(pending, GFP_NOWAIT)?;
            self.pub_mesh.reserve(1, GFP_NOWAIT)?;
        }
        self.pub_renders.push(vm_id, GFP_NOWAIT)?;
        if mesh { let _ = self.pub_mesh.push_within_capacity(vm_id); }
        Ok(())
    }

    pub(crate) fn release_render(&mut self, vm_id: u32, mesh: bool) {
        remove_vm(&mut self.pub_renders, vm_id);
        if mesh { remove_vm(&mut self.pub_mesh, vm_id); }
    }

    pub(crate) fn note_render(&mut self, vm_id: u32, fence: &Fence, mesh: bool, initbm: bool) {
        note_newest(&mut self.active_renders, vm_id, fence);
        if mesh { note_newest(&mut self.active_mesh, vm_id, fence); }
        if initbm { self.initbm = Some(fence.clone()); }
    }
}

fn remove_vm(list: &mut KVec<u32>, vm_id: u32) {
    if let Some(pos) = list.iter().position(|&id| id == vm_id) { let _ = list.swap_remove(pos); }
}

const KICK_GATE_DRAIN_MS: u32 = 5000;

pub(crate) fn vm_pipe_blocker(
    active: &[(u32, Fence)], claims: &[u32], vm_id: u32, pipe: u64, limit: usize,
) -> Option<Option<Fence>> {
    let mut others: [(u64, u64, Option<&Fence>); crate::chip::CLASSIC_VM_COMPUTE_PIPES] =
        [(0, 0, None); crate::chip::CLASSIC_VM_COMPUTE_PIPES];
    let mut n = 0;
    for (_, f) in active.iter().filter(|e| e.0 == vm_id) {
        let (ctx, seqno) = shim::fence_context_seqno(f.raw());
        if ctx == pipe { return None; }
        if let Some(o) = others[..n].iter_mut().find(|o| o.0 == ctx) {
            if seqno > o.1 {
                *o = (ctx, seqno, Some(f));
            }
        } else if n < others.len() {
            others[n] = (ctx, seqno, Some(f));
            n += 1;
        }
    }
    let publishing = claims.iter().filter(|&&id| id == vm_id).count();
    (n + publishing >= limit).then(|| others[..n].first().and_then(|o| o.2.cloned()))
}

pub(crate) fn rt_compute_blocker(
    active: &[(u32, Fence)], active_rt: &[(u32, Fence)], vm_id: u32, rt: bool,
) -> Option<Fence> {
    let is_rt = |f: &Fence| active_rt.iter().any(|(_, r)| r.raw() == f.raw());
    active.iter().filter(|(id, f)| *id == vm_id && !shim::fence_is_signaled(f.raw()))
        .find(|(_, f)| is_rt(f) != rt).map(|(_, f)| f.clone())
}

pub(crate) struct ScsBinding {
    bound: Option<Arc<crate::vm::ClassicScsFw>>,
    replaced: Option<(Arc<crate::vm::ClassicScsFw>, Fence)>,
}

impl ScsBinding {
    pub(crate) const NONE: Self = Self { bound: None, replaced: None };

    pub(crate) fn bind(
        &mut self, page: &Arc<crate::vm::ClassicScsFw>, fence: &Fence,
    ) -> Option<Arc<crate::vm::ClassicScsFw>> {
        let mut freed = None;
        if self.replaced.as_ref().is_some_and(|(_, f)| shim::fence_is_signaled(f.raw())) {
            freed = self.replaced.take().map(|(p, _)| p);
        }
        if self.bound.as_ref().is_some_and(|b| Arc::ptr_eq(b, page)) { return freed; }
        if let Some(old) = self.bound.replace(page.clone()) {
            if self.replaced.is_none() {
                self.replaced = Some((old, fence.clone()));
            } else { core::mem::forget(old); }
        }
        freed
    }
}

pub(crate) const fn classic_long_deadline_ms(ms: u32) -> u32 {
    const LONG_DEADLINE_MS: u32 = 10_000;
    if ms == 0 || ms >= LONG_DEADLINE_MS { ms } else { LONG_DEADLINE_MS }
}

#[derive(Clone)]
pub(crate) enum MeshAdmission {
    Admitted,
    Behind(Option<Fence>),
}

pub(crate) fn mesh_behind(fence: Option<Fence>, from_kick: bool) -> Option<MeshAdmission> {
    match fence {
        Some(f) => Some(MeshAdmission::Behind(Some(f))),
        None if from_kick => Some(MeshAdmission::Behind(None)),
        None => None,
    }
}

const CLASSIC_WAKE_BATCH: usize = 16;

enum ClassicBegin {
    Held,
    Blocked(Option<Fence>),
}

pub(crate) enum ClassicClaim<'a> {
    Held(ClassicSubmitGuard<'a>),
    Blocked(Option<Fence>),
}

pub(crate) struct ClassicSubmitGuard<'a> {
    fw: &'a Firmware,
    vm_id: u32,
    is_compute: bool,
    mesh: bool,
    rt: bool,
}

impl Drop for ClassicSubmitGuard<'_> {
    fn drop(&mut self) {
        let mut wakes: [Option<Fence>; CLASSIC_WAKE_BATCH] =
            [const { None }; CLASSIC_WAKE_BATCH];
        let (wake_n, grace_delay) = {
            let mut tr = self.fw.classic_engine_track.lock();
            if self.is_compute {
                remove_vm(&mut tr.pub_comps, self.vm_id);
                if self.rt { remove_vm(&mut tr.pub_rt, self.vm_id); }
            } else { tr.release_render(self.vm_id, self.mesh); }
            tr.take_next_wakes(shim::timer_ns(), &mut wakes)
        };
        for f in wakes[..wake_n].iter().flatten() { f.signal(); }
        self.fw.arm_classic_waiter_grace(grace_delay);
    }
}

#[derive(Copy, Clone, PartialEq, Eq)]
pub(crate) enum SubmitRing {
    Classic(usize),
    Sksm(usize),
}

pub(crate) struct RingRoom<'a> {
    fw: &'a Firmware,
    ring: SubmitRing,
    n: u32,
}

impl RingRoom<'_> {
    fn take(&mut self, reserved: &mut [u32; 12]) -> usize {
        let ch = match self.ring { SubmitRing::Classic(ch) | SubmitRing::Sksm(ch) => ch, };
        if self.n > 0 {
            self.n -= 1;
            reserved[ch] = reserved[ch].saturating_sub(1);
        }
        ch
    }
}

impl Drop for RingRoom<'_> {
    fn drop(&mut self) {
        if self.n == 0 { return; }
        match self.ring {
            SubmitRing::Classic(ch) => {
                let mut tx = self.fw.classic_tx.lock();
                tx.reserved[ch] = tx.reserved[ch].saturating_sub(self.n);
            }
            SubmitRing::Sksm(ch) => {
                let mut tx = self.fw.sksm_tx.lock();
                tx.work_reserved[ch] = tx.work_reserved[ch].saturating_sub(self.n);
            }
        }
    }
}

pub(crate) struct ClassicPower {
    gov: Governor,
    clpc_busy: power::ClpcBusyShare,
    effective: u32,
    ready: bool,
}

pub(crate) struct RenderPowerHold<'a>(&'a Firmware);

impl Drop for RenderPowerHold<'_> {
    fn drop(&mut self) { let _ = self.0.sksm_devctl_power_hold(false); }
}

#[derive(Copy, Clone, PartialEq, Eq, Debug)]
pub(crate) enum KickGateStep {
    Enter,
    Keep,
    Wait,
}

pub(crate) const fn kick_gate_step(recovering: bool, from_kick: bool) -> KickGateStep {
    match (recovering, from_kick) {
        (false, _) => KickGateStep::Enter,
        (true, true) => KickGateStep::Keep,
        (true, false) => KickGateStep::Wait,
    }
}

pub(crate) const fn kick_gate_sleep_step(sleeping: bool, wait_for_sleep: bool) -> KickGateStep {
    match (sleeping, wait_for_sleep) {
        (false, _) => KickGateStep::Enter,
        (true, false) => KickGateStep::Keep,
        (true, true) => KickGateStep::Wait,
    }
}

pub(crate) struct KickGateGuard<'a> {
    fw: &'a Firmware,
}

impl Drop for KickGateGuard<'_> {
    fn drop(&mut self) { self.fw.kick_in_flight.fetch_sub(1, Ordering::Release); }
}

pub(crate) struct FwObj {
    handle: *mut shim::FwMemHandle,
    pub(crate) cpu: *mut u8,
    pub(crate) pages: KVec<u64>,
    pub(crate) gpu_va: u64,
    pub(crate) lower_va: u64,
    pub(crate) size: usize,
    pool: Option<Arc<FwPool>>,
    wc: bool,
    cached: Option<CachedFamily>,
    reuse_fence: u64,
    poisoned: bool,
}

// SAFETY: Firmware objects are device-lifetime coherent DMA allocations synchronized by owners.
unsafe impl Send for FwObj {}
// SAFETY: Concurrent access is partitioned by offset or ring ownership.
unsafe impl Sync for FwObj {}

impl FwObj {
    pub(crate) fn empty() -> Self {
        Self {
            handle: core::ptr::null_mut(), cpu: core::ptr::null_mut(), pages: KVec::new(),
            gpu_va: 0, lower_va: 0, size: 0, pool: None, wc: false, cached: None, reuse_fence: 0,
            poisoned: false,
        }
    }

    pub(crate) fn cached_qrec(&self) -> bool { self.cached == Some(CachedFamily::Qrec) }

    fn take_retained(&mut self, family: CachedFamily) -> RetainedFwObj {
        RetainedFwObj {
            handle: core::mem::take(&mut self.handle), cpu: core::mem::take(&mut self.cpu),
            pages: core::mem::take(&mut self.pages), family, reuse_fence: self.reuse_fence,
            poisoned: self.poisoned, order: 0, gpu_va: self.gpu_va, size: self.size,
        }
    }

    pub(crate) fn set_cached_return(&mut self, fence: u64, poisoned: bool) {
        self.poisoned |= poisoned;
        self.reuse_fence = if self.poisoned { u64::MAX } else { fence };
    }

    pub(crate) fn as_fw_buf(&self) -> FwBuf {
        FwBuf {
            cpu: self.cpu, pages_ptr: self.pages.as_ptr(), nr_pages: self.pages.len(),
            gpu_va: self.gpu_va, size: self.size,
        }
    }

    #[inline]
    pub(crate) fn pages_slice(&self, byte_off: usize, byte_len: usize) -> &[u64] {
        let start = byte_off >> crate::chip::PAGE_SHIFT;
        let count = (byte_len + PAGE_SIZE - 1) >> crate::chip::PAGE_SHIFT;
        let end = start.saturating_add(count).min(self.pages.len());
        if start >= end { &[] } else { &self.pages[start..end] }
    }

    fn clean_span(&self, off: usize, len: usize) -> Option<*mut u8> {
        if self.wc || self.cpu.is_null() || len == 0 || off.saturating_add(len) > self.size {
            return None;
        }
        // SAFETY: `off + len <= size`, inside the mapping.
        Some(unsafe { self.cpu.add(off) })
    }

    pub(crate) fn clean_all(&self) {
        if let Some(p) = self.clean_span(0, self.size) { shim::clean_range(p, self.size); }
    }

    pub(crate) fn clean_range(&self, off: usize, len: usize) {
        if let Some(p) = self.clean_span(off, len) { shim::clean_range(p, len); }
    }

    pub(crate) fn clean_range_nodsb(&self, off: usize, len: usize) {
        if let Some(p) = self.clean_span(off, len) { shim::clean_range_nodsb(p, len); }
    }

    #[inline]
    pub(crate) fn sync_for_cpu(&self, off: usize, len: usize) {
        if self.wc {
            shim::dsb_ld();
        } else if let Some(p) = self.clean_span(off, len) { shim::flush_inval_range(p, len); }
    }

    #[cfg(CONFIG_KUNIT = "y")]
    pub(crate) fn kunit_view(cpu: *mut u8, size: usize, wc: bool) -> Self {
        Self {
            handle: core::ptr::null_mut(), cpu, pages: KVec::new(), gpu_va: 0, lower_va: 0, size,
            pool: None, wc, cached: None, reuse_fence: 0, poisoned: false,
        }
    }

    #[cfg(CONFIG_KUNIT = "y")]
    pub(crate) fn kunit_cleans(&self, off: usize, len: usize) -> bool {
        self.clean_span(off, len).is_some()
    }
}

pub(crate) const WAIT_UTIL_MIN_BASE: u32 = 512;
pub(crate) const WAIT_UTIL_MIN_CAP: u32 = 896;

pub(crate) const fn top_cpu_util_min(max_non_top: u32, top: u32) -> u32 {
    if top == 0 || max_non_top == 0 || max_non_top >= top { return WAIT_UTIL_MIN_BASE; }
    if max_non_top < WAIT_UTIL_MIN_BASE {
        return if WAIT_UTIL_MIN_BASE < top { WAIT_UTIL_MIN_BASE } else { max_non_top + 1 };
    }
    let mid = max_non_top + (top - max_non_top) / 2;
    let capped = if mid > WAIT_UTIL_MIN_CAP { WAIT_UTIL_MIN_CAP } else { mid };
    if capped > max_non_top { capped } else { max_non_top + 1 }
}

pub(crate) const fn backlog_cpu_util_min(max_non_top: u32, top: u32) -> u32 {
    if top == 0 || max_non_top == 0 || max_non_top >= top {
        0
    } else { top_cpu_util_min(max_non_top, top) }
}

pub(crate) const fn fw_obj_wc_pte(gpu_accessible: bool) -> u64 {
    if gpu_accessible { PTE_GPU_FW_SHARED_RW } else { PTE_FW_SHARED_RW }
}

pub(crate) const FW_OBJ_WC_FW_CACHED_PTE: u64 = PTE_FW_CACHED_RW;

#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) enum CachedFamily {
    Context,
    Descriptor,
    Qrec,
}

pub(crate) const FW_CACHED_QREC_MAX: usize = 64;
pub(crate) const FW_CACHED_CTX_MAX: usize = 64;
pub(crate) const FW_CACHED_DESC_MAX_BYTES: usize = 24 * 1024 * 1024;
pub(crate) const FW_CACHED_MAX_OBJS: usize = 192;

#[derive(Default)]
pub(crate) struct FwCachedBudget {
    pub(crate) ctx_count: usize,
    pub(crate) qrec_count: usize,
    pub(crate) desc_bytes: usize,
    pub(crate) total_objs: usize,
    pub(crate) released: bool,
}

impl FwCachedBudget {
    pub(crate) fn can_reserve(&self, family: CachedFamily, size: usize) -> bool {
        if self.released || self.total_objs >= FW_CACHED_MAX_OBJS { return false; }
        match family {
            CachedFamily::Context => self.ctx_count < FW_CACHED_CTX_MAX,
            CachedFamily::Qrec => self.qrec_count < FW_CACHED_QREC_MAX,
            CachedFamily::Descriptor => self.desc_bytes
                .checked_add(size).is_some_and(|n| n <= FW_CACHED_DESC_MAX_BYTES),
        }
    }

    pub(crate) fn commit_reserve(&mut self, family: CachedFamily, size: usize) {
        self.total_objs += 1;
        match family {
            CachedFamily::Context => self.ctx_count += 1,
            CachedFamily::Qrec => self.qrec_count += 1,
            CachedFamily::Descriptor => self.desc_bytes += size,
        }
    }

    pub(crate) fn rollback_reserve(&mut self, family: CachedFamily, size: usize) {
        self.total_objs = self.total_objs.saturating_sub(1);
        match family {
            CachedFamily::Context => self.ctx_count = self.ctx_count.saturating_sub(1),
            CachedFamily::Qrec => self.qrec_count = self.qrec_count.saturating_sub(1),
            CachedFamily::Descriptor => self.desc_bytes = self.desc_bytes.saturating_sub(size),
        }
    }

    pub(crate) fn is_released(&self) -> bool { self.released }

    pub(crate) fn mark_released(&mut self) {
        self.ctx_count = 0;
        self.qrec_count = 0;
        self.desc_bytes = 0;
        self.total_objs = 0;
        self.released = true;
    }

    pub(crate) fn reset(&mut self) { self.released = false; }
}

const SKSM_CTX_SIZE: usize = 0xc000;
pub(crate) const SKSM_RENDER_QUEUE_SIZE: usize = 0x1c000;
const QREC_PREFIX: usize = 0x8000;
const _: () = assert!(MAX_QIDS as usize * 0xc0 <= QREC_PREFIX);

pub(crate) const fn render_queue_pte(spec: &ChipSpec, page: usize) -> u64 {
    if spec.has_flag(CHIP_F_DUAL_ASC) && !spec.is_m5_family() && page < QREC_PREFIX / PAGE_SIZE {
        PTE_FW_CACHED_RW
    } else { PTE_FW_SHARED_RW }
}

#[derive(Clone, Copy, Default)]
pub(crate) struct FwCachedStats {
    pub(crate) ctx_fresh: u64,
    pub(crate) ctx_reused: u64,
    pub(crate) ctx_uncached: u64,
    pub(crate) ctx_fence_pending: u64,
    pub(crate) ctx_poisoned: u64,
    pub(crate) desc_fresh: u64,
    pub(crate) desc_uncached: u64,
    pub(crate) ctx_retained: usize,
    pub(crate) desc_retained: usize,
    pub(crate) qrec_fresh: u64,
    pub(crate) qrec_reused: u64,
    pub(crate) qrec_uncached: u64,
    pub(crate) qrec_retained: usize,
}

impl FwCachedStats {
    pub(crate) fn allocated(&mut self, family: CachedFamily, cached: bool) {
        match (family, cached) {
            (CachedFamily::Context, true) => self.ctx_fresh += 1,
            (CachedFamily::Context, false) => self.ctx_uncached += 1,
            (CachedFamily::Descriptor, true) => self.desc_fresh += 1,
            (CachedFamily::Descriptor, false) => self.desc_uncached += 1,
            (CachedFamily::Qrec, true) => self.qrec_fresh += 1,
            (CachedFamily::Qrec, false) => self.qrec_uncached += 1,
        }
    }
}

pub(crate) struct RetainedFwObj {
    cpu: *mut u8,
    pages: KVec<u64>,
    family: CachedFamily,
    reuse_fence: u64,
    poisoned: bool,
    order: u64,
    handle: *mut shim::FwMemHandle,
    gpu_va: u64,
    size: usize,
}

#[cfg(CONFIG_KUNIT = "y")]
impl RetainedFwObj {
    pub(crate) fn kunit_entry(family: CachedFamily, fence: u64, poisoned: bool) -> Self {
        let size = if family == CachedFamily::Qrec {
            SKSM_RENDER_QUEUE_SIZE
        } else { SKSM_CTX_SIZE };
        let mut obj = FwObj::kunit_view(core::ptr::null_mut(), size, true);
        obj.set_cached_return(fence, poisoned);
        obj.take_retained(family)
    }

    pub(crate) fn kunit_fence(&self) -> u64 { self.reuse_fence }
}

// SAFETY: Ownership moves exclusively between the pool and a single live FwObj.
unsafe impl Send for RetainedFwObj {}
// SAFETY: Protected by `FwPool::inner`.
unsafe impl Sync for RetainedFwObj {}

impl Drop for FwObj {
    fn drop(&mut self) {
        if let Some(pool) = self.pool.take() {
            if self.lower_va != 0 && self.size != 0 {
                pool.uat.unmap_lower_fw_range(self.lower_va, self.size as u64);
            }
            if let Some(family) = self.cached.filter(|_| !self.handle.is_null()) {
                pool.retain_cached(self.take_retained(family));
                return;
            }
            pool.recycle(self.gpu_va, self.size);
        }
        if !self.handle.is_null() {
            shim::fw_free(self.handle);
            self.handle = core::ptr::null_mut();
            self.cpu = core::ptr::null_mut();
        }
    }
}

#[derive(Default)]
pub(crate) struct FwPoolInner {
    cursor_va: u64,
    free_list: KVec<(u64, usize)>,
    va_slots: usize,
    pub(crate) cached: FwCachedBudget,
    cached_retained: KVec<RetainedFwObj>,
    returns: u64,
    pub(crate) stats: FwCachedStats,
}

impl FwPoolInner {
    pub(crate) fn alloc_va(&mut self, size: usize) -> Result<u64> {
        if let Some(i) = self.free_list.iter().position(|&(_, sz)| sz == size) {
            return Ok(self.free_list.swap_remove(i).0);
        }
        let va = self.cursor_va;
        let next = va.checked_add(size as u64 + PAGE_SIZE as u64).ok_or(ENOSPC)?;
        let additional = self.va_slots + 1 - self.free_list.len();
        self.free_list.reserve(additional, GFP_KERNEL)?;
        self.va_slots += 1;
        self.cursor_va = next;
        Ok(va)
    }

    pub(crate) fn return_va(&mut self, va: u64, size: usize) {
        let _ = self.free_list.push_within_capacity((va, size));
    }

    pub(crate) fn release_cached(&mut self) -> KVec<RetainedFwObj> {
        self.cached.mark_released();
        self.stats = FwCachedStats::default();
        self.returns = 0;
        core::mem::take(&mut self.cached_retained)
    }

    pub(crate) fn reserve_cached(&mut self, family: CachedFamily, size: usize) -> bool {
        if !self.cached.can_reserve(family, size) { return false; }
        let need = self.cached.total_objs + 1;
        if self.cached_retained.capacity() < need {
            let extra = need - self.cached_retained.len();
            if self.cached_retained.reserve(extra, GFP_KERNEL).is_err() { return false; }
        }
        self.cached.commit_reserve(family, size);
        true
    }

    pub(crate) fn retain(&mut self, mut obj: RetainedFwObj) {
        self.returns += 1;
        obj.order = self.returns;
        match obj.family {
            CachedFamily::Context => {
                self.stats.ctx_retained += 1;
                self.stats.ctx_poisoned += u64::from(obj.poisoned);
            }
            CachedFamily::Descriptor => self.stats.desc_retained += 1,
            CachedFamily::Qrec => self.stats.qrec_retained += 1,
        }
        let _ = self.cached_retained.push_within_capacity(obj);
    }

    pub(crate) fn take_ctx(&mut self, witnessed: u64) -> Option<RetainedFwObj> {
        if self.cached.is_released() { return None; }
        let mut pending = false;
        let mut oldest = None;
        for (pos, e) in self.cached_retained.iter().enumerate() {
            if e.family != CachedFamily::Context || e.poisoned || e.size != SKSM_CTX_SIZE {
                continue;
            }
            if e.reuse_fence > witnessed {
                pending = true;
            } else if oldest.is_none_or(|(_, order)| e.order < order) {
                oldest = Some((pos, e.order));
            }
        }
        let Some((pos, _)) = oldest else {
            self.stats.ctx_fence_pending += u64::from(pending);
            return None;
        };
        let entry = self.cached_retained.remove(pos).ok()?;
        self.stats.ctx_retained -= 1;
        self.stats.ctx_reused += 1;
        Some(entry)
    }

    pub(crate) fn take_qrec(&mut self, witnessed: u64, released: u64) -> Option<RetainedFwObj> {
        if self.cached.is_released() { return None; }
        let pos = self.cached_retained.iter().position(|e| {
            e.family == CachedFamily::Qrec && e.size == SKSM_RENDER_QUEUE_SIZE
                && !e.poisoned && witnessed >= e.reuse_fence && released > e.reuse_fence
        })?;
        let entry = self.cached_retained.remove(pos).ok()?;
        self.stats.qrec_retained -= 1;
        self.stats.qrec_reused += 1;
        Some(entry)
    }
}

struct CachedPoolView(Arc<FwPool>);

impl kernel::debugfs::Writer for CachedPoolView {
    fn write(&self, f: &mut kernel::fmt::Formatter<'_>) -> kernel::fmt::Result {
        let s = self.0.inner.lock().stats;
        for (k, v) in [
            ("ctx_fresh", s.ctx_fresh), ("ctx_reused", s.ctx_reused),
            ("ctx_uncached", s.ctx_uncached), ("ctx_fence_pending", s.ctx_fence_pending),
            ("ctx_poisoned", s.ctx_poisoned), ("ctx_retained", s.ctx_retained as u64),
            ("desc_fresh", s.desc_fresh), ("desc_uncached", s.desc_uncached),
            ("desc_retained", s.desc_retained as u64), ("qrec_fresh", s.qrec_fresh),
            ("qrec_reused", s.qrec_reused), ("qrec_uncached", s.qrec_uncached),
            ("qrec_retained", s.qrec_retained as u64),
        ] {
            writeln!(f, "{}={}", k, v)?;
        }
        Ok(())
    }
}

#[pin_data(PinnedDrop)]
pub(crate) struct FwPool {
    dev: *mut bindings::device,
    spec: &'static ChipSpec,
    uat: Arc<Uat>,
    #[pin]
    inner: Mutex<FwPoolInner>,
}

#[pinned_drop]
impl PinnedDrop for FwPool {
    fn drop(self: Pin<&mut Self>) { self.release_cached(); }
}

// SAFETY: Pool allocations are serialized by `inner` Mutex.
unsafe impl Send for FwPool {}
// SAFETY: Pool allocations are serialized by `inner` Mutex.
unsafe impl Sync for FwPool {}

impl FwPool {
    fn new(
        dev: *mut bindings::device, spec: &'static ChipSpec, uat: Arc<Uat>,
    ) -> Result<Arc<Self>> {
        let start = spec.fw_host_va_base + 0x0010_0000;
        Arc::pin_init(
            pin_init!(Self {
                dev, spec, uat,
                inner <- new_mutex!(FwPoolInner {
                    cursor_va: start, ..Default::default()
                }),
            }),
            GFP_KERNEL,
        )
    }

    fn recycle(&self, gpu_va: u64, size: usize) {
        if size == 0 { return; }
        let rel_va = gpu_va.wrapping_sub(self.spec.ttb1_base);
        self.uat.unmap_kernel_fw_range(rel_va, size as u64);
        /* TTB1 firmware PTEs are global (nG=0): mirror and globally invalidate TLBs
         * BEFORE freeing backing DMA pages or reusing the TTB1 VA in `free_list`. */
        self.uat.sync_and_mirror();
        shim::tlbi_vmalle1os();
        self.inner.lock().return_va(gpu_va, size);
    }

    fn reuse(self: &Arc<Self>, e: RetainedFwObj) -> FwObj {
        // SAFETY: The object is exclusively ours after its family's reuse checks.
        // Its WC mapping stayed live. Clear every page outside the lock.
        unsafe { core::ptr::write_bytes(e.cpu, 0, e.size) };
        shim::dsb_sy();
        FwObj {
            handle: e.handle, cpu: e.cpu, pages: e.pages, gpu_va: e.gpu_va, lower_va: 0,
            size: e.size, pool: Some(self.clone()), wc: true, cached: Some(e.family),
            reuse_fence: 0, poisoned: false,
        }
    }

    fn retain_cached(&self, obj: RetainedFwObj) {
        let late_drop = {
            let mut g = self.inner.lock();
            if g.cached.is_released() {
                Some(obj)
            } else {
                g.retain(obj);
                None
            }
        };
        if let Some(obj) = late_drop {
            self.recycle(obj.gpu_va, obj.size);
            if !obj.handle.is_null() { shim::fw_free(obj.handle); }
        }
    }

    pub(crate) fn release_cached(&self) {
        let retained = self.inner.lock().release_cached();
        if retained.is_empty() { return; }
        for obj in &retained {
            if obj.size != 0 {
                let rel_va = obj.gpu_va.wrapping_sub(self.spec.ttb1_base);
                self.uat.unmap_kernel_fw_range(rel_va, obj.size as u64);
            }
        }
        self.uat.sync_and_mirror();
        shim::tlbi_vmalle1os();
        {
            let mut g = self.inner.lock();
            for obj in &retained { g.return_va(obj.gpu_va, obj.size); }
        }
        for obj in retained {
            if !obj.handle.is_null() { shim::fw_free(obj.handle); }
        }
    }

    pub(crate) fn all_cached_retained(&self) -> bool {
        let g = self.inner.lock();
        g.cached.total_objs == g.cached_retained.len()
    }

    pub(crate) fn reset_cached_released(&self) { self.inner.lock().cached.reset(); }

    pub(crate) fn try_reserve_cached(&self, family: CachedFamily, req_size: usize) -> bool {
        let size = (req_size + PAGE_SIZE - 1) & !(PAGE_SIZE - 1);
        self.inner.lock().reserve_cached(family, size)
    }

    pub(crate) fn unreserve_cached(&self, family: CachedFamily, req_size: usize) {
        let size = (req_size + PAGE_SIZE - 1) & !(PAGE_SIZE - 1);
        self.inner.lock().cached.rollback_reserve(family, size);
    }

    pub(crate) fn alloc_raw(
        self: &Arc<Self>, req_size: usize, pte_attrs: u64, sync: bool,
    ) -> Result<FwObj> {
        self.alloc_raw_inner(req_size, false, None, sync, |u, r, p| {
            u.map_kernel_fw_pages(r, p, pte_attrs)
        })
    }

    pub(crate) fn alloc_raw_wc(
        self: &Arc<Self>, req_size: usize, pte_attrs: u64, sync: bool,
    ) -> Result<FwObj> {
        self.alloc_raw_inner(req_size, true, None, sync, |u, r, p| {
            u.map_kernel_fw_pages(r, p, pte_attrs)
        })
    }

    pub(crate) fn alloc_raw_with(
        self: &Arc<Self>, req_size: usize, wc: bool, sync: bool,
        attr_for: impl FnMut(usize) -> u64,
    ) -> Result<FwObj> {
        self.alloc_raw_inner(req_size, wc, None, sync, |u, r, p| {
            u.map_kernel_fw_pages_with(r, p, attr_for)
        })
    }

    pub(crate) fn alloc_raw_wc_with(
        self: &Arc<Self>, req_size: usize, family: CachedFamily, sync: bool,
        attr_for: impl FnMut(usize) -> u64,
    ) -> Result<FwObj> {
        self.alloc_raw_inner(req_size, true, Some(family), sync, |u, r, p| {
            u.map_kernel_fw_pages_with(r, p, attr_for)
        })
    }

    pub(crate) fn alloc_raw_wb_with(
        self: &Arc<Self>, req_size: usize, family: CachedFamily, sync: bool,
        attr_for: impl FnMut(usize) -> u64,
    ) -> Result<FwObj> {
        self.alloc_raw_inner(req_size, false, Some(family), sync, |u, r, p| {
            u.map_kernel_fw_pages_with(r, p, attr_for)
        })
    }

    fn alloc_raw_inner(
        self: &Arc<Self>, req_size: usize, wc: bool, cached: Option<CachedFamily>, sync: bool,
        map: impl FnOnce(&Uat, u64, &[u64]) -> Result,
    ) -> Result<FwObj> {
        let size = (req_size + PAGE_SIZE - 1) & !(PAGE_SIZE - 1);
        if size == 0 { return Err(EINVAL); }
        let alloc = if wc { shim::fw_alloc_wc } else { shim::fw_alloc };
        let (cpu, pages, handle) = alloc(self.dev, size).ok_or(ENOMEM)?;
        let gpu_va = self.inner.lock().alloc_va(size).inspect_err(|_| shim::fw_free(handle))?;
        let rel_va = gpu_va.wrapping_sub(self.spec.ttb1_base);
        if let Err(e) = map(&self.uat, rel_va, &pages) {
            self.inner.lock().return_va(gpu_va, size);
            shim::fw_free(handle);
            return Err(e);
        }
        if sync { self.uat.sync_and_mirror(); }
        Ok(FwObj {
            handle, cpu, pages, gpu_va, lower_va: 0, size,
            pool: Some(self.clone()), wc, cached, reuse_fence: 0, poisoned: false,
        })
    }

    pub(crate) fn alloc(self: &Arc<Self>, req_size: usize, pte_attrs: u64) -> Result<FwObj> {
        self.alloc_raw(req_size, pte_attrs, true)
    }

    pub(crate) fn alloc_nosync(self: &Arc<Self>, req_size: usize, pte_attrs: u64) -> Result<FwObj> {
        self.alloc_raw(req_size, pte_attrs, false)
    }

    pub(crate) fn map_pages(&self, pages: &[u64], pte_attrs: u64) -> Result<u64> {
        let size = pages.len().checked_mul(PAGE_SIZE).ok_or(EINVAL)?;
        if size == 0 { return Err(EINVAL); }
        let gpu_va = {
            let mut g = self.inner.lock();
            let va = g.cursor_va;
            g.cursor_va = va + (size as u64) + (PAGE_SIZE as u64); /* 16 KiB guard page */
            va
        };
        let base_rel = gpu_va.wrapping_sub(self.spec.ttb1_base);
        for (i, &pa) in pages.iter().enumerate() {
            let rel = base_rel + (i as u64) * (PAGE_SIZE as u64);
            if let Err(e) = self.uat.map_kernel_fw_range(rel, pa, PAGE_SIZE as u64, pte_attrs) {
                if i > 0 {
                    self.uat.unmap_kernel_fw_range(base_rel, (i as u64) * (PAGE_SIZE as u64));
                    self.uat.sync_and_mirror();
                }
                return Err(e);
            }
        }
        self.uat.sync_and_mirror();
        Ok(gpu_va)
    }
}

struct RtkitCookie {
    fw: *const Firmware,
    is_secondary: bool,
}

const CLASSIC_PSTATE_SELECTORS: [usize; 3] = [0x8c, 0x90, 0x9c];
const CLASSIC_FLOOR_SELECTOR: u32 = 100;
const G17P_RECOVERY_PHASE_OFF: usize = 0x340 + 0x4900;
const M5_RECOVERY_PHASE_OFF: usize = 0x340 + 0x4ae0;
const CLASSIC_RECOVERY_PHASE_OFF: usize = 0x18000 + 0x5190;

#[inline]
const fn sksm_recovery_phase_off(spec: &ChipSpec) -> usize {
    if spec.is_m5_family() {
        M5_RECOVERY_PHASE_OFF
    } else {
        G17P_RECOVERY_PHASE_OFF
    }
}
pub(crate) const SYNCOBJ_WAIT_HINT_SHORT_MS: u32 = 8;
pub(crate) const SYNCOBJ_WAIT_HINT_LONG_MS: u32 = 20;
pub(crate) const ACTIVE_SLOT_WORDS: usize = (MAX_QIDS as usize).div_ceil(64);

/// Lock-free atomic bitmask tracking active/in-flight slots in `Firmware::slots`.
pub(crate) struct ActiveSlotMask {
    words: [AtomicU64; ACTIVE_SLOT_WORDS],
}

/// Snapshot of [`ActiveSlotMask`] for iterating active slot indices without full-table scans.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct ActiveSlotSnap {
    words: [u64; ACTIVE_SLOT_WORDS],
}

/// Ascending iterator over set slot indices in an [`ActiveSlotSnap`].
pub(crate) struct ActiveSlotIter {
    words: [u64; ACTIVE_SLOT_WORDS],
    word_idx: usize,
}

impl ActiveSlotMask {
    pub(crate) const fn new() -> Self {
        Self {
            words: [const { AtomicU64::new(0) }; ACTIVE_SLOT_WORDS],
        }
    }

    #[inline]
    pub(crate) fn set(&self, slot: u32) {
        let idx = slot as usize;
        if idx < MAX_QIDS as usize {
            self.words[idx / 64].fetch_or(1u64 << (idx % 64), Ordering::SeqCst);
        }
    }

    #[inline]
    pub(crate) fn clear(&self, slot: u32) {
        let idx = slot as usize;
        if idx < MAX_QIDS as usize {
            self.words[idx / 64].fetch_and(!(1u64 << (idx % 64)), Ordering::SeqCst);
        }
    }

    #[cfg(CONFIG_KUNIT)]
    #[inline]
    pub(crate) fn is_empty(&self) -> bool {
        self.words.iter().all(|w| w.load(Ordering::Acquire) == 0)
    }

    #[inline]
    pub(crate) fn snapshot(&self) -> ActiveSlotSnap {
        let mut words = [0u64; ACTIVE_SLOT_WORDS];
        for (dst, src) in words.iter_mut().zip(self.words.iter()) {
            *dst = src.load(Ordering::Acquire);
        }
        ActiveSlotSnap { words }
    }

    #[inline]
    pub(crate) fn snapshot_without_u128(&self, skip_mask: u128) -> ActiveSlotSnap {
        let mut snap = self.snapshot();
        if ACTIVE_SLOT_WORDS > 0 {
            snap.words[0] &= !(skip_mask as u64);
        }
        if ACTIVE_SLOT_WORDS > 1 {
            snap.words[1] &= !((skip_mask >> 64) as u64);
        }
        snap
    }
}

impl ActiveSlotSnap {
    #[inline]
    pub(crate) fn is_empty(&self) -> bool {
        self.words.iter().all(|&w| w == 0)
    }

    #[inline]
    pub(crate) fn iter(self) -> ActiveSlotIter {
        ActiveSlotIter {
            words: self.words,
            word_idx: 0,
        }
    }
}

impl Iterator for ActiveSlotIter {
    type Item = usize;

    #[inline]
    fn next(&mut self) -> Option<usize> {
        while self.word_idx < ACTIVE_SLOT_WORDS {
            let w = self.words[self.word_idx];
            if w != 0 {
                let bit = w.trailing_zeros() as usize;
                self.words[self.word_idx] = w & (w - 1);
                let idx = self.word_idx * 64 + bit;
                if idx < MAX_QIDS as usize {
                    return Some(idx);
                }
            }
            self.word_idx += 1;
        }
        None
    }
}

/// Whether an SKSM chip defers `EP_FIRMWARE`/`EP_DOORBELL` start until after `EP_CRASHLOG`
/// log buffer publication (required on T8142/J813/J704).
#[inline]
pub(crate) const fn sksm_j813_defer_eps(spec: &ChipSpec) -> bool {
    spec.is_j813_forms()
}

/// Boot stage at which an SKSM chip clears `SGX_G17_GATING_CTRL` (`0x6` -> `0`), matching
/// `drm/asahi` (`g17/mod.rs` `boot_m5` / `M5Preparation` / `boot`):
/// - `PostAsc`: right after both ASCs start (T8142 / J813 / J704).
/// - `PostInit`: before InitData publication (T6050 via `prepare_m5_firmware`, T8140 via
///   `fabric_bridge`).
/// - `None`: untouched (T6040 / T6041 and Classic).
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub(crate) enum SksmGatingClear {
    None,
    PostAsc,
    PostInit,
}

#[inline]
pub(crate) const fn sksm_gating_clear_stage(spec: &ChipSpec) -> SksmGatingClear {
    if spec.is_j813_forms() {
        SksmGatingClear::PostAsc
    } else if spec.has_flag(CHIP_F_M5_FW_PREP | CHIP_F_FABRIC_BRIDGE) {
        SksmGatingClear::PostInit
    } else {
        SksmGatingClear::None
    }
}

/// Region C offset of the SKSM power-assert tally, matching `drm/asahi`
/// (`COMMON26_GRAPH.power_assert_tally = 0x0e75`, M5 `POWER_ASSERT_TALLY = 0x1c99`,
/// v26b123 `0x0e55`, and G17P `0x0e51`).
#[inline]
pub(crate) const fn sksm_power_assert_tally_off_for(spec: &ChipSpec) -> usize {
    if spec.is_j813_forms() {
        0x0e75
    } else if spec.is_m5_family() {
        0x1c99
    } else if spec.is_sksm_v26b123() {
        v26::V26B123_REGION_C_POWER_ASSERT_TALLY_OFF
    } else {
        0x0e51
    }
}

/// Wait-hint validity horizon in milliseconds: always short-horizon (`8 ms`) on
/// submit, extended to `20 ms` while sustained feeder or GPU-bound work is active.
#[inline]
pub(crate) const fn syncobj_wait_hint_ms(feed_wanted: bool, feed_bound: bool) -> u32 {
    if feed_wanted || feed_bound {
        SYNCOBJ_WAIT_HINT_LONG_MS
    } else {
        SYNCOBJ_WAIT_HINT_SHORT_MS
    }
}

fw_work_cb! {
    report_wedged_work_cb => |fw| fw.report_wedged();
    progress_watchdog_cb => |fw| fw.check_progress();
    classic_recovery_work_cb => |fw| fw.run_classic_recovery();
    classic_reclaim_work_cb => |fw| {
        if !fw.is_classic_recovering() { fw.reclaim_quarantined_classic(); }
    };
    event_pass_work_cb => |fw| if fw.is_healthy() { fw.drain_events_hardirq(); };
    sksm_event_work_cb => |fw| {
        fw.post_channel_error_acks();
        fw.run_sksm_tvb_grow();
        fw.reclaim_quarantined_sksm();
    };
    channel_ack_work_cb => |fw| { fw.post_channel_error_acks(); fw.reclaim_quarantined_sksm(); };
    classic_scrub_work_cb => |fw| fw.run_classic_scrub();
    classic_waiter_work_cb => |fw| fw.classic_wake_next_waiter();
    classic_power_work_cb => |fw| fw.classic_power_service(false);
    m5_gating_idle_work_cb => |fw| fw.run_m5_gating_idle();
    m5_thermal_work_cb => |fw| fw.run_m5_thermal_tick();
    sksm_idle_shrink_work_cb => |fw| fw.run_sksm_idle_shrink();
    sksm_scrub_work_cb => |fw| fw.run_sksm_scrub();
    feed_work_cb => |fw| fw.run_feed_work();
}

const M5_BUNDLE_POLICY_OFF: usize = 0x5380;
const M5_REGION_C_POWER_BUDGET: usize = 0x88;
const M5_POLICY_LIMITER_MASK: usize = 0x44;
const M5_POLICY_LIMITER_LIMIT: usize = 0x48;
const M5_POLICY_GPU_POWER: usize = 0xad4;
const M5_LIMITER_EMERGENCY: u32 = 0x4;
const M5_LIMITER_FLOOR: u32 = 100;
const M5_THERMAL_PERIOD_MS: u32 = 1000;
const M5_THERMAL_IDLE_NS: u64 = 2_000_000_000;
const M5_FAN_STEP_RPM: u32 = 100;

fn m5_hotspot_temp_mc() -> Option<i32> {
    const DIE_ZONES: [&CStr; 8] = [
        c"smc-Tg08", c"smc-Tg12", c"smc-Tg0O", c"smc-Tg0X", c"smc-Tg29", c"smc-Tg2P", c"smc-Tg1U",
        c"smc-Tg43",
    ];
    shim::zone_temp(c"smc-TCMb").or_else(|| shim::zone_temp(c"macsmc_soc_die")).or_else(|| {
            DIE_ZONES.iter().filter_map(|z| shim::zone_temp(z)).max().map(|t| t + 6_000)
        })
}

struct M5ThermalState {
    max_mw: u32,
    budget_mw: u32,
    unpublished: bool,
    active: bool,
    ceiling_mw: i64,
    integral_mw: i64,
    converged_mw: i64,
    prev_temp_mc: Option<i32>,
    last_step_ns: u64,
    target_offset_mc: i32,
    target_offset_ns: u64,
    was_clamped: bool,
    fans_active: bool,
}

impl M5ThermalState {
    const FLOOR_MW: i64 = 10_000;
    const CEILING_MIN_MW: i64 = 40_000;
    const STEP_MW: i64 = 250;
    const KP: i64 = 1500;
    const KI: i64 = 50;
    const KF: i64 = 2000;
    const ENGAGE_BELOW_MC: i32 = 4_000;
    const RELEASE_HYST_MC: i32 = 3_000;
    const CLAMP_STEP_MC: i32 = 1_000;
    const CLAMP_MAX_MC: i32 = 6_000;
    const CLAMP_RECOVER_NS: u64 = 600_000_000_000;
    const FAN_START_BELOW_MC: i32 = 8_000;
    const FAN_MAX_ABOVE_MC: i32 = 2_000;
    const FAN_RELEASE_HYST_MC: i32 = 3_000;

    const fn new() -> Self {
        Self {
            max_mw: 0, budget_mw: 0, unpublished: false, active: false, ceiling_mw: 0,
            integral_mw: 0, converged_mw: 0, prev_temp_mc: None, last_step_ns: 0,
            target_offset_mc: 0, target_offset_ns: 0, was_clamped: false, fans_active: false,
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn step(
        &mut self, target_mc: Option<i32>, live_budget_mw: u32, fallback_max_mw: u32, power_mw: u32,
        clamped: bool, cap_mw: u32, temp_mc: Option<i32>, idle: bool, now_ns: u64,
    ) -> (Option<u32>, Option<u32>) {
        let Some(base_target_mc) = (!idle).then_some(target_mc).flatten() else {
            self.last_step_ns = now_ns;
            self.was_clamped = false;
            self.active = false;
            self.prev_temp_mc = None;
            let pub_budget = if self.max_mw != 0 {
                if live_budget_mw != self.budget_mw { self.unpublished = true; }
                (self.budget_mw != self.max_mw || self.unpublished).then(|| {
                    self.budget_mw = self.max_mw;
                    self.unpublished = false;
                    self.max_mw
                })
            } else { None };
            let fan_req = self.fans_active.then_some(0);
            return (pub_budget, fan_req);
        };
        if self.max_mw == 0 {
            let init_max = if i64::from(live_budget_mw) >= Self::FLOOR_MW {
                live_budget_mw
            } else if i64::from(fallback_max_mw) >= Self::FLOOR_MW { fallback_max_mw } else { 0 };
            if init_max != 0 {
                self.max_mw = init_max;
                self.budget_mw = init_max;
            }
        } else if live_budget_mw != self.budget_mw { self.unpublished = true; }
        let dt_ms = if self.last_step_ns == 0 {
            1000
        } else { (now_ns.saturating_sub(self.last_step_ns) / 1_000_000).clamp(100, 5000) as i64 };
        self.last_step_ns = now_ns;
        let target_floor_mc = base_target_mc.saturating_sub(Self::CLAMP_MAX_MC);
        let fan_start_mc = base_target_mc.saturating_sub(Self::FAN_START_BELOW_MC);
        let fan_max_mc = base_target_mc.saturating_add(Self::FAN_MAX_ABOVE_MC);
        let fan_release_mc = fan_start_mc.saturating_sub(Self::FAN_RELEASE_HYST_MC);
        let fan_req = match temp_mc {
            Some(temp) if temp >= fan_start_mc => {
                let span = (fan_max_mc - fan_start_mc).max(1);
                let permille = ((temp - fan_start_mc) * 1000 / span).clamp(1, 1000) as u32;
                Some(permille)
            }
            Some(temp) if self.fans_active && temp < fan_release_mc => Some(0),
            None if self.fans_active => Some(0),
            _ => None,
        };
        let max_off = (base_target_mc - target_floor_mc).max(0);
        if clamped && !self.was_clamped && self.active {
            self.target_offset_mc = (self.target_offset_mc + Self::CLAMP_STEP_MC).min(max_off);
            self.target_offset_ns = now_ns;
        } else if !clamped && self.target_offset_mc > 0
            && now_ns.saturating_sub(self.target_offset_ns) >= Self::CLAMP_RECOVER_NS {
            self.target_offset_mc = (self.target_offset_mc - Self::CLAMP_STEP_MC).max(0);
            self.target_offset_ns = now_ns;
        } else { self.target_offset_mc = self.target_offset_mc.min(max_off); }
        self.was_clamped = clamped;
        if self.max_mw == 0 {
            self.active = false;
            self.prev_temp_mc = None;
            return (None, fan_req);
        }
        let maximum = i64::from(self.max_mw);
        let desired = match temp_mc {
            None => {
                self.active = false;
                self.prev_temp_mc = None;
                maximum
            }
            Some(temp) => {
                let prev = self.prev_temp_mc.replace(temp).unwrap_or(temp);
                let target = (base_target_mc - self.target_offset_mc).max(target_floor_mc);
                let error_mc = i64::from(target - temp);
                let rise_mc_per_s = i64::from((temp - prev).max(0)) * 1000 / dt_ms;
                let prop = Self::KP * error_mc / 1000;
                let ff = Self::KF * rise_mc_per_s / 1000;
                if !self.active && temp >= target - Self::ENGAGE_BELOW_MC {
                    self.active = true;
                    self.ceiling_mw = i64::from(power_mw).max(Self::CEILING_MIN_MW)
                        .clamp(Self::FLOOR_MW, maximum);
                    self.integral_mw = if self.converged_mw != 0 {
                        self.converged_mw.min(self.ceiling_mw)
                    } else { self.ceiling_mw * 3 / 5 };
                }
                if self.active && clamped {
                    i64::from(self.budget_mw)
                } else if self.active {
                    let floor = Self::FLOOR_MW.min(self.ceiling_mw);
                    let cand = self.integral_mw + Self::KI * error_mc * dt_ms / 1_000_000;
                    let out = prop + cand - ff;
                    let out = if out > self.ceiling_mw {
                        self.integral_mw = self.ceiling_mw - prop + ff;
                        self.ceiling_mw
                    } else if out < floor {
                        self.integral_mw = floor - prop + ff;
                        floor
                    } else {
                        self.integral_mw = cand;
                        self.converged_mw = cand;
                        out
                    };
                    if out >= self.ceiling_mw
                        && temp < target - Self::ENGAGE_BELOW_MC - Self::RELEASE_HYST_MC {
                        self.active = false;
                        maximum
                    } else { out }
                } else { maximum }
            }
        };
        let cap = if cap_mw != 0 { i64::from(cap_mw).max(Self::STEP_MW) } else { maximum };
        let capped = desired.min(cap);
        let target_mw = if capped >= maximum {
            maximum as u32
        } else { (capped - capped % Self::STEP_MW) as u32 };
        let pub_budget = (target_mw != self.budget_mw || self.unpublished).then(|| {
            self.budget_mw = target_mw;
            self.unpublished = false;
            target_mw
        });
        (pub_budget, fan_req)
    }
}

pub(crate) struct FeedDetector {
    max_refill_ticks: u64,
    min_run_ticks: u64,
    turnaround_busy_sum_ticks: u64,
    last_end: AtomicU64,
    context_end: [AtomicU64; 16],
    context_run_start: [AtomicU64; 16],
    overlap_until: AtomicU64,
    idle: AtomicU64,
    busy: AtomicU64,
    streak: AtomicU32,
    until: AtomicU64,
    bound_until: AtomicU64,
    active: AtomicBool,
    pending: AtomicBool,
    stopping: AtomicBool,
}

impl FeedDetector {
    const MAX_REFILL_PER_SEC: u64 = 500;
    const FEED_MIN_RUN_PER_SEC: u64 = 125;
    const EWMA_WINDOW: u64 = 8;
    const STREAK_ON: u32 = 8;
    const STREAK_MAX: u32 = 64;
    const FEED_LINGER_NS: u64 = 8_000_000;
    const BOUND_LINGER_NS: u64 = 20_000_000;
    const TURNAROUND_MAX_PASS_PER_SEC: u64 = 250;
    const TURNAROUND_ENTER_DIV: u64 = 16;
    const TURNAROUND_HOLD_DIV: u64 = Self::TURNAROUND_ENTER_DIV * 3;
    const OVERLAP_CONCURRENT_DIV: u64 = 4;

    const fn new_inner(counter_hz: u64, min_run_ticks: u64) -> Self {
        Self {
            max_refill_ticks: counter_hz / Self::MAX_REFILL_PER_SEC, min_run_ticks,
            turnaround_busy_sum_ticks: (counter_hz / Self::TURNAROUND_MAX_PASS_PER_SEC)
                * Self::EWMA_WINDOW,
            last_end: AtomicU64::new(0),
            context_end: [const { AtomicU64::new(0) }; 16],
            context_run_start: [const { AtomicU64::new(0) }; 16],
            overlap_until: AtomicU64::new(0),
            idle: AtomicU64::new(0),
            busy: AtomicU64::new(0),
            streak: AtomicU32::new(0),
            until: AtomicU64::new(0),
            bound_until: AtomicU64::new(0),
            active: AtomicBool::new(false),
            pending: AtomicBool::new(false),
            stopping: AtomicBool::new(false),
        }
    }

    #[cfg(CONFIG_KUNIT)]
    pub(crate) const fn new(counter_hz: u64) -> Self { Self::new_inner(counter_hz, 0) }

    pub(crate) const fn new_gated(counter_hz: u64) -> Self {
        Self::new_inner(counter_hz, counter_hz / Self::FEED_MIN_RUN_PER_SEC)
    }

    fn decay_add(sum: &AtomicU64, add: u64) -> u64 {
        let mut next = 0;
        let _ = sum.try_update(Ordering::AcqRel, Ordering::Acquire, |value| {
            next = value - value / Self::EWMA_WINDOW + add;
            Some(next)
        });
        next
    }

    pub(crate) fn note(&self, context: u32, start: u64, end: u64, now_ns: u64) {
        if start == 0 || end <= start || self.max_refill_ticks == 0 { return; }
        let slot = (context as usize) & 15;
        let global_prev = self.last_end.fetch_max(end, Ordering::AcqRel);
        let ctx_prev = self.context_end[slot].fetch_max(end, Ordering::AcqRel);
        let ctx_paced = ctx_prev == 0 || start >= ctx_prev.saturating_add(self.max_refill_ticks);
        let run_start = if ctx_paced {
            self.context_run_start[slot].store(start, Ordering::Release);
            start
        } else {
            let prev_start = self.context_run_start[slot].load(Ordering::Acquire);
            if prev_start == 0 || start < prev_start {
                self.context_run_start[slot].store(start, Ordering::Release);
                start
            } else { prev_start }
        };
        let paced = global_prev == 0
            || (start >= global_prev && start - global_prev >= self.max_refill_ticks);
        let pass = end - start;
        let overlap = if global_prev > ctx_prev && start < global_prev {
            end.min(global_prev) - start
        } else { 0 };
        if overlap.saturating_mul(Self::OVERLAP_CONCURRENT_DIV) >= pass {
            self.overlap_until
                .fetch_max(now_ns.saturating_add(Self::FEED_LINGER_NS), Ordering::AcqRel);
        }
        let prev = if start < global_prev && now_ns < self.overlap_until.load(Ordering::Acquire) {
            ctx_prev
        } else { global_prev };
        let (idle, busy) = if prev == 0 {
            (0, pass)
        } else if start >= prev {
            let gap = start - prev;
            if gap < self.max_refill_ticks { (gap, pass) } else { (0, pass) }
        } else if end > prev { (0, end - prev) } else { (0, 0) };
        let (idle_sum, busy_sum) = if idle == 0 && busy == 0 {
            (self.idle.load(Ordering::Acquire), self.busy.load(Ordering::Acquire))
        } else { (Self::decay_add(&self.idle, idle), Self::decay_add(&self.busy, busy)) };
        let streak = if paced {
            self.streak.store(0, Ordering::Release);
            0
        } else {
            match self.streak.try_update(Ordering::AcqRel, Ordering::Acquire, |value| {
                Some((value + 1).min(Self::STREAK_MAX))
            }) {
                Ok(value) => value + 1,
                Err(_) => 0,
            }
        };
        if streak < Self::STREAK_ON { return; }
        let refill_bound = idle_sum.saturating_mul(4) >= busy_sum;
        let turnaround_div = if self.active.load(Ordering::Acquire) {
            Self::TURNAROUND_HOLD_DIV
        } else { Self::TURNAROUND_ENTER_DIV };
        let turnaround_exposed = busy_sum <= self.turnaround_busy_sum_ticks
            && idle_sum.saturating_mul(turnaround_div) >= busy_sum;
        if refill_bound || turnaround_exposed {
            if end.saturating_sub(run_start) >= self.min_run_ticks {
                self.until.fetch_max(now_ns.saturating_add(Self::FEED_LINGER_NS), Ordering::AcqRel);
                if !self.active.swap(true, Ordering::AcqRel) {
                    self.pending.store(true, Ordering::Release);
                }
            }
        } else {
            self.bound_until
                .fetch_max(now_ns.saturating_add(Self::BOUND_LINGER_NS), Ordering::AcqRel);
        }
    }

    #[inline]
    pub(crate) fn wanted(&self, now_ns: u64) -> bool {
        !self.stopping.load(Ordering::Acquire) && now_ns < self.until.load(Ordering::Acquire)
    }

    #[inline]
    pub(crate) fn bound(&self, now_ns: u64) -> bool {
        !self.stopping.load(Ordering::Acquire) && now_ns < self.bound_until.load(Ordering::Acquire)
    }

    #[inline]
    pub(crate) fn gpu_bound(&self, now_ns: u64) -> bool {
        self.bound(now_ns) && !self.wanted(now_ns)
    }

    #[inline]
    pub(crate) fn take_pending(&self) -> bool { self.pending.swap(false, Ordering::AcqRel) }

    pub(crate) fn begin_shutdown(&self) { self.stopping.store(true, Ordering::Release); }
}

extern "C" fn rtkit_crashed_cb(cookie: *mut c_void, _crashlog: *const c_void, _size: usize) {
    if cookie.is_null() { return; }
    // SAFETY: `cookie` is a heap-allocated `RtkitCookie` valid until `apple_rtkit_free`.
    let c = unsafe { &*(cookie as *const RtkitCookie) };
    // SAFETY: `fw` outlives `apple_rtkit_free`.
    let fw = unsafe { &*c.fw };
    fw.crashed.store(1, Ordering::Release);
    fw.fault_count.fetch_add(1, Ordering::Relaxed);
    if fw.healthy.load(Ordering::Acquire) {
        fw.fail_stop("Aurora GPU firmware crashed; aborting in-flight fences");
    } else {
        if let Some(dev) = fw.dev() {
            dev_err!(dev, "Aurora GPU firmware crashed; aborting in-flight fences\n");
        }
        fw.abort_all_slots(EIO);
    }
}

extern "C" fn rtkit_recv_early_cb(cookie: *mut c_void, ep: u8, msg: u64) -> bool {
    if cookie.is_null() { return false; }
    // SAFETY: `cookie` is live while RTKit callbacks are registered.
    let c = unsafe { &*(cookie as *const RtkitCookie) };
    // SAFETY: `fw` outlives `apple_rtkit_free`.
    let fw = unsafe { &*c.fw };
    fw.handle_msg_irq(c.is_secondary, ep, msg)
}

extern "C" fn rtkit_recv_cb(cookie: *mut c_void, ep: u8, msg: u64) {
    if cookie.is_null() { return; }
    // SAFETY: `cookie` is live while RTKit callbacks are registered.
    let c = unsafe { &*(cookie as *const RtkitCookie) };
    // SAFETY: `fw` outlives `apple_rtkit_free`.
    let fw = unsafe { &*c.fw };
    let _ = fw.handle_msg_irq(c.is_secondary, ep, msg);
}

pub(crate) const MAX_RTKIT_SHMEM_BYTES: usize = 64 << 20;

pub(crate) const fn rtkit_shmem_aligned_size(raw: usize) -> Option<usize> {
    if raw == 0 || raw > MAX_RTKIT_SHMEM_BYTES { return None; }
    match raw.checked_add(PAGE_SIZE - 1) {
        Some(s) => Some(s & !(PAGE_SIZE - 1)),
        None => None,
    }
}

extern "C" fn rtkit_shmem_setup_cb(
    cookie: *mut c_void, bfr: *mut bindings::apple_rtkit_shmem,
) -> core::ffi::c_int {
    if cookie.is_null() || bfr.is_null() { return EINVAL.to_errno(); }
    // SAFETY: RTKit passes the cookie it was registered with, live until `apple_rtkit_free`.
    let c = unsafe { &*(cookie as *const RtkitCookie) };
    // SAFETY: `fw` outlives `apple_rtkit_free`.
    let fw = unsafe { &*c.fw };
    // SAFETY: RTKit passes a buffer descriptor it owns, exclusively for this call.
    let b = unsafe { &mut *bfr };

    if b.size == 0 { return EINVAL.to_errno(); }

    if b.iova != 0 {
        if b.iova >= 0x8_0000_0000 && b.iova < 0x1000_0000_0000 && b.size <= 0x10_0000 {
            let mapped = shim::memremap(b.iova, b.size, false);
            if !mapped.is_null() { b.iomem = mapped.cast::<c_void>(); }
        }
        b.is_mapped = true;
        fw.shmem_ready.store(1, Ordering::Release);
        return 0;
    }

    let Some(size) = rtkit_shmem_aligned_size(b.size) else { return EINVAL.to_errno(); };
    let Some((cpu, dma)) = shim::dma_alloc(fw.raw_dev, size) else { return ENOMEM.to_errno(); };
    let Ok(va) = fw.reserve_rtkit_iova(size) else {
        shim::dma_free(fw.raw_dev, size, cpu, dma);
        return ENOMEM.to_errno();
    };
    let rel = va.wrapping_sub(fw.spec.ttb1_base);
    if let Err(e) = fw.uat.map_kernel_fw_range(rel, dma, size as u64, PTE_FW_SHARED_RW) {
        shim::dma_free(fw.raw_dev, size, cpu, dma);
        return e.to_errno();
    }
    fw.uat.sync_and_mirror();

    b.iova = va & FW_ADDR_LOW44_MASK;
    b.buffer = cpu.cast::<c_void>();
    b.private = dma as usize as *mut c_void;
    b.is_mapped = false;
    fw.shmem_ready.store(1, Ordering::Release);
    0
}

extern "C" fn rtkit_shmem_destroy_cb(cookie: *mut c_void, bfr: *mut bindings::apple_rtkit_shmem) {
    if cookie.is_null() || bfr.is_null() { return; }
    // SAFETY: RTKit passes the cookie it was registered with, live until `apple_rtkit_free`.
    let c = unsafe { &*(cookie as *const RtkitCookie) };
    // SAFETY: `fw` outlives `apple_rtkit_free`.
    let fw = unsafe { &*c.fw };
    // SAFETY: RTKit passes a buffer descriptor it owns, exclusively for this call.
    let b = unsafe { &mut *bfr };
    if b.is_mapped && !b.iomem.is_null() {
        shim::mem_unmap(b.iomem.cast::<u8>(), false);
        b.iomem = core::ptr::null_mut();
        b.is_mapped = false;
    } else if !b.is_mapped && !b.buffer.is_null() {
        if let Some(size) = rtkit_shmem_aligned_size(b.size) {
            let va = b.iova | (fw.spec.ttb1_base & !FW_ADDR_LOW44_MASK);
            let rel = va.wrapping_sub(fw.spec.ttb1_base);
            fw.uat.unmap_kernel_fw_range(rel, size as u64);
            fw.uat.sync_and_mirror();
            let dma = b.private as usize as u64;
            shim::dma_free(fw.raw_dev, size, b.buffer.cast::<u8>(), dma);
        }
        b.buffer = core::ptr::null_mut();
        b.private = core::ptr::null_mut();
    }
}

const fn rtkit_ops(flags: u32) -> bindings::apple_rtkit_ops {
    bindings::apple_rtkit_ops {
        flags,
        syslog_is_debug: None,
        crashed: Some(rtkit_crashed_cb),
        recv_message: Some(rtkit_recv_cb),
        recv_message_timed: None,
        recv_message_early: Some(rtkit_recv_early_cb),
        shmem_setup: Some(rtkit_shmem_setup_cb),
        shmem_setup_ep: None,
        shmem_destroy: Some(rtkit_shmem_destroy_cb),
        protocol_version: 12,
    }
}

/* Classic 27.2: NO APPLE_RTKIT_RECV_EARLY_RAW (proven on M4 mini + M3 Pro!) */
static CLASSIC_RTKIT_OPS: bindings::apple_rtkit_ops =
    rtkit_ops(bindings::APPLE_RTKIT_COPROC_PLACES_BUFFERS);
static SKSM_RTKIT_OPS: bindings::apple_rtkit_ops = rtkit_ops(
    bindings::APPLE_RTKIT_COPROC_PLACES_BUFFERS | bindings::APPLE_RTKIT_RECV_EARLY_RAW,
);

const COMP_RECORDS: usize = 0x800;
const COMP_RECORD_BYTES: usize = 0x40;
const COMP_TIME_MASK: u64 = 0x003f_ffff_ffff_ffff;

struct CompScan {
    next: usize,
    seen: KVec<u64>,
    unfinished: [Option<usize>; COMP_UNFINISHED],
    resynced_at: u64,
}

const COMP_UNFINISHED: usize = 8;

impl CompScan {
    const fn empty() -> Self {
        Self { next: 0, seen: KVec::new(), unfinished: [None; COMP_UNFINISHED], resynced_at: 0 }
    }

    fn read_again(&mut self, at: usize) {
        if self.unfinished.contains(&Some(at)) { return; }
        self.unfinished.rotate_right(1);
        self.unfinished[0] = Some(at);
    }
}

pub(crate) fn m5_history_slot(
    counter: u64, frequency: u64, period: u64, count: u64,
) -> Option<usize> {
    if frequency == 0 || period == 0 || count == 0 || count > 256 { return None; }
    let ticks = crate::qos::firmware_time(counter, frequency);
    let idx = (ticks % period) / 25_000;
    (idx < count).then_some(idx as usize)
}

pub(crate) const fn sksm_ring_ptes(spec: &ChipSpec) -> (u64, u64) {
    if spec.is_sksm_v26b123() {
        (PTE_FW_SHARED_RW, PTE_GPU_FW_SHARED_RW)
    } else if spec.is_m5_family() {
        (PTE_FW_CACHED_RW, PTE_GPU_FW_SHARED_RW)
    } else { (PTE_FW_CACHED_RW, PTE_FW_CACHED_RW) }
}

struct V26Buffers {
    views: [FwObj; 5],
    fw_area: FwObj,
    aux: FwObj,
    aon: FwObj,
    policy: FwObj,
    power_state: FwObj,
    power_cfg: FwObj,
    hwdata: FwObj,
}

struct OwnedInitData {
    _root: FwObj,
    _region_a: FwObj,
    _fwctl: FwObj,
    _log_buf: FwObj,
    _bundle: FwObj,
    _priv_cluster: FwObj,
    _hwdata_b: Option<FwObj>,
    _policy: Option<FwObj>,
    _qos: Option<FwObj>,
    _zero_page: Option<FwObj>,
    _compute_sched: Option<FwObj>,
    _pb_desc: Option<FwObj>,
    _page_pool_desc: Option<FwObj>,
    _comp_ring0: Option<FwObj>,
    _comp_ring1: Option<FwObj>,
    _lower_uma: Option<FwObj>,
    _lower_param: Option<FwObj>,
    _v26: Option<([FwObj; 6], [FwObj; 5])>,
    data: InitData,
}

struct ClassicTxState {
    prod: [u32; 12],
    reserved: [u32; 12],
    devctl_prod: u32,
}

struct SksmTxState {
    work_prod: [u32; 12],
    work_reserved: [u32; 12],
    work_states: [*mut FwRingState; 12],
    work_rings: [*mut SksmWorkSlot; 12],
    devctl_prod: u32,
    devctl_posted: u64,
    control_released: u64,
}

/// # Safety
/// The caller has observed the producer and issued a load barrier. It owns the
/// 8-byte aligned slot at `rec` and the aligned WC consumer word until publication.
#[inline]
pub(crate) unsafe fn take_event(
    rec: *const FwEventRecord, consumer: *mut u32, cons: &mut u32, classic: bool,
    enqueue: impl FnOnce(TvbGrowReq) -> bool,
) -> Option<(u32, [u32; 17])> {
    let next = cons.wrapping_add(1) & 0xff;
    if classic {
        *cons = next;
        // SAFETY: the caller owns this slot until the batch completes. Keep Classic's
        // four payload loads for stamps and restarts, and its full dump otherwise.
        let tag = u32::from_le(unsafe { core::ptr::read_volatile(&raw const (*rec).tag) });
        let mut words = [0; 17];
        let count = match tag {
            abi::EVENT_TAG_STAMP | abi::EVENT_TAG_RESTART => 4,
            _ => words.len(),
        };
        for (i, word) in words[..count].iter_mut().enumerate() {
            // SAFETY: `i` is within the published record.
            *word = u32::from_le(unsafe { core::ptr::read_volatile(&raw const (*rec).words[i]) });
        }
        return Some((tag, words));
    }

    let mut raw = [0u32; 18];
    for (i, pair) in raw.chunks_exact_mut(2).enumerate() {
        // SAFETY: nine aligned loads cover the 0x48-byte record before publication.
        let value = u64::from_le(unsafe { rec.cast::<u64>().add(i).read_volatile() });
        pair[0] = value as u32;
        pair[1] = (value >> 32) as u32;
    }
    let [tag, words @ ..] = raw;
    if tag == abi::EVENT_TAG_TVB_GROW {
        let [w0, w1, w2, w3, w4, w5, ..] = words;
        if !enqueue(TvbGrowReq {
            token: 0, vm_slot: w0 as i32, buffer_slot: w1, counter: w2, subpipe: w3,
            halt_count: u64::from(w4) | (u64::from(w5) << 32),
        }) { return None; }
    }
    *cons = next;
    shim::dsb_ld();
    // SAFETY: the caller is the sole consumer under event_lock.
    unsafe { core::ptr::write_volatile(consumer, cons.to_le()) };
    shim::dsb_sy();
    Some((tag, words))
}

pub(crate) fn devctl_try_advance(prod: u32, cons: u32, posted: u64) -> Result<(u32, u64)> {
    let next = prod.wrapping_add(1) & 0xff;
    if next == cons & 0xff { return Err(EBUSY); }
    Ok((next, posted + 1))
}

pub(crate) fn devctl_witnessed(prod: u32, cons: u32, posted: u64) -> u64 {
    let pending = u64::from(prod.wrapping_sub(cons) & 0xff);
    posted.saturating_sub(pending)
}

pub(crate) fn devctl_fence(posted: u64) -> u64 { posted + 1 }

struct QidPool {
    bitmap: [u64; 2], /* 128 QIDs: [0..32) and [64..96) render TA/FS pairs, [32..64) compute */
}

pub(crate) fn restart_blamed_qid(stamp: u32) -> i32 {
    if stamp < MAX_QIDS { stamp as i32 } else { -1 }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum M5Blame {
    Render(u32),
    Compute,
    Idle,
    Unowned,
}

pub(crate) fn m5_restart_blame(
    blamed_qid: i32, candidates: impl IntoIterator<Item = (u32, u32, u32, usize)>,
) -> M5Blame {
    let Ok(blamed) = u32::try_from(blamed_qid) else { return M5Blame::Unowned; };
    let Some((_, aux, asid, in_flight)) = candidates.into_iter()
        .find(|&(qid, aux, _, _)| qid == blamed || aux == blamed)
    else { return M5Blame::Unowned; };
    if aux == u32::MAX {
        M5Blame::Compute
    } else if in_flight == 0 { M5Blame::Idle } else { M5Blame::Render(asid) }
}

struct SlotEntry {
    slot: Arc<StampSlot>,
    m5_compute: bool,
    user_stamp_cpu: usize,
    asid: u32,
    aux_qid: u32,
    reg_gen: u64,
    watch: Option<ProgressWatch>,
    tiling_seen: u32,
    head: HeadWatch,
}

#[derive(Clone, Copy, Default)]
pub(crate) struct HeadWatch {
    since: u64,
    pub(crate) next_expiry: u64,
    pub(crate) origin: u64,
    pub(crate) replayed: bool,
    pub(crate) shared: u8,
    pub(crate) deferrals: u8,
    pub(crate) excused: u32,
    pub(crate) execution: u8,
}

impl HeadWatch {
    pub(crate) fn account(&self) -> crate::fence::WatchAccount {
        crate::fence::WatchAccount {
            origin: self.origin, shared: self.shared, deferrals: self.deferrals,
            excused: self.excused, execution: self.execution,
        }
    }
}

pub(crate) fn sksm_head_watch(
    since: u64, carried: Option<crate::fence::WatchAccount>, poll_ns: u64,
) -> HeadWatch {
    let mut head = HeadWatch {
        since, next_expiry: since.saturating_add(poll_ns), origin: since, ..HeadWatch::default()
    };
    if let Some(a) = carried {
        head.origin = a.origin;
        head.replayed = true;
        head.shared = a.shared;
        head.deferrals = a.deferrals;
        head.excused = a.excused;
        head.execution = a.execution;
    }
    head
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Renewal {
    Allowance,
    Execution,
    Replayed,
    Shared,
    Excused,
    Deferred,
    Waiting,
}

pub(crate) fn sksm_renewal(
    head: &mut HeadWatch, at_head_ms: u64, allowance_ms: u32, long: bool, shared: bool,
    blocker: Option<bool>,
) -> Option<Renewal> {
    if core::mem::take(&mut head.replayed) { return Some(Renewal::Replayed); }
    if at_head_ms < u64::from(allowance_ms) {
        if allowance_ms > SKSM_DEFAULT_ALLOWANCE_MS {
            head.shared = (head.shared + 1).min(SKSM_SHARED_RENEWALS);
        }
        return Some(Renewal::Allowance);
    }
    if long && head.execution < SKSM_EXECUTION_RENEWALS {
        head.execution += 1;
        return Some(Renewal::Execution);
    }
    if shared && head.shared < SKSM_SHARED_RENEWALS {
        head.shared += 1;
        return Some(Renewal::Shared);
    }
    match blocker {
        None => None,
        Some(true) if head.excused < SKSM_EXCUSE_LIMIT => {
            head.excused += 1;
            Some(Renewal::Excused)
        }
        Some(_) if head.deferrals < SKSM_MAX_RENEWALS => {
            head.deferrals += 1;
            Some(Renewal::Deferred)
        }
        Some(_) => Some(Renewal::Waiting),
    }
}

struct G17pVerdict {
    guilty: u64,
    before: u64,
}

#[derive(Clone, Copy)]
enum Blame {
    Guilty(u32),
    Collateral(u32),
    Running(Progress),
    None,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Progress {
    pub(crate) suspects: u64,
    pub(crate) guilty: u64,
    pub(crate) failed: u64,
}

pub(crate) fn progress_verdict(
    running: impl IntoIterator<Item = (u32, bool, bool)>,
) -> Option<Progress> {
    let mut v = Progress { suspects: 0, guilty: 0, failed: 0 };
    for (asid, repeated, failed) in running {
        let bit = 1u64 << (asid & 63);
        v.suspects |= bit;
        if repeated { v.guilty |= bit; }
        if failed { v.failed |= bit; }
    }
    if v.failed != 0 { v.guilty = v.failed; }
    (v.suspects != 0).then_some(v)
}

pub(crate) fn g17p_progress_verdict(
    running: impl IntoIterator<Item = (u32, u64, bool, bool)>,
) -> Option<Progress> {
    let mut v = Progress { suspects: 0, guilty: 0, failed: 0 };
    let mut repeated = 0u64;
    let mut first: Option<(u64, u32)> = None;
    for (asid, start, rep, failed) in running {
        let bit = 1u64 << (asid & 63);
        v.suspects |= bit;
        if rep { repeated |= bit; }
        if failed { v.failed |= bit; }
        if first.is_none_or(|(s, _)| start < s) { first = Some((start, asid)); }
    }
    v.guilty = if v.failed != 0 {
        v.failed
    } else { first.map_or(0, |(_, asid)| repeated & (1u64 << (asid & 63))) };
    (v.suspects != 0).then_some(v)
}

#[derive(Clone, Copy, Default)]
struct RetireFacts {
    newest: u64,
    newest_at: u64,
    retired_at: u64,
}

enum SksmHead {
    Idle,
    Next(u64),
    TimedOut(SksmTimeout),
}

struct SksmTimeout {
    asid: u32,
    ev: u32,
    render: bool,
    kill_ctx: Option<Arc<crate::queue::SksmContext>>,
    at_head_ms: u64,
    allowance_ms: u32,
    shared: u8,
    deferrals: u8,
    excused: u32,
    failed_commands: usize,
}

const SKSM_WATCHDOG_KILL: u64 = 1 << 63;

const SKSM_POLL_MS: u32 = 2000;
const SKSM_DEFAULT_ALLOWANCE_MS: u32 = SKSM_POLL_MS;
const SKSM_ALLOWANCE_MAX_MS: u32 = 30_000;
const SKSM_SHARED_RENEWALS: u8 = 14;
const SKSM_EXECUTION_RENEWALS: u8 = 4;
const SKSM_LIVENESS_NS: u64 = 5_000_000_000;
const SKSM_MAX_RENEWALS: u8 = 8;

pub(crate) const fn sksm_allowance_ms(requested_ms: u32) -> u32 {
    let ms = if requested_ms < SKSM_ALLOWANCE_MAX_MS {
        requested_ms
    } else { SKSM_ALLOWANCE_MAX_MS };
    if ms > SKSM_DEFAULT_ALLOWANCE_MS { ms } else { SKSM_DEFAULT_ALLOWANCE_MS }
}

const SKSM_EXCUSE_LIMIT: u32 = SKSM_ALLOWANCE_MAX_MS.div_ceil(SKSM_POLL_MS);

#[derive(Clone)]
pub(crate) struct ProgressWatch {
    pub(crate) timeout_ms: u32,
    pub(crate) tiling_stamp_cpu: usize,
    pub(crate) unit: u32,
    pub(crate) sksm: Option<SksmWatch>,
}

#[derive(Clone)]
pub(crate) struct SksmWatch {
    pub(crate) render: bool,
    pub(crate) kill_ctx: Option<Arc<crate::queue::SksmContext>>,
}

struct KilledCookies {
    ring: [u64; 64],
    head: usize,
}

const STATS_RECORD_BYTES: usize = 18 * 4;
const STATS_RECORDS: u32 = 256;
const STATS_RING_FROM_STATE: usize = 0xafac0 - 0x280;

const PSTATE_UNAVAILABLE: u32 = 0;
pub(crate) const PSTATE_VALID: u32 = 1;
pub(crate) const PSTATE_STALE: u32 = 2;
pub(crate) const PSTATE_GATED: u32 = 1 << 10;
const STATS_NO_CUTOFF: u32 = u32::MAX;

struct FwPstate {
    view: AtomicU32,
    powered: AtomicBool,
    cutoff: [AtomicU32; 2],
}

impl FwPstate {
    const fn new() -> Self {
        Self {
            view: AtomicU32::new(PSTATE_UNAVAILABLE << 8), powered: AtomicBool::new(true),
            cutoff: [const { AtomicU32::new(STATS_NO_CUTOFF) }; 2],
        }
    }

    fn update(&self, f: impl Fn(u32) -> u32) {
        let mut v = self.view.load(Ordering::Acquire);
        while let Err(now) =
            self.view.compare_exchange_weak(v, f(v), Ordering::AcqRel, Ordering::Acquire) {
            v = now;
        }
    }

    fn end_epoch(&self, gated: bool) {
        self.update(|v| {
            let status = (v >> 8) & 3;
            let status = if status == PSTATE_UNAVAILABLE { status } else { PSTATE_STALE };
            (v & 0xff) | (status << 8) | if gated { PSTATE_GATED } else { 0 }
        });
    }
}

pub(crate) fn pstate_report(words: [u32; 3], max_pstate: u32) -> Option<Option<u32>> {
    let [tag, state, check] = words;
    (tag == 0x1b).then_some((state == check && state != 0 && state <= max_pstate).then_some(state))
}

pub(crate) fn state_frequency(mhz: &[u32], view: u32) -> Option<(Option<u64>, u64)> {
    let max = u64::from(*mhz.iter().max().filter(|&&m| m != 0)?) * 1_000_000;
    let (status, state) = if view & PSTATE_GATED != 0 {
        (PSTATE_VALID, 0)
    } else { ((view >> 8) & 3, view & 0xff) };
    let hz = mhz.get(state as usize).filter(|&&m| m != 0).map_or(0, |&m| u64::from(m) * 1_000_000);
    Some(((status == PSTATE_VALID && (hz != 0 || state == 0)).then_some(hz), max))
}

#[pin_data(PinnedDrop)]
pub(crate) struct Firmware {
    raw_dev: *mut bindings::device,
    spec: &'static ChipSpec,
    profile: &'static AbiProfile,
    uat: Arc<Uat>,
    ledger: Arc<crate::gem::Ledger>,
    #[pin]
    _cached_pool: kernel::debugfs::File<CachedPoolView>,
    pool: Arc<FwPool>,
    _sgx: IoRegion,
    _asc: IoRegion,
    sgx_phys: u64,
    sgx_base: *mut u8,
    sgx_size: u64,
    asc_base: *mut u8,
    asc_size: u64,
    mbox_pri: *mut AppleMbox,
    mbox_sec: *mut AppleMbox,

    rtk_pri: AtomicU64,
    rtk_sec: AtomicU64,
    rtk_users: AtomicU32,
    cookie_pri: AtomicU64,
    cookie_sec: AtomicU64,
    rtkit_iova_cursor: AtomicU64,

    event_state_ptr: AtomicU64,
    event_ring_ptr: AtomicU64,
    sec_event_state_ptr: AtomicU64,
    sec_event_ring_ptr: AtomicU64,
    trace_state_ptr: AtomicU64,
    sec_trace_state_ptr: AtomicU64,
    stats_state_ptr: AtomicU64,
    sec_stats_state_ptr: AtomicU64,
    stats_draining: AtomicBool,
    last_report_drain_ns: AtomicU64,
    state_mhz: Option<&'static [u32]>,
    pstate: FwPstate,
    priv_cpu_ptr: AtomicU64,
    priv_gpu_va: AtomicU64,
    classic_sched_ctx_va: AtomicU64,
    sksm_zero_cpu: AtomicU64,
    sksm_csched_va: AtomicU64,
    sksm_qos: Arc<SksmQos>,
    sksm_pp_cpu: AtomicU64,
    sksm_pb_cpu: AtomicU64,
    sksm_bundle_cpu: AtomicU64,
    sksm_policy_cpu: AtomicU64,
    m5_status_cfg_cpu: AtomicU64,
    m5_hist_seq: AtomicU32,
    m5_hist_gen: AtomicU32,
    m5_hist_period: AtomicU64,
    m5_hist_count: AtomicU64,
    #[pin]
    clpc_ctx: SpinLockIrq<Option<Arc<shim::ClpcGuard>>>,
    #[pin]
    clpc_set_lock: Mutex<()>,
    clpc_raw: AtomicU64,
    clpc_poking: AtomicU32,
    /// Lock order: `event_lock -> pmp_floor_busy -> slots -> StampSlot::inner`.
    #[pin]
    pmp_floor_busy: SpinLockIrq<bool>,
    feed: FeedDetector,
    feed_qos: AtomicU64,
    feed_work: AtomicU64,
    rx_util_applied: AtomicI32,
    wait_util_min: u32,
    backlog_util_min: u32,
    backlog_pool: Arc<shim::BacklogPool>,
    sgx_2104: AtomicU32,
    sgx_210c: AtomicU32,
    sksm_compute_active: AtomicBool,
    m5_gating_held: AtomicBool,

    shmem_ready: AtomicI32,
    crashed: AtomicI32,
    init_acked: AtomicBool,
    power_on_done: AtomicBool,
    healthy: AtomicBool,
    shutdown_done: AtomicBool,
    halted: AtomicBool,
    fault_count: AtomicU64,
    fw_event_log_budget: AtomicU32,
    fw_event_log_last_tick: AtomicU64,
    reset_gen: AtomicU64,
    classic_recovery_work: AtomicU64,
    classic_reclaim_work: AtomicU64,
    #[pin]
    classic_power: SpinLockIrq<ClassicPower>,
    classic_power_work: AtomicU64,
    classic_scrub_work: AtomicU64,
    classic_waiter_work: AtomicU64,
    classic_power_steady: AtomicU64,
    classic_globals_cpu: AtomicU64,
    power_epoch: Instant<Monotonic>,
    classic_recovery_active: AtomicBool,
    progress_watchdog: AtomicU64,
    wedged_work: AtomicU64,
    kick_in_flight: AtomicU32,
    classic_last_fault_info: AtomicU64,
    classic_last_fault_addr: AtomicU64,
    classic_last_blamed_qid: AtomicI32,
    classic_last_blamed_gen: AtomicU64,
    classic_last_fault_gen: AtomicU64,
    slot_reg_gen: AtomicU64,
    sksm_rt_worker: AtomicU64,
    sksm_event_work: AtomicU64,
    sksm_parked: AtomicBool,
    event_pass_work: AtomicU64,
    sksm_shrink_work: AtomicU64,
    sksm_scrub_work: AtomicU64,
    channel_ack_work: AtomicU64,
    m5_idle_work: AtomicU64,
    m5_last_busy: AtomicU64,
    m5_thermal_work: AtomicU64,
    m5_thermal_armed: AtomicBool,
    m5_thermal_active: AtomicBool,
    m5_thermal_last_activity_ns: AtomicU64,
    #[pin]
    m5_thermal: Mutex<M5ThermalState>,
    render_release_pending: AtomicBool,
    sksm_pb_token: AtomicU64,
    sksm_pblock_cpu: [AtomicU64; MAX_QIDS as usize],
    sksm_queue_va: [AtomicU64; MAX_QIDS as usize],

    #[pin]
    init_store: Mutex<Option<OwnedInitData>>,
    #[pin]
    wedge_target: Mutex<Option<ARef<crate::driver::AuroraDrmDevice>>>,
    #[pin]
    classic_boot_graph: Mutex<Option<FwObj>>,
    #[pin]
    classic_base_bound: Mutex<ScsBinding>,
    #[pin]
    classic_comp_pipes: Mutex<[Option<KBox<ClassicCompPipe>>; CLASSIC_COMP_MAX_PIPES]>,
    #[pin]
    classic_render_pipes: Mutex<ClassicRenderPipePool>,
    #[pin]
    quarantined_classic_comp: Mutex<[Option<ClassicCompQuarantine>; CLASSIC_COMP_MAX_PIPES]>,
    #[pin]
    quarantined_classic_render: Mutex<[Option<ClassicRenderQuarantine>; CLASSIC_RENDER_MAX_PAIRS]>,
    classic_quarantine_waiting: QuarantineWaiting,
    #[pin]
    classic_engine_track: SpinLockIrq<ClassicEngineTrack>,
    #[pin]
    classic_scs_bound: Mutex<[ScsBinding; crate::vm::CLASSIC_SCS_UNITS]>,
    progress: shim::Progress,
    #[pin]
    mesh_admission: Mutex<Admission<Job>>,
    mesh_busy: AtomicBool,
    #[pin]
    sksm_comp_graphs: Mutex<IdlePool<KBox<crate::queue::SksmComputeGraph>, SKSM_COMP_GRAPH_SLOTS>>,
    #[pin]
    killed_sched_pages: Mutex<KilledSchedPages>,
    #[pin]
    sksm_render_graphs: Mutex<SksmRenderGraphPool>,
    #[pin]
    quarantined_sksm_comp:
        Mutex<[Option<KBox<crate::queue::SksmComputeGraph>>; SKSM_COMP_GRAPH_SLOTS]>,
    #[pin]
    quarantined_sksm_render:
        Mutex<[Option<KBox<crate::queue::SksmRenderGraph>>; SKSM_RENDER_GRAPH_SLOTS]>,
    sksm_quarantine_waiting: QuarantineWaiting,
    #[pin]
    held_kills: Mutex<KVec<HeldKill>>,
    kill_beside_at: AtomicU64,
    sksm_queues: AtomicU32,
    #[pin]
    render_sibling_owners: Mutex<KVec<crate::queue::SiblingOwner>>,
    #[pin]
    g17p_comp_pool_owners: Mutex<KVec<crate::queue::SiblingOwner>>,
    #[pin]
    sksm_target_arena: Mutex<VaArena>,
    #[pin]
    m5_pool_arena: Mutex<VaArena>,
    #[pin]
    sksm_render_pool_arena: Mutex<VaArena>,
    #[pin]
    sksm_tvb_queue: SpinLockIrq<TvbGrowQueue>,
    #[pin]
    classic_tx: Mutex<ClassicTxState>,
    classic_draws: AtomicU64,
    classic_computes: AtomicU64,
    classic_initbm_live: Arc<AtomicU32>,
    #[pin]
    sksm_tx: Mutex<SksmTxState>,
    #[pin]
    qids: SpinLockIrq<QidPool>,
    qid_ts: [AtomicU64; MAX_QIDS as usize],
    #[pin]
    killed_cookies: SpinLockIrq<KilledCookies>,
    #[pin]
    channel_acks: SpinLockIrq<ChannelAcks>,
    #[pin]
    channel_ack_post: Mutex<()>,
    event7_logged: AtomicBool,
    #[pin]
    slots: SpinLockIrq<[Option<SlotEntry>; MAX_QIDS as usize]>,
    active_slots: ActiveSlotMask,
    #[pin]
    event_lock: SpinLockIrq<()>,
    comp_records_cpu: AtomicU64,
    /// Taken before `slots`.
    #[pin]
    comp_scan: SpinLockIrq<CompScan>,
    open_files: AtomicU32,
    #[pin]
    stage_a: Mutex<crate::sleep::StageAController>,
    #[pin]
    stage_a_sram: Mutex<Option<crate::sleep::SramSnapshot>>,
    stage_a_commit: AtomicU64,
    stage_a_saved_ps: AtomicU32,
    sleep_paused: AtomicBool,
    sleep_epoch: AtomicU64,
    hib_state: AtomicU8,
}

pub(crate) struct ClientOpenGuard(Arc<Firmware>);

impl Drop for ClientOpenGuard {
    fn drop(&mut self) { self.0.open_files.fetch_sub(1, Ordering::AcqRel); }
}

// SAFETY: All interior pointers are synchronized by atomics, leaf SpinLockIrq, or Mutex.
unsafe impl Send for Firmware {}
// SAFETY: Concurrent access is strictly synchronized.
unsafe impl Sync for Firmware {}

struct RtkGuard<'a> {
    fw: &'a Firmware,
    ptr: *mut bindings::apple_rtkit,
}

impl Drop for RtkGuard<'_> {
    fn drop(&mut self) { self.fw.rtk_users.fetch_sub(1, Ordering::Release); }
}

fn empty_init_data(
    profile: &'static AbiProfile, root: &FwObj, region_a: &FwObj, fwctl: &FwObj, log_buf: &FwObj,
    bundle: &FwObj, priv_cluster: &FwObj,
) -> InitData {
    InitData {
        profile, root: root.as_fw_buf(), region_a: region_a.as_fw_buf(), fwctl: fwctl.as_fw_buf(),
        log_buf: log_buf.as_fw_buf(), bundle: bundle.as_fw_buf(),
        priv_cluster: priv_cluster.as_fw_buf(), hwdata_b: FwBuf::empty(), policy: FwBuf::empty(),
        qos: FwBuf::empty(), zero_page: FwBuf::empty(), pb_desc: FwBuf::empty(),
        page_pool_desc: FwBuf::empty(), comp_ring0: FwBuf::empty(), comp_ring1: FwBuf::empty(),
        lower_uma: FwBuf::empty(), lower_param: FwBuf::empty(),
        pri_ctrl_state: core::ptr::null_mut(), sec_ctrl_state: core::ptr::null_mut(),
        pri_devctl_ring: core::ptr::null_mut(), sec_devctl_ring: core::ptr::null_mut(),
        event_state: core::ptr::null_mut(), event_ring: core::ptr::null_mut(),
        sec_event_state: core::ptr::null_mut(), sec_event_ring: core::ptr::null_mut(),
        work_states: [core::ptr::null_mut(); 12], work_rings: [core::ptr::null_mut(); 12],
        ready_ctrl_word: core::ptr::null_mut(), pri_devctl_prod: 0,
    }
}

impl Firmware {
    #[inline(always)]
    fn dev(&self) -> Option<&kernel::device::Device> {
        (!self.raw_dev.is_null()).then(|| {
            // SAFETY: `raw_dev` is live for `Firmware` lifetime.
            unsafe { kernel::device::Device::from_raw(self.raw_dev) }
        })
    }

    #[inline(always)]
    fn unpause_sleep(&self) {
        self.sleep_paused.store(false, Ordering::Release);
        self.progress.notify();
        self.classic_wake_all_waiters();
    }

    fn pri_ctrl_state(&self) -> *mut FwRingState {
        self.init_store.lock().as_ref().map_or(core::ptr::null_mut(), |o| o.data.pri_ctrl_state)
    }

    #[inline(always)]
    fn sgx_rmw32(&self, off: usize, clear: u32, set: u32, readback: bool) {
        if self.sgx_base.is_null() || self.sgx_size < (off + 4) as u64 { return; }
        // SAFETY: bounds checked above.
        unsafe {
            let p = self.sgx_base.add(off).cast::<u32>();
            let v = core::ptr::read_volatile(p);
            core::ptr::write_volatile(p, (v & !clear) | set);
            if readback { let _ = core::ptr::read_volatile(p); }
        }
    }

    fn publish_init_ptrs(&self, d: &InitData) {
        store_ptr(&self.event_state_ptr, d.event_state);
        store_ptr(&self.event_ring_ptr, d.event_ring);
        store_ptr(&self.sec_event_state_ptr, d.sec_event_state);
        store_ptr(&self.sec_event_ring_ptr, d.sec_event_ring);
        store_ptr(&self.priv_cpu_ptr, d.priv_cluster.cpu);
        self.priv_gpu_va.store(d.priv_cluster.gpu_va, Ordering::Release);
    }

    fn poll_boot(&self, iters: u32, us: i64, mut done: impl FnMut() -> bool) -> Result {
        for _ in 0..iters {
            if self.crashed.load(Ordering::Acquire) != 0 { return Err(EIO); }
            if done() { return Ok(()); }
            fsleep(Delta::from_micros(us));
        }
        Err(if self.crashed.load(Ordering::Acquire) != 0 { EIO } else { ETIMEDOUT })
    }

    fn acquire_rtk_pri(&self) -> Option<RtkGuard<'_>> {
        self.rtk_users.fetch_add(1, Ordering::AcqRel);
        /* Pair with `Firmware::shutdown()` clearing `rtk_pri` before reading `rtk_users`. */
        core::sync::atomic::fence(Ordering::SeqCst);
        let ptr = self.rtk_pri.load(Ordering::Acquire) as *mut bindings::apple_rtkit;
        if ptr.is_null() {
            self.rtk_users.fetch_sub(1, Ordering::Release);
            return None;
        }
        Some(RtkGuard { fw: self, ptr })
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn boot(
        raw_dev: *mut bindings::device, _raw_pdev: *mut bindings::platform_device,
        spec: &'static ChipSpec, topo: &Topology, opp: &OppTable, uat: Arc<Uat>,
        ledger: Arc<crate::gem::Ledger>, asc: IoRegion, sgx: IoRegion,
    ) -> Result<Arc<Self>> {
        let profile = abi::select_profile(spec, raw_dev);
        let pool = FwPool::new(raw_dev, spec, uat.clone())?;
        let directory = kernel::debugfs::Dir::new(c"drm-aurora");
        let view = CachedPoolView(pool.clone());
        let progress = shim::Progress::new()?;
        let classic_engine_track = ClassicEngineTrack::new()?;
        let mbox_pri = if !spec.is_classic() {
            shim::mbox_get(raw_dev, 0)
        } else { core::ptr::null_mut() };
        let mbox_sec = if !spec.is_classic() && spec.has_flag(CHIP_F_DUAL_ASC) {
            shim::mbox_get(raw_dev, 1)
        } else { core::ptr::null_mut() };
        let sgx_phys = sgx.phys;
        let sgx_base = sgx.base;
        let sgx_size = sgx.size;
        let asc_base = asc.base;
        let asc_size = asc.size;
        let sgx_2104_val = if !sgx.base.is_null() && sgx.size > 0xe01420 {
            sgx.read32(0xe0141c) & 1
        } else { 0 };
        let sgx_210c_val = if !sgx.base.is_null() && sgx.size > 0xe01484 {
            sgx.read32(0xe01480) & 0xf
        } else { 0 };
        let sksm_qos = Arc::pin_init(SksmQos::new(), GFP_KERNEL)?;
        let classic_initbm_live = Arc::new(AtomicU32::new(0), GFP_KERNEL)?;
        let (max_non_top_cap, top_cap) = shim::cpu_capacity_bounds();
        let wait_util_min = top_cpu_util_min(max_non_top_cap, top_cap);
        let backlog_util_min = backlog_cpu_util_min(max_non_top_cap, top_cap);
        let backlog_pool = Arc::new(shim::BacklogPool::new()?, GFP_KERNEL)?;
        let render_sibling_owners_init = KVec::with_capacity(SKSM_RENDER_GRAPH_SLOTS, GFP_KERNEL)?;
        let g17p_comp_pool_owners_init = KVec::with_capacity(SKSM_COMP_GRAPH_SLOTS, GFP_KERNEL)?;
        let fw = Arc::pin_init(
            pin_init!(Self {
                raw_dev, spec, profile, uat, ledger,
                _cached_pool <- directory.read_only_file(c"cached_pool", view),
                pool, _sgx: sgx, _asc: asc, sgx_phys, sgx_base, sgx_size, asc_base, asc_size,
                mbox_pri, mbox_sec, rtk_pri: AtomicU64::new(0), rtk_sec: AtomicU64::new(0),
                rtk_users: AtomicU32::new(0), cookie_pri: AtomicU64::new(0),
                cookie_sec: AtomicU64::new(0),
                rtkit_iova_cursor: AtomicU64::new(spec.fw_host_va_base + 0x4000_0000),
                event_state_ptr: AtomicU64::new(0), event_ring_ptr: AtomicU64::new(0),
                sec_event_state_ptr: AtomicU64::new(0), sec_event_ring_ptr: AtomicU64::new(0),
                trace_state_ptr: AtomicU64::new(0), sec_trace_state_ptr: AtomicU64::new(0),
                stats_state_ptr: AtomicU64::new(0), sec_stats_state_ptr: AtomicU64::new(0),
                stats_draining: AtomicBool::new(false), last_report_drain_ns: AtomicU64::new(0),
                state_mhz: if spec.is_g17p_silicon() && spec.is_m5_family() {
                    Some(&crate::chip::J700_STATE_MHZ[..11])
                } else if spec.is_m5_family() {
                    let n = spec.m5.map_or(14, |b| (b.perf_state_count as usize + 1).min(14));
                    Some(&crate::chip::M5_STATE_MHZ[..n])
                } else { None },
                pstate: FwPstate::new(), priv_cpu_ptr: AtomicU64::new(0),
                priv_gpu_va: AtomicU64::new(0), classic_sched_ctx_va: AtomicU64::new(0),
                sksm_zero_cpu: AtomicU64::new(0), sksm_csched_va: AtomicU64::new(0), sksm_qos,
                sksm_pp_cpu: AtomicU64::new(0), sksm_pb_cpu: AtomicU64::new(0),
                sksm_bundle_cpu: AtomicU64::new(0), sksm_policy_cpu: AtomicU64::new(0),
                m5_status_cfg_cpu: AtomicU64::new(0), m5_hist_seq: AtomicU32::new(0),
                m5_hist_gen: AtomicU32::new(0), m5_hist_period: AtomicU64::new(0),
                m5_hist_count: AtomicU64::new(0),
                clpc_ctx <- new_spinlock_irq!(None),
                clpc_set_lock <- new_mutex!(()),
                clpc_raw: AtomicU64::new(0), clpc_poking: AtomicU32::new(0),
                pmp_floor_busy <- new_spinlock_irq!(false),
                feed: FeedDetector::new_gated(crate::fence::COMMAND_TIMESTAMP_HZ),
                feed_qos: AtomicU64::new(0), feed_work: AtomicU64::new(0),
                rx_util_applied: AtomicI32::new(-1),
                wait_util_min, backlog_util_min,
                backlog_pool, sgx_2104: AtomicU32::new(sgx_2104_val),
                sgx_210c: AtomicU32::new(sgx_210c_val), sksm_compute_active: AtomicBool::new(false),
                m5_gating_held: AtomicBool::new(false), shmem_ready: AtomicI32::new(0),
                crashed: AtomicI32::new(0), init_acked: AtomicBool::new(false),
                power_on_done: AtomicBool::new(false), healthy: AtomicBool::new(false),
                shutdown_done: AtomicBool::new(false), halted: AtomicBool::new(false),
                fault_count: AtomicU64::new(0), fw_event_log_budget: AtomicU32::new(16),
                fw_event_log_last_tick: AtomicU64::new(0), reset_gen: AtomicU64::new(0),
                classic_recovery_work: AtomicU64::new(0), classic_reclaim_work: AtomicU64::new(0),
                progress_watchdog: AtomicU64::new(0), wedged_work: AtomicU64::new(0),
                wedge_target <- new_mutex!(None),
                classic_power <- new_spinlock_irq!(ClassicPower {
                    gov: Governor::new(power::FLOOR),
                    clpc_busy: power::ClpcBusyShare::new(),
                    effective: 1,
                    ready: false,
                }),
                classic_power_work: AtomicU64::new(0), classic_scrub_work: AtomicU64::new(0),
                classic_waiter_work: AtomicU64::new(0),
                classic_power_steady: AtomicU64::new(0), classic_globals_cpu: AtomicU64::new(0),
                power_epoch: Instant::now(), classic_recovery_active: AtomicBool::new(false),
                kick_in_flight: AtomicU32::new(0), classic_last_fault_info: AtomicU64::new(0),
                classic_last_fault_addr: AtomicU64::new(0),
                classic_last_blamed_qid: AtomicI32::new(-1),
                classic_last_blamed_gen: AtomicU64::new(0),
                classic_last_fault_gen: AtomicU64::new(0), slot_reg_gen: AtomicU64::new(1),
                sksm_rt_worker: AtomicU64::new(0), sksm_event_work: AtomicU64::new(0),
                sksm_parked: AtomicBool::new(false), event_pass_work: AtomicU64::new(0),
                sksm_shrink_work: AtomicU64::new(0), sksm_scrub_work: AtomicU64::new(0),
                channel_ack_work: AtomicU64::new(0),
                m5_idle_work: AtomicU64::new(0), m5_last_busy: AtomicU64::new(0),
                m5_thermal_work: AtomicU64::new(0), m5_thermal_armed: AtomicBool::new(false),
                m5_thermal_active: AtomicBool::new(false),
                m5_thermal_last_activity_ns: AtomicU64::new(0),
                m5_thermal <- new_mutex!(M5ThermalState::new()),
                render_release_pending: AtomicBool::new(false), sksm_pb_token: AtomicU64::new(1),
                sksm_pblock_cpu: [const { AtomicU64::new(0) }; MAX_QIDS as usize],
                sksm_queue_va: [const { AtomicU64::new(0) }; MAX_QIDS as usize],
                init_store <- new_mutex!(None),
                classic_boot_graph <- new_mutex!(None),
                classic_base_bound <- new_mutex!(ScsBinding::NONE),
                classic_comp_pipes <- new_mutex!([const { None }; CLASSIC_COMP_MAX_PIPES]),
                classic_render_pipes <- new_mutex!(ClassicRenderPipePool {
                    in_use: 0, pipes: [const { None }; CLASSIC_RENDER_MAX_PAIRS],
                }),
                quarantined_classic_comp <- new_mutex!([const { None }; CLASSIC_COMP_MAX_PIPES]),
                quarantined_classic_render <-
                    new_mutex!([const { None }; CLASSIC_RENDER_MAX_PAIRS]),
                classic_quarantine_waiting: QuarantineWaiting::new(),
                classic_engine_track <- new_spinlock_irq!(classic_engine_track),
                classic_scs_bound <-
                    new_mutex!([const { ScsBinding::NONE }; crate::vm::CLASSIC_SCS_UNITS]),
                progress,
                mesh_admission <- new_mutex!(Admission::new()),
                mesh_busy: AtomicBool::new(false),
                sksm_comp_graphs <- new_mutex!(IdlePool::new()),
                killed_sched_pages <- new_mutex!(KilledSchedPages::new()),
                sksm_render_graphs <- new_mutex!(SksmRenderGraphPool {
                    in_use: 0, graphs: IdlePool::new(),
                }),
                quarantined_sksm_comp <- new_mutex!([const { None }; SKSM_COMP_GRAPH_SLOTS]),
                quarantined_sksm_render <- new_mutex!([const { None }; SKSM_RENDER_GRAPH_SLOTS]),
                sksm_quarantine_waiting: QuarantineWaiting::new(),
                held_kills <- new_mutex!(KVec::new()),
                kill_beside_at: AtomicU64::new(0), sksm_queues: AtomicU32::new(0),
                render_sibling_owners <- new_mutex!(render_sibling_owners_init),
                g17p_comp_pool_owners <- new_mutex!(g17p_comp_pool_owners_init),
                sksm_target_arena <- new_mutex!(VaArena::new(
                    target_arena_start(spec.is_m5_family(), spec.is_g17p_silicon()),
                    target_arena_end(spec.is_m5_family(), spec.is_g17p_silicon()),
                )),
                m5_pool_arena <- new_mutex!(if spec.is_m5_family() {
                    VaArena::new(M5_POOL_ARENA_START, crate::vm::M5_CANONICAL_RESV_END)
                } else if spec.is_classic() {
                    VaArena::new(0, 0)
                } else {
                    VaArena::new(G17P_POOL_WINDOW[0].start, G17P_POOL_WINDOW[0].end)
                }),
                sksm_render_pool_arena <- new_mutex!(if spec.is_m5_family() {
                    VaArena::new(
                        crate::queue::M5_RENDER_POOL_ARENA.start,
                        crate::queue::M5_RENDER_POOL_ARENA.end,
                    )
                } else if spec.is_classic() {
                    VaArena::new(0, 0)
                } else {
                    VaArena::new(G17P_POOL_WINDOW[1].start, G17P_POOL_WINDOW[1].end)
                }),
                sksm_tvb_queue <- new_spinlock_irq!(TvbGrowQueue::new()),
                classic_tx <- new_mutex!(ClassicTxState {
                    prod: [0; 12], reserved: [0; 12], devctl_prod: 1,
                }),
                classic_draws: AtomicU64::new(0), classic_computes: AtomicU64::new(0),
                classic_initbm_live,
                sksm_tx <- new_mutex!(SksmTxState {
                    work_prod: [0; 12], work_reserved: [0; 12],
                    work_states: [core::ptr::null_mut(); 12],
                    work_rings: [core::ptr::null_mut(); 12],
                    devctl_prod: u32::from(!spec.is_sksm_v26b123()),
                    devctl_posted: u64::from(!spec.is_sksm_v26b123()), control_released: 0,
                }),
                qids <- new_spinlock_irq!(QidPool {
                    bitmap: [0; 2],
                }),
                qid_ts: [const { AtomicU64::new(0) }; MAX_QIDS as usize],
                killed_cookies <- new_spinlock_irq!(KilledCookies {
                    ring: [0u64; 64], head: 0,
                }),
                channel_acks <- new_spinlock_irq!(ChannelAcks {
                    ring: [ChannelAckEntry::default(); CHANNEL_ACK_RING], head: 0, tail: 0,
                    overflow: [0; MAX_QIDS as usize], consumed_at: 0, next_report_s: 0,
                }),
                channel_ack_post <- new_mutex!(()),
                event7_logged: AtomicBool::new(false),
                slots <- new_spinlock_irq!([const { None }; MAX_QIDS as usize]),
                active_slots: ActiveSlotMask::new(),
                event_lock <- new_spinlock_irq!(()),
                comp_records_cpu: AtomicU64::new(0),
                comp_scan <- new_spinlock_irq!(CompScan::empty()),
                open_files: AtomicU32::new(0),
                stage_a <- new_mutex!(crate::sleep::StageAController::new()),
                stage_a_sram <- new_mutex!(None),
                stage_a_commit: AtomicU64::new(0), stage_a_saved_ps: AtomicU32::new(0),
                sleep_paused: AtomicBool::new(false), sleep_epoch: AtomicU64::new(0),
                hib_state: AtomicU8::new(crate::sleep::HibState::Running as u8),
            }),
            GFP_KERNEL,
        )?;
        let ctx = Arc::as_ptr(&fw).cast::<Firmware>() as *mut c_void;
        let put_ptr = |slot: &AtomicU64, p: *mut c_void| -> Result {
            if p.is_null() { return Err(ENOMEM); }
            store_ptr(slot, p);
            Ok(())
        };
        let add_work = |slot: &AtomicU64, cb| put_ptr(slot, shim::work_alloc(cb, ctx).cast());
        let add_dwork =
            |slot: &AtomicU64, cb| put_ptr(slot, shim::delayed_work_alloc(cb, ctx).cast());
        add_work(&fw.classic_recovery_work, classic_recovery_work_cb)?;
        add_work(&fw.wedged_work, report_wedged_work_cb)?;
        add_dwork(&fw.progress_watchdog, progress_watchdog_cb)?;
        add_work(&fw.feed_work, feed_work_cb)?;
        store_ptr(&fw.feed_qos, shim::feed_qos_alloc(u32::from(spec.feed_floor_pct)));
        if spec.is_classic() {
            add_work(&fw.classic_reclaim_work, classic_reclaim_work_cb)?;
            add_dwork(&fw.classic_power_work, classic_power_work_cb)?;
            add_dwork(&fw.classic_scrub_work, classic_scrub_work_cb)?;
            add_dwork(&fw.classic_waiter_work, classic_waiter_work_cb)?;
            fw.boot_classic(topo, opp, &fw._asc)?;
        } else {
            let rtw = shim::rt_worker_alloc();
            put_ptr(&fw.sksm_rt_worker, rtw.cast())?;
            put_ptr(&fw.sksm_event_work, shim::work_alloc_rt(rtw, sksm_event_work_cb, ctx).cast())?;
            put_ptr(&fw.event_pass_work, shim::work_alloc_rt(rtw, event_pass_work_cb, ctx).cast())?;
            add_dwork(&fw.sksm_shrink_work, sksm_idle_shrink_work_cb)?;
            add_dwork(&fw.sksm_scrub_work, sksm_scrub_work_cb)?;
            add_dwork(&fw.channel_ack_work, channel_ack_work_cb)?;
            if spec.is_m5_family() {
                add_dwork(&fw.m5_idle_work, m5_gating_idle_work_cb)?;
                add_dwork(&fw.m5_thermal_work, m5_thermal_work_cb)?;
            }
            fw.boot_sksm(topo, opp, &fw._asc)?;
        }
        if fw.crashed.load(Ordering::Acquire) != 0 {
            fw.shutdown();
            return Err(EIO);
        }
        fw.healthy.store(true, Ordering::Release);
        Ok(fw)
    }

    fn reserve_rtkit_iova(&self, size: usize) -> Result<u64> {
        let aligned = ((size + PAGE_SIZE - 1) & !(PAGE_SIZE - 1)) as u64;
        let va = self.rtkit_iova_cursor.fetch_add(aligned + PAGE_SIZE as u64, Ordering::Relaxed);
        Ok(va)
    }

    fn alloc_and_init_classic(&self, topo: &Topology, opp: &OppTable) -> Result<OwnedInitData> {
        if !initdata::validate_classic_fabric(self.spec, opp, topo.num_cores_total) {
            return Err(EOPNOTSUPP);
        }
        let p = self.profile;
        let cl = self.spec.classic_layout();
        let wc = |size: usize, pte: u64| self.pool.alloc_raw_wc(size, pte, true);
        let root = wc(p.initdata_root_size, PTE_FW_SHARED_RW)?;
        let region_a = wc(0x4000, PTE_FW_SHARED_RW)?;
        let fwctl = wc(0x4000, PTE_FW_SHARED_RW)?;
        let log_buf = wc(initdata::CLASSIC_LOG_BUF_SIZE, PTE_FW_SHARED_RW)?;
        let bundle = wc(0x8000, PTE_FW_CACHED_RW)?;
        let priv_cluster = self.pool.alloc_raw_with(
            initdata::CLASSIC_PRIV_CLUSTER_SIZE, true, true, classic_priv_cluster_pte,
        )?;
        let hwdata_b = wc(cl.power_alloc_bytes, PTE_FW_SHARED_RW)?;
        let policy = wc(0x4000, PTE_FW_SHARED_RW)?;
        let lower_uma = wc(0x8000, PTE_GPU_FW_SHARED_RW)?;
        let lower_param = wc(0x8000, PTE_GPU_FW_SHARED_RW)?;
        let mut data =
            empty_init_data(p, &root, &region_a, &fwctl, &log_buf, &bundle, &priv_cluster);
        data.hwdata_b = hwdata_b.as_fw_buf();
        data.policy = policy.as_fw_buf();
        data.lower_uma = lower_uma.as_fw_buf();
        data.lower_param = lower_param.as_fw_buf();
        initdata::populate_mmio_regmap(
            self.spec, self.sgx_phys, Some(&self.uat),
            // SAFETY: each `InitData` buffer is its own allocation and this is its only live slice.
            unsafe { data.bundle.as_mut_slice() },
        );
        initdata::populate_classic_bundle(
            self.spec, self.sgx_phys, Some(&self.uat), opp, topo.num_cores_total, &mut data,
        );
        for obj in [
            &root, &region_a, &fwctl, &bundle, &priv_cluster,
            &hwdata_b, &policy, &lower_uma, &lower_param,
        ] { obj.clean_all(); }
        Ok(OwnedInitData {
            _root: root, _region_a: region_a, _fwctl: fwctl, _log_buf: log_buf,
            _bundle: bundle, _priv_cluster: priv_cluster,
            _hwdata_b: Some(hwdata_b), _policy: Some(policy),
            _qos: None, _zero_page: None, _compute_sched: None, _pb_desc: None,
            _page_pool_desc: None, _comp_ring0: None, _comp_ring1: None,
            _lower_uma: Some(lower_uma), _lower_param: Some(lower_param), _v26: None, data,
        })
    }

    fn populate_sksm_v26b123(
        &self, _topo: &Topology, cal_chip: &crate::chip::T6040Calibration, extra: &V26Buffers,
        data: &mut InitData,
    ) -> Result {
        let V26Buffers {
            hwdata, power_cfg, power_state, aon, aux, fw_area, views,
            ..
        } = extra;
        // SAFETY: each buffer is a distinct, unpublished DMA allocation.
        unsafe {
            for buf in [&data.region_a, &data.fwctl, &data.bundle, &data.priv_cluster, &data.qos] {
                buf.as_mut_slice().fill(0);
            }
            for obj in core::iter::Iterator::chain([aux, fw_area].into_iter(), views) {
                core::slice::from_raw_parts_mut(obj.cpu, obj.size).fill(0);
            }
            let pb = data.pb_desc.as_mut_slice();
            pb.fill(0);
            put_u32(pb, 0x00, 0x1_9000);
            put_u32(pb, 0x04, 0x20);
            put_u32(pb, 0x10, 0x7_7000);
            put_u32(pb, 0x14, 0x80);
            put_u32(pb, 0x18, 0x17);
            put_u32(pb, 0x1c, 0x17);
            let pp = data.page_pool_desc.as_mut_slice();
            pp.fill(0);
            let page_list = |addr: u64| (0x4_0000u64 << 41) | (addr >> 7);
            put_u64(pp, 0x00, page_list(initdata::LOW_RENDER_PAGE_LIST));
            put_u64(pp, 0x08, 0x3d40_0000_3400);
            put_u64(pp, 0x10, 0x1d00);
            let c_pages: u64 = 21 * 0x100;
            put_u64(pp, 0x20, page_list(initdata::LOW_COMPUTE_POOL_PAGE_LIST));
            put_u64(pp, 0x28, c_pages << 33);
            put_u64(pp, 0x30, c_pages);
        }
        for (va, buf) in [
            (initdata::LOW_PB_DESCRIPTORS, &data.pb_desc),
            (initdata::LOW_PAGE_POOL_DESCRIPTORS, &data.page_pool_desc),
            (initdata::LOW_COMPLETION_RINGS[0], &data.comp_ring0),
            (initdata::LOW_COMPLETION_RINGS[1], &data.comp_ring1),
        ] { self.uat.map_lower_fw_pages(va, buf.pages(), PTE_GPU_SHARED_RW)?; }
        let cal = v26::V26b123Calibration {
            states_a: cal_chip.states_a, states_b: cal_chip.states_b,
            relative_a: cal_chip.relative_a, relative_b: cal_chip.relative_b,
            sram_min_mv: cal_chip.sram_min_mv, leakage: cal_chip.leakage,
            max_power_mw: cal_chip.max_power_mw, active_mcc_mask: cal_chip.active_mcc_mask,
            aon_table: cal_chip.aon_table, clusters: cal_chip.clusters,
            core_mask: cal_chip.core_mask, base_pstate: 1,
        };
        let profile = v26::v26b123_profile(cal.clusters)?;
        let mut opps = [v26::V26b123Opp::default(); v26::V26B123_RAW_OPPS];
        for (i, slot) in opps.iter_mut().enumerate() {
            slot.freq_hz = u64::from(cal_chip.opp_freq_mhz[i]) * 1_000_000;
            for lane in 0..cal.clusters {
                slot.volt_uv[lane] = cal_chip.opp_volt_mv[i][lane] * 1000;
            }
            slot.cells = cal.clusters;
        }
        let mut cs_opps = [v26::V26b123Opp::default(); v26::V26B123_AUX_PERF_STATES];
        let mut afr_opps = [v26::V26b123Opp::default(); v26::V26B123_AUX_PERF_STATES];
        let fill_aux = |out: &mut [v26::V26b123Opp], freq: &[u32], volt: &[u32]| {
            for (i, slot) in out.iter_mut().enumerate() {
                slot.freq_hz = u64::from(freq[i]) * 1_000_000;
                slot.volt_uv[0] = volt[i] * 1000;
                slot.cells = 1;
            }
        };
        let cs = &mut cs_opps[..cal_chip.cs_count];
        let afr = &mut afr_opps[..cal_chip.afr_count];
        fill_aux(cs, &cal_chip.cs_freq_mhz, &cal_chip.cs_volt_mv);
        fill_aux(afr, &cal_chip.afr_freq_mhz, &cal_chip.afr_volt_mv);
        let sgx_phys = if self.sgx_phys != 0 { self.sgx_phys } else { self.spec.default_sgx_phys };
        let mut windows = *profile.windows;
        cal.apply_mcc(&mut windows, sgx_phys)?;
        let gptbat_va = windows.iter()
            .find(|w| w.phys == v26::GPTBAT_PHYS && w.size >= v26::GPTBAT_SIZE).ok_or(EINVAL)?.va;
        // SAFETY: `hwdata` is an exclusive `V26B123_HWDATA_ALLOC_SIZE` DMA allocation.
        let hw_buf = unsafe { core::slice::from_raw_parts_mut(hwdata.cpu, hwdata.size) };
        v26::populate_v26b123_register_table(
            hw_buf, &windows, sgx_phys,
            |va, phys, span, flags| {
                let attrs = if flags != 0 { PTE_FW_MMIO_RW } else { PTE_FW_MMIO_RO };
                self.uat.map_kernel_fw_range(va - self.spec.ttb1_base, phys, span, attrs)
            },
        )?;
        v26::populate_v26b123_hwdata(
            hw_buf,
            &v26::V26b123HwDataArgs {
                chip_id: self.spec.chip_id, active_cores: cal_chip.core_mask.count_ones(),
                opps: &opps, cs_opps: Some(cs), afr_opps: afr, cal: &cal,
                perf_a_replicate_lanes: false, gptbat_va, gptbat_size: v26::GPTBAT_SIZE,
                completion_low: initdata::LOW_COMPLETION_RINGS,
                completion_high: [data.comp_ring0.gpu_va, data.comp_ring1.gpu_va],
                qos_va: data.qos.gpu_va, auxiliary_va: aux.gpu_va, relative_words: None,
                legacy_hw_overlay: &[], overrides: profile.hwdata_overrides,
            },
        )?;
        let config_va = data.priv_cluster.gpu_va + v26::CONFIG_OFF as u64;
        // SAFETY: plain kernel entropy helper.
        let startup_word = unsafe { bindings::get_random_u32() };
        let loader_aon = cal_chip.aon_table.as_ref().map(v26::v26b123_aon_sensors_from_table);
        let aon_sensors: &[v26::V26b123AonSensor] = match &loader_aon {
            Some(rows) => rows.as_slice(),
            None => profile.aon_sensors,
        };
        // SAFETY: each `FwObj` below is an exclusive DMA allocation.
        unsafe {
            v26::populate_v26b123_aon_table(
                core::slice::from_raw_parts_mut(aon.cpu, aon.size), aon_sensors,
            )?;
            v26::populate_v26b123_power_config(
                core::slice::from_raw_parts_mut(power_cfg.cpu, power_cfg.size),
                &v26::V26b123PowerConfigArgs {
                    config_va, aon_va: aon.gpu_va, startup_word, max_power_mw: cal.max_power_mw,
                    leakage: &cal.leakage, legacy_power_overlay: profile.power_overlay,
                },
            )?;
            v26::populate_v26b123_power_state(
                core::slice::from_raw_parts_mut(power_state.cpu, power_state.size),
                cal.max_power_mw, profile.power_state_overrides,
            )?;
            v26::populate_v26b123_region_c(
                data.policy.as_mut_slice(), profile.region_c, cal.max_power_mw,
            )?;
            let priv_buf = data.priv_cluster.as_mut_slice();
            put_u32(priv_buf, v26::STATUS_A_OFF + 0x04, 1);
            put_u32(priv_buf, v26::STATUS_B_OFF + 0x04, 1);
            put_u64(priv_buf, v26::STATUS_B_OFF + v26::STATUS_B_FWCTL_STATE_OFF, data.fwctl.gpu_va);
            put_u64(
                priv_buf, v26::STATUS_B_OFF + v26::STATUS_B_FWCTL_RING_OFF,
                data.fwctl.gpu_va + v26::FWCTL_RING_OFF,
            );
            let bundle_buf = data.bundle.as_mut_slice();
            let main_va = data.bundle.gpu_va + v26::MAIN_CONFIG_OFF as u64;
            let status_a_va = data.priv_cluster.gpu_va + v26::STATUS_A_OFF as u64;
            let status_b_va = data.priv_cluster.gpu_va + v26::STATUS_B_OFF as u64;
            v26::populate_v26b123_main_config(
                &mut bundle_buf[v26::MAIN_CONFIG_OFF..v26::MAIN_CONFIG_OFF + v26::MAIN_CONFIG_SIZE],
                &v26::V26b123MainConfigArgs {
                    hw_data_va: hwdata.gpu_va, main_config_va: main_va,
                    state_grid_va: data.priv_cluster.gpu_va, status_a_va,
                    work_rings_va: data.bundle.gpu_va + v26::WORK_RINGS_OFF as u64,
                    view_va: views.each_ref().map(|v| v.gpu_va),
                    firmware_area_va: [fw_area.gpu_va; 2], zero_page_va: data.zero_page.gpu_va,
                    pb_descriptors_low_va: initdata::LOW_PB_DESCRIPTORS,
                    pb_descriptors_va: data.pb_desc.gpu_va,
                    page_pool_descriptors_low_va: initdata::LOW_PAGE_POOL_DESCRIPTORS,
                    page_pool_descriptors_va: data.page_pool_desc.gpu_va,
                    power_config_va: power_cfg.gpu_va,
                },
            )?;
            v26::populate_v26b123_merged_root(
                data.root.as_mut_slice(),
                &v26::V26b123MergedRootArgs {
                    region_a_va: data.region_a.gpu_va, main_config_va: main_va,
                    region_c_va: data.policy.gpu_va, status_a_va, status_b_va,
                    power_state_va: power_state.gpu_va, config_va, uat_ias: 42,
                    uat_oas: crate::uat::UAT_OAS_BITS,
                },
            )?;
        }
        let grid = data.priv_cluster.cpu;
        let bundle = data.bundle.cpu;
        // SAFETY: the v26 offsets lie in the private cluster and bundle allocated below.
        unsafe {
            for ch in 0..data.work_states.len() {
                data.work_states[ch] = grid.add(v26::v26b123_work_state_offset(ch)).cast();
                data.work_rings[ch] = bundle.add(v26::v26b123_work_ring_offset(ch)).cast();
            }
            data.pri_ctrl_state = grid.add(v26::V26B123_CONTROL_STATE_OFF).cast();
            data.pri_devctl_ring = bundle.add(v26::DEVCTL_RING_OFF).cast();
            let status = grid.add(v26::STATUS_A_OFF);
            data.event_state = status.add(0x40).cast();
            data.event_ring = status.add(0x2c0).cast();
            data.ready_ctrl_word = status.add(0x14).cast();
        }
        Ok(())
    }

    fn alloc_and_init_sksm(&self, topo: &Topology, opp: &OppTable) -> Result<OwnedInitData> {
        let p = self.profile;
        let (bundle_size, priv_size, cal) = if self.spec.is_sksm_v26b123() {
            let cal = opp.t6040_cal.as_ref().ok_or(EINVAL)?;
            (v26::V26B123_BUNDLE_SIZE, v26::V26B123_PRIV_CLUSTER_SIZE, Some(cal))
        } else { (0x34000, 0x180000, None) };
        let is_m5 = cal.is_none() && self.spec.is_m5_family();
        let wc = |size| self.pool.alloc_raw_wc(size, PTE_FW_SHARED_RW, true);
        let page = || wc(0x4000);
        let root = wc(p.initdata_root_size)?;
        let region_a = page()?;
        let fwctl = page()?;
        let log_buf = self.pool.alloc(0x10000, PTE_FW_SHARED_RW)?;
        let (bundle_pte, completion_pte) = sksm_ring_ptes(self.spec);
        let bundle = if is_m5 {
            self.pool.alloc(bundle_size, bundle_pte)?
        } else { self.pool.alloc_raw_wc(bundle_size, bundle_pte, true)? };
        let priv_cluster = wc(priv_size)?;
        let extra = if cal.is_some() {
            Some(V26Buffers {
                hwdata: wc(v26::V26B123_HWDATA_ALLOC_SIZE)?,
                power_cfg: wc(v26::V26B123_POWER_CONFIG_ALLOC_SIZE)?,
                power_state: wc(v26::V26B123_POWER_STATE_ALLOC_SIZE)?, policy: page()?,
                aon: page()?, aux: page()?, fw_area: page()?,
                views: [page()?, page()?, page()?, page()?, page()?],
            })
        } else { None };
        let mut policy = None;
        let policy_buf = match &extra {
            Some(v) => v.policy.as_fw_buf(),
            None => policy.insert(self.pool.alloc(0x4000, PTE_FW_SHARED_RW)?).as_fw_buf(),
        };
        let qos = page()?;
        let zero_page = self.pool.alloc(PAGE_SIZE, PTE_GPU_FW_SHARED_RW)?;
        let compute_sched = self.pool.alloc(PAGE_SIZE, PTE_FW_SHARED_RW)?;
        // SAFETY: `compute_sched.cpu` is a 16 KiB coherent DMA allocation.
        unsafe {
            let cs = core::slice::from_raw_parts_mut(compute_sched.cpu, 0x40);
            cs.fill(0);
            put_u64(cs, 0x00, 0x0000_0100_0000_ffff);
            put_u64(cs, 0x20, 0x0002_0000_0000_0000);
            put_u64(cs, 0x30, 0x0000_0000_ff00_0000);
        }
        let desc = || { self.pool.alloc_raw_wc(PAGE_SIZE, PTE_GPU_FW_SHARED_RW, true) };
        let pb_desc = desc()?;
        let page_pool_desc = desc()?;
        let alloc_ring = |low_va, size| -> Result<FwObj> {
            let mut ring = self.pool.alloc(size, completion_pte)?;
            if !is_m5 && cal.is_none() {
                self.uat.map_lower_fw_pages(low_va, &ring.pages, PTE_GPU_SHARED_RW)?;
                ring.lower_va = low_va;
            }
            Ok(ring)
        };
        let [low0, low1] = initdata::LOW_COMPLETION_RINGS;
        let comp_ring0 = alloc_ring(low0, if is_m5 { 0xa0000 } else { 0x24000 })?;
        let comp_ring1 = alloc_ring(low1, if is_m5 { PAGE_SIZE } else { 0x24000 })?;
        let kick_shared = is_m5.then(|| self.pool.alloc(PAGE_SIZE, PTE_GPU_FW_SHARED_RW))
            .transpose()?;
        let mut data =
            empty_init_data(p, &root, &region_a, &fwctl, &log_buf, &bundle, &priv_cluster);
        data.policy = policy_buf;
        data.qos = qos.as_fw_buf();
        data.zero_page = zero_page.as_fw_buf();
        data.pb_desc = pb_desc.as_fw_buf();
        data.page_pool_desc = page_pool_desc.as_fw_buf();
        data.comp_ring0 = comp_ring0.as_fw_buf();
        data.comp_ring1 = comp_ring1.as_fw_buf();
        data.lower_uma = kick_shared.as_ref().map_or(FwBuf::empty(), FwObj::as_fw_buf);
        if let (Some(cal), Some(extra)) = (cal, &extra) {
            self.populate_sksm_v26b123(topo, cal, extra, &mut data)?;
        } else {
            initdata::populate_mmio_regmap(
                self.spec, self.sgx_phys, Some(&self.uat),
                // SAFETY: the unpublished bundle has no other live slice.
                unsafe { data.bundle.as_mut_slice() },
            );
            initdata::populate_sksm_bundle(self.spec, topo, Some(&self.uat), opp, &mut data);
        }
        if is_m5 { bundle.clean_all(); }
        for obj in [policy.as_ref(), Some(&zero_page), Some(&compute_sched),
            Some(&comp_ring0), Some(&comp_ring1), kick_shared.as_ref()].into_iter().flatten() {
            obj.clean_all();
        }
        store_ptr(&self.sksm_zero_cpu, zero_page.cpu);
        let seen = KVec::from_elem(0u64, COMP_RECORDS, GFP_KERNEL)?;
        *self.comp_scan.lock() = CompScan { seen, ..CompScan::empty() };
        store_ptr(&self.comp_records_cpu, comp_ring0.cpu);
        self.sksm_csched_va.store(compute_sched.gpu_va, Ordering::Release);
        self.sksm_qos.set_table(qos.cpu);
        store_ptr(&self.sksm_pp_cpu, page_pool_desc.cpu);
        store_ptr(&self.sksm_pb_cpu, pb_desc.cpu);
        store_ptr(&self.sksm_bundle_cpu, bundle.cpu);
        store_ptr(&self.sksm_policy_cpu, policy_buf.cpu);
        if is_m5 && !self.spec.is_j813_forms() {
            // SAFETY: `priv_cluster` is `0x180000` bytes; M5 `status_config` starts at `0x00ea80`.
            store_ptr(&self.m5_status_cfg_cpu, unsafe { priv_cluster.cpu.add(0x00ea80) });
            self.m5_hist_seq.store(0, Ordering::Release);
        }
        {
            let mut tx = self.sksm_tx.lock();
            tx.work_states = data.work_states;
            tx.work_rings = data.work_rings;
            if extra.is_some() {
                tx.work_prod = [0; 12];
                tx.work_reserved = [0; 12];
                tx.devctl_prod = 0;
                tx.devctl_posted = 0;
            }
        }
        let extra = extra.map(|v| {
            policy = Some(v.policy);
            ([v.hwdata, v.power_cfg, v.power_state, v.aon, v.aux, v.fw_area], v.views)
        });
        Ok(OwnedInitData {
            _root: root, _region_a: region_a, _fwctl: fwctl, _log_buf: log_buf,
            _bundle: bundle, _priv_cluster: priv_cluster, _hwdata_b: None, _policy: policy,
            _qos: Some(qos), _zero_page: Some(zero_page), _compute_sched: Some(compute_sched),
            _pb_desc: Some(pb_desc), _page_pool_desc: Some(page_pool_desc),
            _comp_ring0: Some(comp_ring0), _comp_ring1: Some(comp_ring1),
            _lower_uma: kick_shared, _lower_param: None, _v26: extra, data,
        })
    }

    fn init_rtkit_instance(
        &self, mbox_idx: i32, is_secondary: bool, classic: bool,
    ) -> Result<*mut bindings::apple_rtkit> {
        let cookie = KBox::new(
            RtkitCookie { fw: core::ptr::from_ref::<Self>(self), is_secondary }, GFP_KERNEL,
        )?;
        let cookie_raw = KBox::into_raw(cookie);
        let ops = if classic { &CLASSIC_RTKIT_OPS } else { &SKSM_RTKIT_OPS };
        // SAFETY: `raw_dev`, `cookie_raw`, and static `ops` remain valid until `apple_rtkit_free`.
        let rtk = unsafe {
            bindings::apple_rtkit_init(
                self.raw_dev, cookie_raw.cast::<c_void>(), core::ptr::null(), mbox_idx, ops,
            )
        };
        if rtk.is_null() || (rtk as isize) < 0 && (rtk as isize) >= -4095 {
            // SAFETY: reclaim cookie on init error.
            let _ = unsafe { KBox::from_raw(cookie_raw) };
            return Err(EIO);
        }
        if is_secondary {
            self.cookie_sec.store(cookie_raw as u64, Ordering::Release);
            self.rtk_sec.store(rtk as u64, Ordering::Release);
        } else {
            self.cookie_pri.store(cookie_raw as u64, Ordering::Release);
            self.rtk_pri.store(rtk as u64, Ordering::Release);
        }
        Ok(rtk)
    }

    fn classic_enable_axi2af(&self) {
        if !self.spec.has_flag(CHIP_F_AXI2AF) || self.sgx_size <= 0x0100_0108 { return; }
        for off in [regs::SGX_G16_AXI2AF_0, regs::SGX_G16_AXI2AF_1] {
            self.sgx_rmw32(off, 0, 1, false);
        }
        shim::dsb_sy();
    }

    fn classic_publish_host_block(&self) {
        const G16G_OFFS: [usize; 13] = [
            0x00, 0x20, 0x40, 0x08, 0x28, 0x48, 0x10, 0x30, 0x50, 0x18, 0x38, 0x58, 0x60,
        ];
        const G15S_OFFS: [usize; 3] = [0x00, 0x1808, 0x3010];
        if self.sgx_base.is_null() || self.sgx_size <= 0x00d6_40c4 { return; }
        let is_mc_hb = matches!(self.spec.host_block, HostBlockMode::MultiCluster3);
        let offs: &[usize] = if is_mc_hb { &G15S_OFFS } else { &G16G_OFFS };
        for &o in offs {
            // SAFETY: bounds checked above.
            unsafe {
                let p = self.sgx_base.add(regs::SGX_SCRATCH_BASE + o).cast::<u32>();
                let _ = core::ptr::read_volatile(p);
                core::ptr::write_volatile(p, 0);
            }
        }
        if !is_mc_hb {
            // SAFETY: bounds checked above.
            unsafe {
                let _ = core::ptr::read_volatile(
                    self.sgx_base.add(regs::SGX_SCRATCH_STATUS).cast::<u32>(),
                );
                let r = self.sgx_base.add(regs::SGX_SCRATCH_READY).cast::<u32>();
                let _ = core::ptr::read_volatile(r);
                core::ptr::write_volatile(r, 1);
            }
        }
        shim::dsb_sy();
    }

    fn classic_set_generation(&self, gen: u32) {
        if matches!(self.spec.host_block, HostBlockMode::MultiCluster3) { return; }
        if self.sgx_base.is_null() || self.sgx_size <= 0x00d6_0004 { return; }
        // SAFETY: bounds checked above.
        unsafe {
            core::ptr::write_volatile(self.sgx_base.add(regs::SGX_SCRATCH_BASE).cast::<u32>(), gen);
        }
        shim::dsb_sy();
    }

    fn boot_classic(&self, topo: &Topology, opp: &OppTable, asc: &IoRegion) -> Result {
        let is_ring_hdr = self.spec.has_classic_ring_header_tx();
        let capture = self.stage_a_mmio_supported()
            && crate::sleep::FabricSnapshot::supported(self.spec, self.sgx_size)
            && shim::g16_hold_for_snapshot(self.raw_dev).is_ok();
        self.classic_enable_axi2af();
        if capture {
            self.stage_a.lock().fabric =
                crate::sleep::FabricSnapshot::capture(self.spec, self.sgx_size, |off| {
                    // SAFETY: capture checks the complete window in the live SGX mapping.
                    unsafe { bindings::readl(self.sgx_base.add(off).cast()) }
                });
        }
        let rtk = self.init_rtkit_instance(0, false, true)?;
        let owned = self.alloc_and_init_classic(topo, opp)?;
        let (root_va, log_va, log_sz) =
            (owned.data.root.gpu_va, owned.data.log_buf.gpu_va, owned.data.log_buf.size);
        let (ctrl_state, devctl_ring, ready_word) = (
            owned.data.pri_ctrl_state, owned.data.pri_devctl_ring, owned.data.ready_ctrl_word,
        );
        self.publish_init_ptrs(&owned.data);
        // SAFETY: `priv_cluster` is `CLASSIC_PRIV_CLUSTER_SIZE` (0x100000) B; stats state at +0xc0.
        store_ptr(&self.stats_state_ptr, unsafe { owned.data.priv_cluster.cpu.add(0x00c0) });
        *self.init_store.lock() = Some(owned);
        self.uat.pre_run_ppl_bootstrap();
        /* Assert ASC_CPU_RUN AFTER apple_rtkit_init & PPL handoff publish */
        // SAFETY: `rtk` is live.
        unsafe { bindings::apple_rtkit_set_recv_enabled(rtk, true) };
        if asc.size >= (regs::ASC_CPU_CONTROL + 4) as u64 {
            let v = asc.read32(regs::ASC_CPU_CONTROL);
            asc.write32(regs::ASC_CPU_CONTROL, v | regs::ASC_CPU_RUN);
            shim::dsb_sy();
        }
        if let Err(e) = self.uat.await_ppl_magic() {
            if let Some(dev) = self.dev().filter(|_| asc.size >= (regs::ASC_CPU_STATUS + 4) as u64)
            {
                dev_warn!(
                    dev, "PPL handshake timed out (asc_ctl={:#x} asc_st={:#x})\n",
                    asc.read32(regs::ASC_CPU_CONTROL), asc.read32(regs::ASC_CPU_STATUS),
                );
            }
            return Err(e);
        }
        let log_msg = (0x9u64 << 52) | ((((log_sz >> 12) as u64) & 0xff) << 44)
            | (log_va & FW_ADDR_LOW44_MASK);
        shim::rtkit_boot_with_log(rtk, log_msg, &self.shmem_ready, &self.crashed)?;
        self.classic_publish_host_block();
        // SAFETY: `rtk` is live.
        unsafe {
            to_result(bindings::apple_rtkit_start_ep(rtk, regs::EP_FIRMWARE))?;
            to_result(bindings::apple_rtkit_start_ep(rtk, regs::EP_DOORBELL))?;
            rtkit_send(rtk, regs::EP_FIRMWARE, regs::rtkit_msg_initdata(root_va))?;
        }
        let (init_db, recv_db) = if is_ring_hdr {
            (regs::RTKIT_DB_DEVCTL_27_2, regs::RTKIT_DB_G15S_RECV)
        } else { (regs::RTKIT_DB_DEVCTL_INIT, regs::RTKIT_DB_G16G_RECV) };
        self.classic_set_generation(1);
        self.send_classic_devctl_doorbell(rtk, init_db)?;
        self.wait_classic_devctl(ctrl_state, ready_word, 1, true)?;
        self.submit_classic_devctl_rec(
            rtk, ctrl_state, devctl_ring, abi::DEVCTL_IMPORT_GLOBALS, 0,
        )?;
        let allow_idle = self.spec.has_flag(CHIP_F_IDLE_POWER_OFF);
        self.classic_write_globals(&[(0x30, u32::from(allow_idle))]);
        self.submit_classic_devctl_rec(
            rtk, ctrl_state, devctl_ring, abi::DEVCTL_IDLE_POWER_OFF, u32::from(allow_idle),
        )?;
        self.send_classic_devctl_doorbell(rtk, recv_db)?;
        for _ in 0..20 {
            if self.crashed.load(Ordering::Acquire) != 0 { return Err(EIO); }
            fsleep(Delta::from_micros(1000));
        }
        self.register_classic_context(self.spec.is_classic_g15())?;
        let top = power::top_of(opp.count as u32);
        if let Some(owned) = self.init_store.lock().as_ref() {
            if !owned.data.policy.cpu.is_null() && owned.data.policy.size >= 0x100 {
                store_ptr(&self.classic_globals_cpu, owned.data.policy.cpu);
            }
        }
        {
            let mut p = self.classic_power.lock();
            p.gov = Governor::new(top);
            p.clpc_busy.clear_active();
            p.ready = true;
        }
        if allow_idle {
            if let Err(e) = shim::set_auto_pm(self.raw_dev, true) {
                if let Some(dev) = self.dev() {
                    dev_warn!(dev, "PMGR automatic PM not enabled: {:?}\n", e);
                }
            }
        }
        if let Some(dev) = self.dev() {
            dev_info!(dev,
                "Classic 27.2 p-state governed from S{} to S{} ({} to {} MHz), S1 until the first work\n",
                power::FLOOR, top, opp.freq_mhz[power::FLOOR as usize], opp.freq_mhz[top as usize],
            );
        }
        Ok(())
    }

    fn classic_write_globals(&self, words: &[(usize, u32)]) {
        let store = self.init_store.lock();
        let Some(ref owned) = *store else { return; };
        let glob = owned.data.policy;
        if glob.cpu.is_null() { return; }
        for &(off, val) in words {
            if off + 4 > glob.size { continue; }
            // SAFETY: `policy` (`globals`) is a live coherent DMA buffer of `size` bytes.
            unsafe {
                core::ptr::write_volatile(glob.cpu.add(off).cast::<u32>(), val.to_le());
                shim::clean_range(glob.cpu.add(off & !63), 64);
            }
        }
        shim::dsb_sy();
    }

    fn register_classic_context(&self, is_g15s: bool) -> Result {
        // Page 0 holds the device-lifetime ASC-cached sched_ctx (0x443, WB); pages 1..4 stay
        // uncached (0x44b) for the one-shot registration queue and boot poll.
        let reg = self.pool.alloc_raw_with(0x10000, false, true, classic_boot_reg_pte)?;
        let base_va = reg.gpu_va;
        let sched_ctx_va = base_va;
        let qstate_va = base_va + 0x4100;
        let job_list_va = base_va + 0x4200;
        let zero_va = base_va + 0x4300;
        let barrier_va = base_va + 0x4400;
        let ring_va = base_va + 0x4800;
        let qinfo_va = base_va + 0x6000;
        // SAFETY: `reg.cpu` is a 64 KiB coherent DMA allocation.
        unsafe {
            let buf = core::slice::from_raw_parts_mut(reg.cpu, 0x10000);
            buf.fill(0);
            crate::cmd::encode_classic_sched_ctx(&mut buf[0x0000..0x0038]);
            put_u32(buf, 0x4100 + 0x50, 256); /* qstate.CAP */
            put_u64(buf, 0x4200 + 0x08, job_list_va); /* job_list.SELF */
            put_u32(buf, 0x4400, 4); /* BARRIER op */
            put_u64(buf, 0x4400 + 0x04, zero_va);
            put_u64(buf, 0x4400 + 0x0c, zero_va);
            put_u32(buf, 0x4400 + 0x20, 0x80);
            put_u64(buf, 0x4800, barrier_va); /* ring[0] */
            crate::cmd::encode_classic_qinfo(
                &mut buf[0x6000..0x6000 + 0x24c0], is_g15s, qstate_va, ring_va, job_list_va,
                qinfo_va, sched_ctx_va,
            );
        }
        reg.clean_all();
        // SAFETY: `reg.cpu` is valid; publish qstate.WRITE = 1 after ring[0].
        unsafe {
            core::ptr::write_volatile(reg.cpu.add(0x4100 + 0x40).cast::<u32>(), 1u32.to_le());
        }
        reg.clean_range(0x4100, 0x60);
        let mut room = self.reserve_room(SubmitRing::Classic(0), 1)?;
        self.submit_classic_work(&mut room, qinfo_va, 1, 0, true)?;
        let mut ctx_word = 0u32;
        self.poll_boot(2000, 1000, || {
            self.drain_events_hardirq();
            shim::flush_inval_range(reg.cpu, 0x40);
            // SAFETY: `reg.cpu` covers sched_ctx (+0x0000) and qstate (+0x4100).
            let (ctx, qread) = unsafe {
                shim::flush_inval_range(reg.cpu.add(0x4100), 0x60);
                (rd_u32(reg.cpu), rd_u32(reg.cpu.add(0x4130)))
            };
            ctx_word = ctx;
            (ctx & 0xff) != 0xff && ((ctx >> 8) & 0xff) != 0xff
                && ((ctx >> 16) & 0xff) == 4 && qread == 1
        })?;
        self.classic_sched_ctx_va.store(sched_ctx_va, Ordering::Release);
        *self.classic_boot_graph.lock() = Some(reg);
        if let Some(dev) = self.dev() {
            dev_info!(
                dev, "Classic 27.2 scheduler context registered (sched_ctx={:#x}, state={:#x})\n",
                sched_ctx_va, ctx_word,
            );
        }
        Ok(())
    }

    fn submit_classic_devctl_rec(
        &self, rtk: *mut bindings::apple_rtkit, ctrl_state: *mut FwRingState,
        devctl_ring: *mut FwDevctlRec, opcode: u32, arg0: u32,
    ) -> Result {
        if devctl_ring.is_null() || ctrl_state.is_null() { return Ok(()); }
        let target = {
            let mut tx = self.classic_tx.lock();
            let slot = (tx.devctl_prod & 0xff) as usize;
            // SAFETY: `slot < 256` inside 256-slot devctl ring.
            unsafe {
                let rec = devctl_ring.add(slot);
                core::ptr::write_bytes(rec, 0, 1);
                core::ptr::write_volatile(&raw mut (*rec).opcode, opcode.to_le());
                core::ptr::write_volatile(&raw mut (*rec).arg0, arg0.to_le());
                shim::clean_range(rec.cast::<u8>(), core::mem::size_of::<FwDevctlRec>());
                tx.devctl_prod = tx.devctl_prod.wrapping_add(1);
                self.classic_set_generation(tx.devctl_prod);
                core::ptr::write_volatile(&raw mut (*ctrl_state).producer, tx.devctl_prod.to_le());
                shim::clean_range(ctrl_state.cast::<u8>(), core::mem::size_of::<FwRingState>());
            }
            tx.devctl_prod
        };
        self.send_classic_devctl_doorbell(rtk, regs::RTKIT_DB_DEVCTL_27_2)?;
        self.wait_classic_devctl(ctrl_state, core::ptr::null_mut(), target, false)
    }

    fn send_classic_devctl_doorbell(&self, rtk: *mut bindings::apple_rtkit, msg: u64) -> Result {
        // SAFETY: `rtk` is live.
        unsafe { rtkit_send(rtk, regs::EP_DOORBELL, msg) }
    }

    fn wait_classic_devctl(
        &self, ctrl_state: *mut FwRingState, ready_word: *mut u32, target: u32, check_ready: bool,
    ) -> Result {
        if ctrl_state.is_null() { return Ok(()); }
        let is_ring_hdr = self.spec.has_classic_ring_header_tx();
        let mut stable_ms = 0u32;
        self.poll_boot(1000, 1000, || {
            shim::flush_inval_range(ctrl_state.cast::<u8>(), core::mem::size_of::<FwRingState>());
            // SAFETY: `ctrl_state` and `ready_word` are valid coherent pointers.
            let (cons, comp, ready) = unsafe {
                let c = u32::from_le(core::ptr::read_volatile(&raw const (*ctrl_state).consumer));
                let k = if is_ring_hdr {
                    rd_u32(ctrl_state.cast::<u8>().add(8))
                } else {
                    u32::from_le(core::ptr::read_volatile(&raw const (*ctrl_state).completion))
                };
                let r = if check_ready && !ready_word.is_null() {
                    shim::flush_inval_range(ready_word.cast::<u8>(), 4);
                    rd_u32(ready_word.cast())
                } else { 1 };
                (c, k, r)
            };
            if cons >= target && comp >= target && ready == 1 {
                if !check_ready { return true; }
                stable_ms += 1;
                stable_ms >= 50
            } else {
                stable_ms = 0;
                false
            }
        })
    }

    fn t8142_power_on_gfx(&self) {
        const PS_CLEAR: u32 = 0x1000_1f0f;
        const PS_ACTIVE: u32 = 0xf;
        if self.sgx_base.is_null() || self.sgx_size <= (regs::SGX_T8142_PS_GFX + 4) as u64 {
            return;
        }
        // SAFETY: bounds checked above (`sgx_size > SGX_T8142_PS_GFX + 4`).
        let ps = unsafe { self.sgx_base.add(regs::SGX_T8142_PS_GFX).cast::<u32>() };
        // SAFETY: `ps` is a live MMIO register inside the mapped SGX BAR.
        let cur = unsafe { core::ptr::read_volatile(ps) };
        if ((cur >> 4) & 0xf) == PS_ACTIVE && (cur & (1 << 28)) == 0 {
            return;
        }
        // SAFETY: writes T8142 PMGR GFX power-state register to active with auto-PM off.
        unsafe { core::ptr::write_volatile(ps, (cur & !PS_CLEAR) | PS_ACTIVE) };
        shim::dsb_sy();
        for _ in 0..200 {
            // SAFETY: reads T8142 PMGR GFX power-state register.
            if ((unsafe { core::ptr::read_volatile(ps) } >> 4) & 0xf) == PS_ACTIVE {
                break;
            }
            fsleep(Delta::from_micros(100));
        }
    }

    fn sksm_preboot_hw_setup(&self) {
        if self.spec.is_j813_forms() && !self.sgx_base.is_null() {
            self.t8142_power_on_gfx();
            if self.spec.has_flag(CHIP_F_M5_FW_PREP)
                && self.sgx_size > (regs::SGX_G17_M5_PREP + 4) as u64 {
                self.sgx_rmw32(regs::SGX_G17_M5_PREP, 0, 1, false);
            }
            shim::dsb_sy();
        }
        if self.spec.has_flag(CHIP_F_FABRIC_BRIDGE) && !self.sgx_base.is_null()
            && self.sgx_size >= (regs::SGX_G17_BRIDGE_CTRL_1 + 4) as u64 {
            for off in [regs::SGX_G17_BRIDGE_CTRL_0, regs::SGX_G17_BRIDGE_CTRL_1] {
                self.sgx_rmw32(off, 0, 1, false);
            }
            shim::dsb_sy();
        }
    }

    fn sksm_postboot_hw_setup(&self) {
        if self.sgx_base.is_null() || self.spec.is_j813_forms() { return; }
        if self.spec.has_flag(CHIP_F_M5_FW_PREP)
            && self.sgx_size > (regs::SGX_G17_M5_PREP + 4) as u64 {
            self.sgx_rmw32(regs::SGX_G17_M5_PREP, 0, 1, false);
        }
        if sksm_gating_clear_stage(self.spec) == SksmGatingClear::PostInit
            && self.sgx_size > (regs::SGX_G17_GATING_CTRL + 4) as u64 {
            self.sgx_rmw32(regs::SGX_G17_GATING_CTRL, 0x6, 0, false);
        }
        shim::dsb_sy();
    }

    fn reset_sksm_statistics(&self) {
        for cutoff in &self.pstate.cutoff { cutoff.store(STATS_NO_CUTOFF, Ordering::Relaxed); }
        self.pstate.powered.store(true, Ordering::Relaxed);
        self.pstate.end_epoch(false);
        self.last_report_drain_ns.store(0, Ordering::Relaxed);
    }

    fn start_sksm_eps(rtk: *mut bindings::apple_rtkit) -> Result {
        // SAFETY: `rtk` is live.
        unsafe {
            to_result(bindings::apple_rtkit_start_ep(rtk, regs::EP_FIRMWARE))?;
            to_result(bindings::apple_rtkit_start_ep(rtk, regs::EP_DOORBELL))
        }
    }

    fn start_sksm_asc(
        rtk: *mut bindings::apple_rtkit, mbox: *mut AppleMbox, asc: Option<&IoRegion>,
        start_eps: bool,
    ) -> Result {
        // SAFETY: `rtk` is live.
        unsafe { bindings::apple_rtkit_set_recv_enabled(rtk, true) };
        if !mbox.is_null() {
            shim::mbox_start_cpu(mbox)?;
        } else if let Some(asc) = asc.filter(|a| a.size >= (regs::ASC_CPU_CONTROL + 4) as u64) {
            let v = asc.read32(regs::ASC_CPU_CONTROL);
            asc.write32(regs::ASC_CPU_CONTROL, v | regs::ASC_CPU_RUN);
        }
        // SAFETY: `rtk` is live.
        unsafe { to_result(bindings::apple_rtkit_wake(rtk))? };
        if start_eps {
            Self::start_sksm_eps(rtk)?;
        }
        Ok(())
    }

    fn boot_sksm(&self, topo: &Topology, opp: &OppTable, asc: &IoRegion) -> Result {
        let dual_asc = self.spec.has_flag(CHIP_F_DUAL_ASC);
        let await_ack = self.spec.has_flag(CHIP_F_SKSM_AWAIT_ACK);
        let j813 = sksm_j813_defer_eps(self.spec);
        self.sksm_preboot_hw_setup();
        let rtk_pri = self.init_rtkit_instance(0, false, false)?;
        let rtk_sec = dual_asc.then(|| self.init_rtkit_instance(1, true, false)).transpose()?;
        if j813 {
            if let Some(sec) = rtk_sec { Self::start_sksm_asc(sec, self.mbox_sec, None, false)?; }
            Self::start_sksm_asc(rtk_pri, self.mbox_pri, Some(asc), false)?;
            if sksm_gating_clear_stage(self.spec) == SksmGatingClear::PostAsc
                && !self.sgx_base.is_null()
                && self.sgx_size > (regs::SGX_G17_GATING_CTRL + 4) as u64 {
                self.sgx_rmw32(regs::SGX_G17_GATING_CTRL, 0x6, 0, false);
                shim::dsb_sy();
            }
        } else {
            Self::start_sksm_asc(rtk_pri, self.mbox_pri, Some(asc), true)?;
            if let Some(sec) = rtk_sec { Self::start_sksm_asc(sec, self.mbox_sec, None, true)?; }
        }
        /* 5. Adopt PublishedRoots L1[2] BEFORE allocating & mapping InitData */
        if self.spec.uat_mode == UatMode::PublishedRoots {
            let (roots, fw_l2) = self.uat.post_wake_adopt_published_roots()?;
            if let Some(dev) = self.dev() {
                dev_info!(
                    dev, "UAT PublishedRoots adopted: root[0..2]={:#x} {:#x} {:#x} (fw_l2={:#x})\n",
                    roots[0], roots[1], roots[2], fw_l2,
                );
            }
        }
        let is_v26b123 = self.spec.is_sksm_v26b123();
        self.pool.reset_cached_released();
        let owned = self.alloc_and_init_sksm(topo, opp)?;
        let (root_va, log_va, pri_ctrl, sec_ctrl, ready_word) = (
            owned.data.root.gpu_va, owned.data.log_buf.gpu_va, owned.data.pri_ctrl_state,
            owned.data.sec_ctrl_state, owned.data.ready_ctrl_word,
        );
        self.publish_init_ptrs(&owned.data);
        let publish_stats = |ev: *mut FwRingState, tr: &AtomicU64, st: &AtomicU64| {
            let s = ev.cast::<u8>();
            let at = |off| if s.is_null() { 0 } else { s.wrapping_add(off) as usize as u64 };
            tr.store(at(0x200), Ordering::Release);
            st.store(at(0x240), Ordering::Release);
        };
        publish_stats(owned.data.event_state, &self.trace_state_ptr, &self.stats_state_ptr);
        publish_stats(
            owned.data.sec_event_state, &self.sec_trace_state_ptr, &self.sec_stats_state_ptr,
        );
        self.reset_sksm_statistics();
        *self.init_store.lock() = Some(owned);
        self.uat.sync_and_mirror();
        self.sksm_postboot_hw_setup();
        if j813 {
            /* Publish T8142 crashlog buffers (0x8000 each) in secondary-then-primary order. */
            if let Some(sec) = rtk_sec {
                // SAFETY: `sec` is live and `log_va` is a mapped 64 KiB FW buffer.
                unsafe {
                    rtkit_send(sec, regs::EP_CRASHLOG, regs::rtkit_msg_log_buffer(log_va, 0x8000))
                }?;
            }
            // SAFETY: `rtk_pri` is live and `log_va + 0x8000` is mapped.
            unsafe {
                rtkit_send(
                    rtk_pri, regs::EP_CRASHLOG, regs::rtkit_msg_log_buffer(log_va + 0x8000, 0x8000),
                )
            }?;
            if let Some(sec) = rtk_sec {
                Self::start_sksm_eps(sec)?;
                self.send_sksm_initdata(sec, root_va + 0x8000, await_ack)?;
                // SAFETY: `sec` is live during boot.
                let _ = unsafe {
                    rtkit_send_raw(sec, regs::EP_DOORBELL, regs::RTKIT_MSG_POWER_ON_DONE)
                };
            }
            Self::start_sksm_eps(rtk_pri)?;
            self.send_sksm_initdata(rtk_pri, root_va, await_ack)?;
            // SAFETY: `rtk_pri` is live during boot.
            let _ = unsafe {
                rtkit_send_raw(rtk_pri, regs::EP_DOORBELL, regs::RTKIT_MSG_POWER_ON_DONE)
            };
            for rtk in [Some(rtk_pri), rtk_sec].into_iter().flatten() {
                // SAFETY: both RTKit instances are live during boot.
                let _ = unsafe {
                    rtkit_send_raw(rtk, regs::EP_DOORBELL, regs::RTKIT_MSG_POWER_ON_DONE)
                };
            }
        } else {
            self.send_sksm_initdata(rtk_pri, root_va, await_ack)?;
            if is_v26b123 {
                return self.poll_boot(3000, 1000, || {
                    if ready_word.is_null() { return false; }
                    shim::flush_inval_range(ready_word.cast::<u8>(), 4);
                    // SAFETY: `ready_word` is `priv_cluster + STATUS_A_OFF + 0x14`.
                    unsafe { rd_u32(ready_word.cast()) == 1 }
                });
            }
            if let Some(sec) = rtk_sec {
                self.send_sksm_initdata(sec, root_va + 0x8000, await_ack)?;
            }
            if await_ack {
                for rtk in [Some(rtk_pri), rtk_sec].into_iter().flatten() {
                    // SAFETY: both RTKit instances are live during boot.
                    let _ = unsafe {
                        rtkit_send_raw(rtk, regs::EP_DOORBELL, regs::RTKIT_MSG_POWER_ON_DONE)
                    };
                }
            }
        }
        let retired = |ctrl: *mut FwRingState| {
            if ctrl.is_null() { return true; }
            shim::flush_inval_range(ctrl.cast::<u8>(), core::mem::size_of::<FwRingState>());
            // SAFETY: both controllers point into live coherent ring state during boot.
            unsafe {
                u32::from_le(core::ptr::read_volatile(&raw const (*ctrl).consumer)) == 1
                    && u32::from_le(core::ptr::read_volatile(&raw const (*ctrl).completion)) == 1
            }
        };
        self.poll_boot(100, 1000, || retired(pri_ctrl) && (!dual_asc || retired(sec_ctrl)))
            .inspect_err(|&e| {
                if e == ETIMEDOUT {
                    if let Some(dev) = self.dev() {
                        dev_err!(dev, "Firmware did not retire its opening records\n");
                    }
                }
            })
    }

    fn send_sksm_initdata(
        &self, rtk: *mut bindings::apple_rtkit, root_va: u64, await_ack: bool,
    ) -> Result {
        if self.crashed.load(Ordering::Acquire) != 0 { return Err(EIO); }
        if await_ack { self.init_acked.store(false, Ordering::Release); }
        // SAFETY: `rtk` is live.
        unsafe { rtkit_send(rtk, regs::EP_FIRMWARE, regs::rtkit_msg_initdata(root_va)) }?;
        if await_ack {
            return self.poll_boot(4000, 500, || self.init_acked.load(Ordering::Acquire));
        }
        if self.crashed.load(Ordering::Acquire) != 0 { Err(EIO) } else { Ok(()) }
    }

    fn handle_msg_irq(&self, is_secondary: bool, ep: u8, msg: u64) -> bool {
        if ep != regs::EP_FIRMWARE { return false; }
        if (msg >> 48) == regs::RTKIT_MSG_INITDATA_ACK {
            self.init_acked.store(true, Ordering::Release);
            return true;
        }
        if msg == regs::RTKIT_MSG_EVENTS {
            shim::trace_irq(0, is_secondary, ep, msg);
            if self.spec.is_classic() {
                self.drain_event_ring_hardirq(is_secondary);
            } else { self.drain_events_hardirq(); }
            shim::trace_irq(1, is_secondary, ep, msg);
            return true;
        }
        false
    }

    fn drain_events_hardirq(&self) {
        if self.sksm_parked.load(Ordering::Acquire) { return; }
        {
            let _guard = self.event_lock.lock();
            if self.sksm_parked.load(Ordering::Acquire) { return; }
            let mut retired_mask = self.drain_one_event_ring_locked(false);
            if self.sec_event_state_ptr.load(Ordering::Acquire) != 0 {
                retired_mask |= self.drain_one_event_ring_locked(true);
            }
            if !self.spec.is_classic() { self.retire_ready_sksm_slots_locked(retired_mask); }
        }
        self.finish_event_pass_hardirq();
    }

    #[inline]
    pub(crate) fn note_slot_active(&self, ev: u32) {
        self.active_slots.set(ev);
    }

    #[inline]
    pub(crate) fn clear_slot_if_idle(&self, ev: u32, slot: &StampSlot) {
        self.active_slots.clear(ev);
        if slot.in_flight() != 0 {
            self.active_slots.set(ev);
        }
    }

    #[inline]
    fn any_active_in_flight_locked(&self, slots: &[Option<SlotEntry>; MAX_QIDS as usize]) -> bool {
        for idx in self.active_slots.snapshot().iter() {
            let Some(ent) = slots[idx].as_ref() else {
                self.active_slots.clear(idx as u32);
                continue;
            };
            if ent.slot.in_flight() > 0 {
                return true;
            }
            self.clear_slot_if_idle(idx as u32, &ent.slot);
        }
        false
    }

    fn retire_ready_sksm_slots_locked(&self, skip_mask: u128) {
        const_assert!(MAX_QIDS <= u128::BITS);
        let active = self.active_slots.snapshot_without_u128(skip_mask);
        if active.is_empty() { return; }
        let has_ready = {
            let slots = self.slots.lock();
            active.iter().any(|idx| {
                let Some(ent) = slots[idx].as_ref() else {
                    self.active_slots.clear(idx as u32);
                    return false;
                };
                if ent.slot.in_flight() == 0 {
                    self.clear_slot_if_idle(idx as u32, &ent.slot);
                    return false;
                }
                let hw_stamp = Self::completion_stamp(ent);
                let delta = (hw_stamp as u32).wrapping_sub(ent.slot.retired_lockless() as u32)
                    & 0x00ff_ffff;
                delta != 0 && delta < 0x0080_0000
            })
        };
        if !has_ready { return; }
        self.fold_compute_records(&[0; 4]);
        let gpu_ts = shim::timer_counter();
        let now_ns = crate::fence::now_ns();
        let slots = self.slots.lock();
        let mut retired = 0u32;
        for idx in self.active_slots.snapshot_without_u128(skip_mask).iter() {
            let Some(ent) = slots[idx].as_ref() else {
                self.active_slots.clear(idx as u32);
                continue;
            };
            if ent.slot.in_flight() == 0 {
                self.clear_slot_if_idle(idx as u32, &ent.slot);
                continue;
            }
            let hw_stamp = Self::completion_stamp(ent);
            let delta = (hw_stamp as u32).wrapping_sub(ent.slot.retired_lockless() as u32)
                & 0x00ff_ffff;
            if delta == 0 || delta >= 0x0080_0000 { continue; }
            let asid = ent.asid;
            retired += ent.slot.retire_hardirq_with_feed(hw_stamp, gpu_ts, |start, end| {
                    self.feed.note(asid, start, end, now_ns);
                });
            if ent.slot.in_flight() == 0 {
                self.clear_slot_if_idle(idx as u32, &ent.slot);
            }
        }
        let drained = retired != 0 && !self.any_active_in_flight_locked(&slots);
        drop(slots);
        if drained { self.maybe_clear_pmp_gpu_busy(); }
        if retired != 0 { self.note_m5_busy(); }
    }

    fn drain_event_ring_hardirq(&self, is_secondary: bool) { {
            let _guard = self.event_lock.lock();
            if self.sksm_parked.load(Ordering::Acquire) { return; }
            let _ = self.drain_one_event_ring_locked(is_secondary);
        }
        self.finish_event_pass_hardirq();
    }

    fn drain_one_event_ring_locked(&self, is_secondary: bool) -> u128 {
        const_assert!(MAX_QIDS <= u128::BITS);
        let (st, ring) = if is_secondary {
            (
                load_ptr::<FwRingState>(&self.sec_event_state_ptr),
                load_ptr::<FwEventRecord>(&self.sec_event_ring_ptr),
            )
        } else {
            (
                load_ptr::<FwRingState>(&self.event_state_ptr),
                load_ptr::<FwEventRecord>(&self.event_ring_ptr),
            )
        };
        if st.is_null() || ring.is_null() { return 0; }
        let classic = self.spec.is_classic();
        let mut retired_mask = 0u128;
        // SAFETY: `st` and `ring` are valid device-lifetime 256-slot event rings.
        unsafe {
            let mut cons = u32::from_le(core::ptr::read_volatile(&raw const (*st).consumer));
            let mut prod = u32::from_le(core::ptr::read_volatile(&raw const (*st).producer));
            shim::dsb_ld();
            let mut gpu_ts = shim::timer_counter();
            let mut processed = 0u32;
            loop {
                let batch_start = cons;
                while cons != prod && processed < 256 {
                    let idx = (cons & 0xff) as usize;
                    let Some((tag, words)) = take_event(
                        ring.add(idx), &raw mut (*st).consumer, &mut cons, classic,
                        |req| self.sksm_tvb_queue.lock().enqueue(req),
                    ) else {
                        processed = 256;
                        break;
                    };
                    if tag == abi::EVENT_TAG_STAMP {
                        let [w0, w1, w2, w3, ..] = words;
                        let events = [w0, w1, w2, w3];
                        self.fold_compute_records(&events);
                        for (w, &mask) in events.iter().enumerate() {
                            let mut bits = mask;
                            while bits != 0 {
                                let b = bits.trailing_zeros();
                                bits &= bits - 1;
                                let ev = (w as u32) * 32 + b;
                                let retired = self.retire_qid_hardirq(ev, gpu_ts);
                                if retired != 0 && ev < MAX_QIDS { retired_mask |= 1u128 << ev; }
                            }
                        }
                    } else if !classic && tag == abi::EVENT_TAG_TVB_GROW {
                        queue_work(&self.sksm_event_work);
                    } else if !classic && tag == abi::EVENT_TAG_CTX_KILLED {
                        let [w0, w1, w2, w3, ..] = words;
                        let c0 = u64::from(w0) | (u64::from(w1) << 32);
                        let c1 = u64::from(w2) | (u64::from(w3) << 32);
                        {
                            let mut kc = self.killed_cookies.lock();
                            for c in [c0, c1] {
                                if c != 0 {
                                    let idx = kc.head & 63;
                                    kc.ring[idx] = c;
                                    kc.head = kc.head.wrapping_add(1);
                                }
                            }
                        }
                        queue_work(&self.sksm_event_work);
                    } else if !classic && tag == abi::EVENT_TAG_FAULT {
                        self.sksm_event7_hardirq(&words, gpu_ts);
                    } else if tag == abi::EVENT_TAG_RESTART {
                        let [w0, w1, w2, w3, ..] = words;
                        let read_fault = || {
                            let read = |off| {
                                core::ptr::read_volatile(self.sgx_base.add(off).cast::<u64>())
                            };
                            let (i0, a0) = (read(0xd8c0), read(0xd8c8));
                            if i0 != 0 || a0 != 0 || !self.spec.is_sksm_v26b123() {
                                return (i0, a0);
                            }
                            let sel_ptr = self.sgx_base.add(0xd800).cast::<u64>();
                            let saved = core::ptr::read_volatile(sel_ptr);
                            let mut out = (i0, a0);
                            for bank in 0u64..2 {
                                core::ptr::write_volatile(sel_ptr, (saved & !1) | bank);
                                let (fi, fa) = (read(0xd8c0), read(0xd8c8));
                                if fi != 0 || fa != 0 {
                                    out = (fi, fa);
                                    break;
                                }
                            }
                            core::ptr::write_volatile(sel_ptr, saved);
                            out
                        };
                        let (finfo, faddr) = if self.sgx_base.is_null() || self.sgx_size <= 0xd8d0 {
                            (0, 0)
                        } else if self.spec.has_flag(CHIP_F_IDLE_POWER_OFF) {
                            self.uat
                                .while_gpu_powered(CLASSIC_HANDOFF_POWERED, read_fault)
                                .unwrap_or((0, 0))
                        } else { read_fault() };
                        if let Some(dev) = self.dev().filter(|_| self.allow_fw_event_log()) {
                            dev_warn!(dev,
                                "fw event tag={} w=[{:#x},{:#x},{:#x},{:#x}] fault_info={:#x} fault_addr={:#x}\n",
                                tag, w0, w1, w2, w3, finfo, faddr,
                            );
                        }
                        self.fault_count.fetch_add(1, Ordering::Relaxed);
                        self.classic_last_fault_info.store(finfo, Ordering::Release);
                        self.classic_last_fault_addr.store(faddr, Ordering::Release);
                        let blamed_qid = restart_blamed_qid(w2);
                        let (blamed_gen, fault_gen) = {
                            let slots = self.slots.lock();
                            let blamed = slots.iter().enumerate()
                                .filter_map(|(q, e)| e.as_ref().map(|e| (q, e)))
                                .find(|(q, e)| {
                                    blamed_qid >= 0 && (*q as u32 == w2 || e.aux_qid == w2)
                                })
                                .map_or(0, |(_, e)| e.reg_gen);
                            (blamed, self.slot_reg_gen.load(Ordering::Relaxed))
                        };
                        self.classic_last_blamed_gen.store(blamed_gen, Ordering::Release);
                        self.classic_last_fault_gen.store(fault_gen, Ordering::Release);
                        self.classic_last_blamed_qid.store(blamed_qid, Ordering::Release);
                        queue_work(&self.classic_recovery_work);
                    } else {
                        if let Some(dev) = self.dev()
                            .filter(|_| classic || self.allow_fw_event_log())
                        {
                            let w = words;
                            dev_warn!(dev,
                                "fw event tag={} w=[{:#x} {:#x} {:#x} {:#x} {:#x} {:#x} {:#x} {:#x} {:#x} {:#x} {:#x} {:#x} {:#x} {:#x} {:#x} {:#x} {:#x}]\n",
                                tag, w[0], w[1], w[2], w[3], w[4], w[5], w[6], w[7], w[8], w[9],
                                w[10], w[11], w[12], w[13], w[14], w[15], w[16],
                            );
                        }
                        if classic { self.fail_stop("unexpected firmware event"); }
                    }
                    processed += 1;
                }
                if classic && cons != batch_start {
                    core::ptr::write_volatile(&raw mut (*st).consumer, cons.to_le());
                    shim::dsb_sy();
                }
                if processed >= 256 { break; }
                prod = u32::from_le(core::ptr::read_volatile(&raw const (*st).producer));
                if prod == cons { break; }
                shim::dsb_ld();
                gpu_ts = shim::timer_counter();
            }
        }
        retired_mask
    }

    fn finish_event_pass_hardirq(&self) {
        const REPORT_DRAIN_NS: u64 = 20_000_000;
        let now_ns = crate::fence::now_ns();
        let last_drain = self.last_report_drain_ns.load(Ordering::Relaxed);
        if (last_drain == 0 || now_ns.saturating_sub(last_drain) >= REPORT_DRAIN_NS)
            && !self.stats_draining.swap(true, Ordering::Acquire) {
            self.last_report_drain_ns.store(now_ns, Ordering::Relaxed);
            for ptr in [&self.trace_state_ptr, &self.sec_trace_state_ptr] {
                let st = load_ptr::<FwRingState>(ptr);
                if !st.is_null() {
                    // SAFETY: published trace ring state is a device-lifetime `FwRingState`.
                    unsafe { self.drain_trace_ring(st) };
                }
            }
            for (role, ptr) in self.stats_states().enumerate() {
                let st = load_ptr::<FwRingState>(ptr);
                if !st.is_null() {
                    // SAFETY: a published stats ring state is a valid device-lifetime
                    // `FwRingState`, followed by its ring on SKSM.
                    unsafe { self.drain_stats_ring(st, role) };
                }
            }
            self.stats_draining.store(false, Ordering::Release);
        }
        self.progress.notify();
        self.sweep_quarantine_soon();
        self.maybe_queue_feed_work();
    }

    fn maybe_queue_feed_work(&self) {
        let mut queue = self.feed.take_pending();
        if !queue {
            if let Some(rx_min) = self.spec.gpu_bound_rx_util_min {
                let now = crate::fence::now_ns();
                let want_rx = if self.feed.gpu_bound(now) { rx_min } else { -1 };
                if self.rx_util_applied.load(Ordering::Relaxed) != want_rx { queue = true; }
            }
        }
        if queue {
            let w = load_ptr::<shim::WorkCtx>(&self.feed_work);
            let _ = shim::work_queue(w);
        }
    }

    fn sync_g17p_rx_util_min(&self, now_ns: u64) {
        let Some(rx_min) = self.spec.gpu_bound_rx_util_min else { return; };
        let want = if self.feed.gpu_bound(now_ns) { rx_min } else { -1 };
        if self.rx_util_applied.load(Ordering::Relaxed) == want { return; }
        if let Some(rtk) = self.acquire_rtk_pri() {
            if shim::rtkit_set_rx_util_min(rtk.ptr, want) == 0 {
                self.rx_util_applied.store(want, Ordering::Relaxed);
            }
        }
    }

    fn run_feed_work(&self) {
        const POLL_MS: i64 = 2;
        let qos = load_ptr::<shim::FeedQosCtx>(&self.feed_qos);
        loop {
            let now = crate::fence::now_ns();
            if self.feed.wanted(now) {
                let _ = shim::feed_qos_apply(qos, true);
                self.sync_g17p_rx_util_min(now);
                fsleep(Delta::from_millis(POLL_MS));
                continue;
            }
            let _ = shim::feed_qos_apply(qos, false);
            self.feed.active.store(false, Ordering::SeqCst);
            let now2 = crate::fence::now_ns();
            if self.feed.wanted(now2) && !self.feed.active.swap(true, Ordering::AcqRel) {
                continue;
            }
            self.sync_g17p_rx_util_min(now2);
            return;
        }
    }

    pub(crate) fn backlog_util_min(&self) -> u32 { self.backlog_util_min }
    pub(crate) fn backlog_pool(&self) -> &Arc<shim::BacklogPool> {
        &self.backlog_pool
    }

    pub(crate) fn syncobj_wait_hint(&self) -> Option<(u32, u32)> {
        if !cfg!(CONFIG_UCLAMP_TASK) { return None; }
        let now = crate::fence::now_ns();
        Some((
            self.wait_util_min,
            syncobj_wait_hint_ms(self.feed.wanted(now), self.feed.bound(now)),
        ))
    }

    fn sweep_quarantine_soon(&self) {
        if self.sksm_quarantine_waiting.sweep_due() { queue_work(&self.sksm_event_work); }
        if self.classic_quarantine_waiting.sweep_due() { queue_work(&self.classic_reclaim_work); }
    }

    pub(crate) fn request_event_pass(&self) {
        let w: *mut shim::WorkCtx = load_ptr(&self.event_pass_work);
        if !w.is_null() { let _ = shim::work_queue(w); }
    }

    pub(crate) fn progress_observe(&self) -> u64 { self.progress.observe() }

    pub(crate) fn progress_wait(&self, observed: u64, slice_ns: u64) -> Result<Option<Fence>> {
        self.progress.wait(observed, slice_ns)
    }

    pub(crate) fn progress_notify(&self) { self.progress.notify(); }

    fn stats_states(&self) -> impl Iterator<Item = &AtomicU64> {
        [&self.stats_state_ptr, &self.sec_stats_state_ptr].into_iter()
    }

    /// # Safety
    ///
    /// `st` is a valid device-lifetime `FwRingState`.
    unsafe fn drain_trace_ring(&self, st: *mut FwRingState) {
        const TRACE_RECORDS: u32 = 512;
        // SAFETY: the caller's.
        unsafe {
            let tc = u32::from_le(core::ptr::read_volatile(&raw const (*st).consumer));
            let tp = u32::from_le(core::ptr::read_volatile(&raw const (*st).producer));
            if tc != tp && tp < TRACE_RECORDS {
                shim::dsb_ld();
                core::ptr::write_volatile(&raw mut (*st).consumer, tp.to_le());
                shim::dsb_sy();
            }
        }
    }

    /// # Safety
    ///
    /// `st` is a valid device-lifetime `FwRingState`; on SKSM its ring follows it
    /// (`note_stats_records`).
    unsafe fn drain_stats_ring(&self, st: *mut FwRingState, role: usize) {
        // SAFETY: the caller's.
        unsafe {
            let sc = u32::from_le(core::ptr::read_volatile(&raw const (*st).consumer));
            let sp = u32::from_le(core::ptr::read_volatile(&raw const (*st).producer));
            if sc != sp && sp < STATS_RECORDS {
                shim::dsb_ld();
                if self.state_mhz.is_some() && sc < STATS_RECORDS {
                    self.observe_stats_power();
                    self.note_stats_records(st.cast::<u8>(), role, sc, sp);
                }
                core::ptr::write_volatile(&raw mut (*st).consumer, sp.to_le());
                shim::dsb_sy();
            }
        }
    }

    fn observe_stats_power(&self) {
        if self.sgx_base.is_null() || self.sgx_size <= 0xe01004 { return; }
        // SAFETY: bounds checked above.
        let pwr = unsafe { core::ptr::read_volatile(self.sgx_base.add(0xe01000).cast::<u32>()) };
        let powered = pwr & 0xf != 0;
        if self.pstate.powered.swap(powered, Ordering::AcqRel) && powered { return; }
        self.pstate.end_epoch(!powered);
        if powered {
            for (ptr, cutoff) in self.stats_states().zip(&self.pstate.cutoff) {
                let st = load_ptr::<FwRingState>(ptr);
                if st.is_null() { continue; }
                // SAFETY: `st` is a valid device-lifetime `FwRingState`, write-combined.
                let producer =
                    u32::from_le(unsafe { core::ptr::read_volatile(&raw const (*st).producer) });
                if producer < STATS_RECORDS { cutoff.store(producer, Ordering::Relaxed); }
            }
        }
    }

    /// # Safety
    ///
    /// `state` is the SKSM statistics ring state of the firmware role `role`, `from` and `to`
    /// below [`STATS_RECORDS`].
    unsafe fn note_stats_records(&self, state: *const u8, role: usize, from: u32, to: u32) {
        let Some(cutoff) = self.pstate.cutoff.get(role) else { return; };
        let max_pstate = self.state_mhz.map_or(0, |m| m.len().saturating_sub(1) as u32);
        // SAFETY: the ring follows its state in `priv_cluster` (`STATS_RING_FROM_STATE`).
        let ring = unsafe { state.add(STATS_RING_FROM_STATE) };
        let mut i = from;
        while i != to {
            if cutoff.load(Ordering::Relaxed) == i {
                cutoff.store(STATS_NO_CUTOFF, Ordering::Relaxed);
            }
            if cutoff.load(Ordering::Relaxed) == STATS_NO_CUTOFF
                && self.pstate.powered.load(Ordering::Acquire) {
                // SAFETY: record `i < STATS_RECORDS` of the ring.
                let words = [0, 1, 3].map(|w| unsafe {
                    let rec = ring.add(i as usize * STATS_RECORD_BYTES).cast::<u32>();
                    u32::from_le(core::ptr::read_volatile(rec.add(w)))
                });
                match pstate_report(words, max_pstate) {
                    Some(Some(state)) => self.pstate.update(|_| (PSTATE_VALID << 8) | state),
                    Some(None) => self.pstate
                        .update(|v| (v & !(3 << 8)) | (PSTATE_UNAVAILABLE << 8)),
                    None => {}
                }
            }
            i = (i + 1) % STATS_RECORDS;
        }
        if cutoff.load(Ordering::Relaxed) == to {
            cutoff.store(STATS_NO_CUTOFF, Ordering::Relaxed);
        }
    }

    pub(crate) fn engine_frequency(&self) -> Option<(Option<u64>, u64)> {
        let mhz = self.state_mhz?;
        self.observe_stats_power();
        state_frequency(mhz, self.pstate.view.load(Ordering::Acquire))
    }

    fn sksm_event7_hardirq(&self, words: &[u32; 17], gpu_ts: u64) {
        self.fault_count.fetch_add(1, Ordering::Relaxed);
        let first = !self.event7_logged.swap(true, Ordering::AcqRel);
        if first || self.allow_fw_event_log() {
            if let Some(dev) = self.dev() {
                let w = words;
                dev_warn!(dev,
                    "fw event 7 w=[{:#x} {:#x} {:#x} {:#x} {:#x} {:#x} {:#x} {:#x} {:#x} {:#x} {:#x} {:#x} {:#x} {:#x} {:#x} {:#x} {:#x}]\n",
                    w[0], w[1], w[2], w[3], w[4], w[5], w[6], w[7], w[8], w[9], w[10], w[11],
                    w[12], w[13], w[14], w[15], w[16],
                );
            }
        }
        let (qid, stamp, engine) = match abi::decode_sksm_event7(
            words, self.spec.is_m5_family() || self.spec.is_sksm_v26b123(),
        ) {
            abi::SksmEvent7::ComputeFault { qid, stamp } => (qid, stamp, None),
            abi::SksmEvent7::ChannelError {
                engine, qid, stamp, ..
            } => (qid, stamp, Some(engine)),
            abi::SksmEvent7::Unknown => return,
        };
        let compute = (SKSM_COMP_QID_BASE..SKSM_COMP_QID_BASE + SKSM_COMP_GRAPH_SLOTS as u32)
            .contains(&qid) && engine.is_none_or(|e| e == abi::ENGINE_COMPUTE);
        if compute {
            let slots = self.slots.lock();
            if let Some(ent) = slots[qid as usize].as_ref() {
                ent.slot.note_compute_fault(stamp);
                // SAFETY: as in `retire_qid_hardirq`.
                let hw_stamp = unsafe { Self::read_user_stamp(ent) };
                ent.slot.retire_hardirq(hw_stamp, gpu_ts);
                if ent.slot.fail_entry(u64::from(stamp / 0x100), EIO) {
                    ent.slot.note_fault_hardirq(
                        kernel::uapi::drm_aurora_vm_status_code_DRM_AURORA_VM_STATUS_FAULT,
                    );
                    for o in slots.iter().flatten().filter(|o| o.asid == ent.asid) {
                        o.slot.kick_worker();
                    }
                }
            }
            drop(slots);
            self.maybe_clear_pmp_gpu_busy();
        }
        let Some(engine) = engine else { return; };
        let queue_va = self.sksm_queue_va[qid as usize].load(Ordering::Acquire);
        if queue_va == 0 { return; }
        let ack = ChannelAck { engine, queue_va, stamp };
        {
            let mut q = self.channel_acks.lock();
            let mut i = q.tail;
            while i != q.head {
                if q.ring[i].ack == ack { return; }
                i = (i + 1) % q.ring.len();
            }
            let next = (q.head + 1) % q.ring.len();
            if next == q.tail {
                q.overflow[qid as usize] =
                    (1u64 << 63) | (u64::from(engine) << 32) | u64::from(stamp);
            } else {
                let h = q.head;
                q.ring[h] = ChannelAckEntry { ack, qid, cursor: None, refused: false };
                q.head = next;
            }
        }
        queue_work(&self.sksm_event_work);
    }

    pub(crate) fn post_channel_error_acks(&self) {
        let _post = self.channel_ack_post.lock();
        let dev = self.dev();
        let mut retry = false;
        loop {
            let (idx, ack) = {
                let mut q = self.channel_acks.lock();
                self.refill_channel_acks(&mut q);
                let mut i = q.tail;
                let mut found = None;
                while i != q.head {
                    if q.ring[i].cursor.is_none() {
                        found = Some((i, q.ring[i].ack));
                        break;
                    }
                    i = (i + 1) % q.ring.len();
                }
                match found {
                    Some(f) => f,
                    None => break,
                }
            };
            let posted = self.sksm_devctl_post_waiting(true, |r| {
                put_u32(r, 0x00, abi::DEVCTL_CHANNEL_ERROR_ACK);
                put_u32(r, 0x04, ack.engine);
                put_u64(r, 0x08, ack.queue_va);
                put_u64(r, 0x10, u64::from(ack.stamp));
            });
            let first_refusal = {
                let mut q = self.channel_acks.lock();
                match posted {
                    Ok(next) => {
                        q.ring[idx].cursor = Some(next);
                        false
                    }
                    Err(_) => !core::mem::replace(&mut q.ring[idx].refused, true),
                }
            };
            match posted {
                Ok(_) => {
                    if let Some(dev) = dev {
                        dev_warn!(
                            dev, "channel error engine={} queue={:#x} stamp={:#x}: ack posted\n",
                            ack.engine, ack.queue_va, ack.stamp,
                        );
                    }
                }
                Err(e) => {
                    if let (Some(dev), true) = (dev, first_refusal) {
                        dev_warn!(dev,
                            "channel error engine={} queue={:#x} stamp={:#x}: ack refused ({:?}), kept pending\n",
                            ack.engine, ack.queue_va, ack.stamp, e,
                        );
                    }
                    retry = self.is_healthy();
                    break;
                }
            }
        }
        loop {
            let entry = {
                let q = self.channel_acks.lock();
                if q.tail == q.head { break; }
                q.ring[q.tail]
            };
            let Some(cursor) = entry.cursor else { break; };
            if !self.sksm_devctl_consumed(cursor) {
                retry |= self.is_healthy();
                break;
            }
            {
                let mut q = self.channel_acks.lock();
                q.tail = (q.tail + 1) % q.ring.len();
                q.consumed_at = shim::timer_counter().max(1);
                q.next_report_s = 60;
            }
            if let Some(dev) = dev {
                dev_warn!(dev,
                    "channel error ack consumed: engine={} queue={:#x} stamp={:#x}, power tally {}\n",
                    entry.ack.engine, entry.ack.queue_va, entry.ack.stamp,
                    self.sksm_power_assert_tally(),
                );
            }
        }
        let pending = {
            let q = self.channel_acks.lock();
            q.tail != q.head || q.overflow.iter().any(|&o| o != 0)
        };
        let delay = if retry || (pending && self.is_healthy()) {
            Some(CHANNEL_ACK_RETRY_MS)
        } else if self.report_cores_after_ack(dev) { Some(CHANNEL_ACK_IDLE_POLL_MS) } else { None };
        if let Some(ms) = delay {
            if !self.shutdown_done.load(Ordering::Acquire) {
                shim::delayed_work_arm(self.channel_ack_work(), ms);
            }
        }
    }

    pub(crate) fn channel_ack_pending(&self, qids: &[u32], posted_only: bool) -> bool {
        let q = self.channel_acks.lock();
        if qids.iter().any(|&qid| q.overflow.get(qid as usize).is_some_and(|&o| o != 0)) {
            return true;
        }
        let mut i = q.tail;
        while i != q.head {
            let e = &q.ring[i];
            if qids.contains(&e.qid) && (!posted_only || e.cursor.is_none()) { return true; }
            i = (i + 1) % q.ring.len();
        }
        false
    }

    fn refill_channel_acks(&self, q: &mut ChannelAcks) {
        for qid in 0..q.overflow.len() {
            let next = (q.head + 1) % q.ring.len();
            if next == q.tail { return; }
            let o = core::mem::take(&mut q.overflow[qid]);
            if o == 0 { continue; }
            let queue_va = self.sksm_queue_va[qid].load(Ordering::Acquire);
            if queue_va == 0 { continue; }
            let h = q.head;
            q.ring[h] = ChannelAckEntry {
                ack: ChannelAck {
                    engine: ((o >> 32) & 0x7fff_ffff) as u32,
                    queue_va, stamp: o as u32,
                },
                qid: qid as u32,
                cursor: None,
                refused: false,
            };
            q.head = next;
        }
    }

    fn report_cores_after_ack(&self, dev: Option<&kernel::device::Device>) -> bool {
        let (since, report_s) = {
            let q = self.channel_acks.lock();
            (q.consumed_at, q.next_report_s)
        };
        if since == 0 || self.sgx_base.is_null() || self.sgx_size <= 0xe01004 { return false; }
        // SAFETY: bounds checked above.
        let pwr = unsafe { core::ptr::read_volatile(self.sgx_base.add(0xe01000).cast::<u32>()) };
        let freq = shim::timer_freq().max(1);
        let elapsed_ms = shim::timer_counter().saturating_sub(since) * 1000 / freq;
        let elapsed_s = elapsed_ms / 1000;
        let mut q = self.channel_acks.lock();
        if q.consumed_at != since { return true; }
        if (pwr & 0xf) == 0 {
            q.consumed_at = 0;
            drop(q);
            if let Some(dev) = dev {
                dev_warn!(
                    dev, "channel error ack: GPU cores off {} ms after the last ack was consumed\n",
                    elapsed_ms,
                );
            }
            return false;
        }
        if elapsed_s >= report_s {
            q.next_report_s = report_s + 60;
            let give_up = elapsed_s >= CHANNEL_ACK_IDLE_LIMIT_S;
            if give_up { q.consumed_at = 0; }
            drop(q);
            if let Some(dev) = dev {
                dev_warn!(dev,
                    "channel error ack: GPU cores still on {} s after the last ack was consumed (power {:#x})\n",
                    elapsed_s, pwr,
                );
            }
            return !give_up;
        }
        true
    }

    #[inline]
    fn sksm_power_assert_tally_off(&self) -> usize {
        sksm_power_assert_tally_off_for(self.spec)
    }

    fn sksm_power_assert_tally(&self) -> u32 {
        let pol_cpu = load_ptr::<u8>(&self.sksm_policy_cpu);
        if pol_cpu.is_null() { return 0; }
        let tally_off = self.sksm_power_assert_tally_off();
        let _tx = self.sksm_tx.lock();
        let mut raw = [0u8; 4];
        // SAFETY: `pol_cpu` covers 0x4000 bytes (`tally_off + 4 <= 0x4000`); serialized by
        // `sksm_tx` against `inc_sksm_power_assert_tally`.
        unsafe {
            shim::flush_inval_range(pol_cpu.add(tally_off & !63), 128);
            core::ptr::copy_nonoverlapping(pol_cpu.add(tally_off), raw.as_mut_ptr(), 4);
        }
        u32::from_le_bytes(raw)
    }

    fn sksm_devctl_post(&self, asserts_power: bool, fill: impl FnOnce(&mut [u8])) -> Result<u32> {
        self.sksm_devctl_post_seq(asserts_power, fill).map(|(next, _)| next)
    }

    fn sksm_devctl_post_seq(
        &self, asserts_power: bool, fill: impl FnOnce(&mut [u8]),
    ) -> Result<(u32, u64)> {
        self.sksm_devctl_try_post(asserts_power, |r| {
            fill(r);
            Ok(())
        })
    }

    fn sksm_devctl_try_post(
        &self, asserts_power: bool, fill: impl FnOnce(&mut [u8]) -> Result,
    ) -> Result<(u32, u64)> {
        if !self.is_healthy() { return Err(EIO); }
        let Some(rtk) = self.acquire_rtk_pri() else { return Err(ENODEV); };
        let (ctrl_st, ring) = {
            let store = self.init_store.lock();
            let owned = store.as_ref().ok_or(ENODEV)?;
            (owned.data.pri_ctrl_state, owned.data.pri_devctl_ring)
        };
        if ctrl_st.is_null() || ring.is_null() { return Err(ENODEV); }
        let next = {
            let mut tx = self.sksm_tx.lock();
            let prod = tx.devctl_prod & 0xff;
            shim::flush_inval_range(ctrl_st.cast::<u8>(), core::mem::size_of::<FwRingState>());
            // SAFETY: `ctrl_st` is a valid device-lifetime `FwRingState`.
            let cons =
                unsafe { u32::from_le(core::ptr::read_volatile(&raw const (*ctrl_st).consumer)) };
            let (next, posted) = devctl_try_advance(prod, cons, tx.devctl_posted)?;
            // SAFETY: `ring` has 256 0x40-byte `FwDevctlRec` slots; `prod < 256`.
            unsafe {
                let rec = ring.add(prod as usize).cast::<u8>();
                let slice =
                    core::slice::from_raw_parts_mut(rec, core::mem::size_of::<FwDevctlRec>());
                slice.fill(0);
                fill(slice)?;
                shim::clean_range(rec, core::mem::size_of::<FwDevctlRec>());
                if asserts_power { self.inc_sksm_power_assert_tally(); }
                shim::dsb_sy();
                tx.devctl_prod = next;
                tx.devctl_posted = posted;
                core::ptr::write_volatile(&raw mut (*ctrl_st).producer, next.to_le());
                shim::clean_range(ctrl_st.cast::<u8>(), core::mem::size_of::<FwRingState>());
            }
            (next, posted)
        };
        // SAFETY: `rtk.ptr` is kept live by `RtkGuard` until after this call returns.
        unsafe { rtkit_send(rtk.ptr, regs::EP_DOORBELL, CLASSIC_DEVCTL_DB) }?;
        Ok(next)
    }

    fn sksm_devctl_post_waiting(
        &self, asserts_power: bool, fill: impl Fn(&mut [u8]),
    ) -> Result<u32> {
        let mut polls = 0u32;
        loop {
            match self.sksm_devctl_post(asserts_power, &fill) {
                Err(e) if e == EBUSY && polls < 4000 => {
                    polls += 1;
                    fsleep(Delta::from_micros(50));
                }
                r => return r,
            }
        }
    }

    pub(crate) fn sksm_control_witnessed(&self) -> u64 { self.control_progress().0 }

    fn control_progress(&self) -> (u64, u64) {
        let ctrl_st = self.pri_ctrl_state();
        if ctrl_st.is_null() { return (0, 0); }
        let tx = self.sksm_tx.lock();
        shim::flush_inval_range(ctrl_st.cast::<u8>(), core::mem::size_of::<FwRingState>());
        // SAFETY: `ctrl_st` is a valid device-lifetime `FwRingState`.
        let cons = unsafe {
            u32::from_le(core::ptr::read_volatile(&raw const (*ctrl_st).consumer))
        };
        (devctl_witnessed(tx.devctl_prod, cons, tx.devctl_posted), tx.control_released)
    }

    pub(crate) fn sksm_qos_acquire_id(&self) -> Option<u8> {
        self.sksm_qos.acquire_id(self.sksm_control_witnessed())
    }

    pub(crate) fn control_fence(&self) -> u64 { devctl_fence(self.sksm_tx.lock().devctl_posted) }

    pub(crate) fn asid_pick_state(&self) -> (u64, u64) {
        let names = self.sksm_comp_graphs.lock().named_asids()
            | self.sksm_render_graphs.lock().graphs.named_asids();
        (self.sksm_control_witnessed(), names)
    }

    pub(crate) fn sksm_qos_release_id(&self, id: u8, seen: bool) {
        self.sksm_qos.release_id(id, if seen { self.control_fence() } else { 0 });
    }

    fn sksm_devctl_consumed(&self, next: u32) -> bool {
        let ctrl_st = self.pri_ctrl_state();
        if ctrl_st.is_null() { return false; }
        shim::flush_inval_range(ctrl_st.cast::<u8>(), core::mem::size_of::<FwRingState>());
        // SAFETY: `ctrl_st` is a valid device-lifetime `FwRingState`.
        let cons = unsafe {
            u32::from_le(core::ptr::read_volatile(&raw const (*ctrl_st).consumer))
        };
        (cons.wrapping_sub(next) & 0xff) < 128
    }

    pub(crate) fn allow_fw_event_log(&self) -> bool {
        let now = shim::timer_counter();
        let interval = (shim::timer_freq() / 5).max(1); /* ~200 ms refill */
        let prev = self.fw_event_log_last_tick.load(Ordering::Relaxed);
        if now.wrapping_sub(prev) >= interval {
            if self.fw_event_log_last_tick
                .compare_exchange(prev, now, Ordering::Relaxed, Ordering::Relaxed).is_ok() {
                self.fw_event_log_budget.store(15, Ordering::Relaxed);
                return true;
            }
        }
        let mut cur = self.fw_event_log_budget.load(Ordering::Relaxed);
        while cur > 0 {
            match self.fw_event_log_budget.compare_exchange_weak(
                cur, cur - 1, Ordering::Relaxed, Ordering::Relaxed,
            ) {
                Ok(_) => return true,
                Err(next) => cur = next,
            }
        }
        false
    }

    fn was_cookie_killed(&self, cookie: u64) -> bool {
        if cookie == 0 { return false; }
        let kc = self.killed_cookies.lock();
        kc.ring.contains(&cookie)
    }

    fn release_m5_gating_hold(&self) {
        if self.m5_gating_held.swap(false, Ordering::AcqRel)
            && self.sgx_size > (regs::SGX_G17_GATING_CTRL + 4) as u64 {
            self.sgx_rmw32(regs::SGX_G17_GATING_CTRL, 0x4, 0, true);
            shim::dsb_sy();
        }
    }

    fn completion_stamp(ent: &SlotEntry) -> u64 {
        let fs = ent.user_stamp_cpu as *mut u8;
        let ta = ent.watch.as_ref().filter(|w| w.sksm.is_some()).map_or(0, |w| w.tiling_stamp_cpu);
        if ta == 0 {
            // SAFETY: the slots lock pins the registered cell.
            return unsafe { Self::read_user_stamp(ent) };
        }
        // SAFETY: both aligned WC cells live until unregister under the same lock.
        let (fs, ta) = unsafe {
            (
                u32::from_le(core::ptr::read_volatile(fs.cast::<u32>())),
                u32::from_le(core::ptr::read_volatile(ta as *const u32)),
            )
        };
        crate::fence::m5_render_stamp(ta, fs, ent.slot.retired_lockless())
    }

    /// # Safety
    /// The registration must still pin its stamp cell.
    unsafe fn read_user_stamp(ent: &SlotEntry) -> u64 {
        let p = ent.user_stamp_cpu as *mut u8;
        // SAFETY: the caller guarantees `p` is a live `user_stamp` cell.
        let raw = u32::from_le(unsafe { core::ptr::read_volatile(p.cast::<u32>()) });
        if ent.m5_compute {
            crate::fence::m5_compute_stamp(raw, ent.slot.retired_lockless())
        } else { u64::from(raw / 0x100) }
    }

    fn fold_compute_records(&self, events: &[u32; 4]) {
        let ring = load_ptr::<u8>(&self.comp_records_cpu);
        if ring.is_null() { return; }
        let mut scan = self.comp_scan.lock();
        if scan.seen.len() != COMP_RECORDS { return; }
        let slots = self.slots.lock();
        core::sync::atomic::fence(Ordering::Acquire);
        for i in 0..COMP_UNFINISHED {
            let Some(at) = scan.unfinished[i] else { continue; };
            let (control, start, end) = Self::compute_record(ring, at);
            if control != scan.seen[at] {
                scan.unfinished[i] = None;
            } else if start != 0 && end != 0 {
                scan.unfinished[i] = None;
                Self::hand_compute_record(&slots[..], control, start, end);
            }
        }
        for _ in 0..COMP_RECORDS {
            let at = scan.next;
            let (control, start, end) = Self::compute_record(ring, at);
            if control == scan.seen[at] { break; }
            scan.seen[at] = control;
            scan.next = (at + 1) % COMP_RECORDS;
            if start == 0 || end == 0 {
                scan.read_again(at);
            } else { Self::hand_compute_record(&slots[..], control, start, end); }
        }
        let missing = events.iter().enumerate().any(|(w, &mask)| {
            (0..32).filter(|b| mask & (1 << b) != 0).any(|b| {
                slots.get(w * 32 + b).and_then(Option::as_ref).is_some_and(|ent| {
                        // SAFETY: as in `retire_qid_hardirq`.
                        let hw = unsafe { Self::read_user_stamp(ent) };
                        ent.slot.awaits_compute_record(hw)
                    })
            })
        });
        let now = shim::timer_counter();
        if !missing || now.wrapping_sub(scan.resynced_at) < shim::timer_freq() / 10 { return; }
        scan.resynced_at = now;
        core::sync::atomic::fence(Ordering::Acquire);
        let mut newest: Option<(usize, u64)> = None;
        for at in 0..COMP_RECORDS {
            let (control, start, end) = Self::compute_record(ring, at);
            scan.seen[at] = control;
            if control == 0 { continue; }
            if newest.is_none_or(|(_, latest)| end > latest) { newest = Some((at, end)); }
            if start != 0 && end != 0 {
                Self::hand_compute_record(&slots[..], control, start, end);
            } else { scan.read_again(at); }
        }
        scan.next = newest.map_or(0, |(at, _)| (at + 1) % COMP_RECORDS);
    }

    fn compute_record(ring: *mut u8, at: usize) -> (u64, u64, u64) {
        // SAFETY: `at < COMP_RECORDS`; the ring is a device-lifetime object of `COMP_RECORDS`
        // records.
        let rec = unsafe { ring.add(at * COMP_RECORD_BYTES) };
        // SAFETY: `word < 8` of the record above.
        let read = |word: usize| unsafe {
            u64::from_le(core::ptr::read_volatile(rec.cast::<u64>().add(word)))
        };
        (read(0), read(2) & COMP_TIME_MASK, read(5) & COMP_TIME_MASK)
    }

    fn hand_compute_record(slots: &[Option<SlotEntry>], control: u64, start: u64, end: u64) {
        let qid = ((control >> 9) & 0x7f) as usize;
        let kick =
            (((control >> 8) & 0x00ff_ffff_ff00) | ((control >> 48) & 0xff)) & 0xff_ffff_ffff;
        if let Some(ent) = slots.get(qid).and_then(Option::as_ref) {
            ent.slot.note_compute_record(kick, start, end);
        }
    }

    fn retire_qid_hardirq(&self, ev: u32, gpu_ts: u64) -> u32 {
        if ev >= MAX_QIDS { return 0; }
        let slots = self.slots.lock();
        let retired = slots[ev as usize].as_ref().map_or(0, |ent| {
            let hw_stamp = Self::completion_stamp(ent);
            let now_ns = crate::fence::now_ns();
            let asid = ent.asid;
            let retired = ent.slot.retire_hardirq_with_feed(hw_stamp, gpu_ts, |start, end| {
                    self.feed.note(asid, start, end, now_ns);
                });
            if ent.slot.in_flight() == 0 {
                self.clear_slot_if_idle(ev, &ent.slot);
            }
            retired
        });
        let drained = (self.spec.is_classic() || retired != 0)
            && !self.any_active_in_flight_locked(&slots);
        drop(slots);
        if self.spec.is_classic() && retired != 0 {
            self.classic_wake_next_waiter();
        }
        if drained {
            if self.spec.is_classic() { self.classic_power_drained(); }
            self.maybe_clear_pmp_gpu_busy();
        }
        self.note_m5_busy();
        retired
    }

    fn note_m5_busy(&self) {
        if self.m5_gating_held.load(Ordering::Relaxed) {
            self.m5_last_busy.store(shim::timer_counter(), Ordering::Relaxed);
            shim::delayed_work_arm(self.m5_idle_work(), M5_GATING_IDLE_MS);
        }
        self.note_m5_thermal_activity();
    }

    #[inline]
    fn note_m5_thermal_activity(&self) {
        if !self.spec.is_m5_family() || self.spec.is_j813_forms() || !self.is_healthy() { return; }
        self.m5_thermal_active.store(true, Ordering::Relaxed);
        if !self.m5_thermal_armed.swap(true, Ordering::AcqRel) {
            shim::delayed_work_arm(self.m5_thermal_work(), M5_THERMAL_PERIOD_MS);
        }
    }

    fn power_now(&self) -> u64 { self.power_epoch.elapsed().as_nanos() as u64 }

    fn arm_classic_power(&self, next: Option<u64>) {
        if let Some(ns) = next {
            shim::delayed_work_arm(
                self.classic_power_work(), ns.div_ceil(1_000_000).min(u64::from(u32::MAX)) as u32,
            );
        }
    }

    fn apply_classic_clpc_busy(&self, action: Option<power::ClpcBusyAction>) {
        let Some(action) = action else { return; };
        if self.clpc_raw.load(Ordering::Relaxed) == 0 { return; }
        self.clpc_poking.fetch_add(1, Ordering::SeqCst);
        let raw = self.clpc_raw.load(Ordering::SeqCst) as usize as *mut shim::ClpcCtx;
        if !raw.is_null() {
            match action {
                power::ClpcBusyAction::Set(permille) => shim::clpc_set_busy(raw, permille),
                power::ClpcBusyAction::Clear => shim::clpc_clear_busy(raw),
            }
        }
        self.clpc_poking.fetch_sub(1, Ordering::Release);
    }

    pub(crate) fn classic_power_service(&self, publishing: bool) {
        let now = self.power_now();
        if publishing && now < self.classic_power_steady.load(Ordering::Acquire) { return; }
        let (next, clpc_action) = {
            let mut p = self.classic_power.lock();
            if !p.ready { return; }
            let limit = p.gov.top;
            let busy = p.gov.is_busy();
            let target = p.gov.govern(now, limit, busy);
            if target != p.effective {
                self.classic_publish_pstate(target);
                p.effective = target;
            }
            let clpc_action = if publishing {
                p.gov.busy(now);
                p.clpc_busy.on_publish(now)
            } else {
                p.clpc_busy.on_service(now, busy)
            };
            let next = power::classic_next_check(
                p.gov.next_check(now, limit),
                p.clpc_busy.next_check(now),
            );
            let steady = p.gov.steady_until(limit)
                .zip(p.clpc_busy.steady_until())
                .map(|(a, b)| a.min(b))
                .unwrap_or(0);
            self.classic_power_steady.store(steady, Ordering::Release);
            (next, clpc_action)
        };
        self.apply_classic_clpc_busy(clpc_action);
        self.arm_classic_power(next);
    }

    fn classic_power_drained(&self) {
        let now = self.power_now();
        let (next, clpc_action) = {
            let mut p = self.classic_power.lock();
            if !p.ready { return; }
            p.gov.idle(now);
            let clpc_action = p.clpc_busy.on_drain(now);
            self.classic_power_steady.store(0, Ordering::Release);
            let next = power::classic_next_check(
                p.gov.next_check(now, p.gov.top),
                p.clpc_busy.next_check(now),
            );
            (next, clpc_action)
        };
        self.apply_classic_clpc_busy(clpc_action);
        self.arm_classic_power(next);
    }

    pub(crate) fn classic_next_draw_uuid(&self) -> u32 {
        let draw = self.classic_draws.fetch_add(1, Ordering::Relaxed) + 1;
        (draw as u32).wrapping_add(1)
    }

    pub(crate) fn classic_next_compute_index(&self) -> u32 {
        self.classic_computes.fetch_add(1, Ordering::Relaxed) as u32
    }

    pub(crate) fn classic_initbm_live(&self) -> &Arc<AtomicU32> { &self.classic_initbm_live }

    pub(crate) fn classic_initbm_in_flight(&self) -> bool {
        self.classic_initbm_live.load(Ordering::Acquire) != 0
    }

    fn classic_publish_pstate(&self, target: u32) {
        let g = load_ptr::<u8>(&self.classic_globals_cpu);
        if g.is_null() { return; }
        // SAFETY: `classic_globals_cpu` is the live GLOBALS object (16 KiB coherent DMA).
        unsafe {
            for off in [0x8cusize, 0x90, 0x9c] {
                core::ptr::write_volatile(g.add(off).cast::<u32>(), (target * 100).to_le());
            }
        }
        shim::dsb_sy();
    }

    fn classic_scrub_work(&self) -> *mut shim::DelayedWorkCtx {
        load_ptr::<shim::DelayedWorkCtx>(&self.classic_scrub_work)
    }

    fn classic_waiter_work(&self) -> *mut shim::DelayedWorkCtx {
        load_ptr::<shim::DelayedWorkCtx>(&self.classic_waiter_work)
    }

    fn classic_power_work(&self) -> *mut shim::DelayedWorkCtx {
        load_ptr::<shim::DelayedWorkCtx>(&self.classic_power_work)
    }

    fn m5_idle_work(&self) -> *mut shim::DelayedWorkCtx {
        load_ptr::<shim::DelayedWorkCtx>(&self.m5_idle_work)
    }

    fn m5_thermal_work(&self) -> *mut shim::DelayedWorkCtx {
        load_ptr::<shim::DelayedWorkCtx>(&self.m5_thermal_work)
    }

    fn publish_m5_power_budget(&self, budget_mw: u32) {
        let pol = load_ptr::<u8>(&self.sksm_policy_cpu);
        if pol.is_null() { return; }
        // SAFETY: `sksm_policy_cpu` is a live 0x4000-byte RegionC mapping (`0x88 + 4 <= 0x4000`).
        unsafe {
            let p = pol.add(M5_REGION_C_POWER_BUDGET);
            core::ptr::write_volatile(p.cast::<u32>(), budget_mw.to_le());
            shim::clean_range(p, 4);
        }
    }

    fn release_m5_thermal_outputs(&self) {
        let mut st = self.m5_thermal.lock();
        st.active = false;
        st.prev_temp_mc = None;
        if st.max_mw != 0 && (st.budget_mw != st.max_mw || st.unpublished) {
            self.publish_m5_power_budget(st.max_mw);
            st.budget_mw = st.max_mw;
            st.unpublished = false;
        }
        if st.fans_active && shim::fans_request(core::ptr::null_mut(), 0, 0) >= 0 {
            st.fans_active = false;
        }
        drop(st);
        let clpc = self.clpc_ctx.lock().clone();
        if let Some(clpc) = clpc { shim::clpc_set_power_mw(clpc.raw(), 0); }
    }

    fn run_m5_thermal_tick(&self) {
        if !self.spec.is_m5_family() || self.spec.is_j813_forms() { return; }
        if !self.is_healthy() {
            self.m5_thermal_armed.store(false, Ordering::Release);
            self.release_m5_thermal_outputs();
            return;
        }
        let pol = load_ptr::<u8>(&self.sksm_policy_cpu);
        let bundle = load_ptr::<u8>(&self.sksm_bundle_cpu);
        if pol.is_null() || bundle.is_null() {
            self.m5_thermal_armed.store(false, Ordering::Release);
            return;
        }
        let now_ns = crate::fence::now_ns();
        if self.m5_thermal_active.swap(false, Ordering::AcqRel) {
            self.m5_thermal_last_activity_ns.store(now_ns, Ordering::Relaxed);
        }
        let last = self.m5_thermal_last_activity_ns.load(Ordering::Relaxed);
        let idle = last == 0 || now_ns.saturating_sub(last) >= M5_THERMAL_IDLE_NS;
        // SAFETY: `pol` is 0x4000 bytes (`0x88 + 4`) and coherent WB `bundle` is 0x34000 bytes
        // (`0x5380 + 0xad4 + 4 <= 0x34000`).
        let (live_budget, power_mw, clamped) = unsafe {
            let live_budget = u32::from_le(core::ptr::read_volatile(
                pol.add(M5_REGION_C_POWER_BUDGET).cast::<u32>(),
            ));
            let base = bundle.add(M5_BUNDLE_POLICY_OFF);
            let power_mw = u32::from_le(core::ptr::read_volatile(
                base.add(M5_POLICY_GPU_POWER).cast::<u32>(),
            ));
            let mask = u32::from_le(core::ptr::read_volatile(
                base.add(M5_POLICY_LIMITER_MASK).cast::<u32>(),
            ));
            let limit = u32::from_le(core::ptr::read_volatile(
                base.add(M5_POLICY_LIMITER_LIMIT).cast::<u32>(),
            ));
            let clamped = (mask & M5_LIMITER_EMERGENCY) != 0 && limit <= M5_LIMITER_FLOOR;
            (live_budget, power_mw, clamped)
        };
        let target_mc = if idle { None } else { shim::zone_passive(c"macsmc_soc_die") };
        let clpc = self.clpc_ctx.lock().clone();
        let cap_mw = if let Some(ref clpc) = clpc {
            shim::clpc_set_power_mw(clpc.raw(), if idle { 0 } else { power_mw });
            if target_mc.is_some() { shim::clpc_power_cap(clpc.raw()) } else { 0 }
        } else { 0 };
        let temp_mc = target_mc.and_then(|_| m5_hotspot_temp_mc());
        let mut st = self.m5_thermal.lock();
        let (pub_budget, fan_req) = st.step(
            target_mc, live_budget, self.spec.max_power_budget, power_mw, clamped, cap_mw, temp_mc,
            idle, now_ns,
        );
        if let Some(budget_mw) = pub_budget { self.publish_m5_power_budget(budget_mw); }
        if let Some(permille) = fan_req {
            let step = if permille != 0 && st.fans_active { M5_FAN_STEP_RPM } else { 0 };
            let ret = shim::fans_request(core::ptr::null_mut(), permille, step);
            if ret >= 0 {
                st.fans_active = permille != 0;
            } else if permille != 0 {
                let rb = shim::fans_request(core::ptr::null_mut(), 0, 0);
                st.fans_active = rb < 0;
            }
        }
        let rearm = !idle || st.fans_active || (st.max_mw != 0 && st.budget_mw != st.max_mw);
        drop(st);
        if !self.is_healthy() {
            self.m5_thermal_armed.store(false, Ordering::Release);
            self.release_m5_thermal_outputs();
            return;
        }
        if rearm {
            shim::delayed_work_arm(self.m5_thermal_work(), M5_THERMAL_PERIOD_MS);
        } else {
            self.m5_thermal_armed.store(false, Ordering::Release);
            core::sync::atomic::fence(Ordering::SeqCst);
            if self.m5_thermal_active.load(Ordering::Acquire) && self.is_healthy()
                && !self.m5_thermal_armed.swap(true, Ordering::AcqRel) {
                shim::delayed_work_arm(self.m5_thermal_work(), M5_THERMAL_PERIOD_MS);
            }
        }
    }

    fn stop_m5_thermal(&self) {
        if !self.spec.is_m5_family() || self.spec.is_j813_forms() { return; }
        shim::delayed_work_cancel(self.m5_thermal_work());
        self.m5_thermal_active.store(false, Ordering::Release);
        self.m5_thermal_armed.store(false, Ordering::Release);
        self.release_m5_thermal_outputs();
    }

    fn run_m5_gating_idle(&self) {
        if self.shutdown_done.load(Ordering::Acquire)
            || !self.m5_gating_held.load(Ordering::Acquire) { return; }
        let _tx = self.sksm_tx.lock();
        if self.any_work_in_flight() { return; }
        let hold = shim::timer_freq() * u64::from(M5_GATING_IDLE_MS) / 1000;
        let idle = shim::timer_counter().wrapping_sub(self.m5_last_busy.load(Ordering::Relaxed));
        if idle < hold {
            let left = (hold - idle) * 1000 / shim::timer_freq().max(1);
            shim::delayed_work_arm(self.m5_idle_work(), left as u32 + 1);
            return;
        }
        self.release_m5_gating_hold();
    }

    fn any_work_in_flight(&self) -> bool {
        let slots = self.slots.lock();
        self.any_active_in_flight_locked(&slots)
    }

    pub(crate) fn finish_slot(&self, ev: u32) {
        if ev >= MAX_QIDS { return; }
        let ent = {
            let mut slots = self.slots.lock();
            self.active_slots.clear(ev);
            slots[ev as usize].take()
        };
        let Some(ent) = ent else { return; };
        // SAFETY: as in `retire_qid_hardirq`; the caller still holds the pipe or graph.
        let hw_stamp = unsafe { Self::read_user_stamp(&ent) };
        ent.slot.retire_hardirq(hw_stamp, shim::timer_counter());
        ent.slot.abort_all(ECANCELED);
        ent.slot.drain_retired_timestamps();
        if self.spec.is_classic() {
            self.classic_wake_next_waiter();
        }
        self.maybe_clear_pmp_gpu_busy();
    }

    const CLASSIC_AHEAD_RECORDS: u32 = 128;

    pub(crate) fn reserve_room(&self, ring: SubmitRing, n: u32) -> Result<RingRoom<'_>> {
        for _ in 0..40 {
            if self.crashed.load(Ordering::Acquire) != 0 { return Err(EIO); }
            if self.try_reserve(ring, n)? {
                return Ok(RingRoom { fw: self, ring, n });
            }
            fsleep(Delta::from_micros(250));
        }
        Err(EAGAIN)
    }

    pub(crate) fn try_reserve_room(
        &self, ring: SubmitRing, n: u32,
    ) -> Result<Option<RingRoom<'_>>> {
        if self.crashed.load(Ordering::Acquire) != 0 { return Err(EIO); }
        Ok(self.try_reserve(ring, n)?.then_some(RingRoom { fw: self, ring, n }))
    }

    fn try_reserve(&self, ring: SubmitRing, n: u32) -> Result<bool> {
        match ring {
            SubmitRing::Classic(ch) => {
                let priv_cpu = load_ptr::<u8>(&self.priv_cpu_ptr);
                if ch >= 3 || priv_cpu.is_null() { return Err(ENODEV); }
                let mut tx = self.classic_tx.lock();
                // SAFETY: `0x400 + ch * 0x40` lies inside `priv_cluster`
                // (`CLASSIC_PRIV_CLUSTER_SIZE`, write-combined).
                let cons = unsafe {
                    let rp = priv_cpu.add(0x400 + ch * 0x40);
                    u32::from_le(core::ptr::read_volatile(rp.cast::<u32>())) & 0xff
                };
                let outstanding = tx.prod[ch].wrapping_sub(cons) & 0xff;
                if outstanding + tx.reserved[ch] + n > Self::CLASSIC_AHEAD_RECORDS {
                    return Ok(false);
                }
                tx.reserved[ch] += n;
                Ok(true)
            }
            SubmitRing::Sksm(ch) => {
                let mut tx = self.sksm_tx.lock();
                let st = tx.work_states.get(ch).copied().ok_or(EINVAL)?;
                if st.is_null() || tx.work_rings[ch].is_null() { return Err(ENODEV); }
                // SAFETY: `st` is a valid device-lifetime `FwRingState`, write-combined.
                let (cons, cons_b) = unsafe {
                    (
                        u32::from_le(core::ptr::read_volatile(&raw const (*st).consumer)),
                        u32::from_le(core::ptr::read_volatile(&raw const (*st).completion)),
                    )
                };
                let prod = tx.work_prod[ch] & 0xff;
                let free = |c: u32| c.wrapping_sub(prod).wrapping_sub(1) & 0xff;
                if free(cons).min(free(cons_b)) < tx.work_reserved[ch] + n { return Ok(false); }
                tx.work_reserved[ch] += n;
                Ok(true)
            }
        }
    }

    pub(crate) fn enqueue_classic_work(
        &self, room: &mut RingRoom<'_>, qinfo_va: u64, head: u16, event_slot: u8, new_queue: bool,
    ) -> Result<u32> {
        let ring_hdr: usize = if self.spec.has_classic_ring_header_tx() { 8 } else { 0 };
        let Some(_rtk) = self.acquire_rtk_pri() else { return Err(ENODEV); };
        let priv_cpu = load_ptr::<u8>(&self.priv_cpu_ptr);
        if priv_cpu.is_null() { return Err(ENODEV); }
        self.classic_power_service(true);
        let mut tx = self.classic_tx.lock();
        let ch = room.take(&mut tx.reserved);
        let st_off = 0x400 + ch * 0x40;
        let rg_off = 0x31000 + ch * 0x2000;
        let prod = tx.prod[ch] & 0xff;
        let rec_off = rg_off + ring_hdr + (prod as usize) * 0x18;
        // SAFETY: offsets are inside `priv_cluster` (`CLASSIC_PRIV_CLUSTER_SIZE` bytes).
        unsafe {
            let p = priv_cpu.add(rec_off);
            let slice = core::slice::from_raw_parts_mut(p, 0x18);
            slice.fill(0);
            put_u64(slice, 0x00, shim::timer_counter());
            put_u64(slice, 0x08, qinfo_va);
            put_u32(slice, 0x10, ch as u32);
            slice[0x14..0x16].copy_from_slice(&head.to_le_bytes());
            slice[0x16] = event_slot;
            slice[0x17] = u8::from(new_queue);
            shim::dsb_sy();
            let next_prod = (prod + 1) & 0xff;
            tx.prod[ch] = next_prod;
            if ring_hdr != 0 {
                let wp = priv_cpu.add(rg_off).cast::<u32>();
                core::ptr::write_volatile(wp, next_prod.to_le());
            } else {
                let wp = priv_cpu.add(st_off + 0x20).cast::<u32>();
                core::ptr::write_volatile(wp, next_prod.to_le());
            }
            shim::dsb_sy();
        }
        drop(tx);
        Ok(ch as u32)
    }

    pub(crate) fn ring_classic_doorbell(&self, ch: u32) -> Result {
        let Some(rtk) = self.acquire_rtk_pri() else { return Err(ENODEV); };
        let db_msg = CLASSIC_DOORBELL_PREFIX | u64::from(ch);
        self.send_traced_doorbell(rtk.ptr, db_msg, ch, 0)
    }

    pub(crate) fn submit_classic_work(
        &self, room: &mut RingRoom<'_>, qinfo_va: u64, head: u16, event_slot: u8, new_queue: bool,
    ) -> Result {
        let ch = self.enqueue_classic_work(room, qinfo_va, head, event_slot, new_queue)?;
        self.ring_classic_doorbell(ch)
    }

    fn send_traced_doorbell(
        &self, rtk: *mut bindings::apple_rtkit, msg: u64, dm: u32, prio: u8,
    ) -> Result {
        shim::trace_doorbell(0, dm, prio, 0);
        // SAFETY: `rtk` is kept live by caller's `RtkGuard`.
        let rc = unsafe { rtkit_send_raw(rtk, regs::EP_DOORBELL, msg) };
        shim::trace_doorbell(1, dm, prio, rc);
        to_result(rc)
    }

    pub(crate) fn published_or_lost(&self, r: Result, what: &str) {
        if r.is_err() { self.fail_stop(what); }
    }

    pub(crate) fn activate_sksm_compute(&self) {
        if self.spec.is_m5_family() { return; }
        let _ = self.sksm_compute_active.swap(true, Ordering::AcqRel);
    }

    pub(crate) fn sksm_install_page_pool_g17p(&self, slot: u32, page_list_gva: u64, blocks: usize) {
        let pp_cpu = load_ptr::<u8>(&self.sksm_pp_cpu);
        let off = (slot as usize) * 0x20;
        if pp_cpu.is_null() || off + 0x20 > PAGE_SIZE { return; }
        let pages = (blocks as u64) * 0x100;
        // SAFETY: `off + 0x20 <= PAGE_SIZE` inside `page_pool_desc`.
        unsafe {
            let p = core::slice::from_raw_parts_mut(pp_cpu.add(off), 0x20);
            put_u64(p, 0x00, (0x4_0000u64 << 41) | (page_list_gva >> 7));
            put_u64(p, 0x08, pages << 33);
            put_u64(p, 0x10, pages);
            put_u64(p, 0x18, 0);
        }
        // SAFETY: aligned cache clean.
        unsafe { shim::clean_range(pp_cpu.add(off & !63), 64) };
    }

    pub(crate) fn sksm_install_page_pool_m5(&self, slot: u32, row: &[u8; 0x40]) {
        let pp_cpu = load_ptr::<u8>(&self.sksm_pp_cpu);
        let stride = if self.spec.is_j813_forms() { 0x20usize } else { 0x40usize };
        let copy_len = if self.spec.is_g17p_silicon() { 0x18usize } else { stride };
        let off = (slot as usize) * stride;
        if pp_cpu.is_null() || off + stride > PAGE_SIZE { return; }
        // SAFETY: `off + copy_len <= off + stride <= PAGE_SIZE` inside `page_pool_desc`.
        unsafe { core::ptr::copy_nonoverlapping(row.as_ptr(), pp_cpu.add(off), copy_len); }
        // SAFETY: aligned cache clean.
        unsafe { shim::clean_range(pp_cpu.add(off & !63), 64) };
    }

    pub(crate) fn sksm_qos_publish(
        &self, slot: &StampSlot, stamp: u64, owners: &[QosOwner], scheduler_va: u64, qos_class: u8,
        qos_share: u32,
    ) {
        if self.sksm_qos.publish(owners, scheduler_va, qos_class, qos_share)
            && !slot.set_qos(stamp, &self.sksm_qos, owners) { self.sksm_qos.complete(owners); }
    }

    /// # Safety
    /// Caller holds `sksm_tx`, `sgx_base` is non-null and `sgx_size > SGX_G17_GATING_CTRL + 4`.
    #[inline(always)]
    unsafe fn hold_m5_gating_locked(&self, persist: bool) -> bool {
        let already = self.m5_gating_held.load(Ordering::Acquire);
        if !already {
            // SAFETY: caller guarantees SGX bounds.
            unsafe {
                let p = self.sgx_base.add(regs::SGX_G17_GATING_CTRL).cast::<u32>();
                let g0 = core::ptr::read_volatile(p);
                core::ptr::write_volatile(p, g0 | 0x4);
                let _ = core::ptr::read_volatile(p);
            }
            if persist { self.m5_gating_held.store(true, Ordering::Release); }
        }
        already
    }

    /// # Safety
    /// Caller holds `sksm_tx`, `sgx_base` is non-null and covers KSM mailbox offsets (`0x4098`).
    #[inline(always)]
    unsafe fn m5_ksm_advance_locked(&self, qid: u32) {
        let tag = 0x0020_0800_0002_1008u64 | (u64::from(qid) << 44);
        // SAFETY: caller guarantees SGX bounds.
        unsafe {
            core::ptr::write_volatile(self.sgx_base.add(0x4090).cast::<u64>(), tag + 0x10);
            core::ptr::write_volatile(self.sgx_base.add(0x4098).cast::<u64>(), 1);
        }
    }

    pub(crate) fn sksm_submit_m5_compute(
        &self, qid: u32, ring_low_va: u64, prio: u8, configure: bool, advance: bool,
    ) -> Result {
        if self.spec.is_j813_forms() { return Ok(()); }
        if qid >= 128 || self.sgx_base.is_null()
            || self.sgx_size <= (regs::SGX_G17_GATING_CTRL + 4) as u64 { return Err(EINVAL); }
        let tag = 0x0020_0800_0002_1008u64 | (u64::from(qid) << 44);
        let payload = (3u64 << 60) | (ring_low_va & 0x0000_07ff_ffff_ffe0) | ksm_prio_term(prio);
        let (low, high) = qid_mask(qid);
        let _tx = self.sksm_tx.lock();
        // SAFETY: bounds checked above.
        unsafe {
            let wr64 = |off: usize, val: u64| {
                core::ptr::write_volatile(self.sgx_base.add(off).cast::<u64>(), val);
            };
            let already_held = self.hold_m5_gating_locked(false);
            if configure {
                wr64(0x21080, high);
                wr64(0x21078, low);
                wr64(0x4090, tag);
                wr64(0x4098, payload);
                wr64(0x21070, high);
                wr64(0x21068, low);
            }
            if advance {
                self.m5_ksm_advance_locked(qid);
                self.m5_gating_held.store(true, Ordering::Release);
            }
            shim::dsb_sy();
            if !advance && !already_held {
                self.sgx_rmw32(regs::SGX_G17_GATING_CTRL, 0x4, 0, true);
            }
        }
        Ok(())
    }

    /// # Safety
    /// `ring` is a live 256-slot SKSM work ring and `prod < 256`.
    #[allow(clippy::too_many_arguments)]
    unsafe fn write_work_slot(
        &self, ring: *mut SksmWorkSlot, prod: u32, queue_va: u64, dm: u32, qid: u32, items_end: u16,
        first: bool,
    ) {
        // SAFETY: as the caller guarantees.
        unsafe {
            let slot = ring.add(prod as usize);
            core::ptr::write_bytes(slot, 0, 1);
            core::ptr::write_volatile(&raw mut (*slot).queue_va, queue_va.to_le());
            core::ptr::write_volatile(&raw mut (*slot).data_master, dm.to_le());
            core::ptr::write_volatile(&raw mut (*slot).items_end, items_end.to_le());
            core::ptr::write_volatile(&raw mut (*slot).qid, qid as u8);
            core::ptr::write_volatile(&raw mut (*slot).first, u8::from(first));
            if self.spec.is_m5_family() {
                shim::clean_range_nodsb(slot.cast(), core::mem::size_of::<SksmWorkSlot>());
            }
        }
    }

    fn publish_work_prod(tx: &mut SksmTxState, ch: usize, next: u32) {
        let st = tx.work_states[ch];
        tx.work_prod[ch] = next;
        shim::dsb_sy();
        // SAFETY: `st` is the ring's valid device-lifetime `FwRingState` (`try_reserve`).
        unsafe { core::ptr::write_volatile(&raw mut (*st).producer, next.to_le()); }
        shim::dsb_sy();
    }

    pub(crate) fn submit_sksm_work_slot(
        &self, room: &mut RingRoom<'_>, queue_va: u64, qid: u32, items_end: u16, first: bool,
    ) {
        let mut tx = self.sksm_tx.lock();
        let ch = room.take(&mut tx.work_reserved);
        let prod = tx.work_prod[ch] & 0xff;
        // SAFETY: `try_reserve` checked the ring; `prod < 256`.
        unsafe {
            self.write_work_slot(
                tx.work_rings[ch], prod, queue_va, (ch % 3) as u32, qid, items_end, first,
            );
        }
        Self::publish_work_prod(&mut tx, ch, (prod + 1) & 0xff);
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn submit_sksm_work_pair_g17p(
        &self, fs_room: &mut RingRoom<'_>, ta_room: &mut RingRoom<'_>, fs_qva: u64, fs_qid: u32,
        fs_end: u16, ta_qva: u64, ta_qid: u32, ta_end: u16, first: bool,
    ) {
        let mut tx = self.sksm_tx.lock();
        let ch_fs = fs_room.take(&mut tx.work_reserved);
        let ch_ta = ta_room.take(&mut tx.work_reserved);
        let p_fs = tx.work_prod[ch_fs] & 0xff;
        let p_ta = tx.work_prod[ch_ta] & 0xff;
        // SAFETY: `try_reserve` checked both rings; `p_fs, p_ta < 256`.
        unsafe {
            self.write_work_slot(tx.work_rings[ch_fs], p_fs, fs_qva, 1, fs_qid, fs_end, first);
            self.write_work_slot(tx.work_rings[ch_ta], p_ta, ta_qva, 0, ta_qid, ta_end, first);
        }
        Self::publish_work_prod(&mut tx, ch_fs, (p_fs + 1) & 0xff);
        Self::publish_work_prod(&mut tx, ch_ta, (p_ta + 1) & 0xff);
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn submit_sksm_work_pair_m5(
        &self, room: &mut RingRoom<'_>, fs_qva: u64, fs_qid: u32, fs_end: u16, ta_qva: u64,
        ta_qid: u32, ta_end: u16, first: bool,
    ) {
        let mut tx = self.sksm_tx.lock();
        let ch = room.take(&mut tx.work_reserved);
        let _ = room.take(&mut tx.work_reserved);
        let p0 = tx.work_prod[ch] & 0xff;
        let p1 = (p0 + 1) & 0xff;
        // SAFETY: `try_reserve` checked the ring; `p0, p1 < 256`.
        unsafe {
            self.write_work_slot(tx.work_rings[ch], p0, fs_qva, 2, fs_qid, fs_end, first);
            self.write_work_slot(tx.work_rings[ch], p1, ta_qva, 2, ta_qid, ta_end, first);
        }
        Self::publish_work_prod(&mut tx, ch, (p0 + 2) & 0xff);
    }

    pub(crate) fn set_clpc_ctx(&self, ctx: Option<Arc<shim::ClpcGuard>>) {
        let _set_guard = self.clpc_set_lock.lock();
        self.clpc_raw.store(0, Ordering::SeqCst);
        while self.clpc_poking.load(Ordering::SeqCst) != 0 {
            core::hint::spin_loop();
            shim::cond_resched();
        }
        let next_raw = ctx.as_ref().map_or(0u64, |cur| cur.raw() as usize as u64);
        let prev = {
            let mut slot = self.clpc_ctx.lock();
            core::mem::replace(&mut *slot, ctx)
        };
        if let Some(prev) = prev {
            shim::clpc_set_power_mw(prev.raw(), 0);
            shim::clpc_set_effort(prev.raw(), core::ptr::null_mut());
            shim::clpc_quiesce(prev.raw());
        }
        self.restore_clpc_effort();
        if next_raw != 0 { self.clpc_raw.store(next_raw, Ordering::Release); }
    }

    fn restore_clpc_effort(&self) {
        let ctx = self.clpc_ctx.lock().clone();
        if let Some(cur) = ctx {
            if !self.spec.is_classic() {
                let pol = load_ptr::<u8>(&self.sksm_policy_cpu);
                if !pol.is_null() {
                    let effort_off: usize =
                        if self.spec.is_m5_family() || self.spec.is_sksm_v26b123() {
                            0xe8
                        } else { 0xe4 };
                    // SAFETY: SKSM `RegionC` is >= 0xe60 bytes (`0x1ca0` on M5).
                    let effort_ptr = unsafe { pol.add(effort_off) };
                    shim::clpc_set_effort(cur.raw(), effort_ptr);
                }
            }
        }
    }

    pub(crate) fn note_pmp_gpu_busy(&self) {
        let mut busy = self.pmp_floor_busy.lock();
        if !*busy && self.is_healthy() {
            *busy = true;
            #[cfg(CONFIG_APPLE_PMP_REPORT)]
            // SAFETY: serialized under `pmp_floor_busy`; `apple_pmp_floor_gpu_activity`
            // uses `spin_lock_irqsave` and is callable in any non-NMI context.
            unsafe { bindings::apple_pmp_floor_gpu_activity(true); }
        }
    }

    /// Lock order: `pmp_floor_busy -> slots -> StampSlot::inner` (caller must not hold `slots`).
    pub(crate) fn maybe_clear_pmp_gpu_busy(&self) {
        let mut busy = self.pmp_floor_busy.lock();
        if *busy && !self.any_work_in_flight() {
            *busy = false;
            #[cfg(CONFIG_APPLE_PMP_REPORT)]
            // SAFETY: serialized under `pmp_floor_busy`; `apple_pmp_floor_gpu_activity`
            // uses `spin_lock_irqsave` and is callable in any non-NMI context.
            unsafe { bindings::apple_pmp_floor_gpu_activity(false); }
        }
    }

    fn force_clear_pmp_gpu_busy(&self) {
        let mut busy = self.pmp_floor_busy.lock();
        if *busy {
            *busy = false;
            #[cfg(CONFIG_APPLE_PMP_REPORT)]
            // SAFETY: serialized under `pmp_floor_busy`; `apple_pmp_floor_gpu_activity`
            // uses `spin_lock_irqsave` and is callable in any non-NMI context.
            unsafe { bindings::apple_pmp_floor_gpu_activity(false); }
        }
    }

    #[inline]
    pub(crate) fn poke_clpc(&self) {
        if self.clpc_raw.load(Ordering::Relaxed) != 0 {
            self.clpc_poking.fetch_add(1, Ordering::SeqCst);
            let raw = self.clpc_raw.load(Ordering::SeqCst) as usize as *mut shim::ClpcCtx;
            if !raw.is_null() { shim::clpc_poke(raw); }
            self.clpc_poking.fetch_sub(1, Ordering::Release);
        }
        self.note_m5_thermal_activity();
    }

    pub(crate) fn note_m5_submission_history(&self, submissions: u8) {
        let base = load_ptr::<u8>(&self.m5_status_cfg_cpu);
        if base.is_null() || submissions == 0 { return; }
        let (off_hist, off_gen, off_slots) =
            initdata::m5_submission_history_offs(self.profile.abi_id);
        for _ in 0..8 {
            // SAFETY: `base` points into live `priv_cluster` (`off_slots + 256` within bounds).
            unsafe {
                let g0 = rd_u32(base.add(off_gen));
                if (g0 & 1) != 0 {
                    core::hint::spin_loop();
                    continue;
                }
                let s0 = self.m5_hist_seq.load(Ordering::Acquire);
                let cached = if s0 != 0 && (s0 & 1) == 0 {
                    let (gen, period, count) = (
                        self.m5_hist_gen.load(Ordering::Relaxed),
                        self.m5_hist_period.load(Ordering::Relaxed),
                        self.m5_hist_count.load(Ordering::Relaxed),
                    );
                    core::sync::atomic::fence(Ordering::Acquire);
                    (s0 == self.m5_hist_seq.load(Ordering::Relaxed) && gen == g0)
                        .then_some((period, count))
                } else { None };
                let (period, count) = match cached {
                    Some(geom) => geom,
                    None => {
                        let [w0, w1, w2, w3] =
                            core::array::from_fn(|i| u64::from(rd_u32(base.add(off_hist + i * 4))));
                        core::sync::atomic::fence(Ordering::Acquire);
                        if g0 != rd_u32(base.add(off_gen)) {
                            core::hint::spin_loop();
                            continue;
                        }
                        let (period, count) = (w0 | (w1 << 32), w2 | (w3 << 32));
                        let seq = self.m5_hist_seq.load(Ordering::Relaxed);
                        if (seq & 1) == 0 && self.m5_hist_seq.compare_exchange(
                                seq, seq.wrapping_add(1), Ordering::Acquire, Ordering::Relaxed,
                            ).is_ok() {
                            core::sync::atomic::fence(Ordering::Release);
                            self.m5_hist_gen.store(g0, Ordering::Relaxed);
                            self.m5_hist_period.store(period, Ordering::Relaxed);
                            self.m5_hist_count.store(count, Ordering::Relaxed);
                            let next = seq.wrapping_add(2);
                            let nv = if next == 0 { 2 } else { next };
                            self.m5_hist_seq.store(nv, Ordering::Release);
                        }
                        (period, count)
                    }
                };
                let Some(idx) =
                    m5_history_slot(shim::timer_counter(), shim::timer_freq(), period, count)
                else { return; };
                let slot_ptr = base.add(off_slots + idx);
                let cur = core::ptr::read_volatile(slot_ptr);
                core::ptr::write_volatile(slot_ptr, cur.wrapping_add(submissions));
                shim::dsb_sy();
                return;
            }
        }
    }

    pub(crate) fn sksm_register_ksm_queue_mailbox(
        &self, qid: u32, kick_gva: u64, dm: u64, prio: u8,
    ) -> Result {
        const ADDRESS_MASK: u64 = 0x0000_07ff_ffff_ffe0;
        if qid >= MAX_QIDS || prio >= 4 || dm > 2 || (kick_gva & !ADDRESS_MASK) != 0 {
            return Err(EINVAL);
        }
        if self.sgx_base.is_null() || self.sgx_size < (regs::KSM_RUN_CLEAR + 16) as u64 {
            return Err(ENODEV);
        }
        let term = (3 * (4 - u64::from(prio)) + 0x3fe).wrapping_shl(54);
        let descriptor = ((dm + 1) << 60) | kick_gva | term;
        let tag = |reg: u64| reg | regs::KSM_MAILBOX_FLAGS | (u64::from(qid) << 43);
        let bit = 1u64 << (qid & 63);
        let (low, high) = if qid < 64 { (bit, 0) } else { (0, bit) };
        let running = regs::KSM_RUNNING[usize::from(qid >= 64)];
        let _tx = self.sksm_tx.lock();
        // SAFETY: `sgx_base` is non-null and `sgx_size >= KSM_RUN_CLEAR + 16` covers all
        // KSM mailbox/select/running/run-set/run-clear 64-bit registers (`<= 0x21088`).
        let read64 = |off: usize| unsafe {
            u64::from_le(core::ptr::read_volatile(self.sgx_base.add(off).cast::<u64>()))
        };
        // SAFETY: same bounds check as `read64`.
        let write64 = |off: usize, val: u64| unsafe {
            core::ptr::write_volatile(self.sgx_base.add(off).cast::<u64>(), val.to_le());
        };
        if (read64(running) & bit) != 0 {
            write64(regs::KSM_RUN_CLEAR + 8, high);
            write64(regs::KSM_RUN_CLEAR, low);
        }
        write64(regs::KSM_MAILBOX_TAG, tag(regs::KSM_SLOT_DESCRIPTOR));
        write64(regs::KSM_MAILBOX_DATA, descriptor);
        write64(regs::KSM_MAILBOX_TAG, tag(regs::KSM_SLOT_TIMESTAMP));
        let _ = read64(regs::KSM_MAILBOX_DATA);
        write64(regs::KSM_MAILBOX_TAG, tag(regs::KSM_SLOT_DESCRIPTOR));
        let mut readback = read64(regs::KSM_MAILBOX_DATA);
        if readback != descriptor {
            write64(regs::KSM_SELECT, u64::from(qid));
            write64(regs::KSM_SLOT_DESCRIPTOR as usize, descriptor);
            readback = read64(regs::KSM_SLOT_DESCRIPTOR as usize);
        }
        if readback != descriptor {
            if let Some(dev) = self.dev() {
                dev_err!(
                    dev, "KSM queue {} slot descriptor {:#x} did not take (reads {:#x})\n",
                    qid, descriptor, readback,
                );
            }
            return Err(EIO);
        }
        if (read64(running) & bit) == 0 {
            write64(regs::KSM_RUN_SET + 8, high);
            write64(regs::KSM_RUN_SET, low);
        }
        write64(regs::KSM_MAILBOX_TAG, tag(regs::KSM_SLOT_TIMESTAMP));
        let _ = read64(regs::KSM_MAILBOX_DATA);
        shim::dsb_sy();
        Ok(())
    }

    pub(crate) fn ring_sksm_mailbox_doorbell(&self, dm: u32, prio: u8) -> Result {
        let rtk = self.acquire_rtk_pri().ok_or(ENODEV)?;
        let msg = (0x83u64 << 48) | u64::from(dm) | (u64::from(prio) << 2);
        self.send_traced_doorbell(rtk.ptr, msg, dm, prio)
    }

    #[inline]
    pub(crate) fn sgx_render_hw_ids(&self) -> (u32, u32) {
        (self.sgx_2104.load(Ordering::Relaxed), self.sgx_210c.load(Ordering::Relaxed))
    }

    pub(crate) fn sksm_install_pb_desc(&self, pb_slot: u32, page_list_client: u64, pages: u32) {
        let pb_cpu = load_ptr::<u8>(&self.sksm_pb_cpu);
        let off = (pb_slot as usize) * 0x10;
        if pb_cpu.is_null() || off + 0x10 > PAGE_SIZE { return; }
        const COUNT: u32 = 0x003f_ffff;
        let bias = if (page_list_client & (1u64 << 42)) == 0 { 0x70_0000_0000u64 } else { 0 };
        let seg = (page_list_client.wrapping_add(bias) & 0x70_0000_0000)
            | ((page_list_client >> 3) & 0x80_0000_0000);
        // SAFETY: `off + 0x10 <= PAGE_SIZE` inside `pb_desc`.
        unsafe {
            shim::flush_inval_range(pb_cpu.add(off & !63), 64);
            let p = pb_cpu.add(off);
            let prev: [u32; 4] = core::array::from_fn(|i| rd_u32(p.add(i * 4)));
            let next = [
                (((page_list_client >> 4) as u32) & !7) | (prev[0] & 6),
                (((seg >> 8) as u32) & 0xf000_0000) | (prev[1] & 0x0fc0_0000) | (pages & COUNT),
                prev[2] & !COUNT, prev[3] & !(COUNT | 0x8000_0000),
            ];
            for (i, &w) in next.iter().enumerate() { wr_u32(p.add(i * 4), w); }
            shim::clean_range(pb_cpu.add(off & !63), 64);
        }
    }

    /// # Safety
    /// Caller holds `self.sksm_tx`.
    unsafe fn inc_sksm_power_assert_tally(&self) {
        let pol_cpu = load_ptr::<u8>(&self.sksm_policy_cpu);
        if pol_cpu.is_null() { return; }
        let tally_off = self.sksm_power_assert_tally_off();
        // SAFETY: `pol_cpu` covers 0x4000 bytes (`tally_off + 4 <= 0x4000`), under `sksm_tx`.
        unsafe {
            shim::flush_inval_range(pol_cpu.add(tally_off & !63), 128);
            let p = pol_cpu.add(tally_off);
            let mut raw = [0u8; 4];
            core::ptr::copy_nonoverlapping(p, raw.as_mut_ptr(), 4);
            let nv = u32::from_le_bytes(raw).wrapping_add(1).to_le_bytes();
            core::ptr::copy_nonoverlapping(nv.as_ptr(), p, 4);
            shim::clean_range(pol_cpu.add(tally_off & !63), 128);
        }
    }

    fn sksm_post_idle_power(&self, allow: bool, wait: bool) -> Result<u32> {
        let fill = |r: &mut [u8]| {
            put_u32(r, 0x00, abi::DEVCTL_IDLE_POWER_OFF);
            put_u32(r, 0x04, u32::from(allow));
        };
        if wait { return self.sksm_devctl_post_waiting(true, fill); }
        self.sksm_devctl_post(true, fill).map_err(|e| if e == EBUSY { EAGAIN } else { e })
    }

    fn sksm_wait_idle_power(&self, next: u32, powered: bool) -> Result {
        const RETIRE_POLLS: u32 = 20;
        const POWER_POLLS: u32 = 250;
        let ctrl_st = self.pri_ctrl_state();
        if ctrl_st.is_null() { return Err(ENODEV); }
        let mut retired = false;
        for elapsed in 0..RETIRE_POLLS + POWER_POLLS {
            if self.crashed.load(Ordering::Acquire) != 0 { return Err(EIO); }
            if !retired {
                shim::flush_inval_range(ctrl_st.cast::<u8>(), core::mem::size_of::<FwRingState>());
                // SAFETY: `ctrl_st` is a valid device-lifetime `FwRingState`.
                let (cons, comp) = unsafe {
                    (
                        u32::from_le(core::ptr::read_volatile(&raw const (*ctrl_st).consumer)),
                        u32::from_le(core::ptr::read_volatile(&raw const (*ctrl_st).completion)),
                    )
                };
                retired = (cons.wrapping_sub(next) & 0xff) < 128
                    && (comp.wrapping_sub(next) & 0xff) < 128;
                if !retired && elapsed + 1 >= RETIRE_POLLS { break; }
            }
            if retired && (!powered || self.sksm_render_powered().is_ok()) { return Ok(()); }
            fsleep(Delta::from_millis(1));
        }
        Err(ETIMEDOUT)
    }

    pub(crate) fn sksm_devctl_power_hold(&self, hold: bool) -> Result {
        if !hold {
            let res = self.sksm_post_idle_power(true, true)
                .and_then(|next| self.sksm_wait_idle_power(next, false));
            self.render_release_pending.store(res.is_err(), Ordering::Release);
            if let Err(e) = res {
                if let Some(dev) = self.dev() {
                    dev_warn!(dev, "Could not restore render idle policy: {:?}\n", e);
                }
            }
            return res;
        }
        let mut posted = false;
        let res = (|| {
            for _ in 0..3 {
                let powered = self.sksm_render_powered().is_ok();
                let next = self.sksm_post_idle_power(false, false)?;
                posted = true;
                self.sksm_wait_idle_power(next, true)?;
                if !powered {
                    let next = self.sksm_post_idle_power(false, false)?;
                    self.sksm_wait_idle_power(next, true)?;
                }
                if self.sksm_render_powered().is_ok() { return Ok(()); }
            }
            Err(EAGAIN)
        })();
        if res.is_err() && posted { let _ = self.sksm_devctl_power_hold(false); }
        res
    }

    pub(crate) fn render_power_release_pending(&self) -> bool {
        self.render_release_pending.load(Ordering::Acquire)
    }

    pub(crate) fn retry_render_power_release(&self) {
        if self.render_release_pending.load(Ordering::Acquire) {
            let _ = self.sksm_devctl_power_hold(false);
        }
    }

    pub(crate) fn hold_render_power(&self) -> Result<RenderPowerHold<'_>> {
        self.sksm_devctl_power_hold(true)?;
        Ok(RenderPowerHold(self))
    }

    pub(crate) fn sksm_render_powered(&self) -> Result {
        if self.sgx_base.is_null() || self.sgx_size <= 0xe01004 { return Err(ENODEV); }
        // SAFETY: bounds checked above.
        let pwr = unsafe { core::ptr::read_volatile(self.sgx_base.add(0xe01000).cast::<u32>()) };
        if (pwr & 0xf) == 0 { Err(EAGAIN) } else { Ok(()) }
    }

    pub(crate) fn sksm_register_render_pair_g17p(
        &self, fs_qid: u32, fs_kick_gva: u64, ta_qid: u32, ta_kick_gva: u64, prio: u8,
    ) {
        if self.sgx_base.is_null() || self.sgx_size <= 0xe01004 { return; }
        let term = ksm_prio_term(prio);
        let _tx = self.sksm_tx.lock();
        for (qid, va, dm) in [(fs_qid, fs_kick_gva, 1u64), (ta_qid, ta_kick_gva, 0u64)] {
            let tag = 0x0000_0400_0002_1008u64 | (u64::from(qid) << 43);
            let payload = ((dm + 1) << 60) | (va & 0x0000_07ff_ffff_ffe0) | term;
            let (low, high) = qid_mask(qid);
            // SAFETY: bounds checked above (`sgx_size > 0xe01004`).
            unsafe {
                core::ptr::write_volatile(self.sgx_base.add(0x4090).cast::<u64>(), tag);
                core::ptr::write_volatile(self.sgx_base.add(0x4098).cast::<u64>(), payload);
                core::ptr::write_volatile(self.sgx_base.add(0x21070).cast::<u64>(), high);
                core::ptr::write_volatile(self.sgx_base.add(0x21068).cast::<u64>(), low);
            }
        }
        shim::dsb_sy();
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn sksm_submit_m5_render_pair(
        &self, fs_qid: u32, fs_kick_gva: u64, ta_qid: u32, ta_kick_gva: u64, prio: u8,
        configure: bool, invalidate: bool,
    ) {
        if self.spec.is_j813_forms() { return; }
        if self.sgx_base.is_null() || self.sgx_size <= (regs::SGX_G17_GATING_CTRL + 4) as u64 {
            return;
        }
        let term = ksm_prio_term(prio);
        let _tx = self.sksm_tx.lock();
        // SAFETY: bounds checked above.
        unsafe {
            self.hold_m5_gating_locked(true);
            let wr64 = |off: usize, val: u64| {
                core::ptr::write_volatile(self.sgx_base.add(off).cast::<u64>(), val);
            };
            if configure {
                for (qid, va, dm) in [(fs_qid, fs_kick_gva, 1u64), (ta_qid, ta_kick_gva, 0u64)] {
                    let tag = 0x0020_0800_0002_1008u64 | (u64::from(qid) << 44);
                    let payload = ((dm + 1) << 60) | (va & 0x0000_07ff_ffff_ffe0) | term;
                    let (low, high) = qid_mask(qid);
                    if invalidate {
                        wr64(0x21080, high);
                        wr64(0x21078, low);
                    }
                    wr64(0x4090, tag);
                    wr64(0x4098, payload);
                    wr64(0x21070, high);
                    wr64(0x21068, low);
                }
            }
            self.m5_ksm_advance_locked(fs_qid);
            self.m5_ksm_advance_locked(ta_qid);
            shim::dsb_sy();
        }
    }

    pub(crate) fn sksm_try_advance_m5_render_pair(
        &self, fs_qid: u32, ta_qid: u32, fs_stamp_cpu: *mut u8, ta_stamp_cpu: *mut u8,
        prev_target: u32,
    ) -> bool {
        if self.spec.is_j813_forms() { return false; }
        if self.sgx_base.is_null() || self.sgx_size <= 0xe01004 { return false; }
        let _tx = self.sksm_tx.lock();
        // SAFETY: bounds checked above (`sgx_size > 0xe01004`); stamp pointers are coherent DMA.
        unsafe {
            self.hold_m5_gating_locked(true);
            self.m5_ksm_advance_locked(fs_qid);
            self.m5_ksm_advance_locked(ta_qid);
            shim::dsb_sy();
            let core_pwr = core::ptr::read_volatile(self.sgx_base.add(0xe01000).cast::<u32>());
            shim::dsb_sy();
            if (core_pwr & 0xf) == 0 { return false; }
            let (fs_st, ta_st) = (rd_u32(fs_stamp_cpu), rd_u32(ta_stamp_cpu));
            fs_st.wrapping_sub(prev_target) >= 0x8000_0000
                && ta_st.wrapping_sub(prev_target) >= 0x8000_0000
        }
    }

    pub(crate) fn map_lower_pages(&self, lower_gva: u64, pages: &[u64]) -> Result {
        for (i, &pa) in pages.iter().enumerate() {
            self.uat.map_lower_fw_range(
                lower_gva + (i as u64) * (PAGE_SIZE as u64), pa, PAGE_SIZE as u64,
                PTE_GPU_SHARED_RW,
            )?;
        }
        self.uat.sync_and_mirror();
        Ok(())
    }

    pub(crate) fn alloc_fw_obj_nosync(&self, size: usize, gpu_accessible: bool) -> Result<FwObj> {
        let pte = if gpu_accessible { PTE_GPU_FW_SHARED_RW } else { PTE_FW_SHARED_RW };
        self.pool.alloc_nosync(size, pte)
    }

    pub(crate) fn alloc_fw_obj_wc_nosync(
        &self, size: usize, gpu_accessible: bool,
    ) -> Result<FwObj> { self.pool.alloc_raw_wc(size, fw_obj_wc_pte(gpu_accessible), false) }

    fn alloc_cached_wc_nosync(
        &self, size: usize, family: CachedFamily, lower_gva: Option<u64>,
        attr_for: impl FnMut(usize) -> u64,
    ) -> Result<FwObj> {
        if !self.pool.try_reserve_cached(family, size) {
            self.pool.inner.lock().stats.allocated(family, false);
            return match lower_gva {
                Some(va) => self.alloc_fw_obj_with_lower_wc_nosync(size, va),
                None => self.alloc_fw_obj_wc_nosync(size, false),
            };
        }
        let mut obj = self.pool.alloc_raw_wc_with(size, family, false, attr_for)
            .inspect_err(|_| self.pool.unreserve_cached(family, size))?;
        if let Some(va) = lower_gva {
            if let Err(e) = self.uat.map_lower_fw_pages(va, &obj.pages, PTE_GPU_FW_SHARED_RW) {
                obj.cached = None;
                drop(obj);
                self.pool.unreserve_cached(family, size);
                return Err(e);
            }
            obj.lower_va = va;
        }
        self.pool.inner.lock().stats.allocated(family, true);
        Ok(obj)
    }

    fn alloc_cached_wb_nosync(
        &self, size: usize, family: CachedFamily, lower_gva: Option<u64>,
        attr_for: impl FnMut(usize) -> u64,
    ) -> Result<FwObj> {
        if !self.pool.try_reserve_cached(family, size) {
            self.pool.inner.lock().stats.allocated(family, false);
            return match lower_gva {
                Some(va) => self.alloc_fw_obj_with_lower_nosync(size, va),
                None => self.alloc_fw_obj_nosync(size, false),
            };
        }
        let mut obj = self.pool.alloc_raw_wb_with(size, family, false, attr_for)
            .inspect_err(|_| self.pool.unreserve_cached(family, size))?;
        if let Some(va) = lower_gva {
            if let Err(e) = self.uat.map_lower_fw_pages(va, &obj.pages, PTE_GPU_FW_SHARED_RW) {
                obj.cached = None;
                drop(obj);
                self.pool.unreserve_cached(family, size);
                return Err(e);
            }
            obj.lower_va = va;
        }
        self.pool.inner.lock().stats.allocated(family, true);
        Ok(obj)
    }

    pub(crate) fn alloc_fw_obj_wc_fw_cached_nosync(&self, size: usize) -> Result<FwObj> {
        self.alloc_cached_wc_nosync(size, CachedFamily::Descriptor, None, |_| {
            FW_OBJ_WC_FW_CACHED_PTE
        })
    }

    pub(crate) fn alloc_fw_obj_wb_fw_cached_nosync(&self, size: usize) -> Result<FwObj> {
        self.alloc_cached_wb_nosync(size, CachedFamily::Descriptor, None, |_| PTE_FW_CACHED_RW)
    }

    pub(crate) fn alloc_fw_obj_with_lower_wb_fw_cached_nosync(
        &self, size: usize, lower_gva: u64,
    ) -> Result<FwObj> {
        self.alloc_cached_wb_nosync(
            size, CachedFamily::Descriptor, Some(lower_gva), |_| PTE_FW_CACHED_RW,
        )
    }

    pub(crate) fn alloc_sksm_context_page_nosync(&self) -> Result<FwObj> {
        if self.spec.is_m5_family() || self.spec.is_classic() {
            return self.alloc_fw_obj_wc_nosync(SKSM_CTX_SIZE, false);
        }
        let witnessed = self.sksm_control_witnessed();
        let entry = self.pool.inner.lock().take_ctx(witnessed);
        if let Some(entry) = entry {
            return Ok(self.pool.reuse(entry));
        }
        self.alloc_cached_wc_nosync(SKSM_CTX_SIZE, CachedFamily::Context, None, |pg| {
            if pg == 1 { PTE_FW_CACHED_RW } else { PTE_FW_SHARED_RW }
        })
    }

    pub(crate) fn alloc_render_queues_nosync(&self) -> Result<FwObj> {
        let size = SKSM_RENDER_QUEUE_SIZE;
        if render_queue_pte(self.spec, 0) == PTE_FW_SHARED_RW {
            return self.alloc_fw_obj_wc_nosync(size, false);
        }
        let (witnessed, released) = self.control_progress();
        let entry = self.pool.inner.lock().take_qrec(witnessed, released);
        if let Some(entry) = entry {
            return Ok(self.pool.reuse(entry));
        }
        self.alloc_cached_wc_nosync(size, CachedFamily::Qrec, None, |pg| {
            render_queue_pte(self.spec, pg)
        })
    }

    pub(crate) fn alloc_fw_obj_with_lower_wc_fw_cached_nosync(
        &self, size: usize, lower_gva: u64, fw_cached: bool,
    ) -> Result<FwObj> {
        if !fw_cached { return self.alloc_fw_obj_with_lower_wc_nosync(size, lower_gva); }
        self.alloc_cached_wc_nosync(size, CachedFamily::Descriptor, Some(lower_gva), |_| {
            PTE_FW_CACHED_RW
        })
    }

    pub(crate) fn alloc_fw_obj_with_lower_wc_nosync(
        &self, size: usize, lower_gva: u64,
    ) -> Result<FwObj> {
        let mut obj = self.pool.alloc_raw_wc(size, PTE_GPU_FW_SHARED_RW, false)?;
        self.uat.map_lower_fw_pages(lower_gva, &obj.pages, PTE_GPU_FW_SHARED_RW)?;
        obj.lower_va = lower_gva;
        Ok(obj)
    }

    pub(crate) fn alloc_fw_obj_with_lower_nosync(
        &self, size: usize, lower_gva: u64,
    ) -> Result<FwObj> {
        let mut obj = self.pool.alloc_nosync(size, PTE_GPU_FW_SHARED_RW)?;
        self.uat.map_lower_fw_pages(lower_gva, &obj.pages, PTE_GPU_FW_SHARED_RW)?;
        obj.lower_va = lower_gva;
        Ok(obj)
    }

    pub(crate) fn register_tvb(&self, slot: u32, owner: tvb::Owner) {
        if let Some(pair) = tvb::pair(slot) {
            let old = self.sksm_tvb_queue.lock().owners[pair].replace(owner);
            drop(old);
        }
    }

    pub(crate) fn unregister_tvb(&self, slot: u32, token: u64) {
        if let Some(pair) = tvb::pair(slot) {
            let old = {
                let mut q = self.sksm_tvb_queue.lock();
                q.owners[pair].take_if(|o| o.token == token)
            };
            drop(old);
        }
    }

    fn tvb_current(&self, req: TvbGrowReq) -> bool {
        req.current(self.is_healthy(), self.reset_generation())
    }

    fn tvb_bound(&self, req: TvbGrowReq) -> bool { self.sksm_tvb_queue.lock().owner(req).is_some() }

    fn run_sksm_tvb_grow(&self) {
        while self.is_healthy() {
            let (req, owner) = {
                let q = self.sksm_tvb_queue.lock();
                if q.head == q.tail { return; }
                let req = q.ring[q.tail];
                (req, q.owner(req).cloned())
            };
            if self.tvb_current(req) { self.reply_tvb(req, owner.as_ref()); }
            if self.sksm_tvb_queue.lock().finish() { self.request_event_pass(); }
        }
    }

    fn reply_tvb(&self, req: TvbGrowReq, owner: Option<&tvb::Owner>) {
        let target = self.wedge_target.lock().clone();
        let ddev = target.as_ref().and_then(|dev| dev.registration_guard());
        let mut prepared = owner.zip(ddev.as_deref()).and_then(|(o, dev)| {
            o.prepare(dev, || self.tvb_current(req) && self.tvb_bound(req)).ok()
        });
        // Lock order: growth -> nonblocking gate -> DevCtl TX -> registry (leaf).
        let mut polls = 0;
        loop {
            let mut growth = owner.map(|o| o.growth.lock());
            let Ok(Some(gate)) = self.kick_gate(true) else {
                drop(growth);
                if !matches!(self.enter_kick_gate_no_sleep_wait(), Ok(Some(_)))
                    || !self.tvb_current(req) { return; }
                continue;
            };
            if !self.tvb_current(req) { return; }
            let mut posted = false;
            let result = self.sksm_devctl_try_post(true, |r| {
                if !self.tvb_current(req) { return Err(ECANCELED); }
                let grew = self.tvb_bound(req) && prepared.as_mut().zip(growth.as_deref_mut())
                        .is_some_and(|(plan, state)| plan.commit(state));
                req.reply(r, grew);
                posted = true;
                Ok(())
            });
            drop(growth);
            drop(gate);
            match result {
                Ok(_) => return,
                Err(_) if !self.tvb_current(req) => return,
                Err(EBUSY) if !posted && polls < 4000 => {
                    polls += 1;
                    fsleep(Delta::from_micros(50));
                }
                Err(_) => {
                    self.fail_stop("could not post TVB grow reply");
                    return;
                }
            }
        }
    }

    pub(crate) fn sksm_release_scheduler_state(&self, sched_cpu: *mut u8, sched_va: u64) -> bool {
        if !self.is_healthy() || sched_cpu.is_null() || sched_va == 0 { return false; }
        self.post_channel_error_acks();
        shim::flush_inval_range(sched_cpu, 64);
        // SAFETY: `sched_cpu` covers at least 0x4000 bytes of coherent DMA memory.
        let id = unsafe {
            [
                core::ptr::read_volatile(sched_cpu.add(0x26)),
                core::ptr::read_volatile(sched_cpu.add(0x00)),
                core::ptr::read_volatile(sched_cpu.add(0x01)),
                core::ptr::read_volatile(sched_cpu.add(0x04)),
            ]
        };
        let use_m5_rel = self.spec.is_m5_family() || self.spec.is_sksm_v26b123();
        let opcode = if use_m5_rel {
            abi::DEVCTL_M5_SCHED_RELEASE
        } else { abi::DEVCTL_G17P_SCHED_RELEASE };
        let Ok((next, release_seq)) = self.sksm_devctl_post_seq(!use_m5_rel, |r| {
            put_u32(r, 0x00, opcode);
            r[0x08..0x0c].copy_from_slice(&id);
            put_u64(r, 0x0c, sched_va);
        }) else { return false; };
        for _ in 0..4000 {
            if !self.is_healthy() { return false; }
            if use_m5_rel {
                if self.sksm_devctl_consumed(next) { return true; }
            } else if self.sksm_control_witnessed() >= release_seq {
                let mut tx = self.sksm_tx.lock();
                tx.control_released = tx.control_released.max(release_seq);
                return true;
            }
            fsleep(Delta::from_micros(50));
        }
        false
    }

    fn wait_sksm_devctl_consumed(&self, next: u32) -> bool {
        for _ in 0..4000 {
            if !self.is_healthy() { return false; }
            if self.sksm_devctl_consumed(next) { return true; }
            fsleep(Delta::from_micros(50));
        }
        false
    }

    pub(crate) fn sksm_release_freelist(&self, fl_gen: u64, fl_slot: u32) -> bool {
        if !self.is_healthy() || fl_gen == 0 { return false; }
        let Ok(next) = self.sksm_devctl_post(false, |r| {
            put_u32(r, 0x00, abi::DEVCTL_FREELIST_RELEASE);
            put_u64(r, 0x04, fl_gen);
            put_u32(r, 0x0c, fl_slot);
        }) else { return false; };
        self.wait_sksm_devctl_consumed(next)
    }

    pub(crate) fn sksm_context_kill(&self, sched_va: u64, cookie: u64) -> bool {
        if sched_va == 0 || cookie == 0 { return false; }
        self.post_channel_error_acks();
        let Ok(next) = self.sksm_devctl_post_waiting(true, |r| {
            put_u32(r, 0x00, abi::DEVCTL_CONTEXT_KILL);
            put_u64(r, 0x04, sched_va);
            put_u64(r, 0x0c, cookie);
        }) else { return false; };
        self.wait_sksm_devctl_consumed(next)
    }

    #[inline]
    pub(crate) fn next_pb_token(&self) -> u64 { self.sksm_pb_token.fetch_add(1, Ordering::Relaxed) }

    #[inline]
    pub(crate) fn is_classic_recovering(&self) -> bool {
        self.classic_recovery_active.load(Ordering::Acquire)
    }

    fn classic_recovery_phase(&self) -> u32 {
        let priv_cpu = load_ptr::<u8>(&self.priv_cpu_ptr);
        if priv_cpu.is_null() || !self.spec.is_classic() { return 0; }
        // SAFETY: `priv_cluster` covers the phase word and stays valid until `shutdown()`.
        unsafe {
            let p = priv_cpu.add(CLASSIC_RECOVERY_PHASE_OFF);
            shim::flush_inval_range(p, 64);
            u32::from_le(core::ptr::read_volatile(p.cast::<u32>()))
        }
    }

    pub(crate) fn enter_kick_gate(&self) -> Result<KickGateGuard<'_>> {
        self.kick_gate_inner(false, true)?.ok_or(EIO)
    }

    pub(crate) fn try_enter_kick_gate(&self) -> Option<KickGateGuard<'_>> {
        self.kick_gate_inner(true, false).ok().flatten()
    }

    fn enter_kick_gate_no_sleep_wait(&self) -> Result<Option<KickGateGuard<'_>>> {
        self.kick_gate_inner(false, false)
    }

    pub(crate) fn kick_gate(&self, from_kick: bool) -> Result<Option<KickGateGuard<'_>>> {
        self.kick_gate_inner(from_kick, !from_kick)
    }

    fn kick_gate_inner(
        &self, from_kick: bool, wait_for_sleep: bool,
    ) -> Result<Option<KickGateGuard<'_>>> {
        let mut waited_ms: u32 = 0;
        loop {
            let sleeping = self.sleep_paused.load(Ordering::Acquire);
            match kick_gate_sleep_step(sleeping, wait_for_sleep) {
                KickGateStep::Keep => return Ok(None),
                KickGateStep::Wait => {
                    if !self.healthy.load(Ordering::Acquire) { return Err(EIO); }
                    if shim::cond_resched_or_fatal() { return Err(EINTR); }
                    fsleep(Delta::from_millis(5));
                    continue;
                }
                KickGateStep::Enter => {}
            }
            let recovering = self.classic_recovery_active.load(Ordering::Acquire);
            match kick_gate_step(recovering, from_kick) {
                KickGateStep::Keep => return Ok(None),
                KickGateStep::Wait => {
                    if !self.healthy.load(Ordering::Acquire) { return Err(EIO); }
                    if waited_ms >= 12_000 { return Err(ETIMEDOUT); }
                    if shim::cond_resched_or_fatal() { return Err(EINTR); }
                    fsleep(Delta::from_millis(1));
                    waited_ms += 1;
                    continue;
                }
                KickGateStep::Enter => {}
            }
            self.kick_in_flight.fetch_add(1, Ordering::AcqRel);
            if !self.classic_recovery_active.load(Ordering::Acquire)
                && !self.sleep_paused.load(Ordering::Acquire) {
                return Ok(Some(KickGateGuard { fw: self }));
            }
            self.kick_in_flight.fetch_sub(1, Ordering::Release);
        }
    }

    pub(crate) fn admit_mesh(
        &self, vm_id: u32, exclusive: bool, ticket: &mut Option<Ticket>, wait_ms: u32,
        from_kick: bool,
    ) -> Result<MeshAdmission> {
        if ticket.is_none() {
            if !exclusive && !self.mesh_busy.load(Ordering::Acquire) {
                return Ok(MeshAdmission::Admitted);
            }
            *ticket = Some(Ticket::new(Job::new()?));
        }
        let job = ticket.as_ref().and_then(Ticket::job).ok_or(EINVAL)?.clone();
        loop {
            if !self.is_healthy() { return Err(EIO); }
            let blocker = {
                let mut st = self.mesh_admission.lock();
                let client = u64::from(vm_id);
                let blocker = if exclusive {
                    st.exclusive(client, &job, Job::ended)
                } else { st.compute(client, &job, Job::ended) };
                self.mesh_busy.store(st.busy(), Ordering::Release);
                blocker
            };
            let Some(other) = blocker else { return Ok(MeshAdmission::Admitted); };
            match mesh_behind(other.fence(), from_kick) {
                Some(behind) => return Ok(behind),
                None => other.wait_committed(wait_ms)?,
            }
        }
    }

    fn arm_classic_waiter_grace(&self, delay_ns: Option<u64>) {
        let Some(ns) = delay_ns else { return; };
        if !self.spec.is_classic()
            || !self.is_healthy()
            || self.shutdown_done.load(Ordering::Acquire)
        {
            return;
        }
        let w = self.classic_waiter_work();
        if w.is_null() { return; }
        if ns == 0 {
            shim::delayed_work_mod(w, 0);
        } else {
            let ms = ns.div_ceil(1_000_000).saturating_add(1).min(u64::from(u32::MAX)) as u32;
            shim::delayed_work_arm(w, ms);
        }
    }

    fn classic_wake_next_waiter(&self) {
        if !self.spec.is_classic() { return; }
        let mut wakes: [Option<Fence>; CLASSIC_WAKE_BATCH] =
            [const { None }; CLASSIC_WAKE_BATCH];
        let (wake_n, grace_delay) = self
            .classic_engine_track
            .lock()
            .take_next_wakes(shim::timer_ns(), &mut wakes);
        for f in wakes[..wake_n].iter().flatten() { f.signal(); }
        self.arm_classic_waiter_grace(grace_delay);
    }

    fn classic_wake_all_waiters(&self) {
        if !self.spec.is_classic() { return; }
        loop {
            let mut batch: [Option<Fence>; CLASSIC_WAKE_BATCH] =
                [const { None }; CLASSIC_WAKE_BATCH];
            let n = self.classic_engine_track.lock().drain_all_gates(&mut batch);
            for f in batch[..n].iter().flatten() {
                f.signal();
            }
            if n < batch.len() { break; }
        }
    }

    pub(crate) fn classic_begin_compute(
        &self, vm_id: u32, pipe: u64, turn: ClassicTurn, rt: bool,
    ) -> Result<ClassicClaim<'_>> {
        if !self.is_healthy() { return Err(EIO); }
        let kind = ClassicWaitKind::Compute { rt };
        let now = shim::timer_ns();
        let mut wakes: [Option<Fence>; CLASSIC_WAKE_BATCH] =
            [const { None }; CLASSIC_WAKE_BATCH];
        let mut wake_n = 0usize;
        let mut own_gate: Option<Fence> = None;
        let mut grace_delay: Option<u64> = None;
        let outcome = {
            let mut tr = self.classic_engine_track.lock();
            tr.prune_waiters(now);
            let parked = if let Some(f) = tr.initbm_blocker() {
                Some(tr.register_waiter(turn, vm_id, kind, Some(f), now))
            } else if tr.drain_holder(turn.queue, now) {
                Some(tr.register_waiter(turn, vm_id, kind, None, now))
            } else {
                let mut to_wait: Option<Fence> = None;
                other_vms_fences(&mut tr.active_comps, vm_id, &mut to_wait);
                other_vms_fences(&mut tr.active_renders, vm_id, &mut to_wait);
                if let Some(f) = to_wait {
                    Some(tr.register_waiter(turn, vm_id, kind, Some(f), now))
                } else if tr.pub_comps.iter().any(|&id| id != vm_id)
                    || tr.pub_renders.iter().any(|&id| id != vm_id)
                {
                    Some(tr.register_waiter(turn, vm_id, kind, None, now))
                } else {
                    None
                }
            };
            if let Some(gate) = parked {
                grace_delay = tr.next_grace_delay_ns(now);
                Ok(ClassicBegin::Blocked(gate))
            } else {
                let limit = if rt { 1 } else { usize::from(self.spec.vm_compute_pipes) };
                if let Some(blocker) = tr.compute_local_blocker(vm_id, pipe, rt, limit) {
                    let (own, n, delay) = tr.forget_waiter_batch(turn.queue, now, &mut wakes);
                    own_gate = own;
                    wake_n = n;
                    grace_delay = delay;
                    Ok(ClassicBegin::Blocked(blocker))
                } else if tr.outranked(vm_id, turn.prio) {
                    let gate = tr.register_waiter(turn, vm_id, kind, None, now);
                    grace_delay = tr.next_grace_delay_ns(now);
                    Ok(ClassicBegin::Blocked(gate))
                } else {
                    own_gate = tr.remove_waiter(turn.queue);
                    let pending = tr.pub_comps.len() + 1;
                    let reserve = (|| -> Result {
                        tr.active_comps.reserve(pending, GFP_NOWAIT)?;
                        if rt {
                            let pending = tr.pub_rt.len() + 1;
                            tr.active_rt.reserve(pending, GFP_NOWAIT)?;
                            tr.pub_rt.reserve(1, GFP_NOWAIT)?;
                        }
                        tr.pub_comps.push(vm_id, GFP_NOWAIT)?;
                        if rt { let _ = tr.pub_rt.push_within_capacity(vm_id); }
                        Ok(())
                    })();
                    if reserve.is_err() {
                        tr.release_drain(turn.queue);
                        let (n, delay) = tr.take_next_wakes(now, &mut wakes);
                        wake_n = n;
                        grace_delay = delay;
                    }
                    reserve.map(|()| ClassicBegin::Held)
                }
            }
        };
        if let Some(f) = own_gate { f.signal(); }
        for f in wakes[..wake_n].iter().flatten() { f.signal(); }
        self.arm_classic_waiter_grace(grace_delay);
        match outcome? {
            ClassicBegin::Blocked(f) => Ok(ClassicClaim::Blocked(f)),
            ClassicBegin::Held => Ok(ClassicClaim::Held(ClassicSubmitGuard {
                fw: self, vm_id, is_compute: true, mesh: false, rt,
            })),
        }
    }

    pub(crate) fn classic_forget_waiter(&self, queue: u32) {
        let mut wakes: [Option<Fence>; CLASSIC_WAKE_BATCH] =
            [const { None }; CLASSIC_WAKE_BATCH];
        let (own, wake_n, grace_delay) = self
            .classic_engine_track
            .lock()
            .forget_waiter_batch(queue, shim::timer_ns(), &mut wakes);
        if let Some(f) = own { f.signal(); }
        for f in wakes[..wake_n].iter().flatten() { f.signal(); }
        self.arm_classic_waiter_grace(grace_delay);
    }

    pub(crate) fn classic_begin_render(
        &self, vm_id: u32, mesh: bool, initbm: bool, turn: ClassicTurn,
    ) -> Result<ClassicClaim<'_>> {
        if !self.is_healthy() { return Err(EIO); }
        let kind = ClassicWaitKind::Render { mesh, initbm };
        let now = shim::timer_ns();
        let mut wakes: [Option<Fence>; CLASSIC_WAKE_BATCH] =
            [const { None }; CLASSIC_WAKE_BATCH];
        let mut wake_n = 0usize;
        let mut own_gate: Option<Fence> = None;
        let mut grace_delay: Option<u64> = None;
        let outcome = {
            let mut tr = self.classic_engine_track.lock();
            tr.prune_waiters(now);
            let parked = if let Some(f) = tr.initbm_blocker() {
                Some(tr.register_waiter(turn, vm_id, kind, Some(f), now))
            } else if tr.drain_holder(turn.queue, now) {
                Some(tr.register_waiter(turn, vm_id, kind, None, now))
            } else {
                let mut to_wait: Option<Fence> = None;
                if initbm && tr.engine_busy(&mut to_wait) {
                    tr.hold_drain(turn, to_wait.clone(), now);
                    Some(tr.register_waiter(turn, vm_id, kind, to_wait, now))
                } else {
                    let peer = tr.render_blockers(vm_id, mesh, &mut to_wait);
                    if let Some(f) = to_wait {
                        Some(tr.register_waiter(turn, vm_id, kind, Some(f), now))
                    } else if peer
                        || (!tr.is_drain_owner(turn.queue) && tr.outranked(vm_id, turn.prio))
                    {
                        Some(tr.register_waiter(turn, vm_id, kind, None, now))
                    } else {
                        None
                    }
                }
            };
            if let Some(gate) = parked {
                grace_delay = tr.next_grace_delay_ns(now);
                Ok(ClassicBegin::Blocked(gate))
            } else {
                own_gate = tr.remove_waiter(turn.queue);
                let claimed = tr.claim_render(vm_id, mesh);
                tr.release_drain(turn.queue);
                if claimed.is_err() {
                    let (n, delay) = tr.take_next_wakes(now, &mut wakes);
                    wake_n = n;
                    grace_delay = delay;
                }
                claimed.map(|()| ClassicBegin::Held)
            }
        };
        if let Some(f) = own_gate { f.signal(); }
        for f in wakes[..wake_n].iter().flatten() { f.signal(); }
        self.arm_classic_waiter_grace(grace_delay);
        match outcome? {
            ClassicBegin::Blocked(f) => Ok(ClassicClaim::Blocked(f)),
            ClassicBegin::Held => Ok(ClassicClaim::Held(ClassicSubmitGuard {
                fw: self, vm_id, is_compute: false, mesh, rt: false,
            })),
        }
    }

    pub(crate) fn classic_note_compute(&self, vm_id: u32, fence: Fence, rt: bool) {
        let mut tr = self.classic_engine_track.lock();
        let mut i = 0usize;
        while i < tr.active_comps.len() {
            if shim::fence_is_signaled(tr.active_comps[i].1.raw()) {
                let _ = tr.active_comps.swap_remove(i);
            } else { i += 1; }
        }
        if rt {
            tr.active_rt.retain(|(_, f)| !shim::fence_is_signaled(f.raw()));
            let _ = tr.active_rt.push_within_capacity((vm_id, fence.clone()));
        }
        let _ = tr.active_comps.push_within_capacity((vm_id, fence));
    }

    pub(crate) fn classic_base_bind(
        &self, page: &Arc<crate::vm::ClassicScsFw>, fence: &Fence,
    ) -> Option<Arc<crate::vm::ClassicScsFw>> { self.classic_base_bound.lock().bind(page, fence) }

    pub(crate) fn classic_scs_bind(
        &self, k: usize, page: &Arc<crate::vm::ClassicScsFw>, fence: &Fence,
    ) -> Option<Arc<crate::vm::ClassicScsFw>> {
        self.classic_scs_bound.lock().get_mut(k)?.bind(page, fence)
    }

    pub(crate) fn classic_note_render(&self, vm_id: u32, fence: Fence, mesh: bool, initbm: bool) {
        self.classic_engine_track.lock().note_render(vm_id, &fence, mesh, initbm);
    }

    pub(crate) fn register_sksm_queue(&self, qid: u32, queue_va: u64, pblock_cpu: usize) {
        if qid < MAX_QIDS {
            self.sksm_queue_va[qid as usize].store(queue_va, Ordering::Release);
            self.sksm_pblock_cpu[qid as usize].store(pblock_cpu as u64, Ordering::Release);
        }
    }

    pub(crate) fn unregister_sksm_queue(&self, qid: u32) {
        if qid < MAX_QIDS {
            self.sksm_pblock_cpu[qid as usize].store(0, Ordering::Release);
            self.sksm_queue_va[qid as usize].store(0, Ordering::Release);
        }
    }

    fn log_g17p_recovery_table(&self, priv_cpu: *mut u8, gen: u64) {
        let base_off = if self.spec.is_sksm_v26b123() { v26::STATUS_B_OFF } else { 0x340 };
        let table_off = base_off + 0x40b8;
        const RECORDS: usize = 256;
        const SHOWN: usize = 16;
        let Some(dev) = (!priv_cpu.is_null()).then(|| self.dev()).flatten() else { return };
        // SAFETY: `priv_cluster` covers the status block, the table included, while firmware runs.
        let table = unsafe { priv_cpu.add(table_off) };
        shim::flush_inval_range(table, RECORDS * 8);
        let mut listed = 0usize;
        for i in 0..RECORDS {
            // SAFETY: record `i < RECORDS` lies within the table.
            let (flags, stamp) =
                unsafe { (rd_u32(table.add(i * 8)), rd_u32(table.add(i * 8 + 4))) };
            if flags & 1 == 0 { break; }
            if listed < SHOWN {
                dev_warn!(
                    dev, "G17P recovery gen {} table record {}: queue {} stamp {:#x} flags {:#x}\n",
                    gen, i, (flags >> 4) & 0x7f, stamp, flags,
                );
            }
            listed += 1;
        }
        dev_warn!(dev, "G17P recovery gen {} table: {} records\n", gen, listed);
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn note_restart_replay(
        &self, qid: u32, asid: u32, n: usize, engine: &str, what: &str, members: &str,
        words: Option<[u64; 2]>,
    ) {
        let Some(dev) = self.dev() else { return };
        let sep = if members.is_empty() { "" } else { ":" };
        match words {
            Some([start, end]) => dev_warn!(dev,
                "G17P queue {} (asid {}): {} {} commands a GPU restart dropped unexecuted {} (first compute record [{}, {}]){}{}\n",
                qid, asid, n, engine, what, start, end, sep, members,
            ),
            None => dev_warn!(dev,
                "G17P queue {} (asid {}): {} {} commands a GPU restart dropped unexecuted {}{}{}\n",
                qid, asid, n, engine, what, sep, members,
            ),
        }
    }

    pub(crate) fn note_closed_for_open_client(
        &self, qid: u32, asid: u32, reset: u64, quarantined: bool,
    ) {
        if let Some(dev) = self.dev() {
            let tail = if quarantined {
                "a graph of it is quarantined"
            } else { "its graphs went back" };
            dev_warn!(dev,
                "G17P queue {} (asid {}) closed for its open client at reset {}: its VM failed as its own; {}\n",
                qid, asid, reset, tail,
            );
        }
    }

    pub(crate) fn log_kick_timeout(
        &self, site: &str, qid: u32, asid: u32, in_flight: u32, wait_ms: u32,
    ) {
        if let Some(dev) = self.dev() {
            dev_warn!(dev,
                "kick timeout site={} qid={} asid={} in_flight={} wait_ms={} healthy={} rgen={}\n",
                site, qid, asid, in_flight, wait_ms,
                self.healthy.load(Ordering::Acquire), self.reset_gen.load(Ordering::Acquire),
            );
        }
    }

    pub(crate) fn warn_render_target(
        &self, err: Error, pkt: &kernel::uapi::drm_aurora_pkt_render,
        bytes: &shim::RenderTargetBytes,
    ) {
        if !self.raw_dev.is_null() { shim::warn_render_target(self.raw_dev, err, pkt, bytes); }
    }

    pub(crate) fn log_m5_compute_pool_grown(&self, qid: u32, asid: u32, blocks: usize, va: u64) {
        if let Some(dev) = self.dev() {
            dev_dbg!(dev, "M5 compute pool qid={} asid={} grown to {} blocks at {:#x}\n",
                qid, asid, blocks, va);
        }
    }

    pub(crate) fn log_m5_render_pool_grown(&self, fs_qid: u32, asid: u32, blocks: usize, va: u64) {
        if let Some(dev) = self.dev() {
            dev_dbg!(dev, "M5 render pool fs_qid={} asid={} grown to {} blocks at {:#x}\n",
                fs_qid, asid, blocks, va);
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn log_sksm_quarantine(
        &self, kind: &str, qid: u32, asid: u32, drained: bool, submitted: u64, prod: u32, done: u32,
    ) {
        if let Some(dev) = self.dev() {
            dev_warn!(dev,
                "quarantining SKSM {} qid={} asid={} drained={} submitted={} prod={} done={}\n",
                kind, qid, asid, drained, submitted, prod, done,
            );
        }
    }

    fn publish_sksm_recovery_targets(&self) -> u32 {
        if self.spec.is_sksm_v26b123() { return 0; }
        let mut updated = 0u32;
        for slot in self.sksm_pblock_cpu.iter() {
            let ptr = load_ptr::<u8>(slot);
            if ptr.is_null() { continue; }
            shim::flush_inval_range(ptr, 0x80);
            // SAFETY: `ptr` points to a retained 0x80-byte coherent SKSM `PointerBlock`.
            unsafe {
                let prod = core::ptr::read_volatile(ptr.add(0x40).cast::<u32>());
                core::ptr::write_volatile(ptr.add(0x50).cast::<u32>(), prod);
            }
            shim::clean_range_nodsb(ptr, 0x80);
            updated += 1;
        }
        if updated > 0 { shim::dsb_sy(); }
        updated
    }

    fn run_classic_recovery(&self) {
        if self.classic_recovery_active.swap(true, Ordering::AcqRel) { return; }
        let finfo = self.classic_last_fault_info.swap(0, Ordering::AcqRel);
        let faddr = self.classic_last_fault_addr.swap(0, Ordering::AcqRel);
        let blamed_qid = self.classic_last_blamed_qid.swap(-1, Ordering::AcqRel);
        let blamed_gen = self.classic_last_blamed_gen.swap(0, Ordering::AcqRel);
        let fault_gen = self.classic_last_fault_gen.swap(0, Ordering::AcqRel);
        let priv_cpu = load_ptr::<u8>(&self.priv_cpu_ptr);
        if !priv_cpu.is_null() && self.healthy.load(Ordering::Acquire) {
            let is_classic = self.spec.is_classic();
            let is_m5 = self.spec.is_m5_family();
            let (gen_off, phase_off, kind): (usize, usize, &str) = if is_classic {
                (0x18000 + 0x5180, CLASSIC_RECOVERY_PHASE_OFF, "Classic 27.2")
            } else if is_m5 {
                (0x340 + 0x4ad0, 0x340 + 0x4ae0, "M5 HAL300")
            } else if self.spec.is_sksm_v26b123() {
                (v26::STATUS_B_OFF + 0x48f0, v26::STATUS_B_OFF + 0x4900, "SKSM 26B123")
            } else { (0x340 + 0x48f0, G17P_RECOVERY_PHASE_OFF, "G17P HAL200") };
            // SAFETY: `priv_cluster` covers `phase_off + 64` and stays valid until `shutdown()`.
            let phase_ptr = unsafe { priv_cpu.add(phase_off).cast::<u32>() };
            // SAFETY: `priv_cluster` covers `gen_off + 64` and stays valid until `shutdown()`.
            let gen_ptr = unsafe { priv_cpu.add(gen_off).cast::<u64>() };
            let read_phase = || -> u32 {
                shim::flush_inval_range(phase_ptr.cast::<u8>(), 64);
                // SAFETY: `phase_ptr` is within live `priv_cluster`.
                u32::from_le(unsafe { core::ptr::read_volatile(phase_ptr) })
            };
            let write_phase = |val: u32| {
                // SAFETY: `phase_ptr` is within live `priv_cluster`.
                unsafe { core::ptr::write_volatile(phase_ptr, val.to_le()) };
                shim::clean_range(phase_ptr.cast::<u8>(), 64);
            };
            let budget_ms: u32 = if is_classic { 1000 } else { 10_000 };
            let mut phase = read_phase();
            let mut waited_ms = 0u32;
            while phase == 0 && waited_ms < budget_ms && self.healthy.load(Ordering::Acquire) {
                fsleep(Delta::from_millis(1));
                waited_ms += 1;
                phase = read_phase();
                if phase == 0 && waited_ms >= 50 && !self.any_work_in_flight() { break; }
            }
            if phase == 0 && waited_ms >= budget_ms {
                self.fail_stop("GPU recovery did not reach phase 1 within its budget");
            }
            if phase == 1 && self.healthy.load(Ordering::Acquire) {
                'phase1: {
                    shim::flush_inval_range(gen_ptr.cast::<u8>(), 64);
                // SAFETY: `gen_ptr` is within live `priv_cluster`.
                let fw_gen = u64::from_le(unsafe { core::ptr::read_volatile(gen_ptr) });
                /* Exact Apple UAT fault_info layout:
                 * bits [22:17] = vm_slot (ASID), [16:9] = unit_code, [8:7] = level,
                 * bit 4 = read (1=R, 0=W), [3:1] = reason, addr = fault_addr << 6. */
                let fault_asid = ((finfo >> 17) & 0x3f) as u32;
                let fault_unit = ((finfo >> 9) & 0xff) as u32;
                let fault_level = ((finfo >> 7) & 3) as u32;
                let fault_rw = if (finfo & 0x10) != 0 { "R" } else { "W" };
                let fault_reason = ((finfo >> 1) & 7) as u32;
                let fault_va = faddr << 6;
                if let Some(dev) = self.dev().filter(|_| !is_classic) {
                    dev_warn!(dev,
                        "recovery gen={} blamed_qid={} asid={} unit={:#x} {} L{} rsn={} va={:#x}\n",
                        fw_gen, blamed_qid, fault_asid, fault_unit,
                        fault_rw, fault_level, fault_reason, fault_va,
                    );
                    if is_m5 {
                        // SAFETY: `priv_cluster` covers `0x340 + 0x4aa0 + 0x20` until `shutdown()`.
                        let rec = unsafe { priv_cpu.add(0x340 + 0x4aa0) };
                        shim::flush_inval_range(rec, 0x20);
                        // SAFETY: aligned offsets inside the 0x20-byte M5 recovery record.
                        let (r0, r8, rc, r10, r18) = unsafe {
                            (
                                rd_u32(rec), rd_u32(rec.add(0x08)), rd_u32(rec.add(0x0c)),
                                rd_u64(rec.add(0x10)), rd_u64(rec.add(0x18)),
                            )
                        };
                        dev_warn!(dev,
                            "M5 recovery record gen={} reason={} slots_walked={} slot_word={:#x} detail={:#x} slot_mask={:#x}\n",
                            fw_gen, rc, r0, r8, r10, r18,
                        );
                    }
                }
                let verdict = (!is_classic && !is_m5).then(|| {
                    self.g17p_restart_verdict(fw_gen, blamed_qid, blamed_gen, fault_asid, fault_gen)
                });
                let m5_guilty = if is_m5 {
                    self.m5_restart_verdict(fw_gen, blamed_qid, blamed_gen, fault_asid)
                } else { 0 };
                let mut drained = false;
                for _ in 0..KICK_GATE_DRAIN_MS {
                    if self.kick_in_flight.load(Ordering::Acquire) == 0 {
                        drained = true;
                        break;
                    }
                    fsleep(Delta::from_millis(1));
                }
                if !drained {
                    self.fail_stop("kick publishers did not leave the kick gate for a recovery");
                }
                if !drained || !self.healthy.load(Ordering::Acquire) { break 'phase1; }
                let mut restart_counts = (0usize, 0usize);
                if let Some(v) = verdict.as_ref() {
                    for ent in self.slots.lock().iter().flatten() {
                        let guilty =
                            v.guilty & (1u64 << (ent.asid & 63)) != 0 && ent.reg_gen < v.before;
                        if guilty {
                            ent.slot.note_fault_hardirq(
                                kernel::uapi::drm_aurora_vm_status_code_DRM_AURORA_VM_STATUS_FAULT,
                            );
                        }
                        let (failed, kept) = ent.slot.mark_g17p_restart(guilty);
                        restart_counts.0 += failed;
                        restart_counts.1 += kept;
                    }
                }
                if !is_classic { self.publish_sksm_recovery_targets(); }
                write_phase(2);
                let max_ack_ms: u32 = if is_classic { 500 } else { 10_000 };
                let mut ack_ms = 0u32;
                let mut cur = read_phase();
                while cur != 3 && ack_ms < max_ack_ms && self.healthy.load(Ordering::Acquire) {
                    fsleep(Delta::from_millis(1));
                    ack_ms += 1;
                    cur = read_phase();
                }
                let recovered = cur == 3;
                if recovered {
                    if !is_classic && !is_m5 { self.log_g17p_recovery_table(priv_cpu, fw_gen); }
                    write_phase(0);
                    let r = self.reset_gen.fetch_add(1, Ordering::AcqRel) + 1;
                    if let Some(dev) = self.dev() {
                        dev_warn!(
                            dev, "{} GPU recovery gen={} (reset={}) resumed\n", kind, fw_gen, r,
                        );
                    }
                } else {
                    if let Some(dev) = self.dev() {
                        dev_err!(
                            dev, "{} GPU recovery timed out waiting for phase 3 (phase={})\n",
                            kind, cur,
                        );
                    }
                    self.fail_stop("GPU recovery did not reach phase 3");
                }
                if !is_classic {
                    let _tx = self.sksm_tx.lock();
                    self.release_m5_gating_hold();
                }
                if recovered {
                    for qid in 0..MAX_QIDS as usize {
                        let slots = self.slots.lock();
                        let Some(ent) = slots[qid].as_ref() else { continue; };
                        ent.slot.end_held_traversal();
                        if let Some(v) = verdict.as_ref() {
                            if v.guilty & (1u64 << (ent.asid & 63)) != 0 && ent.reg_gen < v.before {
                                ent.slot.abort_all(EIO);
                                ent.slot.kick_worker();
                            } else {
                                // SAFETY: as in `retire_qid_hardirq`.
                                let hw_stamp = unsafe { Self::read_user_stamp(ent) };
                                ent.slot.retire_hardirq(hw_stamp, shim::timer_counter());
                            }
                            continue;
                        }
                        let blamed = if is_m5 {
                            m5_guilty & (1u64 << (ent.asid & 63)) != 0 && ent.reg_gen < fault_gen
                        } else {
                            blamed_qid >= 0 && ent.reg_gen == blamed_gen
                                && (qid as u32 == blamed_qid as u32
                                    || ent.aux_qid == blamed_qid as u32)
                        };
                        let guilty = blamed || (fault_asid != 0
                                && ent.asid == fault_asid && ent.reg_gen < fault_gen);
                        // SAFETY: as in `retire_qid_hardirq`.
                        let hw_stamp = unsafe { Self::read_user_stamp(ent) };
                        ent.slot.retire_hardirq(hw_stamp, shim::timer_counter());
                        if guilty {
                            ent.slot.note_fault_hardirq(
                                kernel::uapi::drm_aurora_vm_status_code_DRM_AURORA_VM_STATUS_FAULT,
                            );
                            ent.slot.abort_all(EIO);
                        } else { ent.slot.abort_all(ECANCELED); }
                    }
                    if verdict.is_some() && restart_counts != (0, 0) {
                        if let Some(dev) = self.dev() {
                            dev_warn!(dev,
                                "G17P GPU recovery gen {}: {} commands were interrupted and fail; {} renders that had not started run after the restart\n",
                                fw_gen, restart_counts.0, restart_counts.1,
                            );
                        }
                    }
                    self.maybe_clear_pmp_gpu_busy();
                    if !is_classic { self.reclaim_quarantined_sksm(); }
                }
                }
            }
        }
        self.classic_recovery_active.store(false, Ordering::Release);
        if self.spec.is_classic() {
            self.reclaim_quarantined_classic();
            self.classic_wake_all_waiters();
        }
    }

    fn retire_all_slots_locked(slots: &[Option<SlotEntry>]) {
        for ent in slots.iter().flatten() {
            // SAFETY: as in `retire_qid_hardirq`.
            let hw_stamp = unsafe { Self::read_user_stamp(ent) };
            ent.slot.retire_hardirq(hw_stamp, shim::timer_counter());
        }
    }

    fn is_sksm_render(e: &SlotEntry) -> bool {
        e.watch.as_ref().is_some_and(|w| w.sksm.as_ref().is_some_and(|s| s.render))
    }

    fn log_running_render(
        dev: &kernel::device::Device, tag: &str, gen: u64, qid: usize, e: &SlotEntry, start: u64,
        now_ns: u64,
    ) {
        let age_us =
            now_ns.saturating_sub(shim::counter_to_ns(start, crate::fence::COMMAND_TIMESTAMP_HZ))
                / 1000;
        dev_warn!(dev,
            "{} recovery gen {}: running render of asid {} (queues {}/{}): tiler start {} ({} us before the halt)\n",
            tag, gen, e.asid, e.aux_qid, qid, start, age_us,
        );
    }

    fn log_verdict_line(
        dev: &kernel::device::Device, tag: &str, gen: u64, (blamed_qid, asid): (i32, u32),
        is_guilty: bool, why: &str, m5_suffix: &str,
    ) {
        if is_guilty {
            dev_warn!(
                dev, "{} recovery gen {}: firmware blamed queue {}; asid {} guilty: {}{}\n",
                tag, gen, blamed_qid, asid, why, m5_suffix,
            );
        } else {
            dev_warn!(dev,
                "{} recovery gen {}: firmware blamed queue {}; asid {} collateral, its work discarded and its device kept: {}\n",
                tag, gen, blamed_qid, asid, why,
            );
        }
    }

    fn m5_restart_verdict(
        &self, fw_gen: u64, blamed_qid: i32, blamed_gen: u64, fault_asid: u32,
    ) -> u64 {
        let restart = self.reset_generation();
        let slots = self.slots.lock();
        Self::retire_all_slots_locked(&slots[..]);
        let owner = |(q, e): &(usize, &SlotEntry)| {
            e.reg_gen == blamed_gen && blamed_qid >= 0
                && (*q as i32 == blamed_qid || e.aux_qid as i32 == blamed_qid)
        };
        let blame = m5_restart_blame(
            blamed_qid, slots.iter().enumerate().filter_map(|(q, e)| e.as_ref().map(|e| (q, e)))
            .filter(|(_, e)| e.reg_gen == blamed_gen)
            .map(|(q, e)| (q as u32, e.aux_qid, e.asid, e.slot.in_flight())),
        );
        let suspects = || {
            slots.iter().enumerate().filter_map(|(q, e)| e.as_ref().map(|e| (q, e)))
                .filter(|(_, e)| Self::is_sksm_render(e)).filter_map(move |(q, e)| {
                    let start = e.slot.running_start();
                    let blamed = matches!(blame, M5Blame::Render(_)) && owner(&(q, e));
                    (start.is_some() || blamed).then_some((q, e, start))
                })
        };
        let dev = self.dev();
        let now_ns = shim::counter_to_ns(shim::timer_counter(), shim::timer_freq());
        if let Some(dev) = dev {
            for (qid, e, start) in suspects() {
                if let Some(start) = start {
                    Self::log_running_render(dev, "M5", fw_gen, qid, e, start, now_ns);
                }
            }
        }
        let mut running = 0u64;
        let progress = if fault_asid != 0 {
            None
        } else {
            let v = progress_verdict(suspects().map(|(_, e, start)| {
                if start.is_some() { running |= 1u64 << (e.asid & 63); }
                (e.asid, e.slot.running_before(restart), e.slot.vm_failed())
            }));
            for (_, e, _) in suspects() { e.slot.note_running(restart); }
            v
        };
        drop(slots);
        let guilty = match progress {
            _ if fault_asid != 0 => 1u64 << (fault_asid & 63),
            Some(p) => p.guilty,
            None => 0,
        };
        let Some(dev) = dev else { return guilty };
        let line = |asid, g, why| {
            Self::log_verdict_line(
                dev, "M5", fw_gen, (blamed_qid, asid), g, why, "; its VM's work fails",
            )
        };
        if fault_asid != 0 {
            line(fault_asid, true, "a GPU page fault of its VM");
        } else if let Some(p) = progress {
            for asid in (0..64u32).filter(|a| p.suspects & (1u64 << a) != 0) {
                let bit = 1u64 << asid;
                let why = if p.guilty & bit == 0 {
                    if running & bit != 0 {
                        "its render was running"
                    } else { "its blamed render was in flight" }
                } else if p.failed != 0 {
                    "its VM had failed before this restart"
                } else {
                    "its render pair was a suspect at the previous restart too, and none of its work ran to its end since"
                };
                line(asid, p.guilty & bit != 0, why);
            }
        } else {
            let why = match blame {
                M5Blame::Compute => "a compute queue, which a restart does not fail",
                M5Blame::Unowned => "no queue holds it",
                M5Blame::Idle | M5Blame::Render(_) => "nothing of it was in flight",
            };
            dev_warn!(
                dev, "M5 recovery gen {}: firmware blamed queue {}; no culprit: {}\n",
                fw_gen, blamed_qid, why,
            );
        }
        guilty
    }

    fn g17p_restart_verdict(
        &self, gen: u64, blamed_qid: i32, blamed_gen: u64, fault_asid: u32, fault_gen: u64,
    ) -> G17pVerdict {
        let slots = self.slots.lock();
        let verdict_gen = self.slot_reg_gen.load(Ordering::Relaxed);
        let restart = self.reset_generation();
        Self::retire_all_slots_locked(&slots[..]);
        let blamed = slots.iter()
            .enumerate().filter_map(|(qid, o)| o.as_ref().map(|e| (qid as i32, e)))
            .find(|&(qid, e)| {
                blamed_qid >= 0 && e.reg_gen == blamed_gen
                    && (qid == blamed_qid || e.aux_qid as i32 == blamed_qid)
            }).map(|(_, e)| e);
        let now_ns = shim::counter_to_ns(shim::timer_counter(), shim::timer_freq());
        let running = || {
            slots.iter().enumerate().filter_map(|(qid, o)| o.as_ref().map(|e| (qid, e)))
                .filter(|(_, e)| Self::is_sksm_render(e))
                .filter_map(|(qid, e)| e.slot.running_start().map(|start| (qid, e, start)))
        };
        if let Some(dev) = self.dev() {
            for (qid, e, start) in running() {
                Self::log_running_render(dev, "G17P", gen, qid, e, start, now_ns);
            }
        }
        let progress = g17p_progress_verdict(running().map(|(_, e, start)| {
            (e.asid, start, e.slot.running_before(restart), e.slot.vm_failed())
        }));
        let (verdict, why) = if fault_asid != 0 {
            (Blame::Guilty(fault_asid), "a GPU page fault of its VM")
        } else if let Some(progress) = progress {
            for (_, e, _) in running() {
                e.slot.note_running(restart);
                e.slot.note_collateral();
            }
            (Blame::Running(progress), "")
        } else {
            match blamed {
                None => (Blame::None, "the blamed queue has no owner"),
                Some(e) if !Self::is_sksm_render(e) => (
                    Self::unconfirmed(e.asid, core::iter::once(e)),
                    "the firmware's blame of a compute queue",
                ),
                Some(e) => match e.slot.g17p_front() {
                    Some(crate::fence::G17pFront::Unstarted) => (
                        Self::unconfirmed(e.asid, core::iter::once(e)),
                        "its blamed render reads unstarted",
                    ),
                    Some(crate::fence::G17pFront::Finished) => {
                        (Blame::None, "every render of the blamed pair finished")
                    }
                    Some(crate::fence::G17pFront::Started) | None => (
                        Self::unconfirmed(e.asid, core::iter::once(e)),
                        "the firmware's blame stands",
                    ),
                },
            }
        };
        drop(slots);
        let guilty = match verdict {
            Blame::Guilty(asid) => 1u64 << (asid & 63),
            Blame::Running(p) => p.guilty,
            Blame::Collateral(_) | Blame::None => 0,
        };
        if let Some(dev) = self.dev() {
            let line = |asid, g, why| {
                Self::log_verdict_line(dev, "G17P", gen, (blamed_qid, asid), g, why, "")
            };
            match verdict {
                Blame::Guilty(asid) => line(asid, true, why),
                Blame::Collateral(asid) => line(asid, false, why),
                Blame::Running(p) => {
                    for asid in (0..64u32).filter(|a| p.suspects & (1u64 << a) != 0) {
                        let why = if p.guilty & (1u64 << asid) == 0 {
                            if p.guilty != 0 {
                                "its render was running, behind the guilty VM's"
                            } else { "its render was running" }
                        } else if p.failed != 0 {
                            "its VM had failed before this restart"
                        } else {
                            "its render pair was running at the previous restart too, and none of its work ran to its end since"
                        };
                        line(asid, p.guilty & (1u64 << asid) != 0, why);
                    }
                }
                Blame::None => dev_warn!(
                    dev, "G17P recovery gen {}: firmware blamed queue {}; no culprit: {}\n",
                    gen, blamed_qid, why,
                ),
            }
        }
        G17pVerdict {
            guilty, before: if fault_asid != 0 && fault_gen != 0 { fault_gen } else { verdict_gen },
        }
    }

    fn unconfirmed<'a>(asid: u32, pairs: impl Iterator<Item = &'a SlotEntry> + Clone) -> Blame {
        if pairs.clone().any(|e| e.slot.collateral_before()) { return Blame::Guilty(asid); }
        for e in pairs { e.slot.note_collateral(); }
        Blame::Collateral(asid)
    }

    pub(crate) fn checkout_classic_comp_pipe(&self, qid: u32) -> Result<KBox<ClassicCompPipe>> {
        if (qid as usize) >= CLASSIC_COMP_MAX_PIPES { return Err(EINVAL); }
        if let Some(pipe) = self.classic_comp_pipes.lock()[qid as usize].take() { return Ok(pipe); }
        let is_g15_abi = self.spec.is_classic_g15();
        let event_id = 15 + qid;
        let work_gva = 0x70_0010_0000 + u64::from(qid) * (CL_WORK_TOTAL_BYTES as u64);
        let fw_scratch = self.alloc_fw_obj_wc_nosync(CL_PIPE_SCRATCH_BYTES, true)?;
        let fw_cached = self.alloc_fw_obj_wb_fw_cached_nosync(CL_PIPE_CACHED_BYTES)?;
        /* Keep compute work_obj upper alias uncached so host reads of CL_COMPUTE_TICKS_OFF
         * (0x7ec) always observe firmware-written ticks without ASC cache staleness (#5487). */
        let work_obj = self.alloc_fw_obj_with_lower_nosync(CL_WORK_TOTAL_BYTES, work_gva)?;
        self.sync_and_tlbi_fw();
        let base = fw_scratch.gpu_va;
        let cbase = fw_cached.gpu_va;
        let threshold_va = base + CL_THRESHOLD_OFF as u64;
        let qstate_va = base + CL_QSTATE_OFF as u64;
        let job_list_va = cbase + CL_JOB_LIST_OFF as u64;
        let ring_va = cbase + CL_RING_OFF as u64;
        let qinfo_va = cbase + CL_QINFO_OFF as u64;
        let sched_ctx_va = self.classic_sched_ctx_va();
        // SAFETY: `fw_scratch.cpu` (`0x4000`) and `fw_cached.cpu` (`0x8000`) are distinct DMA objs.
        unsafe {
            let s = core::slice::from_raw_parts_mut(fw_scratch.cpu, CL_PIPE_SCRATCH_BYTES);
            put_u64(s, CL_THRESHOLD_OFF, 1);
            put_u32(s, CL_QSTATE_OFF + 0x50, 256); /* CAP */
            let c = core::slice::from_raw_parts_mut(fw_cached.cpu, CL_PIPE_CACHED_BYTES);
            put_u64(c, CL_JOB_LIST_OFF + 0x08, job_list_va);
            for eng in 0..3usize {
                let off = CL_NOTIFIER_OFF + eng * 0x200;
                crate::cmd::encode_classic_notifier(
                    &mut c[off..off + 0x118], threshold_va + (eng as u64) * 8, 1,
                );
            }
            put_u64(c, CL_NOTIFIER_OFF + 0x400, threshold_va);
            crate::cmd::encode_classic_qinfo(
                &mut c[CL_QINFO_OFF..CL_QINFO_OFF + 0x24c0], is_g15_abi, qstate_va, ring_va,
                job_list_va, qinfo_va, sched_ctx_va,
            );
        }
        fw_cached.clean_all();
        shim::dsb_sy();
        Ok(KBox::new(
            ClassicCompPipe {
                qid, event_id, fw_scratch, fw_cached, work_obj, work_gva, head: 0, submitted: 0,
                stamp_base: 0, last_target: 0, last_rgen: 0, registered: false,
            },
            GFP_KERNEL,
        )?)
    }

    pub(crate) fn return_classic_comp_pipe(&self, pipe: KBox<ClassicCompPipe>) {
        let qid = pipe.qid as usize;
        if qid < CLASSIC_COMP_MAX_PIPES { self.classic_comp_pipes.lock()[qid] = Some(pipe); }
    }

    pub(crate) fn checkout_classic_render_pipe(&self, uid: u64) -> Result<KBox<ClassicRenderPipe>> {
        let mut waited = 0u32;
        let (pair_id, existing) = loop {
            let found = {
                let mut pool = self.classic_render_pipes.lock();
                let mut pairs = [PairLease::Taken; CLASSIC_RENDER_MAX_PAIRS];
                for (id, p) in pairs.iter_mut().enumerate() {
                    if (pool.in_use & (1u32 << id)) == 0 {
                        *p = pair_lease(
                            pool.pipes[id].as_ref()
                                .and_then(|pipe| pipe.pool.as_ref().map(|rp| rp.owner())),
                        );
                    }
                }
                classic_pair_pick(&pairs, uid).map(|(id, _)| {
                    pool.in_use |= 1u32 << id;
                    (id as u32, pool.pipes[id].take())
                })
            };
            if let Some(pair) = found { break pair; }
            if waited >= 250 || !self.is_healthy() { return Err(ENOSPC); }
            waited += 1;
            fsleep(Delta::from_millis(2));
        };
        if let Some(pipe) = existing { return Ok(pipe); }
        let init_res: Result<KBox<ClassicRenderPipe>> = (|| {
            let is_g15_abi = self.spec.is_classic_g15();
            let (ta_event_id, fs_event_id) = if pair_id < 8 {
                (0x70 + 2 * pair_id, 0x71 + 2 * pair_id)
            } else { (0x58 + 2 * (pair_id - 8), 0x59 + 2 * (pair_id - 8)) };
            let rgraph = self.alloc_fw_obj_wc_nosync(CL_R_GRAPH_BYTES, true)?;
            let rgraph_cached = self.alloc_fw_obj_wb_fw_cached_nosync(CL_R_CACHED_BYTES)?;
            let rwork_gva = CL_R_WORK_BASE_GVA
                + u64::from(pair_id) * (CL_R_WORK_TOTAL_BYTES as u64);
            let rwork =
                self.alloc_fw_obj_with_lower_wb_fw_cached_nosync(CL_R_WORK_TOTAL_BYTES, rwork_gva)?;
            self.sync_and_tlbi_fw();
            let rbase = rgraph.gpu_va;
            let rcbase = rgraph_cached.gpu_va;
            let r_thresh_va = rbase + CL_R_THRESHOLD_OFF as u64;
            let ta_qs_va = rbase + CL_R_TA_QSTATE_OFF as u64;
            let fs_qs_va = rbase + CL_R_FS_QSTATE_OFF as u64;
            let ta_jl_va = rcbase + CL_R_TA_JOB_LIST_OFF as u64;
            let fs_jl_va = rcbase + CL_R_FS_JOB_LIST_OFF as u64;
            let ta_rg_va = rcbase + CL_R_TA_RING_OFF as u64;
            let fs_rg_va = rcbase + CL_R_FS_RING_OFF as u64;
            let ta_qi_va = rcbase + CL_R_TA_QINFO_OFF as u64;
            let fs_qi_va = rcbase + CL_R_FS_QINFO_OFF as u64;
            let sched_ctx_va = self.classic_sched_ctx_va();
            // SAFETY: `rgraph.cpu` (`0x4000`) and `rgraph_cached.cpu` (`0x8000`) are distinct objs.
            unsafe {
                let rs = core::slice::from_raw_parts_mut(rgraph.cpu, CL_R_GRAPH_BYTES);
                put_u64(rs, CL_R_THRESHOLD_OFF, 2);
                put_u64(rs, CL_R_THRESHOLD_OFF + 8, 2);
                put_u32(rs, CL_R_TA_QSTATE_OFF + 0x50, 256);
                put_u32(rs, CL_R_FS_QSTATE_OFF + 0x50, 256);
                for eng in 0..3usize {
                    let off = CL_R_TA_NOTIFIER_OFF + eng * 0x200;
                    crate::cmd::encode_classic_notifier(
                        &mut rs[off..off + 0x118], r_thresh_va + (eng as u64) * 8, 1,
                    );
                }
                let rc = core::slice::from_raw_parts_mut(rgraph_cached.cpu, CL_R_CACHED_BYTES);
                put_u64(rc, CL_R_TA_JOB_LIST_OFF + 0x08, ta_jl_va);
                put_u64(rc, CL_R_FS_JOB_LIST_OFF + 0x08, fs_jl_va);
                for eng in 0..3usize {
                    let off = CL_R_FS_NOTIFIER_OFF + eng * 0x200;
                    crate::cmd::encode_classic_notifier(
                        &mut rc[off..off + 0x118], r_thresh_va + (eng as u64) * 8, 1,
                    );
                }
                crate::cmd::encode_classic_qinfo(
                    &mut rc[CL_R_TA_QINFO_OFF..CL_R_TA_QINFO_OFF + 0x24c0], is_g15_abi, ta_qs_va,
                    ta_rg_va, ta_jl_va, ta_qi_va, sched_ctx_va,
                );
                crate::cmd::encode_classic_qinfo(
                    &mut rc[CL_R_FS_QINFO_OFF..CL_R_FS_QINFO_OFF + 0x24c0], is_g15_abi, fs_qs_va,
                    fs_rg_va, fs_jl_va, fs_qi_va, sched_ctx_va,
                );
            }
            rgraph_cached.clean_all();
            shim::dsb_sy();
            Ok(KBox::new(
                ClassicRenderPipe {
                    pair_id, ta_event_id, fs_event_id, rgraph, rgraph_cached, rwork, rwork_gva,
                    ta_head: 0,
                    fs_head: 0, submitted: 0, stamp_base: 0, last_target: 0,
                    last_clustered_ta_target: 0, last_rgen: 0,
                    slot_target: [0; crate::vm::CLASSIC_RENDER_SLOTS],
                    slot_ta_head: [0; crate::vm::CLASSIC_RENDER_SLOTS],
                    slot_fs_head: [0; crate::vm::CLASSIC_RENDER_SLOTS], registered: false,
                    pool: None, idle_since: None, scs_mode: false, scs_bound: ScsBinding::NONE,
                },
                GFP_KERNEL,
            )?)
        })();
        if init_res.is_err() {
            let mut pool = self.classic_render_pipes.lock();
            pool.in_use &= !(1u32 << pair_id);
        }
        init_res
    }

    pub(crate) fn return_classic_render_pipe(&self, mut pipe: KBox<ClassicRenderPipe>) {
        pipe.idle_since = Some(Instant::now());
        let dirty = pipe.pool.as_ref().is_some_and(|rp| rp.owner() != 0);
        let id = pipe.pair_id as usize;
        if id < CLASSIC_RENDER_MAX_PAIRS {
            let mut pool = self.classic_render_pipes.lock();
            pool.pipes[id] = Some(pipe);
            pool.in_use &= !(1u32 << id);
        }
        if dirty {
            let ms = crate::vm::CLASSIC_REINIT_IDLE.as_millis_ceil().clamp(1, 1000) as u32;
            shim::delayed_work_arm(self.classic_scrub_work(), ms);
        }
    }

    fn run_classic_scrub(&self) {
        let mut next: Option<Delta> = None;
        loop {
            if self.shutdown_done.load(Ordering::Acquire) || !self.is_healthy() { return; }
            let Some(_gate) = self.try_enter_kick_gate() else { return; };
            let now = Instant::now();
            let taken = {
                let mut pool = self.classic_render_pipes.lock();
                let mut found = None;
                for id in 0..CLASSIC_RENDER_MAX_PAIRS {
                    if (pool.in_use & (1u32 << id)) != 0 { continue; }
                    let Some(pipe) = pool.pipes[id].as_ref() else { continue; };
                    if pipe.pool.as_ref().is_none_or(|rp| rp.owner() == 0) { continue; }
                    let idle = pipe.idle_since.map_or(Delta::ZERO, |t| now - t);
                    let left = crate::vm::CLASSIC_REINIT_IDLE - idle;
                    if left.is_negative() || left.is_zero() {
                        pool.in_use |= 1u32 << id;
                        found = pool.pipes[id].take();
                        break;
                    }
                    next = Some(next.map_or(left, |n| n.min(left)));
                }
                found
            };
            let Some(pipe) = taken else { break; };
            if let Some(rp) = pipe.pool.as_deref() {
                let _ = crate::vm::Vm::scrub_classic_render_pair(rp);
            }
            let id = pipe.pair_id as usize;
            let mut pool = self.classic_render_pipes.lock();
            pool.pipes[id] = Some(pipe);
            pool.in_use &= !(1u32 << id);
        }
        if let Some(delay) = next {
            let ms = delay.as_millis_ceil().clamp(1, i64::from(u32::MAX)) as u32;
            shim::delayed_work_arm(self.classic_scrub_work(), ms);
        }
    }

    pub(crate) fn take_sksm_comp_graph(
        &self, qid: u32,
    ) -> Option<KBox<crate::queue::SksmComputeGraph>> {
        let idx = qid.checked_sub(SKSM_COMP_QID_BASE)? as usize;
        self.sksm_comp_graphs.lock().take(idx)
    }

    pub(crate) fn return_sksm_comp_graph(&self, g: KBox<crate::queue::SksmComputeGraph>) {
        if let Some(idx) = g.qid.checked_sub(SKSM_COMP_QID_BASE) {
            let i = idx as usize;
            if i < SKSM_COMP_GRAPH_SLOTS {
                let dirty = g.scrub_pending();
                g.ctx.note_retained();
                self.sksm_comp_graphs.lock().put(i, g, Instant::now());
                if dirty { self.arm_sksm_scrub(); }
            }
        }
    }

    fn sksm_comp_qids_held(&self) -> u64 {
        const_assert!(SKSM_COMP_QID_BASE as usize + SKSM_COMP_GRAPH_SLOTS <= u64::BITS as usize);
        let word = self.qids.lock().bitmap[0];
        (word >> SKSM_COMP_QID_BASE) & (u64::MAX >> (u64::BITS as usize - SKSM_COMP_GRAPH_SLOTS))
    }

    fn foreign_work(&self, own: u128, now: u64) -> (bool, bool, bool) {
        let slots = self.slots.lock();
        let (mut compute, mut render, mut retired_at) = (false, false, 0u64);
        for (qid, e) in slots.iter().enumerate() {
            let Some(e) = e.as_ref() else { continue; };
            retired_at = retired_at.max(e.slot.newest_retired().1);
            let Some(w) = e.watch.as_ref().and_then(|w| w.sksm.as_ref()) else { continue; };
            let mine = |q: u32| 1u128.checked_shl(q).is_some_and(|bit| own & bit != 0);
            if mine(qid as u32) || (w.render && mine(e.aux_qid)) || e.slot.in_flight() == 0 {
                continue;
            }
            if w.render { render = true; } else { compute = true; }
        }
        let stalled = retired_at == 0 || now.saturating_sub(retired_at) >= SKSM_LIVENESS_NS;
        (compute, render, stalled)
    }

    fn kill_decision(&self, own: u128, failed: bool, held_ns: u64, now: u64) -> KillNow {
        let (compute, render, stalled) = self.foreign_work(own, now);
        let token = now.saturating_sub(self.kill_beside_at.load(Ordering::Relaxed))
            >= SKSM_KILL_BESIDE_INTERVAL_NS;
        sksm_kill_now(
            self.spec.is_m5_family(), failed, compute, render, stalled, held_ns, token,
            self.ledger.pressed(),
        )
    }

    pub(crate) fn kill_or_hold(
        &self, ctx: &Arc<crate::queue::SksmContext>, cookie: u64, failed: bool,
    ) {
        ctx.poison();
        let now = crate::fence::now_ns();
        if self.kill_decision(ctx.qid_mask(), failed, 0, now) == KillNow::Hold {
            let kill = HeldKill { ctx: ctx.clone(), cookie, failed, since: now };
            if self.held_kills.lock().push(kill, GFP_KERNEL).is_ok() { return; }
        }
        let _ = self.sksm_context_kill(ctx.scheduler_va(), cookie);
    }

    fn post_held_kills(&self) {
        loop {
            if !self.is_healthy() || self.is_classic_recovering() { return; }
            let now = crate::fence::now_ns();
            let (kill, why, held_ns) = {
                let mut held = self.held_kills.lock();
                let mut pick = None;
                for (i, k) in held.iter().enumerate() {
                    let held_ns = now.saturating_sub(k.since);
                    let why = self.kill_decision(k.ctx.qid_mask(), k.failed, held_ns, now);
                    if why != KillNow::Hold {
                        pick = Some((i, why, held_ns));
                        break;
                    }
                }
                let Some((i, why, held_ns)) = pick else { return; };
                let Ok(kill) = held.remove(i) else { return; };
                (kill, why, held_ns)
            };
            if why == KillNow::Beside { self.kill_beside_at.store(now.max(1), Ordering::Relaxed); }
            let posted = self.sksm_context_kill(kill.ctx.scheduler_va(), kill.cookie);
            if let Some(dev) = self.dev() {
                let failed = if kill.failed { ", its compute failed" } else { "" };
                let beside = if why == KillNow::Beside { "; beside their compute" } else { "" };
                let taken = if posted { "" } else { "; firmware did not take it" };
                dev_warn!(dev,
                    "ContextKill of a closed context (cookie {:#x}{}) published after {} ms held while other contexts' work ran{}{}\n",
                    kill.cookie, failed, held_ns / 1_000_000, beside, taken,
                );
            }
        }
    }

    pub(crate) fn reclaim_quarantined_sksm(&self) {
        self.post_held_kills();
        let cur_rgen = self.reset_generation();
        let stopped = self.stopped();
        if !self.is_healthy() && !self.stopped() { return; }
        if !stopped && self.is_classic_recovering() { return; }
        reclaim_ready(
            &self.quarantined_sksm_comp,
            |g| {
                g.can_reclaim(cur_rgen, stopped, |c| self.was_cookie_killed(c))
                    && !self.channel_ack_pending(&[g.qid], false)
            },
            |g| {
                self.sksm_quarantine_waiting.left(g.held_until_stop);
                crate::queue::SksmComputeGraph::leave_quarantine(g, self, stopped)
            },
        );
        reclaim_ready(
            &self.quarantined_sksm_render,
            |g| {
                g.can_reclaim(cur_rgen, stopped, |c| self.was_cookie_killed(c))
                    && !self.channel_ack_pending(&g.qids(), false)
            },
            |g| {
                self.sksm_quarantine_waiting.left(g.held_until_stop);
                crate::queue::SksmRenderGraph::leave_quarantine(g, self, stopped)
            },
        );
    }

    pub(crate) fn checkout_sksm_render_slot(
        &self,
    ) -> Result<(u32, Option<KBox<crate::queue::SksmRenderGraph>>)> {
        let mut pool = self.sksm_render_graphs.lock();
        let warm = pool.graphs.ready() as u32;
        let pooled = pool.graphs.occupied() as u32;
        let id = render_checkout_slot(pool.in_use, warm, pooled).ok_or(ENOSPC)?;
        pool.in_use |= 1u32 << id;
        Ok((id, pool.graphs.take(id as usize)))
    }

    pub(crate) fn note_sksm_queue(&self, open: bool) {
        if open {
            self.sksm_queues.fetch_add(1, Ordering::Relaxed);
        } else { self.sksm_queues.fetch_sub(1, Ordering::Relaxed); }
    }

    pub(crate) fn render_sibling_owners(&self) -> &Mutex<KVec<crate::queue::SiblingOwner>> {
        &self.render_sibling_owners
    }

    pub(crate) fn g17p_comp_pool_owners(&self) -> &Mutex<KVec<crate::queue::SiblingOwner>> {
        &self.g17p_comp_pool_owners
    }

    pub(crate) fn is_g17p(&self) -> bool {
        !self.spec.is_classic() && !self.spec.is_m5_family()
    }

    pub(crate) fn render_pair_demand(&self, siblings: usize) -> usize {
        let quarantined = self.quarantined_sksm_render.lock().iter()
            .filter(|g| g.is_some()).count();
        self.sksm_queues.load(Ordering::Relaxed) as usize + siblings + quarantined
    }

    pub(crate) fn alloc_target_va(&self, bytes: u64, align: u64) -> Result<u64> {
        self.sksm_target_arena.lock().alloc(bytes, align)
    }

    pub(crate) fn free_target_va(&self, gva: u64) { self.sksm_target_arena.lock().free(gva); }

    pub(crate) fn alloc_pool_va(&self, bytes: u64) -> Result<u64> {
        self.m5_pool_arena.lock().alloc(bytes, PAGE_SIZE as u64)
    }

    pub(crate) fn free_pool_va(&self, gva: u64) { self.m5_pool_arena.lock().free(gva); }

    pub(crate) fn alloc_render_pool_va(&self, bytes: u64, align: u64) -> Result<u64> {
        self.sksm_render_pool_arena.lock().alloc(bytes, align)
    }

    pub(crate) fn free_render_pool_va(&self, gva: u64) {
        self.sksm_render_pool_arena.lock().free(gva);
    }

    pub(crate) fn alloc_g17p_pool_va(&self, bytes: u64) -> Result<Option<u64>> {
        if let Some(va) = self.m5_pool_arena.lock().try_alloc(bytes, PAGE_SIZE as u64)? {
            return Ok(Some(va));
        }
        self.sksm_render_pool_arena.lock().try_alloc(bytes, PAGE_SIZE as u64)
    }

    pub(crate) fn free_g17p_pool_va(&self, gva: u64) {
        let mut first = self.m5_pool_arena.lock();
        if first.contains(gva) {
            first.free(gva);
        } else {
            drop(first);
            self.sksm_render_pool_arena.lock().free(gva);
        }
        self.request_event_pass();
    }

    pub(crate) fn target_arena_bytes(&self) -> u64 { self.sksm_target_arena.lock().bytes() }

    pub(crate) fn target_arena_free(&self) -> u64 { self.sksm_target_arena.lock().largest_free() }

    pub(crate) fn return_sksm_render_graph(
        &self, slot_id: u32, g: Option<KBox<crate::queue::SksmRenderGraph>>,
    ) {
        let id = slot_id as usize;
        if id < SKSM_RENDER_GRAPH_SLOTS {
            let dirty = g.as_ref().is_some_and(|graph| graph.scrub_pending());
            let mut pool = self.sksm_render_graphs.lock();
            if let Some(graph) = g {
                graph.ctx.note_retained();
                pool.graphs.put(id, graph, Instant::now());
            }
            pool.in_use &= !(1u32 << id);
            drop(pool);
            if dirty { self.arm_sksm_scrub(); }
        }
    }

    pub(crate) fn arm_sksm_idle_shrink(&self, delay: Delta) {
        let ms = delay.as_millis_ceil().clamp(1, i64::from(u32::MAX)) as u32;
        shim::delayed_work_arm(self.sksm_shrink_work(), ms);
    }

    pub(crate) fn release_killed_sched_page(&self, qid: u32) {
        self.killed_sched_pages.lock().release(qid);
        loop {
            let page = self.killed_sched_pages.lock().take_released();
            if page.is_none() { break; }
            drop(page);
        }
    }

    pub(crate) fn park_killed_sched_page(&self, qids: u128, page: FwObj) {
        self.killed_sched_pages.lock().park(qids, page);
    }

    pub(crate) fn is_killed_sched_page(&self, va: u64) -> bool {
        self.killed_sched_pages.lock().holds_va(va)
    }

    fn channel_ack_work(&self) -> *mut shim::DelayedWorkCtx {
        load_ptr::<shim::DelayedWorkCtx>(&self.channel_ack_work)
    }

    fn sksm_shrink_work(&self) -> *mut shim::DelayedWorkCtx {
        load_ptr::<shim::DelayedWorkCtx>(&self.sksm_shrink_work)
    }

    fn sksm_scrub_work(&self) -> *mut shim::DelayedWorkCtx {
        load_ptr::<shim::DelayedWorkCtx>(&self.sksm_scrub_work)
    }

    fn arm_sksm_scrub(&self) { shim::delayed_work_arm(self.sksm_scrub_work(), 0); }

    fn run_sksm_scrub(&self) {
        let mut tried = 0u64;
        loop {
            if self.shutdown_done.load(Ordering::Acquire) || !self.is_healthy() { return; }
            let Some(_gate) = self.try_enter_kick_gate() else { return; };
            let begun = self.sksm_comp_graphs.lock().begin_scrub(tried);
            if let Some((i, job)) = begun {
                tried |= 1u64 << i;
                let ok = job.run().is_ok();
                self.sksm_comp_graphs.lock().finish_scrub(i, job.gen(), ok);
                continue;
            }
            let Some((id, mut g)) = self.take_render_scrub((tried >> 32) as u32) else { return; };
            tried |= 1u64 << (32 + id);
            g.scrub_given_back();
            self.return_sksm_render_graph(id, Some(g));
        }
    }

    fn take_render_scrub(&self, skip: u32) -> Option<(u32, KBox<crate::queue::SksmRenderGraph>)> {
        let mut pool = self.sksm_render_graphs.lock();
        let pick = pool.graphs.scrub_pending() as u32 & !pool.in_use & !skip;
        if pick == 0 { return None; }
        let id = pick.trailing_zeros();
        let g = pool.graphs.take(id as usize)?;
        pool.in_use |= 1u32 << id;
        Some((id, g))
    }

    fn run_sksm_idle_shrink(&self) {
        let mut next = loop {
            if self.shutdown_done.load(Ordering::Acquire) || !self.is_healthy() { return; }
            let Some(_gate) = self.try_enter_kick_gate() else { return; };
            let mut pool = self.sksm_comp_graphs.lock();
            let held = self.sksm_comp_qids_held();
            match pool.shrink_step(Instant::now(), held) {
                ShrinkStep::Shrunk(_) => {}
                ShrinkStep::Wait(w) => break w,
            }
        };
        loop {
            if self.shutdown_done.load(Ordering::Acquire) || !self.is_healthy() { return; }
            let Some(_gate) = self.try_enter_kick_gate() else { return; };
            let mut pool = self.sksm_render_graphs.lock();
            let held = u64::from(pool.in_use);
            match pool.graphs.shrink_step(Instant::now(), held) {
                ShrinkStep::Shrunk(_) => {}
                ShrinkStep::Wait(w) => {
                    if let Some(w) = w { next = Some(next.map_or(w, |n| n.min(w))); }
                    break;
                }
            }
        }
        if !self.spec.is_classic() && !self.spec.is_m5_family()
            && !self.shutdown_done.load(Ordering::Acquire) && self.is_healthy() {
            let Some(_gate) = self.try_enter_kick_gate() else { return; };
            if let Some(w) = crate::queue::vacate_idle_open_g17p_compute_pools(self, None, true).1 {
                next = Some(next.map_or(w, |n| n.min(w)));
            }
        }
        if let Some(delay) = next { self.arm_sksm_idle_shrink(delay); }
    }

    pub(crate) fn quarantine_sksm_render_graph(
        &self, slot_id: u32, g: KBox<crate::queue::SksmRenderGraph>,
    ) {
        g.ctx.poison();
        let mut q = self.quarantined_sksm_render.lock();
        match q.get_mut(slot_id as usize) {
            Some(slot @ None) => {
                self.sksm_quarantine_waiting.entered(g.held_until_stop);
                *slot = Some(g);
            }
            _ => {
                drop(q);
                pr_warn!(
                    "drm_aurora: render slot {} already quarantined, leaking graph\n", slot_id
                );
                let _ = KBox::into_raw(g);
            }
        }
    }

    pub(crate) fn quarantine_sksm_comp_graph(&self, g: KBox<crate::queue::SksmComputeGraph>) {
        g.ctx.poison();
        let idx = g.qid.wrapping_sub(32) as usize;
        let mut q = self.quarantined_sksm_comp.lock();
        match q.get_mut(idx) {
            Some(slot @ None) => {
                self.sksm_quarantine_waiting.entered(g.held_until_stop);
                *slot = Some(g);
            }
            _ => {
                drop(q);
                pr_warn!("drm_aurora: compute qid {} already quarantined, leaking graph\n", g.qid);
                let _ = KBox::into_raw(g);
            }
        }
    }

    fn classic_qstate_state(qs_cpu: *mut u8, stamp_cpu: *mut u8, last_target: u32) -> (bool, bool) {
        // SAFETY: `qs_cpu` covers 0x60 B of DMA memory; `stamp_cpu` (if non-null) covers 64 B.
        unsafe {
            shim::flush_inval_range(qs_cpu, 0x60);
            let dn = u32::from_le(core::ptr::read_volatile(qs_cpu.cast::<u32>()));
            let rd = u32::from_le(core::ptr::read_volatile(qs_cpu.add(0x30).cast::<u32>()));
            let wr = u32::from_le(core::ptr::read_volatile(qs_cpu.add(0x40).cast::<u32>()));
            let stamp_ok = if last_target == 0 || stamp_cpu.is_null() {
                true
            } else {
                shim::flush_inval_range(stamp_cpu, 64);
                let cur = u32::from_le(core::ptr::read_volatile(stamp_cpu.cast::<u32>()));
                cur.wrapping_sub(last_target) < 0x8000_0000
            };
            (dn == wr && rd == wr, stamp_ok)
        }
    }

    pub(crate) fn classic_qstate_idle(
        &self, qs_cpu: *mut u8, stamp_cpu: *mut u8, last_target: u32,
    ) -> bool {
        if !self.spec.is_classic() || qs_cpu.is_null() || self.stopped() { return true; }
        if self.is_classic_recovering() { return false; }
        let (ring_done, stamp_done) = Self::classic_qstate_state(qs_cpu, stamp_cpu, last_target);
        ring_done && stamp_done
    }

    fn classic_quarantine_idle(
        &self, queues: &[(*mut u8, *mut u8)], last_target: u32, last_rgen: u64,
    ) -> bool {
        if self.stopped() { return true; }
        if self.is_classic_recovering() { return false; }
        let cur_rgen = self.reset_generation();
        queues.iter().all(|&(qs, stamp)| {
            let (ring_done, stamp_done) = Self::classic_qstate_state(qs, stamp, last_target);
            classic_pipe_reclaimable(ring_done, stamp_done, last_rgen, cur_rgen)
        })
    }

    pub(crate) fn quarantine_classic_comp_pipe(
        &self, pipe: KBox<ClassicCompPipe>, vm: Arc<crate::vm::Vm>, claim: Option<QuotaClaim>,
    ) {
        let mut q = self.quarantined_classic_comp.lock();
        match q.get_mut(pipe.qid as usize) {
            Some(slot @ None) => {
                self.classic_quarantine_waiting.entered(false);
                *slot = Some(ClassicCompQuarantine {
                    pipe, vm, _claim: claim,
                });
                drop(q);
                self.sweep_quarantine_soon();
            }
            _ => {
                drop(q);
                pr_warn!(
                    "drm_aurora: classic compute pipe {} already quarantined, leaking it\n",
                    pipe.qid
                );
                core::mem::forget(claim);
                let _ = KBox::into_raw(pipe);
                let _ = Arc::into_raw(vm);
            }
        }
    }

    pub(crate) fn quarantine_classic_render_pipe(
        &self, pipe: KBox<ClassicRenderPipe>, vm: Arc<crate::vm::Vm>, claim: QuotaClaim,
    ) {
        let mut q = self.quarantined_classic_render.lock();
        match q.get_mut(pipe.pair_id as usize) {
            Some(slot @ None) => {
                self.classic_quarantine_waiting.entered(false);
                *slot = Some(ClassicRenderQuarantine {
                    pipe, vm,
                    _claim: Some(claim),
                });
                drop(q);
                self.sweep_quarantine_soon();
            }
            _ => {
                drop(q);
                pr_warn!(
                    "drm_aurora: classic render pair {} already quarantined, leaking it\n",
                    pipe.pair_id
                );
                core::mem::forget(claim);
                let _ = KBox::into_raw(pipe);
                let _ = Arc::into_raw(vm);
            }
        }
    }

    pub(crate) fn reclaim_quarantined_classic(&self) {
        reclaim_ready(
            &self.quarantined_classic_comp,
            |e| {
                // SAFETY: offsets lie within `fw_scratch` (`CL_PIPE_SCRATCH_BYTES` = 0x5000).
                let qs = unsafe {
                    [(
                        e.pipe.fw_scratch.cpu.add(CL_QSTATE_OFF),
                        e.pipe.fw_scratch.cpu.add(CL_USER_STAMP_OFF),
                    )]
                };
                self.classic_quarantine_idle(&qs, e.pipe.last_target, e.pipe.last_rgen)
            },
            |e| {
                self.classic_quarantine_waiting.left(false);
                let ClassicCompQuarantine { pipe, vm, .. } = e;
                let qid = pipe.qid;
                self.finish_slot(pipe.event_id);
                self.return_classic_comp_pipe(pipe);
                self.free_qid(qid);
                drop(vm);
            },
        );
        reclaim_ready(
            &self.quarantined_classic_render,
            |e| {
                // SAFETY: offsets lie within `rgraph` (`CL_R_GRAPH_BYTES` = 0x9000).
                let qs = unsafe {
                    [
                        ( e.pipe.rgraph.cpu.add(CL_R_TA_QSTATE_OFF),
                        e.pipe.rgraph.cpu.add(CL_R_TA_USER_STAMP_OFF), ), (
                        e.pipe.rgraph.cpu.add(CL_R_FS_QSTATE_OFF),
                        e.pipe.rgraph.cpu.add(CL_R_FS_USER_STAMP_OFF), ),
                    ]
                };
                self.classic_quarantine_idle(&qs, e.pipe.last_target, e.pipe.last_rgen)
            },
            |e| {
                self.classic_quarantine_waiting.left(false);
                let ClassicRenderQuarantine { pipe, vm, .. } = e;
                self.finish_slot(pipe.fs_event_id);
                vm.release_quarantined_classic_render(pipe.pair_id);
                self.return_classic_render_pipe(pipe);
                drop(vm);
            },
        );
    }

    #[inline]
    pub(crate) fn sync_and_tlbi_fw(&self) { self.uat.sync_and_mirror(); }

    pub(crate) fn unmap_lower_range(&self, va: u64, size: u64) {
        if va != 0 && size != 0 { self.uat.unmap_lower_fw_range(va, size); }
    }

    pub(crate) fn unmap_lower_ranges(&self, ranges: &[(u64, u64)]) {
        if !ranges.is_empty() { self.uat.unmap_lower_fw_ranges(ranges); }
    }

    pub(crate) fn map_fw_pages(&self, pages: &[u64], gpu_accessible: bool) -> Result<u64> {
        let pte = if gpu_accessible { PTE_GPU_FW_SHARED_RW } else { PTE_FW_SHARED_RW };
        self.pool.map_pages(pages, pte)
    }

    pub(crate) fn unmap_fw_pages(&self, gpu_va: u64, size: usize) {
        if gpu_va != 0 && size != 0 {
            self.uat.unmap_kernel_fw_range(gpu_va.wrapping_sub(self.spec.ttb1_base), size as u64);
            self.uat.sync_and_mirror();
        }
    }

    #[inline]
    pub(crate) fn classic_sched_ctx_va(&self) -> u64 {
        self.classic_sched_ctx_va.load(Ordering::Acquire)
    }

    #[inline]
    fn classic_activity_va(&self, off: u64) -> u64 {
        let base = self.priv_gpu_va.load(Ordering::Acquire);
        if base != 0 { base + off } else { 0 }
    }

    #[inline]
    pub(crate) fn classic_ta_activity_va(&self) -> u64 { self.classic_activity_va(0x2c004) }

    #[inline]
    pub(crate) fn classic_fs_activity_va(&self) -> u64 { self.classic_activity_va(0x2d008) }

    #[inline]
    pub(crate) fn classic_compute_activity_va(&self) -> u64 { self.classic_activity_va(0x2f000) }

    pub(crate) fn alloc_qid(&self) -> Result<u32> {
        let is_classic = self.spec.is_classic();
        if is_classic { self.reclaim_quarantined_classic(); }
        let floor: u32 = if is_classic { 0 } else { SKSM_COMP_QID_BASE };
        let limit: u32 = if is_classic {
            CLASSIC_COMP_MAX_PIPES as u32
        } else { SKSM_COMP_QID_BASE + SKSM_COMP_GRAPH_SLOTS as u32 };
        let mut waited = 0u32;
        loop {
            let avoid = if is_classic {
                0
            } else {
                avoid_mask(self.killed_sched_pages.lock().killed_mask(), self.spec.is_m5_family())
            };
            {
                let mut g = self.qids.lock();
                if let Some(q) = pick_qid(&g.bitmap, floor..limit, avoid) {
                    g.bitmap[(q / 64) as usize] |= 1u64 << (q % 64);
                    return Ok(q);
                }
            }
            if !is_classic || waited >= 250 || !self.is_healthy() { return Err(ENOSPC); }
            waited += 1;
            fsleep(Delta::from_millis(2));
        }
    }

    pub(crate) fn alloc_render_qid_pair(&self) -> Result<(u32, u32)> {
        let avoid = avoid_mask(
            self.killed_sched_pages.lock().killed_mask(), self.spec.is_m5_family(),
        );
        let mut g = self.qids.lock();
        let free = |g: &QidPool, ta: u32, fs: u32| {
            let mask = (1u64 << (ta % 64)) | (1u64 << (fs % 64));
            g.bitmap[(ta / 64) as usize] & mask == 0
        };
        let pairs = || (0..SKSM_RENDER_GRAPH_SLOTS as u32).map(sksm_render_pair_qids);
        let pick = pairs().find(|&(ta, fs)| free(&g, ta, fs) && avoid & (1u128 << fs) == 0)
            .or_else(|| pairs().find(|&(ta, fs)| free(&g, ta, fs)));
        let (ta, fs) = pick.ok_or(ENOSPC)?;
        g.bitmap[(ta / 64) as usize] |= (1u64 << (ta % 64)) | (1u64 << (fs % 64));
        Ok((ta, fs))
    }

    #[inline]
    pub(crate) fn qid_last_ts(&self, qid: u32) -> u64 {
        if qid < MAX_QIDS { self.qid_ts[qid as usize].load(Ordering::Acquire) } else { 0 }
    }

    #[inline]
    pub(crate) fn qid_next_ts(&self, qid: u32) -> (u64, u64) {
        if qid < MAX_QIDS {
            let prev = self.qid_ts[qid as usize].fetch_add(1, Ordering::AcqRel);
            (prev, prev + 1)
        } else { (0, 1) }
    }

    pub(crate) fn free_qid(&self, qid: u32) {
        if qid < MAX_QIDS {
            let mut g = self.qids.lock();
            g.bitmap[(qid / 64) as usize] &= !(1u64 << (qid % 64));
        }
    }

    pub(crate) fn register_slot(
        &self, ev: u32, slot: Arc<StampSlot>, user_stamp_cpu: usize, asid: u32, aux_qid: u32,
        watch: Option<ProgressWatch>,
    ) {
        if ev < MAX_QIDS && user_stamp_cpu != 0 {
            let tiling_seen = watch.as_ref().filter(|w| w.tiling_stamp_cpu != 0)
                // SAFETY: a watched tiling stamp cell lives as long as the registration.
                .map_or(0, |w| unsafe { Self::read_stamp_word(w.tiling_stamp_cpu as *mut u8) });
            let mut slots = self.slots.lock();
            let active = slot.in_flight() > 0;
            let reg_gen = self.slot_reg_gen.fetch_add(1, Ordering::Relaxed);
            slots[ev as usize] = Some(SlotEntry {
                slot, m5_compute: self.spec.is_m5_family() && aux_qid == u32::MAX, user_stamp_cpu,
                asid, aux_qid, reg_gen, watch, tiling_seen, head: HeadWatch::default(),
            });
            if active {
                self.active_slots.set(ev);
            } else {
                self.active_slots.clear(ev);
            }
        }
    }

    /// # Safety
    ///
    /// `p` is a live stamp cell.
    unsafe fn read_stamp_word(p: *mut u8) -> u32 {
        shim::flush_inval_range(p, 64);
        // SAFETY: as the caller guarantees.
        u32::from_le(unsafe { core::ptr::read_volatile(p.cast::<u32>()) })
    }

    /// Arm the hang-detection watchdog. Strictly detects stalled/hung commands
    /// (never retires fences or polls completion; completion is IRQ-only).
    pub(crate) fn arm_progress_watchdog(&self) {
        let w = load_ptr::<shim::DelayedWorkCtx>(&self.progress_watchdog);
        if !w.is_null() && self.is_healthy() {
            let ms = if self.spec.is_classic() {
                crate::module_parameters::hang_timeout_ms.value().max(1)
            } else { SKSM_POLL_MS };
            shim::delayed_work_arm(w, ms);
        }
    }

    fn check_progress(&self) {
        if !self.is_healthy() { return; }
        let now = crate::fence::now_ns();
        let recovering = self.is_classic_recovering();
        let mut stalled = None;
        let mut timed_out = None;
        let mut next: Option<u64> = None;
        {
            let mut slots = self.slots.lock();
            let mut facts = RetireFacts::default();
            for e in slots.iter().flatten() {
                let (newest, at) = e.slot.newest_retired();
                if newest > facts.newest {
                    facts.newest = newest;
                    facts.newest_at = at;
                }
                facts.retired_at = facts.retired_at.max(at);
            }
            for i in 0..slots.len() {
                let is_sksm = match slots[i].as_ref().and_then(|e| e.watch.as_ref()) {
                    Some(w) => w.sksm.is_some(),
                    None => continue,
                };
                if is_sksm {
                    if recovering {
                        let t = now.saturating_add(u64::from(SKSM_POLL_MS) * 1_000_000);
                        next = Some(next.map_or(t, |n| n.min(t)));
                        continue;
                    }
                    match self.check_sksm_head(&mut slots, i, now, facts) {
                        SksmHead::Idle => {}
                        SksmHead::Next(t) => next = Some(next.map_or(t, |n| n.min(t))),
                        SksmHead::TimedOut(t) => {
                            timed_out = Some(t);
                            break;
                        }
                    }
                    continue;
                }
                let Some(e) = slots[i].as_mut() else { continue; };
                let Some(mut w) = e.watch.clone() else { continue; };
                if w.tiling_stamp_cpu != 0 {
                    // SAFETY: a watched tiling stamp cell lives as long as the registration.
                    let t = unsafe { Self::read_stamp_word(w.tiling_stamp_cpu as *mut u8) };
                    if t != e.tiling_seen {
                        e.tiling_seen = t;
                        e.slot.note_progress(now);
                    }
                }
                let Some(since) = e.slot.progress_since() else { continue; };
                if e.slot.head_long() { w.timeout_ms = classic_long_deadline_ms(w.timeout_ms); }
                let deadline = since.saturating_add(u64::from(w.timeout_ms) * 1_000_000);
                if now > deadline {
                    stalled = Some((w, e.asid, e.slot.in_flight()));
                    break;
                }
                next = Some(next.map_or(deadline, |n| n.min(deadline)));
            }
            if let Some(t) = timed_out.as_mut() { Self::fail_sksm_vm(&slots, t); }
        }
        self.post_held_kills();
        let w = load_ptr::<shim::DelayedWorkCtx>(&self.progress_watchdog);
        if let Some(t) = timed_out {
            self.report_sksm_timeout(&t);
            shim::delayed_work_arm(w, 1);
            return;
        }
        if let Some((watch, asid, in_flight)) = stalled {
            if self.is_classic_recovering() {
                shim::delayed_work_arm(w, watch.timeout_ms.max(1));
                return;
            }
            if self.classic_recovery_phase() != 0 {
                queue_work(&self.classic_recovery_work);
                shim::delayed_work_arm(w, watch.timeout_ms.max(1));
                return;
            }
            if let Some(dev) = self.dev() {
                let what = if watch.tiling_stamp_cpu != 0 { "render pair" } else { "compute pipe" };
                dev_warn!(dev,
                    "{} GPU {} {} command has no completion-stamp progress for {} ms (asid {}, {} in flight); execution may still be active\n",
                    self.spec.name, what, watch.unit, watch.timeout_ms, asid, in_flight,
                );
            }
            self.fail_stop_with(
                ETIMEDOUT,
                "administrative command deadline exceeded without firmware recovery; retaining owners and fail-stop (not proof of quiescence)",
            );
            return;
        }
        if self.spec.is_classic() {
            self.classic_wake_next_waiter();
        }
        if let Some(deadline) = next {
            let ms = deadline.saturating_sub(now).div_ceil(1_000_000).max(1);
            shim::delayed_work_arm(w, u32::try_from(ms).unwrap_or(u32::MAX));
        }
    }

    fn check_sksm_head(
        &self,
        slots: &mut [Option<SlotEntry>; MAX_QIDS as usize],
        i: usize, now: u64,
        facts: RetireFacts,
    ) -> SksmHead {
        const NS_PER_MS: u64 = 1_000_000;
        let poll_ns = u64::from(SKSM_POLL_MS) * NS_PER_MS;
        let live = |at: u64| at != 0 && now.saturating_sub(at) < SKSM_LIVENESS_NS;
        let Some(e) = slots[i].as_ref() else { return SksmHead::Idle; };
        let Some(since) = e.slot.progress_since() else {
            if let Some(e) = slots[i].as_mut() { e.head = HeadWatch::default(); }
            return SksmHead::Idle;
        };
        let mut head = if e.head.since == since {
            e.head
        } else { sksm_head_watch(since, e.slot.take_head_carry(), poll_ns) };
        let decided = if now < head.next_expiry {
            None
        } else {
            let own = e.slot.head_published().unwrap_or(0);
            let asid = e.asid;
            let allowance = sksm_allowance_ms(e.slot.allowance_ms());
            let at_head = now.saturating_sub(head.origin);
            let long = e.slot.head_long();
            let shared = if self.spec.is_m5_family() {
                own != 0 && facts.newest > own && live(facts.newest_at)
            } else {
                live(facts.retired_at) || (long && slots.iter().enumerate().any(|(j, o)| {
                            j != i && o.as_ref().is_some_and(|o| {
                                    o.watch.as_ref()
                                        .is_some_and(|w| w.sksm.as_ref().is_some_and(|w| !w.render))
                                        && o.slot.head_long()
                                })
                        }))
            };
            let blocker = slots.iter().enumerate().filter(|&(j, _)| j != i)
                .filter_map(|(_, o)| o.as_ref())
                .filter(|o| o.asid != asid && o.watch.as_ref().is_some_and(|w| w.sksm.is_some()))
                .filter_map(|o| Some((o.slot.head_published()?, o)))
                .filter(|&(published, _)| published < own).min_by_key(|&(published, _)| published)
                .map(|(_, o)| {
                    let a = sksm_allowance_ms(o.slot.allowance_ms());
                    let inside = a > SKSM_DEFAULT_ALLOWANCE_MS && o.slot.progress_since()
                            .is_some_and(|s| now.saturating_sub(s) < u64::from(a) * NS_PER_MS);
                    (o.asid, inside)
                });
            let at_head_ms = at_head / NS_PER_MS;
            let renewal = sksm_renewal(
                &mut head, at_head_ms, allowance, long, shared, blocker.map(|(_, inside)| inside),
            );
            if let Some(why) = renewal {
                head.next_expiry = now.saturating_add(poll_ns);
                e.slot.set_head_watch(head.account());
                if why != Renewal::Allowance {
                    let render = e.watch.as_ref().and_then(|w| w.sksm.as_ref())
                        .is_some_and(|w| w.render);
                    self.log_sksm_renewal(
                        why, render, asid, i, at_head_ms, allowance, &head, blocker.map(|(b, _)| b),
                    );
                }
                None
            } else {
                let w = e.watch.as_ref().and_then(|w| w.sksm.as_ref());
                Some(SksmTimeout {
                    asid, ev: i as u32, render: w.is_some_and(|w| w.render),
                    kill_ctx: w.and_then(|w| w.kill_ctx.clone()), at_head_ms,
                    allowance_ms: allowance, shared: head.shared, deferrals: head.deferrals,
                    excused: head.excused, failed_commands: 0,
                })
            }
        };
        if let Some(e) = slots[i].as_mut() { e.head = head; }
        match decided {
            Some(t) => SksmHead::TimedOut(t),
            None => SksmHead::Next(head.next_expiry),
        }
    }

    fn fail_sksm_vm(slots: &[Option<SlotEntry>; MAX_QIDS as usize], t: &mut SksmTimeout) {
        let mut marked = false;
        for o in slots.iter().flatten() {
            if o.asid != t.asid || !o.watch.as_ref().is_some_and(|w| w.sksm.is_some()) { continue; }
            if !marked {
                o.slot.note_fault_errno_hardirq(
                    kernel::uapi::drm_aurora_vm_status_code_DRM_AURORA_VM_STATUS_FAULT,
                    ETIMEDOUT.to_errno(),
                );
                marked = true;
            }
            t.failed_commands += o.slot.in_flight();
            o.slot.time_out_all(ETIMEDOUT);
            o.slot.kick_worker();
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn log_sksm_renewal(
        &self, why: Renewal, render: bool, asid: u32, qid: usize, at_head_ms: u64,
        allowance_ms: u32, head: &HeadWatch, blocker: Option<u32>,
    ) {
        let Some(dev) = self.dev() else { return };
        let reason = match why {
            Renewal::Allowance => "inside its allowance",
            Renewal::Execution => "it traces rays or builds acceleration structures",
            Renewal::Replayed => "a restart published it again; its renewals are kept",
            Renewal::Shared => "the GPU is shared",
            Renewal::Excused => "behind another VM's older command inside that one's allowance",
            Renewal::Deferred => "behind another VM's older command",
            Renewal::Waiting => {
                "behind another VM's older command, past its deferrals; that one's watchdog settles it"
            }
        };
        dev_info!(dev,
            "watchdog renewed a {} command of asid {} (QID {}): {} (blocker asid {}); at the head {} ms, allowance {} ms, sharing renewals {}/{}, deferrals {}/{}, excused {}/{}\n",
            if render { "render" } else { "compute" }, asid, qid, reason,
            blocker.map_or(-1, i64::from), at_head_ms, allowance_ms,
            head.shared, SKSM_SHARED_RENEWALS, head.deferrals, SKSM_MAX_RENEWALS,
            head.excused, SKSM_EXCUSE_LIMIT,
        );
    }

    fn report_sksm_timeout(&self, t: &SksmTimeout) {
        let dev = self.dev();
        if let Some(dev) = dev {
            dev_warn!(dev,
                "watchdog gave up on a {} command of asid {} (QID {}): at the head {} ms, allowance {} ms, sharing renewals {}/{}, deferrals {}/{}, excused {}/{}\n",
                if t.render { "render" } else { "compute" }, t.asid, t.ev, t.at_head_ms,
                t.allowance_ms, t.shared, SKSM_SHARED_RENEWALS, t.deferrals, SKSM_MAX_RENEWALS,
                t.excused, SKSM_EXCUSE_LIMIT,
            );
            dev_warn!(dev,
                "GPU work of a client failed (ETIMEDOUT, asid {}, {} commands in flight); the client sees a lost device\n",
                t.asid, t.failed_commands,
            );
        }
        let Some(ref ctx) = t.kill_ctx else { return };
        let cookie = SKSM_WATCHDOG_KILL | (u64::from(t.ev) + 1) | (t.at_head_ms << 8);
        let Some(killed) = ctx.watchdog_kill(cookie) else { return };
        if let Some(dev) = dev {
            let st = if killed { "posted" } else { "not consumed, left to the queue's teardown" };
            dev_warn!(
                dev, "ContextKill of the timed-out compute context of QID {} (cookie {:#x}): {}\n",
                t.ev, cookie, st,
            );
        }
    }

    pub(crate) fn stopped_error(&self) -> Error {
        if self.shutdown_done.load(Ordering::Acquire) { ENODEV } else { EIO }
    }

    #[inline]
    pub(crate) fn spec(&self) -> &'static ChipSpec { self.spec }
    pub(crate) fn is_healthy(&self) -> bool {
        self.healthy.load(Ordering::Acquire) && self.crashed.load(Ordering::Acquire) == 0
    }

    #[inline]
    pub(crate) fn stopped(&self) -> bool {
        self.crashed.load(Ordering::Acquire) != 0 || self.halted.load(Ordering::Acquire)
    }

    #[inline]
    pub(crate) fn compute_ti_spill_launch(&self) -> bool { self.profile.compute_ti_spill_launch }

    pub(crate) fn fw_version(&self) -> (u32, u32, u32) {
        (self.profile.major, self.profile.minor, self.profile.patch)
    }

    #[inline]
    pub(crate) fn reset_generation(&self) -> u64 { self.reset_gen.load(Ordering::Acquire) }

    pub(crate) fn sleep_epoch(&self) -> u64 { self.sleep_epoch.load(Ordering::Acquire) }

    pub(crate) fn fail_stop(&self, why: &str) { self.fail_stop_with(EIO, why); }

    pub(crate) fn fail_stop_with(&self, err: Error, why: &str) {
        if !self.healthy.swap(false, Ordering::AcqRel) { return; }
        self.unpause_sleep();
        let dev = self.dev();
        if let Some(dev) = dev {
            dev_err!(dev, "{}\n", why);
        }
        if self.spec.is_classic() {
            self.floor_classic_power(err);
        } else if self.spec.is_m5_family() { shim::delayed_work_mod(self.m5_thermal_work(), 0); }
        self.fail_all_slots(err, true);
        if let Some(dev) = dev {
            dev_err!(dev, "fail-stop ({:?}); GPU unusable until reboot\n", err);
        }
        queue_work(&self.wedged_work);
    }

    fn floor_classic_power(&self, err: Error) {
        let globals: *mut u8 = load_ptr(&self.classic_globals_cpu);
        let before = {
            let mut p = self.classic_power.lock();
            p.ready = false;
            p.clpc_busy.clear_active();
            p.effective
        };
        self.classic_power_steady.store(0, Ordering::Release);
        self.apply_classic_clpc_busy(Some(power::ClpcBusyAction::Clear));
        let mut written = 0usize;
        if !globals.is_null() {
            // SAFETY: Globals live until `Firmware` drops; selectors sit in first 0x100 B.
            unsafe {
                for off in CLASSIC_PSTATE_SELECTORS {
                    wr_u32(globals.add(off), CLASSIC_FLOOR_SELECTOR);
                    written += 1;
                }
                shim::clean_range(globals.add(0x80), 64);
            }
        }
        if let Some(dev) = self.dev() {
            let outcome = if written == CLASSIC_PSTATE_SELECTORS.len() {
                "S1"
            } else { "unchanged (Globals unwritable)" };
            dev_err!(
                dev, "fail-stop ({:?}): host p-state S{} -> {} ({}/{} selectors written)\n",
                err, before, outcome, written, CLASSIC_PSTATE_SELECTORS.len(),
            );
        }
    }

    fn report_wedged(&self) {
        let Some(ddev) = self.wedge_target.lock().clone() else { return };
        if let Err(e) = ddev.report_wedged() {
            if let Some(dev) = self.dev() {
                dev_warn!(dev, "could not deliver the wedged uevent ({:?})\n", e);
            }
        }
    }

    pub(crate) fn set_wedge_target(&self, ddev: ARef<crate::driver::AuroraDrmDevice>) {
        *self.wedge_target.lock() = Some(ddev);
    }

    pub(crate) fn abort_all_slots(&self, err: Error) { self.fail_all_slots(err, err == EIO); }

    fn fail_all_slots(&self, err: Error, lost: bool) {
        let mut told = 0u64;
        for i in 0..(MAX_QIDS as usize) {
            let slots = self.slots.lock();
            if let Some(ent) = slots[i].as_ref() {
                let in_flight = ent.slot.in_flight();
                if lost {
                    ent.slot.note_fault_hardirq(
                        kernel::uapi::drm_aurora_vm_status_code_DRM_AURORA_VM_STATUS_LOST,
                    );
                    if in_flight != 0 && told & (1u64 << (ent.asid & 63)) == 0 {
                        told |= 1u64 << (ent.asid & 63);
                        if let Some(dev) = self.dev() {
                            dev_warn!(dev,
                                "GPU work of a client failed ({:?}, asid {}, {} commands in flight on event {}); the client sees a lost device\n",
                                err, ent.asid, in_flight, i,
                            );
                        }
                    }
                }
                ent.slot.abort_all(err);
                self.clear_slot_if_idle(i as u32, &ent.slot);
            }
        }
        self.force_clear_pmp_gpu_busy();
        self.classic_wake_all_waiters();
    }

    fn halt_asc_cpu(&self) {
        if self.asc_base.is_null() || self.asc_size < (regs::ASC_CPU_STATUS + 4) as u64 { return; }
        for _ in 0..50 {
            // SAFETY: `ASC_CPU_STATUS` is within `asc_size`.
            let st = unsafe {
                core::ptr::read_volatile(self.asc_base.add(regs::ASC_CPU_STATUS).cast::<u32>())
            };
            if (st & regs::ASC_CPU_STATUS_DOWN) != 0 { break; }
            fsleep(Delta::from_micros(100));
        }
        // SAFETY: `ASC_CPU_CONTROL` is within `asc_size`.
        unsafe {
            let p = self.asc_base.add(regs::ASC_CPU_CONTROL).cast::<u32>();
            let v1 = core::ptr::read_volatile(p);
            core::ptr::write_volatile(p, v1 & !regs::ASC_CPU_RUN);
            let v2 = core::ptr::read_volatile(p);
            core::ptr::write_volatile(p, v2 & !regs::ASC_CPU_RUN);
        }
        shim::dsb_sy();
    }

    pub(crate) fn try_open_client(self: &Arc<Self>) -> Result<ClientOpenGuard> {
        let g = self.stage_a.lock();
        if !g.allows_open() { return Err(EBUSY); }
        self.open_files.fetch_add(1, Ordering::AcqRel);
        drop(g);
        Ok(ClientOpenGuard(self.clone()))
    }

    fn stage_a_mmio_supported(&self) -> bool {
        let asc = if self.asc_base.is_null() { 0 } else { self.asc_size };
        let sgx = if self.sgx_base.is_null() { 0 } else { self.sgx_size };
        cfg!(CONFIG_APPLE_SOC_SLEEP) && crate::sleep::supported(self.spec)
            && crate::sleep::mmio_supported(self.spec, asc, sgx)
    }

    fn stage_a_supported(&self) -> bool {
        self.stage_a_mmio_supported() && shim::stage_a_supported(
            self.raw_dev, crate::sleep::policy_flags(self.spec),
            crate::sleep::STOP_ORDER.map(|role| self.sleep_peer(role)),
        )
    }

    pub(crate) fn stage_a_available(&self) -> bool {
        self.stage_a_supported() && self.stage_a.lock().can_restart(self.spec)
    }

    pub(crate) fn stage_a_quiescence(&self) -> crate::sleep::StageAQuiescence {
        fn count_some<T, const N: usize>(m: &Mutex<[Option<T>; N]>) -> u32 {
            m.lock().iter().filter(|e| e.is_some()).count() as u32
        }
        crate::sleep::StageAQuiescence {
            open_files: self.open_files.load(Ordering::Acquire), live_vms: self.uat.live_vms(),
            active_kicks: self.kick_in_flight.load(Ordering::Acquire),
            quarantined_classic_comp: count_some(&self.quarantined_classic_comp),
            quarantined_classic_render: count_some(&self.quarantined_classic_render),
            quarantined_sksm_comp: count_some(&self.quarantined_sksm_comp),
            quarantined_sksm_render: count_some(&self.quarantined_sksm_render),
            held_kills: self.held_kills.lock().len() as u32,
            address_space_leaked: self.uat.address_space_leaked(),
            recovery_active: self.is_classic_recovering(), healthy: self.is_healthy(),
            stopped: self.stopped(),
        }
    }

    pub(crate) fn stage_a_arm(&self) -> Result<u64> {
        let mut g = self.stage_a.lock();
        let q = self.stage_a_quiescence();
        let supported = self.stage_a_supported() && g.can_restart(self.spec);
        g.arm(supported, q, shim::sleep_resume_count())
    }

    pub(crate) fn stage_a_cancel(&self) -> Result { self.stage_a.lock().cancel() }

    pub(crate) fn stage_a_status(
        &self, ) -> ( &'static str, u64, u64, u64, crate::sleep::StageAQuiescence, &'static str,
    ) {
        let g = self.stage_a.lock();
        let q = self.stage_a_quiescence();
        (
            g.state_name(), g.restart_count(), g.epoch(), shim::sleep_resume_count(), q,
            g.last_outcome(),
        )
    }

    pub(crate) fn stage_a_holds_genpd_noirq(&self) -> bool {
        let via_fw = shim::pm_suspend_via_firmware();
        let prep = self.spec.sleep_stop == crate::chip::SleepStop::Prepare;
        self.stage_a.lock().holds_genpd_noirq_for(via_fw, prep)
    }

    fn sleep_peer(&self, role: crate::sleep::Asc) -> shim::SleepPeer {
        let (rtk, mbox) = match role {
            crate::sleep::Asc::Gfx => (&self.rtk_pri, self.mbox_pri),
            crate::sleep::Asc::Gfx1 => (&self.rtk_sec, self.mbox_sec),
        };
        shim::SleepPeer {
            rtk: rtk.load(Ordering::Acquire) as usize as *mut bindings::apple_rtkit, mbox,
        }
    }

    fn stage_a_register_stop(&self, allow_live: bool) -> Result<*mut c_void> {
        if !self.stage_a_mmio_supported() { return Err(ENODEV); }
        let peers = crate::sleep::STOP_ORDER.map(|role| self.sleep_peer(role));
        let null = core::ptr::null_mut();
        if self.spec.is_classic() {
            if self.any_work_in_flight() || self.kick_in_flight.load(Ordering::Acquire) != 0 {
                return Err(EBUSY);
            }
            if self.spec.sleep_stop == crate::chip::SleepStop::Prepare {
                if let Some(sram) = self.spec.sleep_sram {
                    if self.sgx_base.is_null() {
                        return Err(ENODEV);
                    }
                    let snap = crate::sleep::SramSnapshot::save(self.sgx_size, sram, |off| {
                        // SAFETY: SramSnapshot::save verified offset + save_len <= sgx_size.
                        unsafe { shim::readq(self.sgx_base.add(off)) }
                    })?;
                    *self.stage_a_sram.lock() = Some(snap);
                }
                match shim::sleep_stop_now(
                    self.raw_dev, crate::sleep::policy_flags(self.spec), peers,
                ) {
                    Ok(c) => return Ok(c),
                    Err(e) => {
                        *self.stage_a_sram.lock() = None;
                        return Err(e);
                    }
                }
            }
            return shim::sleep_commit_prepare(
                self.raw_dev, crate::sleep::policy_flags(self.spec), peers, null, null,
            );
        }
        let ack = self.channel_acks.lock();
        let pending = ack.head != ack.tail || ack.overflow.iter().any(|&v| v != 0);
        drop(ack);
        let tvb = self.sksm_tvb_queue.lock();
        let pending = pending || tvb.head != tvb.tail;
        drop(tvb);
        if pending || self.any_work_in_flight() { return Err(EBUSY); }
        let phase_off = sksm_recovery_phase_off(self.spec);
        let store = self.init_store.lock();
        let data = &store.as_ref().ok_or(ENODEV)?.data;
        if data.priv_cluster.cpu.is_null() || phase_off + 4 > data.priv_cluster.size {
            return Err(ENODEV);
        }
        // SAFETY: `phase_off + 4 <= priv_cluster.size` and both event states live for
        // the device lifetime. Neither event consumer runs while parked.
        unsafe {
            let phase = data.priv_cluster.cpu.add(phase_off).cast::<u32>();
            if core::ptr::read_volatile(phase) != 0 { return Err(EBUSY); }
            for st in [data.event_state, data.sec_event_state] {
                if st.is_null() || core::ptr::read_volatile(&raw const (*st).consumer)
                        != core::ptr::read_volatile(&raw const (*st).producer) {
                    return Err(EBUSY);
                }
            }
        }
        let primary = data.pri_ctrl_state;
        let secondary = data.sec_ctrl_state;
        drop(store);
        let tx = self.sksm_tx.lock();
        if tx.work_reserved != [0; 12] { return Err(EBUSY); }
        let work = tx.work_states.iter().copied().zip(tx.work_prod);
        let control = [(primary, tx.devctl_prod), (secondary, 1)];
        for (st, prod) in Iterator::chain(control.into_iter(), work) {
            if st.is_null() { return Err(ENODEV); }
            // SAFETY: init_store owns these WC states throughout the warm session.
            let (cons, done, published) = unsafe {
                (
                    u32::from_le(core::ptr::read_volatile(&raw const (*st).consumer)),
                    u32::from_le(core::ptr::read_volatile(&raw const (*st).completion)),
                    u32::from_le(core::ptr::read_volatile(&raw const (*st).producer)),
                )
            };
            if cons != published || done != published || published != prod { return Err(EBUSY); }
        }
        drop(tx);
        let q = self.stage_a_quiescence();
        if !(if allow_live {
            q.is_quiescent_live()
        } else {
            q.is_quiescent()
        }) { return Err(EBUSY); }
        let (bridge, gating) = if self.spec.has_flag(CHIP_F_FABRIC_BRIDGE) {
            // SAFETY: both bridge words and the lower gating offset are inside the
            // bound SGX mapping, which stays pinned until after commit_finish.
            unsafe {
                (
                    self.sgx_base.add(regs::SGX_G17_BRIDGE_CTRL_0),
                    self.sgx_base.add(regs::SGX_G17_GATING_CTRL),
                )
            }
        } else {
            (null, null)
        };
        shim::sleep_commit_prepare(
            self.raw_dev, crate::sleep::policy_flags(self.spec), peers, bridge, gating,
        )
    }

    fn stage_a_pause_sksm(&self) {
        self.sksm_parked.store(true, Ordering::Release);
        drop(self.event_lock.lock());
        for work in [&self.event_pass_work, &self.sksm_event_work, &self.feed_work] {
            shim::work_disable(load_ptr(work));
        }
        let _ = shim::feed_qos_apply(load_ptr(&self.feed_qos), false);
        shim::work_flush(load_ptr(&self.classic_recovery_work));
        for dw in [
            self.channel_ack_work(), self.sksm_scrub_work(), self.sksm_shrink_work(),
            self.m5_idle_work(),
        ] {
            shim::delayed_work_cancel(dw);
        }
        self.release_m5_gating_hold();
        self.stop_m5_thermal();
        let ctx = self.clpc_ctx.lock().clone();
        if let Some(ctx) = ctx {
            shim::clpc_set_effort(ctx.raw(), core::ptr::null_mut());
        }
    }

    fn stage_a_resume_workers(&self) {
        if self.spec.is_classic() {
            shim::work_enable(load_ptr(&self.feed_work));
            self.classic_power_service(false);
            shim::delayed_work_arm(self.classic_scrub_work(), 1);
            self.classic_wake_all_waiters();
            return;
        }
        self.restore_clpc_effort();
        for work in [&self.feed_work, &self.sksm_event_work, &self.event_pass_work] {
            shim::work_enable(load_ptr(work));
        }
        self.sksm_parked.store(false, Ordering::Release);
        self.request_event_pass();
        queue_work(&self.sksm_event_work);
        self.arm_sksm_scrub();
        self.arm_sksm_idle_shrink(Delta::from_millis(1));
    }

    fn stage_a_sksm_rings(&self, restore: bool) -> Result {
        let store = self.init_store.lock();
        let owned = store.as_ref().ok_or(ENODEV)?;
        let rings = [
            owned._comp_ring0.as_ref().ok_or(ENODEV)?, owned._comp_ring1.as_ref().ok_or(ENODEV)?,
        ];
        let is_c26 = self.spec.is_common26_graph();
        if !is_c26 && rings.map(|r| r.lower_va) != initdata::LOW_COMPLETION_RINGS { return Err(EIO); }
        let (bundle, completion) = sksm_ring_ptes(self.spec);
        let upper = [(&owned._bundle, bundle), (rings[0], completion), (rings[1], completion)];
        let unmap = || {
            if is_c26 {
                self.uat.unmap_lower_fw_ranges(&[(
                    initdata::COMMON26_LOW_COMP_BASE,
                    rings[0].size as u64,
                )]);
            } else {
                self.uat.unmap_lower_fw_ranges(&rings.map(|r| (r.lower_va, r.size as u64)));
            }
            for (obj, _) in upper {
                self.uat.unmap_kernel_fw_range(
                    obj.gpu_va.wrapping_sub(self.spec.ttb1_base), obj.size as u64,
                );
            }
            self.uat.sync_and_mirror();
        };
        if !restore {
            unmap();
            return Ok(());
        }
        // PublishedRoots is already adopted. Cold adoption would clear live L1 entries.
        for (obj, attrs) in upper {
            let va = obj.gpu_va.wrapping_sub(self.spec.ttb1_base);
            self.uat.map_kernel_fw_pages(va, &obj.pages, attrs).inspect_err(|_| unmap())?;
        }
        if is_c26 {
            self.uat
                .map_lower_fw_pages(
                    initdata::COMMON26_LOW_COMP_BASE,
                    &rings[0].pages,
                    PTE_GPU_SHARED_RW,
                )
                .inspect_err(|_| unmap())?;
        } else {
            for ring in rings {
                self.uat.map_lower_fw_pages(ring.lower_va, &ring.pages, PTE_GPU_SHARED_RW)
                    .inspect_err(|_| unmap())?;
            }
        }
        self.uat.sync_and_mirror();
        Ok(())
    }

    fn stage_a_park_sksm(&self, allow_live: bool) -> Result {
        for mbox in [self.mbox_sec, self.mbox_pri] {
            // SAFETY: the provider owns this live mailbox and commit stopped its CPU.
            to_result(unsafe { bindings::apple_mbox_ascwrap_v6_cpu_stopped(mbox.cast()) })?;
        }
        self.sksm_comp_graphs.lock().clear();
        self.sksm_render_graphs.lock().graphs.clear();
        self.killed_sched_pages.lock().pages.clear();
        if !allow_live && !self.pool.all_cached_retained() { return Err(EBUSY); }
        if self.spec.has_flag(CHIP_F_FABRIC_BRIDGE) {
            self.stage_a_sksm_rings(false)?;
        }
        Ok(())
    }

    fn stage_a_warm_restart_sksm(&self, saved: u32) -> Result {
        use crate::sleep::WakeStep;
        if !self.stage_a_supported() || !self.is_healthy() || self.stopped() { return Err(ENODEV); }
        let _guard = self.acquire_rtk_pri().ok_or(ENODEV)?;
        let peers = crate::sleep::STOP_ORDER.map(|role| self.sleep_peer(role));
        if peers.iter().any(|peer| peer.rtk.is_null()) { return Err(ENODEV); }
        let peer_for = |role| match role {
            crate::sleep::Asc::Gfx => peers[0],
            crate::sleep::Asc::Gfx1 => peers[1],
        };
        let policy = crate::sleep::policy_flags(self.spec);
        let has_bridge = self.spec.has_flag(CHIP_F_FABRIC_BRIDGE);
        crate::sleep::wake_sksm(self.spec, |step| {
            match step {
                WakeStep::Raise => shim::sleep_power_raise(self.raw_dev, saved, policy)?,
                WakeStep::Bridge => {
                    self.sksm_preboot_hw_setup();
                    for off in [regs::SGX_G17_BRIDGE_CTRL_0, regs::SGX_G17_BRIDGE_CTRL_1] {
                        // SAFETY: stage_a_register_stop checked both SGX offsets.
                        if unsafe { bindings::readl(self.sgx_base.add(off).cast()) } & 1 == 0 {
                            return Err(EIO);
                        }
                    }
                }
                WakeStep::Auto => shim::sleep_power_auto_on(self.raw_dev, saved)?,
                WakeStep::Pmp => shim::sleep_pmp_restore(self.raw_dev, has_bridge)?,
                WakeStep::Gating => {
                    self.m5_gating_held.store(false, Ordering::Release);
                    self.sgx_rmw32(regs::SGX_G17_GATING_CTRL, 0x6, 0, false);
                    shim::dsb_sy();
                }
                WakeStep::Rings => self.stage_a_sksm_rings(true)?,
                WakeStep::Restart(role) => {
                    let peer = peer_for(role);
                    // SAFETY: both RTKit handles are pinned from probe. Warm HELLO retains
                    // the endpoints and InitData, so never send a second cold initialization.
                    to_result(unsafe { bindings::apple_rtkit_warm_restart(peer.rtk) })?;
                    shim::mbox_start_cpu(peer.mbox)?;
                    // SAFETY: the corresponding mailbox has asserted RUN.
                    to_result(unsafe { bindings::apple_rtkit_boot(peer.rtk) })?;
                }
                WakeStep::PowerOnDone(role) => {
                    // SAFETY: both live peers completed HELLO with their doorbell endpoints.
                    unsafe {
                        rtkit_send(
                            peer_for(role).rtk, regs::EP_DOORBELL, regs::RTKIT_MSG_POWER_ON_DONE,
                        )
                    }?;
                }
            }
            if !self.is_healthy() { return Err(EIO); }
            Ok(())
        })?;
        self.pool.reset_cached_released();
        self.sksm_tx.lock().control_released = 0;
        self.sksm_compute_active.store(false, Ordering::Release);
        self.reset_sksm_statistics();
        self.sleep_epoch.fetch_add(1, Ordering::AcqRel);
        self.stage_a_resume_workers();
        Ok(())
    }

    fn stage_c_drain(&self) -> Result {
        const DRAIN_BUDGET_MS: u32 = 3_000;
        const DRAIN_TICK_MS: u32 = 5;
        self.sleep_paused.store(true, Ordering::Release);
        /* Pair with `kick_gate`'s `kick_in_flight.fetch_add(AcqRel)` + `sleep_paused.load`. */
        core::sync::atomic::fence(Ordering::SeqCst);
        let mut waited_ms: u32 = 0;
        loop {
            if !self.is_healthy() || self.stopped() {
                self.unpause_sleep();
                return Err(EIO);
            }
            if self.kick_in_flight.load(Ordering::Acquire) == 0 && !self.any_work_in_flight() {
                return Ok(());
            }
            if waited_ms >= DRAIN_BUDGET_MS {
                self.unpause_sleep();
                return Err(EBUSY);
            }
            fsleep(Delta::from_millis(i64::from(DRAIN_TICK_MS)));
            waited_ms += DRAIN_TICK_MS;
        }
    }

    fn stage_a_pause_workers(&self) {
        shim::delayed_work_cancel(load_ptr(&self.progress_watchdog));
        shim::delayed_work_cancel(self.classic_power_work());
        shim::delayed_work_cancel(self.classic_scrub_work());
        shim::delayed_work_cancel(self.classic_waiter_work());
        if self.spec.is_classic() {
            self.classic_power.lock().clpc_busy.clear_active();
            self.classic_power_steady.store(0, Ordering::Release);
            shim::work_disable(load_ptr(&self.feed_work));
            let _ = shim::feed_qos_apply(load_ptr(&self.feed_qos), false);
        }
        self.force_clear_pmp_gpu_busy();
        let ctx = self.clpc_ctx.lock().clone();
        if let Some(ctx) = ctx { shim::clpc_quiesce(ctx.raw()); }
        if !self.spec.is_classic() { self.stage_a_pause_sksm(); }
    }

    pub(crate) fn hib_freeze(&self) -> Result {
        let cur = crate::sleep::HibState::from_u8(self.hib_state.load(Ordering::Acquire));
        let healthy = self.is_healthy() && !self.stopped();
        match crate::sleep::hib_freeze_action(cur, healthy) {
            crate::sleep::HibFreezeAction::Noop => Ok(()),
            crate::sleep::HibFreezeAction::Quiesce => {
                self.stage_c_drain()?;
                self.stage_a_pause_workers();
                self.hib_state.store(crate::sleep::HibState::Frozen as u8, Ordering::Release);
                Ok(())
            }
        }
    }

    pub(crate) fn hib_holds_genpd_noirq(&self) -> bool {
        let cur = crate::sleep::HibState::from_u8(self.hib_state.load(Ordering::Acquire));
        crate::sleep::hib_holds_genpd_noirq(cur, self.is_healthy())
    }

    pub(crate) fn hib_thaw(&self) {
        let cur = crate::sleep::HibState::from_u8(self.hib_state.load(Ordering::Acquire));
        if matches!(
            crate::sleep::hib_thaw_action(cur, self.is_healthy()),
            crate::sleep::HibRestoreAction::ThawInPlace
        ) {
            self.hib_state.store(crate::sleep::HibState::Running as u8, Ordering::Release);
            self.stage_a_resume_workers();
            self.unpause_sleep();
        }
    }

    pub(crate) fn hib_restore_noirq(&self, restored_cold: i32) {
        let cur = crate::sleep::HibState::from_u8(self.hib_state.load(Ordering::Acquire));
        if matches!(
            crate::sleep::hib_restore_action(cur, restored_cold, self.is_healthy()),
            crate::sleep::HibRestoreAction::ContainCold
        ) {
            self.hib_state.store(crate::sleep::HibState::Contained as u8, Ordering::Release);
            self.sleep_paused.store(true, Ordering::Release);
            self.crashed.store(1, Ordering::Release);
        }
    }

    pub(crate) fn hib_restore(&self, restored_cold: i32) {
        let cur = crate::sleep::HibState::from_u8(self.hib_state.load(Ordering::Acquire));
        match crate::sleep::hib_restore_action(cur, restored_cold, self.is_healthy()) {
            crate::sleep::HibRestoreAction::ContainCold => {
                self.hib_state.store(crate::sleep::HibState::Contained as u8, Ordering::Release);
                self.crashed.store(1, Ordering::Release);
                self.fail_stop_with(
                    ENODEV,
                    "hibernation cold restore: GPU firmware lost; contained until reboot",
                );
            }
            crate::sleep::HibRestoreAction::ThawInPlace => self.hib_thaw(),
            crate::sleep::HibRestoreAction::Noop => {}
        }
    }

    pub(crate) fn stage_a_prepare(&self) -> Result {
        let via_fw = shim::pm_suspend_via_firmware();
        let allow_auto_live = via_fw && crate::sleep::live_clients_supported(self.spec)
            && self.stage_a_available();
        let paused_live = if allow_auto_live && self.stage_a.lock().allows_open() {
            self.stage_c_drain()?;
            true
        } else { false };
        let action = {
            let mut g = self.stage_a.lock();
            let q = self.stage_a_quiescence();
            match g.begin_prepare_live(via_fw, q, shim::sleep_resume_count(), allow_auto_live) {
                Ok(act) => act,
                Err(e) => {
                    drop(g);
                    if paused_live { self.unpause_sleep(); }
                    return Err(e);
                }
            }
        };
        match action {
            crate::sleep::PrepareAction::SkipNonFirmware => {
                if paused_live { self.unpause_sleep(); }
                Ok(())
            }
            crate::sleep::PrepareAction::KeepParked => {
                let res = shim::sleep_power_lower(
                    self.raw_dev, crate::sleep::policy_flags(self.spec),
                );
                if res.is_err() {
                    self.stage_a.lock().park_failed();
                    self.fail_stop("Stage A dark-wake re-sleep power lower failed");
                }
                res
            }
            crate::sleep::PrepareAction::ArmCommitStop { .. } => {
                self.stage_a_pause_workers();
                match self.stage_a_register_stop(paused_live) {
                    Ok(commit) => {
                        store_ptr(&self.stage_a_commit, commit);
                        Ok(())
                    }
                    Err(e) => {
                        self.stage_a_resume_workers();
                        self.stage_a.lock().abort_prepare_before_commit();
                        if paused_live { self.unpause_sleep(); }
                        Err(e)
                    }
                }
            }
        }
    }

    pub(crate) fn stage_a_complete(&self) {
        let commit: *mut c_void = swap_ptr(&self.stage_a_commit);
        let auto_live = self.stage_a.lock().is_auto_live();
        let mut saved_ps = self.stage_a_saved_ps.load(Ordering::Acquire);
        let (commit_ran, commit_ok) = if commit.is_null() {
            (false, false)
        } else {
            let (ran, ok) = shim::sleep_commit_finish(commit, &mut saved_ps);
            let stopped = ran && ok
                && (self.spec.is_classic() || self.stage_a_park_sksm(auto_live).is_ok());
            if stopped {
                if self.pool.all_cached_retained() { self.pool.release_cached(); }
                self.stage_a_saved_ps.store(saved_ps, Ordering::Release);
            }
            (ran, stopped)
        };
        let resumed_via_fw = shim::pm_resume_via_firmware();
        let post_resume_count = shim::sleep_resume_count();
        let dark_wake = shim::pm_dark_wake();
        let prep = self.spec.sleep_stop == crate::chip::SleepStop::Prepare;
        let action = self.stage_a.lock().on_complete_for(
            commit_ran, commit_ok, resumed_via_fw, post_resume_count, dark_wake, prep,
        );
        match action {
            crate::sleep::CompleteAction::Noop | crate::sleep::CompleteAction::DeferDarkWake => {}
            crate::sleep::CompleteAction::AbortedBeforeStop => {
                let hib = crate::sleep::HibState::from_u8(self.hib_state.load(Ordering::Acquire));
                if matches!(hib, crate::sleep::HibState::Running) && self.is_healthy() {
                    self.stage_a_resume_workers();
                    self.unpause_sleep();
                }
            }
            crate::sleep::CompleteAction::PinFailed { reason } => {
                if let Some(dev) = self.dev() {
                    dev_err!(
                        dev, "Stage A S2R restart pinned closed ({}): keeping module pinned\n",
                        reason,
                    );
                }
                self.fail_stop(reason);
                self.unpause_sleep();
            }
            crate::sleep::CompleteAction::WarmRestart { generation } => {
                let res = if self.spec.is_classic() {
                    self.stage_a_warm_restart_classic()
                } else { self.stage_a_warm_restart_sksm(saved_ps) };
                let ok = res.is_ok();
                self.stage_a.lock().finish_restart(ok);
                if !ok { self.fail_stop("Stage A/C S2R warm restart failed"); }
                self.unpause_sleep();
                if let Some(dev) = self.dev() {
                    match res {
                        Ok(()) => dev_info!(
                            dev, "Stage A S2R warm restart gen={} complete (resumes={})\n",
                            generation, post_resume_count,
                        ),
                        Err(e) => dev_err!(
                            dev, "Stage A S2R warm restart gen={} failed ({:?}): pinned closed\n",
                            generation, e,
                        ),
                    }
                }
            }
        }
    }

    fn stage_a_warm_restart_classic(&self) -> Result {
        if !self.stage_a_supported() || !self.is_healthy() || self.stopped() { return Err(ENODEV); }
        let guard = self.acquire_rtk_pri().ok_or(ENODEV)?;
        let rtk = guard.ptr;
        *self.classic_base_bound.lock() = ScsBinding::NONE;
        *self.classic_scs_bound.lock() = [const { ScsBinding::NONE }; crate::vm::CLASSIC_SCS_UNITS];
        let saved_ps = self.stage_a_saved_ps.load(Ordering::Acquire);
        shim::g16_tvm_enable(self.raw_dev)?;
        shim::sleep_power_raise(
            self.raw_dev, saved_ps, crate::sleep::policy_flags(self.spec),
        )?;
        if !self.sgx_base.is_null() {
            self.stage_a.lock().fabric.restore(
                self.spec, self.sgx_size,
                // SAFETY: restore checks the full fabric window in the bound SGX mapping.
                |off| unsafe { bindings::readl(self.sgx_base.add(off).cast()) },
                // SAFETY: the same checked word offsets are used for the ordered writes.
                |off, val| unsafe { bindings::writel(val, self.sgx_base.add(off).cast()) },
            );
        }
        shim::sleep_power_auto_on(self.raw_dev, saved_ps)?;
        if self.asc_base.is_null() || self.asc_size < (regs::ASC_CPU_CONTROL + 4) as u64 {
            return Err(ENODEV);
        }
        // SAFETY: the bound device keeps this checked ASC mapping live.
        let cpu = unsafe { self.asc_base.add(regs::ASC_CPU_CONTROL) };
        self.pool.reset_cached_released();
        if self.spec.sleep_stop == crate::chip::SleepStop::Prepare {
            shim::sleep_pmp_restore(self.raw_dev, false)?;
            if let Some(sram) = self.spec.sleep_sram {
                if self.sgx_base.is_null() {
                    return Err(ENODEV);
                }
                let snap = self.stage_a_sram.lock().take().ok_or(ENODATA)?;
                snap.restore(self.sgx_size, sram, |off, val| {
                    // SAFETY: SramSnapshot::restore verified offset + save_len <= sgx_size.
                    unsafe { shim::writeq(val, self.sgx_base.add(off)) }
                })?;
            }
            shim::rtkit_prepare_restart(rtk, cpu)?;
        } else {
            shim::rtkit_sleep_return(rtk, cpu)?;
        }
        if self.crashed.load(Ordering::Acquire) != 0 || !self.is_healthy() { return Err(EIO); }
        if self.spec.has_flag(CHIP_F_IDLE_POWER_OFF) {
            let devctl = self.init_store.lock().as_ref()
                .map(|o| (o.data.pri_ctrl_state, o.data.pri_devctl_ring));
            if let Some((ctrl, ring)) = devctl.filter(|(c, r)| !c.is_null() && !r.is_null()) {
                if let Err(e) =
                    self.submit_classic_devctl_rec(rtk, ctrl, ring, abi::DEVCTL_IDLE_POWER_OFF, 1) {
                    if let Some(dev) = self.dev() {
                        dev_warn!(
                            dev, "Stage A: post-sleep idle_power_off re-arm failed: {:?}\n", e,
                        );
                    }
                }
            }
        }
        self.reset_gen.fetch_add(1, Ordering::AcqRel);
        self.stage_a_resume_workers();
        Ok(())
    }

    pub(crate) fn shutdown(&self) {
        if self.shutdown_done.swap(true, Ordering::AcqRel) { return; }
        if !self.raw_dev.is_null() { shim::stage_a_sysfs_unregister(self.raw_dev); }
        let was_healthy = self.healthy.swap(false, Ordering::AcqRel);
        self.unpause_sleep();
        let pending_commit: *mut c_void = swap_ptr(&self.stage_a_commit);
        if !pending_commit.is_null() {
            let mut saved = 0u32;
            let _ = shim::sleep_commit_finish(pending_commit, &mut saved);
        }
        let works: [*mut shim::WorkCtx; 4] = [
            swap_ptr(&self.classic_recovery_work), swap_ptr(&self.classic_reclaim_work),
            swap_ptr(&self.sksm_event_work), swap_ptr(&self.event_pass_work),
        ];
        self.feed.begin_shutdown();
        let feed_work: *mut shim::WorkCtx = swap_ptr(&self.feed_work);
        let feed_qos: *mut shim::FeedQosCtx = swap_ptr(&self.feed_qos);
        shim::feed_qos_begin_stop(feed_qos);
        for w in works { shim::work_disable(w); }
        shim::work_disable(feed_work);
        shim::feed_qos_destroy(feed_qos);
        for dw in [
            &self.sksm_shrink_work, &self.sksm_scrub_work,
            &self.channel_ack_work, &self.progress_watchdog,
        ] { shim::delayed_work_cancel(load_ptr(dw)); }
        let ww: *mut shim::WorkCtx = swap_ptr(&self.wedged_work);
        shim::work_disable(ww);
        drop(self.wedge_target.lock().take());
        shim::delayed_work_cancel(self.m5_idle_work());
        self.stop_m5_thermal();
        shim::delayed_work_cancel(self.classic_power_work());
        shim::delayed_work_cancel(self.classic_scrub_work());
        shim::delayed_work_cancel(self.classic_waiter_work());
        self.abort_all_slots(ENODEV);
        self.release_m5_gating_hold();
        self.force_clear_pmp_gpu_busy();
        self.set_clpc_ctx(None);
        let is_classic = self.spec.is_classic();
        let pri: *mut bindings::apple_rtkit = swap_ptr(&self.rtk_pri);
        let sec: *mut bindings::apple_rtkit = swap_ptr(&self.rtk_sec);
        /* Pair with `acquire_rtk_pri()` and wait for active RTKit / kick callers to finish. */
        core::sync::atomic::fence(Ordering::SeqCst);
        for _ in 0..25_000u32 {
            if self.rtk_users.load(Ordering::Acquire) == 0
                && self.kick_in_flight.load(Ordering::Acquire) == 0 { break; }
            fsleep(Delta::from_micros(200));
        }
        /* Phase A: Quiesce GFX first then GFX1 on Classic; reversed on SKSM. */
        let idle_allowed = self.spec.has_flag(CHIP_F_IDLE_POWER_OFF);
        if idle_allowed && was_healthy { let _ = shim::set_auto_pm(self.raw_dev, false); }
        if !pri.is_null() && is_classic && was_healthy && !idle_allowed {
            let devctl = self.init_store.lock().as_ref()
                .map(|o| (o.data.pri_ctrl_state, o.data.pri_devctl_ring));
            if let Some((ctrl, ring)) = devctl {
                let _ = self.submit_classic_devctl_rec(
                    pri, ctrl, ring, abi::DEVCTL_IDLE_POWER_OFF, 1,
                );
            }
        }
        if was_healthy {
            if is_classic {
                for rtk in [pri, sec] {
                    if !rtk.is_null() {
                        // SAFETY: `rtk` was created by `apple_rtkit_init`.
                        unsafe {
                            if bindings::apple_rtkit_idle(rtk) != 0 {
                                let _ = bindings::apple_rtkit_poweroff(rtk);
                            }
                        }
                    }
                }
            } else {
                for rtk in [sec, pri] {
                    if !rtk.is_null() {
                        // SAFETY: `rtk` was created by `apple_rtkit_init`.
                        unsafe {
                            if bindings::apple_rtkit_shutdown(rtk) != 0 {
                                let _ = bindings::apple_rtkit_idle(rtk);
                            }
                        }
                    }
                }
            }
        }
        /* Phase B: Mask mailbox RX and stop ASC CPUs (Secondary then Primary on SKSM). */
        if !sec.is_null() {
            // SAFETY: `sec` is valid until `apple_rtkit_free`.
            unsafe { bindings::apple_rtkit_set_recv_enabled(sec, false) };
        }
        let _ = shim::mbox_stop_cpu(self.mbox_sec);
        if !pri.is_null() {
            // SAFETY: `pri` is valid until `apple_rtkit_free`.
            unsafe { bindings::apple_rtkit_set_recv_enabled(pri, false) };
        }
        if !shim::mbox_stop_cpu(self.mbox_pri) { self.halt_asc_cpu(); }
        if !pri.is_null() && !is_classic && self.spec.has_flag(CHIP_F_FABRIC_BRIDGE) {
            self.sgx_rmw32(regs::SGX_G17_GATING_CTRL, 0, 0x4, true);
        }
        self.halted.store(true, Ordering::Release);
        /* Disable G17 GPU-to-fabric bridge AFTER both ASC CPUs stop and BEFORE
         * apple_rtkit_free releases mailbox power references (required for M5 reprobe). */
        if !is_classic && self.spec.has_flag(CHIP_F_FABRIC_BRIDGE)
            && !self.sgx_base.is_null() && self.sgx_size >= (regs::SGX_G17_BRIDGE_CTRL_1 + 4) as u64
        {
            for off in [regs::SGX_G17_BRIDGE_CTRL_0, regs::SGX_G17_BRIDGE_CTRL_1] {
                self.sgx_rmw32(off, 1, 0, false);
            }
            shim::dsb_sy();
        }
        for (rtk, cookie_slot) in [(sec, &self.cookie_sec), (pri, &self.cookie_pri)] {
            if !rtk.is_null() {
                // SAFETY: `rtk` is idle and its ASC CPU is stopped.
                unsafe { bindings::apple_rtkit_free(rtk) };
            }
            let c: *mut RtkitCookie = swap_ptr(cookie_slot);
            if !c.is_null() {
                // SAFETY: reclaim `KBox<RtkitCookie>` after `apple_rtkit_free`.
                let _ = unsafe { KBox::from_raw(c) };
            }
        }
        for slot in self.sksm_pblock_cpu.iter() { slot.store(0, Ordering::Release); }
        self.sksm_comp_graphs.lock().clear();
        {
            let mut rg = self.sksm_render_graphs.lock();
            rg.graphs.clear();
            rg.in_use = 0;
        }
        drop(core::mem::replace(
            &mut *self.quarantined_sksm_comp.lock(), [const { None }; SKSM_COMP_GRAPH_SLOTS],
        ));
        drop(core::mem::replace(
            &mut *self.quarantined_sksm_render.lock(), [const { None }; SKSM_RENDER_GRAPH_SLOTS],
        ));
        self.sksm_quarantine_waiting.clear();
        drop(core::mem::take(&mut *self.held_kills.lock()));
        drop(core::mem::replace(
            &mut *self.quarantined_classic_comp.lock(), [const { None }; CLASSIC_COMP_MAX_PIPES],
        ));
        drop(core::mem::replace(
            &mut *self.quarantined_classic_render.lock(),
            [const { None }; CLASSIC_RENDER_MAX_PAIRS],
        ));
        self.classic_quarantine_waiting.clear();
        for slot in self.classic_comp_pipes.lock().iter_mut() { let _ = slot.take(); }
        {
            let mut rp = self.classic_render_pipes.lock();
            for slot in rp.pipes.iter_mut() { let _ = slot.take(); }
            rp.in_use = 0;
        }
        for ptr in [
            &self.trace_state_ptr, &self.sec_trace_state_ptr,
            &self.sec_event_state_ptr, &self.sec_event_ring_ptr,
        ] { ptr.store(0, Ordering::Release); }
        self.pool.release_cached();
        {
            let mut guard = self.classic_engine_track.lock();
            let tr = &mut *guard;
            for list in [
                &mut tr.active_comps, &mut tr.active_rt,
                &mut tr.active_renders, &mut tr.active_mesh,
            ] { list.clear(); }
            for list in [&mut tr.pub_comps, &mut tr.pub_rt, &mut tr.pub_renders, &mut tr.pub_mesh] {
                list.clear();
            }
        }
        self.classic_wake_all_waiters();
        let _ = core::mem::replace(&mut *self.classic_base_bound.lock(), ScsBinding::NONE);
        let _ = core::mem::replace(
            &mut *self.classic_scs_bound.lock(),
            [const { ScsBinding::NONE }; crate::vm::CLASSIC_SCS_UNITS],
        );
        for w in works { shim::work_destroy(w); }
        shim::rt_worker_destroy(swap_ptr(&self.sksm_rt_worker));
        shim::work_destroy(feed_work);
        shim::work_destroy(ww);
        self.sksm_bundle_cpu.store(0, Ordering::Release);
    }
}

#[pinned_drop]
impl PinnedDrop for Firmware {
    fn drop(self: Pin<&mut Self>) {
        self.shutdown();
        for dw in [
            &self.sksm_shrink_work, &self.sksm_scrub_work, &self.channel_ack_work,
            &self.progress_watchdog, &self.m5_idle_work, &self.m5_thermal_work,
            &self.classic_power_work, &self.classic_scrub_work, &self.classic_waiter_work,
        ] { shim::delayed_work_destroy(swap_ptr(dw)); }
        self.force_clear_pmp_gpu_busy();
    }
}
