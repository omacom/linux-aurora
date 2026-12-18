// SPDX-License-Identifier: GPL-2.0-only

//! Lock-minimal per-QID hard-IRQ stamp-to-fence retirement ring and
//! avoid-ID hardware flush slot allocator.

use core::sync::atomic::{AtomicPtr, AtomicU32, AtomicU64, AtomicU8, Ordering};
use kernel::bindings;
use kernel::dma_fence::{Fence, FenceContexts, FenceObject, FenceOps, RawDmaFence};
use kernel::drm::gem::{BaseObject, IntoGEMObject};
use kernel::prelude::*;
use kernel::sync::aref::ARef;
use kernel::sync::{new_spinlock_irq, Arc, SpinLockIrq};
use kernel::time::{ClockSource, Monotonic};
use kernel::uapi;

use crate::gem::AuroraBo;
use crate::qos::{QosOwner, SksmQos};
use crate::shim;

static PUBLICATIONS: AtomicU64 = AtomicU64::new(0);

pub(crate) fn now_ns() -> u64 {
    <Monotonic as ClockSource>::ktime_get() as u64
}

/// Persistent `drm_gem_shmem_vmap` over a user timestamp BO, shared via `Arc` between a VM's
/// small LRU cache and in-flight [`TimestampWrite`] records so steady-state timestamped submits
/// avoid per-submit `kzalloc`, `dma_resv_lock`, `vmap`, and `vunmap`.
pub(crate) struct TsVmap {
    bo: ARef<AuroraBo>,
    cookie: *mut shim::GemVmapCookie,
    cpu: *mut u8,
    is_wb: bool,
}

// SAFETY: `TsVmap` owns an `ARef<AuroraBo>` and an immutable `drm_gem_shmem_vmap` torn down only
// in `Drop` (which runs before `bo` is dropped).
unsafe impl Send for TsVmap {}
// SAFETY: `TsVmap` fields are immutable after construction; hard-IRQ timestamp writes are
// single-cell volatile stores to validated offsets.
unsafe impl Sync for TsVmap {}

impl TsVmap {
    pub(crate) fn new(bo: ARef<AuroraBo>) -> Result<Arc<Self>> {
        let is_wb = (bo.flags & uapi::drm_aurora_gem_flags_DRM_AURORA_GEM_WRITEBACK) != 0;
        let (cpu, cookie) = shim::gem_vmap(bo.as_raw()).ok_or(ENOMEM)?;
        Arc::new(
            Self {
                bo,
                cookie,
                cpu,
                is_wb,
            },
            GFP_KERNEL,
        )
        .map_err(|_| ENOMEM)
    }

    #[inline]
    pub(crate) fn bo_raw(&self) -> *mut bindings::drm_gem_object {
        self.bo.as_raw()
    }
}

impl Drop for TsVmap {
    fn drop(&mut self) {
        if !self.cookie.is_null() {
            shim::gem_vunmap(self.bo.as_raw(), self.cookie);
            self.cookie = core::ptr::null_mut();
        }
    }
}

pub(crate) struct TimestampWrite {
    vmap: Arc<TsVmap>,
    offset: usize,
    which: usize,
}

impl TimestampWrite {
    pub(crate) fn from_vmap(vmap: Arc<TsVmap>, offset: usize, which: usize) -> Result<Self> {
        if offset.checked_add(8).is_none_or(|e| e > vmap.bo.size()) || which > 3 {
            return Err(EINVAL);
        }
        Ok(Self {
            vmap,
            offset,
            which,
        })
    }

    #[inline]
    pub(crate) fn write_hardirq(&self, ts: u64) {
        let val = ts.max(1).to_le();
        // SAFETY: `offset + 8 <= vmap.bo.size()` was verified in `from_vmap()` and `vmap.cpu`
        // remains vmapped for the lifetime of `self.vmap`.
        unsafe {
            let p = self.vmap.cpu.add(self.offset);
            if ((p as usize) & 7) == 0 {
                core::ptr::write_volatile(p.cast::<u64>(), val);
            } else {
                for (i, b) in val.to_ne_bytes().iter().enumerate() {
                    core::ptr::write_volatile(p.add(i), *b);
                }
            }
            if self.vmap.is_wb {
                shim::clean_range(p, 8);
            }
        }
    }
}

pub(crate) struct TsDropNode {
    pub(crate) writes: KVec<TimestampWrite>,
    next: Option<KBox<TsDropNode>>,
}

impl TsDropNode {
    pub(crate) fn new(writes: KVec<TimestampWrite>) -> Result<KBox<Self>> {
        Ok(KBox::new(Self { writes, next: None }, GFP_KERNEL)?)
    }
}

pub(crate) struct TsDropList {
    head: Option<KBox<TsDropNode>>,
}

impl TsDropList {
    pub(crate) const fn new() -> Self {
        Self { head: None }
    }

    pub(crate) fn push(&mut self, mut node: KBox<TsDropNode>) {
        node.next = self.head.take();
        self.head = Some(node);
    }

    pub(crate) fn take_all(&mut self) -> Self {
        Self {
            head: self.head.take(),
        }
    }
}

impl Drop for TsDropList {
    fn drop(&mut self) {
        let mut cur = self.head.take();
        while let Some(mut node) = cur {
            cur = node.next.take();
            drop(node);
        }
    }
}

#[derive(Clone, Copy)]
pub(crate) enum FwTimes {
    None,
    M5Compute([u64; 2]),
    G17pCompute([u64; 2]),
    G17pRender(*const u64),
    M5Render(*const u64),
    ClassicCompute(*const u8),
    ClassicRender(*const u8),
}

impl FwTimes {
    fn stages(self, t: &[u64; 4]) -> [bool; 2] {
        let stage_ok = |s: u64, e: u64| s != 0 && e >= s;
        match self {
            Self::None => [false, false],
            Self::M5Compute(_) | Self::G17pCompute(_) | Self::ClassicCompute(_) => {
                [stage_ok(t[0], t[1]), false]
            }
            Self::G17pRender(_) => {
                let ok = stage_ok(t[0], t[1]) && stage_ok(t[2], t[3]);
                [ok, ok]
            }
            Self::M5Render(_) | Self::ClassicRender(_) => {
                [stage_ok(t[0], t[1]), stage_ok(t[2], t[3])]
            }
        }
    }

    fn valid(self, t: &[u64; 4]) -> bool {
        match (self, self.stages(t)) {
            (Self::M5Compute(_) | Self::G17pCompute(_) | Self::ClassicCompute(_), [first, _]) => {
                first
            }
            (_, [first, fragment]) => first && fragment,
        }
    }

    pub(crate) fn user_ns(self, t: Option<&[u64; 4]>, retired_ns: u64) -> [u64; 4] {
        let Some(t) = t else {
            return [retired_ns; 4];
        };
        let ns = |tick| shim::counter_to_ns(tick, COMMAND_TIMESTAMP_HZ);
        match self.stages(t) {
            [true, true] => [ns(t[0]), ns(t[1]), ns(t[2]), ns(t[3])],
            [true, false] => {
                let (start, end) = (ns(t[0]), ns(t[1]));
                let fragment = retired_ns.max(end);
                [start, end, fragment, fragment]
            }
            [false, true] => {
                let (start, end) = (ns(t[2]), ns(t[3]));
                let ts = if t[0] != 0 && t[0] <= t[2] { ns(t[0]) } else { retired_ns.min(start) };
                let te = retired_ns.min(start).max(ts);
                [ts, te, start, end]
            }
            [false, false] => [retired_ns; 4],
        }
    }

    #[cfg(CONFIG_KUNIT)]
    fn finished(self, t: &[u64; 4]) -> bool {
        let stage_ok = |s: u64, e: u64| s != 0 && e >= s;
        match self {
            Self::None | Self::M5Compute(_) => false,
            Self::G17pCompute(_) | Self::ClassicCompute(_) => stage_ok(t[0], t[1]),
            _ => stage_ok(t[2], t[3]),
        }
    }

    fn words(self) -> Option<[u64; 4]> {
        let (p, offs, cached): (*const u8, &[usize], bool) = match self {
            Self::None => return None,
            Self::M5Compute([start, end]) | Self::G17pCompute([start, end]) => {
                return Some([start, end, 0, 0]);
            }
            Self::G17pRender(p) => (p.cast(), &[0, 8], false),
            Self::M5Render(p) => (p.cast(), &[0, 8, 0x10, 0x18], false),
            Self::ClassicCompute(p) => (p, &[0, 8], true),
            Self::ClassicRender(p) => (p, &[0, 8, 0x20, 0x28], false),
        };
        if cached {
            shim::flush_inval_range(p, offs[offs.len() - 1] + 8);
        } else if matches!(self, Self::ClassicRender(_)) {
            shim::dsb_ld();
        } else {
            core::sync::atomic::fence(Ordering::Acquire);
        }
        let mut w = [0u64; 4];
        for (v, &o) in w.iter_mut().zip(offs) {
            // SAFETY: the record holds the u64 at `o` and stays mapped while the command can
            let (lo, hi) = unsafe {
                (
                    core::ptr::read_volatile(p.add(o).cast::<u32>()),
                    core::ptr::read_volatile(p.add(o + 4).cast::<u32>()),
                )
            };
            *v = u64::from(u32::from_le(lo)) | (u64::from(u32::from_le(hi)) << 32);
        }
        Some(match self {
            Self::G17pRender(_) => [w[0], w[0], w[0], w[1]],
            _ => w,
        })
    }

    fn unexecuted(self, ticks: Option<&[u64; 4]>) -> bool {
        match (self, ticks) {
            (Self::G17pCompute(_), Some(t)) => t[0] == t[1],
            (Self::G17pRender(_), Some(t)) => t[0] == t[3],
            _ => false,
        }
    }
}

pub(crate) const COMMAND_TIMESTAMP_HZ: u64 = 24_000_000;

pub(crate) const ENGINE_TILING: usize = 0;
pub(crate) const ENGINE_RENDER: usize = 1;
pub(crate) const ENGINE_COMPUTE: usize = 2;

pub(crate) struct EngineTime {
    ns: [core::sync::atomic::AtomicU64; 3],
}

impl EngineTime {
    pub(crate) const fn new() -> Self {
        Self {
            ns: [const { core::sync::atomic::AtomicU64::new(0) }; 3],
        }
    }

    pub(crate) fn ns(&self, engine: usize) -> u64 {
        self.ns[engine].load(core::sync::atomic::Ordering::Relaxed)
    }

    fn add(&self, engine: usize, start: u64, end: u64) {
        let freq = COMMAND_TIMESTAMP_HZ;
        if end <= start {
            return;
        }
        let ticks = end - start;
        let ns = (ticks / freq) * 1_000_000_000 + (ticks % freq) * 1_000_000_000 / freq;
        self.ns[engine].fetch_add(ns, core::sync::atomic::Ordering::Relaxed);
    }

    fn charge(&self, is_compute: bool, t: &[u64; 4], covered: &mut [u64; 3]) {
        if is_compute {
            self.add_union(ENGINE_COMPUTE, t[0], t[1], covered);
        } else {
            self.add_union(ENGINE_TILING, t[0], t[1], covered);
            self.add_union(ENGINE_RENDER, t[2], t[3], covered);
        }
    }

    fn add_union(&self, engine: usize, start: u64, end: u64, covered: &mut [u64; 3]) {
        if start == 0 || end <= start {
            return;
        }
        let mark = &mut covered[engine];
        let limit = COMMAND_TIMESTAMP_HZ * DISCONTINUITY_S;
        let from = if mark.saturating_sub(start) > limit { start } else { start.max(*mark) };
        if from >= end {
            return;
        }
        *mark = end;
        self.add(engine, from, end);
    }
}

const DISCONTINUITY_S: u64 = 60;

pub(crate) const STAMP_RING_SIZE: usize = 64;
const STAMP_RING_MASK: usize = STAMP_RING_SIZE - 1;

pub(crate) struct AuroraFenceData {
    pub(crate) is_compute: bool,
    source: [AtomicU64; 3],
}

static AURORA_FENCE_OPS: AtomicPtr<bindings::dma_fence_ops> = AtomicPtr::new(core::ptr::null_mut());

const SOURCE_VALID: u64 = 1 << 63;
const SOURCE_RENDER: u64 = 1 << 62;
const SOURCE_HOST_TS: u64 = 1 << 61;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct FwSource {
    pub(crate) qid: u32,
    pub(crate) ts: u64,
    pub(crate) render: bool,
    pub(crate) vm: u32,
    pub(crate) gen: u64,
    pub(crate) has_host_ts: bool,
}

impl FwSource {
    pub(crate) const fn dep_word(&self) -> u64 {
        (self.ts & ((1 << 40) - 1)) | (((self.qid & 0xff) as u64) << 40)
    }
}

/// # Safety
///
/// `raw` is a live fence the caller holds a reference to.
unsafe fn aurora_data<'a>(raw: *mut bindings::dma_fence) -> Option<&'a AuroraFenceData> {
    let ops = AURORA_FENCE_OPS.load(Ordering::Relaxed);
    // SAFETY: `raw` is live (caller); `ops` is set once a fence is initialized.
    if ops.is_null() || unsafe { (*raw).ops } != ops.cast_const() {
        return None;
    }
    // SAFETY: a fence with these ops is the first field of a `#[repr(C)] FenceObject` that
    Some(unsafe { &**raw.cast::<FenceObject<AuroraFenceData>>() })
}

pub(crate) fn export_source(fence: &Fence, src: FwSource) {
    // SAFETY: `fence` holds a reference.
    if let Some(d) = unsafe { aurora_data(fence.raw()) } {
        d.source[1].store(u64::from(src.vm), Ordering::Relaxed);
        d.source[2].store(src.gen, Ordering::Relaxed);
        let render = if src.render { SOURCE_RENDER } else { 0 };
        let host_ts = if src.has_host_ts { SOURCE_HOST_TS } else { 0 };
        d.source[0].store(src.dep_word() | render | host_ts | SOURCE_VALID, Ordering::Release);
    }
}

/// # Safety
///
/// `raw` is a live fence the caller holds a reference to.
pub(crate) unsafe fn fw_source(raw: *mut bindings::dma_fence) -> Option<FwSource> {
    // SAFETY: as the caller guarantees.
    let d = unsafe { aurora_data(raw) }?;
    let word = d.source[0].load(Ordering::Acquire);
    if word & SOURCE_VALID == 0 {
        return None;
    }
    Some(FwSource {
        qid: ((word >> 40) & 0xff) as u32,
        ts: word & ((1 << 40) - 1),
        render: word & SOURCE_RENDER != 0,
        vm: d.source[1].load(Ordering::Relaxed) as u32,
        gen: d.source[2].load(Ordering::Relaxed),
        has_host_ts: word & SOURCE_HOST_TS != 0,
    })
}

impl AuroraFenceData {
    const fn new(is_compute: bool) -> Self {
        Self {
            is_compute,
            source: [const { AtomicU64::new(0) }; 3],
        }
    }
}

#[vtable]
impl FenceOps for AuroraFenceData {
    fn get_driver_name<'a>(self: &'a FenceObject<Self>) -> &'a CStr {
        c"aurora-agx"
    }

    fn get_timeline_name<'a>(self: &'a FenceObject<Self>) -> &'a CStr {
        if self.is_compute {
            c"aurora-compute"
        } else {
            c"aurora-render"
        }
    }
}

struct StampEntry {
    stamp_value: u64,
    fence: Option<Fence>,
    failed: Option<Error>,
    timestamps: Option<KBox<TsDropNode>>,
    is_compute: bool,
    fw_times: FwTimes,
    kick: u64,
    published: u64,
    unstarted_at_restart: bool,
    qos: [QosOwner; 2],
    qos_owners: u8,
    released: bool,
    replays: u8,
    ticks: *const u64,
    watch: Option<WatchAccount>,
    watch_carried: bool,
    firmware_consumer: bool,
    producers: [Option<Fence>; 2],
    initbm: bool,
    long: bool,
    traversal: bool,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) struct WatchAccount {
    pub(crate) origin: u64,
    pub(crate) shared: u8,
    pub(crate) deferrals: u8,
    pub(crate) excused: u32,
    pub(crate) execution: u8,
}

impl StampEntry {
    const fn empty() -> Self {
        Self {
            stamp_value: 0,
            fence: None,
            failed: None,
            timestamps: None,
            is_compute: false,
            fw_times: FwTimes::None,
            kick: 0,
            published: 0,
            unstarted_at_restart: false,
            qos: [QosOwner::NONE; 2],
            qos_owners: 0,
            released: false,
            replays: 0,
            ticks: core::ptr::null(),
            watch: None,
            watch_carried: false,
            firmware_consumer: false,
            producers: [None, None],
            initbm: false,
            long: false,
            traversal: false,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum G17pFront {
    Started,
    Unstarted,
    Finished,
}

fn g17p_pass(p: *const u64) -> [u64; 2] {
    core::sync::atomic::fence(Ordering::Acquire);
    // SAFETY: a G17P render's pass record is two u64s, mapped while the command can retire.
    unsafe {
        [
            u64::from_le(core::ptr::read_volatile(p)),
            u64::from_le(core::ptr::read_volatile(p.add(1))),
        ]
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) struct ReplayGroup {
    pub(crate) innocent: bool,
    pub(crate) abandoned: bool,
    pub(crate) exhausted: bool,
    pub(crate) ran: bool,
    pub(crate) lost: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum ReplayDecision {
    Replay,
    Wait,
    Refuse,
    Fail,
}

pub(crate) fn decide_replay(groups: impl Iterator<Item = ReplayGroup>) -> ReplayDecision {
    let mut front_exhausted = None;
    let mut successor_exhausted = false;
    let mut dropped = false;
    let mut unordered = false;
    for group in groups {
        if !group.innocent {
            return ReplayDecision::Refuse;
        }
        if group.ran {
            if !dropped {
                return ReplayDecision::Wait;
            }
            unordered = true;
            continue;
        }
        if group.lost {
            dropped = true;
            unordered = true;
            continue;
        }
        if !group.abandoned {
            return ReplayDecision::Wait;
        }
        dropped = true;
        match front_exhausted {
            None => front_exhausted = Some(group.exhausted),
            Some(_) => successor_exhausted |= group.exhausted,
        }
    }
    if unordered {
        return ReplayDecision::Fail;
    }
    match front_exhausted {
        Some(true) => ReplayDecision::Replay,
        Some(false) if !successor_exhausted => ReplayDecision::Replay,
        _ => ReplayDecision::Refuse,
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum RestartRecord {
    Render([u64; 2]),
    Compute([u64; 2]),
    None,
}

pub(crate) const MAX_REPLAYS: u8 = 3;

const CANCELLED_TICKS: u64 = 1;

pub(crate) fn restart_group(
    record: RestartRecord, covered: bool, kept: bool, failed: bool, replays: u8,
) -> ReplayGroup {
    let mut group = ReplayGroup {
        innocent: !failed,
        exhausted: replays >= MAX_REPLAYS,
        ..ReplayGroup::default()
    };
    if failed || !covered {
        return group;
    }
    let (ran, untouched) = match record {
        RestartRecord::Render([start, end]) => (start != 0 && end != 0, start == 0 && end == 0),
        RestartRecord::Compute([start, end]) => {
            let unexecuted =
                start == end || (start != 0 && end >= start && end - start <= CANCELLED_TICKS);
            (!unexecuted && start != 0 && end > start, start == end)
        }
        RestartRecord::None => (false, false),
    };
    if ran {
        group.ran = true;
    } else if kept && untouched {
        group.abandoned = true;
    } else {
        group.lost = true;
    }
    group
}

pub(crate) fn consumed(mut group: ReplayGroup, consumer: bool) -> ReplayGroup {
    if consumer && group.abandoned {
        group.abandoned = false;
        group.lost = true;
    }
    group
}

#[derive(Clone, Copy, Debug)]
pub(crate) struct SetMember {
    pub(crate) published: u64,
    pub(crate) stamp: u64,
    pub(crate) group: ReplayGroup,
    pub(crate) kept_compute: bool,
    pub(crate) released: bool,
    pub(crate) words: Option<[u64; 2]>,
}

pub(crate) struct Parked {
    pub(crate) stamp: u64,
    pub(crate) fence: Fence,
    pub(crate) timestamps: Option<KBox<TsDropNode>>,
    pub(crate) replays: u8,
    pub(crate) watch: Option<WatchAccount>,
}

fn g17p_ticks(p: *const u64) -> [u64; 2] {
    g17p_pass(p)
}

pub(crate) struct StampPrep {
    fence: Option<Fence>,
    is_compute: bool,
    replays: u8,
    watch: Option<WatchAccount>,
    pub(crate) barriers: u8,
}

struct StampSlotInner {
    next_stamp: u64,
    retired_stamp: u64,
    head: usize,
    tail: usize,
    ring: [StampEntry; STAMP_RING_SIZE],
    retired_ts: TsDropList,
    vm_status_ptr: *mut uapi::drm_aurora_vm_status_page,
    usage: Option<Arc<EngineTime>>,
    failed_unsettled: u64,
    covered: [u64; 3],
    host_ts_through: u64,
    late_kicks: [u64; LATE_KICKS],
    late_next: usize,
    qos: Option<Arc<SksmQos>>,
    worker: *mut core::ffi::c_void,
    kept_at: u64,
    watch: bool,
    held_qos: [HeldQos; STAMP_RING_SIZE],
    held_qos_len: usize,
    initbm_live: Option<Arc<AtomicU32>>,
    held_traversal: u64,
}

#[derive(Copy, Clone)]
struct HeldQos {
    stamp: u64,
    qos: [QosOwner; 2],
    n: u8,
}

impl HeldQos {
    const NONE: Self = Self {
        stamp: 0,
        qos: [QosOwner::NONE; 2],
        n: 0,
    };
}

impl Drop for StampSlotInner {
    fn drop(&mut self) {
        while self.tail != self.head {
            self.leaves(self.tail & STAMP_RING_MASK);
            self.tail = self.tail.wrapping_add(1);
        }
        self.complete_held_qos(None);
    }
}

impl StampSlotInner {
    fn leaves(&mut self, idx: usize) {
        let n = core::mem::take(&mut self.ring[idx].qos_owners);
        if n != 0 {
            if let Some(qos) = self.qos.as_ref() {
                qos.complete(&self.ring[idx].qos[..usize::from(n)]);
            }
        }
        if core::mem::take(&mut self.ring[idx].initbm) {
            if let Some(live) = self.initbm_live.as_ref() {
                live.fetch_sub(1, Ordering::AcqRel);
            }
        }
    }

    fn hold_qos(&mut self, idx: usize) {
        let n = core::mem::take(&mut self.ring[idx].qos_owners);
        if n == 0 {
            return;
        }
        let held = HeldQos {
            stamp: self.ring[idx].stamp_value,
            qos: self.ring[idx].qos,
            n,
        };
        if let Some(h) = self.held_qos.get_mut(self.held_qos_len) {
            *h = held;
            self.held_qos_len += 1;
        } else if let Some(qos) = self.qos.as_ref() {
            qos.complete(&held.qos[..usize::from(n)]);
        }
    }

    fn complete_held_qos(&mut self, upto: Option<u64>) {
        let mut i = 0;
        while i < self.held_qos_len {
            let Some(h) = self.held_qos.get(i).copied() else {
                break;
            };
            if upto.is_some_and(|s| h.stamp > s) {
                i += 1;
                continue;
            }
            if let Some(qos) = self.qos.as_ref() {
                qos.complete(&h.qos[..usize::from(h.n)]);
            }
            self.held_qos_len -= 1;
            let last = self.held_qos.get(self.held_qos_len).copied();
            if let (Some(slot), Some(last)) = (self.held_qos.get_mut(i), last) {
                *slot = last;
            }
        }
    }
}

const LATE_KICKS: usize = 16;

const fn stamp_covers(raw: u32, published: u64) -> bool {
    let delta = raw.wrapping_sub((published as u32) << 8);
    delta & 0xff == 0 && delta < 0x8000_0000
}

#[inline]
pub(crate) fn m5_stamp_covers(raw: u32, published: u64) -> bool {
    if !stamp_covers(raw, published) {
        return false;
    }
    core::sync::atomic::fence(Ordering::Acquire);
    true
}

#[inline]
pub(crate) fn m5_compute_stamp(raw: u32, retired: u64) -> u64 {
    if m5_stamp_covers(raw, retired.wrapping_add(1)) {
        u64::from(raw >> 8)
    } else {
        retired & 0x00ff_ffff
    }
}

pub(crate) fn m5_render_stamp(ta: u32, fs: u32, retired: u64) -> u64 {
    let next = retired.wrapping_add(1);
    if !stamp_covers(ta, next) || !stamp_covers(fs, next) {
        return retired & 0x00ff_ffff;
    }
    let common = if stamp_newer(ta, fs) { fs } else { ta };
    core::sync::atomic::fence(Ordering::Acquire);
    u64::from(common >> 8)
}

pub(crate) const fn stamp_newer(a: u32, b: u32) -> bool {
    let delta = a.wrapping_sub(b);
    delta != 0 && delta < 0x8000_0000
}

// SAFETY: `vm_status_ptr` points to a pinned shmem vmap detached under `SpinLockIrq` before drop;
unsafe impl Send for StampSlotInner {}

#[pin_data]
pub(crate) struct StampSlot {
    qid: u32,
    fence_ctx: FenceContexts,
    #[pin]
    inner: SpinLockIrq<StampSlotInner>,
    settled_unfinished: AtomicU64,
    retired_mirror: AtomicU64,
    progress_ns: AtomicU64,
    newest_retired: AtomicU64,
    retired_at_ns: AtomicU64,
    allowance_ms: AtomicU32,
    compute_fault: AtomicU64,
    collateral: AtomicU64,
    running_restart: AtomicU64,
    running_mark: AtomicU64,
    newest_executed: AtomicU64,
    heavy_run: AtomicU8,
}

const SIBLING_EXECUTION_TICKS: u64 = 100_000 * COMMAND_TIMESTAMP_HZ / 1_000_000_000;
const SIBLING_SUSTAINED_KICKS: u8 = 2;

pub(crate) fn heavy_run(run: u8, start: u64, end: u64) -> u8 {
    if end < start {
        0
    } else if end - start >= SIBLING_EXECUTION_TICKS {
        run.saturating_add(1).min(SIBLING_SUSTAINED_KICKS * 2)
    } else {
        run.saturating_sub(1)
    }
}

const RENDER_SIBLING_EXECUTION_TICKS: u64 = 20_000 * COMMAND_TIMESTAMP_HZ / 1_000_000_000;

pub(crate) fn render_heavy_run(run: u8, start: u64, end: u64) -> u8 {
    if start == 0 || end.saturating_sub(start) < RENDER_SIBLING_EXECUTION_TICKS {
        0
    } else {
        run.saturating_add(1)
    }
}

// SAFETY: All interior state is synchronized by `SpinLockIrq`.
unsafe impl Sync for StampSlot {}
// SAFETY: Owned by a queue or device slot table.
unsafe impl Send for StampSlot {}

impl StampSlot {
    pub(crate) fn new(
        qid: u32,
        vm_status_ptr: *mut uapi::drm_aurora_vm_status_page,
    ) -> impl PinInit<Self, Error> {
        Self::new_with_base(qid, 0, vm_status_ptr)
    }

    pub(crate) fn new_with_base(
        qid: u32,
        base_stamp: u64,
        vm_status_ptr: *mut uapi::drm_aurora_vm_status_page,
    ) -> impl PinInit<Self, Error> {
        try_pin_init!(Self {
            qid,
            fence_ctx: FenceContexts::new(1, c"aurora-qid", kernel::static_lock_class!())?,
            inner <- new_spinlock_irq!(StampSlotInner {
                next_stamp: base_stamp,
                retired_stamp: base_stamp,
                head: 0,
                tail: 0,
                ring: [const { StampEntry::empty() }; STAMP_RING_SIZE],
                retired_ts: TsDropList::new(),
                vm_status_ptr,
                usage: None,
                failed_unsettled: 0,
                covered: [0; 3],
                host_ts_through: 0,
                late_kicks: [0; LATE_KICKS],
                late_next: 0,
                qos: None,
                worker: core::ptr::null_mut(),
                kept_at: 0,
                watch: false,
                held_qos: [HeldQos::NONE; STAMP_RING_SIZE],
                held_qos_len: 0,
                initbm_live: None,
                held_traversal: 0,
            }),
            settled_unfinished: AtomicU64::new(0),
            retired_mirror: AtomicU64::new(base_stamp),
            progress_ns: AtomicU64::new(0),
            newest_retired: AtomicU64::new(0),
            retired_at_ns: AtomicU64::new(0),
            allowance_ms: AtomicU32::new(0),
            compute_fault: AtomicU64::new(0),
            collateral: AtomicU64::new(0),
            running_restart: AtomicU64::new(0),
            running_mark: AtomicU64::new(0),
            newest_executed: AtomicU64::new(0),
            heavy_run: AtomicU8::new(0),
        })
    }

    pub(crate) fn ended_fence(&self, err: Error) -> Result<Fence> {
        let fobj = self.fence_ctx.new_fence(0, AuroraFenceData::new(true))?;
        let fence = Fence::from_fence(&fobj);
        fence.set_error(err);
        fence.signal();
        Ok(fence)
    }

    #[inline]
    pub(crate) fn current_stamp(&self) -> u64 {
        self.inner.lock().next_stamp
    }

    #[inline]
    pub(crate) fn retired_lockless(&self) -> u64 {
        self.retired_mirror.load(Ordering::Acquire)
    }

    #[inline]
    pub(crate) fn settled_unfinished(&self, stamp: u64) -> bool {
        self.settled_unfinished.load(Ordering::Acquire) >= stamp
    }

    pub(crate) fn set_usage(&self, usage: Arc<EngineTime>) {
        self.inner.lock().usage = Some(usage);
    }

    pub(crate) fn detach_pages(&self) {
        self.inner.lock().vm_status_ptr = core::ptr::null_mut();
    }

    #[inline]
    pub(crate) fn set_base(&self, base_stamp: u64) {
        let mut g = self.inner.lock();
        if g.head == g.tail && base_stamp > g.next_stamp {
            g.next_stamp = base_stamp;
            g.retired_stamp = base_stamp;
            self.retired_mirror.store(base_stamp, Ordering::Release);
        }
    }

    pub(crate) fn note_fault_hardirq(&self, vm_status: u32) {
        let errno = if vm_status == uapi::drm_aurora_vm_status_code_DRM_AURORA_VM_STATUS_LOST {
            ENODEV.to_errno()
        } else {
            EIO.to_errno()
        };
        self.note_fault_errno_hardirq(vm_status, errno);
    }

    pub(crate) fn note_fault_errno_hardirq(&self, vm_status: u32, errno: i32) {
        let g = self.inner.lock();
        let ptr = g.vm_status_ptr;
        if !ptr.is_null() {
            // SAFETY: `vm_status_ptr` is valid while attached under `SpinLockIrq`, held here; its
            unsafe {
                let _ = core::sync::atomic::AtomicI32::from_ptr(&raw mut (*ptr).error)
                    .compare_exchange(0, errno, Ordering::Release, Ordering::Relaxed);
                core::ptr::write_volatile(&raw mut (*ptr).status, vm_status);
            }
        }
        drop(g);
    }

    #[cfg(CONFIG_KUNIT = "y")]
    pub(crate) fn push(&self, is_compute: bool) -> Result<(Fence, u64)> {
        let mut prep = self.prepare(is_compute)?;
        self.push_full(&mut prep, None, FwTimes::None)
    }

    #[cfg(CONFIG_KUNIT = "y")]
    pub(crate) fn prepare(&self, is_compute: bool) -> Result<StampPrep> {
        self.prepare_with_flags(is_compute, GFP_KERNEL)
    }

    pub(crate) fn prepare_with_flags(
        &self,
        is_compute: bool,
        flags: kernel::alloc::Flags,
    ) -> Result<StampPrep> {
        let fobj =
            self.fence_ctx.new_fence_with_flags(0, AuroraFenceData::new(is_compute), flags)?;
        // SAFETY: `fobj` is a live, initialized fence.
        let ops = unsafe { (*fobj.raw()).ops };
        AURORA_FENCE_OPS.store(ops.cast_mut(), Ordering::Relaxed);
        Ok(StampPrep {
            fence: Some(Fence::from_fence(&fobj)),
            is_compute,
            replays: 0,
            watch: None,
            barriers: 0,
        })
    }

    pub(crate) fn prepare_replay(
        &self, fence: &Fence, is_compute: bool, replays: u8, watch: Option<WatchAccount>,
    ) -> StampPrep {
        StampPrep {
            fence: Some(fence.clone()),
            is_compute,
            replays,
            watch,
            barriers: 0,
        }
    }

    pub(crate) fn push_full(
        &self, prep: &mut StampPrep, timestamps: Option<KBox<TsDropNode>>, fw_times: FwTimes,
    ) -> Result<(Fence, u64)> {
        let fence = prep.fence.take().ok_or(EINVAL)?;
        let is_compute = prep.is_compute;
        let mut g = self.inner.lock();
        if g.head.wrapping_sub(g.tail) >= STAMP_RING_SIZE {
            return Err(ENOSPC);
        }
        g.next_stamp = g.next_stamp.wrapping_add(1);
        let stamp = g.next_stamp;
        if timestamps.is_some() {
            g.host_ts_through = stamp;
        }
        if g.head == g.tail {
            self.progress_ns.store(now_ns(), Ordering::Relaxed);
        }
        let idx = g.head & STAMP_RING_MASK;
        let mut old = core::mem::replace(
            &mut g.ring[idx],
            StampEntry {
                stamp_value: stamp,
                fence: Some(fence.clone()),
                failed: None,
                timestamps,
                is_compute,
                fw_times,
                kick: 0,
                published: PUBLICATIONS.fetch_add(1, Ordering::Relaxed) + 1,
                unstarted_at_restart: false,
                qos: [QosOwner::NONE; 2],
                qos_owners: 0,
                released: false,
                replays: prep.replays,
                ticks: core::ptr::null(),
                watch: prep.watch,
                watch_carried: prep.watch.is_some(),
                firmware_consumer: false,
                producers: [None, None],
                initbm: false,
                long: false,
                traversal: false,
            },
        );
        g.head = g.head.wrapping_add(1);
        if let Some(ts) = old.timestamps.take() {
            g.retired_ts.push(ts);
        }
        drop(g);
        shim::trace_publish(u8::from(is_compute), self.qid, stamp, &fence, prep.barriers);
        Ok((fence, stamp))
    }

    pub(crate) fn rollback(&self, stamp: u64, err: Error) -> bool {
        let (fence, replayed) = {
            let mut g = self.inner.lock();
            if g.head == g.tail || g.next_stamp != stamp {
                return false;
            }
            let idx = g.head.wrapping_sub(1) & STAMP_RING_MASK;
            if g.ring[idx].stamp_value != stamp {
                return false;
            }
            let fence = g.ring[idx].fence.take();
            if let Some(ts) = g.ring[idx].timestamps.take() {
                g.retired_ts.push(ts);
            }
            g.leaves(idx);
            let replayed = g.ring[idx].replays != 0;
            g.head = g.head.wrapping_sub(1);
            g.next_stamp = g.next_stamp.wrapping_sub(1);
            if g.head == g.tail {
                self.progress_ns.store(0, Ordering::Relaxed);
            }
            (fence, replayed)
        };
        if let Some(f) = fence.filter(|_| !replayed) {
            f.set_error(err);
            f.signal();
        }
        true
    }

    pub(crate) fn defer_timestamps(&self, ts: KBox<TsDropNode>) {
        self.inner.lock().retired_ts.push(ts);
    }

    pub(crate) fn drain_retired_timestamps(&self) {
        let drops = self.inner.lock().retired_ts.take_all();
        drop(drops);
    }

    pub(crate) fn pending_fence(&self, stamp: u64) -> Option<Fence> {
        let g = self.inner.lock();
        let mut i = g.tail;
        while i != g.head {
            let e = &g.ring[i & STAMP_RING_MASK];
            if e.stamp_value == stamp {
                return e.fence.clone();
            }
            i = i.wrapping_add(1);
        }
        None
    }

    pub(crate) fn set_kick(&self, stamp: u64, kick: u64) {
        let mut g = self.inner.lock();
        if g.head == g.tail {
            return;
        }
        let idx = g.head.wrapping_sub(1) & STAMP_RING_MASK;
        if g.ring[idx].stamp_value == stamp {
            g.ring[idx].kick = kick;
        }
    }

    pub(crate) fn set_ray(&self, stamp: u64, long: bool, traversal: bool) {
        let mut g = self.inner.lock();
        if g.head == g.tail {
            return;
        }
        let idx = g.head.wrapping_sub(1) & STAMP_RING_MASK;
        if g.ring[idx].stamp_value == stamp {
            g.ring[idx].long = long;
            g.ring[idx].traversal = traversal;
        }
    }

    pub(crate) fn head_long(&self) -> bool {
        let g = self.inner.lock();
        g.head != g.tail && g.ring[g.tail & STAMP_RING_MASK].long
    }

    pub(crate) fn traversal_running(&self) -> bool {
        let g = self.inner.lock();
        if g.held_traversal != 0 {
            return true;
        }
        let mut i = g.tail;
        while i != g.head {
            let e = &g.ring[i & STAMP_RING_MASK];
            if e.traversal && e.failed.is_none() {
                return true;
            }
            i = i.wrapping_add(1);
        }
        false
    }

    pub(crate) fn set_qos(&self, stamp: u64, qos: &Arc<SksmQos>, owners: &[QosOwner]) -> bool {
        let mut g = self.inner.lock();
        if g.head == g.tail || owners.len() > 2 {
            return false;
        }
        let idx = g.head.wrapping_sub(1) & STAMP_RING_MASK;
        if g.ring[idx].stamp_value != stamp {
            return false;
        }
        if g.qos.is_none() {
            g.qos = Some(qos.clone());
        }
        g.ring[idx].qos[..owners.len()].copy_from_slice(owners);
        g.ring[idx].qos_owners = owners.len() as u8;
        true
    }

    pub(crate) fn surviving_kick(&self) -> Option<u64> {
        let g = self.inner.lock();
        let mut i = g.head;
        while i != g.tail {
            i = i.wrapping_sub(1);
            let e = &g.ring[i & STAMP_RING_MASK];
            if e.failed.is_none() && e.unstarted_at_restart && e.kick != 0 {
                return Some(e.kick);
            }
        }
        None
    }

    pub(crate) fn set_replay_worker(&self, worker: *mut core::ffi::c_void) {
        self.inner.lock().worker = worker;
    }

    pub(crate) fn kick_worker(&self) {
        let g = self.inner.lock();
        if !g.worker.is_null() {
            // SAFETY: a set `worker` is its queue's live backlog, cleared under this lock before
            unsafe { shim::backlog_kick_raw(g.worker) };
        }
    }

    pub(crate) fn watch_restart(&self, on: bool) {
        self.inner.lock().watch = on;
    }

    pub(crate) fn note_initbm(&self, stamp: u64, live: &Arc<AtomicU32>) {
        let mut g = self.inner.lock();
        if g.head == g.tail {
            return;
        }
        let idx = g.head.wrapping_sub(1) & STAMP_RING_MASK;
        if g.ring[idx].stamp_value != stamp || g.ring[idx].initbm {
            return;
        }
        if g.initbm_live.is_none() {
            g.initbm_live = Some(live.clone());
        }
        g.ring[idx].initbm = true;
        live.fetch_add(1, Ordering::AcqRel);
    }

    pub(crate) fn set_ticks(&self, stamp: u64, ticks: *const u64) {
        let mut g = self.inner.lock();
        if g.head == g.tail {
            return;
        }
        let idx = g.head.wrapping_sub(1) & STAMP_RING_MASK;
        if g.ring[idx].stamp_value == stamp {
            g.ring[idx].ticks = ticks;
        }
    }

    pub(crate) fn attach_timestamps(
        &self,
        stamp: u64,
        timestamps: Option<KBox<TsDropNode>>,
    ) -> Option<KBox<TsDropNode>> {
        let timestamps = timestamps?;
        let mut g = self.inner.lock();
        let idx = g.head.wrapping_sub(1) & STAMP_RING_MASK;
        if g.head == g.tail || g.ring[idx].stamp_value != stamp {
            return Some(timestamps);
        }
        g.ring[idx].timestamps = Some(timestamps);
        g.host_ts_through = stamp;
        None
    }

    pub(crate) fn kept_since(&self) -> Option<u64> {
        let g = self.inner.lock();
        let mut i = g.tail;
        while i != g.head {
            let e = &g.ring[i & STAMP_RING_MASK];
            if e.unstarted_at_restart && !e.released && e.failed.is_none() {
                return Some(g.kept_at);
            }
            i = i.wrapping_add(1);
        }
        None
    }

    pub(crate) fn restart_set(&self, out: &mut KVec<SetMember>) {
        let g = self.inner.lock();
        let mut i = g.tail;
        while i != g.head {
            let e = &g.ring[i & STAMP_RING_MASK];
            i = i.wrapping_add(1);
            let covered = e.stamp_value <= g.retired_stamp;
            let record = match e.fw_times {
                FwTimes::G17pRender(p) => RestartRecord::Render(g17p_pass(p)),
                FwTimes::G17pCompute(_) if !e.ticks.is_null() => {
                    RestartRecord::Compute(g17p_ticks(e.ticks))
                }
                _ => RestartRecord::None,
            };
            let kept = e.unstarted_at_restart && !e.released;
            let words = match record {
                RestartRecord::Compute(w) => Some(w),
                _ => None,
            };
            let member = SetMember {
                published: e.published,
                stamp: e.stamp_value,
                words,
                group: consumed(
                    restart_group(record, covered, kept, e.failed.is_some(), e.replays),
                    e.firmware_consumer,
                ),
                kept_compute: kept
                    && !covered
                    && e.failed.is_none()
                    && matches!(e.fw_times, FwTimes::G17pCompute(_)),
                released: e.released,
            };
            if out.push_within_capacity(member).is_err() {
                break;
            }
        }
    }

    pub(crate) fn release_kept(&self, through: u64) {
        {
            let mut g = self.inner.lock();
            let mut i = g.tail;
            while i != g.head {
                let e = &mut g.ring[i & STAMP_RING_MASK];
                i = i.wrapping_add(1);
                if e.unstarted_at_restart && e.published <= through {
                    e.released = true;
                }
            }
        }
        self.retire_to(None, shim::timer_counter(), &mut |_, _| {});
    }

    pub(crate) fn take_set(&self, out: &mut KVec<Parked>) {
        let mut g = self.inner.lock();
        while g.tail != g.head {
            let idx = g.tail & STAMP_RING_MASK;
            let Some(fence) = g.ring[idx].fence.take() else {
                g.leaves(idx);
                g.tail = g.tail.wrapping_add(1);
                continue;
            };
            let e = &mut g.ring[idx];
            let parked = Parked {
                stamp: e.stamp_value,
                fence,
                timestamps: e.timestamps.take(),
                replays: e.replays,
                watch: e.watch,
            };
            e.unstarted_at_restart = false;
            e.released = false;
            g.leaves(idx);
            self.settled_unfinished.fetch_max(parked.stamp, Ordering::AcqRel);
            if let Err(back) = out.push_within_capacity(parked) {
                let back = back.0;
                let e = &mut g.ring[idx];
                e.fence = Some(back.fence);
                e.timestamps = back.timestamps;
                e.failed = Some(ENODATA);
                break;
            }
            g.tail = g.tail.wrapping_add(1);
        }
        g.kept_at = 0;
        if g.tail == g.head {
            self.progress_ns.store(0, Ordering::Relaxed);
        }
    }

    pub(crate) fn note_compute_record(&self, kick: u64, start: u64, end: u64) {
        let mut g = self.inner.lock();
        let mut i = g.tail;
        while i != g.head {
            let e = &mut g.ring[i & STAMP_RING_MASK];
            if e.kick & 0xff_ffff_ffff == kick {
                match e.fw_times {
                    FwTimes::M5Compute(_) => e.fw_times = FwTimes::M5Compute([start, end]),
                    FwTimes::G17pCompute(_) => e.fw_times = FwTimes::G17pCompute([start, end]),
                    _ => {}
                }
                return;
            }
            i = i.wrapping_add(1);
        }
        let inner = &mut *g;
        if kick == 0 || start == 0 || end < start {
            return;
        }
        if let Some(late) = inner.late_kicks.iter_mut().find(|k| **k == kick) {
            *late = 0;
            if let Some(usage) = inner.usage.as_ref() {
                usage.charge(true, &[start, end, 0, 0], &mut inner.covered);
            }
        }
    }

    pub(crate) fn awaits_compute_record(&self, hw_stamp: u64) -> bool {
        let g = self.inner.lock();
        let delta = (hw_stamp as u32).wrapping_sub(g.retired_stamp as u32) & 0x00ff_ffff;
        if delta == 0 || delta >= 0x0080_0000 {
            return false;
        }
        let target = g.retired_stamp.wrapping_add(u64::from(delta));
        let mut i = g.tail;
        while i != g.head {
            let e = &g.ring[i & STAMP_RING_MASK];
            if e.stamp_value > target {
                break;
            }
            if e.failed.is_none()
                && matches!(e.fw_times, FwTimes::M5Compute([0, _]) | FwTimes::G17pCompute([0, _]))
            {
                return true;
            }
            i = i.wrapping_add(1);
        }
        false
    }

    pub(crate) fn host_timestamps_pending(&self) -> bool {
        let g = self.inner.lock();
        g.host_ts_through > g.retired_stamp
    }

    pub(crate) fn host_timestamps_writer(&self) -> Option<Fence> {
        let g = self.inner.lock();
        if g.host_ts_through <= g.retired_stamp || g.head == g.tail {
            return None;
        }
        let mut i = g.tail;
        while i != g.head {
            let e = &g.ring[i & STAMP_RING_MASK];
            if e.stamp_value == g.host_ts_through {
                if let Some(f) = e.fence.as_ref() {
                    return Some(f.clone());
                }
                break;
            }
            i = i.wrapping_add(1);
        }
        g.ring[g.head.wrapping_sub(1) & STAMP_RING_MASK]
            .fence
            .clone()
    }

    pub(crate) fn in_flight(&self) -> usize {
        let g = self.inner.lock();
        g.head.wrapping_sub(g.tail)
    }

    pub(crate) fn progress_since(&self) -> Option<u64> {
        let g = self.inner.lock();
        let since = self.progress_ns.load(Ordering::Relaxed);
        (g.head != g.tail && since != 0).then_some(since)
    }

    pub(crate) fn head_published(&self) -> Option<u64> {
        let g = self.inner.lock();
        (g.head != g.tail).then(|| g.ring[g.tail & STAMP_RING_MASK].published)
    }

    pub(crate) fn set_head_watch(&self, account: WatchAccount) {
        let mut g = self.inner.lock();
        if g.head != g.tail {
            let idx = g.tail & STAMP_RING_MASK;
            g.ring[idx].watch = Some(account);
        }
    }

    pub(crate) fn take_head_carry(&self) -> Option<WatchAccount> {
        let mut g = self.inner.lock();
        if g.head == g.tail {
            return None;
        }
        let idx = g.tail & STAMP_RING_MASK;
        let e = &mut g.ring[idx];
        if !core::mem::take(&mut e.watch_carried) {
            return None;
        }
        e.watch
    }

    pub(crate) fn newest_retired(&self) -> (u64, u64) {
        (self.newest_retired.load(Ordering::Relaxed), self.retired_at_ns.load(Ordering::Relaxed))
    }

    pub(crate) fn running_start(&self) -> Option<u64> {
        let g = self.inner.lock();
        let mut i = g.tail;
        while i != g.head {
            let e = &g.ring[i & STAMP_RING_MASK];
            let [start, end] = match e.fw_times {
                FwTimes::G17pRender(p) => g17p_pass(p),
                FwTimes::M5Render(_) => match e.fw_times.words() {
                    Some([start, _, _, end]) => [start, end],
                    None => [0, 0],
                },
                _ => return None,
            };
            if e.failed.is_none() && start != 0 && end == 0 {
                return Some(start);
            }
            i = i.wrapping_add(1);
        }
        None
    }

    pub(crate) fn g17p_front(&self) -> Option<G17pFront> {
        let g = self.inner.lock();
        let mut fresh = false;
        let mut i = g.tail;
        while i != g.head {
            let e = &g.ring[i & STAMP_RING_MASK];
            let FwTimes::G17pRender(p) = e.fw_times else {
                return None;
            };
            i = i.wrapping_add(1);
            if e.failed.is_some() {
                continue;
            }
            fresh = true;
            match g17p_pass(p) {
                [0, 0] => return Some(G17pFront::Unstarted),
                [s, e] if s != 0 && e != 0 => {}
                _ => return Some(G17pFront::Started),
            }
        }
        fresh.then_some(G17pFront::Finished)
    }

    pub(crate) fn mark_g17p_restart(&self, guilty: bool) -> (usize, usize) {
        let mut g = self.inner.lock();
        let (mut failed, mut kept) = (0, 0);
        let mut i = g.tail;
        while i != g.head {
            let e = &mut g.ring[i & STAMP_RING_MASK];
            i = i.wrapping_add(1);
            if e.failed.is_some() {
                continue;
            }
            let keep = match (guilty, e.fw_times) {
                (true, _) => Err(EIO),
                (false, FwTimes::G17pRender(p)) => match g17p_pass(p) {
                    [0, 0] => Ok(true),
                    [s, e] if s != 0 && e != 0 => Ok(false),
                    _ => Err(ECANCELED),
                },
                (false, FwTimes::G17pCompute(_)) if !e.ticks.is_null() => {
                    match restart_group(
                        RestartRecord::Compute(g17p_ticks(e.ticks)),
                        true,
                        true,
                        false,
                        0,
                    ) {
                        ReplayGroup {
                            abandoned: true, ..
                        } => Ok(true),
                        _ => Err(ECANCELED),
                    }
                }
                (false, _) => Err(ECANCELED),
            };
            match keep {
                Ok(true) => {
                    e.unstarted_at_restart = true;
                    e.released = false;
                    kept += 1;
                }
                Ok(false) => {}
                Err(err) => {
                    e.failed = Some(err);
                    failed += 1;
                }
            }
        }
        if kept != 0 {
            g.kept_at = now_ns();
            if !g.worker.is_null() {
                // SAFETY: a set `worker` is its queue's live backlog, cleared under this lock
                unsafe { shim::backlog_kick_raw(g.worker) };
            }
        }
        (failed, kept)
    }

    pub(crate) fn fail_kept_compute(&self, err: Error) {
        {
            let mut g = self.inner.lock();
            let retired = g.retired_stamp;
            let mut i = g.tail;
            while i != g.head {
                let e = &mut g.ring[i & STAMP_RING_MASK];
                i = i.wrapping_add(1);
                if e.unstarted_at_restart
                    && !e.released
                    && e.failed.is_none()
                    && e.stamp_value > retired
                    && matches!(e.fw_times, FwTimes::G17pCompute(_))
                {
                    e.failed = Some(err);
                }
            }
        }
        self.retire_to(None, shim::timer_counter(), &mut |_, _| {});
    }

    pub(crate) fn note_collateral(&self) {
        let newest = self.newest_executed.load(Ordering::Acquire);
        self.collateral.store(newest + 1, Ordering::Release);
    }

    pub(crate) fn collateral_before(&self) -> bool {
        let mark = self.collateral.load(Ordering::Acquire);
        mark != 0 && self.newest_executed.load(Ordering::Acquire) + 1 == mark
    }

    pub(crate) fn note_running(&self, restart: u64) {
        let newest = self.newest_executed.load(Ordering::Acquire);
        self.running_restart.store(restart, Ordering::Relaxed);
        self.running_mark.store(newest + 1, Ordering::Release);
    }

    pub(crate) fn running_before(&self, restart: u64) -> bool {
        let mark = self.running_mark.load(Ordering::Acquire);
        mark != 0
            && self.running_restart.load(Ordering::Relaxed).wrapping_add(1) == restart
            && self.newest_executed.load(Ordering::Acquire) + 1 == mark
    }

    pub(crate) fn vm_failed(&self) -> bool {
        let g = self.inner.lock();
        let ptr = g.vm_status_ptr;
        // SAFETY: `vm_status_ptr` is valid while attached under `SpinLockIrq`, held here.
        !ptr.is_null()
            && unsafe { core::ptr::read_volatile(&raw const (*ptr).status) }
                != uapi::drm_aurora_vm_status_code_DRM_AURORA_VM_STATUS_OK
    }

    pub(crate) fn set_allowance(&self, ms: u32) {
        self.allowance_ms.store(ms, Ordering::Relaxed);
    }

    pub(crate) fn allowance_ms(&self) -> u32 {
        self.allowance_ms.load(Ordering::Relaxed)
    }

    pub(crate) fn note_compute_fault(&self, stamp: u32) {
        let new = (1u64 << 32) | u64::from(stamp);
        let mut old = self.compute_fault.load(Ordering::Acquire);
        while old == 0 || stamp_newer(stamp, old as u32) {
            match self.compute_fault.compare_exchange_weak(
                old,
                new,
                Ordering::AcqRel,
                Ordering::Acquire,
            ) {
                Ok(_) => return,
                Err(seen) => old = seen,
            }
        }
    }

    pub(crate) fn compute_fault(&self) -> Option<u32> {
        let v = self.compute_fault.load(Ordering::Acquire);
        (v != 0).then_some(v as u32)
    }

    pub(crate) fn note_progress(&self, now: u64) {
        let g = self.inner.lock();
        if g.head != g.tail {
            self.progress_ns.store(now, Ordering::Relaxed);
        }
    }

    pub(crate) fn sustained(&self) -> bool {
        self.heavy_run.load(Ordering::Relaxed) >= SIBLING_SUSTAINED_KICKS
    }

    #[cfg(CONFIG_KUNIT)]
    pub(crate) fn front_finished(&self, hw_stamp: u64) -> bool {
        let g = self.inner.lock();
        if g.head == g.tail {
            return false;
        }
        let e = &g.ring[g.tail & STAMP_RING_MASK];
        if e.failed.is_some() || (e.unstarted_at_restart && !e.released && !g.worker.is_null()) {
            return false;
        }
        match e.fw_times {
            FwTimes::M5Compute(_) => {
                let delta = (hw_stamp as u32).wrapping_sub(g.retired_stamp as u32) & 0x00ff_ffff;
                delta != 0
                    && delta < 0x0080_0000
                    && g.retired_stamp.wrapping_add(u64::from(delta)) >= e.stamp_value
            }
            t => t.words().is_some_and(|w| t.finished(&w)),
        }
    }

    pub(crate) fn oldest_pending(&self) -> Option<Fence> {
        let g = self.inner.lock();
        if g.head == g.tail {
            return None;
        }
        g.ring[g.tail & STAMP_RING_MASK].fence.clone()
    }

    pub(crate) fn latest_pending(&self) -> Option<Fence> {
        let g = self.inner.lock();
        if g.head == g.tail {
            return None;
        }
        g.ring[g.head.wrapping_sub(1) & STAMP_RING_MASK]
            .fence
            .clone()
    }

    pub(crate) fn note_firmware_consumer(&self, producer: &Fence) {
        let mut g = self.inner.lock();
        let mut i = g.tail;
        while i != g.head {
            let idx = i & STAMP_RING_MASK;
            if g.ring[idx]
                .fence
                .as_ref()
                .is_some_and(|f| f.raw() == producer.raw())
            {
                g.ring[idx].firmware_consumer = true;
                return;
            }
            i = i.wrapping_add(1);
        }
    }

    pub(crate) fn set_producer(&self, stamp: u64, producer: &Fence) {
        let mut g = self.inner.lock();
        let mut i = g.tail;
        while i != g.head {
            let idx = i & STAMP_RING_MASK;
            if g.ring[idx].stamp_value == stamp {
                let slot = &mut g.ring[idx].producers;
                if slot.iter().flatten().any(|p| p.raw() == producer.raw()) {
                    return;
                }
                for dst in slot.iter_mut() {
                    if dst.is_none() {
                        *dst = Some(producer.clone());
                        return;
                    }
                }
                return;
            }
            i = i.wrapping_add(1);
        }
    }

    pub(crate) fn retire_hardirq(&self, hw_stamp: u64, gpu_ts: u64) -> u32 {
        self.retire_to(Some(hw_stamp), gpu_ts, &mut |_, _| {})
    }

    pub(crate) fn retire_hardirq_with_feed(
        &self, hw_stamp: u64, gpu_ts: u64, mut on_pass: impl FnMut(u64, u64),
    ) -> u32 {
        self.retire_to(Some(hw_stamp), gpu_ts, &mut on_pass)
    }

    pub(crate) fn fail_entry(&self, hw_stamp: u64, err: Error) -> bool {
        {
            let mut g = self.inner.lock();
            let delta = (hw_stamp as u32).wrapping_sub(g.retired_stamp as u32) & 0x00ff_ffff;
            if delta == 0 || delta >= 0x0080_0000 {
                return false;
            }
            let target = g.retired_stamp.wrapping_add(u64::from(delta));
            let mut i = g.tail;
            loop {
                if i == g.head {
                    return false;
                }
                let idx = i & STAMP_RING_MASK;
                if g.ring[idx].stamp_value == target {
                    g.ring[idx].failed = Some(err);
                    break;
                }
                i = i.wrapping_add(1);
            }
        }
        self.retire_to(None, 0, &mut |_, _| {});
        true
    }

    fn retire_to(
        &self, hw_stamp: Option<u64>, gpu_ts: u64, on_pass: &mut dyn FnMut(u64, u64),
    ) -> u32 {
        let mut retired = 0u32;
        let mut newest = 0u64;
        let mut executed = 0u64;
        let retired_hw: u64;
        let trace_on = shim::trace_complete_enabled();
        let mut to_signal: [Option<Fence>; STAMP_RING_SIZE] = [const { None }; STAMP_RING_SIZE];
        let mut to_trace: [(u64, u64, u64); STAMP_RING_SIZE] = [(0, 0, 0); STAMP_RING_SIZE];

        {
            let mut g = self.inner.lock();
            if let Some(hw) = hw_stamp {
                let delta = (hw as u32).wrapping_sub(g.retired_stamp as u32) & 0x00ff_ffff;
                if delta != 0 && delta < 0x0080_0000 {
                    g.retired_stamp = g.retired_stamp.wrapping_add(u64::from(delta));
                }
            }

            while g.tail != g.head {
                let idx = g.tail & STAMP_RING_MASK;
                let stamp = g.ring[idx].stamp_value;
                let e = &g.ring[idx];
                if e.failed.is_none() && stamp > g.retired_stamp {
                    break;
                }
                if e.failed.is_none()
                    && e.unstarted_at_restart
                    && !e.released
                    && !g.worker.is_null()
                {
                    // SAFETY: a set `worker` is its queue's live backlog, cleared under this lock
                    unsafe { shim::backlog_kick_raw(g.worker) };
                    break;
                }
                let mut failed = g.ring[idx].failed.take();
                let fw_times = g.ring[idx].fw_times;
                let words = if failed.is_none() { fw_times.words() } else { None };
                let mut ticks = words.filter(|t| fw_times.valid(t));
                if fw_times.unexecuted(ticks.as_ref())
                    || (failed.is_none() && ticks.is_none() && g.ring[idx].unstarted_at_restart)
                {
                    failed = Some(ENODATA);
                    ticks = None;
                }
                if failed.is_none()
                    && g.ring[idx]
                        .producers
                        .iter()
                        .flatten()
                        .any(|p| shim::fence_error(p.raw()) < 0)
                {
                    failed = Some(ECANCELED);
                    ticks = None;
                }
                if stamp > g.retired_stamp {
                    g.retired_stamp = stamp;
                }
                if failed.is_some() {
                    g.failed_unsettled = stamp;
                } else if g.failed_unsettled != 0 && stamp > g.failed_unsettled {
                    self.settled_unfinished.fetch_max(g.failed_unsettled, Ordering::AcqRel);
                    g.failed_unsettled = 0;
                }
                let is_compute = g.ring[idx].is_compute;
                let run = self.heavy_run.load(Ordering::Relaxed);
                let run = match (is_compute, ticks.as_ref(), words.as_ref()) {
                    (true, Some(t), _) => Some(heavy_run(run, t[0], t[1])),
                    (false, _, Some(t)) if failed.is_none() => {
                        Some(render_heavy_run(run, t[0], t[3]))
                    }
                    _ => None,
                };
                if let Some(run) = run {
                    self.heavy_run.store(run, Ordering::Relaxed);
                }
                let inner = &mut *g;
                if let (Some(t), Some(usage)) = (words.as_ref(), inner.usage.as_ref()) {
                    if failed.is_none() {
                        usage.charge(is_compute, t, &mut inner.covered);
                    }
                }
                if failed.is_none() {
                    let pass = match (is_compute, ticks.as_ref(), words.as_ref()) {
                        (true, Some(t), _) if t[0] != 0 && t[1] > t[0] => Some((t[0], t[1])),
                        (false, _, Some(t)) if t[0] != 0 && t[3] > t[0] => Some((t[0], t[3])),
                        (false, _, Some(t)) if t[2] != 0 && t[3] > t[2] => Some((t[2], t[3])),
                        _ => None,
                    };
                    if let Some((start, end)) = pass {
                        on_pass(start, end);
                    }
                }
                if failed.is_none()
                    && inner.ring[idx].kick != 0
                    && matches!(
                        inner.ring[idx].fw_times,
                        FwTimes::M5Compute([0, _]) | FwTimes::G17pCompute([0, _])
                    )
                {
                    let at = inner.late_next % LATE_KICKS;
                    inner.late_kicks[at] = inner.ring[idx].kick & 0xff_ffff_ffff;
                    inner.late_next = inner.late_next.wrapping_add(1);
                }
                if let Some(ts_node) = g.ring[idx].timestamps.take() {
                    if failed.is_none() {
                        let ts_val = shim::counter_to_ns(gpu_ts, shim::timer_freq());
                        let ns = fw_times.user_ns(words.as_ref(), ts_val);
                        for tw in ts_node.writes.iter() {
                            tw.write_hardirq(ns[tw.which]);
                        }
                    }
                    g.retired_ts.push(ts_node);
                }
                let fence = g.ring[idx].fence.take();
                if let (Some(f), Some(err)) = (fence.as_ref(), failed) {
                    f.set_error(err);
                }
                if trace_on {
                    let (gs, ge) = match (is_compute, words.as_ref()) {
                        (true, Some(t)) => (t[0], t[1]),
                        (false, Some(t)) => (t[0], t[3]),
                        _ => (0, 0),
                    };
                    if let Some(slot) = to_trace.get_mut(retired as usize) {
                        *slot = (stamp, gs, ge);
                    }
                }
                to_signal[retired as usize] = fence;
                newest = newest.max(g.ring[idx].published);
                if failed.is_none() {
                    executed = executed.max(g.ring[idx].published);
                }
                g.ring[idx].unstarted_at_restart = false;
                g.leaves(idx);
                g.tail = g.tail.wrapping_add(1);
                retired += 1;
            }
            if g.held_qos_len != 0 {
                let upto = g.retired_stamp;
                g.complete_held_qos(Some(upto));
            }
            retired_hw = g.retired_stamp;
            if g.held_traversal != 0 && g.held_traversal <= g.retired_stamp {
                g.held_traversal = 0;
            }
            self.retired_mirror.store(g.retired_stamp, Ordering::Release);
            if retired != 0 && g.watch && !g.worker.is_null() {
                // SAFETY: a set `worker` is its queue's live backlog, cleared under this lock
                unsafe { shim::backlog_kick_raw(g.worker) };
            }
            if retired != 0 {
                let now = now_ns();
                let since = if g.head == g.tail { 0 } else { now };
                self.progress_ns.store(since, Ordering::Relaxed);
                self.newest_retired.fetch_max(newest, Ordering::Relaxed);
                self.newest_executed.fetch_max(executed, Ordering::Release);
                self.retired_at_ns.store(now, Ordering::Relaxed);
            }
        }

        if trace_on && retired != 0 {
            let n = retired as usize;
            for (f, &(stamp, gs, ge)) in to_signal.iter().take(n).zip(to_trace.iter().take(n)) {
                shim::trace_complete(self.qid, stamp, retired_hw, gs, ge, f.as_ref());
            }
        }

        shim::signal_draining(&mut to_signal[..retired as usize]);
        retired
    }

    pub(crate) fn abort_all(&self, err: Error) {
        self.abort(err, false);
    }

    pub(crate) fn time_out_all(&self, err: Error) {
        self.abort(err, true);
    }

    pub(crate) fn end_held_traversal(&self) {
        self.inner.lock().held_traversal = 0;
    }

    fn abort(&self, err: Error, hold_qos: bool) {
        let mut count = 0usize;
        let mut to_signal: [Option<Fence>; STAMP_RING_SIZE] = [const { None }; STAMP_RING_SIZE];
        {
            let mut g = self.inner.lock();
            while g.tail != g.head {
                let idx = g.tail & STAMP_RING_MASK;
                if let Some(ts_node) = g.ring[idx].timestamps.take() {
                    g.retired_ts.push(ts_node);
                }
                if hold_qos && g.ring[idx].traversal && g.ring[idx].failed.is_none() {
                    g.held_traversal = g.held_traversal.max(g.ring[idx].stamp_value);
                }
                let e = g.ring[idx].failed.take().unwrap_or(err);
                self.settled_unfinished.fetch_max(g.ring[idx].stamp_value, Ordering::AcqRel);
                if let Some(f) = g.ring[idx].fence.take() {
                    f.set_error(e);
                    to_signal[count] = Some(f);
                }
                if hold_qos {
                    g.hold_qos(idx);
                }
                g.leaves(idx);
                g.tail = g.tail.wrapping_add(1);
                count += 1;
            }
            self.progress_ns.store(0, Ordering::Relaxed);
        }
        for f in to_signal[..count].iter_mut() {
            if let Some(fence) = f.take() {
                fence.signal();
            }
        }
    }
}
