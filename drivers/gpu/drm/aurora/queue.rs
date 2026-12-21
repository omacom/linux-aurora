// SPDX-License-Identifier: GPL-2.0-only

//! Per-queue submission runtime with zero cross-queue locking, transactional
//! pre-commit refusal, shared-memory ring ingestion, syncobj wait/signal
//! management, and direct Classic 27.2 / SKSM hardware dispatch.

use core::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering};
use kernel::alloc::kvec::{InsertError, PushError};
use kernel::bindings;
use kernel::device::{Bound, Device};
use kernel::dma_fence::{Fence, FenceChain, RawDmaFence};
use kernel::drm::gem::{BaseObject, IntoGEMObject};
use kernel::drm::syncobj::SyncObj;
use kernel::prelude::*;
use kernel::sync::aref::ARef;
use kernel::sync::{new_mutex, Arc, Mutex};
use kernel::time::{delay::fsleep, Delta, Instant, Monotonic};
use kernel::uapi;

use crate::abi::{put_u32, put_u64};
use crate::admission::Ticket;
use crate::chip::{ChipSpec, DEFAULT_RING_BYTES, MAX_RING_BYTES, MIN_RING_BYTES, PAGE_SIZE};
use crate::cmd::{
    self, ClassicGeometry, ClassicPassRefs, ClassicRenderRefs, ComputeEncodeParams, SksmComputeArgs,
    SksmPolicy, SksmRenderArgs, SKSM_G17P_COMPUTE_BLOCKS, SKSM_G17P_RENDER_BLOCKS,
    SKSM_ITEM_RING_ENTRIES, SKSM_PB_FIRST_SCENE, SKSM_PB_SCENES,
};
use crate::driver::AuroraDrmDevice;
use crate::fence::{
    self, EngineTime, FwSource, FwTimes, Parked, ReplayDecision, SetMember, StampPrep, StampSlot,
    TimestampWrite, TsDropNode,
};
use crate::file::{AuroraFile, FileQuota, QuotaClaim, QuotaKind};
use crate::fw::{
    ClassicClaim, ClassicCompPipe, Firmware, FwObj, KickGateGuard, MeshAdmission, PooledGraph,
    RingRoom, SubmitRing, CL_FW_STAMP_OFF, CL_NOTIFIER_OFF, CL_QINFO_OFF, CL_QSTATE_OFF,
    CL_RING_OFF, CL_R_FS_FW_STAMP_OFF, CL_R_FS_NOTIFIER_OFF, CL_R_FS_QINFO_OFF, CL_R_FS_QSTATE_OFF,
    CL_R_FS_RING_OFF, CL_R_FS_USER_STAMP_OFF, CL_R_TA_FW_STAMP_OFF, CL_R_TA_NOTIFIER_OFF,
    CL_R_TA_QINFO_OFF, CL_R_TA_QSTATE_OFF, CL_R_TA_RING_OFF, CL_R_TA_USER_STAMP_OFF,
    CL_R_THRESHOLD_OFF, CL_R_WORK_SLOT_STRIDE, CL_THRESHOLD_OFF, CL_USER_STAMP_OFF, CL_WORK_SLOTS,
    CL_WORK_SLOT_STRIDE, SKSM_GRAPH_IDLE_SHRINK,
};
use crate::gem::{self, AuroraBo};
use crate::qos::QosOwner;
use crate::resources::{self, M5Policy, PoolGeometry, DEFAULT_POOL_BLOCKS};
use crate::ring::{self, DecodedCmd};
use crate::shim::{self, PinnedPages};
use crate::target::{
    target_arena_end, target_arena_start, tvb, GrownObj, SksmTargetLayout, SksmTargets,
    TpcGeometry, DEFAULT_RECORD_STRIDE,
};
use crate::template;
use crate::vm::{
    ClassicRenderLock, QueueAttach, Vm, WnLease, CLASSIC_RENDER_SLOTS, CLASSIC_TILEMAP_BYTES,
    CLASSIC_TPC_BYTES, M5_CANONICAL_RESV_END,
};

const MAX_IN_SYNCS: usize = 2048;
const MAX_OUT_SYNCS: usize = 2048;
const KICK_BATCH: usize = 32;
pub(crate) const FW_WAITS: usize = 8;
const DEP_COMPLETION: u64 = 1;
const DEP_TILING_BARRIER: u64 = 2;
pub(crate) fn fw_wait_merge(have: &mut [Option<FwSource>], src: FwSource) -> Option<(usize, bool)> {
    if let Some(i) = have.iter().position(|h| h.is_some_and(|h| h.qid == src.qid)) {
        let later = have[i].is_some_and(|h| src.ts > h.ts);
        if later { have[i] = Some(src); }
        return Some((i, later));
    }
    let i = have.iter().position(Option::is_none)?;
    have[i] = Some(src);
    Some((i, true))
}

fn sksm_compute_watch(qid: u32, is_m5: bool, ctx: &Arc<SksmContext>) -> crate::fw::ProgressWatch {
    crate::fw::ProgressWatch {
        timeout_ms: 0, tiling_stamp_cpu: 0, unit: qid,
        sksm: Some(crate::fw::SksmWatch { render: false, kill_ctx: is_m5.then(|| ctx.clone()) }),
    }
}

fn sksm_render_watch(graph: &SksmRenderGraph) -> crate::fw::ProgressWatch {
    crate::fw::ProgressWatch {
        timeout_ms: 0,
        tiling_stamp_cpu: if graph.is_m5 {
            graph.ta_support.cpu as usize + SKSM_SUPPORT_STAMP_OFF
        } else { 0 },
        unit: graph.fs_qid,
        sksm: Some(crate::fw::SksmWatch { render: true, kill_ctx: None }),
    }
}

pub(crate) struct FwWaits {
    srcs: [Option<FwSource>; FW_WAITS],
    fences: [Option<Fence>; FW_WAITS],
    taken: [u8; 2],
    generation: u64,
    adopted: bool,
    has_host_ts: bool,
}

impl FwWaits {
    pub(crate) fn new() -> Self {
        Self {
            srcs: [None; FW_WAITS], fences: [const { None }; FW_WAITS], taken: [0; 2],
            generation: 0, adopted: false, has_host_ts: false,
        }
    }
    pub(crate) fn has_host_ts(&self) -> bool { self.has_host_ts }
    pub(crate) fn first_host_ts_fence(&self) -> Option<Fence> {
        for (src, fence) in self.srcs.iter().zip(self.fences.iter()) {
            if let (Some(s), Some(f)) = (*src, fence.as_ref()) {
                if s.has_host_ts && !shim::fence_is_signaled(f.raw()) { return Some(f.clone()); }
            }
        }
        None
    }
    pub(crate) fn adopt(&mut self, f: &Fence, vm: u32, no_query_access: bool) -> bool {
        let mut leaves: [Option<Fence>; FW_WAITS] = [const { None }; FW_WAITS];
        let Some(n) = shim::fence_leaves(f, &mut leaves) else { return false; };
        let mut srcs = [None; FW_WAITS];
        for (src, leaf) in srcs.iter_mut().zip(leaves[..n].iter().flatten()) {
            // SAFETY: `leaf` holds a reference.
            match unsafe { fence::fw_source(leaf.raw()) } {
                Some(s) if s.vm == vm && (!s.has_host_ts || no_query_access) => *src = Some(s),
                _ => return false,
            }
        }
        let mut have = self.srcs;
        if srcs[..n].iter().flatten().any(|&s| fw_wait_merge(&mut have, s).is_none()) {
            return false;
        }
        for (src, leaf) in srcs[..n].iter().flatten().zip(leaves[..n].iter_mut()) {
            if let Some((i, true)) = fw_wait_merge(&mut self.srcs, *src) {
                self.fences[i] = leaf.take();
                self.adopted = true;
            }
        }
        self.has_host_ts = self.srcs.iter().flatten().any(|s| s.has_host_ts);
        true
    }
    pub(crate) fn settled(&mut self, compute: bool, channel: usize, rgen: u64) -> bool {
        if !self.adopted { return true; }
        if self.generation != rgen { self.generation = rgen; self.taken = [0; 2]; }
        if self.taken[usize::from(!compute)] & (1 << channel) != 0 {
            if self.has_host_ts {
                let mut any_host_ts = false;
                for (src, f) in self.srcs.iter_mut().zip(self.fences.iter_mut()) {
                    let (Some(s), Some(fence)) = (*src, f.as_ref()) else { continue; };
                    if shim::fence_is_signaled(fence.raw()) {
                        if shim::fence_error(fence.raw()) < 0 {
                            any_host_ts |= s.has_host_ts;
                        } else {
                            *src = None;
                            *f = None;
                        }
                    } else { any_host_ts |= s.has_host_ts; }
                }
                self.has_host_ts = any_host_ts;
            }
            return true;
        }
        let mut settled = true;
        let mut any_host_ts = false;
        for (src, f) in self.srcs.iter_mut().zip(self.fences.iter_mut()) {
            let (Some(s), Some(fence)) = (*src, f.as_ref()) else { continue; };
            let signalled = shim::fence_is_signaled(fence.raw());
            if signalled && shim::fence_error(fence.raw()) < 0 {
                any_host_ts |= s.has_host_ts;
                settled = false;
                continue;
            }
            match fw_settle(signalled, s.gen, rgen) {
                FwSettle::Drop => {
                    *src = None;
                    *f = None;
                }
                FwSettle::Firmware => { any_host_ts |= s.has_host_ts; }
                FwSettle::Host => { any_host_ts |= s.has_host_ts; settled = false; }
            }
        }
        self.has_host_ts = any_host_ts;
        settled
    }
    pub(crate) fn take(
        &mut self, compute: bool, channel: usize, deps: &mut [(u32, u64, u64)],
    ) -> usize { self.take_for_qid(compute, channel, None, deps) }
    pub(crate) fn take_for_qid(
        &mut self, compute: bool, channel: usize, own_qid: Option<u32>,
        deps: &mut [(u32, u64, u64)],
    ) -> usize {
        if !self.adopted { return 0; }
        let taken = &mut self.taken[usize::from(!compute)];
        let bit = 1 << channel;
        if *taken & bit != 0 { return 0; }
        *taken |= bit;
        let mut n = 0;
        for s in self.srcs.iter().flatten() {
            if compute && own_qid.is_some_and(|q| !s.render && s.qid == q) { continue; }
            let Some(dep) = deps.get_mut(n) else { break; };
            let class = if !compute && s.render { DEP_TILING_BARRIER } else { DEP_COMPLETION };
            *dep = (s.qid, s.ts, class);
            n += 1;
        }
        n
    }
    pub(crate) fn has_pending(&self) -> bool {
        self.adopted && self.srcs.iter().any(Option::is_some)
    }
    pub(crate) fn live_foreign_count(&self, own_qid: Option<u32>) -> usize {
        if !self.adopted { return 0; }
        self.srcs.iter().flatten().filter(|s| own_qid.is_none_or(|q| s.render || s.qid != q))
            .count()
    }
    #[cfg(CONFIG_KUNIT = "y")]
    pub(crate) fn live_count(&self) -> usize { self.live_foreign_count(None) }
    pub(crate) fn first_foreign_fence(&self, own_qid: Option<u32>) -> Option<Fence> {
        if !self.adopted { return None; }
        self.srcs.iter().zip(self.fences.iter()).find_map(|(src, f)| {
                let s = (*src)?;
                if own_qid.is_none_or(|q| s.render || s.qid != q) { f.clone() } else { None }
            })
    }
    pub(crate) fn own_fence(&self, own_qid: u32) -> Option<Fence> {
        if !self.adopted { return None; }
        self.srcs.iter().zip(self.fences.iter()).find_map(|(src, f)| {
                let s = (*src)?;
                (!s.render && s.qid == own_qid).then(|| f.clone()).flatten()
            })
    }
    pub(crate) fn untaken(&self) -> bool {
        self.adopted && self.taken == [0; 2] && self.fences.iter().any(Option::is_some)
    }
    fn primary_pending(&self, rgen: u64) -> bool {
        self.adopted && (self.generation != rgen || self.taken[0] & 1 == 0)
            && self.srcs.iter().any(Option::is_some)
    }
    fn drain_into(&mut self, waits: &mut KVec<Fence>) -> Result {
        if !self.adopted { return Ok(()); }
        let count = self.fences.iter().flatten().count();
        waits.reserve(count, GFP_NOWAIT)?;
        for f in self.fences.iter_mut() {
            if let Some(f) = f.take() { let _ = waits.push_within_capacity(f); }
        }
        self.srcs = [None; FW_WAITS];
        self.taken = [0; 2];
        self.adopted = false;
        self.has_host_ts = false;
        Ok(())
    }
}

pub(crate) const FOREIGN_TS_MAX: usize = 3;

pub(crate) struct ForeignTsWriters {
    fences: [Option<Fence>; FOREIGN_TS_MAX],
}

impl ForeignTsWriters {
    pub(crate) const fn new() -> Self {
        Self { fences: [const { None }; FOREIGN_TS_MAX] }
    }
    fn prune(&mut self) {
        for slot in self.fences.iter_mut() {
            if slot.as_ref().is_some_and(|f| shim::fence_is_signaled(f.raw())) {
                *slot = None;
            }
        }
    }
    pub(crate) fn can_record(&mut self, fw_waits: &FwWaits) -> bool {
        self.prune();
        if !fw_waits.has_host_ts() { return true; }
        let mut ctxs = [0u64; FOREIGN_TS_MAX];
        let mut n = 0usize;
        for f in self.fences.iter().flatten() {
            let (ctx, _) = shim::fence_context_seqno(f.raw());
            ctxs[n] = ctx;
            n += 1;
        }
        for (src, fence) in fw_waits.srcs.iter().zip(fw_waits.fences.iter()) {
            let (Some(s), Some(f)) = (*src, fence.as_ref()) else { continue; };
            if !s.has_host_ts || shim::fence_is_signaled(f.raw()) { continue; }
            let (ctx, _) = shim::fence_context_seqno(f.raw());
            if ctxs[..n].contains(&ctx) { continue; }
            if n >= FOREIGN_TS_MAX { return false; }
            ctxs[n] = ctx;
            n += 1;
        }
        true
    }
    fn insert(&mut self, f: &Fence) {
        if shim::fence_is_signaled(f.raw()) { return; }
        let (ctx, seqno) = shim::fence_context_seqno(f.raw());
        let mut empty: Option<usize> = None;
        for (idx, slot) in self.fences.iter_mut().enumerate() {
            match slot {
                Some(existing) => {
                    let (ectx, eseq) = shim::fence_context_seqno(existing.raw());
                    if ectx == ctx {
                        if (seqno.wrapping_sub(eseq) as i64) > 0 {
                            *existing = f.clone();
                        }
                        return;
                    }
                }
                None if empty.is_none() => empty = Some(idx),
                None => {}
            }
        }
        if let Some(idx) = empty { self.fences[idx] = Some(f.clone()); }
    }
    pub(crate) fn record(&mut self, fw_waits: &FwWaits) {
        if !fw_waits.has_host_ts() { return; }
        self.prune();
        for (src, fence) in fw_waits.srcs.iter().zip(fw_waits.fences.iter()) {
            if let (Some(s), Some(f)) = (*src, fence.as_ref()) {
                if s.has_host_ts { self.insert(f); }
            }
        }
    }
    pub(crate) fn first_pending(&mut self) -> Option<Fence> {
        self.prune();
        self.fences.iter().flatten().next().cloned()
    }
    pub(crate) fn snapshot_pending(&mut self) -> [Option<Fence>; FOREIGN_TS_MAX] {
        self.prune();
        core::array::from_fn(|i| self.fences[i].clone())
    }
    #[cfg(CONFIG_KUNIT)]
    pub(crate) fn has_pending(&mut self) -> bool {
        self.prune();
        self.fences.iter().any(Option::is_some)
    }
}

pub(crate) fn deferred_no_query_access(kick_no_query_access: bool, cmds: &[DecodedCmd]) -> bool {
    kick_no_query_access && cmds.iter().all(|c| {
            u32::from(c.pkt_type) != uapi::drm_aurora_pkt_type_DRM_AURORA_PKT_COMPUTE
                || (c.compute.compute_flags
                    & uapi::drm_aurora_compute_flags_DRM_AURORA_COMPUTE_NO_QUERY_ACCESS) != 0
        })
}

pub(crate) fn publication_waits(
    f: &Fence, vm: u32, no_query_access: bool, out: &mut KVec<Fence>,
) -> Result<bool> {
    let mut leaves: [Option<Fence>; FW_WAITS] = [const { None }; FW_WAITS];
    let Some(n) = shim::fence_leaves(f, &mut leaves) else { return Ok(false); };
    let mut published: [Option<Fence>; FW_WAITS] = [const { None }; FW_WAITS];
    for (p, leaf) in published.iter_mut().zip(leaves[..n].iter().flatten()) {
        // SAFETY: `leaf` holds a reference.
        if unsafe { fence::fw_source(leaf.raw()) }
            .is_some_and(|s| s.vm == vm && (!s.has_host_ts || no_query_access)) {
            continue;
        }
        match shim::out_published(leaf, vm) { Some(r) => *p = Some(r), None => return Ok(false), }
    }
    if published.iter().all(Option::is_none) { return Ok(false); }
    let count = published.iter().flatten().count();
    out.reserve(count, GFP_NOWAIT)?;
    for p in published.into_iter().flatten() { let _ = out.push_within_capacity(p); }
    Ok(true)
}

#[cfg(CONFIG_KUNIT = "y")]
#[allow(clippy::too_many_arguments)]
pub(crate) fn settle_inputs(
    inputs: &mut KVec<Fence>, waits: &mut KVec<Fence>, failed: &mut bool, carries: bool,
    no_query_access: bool, fw_waits: &mut FwWaits, vm: u32, rgen: u64,
) -> Result {
    settle_inputs_max(
        inputs, waits, failed, if carries { FW_WAITS } else { 0 }, None, no_query_access, fw_waits,
        vm, rgen,
    )
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn settle_inputs_max(
    inputs: &mut KVec<Fence>, waits: &mut KVec<Fence>, failed: &mut bool, max_waits: usize,
    own_qid: Option<u32>, no_query_access: bool, fw_waits: &mut FwWaits, vm: u32, rgen: u64,
) -> Result {
    inputs.retain(|f| {
        let signalled = shim::fence_is_signaled(f.raw());
        *failed |= signalled && shim::fence_error(f.raw()) < 0;
        !signalled
    });
    if inputs.is_empty() { return Ok(()); }
    if max_waits > 0 {
        let before = waits.len();
        for f in inputs.iter() { publication_waits(f, vm, no_query_access, waits)?; }
        if waits.len() > before { return Ok(()); }
        let mut taken = true;
        for f in inputs.iter() { taken &= fw_waits.adopt(f, vm, no_query_access); }
        if taken && fw_waits.settled(true, 0, rgen)
            && fw_waits.live_foreign_count(own_qid) <= max_waits {
            return Ok(());
        }
        let mut back = KVec::new();
        fw_waits.drain_into(&mut back)?;
    }
    waits.reserve(inputs.len(), GFP_NOWAIT)?;
    for f in inputs.drain_all() { let _ = waits.push_within_capacity(f); }
    Ok(())
}

pub(crate) const fn g17p_fw_wait_representable(
    live_foreign: usize, has_local_render_producer: bool,
) -> bool { live_foreign == 0 || (live_foreign == 1 && !has_local_render_producer) }
pub(crate) const fn prepare_on_worker(ready: bool, from_kick: bool) -> bool { !ready && from_kick }
pub(crate) fn g17p_render_power_waits(
    registered: Option<u8>, prio: u8, release_pending: bool,
) -> bool { registered != Some(prio) || release_pending }
pub(crate) fn first_unsignalled(fences: &[Option<Fence>]) -> Option<Fence> {
    fences.iter().flatten().find(|f| !shim::fence_is_signaled(f.raw())).cloned()
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub(crate) enum FwSettle {
    Drop,
    Firmware,
    Host,
}

pub(crate) const fn fw_settle(signalled: bool, src_gen: u64, rgen: u64) -> FwSettle {
    if signalled {
        FwSettle::Drop
    } else if src_gen == rgen { FwSettle::Firmware } else { FwSettle::Host }
}

const SKSM_COMP_WINDOW: usize = 64;
const SKSM_COMP_DESC_SLOTS: usize = SKSM_COMP_WINDOW;
const SKSM_COMP_REC_SLOTS: usize = 64;
const SKSM_COMP_DESC_STRIDE: usize = 0x4000;
const SKSM_COMP_REC_STRIDE: usize = 0x2000;
pub(crate) const SKSM_COMP_PRED_OFF: usize = 0x400;
pub(crate) const SKSM_COMP_ANN_OFF: usize = 0x800;
pub(crate) const SKSM_QUEUE_CONFIG_BYTES: usize = 0xc0;
pub(crate) const SKSM_COMP_CFG_STRIDE: usize = 0x1000;
pub(crate) const SKSM_COMP_CFG_BYTES: usize = SKSM_COMP_REC_SLOTS * SKSM_COMP_CFG_STRIDE;
const _: () = assert!(
    SKSM_QUEUE_CONFIG_BYTES <= SKSM_COMP_CFG_STRIDE && SKSM_QUEUE_CONFIG_BYTES <= SKSM_COMP_PRED_OFF
    && SKSM_COMP_CFG_BYTES % crate::chip::PAGE_SIZE == 0
);

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub(crate) enum CompCfgAt {
    Cached(usize),
    Records(usize),
}

pub(crate) const fn sksm_comp_cfg_at(is_m5: bool, rslot: usize) -> CompCfgAt {
    if is_m5 {
        CompCfgAt::Cached(rslot * SKSM_COMP_CFG_STRIDE)
    } else { CompCfgAt::Records(rslot * SKSM_COMP_REC_STRIDE) }
}

const COMPUTE_CHANNELS_MAX: usize = 3;
const RENDER_PAIRS_MAX: usize = 2;
const OUT_LEAVES: usize = COMPUTE_CHANNELS_MAX + RENDER_PAIRS_MAX + FOREIGN_TS_MAX;
const _: () = assert!(OUT_LEAVES == 8);
const SIBLING_MIN_IN_FLIGHT: usize = 2;
const SIBLING_HEADROOM_BACKOFF_NS: u64 = 10_000_000;
pub(crate) fn compute_kick_count(is_m5: bool, shared: u64, local: u64) -> u32 {
    (if is_m5 { shared } else { local }) as u32
}

pub(crate) fn pick_compute_channel(
    cmd: &DecodedCmd, primary_pending: bool, sustained: bool, chans: &[(usize, u64)],
    from_kick: bool, can_add: bool,
) -> Option<usize> {
    let cost = cmd.compute.compute_flags & ring::COST_MASK;
    let fans_out = cmd.compute.prior_compute == 0 && !primary_pending
        && compute_spread(cost, sustained);
    compute_channel(fans_out, chans, from_kick && can_add)
}

pub(crate) fn compute_spread(cost: u32, sustained: bool) -> bool {
    match cost {
        ring::COST_LIGHT => false,
        ring::COST_HEAVY => true,
        _ => sustained,
    }
}

pub(crate) fn compute_channel(
    fans_out: bool, chans: &[(usize, u64)], can_add: bool,
) -> Option<usize> {
    if !fans_out || chans.first().is_none_or(|c| c.0 == 0) { return Some(0); }
    if chans.iter().map(|c| c.0).sum::<usize>() < SIBLING_MIN_IN_FLIGHT { return Some(0); }
    if can_add && chans.iter().all(|c| c.0 > 0) { return None; }
    chans.iter().enumerate().min_by_key(|&(i, c)| (c.0, c.1, i)).map(|(i, _)| i)
}

#[cfg(CONFIG_KUNIT)]
pub(crate) const fn sksm_graph_from_worker(
    classic: bool, has_graph: bool, from_kick: bool,
) -> bool { !classic && !has_graph && from_kick }
#[cfg(CONFIG_KUNIT)]
pub(crate) const fn sksm_render_claim_at_kick(
    classic: bool, has_graph: bool, has_claim: bool,
) -> bool { !classic && !has_graph && !has_claim }
pub(crate) fn render_cluster_affinity(pair: usize, clusters: u32) -> u32 {
    (pair as u32) % clusters.max(1)
}

pub(crate) const fn render_depth(is_m5: bool, pairs: usize) -> usize {
    if pairs > 1 { 32 } else { sksm_render_slots(is_m5) }
}

pub(crate) fn cross_pair_prior(cmd: &DecodedCmd, exact: bool) -> Option<u64> {
    let r = &cmd.render;
    let back = match (r.ta_prior_render, r.frag_prior_render) {
        (0, 0) => return Some(0),
        (a, 0) | (0, a) => a,
        (a, b) => a.min(b),
    };
    (exact && back > 1 && back < cmd.rseq).then(|| cmd.rseq - back)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct M5SamePairOrder {
    pub(crate) ta_wait_ts: Option<u64>,
    pub(crate) skip_same_pair_hazard_ta: bool,
    pub(crate) fs_parent_class: u64,
    pub(crate) fs_aux_control: u64,
}

pub(crate) fn same_pair_log_through(
    log: &RenderLog, rseq: u64, prior: u64, pair: usize,
) -> Through {
    if prior > 1 && prior < rseq { log.through(rseq - prior, pair) } else { Through::Newest }
}

#[allow(clippy::too_many_arguments)]
// M5 TA-over-3D hazard: dependent passes must gate TA on prior 3D (class 2) even on same pair.
pub(crate) fn m5_same_pair_order(
    ordinal: u64, prev_ts: u64, prev_in_flight: bool, ta_prior_render: u64, frag_prior_render: u64,
    same_pair_hazard: bool, ta_log_through: Through, frag_log_through: Through,
) -> M5SamePairOrder {
    if ordinal == 0 || prev_ts == 0 {
        return M5SamePairOrder {
            ta_wait_ts: None, skip_same_pair_hazard_ta: false, fs_parent_class: 3,
            fs_aux_control: 3,
        };
    }
    let ta_wait_ts = match ta_prior_render {
        0 => None,
        1 => Some(prev_ts),
        _ => match ta_log_through {
            Through::Nothing => None, Through::At(m) => Some(prev_ts.min(m.kick)),
            Through::Newest => Some(prev_ts),
        },
    };
    let frag_dep = same_pair_hazard || ta_wait_ts == Some(prev_ts) || match frag_prior_render {
            0 => false,
            1 => true,
            _ => match frag_log_through {
                Through::Nothing => false, Through::Newest => true,
                Through::At(m) => m.kick >= prev_ts || prev_in_flight,
            },
        };

    let (fs_parent_class, fs_aux_control) = if frag_dep { (1, 0) } else { (3, 3) };
    M5SamePairOrder { ta_wait_ts, skip_same_pair_hazard_ta: true, fs_parent_class, fs_aux_control }
}

fn uncovered(ord: u64, after: u64) -> bool { ord == 0 || ord > after }
fn render_covered(cmd: &ring::DecodedCmd) -> bool {
    cmd.render.ta_prior_render != 0 || cmd.render.frag_prior_render != 0
}

fn render_prefix_target(cmd: &DecodedCmd) -> u64 {
    let r = &cmd.render;
    let back = match (r.ta_prior_render, r.frag_prior_render) {
        (0, 0) => return 0,
        (a, 0) | (0, a) => a,
        (a, b) => a.min(b),
    };
    cmd.rseq.saturating_sub(back)
}

fn renders_independent(cmds: &[DecodedCmd], i: usize, j: usize) -> bool {
    let (a, b) = (&cmds[i], &cmds[j]);
    if render_prefix_target(b) >= a.rseq { return false; }
    let fa = Footprint::of(a);
    let fb = Footprint::of(b);
    if render_covered(b) {
        match (fa.as_ref(), fb.as_ref()) {
            (Some(fa), Some(fb)) if !fa.overlaps(fb) => {}
            _ => return false,
        }
    } else if let (Some(fa), Some(fb)) = (fa.as_ref(), fb.as_ref()) {
        if fa.overlaps(fb) { return false; }
    }
    let (ta_c, frag_c) = ring::render_compute_targets(b);
    if let Some(comp_t) = ta_c.max(frag_c) {
        let compute_dep = cmds[i + 1..j].iter().any(|c| {
            c.cseq <= comp_t && ring::render_target(c).is_some_and(|t| t >= a.rseq)
        });
        if compute_dep { return false; }
    }
    true
}

pub(crate) fn independent_render_burst(cmds: &[DecodedCmd], ci: usize) -> bool {
    let render_ty = uapi::drm_aurora_pkt_type_DRM_AURORA_PKT_RENDER as u16;
    if cmds.get(ci).is_none_or(|c| c.pkt_type != render_ty) { return false; }
    for (other, c) in cmds.iter().enumerate() {
        if other == ci || c.pkt_type != render_ty { continue; }
        let (i, j) = if other < ci { (other, ci) } else { (ci, other) };
        if renders_independent(cmds, i, j) { return true; }
    }
    false
}

fn promote_frag_compute_to_ta(is_m5: bool, pairs: usize, other_busy: bool) -> bool {
    is_m5 && pairs > 1 && other_busy
}

const RENDER_SIBLING_BACKLOG: usize = 1;
pub(crate) fn render_pair(
    pairs: &[(usize, u64, bool)], depth: usize, join: Option<usize>, spread: bool,
) -> usize {
    if let Some(p) = join.filter(|&p| p < pairs.len()) {
        if pairs[p].0 < depth { return p; }
        return pairs.iter().enumerate().filter(|&(i, q)| i != p && q.0 < depth)
            .min_by_key(|&(i, q)| (q.0, u64::MAX - q.1, i)).map_or(p, |(i, _)| i);
    }
    if spread && pairs.len() > 1 {
        return pairs.iter().enumerate().min_by_key(|&(i, p)| (p.0, p.1, i)).map_or(0, |(i, _)| i);
    }
    let busy = || { pairs.iter().enumerate().filter(|(_, p)| p.0 != 0 && p.0 < depth) };
    if pairs.len() > 1 {
        if pairs.iter().any(|p| p.2) {
            if let Some((i, p)) = busy().min_by_key(|&(i, p)| (p.0, u64::MAX - p.1, i)) {
                if p.0 <= RENDER_SIBLING_BACKLOG { return i; }
            }
        } else if let Some((i, _)) = busy().max_by_key(|&(i, p)| (p.0, p.1, i)) { return i; }
    }
    if let Some((i, _)) = pairs.iter().enumerate().filter(|(_, p)| p.0 == 0)
        .max_by_key(|&(i, p)| (p.1, usize::MAX - i)) {
        return i;
    }
    pairs.iter().enumerate().min_by_key(|&(i, p)| (p.0, u64::MAX - p.1, i)).map_or(0, |(i, _)| i)
}

#[derive(Clone, Copy)]
pub(crate) struct Footprint {
    ranges: ring::Attachments,
    whole: bool,
}

impl Footprint {
    pub(crate) fn of(cmd: &ring::DecodedCmd) -> Option<Self> {
        (cmd.attachments.count != 0).then_some(Self {
            ranges: cmd.attachments,
            whole: cmd.render.render_flags
                & uapi::drm_aurora_render_flags_DRM_AURORA_RENDER_WHOLE_ATTACHMENTS != 0,
        })
    }
    pub(crate) fn overlaps(&self, other: &Self) -> bool {
        let mine = &self.ranges.ranges[..self.ranges.count];
        let theirs = &other.ranges.ranges[..other.ranges.count];
        mine.iter().any(|a| theirs.iter().any(|b| a.0 < b.1 && b.0 < a.1))
    }
}

#[derive(Clone, Copy)]
pub(crate) struct LiveRender {
    pub(crate) stamp: u64,
    pub(crate) seq: u64,
    pub(crate) ord: u64,
    pub(crate) fs_kick: (u32, u64),
    pub(crate) footprint: Footprint,
}

fn prior_fragment(
    live: &[Option<LiveRender>], footprint: &Footprint, retired: u64, stamp: u64, single_pair: bool,
) -> Option<(u32, u64)> {
    for prev in (retired.saturating_add(1)..stamp).rev().take(live.len()) {
        if let Some(entry) = &live[prev as usize % live.len()] {
            if single_pair && footprint.whole && entry.footprint.whole { continue; }
            if entry.stamp == prev && footprint.overlaps(&entry.footprint) {
                return Some(entry.fs_kick);
            }
        }
    }
    None
}

pub(crate) fn render_join<'a>(
    footprint: &Footprint, live: impl IntoIterator<Item = (usize, u64, &'a Footprint)>,
) -> Option<usize> {
    let mut newest: [Option<u64>; RENDER_PAIRS_MAX] = [None; RENDER_PAIRS_MAX];
    for (pair, seq, other) in live {
        if footprint.overlaps(other) {
            newest[pair] = Some(newest[pair].map_or(seq, |s| s.max(seq)));
        }
    }
    newest.iter().enumerate().filter_map(|(pair, seq)| seq.map(|s| (s, pair)))
        .max().map(|(_, pair)| pair)
}

pub(crate) fn clear_live_render_pair(live: &mut [Option<LiveRender>], pair: usize, pairs: usize) {
    let per_pair = render_depth(true, pairs);
    if pair < pairs {
        if let Some(slot) = live.get_mut(pair * per_pair..(pair + 1) * per_pair) {
            slot.fill(None);
        }
    }
}

pub(crate) fn find_live_render_overlap(
    live: &[Option<LiveRender>], pairs: usize, retired: [u64; RENDER_PAIRS_MAX],
    footprint: &Footprint, pair: Option<usize>, after: u64,
) -> Option<(usize, (u32, u64), u64)> {
    let per_pair = render_depth(true, pairs);
    let entries = live.iter().enumerate().filter_map(|(i, e)| {
        let p = i / per_pair;
        if p >= pairs || p >= RENDER_PAIRS_MAX { return None; }
        e.as_ref().filter(|e| {
                pair.is_none_or(|want| want == p) && e.stamp > retired[p] && uncovered(e.ord, after)
            }).map(|e| (p, e))
    });
    let join = render_join(footprint, entries.clone().map(|(p, e)| (p, e.seq, &e.footprint)))?;
    entries.filter(|(p, e)| *p == join && footprint.overlaps(&e.footprint))
        .max_by_key(|(_, e)| e.seq).map(|(p, e)| (p, e.fs_kick, e.ord))
}

#[cfg(CONFIG_KUNIT)]
pub(crate) const fn sibling_claim_at_kick(
    computes: bool, channels: usize, bound: usize, has_claim: bool,
) -> bool { computes && bound < channels && !has_claim }
pub(crate) const fn classic_render_claim_at_kick(has_pair: bool, has_claim: bool) -> bool {
    !has_pair && !has_claim
}

#[cfg(CONFIG_KUNIT)]
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub(crate) enum SiblingBind {
    ClaimAndKeep,
    Bind,
    NoSibling,
}

#[cfg(CONFIG_KUNIT)]
pub(crate) const fn sibling_bind(from_kick: bool, has_claim: bool) -> SiblingBind {
    if from_kick {
        SiblingBind::ClaimAndKeep
    } else if has_claim { SiblingBind::Bind } else { SiblingBind::NoSibling }
}

#[derive(Debug, PartialEq, Eq)]
pub(crate) enum Built<T> {
    Nothing,
    Installed,
    Returned(T),
}

pub(crate) fn build_unlocked<S, W, T>(
    lock: &Mutex<S>, want: impl FnOnce(&mut S) -> Option<W>, build: impl FnOnce(W) -> Result<T>,
    install: impl FnOnce(&mut S, T) -> Option<T>,
) -> Result<Built<T>> {
    let Some(w) = want(&mut lock.lock()) else { return Ok(Built::Nothing); };
    let t = build(w)?;
    Ok(match install(&mut lock.lock(), t) {
        None => Built::Installed,
        Some(t) => Built::Returned(t),
    })
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub(crate) struct DoorbellKey {
    pub(crate) compute: bool,
    pub(crate) dm: u32,
    pub(crate) prio: u8,
}

impl DoorbellKey {
    pub(crate) const fn same_message(&self, other: &DoorbellKey) -> bool {
        self.dm == other.dm && self.prio == other.prio
    }
}

pub(crate) struct DeferredDoorbell<H> {
    pending: Option<(DoorbellKey, H)>,
    classic_mask: u8,
    classic_hold: Option<H>,
}

impl<H> DeferredDoorbell<H> {
    pub(crate) const fn new() -> Self {
        Self { pending: None, classic_mask: 0, classic_hold: None }
    }
    pub(crate) fn is_pending(&self) -> bool { self.pending.is_some() || self.classic_mask != 0 }
    pub(crate) fn has_classic_hold(&self) -> bool { self.classic_hold.is_some() }
    pub(crate) fn hold_classic(&mut self, hold: Option<H>) {
        if self.classic_hold.is_none() { self.classic_hold = hold; }
    }
    pub(crate) fn mark_classic_pending(&mut self, ch: u32) { self.classic_mask |= 1u8 << ch; }
    pub(crate) const fn classic_cross_engine(&self, ch: u32) -> bool {
        let other = if ch == 2 { 0b011u8 } else { 0b100u8 };
        (self.classic_mask & other) != 0
    }
    pub(crate) fn publish(
        &mut self, key: DoorbellKey, hold: Option<H>, mut ring: impl FnMut(DoorbellKey) -> Result,
    ) -> Result {
        let matched = self.pending.as_ref().is_some_and(|(k, _)| k.same_message(&key));
        if !matched { self.flush(&mut ring)?; }
        match hold {
            Some(hold) => { self.pending = Some((key, hold)); Ok(()) }
            None => {
                let rung = ring(key);
                drop(self.pending.take());
                rung
            }
        }
    }
    pub(crate) fn flush(&mut self, mut ring: impl FnMut(DoorbellKey) -> Result) -> Result {
        let Some((key, hold)) = self.pending.take() else { return Ok(()); };
        let rung = ring(key);
        drop(hold);
        rung
    }
    pub(crate) fn publish_classic(
        &mut self, ch: u32, defer: bool, hold: Option<H>, mut ring: impl FnMut(u32) -> Result,
    ) -> Result {
        if self.classic_cross_engine(ch) {
            self.flush_classic(&mut ring)?;
        }
        if defer && (self.classic_hold.is_some() || hold.is_some()) {
            self.classic_mask |= 1u8 << ch;
            if self.classic_hold.is_none() { self.classic_hold = hold; }
            return Ok(());
        }
        drop(hold);
        let mut res = Ok(());
        // Preserve FS-before-TA ordering when TA rings immediately after a deferred FS.
        if ch == 0 && (self.classic_mask & (1u8 << 1)) != 0 {
            self.classic_mask &= !(1u8 << 1);
            res = ring(1);
        }
        self.classic_mask &= !(1u8 << ch);
        if res.is_ok() {
            res = ring(ch);
        }
        if self.classic_mask == 0 {
            drop(self.classic_hold.take());
        }
        res
    }
    pub(crate) fn flush_classic(&mut self, mut ring: impl FnMut(u32) -> Result) -> Result {
        let mask = core::mem::replace(&mut self.classic_mask, 0);
        let hold = self.classic_hold.take();
        if mask == 0 {
            drop(hold);
            return Ok(());
        }
        let mut res = Ok(());
        // Ring FS (1) before TA (0) so FS barriers are armed before TA starts, then Compute (2).
        for ch in [1u32, 0u32, 2u32] {
            if (mask & (1u8 << ch)) != 0 {
                if let Err(e) = ring(ch) {
                    if res.is_ok() { res = Err(e); }
                }
            }
        }
        drop(hold);
        res
    }
}

/// Whether SKSM render pairs submit onto the shared M5 work ring (`prio * 3 + 2`, `dm = 2`).
/// All M5 chips (including T8142/J813/J704) use the shared ring; G17P uses dedicated FS/TA rings.
#[inline]
pub(crate) const fn sksm_render_uses_shared_work_ring(is_m5: bool) -> bool {
    is_m5
}

/// Mailbox doorbell pipe (`dm` low bits of `0x83 | (prio << 2) | pipe`) for SKSM renders.
/// M5 Pro/Max/Ultra (`!j813`) ring pipe 2; G17P and T8142/J813/J704 (`j813`) ring pipe 0.
#[inline]
pub(crate) const fn sksm_render_doorbell_dm(is_m5: bool, j813: bool) -> u32 {
    if is_m5 && !j813 { 2 } else { 0 }
}

/// Whether an inline render `QueueConfig` carries `qos_update`, `context_update`, and a
/// completion seed. On steady J813 renders the config record is still emitted, but without
/// reloading identity or completion-seed state.
#[inline]
pub(crate) const fn sksm_render_cfg_identity_update(is_first: bool, needs_reconfig: bool) -> bool {
    is_first || needs_reconfig
}

pub(crate) fn may_defer_doorbell(
    m5: bool, target_busy: bool, next: Option<&DecodedCmd>, ends_run: bool,
) -> bool { m5 && match next { Some(cmd) => target_busy && !cmd.has_timestamps, None => ends_run } }

#[inline]
pub(crate) const fn classic_needs_clustered_ta_barrier(
    is_clustered: bool, render_in_flight: bool, prev_clustered_ta_target: u32,
    ta_waited_prior_fs: bool, prev_fs_target: u32,
) -> bool {
    is_clustered
        && render_in_flight
        && prev_clustered_ta_target != 0
        && !(ta_waited_prior_fs && prev_fs_target >= prev_clustered_ta_target)
}

pub(crate) fn may_defer_classic_doorbell(
    engine_busy: bool, is_compute: bool, is_first: bool, next: Option<&DecodedCmd>, ends_run: bool,
) -> bool {
    if is_first || !engine_busy {
        return false;
    }
    match next {
        Some(cmd) => {
            let next_is_compute =
                cmd.pkt_type == uapi::drm_aurora_pkt_type_DRM_AURORA_PKT_COMPUTE as u16;
            next_is_compute == is_compute && !cmd.has_timestamps
        }
        None => ends_run,
    }
}

pub(crate) fn unlock_then_ring<G, P: DoorbellPort>(g: G, db: &mut DoorbellBatch<P>) {
    drop(g);
    db.flush();
}

pub(crate) const CLASSIC_RENDER_COALESCE_MAX_RING_ENTRIES: u32 = 240;

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub(crate) struct ClassicRenderSubmit {
    pub(crate) fs_qinfo_va: u64,
    pub(crate) ta_qinfo_va: u64,
    pub(crate) fs_head: u16,
    pub(crate) ta_head: u16,
    pub(crate) fs_event_id: u8,
    pub(crate) ta_event_id: u8,
    pub(crate) new_queue: bool,
    pub(crate) ta_entries: u32,
    pub(crate) fs_entries: u32,
}

#[inline]
pub(crate) const fn can_coalesce_classic_render(
    existing: &ClassicRenderSubmit, next: &ClassicRenderSubmit, init_buffer: bool,
) -> bool {
    !init_buffer
        && !next.new_queue
        && !existing.new_queue
        && existing.fs_qinfo_va == next.fs_qinfo_va
        && existing.ta_qinfo_va == next.ta_qinfo_va
        && existing.fs_event_id == next.fs_event_id
        && existing.ta_event_id == next.ta_event_id
        && existing.ta_entries.saturating_add(next.ta_entries)
            <= CLASSIC_RENDER_COALESCE_MAX_RING_ENTRIES
        && existing.fs_entries.saturating_add(next.fs_entries)
            <= CLASSIC_RENDER_COALESCE_MAX_RING_ENTRIES
}

struct PendingClassicRender<R> {
    rec: ClassicRenderSubmit,
    fs_room: R,
    ta_room: R,
}

pub(crate) trait DoorbellPort {
    type Hold;
    type Room;
    fn hold(&self) -> Option<Self::Hold>;
    fn ring(&self, key: DoorbellKey) -> Result;
    fn refused(&self, key: DoorbellKey, error: Error);
    fn enqueue_classic(
        &self, room: &mut Self::Room, qinfo_va: u64, head: u16, event_slot: u8, new_queue: bool,
    ) -> Result<u32>;
    fn ring_classic(&self, ch: u32) -> Result;
    fn refused_classic(&self, ch: u32, error: Error);
}

pub(crate) struct DoorbellBatch<P: DoorbellPort> {
    port: P,
    state: DeferredDoorbell<P::Hold>,
    classic_render_pending: Option<PendingClassicRender<P::Room>>,
}

impl<P: DoorbellPort> DoorbellBatch<P> {
    pub(crate) fn new(port: P) -> Self {
        Self { port, state: DeferredDoorbell::new(), classic_render_pending: None }
    }
    pub(crate) fn is_pending(&self) -> bool {
        self.state.is_pending() || self.classic_render_pending.is_some()
    }
    #[cfg(CONFIG_KUNIT = "y")]
    pub(crate) fn prepare_fence<T>(
        &mut self, mut allocate: impl FnMut(kernel::alloc::Flags) -> Result<T>,
    ) -> Result<T> {
        if self.is_pending() {
            match allocate(GFP_NOWAIT) { Err(ENOMEM) => self.flush(), result => return result, }
        }
        allocate(GFP_KERNEL)
    }
    fn flush_classic_render(&mut self) {
        let Some(mut p) = self.classic_render_pending.take() else { return; };
        let port = &self.port;
        match port.enqueue_classic(
            &mut p.fs_room, p.rec.fs_qinfo_va, p.rec.fs_head, p.rec.fs_event_id, p.rec.new_queue,
        ) {
            Ok(ch) => self.state.mark_classic_pending(ch),
            Err(e) => port.refused_classic(1, e),
        }
        match port.enqueue_classic(
            &mut p.ta_room, p.rec.ta_qinfo_va, p.rec.ta_head, p.rec.ta_event_id, p.rec.new_queue,
        ) {
            Ok(ch) => self.state.mark_classic_pending(ch),
            Err(e) => port.refused_classic(0, e),
        }
        drop(p.fs_room);
        drop(p.ta_room);
        let mut classic_rang = None;
        let classic_rung = self.state.flush_classic(|ch| {
            classic_rang = Some(ch);
            port.ring_classic(ch)
        });
        if let (Err(error), Some(ch)) = (classic_rung, classic_rang) {
            port.refused_classic(ch, error);
        }
    }
    pub(crate) fn flush(&mut self) {
        let port = &self.port;
        let mut rang = None;
        let rung = self.state.flush(|key| {
            rang = Some(key);
            port.ring(key)
        });
        if let (Err(error), Some(key)) = (rung, rang) { port.refused(key, error); }
        self.flush_classic_render();
        let port = &self.port;
        let mut classic_rang = None;
        let classic_rung = self.state.flush_classic(|ch| {
            classic_rang = Some(ch);
            port.ring_classic(ch)
        });
        if let (Err(error), Some(ch)) = (classic_rung, classic_rang) {
            port.refused_classic(ch, error);
        }
    }
    pub(crate) fn publish(&mut self, key: DoorbellKey, defer: bool) {
        let port = &self.port;
        let hold = if defer { port.hold() } else { None };
        let mut rang = key;
        let rung = self.state.publish(key, hold, |k| {
            rang = k;
            port.ring(k)
        });
        if let Err(error) = rung { port.refused(rang, error); }
    }
    pub(crate) fn publish_classic(&mut self, ch: u32, defer: bool) {
        if self.classic_render_pending.is_some() || self.state.classic_cross_engine(ch) {
            self.flush();
        }
        let port = &self.port;
        let hold = if defer && !self.state.has_classic_hold() { port.hold() } else { None };
        let defer_ok = defer && (self.state.has_classic_hold() || hold.is_some());
        let mut rang = ch;
        let rung = self.state.publish_classic(ch, defer_ok, hold, |c| {
            rang = c;
            port.ring_classic(c)
        });
        if let Err(error) = rung { port.refused_classic(rang, error); }
    }
    pub(crate) fn publish_classic_render(
        &mut self, rec: ClassicRenderSubmit, mut fs_room: P::Room, mut ta_room: P::Room,
        defer: bool, init_buffer: bool,
    ) {
        if self.state.classic_cross_engine(1) {
            self.flush();
        }
        if let Some(p) = self.classic_render_pending.as_mut() {
            if can_coalesce_classic_render(&p.rec, &rec, init_buffer) {
                p.rec.fs_head = rec.fs_head;
                p.rec.ta_head = rec.ta_head;
                p.rec.ta_entries = p.rec.ta_entries.saturating_add(rec.ta_entries);
                p.rec.fs_entries = p.rec.fs_entries.saturating_add(rec.fs_entries);
                drop(fs_room);
                drop(ta_room);
                if !defer {
                    self.flush_classic_render();
                }
                return;
            }
            self.flush_classic_render();
        }
        if defer && !init_buffer && !rec.new_queue {
            let hold = if !self.state.has_classic_hold() { self.port.hold() } else { None };
            if self.state.has_classic_hold() || hold.is_some() {
                self.state.hold_classic(hold);
                self.classic_render_pending =
                    Some(PendingClassicRender { rec, fs_room, ta_room });
                return;
            }
        }
        // Emit FS before TA immediately so FS barriers are armed before TA starts.
        match self.port.enqueue_classic(
            &mut fs_room, rec.fs_qinfo_va, rec.fs_head, rec.fs_event_id, rec.new_queue,
        ) {
            Ok(ch) => self.publish_classic(ch, false),
            Err(e) => self.port.refused_classic(1, e),
        }
        match self.port.enqueue_classic(
            &mut ta_room, rec.ta_qinfo_va, rec.ta_head, rec.ta_event_id, rec.new_queue,
        ) {
            Ok(ch) => self.publish_classic(ch, false),
            Err(e) => self.port.refused_classic(0, e),
        }
    }
}

impl<P: DoorbellPort> Drop for DoorbellBatch<P> {
    fn drop(&mut self) { self.flush(); }
}

impl<'a> DoorbellPort for &'a Firmware {
    type Hold = KickGateGuard<'a>;
    type Room = RingRoom<'a>;
    fn hold(&self) -> Option<KickGateGuard<'a>> {
        let fw: &'a Firmware = self;
        fw.kick_gate(true).ok().flatten()
    }
    fn ring(&self, key: DoorbellKey) -> Result { self.ring_sksm_mailbox_doorbell(key.dm, key.prio) }
    fn refused(&self, key: DoorbellKey, error: Error) {
        let what = if key.compute { "compute doorbell refused" } else { "render doorbell refused" };
        self.published_or_lost(Err(error), what);
    }
    fn enqueue_classic(
        &self, room: &mut RingRoom<'a>, qinfo_va: u64, head: u16, event_slot: u8, new_queue: bool,
    ) -> Result<u32> {
        self.enqueue_classic_work(room, qinfo_va, head, event_slot, new_queue)
    }
    fn ring_classic(&self, ch: u32) -> Result { self.ring_classic_doorbell(ch) }
    fn refused_classic(&self, ch: u32, error: Error) {
        let what = match ch {
            0 => "TA doorbell refused",
            1 => "FS doorbell refused",
            _ => "compute doorbell refused",
        };
        self.published_or_lost(Err(error), what);
    }
}

type KickDoorbells<'a> = DoorbellBatch<&'a Firmware>;

impl<'a> DoorbellBatch<&'a Firmware> {
    fn kick_gate(&mut self, from_kick: bool) -> Result<Option<KickGateGuard<'a>>> {
        let fw: &'a Firmware = self.port;
        if self.is_pending() {
            if let Some(gate) = fw.kick_gate(true)? { return Ok(Some(gate)); }
            self.flush();
        }
        fw.kick_gate(from_kick)
    }
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub(crate) enum ConsumeWait {
    Proceed,
    KeepForWorker,
    RetryLater,
    TimedOut,
}

pub(crate) const fn consume_wait(
    consumed: bool, from_kick: bool, waited_ns: u64, limit_ns: u64,
) -> ConsumeWait {
    if consumed {
        ConsumeWait::Proceed
    } else if from_kick { ConsumeWait::KeepForWorker } else if waited_ns >= limit_ns {
        ConsumeWait::TimedOut
    } else { ConsumeWait::RetryLater }
}

pub(crate) const SLOT_REUSE_LIMIT_NS: u64 = 500_000_000;
pub(crate) const RING_ROOM_LIMIT_NS: u64 = 10_000_000;
pub(crate) const fn classic_room_rings(is_compute: bool) -> (SubmitRing, Option<SubmitRing>) {
    if is_compute {
        (SubmitRing::Classic(2), None)
    } else { (SubmitRing::Classic(1), Some(SubmitRing::Classic(0))) }
}

pub(crate) const ADMISSION_SLICE_NS: u64 = 10_000_000;
pub(crate) const fn install_slice_ns(waited_ns: u64, limit_ns: u64) -> u64 {
    let left = limit_ns.saturating_sub(waited_ns);
    if left < ADMISSION_SLICE_NS { left } else { ADMISSION_SLICE_NS }
}

#[derive(Debug, PartialEq, Eq)]
pub(crate) enum PoolWait<F> {
    Grow,
    KeepForWorker,
    Retire(F),
}

pub(crate) fn pool_wait<F>(from_kick: bool, retire: Option<F>) -> PoolWait<F> {
    match (from_kick, retire) {
        (true, _) => PoolWait::KeepForWorker,
        (false, Some(f)) => PoolWait::Retire(f),
        (false, None) => PoolWait::Grow,
    }
}

#[cfg(CONFIG_KUNIT)]
pub(crate) fn pool_va_room(grown: Result) -> Result<Option<()>> {
    match grown {
        Ok(()) => Ok(Some(())),
        Err(e) if e == ENOSPC => Ok(None),
        Err(e) => Err(e),
    }
}

pub(crate) fn g17p_pool_fits(blocks: usize) -> Result {
    let total = u64::try_from(SksmPoolLayout::g17p_with_blocks(false, 0, blocks).total)
        .map_err(|_| E2BIG)?;
    if total > crate::target::G17P_POOL_MAX_BYTES { return Err(E2BIG); }
    Ok(())
}

#[cfg(CONFIG_KUNIT)]
pub(crate) const POOL_DRAIN_LIMIT_NS: u64 = 500_000_000;
#[cfg(CONFIG_KUNIT)]
pub(crate) const POOL_VA_LIMIT_NS: u64 = 30_000_000_000;
/// Idle window after which an open G17P compute queue's grown lower-VA pool is vacated.
pub(crate) const COMPUTE_OPEN_IDLE_NS: u64 = 30_000_000_000;

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub(crate) enum OpenPoolVacate {
    Skip,
    VacateNow,
    Wait(u64),
}

#[derive(Copy, Clone, Debug)]
pub(crate) struct OpenComputePoolVacateState {
    pub(crate) has_grown_pool: bool,
    pub(crate) open: bool,
    pub(crate) claimed: bool,
    pub(crate) has_backlog: bool,
    pub(crate) drained: bool,
    pub(crate) pool_settled: bool,
    pub(crate) killed: bool,
    pub(crate) channel_ack_pending: bool,
    pub(crate) traversal_running: bool,
    pub(crate) restart_pending: bool,
}

pub(crate) const fn g17p_open_compute_pool_vacate_due(
    s: OpenComputePoolVacateState, now_ns: u64, last_pub_ns: u64, require_idle: bool,
) -> OpenPoolVacate {
    if !s.has_grown_pool || !s.open || s.claimed || s.has_backlog || !s.drained || !s.pool_settled
        || s.killed || s.channel_ack_pending || s.traversal_running || s.restart_pending {
        return OpenPoolVacate::Skip;
    }
    if !require_idle { return OpenPoolVacate::VacateNow; }
    let elapsed = now_ns.saturating_sub(last_pub_ns);
    if elapsed >= COMPUTE_OPEN_IDLE_NS {
        OpenPoolVacate::VacateNow
    } else {
        OpenPoolVacate::Wait(COMPUTE_OPEN_IDLE_NS - elapsed)
    }
}

enum Awaited<T> {
    Ready(T),
    Pending(Option<Fence>),
}

enum Install {
    Ready,
    Recovered,
    Pending(Option<Fence>),
}

#[cfg(CONFIG_KUNIT)]
pub(crate) const fn render_sibling_claim_at_kick(
    renders: bool, pairs: usize, claimed: bool, bound: bool, has_claim: bool,
) -> bool { renders && pairs > 1 && claimed && !bound && !has_claim }
pub(crate) const fn sksm_render_slots(is_m5: bool) -> usize {
    if is_m5 { 64 } else { 32 }
}
pub(crate) const SKSM_RENDER_SLOTS_MAX: usize = sksm_render_slots(true);
const SKSM_RENDER_REC_SLOTS: usize = 64;
const SKSM_RENDER_DESC_STRIDE: usize = 0x8000;
const SKSM_RENDER_REC_STRIDE: usize = 0x4000;
const SKSM_REC_TS_OFF: usize = 0x1000;
const _: () = assert!(SKSM_RENDER_SLOTS_MAX <= SKSM_RENDER_REC_SLOTS);
const _: () = assert!(
    sksm_render_slots(false) <= 0x24
        && SKSM_PB_FIRST_SCENE + sksm_render_slots(false) <= SKSM_PB_SCENES
);
const _: () = assert!(SKSM_COMP_WINDOW <= SKSM_COMP_REC_SLOTS);
const _: () = assert!(SKSM_RENDER_SLOTS_MAX <= crate::fence::STAMP_RING_SIZE);
const _: () = assert!(SKSM_COMP_WINDOW <= crate::fence::STAMP_RING_SIZE);
const _: () = assert!(
    (4 * SKSM_COMP_WINDOW) as u32 <= SKSM_ITEM_RING_ENTRIES
        && (4 * SKSM_RENDER_SLOTS_MAX) as u32 <= SKSM_ITEM_RING_ENTRIES
);
const SKSM_STATE_SLOT_STRIDE: usize = 0x18000;
const CL_COMPUTE_TICKS_OFF: usize = 0x7ec;
const fn sksm_state_pages(_is_m5: bool, clusters: u32) -> (usize, usize, usize) {
    let n = if clusters >= 4 { clusters as usize } else { 2 };
    let aux = (0x20 + 0x40 * n + 63) & !63;
    let stream = aux + ((0x2e0 * (n + 1) + 63) & !63);
    let extent = stream + 0x680 * n + 0x800;
    let status = (extent + PAGE_SIZE - 1) & !(PAGE_SIZE - 1);
    (status, status + PAGE_SIZE, status + 2 * PAGE_SIZE)
}

const _: () = {
    assert!(matches!(sksm_state_pages(true, 2), (0x4000, 0x8000, 0xc000)));
    assert!(matches!(sksm_state_pages(true, 4), (0x4000, 0x8000, 0xc000)));
    assert!(matches!(sksm_state_pages(true, 8), (0x8000, 0xc000, 0x10000)));
    assert!(matches!(sksm_state_pages(false, 1), (0x4000, 0x8000, 0xc000)));
    assert!(sksm_state_pages(true, 8).2 + 0x8000 <= SKSM_STATE_SLOT_STRIDE);
};
const SKSM_PB_AUX_BYTES: usize = 0x18000;
const SKSM_PB_CLUSTER_AFFINITY_OFF: usize = 0x10;
const SKSM_GRAPH_CURSORS_OFF: usize = 0x8000;
const SKSM_GRAPH_ITEMS_OFF: usize = 0x4000;
const SKSM_SUPPORT_STAMP_OFF: usize = 0x300;
const M5_USAGE_BYTES: usize = 64;
const M5_USAGE_BASE: usize = PAGE_SIZE / 2;
const _: () = {
    assert!(SKSM_SUPPORT_STAMP_OFF + 64 <= M5_USAGE_BASE);
    assert!(M5_USAGE_BASE + SKSM_RENDER_SLOTS_MAX * 2 * M5_USAGE_BYTES <= PAGE_SIZE);
};

fn m5_render_usage(support: u64, slot: usize) -> (usize, [u64; 2]) {
    let offset = M5_USAGE_BASE + slot * 2 * M5_USAGE_BYTES;
    let ta = support + offset as u64;
    (offset, [ta, ta + M5_USAGE_BYTES as u64])
}

const M5_RENDER_CTRL_END: u64 = 0x81_0000_0000 + 32 * 0x0800_0000;
pub(crate) const M5_RENDER_POOL_ARENA: core::ops::Range<u64> = 0x82_0000_0000..0x84_0000_0000;
const _: () = {
    assert!(M5_RENDER_POOL_ARENA.start >= 0x81_0000_0000 + 32 * 0x0800_0000);
    assert!(M5_RENDER_POOL_ARENA.end <= crate::target::M5_DEFAULT_POOLS);
};

pub(crate) fn m5_render_pool_fits(geometry: &PoolGeometry) -> Result {
    if geometry.backing_bytes()? as u64 > M5_RENDER_POOL_ARENA.end - M5_RENDER_POOL_ARENA.start {
        return Err(ENOMEM);
    }
    Ok(())
}

const _: () = {
    assert!(crate::target::M5_DEFAULT_POOLS >= M5_RENDER_CTRL_END);
    assert!(crate::target::M5_POOL_ARENA_START < M5_CANONICAL_RESV_END);
    let max = SksmPoolLayout::m5_with_blocks(&crate::chip::M5_J716C, false, 0, DEFAULT_POOL_BLOCKS);
    let pro = SksmPoolLayout::m5_with_blocks(&crate::chip::M5_J714, false, 0, DEFAULT_POOL_BLOCKS);
    let ultra =
        SksmPoolLayout::m5_with_blocks(&crate::chip::M5_J775D, false, 0, DEFAULT_POOL_BLOCKS);
    let air = SksmPoolLayout::m5_with_blocks(&crate::chip::M5_J813, false, 0, DEFAULT_POOL_BLOCKS);
    let mbp = SksmPoolLayout::m5_with_blocks(&crate::chip::M5_J704, false, 0, DEFAULT_POOL_BLOCKS);
    assert!(max.total as u64 <= crate::target::M5_DEFAULT_POOL_SLOT);
    assert!(pro.total as u64 <= crate::target::M5_DEFAULT_POOL_SLOT);
    assert!(ultra.total as u64 <= crate::target::M5_DEFAULT_POOL_SLOT);
    assert!(air.total as u64 <= crate::target::M5_DEFAULT_POOL_SLOT);
    assert!(mbp.total as u64 <= crate::target::M5_DEFAULT_POOL_SLOT);
};

/// Last fragment kick `(fs_qid << 40) | (kick_ts & 0xff_ffff_ffff)` published on a J813/J704
/// board: every cross-pair TA kick waits on it with class 2 (stock `CrossPairOrder::All`).
static LAST_J813_FRAGMENT: AtomicU64 = AtomicU64::new(0);

fn m5_dependency_class(is_m5: bool) -> u64 {
    if is_m5 && !crate::chip::m5_board().g17d_forms { 1 } else { 2 }
}

struct GrownPool {
    obj: GrownObj,
    blocks: usize,
}

type OutSync = (SyncObj, u32, u64, Option<FenceChain>);

struct OutputAnchor {
    index: usize,
    scope: Option<(Fence, shim::OutFence)>,
    tl_node: Option<shim::TimelineNode>,
}

#[derive(Default)]
struct KickOutputs {
    stack: [Option<OutSync>; 4],
    len: usize,
    heap: KVec<OutSync>,
    anchor: Option<OutputAnchor>,
    published: bool,
}

struct PendingKick {
    caller: ARef<kernel::task::Task>,
    request: uapi::drm_aurora_kick,
    outputs: KickOutputs,
    fence: Option<shim::OutFence>,
}

impl PendingKick {
    fn matches(&self, args: &uapi::drm_aurora_kick) -> bool {
        let old = &self.request;
        self.caller.as_ptr() == kernel::task::Task::current_raw() && old.flags == args.flags
            && old.prod_bytes == args.prod_bytes && old.in_sync_count == args.in_sync_count
            && old.out_sync_count == args.out_sync_count && old.syncs_ptr == args.syncs_ptr
    }
}

fn retry_kick(e: Error) -> bool { matches!(e, EAGAIN | EINTR | ERESTARTSYS) }

struct StampRollback<'a> {
    fw: &'a Firmware,
    ev: u32,
    slot: &'a StampSlot,
    stamp: u64,
    armed: bool,
}

impl<'a> StampRollback<'a> {
    fn new(fw: &'a Firmware, ev: u32, slot: &'a StampSlot, stamp: u64) -> Self {
        fw.note_slot_active(ev);
        Self { fw, ev, slot, stamp, armed: true }
    }
    fn commit(mut self) {
        self.armed = false;
        self.fw.note_pmp_gpu_busy();
    }
}

impl Drop for StampRollback<'_> {
    fn drop(&mut self) {
        if self.armed {
            self.slot.rollback(self.stamp, ECANCELED);
            self.fw.clear_slot_if_idle(self.ev, self.slot);
            self.fw.maybe_clear_pmp_gpu_busy();
        }
    }
}

#[inline]
fn pages_span(pages: &[u64]) -> u64 { (pages.len() as u64) * (PAGE_SIZE as u64) }
#[derive(Copy, Clone, PartialEq, Eq, Debug)]
pub(crate) enum ClientPerm {
    None,
    Rw,
    Ro,
    FwRw,
}

#[derive(Copy, Clone)]
pub(crate) struct GraphMap<O> {
    pub(crate) obj: O,
    m5: ClientPerm,
    g17p: ClientPerm,
    pub(crate) lower: bool,
    pub(crate) bulk: bool,
}

impl<O: Copy> GraphMap<O> {
    const fn retained(obj: O, m5: ClientPerm, g17p: ClientPerm, lower: bool) -> Self {
        Self { obj, m5, g17p, lower, bulk: false }
    }
    const fn bulk(obj: O, m5: ClientPerm, g17p: ClientPerm, lower: bool) -> Self {
        Self { obj, m5, g17p, lower, bulk: true }
    }
    #[inline]
    pub(crate) const fn perm(&self, is_m5: bool) -> ClientPerm {
        if is_m5 { self.m5 } else { self.g17p }
    }
}

fn table_ranges<O: Copy, const N: usize>(
    maps: &[GraphMap<O>; N], is_m5: bool, lower: bool, range: impl Fn(O) -> (u64, u64),
) -> [(u64, u64); N] {
    let mut out = [(0u64, 0u64); N];
    for (r, m) in out.iter_mut().zip(maps.iter()) {
        let used = if lower { m.lower } else { m.perm(is_m5) != ClientPerm::None };
        if used {
            *r = range(m.obj);
        }
    }
    out
}

fn bulk_only<O: Copy, const N: usize>(
    maps: &[GraphMap<O>; N], mut ranges: [(u64, u64); N],
) -> [(u64, u64); N] {
    for (r, m) in ranges.iter_mut().zip(maps.iter()) {
        if !m.bulk {
            *r = (0, 0);
        }
    }
    ranges
}

enum MapPages<'a> {
    None,
    Pages(&'a [u64]),
    Blocks { pages: &'a [u64], n: usize, blk: usize, stride: u64 },
}

fn map_pages_at(
    vm: &Vm, fw: &Firmware, gva: u64, pages: &[u64], perm: ClientPerm, lower: bool,
) -> Result {
    match perm {
        ClientPerm::None => {}
        ClientPerm::Rw => vm.map_internal_pages(gva, pages)?,
        ClientPerm::Ro => vm.map_internal_ro_pages(gva, pages)?,
        ClientPerm::FwRw => vm.map_internal_fw_pages(gva, pages)?,
    }
    if lower { fw.map_lower_pages(gva, pages)?; }
    Ok(())
}

fn map_graph_range(
    vm: &Vm, fw: &Firmware, (gva, bytes): (u64, u64), perm: ClientPerm, lower: bool,
    src: MapPages<'_>,
) -> Result {
    if perm == ClientPerm::None && !lower { return Ok(()); }
    match src {
        MapPages::None => Ok(()),
        MapPages::Pages(pages) => {
            if pages.is_empty() || pages_span(pages) > bytes { return Err(EINVAL); }
            map_pages_at(vm, fw, gva, pages, perm, lower)
        }
        MapPages::Blocks { pages, n, blk, stride } => {
            let span = (n as u64).checked_sub(1)
                .and_then(|k| k.checked_mul(stride)).and_then(|s| s.checked_add(blk as u64))
                .ok_or(EINVAL)?;
            if span > bytes || blk == 0 || blk % PAGE_SIZE != 0 || (blk as u64) > stride {
                return Err(EINVAL);
            }
            let per_blk = blk / PAGE_SIZE;
            let pages = pages.get(..n.checked_mul(per_blk).ok_or(EINVAL)?).ok_or(EINVAL)?;
            for (i, blk_pages) in pages.chunks(per_blk).enumerate() {
                map_pages_at(vm, fw, gva + (i as u64) * stride, blk_pages, perm, lower)?;
            }
            Ok(())
        }
    }
}

#[derive(Copy, Clone, PartialEq, Eq, Debug)]
pub(crate) enum CompObj {
    KickRing,
    Descriptors,
    Preempt,
    Usage,
    Operand,
    Pool,
}

pub(crate) const SKSM_COMPUTE_MAPS: [GraphMap<CompObj>; 6] = [
    GraphMap::retained(CompObj::KickRing, ClientPerm::None, ClientPerm::Ro, false),
    GraphMap::retained(CompObj::Descriptors, ClientPerm::None, ClientPerm::Ro, false),
    GraphMap::retained(CompObj::Preempt, ClientPerm::Rw, ClientPerm::FwRw, false),
    GraphMap::retained(CompObj::Usage, ClientPerm::Rw, ClientPerm::FwRw, false),
    GraphMap::retained(CompObj::Operand, ClientPerm::Rw, ClientPerm::FwRw, false),
    GraphMap::bulk(CompObj::Pool, ClientPerm::Rw, ClientPerm::Rw, true),
];

#[derive(Copy, Clone)]
pub(crate) struct SksmComputeLayout {
    is_m5: bool,
    is_v26b123: bool,
    clusters: u32,
    ctrl_base: u64,
    user_base: u64,
    pool_base: u64,
}

impl SksmComputeLayout {
    #[cfg(CONFIG_KUNIT = "y")]
    pub(crate) fn new(is_m5: bool, qid: u32) -> Self { Self::new_for(is_m5, false, qid) }
    #[cfg(CONFIG_KUNIT = "y")]
    pub(crate) fn new_for(is_m5: bool, is_v26b123: bool, qid: u32) -> Self {
        Self::new_for_clusters(is_m5, is_v26b123, 2, qid)
    }
    pub(crate) fn new_for_clusters(is_m5: bool, is_v26b123: bool, clusters: u32, qid: u32) -> Self {
        let slot = u64::from(qid) & 31;
        let (ctrl_base, user_base, pool_base) = if is_m5 {
            (
                0x80_0400_0000 + slot * 0x0400_0000, 0x11_0400_0000 + slot * 0x0400_0000,
                crate::target::M5_DEFAULT_POOLS + slot * crate::target::M5_DEFAULT_POOL_SLOT,
            )
        } else {
            let b = 0x70_0400_0000 + slot * 0x0200_0000;
            let pool_off = if is_v26b123 && clusters >= 4 { 0x0030_0000 } else { 0x0020_0000 };
            (b, b + 0x0010_0000, b + pool_off)
        };
        Self { is_m5, is_v26b123, clusters, ctrl_base, user_base, pool_base }
    }
    #[inline]
    fn desc_slots(&self) -> usize { SKSM_COMP_DESC_SLOTS }
    #[inline]
    fn operand_bytes(&self) -> u64 {
        if self.is_m5 {
            crate::chip::m5_board().operand.size
        } else if self.is_v26b123 && self.clusters >= 4 {
            0x80000
        } else if self.is_v26b123 { 0x44000 } else { 0x14000 }
    }
    #[inline]
    fn pool(&self) -> SksmPoolLayout { SksmPoolLayout::new(self.is_m5, false, self.pool_base) }
    pub(crate) fn range(&self, obj: CompObj) -> (u64, u64) {
        match obj {
            CompObj::KickRing => (self.ctrl_base, 0x20000),
            CompObj::Descriptors => (
                self.ctrl_base + 0x0004_0000, (self.desc_slots() * SKSM_COMP_DESC_STRIDE) as u64,
            ),
            CompObj::Preempt => (self.user_base + 0x0008_0000, 0x4000),
            CompObj::Usage => (self.user_base + 0x0009_0000, PAGE_SIZE as u64),
            CompObj::Operand => (self.user_base + 0x000a_0000, self.operand_bytes()),
            CompObj::Pool => { let p = self.pool(); (p.gva, p.total as u64) }
        }
    }
    pub(crate) fn client_ranges(&self) -> [(u64, u64); SKSM_COMPUTE_MAPS.len()] {
        table_ranges(&SKSM_COMPUTE_MAPS, self.is_m5, false, |o| self.range(o))
    }
    pub(crate) fn pinned_bytes(&self) -> usize { self.pool().total }
    pub(crate) fn lower_ranges(&self) -> [(u64, u64); SKSM_COMPUTE_MAPS.len()] {
        table_ranges(&SKSM_COMPUTE_MAPS, self.is_m5, true, |o| self.range(o))
    }
    pub(crate) fn bulk_lower_ranges(&self) -> [(u64, u64); SKSM_COMPUTE_MAPS.len()] {
        bulk_only(&SKSM_COMPUTE_MAPS, self.lower_ranges())
    }
}

#[derive(Copy, Clone, PartialEq, Eq, Debug)]
pub(crate) enum RendObj {
    TaKickRing,
    FsKickRing,
    Descriptors,
    State,
    PbPageList,
    Metrics,
    PbScratch,
    PbDiscard,
    Tvb,
    TargetRec,
    Tpc,
    Pool,
}

pub(crate) const SKSM_RENDER_MAPS: [GraphMap<RendObj>; 12] = [
    GraphMap::retained(RendObj::TaKickRing, ClientPerm::Ro, ClientPerm::Ro, false),
    GraphMap::retained(RendObj::FsKickRing, ClientPerm::Ro, ClientPerm::Ro, false),
    GraphMap::retained(RendObj::Descriptors, ClientPerm::Ro, ClientPerm::Ro, false),
    GraphMap::bulk(RendObj::State, ClientPerm::Rw, ClientPerm::Rw, false),
    GraphMap::retained(RendObj::PbPageList, ClientPerm::Rw, ClientPerm::Rw, true),
    GraphMap::retained(RendObj::Metrics, ClientPerm::Rw, ClientPerm::Rw, false),
    GraphMap::bulk(RendObj::PbScratch, ClientPerm::Rw, ClientPerm::Rw, true),
    GraphMap::bulk(RendObj::PbDiscard, ClientPerm::Rw, ClientPerm::Rw, true),
    GraphMap::bulk(RendObj::Tvb, ClientPerm::Rw, ClientPerm::Rw, true),
    GraphMap::bulk(RendObj::TargetRec, ClientPerm::Rw, ClientPerm::Rw, false),
    GraphMap::bulk(RendObj::Tpc, ClientPerm::Rw, ClientPerm::Rw, true),
    GraphMap::bulk(RendObj::Pool, ClientPerm::Rw, ClientPerm::Rw, true),
];

pub(crate) const SKSM_RENDER_COMPACT_BASE: u64 = 0x10_0200_0000;
pub(crate) const fn sksm_render_compact_slice(is_m5: bool, g17p_compact: bool) -> u64 {
    if !is_m5 {
        0x0200_0000
    } else if g17p_compact {
        0x0360_0000
    } else {
        0x0400_0000
    }
}
const _: () = assert!(
    SKSM_RENDER_COMPACT_BASE + 32 * sksm_render_compact_slice(true, false)
        == target_arena_start(true, false)
        && SKSM_RENDER_COMPACT_BASE + 32 * sksm_render_compact_slice(true, true)
            == target_arena_start(true, true)
        && SKSM_RENDER_COMPACT_BASE + 32 * sksm_render_compact_slice(false, true)
            == target_arena_start(false, true)
        && target_arena_start(true, true) < target_arena_end(true, true)
);
const _: () = assert!(crate::fw::SKSM_RENDER_GRAPH_SLOTS == 32);
const _: () = assert!(
    0x01c0_0000 + (cmd::M5_TVB_BLOCKS as u64 - 1) * 0x88000 + 0x80000 == 0x0357_8000
        && 0x0357_8000 <= sksm_render_compact_slice(true, false)
        && 0x0357_8000 <= sksm_render_compact_slice(true, true)
        && cmd::M5_TVB_BLOCKS <= 48
);

const G17P_MESH_TVB_BLOCKS: usize = cmd::G17P_PB_NORMAL_BLOCKS;
const TVB_EXTENSION_BLOCKS: usize = 64;
const TVB_GROWTH_RETRY: Delta = Delta::from_secs(1);
#[derive(Copy, Clone, PartialEq, Eq, Debug)]
pub(crate) enum TvbStep {
    Hold,
    Defer,
    Grow { idle: bool },
}

pub(crate) const fn tvb_step(
    blocks: usize, required: usize, idle: bool, deferred: bool, admitted: bool,
) -> TvbStep {
    if blocks >= required || (!idle && deferred) {
        TvbStep::Hold
    } else if !idle && !admitted { TvbStep::Defer } else {
        TvbStep::Grow { idle }
    }
}

pub(crate) const fn g17p_tvb_auto_target(used_pages: usize, current: usize) -> Option<usize> {
    const MAX: usize = cmd::G17P_PB_NORMAL_BLOCKS;
    const PAGES: usize = cmd::G17P_PB_BLOCK_PAGES;
    if current >= MAX { return None; }
    let need = used_pages.saturating_mul(2).div_ceil(PAGES);
    let need = if need > MAX { MAX } else { need };
    if need <= current { return None; }
    let target = used_pages.saturating_mul(3).div_ceil(PAGES);
    Some(if target > MAX { MAX } else { target })
}

pub(crate) const fn tvb_auto_step(
    blocks: usize, target: usize, idle: bool, deferred: bool, admitted: bool,
) -> TvbStep {
    if blocks >= target || deferred {
        TvbStep::Hold
    } else if !admitted { TvbStep::Defer } else {
        TvbStep::Grow { idle }
    }
}

fn should_defer_tvb(installed: &Result, added: usize, want: usize) -> bool {
    matches!(installed, Err(e) if *e != EAGAIN) || added < want
}

pub(crate) fn tvb_chunks(
    want: usize, partial: bool, mut allocate: impl FnMut(usize) -> Result,
) -> Result {
    let mut left = want;
    while left != 0 {
        let n = left.min(TVB_EXTENSION_BLOCKS);
        match allocate(n) {
            Ok(()) => left -= n,
            Err(e) if partial && left < want && (e == ENOMEM || e == ENOSPC) => break,
            Err(e) => return Err(e),
        }
    }
    Ok(())
}

struct PendingExtensions<'a> {
    vm: &'a Vm,
    exts: KVec<GrownObj>,
}

impl PendingExtensions<'_> {
    fn commit(&mut self, growth: &mut tvb::Growth, added: usize) {
        while let Some(ext) = self.exts.pop() {
            if let Err(PushError(ext)) = growth.exts.push_within_capacity(ext) {
                core::mem::forget(ext);
            }
        }
        growth.grown += added;
    }
}

impl Drop for PendingExtensions<'_> {
    fn drop(&mut self) {
        while let Some(ext) = self.exts.pop() {
            ext.discard(self.vm);
        }
    }
}

const _: () = {
    let tpc_gtp_end = 0x0080_0000 + (sksm_render_slots(false) as u64) * DEFAULT_RECORD_STRIDE
        + TpcGeometry::default_for(true).bytes(true);
    let tvb_start = 0x0180_0000u64;
    let tvb_end = tvb_start + (48u64 - 1) * 0x28000 + 0x20000;
    assert!(tpc_gtp_end <= tvb_start);
    assert!(tvb_end <= sksm_render_compact_slice(false, false));
};
#[derive(Copy, Clone)]
pub(crate) struct SksmRenderLayout {
    is_m5: bool,
    g17p_compact: bool,
    pb: cmd::PbLayout,
    has_gtp: bool,
    cbase: u64,
    ctrl_base: u64,
    pool_gva: u64,
}

impl SksmRenderLayout {
    pub(crate) fn new(pb: cmd::PbLayout, pair_idx: u32) -> Self {
        Self::new_for(pb, pb.m5, pair_idx)
    }
    pub(crate) fn new_for(pb: cmd::PbLayout, has_gtp: bool, pair_idx: u32) -> Self {
        Self::new_for_compact(pb, false, has_gtp, pair_idx)
    }
    pub(crate) fn new_for_compact(
        pb: cmd::PbLayout, g17p_compact: bool, has_gtp: bool, pair_idx: u32,
    ) -> Self {
        let is_m5 = pb.m5;
        let slot = u64::from(pair_idx) & 31;
        let cbase = SKSM_RENDER_COMPACT_BASE + slot * sksm_render_compact_slice(is_m5, g17p_compact);
        let (ctrl_base, pool_gva) = if is_m5 { (0x81_0000_0000u64 + slot * 0x0800_0000, 0) } else {
            let rb = 0x70_6000_0000u64 + slot * 0x0400_0000;
            (rb, rb + 0x0020_0000)
        };
        Self { is_m5, g17p_compact, pb, has_gtp, cbase, ctrl_base, pool_gva }
    }
    #[inline]
    pub(crate) fn pb_page_bytes(&self) -> u64 { self.pb.page_bytes as u64 }
    #[inline]
    pub(crate) fn slots(&self) -> usize { sksm_render_slots(self.is_m5) }
    #[inline]
    pub(crate) fn tvb_geometry(&self) -> (usize, usize, u64) {
        if self.is_m5 { (cmd::M5_TVB_BLOCKS, 0x80000, 0x88000) } else { (48, 0x20000, 0x28000) }
    }
    #[inline]
    pub(crate) fn target_bytes(&self) -> usize {
        TpcGeometry::default_for(self.has_gtp).bytes(self.has_gtp) as usize
    }
    #[inline]
    fn pool(&self) -> Option<SksmPoolLayout> {
        (!self.is_m5).then(|| SksmPoolLayout::new(false, true, self.pool_gva))
    }
    pub(crate) fn range(&self, obj: RendObj) -> (u64, u64) {
        let slots = self.slots() as u64;
        let target_gva = self.cbase + 0x0080_0000;
        match obj {
            RendObj::TaKickRing => (self.ctrl_base, 0x20000),
            RendObj::FsKickRing => (self.ctrl_base + 0x0004_0000, 0x20000),
            RendObj::Descriptors => (
                self.ctrl_base + 0x0008_0000, slots * SKSM_RENDER_DESC_STRIDE as u64,
            ),
            RendObj::State => (self.cbase + 0x0008_0000, slots * SKSM_STATE_SLOT_STRIDE as u64),
            RendObj::PbPageList => (self.cbase, self.pb_page_bytes()),
            RendObj::Metrics => {
                let off = if self.is_m5 { 0x30000 } else { 0x20000 };
                (self.cbase + off, PAGE_SIZE as u64)
            }
            RendObj::PbScratch => (self.cbase + 0x0004_0000, 4 * PAGE_SIZE as u64),
            RendObj::PbDiscard => (self.cbase + 0x0006_0000, 2 * PAGE_SIZE as u64),
            RendObj::Tvb => {
                let (n, blk, stride) = self.tvb_geometry();
                let at = if self.is_m5 { 0x01c0_0000 } else if self.has_gtp {
                    0x0180_0000
                } else { 0x0100_0000 };
                (self.cbase + at, ((n - 1) as u64) * stride + blk as u64)
            }
            RendObj::TargetRec => (target_gva, slots * DEFAULT_RECORD_STRIDE),
            RendObj::Tpc => (
                target_gva + slots * DEFAULT_RECORD_STRIDE, self.target_bytes() as u64,
            ),
            RendObj::Pool => self.pool().map_or((0, 0), |p| (p.gva, p.total as u64)),
        }
    }
    pub(crate) fn client_ranges(&self) -> [(u64, u64); SKSM_RENDER_MAPS.len()] {
        table_ranges(&SKSM_RENDER_MAPS, self.is_m5, false, |o| self.range(o))
    }
    #[inline]
    pub(crate) fn tvb_bytes(&self) -> usize { let (n, blk, _) = self.tvb_geometry(); n * blk }
    pub(crate) fn pinned_bytes(&self) -> usize {
        SKSM_PB_AUX_BYTES + self.tvb_bytes()
            + self.target_bytes() + self.pool().map_or(0, |p| p.total)
    }
    pub(crate) fn lower_ranges(&self) -> [(u64, u64); SKSM_RENDER_MAPS.len()] {
        let mut ranges = table_ranges(&SKSM_RENDER_MAPS, self.is_m5, true, |o| self.range(o));
        if self.is_m5 && self.g17p_compact {
            for (slot, m) in ranges.iter_mut().zip(SKSM_RENDER_MAPS.iter()) {
                if matches!(m.obj, RendObj::Metrics) {
                    *slot = self.range(m.obj);
                }
            }
        }
        ranges
    }
    pub(crate) fn bulk_lower_ranges(&self) -> [(u64, u64); SKSM_RENDER_MAPS.len()] {
        bulk_only(&SKSM_RENDER_MAPS, self.lower_ranges())
    }
}

#[derive(Copy, Clone)]
pub(crate) struct SksmPoolLayout {
    is_m5: bool,
    j813: bool,
    g17p_regs: bool,
    is_render: bool,
    gva: u64,
    dir_entries: u32,
    pub(crate) blocks: usize,
    pub(crate) blk_bytes: usize,
    pub(crate) table_bytes: usize,
    pub(crate) total: usize,
}

const G17P_POOL_PAGE_LIST_BYTES: usize = 0x20_0000;
const G17P_POOL_RUN_LIST_BYTES: usize = 0x1_0000;
const G17P_POOL_BLOCK_BYTES: usize = 0x10_0000;

impl SksmPoolLayout {
    pub(crate) fn new(is_m5: bool, is_render: bool, gva: u64) -> Self {
        if is_m5 {
            let board = crate::chip::m5_board();
            Self::m5_with_blocks(board, is_render, gva, DEFAULT_POOL_BLOCKS)
        } else {
            let blocks = if is_render { SKSM_G17P_RENDER_BLOCKS } else { SKSM_G17P_COMPUTE_BLOCKS };
            Self::g17p_with_blocks(is_render, gva, blocks)
        }
    }
    pub(crate) const fn g17p_with_blocks(is_render: bool, gva: u64, blocks: usize) -> Self {
        let table_bytes = G17P_POOL_PAGE_LIST_BYTES + G17P_POOL_RUN_LIST_BYTES;
        Self {
            is_m5: false, j813: false, g17p_regs: false, is_render, gva, dir_entries: 0, blocks,
            blk_bytes: G17P_POOL_BLOCK_BYTES, table_bytes,
            total: table_bytes + blocks * G17P_POOL_BLOCK_BYTES,
        }
    }
    pub(crate) const fn m5_with_blocks(
        board: &crate::chip::M5Board, is_render: bool, gva: u64, blocks: usize,
    ) -> Self {
        let dir_entries = board.dir_entries();
        let blk_bytes = board.block_bytes();
        let stride = if board.j813_forms { 0x40 } else { 8 };
        let fl_bytes = if blocks == 0 {
            PAGE_SIZE
        } else {
            (blocks * stride + PAGE_SIZE - 1) & !(PAGE_SIZE - 1)
        };
        let table_bytes = (dir_entries as usize) * 8 + fl_bytes;
        Self {
            is_m5: true, j813: board.j813_forms, g17p_regs: board.g17p_regs, is_render, gva,
            dir_entries, blocks, blk_bytes, table_bytes, total: table_bytes + blocks * blk_bytes,
        }
    }
    #[inline]
    const fn m5_dir_bytes(&self) -> usize { (self.dir_entries as usize) * 8 }
    fn seed_tables(&self, mem: &PinnedPages) -> Result {
        if mem.size() < self.total { return Err(EINVAL); }
        const CHUNK: usize = 0x1000;
        let mut chunk: KVec<u8> = KVec::with_capacity(CHUNK, GFP_KERNEL)?;
        chunk.resize(CHUNK, 0, GFP_KERNEL)?;
        for (off, len) in self.table_spans() {
            let mut at = off;
            while at < off + len {
                let n = (off + len - at).min(CHUNK);
                for i in 0..n / 8 { put_u64(&mut chunk, i * 8, self.table_qword(at / 8 + i)); }
                mem.write(at, &chunk[..n])?;
                at += n;
            }
        }
        Ok(())
    }
    fn reseed_tables(&self, mem: &PinnedPages) -> Result {
        if mem.size() < self.total { return Err(EINVAL); }
        mem.zero(0, self.table_bytes)?;
        self.seed_tables(mem)
    }
    pub(crate) fn table_spans(&self) -> [(usize, usize); 2] {
        if self.blocks == 0 { return [(0, 0); 2]; }
        if self.is_m5 {
            let pages_per_blk = self.blk_bytes / 0x1000;
            let fl_len = if self.j813 { (self.blocks - 1) * 0x40 + 8 } else { self.blocks * 8 };
            [(0, self.blocks * pages_per_blk * 8), (self.m5_dir_bytes(), fl_len)]
        } else {
            let run_stride = if self.is_render { 0x40 } else { 8 };
            [
                (0, self.blocks * 0x100 * 8),
                (G17P_POOL_PAGE_LIST_BYTES, (self.blocks - 1) * run_stride + 8),
            ]
        }
    }
    pub(crate) fn table_qword(&self, q: usize) -> u64 {
        let blocks_gva = self.gva + self.table_bytes as u64;
        let bva = |blk: usize| blocks_gva + (blk as u64) * (self.blk_bytes as u64);
        if self.is_m5 {
            let pages_per_blk = self.blk_bytes / 0x1000;
            let dir_q = self.m5_dir_bytes() / 8;
            if pages_per_blk != 0 && q < self.blocks * pages_per_blk {
                return bva(q / pages_per_blk) + ((q % pages_per_blk) as u64) * 0x1000;
            }
            if self.j813 {
                if q >= dir_q && (q - dir_q) % 8 == 0 && (q - dir_q) / 8 < self.blocks {
                    return bva((q - dir_q) / 8) | (((self.blk_bytes as u64) >> 12) << 52);
                }
            } else if q >= dir_q && q < dir_q + self.blocks {
                return bva(q - dir_q);
            }
            0
        } else {
            if q < self.blocks * 0x100 { return bva(q / 0x100) + ((q % 0x100) as u64) * 0x1000; }
            let run_q = G17P_POOL_PAGE_LIST_BYTES / 8;
            let stride_q = if self.is_render { 0x40 / 8 } else { 1 };
            if q >= run_q && (q - run_q) % stride_q == 0 && (q - run_q) / stride_q < self.blocks {
                let b = bva((q - run_q) / stride_q);
                return (b & 0x0000_ffff_ffff_f000) | (0x100u64 << 52);
            }
            0
        }
    }
    #[cfg(CONFIG_KUNIT = "y")]
    pub(crate) fn encode_tables(&self, buf: &mut [u8]) {
        let buf = &mut buf[..self.table_bytes];
        buf.fill(0);
        let blocks_gva = self.gva + self.table_bytes as u64;
        if self.is_m5 {
            let dir_bytes = self.m5_dir_bytes();
            let pages_per_blk = self.blk_bytes / 0x1000;
            let run_pages = (self.blk_bytes as u64) >> 12;
            for blk in 0..self.blocks {
                let bva = blocks_gva + (blk as u64) * (self.blk_bytes as u64);
                if self.j813 {
                    put_u64(buf, dir_bytes + blk * 0x40, bva | (run_pages << 52));
                } else {
                    put_u64(buf, dir_bytes + blk * 8, bva);
                }
                for pg in 0..pages_per_blk {
                    put_u64(buf, (blk * pages_per_blk + pg) * 8, bva + (pg as u64) * 0x1000);
                }
            }
        } else {
            let run_stride = if self.is_render { 0x40 } else { 8 };
            for blk in 0..self.blocks {
                let bva = blocks_gva + (blk as u64) * (self.blk_bytes as u64);
                let run = (bva & 0x0000_ffff_ffff_f000) | (0x100u64 << 52);
                put_u64(buf, G17P_POOL_PAGE_LIST_BYTES + blk * run_stride, run);
                for pg in 0..0x100usize {
                    put_u64(buf, (blk * 0x100 + pg) * 8, bva + (pg as u64) * 0x1000);
                }
            }
        }
    }
    pub(crate) fn encode_m5_freelist(
        &self, fl_slot: u32, state_va: u64, completed: [u8; 8], ctrl: &mut [u8],
        row: &mut [u8; 0x40],
    ) {
        let freelist_gva = self.gva + self.m5_dir_bytes() as u64;
        if self.j813 {
            cmd::encode_sksm_freelist_j813(
                ctrl, fl_slot, self.gva, freelist_gva, state_va, self.blocks as u32,
                self.dir_entries, self.blk_bytes, self.is_render,
            );
            ctrl[0x54..0x5c].copy_from_slice(&completed);
        } else {
            cmd::encode_sksm_freelist_m5(
                ctrl, fl_slot, self.gva, freelist_gva, state_va, self.blocks as u32,
                self.dir_entries, self.blk_bytes, PAGE_SIZE, self.is_render,
            );
            ctrl[0x74..0x7c].copy_from_slice(&completed);
        }
        if self.g17p_regs {
            cmd::encode_sksm_page_pool_g17p_m5(
                row, self.gva, self.blocks, self.dir_entries, self.blk_bytes,
            );
        } else {
            cmd::encode_sksm_page_pool_m5(
                row, self.gva, freelist_gva, self.blocks, self.dir_entries, self.blk_bytes,
            );
        }
    }
    fn install(&self, fw: &Firmware, fl_slot: u32, fl_ctrl: &FwObj, fl_state: &FwObj) {
        if self.is_m5 {
            let mut row = [0u8; 0x40];
            // SAFETY: `fl_ctrl` & `fl_state` are 16 KiB coherent DMA pages.
            unsafe {
                let cs = core::slice::from_raw_parts_mut(fl_ctrl.cpu, 0x100);
                self.encode_m5_freelist(fl_slot, fl_state.gpu_va, [0; 8], cs, &mut row);
                core::ptr::write_bytes(fl_state.cpu, 0, 0x40);
            }
            fl_ctrl.clean_range(0, 0x100);
            fl_state.clean_range(0, 0x40);
            fw.sksm_install_page_pool_m5(fl_slot, &row);
        } else {
            // SAFETY: `fl_ctrl` & `fl_state` are 16 KiB coherent DMA pages.
            unsafe {
                let cs = core::slice::from_raw_parts_mut(fl_ctrl.cpu, 0x80);
                let ss = core::slice::from_raw_parts_mut(fl_state.cpu, 0x40);
                cmd::encode_sksm_freelist_g17p(
                    cs, ss, fl_slot, self.gva, self.gva + G17P_POOL_PAGE_LIST_BYTES as u64,
                    fl_state.gpu_va, self.blocks as u32, self.is_render,
                );
            }
            fl_ctrl.clean_range(0, 0x80);
            fl_state.clean_range(0, 0x40);
            fw.sksm_install_page_pool_g17p(fl_slot, self.gva, self.blocks);
        }
    }
    fn reinstall_m5(&self, fw: &Firmware, fl_slot: u32, fl_ctrl: &FwObj, fl_state: &FwObj) {
        let mut completed = [0u8; 8];
        let off = if self.j813 { 0x54 } else { 0x74 };
        fl_ctrl.sync_for_cpu(0x40, 64);
        // SAFETY: `fl_ctrl` is a 16 KiB coherent DMA page; `off + 8` is inside its first 0x100.
        unsafe { core::ptr::copy_nonoverlapping(fl_ctrl.cpu.add(off), completed.as_mut_ptr(), 8); }
        self.reinstall_m5_completed(fw, fl_slot, fl_ctrl, fl_state, completed);
    }
    fn reinstall_m5_completed(
        &self, fw: &Firmware, fl_slot: u32, fl_ctrl: &FwObj, fl_state: &FwObj, completed: [u8; 8],
    ) {
        let mut row = [0u8; 0x40];
        // SAFETY: `fl_ctrl` is a 16 KiB coherent DMA page; only its first 0x100 bytes are used.
        unsafe {
            let cs = core::slice::from_raw_parts_mut(fl_ctrl.cpu, 0x100);
            self.encode_m5_freelist(fl_slot, fl_state.gpu_va, completed, cs, &mut row);
        }
        fl_ctrl.clean_range(0, 0x100);
        fw.sksm_install_page_pool_m5(fl_slot, &row);
    }
    fn reinstall_g17p(&self, fw: &Firmware, fl_slot: u32, fl_ctrl: &FwObj, fl_state: &FwObj) {
        let mut completed = [0u8; 8];
        fl_ctrl.sync_for_cpu(0x40, 64);
        // SAFETY: `fl_ctrl` is a 16 KiB coherent DMA page; `0x54 + 8` is inside its first 0x80.
        unsafe { core::ptr::copy_nonoverlapping(fl_ctrl.cpu.add(0x54), completed.as_mut_ptr(), 8); }
        self.reinstall_g17p_completed(fw, fl_slot, fl_ctrl, fl_state, completed);
    }
    fn reinstall_g17p_completed(
        &self, fw: &Firmware, fl_slot: u32, fl_ctrl: &FwObj, fl_state: &FwObj, completed: [u8; 8],
    ) {
        let mut state = [0u8; 0x40];
        // SAFETY: `fl_ctrl` is a 16 KiB coherent DMA page; `0x54 + 8` is inside its first 0x80.
        unsafe {
            let cs = core::slice::from_raw_parts_mut(fl_ctrl.cpu, 0x80);
            cmd::encode_sksm_freelist_g17p(
                cs, &mut state, fl_slot, self.gva, self.gva + G17P_POOL_PAGE_LIST_BYTES as u64,
                fl_state.gpu_va, self.blocks as u32, self.is_render,
            );
            cs[0x54..0x5c].copy_from_slice(&completed);
        }
        fl_ctrl.clean_range(0, 0x80);
        fw.sksm_install_page_pool_g17p(fl_slot, self.gva, self.blocks);
    }
}

pub(crate) struct SksmComputeGraph {
    fw: Arc<Firmware>,
    _retained_charge: gem::MemReservation,
    pub(crate) qid: u32,
    is_m5: bool,
    is_v26b123: bool,
    clusters: u32,
    registered: Option<u8>,
    registered_sleep_epoch: u64,
    mapped_vm_id: u32,
    mapped_asid: u32,
    stamp_base: u64,
    last_reset_gen: u64,
    needs_reconfig: bool,
    needs_steady_cfg: bool,
    kick_ring: FwObj,
    kick_gva: u64,
    descriptors: FwObj,
    desc_gva: u64,
    graph: FwObj,
    support: FwObj,
    records: FwObj,
    cfg_records: Option<FwObj>,
    m5_ticks: Option<FwObj>,
    pub(crate) ctx: ContextBinding<Arc<SksmContext>>,
    preempt: FwObj,
    preempt_gva: u64,
    usage: FwObj,
    usage_gva: u64,
    operand: FwObj,
    operand_gva: u64,
    context_high: Option<FwObj>,
    fl_ctrl: FwObj,
    fl_state: FwObj,
    bulk: Option<SksmComputeBulk>,
    bulk_scrub: BulkScrub,
    pool_gva: u64,
    pool_bytes: usize,
    grown_pool: Option<GrownPool>,
    grown_pool_last_pub_ns: u64,
    fl_slot: u32,
    fl_gen: u64,
    pool_used: bool,
    item_prod: u32,
    desc_slots: usize,
    rec_item_end: [Option<u32>; SKSM_COMP_REC_SLOTS],
    desc_item_end: [Option<u32>; SKSM_COMP_DESC_SLOTS],
    last_target_stamp: Option<u32>,
    submitted: u64,
    wn_since: Option<u64>,
    room_since: Option<u64>,
    m5_installed: bool,
    m5_install_end: Option<(u32, u64, u64)>,
    consume_since: Option<u64>,
    policy: SksmPolicy,
    owner_pid: u32,
    started: u8,
    kick_parent: KickParent,
    kill_cookie: u64,
    quarantine_rgen: u64,
    pinned_vm: Option<Arc<Vm>>,
    quarantine_claim: Option<QuotaClaim>,
    pub(crate) held_until_stop: bool,
}

struct SksmComputeBulk {
    pool: Arc<PinnedPages>,
    _charge: gem::MemReservation,
}

fn charge_retained(
    ddev: &AuroraDrmDevice<kernel::drm::Registered>, objs: &[&FwObj], extras: &[Option<&FwObj>],
) -> gem::MemReservation {
    let bytes = retained_bytes(
        objs.iter().map(|o| o.size), extras.iter().map(|o| o.map(|o| o.size)),
    );
    ddev.registration_data_with(|reg| gem::MemReservation::kernel(&reg.ledger, bytes))
}

pub(crate) fn retained_bytes(
    objs: impl Iterator<Item = usize>, extras: impl Iterator<Item = Option<usize>>,
) -> u64 { objs.chain(extras.flatten()).map(|size| size as u64).sum() }

pub(crate) struct WnWords {
    next: core::sync::atomic::AtomicU32,
}

impl WnWords {
    pub(crate) const fn new() -> Self {
        Self { next: core::sync::atomic::AtomicU32::new(0x40) }
    }
    pub(crate) fn claim_with(
        &self, claim: impl FnOnce(&mut u32) -> Option<(usize, u32)>,
    ) -> Option<(usize, u32)> {
        let mut next = self.next.load(Ordering::Relaxed);
        let claimed = claim(&mut next);
        self.next.store(next, Ordering::Relaxed);
        claimed
    }
}

pub(crate) struct ContextBinding<T> {
    current: T,
    bound: Option<T>,
}

impl<T> ContextBinding<T> {
    pub(crate) fn new(current: T) -> Self {
        Self { current, bound: None }
    }
    pub(crate) fn rebind(&mut self, ctx: T) -> Option<T> {
        let old = core::mem::replace(&mut self.current, ctx);
        if self.bound.is_none() {
            self.bound = Some(old);
            None
        } else { Some(old) }
    }
    pub(crate) fn consumed(&mut self) -> Option<T> { self.bound.take() }
    pub(crate) fn current(&self) -> &T { &self.current }
}

impl<T> core::ops::Deref for ContextBinding<T> {
    type Target = T;
    fn deref(&self) -> &T { &self.current }
}

impl ContextBinding<Arc<SksmContext>> {
    pub(crate) fn note_retained(&self) {
        self.current.mark.note_retained();
        if let Some(ctx) = &self.bound { ctx.mark.note_retained(); }
    }
    pub(crate) fn poison(&self) {
        self.current.poison();
        if let Some(ctx) = &self.bound { ctx.poison(); }
    }
    fn release_freelist(&self, generation: u64, slot: u32) -> bool {
        let released = self.current.fw.sksm_release_freelist(generation, slot);
        if !released { self.poison(); }
        released
    }
}

pub(crate) struct CtxReturnMark(AtomicU64);

impl CtxReturnMark {
    const UNSEEN: u64 = 0;
    const STRICT: u64 = u64::MAX - 1;
    const RETAINED: u64 = u64::MAX;
    pub(crate) fn new() -> Self { Self(AtomicU64::new(Self::UNSEEN)) }
    pub(crate) fn expose(&self) {
        let _ = self.0.compare_exchange(
            Self::UNSEEN, Self::STRICT, Ordering::AcqRel, Ordering::Acquire,
        );
    }
    pub(crate) fn note_retained(&self) { self.0.store(Self::RETAINED, Ordering::Release); }
    pub(crate) fn note_released(&self, witnessed: u64) {
        let _ = self.0.compare_exchange(
            Self::STRICT, witnessed.clamp(1, Self::STRICT - 1), Ordering::AcqRel, Ordering::Acquire,
        );
    }
    pub(crate) fn fence(&self, strict: impl FnOnce() -> u64) -> u64 {
        match self.0.load(Ordering::Acquire) {
            Self::STRICT | Self::RETAINED => strict(),
            witnessed => witnessed,
        }
    }
}

#[pin_data(PinnedDrop)]
pub(crate) struct SksmContext {
    fw: Arc<Firmware>,
    page: FwObj,
    mark: CtxReturnMark,
    poisoned: AtomicBool,
    _charge: gem::MemReservation,
    qids: [core::sync::atomic::AtomicU64; 2],
    qos_id: u8,
    #[pin]
    kill_lock: Mutex<()>,
    kill_cookie: core::sync::atomic::AtomicU64,
    released: AtomicBool,
    published: core::sync::atomic::AtomicBool,
    wn_words: WnWords,
}

impl SksmContext {
    fn new(
        ddev: &AuroraDrmDevice<kernel::drm::Registered>, fw: &Arc<Firmware>,
    ) -> Result<Arc<Self>> {
        let mut page = fw.alloc_sksm_context_page_nosync()?;
        if fw.is_killed_sched_page(page.gpu_va) {
            page.set_cached_return(0, true);
            return Err(EBUSY);
        }
        let charge = ddev.registration_data_with(|reg| {
            gem::MemReservation::kernel(&reg.ledger, page.size as u64)
        });
        let qos_id = fw.sksm_qos_acquire_id().ok_or(EBUSY)?;
        // SAFETY: `page` is 48 KiB of zeroed WriteCombined DMA memory.
        unsafe { seed_sksm_ctx_state_wc(page.cpu, page.gpu_va) };
        fw.sync_and_tlbi_fw();
        Arc::pin_init(
            pin_init!(Self {
                fw: fw.clone(),
                page,
                mark: CtxReturnMark::new(),
                poisoned: AtomicBool::new(false),
                _charge: charge,
                qos_id,
                qids: [
                    core::sync::atomic::AtomicU64::new(0), core::sync::atomic::AtomicU64::new(0),
                ],
                kill_lock <- new_mutex!(()),
                kill_cookie: core::sync::atomic::AtomicU64::new(0),
                released: AtomicBool::new(false),
                published: core::sync::atomic::AtomicBool::new(false),
                wn_words: WnWords::new(),
            }),
            GFP_KERNEL,
        )
    }
    pub(crate) fn scheduler_va(&self) -> u64 { self.page.gpu_va }
    fn va(&self) -> u64 { self.page.gpu_va }
    fn work_head_va(&self) -> u64 { self.page.gpu_va + 0x8100 }
    fn wn_words(&self) -> &WnWords { &self.wn_words }
    fn qos_id(&self) -> u32 { u32::from(self.qos_id) }
    fn cpu(&self) -> *mut u8 { self.page.cpu }
    fn note_qid(&self, qid: u32) {
        self.mark.expose();
        if qid < 128 {
            self.qids[(qid / 64) as usize].fetch_or(1u64 << (qid % 64), Ordering::Relaxed);
        }
    }
    pub(crate) fn qid_mask(&self) -> u128 {
        u128::from(self.qids[0].load(Ordering::Relaxed))
            | (u128::from(self.qids[1].load(Ordering::Relaxed)) << 64)
    }
    fn kill(self: &Arc<Self>, cookie: u64, post: bool, failed: bool) -> u64 {
        let _guard = self.kill_lock.lock();
        if self.released.load(Ordering::Acquire) { return 0; }
        self.poison();
        let held = self.kill_cookie.load(Ordering::Acquire);
        if held != 0 || !post { return held; }
        self.kill_cookie.store(cookie, Ordering::Release);
        self.fw.kill_or_hold(self, cookie, failed);
        cookie
    }
    pub(crate) fn watchdog_kill(&self, cookie: u64) -> Option<bool> {
        let _guard = self.kill_lock.lock();
        if self.kill_cookie.load(Ordering::Acquire) != 0 || self.released.load(Ordering::Acquire) {
            return None;
        }
        let killed = self.fw.sksm_context_kill(self.scheduler_va(), cookie);
        if killed { self.poison(); self.kill_cookie.store(cookie, Ordering::Release); }
        Some(killed)
    }
    fn release_scheduler_state(self: &Arc<Self>, fallback_cookie: u64) {
        let _guard = self.kill_lock.lock();
        if self.kill_cookie.load(Ordering::Acquire) != 0 || self.released.load(Ordering::Acquire) {
            return;
        }
        if self.fw.sksm_release_scheduler_state(self.cpu(), self.scheduler_va()) {
            self.released.store(true, Ordering::Release);
            self.mark.note_released(self.fw.sksm_control_witnessed());
        } else {
            self.poison();
            self.kill_cookie.store(fallback_cookie, Ordering::Release);
            self.fw.kill_or_hold(self, fallback_cookie, false);
        }
    }
    fn note_published(&self) { self.mark.expose(); self.published.store(true, Ordering::Relaxed); }
    pub(crate) fn poison(&self) { self.poisoned.store(true, Ordering::Release); }
    fn poisoned(&self) -> bool { self.poisoned.load(Ordering::Acquire) }
    fn killed(&self) -> bool { self.kill_cookie.load(Ordering::Acquire) != 0 }
}

#[pinned_drop]
impl PinnedDrop for SksmContext {
    fn drop(self: Pin<&mut Self>) {
        let seen = self.qid_mask() != 0;
        let killed = self.killed();
        let poisoned = self.poisoned();
        let qid_mask = self.qid_mask();
        let qos_id = self.qos_id;
        // SAFETY: `page` (`FwObj`) is `Unpin` and `self` is being dropped.
        let this = unsafe { self.get_unchecked_mut() };
        if killed || poisoned {
            this.page.set_cached_return(0, true);
            if killed {
                let page = core::mem::replace(&mut this.page, FwObj::empty());
                this.fw.park_killed_sched_page(qid_mask, page);
            }
        } else {
            let fence = this.mark.fence(|| this.fw.control_fence());
            this.page.set_cached_return(fence, false);
        }
        this.fw.sksm_qos_release_id(qos_id, seen);
    }
}

impl SksmComputeBulk {
    fn new(
        ddev: &AuroraDrmDevice<kernel::drm::Registered>, lay: &SksmComputeLayout,
    ) -> Result<Self> {
        let charge = ddev.registration_data_with(|reg| {
            gem::MemReservation::kernel(&reg.ledger, lay.pinned_bytes() as u64)
        });
        let bound_dev: &Device<Bound> = ddev.as_ref().as_ref();
        let pool = lay.pool();
        let mem = Arc::new(PinnedPages::new(bound_dev.as_raw(), pool.total)?, GFP_KERNEL)?;
        pool.seed_tables(&mem)?;
        Ok(Self { pool: mem, _charge: charge })
    }
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub(crate) struct KickParent {
    previous: bool,
}

impl KickParent {
    pub(crate) const fn none() -> Self {
        Self { previous: false }
    }
    pub(crate) fn take(&mut self, prev_ts: u64) -> u64 {
        let parent = if self.previous { prev_ts } else { 0 };
        self.previous = true;
        parent
    }
    pub(crate) fn clear(&mut self) { self.previous = false; }
}

#[derive(Copy, Clone, Default)]
pub(crate) struct BulkScrub {
    state: BulkState,
    gen: u32,
}

#[derive(Copy, Clone, Default)]
enum BulkState {
    #[default]
    Dirty,
    Scrubbing,
    Scrubbed,
    Failed,
    Fresh,
}

impl BulkScrub {
    pub(crate) fn fresh(&mut self) {
        self.gen = self.gen.wrapping_add(1);
        self.state = BulkState::Fresh;
    }
    pub(crate) fn dropped(&mut self) {
        self.gen = self.gen.wrapping_add(1);
        self.state = BulkState::Dirty;
    }
    pub(crate) fn mapped(&mut self) { self.state = BulkState::Dirty; }
    pub(crate) const fn pending(&self) -> bool { matches!(self.state, BulkState::Dirty) }
    pub(crate) fn begin(&mut self) -> Option<u32> {
        if !self.pending() { return None; }
        self.state = BulkState::Scrubbing;
        Some(self.gen)
    }
    pub(crate) fn finish(&mut self, gen: u32, ok: bool) {
        if matches!(self.state, BulkState::Scrubbing) && self.gen == gen {
            self.state = if ok { BulkState::Scrubbed } else { BulkState::Failed };
        }
    }
    pub(crate) const fn usable(&self) -> bool {
        matches!(self.state, BulkState::Scrubbed | BulkState::Fresh)
    }
}

pub(crate) struct BulkScrubJob {
    gen: u32,
    mem: Arc<PinnedPages>,
    pool: SksmPoolLayout,
    pool_bytes: usize,
}

impl BulkScrubJob {
    pub(crate) fn gen(&self) -> u32 { self.gen }
    pub(crate) fn run(&self) -> Result {
        let data = self.pool_bytes.saturating_sub(self.pool.table_bytes);
        self.mem.zero(self.pool.table_bytes, data)?;
        self.pool.reseed_tables(&self.mem)?;
        shim::dsb_sy();
        Ok(())
    }
}

pub(crate) fn release_after_unmap<B>(unmap: impl FnOnce(), bulk: B) { unmap(); drop(bulk); }
fn zero_fw_obj(obj: &FwObj) { zero_fw_obj_except(obj, 0, 0); }
fn zero_fw_obj_except(obj: &FwObj, keep_off: usize, keep_len: usize) {
    if obj.cpu.is_null() || obj.size == 0 { return; }
    let keep_off = keep_off.min(obj.size);
    let keep_end = keep_off.saturating_add(keep_len).min(obj.size);
    // SAFETY: both ranges lie within the `obj.size` bytes of coherent DMA memory at `obj.cpu`.
    unsafe {
        core::ptr::write_bytes(obj.cpu, 0, keep_off);
        core::ptr::write_bytes(obj.cpu.add(keep_end), 0, obj.size - keep_end);
    }
    obj.clean_all();
}

fn seed_pointer_blocks(buf: &mut [u8], offsets: [usize; 2], v26: bool) {
    for off in offsets {
        let block = &mut buf[off..off + 0x80];
        if v26 {
            cmd::encode_sksm_pointer_block_v25g83(block);
        } else { cmd::encode_sksm_pointer_block(block); }
    }
}

enum RenderProducers {
    Fragment,
    Tiling,
    Both,
}

#[inline]
fn kick_entry_off(ts: u64) -> usize { ((ts & 0xff) as usize) * 0x200 }
#[inline]
pub(crate) fn sksm_item_consumed(prod: u32, done: u32, end: u32) -> bool {
    let count = SKSM_ITEM_RING_ENTRIES;
    let p = prod % count;
    let c = done % count;
    let unconsumed = (p + count - c) % count;
    let following = (p + count - (end % count)) % count;
    unconsumed <= following
}

struct WnClaim<'a> {
    vm: &'a Vm,
    idx: usize,
    word: u32,
}

impl WnClaim<'_> {
    fn keep(self, slot: &StampSlot, stamp: u64, ctx_cpu: *mut u8, min_comp: u32) -> (u32, usize) {
        let wn_off = 0x4000 + self.idx * 0x100;
        // SAFETY: the context object is 48 KiB; `wn_off + 0x0c < 0x8000`.
        let comp = unsafe { ctx_cpu.add(wn_off + 0x0c) }.cast::<u32>();
        self.vm.lease_sksm_wn(
            self.idx,
            WnLease { slot: core::ptr::from_ref(slot), stamp, comp, min_comp, open: true },
        );
        let claimed = (self.word, self.idx);
        core::mem::forget(self);
        claimed
    }
}

impl Drop for WnClaim<'_> {
    fn drop(&mut self) { self.vm.release_sksm_wn(self.idx); }
}

pub(crate) const fn wn_split_before(
    len: usize, limit: usize, prev_outputs: bool, query_access: bool,
) -> bool { len > 0 && (len >= limit || prev_outputs || query_access) }
pub(crate) const fn wn_batch_limit(is_m5: bool) -> usize {
    let limit = sksm_render_slots(is_m5) / 8;
    if limit > 4 { limit } else { 4 }
}

struct SharedWn<'a> {
    open: Option<WnShare<'a>>,
    limit: usize,
}

struct WnShare<'a> {
    vm: &'a Vm,
    idx: usize,
    word: u32,
    rgen: u64,
    len: usize,
    kicks: u32,
    outputs: bool,
}

impl Drop for WnShare<'_> {
    fn drop(&mut self) { self.vm.close_sksm_wn(self.idx); }
}

enum WnTurn<'a> {
    Own(WnClaim<'a>),
    Shared(WnShare<'a>),
}

const RENDER_WN_KICKS: u32 = 2;
const COMPUTE_WN_KICKS: u32 = 1;

impl<'a> SharedWn<'a> {
    fn new(is_m5: bool) -> Self {
        Self { open: None, limit: wn_batch_limit(is_m5) }
    }
    fn take_share(&mut self, rgen: u64, query_access: bool) -> Option<WnShare<'a>> {
        let share = self.open.take()?;
        (share.rgen == rgen && !wn_split_before(share.len, self.limit, share.outputs, query_access))
            .then_some(share)
    }
}

impl<'a> WnTurn<'a> {
    #[allow(clippy::too_many_arguments)]
    fn commit(
        self, slot: &StampSlot, stamp: u64, ctx_cpu: *mut u8, rgen: u64, outputs: bool, kicks: u32,
    ) -> (WnShare<'a>, Option<u32>) {
        match self {
            Self::Own(claim) => {
                let vm = claim.vm;
                let (word, idx) = claim.keep(slot, stamp, ctx_cpu, kicks);
                let share = WnShare { vm, idx, word, rgen, len: 1, kicks, outputs };
                (share, None)
            }
            Self::Shared(mut share) => {
                share.len += 1;
                share.kicks += kicks;
                share.outputs = outputs;
                share.vm.extend_sksm_wn(share.idx, stamp, share.kicks);
                let total = share.kicks;
                (share, Some(total))
            }
        }
    }
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub(crate) enum WnWaitOn {
    Holder,
    NextPass,
}

pub(crate) const fn wn_wait_on(holder_signalled: Option<bool>) -> WnWaitOn {
    match holder_signalled { Some(false) => WnWaitOn::Holder, _ => WnWaitOn::NextPass, }
}

pub(crate) enum TsBarrier {
    Clear,
    Pass,
    Wait(Fence),
}

pub(crate) const fn compute_needs_ts_barrier(is_compute: bool, compute_flags: u32) -> bool {
    is_compute
        && (compute_flags & uapi::drm_aurora_compute_flags_DRM_AURORA_COMPUTE_NO_QUERY_ACCESS) == 0
}

pub(crate) fn ts_barrier(prior: bool, writers: &[Option<Fence>]) -> TsBarrier {
    match first_unsignalled(writers) {
        None => TsBarrier::Clear,
        Some(_) if !prior => TsBarrier::Pass,
        Some(f) => TsBarrier::Wait(f),
    }
}

enum WnClaimed<'a> {
    Claimed(WnClaim<'a>),
    Busy(Option<Fence>),
}

#[inline(always)]
#[allow(clippy::too_many_arguments)]
fn acquire_sksm_wn<'a>(
    shared: &mut SharedWn<'a>, fw: &Firmware, vm: &'a Vm, wn_words: &WnWords,
    wn_since: &mut Option<u64>, prep_rgen: u64, query_access: bool, from_kick: bool, wait_ms: u32,
    db: &mut KickDoorbells<'_>, wn: &mut Option<WnClaim<'a>>, wn_share: &mut Option<WnShare<'a>>,
) -> Result<Option<Option<Fence>>> {
    *wn_share = shared.take_share(prep_rgen, query_access);
    if wn_share.is_none() {
        match claim_sksm_wn(fw, vm, wn_words, wn_since, from_kick, wait_ms, db)? {
            WnClaimed::Claimed(c) => *wn = Some(c),
            WnClaimed::Busy(next) => return Ok(Some(next)),
        }
    }
    Ok(None)
}

fn claim_sksm_wn<'a>(
    fw: &Firmware, vm: &'a Vm, words: &WnWords, since: &mut Option<u64>, from_kick: bool,
    wait_ms: u32, db: &mut KickDoorbells<'_>,
) -> Result<WnClaimed<'a>> {
    loop {
        let seen = fw.progress_observe();
        if let Some((idx, word)) = words.claim_with(|next| vm.claim_sksm_wn(next)) {
            *since = None;
            return Ok(WnClaimed::Claimed(WnClaim { vm, idx, word }));
        }
        if !fw.is_healthy() { return Err(EIO); }
        let now = shim::timer_ns();
        let start = *since.get_or_insert(now);
        let waited = now.saturating_sub(start);
        let limit = u64::from(wait_ms) * 1_000_000;
        if consume_wait(false, from_kick, waited, limit) == ConsumeWait::TimedOut {
            *since = Some(now);
            return Err(EAGAIN);
        }
        let holder = vm.sksm_wn_holder_fence();
        if let (WnWaitOn::Holder, Some(f)) = (
            wn_wait_on(holder.as_ref().map(|f| shim::fence_is_signaled(f.raw()))), holder.as_ref(),
        ) {
            return Ok(WnClaimed::Busy(Some(f.clone())));
        }
        db.flush();
        match fw.progress_wait(seen, install_slice_ns(waited, limit)) {
            Ok(None) => continue,
            Ok(Some(f)) => { fw.request_event_pass(); return Ok(WnClaimed::Busy(Some(f))); }
            Err(_) => return Ok(WnClaimed::Busy(None)),
        }
    }
}

/// # Safety
/// `ctx_cpu` must point to the 48 KiB WriteCombined context object (`SksmContext`) and
/// `wn_idx < 63`.
unsafe fn init_sksm_work_node_wc(
    ctx_cpu: *mut u8, ctx_gpu_va: u64, wn_idx: usize, wn_word: u32, kicks: u32,
) {
    let wn_off = 0x4000 + wn_idx * 0x100;
    let wn_cnt_off = 0x8200 + wn_idx * 0x40;
    // SAFETY: Caller guarantees `ctx_cpu` covers `0xc000` bytes and `wn_idx < 63`.
    unsafe {
        let wn_ptr = ctx_cpu.add(wn_off);
        shim::zero_region(wn_ptr, 0xc8, false);
        core::ptr::write_volatile(wn_ptr.cast::<u64>(), (ctx_gpu_va + wn_cnt_off as u64).to_le());
        core::ptr::write_volatile(wn_ptr.add(0x08).cast::<u32>(), wn_word.to_le());
        core::ptr::write_volatile(wn_ptr.add(0x0c).cast::<u32>(), 0u32);
        core::ptr::write_volatile(wn_ptr.add(0x10).cast::<u32>(), 0x50u32.to_le());
        let wn_cnt = ctx_cpu.add(wn_cnt_off).cast::<u32>();
        core::ptr::write_volatile(wn_cnt, 0u32);
        shim::dsb_sy();
        core::ptr::write_volatile(wn_cnt, kicks.to_le());
        shim::dsb_sy();
    }
}

/// # Safety
/// As [`init_sksm_work_node_wc`].
unsafe fn publish_sksm_work_node_wc(
    ctx_cpu: *mut u8, ctx_gpu_va: u64, wn_idx: usize, wn_word: u32, kicks: u32, shared: Option<u32>,
) {
    let Some(count) = shared else {
        // SAFETY: as the caller's.
        unsafe { init_sksm_work_node_wc(ctx_cpu, ctx_gpu_va, wn_idx, wn_word, kicks) };
        return;
    };
    // SAFETY: Caller guarantees `ctx_cpu` covers `0xc000` bytes and `wn_idx < 63`.
    unsafe {
        let wn_cnt = ctx_cpu.add(0x8200 + wn_idx * 0x40).cast::<u32>();
        core::ptr::write_volatile(wn_cnt, count.to_le());
    }
    shim::dsb_sy();
}

/// # Safety
/// `ctx_cpu` must point to 48 KiB zeroed by `fw_alloc_wc` or `take_cached_ctx`.
unsafe fn seed_sksm_ctx_state_wc(ctx_cpu: *mut u8, ctx_gpu_va: u64) {
    let work_head_va = ctx_gpu_va + 0x8100;
    // SAFETY: Caller guarantees `ctx_cpu` covers `0xc000` bytes.
    unsafe {
        core::ptr::write_volatile(ctx_cpu.cast::<u64>(), 0x0000_0100_0000_ffffu64.to_le());
        core::ptr::write_volatile(
            ctx_cpu.add(0x0020).cast::<u64>(), 0x0002_0000_0000_0000u64.to_le(),
        );
        core::ptr::write_volatile(
            ctx_cpu.add(0x0030).cast::<u64>(), 0x0000_0000_ff00_0000u64.to_le(),
        );
        core::ptr::write_volatile(ctx_cpu.add(0x8108).cast::<u64>(), work_head_va.to_le());
        shim::dsb_sy();
    }
}

impl SksmComputeGraph {
    #[inline]
    fn layout(&self) -> SksmComputeLayout {
        SksmComputeLayout::new_for_clusters(self.is_m5, self.is_v26b123, self.clusters, self.qid)
    }
    fn client_ranges(&self) -> [(u64, u64); SKSM_COMPUTE_MAPS.len()] {
        self.layout().client_ranges()
    }
    fn pages_of(&self, obj: CompObj) -> Result<MapPages<'_>> {
        Ok(match obj {
            CompObj::KickRing => MapPages::Pages(&self.kick_ring.pages),
            CompObj::Descriptors => MapPages::Pages(&self.descriptors.pages),
            CompObj::Preempt => MapPages::Pages(&self.preempt.pages),
            CompObj::Usage => MapPages::Pages(&self.usage.pages),
            CompObj::Operand => MapPages::Pages(&self.operand.pages),
            CompObj::Pool => MapPages::Pages(
                self.bulk .as_ref() .ok_or(EINVAL)? .pool .range(0, self.pool_bytes)?,
            ),
        })
    }
    fn map_ranges(&self, vm: &Vm, with_lower: bool) -> Result {
        let lay = self.layout();
        for m in SKSM_COMPUTE_MAPS.iter() {
            map_graph_range(
                vm, &self.fw, lay.range(m.obj), m.perm(self.is_m5), with_lower && m.lower,
                self.pages_of(m.obj)?,
            )?;
        }
        Ok(())
    }
    fn map_bulk_lower(&self, vm: &Vm) -> Result {
        let lay = self.layout();
        for m in SKSM_COMPUTE_MAPS.iter().filter(|m| m.bulk && m.lower) {
            map_graph_range(
                vm, &self.fw, lay.range(m.obj), ClientPerm::None, true, self.pages_of(m.obj)?,
            )?;
        }
        Ok(())
    }
    fn free_bulk(&mut self) {
        if let Some(bulk) = self.bulk.take() {
            let ranges = self.layout().bulk_lower_ranges();
            release_after_unmap(|| self.fw.unmap_lower_ranges(&ranges), bulk);
            self.bulk_scrub.dropped();
        }
    }
    fn begin_bulk_scrub(&mut self) -> Option<BulkScrubJob> {
        let mem = self.bulk.as_ref()?.pool.clone();
        let gen = self.bulk_scrub.begin()?;
        Some(BulkScrubJob {
            gen, mem, pool: SksmPoolLayout::new(self.is_m5, false, self.pool_gva),
            pool_bytes: self.pool_bytes,
        })
    }
    fn restore_bulk(&mut self, ddev: &AuroraDrmDevice<kernel::drm::Registered>, vm: &Vm) -> Result {
        if self.bulk.is_some() { return Ok(()); }
        self.bulk = Some(SksmComputeBulk::new(ddev, &self.layout())?);
        if let Err(e) = self.map_bulk_lower(vm) { self.free_bulk(); return Err(e); }
        self.bulk_scrub.fresh();
        self.fw.sync_and_tlbi_fw();
        Ok(())
    }
    pub(crate) fn unbind_vm(&mut self, vm: &Vm) {
        vm.unmap_internal_ranges(&self.client_ranges());
        if let Some(p) = self.grown_pool.take() {
            vm.unmap_internal_ranges(&[(p.obj.gva, p.obj.bytes)]);
        }
        if self.mapped_vm_id == vm.id {
            self.mapped_vm_id = 0;
            self.wn_since = None;
            self.room_since = None;
            self.consume_since = None;
        }
    }
    pub(crate) fn unbind_pinned_vm(&mut self) {
        if let Some(vm) = self.pinned_vm.take() {
            vm.note_asid_fence(self.fw.control_fence());
            self.unbind_vm(&vm);
        }
    }
    pub(crate) fn can_reclaim(
        &self, cur_rgen: u64, stopped: bool, was_killed: impl Fn(u64) -> bool,
    ) -> bool {
        if self.held_until_stop { return stopped; }
        let killed = self.kill_cookie != 0;
        let restarted = cur_rgen > self.quarantine_rgen;
        quarantine_settled(
            killed, killed && was_killed(self.kill_cookie),
            || self.is_drained() && self.pool_settled(), restarted, stopped,
        ) && compute_quarantine_pool_settled(
            self.is_m5, self.pool_used, || self.is_drained() && self.freelist_counters_settled(),
            restarted, stopped,
        )
    }
    fn scrub_client_state(&self) {
        zero_fw_obj(&self.preempt);
        zero_fw_obj(&self.usage);
        zero_fw_obj(&self.operand);
        if !self.is_m5 { zero_fw_obj(&self.kick_ring); zero_fw_obj(&self.descriptors); }
    }
    fn bind_vm(&mut self, vm: &Vm) -> Result {
        if self.mapped_vm_id == vm.id { return Ok(()); }
        if !self.bulk_scrub.usable() { return Err(EINVAL); }
        self.scrub_client_state();
        self.bulk_scrub.mapped();
        if !self.is_m5 { self.kick_parent.clear(); }
        self.map_ranges(vm, false)?;
        let pool = self.layout().pool();
        if self.is_m5 {
            pool.reinstall_m5(&self.fw, self.fl_slot, &self.fl_ctrl, &self.fl_state);
        } else {
            let mut submitted = [0u8; 8];
            self.fl_state.sync_for_cpu(0, 64);
            // SAFETY: `fl_state` is a 16 KiB coherent DMA page; the host submitted counter is
            // its first u64, little endian.
            unsafe { core::ptr::copy_nonoverlapping(self.fl_state.cpu, submitted.as_mut_ptr(), 8); }
            pool.reinstall_g17p_completed(
                &self.fw, self.fl_slot, &self.fl_ctrl, &self.fl_state, submitted,
            );
        }
        self.fw.sync_and_tlbi_fw();
        if self.mapped_asid != vm.asid() {
            self.needs_reconfig = true;
            self.mapped_asid = vm.asid();
        }
        self.mapped_vm_id = vm.id;
        Ok(())
    }
    #[allow(clippy::too_many_arguments)]
    fn checkout_or_create(
        ddev: &AuroraDrmDevice<kernel::drm::Registered>, fw: &Arc<Firmware>, vm: &Vm,
        spec: &ChipSpec, qid: u32, policy: &SksmPolicy, owner_pid: u32, ctx: &Arc<SksmContext>,
        stamp_slot: &Arc<StampSlot>,
    ) -> Result<KBox<Self>> {
        if let Some(mut sc) = fw.take_sksm_comp_graph(qid) {
            if !sc.bulk_scrub.usable() { sc.free_bulk(); }
            if let Err(e) = sc.restore_bulk(ddev, vm) {
                fw.return_sksm_comp_graph(sc);
                return Err(e);
            }
            if let Err(e) = sc.bind_vm(vm) {
                sc.unbind_vm(vm);
                fw.return_sksm_comp_graph(sc);
                return Err(e);
            }
            sc.set_policy(policy);
            sc.set_owner(owner_pid);
            sc.set_context(ctx);
            stamp_slot.set_base(sc.stamp_base);
            fw.register_slot(
                qid, stamp_slot.clone(), (sc.support.cpu as usize) + SKSM_SUPPORT_STAMP_OFF,
                vm.asid(), u32::MAX, Some(sksm_compute_watch(qid, sc.is_m5, ctx)),
            );
            return Ok(sc);
        }
        Self::create(ddev, fw.clone(), vm, spec, qid, policy, owner_pid, ctx, stamp_slot)
    }
    fn set_policy(&mut self, policy: &SksmPolicy) {
        if self.policy == *policy { return; }
        // SAFETY: `graph.cpu` is 48 KiB coherent DMA memory, the record its first 0xc0 bytes.
        let rec = unsafe { core::slice::from_raw_parts_mut(self.graph.cpu, 0xc0) };
        cmd::put_sksm_queue_record_policy(rec, self.is_m5, policy);
        self.graph.clean_range(0, 0xc0);
        self.policy = *policy;
        if self.is_m5 { self.m5_installed = false; }
        self.needs_reconfig = true;
    }
    fn set_owner(&mut self, owner_pid: u32) {
        if self.owner_pid == owner_pid { return; }
        // SAFETY: `graph.cpu` is 48 KiB coherent DMA memory, the record its first 0xc0 bytes.
        let rec = unsafe { core::slice::from_raw_parts_mut(self.graph.cpu, 0xc0) };
        cmd::put_sksm_queue_record_owner(rec, self.is_m5, owner_pid);
        self.graph.clean_range(0, 0xc0);
        self.owner_pid = owner_pid;
        self.needs_reconfig = true;
    }
    fn set_context(&mut self, ctx: &Arc<SksmContext>) {
        ctx.note_qid(self.qid);
        if Arc::ptr_eq(self.ctx.current(), ctx) { return; }
        // SAFETY: `graph.cpu` is 48 KiB coherent DMA memory, the record its first 0xc0 bytes.
        let rec = unsafe { core::slice::from_raw_parts_mut(self.graph.cpu, 0xc0) };
        cmd::put_sksm_queue_record_new_owner(
            rec, self.is_m5, ctx.work_head_va(), ctx.scheduler_va(),
        );
        self.graph.clean_range(0, 0xc0);
        drop(self.ctx.rebind(ctx.clone()));
        self.needs_reconfig = true;
    }
    #[allow(clippy::too_many_arguments)]
    fn create(
        ddev: &AuroraDrmDevice<kernel::drm::Registered>, fw: Arc<Firmware>, vm: &Vm,
        spec: &ChipSpec, qid: u32, policy: &SksmPolicy, owner_pid: u32, ctx: &Arc<SksmContext>,
        stamp_slot: &Arc<StampSlot>,
    ) -> Result<KBox<Self>> {
        let is_m5 = spec.is_m5_family();
        let is_v26b123 = spec.is_sksm_v26b123();
        let clusters = ddev.registration_data_with(|reg| reg.topo.num_clusters_total);
        let lay = SksmComputeLayout::new_for_clusters(is_m5, is_v26b123, clusters, qid);
        let (kick_gva, kick_bytes) = lay.range(CompObj::KickRing);
        let (desc_gva, desc_bytes) = lay.range(CompObj::Descriptors);
        let (preempt_gva, preempt_bytes) = lay.range(CompObj::Preempt);
        let (usage_gva, usage_bytes) = lay.range(CompObj::Usage);
        let (operand_gva, operand_bytes) = lay.range(CompObj::Operand);
        let pool = lay.pool();
        let pool_gva = pool.gva;
        let bulk = SksmComputeBulk::new(ddev, &lay)?;
        let kick_ring = fw.alloc_fw_obj_with_lower_wc_nosync(kick_bytes as usize, kick_gva)?;
        let desc_slots = lay.desc_slots();
        let descriptors =
            fw.alloc_fw_obj_with_lower_wc_fw_cached_nosync(desc_bytes as usize, desc_gva, !is_m5)?;
        let graph = fw.alloc_fw_obj_wc_nosync(0xc000, false)?;
        let support = fw.alloc_fw_obj_wc_nosync(if is_m5 { PAGE_SIZE } else { 0xc000 }, false)?;
        let records = fw.alloc_fw_obj_wc_nosync(SKSM_COMP_REC_SLOTS * SKSM_COMP_REC_STRIDE, false)?;
        let m5_ticks = if is_m5 {
            Some(fw.alloc_fw_obj_wc_nosync(SKSM_COMP_REC_SLOTS * 16, true)?)
        } else { None };
        let cfg_records = if is_m5 {
            Some(fw.alloc_fw_obj_wc_fw_cached_nosync(SKSM_COMP_CFG_BYTES)?)
        } else { None };
        let preempt = fw.alloc_fw_obj_with_lower_wc_nosync(preempt_bytes as usize, preempt_gva)?;
        let usage = fw.alloc_fw_obj_with_lower_wc_nosync(usage_bytes as usize, usage_gva)?;
        let operand = fw.alloc_fw_obj_with_lower_wc_nosync(operand_bytes as usize, operand_gva)?;
        let context_high = if is_m5 { None } else { Some(fw.alloc_fw_obj_nosync(0x20000, false)?) };
        let fl_ctrl = fw.alloc_fw_obj_wc_nosync(PAGE_SIZE, true)?;
        let fl_state = fw.alloc_fw_obj_wc_nosync(PAGE_SIZE, true)?;
        let retained_charge = charge_retained(
            ddev,
            &[
                &kick_ring, &descriptors, &graph, &support, &records, &preempt, &usage, &operand,
                &fl_ctrl, &fl_state,
            ],
            &[context_high.as_ref(), cfg_records.as_ref()],
        );
        let fl_slot = qid + 1;
        let scheduler_va = ctx.scheduler_va();
        let work_head_va = ctx.work_head_va();
        ctx.note_qid(qid);
        // SAFETY: `support` is 16 KiB (M5) or 48 KiB (G17P).
        unsafe {
            let ss = core::slice::from_raw_parts_mut(support.cpu, support.size);
            if !is_m5 {
                let sva = support.gpu_va;
                put_u64(ss, 0x000, sva + PAGE_SIZE as u64);
                put_u64(ss, 0x100, sva + PAGE_SIZE as u64 + 4);
                put_u32(ss, 0x110, 0x50);
                put_u32(ss, PAGE_SIZE + 4, 1);
            }
        }
        support.clean_all();
        let gva = graph.gpu_va;
        // SAFETY: `graph` is 48 KiB coherent DMA memory.
        unsafe {
            let gs = core::slice::from_raw_parts_mut(graph.cpu, 0xc000);
            seed_pointer_blocks(gs, [0x0100, SKSM_GRAPH_CURSORS_OFF], is_v26b123);
            put_u64(gs, 0x0208, gva + 0x0200);
            cmd::encode_sksm_queue_record(
                &mut gs[0x0000..0x00c0], is_m5, gva + SKSM_GRAPH_CURSORS_OFF as u64,
                gva + SKSM_GRAPH_ITEMS_OFF as u64, work_head_va, scheduler_va, policy, owner_pid,
            );
        }
        graph.clean_all();
        let sleep_epoch = fw.sleep_epoch();
        let mut g = KBox::<Self>::new_uninit(GFP_KERNEL)?.write(Self {
            fw, _retained_charge: retained_charge, qid, is_m5, is_v26b123, clusters, registered: None,
            registered_sleep_epoch: sleep_epoch,
            mapped_vm_id: 0, mapped_asid: vm.asid(), stamp_base: 0, last_reset_gen: 0,
            needs_reconfig: false, needs_steady_cfg: false, kick_ring, kick_gva, descriptors,
            desc_gva, graph, support, records, cfg_records, m5_ticks,
            ctx: ContextBinding::new(ctx.clone()), preempt, preempt_gva, usage, usage_gva, operand,
            operand_gva, context_high, fl_ctrl, fl_state, bulk: Some(bulk),
            bulk_scrub: BulkScrub::default(), pool_gva, pool_bytes: pool.total, grown_pool: None,
            grown_pool_last_pub_ns: 0,
            fl_slot, fl_gen: 1, pool_used: false, item_prod: 0, desc_slots,
            rec_item_end: [None; SKSM_COMP_REC_SLOTS], desc_item_end: [None; SKSM_COMP_DESC_SLOTS],
            last_target_stamp: None, submitted: 0, wn_since: None, room_since: None,
            m5_installed: false, m5_install_end: None, consume_since: None, policy: *policy,
            owner_pid, started: 0, kick_parent: KickParent::none(), kill_cookie: 0,
            quarantine_rgen: 0, pinned_vm: None, quarantine_claim: None, held_until_stop: false,
        });
        if let Err(e) = g.map_ranges(vm, true) { g.unbind_vm(vm); return Err(e); }
        g.mapped_vm_id = vm.id;
        pool.install(&g.fw, fl_slot, &g.fl_ctrl, &g.fl_state);
        g.fw.sync_and_tlbi_fw();
        g.fw.register_slot(
            qid, stamp_slot.clone(), (g.support.cpu as usize) + SKSM_SUPPORT_STAMP_OFF, vm.asid(),
            u32::MAX, Some(sksm_compute_watch(qid, g.is_m5, &g.ctx)),
        );
        g.fw.register_sksm_queue(
            qid, g.graph.gpu_va, (g.graph.cpu as usize) + SKSM_GRAPH_CURSORS_OFF,
        );
        g.last_reset_gen = g.fw.reset_generation();
        Ok(g)
    }
    fn append_item(&mut self, item_va: u64) {
        let idx = (self.item_prod % SKSM_ITEM_RING_ENTRIES) as usize;
        let off = SKSM_GRAPH_ITEMS_OFF + idx * 8;
        // SAFETY: `off + 8 <= 0x8000` inside `graph`.
        unsafe {
            core::ptr::write_volatile(self.graph.cpu.add(off).cast::<u64>(), item_va.to_le());
        }
        self.item_prod = (self.item_prod + 1) % SKSM_ITEM_RING_ENTRIES;
    }
    fn publish_item_prod(&self) {
        shim::dsb_sy();
        let prod_off = SKSM_GRAPH_CURSORS_OFF + cmd::sksm_pointer_prod_off(self.is_v26b123);
        // SAFETY: `prod_off + 4 <= 0xc000` inside `graph`.
        unsafe {
            core::ptr::write_volatile(
                self.graph.cpu.add(prod_off).cast::<u32>(), self.item_prod.to_le(),
            );
        }
        shim::dsb_sy();
    }
    fn read_item_done(&self) -> u32 {
        // SAFETY: `SKSM_GRAPH_CURSORS_OFF` is inside `graph`.
        unsafe {
            u32::from_le(core::ptr::read_volatile(
                self.graph.cpu.add(SKSM_GRAPH_CURSORS_OFF).cast::<u32>(),
            ))
        }
    }
    fn slot_consumed(&self, dslot: usize, rslot: usize) -> bool {
        let done = self.read_item_done();
        let ok = |need: Option<u32>| {
            need.is_none_or(|end| sksm_item_consumed(self.item_prod, done, end))
        };
        ok(self.desc_item_end[dslot]) && ok(self.rec_item_end[rslot])
    }
    fn ticks(&self, rslot: usize) -> (*mut u8, u64) {
        match &self.m5_ticks {
            // SAFETY: `rslot < SKSM_COMP_REC_SLOTS`, so `rslot * 16 + 16 <= m5_ticks.size`.
            Some(t) => (unsafe { t.cpu.add(rslot * 16) }, t.gpu_va + (rslot * 16) as u64),
            None => {
                let at = rslot * SKSM_COMP_REC_STRIDE + SKSM_REC_TS_OFF;
                // SAFETY: `rslot < SKSM_COMP_REC_SLOTS`, so `at + 0x10 <= records.size`.
                (unsafe { self.records.cpu.add(at) }, self.records.gpu_va + at as u64)
            }
        }
    }
    fn cfg_record(&self, rslot: usize) -> (*mut u8, u64) {
        let (obj, off) = match (sksm_comp_cfg_at(self.is_m5, rslot), &self.cfg_records) {
            (CompCfgAt::Cached(off), Some(cfg)) => (cfg, off),
            (CompCfgAt::Records(off), _) => (&self.records, off),
            (CompCfgAt::Cached(_), None) => (&self.records, rslot * SKSM_COMP_REC_STRIDE),
        };
        // SAFETY: `rslot < SKSM_COMP_REC_SLOTS`, so `off + SKSM_QUEUE_CONFIG_BYTES <= obj.size`.
        (unsafe { obj.cpu.add(off) }, obj.gpu_va + off as u64)
    }
    fn pool_blocks(&self) -> usize {
        self.grown_pool.as_ref().map_or(self.layout().pool().blocks, |p| p.blocks)
    }
    fn install_pool_unlocked(
        &mut self, vm_id: u32, asid: u32, obj: &mut Option<GrownObj>, blocks: usize,
        pool: SksmPoolLayout,
    ) -> Result<Option<GrownPool>> {
        if self.mapped_vm_id != vm_id { return Err(EINVAL); }
        if self.pool_blocks() >= blocks { return Ok(None); }
        if !self.is_drained() || !self.pool_settled() { return Err(EAGAIN); }
        if self.pool_used {
            if !self.ctx.release_freelist(self.fl_gen, self.fl_slot) { return Err(EIO); }
            self.fl_gen = next_freelist_gen(self.fl_gen);
            self.needs_reconfig |= !self.is_m5;
            self.pool_used = false;
        }
        let obj = obj.take().ok_or(EINVAL)?;
        if self.is_m5 {
            pool.reinstall_m5(&self.fw, self.fl_slot, &self.fl_ctrl, &self.fl_state);
            self.fw.sync_and_tlbi_fw();
            self.fw.log_m5_compute_pool_grown(self.qid, asid, blocks, obj.gva);
        } else {
            pool.reinstall_g17p(&self.fw, self.fl_slot, &self.fl_ctrl, &self.fl_state);
            self.fw.sync_and_tlbi_fw();
        }
        self.grown_pool_last_pub_ns = fence::now_ns();
        Ok(self.grown_pool.replace(GrownPool { obj, blocks }))
    }
    fn vacate_grown_pool(&mut self) -> Option<GrownPool> {
        if self.grown_pool.is_none() || self.is_m5 { return None; }
        if !self.is_drained() || !self.pool_settled() { return None; }
        if self.pool_used {
            if !self.ctx.release_freelist(self.fl_gen, self.fl_slot) { return None; }
            self.fl_gen = next_freelist_gen(self.fl_gen);
            self.needs_reconfig = true;
            self.pool_used = false;
        }
        self.restore_default_pool();
        self.grown_pool.take()
    }
    fn restore_default_pool(&mut self) {
        if self.grown_pool.is_none() { return; }
        let pool = self.layout().pool();
        if self.is_m5 {
            pool.reinstall_m5(&self.fw, self.fl_slot, &self.fl_ctrl, &self.fl_state);
        } else { pool.reinstall_g17p(&self.fw, self.fl_slot, &self.fl_ctrl, &self.fl_state); }
        self.fw.sync_and_tlbi_fw();
    }
    fn reset_for_pool(&mut self) {
        self.fl_gen = next_freelist_gen(self.fl_gen);
        self.pool_used = false;
        self.rec_item_end = [None; SKSM_COMP_REC_SLOTS];
        self.desc_item_end = [None; SKSM_COMP_DESC_SLOTS];
        self.needs_reconfig = true;
        self.restore_default_pool();
    }
    pub(crate) fn leave_quarantine(mut g: KBox<Self>, fw: &Firmware, stopped: bool) {
        let qid = g.qid;
        match quarantine_exit(stopped, || g.items_consumed()) {
            QuarantineExit::Free => {
                fw.finish_slot(qid);
                g.unbind_pinned_vm();
                drop(g);
                fw.free_qid(qid);
            }
            QuarantineExit::Keep => fw.quarantine_sksm_comp_graph(g),
            QuarantineExit::Recycle => {
                if g.pool_used && !g.ctx.release_freelist(g.fl_gen, g.fl_slot) {
                    g.held_until_stop = true;
                    fw.quarantine_sksm_comp_graph(g);
                    return;
                }
                fw.finish_slot(qid);
                g.reset_for_pool();
                g.unbind_pinned_vm();
                g.last_target_stamp = None;
                g.kill_cookie = 0;
                drop(g.quarantine_claim.take());
                drop(g.ctx.consumed());
                fw.return_sksm_comp_graph(g);
                fw.release_killed_sched_page(qid);
                fw.free_qid(qid);
            }
        }
    }
    fn is_drained(&self) -> bool {
        if self.submitted == 0 { return true; }
        if !self.items_consumed() { return false; }
        let Some(target) = self.last_target_stamp else { return true; };
        target_stamp_drained(self.stored_stamp(), Some(target), self.is_m5)
    }
    fn freelist_counters_settled(&self) -> bool {
        let completed_off = if self.is_m5 && !self.fw.spec().is_j813_forms() { 0x74 } else { 0x54 };
        let read_completed = || -> [u8; 8] {
            let mut bytes = [0u8; 8];
            self.fl_ctrl.sync_for_cpu(0x40, 64);
            // SAFETY: `fl_ctrl` is a 16 KiB coherent DMA page; `completed_off + 8 <= 0x80`.
            unsafe {
                let ptr = self.fl_ctrl.cpu.add(completed_off);
                for (i, b) in bytes.iter_mut().enumerate() {
                    *b = core::ptr::read_volatile(ptr.add(i));
                }
            }
            bytes
        };
        self.fl_state.sync_for_cpu(0, 64);
        // SAFETY: `fl_state` is a 16 KiB coherent DMA page; offset 0 holds the u64 submitted count.
        let submitted = unsafe {
            u64::from_le(core::ptr::read_volatile(self.fl_state.cpu.cast::<u64>()))
        };
        core::sync::atomic::fence(Ordering::Acquire);
        let first = read_completed();
        core::sync::atomic::fence(Ordering::Acquire);
        let second = read_completed();
        core::sync::atomic::fence(Ordering::Acquire);
        u64::from_le_bytes(first) == submitted && second == first
    }
    fn pool_settled(&self) -> bool {
        self.is_m5 || !self.pool_used || self.freelist_counters_settled()
    }
    fn items_consumed(&self) -> bool {
        self.graph.sync_for_cpu(SKSM_GRAPH_CURSORS_OFF, 0x80);
        // SAFETY: `SKSM_GRAPH_CURSORS_OFF + 0x80 <= 0xc000`.
        unsafe {
            let done = u32::from_le(core::ptr::read_volatile(
                self.graph.cpu.add(SKSM_GRAPH_CURSORS_OFF).cast::<u32>(),
            ));
            let read = u32::from_le(core::ptr::read_volatile(
                self.graph .cpu .add(SKSM_GRAPH_CURSORS_OFF + 0x30) .cast::<u32>(),
            ));
            done == self.item_prod && read == self.item_prod
        }
    }
    fn stored_stamp(&self) -> u32 {
        self.support.sync_for_cpu(SKSM_SUPPORT_STAMP_OFF, 64);
        // SAFETY: `SKSM_SUPPORT_STAMP_OFF + 4 <= PAGE_SIZE`.
        unsafe {
            u32::from_le(core::ptr::read_volatile(
                self.support.cpu.add(SKSM_SUPPORT_STAMP_OFF).cast::<u32>(),
            ))
        }
    }
    fn fault_pending(&self, fault: Option<u32>) -> bool {
        let Some(target) = self.last_target_stamp else { return false; };
        fault.is_some() && self.submitted != 0
            && compute_fault_pending(fault, self.items_consumed(), self.stored_stamp(), target)
    }
}

pub(crate) fn target_stamp_drained(cur: u32, target: Option<u32>, is_m5: bool) -> bool {
    target.is_none_or(|t| crate::target::stamp_passed(cur, t, is_m5))
}

pub(crate) const fn compute_fault_pending(
    fault: Option<u32>, consumed: bool, stored: u32, target: u32,
) -> bool {
    let Some(fault) = fault else { return false; };
    let witness = if crate::fence::stamp_newer(fault, stored) { fault } else { stored };
    !(consumed && (target == 0 || witness.wrapping_sub(target) < 0x8000_0000))
}

impl PooledGraph for SksmComputeGraph {
    fn warm(&self) -> bool { self.bulk.is_some() }
    fn named_asid(&self) -> u32 { self.mapped_asid }
    fn firmware_done(&self) -> bool { self.is_drained() }
    fn shrink(&mut self) { self.free_bulk(); }
    fn scrub_pending(&self) -> bool { self.bulk.is_some() && self.bulk_scrub.pending() }
    fn begin_scrub(&mut self) -> Option<BulkScrubJob> { self.begin_bulk_scrub() }
    fn finish_scrub(&mut self, gen: u32, ok: bool) { self.bulk_scrub.finish(gen, ok); }
}

impl Drop for SksmComputeGraph {
    fn drop(&mut self) {
        self.fw.finish_slot(self.qid);
        self.unbind_pinned_vm();
        self.fw.unregister_sksm_queue(self.qid);
        self.fw.unmap_lower_ranges(&self.layout().lower_ranges());
    }
}

pub(crate) struct SksmRenderGraph {
    fw: Arc<Firmware>,
    _retained_charge: gem::MemReservation,
    pub(crate) slot_id: u32,
    is_m5: bool,
    g17p_compact: bool,
    is_v26b123: bool,
    has_gtp: bool,
    pb_initialized: bool,
    mapped_vm_id: u32,
    mapped_asid: u32,
    stamp_base: u64,
    last_reset_gen: u64,
    needs_reconfig: bool,
    ta_qid: u32,
    pub(crate) fs_qid: u32,
    pb_slot: u32,
    pb_token: u64,
    fl_slot: u32,
    fl_gen: u64,
    ta_kick_ring: FwObj,
    ta_kick_gva: u64,
    fs_kick_ring: FwObj,
    fs_kick_gva: u64,
    descriptors: FwObj,
    template: Option<KVBox<template::TemplateSlot>>,
    desc_gva: u64,
    queues: FwObj,
    previous_queues: Option<FwObj>,
    binding_start: u64,
    ta_qva: u64,
    fs_qva: u64,
    ta_support: FwObj,
    fs_support: FwObj,
    records: FwObj,
    pub(crate) ctx: ContextBinding<Arc<SksmContext>>,
    pb_graph: Arc<FwObj>,
    pb_page_list_client: u64,
    pb_layout: cmd::PbLayout,
    metrics: FwObj,
    metrics_client_gva: u64,
    pb_scratch_gva: u64,
    pb_discard_gva: u64,
    tvb_gva: u64,
    tvb_blocks: usize,
    tvb_blk_bytes: usize,
    tvb_stride: u64,
    tvb_growth: Arc<Mutex<tvb::Growth>>,
    tvb_published: bool,
    tvb_deferred: Option<Instant<Monotonic>>,
    mesh_storage: Option<GrownObj>,
    state_gva: u64,
    target_rec_gva: u64,
    target_bytes: usize,
    tpc_gva: u64,
    targets: SksmTargets,
    fl_ctrl: FwObj,
    fl_state: FwObj,
    bulk: Option<SksmRenderBulk>,
    bulk_scrub: BulkScrub,
    rpool_bytes: usize,
    plan_pool: Option<GrownPool>,
    plan_pool_used: bool,
    ta_item_prod: u32,
    fs_item_prod: u32,
    ta_rec_item_end: [Option<u32>; SKSM_RENDER_REC_SLOTS],
    fs_rec_item_end: [Option<u32>; SKSM_RENDER_REC_SLOTS],
    last_target_stamp: Option<u32>,
    submitted: u64,
    wn_since: Option<u64>,
    room_since: Option<u64>,
    obj_pred: u32,
    m5_installed: bool,
    m5_install_end: Option<((u32, u32), u64, u64)>,
    consume_since: Option<u64>,
    policy: SksmPolicy,
    owner_pid: u32,
    started: u8,
    registered: Option<u8>,
    registered_sleep_epoch: u64,
    cluster_affinity: u32,
    aux_fb_dirty: [bool; SKSM_RENDER_SLOTS_MAX],
    kill_cookie: u64,
    quarantine_rgen: u64,
    pinned_vm: Option<Arc<Vm>>,
    quarantine_claim: Option<QuotaClaim>,
    pub(crate) held_until_stop: bool,
    _qids: RenderQids,
}

struct SksmRenderBulk {
    state_obj: FwObj,
    pb_aux: PinnedPages,
    tvb: PinnedPages,
    target_rec: FwObj,
    target: PinnedPages,
    rpool: Option<PinnedPages>,
    _charge: gem::MemReservation,
}

impl SksmRenderBulk {
    fn new(
        ddev: &AuroraDrmDevice<kernel::drm::Registered>, fw: &Firmware, lay: &SksmRenderLayout,
    ) -> Result<Self> {
        let charge = ddev.registration_data_with(|reg| {
            gem::MemReservation::kernel(&reg.ledger, lay.pinned_bytes() as u64)
        });
        let dev = {
            let bound_dev: &Device<Bound> = ddev.as_ref().as_ref();
            bound_dev.as_raw()
        };
        let (state_gva, state_bytes) = lay.range(RendObj::State);
        let state_obj = fw.alloc_fw_obj_with_lower_wc_nosync(state_bytes as usize, state_gva)?;
        let pb_aux = PinnedPages::new(dev, SKSM_PB_AUX_BYTES)?;
        let tvb = PinnedPages::new(dev, lay.tvb_bytes())?;
        let (target_gva, target_rec_bytes) = lay.range(RendObj::TargetRec);
        let target_rec =
            fw.alloc_fw_obj_with_lower_wc_nosync(target_rec_bytes as usize, target_gva)?;
        let target = PinnedPages::new(dev, lay.target_bytes())?;
        let rpool = match lay.pool() {
            Some(pool) => {
                let mem = PinnedPages::new(dev, pool.total)?;
                pool.seed_tables(&mem)?;
                Some(mem)
            }
            None => None,
        };
        Ok(Self { state_obj, pb_aux, tvb, target_rec, target, rpool, _charge: charge })
    }
}

struct RenderQids {
    fw: Arc<Firmware>,
    ta: u32,
    fs: u32,
}

impl Drop for RenderQids {
    fn drop(&mut self) { self.fw.free_qid(self.ta); self.fw.free_qid(self.fs); }
}

impl SksmRenderGraph {
    #[inline]
    fn layout(&self) -> SksmRenderLayout {
        SksmRenderLayout::new_for_compact(
            self.pb_layout, self.g17p_compact, self.has_gtp,
            crate::fw::sksm_render_pair_of(self.ta_qid),
        )
    }
    fn client_ranges(&self) -> [(u64, u64); SKSM_RENDER_MAPS.len()] {
        self.layout().client_ranges()
    }
    fn lower_ranges(&self) -> [(u64, u64); SKSM_RENDER_MAPS.len()] { self.layout().lower_ranges() }
    fn pages_of(&self, obj: RendObj) -> Result<MapPages<'_>> {
        let bulk = || self.bulk.as_ref().ok_or(EINVAL);
        Ok(match obj {
            RendObj::TaKickRing => MapPages::Pages(&self.ta_kick_ring.pages),
            RendObj::FsKickRing => MapPages::Pages(&self.fs_kick_ring.pages),
            RendObj::Descriptors => MapPages::Pages(&self.descriptors.pages),
            RendObj::State => MapPages::Pages(&bulk()?.state_obj.pages),
            RendObj::PbPageList => MapPages::Pages(
                self.pb_graph .pages_slice(self.pb_layout.pages_off, self.pb_layout.page_bytes),
            ),
            RendObj::Metrics => MapPages::Pages(&self.metrics.pages),
            RendObj::PbScratch => MapPages::Pages(bulk()?.pb_aux.range(0, 4 * PAGE_SIZE)?),
            RendObj::PbDiscard => {
                MapPages::Pages(bulk()?.pb_aux.range(4 * PAGE_SIZE, 2 * PAGE_SIZE)?)
            }
            RendObj::Tvb => MapPages::Blocks {
                pages: bulk()?.tvb.pages(), n: self.tvb_blocks, blk: self.tvb_blk_bytes,
                stride: self.tvb_stride,
            },
            RendObj::TargetRec => MapPages::Pages(&bulk()?.target_rec.pages),
            RendObj::Tpc => MapPages::Pages(bulk()?.target.range(0, self.target_bytes)?),
            RendObj::Pool => match &bulk()?.rpool {
                Some(mem) => MapPages::Pages(mem.range(0, self.rpool_bytes)?),
                None => MapPages::None,
            },
        })
    }
    fn map_ranges(&self, vm: &Vm, with_lower: bool) -> Result {
        let lay = self.layout();
        for m in SKSM_RENDER_MAPS.iter() {
            let need_lower =
                m.lower || (self.is_m5 && self.g17p_compact && matches!(m.obj, RendObj::Metrics));
            map_graph_range(
                vm, &self.fw, lay.range(m.obj), m.perm(self.is_m5), with_lower && need_lower,
                self.pages_of(m.obj)?,
            )?;
        }
        Ok(())
    }
    fn map_bulk_lower(&self, vm: &Vm) -> Result {
        let lay = self.layout();
        for m in SKSM_RENDER_MAPS.iter().filter(|m| m.bulk && m.lower) {
            map_graph_range(
                vm, &self.fw, lay.range(m.obj), ClientPerm::None, true, self.pages_of(m.obj)?,
            )?;
        }
        Ok(())
    }
    fn free_bulk(&mut self) {
        if let Some(bulk) = self.bulk.take() {
            let ranges = self.layout().bulk_lower_ranges();
            release_after_unmap(|| self.fw.unmap_lower_ranges(&ranges), bulk);
            self.bulk_scrub.dropped();
        }
    }
    pub(crate) fn scrub_given_back(&mut self) {
        if self.bulk.is_none() { return; }
        let Some(gen) = self.bulk_scrub.begin() else { return; };
        let ok = self.scrub_bulk().is_ok();
        self.bulk_scrub.finish(gen, ok);
    }
    fn restore_bulk(&mut self, ddev: &AuroraDrmDevice<kernel::drm::Registered>, vm: &Vm) -> Result {
        if self.bulk.is_some() { return Ok(()); }
        let lay = self.layout();
        self.bulk = Some(SksmRenderBulk::new(ddev, &self.fw, &lay)?);
        if let Err(e) = self.map_bulk_lower(vm) { self.free_bulk(); return Err(e); }
        self.bulk_scrub.fresh();
        if self.is_m5 {
            let (tvb_blocks, tvb_blk_bytes, _) = lay.tvb_geometry();
            self.fw.sksm_install_pb_desc(
                self.pb_slot, self.pb_page_list_client,
                (tvb_blocks * (tvb_blk_bytes / 0x8000)) as u32,
            );
        }
        self.fw.sync_and_tlbi_fw();
        Ok(())
    }
    fn g17p_pool_blocks(&self) -> usize {
        self.plan_pool.as_ref().map_or(SKSM_G17P_RENDER_BLOCKS, |p| p.blocks)
    }
    fn install_render_pool_unlocked(
        &mut self, vm_id: u32, asid: u32, obj: &mut Option<GrownObj>, blocks: usize,
        pool: SksmPoolLayout,
    ) -> Result<Option<GrownPool>> {
        if self.mapped_vm_id != vm_id { return Err(EINVAL); }
        let already = if self.is_m5 {
            self.plan_pool.as_ref().is_some_and(|p| p.blocks >= blocks)
        } else { self.g17p_pool_blocks() >= blocks };
        if already { return Ok(None); }
        if self.plan_pool_used && !self.is_drained() { return Err(EAGAIN); }
        if self.plan_pool_used {
            if !self.ctx.release_freelist(self.fl_gen, self.fl_slot) { return Err(EIO); }
            self.fl_gen = next_freelist_gen(self.fl_gen);
            self.needs_reconfig = true;
        }
        let obj = obj.take().ok_or(EINVAL)?;
        let gva = obj.gva;
        if self.is_m5 {
            if self.plan_pool.is_some() {
                pool.reinstall_m5(&self.fw, self.fl_slot, &self.fl_ctrl, &self.fl_state);
            } else {
                let mut submitted = [0u8; 8];
                self.fl_state.sync_for_cpu(0, 64);
                // SAFETY: `fl_state` is a 16 KiB coherent DMA page; the host counter is at +0.
                unsafe {
                    core::ptr::copy_nonoverlapping(self.fl_state.cpu, submitted.as_mut_ptr(), 8);
                }
                pool.reinstall_m5_completed(
                    &self.fw, self.fl_slot, &self.fl_ctrl, &self.fl_state, submitted,
                );
            }
            self.fw.sync_and_tlbi_fw();
            self.fw.log_m5_render_pool_grown(self.fs_qid, asid, blocks, gva);
        } else {
            pool.reinstall_g17p(&self.fw, self.fl_slot, &self.fl_ctrl, &self.fl_state);
            self.fw.sync_and_tlbi_fw();
        }
        let old = self.plan_pool.replace(GrownPool { obj, blocks });
        self.plan_pool_used = false;
        Ok(old)
    }
    fn plan_pool_holds(&self, geometry: &PoolGeometry) -> bool {
        self.plan_pool.as_ref().is_some_and(|p| p.blocks >= geometry.blocks)
    }
    fn publish_tvb(&self, vm: &Arc<Vm>) {
        self.fw.register_tvb(
            self.pb_slot,
            tvb::Owner {
                token: self.pb_token, asid: self.mapped_asid, generation: vm.asid_generation(),
                vm: vm.clone(), pb: self.pb_graph.clone(), pb_layout: self.pb_layout,
                growth: self.tvb_growth.clone(),
            },
        );
    }
    fn unpublish_tvb(&mut self) {
        if self.tvb_published {
            let _growth = self.tvb_growth.lock();
            self.fw.unregister_tvb(self.pb_slot, self.pb_token);
            self.tvb_published = false;
        }
    }
    pub(crate) fn unbind_vm(&mut self, vm: &Vm) {
        self.unpublish_tvb();
        vm.unmap_internal_ranges(&self.client_ranges());
        self.targets.release(vm);
        let growth = core::mem::take(&mut *self.tvb_growth.lock());
        for ext in growth.exts { ext.discard(vm); }
        if let Some(pool) = self.plan_pool.take() {
            vm.unmap_internal_ranges(&[(pool.obj.gva, pool.obj.bytes)]);
        }
        self.plan_pool_used = false;
        if let Some(storage) = self.mesh_storage.take() { storage.discard(vm); }
        if self.mapped_vm_id == vm.id {
            self.mapped_vm_id = 0;
            self.wn_since = None;
            self.room_since = None;
            self.consume_since = None;
        }
    }
    fn support_stamps(&self) -> (u32, u32) {
        self.ta_support.sync_for_cpu(SKSM_SUPPORT_STAMP_OFF, 64);
        self.fs_support.sync_for_cpu(SKSM_SUPPORT_STAMP_OFF, 64);
        // SAFETY: `ta_support` & `fs_support` are PAGE_SIZE coherent DMA pages and
        // `SKSM_SUPPORT_STAMP_OFF + 64 <= PAGE_SIZE`.
        unsafe {
            (
                u32::from_le(core::ptr::read_volatile(
                    self.ta_support .cpu .add(SKSM_SUPPORT_STAMP_OFF) .cast::<u32>(),
                )),
                u32::from_le(core::ptr::read_volatile(
                    self.fs_support .cpu .add(SKSM_SUPPORT_STAMP_OFF) .cast::<u32>(),
                )),
            )
        }
    }
    fn mesh_storage_register_noalloc(&self) -> Result<u64> {
        let storage = self.mesh_storage.as_ref().ok_or(ENOMEM)?;
        Ok((storage.gva & 0xffff_ffff_ffff) | (crate::target::MESH_STORAGE_CHUNKS << 48))
    }
    const M5_PB_PEAK_PAGES: usize = 0x340;
    const M5_PB_RESET: usize = 0x360;
    fn m5_pb_word(&self, off: usize) -> u32 {
        // SAFETY: aligned words of the M5 PB control, kept by this graph.
        unsafe { u32::from_le(core::ptr::read_volatile(self.pb_graph.cpu.add(off).cast::<u32>())) }
    }
    fn m5_inventory(&self) -> [u32; 4] {
        [0x300, 0x304, 0x308, Self::M5_PB_RESET].map(|o| self.m5_pb_word(o))
    }
    fn idle_heap_target(&self) -> Option<usize> {
        if !self.is_drained() { return None; }
        let peak = self.m5_pb_word(Self::M5_PB_PEAK_PAGES);
        self.pb_layout.m5_idle_target(peak, self.tvb_blocks)?;
        let blocks = self.tvb_blocks + self.tvb_growth.try_lock()?.grown;
        let target = self.pb_layout.m5_idle_target(peak, blocks)?;
        if self.tvb_deferred.is_some_and(|t| Instant::<Monotonic>::now() - t < TVB_GROWTH_RETRY) {
            return None;
        }
        Some(target)
    }
    fn install_idle_heap(
        &self, blocks: usize, added: impl ExactSizeIterator<Item = u64>, read: usize,
    ) {
        let base = self.pb_graph.cpu;
        let layout = self.pb_layout;
        let off = layout.pages_off;
        // SAFETY: the private state and block table end at the first client page.
        let header = unsafe { core::slice::from_raw_parts_mut(base, off) };
        let (total, pages) = layout.m5_idle_heap(header, blocks, added, read, |i, p| {
            // SAFETY: every inventory slot has space for all its aligned page words.
            unsafe { core::ptr::write_volatile(base.add(off + i * 4).cast::<u32>(), p.to_le()) }
        });
        self.pb_graph.clean_range(0, 0xc0);
        self.pb_graph.clean_range(0x4000, layout.slots * 8);
        self.pb_graph.clean_range(off, layout.page_bytes);
        shim::dsb_sy();
        put_u32(header, 0x300, total);
        self.pb_graph.clean_range(0x300, 64);
        shim::dsb_sy();
        put_u32(header, 0x304, total);
        self.pb_graph.clean_range(0x300, 64);
        shim::dsb_sy();
        self.fw.sksm_install_pb_desc(self.pb_slot, self.pb_page_list_client, pages);
    }
    fn g17p_auto_tvb_target(&self) -> Option<usize> {
        let blocks = self.tvb_blocks + self.tvb_growth.lock().grown;
        if blocks >= cmd::G17P_PB_NORMAL_BLOCKS { return None; }
        let since_bind = self.submitted.wrapping_sub(self.binding_start);
        if since_bind == 0 || (since_bind >= 8 && since_bind % 8 != 0) { return None; }
        if self.tvb_deferred.is_some_and(|t| Instant::<Monotonic>::now() - t < TVB_GROWTH_RETRY) {
            return None;
        }
        self.pb_graph.sync_for_cpu(cmd::G17P_PB_MAX_PAGES_OFF, 64);
        // SAFETY: `pb_graph` covers `G17P_PB_CONTROL + 0x80`; firmware writes `max_pages` at +0x40.
        let used_pages = unsafe {
            u32::from_le(core::ptr::read_volatile(
                self.pb_graph .cpu .add(cmd::G17P_PB_MAX_PAGES_OFF) .cast::<u32>(),
            ))
        };
        g17p_tvb_auto_target(used_pages as usize, blocks)
    }
    fn tvb_growth(
        &mut self, ddev: &AuroraDrmDevice<kernel::drm::Registered>, required: usize,
        mandatory: bool,
    ) -> TvbStep {
        let blocks = self.tvb_blocks + self.tvb_growth.lock().grown;
        if blocks >= required { return TvbStep::Hold; }
        let idle = self.is_drained();
        let now = Instant::<Monotonic>::now();
        let deferred = self.tvb_deferred.is_some_and(|t| now - t < TVB_GROWTH_RETRY);
        let bytes = ((required - blocks) * self.tvb_blk_bytes) as u64;
        let admitted = (idle && mandatory) || ddev.registration_data_with(|reg| {
                let limit = reg.ledger.device_limit();
                reg.ledger.device_used().saturating_add(bytes) <= limit - limit / 8
            });
        let step = if mandatory { tvb_step(blocks, required, idle, deferred, admitted) } else {
            tvb_auto_step(blocks, required, idle, deferred, admitted)
        };
        if step == TvbStep::Defer { self.tvb_deferred = Some(now); }
        step
    }
    fn install_tvb_growth(&self, blocks: usize, added: &[u64], idle: bool) -> Result {
        let size = self.pb_graph.size;
        self.pb_graph.sync_for_cpu(cmd::G17P_PB_CONTROL, 64);
        self.pb_graph.sync_for_cpu(cmd::G17P_PB_BLOCK_TABLE, cmd::G17P_PB_BLOCK_SLOTS * 8);
        // SAFETY: `pb_graph` is the G17P PB graph `create` encoded, `size` bytes; this queue holds
        // the pair. The block table and control are read as firmware last wrote them.
        let pb = unsafe { core::slice::from_raw_parts_mut(self.pb_graph.cpu, size) };
        let grown = cmd::encode_sksm_pb_growth(pb, blocks, added, idle)?;
        self.pb_graph.clean_range(cmd::G17P_PB_BLOCK_TABLE, cmd::G17P_PB_BLOCK_SLOTS * 8);
        if grown.pages.is_some() {
            self.pb_graph.clean_range(0, 0xc0);
            self.pb_graph.clean_range(cmd::G17P_PB_PAGE_LIST, self.pb_layout.page_bytes);
        }
        shim::dsb_sy();
        put_u32(pb, cmd::G17P_PB_CONTROL, grown.total);
        self.pb_graph.clean_range(cmd::G17P_PB_CONTROL, 64);
        shim::dsb_sy();
        put_u32(pb, cmd::G17P_PB_CONTROL + 4, grown.total);
        self.pb_graph.clean_range(cmd::G17P_PB_CONTROL, 64);
        shim::dsb_sy();
        if let Some(pages) = grown.pages {
            self.fw.sksm_install_pb_desc(self.pb_slot, self.pb_page_list_client, pages);
        }
        Ok(())
    }
    #[inline]
    fn records_in_use(&self, bulk: &SksmRenderBulk) -> (u64, *mut u8, usize) {
        self.targets.records().unwrap_or((
            self.target_rec_gva, bulk.target_rec.cpu, bulk.target_rec.size,
        ))
    }
    #[inline]
    fn tpc_in_use(&self) -> u64 { self.targets.tpc_va().unwrap_or(self.tpc_gva) }
    pub(crate) fn unbind_pinned_vm(&mut self) {
        if let Some(vm) = self.pinned_vm.take() {
            vm.note_asid_fence(self.fw.control_fence());
            self.unbind_vm(&vm);
        }
    }
    pub(crate) fn can_reclaim(
        &self, cur_rgen: u64, stopped: bool, was_killed: impl Fn(u64) -> bool,
    ) -> bool {
        if self.held_until_stop { return stopped; }
        let killed = self.kill_cookie != 0;
        quarantine_settled(
            killed, killed && was_killed(self.kill_cookie), || self.is_drained(),
            cur_rgen > self.quarantine_rgen, stopped,
        )
    }
    pub(crate) fn qids(&self) -> [u32; 2] { [self.ta_qid, self.fs_qid] }
    fn scrub_bulk(&self) -> Result {
        let bulk = self.bulk.as_ref().ok_or(EINVAL)?;
        bulk.pb_aux.zero(0, SKSM_PB_AUX_BYTES)?;
        bulk.tvb.zero(0, self.tvb_blocks * self.tvb_blk_bytes)?;
        bulk.target.zero(0, self.target_bytes)?;
        if let (Some(pool), Some(mem)) = (self.layout().pool(), &bulk.rpool) {
            mem.zero(pool.table_bytes, self.rpool_bytes.saturating_sub(pool.table_bytes))?;
            pool.reseed_tables(mem)?;
        }
        zero_fw_obj(&bulk.state_obj);
        zero_fw_obj(&bulk.target_rec);
        Ok(())
    }
    fn scrub_retained(&mut self) {
        if self.is_m5 {
            let parent = kick_entry_off(self.fw.qid_last_ts(self.ta_qid));
            zero_fw_obj_except(&self.ta_kick_ring, parent, 0x200);
            zero_fw_obj_except(&self.fs_kick_ring, parent, 0x200);
        } else {
            zero_fw_obj(&self.ta_kick_ring);
            zero_fw_obj(&self.fs_kick_ring);
        }
        zero_fw_obj(&self.descriptors);
        if let Some(t) = self.template.as_deref_mut() { t.forget_slots(); }
        zero_fw_obj(&self.metrics);
        let mut block_gvas = [0u64; 48];
        let n = self.tvb_blocks.min(block_gvas.len());
        for (i, bva) in block_gvas.iter_mut().take(n).enumerate() {
            *bva = self.tvb_gva + (i as u64) * self.tvb_stride;
        }
        // SAFETY: `pb_graph.cpu` covers `pb_graph.size` bytes, the PB graph `create` encoded.
        let pb = unsafe { core::slice::from_raw_parts_mut(self.pb_graph.cpu, self.pb_graph.size) };
        if self.is_m5 {
            cmd::encode_sksm_pb_page_list(pb, self.pb_layout, &block_gvas[..n]);
            self.pb_graph.clean_range(self.pb_layout.pages_off, self.pb_layout.page_bytes);
        } else {
            cmd::encode_sksm_pb_graph(
                pb, self.pb_layout, self.pb_graph.gpu_va, self.pb_page_list_client,
                self.metrics_client_gva, self.metrics.gpu_va, &block_gvas[..n], self.pb_scratch_gva,
                self.pb_discard_gva, self.pb_slot,
            );
            self.pb_graph.clean_all();
        }
    }
    fn bind_vm(&mut self, vm: &Vm) -> Result {
        if self.mapped_vm_id == vm.id { return Ok(()); }
        if !self.bulk_scrub.usable() { return Err(EINVAL); }
        self.scrub_retained();
        self.bulk_scrub.mapped();
        self.map_ranges(vm, false)?;
        if self.is_m5 {
        } else {
            let (tvb_blocks, tvb_blk_bytes, _) = self.layout().tvb_geometry();
            self.fw.sksm_install_pb_desc(
                self.pb_slot, self.pb_page_list_client,
                (tvb_blocks * (tvb_blk_bytes / 0x8000)) as u32,
            );
            if let Some(pool) = self.layout().pool() {
                pool.install(&self.fw, self.fl_slot, &self.fl_ctrl, &self.fl_state);
            }
        }
        self.fw.sync_and_tlbi_fw();
        if self.mapped_asid != vm.asid() {
            self.needs_reconfig = true;
            self.mapped_asid = vm.asid();
            self.pb_token = self.fw.next_pb_token();
        }
        self.aux_fb_dirty = [true; SKSM_RENDER_SLOTS_MAX];
        self.mapped_vm_id = vm.id;
        Ok(())
    }
    fn set_cluster_affinity(&mut self, affinity: u32) {
        if self.cluster_affinity == affinity { return; }
        // SAFETY: `pb_graph` covers the parameter buffer state, its first 0xc0 bytes.
        unsafe {
            core::ptr::write_volatile(
                self.pb_graph .cpu .add(SKSM_PB_CLUSTER_AFFINITY_OFF) .cast::<u32>(),
                affinity.to_le(),
            );
        }
        self.pb_graph.clean_range(0, 64);
        self.cluster_affinity = affinity;
    }
    #[allow(clippy::too_many_arguments)]
    fn checkout_or_create(
        ddev: &AuroraDrmDevice<kernel::drm::Registered>, fw: Arc<Firmware>, vm: &Vm,
        spec: &ChipSpec, policy: &SksmPolicy, owner_pid: u32, ctx: &Arc<SksmContext>,
        render_stamp_slot: &Arc<StampSlot>, pair: usize,
    ) -> Result<KBox<Self>> {
        let affinity = if spec.is_m5_family() {
            render_cluster_affinity(pair, crate::chip::m5_board().clusters)
        } else { 0 };
        let (slot_id, existing) = fw.checkout_sksm_render_slot()?;
        if let Some(mut sr) = existing {
            if !sr.bulk_scrub.usable() { sr.free_bulk(); }
            if let Err(e) = sr.restore_bulk(ddev, vm) {
                fw.return_sksm_render_graph(slot_id, Some(sr));
                return Err(e);
            }
            if let Err(e) = sr.bind_vm(vm) {
                sr.unbind_vm(vm);
                fw.return_sksm_render_graph(slot_id, Some(sr));
                return Err(e);
            }
            if sr.is_m5 || sr.is_v26b123 {
                sr.set_policy(policy);
                sr.set_owner(owner_pid);
                sr.set_context(ctx);
            } else if let Err(e) = sr.rebind_g17p_queues(spec, policy, owner_pid, ctx) {
                sr.unbind_vm(vm);
                fw.return_sksm_render_graph(slot_id, Some(sr));
                return Err(e);
            }
            sr.set_cluster_affinity(affinity);
            render_stamp_slot.set_base(sr.stamp_base);
            fw.register_slot(
                sr.fs_qid, render_stamp_slot.clone(),
                (sr.fs_support.cpu as usize) + SKSM_SUPPORT_STAMP_OFF, vm.asid(), sr.ta_qid,
                Some(sksm_render_watch(&sr)),
            );
            return Ok(sr);
        }
        match Self::create(
            ddev, fw.clone(), slot_id, vm, spec, policy, owner_pid, ctx, render_stamp_slot,
        ) {
            Ok(mut sr) => { sr.set_cluster_affinity(affinity); Ok(sr) }
            Err(e) => { fw.return_sksm_render_graph(slot_id, None); Err(e) }
        }
    }
    fn queues_published(&self) -> bool { self.submitted != self.binding_start }
    fn rebind_g17p_queues(
        &mut self, spec: &ChipSpec, policy: &SksmPolicy, owner_pid: u32, ctx: &Arc<SksmContext>,
    ) -> Result {
        let context_changed = !Arc::ptr_eq(self.ctx.current(), ctx);
        if self.policy == *policy && self.owner_pid == owner_pid && !context_changed {
            return Ok(());
        }
        let queues = self.fw.alloc_render_queues_nosync()?;
        let [ta, fs] = Self::seed_queues(&queues, spec, self.qids(), policy, owner_pid, ctx);
        self.fw.sync_and_tlbi_fw();
        let gate = self.fw.enter_kick_gate()?;
        let mut old = core::mem::replace(&mut self.queues, queues);
        self.ta_qva = ta;
        self.fs_qva = fs;
        self.register_queues();
        drop(gate);
        if self.ctx.poisoned() { old.set_cached_return(0, true); }
        if self.queues_published() {
            self.previous_queues = Some(old);
        } else { self.retire_queues(old); }
        self.ta_item_prod = 0;
        self.fs_item_prod = 0;
        self.ta_rec_item_end.fill(None);
        self.fs_rec_item_end.fill(None);
        self.binding_start = self.submitted;
        self.last_target_stamp = None;
        ctx.note_qid(self.ta_qid);
        ctx.note_qid(self.fs_qid);
        if context_changed { drop(self.ctx.rebind(ctx.clone())); }
        self.policy = *policy;
        self.owner_pid = owner_pid;
        self.needs_reconfig = true;
        Ok(())
    }
    fn set_policy(&mut self, policy: &SksmPolicy) {
        if self.policy == *policy { return; }
        let stride = if self.is_m5 { 0x80 } else { 0xc0 };
        for qid in [self.ta_qid, self.fs_qid] {
            let off = qid as usize * stride;
            // SAFETY: `queues` is 0x1c000 bytes and every QID's record ends below 0x9000.
            let rec = unsafe { core::slice::from_raw_parts_mut(self.queues.cpu.add(off), stride) };
            cmd::put_sksm_queue_record_policy(rec, self.is_m5, policy);
            self.queues.clean_range(off, stride);
        }
        self.policy = *policy;
        self.needs_reconfig = true;
    }
    fn set_owner(&mut self, owner_pid: u32) {
        if self.owner_pid == owner_pid { return; }
        let stride = if self.is_m5 { 0x80 } else { 0xc0 };
        for qid in [self.ta_qid, self.fs_qid] {
            let off = qid as usize * stride;
            // SAFETY: `queues` is 0x1c000 bytes and every QID's record ends below 0x9000.
            let rec = unsafe { core::slice::from_raw_parts_mut(self.queues.cpu.add(off), stride) };
            cmd::put_sksm_queue_record_owner(rec, self.is_m5, owner_pid);
            self.queues.clean_range(off, stride);
        }
        self.owner_pid = owner_pid;
        self.needs_reconfig = true;
    }
    fn set_context(&mut self, ctx: &Arc<SksmContext>) {
        ctx.note_qid(self.ta_qid);
        ctx.note_qid(self.fs_qid);
        if Arc::ptr_eq(self.ctx.current(), ctx) { return; }
        let stride = if self.is_m5 { 0x80 } else { 0xc0 };
        for qid in [self.ta_qid, self.fs_qid] {
            let off = qid as usize * stride;
            // SAFETY: `queues` is 0x1c000 bytes and every QID's record ends below 0x9000.
            let rec = unsafe { core::slice::from_raw_parts_mut(self.queues.cpu.add(off), stride) };
            cmd::put_sksm_queue_record_context(
                rec, self.is_m5, ctx.work_head_va(), ctx.scheduler_va(),
            );
            self.queues.clean_range(off, stride);
        }
        drop(self.ctx.rebind(ctx.clone()));
        self.needs_reconfig = true;
    }
    fn seed_queues(
        queues: &FwObj, spec: &ChipSpec, qids: [u32; 2], policy: &SksmPolicy, owner_pid: u32,
        ctx: &SksmContext,
    ) -> [u64; 2] {
        let base = queues.gpu_va;
        let is_m5 = spec.is_m5_family();
        let stride = if is_m5 { 0x80 } else { 0xc0 };
        // SAFETY: alloc_render_queues_nosync supplies 0x1c000 zeroed WC bytes.
        let qs = unsafe {
            core::slice::from_raw_parts_mut(queues.cpu, crate::fw::SKSM_RENDER_QUEUE_SIZE)
        };
        seed_pointer_blocks(qs, [0x9000, 0x9080], spec.is_sksm_v26b123());
        put_u64(qs, 0xa008, base + 0xa000);
        let mut vas = [0; 2];
        for (stage, qid) in qids.into_iter().enumerate() {
            let off = qid as usize * stride;
            let pointers = 0x9000 + stage * 0x80;
            let items = 0xc000 + stage * 0x4000;
            cmd::encode_sksm_queue_record(
                &mut qs[off..off + stride], is_m5, base + pointers as u64, base + items as u64,
                ctx.work_head_va(), ctx.scheduler_va(), policy, owner_pid,
            );
            vas[stage] = base + off as u64;
        }
        queues.clean_all();
        vas
    }
    fn register_queues(&self) {
        let cpu = self.queues.cpu as usize;
        self.fw.register_sksm_queue(self.ta_qid, self.ta_qva, cpu + 0x9000);
        self.fw.register_sksm_queue(self.fs_qid, self.fs_qva, cpu + 0x9080);
    }
    fn retire_queues(&self, mut queues: FwObj) {
        if queues.cached_qrec() {
            let poisoned =
                self.ctx.poisoned() || self.ctx.bound.as_ref().is_some_and(|c| c.poisoned());
            queues.set_cached_return(self.fw.control_fence(), poisoned);
        }
    }
    #[allow(clippy::too_many_arguments)]
    fn create(
        ddev: &AuroraDrmDevice<kernel::drm::Registered>, fw: Arc<Firmware>, slot_id: u32, vm: &Vm,
        spec: &ChipSpec, policy: &SksmPolicy, owner_pid: u32, ctx: &Arc<SksmContext>,
        render_stamp_slot: &Arc<StampSlot>,
    ) -> Result<KBox<Self>> {
        let is_m5 = spec.is_m5_family();
        let g17p_compact = spec.is_g17p_silicon();
        let is_v26b123 = spec.is_sksm_v26b123();
        let has_gtp = spec.has_sksm_gtp_slices();
        let (ta_qid, fs_qid) = fw.alloc_render_qid_pair()?;
        let pair_idx = crate::fw::sksm_render_pair_of(ta_qid);
        let pb_slot = 2 + pair_idx;
        let fl_slot = 129 + pair_idx;
        let res = (|| -> Result<KBox<Self>> {
            let (ram, clusters, cores) = ddev.registration_data_with(|reg| (
                reg.topo.total_system_ram, reg.topo.num_clusters_total, reg.topo.num_cores_total,
            ));
            let pb_layout = cmd::PbLayout::new_for(
                is_m5, ram, is_v26b123 && clusters >= 4 && cores <= 32,
            );
            let lay = SksmRenderLayout::new_for_compact(pb_layout, g17p_compact, has_gtp, pair_idx);
            let (pb_page_list_client, _) = lay.range(RendObj::PbPageList);
            let (metrics_client_gva, metrics_bytes) = lay.range(RendObj::Metrics);
            let (pb_scratch_gva, _) = lay.range(RendObj::PbScratch);
            let (pb_discard_gva, _) = lay.range(RendObj::PbDiscard);
            let (state_gva, _) = lay.range(RendObj::State);
            let (target_gva, _) = lay.range(RendObj::TargetRec);
            let (tvb_gva, _) = lay.range(RendObj::Tvb);
            let (ta_kick_gva, ta_kick_bytes) = lay.range(RendObj::TaKickRing);
            let (fs_kick_gva, fs_kick_bytes) = lay.range(RendObj::FsKickRing);
            let (desc_gva, desc_bytes) = lay.range(RendObj::Descriptors);
            let (_, rpool_bytes) = lay.range(RendObj::Pool);
            let bulk = SksmRenderBulk::new(ddev, &fw, &lay)?;
            let ta_kick_ring =
                fw.alloc_fw_obj_with_lower_wc_nosync(ta_kick_bytes as usize, ta_kick_gva)?;
            let fs_kick_ring =
                fw.alloc_fw_obj_with_lower_wc_nosync(fs_kick_bytes as usize, fs_kick_gva)?;
            let descriptors = fw.alloc_fw_obj_with_lower_wc_fw_cached_nosync(
                desc_bytes as usize, desc_gva, !is_m5,
            )?;
            let template = if is_v26b123 { None } else {
                Some(template::TemplateSlot::new_for(is_m5)?)
            };
            let queues = fw.alloc_render_queues_nosync()?;
            let ta_support = fw.alloc_fw_obj_wc_nosync(PAGE_SIZE, false)?;
            let fs_support = fw.alloc_fw_obj_wc_nosync(PAGE_SIZE, false)?;
            let records =
                fw.alloc_fw_obj_wc_nosync(SKSM_RENDER_REC_SLOTS * SKSM_RENDER_REC_STRIDE, false)?;
            let pb_bytes = pb_layout.bytes();
            let pb_graph = fw.alloc_fw_obj_wc_nosync(pb_bytes, true)?;
            let metrics =
                fw.alloc_fw_obj_with_lower_nosync(metrics_bytes as usize, metrics_client_gva)?;
            let (tvb_blocks, tvb_blk_bytes, tvb_stride) = lay.tvb_geometry();
            let mut block_gvas = [0u64; 48];
            for (i, bva) in block_gvas.iter_mut().take(tvb_blocks).enumerate() {
                *bva = tvb_gva + (i as u64) * tvb_stride;
            }
            // SAFETY: `pb_graph.cpu` covers `pb_bytes`.
            unsafe {
                let pb_slice = core::slice::from_raw_parts_mut(pb_graph.cpu, pb_bytes);
                cmd::encode_sksm_pb_graph(
                    pb_slice, pb_layout, pb_graph.gpu_va, pb_page_list_client, metrics_client_gva,
                    metrics.gpu_va, &block_gvas[..tvb_blocks], pb_scratch_gva, pb_discard_gva,
                    pb_slot,
                );
            }
            pb_graph.clean_all();
            let target_rec_gva = target_gva;
            let (tpc_gva, _) = lay.range(RendObj::Tpc);
            let target_bytes = lay.target_bytes();
            let fl_ctrl = fw.alloc_fw_obj_wc_nosync(PAGE_SIZE, false)?;
            let fl_state = fw.alloc_fw_obj_wc_nosync(PAGE_SIZE, false)?;
            let retained_charge = charge_retained(
                ddev,
                &[
                    &ta_kick_ring, &fs_kick_ring, &descriptors, &queues, &ta_support, &fs_support,
                    &records, &pb_graph, &metrics, &fl_ctrl, &fl_state,
                ],
                &[],
            );
            ctx.note_qid(ta_qid);
            ctx.note_qid(fs_qid);
            ta_support.clean_all();
            fs_support.clean_all();
            let [ta_qva, fs_qva] =
                Self::seed_queues(&queues, spec, [ta_qid, fs_qid], policy, owner_pid, ctx);
            let obj_pred = cmd::render_graph_object().ok_or(EOVERFLOW)?;
            Ok(KBox::<Self>::new_uninit(GFP_KERNEL)?.write(Self {
                fw: fw.clone(), _retained_charge: retained_charge, slot_id, is_m5, g17p_compact,
                is_v26b123,
                has_gtp, pb_initialized: false, mapped_vm_id: 0, mapped_asid: vm.asid(),
                stamp_base: 0, last_reset_gen: 0, needs_reconfig: false, ta_qid, fs_qid, pb_slot,
                pb_token: fw.next_pb_token(), fl_slot, fl_gen: 1, ta_kick_ring, ta_kick_gva,
                fs_kick_ring, fs_kick_gva, descriptors, template, desc_gva, queues,
                previous_queues: None, binding_start: 0, ta_qva, fs_qva, ta_support, fs_support,
                records, ctx: ContextBinding::new(ctx.clone()),
                pb_graph: Arc::new(pb_graph, GFP_KERNEL)?, pb_page_list_client, pb_layout, metrics,
                metrics_client_gva, pb_scratch_gva, pb_discard_gva, tvb_gva, tvb_blocks,
                tvb_blk_bytes, tvb_stride,
                tvb_growth: Arc::pin_init(new_mutex!(tvb::Growth::default()), GFP_KERNEL)?,
                tvb_published: false, mesh_storage: None, tvb_deferred: None, state_gva,
                target_rec_gva, target_bytes, tpc_gva, targets: SksmTargets::new(is_m5, has_gtp),
                fl_ctrl, fl_state, bulk: Some(bulk), bulk_scrub: BulkScrub::default(),
                rpool_bytes: rpool_bytes as usize, plan_pool: None, plan_pool_used: false,
                ta_item_prod: 0, fs_item_prod: 0, ta_rec_item_end: [None; SKSM_RENDER_REC_SLOTS],
                fs_rec_item_end: [None; SKSM_RENDER_REC_SLOTS], last_target_stamp: None,
                submitted: 0, wn_since: None, room_since: None, obj_pred, cluster_affinity: 0,
                m5_installed: false, m5_install_end: None, consume_since: None, policy: *policy,
                owner_pid, started: 0, registered: None, registered_sleep_epoch: fw.sleep_epoch(),
                aux_fb_dirty: [true; SKSM_RENDER_SLOTS_MAX], kill_cookie: 0, quarantine_rgen: 0,
                pinned_vm: None, quarantine_claim: None, held_until_stop: false,
                _qids: RenderQids { fw: fw.clone(), ta: ta_qid, fs: fs_qid },
            }))
        })();
        let mut g = match res {
            Ok(g) => g,
            Err(e) => {
                fw.free_qid(ta_qid);
                fw.free_qid(fs_qid);
                return Err(e);
            }
        };
        if let Err(e) = g.map_ranges(vm, true) { g.unbind_vm(vm); return Err(e); }
        g.mapped_vm_id = vm.id;
        let (tvb_blocks, tvb_blk_bytes, _) = g.layout().tvb_geometry();
        let tvb_pages_32k = (tvb_blocks * (tvb_blk_bytes / 0x8000)) as u32;
        fw.sksm_install_pb_desc(pb_slot, g.pb_page_list_client, tvb_pages_32k);
        if let Some(pool) = g.layout().pool() {
            pool.install(&fw, fl_slot, &g.fl_ctrl, &g.fl_state);
        }
        fw.sync_and_tlbi_fw();
        fw.register_slot(
            fs_qid, render_stamp_slot.clone(), (g.fs_support.cpu as usize) + SKSM_SUPPORT_STAMP_OFF,
            vm.asid(), ta_qid, Some(sksm_render_watch(&g)),
        );
        g.register_queues();
        g.last_reset_gen = fw.reset_generation();
        Ok(g)
    }
    fn append_ta_item(&mut self, item_va: u64) {
        let idx = (self.ta_item_prod % SKSM_ITEM_RING_ENTRIES) as usize;
        let off = 0xc000 + idx * 8;
        // SAFETY: `off + 8 <= 0x10000` inside `queues`.
        unsafe {
            core::ptr::write_volatile(self.queues.cpu.add(off).cast::<u64>(), item_va.to_le());
        }
        self.ta_item_prod = (self.ta_item_prod + 1) % SKSM_ITEM_RING_ENTRIES;
    }
    fn append_fs_item(&mut self, item_va: u64) {
        let idx = (self.fs_item_prod % SKSM_ITEM_RING_ENTRIES) as usize;
        let off = 0x10000 + idx * 8;
        // SAFETY: `off + 8 <= 0x14000` inside `queues`.
        unsafe {
            core::ptr::write_volatile(self.queues.cpu.add(off).cast::<u64>(), item_va.to_le());
        }
        self.fs_item_prod = (self.fs_item_prod + 1) % SKSM_ITEM_RING_ENTRIES;
    }
    #[inline(always)]
    fn publish_item_prods(&self, stages: RenderProducers) {
        shim::dsb_sy();
        let rel = cmd::sksm_pointer_prod_off(self.is_v26b123);
        // SAFETY: both pointer blocks lie within queues[0x9000..0x9100].
        unsafe {
            if !matches!(stages, RenderProducers::Tiling) {
                let fs = self.queues.cpu.add(0x9080 + rel).cast::<u32>();
                core::ptr::write_volatile(fs, self.fs_item_prod.to_le());
            }
            if !matches!(stages, RenderProducers::Fragment) {
                let ta = self.queues.cpu.add(0x9000 + rel).cast::<u32>();
                core::ptr::write_volatile(ta, self.ta_item_prod.to_le());
            }
        }
        shim::dsb_sy();
    }
    fn read_pair_done(&self) -> (u32, u32) {
        // SAFETY: `0x9000` and `0x9080` lie inside `queues`.
        unsafe {
            (
                u32::from_le(core::ptr::read_volatile(self.queues.cpu.add(0x9000).cast::<u32>())),
                u32::from_le(core::ptr::read_volatile(self.queues.cpu.add(0x9080).cast::<u32>())),
            )
        }
    }
    fn rec_consumed(&self, rec_slot: usize) -> bool {
        let (d_ta, d_fs) = self.read_pair_done();
        self.ta_rec_item_end[rec_slot]
            .is_none_or(|end| sksm_item_consumed(self.ta_item_prod, d_ta, end))
            && self.fs_rec_item_end[rec_slot]
                .is_none_or(|end| sksm_item_consumed(self.fs_item_prod, d_fs, end))
    }
    fn reset_for_pool(&mut self, fw: &Firmware) {
        self.unpublish_tvb();
        if self.queues_published() {
            if let Some(old) = self.previous_queues.take() { self.retire_queues(old); }
        }
        if self.is_m5 && self.tvb_growth.lock().grown != 0 {
            let primary = (0..self.tvb_blocks).map(|i| self.tvb_gva + i as u64 * self.tvb_stride);
            self.install_idle_heap(0, primary, 0);
        }
        self.tvb_deferred = None;
        let control_off: usize = if self.is_m5 { 0x300 } else { 0x20000 };
        // SAFETY: `pb_graph` covers `control_off + 0x80`.
        unsafe {
            let ctrl = core::slice::from_raw_parts_mut(self.pb_graph.cpu.add(control_off), 0x80);
            ctrl.fill(0);
            put_u32(ctrl, 0x00, self.tvb_blocks as u32);
            put_u32(ctrl, 0x04, self.tvb_blocks as u32);
            put_u32(ctrl, 0x60, 1);
            self.pb_graph.clean_range(control_off, 0x80);
        }
        self.pb_token = fw.next_pb_token();
        self.fl_gen = next_freelist_gen(self.fl_gen);
        self.ta_rec_item_end = [None; SKSM_RENDER_REC_SLOTS];
        self.fs_rec_item_end = [None; SKSM_RENDER_REC_SLOTS];
        self.pb_initialized = false;
        self.needs_reconfig = true;
    }
    pub(crate) fn leave_quarantine(mut g: KBox<Self>, fw: &Firmware, stopped: bool) {
        let slot_id = g.slot_id;
        match quarantine_exit(stopped, || g.items_consumed()) {
            QuarantineExit::Free => {
                fw.finish_slot(g.fs_qid);
                g.unbind_pinned_vm();
                drop(g);
                fw.return_sksm_render_graph(slot_id, None);
            }
            QuarantineExit::Keep => fw.quarantine_sksm_render_graph(slot_id, g),
            QuarantineExit::Recycle => {
                if g.queues_published() && g.plan_pool_used
                    && !g.ctx.release_freelist(g.fl_gen, g.fl_slot) {
                    g.held_until_stop = true;
                    fw.quarantine_sksm_render_graph(slot_id, g);
                    return;
                }
                fw.finish_slot(g.fs_qid);
                g.reset_for_pool(fw);
                g.unbind_pinned_vm();
                g.last_target_stamp = None;
                g.kill_cookie = 0;
                drop(g.quarantine_claim.take());
                let rebound = g.previous_queues.is_none();
                if rebound { drop(g.ctx.consumed()); }
                let qids = g.qids();
                fw.return_sksm_render_graph(slot_id, Some(g));
                if rebound {
                    for qid in qids { fw.release_killed_sched_page(qid); }
                }
            }
        }
    }
    fn items_consumed(&self) -> bool {
        self.queues.sync_for_cpu(0x9000, 0x100);
        // SAFETY: `0x9000..0x9100` lies inside `queues`.
        unsafe {
            let d_ta = u32::from_le(core::ptr::read_volatile(
                self.queues.cpu.add(0x9000).cast::<u32>(),
            ));
            let r_ta = u32::from_le(core::ptr::read_volatile(
                self.queues.cpu.add(0x9030).cast::<u32>(),
            ));
            let d_fs = u32::from_le(core::ptr::read_volatile(
                self.queues.cpu.add(0x9080).cast::<u32>(),
            ));
            let r_fs = u32::from_le(core::ptr::read_volatile(
                self.queues.cpu.add(0x90b0).cast::<u32>(),
            ));
            d_ta == self.ta_item_prod && r_ta == self.ta_item_prod
                && d_fs == self.fs_item_prod && r_fs == self.fs_item_prod
        }
    }
    fn is_drained(&self) -> bool {
        if !self.queues_published() { return true; }
        if !self.items_consumed() { return false; }
        let Some(target) = self.last_target_stamp else { return true; };
        self.ta_support.sync_for_cpu(SKSM_SUPPORT_STAMP_OFF, 64);
        // SAFETY: `SKSM_SUPPORT_STAMP_OFF + 4 <= PAGE_SIZE`.
        unsafe {
            let ta_cur = u32::from_le(core::ptr::read_volatile(
                self.ta_support .cpu .add(SKSM_SUPPORT_STAMP_OFF) .cast::<u32>(),
            ));
            if !target_stamp_drained(ta_cur, Some(target), self.is_m5) { return false; }
            self.fs_support.sync_for_cpu(SKSM_SUPPORT_STAMP_OFF, 64);
            let fs_cur = u32::from_le(core::ptr::read_volatile(
                self.fs_support .cpu .add(SKSM_SUPPORT_STAMP_OFF) .cast::<u32>(),
            ));
            target_stamp_drained(fs_cur, Some(target), self.is_m5)
        }
    }
}

impl PooledGraph for SksmRenderGraph {
    fn warm(&self) -> bool { self.bulk.is_some() }
    fn named_asid(&self) -> u32 { self.mapped_asid }
    fn firmware_done(&self) -> bool { self.is_drained() }
    fn shrink(&mut self) { self.free_bulk(); }
    fn ready(&self) -> bool { self.bulk.is_some() && self.bulk_scrub.usable() }
    fn scrub_pending(&self) -> bool { self.bulk.is_some() && self.bulk_scrub.pending() }
}

impl Drop for SksmRenderGraph {
    fn drop(&mut self) {
        self.unpublish_tvb();
        self.fw.finish_slot(self.fs_qid);
        self.unbind_pinned_vm();
        self.fw.unregister_sksm_queue(self.ta_qid);
        self.fw.unregister_sksm_queue(self.fs_qid);
        if self.queues.cached_qrec() {
            self.queues.set_cached_return(self.fw.control_fence(), self.ctx.poisoned());
        }
        if let Some(old) = self.previous_queues.take() { self.retire_queues(old); }
        self.fw.unmap_lower_ranges(&self.lower_ranges());
    }
}

pub(crate) const M5_TVB_PROMOTE_THRESHOLD_PAGES: u32 =
    ((cmd::M5_TVB_BLOCKS * cmd::M5_PB_BLOCK_PAGES) * 3 / 4) as u32;
pub(crate) const M5_TVB_LARGE_RENDER_PIXELS: u64 = 1920 * 1080;
pub(crate) const fn m5_tvb_should_latch(peak_pages: u32, width_px: u32, height_px: u32) -> bool {
    peak_pages >= M5_TVB_PROMOTE_THRESHOLD_PAGES
        || (width_px as u64) * (height_px as u64) >= M5_TVB_LARGE_RENDER_PIXELS
}

pub(crate) fn m5_tvb_should_promote(
    want: bool, promoted: bool, submitted: u64, in_flight: usize, deferred: impl FnOnce() -> bool,
    drained: impl FnOnce() -> bool,
) -> bool { want && !promoted && submitted != 0 && in_flight == 0 && !deferred() && drained() }

impl KickOutputs {
    fn attach(&mut self, fence: Fence, timeline: Option<&shim::ProgressTimeline>) -> Result {
        attach_out_syncs(
            &mut self.stack, self.len, core::mem::take(&mut self.heap), self.anchor.take(), fence,
            timeline,
        )
    }
}

fn attach_out_syncs(
    stack_out: &mut [Option<OutSync>; 4], stack_out_len: usize, mut heap_out: KVec<OutSync>,
    anchor: Option<OutputAnchor>, final_fence: Fence, timeline: Option<&shim::ProgressTimeline>,
) -> Result {
    let anchor_idx = anchor.as_ref().map(|a| a.index);
    let (scope, tl_node) = match anchor { Some(a) => (a.scope, a.tl_node), None => (None, None) };
    if let Some(aidx) = anchor_idx {
        let slot_ref = if aidx < stack_out_len { stack_out[aidx].as_mut().ok_or(EINVAL)? } else {
            &mut heap_out[aidx - stack_out_len]
        };
        let (ref obj, _, point, ref mut chain_opt) = *slot_ref;
        if let Some(chain) = chain_opt.take() { obj.add_point(chain, &final_fence, point); }
        if let (Some(tl), Some(node)) = (timeline, tl_node) {
            tl.arm_syncobj(node, obj, &final_fence, point);
        }
    }
    let exported_fence = match scope {
        Some((previous, scope)) => scope.arm(&[previous.raw(), final_fence.raw()], None),
        None => final_fence,
    };
    for (i, slot) in stack_out[..stack_out_len].iter_mut().enumerate() {
        if Some(i) == anchor_idx { continue; }
        if let Some((obj, stype, point, chain_opt)) = slot.take() {
            if stype == uapi::drm_aurora_sync_type_DRM_AURORA_SYNC_TIMELINE_SYNCOBJ {
                if let Some(chain) = chain_opt { obj.add_point(chain, &exported_fence, point); }
            } else { obj.replace_fence(Some(&exported_fence)); }
        }
    }
    for (j, (obj, stype, point, chain_opt)) in heap_out.into_iter().enumerate() {
        let i = stack_out_len + j;
        if Some(i) == anchor_idx { continue; }
        if stype == uapi::drm_aurora_sync_type_DRM_AURORA_SYNC_TIMELINE_SYNCOBJ {
            if let Some(chain) = chain_opt { obj.add_point(chain, &exported_fence, point); }
        } else { obj.replace_fence(Some(&exported_fence)); }
    }
    Ok(())
}

struct ComputeSibling {
    graph: KBox<SksmComputeGraph>,
    slot: Arc<StampSlot>,
    claim: Option<QuotaClaim>,
}

struct RenderSibling {
    graph: KBox<SksmRenderGraph>,
    slot: Arc<StampSlot>,
    claim: Option<QuotaClaim>,
}

struct G17pCompPoolClaim<'a>(&'a AtomicU32);

impl Drop for G17pCompPoolClaim<'_> {
    fn drop(&mut self) { self.0.fetch_sub(1, Ordering::AcqRel); }
}

pub(crate) fn vacate_idle_open_g17p_compute_pools(
    fw: &Firmware, exclude: Option<*const Queue>, require_idle: bool,
) -> (usize, Option<Delta>) {
    if !fw.is_g17p() || !fw.is_healthy() || fw.is_classic_recovering() {
        return (0, None);
    }
    type Vacated = (GrownPool, Arc<Vm>);
    let mut vacated: [Option<Vacated>; crate::fw::SKSM_COMP_GRAPH_SLOTS] =
        [const { None }; crate::fw::SKSM_COMP_GRAPH_SLOTS];
    let mut vacated_len = 0usize;
    let mut next_wait_ns: Option<u64> = None;
    let now = fence::now_ns();
    {
        let mut owners = fw.g17p_comp_pool_owners().lock();
        let mut i = 0usize;
        while i < owners.len() {
            if exclude.is_some_and(|ex| core::ptr::eq(owners[i].0, ex)) {
                i += 1;
                continue;
            }
            // SAFETY: a queue in `g17p_comp_pool_owners` stays alive until it removes itself
            // under this same lock in `Queue::drop` (`unclaim_g17p_comp_pool`).
            let q = unsafe { &*owners[i].0 };
            let Some(mut g) = q.inner.try_lock() else {
                if require_idle {
                    let retry_ns = 1_000_000_000u64;
                    next_wait_ns = Some(next_wait_ns.map_or(retry_ns, |w| w.min(retry_ns)));
                }
                i += 1;
                continue;
            };
            let open = g.closed == Closed::Open && !g.destroyed;
            let has_backlog = g.kept_any();
            let Some(sc) = g.sksm_compute.as_mut() else {
                drop(g);
                owners.swap_remove(i);
                continue;
            };
            if sc.grown_pool.is_none() {
                drop(g);
                owners.swap_remove(i);
                continue;
            }
            let state = OpenComputePoolVacateState {
                has_grown_pool: true,
                open,
                claimed: q.g17p_comp_pool_claimed.load(Ordering::Acquire) != 0,
                has_backlog,
                drained: sc.is_drained(),
                pool_settled: sc.pool_settled(),
                killed: sc.ctx.killed(),
                channel_ack_pending: fw.channel_ack_pending(&[sc.qid], true),
                traversal_running: !sc.is_m5 && q.stamp_slot.traversal_running(),
                restart_pending: q.stamp_slot.kept_since().is_some(),
            };
            match g17p_open_compute_pool_vacate_due(
                state, now, sc.grown_pool_last_pub_ns, require_idle,
            ) {
                OpenPoolVacate::VacateNow => {
                    if let Some(old) = sc.vacate_grown_pool() {
                        let vm = q.vm.clone();
                        drop(g);
                        owners.swap_remove(i);
                        if let Some(slot) = vacated.get_mut(vacated_len) {
                            *slot = Some((old, vm));
                            vacated_len += 1;
                        } else {
                            vm.unmap_internal_ranges(&[(old.obj.gva, old.obj.bytes)]);
                            drop(old);
                        }
                    } else {
                        drop(g);
                        i += 1;
                    }
                }
                OpenPoolVacate::Wait(rem_ns) => {
                    next_wait_ns = Some(next_wait_ns.map_or(rem_ns, |w| w.min(rem_ns)));
                    drop(g);
                    i += 1;
                }
                OpenPoolVacate::Skip => {
                    if require_idle {
                        next_wait_ns = Some(
                            next_wait_ns
                                .map_or(COMPUTE_OPEN_IDLE_NS, |w| w.min(COMPUTE_OPEN_IDLE_NS)),
                        );
                    }
                    drop(g);
                    i += 1;
                }
            }
        }
    }
    for (old, vm) in vacated.into_iter().take(vacated_len).flatten() {
        vm.unmap_internal_ranges(&[(old.obj.gva, old.obj.bytes)]);
        drop(old);
    }
    if vacated_len > 0 { fw.progress_notify(); }
    (vacated_len, next_wait_ns.map(|ns| Delta::from_nanos(ns as i64)))
}

#[derive(Clone, Copy)]
pub(crate) struct SiblingOwner(*const Queue);

// SAFETY: dereferenced only under the list's lock; a queue's drop leaves the list under that lock
// before it frees anything.
unsafe impl Send for SiblingOwner {}
#[derive(Clone)]
struct Retained {
    stamp: u64,
    cmd: DecodedCmd,
    producers: [Option<Fence>; 2],
}

const RETAINED: [usize; 2] = [SKSM_COMP_WINDOW, render_depth(false, 1)];
const RETAINED_COMPUTE: usize = 0;
const RETAINED_RENDER: usize = 1;
#[derive(Clone, Copy, Default)]
pub(crate) struct ComputeVisibility {
    last_unflushed: Option<u64>,
}

impl ComputeVisibility {
    pub(crate) fn publish(&mut self, stamp: u64, visible: bool) {
        if !visible { self.last_unflushed = Some(stamp); }
    }
    pub(crate) fn pending(&self, slot: &StampSlot) -> Option<Fence> {
        let stamp = self.last_unflushed?;
        if stamp <= slot.retired_lockless() { return None; }
        slot.pending_fence(stamp)
    }
}

struct QueueInner {
    cons_bytes: u32,
    classic_comp: Option<KBox<ClassicCompPipe>>,
    sksm_compute: Option<KBox<SksmComputeGraph>>,
    sksm_siblings: KVec<ComputeSibling>,
    sibling_backoff_until: u64,
    comp_order: [u64; COMPUTE_CHANNELS_MAX],
    comp_visibility: [ComputeVisibility; COMPUTE_CHANNELS_MAX],
    comp_seq: u64,
    sksm_render: Option<KBox<SksmRenderGraph>>,
    render_sibling: Option<RenderSibling>,
    render_sibling_claimed: bool,
    render_order: [u64; RENDER_PAIRS_MAX],
    render_seq: u64,
    ring_renders: u64,
    renders_published: u64,
    render_log: RenderLog,
    ring_computes: u64,
    computes_published: u64,
    comp_log: ComputeLog,
    qid_claim: Option<QuotaClaim>,
    sksm_render_claim: Option<QuotaClaim>,
    last_was_compute: bool,
    last_comp_kick: [Option<(u32, u64)>; COMPUTE_CHANNELS_MAX],
    last_fs_kick: [Option<(u32, u64)>; RENDER_PAIRS_MAX],
    render_live: Option<KVVec<Option<LiveRender>>>,
    render_live_seq: u64,
    pending_render_ts: bool,
    pending_comp_ts: bool,
    foreign_ts_writers: ForeignTsWriters,
    kept_seq: u64,
    last_sksm_reset_gen: u64,
    classic_room_since: Option<u64>,
    classic_slot_since: Option<u64>,
    replay_seen: [u64; 2],
    destroyed: bool,
    closed: Closed,
    cmds_scratch: KVec<DecodedCmd>,
    pkt_buf: KVec<u8>,
    retained: [KVVec<Option<Retained>>; 2],
    replay_members: KVec<SetMember>,
    mesh_ticket: [Option<(u32, Ticket)>; LANES],
    backlog: [Fifo<Deferred>; LANES],
    lane_seq: [u64; LANES],
    lane_done: [u64; LANES],
    worker: Option<shim::Backlog>,
    want_tvb_promote: bool,
    ring_vmap_ptr: *mut u8,
    progress_vmap_ptr: *mut uapi::drm_aurora_queue_progress,
}

// SAFETY: pointers refer to pinned GEM shmem vmaps owned by `Queue` for its lifetime.
unsafe impl Send for QueueInner {}

impl QueueInner {
    fn kept_any(&self) -> bool { self.backlog.iter().any(|b| !b.is_empty()) }
    fn newest_seq(&self, lane: usize) -> Option<u64> {
        let held = self.backlog.get(lane).is_some_and(|b| !b.is_empty());
        held.then(|| self.lane_seq.get(lane).map_or(0, |s| s.saturating_sub(1)))
    }
    fn part_ended(&mut self, d: &Deferred) {
        if let Some(done) = self.lane_done.get_mut(d.lane) {
            *done = (*done).max(d.seq);
        }
    }
    fn took(&mut self, cmd: &DecodedCmd) {
        if cmd.pkt_type == uapi::drm_aurora_pkt_type_DRM_AURORA_PKT_RENDER as u16 {
            self.ring_renders = cmd.rseq;
        } else if cmd.pkt_type == uapi::drm_aurora_pkt_type_DRM_AURORA_PKT_COMPUTE as u16 {
            self.ring_computes = cmd.cseq;
        }
    }
    fn published_render(&mut self, cmd: &DecodedCmd, mark: RenderMark) {
        self.render_log.note(mark);
        self.renders_published = self.renders_published.max(cmd.rseq);
    }
    fn published_compute(&mut self, cmd: &DecodedCmd, mark: ComputeMark) {
        self.comp_log.note(mark);
        self.computes_published = self.computes_published.max(cmd.cseq);
    }
    fn advance_cons(&mut self, to: u32) {
        self.cons_bytes = to;
        if !self.progress_vmap_ptr.is_null() {
            core::sync::atomic::fence(Ordering::Release);
            // SAFETY: `progress_vmap_ptr` is pinned for the lifetime of `Queue`.
            unsafe { core::ptr::write_volatile(&raw mut (*self.progress_vmap_ptr).ring_cons, to) };
        }
    }
    fn take_held(&mut self) -> Held {
        Held {
            comp_pipe: self.classic_comp.take(), sksm_comp: self.sksm_compute.take(),
            sksm_siblings: core::mem::take(&mut self.sksm_siblings),
            sksm_rend: self.sksm_render.take(), rend_sib: self.render_sibling.take(),
            qid_claim: self.qid_claim.take(), rend_claim: self.sksm_render_claim.take(),
        }
    }
    fn retain(
        &mut self, engine: usize, stamp: u64, cmd: &DecodedCmd, producers: [Option<Fence>; 2],
    ) {
        let Some(n) = RETAINED.get(engine) else { return; };
        if let Some(r) = self.retained
            .get_mut(engine).and_then(|store| store.get_mut(stamp as usize % n)) {
            *r = Some(Retained {
                stamp,
                cmd: cmd.clone(),
                producers,
            });
        }
    }
    fn retained(&self, engine: usize, stamp: u64) -> Option<&Retained> {
        let n = RETAINED.get(engine)?;
        self.retained.get(engine)?.get(stamp as usize % n)?.as_ref().filter(|r| r.stamp == stamp)
    }
    fn comp_graph(&mut self, ch: usize) -> Result<&mut SksmComputeGraph> {
        match ch {
            0 => self.sksm_compute.as_deref_mut().ok_or(ENODEV),
            _ => self.sksm_siblings.get_mut(ch - 1).map(|sib| &mut *sib.graph).ok_or(ENODEV),
        }
    }
    fn forget_live(&mut self, pair: usize, pairs: usize) {
        if let Some(live) = self.render_live.as_mut() { clear_live_render_pair(live, pair, pairs); }
    }
    fn render_graph(&mut self, pair: usize) -> Result<&mut SksmRenderGraph> {
        match pair {
            0 => self.sksm_render.as_deref_mut().ok_or(ENODEV),
            _ => self.render_sibling.as_mut().map(|sib| &mut *sib.graph).ok_or(ENODEV),
        }
    }
}

#[pin_data(PinnedDrop)]
pub(crate) struct Queue {
    pub(crate) id: u32,
    pub(crate) qid: u32,
    event_id: u32,
    pub(crate) usc_exec_base: u64,
    pub(crate) compute_timeout_ms: u32,
    render_scs: [u16; 2],
    usage: Arc<EngineTime>,
    mem: Arc<gem::FileMem>,
    policy: SksmPolicy,
    owner_pid: u32,
    sksm_ctx: Option<Arc<SksmContext>>,
    pub(crate) ring_bytes: u32,
    pub(crate) ring_mmap_offset: u64,
    pub(crate) progress_mmap_offset: u64,
    pub(crate) vm: Arc<Vm>,
    spec: &'static ChipSpec,
    num_clusters: u32,
    num_cores: u32,
    compute_policy: Option<M5Policy>,
    fw: Arc<Firmware>,
    dev: ARef<AuroraDrmDevice>,
    ring_bo: ARef<AuroraBo>,
    progress_bo: ARef<AuroraBo>,
    owner_file: *mut bindings::drm_file,
    quota: Arc<FileQuota>,
    _ring_vmap: kernel::drm::gem::shmem::VMapOwned<gem::AuroraGemData, 0>,
    _progress_vmap: kernel::drm::gem::shmem::VMapOwned<gem::AuroraGemData, PAGE_SIZE>,
    progress_timeline: shim::ProgressTimeline,
    pub(crate) stamp_slot: Arc<StampSlot>,
    pub(crate) render_stamp_slot: Arc<StampSlot>,
    failed: Fence,
    #[pin]
    pending_kick: Mutex<Option<PendingKick>>,
    out_fence: core::sync::atomic::AtomicPtr<core::ffi::c_void>,
    g17p_comp_pool_claimed: AtomicU32,
    #[pin]
    inner: Mutex<QueueInner>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub(crate) enum KeepReason {
    Waits = 0,
    Inputs = 1,
    BehindEngine = 2,
    Window = 3,
    Pool = 4,
    TsBarrier = 5,
    Build = 6,
    FwSettle = 7,
    Barrier = 8,
    Room = 9,
    ClassicSlot = 10,
    Replay = 11,
}

pub(crate) const LANES: usize = 2;
pub(crate) const LANE_RENDER: usize = 0;
pub(crate) const LANE_COMPUTE: usize = 1;
#[derive(Clone, Copy, Debug)]
pub(crate) enum After {
    Part(usize),
    Seq(u64),
}

pub(crate) struct KickParts {
    left: core::sync::atomic::AtomicU32,
    error: core::sync::atomic::AtomicI32,
}

pub(crate) struct PlannedPart {
    pub(crate) lane: usize,
    pub(crate) cmds: KVec<DecodedCmd>,
    gate: Option<Fence>,
    pub(crate) after: Option<After>,
    why: (KeepReason, usize),
}

pub(crate) struct KeepPlan {
    pub(crate) parts: KVec<PlannedPart>,
    open: [Option<usize>; LANES],
    newest: [Option<usize>; LANES],
    pub(crate) held: [bool; LANES],
}

impl KeepPlan {
    pub(crate) fn new(held: [bool; LANES]) -> Self {
        Self { parts: KVec::new(), open: [None; LANES], newest: [None; LANES], held }
    }
    fn is_empty(&self) -> bool { self.parts.is_empty() }
    pub(crate) fn ensure_part(&mut self, why: (KeepReason, usize)) -> Result {
        if self.is_empty() {
            self.parts.push(
                PlannedPart { lane: LANE_RENDER, cmds: KVec::new(), gate: None, after: None, why },
                GFP_NOWAIT,
            )?;
        }
        Ok(())
    }
    pub(crate) fn keep(
        &mut self, lane: usize, cmd: &DecodedCmd, gate: Option<Fence>, why: (KeepReason, usize),
        after: Option<After>,
    ) -> Result {
        let open = self.open.get(lane).copied().flatten().filter(|_| after.is_none());
        let i = match open {
            Some(i) => i,
            None => {
                self.parts.push(
                    PlannedPart { lane, cmds: KVec::new(), gate, after, why }, GFP_NOWAIT,
                )?;
                let i = self.parts.len() - 1;
                if let (Some(o), Some(n)) = (self.open.get_mut(lane), self.newest.get_mut(lane)) {
                    *o = Some(i);
                    *n = Some(i);
                }
                i
            }
        };
        self.parts.get_mut(i).ok_or(EINVAL)?.cmds.push(cmd.clone(), GFP_NOWAIT)?;
        if let Some(h) = self.held.get_mut(lane) {
            *h = true;
        }
        Ok(())
    }
    pub(crate) fn after_other(&mut self, lane: usize, backlog_seq: Option<u64>) -> Option<After> {
        let o = LANES - 1 - lane;
        if let Some(i) = self.newest.get(o).copied().flatten() {
            if let Some(open) = self.open.get_mut(o) {
                *open = None;
            }
            return Some(After::Part(i));
        }
        backlog_seq.map(After::Seq)
    }
}

struct Deferred {
    waits: KVec<Fence>,
    inputs: KVec<Fence>,
    gate: Option<Fence>,
    failed: bool,
    no_query_access: bool,
    cmds: KVec<DecodedCmd>,
    next: usize,
    out: Option<Fence>,
    replay: KVec<Replayed>,
    parked_at: u64,
    lane: usize,
    seq: u64,
    after: Option<(usize, u64)>,
    nowait_retries: u8,
    ts_writes: KVec<(u32, KBox<TsDropNode>)>,
    parts: Option<Arc<KickParts>>,
}

struct Replayed {
    parked: Parked,
    producers: [Option<Fence>; 2],
}

pub(crate) struct RestartList {
    buf: [u8; 384],
    len: usize,
}

impl RestartList {
    pub(crate) const fn new() -> Self {
        Self { buf: [0; 384], len: 0 }
    }
    pub(crate) fn push(&mut self, m: &SetMember, retained: bool) {
        let g = m.group;
        let what = if m.released { 'x' } else if !g.innocent {
            'F'
        } else if g.ran { 'R' } else if g.lost { 'L' } else if g.abandoned { 'D' } else { 'W' };
        let star = if g.exhausted { "*" } else { "" };
        let q = if retained { "" } else { "?" };
        let _ =
            core::fmt::Write::write_fmt(self, format_args!(" {}:{}{}{}", m.stamp, what, star, q));
    }
    pub(crate) fn as_str(&self) -> &str {
        self.buf.get(..self.len).and_then(|b| core::str::from_utf8(b).ok()).unwrap_or("")
    }
}

impl core::fmt::Write for RestartList {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        const MORE: &[u8] = b" ...";
        let room = self.buf.len() - MORE.len();
        if self.len > room { return Err(core::fmt::Error); }
        let take = s.len().min(room - self.len);
        let (Some(dst), Some(src)) = (
            self.buf.get_mut(self.len..self.len + take), s.as_bytes().get(..take),
        ) else { return Err(core::fmt::Error); };
        dst.copy_from_slice(src);
        self.len += take;
        if take < s.len() {
            if let Some(dst) = self.buf.get_mut(self.len..self.len + MORE.len()) {
                dst.copy_from_slice(MORE);
                self.len += MORE.len();
            }
            return Err(core::fmt::Error);
        }
        Ok(())
    }
}

impl Deferred {
    fn pending_wait(&mut self) -> Option<Fence> {
        next_wait(&mut self.gate, &mut self.waits, &mut self.failed)
    }
}

pub(crate) const RENDER_LOG: usize = 128;
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct RenderMark {
    pub(crate) seq: u64,
    pub(crate) kick: u64,
    pub(crate) stamp: u64,
    pub(crate) pair: u8,
    pub(crate) initbm: bool,
}

impl RenderMark {
    pub(crate) const fn classic_target(self) -> u32 { (self.kick as u32).wrapping_mul(0x100) }
    const EMPTY: Self = Self { seq: 0, kick: 0, stamp: 0, pair: 0, initbm: false };
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Through {
    Nothing,
    At(RenderMark),
    Newest,
}

pub(crate) struct RenderLog {
    marks: KVec<RenderMark>,
    newest: u64,
}

impl RenderLog {
    pub(crate) fn new() -> Result<Self> {
        let mut marks = KVec::with_capacity(RENDER_LOG, GFP_KERNEL)?;
        for _ in 0..RENDER_LOG {
            marks.push_within_capacity(RenderMark::EMPTY).map_err(|_| ENOMEM)?;
        }
        Ok(Self { marks, newest: 0 })
    }
    pub(crate) fn note(&mut self, m: RenderMark) {
        if m.seq == 0 { return; }
        let i = (m.seq % RENDER_LOG as u64) as usize;
        if let Some(e) = self.marks.get_mut(i).filter(|e| e.seq <= m.seq) {
            *e = m;
        }
        self.newest = self.newest.max(m.seq);
    }
    pub(crate) fn render_wait(
        &self, target: u64, pair: usize, last: Option<(u32, u64)>, overlap: Option<(u32, u64)>,
    ) -> Option<(u32, u64)> {
        if overlap.is_some() && overlap == last { return last; }
        overlap.max(fs_kick_through(last, self.through(target, pair)))
    }
    pub(crate) fn through(&self, target: u64, pair: usize) -> Through {
        let floor = self.newest.saturating_sub(RENDER_LOG as u64);
        let at = self.marks
            .iter().filter(|m| m.seq > floor && m.seq <= target && usize::from(m.pair) == pair)
            .max_by_key(|m| m.kick);
        match at {
            Some(m) => Through::At(*m),
            None if self.newest > RENDER_LOG as u64 => Through::Newest,
            None => Through::Nothing,
        }
    }
}

pub(crate) fn fs_kick_through(last: Option<(u32, u64)>, through: Through) -> Option<(u32, u64)> {
    match through {
        Through::Nothing => None,
        Through::At(m) => last.map(|(qid, ts)| (qid, ts.min(m.kick))),
        Through::Newest => last,
    }
}

pub(crate) fn render_compute_hold(
    cmd: &DecodedCmd, published: u64, replay_from: Option<u64>,
) -> Option<KeepReason> {
    let (ta, frag) = ring::render_compute_targets(cmd);
    let target = ta.max(frag)?;
    if target > published {
        Some(KeepReason::Barrier)
    } else if replay_from.is_some_and(|first| target >= first) {
        Some(KeepReason::Replay)
    } else { None }
}

pub(crate) const COMPUTE_LOG: usize = 128;
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct ComputeMark {
    pub(crate) seq: u64,
    pub(crate) kick: u64,
    pub(crate) stamp: u64,
    pub(crate) ch: u8,
}

impl ComputeMark {
    pub(crate) const fn classic_target(self) -> u32 { (self.kick as u32).wrapping_mul(0x100) }
    const EMPTY: Self = Self { seq: 0, kick: 0, stamp: 0, ch: 0 };
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum CompThrough {
    Nothing,
    At(ComputeMark),
    Newest,
}

pub(crate) struct ComputeLog {
    marks: KVec<ComputeMark>,
    newest: u64,
}

impl ComputeLog {
    pub(crate) fn new() -> Result<Self> {
        let mut marks = KVec::with_capacity(COMPUTE_LOG, GFP_KERNEL)?;
        for _ in 0..COMPUTE_LOG {
            marks.push_within_capacity(ComputeMark::EMPTY).map_err(|_| ENOMEM)?;
        }
        Ok(Self { marks, newest: 0 })
    }
    pub(crate) fn note(&mut self, m: ComputeMark) {
        if m.seq == 0 { return; }
        let i = (m.seq % COMPUTE_LOG as u64) as usize;
        if let Some(e) = self.marks.get_mut(i).filter(|e| e.seq <= m.seq) {
            *e = m;
        }
        self.newest = self.newest.max(m.seq);
    }
    pub(crate) fn compute_prior(&self, seq: u64, back: u64, ch: usize) -> CompThrough {
        if back == 1 { return CompThrough::Newest; }
        match ring::compute_target(back, seq.saturating_sub(1)) {
            Some(target) => self.through(target, ch),
            None => CompThrough::Nothing,
        }
    }
    pub(crate) fn through(&self, target: u64, ch: usize) -> CompThrough {
        let floor = self.newest.saturating_sub(COMPUTE_LOG as u64);
        let at = self.marks
            .iter().filter(|m| m.seq > floor && m.seq <= target && usize::from(m.ch) == ch)
            .max_by_key(|m| m.kick);
        match at {
            Some(m) => CompThrough::At(*m),
            None if self.newest > COMPUTE_LOG as u64 => CompThrough::Newest,
            None => CompThrough::Nothing,
        }
    }
}

pub(crate) fn resolve_classic_comp_bar(
    comp_log: &ComputeLog, target_seq: u64, in_flight: bool,
    pipe_info: Option<(u64, u32, u32)>, retired_kick: u64,
) -> Option<(u64, u32, u32, u64)> {
    if !in_flight { return None; }
    let (va, last_target, ev) = pipe_info?;
    match comp_log.through(target_seq, 0) {
        CompThrough::Nothing => None,
        CompThrough::At(m) => {
            (m.kick > retired_kick).then_some((va, m.classic_target(), ev, m.kick))
        }
        CompThrough::Newest => Some((va, last_target, ev, u64::MAX)),
    }
}

pub(crate) fn comp_kick_through(
    last: Option<(u32, u64)>, through: CompThrough,
) -> Option<(u32, u64)> {
    match through {
        CompThrough::Nothing => None,
        CompThrough::At(m) => last.map(|(qid, ts)| (qid, ts.min(m.kick))),
        CompThrough::Newest => last,
    }
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn resolve_render_compute_deps(
    comp_log: &ComputeLog, prior_comp_kicks: &[Option<(u32, u64)>; COMPUTE_CHANNELS_MAX],
    ta_target: Option<u64>, frag_target: Option<u64>, promote_frag_to_ta: bool, dep_class: u64,
    ta_out: &mut [(u32, u64, u64)], fs_out: &mut [(u32, u64, u64)],
) -> (usize, usize) {
    let eff_ta = if promote_frag_to_ta { ta_target.max(frag_target) } else { ta_target };
    let mut ta_n = 0usize;
    let mut fs_n = 0usize;
    for (ch, &last) in prior_comp_kicks.iter().enumerate() {
        let Some((qid, latest_ts)) = last else { continue; };
        let ta_kick =
            eff_ta.and_then(|t| comp_kick_through(Some((qid, latest_ts)), comp_log.through(t, ch)));
        if let Some((cqid, cts)) = ta_kick {
            if let Some(slot) = ta_out.get_mut(ta_n) {
                *slot = (cqid, cts, dep_class);
                ta_n += 1;
            }
        }
        if !promote_frag_to_ta && frag_target > ta_target {
            if let Some((cqid, cts)) = frag_target
                .and_then(|t| comp_kick_through(Some((qid, latest_ts)), comp_log.through(t, ch))) {
                if ta_kick.is_none_or(|(_, tk)| cts > tk) {
                    if let Some(slot) = fs_out.get_mut(fs_n) {
                        *slot = (cqid, cts, dep_class);
                        fs_n += 1;
                    }
                }
            }
        }
    }
    (ta_n, fs_n)
}

pub(crate) fn surviving_kick(last: Option<(u32, u64)>, kept: Option<u64>) -> Option<(u32, u64)> {
    last.zip(kept).map(|((qid, _), ts)| (qid, ts))
}

pub(crate) fn next_wait(
    gate: &mut Option<Fence>, waits: &mut KVec<Fence>, failed: &mut bool,
) -> Option<Fence> {
    if let Some(f) = gate.as_ref() {
        if !shim::fence_is_signaled(f.raw()) { return Some(f.clone()); }
        *gate = None;
    }
    while let Some(f) = waits.last() {
        if !shim::fence_is_signaled(f.raw()) { return Some(f.clone()); }
        *failed |= shim::fence_error(f.raw()) < 0;
        waits.pop();
    }
    None
}

pub(crate) struct Fifo<T> {
    slots: KVVec<Option<T>>,
    head: usize,
}

const FIFO_KEEP: usize = 64;

impl<T> Fifo<T> {
    #[cfg(CONFIG_KUNIT = "y")]
    pub(crate) const fn new() -> Self {
        Self { slots: KVVec::new(), head: 0 }
    }
    pub(crate) fn with_capacity(cap: usize) -> Result<Self> {
        Ok(Self { slots: KVVec::with_capacity(cap, GFP_KERNEL)?, head: 0 })
    }
    pub(crate) fn is_empty(&self) -> bool { self.head == self.slots.len() }
    pub(crate) fn len(&self) -> usize { self.slots.len().saturating_sub(self.head) }
    pub(crate) fn first(&self) -> Option<&T> { self.slots.get(self.head).and_then(Option::as_ref) }
    pub(crate) fn first_mut(&mut self) -> Option<&mut T> {
        self.slots.get_mut(self.head).and_then(Option::as_mut)
    }
    pub(crate) fn iter(&self) -> impl Iterator<Item = &T> {
        self.slots[self.head..].iter().flatten()
    }
    pub(crate) fn reserve_nowait(&mut self) -> Result { self.reserve_for_flags(1, GFP_NOWAIT) }
    pub(crate) fn reserve_for_nowait(&mut self, n: usize) -> Result {
        self.reserve_for_flags(n, GFP_NOWAIT)
    }
    #[cfg(CONFIG_KUNIT = "y")]
    pub(crate) fn reserve(&mut self) -> Result { self.reserve_for_flags(1, GFP_KERNEL) }
    fn reserve_for_flags(&mut self, n: usize, flags: kernel::alloc::Flags) -> Result {
        if self.is_empty() {
            self.slots.clear();
            self.head = 0;
        } else if self.head > FIFO_KEEP && 2 * self.head >= self.slots.len() {
            self.slots.retain(|s| s.is_some());
            self.head = 0;
        }
        Ok(self.slots.reserve(n, flags)?)
    }
    pub(crate) fn needs_grow(&self, n: usize) -> Option<usize> {
        let live = self.len();
        let need = live.saturating_add(n);
        if self.slots.capacity().saturating_sub(self.slots.len()) >= n { return None; }
        Some(need.max(self.slots.capacity().saturating_mul(2)).max(FIFO_KEEP))
    }
    pub(crate) fn grow_into(&mut self, mut new_slots: KVVec<Option<T>>) -> KVVec<Option<T>> {
        if new_slots.capacity() < self.len() { return new_slots; }
        let mut old = core::mem::take(&mut self.slots);
        let head = core::mem::replace(&mut self.head, 0);
        for v in old.drain_all().skip(head).flatten() {
            let _ = new_slots.push_within_capacity(Some(v));
        }
        self.slots = new_slots;
        old
    }
    pub(crate) fn trim(&mut self) {
        if self.is_empty() && self.slots.capacity() > FIFO_KEEP {
            self.slots = KVVec::new();
            self.head = 0;
        }
    }
    pub(crate) fn push_back(&mut self, v: T) -> Result<(), T> {
        match self.slots.push_within_capacity(Some(v)) {
            Ok(()) => Ok(()),
            Err(PushError(v)) => v.map_or(Ok(()), Err),
        }
    }
    pub(crate) fn push_front(&mut self, v: T) -> Result<(), T> {
        if let Some(h) = self.head.checked_sub(1) {
            if let Some(slot) = self.slots.get_mut(h) {
                *slot = Some(v);
                self.head = h;
                return Ok(());
            }
        }
        match self.slots.insert_within_capacity(0, Some(v)) {
            Ok(()) => Ok(()),
            Err(InsertError::IndexOutOfBounds(v) | InsertError::OutOfCapacity(v)) => {
                v.map_or(Ok(()), Err)
            }
        }
    }
    pub(crate) fn put_back(&mut self, v: T) {
        if let Some(h) = self.head.checked_sub(1) {
            if let Some(slot) = self.slots.get_mut(h) {
                *slot = Some(v);
                self.head = h;
                return;
            }
        }
        let _ = self.slots.insert_within_capacity(0, Some(v));
    }
    pub(crate) fn pop_front(&mut self) -> Option<T> {
        let v = self.slots.get_mut(self.head)?.take();
        self.head += 1;
        v
    }
    #[cfg(CONFIG_KUNIT)]
    pub(crate) fn take_all(&mut self) -> impl Iterator<Item = T> {
        self.head = 0;
        core::mem::take(&mut self.slots).into_iter().flatten()
    }
}

const ABANDON_GRACE_NS: u64 = 2_000_000;
const KEPT_COMPUTE_NS: u64 = 300_000_000;
const REPLAY_STALL_NS: u64 = 10_000_000_000;

pub(crate) enum Next {
    Done,
    Idle,
    Wait(Fence),
    Wait2(Fence, Fence),
    Retry,
    Later,
}

pub(crate) fn requeue_next(blocker: Option<&Fence>, other_pending: bool) -> Next {
    match blocker {
        Some(_) if other_pending => Next::Done,
        Some(f) => Next::Wait(f.clone()),
        None => Next::Retry,
    }
}

fn blocked_next(blocker: Option<&Fence>, reason: KeepReason, reselect: bool) -> Next {
    if blocker.is_none() && reason == KeepReason::Replay { return Next::Done; }
    requeue_next(blocker, reselect)
}

pub(crate) fn finish_backlog_pass<G, P: DoorbellPort>(
    g: G, db: &mut DoorbellBatch<P>, published: bool, arm: impl FnOnce(),
) {
    unlock_then_ring(g, db);
    if published { arm(); }
}

#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub(crate) enum Closed {
    #[default]
    Open,
    ForOpenClient,
    ByClient,
}

impl Closed {
    pub(crate) fn close(&mut self, for_open_client: bool) -> bool {
        if *self != Self::Open { return false; }
        *self = if for_open_client {
            Self::ForOpenClient
        } else { Self::ByClient };
        true
    }
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub(crate) enum OpenOwner {
    Keep,
    Later,
    Close,
}

pub(crate) const fn failed_open_owner(
    g17p: bool, vm_failed: bool, open: bool, holds: bool, healthy: bool, recovering: bool,
) -> OpenOwner {
    if !(g17p && vm_failed && open && holds && healthy) {
        OpenOwner::Keep
    } else if recovering { OpenOwner::Later } else { OpenOwner::Close }
}

pub(crate) const fn next_freelist_gen(gen: u64) -> u64 {
    let next = gen.wrapping_add(1);
    if next == 0 { 1 } else { next }
}

pub(crate) fn quarantine_settled(
    killed: bool, kill_acked: bool, drained: impl FnOnce() -> bool, restarted: bool, stopped: bool,
) -> bool { if killed { kill_acked || stopped } else { restarted || drained() } }
pub(crate) fn compute_quarantine_pool_settled(
    is_m5: bool, pool_used: bool, drained_and_counters: impl FnOnce() -> bool, restarted: bool,
    stopped: bool,
) -> bool { is_m5 || !pool_used || stopped || restarted || drained_and_counters() }
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub(crate) enum QuarantineExit {
    Recycle,
    Keep,
    Free,
}

pub(crate) fn quarantine_exit(stopped: bool, consumed: impl FnOnce() -> bool) -> QuarantineExit {
    if stopped {
        QuarantineExit::Free
    } else if consumed() { QuarantineExit::Recycle } else { QuarantineExit::Keep }
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub(crate) enum GraphRelease {
    Release,
    Quarantine { kill: bool },
    Free,
}

pub(crate) const fn graph_release(
    healthy: bool, stopped: bool, drained: bool, ack_unposted: bool, killed: bool, failed: bool,
    traversal: bool,
) -> GraphRelease {
    if healthy && drained && !ack_unposted && !killed && !failed {
        GraphRelease::Release
    } else if !stopped {
        GraphRelease::Quarantine { kill: healthy && !killed && (!traversal || failed) }
    } else { GraphRelease::Free }
}

struct Held {
    comp_pipe: Option<KBox<ClassicCompPipe>>,
    sksm_comp: Option<KBox<SksmComputeGraph>>,
    sksm_siblings: KVec<ComputeSibling>,
    sksm_rend: Option<KBox<SksmRenderGraph>>,
    rend_sib: Option<RenderSibling>,
    qid_claim: Option<QuotaClaim>,
    rend_claim: Option<QuotaClaim>,
}

struct Released {
    keep_qid: bool,
    quarantined_vm: bool,
    qid_claim: Option<QuotaClaim>,
    rend_claim: Option<QuotaClaim>,
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub(crate) enum BacklogArmAction {
    Done,
    RetryNow,
    Kick,
}

pub(crate) const fn backlog_arm_action(
    is_wait: bool, armed: bool, needs_kick: bool, retries_left: u8,
) -> BacklogArmAction {
    if is_wait {
        if armed {
            BacklogArmAction::Done
        } else if retries_left > 0 { BacklogArmAction::RetryNow } else { BacklogArmAction::Kick }
    } else if needs_kick { BacklogArmAction::Kick } else { BacklogArmAction::Done }
}

/// # Safety
///
/// `ctx` is the [`Queue`] the worker was made for (`shim::Backlog::new`), which stops the worker
/// before it goes (`close_backlog`).
unsafe extern "C" fn backlog_work(ctx: *mut core::ffi::c_void) {
    // SAFETY: `ctx` is the queue, which stops the worker before it goes (`close_backlog`).
    let q = unsafe { &*ctx.cast::<Queue>() };
    let mut retries_left = 1u8;
    loop {
        let next = q.publish_backlog();
        match next {
            Next::Retry => fsleep(Delta::from_micros(50)),
            Next::Later => fsleep(Delta::from_micros((ABANDON_GRACE_NS / 1000) as i64)),
            _ => {}
        }
        let g = q.inner.lock();
        let Some(w) = g.worker.as_ref() else { return; };
        let (is_wait, armed, needs_kick) = match next {
            Next::Wait(f) => (true, w.arm(0, &f), false),
            Next::Wait2(a, b) => (true, w.arm(0, &a) & w.arm(1, &b), false),
            Next::Retry | Next::Later => (false, false, true),
            Next::Done | Next::Idle => (false, false, false),
        };
        match backlog_arm_action(is_wait, armed, needs_kick, retries_left) {
            BacklogArmAction::Done => return,
            BacklogArmAction::RetryNow => { retries_left -= 1; drop(g); }
            BacklogArmAction::Kick => { w.kick(); return; }
        }
    }
}

struct OutFenceLease<'a> {
    queue: &'a Queue,
    fence: Option<shim::OutFence>,
}

impl<'a> OutFenceLease<'a> {
    fn empty(queue: &'a Queue) -> Self {
        Self { queue, fence: None }
    }
    fn take(queue: &'a Queue) -> Self {
        let p = queue.out_fence.swap(core::ptr::null_mut(), Ordering::AcqRel);
        // SAFETY: `out_fence` holds only `OutFence::into_raw` pointers, owned by the slot.
        let fence = unsafe { shim::OutFence::from_raw(p) }.or_else(shim::OutFence::new);
        Self { queue, fence }
    }
}

impl Drop for OutFenceLease<'_> {
    fn drop(&mut self) {
        if let Some(fence) = self.fence.take() {
            let p = fence.into_raw();
            if self.queue.out_fence
                .compare_exchange(core::ptr::null_mut(), p, Ordering::AcqRel, Ordering::Acquire)
                .is_err() {
                // SAFETY: `p` came from `into_raw` above and the slot did not take it.
                drop(unsafe { shim::OutFence::from_raw(p) });
            }
        }
    }
}

// SAFETY: `Queue` synchronizes all mutable submission state with its per-queue `Mutex`,
// and stamp retirement with `StampSlot`'s leaf `SpinLockIrq`.
unsafe impl Send for Queue {}
// SAFETY: All interior state is synchronized.
unsafe impl Sync for Queue {}
pub(crate) fn render_scs_pages(
    spec: &ChipSpec, cores: u32, clusters: u32, layouts: [u64; 2],
) -> Result<[u16; 2]> {
    if layouts == [0; 2] { return Ok([0; 2]); }
    if !ring::render_ray(spec) { return Err(EOPNOTSUPP); }
    let pages = [
        crate::rt::Gen1Scratch::new(layouts[0])?.pages(),
        crate::rt::Gen1Scratch::new(layouts[1])?.pages(),
    ];
    if spec.is_classic() {
        crate::rt::classic::required_render_seeds(cores, clusters, &pages)?;
        return Ok(pages);
    }
    let pairs = u8::try_from(spec.render_pairs()).map_err(|_| EINVAL)?;
    let blocks = crate::rt::g17p_render_blocks(cores, clusters, pages, pairs)?;
    g17p_pool_fits(blocks)?;
    Ok(pages)
}


type ClassicRenderGuard<'a> = kernel::sync::lock::Guard<
    'a,
    Option<crate::vm::VmClassicRenderState>,
    kernel::sync::lock::mutex::MutexBackend,
>;

/// # Safety
/// `ring` must cover a 256-entry (`0x800` bytes) Classic work ring at `ring_off`.
#[inline(always)]
unsafe fn push_classic_ring(ring: &FwObj, ring_off: usize, head: &mut u32, val: u64) {
    let idx = (*head & 0xff) as usize;
    *head = (*head + 1) & 0xff;
    let off = ring_off + idx * 8;
    // SAFETY: caller guarantees `ring_off + 256 * 8 <= ring.size`.
    unsafe {
        core::ptr::write_volatile(ring.cpu.add(off).cast::<u64>(), val.to_le());
    }
    ring.clean_range_nodsb(off, 8);
}

/// # Safety
/// `bar_off + 0x40 <= work.size` and `ring` must cover a 256-entry ring at `ring_off`.
#[inline(always)]
#[allow(clippy::too_many_arguments)]
unsafe fn push_classic_barrier(
    work: &FwObj, bar_off: usize, ring: &FwObj, ring_off: usize, head: &mut u32, wait_va: u64,
    wait_val: u32, wait_ev: u32, target_stamp: u32, initbm: bool,
) {
    // SAFETY: caller guarantees `bar_off + 0x40 <= work.size`.
    unsafe {
        let bd = core::slice::from_raw_parts_mut(work.cpu.add(bar_off), 0x40);
        cmd::encode_classic_barrier(bd, wait_va, wait_val, wait_ev, target_stamp, initbm);
    }
    work.clean_range_nodsb(bar_off, 0x40);
    // SAFETY: caller guarantees `ring` covers the 256-entry ring at `ring_off`.
    unsafe { push_classic_ring(ring, ring_off, head, work.gpu_va + bar_off as u64) };
}

#[inline(always)]
fn attach_cmd_timestamps(
    slot: &StampSlot, stamp_val: u64, cmd: &DecodedCmd, has_replay: bool,
    head: &mut Option<Deferred>, prepared_ts: &mut KVec<(u32, KBox<TsDropNode>)>,
) {
    if has_replay {
        if let Some(r) = head.as_mut().and_then(|h| h.replay.get_mut(h.next)) {
            r.parked.timestamps = slot.attach_timestamps(stamp_val, r.parked.timestamps.take());
        }
    } else if cmd.has_timestamps {
        let src = match head.as_mut() { Some(h) => &mut h.ts_writes, None => prepared_ts, };
        if let Some(i) = src.iter().position(|(c, _)| *c == cmd.end_cons) {
            let (_, w) = src.swap_remove(i);
            if let Some(w) = slot.attach_timestamps(stamp_val, Some(w)) {
                let _ = src.push_within_capacity((cmd.end_cons, w));
            }
        }
    }
}

impl Queue {
    #[inline]
    fn sksm_target_layout(&self, cmd: &DecodedCmd) -> SksmTargetLayout {
        SksmTargetLayout::new_for(&cmd.render, self.num_clusters, !self.spec.is_sksm_v26b123())
    }
    #[inline]
    fn register_mailbox(&self, qid: u32, kick_gva: u64, dm: u64, prio: u8, error: &str) {
        self.fw.published_or_lost(
            self.fw .sksm_register_ksm_queue_mailbox(qid, kick_gva, dm, prio), error,
        );
    }
    #[inline(always)]
    fn encode_render_configs(
        &self, sr: &SksmRenderGraph, cfg: &mut [u8], install: bool, identity_update: bool,
        seeds: Option<[u64; 2]>,
    ) {
        let fragment = if sr.is_m5 && !self.spec.is_j813_forms() { sr.pb_slot } else { sr.fs_qid };
        let encode = |dst: &mut [u8], dm, kick, ring, qid, seed| {
            let ta = dm == 0;
            cmd::encode_sksm_queue_config(
                dst, kick, ring, qid, install, self.policy.prio, dm, self.policy.policy,
                self.vm.asid(), sr.fl_ctrl.gpu_va, sr.fl_gen, sr.fl_slot, sr.ctx.scheduler_va(),
                sr.ctx.qos_id(), identity_update, sr.owner_pid,
                if ta { sr.pb_graph.gpu_va } else { 0 },
                if ta { sr.pb_token } else { u64::MAX }, if ta { sr.pb_slot } else { u32::MAX },
                if ta { fragment } else { u32::MAX }, seed, identity_update,
            );
        };
        encode(
            &mut cfg[..0xc0], 0, sr.ta_kick_gva, sr.ta_kick_ring.gpu_va, sr.ta_qid,
            seeds.map(|s| s[0]),
        );
        encode(
            &mut cfg[0x100..], 1, sr.fs_kick_gva, sr.fs_kick_ring.gpu_va, sr.fs_qid,
            seeds.map(|s| s[1]),
        );
    }
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn new(
        ddev: &AuroraDrmDevice<kernel::drm::Registered>, owner_file: *mut bindings::drm_file,
        quota: Arc<FileQuota>, qid_claim: QuotaClaim, spec: &'static ChipSpec, num_clusters: u32,
        num_cores: u32, compute_policy: Option<M5Policy>, fw: Arc<Firmware>, vm: Arc<Vm>, id: u32,
        usc_exec_base: u64, compute_timeout_ms: u32, render_scs: [u16; 2], priority: u32,
        usage: &Arc<EngineTime>, mem: &Arc<gem::FileMem>, req_ring_bytes: u32,
    ) -> Result<Arc<Self>> {
        let policy = SksmPolicy::of(priority, spec.is_m5_family())?;
        let owner_pid =
            u32::try_from(kernel::current!().group_leader().pid()).map_err(|_| EOVERFLOW)?;
        let sksm_ctx = if spec.is_classic() { None } else { Some(SksmContext::new(ddev, &fw)?) };
        let ring_bytes = if req_ring_bytes == 0 { DEFAULT_RING_BYTES } else { req_ring_bytes };
        if !(MIN_RING_BYTES..=MAX_RING_BYTES).contains(&ring_bytes) || !ring_bytes.is_power_of_two()
        {
            return Err(EINVAL);
        }
        let (witnessed, names) = fw.asid_pick_state();
        let attach = QueueAttach::new(vm.clone(), witnessed, names)?;
        let total_ring_bo_size = ring_bytes as usize;
        let mut pkt_buf = KVec::with_capacity(ring::MAX_PKT_BYTES as usize, GFP_KERNEL)?;
        pkt_buf.resize(ring::MAX_PKT_BYTES as usize, 0, GFP_KERNEL)?;
        let cmds_scratch = KVec::with_capacity(KICK_BATCH, GFP_KERNEL)?;
        let sksm_siblings = KVec::with_capacity(COMPUTE_CHANNELS_MAX, GFP_KERNEL)?;
        let backlog = [Fifo::with_capacity(FIFO_KEEP)?, Fifo::with_capacity(FIFO_KEEP)?];
        let mut retained = [KVVec::new(), KVVec::new()];
        let mut replay_members = KVec::new();
        if !spec.is_classic() && !spec.is_m5_family() {
            for (store, &n) in retained.iter_mut().zip(RETAINED.iter()) {
                store.resize(n, None, GFP_KERNEL)?;
            }
            replay_members.reserve(fence::STAMP_RING_SIZE, GFP_KERNEL)?;
        }
        let ring_bo = gem::create_internal_bo(ddev, total_ring_bo_size, false)?;
        let ring_mmap_offset = ring_bo.create_mmap_offset()?;
        let ring_vmap = ring_bo.owned_vmap::<0>()?;
        let progress_bo = gem::create_internal_bo(ddev, PAGE_SIZE, true)?;
        let progress_mmap_offset = progress_bo.create_mmap_offset()?;
        let progress_vmap = progress_bo.owned_vmap::<PAGE_SIZE>()?;
        let ring_ptr = ring_vmap.addr.cast::<u8>();
        let prog_ptr = progress_vmap.addr.cast::<uapi::drm_aurora_queue_progress>();
        // SAFETY: both vmaps are valid pinned mappings of their respective sizes.
        unsafe {
            core::ptr::write_bytes(ring_ptr, 0, total_ring_bo_size);
            core::ptr::write_bytes(prog_ptr.cast::<u8>(), 0, PAGE_SIZE);
        }
        let render_live = if spec.is_m5_family() {
            let mut live = KVVec::new();
            live.resize(
                spec.render_pairs() * render_depth(true, spec.render_pairs()), None, GFP_KERNEL,
            )?;
            Some(live)
        } else { None };
        // SAFETY: `prog_ptr` is pinned by `progress_vmap` for the lifetime of `Queue`, and
        // `progress_timeline.detach()` runs in `PinnedDrop::drop` before `progress_vmap` drops.
        let progress_timeline =
            unsafe { shim::ProgressTimeline::new(&raw mut (*prog_ptr).completed_timeline) }
                .ok_or(ENOMEM)?;
        let render_log = RenderLog::new()?;
        let comp_log = ComputeLog::new()?;
        let qid = fw.alloc_qid()?;
        let (event_id, mut classic_comp, user_stamp_cpu, stamp_base) = if spec.is_classic() {
            let pipe = match fw.checkout_classic_comp_pipe(qid) {
                Ok(p) => p,
                Err(e) => { fw.free_qid(qid); return Err(e); }
            };
            let ev = pipe.event_id;
            let cpu = (pipe.fw_scratch.cpu as usize) + CL_USER_STAMP_OFF;
            let base = pipe.stamp_base;
            (ev, Some(pipe), cpu, base)
        } else { (qid, None, 0, 0) };
        let vm_status_ptr = vm.status_page_ptr();
        let stamp_slot = match Arc::pin_init(
            StampSlot::new_with_base(qid, stamp_base, vm_status_ptr), GFP_KERNEL,
        ) {
            Ok(s) => s,
            Err(e) => {
                if let Some(pipe) = classic_comp.take() { fw.return_classic_comp_pipe(pipe); }
                fw.free_qid(qid);
                return Err(e);
            }
        };
        let render_stamp_slot = match Arc::pin_init(StampSlot::new(qid, vm_status_ptr), GFP_KERNEL)
        {
            Ok(s) => s,
            Err(e) => {
                if let Some(pipe) = classic_comp.take() { fw.return_classic_comp_pipe(pipe); }
                fw.free_qid(qid);
                return Err(e);
            }
        };
        let allowance = crate::fw::sksm_allowance_ms(compute_timeout_ms);
        stamp_slot.set_allowance(allowance);
        render_stamp_slot.set_allowance(allowance);
        stamp_slot.set_usage(usage.clone());
        render_stamp_slot.set_usage(usage.clone());
        let failed = match stamp_slot.ended_fence(EIO) {
            Ok(f) => f,
            Err(e) => {
                if let Some(pipe) = classic_comp.take() { fw.return_classic_comp_pipe(pipe); }
                fw.free_qid(qid);
                return Err(e);
            }
        };
        let fw_for_err = fw.clone();
        let q = match Arc::pin_init(
            pin_init!(Self {
                id,
                qid,
                event_id,
                usc_exec_base,
                compute_timeout_ms,
                render_scs,
                usage: usage.clone(),
                mem: mem.clone(),
                policy,
                owner_pid,
                sksm_ctx,
                ring_bytes,
                ring_mmap_offset,
                progress_mmap_offset,
                vm,
                spec,
                num_clusters: num_clusters.max(1),
                num_cores: num_cores.max(1),
                compute_policy: if spec.is_m5_family() { compute_policy } else { None },
                fw,
                dev: ARef::from(&**ddev),
                ring_bo,
                progress_bo,
                owner_file,
                quota,
                _ring_vmap: ring_vmap,
                _progress_vmap: progress_vmap,
                progress_timeline,
                stamp_slot,
                render_stamp_slot,
                failed,
                pending_kick <- new_mutex!(None),
                out_fence: core::sync::atomic::AtomicPtr::new(core::ptr::null_mut()),
                g17p_comp_pool_claimed: AtomicU32::new(0),
                inner <- new_mutex!(QueueInner {
                    cons_bytes: 0, classic_comp: None, sksm_compute: None, sksm_siblings,
                    comp_order: [0; COMPUTE_CHANNELS_MAX],
                    comp_visibility: [ComputeVisibility::default(); COMPUTE_CHANNELS_MAX],
                    comp_seq: 0, sksm_render: None, render_sibling: None, sibling_backoff_until: 0,
                    render_sibling_claimed: false, render_order: [0; RENDER_PAIRS_MAX],
                    render_seq: 0, ring_renders: 0, renders_published: 0, render_log,
                    ring_computes: 0, computes_published: 0, comp_log, qid_claim: Some(qid_claim),
                    sksm_render_claim: None, last_was_compute: true,
                    last_comp_kick: [None; COMPUTE_CHANNELS_MAX],
                    last_fs_kick: [None; RENDER_PAIRS_MAX], render_live, render_live_seq: 0,
                    pending_render_ts: false, pending_comp_ts: false,
                    foreign_ts_writers: ForeignTsWriters::new(), kept_seq: 0,
                    last_sksm_reset_gen: 0, classic_room_since: None, classic_slot_since: None,
                    replay_seen: [0; 2],
                    destroyed: false, closed: Closed::Open, cmds_scratch, pkt_buf, retained,
                    replay_members, mesh_ticket: [None, None], backlog, lane_seq: [1; LANES],
                    lane_done: [0; LANES], worker: None, want_tvb_promote: false,
                    ring_vmap_ptr: ring_ptr, progress_vmap_ptr: prog_ptr,
                }),
            }),
            GFP_KERNEL,
        ) {
            Ok(q) => q,
            Err(e) => {
                if let Some(pipe) = classic_comp.take() {
                    fw_for_err.return_classic_comp_pipe(pipe);
                }
                fw_for_err.free_qid(qid);
                return Err(e);
            }
        };
        attach.keep();
        q.inner.lock().classic_comp = classic_comp;
        if !q.spec.is_classic() {
            q.fw.note_sksm_queue(true);
            if q.spec.render_pairs() > 1 { q.reclaim_render_siblings(); }
        }
        crate::shim::vma_allow(q.ring_bo.as_raw(), owner_file)?;
        crate::shim::vma_allow(q.progress_bo.as_raw(), owner_file)?;
        let watch = crate::fw::ProgressWatch {
            timeout_ms: q.wait_timeout_ms(), tiling_stamp_cpu: 0, unit: event_id, sksm: None,
        };
        q.fw.register_slot(
            event_id, q.stamp_slot.clone(), user_stamp_cpu, q.vm.asid(), u32::MAX, Some(watch),
        );
        let worker = shim::Backlog::new_pooled(q.fw.backlog_pool(), backlog_work, Arc::as_ptr(&q).cast_mut().cast(), q.fw.backlog_util_min(),
        ).ok_or(ENOMEM)?;
        if !q.spec.is_classic() && !q.spec.is_m5_family() {
            q.stamp_slot.set_replay_worker(worker.as_raw());
            q.render_stamp_slot.set_replay_worker(worker.as_raw());
        }
        q.inner.lock().worker = Some(worker);
        Ok(q)
    }
    fn resolve_timestamps(
        &self, cmd: &ring::DecodedCmd, is_compute: bool,
    ) -> Result<Option<KBox<TsDropNode>>> {
        if !cmd.has_timestamps { return Ok(None); }
        let ts = &cmd.timestamps;
        let vas: [u64; 4] = if is_compute { [ts.compute_start_va, ts.compute_end_va, 0, 0] } else {
            [ts.ta_start_va, ts.ta_end_va, ts.frag_start_va, ts.frag_end_va]
        };
        let mut out: KVec<TimestampWrite> = KVec::new();
        for (which, &va) in vas.iter().enumerate() {
            if va == 0 { continue; }
            let (vmap, off) = self.vm.lookup_ts_vmap_at_va(va)?.ok_or(EINVAL)?;
            out.push(TimestampWrite::from_vmap(vmap, off, which)?, GFP_KERNEL)?;
        }
        if out.is_empty() { Ok(None) } else { Ok(Some(TsDropNode::new(out)?)) }
    }
    #[inline]
    fn wait_timeout_ms(&self) -> u32 {
        let base = crate::module_parameters::hang_timeout_ms.value().clamp(500, 60_000);
        if self.compute_timeout_ms != 0 { self.compute_timeout_ms.clamp(500, 60_000) } else { base }
    }
    fn plan_fits(&self, cmd: &DecodedCmd) -> Result {
        if cmd.has_resources
            && cmd.pkt_type != uapi::drm_aurora_pkt_type_DRM_AURORA_PKT_COMPUTE as u16 {
            m5_render_pool_fits(&self.m5_render_need(cmd)?)?;
        }
        if self.spec.is_classic() {
            let att = &cmd.attachments;
            self.vm.check_attachments(att.ranges.get(..att.count).ok_or(EINVAL)?)?;
        }
        let need = self.compute_pool_need(cmd)?;
        if !cmd.has_resources && need != 0 { g17p_pool_fits(need)?; }
        if self.spec.is_classic()
            && cmd.pkt_type == uapi::drm_aurora_pkt_type_DRM_AURORA_PKT_COMPUTE as u16 {
            crate::rt::classic::Seeds::compute(self.num_cores, cmd.compute_ray.gen1.pages())?;
        }
        if cmd.render_ray.iter().any(|s| s.scratch.enabled()) {
            let pages = cmd.render_ray.map(|s| s.scratch.pages());
            if self.spec.is_classic() {
                crate::rt::classic::Seeds::render(
                    self.num_cores,
                    self.num_clusters,
                    pages,
                    self.render_scs,
                )?;
            } else if self.g17p_render_blocks(pages)? > self.g17p_render_blocks(self.render_scs)? {
                return Err(EINVAL);
            }
        }
        Ok(())
    }
    fn g17p_render_blocks(&self, pages: [u16; 2]) -> Result<usize> {
        let pairs = u8::try_from(self.spec.render_pairs()).map_err(|_| EINVAL)?;
        crate::rt::g17p_render_blocks(self.num_cores, self.num_clusters, pages, pairs)
    }
    fn g17p_render_need(&self) -> Result<usize> {
        if self.spec.is_classic() || self.spec.is_m5_family() || self.render_scs == [0; 2] {
            return Ok(0);
        }
        self.g17p_render_blocks(self.render_scs)
    }
    fn compute_pool_need(&self, cmd: &DecodedCmd) -> Result<usize> {
        if cmd.pkt_type != uapi::drm_aurora_pkt_type_DRM_AURORA_PKT_COMPUTE as u16 { return Ok(0); }
        if cmd.has_resources { return Ok(cmd.compute_plan.geometry.blocks); }
        let scratch = cmd.compute_ray.gen1;
        if self.spec.is_classic() || (!scratch.enabled() && !self.spec.is_sksm_v26b123()) {
            return Ok(0);
        }
        let blocks = crate::rt::g17p_compute_blocks(self.num_cores, scratch.pages())?;
        if self.spec.is_sksm_v26b123() && self.num_clusters >= 4 && self.num_cores >= 40 {
            return Ok(blocks.max(160));
        }
        Ok(blocks)
    }
    fn m5_render_need(&self, cmd: &DecodedCmd) -> Result<PoolGeometry> {
        let plan = if cmd.has_resources { cmd.render_plan } else {
            self.compute_policy.as_ref()
                .ok_or(EINVAL)?.plan_render(core::iter::empty(), self.policy.prio)?
        };
        if plan.minimum_bytes == 0 || plan.minimum_bytes > plan.ideal_bytes { return Err(EINVAL); }
        let board = crate::chip::m5_board();
        let blocks =
            usize::try_from(plan.ideal_bytes / board.block_bytes() as u64).map_err(|_| EINVAL)?;
        PoolGeometry::g17s(board, blocks)
    }
    fn await_fw<T>(
        &self, mut take: impl FnMut() -> Result<Option<T>>, since: Option<u64>, from_kick: bool,
        limit_ns: u64, timed_out: impl FnOnce() -> Error, db: &mut KickDoorbells<'_>,
    ) -> (Result<Awaited<T>>, Option<u64>) {
        loop {
            let seen = self.fw.progress_observe();
            match take() {
                Ok(Some(t)) => return (Ok(Awaited::Ready(t)), None),
                Ok(None) => {}
                Err(e) => return (Err(e), since),
            }
            if !self.fw.is_healthy() { return (Err(EIO), since); }
            let now = shim::timer_ns();
            let start = since.unwrap_or(now);
            let waited = now.saturating_sub(start);
            if consume_wait(false, from_kick, waited, limit_ns) == ConsumeWait::TimedOut {
                return (Err(timed_out()), Some(now));
            }
            db.flush();
            match self.fw.progress_wait(seen, install_slice_ns(waited, limit_ns)) {
                Ok(None) => continue,
                Ok(Some(f)) => {
                    self.fw.request_event_pass();
                    return (Ok(Awaited::Pending(Some(f))), Some(start));
                }
                Err(_) => return (Ok(Awaited::Pending(None)), Some(start)),
            }
        }
    }
    #[allow(clippy::too_many_arguments)]
    fn await_consumed(
        &self, consumed: impl Fn() -> bool, since: Option<u64>, from_kick: bool, what: &str,
        qid: u32, in_flight: u32, db: &mut KickDoorbells<'_>,
    ) -> (Result<Awaited<()>>, Option<u64>) {
        self.await_fw(|| Ok(consumed().then_some(())),
            since,
            from_kick,
            SLOT_REUSE_LIMIT_NS,
            || {
                self.fw.log_kick_timeout(
                    what, qid, self.vm.asid(), in_flight, (SLOT_REUSE_LIMIT_NS / 1_000_000) as u32,
                );
                ETIMEDOUT
            },
            db,
        )
    }
    fn await_room(
        &self, ring: SubmitRing, n: u32, since: Option<u64>, from_kick: bool,
        db: &mut KickDoorbells<'_>,
    ) -> (Result<Awaited<RingRoom<'_>>>, Option<u64>) {
        self.await_fw(
            || self.fw.try_reserve_room(ring, n), since, from_kick, RING_ROOM_LIMIT_NS, || EAGAIN,
            db,
        )
    }
    #[allow(clippy::too_many_arguments)]
    fn wait_m5_install<T: Copy + PartialEq>(
        &self, install_end: &mut Option<(T, u64, u64)>, read_done: impl Fn() -> T,
        tag: &'static str, qid: u32, slot: &StampSlot, rgen: u64, wait_ms: u32, from_kick: bool,
        db: &mut KickDoorbells<'_>,
    ) -> Result<Option<Result<Install>>> {
        if install_end.is_some_and(|(_, at, _)| at != rgen) {
            *install_end = None;
        }
        loop {
            let Some((end, _, since)) = *install_end else { return Ok(None) };
            if self.fw.reset_generation() != rgen {
                *install_end = None;
                return Ok(Some(Ok(Install::Recovered)));
            }
            if !self.fw.is_healthy() { return Err(EIO); }
            let seen = self.fw.progress_observe();
            let now = shim::timer_ns();
            let waited = now.saturating_sub(since);
            let limit = u64::from(wait_ms) * 1_000_000;
            match consume_wait(read_done() == end, from_kick, waited, limit) {
                ConsumeWait::Proceed => {
                    *install_end = None;
                    return Ok(Some(Err(EAGAIN)));
                }
                ConsumeWait::TimedOut => {
                    self.fw.log_kick_timeout(
                        tag, qid, self.vm.asid(), slot.in_flight() as u32, wait_ms,
                    );
                    *install_end = Some((end, rgen, now));
                    return Err(ETIMEDOUT);
                }
                ConsumeWait::KeepForWorker | ConsumeWait::RetryLater => {
                    db.flush();
                    match self.fw.progress_wait(seen, install_slice_ns(waited, limit)) {
                        Ok(None) => continue,
                        Ok(Some(f)) => {
                            self.fw.request_event_pass();
                            return Ok(Some(Ok(Install::Pending(Some(f)))));
                        }
                        Err(_) => return Ok(Some(Ok(Install::Pending(None)))),
                    }
                }
            }
        }
    }
    fn install_m5_compute(
        &self, sc: &mut SksmComputeGraph, slot: &StampSlot, rgen: u64, wait_ms: u32,
        from_kick: bool, db: &mut KickDoorbells<'_>,
    ) -> Result<Install> {
        let (prio, qid) = (self.policy.prio, sc.qid);
        loop {
            let mut end = sc.m5_install_end;
            let waited = self.wait_m5_install(
                &mut end, || sc.read_item_done(), "m5_comp_install", qid, slot, rgen, wait_ms,
                from_kick, db,
            );
            sc.m5_install_end = end;
            match waited? {
                Some(Ok(inst)) => return Ok(inst),
                Some(Err(_)) => {
                    sc.m5_installed = true;
                    drop(sc.ctx.consumed());
                    self.fw.release_killed_sched_page(qid);
                }
                None => {}
            }
            if !sc.is_m5 || self.spec.is_j813_forms() || (sc.m5_installed && !sc.needs_reconfig) {
                return Ok(Install::Ready);
            }
            db.flush();
            let mut room = self.fw.reserve_room(SubmitRing::Sksm(usize::from(prio) * 3 + 2), 1)?;
            let _gate = self.fw.enter_kick_gate()?;
            if self.fw.reset_generation() != rgen { return Ok(Install::Recovered); }
            let (reconfig, cfg_va) = (sc.m5_installed, sc.records.gpu_va);
            // SAFETY: `records.cpu` covers `0xc0` bytes.
            unsafe {
                let cfg = core::slice::from_raw_parts_mut(sc.records.cpu, 0xc0);
                cmd::encode_sksm_queue_config(
                    cfg, sc.kick_gva, sc.kick_ring.gpu_va, qid, !reconfig, prio, 2,
                    self.policy.policy, self.vm.asid(), 0, u64::MAX, u32::MAX,
                    sc.ctx.scheduler_va(), sc.ctx.qos_id(), true, sc.owner_pid, 0, u64::MAX,
                    u32::MAX, u32::MAX, None, true,
                );
            }
            sc.append_item(cfg_va);
            sc.publish_item_prod();
            self.fw.submit_sksm_work_slot(
                &mut room, sc.graph.gpu_va, qid, sc.item_prod as u16, !reconfig,
            );
            if !crate::chip::m5_board().j813_forms {
                let _ = self.fw.sksm_submit_m5_compute(qid, sc.kick_gva, prio, !reconfig, false);
            }
            self.fw.published_or_lost(
                self.fw.ring_sksm_mailbox_doorbell(2, prio), "M5 compute install doorbell refused",
            );
            sc.needs_reconfig = false;
            sc.m5_install_end = Some((sc.item_prod, rgen, shim::timer_ns()));
        }
    }
    fn install_m5_render(
        &self, sr: &mut SksmRenderGraph, slot: &StampSlot, rgen: u64, wait_ms: u32, from_kick: bool,
        db: &mut KickDoorbells<'_>,
    ) -> Result<Install> {
        let prio = self.policy.prio;
        loop {
            let mut end = sr.m5_install_end;
            let waited = self.wait_m5_install(
                &mut end, || sr.read_pair_done(), "m5_rend_install", sr.fs_qid, slot, rgen,
                wait_ms, from_kick, db,
            );
            sr.m5_install_end = end;
            match waited? {
                Some(Ok(inst)) => return Ok(inst),
                Some(Err(_)) => {
                    sr.m5_installed = true;
                    drop(sr.ctx.consumed());
                    self.fw.release_killed_sched_page(sr.ta_qid);
                    self.fw.release_killed_sched_page(sr.fs_qid);
                }
                None => {}
            }
            if !sr.is_m5 || self.spec.is_j813_forms() || (sr.m5_installed && !sr.needs_reconfig) {
                return Ok(Install::Ready);
            }
            db.flush();
            let mut room = self.fw.reserve_room(SubmitRing::Sksm(usize::from(prio) * 3 + 2), 2)?;
            let _gate = self.fw.enter_kick_gate()?;
            if self.fw.reset_generation() != rgen { return Ok(Install::Recovered); }
            let (reconfig, ta_cfg_va, fs_cfg_va) =
                (sr.m5_installed, sr.records.gpu_va, sr.records.gpu_va + 0x100);
            let seed_ts = self.fw.qid_last_ts(sr.ta_qid);
            let init_seed = seed_ts | ((seed_ts & 0xff) << 40);
            let ta_seed = if crate::chip::m5_board().g17d_forms { seed_ts } else { init_seed };
            // SAFETY: the two configuration records occupy the first 0x1c0 bytes.
            let cfg = unsafe { core::slice::from_raw_parts_mut(sr.records.cpu, 0x1c0) };
            self.encode_render_configs(sr, cfg, !reconfig, true, Some([ta_seed, init_seed]));
            sr.append_ta_item(ta_cfg_va);
            sr.append_fs_item(fs_cfg_va);
            sr.publish_item_prods(RenderProducers::Both);
            let ring = 1u8 << prio;
            self.fw.submit_sksm_work_pair_m5(
                &mut room, sr.fs_qva, sr.fs_qid, sr.fs_item_prod as u16,
                sr.ta_qva, sr.ta_qid, sr.ta_item_prod as u16, sr.started & ring == 0,
            );
            sr.started |= ring;
            self.fw.published_or_lost(
                self.fw.ring_sksm_mailbox_doorbell(2, prio), "M5 render install doorbell refused",
            );
            sr.needs_reconfig = false;
            sr.m5_install_end = Some(((sr.ta_item_prod, sr.fs_item_prod), rgen, shim::timer_ns()));
        }
    }
    pub(crate) fn kick(
        &self, ddev: &AuroraDrmDevice<kernel::drm::Registered>,
        file: &kernel::drm::File<AuroraFile>, args: &uapi::drm_aurora_kick,
    ) -> Result {
        let mut pending = self.pending_kick.lock();
        let (mut outputs, mut out) = match pending.take() {
            Some(saved) if saved.matches(args) => (
                saved.outputs, OutFenceLease { queue: self, fence: saved.fence },
            ),
            old => {
                if let Some(saved) = old { self.abandon_kick(saved); }
                (KickOutputs::default(), OutFenceLease { queue: self, fence: None })
            }
        };
        let res = AuroraFile::with_kick_syncs(args, |inputs, signals| {
            self.kick_syncs(
                ddev, file, args.prod_bytes, args.flags, inputs, signals, &mut outputs, &mut out,
            )
        });
        let Err(e) = res else { return res };
        if !outputs.published { return Err(e); }
        if retry_kick(e) {
            *pending = Some(PendingKick {
                caller: ARef::from(&**kernel::current!()),
                request: *args,
                outputs,
                fence: out.fence.take(),
            });
            return Err(e);
        }
        self.kick_failed(e, true, &mut outputs, &mut out)
    }
    fn abandon_kick(&self, mut saved: PendingKick) {
        let mut out = OutFenceLease { queue: self, fence: saved.fence };
        let _ = self.kick_failed(ECANCELED, true, &mut saved.outputs, &mut out);
    }
    #[allow(clippy::too_many_arguments)]
    fn kick_syncs<'a>(
        &'a self, ddev: &AuroraDrmDevice<kernel::drm::Registered>,
        file: &kernel::drm::File<AuroraFile>, prod_bytes: u32, kick_flags: u64,
        in_syncs: &[uapi::drm_aurora_sync], out_syncs: &[uapi::drm_aurora_sync],
        outputs: &mut KickOutputs, out: &mut OutFenceLease<'a>,
    ) -> Result {
        if in_syncs.len() > MAX_IN_SYNCS || out_syncs.len() > MAX_OUT_SYNCS { return Err(EINVAL); }
        self.stamp_slot.drain_retired_timestamps();
        self.render_stamp_slot.drain_retired_timestamps();
        if self.spec.is_classic() { self.vm.drain_classic_render_timestamps(); }
        {
            let mut sib_slots: [Option<Arc<StampSlot>>; COMPUTE_CHANNELS_MAX + 1] =
                [const { None }; COMPUTE_CHANNELS_MAX + 1];
            {
                let g = self.inner.lock();
                let mut idx = 0usize;
                for sib in g.sksm_siblings.iter() {
                    if let Some(dst) = sib_slots.get_mut(idx) {
                        *dst = Some(sib.slot.clone());
                        idx += 1;
                    }
                }
                if let Some(sib) = g.render_sibling.as_ref() {
                    if let Some(dst) = sib_slots.get_mut(idx) {
                        *dst = Some(sib.slot.clone());
                    }
                }
            }
            for slot in sib_slots.into_iter().flatten() { slot.drain_retired_timestamps(); }
        }
        let resumed = outputs.published;
        let mut stack_wait: [Option<Fence>; 4] = [const { None }; 4];
        let mut stack_wait_len = 0usize;
        let mut heap_wait: KVec<Fence> = KVec::new();
        if in_syncs.len() > stack_wait.len() {
            heap_wait.reserve(in_syncs.len() - stack_wait.len(), GFP_KERNEL)?;
        }
        for s in in_syncs {
            let obj = SyncObj::lookup_handle(file, s.handle)?;
            let fence_opt = match s.sync_type {
                uapi::drm_aurora_sync_type_DRM_AURORA_SYNC_SYNCOBJ => {
                    if s.timeline_value != 0 { return Err(EINVAL); }
                    obj.fence_get()
                }
                uapi::drm_aurora_sync_type_DRM_AURORA_SYNC_TIMELINE_SYNCOBJ => {
                    if s.timeline_value != 0 {
                        if let Some(f) = obj.fence_get() {
                            f.chain_find_seqno(s.timeline_value)?
                        } else { None }
                    } else { None }
                }
                _ => return Err(EINVAL),
            };
            if let Some(f) = fence_opt {
                if stack_wait_len < stack_wait.len() {
                    stack_wait[stack_wait_len] = Some(f);
                    stack_wait_len += 1;
                } else { heap_wait.push(f, GFP_KERNEL)?; }
            }
        }
        if !resumed {
            *outputs = Self::prepare_outputs(file, out_syncs)?;
            *out = OutFenceLease::take(self);
        }
        let stopped = if out.fence.is_none() {
            Some(ENOMEM)
        } else if !self.fw.is_healthy() {
            Some(self.fw.stopped_error())
        } else if self.vm.is_faulted() { Some(EIO) } else { None };
        if let Some(e) = stopped { return self.kick_failed(e, resumed, outputs, out); }
        let mut fw_waits = FwWaits::new();
        let mut waits: KVec<Fence> = KVec::new();
        let mut inputs: KVec<Fence> = KVec::new();
        let firmware_cross_waits = self.spec.firmware_cross_waits();
        let no_query_access =
            (kick_flags & u64::from(uapi::drm_aurora_kick_flags_DRM_AURORA_KICK_NO_QUERY_ACCESS))
                != 0;
        let in_fences = if stack_wait_len == 0 { &[][..] } else { &stack_wait[..stack_wait_len] };
        for f in core::iter::Iterator::chain(in_fences.iter().flatten(), heap_wait.iter()) {
            let signaled = shim::fence_is_signaled(f.raw());
            if signaled && shim::fence_error(f.raw()) == 0 { continue; }
            if !signaled && firmware_cross_waits && fw_waits.adopt(f, self.vm.id, no_query_access) {
                continue;
            }
            let sorted = if !signaled && firmware_cross_waits {
                publication_waits(f, self.vm.id, no_query_access, &mut waits)
            } else { Ok(false) };
            let pushed = sorted.and_then(|published| {
                let to = if published { &mut inputs } else { &mut waits };
                Ok(to.push(f.clone(), GFP_KERNEL)?)
            });
            if let Err(e) = pushed { return self.kick_failed(e, resumed, outputs, out); }
        }
        let _pool_claim = self.claim_g17p_comp_pool();
        let mut prepared_ts = match self.mem
            .charging(|| self.prepare_kick_unlocked(ddev, prod_bytes)) {
            Ok(ts) => ts,
            Err(e) => return self.kick_failed(e, resumed, outputs, out),
        };
        self.kick_core(
            ddev, Some(prod_bytes), no_query_access, &mut fw_waits, waits, inputs, &mut prepared_ts,
            outputs, out, resumed,
        )?;
        if let Some((util_min, duration_ms)) = self.fw.syncobj_wait_hint() {
            file.set_syncobj_wait_hint(util_min, duration_ms);
        }
        Ok(())
    }
    fn prepare_outputs(
        file: &kernel::drm::File<AuroraFile>, out_syncs: &[uapi::drm_aurora_sync],
    ) -> Result<KickOutputs> {
        let mut stack_out: [Option<OutSync>; 4] = [const { None }; 4];
        let mut stack_out_len = 0usize;
        let mut heap_out: KVec<OutSync> = KVec::new();
        if out_syncs.len() > stack_out.len() {
            heap_out.reserve(out_syncs.len() - stack_out.len(), GFP_KERNEL)?;
        }
        let mut anchor_idx: Option<usize> = None;
        for (i, s) in out_syncs.iter().enumerate() {
            let obj = SyncObj::lookup_handle(file, s.handle)?;
            let item = match s.sync_type {
                uapi::drm_aurora_sync_type_DRM_AURORA_SYNC_SYNCOBJ => {
                    if s.timeline_value != 0 { return Err(EINVAL); }
                    (obj, s.sync_type, 0, None)
                }
                uapi::drm_aurora_sync_type_DRM_AURORA_SYNC_TIMELINE_SYNCOBJ => {
                    if s.timeline_value == 0 { return Err(EINVAL); }
                    let chain = FenceChain::new()?;
                    (obj, s.sync_type, s.timeline_value, Some(chain))
                }
                uapi::drm_aurora_sync_type_DRM_AURORA_SYNC_TIMELINE_CUMULATIVE => {
                    if s.timeline_value == 0 || anchor_idx.is_some() { return Err(EINVAL); }
                    let chain = FenceChain::new()?;
                    anchor_idx = Some(i);
                    (obj, s.sync_type, s.timeline_value, Some(chain))
                }
                _ => return Err(EINVAL),
            };
            if stack_out_len < stack_out.len() {
                stack_out[stack_out_len] = Some(item);
                stack_out_len += 1;
            } else { heap_out.push(item, GFP_KERNEL)?; }
        }
        let mut scope = None;
        if let Some(aidx) = anchor_idx {
            let anchor = if aidx < stack_out_len {
                &stack_out[aidx].as_ref().ok_or(EINVAL)?.0
            } else { &heap_out[aidx - stack_out_len].0 };
            let anchor_raw = anchor.as_raw();
            for (i, slot) in stack_out[..stack_out_len].iter().enumerate() {
                if i != aidx {
                    if let Some((obj, _, _, _)) = slot {
                        if obj.as_raw() == anchor_raw { return Err(EINVAL); }
                    }
                }
            }
            for (j, (obj, _, _, _)) in heap_out.iter().enumerate() {
                let i = stack_out_len + j;
                if i != aidx && obj.as_raw() == anchor_raw { return Err(EINVAL); }
            }
            if out_syncs.len() > 1 {
                if let Some(prev) = anchor.fence_get().filter(|f| !shim::fence_is_signaled(f.raw()))
                {
                    scope = Some((prev, shim::OutFence::new().ok_or(ENOMEM)?));
                }
            }
        }
        let tl_node = if anchor_idx.is_some() {
            Some(shim::TimelineNode::new().ok_or(ENOMEM)?)
        } else { None };
        Ok(KickOutputs {
            stack: stack_out, len: stack_out_len, heap: heap_out,
            anchor: anchor_idx.map(|index| OutputAnchor { index, scope, tl_node }),
            published: false,
        })
    }
    #[inline(always)]
    #[allow(clippy::too_many_arguments)]
    fn submit_classic_compute(
        &self, g: &mut QueueInner, db: &mut KickDoorbells<'_>, head: &mut Option<Deferred>,
        prepared_ts: &mut KVec<(u32, KBox<TsDropNode>)>, cmd: &DecodedCmd, cmds: &[DecodedCmd],
        ci: usize, stamp_prep: &mut StampPrep, room: &mut Option<RingRoom<'_>>,
        scs: crate::rt::classic::Seeds, classic_rt: bool,
        prior_render_bar: Option<(u64, u32, u32, bool)>, is_g15_abi: bool, drained: bool,
        long: bool, has_replay: bool, manager_freed: &mut Option<Arc<crate::vm::ClassicScsFw>>,
    ) -> Result<Fence> {
        let comp_in_flight = self.stamp_slot.in_flight() > 0;
        let fw_times = g.classic_comp.as_ref().map_or(FwTimes::None, |pipe| {
            if cmd.compute.sampler_heap != 0 || cmd.compute.sampler_count != 0 {
                return FwTimes::None;
            }
            let cw_off = (pipe.submitted as usize % CL_WORK_SLOTS) * CL_WORK_SLOT_STRIDE;
            // SAFETY: the ticks lie inside the work slot at `cw_off`.
            FwTimes::ClassicCompute(unsafe { pipe.work_obj.cpu.add(cw_off + CL_COMPUTE_TICKS_OFF) })
        });
        let (fence, stamp_val) = self.stamp_slot.push_full(stamp_prep, None, fw_times)?;
        let rollback = StampRollback::new(&self.fw, self.event_id, &self.stamp_slot, stamp_val);
        let (pool, unit, manager) = if scs.needed != 0 {
            let (refs, _seeds, k, page) = self.vm.commit_classic_scs()?;
            (refs, Some(k), page)
        } else {
            let (refs, page) = self.vm.commit_classic_compute_pool()?;
            (refs, None, page)
        };
        self.stamp_slot.set_ray(stamp_val, long, false);
        let pipe: &mut ClassicCompPipe = &mut **g.classic_comp.as_mut().ok_or(ENODEV)?;
        let cl_room = room.as_mut().ok_or(ENODEV)?;
        rollback.commit();
        attach_cmd_timestamps(&self.stamp_slot, stamp_val, cmd, has_replay, head, prepared_ts);
        let cwork = &pipe.work_obj;
        let scratch = &pipe.fw_scratch;
        let cached = &pipe.fw_cached;
        let cslot = (pipe.submitted as usize) % CL_WORK_SLOTS;
        let cw_off = cslot * CL_WORK_SLOT_STRIDE;
        let cs_off = cw_off + 0x2000;
        let cb_off = cw_off + 0x3000;
        let work_fw_va = cwork.gpu_va + cw_off as u64;
        let work_low_va = pipe.work_gva + cw_off as u64;
        let seq_fw_va = cwork.gpu_va + cs_off as u64;
        let stamp_va = scratch.gpu_va + CL_USER_STAMP_OFF as u64;
        let qinfo_va = cached.gpu_va + CL_QINFO_OFF as u64;
        let notifier_va = cached.gpu_va + (CL_NOTIFIER_OFF + 0x400) as u64;
        let fw_stamp_va = cached.gpu_va + CL_FW_STAMP_OFF as u64;
        let target_stamp = (stamp_val as u32).wrapping_mul(0x100);
        let comp_idx = self.fw.classic_next_compute_index();
        let is_first = !pipe.registered;
        pipe.submitted = pipe.submitted.wrapping_add(1);
        pipe.last_target = target_stamp;
        pipe.last_rgen = self.fw.reset_generation();
        let p = ComputeEncodeParams {
            desc_low_va: work_low_va, desc_fw_va: work_fw_va, seq_fw_va, qinfo_fw_va: qinfo_va,
            notifier_fw_va: notifier_va, fw_stamp_va,
            stats_fw_va: self.fw.classic_compute_activity_va(),
            descriptor_fw_va: pool.descriptor_fw, counter_fw_va: pool.counter_fw,
            its_fw_va: pool.its_fw, aux_fw_va: pool.aux_fw, aux_gva: pool.aux_gva,
            context_store_gva: pool.context_store_gva, pool_state_gva: pool.pool_state_gva,
            page_list_gva: pool.page_list_gva, cdm_base_va: cmd.compute.cdm_ctrl_stream_base,
            cdm_end_va: cmd.compute.cdm_ctrl_stream_end, sampler_heap_va: cmd.compute.sampler_heap,
            sampler_count: cmd.compute.sampler_count, usc_exec_base: self.usc_exec_base,
            preempt_va: pool.preempt_gva, stamp_va, ts_start_va: 0, ts_end_va: 0,
            context_id: self.vm.asid(), stamp_val: target_stamp, event_slot: self.event_id,
            uma_slot: pool.uma_slot, compute_index: comp_idx,
            binding_generation: self.vm.binding_generation(), is_g15s: is_g15_abi,
            classic: self.spec.classic,
            ray: cmd.compute_ray,
        };
        // SAFETY: `cw_off + 0x3040 <= CL_WORK_TOTAL_BYTES`.
        unsafe {
            let w_dst = core::slice::from_raw_parts_mut(cwork.cpu.add(cw_off), 0x1000);
            let s_dst = core::slice::from_raw_parts_mut(cwork.cpu.add(cs_off), 0x300);
            cmd::encode_classic_compute(w_dst, Some(s_dst), &p);
        }
        self.vm.mark_binding_published();
        cwork.clean_range_nodsb(cw_off, 0xc00);
        cwork.clean_range_nodsb(cs_off, 0x300);
        let mut c_head = pipe.head;
        if let Some((fs_user_stamp_va, fs_target, fs_ev, fs_had_initbm)) = prior_render_bar {
            let initbm = is_g15_abi || fs_had_initbm || self.fw.classic_initbm_in_flight();
            // SAFETY: `cb_off + 0x40 <= CL_WORK_TOTAL_BYTES` and `CL_RING_OFF` is a 256-entry ring.
            unsafe {
                push_classic_barrier(
                    cwork, cb_off, cached, CL_RING_OFF, &mut c_head,
                    fs_user_stamp_va, fs_target, fs_ev, target_stamp, initbm,
                );
            }
        }
        // SAFETY: ring lies inside `fw_cached`, threshold and qstate inside `fw_scratch`.
        unsafe {
            push_classic_ring(cached, CL_RING_OFF, &mut c_head, work_fw_va);
            pipe.head = c_head;
            core::ptr::write_volatile(
                scratch.cpu.add(CL_THRESHOLD_OFF).cast::<u32>(), (stamp_val as u32).to_le(),
            );
            shim::dsb_sy();
            core::ptr::write_volatile(
                scratch.cpu.add(CL_QSTATE_OFF + 0x40).cast::<u32>(), c_head.to_le(),
            );
            shim::dsb_sy();
        }
        let next_head = c_head;
        let defer = may_defer_classic_doorbell(
            comp_in_flight, true, is_first, cmds.get(ci + 1), drained,
        );
        match self.fw.enqueue_classic_work(
            cl_room, qinfo_va, next_head as u16, self.event_id as u8, is_first,
        ) {
            Ok(ch) => db.publish_classic(ch, defer),
            Err(e) => self.fw.published_or_lost(Err(e), "compute doorbell refused"),
        }
        pipe.registered = true;
        self.fw.classic_note_compute(self.vm.id, fence.clone(), classic_rt);
        *manager_freed = match unit {
            Some(k) => self.fw.classic_scs_bind(k, &manager, &fence),
            None => self.fw.classic_base_bind(&manager, &fence),
        };
        g.published_compute(
            cmd,
            ComputeMark { seq: cmd.cseq, kick: stamp_val, stamp: u64::from(target_stamp), ch: 0 },
        );
        if cmd.has_timestamps { g.pending_comp_ts = true; }
        g.last_was_compute = true;
        Ok(fence)
    }
    #[inline(always)]
    #[allow(clippy::too_many_arguments)]
    fn submit_sksm_compute<'a>(
        &self, g: &mut QueueInner, db: &mut KickDoorbells<'_>, head: &mut Option<Deferred>,
        prepared_ts: &mut KVec<(u32, KBox<TsDropNode>)>, fw_waits: &mut FwWaits, cmd: &DecodedCmd,
        cmds: &[DecodedCmd], ci: usize, stamp_prep: &mut StampPrep, room: &mut Option<RingRoom<'_>>,
        comp_slot: &Arc<StampSlot>, comp_ch: usize, comp_qid: u32, wn: Option<WnClaim<'a>>,
        wn_share: Option<WnShare<'a>>, compute_wn: &mut [SharedWn<'a>; COMPUTE_CHANNELS_MAX],
        prep_rgen: u64, drained: bool, long: bool, has_replay: bool,
    ) -> Result<Fence> {
        let fw_times = g.comp_graph(comp_ch).map_or(FwTimes::None, |sc| {
            if sc.is_m5 { FwTimes::M5Compute([0; 2]) } else { FwTimes::G17pCompute([0; 2]) }
        });
        let parent_retired = comp_slot.in_flight() == 0;
        let mut chan_deps = [(0u32, 0u64, 0u64); COMPUTE_CHANNELS_MAX];
        let mut chan_deps_len = 0;
        let back = cmd.compute.prior_compute;
        if back != 0 {
            for (i, sib) in g.sksm_siblings.iter().enumerate() {
                if sib.slot.in_flight() == 0 { continue; }
                let ch = i + 1;
                let through = g.comp_log.compute_prior(cmd.cseq, back, ch);
                if let CompThrough::At(m) = through {
                    if m.stamp <= sib.slot.retired_lockless() { continue; }
                }
                if let Some((q, ts)) = comp_kick_through(g.last_comp_kick[ch], through) {
                    chan_deps[chan_deps_len] = (q, ts, DEP_COMPLETION);
                    chan_deps_len += 1;
                }
            }
        }
        let (fence, stamp_val) = comp_slot.push_full(stamp_prep, None, fw_times)?;
        let rollback = StampRollback::new(&self.fw, comp_qid, comp_slot, stamp_val);
        let mut comp_prior_render = [None; RENDER_PAIRS_MAX];
        let mut through = [Through::Nothing; RENDER_PAIRS_MAX];
        if let Some(target) = ring::render_target(cmd) {
            let dep_class = m5_dependency_class(self.spec.is_m5_family());
            for (pair, (dep, at)) in comp_prior_render.iter_mut()
                .zip(through.iter_mut()).enumerate() {
                if self.render_busy(g, pair) {
                    *at = g.render_log.through(target, pair);
                    *dep = fs_kick_through(g.last_fs_kick[pair], *at)
                        .map(|(fqid, fts)| (fqid, fts, dep_class));
                }
            }
        }
        let producer = comp_prior_render.first().copied().flatten()
            .filter(|_| !self.spec.is_m5_family()).and_then(|_| match through.first() {
                Some(Through::At(m)) => { self.render_stamp_slot.pending_fence(m.stamp) }
                _ => self.render_stamp_slot.latest_pending(),
            });
        let shared_comp_seq = g.comp_seq;
        let sc: &mut SksmComputeGraph = g.comp_graph(comp_ch)?;
        let wn_turn = match (wn, wn_share) {
            (Some(claim), _) => WnTurn::Own(claim),
            (None, Some(share)) => WnTurn::Shared(share),
            (None, None) => return Err(ENODEV),
        };
        let sk_room = room.as_mut().ok_or(ENODEV)?;
        let is_m5 = sc.is_m5;
        let SksmPolicy { prio, policy, qos_class, qos_share } = self.policy;
        let qos_slot = sc.ctx.qos_id();
        let scheduler_va = sc.ctx.scheduler_va();
        let is_first = sc.submitted == 0;
        let kick_count = compute_kick_count(is_m5, shared_comp_seq, sc.submitted);
        let dslot = (sc.submitted as usize) % sc.desc_slots;
        let rslot = (sc.submitted as usize) % SKSM_COMP_REC_SLOTS;
        rollback.commit();
        attach_cmd_timestamps(comp_slot, stamp_val, cmd, has_replay, head, prepared_ts);
        let (wn_held, wn_kicks) = wn_turn.commit(
            comp_slot, stamp_val, sc.ctx.cpu(), prep_rgen, cmd.has_timestamps, COMPUTE_WN_KICKS,
        );
        let (wn_word, wn_idx) = (wn_held.word, wn_held.idx);
        compute_wn[comp_ch].open = Some(wn_held);
        let cfg_update = !is_m5 && (is_first || sc.needs_reconfig);
        let emit_cfg = cfg_update || (!is_m5 && sc.needs_steady_cfg);
        sc.needs_reconfig = false;
        sc.needs_steady_cfg = cfg_update;
        let (prev_ts, kick_ts) = self.fw.qid_next_ts(comp_qid);
        comp_slot.set_kick(stamp_val, kick_ts);
        comp_slot.set_ray(stamp_val, long, !is_m5 && cmd.compute_ray.gen1.enabled());
        let parent_ts = sc.kick_parent.take(prev_ts);
        let parent_pipelined = parent_ts == 0 || parent_retired;
        sc.submitted = sc.submitted.wrapping_add(1);
        sc.pool_used = true;
        let wn_off = 0x4000 + wn_idx * 0x100;
        let work_node_va = sc.ctx.va() + wn_off as u64;
        let desc_off = dslot * SKSM_COMP_DESC_STRIDE;
        let desc_fw_va = sc.descriptors.gpu_va + desc_off as u64;
        let desc_low_va = sc.desc_gva + desc_off as u64;
        let rec_off = rslot * SKSM_COMP_REC_STRIDE;
        let (cfg_cpu, cfg_va) = sc.cfg_record(rslot);
        let pred_va = sc.records.gpu_va + (rec_off + SKSM_COMP_PRED_OFF) as u64;
        let ann_va = sc.records.gpu_va + (rec_off + SKSM_COMP_ANN_OFF) as u64;
        let (ticks_cpu, ts_va) = sc.ticks(rslot);
        if !is_m5 { comp_slot.set_ticks(stamp_val, ticks_cpu.cast_const().cast()); }
        let target_stamp = (stamp_val as u32).wrapping_mul(0x100);
        sc.last_target_stamp = Some(target_stamp);
        let support_va = sc.support.gpu_va;
        // SAFETY: `ctx` is 48 KiB WC, `wn_idx < 63`, and `fl_state + 0` is coherent.
        unsafe {
            publish_sksm_work_node_wc(
                sc.ctx.cpu(), sc.ctx.va(), wn_idx, wn_word, COMPUTE_WN_KICKS, wn_kicks,
            );
            let fp = sc.fl_state.cpu.cast::<u64>();
            let fv = u64::from_le(core::ptr::read_volatile(fp)).wrapping_add(1);
            core::ptr::write_volatile(fp, fv.to_le());
        }
        let j813 = is_m5 && self.spec.is_j813_forms();
        let matrix_ops = is_m5 && (cmd.compute.compute_flags
                & uapi::drm_aurora_compute_flags_DRM_AURORA_COMPUTE_USES_MATRIX) != 0;
        let board = is_m5.then(crate::chip::m5_board);
        let cargs = SksmComputeArgs {
            desc_low_va,
            preempt_gva: sc.preempt_gva,
            operand_gva: sc.operand_gva,
            usage_gva: sc.usage_gva,
            usage_fw_va: sc.usage.gpu_va,
            cdm_base_va: cmd.compute.cdm_ctrl_stream_base,
            cdm_end_va: cmd.compute.cdm_ctrl_stream_end - 4,
            sampler_heap_va: cmd.compute.sampler_heap,
            sampler_count: cmd.compute.sampler_count,
            usc_exec_base: self.usc_exec_base,
            work_state_va: work_node_va,
            work_state_word: wn_word,
            free_list_slot: sc.fl_slot,
            free_list_control_va: sc.fl_ctrl.gpu_va,
            stamp_va: support_va + SKSM_SUPPORT_STAMP_OFF as u64,
            aux_stamp_va: support_va + (SKSM_SUPPORT_STAMP_OFF + 8) as u64,
            status_va: [support_va + 0x310, support_va + 0x318],
            ts_start_va: ts_va,
            ts_end_va: ts_va + 8,
            qid: comp_qid,
            channel_index: comp_ch as u32,
            context_id: self.vm.asid(),
            context_generation: self.vm.asid_generation(),
            kick_ts,
            kick_count,
            parent_pipelined,
            stamp_val: target_stamp,
            num_clusters: self.num_clusters,
            matrix_ops,
            resource_control: if cmd.has_resources {
                cmd.compute_plan.resource_control()
            } else if j813 {
                resources::J813_DEFAULT_RESOURCE_CONTROL
            } else {
                resources::DEFAULT_RESOURCE_CONTROL
            },
            resource_policy: if cmd.has_resources {
                cmd.compute_plan.resource_policy()
            } else if board.is_some_and(|b| b.g17p_regs) {
                resources::G17P_DEFAULT_RESOURCE_POLICY
            } else {
                resources::DEFAULT_RESOURCE_POLICY
            },
            g17d: is_m5 && crate::chip::m5_board().g17d_forms,
            j813,
            g17p_regs: board.is_some_and(|b| b.g17p_regs),
            ray: cmd.compute_ray,
        };
        let is_v26b123 = sc.is_v26b123;
        // SAFETY: `desc_off + 0x1000 <= descriptors.size`.
        let mcache_count = unsafe {
            let dst = core::slice::from_raw_parts_mut(sc.descriptors.cpu.add(desc_off), 0x1000);
            if is_m5 {
                cmd::encode_sksm_compute_m5(dst, &cargs);
                None
            } else if is_v26b123 {
                cmd::encode_sksm_compute_v25f84(dst, &cargs);
                None
            } else {
                cmd::encode_sksm_compute_g17p(dst, &cargs);
                if cmd.attachments.count != 0 {
                    cmd::write_sksm_compute_mcache_g17p(
                        dst, self.vm.asid(), &cmd.attachments.ranges[..cmd.attachments.count],
                    )
                } else { None }
            }
        };
        let mut comp_deps = [(0u32, 0u64, 0u64);
            RENDER_PAIRS_MAX + COMPUTE_CHANNELS_MAX + FW_WAITS];
        let mut comp_deps_len = 0;
        for dep in comp_prior_render.iter().flatten() {
            comp_deps[comp_deps_len] = *dep;
            comp_deps_len += 1;
        }
        comp_deps[comp_deps_len..comp_deps_len + chan_deps_len]
            .copy_from_slice(&chan_deps[..chan_deps_len]);
        comp_deps_len += chan_deps_len;
        let own_qid = (!is_m5).then_some(comp_qid);
        let fw_taken = fw_waits.take_for_qid(
            true, comp_ch, own_qid, &mut comp_deps[comp_deps_len..],
        );
        comp_deps_len += fw_taken;
        let ke_off = kick_entry_off(kick_ts);
        let j813 = is_m5 && crate::chip::m5_board().j813_forms;
        let g17p_regs = is_m5 && crate::chip::m5_board().g17p_regs;
        // SAFETY: `ke_off + 0x200 <= 0x20000`.
        unsafe {
            let ke = core::slice::from_raw_parts_mut(sc.kick_ring.cpu.add(ke_off), 0x200);
            let deps = &comp_deps[..comp_deps_len];
            let queue_va = sc.graph.gpu_va;
            let asid = self.vm.asid();
            let scs = cmd.compute_ray.scratch();
            if is_v26b123 {
                cmd::encode_sksm_kick_entry_v25f84(
                    ke, comp_qid, prio, kick_ts, parent_ts, deps, desc_fw_va, desc_low_va, queue_va,
                    qos_slot, asid, scs,
                );
            } else {
                cmd::encode_sksm_kick_entry_for(
                    ke, comp_qid, prio, kick_ts, parent_ts, parent_pipelined, deps, desc_fw_va,
                    desc_low_va, queue_va, qos_slot, asid, is_m5,
                    is_m5 && crate::chip::m5_board().g17d_forms, j813, g17p_regs, matrix_ops, scs,
                );
            }
            if let Some(count) = mcache_count {
                cmd::set_sksm_kick_entry_mcache(
                    ke, desc_low_va + cmd::G17P_MCACHE_OFFSET as u64, count,
                );
            }
        }
        // SAFETY: `rec_off + 0x840 <= records.size`; `ticks_cpu` has 0x10
        // bytes; `cfg_cpu` has `SKSM_QUEUE_CONFIG_BYTES` (`cfg_record`).
        unsafe {
            let rbase = sc.records.cpu.add(rec_off);
            core::ptr::write_bytes(ticks_cpu, 0, 0x10);
            if is_m5 || emit_cfg {
                let cfg = core::slice::from_raw_parts_mut(cfg_cpu, SKSM_QUEUE_CONFIG_BYTES);
                cmd::encode_sksm_queue_config(
                    cfg, sc.kick_gva, sc.kick_ring.gpu_va, comp_qid, (!is_m5 || j813) && is_first,
                    prio, 2, policy, self.vm.asid(), sc.fl_ctrl.gpu_va, sc.fl_gen, sc.fl_slot,
                    scheduler_va, qos_slot, is_m5 || cfg_update, sc.owner_pid, 0, u64::MAX,
                    u32::MAX, u32::MAX, (is_m5 && is_first).then_some(prev_ts),
                    is_m5 || cfg_update,
                );
            }
            let ann = core::slice::from_raw_parts_mut(rbase.add(0x800), 0x40);
            if is_m5 && !j813 {
                cmd::encode_sksm_kick_predecessor(ann, comp_qid, kick_ts);
            } else {
                cmd::encode_sksm_kick_announce(ann, comp_qid, prio, 2, kick_ts);
                if !is_m5 && is_first {
                    let pred = core::slice::from_raw_parts_mut(rbase.add(0x400), 0x40);
                    cmd::encode_sksm_kick_predecessor(pred, comp_qid, parent_ts);
                }
            }
        }
        if !is_m5 {
            if is_first { self.fw.activate_sksm_compute(); }
            if let Some(ref ch) = sc.context_high {
                // SAFETY: `ch.cpu` is 128 KiB coherent DMA memory.
                unsafe {
                    if is_first {
                        let ci = core::slice::from_raw_parts_mut(ch.cpu.add(0x200), 0x200);
                        cmd::encode_sksm_queue_context_item(
                            ci, desc_fw_va, sc.graph.gpu_va, comp_qid,
                        );
                        ch.clean_range(0x200, 0x200);
                    } else {
                        core::ptr::write_volatile(
                            ch.cpu.add(0x210).cast::<u64>(), desc_fw_va.to_le(),
                        );
                        ch.clean_range(0x200, 64);
                    }
                }
            }
        }
        self.fw.sksm_qos_publish(
            comp_slot, stamp_val, &[QosOwner { qid: comp_qid as u8, qos: qos_slot as u8, dm: 2 }],
            scheduler_va, qos_class, qos_share,
        );
        let cur_sleep_epoch = self.fw.sleep_epoch();
        let sleep_reconfig = sc.registered_sleep_epoch != cur_sleep_epoch;
        if sleep_reconfig {
            sc.registered = None;
            sc.registered_sleep_epoch = cur_sleep_epoch;
        }
        if j813 {
            /* J813 common26 reads [config, descriptor, KickAnnounce] on the item ring. */
            sc.append_item(cfg_va);
            sc.append_item(desc_fw_va);
        } else {
            if !is_m5 {
                if is_v26b123 && sc.registered != Some(prio) {
                    self.register_mailbox(
                        comp_qid, sc.kick_gva, 2, prio, "compute KSM mailbox register refused",
                    );
                    sc.registered = Some(prio);
                }
                sc.append_item(desc_fw_va);
            }
            if is_m5 || emit_cfg { sc.append_item(cfg_va); }
        }
        sc.append_item(ann_va);
        if !is_m5 && is_first { sc.append_item(pred_va); }
        sc.publish_item_prod();
        sc.rec_item_end[rslot] = Some(sc.item_prod);
        sc.desc_item_end[dslot] = Some(sc.item_prod);
        let m5_host = is_m5 && !j813;
        let ring = if m5_host { 0 } else { 1u8 << prio };
        self.fw.submit_sksm_work_slot(
            sk_room, sc.graph.gpu_va, comp_qid, sc.item_prod as u16,
            !m5_host && sc.started & ring == 0,
        );
        if !m5_host {
            sc.started |= ring;
            if !is_m5 && sc.grown_pool.is_some() { sc.grown_pool_last_pub_ns = fence::now_ns(); }
            self.fw.published_or_lost(
                self.fw.ring_sksm_mailbox_doorbell(2, prio), "compute doorbell refused",
            );
        } else {
            self.fw.published_or_lost(
                self.fw.sksm_submit_m5_compute(
                    comp_qid, sc.kick_gva, prio, is_first || sleep_reconfig, true,
                ),
                "M5 compute host port refused",
            );
            self.fw.note_m5_submission_history(1);
            db.publish(
                DoorbellKey { compute: true, dm: 2, prio },
                may_defer_doorbell(is_m5, !parent_retired, cmds.get(ci + 1), drained),
            );
        }
        g.last_comp_kick[comp_ch] = Some((comp_qid, kick_ts));
        g.published_compute(
            cmd, ComputeMark { seq: cmd.cseq, kick: kick_ts, stamp: stamp_val, ch: comp_ch as u8 },
        );
        if !is_m5 {
            let mut retained_producers: [Option<Fence>; 2] = [None, None];
            if let Some(p) = producer {
                self.render_stamp_slot.note_firmware_consumer(&p);
                comp_slot.set_producer(stamp_val, &p);
                retained_producers[0] = Some(p);
            } else if let Some(pf) = fw_waits.first_foreign_fence(Some(comp_qid)) {
                comp_slot.set_producer(stamp_val, &pf);
                retained_producers[0] = Some(pf);
            }
            if let Some(own) = fw_waits.own_fence(comp_qid) {
                comp_slot.note_firmware_consumer(&own);
                comp_slot.set_producer(stamp_val, &own);
                retained_producers[1] = Some(own);
            }
            g.retain(RETAINED_COMPUTE, stamp_val, cmd, retained_producers);
        }
        g.comp_seq += 1;
        g.comp_order[comp_ch] = g.comp_seq;
        if self.spec.firmware_cross_waits() && fw_waits.has_host_ts() {
            g.foreign_ts_writers.record(fw_waits);
        }
        let visible = cmd.compute.compute_flags
        & uapi::drm_aurora_compute_flags_DRM_AURORA_COMPUTE_VISIBLE_COMPLETION != 0;
        let visible_ok = !self.spec.compute_visible_completion() || visible;
        g.comp_visibility[comp_ch].publish(stamp_val, visible_ok);
        if self.spec.firmware_cross_waits() && visible_ok {
            fence::export_source(
                &fence,
                FwSource {
                    qid: comp_qid, ts: kick_ts, render: false, vm: self.vm.id, gen: prep_rgen,
                    has_host_ts: comp_slot.host_timestamps_pending(),
                },
            );
        }
        if cmd.has_timestamps { g.pending_comp_ts = true; }
        g.last_was_compute = true;
        Ok(fence)
    }
    #[inline(always)]
    #[allow(clippy::too_many_arguments)]
    fn submit_classic_render<'a>(
        &'a self, g: &mut QueueInner, db: &mut KickDoorbells<'a>, head: &mut Option<Deferred>,
        prepared_ts: &mut KVec<(u32, KBox<TsDropNode>)>, cmd: &DecodedCmd, cmds: &[DecodedCmd],
        ci: usize, stamp_prep: &mut StampPrep, room: &mut Option<RingRoom<'a>>,
        room2: &mut Option<RingRoom<'a>>, classic_render: Option<(ClassicRenderGuard<'_>, u64)>,
        render_scs: crate::rt::classic::Seeds, is_g15_abi: bool, drained: bool, long: bool,
        has_replay: bool, manager_freed: &mut Option<Arc<crate::vm::ClassicScsFw>>,
    ) -> Result<Fence> {
        let comp_in_flight = self.stamp_slot.in_flight() > 0;
        let comp_retired = if comp_in_flight { self.stamp_slot.retired_lockless() } else { 0 };
        let comp_pipe_info = if comp_in_flight {
            g.classic_comp.as_ref().and_then(|cp| {
                (cp.submitted > 0).then_some((
                    cp.fw_scratch.gpu_va + CL_USER_STAMP_OFF as u64, cp.last_target, cp.event_id,
                ))
            })
        } else { None };
        let (mut rp_guard, prepared_rgen) = classic_render.ok_or(ENODEV)?;
        if room.is_none() || room2.is_none() { return Err(ENODEV); }
        let st = (*rp_guard).as_mut().ok_or(ENODEV)?;
        let render_in_flight = st.stamp_slot.in_flight() > 0;
        let rslot = (st.pipe.submitted as usize) % CLASSIC_RENDER_SLOTS;
        let fw_times = st.pipe.pool.as_deref().map_or(FwTimes::None, |rp| rp.pass_ticks(rslot));
        let (fence, stamp_val) = st.stamp_slot.push_full(stamp_prep, None, fw_times)?;
        let rollback = StampRollback::new(&self.fw, st.pipe.fs_event_id, &st.stamp_slot, stamp_val);
        let want_scs = render_scs.needed != 0;
        let mode_changed = st.pipe.scs_mode != want_scs;
        let mut scs_guard = self.vm.lock_classic_scs_render();
        let scs_alloc = if want_scs { Some(&mut **(*scs_guard).as_mut().ok_or(ENODEV)?) } else {
            None
        };
        let scs_page = scs_alloc.as_deref().map(Vm::classic_scs_render_page);
        let (acq, reset_changed) = Vm::classic_render_acquire(
            st.pipe.pool.as_deref().ok_or(ENODEV)?, self.vm.id, rslot, prepared_rgen, mode_changed,
            scs_alloc,
        );
        drop(scs_guard);
        st.pipe.scs_mode = want_scs;
        st.stamp_slot.set_ray(stamp_val, long, false);
        rollback.commit();
        attach_cmd_timestamps(&st.stamp_slot, stamp_val, cmd, has_replay, head, prepared_ts);
        st.last_render_had_initbm = acq.init_buffer;
        if acq.init_buffer { st.stamp_slot.note_initbm(stamp_val, self.fw.classic_initbm_live()); }
        let initbm_live = self.fw.classic_initbm_in_flight();
        let geo = ClassicGeometry::new(
            &cmd.render, acq.heap_gva, self.num_clusters, self.spec.gpu_gen,
        );
        let cl_mode = shim::classic_vertex_clustering();
        let cl = if cmd::classic_cluster_eligible(
            &cmd.render, &geo, is_g15_abi, self.num_clusters, cl_mode,
        ) && acq.ct_gva != 0
            && acq.ct_meta_gva != 0
        {
            cmd::ClassicClusterLayout::new_for(
                &geo, acq.ct_gva, acq.ct_meta_gva, self.num_clusters,
                crate::vm::PB_HEAP_BYTES as u64,
            )
            .filter(|c| c.ct_bytes <= acq.ct_bytes && c.meta_bytes <= acq.ct_meta_bytes)
        } else {
            None
        };
        if let Some(ref c) = cl {
            if let Some(rp) = st.pipe.pool.as_deref() {
                let _ = rp.prepare_ct_meta(rslot, c.meta_bytes);
            }
        }
        let pipe: &mut crate::fw::ClassicRenderPipe = &mut st.pipe;
        if reset_changed {
            pipe.slot_target = [0; CLASSIC_RENDER_SLOTS];
            pipe.last_clustered_ta_target = 0;
        } else if !render_in_flight {
            pipe.last_clustered_ta_target = 0;
        }
        let prev_clustered_ta_target = pipe.last_clustered_ta_target;
        let rg = &pipe.rgraph;
        let rgc = &pipe.rgraph_cached;
        let rw = &pipe.rwork;
        let mark = RenderMark {
            seq: cmd.rseq, pair: 0, kick: stamp_val, stamp: u64::from(pipe.pair_id),
            initbm: acq.init_buffer,
        };
        let target_stamp = mark.classic_target();
        let is_first_r = !pipe.registered;
        let prev_submitted = pipe.submitted;
        let prev_fs_target = pipe.last_target;
        let draw_uuid = self.fw.classic_next_draw_uuid();
        pipe.submitted = pipe.submitted.wrapping_add(1);
        pipe.last_target = target_stamp;
        if cl.is_some() {
            pipe.last_clustered_ta_target = target_stamp;
        }
        pipe.last_rgen = prepared_rgen;
        g.published_render(cmd, mark);
        let rw_off = rslot * CL_R_WORK_SLOT_STRIDE;
        let ta_work_off = rw_off;
        let ta_seq_off = rw_off + 0x2000;
        let ta_bar_off = rw_off + 0x3000;
        let fs_work_off = rw_off + 0x4000;
        let fs_seq_off = rw_off + 0x6000;
        let fs_bar_off = rw_off + 0x7000;
        let rbase = rg.gpu_va;
        let rcbase = rgc.gpu_va;
        let ta_qinfo_va = rcbase + CL_R_TA_QINFO_OFF as u64;
        let fs_qinfo_va = rcbase + CL_R_FS_QINFO_OFF as u64;
        let rrefs = ClassicRenderRefs {
            ta_notifier: rbase + CL_R_TA_NOTIFIER_OFF as u64,
            fs_notifier: rcbase + CL_R_FS_NOTIFIER_OFF as u64,
            qinfo: [ta_qinfo_va, fs_qinfo_va],
            user_stamp: [
                rbase + CL_R_TA_USER_STAMP_OFF as u64, rbase + CL_R_FS_USER_STAMP_OFF as u64,
            ],
            fw_stamp: [rbase + CL_R_TA_FW_STAMP_OFF as u64, rcbase + CL_R_FS_FW_STAMP_OFF as u64],
            uma_mgr: acq.uma_mgr_fw,
            uma_aux: acq.uma_aux_fw,
            uma_gpu: acq.uma_gpu,
            pb_mgr: acq.pb_mgr_fw,
            pb_init_blocks: acq.pb_init_blocks,
            parameter_id: acq.parameter_id,
            activity: [self.fw.classic_ta_activity_va(), self.fw.classic_fs_activity_va()],
            counter: [acq.uma_submitted, acq.uma_submitted - 1],
            uma_submitted: acq.uma_submitted,
            uuid: draw_uuid,
            usc_base: self.usc_exec_base,
            event: [pipe.ta_event_id, pipe.fs_event_id],
            binding_generation: self.vm.binding_generation(),
        };
        let prefs = ClassicPassRefs {
            ta_work: rw.gpu_va + ta_work_off as u64,
            ta_work_gva: pipe.rwork_gva + ta_work_off as u64,
            fs_work: rw.gpu_va + fs_work_off as u64,
            fs_work_gva: pipe.rwork_gva + fs_work_off as u64, ta_seq: rw.gpu_va + ta_seq_off as u64,
            fs_seq: rw.gpu_va + fs_seq_off as u64, scene: acq.scene_fw, tpc_gva: acq.tpc_gva,
            tpc_fw: acq.tpc_fw, tilemap_gva: acq.tilemap_gva, heap_gva: acq.heap_gva,
            scene_user_gva: acq.scene_user_gva, scene_list_gva: acq.scene_list_gva,
            scratch_fw: acq.scratch_fw, pre_gva: acq.pre_gva, aux_gva: acq.aux_gva,
        };
        // SAFETY: `acq.scene_cpu` is 16 KiB; `rw_off + 0x8000 <= CL_R_WORK_TOTAL_BYTES`.
        unsafe {
            let sc = core::slice::from_raw_parts_mut(acq.scene_cpu, 0x800);
            cmd::encode_classic_scene(
                sc, &rrefs, &prefs, self.vm.asid(), target_stamp, acq.init_buffer,
            );
            let ta_w = core::slice::from_raw_parts_mut(rw.cpu.add(ta_work_off), 0x940);
            let ta_s = core::slice::from_raw_parts_mut(rw.cpu.add(ta_seq_off), 0x300);
            let fs_w = core::slice::from_raw_parts_mut(rw.cpu.add(fs_work_off), 0xca0);
            let fs_s = core::slice::from_raw_parts_mut(rw.cpu.add(fs_seq_off), 0x380);
            cmd::encode_classic_ta_v26(
                ta_w, ta_s, is_g15_abi, &rrefs, &prefs, &cmd.render, &geo, cl.as_ref(), self.vm.asid(),
                target_stamp, &cmd.render_ray[0],
            );
            cmd::encode_classic_fs_v26_for(
                fs_w, fs_s, is_g15_abi, self.spec.classic_fs_uma_ptc(),
                &rrefs, &prefs, &cmd.render, &geo, self.vm.asid(),
                target_stamp, &cmd.render_ray[1],
            );
            cmd::encode_classic_fs_attachments(
                fs_s, is_g15_abi, cmd.attachments .ranges .get(..cmd.attachments.count)
                .unwrap_or(&[]),
            );
        }
        rw.clean_range_nodsb(ta_work_off, 0x940);
        rw.clean_range_nodsb(ta_seq_off, 0x300);
        rw.clean_range_nodsb(fs_work_off, 0xca0);
        rw.clean_range_nodsb(fs_seq_off, 0x380);
        self.vm.mark_binding_published();
        let (ta_comp_t, frag_comp_t) = ring::render_compute_targets(cmd);
        let ta_comp_bar = ta_comp_t.and_then(|seq| {
            resolve_classic_comp_bar(
                &g.comp_log, seq, comp_in_flight, comp_pipe_info, comp_retired,
            )
        });
        let frag_comp_bar = frag_comp_t.and_then(|seq| {
            resolve_classic_comp_bar(
                &g.comp_log, seq, comp_in_flight, comp_pipe_info, comp_retired,
            )
        });
        let ta_head_before = pipe.ta_head;
        let mut ta_head = ta_head_before;
        let mut ta_waited_kick = 0u64;
        if acq.init_buffer && (ta_comp_bar.is_some() || is_g15_abi) {
            let init_bar = if is_g15_abi {
                comp_pipe_info.map(|(va, target, ev)| (va, target, ev, u64::MAX))
            } else {
                ta_comp_bar
            };
            if let Some((va, target, ev, kick)) = init_bar {
                // SAFETY: `ta_bar_off + 0x80 <= CL_R_WORK_TOTAL_BYTES`; TA ring has 256 entries.
                unsafe {
                    push_classic_barrier(
                        rw, ta_bar_off + 0x40, rgc, CL_R_TA_RING_OFF, &mut ta_head,
                        va, target, ev, target_stamp, true,
                    );
                }
                ta_waited_kick = kick;
            }
        }
        if acq.init_buffer {
            // SAFETY: `CL_R_TA_RING_OFF` is a 256-entry ring inside `rgc`.
            unsafe {
                push_classic_ring(rgc, CL_R_TA_RING_OFF, &mut ta_head, acq.scene_fw + 0x300);
            }
        }
        let mut ta_waited_prior_fs = false;
        if !acq.init_buffer && render_in_flight
            && cmd.render.ta_prior_render != 0 && prev_submitted > 0 && prev_fs_target != 0 {
            // SAFETY: `ta_bar_off + 0x40 <= CL_R_WORK_TOTAL_BYTES`; TA ring has 256 entries.
            unsafe {
                push_classic_barrier(
                    rw, ta_bar_off, rgc, CL_R_TA_RING_OFF, &mut ta_head,
                    rrefs.fw_stamp[1], prev_fs_target, pipe.fs_event_id, target_stamp, initbm_live,
                );
            }
            ta_waited_prior_fs = true;
        }
        if !acq.init_buffer
            && classic_needs_clustered_ta_barrier(
                cl.is_some(), render_in_flight, prev_clustered_ta_target, ta_waited_prior_fs,
                prev_fs_target,
            )
        {
            // Serialize clustered TAs on the shared per-pool CT buffer while keeping TA(N+1)
            // overlapped with FS(N).
            // SAFETY: `ta_bar_off + 0xc0 <= CL_R_WORK_TOTAL_BYTES`; TA ring has 256 entries.
            unsafe {
                push_classic_barrier(
                    rw, ta_bar_off + 0x80, rgc, CL_R_TA_RING_OFF, &mut ta_head,
                    rrefs.fw_stamp[0], prev_clustered_ta_target, pipe.ta_event_id, target_stamp,
                    initbm_live,
                );
            }
        }
        if let Some((va, target, ev, kick)) = ta_comp_bar {
            if kick > ta_waited_kick {
                // SAFETY: `ta_bar_off + 0x80 <= CL_R_WORK_TOTAL_BYTES`; TA ring has 256 entries.
                unsafe {
                    push_classic_barrier(
                        rw, ta_bar_off + 0x40, rgc, CL_R_TA_RING_OFF, &mut ta_head,
                        va, target, ev, target_stamp, acq.init_buffer || initbm_live,
                    );
                }
                ta_waited_kick = kick;
            }
        }
        // SAFETY: `CL_R_TA_RING_OFF` lies in `rgc`; threshold & qstate lie inside `rg`.
        unsafe {
            push_classic_ring(rgc, CL_R_TA_RING_OFF, &mut ta_head, prefs.ta_work);
            pipe.ta_head = ta_head;
            core::ptr::write_volatile(
                rg.cpu.add(CL_R_THRESHOLD_OFF).cast::<u32>(), (stamp_val as u32).to_le(),
            );
            core::ptr::write_volatile(
                rg.cpu.add(CL_R_THRESHOLD_OFF + 8).cast::<u32>(), (stamp_val as u32).to_le(),
            );
            shim::dsb_sy();
            core::ptr::write_volatile(
                rg.cpu.add(CL_R_TA_QSTATE_OFF + 0x40).cast::<u32>(), ta_head.to_le(),
            );
            shim::dsb_sy();
        }
        let fs_head_before = pipe.fs_head;
        let mut fs_head = fs_head_before;
        if let Some((va, target, ev, kick)) = frag_comp_bar {
            if kick > ta_waited_kick {
                // SAFETY: `fs_bar_off + 0x40 <= CL_R_WORK_TOTAL_BYTES`; FS ring has 256 entries.
                unsafe {
                    push_classic_barrier(
                        rw, fs_bar_off, rgc, CL_R_FS_RING_OFF, &mut fs_head,
                        va, target, ev, target_stamp, acq.init_buffer || initbm_live,
                    );
                }
            }
        }
        // SAFETY: `CL_R_FS_RING_OFF` lies in `rgc`; `CL_R_FS_QSTATE_OFF` lies in `rg`.
        unsafe {
            push_classic_ring(rgc, CL_R_FS_RING_OFF, &mut fs_head, acq.scene_fw + 0x340);
            push_classic_ring(rgc, CL_R_FS_RING_OFF, &mut fs_head, prefs.fs_work);
            pipe.fs_head = fs_head;
            shim::dsb_sy();
            core::ptr::write_volatile(
                rg.cpu.add(CL_R_FS_QSTATE_OFF + 0x40).cast::<u32>(), fs_head.to_le(),
            );
            shim::dsb_sy();
        }
        let ta_entries = ta_head.wrapping_sub(ta_head_before) & 0xff;
        let fs_entries = fs_head.wrapping_sub(fs_head_before) & 0xff;
        // Coalesce consecutive busy same-pipe Classic render passes into one FS + TA SubmitRecord,
        // keeping cold-first / unregistered / InitBM passes separate so the GPU starts at once.
        let defer = may_defer_classic_doorbell(
            render_in_flight, false, is_first_r, cmds.get(ci + 1), drained,
        );
        let rec = ClassicRenderSubmit {
            fs_qinfo_va,
            ta_qinfo_va,
            fs_head: fs_head as u16,
            ta_head: ta_head as u16,
            fs_event_id: pipe.fs_event_id as u8,
            ta_event_id: pipe.ta_event_id as u8,
            new_queue: is_first_r,
            ta_entries,
            fs_entries,
        };
        if let (Some(fs_room), Some(ta_room)) = (room.take(), room2.take()) {
            db.publish_classic_render(rec, fs_room, ta_room, defer, acq.init_buffer);
        }
        pipe.slot_target[rslot] = target_stamp;
        pipe.slot_ta_head[rslot] = ta_head;
        pipe.slot_fs_head[rslot] = fs_head;
        pipe.registered = true;
        if let Some(page) = scs_page.as_ref() {
            *manager_freed = pipe.scs_bound.bind(page, &fence);
        }
        if !self.fw.is_healthy() { st.stamp_slot.abort_all(EIO); }
        drop(rp_guard);
        self.fw.classic_note_render(
            self.vm.id, fence.clone(), cmd.render.render_flags
            & uapi::drm_aurora_render_flags_DRM_AURORA_RENDER_MESH_OUTPUT != 0, acq.init_buffer,
        );
        if cmd.has_timestamps { g.pending_render_ts = true; }
        g.last_was_compute = false;
        Ok(fence)
    }
    #[inline(always)]
    #[allow(clippy::too_many_arguments)]
    fn submit_sksm_render<'a>(
        &self, g: &mut QueueInner, db: &mut KickDoorbells<'_>, head: &mut Option<Deferred>,
        prepared_ts: &mut KVec<(u32, KBox<TsDropNode>)>, fw_waits: &mut FwWaits,
        cmd: &DecodedCmd, cmds: &[DecodedCmd], ci: usize,
        stamp_prep: &mut StampPrep, room: &mut Option<RingRoom<'_>>,
        room2: &mut Option<RingRoom<'_>>, rend_slot: &Arc<StampSlot>, rend_pair: usize,
        wn: Option<WnClaim<'a>>, wn_share: Option<WnShare<'a>>,
        render_wn: &mut [SharedWn<'a>; RENDER_PAIRS_MAX],
        render_power: &mut Option<crate::fw::RenderPowerHold<'_>>,
        render_layout: Option<SksmTargetLayout>, mesh_storage: u64, prep_rgen: u64, drained: bool,
        long: bool, has_replay: bool,
    ) -> Result<Fence> {
        let (fs_qid, fw_times) = g.render_graph(rend_pair).map_or((u32::MAX, FwTimes::None), |sr| {
            let rslot = (sr.submitted as usize) % SKSM_RENDER_REC_SLOTS;
            let at = rslot * SKSM_RENDER_REC_STRIDE + SKSM_REC_TS_OFF;
            // SAFETY: `at + 0x20 <= records.size`.
            let p = unsafe { sr.records.cpu.add(at) }.cast::<u64>();
            (sr.fs_qid, if sr.is_m5 { FwTimes::M5Render(p) } else { FwTimes::G17pRender(p) })
        });
        let rend_in_flight = rend_slot.in_flight();
        let rend_busy = rend_in_flight > 0;
        let batch_renders = cmds.iter().filter(|c| {
                c.pkt_type == uapi::drm_aurora_pkt_type_DRM_AURORA_PKT_RENDER as u16
            }).count().min(u16::MAX as usize) as u16;
        let render_backlog = g.backlog[LANE_RENDER].len();
        let (fence, stamp_val) = rend_slot.push_full(stamp_prep, None, fw_times)?;
        let rollback = StampRollback::new(&self.fw, fs_qid, rend_slot, stamp_val);
        let mut prior_comp_kicks = [None; COMPUTE_CHANNELS_MAX];
        if self.stamp_slot.in_flight() > 0 { prior_comp_kicks[0] = g.last_comp_kick[0]; }
        for (ch, sib) in g.sksm_siblings.iter().enumerate() {
            if sib.slot.in_flight() > 0 { prior_comp_kicks[ch + 1] = g.last_comp_kick[ch + 1]; }
        }
        let (ta_comp_target, frag_comp_target) = ring::render_compute_targets(cmd);
        let producer = (!self.spec.is_m5_family()).then(|| ta_comp_target.max(frag_comp_target))
            .flatten().filter(|_| prior_comp_kicks[0].is_some())
            .and_then(|t| match g.comp_log.through(t, 0) {
                CompThrough::Nothing => None,
                CompThrough::At(m) => self.stamp_slot.pending_fence(m.stamp),
                CompThrough::Newest => self.stamp_slot.latest_pending(),
            });
        let other_pair = 1 - rend_pair;
        let other_busy = self.render_busy(g, other_pair);
        let mut other_fs_kick = if other_busy { g.last_fs_kick[other_pair] } else { None };
        let footprint = Footprint::of(cmd).filter(|_| g.render_live.is_some());
        let mut hazards = [None; RENDER_PAIRS_MAX];
        if let (Some(f), Some(live)) = (footprint.as_ref(), g.render_live.as_ref()) {
            if !render_covered(cmd) {
                let depth = render_depth(true, self.spec.render_pairs());
                let start = rend_pair * depth;
                hazards[rend_pair] = prior_fragment(
                    &live[start..start + depth], f, rend_slot.retired_lockless(), stamp_val,
                    self.spec.render_pairs() == 1,
                );
                if other_busy {
                    hazards[other_pair] = self.render_overlap(g, f, Some(other_pair), 0)
                        .map(|(_, kick, _)| kick);
                }
            } else if let Some(target) = cross_pair_prior(cmd, true) {
                if self.spec.is_m5_family() {
                    hazards[rend_pair] = self.render_overlap(g, f, Some(rend_pair), target)
                        .map(|(_, kick, _)| kick);
                }
                if other_busy {
                    let overlap = self.render_overlap(g, f, Some(other_pair), target)
                        .map(|(_, kick, _)| kick);
                    other_fs_kick = g.render_log.render_wait(
                        target, other_pair, other_fs_kick, overlap,
                    );
                }
            }
        }
        let is_m5_pre = self.spec.is_m5_family();
        let (ta_log_through, frag_log_through) = if is_m5_pre {
            (
                same_pair_log_through(
                    &g.render_log, cmd.rseq, cmd.render.ta_prior_render, rend_pair,
                ),
                same_pair_log_through(
                    &g.render_log, cmd.rseq, cmd.render.frag_prior_render, rend_pair,
                ),
            )
        } else { (Through::Newest, Through::Newest) };
        let comp_dep_class = m5_dependency_class(is_m5_pre);
        let mut ta_comp_deps = [(0u32, 0u64, 0u64); COMPUTE_CHANNELS_MAX];
        let mut fs_comp_deps = [(0u32, 0u64, 0u64); COMPUTE_CHANNELS_MAX];
        let (ta_comp_n, fs_comp_n) = resolve_render_compute_deps(
            &g.comp_log, &prior_comp_kicks, ta_comp_target, frag_comp_target,
            promote_frag_compute_to_ta(is_m5_pre, self.spec.render_pairs(), other_busy),
            comp_dep_class, &mut ta_comp_deps, &mut fs_comp_deps,
        );
        let sr: &mut SksmRenderGraph = g.render_graph(rend_pair)?;
        let wn_turn = match (wn, wn_share) {
            (Some(claim), _) => WnTurn::Own(claim),
            (None, Some(share)) => WnTurn::Shared(share),
            (None, None) => return Err(ENODEV),
        };
        let (ta_ids, fs_ids) = cmd::render_object_ids(sr.obj_pred).ok_or(EOVERFLOW)?;
        let sk_room = room.as_mut().ok_or(ENODEV)?;
        let is_m5 = sr.is_m5;
        let is_v26b123 = sr.is_v26b123;
        let has_gtp = sr.has_gtp;
        let g17d = is_m5 && crate::chip::m5_board().g17d_forms;
        let j813 = is_m5 && self.spec.is_j813_forms();
        let m5_host = is_m5 && !j813;
        let SksmPolicy { prio, qos_class: row_qos_class, qos_share, .. } = self.policy;
        let qos_slot = sr.ctx.qos_id();
        let scheduler_va = sr.ctx.scheduler_va();
        let pb_va = sr.pb_graph.gpu_va;
        let bulk = sr.bulk.as_ref().ok_or(ENODEV)?;
        let layout = render_layout.ok_or(EINVAL)?;
        let ta_room = if sksm_render_uses_shared_work_ring(is_m5) {
            None
        } else {
            Some(room2.as_mut().ok_or(ENODEV)?)
        };
        let state_obj = &bulk.state_obj;
        let ordinal = sr.submitted;
        let is_first = ordinal == 0;
        let rslot = (ordinal as usize) % sksm_render_slots(is_m5);
        let (rec_gva, rec_cpu, bytes) = sr.records_in_use(bulk);
        let clear = layout.clear_range(is_m5, rslot, sr.targets.stride() as usize, bytes)
            .ok_or(ERANGE)?;
        let rec_slot = (ordinal as usize) % SKSM_RENDER_REC_SLOTS;
        if render_power.is_some() { self.fw.sksm_render_powered()?; }
        rollback.commit();
        if !sr.tvb_published { sr.publish_tvb(&self.vm); sr.tvb_published = true; }
        attach_cmd_timestamps(rend_slot, stamp_val, cmd, has_replay, head, prepared_ts);
        let (wn_held, wn_kicks) = wn_turn.commit(
            rend_slot, stamp_val, sr.ctx.cpu(), prep_rgen, cmd.has_timestamps, RENDER_WN_KICKS,
        );
        let (wn_word, wn_idx) = (wn_held.word, wn_held.idx);
        render_wn[rend_pair].open = Some(wn_held);
        let cfg_update = sksm_render_cfg_identity_update(is_first, sr.needs_reconfig);
        let emit_cfg = j813 || (!is_m5 && cfg_update);
        sr.needs_reconfig = false;
        let (prev_ts, kick_ts) = self.fw.qid_next_ts(sr.ta_qid);
        let _ = self.fw.qid_next_ts(sr.fs_qid);
        rend_slot.set_kick(stamp_val, kick_ts);
        rend_slot.set_ray(stamp_val, long, false);
        let ancestor = (ordinal > 0).then(|| prev_ts.wrapping_sub(1) & ((1u64 << 40) - 1));
        let pass_seq = (kick_ts & 0xff) as u8;
        sr.submitted = sr.submitted.wrapping_add(1);
        sr.plan_pool_used = true;
        let wn_off = 0x4000 + wn_idx * 0x100;
        let kick_record_va = sr.ctx.va() + wn_off as u64;
        let desc_off = rslot * SKSM_RENDER_DESC_STRIDE;
        let ta_desc_fw_va = sr.descriptors.gpu_va + desc_off as u64;
        let ta_desc_low_va = sr.desc_gva + desc_off as u64;
        let fs_desc_fw_va = ta_desc_fw_va + 0x4000;
        let fs_desc_low_va = ta_desc_low_va + 0x4000;
        let rec_off = rec_slot * SKSM_RENDER_REC_STRIDE;
        let ta_cfg_va = sr.records.gpu_va + rec_off as u64;
        let fs_cfg_va = sr.records.gpu_va + (rec_off + 0x100) as u64;
        let ta_ann_va = sr.records.gpu_va + (rec_off + 0x200) as u64;
        let fs_ann_va = sr.records.gpu_va + (rec_off + 0x300) as u64;
        let ts_va = sr.records.gpu_va + (rec_off + SKSM_REC_TS_OFF) as u64;
        let state_off = rslot * SKSM_STATE_SLOT_STRIDE;
        let (ta_page, fs_page, aux_page) = sksm_state_pages(is_m5, self.num_clusters);
        let deflake_va = sr.state_gva + state_off as u64;
        let ta_status_va = deflake_va + ta_page as u64;
        let [ta_usage_fw_va, fs_usage_fw_va] = if is_m5 {
            let (off, usage) = m5_render_usage(sr.ta_support.gpu_va, rslot);
            // SAFETY: rslot owns this pair within the support page until
            // retirement. The ring publish orders these WC stores.
            unsafe { core::ptr::write_bytes(sr.ta_support.cpu.add(off), 0, 2 * M5_USAGE_BYTES); }
            usage
        } else { [0; 2] };
        let fs_status_va = deflake_va + fs_page as u64;
        let fs_status_fw_va = state_obj.gpu_va + (state_off + fs_page) as u64;
        let aux_fb_va = deflake_va + aux_page as u64;
        let num_clusters: u32 = self.num_clusters;
        // SAFETY: offsets lie inside `SKSM_STATE_SLOT_STRIDE` (`0x18000`) of `state_obj`.
        unsafe {
            core::ptr::write_bytes(state_obj.cpu.add(state_off + ta_page), 0, 64);
            core::ptr::write_bytes(state_obj.cpu.add(state_off + fs_page), 0, 64);
            if sr.aux_fb_dirty[rslot] {
                core::ptr::write_bytes(state_obj.cpu.add(state_off + aux_page), 0, 0x8000);
                sr.aux_fb_dirty[rslot] = false;
            }
            if !is_m5 && !is_v26b123 {
                let vp = core::slice::from_raw_parts_mut(
                    state_obj.cpu.add(state_off + 0x900), 0x28,
                );
                cmd::encode_sksm_viewport(
                    vp, cmd.render.width_px.max(1), cmd.render.height_px.max(1), 0x0c00,
                );
            } else if num_clusters <= 4 {
                let vp_off = if num_clusters == 4 { 0x1000 } else { 0x9c0 };
                let vp = core::slice::from_raw_parts_mut(
                    state_obj.cpu.add(state_off + vp_off), 0x28,
                );
                cmd::encode_sksm_viewport(
                    vp, cmd.render.width_px.max(1), cmd.render.height_px.max(1), 0x3000,
                );
            }
        }
        let scene_idx = if is_m5 {
            SKSM_PB_FIRST_SCENE + ((ordinal as usize) % (SKSM_PB_SCENES - SKSM_PB_FIRST_SCENE))
        } else { SKSM_PB_FIRST_SCENE + rslot };
        let scene_table_off: usize = if is_m5 { 0x400 } else { 0x38000 };
        let pb_counter_off: usize = if is_m5 { 0x200 } else { 0x28000 };
        let scene_off = scene_table_off + scene_idx * 0x80;
        // SAFETY: `scene_off + 0x80` and `0x0c` lie inside `pb_graph`.
        unsafe {
            core::ptr::write_volatile(sr.pb_graph.cpu.add(scene_off + 0x48).cast::<u32>(), 0);
            core::ptr::copy_nonoverlapping(
                1u64.to_le_bytes().as_ptr(), sr.pb_graph.cpu.add(scene_off + 0x4c), 8,
            );
            core::ptr::write_volatile(sr.pb_graph.cpu.add(0x0c).cast::<u32>(), sr.pb_slot.to_le());
        }
        let scene_va = pb_va + (scene_off as u64);
        let scene_end_va = pb_va + (scene_table_off as u64) + (SKSM_PB_SCENES as u64) * 0x80;
        let (scratch_slots, scratch_stride, metric_stride) = if is_m5 {
            (SKSM_PB_SCENES, 64usize, 64usize)
        } else { (0x24usize, 0x20usize, 4usize) };
        let (pm_scratch, pm_metric) = cmd::sksm_scene_registers(
            is_m5, scene_idx, sr.pb_scratch_gva, sr.metrics_client_gva, scratch_slots,
            scratch_stride, metric_stride,
        );
        let target_stamp = (stamp_val as u32).wrapping_mul(0x100);
        sr.last_target_stamp = Some(target_stamp);
        let prev_target = target_stamp.wrapping_sub(0x100);
        let busy = |support: &FwObj| {
            // SAFETY: the graph pins both support pages through publication.
            let raw = unsafe {
                core::ptr::read_volatile(support.cpu.add(SKSM_SUPPORT_STAMP_OFF).cast::<u32>())
            };
            !crate::target::stamp_passed(u32::from_le(raw), prev_target, is_m5)
        };
        let fragment_busy = ordinal > 0 && busy(&sr.fs_support);
        let m5_order = if is_m5 {
            m5_same_pair_order(
                ordinal, prev_ts, fragment_busy, cmd.render.ta_prior_render,
                cmd.render.frag_prior_render, hazards[rend_pair].is_some(), ta_log_through,
                frag_log_through,
            )
        } else {
            M5SamePairOrder {
                ta_wait_ts: (ordinal > 0 && cmd.render.ta_prior_render != 0).then_some(prev_ts),
                skip_same_pair_hazard_ta: false, fs_parent_class: 3, fs_aux_control: 3,
            }
        };
        let m5_pair_busy = is_m5 && fragment_busy && busy(&sr.ta_support);
        let (tilemap_va, layermeta_va, heapmeta_va) = {
            let base_va = rec_gva + clear.start as u64;
            // SAFETY: clear_range checked the slot and backing before commit.
            // Publication orders the WC stores with the commands.
            unsafe { core::ptr::write_bytes(rec_cpu.add(clear.start), 0, clear.len()) };
            (base_va, base_va + layout.layer_off, base_va + layout.heap_off)
        };
        let tpc_size = layout.tpc;
        let tpc_va = sr.tpc_in_use();
        let gtp_va = sr.targets.geometry().gtp_va(tpc_va, has_gtp);
        let (sgx_2104, sgx_210c) = self.fw.sgx_render_hw_ids();
        let rargs = SksmRenderArgs {
            pkt: &cmd.render,
            usc_exec_base: self.usc_exec_base,
            context_id: self.vm.asid(),
            context_generation: self.vm.asid_generation(),
            ta_qid: sr.ta_qid,
            render_channel: rend_pair as u32,
            fs_qid: sr.fs_qid,
            ta_desc_low_va,
            fs_desc_low_va,
            ta_stamp_va: sr.ta_support.gpu_va + SKSM_SUPPORT_STAMP_OFF as u64,
            ta_aux_stamp_va: sr.ta_support.gpu_va + (SKSM_SUPPORT_STAMP_OFF + 8) as u64,
            fs_stamp_va: sr.fs_support.gpu_va + SKSM_SUPPORT_STAMP_OFF as u64,
            fs_aux_stamp_va: sr.fs_support.gpu_va + (SKSM_SUPPORT_STAMP_OFF + 8) as u64,
            stamp_val: target_stamp,
            ordinal,
            ta_kick_ts: kick_ts,
            fs_kick_ts: kick_ts,
            pass_seq,
            pb_slot: sr.pb_slot,
            cluster_affinity: sr.cluster_affinity,
            pb_va,
            scene_va,
            scene_end_va,
            pm_scratch,
            pm_metric,
            fl_slot: sr.fl_slot,
            fl_ctrl_va: sr.fl_ctrl.gpu_va,
            kick_record_va,
            tilemap_va,
            heapmeta_va,
            layermeta_va,
            tpc_va,
            tpc_size,
            gtp_va,
            deflake_va,
            ta_status_va,
            ta_usage_fw_va,
            fs_status_va,
            fs_status_fw_va,
            fs_usage_fw_va,
            aux_fb_va,
            timestamp_va: ts_va,
            sgx_2104,
            sgx_210c,
            num_clusters,
            fragment_busy,
            fs_aux_control: if j813 { 0 } else { m5_order.fs_aux_control },
            ta_notify: if is_m5 { true } else {
                cmd::ta_notify_for_depth(
                    ordinal, rend_in_flight, batch_renders, render_backlog,
                    sksm_render_slots(false),
                )
            },
            work_state_word: wn_word,
            ta_ids,
            fs_ids,
            stages: if cmd.has_resources { cmd.render_plan.stages } else {
                resources::RENDER_DEFAULT_STAGES
            },
            g17d,
            j813,
            g17p_regs: is_m5 && crate::chip::m5_board().g17p_regs,
            mesh_class: if cmd.has_resources { cmd.render_plan.mesh_class } else {
                resources::MESH_CLASS_NONE
            },
            mesh_storage,
            ray: cmd.render_ray,
        };
        // SAFETY: the slot is host-owned until publication. TA occupies at most
        // 0x1000 bytes, FS at most 0x3000 at +0x4000, within the 0x8000-byte slot.
        let (ta_rce, fs_rce) = unsafe {
            let ta = sr.descriptors.cpu.add(desc_off);
            let fs = ta.add(template::FRAGMENT_OFFSET);
            if let Some(tpl) = sr.template.as_deref_mut() {
                let fs = &mut *fs.cast::<[u8; template::FRAGMENT_BYTES]>();
                if is_m5 {
                    let ta = &mut *ta.cast::<[u8; template::TA_BYTES]>();
                    template::encode(ta, fs, rslot, &rargs, tpl).0
                } else {
                    let ta = &mut *ta.cast::<[u8; template::G17P_TA_BYTES]>();
                    template::encode_g17p(ta, fs, rslot, &rargs, tpl).0
                }
            } else {
                let ta = core::slice::from_raw_parts_mut(ta, 0x1000);
                let fs = core::slice::from_raw_parts_mut(fs, 0x3000);
                if is_v26b123 {
                    let ta_mode_1 = self.num_clusters >= 4 && self.num_cores > 32;
                    cmd::encode_sksm_render_v25g83_with(ta, fs, &rargs, ta_mode_1)
                } else { cmd::encode_sksm_render_g17p(ta, fs, &rargs) }
            }
        };
        let init_bm_va = sr.records.gpu_va + (rec_off + 0x400) as u64;
        let emit_init_bm = is_v26b123 && !sr.pb_initialized;
        let prev_seed = prev_ts | (u64::from(pass_seq.wrapping_sub(1)) << 40);
        // SAFETY: `rec_off + SKSM_REC_TS_OFF + 0x20 <= records.size`.
        unsafe {
            let rbase = sr.records.cpu.add(rec_off);
            core::ptr::write_bytes(rbase.add(SKSM_REC_TS_OFF), 0, 0x20);
            if emit_init_bm {
                let init_bm = core::slice::from_raw_parts_mut(rbase.add(0x400), 0x18);
                cmd::encode_sksm_init_buffer_manager(
                    init_bm, self.vm.asid(), sr.pb_slot, pb_va, target_stamp,
                );
            }
            if emit_cfg {
                let cfg = core::slice::from_raw_parts_mut(rbase, 0x1c0);
                self.encode_render_configs(
                    sr, cfg, is_first, cfg_update, cfg_update.then_some([prev_seed; 2]),
                );
            }
            let ta = core::slice::from_raw_parts_mut(rbase.add(0x200), 0x40);
            let fs = core::slice::from_raw_parts_mut(rbase.add(0x300), 0x40);
            if m5_host {
                cmd::encode_sksm_kick_predecessor(ta, sr.ta_qid, kick_ts);
                cmd::encode_sksm_kick_predecessor(fs, sr.fs_qid, kick_ts);
            } else {
                cmd::encode_sksm_kick_announce(ta, sr.ta_qid, prio, 0, kick_ts);
                cmd::encode_sksm_kick_announce(fs, sr.fs_qid, prio, 1, kick_ts);
            }
        }
        let ke_off = kick_entry_off(kick_ts);
        let mut ta_deps = [(0u32, 0u64, 0u64);
            1 + RENDER_PAIRS_MAX + COMPUTE_CHANNELS_MAX + FW_WAITS];
        let mut ta_deps_len = 0usize;
        let prior_render = if is_m5 { render_covered(cmd) } else {
            cmd.render.ta_prior_render != 0
        };
        if let Some(wait_ts) = m5_order.ta_wait_ts {
            ta_deps[ta_deps_len] = (sr.fs_qid, wait_ts, 2u64);
            ta_deps_len += 1;
        }
        if let (true, Some((oqid, ots))) = (prior_render, other_fs_kick) {
            ta_deps[ta_deps_len] = (oqid, ots, 2u64);
            ta_deps_len += 1;
        }
        for (pair_i, hazard) in hazards.into_iter().enumerate() {
            if let Some((hqid, hts)) = hazard {
                if !(m5_order.skip_same_pair_hazard_ta && pair_i == rend_pair) {
                    ta_deps[ta_deps_len] = (hqid, hts, 2u64);
                    ta_deps_len += 1;
                }
            }
        }
        for dep in ta_comp_deps.iter().take(ta_comp_n) {
            ta_deps[ta_deps_len] = *dep;
            ta_deps_len += 1;
        }
        let mut fs_deps = [(0u32, 0u64, 0u64); 1 + COMPUTE_CHANNELS_MAX];
        fs_deps[0] = (sr.ta_qid, kick_ts, 1u64);
        for (i, dep) in fs_comp_deps.iter().take(fs_comp_n).enumerate() { fs_deps[1 + i] = *dep; }
        let fs_deps_len = 1 + fs_comp_n;
        let fw_taken = fw_waits.take(false, rend_pair, &mut ta_deps[ta_deps_len..]);
        ta_deps_len += fw_taken;
        let mut fs_parent_class = m5_order.fs_parent_class;
        if j813 {
            /* J813 common26: every TA/3D wait takes class 1, except cross-pair TA wait (class 2). */
            for dep in &mut ta_deps[..ta_deps_len] {
                dep.2 = 1;
            }
            for dep in &mut fs_deps[..fs_deps_len] {
                dep.2 = 1;
            }
            fs_parent_class = 1;
            let last = LAST_J813_FRAGMENT.load(Ordering::Acquire);
            if last != 0 {
                let lqid = (last >> 40) as u32;
                let lts = last & ((1u64 << 40) - 1);
                if lqid != sr.fs_qid && lqid != sr.ta_qid {
                    if let Some(slot) = (0..ta_deps_len).find(|&i| ta_deps[i].0 == lqid) {
                        if lts.wrapping_sub(ta_deps[slot].1) < (1u64 << 39) {
                            ta_deps[slot].1 = lts;
                        }
                        ta_deps[slot].2 = 2;
                    } else if ta_deps_len < ta_deps.len() {
                        ta_deps[ta_deps_len] = (lqid, lts, 2);
                        ta_deps_len += 1;
                    }
                }
            }
        }
        let encode_ta = |sr: &SksmRenderGraph| {
            // SAFETY: each kick ring has 256 slots of 0x200 bytes.
            let ta = unsafe {
                core::slice::from_raw_parts_mut(sr.ta_kick_ring.cpu.add(ke_off), 0x200)
            };
            cmd::encode_sksm_render_kick_entry(
                ta, is_m5, false, sr.ta_qid, prio, kick_ts, prev_ts, &ta_deps[..ta_deps_len],
                ta_desc_fw_va, ta_desc_low_va, sr.ta_qva, qos_slot, ta_rce, g17d, None,
                !is_m5 && cmd.render_ray[0].scratch.enabled(),
            );
        };
        let encode_fs = |sr: &SksmRenderGraph| {
            // SAFETY: each kick ring has 256 slots of 0x200 bytes.
            let fs = unsafe {
                core::slice::from_raw_parts_mut(sr.fs_kick_ring.cpu.add(ke_off), 0x200)
            };
            cmd::encode_sksm_render_kick_entry_with_parent_class(
                fs, is_m5, true, sr.fs_qid, prio, kick_ts, prev_ts, fs_parent_class,
                &fs_deps[..fs_deps_len], fs_desc_fw_va, fs_desc_low_va, sr.fs_qva, qos_slot, fs_rce,
                g17d, if is_m5 { ancestor } else { None },
                !is_m5 && cmd.render_ray[1].scratch.enabled(),
            );
        };
        let publish_qos = |sr: &SksmRenderGraph| {
            self.fw.sksm_qos_publish(
                rend_slot,
                stamp_val,
                &[
                    QosOwner { qid: sr.fs_qid as u8, qos: qos_slot as u8, dm: 1 },
                    QosOwner { qid: sr.ta_qid as u8, qos: qos_slot as u8, dm: 0 },
                ],
                scheduler_va,
                row_qos_class,
                qos_share,
            );
        };
        if is_m5 {
            encode_ta(sr);
            encode_fs(sr);
        } else {
            sr.append_fs_item(fs_desc_fw_va);
            if emit_cfg { sr.append_fs_item(fs_cfg_va); }
            sr.publish_item_prods(RenderProducers::Fragment);
            encode_fs(sr);
            shim::dsb_sy();
            sr.append_fs_item(fs_ann_va);
            sr.publish_item_prods(RenderProducers::Fragment);
            encode_ta(sr);
            shim::dsb_sy();
            publish_qos(sr);
            if sr.registered != Some(prio) {
                if is_v26b123 {
                    self.register_mailbox(
                        sr.fs_qid, sr.fs_kick_gva, 1, prio, "FS KSM mailbox register refused",
                    );
                    self.register_mailbox(
                        sr.ta_qid, sr.ta_kick_gva, 0, prio, "TA KSM mailbox register refused",
                    );
                } else {
                    self.fw.sksm_register_render_pair_g17p(
                        sr.fs_qid, sr.fs_kick_gva, sr.ta_qid, sr.ta_kick_gva, prio,
                    );
                }
                sr.registered = Some(prio);
            }
        }
        // SAFETY: the context covers 48 KiB, wn_idx < 63, and the free-list
        // and PB counter offsets lie inside the graph's live DMA allocations.
        unsafe {
            publish_sksm_work_node_wc(
                sr.ctx.cpu(), sr.ctx.va(), wn_idx, wn_word, RENDER_WN_KICKS, wn_kicks,
            );
            let fp = sr.fl_state.cpu.cast::<u64>();
            let fv = u64::from_le(core::ptr::read_volatile(fp)).wrapping_add(2);
            core::ptr::write_volatile(fp, fv.to_le());
            let pb_cnt = sr.pb_graph.cpu.add(pb_counter_off).cast::<u32>();
            let pnv = u32::from_le(core::ptr::read_volatile(pb_cnt)).wrapping_add(1);
            core::ptr::write_volatile(pb_cnt, pnv.to_le());
        }
        if !is_m5 {
            if emit_init_bm { sr.append_ta_item(init_bm_va); sr.pb_initialized = true; }
            sr.append_ta_item(ta_desc_fw_va);
            if emit_cfg { sr.append_ta_item(ta_cfg_va); }
            sr.append_ta_item(ta_ann_va);
            sr.publish_item_prods(RenderProducers::Tiling);
            sr.ta_rec_item_end[rec_slot] = Some(sr.ta_item_prod);
            sr.fs_rec_item_end[rec_slot] = Some(sr.fs_item_prod);
            drop(render_power.take());
            if let Some(ta_room) = ta_room {
                let ring = 1u8 << prio;
                self.fw.submit_sksm_work_pair_g17p(
                    sk_room, ta_room, sr.fs_qva, sr.fs_qid, sr.fs_item_prod as u16, sr.ta_qva,
                    sr.ta_qid, sr.ta_item_prod as u16, sr.started & ring == 0,
                );
                sr.started |= ring;
            }
            self.fw.published_or_lost(
                self.fw.ring_sksm_mailbox_doorbell(sksm_render_doorbell_dm(false, false), prio),
                "render doorbell refused",
            );
        } else if j813 {
            shim::dsb_sy();
            publish_qos(sr);
            if emit_cfg {
                sr.append_fs_item(fs_cfg_va);
                sr.append_ta_item(ta_cfg_va);
            }
            sr.append_fs_item(fs_desc_fw_va);
            sr.append_fs_item(fs_ann_va);
            sr.append_ta_item(ta_desc_fw_va);
            sr.append_ta_item(ta_ann_va);
            sr.publish_item_prods(RenderProducers::Both);
            sr.ta_rec_item_end[rec_slot] = Some(sr.ta_item_prod);
            sr.fs_rec_item_end[rec_slot] = Some(sr.fs_item_prod);
            let ring = 1u8 << prio;
            self.fw.submit_sksm_work_pair_m5(
                sk_room, sr.fs_qva, sr.fs_qid, sr.fs_item_prod as u16, sr.ta_qva, sr.ta_qid,
                sr.ta_item_prod as u16, sr.started & ring == 0,
            );
            sr.started |= ring;
            db.publish(
                DoorbellKey { compute: false, dm: sksm_render_doorbell_dm(true, true), prio },
                may_defer_doorbell(true, rend_busy, cmds.get(ci + 1), false),
            );
            LAST_J813_FRAGMENT.store(
                (u64::from(sr.fs_qid) << 40) | (kick_ts & ((1u64 << 40) - 1)),
                Ordering::Release,
            );
        } else {
            shim::dsb_sy();
            publish_qos(sr);
            let configure = sr.registered != Some(prio);
            let host_only_done = if m5_pair_busy && !configure && !g17d {
                db.flush();
                // SAFETY: `fs_support` & `ta_support` cover `SKSM_SUPPORT_STAMP_OFF`.
                let (fs_sp, ta_sp) = unsafe {
                    (
                        sr.fs_support.cpu.add(SKSM_SUPPORT_STAMP_OFF),
                        sr.ta_support.cpu.add(SKSM_SUPPORT_STAMP_OFF),
                    )
                };
                self.fw.sksm_try_advance_m5_render_pair(
                    sr.fs_qid, sr.ta_qid, fs_sp, ta_sp, prev_target,
                )
            } else {
                self.fw.sksm_submit_m5_render_pair(
                    sr.fs_qid, sr.fs_kick_gva, sr.ta_qid, sr.ta_kick_gva, prio, configure, false,
                );
                sr.registered = Some(prio);
                false
            };
            if host_only_done {
                self.fw.note_m5_submission_history(2);
            } else {
                sr.append_ta_item(ta_ann_va);
                sr.append_fs_item(fs_ann_va);
                sr.publish_item_prods(RenderProducers::Both);
                sr.ta_rec_item_end[rec_slot] = Some(sr.ta_item_prod);
                sr.fs_rec_item_end[rec_slot] = Some(sr.fs_item_prod);
                self.fw.submit_sksm_work_pair_m5(
                    sk_room, sr.fs_qva, sr.fs_qid, sr.fs_item_prod as u16, sr.ta_qva, sr.ta_qid,
                    sr.ta_item_prod as u16, false,
                );
                self.fw.note_m5_submission_history(2);
                db.publish(
                    DoorbellKey { compute: false, dm: sksm_render_doorbell_dm(true, false), prio },
                    may_defer_doorbell(is_m5, rend_busy && m5_pair_busy, cmds.get(ci + 1), drained),
                );
            }
        }
        let fs_qid_rec = sr.fs_qid;
        g.last_fs_kick[rend_pair] = Some((fs_qid_rec, kick_ts));
        g.published_render(
            cmd,
            RenderMark {
                seq: cmd.rseq, pair: rend_pair as u8, kick: kick_ts, stamp: stamp_val,
                initbm: false,
            },
        );
        if !is_m5 {
            if let Some(p) = producer.as_ref() {
                self.stamp_slot.note_firmware_consumer(p);
                rend_slot.set_producer(stamp_val, p);
            }
            g.retain(RETAINED_RENDER, stamp_val, cmd, [producer, None]);
        }
        g.render_live_seq = g.render_live_seq.wrapping_add(1);
        let seq = g.render_live_seq;
        if let Some(live) = g.render_live.as_mut() {
            let per_pair = render_depth(true, self.spec.render_pairs());
            live[rend_pair * per_pair + (stamp_val as usize) % per_pair] =
                footprint.map(|footprint| LiveRender {
                    stamp: stamp_val, seq, ord: cmd.rseq, fs_kick: (fs_qid_rec, kick_ts), footprint,
                });
        }
        if self.spec.firmware_render_cross_waits() && fw_waits.has_host_ts() {
            g.foreign_ts_writers.record(fw_waits);
        }
        if self.spec.firmware_render_cross_waits() {
            fence::export_source(
                &fence,
                FwSource {
                    qid: fs_qid_rec, ts: kick_ts, render: true, vm: self.vm.id, gen: prep_rgen,
                    has_host_ts: rend_slot.host_timestamps_pending(),
                },
            );
        }
        if cmd.has_timestamps { g.pending_render_ts = true; }
        g.last_was_compute = false;
        Ok(fence)
    }
    #[allow(clippy::too_many_arguments)]
    fn kick_core(
        &self, _ddev: &AuroraDrmDevice<kernel::drm::Registered>, ring_prod: Option<u32>,
        kick_no_query_access: bool, fw_waits: &mut FwWaits, waits: KVec<Fence>, inputs: KVec<Fence>,
        prepared_ts: &mut KVec<(u32, KBox<TsDropNode>)>, outputs: &mut KickOutputs,
        out: &mut OutFenceLease<'_>, resumed: bool,
    ) -> Result<Next> {
        let wait_ms = self.wait_timeout_ms();
        let mut db = KickDoorbells::new(&*self.fw);
        let mut g = self.inner.lock();
        let replay_from = if self.spec.is_m5_family() || self.spec.is_classic() {
            None
        } else {
            g.backlog[LANE_COMPUTE].first()
                .filter(|d| !d.replay.is_empty()).and_then(|d| d.cmds.get(d.next))
                .map(|cmd| cmd.cseq)
        };
        let published = g.computes_published;
        let waits_for_replay = |cmd: &DecodedCmd| {
            replay_from.is_some() && render_compute_hold(cmd, published, replay_from)
                    == Some(KeepReason::Replay)
        };
        let mut head: Option<Deferred> = None;
        let prod_bytes = match ring_prod {
            Some(prod) => prod,
            None => {
                let done = g.lane_done;
                let empty: [bool; LANES] =
                    core::array::from_fn(|l| g.backlog.get(l).is_none_or(Fifo::is_empty));
                let mut waiting: [Option<Fence>; LANES] = [const { None }; LANES];
                let mut chosen = None;
                let rend0_busy = self.render_stamp_slot.in_flight() > 0;
                let g17p_own_qid = (!self.spec.is_m5_family() && !self.spec.is_classic())
                    .then(|| g.sksm_compute.as_ref().map(|sc| sc.qid)).flatten();
                for (lane, (backlog, wait)) in
                    g.backlog.iter_mut().zip(waiting.iter_mut()).enumerate() {
                    let Some(first) = backlog.first_mut() else { continue; };
                    if replay_from.is_some() && lane == LANE_RENDER
                        && first.cmds.get(first.next).is_some_and(waits_for_replay) {
                        continue;
                    }
                    if let Some((o, seq)) = first.after {
                        let ended = done.get(o).is_some_and(|d| *d >= seq);
                        if !ended && !empty.get(o).copied().unwrap_or(true) { continue; }
                    }
                    if let Some(f) = first.pending_wait() {
                        *wait = Some(f);
                        continue;
                    }
                    let is_first_compute = first.next < first.cmds.len()
                        && first.cmds[first.next].pkt_type
                            == uapi::drm_aurora_pkt_type_DRM_AURORA_PKT_COMPUTE as u16;
                    let max_waits = if first.next >= first.cmds.len() {
                        0
                    } else if self.spec.firmware_render_cross_waits() {
                        FW_WAITS
                    } else if is_first_compute
                        && !(ring::render_target(&first.cmds[first.next]).is_some() && rend0_busy) {
                        1
                    } else { 0 };
                    let own_qid = if is_first_compute { g17p_own_qid } else { None };
                    let no_query_access =
                        deferred_no_query_access(first.no_query_access, &first.cmds[first.next..]);
                    if settle_inputs_max(
                        &mut first.inputs, &mut first.waits, &mut first.failed, max_waits, own_qid,
                        no_query_access, fw_waits, self.vm.id, self.fw.reset_generation(),
                    ).is_err() {
                        first.nowait_retries = first.nowait_retries.saturating_add(1);
                        if first.nowait_retries < 4 { return Ok(Next::Later); }
                        let failed_part = backlog.pop_front().ok_or(EINVAL)?;
                        g.part_ended(&failed_part);
                        let comp = self.compute_pending_of(&g);
                        let rend = self.render_pending_of(&g);
                        let foreign = g.foreign_ts_writers.snapshot_pending();
                        drop(g);
                        self.resolve_deferred(failed_part, comp, rend, foreign, Some(ENOMEM));
                        return Ok(Next::Done);
                    }
                    if let Some(f) = first.pending_wait() {
                        *wait = Some(f);
                        continue;
                    }
                    chosen = Some(lane);
                    break;
                }
                let Some(lane) = chosen else {
                    if empty.iter().all(|e| *e) {
                        for b in g.backlog.iter_mut() { b.trim(); }
                        if self.spec.is_classic() { self.fw.classic_forget_waiter(self.id); }
                        return Ok(Next::Idle);
                    }
                    let [a, b] = waiting;
                    return Ok(match (a, b) {
                        (Some(a), Some(b)) => Next::Wait2(a, b),
                        (Some(f), None) | (None, Some(f)) => Next::Wait(f),
                        (None, None) => Next::Retry,
                    });
                };
                let backlog = g.backlog.get_mut(lane).ok_or(EINVAL)?;
                let first = backlog.pop_front().ok_or(EINVAL)?;
                if first.failed {
                    g.part_ended(&first);
                    let comp = self.compute_pending_of(&g);
                    let rend = self.render_pending_of(&g);
                    let foreign = g.foreign_ts_writers.snapshot_pending();
                    drop(g);
                    self.resolve_deferred(first, comp, rend, foreign, Some(ECANCELED));
                    return Ok(Next::Done);
                }
                if !first.replay.is_empty() {
                    let stalled =
                        fence::now_ns().saturating_sub(first.parked_at) >= REPLAY_STALL_NS;
                    let error = if g.destroyed || g.worker.is_none() {
                        Some(ECANCELED)
                    } else if stalled { Some(ENODATA) } else { None };
                    if let Some(e) = error {
                        g.part_ended(&first);
                        let comp = self.compute_pending_of(&g);
                        let rend = self.render_pending_of(&g);
                        let foreign = g.foreign_ts_writers.snapshot_pending();
                        drop(g);
                        self.resolve_deferred(first, comp, rend, foreign, Some(e));
                        return Ok(Next::Done);
                    }
                }
                head = Some(first);
                g.cons_bytes
            }
        };
        let pending = prod_bytes.wrapping_sub(g.cons_bytes);
        let closed = g.closed != Closed::Open;
        if ring_prod.is_some() && (g.destroyed || closed || pending > self.ring_bytes) {
            let e = if g.destroyed { ENODEV } else if closed { EIO } else { EINVAL };
            drop(g);
            return self.kick_failed(e, resumed, outputs, out).map(|()| Next::Done);
        }
        // SAFETY: the ring BO's vmap covers `self.ring_bytes` bytes of the pinned shmem BO.
        let ring_view =
            unsafe { ring::RingView::from_raw(g.ring_vmap_ptr, self.ring_bytes as usize) };
        let ring_mask = self.ring_bytes - 1;
        let render_limits = ring::RenderLimits::of(self.spec);
        let compute_resources = self.compute_policy.as_ref().map(|policy| ring::PlanResources {
                policy,
                priority: self.policy.prio,
                render: true,
                render_v2: true,
            });
        let is_g15_abi = self.spec.is_classic_g15();
        let mut last_fence: Option<Fence> = None;
        let classic = self.spec.is_classic();
        if ring_prod.is_some()
            && (!waits.is_empty() || !inputs.is_empty() || (classic && g.kept_any())) {
            let cons = g.cons_bytes;
            let saved_renders = g.ring_renders;
            let saved_computes = g.ring_computes;
            let mut pkt_buf = core::mem::take(&mut g.pkt_buf);
            let why = if !waits.is_empty() {
                KeepReason::Waits
            } else if !inputs.is_empty() { KeepReason::Inputs } else { KeepReason::BehindEngine };
            let mut plan = KeepPlan::new([true; LANES]);
            let mut index = 0;
            let kept = self.plan_ring(
                    &mut plan, &mut g, (cons, prod_bytes), (why, &mut index), ring_view, ring_mask,
                    &render_limits, compute_resources.as_ref(), &mut pkt_buf,
                ).and_then(|()| {
                    self.keep_parts(
                        &mut g, plan, waits, inputs, prepared_ts, fw_waits, kick_no_query_access,
                        out,
                    )
                });
            if kept.is_err() {
                g.ring_renders = saved_renders;
                g.ring_computes = saved_computes;
                g.advance_cons(cons);
            }
            g.pkt_buf = pkt_buf;
            drop(g);
            return self.kept_outputs(kept, resumed, outputs, out);
        }
        let mut cmds = core::mem::take(&mut g.cmds_scratch);
        let mut pkt_buf = core::mem::take(&mut g.pkt_buf);
        let mut unclaim_sibling = false;
        let mut stamp_nowait_oom = false;
        let mut render_wn: [SharedWn<'_>; RENDER_PAIRS_MAX] =
            core::array::from_fn(|_| SharedWn::new(self.spec.is_m5_family()));
        let mut compute_wn: [SharedWn<'_>; COMPUTE_CHANNELS_MAX] =
            core::array::from_fn(|_| SharedWn::new(self.spec.is_m5_family()));
        let mut blocked: Option<(usize, u32, Option<Fence>, KeepReason)> = None;
        let mut classic_engine_parked = false;
        let mut kick_index = 0usize;
        let mut plan = KeepPlan::new(core::array::from_fn(|l| {
            !classic && g.backlog.get(l).is_some_and(|b| !b.is_empty())
        }));
        let mut kick_long = false;
        let mut kick_scs = crate::rt::classic::Seeds::default();
        let mut kick_render_scs = crate::rt::classic::Seeds::default();
        let kick_start_cons = g.cons_bytes;
        let kick_start_renders = g.ring_renders;
        let kick_start_computes = g.ring_computes;
        let res: Result = (|| loop {
            cmds.clear();
            let mut tmp_cons = g.cons_bytes;
            let mut drained = true;
            if let Some(h) = head.as_ref() {
                for cmd in h.cmds.iter().skip(h.next).take(KICK_BATCH) {
                    cmds.push_within_capacity(cmd.clone()).map_err(|_| ENOMEM)?;
                }
                drained = h.next + cmds.len() == h.cmds.len();
            }
            let mut renders = g.ring_renders;
            let mut computes = g.ring_computes;
            while let Some((mut cmd, is_nop)) = ring::read_next(
                ring_view, ring_mask, &mut tmp_cons, prod_bytes, &mut pkt_buf, &render_limits,
                compute_resources.as_ref(),
            )? {
                self.plan_fits(&cmd)?;
                if !is_nop {
                    ring::number(&mut cmd, &mut renders, &mut computes);
                    cmds.push_within_capacity(cmd).map_err(|_| ENOMEM)?;
                    if cmds.len() == KICK_BATCH { drained = false; break; }
                }
            }
            if !cmds.is_empty() { self.fw.poke_clpc(); }
            kick_long |= cmds.iter().any(|c| {
                let traces = c.compute_ray.tables.enabled()
                    || c.render_ray.iter().any(|s| s.tables.enabled());
                traces || (u32::from(c.pkt_type) == uapi::drm_aurora_pkt_type_DRM_AURORA_PKT_COMPUTE
                        && c.compute.compute_flags
                            & uapi::drm_aurora_compute_flags_DRM_AURORA_COMPUTE_AS_BUILD != 0)
            });
            let long = kick_long;
            if self.spec.is_classic() {
                for c in cmds.iter() {
                    if u32::from(c.pkt_type) == uapi::drm_aurora_pkt_type_DRM_AURORA_PKT_COMPUTE {
                        kick_scs = kick_scs.fold(crate::rt::classic::Seeds::compute(
                            self.num_cores, c.compute_ray.gen1.pages(),
                        )?);
                    } else {
                        kick_render_scs = kick_render_scs.fold(crate::rt::classic::Seeds::render(
                            self.num_cores, self.num_clusters,
                            c.render_ray.map(|s| s.scratch.pages()),
                            self.render_scs,
                        )?);
                    }
                }
            }
            let scs = kick_scs;
            let render_scs = kick_render_scs;
            'cmds: for (ci, cmd) in cmds.iter().enumerate() {
                if let Some(b) = blocked.take() {
                    if head.is_some() { blocked = Some(b); return Err(EAGAIN); }
                    db.flush();
                    self.plan_blocked(&mut plan, &mut g, &cmds, b, &mut kick_index)?;
                }
                classic_engine_parked = false;
                if head.is_none() {
                    let lane = self.lane(cmd);
                    let o = LANES - 1 - lane;
                    let hold = if plan.held.get(o).copied().unwrap_or(false) {
                        self.cross_hold(&g, cmd, lane, replay_from)
                    } else { None };
                    if plan.held.get(lane).copied().unwrap_or(false) || hold.is_some() {
                        let after = if hold == Some(KeepReason::Barrier) {
                            plan.after_other(lane, g.newest_seq(o))
                        } else { None };
                        let why = hold.unwrap_or(KeepReason::BehindEngine);
                        db.flush();
                        plan.keep(lane, cmd, None, (why, kick_index), after)?;
                        g.took(cmd);
                        g.advance_cons(cmd.end_cons);
                        kick_index += 1;
                        continue 'cmds;
                    }
                } else if waits_for_replay(cmd) {
                    blocked = Some((ci, tmp_cons, None, KeepReason::Replay));
                    continue 'cmds;
                }
                let replay = head.as_ref().and_then(|h| h.replay.get(h.next))
                    .map(|r| (r.parked.fence.clone(), r.parked.replays, r.parked.watch));
                if let Some(r) = head.as_ref().and_then(|h| h.replay.get(h.next)) {
                    for p in r.producers.iter().flatten() {
                        if !shim::fence_is_signaled(p.raw()) {
                            blocked = Some((ci, tmp_cons, Some(p.clone()), KeepReason::Replay));
                            continue 'cmds;
                        }
                        if shim::fence_error(p.raw()) < 0 { return Err(ECANCELED); }
                    }
                }
                let fence = 'retry: loop {
                    let prep_rgen = self.fw.reset_generation();
                    if !self.fw.is_healthy() { return Err(EIO); }
                    if self.vm.is_faulted() { return Err(EIO); }
                    let is_compute =
                        cmd.pkt_type == uapi::drm_aurora_pkt_type_DRM_AURORA_PKT_COMPUTE as u16;
                    let mut render_layout: Option<SksmTargetLayout> = None;
                    let mut mesh_storage = 0u64;
                    let mut rend_pair = 0usize;
                    let mut classic_render = None;
                    if self.spec.is_classic() {
                        if is_compute {
                            if g.classic_comp.is_none() { return Err(ENODEV); }
                            if scs.needed != 0 {
                                let have = self.vm.classic_scs_seeds();
                                if have == 0 { return Err(ENOMEM); }
                                if have < scs.needed { return Err(E2BIG); }
                            } else if !self.vm.classic_compute_ready() { return Err(ENOMEM); }
                        } else {
                            let probe_geo = ClassicGeometry::new(
                                &cmd.render, 0, self.num_clusters, self.spec.gpu_gen,
                            );
                            if probe_geo.tpc_bytes > CLASSIC_TPC_BYTES as u64
                                || probe_geo.tilemap_bytes > CLASSIC_TILEMAP_BYTES as u64 {
                                let (need, avail) =
                                    if probe_geo.tilemap_bytes > CLASSIC_TILEMAP_BYTES as u64 {
                                        (probe_geo.tilemap_bytes, CLASSIC_TILEMAP_BYTES as u64)
                                    } else { (probe_geo.tpc_bytes, CLASSIC_TPC_BYTES as u64) };
                                self.fw.warn_render_target(
                                    E2BIG,
                                    &cmd.render,
                                    &shim::RenderTargetBytes {
                                        tilemap: probe_geo.tilemap_bytes,
                                        record: probe_geo.tilemap_bytes, tpc: probe_geo.tpc_bytes,
                                        need, avail,
                                    },
                                );
                                return Err(E2BIG);
                            }
                            if render_scs.needed != 0 {
                                let have = self.vm.classic_scs_render_seeds();
                                if have == 0 { return Err(ENOMEM); }
                                if have < render_scs.needed { return Err(E2BIG); }
                            }
                            match self.vm.lock_classic_render_noalloc(
                                &self.fw,
                                ring_prod.is_some(),
                                &mut g.classic_slot_since,
                                || db.flush(),
                            )? {
                                ClassicRenderLock::Locked(st, rgen) => {
                                    let state = (*st).as_ref().ok_or(ENODEV)?;
                                    let want = render_scs.needed != 0;
                                    if want && !self.vm.classic_scs_render_ready(
                                            render_scs.needed, state.pipe.pair_id,
                                        )? {
                                        self.vm.prepare_classic_scs_render(state.pipe.pair_id)?;
                                    }
                                    if state.pipe.scs_mode != want
                                        && state.stamp_slot.in_flight() > 0 {
                                        db.flush();
                                        blocked = Some((
                                            ci, tmp_cons, state.stamp_slot.latest_pending(),
                                            KeepReason::ClassicSlot,
                                        ));
                                        continue 'cmds;
                                    }
                                    classic_render = Some((st, rgen))
                                }
                                ClassicRenderLock::Kept(gate) => {
                                    db.flush();
                                    blocked = Some((ci, tmp_cons, gate, KeepReason::ClassicSlot));
                                    continue 'cmds;
                                }
                            }
                        }
                    } else if !is_compute {
                        let layout = self.sksm_target_layout(cmd);
                        if g.sksm_render.is_none() { return Err(ENOMEM); }
                        if self.spec.render_pairs() > 1 {
                            let footprint = Footprint::of(cmd).filter(|_| g.render_live.is_some());
                            let prior = cross_pair_prior(cmd, footprint.is_some());
                            let join = prior.zip(footprint.as_ref())
                                .and_then(|(after, f)| self.render_overlap(&g, f, None, after))
                                .map(|(pair, _, _)| pair);
                            let spread =
                                g.render_sibling.is_some() && independent_render_burst(&cmds, ci);
                            if let Some(pair) = self.pick_render_pair(
                                &mut g, join, spread, ring_prod.is_some(), &mut unclaim_sibling,
                            ) {
                                rend_pair = pair;
                            } else { rend_pair = 0; }
                        }
                        let sr: &mut SksmRenderGraph = g.render_graph(rend_pair)?;
                        if !sr.targets.holds(&layout) { return Err(ENOMEM); }
                        if cmd.has_resources
                            && cmd.render_plan.mesh_class == resources::MESH_CLASS_TASK {
                            mesh_storage = sr.mesh_storage_register_noalloc()?;
                        }
                        render_layout = Some(layout);
                    }
                    if is_compute && !self.spec.is_classic() && g.sksm_compute.is_none() {
                        return Err(ENOMEM);
                    }
                    let mut comp_ch = 0usize;
                    let cost = cmd.compute.compute_flags & ring::COST_MASK;
                    if is_compute && !self.spec.is_classic()
                        && (cost != 0 || self.spec.compute_channels() > 1)
                        && !g.sksm_siblings.is_empty() {
                        if cmd.compute.prior_compute != 0 && self.spec.compute_visible_completion()
                        {
                            let wait = g.sksm_siblings.iter().enumerate().find_map(|(i, sib)| {
                                g.comp_visibility[i + 1].pending(&sib.slot)
                            });
                            if let Some(f) = wait {
                                blocked = Some((ci, tmp_cons, Some(f), KeepReason::Barrier));
                                continue 'cmds;
                            }
                        }
                        let bound = 1 + g.sksm_siblings.len();
                        let mut chans = [(0usize, 0u64); COMPUTE_CHANNELS_MAX];
                        chans[0] = (self.stamp_slot.in_flight(), g.comp_order[0]);
                        for (i, sib) in g.sksm_siblings.iter().enumerate() {
                            chans[i + 1] = (sib.slot.in_flight(), g.comp_order[i + 1]);
                        }
                        comp_ch = pick_compute_channel(
                            cmd, fw_waits.primary_pending(prep_rgen), self.stamp_slot.sustained(),
                            &chans[..bound], ring_prod.is_some(), false,
                        ).unwrap_or(0);
                    }
                    let (comp_slot, comp_qid) = match comp_ch {
                        0 => (self.stamp_slot.clone(), self.qid),
                        ch => {
                            let sib = g.sksm_siblings.get(ch - 1).ok_or(ENODEV)?;
                            (sib.slot.clone(), sib.graph.qid)
                        }
                    };
                    let rend_slot = match rend_pair {
                        0 => self.render_stamp_slot.clone(),
                        _ => g.render_sibling.as_ref().ok_or(ENODEV)?.slot.clone(),
                    };
                    if !self.spec.is_classic() || is_compute {
                        let (slot_ref, cap): (&StampSlot, usize) = if self.spec.is_classic() {
                            (&self.stamp_slot, CL_WORK_SLOTS.saturating_sub(1).max(1))
                        } else if is_compute { (&*comp_slot, SKSM_COMP_WINDOW) } else {
                            (
                                &*rend_slot,
                                render_depth(self.spec.is_m5_family(), self.spec.render_pairs()),
                            )
                        };
                        if slot_ref.in_flight() >= cap {
                            if !self.fw.is_healthy() { return Err(EIO); }
                            if let Some(old_f) = slot_ref.oldest_pending() {
                                blocked = Some((ci, tmp_cons, Some(old_f), KeepReason::Window));
                                continue 'cmds;
                            }
                        }
                    }
                    let pool_retire = if is_compute {
                        let need = self.compute_pool_need(cmd)?;
                        let held = g.comp_graph(comp_ch).map_or(0, |sc| sc.pool_blocks());
                        (held < need).then(|| comp_slot.latest_pending())
                    } else if !is_compute && self.spec.is_m5_family() {
                        let need = self.m5_render_need(cmd)?;
                        let sr = g.render_graph(rend_pair)?;
                        (!sr.plan_pool_holds(&need)).then(|| {
                            sr.plan_pool_used.then(|| rend_slot.latest_pending()).flatten()
                        })
                    } else if !is_compute && self.g17p_render_need()? != 0 {
                        let need = self.g17p_render_need()?;
                        let sr = g.render_graph(rend_pair)?;
                        (sr.g17p_pool_blocks() < need).then(|| {
                            sr.plan_pool_used.then(|| rend_slot.latest_pending()).flatten()
                        })
                    } else { None };
                    if let Some(retire) = pool_retire {
                        match pool_wait(ring_prod.is_some(), retire) {
                            PoolWait::Grow => {}
                            PoolWait::KeepForWorker => {
                                blocked = Some((ci, tmp_cons, None, KeepReason::Pool));
                                continue 'cmds;
                            }
                            PoolWait::Retire(f) => {
                                blocked = Some((ci, tmp_cons, Some(f), KeepReason::Pool));
                                continue 'cmds;
                            }
                        }
                    }
                    let query_access = compute_needs_ts_barrier(true, cmd.compute.compute_flags);
                    if compute_needs_ts_barrier(is_compute, cmd.compute.compute_flags) {
                        if g.pending_render_ts {
                            match ts_barrier(
                                cmd.compute.prior_render != 0, &self.render_ts_writers_of(&g),
                            ) {
                                TsBarrier::Clear => g.pending_render_ts = false,
                                TsBarrier::Pass => {}
                                TsBarrier::Wait(rf) => {
                                    blocked = Some((ci, tmp_cons, Some(rf), KeepReason::TsBarrier));
                                    continue 'cmds;
                                }
                            }
                        }
                        if g.pending_comp_ts {
                            match ts_barrier(
                                cmd.compute.prior_compute != 0, &self.compute_ts_writers_of(&g),
                            ) {
                                TsBarrier::Clear => g.pending_comp_ts = false,
                                TsBarrier::Pass => {}
                                TsBarrier::Wait(cf) => {
                                    blocked = Some((ci, tmp_cons, Some(cf), KeepReason::TsBarrier));
                                    continue 'cmds;
                                }
                            }
                        }
                        if let Some(ff) = g.foreign_ts_writers.first_pending() {
                            blocked = Some((ci, tmp_cons, Some(ff), KeepReason::TsBarrier));
                            continue 'cmds;
                        }
                    }
                    let channel = if is_compute { comp_ch } else { rend_pair };
                    let can_fw_wait = if is_compute { self.spec.firmware_cross_waits() } else {
                        self.spec.firmware_render_cross_waits()
                    };
                    if self.spec.firmware_cross_waits() {
                        let settled =
                            can_fw_wait && fw_waits.settled(is_compute, channel, prep_rgen);
                        let g17p_own_qid = (!self.spec.is_m5_family() && is_compute)
                            .then(|| g.sksm_compute.as_ref().map(|sc| sc.qid)).flatten();
                        let local_render_prod = !self.spec.is_m5_family() && is_compute
                            && ring::render_target(cmd).is_some() && self.render_busy(&g, 0);
                        let representable = self.spec.is_m5_family() || g17p_fw_wait_representable(
                                fw_waits.live_foreign_count(g17p_own_qid), local_render_prod,
                            );
                        let host_ts_blocked = is_compute && query_access && fw_waits.has_host_ts();
                        if (!can_fw_wait && fw_waits.has_pending())
                            || (can_fw_wait && (!settled || !representable || host_ts_blocked)) {
                            blocked = Some((ci, tmp_cons, None, KeepReason::FwSettle));
                            continue 'cmds;
                        }
                        if can_fw_wait && fw_waits.has_host_ts()
                            && !g.foreign_ts_writers.can_record(fw_waits) {
                            let gate = g.foreign_ts_writers
                                .first_pending().or_else(|| fw_waits.first_host_ts_fence());
                            blocked = Some((ci, tmp_cons, gate, KeepReason::TsBarrier));
                            continue 'cmds;
                        }
                    }
                    let mut room;
                    let mut room2 = None;
                    let mut wn = None;
                    let mut wn_share = None;
                    let mut render_power = None;
                    let mut prior_render_bar = None;
                    if self.spec.is_classic() {
                        if let Some(target) = ring::render_target(cmd) {
                            prior_render_bar = match g.render_log.through(target, 0) {
                                Through::Nothing => None,
                                Through::At(m) => self.vm.classic_render_barrier_through(
                                    m.stamp as u32, m.classic_target(), m.initbm,
                                ),
                                Through::Newest => self.vm.classic_render_barrier_info(),
                            };
                        }
                        let (first, second) = classic_room_rings(is_compute);
                        let (r, since) = self.await_fw(|| {
                                let Some(a) = self.fw.try_reserve_room(first, 1)? else {
                                    return Ok(None);
                                };
                                let Some(second) = second else { return Ok(Some((a, None))); };
                                Ok(self.fw.try_reserve_room(second, 1)?.map(|b| (a, Some(b))))
                            },
                            g.classic_room_since,
                            ring_prod.is_some(),
                            RING_ROOM_LIMIT_NS,
                            || EAGAIN,
                            &mut db,
                        );
                        g.classic_room_since = since;
                        match r? {
                            Awaited::Ready((r, r2)) => { room = Some(r); room2 = r2; }
                            Awaited::Pending(next_pass) => {
                                blocked = Some((ci, tmp_cons, next_pass, KeepReason::Room));
                                continue 'cmds;
                            }
                        }
                    } else {
                        if g.last_sksm_reset_gen != prep_rgen {
                            g.last_sksm_reset_gen = prep_rgen;
                            self.keep_surviving_kicks(&mut g);
                            let pairs = self.spec.render_pairs();
                            g.forget_live(0, pairs);
                            g.forget_live(1, pairs);
                        }
                        if is_compute {
                            let need = self.compute_pool_need(cmd)?;
                            let sc: &mut SksmComputeGraph = g.comp_graph(comp_ch)?;
                            if sc.pool_blocks() < need { return Err(ENOMEM); }
                            if sc.last_reset_gen != prep_rgen {
                                sc.last_reset_gen = prep_rgen;
                                sc.needs_reconfig = true;
                                sc.registered = None;
                                sc.kick_parent.clear();
                            }
                            match self.install_m5_compute(
                                sc, &comp_slot, prep_rgen, wait_ms, ring_prod.is_some(), &mut db,
                            )? {
                                Install::Ready => {}
                                Install::Recovered => continue 'retry,
                                Install::Pending(next_pass) => {
                                    blocked = Some((ci, tmp_cons, next_pass, KeepReason::Build));
                                    continue 'cmds;
                                }
                            }
                            let dslot = (sc.submitted as usize) % sc.desc_slots;
                            let rslot = (sc.submitted as usize) % SKSM_COMP_REC_SLOTS;
                            let (consumed, since) = self.await_consumed(
                                || sc.slot_consumed(dslot, rslot), sc.consume_since,
                                ring_prod.is_some(), "comp_slot_reuse", comp_qid,
                                comp_slot.in_flight() as u32, &mut db,
                            );
                            sc.consume_since = since;
                            if let Awaited::Pending(next_pass) = consumed? {
                                blocked = Some((ci, tmp_cons, next_pass, KeepReason::Room));
                                continue 'cmds;
                            }
                            let query_access = cmd.compute.compute_flags
                                & uapi::drm_aurora_compute_flags_DRM_AURORA_COMPUTE_NO_QUERY_ACCESS
                                == 0;
                            if let Some(next) = acquire_sksm_wn(
                                &mut compute_wn[comp_ch], &self.fw, &self.vm, sc.ctx.wn_words(),
                                &mut sc.wn_since, prep_rgen, query_access, ring_prod.is_some(),
                                wait_ms, &mut db, &mut wn, &mut wn_share,
                            )? {
                                blocked = Some((ci, tmp_cons, next, KeepReason::Room));
                                continue 'cmds;
                            }
                            let (r, since) = self.await_room(
                                SubmitRing::Sksm(usize::from(self.policy.prio) * 3 + 2), 1,
                                sc.room_since, ring_prod.is_some(), &mut db,
                            );
                            sc.room_since = since;
                            match r? {
                                Awaited::Ready(r) => room = Some(r),
                                Awaited::Pending(next_pass) => {
                                    blocked = Some((ci, tmp_cons, next_pass, KeepReason::Room));
                                    continue 'cmds;
                                }
                            }
                        } else {
                            let sr: &mut SksmRenderGraph = g.render_graph(rend_pair)?;
                            if sr.last_reset_gen != prep_rgen {
                                sr.last_reset_gen = prep_rgen;
                                sr.needs_reconfig = true;
                                sr.pb_initialized = false;
                                sr.registered = None;
                                sr.started = 0;
                                sr.aux_fb_dirty = [true; SKSM_RENDER_SLOTS_MAX];
                            }
                            if sr.is_m5 {
                                let need = self.m5_render_need(cmd)?;
                                if !sr.plan_pool_holds(&need) { return Err(ENOMEM); }
                            } else {
                                let need = self.g17p_render_need()?;
                                if need > sr.g17p_pool_blocks() { return Err(ENOMEM); }
                            }
                            match self.install_m5_render(
                                sr, &rend_slot, prep_rgen, wait_ms, ring_prod.is_some(), &mut db,
                            )? {
                                Install::Ready => {}
                                Install::Recovered => continue 'retry,
                                Install::Pending(next_pass) => {
                                    blocked = Some((ci, tmp_cons, next_pass, KeepReason::Build));
                                    continue 'cmds;
                                }
                            }
                            let rec_slot = (sr.submitted as usize) % SKSM_RENDER_REC_SLOTS;
                            let (consumed, since) = self.await_consumed(
                                || sr.rec_consumed(rec_slot), sr.consume_since, ring_prod.is_some(),
                                "rend_slot_reuse", sr.fs_qid, rend_slot.in_flight() as u32, &mut db,
                            );
                            sr.consume_since = since;
                            if let Awaited::Pending(next_pass) = consumed? {
                                blocked = Some((ci, tmp_cons, next_pass, KeepReason::Room));
                                continue 'cmds;
                            }
                            if let Some(next) = acquire_sksm_wn(
                                &mut render_wn[rend_pair], &self.fw, &self.vm, sr.ctx.wn_words(),
                                &mut sr.wn_since, prep_rgen, false, ring_prod.is_some(), wait_ms,
                                &mut db, &mut wn, &mut wn_share,
                            )? {
                                blocked = Some((ci, tmp_cons, next, KeepReason::Room));
                                continue 'cmds;
                            }
                            let ring = usize::from(self.policy.prio) * 3;
                            let shared_ring = sksm_render_uses_shared_work_ring(sr.is_m5);
                            let (r, since) = self.await_fw(|| {
                                    if shared_ring {
                                        return Ok(self.fw
                                            .try_reserve_room(SubmitRing::Sksm(ring + 2), 2)?
                                            .map(|r| (r, None)));
                                    }
                                    let Some(ta) =
                                        self.fw.try_reserve_room(SubmitRing::Sksm(ring + 1), 1)?
                                    else { return Ok(None); };
                                    Ok(self.fw.try_reserve_room(SubmitRing::Sksm(ring), 1)?
                                        .map(|fs| (ta, Some(fs))))
                                },
                                sr.room_since,
                                ring_prod.is_some(),
                                RING_ROOM_LIMIT_NS,
                                || EAGAIN,
                                &mut db,
                            );
                            sr.room_since = since;
                            match r? {
                                Awaited::Ready((r, r2)) => { room = Some(r); room2 = r2; }
                                Awaited::Pending(next_pass) => {
                                    blocked = Some((ci, tmp_cons, next_pass, KeepReason::Room));
                                    continue 'cmds;
                                }
                            }
                            let cur_sleep_epoch = self.fw.sleep_epoch();
                            if sr.registered_sleep_epoch != cur_sleep_epoch {
                                sr.registered = None;
                                sr.registered_sleep_epoch = cur_sleep_epoch;
                            }
                            if !sr.is_m5 && !sr.is_v26b123 {
                                let waits = g17p_render_power_waits(
                                    sr.registered, self.policy.prio,
                                    self.fw.render_power_release_pending(),
                                );
                                if prepare_on_worker(!waits, ring_prod.is_some()) {
                                    blocked = Some((ci, tmp_cons, None, KeepReason::Build));
                                    continue 'cmds;
                                }
                                if sr.registered != Some(self.policy.prio) {
                                    render_power = Some(self.fw.hold_render_power()?);
                                } else { self.fw.retry_render_power_release(); }
                            }
                        }
                    }
                    let mut stamp_prep: StampPrep = if let Some((f, n, w)) = replay.as_ref() {
                        let slot = if is_compute { &comp_slot } else { &rend_slot };
                        slot.prepare_replay(f, is_compute, n.saturating_add(1), *w)
                    } else {
                        let prep = if is_compute {
                            comp_slot.prepare_with_flags(true, GFP_NOWAIT)
                        } else if self.spec.is_classic() {
                            classic_render.as_ref().and_then(|(st, _)| st.as_ref()).ok_or(ENODEV)?
                                .stamp_slot.prepare_with_flags(false, GFP_NOWAIT)
                        } else { rend_slot.prepare_with_flags(false, GFP_NOWAIT) };
                        match prep {
                            Ok(p) => p,
                            Err(e) => {
                                if ring_prod.is_none() && e == ENOMEM { stamp_nowait_oom = true; }
                                db.flush();
                                return Err(e);
                            }
                        }
                    };
                    stamp_prep.barriers = ring::barrier_bits(cmd);
                    let classic_rt = is_compute && (scs.needed != 0
                            || cmd.compute_ray.traces() || cmd.compute.compute_flags
                                & uapi::drm_aurora_compute_flags_DRM_AURORA_COMPUTE_AS_BUILD != 0);
                    let mut _manager_freed: Option<Arc<crate::vm::ClassicScsFw>> = None;
                    let _classic_guard = if self.spec.is_classic() {
                        let turn = crate::fw::ClassicTurn {
                            queue: self.id,
                            prio: self.policy.prio,
                        };
                        let claim = if is_compute {
                            let pipe = shim::fence_context_seqno(self.failed.raw()).0;
                            match self.fw.classic_begin_compute(self.vm.id, pipe, turn, classic_rt)
                            {
                                Ok(c) => c,
                                Err(e) => {
                                    if e == ENOMEM && head.is_some() { stamp_nowait_oom = true; }
                                    return Err(e);
                                }
                            }
                        } else {
                            let mesh = cmd.render.render_flags
                                & uapi::drm_aurora_render_flags_DRM_AURORA_RENDER_MESH_OUTPUT != 0;
                            let want_scs = render_scs.needed != 0;
                            let initbm = classic_render.as_ref().is_some_and(|(st, rgen)| {
                                st.as_ref().is_some_and(|st| {
                                    st.pipe.pool.as_deref().is_some_and(|rp| {
                                        Vm::classic_render_initbm(
                                            rp,
                                            self.vm.id,
                                            *rgen,
                                            st.pipe.scs_mode != want_scs,
                                            want_scs
                                                .then(|| self.vm.classic_scs_render_submitted()),
                                        )
                                    })
                                })
                            });
                            match self.fw.classic_begin_render(self.vm.id, mesh, initbm, turn) {
                                Ok(c) => c,
                                Err(e) => {
                                    if e == ENOMEM && head.is_some() { stamp_nowait_oom = true; }
                                    return Err(e);
                                }
                            }
                        };
                        match claim {
                            ClassicClaim::Held(guard) => Some(guard),
                            ClassicClaim::Blocked(f) => {
                                db.flush();
                                classic_engine_parked = true;
                                blocked = Some((ci, tmp_cons, f, KeepReason::ClassicSlot));
                                continue 'cmds;
                            }
                        }
                    } else { None };
                    let exclusive = cmd.traces_rays() || (!is_compute && cmd.render.render_flags
                                & uapi::drm_aurora_render_flags_DRM_AURORA_RENDER_MESH_OUTPUT != 0);
                    if (exclusive || is_compute) && self.spec.sched_tier
                            == uapi::drm_aurora_sched_tier_DRM_AURORA_TIER_SKSM_HAL200 {
                        let lane = self.lane(cmd);
                        let mut ticket = g.mesh_ticket.get_mut(lane).and_then(Option::take)
                            .and_then(|(end, t)| (end == cmd.end_cons).then_some(t));
                        let admitted = self.fw.admit_mesh(
                            self.vm.id, exclusive, &mut ticket, wait_ms, ring_prod.is_some(),
                        );
                        if let Some(slot) = g.mesh_ticket.get_mut(lane) {
                            *slot = ticket.map(|t| (cmd.end_cons, t));
                        }
                        match admitted {
                            Ok(MeshAdmission::Behind(f)) => {
                                blocked = Some((ci, tmp_cons, f, KeepReason::Room));
                                continue 'cmds;
                            }
                            Ok(MeshAdmission::Admitted) => {}
                            Err(e) => {
                                if e == ENOMEM && head.is_some() { stamp_nowait_oom = true; }
                                return Err(e);
                            }
                        }
                    }
                    let Some(_kick_guard) = db.kick_gate(ring_prod.is_some())? else {
                        blocked = Some((ci, tmp_cons, None, KeepReason::FwSettle));
                        continue 'cmds;
                    };
                    if !self.fw.is_healthy() { return Err(EIO); }
                    if self.vm.is_faulted() { return Err(EIO); }
                    if self.fw.reset_generation() != prep_rgen {
                        db.flush();
                        continue 'retry;
                    }
                    let has_replay = replay.is_some();
                    let fence = if is_compute {
                        if self.spec.is_classic() {
                            self.submit_classic_compute(
                                &mut g, &mut db, &mut head, prepared_ts, cmd, &cmds, ci,
                                &mut stamp_prep, &mut room, scs, classic_rt, prior_render_bar,
                                is_g15_abi, drained, long, has_replay, &mut _manager_freed,
                            )?
                        } else {
                            self.submit_sksm_compute(
                                &mut g, &mut db, &mut head, prepared_ts, fw_waits, cmd, &cmds, ci,
                                &mut stamp_prep, &mut room, &comp_slot, comp_ch, comp_qid, wn,
                                wn_share, &mut compute_wn, prep_rgen, drained, long, has_replay,
                            )?
                        }
                    } else if self.spec.is_classic() {
                        self.submit_classic_render(
                            &mut g, &mut db, &mut head, prepared_ts, cmd, &cmds, ci,
                            &mut stamp_prep, &mut room, &mut room2, classic_render.take(),
                            render_scs, is_g15_abi, drained, long, has_replay, &mut _manager_freed,
                        )?
                    } else {
                        self.submit_sksm_render(
                            &mut g, &mut db, &mut head, prepared_ts, fw_waits, cmd,
                            &cmds, ci, &mut stamp_prep, &mut room, &mut room2, &rend_slot,
                            rend_pair, wn, wn_share, &mut render_wn, &mut render_power,
                            render_layout, mesh_storage, prep_rgen, drained, long, has_replay,
                        )?
                    };
                    if !self.fw.is_healthy() && (is_compute || !self.spec.is_classic()) {
                        if is_compute {
                            comp_slot.abort_all(EIO);
                        } else { rend_slot.abort_all(EIO); }
                    }
                    break 'retry fence;
                };
                let lane = self.lane(cmd);
                if let Some(slot) = g.mesh_ticket.get_mut(lane) {
                    if slot.as_ref().is_some_and(|(end, _)| *end == cmd.end_cons) {
                        if let Some((_, ticket)) = slot.take() { ticket.commit(&fence); }
                    }
                }
                last_fence = Some(fence);
                if let Some(h) = head.as_mut() { h.next += 1; continue; }
                kick_index += 1;
                g.took(cmd);
                g.advance_cons(cmd.end_cons);
            }
            if !drained { db.flush(); }
            if let Some(b) = blocked.take() {
                if head.is_some() { blocked = Some(b); return Err(EAGAIN); }
                db.flush();
                self.plan_blocked(&mut plan, &mut g, &cmds, b, &mut kick_index)?;
            }
            g.advance_cons(tmp_cons);
            if drained { return Ok(()); }
        })();
        if res.is_err() || !plan.is_empty() { db.flush(); }
        drop(render_wn);
        drop(compute_wn);
        let mut kept: Option<Result<Fence>> = None;
        let mut requeued: Option<Next> = None;
        let res = match res {
            Err(e)
                if head.is_none() && !plan.is_empty()
                    && [EAGAIN, EINTR, ERESTARTSYS, ETIMEDOUT].contains(&e) => {
                plan.held = [true; LANES];
                let cons = g.cons_bytes;
                self.plan_ring(
                    &mut plan, &mut g, (cons, prod_bytes), (KeepReason::Room, &mut kick_index),
                    ring_view, ring_mask, &render_limits, compute_resources.as_ref(), &mut pkt_buf,
                )
            }
            other => other,
        };
        let deferring = blocked.is_some() || head.is_some() || fw_waits.adopted || !plan.is_empty();
        if deferring {
            if let Some((_, _, blocker, reason)) = blocked.take() {
                if let Some(mut h) = head.take() {
                    if blocker.is_some() || reason == KeepReason::Replay {
                        self.trace_keep(h.cmds.get(h.next), (reason, h.next), blocker.as_ref());
                    }
                    let other = g.backlog.get(h.lane ^ 1).is_some_and(|b| !b.is_empty());
                    let advanced_replay = replay_from.is_some() && h.lane == LANE_COMPUTE
                        && last_fence.is_some() && !g.backlog[LANE_RENDER].is_empty();
                    if self.spec.is_classic() && !classic_engine_parked {
                        self.fw.classic_forget_waiter(self.id);
                    }
                    requeued = Some(blocked_next(
                        blocker.as_ref(), reason, other || advanced_replay,
                    ));
                    h.gate = blocker;
                    Self::requeue(&mut g, h);
                }
            } else if head.is_none() && res.is_ok() && !plan.is_empty() {
                kept = Some(self.keep_parts(
                    &mut g, plan, KVec::new(), KVec::new(), prepared_ts, fw_waits,
                    kick_no_query_access, out,
                ));
            } else if head.is_none() && res.is_ok() && fw_waits.untaken() {
                db.flush();
                let mut plan = KeepPlan::new([true; LANES]);
                kept = Some(plan.ensure_part((KeepReason::Waits, kick_index)).and_then(
                    |()| {
                        self.keep_parts(
                            &mut g, plan, KVec::new(), KVec::new(), prepared_ts, fw_waits,
                            kick_no_query_access, out,
                        )
                    },
                ));
            }
        }
        if head.is_none() && last_fence.is_none()
            && (res.is_err() || kept.as_ref().is_some_and(Result::is_err)) {
            g.ring_renders = kick_start_renders;
            g.ring_computes = kick_start_computes;
            g.advance_cons(kick_start_cons);
        }
        cmds.clear();
        g.cmds_scratch = cmds;
        g.pkt_buf = pkt_buf;
        if let Err(e) = res.as_ref() {
            if ![EAGAIN, EINTR, ERESTARTSYS, ETIMEDOUT].contains(e) {
                g.mesh_ticket = [None, None];
            } else if let Some(h) = head.take() {
                Self::requeue(&mut g, h);
                requeued = Some(Next::Retry);
            }
        }
        let last_was_compute = g.last_was_compute;
        if deferring {
            let finish = |g, db: &mut _| {
                finish_backlog_pass(g, db, last_fence.is_some(), || {
                    self.fw.arm_progress_watchdog();
                });
                if unclaim_sibling { self.unclaim_render_sibling_if_unclaimed(); }
            };
            if let Some(next) = requeued { finish(g, &mut db); return Ok(next); }
            if let Some(mut h) = head.take() {
                if matches!(res, Err(ENOMEM)) && stamp_nowait_oom && h.nowait_retries < 4 {
                    h.nowait_retries += 1;
                    Self::requeue(&mut g, h);
                    finish(g, &mut db);
                    if self.spec.is_classic() {
                        self.fw.classic_forget_waiter(self.id);
                    }
                    return Ok(Next::Later);
                }
                g.part_ended(&h);
                finish(g, &mut db);
                if self.spec.is_classic() && res.is_err() {
                    self.fw.classic_forget_waiter(self.id);
                }
                self.finish_deferred(h, res.err());
                return Ok(Next::Done);
            }
        }
        unlock_then_ring(g, &mut db);
        if unclaim_sibling { self.unclaim_render_sibling_if_unclaimed(); }
        if let Some(kept) = kept {
            if self.spec.is_classic() && kept.is_err() {
                self.fw.classic_forget_waiter(self.id);
            }
            return self.kept_outputs(kept, resumed || last_fence.is_some(), outputs, out);
        }
        if let Err(e) = res {
            if self.spec.is_classic() {
                self.fw.classic_forget_waiter(self.id);
            }
            let e = if e == ETIMEDOUT { EAGAIN } else { e };
            return self.kick_failed(e, resumed || last_fence.is_some(), outputs, out)
                .map(|()| Next::Done);
        }
        outputs.published = false;
        if last_fence.is_some() { self.fw.arm_progress_watchdog(); }
        let (mut pending, mut rend, foreign) = self.pending();
        match last_fence {
            Some(lf) if last_was_compute => {
                if pending.iter().all(Option::is_none) { pending[0] = Some(lf); }
            }
            Some(lf) => {
                if rend.iter().all(Option::is_none) { rend[0] = Some(lf); }
            }
            None => {}
        }
        let mut all: [Option<Fence>; OUT_LEAVES] = [const { None }; OUT_LEAVES];
        for (a, p) in all.iter_mut().zip(core::iter::Iterator::chain(
            core::iter::Iterator::chain(pending.into_iter(), rend), foreign,
        )) {
            *a = p;
        }
        let mut leaves = [core::ptr::null_mut(); OUT_LEAVES];
        let mut n = 0;
        for f in all.iter().flatten() {
            leaves[n] = f.raw();
            n += 1;
        }
        let final_fence = match n {
            0 => shim::fence_stub(),
            1 => all.into_iter().flatten().next().unwrap_or_else(shim::fence_stub),
            _ => {
                let Some(of) = out.fence.take() else {
                    return self.kick_failed(EIO, true, outputs, out).map(|()| Next::Done);
                };
                of.arm(&leaves[..n], None)
            }
        };
        outputs.attach(final_fence, Some(&self.progress_timeline))?;
        Ok(Next::Done)
    }
    #[allow(clippy::too_many_arguments)]
    fn trace_keep(
        &self, cmd: Option<&DecodedCmd>, why: (KeepReason, usize), awaited: Option<&Fence>,
    ) {
        let compute = cmd
            .is_some_and(|c| c.pkt_type == uapi::drm_aurora_pkt_type_DRM_AURORA_PKT_COMPUTE as u16);
        let depth = if compute { self.stamp_slot.in_flight() } else {
            self.render_stamp_slot.in_flight()
        };
        shim::trace_keep(
            self.id, self.qid, u8::from(compute), why.1 as u32, why.0 as u8, awaited, depth as u32,
        );
    }
    fn lane(&self, cmd: &DecodedCmd) -> usize {
        if !self.spec.is_classic()
            && cmd.pkt_type == uapi::drm_aurora_pkt_type_DRM_AURORA_PKT_COMPUTE as u16 {
            LANE_COMPUTE
        } else { LANE_RENDER }
    }
    fn cross_hold(
        &self, g: &QueueInner, cmd: &DecodedCmd, lane: usize, replay_from: Option<u64>,
    ) -> Option<KeepReason> {
        if self.spec.is_classic() { return None; }
        if lane == LANE_COMPUTE {
            return ring::render_target(cmd).filter(|&t| t > g.renders_published)
                .map(|_| KeepReason::Barrier);
        }
        render_compute_hold(cmd, g.computes_published, replay_from)
    }
    #[allow(clippy::too_many_arguments)]
    fn plan_ring(
        &self, plan: &mut KeepPlan, g: &mut QueueInner, span: (u32, u32),
        why: (KeepReason, &mut usize), ring_view: ring::RingView, ring_mask: u32,
        render_limits: &ring::RenderLimits, compute_resources: Option<&ring::PlanResources<'_>>,
        pkt_buf: &mut [u8],
    ) -> Result {
        let (mut cons, prod) = span;
        let (reason, index) = why;
        let mut renders = g.ring_renders;
        let mut computes = g.ring_computes;
        while let Some((mut cmd, is_nop)) = ring::read_next(
            ring_view, ring_mask, &mut cons, prod, pkt_buf, render_limits, compute_resources,
        )? {
            self.plan_fits(&cmd)?;
            if is_nop { continue; }
            ring::number(&mut cmd, &mut renders, &mut computes);
            let lane = self.lane(&cmd);
            let o = LANES - 1 - lane;
            let after = if plan.held.get(o).copied().unwrap_or(false)
                && self.cross_hold(g, &cmd, lane, None).is_some() {
                plan.after_other(lane, g.newest_seq(o))
            } else { None };
            let r = if after.is_some() { KeepReason::Barrier } else { reason };
            plan.keep(lane, &cmd, None, (r, *index), after)?;
            *index += 1;
        }
        plan.ensure_part((reason, *index))?;
        g.ring_renders = renders;
        g.ring_computes = computes;
        g.advance_cons(prod);
        Ok(())
    }
    fn plan_blocked(
        &self, plan: &mut KeepPlan, g: &mut QueueInner, cmds: &[DecodedCmd],
        b: (usize, u32, Option<Fence>, KeepReason), index: &mut usize,
    ) -> Result {
        let (ci, _, gate, reason) = b;
        let cmd = cmds.get(ci).ok_or(EINVAL)?;
        plan.keep(self.lane(cmd), cmd, gate, (reason, *index), None)?;
        g.took(cmd);
        g.advance_cons(cmd.end_cons);
        *index += 1;
        Ok(())
    }
    #[allow(clippy::too_many_arguments)]
    fn keep_parts(
        &self, g: &mut QueueInner, plan: KeepPlan, waits: KVec<Fence>, mut inputs: KVec<Fence>,
        prepared_ts: &mut KVec<(u32, KBox<TsDropNode>)>, fw_waits: &mut FwWaits,
        no_query_access: bool, out: &mut OutFenceLease<'_>,
    ) -> Result<Fence> {
        if out.fence.is_none() { return Err(ENOMEM); }
        fw_waits.drain_into(&mut inputs)?;
        let mut per_lane = [0usize; LANES];
        for p in plan.parts.iter() {
            if let Some(n) = per_lane.get_mut(p.lane) {
                *n += 1;
            }
        }
        for (b, n) in g.backlog.iter_mut().zip(per_lane) {
            if n > 0 { b.reserve_for_nowait(n)?; }
        }
        let n = plan.parts.len();
        let shared = if n > 1 {
            Some(Arc::new(
                KickParts {
                    left: core::sync::atomic::AtomicU32::new(n as u32),
                    error: core::sync::atomic::AtomicI32::new(0),
                },
                GFP_NOWAIT,
            )?)
        } else { None };
        let mut copies = KVec::with_capacity(n.saturating_sub(1), GFP_NOWAIT)?;
        for _ in 1..n {
            let mut w = KVec::with_capacity(waits.len(), GFP_NOWAIT)?;
            let mut i = KVec::with_capacity(inputs.len(), GFP_NOWAIT)?;
            for f in waits.iter() { let _ = w.push_within_capacity(f.clone()); }
            for f in inputs.iter() { let _ = i.push_within_capacity(f.clone()); }
            let _ = copies.push_within_capacity((w, i));
        }
        let mut seqs = KVec::with_capacity(n, GFP_NOWAIT)?;
        let mut ts_vecs: KVec<KVec<(u32, KBox<TsDropNode>)>> = KVec::with_capacity(n, GFP_NOWAIT)?;
        for p in plan.parts.iter() {
            let want_ts = if prepared_ts.is_empty() {
                0
            } else { p.cmds.iter().filter(|c| c.has_timestamps).count() };
            let v = if want_ts > 0 { KVec::with_capacity(want_ts, GFP_NOWAIT)? } else {
                KVec::new()
            };
            let _ = ts_vecs.push_within_capacity(v);
        }
        let fence = out.fence.take().ok_or(ENOMEM)?.defer();
        if self.spec.firmware_cross_waits() {
            g.kept_seq += 1;
            shim::out_keep(
                &fence,
                self.vm.id,
                if n == 1 {
                    let context = shim::fence_context_seqno(self.failed.raw()).0;
                    context.checked_mul(2).map_or(0, |id| id + plan.parts[0].lane as u64)
                } else { 0 },
                g.kept_seq,
            );
        }
        let was_idle: [bool; LANES] =
            core::array::from_fn(|l| g.backlog.get(l).is_none_or(Fifo::is_empty));
        let mut last = Some((waits, inputs));
        let mut copies = copies.into_iter();
        let mut ts_vecs = ts_vecs.into_iter();
        for p in plan.parts {
            let (w, i) = copies.next().or_else(|| last.take()).ok_or(EINVAL)?;
            let mut ts_writes = ts_vecs.next().unwrap_or_else(KVec::new);
            let seq = g.lane_seq.get(p.lane).copied().ok_or(EINVAL)?;
            if let Some(s) = g.lane_seq.get_mut(p.lane) {
                *s += 1;
            }
            let after = p.after.and_then(|a| match a {
                After::Part(j) => seqs.get(j).copied(),
                After::Seq(s) => Some((LANES - 1 - p.lane, s)),
            });
            let _ = seqs.push_within_capacity((p.lane, seq));
            self.trace_keep(p.cmds.first(), p.why, p.gate.as_ref().or(w.last()).or(i.last()));
            if !prepared_ts.is_empty() {
                for cmd in p.cmds.iter() {
                    if cmd.has_timestamps {
                        if let Some(pos) = prepared_ts.iter().position(|(c, _)| *c == cmd.end_cons)
                        {
                            let entry = prepared_ts.swap_remove(pos);
                            let _ = ts_writes.push_within_capacity(entry);
                        }
                    }
                }
            }
            let d = Deferred {
                waits: w, inputs: i, gate: p.gate, failed: false, no_query_access, cmds: p.cmds,
                next: 0, out: Some(fence.clone()), replay: KVec::new(), parked_at: 0, lane: p.lane,
                seq, after, nowait_retries: 0, ts_writes, parts: shared.clone(),
            };
            if let Some(backlog) = g.backlog.get_mut(p.lane) { let _ = backlog.push_back(d); }
        }
        if was_idle.iter().zip(per_lane).any(|(idle, n)| *idle && n > 0) {
            if let Some(w) = g.worker.as_ref() { w.kick(); }
        }
        Ok(fence)
    }
    fn kept_outputs(
        &self, kept: Result<Fence>, published: bool, outputs: &mut KickOutputs,
        out: &mut OutFenceLease<'_>,
    ) -> Result<Next> {
        match kept {
            Ok(fence) => {
                outputs.published = false;
                if published { self.fw.arm_progress_watchdog(); }
                outputs.attach(fence, Some(&self.progress_timeline))?;
                Ok(Next::Done)
            }
            Err(e) => self.kick_failed(e, published, outputs, out).map(|()| Next::Done),
        }
    }
    fn requeue(g: &mut QueueInner, h: Deferred) {
        let lane = h.lane.min(LANES - 1);
        if let Some(b) = g.backlog.get_mut(lane) { b.put_back(h); }
    }
    fn finish_deferred(&self, d: Deferred, error: Option<Error>) {
        let (comp, rend, foreign) = self.pending();
        self.resolve_deferred(d, comp, rend, foreign, error);
    }
    fn resolve_deferred(
        &self, mut d: Deferred, comp: [Option<Fence>; COMPUTE_CHANNELS_MAX],
        rend: [Option<Fence>; RENDER_PAIRS_MAX], foreign: [Option<Fence>; FOREIGN_TS_MAX],
        error: Option<Error>,
    ) {
        let ts_writes = core::mem::take(&mut d.ts_writes);
        let next = d.next;
        for mut r in d.replay.into_iter().skip(next) {
            if let Some(ts) = r.parked.timestamps.take() { self.stamp_slot.defer_timestamps(ts); }
            r.parked.fence.set_error(error.unwrap_or(ECANCELED));
            r.parked.fence.signal();
        }
        for (_, ts) in ts_writes { self.stamp_slot.defer_timestamps(ts); }
        let Some(out) = d.out else { return; };
        let mut error = error;
        if let Some(p) = d.parts.as_ref() {
            if let Some(e) = error {
                let _ = p.error
                        .compare_exchange(0, e.to_errno(), Ordering::AcqRel, Ordering::Acquire);
            }
            if p.left.fetch_sub(1, Ordering::AcqRel) > 1 { return; }
            let e = p.error.load(Ordering::Acquire);
            error = (e != 0).then(|| Error::from_errno(e));
        }
        let mut leaves = [core::ptr::null_mut(); OUT_LEAVES];
        for (leaf, f) in leaves.iter_mut().zip(core::iter::Iterator::chain(
            core::iter::Iterator::chain(comp.iter(), rend.iter()), foreign.iter(),
        )) {
            *leaf = f.as_ref().map_or(core::ptr::null_mut(), |f| f.raw());
        }
        if error.is_some() {
            // SAFETY: the VM pins the status page. Other queues can clear this aligned
            // word concurrently. Publish the failure before signaling any output.
            unsafe {
                core::sync::atomic::AtomicU32::from_ptr(
                    &raw mut (*self.vm.status_page_ptr()).deferred_ok,
                ).store(0, Ordering::Release);
            }
        }
        shim::out_resolve(&out, &leaves, error);
    }
    fn publish_backlog(&self) -> Next {
        let Some(reg) = self.dev.registration_guard() else {
            self.cancel_backlog(ENODEV);
            return Next::Idle;
        };
        if let Some(next) = self.close_for_open_client() { return next; }
        if let Some(next) = self.settle_restart() { return next; }
        let _pool_claim = self.claim_g17p_comp_pool();
        loop {
            let mut outputs = KickOutputs::default();
            let mut out = OutFenceLease::empty(self);
            let mut no_ts = KVec::new();
            match self.kick_core(
                &reg, None, false, &mut FwWaits::new(), KVec::new(), KVec::new(), &mut no_ts,
                &mut outputs, &mut out, false,
            ) {
                Ok(Next::Done) => continue,
                Ok(next) => return next,
                Err(_) => return Next::Retry,
            }
        }
    }
    fn settle_restart(&self) -> Option<Next> {
        if self.spec.is_classic() || self.spec.is_m5_family() { return None; }
        let mut next = None;
        for engine in [RETAINED_COMPUTE, RETAINED_RENDER] {
            if let Some(n) = self.settle_engine(engine) { next = Some(n); }
        }
        next
    }
    fn settle_engine(&self, engine: usize) -> Option<Next> {
        let lane = if engine == RETAINED_COMPUTE { LANE_COMPUTE } else { LANE_RENDER };
        let slot = if engine == RETAINED_COMPUTE { &*self.stamp_slot } else {
            &*self.render_stamp_slot
        };
        let Some(kept_at) = slot.kept_since() else {
            slot.watch_restart(false);
            return None;
        };
        if self.fw.is_classic_recovering() { return Some(Next::Later); }
        let now = fence::now_ns();
        let mut g = self.inner.lock();
        let mut members = core::mem::take(&mut g.replay_members);
        members.clear();
        slot.restart_set(&mut members);
        let set = || members.iter().filter(|m| !m.released);
        if let Some(ran) = set().take_while(|m| m.group.innocent && m.group.ran).last() {
            let through = ran.published;
            g.replay_members = members;
            drop(g);
            slot.release_kept(through);
            return Some(Next::Later);
        }
        let Some(seen) = g.replay_seen.get_mut(engine) else {
            g.replay_members = members;
            return None;
        };
        let decision = fence::decide_replay(set().map(|m| m.group));
        let words = set().find_map(|m| m.words);
        match decision {
            ReplayDecision::Wait => {
                *seen = 0;
                if !set().any(|m| m.kept_compute) {
                    g.replay_members = members;
                    slot.watch_restart(true);
                    return None;
                }
                if now.saturating_sub(kept_at) < KEPT_COMPUTE_NS {
                    g.replay_members = members;
                    return Some(Next::Later);
                }
                g.replay_members = members;
                drop(g);
                slot.fail_kept_compute(ECANCELED);
                return Some(Next::Later);
            }
            ReplayDecision::Refuse => {
                *seen = 0;
                g.replay_members = members;
                drop(g);
                slot.release_kept(u64::MAX);
                return None;
            }
            ReplayDecision::Replay | ReplayDecision::Fail => {}
        }
        if *seen == 0 || now.saturating_sub(*seen) < ABANDON_GRACE_NS {
            if *seen == 0 {
                *seen = now;
            }
            g.replay_members = members;
            return Some(Next::Later);
        }
        if members.iter().any(|m| m.released) {
            g.replay_members = members;
            return Some(Next::Later);
        }
        *seen = 0;
        let mut cmds: KVec<DecodedCmd> = KVec::new();
        let mut replay: KVec<Replayed> = KVec::new();
        let mut parked: KVec<Parked> = KVec::new();
        let exhausted = set().next().is_some_and(|m| m.group.exhausted);
        let ready = decision == ReplayDecision::Replay && !exhausted
            && set().all(|m| g.retained(engine, m.stamp).is_some())
            && cmds.reserve(members.len(), GFP_NOWAIT).is_ok()
            && replay.reserve(members.len(), GFP_NOWAIT).is_ok()
            && parked.reserve(fence::STAMP_RING_SIZE, GFP_NOWAIT).is_ok() && g.backlog
                .get_mut(lane).is_some_and(|b| b.reserve_nowait().is_ok());
        let what = if engine == RETAINED_COMPUTE { "compute" } else {
            "render"
        };
        if !ready {
            let mut list = RestartList::new();
            for m in members.iter() { list.push(m, g.retained(engine, m.stamp).is_some()); }
            let count = members.len();
            g.replay_members = members;
            drop(g);
            slot.abort_all(ENODATA);
            self.fw.maybe_clear_pmp_gpu_busy();
            let how = if exhausted { "were published again too often and fail" } else {
                "cannot all run again in order and fail"
            };
            self.fw.note_restart_replay(
                self.qid, self.vm.asid(), count, what, how, list.as_str(), words,
            );
            return None;
        }
        g.replay_members = members;
        slot.take_set(&mut parked);
        for p in parked {
            let Some(r) = g.retained(engine, p.stamp) else {
                p.fence.set_error(ENODATA);
                p.fence.signal();
                continue;
            };
            let producers = r.producers.clone();
            if cmds.push_within_capacity(r.cmd.clone()).is_err() {
                p.fence.set_error(ENODATA);
                p.fence.signal();
                continue;
            }
            if let Err(back) = replay.push_within_capacity(Replayed {
                parked: p,
                producers,
            }) {
                cmds.pop();
                back.0.parked.fence.set_error(ENODATA);
                back.0.parked.fence.signal();
            }
        }
        let n = cmds.len();
        let seq = g.lane_done.get(lane).copied().unwrap_or(0);
        let d = Deferred {
            waits: KVec::new(), inputs: KVec::new(), gate: None, failed: false,
            no_query_access: false, cmds, next: 0, out: None, replay, parked_at: now, lane, seq,
            after: None, nowait_retries: 0, ts_writes: KVec::new(), parts: None,
        };
        let pushed = match g.backlog.get_mut(lane) { Some(b) => b.push_front(d), None => Err(d), };
        if let Err(d) = pushed {
            let comp = self.compute_pending_of(&g);
            let rend = self.render_pending_of(&g);
            let foreign = g.foreign_ts_writers.snapshot_pending();
            drop(g);
            self.resolve_deferred(d, comp, rend, foreign, Some(ENODATA));
            self.fw.note_restart_replay(
                self.qid, self.vm.asid(), n, what, "are published again", "", words,
            );
            return None;
        }
        drop(g);
        self.fw.note_restart_replay(
            self.qid, self.vm.asid(), n, what, "are published again", "", words,
        );
        None
    }
    fn cancel_backlog(&self, error: Error) {
        loop {
            let (d, comp, rend, foreign) = {
                let mut g = self.inner.lock();
                let next = g.backlog[0].pop_front().or_else(|| g.backlog[1].pop_front());
                let Some(d) = next else {
                    drop(g);
                    if self.spec.is_classic() { self.fw.classic_forget_waiter(self.id); }
                    return;
                };
                (
                    d, self.compute_pending_of(&g), self.render_pending_of(&g),
                    g.foreign_ts_writers.snapshot_pending(),
                )
            };
            self.resolve_deferred(d, comp, rend, foreign, Some(error));
        }
    }
    fn close_backlog(&self) {
        for slot in [&self.stamp_slot, &self.render_stamp_slot] {
            slot.set_replay_worker(core::ptr::null_mut());
            slot.release_kept(u64::MAX);
        }
        let worker = self.inner.lock().worker.take();
        drop(worker);
        let deadline = crate::fence::now_ns().saturating_add(1_000_000_000);
        loop {
            let left_ms = deadline.saturating_sub(crate::fence::now_ns()) / 1_000_000;
            match self.publish_backlog() {
                Next::Idle => return,
                _ if left_ms == 0 => break,
                Next::Wait(f) | Next::Wait2(f, _) => {
                    if shim::fence_wait(f.raw(), left_ms as u32).is_err() { break; }
                }
                Next::Retry | Next::Later | Next::Done => fsleep(Delta::from_micros(50)),
            }
        }
        self.cancel_backlog(ECANCELED);
        if self.spec.is_classic() { self.fw.classic_forget_waiter(self.id); }
    }
    fn kick_failed(
        &self, e: Error, published: bool, outputs: &mut KickOutputs, out: &mut OutFenceLease<'_>,
    ) -> Result {
        if published { self.fw.arm_progress_watchdog(); }
        if retry_kick(e) { outputs.published = published; return Err(e); }
        outputs.published = false;
        let refusal = e == ENOMEM || e == ENOSPC;
        if refusal && !published { return Err(e); }
        let failed = self.failed_fence(published, out);
        outputs.attach(failed, Some(&self.progress_timeline))?;
        Err(if refusal { EIO } else { e })
    }
    fn failed_fence(&self, published: bool, out: &mut OutFenceLease<'_>) -> Fence {
        if !published { return self.failed.clone(); }
        let (comp, rend, foreign) = self.pending();
        let Some(of) = out.fence.take() else { return self.failed.clone(); };
        let mut leaves = [core::ptr::null_mut(); OUT_LEAVES];
        for (leaf, f) in leaves.iter_mut().zip(core::iter::Iterator::chain(
            core::iter::Iterator::chain(comp.iter(), rend.iter()), foreign.iter(),
        )) {
            *leaf = f.as_ref().map_or(core::ptr::null_mut(), |f| f.raw());
        }
        of.arm(&leaves, Some(EIO))
    }
    fn compute_pending_of(&self, g: &QueueInner) -> [Option<Fence>; COMPUTE_CHANNELS_MAX] {
        let mut pending = [const { None }; COMPUTE_CHANNELS_MAX];
        pending[0] = self.stamp_slot.latest_pending();
        for (p, sib) in pending[1..].iter_mut().zip(g.sksm_siblings.iter()) {
            *p = sib.slot.latest_pending();
        }
        pending
    }
    fn compute_ts_writers_of(&self, g: &QueueInner) -> [Option<Fence>; COMPUTE_CHANNELS_MAX] {
        let mut writers = [const { None }; COMPUTE_CHANNELS_MAX];
        writers[0] = self.stamp_slot.host_timestamps_writer();
        for (w, sib) in writers[1..].iter_mut().zip(g.sksm_siblings.iter()) {
            *w = sib.slot.host_timestamps_writer();
        }
        writers
    }
    fn render_ts_writers_of(&self, g: &QueueInner) -> [Option<Fence>; RENDER_PAIRS_MAX] {
        [
            if self.spec.is_classic() {
                self.vm.classic_render_ts_writer()
            } else {
                self.render_stamp_slot.host_timestamps_writer()
            },
            g.render_sibling
                .as_ref()
                .and_then(|sib| sib.slot.host_timestamps_writer()),
        ]
    }
    fn render_pending_of(&self, g: &QueueInner) -> [Option<Fence>; RENDER_PAIRS_MAX] {
        let mut pending = [const { None }; RENDER_PAIRS_MAX];
        pending[0] = if self.spec.is_classic() {
            self.vm.latest_classic_render_fence()
        } else { self.render_stamp_slot.latest_pending() };
        pending[1] = g.render_sibling.as_ref().and_then(|sib| sib.slot.latest_pending());
        pending
    }
    fn render_overlap(
        &self, g: &QueueInner, footprint: &Footprint, pair: Option<usize>, after: u64,
    ) -> Option<(usize, (u32, u64), u64)> {
        let live = g.render_live.as_ref()?;
        let retired = [
            self.render_stamp_slot.retired_lockless(), g.render_sibling .as_ref()
            .map_or(u64::MAX, |sib| sib.slot.retired_lockless()),
        ];
        find_live_render_overlap(live, self.spec.render_pairs(), retired, footprint, pair, after)
    }
    fn keep_surviving_kicks(&self, g: &mut QueueInner) {
        let QueueInner { last_comp_kick, last_fs_kick, sksm_siblings, render_sibling, .. } = g;
        for (ch, last) in last_comp_kick.iter_mut().enumerate() {
            let slot = match ch {
                0 => Some(&*self.stamp_slot),
                _ => sksm_siblings.get(ch - 1).map(|sib| &*sib.slot),
            };
            *last = surviving_kick(*last, slot.and_then(StampSlot::surviving_kick));
        }
        for (pair, last) in last_fs_kick.iter_mut().enumerate() {
            let slot = match pair {
                0 => Some(&*self.render_stamp_slot),
                _ => render_sibling.as_ref().map(|sib| &*sib.slot),
            };
            *last = surviving_kick(*last, slot.and_then(StampSlot::surviving_kick));
        }
    }
    fn render_busy(&self, g: &QueueInner, pair: usize) -> bool {
        match pair {
            0 => self.render_stamp_slot.in_flight() > 0,
            _ => g.render_sibling.as_ref().is_some_and(|sib| sib.slot.in_flight() > 0),
        }
    }
    #[allow(clippy::type_complexity)]
    fn pending(&self) -> (
        [Option<Fence>; COMPUTE_CHANNELS_MAX], [Option<Fence>; RENDER_PAIRS_MAX],
        [Option<Fence>; FOREIGN_TS_MAX],
    ) {
        let mut g = self.inner.lock();
        (
            self.compute_pending_of(&g), self.render_pending_of(&g),
            g.foreign_ts_writers.snapshot_pending(),
        )
    }
    fn pick_render_pair(
        &self, g: &mut QueueInner, join: Option<usize>, spread: bool, from_kick: bool,
        unclaim_sibling: &mut bool,
    ) -> Option<usize> {
        let mut pairs = [(0usize, 0u64, false); RENDER_PAIRS_MAX];
        let own = &self.render_stamp_slot;
        pairs[0] = (own.in_flight(), g.render_order[0], own.sustained());
        if let Some(sib) = g.render_sibling.as_ref() {
            pairs[1] = (sib.slot.in_flight(), g.render_order[1], sib.slot.sustained());
        } else if !g.render_sibling_claimed && pairs[0].0 == 0 {
            g.render_sibling_claimed = self.try_claim_render_sibling();
        }
        let held = if g.render_sibling_claimed { 2 } else { 1 };
        let spread = spread && g.render_sibling.is_some();
        let mut pair =
            render_pair(&pairs[..held], render_depth(true, RENDER_PAIRS_MAX), join, spread);
        if pair == 1 && g.render_sibling.is_none() {
            if !from_kick {
                *unclaim_sibling = true;
                g.render_sibling_claimed = false;
            }
            pair = 0;
        }
        g.render_seq = g.render_seq.wrapping_add(1);
        g.render_order[pair] = g.render_seq;
        Some(pair)
    }
    fn try_claim_render_sibling(&self) -> bool {
        let Some(mut owners) = self.fw.render_sibling_owners().try_lock() else { return false; };
        let me = core::ptr::from_ref(self);
        if owners.iter().any(|o| core::ptr::eq(o.0, me)) { return true; }
        if self.fw.render_pair_demand(owners.len()) + 1 > crate::fw::SKSM_RENDER_GRAPH_SLOTS {
            return false;
        }
        owners.push_within_capacity(SiblingOwner(me)).is_ok()
    }
    fn unclaim_render_sibling(&self) {
        let me = core::ptr::from_ref(self);
        self.fw.render_sibling_owners().lock().retain(|o| !core::ptr::eq(o.0, me));
    }
    fn unclaim_render_sibling_if_unclaimed(&self) {
        let me = core::ptr::from_ref(self);
        let mut owners = self.fw.render_sibling_owners().lock();
        if !self.inner.lock().render_sibling_claimed { owners.retain(|o| !core::ptr::eq(o.0, me)); }
    }
    fn build_render_sibling(
        &self, ddev: &AuroraDrmDevice<kernel::drm::Registered>, claim: QuotaClaim,
    ) -> Result<RenderSibling> {
        let slot = Arc::pin_init(StampSlot::new(self.qid, self.vm.status_page_ptr()), GFP_KERNEL)?;
        slot.set_usage(self.usage.clone());
        slot.set_allowance(self.render_stamp_slot.allowance_ms());
        let graph = SksmRenderGraph::checkout_or_create(
            ddev, self.fw.clone(), &self.vm, self.spec, &self.policy, self.owner_pid,
            self.sksm_ctx()?, &slot, 1,
        )?;
        Ok(RenderSibling { graph, slot, claim: Some(claim) })
    }
    fn prepare_kick_unlocked(
        &self, ddev: &AuroraDrmDevice<kernel::drm::Registered>, prod_bytes: u32,
    ) -> Result<KVec<(u32, KBox<TsDropNode>)>> {
        let (cons_start, ring_vmap_ptr) = {
            let g = self.inner.lock();
            if g.destroyed || g.closed != Closed::Open
                || self.vm.is_faulted() || prod_bytes.wrapping_sub(g.cons_bytes) > self.ring_bytes {
                return Ok(KVec::new());
            }
            (g.cons_bytes, g.ring_vmap_ptr)
        };
        let mut pkt_buf = KVec::with_capacity(ring::MAX_PKT_BYTES as usize, GFP_KERNEL)?;
        pkt_buf.resize(ring::MAX_PKT_BYTES as usize, 0, GFP_KERNEL)?;
        // SAFETY: the ring BO's vmap covers `self.ring_bytes` bytes of the pinned shmem BO and
        // `self.pending_kick` serializes all `KICK` ioctls (only `KICK` advances `cons_bytes`).
        let ring_view =
            unsafe { ring::RingView::from_raw(ring_vmap_ptr, self.ring_bytes as usize) };
        let ring_mask = self.ring_bytes - 1;
        let render_limits = ring::RenderLimits::of(self.spec);
        let compute_resources = self.compute_policy.as_ref().map(|policy| ring::PlanResources {
                policy,
                priority: self.policy.prio,
                render: true,
                render_v2: true,
            });
        let classic = self.spec.is_classic();
        let is_m5 = self.spec.is_m5_family();
        let compute_pkt = uapi::drm_aurora_pkt_type_DRM_AURORA_PKT_COMPUTE as u16;
        let mut cons = cons_start;
        let mut cmd_count = 0usize;
        let mut computes = false;
        let mut channels = self.spec.compute_channels();
        let mut computes_non_scs = false;
        let mut renders = false;
        let mut scs = crate::rt::classic::Seeds::default();
        let mut render_scs = crate::rt::classic::Seeds::default();
        let mut max_m5_comp: Option<PoolGeometry> = None;
        let mut max_g17p_comp = 0usize;
        let mut max_m5_rend: Option<PoolGeometry> = None;
        let mut render_targets: KVec<(SksmTargetLayout, uapi::drm_aurora_pkt_render)> = KVec::new();
        let mut need_g17p_mesh = false;
        let mut need_m5_mesh = false;
        let mut large_m5_render = false;
        let mut prepared_ts: KVec<(u32, KBox<TsDropNode>)> = KVec::new();
        while let Some((cmd, is_nop)) = ring::read_next(
            ring_view, ring_mask, &mut cons, prod_bytes, &mut pkt_buf, &render_limits,
            compute_resources.as_ref(),
        )? {
            self.plan_fits(&cmd)?;
            if is_nop { continue; }
            cmd_count += 1;
            let is_compute = cmd.pkt_type == compute_pkt;
            if cmd.has_timestamps {
                if let Some(writes) = self.resolve_timestamps(&cmd, is_compute)? {
                    prepared_ts.push((cmd.end_cons, writes), GFP_KERNEL)?;
                }
            }
            if is_compute {
                computes = true;
                let cost = cmd.compute.compute_flags & ring::COST_MASK;
                if cost != 0 && cmd.compute.prior_compute == 0 && cmd.compute.compute_flags
                        & uapi::drm_aurora_compute_flags_DRM_AURORA_COMPUTE_VISIBLE_COMPLETION != 0
                    && compute_spread(cost, self.stamp_slot.sustained()) {
                    channels = COMPUTE_CHANNELS_MAX;
                }
                if classic {
                    let s = crate::rt::classic::Seeds::compute(
                        self.num_cores, cmd.compute_ray.gen1.pages(),
                    )?;
                    if s.needed == 0 { computes_non_scs = true; }
                    scs = scs.fold(s);
                } else if is_m5 {
                    let need = self.compute_pool_need(&cmd)?;
                    if need > 0
                        && max_m5_comp.is_none_or(|g| cmd.compute_plan.geometry.blocks > g.blocks) {
                        max_m5_comp = Some(cmd.compute_plan.geometry);
                    }
                } else { max_g17p_comp = max_g17p_comp.max(self.compute_pool_need(&cmd)?); }
            } else {
                renders = true;
                if classic {
                    let s = crate::rt::classic::Seeds::render(
                        self.num_cores, self.num_clusters,
                        cmd.render_ray.map(|r| r.scratch.pages()), self.render_scs,
                    )?;
                    render_scs = render_scs.fold(s);
                } else {
                    let layout = self.sksm_target_layout(&cmd);
                    let covered = render_targets.iter().any(|(l, _)| {
                        l.tpc >= layout.tpc && l.record >= layout.record
                            && l.tilemap >= layout.tilemap && l.segment >= layout.segment
                    });
                    if !covered { render_targets.push((layout, cmd.render), GFP_KERNEL)?; }
                    if is_m5 {
                        if !large_m5_render
                            && m5_tvb_should_latch(0, cmd.render.width_px, cmd.render.height_px) {
                            large_m5_render = true;
                        }
                        let need = self.m5_render_need(&cmd)?;
                        if max_m5_rend.is_none_or(|g| need.blocks > g.blocks) {
                            max_m5_rend = Some(need);
                        }
                        if cmd.has_resources
                            && cmd.render_plan.mesh_class == resources::MESH_CLASS_TASK {
                            need_m5_mesh = true;
                        }
                    } else if cmd.render.render_flags
                        & uapi::drm_aurora_render_flags_DRM_AURORA_RENDER_MESH_OUTPUT != 0 {
                        need_g17p_mesh = true;
                    }
                }
            }
        }
        let min_room = cmd_count.max(1);
        for l in 0..LANES {
            let grow_cap = self.inner.lock().backlog[l].needs_grow(min_room);
            if let Some(cap) = grow_cap {
                let new_slots = KVVec::with_capacity(cap, GFP_KERNEL)?;
                let old = {
                    let mut g = self.inner.lock();
                    if g.backlog[l].needs_grow(min_room).is_some() {
                        Some(g.backlog[l].grow_into(new_slots))
                    } else { Some(new_slots) }
                };
                drop(old);
            }
        }
        if classic {
            if scs.needed != 0 && self.vm.classic_scs_seeds() == 0 {
                self.vm.ensure_classic_scs(ddev, &self.fw, scs.pool)?;
            }
            if computes_non_scs && !self.vm.classic_compute_ready() {
                self.vm.ensure_classic_compute_mapped(ddev, &self.fw)?;
            }
            if renders {
                self.vm.claim_classic_render_at_kick()?;
                self.vm.ensure_classic_render_ready(ddev, &self.fw, &self.usage, false)?;
                if render_scs.needed != 0 {
                    if self.vm.classic_scs_render_seeds() == 0 {
                        self.vm.ensure_classic_scs_render(ddev, &self.fw, render_scs.pool)?;
                    }
                    if let Some(pair_id) = self.vm.classic_render_mapped_pair_id() {
                        if !self.vm.classic_scs_render_ready(render_scs.needed, pair_id)? {
                            self.vm.prepare_classic_scs_render(pair_id)?;
                        }
                    }
                }
            }
            return Ok(prepared_ts);
        }
        let (bl_tpc, bl_rec, bl_seg) = {
            let g = self.inner.lock();
            let mut bl_tpc: Option<(SksmTargetLayout, uapi::drm_aurora_pkt_render)> = None;
            let mut bl_rec: Option<(SksmTargetLayout, uapi::drm_aurora_pkt_render)> = None;
            let mut bl_seg: Option<(SksmTargetLayout, uapi::drm_aurora_pkt_render)> = None;
            for d in g.backlog.iter().flat_map(Fifo::iter) {
                for cmd in d.cmds.iter().skip(d.next) {
                    if cmd.pkt_type == compute_pkt {
                        if is_m5 {
                            if let Ok(need) = self.compute_pool_need(cmd) {
                                if need > 0 && max_m5_comp
                                        .is_none_or(|m| cmd.compute_plan.geometry.blocks > m.blocks)
                                {
                                    max_m5_comp = Some(cmd.compute_plan.geometry);
                                }
                            }
                        } else if let Ok(need) = self.compute_pool_need(cmd) {
                            max_g17p_comp = max_g17p_comp.max(need);
                        }
                    } else {
                        let layout = self.sksm_target_layout(cmd);
                        if bl_tpc.as_ref()
                            .is_none_or(|(l, _)| layout.tpc > l.tpc || layout.tilemap > l.tilemap) {
                            bl_tpc = Some((layout, cmd.render));
                        }
                        if bl_rec.as_ref().is_none_or(|(l, _)| layout.record > l.record) {
                            bl_rec = Some((layout, cmd.render));
                        }
                        if bl_seg.as_ref().is_none_or(|(l, _)| layout.segment > l.segment) {
                            bl_seg = Some((layout, cmd.render));
                        }
                        if is_m5 {
                            if let Ok(need) = self.m5_render_need(cmd) {
                                if max_m5_rend.is_none_or(|m| need.blocks > m.blocks) {
                                    max_m5_rend = Some(need);
                                }
                            }
                            if cmd.has_resources
                                && cmd.render_plan.mesh_class == resources::MESH_CLASS_TASK {
                                need_m5_mesh = true;
                            }
                        } else if cmd.render.render_flags
                            & uapi::drm_aurora_render_flags_DRM_AURORA_RENDER_MESH_OUTPUT != 0 {
                            need_g17p_mesh = true;
                        }
                    }
                }
            }
            (bl_tpc, bl_rec, bl_seg)
        };
        for item in [bl_tpc, bl_rec, bl_seg].into_iter().flatten() {
            let covered = render_targets.iter().any(|(l, _)| {
                l.tpc >= item.0.tpc && l.record >= item.0.record
                    && l.tilemap >= item.0.tilemap && l.segment >= item.0.segment
            });
            if !covered { render_targets.push(item, GFP_KERNEL)?; }
        }
        if computes {
            let built = build_unlocked(
                &self.inner,
                |g| {
                    (g.closed == Closed::Open && !self.vm.is_faulted() && g.sksm_compute.is_none())
                        .then_some(())
                },
                |()| {
                    SksmComputeGraph::checkout_or_create(
                        ddev, &self.fw, &self.vm, self.spec, self.qid, &self.policy, self.owner_pid,
                        self.sksm_ctx()?, &self.stamp_slot,
                    )
                },
                |g, sc| {
                    if g.sksm_compute.is_none() {
                        g.sksm_compute = Some(sc);
                        None
                    } else { Some(sc) }
                },
            )?;
            if let Built::Returned(sc) = built {
                self.release_sksm_compute(sc, &self.stamp_slot, &mut None, false);
            }
        }
        if renders {
            let need_claim = {
                let g = self.inner.lock();
                g.closed == Closed::Open && !self.vm.is_faulted()
                    && g.sksm_render.is_none() && g.sksm_render_claim.is_none()
            };
            if need_claim {
                let claim = self.quota.claim(QuotaKind::SksmRenderGraph)?;
                let leftover = {
                    let mut g = self.inner.lock();
                    if g.sksm_render.is_none() && g.sksm_render_claim.is_none() {
                        g.sksm_render_claim = Some(claim);
                        None
                    } else { Some(claim) }
                };
                drop(leftover);
            }
            let built = build_unlocked(
                &self.inner,
                |g| {
                    (g.closed == Closed::Open && !self.vm.is_faulted()
                        && g.sksm_render.is_none() && g.sksm_render_claim.is_some()).then_some(())
                },
                |()| {
                    SksmRenderGraph::checkout_or_create(
                        ddev, self.fw.clone(), &self.vm, self.spec, &self.policy, self.owner_pid,
                        self.sksm_ctx()?, &self.render_stamp_slot, 0,
                    )
                },
                |g, sr| {
                    if g.sksm_render.is_none() {
                        g.sksm_render = Some(sr);
                        None
                    } else { Some(sr) }
                },
            )?;
            if let Built::Returned(sr) = built {
                self.release_sksm_render(sr, &self.render_stamp_slot, &mut None, false);
            }
        }
        if computes && channels > 1 {
            let want_sib = {
                let g = self.inner.lock();
                g.closed == Closed::Open && !self.vm.is_faulted()
                    && g.sksm_compute.is_some() && shim::timer_ns() >= g.sibling_backoff_until
                    && 1 + g.sksm_siblings.len() < channels
                    && (self.stamp_slot.in_flight() > 0 || !g.backlog[LANE_COMPUTE].is_empty())
            };
            if want_sib {
                let sibling = self.quota.claim(QuotaKind::Queue)
                    .and_then(|claim| self.build_compute_sibling(ddev, claim));
                if let Ok(mut sib) = sibling {
                    let sized = if is_m5 {
                        if let Some(geom) = max_m5_comp {
                            self.presize_new_compute_sibling(ddev, &mut sib.graph, geom)
                        } else { Ok(()) }
                    } else { Ok(()) };
                    let rejected = if sized.is_ok() {
                        let mut g = self.inner.lock();
                        if g.closed == Closed::Open && !self.vm.is_faulted()
                            && 1 + g.sksm_siblings.len() < channels {
                            g.sksm_siblings.push_within_capacity(sib).err().map(|e| e.0)
                        } else { Some(sib) }
                    } else { Some(sib) };
                    if let Some(sib) = rejected { self.unbuild_compute_sibling(sib); }
                } else {
                    self.inner.lock().sibling_backoff_until =
                        shim::timer_ns().saturating_add(SIBLING_HEADROOM_BACKOFF_NS);
                }
            }
        }
        if renders && self.spec.render_pairs() > 1 {
            let want_rsib = {
                let g = self.inner.lock();
                g.closed == Closed::Open && !self.vm.is_faulted()
                    && g.sksm_render.is_some() && g.render_sibling.is_none()
                    && g.render_sibling_claimed
            };
            if want_rsib {
                if let Ok(claim) = self.quota.claim(QuotaKind::SksmRenderGraph) {
                    if let Ok(mut sib) = self.build_render_sibling(ddev, claim) {
                        let sized = self.presize_new_render_sibling(
                            ddev, &mut sib.graph, &render_targets, need_m5_mesh, max_m5_rend,
                        );
                        let rejected = if sized.is_ok() {
                            let mut g = self.inner.lock();
                            if g.closed == Closed::Open && !self.vm.is_faulted()
                                && g.render_sibling.is_none() && g.render_sibling_claimed {
                                g.render_sibling = Some(sib);
                                None
                            } else { Some(sib) }
                        } else { Some(sib) };
                        if let Some(mut sib) = rejected {
                            self.release_sksm_render(sib.graph, &sib.slot, &mut sib.claim, false);
                        }
                    }
                }
            }
        }
        if is_m5 {
            if let Some(geom) = max_m5_comp {
                let n_ch = 1 + self.inner.lock().sksm_siblings.len();
                for ch in 0..n_ch {
                    self.prepare_sksm_pool_unlocked(ddev, false, ch, Some(geom), geom.blocks)?;
                }
            }
        } else if max_g17p_comp > 0 {
            self.prepare_sksm_pool_unlocked(ddev, false, 0, None, max_g17p_comp)?;
        }
        if renders {
            let n_pairs = {
                let mut g = self.inner.lock();
                if large_m5_render { g.want_tvb_promote = true; }
                if g.render_sibling.is_some() { 2 } else { 1 }
            };
            let g17p_rend_blocks = self.g17p_render_need()?;
            for pair in 0..n_pairs {
                self.prepare_render_pair_unlocked(
                    ddev, pair, &render_targets, need_m5_mesh, need_g17p_mesh, max_m5_rend,
                    g17p_rend_blocks,
                )?;
            }
        }
        Ok(prepared_ts)
    }
    fn presize_new_compute_sibling(
        &self, ddev: &AuroraDrmDevice<kernel::drm::Registered>, sc: &mut SksmComputeGraph,
        geom: PoolGeometry,
    ) -> Result {
        if sc.pool_blocks() >= geom.blocks { return Ok(()); }
        let board = crate::chip::m5_board();
        let bytes = geom.backing_bytes()?;
        if SksmPoolLayout::m5_with_blocks(board, false, 0, geom.blocks).total != bytes {
            return Err(EINVAL);
        }
        let obj = GrownObj::new_pool(ddev, &self.fw, &self.vm, bytes as u64)?;
        let pool = SksmPoolLayout::m5_with_blocks(board, false, obj.gva, geom.blocks);
        if let Err(e) = pool.seed_tables(obj.mem()) {
            self.vm.unmap_internal_ranges(&[(obj.gva, obj.bytes)]);
            return Err(e);
        }
        let mut pending = Some(obj);
        let res = sc.install_pool_unlocked(
            self.vm.id, self.vm.asid(), &mut pending, geom.blocks, pool,
        );
        if let Some(unused) = pending {
            self.vm.unmap_internal_ranges(&[(unused.gva, unused.bytes)]);
        }
        match res {
            Ok(Some(old)) => {
                self.vm.unmap_internal_ranges(&[(old.obj.gva, old.obj.bytes)]);
                Ok(())
            }
            Ok(None) => Ok(()),
            Err(e) => Err(e),
        }
    }
    fn presize_new_render_sibling(
        &self, ddev: &AuroraDrmDevice<kernel::drm::Registered>, sr: &mut SksmRenderGraph,
        render_targets: &[(SksmTargetLayout, uapi::drm_aurora_pkt_render)], need_m5_mesh: bool,
        max_m5_rend: Option<PoolGeometry>,
    ) -> Result {
        for (layout, _) in render_targets.iter() {
            let plan = sr.targets
                .plan_growth_unlocked(&self.fw, &self.vm, layout).map_err(|r| r.err)?;
            if let Some(plan) = plan {
                let alloc = plan.allocate(ddev, &self.fw, &self.vm).map_err(|r| r.err)?;
                let mut discard_out = KVec::with_capacity(2, GFP_KERNEL)?;
                sr.targets.install_growth(alloc, None, &mut discard_out);
                for obj in discard_out { obj.discard(&self.vm); }
            }
        }
        if need_m5_mesh && sr.mesh_storage.is_none() {
            let bytes = crate::target::MESH_STORAGE_CHUNKS * crate::target::MESH_STORAGE_CHUNK;
            sr.mesh_storage = Some(GrownObj::new_mesh_storage(ddev, &self.fw, &self.vm, bytes)?);
        }
        if let Some(geom) = max_m5_rend {
            if !sr.plan_pool_holds(&geom) {
                m5_render_pool_fits(&geom)?;
                let bytes = geom.backing_bytes()? as u64;
                let obj = GrownObj::new_render_pool(ddev, &self.fw, &self.vm, bytes)?;
                let pool = SksmPoolLayout::m5_with_blocks(
                    crate::chip::m5_board(), true, obj.gva, geom.blocks,
                );
                let seeded = if pool.total as u64 != bytes { Err(EINVAL) } else {
                    pool.seed_tables(obj.mem())
                };
                if let Err(e) = seeded {
                    self.vm.unmap_internal_ranges(&[(obj.gva, obj.bytes)]);
                    return Err(e);
                }
                let mut pending = Some(obj);
                let res = sr.install_render_pool_unlocked(
                    self.vm.id, self.vm.asid(), &mut pending, geom.blocks, pool,
                );
                if let Some(unused) = pending {
                    self.vm.unmap_internal_ranges(&[(unused.gva, unused.bytes)]);
                }
                match res {
                    Ok(Some(old)) => {
                        self.vm.unmap_internal_ranges(&[(old.obj.gva, old.obj.bytes)]);
                    }
                    Ok(None) => {}
                    Err(e) => return Err(e),
                }
            }
        }
        Ok(())
    }
    fn prepare_sksm_pool_unlocked(
        &self, ddev: &AuroraDrmDevice<kernel::drm::Registered>, render: bool, idx: usize,
        m5_geom: Option<PoolGeometry>, blocks: usize,
    ) -> Result {
        let need = {
            let g = self.inner.lock();
            if g.closed != Closed::Open || self.vm.is_faulted() { return Ok(()); }
            if render {
                let sr = if idx == 0 { g.sksm_render.as_deref() } else {
                    g.render_sibling.as_ref().map(|s| &*s.graph)
                };
                sr.is_some_and(|sr| {
                    m5_geom.map_or(blocks > sr.g17p_pool_blocks(), |gm| !sr.plan_pool_holds(&gm))
                })
            } else {
                let sc = if idx == 0 { g.sksm_compute.as_deref() } else {
                    g.sksm_siblings.get(idx - 1).map(|s| &*s.graph)
                };
                sc.is_some_and(|sc| sc.pool_blocks() < blocks)
            }
        };
        if !need { return Ok(()); }
        let (obj, pool) = if let Some(geom) = m5_geom {
            if render { m5_render_pool_fits(&geom)?; }
            let board = crate::chip::m5_board();
            let bytes = geom.backing_bytes()? as u64;
            if SksmPoolLayout::m5_with_blocks(board, render, 0, geom.blocks).total as u64 != bytes {
                return Err(EINVAL);
            }
            let obj = if render {
                GrownObj::new_render_pool(ddev, &self.fw, &self.vm, bytes)?
            } else { GrownObj::new_pool(ddev, &self.fw, &self.vm, bytes)? };
            let pool = SksmPoolLayout::m5_with_blocks(board, render, obj.gva, geom.blocks);
            if let Err(e) = pool.seed_tables(obj.mem()) {
                self.vm.unmap_internal_ranges(&[(obj.gva, obj.bytes)]);
                return Err(e);
            }
            (obj, pool)
        } else {
            if blocks > crate::rt::G17P_MAX_BLOCKS { return Err(EINVAL); }
            let bytes = SksmPoolLayout::g17p_with_blocks(render, 0, blocks).total as u64;
            let obj = match GrownObj::new_g17p_pool(ddev, &self.fw, &self.vm, bytes) {
                Ok(obj) => obj,
                Err(e) if e == ENOSPC => {
                    let freed = vacate_idle_open_g17p_compute_pools(
                        &self.fw, Some(core::ptr::from_ref(self)), false,
                    ).0;
                    if freed > 0 {
                        GrownObj::new_g17p_pool(ddev, &self.fw, &self.vm, bytes)?
                    } else {
                        return Err(e);
                    }
                }
                Err(e) => return Err(e),
            };
            let pool = SksmPoolLayout::g17p_with_blocks(render, obj.gva, blocks);
            if let Err(e) = pool.seed_tables(obj.mem()) {
                self.vm.unmap_internal_ranges(&[(obj.gva, obj.bytes)]);
                return Err(e);
            }
            (obj, pool)
        };
        let mut pending_obj = Some(obj);
        let deadline =
            fence::now_ns().saturating_add(u64::from(self.wait_timeout_ms()) * 1_000_000);
        let res: Result<Option<GrownPool>> = loop {
            let (step, wait_fence) = {
                let mut g = self.inner.lock();
                if g.closed != Closed::Open || self.vm.is_faulted() { break Ok(None); }
                if render {
                    let slot = if idx == 0 { Some(self.render_stamp_slot.clone()) } else {
                        g.render_sibling.as_ref().map(|s| s.slot.clone())
                    };
                    let sr = if idx == 0 { g.sksm_render.as_deref_mut() } else {
                        g.render_sibling.as_mut().map(|s| &mut *s.graph)
                    };
                    match sr {
                        Some(sr) => (
                            sr.install_render_pool_unlocked(
                                self.vm.id, self.vm.asid(), &mut pending_obj, blocks, pool,
                            ),
                            slot.and_then(|s| s.latest_pending()),
                        ),
                        None => break Ok(None),
                    }
                } else {
                    let slot = if idx == 0 { Some(self.stamp_slot.clone()) } else {
                        g.sksm_siblings.get(idx - 1).map(|s| s.slot.clone())
                    };
                    let sc = if idx == 0 { g.sksm_compute.as_deref_mut() } else {
                        g.sksm_siblings.get_mut(idx - 1).map(|s| &mut *s.graph)
                    };
                    match sc {
                        Some(sc) => (
                            sc.install_pool_unlocked(
                                self.vm.id, self.vm.asid(), &mut pending_obj, blocks, pool,
                            ),
                            slot.and_then(|s| s.latest_pending()),
                        ),
                        None => break Ok(None),
                    }
                }
            };
            match step {
                Ok(old) => break Ok(old),
                Err(e) if e == EAGAIN => {
                    let left_ms = deadline.saturating_sub(fence::now_ns()) / 1_000_000;
                    if left_ms == 0 || !self.fw.is_healthy() { break Err(EAGAIN); }
                    if let Some(f) = wait_fence {
                        if let Err(we) = shim::fence_wait(f.raw(), left_ms.min(50) as u32) {
                            if we == EINTR || we == ERESTARTSYS { break Err(we); }
                        }
                    } else { fsleep(Delta::from_micros(50)); }
                }
                Err(e) => break Err(e),
            }
        };
        let installed = pending_obj.is_none();
        if let Some(unused) = pending_obj {
            self.vm.unmap_internal_ranges(&[(unused.gva, unused.bytes)]);
        }
        if let Some(old) = res? { self.vm.unmap_internal_ranges(&[(old.obj.gva, old.obj.bytes)]); }
        if !render && m5_geom.is_none() && installed {
            self.register_g17p_comp_pool();
            self.fw.arm_sksm_idle_shrink(Delta::from_nanos(COMPUTE_OPEN_IDLE_NS as i64));
        }
        Ok(())
    }
    fn claim_g17p_comp_pool(&self) -> G17pCompPoolClaim<'_> {
        self.g17p_comp_pool_claimed.fetch_add(1, Ordering::AcqRel);
        G17pCompPoolClaim(&self.g17p_comp_pool_claimed)
    }
    fn register_g17p_comp_pool(&self) {
        let mut owners = self.fw.g17p_comp_pool_owners().lock();
        let me = core::ptr::from_ref(self);
        if !owners.iter().any(|o| core::ptr::eq(o.0, me)) {
            let _ = owners.push_within_capacity(SiblingOwner(me));
        }
    }
    fn unclaim_g17p_comp_pool(&self) {
        let me = core::ptr::from_ref(self);
        self.fw.g17p_comp_pool_owners().lock().retain(|o| !core::ptr::eq(o.0, me));
    }
    #[allow(clippy::too_many_arguments)]
    fn prepare_render_pair_unlocked(
        &self, ddev: &AuroraDrmDevice<kernel::drm::Registered>, pair: usize,
        render_targets: &[(SksmTargetLayout, uapi::drm_aurora_pkt_render)], need_m5_mesh: bool,
        need_g17p_mesh: bool, max_m5_rend: Option<PoolGeometry>, g17p_rend_blocks: usize,
    ) -> Result {
        let is_m5 = self.spec.is_m5_family();
        let has_retired = {
            let g = self.inner.lock();
            if g.closed != Closed::Open || self.vm.is_faulted() { return Ok(()); }
            let sr = match pair {
                0 => g.sksm_render.as_deref(),
                _ => g.render_sibling.as_ref().map(|s| &*s.graph),
            };
            sr.is_some_and(|sr| sr.targets.has_retired())
        };
        if has_retired {
            let mut swept = KVec::with_capacity(8, GFP_KERNEL)?;
            {
                let mut g = self.inner.lock();
                let sr = match pair {
                    0 => g.sksm_render.as_deref_mut(),
                    _ => g.render_sibling.as_mut().map(|s| &mut *s.graph),
                };
                if let Some(sr) = sr {
                    if sr.targets.has_retired() {
                        let (ta, fs) = sr.support_stamps();
                        sr.targets.take_retired(ta, fs, &mut swept);
                    }
                }
            }
            for obj in swept { obj.discard(&self.vm); }
        }
        for (layout, cmd_render) in render_targets.iter() {
            let plan = {
                let g = self.inner.lock();
                if g.closed != Closed::Open || self.vm.is_faulted() { return Ok(()); }
                let sr = match pair {
                    0 => g.sksm_render.as_deref(),
                    _ => g.render_sibling.as_ref().map(|s| &*s.graph),
                };
                match sr {
                    Some(sr) => sr.targets.plan_growth_unlocked(&self.fw, &self.vm, layout),
                    None => return Ok(()),
                }
            };
            let plan = match plan {
                Ok(Some(p)) => p,
                Ok(None) => continue,
                Err(r) => {
                    self.fw.warn_render_target(
                        r.err,
                        cmd_render,
                        &shim::RenderTargetBytes {
                            tilemap: layout.tilemap, record: layout.record, tpc: layout.tpc,
                            need: r.need, avail: r.avail,
                        },
                    );
                    return Err(r.err);
                }
            };
            let alloc = match plan.allocate(ddev, &self.fw, &self.vm) {
                Ok(a) => a,
                Err(r) => {
                    self.fw.warn_render_target(
                        r.err,
                        cmd_render,
                        &shim::RenderTargetBytes {
                            tilemap: layout.tilemap, record: layout.record, tpc: layout.tpc,
                            need: r.need, avail: r.avail,
                        },
                    );
                    return Err(r.err);
                }
            };
            let mut discard_out = KVec::with_capacity(2, GFP_KERNEL)?;
            let leftover = {
                let mut g = self.inner.lock();
                let sr = match pair {
                    0 => g.sksm_render.as_deref_mut(),
                    _ => g.render_sibling.as_mut().map(|s| &mut *s.graph),
                };
                if let Some(sr) = sr {
                    let busy = if sr.is_drained() { None } else { sr.last_target_stamp };
                    sr.targets.install_growth(alloc, busy, &mut discard_out);
                    None
                } else { Some(alloc) }
            };
            if let Some(alloc) = leftover { alloc.discard(&self.vm); }
            for obj in discard_out { obj.discard(&self.vm); }
        }
        if need_m5_mesh {
            let need_alloc = {
                let g = self.inner.lock();
                let sr = match pair {
                    0 => g.sksm_render.as_deref(),
                    _ => g.render_sibling.as_ref().map(|s| &*s.graph),
                };
                sr.is_some_and(|sr| sr.mesh_storage.is_none())
            };
            if need_alloc {
                let bytes = crate::target::MESH_STORAGE_CHUNKS * crate::target::MESH_STORAGE_CHUNK;
                let storage = GrownObj::new_mesh_storage(ddev, &self.fw, &self.vm, bytes)?;
                let leftover = {
                    let mut g = self.inner.lock();
                    let sr = match pair {
                        0 => g.sksm_render.as_deref_mut(),
                        _ => g.render_sibling.as_mut().map(|s| &mut *s.graph),
                    };
                    match sr {
                        Some(sr) if sr.mesh_storage.is_none() => {
                            sr.mesh_storage = Some(storage);
                            None
                        }
                        _ => Some(storage),
                    }
                };
                if let Some(storage) = leftover { storage.discard(&self.vm); }
            }
        }
        self.prepare_tvb_unlocked(ddev, pair, need_g17p_mesh)?;
        if is_m5 {
            if let Some(geom) = max_m5_rend {
                self.prepare_sksm_pool_unlocked(ddev, true, pair, Some(geom), geom.blocks)?;
            }
        } else if g17p_rend_blocks > 0 {
            self.prepare_sksm_pool_unlocked(ddev, true, pair, None, g17p_rend_blocks)?;
        }
        Ok(())
    }
    fn prepare_tvb_unlocked(
        &self, ddev: &AuroraDrmDevice<kernel::drm::Registered>, pair: usize, mesh: bool,
    ) -> Result {
        let is_m5 = self.spec.is_m5_family();
        let generation = self.fw.reset_generation();
        let (growth, token, blocks, want, blk_bytes, stride, before, strict) = {
            let mut g = self.inner.lock();
            let in_flight = match pair {
                0 => self.render_stamp_slot.in_flight(),
                _ => g.render_sibling.as_ref().map_or(0, |s| s.slot.in_flight()),
            };
            let want_tvb = g.want_tvb_promote;
            let Ok(sr) = g.render_graph(pair) else { return Ok(()); };
            let (target, idle) = if is_m5 {
                if sr.submitted == 0 || in_flight != 0 { return Ok(()); }
                let target = if let Some(target) = sr.idle_heap_target() {
                    target
                } else {
                    let promo_target = 77usize.min(sr.pb_layout.slots / 3);
                    let cur_grown = sr.tvb_growth.try_lock().map_or(promo_target, |tg| tg.grown);
                    let promoted = sr.tvb_blocks + cur_grown >= promo_target;
                    if m5_tvb_should_promote(
                        want_tvb,
                        promoted,
                        sr.submitted,
                        in_flight,
                        || {
                            sr.tvb_deferred.is_some_and(|t| {
                                Instant::<Monotonic>::now() - t < TVB_GROWTH_RETRY
                            })
                        },
                        || sr.is_drained(),
                    ) {
                        promo_target
                    } else { return Ok(()); }
                };
                (target, true)
            } else {
                let target = if mesh { G17P_MESH_TVB_BLOCKS } else if sr.is_v26b123 {
                    return Ok(());
                } else if let Some(target) = sr.g17p_auto_tvb_target() {
                    target
                } else { return Ok(()); };
                let TvbStep::Grow { idle } = sr.tvb_growth(ddev, target, mesh) else {
                    return Ok(());
                };
                (target, idle)
            };
            let guard = sr.tvb_growth.lock();
            let blocks = sr.tvb_blocks + guard.grown;
            if blocks >= target { return Ok(()); }
            let before = if is_m5 {
                let inventory = sr.m5_inventory();
                if target > sr.pb_layout.slots / 3
                    || !sr.pb_layout.m5_idle_inventory(inventory, blocks) {
                    return Ok(());
                }
                Some(inventory)
            } else { None };
            (
                sr.tvb_growth.clone(), sr.pb_token, blocks, target - blocks, sr.tvb_blk_bytes,
                sr.tvb_stride, before, mesh && idle && !is_m5,
            )
        };
        let mut made = PendingExtensions { vm: &self.vm, exts: KVec::new() };
        let mut added = KVec::new();
        let admitted = |bytes| {
            ddev.registration_data_with(|reg| {
                let limit = reg.ledger.device_limit();
                limit == 0 || reg.ledger.device_used().saturating_add(bytes) <= limit - limit / 8
            })
        };
        let prepared = (|| -> Result {
            let count = want.div_ceil(TVB_EXTENSION_BLOCKS);
            growth.lock().exts.reserve(count, GFP_KERNEL)?;
            made.exts.reserve(count, GFP_KERNEL)?;
            added.reserve(want, GFP_KERNEL)?;
            tvb_chunks(want, !strict, |n| {
                let allocate = if is_m5 {
                    let bytes = (n * blk_bytes) as u64;
                    if !admitted(bytes) { return Err(ENOMEM); }
                    GrownObj::new_m5_blocks
                } else { GrownObj::new_blocks };
                let ext = allocate(ddev, &self.fw, &self.vm, n, blk_bytes, stride)?;
                let gva = ext.gva;
                if let Err(PushError(ext)) = made.exts.push_within_capacity(ext) {
                    ext.discard(&self.vm);
                    return Err(EIO);
                }
                for i in 0..n as u64 {
                    added.push_within_capacity(gva + i * stride).map_err(|_| EIO)?;
                }
                Ok(())
            })
        })();
        let mut g = self.inner.lock();
        if g.closed != Closed::Open || self.vm.is_faulted() { return Ok(()); }
        let Ok(sr) = g.render_graph(pair) else { return Ok(()); };
        if sr.pb_token != token || !Arc::ptr_eq(&growth, &sr.tvb_growth) { return Ok(()); }
        let mut guard = growth.lock();
        let idle = sr.is_drained();
        let installed = prepared.and_then(|()| {
            let _gate = self.fw.kick_gate(true)?.ok_or(EAGAIN)?;
            if !self.fw.is_healthy() || self.fw.reset_generation() != generation
                || sr.tvb_blocks + guard.grown != blocks {
                return Err(EAGAIN);
            }
            if !idle && !admitted(0) { return Err(ENOMEM); }
            if let Some(inventory) = before {
                if !idle || sr.m5_inventory() != inventory { return Err(EAGAIN); }
                sr.install_idle_heap(blocks, added.iter().copied(), inventory[2] as usize);
                // SAFETY: aligned control word of the drained graph under the kick gate.
                unsafe {
                    let reset = sr.pb_graph.cpu.add(SksmRenderGraph::M5_PB_RESET);
                    core::ptr::write_volatile(reset.cast(), 1u32.to_le());
                }
                shim::dsb_sy();
            } else { sr.install_tvb_growth(blocks, &added, idle)?; }
            made.commit(&mut guard, added.len());
            Ok(())
        });
        if should_defer_tvb(&installed, added.len(), want) {
            sr.tvb_deferred = Some(Instant::<Monotonic>::now());
        }
        if strict && idle { installed?; }
        Ok(())
    }
    fn reclaim_render_siblings(&self) {
        type Reclaimed = (RenderSibling, Arc<Vm>, Arc<Firmware>);
        let mut reclaimed: [Option<Reclaimed>; crate::fw::SKSM_RENDER_GRAPH_SLOTS] =
            [const { None }; crate::fw::SKSM_RENDER_GRAPH_SLOTS];
        let mut reclaimed_len = 0usize;
        {
            let mut owners = self.fw.render_sibling_owners().lock();
            for bound in [false, true] {
                let mut i = 0;
                while i < owners.len() && self.fw.render_pair_demand(owners.len())
                        > crate::fw::SKSM_RENDER_GRAPH_SLOTS {
                    // SAFETY: a queue in the list stays alive while it is there (`SiblingOwner`),
                    // and the list's lock is held.
                    let q = unsafe { &*owners[i].0 };
                    let taken = match q.inner.try_lock() {
                        Some(mut g)
                            if g.render_sibling.is_some() == bound && !q.render_busy(&g, 1) => {
                            g.render_sibling_claimed = false;
                            g.last_fs_kick[1] = None;
                            g.render_order[1] = 0;
                            g.forget_live(1, q.spec.render_pairs());
                            Some((g.render_sibling.take(), q.vm.clone(), q.fw.clone()))
                        }
                        _ => None,
                    };
                    let Some((sib, vm, fw)) = taken else {
                        i += 1;
                        continue;
                    };
                    owners.swap_remove(i);
                    if let Some(sib) = sib {
                        if let Some(dst) = reclaimed.get_mut(reclaimed_len) {
                            *dst = Some((sib, vm, fw));
                            reclaimed_len += 1;
                        }
                    }
                }
            }
        }
        for (mut sib, vm, fw) in reclaimed.into_iter().flatten() {
            if Self::release_sksm_render_of(&fw, &vm, sib.graph, &sib.slot, &mut sib.claim, false) {
                vm.note_quarantine();
            }
            sib.slot.drain_retired_timestamps();
        }
    }
    fn build_compute_sibling(
        &self, ddev: &AuroraDrmDevice<kernel::drm::Registered>, claim: QuotaClaim,
    ) -> Result<ComputeSibling> {
        let qid = self.fw.alloc_qid()?;
        let slot = match Arc::pin_init(StampSlot::new(qid, self.vm.status_page_ptr()), GFP_KERNEL) {
            Ok(slot) => slot,
            Err(e) => { self.fw.free_qid(qid); return Err(e); }
        };
        slot.set_usage(self.usage.clone());
        slot.set_allowance(self.stamp_slot.allowance_ms());
        let graph = match SksmComputeGraph::checkout_or_create(
            ddev, &self.fw, &self.vm, self.spec, qid, &self.policy, self.owner_pid,
            self.sksm_ctx()?, &slot,
        ) {
            Ok(graph) => graph,
            Err(e) => {
                self.fw.finish_slot(qid);
                self.fw.free_qid(qid);
                return Err(e);
            }
        };
        Ok(ComputeSibling { graph, slot, claim: Some(claim) })
    }
    fn unbuild_compute_sibling(&self, mut sib: ComputeSibling) {
        let qid = sib.graph.qid;
        if !self.release_sksm_compute(sib.graph, &sib.slot, &mut sib.claim, false) {
            self.fw.free_qid(qid);
        }
    }
    fn sksm_ctx(&self) -> Result<&Arc<SksmContext>> { self.sksm_ctx.as_ref().ok_or(ENODEV) }
    fn release_context(
        &self, used: bool, failed: bool, drained: impl Fn() -> bool,
        acks_pending: impl Fn(&Firmware) -> bool,
    ) {
        let Some(ctx) = self.sksm_ctx.as_ref() else { return; };
        if used { ctx.note_published(); }
        if !ctx.published.load(Ordering::Relaxed) || ctx.killed() || failed { return; }
        let mut done = false;
        for _ in 0..10000 {
            if !self.fw.is_healthy() { return; }
            if drained() { done = true; break; }
            fsleep(Delta::from_micros(50));
        }
        self.fw.post_channel_error_acks();
        if !done || acks_pending(&self.fw) { return; }
        ctx.release_scheduler_state((u64::from(self.qid) + 1) | (1u64 << 62));
    }
    fn wait_graph_drained(fw: &Firmware, mut is_drained: impl FnMut() -> bool) -> bool {
        if is_drained() { return true; }
        if fw.is_healthy() {
            for _ in 0..10000 {
                if is_drained() { return true; }
                if !fw.is_healthy() { break; }
                fsleep(Delta::from_micros(50));
            }
        }
        false
    }
    fn release_sksm_compute(
        &self, mut sc: KBox<SksmComputeGraph>, slot: &StampSlot, claim: &mut Option<QuotaClaim>,
        failed: bool,
    ) -> bool {
        let qid = sc.qid;
        let drained = Self::wait_graph_drained(&self.fw, || sc.is_drained() && sc.pool_settled());
        self.vm.release_sksm_wns_of(slot);
        sc.stamp_base = slot.current_stamp();
        self.fw.post_channel_error_acks();
        let route = graph_release(
            self.fw.is_healthy(), self.fw.stopped(), drained,
            self.fw.channel_ack_pending(&[qid], true), sc.ctx.killed(), failed,
            !sc.is_m5 && slot.traversal_running(),
        );
        let quarantine = match route {
            GraphRelease::Release if sc.submitted == 0 => {
                self.fw.finish_slot(qid);
                sc.restore_default_pool();
                sc.unbind_vm(&self.vm);
                self.fw.return_sksm_comp_graph(sc);
                return false;
            }
            GraphRelease::Release => {
                sc.ctx.note_published();
                if !sc.pool_used || sc.ctx.release_freelist(sc.fl_gen, sc.fl_slot) {
                    self.fw.finish_slot(qid);
                    sc.reset_for_pool();
                    sc.unbind_vm(&self.vm);
                    drop(sc.ctx.consumed());
                    self.fw.return_sksm_comp_graph(sc);
                    self.fw.release_killed_sched_page(qid);
                    return false;
                }
                (true, true)
            }
            GraphRelease::Quarantine { kill } => (kill, drained),
            GraphRelease::Free => {
                self.fw.finish_slot(qid);
                sc.unbind_vm(&self.vm);
                drop(sc);
                return false;
            }
        };
        let (kill, log_drained) = quarantine;
        sc.kill_cookie = sc.ctx.kill(
            (u64::from(qid) + 1) | (sc.submitted.wrapping_add(1) << 16), kill, failed,
        );
        self.fw.log_sksm_quarantine(
            "compute", qid, self.vm.asid(), log_drained, sc.submitted,
            sc.item_prod, sc.read_item_done(),
        );
        sc.quarantine_rgen = self.fw.reset_generation();
        sc.pinned_vm = Some(self.vm.clone());
        sc.quarantine_claim = claim.take();
        self.fw.quarantine_sksm_comp_graph(sc);
        true
    }
    fn release_sksm_render(
        &self, sr: KBox<SksmRenderGraph>, slot: &StampSlot, claim: &mut Option<QuotaClaim>,
        failed: bool,
    ) -> bool { Self::release_sksm_render_of(&self.fw, &self.vm, sr, slot, claim, failed) }
    fn release_sksm_render_of(
        fw: &Arc<Firmware>, vm: &Arc<Vm>, mut sr: KBox<SksmRenderGraph>, slot: &StampSlot,
        claim: &mut Option<QuotaClaim>, failed: bool,
    ) -> bool {
        let drained = Self::wait_graph_drained(fw, || sr.is_drained());
        sr.unpublish_tvb();
        vm.release_sksm_wns_of(slot);
        sr.stamp_base = slot.current_stamp();
        let slot_id = sr.slot_id;
        fw.post_channel_error_acks();
        let route = graph_release(
            fw.is_healthy(), fw.stopped(), drained, fw.channel_ack_pending(&sr.qids(), true),
            sr.ctx.killed(), failed, false,
        );
        let quarantine = match route {
            GraphRelease::Release if !sr.queues_published() => {
                fw.finish_slot(sr.fs_qid);
                sr.unbind_vm(vm);
                fw.return_sksm_render_graph(slot_id, Some(sr));
                return false;
            }
            GraphRelease::Release => {
                sr.ctx.note_published();
                if !sr.plan_pool_used || sr.ctx.release_freelist(sr.fl_gen, sr.fl_slot) {
                    fw.finish_slot(sr.fs_qid);
                    sr.reset_for_pool(fw);
                    sr.unbind_vm(vm);
                    drop(sr.ctx.consumed());
                    let qids = sr.qids();
                    fw.return_sksm_render_graph(slot_id, Some(sr));
                    for qid in qids { fw.release_killed_sched_page(qid); }
                    return false;
                }
                (true, true)
            }
            GraphRelease::Quarantine { kill } => (kill, drained),
            GraphRelease::Free => {
                fw.finish_slot(sr.fs_qid);
                sr.unbind_vm(vm);
                drop(sr);
                fw.return_sksm_render_graph(slot_id, None);
                return false;
            }
        };
        let (kill, log_drained) = quarantine;
        sr.kill_cookie = sr.ctx.kill(
            (u64::from(sr.fs_qid) + 1) | (sr.submitted.wrapping_add(1) << 16) | (1u64 << 63), kill,
            failed,
        );
        let (d_ta, d_fs) = sr.read_pair_done();
        fw.log_sksm_quarantine(
            "render", sr.fs_qid, vm.asid(), log_drained, sr.submitted,
            (sr.ta_item_prod << 16) | (sr.fs_item_prod & 0xffff),
            (d_ta << 16) | (d_fs & 0xffff),
        );
        sr.quarantine_rgen = fw.reset_generation();
        sr.pinned_vm = Some(vm.clone());
        sr.quarantine_claim = claim.take();
        fw.quarantine_sksm_render_graph(slot_id, sr);
        true
    }
    pub(crate) fn destroy(&self) { self.inner.lock().destroyed = true; }
    fn release_held(&self, held: Held) -> Released {
        let Held {
            comp_pipe, sksm_comp, sksm_siblings, sksm_rend, rend_sib, mut qid_claim, mut rend_claim,
        } = held;
        let mut keep_qid_quarantined = false;
        let mut quarantined_vm = false;
        if let Some(mut pipe) = comp_pipe {
            // SAFETY: offsets lie within `fw_scratch` (`CL_PIPE_SCRATCH_BYTES` = 0x5000).
            let drained = unsafe {
                self.fw.classic_qstate_idle(
                    pipe.fw_scratch.cpu.add(CL_QSTATE_OFF),
                    pipe.fw_scratch.cpu.add(CL_USER_STAMP_OFF), pipe.last_target,
                )
            };
            pipe.stamp_base = self.stamp_slot.current_stamp();
            if drained {
                self.fw.finish_slot(self.event_id);
                self.fw.return_classic_comp_pipe(pipe);
            } else {
                keep_qid_quarantined = true;
                quarantined_vm = true;
                self.fw.quarantine_classic_comp_pipe(pipe, self.vm.clone(), qid_claim.take());
            }
        } else {
            if self.fw.is_classic_recovering() {
                for _ in 0..12_000 {
                    if !self.fw.is_classic_recovering() || !self.fw.is_healthy() { break; }
                    fsleep(Delta::from_millis(1));
                }
            }
            let failed = sksm_siblings.iter()
                .any(|s| s.graph.fault_pending(s.slot.compute_fault())) || sksm_comp
                    .as_deref().is_some_and(|g| g.fault_pending(self.stamp_slot.compute_fault()));
            {
                let comps = || {
                    Iterator::chain(sksm_siblings.iter().map(|s| &*s.graph), sksm_comp.as_deref())
                };
                let rends =
                    || Iterator::chain(rend_sib.iter().map(|s| &*s.graph), sksm_rend.as_deref());
                self.release_context(
                    comps().any(|g| g.submitted > 0) || rends().any(|g| g.queues_published()),
                    failed,
                    || comps().all(|g| g.is_drained() && g.pool_settled())
                        && rends().all(|g| g.is_drained()),
                    |fw| {
                        comps().any(|g| fw.channel_ack_pending(&[g.qid], true))
                            || rends().any(|g| fw.channel_ack_pending(&g.qids(), true))
                    },
                );
            }
            for mut sib in sksm_siblings {
                let qid = sib.graph.qid;
                let kept = self.release_sksm_compute(sib.graph, &sib.slot, &mut sib.claim, failed);
                sib.slot.drain_retired_timestamps();
                if !kept { self.fw.free_qid(qid); }
                quarantined_vm |= kept;
            }
            if let Some(sc) = sksm_comp {
                keep_qid_quarantined =
                    self.release_sksm_compute(sc, &self.stamp_slot, &mut qid_claim, failed);
                quarantined_vm |= keep_qid_quarantined;
            }
            if let Some(mut sib) = rend_sib {
                quarantined_vm |=
                    self.release_sksm_render(sib.graph, &sib.slot, &mut sib.claim, failed);
                sib.slot.drain_retired_timestamps();
            }
            if let Some(sr) = sksm_rend {
                quarantined_vm |=
                    self.release_sksm_render(sr, &self.render_stamp_slot, &mut rend_claim, failed);
            }
        }
        Released { keep_qid: keep_qid_quarantined, quarantined_vm, qid_claim, rend_claim }
    }
    fn finish_held(&self, released: Released) {
        let Released { keep_qid, qid_claim, rend_claim, .. } = released;
        if !keep_qid { self.fw.free_qid(self.qid); }
        if !self.spec.is_classic() {
            self.fw.arm_sksm_idle_shrink(SKSM_GRAPH_IDLE_SHRINK);
            self.fw.note_sksm_queue(false);
        }
        drop(rend_claim);
        drop(qid_claim);
    }
    fn close_for_open_client(&self) -> Option<Next> {
        let g17p = !self.spec.is_classic() && !self.spec.is_m5_family();
        let vm_failed = self.vm.is_faulted();
        if !g17p || !vm_failed { return None; }
        let held = {
            let mut g = self.inner.lock();
            let open = !g.destroyed && g.worker.is_some() && g.closed == Closed::Open;
            let holds = g.sksm_compute.is_some() || g.sksm_render.is_some()
                || !g.sksm_siblings.is_empty() || g.render_sibling.is_some();
            match failed_open_owner(
                g17p, vm_failed, open, holds, self.fw.is_healthy(), self.fw.is_classic_recovering(),
            ) {
                OpenOwner::Keep => return None,
                OpenOwner::Later => return Some(Next::Later),
                OpenOwner::Close => {}
            }
            if !g.closed.close(true) { return None; }
            g.mesh_ticket = [None, None];
            g.take_held()
        };
        self.cancel_backlog(EIO);
        self.unclaim_g17p_comp_pool();
        let released = self.release_held(held);
        let quarantined = released.quarantined_vm;
        if quarantined { self.vm.note_quarantine(); }
        self.finish_held(released);
        self.fw.note_closed_for_open_client(
            self.qid, self.vm.asid(), self.fw.reset_generation(), quarantined,
        );
        None
    }
}

#[pinned_drop]
impl PinnedDrop for Queue {
    fn drop(self: Pin<&mut Self>) {
        let saved = self.pending_kick.lock().take();
        if let Some(saved) = saved { self.abandon_kick(saved); }
        self.close_backlog();
        self.unclaim_render_sibling();
        self.unclaim_g17p_comp_pool();
        let of = self.out_fence.swap(core::ptr::null_mut(), Ordering::AcqRel);
        // SAFETY: `out_fence` holds only `OutFence::into_raw` pointers, owned by the slot.
        drop(unsafe { shim::OutFence::from_raw(of) });
        let held = {
            let mut g = self.inner.lock();
            g.closed.close(false).then(|| g.take_held())
        };
        let released = held.map(|held| self.release_held(held));
        self.progress_timeline.detach();
        self.stamp_slot.drain_retired_timestamps();
        self.render_stamp_slot.drain_retired_timestamps();
        if self.spec.is_classic() { self.vm.drain_classic_render_timestamps(); }
        {
            let mut sib_slots: [Option<Arc<StampSlot>>; COMPUTE_CHANNELS_MAX + 1] =
                [const { None }; COMPUTE_CHANNELS_MAX + 1];
            {
                let g = self.inner.lock();
                let mut idx = 0usize;
                for sib in g.sksm_siblings.iter() {
                    if let Some(dst) = sib_slots.get_mut(idx) {
                        *dst = Some(sib.slot.clone());
                        idx += 1;
                    }
                }
                if let Some(sib) = g.render_sibling.as_ref() {
                    if let Some(dst) = sib_slots.get_mut(idx) {
                        *dst = Some(sib.slot.clone());
                    }
                }
            }
            for slot in sib_slots.into_iter().flatten() { slot.drain_retired_timestamps(); }
        }
        crate::shim::vma_revoke(self.progress_bo.as_raw(), self.owner_file);
        crate::shim::vma_revoke(self.ring_bo.as_raw(), self.owner_file);
        self.vm.note_asid_fence(self.fw.control_fence());
        Vm::note_queue_detached(&self.vm, released.as_ref().is_some_and(|r| r.quarantined_vm));
        if let Some(released) = released { self.finish_held(released); }
    }
}

#[kernel::macros::kunit_tests(aurora_render_overlap)]
mod render_overlap_tests {
    use super::*;
    #[test]
    fn test_upper_half_render_hazard() {
        let mut live = KVVec::new();
        assert!(live.resize(64, None, GFP_KERNEL).is_ok());
        let mut ranges = ring::Attachments { ranges: [(0, 0); ring::MAX_ATTACHMENTS], count: 1 };
        ranges.ranges[0] = (0x1000, 0x2000);
        let footprint = Footprint { ranges, whole: false };
        let kick = (7, 105);
        live[33] = Some(LiveRender { stamp: 33, seq: 33, ord: 33, fs_kick: kick, footprint });
        let lookup = |pairs, retired, pair, after| {
            find_live_render_overlap(&live, pairs, retired, &footprint, pair, after)
        };
        let pending = [32, u64::MAX];
        assert_eq!(lookup(1, pending, Some(0), 32), Some((0, kick, 33)));
        assert_eq!(lookup(1, pending, None, 32), Some((0, kick, 33)));
        assert_eq!(lookup(1, pending, Some(0), 33), None);
        assert_eq!(lookup(1, [33, u64::MAX], Some(0), 32), None);
        assert_eq!(lookup(2, [0, 32], Some(0), 32), None);
        assert_eq!(lookup(2, [0, 32], Some(1), 32), Some((1, kick, 33)));
    }
    #[test]
    fn test_tvb_defer_ignores_eagain_race() {
        assert!(!should_defer_tvb(&Ok(()), 20, 20));
        assert!(!should_defer_tvb(&Err(EAGAIN), 20, 20));
        assert!(should_defer_tvb(&Ok(()), 10, 20));
        assert!(should_defer_tvb(&Err(ENOMEM), 20, 20));
        assert!(should_defer_tvb(&Err(ENOSPC), 20, 20));
    }
}

#[kernel::macros::kunit_tests(aurora_kick_outputs)]
mod kick_output_tests {
    use super::*;
    #[test]
    fn m5_usage_records_are_private() {
        let support = 0x1_0000;
        let state = support + PAGE_SIZE as u64;
        let mut end = support + SKSM_SUPPORT_STAMP_OFF as u64 + 64;
        for slot in 0..SKSM_RENDER_SLOTS_MAX {
            let (off, [ta, fs]) = m5_render_usage(support, slot);
            assert_eq!(ta, support + off as u64);
            assert!(ta >= end);
            assert_eq!(fs, ta + 64);
            end = fs + 64;
            assert!(end <= state);
            for clusters in [2, 4, 8] {
                let (t, f, _) = sksm_state_pages(true, clusters);
                let base = state + (slot * SKSM_STATE_SLOT_STRIDE) as u64;
                assert!(end <= base + t as u64 && end <= base + f as u64);
            }
        }
    }
    #[test]
    fn test_m5_render_overlap() {
        let mut cmd = DecodedCmd::zeroed();
        cmd.attachments.count = 1;
        cmd.attachments.ranges[0] = (0x4000, 0x8000);
        cmd.render.render_flags = uapi::drm_aurora_render_flags_DRM_AURORA_RENDER_WHOLE_ATTACHMENTS;
        let fp = Footprint::of(&cmd);
        assert!(fp.is_some());
        let Some(whole) = fp else { return };
        let split = Footprint { whole: false, ..whole };
        let entry = |stamp, footprint| {
            Some(LiveRender { stamp, seq: stamp, ord: stamp, fs_kick: (7, stamp), footprint })
        };
        let live = [entry(2, whole), entry(1, split)];
        assert!(!render_covered(&cmd));
        assert_eq!(prior_fragment(&live, &whole, 1, 3, true), None);
        assert_eq!(prior_fragment(&live, &whole, 0, 3, true), Some((7, 1)));
        assert_eq!(prior_fragment(&live, &split, 0, 3, true), Some((7, 2)));
        assert_eq!(prior_fragment(&live, &whole, 1, 3, false), Some((7, 2)));
        cmd.render.frag_prior_render = 1;
        assert!(render_covered(&cmd));
        cmd.render.frag_prior_render = 0;
        cmd.render.ta_prior_render = 1;
        assert!(render_covered(&cmd));
        assert!(!promote_frag_compute_to_ta(false, 2, true));
        assert!(!promote_frag_compute_to_ta(true, 1, false));
        assert!(!promote_frag_compute_to_ta(true, 1, true));
        assert!(!promote_frag_compute_to_ta(true, 2, false));
        assert!(promote_frag_compute_to_ta(true, 2, true));
    }
    fn retry_timeline() -> Result<bool> {
        let timeline = SyncObj::new_kunit()?;
        let slot = Arc::pin_init(
            StampSlot::new_with_base(0, 0, core::ptr::null_mut()), GFP_KERNEL,
        )?;
        let (published, stamp) = slot.push(true)?;
        let mut outputs = KickOutputs::default();
        outputs.stack[0] = Some((
            timeline.clone(), uapi::drm_aurora_sync_type_DRM_AURORA_SYNC_TIMELINE_SYNCOBJ, 1,
            Some(FenceChain::new()?),
        ));
        outputs.len = 1;
        outputs.published = true;
        let request = uapi::drm_aurora_kick {
            prod_bytes: 32, out_sync_count: 1, ..Default::default()
        };
        let mut saved = PendingKick {
            caller: ARef::from(&**kernel::current!()), request, outputs,
            fence: Some(shim::OutFence::new().ok_or(ENOMEM)?),
        };
        if !saved.matches(&request) || timeline.fence_get().is_some() { return Ok(false); }
        let another = uapi::drm_aurora_kick { prod_bytes: 64, ..request };
        if saved.matches(&another) { return Ok(false); }
        let failed = saved.fence.take().ok_or(EINVAL)?.arm(&[published.raw()], Some(EIO));
        saved.outputs.attach(failed.clone(), None)?;
        let point = timeline.fence_get().ok_or(EINVAL)?.chain_find_seqno(1)?.ok_or(EINVAL)?;
        if shim::fence_is_signaled(point.raw()) { return Ok(false); }
        slot.retire_hardirq(stamp, 1);
        Ok(shim::fence_is_signaled(point.raw())
            && shim::fence_error(failed.raw()) == EIO.to_errno())
    }
    #[test]
    fn test_g17p_partial_replay_reselects_before_sleep() {
        let gate = shim::fence_stub();
        assert!(matches!(blocked_next(Some(&gate), KeepReason::Replay, true), Next::Done));
        assert!(matches!(blocked_next(Some(&gate), KeepReason::Replay, false), Next::Wait(_)));
        assert!(matches!(blocked_next(None, KeepReason::Replay, false), Next::Done));
        assert!(matches!(blocked_next(None, KeepReason::Room, false), Next::Retry));
    }
    #[test]
    fn test_partial_kick_timeline_waits_for_published_prefix_on_error() {
        assert!(matches!(retry_timeline(), Ok(true)));
    }
}
