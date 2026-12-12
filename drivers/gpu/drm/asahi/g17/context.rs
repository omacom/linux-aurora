// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! Logical queue ownership of scheduler, QoS and work-state identities.
//!
//! Installed bindings retain this context until replacement is acknowledged.
//! A job keeps its work-state lease through exact retirement, even if its error
//! fence has already been signalled. Context-local accounting never waits for GPU work.

mod identity;
use super::{
    freelist::{RenderClaim, RenderId, RenderIds, RenderPool},
    fw::{context as fw, queue::Policy},
    object::{Allocator, CpuMap, Exposure, Family, KernelObject, Pool, PooledObject, ReturnMark},
    status::VmStatus,
};
use crate::mmu::{self, ExecutionContext, Vm, UAT_PGSZ};
use core::sync::atomic::{fence, AtomicBool, AtomicU32, AtomicU64, AtomicU8, AtomicUsize, Ordering};
use identity::{Order, OrderWake, RenderSlots, WorkStates, FREE, NODE_STRIDE, STATE_COUNT};

/// Both of a context's render channels are bound to other pairs whose publications have not
/// all retired: the publisher waits for that retirement.
pub(crate) const RENDER_CHANNEL_PENDING: Error = ERECALLCONFLICT;
use super::job::Engine;
use kernel::{
    new_condvar, new_mutex,
    prelude::*,
    sync::{Arc, CondVar, CondVarTimeoutResult, Mutex},
};

const QOS_IDS: usize = 128;

struct QosState {
    used: u128,
    /// Released IDs whose firmware QoS rows still need clearing.
    released: u128,
    /// When each ID was last returned; reuse takes the one returned longest ago.
    returns: [u64; QOS_IDS],
    /// Firmware progress a returned ID waits for (see `channel::control_fence`).
    fences: [u64; QOS_IDS],
    clock: u64,
}

/// QoS IDs belong to one device; the two lowest values are reserved. Queue records name a
/// published context by its QoS ID, so an ID follows the context's execution identity:
/// held while any record names it, then fenced and reused oldest first.
#[pin_data]
pub(crate) struct QosIds {
    waiters: Option<Arc<super::availability::Availability>>,
    #[pin]
    state: Mutex<QosState>,
}
impl QosIds {
    #[cfg(CONFIG_KUNIT = "y")]
    pub(crate) fn new() -> Result<Arc<Self>> {
        Self::with_waiters(None)
    }
    pub(crate) fn with_waiters(
        waiters: Option<Arc<super::availability::Availability>>,
    ) -> Result<Arc<Self>> {
        Arc::pin_init(
            pin_init!(Self {
                waiters,
                state <- new_mutex!(
                    QosState { used: 3, released: 0, returns: [0; QOS_IDS], fences: [0; QOS_IDS], clock: 0 },
                    "G17 QoS IDs"
                )
            }),
            GFP_KERNEL,
        )
    }
    /// Whether at least one QoS ID is free, without reserving it.
    pub(super) fn has_room(&self) -> bool {
        self.state.lock().used != u128::MAX
    }
    pub(super) fn acquire(self: &Arc<Self>) -> Result<Arc<QosLease>> {
        let witnessed = super::channel::control_witnessed();
        let id = {
            let mut state = self.state.lock();
            let used = state.used;
            let free = (0..QOS_IDS).filter(|&id| used & (1u128 << id) == 0);
            let Some((id, _)) = mmu::pick_returned(free, &state.returns, &state.fences, witnessed)
            else {
                return Err(super::capacity::refused(super::capacity::Site::QosIds));
            };
            state.used |= 1u128 << id;
            // A new owner writes its own scheduler row at its first publication.
            state.released &= !(1u128 << id);
            id
        };
        // Drop returns the ID if the allocation fails.
        Ok(Arc::new(
            QosLease {
                ids: self.clone(),
                id: id as u8,
                seen: AtomicBool::new(false),
                returned: AtomicBool::new(false),
                suppress_notify: AtomicBool::new(false),
            },
            GFP_KERNEL,
        )?)
    }
}
/// Held by the context and by every retained queue record that names it.
pub(super) struct QosLease {
    ids: Arc<QosIds>,
    id: u8,
    /// The firmware may have seen this ID.
    seen: AtomicBool,
    /// The ID went back to the device's pool.
    returned: AtomicBool,
    /// Unpublished rollback: caller wakes via [`super::availability::Availability::notify_own`].
    suppress_notify: AtomicBool,
}
impl QosLease {
    /// Gives back an unpublished QoS lease, waking other waiters without ending
    /// the creator's own wait against `observed`.
    pub(super) fn cancel(this: Arc<Self>, observed: u64) -> u64 {
        let ids = this.ids.clone();
        this.suppress_notify.store(true, Ordering::Release);
        drop(this);
        ids.waiters
            .as_ref()
            .map_or(observed, |waiters| waiters.notify_own(observed))
    }

    /// Gives the ID back, once: early ([`Context::release_unpublished`]) or on drop.
    fn give_back(&self) {
        if self.returned.swap(true, Ordering::AcqRel) {
            return;
        }
        let fence = if self.seen.load(Ordering::Acquire) {
            super::channel::control_fence()
        } else {
            0
        };
        let mut state = self.ids.state.lock();
        let id = usize::from(self.id);
        state.clock += 1;
        state.returns[id] = state.clock;
        state.fences[id] = fence;
        state.used &= !(1u128 << id);
        state.released |= 1u128 << id;
        drop(state);
        if !self.suppress_notify.load(Ordering::Acquire) {
            if let Some(waiters) = &self.ids.waiters {
                waiters.notify();
            }
        }
    }
}
impl Drop for QosLease {
    fn drop(&mut self) {
        self.give_back();
    }
}

struct WorkStorage {
    object: PooledObject,
    words: [Option<u32>; STATE_COUNT],
    counts: [u32; STATE_COUNT],
    render: RenderSlots,
}
impl WorkStorage {
    fn initialize(&mut self, word: u32) -> Result {
        let slot = (word & 63) as usize;
        if slot >= STATE_COUNT {
            return Err(EINVAL);
        }
        let counter = UAT_PGSZ + slot * 4;
        let node = fw::WorkNode::new(self.object.gpu_va() + counter as u64, word).ok_or(EINVAL)?;
        // The exact work-state lease excludes a previous firmware owner. Only
        // the node's 0xc8 initialized bytes are replaced; the stride tail is retained.
        self.object.write(slot * NODE_STRIDE, node)?;
        self.object.word(counter)?.store(0, Ordering::Relaxed);
        self.words[slot] = Some(word);
        self.counts[slot] = 0;
        fence(Ordering::Release);
        Ok(())
    }
    /// Whether the firmware completed every kick counted so far on node `word`.
    fn drained(&self, word: u32) -> Result<bool> {
        let slot = (word & 63) as usize;
        if self.words.get(slot) != Some(&Some(word)) {
            return Err(EINVAL);
        }
        let completed = self
            .object
            .word(slot * NODE_STRIDE + core::mem::offset_of!(fw::WorkNode, completed))?
            .load(Ordering::Relaxed);
        fence(Ordering::Acquire);
        Ok(completed >= self.counts[slot])
    }
    /// The firmware's completed count of node `word` and the kicks counted on it, for a timeout
    /// report.
    fn progress(&self, word: u32) -> Result<[u32; 2]> {
        let slot = (word & 63) as usize;
        if self.words.get(slot) != Some(&Some(word)) {
            return Err(EINVAL);
        }
        let completed = self
            .object
            .word(slot * NODE_STRIDE + core::mem::offset_of!(fw::WorkNode, completed))?
            .load(Ordering::Relaxed);
        fence(Ordering::Acquire);
        Ok([completed, self.counts[slot]])
    }
    fn change_count(&mut self, word: u32, kicks: u32, add: bool) -> Result<u32> {
        let slot = (word & 63) as usize;
        if self.words.get(slot) != Some(&Some(word)) {
            return Err(EINVAL);
        }
        let value = if add {
            self.counts[slot].checked_add(kicks)
        } else {
            self.counts[slot].checked_sub(kicks)
        }
        .ok_or(EOVERFLOW)?;
        self.object
            .word(UAT_PGSZ + slot * 4)?
            .store(value, Ordering::Relaxed);
        self.counts[slot] = value;
        fence(Ordering::SeqCst);
        Ok(value)
    }
}

/// A context's scheduler page. On M5 it comes from the retention pool so its
/// VA stays mapped and fenced across releases (uncached, because both firmware
/// and host write it on reuse); elsewhere it is an ordinary allocation.
pub(crate) enum SchedulerStorage {
    Ordinary(KernelObject),
    Retained(PooledObject),
}
impl core::ops::Deref for SchedulerStorage {
    type Target = KernelObject;
    fn deref(&self) -> &KernelObject {
        match self {
            Self::Ordinary(object) => object,
            Self::Retained(object) => object,
        }
    }
}
impl core::ops::DerefMut for SchedulerStorage {
    fn deref_mut(&mut self) -> &mut KernelObject {
        match self {
            Self::Ordinary(object) => object,
            Self::Retained(object) => object,
        }
    }
}

/// Firmware-visible pages of a context, retained by an installed queue whose
/// last owner has exited (see [`Context::retain_firmware_pages`]), and by a parked
/// compute descriptor ring whose kicks may still complete in that context.
#[derive(Clone)]
pub(crate) struct FirmwarePages {
    _scheduler: Arc<SchedulerStorage>,
    _work: Arc<Mutex<WorkStorage>>,
    /// The queue record still names the context's execution identity and QoS ID.
    _hold: Arc<mmu::ContextHold>,
    _qos: Arc<QosLease>,
    /// The context's [`Kill`], so that a queue it was detached from still sees a kill of it that
    /// the firmware has not finished ([`Self::kill_unfinished`]).
    kill: Arc<Kill>,
}

impl FirmwarePages {
    /// As [`Context::kill_unfinished`], for the context these pages belong to.
    pub(crate) fn kill_unfinished(&self) -> bool {
        self.kill.unfinished()
    }
    /// As [`Context::acknowledge_kill`].
    pub(crate) fn acknowledge_kill(&self, cookie: u64) {
        self.kill.acknowledge(cookie)
    }
}

/// A context's kill: the cookie of its published ContextKill (0 before; cookies start at 1), and
/// whether the firmware acknowledged that cookie (`Event::ContextKilled`). A context is killed
/// at most once.
pub(crate) struct Kill {
    cookie: AtomicU64,
    acknowledged: AtomicBool,
}

impl Kill {
    fn new() -> Self {
        Self { cookie: AtomicU64::new(0), acknowledged: AtomicBool::new(false) }
    }
    fn publish(&self, cookie: u64) {
        self.cookie.store(cookie, Ordering::Release);
    }
    fn published(&self) -> bool {
        self.cookie.load(Ordering::Acquire) != 0
    }
    /// The firmware acknowledged ContextKill `cookie`: this kill is finished if it is this one.
    fn acknowledge(&self, cookie: u64) {
        if cookie != 0 && self.cookie.load(Ordering::Acquire) == cookie {
            self.acknowledged.store(true, Ordering::Release);
        }
    }
    /// Published, and the firmware has not acknowledged it. The scheduler page's killed word is
    /// no witness of this kill: on the M4 Pro (25G83) it read set 4 us after a kill was
    /// published, in the same host pass, before the host could have seen its acknowledgement.
    fn unfinished(&self) -> bool {
        self.published() && !self.acknowledged.load(Ordering::Acquire)
    }
    /// Published, and the firmware acknowledged it.
    fn finished(&self) -> bool {
        self.published() && self.acknowledged.load(Ordering::Acquire)
    }
}

/// One compute command of an owner, from before its SUBMIT provisions the owner's compute backing
/// until the command is dropped. While any is held, what the owner was given back for its
/// publications is kept for them ([`Context::compute_claimed`]).
pub(crate) struct ComputeClaim(Arc<Context>);

impl ComputeClaim {
    pub(crate) fn new(context: &Arc<Context>) -> Self {
        context.compute_claims.fetch_add(1, Ordering::AcqRel);
        Self(context.clone())
    }
}

impl Drop for ComputeClaim {
    fn drop(&mut self) {
        self.0.compute_claims.fetch_sub(1, Ordering::AcqRel);
    }
}

struct ActiveRender {
    generation: u64,
    sequence: u64,
    word: u64,
    completion: Arc<super::completion::Completion>,
}

struct ActiveRenderState {
    active_count: u32,
    unrecorded: u32,
    slot: Option<u8>,
    fallback: bool,
    entries: KVec<ActiveRender>,
}

pub(crate) struct Context {
    /// The GPU runs the M5 firmware's protocol.
    m5: bool,
    execution: Arc<ExecutionContext>,
    /// This context's own hold on its execution identity, cloned by retained queue records.
    hold: Arc<mmu::ContextHold>,
    status: Arc<VmStatus>,
    scheduler: Arc<SchedulerStorage>,
    scheduler_generation: u32,
    published: AtomicBool,
    /// The kill of this context, through a compute queue or on its render pairs' behalf. Shared
    /// with the [`FirmwarePages`] a queue keeps after its owner exited.
    kill: Arc<Kill>,
    /// The host's recovery generation when it first saw the kill of this context done (its
    /// scheduler page's killed state), `u64::MAX` before ([`Self::restarted_since_kill`]).
    kill_seen: AtomicU64,
    /// The host's recovery generation at this context's first close, `u64::MAX` while open
    /// ([`Self::note_closed`], [`Self::restarted_since_close`]).
    closed_generation: AtomicU64,
    /// The kernel closed this context's queue on its client's behalf
    /// (`Firmware::close_failed_owners`) and the client has not closed it yet.
    closed_for_open_client: AtomicBool,
    /// Advisory count of bound compute channels: publication still checks the physical binding
    /// under the device mutex. Zero skips an inline attempt known to need admission.
    compute_bindings: AtomicU32,
    /// This owner's compute commands from before their SUBMIT provisioned them until they are
    /// dropped ([`ComputeClaim`]): while there are any, the owner's spare compute backing stays.
    compute_claims: AtomicU32,
    /// Shared monotonic compute completion ordinal / submit sequence across an M5 multi-channel
    /// context's physical compute queues.
    compute_ordinal: AtomicU32,
    /// Whether this logical queue has submitted render work (so compute may have a render prefix).
    render_seen: AtomicBool,
    /// Number of currently active (published and unretired) render entries for this context.
    render_active: AtomicU32,
    latest_render: Arc<Mutex<ActiveRenderState>>,
    qos: Arc<QosLease>,
    owner_pid: u32,
    states: WorkStates,
    /// Signalled when a work state returns; publishers that found none wait on it.
    state_returns: Arc<super::availability::Availability>,
    /// Per-context domain signalled only when `order.turn` advances.
    work_turn: Arc<super::availability::Availability>,
    /// The order in which this context's ioctls take work-state nodes.
    order: Arc<Mutex<Order>>,
    /// Woken when `order`'s turn moves after a submitter waited on a full order window.
    order_wait: Arc<CondVar>,
    work: Arc<Mutex<WorkStorage>>,
    work_base: u64,
    /// How far the work storage's address reached the firmware, kept up to date by every
    /// accessor that hands it out (A18 Pro, cached storage only; see [`ReturnMark`]).
    work_mark: Option<Arc<ReturnMark>>,
    /// Whether the work storage's or the scheduler page's address reached the firmware, set by
    /// the same accessors, by [`Self::scheduler_va`] and at publication. Until then a pooled
    /// one that had no cache slot is unmapped as soon as it is dropped ([`Exposure`]).
    exposure: Arc<Exposure>,
    render: Arc<Mutex<Option<Arc<RenderPool>>>>,
    /// Render commands between SUBMIT and drop ([`RenderClaim`]); shared with this context's
    /// render pool so claims taken even before the first pool is built protect it from vacate.
    render_claims: Arc<AtomicU32>,
    /// The render pool identity taken with the context
    /// ([`super::fw::Variant::render_id_at_create`]), until its render pool takes it over or
    /// the closed context is reclaimed.
    render_id: Arc<Mutex<Option<RenderId>>>,
    render_blocks: AtomicUsize,
    /// Timestamp pages of retired compute commands, mapped in this context's VM.
    compute_timestamps: Arc<super::completion::ComputeTimestampCache>,
    /// Fixed for the context's life. Physical queues bound to it carry this
    /// profile in every record, ring, doorbell and registration.
    policy: Policy,
    /// This logical queue's use of the execution context its VM's queues share
    /// (`super::exec_share`).
    share: Option<super::exec_share::Use>,
}
impl Context {
    #[expect(
        clippy::too_many_arguments,
        reason = "A context takes its allocators, identities and both admission domains."
    )]
    pub(super) fn new(
        alloc: &Allocator<'_>,
        pool: &Arc<Pool>,
        qos: Arc<QosLease>,
        execution: Arc<ExecutionContext>,
        owner_pid: u32,
        policy: Policy,
        state_returns: Arc<super::availability::Availability>,
        share: Option<super::exec_share::Use>,
        render_id: Option<RenderId>,
    ) -> Result<Self> {
        let status = execution.vm().status().ok_or(EINVAL)?.clone();
        let hold = execution.hold(super::channel::control_fence)?;
        let exposure = Arc::new(Exposure::new(), GFP_KERNEL)?;
        // The scheduler and work-state pages sit in the upper half, which every execution
        // context includes. Only the firmware reads and writes them, and the host takes a
        // drained work-state node as evidence for retirement: they are firmware-only.
        let mut scheduler = if alloc.uat.is_m5() {
            let mut object = pool.allocate(
                alloc,
                Family::Scheduler,
                UAT_PGSZ,
                0,
                mmu::PROT_FW_SHARED_RW,
                CpuMap::WriteCombined,
            )?;
            object.defer_once_exposed(&exposure);
            SchedulerStorage::Retained(object)
        } else {
            SchedulerStorage::Ordinary(alloc.kernel(
                UAT_PGSZ,
                UAT_PGSZ as u64,
                mmu::PROT_FW_SHARED_RW,
                CpuMap::WriteCombined,
            )?)
        };
        scheduler.initialize::<fw::Scheduler>(0, |value| {
            value.init();
            Ok(())
        })?;
        fence(Ordering::SeqCst);
        let scheduler_generation = super::ids::OBJECTS.object()?;
        let scheduler = Arc::new(scheduler, GFP_KERNEL)?;
        // Both firmware and host write work nodes (reused every 63 submissions
        // and zeroed on pool reuse). M5 keeps the whole work-state object
        // uncached. G17P maps the node page firmware-cached: the host rewrites
        // a node only after `WorkStorage::drained` has read the firmware's
        // final `completed` count from memory, and zeroes a returned object
        // only once its pool fence is met, so it never rewrites a node the
        // firmware is still updating. The counter page, which the host writes
        // on every kick, stays uncached.
        let mut object = pool.allocate(
            alloc,
            Family::WorkState,
            2 * UAT_PGSZ,
            if alloc.uat.is_m5() { 0 } else { UAT_PGSZ },
            mmu::PROT_FW_SHARED_RW,
            CpuMap::WriteCombined,
        )?;
        object.defer_once_exposed(&exposure);
        let work_base = object.gpu_va();
        let work_mark = object.return_mark();
        object.write(
            UAT_PGSZ + 0x400,
            fw::WorkHead {
                next: 0,
                previous: work_base + (UAT_PGSZ + 0x400) as u64,
                unk10: 0,
                unk14: 0,
            },
        )?;
        fence(Ordering::Release);
        let work = Arc::pin_init(
            new_mutex!(
                WorkStorage {
                    object,
                    words: [None; STATE_COUNT],
                    counts: [0; STATE_COUNT],
                    render: RenderSlots::new()
                },
                "G17 work states"
            ),
            GFP_KERNEL,
        )?;
        let render = Arc::pin_init(new_mutex!(None, "G17 context private memory"), GFP_KERNEL)?;
        let render_claims = Arc::new(AtomicU32::new(0), GFP_KERNEL)?;
        let render_id =
            Arc::pin_init(new_mutex!(render_id, "G17 context render pool identity"), GFP_KERNEL)?;
        let order =
            Arc::pin_init(new_mutex!(Order::new()?, "G17 context admission order"), GFP_KERNEL)?;
        let kill = Arc::new(Kill::new(), GFP_KERNEL)?;
        let order_wait =
            Arc::pin_init(new_condvar!("G17 context admission order wait"), GFP_KERNEL)?;
        let render_entries = KVec::with_capacity(
            crate::hw::t8140::queues::RENDER_DEPTH_MAX as usize,
            GFP_KERNEL,
        )?;
        let latest_render = Arc::pin_init(
            new_mutex!(
                ActiveRenderState {
                    active_count: 0,
                    unrecorded: 0,
                    slot: None,
                    fallback: false,
                    entries: render_entries,
                },
                "G17 context latest render"
            ),
            GFP_KERNEL,
        )?;
        Ok(Self {
            m5: alloc.uat.is_m5(),
            execution,
            hold,
            status,
            scheduler,
            scheduler_generation,
            published: AtomicBool::new(false),
            kill,
            kill_seen: AtomicU64::new(u64::MAX),
            closed_generation: AtomicU64::new(u64::MAX),
            closed_for_open_client: AtomicBool::new(false),
            compute_bindings: AtomicU32::new(0),
            compute_claims: AtomicU32::new(0),
            compute_ordinal: AtomicU32::new(0),
            render_seen: AtomicBool::new(false),
            render_active: AtomicU32::new(0),
            latest_render,
            qos,
            owner_pid,
            states: match &share {
                Some(share) => WorkStates::shared(share.claims().clone()),
                None => WorkStates::new(),
            },
            state_returns,
            work_turn: super::availability::Availability::new()?,
            order,
            order_wait,
            work,
            work_base,
            work_mark,
            exposure,
            render,
            render_claims,
            render_id,
            render_blocks: AtomicUsize::new(super::fw::freelist::RENDER_BLOCKS),
            compute_timestamps: super::completion::ComputeTimestampCache::new()?,
            policy,
            share,
        })
    }
    pub(crate) fn vm(&self) -> &Vm {
        self.execution.vm()
    }
    pub(crate) fn compute_binding_hint(&self) -> bool {
        self.render_seen.load(Ordering::Acquire)
            || self.compute_bindings.load(Ordering::Relaxed) != 0
    }
    /// Advisory count of physical compute channels currently bound to this context.
    pub(crate) fn compute_binding_count(&self) -> u32 {
        self.compute_bindings.load(Ordering::Acquire)
    }
    /// This logical queue has submitted render work, so its compute may have a render prefix.
    pub(crate) fn render_seen(&self) -> bool {
        self.render_seen.load(Ordering::Acquire)
    }
    pub(crate) fn note_render(&self) {
        if !self.render_seen.load(Ordering::Relaxed) {
            self.render_seen.store(true, Ordering::Release);
        }
    }
    /// Whether a compute command of this owner holds a [`ComputeClaim`].
    pub(crate) fn compute_claimed(&self) -> bool {
        self.compute_claims.load(Ordering::Acquire) != 0
    }
    /// Active (published and unretired) render count for this context.
    pub(crate) fn render_active(&self) -> u32 {
        self.render_active.load(Ordering::Acquire)
    }
    pub(crate) fn inc_render_active(&self) {
        let mut state = self.latest_render.lock();
        state.active_count += 1;
        state.unrecorded += 1;
        self.render_active
            .store(state.active_count, Ordering::Release);
    }
    pub(crate) fn dec_render_active(&self) {
        self.dec_render_active_entry(None);
    }
    pub(crate) fn dec_render_active_entry(
        &self,
        recorded: Option<&Arc<super::completion::Completion>>,
    ) {
        let removed = {
            let mut state = self.latest_render.lock();
            let removed = match recorded {
                Some(completion) => state
                    .entries
                    .iter()
                    .position(|entry| Arc::ptr_eq(&entry.completion, completion))
                    .map(|idx| state.entries.swap_remove(idx)),
                None => {
                    state.unrecorded = state.unrecorded.saturating_sub(1);
                    None
                }
            };
            state.active_count = state.active_count.saturating_sub(1);
            self.render_active
                .store(state.active_count, Ordering::Release);
            if state.active_count == 0 {
                state.fallback = false;
                state.slot = None;
                state.unrecorded = 0;
            }
            removed
        };
        // Active::drop still retains `self.packet` (and therefore its `Completion`) until
        // after `Drop::drop` returns, so dropping `removed` here only decrements a live
        // refcount and never destroys `Completion`.
        drop(removed);
    }

    pub(crate) fn note_render_kick(
        &self,
        slot: u8,
        generation: u64,
        sequence: u64,
        dep: Option<super::fw::kick::KickDependency>,
        completion: &Arc<super::completion::Completion>,
    ) {
        let mut state = self.latest_render.lock();
        state.unrecorded = state.unrecorded.saturating_sub(1);
        if state.fallback {
            return;
        }
        match (state.slot, dep) {
            (None, Some(dep)) if state.entries.len() < state.entries.capacity() => {
                state.slot = Some(slot);
                let _ = state.entries.push_within_capacity(ActiveRender {
                    generation,
                    sequence,
                    word: dep.word(),
                    completion: completion.clone(),
                });
            }
            (Some(prev_slot), Some(dep))
                if prev_slot == slot && state.entries.len() < state.entries.capacity() =>
            {
                let _ = state.entries.push_within_capacity(ActiveRender {
                    generation,
                    sequence,
                    word: dep.word(),
                    completion: completion.clone(),
                });
            }
            _ => {
                state.fallback = true;
            }
        }
    }

    pub(crate) fn try_render_frontier(
        &self,
        generation: u64,
        through: u64,
        status: &Arc<super::status::VmStatus>,
    ) -> Option<super::dependency::Frontier> {
        let state = self.latest_render.lock();
        if state.fallback || state.unrecorded != 0 {
            return None;
        }
        let mut frontier = super::dependency::Frontier::new();
        let mut mark_mask: u64 = 0;
        for (idx, entry) in state.entries.iter().enumerate() {
            if entry.generation != generation {
                return None;
            }
            if !Arc::ptr_eq(entry.completion.status(), status) {
                continue;
            }
            if !super::job::Order::contains(Some(through), entry.sequence) {
                continue;
            }
            let fence_status = entry.completion.scheduler_fence_status();
            if fence_status < 0 {
                return None;
            }
            if fence_status == 0 {
                if frontier
                    .include(Some(through), entry.sequence, 0, entry.word)
                    .is_err()
                {
                    return None;
                }
                if idx >= u64::BITS as usize {
                    return None;
                }
                mark_mask |= 1u64 << idx;
            }
        }
        let mut bits = mark_mask;
        while bits != 0 {
            let idx = bits.trailing_zeros() as usize;
            bits &= bits - 1;
            state.entries[idx].completion.note_firmware_consumer();
        }
        Some(frontier)
    }
    pub(crate) fn note_compute_binding(&self, owned: bool) {
        if owned {
            self.compute_bindings.fetch_add(1, Ordering::AcqRel);
        } else {
            let _ = self
                .compute_bindings
                .fetch_update(Ordering::AcqRel, Ordering::Acquire, |n| {
                    Some(n.saturating_sub(1))
                });
        }
    }
    /// Atomically allocates the next 1-based shared compute ordinal and packed
    /// `(predecessor_id << 32) | current_id` descriptor object_ids pair for a multi-channel
    /// M5 context, so concurrent direct submissions across sibling QIDs never collide on
    /// `submit_sequence`, `completion_ordinal`, or `object_ids`.
    pub(crate) fn next_compute_identity(&self) -> (u32, u64) {
        let prev = self.compute_ordinal.fetch_add(1, Ordering::AcqRel);
        let next = prev.wrapping_add(1);
        let predecessor_id = if prev == 0 { 1 } else { prev };
        let current_id = if next == 0 { 1 } else { next };
        let object_ids = (u64::from(predecessor_id) << 32) | u64::from(current_id);
        (next, object_ids)
    }
    pub(crate) fn compute_timestamps(&self) -> &Arc<super::completion::ComputeTimestampCache> {
        &self.compute_timestamps
    }
    pub(crate) fn status(&self) -> &Arc<VmStatus> {
        &self.status
    }

    /// The firmware this context's VM was created for is gone
    /// ([`crate::mmu::Vm::outlived_firmware`]). Its client is told, once, that the
    /// device was lost, as after a restart.
    pub(crate) fn outlived_firmware(&self) -> bool {
        let outlived = self.vm().outlived_firmware();
        if !outlived && self.execution.outlived_firmware() {
            // The VM is kept and the queue is built again before it runs anything
            // ([`Self::needs_rebuild`]); nothing of this context runs any more.
            return true;
        }
        if outlived && self.status.get() == 0 {
            self.status.record(EIO);
        }
        outlived
    }
    /// The firmware booted afresh and kept this context's VM: the queue goes on with a new
    /// context on the same VM ([`crate::queue::Queue::needs_rebuild`]).
    pub(crate) fn needs_rebuild(&self) -> bool {
        self.status.get() == 0
            && !self.vm().outlived_firmware()
            && self.execution.outlived_firmware()
    }
    pub(crate) fn id(&self) -> u32 {
        self.execution.id()
    }

    pub(crate) fn generation(&self) -> u8 {
        self.execution.generation()
    }
    pub(crate) fn is_current(&self) -> bool {
        self.execution.is_current()
    }
    /// Claim the context's hardware identity for one published M5 command until it retires.
    pub(crate) fn pin(&self) -> Result<mmu::ContextPin> {
        self.execution.pin()
    }
    pub(crate) fn unpin(&self, pin: mmu::ContextPin) {
        self.execution.unpin(pin)
    }
    /// Claim the queue's QoS slot for one published M5 command. Stage 1: the slot is the
    /// context's own, taken at creation.
    pub(crate) fn pin_qos(&self) -> Result<u8> {
        Ok(self.qos_id())
    }
    pub(crate) fn unpin_qos(&self, _slot: u8) {}

    pub(crate) fn is_m5(&self) -> bool {
        self.m5
    }

    pub(crate) fn owner_pid(&self) -> u32 {
        self.owner_pid
    }
    pub(crate) fn policy(&self) -> Policy {
        self.policy
    }
    pub(crate) fn qos_id(&self) -> u8 {
        self.qos.id
    }
    /// The scheduler page's address. Every caller may hand it to the firmware, so it counts as
    /// exposed from here on ([`Exposure`]).
    pub(crate) fn scheduler_va(&self) -> u64 {
        self.exposure.expose();
        self.scheduler.gpu_va()
    }
    /// Installed physical channels retain this page after the logical execution
    /// context and its VM lease have completed their scheduler release.
    pub(crate) fn scheduler_owner(&self) -> Arc<SchedulerStorage> {
        self.scheduler.clone()
    }
    /// Scheduler release and command retirement have both been witnessed.
    /// Keep installed storage alive while returning the finite TTBAT identity.
    pub(crate) fn release_execution(&self) {
        match &self.share {
            Some(share) => share.release_execution(),
            None => self.execution.release(),
        }
    }
    /// Non-zero identity shared by contexts in the same `exec_share`, or `0` when unshared.
    pub(crate) fn execution_share_id(&self) -> u64 {
        self.share.as_ref().map_or(0, |share| share.id())
    }
    /// Its queue closed before the firmware saw this context, and nothing of the queue can
    /// publish any more. Returns the finite identities no firmware record can name: the
    /// execution identity, the QoS ID and an unused render identity. A published context
    /// returns its own once its scheduler release is consumed. Either way they do not wait
    /// for the context's last reference, which a cancelled job keeps until its inputs signal.
    pub(crate) fn release_unpublished(&self) {
        if self.is_published() {
            return;
        }
        self.release_execution();
        self.qos.give_back();
        self.release_render_id();
    }
    /// `other` runs in this context's shared execution context.
    pub(crate) fn shares_execution(&self, other: &Context) -> bool {
        self.share.is_some() && core::ptr::eq(&*self.execution, &*other.execution)
    }
    pub(crate) fn scheduler_generation(&self) -> u32 {
        self.scheduler_generation
    }
    /// The pages an installed queue record of this context still names: the
    /// scheduler page and the work storage holding the job-list head. A retained
    /// physical queue keeps these after dropping the context itself.
    pub(crate) fn retain_firmware_pages(&self) -> FirmwarePages {
        // The retained record is replaced without a control-ring witness, so the work
        // storage keeps the strict fence when it comes back.
        if let Some(mark) = &self.work_mark {
            mark.retain();
        }
        FirmwarePages {
            _scheduler: self.scheduler.clone(),
            _work: self.work.clone(),
            _hold: self.hold.clone(),
            _qos: self.qos.clone(),
            kill: self.kill.clone(),
        }
    }
    /// Called once the firmware consumed this context's scheduler release. If its work list
    /// still links a node, the firmware keeps referencing that node: on Neo a render command
    /// that ran behind a failed compute command is never unlinked, and a later context given
    /// the same work storage (the object cache hands it out again) made the firmware recover
    /// the GPU. Keep the storage mapped and out of reuse until firmware stop; returns whether
    /// it was linked.
    ///
    /// An empty list means that no record or command the firmware still follows names the
    /// storage: on the A18 Pro it may be reused as soon as it comes back, unless a retained
    /// queue record names it (see [`ReturnMark`]). The caller observed the control ring on the
    /// cursor snapshot that proved the release consumed, so the witness already covers it.
    pub(crate) fn retain_linked_work(&self, pool: &Arc<Pool>) -> bool {
        // An unreadable head counts as linked: retaining is the safe side.
        let linked = self.work_head().map_or(true, |head| head != [0, self.work_head_address()]);
        if linked {
            self.work.lock().object.retain_until_stop(pool);
        } else if let Some(mark) = &self.work_mark {
            mark.released(super::channel::control_witnessed());
        }
        linked
    }

    /// The firmware may still walk this context's work list into memory it names: a node is
    /// linked and the scheduler page shows no kill. Unreadable state counts as linked.
    pub(crate) fn firmware_may_link(&self) -> bool {
        let killed = super::queue::compute::exit::State::read(self).map_or(0, |state| state.killed);
        must_retain(self.work_head().ok(), self.work_head_address(), killed)
    }

    /// The work-list head, for a queue record: the firmware may follow it from then on.
    pub(crate) fn work_head_va(&self) -> u64 {
        self.expose_work();
        self.work_head_address()
    }
    /// The work-list head's address for comparisons with the host's own reads. It must not
    /// reach the firmware: use [`Self::work_head_va`] for that.
    pub(crate) fn work_head_address(&self) -> u64 {
        self.work_base + (UAT_PGSZ + 0x400) as u64
    }
    /// The work storage's address is being handed to the firmware.
    fn expose_work(&self) {
        self.exposure.expose();
        if let Some(mark) = &self.work_mark {
            mark.expose();
        }
    }
    /// Shared scheduler list head, sampled under the context's storage lock.
    pub(crate) fn work_head(&self) -> Result<[u64; 2]> {
        let work = self.work.lock();
        let head = [
            work.object.dword(UAT_PGSZ + 0x400)?.load(Ordering::Relaxed),
            work.object.dword(UAT_PGSZ + 0x408)?.load(Ordering::Relaxed),
        ];
        fence(Ordering::Acquire);
        Ok(head)
    }

    /// Record that the kill of this context, ContextKill `cookie`, was published.
    pub(crate) fn note_kill_published(&self, cookie: u64) {
        self.kill.publish(cookie);
    }

    /// A kill of this context was published.
    pub(crate) fn kill_published(&self) -> bool {
        self.kill.published()
    }

    /// The firmware acknowledged ContextKill `cookie` (`Event::ContextKilled`); a no-op unless it
    /// is this context's kill.
    pub(crate) fn acknowledge_kill(&self, cookie: u64) {
        self.kill.acknowledge(cookie)
    }

    /// A kill of this context was published and the firmware has not acknowledged it yet. The
    /// firmware handles a kill after its publication and walks the context's queues meanwhile,
    /// so none of them may have its pool released before then (`compute::Queue::vacate_candidate`).
    pub(crate) fn kill_unfinished(&self) -> bool {
        self.kill.unfinished()
    }

    /// A kill of this context was published and the firmware acknowledged it (its own
    /// ContextKilled event). The scheduler page's killed word does not prove this kill finished.
    pub(crate) fn kill_acknowledged(&self) -> bool {
        self.kill.finished()
    }

    /// This context's queue closed at the host's recovery `generation`, under the device mutex:
    /// by its client (`release_queue`), or on its behalf once a GPU recovery failed its VM as
    /// guilty (`Firmware::close_failed_owners`). Only the first close counts. A close notes it
    /// only after its teardown entry is reserved, so a close that failed there can be redone.
    pub(crate) fn note_closed(&self, generation: u64) {
        close_once(&self.closed_generation, generation);
    }

    /// This context's queue closed already ([`Self::note_closed`]). Under the device mutex.
    pub(crate) fn is_closed(&self) -> bool {
        self.closed_generation.load(Ordering::Acquire) != u64::MAX
    }

    /// Its client closed it and the firmware has not acknowledged its kill yet (none published
    /// counts as not acknowledged). Until then its published work stays on the GPU
    /// (`timeout::Head::kill_pending`). Not the scheduler page's killed word: the page word does
    /// not prove this kill finished.
    pub(crate) fn kill_pending(&self) -> bool {
        self.is_closed() && !self.kill_acknowledged()
    }

    /// The kernel closed this context's queue for its still open client (`true`), or the client
    /// closed it (`false`, `release_queue`). Under the device mutex.
    pub(crate) fn note_open_client(&self, open: bool) {
        self.closed_for_open_client.store(open, Ordering::Release);
    }

    /// See [`Self::note_open_client`]: until the client closes its queue, that queue still holds
    /// this context, so its scheduler is not released and the context not reclaimed.
    pub(crate) fn held_by_open_client(&self) -> bool {
        self.closed_for_open_client.load(Ordering::Acquire)
    }

    /// The host accepted a GPU restart (`generation`) after this context's first close.
    pub(crate) fn restarted_since_close(&self, generation: u64) -> bool {
        restarted_after(self.closed_generation.load(Ordering::Acquire), generation)
    }

    /// The firmware finished the kill of this context (`killed`, its scheduler page) and the
    /// host accepted a GPU restart (`generation`) after it first saw that. See [`restarted_since`].
    pub(crate) fn restarted_since_kill(&self, killed: bool, generation: u64) -> bool {
        restarted_since(&self.kill_seen, killed, generation)
    }

    pub(crate) fn is_published(&self) -> bool {
        self.published.load(Ordering::Acquire)
    }
    pub(crate) fn mark_published(&self) {
        self.exposure.expose();
        self.hold.mark_seen();
        self.qos.seen.store(true, Ordering::Release);
        self.published.store(true, Ordering::Release);
    }

    pub(crate) fn release_identity(&self) -> Result<[u8; 4]> {
        let mut result = [0; 4];
        fence(Ordering::Acquire);
        for (value, offset) in result.iter_mut().zip([0, 1, 4, 0x26]) {
            let pointer = self.scheduler.pointer(offset, 1)?;
            // SAFETY: pointer checked against retained scheduler allocation;
            // a byte read observes firmware state without borrowing its fields.
            *value = unsafe { core::ptr::read_volatile(pointer) };
        }
        Ok(result)
    }
    pub(crate) fn reserve_render_blocks(&self, blocks: usize) -> Result {
        if self.is_published() || self.render.lock().is_some() { return Err(EBUSY); }
        self.render_blocks.store(blocks, Ordering::Release);
        Ok(())
    }
    pub(crate) fn render_blocks(&self) -> usize {
        self.render_blocks.load(Ordering::Acquire)
    }
    pub(crate) fn render_pool(
        &self,
        alloc: &Allocator<'_>,
        ids: &Arc<RenderIds>,
        render_global: &Vm,
        plan: Option<super::render_resources::Plan>,
    ) -> Result<Arc<RenderPool>> {
        if !self.is_current() {
            return Err(EFAULT);
        }
        if alloc.uat.is_m5() != plan.is_some() {
            return Err(EINVAL);
        }
        let mut render = self.render.lock();
        if let Some(pool) = &*render {
            if pool.fits(plan.as_ref().map(|p| p.geometry)) {
                // A pool vacated under pressure was re-armed by this command's SUBMIT, and its
                // [`RenderClaim`] has kept it armed since: publication only takes it. M5 backing
                // is installed by the pair that pins the pool.
                if !alloc.uat.is_m5() && pool.vacant() {
                    kernel::pr_warn_once!(
                        "G17: render pool vacant at publication: not re-armed at SUBMIT\n"
                    );
                    return Err(EIO);
                }
                return Ok(pool.clone());
            }
            // M5: existing pairs retain the old pool through their rebind and
            // its release acknowledgement. Allocation failure leaves it installed.
        }
        let pool = Arc::new(
            match plan {
                Some(plan) => RenderPool::m5(
                    alloc,
                    super::freelist::RenderId::logical(ids)?,
                    self.vm(),
                    plan.geometry,
                    self.render_claims.clone(),
                )?,
                None => RenderPool::new(
                    alloc,
                    ids,
                    render_global,
                    self.vm(),
                    self.render_blocks(),
                    Some(&self.render_id),
                    self.render_claims.clone(),
                )?,
            },
            GFP_KERNEL,
        )?;
        let previous = render.replace(pool.clone());
        drop(render);
        drop(previous);
        Ok(pool)
    }
    /// Takes a [`RenderClaim`] for a render SUBMIT and returns the context's existing render
    /// pool, if any. Incrementing the claim before inspecting the pool and synchronizing with
    /// the pool's backing lock closes both the first-pool and concurrent-vacate races.
    pub(crate) fn claim_render_pool(&self) -> (RenderClaim, Option<Arc<RenderPool>>) {
        let claim = RenderClaim::new(self.render_claims.clone());
        let pool = self.render.lock().clone();
        if let Some(pool) = &pool {
            pool.sync_backing();
        }
        (claim, pool)
    }
    /// Takes an additional [`RenderClaim`] for a render command whose SUBMIT already
    /// synchronized and provisioned the pool.
    pub(crate) fn render_claim(&self) -> RenderClaim {
        RenderClaim::new(self.render_claims.clone())
    }
    /// Drops the pool once its free-list release is consumed and the closed
    /// scheduler is detached. Installed compute bindings may retain the
    /// context itself until replacement; they never use the render pool.
    pub(crate) fn take_render_pool(&self) -> Option<Arc<RenderPool>> {
        self.render.lock().take()
    }
    /// Gives back the identity a closed context took at creation and never used: compute
    /// bindings may retain the context itself until they are replaced.
    pub(crate) fn release_render_id(&self) {
        drop(self.render_id.lock().take());
    }
    pub(crate) fn render_pools_released(&self, released: impl Fn(u32, u64) -> bool) -> bool {
        self.render
            .lock()
            .as_ref()
            .is_none_or(|pool| released(u32::from(pool.id()), pool.control_va()))
    }
}

/// Waits interruptibly for an admission ordinal while `ORDER_WINDOW` ioctls are
/// queued ahead of the oldest waiting one, returning `EBUSY` if the turn does
/// not move within 1 s, `EIO` on VM loss, or `ERESTARTSYS` on signals.
fn assign_order(order: &Mutex<Order>, order_wait: &CondVar, status: &VmStatus) -> Result<u64> {
    let mut guard = order.lock();
    if let Some(ordinal) = guard.assign() {
        return Ok(ordinal);
    }
    const ORDER_WAIT_NS: u64 = 1_000_000_000;
    let deadline = super::now_ns().saturating_add(ORDER_WAIT_NS);
    loop {
        if status.get() != 0 {
            return Err(EIO);
        }
        if let Some(ordinal) = guard.assign() {
            return Ok(ordinal);
        }
        let remaining = deadline.saturating_sub(super::now_ns());
        if remaining == 0 {
            return Err(EBUSY);
        }
        let slice_ms = (remaining.div_ceil(1_000_000) as u32).clamp(1, 50);
        let jiffies = kernel::time::msecs_to_jiffies(slice_ms);
        if matches!(
            order_wait.wait_interruptible_timeout(&mut guard, jiffies),
            CondVarTimeoutResult::Signal { .. }
        ) {
            return Err(ERESTARTSYS);
        }
    }
}

#[cfg(CONFIG_KUNIT = "y")]
pub(super) const ORDER_WINDOW: u64 = identity::ORDER_WINDOW;

#[cfg(CONFIG_KUNIT = "y")]
pub(super) struct TestOrderWindow {
    order: core::pin::Pin<KBox<Mutex<Order>>>,
    wait: core::pin::Pin<KBox<CondVar>>,
    status: Arc<VmStatus>,
    first: Option<u64>,
}

#[cfg(CONFIG_KUNIT = "y")]
impl TestOrderWindow {
    pub(super) fn new_full() -> Result<Self> {
        let order = KBox::pin_init(new_mutex!(Order::new()?, "G17 test order"), GFP_KERNEL)?;
        let wait = KBox::pin_init(new_condvar!("G17 test order wait"), GFP_KERNEL)?;
        let status = Arc::pin_init(VmStatus::new(), GFP_KERNEL)?;
        let first = {
            let mut guard = order.lock();
            let first = guard.assign().ok_or(EBUSY)?;
            for _ in 1..identity::ORDER_WINDOW {
                let _ = guard.assign().ok_or(EBUSY)?;
            }
            first
        };
        Ok(Self {
            order,
            wait,
            status,
            first: Some(first),
        })
    }

    pub(super) fn assign(&self) -> Result<u64> {
        assign_order(&self.order, &self.wait, &self.status)
    }

    pub(super) fn leave_oldest(&mut self) -> bool {
        let Some(first) = self.first.take() else {
            return false;
        };
        self.order.lock().leave(first).submitters
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(crate) enum WorkStateBusy {
    /// An older ordinal of this context has not yet acquired or left its work state.
    Order,
    /// All 63 work-state nodes of this context (or execution share) are currently in use.
    Full,
}

/// Shared by all engines of one ioctl. Queued work initially consumes no node.
pub(crate) struct WorkStateLease {
    context: Arc<Context>,
    word: AtomicU32,
    /// Index of the engine whose admission took the node, valid once `word` is set.
    engine: AtomicU8,
    /// The ioctl's place in its context's submission order.
    ordinal: u64,
}
impl WorkStateLease {
    pub(super) fn status(&self) -> &Arc<VmStatus> { self.context.status() }
    /// The lease of a new ioctl, ordered after every earlier one of its context. Waits
    /// interruptibly while too many of the context's ioctls are queued behind its oldest
    /// waiting one (see `identity::Order`), returning EBUSY only if the turn does not move
    /// within the backpressure window.
    pub(crate) fn deferred(context: Arc<Context>) -> Result<Self> {
        let ordinal = assign_order(&context.order, &context.order_wait, context.status())?;
        Ok(Self {
            context,
            word: AtomicU32::new(FREE),
            engine: AtomicU8::new(0),
            ordinal,
        })
    }
    /// An additional lease for splitting a multi-command ioctl, returning `None` once
    /// `identity::Order` reaches its split cap so new ioctls keep full headroom.
    pub(crate) fn deferred_split(context: Arc<Context>) -> Option<Self> {
        let ordinal = context.order.lock().assign_split()?;
        Some(Self {
            context,
            word: AtomicU32::new(FREE),
            engine: AtomicU8::new(0),
            ordinal,
        })
    }
    /// The ioctl's node, taking one for `engine`'s admission if it has none yet. EBUSY: an older
    /// ioctl still waits for its node (see `identity::Order`), or no node may be taken now
    /// (see `identity::may_take`); an older ioctl's admission or a return lets it try again.
    pub(crate) fn acquire_detailed(
        &self,
        engine: Engine,
    ) -> Result<core::result::Result<u32, WorkStateBusy>> {
        let current = self.word();
        if current != FREE {
            return Ok(Ok(current));
        }
        // The work-storage lock serializes the decision with this context's other
        // admissions, and with the other engine of this ioctl taking its node.
        let mut work = self.context.work.lock();
        let current = self.word();
        if current != FREE {
            return Ok(Ok(current));
        }
        let mut order = self.context.order.lock();
        if !order.admits(self.ordinal) {
            return Ok(Err(WorkStateBusy::Order));
        }
        let engine = engine.index();
        let Some(candidate) = self.context.states.allocate(engine) else {
            return Ok(Err(WorkStateBusy::Full));
        };
        if let Err(error) = work.initialize(candidate) {
            self.context.release_state(candidate, engine);
            return Err(error);
        }
        self.engine.store(engine as u8, Ordering::Relaxed);
        self.word.store(candidate, Ordering::Release);
        let wake = order.admit(self.ordinal);
        drop(order);
        drop(work);
        self.context.notify_turn(wake);
        Ok(Ok(candidate))
    }
    /// Speculatively acquires a work-state node at enqueue time for a command deferred only by
    /// same-queue host timestamp waits (never external sync inputs), advancing `order.turn` so
    /// independent subsequent commands can publish inline while ample nodes remain free.
    pub(crate) fn try_preacquire(&self, engine: Engine) -> bool {
        if self.word() != FREE {
            return true;
        }
        if !self.context.states.has_headroom(24) {
            return false;
        }
        let mut work = self.context.work.lock();
        if self.word() != FREE {
            return true;
        }
        if !self.context.states.has_headroom(24) {
            return false;
        }
        let mut order = self.context.order.lock();
        if !order.admits(self.ordinal) {
            return false;
        }
        let engine = engine.index();
        let Some(candidate) = self.context.states.allocate(engine) else {
            return false;
        };
        if work.initialize(candidate).is_err() {
            self.context.release_state(candidate, engine);
            return false;
        }
        self.engine.store(engine as u8, Ordering::Relaxed);
        self.word.store(candidate, Ordering::Release);
        let wake = order.admit(self.ordinal);
        drop(order);
        drop(work);
        self.context.notify_turn(wake);
        true
    }
    pub(crate) fn acquire(&self, engine: Engine) -> Result<u32> {
        match self.acquire_detailed(engine)? {
            Ok(word) => Ok(word),
            Err(_) => Err(EBUSY),
        }
    }
    /// The domain signalled when a work-state node of this context is freed.
    pub(crate) fn returns(&self) -> &Arc<super::availability::Availability> {
        &self.context.state_returns
    }
    /// The per-context domain signalled when this context's `order.turn` advances.
    pub(crate) fn turn_domain(&self) -> &Arc<super::availability::Availability> {
        &self.context.work_turn
    }
    pub(crate) fn word(&self) -> u32 {
        self.word.load(Ordering::Acquire)
    }
    /// The oldest node of this ioctl's context still in use ahead of this ioctl's node, whose
    /// draining the firmware's flush of this node waits for; none without a node of its own.
    pub(crate) fn older_node(&self) -> Option<u32> {
        let word = self.word();
        if word == FREE {
            return None;
        }
        self.context.states.older_live(word)
    }
    /// This ioctl's node, for a command: the firmware may follow it from then on.
    pub(crate) fn node_va(&self) -> Result<u64> {
        let word = self.word();
        if word == FREE {
            return Err(EINVAL);
        }
        self.context.expose_work();
        Ok(self.context.work_base + u64::from(word & 63) * NODE_STRIDE as u64)
    }
    /// Whether the firmware completed every kick counted so far on this ioctl's node. It stores
    /// the completion stamps of the node's commands only then, so a command whose record is
    /// present still waits for its stamp while other commands of its ioctl run.
    pub(crate) fn drained(&self) -> Result<bool> {
        let word = self.word();
        if word == FREE {
            return Err(EINVAL);
        }
        self.context.work.lock().drained(word)
    }
    /// This ioctl's node word, the firmware's completed count on it and the kicks counted on
    /// it, for a timeout report.
    pub(crate) fn progress(&self) -> Result<[u32; 3]> {
        let word = self.word();
        if word == FREE {
            return Err(EINVAL);
        }
        let [completed, counted] = self.context.work.lock().progress(word)?;
        Ok([word, completed, counted])
    }

    /// The firmware owes this node's stamps now: every kick counted on it completed, and no
    /// older node of the context is live. Until an older node drains the firmware withholds them
    /// ([`Self::older_node`]).
    pub(crate) fn stamps_due(&self) -> Result<bool> {
        Ok(self.older_node().is_none() && self.drained()?)
    }
    pub(crate) fn add_submitted_kicks(&self, kicks: u32) -> Result<u32> {
        self.context
            .work
            .lock()
            .change_count(self.word(), kicks, true)
    }
    pub(crate) fn cancel_unpublished_kicks(&self, kicks: u32) -> Result<u32> {
        self.context
            .work
            .lock()
            .change_count(self.word(), kicks, false)
    }

    /// The render channel of `pair` for a publication. When both channels are bound to other
    /// pairs, the least recently used one whose every publication `retired(qids, ordinal)`
    /// moves to `pair`; otherwise [`RENDER_CHANNEL_PENDING`]: the caller waits for retirement
    /// instead of failing the client. `required`: the channel the pair's queue records already
    /// carry, the only one it may take.
    pub(crate) fn render_channel(
        &self,
        pair: u8,
        required: Option<u32>,
        retired: impl Fn([u8; 2], u64) -> bool,
    ) -> Result<u32> {
        let (index, previous) = self
            .context
            .work
            .lock()
            .render
            .bind(pair, required, retired)
            .ok_or(RENDER_CHANNEL_PENDING)?;
        if let Some(previous) = previous {
            static REBINDS: core::sync::atomic::AtomicU64 = core::sync::atomic::AtomicU64::new(0);
            let n = REBINDS.fetch_add(1, Ordering::Relaxed) + 1;
            if n <= 8 || n.is_power_of_two() {
                pr_info!("asahi: render channel {} of context {} moved from pair {} to pair {} (rebind {})\n",
                    index, self.context.id(), previous, pair, n);
            }
        }
        Ok(index)
    }
    /// Records a publication through `pair`'s channel once it reached firmware.
    pub(crate) fn channel_published(&self, pair: u8, qids: [u8; 2], ordinal: u64) {
        self.context.work.lock().render.published(pair, qids, ordinal);
    }
    pub(crate) fn channel_payload(&self, pair: u8, ordinal: u64) -> Result<u8> {
        self.context
            .work
            .lock()
            .render
            .payload(pair, ordinal)
            .ok_or(EINVAL)
    }
}
impl Drop for WorkStateLease {
    fn drop(&mut self) {
        let word = self.word();
        if word != FREE {
            self.context.release_state(word, usize::from(self.engine.load(Ordering::Relaxed)));
        } else {
            let wake = self.context.order.lock().leave(self.ordinal);
            self.context.notify_turn(wake);
        }
    }
}

impl Context {
    /// Every return bumps the domain: a publisher that sampled it before its
    /// failed acquire() then never sleeps through this node.
    fn release_state(&self, word: u32, engine: usize) {
        if self.states.release(word, engine) {
            self.state_returns.notify();
        }
    }
    /// A refused publisher waits on this context's turn domain. Bumping it once the turn moves
    /// past a refusal wakes only waiters of this context without polling the device event worker.
    fn pass_turn(&self) {
        self.work_turn.notify();
    }
    fn notify_turn(&self, wake: OrderWake) {
        if wake.publishers {
            self.pass_turn();
        }
        if wake.submitters {
            self.order_wait.notify_all();
        }
    }
}

impl QosIds {
    pub(crate) fn used(&self) -> u32 {
        (self.state.lock().used & !3u128).count_ones()
    }
    /// Clears, with `forget`, the firmware QoS rows of the IDs released and not taken again:
    /// they still name the released context's scheduler page. The IDs `forget` returns, whose
    /// rows still have work in flight (or all, if it fails), stay released for the next call.
    pub(crate) fn forget_released(&self, forget: impl FnOnce(u128) -> Result<u128>) {
        let ids = {
            let mut state = self.state.lock();
            let ids = state.released & !state.used;
            state.released = 0;
            ids
        };
        if ids == 0 {
            return;
        }
        let left = forget(ids).unwrap_or(ids);
        let mut state = self.state.lock();
        // An ID taken again meanwhile has a new owner, which writes its own row.
        state.released |= left & !state.used;
    }
}

/// Memory a context's work list may lead the firmware to stays allocated: a linked node (or
/// an unreadable head) and no acknowledged kill.
fn must_retain(head: Option<[u64; 2]>, head_va: u64, killed: u32) -> bool {
    killed == 0 && head.is_none_or(|head| head != [0, head_va])
}

/// A restart was accepted (`generation`) after the event recorded at generation `at`
/// (`u64::MAX`: never happened).
fn restarted_after(at: u64, generation: u64) -> bool {
    at != u64::MAX && generation > at
}

/// Records the recovery `generation` of a context's first close in `at`; true for that close.
fn close_once(at: &AtomicU64, generation: u64) -> bool {
    at.compare_exchange(u64::MAX, generation, Ordering::AcqRel, Ordering::Acquire).is_ok()
}

/// Records in `seen` the recovery `generation` of the first call that sees a kill done
/// (`killed`), and reports whether a later generation was accepted since. A restart accepted
/// after that sighting was raised after the firmware had finished the kill, so it dropped
/// whatever of the killed context was still running; a restart between the kill's
/// publication and its completion does not count. A late first sighting only asks for a later
/// restart.
fn restarted_since(seen: &AtomicU64, killed: bool, generation: u64) -> bool {
    if !killed {
        return false;
    }
    let first = match seen.compare_exchange(u64::MAX, generation, Ordering::AcqRel, Ordering::Acquire) {
        Ok(_) => generation,
        Err(first) => first,
    };
    restarted_after(first, generation)
}

#[kunit_tests(asahi_g17_qos_capacity)]
mod capacity_tests {
    use super::*;

    #[test]
    fn only_a_restart_after_the_kill_was_seen_done_counts() {
        let seen = AtomicU64::new(u64::MAX);
        // No acknowledged kill: never, whatever restarts happened.
        assert!(!restarted_since(&seen, false, 3));
        assert!(!restarted_since(&seen, false, 9));
        // The kill seen done at generation 4 (a restart at 3 came before it): not yet.
        assert!(!restarted_since(&seen, true, 4));
        assert!(!restarted_since(&seen, true, 4));
        // The next accepted restart.
        assert!(restarted_since(&seen, true, 5));
        assert_eq!(seen.load(Ordering::Relaxed), 4);
    }

    #[test]
    fn only_the_first_close_counts() {
        let at = AtomicU64::new(u64::MAX);
        // Closed on its client's behalf at generation 5, then by the client at 9.
        assert!(close_once(&at, 5));
        assert!(!close_once(&at, 9));
        assert_eq!(at.load(Ordering::Relaxed), 5);
        // So the restart at 6 still counts for its kill.
        assert!(restarted_after(at.load(Ordering::Relaxed), 6));
    }

    #[test]
    fn only_a_restart_after_the_close_counts() {
        assert!(!restarted_after(u64::MAX, u64::MAX - 1));
        assert!(!restarted_after(7, 7));
        assert!(restarted_after(7, 8));
    }

    #[test]
    fn linked_unkilled_work_is_retained() {
        let va = 0xfffffc20_0000_4400;
        assert!(!must_retain(Some([0, va]), va, 0));
        assert!(must_retain(Some([0xfffffc20_0000_0000, 0xfffffc20_0000_0098]), va, 0));
        assert!(must_retain(None, va, 0));
        assert!(!must_retain(Some([0xfffffc20_0000_0000, 0xfffffc20_0000_0098]), va, 1));
        assert!(!must_retain(None, va, 1));
    }

    #[test]
    fn failed_client_construction_returns_every_qos_id() {
        let ids = QosIds::new().unwrap();
        for _ in 0..8 {
            let mut clients = KVec::with_capacity(126, GFP_KERNEL).unwrap();
            for _ in 0..126 {
                clients.push(ids.acquire().unwrap(), GFP_KERNEL).unwrap();
            }
            assert_eq!(ids.used(), 126);
            assert!(matches!(ids.acquire(), Err(ENOSPC)));
            drop(clients);
            assert_eq!(ids.used(), 0);
            assert_eq!(ids.state.lock().used, 3);
        }
    }

    #[test]
    fn an_id_given_back_early_is_given_back_once() {
        let ids = QosIds::new().unwrap();
        let (early, other) = (ids.acquire().unwrap(), ids.acquire().unwrap());
        assert_eq!(ids.used(), 2);
        early.give_back();
        early.give_back();
        assert_eq!(ids.used(), 1);
        let clock = ids.state.lock().clock;
        // Every free ID is taken while the early holder lives, its own again among them.
        let mut rest = KVec::with_capacity(QOS_IDS - 3, GFP_KERNEL).unwrap();
        for _ in 0..QOS_IDS - 3 {
            rest.push(ids.acquire().unwrap(), GFP_KERNEL).unwrap();
        }
        assert!(matches!(ids.acquire(), Err(ENOSPC)));
        assert!(rest.iter().any(|lease| lease.id == early.id));
        // Dropping the early holder gives nothing back: its ID is the new owner's.
        drop(early);
        assert_eq!(ids.used(), QOS_IDS as u32 - 2);
        assert_eq!(ids.state.lock().clock, clock);
        drop((other, rest));
        assert_eq!(ids.used(), 0);
    }

    #[test]
    fn a_released_qos_row_still_in_use_is_cleared_later() {
        let ids = QosIds::new().unwrap();
        let (first, second) = (ids.acquire().unwrap(), ids.acquire().unwrap());
        let both = (1u128 << first.id) | (1u128 << second.id);
        // Occupy fresh IDs so the callback must reuse one of the returned IDs.
        let mut others = KVec::with_capacity(QOS_IDS - 4, GFP_KERNEL).unwrap();
        for _ in 0..QOS_IDS - 4 {
            others.push(ids.acquire().unwrap(), GFP_KERNEL).unwrap();
        }
        drop((first, second));
        // Work still runs on both rows: neither is cleared, and both stay released.
        ids.forget_released(|released| {
            assert_eq!(released, both);
            Ok(released)
        });
        // A failed clear keeps them too.
        ids.forget_released(|released| {
            assert_eq!(released, both);
            Err(EIO)
        });
        // One is taken again meanwhile: its new owner writes its own row.
        let mut again = None;
        ids.forget_released(|released| {
            again = Some(ids.acquire().unwrap());
            Ok(released)
        });
        let again = again.unwrap();
        assert_ne!(both & (1u128 << again.id), 0);
        let rest = both & !(1u128 << again.id);
        ids.forget_released(|released| {
            assert_eq!(released, rest);
            Ok(0)
        });
        ids.forget_released(|_| panic!("nothing left to clear"));
        drop(again);
    }

    #[test]
    fn qos_release_wakes_queue_waiters_and_cancel_avoids_self_wake() {
        let waiters = crate::g17::availability::Availability::new().unwrap();
        let ids = QosIds::with_waiters(Some(waiters.clone())).unwrap();
        let mut leases = KVec::with_capacity(126, GFP_KERNEL).unwrap();
        for _ in 0..126 {
            assert!(ids.has_room());
            leases.push(ids.acquire().unwrap(), GFP_KERNEL).unwrap();
        }
        assert!(!ids.has_room());
        let observed = waiters.observe();
        assert!(matches!(ids.acquire(), Err(ENOSPC)));
        assert_eq!(waiters.observe(), observed);

        drop(leases.pop());
        assert!(ids.has_room());
        let after_drop = waiters.observe();
        assert_ne!(after_drop, observed);

        let peer = waiters.observe();
        let lease = ids.acquire().unwrap();
        let next = QosLease::cancel(lease, after_drop);
        assert_eq!(next, waiters.observe());
        assert_ne!(waiters.observe(), peer);
        drop(leases);
    }
}

impl Context {
    pub(crate) fn write_capacity(&self, f: &mut kernel::fmt::Formatter<'_>, scope: &str, index: usize) -> kernel::fmt::Result {
        writeln!(f, "context scope={} index={} id={} work_used={} work_total={} render_used={} render_total=2",
                 scope, index, self.id(), self.states.used(), STATE_COUNT, self.work.lock().render.used())
    }
}
