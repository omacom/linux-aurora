// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! Device ownership of physical queues and off-lock construction reservations.
//!
//! The device mutex protects this registry. Logical queues may disappear while
//! their published graphs remain here; only exact retirement permits rebinding,
//! and only processor stop permits dropping installed firmware addresses.
//! A preparation lease keeps Shared::state populated: shutdown and loss join
//! every lease before taking the session, including builders asleep on changed.

mod backend;
mod compute_control;
mod compute_replay;
mod compute_exit;
mod events;
mod feed;
mod render;
pub(super) mod teardown;
pub(super) mod traversal;

pub(super) use super::now_ns;
use super::{
    buffer::{BufferIds, MetricsIds},
    context::{Context, QosIds, QosLease},
    fw::queue::DataMaster,
    kick, qos,
    queue::{self, admission, compute},
};
use super::preparation::{Admission, AdmissionWait, ADMISSION_WAITS};
use core::sync::atomic::{fence, Ordering};
use kernel::{prelude::*, sync::Arc};

const QIDS: usize = 128;
const FIRST_COMPUTE_QID: u8 = 4;
const WORK_RING_WAIT_NS: u64 = super::job::TIMEOUT_MS as u64 * 1_000_000;
/// Bound for a compute SUBMIT whose backing found the lower range short: idle pools are given
/// back, and the firmware consumes their releases, well within it; then the SUBMIT fails with
/// ENOSPC. What is still short after that is held by running work, which can run up to the job
/// timeout: a longer wait would hold the client's ioctl for other clients' work, not reclaim.
const PROVISION_RECLAIM_NS: u64 = 1_000_000_000;

/// Pending admission keeps exactly retired compute backing available for reuse.
/// The guard spans retries and disappears on publication, cancellation or error.
/// It borrows Shared, so the accounting cannot retain the device after teardown.
struct ComputeDemand<'a>(&'a Arc<super::Shared>);

impl<'a> ComputeDemand<'a> {
    fn new(shared: &'a Arc<super::Shared>) -> Self {
        // Each admitted logical queue has at most one scheduler publisher.
        // The execution-context bound is far below the counter's range.
        shared.compute_demand.fetch_add(1, Ordering::AcqRel);
        Self(shared)
    }
}

impl Drop for ComputeDemand<'_> {
    fn drop(&mut self) {
        if self.0.compute_demand.fetch_sub(1, Ordering::AcqRel) == 1 {
            // Reinstate normal idle retention even if the last publisher was
            // cancelled before a kick could produce another event.
            self.0.queue_events();
        }
    }
}

/// A reservation remains identifiable while its backing is built without the
/// device mutex. Failed construction returns the slot, never its host identity.
#[derive(Clone, Copy)]
pub(super) struct ComputeReservation {
    slot: usize,
    pub(super) id: kick::Id,
    owner: u64,
}

struct ComputeEntry {
    reservation: ComputeReservation,
    queue: ComputeSlot,
}

/// A compute queue taken out of the registry under the device mutex. Its empty entry keeps the
/// reservation's QID until [`Backend::finish_uninstalled_compute`] drops the queue (and its
/// aliases) after that mutex is released and then cancels the reservation.
type Uninstalled = (ComputeReservation, KBox<compute::Queue>);

/// One place per compute channel of an owner. An owner holds at most `COMPUTE_CHANNELS_MAX`
/// channels, so what its channels give up under the device mutex is kept here without
/// allocating there, and is dropped or finished only after that mutex is released.
type PerChannel<T> = [Option<T>; super::pairs::COMPUTE_CHANNELS_MAX];

/// A physical compute queue behind its own lock. Publication into a bound queue takes only
/// this lock; device-mutex holders take it to observe or change the queue (device mutex ->
/// cell). A logical queue may keep the cell after the registry gave the queue up: the cell is
/// then empty, so the cached reference never extends any firmware-visible lifetime.
#[pin_data]
pub(super) struct ComputeCell {
    #[pin]
    queue: kernel::sync::Mutex<Option<KBox<compute::Queue>>>,
    /// Lock-free mirror of the installed queue's QID (`u8::MAX` when empty).
    qid: core::sync::atomic::AtomicU8,
    /// Lock-free mirror of `(configuring, active_len, last_published)` updated while the cell
    /// mutex is held, so `compute_direct()` can keep single-in-flight work on channel 0 without
    /// locking sibling cells and pick the least-loaded channel without extra mutex trips.
    active_len: core::sync::atomic::AtomicU32,
    configuring: core::sync::atomic::AtomicBool,
    last_published: core::sync::atomic::AtomicU64,
    /// Lock-free mirror of [`compute::Queue::sustained`], so `compute_direct()` keeps every kick
    /// of an owner whose primary channel runs short kicks on that channel without a lock.
    sustained: core::sync::atomic::AtomicBool,
}

impl ComputeCell {
    fn new() -> Result<Arc<Self>> {
        Arc::pin_init(
            pin_init!(Self {
                queue <- kernel::new_mutex!(None, "g17::ComputeCell::queue"),
                qid: core::sync::atomic::AtomicU8::new(u8::MAX),
                active_len: core::sync::atomic::AtomicU32::new(0),
                configuring: core::sync::atomic::AtomicBool::new(false),
                last_published: core::sync::atomic::AtomicU64::new(0),
                sustained: core::sync::atomic::AtomicBool::new(false),
            }),
            GFP_KERNEL,
        )
    }

    pub(super) fn qid(&self) -> Option<u8> {
        let qid = self.qid.load(Ordering::Acquire);
        (qid != u8::MAX).then_some(qid)
    }

    fn sync_stats(&self, queue: Option<&compute::Queue>) {
        match queue {
            Some(queue) => {
                self.active_len
                    .store(queue.active_len() as u32, Ordering::Release);
                self.configuring
                    .store(queue.configuring(), Ordering::Release);
                self.last_published
                    .store(queue.last_published(), Ordering::Release);
                self.sustained.store(queue.sustained(), Ordering::Release);
            }
            None => {
                self.active_len.store(0, Ordering::Release);
                self.configuring.store(false, Ordering::Release);
                self.last_published.store(0, Ordering::Release);
                self.sustained.store(false, Ordering::Release);
            }
        }
    }

    /// Lock-free routing hint `(configuring, active_len, last_published)`.
    pub(super) fn load_hint(&self) -> (bool, u32, u64) {
        (
            self.configuring.load(Ordering::Acquire),
            self.active_len.load(Ordering::Acquire),
            self.last_published.load(Ordering::Acquire),
        )
    }

    /// Lock-free hint: this cell's queue runs sustained heavy work ([`compute::Queue::sustained`]).
    pub(super) fn sustained(&self) -> bool {
        self.sustained.load(Ordering::Acquire)
    }

    /// The installed queue, locked; None once the registry gave it up.
    pub(super) fn lock(&self) -> Option<QueueGuard<'_>> {
        QueueGuard::new(self, self.queue.lock())
    }
}

/// A locked installed queue.
pub(super) struct QueueGuard<'a> {
    cell: &'a ComputeCell,
    queue: core::ptr::NonNull<compute::Queue>,
    _guard: kernel::sync::MutexGuard<'a, Option<KBox<compute::Queue>>>,
}

impl<'a> QueueGuard<'a> {
    fn new(
        cell: &'a ComputeCell,
        mut guard: kernel::sync::MutexGuard<'a, Option<KBox<compute::Queue>>>,
    ) -> Option<Self> {
        let queue = core::ptr::NonNull::from((*guard).as_deref_mut()?);
        Some(Self { cell, queue, _guard: guard })
    }
}

impl Drop for QueueGuard<'_> {
    fn drop(&mut self) {
        // SAFETY: `_guard` drops after `Drop::drop`, so `self.queue` remains locked and valid.
        let queue = unsafe { self.queue.as_ref() };
        self.cell.sync_stats(Some(queue));
    }
}

impl core::ops::Deref for QueueGuard<'_> {
    type Target = compute::Queue;
    fn deref(&self) -> &compute::Queue {
        // SAFETY: The boxed queue cannot be taken or dropped while the guard holds its lock.
        unsafe { self.queue.as_ref() }
    }
}

impl core::ops::DerefMut for QueueGuard<'_> {
    fn deref_mut(&mut self) -> &mut compute::Queue {
        // SAFETY: As for `deref`; the lock makes this the only reference.
        unsafe { self.queue.as_mut() }
    }
}

/// The registry's handle on one compute cell. Dropping it drops the queue in the cell, so a
/// cached cell never keeps a removed queue (or its QID's aliases) alive.
struct ComputeSlot(Arc<ComputeCell>);

impl ComputeSlot {
    fn new() -> Result<Self> {
        Ok(Self(ComputeCell::new()?))
    }
    fn as_deref(&self) -> Option<QueueGuard<'_>> {
        self.0.lock()
    }
    fn as_deref_mut(&mut self) -> Option<QueueGuard<'_>> {
        self.0.lock()
    }
    fn is_some(&self) -> bool {
        self.0.queue.lock().is_some()
    }
    fn is_none(&self) -> bool {
        !self.is_some()
    }
    /// Gives the queue up to the caller, which drops it outside the cell lock.
    fn take(&mut self) -> Option<KBox<compute::Queue>> {
        let mut guard = self.0.queue.lock();
        let queue = guard.take();
        self.0.qid.store(u8::MAX, Ordering::Release);
        self.0.sync_stats(None);
        queue
    }
    fn put(&mut self, queue: Option<KBox<compute::Queue>>) {
        let qid = queue.as_ref().map_or(u8::MAX, |queue| queue.qid());
        let old = {
            let mut guard = self.0.queue.lock();
            self.0.qid.store(qid, Ordering::Release);
            self.0.sync_stats(queue.as_deref());
            core::mem::replace(&mut *guard, queue)
        };
        drop(old);
    }
}

impl Drop for ComputeSlot {
    fn drop(&mut self) {
        let queue = {
            let mut guard = self.0.queue.lock();
            let queue = guard.take();
            self.0.sync_stats(None);
            queue
        };
        drop(queue);
    }
}

/// A logical queue's spare compute backing ([`compute::reserve`]): pool pages and descriptor rings
/// charged to its client, and a kit of device memory for a fresh queue.
pub(super) struct OwnerReserve {
    owner: u64,
    context: Arc<Context>,
    spares: Arc<compute::reserve::Reserve>,
    /// A sibling channel found no backing: the next SUBMIT provisions some, if it can.
    wants_sibling: bool,
    /// The spare kit was provisioned for a fresh queue, and publication bound a reused queue
    /// instead: the pool pass frees it ([`Registry::trim_reserves`]) unless a SUBMIT stocks a kit
    /// again first.
    kit_unused: bool,
}

impl OwnerReserve {
    pub(super) fn new(owner: u64, context: Arc<Context>, spares: Arc<compute::reserve::Reserve>) -> Self {
        Self { owner, context, spares, wants_sibling: false, kit_unused: false }
    }
}

/// What an owner's publication at some capacity would lack ([`Registry::compute_lacks`]).
#[derive(Clone, Copy, Default)]
pub(super) struct Lacks {
    pages: bool,
    ring: bool,
    kit: bool,
    /// A sibling's backing, provisioned if it can be.
    sibling: bool,
}

impl Lacks {
    fn any(&self) -> bool {
        self.pages || self.ring || self.kit || self.sibling
    }
}

/// Keeps the pages and ring a queue gave back for their owner while it has compute commands
/// ([`Context::compute_claimed`]): they return to its spares when `vacated` is dropped, off the
/// device mutex and after their client views ([`compute::Vacated`]). An owner without commands
/// is idle: its backing is freed, as before it had a reserve.
fn keep_backing(reserves: &KVec<KBox<OwnerReserve>>, vacated: &mut compute::Vacated) {
    let Some(owner) = vacated.returns_to() else { return };
    let Some(reserve) = reserves.iter().find(|reserve| reserve.owner == owner) else { return };
    if !reserve.context.compute_claimed() {
        return;
    }
    vacated.return_to(reserve.spares.clone());
}

pub(super) struct Registry {
    pub(super) qids: kick::QueueIds,
    pub(super) buffers: BufferIds,
    pub(super) metrics: Arc<MetricsIds>,
    pub(super) qos_ids: Arc<QosIds>,
    pub(super) admission: Arc<admission::Pool>,
    render: render::RenderState,
    identities: queue::Identities,
    compute: KVec<Option<ComputeEntry>>,
    /// G17P's device-wide compute aperture and scheduler, allocated by a compute SUBMIT while
    /// not installed ([`Backend::provision_compute`]) and installed by the first publication that
    /// needs them: a publication never allocates them.
    prepared_shared: Option<super::initdata::ComputeShared>,
    prepared_scheduler: Option<super::initdata::ComputeScheduler>,
    /// The spare compute backing of each logical queue that submitted compute work, from its
    /// first compute SUBMIT until it closes ([`compute::reserve`]).
    reserves: KVec<KBox<OwnerReserve>>,
    /// Bit `slot` is set while `compute[slot]` is `Some(_)`.
    compute_occupied_mask: u128,
    replay_outer_wait: Option<u64>,
    /// A compute replay waits for its owner's renders to park or idle (compute_replay).
    replay_consumer_wait: Option<u64>,
    pub(super) observations: compute::retirement::Batch,
    /// Completion-ring slot where the next compute scan starts.
    completion_cursor: usize,
    /// Control word of each completion-ring slot as of the last scan that read it.
    completion_seen: KVVec<u64>,
    teardown: super::teardown::Pending,
    /// Vacated compute descriptor rings the firmware may still store through
    /// (`compute::ParkedRing`), at most `compute::MAX_PARKED`.
    parked: KVec<compute::ParkedRing>,
    /// Per compute slot: since when an open owner's populated compute queue has
    /// been idle (0: not idle), and its `last_published` ordinal then
    /// ([`Registry::vacate_idle_open_compute_pools`]).
    compute_pool_idle: [(u64, u64); QIDS],
}

impl Registry {
    /// Initialize inside the firmware allocation instead of staging the whole
    /// registry on the probe stack. No additional allocation is required.
    #[cfg(CONFIG_KUNIT = "y")]
    pub(super) fn new(
        clusters: u32,
        deflake: crate::g17::fw::render::Deflake,
        descriptor_flags: [u32; 2],
        variant: &'static crate::g17::fw::Variant,
    ) -> impl Init<Self, Error> {
        Self::with_waiters(clusters, deflake, descriptor_flags, variant, None, None)
    }

    /// `queues` wakes logical-queue creation when a logical queue slot is returned;
    /// `renders` wakes render publication when a render pair or lease returns.
    pub(super) fn with_waiters(
        clusters: u32,
        deflake: crate::g17::fw::render::Deflake,
        descriptor_flags: [u32; 2],
        variant: &'static crate::g17::fw::Variant,
        queues: Option<Arc<super::availability::Availability>>,
        renders: Option<Arc<super::availability::Availability>>,
    ) -> impl Init<Self, Error> {
        kernel::try_init!(Self {
            qids <- kick::QueueIds::new(variant.qid_floor).chain(|qids| {
                qids.reserve_initial_render()
            }),
            buffers <- BufferIds::new(),
            metrics: Arc::new(MetricsIds::for_firmware(variant.m5_commands)?, GFP_KERNEL)?,
            qos_ids: QosIds::with_waiters(queues.clone())?,
            admission: admission::Pool::with_waiters_and_depth(
                kick::queue_limit(variant.qid_floor),
                super::pairs::render_depth_for_device(variant.m5_commands),
                queues,
                renders,
            )?,
            render: render::RenderState::new(clusters, deflake, descriptor_flags)?,
            identities: queue::Identities::new(),
            compute: {
                let mut compute = KVec::with_capacity(QIDS, GFP_KERNEL)?;
                for _ in 0..QIDS {
                    compute.push(None, GFP_KERNEL)?;
                }
                compute
            },
            prepared_shared: None,
            prepared_scheduler: None,
            reserves: KVec::with_capacity(kick::queue_limit(variant.qid_floor) as usize, GFP_KERNEL)?,
            compute_occupied_mask: 0,
            replay_outer_wait: None,
            replay_consumer_wait: None,
            observations: compute::retirement::Batch::new()?,
            completion_cursor: 0,
            completion_seen: {
                let slots = super::initdata::COMPUTE_COMPLETION_SLOTS;
                let mut seen = KVVec::with_capacity(slots, GFP_KERNEL)?;
                for _ in 0..slots {
                    seen.push_within_capacity(0).map_err(|_| ENOMEM)?;
                }
                seen
            },
            teardown: super::teardown::Pending::new()?,
            parked: KVec::with_capacity(compute::MAX_PARKED, GFP_KERNEL)?,
            compute_pool_idle: [(0, 0); QIDS],
        })
    }

    pub(super) fn compute(&self, owner: u64) -> Option<QueueGuard<'_>> {
        self.compute_primary(owner).or_else(|| {
            self.compute
                .iter()
                .flatten()
                .filter_map(|entry| entry.queue.as_deref())
                .find(|queue| queue.owner() == Some(owner))
        })
    }

    pub(super) fn compute_primary(&self, owner: u64) -> Option<QueueGuard<'_>> {
        self.compute
            .iter()
            .flatten()
            .filter_map(|entry| entry.queue.as_deref())
            .find(|queue| queue.owner() == Some(owner) && queue.is_primary())
    }

    /// Whether `owner` currently holds any bound sibling compute channel (`!is_primary()`).
    /// Callers must not hold any compute [`QueueGuard`].
    fn owner_has_sibling(&self, owner: u64) -> bool {
        self.compute
            .iter()
            .flatten()
            .filter_map(|entry| entry.queue.as_deref())
            .any(|queue| queue.owner() == Some(owner) && !queue.is_primary())
    }

    pub(super) fn compute_for_packet(
        &self,
        owner: u64,
        packet: &Arc<super::job::Packet>,
    ) -> Option<QueueGuard<'_>> {
        self.compute
            .iter()
            .flatten()
            .filter_map(|entry| entry.queue.as_deref())
            .find(|queue| queue.owner() == Some(owner) && queue.owns_packet(packet))
    }

    pub(super) fn compute_for_packet_mut(
        &mut self,
        owner: u64,
        packet: &Arc<super::job::Packet>,
    ) -> Option<QueueGuard<'_>> {
        self.compute_for_packet(owner, packet)
    }

    /// Count and used channel-index bitmask of `owner`'s bound compute channels.
    fn compute_channels_of(&self, owner: u64) -> (usize, u8) {
        let mut count = 0usize;
        let mut mask = 0u8;
        for queue in self
            .compute
            .iter()
            .flatten()
            .filter_map(|entry| entry.queue.as_deref())
            .filter(|queue| queue.owner() == Some(owner))
        {
            count += 1;
            let idx = queue.channel_index();
            if idx < 8 {
                mask |= 1u8 << idx;
            }
        }
        (count, mask)
    }

    fn next_sibling_index(&self, owner: u64, limit: u8) -> Option<u8> {
        let (count, mask) = self.compute_channels_of(owner);
        if count == 0 || count >= usize::from(limit) {
            return None;
        }
        (1..limit).find(|idx| mask & (1u8 << idx) == 0)
    }

    /// Where `owner`'s next sibling channel would come from, in the order [`Self::rebind_compute`]
    /// gives a primary binding its channel: an idle reusable queue whose populated pool serves the
    /// owner's VM and fits, else a vacant reusable queue no other owner is re-arming, else a fresh
    /// QID, else an idle reusable queue whose pool still serves another VM (an exited owner's,
    /// say), given back first while no other pool release is in flight. Only
    /// [`compute::Queue::reusable`] queues whose scheduler release is not in flight qualify, so a
    /// channel with an owner, work, a pending pool release or a closing context is never taken,
    /// and neither is an open owner's idle channel, which only a primary binding may share. The
    /// longest released queue goes first. None keeps the owner on its bound channels.
    fn sibling_source(
        &self,
        owner: u64,
        context: &Arc<Context>,
        required: super::freelist::ComputeCapacity,
    ) -> Option<SiblingSource> {
        let teardown = &self.teardown;
        let vm = context.vm();
        let (mut warm, mut vacant, mut foreign) = (None, None, None);
        for queue in self
            .compute
            .iter()
            .flatten()
            .filter_map(|entry| entry.queue.as_deref())
            .filter(|queue| queue.reusable())
            .filter(|queue| !queue.context().is_some_and(|bound| teardown.releasing(bound)))
        {
            let best = if queue.pool_vacant() {
                if !queue.rearm_open(owner) {
                    continue;
                }
                &mut vacant
            } else if queue.pool_serves(vm) && queue.backing_free_for(owner) {
                if queue.needs_fresh_backing() || !queue.pool_fits(required) || !queue.has_ring() {
                    continue;
                }
                &mut warm
            } else {
                &mut foreign
            };
            let key = (queue.released_at(), queue.qid());
            if best.is_none_or(|old| key < old) {
                *best = Some(key);
            }
        }
        if let Some((_, qid)) = warm {
            return Some(SiblingSource::Warm(qid));
        }
        if let Some((_, qid)) = vacant {
            return Some(SiblingSource::Vacant(qid));
        }
        if self.qids.compute_fits(self.admission.render_demand(0)) {
            return Some(SiblingSource::Fresh);
        }
        // A pool release in flight ends in a vacant queue; give back one at a time.
        if self
            .compute
            .iter()
            .flatten()
            .filter_map(|entry| entry.queue.as_deref())
            .any(|queue| queue.vacancy_pending())
        {
            return None;
        }
        foreign.map(|(_, qid)| SiblingSource::Foreign(qid))
    }

    /// Whether a sibling channel for `owner` is available now ([`Self::sibling_source`]).
    fn has_compute_sibling_headroom(
        &self,
        owner: u64,
        context: &Arc<Context>,
        required: super::freelist::ComputeCapacity,
    ) -> bool {
        self.sibling_source(owner, context, required).is_some()
    }

    /// Whether `owner` benefits from acquiring another compute channel now: its primary channel
    /// runs sustained heavy work ([`compute::Queue::sustained`]), all currently bound channels are
    /// busy with at least [`super::pairs::SIBLING_MIN_IN_FLIGHT`] kicks in flight between them, no
    /// replay is pending on any of them, and a sibling source exists
    /// ([`Self::has_compute_sibling_headroom`]). A primary channel streaming short kicks never
    /// brings up a sibling: its ring runs them faster than several QIDs would.
    fn wants_compute_sibling(
        &self,
        owner: u64,
        context: &Arc<Context>,
        limit: u8,
        required: super::freelist::ComputeCapacity,
    ) -> bool {
        if limit <= 1 || self.next_sibling_index(owner, limit).is_none() {
            return false;
        }
        let mut sustained_primary = false;
        let mut all_busy = true;
        let mut in_flight = 0usize;
        for queue in self
            .compute
            .iter()
            .flatten()
            .filter_map(|entry| entry.queue.as_deref())
            .filter(|queue| queue.owner() == Some(owner))
        {
            if queue.has_replays() {
                return false;
            }
            if queue.is_primary() {
                sustained_primary = queue.sustained();
            }
            if queue.active_len() == 0 && !queue.configuring() {
                all_busy = false;
            }
            in_flight += queue.active_len();
        }
        if !sustained_primary || !all_busy || !super::pairs::overlaps(in_flight) {
            return false;
        }
        self.has_compute_sibling_headroom(owner, context, required)
    }

    /// Binds a warm sibling source ([`SiblingSource::Warm`]) as an additional compute channel of
    /// `owner`. Returns `Ok(Some(true))` if bound, `Ok(Some(false))` if no warm queue is ready (a
    /// vacant queue to re-arm, a fresh QID or another VM's idle queue to give back is built or
    /// released off the device mutex, [`Backend::try_add_compute_sibling`]), or `Ok(None)` if no
    /// sibling slot is needed.
    fn bind_reusable_sibling(
        &mut self,
        owner: u64,
        context: &Arc<Context>,
        limit: u8,
        required: super::freelist::ComputeCapacity,
    ) -> Result<Option<bool>> {
        let Some(channel_index) = self.next_sibling_index(owner, limit) else {
            return Ok(None);
        };
        let Some(SiblingSource::Warm(qid)) = self.sibling_source(owner, context, required) else {
            return Ok(Some(false));
        };
        self.compute_queue_mut(qid)
            .ok_or(EIO)?
            .bind_sibling(owner, context.clone(), channel_index)?;
        Ok(Some(true))
    }

    /// The installed compute queue with QID `qid`.
    fn compute_queue_mut(&mut self, qid: u8) -> Option<QueueGuard<'_>> {
        self.compute
            .iter_mut()
            .flatten()
            .filter_map(|entry| entry.queue.as_deref_mut())
            .find(|queue| queue.qid() == qid)
    }

    /// Gives back the idle reusable queue `qid`, whose pool serves another VM, for fresh backing:
    /// the next pool pass releases its pool ([`Self::vacate_idle_pools`]) and leaves it vacant,
    /// ready to re-arm for the VM that asked.
    fn give_back_foreign(&mut self, qid: u8) -> Result {
        self.compute_queue_mut(qid).ok_or(EIO)?.require_fresh_backing();
        Ok(())
    }

    /// `owner`, which held no queue, was bound to a reused one: the kit its SUBMIT provisioned
    /// for a fresh queue ([`Self::compute_lacks`]) is unused.
    pub(super) fn note_kit_unused(&mut self, owner: u64) {
        if let Some(reserve) = self.owner_reserve(owner) {
            reserve.kit_unused = true;
        }
    }

    fn owner_reserve(&mut self, owner: u64) -> Option<&mut OwnerReserve> {
        self.reserves.iter_mut().find(|reserve| reserve.owner == owner).map(|reserve| &mut **reserve)
    }

    /// `owner`'s spares, under their own lock (inside the device mutex).
    fn spares(&self, owner: u64) -> Option<kernel::sync::MutexGuard<'_, compute::reserve::OwnerSpares>> {
        self.reserves.iter().find(|reserve| reserve.owner == owner).map(|reserve| reserve.spares.lock())
    }

    /// What a publication of `owner` at `required` would lack: its spares, and the backing its
    /// queues hold (also while they give it back), serve it otherwise.
    pub(super) fn compute_lacks(&self, owner: u64, required: super::freelist::ComputeCapacity) -> Lacks {
        let (spare_pages, spare_ring, spare_kit) = self.spares(owner).map_or((false, false, false),
            |spares| (spares.fits(required), spares.has_ring(), spares.has_kit()));
        let queues = || self.compute.iter().flatten().filter_map(|entry| entry.queue.as_deref());
        let held = || queues().filter(|queue| queue.backing_owner() == Some(owner));
        let pages = !spare_pages && !held().any(|queue| queue.backing_fits(required));
        let ring = !spare_ring && !held().any(|queue| queue.has_ring());
        // A kit for an owner without a queue of its own: a QID that frees up later is built on
        // without allocating. One with a queue gets a channel through an existing queue, which
        // stays until processor stop.
        let kit = !spare_kit && !Self::holds_queue(&self.compute, owner);
        let sibling = self.reserves.iter().any(|reserve| reserve.owner == owner && reserve.wants_sibling);
        Lacks { pages, ring, kit, sibling }
    }

    /// Whether `owner` holds a compute queue, bound or by its backing: it needs no spare kit.
    fn holds_queue(compute: &[Option<ComputeEntry>], owner: u64) -> bool {
        compute.iter().flatten().filter_map(|entry| entry.queue.as_deref())
            .any(|queue| queue.backing_owner() == Some(owner) || queue.owner() == Some(owner))
    }

    /// Keeps what `owner`'s SUBMIT provisioned, in `reserve` if the owner has none yet. Returns
    /// what is not kept, to free off the device mutex.
    pub(super) fn stock(
        &mut self,
        owner: u64,
        mut reserve: Option<KBox<OwnerReserve>>,
        pages: Option<super::freelist::Pages>,
        ring: Option<compute::DescriptorRing>,
        kit: Option<compute::Kit>,
    ) -> (compute::Vacated, Option<KBox<OwnerReserve>>) {
        if self.owner_reserve(owner).is_none() {
            if let Some(new) = reserve.take() {
                if let Err(rejected) = self.reserves.push_within_capacity(new) {
                    reserve = Some(rejected.0);
                }
            }
        }
        let Some(target) = self.owner_reserve(owner) else {
            return (compute::Vacated::spares(pages, ring, kit), reserve);
        };
        target.wants_sibling = false;
        target.kit_unused &= kit.is_none();
        let mut spares = target.spares.lock();
        let pages = pages.and_then(|pages| spares.put_pages(pages));
        let ring = ring.and_then(|ring| spares.put_ring(ring));
        let kit = kit.and_then(|kit| spares.put_kit(kit));
        drop(spares);
        (compute::Vacated::spares(pages, ring, kit), reserve)
    }

    /// Takes `owner`'s spare pages that serve `required` and a ring, for a queue it re-arms:
    /// both or neither.
    fn take_set(&mut self, owner: u64, required: super::freelist::ComputeCapacity)
        -> Option<(super::freelist::Pages, compute::DescriptorRing)> {
        let mut spares = self.spares(owner)?;
        if !spares.fits(required) || !spares.has_ring() {
            return None;
        }
        Some((spares.take_pages(required)?, spares.take_ring()?))
    }

    fn has_kit(&self, owner: u64) -> bool {
        self.spares(owner).is_some_and(|spares| spares.has_kit())
    }

    /// Whether `owner`'s spares build a fresh queue at `required` ([`Self::take_fresh`]).
    fn can_build_fresh(&self, owner: u64, required: super::freelist::ComputeCapacity) -> bool {
        self.spares(owner)
            .is_some_and(|spares| spares.has_kit() && spares.has_ring() && spares.fits(required))
    }

    fn take_fresh(&mut self, owner: u64, required: super::freelist::ComputeCapacity)
        -> Option<(compute::Kit, super::freelist::Pages, compute::DescriptorRing)> {
        if !self.can_build_fresh(owner, required) {
            return None;
        }
        let mut spares = self.spares(owner)?;
        Some((spares.take_kit()?, spares.take_pages(required)?, spares.take_ring()?))
    }

    fn take_pages(&mut self, owner: u64, required: super::freelist::ComputeCapacity)
        -> Option<super::freelist::Pages> {
        self.spares(owner)?.take_pages(required)
    }

    /// Gives `owner` back what one of its publications took and did not use. Returns what is
    /// not kept, to free off the device mutex.
    fn put_back(
        &mut self,
        owner: u64,
        pages: Option<super::freelist::Pages>,
        ring: Option<compute::DescriptorRing>,
        kit: Option<compute::Kit>,
    ) -> compute::Vacated {
        match self.spares(owner) {
            Some(mut spares) => compute::Vacated::spares(
                pages.and_then(|pages| spares.put_pages(pages)),
                ring.and_then(|ring| spares.put_ring(ring)),
                kit.and_then(|kit| spares.put_kit(kit)),
            ),
            None => compute::Vacated::spares(pages, ring, kit),
        }
    }

    /// A sibling channel of `owner` found no backing: its next SUBMIT provisions some.
    fn want_sibling(&mut self, owner: u64) {
        if let Some(reserve) = self.owner_reserve(owner) {
            reserve.wants_sibling = true;
        }
    }

    /// Keeps what a queue gave back for its owner ([`keep_backing`]).
    fn keep_returned(&mut self, vacated: &mut compute::Vacated) {
        keep_backing(&self.reserves, vacated);
    }

    /// Asks the idle queues holding `owner`'s backing that serves `required` to give it back,
    /// and with `ring`, while the owner has no spare ring, any that holds one of its rings,
    /// smaller pages too: a pool pass releases them, and the owner keeps the backing. Whether
    /// any does.
    fn recall_backing(&mut self, owner: u64, required: super::freelist::ComputeCapacity, ring: bool) -> bool {
        let ring = ring && !self.spares(owner).is_some_and(|spares| spares.has_ring());
        let mut recalled = false;
        for mut queue in self.compute.iter_mut().flatten()
            .filter_map(|entry| entry.queue.as_deref_mut())
            .filter(|queue| queue.backing_owner() == Some(owner) && queue.reusable()
                && !queue.pool_vacant() && (queue.backing_fits(required) || (ring && queue.has_ring())))
        {
            queue.require_fresh_backing();
            recalled = true;
        }
        recalled
    }

    /// `owner` closed: the backing its queues hold is no longer kept for it, and its spares are
    /// returned, to be freed off the device mutex.
    pub(super) fn close_reserve(&mut self, owner: u64) -> Option<KBox<OwnerReserve>> {
        for mut queue in self.compute.iter_mut().flatten().filter_map(|entry| entry.queue.as_deref_mut()) {
            queue.untag_backing(owner);
        }
        let index = self.reserves.iter().position(|reserve| reserve.owner == owner)?;
        Some(self.reserves.swap_remove(index))
    }

    /// The spares of owners without compute commands go to `deferred`, to be freed: an idle
    /// owner's next SUBMIT provisions again. So does an unused spare kit
    /// ([`OwnerReserve::kit_unused`]) while its owner still holds a queue.
    fn trim_reserves(&mut self, deferred: &mut DeferredBatch) {
        for reserve in self.reserves.iter_mut() {
            if reserve.context.compute_claimed() {
                // Its queue went to another owner: its publication builds a fresh queue on the kit.
                if reserve.kit_unused && !Self::holds_queue(&self.compute, reserve.owner) {
                    reserve.kit_unused = false;
                }
                if reserve.kit_unused && deferred.vacated_room() {
                    reserve.kit_unused = false;
                    if let Some(kit) = reserve.spares.lock().take_kit() {
                        deferred.defer_vacated(compute::Vacated::spares(None, None, Some(kit)));
                    }
                }
                continue;
            }
            let mut spares = reserve.spares.lock();
            while deferred.vacated_room() {
                let Some((pages, ring, kit)) = spares.take_any() else { break };
                deferred.defer_vacated(compute::Vacated::spares(pages, ring, kit));
            }
        }
    }

    /// Picks the bound compute channel of `owner` for `packet`. A command with cross-queue input
    /// sources always takes the primary channel, so a chain of semaphore hops between queues
    /// stays on one ring per queue. Dependent commands stay on the sole active channel when only
    /// one is active so the implicit parent covers them without cross-channel barriers. Other
    /// commands take the primary channel unless it runs sustained heavy work
    /// ([`compute::Queue::sustained`]) and enough kicks are in flight to overlap
    /// ([`super::pairs::overlaps`]); then they spread across the least-loaded channel (oldest
    /// `last_published` breaks ties).
    fn select_compute_channel(&self, owner: u64, packet: &super::job::Packet) -> Option<u8> {
        let primary = self
            .compute
            .iter()
            .flatten()
            .filter_map(|entry| entry.queue.as_deref())
            .find(|queue| queue.owner() == Some(owner) && queue.is_primary())
            .map(|queue| (queue.qid(), queue.sustained()));
        if let Some((qid, _)) = primary.filter(|_| packet.completion.sources().is_some()) {
            return Some(qid);
        }
        if packet.order.wait_through[1].is_some() {
            let mut active_qid = None;
            let mut active_channels = 0usize;
            for queue in self
                .compute
                .iter()
                .flatten()
                .filter_map(|entry| entry.queue.as_deref())
                .filter(|queue| queue.owner() == Some(owner))
            {
                if queue.active_len() != 0 || queue.configuring() {
                    active_qid = Some(queue.qid());
                    active_channels += 1;
                }
            }
            if active_channels == 1 {
                return active_qid;
            }
        }
        if let Some((qid, false)) = primary {
            return Some(qid);
        }
        let in_flight: usize = self
            .compute
            .iter()
            .flatten()
            .filter_map(|entry| entry.queue.as_deref())
            .filter(|queue| queue.owner() == Some(owner))
            .map(|queue| queue.active_len())
            .sum();
        if let Some((qid, _)) = primary.filter(|_| !super::pairs::overlaps(in_flight)) {
            return Some(qid);
        }
        self.compute
            .iter()
            .flatten()
            .filter_map(|entry| entry.queue.as_deref())
            .filter(|queue| queue.owner() == Some(owner))
            // Compare keys, not guards: a kept guard would be held while the next cell is locked.
            .map(|queue| {
                let key = (
                    queue.configuring(),
                    queue.active_len(),
                    queue.last_published(),
                    queue.channel_index(),
                );
                (key, queue.qid())
            })
            .min_by_key(|(key, _)| *key)
            .map(|(_, qid)| qid)
    }

    /// Appends covered active compute kicks from every compute channel of `owner` other than
    /// `exclude_qid` into `frontier`. On boards whose firmware waits require visible completion
    /// (`require_visible`), any covered kick on another channel without it returns `EAGAIN`.
    pub(super) fn append_compute_prefix(
        &self,
        owner: u64,
        exclude_qid: Option<u8>,
        packet: &Arc<super::job::Packet>,
        recovery_state: u32,
        require_visible: bool,
        frontier: &mut super::dependency::Frontier,
    ) -> Result {
        let through = packet.order.wait_through[1];
        if through.is_none() {
            return Ok(());
        }
        for queue in self
            .compute
            .iter()
            .flatten()
            .filter_map(|entry| entry.queue.as_deref())
            .filter(|queue| queue.owner() == Some(owner) && Some(queue.qid()) != exclude_qid)
        {
            if let Some(dep) = queue.dependency_checked(
                owner,
                packet.completion.status(),
                through,
                recovery_state,
                require_visible,
            )? {
                frontier.insert_kick_order(dep).map_err(|_| EAGAIN)?;
            }
        }
        Ok(())
    }

    /// The cells of `owner`'s bound compute channels, indexed by `channel_index`, which its
    /// publisher may lock one at a time without the device mutex.
    pub(super) fn compute_cells(
        &self,
        owner: u64,
    ) -> [Option<Arc<ComputeCell>>; super::pairs::COMPUTE_CHANNELS_MAX] {
        let mut cells = [const { None }; super::pairs::COMPUTE_CHANNELS_MAX];
        for entry in self.compute.iter().flatten() {
            let Some(queue) = entry.queue.as_deref() else {
                continue;
            };
            if queue.owner() == Some(owner) {
                let index = usize::from(queue.channel_index());
                if index < cells.len() {
                    cells[index] = Some(entry.queue.0.clone());
                }
            }
        }
        cells
    }

    /// An installed idle queue keeps its original QID and backing. Mapping a
    /// replacement context must succeed before its old binding is displaced.
    /// A vacant queue (USC backing given back) is offered for re-arming only
    /// when no populated idle queue of the owner's VM exists. A populated pool
    /// serves one VM: a queue whose backing served another VM is not bound.
    /// An open owner's idle channel serving another VM is shared for fresh
    /// backing; while any queue waits for such a release, none is shared, and
    /// the requester waits for the vacant queue.
    pub(super) fn rebind_compute(&mut self, owner: u64, context: &Arc<Context>, required: super::freelist::ComputeCapacity, admission: &Admission<'_>) -> Result<Rebind> {
        admission.check()?;
        if let Some(queue) = self.compute_primary(owner) {
            let matches = queue.matches(owner, queue.qid(), context)?;
            let fits = queue.pool_fits(required);
            drop(queue);
            let all_fit = fits
                && self
                    .compute
                    .iter()
                    .flatten()
                    .filter_map(|entry| entry.queue.as_deref())
                    .filter(|queue| queue.owner() == Some(owner))
                    .all(|queue| queue.pool_fits(required));
            return Ok(if matches {
                if all_fit { Rebind::Done } else { Rebind::Grow }
            } else {
                Rebind::Fresh
            });
        }
        // A binding persists for its logical queue's lifetime while physical
        // QIDs allow: take a channel of a closed owner, then a fresh QID, and
        // only then the least recently idle channel of one open owner.
        if let Some(rebind) = self.bind_reusable(owner, context, required, admission)? {
            return Ok(rebind);
        }
        // A fresh queue is built from the kit the owner's SUBMIT provisioned.
        if self.compute_qid_fits() && self.has_kit(owner) {
            return Ok(Rebind::Fresh);
        }
        if self.compute.iter().flatten().filter_map(|entry| entry.queue.as_deref())
            .any(|queue| queue.vacancy_pending())
        {
            return Err(ENOSPC);
        }
        let teardown = &self.teardown;
        let vm = context.vm();
        // A released channel whose backing served another VM goes first: vacate it, then
        // re-arm it fresh for this one.
        let foreign = self
            .compute
            .iter()
            .flatten()
            .filter_map(|entry| entry.queue.as_deref())
            .filter(|queue| queue.reusable() && !queue.pool_vacant()
                && (!queue.pool_serves(vm) || !queue.backing_free_for(owner)))
            .filter(|queue| !queue.context().is_some_and(|bound| teardown.releasing(bound)))
            .map(|queue| (queue.released_at(), queue.qid()))
            .min_by_key(|(key, _)| *key)
            .map(|(_, qid)| qid);
        if let Some(qid) = foreign {
            self.give_back_foreign(qid)?;
            return Err(ENOSPC);
        }
        // Without a foreign released channel or fresh QID, vacate an undersized
        // same-VM released channel so it can be re-armed for `required`.
        let undersized = self
            .compute
            .iter()
            .flatten()
            .filter_map(|entry| entry.queue.as_deref())
            .filter(|queue| queue.reusable() && !queue.pool_vacant() && !queue.pool_fits(required))
            .filter(|queue| !queue.context().is_some_and(|bound| teardown.releasing(bound)))
            .map(|queue| (queue.released_at(), queue.qid()))
            .min_by_key(|(key, _)| *key)
            .map(|(_, qid)| qid);
        if let Some(qid) = undersized {
            self.compute
                .iter_mut()
                .flatten()
                .filter_map(|entry| entry.queue.as_deref_mut())
                .find(|queue| queue.qid() == qid)
                .ok_or(EIO)?
                .require_fresh_backing();
            return Err(ENOSPC);
        }
        // Preserve a multi-channel owner's primary channel while any sibling stays bound:
        // steal idle siblings first, and drop each cell guard before scanning for siblings.
        let mut best: Option<((bool, bool, u64), u8)> = None;
        for entry in self.compute.iter().flatten() {
            let candidate = {
                let Some(queue) = entry.queue.as_deref() else {
                    continue;
                };
                if !queue.shareable()
                    || queue.context().is_some_and(|bound| teardown.releasing(bound))
                {
                    continue;
                }
                (
                    queue.is_primary(),
                    queue.owner(),
                    // Prefer a channel serving the requester's VM, then best fit,
                    // then the longest idle.
                    (!queue.pool_serves(vm) || !queue.backing_free_for(owner), !queue.pool_fits(required),
                        queue.last_published()),
                    queue.qid(),
                )
            };
            if candidate.0
                && candidate.1.is_some_and(|bound| self.owner_has_sibling(bound))
            {
                continue;
            }
            let item = (candidate.2, candidate.3);
            if best.is_none_or(|current| item.0 < current.0) {
                best = Some(item);
            }
        }
        let Some((_, qid)) = best else { return Err(ENOSPC); };
        admission.check()?;
        {
            let mut queue = self
                .compute
                .iter_mut()
                .flatten()
                .filter_map(|entry| entry.queue.as_deref_mut())
                .find(|queue| queue.qid() == qid)
                .ok_or(EIO)?;
            if !queue.share_idle()? {
                return Err(ENOSPC);
            }
            if !queue.pool_serves(vm) || !queue.backing_free_for(owner) || !queue.pool_fits(required) {
                // Its backing holds another VM's scratch or another open owner's backing, which
                // goes back to it, or is too small for this submission: vacate it, then re-arm
                // fresh.
                queue.require_fresh_backing();
                return Err(ENOSPC);
            }
        }
        Ok(self.bind_reusable(owner, context, required, admission)?.unwrap_or(Rebind::Fresh))
    }

    /// Whether a fresh compute QID fits beside current render demand, either
    /// directly or after cancelling one idle unpublished render spare.
    fn compute_qid_fits(&self) -> bool {
        let demand = self.admission.render_demand(0);
        self.qids.compute_fits(demand)
            || (self.has_cancelable_render_spare().unwrap_or(false)
                && self.qids.compute_fits_with_reclaim(demand, 2))
    }

    /// Whether `owner` can bind a channel now, without changing any binding. Owner 0 asks
    /// only whether some channel is free for a new owner.
    fn compute_readiness(&self, owner: u64, query: Option<(&Arc<Context>, super::freelist::ComputeCapacity)>) -> Readiness {
        if owner != 0
            && self
                .compute
                .iter()
                .flatten()
                .filter_map(|entry| entry.queue.as_deref())
                .any(|queue| queue.owner() == Some(owner) && queue.spared_pending())
        {
            return Readiness::Progress;
        }
        if let (Some((context, required)), Some(queue)) =
            (query, self.compute_primary(owner).filter(|_| owner != 0))
        {
            return if queue.spared_pending() {
                Readiness::Progress
            } else if !matches!(queue.matches(owner, queue.qid(), context), Ok(true)) {
                // Publication reports the mismatch.
                Readiness::Ready
            } else if queue.pool_fits(required) || !queue.growing() {
                Readiness::Ready
            } else {
                Readiness::Progress
            };
        }
        let teardown = &self.teardown;
        let mut available = false;
        for entry in self.compute.iter().flatten() {
            let check = {
                let Some(queue) = entry.queue.as_deref() else {
                    continue;
                };
                if queue.context().is_some_and(|bound| teardown.releasing(bound)) {
                    continue;
                }
                if queue.reusable() || queue.can_rearm() {
                    available = true;
                    break;
                }
                if !queue.shareable() {
                    continue;
                }
                (queue.is_primary(), queue.owner())
            };
            if !check.0 || !check.1.is_some_and(|bound| self.owner_has_sibling(bound)) {
                available = true;
                break;
            }
        }
        if available || self.compute_qid_fits() {
            Readiness::Ready
        } else {
            Readiness::Channel
        }
    }

    /// Binds `owner` to a reusable channel whose last owner released it, or
    /// names a vacant one to re-arm. None if no channel is reusable.
    fn bind_reusable(&mut self, owner: u64, context: &Arc<Context>, required: super::freelist::ComputeCapacity, admission: &Admission<'_>) -> Result<Option<Rebind>> {
        let mut vacant = None;
        let teardown = &self.teardown;
        for mut queue in self
            .compute
            .iter_mut()
            .flatten()
            .filter_map(|entry| entry.queue.as_deref_mut())
            .filter(|queue| queue.reusable())
        {
            admission.check()?;
            // The release of the scheduler these records were bound to is armed
            // or not yet consumed: the firmware may process it against this
            // queue, which therefore must not change owner until it has.
            if queue.context().is_some_and(|bound| teardown.releasing(bound)) {
                continue;
            }
            if queue.pool_vacant() {
                if queue.rearm_open(owner) {
                    vacant.get_or_insert(queue.qid());
                }
                continue;
            }
            if !queue.pool_fits(required) || !queue.pool_serves(context.vm())
                || !queue.backing_free_for(owner)
            {
                continue;
            }
            queue.bind_owner(owner, context.clone())?;
            return Ok(Some(Rebind::Done));
        }
        let Some(qid) = vacant else { return Ok(None) };
        // Reserved for this owner until it binds the queue or gives up: other owners wait for
        // a channel instead of each building a pool for the same queue.
        self.compute.iter_mut().flatten()
            .filter_map(|entry| entry.queue.as_deref_mut())
            .find(|queue| queue.qid() == qid)
            .ok_or(EIO)?
            .reserve_rearm(owner);
        Ok(Some(Rebind::Rearm(qid)))
    }

    /// Installs fresh USC backing into the vacant queue `qid`; the caller writes
    /// the returned descriptor row before binding. EAGAIN if the queue was taken. Takes `pages`
    /// and `ring` only on success.
    pub(super) fn rearm_compute(
        &mut self,
        qid: u8,
        owner: u64,
        pages: &mut Option<crate::g17::freelist::Pages>,
        ring: &mut Option<compute::DescriptorRing>,
    ) -> Result<(super::freelist::PoolDescriptor, Option<compute::Vacated>)> {
        let withheld = self.withheld();
        let park_room = self.parked.len() < compute::MAX_PARKED;
        let (descriptor, mut vacated) = {
            let mut queue = self
                .compute
                .iter_mut()
                .flatten()
                .filter_map(|entry| entry.queue.as_deref_mut())
                .find(|queue| queue.qid() == qid)
                .ok_or(EAGAIN)?;
            queue.rearm(owner, pages, ring, withheld, park_room)?
        };
        self.park(vacated.as_mut())?;
        Ok((descriptor, vacated))
    }

    /// Work retired without its stamps is still in the firmware, which stores the stamps it
    /// withheld behind it only when it drains it (`compute::ring_owed`).
    fn withheld(&self) -> bool {
        self.compute.iter().flatten().filter_map(|entry| entry.queue.as_deref()).any(|queue| queue.owes_stamps())
            || self.render_owes_stamps()
    }

    /// Takes a ring the firmware may still store through out of `vacated` and parks it. The
    /// caller checked the room (`park_room`), reserved at probe.
    fn park(&mut self, vacated: Option<&mut compute::Vacated>) -> Result {
        if let Some(ring) = vacated.and_then(|vacated| vacated.take_park()) {
            self.parked.push_within_capacity(ring).map_err(|_| EIO)?;
        }
        Ok(())
    }

    /// Reserves the vacant queue `qid` for `owner`'s re-arm, as [`Self::bind_reusable`] does for a
    /// primary binding.
    fn reserve_rearm(&mut self, qid: u8, owner: u64) -> Result {
        self.compute_queue_mut(qid).ok_or(EIO)?.reserve_rearm(owner);
        Ok(())
    }

    /// Ends `owner`'s re-arm reservation of `qid` when it did not bind the queue.
    pub(super) fn release_rearm(&mut self, qid: u8, owner: u64) {
        if let Some(mut queue) = self.compute.iter_mut().flatten()
            .filter_map(|entry| entry.queue.as_deref_mut())
            .find(|queue| queue.qid() == qid)
        {
            queue.release_rearm(owner);
        }
    }

    /// Binds the re-armed queue `qid` as `owner`'s compute channel `channel_index`: its primary
    /// (0) or a sibling.
    pub(super) fn bind_rearmed(
        &mut self,
        qid: u8,
        owner: u64,
        context: &Arc<Context>,
        channel_index: u8,
    ) -> Result {
        let teardown = &self.teardown;
        let mut queue = self
            .compute
            .iter_mut()
            .flatten()
            .filter_map(|entry| entry.queue.as_deref_mut())
            .find(|queue| queue.qid() == qid && queue.reusable())
            .ok_or(EAGAIN)?;
        // Its last owner may have closed while the backing was rebuilt.
        if queue.context().is_some_and(|bound| teardown.releasing(bound)) {
            return Err(EAGAIN);
        }
        if channel_index == 0 {
            queue.bind_owner(owner, context.clone())
        } else {
            queue.bind_sibling(owner, context.clone(), channel_index)
        }
    }

    /// See `recovery::Queues::note_kill_sightings`, for killed compute queues.
    pub(in crate::g17::runtime) fn note_compute_kill_sightings(&self, generation: u64) {
        for queue in self
            .compute
            .iter()
            .flatten()
            .filter_map(|entry| entry.queue.as_deref())
        {
            queue.note_kill_sighting(generation);
        }
    }

    /// Delay before retrying pools a turn could not release.
    const POOL_RETRY_NS: u64 = 100_000_000;
    /// Publishes releases for the oldest idle retained pools beyond `cap` and
    /// for every pool released at least `expiry` before `now`, at most four
    /// per pass. Returns the number published and the delay until the next
    /// retained pool expires or a retry is due.
    pub(super) fn vacate_idle_pools(
        &mut self,
        init: &super::initdata::InitData,
        cap: usize,
        now: u64,
        expiry: u64,
    ) -> Result<(usize, Option<u64>)> {
        // Count first: event turns are frequent and the steady state has no excess.
        let mut forced = 0;
        let mut count = 0;
        let mut next = None::<u64>;
        for queue in self
            .compute
            .iter()
            .flatten()
            .filter_map(|entry| entry.queue.as_deref())
            .filter(|queue| queue.vacate_candidate())
        {
            count += 1;
            let released = queue.released_at();
            let age = now.saturating_sub(released);
            if queue.needs_fresh_backing() || (released != 0 && age >= expiry) {
                forced += 1;
            } else if released != 0 {
                let left = expiry - age;
                next = Some(next.map_or(left, |next| next.min(left)));
            }
        }
        if count <= cap && forced == 0 {
            return Ok((0, next));
        }
        let mut candidates: KVec<(u64, u8)> = KVec::with_capacity(count, GFP_KERNEL)?;
        for queue in self
            .compute
            .iter()
            .flatten()
            .filter_map(|entry| entry.queue.as_deref())
            .filter(|queue| queue.vacate_candidate())
        {
            // Recycled killed queues sort first (time 0) and count beyond the cap.
            let key = if queue.needs_fresh_backing() { 0 } else { queue.released_at() };
            candidates.push((key, queue.qid()), GFP_KERNEL)?;
        }
        // Recycled and expired pools are the oldest keys and sort first.
        candidates.sort_unstable();
        let excess = candidates.len().saturating_sub(cap).max(forced);
        let mut published = 0;
        for (_, qid) in candidates.iter().take(excess.min(4)) {
            let mut queue = self
                .compute
                .iter_mut()
                .flatten()
                .filter_map(|entry| entry.queue.as_deref_mut())
                .find(|queue| queue.qid() == *qid)
                .ok_or(EIO)?;
            match queue.vacate(init) {
                Err(error) if error == EAGAIN => break,
                result => result?,
            }
            published += 1;
        }
        if published < excess {
            // Beyond this turn's bound, or not yet releasable: retry soon.
            next = Some(next.map_or(Self::POOL_RETRY_NS, |next| next.min(Self::POOL_RETRY_NS)));
        }
        Ok((published, next))
    }

    /// Under shared lower-VA pressure, if no compute pool release is already
    /// in flight, detach the oldest idle open (`shareable`) compute queue whose
    /// owner has no compute command queued and publish its `FreeListRelease` so
    /// its USC backing (161 MiB on a 40-core T6041) returns to the lower window.
    pub(super) fn vacate_shareable_compute_pool(
        &mut self,
        init: &super::initdata::InitData,
        exclude_owner: Option<u64>,
    ) -> Result<usize> {
        if self
            .compute
            .iter()
            .flatten()
            .filter_map(|entry| entry.queue.as_deref())
            .any(|queue| queue.vacancy_pending())
        {
            return Ok(0);
        }
        let mut best: Option<(u64, u8)> = None;
        for entry in self.compute.iter().flatten() {
            let (is_primary, owner, last_pub, qid) = {
                let Some(queue) = entry.queue.as_deref() else {
                    continue;
                };
                if !queue.shareable_vacate_candidate()
                    || queue.owner() == exclude_owner
                    || queue
                        .context()
                        .is_some_and(|bound| self.teardown.releasing(bound))
                {
                    continue;
                }
                (queue.is_primary(), queue.owner(), queue.last_published(), queue.qid())
            };
            if is_primary && owner.is_some_and(|bound| self.owner_has_sibling(bound)) {
                continue;
            }
            let item = (last_pub, qid);
            if best.is_none_or(|current| item.0 < current.0) {
                best = Some(item);
            }
        }
        let Some((_, qid)) = best else {
            return Ok(0);
        };
        let mut queue = self.compute_queue_mut(qid).ok_or(EIO)?;
        if !queue.shareable_vacate_candidate() || queue.owner() == exclude_owner {
            return Ok(0);
        }
        if !queue.share_idle()? {
            return Ok(0);
        }
        match queue.vacate(init) {
            Ok(()) => Ok(1),
            Err(error) if error == EAGAIN || error == EBUSY => Ok(0),
            Err(error) => Err(error),
        }
    }

    /// Gives back the USC backing of open clients' compute queues that have
    /// published nothing for [`COMPUTE_OPEN_IDLE_NS`], mirroring
    /// [`Self::vacate_idle_render_pools`]. Runs only on housekeeping passes and
    /// asks for no wake of its own.
    pub(super) fn vacate_idle_open_compute_pools(
        &mut self,
        init: &super::initdata::InitData,
        now: u64,
        budget: usize,
    ) -> Result<usize> {
        let mut published = 0usize;
        for slot in 0..self.compute.len() {
            let candidate = {
                match self.compute[slot]
                    .as_ref()
                    .and_then(|entry| entry.queue.as_deref())
                {
                    Some(queue)
                        if queue.shareable_vacate_candidate()
                            && !queue
                                .context()
                                .is_some_and(|bound| self.teardown.releasing(bound)) =>
                    {
                        Some((queue.is_primary(), queue.owner(), queue.last_published()))
                    }
                    _ => None,
                }
            };
            let eligible = candidate.and_then(|(is_primary, owner, last_pub)| {
                if is_primary && owner.is_some_and(|bound| self.owner_has_sibling(bound)) {
                    None
                } else {
                    Some(last_pub)
                }
            });
            let Some(last_pub) = eligible else {
                self.compute_pool_idle[slot] = (0, 0);
                continue;
            };
            let (since, seen) = self.compute_pool_idle[slot];
            if since == 0 || seen != last_pub {
                self.compute_pool_idle[slot] = (now.max(1), last_pub);
                continue;
            }
            if published >= budget || now.saturating_sub(since) < COMPUTE_OPEN_IDLE_NS {
                continue;
            }
            let Some(mut queue) = self.compute[slot]
                .as_mut()
                .and_then(|entry| entry.queue.as_deref_mut())
            else {
                self.compute_pool_idle[slot] = (0, 0);
                continue;
            };
            if !queue.shareable_vacate_candidate() || !queue.share_idle()? {
                self.compute_pool_idle[slot] = (0, 0);
                continue;
            }
            match queue.vacate(init) {
                Ok(()) => {
                    self.compute_pool_idle[slot] = (0, 0);
                    published += 1;
                }
                Err(error) if error == EAGAIN => {
                    self.compute_pool_idle[slot] = (0, 0);
                    break;
                }
                Err(error) if error == EBUSY => {
                    self.compute_pool_idle[slot] = (0, 0);
                    continue;
                }
                Err(error) => return Err(error),
            }
        }
        Ok(published)
    }

    /// Frees the backing of every pool whose release the firmware consumed.
    pub(super) fn observe_pool_releases(
        &mut self,
        init: &super::initdata::InitData,
        deferred: &mut DeferredBatch,
    ) -> Result<usize> {
        fence(Ordering::Acquire);
        let consumer = init.control_consumer()?.load(Ordering::Relaxed);
        let producer = init.control_producer()?.load(Ordering::Relaxed);
        super::channel::observe_control(consumer, producer);
        // Work retired without its stamps is still in the firmware, which stores the stamps it
        // withheld behind it only when it drains it (`compute::ring_owed`).
        let withheld = self.withheld();
        let mut freed = 0;
        let mut index = 0;
        while index < self.parked.len() {
            if !deferred.vacated_room() { break; }
            let qid = self.parked[index].qid();
            let stamp = self.compute.iter().flatten().filter_map(|entry| entry.queue.as_deref())
                .find(|queue| queue.qid() == qid)
                .map(|queue| queue.stamp());
            if self.parked[index].releasable(stamp, withheld) {
                deferred.defer_vacated(compute::Vacated::parked(self.parked.swap_remove(index)));
                freed += 1;
            } else {
                index += 1;
            }
        }
        for mut queue in self
            .compute
            .iter_mut()
            .flatten()
            .filter_map(|entry| entry.queue.as_deref_mut())
        {
            if !deferred.vacated_room() { break; }
            let park_room = self.parked.len() < compute::MAX_PARKED;
            if let Some(mut vacated) = queue.observe_vacancy(consumer, producer, withheld, park_room)? {
                if let Some(ring) = vacated.take_park() {
                    // `park_room` checked the capacity, reserved at probe.
                    self.parked.push_within_capacity(ring).map_err(|_| EIO)?;
                }
                keep_backing(&self.reserves, &mut vacated);
                deferred.defer_vacated(vacated);
                freed += 1;
            }
        }
        Ok(freed)
    }

    /// Builders and released queues waiting for their exact retirement or pool
    /// witness temporarily occupy identities. A failed admission must let those
    /// transactions finish rather than fail a healthy successor immediately.
    fn compute_admission_error(&self, error: Error) -> Error {
        if error == ENOSPC {
            EAGAIN
        } else {
            error
        }
    }

    pub(super) fn reserve_compute(&mut self, owner: u64) -> Result<ComputeReservation> {
        self.reserve_compute_channel(owner, 1)
    }

    pub(super) fn reserve_compute_channel(
        &mut self,
        owner: u64,
        limit: u8,
    ) -> Result<ComputeReservation> {
        if owner == 0 || limit == 0 {
            return Err(EINVAL);
        }
        let mut owned = 0usize;
        for entry in self.compute.iter().flatten() {
            match entry.queue.as_deref() {
                None if entry.reservation.owner == owner => return Err(EINVAL),
                Some(queue) if queue.owner() == Some(owner) => owned += 1,
                _ => {}
            }
        }
        if owned >= usize::from(limit) {
            return Err(EINVAL);
        }
        let slot = self
            .compute
            .iter()
            .position(Option::is_none)
            .ok_or_else(|| self.compute_admission_error(
                crate::g17::capacity::refused(crate::g17::capacity::Site::ComputeSlots)))?;
        let identity = self.identities.reserve(1)?.start;
        let (reclaimable, installed) = self.reclaimable_render_slots()?;
        let qids = &mut self.qids;
        let id = self
            .admission
            .reserve_compute_with_budget(reclaimable, installed, |demand| {
                let id = qids.reserve_for(
                    identity,
                    DataMaster::Compute,
                    Some(FIRST_COMPUTE_QID),
                    demand,
                )?;
                Ok((id, qids.render_pair_fits(), qids.render_pair_capacity()))
            })
            .map_err(|error| self.compute_admission_error(error))?;
        let reservation = ComputeReservation { slot, id, owner };
        self.compute[slot] = Some(ComputeEntry {
            reservation,
            queue: ComputeSlot::new()?,
        });
        self.compute_occupied_mask |= 1u128 << slot;
        Ok(reservation)
    }

    /// Reserves a fresh compute channel, storing any cancelled unpublished
    /// render spare in `reclaimed` so the caller drops its backing off-lock.
    fn reserve_compute_reclaiming(
        &mut self,
        owner: u64,
        reclaimed: &mut Option<render::UnusedRenderSpare>,
    ) -> Result<ComputeReservation> {
        let demand = self.admission.render_demand(0);
        if !self.qids.compute_fits(demand) && self.qids.compute_fits_with_reclaim(demand, 2) {
            *reclaimed = self.reclaim_unused_render_spare(None, true)?;
        }
        self.reserve_compute(owner)
    }

    fn reserved(&mut self, reservation: ComputeReservation) -> Result<&mut ComputeEntry> {
        let entry = self
            .compute
            .get_mut(reservation.slot)
            .and_then(Option::as_mut)
            .ok_or(EIO)?;
        if entry.reservation.id != reservation.id
            || entry.reservation.owner != reservation.owner
            || entry.queue.is_some()
        {
            return Err(EIO);
        }
        Ok(entry)
    }

    pub(super) fn cancel_compute(&mut self, reservation: ComputeReservation) -> Result {
        self.reserved(reservation)?;
        self.qids.cancel_unpublished(reservation.id)?;
        self.compute[reservation.slot] = None;
        self.compute_occupied_mask &= !(1u128 << reservation.slot);
        self.note_build_room();
        Ok(())
    }

    /// Releases idle sibling channels of `owner` before primary pool growth. Returns `Err(EAGAIN)`
    /// while any sibling still has active, replaying or configuring work. Each unpublished
    /// sibling queue goes to `retired`, which starts empty, for off-lock alias drop and QID
    /// cancellation; on failure it still holds every queue taken before it.
    fn drain_compute_siblings(
        &mut self,
        owner: u64,
        retired: &mut PerChannel<Uninstalled>,
    ) -> Result {
        let mut channel = 0;
        for slot in 0..self.compute.len() {
            let is_sibling = self.compute[slot]
                .as_ref()
                .and_then(|entry| entry.queue.as_deref())
                .is_some_and(|queue| queue.owner() == Some(owner) && !queue.is_primary());
            if !is_sibling {
                continue;
            }
            let busy = self.compute[slot]
                .as_ref()
                .and_then(|entry| entry.queue.as_deref())
                .is_some_and(|queue| {
                    queue.active_len() != 0 || queue.has_replays() || queue.configuring()
                });
            if busy {
                return Err(EAGAIN);
            }
            // Refuse before releasing a channel whose queue would have no place in `retired`.
            let place = retired.get_mut(channel).filter(|place| place.is_none()).ok_or(EIO)?;
            channel += 1;
            let entry = self.compute[slot].as_mut().ok_or(EIO)?;
            let unpublished = entry.queue.as_deref_mut().ok_or(EIO)?.release_owner()?;
            if unpublished {
                *place = entry.queue.take().map(|queue| (entry.reservation, queue));
            }
        }
        Ok(())
    }

    /// Rolls back `owner`'s unpublished bindings to `context` on every channel, siblings before
    /// the primary for deterministic teardown. Each displaced binding goes to `bindings` and each
    /// cancelled queue to `retired`, both starting empty, for the caller to drop (and finish)
    /// after releasing the device mutex; on failure they still hold everything taken before it.
    fn rollback_unpublished_compute(
        &mut self,
        owner: u64,
        context: &Arc<Context>,
        retired: &mut PerChannel<Uninstalled>,
        bindings: &mut PerChannel<compute::Binding>,
    ) -> Result {
        let mut channel = 0;
        for primary_pass in [false, true] {
            for slot in 0..self.compute.len() {
                let matches = self.compute[slot]
                    .as_ref()
                    .and_then(|entry| entry.queue.as_deref())
                    .is_some_and(|queue| {
                        queue.owner() == Some(owner) && queue.is_primary() == primary_pass
                    });
                if !matches {
                    continue;
                }
                // Refuse before rolling back a channel whose binding or queue would have no place.
                let binding = bindings.get_mut(channel).filter(|place| place.is_none()).ok_or(EIO)?;
                let place = retired.get_mut(channel).filter(|place| place.is_none()).ok_or(EIO)?;
                channel += 1;
                let entry = self.compute[slot].as_mut().ok_or(EIO)?;
                let (cancel, replaced) = entry
                    .queue
                    .as_deref_mut()
                    .ok_or(EIO)?
                    .rollback_unpublished(owner, context)?;
                *binding = replaced;
                if cancel {
                    *place = entry.queue.take().map(|queue| (entry.reservation, queue));
                }
            }
        }
        Ok(())
    }

    pub(super) fn release_compute(&mut self, owner: u64) -> Result {
        // Release sibling channels before the primary channel for deterministic teardown order.
        for primary_pass in [false, true] {
            for slot in 0..self.compute.len() {
                let matches = self.compute[slot]
                    .as_ref()
                    .and_then(|entry| entry.queue.as_deref())
                    .is_some_and(|queue| {
                        queue.owner() == Some(owner) && queue.is_primary() == primary_pass
                    });
                if !matches {
                    continue;
                }
                let entry = self.compute[slot].as_mut().ok_or(EIO)?;
                let unpublished = entry.queue.as_deref_mut().ok_or(EIO)?.release_owner()?;
                if unpublished {
                    self.qids.cancel_unpublished(entry.reservation.id)?;
                    self.compute[slot] = None;
                    self.compute_occupied_mask &= !(1u128 << slot);
                    self.note_build_room();
                }
            }
        }
        Ok(())
    }
}

/// What a compute packet still lacks before publication.
#[derive(Copy, Clone, PartialEq, Eq)]
pub(super) enum Readiness {
    Ready,
    /// A physical channel: every one is busy and no QID fits.
    Channel,
    /// Retirement-bound capacity or reopened publication.
    Progress,
    /// M5: no unclaimed room on the shared work ring.
    Outer,
}

/// Outcome of offering an owner a retained compute queue.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub(super) enum Rebind {
    /// The owner now holds an installed, populated queue.
    Done,
    Grow,
    /// Only a vacant queue is available; re-arm `qid` with fresh backing.
    Rearm(u8),
    /// No retained queue suits the owner: reserve a fresh QID.
    Fresh,
}

/// Where an owner's next sibling compute channel comes from ([`Registry::sibling_source`]).
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub(super) enum SiblingSource {
    /// An idle reusable queue whose populated pool serves the owner's VM and fits: bind it.
    Warm(u8),
    /// A vacant reusable queue no other owner is re-arming: re-arm it with fresh backing.
    Vacant(u8),
    /// No reusable queue to bind or re-arm, but a fresh QID fits.
    Fresh,
    /// An idle reusable queue whose pool still serves another VM: give it back, so it is vacated
    /// and can be re-armed.
    Foreign(u8),
}


#[kunit_tests(asahi_g17_uninstalled_cleanup)]
mod uninstalled_cleanup_tests {
    use super::*;
    use crate::g17::fw::render::Deflake;
    use crate::g17::fw::variant::V26A428;
    #[test]
    fn empty_reservation_prevents_reuse_until_explicit_cancellation() {
        let mut registry = KBox::init(
            Registry::new(1, Deflake::ONE_CLUSTER, [0; 2], &V26A428),
            GFP_KERNEL,
        )
        .unwrap();
        let first = registry.reserve_compute(1).unwrap();
        assert!(registry.reserved(first).is_ok());
        assert!(registry.reserve_compute(1).is_err());
        let second = registry.reserve_compute(2).unwrap();
        assert_ne!(first.id.qid(), second.id.qid());
        registry.cancel_compute(first).unwrap();
        assert!(registry.reserved(first).is_err());
        let next = registry.reserve_compute(3).unwrap();
        assert_eq!(first.id.qid(), next.id.qid());
        assert!(first.id != next.id);
    }
}

/// An immutable logical owner shared by its two scheduler entities. Installed
/// physical graphs retain the context independently of this frontend lifetime.
#[pin_data]
pub(super) struct Backend {
    shared: Arc<super::Shared>,
    pub(super) context: Arc<Context>,
    owner: u64,
    backlog: core::sync::atomic::AtomicU32,
    compute_backlog: core::sync::atomic::AtomicU32,
    closed: core::sync::atomic::AtomicBool,
    /// The cells of the compute channels this owner last published to under the device mutex,
    /// indexed by `channel_index`, with the shared compute objects mapped into its VM. Direct
    /// publication revalidates each binding under its own cell lock; a stale cache only sends
    /// the packet back to the device-mutex path.
    #[pin]
    direct: kernel::sync::Mutex<[Option<Arc<ComputeCell>>; super::pairs::COMPUTE_CHANNELS_MAX]>,
    /// Earliest monotonic timestamp (ns) at which `compute_direct()` may yield again to try
    /// adding another sibling channel after a headroom miss.
    sibling_backoff_until: core::sync::atomic::AtomicU64,
    /// The channel a prepared packet is about to publish into. Its claim keeps the idle
    /// channel from being shared away between prepare_job and run_job.
    #[pin]
    claimed: kernel::sync::Mutex<Option<Arc<ComputeCell>>>,
    /// M5: this owner's claims on the work ring M5 TA, fragment and compute share, one per
    /// engine, taken while preparing a publication and consumed by it
    /// ([`Backend::claim_outer`], [`Backend::publish_claimed`]).
    #[pin]
    outer_compute: kernel::sync::Mutex<Option<super::initdata::OuterClaim>>,
    outer_compute_held: core::sync::atomic::AtomicBool,
    #[pin]
    outer_render: kernel::sync::Mutex<Option<super::initdata::OuterClaim>>,
    outer_render_held: core::sync::atomic::AtomicBool,
    /// Render pair admission, shared by every logical queue of the session.
    admission: Arc<admission::Pool>,
    /// The render pair this owner last published to without the device mutex
    /// (zero for none): a hint, revalidated by every lend.
    direct_slot: core::sync::atomic::AtomicU32,
    /// Render pairs this owner may hold, fixed at creation with its scheduler's
    /// credits and its render pool's sizing.
    pairs: u8,
    /// Commands each physical render pair of this owner holds in flight.
    render_depth: u8,
    /// Physical compute channels this owner may hold (up to three on M5 Pro, one elsewhere).
    compute_channels: u8,
    /// Preallocated deferred-work batches reused across publications, plus a
    /// preallocated overflow collector used if all spare batches are lent at once.
    /// Four slots cover concurrent direct and scheduler compute/render publishers
    /// so `PublicationBatch::push` never allocates under publication locks;
    /// the mutex is a strict leaf lock taken only on acquire, overflow, or return.
    #[pin]
    spare_batch: kernel::sync::Mutex<SparePool>,
}

impl Backend {
    pub(super) fn new(
        shared: &Arc<super::Shared>,
        vm: &crate::mmu::Vm,
        owner: u64,
        policy: super::fw::queue::Policy,
        observed: &mut u64,
    ) -> Result<(Arc<Self>, admission::QueueSlot)> {
        // A closed queue keeps its application context until its scheduler
        // release is consumed and the context is returned. When only such
        // contexts block this one, wait (bounded) for the teardown instead of
        // failing a live client; the preparation lease is not held while
        // sleeping, and nothing of the new queue is visible yet.
        const RETAINED_CONTEXT_WAIT_NS: u64 = 4 * WORK_RING_WAIT_NS;
        let started = now_ns();
        let (lease, uat, pool, qos_lease, execution, slot, share, render_id) = loop {
            *observed = shared.queues.observe();
            let lease = shared.preparations.enter(true)?;
            let mut reclaimed = None;
            let mut state = shared.state.lock();
            let firmware = (*state).as_deref_mut().ok_or(ENODEV)?;
            if shared.crashed.load(core::sync::atomic::Ordering::Acquire) {
                return Err(EIO);
            }
            // Check every capacity the queue needs before reserving its slot.
            // A refused creator must hold nothing: returning a reserved slot
            // notifies the queue domain observed above, so the creator's own
            // wait would end at once and admission would spin on the device
            // mutex for the whole wait, starving the queues it waits for.
            //
            // Installed compute channels and non-reclaimable sibling render
            // pairs narrow render's QIDs: every open logical queue keeps a
            // dedicated first render pair within reach, while idle unpublished
            // siblings give way before refusing a new queue.
            if !firmware.queues.admission.has_room()
                || !firmware
                    .queues
                    .qids
                    .render_fits(firmware.queues.admission.render_demand(1))
            {
                return Err(super::capacity::refused(super::capacity::Site::LogicalQueues));
            }
            if !firmware.queues.qos_ids.has_room() {
                return Err(super::capacity::refused(super::capacity::Site::QosIds));
            }
            if shared.variant.render_id_at_create && !firmware.render_ids.has_room() {
                return Err(super::capacity::refused(super::capacity::Site::RenderPoolIds));
            }
            let (mut reclaimable, mut installed) = firmware.queues.reclaimable_render_slots()?;
            let mut render_capacity = firmware.queues.qids.render_pair_capacity();
            if firmware
                .queues
                .admission
                .needs_warmed_sibling_reclaim(render_capacity, reclaimable)
            {
                reclaimed = firmware.queues.reclaim_unused_render_sibling()?;
                if reclaimed.is_none() {
                    return Err(super::capacity::refused(super::capacity::Site::LogicalQueues));
                }
                render_capacity = firmware.queues.qids.render_pair_capacity();
                (reclaimable, installed) = firmware.queues.reclaimable_render_slots()?;
                if firmware
                    .queues
                    .admission
                    .needs_warmed_sibling_reclaim(render_capacity, reclaimable)
                {
                    drop(state);
                    drop(reclaimed);
                    drop(lease);
                    continue;
                }
            }
            let admission = &firmware.queues.admission;
            // The new context may reuse a pooled scheduler page: clear released QoS rows first.
            firmware.queues.qos_ids.forget_released(|ids| firmware.port.qos_forget(ids));
            // Queues of one VM share its live execution context (super::exec_share)
            // so caches tagged by context ID stay coherent across queues of a client.
            let joined = super::exec_share::join(vm);
            let attempt = if joined.is_none()
                && firmware.uat.execution_contexts_used() >= crate::mmu::MAX_EXECUTION_CONTEXTS
            {
                Err(ENOSPC)
            } else {
                // A context that takes its render pool identity now is refused here, holding
                // nothing, when render graphs kept until the firmware stops hold the rest.
                let render_id = if shared.variant.render_id_at_create {
                    Some(super::freelist::RenderId::new(&firmware.render_ids)?)
                } else {
                    None
                };
                let qos_lease = match firmware.queues.qos_ids.acquire() {
                    Ok(qos_lease) => qos_lease,
                    Err(error) => {
                        if let Some(id) = render_id {
                            *observed = id.cancel(*observed);
                        }
                        return Err(error);
                    }
                };
                // Creators hold the device mutex, and try_reserve_queue_reclaiming
                // reclaims unbuilt/parked/reusable siblings and re-checks demand
                // atomically against render_capacity before taking a slot.
                let slot = match admission.try_reserve_queue_reclaiming(
                    render_capacity,
                    reclaimable,
                    installed,
                ) {
                    Ok(slot) => slot,
                    Err(error) => {
                        *observed = QosLease::cancel(qos_lease, *observed);
                        if let Some(id) = render_id {
                            *observed = id.cancel(*observed);
                        }
                        return Err(error);
                    }
                };
                if let Some((execution, share)) = joined {
                    Ok((execution, slot, qos_lease, Some(share), render_id))
                } else {
                    match firmware
                        .uat
                        .new_execution_context(vm, super::channel::control_witnessed())
                    {
                        Ok(execution) => match super::exec_share::offer(vm, &execution) {
                            Ok(share) => Ok((execution, slot, qos_lease, Some(share), render_id)),
                            Err(error) => {
                                execution.release();
                                *observed = slot.cancel(*observed);
                                *observed = QosLease::cancel(qos_lease, *observed);
                                if let Some(id) = render_id {
                                    *observed = id.cancel(*observed);
                                }
                                Err(error)
                            }
                        },
                        Err(error) => {
                            *observed = slot.cancel(*observed);
                            *observed = QosLease::cancel(qos_lease, *observed);
                            if let Some(id) = render_id {
                                *observed = id.cancel(*observed);
                            }
                            Err(error)
                        }
                    }
                }
            };
            match attempt {
                Ok((execution, slot, qos_lease, share, render_id)) => {
                    let result = (
                        lease,
                        firmware.uat.clone(),
                        firmware.pool.clone(),
                        qos_lease,
                        execution,
                        slot,
                        share,
                        render_id,
                    );
                    drop(state);
                    drop(reclaimed);
                    break result;
                }
                Err(error) if error == ENOSPC => {
                    // This creator holds no slot or execution context any more.
                    let open = firmware.queues.admission.queues();
                    let closing = firmware.uat.execution_contexts_used().saturating_sub(open);
                    if closing == 0 || now_ns().saturating_sub(started) >= RETAINED_CONTEXT_WAIT_NS {
                        return Err(super::capacity::refused(super::capacity::Site::ExecutionContexts));
                    }
                    drop(state);
                    drop(reclaimed);
                    drop(lease);
                    // Nothing is visible yet: a signalled creator restarts.
                    if kernel::current!().signal_pending() {
                        return Err(ERESTARTSYS);
                    }
                    shared.queue_events();
                    // A closing queue returns its context when its release
                    // is reclaimed; that reclaim wakes this creator.
                    let left = RETAINED_CONTEXT_WAIT_NS.saturating_sub(now_ns().saturating_sub(started));
                    shared.queues.block(*observed, left.div_ceil(1_000_000) as u32, true)?;
                }
                Err(error) => return Err(error),
            }
        };
        let dev = shared.drm()?;
        // QUEUE_CREATE builds the context here, in the client's ioctl: a failure comes back from
        // it, so the context's objects are charged to the client.
        let alloc = super::object::Allocator {
            dev: &dev,
            uat: &uat,
            client: vm.memory_client(),
        };
        let owner_pid =
            u32::try_from(kernel::current!().group_leader().pid()).map_err(|_| EOVERFLOW)?;
        let context = Arc::new(
            Context::new(
                &alloc,
                &pool,
                qos_lease,
                execution,
                owner_pid,
                policy,
                shared.renders.clone(),
                share,
                render_id,
            )?,
            GFP_KERNEL,
        )?;
        let state = shared.state.lock();
        if !lease.is_current() || state.is_none() {
            return Err(EAGAIN);
        }
        drop(state);
        let spare_batches = SparePool::new()?;
        let admission = slot.pool().clone();
        Ok((
            Arc::pin_init(
                pin_init!(Self {
                    shared: shared.clone(),
                    context,
                    owner,
                    backlog: core::sync::atomic::AtomicU32::new(0),
                    compute_backlog: core::sync::atomic::AtomicU32::new(0),
                    closed: core::sync::atomic::AtomicBool::new(false),
                    direct <- kernel::new_mutex!(
                        [const { None }; super::pairs::COMPUTE_CHANNELS_MAX],
                        "g17::Backend::direct"
                    ),
                    sibling_backoff_until: core::sync::atomic::AtomicU64::new(0),
                    claimed <- kernel::new_mutex!(None, "g17::Backend::claimed"),
                    outer_compute <- kernel::new_mutex!(None, "g17::Backend::outer_compute"),
                    outer_compute_held: core::sync::atomic::AtomicBool::new(false),
                    outer_render <- kernel::new_mutex!(None, "g17::Backend::outer_render"),
                    outer_render_held: core::sync::atomic::AtomicBool::new(false),
                    admission,
                    direct_slot: core::sync::atomic::AtomicU32::new(0),
                    pairs: super::pairs::per_owner(),
                    render_depth: super::pairs::render_depth_for_device(shared.variant.m5_commands),
                    compute_channels: super::pairs::compute_channels_per_owner(),
                    spare_batch <- kernel::new_mutex!(spare_batches, "g17::Backend::spare_batch"),
                }),
                GFP_KERNEL,
            )?,
            slot,
        ))
    }

    /// A lazy handle to this backend's preallocated publication batches.
    /// Acquires no lock and performs no work unless a publication actually
    /// defers events or enters a slow path.
    #[inline]
    pub(super) fn publication_batch(&self) -> PublicationBatch<'_> {
        PublicationBatch::lazy(&self.spare_batch)
    }

    /// Installs the shared aperture this owner's SUBMIT prepared, if no publication did yet, and
    /// maps it into the owner's VM. Recovery joins the lease before closing roots.
    fn shared_compute(&self, admission: &Admission<'_>) -> Result {
        admission.check()?;
        let lease = self.shared.preparations.enter_until(admission)?;
        let mut state = self.shared.state.lock();
        admission.check()?;
        let firmware = (*state).as_deref_mut().ok_or(ENODEV)?;
        if self.shared.crashed.load(Ordering::Acquire) {
            return Err(EIO);
        }
        if !lease.is_current() {
            return Err(EAGAIN);
        }
        // The shared aperture is G17P compute state. M5 compute queues need only their own
        // pools, and M5's InitData has nothing it would install into.
        if !firmware.init.hosts_compute_aperture() {
            return Ok(());
        }
        // This command's SUBMIT left it prepared; only an install takes it.
        firmware.init.install_compute_shared(&mut firmware.queues.prepared_shared)?;
        firmware.init.cache_compute_vm(self.context.vm())
    }

    /// The caller keeps its preparation lease through this two-phase rollback.
    /// An empty registry entry prevents reusing the QID/free-list identity while
    /// its old aliases still occupy canonical or client addresses. Recovery joins
    /// this lease before removing the session, even if its epoch was invalidated.
    /// The queue's backing goes back to its owner ([`keep_backing`]).
    fn finish_uninstalled_compute(
        &self, retired: Option<(ComputeReservation, KBox<compute::Queue>)>,
    ) -> Result {
        let Some((reservation, mut queue)) = retired else { return Ok(()); };
        let mut backing = queue.take_backing();
        drop(queue);
        backing.drop_aliases();
        let mut state = self.shared.state.lock();
        let firmware = state.as_deref_mut().ok_or(ENODEV)?;
        firmware.queues.cancel_compute(reservation)?;
        firmware.queues.keep_returned(&mut backing);
        drop(state);
        drop(backing);
        // The slot and its never-published QID are free again.
        self.shared.channels.notify();
        Ok(())
    }

    /// Finishes every queue in `retired` as [`Self::finish_uninstalled_compute`] finishes one,
    /// going on past a failure so no other reservation stays behind; returns the first failure.
    fn finish_retired_compute(&self, retired: &mut PerChannel<Uninstalled>) -> Result {
        retired.iter_mut().fold(Ok(()), |result, item| {
            let finished = self.finish_uninstalled_compute(item.take());
            result.and(finished)
        })
    }

    /// Builds and installs a fresh compute queue for `reservation` as this owner's channel
    /// `channel_index`, from the kit and backing its SUBMIT provisioned: under the device mutex,
    /// allocating no device memory. Publish the pool row only after the channel and aliases
    /// are ready. On failure, cancel the QID and restore all three spares to the owner.
    fn install_fresh(
        &self,
        firmware: &mut super::Firmware,
        reservation: ComputeReservation,
        required: super::freelist::ComputeCapacity,
        channel_index: u8,
    ) -> (Result, Option<Uninstalled>, compute::Vacated) {
        let none = || compute::Vacated::spares(None, None, None);
        let mut backing = firmware.queues.take_fresh(self.owner, required);
        let installed = (|| {
            if backing.is_none() { return Err(ENOSPC); }
            if firmware.init.hosts_compute_aperture() && !firmware.init.has_compute_scheduler() {
                let scheduler = firmware.queues.prepared_scheduler.take().ok_or(EIO)?;
                firmware.init.install_compute_scheduler(scheduler)?;
            }
            let entry = firmware.queues.reserved(reservation)?;
            let queue = compute::Queue::new_channel(
                &mut backing,
                reservation.id,
                self.owner,
                self.context.clone(),
                self.shared.variant.pointers,
                self.shared.operand_state,
                self.shared.m5_board,
                self.shared.variant.compute,
                self.context.is_m5(),
                self.shared.variant.mcache,
                channel_index,
                |row| firmware.init.install_compute_pool(row),
            )?;
            entry.queue.put(Some(queue));
            Ok(())
        })();
        if installed.is_err() {
            let _ = firmware.queues.cancel_compute(reservation);
            if let Some((kit, pages, ring)) = backing {
                let unused = firmware.queues.put_back(self.owner, Some(pages), Some(ring), Some(kit));
                return (installed, None, unused);
            }
        }
        (installed, None, none())
    }

    fn grow_compute(&self, required: super::freelist::ComputeCapacity, admission: &Admission<'_>) -> Result {
        admission.check()?;
        {
            let state = self.shared.state.lock();
            let firmware = state.as_ref().ok_or(ENODEV)?;
            // Drop the lookup guard before scanning the owner's cells.
            if firmware.queues.compute_primary(self.owner).is_none() {
                // Shared away already: build_compute binds a channel, so allocate nothing here.
                return Err(EAGAIN);
            }
            if firmware
                .queues
                .compute
                .iter()
                .flatten()
                .filter_map(|entry| entry.queue.as_deref())
                .filter(|queue| queue.owner() == Some(self.owner))
                .all(|queue| queue.pool_fits(required))
            {
                return Ok(());
            }
        }
        let lease = self.shared.preparations.enter_until(admission)?;
        // This owner's own pages, which its SUBMIT provisioned or a queue gave back, taken once
        // growth needs them.
        let mut pages = None;
        let mut alias = None;
        let mut deferred = DeferredBatch::publication()?;
        let mut growth = None;
        // Set when the owner holds no queue any more. Until growth begins, its queue is an idle
        // channel that another owner's admission may share away (`share_idle`); only
        // build_compute binds a channel again, so no progress this loop waits for can end that
        // wait.
        let mut unbound = false;
        let result = (|| loop {
            // Growth waits for this queue's retirement and for firmware to consume the pool
            // release; both are progress the event worker reports. So does the return of this
            // owner's pages from a queue that gives them back.
            let observed = self.shared.progress.observe();
            let mut retired_siblings: PerChannel<Uninstalled> = Default::default();
            let result = (|| {
                let mut state = self.shared.state.lock();
                admission.check()?;
                let firmware = (*state).as_deref_mut().ok_or(ENODEV)?;
                if !lease.is_current() { return Err(EAGAIN); }
                if self.shared.crashed.load(Ordering::Acquire) { return Err(EIO); }
                firmware.scan_compute(None, &mut deferred)?;
                // Release sibling channels before growing the primary channel so undersized
                // sibling pools are detached and later re-acquired at the grown capacity.
                firmware.queues.drain_compute_siblings(self.owner, &mut retired_siblings)?;
                let fits = match firmware.queues.compute_primary(self.owner) {
                    Some(queue) => queue.pool_fits(required),
                    None => {
                        unbound = true;
                        return Err(EAGAIN);
                    }
                };
                if fits {
                    return Ok(None);
                }
                if pages.is_none() {
                    pages = firmware.queues.take_pages(self.owner, required);
                    if pages.is_none() {
                        // An idle queue holds them: the next pool pass gives them back.
                        firmware.queues.recall_backing(self.owner, required, false);
                        return Err(EAGAIN);
                    }
                }
                if alias.is_none() {
                    alias = Some(pages.as_mut().ok_or(EIO)?.map_client(self.context.vm())?);
                }
                let Some(mut queue) = firmware.queues.compute_primary(self.owner) else {
                    unbound = true;
                    return Err(EAGAIN);
                };
                if growth.is_none() {
                    let notify = queue.begin_growth(&firmware.init, required)?;
                    // Capture physical identity before any following fallible
                    // operation. Close can remove the owner-keyed lookup.
                    growth = queue.growth_token();
                    if notify {
                        fence(Ordering::SeqCst);
                        firmware.primary.notify(crate::g17::MSG_CONTROL_NOTIFY)?;
                    }
                }
                let mut old = queue.finish_growth(&firmware.init, &mut pages, &mut alias)?;
                drop(queue);
                // The smaller pages stay this owner's while it has compute commands.
                firmware.queues.keep_returned(&mut old);
                Ok(Some(old))
            })();
            self.finish_retired_compute(&mut retired_siblings)?;
            deferred.finish();
            match result {
                Ok(old) => { drop(old); return Ok(()); }
                // ensure_compute retries EAGAIN through build_compute, which binds a channel.
                Err(error) if error == EAGAIN && unbound => return Err(error),
                Err(error) if error == EAGAIN && lease.is_current() => {
                    self.shared.queue_events();
                    self.wait_release(&self.shared.progress, observed, admission)?;
                }
                Err(error) => return Err(error),
            }
        })();
        let mut retired = None;
        if result.is_err() {
            if let Some(token) = growth {
                let mut state = self.shared.state.lock();
                if let Some(firmware) = state.as_deref_mut() {
                    for index in 0..firmware.queues.compute.len() {
                        let Some(entry) = firmware.queues.compute[index].as_mut() else { continue; };
                        let Some(aborted) = entry.queue.as_deref_mut()
                            .map(|mut queue| queue.abort_growth(token)).transpose()? else { continue; };
                        if aborted == Some(true) {
                            // Keep the empty entry and QID reserved until all
                            // graph aliases have been destroyed outside the lock.
                            retired = entry.queue.take().map(|queue| (entry.reservation, queue));
                            break;
                        }
                    }
                }
            }
        }
        // Tentative replacement mappings also belong to this builder. Discard them before a
        // fresh QID can acquire a successor; unused pages stay this owner's.
        drop(alias.take());
        if let Some(unused) = pages.take() {
            let mut state = self.shared.state.lock();
            let unused = state.as_deref_mut()
                .map(|firmware| firmware.queues.put_back(self.owner, Some(unused), None, None));
            drop(state);
            drop(unused);
        }
        if growth.is_some() && result.is_err() {
            self.finish_uninstalled_compute(retired)?;
            self.shared.queue_events();
        }
        result
    }

    /// Re-arms the vacant queue `qid` reserved for this owner with its own spare backing, and
    /// binds it as compute channel `channel_index` (0: the primary; a sibling only while that
    /// index is still the owner's next free one). Allocates nothing: the owner's SUBMIT
    /// provisioned the backing, or a queue gave it back. Some(true): bound; Some(false): retry
    /// (the preparation epoch changed, the queue is no longer re-armable or the sibling index
    /// was taken); None: the owner's backing is not back yet, or a sibling has none.
    fn rearm_vacant(
        &self,
        qid: u8,
        channel_index: u8,
        required: super::freelist::ComputeCapacity,
        lease: &super::preparation::Lease,
        admission: &Admission<'_>,
    ) -> Result<Option<bool>> {
        let mut state = self.shared.state.lock();
        admission.check()?;
        let firmware = (*state).as_deref_mut().ok_or(ENODEV)?;
        if !lease.is_current() {
            return Ok(Some(false));
        }
        if let Err(error) = self.admission_open() { drop(state); return Err(error); }
        let ready = firmware.queues.compute.iter().flatten()
            .filter_map(|entry| entry.queue.as_deref())
            .any(|queue| queue.qid() == qid && queue.can_rearm() && queue.rearm_open(self.owner))
            && (channel_index == 0
                || firmware.queues.next_sibling_index(self.owner, self.compute_channels)
                    == Some(channel_index));
        if !ready { drop(state); return Ok(Some(false)); }
        let Some((pages, ring)) = firmware.queues.take_set(self.owner, required) else {
            if channel_index != 0 {
                firmware.queues.want_sibling(self.owner);
            } else {
                // Its set may sit on an idle queue, its ring on one with smaller pages: there it
                // would wait out the admission.
                firmware.queues.recall_backing(self.owner, required, true);
            }
            return Ok(None);
        };
        let (mut pages, mut ring) = (Some(pages), Some(ring));
        let (descriptor, mut vacated) = match firmware.queues.rearm_compute(qid, self.owner, &mut pages, &mut ring) {
            Ok(rearmed) => rearmed,
            Err(error) => {
                // The set goes back to its owner for the retry; what it does not keep is
                // freed after the device guard.
                let unused = firmware.queues.put_back(self.owner, pages, ring, None);
                drop(state);
                drop(unused);
                return if error == EAGAIN { Ok(Some(false)) } else { Err(error) };
            }
        };
        // A ring the queue still held goes back to its owner; the rest is dropped after the
        // device guard.
        if let Some(vacated) = vacated.as_mut() {
            firmware.queues.keep_returned(vacated);
        }
        // The firmware consumed this slot's release before the backing
        // was dropped; the row is rewritten before the queue is kicked. Should either fail,
        // the queue keeps the owner's set, tagged for it to recall.
        let bound = firmware.init.install_compute_pool(descriptor)
            .and_then(|()| firmware.queues.bind_rearmed(qid, self.owner, &self.context, channel_index));
        // A primary channel re-armed here was found for an owner without a queue: its kit is unused.
        if bound.is_ok() && channel_index == 0 {
            firmware.queues.note_kit_unused(self.owner);
        }
        drop(state);
        drop(vacated);
        bound.map(|()| Some(true))
    }

    fn build_compute(&self, required: super::freelist::ComputeCapacity, admission: &Admission<'_>) -> Result {
        admission.check()?;
        self.admission_open()?;
        let min_span = self.compute_lower_span(required);
        loop {
            match self.shared_compute(admission) {
                Err(error) if error == EAGAIN => continue,
                result => {
                    result?;
                    break;
                }
            }
        }
        loop {
            admission.check()?;
            // Sampled before any capacity check of this attempt.
            let observed = self.shared.channels.observe();
            let lease = self.shared.preparations.enter_until(admission)?;
            let mut reclaimed = None;
            let built = {
                let mut state = self.shared.state.lock();
                admission.check()?;
                let firmware = (*state).as_deref_mut().ok_or(ENODEV)?;
                if self
                    .shared
                    .crashed
                    .load(core::sync::atomic::Ordering::Acquire)
                {
                    return Err(EIO);
                }
                self.admission_open()?;
                let had_queue = firmware.queues.compute_primary(self.owner).is_some();
                let rebound = match firmware.queues.rebind_compute(self.owner, &self.context, required, admission) {
                    Err(error) if error == ENOSPC => {
                        // Channel-occupancy or forced-giveback wait, not a backing allocation
                        // failure: publish any marked releases without evicting warm idle pools.
                        drop(state);
                        drop(lease);
                        self.wait_channels(observed, admission, false, min_span)?;
                        continue;
                    }
                    result => result?,
                };
                match rebound {
                    Rebind::Done => {
                        if !had_queue {
                            firmware.queues.note_kit_unused(self.owner);
                        }
                        return Ok(());
                    }
                    Rebind::Grow => { drop(state); drop(lease); return self.grow_compute(required, admission); }
                    Rebind::Rearm(qid) => Err(qid),
                    Rebind::Fresh => {
                        // This owner's backing may still be on its way back from a queue.
                        if !firmware.queues.can_build_fresh(self.owner, required) {
                            drop(state);
                            drop(lease);
                            self.wait_channels(observed, admission, false, min_span)?;
                            continue;
                        }
                        let reservation = match firmware
                            .queues
                            .reserve_compute_reclaiming(self.owner, &mut reclaimed)
                        {
                            Ok(reservation) => reservation,
                            Err(error) if error == EAGAIN => {
                                // All physical channels are occupied. Retain their
                                // USC backing for exact-retirement handoff; releasing
                                // it cannot create a QID and forces fresh allocation.
                                drop(state);
                                drop(reclaimed);
                                drop(lease);
                                self.wait_channels(observed, admission, false, min_span)?;
                                continue;
                            }
                            Err(error) if error == ENOSPC => {
                                let extra = if reclaimed.is_some() {
                                    None
                                } else {
                                    firmware.queues.reclaim_unused_render_spare(None, true)?
                                };
                                drop(state);
                                drop(reclaimed);
                                if extra.is_none() {
                                    return Err(error);
                                }
                                drop(extra);
                                continue;
                            }
                            Err(error) => return Err(error),
                        };
                        Ok(self.install_fresh(firmware, reservation, required, 0))
                    }
                }
            };
            drop(reclaimed);
            let (result, retired, unused) = match built {
                Ok(built) => built,
                Err(qid) => {
                    // bind_reusable reserved `qid` for this owner: any outcome but binding it
                    // ends the reservation, so another owner may re-arm it.
                    let result = self.rearm_vacant(qid, 0, required, &lease, admission);
                    if !matches!(result, Ok(Some(true))) {
                        if let Some(firmware) = self.shared.state.lock().as_deref_mut() {
                            firmware.queues.release_rearm(qid, self.owner);
                        }
                    }
                    match result? {
                        Some(true) => return Ok(()),
                        Some(false) => continue,
                        None => {
                            drop(lease);
                            self.wait_channels(observed, admission, false, min_span)?;
                            continue;
                        }
                    }
                }
            };
            drop(unused);
            // The old aliases must disappear before a waiting constructor can
            // reuse the QID and its queue-local free-list identity. Keep the
            // preparation lease until both mappings and reservation are gone.
            self.finish_uninstalled_compute(retired)?;
            drop(lease);
            if result == Err(ENOSPC) {
                self.wait_channels(observed, admission, false, min_span)?;
                continue;
            }
            if result != Err(EAGAIN) { return result; }
        }
    }

    /// Best-effort acquisition of an additional compute channel with its own dedicated compute
    /// pool for a multi-channel M5 owner, from the source [`Registry::sibling_source`] names: a
    /// warm reusable queue is bound at once, a vacant one is re-armed with the owner's spare
    /// backing and bound as [`Self::rearm_vacant`] re-arms a primary's, a fresh QID gets a new
    /// queue from the owner's spares, and an idle queue still holding another VM's (or another
    /// owner's) pool is given back for the next attempt. An owner waiting for its first channel
    /// goes first. Never blocks or fails the submission if no sibling is available; without
    /// spare backing, the owner's next SUBMIT provisions some.
    fn try_add_compute_sibling(
        &self,
        required: super::freelist::ComputeCapacity,
        admission: &Admission<'_>,
    ) -> Result<bool> {
        if self.compute_channels <= 1 || !self.context.is_m5() {
            return Ok(false);
        }
        admission.check()?;
        let lease = self.shared.preparations.enter_until(admission)?;
        let (source, channel_index) = {
            let mut state = self.shared.state.lock();
            admission.check()?;
            let firmware = (*state).as_deref_mut().ok_or(ENODEV)?;
            if !lease.is_current() || self.shared.crashed.load(Ordering::Acquire) {
                return Ok(false);
            }
            if self.admission_open().is_err()
                || self.shared.channels.has_waiters()
                || !firmware.queues.wants_compute_sibling(
                    self.owner,
                    &self.context,
                    self.compute_channels,
                    required,
                )
            {
                return Ok(false);
            }
            let Some(channel_index) = firmware
                .queues
                .next_sibling_index(self.owner, self.compute_channels)
            else {
                return Ok(false);
            };
            let source = match firmware.queues.sibling_source(self.owner, &self.context, required) {
                None => return Ok(false),
                Some(SiblingSource::Warm(_)) => {
                    return Ok(firmware.queues.bind_reusable_sibling(
                        self.owner,
                        &self.context,
                        self.compute_channels,
                        required,
                    )? == Some(true));
                }
                Some(SiblingSource::Foreign(qid)) => {
                    firmware.queues.give_back_foreign(qid)?;
                    drop(state);
                    // A full event pass releases its pool; a later kick re-arms it.
                    self.shared.queue_events();
                    return Ok(false);
                }
                Some(SiblingSource::Vacant(qid)) => {
                    firmware.queues.reserve_rearm(qid, self.owner)?;
                    Err(qid)
                }
                Some(SiblingSource::Fresh) => {
                    if !firmware.queues.can_build_fresh(self.owner, required) {
                        firmware.queues.want_sibling(self.owner);
                        return Ok(false);
                    }
                    match firmware
                        .queues
                        .reserve_compute_channel(self.owner, self.compute_channels)
                    {
                        Ok(reservation) => {
                            Ok(self.install_fresh(firmware, reservation, required, channel_index))
                        }
                        Err(_) => return Ok(false),
                    }
                }
            };
            (source, channel_index)
        };
        let (result, retired, unused) = match source {
            Ok(built) => built,
            Err(qid) => {
                // The reservation ends with any outcome but binding the queue.
                let result = self.rearm_vacant(
                    qid,
                    channel_index,
                    required,
                    &lease,
                    admission,
                );
                let bound = matches!(result, Ok(Some(true)));
                if !bound {
                    if let Some(firmware) = self.shared.state.lock().as_deref_mut() {
                        firmware.queues.release_rearm(qid, self.owner);
                    }
                }
                drop(lease);
                // As for a fresh sibling, a failed re-arm leaves the owner on its bound channels.
                admission.check()?;
                return Ok(bound);
            }
        };
        drop(unused);
        // Best effort, as the sibling itself.
        let _ = self.finish_uninstalled_compute(retired);
        drop(lease);
        Ok(result.is_ok())
    }
}

/// One device transaction can fail each retained kick once and then retire it.
/// The physical namespace bounds the batch independently of open logical queues.
/// Collection failure leaves the engine's Active owner intact for a stopped retry.
pub(super) struct DeferredBatch {
    object_pool: Option<Arc<super::object::Pool>>,
    has_source_completions: bool,
    source_count: usize,
    values: KVVec<super::completion::Deferred>,
    /// Exited owners detached from idle retained compute queues and the backing
    /// of vacated pools: unmapping and freeing happen in `finish`, off-lock.
    bindings: KVVec<super::queue::compute::Binding>,
    vacated: KVVec<super::queue::compute::Vacated>,
    /// Backing of render pools vacated for evicted idle clients, or given back
    /// by a capacity wait's reclaim.
    render: KVVec<super::freelist::RenderBacking>,
    /// Tiler-heap extensions removed from idle heaps, with their aliases.
    tvb: KVVec<super::buffer::TvbRelease>,
}
impl DeferredBatch {
    const DEPTH: usize = if crate::hw::t8140::queues::RENDER_DEPTH_MAX as usize
        > crate::hw::t8140::queues::COMPUTE_DEPTH
    {
        crate::hw::t8140::queues::RENDER_DEPTH_MAX as usize
    } else {
        crate::hw::t8140::queues::COMPUTE_DEPTH
    };

    /// Reused by the sole event work item; no allocation on a completion pass.
    pub(super) fn worker() -> Result<Self> {
        Self::with_capacity(2 * QIDS * Self::DEPTH, QIDS)
    }
    /// One publication can quarantine only its selected physical queue/pair.
    /// VM-wide settlement is a separate transaction before publishing its error.
    fn publication() -> Result<Self> {
        Self::with_capacity(2 * Self::DEPTH, 0)
    }
    /// The reclaim transaction of a capacity wait: also room for every vacated
    /// compute pool and render pool it gives back, which `finish` frees off-lock.
    fn reclaim() -> Result<Self> {
        let mut batch = Self::publication()?;
        batch.vacated = KVVec::with_capacity(QIDS, GFP_KERNEL)?;
        batch.render = KVVec::with_capacity(crate::hw::t8140::queues::RENDER_SLOTS, GFP_KERNEL)?;
        Ok(batch)
    }
    /// No room at all: allocates nothing.
    fn empty() -> Self {
        Self {
            object_pool: None,
            has_source_completions: false,
            source_count: 0,
            values: KVVec::new(),
            bindings: KVVec::new(),
            vacated: KVVec::new(),
            render: KVVec::new(),
            tvb: KVVec::new(),
        }
    }
    /// Holds nothing: finished, or never used.
    pub(super) fn flush(&mut self) {
        if !self.is_idle() {
            self.finish();
        }
    }
    pub(super) fn is_idle(&self) -> bool {
        self.object_pool.is_none()
            && !self.has_source_completions
            && self.source_count == 0
            && self.values.is_empty()
            && self.bindings.is_empty()
            && self.vacated.is_empty()
            && self.render.is_empty()
            && self.tvb.is_empty()
    }
    fn with_capacity(capacity: usize, detached: usize) -> Result<Self> {
        let render_slots = if detached != 0 {
            crate::hw::t8140::queues::RENDER_SLOTS
        } else {
            0
        };
        Ok(Self {
            object_pool: None,
            has_source_completions: false,
            source_count: 0,
            values: KVVec::with_capacity(capacity, GFP_KERNEL)?,
            bindings: KVVec::with_capacity(detached, GFP_KERNEL)?,
            vacated: KVVec::with_capacity(detached, GFP_KERNEL)?,
            render: KVVec::with_capacity(render_slots, GFP_KERNEL)?,
            tvb: KVVec::with_capacity(render_slots, GFP_KERNEL)?,
        })
    }
    /// Keeps the detached owner's unmapping and VM teardown out of the device
    /// mutex. Without reserved room the binding is dropped here instead.
    pub(super) fn defer_binding(&mut self, binding: super::queue::compute::Binding) {
        if let Err(binding) = self.bindings.push_within_capacity(binding) {
            drop(binding);
        }
    }
    /// Room for one more vacated render backing; the caller vacates no more.
    pub(super) fn render_backing_room(&self) -> bool {
        self.render.len() < self.render.capacity()
    }
    pub(super) fn defer_render_backing(&mut self, backing: super::freelist::RenderBacking) {
        if let Err(backing) = self.render.push_within_capacity(backing) {
            drop(backing);
        }
    }
    pub(super) fn tvb_room(&self) -> bool {
        self.tvb.len() < self.tvb.capacity()
    }
    pub(super) fn defer_tvb(&mut self, release: super::buffer::TvbRelease) {
        if let Err(release) = self.tvb.push_within_capacity(release) {
            drop(release);
        }
    }
    pub(super) fn vacated_room(&self) -> bool {
        self.vacated.len() < self.vacated.capacity()
    }
    pub(super) fn defer_vacated(&mut self, vacated: super::queue::compute::Vacated) {
        if let Err(vacated) = self.vacated.push_within_capacity(vacated) {
            drop(vacated);
        }
    }
    /// A recovery pass can fail and retire each retained command at most once.
    /// Reserve before changing queues, plus a full publication for its caller.
    /// Healthy submissions keep the small publication collector unchanged.
    fn reserve_replays(&mut self, commands: usize) -> Result {
        self.values
            .reserve(2 * commands + 2 * Self::DEPTH, GFP_KERNEL)?;
        Ok(())
    }
    /// Applies lock-visible side effects of collecting `value` (poisoning VM
    /// status and recording source-retirement/error state) before storing it.
    fn prepare_push(value: &super::completion::Deferred) {
        use super::completion::Deferred;
        // Publishers may acquire the device mutex as soon as this pass drops
        // it. Expose terminal VM status now, before off-lock fence callbacks.
        // Recovery-spared and cancelled commands never poison their VM.
        if let Deferred::FailedOwned(completion, error) = value {
            if completion.poisons(*error) {
                completion.status().record(*error);
            }
        }
        match value {
            Deferred::Retired(completion, Err(error)) | Deferred::Drained(completion, Err(error))
            | Deferred::FailedOwned(completion, error) | Deferred::Unpublished(completion, error) =>
                { completion.note_input_error(*error); },
            Deferred::Retired(completion, Ok(_))
            | Deferred::RetiredCompute(completion, _, _)
            | Deferred::Drained(completion, Ok(_)) => completion.note_source_retired(),
            _ => {},
        }
    }
    fn note_queued(value: &super::completion::Deferred) -> bool {
        use super::completion::Deferred;
        // A later publisher can borrow this pair before finish signals its old
        // fence. Publish the exact completion's witness only after collection
        // succeeds; failure fences and rejected events are not retirement.
        if let Deferred::Retired(completion, _)
            | Deferred::RetiredCompute(completion, _, _)
            | Deferred::Drained(completion, _)
            | Deferred::Release(completion) = value
        {
            completion.note_retirement_queued();
            completion.sources().is_some()
        } else {
            false
        }
    }
    pub(super) fn push(&mut self, value: super::completion::Deferred) -> Result {
        Self::prepare_push(&value);
        self.values.push_within_capacity(value).map_err(|_| EIO)?;
        if let Some(last) = self.values.last() {
            if Self::note_queued(last) {
                self.has_source_completions = true;
                self.source_count += 1;
            }
        }
        Ok(())
    }
    /// Completions collected so far.
    pub(super) fn pending(&self) -> usize {
        self.values.len()
    }
    /// Whether the preallocated batch still has room for at least `need` entries.
    pub(super) fn has_room(&self, need: usize) -> bool {
        self.values.capacity().saturating_sub(self.values.len()) >= need
    }
    /// Called only after releasing the device mutex.
    pub(super) fn finish(&mut self) {
        if self.is_idle() {
            return;
        }
        use super::completion::Deferred;
        if self.has_source_completions {
            // Convergence is bounded by the number of source-bearing completions:
            // each iteration can propagate an error through at most one source
            // chain, so `source_count` iterations suffice.
            for _ in 0..self.source_count {
                let mut changed = false;
                for value in &self.values {
                    if let Deferred::Retired(completion, Ok(_))
                        | Deferred::RetiredCompute(completion, _, _)
                        | Deferred::Drained(completion, Ok(_)) = value
                    {
                        if let Err(error) = completion.check_source_inputs() {
                            changed |= completion.note_input_error(error);
                        }
                    }
                }
                if !changed { break; }
            }
        }
        self.has_source_completions = false;
        self.source_count = 0;
        unsafe extern "C" {
            fn asahi_g17_rt_ev_begin_inline();
            fn asahi_g17_rt_ev_end_inline();
        }
        // SAFETY: no-op outside `aurora_g17_rt_ev`; drains woken RtSchedulers inline.
        unsafe { asahi_g17_rt_ev_begin_inline() };
        for value in self.values.drain_all() {
            value.finish();
        }
        // SAFETY: paired with `asahi_g17_rt_ev_begin_inline` on this same thread.
        unsafe { asahi_g17_rt_ev_end_inline() };
        for binding in self.bindings.drain_all() {
            drop(binding);
        }
        for vacated in self.vacated.drain_all() {
            drop(vacated);
        }
        for backing in self.render.drain_all() {
            drop(backing);
        }
        for release in self.tvb.drain_all() {
            drop(release);
        }
        if let Some(pool) = self.object_pool.take() {
            pool.reap_deferred(super::channel::control_witnessed());
        }
    }
}

struct OverflowEntry {
    owner: u64,
    deferred: super::completion::Deferred,
}

/// Preallocated per-backend publication batches plus an allocation-free
/// overflow collector used only when every spare batch is simultaneously lent.
pub(super) struct SparePool {
    slots: [Option<KBox<DeferredBatch>>; Self::SLOTS],
    next_overflow_owner: u64,
    overflow: KVVec<OverflowEntry>,
}
impl SparePool {
    /// Four preallocated batches cover simultaneous compute/render scheduler
    /// workers and direct ioctl publishers on the same backend.
    const SLOTS: usize = 4;

    fn new() -> Result<Self> {
        Ok(Self {
            slots: [
                Some(KBox::new(DeferredBatch::publication()?, GFP_KERNEL)?),
                Some(KBox::new(DeferredBatch::publication()?, GFP_KERNEL)?),
                Some(KBox::new(DeferredBatch::publication()?, GFP_KERNEL)?),
                Some(KBox::new(DeferredBatch::publication()?, GFP_KERNEL)?),
            ],
            next_overflow_owner: 0,
            overflow: KVVec::with_capacity(2 * DeferredBatch::DEPTH, GFP_KERNEL)?,
        })
    }

    fn alloc_overflow_owner(&mut self) -> u64 {
        let next = self.next_overflow_owner.wrapping_add(1);
        self.next_overflow_owner = if next == 0 { 1 } else { next };
        self.next_overflow_owner
    }

    fn pop(&mut self) -> Option<KBox<DeferredBatch>> {
        for slot in &mut self.slots {
            if let Some(batch) = slot.take() {
                return Some(batch);
            }
        }
        None
    }

    fn put(&mut self, batch: KBox<DeferredBatch>) -> Option<KBox<DeferredBatch>> {
        for slot in &mut self.slots {
            if slot.is_none() {
                *slot = Some(batch);
                return None;
            }
        }
        Some(batch)
    }
}

/// A lazy handle to a [`DeferredBatch::publication`] borrowed from a [`Backend`]'s
/// leaf-locked [`SparePool`] only when a publication defers work or enters a slow path.
/// Lazy event storage of [`PublicationBatch`], kept separate from inline doorbell
/// state so direct hosts can flush mismatched doorbells while `push()` borrows events.
pub(super) struct PublicationEvents<'a> {
    spare: &'a kernel::sync::Mutex<SparePool>,
    batch: Option<KBox<DeferredBatch>>,
    overflow_owner: u64,
}

impl<'a> PublicationEvents<'a> {
    #[inline]
    fn lazy(spare: &'a kernel::sync::Mutex<SparePool>) -> Self {
        Self {
            spare,
            batch: None,
            overflow_owner: 0,
        }
    }

    #[inline]
    fn is_untouched(&self) -> bool {
        self.batch.is_none() && self.overflow_owner == 0
    }

    #[cold]
    #[inline(never)]
    fn acquire_cold(&mut self) -> Result<&mut DeferredBatch> {
        if self.overflow_owner != 0 {
            self.drain_overflow_cold();
        }
        let taken = self.spare.lock().pop();
        let batch = match taken {
            Some(batch) => batch,
            None => KBox::new(DeferredBatch::publication()?, GFP_KERNEL)?,
        };
        Ok(&mut **self.batch.insert(batch))
    }

    #[inline]
    fn ensure(&mut self) -> Result<&mut DeferredBatch> {
        if self.batch.is_none() {
            return self.acquire_cold();
        }
        if self.overflow_owner != 0 {
            self.drain_overflow_cold();
        }
        self.batch.as_mut().map(|batch| &mut **batch).ok_or(EINVAL)
    }

    /// Collects a deferred completion without ever allocating under publication
    /// locks: borrows a preallocated spare batch when available, and otherwise
    /// falls back to the preallocated pool overflow tagged with this handle's
    /// owner id so mid-quarantine pushes cannot fail with `ENOMEM`, drop
    /// failure settlement, or be drained before this publisher drops its locks.
    #[cold]
    #[inline(never)]
    pub(super) fn push(&mut self, value: super::completion::Deferred) -> Result {
        if let Some(batch) = self.batch.as_mut() {
            return batch.push(value);
        }
        if self.overflow_owner == 0 {
            if let Some(batch) = self.spare.lock().pop() {
                return self.batch.insert(batch).push(value);
            }
        }
        DeferredBatch::prepare_push(&value);
        let overflow_res = {
            let mut guard = self.spare.lock();
            let owner = if self.overflow_owner != 0 {
                self.overflow_owner
            } else {
                guard.alloc_overflow_owner()
            };
            match guard.overflow.push_within_capacity(OverflowEntry {
                owner,
                deferred: value,
            }) {
                Ok(()) => {
                    if let Some(last) = guard.overflow.last() {
                        let _ = DeferredBatch::note_queued(&last.deferred);
                    }
                    Ok(owner)
                }
                Err(rejected) => Err(rejected.0.deferred),
            }
        };
        match overflow_res {
            Ok(owner) => {
                self.overflow_owner = owner;
                Ok(())
            }
            Err(rejected) => {
                drop(rejected);
                Err(EIO)
            }
        }
    }

    #[cold]
    #[inline(never)]
    fn drain_overflow_cold(&mut self) {
        use super::completion::Deferred;
        let owner = core::mem::take(&mut self.overflow_owner);
        if owner == 0 {
            return;
        }
        loop {
            let next = {
                let mut guard = self.spare.lock();
                guard
                    .overflow
                    .iter()
                    .position(|entry| entry.owner == owner)
                    .and_then(|idx| guard.overflow.remove(idx).ok())
                    .map(|entry| entry.deferred)
            };
            let Some(value) = next else {
                return;
            };
            if let Deferred::Retired(completion, Ok(_))
                | Deferred::RetiredCompute(completion, _, _)
                | Deferred::Drained(completion, Ok(_)) = &value
            {
                if let Err(error) = completion.check_source_inputs() {
                    let _ = completion.note_input_error(error);
                }
            }
            value.finish();
        }
    }

    #[inline]
    fn finish_batch(&mut self) {
        if self.overflow_owner != 0 {
            self.drain_overflow_cold();
        }
        if let Some(batch) = self.batch.as_mut() {
            batch.finish();
        }
    }

    #[cold]
    #[inline(never)]
    fn return_cold(spare: &kernel::sync::Mutex<SparePool>, batch: KBox<DeferredBatch>) {
        if !batch.is_idle() {
            return;
        }
        let excess = spare.lock().put(batch);
        drop(excess);
    }
}

impl Drop for PublicationEvents<'_> {
    #[inline]
    fn drop(&mut self) {
        if self.overflow_owner != 0 {
            self.drain_overflow_cold();
        }
        if let Some(batch) = self.batch.take() {
            Self::return_cold(self.spare, batch);
        }
    }
}

/// Healthy direct publications never lock `spare`, scan `is_idle`, or run `finish`.
pub(super) struct PublicationBatch<'a> {
    events: PublicationEvents<'a>,
    doorbells: Option<&'a mut InlineDoorbell>,
    defer_doorbell: bool,
    direct_handled: bool,
}
impl<'a> PublicationBatch<'a> {
    #[inline]
    fn lazy(spare: &'a kernel::sync::Mutex<SparePool>) -> Self {
        Self {
            events: PublicationEvents::lazy(spare),
            doorbells: None,
            defer_doorbell: false,
            direct_handled: false,
        }
    }

    #[inline]
    pub(super) fn set_doorbell(
        &mut self,
        doorbells: &'a mut InlineDoorbell,
        defer_doorbell: bool,
    ) {
        self.doorbells = Some(doorbells);
        self.defer_doorbell = defer_doorbell;
    }

    #[inline]
    pub(super) fn can_defer_doorbell(&self) -> bool {
        self.defer_doorbell && self.doorbells.is_some()
    }

    #[inline]
    pub(super) fn has_pending_doorbell_for(&self, engine: super::job::Engine) -> bool {
        self.doorbells
            .as_ref()
            .is_some_and(|d| d.is_pending_for(engine))
    }

    #[inline]
    pub(super) fn doorbells_mut(&mut self) -> Option<&mut InlineDoorbell> {
        self.doorbells.as_deref_mut()
    }

    #[inline]
    pub(super) fn split_direct(
        &mut self,
    ) -> (&mut PublicationEvents<'a>, Option<&mut InlineDoorbell>) {
        (&mut self.events, self.doorbells.as_deref_mut())
    }

    #[inline]
    pub(super) fn mark_direct_handled(&mut self) {
        self.direct_handled = true;
    }

    #[inline]
    pub(super) fn direct_handled(&self) -> bool {
        self.direct_handled
    }

    #[inline]
    pub(super) fn is_untouched(&self) -> bool {
        self.events.is_untouched()
    }

    /// Acquires a mutable [`DeferredBatch`] off publication locks for slow-path
    /// publishers that may wait or allocate.
    #[inline]
    pub(super) fn ensure(&mut self) -> Result<&mut DeferredBatch> {
        self.events.ensure()
    }

    #[inline]
    pub(super) fn push(&mut self, value: super::completion::Deferred) -> Result {
        self.events.push(value)
    }

    #[inline]
    pub(super) fn finish_batch(&mut self) {
        self.events.finish_batch()
    }
}

struct ComputeHost<'a> {
    shared: &'a Arc<super::Shared>,
    init: &'a super::initdata::InitData,
    regs: &'a crate::regs::G17Resources,
    port: &'a super::port::Port,
    outer: Option<super::port::OuterClaim<'a>>,
    m5_outer: Option<kernel::sync::MutexGuard<'a, Option<(u32, u64, u64)>>>,
    /// M5: the shared compute ring's room check of this publication, by priority.
    outer_cursors: Option<(u8, [u32; 3])>,
    effort: &'a mut super::power::Effort,
    qids: &'a mut kick::QueueIds,
    generation: u64,
}
impl compute::Host for ComputeHost<'_> {
    fn next_compute_publication(&mut self) -> Result<u64> {
        Ok(self.port.next_publication())
    }
    fn epoch(&self) -> Result<(u64, u32)> {
        Ok((
            self.generation,
            super::recovery::Memory::recovery_state(self.init)?,
        ))
    }
    fn prepare_compute_shared(&mut self) -> Result {
        // The global compute state is G17P's; M5 has none to activate.
        if self.init.is_m5() {
            return Ok(());
        }
        self.init.activate_compute()
    }
    fn qos_publish(
        &mut self,
        owner: qos::Owner,
        scheduler: u64,
        policy: super::fw::queue::Policy,
    ) -> Result<qos::Publication> {
        self.port.qos_publish(owner, scheduler, policy)
    }
    fn qos_cancel(&mut self, publication: qos::Publication) -> Result {
        self.port.qos_cancel(publication)
    }
    fn publish_qid(&mut self, id: kick::Id) -> Result {
        self.qids.publish(id)
    }
    fn register_queue(&mut self, queue: &super::fw::kick::KsmQueue) -> Result {
        self.port.register_queues(core::slice::from_ref(queue))
    }
    fn publish_outer(&mut self, priority: u8, slot: &super::fw::channels::WorkSlot) -> Result {
        if self.init.is_m5() {
            // The room check's sample serves the first record only: it moves the producer.
            let cursors = self.outer_cursors.take()
                .filter(|&(checked, _)| checked == priority)
                .map(|(_, cursors)| cursors);
            return self.init.publish_work_at(priority, slot, cursors).map(|_| ());
        }
        self.port.publish_compute(self.outer.take().ok_or(EIO)?, slot).map(|_| ())
    }
    fn notify(&mut self, message: u64) -> Result {
        // Every M5 pipe-2 doorbell (0x83) is noted in the firmware's submission history first,
        // as the render doorbell notes its pair.
        if self.init.is_m5() && message >> super::MSG_TYPE_SHIFT == 0x83 && message & 3 == 2 {
            if let Some(guard) = self.m5_outer.as_mut() {
                if let Err(error) = self.port.note_m5_submission_history_locked(guard, 1) {
                    pr_warn!("asahi: M5 submission history skipped: {:?}\n", error);
                }
                // Drop `m5_outer` before ringing the mailbox doorbell so competing M5 submitters
                // do not wait behind mailbox I/O.
                self.m5_outer = None;
            } else if let Err(error) = self.init.note_m5_submission_history(1) {
                pr_warn!("asahi: M5 submission history skipped: {:?}\n", error);
            }
        }
        self.port.notify(message)
    }
    fn note_submission(&mut self) -> Result {
        let now = super::now_ns();
        self.shared.note_submitter();
        self.port.note_gpu_activity_at(now);
        self.shared.note_gpu_activity_at(now);
        self.effort.submit();
        self.effort.note_waiters(now, super::fence::waiters());
        self.effort.note_compute_waiters(now, super::fence::compute_waiters());
        self.effort.note_bound(self.shared.feed.busy_run());
        if self.effort.bound() {
            self.port.lift_busy_if_below_top(now);
        }
        super::Firmware::apply_shared_effort(
            self.shared,
            self.init,
            self.effort,
            self.port,
            super::power::FULL_EFFORT,
        )
    }
    fn submit_m5(&mut self, submission: &super::fw::m5::queue::HardwareSubmission) -> Result {
        // Compute only (publication); render pairs submit through
        // Firmware::submit_m5_render_pair, which keeps its own order.
        if let Some(guard) = self.m5_outer.as_ref() {
            self.port.submit_m5_work_held_locked(guard, submission)
        } else {
            self.port.submit_m5_work_held(submission)
        }
    }
    fn configure_m5(&mut self, submission: &super::fw::m5::queue::HardwareSubmission) -> Result {
        if let Some(guard) = self.m5_outer.as_ref() {
            self.port.submit_m5_work_transient_locked(guard, submission)
        } else {
            self.port.submit_m5_work_transient(submission)
        }
    }
}

/// Per-publication doorbell disposition for direct inline publishers.
#[derive(Clone, Copy)]
pub(in crate::g17::runtime) struct DoorbellAction {
    allow_defer: bool,
    pub(in crate::g17::runtime) deferred: Option<u64>,
}

impl DoorbellAction {
    pub(in crate::g17::runtime) const fn new(allow_defer: bool) -> Self {
        Self {
            allow_defer,
            deferred: None,
        }
    }

    pub(in crate::g17::runtime) fn defer(&mut self, message: u64) -> bool {
        if self.allow_defer {
            self.deferred = Some(message);
            true
        } else {
            false
        }
    }
}

/// Coalesced work doorbells held per engine across an inline submit batch.
///
/// Holds a preparation lease while a doorbell is pending so the session port stays
/// live and sleep/recovery drains wait until every pending doorbell has been rung.
pub(crate) struct InlineDoorbell {
    pending: [Option<DeferredDoorbell>; 2],
    order: [Option<super::job::Engine>; 2],
    error: Option<Error>,
}

struct DeferredDoorbell {
    engine: super::job::Engine,
    message: u64,
    generation: u64,
    lease: super::preparation::Lease,
}

impl InlineDoorbell {
    pub(super) const fn new() -> Self {
        Self {
            pending: [None, None],
            order: [None, None],
            error: None,
        }
    }

    pub(in crate::g17::runtime) fn is_pending(&self) -> bool {
        self.pending[0].is_some() || self.pending[1].is_some()
    }

    pub(in crate::g17::runtime) fn is_pending_for(&self, engine: super::job::Engine) -> bool {
        self.pending[engine.index()].is_some()
    }

    fn push_order(&mut self, engine: super::job::Engine) {
        if self.order[0] == Some(engine) || self.order[1] == Some(engine) {
            return;
        }
        if self.order[0].is_none() {
            self.order[0] = Some(engine);
        } else {
            self.order[1] = Some(engine);
        }
    }

    fn remove_order(&mut self, engine: super::job::Engine) {
        if self.order[0] == Some(engine) {
            self.order[0] = self.order[1].take();
        } else if self.order[1] == Some(engine) {
            self.order[1] = None;
        }
    }

    fn latch_error(&mut self, error: Error) {
        if self.error.is_none() {
            self.error = Some(error);
        }
    }

    pub(in crate::g17::runtime) fn matches(
        &self,
        engine: super::job::Engine,
        message: u64,
        generation: u64,
    ) -> bool {
        self.pending[engine.index()].as_ref().is_some_and(|pending| {
            pending.engine == engine
                && pending.message == message
                && pending.generation == generation
        })
    }

    fn flush_engine(
        &mut self,
        engine: super::job::Engine,
        mut flush_pending: impl FnMut(
            super::job::Engine,
            u64,
            u64,
            &super::preparation::Lease,
        ) -> Result,
    ) -> Result {
        self.remove_order(engine);
        let Some(pending) = self.pending[engine.index()].take() else {
            return Ok(());
        };
        let result = flush_pending(
            pending.engine,
            pending.message,
            pending.generation,
            &pending.lease,
        );
        drop(pending.lease);
        if let Err(error) = result {
            self.latch_error(error);
        }
        result
    }

    /// Defers `(engine, message, generation)` holding `lease`.
    ///
    /// A matching pending doorbell for `engine` keeps its existing lease (dropping
    /// the new one). A mismatched pending doorbell for `engine` is flushed via
    /// `flush_pending` before the new one is recorded. Pending doorbells for the
    /// other engine stay deferred independently.
    pub(in crate::g17::runtime) fn record_deferred(
        &mut self,
        engine: super::job::Engine,
        message: u64,
        generation: u64,
        lease: super::preparation::Lease,
        flush_pending: impl FnMut(
            super::job::Engine,
            u64,
            u64,
            &super::preparation::Lease,
        ) -> Result,
    ) -> Result {
        if self.matches(engine, message, generation) {
            drop(lease);
            return Ok(());
        }
        if self.is_pending_for(engine) {
            self.flush_engine(engine, flush_pending)?;
        }
        self.pending[engine.index()] = Some(DeferredDoorbell {
            engine,
            message,
            generation,
            lease,
        });
        self.push_order(engine);
        Ok(())
    }

    /// Rings `(engine, message, generation)` immediately via `ring_new`.
    ///
    /// Any mismatched pending doorbell for `engine` is flushed via `flush_pending`
    /// before `ring_new` runs so older deferred work always rings ahead of newer
    /// work. A matching pending doorbell keeps its lease held across `ring_new` so
    /// no drain races underneath, and is cleared once `ring_new` succeeds.
    pub(in crate::g17::runtime) fn ring_immediate(
        &mut self,
        engine: super::job::Engine,
        message: u64,
        generation: u64,
        flush_pending: impl FnMut(
            super::job::Engine,
            u64,
            u64,
            &super::preparation::Lease,
        ) -> Result,
        ring_new: impl FnOnce() -> Result,
    ) -> Result {
        let matched = self.matches(engine, message, generation);
        if !matched && self.is_pending_for(engine) {
            self.flush_engine(engine, flush_pending)?;
        }
        let result = ring_new();
        if result.is_ok() && matched {
            self.pending[engine.index()] = None;
            self.remove_order(engine);
        }
        result
    }

    fn flush_pending_only(
        &mut self,
        mut flush_pending: impl FnMut(
            super::job::Engine,
            u64,
            u64,
            &super::preparation::Lease,
        ) -> Result,
    ) -> Result {
        let mut first_err = None;
        while let Some(engine) = self.order[0] {
            if let Err(error) = self.flush_engine(engine, &mut flush_pending) {
                if first_err.is_none() {
                    first_err = Some(error);
                }
            }
        }
        match first_err {
            Some(error) => Err(error),
            None => Ok(()),
        }
    }

    /// Flushes all pending deferred doorbells in FIFO order via `flush_pending`,
    /// dropping each lease only after `flush_pending` returns, and surfaces any
    /// error latched by an earlier internal flush.
    pub(in crate::g17::runtime) fn flush_with(
        &mut self,
        flush_pending: impl FnMut(
            super::job::Engine,
            u64,
            u64,
            &super::preparation::Lease,
        ) -> Result,
    ) -> Result {
        let _ = self.flush_pending_only(flush_pending);
        match self.error.take() {
            Some(error) => Err(error),
            None => Ok(()),
        }
    }

    /// Flushes all pending deferred doorbells in FIFO order via `flush_pending`
    /// and releases their leases while keeping any flush error latched in `self`
    /// so the owning submit guard still surfaces it on `flush()`.
    pub(in crate::g17::runtime) fn flush_latch_with(
        &mut self,
        flush_pending: impl FnMut(
            super::job::Engine,
            u64,
            u64,
            &super::preparation::Lease,
        ) -> Result,
    ) -> Result {
        self.flush_pending_only(flush_pending)
    }
}

/// Publication into a bound, installed queue through the port alone. The caller checked the
/// recovery state, full effort and the queue's binding; first installation never comes here.
struct DirectHost<'a> {
    backend: &'a Backend,
    port: &'a super::port::Port,
    outer: Option<super::port::OuterClaim<'a>>,
    m5_outer: Option<&'a mut super::initdata::OuterClaim>,
    m5_compute_room: Option<super::port::M5ComputeRoom>,
    m5_outer_guard: Option<kernel::sync::MutexGuard<'a, Option<(u32, u64, u64)>>>,
    m5: bool,
    generation: u64,
    doorbell: DoorbellAction,
    doorbells: Option<&'a mut InlineDoorbell>,
}
impl compute::Host for DirectHost<'_> {
    fn next_compute_publication(&mut self) -> Result<u64> {
        Ok(self.port.next_publication())
    }
    fn epoch(&self) -> Result<(u64, u32)> {
        Ok((self.generation, self.port.recovery_state()?))
    }
    fn prepare_compute_shared(&mut self) -> Result {
        Err(EAGAIN)
    }
    fn qos_publish(
        &mut self,
        owner: qos::Owner,
        scheduler: u64,
        policy: super::fw::queue::Policy,
    ) -> Result<qos::Publication> {
        self.port.qos_publish(owner, scheduler, policy)
    }
    fn qos_cancel(&mut self, publication: qos::Publication) -> Result {
        self.port.qos_cancel(publication)
    }
    fn publish_qid(&mut self, _id: kick::Id) -> Result {
        // An installed queue published its identity with its first command.
        Ok(())
    }
    fn register_queue(&mut self, _queue: &super::fw::kick::KsmQueue) -> Result {
        Err(EAGAIN)
    }
    fn publish_outer(&mut self, priority: u8, slot: &super::fw::channels::WorkSlot) -> Result {
        if self.m5 {
            let guard = self
                .m5_outer_guard
                .get_or_insert_with(|| self.port.m5_outer_lock());
            if let Some(room) = self.m5_compute_room.take() {
                return self
                    .port
                    .publish_m5_compute_room_locked(guard, priority, room, slot)
                    .map(|_| ());
            }
            let claim = self.m5_outer.as_deref_mut().ok_or(EIO)?;
            return self
                .port
                .publish_m5_compute_locked(guard, priority, claim, slot)
                .map(|_| ());
        }
        self.port.publish_compute(self.outer.take().ok_or(EIO)?, slot).map(|_| ())
    }
    fn notify(&mut self, message: u64) -> Result {
        let is_work = message >> super::MSG_TYPE_SHIFT == 0x83 && message & 3 == 2;
        if self.m5 && is_work {
            let guard = self
                .m5_outer_guard
                .get_or_insert_with(|| self.port.m5_outer_lock());
            if let Err(error) = self.port.note_m5_submission_history_locked(guard, 1) {
                pr_warn!("asahi: M5 submission history skipped: {:?}\n", error);
            }
            // Drop `m5_outer` before ringing the mailbox doorbell so competing M5 submitters
            // do not wait behind mailbox I/O.
            self.m5_outer_guard = None;
        }
        if is_work && self.doorbell.defer(message) {
            return Ok(());
        }
        if let Some(doorbells) = self.doorbells.as_deref_mut() {
            if is_work {
                return self.backend.ring_inline_doorbell(
                    doorbells,
                    super::job::Engine::Compute,
                    message,
                    self.generation,
                    || self.port.notify(message),
                );
            }
            self.backend.flush_inline_doorbell_inner(doorbells)?;
        }
        self.port.notify(message)
    }
    fn note_submission(&mut self) -> Result {
        Ok(())
    }
    fn submit_m5(&mut self, submission: &super::fw::m5::queue::HardwareSubmission) -> Result {
        if !self.m5 {
            return Err(EINVAL);
        }
        let guard = self
            .m5_outer_guard
            .get_or_insert_with(|| self.port.m5_outer_lock());
        self.port.submit_m5_work_held_locked(guard, submission)
    }
    fn configure_m5(&mut self, submission: &super::fw::m5::queue::HardwareSubmission) -> Result {
        if !self.m5 {
            return Err(EINVAL);
        }
        let guard = self
            .m5_outer_guard
            .get_or_insert_with(|| self.port.m5_outer_lock());
        self.port.submit_m5_work_transient_locked(guard, submission)
    }
}

impl super::Firmware {
    #[inline]
    fn publish_compute(&mut self, owner: u64, packet: Arc<super::job::Packet>,
        dependencies: &[super::fw::kick::KickDependency], deferred: &mut DeferredBatch) -> Result
    {
        self.publish_compute_on(owner, None, packet, dependencies, deferred)
    }

    pub(super) fn publish_compute_on(
        &mut self,
        owner: u64,
        target_qid: Option<u8>,
        packet: Arc<super::job::Packet>,
        dependencies: &[super::fw::kick::KickDependency],
        deferred: &mut DeferredBatch,
    ) -> Result {
        let qid = match target_qid {
            Some(qid) => qid,
            None => self.queues.select_compute_channel(owner, &packet).ok_or(EIO)?,
        };
        let mut combined = super::dependency::Frontier::new();
        for dependency in dependencies {
            combined.insert_kick_order(*dependency)?;
        }
        if target_qid.is_none() && packet.order.wait_through[1].is_some() {
            let recovery_state = super::recovery::Memory::recovery_state(&self.init)?;
            let require_visible = self
                .primary
                .state
                .shared
                .m5_board
                .is_some_and(|board| board.firmware_cross_waits());
            self.queues.append_compute_prefix(
                owner,
                Some(qid),
                &packet,
                recovery_state,
                require_visible,
                &mut combined,
            )?;
        }
        packet.check_firmware_producers()?;
        if packet.completion.sources().is_some() {
            self.publish_compute_inputs(owner, qid, packet, combined.as_slice(), deferred)
        } else {
            self.publish_compute_raw(owner, qid, packet, combined.as_slice(), &[], deferred)
        }
    }

    #[inline(never)]
    fn publish_compute_inputs(&mut self, owner: u64, target_qid: u8,
        packet: Arc<super::job::Packet>, dependencies: &[super::fw::kick::KickDependency],
        deferred: &mut DeferredBatch) -> Result
    {
        if self.recovery.pending() || super::recovery::Memory::recovery_state(&self.init)? != 0 {
            return Err(EAGAIN);
        }
        let sources = packet.completion.sources().ok_or(EINVAL)?.clone();
        sources.check()?;
        let mut merged = super::dependency::Frontier::new();
        for dependency in dependencies { merged.insert_kick_order(*dependency)?; }
        let mut holds = KVec::with_capacity(sources.sources.len(), GFP_KERNEL)?;
        let mut native: KVec<super::sync_input::NativeWait> =
            KVec::with_capacity(sources.sources.len(), GFP_KERNEL)?;
        // M5 shared-ring queues have no completion-wait records: the consumer's kick entry names
        // the source's kick, and the firmware orders it. So is a G17P source of the consumer's
        // own execution context: one context needs no write-back between the two kicks.
        let m5 = self.init.is_m5();
        let mut waited: u128 = 0;
        // Sources found on render pairs (or multi-command sources), by index in `sources.sources`.
        let mut render_sources: u64 = 0;
        let mut multi_sources: u64 = 0;
        let generation = self.recovery.generation();
        let compute_count = self.queues.compute.iter().flatten()
            .filter_map(|entry| entry.queue.as_deref()).count();
        let mut deps: KVec<super::queue::compute::SourceDependency> =
            KVec::with_capacity(compute_count.max(2), GFP_KERNEL)?;
        for (index, source) in sources.sources.iter().enumerate() {
            if source.submission.source_status()? { continue; }
            // A source converted behind a pending host publication of its queue was chained at
            // enqueue (`sync_input::Chain`): host ordering is the consumer's publication link,
            // and the firmware orders the kicks. Any other pending source is unexpected here.
            if !sources.is_chained(&source.submission) && source.submission.has_pending_publication() {
                return Err(EAGAIN);
            }
            let expected = usize::from(source.submission.unretired_members());
            if expected == 0 {
                if source.submission.source_status()? { continue; }
                return Err(EAGAIN);
            }
            let mut found_members: usize = 0;
            deps.clear();
            for mut queue in self.queues.compute.iter_mut().flatten()
                .filter_map(|entry| entry.queue.as_deref_mut())
            {
                if let Some((matched, dep)) = queue.source_dependency_counted(
                    source, packet.completion.status(), generation, &packet.context)? {
                    found_members += matched;
                    deps.push(dep, GFP_KERNEL)?;
                }
            }
            let render_matched = self.queues.render.render_source_dependencies(
                source, packet.completion.status(), generation, &packet.context, &mut deps)?;
            if render_matched != 0 {
                found_members += render_matched;
                render_sources |= 1u64 << index;
            }
            // While a publisher has a single-render pair off this lock, resolve from its snapshot.
            if found_members == 0 && !source.submission.is_multi_member() {
                if let Some(dep) = render_snapshot_dependency(source, generation, &packet.context)? {
                    found_members = 1;
                    render_sources |= 1u64 << index;
                    deps.push(dep, GFP_KERNEL)?;
                }
            }
            if source.submission.source_status()? {
                // Retired while it was looked up: nothing left to wait for.
                continue;
            }
            let needed = usize::from(source.submission.unretired_members());
            if needed == 0 {
                if source.submission.source_status()? {
                    continue;
                }
                return Err(EAGAIN);
            }
            if found_members < needed {
                return Err(EAGAIN);
            }
            if source.submission.is_multi_member() {
                multi_sources |= 1u64 << index;
            }
            for (sequence, dependency, stamp_va, event_slot, hold, same_execution) in deps.drain(..) {
                if dependency.qid() == target_qid {
                    // Same physical QID in this epoch: the queue's implicit parent already strictly
                    // orders earlier kicks on this QID; drop the self-reader hold and skip adding a
                    // duplicate explicit barrier.
                    drop(hold);
                    continue;
                }
                waited |= 1u128 << dependency.qid();
                if render_sources & (1u64 << index) != 0 && !same_execution {
                    return Err(EINVAL);
                }
                if m5 || same_execution {
                    merged.insert_kick_order(dependency)?;
                    holds.push(hold, GFP_KERNEL)?;
                    continue;
                }
                // The completion-wait record orders the consumer behind its
                // source; naming the source in the kick entry as well only adds
                // a second, slower wait and a predecessor record.
                let wait = super::sync_input::NativeWait { sequence, dependency, stamp_va, event_slot };
                if let Some(old) = native.iter_mut().find(|old|
                    old.dependency.qid() == dependency.qid()) {
                    if sequence > old.sequence { *old = wait; }
                } else {
                    native.push(wait, GFP_KERNEL)?;
                }
                holds.push(hold, GFP_KERNEL)?;
            }
        }
        let result = self.publish_compute_raw(owner, target_qid, packet.clone(), merged.as_slice(),
            native.as_slice(), deferred);
        if packet.is_published() {
            for queue in self.queues.compute.iter().flatten()
                .filter_map(|entry| entry.queue.as_deref())
                .filter(|queue| waited & (1u128 << queue.qid()) != 0)
            {
                for source in &sources.sources { queue.note_input_consumer(source); }
            }
            // A render or multi-command source's groups must not be republished after a restart:
            // the consumer's wait ended when firmware retired them (Pair::replay_groups and
            // compute replay both read Submission::has_firmware_consumer).
            for (index, source) in sources.sources.iter().enumerate() {
                let is_render = render_sources & (1u64 << index) != 0;
                let is_multi = multi_sources & (1u64 << index) != 0;
                if is_render || is_multi {
                    source.submission.note_firmware_consumer();
                }
                if is_render {
                    super::sync_input::note_render_source();
                }
                if is_multi {
                    super::sync_input::note_multi_source();
                }
            }
            sources.set_holds(holds);
            super::sync_input::note_published();
            super::sync_input::note_native(native.len());
        }
        result
    }

    fn publish_compute_raw(
        &mut self,
        owner: u64,
        target_qid: u8,
        packet: Arc<super::job::Packet>,
        dependencies: &[super::fw::kick::KickDependency],
        native: &[super::sync_input::NativeWait],
        deferred: &mut DeferredBatch,
    ) -> Result {
        if self.recovery.pending() {
            return Err(EAGAIN);
        }
        let queues = &mut self.queues;
        let mut queue = queues
            .compute
            .iter_mut()
            .flatten()
            .filter_map(|entry| entry.queue.as_deref_mut())
            .find(|queue| queue.qid() == target_qid && queue.owner() == Some(owner))
            .ok_or(EIO)?;
        // The first command after an owner change waits while the scheduler
        // the queue was bound to is being released: a live previous owner may
        // have closed after giving up the queue.
        if queue
            .pending_switch_from()
            .is_some_and(|previous| queues.teardown.releasing(previous))
        {
            return Err(EAGAIN);
        }
        // No descriptor, accounting or inner producer changes precede this
        // reservation; dropping it unused returns the work-ring slot. M5 compute
        // serializes the shared outer ring and host-port updates under `m5_outer`
        // (after the compute cell lock, matching direct M5 publishers).
        let m5_outer = self.init.is_m5().then(|| self.port.m5_outer_lock());
        let mut outer_cursors = None;
        let outer = if self.init.is_m5() {
            let priority = packet.context.policy().priority();
            let Some(cursors) = self.init.m5_compute_room(priority)? else {
                return Err(EAGAIN);
            };
            outer_cursors = Some((priority, cursors));
            None
        } else {
            Some(self.port.reserve_compute(packet.context.policy().priority())?)
        };
        let mut host = ComputeHost {
            shared: &self.primary.state.shared,
            init: &self.init,
            regs: &self.bridge.regs,
            port: &self.port,
            outer,
            m5_outer,
            outer_cursors,
            effort: &mut self.effort,
            qids: &mut queues.qids,
            generation: self.recovery.generation(),
        };
        if native.is_empty() {
            queue.publish(packet, dependencies, &mut host, &mut |event| deferred.push(event))
        } else {
            queue.publish_with_native_waits(packet, dependencies, native,
                &mut host, &mut |event| deferred.push(event))
        }
    }
}

impl Registry {
    /// The firmware restarted after a real sleep powered its domain off, which lost every M5
    /// compute queue's host-port configuration. Sends it again for each installed queue
    /// ([`compute::Queue::wake_configuration`]), with the device mutex held and publication still
    /// closed, so before any doorbell: no advance and no doorbell, and the next kick is an
    /// ordinary one. Returns how many were sent and how many failed.
    pub(in crate::g17) fn restore_compute_port_configurations(
        &self,
        regs: &crate::regs::G17Resources,
    ) -> (u32, u32) {
        let (mut sent, mut failed) = (0, 0);
        for entry in self.compute.iter().flatten() {
            let Some(queue) = entry.queue.as_deref() else {
                continue;
            };
            match queue.wake_configuration() {
                Ok(None) => {}
                Ok(Some(submission)) if regs.submit_m5_work(&submission).is_ok() => sent += 1,
                _ => failed += 1,
            }
        }
        (sent, failed)
    }

    /// Everything ensure_compute establishes for `owner`: the shared compute
    /// objects mapped into its VM, and its queue bound to `context` with a
    /// pool that fits and no spared witness to release.
    fn compute_bound(&self, owner: u64, context: &Arc<Context>, required: super::freelist::ComputeCapacity) -> Result<bool> {
        let Some(primary) = self.compute_primary(owner) else {
            return Ok(false);
        };
        if primary.spared_pending()
            || !primary.pool_fits(required)
            || !primary.matches(owner, primary.qid(), context)?
        {
            return Ok(false);
        }
        drop(primary);
        for queue in self
            .compute
            .iter()
            .flatten()
            .filter_map(|entry| entry.queue.as_deref())
            .filter(|queue| queue.owner() == Some(owner) && !queue.is_primary())
        {
            if queue.spared_pending()
                || !queue.pool_fits(required)
                || !queue.matches(owner, queue.qid(), context)?
            {
                return Ok(false);
            }
        }
        Ok(true)
    }

    fn release_compute_witness(
        &mut self,
        init: &super::initdata::InitData,
        port: &super::port::Port,
        owner: u64,
        deferred: &mut DeferredBatch,
    ) -> Result<bool> {
        let mut pending = false;
        let recovery_state = super::recovery::Memory::recovery_state(init)?;
        for mut queue in self
            .compute
            .iter_mut()
            .flatten()
            .filter_map(|entry| entry.queue.as_deref_mut())
            .filter(|queue| queue.owner() == Some(owner))
        {
            if !queue.spared_pending() {
                continue;
            }
            queue.release_witnessed(
                recovery_state,
                |owner| port.qos_complete(&[owner]),
                &mut |event| deferred.push(event),
            )?;
            pending |= queue.spared_pending();
        }
        Ok(pending)
    }

    fn fail_compute_vm(
        &mut self,
        status: &Arc<super::status::VmStatus>,
        error: Error,
        deferred: &mut DeferredBatch,
    ) -> Result {
        for mut queue in self
            .compute
            .iter_mut()
            .flatten()
            .filter_map(|entry| entry.queue.as_deref_mut())
        {
            if queue.in_flight()
                && queue
                    .context()
                    .is_some_and(|context| Arc::ptr_eq(context.status(), status))
            {
                queue.quarantine(error, &mut |event| deferred.push(event))?;
            }
        }
        Ok(())
    }
}

/// Post-scan compute state collected while `scan_compute_summary` already holds each cell lock,
/// allowing the event worker to avoid redundant full-registry cell scans.
#[derive(Clone, Copy, Default)]
pub(super) struct ComputeScan {
    pub(super) in_flight: bool,
    pub(super) replay: bool,
    pub(super) polling: bool,
}

impl super::Firmware {
    fn scan_compute(&mut self, masks: Option<[u64; 2]>, deferred: &mut DeferredBatch) -> Result {
        self.scan_compute_summary(masks, deferred).map(|_| ())
    }

    /// Latch one shared snapshot for all selected queues before settling any VM.
    /// A later queue's exact success in this batch wins over a peer's failure.
    fn scan_compute_summary(
        &mut self,
        masks: Option<[u64; 2]>,
        deferred: &mut DeferredBatch,
    ) -> Result<ComputeScan> {
        let mut occupied = self.queues.compute_occupied_mask;
        if occupied == 0 {
            return Ok(ComputeScan::default());
        }
        let state = super::recovery::Memory::recovery_state(&self.init)?;
        let generation = self.recovery.generation();
        let registry = &mut self.queues;
        registry.observations.clear();
        let mut requested = false;
        let mut retire_mask = 0u128;
        let mut terminal_mask = 0u128;
        let mut witness_mask = 0u128;
        let mut in_flight_mask = 0u128;
        let mut replay_mask = 0u128;
        let mut polling_mask = 0u128;
        // Every queue's pending identities are staged, not only the ones this batch
        // retires: the scan passes each new record once, and a queue retired by a later
        // batch finds its observation already latched.
        while occupied != 0 {
            let index = occupied.trailing_zeros() as usize;
            let bit = 1u128 << index;
            occupied &= !bit;
            let Some(queue) = registry.compute[index]
                .as_ref()
                .and_then(|entry| entry.queue.as_deref())
            else {
                continue;
            };
            let slot_requested = queue.request_observations(&mut registry.observations)?;
            requested |= slot_requested;
            if slot_requested || queue.needs_scan_retire(masks) {
                retire_mask |= bit;
            }
            if queue.has_terminal() {
                terminal_mask |= bit;
            }
            if queue.awaiting_witness() {
                witness_mask |= bit;
            }
            if queue.in_flight() {
                in_flight_mask |= bit;
            }
            if queue.replay_commands() != 0 {
                replay_mask |= bit;
            }
            if queue.retirement_polling() || queue.pool_release_pending() {
                polling_mask |= bit;
            }
        }
        // Completion records are appended in order: fold only the records written since
        // the previous scan. A request whose stamp already covers it has its record in the
        // ring; if the scan ended before finding one, read the whole ring once.
        if requested {
            let observations = &mut registry.observations;
            let seen = &mut registry.completion_seen;
            registry.completion_cursor = self.init.fold_compute_completions(
                registry.completion_cursor,
                seen,
                |record| observations.fold(record),
            )?;
            if observations.covered_pending() {
                registry.completion_cursor = self
                    .init
                    .resync_compute_completions(seen, |record| observations.fold_any(record))?;
            }
        }
        let port = &self.port;
        let retired = deferred.pending();
        let mut freed = false;
        let mut pending = retire_mask;
        while pending != 0 {
            let index = pending.trailing_zeros() as usize;
            let bit = 1u128 << index;
            pending &= !bit;
            let Some(mut queue) = registry.compute[index]
                .as_mut()
                .and_then(|entry| entry.queue.as_deref_mut())
            else {
                continue;
            };
            let busy = !queue.channel_free();
            if requested {
                queue.latch_observations(&mut registry.observations)?;
            }
            queue.retire(
                masks,
                generation,
                state,
                |owner| port.qos_complete(&[owner]),
                &mut |event| deferred.push(event),
            )?;
            freed |= busy && queue.channel_free();
            if queue.has_terminal() {
                terminal_mask |= bit;
            }
            if queue.awaiting_witness() {
                witness_mask |= bit;
            }
            if queue.in_flight() {
                in_flight_mask |= bit;
            } else {
                in_flight_mask &= !bit;
            }
            if queue.replay_commands() != 0 {
                replay_mask |= bit;
            } else {
                replay_mask &= !bit;
            }
            if queue.retirement_polling() || queue.pool_release_pending() {
                polling_mask |= bit;
            } else {
                polling_mask &= !bit;
            }
        }
        // All compute observations in this batch are latched before a VM
        // failure can settle its render peers. Exact successes win first.
        let had_terminal = terminal_mask != 0;
        if had_terminal {
            for index in 0..self.queues.compute.len() {
                let terminal = self.queues.compute[index]
                    .as_mut()
                    .and_then(|entry| entry.queue.as_deref_mut())
                    .and_then(|mut queue| queue.take_terminal());
                if let Some((status, error)) = terminal {
                    status.record(error);
                    self.settle_render_vm(&status, error, deferred)?;
                    self.queues.fail_compute_vm(&status, error, deferred)?;
                }
            }
        }
        if witness_mask != 0 || had_terminal {
            let port = &self.port;
            let registry = &mut self.queues;
            for (index, entry) in registry.compute.iter_mut().enumerate() {
                let bit = 1u128.checked_shl(index as u32).unwrap_or(0);
                if !had_terminal && (witness_mask & bit) == 0 {
                    continue;
                }
                let Some(mut queue) = entry.as_mut().and_then(|entry| entry.queue.as_deref_mut())
                else {
                    continue;
                };
                let busy = !queue.channel_free();
                queue.release_witnessed(
                    state,
                    |owner| port.qos_complete(&[owner]),
                    &mut |event| deferred.push(event),
                )?;
                freed |= busy && queue.channel_free();
                if queue.in_flight() {
                    in_flight_mask |= bit;
                } else {
                    in_flight_mask &= !bit;
                }
                if queue.replay_commands() != 0 {
                    replay_mask |= bit;
                } else {
                    replay_mask &= !bit;
                }
                if queue.retirement_polling() || queue.pool_release_pending() {
                    polling_mask |= bit;
                } else {
                    polling_mask &= !bit;
                }
            }
        }
        // Wake only the admission waits this batch can end. The fences gate
        // scheduler entities alone; their callbacks never take the device mutex.
        let shared = &self.primary.state.shared;
        if freed {
            shared.channels.notify();
        }
        if deferred.pending() != retired {
            shared.progress.notify();
        }
        Ok(ComputeScan {
            in_flight: in_flight_mask != 0,
            replay: replay_mask != 0,
            polling: polling_mask != 0,
        })
    }
}

impl Backend {
    /// The compute pool capacity `command` needs, in its family's terms: the M5
    /// plan's geometry, or the G17P block count of its SCS request.
    pub(super) fn compute_capacity(&self, command: &super::command::Validated) -> Result<super::freelist::ComputeCapacity> {
        use super::freelist::ComputeCapacity;
        let super::command::Validated::Compute { scratch, plan, .. } = command else { return Err(EINVAL); };
        if self.context.is_m5() {
            return Ok(ComputeCapacity::M5(plan.map(|plan| plan.geometry)));
        }
        super::fw::compute_pool::required_blocks(self.shared.compute_blocks, self.shared.active_cores, scratch.pages())
            .map(ComputeCapacity::Blocks)
    }

    /// In the SUBMIT ioctl of a compute command: allocates what its publication will install
    /// and must not allocate, so that a refusal is this ioctl's error (ENOMEM, or ENOSPC for
    /// address space). The caller holds the command's [`super::context::ComputeClaim`].
    pub(super) fn provision_compute(&self, required: super::freelist::ComputeCapacity) -> Result {
        self.provision_shared()?;
        self.provision_backing(required)
    }

    /// G17P's device-wide compute aperture and scheduler, until installed. Firmware whose
    /// InitData has nothing to install them into (M5) needs neither.
    fn provision_shared(&self) -> Result {
        let needed = |firmware: &super::Firmware| {
            let hosts = firmware.init.hosts_compute_aperture();
            (hosts && !firmware.init.has_compute_shared() && firmware.queues.prepared_shared.is_none(),
                hosts && !firmware.init.has_compute_scheduler() && firmware.queues.prepared_scheduler.is_none())
        };
        loop {
            {
                let state = self.shared.state.lock();
                if needed(state.as_deref().ok_or(ENODEV)?) == (false, false) {
                    return Ok(());
                }
            }
            // No device mutex is held across allocation. Recovery joins this
            // lease before replacing the firmware or tearing down its roots.
            let _builder = self.shared.compute_provision.lock();
            let lease = self.shared.preparations.enter(true)?;
            let (uat, (shared, scheduler)) = {
                let state = self.shared.state.lock();
                let firmware = state.as_deref().ok_or(ENODEV)?;
                (firmware.uat.clone(), needed(firmware))
            };
            if !shared && !scheduler {
                return Ok(());
            }
            let dev = self.shared.drm()?;
            // Device memory: installed, they serve every client until processor stop.
            let alloc = super::object::Allocator { dev: &dev, uat: &uat, client: None };
            let (mut shared, mut scheduler) = crate::memacct::device_memory(|| -> Result<_> {
                Ok((shared.then(super::initdata::ComputeShared::new).transpose()?,
                    scheduler.then(|| super::initdata::ComputeScheduler::new(&alloc)).transpose()?))
            })?;
            let mut state = self.shared.state.lock();
            let firmware = state.as_deref_mut().ok_or(ENODEV)?;
            // A recovery replaced the firmware meanwhile: prepare for the new one, once the
            // gate reopens, instead of failing the SUBMIT.
            let current = lease.is_current();
            if current {
                let (want_shared, want_scheduler) = needed(firmware);
                if want_shared {
                    firmware.queues.prepared_shared = shared.take();
                }
                if want_scheduler {
                    firmware.queues.prepared_scheduler = scheduler.take();
                }
            }
            drop(state);
            // Drop any unused allocation off the device mutex.
            drop((shared, scheduler));
            if current {
                return Ok(());
            }
        }
    }

    /// This owner's compute backing for a publication at `required`, unless its spares or its
    /// queues hold some ([`Registry::compute_lacks`]): pool pages and a descriptor ring charged
    /// to its client, and for an owner without a queue of its own a kit of device memory. A
    /// sibling channel that found none gets a set too, if it can be allocated.
    ///
    /// Short of lower range (ENOSPC), it gives idle pools back as a publication's capacity
    /// wait does and tries again, for at most [`PROVISION_RECLAIM_NS`]; a recovery that
    /// replaced the firmware meanwhile provisions again for the new one.
    fn provision_backing(&self, required: super::freelist::ComputeCapacity) -> Result {
        let check = || if kernel::current!().signal_pending() { Err(ERESTARTSYS) } else { Ok(()) };
        let admission = Admission::new(now_ns().saturating_add(PROVISION_RECLAIM_NS), &check);
        let min_span = self.compute_lower_span(required);
        loop {
            // Sampled before this attempt's allocation.
            let observed = self.shared.channels.observe();
            let error = match self.try_provision_backing(required) {
                Err(error) if error == ENOSPC || error == EAGAIN => error,
                result => return result,
            };
            if error == ENOSPC {
                match self.wait_channels(observed, &admission, true, min_span) {
                    Err(error) if error == EBUSY => return Err(ENOSPC),
                    Err(error) if error != EAGAIN => return Err(error),
                    _ => {}
                }
            }
        }
    }

    fn try_provision_backing(&self, required: super::freelist::ComputeCapacity) -> Result {
        // Recovery joins this lease before replacing the firmware or tearing down its roots.
        let lease = self.shared.preparations.enter(true)?;
        let (uat, objects, lacks, reserved) = {
            let state = self.shared.state.lock();
            let firmware = state.as_deref().ok_or(ENODEV)?;
            let reserved = firmware.queues.reserves.iter().any(|reserve| reserve.owner == self.owner);
            (firmware.uat.clone(), firmware.pool.clone(),
                firmware.queues.compute_lacks(self.owner, required), reserved)
        };
        if !lacks.any() && reserved {
            return Ok(());
        }
        let dev = self.shared.drm()?;
        let client = self.context.vm().memory_client();
        let charged = super::object::Allocator { dev: &dev, uat: &uat, client };
        let device = super::object::Allocator { dev: &dev, uat: &uat, client: None };
        let reserve = if reserved {
            None
        } else {
            let spares = compute::reserve::Reserve::new(self.shared.channels.clone())?;
            Some(KBox::new(OwnerReserve::new(self.owner, self.context.clone(), spares), GFP_KERNEL)?)
        };
        let mut pages = lacks.pages
            .then(|| super::freelist::Pages::for_compute(&charged, required, client)).transpose()?;
        let mut ring = lacks.ring
            .then(|| compute::DescriptorRing::new(&charged, &objects)).transpose()?;
        // A kit outlives the owner in the queue it builds: device memory.
        let new_kit = || crate::memacct::device_memory(|| compute::Kit::new(
            &device, &objects, self.shared.operand_state, self.context.is_m5()));
        let mut kit = lacks.kit.then(&new_kit).transpose()?;
        if lacks.sibling && !lacks.pages && !lacks.ring {
            // Best effort, as the sibling: a refusal fails nothing.
            pages = super::freelist::Pages::for_compute(&charged, required, client).ok();
            ring = compute::DescriptorRing::new(&charged, &objects).ok();
            kit = kit.or_else(|| new_kit().ok());
        }
        let mut state = self.shared.state.lock();
        // A queue that closed meanwhile keeps nothing, nor does firmware a recovery replaced.
        let closed = self.closed.load(Ordering::Acquire);
        let current = lease.is_current();
        let (unused, reserve, stocked) = match state.as_deref_mut() {
            Some(firmware) if !closed && current => {
                let (unused, reserve) = firmware.queues.stock(self.owner, reserve, pages, ring, kit);
                (unused, reserve, firmware.queues.reserves.iter().any(|reserve| reserve.owner == self.owner))
            }
            _ => (compute::Vacated::spares(pages, ring, kit), reserve, false),
        };
        let lost = state.is_none();
        drop(state);
        drop((unused, reserve));
        if lost {
            return Err(ENODEV);
        }
        // Its commands would be cancelled at publication too (`admission_open`).
        if closed {
            return Err(ECANCELED);
        }
        if !current {
            return Err(EAGAIN);
        }
        // Every logical queue has room for a reserve; without one, the command must not be queued.
        if !stocked {
            return Err(ENOSPC);
        }
        // A publication of this owner may be waiting for its backing.
        self.shared.channels.notify();
        Ok(())
    }

    fn ensure_compute(&self, required: super::freelist::ComputeCapacity, admission: &Admission<'_>) -> Result {
        admission.check()?;
        let mut deferred = DeferredBatch::publication()?;
        loop {
            admission.check()?;
            let observed = self.shared.progress.observe();
            let pending = (|| {
                let mut state = self.shared.state.lock();
                let firmware = (*state).as_deref_mut().ok_or(ENODEV)?;
                firmware.replay_compute(&mut deferred)?;
                firmware
                    .queues
                    .release_compute_witness(&firmware.init, &firmware.port, self.owner, &mut deferred)
            })();
            deferred.finish();
            let pending = pending?;
            if !pending {
                match self.build_compute(required, admission) {
                    Err(error) if error == EAGAIN => continue,
                    result => return result,
                }
            }
            // Other owners continue submitting while this owner waits for its
            // queue-local drain witness. No new command has been accepted; if the
            // admission deadline passes, the spared queue and its retained work stay
            // intact until a later admission observes its witness.
            admission.extend_for_recovery();
            self.shared.queue_events();
            self.wait_release(&self.shared.progress, observed, admission)?;
        }
    }

    /// Resolves same-VM compute sources lock-free from each producer's `PublishedSource` snapshot
    /// under a live preparation lease. Sources already published on `target_qid` in `generation`
    /// are ordered by this queue's implicit parent, so they skip the duplicate explicit barrier,
    /// `Hold`, and `firmware_consumer` mark while still checking `source_status()` (error
    /// propagation) and epoch validity. On M5 and for G17P sources sharing this queue's execution
    /// context, cross-QID sources resolve to kick dependencies in `frontier`; G17P cross-context
    /// sources resolve to completion-wait records in `native`. Any unpublished, errored,
    /// cancelled, or epoch-mismatched source returns `None` so the device-mutex path handles it.
    fn resolve_direct_sources(
        &self,
        port: &super::port::Port,
        generation: u64,
        target_qid: u8,
        m5: bool,
        sources: &super::sync_input::Sources,
    ) -> Option<(
        super::dependency::Frontier,
        KVec<super::sync_input::NativeWait>,
        KVec<super::sync_input::Hold>,
        u64,
    )> {
        sources.check().ok()?;
        let mut frontier = super::dependency::Frontier::new();
        let mut native: KVec<super::sync_input::NativeWait> = KVec::with_capacity(sources.sources.len(), GFP_KERNEL).ok()?;
        let mut holds = KVec::with_capacity(sources.sources.len(), GFP_KERNEL).ok()?;
        let mut cross_qid_mask = 0u64;
        let consumer_share = self.context.execution_share_id();
        let mut multi_buf = KVec::new();
        for (idx, source) in sources.sources.iter().enumerate() {
            if source.submission.source_status().ok()? {
                continue;
            }
            // A source converted behind a pending host publication of its queue was chained at
            // enqueue (`sync_input::Chain`): host ordering is the consumer's publication link,
            // and the firmware orders the kicks. Any other pending source is unexpected here.
            if !sources.is_chained(&source.submission) && source.submission.has_pending_publication() {
                return None;
            }
            let single = if source.submission.is_multi_member() {
                if !source.submission.published_sources(generation, &mut multi_buf) {
                    return None;
                }
                None
            } else {
                let published = source.submission.published_source(generation)?;
                Some(published)
            };
            let mut any_cross = false;
            for published in core::iter::Iterator::chain(single.into_iter(), multi_buf.drain(..)) {
                if published.dependency.qid() == target_qid {
                    if port.recovery_state().ok()? != 0 || port.generation() != generation {
                        return None;
                    }
                    if source.submission.source_status().ok()? {
                        any_cross = false;
                        break;
                    }
                    if !source.submission.has_published_epoch(generation) {
                        return None;
                    }
                    continue;
                }
                let hold = super::sync_input::Hold::new(&published.readers).ok()?;
                // Re-validate after taking the binding loan so the producer cannot have retired,
                // faulted, cancelled, or crossed an epoch before `readers` became non-zero.
                if port.recovery_state().ok()? != 0 || port.generation() != generation {
                    return None;
                }
                if source.submission.source_status().ok()? {
                    any_cross = false;
                    break;
                }
                if !source.submission.has_published_epoch(generation) {
                    return None;
                }
                let same_execution =
                    consumer_share != 0 && consumer_share == published.execution_share;
                if published.render && !same_execution {
                    return None;
                }
                if m5 || same_execution {
                    frontier
                        .insert(published.published, published.dependency)
                        .ok()?;
                } else {
                    let wait = super::sync_input::NativeWait {
                        sequence: published.published,
                        dependency: published.dependency,
                        stamp_va: published.stamp_va,
                        event_slot: u32::from(published.dependency.qid()),
                    };
                    if let Some(old) = native
                        .iter_mut()
                        .find(|old| old.dependency.qid() == wait.dependency.qid())
                    {
                        if wait.sequence > old.sequence {
                            *old = wait;
                        }
                    } else {
                        native.push(wait, GFP_KERNEL).ok()?;
                    }
                }
                holds.push(hold, GFP_KERNEL).ok()?;
                any_cross = true;
            }
            if any_cross {
                cross_qid_mask |= 1u64 << idx;
            }
        }
        sources.check().ok()?;
        Some((frontier, native, holds, cross_qid_mask))
    }

    /// Resolves same-VM, same-execution firmware sources lock-free for an M5 or T6041 render
    /// consumer's tiling kick. Unpublished, cross-epoch, disallowed, or cross-execution
    /// sources return `None` so the device-mutex path (`publish_render`) handles them.
    pub(super) fn resolve_direct_render_sources(
        &self,
        port: &super::port::Port,
        generation: u64,
        allow_render_inputs: bool,
        sources: &super::sync_input::Sources,
    ) -> Option<(
        [super::fw::kick::KickDependency; super::queue::render::RENDER_INPUT_SOURCES_MAX],
        [bool; super::queue::render::RENDER_INPUT_SOURCES_MAX],
        usize,
        KVec<(u8, super::sync_input::Hold)>,
        u64,
        u64,
    )> {
        if !allow_render_inputs {
            return None;
        }
        let consumer_share = self.context.execution_share_id();
        if consumer_share == 0 {
            return None;
        }
        sources.check().ok()?;
        let mut deps = [super::fw::kick::KickDependency::ZERO;
            super::queue::render::RENDER_INPUT_SOURCES_MAX];
        let mut is_render = [false; super::queue::render::RENDER_INPUT_SOURCES_MAX];
        let mut count = 0usize;
        let mut holds = KVec::with_capacity(sources.sources.len(), GFP_KERNEL).ok()?;
        let mut render_mask = 0u64;
        let mut waited_mask = 0u64;
        let mut multi_buf = KVec::new();
        for (idx, source) in sources.sources.iter().enumerate() {
            if source.submission.source_status().ok()? {
                continue;
            }
            // A source converted behind a pending host publication of its queue was chained at
            // enqueue (`sync_input::Chain`): host ordering is the consumer's publication link,
            // and the firmware orders the kicks. Any other pending source is unexpected here.
            if !sources.is_chained(&source.submission) && source.submission.has_pending_publication() {
                return None;
            }
            let single = if source.submission.is_multi_member() {
                if !source.submission.published_sources(generation, &mut multi_buf) {
                    return None;
                }
                None
            } else {
                let published = source.submission.published_source(generation)?;
                Some(published)
            };
            for published in core::iter::Iterator::chain(single.into_iter(), multi_buf.drain(..)) {
                let same_execution =
                    consumer_share != 0 && consumer_share == published.execution_share;
                if !same_execution {
                    return None;
                }
                let hold = super::sync_input::Hold::new(&published.readers).ok()?;
                // Re-validate after taking the binding loan so the producer cannot have retired,
                // faulted, cancelled, or crossed an epoch before `readers` became non-zero.
                if port.recovery_state().ok()? != 0 || port.generation() != generation {
                    return None;
                }
                if source.submission.source_status().ok()? {
                    break;
                }
                if !source.submission.has_published_epoch(generation) {
                    return None;
                }
                let dep = published.dependency;
                if let Some(slot) = (0..count).find(|&i| deps[i].qid() == dep.qid()) {
                    if dep.timestamp().is_later_than(deps[slot].timestamp()) {
                        deps[slot] = dep;
                        is_render[slot] = published.render;
                    }
                } else {
                    if count >= super::queue::render::RENDER_INPUT_SOURCES_MAX {
                        return None;
                    }
                    deps[count] = dep;
                    is_render[count] = published.render;
                    count += 1;
                }
                holds.push((dep.qid(), hold), GFP_KERNEL).ok()?;
                waited_mask |= 1u64 << idx;
                if published.render {
                    render_mask |= 1u64 << idx;
                }
            }
        }
        sources.check().ok()?;
        Some((deps, is_render, count, holds, render_mask, waited_mask))
    }

    /// Whether `packet` may run on, or bring up, a sibling compute channel of this owner: only an
    /// independent command (no in-queue barrier, no cross-queue input sources) of an owner whose
    /// primary channel runs sustained heavy work (`primary_sustained`, asked last, from
    /// [`compute::Queue::sustained`]). Every other command streams down the primary ring: short
    /// kicks run faster there than spread over several QIDs, and a semaphore hop between queues
    /// stays on one ring per queue.
    fn fans_out(
        &self,
        packet: &super::job::Packet,
        primary_sustained: impl FnOnce() -> bool,
    ) -> bool {
        self.compute_channels > 1
            && packet.order.wait_through[1].is_none()
            && packet.completion.sources().is_none()
            && primary_sustained()
    }

    fn notify_deferred_doorbell(
        &self,
        _engine: super::job::Engine,
        message: u64,
        generation: u64,
        lease: &super::preparation::Lease,
    ) -> Result {
        let Some(port) = self.shared.port(lease) else {
            // `Shared::forget_port()` only runs after `preparations.wait_drained*()` joins
            // every lease in `stop_runtime()` / `stop_queues()`, which then settles and fails
            // all retained render and compute queues via `Firmware::finish_stopped_queues()`.
            return Ok(());
        };
        if self.shared.crashed.load(Ordering::Acquire)
            || port.generation() != generation
            || port.recovery_state().ok() != Some(0)
        {
            // Dropping the pending doorbell without ringing is safe:
            // - `crashed`: `lose_device()` / `lose_device_quietly()` queued `run_runtime_events()`
            //   -> `stop_runtime()`, which waits for this lease to drop and fails every retained
            //   command in `Firmware::finish_stopped_queues()`.
            // - `recovery_state != 0`: firmware is halted/halting for a restart; dropping this
            //   lease lets `runtime_event_turn()` finish `preparations.wait_drained_until()` and
            //   run `service_runtime_recovery()`, which publishes live producers as recovery
            //   targets (`publish_recovery_targets()`), classifies in-flight work, and then
            //   republishes or fails unexecuted work via `replay_compute()` / `replay_render()`.
            // - `port.generation() != generation`: `service_runtime_recovery()` already advanced
            //   `port.set_generation()` after settling that closed epoch, so this doorbell is
            //   stale and must not ring into the new generation.
            return Ok(());
        }
        let res = port.notify(message);
        if res.is_err() {
            self.shared.lose_device_quietly();
        }
        res
    }

    pub(in crate::g17::runtime) fn record_deferred_doorbell(
        &self,
        doorbells: &mut InlineDoorbell,
        engine: super::job::Engine,
        message: u64,
        generation: u64,
        lease: super::preparation::Lease,
    ) -> Result {
        doorbells.record_deferred(engine, message, generation, lease, |e, msg, epoch, l| {
            self.notify_deferred_doorbell(e, msg, epoch, l)
        })
    }

    pub(in crate::g17::runtime) fn ring_inline_doorbell(
        &self,
        doorbells: &mut InlineDoorbell,
        engine: super::job::Engine,
        message: u64,
        generation: u64,
        ring_new: impl FnOnce() -> Result,
    ) -> Result {
        doorbells.ring_immediate(
            engine,
            message,
            generation,
            |e, msg, epoch, l| self.notify_deferred_doorbell(e, msg, epoch, l),
            ring_new,
        )
    }

    pub(in crate::g17::runtime) fn flush_inline_doorbell_inner(
        &self,
        doorbells: &mut InlineDoorbell,
    ) -> Result {
        doorbells.flush_latch_with(|e, msg, epoch, l| self.notify_deferred_doorbell(e, msg, epoch, l))
    }

    /// Flushes any pending deferred doorbell and releases its preparation lease
    /// immediately, keeping any flush error latched in `doorbells` for the
    /// owning submit guard to surface on `flush()`.
    pub(in crate::g17::runtime) fn flush_inline_doorbell_now(
        &self,
        doorbells: &mut InlineDoorbell,
    ) {
        let _ = self.flush_inline_doorbell_inner(doorbells);
    }

    /// Flushes any pending deferred doorbell and drains any latched flush error
    /// for [`super::job::InlineDoorbellBackend::flush_inline_doorbell`].
    pub(in crate::g17::runtime) fn flush_inline_doorbell_finish(
        &self,
        doorbells: &mut InlineDoorbell,
    ) -> Result {
        doorbells.flush_with(|e, msg, epoch, l| self.notify_deferred_doorbell(e, msg, epoch, l))
    }

    /// Steady-state publication into this owner's bound channel(s) without the device mutex: only
    /// one channel's own lock at a time and the port's small locks are taken, and nothing
    /// device-wide is scanned. Same-VM compute sources whose producers have published their kick
    /// metadata also resolve directly (kick barriers on M5 and shared-context G17P, completion-wait
    /// records on cross-context G17P), always onto the primary channel.
    /// None leaves the packet untouched for the device-mutex path, which owns binding, first
    /// installation, cross-channel barriers, render prefixes, replay and recovery.
    fn compute_direct(
        &self,
        packet: &Arc<super::job::Packet>,
        required: super::freelist::ComputeCapacity,
        deferred: &mut PublicationBatch<'_>,
    ) -> Option<Result> {
        let m5 = self.context.is_m5();
        let has_sources = packet.completion.sources().is_some();
        let bound_count = self.context.compute_binding_count() as usize;
        if bound_count == 0
            || bound_count > super::pairs::COMPUTE_CHANNELS_MAX
            || packet.cancel_requested()
            || packet.completion.status().get() != 0
            || self.admission_open().is_err()
        {
            return None;
        }
        if let Err(error) = packet.check_firmware_producers() {
            return Some(Err(error));
        }
        let lease = self.shared.preparations.try_enter().ok()?;
        let port = self.shared.port(&lease)?;
        if self.shared.crashed.load(Ordering::Acquire) || port.recovery_state().ok()? != 0 {
            return None;
        }
        let generation = port.generation();
        // Mixed-engine contexts resolve any active render prefix briefly under the device mutex
        // before locking `self.direct` (preserving `shared.state -> direct` lock order), then keep
        // compute descriptor encoding, cache maintenance, and doorbell rings off the device mutex.
        let render_frontier = if self.context.render_seen()
            && packet.order.wait_through[0].is_some()
            && self.context.render_active() != 0
        {
            let fast = if !super::queue::render::any_replay_parked() && lease.is_current() {
                packet.order.wait_through[0].and_then(|through| {
                    self.context.try_render_frontier(
                        generation,
                        through,
                        packet.completion.status(),
                    )
                })
            } else {
                None
            };
            if let Some(frontier) = fast {
                Some(frontier)
            } else {
                let state = self.shared.state.lock();
                let firmware = (*state).as_deref()?;
                if !lease.is_current()
                    || firmware.recovery.pending()
                    || firmware.queues.render.replay_parked()
                {
                    return None;
                }
                match firmware.queues.render_prefix(self.owner, packet) {
                    Ok(frontier) => Some(frontier),
                    Err(error) => return Some(Err(error)),
                }
            }
        } else {
            None
        };
        let cells = self.direct.lock();
        let cached_count = cells.iter().filter(|cell| cell.is_some()).count();
        if cached_count != bound_count || cells[0].is_none() {
            return None;
        }
        let target_qid = cells[0].as_ref()?.qid()?;
        let (mut direct_frontier, direct_native, direct_holds, cross_qid_mask) =
            if let Some(sources) = packet.completion.sources() {
                self.resolve_direct_sources(port, generation, target_qid, m5, sources)?
            } else {
                (super::dependency::Frontier::new(), KVec::new(), KVec::new(), 0)
            };
        if let Some(render_frontier) = render_frontier {
            // `resolve_direct_sources()` inserts firmware render input sources with their
            // publication sequence (`> 0`). Use modular kick-timestamp order here so a newer
            // same-queue render prefix on the same render QID supersedes an earlier firmware
            // input source instead of being dropped behind `0 <= published`.
            for dep in render_frontier.as_slice() {
                if direct_frontier.insert_kick_order(*dep).is_err() {
                    return None;
                }
            }
        }
        // Only an independent kick without input sources of an owner whose primary channel runs
        // sustained heavy work may leave the primary ring ([`Self::fans_out`]); the primary
        // cell's lock-free hint answers that without a lock.
        let primary = cells[0].as_ref()?;
        let fans_out = self.fans_out(packet, || primary.sustained());
        let can_add_sibling = fans_out
            && cached_count < usize::from(self.compute_channels)
            && now_ns() >= self.sibling_backoff_until.load(Ordering::Relaxed);
        // Lock-free channel selection using each cell's atomic `(configuring, active_len,
        // last_published)` mirror:
        // - A kick that does not fan out, or finds primary channel 0 idle (`active == 0 &&
        //   !configuring`), routes straight to channel 0 without locking any sibling cell mutexes
        //   at all, keeping short kicks, input sources and single-in-flight work streaming down
        //   the primary ring with zero extra mutex overhead.
        // - Otherwise, scan bound cells' atomic hints lock-free. While fewer than
        //   `SIBLING_MIN_IN_FLIGHT` kicks are in flight the kick queues behind them on channel 0
        //   ([`super::pairs::overlaps`]); from there it takes the least-loaded channel (oldest
        //   `last_published` breaks ties), falling back to add a sibling only when every bound
        //   channel already has >= 1 kick in flight (`all_busy`).
        let target_idx = if cached_count == 1
            || !fans_out
            || packet.order.wait_through[1].is_some()
        {
            0
        } else {
            let (primary_configuring, primary_active, _) = primary.load_hint();
            if primary_active == 0 && !primary_configuring {
                0
            } else {
                let mut best: Option<(usize, (bool, u32, u64, usize))> = None;
                let mut all_busy = true;
                let mut in_flight = 0usize;
                for (idx, cell) in cells.iter().enumerate() {
                    let Some(cell) = cell else {
                        continue;
                    };
                    let (configuring, active, last_published) = cell.load_hint();
                    if active == 0 && !configuring {
                        all_busy = false;
                    }
                    in_flight += active as usize;
                    let key = (configuring, active, last_published, idx);
                    if best.is_none_or(|(_, best_key)| key < best_key) {
                        best = Some((idx, key));
                    }
                }
                if !super::pairs::overlaps(in_flight) {
                    0
                } else if can_add_sibling && all_busy {
                    return None;
                } else {
                    best?.0
                }
            }
        };
        let target_cell = cells[target_idx].as_ref()?;
        if cached_count > 1 && packet.order.wait_through[1].is_some() {
            let require_visible = self
                .shared
                .m5_board
                .is_some_and(|board| board.firmware_cross_waits());
            for (idx, cell) in cells.iter().enumerate() {
                if idx == target_idx {
                    continue;
                }
                let Some(cell) = cell else {
                    continue;
                };
                let Some(queue) = cell.lock() else {
                    return None;
                };
                if queue.spared_pending()
                    || !matches!(queue.matches(self.owner, queue.qid(), &self.context), Ok(true))
                {
                    return None;
                }
                match queue.dependency_checked(
                    self.owner,
                    packet.completion.status(),
                    packet.order.wait_through[1],
                    0,
                    require_visible,
                ) {
                    Ok(Some(dep)) => {
                        if direct_frontier.insert_kick_order(dep).is_err() {
                            return None;
                        }
                    }
                    Ok(None) => {}
                    Err(error) if error == EAGAIN => return None,
                    Err(error) => return Some(Err(error)),
                }
            }
        }
        // Full effort is applied by the device-mutex path when it is not already.
        let direct = port.begin_direct_submission()?;
        self.shared.note_submitter();
        self.shared.note_gpu_activity_at(direct.started_ns());
        match packet.completion.work_state().ok()?.acquire(crate::g17::job::Engine::Compute) {
            Ok(_) => {}
            Err(error) if error == EBUSY => return None,
            Err(error) => return Some(Err(error)),
        }
        let priority = packet.context.policy().priority();
        // Reuse the M5 outer claim already reserved during prepare_compute() when present and
        // matching priority; otherwise observe one outer slot under a single unbroken
        // `Port::m5_outer` lock inside the compute cell lock (no `OuterClaim` or second lock).
        let (mut m5_outer, from_held) = if m5 && self.outer_compute_held.load(Ordering::Acquire) {
            let mut held = self.outer_compute.lock();
            if held.as_ref().is_some_and(|claim| {
                claim.remaining() != 0 && claim.priority() == usize::from(priority)
            }) {
                let claim = held.take();
                self.outer_compute_held.store(false, Ordering::Release);
                (claim, true)
            } else {
                if held.is_none() {
                    self.outer_compute_held.store(false, Ordering::Release);
                }
                (None, false)
            }
        } else {
            (None, false)
        };
        let mut doorbell = DoorbellAction::new(deferred.can_defer_doorbell());
        let result = (|| {
            let mut queue = target_cell.lock()?;
            if !queue.installed()
                || queue.spared_pending()
                || !queue.pool_fits(required)
                || queue.pending_switch_from().is_some()
                || (has_sources && queue.qid() != target_qid)
                || (m5 && queue.outer_slots() != 1)
                || (cached_count == 1
                    && can_add_sibling
                    && super::pairs::overlaps(queue.active_len()))
                || !matches!(queue.matches(self.owner, queue.qid(), &self.context), Ok(true))
                || self.context.compute_binding_count() as usize != cached_count
                || !lease.is_current()
            {
                return None;
            }
            let (outer, m5_compute_room, m5_outer_guard) = if m5 {
                if m5_outer.is_some() {
                    (None, None, None)
                } else {
                    let guard = port.m5_outer_lock();
                    let room = port.observe_m5_compute_locked(&guard, priority).ok()?;
                    (None, Some(room), Some(guard))
                }
            } else {
                (Some(port.reserve_compute(priority).ok()?), None, None)
            };
            let (events, doorbells) = deferred.split_direct();
            let mut host = DirectHost {
                backend: self,
                port,
                outer,
                m5_outer: m5_outer.as_mut(),
                m5_compute_room,
                m5_outer_guard,
                m5,
                generation,
                doorbell,
                doorbells,
            };
            let published = if direct_native.is_empty() {
                queue.publish(
                    packet.clone(),
                    direct_frontier.as_slice(),
                    &mut host,
                    &mut |event| events.push(event),
                )
            } else {
                queue.publish_with_native_waits(
                    packet.clone(),
                    direct_frontier.as_slice(),
                    direct_native.as_slice(),
                    &mut host,
                    &mut |event| events.push(event),
                )
            };
            doorbell = host.doorbell;
            Some(published)
        })();
        drop(cells);
        drop(direct);
        let mut doorbell_err = None;
        if let Some(doorbells) = deferred.doorbells_mut() {
            if let Some(message) = doorbell.deferred {
                if let Err(error) = self.record_deferred_doorbell(
                    doorbells,
                    crate::g17::job::Engine::Compute,
                    message,
                    generation,
                    lease,
                ) {
                    doorbell_err = Some(error);
                }
            } else {
                drop(lease);
            }
        } else {
            drop(lease);
        }
        if packet.is_published() {
            if let Some(sources) = packet.completion.sources() {
                if cross_qid_mask != 0 {
                    for (idx, source) in sources.sources.iter().enumerate() {
                        if cross_qid_mask & (1u64 << idx) != 0 {
                            source.submission.note_firmware_consumer();
                            if source.submission.is_published_render() {
                                super::sync_input::note_render_source();
                            }
                        }
                    }
                    sources.set_holds(direct_holds);
                } else {
                    drop(direct_holds);
                }
                super::sync_input::note_published();
                super::sync_input::note_native(direct_native.len());
            }
        } else {
            drop(direct_holds);
        }
        let outcome = match (result, doorbell_err) {
            (Some(Ok(())), Some(error)) => Some(Err(error)),
            (None, _) => None,
            (Some(Err(error)), _)
                if (error == EAGAIN || error == EBUSY) && !packet.is_published() =>
            {
                None
            }
            (Some(result), _) => Some(result),
        };
        if outcome.is_none() && from_held {
            if let Some(claim) = m5_outer.take().filter(|claim| claim.remaining() != 0) {
                let mut held = self.outer_compute.lock();
                if !held.as_ref().is_some_and(|existing| existing.remaining() != 0) {
                    // Replace None or an already-spent claim (whose drop notifies nobody).
                    *held = Some(claim);
                    self.outer_compute_held.store(true, Ordering::Release);
                } else {
                    drop(held);
                    drop(claim);
                }
            }
        }
        drop(m5_outer);
        outcome
    }

    /// Scheduler admission of a compute packet. Shared capacity the packet lacks (a channel, a
    /// work state, retirement-bound room, reopened publication) becomes a fence that the release
    /// providing it signals, so publication finds it ready instead of sleeping for it. Errors
    /// and anything prepare cannot judge are left to publication.
    pub(super) fn prepare_compute(&self, packet: &Arc<super::job::Packet>) -> Option<kernel::dma_fence::Fence> {
        if packet.early_result().is_some()
            || packet.cancel_requested()
            || packet.completion.status().get() != 0
            || self.admission_open().is_err()
        {
            return None;
        }
        let work = packet.completion.work_state().ok()?;
        loop {
            match work.acquire_detailed(crate::g17::job::Engine::Compute) {
                Ok(Ok(_)) => break,
                Ok(Err(busy)) => {
                    let domain = match busy {
                        crate::g17::context::WorkStateBusy::Order => work.turn_domain(),
                        crate::g17::context::WorkStateBusy::Full => work.returns(),
                    };
                    let observed = domain.observe();
                    match work.acquire_detailed(crate::g17::job::Engine::Compute) {
                        Ok(Err(busy2)) if busy2 == busy => match domain.wait(observed) {
                            Ok(Some(fence)) => return Some(fence),
                            Ok(None) => continue,
                            Err(_) => return None,
                        },
                        Ok(Err(_)) => continue,
                        Ok(Ok(_)) => break,
                        Err(_) => return None,
                    }
                }
                Err(_) => return None,
            }
        }
        let required = self.compute_capacity(&packet.command).ok()?;
        let outer = self.outer_domain();
        loop {
            let initial = self.compute_readiness(packet, required);
            let domain = match (initial, &outer) {
                (Readiness::Ready, ..) => return None,
                (Readiness::Channel, ..) => &self.shared.channels,
                (Readiness::Progress, ..) => &self.shared.progress,
                (Readiness::Outer, Some(domain)) => domain.as_ref(),
                (Readiness::Outer, None) => return None,
            };
            let observed = domain.observe();
            let recheck = self.compute_readiness(packet, required);
            if recheck == Readiness::Ready {
                return None;
            }
            if recheck != initial {
                continue;
            }
            match domain.wait(observed) {
                Ok(Some(fence)) => {
                    // Registered first: the event worker polls outer consumption only for waiters.
                    if initial == Readiness::Outer {
                        self.shared.queue_events();
                    }
                    return Some(fence);
                }
                Ok(None) => continue,
                Err(_) => return None,
            }
        }
    }

    /// M5: the domain outer-ring claims wait on. None off M5 or without firmware.
    fn outer_domain(&self) -> Option<Arc<super::availability::Availability>> {
        if !self.context.is_m5() {
            return None;
        }
        let lease = self.shared.preparations.try_enter().ok()?;
        self.shared.port(&lease)?.outer_domain()
    }

    /// M5: holds this owner's compute outer-ring claim through `Port` without taking the device
    /// mutex, for a channel already bound and installed.
    fn claim_compute_outer_direct(&self, count: u32) -> Result<bool> {
        let mut held = self.outer_compute.lock();
        if held.as_ref().is_some_and(|claim| claim.remaining() != 0) {
            return Ok(true);
        }
        let Ok(lease) = self.shared.preparations.try_enter() else {
            return Ok(true);
        };
        let Some(port) = self.shared.port(&lease) else {
            return Ok(true);
        };
        match port.reserve_m5_outer(self.context.policy().priority(), count) {
            Ok(claim) => {
                *held = Some(claim);
                self.outer_compute_held.store(true, Ordering::Release);
                Ok(true)
            }
            Err(error) if error == EBUSY => Ok(false),
            Err(error) => Err(error),
        }
    }

    /// M5: holds this owner's claim on the shared work ring for the next compute or render
    /// publication, reserving one under the device mutex unless one with credits left is
    /// held. False: no unclaimed room; wait on [`Self::outer_domain`] from a sample taken
    /// before this call. Always true off M5.
    fn claim_outer(&self, firmware: &super::Firmware, engine: crate::g17::job::Engine) -> Result<bool> {
        if !firmware.init.is_m5() {
            return Ok(true);
        }
        let (held, held_flag, count) = match engine {
            crate::g17::job::Engine::Compute => {
                let slots = firmware
                    .queues
                    .compute
                    .iter()
                    .flatten()
                    .filter_map(|entry| entry.queue.as_deref())
                    .filter(|queue| queue.owner() == Some(self.owner))
                    .map(|queue| queue.outer_slots())
                    .max()
                    .unwrap_or(2);
                (&self.outer_compute, &self.outer_compute_held, slots)
            }
            // Tiling and fragment: one slot each.
            crate::g17::job::Engine::Render => (&self.outer_render, &self.outer_render_held, 2),
        };
        let mut held = held.lock();
        if held.as_ref().is_some_and(|claim| claim.remaining() != 0) {
            return Ok(true);
        }
        let _m5_outer = firmware.port.m5_outer_lock();
        match firmware.init.reserve_outer(self.context.policy().priority(), count) {
            Ok(claim) => {
                // Replaces only a spent claim, whose drop notifies nobody.
                *held = Some(claim);
                held_flag.store(true, Ordering::Release);
                Ok(true)
            }
            Err(error) if error == EBUSY => Ok(false),
            Err(error) => Err(error),
        }
    }

    /// Publishes into this owner's compute channel, lending the held outer claim's credits.
    fn publish_claimed(
        &self,
        firmware: &mut super::Firmware,
        packet: &Arc<super::job::Packet>,
        dependencies: &[super::fw::kick::KickDependency],
        deferred: &mut DeferredBatch,
    ) -> Result {
        if !firmware.init.is_m5() {
            return firmware.publish_compute(self.owner, packet.clone(), dependencies, deferred);
        }
        let mut held = self.outer_compute.lock();
        let _scope = (*held)
            .as_mut()
            .filter(|claim| claim.remaining() != 0)
            .map(|claim| firmware.port.outer_scope(&firmware.init, claim))
            .transpose()?;
        firmware.publish_compute(self.owner, packet.clone(), dependencies, deferred)
    }

    /// Returns an engine's unspent outer claim after its publication, cancellation or close.
    /// Outside the device mutex: returned credits notify waiters.
    pub(super) fn release_outer(&self, engine: crate::g17::job::Engine) {
        if !self.context.is_m5() {
            return;
        }
        let (held, held_flag) = match engine {
            crate::g17::job::Engine::Compute => (&self.outer_compute, &self.outer_compute_held),
            crate::g17::job::Engine::Render => (&self.outer_render, &self.outer_render_held),
        };
        if !held_flag.load(Ordering::Acquire) {
            return;
        }
        let claim = {
            let mut held = held.lock();
            let claim = held.take();
            held_flag.store(false, Ordering::Release);
            claim
        };
        drop(claim);
    }

    fn compute_readiness(&self, packet: &Arc<super::job::Packet>, required: super::freelist::ComputeCapacity) -> Readiness {
        match packet.completion.work_state().and_then(|work| work.acquire(crate::g17::job::Engine::Compute)) {
            Err(error) if error == EBUSY => return Readiness::Progress,
            Err(_) => return Readiness::Ready,
            Ok(_) => {}
        }
        let sources_checked = if packet.completion.sources().is_some() {
            match self.sources_published(packet) {
                Ok(false) => return Readiness::Progress,
                Err(_) => return Readiness::Ready,
                Ok(true) => true,
            }
        } else {
            false
        };
        // The steady state: this owner's bound channel(s) are all cached and installed.
        let bound_count = self.context.compute_binding_count() as usize;
        if bound_count != 0
            && bound_count <= super::pairs::COMPUTE_CHANNELS_MAX
        {
            let bound = {
                let cells = self.direct.lock();
                let cached_count = cells.iter().filter(|cell| cell.is_some()).count();
                if cached_count == bound_count {
                    if let Some(primary) = cells[0].as_ref() {
                        // Validate siblings first so primary is claimed only once every channel passes.
                        let mut all_ok = true;
                        let mut outer_slots = 1u32;
                        for cell in cells[1..].iter().flatten() {
                            match cell.lock() {
                                Some(queue)
                                    if queue.installed()
                                        && !queue.spared_pending()
                                        && queue.pool_fits(required)
                                        && matches!(
                                            queue.matches(self.owner, queue.qid(), &self.context),
                                            Ok(true)
                                        ) =>
                                {
                                    outer_slots = outer_slots.max(queue.outer_slots());
                                }
                                _ => {
                                    all_ok = false;
                                    break;
                                }
                            }
                        }
                        if all_ok {
                            primary.lock().and_then(|mut queue| {
                                let ok = queue.installed()
                                    && !queue.spared_pending()
                                    && queue.pool_fits(required)
                                    && matches!(
                                        queue.matches(self.owner, queue.qid(), &self.context),
                                        Ok(true)
                                    )
                                    && self.context.compute_binding_count() as usize
                                        == cached_count;
                                if ok {
                                    queue.claim();
                                    Some((primary.clone(), outer_slots.max(queue.outer_slots())))
                                } else {
                                    None
                                }
                            })
                        } else {
                            None
                        }
                    } else {
                        None
                    }
                } else {
                    None
                }
            };
            if let Some((primary, outer_slots)) = bound {
                self.hold_claim(Some(primary));
                if !self.context.is_m5() {
                    return Readiness::Ready;
                }
                return match self.claim_compute_outer_direct(outer_slots) {
                    Ok(false) => Readiness::Outer,
                    _ => Readiness::Ready,
                };
            }
        }
        if !sources_checked {
            match self.sources_published(packet) {
                Ok(false) => return Readiness::Progress,
                Err(_) => return Readiness::Ready,
                Ok(true) => {}
            }
        }
        let lease = match self.shared.preparations.try_enter() {
            Ok(lease) => lease,
            Err(error) if error == EAGAIN => return Readiness::Progress,
            Err(_) => return Readiness::Ready,
        };
        let state = self.shared.state.lock();
        let Some(firmware) = state.as_deref() else { return Readiness::Ready; };
        if !lease.is_current()
            || firmware.recovery.pending()
            || super::recovery::Memory::recovery_state(&firmware.init).unwrap_or(0) != 0
        {
            return Readiness::Progress;
        }
        match firmware.queues.compute_readiness(self.owner, Some((&self.context, required))) {
            Readiness::Ready => match self.claim_outer(firmware, crate::g17::job::Engine::Compute) {
                Ok(false) => Readiness::Outer,
                _ => Readiness::Ready,
            },
            other => other,
        }
    }

    /// Replaces the prepared packet's channel claim; None releases it after publication,
    /// cancellation or close.
    pub(super) fn hold_claim(&self, cell: Option<Arc<ComputeCell>>) {
        let old = core::mem::replace(&mut *self.claimed.lock(), cell);
        let freed = old.as_ref().and_then(|old| old.lock()).is_some_and(|mut queue| {
            let busy = !queue.channel_free();
            queue.release_claim();
            busy && queue.channel_free()
        });
        if freed {
            // A channel nobody prepares into any more is shareable now.
            self.shared.channels.notify();
        }
    }

    /// Called with the device mutex held after a successful publication: remembers all bound
    /// channels for direct publication.
    fn remember_direct(&self, registry: &Registry) {
        let cells = registry.compute_cells(self.owner);
        let mut direct = self.direct.lock();
        let current = direct.iter().zip(cells.iter()).all(|pair| match pair {
            (Some(old), Some(new)) => Arc::ptr_eq(old, new),
            (None, None) => true,
            _ => false,
        });
        if !current {
            let old = core::mem::replace(&mut *direct, cells);
            drop(direct);
            drop(old);
        }
    }

    /// Publishes a dependency-free compute command from its submit ioctl when
    /// its queue is already bound and nothing has to wait, as renders do. Any
    /// wait leaves the command, unpublished, to its scheduler.
    pub(super) fn try_compute_early(
        &self,
        packet: &Arc<super::job::Packet>,
        doorbells: &mut InlineDoorbell,
        defer_doorbell: bool,
    ) -> bool {
        if self.compute_backlog.load(Ordering::Acquire) != 0 || packet.has_host_dependencies() {
            return false;
        }
        // A command the ray-traversal rule could hold now is left to its scheduler.
        if !self.traversal_inline(packet) {
            return false;
        }
        if let Err(error) = packet.check_firmware_producers() {
            if !packet.begin_publication() {
                packet.completion.fail_unpublished(ECANCELED);
                packet.set_early_result(Err(ECANCELED));
                return true;
            }
            packet.completion.fail_unpublished(error);
            packet.set_early_result(Err(error));
            return true;
        }
        if !packet.begin_publication() {
            packet.completion.fail_unpublished(ECANCELED);
            packet.set_early_result(Err(ECANCELED));
            return true;
        }
        let mut deferred = self.publication_batch();
        deferred.set_doorbell(doorbells, defer_doorbell);
        let result = match self.compute_direct_packet(packet, &mut deferred) {
            Some(result) => result,
            None => {
                let flush = deferred
                    .doorbells_mut()
                    .map_or(Ok(()), |d| self.flush_inline_doorbell_inner(d));
                if let Err(error) = flush {
                    Err(error)
                } else {
                    match deferred.ensure() {
                        Ok(batch) => self.compute_inline(packet, batch),
                        Err(error) => Err(error),
                    }
                }
            }
        };
        if matches!(result, Err(error) if error == render::FALLBACK) && !packet.is_published() {
            deferred.finish_batch();
            packet.abandon_publication();
            return false;
        }
        if result.is_err() {
            // Release any deferred doorbell's preparation lease before
            // `finish_publication_inline()` -> `rollback_unpublished_compute()`
            // enters `preparations`; any flush error stays latched in
            // `doorbells` for the submit guard to surface.
            if let Some(doorbells) = deferred.doorbells_mut() {
                self.flush_inline_doorbell_now(doorbells);
            }
        }
        let result = self.finish_publication_inline(packet, result, &mut deferred);
        packet.set_early_result(result);
        true
    }

    pub(super) fn try_compute_queued(
        &self,
        packet: &Arc<super::job::Packet>,
        doorbells: &mut InlineDoorbell,
        defer_doorbell: bool,
    ) -> Option<Result> {
        if !self.traversal_inline(packet)
            || packet.has_failed_input()
            || packet.completion.check_source_inputs().is_err()
        {
            return None;
        }
        if let Err(error) = packet.check_firmware_producers() {
            if !packet.begin_publication() {
                packet.completion.fail_unpublished(ECANCELED);
                self.release_backlog(packet);
                return Some(Err(ECANCELED));
            }
            packet.completion.fail_unpublished(error);
            self.release_backlog(packet);
            return Some(Err(error));
        }
        if !packet.begin_publication() {
            packet.completion.fail_unpublished(ECANCELED);
            self.release_backlog(packet);
            return Some(Err(ECANCELED));
        }
        let mut deferred = self.publication_batch();
        deferred.set_doorbell(doorbells, defer_doorbell);
        let result = match self.compute_direct_packet(packet, &mut deferred) {
            Some(result) => result,
            None => {
                let flush = deferred
                    .doorbells_mut()
                    .map_or(Ok(()), |d| self.flush_inline_doorbell_inner(d));
                if let Err(error) = flush {
                    Err(error)
                } else {
                    match deferred.ensure() {
                        Ok(batch) => self.compute_inline(packet, batch),
                        Err(error) => Err(error),
                    }
                }
            }
        };
        if matches!(result, Err(error) if error == render::FALLBACK) && !packet.is_published() {
            deferred.finish_batch();
            drop(deferred);
            self.flush_inline_doorbell_now(doorbells);
            packet.abandon_publication();
            return None;
        }
        if result.is_err() {
            if let Some(doorbells) = deferred.doorbells_mut() {
                self.flush_inline_doorbell_now(doorbells);
            }
        }
        self.hold_claim(None);
        self.release_outer(crate::g17::job::Engine::Compute);
        self.release_backlog(packet);
        let result = self.finish_publication_inline(packet, result, &mut deferred);
        Some(result)
    }

    fn compute_direct_packet(
        &self,
        packet: &Arc<super::job::Packet>,
        deferred: &mut PublicationBatch<'_>,
    ) -> Option<Result> {
        let required = match self.compute_capacity(&packet.command) {
            Ok(required) => required,
            Err(error) => return Some(Err(error)),
        };
        self.compute_direct(packet, required, deferred)
    }

    /// compute_packet's publication section without its waits: every condition
    /// it would sleep or retry for returns FALLBACK instead.
    fn compute_inline(
        &self,
        packet: &Arc<super::job::Packet>,
        deferred: &mut DeferredBatch,
    ) -> Result {
        let required = self.compute_capacity(&packet.command)?;
        if packet.cancel_requested() || self.admission_open().is_err() || packet.completion.status().get() != 0 {
            return Err(render::FALLBACK);
        }
        let lease = self.enter_preparation(false)?;
        match packet.completion.work_state()?.acquire(crate::g17::job::Engine::Compute) {
            Err(error) if error == EBUSY => return Err(render::FALLBACK),
            result => {
                result?;
            }
        }
        // A lone admission keeps the original latency-sensitive probe.
        // Competing publishers otherwise spin on a binding they do not own.
        if !self.context.compute_binding_hint()
            && self.shared.compute_demand.load(Ordering::Relaxed) > 1
        {
            return Err(render::FALLBACK);
        }
        let mut state = self.shared.state.lock();
        let firmware = (*state).as_deref_mut().ok_or(ENODEV)?;
        if !lease.is_current()
            || self.shared.crashed.load(Ordering::Acquire)
            || firmware.recovery.pending()
            || super::recovery::Memory::recovery_state(&firmware.init)? != 0
        {
            return Err(render::FALLBACK);
        }
        firmware.replay_compute(deferred)?;
        if !firmware.init.compute_vm_cached(self.context.vm())
            || !firmware.queues.compute_bound(self.owner, &self.context, required)?
        {
            return Err(render::FALLBACK);
        }
        if self.fans_out(packet, || {
            firmware.queues.compute_primary(self.owner).is_some_and(|queue| queue.sustained())
        }) {
            if firmware.queues.wants_compute_sibling(
                self.owner,
                &self.context,
                self.compute_channels,
                required,
            ) {
                // Bind a warm reusable sibling inline if one is ready; otherwise fall back once
                // so `compute_packet` can build a fresh surplus sibling off-lock.
                match firmware.queues.bind_reusable_sibling(
                    self.owner,
                    &self.context,
                    self.compute_channels,
                    required,
                )? {
                    Some(true) => self.sibling_backoff_until.store(0, Ordering::Relaxed),
                    Some(false) => return Err(render::FALLBACK),
                    None => {}
                }
            } else if !firmware
                .queues
                .has_compute_sibling_headroom(self.owner, &self.context, required)
            {
                self.sibling_backoff_until.store(
                    now_ns().saturating_add(super::pairs::SIBLING_HEADROOM_BACKOFF_NS),
                    Ordering::Relaxed,
                );
            }
        }
        if !self.claim_outer(firmware, crate::g17::job::Engine::Compute)? {
            return Err(render::FALLBACK);
        }
        let dependencies = firmware.queues.render_prefix(self.owner, packet)?;
        match self.publish_claimed(firmware, packet, dependencies.as_slice(), deferred) {
            Err(error) if (error == EBUSY || error == EAGAIN) && !packet.is_published() => {
                Err(render::FALLBACK)
            }
            result => {
                if result.is_ok() {
                    self.remember_direct(&firmware.queues);
                }
                result
            }
        }
    }

    /// A scheduled dependency may refer to a previous recovery epoch. Do not
    /// acquire consumer capacity until every live source is published now.
    pub(super) fn sources_published(&self, packet: &super::job::Packet) -> Result<bool> {
        let Some(sources) = packet.completion.sources() else { return Ok(true); };
        sources.check()?;
        if let Ok(lease) = self.shared.preparations.try_enter() {
            if let Some(port) = self.shared.port(&lease) {
                if !self.shared.crashed.load(Ordering::Acquire)
                    && port.recovery_state().ok() == Some(0)
                {
                    let generation = port.generation();
                    let mut all_fast = true;
                    for source in &sources.sources {
                        if source.submission.source_status()? {
                            continue;
                        }
                        if !source.submission.has_published_epoch(generation) {
                            all_fast = false;
                            break;
                        }
                    }
                    if all_fast {
                        return Ok(true);
                    }
                }
            }
        }
        let state = self.shared.state.lock();
        let firmware = state.as_deref().ok_or(ENODEV)?;
        if firmware.recovery.pending()
            || super::recovery::Memory::recovery_state(&firmware.init)? != 0
        { return Ok(false); }
        let generation = firmware.recovery.generation();
        for source in &sources.sources {
            if source.submission.source_status()? { continue; }
            let needed = usize::from(source.submission.unretired_members());
            if needed == 0 {
                if source.submission.source_status()? { continue; }
                return Ok(false);
            }
            let compute_found: usize = firmware.queues.compute.iter().flatten()
                .filter_map(|entry| entry.queue.as_deref())
                .map(|queue| queue.count_input_sources(&source.submission,
                    packet.completion.status(), generation))
                .sum();
            let render_found = firmware.queues.render.count_render_input_sources(
                &source.submission, packet.completion.status(), generation);
            if compute_found + render_found < needed
                && !source.submission.has_published_epoch(generation)
            {
                return Ok(false);
            }
        }
        Ok(true)
    }

    /// Called after taking this packet's publication claim. All waits and work
    /// state allocation precede the device mutex; only the checked epoch commits.
    fn compute_packet(
        &self,
        packet: &Arc<super::job::Packet>,
        deferred: &mut PublicationBatch<'_>,
    ) -> Result {
        packet.check_dependencies()?;
        let required = self.compute_capacity(&packet.command)?;
        if let Some(result) = self.compute_direct(packet, required, deferred) {
            return result;
        }
        let deferred = deferred.ensure()?;
        // A bound queue needs none of ensure_compute's admission passes. Try
        // without them; the publication section below checks the same state.
        // Every retry blocks on the release that ends its wait: retirement
        // progress (work states, ring room, replays) and the reopening of
        // publication after recovery both signal `progress`.
        let mut bound = true;
        let mut sibling_tried = false;
        let mut demand = None;
        let deadline = now_ns().saturating_add(super::preparation::QUEUE_WAIT_NS);
        let check = || {
            if packet.cancel_requested() { return Err(ECANCELED); }
            self.admission_open()?;
            if packet.context.outlived_firmware()
                || packet.completion.status().get() != 0
            {
                return Err(EIO);
            }
            Ok(())
        };
        let admission = Admission::new(deadline, &check);
        let progress = &self.shared.progress;
        let outer = self.outer_domain();
        // The waits below share one budget. When it runs out, the report names where it went.
        let result = (|| -> Result {
            loop {
                admission.check()?;
                let observed = progress.observe();
                let claimed = outer.as_ref().map(|domain| domain.observe());
                if !self.sources_published(packet)? {
                    let recovering = self.shared.state.lock().as_deref().is_some_and(|firmware| {
                        firmware.recovery.pending()
                            || super::recovery::Memory::recovery_state(&firmware.init).unwrap_or(0) != 0
                    });
                    if recovering {
                        admission.extend_for_recovery();
                    }
                    self.shared.queue_events();
                    let wait = if recovering { AdmissionWait::Recovery } else { AdmissionWait::Sources };
                    admission.timed(wait, || self.wait_release(progress, observed, &admission))?;
                    continue;
                }
                // All DRM dependencies were satisfied before this scheduler callback.
                // Recheck on every retry: pressure may yield an idle binding between
                // admission and publication without changing this logical queue.
                if !bound {
                    demand.get_or_insert_with(|| ComputeDemand::new(&self.shared));
                    admission.timed(AdmissionWait::Channel, || {
                        Backend::ensure_compute(self, required, &admission)
                    })?;
                    admission.check()?;
                }
                let lease = admission.timed(AdmissionWait::Preparation, || {
                    self.shared.preparations.enter_until(&admission)
                })?;
                // Work states free as this context's earlier commands retire, and turns advance
                // when older ordinals acquire or leave without waking the event worker.
                let work = packet.completion.work_state()?;
                match work.acquire_detailed(crate::g17::job::Engine::Compute)? {
                    Err(busy) => {
                        drop(lease);
                        let domain = match busy {
                            crate::g17::context::WorkStateBusy::Order => work.turn_domain(),
                            crate::g17::context::WorkStateBusy::Full => work.returns(),
                        };
                        let sample = domain.observe();
                        if matches!(
                            work.acquire_detailed(crate::g17::job::Engine::Compute)?,
                            Err(busy2) if busy2 == busy
                        ) {
                            admission.timed(AdmissionWait::WorkState, || {
                                self.wait_release(domain, sample, &admission)
                            })?;
                        }
                        continue;
                    }
                    Ok(_) => {}
                }
                let mut state = self.shared.state.lock();
                let firmware = (*state).as_deref_mut().ok_or(ENODEV)?;
                if !lease.is_current() {
                    drop(state);
                    continue;
                }
                admission.check()?;
                if self
                    .shared
                    .crashed
                    .load(core::sync::atomic::Ordering::Acquire)
                {
                    return Err(EIO);
                }
                let recovery_state = super::recovery::Memory::recovery_state(&firmware.init)?;
                if firmware.recovery.pending() || recovery_state != 0 {
                    admission.extend_for_recovery();
                    drop(state);
                    drop(lease);
                    self.shared.queue_events();
                    admission.timed(AdmissionWait::Recovery, || {
                        self.wait_release(progress, observed, &admission)
                    })?;
                    continue;
                }
                firmware.replay_compute(deferred)?;
                if !firmware.init.compute_vm_cached(self.context.vm())
                    || !firmware.queues.compute_bound(self.owner, &self.context, required)?
                {
                    bound = false;
                    drop(state);
                    drop(lease);
                    if !deferred.is_idle() {
                        deferred.finish();
                        packet.check_dependencies()?;
                    }
                    continue;
                }
                if !sibling_tried
                    && self.fans_out(packet, || {
                        firmware
                            .queues
                            .compute_primary(self.owner)
                            .is_some_and(|queue| queue.sustained())
                    })
                {
                    if firmware.queues.wants_compute_sibling(
                        self.owner,
                        &self.context,
                        self.compute_channels,
                        required,
                    ) {
                        sibling_tried = true;
                        match firmware.queues.bind_reusable_sibling(
                            self.owner,
                            &self.context,
                            self.compute_channels,
                            required,
                        )? {
                            Some(true) => {
                                self.sibling_backoff_until.store(0, Ordering::Relaxed);
                            }
                            Some(false) => {
                                drop(state);
                                drop(lease);
                                if !deferred.is_idle() {
                                    deferred.finish();
                                    packet.check_dependencies()?;
                                }
                                if self.try_add_compute_sibling(required, &admission)? {
                                    self.sibling_backoff_until.store(0, Ordering::Relaxed);
                                } else {
                                    self.sibling_backoff_until.store(
                                        now_ns().saturating_add(
                                            super::pairs::SIBLING_HEADROOM_BACKOFF_NS,
                                        ),
                                        Ordering::Relaxed,
                                    );
                                }
                                continue;
                            }
                            None => {}
                        }
                    } else if !firmware
                        .queues
                        .has_compute_sibling_headroom(self.owner, &self.context, required)
                    {
                        sibling_tried = true;
                        self.sibling_backoff_until.store(
                            now_ns().saturating_add(super::pairs::SIBLING_HEADROOM_BACKOFF_NS),
                            Ordering::Relaxed,
                        );
                    }
                }
                let held = self.claim_outer(firmware, crate::g17::job::Engine::Compute)?;
                if let (false, Some(domain), Some(claimed)) = (held, &outer, claimed) {
                    // The shared work ring has no unclaimed room: consumption or returned claims
                    // free it.
                    drop(state);
                    drop(lease);
                    if !deferred.is_idle() {
                        deferred.finish();
                        packet.check_dependencies()?;
                    }
                    self.shared.queue_events();
                    admission.timed(AdmissionWait::OuterRoom, || {
                        self.wait_release(domain, claimed, &admission)
                    })?;
                    continue;
                }
                let dependencies = firmware.queues.render_prefix(self.owner, packet)?;
                admission.check()?;
                let result = self.publish_claimed(firmware, packet, dependencies.as_slice(), deferred);
                if !packet.is_published()
                    && (matches!(result, Err(EAGAIN))
                        || (matches!(result, Err(EBUSY))
                            && (firmware.recovery.pending()
                                || super::recovery::Memory::recovery_state(&firmware.init)? != 0)))
                {
                    // Recovery or backpressure: nothing is firmware-visible. Other
                    // queues keep submitting and the event worker retires meanwhile.
                    let recovering = firmware.recovery.pending()
                        || super::recovery::Memory::recovery_state(&firmware.init)? != 0;
                    if recovering {
                        admission.extend_for_recovery();
                    }
                    drop(state);
                    drop(lease);
                    if !deferred.is_idle() {
                        // Inline `replay_compute` above may have queued a failed
                        // predecessor's fence signal in this batch; drain it off-lock
                        // and revalidate dependencies before waiting or retrying.
                        deferred.finish();
                        packet.check_dependencies()?;
                        continue;
                    }
                    self.shared.queue_events();
                    let wait = if recovering { AdmissionWait::Recovery } else { AdmissionWait::Publication };
                    admission.timed(wait, || self.wait_release(progress, observed, &admission))?;
                    continue;
                }
                if result.is_ok() {
                    self.remember_direct(&firmware.queues);
                }
                return result;
            }
        })();
        if matches!(result, Err(error) if error == EBUSY) && !packet.is_published() && admission.expired() {
            self.report_admission_expiry(&admission);
        }
        result
    }

    /// Warns about a compute publication whose admission budget ran out, so that the lost
    /// device it causes can be attributed: the owning process, the time spent in each wait,
    /// the owner's queue installation state and the recovery state. Rate-limited to the first
    /// few per boot.
    fn report_admission_expiry(&self, admission: &Admission<'_>) {
        static REPORTS: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
        const ADMISSION_REPORTS: u32 = 8;
        const NAMES: [&str; ADMISSION_WAITS] =
            ["sources", "channel", "preparation", "work state", "recovery", "outer room", "publication"];
        if REPORTS.load(Ordering::Relaxed) >= ADMISSION_REPORTS {
            return;
        }
        let (total, spent) = admission.spent_ms();
        // Read under the device mutex, print after it is released.
        let (queue, pending, recovery_state) = {
            let state = self.shared.state.lock();
            let Some(firmware) = (*state).as_deref() else {
                return;
            };
            (
                firmware.queues.compute(self.owner).map(|queue| queue.admission_state()),
                firmware.recovery.pending(),
                super::recovery::Memory::recovery_state(&firmware.init),
            )
        };
        if REPORTS.fetch_add(1, Ordering::Relaxed) >= ADMISSION_REPORTS {
            return;
        }
        pr_warn!(
            "asahi: G17: compute publication of owner {} (pid {}) gave up after {} ms; ms by wait: {}={} {}={} {}={} {}={} {}={} {}={} {}={}; queue {:?}; recovery pending {}, state {:?}\n",
            self.owner, self.context.owner_pid(), total,
            NAMES[0], spent[0], NAMES[1], spent[1], NAMES[2], spent[2], NAMES[3], spent[3],
            NAMES[4], spent[4], NAMES[5], spent[5], NAMES[6], spent[6],
            queue, pending, recovery_state,
        );
    }
}

impl super::Firmware {
    /// Both processors are stopped and their owner detached before this call.
    /// Error fences release their command mappings without the device mutex
    /// or an allocation-dependent collector.
    pub(in crate::g17) fn finish_stopped_queues(&mut self) {
        self.stop_render();
        for mut queue in self
            .queues
            .compute
            .iter_mut()
            .flatten()
            .filter_map(|entry| entry.queue.as_deref_mut())
        {
            let result = queue.stopped(&mut |event| {
                event.finish();
                Ok(())
            });
            if let Err(error) = result {
                dev_err!(
                    self.primary.state.shared.dev.as_ref(),
                    "Could not settle stopped compute queue: {:?}\n",
                    error
                );
            }
        }
        self.queues
            .admission
            .release_retained_owners_after_processor_stop();
    }
}

impl super::Shared {
    /// Charge only real watchdog expirations, after the per-job allowance. A command's first
    /// expiry is its own client's: settling it fails that client's work, or spares it behind
    /// another VM's, and the client can do that once per command it submits. Counted for the
    /// device, one process's hung commands, one per queue, stopped the GPU for every client
    /// until reboot. Only an expiry that settling the command did not end (`again`) counts
    /// toward the storm limit; a changing client or recovery generation cannot mint a fresh
    /// storm budget for those.
    pub(super) fn watchdog_timeout(self: &Arc<Self>, again: bool) -> bool {
        if self.crashed.load(Ordering::Acquire) { return true; }
        if !again { return false; }
        let stop = {
            let mut state = self.state.lock();
            state.as_deref_mut().is_none_or(|firmware| firmware.recovery.timeout_limit(now_ns()))
        };
        if stop { self.lose_device_quietly(); }
        stop
    }

    /// Workload-triggered stop: halt producers first, then join only for a
    /// bounded interval. A stalled borrower leaves stopped firmware and all its
    /// mappings owned in state. Only a later joined stop may detach/free them.
    pub(super) fn stop_runtime(&self) {
        let Some(_stopping) = self.stop.try_lock() else { return; };
        self.disable_rescan();
        {
            let mut state = self.state.lock();
            if let Some(firmware) = state.as_deref_mut() {
                if let Some(secondary) = firmware.secondary.as_mut() {
                    secondary.stop();
                }
                firmware.primary.stop();
            }
        }
        if self.preparations.wait_drained_until(now_ns().saturating_add(WORK_RING_WAIT_NS)).is_err() {
            dev_warn!(self.dev.as_ref(), "Stopped GPU retains outstanding preparation owners\n");
            return;
        }
        self.forget_port();
        let firmware = self.state.lock().take();
        self.finish_detached(firmware);
    }

    /// Joins construction and complete host teardown, including RTKit drops.
    /// The stop-only mutex outlives detached firmware destruction, so unbind
    /// cannot return while another stop caller still owns mailbox clients.
    /// Completion callbacks remain outside the device mutex. Direct handlers
    /// do not synchronously request or join stop; this path does not join
    /// scheduler workers.
    pub(super) fn stop_queues(&self) {
        self.preparations.wait_drained();
        let _stopping = self.stop.lock();
        self.forget_port();
        let firmware = {
            let mut state = self.state.lock();
            if let Some(firmware) = (*state).as_deref_mut() {
                // A firmware told to stop parks itself first: its CPUs then stop with nothing
                // in flight, and the next probe boots it again from the memory it was handed.
                if !self.crashed.load(Ordering::Acquire) {
                    firmware.park();
                }
                if let Some(secondary) = firmware.secondary.as_mut() {
                    secondary.stop();
                }
                firmware.primary.stop();
            }
            state.take()
        };
        self.finish_detached(firmware);
        // A fatal stop may already have detached and destroyed the RTKit clients.
        self.power_off_after_stop();
    }

    /// Both stop paths hold the stop mutex through RTKit destruction.
    fn finish_detached(&self, firmware: Option<KBox<super::Firmware>>) {
        let Some(mut firmware) = firmware else { return };
        if !firmware.init.has_engine_retirement_witness() {
            // Engines may still write into the session's pages after the processors
            // stop, and nothing here proves they have stopped: keep the session. Its
            // callbacks run this module's code: the start pinned the module, so this
            // only confirms the pin.
            if super::retain_session().is_err() {
                dev_err!(self.dev.as_ref(), "GPU session kept without a module pin\n");
            }
            // A later unbind must never restore memory under a retained engine.
            self.boot_memory.lock().take();
            core::mem::forget(firmware);
            return;
        }
        firmware.finish_stopped_queues();
    }
}

/// Idle retained compute queues that keep their USC pool populated; older idle
/// pools give their backing back.
const COMPUTE_WARM_CAP: usize = 4;
/// A retained pool idle this long gives its backing back regardless of the
/// cap: a burst of short-lived clients still finds warm pools, but the pools
/// of clients that are gone do not stay resident. The macOS driver frees a
/// client's USC pools with the client and has an idle shrink; ten seconds
/// matches its idle parameter-buffer shrink.
const COMPUTE_WARM_EXPIRY_NS: u64 = 10_000_000_000;
/// An open client's compute queue that published nothing for this long gives
/// its USC backing back (161 MiB on a 40-core T6041) until its next compute
/// SUBMIT provisions again. Matches `RENDER_POOL_IDLE_NS`.
const COMPUTE_OPEN_IDLE_NS: u64 = 30_000_000_000;

impl super::Firmware {
    /// Event-worker service step: witness consumed pool releases, then release the
    /// oldest idle retained pools beyond the warm cap.
    /// Detached owner bindings and vacated pool backing go to `deferred`, which
    /// the worker finishes after releasing the device mutex.
    /// Returns the delay until a retained pool expires, for the worker's wake.
    pub(in crate::g17) fn service_compute_pools(
        &mut self,
        deferred: &mut DeferredBatch,
        now: u64,
    ) -> Result<Option<u64>> {
        let mut freed = false;
        let mut releasing = false;
        let withheld = self.queues.withheld();
        let recovery_closed = !self.recovery.pending()
            && super::recovery::Memory::recovery_state(&self.init)? == 0;
        let generation = self.recovery.generation();
        for mut queue in self
            .queues
            .compute
            .iter_mut()
            .flatten()
            .filter_map(|entry| entry.queue.as_deref_mut())
        {
            let busy = !queue.channel_free();
            queue.recycle_killed(generation, recovery_closed)?;
            queue.recycle_quarantined_idle()?;
            if deferred.vacated_room() {
                let park_room = self.queues.parked.len() < compute::MAX_PARKED;
                if let Some(mut vacated) = queue.take_recycled_ring(withheld, park_room) {
                    if let Some(ring) = vacated.take_park() {
                        // `park_room` checked the capacity, reserved at probe.
                        self.queues.parked.push_within_capacity(ring).map_err(|_| EIO)?;
                    }
                    keep_backing(&self.queues.reserves, &mut vacated);
                    deferred.defer_vacated(vacated);
                    freed = true;
                }
            }
            if let Some(binding) = queue.detach_exited_owner() {
                deferred.defer_binding(binding);
            }
            freed |= busy && queue.channel_free();
            releasing |= queue.pool_release_pending();
        }
        deferred.object_pool = Some(self.pool.clone());
        freed |= self.queues.observe_pool_releases(&self.init, deferred)? != 0;
        self.queues.trim_reserves(deferred);
        let shared = &self.primary.state.shared;
        // Edge notifications cover the transitions this driver makes; every
        // event pass also rechecks the level, so capacity that appeared through
        // another engine (render QIDs, closed logical queues, render-held work
        // states) still ends a scheduler wait that has no timeout of its own.
        if freed
            || (shared.channels.has_waiters()
                && self.queues.compute_readiness(0, None) == Readiness::Ready)
        {
            shared.channels.notify();
        }
        // A pool release has no completion event: each observation pass is
        // the progress a growing owner waits for.
        if releasing || shared.progress.has_waiters() {
            shared.progress.notify();
        }
        if self.queues.compute.iter().flatten().filter_map(|entry| entry.queue.as_deref())
            .any(|queue| queue.pool_release_stalled(now)) {
            return Err(ETIMEDOUT);
        }
        if self.render_control_backpressured() {
            return Ok(None);
        }
        // While the shared lower window refuses free-list backing, no idle
        // retained compute pool stays warm: render and new compute need it more.
        let cap = if super::freelist::lower_pressure() {
            0
        } else if self.primary.state.shared.compute_demand.load(Ordering::Acquire) != 0 {
            // A retired channel being requested by another runnable publisher
            // is not an unused warm pool. Keep its existing backing through
            // handoff; real allocation pressure above still forces reclamation.
            super::kick::COMPUTE_CHANNELS
        } else {
            COMPUTE_WARM_CAP
        };
        let (mut published, next) = self.queues.vacate_idle_pools(
            &self.init,
            cap,
            now,
            COMPUTE_WARM_EXPIRY_NS,
        )?;
        if recovery_closed && published < 4 {
            published += self
                .queues
                .vacate_idle_open_compute_pools(&self.init, now, 4 - published)?;
        }
        if published != 0 {
            fence(Ordering::SeqCst);
            self.primary.notify(crate::g17::MSG_CONTROL_NOTIFY)?;
        }
        Ok(next)
    }
}


impl Registry {
    pub(super) fn write_capacity(&self, f: &mut kernel::fmt::Formatter<'_>) -> kernel::fmt::Result {
        self.qids.write_capacity(f)?;
        self.admission.write_capacity(f)?;
        self.buffers.write_capacity(f)?;
        writeln!(f, "qos_ids used={} total=126", self.qos_ids.used())?;
        writeln!(f, "metrics_ids used={} total={}", self.metrics.used(), super::fw::buffer::METRICS_SLOTS)?;
        self.render.write_capacity(f)?;
        let now = now_ns();
        let waits = || self.compute.iter().flatten().filter_map(|entry| entry.queue.as_deref())
            .filter_map(|queue| queue.kill_waiting(now));
        compute_exit::write_kill_waits(f, waits().count(), waits().max().unwrap_or(0))?;
        compute_exit::write_render_kills(f, self.teardown.kill_waits(now).count(),
                                         self.teardown.kill_waits(now).max().unwrap_or(0))?;
        writeln!(f, "compute_slots used={} total={} reusable={} building={}",
                 self.compute.iter().flatten().count(), self.compute.len(),
                 self.compute.iter().flatten().filter_map(|entry| entry.queue.as_deref()).filter(|queue| queue.reusable()).count(),
                 self.compute.iter().flatten().filter(|entry| entry.queue.is_none()).count())?;
        writeln!(f, "compute_channels used={} fresh_fits={}",
                 self.compute.iter().flatten().count(),
                 u8::from(self.compute_qid_fits()))?;
        writeln!(f, "scheduler_teardown pending={}", self.teardown.len())?;
        for queue in self.compute.iter().flatten().filter_map(|entry| entry.queue.as_deref()) {
            queue.write_capacity(f)?;
        }
        Ok(())
    }
}

/// Minimum lower-VA span required for a render pool on this GPU shape, floored
/// at the 44-block [`super::freelist::RENDER_POOL_SPAN`].
pub(super) fn render_pool_lower_span(active_cores: u32, clusters: u32, requested: usize) -> u64 {
    let base = super::fw::render_rt::base_blocks(active_cores, clusters)
        .unwrap_or(super::fw::freelist::RENDER_BLOCKS);
    super::freelist::pool_span(base.max(requested)).max(super::freelist::RENDER_POOL_SPAN)
}

/// Minimum lower-VA span required for a compute pool on this GPU shape, floored
/// at the 44-block [`super::freelist::RENDER_POOL_SPAN`].
pub(super) fn compute_pool_lower_span(
    active_cores: u32,
    compute_blocks: usize,
    requested: usize,
) -> u64 {
    let base = super::fw::compute_pool::base_blocks(compute_blocks, active_cores)
        .unwrap_or(super::fw::freelist::COMPUTE_BLOCKS);
    super::freelist::pool_span(base.max(requested)).max(super::freelist::RENDER_POOL_SPAN)
}

impl Backend {
    fn compute_lower_span(&self, required: super::freelist::ComputeCapacity) -> u64 {
        let requested = match required {
            super::freelist::ComputeCapacity::Blocks(blocks) => blocks,
            super::freelist::ComputeCapacity::M5(_) => 0,
        };
        compute_pool_lower_span(
            self.shared.active_cores,
            self.shared.compute_blocks,
            requested,
        )
    }

    pub(super) fn render_lower_span(&self) -> u64 {
        render_pool_lower_span(
            self.shared.active_cores,
            self.shared.clusters,
            self.context.render_blocks(),
        )
    }

    /// Compute admission without a channel: give back what pressure allows, then
    /// retry immediately if backing was freed or block until a channel is released
    /// after `observed` (sampled before the failed check).
    fn wait_channels(
        &self,
        observed: u64,
        admission: &Admission<'_>,
        reclaim_backing: bool,
        min_span: u64,
    ) -> Result {
        if self.reclaim_capacity(admission, reclaim_backing, min_span)? {
            return Ok(());
        }
        self.wait_release(&self.shared.channels, observed, admission)
    }

    /// Blocks until `domain` is signalled after `observed`, this packet's admission ends, or one
    /// admission slice passes: cancellation and logical close have no release to wait for.
    fn wait_release(
        &self,
        domain: &super::availability::Availability,
        observed: u64,
        admission: &Admission<'_>,
    ) -> Result {
        use kernel::dma_fence::RawDmaFence;
        let slice = admission.slice_ms()?;
        if let Some(fence) = domain.wait(observed)? {
            // SAFETY: The owned fence keeps the raw DMA fence alive throughout the wait.
            let waited = unsafe {
                kernel::bindings::dma_fence_wait_timeout(
                    fence.raw(),
                    false,
                    kernel::time::msecs_to_jiffies(slice) as isize,
                )
            };
            if waited < 0 {
                return Err(Error::from_errno(waited as i32));
            }
        }
        admission.check()
    }

    /// The shared lower window refuses free-list backing, or has no room for one
    /// more pool of `min_span` bytes: idle render pools are worth giving back.
    /// Never on M5, which places and reclaims its pools by identity.
    fn lower_window_short(&self, min_span: u64) -> bool {
        if self.context.is_m5() {
            return false;
        }
        if super::freelist::lower_pressure() {
            return true;
        }
        let uat = {
            let state = self.shared.state.lock();
            match (*state).as_deref() {
                Some(firmware) => firmware.uat.clone(),
                None => return false,
            }
        };
        let threshold = min_span.max(super::freelist::RENDER_POOL_SPAN);
        // Off the device mutex: this takes the address space's lock.
        uat.kernel_lower_vm()
            .capacity(uat.kernel_lower_dynamic_range())
            .is_ok_and(|(_, largest)| largest < threshold)
    }

    /// Reclaim steps of a capacity wait that never sleep: observe consumed pool releases and,
    /// under backing pressure, give idle pools back. Returns whether any backing was freed.
    fn reclaim_capacity(
        &self,
        admission: &Admission<'_>,
        reclaim_backing: bool,
        min_span: u64,
    ) -> Result<bool> {
        admission.check()?;
        let mut deferred = DeferredBatch::reclaim()?;
        let pools = reclaim_backing && self.lower_window_short(min_span);
        let result: Result = (|| {
            // A short reclaim transaction obeys the same session/epoch gate as
            // publication. Never keep this lease while sleeping for capacity.
            let lease = self.shared.preparations.try_enter()?;
            let mut state = self.shared.state.lock();
            let firmware = state.as_deref_mut().ok_or(ENODEV)?;
            if !lease.is_current() || self.shared.crashed.load(Ordering::Acquire) {
                return Err(EAGAIN);
            }
            if firmware.recovery.pending() || super::recovery::Memory::recovery_state(&firmware.init)? != 0 {
                return Ok(());
            }
            // Consumption, not publication or an elapsed timeout, frees backing.
            firmware.queues.observe_pool_releases(&firmware.init, &mut deferred)?;
            // Pool eviction addresses backing allocation pressure, not channel
            // occupancy. Normal idle expiry and the retained-pool cap still run
            // in the event worker for either kind of admission wait.
            if pools {
                firmware.queues.reclaim_idle_render_pools(&firmware.init, &mut deferred)?;
            }
            if !firmware.render_control_backpressured() {
                let (mut published, _) = if reclaim_backing {
                    firmware.queues.vacate_idle_pools(&firmware.init, 0, now_ns(), 0)?
                } else {
                    firmware.queues.vacate_idle_pools(
                        &firmware.init,
                        usize::MAX,
                        now_ns(),
                        u64::MAX,
                    )?
                };
                if pools && published == 0 {
                    published += firmware
                        .queues
                        .vacate_shareable_compute_pool(&firmware.init, Some(self.owner))?;
                }
                if published != 0 {
                    fence(Ordering::SeqCst);
                    firmware.primary.notify(super::MSG_CONTROL_NOTIFY)?;
                }
            }
            Ok(())
        })();
        // Backing that goes back to its owner, or client views alone, free no lower range.
        let freed = !deferred.render.is_empty()
            || deferred.vacated.iter().any(|vacated| vacated.frees_backing())
            || !deferred.bindings.is_empty();
        deferred.finish();
        if freed {
            self.shared.channels.notify();
        }
        self.shared.queue_events();
        match result {
            Err(error) if error == EAGAIN => {}
            result => result?,
        }
        admission.check()?;
        Ok(freed)
    }
}

#[kunit_tests(asahi_g17_shared_capacity)]
mod shared_capacity_tests {
    use super::*;
    use crate::g17::fw::render::Deflake;
    use crate::g17::fw::variant::V26A428;

    #[test]
    fn all_logical_render_owners_fit_beside_shared_compute() {
        let mut registry = KBox::init(
            Registry::new(1, Deflake::ONE_CLUSTER, [0; 2], &V26A428),
            GFP_KERNEL,
        )
        .unwrap();
        let mut leases = KVec::with_capacity(crate::mmu::MAX_EXECUTION_CONTEXTS as usize, GFP_KERNEL).unwrap();
        let mut slots = KVec::with_capacity(crate::mmu::MAX_EXECUTION_CONTEXTS as usize, GFP_KERNEL).unwrap();
        for _ in 0..crate::mmu::MAX_EXECUTION_CONTEXTS {
            slots.push(registry.admission.reserve_queue().unwrap(), GFP_KERNEL).unwrap();
        }
        // With every execution context open, compute keeps only the channels
        // that leave each logical queue a dedicated render pair.
        for owner in 1..=super::super::kick::COMPUTE_FLOOR as u64 {
            registry.reserve_compute(owner).unwrap();
        }
        assert!(matches!(registry.reserve_compute(1000), Err(EAGAIN)));
        assert!(registry.qids.render_fits(slots.len()));
        for owner in 1..=u64::from(crate::mmu::MAX_EXECUTION_CONTEXTS) {
            let lease = registry.admission.acquire_render(owner, 1, None, u64::MAX, || Ok(())).unwrap();
            registry.ensure_render_ids(lease.slot(), owner).unwrap();
            leases.push(lease, GFP_KERNEL).unwrap();
        }
        assert_eq!(leases.len(), crate::mmu::MAX_EXECUTION_CONTEXTS as usize);
        // Every accepted logical render owner now has its physical pair; no
        // published identity was cancelled or retyped to achieve the fit.
    }

    #[test]
    fn a_publication_batch_comes_back_only_when_idle() {
        let pool = SparePool::new().unwrap();
        let ptrs: [_; SparePool::SLOTS] =
            core::array::from_fn(|idx| pool.slots[idx].as_ref().unwrap().values.as_ptr());
        let spare = KBox::pin_init(kernel::new_mutex!(pool), GFP_KERNEL).unwrap();

        // An untouched batch never acquires the spare mutex (even while held) and drops as a no-op.
        {
            let _held = spare.lock();
            let mut untouched = PublicationBatch::lazy(&spare);
            assert!(untouched.is_untouched());
            untouched.finish_batch();
            drop(untouched);
        }
        for (idx, ptr) in ptrs.iter().enumerate() {
            assert_eq!(spare.lock().slots[idx].as_ref().unwrap().values.as_ptr(), *ptr);
        }

        // Four simultaneous lazy handles pop all preallocated slots and return them when idle.
        {
            let mut a = PublicationBatch::lazy(&spare);
            let mut b = PublicationBatch::lazy(&spare);
            let mut c = PublicationBatch::lazy(&spare);
            let mut d = PublicationBatch::lazy(&spare);
            assert_eq!(a.ensure().unwrap().values.as_ptr(), ptrs[0]);
            assert_eq!(b.ensure().unwrap().values.as_ptr(), ptrs[1]);
            assert_eq!(c.ensure().unwrap().values.as_ptr(), ptrs[2]);
            assert_eq!(d.ensure().unwrap().values.as_ptr(), ptrs[3]);
            assert!(!a.is_untouched() && !b.is_untouched() && !c.is_untouched() && !d.is_untouched());
            assert!(spare.lock().slots.iter().all(Option::is_none));
            // A fifth concurrent off-lock ensure() allocates and drops when all slots are full.
            let mut e = PublicationBatch::lazy(&spare);
            let _ = e.ensure().unwrap();
            drop(a);
            drop(b);
            drop(c);
            drop(d);
            drop(e);
        }
        for (idx, ptr) in ptrs.iter().enumerate() {
            assert_eq!(spare.lock().slots[idx].as_ref().unwrap().values.as_ptr(), *ptr);
        }

        // A non-idle batch is dropped instead of returning to the spare pool.
        {
            let mut busy = PublicationBatch::lazy(&spare);
            busy.ensure().unwrap().has_source_completions = true;
        }
        assert!(spare.lock().slots[0].is_none());
        for (idx, ptr) in ptrs.iter().enumerate().skip(1) {
            assert_eq!(spare.lock().slots[idx].as_ref().unwrap().values.as_ptr(), *ptr);
        }
    }

    #[test]
    fn exhausted_spare_pool_push_uses_overflow_without_dropping_failure() {
        use crate::g17::{
            completion::{Completion, Deferred},
            job::fence_status,
            status::VmStatus,
        };
        use kernel::{c_str, dma_fence::FenceContexts, sync::LockClassKey};

        static TEST_KEY: Pin<&LockClassKey> = kernel::static_lock_class!();
        let contexts = FenceContexts::new(1, c_str!("asahi_pub_overflow"), TEST_KEY).unwrap();
        let spare = KBox::pin_init(kernel::new_mutex!(SparePool::new().unwrap()), GFP_KERNEL)
            .unwrap();

        // Lend every preallocated spare batch to concurrent publishers.
        let mut a = PublicationBatch::lazy(&spare);
        let mut b = PublicationBatch::lazy(&spare);
        let mut c = PublicationBatch::lazy(&spare);
        let mut d = PublicationBatch::lazy(&spare);
        let _ = a.ensure().unwrap();
        let _ = b.ensure().unwrap();
        let _ = c.ensure().unwrap();
        let _ = d.ensure().unwrap();
        assert!(spare.lock().slots.iter().all(Option::is_none));

        // A fifth and sixth publisher concurrently hitting quarantine under
        // publication locks both use the preallocated overflow collector: no
        // allocation, no ENOMEM, immediate VM-status poison, and each handle
        // drains only its own entries at its own off-lock finish_batch().
        let status_e = Arc::pin_init(VmStatus::new(), GFP_KERNEL).unwrap();
        let (comp_e, fence_e) = Completion::test_pair(&contexts, &status_e).unwrap();
        let mut e = PublicationBatch::lazy(&spare);
        assert!(e.push(Deferred::FailedOwned(comp_e, EIO)).is_ok());
        assert!(!e.is_untouched());
        assert_eq!(status_e.get(), EIO.to_errno());
        assert_eq!(fence_status(&fence_e), 0);

        let status_f = Arc::pin_init(VmStatus::new(), GFP_KERNEL).unwrap();
        let (comp_f, fence_f) = Completion::test_pair(&contexts, &status_f).unwrap();
        let mut f = PublicationBatch::lazy(&spare);
        assert!(f.push(Deferred::FailedOwned(comp_f, EIO)).is_ok());
        assert_eq!(spare.lock().overflow.len(), 2);

        // Finishing `f` settles only `f`'s completion and leaves `e`'s entry
        // untouched until `e` reaches its own off-lock finish boundary.
        f.finish_batch();
        assert_eq!(fence_status(&fence_f), EIO.to_errno());
        assert_eq!(fence_status(&fence_e), 0);
        assert_eq!(spare.lock().overflow.len(), 1);

        e.finish_batch();
        assert_eq!(fence_status(&fence_e), EIO.to_errno());
        assert!(spare.lock().overflow.is_empty());

        // Even if overflow capacity itself is exhausted, VM status is poisoned
        // and the returned error is EIO rather than ENOMEM.
        let overflow_cap = spare.lock().overflow.capacity();
        for _ in 0..overflow_cap {
            let s = Arc::pin_init(VmStatus::new(), GFP_KERNEL).unwrap();
            let (comp, _) = Completion::test_pair(&contexts, &s).unwrap();
            assert!(e.push(Deferred::FailedOwned(comp, EIO)).is_ok());
        }
        let extra_status = Arc::pin_init(VmStatus::new(), GFP_KERNEL).unwrap();
        let (extra_comp, _) = Completion::test_pair(&contexts, &extra_status).unwrap();
        assert_eq!(e.push(Deferred::FailedOwned(extra_comp, EIO)), Err(EIO));
        assert_eq!(extra_status.get(), EIO.to_errno());
        e.finish_batch();
        assert!(spare.lock().overflow.is_empty());

        drop(a);
        drop(b);
        drop(c);
        drop(d);
        drop(e);
        drop(f);
        assert!(spare.lock().slots.iter().all(Option::is_some));
    }

    #[test]
    fn a_reclaim_has_room_for_the_render_pools_it_gives_back() {
        let publication = DeferredBatch::publication().unwrap();
        let reclaim = DeferredBatch::reclaim().unwrap();
        assert!(!publication.render_backing_room());
        assert!(!publication.vacated_room());
        assert!(reclaim.render_backing_room());
        assert!(reclaim.vacated_room());
    }

    #[test]
    fn lower_pool_span_scales_with_gpu_shape() {
        use super::super::freelist::{pool_span, RENDER_POOL_SPAN};
        assert_eq!(render_pool_lower_span(5, 1, 44), RENDER_POOL_SPAN);
        assert_eq!(compute_pool_lower_span(5, 21, 0), RENDER_POOL_SPAN);
        assert_eq!(render_pool_lower_span(20, 2, 44), RENDER_POOL_SPAN);
        assert_eq!(compute_pool_lower_span(20, 21, 0), pool_span(60));
        assert_eq!(render_pool_lower_span(32, 4, 44), pool_span(96));
        assert_eq!(compute_pool_lower_span(32, 96, 0), pool_span(96));
        assert_eq!(render_pool_lower_span(40, 4, 44), pool_span(120));
        assert_eq!(compute_pool_lower_span(40, 160, 0), pool_span(160));
        assert_eq!(compute_pool_lower_span(40, 160, 192), pool_span(192));
        assert!(render_pool_lower_span(40, 4, 44) > RENDER_POOL_SPAN);
        assert!(compute_pool_lower_span(40, 160, 0) > render_pool_lower_span(40, 4, 44));
    }

    #[test]
    fn source_count_starts_at_zero() {
        let batch = DeferredBatch::worker().unwrap();
        assert_eq!(batch.source_count, 0);
        assert!(!batch.has_source_completions);
    }

    #[test]
    fn source_count_resets_on_finish() {
        let mut batch = DeferredBatch::worker().unwrap();
        batch.source_count = 5;
        batch.has_source_completions = true;
        batch.finish();
        assert_eq!(batch.source_count, 0);
        assert!(!batch.has_source_completions);
    }

    #[test]
    fn empty_batch_is_idle() {
        let batch = DeferredBatch::empty();
        assert!(batch.is_idle());
        assert_eq!(batch.source_count, 0);
    }

    #[test]
    fn batch_with_source_count_is_not_idle() {
        let mut batch = DeferredBatch::worker().unwrap();
        batch.source_count = 1;
        assert!(!batch.is_idle());
    }

    #[test]
    fn a_qid_floor_admits_only_the_render_pairs_it_leaves() {
        use crate::g17::fw::variant::V25G83;
        let limit = super::super::kick::queue_limit(V25G83.qid_floor);
        assert_eq!(limit, 42);
        let mut registry = KBox::init(
            Registry::new(2, Deflake::TWO_CLUSTERS, [0; 2], &V25G83),
            GFP_KERNEL,
        )
        .unwrap();
        let mut slots = KVec::with_capacity(limit as usize, GFP_KERNEL).unwrap();
        let mut leases = KVec::with_capacity(limit as usize, GFP_KERNEL).unwrap();
        for owner in 1..=u64::from(limit) {
            slots.push(registry.admission.reserve_queue().unwrap(), GFP_KERNEL).unwrap();
            let lease = registry.admission.acquire_render(owner, 1, None, u64::MAX, || Ok(())).unwrap();
            registry.ensure_render_ids(lease.slot(), owner).unwrap();
            leases.push(lease, GFP_KERNEL).unwrap();
        }
        // The next logical queue is refused when it is created, not left waiting for a pair.
        assert!(matches!(registry.admission.reserve_queue(), Err(ENOSPC)));
    }

    #[test]
    fn four_clients_have_capacity_before_any_owner_closes() {
        let mut registry = KBox::init(
            Registry::new(1, Deflake::ONE_CLUSTER, [0; 2], &V26A428),
            GFP_KERNEL,
        )
        .unwrap();
        let mut leases = KVec::with_capacity(36, GFP_KERNEL).unwrap();
        for client in 0..4u64 {
            for queue in 0..9u64 {
                let owner = 1 + client * 9 + queue;
                let lease = registry.admission.acquire_render(owner, 1, None, u64::MAX, || Ok(())).unwrap();
                registry.ensure_render_ids(lease.slot(), owner).unwrap();
                leases.push(lease, GFP_KERNEL).unwrap();
            }
        }
        for owner in 1..=super::super::kick::COMPUTE_FLOOR as u64 {
            registry.reserve_compute(owner).unwrap();
        }
        assert_eq!(leases.len(), 36);
    }

    #[test]
    fn compute_grows_with_free_qids_and_narrows_queue_admission() {
        let mut registry = KBox::init(Registry::new(1, Deflake::ONE_CLUSTER, [0; 2], &V26A428), GFP_KERNEL).unwrap();
        let mut slots = KVec::with_capacity(20, GFP_KERNEL).unwrap();
        for _ in 0..20 {
            slots.push(registry.admission.reserve_queue().unwrap(), GFP_KERNEL).unwrap();
        }
        // Sixteen open compute clients each keep their own channel.
        for owner in 1..=16u64 {
            registry.reserve_compute(owner).unwrap();
        }
        // Growth stops where open queues plus headroom would lose their pairs.
        let mut owner = 17;
        while registry.reserve_compute(owner).is_ok() {
            owner += 1;
        }
        assert!(registry.qids.render_fits(slots.len() + 24));
        assert!(!registry.qids.render_fits(crate::mmu::MAX_EXECUTION_CONTEXTS as usize));
    }

    #[test]
    fn cancelable_siblings_do_not_block_compute_on_full_qid_table() {
        let mut registry = KBox::init(
            Registry::new(1, Deflake::ONE_CLUSTER, [0; 2], &V26A428),
            GFP_KERNEL,
        )
        .unwrap();
        let mut slots = KVec::with_capacity(32, GFP_KERNEL).unwrap();
        for owner in 1..=32u64 {
            slots.push(registry.admission.reserve_queue().unwrap(), GFP_KERNEL).unwrap();
            let lease = registry
                .admission
                .acquire_render(owner, 2, None, u64::MAX, || Ok(()))
                .unwrap();
            registry.ensure_render_ids(lease.slot(), owner).unwrap();
            registry.publish_render_ids(lease.slot()).unwrap();
            if owner <= 31 {
                let sibling = registry
                    .admission
                    .warmable_sibling(owner, lease.slot())
                    .unwrap();
                registry.ensure_render_ids(sibling.slot(), owner).unwrap();
                drop(sibling);
            }
            drop(lease);
        }
        // All 128 QIDs are now occupied: 32 published primaries (64), 31 idle
        // unpublished siblings (62), and the two bootstrap render reservations.
        assert!(!registry.qids.render_pair_fits());
        // Consume both bootstrap replacements with installed compute channels.
        registry.reserve_compute(1000).unwrap();
        registry.reserve_compute(1001).unwrap();
        // Raw compute_fits() is false because no free or bootstrap QID remains,
        // yet idle unpublished siblings can yield QIDs for fresh compute work.
        assert!(!registry.qids.compute_fits(registry.admission.render_demand(0)));
        assert!(registry.has_cancelable_render_spare().unwrap());
        assert!(registry.compute_qid_fits());
        assert!(matches!(registry.compute_readiness(1002, None), Readiness::Ready));
        let mut reclaimed = None;
        registry.reserve_compute_reclaiming(1002, &mut reclaimed).unwrap();
        assert!(reclaimed.is_some());
        drop(reclaimed);
        // Compute grows to the full budget left above render_reserve(32) = 114.
        let mut count = 3usize;
        let mut owner = 1003u64;
        while registry.compute_qid_fits() {
            let mut spare = None;
            registry.reserve_compute_reclaiming(owner, &mut spare).unwrap();
            drop(spare);
            count += 1;
            owner += 1;
        }
        assert_eq!(count, super::super::kick::QID_COUNT - super::super::kick::render_reserve(32));
        assert!(matches!(registry.compute_readiness(owner, None), Readiness::Channel));
        let mut spare = None;
        assert!(matches!(registry.reserve_compute_reclaiming(owner, &mut spare), Err(EAGAIN)));
        assert!(spare.is_none());
        assert!(registry.qids.render_fits(slots.len() + 24));
    }
}

#[kunit_tests(asahi_g17_inline_doorbell)]
mod inline_doorbell_tests {
    use super::{DoorbellAction, InlineDoorbell};
    use crate::g17::{
        job::{Engine, InlineDoorbellBackend, InlineDoorbellGuard},
        preparation::{Gate, Lease},
    };
    use core::cell::{Cell, RefCell};
    use kernel::{prelude::*, sync::Arc};

    struct FakeDoorbellBackend {
        gate: Arc<Gate>,
        generation: Cell<u64>,
        recovery_state: Cell<u32>,
        crashed: Cell<bool>,
        fail_notify: Cell<bool>,
        rings: RefCell<[(Option<Engine>, u64); 8]>,
        ring_count: Cell<usize>,
        lease_held_during_ring: Cell<bool>,
    }

    impl FakeDoorbellBackend {
        fn new() -> Self {
            Self {
                gate: Gate::new().unwrap(),
                generation: Cell::new(1),
                recovery_state: Cell::new(0),
                crashed: Cell::new(false),
                fail_notify: Cell::new(false),
                rings: RefCell::new([(None, 0); 8]),
                ring_count: Cell::new(0),
                lease_held_during_ring: Cell::new(false),
            }
        }

        fn has_held_lease(&self) -> bool {
            self.gate.wait_drained_until(0).is_err()
        }

        fn notify_raw(&self, engine: Engine, message: u64) -> Result {
            if self.fail_notify.get() {
                return Err(EIO);
            }
            self.lease_held_during_ring.set(self.has_held_lease());
            let idx = self.ring_count.get();
            self.rings.borrow_mut()[idx] = (Some(engine), message);
            self.ring_count.set(idx + 1);
            Ok(())
        }

        fn flush_pending(
            &self,
            engine: Engine,
            message: u64,
            generation: u64,
            _lease: &Lease,
        ) -> Result {
            if self.crashed.get()
                || self.generation.get() != generation
                || self.recovery_state.get() != 0
            {
                return Ok(());
            }
            self.notify_raw(engine, message)
        }

        fn publish(
            &self,
            doorbells: &mut InlineDoorbell,
            engine: Engine,
            message: u64,
            defer: bool,
        ) -> Result {
            let generation = self.generation.get();
            let mut action = DoorbellAction::new(defer);
            if action.defer(message) {
                let lease = self.gate.try_enter().unwrap();
                doorbells.record_deferred(engine, message, generation, lease, |e, m, g, l| {
                    self.flush_pending(e, m, g, l)
                })
            } else {
                doorbells.ring_immediate(
                    engine,
                    message,
                    generation,
                    |e, m, g, l| self.flush_pending(e, m, g, l),
                    || self.notify_raw(engine, message),
                )
            }
        }

        fn flush_now_latch(&self, doorbells: &mut InlineDoorbell) {
            let _ = doorbells.flush_latch_with(|e, m, g, l| self.flush_pending(e, m, g, l));
        }

        /// Mirrors `try_compute_early()` hitting an unpublished `Some(Err(_))`
        /// from `compute_direct_packet()` before `finish_publication_inline()`
        /// -> `rollback_unpublished_compute()` -> `preparations.enter(false)`.
        fn unpublished_compute_error_with_rollback(
            &self,
            doorbells: &mut InlineDoorbell,
            on_drained: impl FnOnce(),
        ) -> Result {
            self.flush_now_latch(doorbells);
            if !self.has_held_lease() {
                on_drained();
            }
            let rollback_lease = self.gate.enter(false)?;
            drop(rollback_lease);
            Ok(())
        }

        fn rings(&self) -> [(Option<Engine>, u64); 8] {
            *self.rings.borrow()
        }

        fn submit_run(
            &self,
            commands: &[(Engine, u64)],
            fail_at: Option<usize>,
        ) -> Result {
            let mut guard = InlineDoorbellGuard::new(self);
            let mut remaining = [0usize; 2];
            for &(engine, _) in commands {
                remaining[engine.index()] += 1;
            }
            let mut started = [false; 2];
            for (i, &(engine, message)) in commands.iter().enumerate() {
                remaining[engine.index()] -= 1;
                let has_later_same_engine = remaining[engine.index()] > 0;
                let defer_doorbell = InlineDoorbellGuard::<Self>::should_defer(
                    started,
                    Some(engine),
                    has_later_same_engine,
                );
                if fail_at == Some(i) {
                    return Err(EIO);
                }
                self.publish(guard.state_mut(), engine, message, defer_doorbell)?;
                started[engine.index()] = has_later_same_engine;
            }
            guard.flush()
        }
    }

    impl InlineDoorbellBackend for FakeDoorbellBackend {
        type InlineDoorbell = InlineDoorbell;

        fn begin_inline_doorbells(&self) -> Self::InlineDoorbell {
            InlineDoorbell::new()
        }

        fn flush_inline_doorbell(&self, doorbells: &mut Self::InlineDoorbell) -> Result {
            doorbells.flush_with(|e, m, g, l| self.flush_pending(e, m, g, l))
        }
    }

    #[test]
    fn first_and_last_policy_and_engine_switch() {
        // N=1 -> 1 ring immediately.
        let rt = FakeDoorbellBackend::new();
        rt.submit_run(&[(Engine::Compute, 0x102)], None).unwrap();
        assert_eq!(rt.ring_count.get(), 1);
        assert_eq!(rt.rings()[0], (Some(Engine::Compute), 0x102));
        assert!(!rt.has_held_lease());

        // N=2 -> 2 rings (first wakes GPU, trailing rings immediately).
        let rt = FakeDoorbellBackend::new();
        rt.submit_run(&[(Engine::Compute, 0x102); 2], None).unwrap();
        assert_eq!(rt.ring_count.get(), 2);
        assert!(!rt.has_held_lease());

        // N=4 -> 2 rings (cmd 0 rings immediately, cmds 1..2 defer, cmd 3 rings and clears lease).
        let rt = FakeDoorbellBackend::new();
        rt.submit_run(&[(Engine::Compute, 0x102); 4], None).unwrap();
        assert_eq!(rt.ring_count.get(), 2);
        assert!(rt.lease_held_during_ring.get());
        assert!(!rt.has_held_lease());

        // N=8 -> 2 rings (first + last; middle 6 commands coalesced).
        let rt = FakeDoorbellBackend::new();
        rt.submit_run(&[(Engine::Compute, 0x102); 8], None).unwrap();
        assert_eq!(rt.ring_count.get(), 2);
        assert!(rt.lease_held_during_ring.get());
        assert!(!rt.has_held_lease());

        // Engine switch resets run tracking so first command of new engine rings immediately.
        let rt = FakeDoorbellBackend::new();
        rt.submit_run(
            &[
                (Engine::Compute, 0x102),
                (Engine::Compute, 0x102),
                (Engine::Compute, 0x102),
                (Engine::Render, 0x100),
                (Engine::Render, 0x100),
                (Engine::Render, 0x100),
            ],
            None,
        )
        .unwrap();
        assert_eq!(rt.ring_count.get(), 4);
        assert_eq!(rt.rings()[0], (Some(Engine::Compute), 0x102));
        assert_eq!(rt.rings()[1], (Some(Engine::Compute), 0x102));
        assert_eq!(rt.rings()[2], (Some(Engine::Render), 0x100));
        assert_eq!(rt.rings()[3], (Some(Engine::Render), 0x100));
        assert!(!rt.has_held_lease());

        // Error unwind after a deferred middle command still flushes via Drop.
        let rt = FakeDoorbellBackend::new();
        assert_eq!(
            rt.submit_run(&[(Engine::Compute, 0x102); 4], Some(2)),
            Err(EIO)
        );
        // Cmd 0 rang immediately; cmd 1 was deferred and flushed on Drop when cmd 2 errored.
        assert_eq!(rt.ring_count.get(), 2);
        assert_eq!(rt.rings()[0], (Some(Engine::Compute), 0x102));
        assert_eq!(rt.rings()[1], (Some(Engine::Compute), 0x102));
        assert!(!rt.has_held_lease());
    }

    #[test]
    fn interleaved_engines_coalesce_independently_and_flush_in_order() {
        // Interleaved R1, C1, R2, R3, C2, R4 -> 4 rings (first + last per engine) instead of 6.
        let rt = FakeDoorbellBackend::new();
        rt.submit_run(
            &[
                (Engine::Render, 0x100),
                (Engine::Compute, 0x102),
                (Engine::Render, 0x100),
                (Engine::Render, 0x100),
                (Engine::Compute, 0x102),
                (Engine::Render, 0x100),
            ],
            None,
        )
        .unwrap();
        assert_eq!(rt.ring_count.get(), 4);
        assert_eq!(rt.rings()[0], (Some(Engine::Render), 0x100));
        assert_eq!(rt.rings()[1], (Some(Engine::Compute), 0x102));
        assert_eq!(rt.rings()[2], (Some(Engine::Compute), 0x102));
        assert_eq!(rt.rings()[3], (Some(Engine::Render), 0x100));
        assert!(rt.lease_held_during_ring.get());
        assert!(!rt.has_held_lease());

        // Strict alternation R1, C1, R2, C2, R3, C3 -> 4 rings instead of 6.
        let rt = FakeDoorbellBackend::new();
        rt.submit_run(
            &[
                (Engine::Render, 0x100),
                (Engine::Compute, 0x102),
                (Engine::Render, 0x100),
                (Engine::Compute, 0x102),
                (Engine::Render, 0x100),
                (Engine::Compute, 0x102),
            ],
            None,
        )
        .unwrap();
        assert_eq!(rt.ring_count.get(), 4);
        assert_eq!(rt.rings()[0], (Some(Engine::Render), 0x100));
        assert_eq!(rt.rings()[1], (Some(Engine::Compute), 0x102));
        assert_eq!(rt.rings()[2], (Some(Engine::Render), 0x100));
        assert_eq!(rt.rings()[3], (Some(Engine::Compute), 0x102));
        assert!(!rt.has_held_lease());

        // Error unwind while both engines hold deferred doorbells flushes both in FIFO order.
        let rt = FakeDoorbellBackend::new();
        assert_eq!(
            rt.submit_run(
                &[
                    (Engine::Render, 0x100),
                    (Engine::Compute, 0x102),
                    (Engine::Render, 0x100),
                    (Engine::Compute, 0x102),
                    (Engine::Render, 0x100),
                    (Engine::Compute, 0x102),
                ],
                Some(4),
            ),
            Err(EIO)
        );
        assert_eq!(rt.ring_count.get(), 4);
        assert_eq!(rt.rings()[0], (Some(Engine::Render), 0x100));
        assert_eq!(rt.rings()[1], (Some(Engine::Compute), 0x102));
        assert_eq!(rt.rings()[2], (Some(Engine::Render), 0x100));
        assert_eq!(rt.rings()[3], (Some(Engine::Compute), 0x102));
        assert!(!rt.has_held_lease());
    }

    #[test]
    fn mismatch_rings_older_deferred_before_newer_doorbell() {
        // Immediate ring with a mismatched pending doorbell flushes older before newer.
        let rt = FakeDoorbellBackend::new();
        {
            let mut guard = InlineDoorbellGuard::new(&rt);
            rt.publish(guard.state_mut(), Engine::Render, 0x100, true).unwrap();
            rt.publish(guard.state_mut(), Engine::Render, 0x104, false).unwrap();
            guard.flush().unwrap();
        }
        assert_eq!(rt.ring_count.get(), 2);
        assert_eq!(rt.rings()[0], (Some(Engine::Render), 0x100));
        assert_eq!(rt.rings()[1], (Some(Engine::Render), 0x104));
        assert!(!rt.has_held_lease());

        // Deferred mismatch also flushes older before recording the newer deferred doorbell.
        let rt = FakeDoorbellBackend::new();
        {
            let mut guard = InlineDoorbellGuard::new(&rt);
            rt.publish(guard.state_mut(), Engine::Compute, 0x102, true).unwrap();
            rt.publish(guard.state_mut(), Engine::Compute, 0x106, true).unwrap();
            assert_eq!(rt.ring_count.get(), 1);
            assert_eq!(rt.rings()[0], (Some(Engine::Compute), 0x102));
            assert!(rt.has_held_lease());
            guard.flush().unwrap();
        }
        assert_eq!(rt.ring_count.get(), 2);
        assert_eq!(rt.rings()[0], (Some(Engine::Compute), 0x102));
        assert_eq!(rt.rings()[1], (Some(Engine::Compute), 0x106));
        assert!(!rt.has_held_lease());
    }

    #[test]
    fn generation_change_recovery_and_crash_suppress_notify_and_release_lease() {
        let rt = FakeDoorbellBackend::new();
        {
            let mut guard = InlineDoorbellGuard::new(&rt);
            rt.publish(guard.state_mut(), Engine::Compute, 0x102, true).unwrap();
            rt.generation.set(2);
            guard.flush().unwrap();
            assert!(!rt.has_held_lease());

            rt.publish(guard.state_mut(), Engine::Render, 0x100, true).unwrap();
            rt.recovery_state.set(1);
            guard.flush().unwrap();
            assert!(!rt.has_held_lease());

            rt.recovery_state.set(0);
            rt.publish(guard.state_mut(), Engine::Compute, 0x102, true).unwrap();
            rt.crashed.set(true);
            guard.flush().unwrap();
            assert!(!rt.has_held_lease());
        }
        assert_eq!(rt.ring_count.get(), 0);
        assert!(!rt.has_held_lease());
    }

    #[test]
    fn guard_drop_flushes_once_and_surfaces_notify_error() {
        // Early exit (Drop) flushes pending doorbell once and releases its lease.
        let rt = FakeDoorbellBackend::new();
        {
            let mut guard = InlineDoorbellGuard::new(&rt);
            rt.publish(guard.state_mut(), Engine::Compute, 0x102, true).unwrap();
            assert_eq!(rt.ring_count.get(), 0);
            assert!(rt.has_held_lease());
        }
        assert_eq!(rt.ring_count.get(), 1);
        assert_eq!(rt.rings()[0], (Some(Engine::Compute), 0x102));
        assert!(!rt.has_held_lease());

        // Trailing non-notifying command (e.g. host-only render advance) flushes once, never twice.
        let rt = FakeDoorbellBackend::new();
        {
            let mut guard = InlineDoorbellGuard::new(&rt);
            rt.publish(guard.state_mut(), Engine::Render, 0x100, true).unwrap();
            guard.flush().unwrap();
            guard.flush().unwrap();
        }
        assert_eq!(rt.ring_count.get(), 1);
        assert_eq!(rt.rings()[0], (Some(Engine::Render), 0x100));
        assert!(!rt.has_held_lease());

        // Notify failure surfaces through flush() and still releases the lease.
        let rt = FakeDoorbellBackend::new();
        {
            let mut guard = InlineDoorbellGuard::new(&rt);
            rt.publish(guard.state_mut(), Engine::Render, 0x100, true).unwrap();
            rt.fail_notify.set(true);
            assert_eq!(guard.flush(), Err(EIO));
        }
        assert_eq!(rt.ring_count.get(), 0);
        assert!(!rt.has_held_lease());
    }

    #[test]
    fn unpublished_compute_error_flushes_before_closed_gate_rollback_and_latches_error() {
        // Suspend-style closed gate: C1 defers a compute doorbell (holding a
        // Gate lease), Gate closes, then C2 hits an unpublished Some(Err(_))
        // compute failure. Flushing before rollback rings C1 and releases its
        // lease so the closed gate can drain/reopen before `enter(false)`.
        let rt = FakeDoorbellBackend::new();
        {
            let mut guard = InlineDoorbellGuard::new(&rt);
            rt.publish(guard.state_mut(), Engine::Compute, 0x102, false).unwrap();
            rt.publish(guard.state_mut(), Engine::Compute, 0x102, true).unwrap();
            assert_eq!(rt.ring_count.get(), 1);
            assert!(rt.has_held_lease());
            rt.gate.close();
            assert!(!rt.gate.reopen());
            assert_eq!(rt.gate.try_enter().err(), Some(EAGAIN));
            let drained = Cell::new(false);
            rt.unpublished_compute_error_with_rollback(guard.state_mut(), || {
                assert!(rt.gate.reopen());
                drained.set(true);
            })
            .unwrap();
            assert!(drained.get());
            guard.flush().unwrap();
        }
        assert_eq!(rt.ring_count.get(), 2);
        assert_eq!(rt.rings()[0], (Some(Engine::Compute), 0x102));
        assert_eq!(rt.rings()[1], (Some(Engine::Compute), 0x102));
        assert!(!rt.has_held_lease());

        // Recovery-style closed gate (`recovery_state != 0`): flush suppresses
        // notify but still drops the held lease so rollback `enter(false)`
        // cannot self-deadlock.
        let rt = FakeDoorbellBackend::new();
        {
            let mut guard = InlineDoorbellGuard::new(&rt);
            rt.publish(guard.state_mut(), Engine::Compute, 0x102, false).unwrap();
            rt.publish(guard.state_mut(), Engine::Compute, 0x102, true).unwrap();
            rt.recovery_state.set(1);
            rt.gate.close();
            assert!(!rt.gate.reopen());
            let drained = Cell::new(false);
            rt.unpublished_compute_error_with_rollback(guard.state_mut(), || {
                assert!(rt.gate.reopen());
                drained.set(true);
            })
            .unwrap();
            assert!(drained.get());
            guard.flush().unwrap();
        }
        assert_eq!(rt.ring_count.get(), 1);
        assert!(!rt.has_held_lease());

        // Unpublished compute error + closed gate + flush failure: lease is
        // still released so rollback does not deadlock, and the flush error
        // stays latched in `InlineDoorbell` for `InlineDoorbellGuard::flush()`.
        let rt = FakeDoorbellBackend::new();
        {
            let mut guard = InlineDoorbellGuard::new(&rt);
            rt.publish(guard.state_mut(), Engine::Compute, 0x102, true).unwrap();
            rt.gate.close();
            rt.fail_notify.set(true);
            let drained = Cell::new(false);
            rt.unpublished_compute_error_with_rollback(guard.state_mut(), || {
                assert!(rt.gate.reopen());
                drained.set(true);
            })
            .unwrap();
            assert!(drained.get());
            assert!(!rt.has_held_lease());
            assert_eq!(guard.flush(), Err(EIO));
            assert_eq!(guard.flush(), Ok(()));
        }
        assert_eq!(rt.ring_count.get(), 0);
        assert!(!rt.has_held_lease());

        // Render FALLBACK internal flush (`try_render_early` -> `!inline`):
        // notify failure latches in `InlineDoorbell` and propagates through
        // `guard.flush_now()` + `guard.flush()` instead of being discarded.
        let rt = FakeDoorbellBackend::new();
        {
            let mut guard = InlineDoorbellGuard::new(&rt);
            rt.publish(guard.state_mut(), Engine::Render, 0x100, true).unwrap();
            rt.fail_notify.set(true);
            rt.flush_now_latch(guard.state_mut());
            assert!(!rt.has_held_lease());
            guard.flush_now();
            assert_eq!(guard.flush(), Err(EIO));
            assert_eq!(guard.flush(), Ok(()));
        }
        assert_eq!(rt.ring_count.get(), 0);
        assert!(!rt.has_held_lease());
    }
}

impl Backend {
    /// Logical close is independent of whether an off-lock builder has already
    /// installed a physical graph. No constructor can resurrect a closed owner.
    fn admission_open(&self) -> Result {
        if self.closed.load(Ordering::Acquire) { return Err(ECANCELED); }
        if self.context.status().get() != 0 || self.shared.crashed.load(Ordering::Acquire) {
            return Err(EIO);
        }
        if !self.context.is_current() { return Err(EFAULT); }
        Ok(())
    }
}

/// The fragment kick of the render `source` from the snapshot its pair published
/// ([`super::fence::PublishedSource`]), under the device mutex while a publisher has that pair
/// off the lock: as the lock-free compute path resolves it (`resolve_direct_sources`), the
/// reader hold is taken first and the source revalidated after it. `None` for a compute source
/// or without a live snapshot of this epoch.
pub(super) fn render_snapshot_dependency(
    source: &super::sync_input::Source,
    generation: u64,
    consumer: &super::context::Context,
) -> Result<Option<super::queue::compute::SourceDependency>> {
    let Some(published) = source.submission.published_source(generation) else {
        return Ok(None);
    };
    if !published.render {
        return Ok(None);
    }
    let share = consumer.execution_share_id();
    if share == 0 || share != published.execution_share {
        return Err(EINVAL);
    }
    let hold = super::sync_input::Hold::new(&published.readers)?;
    if source.submission.source_status()? || !source.submission.has_published_epoch(generation) {
        return Ok(None);
    }
    Ok(Some((
        published.published,
        published.dependency,
        published.stamp_va,
        u32::from(published.dependency.qid()),
        hold,
        true,
    )))
}
