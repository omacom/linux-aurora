// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! Device ownership of retained render pairs and their shared free-list leases.
//! The device mutex protects identities and publication. A preparation gate
//! lease permits graph construction outside that mutex without session teardown.

mod exit;
mod dependencies;
mod direct;
mod grow;
pub(super) mod observe;
mod pools;
mod prepare;
mod recovery;
mod replay;
mod settle;
mod submit;
pub(super) mod teardown;

pub(super) use submit::FALLBACK;
use super::{DeferredBatch, Registry};
use crate::g17::{context::Context, fw::queue::DataMaster, job::Packet, kick, queue::render::Pair};
use crate::hw::t8140::queues::RENDER_SLOTS;
use kernel::{prelude::*, sync::Arc};

#[derive(Copy, Clone)]
struct Config {
    clusters: u32,
    deflake: crate::g17::fw::render::Deflake,
    descriptor_flags: [u32; 2],
}

#[derive(Copy, Clone)]
struct Reservation {
    slot: u8,
    ids: [kick::Id; 2],
    owner: u64,
    buffer: (u8, u64),
}

struct Entry {
    reservation: Reservation,
    pair: Option<KBox<Pair>>,
    parked: Option<crate::g17::queue::render::parked::ParkedPair>,
    preparing: Option<Arc<Packet>>,
    context: Option<Arc<Context>>,
    pool: Option<Arc<crate::g17::freelist::RenderPool>>,
    pending_owner: Option<u64>,
    pending_owner_closed: bool,
    borrowed_active: bool,
    borrowed_dependencies: Option<crate::g17::queue::render::Dependencies>,
    dependencies_scratch: Option<crate::g17::queue::render::Dependencies>,
    /// Owner and oldest parked sequence of a borrowed pair, if any.
    borrowed_replay: Option<(u64, u64)>,
    /// `Pair::switch_in_flight` of a borrowed pair. A borrowed pair publishes
    /// nothing, so the snapshot can only be stale towards an older switch.
    borrowed_switch: Option<u64>,
    event_masks: [u64; 2],
    /// Monotonic timestamp (ns) when the fragment QID (`ids[1]`) was last latched into
    /// `event_masks`; zero when no fragment completion is pending.
    event_noted_ns: u64,
    /// A completion event for this pair arrived while it was borrowed. Event
    /// passes skip borrowed pairs, so the returning borrower requests another.
    missed_event: bool,
    closed: bool,
    pending_error: Option<(Arc<crate::g17::status::VmStatus>, Error)>,
    pending_timeout: bool,
    constructing: bool,
    growing: bool,
    published: bool,
}

impl Entry {
    fn snapshot_dependencies(&mut self) {
        let Some(pair) = self.pair.as_ref() else {
            return;
        };
        let Some(mut deps) = self
            .dependencies_scratch
            .take()
            .or_else(|| self.borrowed_dependencies.take())
        else {
            return;
        };
        pair.snapshot_dependencies_into(&mut deps);
        self.borrowed_dependencies = Some(deps);
    }

    fn clear_dependencies(&mut self) {
        if let Some(mut deps) = self.borrowed_dependencies.take() {
            deps.clear();
            self.dependencies_scratch = Some(deps);
        }
    }
}

/// Unpublished objects removed together, then destroyed outside the device lock.
pub(super) struct UnusedRenderSpare {
    _entry: Option<Entry>,
    _binding: Option<crate::g17::queue::render::RetiredBinding>,
}

pub(super) struct RenderState {
    config: Config,
    entries: KVec<Option<Entry>>,
    /// Bit `slot` is set while `entries[slot]` is `Some(_)`.
    populated_mask: u64,
    pools: pools::Pools,
    grow: grow::Grow,
    retired: KVec<crate::g17::queue::render::RetiredBinding>,
    /// Graphs of released contexts the firmware may still walk (see `detach_context`): kept
    /// until the firmware stops, when this state is dropped.
    kept_graphs: KVec<crate::g17::queue::render::RetiredBinding>,
    /// Killed guilty pairs whose rings the firmware never consumed (see `detach_context`):
    /// kept, with their slots out of service, until the firmware stops.
    kept_pairs: KVec<crate::g17::queue::render::parked::ParkedPair>,
    next_pm_generation: u64,
    /// Per slot: since when its render pool has been idle (0: not idle), and the pool's epoch
    /// and the published ordinals of the pairs sharing it then
    /// ([`Registry::vacate_idle_render_pools`]).
    pool_idle: [(u64, u64, u64); RENDER_SLOTS],
}

impl RenderState {
    pub(super) fn new(
        clusters: u32,
        deflake: crate::g17::fw::render::Deflake,
        descriptor_flags: [u32; 2],
    ) -> Result<Self> {
        if clusters == 0 {
            return Err(EINVAL);
        }
        let mut entries = KVec::with_capacity(RENDER_SLOTS, GFP_KERNEL)?;
        for _ in 0..RENDER_SLOTS {
            entries.push(None, GFP_KERNEL)?;
        }
        Ok(Self {
            config: Config {
                clusters,
                deflake,
                descriptor_flags,
            },
            entries,
            populated_mask: 0,
            pools: pools::Pools::new()?,
            grow: grow::Grow::new()?,
            retired: KVec::with_capacity(128, GFP_KERNEL)?,
            kept_graphs: KVec::new(),
            kept_pairs: KVec::new(),
            next_pm_generation: 1,
            pool_idle: [(0, 0, 0); RENDER_SLOTS],
        })
    }

    fn reserve_pm_generation(&mut self) -> Result<u64> {
        let generation = self.next_pm_generation;
        self.next_pm_generation = generation.checked_add(1).ok_or(EOVERFLOW)?;
        Ok(generation)
    }

    fn collect_retired(&mut self, slot: usize) -> Result {
        loop {
            if self.retired.len() == self.retired.capacity() {
                return Ok(());
            }
            let retired = self.entries[slot]
                .as_mut()
                .and_then(|entry| entry.pair.as_mut())
                .and_then(|pair| pair.take_retired_binding());
            let Some(retired) = retired else {
                return Ok(());
            };
            self.retired
                .push_within_capacity(retired)
                .map_err(|_| EIO)?;
        }
    }

    fn insert_entry(&mut self, slot: usize, entry: Entry) {
        self.entries[slot] = Some(entry);
        self.populated_mask |= 1u64 << slot;
    }

    fn take_entry(&mut self, slot: usize) -> Option<Entry> {
        self.populated_mask &= !(1u64 << slot);
        self.entries[slot].take()
    }

    pub(super) fn populated_in(&self, start: usize, end: usize) -> u64 {
        let end = end.min(self.entries.len());
        if start >= end {
            return 0;
        }
        let low = !0u64 << start;
        let high = if end >= 64 { !0u64 } else { (1u64 << end) - 1 };
        self.populated_mask & low & high
    }

    fn entry(&self, slot: u8) -> Result<&Entry> {
        self.entries
            .get(usize::from(slot))
            .and_then(Option::as_ref)
            .ok_or(EIO)
    }

    fn entry_mut(&mut self, slot: u8) -> Result<&mut Entry> {
        self.entries
            .get_mut(usize::from(slot))
            .and_then(Option::as_mut)
            .ok_or(EIO)
    }

    /// Whether a completion event arrived while the pair in `slot` was
    /// borrowed; clears the record. The returned pair is installed again, so
    /// the next event pass observes it.
    fn take_missed_event(&mut self, slot: u8) -> bool {
        self.entry_mut(slot)
            .is_ok_and(|entry| core::mem::take(&mut entry.missed_event))
    }

    fn reserved(&mut self, reservation: Reservation) -> Result<&mut Entry> {
        let entry = self.entry_mut(reservation.slot)?;
        if entry.reservation.ids != reservation.ids
            || entry.reservation.owner != reservation.owner
            || entry.reservation.buffer != reservation.buffer
            || entry.pair.is_some()
            || entry.preparing.is_some()
            || entry.context.is_some()
            || !entry.constructing
        {
            return Err(EIO);
        }
        Ok(entry)
    }

    /// Keep metadata while graph preparation owns the pair outside the mutex.
    /// Completion scans skip it; cancellation is recorded and applied on return.
    fn take_pair(&mut self, slot: u8, owner: u64, packet: &Arc<Packet>) -> Result<KBox<Pair>> {
        let entry = self.entry_mut(slot)?;
        if entry.closed
            || entry.reservation.owner != owner
            || entry.preparing.is_some()
            || entry.pending_error.is_some()
            || entry.pending_timeout
        {
            return Err(EBUSY);
        }
        let pair = entry.pair.as_ref().ok_or(EIO)?;
        if !pair.matches(owner, &packet.context)? {
            return Err(EIO);
        }
        // Refuse to loan a pair with parked replay work so its parked frontier
        // stays resident and ordered ahead of any new preparation on it.
        if pair.replay_front().is_some() {
            return Err(EBUSY);
        }
        entry.borrowed_active = pair.published_in_flight();
        entry.borrowed_replay = pair.replay_frontier();
        entry.borrowed_switch = pair.switch_in_flight();
        entry.preparing = Some(packet.clone());
        entry.snapshot_dependencies();
        entry.pair.take().ok_or(EIO)
    }

    /// Validate before taking the owner from the caller. Even rejected returns
    /// keep their backing alive until the caller resolves the reservation.
    fn return_pair(&mut self, slot: u8, pair: &mut Option<KBox<Pair>>) -> Result {
        let returning = pair.as_ref().ok_or(EINVAL)?;
        let entry = self.entry_mut(slot)?;
        if entry.pair.is_some()
            || entry.preparing.is_none()
            || returning.slot() != slot
            || returning.qids() != entry.reservation.ids.map(kick::Id::qid)
            || returning.owner() != Some(entry.reservation.owner)
        {
            return Err(EIO);
        }
        entry.pair = pair.take();
        entry.clear_dependencies();
        entry.borrowed_replay = None;
        entry.borrowed_switch = None;
        entry.preparing = None;
        Ok(())
    }

    fn save_detaching_pool(&self, init: &crate::g17::initdata::InitData, slot: u8) -> Result {
        let pool = self.entry(slot)?.pool.as_ref().ok_or(EIO)?;
        let shared = self.entries.iter().enumerate().any(|(index, entry)| {
            index != usize::from(slot)
                && entry.as_ref().is_some_and(|entry| {
                    entry.pool.as_ref().is_some_and(|other| {
                        other.id() == pool.id() && other.control_va() == pool.control_va()
                    })
                })
        });
        if !shared {
            self.pools.save(init, pool)?;
        }
        Ok(())
    }
}

/// A render pool whose owner published nothing for this long gives its USC backing back
/// (98 MiB on a 32-core T6041) until its next render re-arms it. Long enough that a client
/// redrawing every few seconds (a clock, a cursor blink) keeps its pool.
const RENDER_POOL_IDLE_NS: u64 = 30_000_000_000;

impl Registry {
    /// Whether at least one unused render entry holds unpublished QIDs that
    /// [`Self::reclaim_unused_render_spare`] can cancel for compute.
    pub(super) fn has_cancelable_render_spare(&self) -> Result<bool> {
        for slot in 1..RENDER_SLOTS {
            let Some(entry) = self.render.entries[slot].as_ref() else {
                continue;
            };
            if entry.constructing
                || entry.preparing.is_some()
                || entry.growing
                || entry.pending_error.is_some()
                || entry.pending_timeout
            {
                continue;
            }
            if !entry
                .reservation
                .ids
                .iter()
                .all(|id| self.qids.can_cancel_unpublished(*id))
            {
                continue;
            }
            let expected = if let Some(pair) = entry.pair.as_ref() {
                if pair.can_yield_unused()? {
                    Some(entry.reservation.owner)
                } else {
                    continue;
                }
            } else if entry.context.is_none() {
                None
            } else {
                continue;
            };
            if self
                .admission
                .can_reassign_unused_spare(slot as u8, expected, None)
            {
                return Ok(true);
            }
        }
        Ok(false)
    }

    /// Yield unused warming or idle drained published siblings when admission
    /// has run out of physical slots. Compute only cancels unpublished
    /// identities; render can also detach an idle drained published sibling so
    /// a new owner reuses its installed QIDs via `bind_owner()`. The caller
    /// destroys returned backing after dropping the device lock.
    pub(super) fn reclaim_unused_render_spare(
        &mut self,
        owner: Option<u64>,
        require_ids: bool,
    ) -> Result<Option<UnusedRenderSpare>> {
        if owner.is_some_and(|owner| owner == 0 || self.admission.owns_live_slot(owner)) {
            return Ok(None);
        }
        // Prefer an empty reservation or an already parked channel, then a
        // reusable or warmed unpublished pair, then an idle drained published
        // sibling (render only), preferring non-wide siblings before wide ones.
        for pass in 0..4u8 {
            if pass >= 2 && owner.is_none() {
                break;
            }
            let with_backing = pass != 0;
            for slot in 1..RENDER_SLOTS {
                if pass == 2 && self.admission.is_wide(slot as u8) {
                    continue;
                }
                if with_backing
                    && self.render.entries[slot].as_ref().is_some_and(|entry| {
                        entry.pair.is_some()
                            && !entry.constructing
                            && entry.preparing.is_none()
                            && !entry.growing
                            && entry.pending_error.is_none()
                            && !entry.pending_timeout
                    })
                {
                    self.render.collect_retired(slot)?;
                }
                let mut warm = false;
                let mut detach = false;
                let expected = if let Some(entry) = self.render.entries[slot].as_ref() {
                    if entry.constructing
                        || entry.preparing.is_some()
                        || entry.growing
                        || entry.pending_error.is_some()
                        || entry.pending_timeout
                    {
                        continue;
                    }
                    // Compute can gain identities only from physical channels
                    // that never entered command publication. Render can reuse
                    // a retained render identity without changing its lifetime.
                    if owner.is_none()
                        && !entry
                            .reservation
                            .ids
                            .iter()
                            .all(|id| self.qids.can_cancel_unpublished(*id))
                    {
                        continue;
                    }
                    if let Some(pair) = entry.pair.as_ref() {
                        if !with_backing {
                            continue;
                        }
                        if pass == 1 {
                            if owner.is_some() && pair.reusable()? {
                                None
                            } else if pair.can_yield_unused()? {
                                warm = true;
                                Some(entry.reservation.owner)
                            } else {
                                continue;
                            }
                        } else if pair.detachable()? && !self.teardown.releasing(pair.context()) {
                            detach = true;
                            Some(entry.reservation.owner)
                        } else {
                            continue;
                        }
                    } else {
                        if with_backing || entry.context.is_some() {
                            continue;
                        }
                        None
                    }
                } else {
                    if with_backing || require_ids || owner.is_none() {
                        continue;
                    }
                    None
                };
                let claimed = if detach {
                    self.admission
                        .release_unused_sibling(slot as u8, expected, true)
                } else {
                    self.admission
                        .reassign_unused_spare(slot as u8, expected, owner)
                };
                if !claimed {
                    continue;
                }
                if owner.is_none() {
                    let entry = self.render.take_entry(slot);
                    if let Some(entry) = entry.as_ref() {
                        for id in entry.reservation.ids {
                            self.qids.cancel_unpublished(id)?;
                        }
                        if let Some(pair) = entry.pair.as_ref() {
                            self.buffers.unreserve_owner(pair.buffer_id())?;
                        }
                        self.note_build_room();
                    }
                    return Ok(Some(UnusedRenderSpare {
                        _entry: entry,
                        _binding: None,
                    }));
                }
                let mut binding = None;
                if warm {
                    let entry = self.render.entries[slot].as_mut().ok_or(EIO)?;
                    let mut pair = entry.pair.take().ok_or(EIO)?;
                    self.buffers.unreserve_owner(pair.buffer_id())?;
                    pair.release_owner();
                    let (parked, retired) = KBox::into_inner(pair).park();
                    entry.parked = Some(parked);
                    entry.context = None;
                    entry.pool = None;
                    binding = Some(retired);
                } else if detach {
                    let entry = self.render.entries[slot].as_mut().ok_or(EIO)?;
                    entry.pair.as_mut().ok_or(EIO)?.release_owner();
                    self.hold_render_slot(slot);
                }
                return Ok(Some(UnusedRenderSpare {
                    _entry: None,
                    _binding: binding,
                }));
            }
        }
        Ok(None)
    }

    /// Slots whose live-sibling claim can be dropped under admission's lock
    /// without modifying `render.entries` or dropping backing off-lock:
    /// `(reclaimable_mask, installed_mask)`.
    pub(super) fn reclaimable_render_slots(&self) -> Result<(u64, u64)> {
        let mut reclaimable = 0u64;
        let mut installed = 0u64;
        for slot in 1..RENDER_SLOTS {
            let bit = 1u64 << slot;
            let Some(entry) = self.render.entries[slot].as_ref() else {
                reclaimable |= bit;
                continue;
            };
            if entry.constructing
                || entry.preparing.is_some()
                || entry.growing
                || entry.pending_error.is_some()
                || entry.pending_timeout
            {
                continue;
            }
            if let Some(pair) = entry.pair.as_ref() {
                if pair.reusable()? {
                    reclaimable |= bit;
                    installed |= bit;
                }
            } else if entry.parked.is_some() && entry.context.is_none() {
                reclaimable |= bit;
                installed |= bit;
            }
        }
        Ok((reclaimable, installed))
    }

    /// Reclaim one idle live sibling (unbuilt, parked, reusable, warmed
    /// unpublished, or idle drained published) so a new logical queue can take
    /// its first pair. Published siblings keep their installed QIDs and detach
    /// only that slot's owner so the next queue reuses them via `bind_owner()`.
    /// The caller destroys any returned backing after dropping the device lock.
    pub(super) fn reclaim_unused_render_sibling(&mut self) -> Result<Option<UnusedRenderSpare>> {
        for pass in 0..4u8 {
            let with_backing = pass != 0;
            for slot in 1..RENDER_SLOTS {
                if pass == 2 && self.admission.is_wide(slot as u8) {
                    continue;
                }
                if with_backing
                    && self.render.entries[slot].as_ref().is_some_and(|entry| {
                        entry.pair.is_some()
                            && !entry.constructing
                            && entry.preparing.is_none()
                            && !entry.growing
                            && entry.pending_error.is_none()
                            && !entry.pending_timeout
                    })
                {
                    self.render.collect_retired(slot)?;
                }
                let mut warm = false;
                let mut detach = false;
                let mut keep_installed = false;
                let expected = if let Some(entry) = self.render.entries[slot].as_ref() {
                    if entry.constructing
                        || entry.preparing.is_some()
                        || entry.growing
                        || entry.pending_error.is_some()
                        || entry.pending_timeout
                    {
                        continue;
                    }
                    let cancelable = entry
                        .reservation
                        .ids
                        .iter()
                        .all(|id| self.qids.can_cancel_unpublished(*id));
                    keep_installed = !cancelable;
                    if let Some(pair) = entry.pair.as_ref() {
                        if !with_backing {
                            continue;
                        }
                        if pass == 1 {
                            if pair.reusable()? {
                                None
                            } else if pair.can_yield_unused()? {
                                warm = true;
                                Some(entry.reservation.owner)
                            } else {
                                continue;
                            }
                        } else if pair.detachable()? && !self.teardown.releasing(pair.context()) {
                            detach = true;
                            keep_installed = true;
                            Some(entry.reservation.owner)
                        } else {
                            continue;
                        }
                    } else {
                        if with_backing || entry.context.is_some() {
                            continue;
                        }
                        None
                    }
                } else {
                    if with_backing {
                        continue;
                    }
                    None
                };
                if !self
                    .admission
                    .release_unused_sibling(slot as u8, expected, keep_installed)
                {
                    continue;
                }
                if !keep_installed {
                    let entry = self.render.take_entry(slot);
                    if let Some(entry) = entry.as_ref() {
                        for id in entry.reservation.ids {
                            self.qids.cancel_unpublished(id)?;
                        }
                        if let Some(pair) = entry.pair.as_ref() {
                            self.buffers.unreserve_owner(pair.buffer_id())?;
                        }
                        self.note_build_room();
                    }
                    return Ok(Some(UnusedRenderSpare {
                        _entry: entry,
                        _binding: None,
                    }));
                }
                let mut binding = None;
                if warm {
                    let entry = self.render.entries[slot].as_mut().ok_or(EIO)?;
                    let mut pair = entry.pair.take().ok_or(EIO)?;
                    self.buffers.unreserve_owner(pair.buffer_id())?;
                    pair.release_owner();
                    let (parked, retired) = KBox::into_inner(pair).park();
                    entry.parked = Some(parked);
                    entry.context = None;
                    entry.pool = None;
                    binding = Some(retired);
                } else if detach {
                    let entry = self.render.entries[slot].as_mut().ok_or(EIO)?;
                    entry.pair.as_mut().ok_or(EIO)?.release_owner();
                    self.hold_render_slot(slot);
                }
                return Ok(Some(UnusedRenderSpare {
                    _entry: None,
                    _binding: binding,
                }));
            }
        }
        Ok(None)
    }

    /// The installed pair in `slot` belongs to `owner` and its context, is
    /// neither borrowed nor settling a failure, and its pool has backing: the
    /// state in which building the pair would do nothing.
    pub(super) fn render_ready(&self, slot: u8, owner: u64, context: &Arc<Context>) -> Result<bool> {
        let Ok(entry) = self.render.entry(slot) else {
            return Ok(false);
        };
        if entry.pending_error.is_some()
            || entry.pending_timeout
            || entry.constructing
            || entry.preparing.is_some()
            || entry.growing
            || entry.parked.is_some()
        {
            return Ok(false);
        }
        let Some(pair) = entry.pair.as_ref() else {
            return Ok(false);
        };
        Ok(pair.matches(owner, context)? && !pair.pool().vacant())
    }

    fn has_render_ids(&self, owner: u64) -> bool {
        self.render
            .entries
            .iter()
            .enumerate()
            .any(|(slot, entry)| entry.is_some() && self.admission.owns_slot(owner, slot))
    }

    /// Tell admission whether another render pair can still be built.
    pub(super) fn note_build_room(&self) {
        self.admission.note_build_room(
            self.qids.render_pair_fits(),
            self.qids.render_pair_capacity(),
        );
    }

    #[cfg(CONFIG_KUNIT = "y")]
    pub(super) fn publish_render_ids(&mut self, slot: u8) -> Result {
        let ids = self.render.entry(slot)?.reservation.ids;
        for id in ids {
            self.qids.publish(id)?;
        }
        self.admission.note_published(slot);
        Ok(())
    }

    pub(super) fn ensure_render_ids(&mut self, slot: u8, owner: u64) -> Result {
        if owner == 0 || slot == 0 || usize::from(slot) >= RENDER_SLOTS {
            return Err(EINVAL);
        }
        if self.render.entries[usize::from(slot)].is_some() {
            return Ok(());
        }
        let built = self.build_render_ids(slot, owner);
        self.note_build_room();
        built
    }

    fn build_render_ids(&mut self, slot: u8, owner: u64) -> Result {
        {
            let dependencies_scratch = crate::g17::queue::render::Dependencies::new()?;
            let identity = self.identities.reserve(2)?.start;
            let tiling = self.qids.reserve(identity, DataMaster::Tiling, None)?;
            let fragment = match self.qids.reserve(identity + 1, DataMaster::Fragment, None) {
                Ok(id) => id,
                Err(error) => {
                    self.qids.cancel_unpublished(tiling)?;
                    return Err(error);
                }
            };
            self.render.insert_entry(usize::from(slot), Entry {
                reservation: Reservation {
                    slot,
                    ids: [tiling, fragment],
                    owner,
                    buffer: (0, 0),
                },
                pair: None,
                parked: None,
                preparing: None,
                context: None,
                pool: None,
                pending_owner: None,
                pending_owner_closed: false,
                borrowed_active: false,
                borrowed_dependencies: None,
                dependencies_scratch: Some(dependencies_scratch),
                borrowed_replay: None,
                borrowed_switch: None,
                event_masks: [0; 2],
                event_noted_ns: 0,
                missed_event: false,
                closed: false,
                pending_error: None,
                pending_timeout: false,
                constructing: false,
                growing: false,
                published: false,
            });
        }
        Ok(())
    }

    /// Only an optional sibling's unpublished QID-capacity refusal is soft.
    /// ensure_render_ids cancels a first ID if the second cannot be reserved;
    /// validation, identity overflow, and cancellation errors still propagate.
    fn prepare_render_ids(&mut self, slot: u8, owner: u64, optional: bool) -> Result<bool> {
        // A full queue table refuses a sibling without scanning it on every preparation.
        if optional
            && self.render.entries.get(usize::from(slot)).is_some_and(Option::is_none)
            && !self.qids.render_pair_fits()
        {
            return Ok(false);
        }
        match self.ensure_render_ids(slot, owner) {
            Ok(()) => Ok(true),
            Err(error) if optional && error == ENOSPC => Ok(false),
            Err(error) => Err(error),
        }
    }

    fn reserve_render(&mut self, slot: u8, owner: u64) -> Result<Reservation> {
        self.ensure_render_ids(slot, owner)?;
        let entry = self.render.entry(slot)?;
        if entry.constructing
            || entry.pair.is_some()
            || entry.parked.is_some()
            || entry.preparing.is_some()
            || entry.growing
        {
            return Err(EBUSY);
        }
        // Construction keeps identities reserved. Publication pins them at the
        // first firmware-visible command, so unused warming can still yield.
        let buffer = self.buffers.allocate_render()?;
        let entry = self.render.entry_mut(slot)?;
        entry.reservation.owner = owner;
        entry.reservation.buffer = buffer;
        entry.constructing = true;
        entry.closed = false;
        Ok(entry.reservation)
    }

    fn install_render(
        &mut self,
        reservation: Reservation,
        pair: &mut Option<KBox<Pair>>,
    ) -> Result {
        let built = pair.as_ref().ok_or(EINVAL)?;
        if built.slot() != reservation.slot
            || built.qids() != reservation.ids.map(kick::Id::qid)
            || built.owner() != Some(reservation.owner)
            || built.buffer_id() != reservation.buffer.0
        {
            return Err(EIO);
        }
        if self.render.reserved(reservation)?.closed {
            return Err(ECANCELED);
        }
        // Construction holds one PB reference; retain the owner independently
        // and return that reference before the first command acquires its own.
        self.buffers.reserve_owner(reservation.buffer.0)?;
        self.buffers.release(reservation.buffer.0)?;
        let entry = self.render.reserved(reservation)?;
        entry.context = Some(built.context().clone());
        entry.pool = Some(built.pool().clone());
        entry.pair = pair.take();
        entry.constructing = false;
        Ok(())
    }

    /// Drop the rejected graph outside the device mutex before returning its
    /// temporary PB reference. The physical queue identities remain reserved.
    fn cancel_render_reservation(&mut self, reservation: Reservation) -> Result {
        self.render.reserved(reservation)?;
        self.buffers.release(reservation.buffer.0)?;
        self.render.entry_mut(reservation.slot)?.constructing = false;
        Ok(())
    }

    pub(super) fn fail_render_vm(
        &mut self,
        status: &Arc<crate::g17::status::VmStatus>,
        error: Error,
        deferred: &mut DeferredBatch,
    ) -> Result {
        for (slot, entry) in self.render.entries.iter_mut().enumerate() {
            let Some(entry) = entry.as_mut() else {
                continue;
            };
            if !entry
                .context
                .as_ref()
                .is_some_and(|context| Arc::ptr_eq(context.status(), status))
            {
                continue;
            }
            if let Some(pair) = entry.pair.as_mut() {
                pair.quarantine(error, &mut |event| deferred.push(event))?;
                // An idle pair has no lease to carry the quarantine into admission.
                self.admission.set_held(slot, render_hold(&self.teardown, pair));
            } else if entry.preparing.is_some() || entry.growing {
                entry.pending_error = Some((status.clone(), error));
            }
        }
        Ok(())
    }

    /// Under the device mutex: sets the admission hold of `slot` from its entry
    /// ([`render_hold`]). A pair lent out keeps its bit until it is put back, which calls this
    /// again, but is held at once if the release of its context is armed meanwhile (its owner
    /// closed during a growth, which takes no lease). A slot without an installed pair (none
    /// yet, parked, or no entry) is not held.
    pub(super) fn hold_render_slot(&self, slot: usize) {
        if let Some(held) = self.render_slot_held(slot) {
            self.admission.set_held(slot, held);
        }
    }

    /// [`Self::hold_render_slot`] for every slot: where a scheduler release is armed (an owner
    /// closes or a rebind displaces a context), where consumed releases park their pairs, and
    /// on each housekeeping pass.
    pub(super) fn sync_render_holds(&self) {
        let (mut slots, mut held) = (0u64, 0u64);
        for slot in 1..RENDER_SLOTS {
            if let Some(hold) = self.render_slot_held(slot) {
                slots |= 1u64 << slot;
                held |= u64::from(hold) << slot;
            }
        }
        self.admission.sync_held(slots, held);
    }

    /// The hold of `slot`, or None to keep it while its pair is lent out.
    fn render_slot_held(&self, slot: usize) -> Option<bool> {
        let Some(entry) = self.render.entries.get(slot).and_then(Option::as_ref) else {
            return Some(false);
        };
        match entry.pair.as_ref() {
            Some(pair) => Some(render_hold(&self.teardown, pair)),
            None if entry.preparing.is_some() || entry.growing => entry
                .context
                .as_ref()
                .is_some_and(|context| self.teardown.releasing(context))
                .then_some(true),
            None => Some(false),
        }
    }
}

/// Whether admission gives the slot of `pair` to no owner but its own open one
/// ([`crate::g17::queue::admission::Pool::set_held`]). Another owner can bind the pair only
/// when it keeps no work nobody else can bind past ([`Pair::unreusable_work`]) and the scheduler
/// release of the context it is bound to is not pending: from its owner's close until the
/// firmware consumed that release and the teardown parked the pair, `build_render_pair` and
/// `rebind_pair` refuse every other owner (`teardown::Pending::releasing`). A closed context
/// waiting for its compute, its pools or its kill stays there for as long, and every client
/// given such a slot waited out its publication bound and lost its device.
fn render_hold(teardown: &crate::g17::teardown::Pending, pair: &Pair) -> bool {
    pair.unreusable_work() || teardown.releasing(pair.context())
}

struct Host<'a> {
    firmware: &'a mut crate::g17::Firmware,
    registration_powered: bool,
    /// An M5 pair's installation, submitted with its first outer publication.
    m5_registration: Option<crate::g17::fw::m5::queue::HardwareSubmission>,
    /// M5: the shared ring's room check of this publication, by priority. Its consumers stay
    /// conservative for the whole hold (the firmware only advances them); its producer
    /// serves the first pair written to the ring only.
    outer_cursors: Option<(u8, [u32; 3])>,
    outer_producer_used: bool,
}
impl Host<'_> {
    /// The room check's cursors for the first pair this publication writes to the ring.
    fn room_cursors(&mut self, priority: u8) -> Option<[u32; 3]> {
        if core::mem::replace(&mut self.outer_producer_used, true) {
            return None;
        }
        self.outer_cursors
            .filter(|&(checked, _)| checked == priority)
            .map(|(_, cursors)| cursors)
    }

    /// The room check's consumers with the producer read now: a retained pair revalidates the
    /// producer it was prepared against.
    fn retained_cursors(&mut self, priority: u8) -> Result<Option<[u32; 3]>> {
        self.outer_producer_used = true;
        let Some((checked, [consumer, consumer_b, _])) = self.outer_cursors else {
            return Ok(None);
        };
        if checked != priority {
            return Ok(None);
        }
        Ok(Some([consumer, consumer_b, self.firmware.init.work_producer(priority)?]))
    }

    fn release_registration(&mut self) {
        if !self.registration_powered && !self.firmware.registration_power_release_pending {
            return;
        }
        if let Err(error) = self.firmware.release_registration_power() {
            dev_warn!(
                self.firmware.primary.state.shared.dev.as_ref(),
                "Could not restore render idle policy: {:?}\n",
                error
            );
        } else {
            self.registration_powered = false;
        }
    }
}
/// Encodes the G17 render mailbox doorbell (0x83, priority in bits 3:2, pipe in bits 1:0).
///
/// Firmware queue contract across both locked and direct render publishers:
/// - Non-M5 G17 submits render pairs to the dedicated tiling/fragment rings and rings pipe 0.
/// - M5 Pro/Max/Ultra (!J813_FORMS) submits render pairs into the shared compute work ring paired
///   with host-port gating writes and submission-history accounting, and rings pipe 2.
/// - J813 (J813_FORMS, common 26A428 firmware) uses the mailbox-only G17P queue forms (no
///   host-port or KSM register writes) and rings pipe 0.
fn render_doorbell_message(m5: bool, priority: u8) -> u64 {
    let pipe = if m5 && !crate::g17::J813_FORMS.load(core::sync::atomic::Ordering::Relaxed) {
        2
    } else {
        0
    };
    (0x83 << crate::g17::MSG_TYPE_SHIFT) | u64::from(priority) << 2 | pipe
}

impl crate::g17::queue::render::Host for Host<'_> {
    fn generation(&self) -> u64 {
        self.firmware.recovery.generation()
    }
    fn with_render_lock(&self, f: impl FnOnce()) {
        let _render = self.firmware.port.render_lock();
        f();
    }
    fn epoch(&self) -> Result<(u64, u32)> {
        Ok((
            self.firmware.recovery.generation(),
            crate::g17::recovery::Memory::recovery_state(&self.firmware.init)?,
        ))
    }
    fn stamps(&self, qids: [u8; 2]) -> Result<[u32; 2]> {
        use core::sync::atomic::Ordering;
        let stamps = [
            self.firmware.init.stamp(qids[0])?.load(Ordering::Relaxed),
            self.firmware.init.stamp(qids[1])?.load(Ordering::Relaxed),
        ];
        core::sync::atomic::fence(Ordering::Acquire);
        Ok(stamps)
    }
    fn qos_publish_pair(
        &mut self,
        owners: [crate::g17::qos::Owner; 2],
        scheduler: u64,
        policy: crate::g17::fw::queue::Policy,
    ) -> Result<[crate::g17::qos::Publication; 2]> {
        self.firmware.port.qos_publish_pair(owners, scheduler, policy)
    }
    fn qos_cancel(&mut self, publication: crate::g17::qos::Publication) -> Result {
        self.firmware.port.qos_cancel(publication)
    }
    /// Idle descent is held for the whole first install. A point-in-time power
    /// check let the firmware gate the cores between the host's configuration
    /// writes while several clients installed their first pairs at once.
    /// M5's host command port installs and kicks the pair in one transaction:
    /// its registration is retained until the outer publication, without the
    /// core-power hold.
    fn install_pair(&mut self, registration: &crate::g17::queue::render::Registration) -> Result {
        use crate::g17::fw::variant::QueueRegistration;
        let registration = match registration {
            crate::g17::queue::render::Registration::M5(submission) => {
                self.m5_registration = Some(*submission);
                return Ok(());
            }
            crate::g17::queue::render::Registration::Neo(registration) => registration,
        };
        match self.firmware.variant.registration {
            QueueRegistration::Firmware => return Ok(()),
            QueueRegistration::Mailbox => {
                self.firmware.port.register_queues(registration.queues())?;
                return Ok(());
            }
            QueueRegistration::PoweredRenderPairs => {}
        }
        if !self.registration_powered {
            self.firmware.acquire_registration_power()?;
            self.registration_powered = true;
        }
        for _ in 0..3 {
            if self
                .firmware
                .bridge
                .regs
                .install_render_pair(registration)?
            {
                return Ok(());
            }
        }
        Err(EAGAIN)
    }
    fn publish_qid(&mut self, id: kick::Id) -> Result {
        self.firmware.queues.qids.publish(id)
    }
    fn next_publication(&mut self) -> Result<u64> {
        Ok(self.firmware.port.next_publication())
    }
    fn publish_outer_pair(
        &mut self,
        priority: u8,
        fragment: &crate::g17::fw::channels::WorkSlot,
        tiling: &crate::g17::fw::channels::WorkSlot,
        commit: impl FnOnce() -> Result,
        late_tiling: impl FnOnce(),
    ) -> Result<[u32; 2]> {
        if self.firmware.init.is_m5() {
            let submission = match self.m5_registration.take() {
                Some(submission) => submission,
                None => crate::g17::fw::m5::queue::HardwareSubmission::advance_pair(
                    fragment.qid,
                    tiling.qid,
                )?,
            };
            let cursors = self.room_cursors(priority);
            return self.firmware.submit_m5_render_pair(
                priority,
                &[copy_slot(fragment), copy_slot(tiling)],
                &submission,
                commit,
                late_tiling,
                true,
                cursors,
            );
        }
        self.firmware
            .init
            .publish_work_pair(priority, fragment, tiling, true, commit, late_tiling)
    }
    fn advance_host_only_pair(
        &mut self,
        priority: u8,
        fragment: &crate::g17::fw::channels::WorkSlot,
        tiling: &crate::g17::fw::channels::WorkSlot,
        previous_published: u64,
        commit: impl FnOnce() -> Result,
    ) -> Result<Option<[u32; 2]>> {
        if !self.firmware.init.is_m5() || self.m5_registration.is_some() {
            return Err(EINVAL);
        }
        let cursors = self.room_cursors(priority);
        self.firmware.advance_m5_render_pair(
            priority,
            &[copy_slot(fragment), copy_slot(tiling)],
            previous_published,
            commit,
            cursors,
        )
    }
    fn publish_configuration_pair(
        &mut self,
        priority: u8,
        fragment: &crate::g17::fw::channels::WorkSlot,
        tiling: &crate::g17::fw::channels::WorkSlot,
        prepare: impl FnOnce(),
    ) -> Result {
        let cursors = self.room_cursors(priority);
        let pair = self.firmware.init.m5_work_pair(priority, fragment, tiling, cursors)?;
        pair.prepare();
        prepare();
        pair.publish();
        Ok(())
    }
    fn activate_render_pool(&mut self, id: u16, generation: u64) -> Result {
        if !self.firmware.init.is_m5() {
            self.release_registration();
        }
        let result = self.firmware.queues.render.pools.activate(id, generation);
        if result.is_err() {
            self.firmware.primary.state.shared.lose_device_quietly();
        }
        result
    }
    fn publish_retained_pair(
        &mut self,
        priority: u8,
        fragment: &crate::g17::fw::channels::WorkSlot,
        tiling: &crate::g17::fw::channels::WorkSlot,
        next: [u32; 2],
    ) -> Result {
        let result = self.retained_cursors(priority).and_then(|cursors| {
            self.firmware
                .init
                .publish_retained_work_pair(priority, fragment, tiling, next, cursors)
        });
        if result.is_err() {
            self.firmware.primary.state.shared.lose_device_quietly();
        }
        result
    }
    /// Pipe 0 (tiling) in bits 1:0, priority class in bits 3:2. M5 renders
    /// use the common compute work ring, pipe 2.
    fn notify_render(&mut self, priority: u8) -> Result {
        self.release_registration();
        let m5 = self.firmware.init.is_m5();
        if m5 {
            // A paired publication is one tiling and one fragment submission, counted in
            // one slot.
            if let Err(error) = self.firmware.init.note_m5_submission_history(2) {
                pr_warn!("asahi: M5 submission history skipped: {:?}\n", error);
            }
        } else {
            crate::g17::trace::doorbell(crate::g17::trace::RENDER, || {
                self.firmware.bridge.regs.g17_core_power()
            });
        }
        let result = self
            .firmware
            .primary
            .notify(render_doorbell_message(m5, priority));
        if result.is_err() {
            self.firmware.primary.state.shared.lose_device_quietly();
        }
        result
    }
    fn finish_host_only_pair(&mut self) -> Result {
        self.release_registration();
        if !self.firmware.init.is_m5() {
            return Err(EINVAL);
        }
        if let Err(error) = self.firmware.init.note_m5_submission_history(2) {
            pr_warn!("asahi: M5 submission history skipped: {:?}\n", error);
        }
        Ok(())
    }
    fn note_submission(&mut self) -> Result {
        self.firmware.note_submission()
    }
    fn note_render_sustained(&mut self, slot: u8, sustained: bool) {
        self.firmware
            .queues
            .admission
            .set_render_sustained(slot, sustained);
    }
    fn complete_render(
        &mut self,
        owners: Option<[crate::g17::qos::Owner; 2]>,
        pool_id: u16,
        generation: u64,
        buffer_id: u8,
    ) -> Result {
        let queues = &mut self.firmware.queues;
        // Each final release is a control record the firmware processes before
        // it returns to the work rings. While other pairs keep it busy, a
        // registration left idle lingers instead, and the owner's next render
        // reuses it. On an otherwise idle device the release is cheaper than
        // reusing a registration that went idle, so it is sent at once.
        // The pair retiring here is lent out of its entry meanwhile.
        let mut linger = false;
        let mut mask = queues.render.populated_mask;
        while mask != 0 {
            let slot = mask.trailing_zeros() as usize;
            mask &= mask - 1;
            if queues.render.entries[slot]
                .as_ref()
                .and_then(|entry| entry.pair.as_ref())
                .is_some_and(|pair| pair.published_in_flight())
            {
                linger = true;
                break;
            }
        }
        let next = queues.render.pools.completed(pool_id, generation, linger)?;
        queues.buffers.can_release(buffer_id)?;
        if let Some(owners) = owners {
            self.firmware.port.qos_complete(&owners)?;
        }
        queues.render.pools.commit_completed(pool_id, next);
        queues.buffers.release(buffer_id)
    }
}

/// The M5 pair submission takes both work slots as one array.
fn copy_slot(slot: &crate::g17::fw::channels::WorkSlot) -> crate::g17::fw::channels::WorkSlot {
    crate::g17::fw::channels::WorkSlot {
        unk_00: slot.unk_00,
        queue_va: slot.queue_va,
        data_master: slot.data_master,
        items_end: slot.items_end,
        qid: slot.qid,
        first: slot.first,
    }
}

impl crate::g17::Firmware {
    /// The pair is returned even when transport, accounting or collection fails.
    /// No off-lock operation or callback which can re-enter the device runs here.
    fn with_render<R>(
        &mut self,
        slot: usize,
        operation: impl FnOnce(&mut Pair, &mut Host<'_>) -> Result<R>,
    ) -> Result<R> {
        self.with_render_at(slot, None, operation)
    }

    /// [`Self::with_render`] for a publication whose shared-ring room check, made in this
    /// hold, sampled `outer_cursors`.
    fn with_render_at<R>(
        &mut self,
        slot: usize,
        outer_cursors: Option<(u8, [u32; 3])>,
        operation: impl FnOnce(&mut Pair, &mut Host<'_>) -> Result<R>,
    ) -> Result<R> {
        let mut pair = self
            .queues
            .render
            .entries
            .get_mut(slot)
            .and_then(Option::as_mut)
            .and_then(|entry| entry.pair.take())
            .ok_or(EBUSY)?;
        let mut host = Host {
            firmware: self,
            registration_powered: false,
            m5_registration: None,
            outer_cursors,
            outer_producer_used: false,
        };
        let result = operation(&mut pair, &mut host);
        host.release_registration();
        self.queues.render.entries[slot].as_mut().ok_or(EIO)?.pair = Some(pair);
        // Still under the device mutex: the retirements this pass deferred drop their leases
        // only after it is released, so another owner never sees the slot free in between.
        self.queues.hold_render_slot(slot);
        result
    }

    /// Event-worker turn: ends free-list lingers that elapsed or whose owner
    /// closed or moved on, publishes their releases, and returns the delay to
    /// the next expiry, which the worker turns into a timed wake.
    pub(in crate::g17) fn expire_render_lingers(&mut self, now: u64) -> Result<Option<u64>> {
        let render = &mut self.queues.render;
        let entries = &render.entries;
        let (ended, next) = render.pools.expire_lingers(now, |owner| {
            entries.iter().flatten().any(|entry| {
                !entry.closed
                    && entry
                        .pool
                        .as_ref()
                        .is_some_and(|pool| pools::Pools::owner(pool) == *owner)
            })
        });
        if ended {
            match self.release_render_lists() {
                Err(error) if error == EAGAIN => {}
                result => result?,
            }
        }
        Ok(next)
    }

    fn release_render_lists(&mut self) -> Result {
        if self.queues.render.grow.reply.is_some() {
            return Err(EAGAIN);
        }
        let primary = &mut self.primary;
        self.queues.render.pools.publish_releases(&self.init, || {
            primary.notify(crate::g17::MSG_CONTROL_NOTIFY)
        })
    }

    /// Undoes an unpublished pool preparation and flushes any final release
    /// exposed when sibling renders completed while the preparation was lent.
    fn rollback_render_pool(&mut self, preparation: pools::Preparation) -> Result {
        let pending = match self.queues.render.pools.rollback(preparation) {
            Ok(pending) => pending,
            Err(error) => {
                self.primary.state.shared.lose_device_quietly();
                return Err(error);
            }
        };
        if pending {
            match self.release_render_lists() {
                Ok(()) => {}
                Err(error) if error == EAGAIN => self.primary.state.shared.queue_events(),
                Err(error) => {
                    self.primary.state.shared.lose_device_quietly();
                    return Err(error);
                }
            }
        }
        Ok(())
    }

    /// Events have already been consumed by the caller. Each healthy completion
    /// services its final pool release before examining the next retained job.
    fn retire_render_slot(
        &mut self,
        slot: usize,
        masks: Option<[u64; 2]>,
        deferred: &mut DeferredBatch,
    ) -> Result {
        let generation = self.recovery.generation();
        let state = crate::g17::recovery::Memory::recovery_state(&self.init)?;
        loop {
            let progressed = self.with_render(slot, |pair, host| {
                pair.retire(masks, generation, state, host, &mut |event| {
                    deferred.push(event)
                })
            })?;
            if !progressed {
                break;
            }
            match self.release_render_lists() {
                Err(error) if error == EAGAIN => break,
                result => result?,
            }
        }
        Ok(())
    }

    /// A final retirement pass before a render watchdog attributes its timeout, as compute runs
    /// scan_compute() first: a head that finished but whose completion the event worker has not
    /// processed yet must not defer another VM's timeout. Pairs lent out, or holding a deferred
    /// timeout or error, stay with the worker, which observes and settles them in its order.
    pub(in crate::g17::runtime) fn scan_renders(&mut self, deferred: &mut DeferredBatch) -> Result {
        if self.recovery.pending()
            || self
                .primary
                .state
                .shared
                .crashed
                .load(core::sync::atomic::Ordering::Acquire)
        {
            return Ok(());
        }
        for slot in 1..self.queues.render.entries.len() {
            if !self.queues.render.entries[slot]
                .as_ref()
                .is_some_and(|entry| {
                    entry
                        .pair
                        .as_ref()
                        .is_some_and(|pair| pair.published_in_flight())
                        && entry.preparing.is_none()
                        && !entry.growing
                        && !entry.pending_timeout
                        && entry.pending_error.is_none()
                })
            {
                continue;
            }
            let state = crate::g17::recovery::Memory::recovery_state(&self.init)?;
            if let Some(pair) = self.queues.render.entries[slot]
                .as_mut()
                .and_then(|entry| entry.pair.as_mut())
            {
                let qids = pair.qids();
                let stamps = [
                    self.init.stamp(qids[0])?.load(core::sync::atomic::Ordering::Relaxed),
                    self.init.stamp(qids[1])?.load(core::sync::atomic::Ordering::Relaxed),
                ];
                core::sync::atomic::fence(core::sync::atomic::Ordering::Acquire);
                pair.note_stamp_wait(stamps, state, crate::g17::now_ns())?;
            }
            self.retire_render_slot(slot, None, deferred)?;
            self.queues.render.collect_retired(slot)?;
            self.settle_render_terminal(slot, deferred)?;
        }
        Ok(())
    }

    pub(in crate::g17) fn settle_render_vm(
        &mut self,
        status: &Arc<crate::g17::status::VmStatus>,
        error: Error,
        deferred: &mut DeferredBatch,
    ) -> Result {
        for slot in 1..self.queues.render.entries.len() {
            if self.queues.render.entries[slot]
                .as_ref()
                .is_some_and(|entry| {
                    entry.pair.is_some()
                        && entry
                            .context
                            .as_ref()
                            .is_some_and(|context| Arc::ptr_eq(context.status(), status))
                })
            {
                self.retire_render_slot(slot, None, deferred)?;
            }
        }
        self.queues.fail_render_vm(status, error, deferred)
    }

    pub(in crate::g17) fn stop_render(&mut self) {
        for entry in self.queues.render.entries.iter_mut().flatten() {
            if let Some(pair) = entry.pair.as_mut() {
                if let Err(error) = pair.stopped(&mut |event| {
                    event.finish();
                    Ok(())
                }) {
                    dev_err!(
                        self.primary.state.shared.dev.as_ref(),
                        "Could not settle stopped render pair: {:?}\n",
                        error
                    );
                }
            }
        }
    }

}

impl Registry {
    pub(in crate::g17) fn retire_for_cold_boot(&mut self) {
        for slot in 0..self.render.entries.len() {
            let Some(mut entry) = self.render.entries[slot].take() else {
                continue;
            };
            if let Some(mut pair) = entry.pair.take() {
                let ids = pair.kick_ids();
                let buffer = pair.buffer_id();
                pair.retire_for_cold_boot();
                for id in ids {
                    let _ = self.qids.release(id);
                }
                let _ = self.buffers.unreserve_owner(buffer);
                drop(pair);
            }
            if let Some(mut parked) = entry.parked.take() {
                let ids = parked.kick_ids();
                parked.retire_for_cold_boot();
                for id in ids {
                    let _ = self.qids.release(id);
                }
                drop(parked);
            }
            for id in entry.reservation.ids {
                let _ = self.qids.release(id);
            }
            if entry.reservation.buffer.0 != 0 {
                let _ = self.buffers.unreserve_owner(entry.reservation.buffer.0);
            }
            drop(entry);
        }
        let kept = core::mem::replace(&mut self.render.kept_pairs, KVec::new());
        for mut parked in kept {
            let ids = parked.kick_ids();
            parked.retire_for_cold_boot();
            for id in ids {
                let _ = self.qids.release(id);
            }
            drop(parked);
        }
        let _kept_graphs = core::mem::replace(&mut self.render.kept_graphs, KVec::new());
        let _retired = core::mem::replace(&mut self.render.retired, KVec::new());
        self.render.pools.abandon_for_cold_boot();
        self.render.grow.abandon_for_cold_boot();
        for slot in 0..self.compute.len() {
            let Some(mut entry) = self.compute[slot].take() else {
                continue;
            };
            let id = entry.reservation.id;
            if let Some(mut queue) = entry.queue.take() {
                queue.retire_for_cold_boot();
                drop(queue);
            }
            let _ = self.qids.release(id);
            drop(entry);
        }
        if let Err(error) = self.qids.reset_to_probe() {
            pr_err!("Failed to reset GPU queue IDs for a firmware reboot: {:?}\n", error);
        }
        self.buffers.reset_to_probe();
        self.render.next_pm_generation = 1;
        self.admission.reset_occupancy_after_cold_boot();
        self.teardown.abandon_for_cold_boot();
        self.observations.clear();
        self.completion_cursor = 0;
        for word in self.completion_seen.iter_mut() {
            *word = 0;
        }
        // The prepared compute aperture and scheduler (`prepared_shared`, `prepared_scheduler`) are
        // not firmware state until installed: the rebuilt init data installs them as before.
        self.replay_outer_wait = None;
        self.replay_consumer_wait = None;
        self.sync_render_holds();
        self.note_build_room();
    }


    pub(in crate::g17) fn render_oldest_spared(&self, qid: u8) -> Option<bool> {
        self.render
            .entries
            .iter()
            .flatten()
            .filter_map(|entry| entry.pair.as_ref())
            .find(|pair| pair.qids().contains(&qid))
            .and_then(|pair| pair.oldest_spared())
    }
    /// See `recovery::Queues::collateral_before`.
    pub(in crate::g17) fn render_collateral_before(&self, qid: u8, generation: u64) -> bool {
        self.render
            .entries
            .iter()
            .flatten()
            .filter_map(|entry| entry.pair.as_ref())
            .find(|pair| pair.qids().contains(&qid))
            .is_some_and(|pair| pair.collateral_before(generation))
    }
    /// See `recovery::Queues::note_collateral`.
    pub(in crate::g17) fn note_render_collateral(&mut self, qid: u8, generation: u64) {
        if let Some(pair) = self
            .render
            .entries
            .iter_mut()
            .flatten()
            .filter_map(|entry| entry.pair.as_mut())
            .find(|pair| pair.qids().contains(&qid))
        {
            pair.note_collateral(generation);
        }
    }
    /// Marks the interrupted group of the pair that owns `qid`.
    pub(in crate::g17) fn note_render_interrupted(
        &self,
        qid: u8,
        stamp: u32,
    ) -> crate::g17::recovery::Interrupted {
        self.render
            .entries
            .iter()
            .flatten()
            .filter_map(|entry| entry.pair.as_ref())
            .find(|pair| pair.qids().contains(&qid))
            .map_or(crate::g17::recovery::Interrupted::None, |pair| {
                pair.note_interrupted(stamp)
            })
    }
    pub(in crate::g17) fn visit_render_owners(
        &self,
        qid: u8,
        visit: &mut dyn FnMut(&Arc<crate::g17::status::VmStatus>),
    ) {
        for pair in self
            .render
            .entries
            .iter()
            .flatten()
            .filter_map(|entry| entry.pair.as_ref())
        {
            if pair.qids().contains(&qid) {
                pair.visit_owners(visit);
            }
        }
    }
    pub(in crate::g17) fn classify_render(
        &self,
        classify: &dyn Fn(&Arc<crate::g17::status::VmStatus>) -> crate::g17::recovery::Class,
    ) -> u128 {
        let mut spared = 0;
        for pair in self
            .render
            .entries
            .iter()
            .flatten()
            .filter_map(|entry| entry.pair.as_ref())
        {
            pair.classify(classify);
            if pair.oldest_spared() == Some(true) {
                for qid in pair.qids() {
                    spared |= 1u128 << qid;
                }
            }
        }
        spared
    }

    pub(in crate::g17) fn render_scheduler_active(&self) -> bool {
        self.render.entries.iter().any(Option::is_some)
            || !self.render.retired.is_empty()
            || !self.teardown.is_empty()
    }
    /// Applies the native tiler-heap shrink policy (`buffer::Manager::
    /// shrink_target`) to every grown heap at `now` and rebuilds the heaps of
    /// idle pairs that are due, removing whole growth extensions. The removed
    /// aliases and backing go to the worker's deferred batch, which frees them
    /// after the device mutex. A shrink is best effort: any failure leaves the
    /// heap as it was. Returns whether a heap still holds growth it could give
    /// back, so the worker keeps a periodic wake.
    pub(in crate::g17) fn shrink_render_heaps(
        &mut self,
        init: &crate::g17::initdata::InitData,
        now: u64,
        deferred: &mut super::DeferredBatch,
    ) -> bool {
        let mut pending = false;
        for (slot, entry) in self.render.entries.iter_mut().enumerate() {
            let Some(entry) = entry.as_mut() else {
                continue;
            };
            let borrowed = entry.constructing || entry.growing || entry.preparing.is_some();
            let Some(pair) = entry.pair.as_mut() else {
                continue;
            };
            if !pair.manager().grown() {
                continue;
            }
            let busy = borrowed || !pair.idle_for_context(pair.context()).unwrap_or(false);
            if let Ok(Some(target)) = pair.manager().shrink_target(now, busy) {
                if deferred.tvb_room() {
                    if let Ok(slot) = u8::try_from(slot) {
                        // Ignoring the result keeps the heap unchanged on failure.
                        let _ = Self::shrink_pair(init, slot, pair, target, deferred);
                    }
                }
            }
            pending |= pair.manager().shrinkable();
        }
        pending
    }

    fn shrink_pair(
        init: &crate::g17::initdata::InitData,
        slot: u8,
        pair: &mut Pair,
        target: usize,
        deferred: &mut super::DeferredBatch,
    ) -> Result {
        use core::sync::atomic::{fence, Ordering};
        let offset = usize::from(pair.buffer_id()) * 16;
        let table = init.pb_descriptor_table()?;
        let words = [
            table.word(offset)?,
            table.word(offset + 4)?,
            table.word(offset + 8)?,
            table.word(offset + 12)?,
        ];
        fence(Ordering::Acquire);
        let descriptor = words.each_ref().map(|word| word.load(Ordering::Relaxed));
        let vm = pair.context().vm().clone();
        let pool = pair.pool_id();
        let shrunk = pair
            .manager()
            .shrink(target, descriptor, |blocks, kept, out| {
                vm.truncate_render_pool_mappings(slot, pool, blocks, kept, out)
            })?;
        if let Some((reloaded, release)) = shrunk {
            for (word, value) in words.into_iter().zip(reloaded) {
                word.store(value, Ordering::Relaxed);
            }
            fence(Ordering::SeqCst);
            deferred.defer_tvb(release);
        }
        Ok(())
    }

    /// Gives back the USC backing of render pools whose client VM pressure
    /// reclaim evicted (an idle VM) and whose final free-list release was
    /// consumed, and of the pools that kept graphs still hold. The vacated
    /// backings go to the worker's deferred batch, which frees them after the
    /// device mutex; a later job of an evicted client re-arms its pool first.
    pub(in crate::g17) fn vacate_evicted_render_pools(
        &mut self,
        init: &crate::g17::initdata::InitData,
        deferred: &mut super::DeferredBatch,
    ) -> Result {
        let render = &mut self.render;
        render.pools.observe(init)?;
        for entry in render.entries.iter().flatten() {
            if !deferred.render_backing_room() {
                break;
            }
            if entry.constructing || entry.growing || entry.preparing.is_some() {
                continue;
            }
            let Some(pool) = entry.pool.as_ref() else {
                continue;
            };
            if pool.vacant() || !render.pools.idle(pool.id()) || !pool.client_evicted() {
                continue;
            }
            if let Some(backing) = pool.vacate() {
                deferred.defer_render_backing(backing);
            }
        }
        // A kept graph's pool is never staged again; its pages go back once
        // its final free-list release is consumed.
        for graph in render.kept_graphs.iter() {
            if !deferred.render_backing_room() {
                break;
            }
            let pool = graph.pool();
            if pool.vacant() || !render.pools.released(u32::from(pool.id()), pool.control_va()) {
                continue;
            }
            if let Some(backing) = pool.vacate() {
                deferred.defer_render_backing(backing);
            }
        }
        Ok(())
    }
    /// No graph is being built or grown.
    pub(in crate::g17) fn render_settled(&self) -> bool {
        self.render
            .entries
            .iter()
            .flatten()
            .all(|entry| entry.preparing.is_none() && !entry.growing)
    }

    /// The firmware restarted with no power on the cores: nothing it was told about a pair through
    /// their registers can be relied on, so the next command installs it again.
    pub(in crate::g17) fn forget_render_registrations(&mut self) {
        for entry in self.render.entries.iter_mut().flatten() {
            if let Some(pair) = entry.pair.as_mut() {
                pair.forget_registration();
            }
            if let Some(parked) = entry.parked.as_mut() {
                parked.forget_registration();
            }
        }
    }

    pub(in crate::g17) fn render_in_flight(&self) -> bool {
        let mut mask = self.render.populated_mask;
        while mask != 0 {
            let slot = mask.trailing_zeros() as usize;
            mask &= mask - 1;
            let Some(entry) = self.render.entries[slot].as_ref() else {
                continue;
            };
            if entry.pair.as_ref().map_or(
                (entry.preparing.is_some() || entry.growing) && entry.borrowed_active,
                |pair| pair.published_in_flight(),
            ) {
                return true;
            }
        }
        false
    }
    /// A pair of `owner` other than `slot` holds a render that has not retired, or one parked
    /// for replay, resident or lent out: a render published on `slot` can then wait for it
    /// through a compute command or an attachment overlap.
    pub(in crate::g17) fn sibling_render_in_flight(&self, slot: u8, owner: u64) -> bool {
        let mut mask = self.render.populated_mask & !(1u64 << usize::from(slot));
        while mask != 0 {
            let index = mask.trailing_zeros() as usize;
            mask &= mask - 1;
            let Some(entry) = self.render.entries[index].as_ref() else {
                continue;
            };
            if entry.reservation.owner == owner
                && entry.pair.as_ref().map_or(
                    (entry.preparing.is_some() || entry.growing)
                        && (entry.borrowed_active || entry.borrowed_replay.is_some()),
                    |pair| pair.in_flight(),
                )
            {
                return true;
            }
        }
        false
    }
    pub(in crate::g17) fn retain_render_completions(&mut self, masks: [u64; 2]) -> [u64; 2] {
        let mut matched = [0u64; 2];
        let mut mask = self.render.populated_mask;
        while mask != 0 {
            let slot = mask.trailing_zeros() as usize;
            mask &= mask - 1;
            let Some(entry) = self.render.entries[slot].as_mut() else {
                continue;
            };
            let mut hit = false;
            let mut frag_hit = false;
            for (stage, id) in entry.reservation.ids.into_iter().enumerate() {
                let qid = usize::from(id.qid());
                let bit = masks[qid / 64] & (1u64 << (qid % 64));
                entry.event_masks[qid / 64] |= bit;
                matched[qid / 64] |= bit;
                if bit != 0 {
                    hit = true;
                    if stage == 1 {
                        frag_hit = true;
                    }
                }
            }
            if frag_hit {
                entry.event_noted_ns = crate::g17::now_ns().max(1);
            }
            // Event passes skip a pair while preparation, growth or an
            // observation has borrowed it. Without a record, a completion
            // that arrived meanwhile waits for an unrelated later event or the
            // one-millisecond rescan.
            if hit && (entry.preparing.is_some() || entry.growing) {
                entry.missed_event = true;
            }
        }
        matched
    }
    pub(in crate::g17) fn render_needs_rescan(&self) -> bool {
        let mut mask = self.render.populated_mask;
        while mask != 0 {
            let slot = mask.trailing_zeros() as usize;
            mask &= mask - 1;
            let Some(entry) = self.render.entries[slot].as_ref() else {
                continue;
            };
            // A completion that arrived while the pair was borrowed (`missed_event`) is owed to
            // its borrower, whose return observes the pair or requests an event pass: no
            // rescan waits for it.
            let active = entry
                .pair
                .as_ref()
                .map_or(
                    (entry.preparing.is_some() || entry.growing)
                        && entry.borrowed_active
                        && !entry.missed_event,
                    |pair| pair.published_in_flight(),
                );
            if active
                && (crate::g17::queue::render::completion_noted(
                    entry.reservation.ids.map(kick::Id::qid),
                    entry.event_masks,
                ) || entry.pair.as_ref().is_some_and(|pair| pair.stamp_waiting()))
            {
                return true;
            }
        }
        false
    }
    pub(in crate::g17) fn defer_render_timeout(
        &mut self,
        packet: &Arc<Packet>,
        error: Error,
    ) -> bool {
        // Its tracker may already be gone while off-lock completion still
        // owns the fence and admission lease. A loan for a subsequent packet
        // cannot turn this exact accepted retirement into a missing-owner error.
        if packet.completion.retirement_queued() {
            return true;
        }
        let Some(slot) = packet.completion.render_slot() else {
            return false;
        };
        let Ok(entry) = self.render.entry_mut(slot) else {
            return false;
        };
        if entry.preparing.is_none() && !entry.growing {
            return false;
        }
        if !entry
            .borrowed_dependencies
            .as_ref()
            .is_some_and(|dependencies| dependencies.contains_packet(packet))
        {
            return false;
        }
        packet.completion.defer_timeout(error);
        entry.pending_timeout = true;
        true
    }

    /// The oldest published group of every render pair, for cross-VM timeout attribution
    /// (crate::g17::timeout).
    pub(in crate::g17) fn render_timeout_heads(
        &self,
    ) -> impl Iterator<Item = crate::g17::timeout::Head> + '_ {
        self.render
            .entries
            .iter()
            .flatten()
            .filter_map(|entry| entry.pair.as_ref())
            .filter_map(|pair| pair.timeout_head())
    }

    /// A render watchdog blocked behind another VM's older unfinished work gets the same
    /// bounded grace as compute; the oldest unfinished work is never excused. When the GPU
    /// stalls on one client, the others' renders then outlive the culprit's teardown instead
    /// of all timing out together.
    pub(in crate::g17) fn render_timeout_decision(
        &self,
        packet: &Arc<Packet>,
        renewals: u8,
        excuse: crate::g17::timeout::Excuse,
    ) -> Option<crate::g17::timeout::Verdict> {
        let own = self
            .render
            .entries
            .iter()
            .flatten()
            .filter_map(|entry| entry.pair.as_ref())
            .find(|pair| pair.contains_packet(packet) && !pair.retired_held(packet))
            .and_then(|pair| pair.timeout_head());
        let computes = self
            .compute
            .iter()
            .flatten()
            .filter_map(|entry| entry.queue.as_deref())
            .filter_map(|queue| queue.timeout_head());
        // Without a head of its own the timeout is its own.
        own.map(|own| {
            crate::g17::timeout::attribute(
                own,
                renewals,
                excuse,
                Iterator::chain(self.render_timeout_heads(), computes),
            )
        })
    }

    /// Takes the rest of its allowance from the compute command a waiting job's `verdict`
    /// charges ([`crate::g17::timeout::Verdict::forfeits`]; only compute commands have one),
    /// given the job's excuse and the command it was first excused behind. Returns that
    /// command if it lost its allowance here.
    pub(in crate::g17) fn forfeit_blocker(
        &self,
        verdict: &crate::g17::timeout::Verdict,
        excuse: crate::g17::timeout::Excuse,
        first: u64,
    ) -> Option<crate::g17::timeout::Head> {
        let computes = self
            .compute
            .iter()
            .flatten()
            .filter_map(|entry| entry.queue.as_deref())
            .filter_map(|queue| queue.timeout_head());
        let blocker = verdict.forfeits(excuse, first,
            Iterator::chain(self.render_timeout_heads(), computes))?;
        self.compute
            .iter()
            .flatten()
            .filter_map(|entry| entry.queue.as_deref())
            .any(|queue| queue.forfeit_head(blocker))
            .then_some(blocker)
    }
}

impl RenderState {
    /// Total active render members of `source` (in `status`'s VM) published on resident render
    /// pairs in `epoch`. Lent pairs are omitted here.
    pub(in crate::g17) fn count_render_input_sources(
        &self,
        source: &Arc<crate::g17::fence::Submission>,
        status: &Arc<crate::g17::status::VmStatus>,
        epoch: u64,
    ) -> usize {
        self.entries
            .iter()
            .flatten()
            .filter_map(|entry| entry.pair.as_deref())
            .map(|pair| pair.count_input_sources(source, status, epoch))
            .sum()
    }

    /// Collects the newest fragment kick and reader hold from every resident render pair that
    /// holds active members of `source`, returning the total number of matched render members.
    pub(in crate::g17) fn render_source_dependencies(
        &mut self,
        source: &crate::g17::sync_input::Source,
        status: &Arc<crate::g17::status::VmStatus>,
        epoch: u64,
        consumer: &Context,
        out: &mut KVec<crate::g17::queue::compute::SourceDependency>,
    ) -> Result<usize> {
        let mut total = 0usize;
        for pair in self
            .entries
            .iter_mut()
            .flatten()
            .filter_map(|entry| entry.pair.as_deref_mut())
        {
            if let Some((matched, dep)) =
                pair.source_dependency_counted(source, status, epoch, consumer)?
            {
                out.push(dep, GFP_KERNEL)?;
                total += matched;
            }
        }
        Ok(total)
    }

    pub(super) fn write_capacity(&self, f: &mut kernel::fmt::Formatter<'_>) -> kernel::fmt::Result {
        writeln!(f, "retired_render_bindings used={} total={}", self.retired.len(), self.retired.capacity())?;
        writeln!(f, "firmware_linked_render_graphs kept={} kept_guilty_pairs={} leaked={}", self.kept_graphs.len(), self.kept_pairs.len(),
                 teardown::LEAKED_GRAPHS.load(core::sync::atomic::Ordering::Relaxed))?;
        let unsettled = self.entries.iter().flatten()
            .filter_map(|entry| entry.pair.as_ref())
            .filter(|pair| pair.drain_failures() != 0)
            .count();
        writeln!(f, "drained_render_pairs unsettled={} failures={} recovered={} out_of_service={}", unsettled,
                 settle::SETTLE_FAILURES.load(core::sync::atomic::Ordering::Relaxed),
                 settle::SETTLE_RECOVERED.load(core::sync::atomic::Ordering::Relaxed),
                 settle::SETTLE_PARKED.load(core::sync::atomic::Ordering::Relaxed))?;
        self.pools.write_capacity(f)?;
        for pair in self.entries.iter().flatten().filter_map(|entry| entry.pair.as_ref()) {
            pair.write_hold(f)?;
        }
        for (slot, entry) in self.entries.iter().enumerate() {
            if let Some(context) = entry.as_ref().and_then(|entry| entry.context.as_ref()) {
                context.write_capacity(f, "render", slot)?;
            }
        }
        Ok(())
    }
}

impl Registry {
    /// The kick-ring views of one parked pair whose VM's client has closed it
    /// (`ParkedPair::take_closed_views`), for the caller to drop off the device lock; `None`
    /// once no parked pair holds any.
    pub(in crate::g17) fn take_closed_parked_views(
        &mut self,
    ) -> Option<[Option<crate::mmu::KernelMapping>; 2]> {
        self.render.entries.iter_mut().flatten().find_map(|entry| {
            let views = entry.parked.as_mut()?.take_closed_views();
            views.iter().any(Option::is_some).then_some(views)
        })
    }

    /// Gives back the USC backing of a render pool that no render has used for
    /// [`RENDER_POOL_IDLE_NS`], with the checks of [`Self::reclaim_idle_render_pools`]: its
    /// final free-list release consumed, its owner and every entry sharing it idle. That path
    /// runs only under capacity pressure, so with memory to spare every client that ever
    /// rendered kept its whole pool. The next render re-arms the same pool, as after pressure
    /// reclaim.
    ///
    /// The wait is keyed on the pool, not the slot: it restarts when the pool is re-armed or a
    /// render is published on any pair sharing it or its owner. It only advances on
    /// housekeeping passes, which any render on the device runs; this asks for no wake of its
    /// own, so a device that renders nothing at all keeps its pools until it renders again.
    pub(in crate::g17) fn vacate_idle_render_pools(
        &mut self,
        init: &crate::g17::initdata::InitData,
        now: u64,
        deferred: &mut DeferredBatch,
    ) -> Result {
        let render = &mut self.render;
        render.pools.observe(init)?;
        for slot in 0..render.entries.len() {
            let Some(entry) = render.entries[slot].as_ref() else {
                render.pool_idle[slot] = (0, 0, 0);
                continue;
            };
            let Some(pool) = entry.pool.as_ref() else {
                render.pool_idle[slot] = (0, 0, 0);
                continue;
            };
            if pool.vacant()
                || !render.pools.released(u32::from(pool.id()), pool.control_va())
                || self.admission.owner_active(entry.reservation.owner)
            {
                render.pool_idle[slot] = (0, 0, 0);
                continue;
            }
            let mut idle = true;
            let mut published = 0u64;
            for other in render.entries.iter().flatten().filter(|other| {
                other.reservation.owner == entry.reservation.owner
                    || other.pool.as_ref().is_some_and(|bound| Arc::ptr_eq(bound, pool))
            }) {
                if other.constructing || other.growing || other.preparing.is_some()
                    || other.pending_error.is_some() || other.pending_timeout {
                    idle = false;
                    break;
                }
                if let Some(pair) = other.pair.as_ref() {
                    published = published.wrapping_add(pair.published_ordinal());
                    if !pair.idle_for_context(pair.context())? {
                        idle = false;
                        break;
                    }
                }
            }
            let epoch = pool.epoch();
            let (since, seen_epoch, seen_published) = render.pool_idle[slot];
            // A re-arm or a render published since the last pass restarts the wait.
            if !idle || since == 0 || seen_epoch != epoch || seen_published != published {
                render.pool_idle[slot] = if idle {
                    (now.max(1), epoch, published)
                } else {
                    (0, 0, 0)
                };
                continue;
            }
            if now.saturating_sub(since) < RENDER_POOL_IDLE_NS || !deferred.render_backing_room() {
                continue;
            }
            // A claimed pool keeps its backing and is looked at again on the next pass.
            if let Some(backing) = pool.vacate() {
                deferred.defer_render_backing(backing);
                render.pool_idle[slot] = (0, 0, 0);
            }
        }
        Ok(())
    }

    /// Give idle private backing to another ready client under capacity pressure.
    /// Keep graph/QID/context ownership; the next use rearms the same pool after
    /// its consumed release, exactly as eviction-driven reclaim does.
    pub(super) fn reclaim_idle_render_pools(
        &mut self, init: &crate::g17::initdata::InitData, deferred: &mut DeferredBatch,
    ) -> Result {
        let render = &mut self.render;
        render.pools.observe(init)?;
        for entry in render.entries.iter().flatten() {
            if !deferred.render_backing_room() { break; }
            let Some(pool) = entry.pool.as_ref() else { continue; };
            // None means this pool never acquired a firmware registration;
            // otherwise require its exact final release to have been consumed.
            if pool.vacant() || !render.pools.released(u32::from(pool.id()), pool.control_va())
                || self.admission.owner_active(entry.reservation.owner) { continue; }
            // A sibling or replacement may be building off-lock before it has
            // installed its pool reference. Its logical owner also excludes us.
            let mut idle = true;
            for other in render.entries.iter().flatten().filter(|other| {
                other.reservation.owner == entry.reservation.owner
                    || other.pool.as_ref().is_some_and(|bound| Arc::ptr_eq(bound, pool))
            }) {
                if other.constructing || other.growing || other.preparing.is_some()
                    || other.pending_error.is_some() || other.pending_timeout {
                    idle = false;
                    break;
                }
                if let Some(pair) = other.pair.as_ref() {
                    if !pair.idle_for_context(pair.context())? { idle = false; break; }
                }
            }
            if idle {
                if let Some(backing) = pool.vacate() { deferred.defer_render_backing(backing); }
            }
        }
        Ok(())
    }
}
