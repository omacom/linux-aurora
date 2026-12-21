// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! Steady-state render publication without the device mutex.
//!
//! The device mutex lends the owner's installed pair out, together with its
//! free-list preparation and a parameter-buffer reference, and takes it back.
//! Between the two, command preparation and publication take only the port:
//! its render publication lock (the render work rings' single producer and
//! the publication order of attachment hazards), QoS accounting, the stamps
//! and the doorbell. While the pair is lent, the event worker skips it, so no
//! retirement can complete its commands or their free-list references.

use super::super::{Backend, DoorbellAction, InlineDoorbell, PublicationBatch};
use super::observe::FastRenderOutcome;
use crate::g17::{
    job::Packet,
    object::Allocator,
    port::{M5RenderRoom, Port, RenderRoom},
    queue::render::{Pair, PublicationLease, RenderAddresses},
};
use core::sync::atomic::Ordering;
use kernel::{
    prelude::*,
    sync::{Arc, MutexGuard},
};

/// A pair lent out for one publication, with what that publication holds.
pub(in crate::g17::runtime) struct Loan {
    pair: Option<KBox<Pair>>,
    preparation: Option<super::pools::Preparation>,
    buffer: u8,
    lease: PublicationLease,
    addresses: RenderAddresses,
    uat: Arc<crate::mmu::Uat>,
    compute: [crate::g17::fw::kick::KickDependency; crate::g17::pairs::COMPUTE_CHANNELS_MAX],
    compute_count: usize,
    fragment_compute:
        [crate::g17::fw::kick::KickDependency; crate::g17::pairs::COMPUTE_CHANNELS_MAX],
    fragment_compute_count: usize,
    sibling: super::dependencies::SiblingRenderDependencies,
    /// `Registry::sibling_render_in_flight` when the pair was lent.
    sibling_in_flight: bool,
}

enum DirectTarget {
    Legacy(RenderRoom),
    M5(M5RenderRoom),
}

/// Publication host of a lent pair. Registration, first-publication and
/// growth paths never run here: the loan requires an installed, registered
/// graph that needs no growth.
struct DirectHost<'a> {
    backend: &'a Backend,
    port: &'a Port,
    render: Option<MutexGuard<'a, ()>>,
    m5_outer: Option<MutexGuard<'a, Option<(u32, u64, u64)>>>,
    target: DirectTarget,
    generation: u64,
    activation: Option<(u16, u64)>,
    doorbell: DoorbellAction,
    doorbells: Option<&'a mut InlineDoorbell>,
}

impl crate::g17::queue::render::Host for DirectHost<'_> {
    fn generation(&self) -> u64 {
        self.generation
    }
    fn next_publication(&mut self) -> Result<u64> {
        Ok(self.port.next_publication())
    }
    fn epoch(&self) -> Result<(u64, u32)> {
        Ok((self.generation, self.port.recovery_state()?))
    }
    fn stamps(&self, qids: [u8; 2]) -> Result<[u32; 2]> {
        Ok([self.port.stamp(qids[0])?, self.port.stamp(qids[1])?])
    }
    fn qos_publish_pair(
        &mut self,
        owners: [crate::g17::qos::Owner; 2],
        scheduler: u64,
        policy: crate::g17::fw::queue::Policy,
    ) -> Result<[crate::g17::qos::Publication; 2]> {
        self.port.qos_publish_pair(owners, scheduler, policy)
    }
    fn qos_cancel(&mut self, publication: crate::g17::qos::Publication) -> Result {
        self.port.qos_cancel(publication)
    }
    fn install_pair(&mut self, _registration: &crate::g17::queue::render::Registration) -> Result {
        Err(EAGAIN)
    }
    fn publish_qid(&mut self, _id: crate::g17::kick::Id) -> Result {
        // An installed graph published its identities with its first command.
        Ok(())
    }
    fn publish_outer_pair(
        &mut self,
        priority: u8,
        fragment: &crate::g17::fw::channels::WorkSlot,
        tiling: &crate::g17::fw::channels::WorkSlot,
        commit: impl FnOnce() -> Result,
        late_tiling: impl FnOnce(),
    ) -> Result<[u32; 2]> {
        match &self.target {
            DirectTarget::Legacy(room) => {
                if priority != room.priority() {
                    return Err(EINVAL);
                }
                let render = self.render.as_ref().ok_or(EIO)?;
                self.port.write_render_pair(
                    render,
                    room,
                    fragment,
                    tiling,
                    commit,
                    late_tiling,
                )
            }
            DirectTarget::M5(room) => {
                if priority != room.priority() {
                    return Err(EINVAL);
                }
                let render = self.render.as_ref().ok_or(EIO)?;
                let m5_outer = self.m5_outer.as_ref().ok_or(EIO)?;
                self.port.write_m5_render_pair(
                    render,
                    m5_outer,
                    room,
                    fragment,
                    tiling,
                    commit,
                    late_tiling,
                )
            }
        }
    }
    fn advance_host_only_pair(
        &mut self,
        priority: u8,
        fragment: &crate::g17::fw::channels::WorkSlot,
        tiling: &crate::g17::fw::channels::WorkSlot,
        previous_published: u64,
        commit: impl FnOnce() -> Result,
    ) -> Result<Option<[u32; 2]>> {
        let DirectTarget::M5(room) = &self.target else {
            return Err(EINVAL);
        };
        if priority != room.priority() {
            return Err(EINVAL);
        }
        let render = self.render.as_ref().ok_or(EIO)?;
        let m5_outer = self.m5_outer.as_ref().ok_or(EIO)?;
        self.port.advance_m5_render_pair(
            render,
            m5_outer,
            room,
            fragment,
            tiling,
            previous_published,
            commit,
        )
    }
    fn publish_configuration_pair(
        &mut self,
        _priority: u8,
        _fragment: &crate::g17::fw::channels::WorkSlot,
        _tiling: &crate::g17::fw::channels::WorkSlot,
        _prepare: impl FnOnce(),
    ) -> Result {
        // Cold-install configuration pairs never run on an already-registered pair.
        Err(EINVAL)
    }
    fn activate_render_pool(&mut self, id: u16, generation: u64) -> Result {
        // The lease leaves preparation when the pair is returned; nothing can
        // observe it in between because the pair is lent.
        self.activation = Some((id, generation));
        Ok(())
    }
    fn publish_retained_pair(
        &mut self,
        priority: u8,
        _fragment: &crate::g17::fw::channels::WorkSlot,
        _tiling: &crate::g17::fw::channels::WorkSlot,
        next: [u32; 2],
    ) -> Result {
        match &self.target {
            DirectTarget::Legacy(room) => {
                if priority != room.priority() {
                    return Err(EINVAL);
                }
                let render = self.render.as_ref().ok_or(EIO)?;
                self.port.expose_render_pair(render, room, next)
            }
            DirectTarget::M5(room) => {
                if priority != room.priority() {
                    return Err(EINVAL);
                }
                let render = self.render.as_ref().ok_or(EIO)?;
                let m5_outer = self.m5_outer.as_ref().ok_or(EIO)?;
                self.port
                    .expose_m5_render_pair(render, m5_outer, room, next)
            }
        }
    }
    /// Rings the shared render doorbell contract ([`super::render_doorbell_message`]).
    fn notify_render(&mut self, priority: u8) -> Result {
        let m5 = matches!(self.target, DirectTarget::M5(_));
        if m5 {
            let geometry = self.m5_outer.as_mut().ok_or(EIO)?;
            if let Err(error) = self.port.note_m5_submission_history_locked(geometry, 2) {
                pr_warn!("asahi: M5 submission history skipped: {:?}\n", error);
            }
            // Drop `m5_outer` before ringing the mailbox doorbell so competing M5 submitters
            // do not wait behind mailbox I/O.
            self.m5_outer = None;
        }
        // Outer ring producers, credits, and hazard order are committed; drop the render
        // publication lock before mailbox I/O as well.
        self.render = None;
        let message = super::render_doorbell_message(m5, priority);
        if self.doorbell.defer(message) {
            return Ok(());
        }
        let ring = || self.port.notify(message);
        if let Some(doorbells) = self.doorbells.as_deref_mut() {
            return self.backend.ring_inline_doorbell(
                doorbells,
                crate::g17::job::Engine::Render,
                message,
                self.generation,
                ring,
            );
        }
        ring()
    }
    fn finish_host_only_pair(&mut self) -> Result {
        let DirectTarget::M5(_) = &self.target else {
            return Err(EINVAL);
        };
        let geometry = self.m5_outer.as_mut().ok_or(EIO)?;
        if let Err(error) = self.port.note_m5_submission_history_locked(geometry, 2) {
            pr_warn!("asahi: M5 submission history skipped: {:?}\n", error);
        }
        self.m5_outer = None;
        self.render = None;
        // A host-only advance writes no outer-ring doorbell of its own; flush
        // any prior deferred outer-ring render doorbell now that locks are dropped.
        if let Some(doorbells) = self.doorbells.as_deref_mut() {
            return self.backend.flush_inline_doorbell_inner(doorbells);
        }
        Ok(())
    }
    fn note_submission(&mut self) -> Result {
        // Counted, with full effort witnessed, before the pair was lent.
        Ok(())
    }
    fn complete_render(
        &mut self,
        _owners: Option<[crate::g17::qos::Owner; 2]>,
        _pool_id: u16,
        _generation: u64,
        _buffer_id: u8,
    ) -> Result {
        Err(EINVAL)
    }
}

impl crate::g17::Firmware {
    /// Lends `owner`'s pair in `slot` for a publication of `packet`, or None if
    /// the pair is not in the steady state the direct path requires.
    fn lend_render(
        &mut self,
        slot: u8,
        owner: u64,
        packet: &Arc<Packet>,
        priority: u8,
        generation: u64,
    ) -> Result<Option<Loan>> {
        if self.recovery.pending() || self.recovery.generation() != generation {
            return Ok(None);
        }
        // Snapshot cross-pair sibling prefix dependencies before sampling host
        // growth (which resets firmware page high-water): `Pair::own_dependencies`
        // only sees `slot`, and `publication_barriers` skips same-owner renders
        // covered by `wait_through[0]`, so capture sibling render/tiling prefixes
        // here under the brief device-mutex hold and merge them off-lock.
        let sibling = self.queues.sibling_render_dependencies(slot, owner, packet)?;
        if self.queues.render.owner_parked_other_through(
            owner,
            usize::from(slot),
            packet.order.wait_through[0],
            packet.order.tiling_wait_through[0],
        ) {
            return Ok(None);
        }
        let Ok(entry) = self.queues.render.entry_mut(slot) else {
            return Ok(None);
        };
        if !entry.published
            || entry.closed
            || entry.constructing
            || entry.preparing.is_some()
            || entry.growing
            || entry.parked.is_some()
            || entry.pending_error.is_some()
            || entry.pending_timeout
        {
            return Ok(None);
        }
        let Some(pair) = entry.pair.as_mut() else {
            return Ok(None);
        };
        if !pair.matches(owner, &packet.context)?
            || !pair.direct_ready(&packet.context, priority)
            || pair.pool().vacant()
            || !matches!(pair.host_growth_target(packet), Ok(None))
        {
            return Ok(None);
        }
        let qids = pair.qids();
        let pool = pair.pool().clone();
        let buffer_id = pair.buffer_id();
        // An M5 PB token is bound to the hardware context and PB state it names.
        let buffer_context = pair
            .m5_pb_state_va()
            .map(|pb_va| (packet.context.id(), pb_va));
        let addresses = RenderAddresses {
            stamps: [
                self.init.stamp_addresses(qids[0])?,
                self.init.stamp_addresses(qids[1])?,
            ],
        };
        let mut compute = [crate::g17::fw::kick::KickDependency::ZERO;
            crate::g17::pairs::COMPUTE_CHANNELS_MAX];
        let mut compute_count = 0usize;
        let mut fragment_compute = [crate::g17::fw::kick::KickDependency::ZERO;
            crate::g17::pairs::COMPUTE_CHANNELS_MAX];
        let mut fragment_compute_count = 0usize;
        if packet.order.wait_through[1].unwrap_or(0) != 0
            || packet.order.tiling_wait_through[1].unwrap_or(0) != 0
        {
            let recovery_state = crate::g17::recovery::Memory::recovery_state(&self.init)?;
            if recovery_state != 0 {
                return Ok(None);
            }
            for queue in self
                .queues
                .compute
                .iter()
                .flatten()
                .filter_map(|entry| entry.queue.as_deref())
                .filter(|queue| queue.owner() == Some(owner))
            {
                let tiling = match queue.dependency(
                    owner,
                    packet.completion.status(),
                    packet.order.tiling_wait_through[1],
                    recovery_state,
                ) {
                    Ok(dep) => dep,
                    Err(error) if error == EAGAIN => return Ok(None),
                    Err(error) => return Err(error),
                };
                if let Some(dep) = tiling {
                    *compute.get_mut(compute_count).ok_or(EOVERFLOW)? = dep;
                    compute_count += 1;
                }
                if packet.order.tiling_wait_through[1] != packet.order.wait_through[1] {
                    let whole = match queue.dependency(
                        owner,
                        packet.completion.status(),
                        packet.order.wait_through[1],
                        recovery_state,
                    ) {
                        Ok(dep) => dep,
                        Err(error) if error == EAGAIN => return Ok(None),
                        Err(error) => return Err(error),
                    };
                    if let Some(dep) = whole.filter(|dep| Some(*dep) != tiling) {
                        *fragment_compute
                            .get_mut(fragment_compute_count)
                            .ok_or(EOVERFLOW)? = dep;
                        fragment_compute_count += 1;
                    }
                }
            }
        }
        let (buffer, buffer_token) = match buffer_context {
            Some((context, pb_va)) => {
                self.queues
                    .buffers
                    .acquire_owner_bound(buffer_id, context, pb_va)?
            }
            None => self.queues.buffers.acquire_owner(buffer_id)?,
        };
        let preparation = match self.queues.render.pools.prepare(&self.init, &pool) {
            Ok(preparation) => preparation,
            Err(error) => {
                self.queues.buffers.release(buffer)?;
                return if error == EAGAIN || error == EBUSY {
                    Ok(None)
                } else {
                    Err(error)
                };
            }
        };
        let lease = PublicationLease {
            free_list_generation: preparation.generation,
            buffer_token,
            buffer_context: buffer_context.map(|(context, _)| context),
        };
        let pair = match self.queues.render.take_pair(slot, owner, packet) {
            Ok(pair) => pair,
            Err(error) => {
                let rollback = self.rollback_render_pool(preparation);
                self.queues.buffers.release(buffer)?;
                rollback?;
                return if error == EBUSY { Ok(None) } else { Err(error) };
            }
        };
        // The selected scheduler is retained through release acknowledgement,
        // as on the device-mutex path.
        packet.context.mark_published();
        Ok(Some(Loan {
            pair: Some(pair),
            preparation: Some(preparation),
            buffer,
            lease,
            addresses,
            uat: self.uat.clone(),
            compute,
            compute_count,
            fragment_compute,
            fragment_compute_count,
            sibling,
            sibling_in_flight: self.queues.sibling_render_in_flight(slot, owner),
        }))
    }

    /// Takes a lent pair back and settles what its publication held: the
    /// free-list preparation is activated once published, rolled back with the
    /// parameter-buffer reference otherwise. True when a completion of the pair
    /// arrived while it was lent: the caller owes the pair that observation.
    fn return_render(
        &mut self,
        slot: u8,
        loan: &mut Loan,
        activation: Option<(u16, u64)>,
        packet: &Arc<Packet>,
    ) -> Result<bool> {
        self.queues.render.return_pair(slot, &mut loan.pair)?;
        let missed = self.queues.render.take_missed_event(slot);
        let entry = self.queues.render.entry_mut(slot)?;
        // A failure or timeout recorded against the lent pair is settled by the
        // event worker's collector, as after any other loan.
        if entry.pending_error.is_some() || entry.pending_timeout {
            self.primary.state.shared.queue_events();
        }
        let closed = entry.closed;
        let pair = entry.pair.as_mut().ok_or(EIO)?;
        if closed {
            pair.release_owner();
        }
        if !packet.is_published() {
            pair.discard_prepared(packet)?;
        }
        let published = packet.is_published() || pair.graph_started();
        // A failed publication may have quarantined the lent pair, and its owner may have
        // closed while it was lent.
        self.queues.hold_render_slot(usize::from(slot));
        if published && !closed {
            self.queues.admission.note_published(slot);
        }
        if let Some((id, generation)) = activation {
            if self.queues.render.pools.activate(id, generation).is_err() {
                self.primary.state.shared.lose_device_quietly();
            }
        }
        let preparation = loan.preparation.take().ok_or(EIO)?;
        if packet.is_published() {
            self.queues.render.entry_mut(slot)?.published = true;
        } else {
            let rollback = self.rollback_render_pool(preparation);
            self.queues.buffers.release(loan.buffer)?;
            rollback?;
        }
        Ok(missed)
    }
}

impl Backend {
    /// Publishes `packet` into the owner's installed pair with the device
    /// mutex held only to lend the pair out and take it back. None leaves the
    /// packet unpublished for the device-mutex path.
    pub(in crate::g17::runtime) fn render_direct(
        &self,
        packet: &Arc<Packet>,
        slot: u8,
        deferred: &mut PublicationBatch<'_>,
    ) -> Option<Result> {
        if packet.is_published()
            || packet.cancel_requested()
            || packet.completion.status().get() != 0
            || self.admission_open().is_err()
        {
            return None;
        }
        let lease = self.shared.preparations.try_enter().ok()?;
        let mut defer_lease = if deferred.can_defer_doorbell()
            && !deferred.has_pending_doorbell_for(crate::g17::job::Engine::Render)
        {
            self.shared.preparations.try_enter().ok()
        } else {
            None
        };
        let can_defer = deferred.can_defer_doorbell()
            && (deferred.has_pending_doorbell_for(crate::g17::job::Engine::Render)
                || defer_lease.is_some());
        let port = self.shared.port(&lease)?;
        if self.shared.crashed.load(Ordering::Acquire) || port.recovery_state().ok()? != 0 {
            return None;
        }
        // Full effort is applied by the device-mutex path when it is not already.
        let started = port.begin_direct_submission()?;
        let started_ns = started.started_ns();
        let mut direct = Some(started);
        self.shared.note_submitter();
        self.shared.note_gpu_activity_at(started_ns);
        match packet.completion.work_state().ok()?.acquire(crate::g17::job::Engine::Render) {
            Ok(_) => {}
            Err(error) if error == EBUSY => return None,
            Err(error) => return Some(Err(error)),
        }
        let m5 = packet.context.is_m5();
        let render_inputs = m5 || self.shared.firmware_render_barriers;
        let priority = packet.context.policy().priority();
        let generation = port.generation();
        let dev = self.shared.drm().ok()?;
        let mut direct_sources = if let Some(sources) = packet.completion.sources() {
            Some(self.resolve_direct_render_sources(port, generation, render_inputs, sources)?)
        } else {
            None
        };
        let mut loan = {
            let mut state = self.shared.state.lock();
            let firmware = (*state).as_deref_mut()?;
            if !lease.is_current() {
                return None;
            }
            match firmware.lend_render(slot, self.owner, packet, priority, generation) {
                Ok(Some(loan)) => loan,
                Ok(None) => return None,
                Err(error) => return Some(Err(error)),
            }
        };
        let mut activation = None;
        let mut recovery_started = false;
        let mut doorbell = DoorbellAction::new(can_defer);
        let result = (|| {
            let pair = loan.pair.as_mut().ok_or(EIO)?;
            let alloc = Allocator {
                dev: &dev,
                uat: &loan.uat,
                client: None,
            };
            pair.prepare(
                &alloc,
                packet,
                loan.addresses,
                self.backlog.load(Ordering::Acquire) as usize,
            )?;
            // The lent pair is this publisher's alone, and the resolved sources and loan are
            // local: gather their dependencies and allocate the holds before any port lock.
            // Every M5 compute publisher takes `m5_outer`, so it is held only from the outer
            // room observation through the publication below.
            let mut dependencies = pair.own_dependencies(self.owner, packet)?;
            loan.sibling.merge_into(&mut dependencies)?;
            dependencies.compute[..loan.compute_count]
                .copy_from_slice(&loan.compute[..loan.compute_count]);
            dependencies.compute_count = loan.compute_count;
            dependencies.fragment_compute[..loan.fragment_compute_count]
                .copy_from_slice(&loan.fragment_compute[..loan.fragment_compute_count]);
            dependencies.fragment_compute_count = loan.fragment_compute_count;
            dependencies.sibling_in_flight = loan.sibling_in_flight;
            if let Some((deps, is_render, count, _, _, _)) = &direct_sources {
                dependencies.input_sources[..*count].copy_from_slice(&deps[..*count]);
                dependencies.input_source_render[..*count].copy_from_slice(&is_render[..*count]);
                dependencies.input_source_count = *count;
            }
            let own_frag_qid = pair.qids()[1];
            let mut filtered_holds = match direct_sources.as_mut() {
                Some((_, _, _, qid_holds, _, _)) => {
                    let mut holds = KVec::with_capacity(qid_holds.len(), GFP_KERNEL)?;
                    for (qid, hold) in qid_holds.drain_all() {
                        if qid != own_frag_qid {
                            holds.push(hold, GFP_KERNEL)?;
                        }
                    }
                    Some(holds)
                }
                None => None,
            };
            let render = port.render_lock();
            if !lease.is_current() {
                return Err(EBUSY);
            }
            // Hazards against other pairs' renders, which publish under the render lock.
            if let Some(footprint) = packet.footprint.as_ref() {
                dependencies.hazard_count = self.admission.publication_barriers(
                    self.owner,
                    slot,
                    packet.order.sequence,
                    footprint,
                    packet.order.wait_through[0],
                    &mut dependencies.hazards,
                )?;
            }
            let m5_outer = m5.then(|| port.m5_outer_lock());
            let target = if let Some(guard) = m5_outer.as_ref() {
                let room = port.observe_m5_render_locked(guard, priority)?;
                DirectTarget::M5(room)
            } else {
                DirectTarget::Legacy(port.observe_render_room(&render, priority)?.ok_or(EBUSY)?)
            };
            let (events, doorbells) = deferred.split_direct();
            let mut host = DirectHost {
                backend: self,
                port,
                render: Some(render),
                m5_outer,
                target,
                generation,
                activation: None,
                doorbell,
                doorbells,
            };
            let result = pair.publish(
                packet.clone(),
                &dependencies,
                loan.lease,
                &mut host,
                &mut |event| events.push(event),
            );
            activation = host.activation;
            doorbell = host.doorbell;
            drop(host);
            if packet.is_published() {
                if let (Some(sources), Some((_, _, _, _, render_mask, waited_mask))) =
                    (packet.completion.sources(), direct_sources.take())
                {
                    for (idx, source) in sources.sources.iter().enumerate() {
                        if waited_mask & (1u64 << idx) != 0 {
                            source.submission.note_firmware_consumer();
                        }
                        if render_mask & (1u64 << idx) != 0 {
                            crate::g17::sync_input::note_render_source();
                        }
                    }
                    if let Some(holds) = filtered_holds.take() {
                        sources.set_holds(holds);
                    }
                    crate::g17::sync_input::note_published();
                }
            }
            result?;
            // A generation advance while lent means the commands belong to a closed epoch.
            if port.generation() != generation {
                return Err(EIO);
            }
            // If recovery started during publication while our preparation lease still held
            // the same generation, return_render() hands the published pair back before lease
            // drops so the existing recovery pass settles or replays it once without failing
            // an unrelated client's VM.
            if port.recovery_state()? != 0 {
                recovery_started = true;
            }
            Ok(())
        })();
        // The collector of the observation the return may owe, taken without waiting.
        let mut collector = None;
        let returned = {
            let mut state = self.shared.state.lock();
            match (*state).as_deref_mut() {
                Some(firmware) => {
                    let returned = firmware.return_render(slot, &mut loan, activation, packet);
                    // `return_render` restored `entry.pair` under the device mutex, so any
                    // subsequent event pass sees the published work in `render_in_flight()`.
                    direct.take();
                    let returned = match returned {
                        // A completion arrived while the pair was lent. The event pass it would
                        // request takes the device mutex from another CPU after this owner's
                        // next lend and finds the pair lent again: observe it here, in this
                        // hold, unless recovery, a crash or another borrower's observation
                        // leaves it to that pass.
                        Ok(true) => {
                            if !recovery_started
                                && lease.is_current()
                                && !self.shared.crashed.load(Ordering::Acquire)
                            {
                                collector = self.shared.render_collector.try_lock();
                            }
                            match collector.as_deref_mut() {
                                Some(batch) => firmware.observe_returned_render(slot, batch),
                                None => Ok(FastRenderOutcome::Fallback),
                            }
                            .map(|outcome| match outcome {
                                // Retired by the next pass's observation, like any completion.
                                FastRenderOutcome::Fallback => self.shared.queue_event_records(),
                                FastRenderOutcome::Rescan => self.shared.queue_poll(),
                                // If this synchronous retirement left no renders in flight,
                                // wake an idle check in case an earlier event pass saw the
                                // pair lent as active and left IDLE_WORK unarmed.
                                FastRenderOutcome::Done => {
                                    if !firmware.queues.render_in_flight() {
                                        self.shared.queue_idle(0);
                                    }
                                }
                                FastRenderOutcome::Idle => {}
                            })
                        }
                        Ok(false) => Ok(()),
                        Err(error) => Err(error),
                    };
                    let grow_ready = firmware.render_grow_ready();
                    drop(state);
                    // Fences signal off the device mutex, before another borrower can collect.
                    if let Some(batch) = collector.as_deref_mut() {
                        batch.finish();
                    }
                    drop(collector);
                    if grow_ready {
                        self.shared.queue_grow();
                    }
                    returned
                }
                // Shutdown joins every preparation lease before detaching the
                // session, so this cannot happen while `lease` is held.
                None => Err(ENODEV),
            }
        };
        self.shared.note_changed();
        drop(direct);
        let mut doorbell_err = None;
        if let Some(doorbells) = deferred.doorbells_mut() {
            if let Some(message) = doorbell.deferred {
                if recovery_started || returned.is_err() || result.is_err() {
                    drop(defer_lease.take());
                    if !recovery_started
                        && !self.shared.crashed.load(Ordering::Acquire)
                        && port.generation() == generation
                        && port.recovery_state().ok() == Some(0)
                    {
                        if let Err(error) = self.ring_inline_doorbell(
                            doorbells,
                            crate::g17::job::Engine::Render,
                            message,
                            generation,
                            || {
                                let res = port.notify(message);
                                if res.is_err() {
                                    self.shared.lose_device_quietly();
                                }
                                res
                            },
                        ) {
                            doorbell_err = Some(error);
                        }
                    } else {
                        self.flush_inline_doorbell_now(doorbells);
                    }
                } else if doorbells.matches(crate::g17::job::Engine::Render, message, generation) {
                    drop(defer_lease.take());
                } else if let Some(hold) = defer_lease.take() {
                    if let Err(error) = self.record_deferred_doorbell(
                        doorbells,
                        crate::g17::job::Engine::Render,
                        message,
                        generation,
                        hold,
                    ) {
                        doorbell_err = Some(error);
                    }
                } else if let Err(error) = self.ring_inline_doorbell(
                    doorbells,
                    crate::g17::job::Engine::Render,
                    message,
                    generation,
                    || {
                        let res = port.notify(message);
                        if res.is_err() {
                            self.shared.lose_device_quietly();
                        }
                        res
                    },
                ) {
                    doorbell_err = Some(error);
                }
            } else if recovery_started || returned.is_err() || result.is_err() || !can_defer {
                drop(defer_lease.take());
                if let Err(error) = self.flush_inline_doorbell_inner(doorbells) {
                    if doorbell_err.is_none() && !recovery_started {
                        doorbell_err = Some(error);
                    }
                }
            }
        }
        drop(defer_lease);
        drop(lease);
        if recovery_started {
            self.shared.queue_events();
        }
        if let Err(error) = returned {
            self.shared.lose_device_quietly();
            deferred.mark_direct_handled();
            return Some(Err(error));
        }
        match (result, doorbell_err) {
            (Ok(()), Some(error)) => {
                deferred.mark_direct_handled();
                Some(Err(error))
            }
            (Err(error), _)
                if (error == EAGAIN || error == EBUSY) && !packet.is_published() =>
            {
                None
            }
            (result, _) => {
                if result.is_ok() {
                    self.direct_slot.store(u32::from(slot), Ordering::Relaxed);
                }
                deferred.mark_direct_handled();
                Some(result)
            }
        }
    }
}
