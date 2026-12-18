// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! Scheduler callbacks and the off-lock fence boundary of a logical queue.

use super::{Backend, DeferredBatch, PerChannel, PublicationBatch, Uninstalled};
use crate::g17::{
    completion::Deferred,
    job::{self, Engine, Packet},
    queue::compute::Binding,
};
use core::sync::atomic::Ordering;
use kernel::{dma_fence::{Fence, RawDmaFence}, drm::sched, prelude::*, sync::Arc};

impl Backend {
    pub(super) fn release_backlog(&self, packet: &Packet) {
        if packet.take_backlog() {
            self.backlog_of(packet).fetch_sub(1, Ordering::AcqRel);
        }
    }

    pub(super) fn backlog_of(&self, packet: &Packet) -> &core::sync::atomic::AtomicU32 {
        match packet.engine() {
            Engine::Render => &self.backlog,
            Engine::Compute => &self.compute_backlog,
        }
    }

    fn stop_after_error(&self) {
        // Scheduler/fence callbacks never synchronously join builders or RTKit
        // receive work. The event worker performs the bounded runtime stop.
        self.shared.lose_device_quietly();
    }

    fn rollback_unpublished_compute(&self) -> Result {
        // No outer preparation lease survives compute_packet's return. Hold a
        // fresh epoch through alias destruction so recovery can join this work.
        loop {
            let lease = self.shared.preparations.enter(false)?;
            let mut retired: PerChannel<Uninstalled> = Default::default();
            let mut bindings: PerChannel<Binding> = Default::default();
            let mut state = self.shared.state.lock();
            let firmware = state.as_deref_mut().ok_or(ENODEV)?;
            if !lease.is_current() { drop(state); drop(lease); continue; }
            let result = firmware.queues.rollback_unpublished_compute(
                self.owner, &self.context, &mut retired, &mut bindings);
            drop(state);
            // Off-lock, and after a failure too: no cancelled queue's reservation stays behind.
            drop(bindings);
            let finished = self.finish_retired_compute(&mut retired);
            self.shared.channels.notify();
            self.shared.queue_events();
            return result.and(finished);
        }
    }

    /// Complete all failure fanout before signalling this packet's unpublished
    /// error. Visible failures keep the engine's retained owner through a witness.
    pub(super) fn finish_publication(
        &self,
        packet: &Arc<Packet>,
        result: Result,
        deferred: &mut PublicationBatch<'_>,
    ) -> Result<Fence> {
        if let Err(error) = result {
            if [EIO, ETIMEDOUT, ENODEV].contains(&error) || packet.completion.status().get() != 0 {
                <Self as job::Backend>::fail_vm(self, error);
            }
            deferred.finish_batch();
            if !packet.is_published() {
                if packet.engine() == Engine::Compute {
                    if self.rollback_unpublished_compute().is_err() {
                        self.stop_after_error();
                    }
                }
                packet.completion.fail_unpublished(error);
            }
            Err(error)
        } else {
            deferred.finish_batch();
            Ok(packet.completion.scheduler_fence())
        }
    }

    /// Same settlement contract as [`Self::finish_publication`] for inline ioctl
    /// publishers, without cloning and immediately dropping the scheduler fence.
    #[inline]
    pub(super) fn finish_publication_inline(
        &self,
        packet: &Arc<Packet>,
        result: Result,
        deferred: &mut PublicationBatch<'_>,
    ) -> Result {
        if result.is_ok() && deferred.is_untouched() {
            return Ok(());
        }
        self.finish_publication_inline_cold(packet, result, deferred)
    }

    #[cold]
    #[inline(never)]
    fn finish_publication_inline_cold(
        &self,
        packet: &Arc<Packet>,
        result: Result,
        deferred: &mut PublicationBatch<'_>,
    ) -> Result {
        if let Err(error) = result {
            if [EIO, ETIMEDOUT, ENODEV].contains(&error) || packet.completion.status().get() != 0 {
                <Self as job::Backend>::fail_vm(self, error);
            }
            deferred.finish_batch();
            if !packet.is_published() {
                if packet.engine() == Engine::Compute {
                    if self.rollback_unpublished_compute().is_err() {
                        self.stop_after_error();
                    }
                }
                packet.completion.fail_unpublished(error);
            }
            Err(error)
        } else {
            deferred.finish_batch();
            Ok(())
        }
    }

    fn release_queue(&self) -> Result {
        // A builder may own only an off-lock reservation when close arrives.
        // Record intent before scanning queues; every later install/rearm checks it.
        self.closed.store(true, Ordering::Release);
        self.hold_claim(None);
        self.release_outer(Engine::Compute);
        self.release_outer(Engine::Render);
        let mut state = self.shared.state.lock();
        // The client closes its queue itself now (see `Context::held_by_open_client`).
        self.context.note_open_client(false);
        let Some(firmware) = (*state).as_deref_mut() else {
            return Ok(());
        };
        // A pair of this context that holds guilty work counts for a kill from this close on
        // (`Pair::guilty_for_kill`). Only the first close counts: the kernel
        // may have closed this queue on its client's behalf already (`Firmware::close_failed_owners`),
        // and its teardown entry may be released and reclaimed since. Closing it again would
        // release its scheduler twice.
        let mut retained = false;
        if !self.context.is_closed() {
            // Retain a published scheduler before a never-kicked physical graph is
            // removed. The teardown entry owns its root until control consumption.
            retained = firmware
                .queues
                .teardown
                .close(&self.context, super::now_ns())?;
            // Only now: a close that could not reserve its teardown entry is redone by the next.
            self.context.note_closed(firmware.recovery.generation());
            firmware.queues.release_compute(self.owner)?;
            firmware.queues.release_render(self.owner)?;
            // The armed release holds the owner's pairs from every other owner until it is
            // consumed. Hold them before admission releases the owner: admission does not take
            // the device mutex, so a slot released first could be taken in between.
            firmware.queues.sync_render_holds();
            firmware.queues.admission.release_owner(self.owner);
        }
        // Its spare compute backing is freed; what its queues hold is no longer kept for it.
        let reserve = firmware.queues.close_reserve(self.owner);
        drop(state);
        drop(reserve);
        // Both schedulers are gone, so the firmware cannot see a context it has not seen yet.
        // Its identities return with the queue's admission, not after the jobs that the
        // closing entities cancelled: those wait for their inputs before they are freed.
        if !retained {
            self.context.release_unpublished();
        }
        // Its idle channel, or its slot and never-published QID, is free.
        self.shared.channels.notify();
        self.shared.queue_events();
        Ok(())
    }
}

impl job::InlineDoorbellBackend for Backend {
    type InlineDoorbell = super::InlineDoorbell;

    fn begin_inline_doorbells(&self) -> Self::InlineDoorbell {
        super::InlineDoorbell::new()
    }

    fn flush_inline_doorbell(&self, doorbells: &mut Self::InlineDoorbell) -> Result {
        self.flush_inline_doorbell_finish(doorbells)
    }
}

impl job::Backend for Backend {
    fn creator_cluster_scheduling(&self) -> bool {
        self.shared.pin_scheduler_cluster()
    }
    fn host_producer_waits(&self) -> bool {
        self.shared.m5_board.is_some_and(|board| !board.g17d_forms() && !board.firmware_cross_waits())
    }
    fn firmware_sources_need_visible_completion(&self) -> bool {
        self.shared.m5_board.is_some_and(|board| board.firmware_cross_waits())
    }
    fn firmware_render_sources(&self) -> bool {
        // M5 and T6041 queues of one VM share a single UAT execution context via exec_share
        // (execution_share_id() != 0), keeping fragment writes cache-coherent with compute
        // consumers in the same execution share across firmware kick barriers. Consumers still
        // verify matching non-zero execution_share_id (same_execution) before converting or
        // emitting any render firmware wait.
        (self.shared.m5_board.is_some_and(|board| board.firmware_cross_waits())
            || self.shared.firmware_render_barriers)
            && self.context.execution_share_id() != 0
    }
    fn firmware_render_consumers(&self) -> bool {
        // M5 and T6041 render tiling kicks accept explicit cross-QID firmware barriers directly in
        // KickEntry without completion-wait records. Gate on M5 boards supporting
        // firmware_cross_waits() or SoCs with firmware_render_barriers enabled, plus an active
        // per-VM shared UAT execution context (execution_share_id() != 0) so producer and consumer
        // share one cache-tag domain.
        (self.shared.m5_board.is_some_and(|board| board.firmware_cross_waits())
            || self.shared.firmware_render_barriers)
            && self.context.execution_share_id() != 0
    }
    fn fence_queue(&self) -> Arc<kernel::workqueue::OwnedQueue> {
        self.shared.fence_queue()
    }
    fn render_pairs(&self) -> u32 {
        u32::from(self.pairs)
    }
    fn render_depth(&self) -> u32 {
        u32::from(self.render_depth)
    }
    fn input_sources(&self, inputs: &crate::g17::sync_input::CollectedInputs)
        -> Option<Arc<crate::g17::sync_input::Sources>>
    {
        use crate::g17::{fence, sync_input};
        use sync_input::{refuse, Refusal};
        let count = inputs.len();
        if count == 0 {
            return None;
        }
        let mut heads = KVec::with_capacity(count, GFP_KERNEL).ok()?;
        let mut sources: KVec<sync_input::Source> = KVec::with_capacity(count, GFP_KERNEL).ok()?;
        let mut source_keys: KVec<Option<(u64, u64)>> = KVec::with_capacity(count, GFP_KERNEL).ok()?;
        let mut coalesced_errors: KVec<Arc<fence::Submission>> = KVec::new();
        let mut publication_waits = KVec::new();
        let mut unchecked: KVec<usize> = KVec::with_capacity(count.min(8), GFP_KERNEL).ok()?;
        let mut chain = sync_input::Chain::new();
        let mut kept_host = false;
        let lease = self.shared.preparations.try_enter().ok();
        let port_epoch = lease.as_ref().and_then(|lease| {
            let port = self.shared.port(lease)?;
            if self.shared.crashed.load(Ordering::Acquire) || port.recovery_state().ok()? != 0 {
                return None;
            }
            Some(port.generation())
        });
        for item in inputs.iter() {
            let input = &item.head;
            let Some(leaves) = item.leaves.as_deref() else {
                let status = job::fence_status(input);
                if status > 0 { continue; }
                if status < 0 { return refuse(Refusal::Failed); }
                sync_input::note_refusal(Refusal::Collect);
                kept_host = true;
                continue;
            };
            let mut input_converted = false;
            let mut input_retained: KVec<Fence> = KVec::new();
            for leaf in &*leaves {
                let leaf_status = if leaf.status < 0 {
                    leaf.status
                } else {
                    // SAFETY: `leaf` owns a live `dma_fence` reference inside `inputs`.
                    unsafe { sync_input::fence_status_raw(leaf.fence) }
                };
                if leaf_status > 0 { continue; }
                if leaf_status < 0 { return refuse(Refusal::Failed); }
                // SAFETY: Collection owns each leaf until this lookup finishes.
                let Some(submission) = (unsafe { fence::exported_source_raw(leaf.fence) }) else {
                    // SAFETY: As above.
                    sync_input::note_refusal(unsafe { fence::exported_refusal_raw(leaf.fence) });
                    if input_retained.push(leaf.clone_fence(), GFP_KERNEL).is_err() {
                        return refuse(Refusal::Collect);
                    }
                    continue;
                };
                // `retired` is set when the source's last member retires on the GPU, which can
                // precede its public completion: a member still behind a predecessor's host
                // timestamp publication completes only after it. Such a source is chained below.
                let retired = match submission.source_status() {
                    Ok(retired) => retired,
                    Err(_) => return refuse(Refusal::Failed),
                };
                if sync_input::retired_source_complete(retired, || submission.has_pending_publication()) {
                    continue;
                }
                if !submission.same_vm(self.context.status()) {
                    sync_input::note_refusal(Refusal::OtherVm);
                    if input_retained.push(leaf.clone_fence(), GFP_KERNEL).is_err() {
                        return refuse(Refusal::Collect);
                    }
                    continue;
                }
                if !submission.render_execution_compatible(self.context.execution_share_id()) {
                    sync_input::note_refusal(Refusal::ProducerRender);
                    if input_retained.push(leaf.clone_fence(), GFP_KERNEL).is_err() {
                        return refuse(Refusal::Collect);
                    }
                    continue;
                }
                // Hop C Stage C2: a source still behind a pending host timestamp publication of
                // its queue converts too. The consumer's publication is chained behind the
                // source's pending publications (fence order and inherited failures), and a
                // query-reading consumer waits on the host for their timestamp writers only
                // (`queue::Queue::enqueue`). Chaining fails only while the source's enqueue may
                // still attach publications, or on allocation failure: keep the host wait then.
                if submission.has_pending_publication() {
                    let chained = chain.add(&submission);
                    if submission.source_status().is_err() {
                        return refuse(Refusal::Failed);
                    }
                    if chained.is_err() {
                        sync_input::note_refusal(Refusal::ProducerPending);
                        if input_retained.push(leaf.clone_fence(), GFP_KERNEL).is_err() {
                            return refuse(Refusal::Collect);
                        }
                        continue;
                    }
                }
                // Fast path: same submission Arc already collected.
                if sources
                    .iter()
                    .any(|known| Arc::ptr_eq(&known.submission, &submission))
                    || coalesced_errors
                        .iter()
                        .any(|known| Arc::ptr_eq(known, &submission))
                {
                    input_converted = true;
                    continue;
                }
                let pub_key =
                    port_epoch.and_then(|epoch| submission.published_order_key_for(epoch));
                let published_fast = retired
                    || pub_key.is_some()
                    || port_epoch.is_some_and(|epoch| submission.has_published_epoch(epoch));
                let coalesced = match sync_input::coalesce_source(
                    &mut sources,
                    &mut source_keys,
                    &mut coalesced_errors,
                    submission,
                    pub_key,
                ) {
                    Ok(coalesced) => coalesced,
                    Err(error) if error == ENOSPC => {
                        sync_input::note_refusal(Refusal::Collect);
                        if input_retained.push(leaf.clone_fence(), GFP_KERNEL).is_err() {
                            return refuse(Refusal::Collect);
                        }
                        continue;
                    }
                    Err(_) => return refuse(Refusal::Collect),
                };
                input_converted = true;
                match coalesced {
                    sync_input::Coalesce::Duplicate | sync_input::Coalesce::Coalesced => continue,
                    sync_input::Coalesce::Insert => {
                        if !published_fast && unchecked.push(sources.len() - 1, GFP_KERNEL).is_err() {
                            return refuse(Refusal::Collect);
                        }
                    }
                }
            }
            if input_converted {
                if heads.push(input.clone(), GFP_KERNEL).is_err() {
                    return refuse(Refusal::Collect);
                }
                if !input_retained.is_empty() {
                    kept_host = true;
                    for fence in input_retained {
                        if publication_waits.push(fence, GFP_KERNEL).is_err() {
                            return refuse(Refusal::Collect);
                        }
                    }
                }
            } else if !input_retained.is_empty() {
                kept_host = true;
            }
        }
        drop(lease);
        if sources.is_empty() { return None; }
        if !unchecked.is_empty() {
            // Hoist the device mutex outside the leaf loop when any source was not already
            // confirmed via the lock-free `PublishedSource` snapshot.
            let state = self.shared.state.lock();
            let Some(firmware) = state.as_deref() else { return refuse(Refusal::Recovery) };
            if self.shared.crashed.load(Ordering::Acquire)
                || firmware.recovery.pending()
                || crate::g17::recovery::Memory::recovery_state(&firmware.init).ok() != Some(0)
            {
                return refuse(Refusal::Recovery);
            }
            let generation = firmware.recovery.generation();
            for idx in unchecked {
                let submission = &sources[idx].submission;
                let needed = usize::from(submission.unretired_members());
                // Every unretired member of the source (compute channels and/or render pairs)
                // must be active in this epoch before the consumer can publish without a
                // scheduler wait on the producer's scheduled fence(s).
                let published = needed != 0 && {
                    let compute_found: usize = firmware
                        .queues
                        .compute
                        .iter()
                        .flatten()
                        .filter_map(|entry| entry.queue.as_deref())
                        .map(|queue| {
                            queue.count_input_sources(submission, self.context.status(), generation)
                        })
                        .sum();
                    let render_found = firmware.queues.render.count_render_input_sources(
                        submission, self.context.status(), generation);
                    compute_found + render_found >= needed
                };
                if !published {
                    match submission.source_status() {
                        Ok(true) => continue,
                        Ok(false) => {}
                        Err(_) => return refuse(Refusal::Failed),
                    }
                    // The existing scheduler fence(s) become ready after actual
                    // publication, not GPU completion. No binding loan or
                    // consumer hardware capacity is acquired while waiting.
                    let Some(ready_pair) = submission.ready_fences() else {
                        return refuse(Refusal::Unscheduled);
                    };
                    for ready in ready_pair.into_iter().flatten() {
                        if publication_waits.push(ready, GFP_KERNEL).is_err() {
                            return refuse(Refusal::Collect);
                        }
                    }
                }
            }
        }
        if kept_host {
            sync_input::note_partial();
        }
        sync_input::Sources::new(heads, sources, coalesced_errors, publication_waits, chain).ok()
    }

    fn render_input_sources(&self, inputs: &crate::g17::sync_input::CollectedInputs)
        -> Option<Arc<crate::g17::sync_input::Sources>>
    {
        use crate::g17::{fence, queue::render::RENDER_INPUT_SOURCES_MAX, sync_input};
        use sync_input::{refuse, Refusal};
        let consumer_share = self.context.execution_share_id();
        if !self.firmware_render_consumers() || consumer_share == 0 {
            return refuse(Refusal::ConsumerRender);
        }
        let count = inputs.len();
        if count == 0 {
            return None;
        }
        let mut heads = KVec::with_capacity(count, GFP_KERNEL).ok()?;
        let mut sources: KVec<sync_input::Source> = KVec::with_capacity(count, GFP_KERNEL).ok()?;
        let mut source_keys: KVec<Option<(u64, u64)>> = KVec::with_capacity(count, GFP_KERNEL).ok()?;
        let mut coalesced_errors: KVec<Arc<fence::Submission>> = KVec::new();
        let mut publication_waits = KVec::new();
        let mut unchecked: KVec<usize> = KVec::with_capacity(count.min(8), GFP_KERNEL).ok()?;
        let mut chain = sync_input::Chain::new();
        let mut member_budget: usize = 0;
        let mut kept_host = false;
        let lease = self.shared.preparations.try_enter().ok();
        let port_epoch = lease.as_ref().and_then(|lease| {
            let port = self.shared.port(lease)?;
            if self.shared.crashed.load(Ordering::Acquire) || port.recovery_state().ok()? != 0 {
                return None;
            }
            Some(port.generation())
        });
        for item in inputs.iter() {
            let input = &item.head;
            let Some(leaves) = item.leaves.as_deref() else {
                let status = job::fence_status(input);
                if status > 0 { continue; }
                if status < 0 { return refuse(Refusal::Failed); }
                sync_input::note_refusal(Refusal::Collect);
                kept_host = true;
                continue;
            };
            let mut input_converted = false;
            let mut input_retained: KVec<Fence> = KVec::new();
            for leaf in &*leaves {
                let leaf_status = if leaf.status < 0 {
                    leaf.status
                } else {
                    // SAFETY: `leaf` owns a live `dma_fence` reference inside `inputs`.
                    unsafe { sync_input::fence_status_raw(leaf.fence) }
                };
                if leaf_status > 0 { continue; }
                if leaf_status < 0 { return refuse(Refusal::Failed); }
                // SAFETY: Collection owns each leaf until this lookup finishes.
                let Some(submission) = (unsafe { fence::exported_source_raw(leaf.fence) }) else {
                    // SAFETY: As above.
                    sync_input::note_refusal(unsafe { fence::exported_refusal_raw(leaf.fence) });
                    if input_retained.push(leaf.clone_fence(), GFP_KERNEL).is_err() {
                        return refuse(Refusal::Collect);
                    }
                    continue;
                };
                // `retired` is set when the source's last member retires on the GPU, which can
                // precede its public completion: a member still behind a predecessor's host
                // timestamp publication completes only after it. Such a source is chained below.
                let retired = match submission.source_status() {
                    Ok(retired) => retired,
                    Err(_) => return refuse(Refusal::Failed),
                };
                if sync_input::retired_source_complete(retired, || submission.has_pending_publication()) {
                    continue;
                }
                if !submission.same_vm(self.context.status()) {
                    sync_input::note_refusal(Refusal::OtherVm);
                    if input_retained.push(leaf.clone_fence(), GFP_KERNEL).is_err() {
                        return refuse(Refusal::Collect);
                    }
                    continue;
                }
                if !submission.shares_execution(consumer_share) {
                    sync_input::note_refusal(Refusal::ConsumerRender);
                    if input_retained.push(leaf.clone_fence(), GFP_KERNEL).is_err() {
                        return refuse(Refusal::Collect);
                    }
                    continue;
                }
                // Hop C Stage C2: a source still behind a pending host timestamp publication of
                // its queue converts too. The consumer's publication is chained behind the
                // source's pending publications (fence order and inherited failures), and a
                // query-reading consumer waits on the host for their timestamp writers only
                // (`queue::Queue::enqueue`). Chaining fails only while the source's enqueue may
                // still attach publications, or on allocation failure: keep the host wait then.
                if submission.has_pending_publication() {
                    let chained = chain.add(&submission);
                    if submission.source_status().is_err() {
                        return refuse(Refusal::Failed);
                    }
                    if chained.is_err() {
                        sync_input::note_refusal(Refusal::ProducerPending);
                        if input_retained.push(leaf.clone_fence(), GFP_KERNEL).is_err() {
                            return refuse(Refusal::Collect);
                        }
                        continue;
                    }
                }
                // Fast path: same submission Arc already collected.  Skip the
                // full resolution (pub_key, budget, coalesce) for repeat leaves.
                if sources
                    .iter()
                    .any(|known| Arc::ptr_eq(&known.submission, &submission))
                    || coalesced_errors
                        .iter()
                        .any(|known| Arc::ptr_eq(known, &submission))
                {
                    input_converted = true;
                    continue;
                }
                let pub_key =
                    port_epoch.and_then(|epoch| submission.published_order_key_for(epoch));
                let published_fast = retired
                    || pub_key.is_some()
                    || port_epoch.is_some_and(|epoch| submission.has_published_epoch(epoch));
                let members = usize::from(submission.source_members()).max(1);
                let already_present = pub_key.is_some_and(|(key, _)| {
                    source_keys
                        .iter()
                        .any(|existing| existing.is_some_and(|(k, _)| k == key))
                });
                if !already_present && member_budget.saturating_add(members) > RENDER_INPUT_SOURCES_MAX {
                    sync_input::note_refusal(Refusal::Collect);
                    if input_retained.push(leaf.clone_fence(), GFP_KERNEL).is_err() {
                        return refuse(Refusal::Collect);
                    }
                    continue;
                }
                let coalesced = match sync_input::coalesce_source(
                    &mut sources,
                    &mut source_keys,
                    &mut coalesced_errors,
                    submission,
                    pub_key,
                ) {
                    Ok(coalesced) => coalesced,
                    Err(error) if error == ENOSPC => {
                        sync_input::note_refusal(Refusal::Collect);
                        if input_retained.push(leaf.clone_fence(), GFP_KERNEL).is_err() {
                            return refuse(Refusal::Collect);
                        }
                        continue;
                    }
                    Err(_) => return refuse(Refusal::Collect),
                };
                input_converted = true;
                match coalesced {
                    sync_input::Coalesce::Duplicate | sync_input::Coalesce::Coalesced => continue,
                    sync_input::Coalesce::Insert => {
                        member_budget += members;
                        if !published_fast && unchecked.push(sources.len() - 1, GFP_KERNEL).is_err() {
                            return refuse(Refusal::Collect);
                        }
                    }
                }
            }
            if input_converted {
                if heads.push(input.clone(), GFP_KERNEL).is_err() {
                    return refuse(Refusal::Collect);
                }
                if !input_retained.is_empty() {
                    kept_host = true;
                    for fence in input_retained {
                        if publication_waits.push(fence, GFP_KERNEL).is_err() {
                            return refuse(Refusal::Collect);
                        }
                    }
                }
            } else if !input_retained.is_empty() {
                kept_host = true;
            }
        }
        drop(lease);
        if sources.is_empty() { return None; }
        if !unchecked.is_empty() {
            let state = self.shared.state.lock();
            let Some(firmware) = state.as_deref() else { return refuse(Refusal::Recovery) };
            if self.shared.crashed.load(Ordering::Acquire)
                || firmware.recovery.pending()
                || crate::g17::recovery::Memory::recovery_state(&firmware.init).ok() != Some(0)
            {
                return refuse(Refusal::Recovery);
            }
            let generation = firmware.recovery.generation();
            for idx in unchecked {
                let submission = &sources[idx].submission;
                let needed = usize::from(submission.unretired_members());
                let published = needed != 0 && {
                    let compute_found: usize = firmware
                        .queues
                        .compute
                        .iter()
                        .flatten()
                        .filter_map(|entry| entry.queue.as_deref())
                        .map(|queue| {
                            queue.count_input_sources(submission, self.context.status(), generation)
                        })
                        .sum();
                    let render_found = firmware.queues.render.count_render_input_sources(
                        submission, self.context.status(), generation);
                    compute_found + render_found >= needed
                };
                if !published {
                    match submission.source_status() {
                        Ok(true) => continue,
                        Ok(false) => {}
                        Err(_) => return refuse(Refusal::Failed),
                    }
                    let Some(ready_pair) = submission.ready_fences() else {
                        return refuse(Refusal::Unscheduled);
                    };
                    for ready in ready_pair.into_iter().flatten() {
                        if publication_waits.push(ready, GFP_KERNEL).is_err() {
                            return refuse(Refusal::Collect);
                        }
                    }
                }
            }
        }
        if kept_host {
            sync_input::note_partial();
        }
        sync_input::Sources::new(heads, sources, coalesced_errors, publication_waits, chain).ok()
    }

    fn feed(&self) -> Option<Arc<crate::g17::feed::Feed>> {
        Some(self.shared.feed.clone())
    }

    fn supports_submission(&self) -> bool {
        self.shared.submission_enabled
    }

    fn supports_engine(&self, engine: crate::g17::job::Engine) -> bool {
        !self.shared.firmware_test || engine == crate::g17::job::Engine::Compute
    }

    fn prepare_command(&self, command: &mut crate::g17::command::Validated) -> Result {
        use crate::g17::command::Validated;
        let Some(policy) = self.shared.render_policy else { return Ok(()) };
        let priority = self.context.policy().priority();
        // Refuse unrepresentable scratch before reserving pools or queueing work.
        let gen1 = self.shared.m5_board.is_some_and(|board| board.g17p_regs());
        match command {
            Validated::Render { pass, resources, plan, .. } => {
                if gen1 {
                    if let Some(stages) = resources.as_deref().and_then(|p| p.stage_scs_ref()) {
                        for stage in stages {
                            stage.scratch.gen1(stage.auxiliary_allocation)?;
                            stage.intersection.register_words(true)?;
                        }
                    }
                }
                *plan = Some(
                    if self.shared.m5_board.is_some_and(|board| board.default_render_resources()) {
                        policy.plan_with_pass_floor(resources.as_deref(), pass, priority)?
                    } else {
                        let programs = resources.as_deref().ok_or(EINVAL)?;
                        policy.plan(programs, priority)?
                    },
                );
                // The M5 target layout refuses the passes the M5 path cannot run. Derive it
                // here, so that SUBMIT returns the refusal before anything is queued, and keep
                // the window its pairs reserve for choosing their count (`render_pairs`).
                let (_, window) =
                    crate::g17::queue::render::m5_render_submission::layout_and_window(
                        command, self.shared.clusters, self.shared.variant.programs,
                        self.shared.m5_board)?;
                if let Validated::Render { pair_window, .. } = command {
                    *pair_window = window;
                }
            }
            Validated::Compute {
                resources, plan, m5_scratch, cdm_auxiliary_allocation, intersections, ..
            } => {
                if gen1 {
                    m5_scratch.gen1(*cdm_auxiliary_allocation)?;
                    if let Some(tables) = intersections {
                        tables.m5.register_words(true)?;
                    }
                }
                if let Some(programs) = resources {
                    *plan = Some(policy.plan_compute_scs(programs, priority, m5_scratch.layout(),
                        *cdm_auxiliary_allocation)?);
                } else if m5_scratch.enabled() {
                    // SCS needs the dispatch storage declarations to size its pool.
                    return Err(EINVAL);
                }
            }
        }
        Ok(())
    }

    fn render_scs_blocks(&self, pages: [u16; 2]) -> Result<usize> {
        crate::g17::fw::render_rt::required_blocks(
            self.shared.active_cores,
            self.shared.clusters,
            pages,
            self.pairs,
        )
    }

    fn ensure_compute(&self, command: &crate::g17::command::Validated) -> Result {
        // A reverse timeline chain must be submitted before the host signal.
        // Validate here, but do not consume physical capacity behind unsignalled
        // DRM dependencies. compute_packet admits it when the job can run.
        // What its publication would allocate is allocated now, so a refusal is this SUBMIT's.
        self.compute_capacity(command).and_then(|required| self.provision_compute(required))
    }

    fn provision_render(&self) -> Result<Option<crate::g17::freelist::RenderClaim>> {
        self.provision_render_pool()
    }

    fn claim_render(&self) -> Option<crate::g17::freelist::RenderClaim> {
        (!self.context.is_m5()).then(|| self.context.render_claim())
    }

    fn fail_vm(&self, error: Error) {
        self.context.status().record(error);
        let mut deferred = match DeferredBatch::worker() {
            Ok(batch) => batch,
            Err(_) => {
                self.stop_after_error();
                return;
            }
        };
        let result = (|| {
            let mut state = self.shared.state.lock();
            let Some(firmware) = (*state).as_deref_mut() else {
                return Ok(());
            };
            // Final observations win over this VM's terminal fanout.
            firmware.scan_compute(None, &mut deferred)?;
            firmware.settle_render_vm(self.context.status(), error, &mut deferred)?;
            firmware
                .queues
                .fail_compute_vm(self.context.status(), error, &mut deferred)
        })();
        deferred.finish();
        if result.is_err() {
            self.stop_after_error();
        }
    }

    fn release_owner(&self) {
        if self.release_queue().is_err() {
            self.stop_after_error();
        }
    }

    /// Firmware kick parents order the same engine. Explicit cross-engine and
    /// input dependencies were already attached to the DRM scheduled job.
    /// Compute and render admission wait for their shared capacity here, as a
    /// fence.
    fn prepare(&self, packet: &Arc<Packet>) -> Option<Fence> {
        let capacity = match packet.engine() {
            Engine::Compute => self.prepare_compute(packet),
            Engine::Render => self.admit_render(packet),
        };
        // Capacity first: a command is held for ray-traversal work only once it could run.
        capacity.or_else(|| self.traversal_admission(packet))
    }

    fn publish(&self, packet: Arc<Packet>) -> Result<Fence> {
        if let Some(result) = packet.early_result() {
            return result.map(|()| packet.completion.scheduler_fence());
        }
        let mut deferred = self.publication_batch();
        let result = if !packet.begin_publication() {
            Err(ECANCELED)
        } else if packet.completion.status().get() != 0 {
            Err(EIO)
        } else {
            match packet.engine() {
                Engine::Compute => self.compute_packet(&packet, &mut deferred),
                Engine::Render => self.render_packet(&packet, &mut deferred),
            }
        };
        if packet.engine() == Engine::Compute {
            self.hold_claim(None);
        }
        self.release_outer(packet.engine());
        self.release_backlog(&packet);
        self.finish_publication(&packet, result, &mut deferred)
    }

    fn timed_out(&self, packet: Arc<Packet>, again: bool) -> sched::Status {
        // A packet still in publication, for example waiting for capacity or
        // for its render pair's graph, has nothing visible to firmware and may
        // not even have an installed pair. Its publisher owns its bounded wait
        // and result, and it keeps its place in the backlog so that a later
        // dependency-free command is not published from its ioctl ahead of it.
        // It is not a hang and does not count towards the timeout storm limit.
        if !packet.is_published() {
            return sched::Status::NoHang;
        }
        self.release_backlog(&packet);
        if self.shared.watchdog_timeout(again) { return sched::Status::NoHang; }
        let result = match packet.engine() {
            Engine::Compute => self.timeout_compute(&packet),
            Engine::Render => self.timeout_render(&packet),
        };
        if result.is_err() {
            self.stop_after_error();
        }
        sched::Status::NoHang
    }

    fn cancel(&self, packet: Arc<Packet>) {
        self.release_backlog(&packet);
        if packet.engine() == Engine::Compute {
            self.hold_claim(None);
        }
        self.release_outer(packet.engine());
        if packet.request_cancel() {
            Deferred::Unpublished(packet.completion.clone(), ECANCELED).finish();
            return;
        }
        let result = match packet.engine() {
            Engine::Compute => self.cancel_compute(&packet),
            Engine::Render => self.cancel_render(&packet),
        };
        if result.is_err() {
            self.stop_after_error();
        }
        // drm_sched frees the job as soon as this returns while the job's
        // completion callback is still on its scheduler fence, so the fence
        // must be signalled by now even when the queue could not settle the
        // packet (a busy or failed runtime, a settle racing another queue's
        // timeout). A completion its physical queue still owns keeps the VM
        // pinned until the queue retires it; that later completion is a no-op.
        if !packet.completion.signalled() {
            packet.completion.fail_while_owned(ECANCELED);
        }
        // Another thread may have claimed the completion and not yet signalled.
        let fence = packet.completion.scheduler_fence();
        // SAFETY: the retained fence stays alive across this bounded wait,
        // which holds no device lock.
        unsafe {
            kernel::bindings::dma_fence_wait_timeout(
                fence.raw(),
                false,
                kernel::time::msecs_to_jiffies(1000) as _,
            )
        };
    }

    /// Says why the watchdog gave up on a published command, which the client's lost device
    /// alone does not. The first few of a boot report; the rest would repeat them.
    fn gave_up(&self, packet: &Arc<Packet>, why: &crate::g17::timeout::GaveUp) {
        static REPORTED: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
        if !packet.is_published() || REPORTED.fetch_add(1, Ordering::Relaxed) >= 8 {
            return;
        }
        dev_warn!(self.shared.dev.as_ref(),
            "G17: watchdog gave up on a {} command of owner {}: {}\n",
            match packet.engine() { Engine::Compute => "compute", Engine::Render => "render" },
            self.owner, why);
    }

    /// Not on M5: there a job that does not finish within its watchdog interval is renewed only
    /// while work published after it keeps retiring ([`crate::g17::timeout::overtaken`]), not
    /// because any other work retired recently; otherwise it fails then, and its compute kill
    /// follows the first expiry.
    fn renews_shared(&self) -> bool {
        let state = self.shared.state.lock();
        (*state).as_deref().is_none_or(|firmware| !firmware.init.is_m5())
    }

    fn long_job_beside(&self, _packet: &Arc<Packet>) -> bool {
        let state = self.shared.state.lock();
        let Some(firmware) = (*state).as_deref() else {
            return false;
        };
        firmware.queues.compute.iter().flatten()
            .filter_map(|entry| entry.queue.as_deref())
            .any(|other| other.owner() != Some(self.owner) && other.long_job_running())
    }

    fn defer_timeout(&self, packet: &Arc<Packet>, renewals: u8, excused: u32)
        -> crate::g17::timeout::Decision {
        if packet.engine() == Engine::Compute {
            return self.defer_compute_timeout(packet, renewals, excused);
        }
        use crate::g17::timeout::{self, Decision};
        // As for compute, a final retirement pass precedes the attribution, and all completion
        // callbacks run after releasing the device mutex. Without a collector the attribution
        // goes ahead without that pass, as it did before it existed.
        let mut deferred = DeferredBatch::worker().ok();
        let result = (|| -> Result<Decision> {
            let mut state = self.shared.state.lock();
            let Some(firmware) = (*state).as_deref_mut() else {
                return Ok(Decision::Own);
            };
            if let Some(deferred) = deferred.as_mut() {
                firmware.scan_renders(deferred)?;
            }
            if packet.completion.retirement_queued() {
                return Ok(Decision::Retire);
            }
            if let Some((older, own)) = self.behind_own_head(packet, &firmware.init, renewals) {
                if renewals == 0 {
                    dev_info!(self.shared.dev.as_ref(),
                        "Render watchdog owner={} behind its context's older node {:#x} (own {:#x}); the firmware progresses: renewed\n",
                        self.owner, older, own);
                }
                return Ok(Decision::Defer);
            }
            // Queued retirements already returned `Decision::Retire` above, so only
            // borrowed-graph deferrals reach the renewal bound here (`defer_render_timeout`'s
            // `retirement_queued()` guard still serves `timeout_render`).
            if timeout::transaction_grace(renewals)
                && firmware.queues.defer_render_timeout(packet, ETIMEDOUT)
            {
                return Ok(Decision::Defer);
            }
            let excuse = timeout::Excuse { used: excused, limit: timeout::excuse_limit(
                crate::module_parameters::compute_timeout_max_ms.value()) };
            let verdict = firmware.queues.render_timeout_decision(packet, renewals, excuse);
            // Nothing retires a render in attribution: one whose stamps lag retires on its pass
            // record in `scan_renders()` once its stamp wait expires, or when failed
            // (`fail_render_packet`).
            let decision = match verdict.map(|verdict| verdict.decision) {
                None | Some(Decision::Retire) => Decision::Own,
                Some(decision) => decision,
            };
            // As compute does: work still blocked behind another VM's older unfinished work
            // after the whole grace is innocent, so its failure must stay non-sticky. The pair's
            // quarantine extends the class to the pair's other groups.
            if decision == Decision::Spare {
                packet.completion.classify(crate::g17::recovery::Class::Spared);
            }
            if let Some(verdict) = verdict {
                if let Some(blocker) = verdict.reported_blocker(renewals, excuse) {
                    dev_warn!(self.shared.dev.as_ref(),
                        "Render watchdog owner={} vm={} publication={} renewals={} excused={} decision={:?} behind earlier work of another VM: blocker_vm={} blocker_publication={} blocker_failed={} blocker_in_allowance={}\n",
                        self.owner, verdict.own.vm, verdict.own.published, renewals, excused,
                        decision, blocker.vm, blocker.published, u8::from(blocker.failed),
                        u8::from(blocker.excused));
                }
                if let Some(published) = verdict.first_excuse(excuse) {
                    packet.note_first_excuse(published);
                }
                if let Some(blocker) =
                    firmware.queues.forfeit_blocker(&verdict, excuse, packet.first_excuse())
                {
                    dev_warn!(self.shared.dev.as_ref(),
                        "Render watchdog owner={} vm={} publication={} excused for the longest allowance: blocker_vm={} blocker_publication={} loses its allowance\n",
                        self.owner, verdict.own.vm, verdict.own.published, blocker.vm,
                        blocker.published);
                }
            }
            Ok(decision)
        })();
        if let Some(deferred) = deferred.as_mut() {
            deferred.finish();
        }
        result.unwrap_or(Decision::Own)
    }

    fn try_early(
        &self,
        packet: &Arc<Packet>,
        doorbells: &mut Self::InlineDoorbell,
        defer_doorbell: bool,
    ) -> bool {
        match packet.engine() {
            Engine::Render => self.try_render_early(packet, doorbells, defer_doorbell),
            Engine::Compute => self.try_compute_early(packet, doorbells, defer_doorbell),
        }
    }

    fn try_publish_queued(
        &self,
        packet: &Arc<Packet>,
        doorbells: &mut Self::InlineDoorbell,
        defer_doorbell: bool,
    ) -> Option<Result> {
        match packet.engine() {
            Engine::Render => self.try_render_queued(packet, doorbells, defer_doorbell),
            Engine::Compute => self.try_compute_queued(packet, doorbells, defer_doorbell),
        }
    }

    fn use_rt_scheduler(&self) -> bool {
        true
    }

    fn count_backlog(&self, packet: &Packet) {
        packet.count_backlog();
        self.backlog_of(packet).fetch_add(1, Ordering::AcqRel);
    }
}
