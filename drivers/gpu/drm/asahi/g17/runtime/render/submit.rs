// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! Submission admission, preparation and the firmware visibility boundary.

use super::super::{Backend, DeferredBatch, Registry};
use crate::g17::{
    job::Packet,
    queue::admission::{RenderLease, Request},
};
use core::sync::atomic::{fence, Ordering};
use kernel::{
    prelude::*,
    sync::Arc,
    time::{delay::fsleep, Delta},
};

/// Internal result of a publication attempted from the submitting ioctl that
/// met contention before anything became visible: the scheduler publishes the
/// command instead. Never returned to userspace.
pub(in crate::g17::runtime) const FALLBACK: Error = EINPROGRESS;

impl Backend {
    /// The submitting ioctl holds the logical queue's mutex and never sleeps
    /// for contention or a closed preparation gate: it returns FALLBACK, and
    /// the scheduler's worker publishes the command and owns the waits.
    pub(in crate::g17::runtime) fn enter_preparation(&self, sleep: bool) -> Result<crate::g17::preparation::Lease> {
        if sleep {
            return self.shared.preparations.enter(false);
        }
        // A closed gate (recovery) is the only case enter() would sleep for.
        self.shared.preparations.try_enter().map_err(|error| {
            if error == EAGAIN {
                FALLBACK
            } else {
                error
            }
        })
    }

    /// The render pairs this queue uses for `packet`: its own count, or one for an M5 layout
    /// whose pairs the client's compact window cannot hold side by side
    /// ([`crate::g17::pairs::for_window`]).
    pub(in crate::g17::runtime) fn render_pairs(&self, packet: &Packet) -> u8 {
        // SUBMIT derived the layout and kept its window bytes on the command.
        crate::g17::pairs::for_window(self.pairs,
            packet.command.pair_window().map(|bytes| bytes as u64),
            self.shared.m5_board.map_or(
                crate::g17::buffer::compact::WINDOW_BYTES,
                |board| board.compact_window_bytes(),
            ))
    }

    pub(in crate::g17) fn render_packet(
        &self,
        packet: &Arc<Packet>,
        deferred: &mut super::super::PublicationBatch<'_>,
    ) -> Result {
        self.render_with_lease(packet, None, deferred)
    }

    /// Reserve identities before attaching a lease to the packet. An empty
    /// logical slot must not hide reusable physical channels when the shared
    /// queue-ID namespace is full.
    /// Also reports whether the owner's installed pair is ready to take the
    /// command, so that the publication skips graph construction.
    fn acquire_render_with_ids(
        &self,
        packet: &Arc<Packet>,
        mut next: Option<RenderLease>,
        sleep: bool,
    ) -> Result<(RenderLease, bool)> {
        let pool = &self.admission;
        let started = super::super::now_ns();
        let mut deadline_ns =
            started.saturating_add(u64::from(crate::g17::job::TIMEOUT_MS) * 1_000_000);
        let recovery_deadline_ns = started.saturating_add(recovery_wait_ns());
        // A capacity refusal samples the render domain and retries once; only
        // a refusal after that sample waits, so no release can be missed.
        let mut observed = None;
        let mut capacity = WaitClock::default();
        let mut first = true;
        loop {
            self.admission_open()?;
            let now = if first {
                first = false;
                started
            } else {
                super::super::now_ns()
            };
            if now >= deadline_ns {
                if deadline_ns < recovery_deadline_ns && self.waiting_for_recovery()? {
                    deadline_ns = recovery_deadline_ns;
                } else {
                    return Err(EBUSY);
                }
            }
            if packet.cancel_requested() {
                return Err(ECANCELED);
            }
            if packet.completion.status().get() != 0 {
                return Err(EIO);
            }
            let lease = if let Some(lease) = next.take() {
                lease
            } else {
                // Admission sleeps for a pick; the ioctl leaves that to the scheduler.
                if !sleep {
                    return Err(FALLBACK);
                }
                match pool.acquire_render(self.owner, self.render_pairs(packet).into(), Request::of(packet), deadline_ns, || {
                    // Atomics only: the callback runs under the pool mutex.
                    if packet.cancel_requested() || self.closed.load(Ordering::Acquire) {
                        return Err(ECANCELED);
                    }
                    if packet.completion.status().get() != 0 || self.shared.crashed.load(Ordering::Acquire) {
                        return Err(EIO);
                    }
                    Ok(())
                }) {
                    Ok(lease) => lease,
                    Err(error) if error == ENOSPC => {
                        let reclaimed = {
                            let mut state = self.shared.state.lock();
                            (*state)
                                .as_deref_mut()
                                .ok_or(ENODEV)?
                                .queues
                                .reclaim_unused_render_spare(Some(self.owner), false)?
                        };
                        if reclaimed.is_none() {
                            self.wait_render_capacity(&mut observed, &mut capacity, sleep)?;
                        }
                        drop(reclaimed);
                        continue;
                    }
                    // The deadline check above decides whether a recovery extends the wait.
                    Err(error) if error == EBUSY => continue,
                    Err(error) => return Err(error),
                }
            };
            let slot = lease.slot();
            let mut state = self.shared.state.lock();
            let firmware = (*state).as_deref_mut().ok_or(ENODEV)?;
            match firmware.queues.ensure_render_ids(slot, self.owner) {
                Ok(()) => {
                    let ready = firmware.queues.render_ready(slot, self.owner, &self.context)?;
                    return Ok((lease, ready));
                }
                Err(error) if error == ENOSPC => {
                    let reclaimed = firmware.queues.reclaim_unused_render_spare(None, true)?;
                    if reclaimed.is_some() {
                        drop(state);
                        drop(reclaimed);
                        next = Some(lease);
                        continue;
                    }
                    // ensure_render_ids leaves no partial entry on refusal.
                    if firmware.queues.render.entries[usize::from(slot)].is_some() {
                        return Err(error);
                    }
                    if !lease.cancel_empty(self.owner) {
                        continue;
                    }
                    let reclaimed = firmware
                        .queues
                        .reclaim_unused_render_spare(Some(self.owner), true)?;
                    let ready = firmware.queues.has_render_ids(self.owner);
                    drop(state);
                    // A full queue table makes admission reuse a free killed pair instead.
                    if reclaimed.is_none() && !ready && !pool.killed_pair_free() {
                        self.wait_render_capacity(&mut observed, &mut capacity, sleep)?;
                    }
                    drop(reclaimed);
                }
                Err(error) => return Err(error),
            }
        }
    }

    /// Scheduler admission of a render packet. A work state of its context or
    /// a pair admission it lacks becomes a fence that the return providing it
    /// signals, so run_job finds both ready instead of waiting for them.
    /// Errors, and anything else publication may wait for, are left to it.
    pub(in crate::g17::runtime) fn admit_render(&self, packet: &Arc<Packet>) -> Option<kernel::dma_fence::Fence> {
        if packet.early_result().is_some()
            || packet.cancel_requested()
            || packet.completion.status().get() != 0
            || self.admission_open().is_err()
        {
            return None;
        }
        // Each check runs once more after sampling its domain, so the common
        // case takes no domain lock and no return between check and wait is lost.
        let work = packet.completion.work_state().ok()?;
        loop {
            if packet.completion.sources().is_some() {
                match self.sources_published(packet) {
                    Ok(false) => {
                        let observed = self.shared.progress.observe();
                        match self.sources_published(packet) {
                            Ok(false) => {
                                self.shared.queue_events();
                                match self.shared.progress.wait(observed) {
                                    Ok(Some(fence)) => return Some(fence),
                                    Ok(None) => continue,
                                    Err(_) => return None,
                                }
                            }
                            Ok(true) | Err(_) => {}
                        }
                    }
                    Ok(true) | Err(_) => {}
                }
            }
            match work.acquire_detailed(crate::g17::job::Engine::Render) {
                Ok(Err(busy)) => {
                    let domain = match busy {
                        crate::g17::context::WorkStateBusy::Order => work.turn_domain(),
                        crate::g17::context::WorkStateBusy::Full => work.returns(),
                    };
                    let states = domain.observe();
                    match work.acquire_detailed(crate::g17::job::Engine::Render) {
                        Ok(Err(busy2)) if busy2 == busy => match domain.wait(states) {

                            Ok(Some(fence)) => return Some(fence),
                            Ok(None) => continue,
                            Err(_) => return None,
                        },
                        Ok(Err(_)) => continue,
                        Err(_) => return None,
                        Ok(Ok(_)) => {}
                    }
                }
                Err(_) => return None,
                Ok(Ok(_)) => {}
            }
            let request = Request::of(packet);
            let pairs = self.render_pairs(packet).into();
            if self.admission.admits_render(self.owner, pairs, request) {
                return None;
            }
            let observed = self.shared.renders.observe();
            if self.admission.admits_render(self.owner, pairs, request) {
                return None;
            }
            self.shared.queue_events();
            match self.shared.renders.wait(observed) {
                Ok(Some(fence)) => return Some(fence),
                Ok(None) => continue,
                Err(_) => return None,
            }
        }
    }

    /// Conditions which end a publication that has not become visible yet.
    fn publication_open(&self, packet: &Packet) -> Result {
        self.admission_open()?;
        if packet.cancel_requested() {
            return Err(ECANCELED);
        }
        if packet.completion.status().get() != 0 {
            return Err(EIO);
        }
        Ok(())
    }

    /// Blocks on `domain` until a notification after `observed`, or the
    /// deadline, which only bounds the wait. Slices of at most 10 ms let the
    /// publisher observe cancellation, which has no notification here.
    fn wait_domain(
        &self,
        domain: &crate::g17::availability::Availability,
        observed: u64,
        deadline_ns: u64,
        packet: &Packet,
    ) -> Result {
        self.publication_open(packet)?;
        let remaining = deadline_ns.saturating_sub(super::super::now_ns());
        if remaining == 0 {
            return Err(ETIMEDOUT);
        }
        domain.block(observed, remaining.div_ceil(1_000_000).min(10) as u32, false)
    }

    /// A recovery is pending, or this owner's pair is spared and draining after one: an
    /// innocent publication waits up to RECOVERY_WAIT_MS for it instead of failing.
    fn waiting_for_recovery(&self) -> Result<bool> {
        let state = self.shared.state.lock();
        let firmware = (*state).as_deref().ok_or(ENODEV)?;
        Ok(firmware.recovery.pending()
            || crate::g17::recovery::Memory::recovery_state(&firmware.init)? != 0
            || firmware.queues.admission.spared_quarantined(self.owner))
    }

    /// The deadline of the wait `clock` measures (WaitClock::deadline).
    fn wait_deadline(&self, clock: &mut WaitClock, bound_ns: u64) -> Result<u64> {
        let recovering = self.waiting_for_recovery()?;
        Ok(clock.deadline(super::super::now_ns(), recovering, bound_ns))
    }

    /// A pair is borrowed, still settling, waiting for firmware room or for the
    /// release of the scheduler it last ran for. Every pair return, retirement
    /// and teardown step signals the render domain, and each event pass does
    /// while a publisher waits; the deadline is only the failure bound.
    fn wait_render_busy(
        &self,
        clock: &mut WaitClock,
        observed: &mut Option<u64>,
        sleep: bool,
        packet: &Packet,
    ) -> Result {
        self.wait_render_retirement(clock, observed, sleep, packet, super::super::WORK_RING_WAIT_NS)
    }

    /// [`Self::wait_render_busy`] bounded at `bound_ns`.
    fn wait_render_retirement(
        &self,
        clock: &mut WaitClock,
        observed: &mut Option<u64>,
        sleep: bool,
        packet: &Packet,
        bound_ns: u64,
    ) -> Result {
        if !sleep {
            return Err(FALLBACK);
        }
        let deadline = self.wait_deadline(clock, bound_ns)?;
        // Sample, then retry once: only a refusal after the sample waits.
        let Some(sample) = observed.take() else {
            *observed = Some(self.shared.renders.observe());
            return Ok(());
        };
        self.shared.queue_events();
        self.wait_domain(&self.shared.renders, sample, deadline, packet)
    }

    /// A compute command this render waits for has no kick to name: it is parked for replay, or
    /// failed and its fence is not signalled yet (`compute::Queue::dependency_checked`). Only an
    /// event pass, which needs the device mutex, republishes or fails it, and then signals
    /// `progress`. A compute publication behind the same command waits there too, and as long.
    fn wait_compute_dependency(
        &self,
        clock: &mut WaitClock,
        observed: &mut Option<u64>,
        sleep: bool,
        packet: &Packet,
    ) -> Result {
        if !sleep {
            return Err(FALLBACK);
        }
        let deadline = self.wait_deadline(clock, crate::g17::preparation::QUEUE_WAIT_NS)?;
        // Sample, then retry once: only a refusal after the sample waits.
        let Some(sample) = observed.take() else {
            *observed = Some(self.shared.progress.observe());
            return Ok(());
        };
        self.shared.queue_events();
        self.wait_domain(&self.shared.progress, sample, deadline, packet)
    }

    /// Render capacity is short: return what idle owners hold, then block until
    /// a pair, lease or owner returns. No packet is firmware-visible here, and
    /// neither the device mutex nor a preparation lease is held while waiting.
    ///
    /// A reclaim that returned something retries at once, but only once per
    /// pause: reclaim can keep reporting returns (vacated pools the firmware has
    /// not released yet, or backing another refused publisher takes first)
    /// while the refusal persists. Every later refusal sleeps for at least the
    /// clock's backoff pause, even when a notification (often another refused
    /// publisher's own reclaim) ends the domain wait sooner.
    fn wait_render_capacity(
        &self,
        observed: &mut Option<u64>,
        clock: &mut WaitClock,
        sleep: bool,
    ) -> Result {
        if !sleep {
            return Err(FALLBACK);
        }
        if self.reclaim_render_capacity()? && clock.fast_retry() {
            *observed = None;
            return Ok(());
        }
        let Some(sample) = observed.take() else {
            *observed = Some(self.shared.renders.observe());
            return Ok(());
        };
        self.shared.queue_events();
        self.admission_open()?;
        let started = super::super::now_ns();
        // Backing frees only as other owners' pairs and pools are released, which takes far
        // longer than one poll under concurrent clients: wait as long as a compute queue
        // waits for capacity (and a render channel for its retirement).
        let remaining = self
            .wait_deadline(clock, crate::g17::preparation::QUEUE_WAIT_NS)?
            .saturating_sub(started);
        if remaining == 0 {
            return Err(EBUSY);
        }
        let pause = clock.pause_ns(remaining);
        self.shared
            .renders
            .block(sample, remaining.div_ceil(1_000_000).min(10) as u32, false)?;
        let left = pause.saturating_sub(super::super::now_ns().saturating_sub(started));
        if left != 0 {
            fsleep(Delta::from_nanos(left as i64));
        }
        Ok(())
    }

    /// Gives idle render and compute backing back under capacity pressure.
    /// Returns whether backing was actually freed and unmapped, in which case
    /// the caller may retry immediately; publishing a firmware release without
    /// freeing anything returns `false` and wakes the event worker so the
    /// caller waits for consumption instead of spinning.
    pub(super) fn reclaim_render_capacity(&self) -> Result<bool> {
        let mut deferred = DeferredBatch::reclaim()?;
        // Idle pools go back only while the shared window is short.
        let pools = self.lower_window_short(self.render_lower_span());
        let result: Result<bool> = (|| {
            let lease = self.shared.preparations.try_enter()?;
            let mut state = self.shared.state.lock();
            let firmware = (*state).as_deref_mut().ok_or(ENODEV)?;
            if !lease.is_current() || self.shared.crashed.load(Ordering::Acquire) {
                return Err(EAGAIN);
            }
            if firmware.recovery.pending()
                || crate::g17::recovery::Memory::recovery_state(&firmware.init)? != 0
            {
                return Ok(false);
            }
            firmware.queues.observe_pool_releases(&firmware.init, &mut deferred)?;
            if pools {
                firmware.queues.reclaim_idle_render_pools(&firmware.init, &mut deferred)?;
            }
            let mut published = 0;
            if !firmware.render_control_backpressured() {
                (published, _) = firmware.queues.vacate_idle_pools(
                    &firmware.init,
                    0,
                    super::super::now_ns(),
                    0,
                )?;
                if pools && published == 0 && deferred.render.is_empty() {
                    published += firmware
                        .queues
                        .vacate_shareable_compute_pool(&firmware.init, None)?;
                }
                if published != 0 {
                    fence(Ordering::SeqCst);
                    firmware.primary.notify(crate::g17::MSG_CONTROL_NOTIFY)?;
                }
            }
            Ok(published != 0)
        })();
        // Backing that goes back to its owner, or client views alone, free nothing for others.
        let freed = !deferred.render.is_empty()
            || deferred.vacated.iter().any(|vacated| vacated.frees_backing())
            || !deferred.bindings.is_empty();
        deferred.finish();
        if freed {
            self.shared.channels.notify();
            self.shared.renders.notify();
        }
        if matches!(result, Ok(true)) {
            self.shared.queue_events();
        }
        match result {
            Err(error) if error == EAGAIN => Ok(freed),
            Err(error) => Err(error),
            Ok(_) => Ok(freed),
        }
    }

    /// Waits without holding a render lease or work state until every live firmware input source
    /// of `packet` is published in the current recovery epoch.
    fn wait_render_sources(
        &self,
        packet: &Arc<Packet>,
        clock: &mut WaitClock,
        sleep: bool,
    ) -> Result {
        if packet.completion.sources().is_none() {
            return Ok(());
        }
        loop {
            self.publication_open(packet)?;
            let observed = self.shared.progress.observe();
            if self.sources_published(packet)? {
                return Ok(());
            }
            if !sleep {
                return Err(FALLBACK);
            }
            let deadline = self.wait_deadline(clock, crate::g17::preparation::QUEUE_WAIT_NS)?;
            self.shared.queue_events();
            self.wait_domain(&self.shared.progress, observed, deadline, packet)?;
        }
    }

    fn render_with_lease(
        &self,
        packet: &Arc<Packet>,
        early: Option<RenderLease>,
        deferred: &mut super::super::PublicationBatch<'_>,
    ) -> Result {
        packet.check_dependencies()?;
        self.admission_open()?;
        if packet.cancel_requested() {
            return Err(ECANCELED);
        }
        if packet.completion.status().get() != 0 {
            return Err(EIO);
        }
        let interruptible = early.is_none();
        // A publication from the submitting ioctl (an early lease) never
        // sleeps for contention; it falls back to the scheduler instead.
        let sleep = early.is_none();
        let mut early = early;
        let mut source_clock = WaitClock::default();
        if early.is_none() {
            self.wait_render_sources(packet, &mut source_clock, sleep)?;
        }
        // The pair this owner last published to directly: a lease on it goes
        // straight to the direct path, whose lend checks everything the
        // identity check would.
        let known = self.direct_slot.load(Ordering::Relaxed);
        let lease = match early.take() {
            Some(lease) => Some(lease),
            None if known != 0 => self
                .admission
                .try_acquire_render(self.owner, self.render_pairs(packet).into(), Request::of(packet))
                .ok()
                .flatten(),
            None => None,
        };
        let early = match lease {
            Some(lease) if u32::from(lease.slot()) == known => {
                let slot = lease.slot();
                packet.completion.attach_render_lease(lease)?;
                if let Some(result) = self.render_direct(packet, slot, deferred) {
                    return result;
                }
                packet.completion.detach_render_lease()
            }
            lease => lease,
        };
        let (admission, mut ready) = self.acquire_render_with_ids(packet, early, sleep)?;
        let mut slot = admission.slot();
        packet.completion.attach_render_lease(admission)?;
        if ready {
            if let Some(result) = self.render_direct(packet, slot, deferred) {
                return result;
            }
        }
        if let Some(doorbells) = deferred.doorbells_mut() {
            self.flush_inline_doorbell_inner(doorbells)?;
        }
        let deferred = deferred.ensure()?;
        let mut busy = WaitClock::default();
        let mut capacity = WaitClock::default();
        let mut state_clock = WaitClock::default();
        let mut recovery_since = None;
        let mut seen = None;
        let mut states = None;
        let mut outer_wait = None;
        let mut channel = WaitClock::default();
        let mut parked = WaitClock::default();
        let mut progress = None;
        loop {
            if packet.cancel_requested() {
                return Err(ECANCELED);
            }
            if packet.completion.status().get() != 0 || self.shared.crashed.load(Ordering::Acquire)
            {
                return Err(EIO);
            }
            if !self.context.is_current() {
                return Err(EFAULT);
            }
            let work_state = {
                let preparation = if sleep {
                    self.shared.preparations.enter(interruptible)?
                } else {
                    self.enter_preparation(false)?
                };
                let result = packet.completion.work_state().and_then(|state| state.acquire_detailed(crate::g17::job::Engine::Render));
                if preparation.is_current() {
                    result
                } else {
                    Err(EAGAIN)
                }
            };
            match work_state {
                Err(error) if error == EAGAIN => continue,
                Ok(Err(busy)) => {
                    if !sleep {
                        return Err(FALLBACK);
                    }
                    let work = packet.completion.work_state()?;
                    let domain = match busy {
                        crate::g17::context::WorkStateBusy::Order => work.turn_domain(),
                        crate::g17::context::WorkStateBusy::Full => work.returns(),
                    };
                    match states.take() {
                        Some((prev, sample)) if prev == busy => {
                            let deadline = self
                                .wait_deadline(&mut state_clock, super::super::WORK_RING_WAIT_NS)?;
                            self.wait_domain(domain, sample, deadline, packet)?
                        }
                        _ => states = Some((busy, domain.observe())),
                    }
                    continue;
                }
                Ok(Ok(_)) => {}
                Err(error) => return Err(error),
            }
            // A pair found ready under the identity check needs no build; any
            // retry revalidates through ensure_render.
            let ensured = if core::mem::take(&mut ready) {
                Ok(())
            } else {
                self.ensure_render(packet, slot, sleep)
            };
            match ensured {
                Err(error) if error == ENOSPC => {
                    self.wait_render_capacity(&mut seen, &mut capacity, sleep)?;
                    continue;
                }
                Err(error) if error == EAGAIN => continue,
                Err(error) if error == EBUSY => {
                    self.wait_render_busy(&mut busy, &mut seen, sleep, packet)?;
                    continue;
                }
                result => result?,
            }
            match self.prepare_render(slot, packet, deferred, sleep, &mut outer_wait) {
                Err(error)
                    if !packet.is_published() && error == crate::g17::context::RENDER_CHANNEL_PENDING =>
                {
                    // Both of the context's render channels serve other pairs: one moves here
                    // once its publications retire. Like a compute queue, it frees only as this
                    // context's earlier work retires, so wait as long.
                    self.wait_render_retirement(&mut channel, &mut seen, sleep, packet,
                        crate::g17::preparation::QUEUE_WAIT_NS)?;
                }
                Err(error) if !packet.is_published() && error == ENOSPC => {
                    self.wait_render_capacity(&mut seen, &mut capacity, sleep)?;
                    continue;
                }
                Err(error) if !packet.is_published() && [EAGAIN, EBUSY].contains(&error) => {
                    if !deferred.is_idle() {
                        deferred.finish();
                        if sleep {
                            packet.check_dependencies()?;
                        } else {
                            packet.check_firmware_producers()?;
                        }
                    }
                    let (recovering, gate) = {
                        let state = self.shared.state.lock();
                        let firmware = (*state).as_deref().ok_or(ENODEV)?;
                        (
                            firmware.recovery.pending()
                                || crate::g17::recovery::Memory::recovery_state(&firmware.init)? != 0,
                            self.shared.preparations.snapshot(),
                        )
                    };
                    if recovering {
                        if !sleep {
                            return Err(FALLBACK);
                        }
                        // Recovery closes the preparation gate before touching
                        // any queue; the next pass blocks in enter() until it
                        // reopens. The worker raises the closure.
                        let since = *recovery_since.get_or_insert(super::super::now_ns());
                        self.shared.queue_events();
                        self.shared
                            .preparations
                            .wait_closure(gate, since.saturating_add(recovery_wait_ns()))?;
                    } else if let Some((domain, observed)) = outer_wait.take() {
                        // No unclaimed room on the shared work ring: consumption or a
                        // returned claim frees it.
                        if !sleep {
                            return Err(FALLBACK);
                        }
                        let deadline = self.wait_deadline(&mut busy, super::super::WORK_RING_WAIT_NS)?;
                        self.shared.queue_events();
                        self.wait_domain(&domain, observed, deadline, packet)?;
                    } else if error == EBUSY {
                        self.wait_render_busy(&mut busy, &mut seen, sleep, packet)?;
                    } else if !sleep {
                        return Err(FALLBACK);
                    } else if packet.completion.sources().is_some()
                        && !self.sources_published(packet)?
                    {
                        // Release the render lease before waiting for an unpublished source so a
                        // render consumer never holds render capacity while another render source
                        // needs a slot to publish.
                        let released = packet.completion.detach_render_lease();
                        drop(released);
                        self.wait_render_sources(packet, &mut source_clock, sleep)?;
                        let (admission, next_ready) =
                            self.acquire_render_with_ids(packet, None, sleep)?;
                        slot = admission.slot();
                        ready = next_ready;
                        packet.completion.attach_render_lease(admission)?;
                    } else {
                        self.wait_compute_dependency(&mut parked, &mut progress, sleep, packet)?;
                    }
                }
                result => return result,
            }
        }
    }

    pub(in crate::g17) fn try_render_early(
        &self,
        packet: &Arc<Packet>,
        doorbells: &mut super::super::InlineDoorbell,
        defer_doorbell: bool,
    ) -> bool {
        if self.backlog.load(Ordering::Acquire) != 0 || packet.has_host_dependencies() {
            return false;
        }
        // As for compute: a render that traces rays is admitted by its scheduler.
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
        if packet.completion.sources().is_some()
            && !matches!(self.sources_published(packet), Ok(true))
        {
            return false;
        }
        let admission = match self.admission.try_acquire_render(self.owner, self.render_pairs(packet).into(), Request::of(packet)) {
            Ok(Some(lease)) => lease,
            _ => return false,
        };
        if !packet.begin_publication() {
            packet.completion.fail_unpublished(ECANCELED);
            packet.set_early_result(Err(ECANCELED));
            return true;
        }
        let mut deferred = self.publication_batch();
        deferred.set_doorbell(doorbells, defer_doorbell);
        let result = self.render_with_lease(packet, Some(admission), &mut deferred);
        let direct_handled = deferred.direct_handled();
        if matches!(result, Err(error) if error == FALLBACK) && !packet.is_published() {
            // Contention before anything became visible: the ioctl does not
            // sleep. Return the lease and the claim; the scheduler publishes
            // the command, and later ones wait behind it in the backlog.
            let lease = packet.completion.detach_render_lease();
            deferred.finish_batch();
            drop(deferred);
            self.flush_inline_doorbell_now(doorbells);
            drop(lease);
            packet.abandon_publication();
            return false;
        }
        self.release_outer(crate::g17::job::Engine::Render);
        let result = self.finish_publication_inline(packet, result, &mut deferred);
        drop(deferred);
        let result = if !direct_handled {
            let flush = self.flush_inline_doorbell_inner(doorbells);
            result.and(flush)
        } else {
            result
        };
        packet.set_early_result(result);
        true
    }

    pub(in crate::g17) fn try_render_queued(
        &self,
        packet: &Arc<Packet>,
        doorbells: &mut super::super::InlineDoorbell,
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
        if packet.completion.sources().is_some()
            && !matches!(self.sources_published(packet), Ok(true))
        {
            return None;
        }
        let admission = match self.admission.try_acquire_render(
            self.owner,
            self.render_pairs(packet).into(),
            Request::of(packet),
        ) {
            Ok(Some(lease)) => lease,
            _ => return None,
        };
        if !packet.begin_publication() {
            packet.completion.fail_unpublished(ECANCELED);
            self.release_backlog(packet);
            return Some(Err(ECANCELED));
        }
        let mut deferred = self.publication_batch();
        deferred.set_doorbell(doorbells, defer_doorbell);
        let result = self.render_with_lease(packet, Some(admission), &mut deferred);
        let direct_handled = deferred.direct_handled();
        if matches!(result, Err(error) if error == FALLBACK) && !packet.is_published() {
            let lease = packet.completion.detach_render_lease();
            deferred.finish_batch();
            drop(deferred);
            self.flush_inline_doorbell_now(doorbells);
            drop(lease);
            packet.abandon_publication();
            return None;
        }
        self.release_outer(crate::g17::job::Engine::Render);
        self.release_backlog(packet);
        let result = self.finish_publication_inline(packet, result, &mut deferred);
        drop(deferred);
        let result = if !direct_handled {
            let flush = self.flush_inline_doorbell_inner(doorbells);
            result.and(flush)
        } else {
            result
        };
        Some(result)
    }
}

impl Registry {
    fn render_dependencies(
        &self,
        owner: u64,
        packet: &Arc<Packet>,
        state: u32,
    ) -> Result<crate::g17::queue::render::RenderDependencies> {
        let mut dependencies = crate::g17::queue::render::RenderDependencies::EMPTY;
        let frontier = self.render_prefix(owner, packet)?;
        for dependency in frontier.as_slice() {
            *dependencies
                .render
                .get_mut(dependencies.render_count)
                .ok_or(EOVERFLOW)? = *dependency;
            dependencies.render_count += 1;
        }
        let staged = matches!(&packet.command, crate::g17::command::Validated::Render { pass, .. }
            if pass.stage_prefixes);
        if staged {
            let tiling = self.render_prefix_at(owner, packet, packet.order.tiling_wait_through[0])?;
            for dependency in tiling.as_slice() {
                *dependencies
                    .render_tiling
                    .get_mut(dependencies.render_tiling_count)
                    .ok_or(EOVERFLOW)? = *dependency;
                dependencies.render_tiling_count += 1;
            }
        }
        if staged
            || (dependencies.render_count != 0
                && matches!(&packet.command, crate::g17::command::Validated::Render { pass, .. }
                    if pass.fragment_barriers))
        {
            let tiling = self.tiling_prefix(owner, packet)?;
            for dependency in tiling.as_slice() {
                *dependencies
                    .tiling
                    .get_mut(dependencies.tiling_count)
                    .ok_or(EOVERFLOW)? = *dependency;
                dependencies.tiling_count += 1;
            }
        }
        for queue in self
            .compute
            .iter()
            .flatten()
            .filter_map(|entry| entry.queue.as_deref())
            .filter(|queue| queue.owner() == Some(owner))
        {
            let tiling = queue.dependency(
                owner,
                packet.completion.status(),
                packet.order.tiling_wait_through[1],
                state,
            )?;
            if let Some(dep) = tiling {
                *dependencies
                    .compute
                    .get_mut(dependencies.compute_count)
                    .ok_or(EOVERFLOW)? = dep;
                dependencies.compute_count += 1;
            }
            if packet.order.tiling_wait_through[1] != packet.order.wait_through[1] {
                let whole = queue.dependency(
                    owner,
                    packet.completion.status(),
                    packet.order.wait_through[1],
                    state,
                )?;
                if let Some(dep) = whole.filter(|dep| Some(*dep) != tiling) {
                    *dependencies
                        .fragment_compute
                        .get_mut(dependencies.fragment_compute_count)
                        .ok_or(EOVERFLOW)? = dep;
                    dependencies.fragment_compute_count += 1;
                }
            }
        }
        Ok(dependencies)
    }
}

impl crate::g17::Firmware {
    pub(super) fn apply_render_deferred(
        &mut self,
        slot: u8,
        deferred: &mut DeferredBatch,
    ) -> Result {
        let observe_before_failure = {
            let entry = self.queues.render.entry_mut(slot)?;
            let pair = entry.pair.as_ref().ok_or(EIO)?;
            entry.pending_error.as_ref().is_some_and(|(status, _)| {
                Arc::ptr_eq(pair.context().status(), status)
            })
        };
        if observe_before_failure {
            // VM failure could not observe this pair while preparation owned
            // it. Restore the same final-observation boundary used by
            // settle_render_vm before quarantining any still-owned commands.
            // Keep pending_error intact if observation itself fails.
            self.retire_render_slot(usize::from(slot), None, deferred)?;
        }
        let entry = self.queues.render.entry_mut(slot)?;
        let pair = entry.pair.as_mut().ok_or(EIO)?;
        if let Some((status, error)) = entry.pending_error.take() {
            if Arc::ptr_eq(pair.context().status(), &status) {
                pair.quarantine(error, &mut |event| deferred.push(event))?;
            }
        }
        if entry.closed {
            pair.release_owner();
        }
        let pending_timeout = entry.pending_timeout;
        self.queues.hold_render_slot(usize::from(slot));
        if !pending_timeout {
            return Ok(());
        }
        for _ in 0..crate::hw::t8140::queues::RENDER_DEPTH_MAX {
            if self.recovery.pending() || self.primary.state.shared.crashed.load(Ordering::Acquire)
            {
                return Ok(());
            }
            let Some((packet, error)) = self
                .queues
                .render
                .entry(slot)?
                .pair
                .as_ref()
                .ok_or(EIO)?
                .take_deferred_timeout()
            else {
                self.queues.render.entry_mut(slot)?.pending_timeout = false;
                return Ok(());
            };
            if let Err(failure) = self.fail_render_packet(&packet, error, deferred) {
                packet.completion.defer_timeout(error);
                return Err(failure);
            }
        }
        self.queues.render.entry_mut(slot)?.pending_timeout = false;
        Ok(())
    }

    fn resolve_render_inputs(
        &mut self,
        target_qids: [u8; 2],
        packet: &Arc<Packet>,
        sources: &Arc<crate::g17::sync_input::Sources>,
        dependencies: &mut crate::g17::queue::render::RenderDependencies,
    ) -> Result<(KVec<crate::g17::sync_input::Hold>, u128, u64, u64, u64)> {
        if (!self.init.is_m5() && !self.primary.state.shared.firmware_render_barriers)
            || packet.context.execution_share_id() == 0
        {
            return Err(EINVAL);
        }
        sources.check()?;
        let mut holds = KVec::with_capacity(sources.sources.len(), GFP_KERNEL)?;
        let mut waited_compute: u128 = 0;
        let mut render_sources: u64 = 0;
        let mut multi_sources: u64 = 0;
        let mut waited_sources: u64 = 0;
        let generation = self.recovery.generation();
        for (index, source) in sources.sources.iter().enumerate() {
            if source.submission.source_status()? {
                continue;
            }
            // A source converted behind a pending host publication of its queue was chained at
            // enqueue (`sync_input::Chain`): host ordering is the consumer's publication link,
            // and the firmware orders the kicks. Any other pending source is unexpected here.
            if !sources.is_chained(&source.submission) && source.submission.has_pending_publication() {
                return Err(EAGAIN);
            }
            let expected = usize::from(source.submission.unretired_members());
            if expected == 0 {
                if source.submission.source_status()? {
                    continue;
                }
                return Err(EAGAIN);
            }
            let mut found_members: usize = 0;
            let mut compute_deps: KVec<crate::g17::queue::compute::SourceDependency> = KVec::new();
            for mut queue in self
                .queues
                .compute
                .iter_mut()
                .flatten()
                .filter_map(|entry| entry.queue.as_deref_mut())
            {
                if let Some((matched, dep)) = queue.source_dependency_counted(
                    source,
                    packet.completion.status(),
                    generation,
                    &packet.context,
                )? {
                    found_members += matched;
                    compute_deps.push(dep, GFP_KERNEL)?;
                }
            }
            let mut render_deps: KVec<crate::g17::queue::compute::SourceDependency> = KVec::new();
            let render_matched = self.queues.render.render_source_dependencies(
                source,
                packet.completion.status(),
                generation,
                &packet.context,
                &mut render_deps,
            )?;
            if render_matched != 0 {
                found_members += render_matched;
                render_sources |= 1u64 << index;
            }
            if found_members == 0 && !source.submission.is_multi_member() {
                if let Some(dep) =
                    super::super::render_snapshot_dependency(source, generation, &packet.context)?
                {
                    found_members = 1;
                    render_sources |= 1u64 << index;
                    render_deps.push(dep, GFP_KERNEL)?;
                }
            }
            if source.submission.source_status()? {
                drop(compute_deps);
                drop(render_deps);
                continue;
            }
            let needed = usize::from(source.submission.unretired_members());
            if needed == 0 {
                if source.submission.source_status()? {
                    drop(compute_deps);
                    drop(render_deps);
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
            for (_, dependency, _, _, hold, same_execution) in compute_deps {
                if !same_execution {
                    return Err(EINVAL);
                }
                dependencies.push_input_source(dependency, false)?;
                waited_compute |= 1u128 << dependency.qid();
                waited_sources |= 1u64 << index;
                holds.push(hold, GFP_KERNEL)?;
            }
            for (_, dependency, _, _, hold, same_execution) in render_deps {
                if !same_execution {
                    return Err(EINVAL);
                }
                // Tiling (`target_qids[0]`) does not implicitly wait on its own pair's fragment
                // kick (`target_qids[1]`), so always emit the barrier; skip taking a self-pair
                // reader hold because this render itself pins the pair until retirement.
                dependencies.push_input_source(dependency, true)?;
                waited_sources |= 1u64 << index;
                if dependency.qid() != target_qids[1] {
                    holds.push(hold, GFP_KERNEL)?;
                } else {
                    drop(hold);
                }
            }
        }
        Ok((holds, waited_compute, render_sources, multi_sources, waited_sources))
    }

    pub(super) fn publish_render(
        &mut self,
        owner: u64,
        slot: u8,
        packet: &Arc<Packet>,
        deferred: &mut DeferredBatch,
    ) -> Result {
        use crate::g17::queue::render::PublicationLease;
        let state = crate::g17::recovery::Memory::recovery_state(&self.init)?;
        if self.recovery.pending() || state != 0 {
            return Err(EAGAIN);
        }
        if packet.completion.status().get() != 0 {
            return Err(EIO);
        }
        if self.queues.render.owner_parked_other_through(
            owner,
            usize::from(slot),
            packet.order.wait_through[0],
            packet.order.tiling_wait_through[0],
        ) {
            return Err(EBUSY);
        }
        let mut dependencies = self.queues.render_dependencies(owner, packet, state)?;
        dependencies.sibling_in_flight = self.queues.sibling_render_in_flight(slot, owner);
        packet.check_firmware_producers()?;
        let resolved_sources = if let Some(sources) = packet.completion.sources().cloned() {
            let pair_qids = self.queues.render.entry(slot)?.pair.as_ref().ok_or(EIO)?.qids();
            let resolved = self.resolve_render_inputs(pair_qids, packet, &sources, &mut dependencies)?;
            Some((sources, resolved))
        } else {
            None
        };
        // Every render publication, with or without the device mutex, holds the
        // port's render lock: the render work rings have one host producer at a
        // time and attachment overlaps are ordered by publication order.
        let port = self.port.clone();
        let _render = port.render_lock();
        let _m5_outer = self.init.is_m5().then(|| port.m5_outer_lock());
        // Both outer destinations must have room before pool accounting or
        // either inner queue becomes visible. On M5 both are the shared compute ring: one
        // check covers the pair, and the pair is written against its cursors (this hold
        // is the ring's only producer; the firmware's consumers only advance).
        let priority = packet.context.policy().priority();
        let outer_cursors = if self.init.is_m5() {
            let Some(cursors) = self.init.m5_render_room(priority)? else {
                return Err(EBUSY);
            };
            Some((priority, cursors))
        } else {
            if !self.init.work_ready(priority, crate::g17::fw::queue::DataMaster::Fragment)?
                || !self.init.work_ready(priority, crate::g17::fw::queue::DataMaster::Tiling)?
            {
                return Err(EBUSY);
            }
            None
        };
        if let Some(footprint) = packet.footprint.as_ref() {
            dependencies.hazard_count = self.queues.admission.publication_barriers(
                owner,
                slot,
                packet.order.sequence,
                footprint,
                packet.order.wait_through[0],
                &mut dependencies.hazards,
            )?;
        }
        let pair = self.queues.render.entry(slot)?.pair.as_ref().ok_or(EIO)?;
        // An owner change taken from a live owner which closed meanwhile: its
        // first command waits until that scheduler's release has been consumed.
        if pair
            .owner_switch_from(&packet.context)
            .is_some_and(|scheduler| self.queues.teardown.releasing_scheduler(scheduler))
        {
            return Err(EBUSY);
        }
        let pool = pair.pool().clone();
        let buffer_id = pair.buffer_id();
        // An M5 PB token is bound to the hardware context and PB state it names.
        let buffer_context = pair.m5_pb_state_va().map(|pb_va| (packet.context.id(), pb_va));
        let (buffer_id, buffer_token) = match buffer_context {
            Some((context, pb_va)) => {
                self.queues.buffers.acquire_owner_bound(buffer_id, context, pb_va)?
            }
            None => self.queues.buffers.acquire_owner(buffer_id)?,
        };
        let preparation = match self.queues.render.pools.prepare(&self.init, &pool) {
            Ok(preparation) => preparation,
            Err(error) => {
                self.queues.buffers.release(buffer_id)?;
                return Err(error);
            }
        };
        let lease = PublicationLease {
            free_list_generation: preparation.generation,
            buffer_token,
            buffer_context: buffer_context.map(|(context, _)| context),
        };
        let result = self.with_render_at(usize::from(slot), outer_cursors, |pair, host| {
            pair.publish(
                packet.clone(),
                &dependencies,
                lease,
                host,
                &mut |event| deferred.push(event),
            )
        });
        // Drop port locks before locking compute cells (`note_input_consumer`),
        // matching compute_direct's lock order (ComputeCell -> m5_outer) and avoiding AB-BA deadlock.
        drop(_m5_outer);
        drop(_render);
        let entry = self.queues.render.entry(slot)?;
        let started = packet.is_published()
            || entry
                .pair
                .as_ref()
                .is_some_and(|pair| pair.graph_started());
        if started && !entry.closed {
            self.queues.admission.note_published(slot);
        }
        if packet.is_published() {
            self.queues.render.entry_mut(slot)?.published = true;
            if let Some((sources, (holds, waited_compute, render_sources, multi_sources, waited_sources))) =
                resolved_sources
            {
                for queue in self
                    .queues
                    .compute
                    .iter()
                    .flatten()
                    .filter_map(|entry| entry.queue.as_deref())
                    .filter(|queue| waited_compute & (1u128 << queue.qid()) != 0)
                {
                    for source in &sources.sources {
                        queue.note_input_consumer(source);
                    }
                }
                for (index, source) in sources.sources.iter().enumerate() {
                    if waited_sources & (1u64 << index) != 0 {
                        source.submission.note_firmware_consumer();
                    }
                    if render_sources & (1u64 << index) != 0 {
                        crate::g17::sync_input::note_render_source();
                    }
                    if multi_sources & (1u64 << index) != 0 {
                        crate::g17::sync_input::note_multi_source();
                    }
                }
                sources.set_holds(holds);
                crate::g17::sync_input::note_published();
            }
        } else if result.is_err() {
            let rollback = self.rollback_render_pool(preparation);
            self.queues.buffers.release(buffer_id)?;
            self.queues
                .render
                .entry_mut(slot)?
                .pair
                .as_mut()
                .ok_or(EIO)?
                .discard_prepared(packet)?;
            rollback?;
        }
        result
    }
}

fn recovery_wait_ns() -> u64 {
    u64::from(crate::g17::timeout::RECOVERY_WAIT_MS) * 1_000_000
}

/// First pause of a render capacity wait (WaitClock::pause_ns).
const CAPACITY_PAUSE_MIN_NS: u64 = 50_000;
/// Longest pause of a render capacity wait: a 2 s wait makes at most about
/// a thousand attempts.
const CAPACITY_PAUSE_MAX_NS: u64 = 2_000_000;

/// One bounded wait (Backend::wait_deadline).
#[derive(Default)]
struct WaitClock {
    first: Option<u64>,
    calm: u64,
    /// Pauses this wait has slept (pause_ns).
    pauses: u32,
    /// The immediate retry after a reclaim is used up until the next pause.
    retried: bool,
}

impl WaitClock {
    /// `bound_ns` after the later of the first call and the last call that saw a recovery
    /// pending or this owner's spared pair draining (so the usual bound applies afresh once a
    /// recovery ends), and at most RECOVERY_WAIT_MS after the first call.
    fn deadline(&mut self, now: u64, recovering: bool, bound_ns: u64) -> u64 {
        let first = *self.first.get_or_insert(now);
        self.calm = if recovering { now } else { self.calm.max(first) };
        first
            .saturating_add(recovery_wait_ns())
            .min(self.calm.saturating_add(bound_ns))
    }

    /// Whether a refusal after a reclaim that returned something retries at
    /// once: the first time, and again only after a pause.
    fn fast_retry(&mut self) -> bool {
        !core::mem::replace(&mut self.retried, true)
    }

    /// The least time the next refused attempt sleeps: CAPACITY_PAUSE_MIN_NS,
    /// doubling per pause up to CAPACITY_PAUSE_MAX_NS, never past `remaining`.
    fn pause_ns(&mut self, remaining: u64) -> u64 {
        let pause = CAPACITY_PAUSE_MIN_NS
            .checked_shl(self.pauses)
            .filter(|pause| *pause <= CAPACITY_PAUSE_MAX_NS)
            .unwrap_or(CAPACITY_PAUSE_MAX_NS);
        self.pauses = self.pauses.saturating_add(1);
        self.retried = false;
        pause.min(remaining)
    }
}

#[kunit_tests(asahi_g17_wait_clock)]
mod tests {
    use super::*;

    const BOUND: u64 = 2_000_000_000;

    #[test]
    fn a_calm_wait_keeps_its_first_deadline() {
        let mut clock = WaitClock::default();
        assert_eq!(clock.deadline(100, false, BOUND), 100 + BOUND);
        assert_eq!(clock.deadline(500, false, BOUND), 100 + BOUND);
    }

    #[test]
    fn the_bound_starts_afresh_once_a_recovery_ends() {
        let mut clock = WaitClock::default();
        clock.deadline(100, false, BOUND);
        assert_eq!(clock.deadline(1_000, true, BOUND), 1_000 + BOUND);
        assert_eq!(clock.deadline(2_000, false, BOUND), 1_000 + BOUND);
    }

    #[test]
    fn a_recovery_cannot_extend_past_the_recovery_wait() {
        let mut clock = WaitClock::default();
        clock.deadline(100, true, BOUND);
        let limit = 100 + recovery_wait_ns();
        assert_eq!(clock.deadline(limit - 1, true, BOUND), limit);
    }

    #[test]
    fn a_reclaim_retries_at_once_only_once_per_pause() {
        let mut clock = WaitClock::default();
        assert!(clock.fast_retry());
        assert!(!clock.fast_retry());
        clock.pause_ns(BOUND);
        assert!(clock.fast_retry());
        assert!(!clock.fast_retry());
    }

    #[test]
    fn pauses_double_up_to_the_cap_and_stop_at_the_deadline() {
        let mut clock = WaitClock::default();
        assert_eq!(clock.pause_ns(BOUND), CAPACITY_PAUSE_MIN_NS);
        assert_eq!(clock.pause_ns(BOUND), 2 * CAPACITY_PAUSE_MIN_NS);
        for _ in 0..80 {
            assert!(clock.pause_ns(BOUND) <= CAPACITY_PAUSE_MAX_NS);
        }
        assert_eq!(clock.pause_ns(BOUND), CAPACITY_PAUSE_MAX_NS);
        assert_eq!(clock.pause_ns(1_000), 1_000);
    }

    #[test]
    fn a_wait_that_always_wakes_makes_bounded_attempts() {
        let mut clock = WaitClock::default();
        let (mut now, mut attempts) = (0, 0);
        while now < BOUND {
            attempts += 1;
            if !clock.fast_retry() {
                now += clock.pause_ns(BOUND - now);
            }
        }
        assert!(attempts <= 2 * (BOUND / CAPACITY_PAUSE_MAX_NS + 16));
    }
}
