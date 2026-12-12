// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! Host-only ordering of timestamp writes, independent of scheduler credits.
//!
//! Links point from earlier logical ordinals to later ones. They retain
//! only public output state, never a packet, physical render lease or VM job pin.
//! All link storage is allocated before acceptance. Completion neither allocates
//! nor waits for another command; the last prerequisite publishes a ready result.

use super::Output;
use crate::g17::{dependency::PRODUCER_FAILED, status::VmStatus};
use core::{
    cell::UnsafeCell,
    ptr::NonNull,
    sync::atomic::{AtomicU8, AtomicU64, Ordering},
};
use kernel::{new_mutex, prelude::*, sync::{Arc, Mutex}};

type Links = Option<NonNull<Link>>;

/// Lockless publication phase stored in a single `AtomicU8` so lockless readers
/// (`is_pending()`, `link_deferred()`, `failed_after_release()`) never observe
/// conflicting combinations across multiple atomics.
const PHASE_PENDING: u8 = 0;
/// Published `Ok` or released upstream cleanly without outputs. In-order
/// successors bypass locking the predecessor in `link_deferred()`.
const PHASE_SETTLED_CLEAN: u8 = 1;
/// Claimed `Err` from `PHASE_PENDING`; `publish(Err)` is in flight off-lock.
const PHASE_FAILING_PENDING: u8 = 2;
/// Published `Err` from `PHASE_FAILING_PENDING` (error fence already signalled).
const PHASE_FAILED_PENDING: u8 = 3;
/// Claimed `Err` after `PHASE_SETTLED_CLEAN`; `publish(Err)` is in flight
/// off-lock. Reports `is_pending() == true` and `failed_after_release() == false`
/// until the error fence signals and `state.published` is recorded.
const PHASE_FAILING_AFTER_SETTLE: u8 = 4;
/// Published `Err` after `PHASE_SETTLED_CLEAN` (error fence already signalled).
/// Reports `is_pending() == false` (its fence already carries `< 0`) and
/// `failed_after_release() == true` so probes consume the link without looping.
const PHASE_FAILED_AFTER_SETTLE: u8 = 5;

/// One step of `Publication::pending_within()`, taken under the state lock and finished off it.
enum Probe {
    /// A failed predecessor's link, consumed: the predecessor it held.
    Consumed(Option<Arc<Publication>>),
    /// Settled clean: the dropped predecessor links and the successors to release.
    Settled(Links, Links),
    /// Ask this unsettled timestamp-free predecessor.
    Next(Arc<Publication>),
}

/// How many unsettled timestamp-free predecessors deep `Publication::is_pending()` follows
/// before it answers pending. The bound keeps the probe off the stack, and a probe that
/// stops early only leaves settlement to the deferred links.
const PENDING_PROBE_DEPTH: usize = 4;

/// One wait of a successor on a predecessor. All of a successor's links live in one
/// [`LinkBlock`] that its publication owns; a predecessor's list only points into it.
struct Link {
    // Populated only when attached to a predecessor's successor list so
    // `deferred_links` held on the target itself never forms a self-Arc cycle.
    // Held from then until the link has been consumed, so that the block the
    // link lives in stays allocated while a list or a traversal can reach it.
    target: Option<Arc<Publication>>,
    /// The predecessor, held while the link is deferred on its successor.
    predecessor: Option<Arc<Publication>>,
    result: Result,
    /// The next link of the predecessor's list, or of the successor's deferred links.
    next: Links,
    // Reuse an already-consumed link as a traversal frame instead of recursing
    // or allocating when publication unlocks a long chain of ready successors.
    resume: Links,
}

/// Releases a consumed link's hold on its successor.
///
/// # Safety
///
/// `link` must be reachable from no list and no traversal any more. It may be freed on return.
unsafe fn release(link: NonNull<Link>) {
    // SAFETY: Per the contract the caller is its only user, and the held successor keeps its
    // block allocated until this drop.
    drop(unsafe { (*link.as_ptr()).target.take() });
}

/// How many links a list holds.
///
/// # Safety
///
/// The caller must own the list: no other thread may reach its links.
unsafe fn list_len(mut links: Links) -> usize {
    let mut len = 0;
    while let Some(link) = links {
        len += 1;
        // SAFETY: Per the contract.
        links = unsafe { (*link.as_ptr()).next };
    }
    len
}

/// Drops the predecessors that a list of deferred links holds.
///
/// # Safety
///
/// The caller must own the list, taken out of `deferred_links`, and keep its block allocated.
unsafe fn drop_predecessors(mut links: Links) {
    while let Some(link) = links {
        // SAFETY: Per the contract.
        unsafe {
            links = (*link.as_ptr()).next.take();
            drop((*link.as_ptr()).predecessor.take());
        }
    }
}

/// The flags of a successor's link block: per-job state sized by the commands it covers, so
/// charged to the client like the job's fence vectors.
const LINK_FLAGS: kernel::alloc::Flags = GFP_KERNEL_ACCOUNT;

#[cfg(CONFIG_KUNIT = "y")]
static BLOCKS: [core::sync::atomic::AtomicUsize; 2] =
    [core::sync::atomic::AtomicUsize::new(0), core::sync::atomic::AtomicUsize::new(0)];

/// Counts link blocks allocated (`false`) and freed (`true`) for KUnit.
#[cfg(CONFIG_KUNIT = "y")]
fn note_block(freed: bool) {
    BLOCKS[usize::from(freed)].fetch_add(1, Ordering::Relaxed);
}
#[cfg(not(CONFIG_KUNIT = "y"))]
fn note_block(_freed: bool) {}

/// One successor's links, in a single allocation.
struct LinkBlock(KVVec<UnsafeCell<Link>>);

// SAFETY: A link is reached through exactly one list, under the lock of the publication that
// holds that list, or through the one traversal that detached it, so no two threads use it at
// once.
unsafe impl Send for LinkBlock {}

impl LinkBlock {
    /// Threads every link onto one list through `next`, in order, and returns its head.
    fn list_links(&mut self) -> Links {
        let links = self.0.as_mut_ptr();
        let mut head = None;
        for index in (0..self.0.len()).rev() {
            // SAFETY: `index` is within the block, and nothing reaches its links yet. The
            // block never grows after setup, so the links stay in place.
            let link = unsafe { NonNull::new_unchecked(UnsafeCell::raw_get(links.add(index))) };
            // SAFETY: As above.
            unsafe { (*link.as_ptr()).next = head };
            head = Some(link);
        }
        head
    }
}

impl Drop for LinkBlock {
    fn drop(&mut self) {
        if self.0.capacity() != 0 {
            // A large block may come from vmalloc, and vfree() may sleep: every place that can
            // drop the last reference to a publication must be able to.
            kernel::task::might_sleep();
            note_block(true);
        }
    }
}

struct State {
    // Pre-allocated predecessor links kept on the successor until `finish()`
    // runs, a waiter subscribes it, or `is_pending()` observes all predecessors
    // settled cleanly. Always drained before attaching so no Arc cycle forms.
    // They live in `block`, listed through `Link::next`.
    deferred_links: Links,
    /// This publication's own links, owned from activation on.
    block: Option<LinkBlock>,
    /// The queue budget units of `block` ([`Prepared::with_charges`]), given back with it.
    block_charge: Option<crate::g17::queue::budget::Charge>,
    remaining: usize,
    result: Option<Result<[u64; 4]>>,
    predecessor_error: Option<Error>,
    claimed: bool,
    published: Option<Result>,
    // All predecessors published cleanly while this timestamp-free publication
    // still has no result of its own; successors have already been released.
    upstream_released: bool,
    successors: Links,
    // Queued once for `Publication::subscribe()`, and the next publication on that stack.
    subscribe_queued: bool,
    subscribe_next: Option<Arc<Publication>>,
}

// SAFETY: See `LinkBlock`: the links in `successors` and `deferred_links` are used only under
// this lock or by the one caller that took them out of it.
unsafe impl Send for State {}

impl Drop for State {
    /// A publication dropped before it published releases the links still waiting on it.
    fn drop(&mut self) {
        let mut next = self.successors.take();
        while let Some(link) = next {
            // SAFETY: The list owned these links; each is released after its successor is read.
            unsafe {
                next = (*link.as_ptr()).next.take();
                release(link);
            }
        }
    }
}

impl State {
    fn claim(&mut self) -> Option<Result<[u64; 4]>> {
        if self.remaining != 0 || self.claimed {
            return None;
        }
        let result = self.result.take()?;
        self.claimed = true;
        Some(match (result, self.predecessor_error) {
            (Ok(_), Some(error)) => Err(error),
            (result, _) => result,
        })
    }

    /// The first deferred link whose predecessor has not settled clean, after which link it
    /// sits, and that predecessor's phase.
    fn first_unclean(&self) -> Option<((Links, NonNull<Link>), u8)> {
        let mut prev = None;
        let mut next = self.deferred_links;
        while let Some(link) = next {
            // SAFETY: Deferred links are reached only through this list, under this lock.
            let deferred = unsafe { link.as_ref() };
            let phase = deferred
                .predecessor
                .as_ref()
                .map_or(PHASE_SETTLED_CLEAN, |pred| pred.phase.load(Ordering::Acquire));
            if phase != PHASE_SETTLED_CLEAN {
                return Some(((prev, link), phase));
            }
            prev = next;
            next = deferred.next;
        }
        None
    }

    /// Takes a deferred link, sitting after `prev`, out of the list, and returns its predecessor.
    fn unlink_deferred(
        &mut self,
        (prev, link): (Links, NonNull<Link>),
    ) -> Option<Arc<Publication>> {
        // SAFETY: Deferred links are reached only through this list, under this lock.
        unsafe {
            let after = (*link.as_ptr()).next.take();
            match prev {
                Some(prev) => (*prev.as_ptr()).next = after,
                None => self.deferred_links = after,
            }
            (*link.as_ptr()).predecessor.take()
        }
    }
}

#[pin_data]
pub(crate) struct Publication {
    output: Output,
    status: Arc<VmStatus>,
    has_outputs: bool,
    // Single-atomic phase (`PHASE_*`), written only under `state` with Release
    // ordering and read locklessly with Acquire ordering.
    phase: AtomicU8,
    /// For each engine (`Engine::index`), how far this publication's ancestors reach: every
    /// publication of that engine up to this sequence which a later command could still link to
    /// (unfinished, publication pending) when this one was accepted is an ancestor of this one
    /// ([`Self::set_reach`]). Written once, before activation, under the queue's lock, and read
    /// under it.
    reach: [AtomicU64; 2],
    #[pin]
    state: Mutex<State>,
}

impl Publication {
    pub(super) fn new(
        output: Output,
        status: Arc<VmStatus>,
        has_outputs: bool,
    ) -> Result<Arc<Self>> {
        Arc::pin_init(
            pin_init!(Self {
                output,
                status,
                has_outputs,
                phase: AtomicU8::new(PHASE_PENDING),
                reach: [AtomicU64::new(0), AtomicU64::new(0)],
                state <- new_mutex!(State {
                    deferred_links: None,
                    block: None,
                    block_charge: None,
                    // Acceptance installs deferred links before releasing this sentinel.
                    remaining: 1,
                    result: None,
                    predecessor_error: None,
                    claimed: false,
                    published: None,
                    upstream_released: false,
                    successors: None,
                    subscribe_queued: false,
                    subscribe_next: None,
                }, "G17 host timestamp publication"),
            }),
            GFP_KERNEL,
        )
    }

    pub(super) fn output(&self) -> &Output {
        &self.output
    }

    /// How far this publication's ancestors reach on `engine` (`Engine::index`), see `reach`.
    pub(crate) fn reach(&self, engine: usize) -> u64 {
        self.reach[engine].load(Ordering::Relaxed)
    }

    /// Records how far this publication's ancestors reach, once its links are chosen.
    pub(crate) fn set_reach(&self, reach: [u64; 2]) {
        for (slot, value) in self.reach.iter().zip(reach) {
            slot.store(value, Ordering::Relaxed);
        }
    }

    /// Whether this command itself writes host timestamps.
    pub(crate) fn has_outputs(&self) -> bool {
        self.has_outputs
    }

    fn is_settled_clean(&self) -> bool {
        self.phase.load(Ordering::Acquire) == PHASE_SETTLED_CLEAN
    }

    /// Published a failure after signalling its error fence off-lock.
    #[cfg(CONFIG_KUNIT = "y")]
    fn failed_after_release(&self) -> bool {
        matches!(
            self.phase.load(Ordering::Acquire),
            PHASE_FAILED_PENDING | PHASE_FAILED_AFTER_SETTLE
        )
    }

    /// Whether this publication still has an unpublished host timestamp write
    /// or an unresolved or failed predecessor chain.
    pub(crate) fn is_pending(&self) -> bool {
        self.pending_within(PENDING_PROBE_DEPTH)
    }

    /// A conservative phase read for callers holding an aggregate or device lock.
    /// Unlike `is_pending()`, this cannot settle links or run fence callbacks.
    pub(crate) fn pending_without_probe(&self) -> bool {
        !matches!(
            self.phase.load(Ordering::Acquire),
            PHASE_SETTLED_CLEAN | PHASE_FAILED_AFTER_SETTLE
        )
    }

    fn pending_within(&self, depth: usize) -> bool {
        match self.phase.load(Ordering::Acquire) {
            PHASE_SETTLED_CLEAN | PHASE_FAILED_AFTER_SETTLE => return false,
            PHASE_FAILING_PENDING | PHASE_FAILED_PENDING | PHASE_FAILING_AFTER_SETTLE => {
                return true;
            }
            _ => {}
        }
        if self.has_outputs {
            return true;
        }
        loop {
            let step = {
                let mut state = self.state.lock();
                match self.phase.load(Ordering::Acquire) {
                    PHASE_SETTLED_CLEAN | PHASE_FAILED_AFTER_SETTLE => return false,
                    PHASE_FAILING_PENDING | PHASE_FAILED_PENDING | PHASE_FAILING_AFTER_SETTLE => {
                        return true;
                    }
                    _ => {}
                }
                if state.published.is_some()
                    || state.claimed
                    || state.deferred_links.is_none()
                {
                    return true;
                }
                let first_unclean = state.first_unclean();
                match first_unclean {
                    Some((index, PHASE_FAILED_PENDING | PHASE_FAILED_AFTER_SETTLE)) => {
                        // Terminal and settles nothing: consume the link and keep the failure for
                        // `finish()`, so the probe never retries this predecessor.
                        if state.predecessor_error.is_none() {
                            state.predecessor_error = Some(PRODUCER_FAILED);
                        }
                        Probe::Consumed(state.unlink_deferred(index))
                    }
                    Some(((_, link), _)) => {
                        // SAFETY: Deferred links are reached only through this list, under this
                        // lock.
                        match unsafe { link.as_ref() }.predecessor.as_ref() {
                            Some(pred) if !pred.has_outputs => Probe::Next(pred.clone()),
                            _ => return true,
                        }
                    }
                    None if state.predecessor_error.is_none() => {
                        let old = core::mem::take(&mut state.deferred_links);
                        state.upstream_released = true;
                        self.phase.store(PHASE_SETTLED_CLEAN, Ordering::Release);
                        Probe::Settled(old, state.successors.take())
                    }
                    // Pending until `finish()` publishes the consumed failure.
                    None => return true,
                }
            };
            match step {
                Probe::Consumed(pred) => drop(pred),
                Probe::Settled(old, successors) => {
                    // SAFETY: `old` was taken out of `deferred_links`, and `self` keeps its block.
                    unsafe { drop_predecessors(old) };
                    // Successors that attached before this settlement are released here, as
                    // `predecessors_done_ok()` releases them.
                    Self::drain(Self::released_ok(successors));
                    return false;
                }
                Probe::Next(pred) => {
                    if depth == 0 || pred.pending_within(depth - 1) {
                        return true;
                    }
                }
            }
        }
    }

    /// Mark successor links released by a clean upstream settlement.
    fn released_ok(links: Links) -> Links {
        let mut next = links;
        while let Some(link) = next {
            // SAFETY: These links were taken out of the list and belong to this caller.
            unsafe {
                (*link.as_ptr()).result = Ok(());
                next = (*link.as_ptr()).next;
            }
        }
        links
    }

    fn claim_locked(&self, state: &mut State) -> Option<Result<[u64; 4]>> {
        let ready = state.claim()?;
        if ready.is_err() {
            // Atomically revoke clean settlement before `publish()` signals the
            // error fence off-lock so late attachments queue on `state.successors`
            // until `state.published` is recorded, while probes keep waiting until
            // `publish(Err)` transitions to `PHASE_FAILED_*`.
            //
            // A timestamp-free publication whose predecessors all settled cleanly
            // (`predecessor_error.is_none()`) had already cleared its upstream
            // timestamp dependency even if no probe ran yet, so once its own
            // error fence has signalled it clears `is_pending()` like eager
            // settlement (`PHASE_FAILED_AFTER_SETTLE`).
            let was_clean_upstream = self.phase.load(Ordering::Relaxed) == PHASE_SETTLED_CLEAN
                || (!self.has_outputs && state.predecessor_error.is_none());
            state.upstream_released = false;
            self.phase.store(
                if was_clean_upstream {
                    PHASE_FAILING_AFTER_SETTLE
                } else {
                    PHASE_FAILING_PENDING
                },
                Ordering::Release,
            );
        }
        Some(ready)
    }

    /// One terminal result, offered separately from its physical-retirement proof.
    pub(crate) fn finish(self: &Arc<Self>, result: Result<[u64; 4]>) {
        let (ready, to_attach) = {
            let mut state = self.state.lock();
            if state.claimed || state.result.is_some() {
                return;
            }
            state.result = Some(result);
            let deferred = core::mem::take(&mut state.deferred_links);
            if deferred.is_none() {
                (self.claim_locked(&mut state), deferred)
            } else {
                // Hold a sentinel (+1) while checking/attaching predecessors
                // off-lock so `remaining` cannot reach 0 prematurely.
                // SAFETY: Deferred links are reached only through this list, under this lock.
                state.remaining += 1 + unsafe { list_len(deferred) };
                (None, deferred)
            }
        };
        if let Some(result) = ready {
            Self::drain(self.publish(result));
            return;
        }
        if to_attach.is_some() {
            self.attach_deferred(to_attach);
        }
    }

    /// Link this publication to its deferred predecessors; the caller holds one sentinel in
    /// `remaining` for this.
    fn attach_deferred(self: &Arc<Self>, deferred: Links) {
        let mut stack = None;
        self.link_deferred(deferred, &mut stack);
        Self::subscribe(stack);
    }

    /// [`Self::attach_deferred`], pushing each deferred predecessor that a link now waits on
    /// onto `stack` for [`Self::subscribe`].
    fn link_deferred(
        self: &Arc<Self>,
        deferred: Links,
        stack: &mut Option<Arc<Publication>>,
    ) {
        let mut fast_ok = 0usize;
        let mut next = deferred;
        while let Some(link) = next {
            // SAFETY: The caller took these links out of `deferred_links`, so each is this
            // caller's until it is handed to its predecessor, and `self`, held, keeps their
            // block allocated.
            let predecessor = unsafe {
                next = (*link.as_ptr()).next.take();
                (*link.as_ptr()).predecessor.take()
            };
            match predecessor {
                Some(predecessor) if !predecessor.is_settled_clean() => {
                    // SAFETY: As above.
                    unsafe { (*link.as_ptr()).target = Some(self.clone()) };
                    // SAFETY: As above; the link now holds its successor.
                    if unsafe { predecessor.add_successor(link) } {
                        predecessor.state.lock().subscribe_next = stack.take();
                        *stack = Some(predecessor);
                    }
                }
                _ => fast_ok += 1,
            }
        }
        Self::drain(self.predecessors_done_ok(1 + fast_ok));
    }

    /// Link every publication on `stack`, and every deferred one it reaches in turn, to its
    /// predecessors, so the writer's completion alone settles a waiter's whole chain however
    /// deep the unretired pipeline is. The stack is threaded through `State::subscribe_next`,
    /// so this neither recurses nor allocates.
    fn subscribe(mut stack: Option<Arc<Publication>>) {
        while let Some(node) = stack.take() {
            let deferred = {
                let mut state = node.state.lock();
                stack = state.subscribe_next.take();
                if state.result.is_some()
                    || state.claimed
                    || state.published.is_some()
                    || state.upstream_released
                    || state.deferred_links.is_none()
                {
                    // `finish()` or a probe linked or settled it meanwhile.
                    continue;
                }
                let deferred = core::mem::take(&mut state.deferred_links);
                // Hold a sentinel (+1) while linking off-lock, as `finish()` does.
                // SAFETY: Deferred links are reached only through this list, under this lock.
                state.remaining += 1 + unsafe { list_len(deferred) };
                deferred
            };
            node.link_deferred(deferred, &mut stack);
        }
    }

    fn publish(&self, result: Result<[u64; 4]>) -> Links {
        if let Err(error) = result {
            // Inherited failure is visible to the client without inventing a
            // permanent admission failure in this command's VM.
            if error != ECANCELED {
                self.status.report_failure(error);
            }
        }
        self.output.publish(result, &self.status);
        let result = result.map(|_| ());
        let links = {
            let mut state = self.state.lock();
            // A late link is acknowledged only after timestamp writes, the public
            // fence and aggregate membership have all been published off this lock.
            state.published = Some(result);
            let next_phase = if result.is_ok() {
                PHASE_SETTLED_CLEAN
            } else if self.phase.load(Ordering::Relaxed) == PHASE_FAILING_AFTER_SETTLE {
                PHASE_FAILED_AFTER_SETTLE
            } else {
                PHASE_FAILED_PENDING
            };
            self.phase.store(next_phase, Ordering::Release);
            state.successors.take()
        };
        let mut next = links;
        while let Some(link) = next {
            // SAFETY: These links were taken out of the list and belong to this caller.
            unsafe {
                (*link.as_ptr()).result = result;
                next = (*link.as_ptr()).next;
            }
        }
        links
    }

    fn predecessors_done_ok(&self, count: usize) -> Links {
        let (ready, settled) = {
            let mut state = self.state.lock();
            debug_assert!(state.remaining >= count);
            state.remaining -= count;
            if let Some(ready) = self.claim_locked(&mut state) {
                (Some(ready), None)
            } else if state.remaining == 0
                && !self.has_outputs
                && state.predecessor_error.is_none()
                && !state.upstream_released
                && !state.claimed
            {
                // Every predecessor published cleanly and this command writes
                // no host timestamps, so downstream commands need not wait on
                // or chain behind its GPU execution.
                state.upstream_released = true;
                self.phase.store(PHASE_SETTLED_CLEAN, Ordering::Release);
                (None, state.successors.take())
            } else {
                (None, None)
            }
        };
        if let Some(result) = ready {
            return self.publish(result);
        }
        Self::released_ok(settled)
    }

    fn predecessor_done(&self, result: Result) -> Links {
        if result.is_ok() {
            return self.predecessors_done_ok(1);
        }
        let ready = {
            let mut state = self.state.lock();
            debug_assert!(state.remaining != 0);
            if state.predecessor_error.is_none() {
                state.predecessor_error = Some(PRODUCER_FAILED);
            }
            state.remaining -= 1;
            self.claim_locked(&mut state)
        };
        if let Some(result) = ready {
            return self.publish(result);
        }
        None
    }

    /// Deliver `link` now if this publication has settled, or queue it until it does.
    ///
    /// Returns whether this publication must now be subscribed to its predecessors
    /// ([`Self::subscribe`]): an unfinished timestamp-free publication keeps them deferred
    /// until its own `finish()`, and the queued waiter must not wait for that.
    ///
    /// # Safety
    ///
    /// `link` must hold its successor, and no list or traversal may reach it yet.
    unsafe fn add_successor(&self, link: NonNull<Link>) -> bool {
        let mut state = self.state.lock();
        let immediate = if let Some(result) = state.published {
            Some(result)
        } else if state.upstream_released {
            Some(Ok(()))
        } else {
            None
        };
        if let Some(result) = immediate {
            drop(state);
            // SAFETY: The caller still owns the link, whose successor is held.
            let children = unsafe { link.as_ref() }
                .target
                .as_ref()
                .and_then(|target| target.predecessor_done(result));
            // SAFETY: Nothing else reaches the link.
            unsafe { release(link) };
            Self::drain(children);
            return false;
        }
        // SAFETY: The caller still owns the link; the list owns it from here.
        unsafe { (*link.as_ptr()).next = state.successors.take() };
        state.successors = Some(link);
        let subscribe = !self.has_outputs
            && !state.subscribe_queued
            && !state.claimed
            && state.result.is_none()
            && state.deferred_links.is_some();
        state.subscribe_queued |= subscribe;
        subscribe
    }

    /// Iterative depth-first notification, O(nodes + links), with no stack growth.
    fn drain(mut pending: Links) {
        let mut frames: Links = None;
        loop {
            if let Some(link) = pending.take() {
                // SAFETY: This traversal owns every link in `pending` and `frames`; a link's
                // held successor keeps its block allocated until `release()`.
                let node = unsafe { &mut *link.as_ptr() };
                pending = node.next.take();
                let children = node.target.as_ref().and_then(|t| t.predecessor_done(node.result));
                if children.is_some() {
                    node.resume = pending.take();
                    node.next = frames.take();
                    frames = Some(link);
                    pending = children;
                } else {
                    // SAFETY: Done with: no list or frame holds it.
                    unsafe { release(link) };
                }
            } else if let Some(frame) = frames.take() {
                // SAFETY: As above.
                let node = unsafe { &mut *frame.as_ptr() };
                frames = node.next.take();
                pending = node.resume.take();
                // SAFETY: Popped: no list or frame holds it.
                unsafe { release(frame) };
            } else {
                break;
            }
        }
    }
}

/// Pre-allocated predecessor links held until acceptance, all in one block that the
/// successor owns from activation on. While deferred on the successor, each link
/// holds its predecessor and keeps `target: None` so no Arc cycle can form; once
/// attached to a predecessor on out-of-order completion, the link holds the
/// successor instead, and so its block, until the predecessor has consumed it,
/// or released it when dropped unpublished (`State::drop`).
pub(crate) struct Prepared {
    target: Arc<Publication>,
    block: LinkBlock,
    charge: Option<crate::g17::queue::budget::Charge>,
}

impl Prepared {
    pub(crate) fn new<'a>(
        target: Arc<Publication>,
        predecessors: impl Iterator<Item = &'a Arc<Publication>> + Clone,
    ) -> Result<Self> {
        // One link per covered unfinished predecessor, all in one allocation that the target
        // owns once active: it publishes only after every predecessor has consumed its link,
        // so the block outlives each of them, and one charge per job keeps memcg's per-object
        // hooks off the submit and event paths.
        let count = predecessors.clone().count();
        let mut block = LinkBlock(KVVec::with_capacity(count, LINK_FLAGS)?);
        if count != 0 {
            note_block(false);
        }
        for predecessor in predecessors {
            block
                .0
                .push_within_capacity(UnsafeCell::new(Link {
                    target: None,
                    predecessor: Some(predecessor.clone()),
                    result: Ok(()),
                    next: None,
                    resume: None,
                }))
                .map_err(|_| ENOMEM)?;
        }
        Ok(Self { target, block, charge: None })
    }

    /// Charges `budget` one unit per link, held with the links' block: until the publication
    /// goes, or with the block if setup fails first.
    pub(crate) fn with_charges(mut self, budget: &Arc<crate::g17::queue::budget::Budget>) -> Self {
        let links = self.block.0.len();
        self.charge = (links != 0).then(|| budget.charge(links));
        self
    }

    /// Called after all fallible scheduler setup and before any GPU publication.
    pub(crate) fn activate(self) {
        let mut block = self.block;
        let links = block.list_links();
        let count = block.0.len();
        let attach_now = {
            let mut state = self.target.state.lock();
            debug_assert!(state.remaining == 1 && !state.claimed && state.block.is_none());
            state.remaining -= 1;
            // Moving the vector leaves its buffer, and so every link, in place.
            state.block = Some(block);
            state.block_charge = self.charge;
            if state.result.is_some() {
                if links.is_none() {
                    let ready = self.target.claim_locked(&mut state);
                    drop(state);
                    if let Some(result) = ready {
                        Publication::drain(self.target.publish(result));
                    }
                    return;
                }
                state.remaining += 1 + count;
                links
            } else {
                if links.is_none() && !self.target.has_outputs {
                    state.upstream_released = true;
                    self.target.phase.store(PHASE_SETTLED_CLEAN, Ordering::Release);
                } else {
                    state.deferred_links = links;
                }
                None
            }
        };
        if attach_now.is_some() {
            self.target.attach_deferred(attach_now);
        }
    }
}

#[cfg(CONFIG_KUNIT = "y")]
impl Publication {
    pub(crate) fn test_pair(
        contexts: &kernel::dma_fence::FenceContexts,
        status: &Arc<VmStatus>,
        has_outputs: bool,
    ) -> Result<(Arc<Self>, kernel::dma_fence::Fence)> {
        let fence = crate::g17::fence::independent(contexts)?;
        let handle = kernel::dma_fence::Fence::from_fence(&fence);
        let output = Output {
            fence,
            failure_log: (crate::g17::dependency::FailureLog::new()?, 1),
            open_failure: AtomicU64::new(0),
            member: crate::g17::fence::Aggregate::test_member(contexts)?,
            destinations: super::Destinations::empty(),
        };
        Ok((Self::new(output, status.clone(), has_outputs)?, handle))
    }
}

#[kunit_tests(asahi_g17_publication_order)]
mod tests {
    use super::*;
    use crate::g17::{
        completion::Destinations,
        fence::{independent, Aggregate},
        job::fence_status,
    };
    use kernel::{c_str, dma_fence::{Fence, FenceContexts}, sync::LockClassKey};

    static KEY: Pin<&LockClassKey> = kernel::static_lock_class!();

    fn make_pub(
        contexts: &FenceContexts,
        status: &Arc<VmStatus>,
        has_outputs: bool,
    ) -> (Arc<Publication>, Fence) {
        let fence = independent(contexts).unwrap();
        let handle = Fence::from_fence(&fence);
        let output = Output {
            fence,
            failure_log: (crate::g17::dependency::FailureLog::new().unwrap(), 1),
            open_failure: AtomicU64::new(0),
            member: Aggregate::test_member(contexts).unwrap(),
            destinations: Destinations::empty(),
        };
        (Publication::new(output, status.clone(), has_outputs).unwrap(), handle)
    }

    #[test]
    fn link_units_come_back_with_the_links_block() {
        let contexts = FenceContexts::new(1, c_str!("asahi_pub_charge"), KEY).unwrap();
        let status = Arc::pin_init(VmStatus::new(), GFP_KERNEL).unwrap();
        let budget = crate::g17::queue::budget::Budget::with_limit(1).unwrap();
        let (producer, _producer_fence) = make_pub(&contexts, &status, true);
        let (consumer, _consumer_fence) = make_pub(&contexts, &status, false);
        Prepared::new(producer.clone(), core::iter::empty()).unwrap().activate();
        Prepared::new(consumer.clone(), core::iter::once(&producer))
            .unwrap()
            .with_charges(&budget)
            .activate();
        assert!(budget.full());
        consumer.finish(Ok([1, 2, 3, 4]));
        producer.finish(Ok([5, 6, 0, 0]));
        // Consumed, but the block is the publication's until it goes (its queue's frontier keeps
        // the newest one until the next submission), and so are its units.
        assert!(budget.full());
        drop(consumer);
        assert_eq!(budget.used(), 0);
        // Setup that fails before activation gives them back with its block.
        let (other, _other_fence) = make_pub(&contexts, &status, false);
        let prepared = Prepared::new(other.clone(), core::iter::once(&producer))
            .unwrap()
            .with_charges(&budget);
        assert!(budget.full());
        drop(prepared);
        assert_eq!(budget.used(), 0);
    }

    #[test]
    fn consumer_retiring_before_delayed_producer_failure_inherits_error() {
        let contexts = FenceContexts::new(1, c_str!("asahi_pub_test"), KEY).unwrap();
        let status = Arc::pin_init(VmStatus::new(), GFP_KERNEL).unwrap();
        let (producer, prod_fence) = make_pub(&contexts, &status, true);
        let (consumer, cons_fence) = make_pub(&contexts, &status, false);
        let (downstream, down_fence) = make_pub(&contexts, &status, false);

        Prepared::new(producer.clone(), core::iter::empty()).unwrap().activate();
        Prepared::new(consumer.clone(), core::iter::once(&producer)).unwrap().activate();
        Prepared::new(downstream.clone(), core::iter::once(&consumer)).unwrap().activate();

        // Consumer and its transitive successor retire before the producer's
        // deferred failure runs: neither may signal success early.
        consumer.finish(Ok([1, 2, 0, 0]));
        downstream.finish(Ok([3, 4, 0, 0]));
        assert_eq!(fence_status(&prod_fence), 0);
        assert_eq!(fence_status(&cons_fence), 0);
        assert_eq!(fence_status(&down_fence), 0);

        let (log, sequence) = &consumer.output.failure_log;
        let since = log.since();
        assert!(!log.failed(since, Some(*sequence)));
        producer.finish(Err(EIO));
        assert!(log.failed(since, Some(*sequence)));
        assert_eq!(log.since(), since + 1);
        assert_eq!(fence_status(&prod_fence), EIO.to_errno());
        assert_eq!(fence_status(&cons_fence), PRODUCER_FAILED.to_errno());
        assert_eq!(fence_status(&down_fence), PRODUCER_FAILED.to_errno());
        assert!(producer.is_pending());
        assert!(consumer.is_pending());
        assert!(downstream.is_pending());
    }

    #[test]
    fn clean_producer_settles_timestamp_free_chain_while_in_flight() {
        let contexts = FenceContexts::new(1, c_str!("asahi_pub_settle"), KEY).unwrap();
        let status = Arc::pin_init(VmStatus::new(), GFP_KERNEL).unwrap();
        let (producer, prod_fence) = make_pub(&contexts, &status, true);
        let (consumer, cons_fence) = make_pub(&contexts, &status, false);
        let (downstream, down_fence) = make_pub(&contexts, &status, false);

        Prepared::new(producer.clone(), core::iter::empty()).unwrap().activate();
        Prepared::new(consumer.clone(), core::iter::once(&producer)).unwrap().activate();
        Prepared::new(downstream.clone(), core::iter::once(&consumer)).unwrap().activate();

        assert!(producer.is_pending());
        assert!(consumer.is_pending());
        assert!(downstream.is_pending());

        // Producer completes cleanly while consumer and downstream are still
        // executing on the GPU: both timestamp-free publications settle at once
        // without signalling their own completion fences early.
        producer.finish(Ok([1, 2, 0, 0]));
        assert!(fence_status(&prod_fence) > 0);
        assert!(!producer.is_pending());
        assert!(!consumer.is_pending());
        assert!(!downstream.is_pending());
        assert_eq!(fence_status(&cons_fence), 0);
        assert_eq!(fence_status(&down_fence), 0);

        // Downstream finishing before consumer still publishes immediately.
        downstream.finish(Ok([5, 6, 0, 0]));
        assert!(fence_status(&down_fence) > 0);
        assert_eq!(fence_status(&cons_fence), 0);

        consumer.finish(Ok([3, 4, 0, 0]));
        assert!(fence_status(&cons_fence) > 0);
    }

    #[test]
    fn settled_publication_failing_later_delivers_error_to_late_successor() {
        let contexts = FenceContexts::new(1, c_str!("asahi_pub_settle_err"), KEY).unwrap();
        let status = Arc::pin_init(VmStatus::new(), GFP_KERNEL).unwrap();
        let (producer, _) = make_pub(&contexts, &status, true);
        let (consumer, cons_fence) = make_pub(&contexts, &status, false);
        let (early, early_fence) = make_pub(&contexts, &status, false);

        Prepared::new(producer.clone(), core::iter::empty()).unwrap().activate();
        Prepared::new(consumer.clone(), core::iter::once(&producer)).unwrap().activate();
        Prepared::new(early.clone(), core::iter::once(&consumer)).unwrap().activate();

        producer.finish(Ok([1, 2, 0, 0]));
        assert!(!consumer.is_pending());
        assert!(!early.is_pending());

        // Consumer's own GPU execution later fails: early successor was already
        // released at settlement, while a late successor added after publish
        // observes consumer's error.
        consumer.finish(Err(EIO));
        assert_eq!(fence_status(&cons_fence), EIO.to_errno());
        assert!(!consumer.is_pending());

        early.finish(Ok([3, 4, 0, 0]));
        assert!(fence_status(&early_fence) > 0);

        let (late, late_fence) = make_pub(&contexts, &status, false);
        Prepared::new(late.clone(), core::iter::once(&consumer)).unwrap().activate();
        late.finish(Ok([5, 6, 0, 0]));
        assert_eq!(fence_status(&late_fence), PRODUCER_FAILED.to_errno());
    }

    #[test]
    fn in_order_writer_finish_drains_zero_deferred_links() {
        let contexts = FenceContexts::new(1, c_str!("asahi_pub_lazy"), KEY).unwrap();
        let status = Arc::pin_init(VmStatus::new(), GFP_KERNEL).unwrap();
        let (producer, prod_fence) = make_pub(&contexts, &status, true);
        Prepared::new(producer.clone(), core::iter::empty()).unwrap().activate();

        let mut consumers = KVec::with_capacity(16, GFP_KERNEL).unwrap();
        for _ in 0..16 {
            let (cons, fence) = make_pub(&contexts, &status, false);
            Prepared::new(cons.clone(), core::iter::once(&producer))
                .unwrap()
                .activate();
            consumers.push((cons, fence), GFP_KERNEL).unwrap();
        }
        // Deferred links stay on each successor; producer has zero eager successors.
        assert!(producer.state.lock().successors.is_none());

        producer.finish(Ok([1, 2, 0, 0]));
        assert!(fence_status(&prod_fence) > 0);
        assert!(producer.is_settled_clean());

        for (cons, fence) in consumers {
            cons.finish(Ok([3, 4, 0, 0]));
            assert!(fence_status(&fence) > 0);
        }
    }

    #[test]
    fn deep_deferred_chain_releases_waiter_when_writer_finishes() {
        let contexts = FenceContexts::new(1, c_str!("asahi_pub_sub"), KEY).unwrap();
        let status = Arc::pin_init(VmStatus::new(), GFP_KERNEL).unwrap();
        let (writer, _) = make_pub(&contexts, &status, true);
        Prepared::new(writer.clone(), core::iter::empty()).unwrap().activate();

        let mut prev = writer.clone();
        let mut nodes = KVec::with_capacity(PENDING_PROBE_DEPTH + 2, GFP_KERNEL).unwrap();
        for _ in 0..(PENDING_PROBE_DEPTH + 2) {
            let (node, _) = make_pub(&contexts, &status, false);
            Prepared::new(node.clone(), core::iter::once(&prev))
                .unwrap()
                .activate();
            prev = node.clone();
            nodes.push(node, GFP_KERNEL).unwrap();
        }
        let (waiter, waiter_fence) = make_pub(&contexts, &status, true);
        Prepared::new(waiter.clone(), core::iter::once(&prev))
            .unwrap()
            .activate();

        waiter.finish(Ok([5, 6, 0, 0]));
        assert_eq!(fence_status(&waiter_fence), 0);
        writer.finish(Ok([1, 2, 0, 0]));
        assert!(fence_status(&waiter_fence) > 0);

        for node in nodes {
            node.finish(Ok([3, 4, 0, 0]));
        }
    }

    #[test]
    fn late_attachment_while_error_publish_in_flight_waits_for_error() {
        let contexts = FenceContexts::new(1, c_str!("asahi_pub_err_win"), KEY).unwrap();
        let status = Arc::pin_init(VmStatus::new(), GFP_KERNEL).unwrap();
        let (producer, _) = make_pub(&contexts, &status, true);
        let (consumer, cons_fence) = make_pub(&contexts, &status, false);
        let (early, early_fence) = make_pub(&contexts, &status, false);
        let (late, late_fence) = make_pub(&contexts, &status, false);

        Prepared::new(producer.clone(), core::iter::empty()).unwrap().activate();
        Prepared::new(consumer.clone(), core::iter::once(&producer)).unwrap().activate();
        Prepared::new(early.clone(), core::iter::once(&consumer)).unwrap().activate();
        Prepared::new(late.clone(), core::iter::once(&consumer)).unwrap().activate();

        producer.finish(Ok([1, 2, 0, 0]));
        assert!(!consumer.is_pending());
        assert!(!early.is_pending());

        // Consumer claims Err(EIO) before `publish()` runs off-lock.
        let claimed = {
            let mut state = consumer.state.lock();
            state.result = Some(Err(EIO));
            consumer.claim_locked(&mut state).unwrap()
        };
        assert_eq!(
            consumer.phase.load(Ordering::Acquire),
            PHASE_FAILING_AFTER_SETTLE
        );
        assert!(consumer.is_pending());
        assert!(!consumer.is_settled_clean());
        assert!(!consumer.failed_after_release());
        assert!(!consumer.state.lock().upstream_released);

        // A probing successor must keep its link until `consumer`'s error fence
        // actually signals, and a late attachment must wait on `state.successors`
        // instead of acknowledging success, while the already-released early
        // successor keeps its clean result.
        assert!(late.is_pending());
        late.finish(Ok([5, 6, 0, 0]));
        assert_eq!(fence_status(&late_fence), 0);
        early.finish(Ok([3, 4, 0, 0]));
        assert!(fence_status(&early_fence) > 0);

        Publication::drain(consumer.publish(claimed));
        assert_eq!(
            consumer.phase.load(Ordering::Acquire),
            PHASE_FAILED_AFTER_SETTLE
        );
        assert!(!consumer.is_pending());
        assert!(consumer.failed_after_release());
        assert_eq!(fence_status(&cons_fence), EIO.to_errno());
        assert_eq!(fence_status(&late_fence), PRODUCER_FAILED.to_errno());
        assert!(fence_status(&early_fence) > 0);
    }

    #[test]
    fn timestamp_free_failing_after_clean_producer_without_probe_clears_pending() {
        let contexts = FenceContexts::new(1, c_str!("asahi_pub_noprobe"), KEY).unwrap();
        let status = Arc::pin_init(VmStatus::new(), GFP_KERNEL).unwrap();
        let (producer, _) = make_pub(&contexts, &status, true);
        let (consumer, cons_fence) = make_pub(&contexts, &status, false);

        Prepared::new(producer.clone(), core::iter::empty()).unwrap().activate();
        Prepared::new(consumer.clone(), core::iter::once(&producer)).unwrap().activate();

        // Producer succeeds; consumer fails without any intervening `is_pending()` probe.
        producer.finish(Ok([1, 2, 0, 0]));
        consumer.finish(Err(ECANCELED));
        assert_eq!(fence_status(&cons_fence), ECANCELED.to_errno());
        assert_eq!(
            consumer.phase.load(Ordering::Acquire),
            PHASE_FAILED_AFTER_SETTLE
        );
        assert!(!consumer.is_pending());
        assert!(consumer.failed_after_release());
    }

    fn blocks() -> (usize, usize) {
        (BLOCKS[0].load(Ordering::Relaxed), BLOCKS[1].load(Ordering::Relaxed))
    }

    #[test]
    fn consumer_links_are_one_charged_allocation() {
        assert!(LINK_FLAGS.contains(GFP_KERNEL_ACCOUNT));
        let contexts = FenceContexts::new(1, c_str!("asahi_pub_block"), KEY).unwrap();
        let status = Arc::pin_init(VmStatus::new(), GFP_KERNEL).unwrap();
        let (a, _) = make_pub(&contexts, &status, true);
        let (b, _) = make_pub(&contexts, &status, true);
        let (c, _) = make_pub(&contexts, &status, true);
        for producer in [&a, &b, &c] {
            Prepared::new(producer.clone(), core::iter::empty()).unwrap().activate();
        }
        let (consumer, cons_fence) = make_pub(&contexts, &status, false);
        let start = blocks();
        Prepared::new(consumer.clone(), [&a, &b, &c].into_iter()).unwrap().activate();
        assert_eq!(blocks().0 - start.0, 1);

        // Error in the middle of the prefix: the consumer still waits for the last
        // producer, then inherits the failure.
        a.finish(Ok([1, 2, 0, 0]));
        b.finish(Err(EIO));
        consumer.finish(Ok([7, 8, 0, 0]));
        assert_eq!(fence_status(&cons_fence), 0);
        c.finish(Ok([3, 4, 0, 0]));
        assert_eq!(fence_status(&cons_fence), PRODUCER_FAILED.to_errno());

        assert_eq!(blocks().1 - start.1, 0);
        drop(consumer);
        assert_eq!(blocks(), (start.0 + 1, start.1 + 1));
    }

    #[test]
    fn link_block_is_freed_once_on_release_and_drop_paths() {
        let contexts = FenceContexts::new(1, c_str!("asahi_pub_block_free"), KEY).unwrap();
        let status = Arc::pin_init(VmStatus::new(), GFP_KERNEL).unwrap();

        // Release: timestamp-free consumer settles when both producers publish cleanly.
        let (a, _) = make_pub(&contexts, &status, true);
        let (b, _) = make_pub(&contexts, &status, true);
        Prepared::new(a.clone(), core::iter::empty()).unwrap().activate();
        Prepared::new(b.clone(), core::iter::empty()).unwrap().activate();
        let (consumer, cons_fence) = make_pub(&contexts, &status, false);
        let start = blocks();
        Prepared::new(consumer.clone(), [&a, &b].into_iter()).unwrap().activate();
        a.finish(Ok([1, 2, 0, 0]));
        assert!(consumer.is_pending());
        b.finish(Ok([3, 4, 0, 0]));
        assert!(!consumer.is_pending());
        consumer.finish(Ok([5, 6, 0, 0]));
        assert!(fence_status(&cons_fence) > 0);
        drop(consumer);
        assert_eq!(blocks(), (start.0 + 1, start.1 + 1));

        // Setup that fails before activation drops its block unused.
        let (late, _) = make_pub(&contexts, &status, false);
        let start = blocks();
        drop(Prepared::new(late.clone(), [&a, &b].into_iter()).unwrap());
        assert_eq!(blocks(), (start.0 + 1, start.1 + 1));

        // A successor dropped with its links still deferred frees its block once.
        let (stuck, _) = make_pub(&contexts, &status, true);
        Prepared::new(stuck.clone(), core::iter::empty()).unwrap().activate();
        let (waiter, _) = make_pub(&contexts, &status, false);
        let start = blocks();
        Prepared::new(waiter.clone(), core::iter::once(&stuck)).unwrap().activate();
        drop(waiter);
        assert_eq!(blocks(), (start.0 + 1, start.1 + 1));

        // A predecessor dropped before it publishes releases the links installed in it:
        // the waiter's `finish()` attaches its deferred link first.
        let (waiter, _) = make_pub(&contexts, &status, false);
        let start = blocks();
        Prepared::new(waiter.clone(), core::iter::once(&stuck)).unwrap().activate();
        waiter.finish(Ok([1, 2, 0, 0]));
        assert!(stuck.state.lock().successors.is_some());
        drop(stuck);
        assert_eq!(blocks().1 - start.1, 0);
        drop(waiter);
        assert_eq!(blocks(), (start.0 + 1, start.1 + 1));

        // No predecessors: no block at all.
        let (alone, _) = make_pub(&contexts, &status, false);
        let start = blocks();
        Prepared::new(alone.clone(), core::iter::empty()).unwrap().activate();
        assert_eq!(blocks(), start);
    }
}
