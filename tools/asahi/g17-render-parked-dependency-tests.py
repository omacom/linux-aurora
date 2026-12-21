#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""A render whose compute dependency is parked for replay waits for it, within a bound.

A compute command a recovery dropped leaves its ring and waits, parked, until an event pass
republishes or fails it. Until then a render that waits for it has no kick to name, and
`compute::Queue::dependency_checked()` refuses it with EAGAIN. The event pass needs the device
mutex, which every publication attempt takes as well.

The production publication loop and its waits (`runtime/render/submit.rs`:
`render_with_lease()`, `publication_open()` to `wait_compute_dependency()`, `WaitClock`) and the
production refusal (`queue/compute.rs`: `replay_through()`, `note_pending_failed()`,
`dependency()`, `dependency_checked()`) run here against a modelled clock and event worker.
Preparation itself, allocation and the firmware are stubs. It checks that a sleeping publisher

- makes at most one further attempt before each wait, holds neither the device mutex nor a
  preparation lease while it waits, and requests an event pass first;
- publishes behind the replacement kick as soon as the replay notifies, also after the longest a
  replay may stay parked (a live consumer, then a full work ring);
- fails with the producer's error once a failed replay's fence signals, and not before;
- gives up at one deadline, and at once when cancelled;

and that the submitting ioctl falls back without waiting, that a busy pair keeps its own bound and
wake-up, and that an attempt's queued completions are signalled off the device mutex before the
next wait.

Each `--mutation` restores an old behaviour or drops one part of the rule and must fail.
"""
from pathlib import Path
import argparse
import os
import re
import subprocess
import tempfile

G17 = Path(__file__).resolve().parents[2] / 'drivers/gpu/drm/asahi/g17'


def item(source, signature):
    """The item that starts at `signature`, through its closing brace."""
    assert source.count(signature) == 1, signature
    start = source.index(signature)
    begin = source.index('{', start)
    depth, end = 1, begin + 1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[start:end]


def constant(source, name):
    found = re.findall(r'^(?:pub\(\w+\) )?(const ' + name + r': [^;]+;)', source, re.M)
    assert len(found) == 1, name
    return found[0]


def fixture():
    submit = (G17 / 'runtime/render/submit.rs').read_text()
    compute = (G17 / 'queue/compute.rs').read_text()
    job = (G17 / 'job.rs').read_text()
    # The waits of one publication, in source order.
    first = '    /// Conditions which end a publication that has not become visible yet.\n'
    last = '    /// Render capacity is short: '
    assert submit.count(first) == 1 and submit.count(last) == 1
    waits = submit[submit.index(first):submit.index(last)]
    backend = waits + item(submit, 'fn render_with_lease(')
    clock = '\n'.join([
        constant(submit, 'CAPACITY_PAUSE_MIN_NS'), constant(submit, 'CAPACITY_PAUSE_MAX_NS'),
        '#[derive(Default)]', item(submit, 'struct WaitClock {'), item(submit, 'impl WaitClock {'),
        item(submit, 'fn recovery_wait_ns()')])
    queue = '\n'.join(item(compute, signature) for signature in [
        'pub(crate) fn replay_through(', 'pub(crate) fn note_pending_failed(',
        'pub(crate) fn dependency(', 'pub(crate) fn dependency_checked('])
    order = item(job, 'pub(crate) fn contains(')
    consumer_wait = constant((G17 / 'runtime/compute_replay.rs').read_text(), 'CONSUMER_WAIT_NS')
    queue_wait = constant((G17 / 'preparation.rs').read_text(), 'QUEUE_WAIT_NS')
    timeout = (G17 / 'timeout.rs').read_text()
    timeouts = '\n'.join('pub(crate) ' + constant(timeout, name) for name in [
        'POLL_MS', 'EXECUTION_RENEWALS', 'MAX_RENEWALS', 'RECOVERY_WAIT_MS'])
    ring_wait = constant((G17 / 'runtime.rs').read_text(), 'WORK_RING_WAIT_NS').replace(
        'super::job::TIMEOUT_MS', 'crate::g17::timeout::POLL_MS')
    assert 'TIMEOUT_MS: kernel::time::Msecs = super::timeout::POLL_MS;' in job

    def host(code):
        return code.replace('super::super::', 'rt::')

    return r'''
#![allow(warnings)]
use std::cell::{Cell, RefCell, RefMut};
use std::collections::VecDeque;
use std::rc::Rc;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::Arc;

pub type Result<T = ()> = std::result::Result<T, i32>;
pub const EIO: i32 = -5;
pub const EAGAIN: i32 = -11;
pub const EFAULT: i32 = -14;
pub const EBUSY: i32 = -16;
pub const ENODEV: i32 = -19;
pub const ENOSPC: i32 = -28;
pub const ETIMEDOUT: i32 = -110;
pub const FALLBACK: i32 = -115;
pub const ECANCELED: i32 = -125;
const MS: u64 = 1_000_000;

mod g17 {
    pub(crate) mod timeout {
''' + timeouts + r'''
    }
    pub(crate) mod preparation { pub(crate) ''' + queue_wait + r''' }
    pub(crate) mod context {
        pub(crate) const RENDER_CHANNEL_PENDING: i32 = -1000;
        #[derive(Clone, Copy, Debug, Eq, PartialEq)]
        pub(crate) enum WorkStateBusy { Order, Full }
    }
    pub(crate) mod dependency { pub(crate) const PRODUCER_FAILED: i32 = crate::ECANCELED; }
    pub(crate) mod availability { pub(crate) use crate::Availability; }
    pub(crate) mod recovery {
        pub(crate) struct Memory;
        impl Memory { pub(crate) fn recovery_state(_: &crate::Init) -> crate::Result<u32> { Ok(0) } }
    }
    pub(crate) mod command {
        pub(crate) enum Validated { Compute { visible_completion: bool }, Render }
    }
    pub(crate) mod job {
        #[derive(Clone, Copy, Debug, PartialEq)]
        pub(crate) enum Engine { Render, Compute }
        #[derive(Default)]
        pub(crate) struct Order { pub(crate) sequence: u64, pub(crate) wait_through: [Option<u64>; 2] }
        impl Order {
''' + order + r'''
        }
        pub(crate) fn fence_status(fence: &crate::CompletionFence) -> i32 { fence.0.get() }
    }
    pub(crate) mod fw { pub(crate) mod kick {
        #[derive(Clone, Copy, Debug, PartialEq)]
        pub(crate) struct KickTimestamp(u64);
        impl KickTimestamp { pub(crate) fn new(kick: u64) -> Option<Self> { Some(Self(kick)) } }
        #[derive(Clone, Copy, Debug, PartialEq)]
        pub(crate) struct KickDependency(pub(crate) u8, pub(crate) KickTimestamp);
        impl KickDependency {
            pub(crate) fn new(qid: u8, kick: KickTimestamp) -> Option<Self> { Some(Self(qid, kick)) }
        }
    } }
}
use g17::fw::kick::{KickDependency, KickTimestamp};
use g17::job::Order;

mod rt {
    pub(crate) use crate::PublicationBatch;
    pub(crate) fn now_ns() -> u64 { crate::NOW.with(|now| now.get()) }
    pub(crate) ''' + ring_wait + r'''
}
''' + consumer_wait + r'''

// The modelled clock, and the event worker's steps on it.
thread_local! {
    static NOW: Cell<u64> = const { Cell::new(0) };
    static STEPS: RefCell<VecDeque<(u64, Box<dyn FnOnce()>)>> = const { RefCell::new(VecDeque::new()) };
    static STATE_HELD: Cell<bool> = const { Cell::new(false) };
    static LEASES: Cell<usize> = const { Cell::new(0) };
    static BLOCKS: Cell<usize> = const { Cell::new(0) };
    static ATTEMPTS: Cell<usize> = const { Cell::new(0) };
    static REQUESTED: Cell<bool> = const { Cell::new(false) };
}
fn now() -> u64 { rt::now_ns() }
/// Runs the worker's steps due by `until`, up to and including the first that ends `done`.
fn advance_until(until: u64, done: impl Fn() -> bool) {
    loop {
        let due = STEPS.with(|steps| steps.borrow().front().is_some_and(|(at, _)| *at <= until));
        if !due { break; }
        let (at, step) = STEPS.with(|steps| steps.borrow_mut().pop_front().unwrap());
        NOW.with(|now| now.set(now.get().max(at)));
        step();
        if done() { return; }
    }
    NOW.with(|now| now.set(now.get().max(until)));
}
fn at(when: u64, step: impl FnOnce() + 'static) {
    STEPS.with(|steps| steps.borrow_mut().push_back((when, Box::new(step))));
}

pub struct Availability { name: &'static str, generation: Cell<u64>, blocks: Cell<usize> }
impl Availability {
    fn new(name: &'static str) -> Self { Self { name, generation: Cell::new(0), blocks: Cell::new(0) } }
    fn observe(&self) -> u64 { self.generation.get() }
    fn notify(&self) { self.generation.set(self.generation.get() + 1); }
    fn block(&self, sample: u64, ms: u32, _interruptible: bool) -> Result {
        assert!((1..=10).contains(&ms), "waits are sliced for cancellation");
        assert!(!STATE_HELD.with(Cell::get), "a publisher waits without the device mutex");
        assert_eq!(LEASES.with(Cell::get), 0, "a publisher waits without a preparation lease");
        assert!(REQUESTED.with(|requested| requested.replace(false)), "an event pass was requested");
        BLOCKS.with(|blocks| blocks.set(blocks.get() + 1));
        self.blocks.set(self.blocks.get() + 1);
        if self.generation.get() == sample {
            advance_until(now() + u64::from(ms) * MS, || self.generation.get() != sample);
        }
        Ok(())
    }
}

/// A completion fence: 0 until it signals, then 1 or a negative error.
#[derive(Clone, Default)]
pub struct CompletionFence(Rc<Cell<i32>>);
pub struct VmStatus;
impl VmStatus { fn get(&self) -> i32 { 0 } }
pub struct WorkState { returns: Availability }
impl WorkState {
    fn acquire_detailed(&self, engine: g17::job::Engine) -> Result<std::result::Result<u32, g17::context::WorkStateBusy>> {
        assert_eq!(engine, g17::job::Engine::Render);
        Ok(Ok(1))
    }
    fn acquire(&self, engine: g17::job::Engine) -> Result<u32> {
        match self.acquire_detailed(engine)? {
            Ok(w) => Ok(w),
            Err(_) => Err(EBUSY),
        }
    }
    fn returns(&self) -> &Availability { &self.returns }
    fn turn_domain(&self) -> &Availability { &self.returns }
}
pub struct Completion {
    status: Arc<VmStatus>, fence: CompletionFence, work: WorkState, consumer: Cell<bool>,
    lease: RefCell<Option<RenderLease>>,
}
impl Completion {
    fn sources(&self) -> Option<()> { None }
    fn status(&self) -> &Arc<VmStatus> { &self.status }
    fn fence(&self) -> CompletionFence { self.fence.clone() }
    fn work_state(&self) -> Result<&WorkState> { Ok(&self.work) }
    fn note_firmware_consumer(&self) { self.consumer.set(true); }
    fn attach_render_lease(&self, lease: RenderLease) -> Result { *self.lease.borrow_mut() = Some(lease); Ok(()) }
    fn detach_render_lease(&self) -> Option<RenderLease> { self.lease.borrow_mut().take() }
}
pub struct Packet {
    command: g17::command::Validated, order: Order, completion: Arc<Completion>,
    producers: Vec<CompletionFence>, published: Cell<bool>, cancel_at: Cell<u64>,
}
impl Packet {
    fn check_firmware_producers(&self) -> Result {
        if self.producers.iter().any(|fence| fence.0.get() < 0) { Err(g17::dependency::PRODUCER_FAILED) } else { Ok(()) }
    }
    fn check_dependencies(&self) -> Result { self.check_firmware_producers() }
    fn cancel_requested(&self) -> bool { now() >= self.cancel_at.get() }
    fn is_published(&self) -> bool { self.published.get() }
}
fn packet(status: &Arc<VmStatus>, order: Order, command: g17::command::Validated, producers: Vec<CompletionFence>) -> Arc<Packet> {
    Arc::new(Packet {
        command, order, producers, published: Cell::new(false), cancel_at: Cell::new(u64::MAX),
        completion: Arc::new(Completion {
            status: status.clone(), fence: CompletionFence::default(), consumer: Cell::new(false),
            work: WorkState { returns: Availability::new("work") }, lease: RefCell::new(None),
        }),
    })
}

pub struct Flags;
pub const GFP_KERNEL: Flags = Flags;
pub struct KVec<T>(Vec<T>);
impl<T> KVec<T> { fn push(&mut self, value: T, _: Flags) -> Result { self.0.push(value); Ok(()) } }
impl<T> std::ops::Deref for KVec<T> { type Target = Vec<T>; fn deref(&self) -> &Vec<T> { &self.0 } }
impl<T> std::ops::DerefMut for KVec<T> { fn deref_mut(&mut self) -> &mut Vec<T> { &mut self.0 } }
#[derive(Clone, Copy)]
pub struct Ticket { kick: u64 }
pub struct Active { packet: Arc<Packet>, ticket: Option<Ticket> }
/// One compute queue of the render's owner.
pub struct Queue {
    owner: Option<u64>, active: VecDeque<Active>, replays: VecDeque<Arc<Packet>>,
    pending_failed: KVec<(u64, CompletionFence)>, quarantined: bool, spared_quarantine: bool,
}
impl Queue {
    fn qid(&self) -> u8 { 28 }
''' + queue + r'''
}

pub struct DeferredBatch { failed: Vec<CompletionFence>, finished: usize }
pub type PublicationBatch<'a> = DeferredBatch;
impl DeferredBatch {
    fn new() -> Self { Self { failed: Vec::new(), finished: 0 } }
    fn ensure(&mut self) -> Result<&mut DeferredBatch> { Ok(self) }
    fn doorbells_mut(&mut self) -> Option<&mut ()> { None }
    fn is_idle(&self) -> bool { self.failed.is_empty() }
    fn finish(&mut self) {
        assert!(!STATE_HELD.with(Cell::get), "fences signal off the device mutex");
        for fence in self.failed.drain(..) { fence.0.set(EIO); }
        self.finished += 1;
    }
}

pub struct RenderLease(u8);
impl RenderLease { fn slot(&self) -> u8 { self.0 } }
pub struct Request;
impl Request { fn of(_: &Packet) -> Self { Self } }
pub struct Pool;
impl Pool {
    fn try_acquire_render(&self, _: u64, _: u32, _: Request) -> Result<Option<RenderLease>> { Ok(None) }
    fn spared_quarantined(&self, _: u64) -> bool { false }
}
pub struct Init;
pub struct Recovery;
impl Recovery { fn pending(&self) -> bool { false } }
pub struct Queues { admission: Pool, compute: Queue }
pub struct Firmware { recovery: Recovery, init: Init, queues: Queues }
pub struct Held<'a>(RefMut<'a, Option<Box<Firmware>>>);
impl Drop for Held<'_> { fn drop(&mut self) { STATE_HELD.with(|held| held.set(false)); } }
impl std::ops::Deref for Held<'_> { type Target = Option<Box<Firmware>>; fn deref(&self) -> &Self::Target { &self.0 } }
impl std::ops::DerefMut for Held<'_> { fn deref_mut(&mut self) -> &mut Self::Target { &mut self.0 } }
pub struct State(RefCell<Option<Box<Firmware>>>);
impl State {
    fn lock(&self) -> Held<'_> {
        let held = self.0.borrow_mut();
        STATE_HELD.with(|flag| flag.set(true));
        Held(held)
    }
}
pub struct Lease;
impl Lease {
    fn new() -> Self { LEASES.with(|leases| leases.set(leases.get() + 1)); Self }
    fn is_current(&self) -> bool { true }
}
impl Drop for Lease { fn drop(&mut self) { LEASES.with(|leases| leases.set(leases.get() - 1)); } }
pub struct Gate;
impl Gate {
    fn enter(&self, _interruptible: bool) -> Result<Lease> { Ok(Lease::new()) }
    fn snapshot(&self) -> u64 { 0 }
    fn wait_closure(&self, _: u64, _: u64) -> Result { unreachable!("no recovery here") }
}
pub struct Shared {
    preparations: Gate, state: State, crashed: AtomicBool, renders: Availability, progress: Availability,
}
impl Shared { fn queue_events(&self) { REQUESTED.with(|requested| requested.set(true)); } }
pub struct Context;
impl Context { fn is_current(&self) -> bool { true } }

''' + clock + r'''

/// What a publication attempt meets before its dependencies.
#[derive(Clone, Copy, PartialEq)]
enum Refusal { None, Busy, Batch }
/// The host work of one attempt: pair loan, preparation, discard.
const ATTEMPT_NS: u64 = 20_000;
pub struct Backend {
    owner: u64, shared: Shared, context: Context, admission: Pool, direct_slot: AtomicU32,
    refusal: Cell<Refusal>, kick: Cell<Option<Option<KickDependency>>>,
}
impl Backend {
    fn sources_published(&self, _: &Packet) -> Result<bool> { unreachable!() }
    fn wait_render_sources(&self, _: &Packet, _: &mut WaitClock, _: bool) -> Result { Ok(()) }
    fn admission_open(&self) -> Result { Ok(()) }
    fn render_pairs(&self, _: &Packet) -> u8 { 1 }
    fn render_direct(&self, _: &Arc<Packet>, _: u8, _: &mut rt::PublicationBatch<'_>) -> Option<Result> { None }
    fn flush_inline_doorbell_inner(&self, _: &mut ()) -> Result { Ok(()) }
    fn acquire_render_with_ids(&self, _: &Arc<Packet>, early: Option<RenderLease>, _: bool) -> Result<(RenderLease, bool)> {
        Ok((early.unwrap_or(RenderLease(1)), false))
    }
    fn enter_preparation(&self, _: bool) -> Result<Lease> { Ok(Lease::new()) }
    fn ensure_render(&self, _: &Arc<Packet>, _: u8, _: bool) -> Result { Ok(()) }
    fn wait_render_capacity(&self, _: &mut Option<u64>, _: &mut WaitClock, _: bool) -> Result { unreachable!("no capacity wait here") }
    /// One attempt: prepared off the device mutex, then refused or published under it.
    fn prepare_render(&self, _slot: u8, packet: &Arc<Packet>, deferred: &mut DeferredBatch, sleep: bool,
        outer_wait: &mut Option<(Arc<Availability>, u64)>) -> Result {
        *outer_wait = None;
        let lease = self.enter_preparation(sleep)?;
        let attempts = ATTEMPTS.with(|attempts| { attempts.set(attempts.get() + 1); attempts.get() });
        assert!(attempts <= 2 * (BLOCKS.with(Cell::get) + 1), "a refused publication waits before it retries");
        advance_until(now() + ATTEMPT_NS, || false);
        let mut state = self.shared.state.lock();
        let firmware = (*state).as_deref_mut().ok_or(ENODEV)?;
        match self.refusal.get() {
            Refusal::None => {}
            Refusal::Busy => return Err(EBUSY),
            Refusal::Batch => {
                deferred.failed.extend(packet.producers.iter().cloned());
                return Err(EAGAIN);
            }
        }
        let queue = &firmware.queues.compute;
        let dependency = queue.dependency(self.owner, packet.completion.status(), packet.order.wait_through[1], 0)?;
        packet.check_firmware_producers()?;
        assert!(packet.producers.iter().all(|fence| fence.0.get() != 0) || dependency.is_some(),
            "published ahead of a dependency without a kick");
        self.kick.set(Some(dependency));
        packet.published.set(true);
        Ok(())
    }
''' + host(backend) + r'''
}

#[cfg(test)]
mod tests {
    use super::*;

    const OWNER: u64 = 7;
    const COMPUTE: u64 = 5;
    /// The longest a replay stays parked: behind a live consumer, then for work-ring room.
    const LONGEST_PARKED: u64 = CONSUMER_WAIT_NS + rt::WORK_RING_WAIT_NS - MS;

    struct Setup { backend: Rc<Backend>, render: Arc<Packet>, command: Arc<Packet> }

    /// A compute command parked for replay, and a render waiting through `through`.
    fn parked(through: u64) -> Setup {
        NOW.with(|now| now.set(0));
        STEPS.with(|steps| steps.borrow_mut().clear());
        for count in [&BLOCKS, &ATTEMPTS, &LEASES] { count.with(|count| count.set(0)); }
        for flag in [&REQUESTED, &STATE_HELD] { flag.with(|flag| flag.set(false)); }
        let status = Arc::new(VmStatus);
        let command = packet(&status, Order { sequence: COMPUTE, ..Order::default() },
            g17::command::Validated::Compute { visible_completion: true }, vec![]);
        let render = packet(&status, Order { sequence: 1, wait_through: [None, Some(through)] },
            g17::command::Validated::Render, vec![command.completion.fence()]);
        let compute = Queue {
            owner: Some(OWNER), active: VecDeque::new(), replays: VecDeque::from([command.clone()]),
            pending_failed: KVec(Vec::new()), quarantined: false, spared_quarantine: false,
        };
        let backend = Rc::new(Backend {
            owner: OWNER, context: Context, admission: Pool, direct_slot: AtomicU32::new(0),
            refusal: Cell::new(Refusal::None), kick: Cell::new(None),
            shared: Shared {
                preparations: Gate, crashed: AtomicBool::new(false),
                renders: Availability::new("renders"), progress: Availability::new("progress"),
                state: State(RefCell::new(Some(Box::new(Firmware {
                    recovery: Recovery, init: Init, queues: Queues { admission: Pool, compute },
                })))),
            },
        });
        Setup { backend, render, command }
    }

    impl Setup {
        /// The event pass at `when` republishes the parked command with kick 9.
        fn republishes(&self, when: u64) {
            let (backend, command) = (self.backend.clone(), self.command.clone());
            at(when, move || {
                {
                    let mut state = backend.shared.state.lock();
                    let queue = &mut state.as_deref_mut().unwrap().queues.compute;
                    assert!(Arc::ptr_eq(&queue.replays.pop_front().unwrap(), &command));
                    queue.active.push_back(Active { packet: command, ticket: Some(Ticket { kick: 9 }) });
                }
                backend.shared.progress.notify();
            });
        }
        /// The event pass at `when` fails it; its fence signals `delay` later.
        fn fails(&self, when: u64, delay: u64) {
            let (backend, command) = (self.backend.clone(), self.command.clone());
            at(when, move || {
                let mut state = backend.shared.state.lock();
                let queue = &mut state.as_deref_mut().unwrap().queues.compute;
                queue.replays.pop_front().unwrap();
                queue.note_pending_failed(&command);
                backend.shared.progress.notify();
            });
            let (backend, command) = (self.backend.clone(), self.command.clone());
            at(when + delay, move || {
                command.completion.fence.0.set(-61);
                backend.shared.progress.notify();
            });
        }
        fn publish(&self, early: Option<RenderLease>) -> Result {
            self.backend.render_with_lease(&self.render, early, &mut DeferredBatch::new())
        }
        fn blocks(&self) -> (usize, usize) {
            (self.backend.shared.progress.blocks.get(), self.backend.shared.renders.blocks.get())
        }
    }

    #[test]
    fn a_parked_dependency_is_waited_for_and_its_replacement_kick_named() {
        for when in [MS, CONSUMER_WAIT_NS + 4 * MS, LONGEST_PARKED] {
            let setup = parked(COMPUTE);
            setup.republishes(when);
            assert_eq!(setup.publish(None), Ok(()));
            assert!(setup.render.is_published());
            assert_eq!(setup.backend.kick.get(),
                Some(KickDependency::new(28, KickTimestamp::new(9).unwrap())));
            assert!(setup.command.completion.consumer.get(), "the replayed command has a consumer");
            assert!(now() >= when && now() <= when + MS, "published {} ns after the replay", now() - when);
            let (progress, renders) = setup.blocks();
            assert!(progress != 0 && renders == 0, "woken by the replay's notification");
        }
    }

    #[test]
    fn a_failed_dependency_fails_the_render_once_its_fence_signals() {
        for delay in [0, 3 * MS, 45 * MS] {
            let setup = parked(COMPUTE);
            setup.fails(50 * MS, delay);
            assert_eq!(setup.publish(None), Err(g17::dependency::PRODUCER_FAILED));
            assert!(!setup.render.is_published());
            let end = 50 * MS + delay;
            assert!(now() >= end && now() <= end + MS, "failed {} ns after the signal", now() - end);
        }
    }

    #[test]
    fn a_dependency_that_stays_parked_ends_at_one_deadline() {
        let setup = parked(COMPUTE);
        let bound = g17::preparation::QUEUE_WAIT_NS.min(recovery_wait_ns());
        assert!(bound > LONGEST_PARKED, "a replay ends before its consumer gives up");
        at(bound + 60 * MS, || panic!("the wait ends at its deadline"));
        assert_eq!(setup.publish(None), Err(ETIMEDOUT));
        assert!(now() >= bound && now() <= bound + 20 * MS, "ended at {}", now());
        assert!(!setup.render.is_published());
    }

    #[test]
    fn a_cancelled_render_stops_waiting() {
        let setup = parked(COMPUTE);
        setup.render.cancel_at.set(15 * MS);
        at(60 * MS, || panic!("cancellation is seen within one slice"));
        assert_eq!(setup.publish(None), Err(ECANCELED));
        assert!(now() <= 26 * MS);
    }

    #[test]
    fn the_submitting_ioctl_falls_back_without_waiting() {
        let setup = parked(COMPUTE);
        assert_eq!(setup.publish(Some(RenderLease(1))), Err(FALLBACK));
        assert_eq!((setup.blocks(), ATTEMPTS.with(Cell::get)), ((0, 0), 1));
        assert!(!REQUESTED.with(Cell::get));
    }

    #[test]
    fn a_command_outside_the_frontier_or_of_another_owner_is_no_dependency() {
        let setup = parked(COMPUTE - 1);
        setup.command.completion.fence.0.set(1);
        assert_eq!(setup.publish(None), Ok(()));
        assert_eq!((setup.backend.kick.get(), ATTEMPTS.with(Cell::get)), (Some(None), 1));
        let setup = parked(COMPUTE);
        setup.command.completion.fence.0.set(1);
        setup.backend.shared.state.lock().as_deref_mut().unwrap().queues.compute.owner = Some(OWNER + 1);
        assert_eq!(setup.publish(None), Ok(()));
        assert_eq!((setup.backend.kick.get(), ATTEMPTS.with(Cell::get)), (Some(None), 1));
    }

    #[test]
    fn a_busy_pair_keeps_its_own_bound_and_wake_up() {
        let setup = parked(COMPUTE);
        setup.backend.refusal.set(Refusal::Busy);
        at(rt::WORK_RING_WAIT_NS + 60 * MS, || panic!("a busy pair ends at its deadline"));
        assert_eq!(setup.publish(None), Err(ETIMEDOUT));
        assert!(now() >= rt::WORK_RING_WAIT_NS);
        let (progress, renders) = setup.blocks();
        assert!(progress == 0 && renders != 0, "pair returns signal the render domain");
    }

    #[test]
    fn queued_completions_are_signalled_before_the_wait() {
        for early in [false, true] {
            let setup = parked(COMPUTE);
            setup.backend.refusal.set(Refusal::Batch);
            let mut deferred = DeferredBatch::new();
            assert_eq!(setup.backend.render_with_lease(&setup.render, early.then_some(RenderLease(1)), &mut deferred),
                Err(g17::dependency::PRODUCER_FAILED), "early {early}: the failed producer ends the retry");
            assert_eq!((deferred.finished, deferred.is_idle()), (1, true));
            assert_eq!((setup.blocks(), ATTEMPTS.with(Cell::get)), ((0, 0), 1), "early {early}");
        }
    }
}
'''


WAIT = 'self.wait_compute_dependency(&mut parked, &mut progress, sleep, packet)?;'
# Each restores an old behaviour or drops one part of the rule.
MUTATIONS = {
    # The old loop: EAGAIN without a recovery goes straight to the next attempt.
    'spin': [('                    } else {\n                        ' + WAIT,
              '                    } else if !sleep {\n                        return Err(FALLBACK);'),
             ('let mut progress = None;', 'let mut progress: Option<u64> = None;')],
    'renewed-clock': [(WAIT, WAIT.replace('&mut parked', '&mut WaitClock::default()'))],
    'short-bound': [('self.wait_deadline(clock, crate::g17::preparation::QUEUE_WAIT_NS)?',
                     'self.wait_deadline(clock, rt::WORK_RING_WAIT_NS)?')],
    'render-domain': [('self.wait_domain(&self.shared.progress, sample, deadline, packet)',
                       'self.wait_domain(&self.shared.renders, sample, deadline, packet)')],
    'no-event-pass': [('        self.shared.queue_events();\n        self.wait_domain(&self.shared.progress,',
                       '        self.wait_domain(&self.shared.progress,')],
    'ioctl-waits': [('        if !sleep {\n            return Err(FALLBACK);\n        }\n'
                     '        let deadline = self.wait_deadline(clock, crate::g17::preparation::QUEUE_WAIT_NS)?;',
                     '        let deadline = self.wait_deadline(clock, crate::g17::preparation::QUEUE_WAIT_NS)?;'),
                    ('                    } else if !sleep {\n                        return Err(FALLBACK);\n'
                     '                    } else if packet.completion.sources().is_some()',
                     '                    } else if packet.completion.sources().is_some()')],
    'busy-waits-here': [('                    } else if error == EBUSY {\n',
                         '                    } else if false {\n')],
    # The refusal itself: a parked or not yet signalled failed command is no dependency.
    'parked-unseen': [('if self.replay_through(through)\n', 'if false\n')],
    'failed-unseen': [('            || self.pending_failed.iter().any(', '            || false && self.pending_failed.iter().any(')],
    # The attempt's completions stay queued across the wait, or signal before dependencies are read.
    'batch-kept': [('                    if !deferred.is_idle() {', '                    if false {')],
    'batch-unchecked': [('                        if sleep {\n                            packet.check_dependencies()?;\n'
                         '                        } else {\n                            packet.check_firmware_producers()?;\n'
                         '                        }\n', '')],
}


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n', 1)[0])
    ap.add_argument('--mutation', choices=sorted(MUTATIONS))
    args = ap.parse_args()
    code = fixture()
    for old, new in MUTATIONS.get(args.mutation, []):
        assert code.count(old) == 1, (args.mutation, code.count(old), old)
        code = code.replace(old, new)
    with tempfile.TemporaryDirectory(prefix='g17-render-parked-') as tmp:
        path = Path(tmp) / 'parked.rs'
        binary = path.with_suffix('')
        path.write_text(code)
        subprocess.run([os.environ.get('RUSTC', 'rustc'), '--edition=2021', '--test', str(path),
                        '-o', str(binary)], check=True)
        # A killed mutant exits with the failed test's panic in its output.
        result = subprocess.run([str(binary)], timeout=120)
        if result.returncode:
            raise SystemExit(result.returncode)


if __name__ == '__main__':
    main()
