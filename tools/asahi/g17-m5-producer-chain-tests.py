#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Host unit and mutation tests for M5 Hop C Stage C2: converting a cross-queue firmware source
whose own queue still has a pending host timestamp publication.

A consumer C on one queue waits for B, a timestamp-free command of another queue that sits
behind T, a pending host timestamp writer of its own queue. Stage C2 converts B into a firmware
wait anyway and keeps both host guarantees B's pending publication gave:

- C's publication is chained behind B's pending publications, so C's public fence signals only
  after T's host timestamp write, and T's (or B's) failure reaches C;
- a C that reads or resets queries on the GPU (a query-access compute) waits on the host for T's
  completion fence only, never for B.

It also covers the Stage C1 retirement hole: a source whose last member retired on the GPU while
its publication is still pending is not complete, so it must be chained, not skipped.

The compiled harness runs production code extracted from:
- drivers/gpu/drm/asahi/g17/fence.rs (Submission::add_pending_publication,
  pending_publication_links, has_pending_publication, mark_enqueued)
- drivers/gpu/drm/asahi/g17/sync_input.rs (Chain, retired_source_complete)
- drivers/gpu/drm/asahi/g17/completion/publication.rs (State, Link, Publication, Prepared)
- drivers/gpu/drm/asahi/g17/queue/mod.rs (same_engine_wait_completed, chained_host_waits)
plus structural checks of their callers in queue/mod.rs, runtime/backend.rs, runtime.rs and
runtime/render/submit.rs.
"""
import argparse
import os
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
G17 = ROOT / 'drivers/gpu/drm/asahi/g17'

MUTATIONS = (
    'probe-with-submission-locked',
    # Compiled (behavioural) controls.
    'links-skip-pending',
    'links-drop-timestamp-waits',
    'links-ignore-pubs-attached',
    'chain-duplicates-links',
    'retired-skips-pending',
    'query-waits-render',
    'query-waits-never',
    'attach-drops-timestamp-waits',
    'clear-keeps-timestamp-waits',
    # Structural controls.
    'enqueue-drops-links',
    'enqueue-no-host-predecessors',
    'enqueue-skips-chained-inherit',
    'enqueue-skips-chained-host-waits',
    'enqueue-attach-no-waits',
    'backend-compute-refuses-pending',
    'backend-render-refuses-pending',
    'backend-compute-skips-retired',
    'backend-render-skips-retired',
    'guard-compute-rejects-chained',
    'guard-direct-compute-rejects-chained',
    'guard-direct-render-rejects-chained',
    'guard-render-rejects-chained',
)


def fail(message):
    print(f'FAIL line 1: {message}')
    sys.exit(1)


def item(source, signature):
    if source.count(signature) != 1:
        fail(f'expected 1 occurrence of {signature!r}, found {source.count(signature)}')
    start = source.index(signature)
    begin = source.index('{', start)
    depth, end = 1, begin + 1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[start:end]


def mutate(text, old, new, mutation, name, count=1):
    if mutation != name:
        return text
    if text.count(old) < count:
        fail(f'mutation {name!r} target not found')
    return text.replace(old, new, count)


def ordered(where, text, *needles):
    pos = -1
    for needle in needles:
        idx = text.find(needle, pos + 1)
        if idx < 0:
            line = text[:max(pos, 0)].count('\n') + 1
            print(f'FAIL line {line}: {where}: missing or out of order: {needle!r}')
            sys.exit(1)
        pos = idx


def structural(mutation):
    queue_mod = (G17 / 'queue/mod.rs').read_text()
    backend_rs = (G17 / 'runtime/backend.rs').read_text()
    runtime_rs = (G17 / 'runtime.rs').read_text()
    submit_rs = (G17 / 'runtime/render/submit.rs').read_text()

    enqueue = item(queue_mod, '    fn enqueue(')
    enqueue = mutate(enqueue, '                        Iterator::chain(ordering.predecessors.iter().copied(), links.iter()),',
                     '                        ordering.predecessors.iter().copied(),', mutation, 'enqueue-drops-links')
    enqueue = mutate(enqueue, '!ordering.predecessors.is_empty() || !links.is_empty(),',
                     '!ordering.predecessors.is_empty(),', mutation, 'enqueue-no-host-predecessors')
    enqueue = mutate(enqueue, '                        push_unique_fence(&mut ordering.inherited_timestamp_waits, fence)?;\n',
                     '', mutation, 'enqueue-skips-chained-inherit')
    enqueue = mutate(enqueue, '''            dependencies.push(writer.clone(), GFP_KERNEL)?;
            checked_inputs.push(writer.clone(), GFP_KERNEL)?;
''', '', mutation, 'enqueue-skips-chained-host-waits')
    enqueue = mutate(enqueue, 'inherited_timestamp_waits.as_deref().map_or(&[], |waits| waits.as_slice()),',
                     '&[],', mutation, 'enqueue-attach-no-waits')
    # The links are taken from the converted sources, merged into the inherited writers, and
    # given to the publication before activation; the writers are attached for the next hop.
    ordered('queue/mod.rs:enqueue', enqueue,
            'let mut ordering = EnqueueOrdering::build(',
            'Engine::Compute => self.backend.input_sources(inputs),',
            'sources.take_links()',
            'for fence in sources.chained_timestamp_waits() {',
            'if job::fence_status(fence) <= 0 {',
            'push_unique_fence(&mut ordering.inherited_timestamp_waits, fence)?;',
            'let completion = Completion::new(',
            '!ordering.predecessors.is_empty() || !links.is_empty(),',
            'let inherited_timestamp_waits =',
            'aggregate.add_pending_publication(',
            'target.clone(),',
            'inherited_timestamp_waits.as_deref().map_or(&[], |waits| waits.as_slice()),',
            'PreparedPublication::new(',
            'Iterator::chain(ordering.predecessors.iter().copied(), links.iter()),')
    # Query readers wait for the chained writers on the host, as scheduler dependencies whose
    # failure fails the command.
    ordered('queue/mod.rs:enqueue host waits', enqueue,
            'let chained_waits = sources.as_ref().map_or(&[][..], |sources| {',
            'chained_host_waits(engine, query_access, sources.chained_timestamp_waits())',
            '+ chained_waits.len();',
            'for ready in sources.publication_waits() {',
            'for writer in chained_waits {',
            'if job::fence_status(writer) > 0 {',
            'dependencies.push(writer.clone(), GFP_KERNEL)?;',
            'checked_inputs.push(writer.clone(), GFP_KERNEL)?;',
            'let early = dependencies.is_empty();')

    chained_block = '''                if submission.has_pending_publication() {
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
                }'''
    refusing_block = '''                if submission.has_pending_publication() {
                    sync_input::note_refusal(Refusal::ProducerPending);
                    if input_retained.push(leaf.clone_fence(), GFP_KERNEL).is_err() {
                        return refuse(Refusal::Collect);
                    }
                    continue;
                }'''
    retired_check = 'if sync_input::retired_source_complete(retired, || submission.has_pending_publication()) {'
    for fn, compat, refuse_name, skip_name in (
        ('fn input_sources(', 'if !submission.render_execution_compatible(self.context.execution_share_id()) {',
         'backend-compute-refuses-pending', 'backend-compute-skips-retired'),
        ('fn render_input_sources(', 'if !submission.shares_execution(consumer_share) {',
         'backend-render-refuses-pending', 'backend-render-skips-retired'),
    ):
        body = item(backend_rs, fn)
        body = mutate(body, chained_block, refusing_block, mutation, refuse_name)
        body = mutate(body, retired_check, 'if retired {', mutation, skip_name)
        ordered(f'runtime/backend.rs:{fn}', body,
                'let mut chain = sync_input::Chain::new();',
                'let retired = match submission.source_status() {',
                'Ok(retired) => retired,',
                'Err(_) => return refuse(Refusal::Failed),',
                retired_check,
                'continue;',
                'if !submission.same_vm(self.context.status()) {',
                compat,
                chained_block,
                'let published_fast = retired',
                'sync_input::coalesce_source(',
                'sync_input::Sources::new(heads, sources, coalesced_errors, publication_waits, chain).ok()')

    guard_eagain = '''            if !sources.is_chained(&source.submission) && source.submission.has_pending_publication() {
                return Err(EAGAIN);
            }'''
    guard_none = '''            if !sources.is_chained(&source.submission) && source.submission.has_pending_publication() {
                return None;
            }'''
    for text, fn, guard, status, name in (
        (runtime_rs, 'fn publish_compute_inputs(', guard_eagain,
         'if source.submission.source_status()? { continue; }', 'guard-compute-rejects-chained'),
        (runtime_rs, 'fn resolve_direct_sources(', guard_none,
         'if source.submission.source_status().ok()? {', 'guard-direct-compute-rejects-chained'),
        (runtime_rs, 'pub(super) fn resolve_direct_render_sources(', guard_none,
         'if source.submission.source_status().ok()? {', 'guard-direct-render-rejects-chained'),
        (submit_rs, 'fn resolve_render_inputs(', guard_eagain,
         'if source.submission.source_status()? {', 'guard-render-rejects-chained'),
    ):
        body = item(text, fn)
        body = mutate(body, '!sources.is_chained(&source.submission) && ', '', mutation, name)
        ordered(fn, body, 'for (', status, guard)


class Extract:
    def __init__(self, mutation):
        fence_rs = (G17 / 'fence.rs').read_text()
        sync_rs = (G17 / 'sync_input.rs').read_text()
        pub_rs = (G17 / 'completion/publication.rs').read_text()
        queue_mod = (G17 / 'queue/mod.rs').read_text()
        m = mutation

        sub_impl = item(fence_rs, 'impl Submission {')
        self.add_pub = item(sub_impl, 'pub(super) fn add_pending_publication(')
        self.links = item(sub_impl, 'pub(super) fn pending_publication_links(')
        self.has_pub = item(sub_impl, 'pub(super) fn has_pending_publication(&self) -> bool {')
        self.mark = item(sub_impl, 'pub(super) fn mark_enqueued(&self) {')
        self.links = mutate(self.links, '''        for publication in state.pending_pubs.iter().filter(|p| p.pending_without_probe()) {
            if !links.iter().any(|known| Arc::ptr_eq(known, publication)) {
                links.push_within_capacity(publication.clone()).map_err(|_| ENOMEM)?;
            }
        }''', '', m, 'links-skip-pending')
        self.links = mutate(self.links, '''        for fence in state.pending_timestamp_waits.iter() {
            if !timestamp_waits.iter().any(|known| known.raw() == fence.raw()) {
                timestamp_waits.push_within_capacity(fence.clone()).map_err(|_| ENOMEM)?;
            }
        }''', '', m, 'links-drop-timestamp-waits')
        self.links = mutate(self.links, '''        if !self.pubs_attached.load(Ordering::Acquire) {
            return Err(EBUSY);
        }''', '', m, 'links-ignore-pubs-attached')
        self.links = mutate(self.links, 'if !links.iter().any(|known| Arc::ptr_eq(known, publication)) {',
                            'if true {', m, 'chain-duplicates-links')
        self.add_pub = mutate(self.add_pub, '''            for fence in timestamp_waits {
                if !state.pending_timestamp_waits.iter().any(|known| known.raw() == fence.raw()) {''',
                              '''            for fence in timestamp_waits.iter().take(0) {
                if !state.pending_timestamp_waits.iter().any(|known| known.raw() == fence.raw()) {''',
                              m, 'attach-drops-timestamp-waits')
        self.has_pub = mutate(self.has_pub, 'p.pending_without_probe()', 'p.is_pending()', m,
                              'probe-with-submission-locked')
        self.has_pub = mutate(self.has_pub, '        state.pending_timestamp_waits.clear();\n', '', m,
                              'clear-keeps-timestamp-waits')

        self.chain = item(sync_rs, 'impl Chain {')
        self.retired = item(sync_rs, 'pub(super) fn retired_source_complete(')
        self.retired = mutate(self.retired, 'retired && !pending_publication()', 'retired', m,
                              'retired-skips-pending')

        self.state_struct = item(pub_rs, 'struct State {')
        self.state_impl = item(pub_rs, 'impl State {')
        self.link_struct = ""
        pub_impl = item(pub_rs, 'impl Publication {\n    pub(super) fn new(')
        self.phase_items = pub_rs[pub_rs.index("type Links ="):
                                  pub_rs.index("struct State {")]
        self.pub_fns = pub_impl[pub_impl.index("    pub(crate) fn has_outputs("):
                                pub_impl.rindex("}")]
        self.prepared_struct = item(pub_rs, 'pub(crate) struct Prepared {')
        self.prepared_impl = item(pub_rs, 'impl Prepared {')

        self.same_wait = item(queue_mod, 'const fn same_engine_wait_completed(')
        self.chained_waits = item(queue_mod, 'fn chained_host_waits<T>(')
        self.chained_waits = mutate(self.chained_waits, 'if same_engine_wait_completed(engine, query_access) {',
                                    'if query_access {', m, 'query-waits-render')
        self.chained_waits = mutate(self.chained_waits, '''    if same_engine_wait_completed(engine, query_access) {
        writers
    } else {''', '''    if false {
        writers
    } else {''', m, 'query-waits-never')


def adapt(code):
    return (code.replace('pub(super) ', '').replace('pub(crate) ', '')
            .replace('super::completion::Publication', 'Publication')
            .replace('super::Output', 'Output'))


HARNESS = r'''
#![allow(dead_code, unused_imports, unused_mut)]
use std::ops::{Deref, DerefMut};
use std::cell::UnsafeCell;
use std::ptr::NonNull;
use std::sync::{Arc, atomic::{AtomicBool, AtomicI32, AtomicU8, AtomicU64, AtomicUsize, Ordering}};
use std::sync::mpsc;
use std::time::Duration;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Error(i32);
type Result<T = ()> = core::result::Result<T, Error>;
const EIO: Error = Error(-5);
const ENOMEM: Error = Error(-12);
const EBUSY: Error = Error(-16);
const ECANCELED: Error = Error(-125);
const PRODUCER_FAILED: Error = Error(-131);
#[derive(Clone, Copy)]
struct Gfp;
const GFP_KERNEL: Gfp = Gfp;
const GFP_KERNEL_ACCOUNT: Gfp = Gfp;
const __GFP_NOWARN: Gfp = Gfp;
impl std::ops::BitOr for Gfp { type Output = Self; fn bitor(self, _: Self) -> Self { Self } }
type KVVec<T> = KVec<T>;
mod kernel { pub mod alloc { pub type Flags = crate::Gfp; } pub mod task { pub fn might_sleep() {} } }
/// The queue budget charges production links carry; not modelled here.
mod g17 { pub mod queue { pub mod budget {
    pub struct Charge;
    pub struct Budget;
    impl Budget { pub fn charge(self: &std::sync::Arc<Self>, _units: usize) -> Charge { Charge } }
} } }

/// The kernel's KVec: fallible growth, push_within_capacity.
struct KVec<T>(Vec<T>);
impl<T> KVec<T> {
    const fn new() -> Self { Self(Vec::new()) }
    fn with_capacity(n: usize, _: Gfp) -> Result<Self> { Ok(Self(Vec::with_capacity(n))) }
    fn reserve(&mut self, n: usize, _: Gfp) -> Result { self.0.reserve(n); Ok(()) }
    fn push(&mut self, v: T, _: Gfp) -> Result { self.0.push(v); Ok(()) }
    fn push_within_capacity(&mut self, v: T) -> core::result::Result<(), T> {
        if self.0.len() == self.0.capacity() { return Err(v); }
        self.0.push(v);
        Ok(())
    }
}
impl<T> Deref for KVec<T> { type Target = Vec<T>; fn deref(&self) -> &Vec<T> { &self.0 } }
impl<T> DerefMut for KVec<T> { fn deref_mut(&mut self) -> &mut Vec<T> { &mut self.0 } }
impl<T> IntoIterator for KVec<T> {
    type Item = T;
    type IntoIter = std::vec::IntoIter<T>;
    fn into_iter(self) -> Self::IntoIter { self.0.into_iter() }
}
impl<'a, T> IntoIterator for &'a KVec<T> {
    type Item = &'a T;
    type IntoIter = std::slice::Iter<'a, T>;
    fn into_iter(self) -> Self::IntoIter { self.0.iter() }
}
impl<T> Default for KVec<T> { fn default() -> Self { Self::new() } }
type KBox<T> = Box<T>;
fn kbox<T>(v: T, _: Gfp) -> Result<Box<T>> { Ok(Box::new(v)) }

/// Counts every lock taken, to check the settled fast paths stay lock-free.
static LOCKS: AtomicUsize = AtomicUsize::new(0);
struct Mutex<T>(std::sync::Mutex<T>);
impl<T> Mutex<T> {
    fn new(v: T) -> Self { Self(std::sync::Mutex::new(v)) }
    fn lock(&self) -> std::sync::MutexGuard<'_, T> {
        LOCKS.fetch_add(1, Ordering::Relaxed);
        self.0.lock().unwrap()
    }
}

/// A dma_fence stand-in: identity and status only.
#[derive(Clone)]
struct Fence(Arc<AtomicI32>);
impl Fence {
    fn new() -> Self { Self(Arc::new(AtomicI32::new(0))) }
    fn raw(&self) -> *const AtomicI32 { Arc::as_ptr(&self.0) }
    fn signal(&self, status: i32) { self.0.store(status, Ordering::Release); }
}

struct VmStatus { err: AtomicI32 }
impl VmStatus {
    fn new() -> Arc<Self> { Arc::new(Self { err: AtomicI32::new(0) }) }
    fn report_failure(&self, error: Error) {
        let _ = self.err.compare_exchange(0, error.0, Ordering::AcqRel, Ordering::Acquire);
    }
}

/// The public output: records the one published result and when, in a global order.
static CLOCK: AtomicU64 = AtomicU64::new(1);
struct Output { published: AtomicI32, at: AtomicU64, count: AtomicUsize }
impl Output {
    fn new() -> Self { Self { published: AtomicI32::new(0), at: AtomicU64::new(0), count: AtomicUsize::new(0) } }
    fn publish(&self, result: Result<[u64; 4]>, _status: &Arc<VmStatus>) {
        self.published.store(match result { Ok(_) => 1, Err(e) => e.0 }, Ordering::Release);
        self.at.store(CLOCK.fetch_add(1, Ordering::AcqRel), Ordering::Release);
        self.count.fetch_add(1, Ordering::AcqRel);
    }
}

@PHASE_ITEMS@
@LINK@
@STATE@
@STATE_IMPL@

unsafe impl Send for Publication {}
unsafe impl Sync for Publication {}
struct Publication {
    output: Output,
    status: Arc<VmStatus>,
    has_outputs: bool,
    phase: AtomicU8,
    state: Mutex<State>,
}
impl Publication {
    fn new(status: &Arc<VmStatus>, has_outputs: bool) -> Arc<Self> {
        Arc::new(Self {
            output: Output::new(),
            status: status.clone(),
            has_outputs,
            phase: AtomicU8::new(PHASE_PENDING),
            state: Mutex::new(State {
                deferred_links: None, block: None, block_charge: None,
                remaining: 1,
                result: None,
                predecessor_error: None,
                claimed: false,
                published: None,
                upstream_released: false,
                successors: None,
                subscribe_queued: false,
                subscribe_next: None,
            }),
        })
    }
    fn result(&self) -> i32 { self.output.published.load(Ordering::Acquire) }
    fn at(&self) -> u64 { self.output.at.load(Ordering::Acquire) }
    @PUB_FNS@
}

@PREPARED_STRUCT@
@PREPARED_IMPL@

struct SubState {
    pending_pubs: KVec<Arc<Publication>>,
    pending_timestamp_waits: KVec<Fence>,
    released: bool,
}
struct Submission {
    state: Mutex<SubState>,
    firmware_source: bool,
    pending_pub: AtomicBool,
    pubs_attached: AtomicBool,
    enqueued: AtomicBool,
}
impl Submission {
    fn new(firmware_source: bool, initial_pending_pub: bool) -> Arc<Self> {
        let pending_pub = firmware_source && initial_pending_pub;
        Arc::new(Self {
            state: Mutex::new(SubState {
                pending_pubs: KVec::new(),
                pending_timestamp_waits: KVec::new(),
                released: false,
            }),
            firmware_source,
            pending_pub: AtomicBool::new(pending_pub),
            pubs_attached: AtomicBool::new(!pending_pub),
            enqueued: AtomicBool::new(false),
        })
    }
    @SUB_FNS@
}

static CHAINED: AtomicU64 = AtomicU64::new(0);
struct Chain {
    links: KVec<Arc<Publication>>,
    timestamp_waits: KVec<Fence>,
    submissions: KVec<Arc<Submission>>,
}
@CHAIN@
@RETIRED@

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Engine { Render, Compute }
@SAME_WAIT@
@CHAINED_WAITS@

/// Activates `target` behind `predecessors`, as `Scheduler::enqueue` does.
fn activate(target: &Arc<Publication>, predecessors: &[Arc<Publication>]) {
    Prepared::new(target.clone(), predecessors.iter()).unwrap().activate();
}

/// The producer queue: timestamp writer T, then timestamp-free B chained behind it, B a
/// firmware source whose enqueue attached its publication with T's completion fence.
struct Producer { t: Arc<Publication>, t_done: Fence, b: Arc<Publication>, sub: Arc<Submission> }
fn producer(status: &Arc<VmStatus>) -> Producer {
    let t = Publication::new(status, true);
    activate(&t, &[]);
    let t_done = Fence::new();
    let sub = Submission::new(true, true);
    let b = Publication::new(status, false);
    sub.add_pending_publication(b.clone(), std::slice::from_ref(&t_done)).unwrap();
    activate(&b, std::slice::from_ref(&t));
    sub.mark_enqueued();
    Producer { t, t_done, b, sub }
}

/// T publishes `result`; its completion fence follows its host timestamp write.
fn finish_t(p: &Producer, result: Result<[u64; 4]>) {
    p.t.finish(result);
    p.t_done.signal(match result { Ok(_) => 1, Err(e) => e.0 });
}

/// The consumer's enqueue on another queue: what `Backend::input_sources` decides for B's leaf
/// (`retired`: B's last member already retired on the GPU), then the consumer's publication.
fn consume(p: &Producer, status: &Arc<VmStatus>, retired: bool) -> (Option<Arc<Publication>>, Chain) {
    let mut chain = Chain::new();
    if retired_source_complete(retired, || p.sub.has_pending_publication()) {
        return (None, chain);
    }
    if p.sub.has_pending_publication() {
        chain.add(&p.sub).expect("a fully enqueued pending source chains");
    }
    let c = Publication::new(status, false);
    let links = core::mem::take(&mut chain.links);
    activate(&c, &links);
    chain.links = links;
    (Some(c), chain)
}

fn main() {
    let status = VmStatus::new();

    // 1. T in flight: C converts B (firmware wait) and its publication is chained behind B's.
    //    C finishing on the GPU first must not publish before T's host timestamp write.
    {
        let p = producer(&status);
        let before = LOCKS.load(Ordering::Relaxed);
        assert!(p.sub.has_pending_publication());
        assert_eq!(LOCKS.load(Ordering::Relaxed), before + 1,
                   "submission lookup must only read publication phases");
        let (c, chain) = consume(&p, &status, false);
        let c = c.unwrap();
        assert_eq!(chain.links.len(), 1, "C links to B's pending publication");
        assert!(Arc::ptr_eq(&chain.links[0], &p.b));
        assert_eq!(chain.timestamp_waits.len(), 1, "C learns T's completion fence");
        assert_eq!(chain.timestamp_waits[0].raw(), p.t_done.raw());
        assert_eq!(chain.submissions.len(), 1);
        c.finish(Ok([1, 2, 0, 0]));
        assert_eq!(c.result(), 0, "C must not publish before T's host timestamp write");
        finish_t(&p, Ok([3, 4, 5, 6]));
        assert!(!p.b.is_pending(), "B settles once T published cleanly");
        assert_eq!(c.result(), 1, "C publishes once T has");
        assert!(c.at() > p.t.at(), "C's fence follows T's");
        assert_eq!(p.b.result(), 0, "B itself has not finished yet");
        p.b.finish(Ok([7, 8, 0, 0]));
        assert_eq!(p.b.result(), 1);
    }

    // 2. T fails: its error reaches C through B, even though C ran in firmware behind B.
    {
        let p = producer(&status);
        let (c, _chain) = consume(&p, &status, false);
        let c = c.unwrap();
        c.finish(Ok([1, 2, 0, 0]));
        finish_t(&p, Err(EIO));
        assert_eq!(c.result(), 0, "C waits for B's own publication when T failed");
        p.b.finish(Ok([3, 4, 0, 0]));
        assert_eq!(p.b.result(), PRODUCER_FAILED.0);
        assert_eq!(c.result(), PRODUCER_FAILED.0, "T's failure reaches C");
    }

    // 3. B fails on its own while T is still pending: C inherits B's failure too.
    {
        let p = producer(&status);
        let (c, _chain) = consume(&p, &status, false);
        let c = c.unwrap();
        p.b.finish(Err(EIO));
        c.finish(Ok([1, 2, 0, 0]));
        finish_t(&p, Ok([0; 4]));
        assert_eq!(p.b.result(), EIO.0);
        assert_eq!(c.result(), PRODUCER_FAILED.0, "B's failure reaches C");
    }

    // 4. The Stage C1 hole: B retired on the GPU while T is still pending. Retirement is not
    //    completion: the consumer must chain, not skip the leaf.
    {
        let p = producer(&status);
        assert!(!retired_source_complete(true, || p.sub.has_pending_publication()),
                "a retired source behind a pending publication is not complete");
        let (c, chain) = consume(&p, &status, true);
        let c = c.expect("retired but pending B must be chained");
        assert_eq!(chain.links.len(), 1);
        c.finish(Ok([1, 2, 0, 0]));
        p.b.finish(Ok([3, 4, 0, 0]));
        assert_eq!(c.result(), 0, "C must not publish before T");
        finish_t(&p, Ok([0; 4]));
        assert_eq!(c.result(), 1);
        // Once settled (the first check clears it), retirement is completion again, lock-free.
        assert!(!p.sub.has_pending_publication());
        let before = LOCKS.load(Ordering::Relaxed);
        assert!(retired_source_complete(true, || p.sub.has_pending_publication()));
        assert!(!retired_source_complete(false, || p.sub.has_pending_publication()));
        assert_eq!(LOCKS.load(Ordering::Relaxed), before, "settled checks take no lock");
    }

    // 5. Query readers: only a query-access compute waits for the chained writers on the host;
    //    a render or a NO_QUERY_ACCESS compute relies on its publication link alone.
    {
        let writers = [Fence::new(), Fence::new()];
        assert_eq!(chained_host_waits(Engine::Compute, true, &writers).len(), 2);
        assert!(chained_host_waits(Engine::Compute, false, &writers).is_empty());
        assert!(chained_host_waits(Engine::Render, true, &writers).is_empty());
        assert!(chained_host_waits(Engine::Render, false, &writers).is_empty());
    }

    // 6. Still enqueueing (publications not all attached): no links, the caller keeps the host
    //    wait. Settled before the consumer arrives: nothing to link, lock-free afterwards.
    {
        let sub = Submission::new(true, true);
        let mut chain = Chain::new();
        assert_eq!(chain.add(&sub), Err(EBUSY), "mid-enqueue source must not be chained");
        assert!(chain.links.is_empty() && chain.submissions.is_empty());
        let first = Publication::new(&status, true);
        activate(&first, &[]);
        sub.add_pending_publication(first, &[]).unwrap();
        assert_eq!(chain.add(&sub), Err(EBUSY), "never chain a partly attached source");
        assert!(chain.links.is_empty() && chain.submissions.is_empty());

        let p = producer(&status);
        finish_t(&p, Ok([0; 4]));
        // Until B's lazy publication has settled, a phase read conservatively keeps its link.
        let mut chain = Chain::new();
        assert_eq!(chain.add(&p.sub), Ok(true));
        assert_eq!(chain.links.len(), 1);
        // An off-lock probe can settle B after the timestamp writer has completed.
        assert!(!p.b.is_pending());
        let mut chain = Chain::new();
        assert_eq!(chain.add(&p.sub), Ok(false), "settled source needs no chain");
        assert!(chain.links.is_empty() && chain.timestamp_waits.is_empty());
        assert!(p.sub.state.lock().pending_timestamp_waits.is_empty(), "settling drops the writers");
        let before = LOCKS.load(Ordering::Relaxed);
        assert_eq!(chain.add(&p.sub), Ok(false));
        assert_eq!(LOCKS.load(Ordering::Relaxed), before, "settled source chains lock-free");
        assert_eq!(chain.submissions.len(), 0);
    }

    // 7. A multi-command source: only its still-pending member publications are linked, its
    //    writers are deduplicated, and adding the same source twice links nothing twice.
    {
        let t1 = Publication::new(&status, true);
        let t2 = Publication::new(&status, true);
        activate(&t1, &[]);
        activate(&t2, &[]);
        let (f1, f2) = (Fence::new(), Fence::new());
        let sub = Submission::new(true, true);
        let m1 = Publication::new(&status, false);
        let m2 = Publication::new(&status, false);
        let m3 = Publication::new(&status, false);
        sub.add_pending_publication(m1.clone(), &[f1.clone()]).unwrap();
        sub.add_pending_publication(m2.clone(), &[f1.clone(), f2.clone()]).unwrap();
        sub.add_pending_publication(m3.clone(), &[f2.clone()]).unwrap();
        activate(&m1, &[t1.clone()]);
        activate(&m2, &[t1.clone(), t2.clone()]);
        activate(&m3, &[t2.clone()]);
        sub.mark_enqueued();
        assert_eq!(sub.state.lock().pending_timestamp_waits.len(), 2, "writers are deduplicated");
        t2.finish(Ok([0; 4]));
        assert!(!m3.is_pending() && m2.is_pending() && m1.is_pending());
        let mut chain = Chain::new();
        assert_eq!(chain.add(&sub), Ok(true));
        assert_eq!(chain.add(&sub), Ok(true));
        assert_eq!(chain.links.len(), 2, "only the pending members m1 and m2, once each");
        let (mut links, mut waits) = (KVec::new(), KVec::new());
        for _ in 0..2 {
            assert_eq!(sub.pending_publication_links(&mut links, &mut waits), Ok(true));
        }
        assert_eq!(links.len(), 2, "collecting twice links each publication once");
        assert_eq!(waits.len(), 2, "collecting twice lists each writer once");
        assert!(chain.links.iter().any(|l| Arc::ptr_eq(l, &m1)));
        assert!(chain.links.iter().any(|l| Arc::ptr_eq(l, &m2)));
        assert_eq!(chain.timestamp_waits.len(), 2);
        assert_eq!(chain.submissions.len(), 1);
        let c = Publication::new(&status, false);
        activate(&c, &chain.links);
        c.finish(Ok([0; 4]));
        assert_eq!(c.result(), 0);
        t1.finish(Ok([0; 4]));
        assert_eq!(c.result(), 1, "C publishes once every member's writers have");
    }

    // 8. Three queues: C2 is transitive. D links behind C (chained behind B), and inherits T.
    {
        let p = producer(&status);
        let (c, chain) = consume(&p, &status, false);
        let c = c.unwrap();
        let c_sub = Submission::new(true, true);
        c_sub.add_pending_publication(c.clone(), &chain.timestamp_waits).unwrap();
        c_sub.mark_enqueued();
        let mut chain_d = Chain::new();
        assert_eq!(chain_d.add(&c_sub), Ok(true));
        assert_eq!(chain_d.timestamp_waits.len(), 1);
        assert_eq!(chain_d.timestamp_waits[0].raw(), p.t_done.raw(), "D waits for T, not B or C");
        let d = Publication::new(&status, false);
        activate(&d, &chain_d.links);
        d.finish(Ok([0; 4]));
        c.finish(Ok([0; 4]));
        assert_eq!(d.result(), 0);
        finish_t(&p, Ok([0; 4]));
        assert_eq!(d.result(), 1);
        assert!(d.at() > p.t.at());
    }

    // 9. Lock order across queues: T's publication on one thread races C's activation behind B
    //    and C's own result on another. No two publication locks are ever held together, so
    //    this neither deadlocks nor loses or reorders a result.
    {
        let (tx, rx) = mpsc::channel();
        std::thread::spawn(move || {
            let status = VmStatus::new();
            for round in 0..3000u32 {
                let p = Arc::new(producer(&status));
                let p2 = p.clone();
                let fail = round % 7 == 0;
                let writer = std::thread::spawn(move || {
                    finish_t(&p2, if fail { Err(EIO) } else { Ok([1; 4]) });
                });
                let (c, _chain) = consume(&p, &status, false);
                let c = c.unwrap();
                c.finish(Ok([2; 4]));
                writer.join().unwrap();
                p.b.finish(Ok([3; 4]));
                let want = if fail { PRODUCER_FAILED.0 } else { 1 };
                assert_eq!(c.result(), want, "round {round}");
                assert_eq!(c.output.count.load(Ordering::Acquire), 1, "published exactly once");
                assert!(c.at() > p.t.at(), "C after T in round {round}");
            }
            tx.send(()).unwrap();
        });
        rx.recv_timeout(Duration::from_secs(120)).expect("cross-queue publication deadlocked");
    }

    println!("PASS g17-m5-producer-chain-tests");
}
'''


def build_rust_harness(mutation):
    e = Extract(mutation)
    sub_fns = '\n'.join(adapt(f) for f in (e.add_pub, e.links, e.has_pub, e.mark))
    pub_fns = adapt(e.pub_fns).replace('#[cfg(CONFIG_KUNIT = "y")]', "")
    prepared_impl = adapt(e.prepared_impl).replace('KBox::new(', 'kbox(')
    return (HARNESS
            .replace('@PHASE_ITEMS@', e.phase_items)
            .replace('@LINK@', adapt(e.link_struct))
            .replace('@STATE@', adapt(e.state_struct))
            .replace('@STATE_IMPL@', adapt(e.state_impl))
            .replace('@PUB_FNS@', pub_fns)
            .replace('@PREPARED_STRUCT@', adapt(e.prepared_struct))
            .replace('@PREPARED_IMPL@', prepared_impl)
            .replace('@SUB_FNS@', sub_fns)
            .replace('@CHAIN@', adapt(e.chain))
            .replace('@RETIRED@', adapt(e.retired))
            .replace('@SAME_WAIT@', adapt(e.same_wait))
            .replace('@CHAINED_WAITS@', adapt(e.chained_waits)))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--mutation', choices=MUTATIONS, default=None)
    args = parser.parse_args()

    structural(args.mutation)
    src = build_rust_harness(args.mutation)
    with tempfile.TemporaryDirectory(prefix='g17-prod-chain-') as tmp:
        rs = Path(tmp) / 'harness.rs'
        binary = Path(tmp) / 'harness'
        rs.write_text(src)
        rustc = os.environ.get('RUSTC', 'rustc')
        comp = subprocess.run([rustc, '--edition=2021', '-O', str(rs), '-o', str(binary)],
                              capture_output=True, text=True)
        if comp.returncode != 0:
            print(comp.stdout)
            print(comp.stderr)
            fail('rustc failed')
        run = subprocess.run([str(binary)], capture_output=True, text=True)
        sys.stdout.write(run.stdout)
        sys.stderr.write(run.stderr)
        sys.exit(run.returncode)


if __name__ == '__main__':
    main()
