#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Host unit & mutation tests for M5 Hop C (Stage C1) dynamic ProducerPending re-check.

Exercises production code extracted from:
- `drivers/gpu/drm/asahi/g17/fence.rs` (`Submission::add_pending_publication`,
  `Submission::has_pending_publication`, `Submission::mark_enqueued`)
- `drivers/gpu/drm/asahi/g17/completion/publication.rs` (`State::claim`, `Publication::is_pending`,
  `Publication::finish`, `Publication::publish`, `Publication::predecessor_done`,
  `Publication::add_successor`, `Publication::drain`)
plus structural ordering & retention checks across `queue/mod.rs`, `runtime/backend.rs`,
`runtime.rs`, and `runtime/render/submit.rs`.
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
    'submit-freezes-pending-refusal',
    'submit-drops-initial-pending',
    'enqueue-skips-attach-pub',
    'fence-skips-pubs-attached',
    'fence-clears-while-any-pending',
    'fence-mark-enqueued-no-pubs-attached',
    'pub-clears-pending-on-error',
    'backend-compute-skips-pending',
    'backend-compute-drops-retained',
    'backend-render-skips-pending',
    'backend-render-drops-retained',
    'resolve-compute-skips-pending',
    'resolve-direct-compute-skips-pending',
    'resolve-direct-render-skips-pending',
    'resolve-render-skips-pending',
)


def item(source, signature):
    if source.count(signature) != 1:
        print(f'FAIL line 1: expected 1 occurrence of {signature!r}')
        sys.exit(1)
    start = source.index(signature)
    begin = source.index('{', start)
    depth, end = 1, begin + 1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[start:end]


def mutate(text, old, new, mutation, name):
    if mutation != name:
        return text
    if old not in text:
        print(f'FAIL line 1: mutation {name!r} target not found')
        sys.exit(1)
    return text.replace(old, new, 1)


def ordered(where, text, *needles):
    pos = -1
    for needle in needles:
        idx = text.find(needle, pos + 1)
        if idx < 0:
            line = text[:max(pos, 0)].count('\n') + 1
            print(f'FAIL line {line}: {where}: missing or out-of-order: {needle!r}')
            sys.exit(1)
        pos = idx


def structural(mutation):
    queue_mod = (G17 / 'queue/mod.rs').read_text()
    backend_rs = (G17 / 'runtime/backend.rs').read_text()
    runtime_rs = (G17 / 'runtime.rs').read_text()
    submit_rs = (G17 / 'runtime/render/submit.rs').read_text()
    fence_rs = (G17 / 'fence.rs').read_text()

    submit_fn = item(queue_mod, 'fn submit(\n        &mut self,')
    submit_fn = mutate(
        submit_fn,
        '''                        entry.destinations.as_ref().is_some_and(Destinations::has_outputs),
                        false,
                    )''',
        '''                        entry.destinations.as_ref().is_some_and(Destinations::has_outputs),
                        self.has_pending_publication(&entry.order),
                    )''',
        mutation,
        'submit-freezes-pending-refusal',
    )
    submit_fn = mutate(
        submit_fn,
        '                    initial_pending_pub,\n                )?;',
        '                    false,\n                )?;',
        mutation,
        'submit-drops-initial-pending',
    )
    ordered(
        'queue/mod.rs:submit',
        submit_fn,
        'let initial_pending_pub = pending',
        'self.has_pending_publication(&entry.order)',
        'super::sync_input::submission_source_eligibility(',
        'entry.destinations.as_ref().is_some_and(Destinations::has_outputs),\n                        false,',
        'outputs.publish_with_status(',
        'initial_pending_pub,',
        'outputs.publish(',
        'initial_pending_pub,',
        'aggregate.mark_source_enqueued();',
    )

    enqueue_fn = item(queue_mod, '    fn enqueue(')
    enqueue_fn = mutate(
        enqueue_fn,
        '''                    aggregate.add_pending_publication(
                        target.clone(),
                        inherited_timestamp_waits.as_deref().map_or(&[], |waits| waits.as_slice()),
                    )?;
''',
        '',
        mutation,
        'enqueue-skips-attach-pub',
    )
    ordered(
        'queue/mod.rs:enqueue',
        enqueue_fn,
        'completion\n                .publication()',
        'aggregate.add_pending_publication(',
        'target.clone(),',
        'target.set_reach(ordering.reach);',
        'PreparedPublication::new(',
    )

    c_inputs = item(backend_rs, 'fn input_sources(')
    c_inputs = mutate(
        c_inputs,
        '''                if submission.has_pending_publication() {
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
                }''',
        '',
        mutation,
        'backend-compute-skips-pending',
    )
    c_inputs = mutate(
        c_inputs,
        '''                if submission.has_pending_publication() {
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
                }''',
        '''                if submission.has_pending_publication() {
                    let chained = chain.add(&submission);
                    if submission.source_status().is_err() {
                        return refuse(Refusal::Failed);
                    }
                    if chained.is_err() {
                        sync_input::note_refusal(Refusal::ProducerPending);
                        continue;
                    }
                }''',
        mutation,
        'backend-compute-drops-retained',
    )
    ordered(
        'runtime/backend.rs:input_sources',
        c_inputs,
        'if !submission.render_execution_compatible(self.context.execution_share_id()) {',
        'if submission.has_pending_publication() {',
        'if submission.source_status().is_err() {',
        'return refuse(Refusal::Failed);',
        'sync_input::note_refusal(Refusal::ProducerPending);',
        'if input_retained.push(leaf.clone_fence(), GFP_KERNEL).is_err() {',
        'let pub_key =',
    )

    r_inputs = item(backend_rs, 'fn render_input_sources(')
    r_inputs = mutate(
        r_inputs,
        '''                if submission.has_pending_publication() {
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
                }''',
        '',
        mutation,
        'backend-render-skips-pending',
    )
    r_inputs = mutate(
        r_inputs,
        '''                if submission.has_pending_publication() {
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
                }''',
        '''                if submission.has_pending_publication() {
                    let chained = chain.add(&submission);
                    if submission.source_status().is_err() {
                        return refuse(Refusal::Failed);
                    }
                    if chained.is_err() {
                        sync_input::note_refusal(Refusal::ProducerPending);
                        continue;
                    }
                }''',
        mutation,
        'backend-render-drops-retained',
    )
    ordered(
        'runtime/backend.rs:render_input_sources',
        r_inputs,
        'if !submission.shares_execution(consumer_share) {',
        'if submission.has_pending_publication() {',
        'if submission.source_status().is_err() {',
        'return refuse(Refusal::Failed);',
        'sync_input::note_refusal(Refusal::ProducerPending);',
        'if input_retained.push(leaf.clone_fence(), GFP_KERNEL).is_err() {',
        'let pub_key =',
    )

    pub_compute = item(runtime_rs, 'fn publish_compute_inputs(')
    pub_compute = mutate(
        pub_compute,
        '''            if !sources.is_chained(&source.submission) && source.submission.has_pending_publication() {
                return Err(EAGAIN);
            }''',
        '',
        mutation,
        'resolve-compute-skips-pending',
    )
    ordered(
        'runtime.rs:publish_compute_inputs',
        pub_compute,
        'if source.submission.source_status()? { continue; }',
        'if !sources.is_chained(&source.submission) && source.submission.has_pending_publication() {',
        'return Err(EAGAIN);',
    )

    direct_c = item(runtime_rs, 'fn resolve_direct_sources(')
    direct_c = mutate(
        direct_c,
        '''            if !sources.is_chained(&source.submission) && source.submission.has_pending_publication() {
                return None;
            }''',
        '',
        mutation,
        'resolve-direct-compute-skips-pending',
    )
    ordered(
        'runtime.rs:resolve_direct_sources',
        direct_c,
        'if source.submission.source_status().ok()? {',
        'if !sources.is_chained(&source.submission) && source.submission.has_pending_publication() {',
        'return None;',
        'let published = source.submission.published_source(generation)?;',
    )

    direct_r = item(runtime_rs, 'pub(super) fn resolve_direct_render_sources(')
    direct_r = mutate(
        direct_r,
        '''            if !sources.is_chained(&source.submission) && source.submission.has_pending_publication() {
                return None;
            }''',
        '',
        mutation,
        'resolve-direct-render-skips-pending',
    )
    ordered(
        'runtime.rs:resolve_direct_render_sources',
        direct_r,
        'if source.submission.source_status().ok()? {',
        'if !sources.is_chained(&source.submission) && source.submission.has_pending_publication() {',
        'return None;',
        'if source.submission.is_multi_member() {',
    )

    resolve_r = item(submit_rs, 'fn resolve_render_inputs(')
    resolve_r = mutate(
        resolve_r,
        '''            if !sources.is_chained(&source.submission) && source.submission.has_pending_publication() {
                return Err(EAGAIN);
            }''',
        '',
        mutation,
        'resolve-render-skips-pending',
    )
    ordered(
        'runtime/render/submit.rs:resolve_render_inputs',
        resolve_r,
        'if source.submission.source_status()? {',
        'if !sources.is_chained(&source.submission) && source.submission.has_pending_publication() {',
        'return Err(EAGAIN);',
    )

    rel_state = item(fence_rs, '    fn release_state(&self) {')
    ordered(
        'fence.rs:release_state',
        rel_state,
        'core::mem::take(&mut state.pending_pubs),',
    )


def build_rust_harness(mutation):
    fence_rs = (G17 / 'fence.rs').read_text()
    pub_rs = (G17 / 'completion/publication.rs').read_text()

    sub_impl = item(fence_rs, 'impl Submission {')
    add_pub_fn = item(sub_impl, 'pub(super) fn add_pending_publication(')
    has_pub_fn = item(sub_impl, 'pub(super) fn has_pending_publication(&self) -> bool {')
    mark_enq_fn = item(sub_impl, 'pub(super) fn mark_enqueued(&self) {')

    has_pub_fn = mutate(
        has_pub_fn,
        '''        if !self.pubs_attached.load(Ordering::Acquire) {
            return true;
        }''',
        '',
        mutation,
        'fence-skips-pubs-attached',
    )
    has_pub_fn = mutate(
        has_pub_fn,
        'if state.pending_pubs.iter().any(|p| p.pending_without_probe()) {',
        'if state.pending_pubs.iter().all(|p| p.pending_without_probe()) && !state.pending_pubs.is_empty() {',
        mutation,
        'fence-clears-while-any-pending',
    )
    mark_enq_fn = mutate(
        mark_enq_fn,
        '        self.pubs_attached.store(true, Ordering::Release);\n',
        '',
        mutation,
        'fence-mark-enqueued-no-pubs-attached',
    )

    phase_items = pub_rs[pub_rs.index("type Links ="):
                         pub_rs.index("struct State {")]
    pub_state = item(pub_rs, 'struct State {')
    pub_link = ""
    pub_state_impl = item(pub_rs, 'impl State {')
    pub_impl = item(pub_rs, 'impl Publication {\n    pub(super) fn new(')
    pub_methods = pub_impl[pub_impl.index("    pub(crate) fn has_outputs("):
                           pub_impl.rindex("}")]
    pub_methods = mutate(pub_methods,
                         'Probe::Consumed(state.unlink_deferred(index))',
                         'return false;',
                         mutation, 'pub-clears-pending-on-error')
    prepared = item(pub_rs, 'pub(crate) struct Prepared {')
    prepared_impl = item(pub_rs, 'impl Prepared {').replace('KBox::new(', 'kbox(')

    def adapt_sub(code):
        return (
            code
            .replace('pub(super) ', '')
            .replace('super::completion::Publication', 'Publication')
            .replace('self.state.lock()', 'self.lock_state()')
        )

    def adapt_pub(code):
        return (
            code
            .replace('pub(crate) ', '')
            .replace('#[cfg(CONFIG_KUNIT = "y")]', '')
            .replace('.state.lock()', '.state.lock().unwrap()')
        )

    return f'''
#![allow(dead_code)]
use std::cell::UnsafeCell;
use std::ptr::NonNull;
use std::sync::{{Arc, Mutex, MutexGuard, atomic::{{AtomicBool, AtomicI32, AtomicU8, AtomicU32, AtomicU64, Ordering}}}};

type Error = i32;
type Result<T = ()> = std::result::Result<T, Error>;
const EIO: Error = -5;
const ENOMEM: Error = -12;
#[derive(Clone, Copy)]
struct Gfp;
const GFP_KERNEL: Gfp = Gfp;
const GFP_KERNEL_ACCOUNT: Gfp = Gfp;
const __GFP_NOWARN: Gfp = Gfp;
impl std::ops::BitOr for Gfp {{ type Output = Self; fn bitor(self, _: Self) -> Self {{ Self }} }}
type KVVec<T> = KVec<T>;
mod kernel {{ pub mod alloc {{ pub type Flags = crate::Gfp; }} pub mod task {{ pub fn might_sleep() {{}} }} }}
/// The queue budget charges production links carry; not modelled here.
mod g17 {{ pub mod queue {{ pub mod budget {{
    pub struct Charge;
    pub struct Budget;
    impl Budget {{ pub fn charge(self: &std::sync::Arc<Self>, _units: usize) -> Charge {{ Charge }} }}
}} }} }}

/// The kernel's KVec: fallible growth and push_within_capacity.
struct KVec<T>(Vec<T>);
impl<T> KVec<T> {{
    fn new() -> Self {{ Self(Vec::new()) }}
    fn with_capacity(n: usize, _: Gfp) -> Result<Self> {{ Ok(Self(Vec::with_capacity(n))) }}
    fn push(&mut self, v: T, _: Gfp) -> Result {{ self.0.push(v); Ok(()) }}
    fn reserve(&mut self, n: usize, _: Gfp) -> Result {{ self.0.reserve(n); Ok(()) }}
    fn push_within_capacity(&mut self, v: T) -> std::result::Result<(), T> {{
        if self.0.len() == self.0.capacity() {{ return Err(v); }}
        self.0.push(v);
        Ok(())
    }}
}}
impl<T> std::ops::Deref for KVec<T> {{ type Target = Vec<T>; fn deref(&self) -> &Vec<T> {{ &self.0 }} }}
impl<T> std::ops::DerefMut for KVec<T> {{ fn deref_mut(&mut self) -> &mut Vec<T> {{ &mut self.0 }} }}

/// A dma_fence stand-in: identity only.
#[derive(Clone)]
struct Fence(Arc<()>);
impl Fence {{
    fn raw(&self) -> *const () {{ Arc::as_ptr(&self.0) }}
}}
const ECANCELED: Error = -125;
const PRODUCER_FAILED: Error = -5;

struct VmStatus {{
    err: AtomicI32,
}}
impl VmStatus {{
    fn new() -> Arc<Self> {{ Arc::new(Self {{ err: AtomicI32::new(0) }}) }}
    fn report_failure(&self, error: Error) {{
        let _ = self.err.compare_exchange(0, error, Ordering::AcqRel, Ordering::Acquire);
    }}
}}

struct Output {{
    published_error: AtomicI32,
    published_ok: AtomicBool,
    owner: Option<Arc<Submission>>,
}}
impl Output {{
    fn new(owner: Option<Arc<Submission>>) -> Self {{
        Self {{
            published_error: AtomicI32::new(0),
            published_ok: AtomicBool::new(false),
            owner,
        }}
    }}
    fn publish(&self, result: Result<[u64; 4]>, _status: &Arc<VmStatus>) {{
        match result {{
            Ok(_) => self.published_ok.store(true, Ordering::Release),
            Err(err) => {{
                self.published_error.store(err, Ordering::Release);
                if let Some(owner) = &self.owner {{
                    let _ = owner.error.compare_exchange(0, err, Ordering::AcqRel, Ordering::Acquire);
                }}
            }}
        }}
    }}
}}

impl<T> IntoIterator for KVec<T> {{
    type Item = T;
    type IntoIter = std::vec::IntoIter<T>;
    fn into_iter(self) -> Self::IntoIter {{ self.0.into_iter() }}
}}
impl<T> Default for KVec<T> {{ fn default() -> Self {{ Self::new() }} }}
type KBox<T> = Box<T>;
fn kbox<T>(value: T, _: Gfp) -> Result<KBox<T>> {{ Ok(Box::new(value)) }}

{phase_items}
{pub_link}
{pub_state}
{pub_state_impl}

struct Publication {{
    output: Output,
    status: Arc<VmStatus>,
    has_outputs: bool,
    phase: AtomicU8,
    state: Mutex<State>,
}}

impl Publication {{
    fn new(owner: Option<Arc<Submission>>, status: Arc<VmStatus>, has_outputs: bool) -> Arc<Self> {{
        Arc::new(Self {{
            output: Output::new(owner),
            status,
            has_outputs,
            phase: AtomicU8::new(PHASE_PENDING),
            state: Mutex::new(State {{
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
            }}),
        }})
    }}
    fn chain_behind(target: &Arc<Self>, preds: &[&Arc<Self>]) {{
        Prepared::new(target.clone(), preds.iter().copied()).unwrap().activate();
    }}
    {adapt_pub(pub_methods)}
}}
{adapt_pub(prepared)}
{adapt_pub(prepared_impl)}

struct SubState {{
    pending_pubs: KVec<Arc<Publication>>,
    pending_timestamp_waits: KVec<Fence>,
    released: bool,
}}

struct Submission {{
    state: Mutex<SubState>,
    state_locks: AtomicU32,
    firmware_source: bool,
    enqueued: AtomicBool,
    pending_pub: AtomicBool,
    pubs_attached: AtomicBool,
    error: AtomicI32,
}}

impl Submission {{
    fn new(firmware_source: bool, initial_pending_pub: bool) -> Arc<Self> {{
        let pending_pub = firmware_source && initial_pending_pub;
        Arc::new(Self {{
            state: Mutex::new(SubState {{
                pending_pubs: KVec::new(),
                pending_timestamp_waits: KVec::new(),
                released: false,
            }}),
            state_locks: AtomicU32::new(0),
            firmware_source,
            enqueued: AtomicBool::new(false),
            pending_pub: AtomicBool::new(pending_pub),
            pubs_attached: AtomicBool::new(!pending_pub),
            error: AtomicI32::new(0),
        }})
    }}
    fn lock_state(&self) -> MutexGuard<'_, SubState> {{
        self.state_locks.fetch_add(1, Ordering::Relaxed);
        self.state.lock().unwrap()
    }}
    fn source_status(&self) -> Result<bool> {{
        let err = self.error.load(Ordering::Acquire);
        if err != 0 {{
            return Err(err);
        }}
        Ok(false)
    }}
    {adapt_sub(add_pub_fn)}
    {adapt_sub(has_pub_fn)}
    {adapt_sub(mark_enq_fn)}
}}

fn main() {{
    let status = VmStatus::new();

    // 1. Producer T (timestamp) -> Producer B (non-timestamp).
    //    While T is in flight, consumer sees has_pending_publication() == true (refused safely).
    //    When T finishes cleanly, B's publication releases upstream even while B is still running,
    //    so consumers immediately convert B as a firmware input, clearing pending_pubs, and
    //    subsequent checks are completely lock-free.
    {{
        let t_pub = Publication::new(None, status.clone(), true);
        Publication::chain_behind(&t_pub, &[]);
        assert!(t_pub.is_pending());

        let b_sub = Submission::new(true, true);
        let b_pub = Publication::new(Some(b_sub.clone()), status.clone(), false);
        b_sub.add_pending_publication(b_pub.clone(), &[]).unwrap();
        Publication::chain_behind(&b_pub, &[&t_pub]);
        b_sub.mark_enqueued();

        assert!(b_pub.is_pending(), "B pub must stay pending while T is in flight");
        assert!(b_sub.has_pending_publication(), "consumer must refuse B while T is in flight");

        // T finishes cleanly on GPU/host.
        t_pub.finish(Ok([10, 20, 30, 40]));
        assert!(!t_pub.is_pending(), "T pub cleared on clean publish");
        assert!(!b_pub.is_pending(), "B pub released upstream when T succeeded");

        // Consumer 2 arrives while B is still running on GPU: converts immediately!
        assert!(!b_sub.has_pending_publication(), "B must convert once T finishes");
        assert!(b_sub.state.lock().unwrap().pending_pubs.is_empty(), "pending_pubs cleared");

        // Consumer 3 arrives: lock-free fast path!
        let locks_before = b_sub.state_locks.load(Ordering::Relaxed);
        assert!(!b_sub.has_pending_publication());
        assert_eq!(
            b_sub.state_locks.load(Ordering::Relaxed),
            locks_before,
            "settled submission must take zero locks"
        );
    }}

    // 2. Predecessor T fails (Err(EIO)): Publication::pending NEVER clears on error,
    //    so B stays refused until error propagates to Submission::source_status() -> Failed.
    {{
        let t_pub = Publication::new(None, status.clone(), true);
        Publication::chain_behind(&t_pub, &[]);

        let b_sub = Submission::new(true, true);
        let b_pub = Publication::new(Some(b_sub.clone()), status.clone(), false);
        b_sub.add_pending_publication(b_pub.clone(), &[]).unwrap();
        Publication::chain_behind(&b_pub, &[&t_pub]);
        b_sub.mark_enqueued();

        t_pub.finish(Err(EIO));
        assert!(t_pub.is_pending(), "failed T must never clear pending");
        assert!(b_pub.is_pending(), "B behind failed T must never clear pending");
        assert!(b_sub.has_pending_publication(), "B behind failed T must stay refused");

        // Even if B itself returns Ok from GPU, B's publication delivers PRODUCER_FAILED.
        b_pub.finish(Ok([1, 2, 3, 4]));
        assert!(b_pub.is_pending(), "failed B publication must not clear pending");
        assert!(b_sub.has_pending_publication(), "failed B must stay pending");
        assert_eq!(b_sub.source_status(), Err(PRODUCER_FAILED), "consumer sees Failed");
    }}

    // 3. Enqueue-in-progress race guard (`pubs_attached == false` with `initial_pending_pub == true`).
    {{
        // 3a: Mid-enqueue consumer arrives before add_pending_publication/mark_enqueued -> must refuse!
        let sub = Submission::new(true, true);
        assert!(
            sub.has_pending_publication(),
            "mid-enqueue submission with initial_pending_pub must refuse before mark_enqueued"
        );
        // Suppose T finished before EnqueueOrdering::build(), so no Publication was attached.
        sub.mark_enqueued();
        assert!(
            !sub.has_pending_publication(),
            "mark_enqueued with empty pending_pubs must clear pending_pub immediately"
        );
        let locks_before = sub.state_locks.load(Ordering::Relaxed);
        assert!(!sub.has_pending_publication());
        assert_eq!(sub.state_locks.load(Ordering::Relaxed), locks_before);

        // 3b: Predecessor finishes between attach and mark_enqueued -> mark_enqueued clears immediately.
        let t_pub = Publication::new(None, status.clone(), true);
        Publication::chain_behind(&t_pub, &[]);
        let sub2 = Submission::new(true, true);
        let b_pub2 = Publication::new(Some(sub2.clone()), status.clone(), false);
        sub2.add_pending_publication(b_pub2.clone(), &[]).unwrap();
        Publication::chain_behind(&b_pub2, &[&t_pub]);
        t_pub.finish(Ok([0; 4]));
        assert!(!b_pub2.is_pending());
        sub2.mark_enqueued();
        let locks_before = sub2.state_locks.load(Ordering::Relaxed);
        assert!(!sub2.has_pending_publication());
        assert_eq!(sub2.state_locks.load(Ordering::Relaxed), locks_before);
    }}

    // 4. Multi-command submission with 2 members behind T1 and T2:
    //    stays pending until BOTH T1 and T2 finish cleanly.
    {{
        let t1 = Publication::new(None, status.clone(), true);
        let t2 = Publication::new(None, status.clone(), true);
        Publication::chain_behind(&t1, &[]);
        Publication::chain_behind(&t2, &[]);

        let m_sub = Submission::new(true, true);
        let m1 = Publication::new(Some(m_sub.clone()), status.clone(), false);
        let m2 = Publication::new(Some(m_sub.clone()), status.clone(), false);
        m_sub.add_pending_publication(m1.clone(), &[]).unwrap();
        m_sub.add_pending_publication(m2.clone(), &[]).unwrap();
        Publication::chain_behind(&m1, &[&t1]);
        Publication::chain_behind(&m2, &[&t2]);
        m_sub.mark_enqueued();

        assert!(m_sub.has_pending_publication());
        t1.finish(Ok([1; 4]));
        assert!(!m1.is_pending());
        assert!(m2.is_pending());
        assert!(
            m_sub.has_pending_publication(),
            "multi-member submission must stay pending while m2's predecessor T2 is in flight"
        );
        t2.finish(Ok([2; 4]));
        assert!(!m2.is_pending());
        assert!(
            !m_sub.has_pending_publication(),
            "multi-member submission must clear once ALL predecessors release"
        );
    }}

    // 5. Ineligible submission (`firmware_source == false`) ignores add_pending_publication.
    {{
        let t_pub = Publication::new(None, status.clone(), true);
        Publication::chain_behind(&t_pub, &[]);
        let inelig = Submission::new(false, true);
        inelig.add_pending_publication(t_pub, &[]).unwrap();
        assert!(inelig.state.lock().unwrap().pending_pubs.is_empty());
        assert!(!inelig.has_pending_publication());
    }}

    println!("PASS g17-m5-producer-pending-tests");
}}
'''


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--mutation', choices=MUTATIONS, default=None)
    args = parser.parse_args()

    structural(args.mutation)
    src = build_rust_harness(args.mutation)

    with tempfile.TemporaryDirectory(prefix='g17-prod-pending-') as tmp:
        rs = Path(tmp) / 'harness.rs'
        bin_path = Path(tmp) / 'harness'
        rs.write_text(src)
        rustc = os.environ.get('RUSTC', 'rustc')
        comp = subprocess.run(
            [rustc, '--edition=2021', '-O', str(rs), '-o', str(bin_path)],
            capture_output=True,
            text=True,
        )
        if comp.returncode != 0:
            print(comp.stdout)
            print(comp.stderr)
            print('FAIL line 1: rustc failed')
            sys.exit(1)
        run = subprocess.run([str(bin_path)], capture_output=True, text=True)
        sys.stdout.write(run.stdout)
        sys.stderr.write(run.stderr)
        sys.exit(run.returncode)


if __name__ == '__main__':
    main()
