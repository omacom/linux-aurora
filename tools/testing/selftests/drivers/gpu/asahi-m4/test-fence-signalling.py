#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Exercise production DMA-fence lockdep guard and Timeline off-pending signalling."""
from common import kernel_root, output_dir, rustc, sha
import json
import os
import pathlib
import shlex
import subprocess
import tempfile

root = kernel_root()
out = output_dir()
production = root / 'rust/kernel/dma_fence.rs'
source = production.read_text()
guard = source[source.index('/// A lockdep annotation'):source.index('mod private {')]
harness = r'''
#![allow(dead_code)]
mod bindings {
    use std::cell::{Cell,RefCell};
    std::thread_local! {
        static EVENTS:RefCell<Vec<(bool,bool)>> = const { RefCell::new(Vec::new()) };
        static HELD:Cell<bool> = const { Cell::new(false) };
    }
    pub fn events()->Vec<(bool,bool)> { EVENTS.with(|e|e.borrow().clone()) }
    pub unsafe fn dma_fence_begin_signalling()->bool {
        let cookie=HELD.with(|held|held.replace(true));
        EVENTS.with(|e|e.borrow_mut().push((true,cookie))); cookie
    }
    pub unsafe fn dma_fence_end_signalling(cookie:bool) {
        if !cookie { HELD.with(|held|held.set(false)); }
        EVENTS.with(|e|e.borrow_mut().push((false,cookie)));
    }
}
__GUARD__
#[test]
fn nested_sections_keep_their_own_cookie_and_close_in_order() {
    let outer=SignallingGuard::new(); let inner=SignallingGuard::new(); let deepest=SignallingGuard::new();
    drop(deepest); drop(inner); drop(outer);
    #[cfg(CONFIG_LOCKDEP)] assert_eq!(bindings::events(),[(true,false),(true,true),(true,true),(false,true),(false,true),(false,false)]);
    #[cfg(not(CONFIG_LOCKDEP))] assert!(bindings::events().is_empty());
}
#[test]
fn early_return_closes_the_annotation() {
    fn refuse()->Result<(),()> { let _section=SignallingGuard::new(); Err(()) }
    assert!(refuse().is_err());
    #[cfg(CONFIG_LOCKDEP)] assert_eq!(bindings::events(),[(true,false),(false,false)]);
    #[cfg(not(CONFIG_LOCKDEP))] assert!(bindings::events().is_empty());
}
'''.replace('__GUARD__', guard)
unit = out / 'fence-signalling.rs'
unit.write_text(harness)
logs = ''
for lockdep in [False, True]:
    binary = out / ('fence-signalling-' + str(int(lockdep)))
    cfg = ['--cfg', 'CONFIG_LOCKDEP'] if lockdep else []
    for command in [rustc() + ['--edition=2021', '--test', str(unit), '-o', str(binary)] + cfg,
                    [str(binary), '--nocapture']]:
        result = subprocess.run(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        logs += result.stdout
        print(result.stdout, end='')
        (out / 'fence-signalling.log').write_text(logs)
        if result.returncode:
            raise SystemExit(result.returncode)
# The cookie belongs to a task: moving its production guard to another thread must fail.
not_send = out / 'fence-signalling-not-send.rs'
not_send.write_text(harness + '\nfn main(){ let guard=SignallingGuard::new(); std::thread::spawn(move||drop(guard)); }\n')
result = subprocess.run(rustc() + ['--edition=2021', str(not_send), '-o', str(out/'not-send')],
                        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
(out / 'fence-signalling-not-send.log').write_text(result.stdout)
assert result.returncode and 'E0277' in result.stdout and 'cannot be sent between threads safely' in result.stdout, result.stdout

fence_source_path = root / 'drivers/gpu/drm/asahi/g16/fence.rs'
fence_source = fence_source_path.read_text()


def extract_function(text, name):
    marker = text.index('fn ' + name + '(')
    start = text.rfind('\n', 0, marker) + 1
    first = text.index('{', marker)
    depth = 1
    at = first + 1
    while depth:
        depth += (text[at] == '{') - (text[at] == '}')
        at += 1
    return text[start:at]


signal_batch_line = [
    line for line in fence_source.splitlines() if line.startswith('const SIGNAL_BATCH:')
][0]
timeline_complete_fn = extract_function(fence_source, 'complete')
input_fences_src = fence_source[
    fence_source.index('/// Inline storage for the common 0-2 input fences'):
    fence_source.index('/// Reads a retained dependency')
]
fw_waits_src = fence_source[
    fence_source.index('/// Maximum distinct cross-queue firmware waits'):
    fence_source.index('/// Fence operations of G16 job fences.')
]
syncs_src = fence_source[
    fence_source.index('/// The syncs of one SUBMIT.'):
]

timeline_harness = r'''
#![allow(dead_code)]
use std::sync::{Arc, Barrier, Mutex as StdMutex};
use std::sync::atomic::{AtomicI32, AtomicU64, Ordering};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Error(i32);
const EIO: Error = Error(-5);
const ENOMEM: Error = Error(-12);
const ENOSPC: Error = Error(-28);
const ECANCELED: Error = Error(-125);
const GFP_KERNEL: u32 = 0;
type Result<T = ()> = std::result::Result<T, Error>;

mod input_fences_test {
    use super::{Result, ENOMEM, GFP_KERNEL};
    use std::cell::Cell;

    std::thread_local! {
        static ALLOCS: Cell<u32> = const { Cell::new(0) };
        static FAIL_NEXT: Cell<bool> = const { Cell::new(false) };
    }

    #[derive(Clone, Debug, PartialEq, Eq)]
    pub(crate) struct Fence(pub(crate) u32);

    pub(crate) struct KVec<T>(Vec<T>);
    impl<T> KVec<T> {
        fn with_capacity(cap: usize, _flags: u32) -> Result<Self> {
            if FAIL_NEXT.with(|f| f.replace(false)) {
                return Err(ENOMEM);
            }
            ALLOCS.with(|a| a.set(a.get() + 1));
            Ok(Self(Vec::with_capacity(cap)))
        }
        fn push(&mut self, v: T, _flags: u32) -> Result {
            if FAIL_NEXT.with(|f| f.replace(false)) {
                return Err(ENOMEM);
            }
            self.0.push(v);
            Ok(())
        }
        fn push_within_capacity(&mut self, v: T) -> std::result::Result<(), T> {
            self.0.push(v);
            Ok(())
        }
    }
    impl<T> core::ops::Deref for KVec<T> {
        type Target = [T];
        fn deref(&self) -> &[T] { &self.0 }
    }

    INPUT_FENCES_SRC

    #[test]
    fn input_fences_inline_zero_to_two_and_spill_safely() {
        ALLOCS.with(|a| a.set(0));
        let mut inputs = InputFences::new();
        assert_eq!(&*inputs, &[]);
        inputs.push(Fence(10)).unwrap();
        assert_eq!(&*inputs, &[Fence(10)]);
        inputs.push(Fence(20)).unwrap();
        assert_eq!(&*inputs, &[Fence(10), Fence(20)]);
        assert_eq!(ALLOCS.with(|a| a.get()), 0);
        // OOM during 2 -> 3 spill preserves the 2 inline fences intact.
        FAIL_NEXT.with(|f| f.set(true));
        assert_eq!(inputs.push(Fence(30)), Err(ENOMEM));
        assert_eq!(&*inputs, &[Fence(10), Fence(20)]);
        assert_eq!(ALLOCS.with(|a| a.get()), 0);
        // Spill succeeds with one allocation and keeps exact order.
        inputs.push(Fence(30)).unwrap();
        inputs.push(Fence(40)).unwrap();
        assert_eq!(ALLOCS.with(|a| a.get()), 1);
        assert_eq!(&*inputs, &[Fence(10), Fence(20), Fence(30), Fence(40)]);
    }
}

struct Mutex<T>(StdMutex<T>);
impl<T> Mutex<T> {
    fn new(v: T) -> Self { Self(StdMutex::new(v)) }
    fn lock(&self) -> std::sync::MutexGuard<'_, T> { self.0.lock().unwrap() }
    fn try_lock(&self) -> std::sync::TryLockResult<std::sync::MutexGuard<'_, T>> {
        self.0.try_lock()
    }
}

#[derive(Clone)]
struct JobFenceOps;
struct FenceInner {
    seqno: u64,
    error: AtomicI32,
    log: Arc<StdMutex<Vec<(u64, i32)>>>,
    on_signal: Option<Arc<dyn Fn(u64) + Send + Sync>>,
}
#[derive(Clone)]
struct UserFence<T>(Arc<FenceInner>, core::marker::PhantomData<T>);
impl UserFence<JobFenceOps> {
    fn new(
        seqno: u64,
        log: Arc<StdMutex<Vec<(u64, i32)>>>,
        on_signal: Option<Arc<dyn Fn(u64) + Send + Sync>>,
    ) -> Self {
        Self(
            Arc::new(FenceInner {
                seqno,
                error: AtomicI32::new(0),
                log,
                on_signal,
            }),
            core::marker::PhantomData,
        )
    }
    fn raw(&self) -> *const FenceInner { Arc::as_ptr(&self.0) }
    fn set_error(&self, error: Error) { self.0.error.store(error.0, Ordering::Release); }
    fn signal(&self) {
        if let Some(cb) = &self.0.on_signal {
            cb(self.0.seqno);
        }
        self.0.log.lock().unwrap().push((self.0.seqno, self.0.error.load(Ordering::Acquire)));
    }
}

fn signal_fence(fence: &UserFence<JobFenceOps>) {
    fence.signal();
}

SIGNAL_BATCH_LINE

struct Pending {
    fence: UserFence<JobFenceOps>,
    result: Option<Result>,
}

struct Timeline {
    next_seq: AtomicU64,
    signaller: Mutex<()>,
    pending: Mutex<Vec<Pending>>,
    log: Arc<StdMutex<Vec<(u64, i32)>>>,
}

impl Timeline {
    fn new() -> Arc<Self> {
        Arc::new(Self {
            next_seq: AtomicU64::new(1),
            signaller: Mutex::new(()),
            pending: Mutex::new(Vec::new()),
            log: Arc::new(StdMutex::new(Vec::new())),
        })
    }

    fn next(&self, on_signal: Option<Arc<dyn Fn(u64) + Send + Sync>>) -> UserFence<JobFenceOps> {
        let seq = self.next_seq.fetch_add(1, Ordering::AcqRel);
        let fence = UserFence::new(seq, self.log.clone(), on_signal);
        self.pending.lock().push(Pending { fence: fence.clone(), result: None });
        fence
    }

    TIMELINE_COMPLETE_FN
}

#[test]
fn out_of_order_and_large_batches_signal_strictly_in_order() {
    let tl = Timeline::new();
    let count = SIGNAL_BATCH * 3 + 2;
    let fences: Vec<_> = (0..count).map(|_| tl.next(None)).collect();
    for i in (1..count).rev() {
        let res = if i % 7 == 0 { Err(EIO) } else { Ok(()) };
        tl.complete(&fences[i], res);
    }
    assert!(tl.log.lock().unwrap().is_empty());
    tl.complete(&fences[1], Err(ECANCELED));
    tl.complete(&fences[0], Ok(()));
    let log = tl.log.lock().unwrap().clone();
    assert_eq!(log.len(), count);
    for (idx, (seq, err)) in log.iter().enumerate() {
        assert_eq!(*seq, (idx + 1) as u64);
        assert_eq!(*err, if idx != 0 && idx % 7 == 0 { EIO.0 } else { 0 });
    }
    assert!(tl.pending.lock().is_empty());
    tl.complete(&fences[0], Err(EIO));
    assert_eq!(tl.log.lock().unwrap().len(), count);
}

#[test]
fn signal_callbacks_do_not_hold_pending_lock_and_allow_next() {
    let tl = Timeline::new();
    let tl_cb = tl.clone();
    let f1 = tl.next(Some(Arc::new(move |_| {
        assert!(tl_cb.pending.try_lock().is_ok());
        let _f_nested = tl_cb.next(None);
    })));
    tl.complete(&f1, Ok(()));
    assert_eq!(tl.log.lock().unwrap().len(), 1);
    assert_eq!(tl.pending.lock().len(), 1);
}

#[test]
fn concurrent_completers_preserve_strict_fifo_signal_order() {
    for _ in 0..64 {
        let tl = Timeline::new();
        let n = 16usize;
        let fences: Vec<_> = (0..n).map(|_| tl.next(None)).collect();
        let barrier = Arc::new(Barrier::new(n));
        let mut threads = Vec::with_capacity(n);
        for (i, fence) in fences.into_iter().enumerate() {
            let tl = tl.clone();
            let barrier = barrier.clone();
            threads.push(std::thread::spawn(move || {
                barrier.wait();
                tl.complete(&fence, if i == 5 { Err(ECANCELED) } else { Ok(()) });
            }));
        }
        for t in threads {
            t.join().unwrap();
        }
        let log = tl.log.lock().unwrap().clone();
        assert_eq!(log.len(), n);
        for (idx, (seq, err)) in log.iter().enumerate() {
            assert_eq!(*seq, (idx + 1) as u64);
            assert_eq!(*err, if idx == 5 { ECANCELED.0 } else { 0 });
        }
        assert!(tl.pending.lock().is_empty());
    }
}

mod cumulative_syncs_test {
    use super::{Error, Result, EIO, ENOMEM, ENOSPC};
    use std::cell::RefCell;
    use std::rc::Rc;

    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub(crate) struct Fence(pub(crate) i32);

    pub(crate) struct Timeline;
    impl Timeline {
        pub(crate) fn refused(&self, error: Error) -> Fence {
            Fence(error.0)
        }
    }

    pub(crate) mod g17 {
        pub(crate) mod sync_output {
            use super::super::{Fence, Result, ENOMEM};
            use std::cell::RefCell;
            use std::rc::Rc;

            #[derive(Default)]
            pub(crate) struct BundleLog {
                pub(crate) published: Vec<Fence>,
                pub(crate) compute_only: Vec<bool>,
                pub(crate) failed: Vec<Fence>,
                pub(crate) fail_publish: bool,
            }

            pub(crate) struct SignalBundle(pub(crate) Rc<RefCell<BundleLog>>);
            impl SignalBundle {
                pub(crate) fn publish(&mut self, fence: &Fence, compute_only: bool) -> Result {
                    assert!(
                        !compute_only,
                        "G16 must not trigger G17 compute-waiter effort accounting"
                    );
                    let mut log = self.0.borrow_mut();
                    log.compute_only.push(compute_only);
                    if log.fail_publish {
                        return Err(ENOMEM);
                    }
                    log.published.push(*fence);
                    Ok(())
                }
                pub(crate) fn fail(&mut self, fence: &Fence) {
                    self.0.borrow_mut().failed.push(*fence);
                }
            }
        }
    }

    pub(crate) struct SyncItem {
        pub(crate) installed: Rc<RefCell<Vec<Fence>>>,
        pub(crate) cumulative: Option<g17::sync_output::SignalBundle>,
    }

    pub(crate) type KVVec<T> = Vec<T>;

    fn install(outputs: impl Iterator<Item = SyncItem>, fence: &Fence) {
        for sync in outputs {
            sync.installed.borrow_mut().push(*fence);
        }
    }

    SYNCS_SRC

    #[test]
    fn cumulative_bundle_publishes_and_handles_oom_refusal_cleanly() {
        let log = Rc::new(RefCell::new(g17::sync_output::BundleLog::default()));
        let out_log = Rc::new(RefCell::new(Vec::new()));
        let items = vec![
            SyncItem { installed: out_log.clone(), cumulative: None },
            SyncItem {
                installed: out_log.clone(),
                cumulative: Some(g17::sync_output::SignalBundle(log.clone())),
            },
        ];
        let mut syncs = Syncs::new(items, 1);
        assert_eq!(syncs.inputs().len(), 1);
        syncs.publish(&Fence(42)).unwrap();
        assert_eq!(log.borrow().published, vec![Fence(42)]);
        assert!(log.borrow().failed.is_empty());
        assert!(out_log.borrow().is_empty());
        // Calling refuse() after successful publish() is a no-op.
        syncs.refuse(&Timeline, EIO);
        assert!(log.borrow().failed.is_empty());

        // ENOMEM during publish() leaves bundle armed so refuse() installs error fence.
        let log2 = Rc::new(RefCell::new(g17::sync_output::BundleLog {
            fail_publish: true,
            ..Default::default()
        }));
        let items2 = vec![SyncItem {
            installed: out_log.clone(),
            cumulative: Some(g17::sync_output::SignalBundle(log2.clone())),
        }];
        let mut syncs2 = Syncs::new(items2, 0);
        assert_eq!(syncs2.publish(&Fence(99)), Err(ENOMEM));
        assert!(log2.borrow().published.is_empty());
        syncs2.refuse(&Timeline, ENOMEM);
        assert_eq!(log2.borrow().failed, vec![Fence(ENOMEM.0)]);
    }
}

mod fw_waits_test {
    use super::{Error, Result, GFP_KERNEL};
    use std::sync::atomic::{AtomicBool, Ordering};
    use std::sync::Arc;

    const E2BIG: Error = Error(-7);

    pub(crate) struct QueueState(u32);

    pub(crate) struct KVec<T>(Vec<T>);
    impl<T> KVec<T> {
        fn with_capacity(cap: usize, _flags: u32) -> Result<Self> {
            Ok(Self(Vec::with_capacity(cap)))
        }
        fn push(&mut self, v: T, _flags: u32) -> Result {
            self.0.push(v);
            Ok(())
        }
        fn push_within_capacity(&mut self, v: T) -> std::result::Result<(), T> {
            self.0.push(v);
            Ok(())
        }
    }
    impl<T> core::ops::Deref for KVec<T> {
        type Target = [T];
        fn deref(&self) -> &[T] { &self.0 }
    }
    impl<T> core::ops::DerefMut for KVec<T> {
        fn deref_mut(&mut self) -> &mut [T] { &mut self.0 }
    }

    FW_WAITS_SRC

    #[test]
    fn fw_waits_coalesces_deep_two_queue_timeline_chain_and_merges_engines() {
        let q0 = Arc::new(QueueState(0));
        let q1 = Arc::new(QueueState(1));
        let mut waits = FwWaits::Empty;
        // 64 alternating timeline hops across 2 queues coalesce to 2 per-queue entries.
        for hop in 1..=64u64 {
            let (q, r, c) = if hop % 2 == 1 {
                (q0.clone(), Some((hop + 1) / 2), Some(hop))
            } else {
                (q1.clone(), None, Some(hop / 2))
            };
            let origin = Arc::new(FenceOrigin::new(1, 7, q, [r, c]));
            waits.push_unique(origin).unwrap();
        }
        assert_eq!(waits.len(), 2);
        let w0 = waits.iter().find(|w| Arc::ptr_eq(&w.queue, &q0)).unwrap();
        let w1 = waits.iter().find(|w| Arc::ptr_eq(&w.queue, &q1)).unwrap();
        assert_eq!(w0.last_ordinal, [Some(32), Some(63)]);
        assert_eq!(w1.last_ordinal, [None, Some(32)]);

        // Merging an earlier render-only origin with a later compute-only origin on q1 keeps both.
        waits
            .push_unique(Arc::new(FenceOrigin::new(1, 7, q1.clone(), [Some(5), None])))
            .unwrap();
        let w1 = waits.iter().find(|w| Arc::ptr_eq(&w.queue, &q1)).unwrap();
        assert_eq!(w1.last_ordinal, [Some(5), Some(32)]);
    }

    #[test]
    fn fw_waits_caps_distinct_queues_at_max_fw_waits() {
        let mut waits = FwWaits::Empty;
        for idx in 0..MAX_FW_WAITS {
            let q = Arc::new(QueueState(idx as u32));
            let origin = Arc::new(FenceOrigin::new(1, 7, q, [None, Some(1)]));
            waits.push_unique(origin).unwrap();
        }
        assert_eq!(waits.len(), MAX_FW_WAITS);
        let extra = Arc::new(FenceOrigin::new(
            1,
            7,
            Arc::new(QueueState(99)),
            [None, Some(1)],
        ));
        assert_eq!(waits.push_unique(extra), Err(E2BIG));
    }
}
'''.replace('SIGNAL_BATCH_LINE', signal_batch_line).replace(
    'TIMELINE_COMPLETE_FN', timeline_complete_fn
).replace('INPUT_FENCES_SRC', input_fences_src).replace(
    'FW_WAITS_SRC', fw_waits_src
).replace(
    'SYNCS_SRC', syncs_src.replace('crate::g17::', 'g17::')
)

with tempfile.TemporaryDirectory(prefix='m4-rust-timeline-') as directory:
    directory = pathlib.Path(directory)
    tl_unit = directory / 'timeline.rs'
    tl_unit.write_text(timeline_harness)
    tl_bin = directory / 'timeline'
    for command in [
        rustc() + ['--edition=2021', '--test', '-Dwarnings', str(tl_unit), '-o', str(tl_bin)],
        [str(tl_bin), '--nocapture'],
    ]:
        result = subprocess.run(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        logs += result.stdout
        print(result.stdout, end='')
        (out / 'fence-signalling.log').write_text(logs)
        if result.returncode:
            raise SystemExit(result.returncode)

# Exercise the actual production g17/sync_input.c collector against lightweight C dma_fence
# and dma_fence_chain shims to prove deep 2-queue timeline chains coalesce without -ENOSPC,
# skip signalled leaves, and preserve error leaves.
sync_input_c = root / 'drivers/gpu/drm/asahi/g17/sync_input.c'
sync_input_dir = sync_input_c.parent
c_harness = r'''
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef uint64_t u64;
#define ASAHI_G17_SYNC_SCOPE_H 1
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define GFP_KERNEL 0
#define __GFP_NOWARN 0
#define READ_ONCE(x) (x)
#define noinline_for_stack __attribute__((noinline))

static inline void smp_rmb(void)
{
}
#define GFP_KERNEL_ACCOUNT 0

struct dma_fence {
	uint64_t context;
	uint64_t seqno;
	bool signaled;
	int error;
	int refcount;
	bool is_chain;
	bool is_container;
	bool is_scope;
	bool bound_scope;
	int fail_on_children;
	struct dma_fence *chain_next;
	struct dma_fence *chain_fence;
	struct dma_fence *scope_children[2];
};

static unsigned int unwrap_calls;
static unsigned int scope_children_calls;

struct dma_fence_unwrap {
	struct dma_fence *chain;
	struct dma_fence *array;
	unsigned int index;
};

static inline struct dma_fence *dma_fence_get(struct dma_fence *f)
{
	if (f)
		++f->refcount;
	return f;
}

static inline void dma_fence_put(struct dma_fence *f)
{
	if (f) {
		assert(f->refcount > 0);
		--f->refcount;
	}
}

static inline bool dma_fence_is_signaled(struct dma_fence *f)
{
	return f && f->signaled;
}

static inline bool dma_fence_is_later(struct dma_fence *f1, struct dma_fence *f2)
{
	return f1->seqno > f2->seqno;
}

static inline bool dma_fence_is_container(struct dma_fence *f)
{
	return f && (f->is_chain || f->is_container);
}

static inline struct dma_fence *dma_fence_unwrap_first(struct dma_fence *head,
						       struct dma_fence_unwrap *cursor)
{
	cursor->chain = NULL;
	cursor->array = NULL;
	cursor->index = 0;
	if (!head)
		return NULL;
	if (head->is_chain) {
		++unwrap_calls;
		cursor->chain = dma_fence_get(head);
		return head->chain_fence;
	}
	return head;
}

static inline struct dma_fence *dma_fence_unwrap_next(struct dma_fence_unwrap *cursor)
{
	struct dma_fence *next;

	if (!cursor->chain)
		return NULL;
	next = cursor->chain->chain_next;
	dma_fence_put(cursor->chain);
	if (!next) {
		cursor->chain = NULL;
		return NULL;
	}
	cursor->chain = dma_fence_get(next);
	return next->chain_fence;
}

#define dma_fence_unwrap_for_each(fence, cursor, head) \
	for ((fence) = dma_fence_unwrap_first((head), (cursor)); (fence); \
	     (fence) = dma_fence_unwrap_next((cursor)))

static inline void *kvmalloc_array(size_t n, size_t size, int flags)
{
	(void)flags;
	return calloc(n, size);
}

static inline void kvfree(void *p)
{
	free(p);
}

static struct dma_fence stub_fence = {
	.signaled = true,
	.refcount = 1,
};

static struct dma_fence mock_barrier;
static struct dma_fence *mock_barrier_children[128];
static size_t mock_barrier_count;
static unsigned int mock_barrier_calls;

static inline struct dma_fence *dma_fence_get_stub(void)
{
	return dma_fence_get(&stub_fence);
}

static inline struct dma_fence *asahi_g17_barrier_create(struct dma_fence *const *fences,
							 size_t count)
{
	size_t i;

	if (count == 0)
		return dma_fence_get_stub();
	if (count == 1)
		return dma_fence_get(fences[0]);
	assert(count <= ARRAY_SIZE(mock_barrier_children));
	++mock_barrier_calls;
	mock_barrier_count = count;
	for (i = 0; i < count; ++i)
		mock_barrier_children[i] = fences[i];
	mock_barrier.signaled = false;
	mock_barrier.error = 0;
	mock_barrier.refcount = 1;
	return &mock_barrier;
}

static inline bool asahi_g17_is_barrier(struct dma_fence *f)
{
	return f == &mock_barrier;
}

static inline struct dma_fence *asahi_g17_barrier_child(struct dma_fence *f, unsigned int index)
{
	if (f->signaled || index >= mock_barrier_count)
		return NULL;
	return dma_fence_get(mock_barrier_children[index]);
}

static inline bool asahi_g17_is_scope(struct dma_fence *f)
{
	return f && f->is_scope;
}

static inline struct dma_fence *asahi_g17_scope_for_chain(struct dma_fence *f)
{
	if (!f || !f->is_chain || !f->bound_scope || !f->chain_fence || !f->chain_fence->is_scope)
		return NULL;
	return f->chain_fence;
}

static inline unsigned int asahi_g17_scope_children(struct dma_fence *f,
						    struct dma_fence *out[2])
{
	unsigned int i, count = 0;

	++scope_children_calls;
	if (f && f->fail_on_children) {
		f->signaled = true;
		f->error = f->fail_on_children;
		f->fail_on_children = 0;
		return 0;
	}
	if (!f || !f->is_scope || f->signaled)
		return 0;
	for (i = 0; i < 2; ++i)
		if (f->scope_children[i])
			out[count++] = dma_fence_get(f->scope_children[i]);
	return count;
}

#include "sync_input.h"
#include "sync_input.c"

int main(void)
{
	enum { HOPS = 256 };
	struct dma_fence leaves[HOPS];
	struct dma_fence chains[HOPS];
	struct asahi_g17_fence_leaf out[4];
	int n, i;

	/* 256 alternating unsignalled hops across 2 contexts (10 and 20). */
	memset(leaves, 0, sizeof(leaves));
	memset(chains, 0, sizeof(chains));
	for (i = 0; i < HOPS; ++i) {
		leaves[i].context = (i % 2 == 0) ? 10 : 20;
		leaves[i].seqno = (uint64_t)(i / 2 + 1);
		leaves[i].signaled = false;
		leaves[i].error = 0;
		leaves[i].refcount = 1;

		chains[i].is_chain = true;
		chains[i].refcount = 1;
		chains[i].chain_fence = &leaves[i];
		chains[i].chain_next = (i > 0) ? &chains[i - 1] : NULL;
	}

	/* Unsignalled fence ignores pre-populated error until signaled. */
	leaves[0].error = -5;
	assert(asahi_g17_fence_status(&leaves[0]) == 0);
	leaves[0].error = 0;

	/* Coalesced collector fits a 256-hop 2-queue timeline chain into capacity=4 with 2 leaves. */
	n = asahi_g17_collect_fences_coalesced(&chains[HOPS - 1], out, 4);
	assert(n == 2);
	assert((out[0].fence == &leaves[HOPS - 1] && out[1].fence == &leaves[HOPS - 2]) ||
	       (out[1].fence == &leaves[HOPS - 1] && out[0].fence == &leaves[HOPS - 2]));
	for (i = 0; i < n; ++i) {
		assert(out[i].status == 0);
		asahi_g17_put_fence(out[i].fence);
	}

	/* Non-coalesced collector still sees distinct unsignalled leaves and hits -ENOSPC at cap=4. */
	n = asahi_g17_collect_fences(&chains[HOPS - 1], out, 4);
	assert(n == -ENOSPC);

	/* Already-signalled leaves (status > 0) are skipped by both collectors. */
	for (i = 0; i < HOPS; ++i) {
		leaves[i].signaled = true;
		leaves[i].error = 0;
	}
	assert(asahi_g17_fence_status(&leaves[0]) == 1);
	n = asahi_g17_collect_fences_coalesced(&chains[HOPS - 1], out, 4);
	assert(n == 0);
	n = asahi_g17_collect_fences(&chains[HOPS - 1], out, 4);
	assert(n == 0);

	/* Error leaf (status < 0) is preserved even when a later same-context leaf is unsignalled. */
	leaves[5].signaled = true;
	leaves[5].error = -5;
	assert(asahi_g17_fence_status(&leaves[5]) == -5);
	leaves[HOPS - 1].signaled = false;
	leaves[HOPS - 2].signaled = false;
	n = asahi_g17_collect_fences_coalesced(&chains[HOPS - 1], out, 4);
	assert(n == 3);
	{
		bool saw_err = false, saw_ctx10 = false, saw_ctx20 = false;
		for (i = 0; i < n; ++i) {
			if (out[i].fence == &leaves[5] && out[i].status == -5)
				saw_err = true;
			else if (out[i].fence == &leaves[HOPS - 2] && out[i].status == 0)
				saw_ctx10 = true;
			else if (out[i].fence == &leaves[HOPS - 1] && out[i].status == 0)
				saw_ctx20 = true;
			asahi_g17_put_fence(out[i].fence);
		}
		assert(saw_err && saw_ctx10 && saw_ctx20);
	}

	/* Distinct-context unsignalled leaves (such as independent ExportFences) are all
	 * preserved by the C collector so Backend::input_sources() retains error dependencies. */
	{
		struct dma_fence pub_leaves[3];
		struct dma_fence pub_chains[3];

		memset(pub_leaves, 0, sizeof(pub_leaves));
		memset(pub_chains, 0, sizeof(pub_chains));
		for (i = 0; i < 3; ++i) {
			pub_leaves[i].context = (uint64_t)(100 + i);
			pub_leaves[i].refcount = 1;

			pub_chains[i].is_chain = true;
			pub_chains[i].refcount = 1;
			pub_chains[i].chain_fence = &pub_leaves[i];
			pub_chains[i].chain_next = (i > 0) ? &pub_chains[i - 1] : NULL;
		}
		n = asahi_g17_collect_fences_coalesced(&pub_chains[2], out, 4);
		assert(n == 3);
		for (i = 0; i < n; ++i) {
			assert(out[i].status == 0);
			asahi_g17_put_fence(out[i].fence);
		}
		for (i = 0; i < 3; ++i) {
			assert(pub_leaves[i].refcount == 1);
			assert(pub_chains[i].refcount == 1);
		}
	}

	/* Bound cumulative chain short-circuits both status and collection in O(1)
	 * without walking the chain list. */
	{
		struct dma_fence active_leaf = { .context = 300, .seqno = 1, .refcount = 1 };
		struct dma_fence scope = {
			.context = 301,
			.seqno = 2,
			.refcount = 1,
			.is_scope = true,
			.scope_children = { &active_leaf, NULL },
		};
		struct dma_fence bound_head = {
			.refcount = 1,
			.is_chain = true,
			.bound_scope = true,
			.chain_fence = &scope,
			.chain_next = &chains[HOPS - 1],
		};

		unwrap_calls = 0;
		assert(asahi_g17_fence_status(&bound_head) == 0);
		n = asahi_g17_collect_fences_coalesced(&bound_head, out, 4);
		assert(unwrap_calls == 0);
		assert(n == 1 && out[0].fence == &active_leaf && out[0].status == 0);
		asahi_g17_put_fence(out[0].fence);

		scope.signaled = true;
		scope.error = -5;
		assert(asahi_g17_fence_status(&bound_head) == -5);
		n = asahi_g17_collect_fences_coalesced(&bound_head, out, 4);
		assert(unwrap_calls == 0);
		assert(n == 1 && out[0].fence == &scope && out[0].status == -5);
		asahi_g17_put_fence(out[0].fence);

		assert(active_leaf.refcount == 1);
		assert(scope.refcount == 1);
		assert(bound_head.refcount == 1);
	}

	/* Unbound user timeline chain of overlapping cumulative scopes expands
	 * each scope once (O(N), not O(N^2)) and coalesces same-context leaves. */
	{
		enum { N = 32 };
		struct dma_fence uleaves[N];
		struct dma_fence uscopes[N];
		struct dma_fence uchains[N];

		memset(uleaves, 0, sizeof(uleaves));
		memset(uscopes, 0, sizeof(uscopes));
		memset(uchains, 0, sizeof(uchains));
		for (i = 0; i < N; ++i) {
			uleaves[i].context = 400;
			uleaves[i].seqno = i + 1;
			uleaves[i].refcount = 1;
			uscopes[i].context = 401;
			uscopes[i].seqno = i + 1;
			uscopes[i].refcount = 1;
			uscopes[i].is_scope = true;
			uscopes[i].scope_children[0] = i ? &uscopes[i - 1] : NULL;
			uscopes[i].scope_children[1] = &uleaves[i];
			uchains[i].refcount = 1;
			uchains[i].is_chain = true;
			uchains[i].chain_fence = &uscopes[i];
			uchains[i].chain_next = i ? &uchains[i - 1] : NULL;
		}
		scope_children_calls = 0;
		n = asahi_g17_collect_fences_coalesced(&uchains[N - 1], out, 4);
		assert(n == 1 && out[0].fence == &uleaves[N - 1] && out[0].status == 0);
		assert(scope_children_calls == N);
		asahi_g17_put_fence(out[0].fence);
		for (i = 0; i < N; ++i) {
			assert(uleaves[i].refcount == 1);
			assert(uscopes[i].refcount == 1);
			assert(uchains[i].refcount == 1);
		}
	}

	/* Concurrent transition from pending to signaled-with-error between
	 * status read and scope_children() must preserve the failed scope leaf. */
	{
		struct dma_fence racing_scope;

		memset(&racing_scope, 0, sizeof(racing_scope));
		racing_scope.context = 500;
		racing_scope.seqno = 1;
		racing_scope.refcount = 1;
		racing_scope.is_scope = true;
		racing_scope.fail_on_children = -5;

		n = asahi_g17_collect_fences_coalesced(&racing_scope, out, 4);
		assert(n == 1 && out[0].fence == &racing_scope && out[0].status == -5);
		asahi_g17_put_fence(out[0].fence);
		assert(racing_scope.refcount == 1);
	}

	/* Every refcount returns cleanly to 1 (no leaks or double puts). */
	for (i = 0; i < HOPS; ++i) {
		assert(leaves[i].refcount == 1);
		assert(chains[i].refcount == 1);
	}

	/* Exercise asahi_g17_merge_fences fast paths, dedup, and error preservation. */
	{
		struct dma_fence f[10];
		struct dma_fence *in[12];
		struct dma_fence *m;

		memset(f, 0, sizeof(f));
		for (i = 0; i < 10; ++i)
			f[i].refcount = 1;

		/* All signalled cleanly -> stub, no barrier allocated. */
		for (i = 0; i < 4; ++i) {
			f[i].context = 100 + i;
			f[i].seqno = 1;
			f[i].signaled = true;
			in[i] = &f[i];
		}
		mock_barrier_calls = 0;
		m = asahi_g17_merge_fences(in, 4);
		assert(m == &stub_fence);
		assert(mock_barrier_calls == 0);
		dma_fence_put(m);

		/* Multiple unsignalled fences on one context coalesce to latest without barrier. */
		f[0].context = 200; f[0].seqno = 3; f[0].signaled = false;
		f[1].context = 200; f[1].seqno = 9; f[1].signaled = false;
		f[2].context = 200; f[2].seqno = 5; f[2].signaled = false;
		f[3].context = 201; f[3].seqno = 1; f[3].signaled = true;
		in[0] = &f[0]; in[1] = &f[1]; in[2] = &f[2]; in[3] = &f[3]; in[4] = &f[1];
		m = asahi_g17_merge_fences(in, 5);
		assert(m == &f[1]);
		assert(mock_barrier_calls == 0);
		dma_fence_put(m);

		/* Already-signalled error fence alone -> preserved directly, never dropped. */
		f[4].context = 300; f[4].seqno = 1; f[4].signaled = true; f[4].error = -5;
		in[0] = &f[3]; in[1] = &f[4];
		m = asahi_g17_merge_fences(in, 2);
		assert(m == &f[4]);
		assert(mock_barrier_calls == 0);
		dma_fence_put(m);

		/* Already-signalled error fence + unsignalled fences -> barrier includes error + latest per context. */
		f[5].context = 400; f[5].seqno = 2; f[5].signaled = false;
		f[6].context = 401; f[6].seqno = 7; f[6].signaled = false;
		f[7].context = 401; f[7].seqno = 4; f[7].signaled = false;
		in[0] = &f[3]; in[1] = &f[5]; in[2] = &f[4]; in[3] = &f[6]; in[4] = &f[7];
		m = asahi_g17_merge_fences(in, 5);
		assert(m == &mock_barrier);
		assert(mock_barrier_calls == 1);
		assert(mock_barrier_count == 3);
		assert(mock_barrier_children[0] == &f[5]);
		assert(mock_barrier_children[1] == &f[6]);
		assert(mock_barrier_children[2] == &f[4]);
		dma_fence_put(m);

		/* Heap-allocated (>64) path with distinct contexts + adjacent duplicate. */
		{
			struct dma_fence many[70];
			struct dma_fence *many_in[71];
			int k;

			memset(many, 0, sizeof(many));
			for (k = 0; k < 70; ++k) {
				many[k].context = 1000 + (uint64_t)k;
				many[k].seqno = 1;
				many[k].signaled = false;
				many[k].refcount = 1;
				many_in[k] = &many[k];
			}
			many_in[70] = &many[69];
			m = asahi_g17_merge_fences(many_in, 71);
			assert(m == &mock_barrier);
			assert(mock_barrier_calls == 2);
			assert(mock_barrier_count == 70);
			dma_fence_put(m);
		}

		/* Every failed input stays a child: none is dropped or coalesced. */
		f[8].context = 300; f[8].seqno = 2; f[8].signaled = true; f[8].error = -7;
		in[0] = &f[4]; in[1] = &f[5]; in[2] = &f[8];
		m = asahi_g17_merge_fences(in, 3);
		assert(m == &mock_barrier && mock_barrier_count == 3);
		assert(mock_barrier_children[0] == &f[5]);
		n = asahi_g17_collect_fences_coalesced(m, out, 4);
		assert(n == 3);
		for (i = 0; i < n; ++i) {
			assert(out[i].status == (out[i].fence == &f[4] ? -5 :
						 out[i].fence == &f[8] ? -7 : 0));
			asahi_g17_put_fence(out[i].fence);
		}
		dma_fence_put(m);

		/* Past the first 16 leaves, an adjacent same-context leaf still coalesces. */
		{
			struct dma_fence many[20];
			struct dma_fence *many_in[20];
			int k;

			memset(many, 0, sizeof(many));
			for (k = 0; k < 20; ++k) {
				many[k].context = k < 18 ? 1000 + (uint64_t)k : 2000;
				many[k].seqno = (uint64_t)k;
				many[k].refcount = 1;
				many_in[k] = &many[k];
			}
			m = asahi_g17_merge_fences(many_in, 20);
			assert(m == &mock_barrier && mock_barrier_count == 19);
			assert(mock_barrier_children[18] == &many[19]);
			dma_fence_put(m);
		}

		/* A timeline input joins by its leaves, coalesced per context, behind many
		 * flat ones: 256 hops over two contexts add two children. */
		{
			struct dma_fence many[40];
			struct dma_fence *many_in[41];
			int k;

			memset(many, 0, sizeof(many));
			for (k = 0; k < 40; ++k) {
				many[k].context = 1000 + (uint64_t)k;
				many[k].seqno = 1;
				many[k].refcount = 1;
				many_in[k] = &many[k];
			}
			for (k = 0; k < HOPS; ++k) {
				leaves[k].signaled = false;
				leaves[k].error = 0;
			}
			many_in[40] = &chains[HOPS - 1];
			m = asahi_g17_merge_fences(many_in, 41);
			assert(m == &mock_barrier && mock_barrier_count == 42);
			assert(mock_barrier_children[40] == &leaves[HOPS - 1]);
			assert(mock_barrier_children[41] == &leaves[HOPS - 2]);
			dma_fence_put(m);

			/* A NULL input beside a container is still skipped. */
			many_in[0] = NULL;
			many_in[1] = &chains[HOPS - 1];
			m = asahi_g17_merge_fences(many_in, 2);
			assert(m == &mock_barrier && mock_barrier_count == 2);
			dma_fence_put(m);
			for (k = 0; k < HOPS; ++k) {
				assert(leaves[k].refcount == 1);
				assert(chains[k].refcount == 1);
			}
			for (k = 0; k < 40; ++k)
				assert(many[k].refcount == 1);
		}

		for (i = 0; i < 10; ++i)
			assert(f[i].refcount == 1);
		assert(stub_fence.refcount == 1);
	}
	printf("sync_input C coalescing and merge tests passed\n");
	return 0;
}
'''

with tempfile.TemporaryDirectory(prefix='m4-c-sync-input-') as directory:
    directory = pathlib.Path(directory)
    (directory / 'linux').mkdir()
    for hdr in ('dma-fence.h', 'dma-fence-unwrap.h', 'slab.h', 'types.h'):
        (directory / 'linux' / hdr).write_text('/* host shim */\n')
    (directory / 'linux' / 'build_bug.h').write_text(
        '#ifndef static_assert\n#define static_assert(expr, msg) _Static_assert(expr, msg)\n#endif\n'
    )
    (directory / 'linux' / 'errno.h').write_text('#define ENOSPC 28\n#define EOPNOTSUPP 95\n')
    (directory / 'sync_scope.h').write_text('/* host shim */\n')
    c_unit = directory / 'test_sync_input.c'
    c_unit.write_text(c_harness)
    c_bin = directory / 'test_sync_input'
    cc = shlex.split(os.environ.get('CC', 'cc'))
    for command in [
        cc + ['-Wall', '-Wextra', '-Werror', '-I', str(directory), '-I', str(sync_input_dir),
              str(c_unit), '-o', str(c_bin)],
        [str(c_bin)],
    ]:
        result = subprocess.run(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        logs += result.stdout
        print(result.stdout, end='')
        (out / 'fence-signalling.log').write_text(logs)
        if result.returncode:
            raise SystemExit(result.returncode)

# Compile the production g17/sync_scope.c unchanged against a single-CPU dma_fence, llist,
# per-CPU and irq_work model, and run the real asahi_g17_barrier_create() callback path:
# children already signalled at registration, the last child signalled inside the
# asahi_g17_signal_fence() drain or by a foreign signaler (irq_work fallback), negative child
# status, nesting in one drain and the SCOPE_ATOMIC_BATCH hand-off. Every case checks one
# barrier completion, balanced child references and the barrier's release. The production
# g17/sync_input.c merge and collector are linked in to check that a merged barrier keeps
# reporting its leaves, and a failed leaf's error once it has dropped them.
sync_scope_c = root / 'drivers/gpu/drm/asahi/g17/sync_scope.c'
barrier_harness = r"""
#include <assert.h>
#include <limits.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef uint64_t u64;
typedef int64_t ktime_t;
#define GFP_KERNEL 0
#define GFP_KERNEL_ACCOUNT 0
#define GFP_ATOMIC 0
#define __GFP_NOWARN 0
#define __rcu
#define ENOENT 2
#define EINVAL 22
#define ENOSPC 28
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define container_of(ptr, type, member) ((type *)((char *)(ptr) - offsetof(type, member)))
#define EOPNOTSUPP 95
#define smp_rmb() do { } while (0)
#define smp_load_acquire(p) (*(p))
#define smp_store_release(p, v) (*(p) = (v))
#define READ_ONCE(x) (x)
#define WRITE_ONCE(x, v) ((x) = (v))
#define rcu_access_pointer(p) (p)
#define rcu_dereference(p) (p)
#define rcu_dereference_protected(p, c) ((void)(c), (p))
#define RCU_INIT_POINTER(p, v) ((p) = (v))
#define rcu_assign_pointer(p, v) ((p) = (v))
#define rcu_read_lock() do { } while (0)
#define rcu_read_unlock() do { } while (0)
#define lockdep_is_held(l) ((void)(l), true)
#define BUILD_BUG_ON(e) ((void)sizeof(char[1 - 2 * !!(e)]))
#define noinline_for_stack
#define struct_size(p, member, n) (sizeof(*(p)) + (size_t)(n) * sizeof((p)->member[0]))
#define kzalloc(size, flags) calloc(1, (size))
#define kzalloc_obj(x) calloc(1, sizeof(x))
#define kmalloc_array(n, size, flags) calloc((n), (size))
#define kvmalloc_array(n, size, flags) calloc((n), (size))
#define kfree(p) free(p)
#define kvfree(p) free(p)
#define cmpxchg(ptr, old, new) __sync_val_compare_and_swap((ptr), (old), (new))

/* One CPU. Tracks the preempt/irq state the production code relies on. */
static int preempt_depth, irqs_off;
#define preempt_disable() (++preempt_depth)
#define preempt_enable() (assert(preempt_depth > 0), --preempt_depth)
#define local_irq_save(f) ((f) = 0, ++irqs_off)
#define local_irq_restore(f) ((void)(f), --irqs_off)
#define DEFINE_PER_CPU(type, name) type name
#define __this_cpu_read(x) (x)
#define __this_cpu_write(x, v) ((x) = (v))

typedef struct { int counter; } atomic_t;
#define atomic_set(a, v) ((a)->counter = (v))
#define atomic_read_acquire(a) ((a)->counter)
#define atomic_dec_and_test(a) (--(a)->counter == 0)
#define atomic_xchg(a, v) __sync_lock_test_and_set(&(a)->counter, (v))

struct llist_node { struct llist_node *next; };
struct llist_head { struct llist_node *first; };
#define LLIST_HEAD_INIT(name) { NULL }
static bool llist_add(struct llist_node *node, struct llist_head *head)
{
	node->next = head->first;
	head->first = node;
	return !node->next;
}
static struct llist_node *llist_del_all(struct llist_head *head)
{
	struct llist_node *first = head->first;
	head->first = NULL;
	return first;
}
#define llist_for_each_safe(pos, n, node) \
	for ((pos) = (node); (pos) && ((n) = (pos)->next, true); (pos) = (n))

struct irq_work { void (*func)(struct irq_work *); bool queued; };
static struct irq_work *irq_queue[256];
static unsigned int irq_queued, irq_queued_total;
#define init_irq_work(w, f) ((w)->func = (f), (w)->queued = false)
static bool irq_work_queue(struct irq_work *work)
{
	assert(!work->queued);
	assert(irq_queued < ARRAY_SIZE(irq_queue));
	work->queued = true;
	irq_queue[irq_queued++] = work;
	++irq_queued_total;
	return true;
}
static void run_irq_work(void)
{
	while (irq_queued) {
		struct irq_work *work = irq_queue[0];
		memmove(irq_queue, irq_queue + 1, --irq_queued * sizeof(*irq_queue));
		work->queued = false;
		assert(!preempt_depth && !irqs_off);
		work->func(work);
	}
}

#define DMA_FENCE_FLAG_SIGNALED_BIT 0
#define test_bit(bit, addr) ((*(addr) >> (bit)) & 1)
#define spin_lock_irqsave(l, f) ((void)(l), (f) = 0)
#define spin_unlock_irqrestore(l, f) ((void)(l), (void)(f))

struct dma_fence;
struct dma_fence_cb;
typedef void (*dma_fence_func_t)(struct dma_fence *, struct dma_fence_cb *);
struct dma_fence_cb { struct dma_fence_cb *next; dma_fence_func_t func; };
struct dma_fence_ops {
	const char *(*get_driver_name)(struct dma_fence *);
	const char *(*get_timeline_name)(struct dma_fence *);
	bool (*enable_signaling)(struct dma_fence *);
	bool (*signaled)(struct dma_fence *);
	void (*release)(struct dma_fence *);
	void (*set_deadline)(struct dma_fence *, ktime_t);
};
struct dma_fence {
	const struct dma_fence_ops *ops;
	u64 context, seqno;
	unsigned long flags;
	int error;
	int refcount;
	int inline_lock;
	unsigned int signals;
	struct dma_fence_cb *callbacks;
};

struct dma_fence_chain {
	struct dma_fence base;
	struct dma_fence __rcu *prev;
	struct dma_fence *fence;
};
static struct dma_fence_chain *to_dma_fence_chain(struct dma_fence *f)
{
	(void)f;
	return NULL;
}

static u64 next_context = 1000;
static unsigned int released, deadlines;
static struct dma_fence stub = { .flags = 1, .refcount = 1 };

static u64 dma_fence_context_alloc(unsigned int n) { u64 c = next_context; next_context += n; return c; }
static void dma_fence_init64(struct dma_fence *f, const struct dma_fence_ops *ops, void *lock,
			     u64 context, u64 seqno)
{
	(void)lock;
	memset(f, 0, sizeof(*f));
	f->ops = ops;
	f->context = context;
	f->seqno = seqno;
	f->refcount = 1;
}
static struct dma_fence *dma_fence_get(struct dma_fence *f)
{
	if (f) {
		assert(f->refcount > 0);
		++f->refcount;
	}
	return f;
}
static void dma_fence_put(struct dma_fence *f)
{
	if (!f)
		return;
	assert(f->refcount > 0);
	if (--f->refcount)
		return;
	assert(f->ops && f->ops->release);
	f->ops->release(f);
}
static void dma_fence_free(struct dma_fence *f) { ++released; free(f); }
static bool dma_fence_test_signaled_flag(struct dma_fence *f) { return f->flags & 1; }
static int dma_fence_signal(struct dma_fence *f)
{
	struct dma_fence_cb *cb, *next;

	/* The production code must never signal a fence twice. */
	assert(!(f->flags & 1));
	assert(f->refcount > 0);
	f->flags |= 1;
	++f->signals;
	if (f->error == 1)
		f->error = 0;
	cb = f->callbacks;
	f->callbacks = NULL;
	for (; cb; cb = next) {
		next = cb->next;
		cb->func(f, cb);
	}
	return 0;
}
/* Main signals through signal_with_error(): set the error and signal under the lock. */
static bool dma_fence_begin_signalling(void) { return true; }
static void dma_fence_end_signalling(bool cookie) { (void)cookie; }
#define dma_fence_lock_irqsave(f, fl) ((void)(f), (fl) = 0)
#define dma_fence_unlock_irqrestore(f, fl) ((void)(f), (void)(fl))
static void dma_fence_set_error(struct dma_fence *f, int error)
{
	/* As in the kernel: only before the signal, and only a negative errno. */
	assert(!(f->flags & 1));
	assert(error < 0);
	f->error = error;
}
static int dma_fence_signal_locked(struct dma_fence *f)
{
	/* Signalling a fence that has already signalled is refused, as in the kernel. */
	if (f->flags & 1)
		return -EINVAL;
	return dma_fence_signal(f);
}
static bool dma_fence_is_signaled(struct dma_fence *f)
{
	if (f->flags & 1)
		return true;
	if (f->ops && f->ops->signaled && f->ops->signaled(f)) {
		dma_fence_signal(f);
		return true;
	}
	return false;
}
static int dma_fence_get_status(struct dma_fence *f)
{
	if (!dma_fence_is_signaled(f))
		return 0;
	return f->error < 0 ? f->error : 1;
}
static int dma_fence_add_callback(struct dma_fence *f, struct dma_fence_cb *cb, dma_fence_func_t func)
{
	if (f->flags & 1)
		return -ENOENT;
	cb->func = func;
	cb->next = f->callbacks;
	f->callbacks = cb;
	return 0;
}
static void dma_fence_set_deadline(struct dma_fence *f, ktime_t deadline) { (void)f; (void)deadline; ++deadlines; }
static struct dma_fence *dma_fence_get_stub(void) { return dma_fence_get(&stub); }
static struct dma_fence *dma_fence_unwrap_merge(struct dma_fence *f) { return dma_fence_get(f); }
static bool dma_fence_is_later(struct dma_fence *a, struct dma_fence *b) { return a->seqno > b->seqno; }

/* A timeline: each link holds a fence and the link before it, and reports no member error. */
struct chain { struct dma_fence base; struct dma_fence *prev, *fence; };
static const struct dma_fence_ops chain_ops;
static struct chain *to_chain(struct dma_fence *f)
{
	return f && f->ops == &chain_ops ? container_of(f, struct chain, base) : NULL;
}
static bool chain_signaled(struct dma_fence *f)
{
	for (; f; f = to_chain(f)->prev)
		if (!dma_fence_is_signaled(to_chain(f)->fence))
			return false;
	return true;
}
static void chain_release(struct dma_fence *f)
{
	dma_fence_put(to_chain(f)->prev);
	dma_fence_put(to_chain(f)->fence);
	free(to_chain(f));
}
static const struct dma_fence_ops chain_ops = { .signaled = chain_signaled, .release = chain_release };
/* Takes over the caller's reference on @prev. */
static struct dma_fence *chain_create(struct dma_fence *prev, struct dma_fence *fence)
{
	struct chain *c = calloc(1, sizeof(*c));

	dma_fence_init64(&c->base, &chain_ops, NULL, 900, prev ? prev->seqno + 1 : 1);
	c->prev = prev;
	c->fence = dma_fence_get(fence);
	return &c->base;
}
static bool dma_fence_is_container(struct dma_fence *f) { return to_chain(f); }
static struct dma_fence *dma_fence_chain_contained(struct dma_fence *f)
{
	return to_chain(f) ? to_chain(f)->fence : f;
}
struct dma_fence_unwrap { struct dma_fence *chain; };
static struct dma_fence *dma_fence_unwrap_first(struct dma_fence *head, struct dma_fence_unwrap *cursor)
{
	cursor->chain = dma_fence_get(head);
	return dma_fence_chain_contained(cursor->chain);
}
static struct dma_fence *dma_fence_unwrap_next(struct dma_fence_unwrap *cursor)
{
	struct dma_fence *link = cursor->chain, *prev = NULL;

	/* As dma_fence_chain_walk(): a signalled earlier link is unlinked for good. */
	while (to_chain(link)) {
		prev = to_chain(link)->prev;
		if (!prev || !dma_fence_is_signaled(to_chain(prev)->fence))
			break;
		to_chain(link)->prev = dma_fence_get(to_chain(prev)->prev);
		dma_fence_put(prev);
		prev = NULL;
	}
	cursor->chain = dma_fence_get(prev);
	dma_fence_put(link);
	return dma_fence_chain_contained(cursor->chain);
}
#define dma_fence_unwrap_for_each(fence, cursor, head) \
	for ((fence) = dma_fence_unwrap_first((head), (cursor)); (fence); \
	     (fence) = dma_fence_unwrap_next((cursor)))

#include "sync_scope.h"
#include "sync_input.h"
#include "sync_scope.c"
#include "sync_input.c"

void asahi_g17_note_compute_waiter(void) {}
void asahi_g17_unnote_compute_waiter(void) {}

/* Children are test-owned fences holding one reference of their own. */
static void child_init(struct dma_fence *c, unsigned int n)
{
	for (unsigned int i = 0; i < n; ++i) {
		memset(&c[i], 0, sizeof(c[i]));
		c[i].context = 1 + i;
		c[i].seqno = 1;
		c[i].refcount = 1;
	}
}
static void child_done(struct dma_fence *c, int error)
{
	c->error = error;
	dma_fence_signal(c);
}
static void children_balanced(struct dma_fence *c, unsigned int n)
{
	for (unsigned int i = 0; i < n; ++i) {
		assert(c[i].refcount == 1);
		assert(!c[i].callbacks);
	}
}
/* One completion, then the caller's reference is the last one and frees the barrier. */
static void finish(struct dma_fence *b, int status, struct dma_fence *c, unsigned int n)
{
	unsigned int before = released;

	assert(b->signals == 1 && (b->flags & 1));
	assert(dma_fence_get_status(b) == status);
	assert(!irq_queued && !preempt_depth && !irqs_off);
	children_balanced(c, n);
	assert(b->refcount == 1);
	dma_fence_put(b);
	assert(released == before + 1);
}

/* The collected leaves must be exactly the fences and statuses given, as fence, status pairs. */
#define expect_leaves(head, ...) do { \
	struct { struct dma_fence *fence; int status; } want[] = { __VA_ARGS__ }; \
	struct asahi_g17_fence_leaf got[16]; \
	int n_ = asahi_g17_collect_fences_coalesced((head), got, ARRAY_SIZE(got)); \
	assert(n_ == (int)ARRAY_SIZE(want)); \
	for (unsigned int i_ = 0; i_ < ARRAY_SIZE(want); ++i_) { \
		int j_; \
		for (j_ = 0; j_ < n_; ++j_) \
			if (got[j_].fence == want[i_].fence && got[j_].status == want[i_].status) \
				break; \
		assert(j_ < n_); \
	} \
	while (n_) \
		asahi_g17_put_fence(got[--n_].fence); \
} while (0)
#define expect_no_leaves(head) do { \
	struct asahi_g17_fence_leaf got[16]; \
	assert(asahi_g17_collect_fences_coalesced((head), got, ARRAY_SIZE(got)) == 0); \
} while (0)

/* A pending fence whose poll completes the whole barrier it is a child of. */
static struct dma_fence *race_failed, *race_clean;
static bool race_signaled(struct dma_fence *f)
{
	if (race_failed) {
		struct dma_fence *failed = race_failed;

		race_failed = NULL;
		asahi_g17_finish_fence(failed, -5, true);
		asahi_g17_signal_fence(race_clean);
		asahi_g17_signal_fence(f);
	}
	/* The caller's view is the one from before the race. */
	return false;
}
static const struct dma_fence_ops race_ops = { .signaled = race_signaled };

static void test_merged_leaves(void)
{
	struct dma_fence c[8], *in[8], *b, *nested, *scope, *chain, *same[129];
	struct asahi_g17_fence_leaf got[4];
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(in); ++i)
		in[i] = &c[i];

	/* Pending leaves are all there; a cleanly signalled one is no longer waited for. */
	child_init(c, 3);
	b = asahi_g17_merge_fences(in, 3);
	expect_leaves(b, { &c[0], 0 }, { &c[1], 0 }, { &c[2], 0 });
	asahi_g17_signal_fence(&c[1]);
	expect_leaves(b, { &c[0], 0 }, { &c[2], 0 });
	/* A failed leaf is reported while the others are pending ... */
	asahi_g17_finish_fence(&c[2], -5, true);
	expect_leaves(b, { &c[0], 0 }, { &c[2], -5 });
	/* ... and by the barrier once that has dropped its children. */
	asahi_g17_signal_fence(&c[0]);
	children_balanced(c, 3);
	expect_leaves(b, { b, -5 });
	finish(b, -5, c, 3);

	/* All clean and dropped: nothing left to wait for. */
	child_init(c, 2);
	b = asahi_g17_merge_fences(in, 2);
	asahi_g17_signal_fence(&c[0]);
	asahi_g17_signal_fence(&c[1]);
	expect_no_leaves(b);
	finish(b, 1, c, 2);

	/* Completed, with the completion still queued: the children are there to report. */
	child_init(c, 2);
	b = asahi_g17_merge_fences(in, 2);
	child_done(&c[0], 0);
	child_done(&c[1], -5);
	assert(irq_queued == 1 && c[1].refcount == 2);
	expect_leaves(b, { &c[1], -5 }, { b, -5 });
	run_irq_work();
	finish(b, -5, c, 2);

	/* The barrier completes and drops a failed child between two steps of the walk. */
	child_init(c, 3);
	c[0].ops = &race_ops;
	b = asahi_g17_merge_fences(in, 3);
	race_failed = &c[1];
	race_clean = &c[2];
	expect_leaves(b, { &c[0], 0 }, { b, -5 });
	assert(!race_failed);
	finish(b, -5, c, 3);

	/* Barriers inside a barrier, a scope and a timeline are walked too. */
	child_init(c, 5);
	nested = asahi_g17_merge_fences(in, 2);
	scope = asahi_g17_scope_create(NULL, &c[2], 1, false);
	asahi_g17_scope_arm(scope);
	in[0] = nested;
	in[1] = scope;
	in[2] = &c[3];
	b = asahi_g17_merge_fences(in, 3);
	chain = chain_create(chain_create(NULL, &c[4]), b);
	expect_leaves(chain, { &c[0], 0 }, { &c[1], 0 }, { &c[2], 0 }, { &c[3], 0 }, { &c[4], 0 });
	dma_fence_put(b);
	dma_fence_put(nested);
	dma_fence_put(scope);
	in[0] = &c[0];
	in[1] = &c[1];
	in[2] = &c[2];
	asahi_g17_finish_fence(&c[2], -7, true);
	for (i = 0; i < 2; ++i)
		asahi_g17_signal_fence(&c[i]);
	expect_leaves(chain, { scope, -7 }, { &c[3], 0 }, { &c[4], 0 });
	asahi_g17_signal_fence(&c[3]);
	expect_leaves(chain, { b, -7 }, { &c[4], 0 });
	asahi_g17_signal_fence(&c[4]);
	dma_fence_put(chain);
	children_balanced(c, 5);

	/* A timeline input joins by its leaves: each keeps its error and completes the barrier in
	 * the inline drain, with no irq_work. */
	child_init(c, 4);
	chain = chain_create(chain_create(chain_create(NULL, &c[0]), &c[1]), &c[2]);
	in[0] = chain;
	in[1] = &c[3];
	b = asahi_g17_merge_fences(in, 2);
	in[0] = &c[0];
	in[1] = &c[1];
	expect_leaves(b, { &c[0], 0 }, { &c[1], 0 }, { &c[2], 0 }, { &c[3], 0 });
	dma_fence_put(chain);
	i = irq_queued_total;
	asahi_g17_finish_fence(&c[0], -5, true);
	expect_leaves(b, { &c[0], -5 }, { &c[1], 0 }, { &c[2], 0 }, { &c[3], 0 });
	asahi_g17_signal_fence(&c[2]);
	asahi_g17_signal_fence(&c[3]);
	assert(!(b->flags & 1));
	asahi_g17_signal_fence(&c[1]);
	assert(irq_queued_total == i);
	expect_leaves(b, { b, -5 });
	finish(b, -5, c, 4);

	/* Too many leaves or nested fences is an error that keeps no reference. */
	child_init(c, 5);
	b = asahi_g17_merge_fences(in, 5);
	assert(asahi_g17_collect_fences_coalesced(b, got, ARRAY_SIZE(got)) == -ENOSPC);
	for (i = 0; i < 5; ++i)
		assert(c[i].refcount == 2);
	for (i = 0; i < ARRAY_SIZE(same); ++i)
		same[i] = b;
	nested = asahi_g17_barrier_create(same, ARRAY_SIZE(same));
	i = b->refcount;
	assert(asahi_g17_collect_fences_coalesced(nested, got, ARRAY_SIZE(got)) == -ENOSPC);
	assert(b->refcount == (int)i && nested->refcount == 1 + (int)ARRAY_SIZE(same));
	for (i = 0; i < 5; ++i)
		asahi_g17_signal_fence(&c[i]);
	finish(nested, 1, c, 5);
	finish(b, 1, c, 5);

	printf("sync_input merged-barrier leaf tests passed\n");
}

int main(void)
{
	struct dma_fence c[8], *in[8];
	struct dma_fence *b, *b2, *many[70];
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(in); ++i)
		in[i] = &c[i];

	/* 0 and 1 inputs never allocate. */
	assert(asahi_g17_barrier_create(in, 0) == &stub && stub.refcount == 2);
	dma_fence_put(&stub);
	child_init(c, 1);
	assert(asahi_g17_barrier_create(in, 1) == &c[0] && c[0].refcount == 2);
	dma_fence_put(&c[0]);

	/* All children already signalled at registration: signalled on return, no irq_work. */
	child_init(c, 3);
	for (i = 0; i < 3; ++i)
		child_done(&c[i], 0);
	b = asahi_g17_barrier_create(in, 3);
	assert(b && irq_queued_total == 0);
	finish(b, 1, c, 3);

	/* One child already signalled at registration, the last one in the inline drain. */
	child_init(c, 3);
	child_done(&c[1], 0);
	b = asahi_g17_barrier_create(in, 3);
	assert(!(b->flags & 1) && c[0].refcount == 2 && c[1].refcount == 2);
	asahi_g17_signal_fence(&c[0]);
	assert(!(b->flags & 1));
	asahi_g17_signal_fence(&c[2]);
	assert(irq_queued_total == 0);
	finish(b, 1, c, 3);

	/* The last child signalled by a foreign signaler: completion moves to irq_work. */
	child_init(c, 4);
	b = asahi_g17_barrier_create(in, 4);
	for (i = 0; i < 3; ++i)
		asahi_g17_signal_fence(&c[i]);
	child_done(&c[3], 0);
	assert(!(b->flags & 1) && irq_queued == 1 && irq_queued_total == 1);
	run_irq_work();
	finish(b, 1, c, 4);

	/* The caller may drop its reference before the barrier completes. */
	child_init(c, 2);
	b = asahi_g17_barrier_create(in, 2);
	i = released;
	dma_fence_put(b);
	assert(released == i);
	asahi_g17_signal_fence(&c[0]);
	child_done(&c[1], 0);
	run_irq_work();
	assert(released == i + 1);
	children_balanced(c, 2);

	/* A negative child status reaches the barrier: signalled in the drain ... */
	child_init(c, 3);
	b = asahi_g17_barrier_create(in, 3);
	c[0].error = -5;
	asahi_g17_signal_fence(&c[0]);
	asahi_g17_signal_fence(&c[1]);
	asahi_g17_signal_fence(&c[2]);
	finish(b, -5, c, 3);
	/* ... already signalled at registration ... */
	child_init(c, 2);
	child_done(&c[1], -125);
	b = asahi_g17_barrier_create(in, 2);
	asahi_g17_signal_fence(&c[0]);
	finish(b, -125, c, 2);
	/* ... and from a foreign signaler. */
	child_init(c, 2);
	b = asahi_g17_barrier_create(in, 2);
	asahi_g17_signal_fence(&c[0]);
	child_done(&c[1], -5);
	run_irq_work();
	finish(b, -5, c, 2);

	/* A barrier waiting on a barrier completes in the same drain pass. */
	child_init(c, 4);
	b = asahi_g17_barrier_create(in, 3);
	in[3] = b;
	in[4] = &c[3];
	b2 = asahi_g17_barrier_create(in + 3, 2);
	in[3] = &c[3];
	in[4] = &c[4];
	asahi_g17_signal_fence(&c[3]);
	asahi_g17_signal_fence(&c[0]);
	asahi_g17_signal_fence(&c[1]);
	i = irq_queued_total;
	asahi_g17_signal_fence(&c[2]);
	assert(irq_queued_total == i && (b2->flags & 1) && b2->signals == 1);
	assert(b->refcount == 1);
	finish(b2, 1, c + 3, 1);
	finish(b, 1, c, 3);

	/* More ready barriers than SCOPE_ATOMIC_BATCH: the rest finish through irq_work. */
	child_init(c, 2);
	for (i = 0; i < ARRAY_SIZE(many); ++i)
		assert((many[i] = asahi_g17_barrier_create(in, 2)));
	asahi_g17_signal_fence(&c[1]);
	i = irq_queued_total;
	asahi_g17_signal_fence(&c[0]);
	assert(irq_queued_total - i == ARRAY_SIZE(many) - SCOPE_ATOMIC_BATCH);
	run_irq_work();
	for (i = 0; i < ARRAY_SIZE(many); ++i)
		finish(many[i], 1, c, 2);

	printf("sync_scope barrier callback/refcount tests passed\n");
	test_merged_leaves();
	return 0;
}
"""

with tempfile.TemporaryDirectory(prefix='m4-c-sync-scope-') as directory:
    directory = pathlib.Path(directory)
    (directory / 'linux').mkdir()
    for hdr in ('build_bug.h', 'dma-fence.h', 'dma-fence-chain.h', 'dma-fence-unwrap.h', 'irq_work.h',
                'errno.h', 'irqflags.h', 'llist.h', 'overflow.h', 'percpu.h', 'preempt.h', 'slab.h',
                'types.h'):
        (directory / 'linux' / hdr).write_text('/* host shim */\n')
    c_unit = directory / 'test_sync_scope.c'
    c_unit.write_text(barrier_harness)
    c_bin = directory / 'test_sync_scope'
    cc = shlex.split(os.environ.get('CC', 'cc'))
    for command in [
        cc + ['-Wall', '-Wextra', '-Werror', '-Wno-unused-parameter', '-Wno-unused-function',
              '-fsanitize=address,undefined', '-I', str(directory),
              '-I', str(sync_scope_c.parent), str(c_unit), '-o', str(c_bin)],
        [str(c_bin)],
    ]:
        result = subprocess.run(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        logs += result.stdout
        print(result.stdout, end='')
        (out / 'fence-signalling.log').write_text(logs)
        if result.returncode:
            raise SystemExit(result.returncode)

(out / 'fence-signalling.json').write_text(json.dumps({
    'passed': True, 'tests': 16, 'negative_compile_checks': 1, 'cpu_only': True,
    'scope': 'Production RAII annotation compiled in both CONFIG_LOCKDEP variants, g16 Timeline::complete() off-pending FIFO batch signalling, FwWaits per-queue coalescing, g17/sync_input.c chain coalescing, the g17/sync_scope.c dependency barrier callback/refcount path, and the leaves and errors g17/sync_input.c collects from a merged barrier.',
    'source_sha256': sha(production),
    'timeline_source_sha256': sha(fence_source_path),
    'sync_input_source_sha256': sha(sync_input_c),
    'sync_scope_source_sha256': sha(sync_scope_c),
}, indent=2) + '\n')
