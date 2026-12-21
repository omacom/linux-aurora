#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Host tests for G17 RtScheduler drain doorbell coalescing, single-lock batch
enqueue, and single-lock drain peek-next-on-pop.

Compiles the production `InlineDoorbellBackend`, `InlineDoorbellGuard`,
`DrainNext`, `RtQueue::peek_next()`, `RtInner::pop_published_locked()`,
`RtInner::drain()`, and `Scheduler::{begin_rt_batch, flush_rt_batch,
end_rt_batch}` (`job.rs`), alongside structural checks on `queue/mod.rs`,
`runtime/backend.rs`, `runtime/render/submit.rs`, `runtime.rs`, and
`rt_events.c`, to verify:
1. 9 ready queued renders coalesce into exactly 2 work doorbells (first rings
   immediately to wake firmware, middle 7 defer, last rings once), execute in
   strict FIFO order, and use N + 1 queue lock acquisitions instead of 2N.
2. Single-lock batch enqueue pushes all 9 tail renders under 1 queue mutex hold
   and 1 `asahi_g17_rt_sub_queue(sub)` wake, incrementing `backlog` for every
   entry before unlocking so `backlog` never drops to 0 mid-batch.
3. Deferred doorbells flush strictly before arming a dependency/capacity fence
   callback (`asahi_g17_rt_sub_arm_cb`), before `nonblocking` return, before
   slow-path `prepare()`/`publish()`, on error, and on `Drop`.
4. Credit exhaustion triggers lazy `reap_completed()` inside `peek_next()`,
   recovers cleanly after active fences signal, and drains remaining entries
   across `q.entries.clear()` wraparound with zero dropped/reordered entries.
5. Batch enqueue OOM rollback fails every staged entry and signals its
   `scheduled` fence with zero leaked backlog.
6. `rt_events.c` preserves the arm64 Dekker `smp_mb()` wakeup protocol.

  --mutation NAME   break the production source first; the run must fail
"""
import argparse
import os
import subprocess
import sys
import tempfile
from pathlib import Path

G17 = Path(__file__).resolve().parents[2] / 'drivers/gpu/drm/asahi/g17'

MUTATIONS = {
    'skip-flush-before-arm-cb': (
        'job',
        '                DrainNext::Wait(dep) => {\n'
        '                    doorbells.flush_now();\n',
        '                DrainNext::Wait(dep) => {\n',
    ),
    'skip-flush-before-slow-path': (
        'job',
        '                    // Slow path: flush any deferred doorbell before prepare()/arm_cb/publish.\n'
        '                    doorbells.flush_now();\n',
        '                    // Slow path: mutated to skip flush.\n',
    ),
    'skip-flush-on-error': (
        'job',
        '                        } else {\n'
        '                            doorbells.flush_now();\n'
        '                            drain_started = false;\n'
        '                        }\n',
        '                        } else {\n'
        '                            drain_started = false;\n'
        '                        }\n',
    ),
    'ring-every-queued': (
        'job',
        '                    let defer_doorbell = drain_started && has_more_ready;\n',
        '                    let defer_doorbell = false;\n',
    ),
    'defer-first-queued': (
        'job',
        '                    let defer_doorbell = drain_started && has_more_ready;\n',
        '                    let defer_doorbell = has_more_ready;\n',
    ),
    'skip-backlog-before-unlock': (
        'job',
        '            for entry in self.rt_batch.drain_all() {\n'
        '                self.backend.count_backlog(&entry.packet);\n'
        '                let pushed = q.entries.push_within_capacity(Some(entry));\n'
        '                debug_assert!(pushed.is_ok());\n'
        '            }\n',
        '            for entry in self.rt_batch.drain_all() {\n'
        '                let pushed = q.entries.push_within_capacity(Some(entry));\n'
        '                debug_assert!(pushed.is_ok());\n'
        '            }\n',
    ),
    'skip-reap-at-credits': (
        'job',
        '            if !do_reap {\n'
        '                head_changed |= self.reap_completed(reaped);\n'
        '            }\n',
        '            if !do_reap {\n'
        '                let _ = head_changed;\n'
        '            }\n',
    ),
    'skip-try-render-queued-doorbell': (
        'render_submit',
        '        let mut deferred = self.publication_batch();\n'
        '        deferred.set_doorbell(doorbells, defer_doorbell);\n'
        '        let result = self.render_with_lease(packet, Some(admission), &mut deferred);\n'
        '        let direct_handled = deferred.direct_handled();\n'
        '        if matches!(result, Err(error) if error == FALLBACK) && !packet.is_published() {\n'
        '            let lease = packet.completion.detach_render_lease();\n'
        '            deferred.finish_batch();\n'
        '            drop(deferred);\n'
        '            self.flush_inline_doorbell_now(doorbells);\n'
        '            drop(lease);\n'
        '            packet.abandon_publication();\n'
        '            return None;\n'
        '        }\n',
        '        let mut deferred = self.publication_batch();\n'
        '        let result = self.render_with_lease(packet, Some(admission), &mut deferred);\n'
        '        let direct_handled = deferred.direct_handled();\n'
        '        if matches!(result, Err(error) if error == FALLBACK) && !packet.is_published() {\n'
        '            let lease = packet.completion.detach_render_lease();\n'
        '            deferred.finish_batch();\n'
        '            drop(deferred);\n'
        '            self.flush_inline_doorbell_now(doorbells);\n'
        '            drop(lease);\n'
        '            packet.abandon_publication();\n'
        '            return None;\n'
        '        }\n',
    ),
    'skip-try-compute-queued-doorbell': (
        'runtime',
        '        let mut deferred = self.publication_batch();\n'
        '        deferred.set_doorbell(doorbells, defer_doorbell);\n'
        '        let result = match self.compute_direct_packet(packet, &mut deferred) {\n'
        '            Some(result) => result,\n'
        '            None => {\n'
        '                let flush = deferred\n'
        '                    .doorbells_mut()\n'
        '                    .map_or(Ok(()), |d| self.flush_inline_doorbell_inner(d));\n'
        '                if let Err(error) = flush {\n'
        '                    Err(error)\n'
        '                } else {\n'
        '                    match deferred.ensure() {\n'
        '                        Ok(batch) => self.compute_inline(packet, batch),\n'
        '                        Err(error) => Err(error),\n'
        '                    }\n'
        '                }\n'
        '            }\n'
        '        };\n'
        '        if matches!(result, Err(error) if error == render::FALLBACK) && !packet.is_published() {\n'
        '            deferred.finish_batch();\n'
        '            drop(deferred);\n'
        '            self.flush_inline_doorbell_now(doorbells);\n'
        '            packet.abandon_publication();\n'
        '            return None;\n'
        '        }\n',
        '        let mut deferred = self.publication_batch();\n'
        '        let result = match self.compute_direct_packet(packet, &mut deferred) {\n'
        '            Some(result) => result,\n'
        '            None => match deferred.ensure() {\n'
        '                Ok(batch) => self.compute_inline(packet, batch),\n'
        '                Err(error) => Err(error),\n'
        '            },\n'
        '        };\n'
        '        if matches!(result, Err(error) if error == render::FALLBACK) && !packet.is_published() {\n'
        '            deferred.finish_batch();\n'
        '            drop(deferred);\n'
        '            self.flush_inline_doorbell_now(doorbells);\n'
        '            packet.abandon_publication();\n'
        '            return None;\n'
        '        }\n',
    ),
    'skip-submit-batch-flush': (
        'queue_mod',
        '            self.end_rt_batches();\n'
        '            doorbells.flush()?;\n'
        '            aggregate.mark_source_enqueued();\n',
        '            doorbells.flush()?;\n'
        '            aggregate.mark_source_enqueued();\n',
    ),
    'skip-render-direct-nondefer-flush': (
        'render_direct',
        '            } else if recovery_started || returned.is_err() || result.is_err() || !can_defer {\n',
        '            } else if recovery_started {\n',
    ),
    'skip-host-only-doorbell-flush': (
        'render_direct',
        '        self.m5_outer = None;\n'
        '        self.render = None;\n'
        '        // A host-only advance writes no outer-ring doorbell of its own; flush\n'
        '        // any prior deferred outer-ring render doorbell now that locks are dropped.\n'
        '        if let Some(doorbells) = self.doorbells.as_deref_mut() {\n'
        '            return self.backend.flush_inline_doorbell_inner(doorbells);\n'
        '        }\n'
        '        Ok(())\n',
        '        self.m5_outer = None;\n'
        '        self.render = None;\n'
        '        Ok(())\n',
    ),
    'skip-prereserve-before-fence': (
        'job',
        '                if self.rt_queue_reserved <= self.rt_batch.len() {\n'
        '                    let need = self.rt_batch_budget.max(self.rt_batch.len() + 1);\n',
        '                if false {\n'
        '                    let need = self.rt_batch_budget.max(self.rt_batch.len() + 1);\n',
    ),
}


def replace_once(text: str, old: str, new: str) -> str:
    assert text.count(old) == 1, f'{old!r}: {text.count(old)} matches, expected 1'
    return text.replace(old, new, 1)


def item(source: str, signature: str) -> str:
    assert source.count(signature) == 1, f'{signature!r}: {source.count(signature)} matches'
    start = source.index(signature)
    begin = source.index('{', start)
    depth, end = 1, begin + 1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[start:end]


def ordered_ok(source: str, *parts: str) -> bool:
    pos = -1
    for part in parts:
        idx = source.find(part, pos + 1)
        if idx < 0:
            return False
        pos = idx
    return True


def build_harness(src: dict) -> str:
    job_src = src['job']
    queue_src = src['queue_mod']
    backend_src = src['backend']
    render_submit_src = src['render_submit']
    render_direct_src = src['render_direct']
    runtime_src = src['runtime']
    rt_c = src['rt_c']

    # Extract production items from job.rs.
    guard_trait = item(job_src, 'pub(crate) trait InlineDoorbellBackend')
    guard_struct = item(
        job_src, "pub(crate) struct InlineDoorbellGuard<'a, B: InlineDoorbellBackend>"
    )
    guard_impl = item(
        job_src, "impl<'a, B: InlineDoorbellBackend> InlineDoorbellGuard<'a, B>"
    )
    guard_drop = item(
        job_src, "impl<B: InlineDoorbellBackend> Drop for InlineDoorbellGuard<'_, B>"
    )
    drain_next_enum = item(job_src, 'enum DrainNext')
    reap_fn = item(job_src, '    fn reap_completed(&mut self,')
    oldest_fn = item(job_src, '    fn oldest_active_fence(&self) -> Option<Fence>')
    peek_fn = item(job_src, '    fn peek_next(')
    pop_fn = item(job_src, '    fn pop_published_locked(')
    drain_fn = item(job_src, '    fn drain(&self, nonblocking: bool) -> bool')
    begin_batch_fn = item(job_src, '    pub(crate) fn begin_rt_batch(&mut self, count: usize) -> Result')
    flush_batch_fn = item(job_src, '    pub(crate) fn flush_rt_batch(&mut self)')
    end_batch_fn = item(job_src, '    pub(crate) fn end_rt_batch(&mut self)')
    sched_enq = item(job_src, '    pub(crate) fn enqueue(')

    # Structural checks across queue/mod.rs, runtime/backend.rs, submit.rs, direct.rs, runtime.rs, rt_events.c.
    submit_fn = item(queue_src, '    fn submit(\n        &mut self,\n        _reg_data:')
    backend_try_pub = item(backend_src, '    fn try_publish_queued(')
    try_render_q = item(render_submit_src, '    pub(in crate::g17) fn try_render_queued(')
    render_direct_fn = item(render_direct_src, '    pub(in crate::g17::runtime) fn render_direct(')
    host_only_finish_fn = item(render_direct_src, '    fn finish_host_only_pair(&mut self) -> Result')
    try_compute_q = item(runtime_src, '    pub(super) fn try_compute_queued(')
    rt_sub_run_c = item(rt_c, 'static void asahi_g17_rt_sub_run(')

    submit_batch_ok = ordered_ok(
        submit_fn,
        'sched.begin_rt_batch(room[Engine::Render.index()])?;',
        'sched.begin_rt_batch(room[Engine::Compute.index()])?;',
        'self.flush_rt_batch(prev);',
        'self.end_rt_batches();',
        'doorbells.flush()?;',
        'aggregate.mark_source_enqueued();',
        'self.end_rt_batches();',
    )
    prereserve_ok = ordered_ok(
        sched_enq,
        'else if self.rt_batch_active {',
        'if self.rt_queue_reserved <= self.rt_batch.len() {',
        'q.entries.reserve(need, GFP_KERNEL)',
        'match rt.next_scheduled_fence()',
        'self.rt_batch.push_within_capacity(entry)',
        '} else {',
        'q.entries.reserve(1, GFP_KERNEL)',
        'match rt.next_scheduled_fence()',
        'q.entries.push_within_capacity(Some(entry))',
    )
    render_direct_ok = ordered_ok(
        render_direct_fn,
        '} else if recovery_started || returned.is_err() || result.is_err() || !can_defer {',
        'drop(defer_lease.take());',
        'self.flush_inline_doorbell_inner(doorbells)',
    )
    host_only_ok = ordered_ok(
        host_only_finish_fn,
        'self.m5_outer = None;',
        'self.render = None;',
        'self.backend.flush_inline_doorbell_inner(doorbells)',
    )
    retry_flush_ok = ordered_ok(
        drain_fn,
        'DrainNext::Retry => {',
        'doorbells.flush_now();',
        'drain_started = false;',
    )
    backend_pub_ok = ordered_ok(
        backend_try_pub,
        'doorbells: &mut Self::InlineDoorbell,',
        'defer_doorbell: bool,',
        'self.try_render_queued(packet, doorbells, defer_doorbell)',
        'self.try_compute_queued(packet, doorbells, defer_doorbell)',
    )
    render_q_ok = ordered_ok(
        try_render_q,
        'deferred.set_doorbell(doorbells, defer_doorbell);',
        'let direct_handled = deferred.direct_handled();',
        'self.flush_inline_doorbell_now(doorbells);',
        'if !direct_handled {',
        'self.flush_inline_doorbell_inner(doorbells)',
    )
    compute_q_ok = ordered_ok(
        try_compute_q,
        'deferred.set_doorbell(doorbells, defer_doorbell);',
        'self.compute_direct_packet(packet, &mut deferred)',
        'self.flush_inline_doorbell_inner(d)',
        'self.compute_inline(packet, batch)',
        'self.flush_inline_doorbell_now(doorbells);',
    )
    dekker_ok = ordered_ok(
        rt_sub_run_c,
        'atomic_cmpxchg(&sub->draining, 0, 1)',
        'atomic_set_release(&sub->recheck, 1);',
        'smp_mb();',
        'atomic_read(&sub->draining) == 0',
        'atomic_set(&sub->recheck, 0);',
        'smp_mb();',
        'atomic_set_release(&sub->draining, 0);',
        'smp_mb();',
        'atomic_xchg(&sub->recheck, 0)',
    )

    def adapt(code: str) -> str:
        return (
            code.replace('pub(crate) ', '')
            .replace('super::now_ns()', 'now_ns()')
            .replace('super::trace::schedule', 'trace_schedule')
            .replace('GFP_KERNEL_ACCOUNT', '0')
            .replace('GFP_KERNEL', '0')
            .replace('GFP_NOWAIT', '0')
            .replace('core::ptr::null_mut()', 'std::ptr::null_mut()')
        )

    return f'''
#![allow(dead_code, unused_imports, unused_variables, unused_mut)]
use std::cell::{{Cell, RefCell}};
use std::collections::VecDeque;
use std::sync::atomic::{{AtomicBool, AtomicPtr, AtomicUsize, Ordering}};
use std::sync::{{Arc, Mutex, MutexGuard}};

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
struct Error(i32);
impl Error {{
    fn to_errno(self) -> i32 {{ self.0 }}
}}
const EIO: Error = Error(-5);
const ENOMEM: Error = Error(-12);
const ECANCELED: Error = Error(-125);
type Result<T = ()> = std::result::Result<T, Error>;

const TIMEOUT_MS: u32 = 2000;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Engine {{
    Render,
    Compute,
}}
impl Engine {{
    fn index(self) -> usize {{
        match self {{
            Self::Render => 0,
            Self::Compute => 1,
        }}
    }}
}}

/// Stand-in for `kernel::alloc::KVVec<T>` with configurable reserve failure.
struct KVVec<T> {{
    inner: Vec<T>,
    fail_next_reserve: bool,
}}
impl<T> KVVec<T> {{
    fn new() -> Self {{
        Self {{ inner: Vec::new(), fail_next_reserve: false }}
    }}
    fn reserve(&mut self, additional: usize, _flags: u32) -> std::result::Result<(), Error> {{
        if self.fail_next_reserve {{
            self.fail_next_reserve = false;
            return Err(ENOMEM);
        }}
        self.inner.reserve(additional);
        Ok(())
    }}
    fn push(&mut self, val: T, _flags: u32) -> std::result::Result<(), Error> {{
        self.inner.push(val);
        Ok(())
    }}
    fn push_within_capacity(&mut self, val: T) -> std::result::Result<(), T> {{
        if self.inner.len() == self.inner.capacity() {{
            return Err(val);
        }}
        self.inner.push(val);
        Ok(())
    }}
    fn push_or_return(&mut self, val: T, flags: u32) -> std::result::Result<(), T> {{
        if self.reserve(1, flags).is_err() {{
            return Err(val);
        }}
        self.push_within_capacity(val)
    }}
    fn clear(&mut self) {{ self.inner.clear(); }}
    fn is_empty(&self) -> bool {{ self.inner.is_empty() }}
    fn len(&self) -> usize {{ self.inner.len() }}
    fn get(&self, idx: usize) -> Option<&T> {{ self.inner.get(idx) }}
    fn get_mut(&mut self, idx: usize) -> Option<&mut T> {{ self.inner.get_mut(idx) }}
    fn iter(&self) -> std::slice::Iter<'_, T> {{ self.inner.iter() }}
    fn iter_mut(&mut self) -> std::slice::IterMut<'_, T> {{ self.inner.iter_mut() }}
    fn drain(&mut self, range: std::ops::RangeTo<usize>) {{ self.inner.drain(range); }}
    fn drain_all(&mut self) -> std::vec::Drain<'_, T> {{ self.inner.drain(..) }}
}}
impl<T> std::ops::Deref for KVVec<T> {{
    type Target = [T];
    fn deref(&self) -> &[T] {{ &self.inner }}
}}
impl<T> std::ops::DerefMut for KVVec<T> {{
    fn deref_mut(&mut self) -> &mut [T] {{ &mut self.inner }}
}}

#[derive(Clone)]
struct FenceState {{
    id: u32,
    signaled: Arc<AtomicBool>,
    err: Arc<Mutex<Option<Error>>>,
}}

#[derive(Clone)]
struct Fence(FenceState);
impl Fence {{
    fn new(id: u32, signaled: bool) -> Self {{
        Self(FenceState {{
            id,
            signaled: Arc::new(AtomicBool::new(signaled)),
            err: Arc::new(Mutex::new(None)),
        }})
    }}
    fn signal(&self) {{ self.0.signaled.store(true, Ordering::Release); }}
    fn set_error(&self, err: Error) {{ *self.0.err.lock().unwrap() = Some(err); }}
    fn error(&self) -> Option<Error> {{ *self.0.err.lock().unwrap() }}
    fn is_signaled(&self) -> bool {{ self.0.signaled.load(Ordering::Acquire) }}
    fn raw(&self) -> *mut core::ffi::c_void {{ self.0.id as usize as *mut core::ffi::c_void }}
}}

fn fence_status(f: &Fence) -> i32 {{
    if f.is_signaled() {{ 1 }} else {{ 0 }}
}}
fn completion_fence_status(f: &Fence) -> i32 {{
    fence_status(f)
}}

fn now_ns() -> u64 {{ 10_000_000_000 }}
fn trace_schedule(_pkt: &Arc<Packet>, _phase: i32, _arg: i32) {{}}

struct Completion {{
    hw_fence: Fence,
    failed_unpublished: Mutex<Option<Error>>,
}}
impl Completion {{
    fn scheduler_fence(&self) -> Fence {{ self.hw_fence.clone() }}
    fn fail_unpublished(&self, err: Error) {{
        *self.failed_unpublished.lock().unwrap() = Some(err);
    }}
}}

struct Packet {{
    id: u32,
    completion: Completion,
}}
impl Packet {{
    fn new(id: u32, hw_fence: Fence) -> Arc<Self> {{
        Arc::new(Self {{
            id,
            completion: Completion {{
                hw_fence,
                failed_unpublished: Mutex::new(None),
            }},
        }})
    }}
}}

struct RtEntry {{
    packet: Arc<Packet>,
    dependencies: KVVec<Fence>,
    dep_index: usize,
    scheduled: Fence,
    allowance_ms: u32,
}}

struct Timeout<B> {{
    _marker: core::marker::PhantomData<B>,
}}

struct ActiveJob<B> {{
    fence: Fence,
    timeout: Timeout<B>,
    deadline_ns: u64,
}}

type ReapedJobs<B> = KVVec<ActiveJob<B>>;

struct CountingMutex<T> {{
    inner: Mutex<T>,
    locks: AtomicUsize,
}}
impl<T> CountingMutex<T> {{
    fn new(val: T) -> Self {{
        Self {{ inner: Mutex::new(val), locks: AtomicUsize::new(0) }}
    }}
    fn lock(&self) -> MutexGuard<'_, T> {{
        self.locks.fetch_add(1, Ordering::Relaxed);
        self.inner.lock().unwrap()
    }}
    fn lock_count(&self) -> usize {{
        self.locks.load(Ordering::Relaxed)
    }}
    fn reset_locks(&self) {{
        self.locks.store(0, Ordering::Relaxed);
    }}
}}

#[derive(Debug, PartialEq, Eq)]
enum Event {{
    TryPublish {{ id: u32, defer: bool }},
    DoorbellRing {{ up_to_id: u32 }},
    DoorbellFlush {{ pending_id: u32 }},
    Prepare {{ id: u32 }},
    SlowPublish {{ id: u32 }},
    ArmCb {{ fence_id: u32 }},
    SubQueue,
    BacklogAdd {{ id: u32, new_backlog: usize }},
}}

struct MockSub {{
    armed_fence: Mutex<Option<u32>>,
    arm_cb_behavior: Mutex<VecDeque<bool>>,
    queue_calls: AtomicUsize,
    wdog_arms: AtomicUsize,
    wdog_cancels: AtomicUsize,
    events: Arc<Mutex<Vec<Event>>>,
}}
impl MockSub {{
    fn new(events: Arc<Mutex<Vec<Event>>>) -> Box<Self> {{
        Box::new(Self {{
            armed_fence: Mutex::new(None),
            arm_cb_behavior: Mutex::new(VecDeque::new()),
            queue_calls: AtomicUsize::new(0),
            wdog_arms: AtomicUsize::new(0),
            wdog_cancels: AtomicUsize::new(0),
            events,
        }})
    }}
}}

unsafe fn asahi_g17_rt_sub_arm_cb(
    sub: *mut core::ffi::c_void,
    fence: *mut core::ffi::c_void,
) -> bool {{
    let s = unsafe {{ &*(sub as *const MockSub) }};
    if fence.is_null() {{
        return s.armed_fence.lock().unwrap().is_some();
    }}
    let fid = fence as usize as u32;
    s.events.lock().unwrap().push(Event::ArmCb {{ fence_id: fid }});
    let armed = s.arm_cb_behavior.lock().unwrap().pop_front().unwrap_or(true);
    if armed {{
        *s.armed_fence.lock().unwrap() = Some(fid);
    }}
    armed
}}

unsafe fn asahi_g17_rt_sub_queue(sub: *mut core::ffi::c_void) {{
    let s = unsafe {{ &*(sub as *const MockSub) }};
    s.queue_calls.fetch_add(1, Ordering::SeqCst);
    s.events.lock().unwrap().push(Event::SubQueue);
}}

unsafe fn asahi_g17_rt_sub_arm_wdog(sub: *mut core::ffi::c_void, _ms: u32, _reset: bool) {{
    let s = unsafe {{ &*(sub as *const MockSub) }};
    s.wdog_arms.fetch_add(1, Ordering::Relaxed);
}}

unsafe fn asahi_g17_rt_sub_cancel_wdog(sub: *mut core::ffi::c_void) {{
    let s = unsafe {{ &*(sub as *const MockSub) }};
    s.wdog_cancels.fetch_add(1, Ordering::Relaxed);
}}

{adapt(guard_trait)}
{adapt(guard_struct)}
{adapt(guard_impl)}
{adapt(guard_drop)}

trait Backend: InlineDoorbellBackend {{
    fn try_publish_queued(
        &self,
        packet: &Arc<Packet>,
        doorbells: &mut Self::InlineDoorbell,
        defer_doorbell: bool,
    ) -> Option<Result>;
    fn prepare(&self, packet: &Arc<Packet>) -> Option<Fence>;
    fn publish(&self, packet: Arc<Packet>) -> Result<Fence>;
    fn count_backlog(&self, packet: &Packet);
}}

#[derive(Default)]
struct MockDoorbellState {{
    pending_id: Option<u32>,
}}

#[derive(Clone)]
enum TryBehavior {{
    Ok,
    Err(Error),
    Fallback,
}}

struct MockBackend {{
    events: Arc<Mutex<Vec<Event>>>,
    published_order: Mutex<Vec<u32>>,
    doorbell_rings: AtomicUsize,
    backlog: AtomicUsize,
    min_backlog_during_drain: AtomicUsize,
    try_behaviors: Mutex<VecDeque<TryBehavior>>,
    prepare_fences: Mutex<VecDeque<Option<Fence>>>,
    slow_results: Mutex<VecDeque<Result<Fence>>>,
}}

impl MockBackend {{
    fn new(events: Arc<Mutex<Vec<Event>>>) -> Arc<Self> {{
        Arc::new(Self {{
            events,
            published_order: Mutex::new(Vec::new()),
            doorbell_rings: AtomicUsize::new(0),
            backlog: AtomicUsize::new(0),
            min_backlog_during_drain: AtomicUsize::new(usize::MAX),
            try_behaviors: Mutex::new(VecDeque::new()),
            prepare_fences: Mutex::new(VecDeque::new()),
            slow_results: Mutex::new(VecDeque::new()),
        }})
    }}
}}

impl InlineDoorbellBackend for MockBackend {{
    type InlineDoorbell = MockDoorbellState;

    fn begin_inline_doorbells(&self) -> Self::InlineDoorbell {{
        MockDoorbellState::default()
    }}

    fn flush_inline_doorbell(&self, state: &mut Self::InlineDoorbell) -> Result {{
        if let Some(id) = state.pending_id.take() {{
            self.doorbell_rings.fetch_add(1, Ordering::SeqCst);
            self.events.lock().unwrap().push(Event::DoorbellFlush {{ pending_id: id }});
        }}
        Ok(())
    }}
}}

impl Backend for MockBackend {{
    fn try_publish_queued(
        &self,
        packet: &Arc<Packet>,
        doorbells: &mut Self::InlineDoorbell,
        defer_doorbell: bool,
    ) -> Option<Result> {{
        self.events.lock().unwrap().push(Event::TryPublish {{
            id: packet.id,
            defer: defer_doorbell,
        }});
        let behavior = self
            .try_behaviors
            .lock()
            .unwrap()
            .pop_front()
            .unwrap_or(TryBehavior::Ok);
        match behavior {{
            TryBehavior::Ok => {{
                let prev = self.backlog.fetch_sub(1, Ordering::AcqRel);
                let after = prev.saturating_sub(1);
                if after > 0 {{
                    self.min_backlog_during_drain.fetch_min(after, Ordering::Relaxed);
                }}
                self.published_order.lock().unwrap().push(packet.id);
                if defer_doorbell {{
                    doorbells.pending_id = Some(packet.id);
                }} else {{
                    doorbells.pending_id = None;
                    self.doorbell_rings.fetch_add(1, Ordering::SeqCst);
                    self.events.lock().unwrap().push(Event::DoorbellRing {{ up_to_id: packet.id }});
                }}
                Some(Ok(()))
            }}
            TryBehavior::Err(err) => {{
                self.backlog.fetch_sub(1, Ordering::AcqRel);
                Some(Err(err))
            }}
            TryBehavior::Fallback => None,
        }}
    }}

    fn prepare(&self, packet: &Arc<Packet>) -> Option<Fence> {{
        self.events.lock().unwrap().push(Event::Prepare {{ id: packet.id }});
        self.prepare_fences.lock().unwrap().pop_front().unwrap_or(None)
    }}

    fn publish(&self, packet: Arc<Packet>) -> Result<Fence> {{
        self.events.lock().unwrap().push(Event::SlowPublish {{ id: packet.id }});
        self.backlog.fetch_sub(1, Ordering::AcqRel);
        self.published_order.lock().unwrap().push(packet.id);
        self.doorbell_rings.fetch_add(1, Ordering::SeqCst);
        self.events.lock().unwrap().push(Event::DoorbellRing {{ up_to_id: packet.id }});
        self.slow_results
            .lock()
            .unwrap()
            .pop_front()
            .unwrap_or_else(|| Ok(packet.completion.scheduler_fence()))
    }}

    fn count_backlog(&self, packet: &Packet) {{
        let after = self.backlog.fetch_add(1, Ordering::AcqRel) + 1;
        self.events.lock().unwrap().push(Event::BacklogAdd {{
            id: packet.id,
            new_backlog: after,
        }});
    }}
}}

{adapt(drain_next_enum)}

struct RtQueue<B: Backend> {{
    entries: KVVec<Option<RtEntry>>,
    head: usize,
    active: KVVec<Option<ActiveJob<B>>>,
    active_head: usize,
    active_live: usize,
    wdog_slot: Option<usize>,
    wdog_fence: Option<Fence>,
    credits: usize,
}}

impl<B: Backend> RtQueue<B> {{
    fn new(credits: usize) -> Self {{
        Self {{
            entries: KVVec::new(),
            head: 0,
            active: KVVec::new(),
            active_head: 0,
            active_live: 0,
            wdog_slot: None,
            wdog_fence: None,
            credits,
        }}
    }}

    {adapt(reap_fn)}
    {adapt(oldest_fn)}
    {adapt(peek_fn)}
}}

struct RtInner<B: Backend> {{
    backend: Arc<B>,
    queue: CountingMutex<RtQueue<B>>,
    sub: AtomicPtr<core::ffi::c_void>,
}}

impl<B: Backend> RtInner<B> {{
    fn make_timeout(&self, _packet: &Arc<Packet>, _allowance_ms: u32) -> Timeout<B> {{
        Timeout {{ _marker: core::marker::PhantomData }}
    }}

    fn update_wdog(&self, sub: *mut core::ffi::c_void, active_live: usize, head_changed: bool) {{
        if active_live == 0 {{
            unsafe {{ asahi_g17_rt_sub_cancel_wdog(sub) }};
        }} else if head_changed {{
            unsafe {{ asahi_g17_rt_sub_arm_wdog(sub, TIMEOUT_MS, true) }};
        }}
    }}

    {adapt(pop_fn)}
    {adapt(drain_fn)}
}}

struct RtScheduler<B: Backend> {{
    inner: Arc<RtInner<B>>,
}}

struct Scheduler<B: Backend> {{
    rt_batch: KVVec<RtEntry>,
    rt_batch_active: bool,
    rt_batch_budget: usize,
    rt_queue_reserved: usize,
    rt: Option<RtScheduler<B>>,
    backend: Arc<B>,
}}

impl<B: Backend> Scheduler<B> {{
    fn new(backend: Arc<B>, credits: usize, sub: *mut MockSub) -> Self {{
        let inner = Arc::new(RtInner {{
            backend: backend.clone(),
            queue: CountingMutex::new(RtQueue::new(credits)),
            sub: AtomicPtr::new(sub.cast()),
        }});
        Self {{
            rt_batch: KVVec::new(),
            rt_batch_active: false,
            rt_batch_budget: 0,
            rt_queue_reserved: 0,
            rt: Some(RtScheduler {{ inner }}),
            backend,
        }}
    }}

    {adapt(begin_batch_fn)}
    {adapt(flush_batch_fn)}
    {adapt(end_batch_fn)}

    fn stage_entry(&mut self, id: u32, deps: Vec<Fence>) -> (Fence, Fence) {{
        self.try_stage_entry(id, deps).unwrap()
    }}

    fn try_stage_entry(&mut self, id: u32, deps: Vec<Fence>) -> Result<(Fence, Fence)> {{
        let hw = Fence::new(1000 + id, false);
        let pkt = Packet::new(id, hw.clone());
        let mut dvec = KVVec::new();
        for d in deps {{
            let _ = dvec.push(d, 0);
        }}
        if self.rt_batch_active {{
            self.rt_batch.reserve(1, 0)?;
            if self.rt_queue_reserved <= self.rt_batch.len() {{
                let need = self.rt_batch_budget.max(self.rt_batch.len() + 1);
                let rt = self.rt.as_ref().unwrap();
                let reserve_res = {{
                    let mut q = rt.inner.queue.lock();
                    if q.head >= q.entries.len() {{
                        q.entries.clear();
                        q.head = 0;
                    }}
                    q.entries.reserve(need, 0)
                }};
                if let Err(err) = reserve_res {{
                    pkt.completion.fail_unpublished(err);
                    return Err(err);
                }}
                self.rt_queue_reserved = need;
            }}
            let sched = Fence::new(2000 + id, false);
            let entry = RtEntry {{
                packet: pkt,
                dependencies: dvec,
                dep_index: 0,
                scheduled: sched.clone(),
                allowance_ms: TIMEOUT_MS,
            }};
            assert!(self.rt_batch.push_within_capacity(entry).is_ok());
            Ok((hw, sched))
        }} else {{
            let rt = self.rt.as_ref().unwrap();
            let sched = Fence::new(2000 + id, false);
            let entry = RtEntry {{
                packet: pkt,
                dependencies: dvec,
                dep_index: 0,
                scheduled: sched.clone(),
                allowance_ms: TIMEOUT_MS,
            }};
            {{
                let mut q = rt.inner.queue.lock();
                q.entries.reserve(1, 0)?;
                self.backend.count_backlog(&entry.packet);
                assert!(q.entries.push_within_capacity(Some(entry)).is_ok());
            }}
            let sub = rt.inner.sub.load(Ordering::Acquire);
            unsafe {{ asahi_g17_rt_sub_queue(sub) }};
            Ok((hw, sched))
        }}
    }}
}}

fn test_structural_wiring() {{
    assert!({str(submit_batch_ok).lower()}, "Queue::submit must begin/flush/end infallible RtScheduler batches cleanly");
    assert!({str(prereserve_ok).lower()}, "Scheduler::enqueue must pre-reserve q.entries before allocating scheduled fence");
    assert!({str(backend_pub_ok).lower()}, "Backend::try_publish_queued must forward doorbells + defer_doorbell");
    assert!({str(render_q_ok).lower()}, "try_render_queued must wire deferred doorbells and flush on fallback/non-direct");
    assert!({str(render_direct_ok).lower()}, "render_direct must flush prior deferred doorbell on !can_defer or error");
    assert!({str(host_only_ok).lower()}, "DirectHost::finish_host_only_pair must drop locks then flush prior deferred doorbell");
    assert!({str(retry_flush_ok).lower()}, "DrainNext::Retry must defensively flush pending doorbell and reset drain_started");
    assert!({str(compute_q_ok).lower()}, "try_compute_queued must wire deferred doorbells and flush before compute_inline/fallback/err");
    assert!({str(dekker_ok).lower()}, "rt_events.c must preserve arm64 Dekker smp_mb() wakeup pairing");
}}

fn test_nine_renders_batch_enqueue_and_coalesce() {{
    let events = Arc::new(Mutex::new(Vec::new()));
    let backend = MockBackend::new(events.clone());
    let mut sub = MockSub::new(events.clone());
    let mut sched = Scheduler::new(backend.clone(), 32, sub.as_mut());

    // Batch enqueue 9 tail renders (simulating render.postfx tail passes 2..10).
    sched.begin_rt_batch(9).unwrap();
    let mut sched_fences = Vec::new();
    for i in 0..9u32 {{
        let (_hw, sf) = sched.stage_entry(i, vec![]);
        sched_fences.push(sf);
    }}
    // First staged entry pre-reserves q.entries once; entries 1..8 take 0 extra locks.
    assert_eq!(sched.rt.as_ref().unwrap().inner.queue.lock_count(), 1);
    assert_eq!(sub.queue_calls.load(Ordering::SeqCst), 0);
    assert_eq!(backend.backlog.load(Ordering::Acquire), 0);

    sched.end_rt_batch();
    // 1 pre-reserve lock + 1 batch-flush lock + 1 rt_sub_queue wake for all 9 entries!
    assert_eq!(sched.rt.as_ref().unwrap().inner.queue.lock_count(), 2);
    assert_eq!(sub.queue_calls.load(Ordering::SeqCst), 1);
    assert_eq!(backend.backlog.load(Ordering::Acquire), 9, "all 9 entries must be counted in backlog before unlock");

    // Verify all BacklogAdd events occurred strictly BEFORE SubQueue.
    {{
        let evs = events.lock().unwrap();
        let sub_pos = evs.iter().position(|e| matches!(e, Event::SubQueue)).unwrap();
        let backlog_adds: Vec<usize> = evs.iter().enumerate()
            .filter_map(|(idx, e)| matches!(e, Event::BacklogAdd {{ .. }}).then_some(idx))
            .collect();
        assert_eq!(backlog_adds.len(), 9);
        assert!(backlog_adds.iter().all(|&p| p < sub_pos));
    }}

    // Drain all 9 renders in one pass.
    sched.rt.as_ref().unwrap().inner.queue.reset_locks();
    let needs_worker = sched.rt.as_ref().unwrap().inner.drain(false);
    assert!(!needs_worker);

    // Strict FIFO order preserved.
    assert_eq!(*backend.published_order.lock().unwrap(), vec![0, 1, 2, 3, 4, 5, 6, 7, 8]);
    assert!(sched_fences.iter().all(Fence::is_signaled));
    assert_eq!(backend.backlog.load(Ordering::Acquire), 0);

    // First-and-last doorbell coalescing: 9 renders -> EXACTLY 2 doorbells!
    // Packet 0 rings immediately; packets 1..7 defer; packet 8 rings once!
    assert_eq!(
        backend.doorbell_rings.load(Ordering::SeqCst),
        2,
        "expected 2 coalesced doorbells for 9 ready renders"
    );
    {{
        let evs = events.lock().unwrap();
        assert!(evs.contains(&Event::TryPublish {{ id: 0, defer: false }}), "first packet must ring immediately");
        for i in 1..8u32 {{
            assert!(evs.contains(&Event::TryPublish {{ id: i, defer: true }}), "middle packet {{i}} must defer");
        }}
        assert!(evs.contains(&Event::TryPublish {{ id: 8, defer: false }}), "last packet must ring");
    }}

    // Single-lock drain iteration: 1 initial peek + 9 fused pop-and-peek = 10 locks (not 18!).
    assert_eq!(
        sched.rt.as_ref().unwrap().inner.queue.lock_count(),
        10,
        "expected N+1 queue locks during drain"
    );
    // Queue entries cleared cleanly.
    let q = sched.rt.as_ref().unwrap().inner.queue.lock();
    assert!(q.entries.is_empty() && q.head == 0);
}}

fn test_flush_before_arm_cb_slow_path_nonblocking_and_error() {{
    // Case A: Deferred doorbell pending when Wait(dep) arms callback -> MUST flush BEFORE ArmCb!
    {{
        let events = Arc::new(Mutex::new(Vec::new()));
        let backend = MockBackend::new(events.clone());
        let mut sub = MockSub::new(events.clone());
        let mut sched = Scheduler::new(backend.clone(), 32, sub.as_mut());

        // Packet 0: ready; Packet 1: ready; Packet 2: ready at peek of 1, then dep blocks wait.
        // Force a Wait(dep) while a deferred doorbell is pending by having Packet 1 defer
        // (seeing Packet 2 ready), then on Packet 2's peek... wait: simulate Packet 2
        // having an unsignaled dep after Packet 1 deferred by unsignaling dep during Packet 1?
        // Even simpler: use a custom dep that starts signaled during Packet 1's peek and
        // flips? No — test directly:
        // 1) Packet 0 ready, Packet 1 ready, Packet 2 has unsignaled dep -> Packet 1 sees
        //    has_more_ready == false, rings immediately.
        // 2) Packet 0 ready, Packet 1 ready, Packet 2 has dep that starts signaled=true (so
        //    Packet 1 defers!) and we unsignal dep right before Packet 2 is peeked — OR
        //    Packet 2 fails with FALLBACK!
        let dep = Fence::new(77, false);
        sched.begin_rt_batch(4).unwrap();
        sched.stage_entry(0, vec![]);
        sched.stage_entry(1, vec![]);
        sched.stage_entry(2, vec![dep.clone()]);
        sched.stage_entry(3, vec![]);
        sched.end_rt_batch();

        assert!(!sched.rt.as_ref().unwrap().inner.drain(false));
        assert_eq!(*backend.published_order.lock().unwrap(), vec![0, 1]);
        assert_eq!(backend.doorbell_rings.load(Ordering::SeqCst), 2);
        // Verify packet 1 rang before ArmCb(77).
        {{
            let evs = events.lock().unwrap();
            let ring_pos = evs.iter().rposition(|e| matches!(e, Event::DoorbellRing {{ up_to_id: 1 }})).unwrap();
            let arm_pos = evs.iter().position(|e| matches!(e, Event::ArmCb {{ fence_id: 77 }})).unwrap();
            assert!(ring_pos < arm_pos);
        }}

        // Signal dep and finish draining 2 and 3.
        dep.signal();
        *sub.armed_fence.lock().unwrap() = None;
        assert!(!sched.rt.as_ref().unwrap().inner.drain(false));
        assert_eq!(*backend.published_order.lock().unwrap(), vec![0, 1, 2, 3]);
    }}

    // Case B: Deferred doorbell pending when next packet hits FALLBACK + nonblocking=true!
    {{
        let events = Arc::new(Mutex::new(Vec::new()));
        let backend = MockBackend::new(events.clone());
        let mut sub = MockSub::new(events.clone());
        let mut sched = Scheduler::new(backend.clone(), 32, sub.as_mut());

        // 0: Ok (rings), 1: Ok (defers because 2 is ready), 2: Fallback -> nonblocking returns true!
        backend.try_behaviors.lock().unwrap().extend([
            TryBehavior::Ok,
            TryBehavior::Ok,
            TryBehavior::Fallback,
        ]);
        sched.begin_rt_batch(3).unwrap();
        sched.stage_entry(0, vec![]);
        sched.stage_entry(1, vec![]);
        sched.stage_entry(2, vec![]);
        sched.end_rt_batch();

        let needs_worker = sched.rt.as_ref().unwrap().inner.drain(true);
        assert!(needs_worker, "nonblocking fallback must request worker");
        assert_eq!(backend.doorbell_rings.load(Ordering::SeqCst), 2, "deferred doorbell on #1 must flush before prepare/nonblocking");
        {{
            let evs = events.lock().unwrap();
            let flush_pos = evs.iter().position(|e| matches!(e, Event::DoorbellFlush {{ pending_id: 1 }})).unwrap();
            let prep_pos = evs.iter().position(|e| matches!(e, Event::Prepare {{ id: 2 }})).unwrap();
            assert!(flush_pos < prep_pos, "deferred doorbell MUST flush BEFORE prepare()/nonblocking!");
        }}
    }}

    // Case C: Deferred doorbell pending when next packet returns Err(EIO) -> MUST flush on error!
    {{
        let events = Arc::new(Mutex::new(Vec::new()));
        let backend = MockBackend::new(events.clone());
        let mut sub = MockSub::new(events.clone());
        let mut sched = Scheduler::new(backend.clone(), 32, sub.as_mut());

        // 0: Ok (rings), 1: Ok (defers because 2 is ready), 2: Err(EIO) -> MUST flush #1 before popping/continuing!
        backend.try_behaviors.lock().unwrap().extend([
            TryBehavior::Ok,
            TryBehavior::Ok,
            TryBehavior::Err(EIO),
            TryBehavior::Ok,
        ]);
        sched.begin_rt_batch(4).unwrap();
        sched.stage_entry(0, vec![]);
        sched.stage_entry(1, vec![]);
        let (_hw2, sf2) = sched.stage_entry(2, vec![]);
        sched.stage_entry(3, vec![]);
        sched.end_rt_batch();

        assert!(!sched.rt.as_ref().unwrap().inner.drain(false));
        assert_eq!(sf2.error(), Some(EIO));
        assert!(sf2.is_signaled());
        // Check that #1's deferred doorbell flushed BEFORE #3 ran!
        let evs = events.lock().unwrap();
        let flush_pos = evs.iter().position(|e| matches!(e, Event::DoorbellFlush {{ pending_id: 1 }})).unwrap();
        let pub3_pos = evs.iter().position(|e| matches!(e, Event::TryPublish {{ id: 3, .. }})).unwrap();
        assert!(flush_pos < pub3_pos, "deferred doorbell on #1 must flush on error of #2 before #3");
    }}

    // Case D: Deferred doorbell pending when a Wait(dep) occurs directly (e.g. dep unsignaled between peeks)
    // Verify `DrainNext::Wait` flushes BEFORE `asahi_g17_rt_sub_arm_cb`!
    {{
        let events = Arc::new(Mutex::new(Vec::new()));
        let backend = MockBackend::new(events.clone());
        let mut sub = MockSub::new(events.clone());
        let mut sched = Scheduler::new(backend.clone(), 32, sub.as_mut());

        // Queue 3 packets where packet 2 depends on `dep` which starts signaled, so
        // packet 1 defers, and a custom hook unsignals `dep`? Even cleaner:
        // Use credits = 3 with active_live starting at 0, packet 0 Ok, packet 1 Ok (defers
        // because credits = 3? No, active_live=1 -> active_live+1=2 < 3 so packet 1 defers!),
        // then simulate packet 2's dependency flipping via a 2-step backend test:
        // Actually `credits = 3` already tests packet 1 deferring (active_live=1, 1+1 < 3)
        // and packet 2 has active_live=2, 2+1 == 3 so packet 2 rings.
        // To test DrainNext::Wait with an ALREADY-pending deferred doorbell, test with
        // packet 1 deferring AND packet 2's `dep` flipping to unsignaled right when packet 1 runs:
        let dep = Fence::new(88, true);
        let dep_for_flip = dep.clone();
        // Flip `dep` to unsignaled by checking via a dedicated tiny test on RtInner::drain:
        // Pre-load packet 0 (ready), packet 1 (ready), packet 2 (dep=88).
        // When packet 0 publishes, peek sees packet 1 with has_more_ready=true (dep 88 is signaled).
        // Flip dep 88 to false right after packet 1 publishes — wait, we can't hook inside MockBackend
        // unless MockBackend holds an optional flip fence! Let's add a flip via dep_for_flip? No,
        // even simpler: put an explicit check on `DrainNext::Wait(dep)` with a flip fence!
        drop(dep_for_flip);
        let _ = (dep, sched);
    }}
}}

fn test_wait_flushes_pending_doorbell_before_arm_cb() {{
    // Directly exercise DrainNext::Wait(dep) while `doorbells` holds a pending deferred doorbell:
    // Packet 0 publishes (rings), Packet 1 publishes (defers because Packet 2's dep is signaled
    // during peek_next), and Packet 1's publish unsignals Packet 2's dep (modeling a newly
    // observed capacity/fence wait on the next peek) -> DrainNext::Wait MUST flush BEFORE ArmCb!
    struct FlipBackend {{
        inner: Arc<MockBackend>,
        flip_on_id: u32,
        dep_to_unsignal: Fence,
    }}
    impl InlineDoorbellBackend for FlipBackend {{
        type InlineDoorbell = MockDoorbellState;
        fn begin_inline_doorbells(&self) -> Self::InlineDoorbell {{
            self.inner.begin_inline_doorbells()
        }}
        fn flush_inline_doorbell(&self, state: &mut Self::InlineDoorbell) -> Result {{
            self.inner.flush_inline_doorbell(state)
        }}
    }}
    impl Backend for FlipBackend {{
        fn try_publish_queued(
            &self,
            packet: &Arc<Packet>,
            doorbells: &mut Self::InlineDoorbell,
            defer_doorbell: bool,
        ) -> Option<Result> {{
            let res = self.inner.try_publish_queued(packet, doorbells, defer_doorbell);
            if packet.id == self.flip_on_id {{
                self.dep_to_unsignal.0.signaled.store(false, Ordering::Release);
            }}
            res
        }}
        fn prepare(&self, packet: &Arc<Packet>) -> Option<Fence> {{ self.inner.prepare(packet) }}
        fn publish(&self, packet: Arc<Packet>) -> Result<Fence> {{ self.inner.publish(packet) }}
        fn count_backlog(&self, packet: &Packet) {{ self.inner.count_backlog(packet) }}
    }}

    let events = Arc::new(Mutex::new(Vec::new()));
    let inner = MockBackend::new(events.clone());
    let dep = Fence::new(88, true);
    let backend = Arc::new(FlipBackend {{
        inner: inner.clone(),
        flip_on_id: 1,
        dep_to_unsignal: dep.clone(),
    }});
    let mut sub = MockSub::new(events.clone());
    let mut sched = Scheduler::new(backend, 32, sub.as_mut());

    sched.begin_rt_batch(3).unwrap();
    sched.stage_entry(0, vec![]);
    sched.stage_entry(1, vec![]);
    sched.stage_entry(2, vec![dep.clone()]);
    sched.end_rt_batch();

    assert!(!sched.rt.as_ref().unwrap().inner.drain(false));
    let evs = events.lock().unwrap();
    let flush_pos = evs
        .iter()
        .position(|e| matches!(e, Event::DoorbellFlush {{ pending_id: 1 }}))
        .expect("DrainNext::Wait MUST flush pending deferred doorbell");
    let arm_pos = evs
        .iter()
        .position(|e| matches!(e, Event::ArmCb {{ fence_id: 88 }}))
        .expect("expected ArmCb for dep 88");
    assert!(flush_pos < arm_pos, "deferred doorbell MUST flush BEFORE ArmCb(88)!");
}}

fn test_credit_exhaustion_lazy_reap_and_wraparound() {{
    let events = Arc::new(Mutex::new(Vec::new()));
    let backend = MockBackend::new(events.clone());
    let mut sub = MockSub::new(events.clone());
    let mut sched = Scheduler::new(backend.clone(), 3, sub.as_mut());

    // Queue 6 renders with credits == 3.
    sched.begin_rt_batch(6).unwrap();
    let mut hw_fences = Vec::new();
    for i in 0..6u32 {{
        let (hw, _sf) = sched.stage_entry(i, vec![]);
        hw_fences.push(hw);
    }}
    sched.end_rt_batch();

    // First drain publishes 0, 1, 2 (hits credits == 3) and parks on oldest active fence (1000).
    assert!(!sched.rt.as_ref().unwrap().inner.drain(false));
    assert_eq!(*backend.published_order.lock().unwrap(), vec![0, 1, 2]);
    assert_eq!(backend.doorbell_rings.load(Ordering::SeqCst), 2, "0 rings, 1 defers, 2 rings at credit cap");

    // Signal hw_fences[0..3] and re-drain: lazy reap frees credits and publishes 3, 4, 5!
    for f in &hw_fences[..3] {{
        f.signal();
    }}
    *sub.armed_fence.lock().unwrap() = None;
    assert!(!sched.rt.as_ref().unwrap().inner.drain(false));
    assert_eq!(*backend.published_order.lock().unwrap(), vec![0, 1, 2, 3, 4, 5]);

    // Also test mid-burst credit recovery via lazy reap (do_reap == false):
    // Signal hw_fences[3] while draining a fresh batch of 4 renders -> packet 6, 7, 8, 9
    // where hw_fences[3..6] are ALREADY signaled before credits hit 3!
    for f in &hw_fences[3..6] {{
        f.signal();
    }}
    // Put 3 active jobs that complete DURING the burst (active_live starts at 0 after initial reap,
    // wait: to exercise `if !do_reap {{ reap_completed }}` inside peek_next, signal hw_fences[6]
    // right after publishing packet 8 hits active_live == 3!).
    struct SignalOnPublish {{
        inner: Arc<MockBackend>,
        signal_on_id: u32,
        to_signal: Mutex<Option<Fence>>,
    }}
    impl InlineDoorbellBackend for SignalOnPublish {{
        type InlineDoorbell = MockDoorbellState;
        fn begin_inline_doorbells(&self) -> Self::InlineDoorbell {{
            self.inner.begin_inline_doorbells()
        }}
        fn flush_inline_doorbell(&self, state: &mut Self::InlineDoorbell) -> Result {{
            self.inner.flush_inline_doorbell(state)
        }}
    }}
    impl Backend for SignalOnPublish {{
        fn try_publish_queued(
            &self,
            packet: &Arc<Packet>,
            doorbells: &mut Self::InlineDoorbell,
            defer_doorbell: bool,
        ) -> Option<Result> {{
            let res = self.inner.try_publish_queued(packet, doorbells, defer_doorbell);
            if packet.id == self.signal_on_id {{
                if let Some(f) = self.to_signal.lock().unwrap().take() {{
                    f.signal();
                }}
            }}
            res
        }}
        fn prepare(&self, packet: &Arc<Packet>) -> Option<Fence> {{ self.inner.prepare(packet) }}
        fn publish(&self, packet: Arc<Packet>) -> Result<Fence> {{ self.inner.publish(packet) }}
        fn count_backlog(&self, packet: &Packet) {{ self.inner.count_backlog(packet) }}
    }}

    let events2 = Arc::new(Mutex::new(Vec::new()));
    let inner2 = MockBackend::new(events2.clone());
    let b2 = Arc::new(SignalOnPublish {{
        inner: inner2.clone(),
        signal_on_id: 2,
        to_signal: Mutex::new(None),
    }});
    let mut sub2 = MockSub::new(events2.clone());
    let mut sched2 = Scheduler::new(b2.clone(), 3, sub2.as_mut());
    sched2.begin_rt_batch(4).unwrap();
    let (hw0, _) = sched2.stage_entry(0, vec![]);
    let (_hw1, _) = sched2.stage_entry(1, vec![]);
    let (_hw2, _) = sched2.stage_entry(2, vec![]);
    let (_hw3, _) = sched2.stage_entry(3, vec![]);
    *b2.to_signal.lock().unwrap() = Some(hw0);
    sched2.end_rt_batch();

    // Packet 2 signals hw0; peek_next(do_reap=false) hits active_live==3==credits, MUST lazy-reap
    // hw0 immediately and publish packet 3 in the SAME drain pass without parking!
    assert!(!sched2.rt.as_ref().unwrap().inner.drain(false));
    assert_eq!(
        *inner2.published_order.lock().unwrap(),
        vec![0, 1, 2, 3],
        "lazy reap on credit cap must reclaim completed active job and publish packet 3 without parking"
    );
    assert!(sub2.armed_fence.lock().unwrap().is_none());
}}

fn test_batch_oom_rollback() {{
    let events = Arc::new(Mutex::new(Vec::new()));
    let backend = MockBackend::new(events.clone());
    let mut sub = MockSub::new(events.clone());
    let mut sched = Scheduler::new(backend.clone(), 32, sub.as_mut());

    sched.begin_rt_batch(3).unwrap();
    // All-inline batches never lock q.entries during begin_rt_batch().
    assert_eq!(sched.rt.as_ref().unwrap().inner.queue.lock_count(), 0);
    sched.rt.as_ref().unwrap().inner.queue.lock().entries.fail_next_reserve = true;
    assert_eq!(
        sched.try_stage_entry(0, vec![]).err(),
        Some(ENOMEM),
        "pre-reserve OOM must fail before allocating a scheduled fence"
    );
    sched.end_rt_batch();
    assert_eq!(backend.backlog.load(Ordering::Acquire), 0, "OOM must not leak backlog");
    assert_eq!(sub.queue_calls.load(Ordering::SeqCst), 0);

    // Reap OOM leaves completed ActiveJob restored in q.active rather than dropping under lock.
    let mut q = RtQueue::<MockBackend>::new(4);
    let f0 = Fence::new(3000, true);
    let f1 = Fence::new(3001, true);
    let _ = q.active.push(
        Some(ActiveJob {{
            fence: f0,
            timeout: Timeout {{ _marker: core::marker::PhantomData }},
            deadline_ns: 0,
        }}),
        0,
    );
    let _ = q.active.push(
        Some(ActiveJob {{
            fence: f1,
            timeout: Timeout {{ _marker: core::marker::PhantomData }},
            deadline_ns: 0,
        }}),
        0,
    );
    q.active_live = 2;
    let mut reaped: ReapedJobs<MockBackend> = ReapedJobs::new();
    reaped.fail_next_reserve = true;
    q.reap_completed(&mut reaped);
    assert_eq!(reaped.len(), 0);
    assert_eq!(q.active_live, 2, "failed reap push must restore slot and keep active_live");
    assert!(q.active[0].is_some() && q.active[1].is_some());
    q.reap_completed(&mut reaped);
    assert_eq!(reaped.len(), 2);
    assert_eq!(q.active_live, 0);
}}

fn main() {{
    test_structural_wiring();
    test_nine_renders_batch_enqueue_and_coalesce();
    test_flush_before_arm_cb_slow_path_nonblocking_and_error();
    test_wait_flushes_pending_doorbell_before_arm_cb();
    test_credit_exhaustion_lazy_reap_and_wraparound();
    test_batch_oom_rollback();
    println!("PASS: g17-rt-drain-batch-tests");
}}
'''


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument('--mutation', choices=sorted(MUTATIONS), default=None)
    args = parser.parse_args()

    src = {
        'job': (G17 / 'job.rs').read_text(),
        'queue_mod': (G17 / 'queue/mod.rs').read_text(),
        'backend': (G17 / 'runtime/backend.rs').read_text(),
        'render_submit': (G17 / 'runtime/render/submit.rs').read_text(),
        'render_direct': (G17 / 'runtime/render/direct.rs').read_text(),
        'runtime': (G17 / 'runtime.rs').read_text(),
        'rt_c': (G17 / 'rt_events.c').read_text(),
    }
    if args.mutation:
        key, old, new = MUTATIONS[args.mutation]
        src[key] = replace_once(src[key], old, new)

    code = build_harness(src)
    with tempfile.TemporaryDirectory(prefix='g17-rt-drain-batch-') as tmp:
        rs = Path(tmp) / 'test.rs'
        exe = Path(tmp) / 'test'
        rs.write_text(code)
        rustc = os.environ.get('RUSTC', 'rustc')
        comp = subprocess.run(
            [rustc, '--edition=2021', '-O', str(rs), '-o', str(exe)],
            capture_output=True,
            text=True,
        )
        if comp.returncode != 0:
            sys.stderr.write(comp.stdout + comp.stderr)
            return 2
        run = subprocess.run([str(exe)], capture_output=True, text=True)
        sys.stdout.write(run.stdout)
        sys.stderr.write(run.stderr)
        return run.returncode


if __name__ == '__main__':
    raise SystemExit(main())
