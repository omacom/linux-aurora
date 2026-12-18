#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Host tests for G17 per-submit inline doorbell coalescing.

Compiles production `InlineDoorbellBackend` / `InlineDoorbellGuard` (`job.rs`),
`DoorbellAction`, `InlineDoorbell`, `DeferredDoorbell`,
`notify_deferred_doorbell()`, `record_deferred_doorbell()`,
`ring_inline_doorbell()`, `flush_inline_doorbell_inner()`, and the real KUnit
test module `inline_doorbell_tests` (`runtime.rs`) alongside structural checks
on `Queue::submit()`, `Scheduler::enqueue()`, `DirectHost::notify()`,
`DirectHost::notify_render()`, `compute_direct()`, `try_compute_early()`,
`render_direct()`, `render_with_lease()`, and `try_render_early()` to verify:
1. Contiguous same-engine inline runs coalesce multiple doorbells into a single
   work doorbell, keep the deferred lease held across the final matching ring,
   and release all held preparation leases cleanly afterward.
2. Mismatched doorbells on either immediate rings or deferred publications
   flush the older pending doorbell strictly *before* the newer doorbell rings.
3. Engine switches, non-inline fallback (`drm_sched` and `RtScheduler`),
   device-mutex fallback (`compute_inline` and `render_with_lease`), recovery,
   and early return/`Drop` always flush pending doorbells without double-ringing
   or leaking leases.
4. Trailing non-notifying commands (e.g. host-only render advances) flush the
   preceding deferred doorbell at run end.
5. Stale generations, crash state, or active recovery suppress `port.notify()`
   while still releasing the held preparation lease; mailbox errors mark the
   device lost and surface through `InlineDoorbellGuard::flush()`.
"""
import argparse
import os
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
G17 = ROOT / 'drivers/gpu/drm/asahi/g17'

MUTATIONS = [
    'drop-guard-drop-flush',
    'drop-rt-sched-flush',
    'drop-render-fallback-flush',
    'drop-compute-fallback-flush',
    'drop-compute-err-flush',
    'discard-render-fallback-flush-err',
    'skip-generation-check',
    'clear-mismatched-pending',
    'ring-new-before-flush-mismatch',
    'drop-lease-before-matching-ring',
    'defer-first-command',
]


def item(source: str, signature: str) -> str:
    assert source.count(signature) == 1, signature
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


def build_harness(mutation=None):
    job_src = (G17 / 'job.rs').read_text()
    queue_src = (G17 / 'queue/mod.rs').read_text()
    runtime_src = (G17 / 'runtime.rs').read_text()
    direct_src = (G17 / 'runtime/render/direct.rs').read_text()
    submit_src = (G17 / 'runtime/render/submit.rs').read_text()

    backend_trait = item(job_src, 'pub(crate) trait InlineDoorbellBackend')
    guard_struct = item(
        job_src, "pub(crate) struct InlineDoorbellGuard<'a, B: InlineDoorbellBackend>"
    )
    guard_impl = item(
        job_src, "impl<'a, B: InlineDoorbellBackend> InlineDoorbellGuard<'a, B>"
    )
    guard_drop = item(
        job_src, "impl<B: InlineDoorbellBackend> Drop for InlineDoorbellGuard<'_, B>"
    )

    action_struct = item(runtime_src, 'pub(in crate::g17::runtime) struct DoorbellAction')
    action_impl = item(runtime_src, 'impl DoorbellAction')
    inline_struct = item(runtime_src, 'pub(crate) struct InlineDoorbell')
    deferred_struct = item(runtime_src, 'struct DeferredDoorbell')
    inline_impl = item(runtime_src, 'impl InlineDoorbell {')
    notify_deferred_fn = item(runtime_src, '    fn notify_deferred_doorbell(')
    record_fn = item(runtime_src, 'pub(in crate::g17::runtime) fn record_deferred_doorbell(')
    ring_fn = item(runtime_src, 'pub(in crate::g17::runtime) fn ring_inline_doorbell(')
    flush_fn = item(runtime_src, 'pub(in crate::g17::runtime) fn flush_inline_doorbell_inner(')
    flush_now_fn = item(runtime_src, 'pub(in crate::g17::runtime) fn flush_inline_doorbell_now(')
    flush_finish_fn = item(runtime_src, 'pub(in crate::g17::runtime) fn flush_inline_doorbell_finish(')
    kunit_mod = item(runtime_src, 'mod inline_doorbell_tests')

    enqueue_fn = item(job_src, 'pub(crate) fn enqueue(')
    submit_fn = item(queue_src, '    fn submit(\n        &mut self,\n        _reg_data:')
    compute_direct_host_impl = item(runtime_src, "impl compute::Host for DirectHost<'_>")
    try_comp_fn = item(runtime_src, 'pub(super) fn try_compute_early(')
    render_direct_host_impl = item(direct_src, "impl crate::g17::queue::render::Host for DirectHost<'_>")
    render_direct_fn = item(direct_src, 'pub(in crate::g17::runtime) fn render_direct(')
    render_lease_fn = item(submit_src, 'fn render_with_lease(')
    try_render_fn = item(submit_src, 'pub(in crate::g17) fn try_render_early(')

    if mutation == 'drop-guard-drop-flush':
        assert 'self.flush_now();' in guard_drop
        guard_drop = guard_drop.replace('self.flush_now();', '', 1)
    elif mutation == 'drop-rt-sched-flush':
        needle = '            if !inline {\n                // Wake firmware for any earlier deferred inline commands before\n                // handing this non-inline job to the RT scheduler.\n                doorbells.flush_now();\n            }'
        assert needle in enqueue_fn
        enqueue_fn = enqueue_fn.replace(needle, '', 1)
    elif mutation == 'drop-render-fallback-flush':
        needle = '        if let Some(doorbells) = deferred.doorbells_mut() {\n            self.flush_inline_doorbell_inner(doorbells)?;\n        }'
        assert needle in render_lease_fn
        render_lease_fn = render_lease_fn.replace(needle, '', 1)
    elif mutation == 'drop-compute-fallback-flush':
        needle = 'self.flush_inline_doorbell_inner(d)'
        assert needle in try_comp_fn
        try_comp_fn = try_comp_fn.replace(needle, 'Ok(())', 1)
    elif mutation == 'drop-compute-err-flush':
        needle = 'self.flush_inline_doorbell_now(doorbells);'
        assert needle in try_comp_fn
        try_comp_fn = try_comp_fn.replace(needle, '', 1)
    elif mutation == 'discard-render-fallback-flush-err':
        needle = 'self.flush_inline_doorbell_now(doorbells);'
        assert needle in try_render_fn
        try_render_fn = try_render_fn.replace(
            needle, 'let _ = self.flush_inline_doorbell_inner(doorbells);', 1
        )
    elif mutation == 'skip-generation-check':
        needle = '|| port.generation() != generation'
        assert needle in notify_deferred_fn
        notify_deferred_fn = notify_deferred_fn.replace(needle, '|| false', 1)
    elif mutation == 'clear-mismatched-pending':
        needle = '        if !matched && self.is_pending_for(engine) {\n            self.flush_engine(engine, flush_pending)?;\n        }'
        assert needle in inline_impl
        inline_impl = inline_impl.replace(
            needle,
            '        if !matched && self.is_pending_for(engine) {\n            self.pending[engine.index()] = None;\n            self.remove_order(engine);\n        }',
            1,
        )
    elif mutation == 'ring-new-before-flush-mismatch':
        needle = (
            '        let matched = self.matches(engine, message, generation);\n'
            '        if !matched && self.is_pending_for(engine) {\n'
            '            self.flush_engine(engine, flush_pending)?;\n'
            '        }\n'
            '        let result = ring_new();\n'
            '        if result.is_ok() && matched {\n'
            '            self.pending[engine.index()] = None;\n'
            '            self.remove_order(engine);\n'
            '        }\n'
            '        result'
        )
        assert needle in inline_impl
        inline_impl = inline_impl.replace(
            needle,
            '        let matched = self.matches(engine, message, generation);\n'
            '        let result = ring_new();\n'
            '        if result.is_ok() {\n'
            '            if matched {\n'
            '                self.pending[engine.index()] = None;\n'
            '                self.remove_order(engine);\n'
            '            } else if self.is_pending_for(engine) {\n'
            '                self.flush_engine(engine, flush_pending)?;\n'
            '            }\n'
            '        }\n'
            '        result',
            1,
        )
    elif mutation == 'drop-lease-before-matching-ring':
        needle = (
            '        let matched = self.matches(engine, message, generation);\n'
            '        if !matched && self.is_pending_for(engine) {\n'
            '            self.flush_engine(engine, flush_pending)?;\n'
            '        }\n'
            '        let result = ring_new();\n'
            '        if result.is_ok() && matched {\n'
            '            self.pending[engine.index()] = None;\n'
            '            self.remove_order(engine);\n'
            '        }'
        )
        assert needle in inline_impl
        inline_impl = inline_impl.replace(
            needle,
            '        let matched = self.matches(engine, message, generation);\n'
            '        if matched {\n'
            '            self.pending[engine.index()] = None;\n'
            '            self.remove_order(engine);\n'
            '        } else if self.is_pending_for(engine) {\n'
            '            self.flush_engine(engine, flush_pending)?;\n'
            '        }\n'
            '        let result = ring_new();',
            1,
        )
    elif mutation == 'defer-first-command':
        needle = 'engine.is_some_and(|engine| started[engine.index()] && has_later_same_engine)'
        assert needle in guard_impl
        guard_impl = guard_impl.replace(
            needle,
            'engine.is_some() && has_later_same_engine',
            1,
        )

    rt_split = enqueue_fn.index('let mut job = self.entity.as_mut()')
    rt_path = enqueue_fn[:rt_split]
    sched_path = enqueue_fn[rt_split:]

    rt_sched_ok = ordered_ok(
        rt_path,
        '.try_early(&packet, doorbells.state_mut(), defer_doorbell)',
        'if !inline {',
        'doorbells.flush_now();',
        'if let Some(rt)',
    ) or ordered_ok(
        rt_path,
        'if let Some(rt)',
        '.try_early(&packet, doorbells.state_mut(), defer_doorbell)',
        'if !inline {',
        'doorbells.flush_now();',
        'asahi_g17_rt_sub_queue(sub)',
    )
    drm_sched_ok = ordered_ok(
        sched_path,
        '.try_early(&packet, doorbells.state_mut(), defer_doorbell)',
        'if !inline {',
        'doorbells.flush_now();',
        'job.push();',
    )
    queue_submit_ok = ordered_ok(
        submit_fn,
        'let mut doorbells = job::InlineDoorbellGuard::new(&*backend);',
        'let mut remaining = [0usize; 2];',
        'let mut started = [false; 2];',
        'let defer_doorbell = job::InlineDoorbellGuard::<B>::should_defer(',
        'started,',
        'engine,',
        'has_later_same_engine,',
        '&mut doorbells,',
        'defer_doorbell,',
        'if !inline_published {',
        'doorbells.flush()?;',
        'started = [false; 2];',
        'doorbells.flush()?;',
    )
    compute_direct_ring_ok = ordered_ok(
        compute_direct_host_impl,
        'if is_work && self.doorbell.defer(message)',
        'self.backend.ring_inline_doorbell(',
        'super::job::Engine::Compute,',
        '|| self.port.notify(message),',
    )
    render_direct_ring_ok = ordered_ok(
        render_direct_host_impl,
        'let message = super::render_doorbell_message(m5, priority);',
        'if self.doorbell.defer(message)',
        'let ring = || self.port.notify(message);',
        'self.backend.ring_inline_doorbell(',
        'crate::g17::job::Engine::Render,',
    )
    compute_fallback_ok = ordered_ok(
        try_comp_fn,
        'deferred.set_doorbell(doorbells, defer_doorbell);',
        'self.compute_direct_packet(packet, &mut deferred)',
        'self.flush_inline_doorbell_inner(d)',
        'self.compute_inline(packet, batch)',
    )
    compute_err_flush_ok = ordered_ok(
        try_comp_fn,
        'if result.is_err() {',
        'self.flush_inline_doorbell_now(doorbells);',
        'self.finish_publication_inline(packet, result, &mut deferred);',
    )
    render_fallback_ok = (
        ordered_ok(
            render_lease_fn,
            'self.render_direct(packet, slot, deferred)',
            'deferred.doorbells_mut()',
            'self.flush_inline_doorbell_inner(doorbells)?;',
            'let deferred = deferred.ensure()?;',
        )
        and ordered_ok(
            try_render_fn,
            'deferred.set_doorbell(doorbells, defer_doorbell);',
            'let direct_handled = deferred.direct_handled();',
            'self.flush_inline_doorbell_now(doorbells);',
            'drop(lease);',
            'if !direct_handled {',
            'let flush = self.flush_inline_doorbell_inner(doorbells);',
        )
    )
    render_recovery_order_ok = ordered_ok(
        render_direct_fn,
        'drop(defer_lease);',
        'drop(lease);',
        'if recovery_started {',
        'self.shared.queue_events();',
    )

    def adapt(code: str) -> str:
        return (
            code.replace('pub(in crate::g17::runtime) ', '')
            .replace('pub(crate) ', '')
            .replace('pub(super) ', '')
            .replace('super::job::Engine', 'Engine')
            .replace('super::preparation::Lease', 'Lease')
        )

    kunit_adapted = (
        kunit_mod.replace('#[test]\n    fn ', 'pub(super) fn ')
        .replace(
            'use super::{DoorbellAction, InlineDoorbell};',
            'use super::{DoorbellAction, InlineDoorbell};',
        )
        .replace(
            'use crate::g17::{\n        job::{Engine, InlineDoorbellBackend, InlineDoorbellGuard},\n        preparation::{Gate, Lease},\n    };',
            'use super::{Engine, Gate, InlineDoorbellBackend, InlineDoorbellGuard, Lease};',
        )
        .replace(
            'use kernel::{prelude::*, sync::Arc};',
            'use super::{Arc, EAGAIN, EIO, Result};',
        )
    )

    return f'''
#![allow(dead_code)]
use std::cell::{{Cell, RefCell}};
use std::sync::Arc;
use std::sync::atomic::{{AtomicBool, AtomicUsize, Ordering}};

type Error = i32;
type Result<T = ()> = std::result::Result<T, Error>;
const EIO: Error = -5;
const EAGAIN: Error = -11;
const ETIMEDOUT: Error = -110;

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

struct Gate {{
    held: AtomicUsize,
    closed: AtomicBool,
}}
impl Gate {{
    fn new() -> Result<Arc<Self>> {{
        Ok(Arc::new(Self {{
            held: AtomicUsize::new(0),
            closed: AtomicBool::new(false),
        }}))
    }}
    fn try_enter(self: &Arc<Self>) -> Result<Lease> {{
        if self.closed.load(Ordering::Acquire) {{
            return Err(EAGAIN);
        }}
        self.held.fetch_add(1, Ordering::AcqRel);
        Ok(Lease(self.clone()))
    }}
    fn enter(self: &Arc<Self>, _interruptible: bool) -> Result<Lease> {{
        if self.closed.load(Ordering::Acquire) {{
            panic!(
                "self-deadlock: Gate::enter() on closed gate while held={{}}",
                self.count()
            );
        }}
        self.try_enter()
    }}
    fn close(&self) {{
        self.closed.store(true, Ordering::Release);
    }}
    fn reopen(&self) -> bool {{
        if self.held.load(Ordering::Acquire) != 0 {{
            return false;
        }}
        self.closed.store(false, Ordering::Release);
        true
    }}
    fn wait_drained_until(&self, _deadline: u64) -> Result {{
        if self.held.load(Ordering::Acquire) != 0 {{
            Err(ETIMEDOUT)
        }} else {{
            Ok(())
        }}
    }}
    fn count(&self) -> usize {{
        self.held.load(Ordering::Acquire)
    }}
}}

struct Lease(Arc<Gate>);
impl Drop for Lease {{
    fn drop(&mut self) {{
        self.0.held.fetch_sub(1, Ordering::AcqRel);
    }}
}}

{adapt(backend_trait)}
{adapt(guard_struct)}
{adapt(guard_impl)}
{adapt(guard_drop)}

#[derive(Clone, Copy)]
{adapt(action_struct)}
{adapt(action_impl)}

{adapt(inline_struct)}
{adapt(deferred_struct)}
{adapt(inline_impl)}

{kunit_adapted}

struct Port {{
    generation: Cell<u64>,
    recovery_state: Cell<u32>,
    fail_notify: Cell<bool>,
    rings: RefCell<Vec<u64>>,
    ring_leases: RefCell<Vec<usize>>,
    gate: Arc<Gate>,
}}
impl Port {{
    fn generation(&self) -> u64 {{ self.generation.get() }}
    fn recovery_state(&self) -> Result<u32> {{ Ok(self.recovery_state.get()) }}
    fn notify(&self, message: u64) -> Result {{
        if self.fail_notify.get() {{
            return Err(EIO);
        }}
        self.rings.borrow_mut().push(message);
        self.ring_leases.borrow_mut().push(self.gate.count());
        Ok(())
    }}
}}

struct Shared {{
    crashed: AtomicBool,
    lost: Cell<bool>,
    port: Option<Port>,
}}
impl Shared {{
    fn port(&self, _lease: &Lease) -> Option<&Port> {{ self.port.as_ref() }}
    fn lose_device_quietly(&self) {{ self.lost.set(true); }}
}}

struct RuntimeBackend {{
    shared: Shared,
    gate: Arc<Gate>,
}}
impl RuntimeBackend {{
    fn new() -> Self {{
        let gate = Gate::new().unwrap();
        Self {{
            shared: Shared {{
                crashed: AtomicBool::new(false),
                lost: Cell::new(false),
                port: Some(Port {{
                    generation: Cell::new(1),
                    recovery_state: Cell::new(0),
                    fail_notify: Cell::new(false),
                    rings: RefCell::new(Vec::new()),
                    ring_leases: RefCell::new(Vec::new()),
                    gate: gate.clone(),
                }}),
            }},
            gate,
        }}
    }}
    fn lease(&self) -> Lease {{ self.gate.try_enter().unwrap() }}
    fn held_leases(&self) -> usize {{ self.gate.count() }}
    fn rings(&self) -> Vec<u64> {{
        self.shared.port.as_ref().unwrap().rings.borrow().clone()
    }}
    fn ring_leases(&self) -> Vec<usize> {{
        self.shared.port.as_ref().unwrap().ring_leases.borrow().clone()
    }}
    fn direct_publish(
        &self,
        doorbells: &mut InlineDoorbell,
        engine: Engine,
        message: u64,
        defer: bool,
    ) -> Result {{
        let lease = self.lease();
        let port = self.shared.port(&lease).unwrap();
        let generation = port.generation();
        let mut action = DoorbellAction::new(defer);
        if !action.defer(message) {{
            self.ring_inline_doorbell(doorbells, engine, message, generation, || {{
                port.notify(message)
            }})?;
        }}
        if let Some(msg) = action.deferred {{
            self.record_deferred_doorbell(doorbells, engine, msg, generation, lease)
        }} else {{
            drop(lease);
            Ok(())
        }}
    }}
{adapt(notify_deferred_fn)}
{adapt(record_fn)}
{adapt(ring_fn)}
{adapt(flush_fn)}
{adapt(flush_now_fn)}
{adapt(flush_finish_fn)}
}}

impl InlineDoorbellBackend for RuntimeBackend {{
    type InlineDoorbell = InlineDoorbell;
    fn begin_inline_doorbells(&self) -> Self::InlineDoorbell {{ InlineDoorbell::new() }}
    fn flush_inline_doorbell(&self, doorbells: &mut Self::InlineDoorbell) -> Result {{
        self.flush_inline_doorbell_finish(doorbells)
    }}
}}

fn main() {{
    assert!({str(rt_sched_ok).lower()}, "RtScheduler path must pass doorbells to try_early and flush on !inline");
    assert!({str(drm_sched_ok).lower()}, "drm_sched path must pass doorbells to try_early and flush on !inline");
    assert!({str(queue_submit_ok).lower()}, "Queue::submit must guard and flush inline doorbells");
    assert!({str(compute_direct_ring_ok).lower()}, "compute DirectHost::notify must route immediate work doorbells through ring_inline_doorbell");
    assert!({str(render_direct_ring_ok).lower()}, "render DirectHost::notify_render must reuse message and route immediate doorbells through ring_inline_doorbell");
    assert!({str(compute_fallback_ok).lower()}, "try_compute_early must flush before compute_inline fallback");
    assert!({str(compute_err_flush_ok).lower()}, "try_compute_early must flush doorbells on result.is_err() before finish_publication_inline");
    assert!({str(render_fallback_ok).lower()}, "render_with_lease/try_render_early must flush before device-mutex fallback and latch FALLBACK flush errors");
    assert!({str(render_recovery_order_ok).lower()}, "render_direct must drop leases before queue_events");

    // Run the production KUnit suite directly on the host as well.
    inline_doorbell_tests::first_and_last_policy_and_engine_switch();
    inline_doorbell_tests::interleaved_engines_coalesce_independently_and_flush_in_order();
    inline_doorbell_tests::mismatch_rings_older_deferred_before_newer_doorbell();
    inline_doorbell_tests::generation_change_recovery_and_crash_suppress_notify_and_release_lease();
    inline_doorbell_tests::guard_drop_flushes_once_and_surfaces_notify_error();
    inline_doorbell_tests::unpublished_compute_error_flushes_before_closed_gate_rollback_and_latches_error();

    // 1. Contiguous same-engine run coalesces to one ring; matching ring holds deferred lease
    //    across port.notify() (2 leases: deferred + current), then releases it; engine switch flushes.
    let rt = RuntimeBackend::new();
    {{
        let mut guard = InlineDoorbellGuard::new(&rt);
        rt.direct_publish(guard.state_mut(), Engine::Compute, 0x102, true).unwrap();
        assert_eq!(rt.held_leases(), 1);
        rt.direct_publish(guard.state_mut(), Engine::Compute, 0x102, true).unwrap();
        assert_eq!(rt.held_leases(), 1, "matching deferred doorbell must not leak second lease");
        rt.direct_publish(guard.state_mut(), Engine::Compute, 0x102, false).unwrap();
        assert_eq!(rt.held_leases(), 0, "matching final ring must release deferred lease");
        guard.flush().unwrap();
        rt.direct_publish(guard.state_mut(), Engine::Render, 0x100, true).unwrap();
        assert_eq!(rt.held_leases(), 1);
        rt.direct_publish(guard.state_mut(), Engine::Render, 0x100, false).unwrap();
        guard.flush().unwrap();
    }}
    assert_eq!(rt.rings(), vec![0x102, 0x100]);
    assert_eq!(rt.ring_leases(), vec![2, 2], "matching pending lease must remain held across port.notify()");
    assert_eq!(rt.held_leases(), 0);

    // 2. Drop of InlineDoorbellGuard flushes deferred doorbell once and releases lease.
    let rt = RuntimeBackend::new();
    {{
        let mut guard = InlineDoorbellGuard::new(&rt);
        rt.direct_publish(guard.state_mut(), Engine::Compute, 0x102, true).unwrap();
        assert_eq!(rt.rings(), Vec::<u64>::new());
        assert_eq!(rt.held_leases(), 1);
    }}
    assert_eq!(rt.rings(), vec![0x102]);
    assert_eq!(rt.held_leases(), 0);

    // 3. Mismatched message on immediate ring flushes older pending doorbell strictly BEFORE newer.
    let rt = RuntimeBackend::new();
    {{
        let mut guard = InlineDoorbellGuard::new(&rt);
        rt.direct_publish(guard.state_mut(), Engine::Render, 0x100, true).unwrap();
        rt.direct_publish(guard.state_mut(), Engine::Render, 0x104, false).unwrap();
        guard.flush().unwrap();
    }}
    assert_eq!(rt.rings(), vec![0x100, 0x104], "older deferred doorbell must ring before newer mismatched doorbell");
    assert_eq!(rt.held_leases(), 0);

    // 3b. Mismatched message on defer also flushes older pending doorbell before recording newer.
    let rt = RuntimeBackend::new();
    {{
        let mut guard = InlineDoorbellGuard::new(&rt);
        rt.direct_publish(guard.state_mut(), Engine::Compute, 0x102, true).unwrap();
        rt.direct_publish(guard.state_mut(), Engine::Compute, 0x106, true).unwrap();
        assert_eq!(rt.rings(), vec![0x102]);
        assert_eq!(rt.held_leases(), 1);
        guard.flush().unwrap();
    }}
    assert_eq!(rt.rings(), vec![0x102, 0x106]);
    assert_eq!(rt.held_leases(), 0);

    // 4. Stale generation or recovery suppresses notify while still releasing lease.
    let rt = RuntimeBackend::new();
    {{
        let mut guard = InlineDoorbellGuard::new(&rt);
        rt.direct_publish(guard.state_mut(), Engine::Compute, 0x102, true).unwrap();
        rt.shared.port.as_ref().unwrap().generation.set(2);
        guard.flush().unwrap();
    }}
    assert_eq!(rt.rings(), Vec::<u64>::new());
    assert_eq!(rt.held_leases(), 0);

    // 5. Notify failure marks device lost, surfaces through flush(), and releases lease.
    let rt = RuntimeBackend::new();
    {{
        let mut guard = InlineDoorbellGuard::new(&rt);
        rt.direct_publish(guard.state_mut(), Engine::Render, 0x100, true).unwrap();
        rt.shared.port.as_ref().unwrap().fail_notify.set(true);
        assert_eq!(guard.flush(), Err(EIO));
    }}
    assert!(rt.shared.lost.get());
    assert_eq!(rt.held_leases(), 0);

    // 6. Internal flush_inline_doorbell_now() releases held lease against a closed Gate
    //    before rollback `Gate::enter(false)` AND latches EIO for InlineDoorbellGuard::flush().
    let rt = RuntimeBackend::new();
    {{
        let mut guard = InlineDoorbellGuard::new(&rt);
        rt.direct_publish(guard.state_mut(), Engine::Compute, 0x102, true).unwrap();
        assert_eq!(rt.held_leases(), 1);
        rt.gate.close();
        assert!(!rt.gate.reopen());
        rt.shared.port.as_ref().unwrap().fail_notify.set(true);
        rt.flush_inline_doorbell_now(guard.state_mut());
        assert_eq!(rt.held_leases(), 0);
        assert!(rt.gate.reopen());
        let rollback_lease = rt.gate.enter(false).unwrap();
        drop(rollback_lease);
        assert_eq!(guard.flush(), Err(EIO));
        assert_eq!(guard.flush(), Ok(()));
    }}
    assert!(rt.shared.lost.get());
    assert_eq!(rt.held_leases(), 0);

    // 7. Simultaneous pending Render + Compute doorbells flush in FIFO order and
    //    release BOTH leases even when the first notify fails.
    let rt = RuntimeBackend::new();
    {{
        let mut guard = InlineDoorbellGuard::new(&rt);
        rt.direct_publish(guard.state_mut(), Engine::Render, 0x100, true).unwrap();
        rt.direct_publish(guard.state_mut(), Engine::Compute, 0x102, true).unwrap();
        assert_eq!(rt.held_leases(), 2);
        assert_eq!(rt.rings(), Vec::<u64>::new());
        guard.flush().unwrap();
    }}
    assert_eq!(rt.rings(), vec![0x100, 0x102]);
    assert_eq!(rt.held_leases(), 0);

    let rt = RuntimeBackend::new();
    {{
        let mut guard = InlineDoorbellGuard::new(&rt);
        rt.direct_publish(guard.state_mut(), Engine::Render, 0x100, true).unwrap();
        rt.direct_publish(guard.state_mut(), Engine::Compute, 0x102, true).unwrap();
        assert_eq!(rt.held_leases(), 2);
        rt.shared.port.as_ref().unwrap().fail_notify.set(true);
        assert_eq!(guard.flush(), Err(EIO));
    }}
    assert_eq!(rt.held_leases(), 0);
}}
'''


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--mutation', choices=MUTATIONS)
    args = parser.parse_args()
    src = build_harness(args.mutation)
    with tempfile.TemporaryDirectory(prefix='g17-inline-db-') as td:
        rs = Path(td) / 'test.rs'
        exe = Path(td) / 'test'
        rs.write_text(src)
        rustc = os.environ.get('RUSTC', 'rustc')
        subprocess.run([rustc, '--edition=2021', str(rs), '-o', str(exe)], check=True)
        res = subprocess.run([str(exe)])
        sys.exit(res.returncode)


if __name__ == '__main__':
    main()
