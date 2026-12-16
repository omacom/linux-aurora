#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Host tests for G17 bounded synchronous render early publication + RtScheduler tail.

Compiles production `MAX_INLINE_RENDERS_PER_SUBMIT`, `RenderEarlyBudget`,
`render_early_budget_tests` (`queue/mod.rs`), and `InlineDoorbellBackend` /
`InlineDoorbellGuard` (`job.rs`), alongside structural checks on
`Queue::submit()`, `Queue::enqueue()`, and `Scheduler::uses_rt_scheduler()` /
`Scheduler::enqueue()`, to verify:
1. 1- and 2-render submits stay completely synchronous (`early == total`,
   immediate doorbell rings, zero RtScheduler tail wakeups).
2. Multi-render submits (5 and 11 renders) publish only the head K=2 renders
   synchronously, flush head doorbells before queuing tail renders, skip
   `try_render_early()` for tail renders 3..N, wake RtScheduler, and drain
   the tail in strict FIFO / prior_vdm / fence completion order.
3. `Fallback` on render #1 immediately stops probing `try_render_early()` for
   renders #2..N in the same submit, flushes pending doorbells, and drains
   1..N in FIFO order.
4. Interleaved `R -> C -> R` batches preserve strict cross-engine dependency
   and FIFO ordering (`R3` queued forces dependent `C1` to wait on
   `R3.scheduled`, and `R4` behind both `R3` and `C1.scheduled`), keep
   Compute uncapped, and flush any deferred Compute doorbell before queuing
   a tail render.
5. Queues without `RtScheduler` (`uses_rt_scheduler == false`) preserve exact
   unbounded synchronous `try_render_early()` and doorbell coalescing behavior.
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
    'drop-rt-gate',
    'drop-budget-cap',
    'drop-fallback-stop',
    'cap-compute',
    'defer-last-inline-head',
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

    const_line = [
        line
        for line in queue_src.splitlines()
        if line.startswith('const MAX_INLINE_RENDERS_PER_SUBMIT:')
    ]
    assert len(const_line) == 1, 'MAX_INLINE_RENDERS_PER_SUBMIT missing'
    budget_const = const_line[0]
    budget_struct = item(queue_src, 'struct RenderEarlyBudget')
    budget_impl = item(queue_src, 'impl RenderEarlyBudget')
    kunit_mod = item(queue_src, 'mod render_early_budget_tests')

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

    uses_rt_fn = item(job_src, 'pub(crate) fn uses_rt_scheduler(&self) -> bool')
    sched_enqueue_fn = item(job_src, 'pub(crate) fn enqueue(')
    queue_enqueue_fn = item(queue_src, '    fn enqueue(')
    submit_fn = item(queue_src, '    fn submit(\n        &mut self,\n        _reg_data:')

    if mutation == 'drop-rt-gate':
        needle = 'if uses_rt_scheduler {\n                Some(MAX_INLINE_RENDERS_PER_SUBMIT)\n            } else {\n                None\n            }'
        assert needle in budget_impl
        budget_impl = budget_impl.replace(
            needle, 'Some(MAX_INLINE_RENDERS_PER_SUBMIT)', 1
        )
    elif mutation == 'drop-budget-cap':
        needle = '*left = left.saturating_sub(1);'
        assert needle in budget_impl
        budget_impl = budget_impl.replace(needle, 'let _ = left;', 1)
    elif mutation == 'drop-fallback-stop':
        needle = 'self.stopped = true;'
        assert needle in budget_impl
        budget_impl = budget_impl.replace(needle, '', 1)
    elif mutation == 'cap-compute':
        needle = 'if engine != Some(Engine::Render) {'
        assert needle in budget_impl
        budget_impl = budget_impl.replace(needle, 'if engine.is_none() {', 1)
        needle2 = 'Some(Engine::Render) => match self.remaining {'
        assert budget_impl.count(needle2) == 2
        budget_impl = budget_impl.replace(
            needle2, 'Some(Engine::Render | Engine::Compute) => match self.remaining {'
        )
    elif mutation == 'defer-last-inline-head':
        needle = 'Some(left) => !self.stopped && left > 1,'
        assert needle in budget_impl
        budget_impl = budget_impl.replace(needle, 'Some(_) => !self.stopped,', 1)

    uses_rt_ok = 'self.rt.is_some()' in uses_rt_fn
    queue_submit_ok = ordered_ok(
        submit_fn,
        'let mut render_early = RenderEarlyBudget::new(',
        'self.render',
        'Scheduler::uses_rt_scheduler',
        'render_early.has_later_inline(Some(engine), remaining[engine.index()])',
        'let allow_early = render_early.allow_early(engine);',
        'let defer_doorbell = job::InlineDoorbellGuard::<B>::should_defer(',
        'allow_early,',
        'render_early.note_result(engine, inline_published);',
        'if !inline_published {',
        'doorbells.flush()?;',
        'doorbells.flush()?;',
    )
    queue_enqueue_ok = ordered_ok(
        queue_enqueue_fn,
        'allow_early: bool,',
        'let early = dependencies.is_empty();',
        '.enqueue(packet, dependencies, early && allow_early, publication, doorbells, defer_doorbell)?;',
    )
    sched_rt_ok = ordered_ok(
        sched_enqueue_fn,
        'if let Some(rt) = &self.rt {',
        'let inline = early',
        '.try_early(&packet, doorbells.state_mut(), defer_doorbell);',
        'if !inline {',
        'doorbells.flush_now();',
        'self.backend.count_backlog(&packet);',
        'q.entries.push_within_capacity(Some(entry))',
        'asahi_g17_rt_sub_queue(sub)',
    )

    def adapt(code: str) -> str:
        return (
            code.replace('pub(crate) ', '')
            .replace('pub(super) ', '')
            .replace('super::Engine', 'Engine')
        )

    kunit_adapted = (
        kunit_mod.replace('#[test]\n    fn ', 'pub(super) fn ')
        .replace(
            'use crate::g17::job::{InlineDoorbellBackend, InlineDoorbellGuard};',
            'use super::{InlineDoorbellBackend, InlineDoorbellGuard};',
        )
        .replace('use kernel::prelude::*;', 'use super::Result;')
    )

    return f'''
#![allow(dead_code)]
use std::cell::RefCell;
use std::collections::VecDeque;

type Error = i32;
type Result<T = ()> = std::result::Result<T, Error>;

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

{adapt(backend_trait)}
{adapt(guard_struct)}
{adapt(guard_impl)}
{adapt(guard_drop)}

{budget_const}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
{budget_struct}
{budget_impl}

{kunit_adapted}

#[derive(Clone, Copy, Debug)]
struct Cmd {{
    id: u32,
    engine: Engine,
    /// Cross-engine logical dependency on an earlier command's index in the batch.
    cross_dep: Option<usize>,
    /// Prior same-engine command id (e.g. prior_vdm) that must publish before this one.
    prior_same: Option<u32>,
}}

#[derive(Default)]
struct DoorbellState {{
    pending: [bool; 2],
    order: Vec<Engine>,
}}

struct SimBackend {{
    uses_rt: bool,
    fail_render_early_at: Option<u32>,
    rings: RefCell<Vec<(Engine, &'static str)>>,
    try_early_calls: RefCell<[usize; 2]>,
    published: RefCell<Vec<u32>>,
    rt_queues: RefCell<[VecDeque<(Cmd, Vec<u32>)>; 2]>,
    rt_wakeups: RefCell<[usize; 2]>,
    backlog: RefCell<[usize; 2]>,
}}

impl SimBackend {{
    fn new(uses_rt: bool, fail_render_early_at: Option<u32>) -> Self {{
        Self {{
            uses_rt,
            fail_render_early_at,
            rings: RefCell::new(Vec::new()),
            try_early_calls: RefCell::new([0; 2]),
            published: RefCell::new(Vec::new()),
            rt_queues: RefCell::new([VecDeque::new(), VecDeque::new()]),
            rt_wakeups: RefCell::new([0; 2]),
            backlog: RefCell::new([0; 2]),
        }}
    }}

    fn try_early(
        &self,
        cmd: Cmd,
        db: &mut DoorbellState,
        defer_doorbell: bool,
    ) -> bool {{
        let idx = cmd.engine.index();
        self.try_early_calls.borrow_mut()[idx] += 1;
        if self.backlog.borrow()[idx] != 0 {{
            return false;
        }}
        if cmd.engine == Engine::Render && self.fail_render_early_at == Some(cmd.id) {{
            return false;
        }}
        // Verify causal order: prior same-engine and cross-engine deps must already be published.
        let pub_list = self.published.borrow();
        if let Some(p) = cmd.prior_same {{
            assert!(pub_list.contains(&p), "out-of-order inline publish: {{}} before prior {{}}", cmd.id, p);
        }}
        drop(pub_list);
        self.published.borrow_mut().push(cmd.id);
        if defer_doorbell {{
            if !db.pending[idx] {{
                db.pending[idx] = true;
                db.order.push(cmd.engine);
            }}
        }} else {{
            db.pending[idx] = false;
            db.order.retain(|&e| e != cmd.engine);
            self.rings.borrow_mut().push((cmd.engine, "immediate"));
        }}
        true
    }}

    fn submit(&self, cmds: &[Cmd]) -> (usize, usize) {{
        let mut doorbells = InlineDoorbellGuard::new(self);
        let mut remaining = [0usize; 2];
        for c in cmds {{
            remaining[c.engine.index()] += 1;
        }}
        let mut started = [false; 2];
        let mut render_early = RenderEarlyBudget::new(self.uses_rt);
        let mut inline_published_flags = vec![false; cmds.len()];
        let mut early_renders = 0usize;
        let mut queued_renders = 0usize;

        for (i, &cmd) in cmds.iter().enumerate() {{
            let engine = Some(cmd.engine);
            remaining[cmd.engine.index()] -= 1;
            let has_later_same_engine =
                render_early.has_later_inline(engine, remaining[cmd.engine.index()]);
            let allow_early = render_early.allow_early(engine);
            let defer_doorbell =
                InlineDoorbellGuard::<Self>::should_defer(started, engine, has_later_same_engine);

            // Mirror EnqueueOrdering::build: an unpublished cross-engine producer adds its
            // scheduled fence to `dependencies`.
            let mut deps = Vec::new();
            if let Some(dep_idx) = cmd.cross_dep {{
                if !inline_published_flags[dep_idx] {{
                    deps.push(cmds[dep_idx].id);
                }}
            }}
            let early = deps.is_empty();
            let inline = early && allow_early && self.try_early(cmd, doorbells.state_mut(), defer_doorbell);
            if !inline {{
                doorbells.flush_now();
                assert!(
                    !doorbells.state_mut().pending[0] && !doorbells.state_mut().pending[1],
                    "pending doorbell must be flushed before queueing to scheduler"
                );
                self.backlog.borrow_mut()[cmd.engine.index()] += 1;
                self.rt_queues.borrow_mut()[cmd.engine.index()].push_back((cmd, deps));
                self.rt_wakeups.borrow_mut()[cmd.engine.index()] += 1;
            }}
            inline_published_flags[i] = inline;
            if cmd.engine == Engine::Render {{
                if inline {{
                    early_renders += 1;
                }} else {{
                    queued_renders += 1;
                }}
            }}
            render_early.note_result(engine, inline);
            if !inline {{
                doorbells.flush().unwrap();
                started = [false; 2];
            }} else {{
                started[cmd.engine.index()] = has_later_same_engine;
            }}
        }}
        doorbells.flush().unwrap();
        (early_renders, queued_renders)
    }}

    /// Drain both engines' RtScheduler queues in FIFO order while respecting
    /// scheduled-fence dependencies, matching `RtInner::drain()`.
    fn drain_rt_schedulers(&self) {{
        loop {{
            let mut progressed = false;
            for idx in 0..2 {{
                let front = self.rt_queues.borrow()[idx].front().cloned();
                if let Some((cmd, deps)) = front {{
                    let deps_ready = {{
                        let pub_list = self.published.borrow();
                        deps.iter().all(|d| pub_list.contains(d))
                    }};
                    if deps_ready {{
                        self.rt_queues.borrow_mut()[idx].pop_front();
                        let pub_list = self.published.borrow();
                        if let Some(p) = cmd.prior_same {{
                            assert!(
                                pub_list.contains(&p),
                                "FIFO/prior_vdm violation: {{}} published before {{}}",
                                cmd.id,
                                p
                            );
                        }}
                        drop(pub_list);
                        self.published.borrow_mut().push(cmd.id);
                        self.backlog.borrow_mut()[idx] -= 1;
                        self.rings.borrow_mut().push((cmd.engine, "rt_worker"));
                        progressed = true;
                    }}
                }}
            }}
            if !progressed {{
                break;
            }}
        }}
        assert!(self.rt_queues.borrow()[0].is_empty(), "render RtScheduler deadlocked");
        assert!(self.rt_queues.borrow()[1].is_empty(), "compute RtScheduler deadlocked");
        assert_eq!(*self.backlog.borrow(), [0, 0]);
    }}
}}

impl InlineDoorbellBackend for SimBackend {{
    type InlineDoorbell = DoorbellState;
    fn begin_inline_doorbells(&self) -> DoorbellState {{
        DoorbellState::default()
    }}
    fn flush_inline_doorbell(&self, db: &mut DoorbellState) -> Result {{
        let order = core::mem::take(&mut db.order);
        for engine in order {{
            if db.pending[engine.index()] {{
                db.pending[engine.index()] = false;
                self.rings.borrow_mut().push((engine, "flush"));
            }}
        }}
        Ok(())
    }}
}}

fn render_chain(n: u32) -> Vec<Cmd> {{
    (1..=n)
        .map(|id| Cmd {{
            id,
            engine: Engine::Render,
            cross_dep: None,
            prior_same: (id > 1).then_some(id - 1),
        }})
        .collect()
}}

fn main() {{
    assert!({str(uses_rt_ok).lower()}, "Scheduler::uses_rt_scheduler must check self.rt.is_some()");
    assert!({str(queue_submit_ok).lower()}, "Queue::submit must enforce RenderEarlyBudget");
    assert!({str(queue_enqueue_ok).lower()}, "Queue::enqueue must gate scheduler early flag with allow_early");
    assert!({str(sched_rt_ok).lower()}, "Scheduler::enqueue must flush doorbells and wake RtScheduler on !inline");

    // Run production KUnit tests directly on host.
    render_early_budget_tests::small_render_submits_stay_synchronous();
    render_early_budget_tests::multi_render_submit_bounds_head_and_flushes_before_tail();
    render_early_budget_tests::fallback_on_first_render_stops_remaining_probes();
    render_early_budget_tests::without_rt_scheduler_keeps_unbounded_behavior();

    // 1. 1-render and 2-render submits stay completely synchronous with zero RtScheduler overhead.
    for n in [1u32, 2u32] {{
        let b = SimBackend::new(true, None);
        let (early, queued) = b.submit(&render_chain(n));
        assert_eq!(early, n as usize);
        assert_eq!(queued, 0);
        assert_eq!(b.try_early_calls.borrow()[0], n as usize);
        assert_eq!(b.rt_wakeups.borrow()[0], 0);
        assert_eq!(*b.published.borrow(), (1..=n).collect::<Vec<_>>());
        assert_eq!(b.rings.borrow().len(), n as usize);
        assert!(b.rings.borrow().iter().all(|(_, kind)| *kind == "immediate"));
    }}

    // 2. 5-render (render.shadow) and 11-render (render.postfx) submits publish K=2 head
    //    synchronously, flush doorbell immediately before queuing tail, skip try_render_early
    //    on tail 3..N, and drain tail in strict FIFO / prior_vdm order via RtScheduler.
    for n in [5u32, 11u32] {{
        let b = SimBackend::new(true, None);
        let (early, queued) = b.submit(&render_chain(n));
        assert_eq!(early, MAX_INLINE_RENDERS_PER_SUBMIT);
        assert_eq!(queued, n as usize - MAX_INLINE_RENDERS_PER_SUBMIT);
        assert_eq!(
            b.try_early_calls.borrow()[0],
            MAX_INLINE_RENDERS_PER_SUBMIT,
            "tail renders must not probe try_render_early"
        );
        // Before RtScheduler even runs, head renders 1..=K are already published AND doorbell-rung.
        assert_eq!(*b.published.borrow(), vec![1, 2]);
        assert_eq!(b.rings.borrow().len(), 2);
        assert!(b.rings.borrow().iter().all(|(_, kind)| *kind == "immediate"));
        assert!(b.rt_wakeups.borrow()[0] >= 1);
        b.drain_rt_schedulers();
        assert_eq!(*b.published.borrow(), (1..=n).collect::<Vec<_>>());
    }}

    // 3. Fallback on render #1 immediately stops probing try_render_early for renders #2..N.
    {{
        let b = SimBackend::new(true, Some(1));
        let (early, queued) = b.submit(&render_chain(11));
        assert_eq!(early, 0);
        assert_eq!(queued, 11);
        assert_eq!(
            b.try_early_calls.borrow()[0],
            1,
            "fallback on render #1 must stop probing renders #2..11"
        );
        assert!(b.published.borrow().is_empty());
        b.drain_rt_schedulers();
        assert_eq!(*b.published.borrow(), (1..=11).collect::<Vec<_>>());
    }}

    // 4a. Interleaved R1 -> C1 -> R2 -> R3 -> R4: Compute is not capped, head R1/R2 + C1 inline,
    //     tail R3/R4 queued in strict FIFO order.
    {{
        let b = SimBackend::new(true, None);
        let cmds = vec![
            Cmd {{ id: 1, engine: Engine::Render, cross_dep: None, prior_same: None }},
            Cmd {{ id: 2, engine: Engine::Compute, cross_dep: Some(0), prior_same: None }},
            Cmd {{ id: 3, engine: Engine::Render, cross_dep: Some(1), prior_same: Some(1) }},
            Cmd {{ id: 4, engine: Engine::Render, cross_dep: None, prior_same: Some(3) }},
            Cmd {{ id: 5, engine: Engine::Render, cross_dep: None, prior_same: Some(4) }},
        ];
        let (early, queued) = b.submit(&cmds);
        assert_eq!(early, 2);
        assert_eq!(queued, 2);
        assert_eq!(b.try_early_calls.borrow()[0], 2);
        assert_eq!(b.try_early_calls.borrow()[1], 1);
        assert_eq!(*b.published.borrow(), vec![1, 2, 3]);
        b.drain_rt_schedulers();
        assert_eq!(*b.published.borrow(), vec![1, 2, 3, 4, 5]);
    }}

    // 4b. Interleaved R1 -> R2 -> R3(queued) -> C1(dep R3) -> R4(dep C1, R3):
    //     C1 must wait on R3.scheduled (never overtake R3) and R4 waits behind both.
    {{
        let b = SimBackend::new(true, None);
        let cmds = vec![
            Cmd {{ id: 1, engine: Engine::Render, cross_dep: None, prior_same: None }},
            Cmd {{ id: 2, engine: Engine::Render, cross_dep: None, prior_same: Some(1) }},
            Cmd {{ id: 3, engine: Engine::Render, cross_dep: None, prior_same: Some(2) }},
            Cmd {{ id: 4, engine: Engine::Compute, cross_dep: Some(2), prior_same: None }},
            Cmd {{ id: 5, engine: Engine::Render, cross_dep: Some(3), prior_same: Some(3) }},
        ];
        let (early, queued) = b.submit(&cmds);
        assert_eq!(early, 2);
        assert_eq!(queued, 2);
        assert_eq!(*b.published.borrow(), vec![1, 2]);
        b.drain_rt_schedulers();
        assert_eq!(*b.published.borrow(), vec![1, 2, 3, 4, 5]);
    }}

    // 4c. Interleaved R1(fallback) -> C1(independent) -> R2:
    //     Render stops probing after R1 fallback, while independent Compute still publishes inline.
    {{
        let b = SimBackend::new(true, Some(1));
        let cmds = vec![
            Cmd {{ id: 1, engine: Engine::Render, cross_dep: None, prior_same: None }},
            Cmd {{ id: 2, engine: Engine::Compute, cross_dep: None, prior_same: None }},
            Cmd {{ id: 3, engine: Engine::Render, cross_dep: None, prior_same: Some(1) }},
        ];
        let (early, queued) = b.submit(&cmds);
        assert_eq!(early, 0);
        assert_eq!(queued, 2);
        assert_eq!(b.try_early_calls.borrow()[0], 1);
        assert_eq!(b.try_early_calls.borrow()[1], 1);
        assert_eq!(*b.published.borrow(), vec![2]);
        b.drain_rt_schedulers();
        assert_eq!(*b.published.borrow(), vec![2, 1, 3]);
    }}

    // 4d. Deferred Compute doorbell is flushed strictly before a tail Render queues.
    {{
        let b = SimBackend::new(true, None);
        let cmds = vec![
            Cmd {{ id: 1, engine: Engine::Render, cross_dep: None, prior_same: None }},
            Cmd {{ id: 2, engine: Engine::Compute, cross_dep: None, prior_same: None }},
            Cmd {{ id: 3, engine: Engine::Compute, cross_dep: None, prior_same: Some(2) }},
            Cmd {{ id: 4, engine: Engine::Render, cross_dep: None, prior_same: Some(1) }},
            Cmd {{ id: 5, engine: Engine::Render, cross_dep: None, prior_same: Some(4) }},
            Cmd {{ id: 6, engine: Engine::Compute, cross_dep: None, prior_same: Some(3) }},
        ];
        let (early, queued) = b.submit(&cmds);
        assert_eq!(early, 2);
        assert_eq!(queued, 1);
        // C2 deferred its doorbell, R2 rang Render immediately, then R3 (!inline) flushed C2.
        assert!(b.rings.borrow().iter().any(|(e, k)| *e == Engine::Compute && *k == "flush"));
        b.drain_rt_schedulers();
        assert_eq!(b.published.borrow().len(), 6);
    }}

    // 5. Queue without RtScheduler preserves exact unbounded inline + doorbell coalescing behavior.
    {{
        let b = SimBackend::new(false, None);
        let (early, queued) = b.submit(&render_chain(11));
        assert_eq!(early, 11);
        assert_eq!(queued, 0);
        assert_eq!(b.try_early_calls.borrow()[0], 11);
        assert_eq!(*b.published.borrow(), (1..=11).collect::<Vec<_>>());
        // First and last render ring immediately; middle 9 coalesce.
        assert_eq!(b.rings.borrow().len(), 2);
    }}

    println!("PASS g17 bounded early render publish tests");
}}
'''


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--mutation', choices=MUTATIONS)
    args = parser.parse_args()
    src = build_harness(args.mutation)
    with tempfile.TemporaryDirectory(prefix='g17-bounded-early-') as td:
        rs = Path(td) / 'test.rs'
        exe = Path(td) / 'test'
        rs.write_text(src)
        rustc = os.environ.get('RUSTC', 'rustc')
        subprocess.run([rustc, '--edition=2021', '-O', str(rs), '-o', str(exe)], check=True)
        res = subprocess.run([str(exe)])
        sys.exit(res.returncode)


if __name__ == '__main__':
    main()
