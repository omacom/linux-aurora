#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Host test: vacate idle open compute pools under lower-VA pressure and after idle expiry.

Extracts production `shareable_vacate_candidate()` from `g17/queue/compute.rs`
and `vacate_shareable_compute_pool()` / `vacate_idle_open_compute_pools()` from
`g17/runtime.rs`, compiles them against host stubs, and verifies:
- Under lower-VA pressure with zero closed (`reusable`) compute queues,
  `vacate_shareable_compute_pool()` picks the oldest idle open compute queue
  (`min(last_published)`), detaches it via `share_idle()`, and publishes
  `FreeListRelease` via `vacate()`.
- Respects all safety guards: `vacancy_pending()`, `exclude_owner`,
  `context.compute_claimed()`, `kill_unfinished()`, `teardown.releasing()`,
  and sibling-before-primary (`owner_has_sibling()`).
- `vacate_idle_open_compute_pools()` tracks per-slot `(since, last_published)`,
  restarts the wait when `last_published` advances, vacates idle open queues
  after `COMPUTE_OPEN_IDLE_NS` (30 s) up to `budget`, and skips claimed/busy queues.
- Verifies production wiring in `reclaim_capacity()`, `reclaim_render_capacity()`,
  `service_compute_pools()`, and `run_runtime_events()` (post-`deferred.finish()`
  channels/renders wake).
"""
import argparse
import os
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(os.environ.get(
    'G17_ROOT',
    Path(__file__).resolve().parents[2] / 'drivers/gpu/drm/asahi/g17',
))


def extract_block(source, signature):
    assert source.count(signature) == 1, signature
    start = source.index(signature)
    opening = source.index('{', start)
    depth = 1
    end = opening + 1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[start:end]


def check_wiring(runtime_src, submit_src, events_src, mutation=None):
    reclaim_cap = extract_block(runtime_src, '    fn reclaim_capacity(')
    reclaim_render = extract_block(submit_src, '    pub(super) fn reclaim_render_capacity(')
    service_pools = extract_block(runtime_src, '    pub(in crate::g17) fn service_compute_pools(')
    run_events = extract_block(events_src, '    pub(in crate::g17) fn run_runtime_events(')

    if mutation == 'skip-pressure-vacate':
        reclaim_cap = reclaim_cap.replace('vacate_shareable_compute_pool', 'noop')
    elif mutation == 'skip-idle-open-vacate':
        service_pools = service_pools.replace('vacate_idle_open_compute_pools', 'noop')

    finish_pos = run_events.index('deferred.finish();')
    after_finish = run_events[finish_pos:]
    checks = [
        ('if pools && published == 0 {' in reclaim_cap and 'vacate_shareable_compute_pool' in reclaim_cap,
         'reclaim_capacity must vacate an idle open compute pool under lower-VA pressure'),
        ('vacate_shareable_compute_pool' in reclaim_render,
         'reclaim_render_capacity must vacate an idle open compute pool under lower-VA pressure'),
        ('vacate_idle_open_compute_pools' in service_pools,
         'service_compute_pools must expire idle open compute pools'),
        ('self.channels.notify();' in after_finish and 'self.renders.notify();' in after_finish,
         'run_runtime_events must notify channels and renders after deferred.finish() frees lower backing'),
    ]
    for ok, msg in checks:
        if not ok:
            print(f'Assertion failed: {msg}', file=sys.stderr)
            sys.exit(1)


def build_fixture(compute_src, runtime_src, mutation=None):
    cand_fn = extract_block(compute_src, '    pub(crate) fn shareable_vacate_candidate(')
    pressure_fn = extract_block(runtime_src, '    pub(super) fn vacate_shareable_compute_pool(')
    idle_fn = extract_block(runtime_src, '    pub(super) fn vacate_idle_open_compute_pools(')

    if mutation == 'skip-claimed-guard':
        cand_fn = cand_fn.replace(
            '&& !self.context().is_some_and(|context| context.compute_claimed())', ''
        )
    elif mutation == 'skip-kill-guard':
        cand_fn = cand_fn.replace('&& !self.kill_unfinished()', '')
    elif mutation == 'skip-channel-error-guard':
        replaced = cand_fn.replace('&& !self.channel_error', '')
        assert replaced != cand_fn, 'skip-channel-error-guard had no effect'
        cand_fn = replaced
    elif mutation == 'skip-config-guard':
        replaced = cand_fn.replace('&& self.configuration.is_none()', '')
        assert replaced != cand_fn, 'skip-config-guard had no effect'
        cand_fn = replaced
    elif mutation == 'ignore-vacancy-pending':
        pressure_fn = pressure_fn.replace('.any(|queue| queue.vacancy_pending())', '.any(|_| false)')
    elif mutation == 'ignore-idle-timeout':
        idle_fn = idle_fn.replace(
            'if published >= budget || now.saturating_sub(since) < COMPUTE_OPEN_IDLE_NS {',
            'if published >= budget {',
        )
    elif mutation == 'propagate-ebusy-pressure':
        replaced = pressure_fn.replace(
            'Err(error) if error == EAGAIN || error == EBUSY => Ok(0),',
            'Err(error) if error == EAGAIN => Ok(0),',
        )
        assert replaced != pressure_fn, 'propagate-ebusy-pressure had no effect'
        pressure_fn = replaced
    elif mutation == 'propagate-ebusy-idle':
        replaced = idle_fn.replace(
            '                Err(error) if error == EBUSY => {\n'
            '                    self.compute_pool_idle[slot] = (0, 0);\n'
            '                    continue;\n'
            '                }\n',
            '',
        )
        assert replaced != idle_fn, 'propagate-ebusy-idle had no effect'
        idle_fn = replaced
    elif mutation == 'skip-recheck-pressure':
        replaced = pressure_fn.replace(
            '        if !queue.shareable_vacate_candidate() || queue.owner() == exclude_owner {\n'
            '            return Ok(0);\n'
            '        }\n',
            '',
        )
        assert replaced != pressure_fn, 'skip-recheck-pressure had no effect'
        pressure_fn = replaced
    elif mutation == 'skip-recheck-idle':
        replaced = idle_fn.replace(
            'if !queue.shareable_vacate_candidate() || !queue.share_idle()? {',
            'if !queue.share_idle()? {',
        )
        assert replaced != idle_fn, 'skip-recheck-idle had no effect'
        idle_fn = replaced
    elif mutation is not None:
        raise ValueError(f'unknown mutation {mutation!r}')

    cand_fn = cand_fn.replace('pub(crate) ', '')
    pressure_fn = pressure_fn.replace('pub(super) ', '').replace('super::initdata::InitData', 'InitData')
    idle_fn = idle_fn.replace('pub(super) ', '').replace('super::initdata::InitData', 'InitData')

    return f'''
#![allow(dead_code)]
use std::cell::{{Cell, RefCell, RefMut}};
use std::sync::atomic::{{AtomicBool, Ordering}};
use std::sync::Arc;

type Result<T = ()> = std::result::Result<T, i32>;
const EIO: i32 = -5;
const EAGAIN: i32 = -11;
const EBUSY: i32 = -16;
const COMPUTE_OPEN_IDLE_NS: u64 = 30_000_000_000;

struct InitData;

struct Context {{
    claimed: AtomicBool,
    releasing: bool,
}}
impl Context {{
    fn compute_claimed(&self) -> bool {{ self.claimed.load(Ordering::Relaxed) }}
}}

struct Teardown;
impl Teardown {{
    fn releasing(&self, ctx: &Arc<Context>) -> bool {{ ctx.releasing }}
}}

struct Pool {{ populated: bool }}
impl Pool {{
    fn populated(&self) -> bool {{ self.populated }}
}}

struct Queue {{
    qid: u8,
    owner: Option<u64>,
    primary: bool,
    shareable: bool,
    pool: Pool,
    channel_error: bool,
    configuration: Option<()>,
    needs_fresh_backing: bool,
    kill_unfinished: bool,
    vacancy_pending: bool,
    last_published: u64,
    context: Option<Arc<Context>>,
    vacated: bool,
    eagain_on_vacate: bool,
    ebusy_on_vacate: bool,
}}
impl Queue {{
    fn new(qid: u8, owner: u64, last_published: u64, claimed: bool) -> Self {{
        Self {{
            qid,
            owner: Some(owner),
            primary: true,
            shareable: true,
            pool: Pool {{ populated: true }},
            channel_error: false,
            configuration: None,
            needs_fresh_backing: false,
            kill_unfinished: false,
            vacancy_pending: false,
            last_published,
            context: Some(Arc::new(Context {{ claimed: AtomicBool::new(claimed), releasing: false }})),
            vacated: false,
            eagain_on_vacate: false,
            ebusy_on_vacate: false,
        }}
    }}
    fn qid(&self) -> u8 {{ self.qid }}
    fn owner(&self) -> Option<u64> {{ self.owner }}
    fn is_primary(&self) -> bool {{ self.primary }}
    fn shareable(&self) -> bool {{ self.shareable && self.owner.is_some() && !self.vacated }}
    fn kill_unfinished(&self) -> bool {{ self.kill_unfinished }}
    fn vacancy_pending(&self) -> bool {{ self.vacancy_pending }}
    fn last_published(&self) -> u64 {{ self.last_published }}
    fn context(&self) -> Option<&Arc<Context>> {{ self.context.as_ref() }}
    fn share_idle(&mut self) -> Result<bool> {{
        if !self.shareable() {{ return Ok(false); }}
        self.owner = None;
        self.shareable = false;
        Ok(true)
    }}
    fn vacate(&mut self, _init: &InitData) -> Result {{
        if self.eagain_on_vacate {{ return Err(EAGAIN); }}
        if self.ebusy_on_vacate {{ return Err(EBUSY); }}
        self.vacated = true;
        self.vacancy_pending = true;
        self.pool.populated = false;
        Ok(())
    }}
    {cand_fn}
}}

struct ComputeSlot(RefCell<Option<Queue>>);
impl ComputeSlot {{
    fn as_deref(&self) -> Option<RefMut<'_, Queue>> {{
        let guard = self.0.try_borrow_mut().expect("deadlock: re-entrant ComputeSlot lock!");
        RefMut::filter_map(guard, |opt| opt.as_mut()).ok()
    }}
    fn as_deref_mut(&mut self) -> Option<RefMut<'_, Queue>> {{
        self.as_deref()
    }}
}}
struct Entry {{ queue: ComputeSlot }}
impl Entry {{
    fn new(q: Queue) -> Self {{ Self {{ queue: ComputeSlot(RefCell::new(Some(q))) }} }}
}}

struct Registry {{
    compute: Vec<Option<Entry>>,
    teardown: Teardown,
    compute_pool_idle: Vec<(u64, u64)>,
    claim_on_sibling_check: Cell<Option<u64>>,
}}
impl Registry {{
    fn new(queues: Vec<Queue>) -> Self {{
        let n = queues.len();
        Self {{
            compute: queues.into_iter().map(|q| Some(Entry::new(q))).collect(),
            teardown: Teardown,
            compute_pool_idle: vec![(0, 0); n],
            claim_on_sibling_check: Cell::new(None),
        }}
    }}
    fn compute_queue_mut(&mut self, qid: u8) -> Option<RefMut<'_, Queue>> {{
        self.compute.iter().flatten().filter_map(|e| e.queue.as_deref()).find(|q| q.qid == qid)
    }}
    fn owner_has_sibling(&self, owner: u64) -> bool {{
        if self.claim_on_sibling_check.get() == Some(owner) {{
            self.claim_on_sibling_check.set(None);
            for q in self.compute.iter().flatten().filter_map(|e| e.queue.as_deref()) {{
                if q.owner == Some(owner) {{
                    if let Some(ctx) = q.context() {{
                        ctx.claimed.store(true, Ordering::Relaxed);
                    }}
                }}
            }}
        }}
        self.compute.iter().flatten().filter_map(|e| e.queue.as_deref())
            .any(|q| q.owner == Some(owner) && !q.primary)
    }}
    {pressure_fn}
    {idle_fn}
}}

fn main() {{
    let init = InitData;

    // 1. Pressure reclaim picks oldest eligible idle open queue, skipping
    //    claimed/killed/channel_error/configuring/needs_fresh_backing/excluded/teardown.
    {{
        let mut q_claimed = Queue::new(10, 1, 1, true); // oldest but compute_claimed -> must skip
        let mut q_killed = Queue::new(11, 2, 2, false);
        q_killed.kill_unfinished = true; // kill in flight -> must skip
        let mut q_cherr = Queue::new(16, 8, 2, false);
        q_cherr.channel_error = true; // channel error ack pending -> must keep owner & backing
        let mut q_cfg = Queue::new(17, 9, 2, false);
        q_cfg.configuration = Some(()); // configuration in flight -> must skip
        let mut q_fresh = Queue::new(18, 10, 2, false);
        q_fresh.needs_fresh_backing = true; // needs fresh backing -> must skip
        let mut q_teardown = Queue::new(12, 3, 3, false);
        q_teardown.context = Some(Arc::new(Context {{ claimed: AtomicBool::new(false), releasing: true }}));
        let q_excluded = Queue::new(13, 4, 4, false); // exclude_owner = Some(4)
        let q_oldest_ok = Queue::new(14, 5, 10, false); // oldest eligible -> MUST be chosen
        let q_newer_ok = Queue::new(15, 6, 20, false);
        let mut reg = Registry::new(vec![
            q_claimed, q_killed, q_cherr, q_cfg, q_fresh, q_teardown, q_excluded, q_oldest_ok, q_newer_ok,
        ]);

        assert_eq!(reg.vacate_shareable_compute_pool(&init, Some(4)).unwrap(), 1);
        assert!(reg.compute_queue_mut(14).unwrap().vacated, "oldest eligible queue 14 must be vacated");
        assert!(!reg.compute_queue_mut(10).unwrap().vacated, "claimed queue 10 must not be vacated");
        assert!(!reg.compute_queue_mut(11).unwrap().vacated, "kill-unfinished queue 11 must not be vacated");
        assert!(!reg.compute_queue_mut(16).unwrap().vacated, "channel_error queue 16 must not be vacated");
        assert_eq!(reg.compute_queue_mut(16).unwrap().owner, Some(8), "channel_error queue must keep owner");
        assert!(!reg.compute_queue_mut(17).unwrap().vacated, "configuring queue 17 must not be vacated");
        assert_eq!(reg.compute_queue_mut(17).unwrap().owner, Some(9), "configuring queue must keep owner");
        assert!(!reg.compute_queue_mut(18).unwrap().vacated, "needs_fresh_backing queue 18 must not be vacated");
        assert!(!reg.compute_queue_mut(12).unwrap().vacated, "teardown queue 12 must not be vacated");
        assert!(!reg.compute_queue_mut(13).unwrap().vacated, "excluded owner 4 must not be vacated");
        assert!(!reg.compute_queue_mut(15).unwrap().vacated, "only one queue vacated per pass");

        // Second call while qid 14 still has vacancy_pending() must return 0 (no release flood).
        assert_eq!(reg.vacate_shareable_compute_pool(&init, Some(4)).unwrap(), 0,
            "must not publish another release while vacancy_pending() is true");
    }}

    // 2. Sibling-before-primary: primary with sibling is skipped so sibling vacates first.
    {{
        let q_prim = Queue::new(20, 7, 1, false);
        let mut q_sib = Queue::new(21, 7, 50, false);
        q_sib.primary = false;
        let mut reg = Registry::new(vec![q_prim, q_sib]);
        assert_eq!(reg.vacate_shareable_compute_pool(&init, None).unwrap(), 1);
        assert!(reg.compute_queue_mut(21).unwrap().vacated, "sibling must vacate before primary");
        assert!(!reg.compute_queue_mut(20).unwrap().vacated, "primary with sibling must be spared");
    }}

    // 3. Steady-state idle expiry: 30s wait, resets on activity, respects budget & claimed guard.
    {{
        let q_idle = Queue::new(30, 10, 100, false);
        let q_active = Queue::new(31, 11, 200, false);
        let q_claimed = Queue::new(32, 12, 300, true);
        let mut reg = Registry::new(vec![q_idle, q_active, q_claimed]);

        // t = 1s: first observation arms idle timers, vacates nothing.
        assert_eq!(reg.vacate_idle_open_compute_pools(&init, 1_000_000_000, 4).unwrap(), 0);
        // t = 20s (< 30s): still within idle window, vacates nothing.
        assert_eq!(reg.vacate_idle_open_compute_pools(&init, 20_000_000_000, 4).unwrap(), 0);
        // Activity on q_active at t = 25s restarts its idle timer.
        reg.compute_queue_mut(31).unwrap().last_published = 201;
        assert_eq!(reg.vacate_idle_open_compute_pools(&init, 25_000_000_000, 4).unwrap(), 0);
        // t = 32s: q_idle exceeded 30s -> vacated; q_active only 7s idle -> kept; q_claimed -> kept.
        assert_eq!(reg.vacate_idle_open_compute_pools(&init, 32_000_000_000, 4).unwrap(), 1);
        assert!(reg.compute_queue_mut(30).unwrap().vacated, "q_idle must vacate after 30s");
        assert!(!reg.compute_queue_mut(31).unwrap().vacated, "q_active restarted its idle window");
        assert!(!reg.compute_queue_mut(32).unwrap().vacated, "q_claimed must not vacate");
        // t = 60s: q_active now idle 35s -> vacates.
        assert_eq!(reg.vacate_idle_open_compute_pools(&init, 60_000_000_000, 4).unwrap(), 1);
        assert!(reg.compute_queue_mut(31).unwrap().vacated, "q_active must vacate once idle 30s");
    }}

    // 4. Transient EBUSY from vacate() is treated as a transient miss, never propagated.
    {{
        let mut q_busy = Queue::new(40, 15, 10, false);
        q_busy.ebusy_on_vacate = true;
        let mut reg = Registry::new(vec![q_busy]);
        assert_eq!(
            reg.vacate_shareable_compute_pool(&init, None),
            Ok(0),
            "pressure vacate must treat transient EBUSY as a miss"
        );
        assert!(!reg.compute_queue_mut(40).unwrap().vacated);
    }}
    {{
        let mut q_busy = Queue::new(41, 16, 10, false);
        q_busy.ebusy_on_vacate = true;
        let q_ok = Queue::new(42, 17, 20, false);
        let mut reg = Registry::new(vec![q_busy, q_ok]);
        assert_eq!(reg.vacate_idle_open_compute_pools(&init, 1_000_000_000, 4), Ok(0));
        assert_eq!(
            reg.vacate_idle_open_compute_pools(&init, 35_000_000_000, 4),
            Ok(1),
            "idle vacate must skip transient EBUSY and continue to remaining slots"
        );
        assert_eq!(reg.compute_pool_idle[0], (0, 0), "EBUSY slot must clear idle timer");
        assert!(!reg.compute_queue_mut(41).unwrap().vacated);
        assert!(reg.compute_queue_mut(42).unwrap().vacated);
    }}

    // 5. TOCTOU: concurrent ComputeClaim arriving after QueueGuard drop must abort share_idle().
    {{
        let q_race = Queue::new(50, 20, 10, false);
        let mut reg = Registry::new(vec![q_race]);
        reg.claim_on_sibling_check.set(Some(20));
        assert_eq!(
            reg.vacate_shareable_compute_pool(&init, None),
            Ok(0),
            "pressure vacate must re-check shareable_vacate_candidate() after reacquiring QueueGuard"
        );
        let q = reg.compute_queue_mut(50).unwrap();
        assert!(!q.vacated, "claimed queue must not be vacated after TOCTOU");
        assert_eq!(q.owner, Some(20), "claimed queue must not be detached by share_idle()");
    }}
    {{
        let q_race = Queue::new(51, 21, 10, false);
        let mut reg = Registry::new(vec![q_race]);
        assert_eq!(reg.vacate_idle_open_compute_pools(&init, 1_000_000_000, 4), Ok(0));
        reg.claim_on_sibling_check.set(Some(21));
        assert_eq!(
            reg.vacate_idle_open_compute_pools(&init, 35_000_000_000, 4),
            Ok(0),
            "idle vacate must re-check shareable_vacate_candidate() after reacquiring QueueGuard"
        );
        assert_eq!(reg.compute_pool_idle[0], (0, 0), "TOCTOU abort must clear idle timer");
        let q = reg.compute_queue_mut(51).unwrap();
        assert!(!q.vacated, "claimed queue must not be vacated after TOCTOU");
        assert_eq!(q.owner, Some(21), "claimed queue must not be detached by share_idle()");
    }}

    println!("PASS g17-idle-open-compute-vacate-tests");
}}
'''


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        '--mutation',
        choices=(
            'skip-claimed-guard',
            'skip-kill-guard',
            'skip-channel-error-guard',
            'skip-config-guard',
            'ignore-vacancy-pending',
            'ignore-idle-timeout',
            'skip-pressure-vacate',
            'skip-idle-open-vacate',
            'propagate-ebusy-pressure',
            'propagate-ebusy-idle',
            'skip-recheck-pressure',
            'skip-recheck-idle',
        ),
    )
    args = parser.parse_args()

    compute_src = (ROOT / 'queue/compute.rs').read_text()
    runtime_src = (ROOT / 'runtime.rs').read_text()
    submit_src = (ROOT / 'runtime/render/submit.rs').read_text()
    events_src = (ROOT / 'runtime/events.rs').read_text()

    wiring_mut = args.mutation if args.mutation in ('skip-pressure-vacate', 'skip-idle-open-vacate') else None
    check_wiring(runtime_src, submit_src, events_src, wiring_mut)
    if wiring_mut is not None:
        return

    src = build_fixture(compute_src, runtime_src, args.mutation)
    with tempfile.TemporaryDirectory(prefix='g17-idle-open-compute-') as tmp:
        rs = Path(tmp) / 'test.rs'
        exe = Path(tmp) / 'test'
        rs.write_text(src)
        subprocess.run(
            [os.environ.get('RUSTC', 'rustc'), '--edition=2021', str(rs), '-o', str(exe)],
            check=True,
        )
        rc = subprocess.run([str(exe)]).returncode
        if rc != 0:
            sys.exit(rc)


if __name__ == '__main__':
    main()
