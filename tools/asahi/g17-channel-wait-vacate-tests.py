#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Host test: keep warm compute pools across channel-occupancy waits.

On G17 compute admission (`drivers/gpu/drm/asahi/g17/runtime.rs`):
- `rebind_compute() == Err(ENOSPC)` is a channel-occupancy or forced-giveback
  wait, not a backing-allocation failure. Passing `reclaim_backing = true`
  made `reclaim_capacity()` call `vacate_idle_pools(..., cap = 0, now, expiry = 0)`
  unconditionally, evicting unrelated warm idle compute pools (including on M5
  where `lower_window_short()` is always false) and keeping `vacancy_pending()`
  active across the global gate.
- Separating backing-pressure eviction from forced-release publication requires
  `rebind_compute()` to explicitly mark an undersized same-VM released or
  stolen pool via `require_fresh_backing()` (preferring foreign released pools
  first) so it drains cleanly when no fresh QID fits instead of stranding.

This test compiles production `compute_primary()`, `owner_has_sibling()`,
`compute_queue_mut()`, `give_back_foreign()`, `rebind_compute()`,
`bind_reusable()`, `vacate_idle_pools()`, and `reclaim_capacity()` from
`drivers/gpu/drm/asahi/g17/runtime.rs` against host stubs and verifies every
invariant plus six negative-control mutations.
"""
import argparse
import os
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
RUNTIME = ROOT / 'drivers/gpu/drm/asahi/g17/runtime.rs'


def item(source, signature):
    assert source.count(signature) == 1, signature
    start = source.index(signature)
    begin = source.index('{', start)
    depth, end = 1, begin + 1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[start:end]


MUTATIONS = {
    'evict-warm-on-occupancy-wait': (
        '                    firmware.queues.vacate_idle_pools(\n'
        '                        &firmware.init,\n'
        '                        usize::MAX,\n'
        '                        now_ns(),\n'
        '                        u64::MAX,\n'
        '                    )?',
        '                    firmware.queues.vacate_idle_pools(&firmware.init, 0, now_ns(), 0)?',
    ),
    'skip-forced-on-occupancy-wait': (
        '            if !firmware.render_control_backpressured() {',
        '            if reclaim_backing && !firmware.render_control_backpressured() {',
    ),
    'rebind-wait-reclaims-backing': (
        '                        // Channel-occupancy or forced-giveback wait, not a backing allocation\n'
        '                        // failure: publish any marked releases without evicting warm idle pools.\n'
        '                        drop(state);\n'
        '                        drop(lease);\n'
        '                        self.wait_channels(observed, admission, false, min_span)?;',
        '                        // Channel-occupancy or forced-giveback wait, not a backing allocation\n'
        '                        // failure: publish any marked releases without evicting warm idle pools.\n'
        '                        drop(state);\n'
        '                        drop(lease);\n'
        '                        self.wait_channels(observed, admission, true, min_span)?;',
    ),
    'skip-undersized-same-vm-released': (
        '        if let Some(qid) = undersized {\n'
        '            self.compute\n'
        '                .iter_mut()\n'
        '                .flatten()\n'
        '                .filter_map(|entry| entry.queue.as_deref_mut())\n'
        '                .find(|queue| queue.qid() == qid)\n'
        '                .ok_or(EIO)?\n'
        '                .require_fresh_backing();\n'
        '            return Err(ENOSPC);\n'
        '        }',
        '        let _ = undersized;',
    ),
    'strand-stolen-undersized-same-vm': (
        '            if !queue.pool_serves(vm) || !queue.backing_free_for(owner) || !queue.pool_fits(required) {',
        '            if !queue.pool_serves(vm) || !queue.backing_free_for(owner) {',
    ),
    'undersized-before-foreign': (
        '        if let Some(qid) = foreign {\n'
        '            self.give_back_foreign(qid)?;\n'
        '            return Err(ENOSPC);\n'
        '        }\n'
        '        // Without a foreign released channel or fresh QID, vacate an undersized\n'
        '        // same-VM released channel so it can be re-armed for `required`.\n'
        '        let undersized = self\n'
        '            .compute\n'
        '            .iter()\n'
        '            .flatten()\n'
        '            .filter_map(|entry| entry.queue.as_deref())\n'
        '            .filter(|queue| queue.reusable() && !queue.pool_vacant() && !queue.pool_fits(required))\n'
        '            .filter(|queue| !queue.context().is_some_and(|bound| teardown.releasing(bound)))\n'
        '            .map(|queue| (queue.released_at(), queue.qid()))\n'
        '            .min_by_key(|(key, _)| *key)\n'
        '            .map(|(_, qid)| qid);\n'
        '        if let Some(qid) = undersized {',
        '        let undersized = self\n'
        '            .compute\n'
        '            .iter()\n'
        '            .flatten()\n'
        '            .filter_map(|entry| entry.queue.as_deref())\n'
        '            .filter(|queue| queue.reusable() && !queue.pool_vacant() && !queue.pool_fits(required))\n'
        '            .filter(|queue| !queue.context().is_some_and(|bound| teardown.releasing(bound)))\n'
        '            .map(|queue| (queue.released_at(), queue.qid()))\n'
        '            .min_by_key(|(key, _)| *key)\n'
        '            .map(|(_, qid)| qid);\n'
        '        if let Some(qid) = undersized {\n'
        '            self.compute\n'
        '                .iter_mut()\n'
        '                .flatten()\n'
        '                .filter_map(|entry| entry.queue.as_deref_mut())\n'
        '                .find(|queue| queue.qid() == qid)\n'
        '                .ok_or(EIO)?\n'
        '                .require_fresh_backing();\n'
        '            return Err(ENOSPC);\n'
        '        }\n'
        '        if let Some(qid) = foreign {',
    ),
}


def render(mutation):
    runtime = RUNTIME.read_text()
    if mutation is not None:
        old, new = MUTATIONS[mutation]
        assert runtime.count(old) == 1, f'mutation {mutation} target not unique'
        runtime = runtime.replace(old, new, 1)

    reg_fns = '\n'.join(item(runtime, sig) for sig in [
        'pub(super) fn compute_primary(&self, owner: u64)',
        'fn owner_has_sibling(&self, owner: u64)',
        'fn compute_queue_mut(&mut self, qid: u8)',
        'fn give_back_foreign(&mut self, qid: u8)',
        'pub(super) fn rebind_compute(',
        'fn bind_reusable(',
        'pub(super) fn vacate_idle_pools(',
    ])
    reg_fns = (reg_fns
               .replace('pub(super) ', '')
               .replace('super::freelist::ComputeCapacity', 'ComputeCapacity')
               .replace('super::initdata::InitData', 'InitData'))

    reclaim_fn = (item(runtime, '    fn reclaim_capacity(')
                  .replace('super::recovery::Memory::recovery_state', 'recovery_state')
                  .replace('super::MSG_CONTROL_NOTIFY', 'MSG_CONTROL_NOTIFY'))

    build_fn = item(runtime, '    fn build_compute(')
    rebind_branch = build_fn[build_fn.index('rebind_compute('):build_fn.index('match rebound')]
    rebind_passes_false = 'self.wait_channels(observed, admission, false, min_span)?;' in rebind_branch
    # #3704 allocates a queue's backing in SUBMIT: its ENOSPC reclaims there, and a publication
    # (build_compute()) waits only for channels and givebacks.
    backing_sites_pass_true = ('admission, true, min_span)' not in build_fn
                               and 'self.wait_channels(observed, &admission, true, min_span)'
                               in item(runtime, '    fn provision_backing('))

    return (TEMPLATE
            .replace('@@REGISTRY_FNS@@', reg_fns)
            .replace('@@RECLAIM_FN@@', reclaim_fn)
            .replace('@@REBIND_PASSES_FALSE@@', str(rebind_passes_false).lower())
            .replace('@@BACKING_SITES_PASS_TRUE@@', str(backing_sites_pass_true).lower()))


TEMPLATE = r'''
#![allow(dead_code, unused_variables, unused_mut, unused_imports, unreachable_code)]
use std::cell::{RefCell, RefMut};
use std::ops::{Deref, DerefMut};
use std::sync::{Arc, Mutex};
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};

const EIO: i32 = -5;
const EAGAIN: i32 = -11;
const ENODEV: i32 = -19;
const ENOSPC: i32 = -28;
const GFP_KERNEL: () = ();
const MSG_CONTROL_NOTIFY: u32 = 1;
type Result<T = ()> = std::result::Result<T, i32>;

struct KVec<T>(Vec<T>);
impl<T> KVec<T> {
    fn with_capacity(cap: usize, _: ()) -> Result<Self> { Ok(Self(Vec::with_capacity(cap))) }
    fn push(&mut self, val: T, _: ()) -> Result { self.0.push(val); Ok(()) }
    fn len(&self) -> usize { self.0.len() }
    fn sort_unstable(&mut self) where T: Ord { self.0.sort_unstable(); }
    fn iter(&self) -> std::slice::Iter<'_, T> { self.0.iter() }
}

fn now_ns() -> u64 { 1_000_000_000 }
fn fence(_: Ordering) {}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
struct ComputeCapacity(u32);

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Rebind { Done, Grow, Rearm(u8), Fresh }

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
struct Vm(u64);

#[derive(Debug)]
struct Context { id: u64, vm: Vm }
impl Context {
    fn new(id: u64, vm: u64) -> Arc<Self> { Arc::new(Self { id, vm: Vm(vm) }) }
    fn vm(&self) -> Vm { self.vm }
}

struct Admission<'a>(&'a ());
impl<'a> Admission<'a> {
    fn check(&self) -> Result { Ok(()) }
}

struct InitData;
fn recovery_state(_: &InitData) -> Result<u32> { Ok(0) }

#[derive(Debug)]
struct Queue {
    qid: u8,
    owner: Option<u64>,
    channel_index: u8,
    context: Option<Arc<Context>>,
    vm: Vm,
    capacity: u32,
    busy: bool,
    vacant: bool,
    needs_fresh: bool,
    release_sent: bool,
    rearm_reserved: Option<u64>,
    released_at: u64,
    last_published: u64,
}

impl Queue {
    fn idle_released(qid: u8, vm: u64, capacity: u32, released_at: u64) -> Self {
        Self {
            qid, owner: None, channel_index: 0, context: None, vm: Vm(vm),
            capacity, busy: false, vacant: false, needs_fresh: false,
            release_sent: false, rearm_reserved: None, released_at, last_published: 0,
        }
    }
    fn open_idle(qid: u8, owner: u64, ctx: Arc<Context>, capacity: u32, last_pub: u64) -> Self {
        let vm = ctx.vm;
        Self {
            qid, owner: Some(owner), channel_index: 0, context: Some(ctx), vm,
            capacity, busy: false, vacant: false, needs_fresh: false,
            release_sent: false, rearm_reserved: None, released_at: 0, last_published: last_pub,
        }
    }
    fn qid(&self) -> u8 { self.qid }
    fn owner(&self) -> Option<u64> { self.owner }
    fn is_primary(&self) -> bool { self.channel_index == 0 }
    fn context(&self) -> Option<&Arc<Context>> { self.context.as_ref() }
    fn matches(&self, owner: u64, qid: u8, ctx: &Arc<Context>) -> Result<bool> {
        Ok(self.owner == Some(owner) && self.qid == qid
           && self.context.as_ref().is_some_and(|c| Arc::ptr_eq(c, ctx)))
    }
    fn pool_fits(&self, req: ComputeCapacity) -> bool { self.capacity >= req.0 }
    fn pool_vacant(&self) -> bool { self.vacant }
    fn pool_serves(&self, vm: Vm) -> bool { self.vm == vm }
    // Every queue's backing is the requesting owner's (#3704's backing_free_for()).
    fn backing_free_for(&self, _owner: u64) -> bool { true }
    fn needs_fresh_backing(&self) -> bool { self.needs_fresh }
    fn require_fresh_backing(&mut self) { self.needs_fresh = true; }
    fn reusable(&self) -> bool {
        self.owner.is_none() && !self.busy && !self.release_sent
            && (!self.needs_fresh || self.vacant)
    }
    fn recycled_pending(&self) -> bool {
        self.needs_fresh && self.owner.is_none() && !self.busy
    }
    fn vacate_candidate(&self) -> bool {
        !self.vacant && !self.release_sent && (self.reusable() || self.recycled_pending())
    }
    fn vacancy_pending(&self) -> bool {
        self.release_sent || (self.recycled_pending() && !self.vacant)
    }
    fn shareable(&self) -> bool {
        self.owner.is_some() && !self.busy && !self.vacant && !self.release_sent
    }
    fn released_at(&self) -> u64 { self.released_at }
    fn last_published(&self) -> u64 { self.last_published }
    fn rearm_open(&self, owner: u64) -> bool {
        self.rearm_reserved.is_none() || self.rearm_reserved == Some(owner)
    }
    fn reserve_rearm(&mut self, owner: u64) { self.rearm_reserved = Some(owner); }
    fn bind_owner(&mut self, owner: u64, ctx: Arc<Context>) -> Result {
        self.owner = Some(owner);
        self.channel_index = 0;
        self.context = Some(ctx);
        Ok(())
    }
    fn share_idle(&mut self) -> Result<bool> {
        if !self.shareable() { return Ok(false); }
        self.owner = None;
        self.released_at = now_ns();
        Ok(self.reusable())
    }
    fn vacate(&mut self, _init: &InitData) -> Result {
        assert!(self.vacate_candidate(), "vacate called on non-candidate qid={}", self.qid);
        self.release_sent = true;
        Ok(())
    }
}

struct ComputeSlot(RefCell<Queue>);
struct QueueGuard<'a>(RefMut<'a, Queue>);
impl Deref for QueueGuard<'_> {
    type Target = Queue;
    fn deref(&self) -> &Queue { &self.0 }
}
impl DerefMut for QueueGuard<'_> {
    fn deref_mut(&mut self) -> &mut Queue { &mut self.0 }
}
impl ComputeSlot {
    fn new(q: Queue) -> Self { Self(RefCell::new(q)) }
    fn as_deref(&self) -> Option<QueueGuard<'_>> { Some(QueueGuard(self.0.borrow_mut())) }
    fn as_deref_mut(&mut self) -> Option<QueueGuard<'_>> { Some(QueueGuard(self.0.borrow_mut())) }
}
struct Entry { queue: ComputeSlot }
impl Entry {
    fn new(q: Queue) -> Self { Self { queue: ComputeSlot::new(q) } }
}

struct Teardown;
impl Teardown {
    fn releasing(&self, _ctx: &Arc<Context>) -> bool { false }
}

// A vacated pool here frees its backing (#3704's Vacated::frees_backing()).
trait FreesBacking { fn frees_backing(&self) -> bool; }
impl FreesBacking for u32 { fn frees_backing(&self) -> bool { true } }
struct DeferredBatch {
    render: Vec<u32>,
    vacated: Vec<u32>,
    bindings: Vec<u32>,
}
impl DeferredBatch {
    fn reclaim() -> Result<Self> { Ok(Self { render: vec![], vacated: vec![], bindings: vec![] }) }
    fn finish(self) {}
}

struct Registry {
    compute: Vec<Option<Entry>>,
    teardown: Teardown,
    fresh_fits: bool,
    render_reclaimed: usize,
}

impl Registry {
    const POOL_RETRY_NS: u64 = 100_000_000;
    fn compute_qid_fits(&self) -> bool { self.fresh_fits }
    // Every owner's SUBMIT provisioned a kit (#3704's has_kit()).
    fn has_kit(&self, _owner: u64) -> bool { true }
    fn observe_pool_releases(&mut self, _init: &InitData, _deferred: &mut DeferredBatch) -> Result<usize> {
        Ok(0)
    }
    fn reclaim_idle_render_pools(&mut self, _init: &InitData, _deferred: &mut DeferredBatch) -> Result {
        self.render_reclaimed += 1;
        Ok(())
    }
    fn vacate_shareable_compute_pool(&mut self, _init: &InitData, _exclude_owner: Option<u64>) -> Result<usize> {
        Ok(0)
    }
@@REGISTRY_FNS@@
}

struct Recovery;
impl Recovery { fn pending(&self) -> bool { false } }

struct Primary { notifies: AtomicUsize }
impl Primary {
    fn notify(&self, _msg: u32) -> Result {
        self.notifies.fetch_add(1, Ordering::SeqCst);
        Ok(())
    }
}

struct Firmware {
    recovery: Recovery,
    init: InitData,
    queues: Registry,
    primary: Primary,
    backpressured: bool,
}
impl Firmware {
    fn render_control_backpressured(&self) -> bool { self.backpressured }
}

struct Lease;
impl Lease { fn is_current(&self) -> bool { true } }
struct Preparations;
impl Preparations { fn try_enter(&self) -> Result<Lease> { Ok(Lease) } }
struct Channels { notifies: AtomicUsize }
impl Channels { fn notify(&self) { self.notifies.fetch_add(1, Ordering::SeqCst); } }

struct StateLock(Mutex<Option<Box<Firmware>>>);
impl StateLock {
    fn lock(&self) -> std::sync::MutexGuard<'_, Option<Box<Firmware>>> { self.0.lock().unwrap() }
}

struct Shared {
    preparations: Preparations,
    state: StateLock,
    crashed: AtomicBool,
    channels: Channels,
}
impl Shared { fn queue_events(&self) {} }

struct Backend {
    owner: u64,
    shared: Shared,
    lower_short: bool,
}
impl Backend {
    fn lower_window_short(&self, _min_span: u64) -> bool { self.lower_short }
@@RECLAIM_FN@@
}

fn make_backend(queues: Vec<Queue>, lower_short: bool) -> Backend {
    let entries = queues.into_iter().map(|q| Some(Entry::new(q))).collect();
    let fw = Firmware {
        recovery: Recovery,
        init: InitData,
        queues: Registry {
            compute: entries,
            teardown: Teardown,
            fresh_fits: false,
            render_reclaimed: 0,
        },
        primary: Primary { notifies: AtomicUsize::new(0) },
        backpressured: false,
    };
    Backend {
        owner: 0,
        shared: Shared {
            preparations: Preparations,
            state: StateLock(Mutex::new(Some(Box::new(fw)))),
            crashed: AtomicBool::new(false),
            channels: Channels { notifies: AtomicUsize::new(0) },
        },
        lower_short,
    }
}

fn main() {
    assert!(@@REBIND_PASSES_FALSE@@,
        "build_compute() rebind_compute()==ENOSPC must call wait_channels(..., false, min_span)");
    assert!(@@BACKING_SITES_PASS_TRUE@@,
        "a backing-allocation ENOSPC (SUBMIT's provision_backing()) must call wait_channels(..., true, min_span), and build_compute() never");

    let adm = Admission(&());

    // 1. Channel-occupancy wait (reclaim_backing=false) preserves warm idle compute pools.
    for lower_short in [false, true] {
        let b = make_backend(vec![
            Queue::idle_released(10, 1, 16, 100),
            Queue::idle_released(11, 2, 16, 200),
        ], lower_short);
        assert!(!b.reclaim_capacity(&adm, false, 64).unwrap());
        let st = b.shared.state.lock();
        let fw = st.as_deref().unwrap();
        assert_eq!(fw.primary.notifies.load(Ordering::SeqCst), 0,
            "occupancy wait must not notify control ring when nothing is forced");
        assert_eq!(fw.queues.render_reclaimed, 0,
            "occupancy wait must not reclaim idle render pools");
        for entry in fw.queues.compute.iter().flatten() {
            let q = entry.queue.as_deref().unwrap();
            assert!(!q.release_sent && !q.vacancy_pending(),
                "warm idle compute pool qid={} must survive channel-occupancy wait", q.qid);
        }
    }

    // 2. Channel-occupancy wait (reclaim_backing=false) publishes ONLY forced (needs_fresh) releases.
    {
        let mut forced = Queue::idle_released(11, 2, 16, 200);
        forced.require_fresh_backing();
        let b = make_backend(vec![
            Queue::idle_released(10, 1, 16, 100),
            forced,
        ], false);
        assert!(!b.reclaim_capacity(&adm, false, 64).unwrap());
        let st = b.shared.state.lock();
        let fw = st.as_deref().unwrap();
        assert_eq!(fw.primary.notifies.load(Ordering::SeqCst), 1,
            "forced release must ring MSG_CONTROL_NOTIFY on occupancy wait");
        let q10 = fw.queues.compute[0].as_ref().unwrap().queue.as_deref().unwrap();
        let q11 = fw.queues.compute[1].as_ref().unwrap().queue.as_deref().unwrap();
        assert!(!q10.release_sent, "unrelated warm pool qid=10 must stay warm");
        assert!(q11.release_sent, "forced pool qid=11 must publish release immediately");
    }

    // 3. Backing-pressure wait (reclaim_backing=true) still evicts warm idle compute pools.
    {
        let b = make_backend(vec![
            Queue::idle_released(10, 1, 16, 100),
            Queue::idle_released(11, 2, 16, 200),
        ], true);
        assert!(!b.reclaim_capacity(&adm, true, 64).unwrap());
        let st = b.shared.state.lock();
        let fw = st.as_deref().unwrap();
        assert_eq!(fw.primary.notifies.load(Ordering::SeqCst), 1,
            "backing-pressure wait must publish warm compute evictions");
        assert_eq!(fw.queues.render_reclaimed, 1,
            "backing-pressure wait with lower_window_short must reclaim idle render pools");
        for entry in fw.queues.compute.iter().flatten() {
            let q = entry.queue.as_deref().unwrap();
            assert!(q.release_sent, "backing-pressure wait must vacate warm pool qid={}", q.qid);
        }
    }

    // 4. rebind_compute() marks an undersized same-VM released pool when no fresh QID fits,
    //    and reclaim_capacity(false) then publishes its release immediately.
    {
        let ctx_vm1 = Context::new(100, 1);
        let b = make_backend(vec![Queue::idle_released(10, 1, 8, 100)], false);
        {
            let mut st = b.shared.state.lock();
            let fw = st.as_deref_mut().unwrap();
            assert_eq!(fw.queues.rebind_compute(2, &ctx_vm1, ComputeCapacity(16), &adm), Err(ENOSPC));
            let q10 = fw.queues.compute[0].as_ref().unwrap().queue.as_deref().unwrap();
            assert!(q10.needs_fresh_backing(),
                "undersized same-VM released pool must be marked needs_fresh_backing");
        }
        assert!(!b.reclaim_capacity(&adm, false, 64).unwrap());
        let st = b.shared.state.lock();
        let fw = st.as_deref().unwrap();
        let q10 = fw.queues.compute[0].as_ref().unwrap().queue.as_deref().unwrap();
        assert!(q10.release_sent, "undersized same-VM released pool must publish release on wait");
        assert_eq!(fw.primary.notifies.load(Ordering::SeqCst), 1);
    }

    // 5. rebind_compute() prefers vacating a foreign released pool before an older undersized same-VM one.
    {
        let ctx_vm1 = Context::new(100, 1);
        let b = make_backend(vec![
            Queue::idle_released(10, 1, 8, 50),   // same VM, undersized, older
            Queue::idle_released(11, 2, 16, 200), // foreign VM, newer
        ], false);
        let mut st = b.shared.state.lock();
        let fw = st.as_deref_mut().unwrap();
        assert_eq!(fw.queues.rebind_compute(2, &ctx_vm1, ComputeCapacity(16), &adm), Err(ENOSPC));
        let q10 = fw.queues.compute[0].as_ref().unwrap().queue.as_deref().unwrap();
        let q11 = fw.queues.compute[1].as_ref().unwrap().queue.as_deref().unwrap();
        assert!(!q10.needs_fresh_backing(), "foreign released pool must be chosen before same-VM undersized");
        assert!(q11.needs_fresh_backing(), "foreign released pool must be marked for give-back");
    }

    // 6. Stealing an open owner's idle undersized same-VM channel marks needs_fresh_backing()
    //    and returns Err(ENOSPC) instead of stranding it and returning Rebind::Fresh.
    {
        let ctx_vm1_a = Context::new(100, 1);
        let ctx_vm1_b = Context::new(101, 1);
        let b = make_backend(vec![
            Queue::open_idle(10, 1, ctx_vm1_a, 8, 10),
        ], false);
        let mut st = b.shared.state.lock();
        let fw = st.as_deref_mut().unwrap();
        assert_eq!(fw.queues.rebind_compute(2, &ctx_vm1_b, ComputeCapacity(16), &adm), Err(ENOSPC),
            "stolen undersized same-VM channel must vacate and return ENOSPC, not Rebind::Fresh");
        let q10 = fw.queues.compute[0].as_ref().unwrap().queue.as_deref().unwrap();
        assert!(q10.owner().is_none(), "stolen channel must be detached");
        assert!(q10.needs_fresh_backing(), "stolen undersized same-VM channel must require fresh backing");
    }

    println!("PASS channel-occupancy waits spare warm compute pools, publish forced releases, and handle undersized same-VM pools");
}
'''


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--mutation', choices=sorted(MUTATIONS))
    args = parser.parse_args()
    code = render(args.mutation)
    with tempfile.TemporaryDirectory(prefix='g17-channel-wait-vacate-') as tmp:
        src = Path(tmp) / 'test.rs'
        exe = Path(tmp) / 'test'
        src.write_text(code)
        subprocess.run(
            [os.environ.get('RUSTC', 'rustc'), '--edition=2021', str(src), '-o', str(exe)],
            check=True,
        )
        res = subprocess.run([str(exe)], capture_output=True, text=True)
        if res.stdout:
            sys.stdout.write(res.stdout)
        if res.stderr:
            sys.stderr.write(res.stderr)
        sys.exit(res.returncode)


if __name__ == '__main__':
    main()
