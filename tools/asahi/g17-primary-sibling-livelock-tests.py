#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Host test: preserve a multi-channel compute owner's primary while siblings exist.

On multi-channel G17 GPUs (e.g. M5 Pro with compute_channels = 3), an open
owner can hold both a primary channel (channel_index = 0) and one or more
sibling channels (channel_index > 0).

Before this fix:
- `rebind_compute()`'s open-victim steal scan could share away an open
  owner's idle primary channel while a sibling channel remained bound.
- `rebind_compute()` checked `self.compute(owner)` (which falls back to any
  bound sibling) and returned `Rebind::Done`, whereas `compute_bound()`
  requires `self.compute_primary(owner)` and returned `Ok(false)` — creating
  a tight retry livelock until the 30 s admission deadline expired.
- `compute_readiness()` and `grow_compute()` likewise checked
  `self.compute(owner)` instead of `self.compute_primary(owner)`, and
  `compute_readiness()` counted a sibling-protected primary as shareable.

This test compiles the production `compute()`, `compute_primary()`,
`owner_has_sibling()`, `rebind_compute()`, `compute_readiness()`,
`bind_reusable()`, and `compute_bound()` from
`drivers/gpu/drm/asahi/g17/runtime.rs` against a lock-tracking `ComputeSlot`
stub (which panics on any nested lock of a cell, ruling out QueueGuard
self-deadlocks) and verifies every invariant plus negative-control mutations.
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
    'rebind-falls-back-to-sibling': (
        '        if let Some(queue) = self.compute_primary(owner) {',
        '        if let Some(queue) = self.compute(owner) {',
    ),
    'steal-primary-with-sibling': (
        '            if candidate.0\n'
        '                && candidate.1.is_some_and(|bound| self.owner_has_sibling(bound))\n'
        '            {',
        '            if false\n'
        '                && candidate.0\n'
        '                && candidate.1.is_some_and(|bound| self.owner_has_sibling(bound))\n'
        '            {',
    ),
    'readiness-falls-back-to-sibling': (
        '        if let (Some((context, required)), Some(queue)) =\n'
        '            (query, self.compute_primary(owner).filter(|_| owner != 0))',
        '        if let (Some((context, required)), Some(queue)) =\n'
        '            (query, self.compute(owner).filter(|_| owner != 0))',
    ),
    'readiness-counts-protected-primary': (
        '            if !check.0 || !check.1.is_some_and(|bound| self.owner_has_sibling(bound)) {',
        '            if true\n'
        '                || !check.0\n'
        '                || !check.1.is_some_and(|bound| self.owner_has_sibling(bound))\n'
        '            {',
    ),
    'grow-falls-back-to-sibling': (
        '            if firmware.queues.compute_primary(self.owner).is_none() {',
        '            if firmware.queues.compute(self.owner).is_none() {',
    ),
}


def render(mutation):
    runtime = RUNTIME.read_text()
    if mutation is not None:
        old, new = MUTATIONS[mutation]
        assert runtime.count(old) == 1, f'mutation {mutation} target not unique'
        runtime = runtime.replace(old, new, 1)

    fns = '\n'.join(item(runtime, sig) for sig in [
        'pub(super) fn compute(&self, owner: u64)',
        'pub(super) fn compute_primary(&self, owner: u64)',
        'fn owner_has_sibling(&self, owner: u64)',
        'pub(super) fn rebind_compute(',
        'fn compute_readiness(&self, owner: u64,',
        'fn bind_reusable(',
        'fn compute_bound(',
    ])
    fns = (fns
           .replace('pub(super) ', '')
           .replace('super::freelist::ComputeCapacity', 'ComputeCapacity'))

    grow_fn = item(runtime, 'fn grow_compute(')
    grow_checks_primary = 'firmware.queues.compute_primary(self.owner).is_none()' in grow_fn

    return (TEMPLATE
            .replace('@@REGISTRY_FNS@@', fns)
            .replace('@@GROW_CHECKS_PRIMARY@@', str(grow_checks_primary).lower()))


TEMPLATE = r'''
#![allow(dead_code, unused_variables, unused_mut, unused_imports, unreachable_code)]
use std::cell::{RefCell, RefMut};
use std::ops::{Deref, DerefMut};
use std::sync::Arc;

const EIO: i32 = -5;
const ENOSPC: i32 = -28;
type Result<T = ()> = std::result::Result<T, i32>;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
struct ComputeCapacity(u32);

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Rebind {
    Done,
    Grow,
    Rearm(u8),
    Fresh,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Readiness {
    Ready,
    Channel,
    Progress,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
struct Vm(u64);

#[derive(Debug)]
struct Context {
    id: u64,
    vm: Vm,
}

impl Context {
    fn new(id: u64, vm: u64) -> Arc<Self> {
        Arc::new(Self { id, vm: Vm(vm) })
    }
    fn vm(&self) -> Vm {
        self.vm
    }
}

struct Admission<'a>(&'a ());
impl<'a> Admission<'a> {
    fn check(&self) -> Result { Ok(()) }
}

struct Teardown;
impl Teardown {
    fn releasing(&self, _: &Arc<Context>) -> bool { false }
}

#[derive(Clone, Debug)]
struct Queue {
    qid: u8,
    owner: Option<u64>,
    context: Option<Arc<Context>>,
    channel_index: u8,
    pool_vm: Vm,
    pool_cap: u32,
    pool_vacant: bool,
    vacancy_pending: bool,
    reusable: bool,
    shareable: bool,
    can_rearm: bool,
    rearm_reserved: Option<u64>,
    spared_pending: bool,
    growing: bool,
    released_at: u64,
    last_published: u64,
    needs_fresh_backing: bool,
}

impl Queue {
    fn bound(
        qid: u8,
        owner: u64,
        ctx: &Arc<Context>,
        channel_index: u8,
        shareable: bool,
        last_published: u64,
    ) -> Self {
        Self {
            qid,
            owner: Some(owner),
            context: Some(ctx.clone()),
            channel_index,
            pool_vm: ctx.vm(),
            pool_cap: 16,
            pool_vacant: false,
            vacancy_pending: false,
            reusable: false,
            shareable,
            can_rearm: false,
            rearm_reserved: None,
            spared_pending: false,
            growing: false,
            released_at: 0,
            last_published,
            needs_fresh_backing: false,
        }
    }

    fn qid(&self) -> u8 { self.qid }
    fn owner(&self) -> Option<u64> { self.owner }
    fn context(&self) -> Option<&Arc<Context>> { self.context.as_ref() }
    fn is_primary(&self) -> bool { self.channel_index == 0 }
    fn matches(&self, owner: u64, qid: u8, context: &Arc<Context>) -> Result<bool> {
        Ok(self.owner == Some(owner)
            && self.qid == qid
            && self.context.as_ref().is_some_and(|c| c.id == context.id))
    }
    fn pool_fits(&self, req: ComputeCapacity) -> bool { self.pool_cap >= req.0 }
    fn pool_serves(&self, vm: Vm) -> bool { self.pool_vm == vm }
    // Every queue's backing is the requesting owner's (#3704's backing_free_for()).
    fn backing_free_for(&self, _owner: u64) -> bool { true }
    fn pool_vacant(&self) -> bool { self.pool_vacant }
    fn vacancy_pending(&self) -> bool { self.vacancy_pending }
    fn reusable(&self) -> bool { self.reusable }
    fn shareable(&self) -> bool { self.shareable }
    fn can_rearm(&self) -> bool { self.can_rearm }
    fn rearm_open(&self, owner: u64) -> bool { self.rearm_reserved.is_none_or(|o| o == owner) }
    fn reserve_rearm(&mut self, owner: u64) { self.rearm_reserved = Some(owner); }
    fn spared_pending(&self) -> bool { self.spared_pending }
    fn growing(&self) -> bool { self.growing }
    fn released_at(&self) -> u64 { self.released_at }
    fn last_published(&self) -> u64 { self.last_published }
    fn share_idle(&mut self) -> Result<bool> {
        if !self.shareable {
            return Ok(false);
        }
        self.owner = None;
        self.channel_index = 0;
        self.shareable = false;
        self.reusable = true;
        Ok(true)
    }
    fn require_fresh_backing(&mut self) {
        self.needs_fresh_backing = true;
        self.vacancy_pending = true;
    }
    fn bind_owner(&mut self, owner: u64, ctx: Arc<Context>) -> Result {
        self.owner = Some(owner);
        self.context = Some(ctx);
        self.channel_index = 0;
        self.reusable = false;
        self.shareable = false;
        Ok(())
    }
}

/// Panics on any nested lock of the same cell (modeling non-reentrant QueueGuard mutexes).
struct ComputeSlot(RefCell<Option<Queue>>);
struct QueueGuard<'a>(RefMut<'a, Option<Queue>>);
impl Deref for QueueGuard<'_> {
    type Target = Queue;
    fn deref(&self) -> &Queue { self.0.as_ref().unwrap() }
}
impl DerefMut for QueueGuard<'_> {
    fn deref_mut(&mut self) -> &mut Queue { self.0.as_mut().unwrap() }
}
impl ComputeSlot {
    fn new(q: Queue) -> Self { Self(RefCell::new(Some(q))) }
    fn as_deref(&self) -> Option<QueueGuard<'_>> {
        let g = self.0.borrow_mut();
        if g.is_some() { Some(QueueGuard(g)) } else { None }
    }
    fn as_deref_mut(&mut self) -> Option<QueueGuard<'_>> {
        self.as_deref()
    }
}

struct ComputeEntry {
    queue: ComputeSlot,
}

struct Registry {
    compute: Vec<Option<ComputeEntry>>,
    teardown: Teardown,
    qid_fits: bool,
}

impl Registry {
    fn new(queues: Vec<Queue>, qid_fits: bool) -> Self {
        Self {
            compute: queues
                .into_iter()
                .map(|q| Some(ComputeEntry { queue: ComputeSlot::new(q) }))
                .collect(),
            teardown: Teardown,
            qid_fits,
        }
    }
    fn compute_qid_fits(&self) -> bool { self.qid_fits }
    // Every owner's SUBMIT provisioned a kit (#3704's has_kit()).
    fn has_kit(&self, _owner: u64) -> bool { true }
    fn give_back_foreign(&mut self, qid: u8) -> Result {
        self.compute.iter_mut().flatten().filter_map(|e| e.queue.as_deref_mut())
            .find(|q| q.qid() == qid).ok_or(EIO)?.require_fresh_backing();
        Ok(())
    }

    @@REGISTRY_FNS@@
}

fn main() {
    assert!(@@GROW_CHECKS_PRIMARY@@, "grow_compute must check compute_primary");
    let adm = Admission(&());
    let req = ComputeCapacity(16);
    let ctx_a = Context::new(1, 100);
    let ctx_b = Context::new(2, 100);

    // 1. Busy sibling + idle primary: another owner MUST NOT steal the primary
    //    (and compute_readiness must report Readiness::Channel, not Ready).
    {
        let mut reg = Registry::new(vec![
            Queue::bound(10, 1, &ctx_a, 0, true, 1),   // owner 1 primary (idle/shareable)
            Queue::bound(11, 1, &ctx_a, 1, false, 2),  // owner 1 sibling (busy)
        ], false);
        assert_eq!(reg.compute_readiness(2, Some((&ctx_b, req))), Readiness::Channel,
            "protected primary must not count as available in compute_readiness");
        assert_eq!(reg.rebind_compute(2, &ctx_b, req, &adm), Err(ENOSPC),
            "rebind_compute must not steal primary while sibling is bound");
        assert!(reg.compute_primary(1).is_some(), "owner 1 primary must stay bound");
        assert_eq!(reg.compute_bound(1, &ctx_a, req).unwrap(), true);
    }

    // 2. Idle primary (older) + idle sibling (newer): stealing MUST take the sibling first,
    //    preserving owner 1's primary; only once no sibling remains may the primary be stolen.
    {
        let mut reg = Registry::new(vec![
            Queue::bound(10, 1, &ctx_a, 0, true, 1),   // owner 1 primary (older idle)
            Queue::bound(11, 1, &ctx_a, 1, true, 99),  // owner 1 sibling (newer idle)
        ], false);
        assert_eq!(reg.compute_readiness(2, Some((&ctx_b, req))), Readiness::Ready);
        assert_eq!(reg.rebind_compute(2, &ctx_b, req, &adm), Ok(Rebind::Done));
        assert_eq!(reg.compute_primary(1).unwrap().qid(), 10, "owner 1 must keep its primary");
        assert_eq!(
            reg.compute_primary(2).unwrap().qid(),
            11,
            "owner 2 must steal the sibling first",
        );
        assert!(!reg.owner_has_sibling(1));

        // Now owner 1 has only its primary (no siblings) -> owner 3 can steal it cleanly.
        let ctx_c = Context::new(3, 100);
        assert_eq!(reg.compute_readiness(3, Some((&ctx_c, req))), Readiness::Ready);
        assert_eq!(reg.rebind_compute(3, &ctx_c, req, &adm), Ok(Rebind::Done));
        assert_eq!(reg.compute_primary(3).unwrap().qid(), 10);
        assert!(reg.compute_primary(1).is_none());
    }

    // 3. Even if an owner somehow holds only a sibling and no primary, rebind_compute()
    //    must NOT return Rebind::Done (which livelocks against compute_bound() == false),
    //    and compute_readiness() must NOT report Ready based on the sibling.
    {
        let mut reg = Registry::new(vec![
            Queue::bound(11, 1, &ctx_a, 1, false, 5), // owner 1 sibling only (busy), no primary
        ], false);
        assert_eq!(reg.compute_bound(1, &ctx_a, req).unwrap(), false);
        assert_eq!(reg.compute_readiness(1, Some((&ctx_a, req))), Readiness::Channel,
            "sibling-only owner with no free channel must wait for Channel");
        assert_eq!(reg.rebind_compute(1, &ctx_a, req, &adm), Err(ENOSPC),
            "sibling-only owner must not return Rebind::Done and livelock");
    }

    // 4. Sibling-only owner when a fresh QID fits: rebind_compute returns Rebind::Fresh
    //    so build_compute binds a new primary channel (channel_index 0).
    {
        let mut reg = Registry::new(vec![
            Queue::bound(11, 1, &ctx_a, 1, false, 5),
        ], true);
        assert_eq!(reg.compute_bound(1, &ctx_a, req).unwrap(), false);
        assert_eq!(reg.rebind_compute(1, &ctx_a, req, &adm), Ok(Rebind::Fresh));
    }

    println!("g17 primary/sibling livelock tests: all scenarios passed");
}
'''


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--mutation', choices=sorted(MUTATIONS))
    args = parser.parse_args()
    code = render(args.mutation)
    with tempfile.TemporaryDirectory(prefix='g17-primary-sibling-') as tmp:
        src = Path(tmp) / 'test.rs'
        exe = Path(tmp) / 'test'
        src.write_text(code)
        rustc = os.environ.get('RUSTC', 'rustc')
        subprocess.run([rustc, '--edition=2021', str(src), '-o', str(exe)], check=True)
        res = subprocess.run([str(exe)])
        sys.exit(res.returncode)


if __name__ == '__main__':
    main()
