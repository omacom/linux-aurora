#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""The kill gate for a closed VM that the host watchdog failed, with no GPU recovery.

On 25G83 only a ContextKill (and the restart it raises) removes a closed context's published
work: the host cannot take it back. Every kill route first needs the context's render pairs to
count as idle for the kill decision (`teardown_idle`, `counts_idle`). The production
`teardown_idle`, `idle_for` and `counts_idle` (runtime/render/teardown.rs), and the Pair
predicates they read (queue/render.rs), are compiled against host stubs for the pair's memory,
cursors and VM status. This is not GPU execution.

Checks:
- A closed VM that a GPU recovery found guilty, its pair quarantined with published work,
  counts idle for the kill at its close, with no restart since (12-12 15:39 UTC: waiting for
  one let the dead VM's resumed compute run for 71 s and put the kill right after a
  resumption, before a firmware crash at PC 0x18d5c).
- A closed VM that the host watchdog failed as its own (M4 Pro, 2026-11-29: VM 43620, the
  compute command hung at the head of its queue for 30.7 s, no recovery ran) counts idle for
  the kill too. Before the fix it never does: its kill is never considered, its hung command
  stays at the head of the GPU, and every later VM's watchdog defers behind it, then fails.
- A pair whose owner is still open, or whose VM did not fail, never counts idle for the kill.
- The open client of a VM that failed as its own (by a recovery or by the host watchdog) is
  closed on its behalf (`failed_open_owner`), so that its kill can follow. A bystander a
  restart only spared or blamed collaterally keeps a clear status and is never closed.

Which rule releases such a pair after its kill, and whether later VMs are spared behind it,
are owner decisions (PR design); this test asserts neither.
"""
from pathlib import Path
import argparse
import os
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2] / 'drivers/gpu/drm/asahi/g17'


def item(source, signature):
    start = source.index(signature)
    # Doc comments and attributes directly above the item go with it.
    begin = source.index('{', start)
    depth, end = 1, begin + 1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[start:end]


def fixture():
    render = (ROOT / 'queue/render.rs').read_text()
    teardown = (ROOT / 'runtime/render/teardown.rs').read_text()
    exit = (ROOT / 'runtime/render/exit.rs').read_text()
    pair = '\n'.join(item(render, name) for name in [
        'pub(crate) fn idle_for_context(', 'pub(crate) fn executed_for_kill(',
        'fn executed_unstamped(', 'fn holds_only_owed_stamps(', 'pub(crate) fn guilty_for_kill(',
        'fn guilty_unretired(', 'pub(crate) fn guilty_released(', 'pub(crate) fn failed_vm('])
    gate = '\n'.join(item(source, name).replace('pub(in crate::g17::runtime) ', '')
                     for source, name in [(teardown, 'pub(in crate::g17::runtime) fn teardown_idle('),
                                          (teardown, 'fn idle_for('),
                                          (exit, 'pub(in crate::g17::runtime) fn failed_open_owner(')])
    counts = item(teardown, 'fn counts_idle(') + '\n' + item(render, 'fn kill_unretired(')
    return r'''
#![allow(dead_code, unused_imports)]
use std::sync::Arc;
use std::cell::Cell;
type Result<T = ()> = std::result::Result<T, i32>;
const ETIMEDOUT: i32 = -110;

pub struct VmStatus { error: Cell<i32>, recovery_guilty: Cell<bool> }
impl VmStatus {
    fn get(&self) -> i32 { self.error.get() }
    fn recovery_guilty(&self) -> bool { self.recovery_guilty.get() }
}
pub struct Context { status: Arc<VmStatus>, killed: Cell<bool> }
impl Context {
    fn status(&self) -> &Arc<VmStatus> { &self.status }
    fn kill_published(&self) -> bool { self.killed.get() }
    fn scheduler_va(&self) -> u64 { 0x1000 }
}
pub struct Cursors { done: u32, read: u32, write: u32 }
pub struct Graph { m5: bool }
impl Graph {
    fn is_m5(&self) -> bool { self.m5 }
    fn cursors(&self) -> Result<[Cursors; 2]> {
        Ok([Cursors { done: 1, read: 2, write: 2 }, Cursors { done: 1, read: 2, write: 2 }])
    }
}
pub struct Memory { context: Arc<Context>, graph: Graph }
pub struct FreeList;
impl FreeList { fn counters(&self) -> Result<[u64; 2]> { Ok([5, 3]) } }
pub struct Ticket { ordinal: u64 }
pub struct Active { outer_published: bool, stamps_owed: bool, ticket: Ticket }
mod retirement {
    pub struct Snapshot;
    impl Snapshot { pub fn executed_and_consumed(self) -> bool { false } }
}
mod observation {
    // The pair's groups never ran: the failed command ahead of them holds the GPU.
    pub fn snapshot(_: &super::Memory, _: u64) -> super::Result<super::retirement::Snapshot> {
        Ok(super::retirement::Snapshot)
    }
}
pub struct Pair {
    memory: Memory, quarantined: bool, owner: Option<u64>, prepared: Option<()>,
    active: Vec<Active>, free_list: FreeList, ordinal: u64, guilty_released: bool,
}
impl Pair {
    fn context(&self) -> &Arc<Context> { &self.memory.context }
    fn owner(&self) -> Option<u64> { self.owner }
    fn in_flight(&self) -> bool { !self.active.is_empty() }
    fn switch_in_flight(&self) -> Option<u64> { None }
''' + pair + r'''
}
pub struct Reservation { owner: u64 }
pub struct Entry {
    context: Option<Arc<Context>>, pair: Option<Box<Pair>>, preparing: Option<()>, growing: bool,
    borrowed_switch: Option<u64>, closed: bool, pending_owner: Option<u64>, reservation: Reservation,
}
pub struct RenderState { entries: Vec<Option<Entry>> }
impl RenderState {
''' + gate + r'''
}
''' + counts + r'''

/// A closed owner's quarantined pair of `context` holding two published groups that never ran.
fn state(context: &Arc<Context>, owner: Option<u64>) -> RenderState {
    let active = (0..2).map(|ordinal| Active { outer_published: true, stamps_owed: false,
        ticket: Ticket { ordinal } }).collect();
    let pair = Pair { memory: Memory { context: context.clone(), graph: Graph { m5: false } },
        quarantined: true, owner, prepared: None, active, free_list: FreeList, ordinal: 476396,
        guilty_released: false };
    RenderState { entries: vec![Some(Entry { context: Some(context.clone()), pair: Some(Box::new(pair)),
        preparing: None, growing: false, borrowed_switch: None, closed: owner.is_none(), pending_owner: None,
        reservation: Reservation { owner: owner.unwrap_or(26302) } })] }
}

fn context(error: i32, recovery_guilty: bool) -> Arc<Context> {
    Arc::new(Context { status: Arc::new(VmStatus { error: Cell::new(error),
        recovery_guilty: Cell::new(recovery_guilty) }), killed: Cell::new(false) })
}

fn main() {
    // A recovery found the VM guilty and its owner closed (here no restart has followed the close).
    let guilty = context(-5, true);
    assert!(state(&guilty, None).teardown_idle(&guilty).unwrap(),
        "a guilty closed VM's kill waits for a restart after its close");
    // Never for an open owner, and never for a VM that did not fail.
    let failed = context(ETIMEDOUT, false);
    assert!(!state(&failed, Some(26302)).teardown_idle(&failed).unwrap(), "an open owner's pair holds its kill");
    let healthy = context(0, false);
    assert!(!state(&healthy, None).teardown_idle(&healthy).unwrap(), "a VM that did not fail waits for its work");
    println!("PASS guilty at close: a guilty closed VM is killable with no restart since; an open owner or a healthy VM is not");
    // The M4 Pro wedge of 2026-11-29: the host watchdog failed the VM as its own, no recovery ran, its owner
    // closed. Its kill must be considered, or its hung command blocks every other VM for good.
    assert!(state(&failed, None).teardown_idle(&failed).unwrap(),
        "a closed VM the watchdog failed (no recovery) never becomes killable");
    println!("PASS watchdog-failed: a closed VM the host watchdog failed is killable without a recovery");
    // Its client keeps the queue open after the lost device: the kernel closes it on the client's
    // behalf, as for a VM a recovery found guilty, so that its kill can follow.
    let open = 26302;
    assert!(state(&guilty, Some(open)).failed_open_owner(0).is_some(), "a recovery-guilty open client is closed");
    assert!(state(&failed, Some(open)).failed_open_owner(0).is_some(),
        "an open client of a VM the watchdog failed is never closed for it");
    // A bystander a restart blamed collaterally failed nothing of its own (spared, its status stays
    // clear): its open queue is not closed. Neither is a healthy VM's.
    let collateral = context(0, false);
    assert!(state(&collateral, Some(open)).failed_open_owner(0).is_none(), "a collaterally blamed bystander was closed");
    assert!(state(&healthy, Some(open)).failed_open_owner(0).is_none());
    println!("PASS open client: a watchdog-failed VM's open client is closed for it; a spared bystander is not");
}
'''


# Each restores the rule before the fix; the run must then fail.
MUTATIONS = {
    # A VM a recovery found guilty waits for a restart after its close (none followed it here).
    'restart-after-close': ('held && (recovery_guilty || failed)',
                            'held && if recovery_guilty { false } else { failed }'),
    # Only a VM a recovery found guilty is killable.
    'guilty-only': ('held && (recovery_guilty || failed)', 'held && recovery_guilty'),
    # Only a VM a recovery found guilty has its open client closed for it.
    'close-guilty-only': ('self.quarantined && self.memory.context.status().get() != 0',
                          'self.quarantined && self.memory.context.status().recovery_guilty()'),
}


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n', 1)[0])
    ap.add_argument('--mutation', choices=sorted(MUTATIONS))
    args = ap.parse_args()
    code = fixture()
    if args.mutation:
        old, new = MUTATIONS[args.mutation]
        assert code.count(old) == 1, old
        code = code.replace(old, new)
    with tempfile.TemporaryDirectory(prefix='g17-failed-owner-kill-') as tmp:
        path = Path(tmp) / 'kill.rs'
        path.write_text(code)
        binary = path.with_suffix('')
        built = subprocess.run([os.environ.get('RUSTC', 'rustc'), '--edition=2021', '-Awarnings', str(path),
                                '-o', str(binary)], capture_output=True, text=True)
        if built.returncode:
            print(built.stdout + built.stderr)
            print('failed-owner-kill harness did not compile')
            return 1
        ran = subprocess.run([str(binary)], capture_output=True, text=True)
        print(ran.stdout + ran.stderr, end='')
        return ran.returncode


if __name__ == '__main__':
    sys.exit(main())
