#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Compile the G16 PB/UMA allocator slot picker with host mocks and replay a render hang.

Every rendering VM gets two warm PB/UMA allocator slots, `[home, alt]`, and the next VM's home
is its alt. A render that hangs on that shared slot gets it quarantined, and the recovery makes
every VM start a fresh epoch, which may only go on a displaced slot. A VM alone whose render was
accepted before the hang then has none: its own slot was the last one to run, the other one is
quarantined, and the recovery slots are added only when a render is submitted.

The production slot picker, publication, retirement, quarantine and recovery bookkeeping
(g16/pools.rs) and the VM's recovery slot code (g16/resources.rs: `pick_base_pb_slots`,
`Cache::grow_pb_ext`, `Cache::add_late_pb`, `Prepared::pb_slot_mask`,
`Prepared::pb_stranded`) are copied from the tree and built with rustc against mocks. The
engine step below is the decision of `publish_checked` (g16/engine.rs), which this test also
checks for in the source. The render accepted before the hang must take a recovery slot added
after it, without a second addition while one is under way; an SCS render, or a VM left no
recovery slot to add, is cancelled rather than held.

--root reads another tree. A tree without `pb_stranded` (main before this change) gets its
engine's old decision, cancelling the stranded render, and fails.
--mutations also runs the checks against each mutant below and expects every one to fail.
"""
import argparse
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]


def item(source, signature):
    start = source.index(signature)
    begin = source.index('{', start)
    depth, end = 1, begin + 1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[start:end]


def mutate(text, old, new, name):
    if old not in text:
        raise RuntimeError(f'mutation site changed: {name}')
    return text.replace(old, new, 1)


POOLS_FNS = (
    'fn slot_displaced(', 'fn has_displaced_slot_in_mask(', 'pub(crate) fn reusable(',
    'pub(crate) fn reusable_mode(', 'pub(crate) fn reusable_for_mask_mode(',
    'pub(crate) fn pick_slot_in_mask_blocks_mode(', 'pub(crate) fn exhausted_for_mask_mode(',
    'pub(crate) fn publish_flight(', 'pub(crate) fn retire_flight(', 'fn is_vm_last(',
    'fn note_vm_last(', 'pub(crate) fn quarantine_flight(', 'pub(crate) fn bind(',
    'pub(crate) fn retire_epoch(', 'pub(crate) fn invalidate(', 'fn release(',
)


def fixture(root, mutation):
    asahi = root / 'drivers/gpu/drm/asahi'
    pools = (asahi / 'g16/pools.rs').read_text()
    resources = (asahi / 'g16/resources.rs').read_text()
    engine = (asahi / 'g16/engine.rs').read_text()
    hw = (asahi / 'g16/hw.rs').read_text()
    sizes = '\n'.join(
        re.sub(r'^\s*pub\(crate\) ', 'pub ', line) for line in hw.splitlines()
        if re.match(r'\s*pub\(crate\) const (BASE_PB_SLOTS|WARM_PB_SLOTS|EXT_PB_SLOTS|PB_SLOTS|MAX_VMS):', line))
    pools_fns = '\n'.join(item(pools, s) for s in POOLS_FNS).replace('super::vm::', '')
    resources = resources.replace('super::hw::sizes::', 'sizes::')
    late = 'pub(crate) fn pb_stranded(' in resources
    if late:
        publish = item(engine, 'pub(crate) fn publish_checked(')
        for shape in ('match job.resources.pb_stranded(&job.vm) {', 'Ok(true) => continue,',
                      'Ok(false) => {', 'Err(_) => {}', 'if passes_gone || pb_stranded {'):
            assert shape in publish, f'engine.rs publish_checked no longer has: {shape}'
        consts = '\n'.join(line for line in resources.splitlines() if line.startswith('const LATE_PB_'))
        cache_fns = item(resources, 'fn grow_pb_ext(') + '\n' + item(resources, 'fn add_late_pb(')
        prepared_fns = '\n'.join(item(resources, s) for s in (
            'pub(crate) fn render(&self)', 'pub(crate) fn pb_slot_mask(', 'pub(crate) fn pb_stranded('))
        cell = 'SetOnce<Arc<PoolExtArena>>'
        fill = 'let cell = SetOnce::new(); if let Some(e) = e { cell.populate(e); } cell'
    else:
        # The engine before this change cancelled a render left without a slot.
        consts = 'const LATE_PB_IDLE: u8 = 0;'
        cache_fns = 'fn add_late_pb(&self, _vm: &VmState) {}'
        prepared_fns = '\n'.join(item(resources, s) for s in (
            'pub(crate) fn render(&self)', 'pub(crate) fn pb_slot_mask(')) + '''
    pub(crate) fn pb_stranded(&self, _vm: &Arc<VmState>) -> Result<bool> { Err(ENOSPC) }'''
        cell = 'Option<Arc<PoolExtArena>>'
        fill = 'e'
    if mutation == 'cancel-stranded':
        sig = 'pub(crate) fn pb_stranded(&self, vm: &Arc<VmState>) -> Result<bool> {'
        prepared_fns = mutate(prepared_fns, sig, sig + '\n        return Err(ENOSPC);', mutation)
    elif mutation == 'no-adopt':
        prepared_fns = mutate(prepared_fns, 'adopted |= cell.populate(ext.clone());', 'let _ = ext;', mutation)
    elif mutation == 'failed-holds':
        prepared_fns = mutate(prepared_fns, 'LATE_PB_FAILED => Err(ENOSPC),', 'LATE_PB_FAILED => Ok(false),', mutation)
    elif mutation == 'respawn':
        prepared_fns = mutate(prepared_fns, 'LATE_PB_ADDING => Ok(false),', '', mutation)
    return r'''
#![allow(dead_code, unused_imports, unused_variables, non_upper_case_globals)]
use std::cell::RefCell;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicI32, AtomicU32, AtomicU8, Ordering};
type Error = i32;
type Result<T = ()> = std::result::Result<T, Error>;
const EINVAL: Error = -22;
const ENOMEM: Error = -12;
const ENOSPC: Error = -28;
#[derive(Clone, Copy)] struct Flags;
const GFP_NOWAIT: Flags = Flags;
struct AllocError;
thread_local! {
    static WORK: RefCell<Vec<Box<dyn FnOnce()>>> = RefCell::new(Vec::new());
    static FAIL_ALLOC: RefCell<bool> = RefCell::new(false);
}
mod workqueue {
    pub struct Queue;
    pub fn system_dfl() -> &'static Queue { &Queue }
    impl Queue {
        pub fn try_spawn<F: FnOnce() + 'static>(&self, _: super::Flags, f: F) -> Result<(), super::AllocError> {
            super::WORK.with(|w| w.borrow_mut().push(Box::new(f)));
            Ok(())
        }
    }
}
/// Runs the queued work items off the device lock; returns how many ran.
fn run_work() -> usize {
    let work: Vec<_> = WORK.with(|w| w.borrow_mut().drain(..).collect());
    let n = work.len();
    for f in work { f() }
    n
}
fn queued_work() -> usize { WORK.with(|w| w.borrow().len()) }
struct Mutex<T>(std::sync::Mutex<T>);
impl<T> Mutex<T> {
    fn new(v: T) -> Self { Self(std::sync::Mutex::new(v)) }
    fn lock(&self) -> std::sync::MutexGuard<'_, T> { self.0.lock().unwrap() }
}
type SpinLock<T> = Mutex<T>;
struct SetOnce<T>(std::sync::OnceLock<T>);
impl<T> SetOnce<T> {
    fn new() -> Self { Self(std::sync::OnceLock::new()) }
    fn as_ref(&self) -> Option<&T> { self.0.get() }
    fn populate(&self, v: T) -> bool { self.0.set(v).is_ok() }
}
mod hw { pub mod sizes { ''' + sizes + r''' } }
use hw::sizes;
const BASE_PB_SLOTS: usize = sizes::BASE_PB_SLOTS;
const EXT_PB_SLOTS: usize = sizes::EXT_PB_SLOTS;
const VM_LAST_ENTRIES: usize = sizes::MAX_VMS as usize + 1;
mod mmu { pub struct Vm { pub closed: std::sync::atomic::AtomicBool }
          impl Vm { pub fn is_closed(&self) -> bool { self.closed.load(std::sync::atomic::Ordering::Acquire) } }
          pub struct VmBind; }
struct VmStatus(AtomicI32);
impl VmStatus { fn get(&self) -> i32 { self.0.load(Ordering::Acquire) } }
struct VmState { slot: u32, status: Arc<VmStatus>, vm: mmu::Vm }
fn vm(slot: u32) -> Arc<VmState> {
    Arc::new(VmState { slot, status: Arc::new(VmStatus(AtomicI32::new(0))), vm: mmu::Vm { closed: AtomicBool::new(false) } })
}
struct Lease;
impl Lease { fn quarantine(&self) {} }
type PbRecordLease = Lease;
type RenderUmaLease = Lease;
struct PbEpoch { _vm: Arc<VmState>, exposed: AtomicBool }
impl PbEpoch {
    fn scs(&self) -> bool { false }
    fn heap_blocks(&self) -> u32 { 512 }
    fn quarantine(&self) {}
    fn records_lease(&self) -> Arc<PbRecordLease> { Arc::new(Lease) }
}
fn epoch(vm: &Arc<VmState>) -> Arc<PbEpoch> { Arc::new(PbEpoch { _vm: vm.clone(), exposed: AtomicBool::new(true) }) }
#[derive(Default)] struct PbStats { kept: u64, released: u64 }
struct Pools {
    stats: PbStats,
    owners: [Option<Arc<PbEpoch>>; sizes::PB_SLOTS],
    retained_pb: [Option<Arc<PbRecordLease>>; sizes::PB_SLOTS],
    owner_vms: [Option<Arc<VmState>>; sizes::PB_SLOTS],
    owner_arenas: [Option<()>; sizes::PB_SLOTS],
    retained_uma: [Option<Arc<RenderUmaLease>>; sizes::PB_SLOTS],
    pending_vms: [Option<Arc<VmState>>; sizes::PB_SLOTS],
    pending_arenas: [Option<()>; sizes::PB_SLOTS],
    pending_uma: [Option<Arc<RenderUmaLease>>; sizes::PB_SLOTS],
    binds: [u64; sizes::PB_SLOTS],
    keep: [bool; sizes::PB_SLOTS],
    active: Option<usize>,
    pub_seq: u64,
    slot_seq: [u64; sizes::PB_SLOTS],
    undisplaced: [bool; sizes::PB_SLOTS],
    inflight: [u32; sizes::PB_SLOTS],
    quarantined: [bool; sizes::PB_SLOTS],
    abandoned: [Option<u64>; sizes::PB_SLOTS],
    quarantined_epochs: [Option<Arc<PbEpoch>>; sizes::PB_SLOTS],
    vm_last: [Option<Arc<PbEpoch>>; VM_LAST_ENTRIES],
    closed_vm_last: bool,
}
impl Pools {
    fn new() -> Self {
        Self { stats: PbStats::default(), owners: Default::default(), retained_pb: Default::default(),
               owner_vms: Default::default(), owner_arenas: Default::default(), retained_uma: Default::default(),
               pending_vms: Default::default(), pending_arenas: Default::default(), pending_uma: Default::default(),
               binds: [0; sizes::PB_SLOTS], keep: [false; sizes::PB_SLOTS], active: None, pub_seq: 0,
               slot_seq: [0; sizes::PB_SLOTS], undisplaced: [false; sizes::PB_SLOTS], inflight: [0; sizes::PB_SLOTS],
               quarantined: [false; sizes::PB_SLOTS], abandoned: [None; sizes::PB_SLOTS], quarantined_epochs: Default::default(),
               vm_last: std::array::from_fn(|_| None), closed_vm_last: false }
    }
    fn quarantined_mask(&self) -> u32 {
        (0..sizes::PB_SLOTS).filter(|&k| self.quarantined[k]).fold(0, |m, k| m | (1u32 << k))
    }
''' + pools_fns + r'''
}
''' + 'pub(crate) ' + item(resources, 'fn pick_base_pb_slots(') + r'''
struct FwObject;
struct PoolSet { heap: Arc<FwObject> }
impl PoolSet { fn heap(&self) -> &Arc<FwObject> { &self.heap } }
struct RenderArena { base_pb_slots: [usize; BASE_PB_SLOTS], pools: PoolSet }
struct Factory;
struct LiveToken;
struct PoolExtArena { hw_slot: usize }
impl PoolExtArena {
    fn new(_: &Factory, _: &mmu::VmBind, _: &mmu::Vm, _: &Arc<LiveToken>, local_idx: usize, hw_slot: usize,
           _: &Arc<FwObject>) -> Result<Arc<Self>> {
        assert_eq!(local_idx, BASE_PB_SLOTS + hw_slot - sizes::WARM_PB_SLOTS);
        if FAIL_ALLOC.with(|f| *f.borrow()) { return Err(ENOMEM); }
        Ok(Arc::new(Self { hw_slot }))
    }
}
struct Ready { render: Option<Arc<RenderArena>> }
struct Shared { quarantined_pb_mask: AtomicU32, publish_wake: AtomicBool }
impl Shared { fn wake_publish(&self) { self.publish_wake.store(true, Ordering::Release); } }
''' + consts + r'''
struct Cache {
    ready: Mutex<Ready>,
    closed: AtomicBool,
    pb_ext: SpinLock<[Option<Arc<PoolExtArena>>; EXT_PB_SLOTS]>,
    late_pb: AtomicU8,
    factory: Factory,
    bind: mmu::VmBind,
    live: Arc<LiveToken>,
    shared: Arc<Shared>,
}
impl Cache {
''' + cache_fns + r'''
}
struct Prepared {
    render: Option<Arc<RenderArena>>,
    render_scs: bool,
    pb_ext: [''' + cell + r'''; EXT_PB_SLOTS],
    cache: Option<Arc<Cache>>,
}
impl Prepared {
''' + prepared_fns + r'''
}

/// A VM's render arena and cache, as `Cache::prepare` makes them at its first render.
struct Client { vm: Arc<VmState>, cache: Arc<Cache> }
fn client(slot: u32, start: usize, pools: &Pools, shared: &Arc<Shared>) -> Client {
    let base = pick_base_pb_slots(start, pools.quarantined_mask());
    let cache = Arc::new(Cache {
        ready: Mutex::new(Ready { render: Some(Arc::new(RenderArena { base_pb_slots: base, pools: PoolSet { heap: Arc::new(FwObject) } })) }),
        closed: AtomicBool::new(false),
        pb_ext: Mutex::new(Default::default()),
        late_pb: AtomicU8::new(LATE_PB_IDLE),
        factory: Factory, bind: mmu::VmBind, live: Arc::new(LiveToken), shared: shared.clone(),
    });
    Client { vm: vm(slot), cache }
}
/// A job accepted now: it holds the recovery slots its VM has at this point.
fn accept(c: &Client, scs: bool) -> Prepared {
    let render = c.cache.ready.lock().render.clone();
    let snapshot = c.cache.pb_ext.lock().clone();
    Prepared { render, render_scs: scs, pb_ext: snapshot.map(|e| { ''' + fill + r''' }), cache: Some(c.cache.clone()) }
}
#[derive(Debug, PartialEq)]
enum Step { Published(usize), Held, Cancelled }
/// One pass of `publish_checked` over the job, with the engine drained.
fn engine_step(pools: &Pools, job: &Prepared, vm: &Arc<VmState>) -> Step {
    for _ in 0..16 {
        let (mask, home) = job.pb_slot_mask().unwrap();
        let stranded = pools.exhausted_for_mask_mode(vm, mask, home, job.render_scs);
        if stranded {
            match job.pb_stranded(vm) {
                Ok(true) => continue,
                Ok(false) => return Step::Held,
                Err(_) => return Step::Cancelled,
            }
        }
        return Step::Published(pools.pick_slot_in_mask_blocks_mode(vm, false, mask, home, 0, job.render_scs).unwrap());
    }
    panic!("FAIL line 9: the engine loops on a stranded render");
}
/// Publishes a render of `vm` on slot `k` and lets it retire normally.
fn render(pools: &mut Pools, vm: &Arc<VmState>, k: usize) {
    let binding = pools.bind(k, false);
    let seq = pools.publish_flight(k);
    pools.retire_flight(k, seq, &epoch(vm), binding, true).unwrap();
}
/// Drives the engine until the job is published or cancelled, running queued work in between.
fn settle(pools: &Pools, job: &Prepared, vm: &Arc<VmState>) -> Step {
    for _ in 0..8 {
        match engine_step(pools, job, vm) {
            Step::Held => {
                assert!(queued_work() <= 1, "FAIL line 4: a second addition was queued while one is under way");
                if run_work() == 0 {
                    panic!("FAIL line 3: the stranded render is held with nothing that adds a slot");
                }
            }
            step => return step,
        }
    }
    panic!("FAIL line 5: the stranded render is held for good")
}

/// g16batch case 2: client A renders, client B (the next VM, so its home is A's alt) hangs.
fn hang_next_to(pools: &mut Pools, shared: &Arc<Shared>) -> (Client, Client) {
    let a = client(1, 0, pools, shared);
    let b = client(2, 1, pools, shared);
    let base_a = a.cache.ready.lock().render.as_ref().unwrap().base_pb_slots;
    let base_b = b.cache.ready.lock().render.as_ref().unwrap().base_pb_slots;
    assert_eq!(base_b[0], base_a[1], "the next VM's home is this VM's alt");
    render(pools, &a.vm, base_a[0]);
    (a, b)
}
fn hang(pools: &mut Pools, shared: &Arc<Shared>, b: &Client) {
    let base_b = b.cache.ready.lock().render.as_ref().unwrap().base_pb_slots;
    let (mask, home) = (base_b.iter().fold(0u32, |m, &s| m | (1u32 << s)), base_b[0]);
    let k = pools.pick_slot_in_mask_blocks_mode(&b.vm, false, mask, home, 0, false).unwrap();
    assert_eq!(k, home, "the hung render cold-starts on its home slot");
    pools.bind(k, false);
    pools.publish_flight(k);
    pools.invalidate();
    pools.quarantine_flight(k, Some(epoch(&b.vm)));
    b.vm.status.0.store(-62, Ordering::Release);
    shared.quarantined_pb_mask.store(pools.quarantined_mask(), Ordering::Release);
}

fn main() {
    let shared = Arc::new(Shared { quarantined_pb_mask: AtomicU32::new(0), publish_wake: AtomicBool::new(false) });

    // 1. The render client A queued before B's render hung takes a recovery slot added after it.
    let mut pools = Pools::new();
    let (a, b) = hang_next_to(&mut pools, &shared);
    let queued = accept(&a, false);
    hang(&mut pools, &shared, &b);
    let (mask, home) = queued.pb_slot_mask().unwrap();
    assert!(pools.exhausted_for_mask_mode(&a.vm, mask, home, false), "the slot strand must reproduce");
    let step = engine_step(&pools, &queued, &a.vm);
    assert_ne!(step, Step::Cancelled, "FAIL line 1: the render queued before the hang was cancelled");
    assert_eq!(step, Step::Held);
    assert_eq!(engine_step(&pools, &queued, &a.vm), Step::Held);
    assert_eq!(queued_work(), 1, "FAIL line 4: one addition per stranded VM at a time");
    let step = settle(&pools, &queued, &a.vm);
    assert!(shared.publish_wake.load(Ordering::Acquire), "FAIL line 6: the addition does not repoll publication");
    match step {
        Step::Published(k) => assert!(k >= sizes::WARM_PB_SLOTS, "published on recovery slot {}", k),
        other => panic!("FAIL line 1: the render queued before the hang ended {:?}", other),
    }
    // A later job of the same VM holds the slot from its submission.
    let later = accept(&a, false);
    assert!(matches!(engine_step(&pools, &later, &a.vm), Step::Published(k) if k >= sizes::WARM_PB_SLOTS));
    println!("queued render published on a recovery slot added after it");

    // 2. An SCS render takes base slots only: still cancelled, never held.
    let mut pools = Pools::new();
    let (a, b) = hang_next_to(&mut pools, &shared);
    let scs = accept(&a, true);
    hang(&mut pools, &shared, &b);
    assert_eq!(engine_step(&pools, &scs, &a.vm), Step::Cancelled, "FAIL line 7: an SCS render is held");
    assert_eq!(queued_work(), 0);

    // 3. No recovery slot can be added (allocation fails): cancelled, not held, and the VM may
    //    try again for its next stranded render.
    let mut pools = Pools::new();
    let (a, b) = hang_next_to(&mut pools, &shared);
    let queued = accept(&a, false);
    hang(&mut pools, &shared, &b);
    FAIL_ALLOC.with(|f| *f.borrow_mut() = true);
    let step = settle(&pools, &queued, &a.vm);
    FAIL_ALLOC.with(|f| *f.borrow_mut() = false);
    assert_eq!(step, Step::Cancelled, "FAIL line 8: a render no slot can be added for is not cancelled");
    let next = accept(&a, false);
    assert!(matches!(settle(&pools, &next, &a.vm), Step::Published(k) if k >= sizes::WARM_PB_SLOTS),
            "FAIL line 8: a failed addition blocks the VM's next render");

    // 4. Every recovery slot quarantined: cancelled after the base slot runs out, never held.
    let mut pools = Pools::new();
    let (a, b) = hang_next_to(&mut pools, &shared);
    let queued = accept(&a, false);
    hang(&mut pools, &shared, &b);
    for k in sizes::WARM_PB_SLOTS..sizes::PB_SLOTS {
        pools.quarantined[k] = true;
    }
    shared.quarantined_pb_mask.store(pools.quarantined_mask(), Ordering::Release);
    assert_eq!(settle(&pools, &queued, &a.vm), Step::Cancelled, "FAIL line 8: held with no slot left to add");
    println!("ok");
}
'''


def run(root, mutation, work):
    name = mutation or 'control'
    src = Path(work) / f'{name}.rs'
    exe = Path(work) / name
    src.write_text(fixture(root, mutation))
    build = subprocess.run(['rustc', '--edition=2021', '-O', '-C', 'overflow-checks=on',
                            '-o', str(exe), str(src)], capture_output=True, text=True)
    if build.returncode:
        raise RuntimeError(f'{name} does not compile:\n{build.stderr}')
    result = subprocess.run([str(exe)], capture_output=True, text=True, timeout=60)
    return result.returncode, result.stdout + result.stderr


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mutations', action='store_true')
    parser.add_argument('--root', type=Path, default=ROOT)
    args = parser.parse_args()
    with tempfile.TemporaryDirectory(prefix='g16-late-pb-spare-') as work:
        code, output = run(args.root, None, work)
        print(output.strip())
        if code:
            print('FAIL control')
            return 1
        print('PASS control')
        if not args.mutations:
            return 0
        killed = 0
        names = ('cancel-stranded', 'no-adopt', 'failed-holds', 'respawn')
        for name in names:
            code, output = run(args.root, name, work)
            if code and 'panicked at' in output:
                killed += 1
                lines = output.splitlines()
                print(f'KILLED {name}: ' + next((line for line in lines if 'FAIL line' in line),
                                                next(line for line in lines if 'panicked' in line)))
            else:
                print(f'SURVIVED {name}:\n{output}')
        print(f'{killed}/{len(names)} mutants killed')
        return 0 if killed == len(names) else 1


if __name__ == '__main__':
    raise SystemExit(main())
