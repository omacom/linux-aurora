#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Run the production worker that grows an idle VM's render memory again, without a GPU."""
from common import kernel_root, output_dir, rustc, sha
import json
import subprocess

root = kernel_root()
out = output_dir()
out.mkdir(parents=True, exist_ok=True)
g16 = root / 'drivers/gpu/drm/asahi/g16'
resources = (g16 / 'resources.rs').read_text()


def item(text, marker):
    start = text.index(marker)
    end = text.index('{', start) + 1
    depth = 1
    while depth:
        depth += (text[end] == '{') - (text[end] == '}')
        end += 1
    return text[start:end]


sleep = (g16 / 'sleep.rs').read_text()
join = item(sleep, 'fn join_workers(')
assert 'self.grow_wq.drain();' in join, 'a system sleep must join the worker'
prepare = item(resources, 'pub(crate) fn prepare(\n        self: &Arc<Self>')
wait = item(prepare, 'while render')
assert 'quarantine_required_render_slots(' in wait, 'only a VM short of slots may wait'
assert 'ready.grow.cancel();' in wait
assert prepare.count('grow_ended.wait') == 1
for new in ('RenderExtArena::new(', 'PbHeapExtArena::new('):
    before = prepare[:prepare.index(new)]
    assert 'grow.background()' in before[before.rindex('.is_none() {'):], \
        new + ' a VM that gave memory back must not build it in SUBMIT'

source = r'''
#![allow(dead_code)]
use std::sync::atomic::{AtomicBool, AtomicI32, AtomicU32, AtomicU64, Ordering};
use std::sync::{Arc, MutexGuard};

pub const GFP_KERNEL: u32 = 0;
const EXT_RENDER_TIERS: [(usize, usize); 4] = [(2, 8), (8, 18), (18, 32), (32, 48)];
const PB_HEAP_EXT_TIERS: [(u32, u32); 2] = [(512, 1024), (1024, 2048)];
const fn render_ext_tier_bytes(slots: usize) -> (u64, u64) { (slots as u64, 0) }
const fn pb_heap_ext_tier_bytes(blocks: u32) -> (u64, u64) { (blocks as u64, 0) }

#[path = "__IDLE_EXT__"]
mod idle_ext_source;
use idle_ext_source as idle_ext;
mod pools {
    use super::*;
    pub struct Stats { pub ext_regrown: AtomicU64 }
    pub static UMA_SHRINK: Stats = Stats { ext_regrown: AtomicU64::new(0) };
    pub mod uma_shrink { pub const IDLE_SHRINK_MS: u32 = 5000; }
}
mod engine { pub fn now_ns() -> u64 { 1 } }
// The extracted code names its siblings through `super`.
mod resources {
use super::*;

struct Mutex<T>(std::sync::Mutex<T>);
impl<T> Mutex<T> {
    fn lock(&self) -> MutexGuard<'_, T> { self.0.lock().unwrap() }
    fn is_free(&self) -> bool { self.0.try_lock().is_ok() }
}
struct CondVar(AtomicU32);
impl CondVar { fn notify_all(&self) { self.0.fetch_add(1, Ordering::Relaxed); } }

/// Counts what is alive of it.
struct Alive(Arc<AtomicI32>);
impl Alive { fn new(n: &Arc<AtomicI32>) -> Self { n.fetch_add(1, Ordering::Relaxed); Self(n.clone()) } }
impl Drop for Alive { fn drop(&mut self) { self.0.fetch_sub(1, Ordering::Relaxed); } }

struct PoolSet;
impl PoolSet { fn heap_blocks(&self) -> u32 { 512 } }
struct RenderArena { pools: PoolSet }
struct RenderExtArena { passes: Vec<()>, _alive: Alive }
struct PbHeapExtArena { blocks: u32, _alive: Alive }

struct Status(AtomicI32);
impl Status { fn get(&self) -> i32 { self.0.load(Ordering::Relaxed) } }
struct Vm(AtomicBool);
impl Vm { fn is_closed(&self) -> bool { self.0.load(Ordering::Relaxed) } }
struct VmState { status: Status, vm: Vm }

struct Queue { jobs: std::sync::Mutex<Vec<Box<dyn FnOnce() + Send>>>, full: AtomicBool }
impl Queue {
    fn try_spawn(&self, _f: u32, job: impl FnOnce() + Send + 'static) -> Result<(), ()> {
        if self.full.load(Ordering::Relaxed) { return Err(()); }
        self.jobs.lock().unwrap().push(Box::new(job));
        Ok(())
    }
    fn len(&self) -> usize { self.jobs.lock().unwrap().len() }
    fn run(&self) { let jobs = std::mem::take(&mut *self.jobs.lock().unwrap()); for j in jobs { j(); } }
}
struct Shared { crashed: AtomicBool, sleeping: AtomicBool, grow_wq: Queue, armed: AtomicU32 }
impl Shared { fn arm_uma_shrink(&self, _ms: u32) { self.armed.fetch_add(1, Ordering::Relaxed); } }

struct Ready {
    render: Option<Arc<RenderArena>>,
    render_ext: [Option<Arc<RenderExtArena>>; 4],
    pb_heap_ext: [Option<Arc<PbHeapExtArena>>; 2],
    grow: idle_ext::Grow,
}
__READY__
__TIER__

/// Runs while the worker builds a tier.
type During = Box<dyn FnMut(&Cache, &VmState, (usize, usize)) -> bool + Send>;
struct Cache {
    ready: Mutex<Ready>,
    closed: AtomicBool,
    grow_ended: CondVar,
    shared: Arc<Shared>,
    alive: Arc<AtomicI32>,
    during: std::sync::Mutex<Option<During>>,
    built: std::sync::Mutex<Vec<(usize, usize)>>,
}
impl Cache {
    __MAY_GROW__
    __START__
    __GROW__

    fn build_ext(&self, vm: &VmState, tier: (usize, usize), base: u32) -> Option<GrownTier> {
        assert!(self.ready.is_free(), "the VM's lock must not be held while a tier is built");
        assert_eq!(base, 512);
        self.built.lock().unwrap().push(tier);
        let during = self.during.lock().unwrap().take();
        if let Some(mut during) = during {
            let ok = during(self, vm, tier);
            *self.during.lock().unwrap() = Some(during);
            if !ok { return None; }
        }
        let alive = Alive::new(&self.alive);
        Some(if tier.0 == idle_ext::SLOTS {
            let (start, end) = EXT_RENDER_TIERS[tier.1];
            GrownTier::Slots(Arc::new(RenderExtArena { passes: vec![(); end - start], _alive: alive }))
        } else {
            let (start, end) = PB_HEAP_EXT_TIERS[tier.1];
            GrownTier::Heap(Arc::new(PbHeapExtArena { blocks: end - start, _alive: alive }))
        })
    }

    /// As `prepare()` does for a VM that wants `slots` and `heap` tiers.
    fn submit(self: &Arc<Self>, vm: &Arc<VmState>, now: u64, slots: usize, heap: usize) {
        let mut ready = self.ready.lock();
        ready.grow.want(idle_ext::SLOTS, slots);
        ready.grow.want(idle_ext::HEAP, heap);
        let backed = ready.backed_tiers();
        if ready.grow.start(backed, now) && !self.start_grow_ext(vm) {
            ready.grow.refused(now);
            ready.grow.stopped();
        }
    }
    fn backed(&self) -> [usize; 2] { self.ready.lock().backed_tiers() }
    fn running(&self) -> bool { self.ready.lock().grow.running() }
    fn alive(&self) -> i32 { self.alive.load(Ordering::Relaxed) }
    fn during(&self, f: impl FnMut(&Cache, &VmState, (usize, usize)) -> bool + Send + 'static) {
        *self.during.lock().unwrap() = Some(Box::new(f));
    }
}

/// A VM that gave its grown memory back.
fn setup() -> (Arc<Cache>, Arc<VmState>) {
    let mut grow = idle_ext::Grow::default();
    grow.gave_back();
    let cache = Arc::new(Cache {
        ready: Mutex(std::sync::Mutex::new(Ready {
            render: Some(Arc::new(RenderArena { pools: PoolSet })),
            render_ext: [const { None }; 4],
            pb_heap_ext: [const { None }; 2],
            grow,
        })),
        closed: AtomicBool::new(false),
        grow_ended: CondVar(AtomicU32::new(0)),
        shared: Arc::new(Shared {
            crashed: AtomicBool::new(false),
            sleeping: AtomicBool::new(false),
            grow_wq: Queue { jobs: std::sync::Mutex::new(Vec::new()), full: AtomicBool::new(false) },
            armed: AtomicU32::new(0),
        }),
        alive: Arc::new(AtomicI32::new(0)),
        during: std::sync::Mutex::new(None),
        built: std::sync::Mutex::new(Vec::new()),
    });
    let vm = VmState { status: Status(AtomicI32::new(0)), vm: Vm(AtomicBool::new(false)) };
    (cache, Arc::new(vm))
}
const S: usize = idle_ext::SLOTS;
const H: usize = idle_ext::HEAP;

#[test]
fn a_submit_only_starts_the_worker() {
    let (cache, vm) = setup();
    cache.submit(&vm, 1, 2, 0);
    assert_eq!(cache.backed(), [0, 0]);
    // More submits meanwhile, one of which wants more.
    cache.submit(&vm, 2, 2, 0);
    cache.submit(&vm, 3, 3, 1);
    assert_eq!(cache.shared.grow_wq.len(), 1, "one worker per VM");
    cache.shared.grow_wq.run();
    assert_eq!(cache.backed(), [3, 1]);
    assert_eq!(*cache.built.lock().unwrap(), [(S, 0), (S, 1), (S, 2), (H, 0)]);
    assert!(!cache.running());
    assert_eq!(cache.grow_ended.0.load(Ordering::Relaxed), 1);
    assert_eq!(cache.shared.armed.load(Ordering::Relaxed), 1, "idle release must look again");
    cache.submit(&vm, 4, 3, 1);
    assert_eq!(cache.shared.grow_wq.len(), 0, "the VM has all it wants");
}

#[test]
fn a_submit_while_a_tier_is_built_is_not_lost() {
    let (cache, vm) = setup();
    let mut more = true;
    cache.during(move |cache, _, _| {
        if std::mem::take(&mut more) {
            cache.ready.lock().grow.want(S, 2);
        }
        true
    });
    cache.submit(&vm, 1, 1, 0);
    cache.shared.grow_wq.run();
    assert_eq!(cache.backed(), [2, 0]);
}

/// `end` happens while the second of three tiers is built.
fn ended_by(end: fn(&Cache, &VmState)) -> (Arc<Cache>, Arc<VmState>) {
    let (cache, vm) = setup();
    cache.during(move |cache, vm, tier| {
        if tier == (S, 1) {
            end(cache, vm);
        }
        true
    });
    cache.submit(&vm, 1, 3, 0);
    cache.shared.grow_wq.run();
    assert_eq!(*cache.built.lock().unwrap(), [(S, 0), (S, 1)], "nothing is built any more");
    assert_eq!(cache.backed(), [1, 0], "a tier no longer wanted is not kept");
    assert_eq!(cache.alive(), 1, "and goes");
    assert!(!cache.running());
    assert_eq!(cache.grow_ended.0.load(Ordering::Relaxed), 1);
    (cache, vm)
}

#[test]
fn a_vm_that_ends_takes_no_tier() {
    ended_by(|_, vm| vm.status.0.store(1, Ordering::Relaxed));
    ended_by(|_, vm| vm.vm.0.store(true, Ordering::Relaxed));
    ended_by(|cache, _| cache.closed.store(true, Ordering::Relaxed));
    ended_by(|cache, _| cache.shared.crashed.store(true, Ordering::Relaxed));
}

#[test]
fn a_closed_vm_takes_its_references_back() {
    let (cache, vm) = setup();
    cache.submit(&vm, 1, 1, 0);
    // Closed before the worker ran at all.
    cache.closed.store(true, Ordering::Relaxed);
    cache.shared.grow_wq.run();
    assert!(cache.built.lock().unwrap().is_empty());
    assert_eq!((Arc::strong_count(&cache), Arc::strong_count(&vm)), (1, 1));
}

#[test]
fn a_sleep_ends_the_worker_and_the_vm_grows_after_it() {
    let (cache, vm) = ended_by(|cache, _| cache.shared.sleeping.store(true, Ordering::Relaxed));
    *cache.during.lock().unwrap() = None;
    // None is started during it.
    cache.submit(&vm, 2, 3, 0);
    assert!(!cache.running() && cache.shared.grow_wq.len() == 0);
    cache.shared.sleeping.store(false, Ordering::Relaxed);
    cache.submit(&vm, 10_000_000_000, 3, 0);
    cache.shared.grow_wq.run();
    assert_eq!(cache.backed(), [3, 0]);
}

#[test]
fn a_vm_that_goes_idle_takes_no_tier_and_grows_later() {
    let (cache, vm) = ended_by(|cache, _| cache.ready.lock().grow.gave_back());
    *cache.during.lock().unwrap() = None;
    cache.submit(&vm, 2, 2, 0);
    cache.shared.grow_wq.run();
    assert_eq!(cache.backed(), [2, 0]);
}

#[test]
fn a_hang_gets_the_tiers_to_build_in_the_submit() {
    // prepare() cancels and waits until the worker ended.
    let (cache, _) = ended_by(|cache, _| cache.ready.lock().grow.cancel());
    assert!(!cache.running());
}

#[test]
fn refused_memory_leaves_the_vm_as_it_is() {
    let (cache, vm) = setup();
    cache.during(|_, _, tier| tier != (S, 1));
    cache.submit(&vm, 1, 3, 1);
    cache.shared.grow_wq.run();
    assert_eq!(cache.backed(), [1, 0]);
    assert_eq!(*cache.built.lock().unwrap(), [(S, 0), (S, 1)]);
    for now in [2, 3, 4] {
        cache.submit(&vm, now, 3, 1);
    }
    assert_eq!(cache.shared.grow_wq.len(), 0, "not tried again at once");
    *cache.during.lock().unwrap() = None;
    cache.submit(&vm, 2_000_000_000, 3, 1);
    cache.shared.grow_wq.run();
    assert_eq!(cache.backed(), [3, 1]);
}

#[test]
fn a_worker_that_cannot_start_is_not_waited_for() {
    let (cache, vm) = setup();
    cache.shared.grow_wq.full.store(true, Ordering::Relaxed);
    cache.submit(&vm, 1, 1, 0);
    assert!(!cache.running());
    cache.shared.grow_wq.full.store(false, Ordering::Relaxed);
    cache.submit(&vm, 2_000_000_000, 1, 0);
    cache.shared.grow_wq.run();
    assert_eq!(cache.backed(), [1, 0]);
}
}
'''
for placeholder, marker in (
    ('__READY__', 'impl Ready {'),
    ('__TIER__', 'enum GrownTier {'),
    ('__MAY_GROW__', 'fn may_grow('),
    ('__START__', 'fn start_grow_ext('),
    ('__GROW__', 'fn grow_ext('),
):
    assert resources.count(marker) == 1, marker
    source = source.replace(placeholder, item(resources, marker))
source = source.replace('__IDLE_EXT__', str(g16 / 'pools/idle_ext.rs'))
test = out / 'grow-ext.rs'
test.write_text(source)
binary = out / 'check-grow-ext'
subprocess.run(rustc() + ['--edition=2021', '--test', str(test), '-o', str(binary)], check=True)
result = subprocess.run([str(binary), '--nocapture'], check=True, stdout=subprocess.PIPE,
                        stderr=subprocess.STDOUT, text=True)
print(result.stdout, end='')
(out / 'grow-ext.json').write_text(json.dumps({
    'passed': True,
    'cpu_only': True,
    'source_sha256': {name: sha(g16 / name) for name in
                      ('resources.rs', 'sleep.rs', 'pools/idle_ext.rs')},
}, indent=2) + '\n')
