#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Compute publication allocates nothing: SUBMIT provisions, publication takes.

A fresh G17 compute queue is built for a QID that publication reserves from
firmware state. Its objects (the pool's control and state, the kick ring, the
graph's objects: `compute::Kit`; the pool pages and descriptor ring) are
allocated without one, and binding them to the QID only stores:

- `ComputePool::bind`, `kick::Queue::compute`, `Graph::new` and
  `Queue::new_channel` allocate no device memory;
- `Kit::new` allocates the kit through an Allocator.

A compute SUBMIT allocates them (`Backend::provision_compute`): the pool pages
and ring charged to the client, the kit as device memory. Its claim is taken
before, and every compute command of the SUBMIT is provisioned before its first
command is queued (compiled: a refused or interrupted provision after a render
command leaves nothing queued and no claim held). Publication only takes from the
owner's spares, and what a queue gives back returns to its owner:

- the publication paths (`shared_compute`, `build_compute`, `install_fresh`,
  `rearm_vacant`, `grow_compute`, `try_add_compute_sibling`,
  `finish_uninstalled_compute`) allocate no device memory;
- every place a queue gives backing back keeps it for its owner; close and the
  pool pass free spares; another open owner's backing is never bound;
- compiled: the production `keep_backing`, `Reserve::give_back`, `Vacated`'s drop,
  `stock` and `trim_reserves` with the production spare bookkeeping keep a claimed
  owner's backing, return it only once its client views are gone, free an idle or
  unknown owner's and pages whose tables cannot be reset, and free every spare
  exactly once.
- compiled: the production retire_for_cold_boot() (the firmware reboot after a hibernation
  restore) keeps the SUBMIT-prepared shared aperture, scheduler and owner reserves, and
  install_compute_shared() installs the aperture afterwards.

--mutation allocating-bind / allocating-graph / publication-allocates /
claim-after-provision / provision-in-enqueue / m5-reset-allocates / reset-fail-silent / closed-provision-ok / cold-boot-drops-prepared / free-returned / bind-other-owner / kit-needs-qid /
keep-idle / return-before-unmap / submit-no-reclaim / reclaim-unbounded inject a fault and
must be caught.
"""
import os
import subprocess
import tempfile
import argparse
import re
import sys
from pathlib import Path

G17 = Path(__file__).resolve().parents[2] / 'drivers/gpu/drm/asahi/g17'
# Calls that allocate device memory (or build an Allocator for it).
ALLOCATING = re.compile(r'\balloc\b|Allocator\s*\{|\.allocate\(|KernelObject::|for_compute\(|'
                        r'DescriptorRing::new\(|Kit::new\(|PoolObjects::new\(|ComputeRing::new\(|'
                        r'GraphObjects::new\(|ComputeShared::new\(|ComputeScheduler::new\(')


def item(text, signature):
    start = text.index(signature)
    begin = text.index('{', start)
    depth, end = 1, begin + 1
    while depth:
        depth += (text[end] == '{') - (text[end] == '}')
        end += 1
    return text[start:end]


def code(text):
    return '\n'.join(l.split('//')[0] for l in text.split('\n'))


def sources(mutation):
    files = {name: (G17 / name).read_text() for name in
             ['freelist.rs', 'kick.rs', 'queue/compute.rs', 'runtime.rs', 'runtime/backend.rs',
              'queue/mod.rs', 'queue/compute/reserve.rs', 'fw/m5/pool.rs', 'runtime/render.rs', 'initdata.rs']}
    if mutation == 'allocating-bind':
        files['freelist.rs'] = files['freelist.rs'].replace(
            '        let PoolObjects { control, state } = objects;',
            '        let PoolObjects { control, state } = objects;\n'
            '        let _ = alloc.kernel(CONTROL_SIZE, 0, mmu::PROT_GPU_FW_SHARED_RW, CpuMap::WriteCombined);', 1)
    elif mutation == 'allocating-graph':
        files['queue/compute.rs'] = files['queue/compute.rs'].replace(
            '        let graph_va = graph.gpu_va();',
            '        let ring = DescriptorRing::new(alloc, objects)?;\n        let graph_va = graph.gpu_va();', 1)
    elif mutation == 'publication-allocates':
        files['runtime.rs'] = files['runtime.rs'].replace(
            '        let Some((pages, ring)) = firmware.queues.take_set(self.owner, required) else {',
            '        let pages = super::freelist::Pages::for_compute(&alloc, required, None)?;\n'
            '        let Some((pages, ring)) = firmware.queues.take_set(self.owner, required) else {', 1)
    elif mutation == 'claim-after-provision':
        files['queue/mod.rs'] = files['queue/mod.rs'].replace(
            '                    entry.claim = Some(super::context::ComputeClaim::new(&self.context));\n'
            '                    self.ensure_compute(command)?;\n',
            '                    self.ensure_compute(command)?;\n'
            '                    entry.claim = Some(super::context::ComputeClaim::new(&self.context));\n', 1)
    elif mutation == 'provision-in-enqueue':
        # Back to provisioning each command as it is queued, after earlier commands are.
        files['queue/mod.rs'] = files['queue/mod.rs'].replace(
            '                    self.ensure_compute(command)?;\n', '', 1).replace(
            '        if (engine == Engine::Compute) != claim.is_some() {\n            return Err(EIO);\n        }\n',
            '        if (engine == Engine::Compute) != claim.is_some() {\n            return Err(EIO);\n        }\n'
            '        if let Some(command @ Validated::Compute { .. }) = &entry.command {\n'
            '            self.ensure_compute(command)?;\n        }\n', 1)
    elif mutation == 'm5-reset-allocates':
        files['freelist.rs'] = files['freelist.rs'].replace(
            '        let first = self.backing.gpu_va() + tables as u64;\n',
            '        let first = self.backing.gpu_va() + tables as u64;\n'
            '        let blocks = KVec::<u64>::with_capacity(geometry.blocks, GFP_KERNEL)?;\n', 1)
    elif mutation == 'reset-fail-silent':
        files['queue/compute/reserve.rs'] = files['queue/compute/reserve.rs'].replace(
            '(!kernel::warn_on!(pages.reset().is_err())).then_some(pages)', 'pages.reset().is_ok().then_some(pages)', 1)
    elif mutation == 'closed-provision-ok':
        files['runtime.rs'] = files['runtime.rs'].replace(
            '        if closed {\n            return Err(ECANCELED);\n        }\n', '', 1)
    elif mutation == 'cold-boot-drops-prepared':
        # As before the shared objects were prepared at SUBMIT: the cold boot forgot what was in flight.
        files['runtime/render.rs'] = files['runtime/render.rs'].replace(
            '        self.replay_outer_wait = None;\n',
            '        self.prepared_shared = None;\n        self.prepared_scheduler = None;\n        self.reserves.clear();\n'
            '        self.replay_outer_wait = None;\n', 1)
    elif mutation == 'free-returned':
        files['runtime.rs'] = files['runtime.rs'].replace(
            '                keep_backing(&self.reserves, &mut vacated);\n', '', 1)
    elif mutation == 'bind-other-owner':
        files['runtime.rs'] = files['runtime.rs'].replace(
            '            if !queue.pool_fits(required) || !queue.pool_serves(context.vm())\n'
            '                || !queue.backing_free_for(owner)\n',
            '            if !queue.pool_fits(required) || !queue.pool_serves(context.vm())\n', 1)
    elif mutation == 'kit-needs-qid':
        files['runtime.rs'] = files['runtime.rs'].replace(
            '!Self::holds_queue(&self.compute, owner);', '!Self::holds_queue(&self.compute, owner) && self.compute_qid_fits();', 1)
    elif mutation == 'return-before-unmap':
        files['queue/compute.rs'] = files['queue/compute.rs'].replace(
            '        self.drop_aliases();\n        reserve.give_back(', '        reserve.give_back(', 1)
    elif mutation == 'submit-no-reclaim':
        files['runtime.rs'] = files['runtime.rs'].replace(
            'self.wait_channels(observed, &admission, true, min_span)', 'Err::<(), _>(EBUSY)', 1)
    elif mutation == 'reclaim-unbounded':
        files['runtime.rs'] = files['runtime.rs'].replace(
            'Err(error) if error == EBUSY => return Err(ENOSPC),', 'Err(error) if error == EBUSY => {}', 1)
    elif mutation == 'kit-kept-bound':
        files['runtime.rs'] = files['runtime.rs'].replace(
            'if reserve.kit_unused && deferred.vacated_room() {', 'if false {', 1)
    elif mutation == 'kit-freed-without-queue':
        files['runtime.rs'] = files['runtime.rs'].replace(
            'if reserve.kit_unused && !Self::holds_queue(&self.compute, reserve.owner) {', 'if false {', 1)
    elif mutation == 'kit-dropped-for-sibling':
        files['runtime.rs'] = files['runtime.rs'].replace(
            '        target.kit_unused &= kit.is_none();\n', '', 1)
    elif mutation == 'keep-idle':
        files['runtime.rs'] = files['runtime.rs'].replace(
            '    if !reserve.context.compute_claimed() {\n        return;\n    }\n', '', 1)
    return files


# (file, signature, why it must not allocate)
BINDS = [
    ('freelist.rs', 'pub(crate) fn bind(objects: PoolObjects', 'binding pool objects to a QID'),
    ('kick.rs', 'pub(crate) fn compute(ring: ComputeRing', 'binding a kick ring to a QID'),
    ('queue/compute.rs', 'fn initialize(graph: &mut KernelObject', "writing an owner's queue record"),
    ('queue/compute.rs', 'fn new(\n        objects: GraphObjects', 'assembling a fresh graph'),
    ('queue/compute.rs', 'pub(crate) fn new_channel(', 'assembling a fresh queue'),
]


# Publication paths, which take from the owner's spares and allocate no device memory.
PUBLICATION = ['    fn shared_compute(', '    fn install_fresh(', '    fn grow_compute(', '    fn rearm_vacant(',
               '    fn build_compute(', '    fn try_add_compute_sibling(', '    fn finish_uninstalled_compute(']


def ordered(text, *parts):
    position = 0
    for part in parts:
        position = text.find(part, position)
        if position < 0:
            return False
        position += len(part)
    return True


def structure(files):
    failures = []
    runtime = files['runtime.rs']
    for signature in PUBLICATION:
        body = item(runtime, signature)
        for m in ALLOCATING.finditer(code(body)):
            failures.append(f'FAIL line {runtime.count(chr(10), 0, runtime.index(signature)) + 1}: runtime.rs: '
                            f'publication {signature.strip()} allocates ({m.group(0)})')
    backend = files['runtime/backend.rs']
    provision = item(runtime, '    fn try_provision_backing(')
    channel = item(files['queue/compute.rs'], 'pub(crate) fn new_channel(')
    fresh = item(runtime, '    fn install_fresh(')
    checks = {
        'failed channel construction returns the kit, pages and ring to their owner':
            ordered(channel, 'KBox::<Self>::new_uninit', 'Graph::map_binding(', 'install_row(', 'backing.take()')
            and '?' not in channel.split('backing.take()', 1)[1],
        'a failed build restores the reservation':
            ordered(fresh, 'Queue::new_channel(', 'cancel_compute(reservation)', 'put_back(self.owner, Some(pages), Some(ring), Some(kit))'),
        'M5 pool population uses the DRM opener':
            'client.charging(|| alloc.lower_user_charged(' in files['freelist.rs'],
        'charged backing from a closed owner cannot be rebound to a different client':
            'self.backing_owner == Some(owner)' in item(files['queue/compute.rs'], 'pub(crate) fn backing_free_for('),
        'SUBMIT provisions before validation returns': 'self.provision_compute(required)' in item(backend, '    fn ensure_compute('),
        # A closed queue's commands are cancelled at publication (admission_open): its SUBMIT says so.
        'a queue closed while provisioning fails its SUBMIT with ECANCELED': ordered(
            provision, 'let closed = self.closed.load(Ordering::Acquire);', '_ => (compute::Vacated::spares(pages, ring, kit), reserve, false),',
            'if closed {\n            return Err(ECANCELED);\n        }', 'Ok(())'),
        'SUBMIT charges pages and ring to the client, the kit is device memory': ordered(
            provision, 'let charged = super::object::Allocator { dev: &dev, uat: &uat, client };',
            'let device = super::object::Allocator { dev: &dev, uat: &uat, client: None };',
            'super::freelist::Pages::for_compute(&charged, required, client)',
            'compute::DescriptorRing::new(&charged, &objects)',
            'crate::memacct::device_memory(|| compute::Kit::new(', 'firmware.queues.stock('),
        'every compute command is provisioned before the first command is queued': ordered(
            item(files['queue/mod.rs'], '    fn submit('), 'for entry in pending.iter_mut() {',
            'self.ensure_compute(command)?;', 'self.enqueue(')
            and 'ensure_compute' not in item(files['queue/mod.rs'], '    fn enqueue('),
        'a queued compute command carries the claim taken before its provision': ordered(
            item(files['queue/mod.rs'], '    fn enqueue('), 'let claim = entry.claim.take();',
            'Packet::new(', 'claim,', '.enqueue(packet'),
        # Pages given back are reset on the completion and publication workers.
        'M5 pool tables are written again without allocating': not re.search(r'\bK[V]?Vec\b|KBox|GFP_', code(
            item(files['freelist.rs'], '    fn populate_m5(') + item(files['fw/m5/pool.rs'], 'fn validate_blocks(')
            + item(files['fw/m5/pool.rs'], 'pub(crate) fn encode_directory(')
            + item(files['fw/m5/pool.rs'], 'pub(crate) fn encode_freelist('))),
        'given-back pools go to their owner': 'keep_backing(&self.reserves, &mut vacated);' in item(runtime, 'pub(super) fn observe_pool_releases('),
        'recycled rings go to their owner': 'keep_backing(&self.queues.reserves, &mut vacated);' in item(runtime, 'pub(in crate::g17) fn service_compute_pools('),
        # Resetting may allocate, and the pages may still be mapped where they map again.
        'returned backing goes back off the device mutex': 'return_to(' in item(runtime, 'fn keep_backing(')
            and not re.search(r'reset\(|put_pages\(|put_ring\(', item(runtime, 'fn keep_backing(')),
        'the pool pass frees idle owners\' spares': 'self.queues.trim_reserves(deferred);' in item(runtime, 'pub(in crate::g17) fn service_compute_pools('),
        'growth keeps the smaller pages': 'firmware.queues.keep_returned(&mut old);' in item(runtime, '    fn grow_compute('),
        'a never-published queue gives its backing back': ordered(item(runtime, '    fn finish_uninstalled_compute('),
            'queue.take_backing()', 'drop(queue);', 'backing.drop_aliases();', 'cancel_compute(reservation)?;',
            'firmware.queues.keep_returned(&mut backing);', 'drop(state);', 'drop(backing);'),
        'close frees the spares off the device mutex': ordered(item(backend, '    fn release_queue('),
            'firmware.queues.close_reserve(self.owner);', 'drop(state);', 'drop(reserve);'),
        'another open owner\'s backing is not bound': all(
            '!queue.backing_free_for(owner)' in item(runtime, sig) for sig in
            ['    fn bind_reusable(', '    pub(super) fn rebind_compute(']) and
            'queue.pool_serves(vm) && queue.backing_free_for(owner)' in item(runtime, '    fn sibling_source('),
        # Else a QID freed after SUBMIT would find the owner with no kit and no queue to share.
        'a queue-less owner always gets a kit': 'compute_qid_fits' not in item(runtime, '    pub(super) fn compute_lacks('),
        'a queue refuses another open owner\'s backing': '!self.backing_free_for(owner)' in item(files['queue/compute.rs'], '    fn bind_owner_channel('),
        # #4512: idle pools hold the lower range a SUBMIT allocates from.
        'a SUBMIT short of lower range gives idle pools back before refusing': ordered(
            item(runtime, '    fn provision_backing('), 'let observed = self.shared.channels.observe();',
            'self.try_provision_backing(required)', 'self.wait_channels(observed, &admission, true, min_span)',
            'return Err(ENOSPC)'),
        'SUBMIT provisions under a preparation lease and stocks only for current firmware': ordered(
            provision, 'self.shared.preparations.enter(true)?', 'lease.is_current()', 'firmware.queues.stock('),
        'only backing that is freed counts as reclaim progress':
            'vacated.frees_backing()' in item(runtime, '    fn reclaim_capacity('),
        'a re-arm without its set recalls it, its ring from smaller pages too':
            'recall_backing(self.owner, required, true)' in item(runtime, '    fn rearm_vacant('),
    }
    failures += [f'FAIL line 0: {name}' for name, ok in checks.items() if not ok]
    return failures


def compiled(files):
    """Runs the production give-back, stock and trim with the production spare bookkeeping."""
    runtime = files['runtime.rs']
    reserve = files['queue/compute/reserve.rs']
    spares = reserve[reserve.index('const PAGES'):reserve.index('/// An owner\'s spares behind their own lock')]
    vacated_drop = item(files['queue/compute.rs'], 'impl Drop for Vacated {')
    owner = item(runtime, 'pub(super) struct OwnerReserve {') + '\n' + item(runtime, 'impl OwnerReserve {')
    methods = '\n'.join(item(runtime, sig) for sig in ['    fn owner_reserve(', '    pub(super) fn note_kit_unused(',
                                                        '    fn holds_queue(',
                                                        '    pub(super) fn stock(',
                                                        '    fn trim_reserves('])
    keep = item(runtime, 'fn keep_backing(')
    replace = lambda text: (text.replace('pub(super) ', '').replace('super::freelist::Pages', 'Pages')
                            .replace('compute::reserve::Spares', 'Spares').replace('compute::DescriptorRing', 'Ring')
                            .replace('compute::Kit', 'Kit').replace('compute::Vacated', 'Vacated')
                            .replace('compute::reserve::Reserve', 'Reserve').replace('crate::g17::freelist::Pages', 'Pages')
                            .replace('super::DescriptorRing', 'Ring').replace('super::Kit', 'Kit')
                            .replace('crate::g17::pairs::COMPUTE_CHANNELS_MAX', '3').replace('kernel::warn_on!', 'warn_on!')
                            .replace('self.reserves.push_within_capacity(new)', 'push_within(&mut self.reserves, new)'))
    source = r'''
#![allow(dead_code)]
use std::sync::{Arc, MutexGuard, atomic::{AtomicBool, AtomicUsize, AtomicU32, Ordering}};
type KVec<T> = Vec<T>;
type KBox<T> = Box<T>;
type Result<T = ()> = std::result::Result<T, i32>;
#[derive(Clone, Copy)] enum ComputeCapacity { Blocks(usize) }
static MADE: AtomicUsize = AtomicUsize::new(0);
static FREED: AtomicUsize = AtomicUsize::new(0);
static ALIASES: AtomicUsize = AtomicUsize::new(0);
static RESET_FAILS: AtomicBool = AtomicBool::new(false);
static NOTIFIED: AtomicUsize = AtomicUsize::new(0);
static WARNED: AtomicUsize = AtomicUsize::new(0);
macro_rules! warn_on { ($c:expr) => {{ let c = $c; if c { WARNED.fetch_add(1, Ordering::SeqCst); } c }} }
struct Pages(usize, bool);
impl Pages {
    fn new(blocks: usize) -> Self { MADE.fetch_add(1, Ordering::SeqCst); Self(blocks, false) }
    fn reset(&mut self) -> Result {
        assert_eq!(ALIASES.load(Ordering::SeqCst), 0, "returned backing must lose its client views before reuse");
        if RESET_FAILS.load(Ordering::SeqCst) { return Err(-12); }
        self.1 = true; Ok(())
    }
}
/// A client view of returned backing.
struct Alias;
impl Alias { fn new() -> Self { ALIASES.fetch_add(1, Ordering::SeqCst); Self } }
impl Drop for Alias { fn drop(&mut self) { ALIASES.fetch_sub(1, Ordering::SeqCst); } }
struct Mutex<T>(std::sync::Mutex<T>);
impl<T> Mutex<T> { fn lock(&self) -> MutexGuard<'_, T> { self.0.lock().unwrap() } }
struct Availability;
impl Availability { fn notify(&self) { NOTIFIED.fetch_add(1, Ordering::SeqCst); } }
struct Reserve { spares: Mutex<OwnerSpares>, returned: Arc<Availability> }
fn reserve() -> Arc<Reserve> { Arc::new(Reserve { spares: Mutex(std::sync::Mutex::new(Spares::new())), returned: Arc::new(Availability) }) }
impl Drop for Pages { fn drop(&mut self) { FREED.fetch_add(1, Ordering::SeqCst); } }
struct Ring(bool);
impl Ring {
    fn new() -> Self { MADE.fetch_add(1, Ordering::SeqCst); Self(false) }
    fn clear(&mut self) { self.0 = true; }
}
impl Drop for Ring { fn drop(&mut self) { FREED.fetch_add(1, Ordering::SeqCst); } }
struct Kit;
impl Kit { fn new() -> Self { MADE.fetch_add(1, Ordering::SeqCst); Self } }
struct PushError<T>(T);
fn push_within<T>(v: &mut Vec<T>, x: T) -> std::result::Result<(), PushError<T>> {
    if v.len() < v.capacity() { v.push(x); Ok(()) } else { Err(PushError(x)) }
}
impl Drop for Kit { fn drop(&mut self) { FREED.fetch_add(1, Ordering::SeqCst); } }
''' + replace(spares.replace('pub(crate) ', '')) + r'''
impl Capacity for Pages {
    fn fits(&self, required: ComputeCapacity) -> bool { let ComputeCapacity::Blocks(b) = required; self.0 >= b }
    fn covers(&self, other: &Self) -> bool { self.0 >= other.0 }
}
struct Context(AtomicU32);
impl Context { fn compute_claimed(&self) -> bool { self.0.load(Ordering::SeqCst) != 0 } }
/// What a queue gives back.
struct Vacated { _alias: Option<Alias>, pages: Option<Pages>, ring: Option<Ring>, kit: Option<Kit>,
    owner: Option<u64>, returns: Option<Arc<Reserve>> }
impl Vacated {
    fn spares(pages: Option<Pages>, ring: Option<Ring>, kit: Option<Kit>) -> Self {
        Self { _alias: None, pages, ring, kit, owner: None, returns: None }
    }
    fn returns_to(&self) -> Option<u64> { self.owner }
    fn return_to(&mut self, reserve: Arc<Reserve>) { self.returns = Some(reserve); }
    fn drop_aliases(&mut self) { drop(self._alias.take()); }
}
struct DeferredBatch { vacated: Vec<Vacated>, room: usize }
impl DeferredBatch {
    fn vacated_room(&self) -> bool { self.vacated.len() < self.room }
    fn defer_vacated(&mut self, vacated: Vacated) { self.vacated.push(vacated) }
}
/// A compute queue: bound to `owner`, holding `backing`'s pages.
struct Queue { owner: Option<u64>, backing: Option<u64> }
impl Queue {
    fn owner(&self) -> Option<u64> { self.owner }
    fn backing_owner(&self) -> Option<u64> { self.backing }
}
struct ComputeEntry { queue: Option<Box<Queue>> }
fn queue(owner: u64) -> Option<ComputeEntry> { Some(ComputeEntry { queue: Some(Box::new(Queue { owner: Some(owner), backing: Some(owner) })) }) }
struct Registry { reserves: KVec<KBox<OwnerReserve>>, compute: KVec<Option<ComputeEntry>> }
''' + replace(owner) + '\n' + replace(keep) + '\n' + vacated_drop + '\nimpl Registry {\n' + replace(methods) + r'''
}
fn back(owner: u64, blocks: usize) -> Vacated {
    Vacated { _alias: Some(Alias::new()), pages: Some(Pages::new(blocks)), ring: Some(Ring::new()), kit: None,
        owner: Some(owner), returns: None }
}
fn main() {
    let a = Arc::new(Context(AtomicU32::new(1)));
    let b = Arc::new(Context(AtomicU32::new(1)));
    let mut registry = Registry { reserves: Vec::with_capacity(2), compute: Vec::new() };
    // SUBMIT stocks a new owner: its reserve and its first set.
    let (unused, rest) = registry.stock(1, Some(Box::new(OwnerReserve::new(1, a.clone(), reserve()))),
        Some(Pages::new(21)), Some(Ring::new()), Some(Kit::new()));
    assert!(rest.is_none() && unused.pages.is_none() && unused.ring.is_none() && unused.kit.is_none());
    drop(unused);
    let (unused, _) = registry.stock(2, Some(Box::new(OwnerReserve::new(2, b.clone(), reserve()))), Some(Pages::new(21)), None, None);
    drop(unused);
    assert_eq!(FREED.load(Ordering::SeqCst), 0, "stocking frees nothing");
    // A queue gives owner 1's backing back while it has commands: kept, reset, cleared, and
    // only once it is dropped, off the device mutex, after its client view.
    let mut returned = back(1, 30);
    keep_backing(&registry.reserves, &mut returned);
    assert!(returned.returns.is_some(), "a claimed owner's backing must be kept");
    assert!(!registry.owner_reserve(1).unwrap().spares.lock().fits(ComputeCapacity::Blocks(30)),
        "backing must not return while its client view is mapped");
    let notified = NOTIFIED.load(Ordering::SeqCst);
    drop(returned);
    assert_eq!(FREED.load(Ordering::SeqCst), 0);
    assert_eq!(NOTIFIED.load(Ordering::SeqCst), notified + 1, "a returned set wakes its waiters");
    {
        let mut spares = registry.owner_reserve(1).unwrap().spares.lock();
        let pages = spares.take_pages(ComputeCapacity::Blocks(30)).unwrap();
        assert!(pages.1, "kept pages are reset");
        let (first, second) = (spares.take_ring().unwrap(), spares.take_ring().unwrap());
        assert!(first.0 != second.0, "the kept ring is cleared, the stocked one is fresh");
        spares.put_pages(pages); spares.put_ring(first); spares.put_ring(second);
    }
    // Owner 2 has no commands: what comes back is freed, as is an unknown owner's.
    b.0.store(0, Ordering::SeqCst);
    let mut idle = back(2, 30);
    keep_backing(&registry.reserves, &mut idle);
    assert!(idle.returns.is_none(), "an idle owner's backing must be freed");
    drop(idle);
    let mut unknown = back(9, 21);
    keep_backing(&registry.reserves, &mut unknown);
    assert!(unknown.returns.is_none());
    drop(unknown);
    // Pages whose tables cannot be written again are freed, never kept stale.
    let before = FREED.load(Ordering::SeqCst);
    RESET_FAILS.store(true, Ordering::SeqCst);
    let mut stale = back(1, 40);
    keep_backing(&registry.reserves, &mut stale);
    drop(stale);
    RESET_FAILS.store(false, Ordering::SeqCst);
    assert_eq!(FREED.load(Ordering::SeqCst), before + 1, "unreset pages must be freed");
    assert_eq!(WARNED.load(Ordering::SeqCst), 1, "a reset that cannot fail warns when it does");
    assert!(!registry.owner_reserve(1).unwrap().spares.lock().fits(ComputeCapacity::Blocks(40)));
    // The pool pass frees an idle owner's spares and keeps a claimed owner's.
    let mut deferred = DeferredBatch { vacated: Vec::new(), room: 8 };
    registry.trim_reserves(&mut deferred);
    assert!(registry.owner_reserve(2).unwrap().spares.lock().is_empty(), "the pool pass must free idle spares");
    assert!(!registry.owner_reserve(1).unwrap().spares.lock().is_empty(), "a claimed owner keeps its spares");
    assert!(registry.owner_reserve(1).unwrap().spares.lock().has_kit(), "a claimed owner keeps its kit");
    // Bound to a reused queue, owner 1's kit is unused; a SUBMIT that stocks a kit (a sibling's)
    // before the pool pass makes it wanted again.
    registry.compute.push(queue(1));
    registry.note_kit_unused(1);
    let (unused, _) = registry.stock(1, None, None, None, Some(Kit::new()));
    drop(unused);
    registry.trim_reserves(&mut deferred);
    assert!(registry.owner_reserve(1).unwrap().spares.lock().has_kit(), "a kit stocked again is kept");
    // The reused queue goes to owner 2 before the pool pass: owner 1's next publication builds a
    // fresh queue on its kit, which stays wanted until a publication binds a reused queue again.
    registry.note_kit_unused(1);
    registry.compute[0] = queue(2);
    registry.trim_reserves(&mut deferred);
    assert!(registry.owner_reserve(1).unwrap().spares.lock().has_kit(), "a claimed owner without a queue keeps its kit");
    registry.compute[0] = queue(1);
    registry.trim_reserves(&mut deferred);
    assert!(registry.owner_reserve(1).unwrap().spares.lock().has_kit(), "a kit wanted again is kept until noted unused");
    registry.note_kit_unused(1);
    registry.trim_reserves(&mut deferred);
    assert!(!registry.owner_reserve(1).unwrap().spares.lock().has_kit(), "an unused kit must be freed");
    assert!(registry.owner_reserve(1).unwrap().spares.lock().fits(ComputeCapacity::Blocks(30)),
        "the owner keeps its pages");
    drop(deferred);
    // Close: owner 1 exits with its reserve unused; everything was freed exactly once.
    let index = registry.reserves.iter().position(|reserve| reserve.owner == 1).unwrap();
    drop(registry.reserves.swap_remove(index));
    drop(registry);
    assert_eq!(MADE.load(Ordering::SeqCst), FREED.load(Ordering::SeqCst), "every spare is freed exactly once");
    println!("PASS compute reserve: SUBMIT stocks, a claimed owner keeps what its queues give back (reset, after its client views, with a wake), an idle or unknown owner's backing, unresettable pages and idle spares are freed, and close frees the rest, each once");
}
'''
    with tempfile.TemporaryDirectory(prefix='g17-compute-reserve-') as tmp:
        path = Path(tmp) / 'reserve.rs'
        path.write_text(source)
        # The fixture slices in KUnit-only helpers (`is_empty`), so build it as KUnit does.
        build = subprocess.run([os.environ.get('RUSTC', 'rustc'), '--edition=2021', '-Awarnings',
                                '--cfg', 'CONFIG_KUNIT="y"', str(path),
                                '-o', str(path.with_suffix(''))], capture_output=True, text=True)
        if build.returncode != 0:
            return [f'FAIL line 0: compiled reserve fixture does not build:\n{build.stderr}']
        run = subprocess.run([str(path.with_suffix(''))], capture_output=True, text=True, timeout=30)
        if run.returncode != 0:
            return [f'FAIL line 0: compiled reserve: {run.stderr.strip()}']
        print(run.stdout.strip())
    return []


def provision_loop(files):
    """Runs the production SUBMIT provisioning loop against scripted allocation results."""
    loop = item(files['runtime.rs'], '    fn provision_backing(')
    loop = loop.replace('kernel::current!().signal_pending()', 'SIGNAL.load(Ordering::SeqCst)')
    source = r'''
#![allow(dead_code)]
use std::{cell::{Cell, RefCell}, collections::VecDeque, sync::atomic::{AtomicBool, AtomicU64, Ordering}};
type Result<T = ()> = std::result::Result<T, i32>;
const ENOMEM: i32 = -12; const EAGAIN: i32 = -11; const EBUSY: i32 = -16; const ENOSPC: i32 = -28;
const ERESTARTSYS: i32 = -512;
const PROVISION_RECLAIM_NS: u64 = 1_000_000_000;
static NOW: AtomicU64 = AtomicU64::new(0);
static SIGNAL: AtomicBool = AtomicBool::new(false);
fn now_ns() -> u64 { NOW.load(Ordering::SeqCst) }
mod super_ { pub mod freelist { #[derive(Clone, Copy)] pub enum ComputeCapacity { Blocks(usize) } } }
use super_ as sup;
struct Admission<'a> { deadline: u64, check: &'a dyn Fn() -> Result }
impl<'a> Admission<'a> {
    fn new(deadline: u64, check: &'a dyn Fn() -> Result) -> Self { Self { deadline, check } }
    fn check(&self) -> Result { (self.check)()?; if now_ns() >= self.deadline { Err(EBUSY) } else { Ok(()) } }
}
struct Channels;
impl Channels { fn observe(&self) -> u64 { 0 } }
struct Shared { channels: Channels }
struct Backend { shared: Shared, tries: RefCell<VecDeque<Result>>, waits: Cell<usize> }
impl Backend {
    fn compute_lower_span(&self, _: sup::freelist::ComputeCapacity) -> u64 { 0 }
    fn try_provision_backing(&self, _: sup::freelist::ComputeCapacity) -> Result {
        self.tries.borrow_mut().pop_front().unwrap_or(Err(ENOSPC))
    }
    /// The production wait checks its admission (deadline, signal) before reclaiming.
    fn wait_channels(&self, _: u64, admission: &Admission<'_>, reclaim_backing: bool, _: u64) -> Result {
        assert!(reclaim_backing, "a SUBMIT short of lower range must reclaim idle pools");
        self.waits.set(self.waits.get() + 1);
        assert!(self.waits.get() < 100, "the reclaim must end at its deadline");
        NOW.fetch_add(300_000_000, Ordering::SeqCst);
        admission.check()
    }
''' + loop.replace('super::freelist::', 'sup::freelist::') + r'''
}
fn run(tries: &[Result]) -> (Result, usize) {
    let backend = Backend { shared: Shared { channels: Channels }, tries: RefCell::new(tries.iter().copied().collect()),
        waits: Cell::new(0) };
    let result = backend.provision_backing(sup::freelist::ComputeCapacity::Blocks(21));
    (result, backend.waits.get())
}
fn main() {
    assert_eq!(run(&[Err(ENOSPC), Ok(())]), (Ok(()), 1), "a SUBMIT short of lower range must retry after reclaim");
    let (result, waits) = run(&[]);
    assert_eq!(result, Err(ENOSPC), "a range that stays short must refuse with ENOSPC");
    assert!(waits <= 4, "the reclaim must end at its deadline");
    assert_eq!(run(&[Err(EAGAIN), Ok(())]), (Ok(()), 0), "a stale lease must provision again at once");
    assert_eq!(run(&[Err(ENOMEM)]), (Err(ENOMEM), 0), "other failures are the SUBMIT's own");
    SIGNAL.store(true, Ordering::SeqCst);
    assert_eq!(run(&[]).0, Err(ERESTARTSYS), "a signal ends the reclaim wait");
    println!("PASS SUBMIT provisioning: reclaims and retries when short of lower range, refuses with ENOSPC at its deadline, provisions again after a recovery, and stops on a signal");
}
'''
    with tempfile.TemporaryDirectory(prefix='g17-provision-loop-') as tmp:
        path = Path(tmp) / 'loop.rs'
        path.write_text(source)
        build = subprocess.run([os.environ.get('RUSTC', 'rustc'), '--edition=2021', '-Awarnings', str(path),
                                '-o', str(path.with_suffix(''))], capture_output=True, text=True)
        if build.returncode != 0:
            return [f'FAIL line 0: compiled provisioning loop does not build:\n{build.stderr}']
        run = subprocess.run([str(path.with_suffix(''))], capture_output=True, text=True, timeout=30)
        if run.returncode != 0:
            return [f'FAIL line 0: compiled provisioning loop: {run.stderr.strip()}']
        print(run.stdout.strip())
    return []


def provision_pass(files):
    """Runs the production SUBMIT provisioning pass over a render command and two compute commands."""
    submit = item(files['queue/mod.rs'], '    fn submit(')
    start = submit.find('            for entry in pending.iter_mut() {\n                if let Some(command @ Validated::Compute')
    if start < 0:
        return ['FAIL line 0: queue/mod.rs: submit has no compute provisioning pass']
    block = item(submit[start:], 'for entry in pending.iter_mut() {')
    source = r'''
#![allow(dead_code)]
use std::{cell::{Cell, RefCell}, collections::VecDeque, sync::Arc};
type Result<T = ()> = std::result::Result<T, i32>;
const ENOSPC: i32 = -28; const ERESTARTSYS: i32 = -512;
pub struct Context { claims: Cell<usize> }
mod context {
    use super::*;
    pub struct ComputeClaim(Arc<Context>);
    impl ComputeClaim {
        pub fn new(context: &Arc<Context>) -> Self { context.claims.set(context.claims.get() + 1); Self(context.clone()) }
    }
    impl Drop for ComputeClaim { fn drop(&mut self) { self.0.claims.set(self.0.claims.get() - 1); } }
}
mod queue {
    use super::*;
    pub enum Validated { Render, Compute { id: usize } }
    pub struct Pending { pub command: Option<Validated>, pub claim: Option<super::context::ComputeClaim> }
    pub struct Queue { pub context: Arc<Context>, pub tries: RefCell<VecDeque<Result>>, pub held: RefCell<Vec<usize>> }
    impl Queue {
        fn ensure_compute(&self, _: &Validated) -> Result {
            self.held.borrow_mut().push(self.context.claims.get());
            self.tries.borrow_mut().pop_front().unwrap()
        }
        pub fn provision(&self, pending: &mut Vec<Pending>) -> Result {
            ''' + block + r'''
            Ok(())
        }
    }
}
use queue::*;
fn run(tries: &[Result]) -> (Result, Vec<usize>, usize) {
    let context = Arc::new(Context { claims: Cell::new(0) });
    let queue = Queue { context: context.clone(), tries: RefCell::new(tries.iter().copied().collect()),
        held: RefCell::new(Vec::new()) };
    let mut pending: Vec<Pending> = [Validated::Render, Validated::Compute { id: 1 }, Validated::Compute { id: 2 }]
        .into_iter().map(|command| Pending { command: Some(command), claim: None }).collect();
    let result = queue.provision(&mut pending);
    if result.is_ok() {
        assert!(pending[0].claim.is_none(), "a render command takes no compute claim");
        assert!(pending[1].claim.is_some() && pending[2].claim.is_some(), "every compute command carries its claim");
    }
    drop(pending);
    let held = queue.held.borrow().clone();
    (result, held, context.claims.get())
}
fn main() {
    assert_eq!(run(&[Ok(()), Ok(())]), (Ok(()), vec![1, 2], 0), "each compute command is provisioned under its claim");
    assert_eq!(run(&[Ok(()), Err(ENOSPC)]), (Err(ENOSPC), vec![1, 2], 0),
        "a refused second provision fails the pass with every claim released");
    assert_eq!(run(&[Err(ERESTARTSYS)]), (Err(ERESTARTSYS), vec![1], 0),
        "an interrupted provision fails the pass with every claim released");
    println!("PASS SUBMIT provisioning pass: render, then compute: every compute command is provisioned under its claim before any is queued, and a refused or interrupted provision releases every claim");
}
'''
    with tempfile.TemporaryDirectory(prefix='g17-provision-pass-') as tmp:
        path = Path(tmp) / 'pass.rs'
        path.write_text(source)
        build = subprocess.run([os.environ.get('RUSTC', 'rustc'), '--edition=2021', '-Awarnings', str(path),
                                '-o', str(path.with_suffix(''))], capture_output=True, text=True)
        if build.returncode != 0:
            return [f'FAIL line 0: compiled provisioning pass does not build:\n{build.stderr}']
        run = subprocess.run([str(path.with_suffix(''))], capture_output=True, text=True, timeout=30)
        if run.returncode != 0:
            return [f'FAIL line 0: compiled provisioning pass: {run.stderr.strip()}']
        print(run.stdout.strip())
    return []


def cold_boot(files):
    """Runs the production retire_for_cold_boot() (hibernation restore) and install_compute_shared()."""
    retire = item(files['runtime/render.rs'], '    pub(in crate::g17) fn retire_for_cold_boot(')
    install = item(files['initdata.rs'], '    pub(super) fn install_compute_shared(')
    source = r"""
#![allow(dead_code)]
type Result<T = ()> = std::result::Result<T, i32>;
type KVec<T> = Vec<T>;
type KBox<T> = Box<T>;
const EIO: i32 = -5;
macro_rules! pr_err { ($($t:tt)*) => {} }
mod kick { pub type Id = u8; }
struct Ids(Vec<kick::Id>);
impl Ids { fn release(&mut self, id: kick::Id) -> Result { self.0.push(id); Ok(()) } fn reset_to_probe(&mut self) -> Result { Ok(()) } }
struct Buffers;
impl Buffers { fn unreserve_owner<T>(&mut self, _: T) -> Result { Ok(()) } fn reset_to_probe(&mut self) {} }
struct Pair;
impl Pair { fn kick_ids(&self) -> [kick::Id; 2] { [1, 2] } fn buffer_id(&self) -> u64 { 7 } fn retire_for_cold_boot(&mut self) {} }
struct Parked;
impl Parked { fn kick_ids(&self) -> [kick::Id; 2] { [3, 4] } fn retire_for_cold_boot(&mut self) {} }
struct Reservation { ids: [kick::Id; 2], buffer: (u8, u64) }
struct Entry { reservation: Reservation, pair: Option<KBox<Pair>>, parked: Option<Parked> }
struct Abandon;
impl Abandon { fn abandon_for_cold_boot(&mut self) {} }
struct Render { entries: Vec<Option<Entry>>, kept_pairs: KVec<Parked>, kept_graphs: KVec<()>, retired: KVec<()>,
    pools: Abandon, grow: Abandon, next_pm_generation: u64 }
struct Queue { outlived: bool }
impl Queue { fn retire_for_cold_boot(&mut self) { self.outlived = true; } }
struct Slot(Option<KBox<Queue>>);
impl Slot { fn take(&mut self) -> Option<KBox<Queue>> { self.0.take() } }
struct ComputeReservation { id: kick::Id }
struct ComputeEntry { reservation: ComputeReservation, queue: Slot }
struct Admission;
impl Admission { fn reset_occupancy_after_cold_boot(&mut self) {} }
/// Prepared at SUBMIT: the G17P shared aperture and scheduler, and an owner's spare compute backing.
#[derive(Debug, PartialEq)] struct ComputeShared(u32);
#[derive(Debug, PartialEq)] struct ComputeScheduler(u32);
#[derive(Debug, PartialEq)] struct OwnerReserve { owner: u64, spares: u32 }
struct Registry {
    render: Render, qids: Ids, buffers: Buffers, compute: Vec<Option<ComputeEntry>>, admission: Admission,
    teardown: Abandon, observations: Vec<u64>, completion_cursor: u64, completion_seen: [u64; 4],
    replay_outer_wait: Option<u64>, replay_consumer_wait: Option<u64>,
    prepared_shared: Option<ComputeShared>, prepared_scheduler: Option<ComputeScheduler>,
    reserves: KVec<KBox<OwnerReserve>>,
}
impl Registry {
    fn sync_render_holds(&mut self) {}
    fn note_build_room(&mut self) {}
""" + retire.replace('pub(in crate::g17) ', '') + r"""
}
struct InitData { compute_shared: Option<ComputeShared>, published: u32 }
impl InitData {
    fn publish_compute_shared(&mut self) -> Result { self.published += 1; Ok(()) }
""" + install.replace('pub(super) ', '') + r"""
}
fn main() {
    let mut registry = Registry {
        render: Render { entries: vec![Some(Entry { reservation: Reservation { ids: [1, 2], buffer: (7, 0) },
            pair: Some(Box::new(Pair)), parked: Some(Parked) }), None], kept_pairs: vec![Parked], kept_graphs: vec![()],
            retired: vec![()], pools: Abandon, grow: Abandon, next_pm_generation: 9 },
        qids: Ids(Vec::new()), buffers: Buffers,
        compute: vec![Some(ComputeEntry { reservation: ComputeReservation { id: 5 }, queue: Slot(Some(Box::new(Queue { outlived: false }))) })],
        admission: Admission, teardown: Abandon, observations: vec![1], completion_cursor: 3, completion_seen: [1; 4],
        replay_outer_wait: Some(1), replay_consumer_wait: Some(1),
        prepared_shared: Some(ComputeShared(1)), prepared_scheduler: Some(ComputeScheduler(2)),
        reserves: vec![Box::new(OwnerReserve { owner: 11, spares: 3 })],
    };
    registry.retire_for_cold_boot();
    assert!(registry.compute.iter().all(Option::is_none), "the cold boot retires every compute queue");
    assert!(registry.qids.0.contains(&5), "a retired compute queue's QID is released");
    assert_eq!(registry.prepared_shared, Some(ComputeShared(1)), "the SUBMIT-prepared shared aperture survives a cold boot");
    assert_eq!(registry.prepared_scheduler, Some(ComputeScheduler(2)), "the SUBMIT-prepared scheduler survives a cold boot");
    assert_eq!(registry.reserves, vec![Box::new(OwnerReserve { owner: 11, spares: 3 })],
        "an owner's SUBMIT-provisioned compute backing survives a cold boot");
    // The rebooted firmware's first compute publication installs what was prepared.
    let mut init = InitData { compute_shared: None, published: 0 };
    assert_eq!(init.install_compute_shared(&mut registry.prepared_shared), Ok(()),
        "a publication after the cold boot installs the prepared aperture");
    assert_eq!((init.compute_shared, init.published, registry.prepared_shared.is_none()), (Some(ComputeShared(1)), 1, true));
    let mut none = None;
    assert_eq!(InitData { compute_shared: None, published: 0 }.install_compute_shared(&mut none), Err(EIO));
    println!("PASS cold boot: retire_for_cold_boot retires the compute queues and keeps the SUBMIT-prepared aperture, scheduler and owner reserves; the next publication installs the aperture");
}
"""
    with tempfile.TemporaryDirectory(prefix='g17-cold-boot-') as tmp:
        path = Path(tmp) / 'cold.rs'
        path.write_text(source)
        build = subprocess.run([os.environ.get('RUSTC', 'rustc'), '--edition=2021', '-Awarnings', str(path),
                                '-o', str(path.with_suffix(''))], capture_output=True, text=True)
        if build.returncode != 0:
            return [f'FAIL line 0: compiled cold boot does not build:\n{build.stderr}']
        run = subprocess.run([str(path.with_suffix(''))], capture_output=True, text=True, timeout=30)
        if run.returncode != 0:
            return [f'FAIL line 0: compiled cold boot: {run.stderr.strip()}']
        print(run.stdout.strip())
    return []


def check(files):
    failures = structure(files) + compiled(files) + provision_loop(files) + provision_pass(files) + cold_boot(files)
    for name, signature, why in BINDS:
        text = files[name]
        if signature not in text:
            failures.append(f'FAIL line 0: {name}: {signature!r} is missing')
            continue
        body = item(text, signature)
        for m in ALLOCATING.finditer(code(body)):
            line = text.count('\n', 0, text.index(signature)) + code(body).count('\n', 0, m.start()) + 1
            failures.append(f'FAIL line {line}: {name}: {why} allocates ({m.group(0)})')
    kit = files['queue/compute.rs']
    if 'impl Kit {' not in kit or 'GraphObjects::new(alloc' not in item(kit, 'impl Kit {'):
        failures.append('FAIL line 0: queue/compute.rs: Kit::new does not allocate the graph objects')
    return failures


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--mutation', choices=['allocating-bind', 'allocating-graph', 'publication-allocates',
                                               'claim-after-provision', 'provision-in-enqueue', 'm5-reset-allocates', 'reset-fail-silent', 'closed-provision-ok', 'cold-boot-drops-prepared', 'free-returned', 'bind-other-owner',
                                               'kit-needs-qid', 'keep-idle', 'return-before-unmap',
                                               'submit-no-reclaim', 'reclaim-unbounded', 'kit-kept-bound',
                                               'kit-dropped-for-sibling', 'kit-freed-without-queue'])
    args = parser.parse_args()
    if args.mutation and sources(args.mutation) == sources(None):
        sys.exit(f'mutation {args.mutation} changes nothing: its target moved')
    failures = check(sources(args.mutation))
    for f in failures:
        print(f)
    if failures:
        sys.exit(1)
    print('ok: compute objects are allocated in SUBMIT apart from their QID; publication only takes and binds')


if __name__ == '__main__':
    main()
