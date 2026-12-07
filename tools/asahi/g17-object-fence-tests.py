#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Compile the G17 object cache and work-state return marks against host stubs.

The pool (`g17/object.rs`, from the family list to the end of the file) and the
context accessors that hand out a work state's address (`g17/context.rs`) are
compiled with rustc. Firmware, mappings and the control ring are host stubs;
this is not GPU execution. Checks:

- A18 Pro (`after_release`): a work state its context never exposed comes back
  with fence 0; one whose owner's release was consumed with an empty work list
  comes back with that witness; one a record or command may name, or that a
  retained queue record named, keeps `control_fence()`.
- Every family on every GPU: a returned object is never reused before its
  fence. A full family with only waiting entries hands out an uncached object
  instead, and counts it. An uncached object stays mapped after its owner drops
  it until the firmware has met `control_fence()`, and is unmapped after that
  or at firmware stop, never earlier.
- A context's uncached work state (and M5 scheduler page) whose address never
  reached the firmware is unmapped at its drop: creating and closing queues
  without submitting does not grow the deferred list, while one exposed by a
  queue record, a command or publication still waits for its fence.
- Without `after_release` (M4, M5) every decision, and the snapshot counts,
  match the pool before linux#1978 (BASE) on the same random operations, with
  BASE's reuse limited to met fences.
- Source rules: every accessor that hands the address to the firmware marks it,
  and only the release path of `retain_linked_work` marks it released.
- Cache policy (linux#3170 and its G17P follow-ups): records the host rewrites
  in place (the compute graph, M5 scheduler pages) stay uncached on every G17;
  work nodes and compute descriptors are uncached on M5 and keep their
  firmware-cached prefix on G17P. Render queue records are uncached on M5 and
  firmware-cached on G17P, where the host never stores to one after a kick
  named it: another context gets a new graph instead of a retargeted one, the
  work slot is written only before the graph's first kick, and the context's
  render channel keeps that slot. A returned cached queue state is reused only
  after a scheduler release published after its fence was consumed, under
  either release policy, so churn never exhausts the family.

`--mutation` applies one known-bad change to the compiled copy; the run must
then fail.
"""
import argparse
from pathlib import Path
import os
import re
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
DRIVER = ROOT / 'drivers/gpu/drm/asahi'
# The merge the object-cache fence change (linux#1978) is based on: pool decisions before it.
BASE = 'fc050503ffcd1032cd1590fb30252eb5a722a5a5'

MUTATIONS = {
    # A full family reuses its oldest waiting entry again.
    'overrun-full-family': ('object', 'Some((index, _, true)) => inner.returned[index].take(),',
                            'Some((index, _, _)) => inner.returned[index].take(),'),
    # An uncached object is unmapped as soon as its owner drops it.
    'unmap-uncached': ('object', '(None, Some(pool)) => pool.defer_object(object, self.exposure.take()),',
                       '(None, Some(_)) => drop(object),'),
    # An uncached object nobody exposed is deferred anyway (linux#2959 review: unbounded list).
    'defer-unexposed': ('object', 'let unexposed = exposure.as_deref().is_some_and(|exposure| !exposure.exposed());',
                        'let unexposed = false;'),
    # Handing out the work-list head does not count as exposure.
    'unexposed-head': ('context', '        self.exposure.expose();\n        if let Some(mark) = &self.work_mark {',
                       '        if let Some(mark) = &self.work_mark {'),
    # A deferred object is unmapped one control record early.
    'reap-early': ('object', '.position(|(_, fence)| *fence <= witnessed)', '.position(|(_, fence)| *fence <= witnessed + 1)'),
    # Firmware stop leaves deferred objects mapped.
    'stop-keeps-deferred': ('object', '(core::mem::take(&mut inner.kept), core::mem::take(&mut inner.deferred))',
                            '(core::mem::take(&mut inner.kept), KVec::<(KernelObject, u64)>::new())'),
    # An unseen work state keeps the strict fence.
    'unseen-strict': ('object', 'Self::UNSEEN => (RETURN_UNSEEN, 0),',
                      'Self::UNSEEN => (RETURN_UNSEEN, super::channel::control_fence()),'),
    # A retained record's mark can be replaced by a later release.
    'retain-not-sticky': ('object', 'self.0.store(Self::RETAINED, Ordering::Release);',
                          'self.0.store(Self::STRICT, Ordering::Release);'),
    # A command's node address does not mark the work state.
    'node-unmarked': ('context', '        self.context.expose_work();\n', ''),
    # A consumed release with an empty list does not mark the work state.
    'no-release': ('context', 'mark.released(super::channel::control_witnessed());', 'let _ = mark;'),
    # M5 work nodes are firmware-cached again.
    'm5-cached-nodes': ('policy-context', 'if alloc.uat.is_m5() { 0 } else { UAT_PGSZ }', 'UAT_PGSZ'),
    # M5 compute descriptors are firmware-cached again.
    'm5-cached-descriptors': ('policy-compute', 'if alloc.uat.is_m5() { 0 } else { size }', 'size'),
    # M5 render queue records are firmware-cached.
    'm5-cached-queue-records': ('policy-memory', 'if m5 { 0 } else { RECORD_BYTES }', 'RECORD_BYTES'),
    # G17P render queue records lose their cached records (the linux#3170 q4 cost on J700).
    'uncached-g17p-queue-records': ('policy-memory', 'if m5 { 0 } else { RECORD_BYTES }', '0'),
    # The G17P work slot is stored again on every publication.
    'rebound-work-slot': ('policy-memory', 'Some(bound) if bound != slot => return Err(EINVAL),\n'
                          '            Some(_) => {}\n            None => {', '_ => {'),
    # A context of the same VM keeps the pair's graph, so its records are retargeted.
    'retarget-same-vm': ('policy-prepare', 'let foreign = !Arc::ptr_eq(pair.context(), &self.context);',
                         'let foreign = !Arc::ptr_eq(pair.context().status(), self.context.status());'),
    # The render channel ignores the work slot the records carry.
    'unbound-channel': ('policy-render', 'let required = self.memory.graph.work_slot;', 'let required = None;'),
    # Cached queue records are reused at their owner's release, with no later flush.
    'queue-records-no-flush': ('object', 'let flush = lease.family == Family::QueueState && lease.prefix != 0;',
                               'let flush = false;'),
    # A release published before the return counts as the flush.
    'queue-records-early-flush': ('object', 'if self.flush { released > self.fence }',
                                  'if self.flush { released >= self.fence }'),
    # Cached queue records are kept until firmware stop (the J700 q4 cost once 64 graphs retired).
    'queue-records-until-stop': ('object', 'if self.flush { released > self.fence }', 'if self.flush { false }'),
    # G17P work nodes lose their cached prefix (the linux#3170 light-submission cost).
    'uncached-g17p-nodes': ('policy-context', 'if alloc.uat.is_m5() { 0 } else { UAT_PGSZ }', '0'),
    # An unconsumed scheduler release advances RELEASE_CONSUMED in observe_control().
    'channel-unconsumed-release': ('channel',
                                   'if release <= consumed {\n        RELEASE_CONSUMED.fetch_max(release, Ordering::AcqRel);\n    }',
                                   'RELEASE_CONSUMED.fetch_max(release, Ordering::AcqRel);'),
    # A client's pooled object stays uncached for the firmware (linux#4754: 7-10 % GL on G17).
    'client-uncached': ('object', '        if prefix == 0 {\n            return Ok(result);',
                        '        if prefix == 0 || alloc.client.is_some() {\n            return Ok(result);'),
    # A client's returned object is never recycled.
    'client-skips-reuse': ('object', '                    !entry.poisoned\n                        && entry.object.size() == size',
                           '                    !entry.poisoned\n                        && alloc.client.is_none()\n                        && entry.object.size() == size'),
    # A client's pooled object is allocated charged to it, as one of its own.
    'client-charged-pages': ('object', 'alloc.pool_kernel(size, mmu::UAT_PGSZ as u64, prot, cpu)',
                             'alloc.kernel(size, mmu::UAT_PGSZ as u64, prot, cpu)'),
}


def block(source, start, after=0):
    """The item beginning at `start`, through its matching closing brace."""
    at = source.index(start, after)
    opening = source.index('{', at)
    depth = 1
    end = opening + 1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[at:end]


def replace(text, old, new, count=1):
    assert text.count(old) == count, f'{old!r}: {text.count(old)} matches, expected {count}'
    return text.replace(old, new)


def pool_source(text):
    """CpuMap and the pool part of object.rs, with pin-init and kernel allocation spelled for std."""
    cpu = block(text, '#[derive(Copy, Clone, Debug, PartialEq, Eq)]\npub(crate) enum CpuMap')
    tail = text[text.index('/// Families whose upper mappings'):]
    tail = replace(tail, '#[pin_data]\n', '')
    tail = replace(tail, '    #[pin]\n', '')
    tail = replace(tail, 'kernel::sync::Arc::pin_init(', 'kernel::sync::pin_init(')
    tail = replace(tail, 'pin_init!(Self {', 'Self {')
    tail = replace(tail, '            }),\n            GFP_KERNEL,', '            },\n            GFP_KERNEL,')
    tail = replace(tail, 'inner <- kernel::new_mutex!(', 'inner: kernel::new_mutex!(')
    if 'kernel::sync::Arc::new(' in tail:
        tail = replace(tail, 'kernel::sync::Arc::new(', 'kernel::sync::arc_new(')
    return cpu + '\n' + tail


def context_source(text):
    pages = block(text, 'pub(crate) struct FirmwarePages {')
    methods = '\n'.join(block(text, name) for name in [
        '    pub(crate) fn retain_firmware_pages(', '    pub(crate) fn retain_linked_work(',
        '    pub(crate) fn work_head_va(', '    pub(crate) fn work_head_address(', '    fn expose_work('])
    node = block(text, '    pub(crate) fn node_va(&self) -> Result<u64> {')
    return pages, methods, node


PRELUDE = r'''
#![allow(dead_code, unused_imports, unused_variables, unused_mut, unused_unsafe, unused_macros)]
#![allow(private_interfaces, private_bounds)]
use std::cell::{Cell, RefCell};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Error(pub i32);
pub type Result<T = ()> = core::result::Result<T, Error>;
pub const ENODEV: Error = Error(-19);
pub const EINVAL: Error = Error(-22);
pub const ENOMEM: Error = Error(-12);
pub struct AllocError;
impl From<AllocError> for Error { fn from(_: AllocError) -> Error { ENOMEM } }
#[derive(Clone, Copy)] pub struct Flags;
pub const GFP_KERNEL: Flags = Flags;
macro_rules! pr_err { ($($t:tt)*) => { eprintln!($($t)*) } }
macro_rules! pr_warn { ($($t:tt)*) => { eprintln!($($t)*) } }
macro_rules! pr_warn_once_stub { ($($t:tt)*) => { eprintln!($($t)*) } }
macro_rules! new_mutex_stub { ($value:expr, $name:expr $(,)?) => { $crate::kernel::sync::Mutex::new($value) } }

pub mod kernel {
    pub(crate) use new_mutex_stub as new_mutex;
    pub(crate) use pr_warn_once_stub as pr_warn_once;
    pub mod sync {
        pub type Arc<T> = std::sync::Arc<T>;
        pub fn arc_new<T>(value: T, _: crate::Flags) -> core::result::Result<Arc<T>, crate::AllocError> {
            Ok(std::sync::Arc::new(value))
        }
        pub fn pin_init<T>(value: T, _: crate::Flags) -> crate::Result<Arc<T>> { Ok(std::sync::Arc::new(value)) }
        pub struct Mutex<T>(std::sync::Mutex<T>);
        impl<T> Mutex<T> {
            pub fn new(value: T) -> Self { Self(std::sync::Mutex::new(value)) }
            pub fn lock(&self) -> std::sync::MutexGuard<'_, T> { self.0.lock().unwrap() }
        }
    }
    pub mod fmt { pub use core::fmt::{Formatter, Result}; }
}

pub struct PushError<T>(pub T);
pub struct KVec<T>(Vec<T>);
impl<T> Default for KVec<T> { fn default() -> Self { Self(Vec::new()) } }
impl<T> KVec<T> {
    pub fn new() -> Self { Self(Vec::new()) }
    pub fn with_capacity(n: usize, _: Flags) -> core::result::Result<Self, AllocError> { Ok(Self(Vec::with_capacity(n))) }
    pub fn push(&mut self, value: T, _: Flags) -> core::result::Result<(), AllocError> { self.0.push(value); Ok(()) }
    pub fn reserve(&mut self, n: usize, _: Flags) -> core::result::Result<(), AllocError> { self.0.reserve(n); Ok(()) }
    pub fn push_within_capacity(&mut self, value: T) -> core::result::Result<(), PushError<T>> {
        if self.0.len() < self.0.capacity() { self.0.push(value); Ok(()) } else { Err(PushError(value)) }
    }
}
impl<T> core::ops::Deref for KVec<T> { type Target = Vec<T>; fn deref(&self) -> &Vec<T> { &self.0 } }
impl<T> core::ops::DerefMut for KVec<T> { fn deref_mut(&mut self) -> &mut Vec<T> { &mut self.0 } }

pub mod mmu {
    pub type Prot = u8;
    pub const UAT_PGSZ: usize = 0x4000;
    pub struct KernelMapping { pub iova: u64 }
    impl KernelMapping {
        pub fn iova(&self) -> u64 { self.iova }
        pub unsafe fn set_fw_cached_prefix(&self, prefix: usize) -> (crate::Result<[u64; 2]>, bool) {
            assert!(prefix > 0, "set_fw_cached_prefix must not be called for prefix == 0");
            crate::FW_CACHED.with(|c| c.borrow_mut().push(self.iova));
            (Ok([0; 2]), true)
        }
    }
}

thread_local! {
    /// Objects whose mapping was torn down, in order.
    pub static UNMAPPED: RefCell<Vec<u64>> = RefCell::new(Vec::new());
    /// Addresses whose mapping was made firmware-cached.
    pub static FW_CACHED: RefCell<Vec<u64>> = RefCell::new(Vec::new());
    /// The control-ring witness when each object was unmapped, and whether the pool was stopped.
    pub static UNMAPPED_AT: RefCell<std::collections::HashMap<u64, u64>> = RefCell::new(Default::default());
}

/// A firmware object: `id` is unique per allocation, the mapping is its address.
pub struct KernelObject { pub charge: Option<u64>, pub id: u64, pub mapping: Option<mmu::KernelMapping>, bytes: Vec<u8> }
impl KernelObject {
    pub fn size(&self) -> usize { self.bytes.len() }
    pub fn bytes_mut(&mut self) -> &mut [u8] { &mut self.bytes }
    pub fn gpu_va(&self) -> u64 { self.mapping.as_ref().map_or(0, |m| m.iova) }
}
impl Drop for KernelObject {
    fn drop(&mut self) {
        UNMAPPED.with(|u| u.borrow_mut().push(self.id));
        UNMAPPED_AT.with(|u| u.borrow_mut().insert(self.id, crate::channel::control_witnessed()));
    }
}
pub fn unmapped(id: u64) -> bool { UNMAPPED.with(|u| u.borrow().contains(&id)) }
/// Starts a scenario: objects of earlier ones, which reuse the same ids, no longer count.
pub fn forget_unmapped() {
    UNMAPPED.with(|u| u.borrow_mut().clear());
    UNMAPPED_AT.with(|u| u.borrow_mut().clear());
}
/// The control-ring witness when `id` was unmapped.
pub fn unmapped_at(id: u64) -> Option<u64> { UNMAPPED_AT.with(|u| u.borrow().get(&id).copied()) }

pub struct Allocator<'a> { pub client: Option<u64>, pub next: &'a Cell<u64> }
/// A client's charge for holding a pooled object: here, the client.
pub type LeaseCharge = u64;
impl Allocator<'_> {
    pub fn pool_kernel(&self, size: usize, align: u64, prot: mmu::Prot, cpu: impl Sized) -> Result<KernelObject> {
        Allocator { client: None, next: self.next }.kernel(size, align, prot, cpu)
    }
    pub fn lease_charge(&self, _size: usize) -> Result<Option<LeaseCharge>> { Ok(self.client) }
    pub fn kernel(&self, size: usize, _align: u64, _prot: mmu::Prot, _cpu: impl Sized) -> Result<KernelObject> {
        let id = self.next.get();
        self.next.set(id + 1);
        Ok(KernelObject { charge: self.client, id, mapping: Some(mmu::KernelMapping { iova: id << 20 }), bytes: vec![0xa5; size] })
    }
}

pub mod channel {
    use core::sync::atomic::{AtomicU64, Ordering};
    const DEVICE_CONTROL_SLOTS: u32 = @DEVICE_CONTROL_SLOTS@;
@CHANNEL@
    /// Sets the published and consumed control-record counts, with no release among them.
    pub fn set(published: u64, consumed: u64) {
        assert!(consumed <= published);
        CONTROL_PUBLISHED.store(published, Ordering::SeqCst);
        CONTROL_CONSUMED.store(consumed, Ordering::SeqCst);
        RELEASE_PUBLISHED.store(0, Ordering::SeqCst);
        RELEASE_CONSUMED.store(0, Ordering::SeqCst);
    }
    pub fn publish() { CONTROL_PUBLISHED.fetch_add(1, Ordering::SeqCst); }
    /// Publishes a scheduler release via production `published_release()`.
    pub fn release() {
        CONTROL_PUBLISHED.fetch_add(1, Ordering::SeqCst);
        published_release();
    }
    /// The firmware consumes up to `records` more of the published records via production `observe_control()`.
    pub fn consume(records: u64) {
        let published = CONTROL_PUBLISHED.load(Ordering::SeqCst);
        let consumed = published.min(CONTROL_CONSUMED.load(Ordering::SeqCst) + records);
        let pending = published - consumed;
        if pending < u64::from(DEVICE_CONTROL_SLOTS) {
            let producer = (published as u32) & (DEVICE_CONTROL_SLOTS - 1);
            let consumer = (consumed as u32) & (DEVICE_CONTROL_SLOTS - 1);
            observe_control(consumer, producer);
        } else {
            CONTROL_CONSUMED.store(consumed, Ordering::SeqCst);
        }
    }
}

pub struct Rng(pub u64);
impl Rng {
    pub fn next(&mut self) -> u64 { self.0 ^= self.0 << 13; self.0 ^= self.0 >> 7; self.0 ^= self.0 << 17; self.0 }
    pub fn below(&mut self, n: u64) -> u64 { self.next() % n }
}

/// One step of the differential trace.
#[derive(Clone, Copy, Debug)]
pub enum Op { Alloc(usize, usize), Drop(usize, usize), Expose(usize), Retain(usize), Release(usize), Publish, Consume(u64), Snapshot, Stop }

pub fn ops(seed: u64, steps: usize) -> Vec<Op> {
    let mut rng = Rng(seed);
    let mut ops = Vec::new();
    for step in 0..steps {
        let family = rng.below(5) as usize;
        ops.push(match rng.below(100) {
            0..=33 => Op::Alloc(family, rng.below(4) as usize),
            34..=66 => Op::Drop(family, rng.next() as usize),
            67..=72 => Op::Expose(rng.next() as usize),
            73..=75 => Op::Retain(rng.next() as usize),
            76..=79 => Op::Release(rng.next() as usize),
            80..=86 => Op::Publish,
            87..=95 => Op::Consume(rng.below(3)),
            _ => Op::Snapshot,
        });
        if step == steps - 3 && seed % 3 == 0 {
            ops.push(Op::Stop);
        }
    }
    ops.push(Op::Snapshot);
    ops
}

/// Size and cached prefix per family; `variant` 3 gives descriptors a second size.
pub fn geometry(family: usize, variant: usize) -> (usize, usize) {
    let page = mmu::UAT_PGSZ;
    match family {
        0 if variant == 3 => (2 * page, page),
        1 => (2 * page, page),
        // Compare reusable queue state with BASE. cached_queue_reuse covers cached records.
        2 => (page, 0),
        _ => (page, page),
    }
}

/// The counts the old and new snapshots share: per family used/returned/poisoned, and the totals.
pub fn shared_counts(snapshot: &str) -> String {
    let mut out = Vec::new();
    for line in snapshot.lines() {
        if line.starts_with("cached_objects_fenced") || line.starts_with("cached_object_bytes")
            || line.starts_with("firmware_linked_objects") {
            out.push(line.to_string());
        } else if line.starts_with("cached_objects_") {
            let words: Vec<_> = line.split(' ')
                .filter(|w| !w.starts_with("waiting=") && !w.starts_with("overruns=") && !w.starts_with("uncached="))
                .collect();
            out.push(words.join(" "));
        }
    }
    out.join("\n")
}

/// The value of `key=` on the snapshot line starting with `line`.
pub fn count(snapshot: &str, line: &str, key: &str) -> u64 {
    let row = snapshot.lines().find(|l| l.starts_with(line)).unwrap_or_else(|| panic!("no {line} line in\n{snapshot}"));
    let word = row.split(' ').find(|w| w.starts_with(key)).unwrap_or_else(|| panic!("no {key} in {row}"));
    word[key.len()..].parse().unwrap()
}

macro_rules! driver {
    ($new:expr, $marks:expr) => {
        pub struct Snap<'a>(pub &'a Pool);
        impl core::fmt::Display for Snap<'_> {
            fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result { self.0.write_capacity(f) }
        }
        pub fn snapshot(pool: &Pool) -> String { format!("{}", Snap(pool)) }

        const FAMILIES: [Family; 5] =
            [Family::Descriptor, Family::WorkState, Family::QueueState, Family::QueueConfig, Family::Scheduler];

        /// Runs `ops` and returns every allocation decision and snapshot.
        pub fn differential(ops: &[crate::Op], after_release: bool) -> Vec<String> {
            crate::channel::set(0, 0);
            let next = Cell::new(1);
            let alloc = Allocator { client: None, next: &next };
            let pool = $new(after_release);
            let mut live: Vec<Vec<PooledObject>> = (0..5).map(|_| Vec::new()).collect();
            let mut trace = Vec::new();
            for op in ops {
                match *op {
                    crate::Op::Alloc(f, variant) => {
                        let (size, prefix) = crate::geometry(f, variant);
                        match pool.allocate(&alloc, FAMILIES[f], size, prefix, 0, CpuMap::WriteCombined) {
                            Ok(object) => {
                                trace.push(format!("alloc {f} id={} cached={}", object.id, object.lease.is_some()));
                                live[f].push(object);
                            }
                            Err(error) => trace.push(format!("alloc {f} {error:?}")),
                        }
                    }
                    crate::Op::Drop(f, k) if !live[f].is_empty() => {
                        let index = k % live[f].len();
                        let object = live[f].remove(index);
                        trace.push(format!("drop {f} id={}", object.id));
                    }
                    crate::Op::Expose(k) | crate::Op::Retain(k) | crate::Op::Release(k) if !live[1].is_empty() => {
                        let n = live[1].len();
                        $marks(&live[1][k % n], op);
                    }
                    crate::Op::Publish => crate::channel::publish(),
                    crate::Op::Consume(n) => crate::channel::consume(n),
                    crate::Op::Snapshot => trace.push(crate::shared_counts(&snapshot(&pool))),
                    crate::Op::Stop => pool.stop_after_firmware(),
                    _ => {}
                }
            }
            drop(live);
            trace.push(crate::shared_counts(&snapshot(&pool)));
            trace
        }
    };
}

/// The pool before linux#1978.
pub mod base {
    use super::*;
@BASE@
    driver!(|_| Pool::new().unwrap(), |_: &PooledObject, _: &crate::Op| {});
}

pub mod now {
    use super::*;
    use core::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering};
@NOW@
    driver!(|after_release| Pool::new(after_release).unwrap(), |object: &PooledObject, op: &crate::Op| {
        // Without after_release there is no mark: the context's updates change nothing.
        assert!(object.return_mark().is_none(), "a mark without after_release");
    });

    const WORK: usize = 2 * mmu::UAT_PGSZ;

    fn work_state(pool: &kernel::sync::Arc<Pool>, alloc: &Allocator<'_>) -> PooledObject {
        pool.allocate(alloc, Family::WorkState, WORK, mmu::UAT_PGSZ, 0, CpuMap::WriteCombined).unwrap()
    }

    fn descriptor(pool: &kernel::sync::Arc<Pool>, alloc: &Allocator<'_>) -> PooledObject {
        pool.allocate(alloc, Family::Descriptor, mmu::UAT_PGSZ, mmu::UAT_PGSZ, 0, CpuMap::WriteCombined).unwrap()
    }

    /// The fence of the returned object `id` of `family`, if it is in the cache.
    fn fence(pool: &Pool, family: Family, id: u64) -> Option<u64> {
        let inner = pool.inner.lock();
        let begin = family as usize * POOL_SLOTS;
        inner.returned[begin..begin + POOL_SLOTS].iter().flatten()
            .find(|e| e.object.id == id).map(|e| e.fence)
    }

    fn returns(pool: &Pool) -> [u64; 3] {
        let s = snapshot(pool);
        ["unseen=", "released=", "strict="].map(|key| crate::count(&s, "workstate_returns", key))
    }

    /// Uncached pooled objects (`prefix == 0`) skip `set_fw_cached_prefix` while keeping
    /// their pool lease, fence, return mark, reuse zeroing and retention until stop.
    /// A client's pooled objects are the pool's: uncharged, firmware-cached and recycled to
    /// another client once their fence is met, with the holder's lease charged to it. Only one
    /// the full pool has no room for is the client's own, charged to it, and unmapped at its
    /// fence like any uncached object.
    pub fn client_pool_retirement() {
        let next = Cell::new(1);
        let a = Allocator { client: Some(1), next: &next };
        let b = Allocator { client: Some(2), next: &next };
        let pool = Pool::new(false).unwrap();
        crate::forget_unmapped();
        crate::channel::set(3, 3);
        let original = work_state(&pool, &a);
        let (id, va) = (original.id, original.gpu_va());
        assert_eq!((original._charge, original.object.charge), (a.client, None));
        assert!(crate::FW_CACHED.with(|c| c.borrow().contains(&va)), "a client's work state is not firmware-cached");
        drop(original);
        crate::channel::set(4, 4);
        let new = work_state(&pool, &b);
        assert_eq!((new.id, new._charge, new.object.charge), (id, b.client, None),
                   "a client's returned work state is not recycled to the next client");
        assert!(!unmapped(id));
        drop(new);
        // A full family: the next object is the client's own, charged to it, and unmapped
        // only once the fence of its drop is met.
        let held: Vec<_> = (0..POOL_SLOTS).map(|_| work_state(&pool, &a)).collect();
        let own = work_state(&pool, &a);
        assert!(own.lease.is_none());
        assert_eq!((own._charge, own.object.charge), (None, a.client));
        let own_id = own.id;
        drop(own);
        assert!(!unmapped(own_id));
        crate::channel::set(5, 5);
        drop(held);
        drop(work_state(&pool, &b));
        assert!(unmapped(own_id), "the client's own object outlives its fence");
        println!("client objects: pooled ones recycled and firmware-cached, a full pool's own ones unmapped at their fence");
    }

    pub fn uncached_pooled() {
        for after_release in [true, false] {
            let next = Cell::new(1);
            let alloc = Allocator { client: None, next: &next };
            let pool = Pool::new(after_release).unwrap();
            crate::forget_unmapped();
            crate::channel::set(5, 3);

            let mut ws = pool.allocate(&alloc, Family::WorkState, WORK, 0, 0, CpuMap::WriteCombined).unwrap();
            assert!(ws.lease.is_some(), "prefix == 0 keeps a pool lease");
            assert_eq!(ws.return_mark().is_some(), after_release);
            ws.bytes_mut()[0] = 0x42;
            let ws_id = ws.id;
            if let Some(mark) = ws.return_mark() {
                mark.expose();
            }
            drop(ws);
            assert!(!unmapped(ws_id), "prefix == 0 stays mapped on drop");
            assert_eq!(fence(&pool, Family::WorkState, ws_id), Some(6));

            // Still behind fence: a fresh object is allocated instead of reusing ws_id.
            let fresh = pool.allocate(&alloc, Family::WorkState, WORK, 0, 0, CpuMap::WriteCombined).unwrap();
            assert_ne!(fresh.id, ws_id);
            drop(fresh);

            // Once the fence is met, ws_id is reused and zeroed.
            crate::channel::set(6, 6);
            let reused = pool.allocate(&alloc, Family::WorkState, WORK, 0, 0, CpuMap::WriteCombined).unwrap();
            assert_eq!(reused.id, ws_id, "prefix == 0 is reused once its fence is met");
            assert_eq!(reused.bytes[0], 0, "reused prefix == 0 object is zeroed");
            drop(reused);

            // retain_until_stop keeps an uncached pooled object mapped until firmware stop.
            let mut kept = pool.allocate(&alloc, Family::QueueState, mmu::UAT_PGSZ, 0, 0, CpuMap::WriteCombined).unwrap();
            assert!(kept.lease.is_some());
            let kept_id = kept.id;
            kept.retain_until_stop(&pool);
            drop(kept);
            assert!(!unmapped(kept_id));
            pool.stop_after_firmware();
            assert!(unmapped(kept_id));
            assert!(unmapped(ws_id));
        }
        println!("uncached pooled: prefix == 0 skips firmware caching while keeping fencing, reuse and retention");
    }

    /// A returned cached queue state waits for a release published after its fence to be
    /// consumed, then is reused: retired graphs never exhaust the family.
    pub fn cached_queue_reuse() {
        for after_release in [true, false] {
            crate::forget_unmapped();
            crate::channel::set(0, 0);
            let next = Cell::new(1);
            let alloc = Allocator { client: None, next: &next };
            let pool = Pool::new(after_release).unwrap();
            let page = mmu::UAT_PGSZ;
            let queues = || pool.allocate(&alloc, Family::QueueState, 2 * page, page, 0, CpuMap::WriteCombined)
                .unwrap();
            let fresh = |id: u64, what: &str| {
                let other = queues();
                assert_ne!(other.id, id, "{what}, after_release={after_release}");
                assert!(!unmapped(id));
            };
            // A release published before the return, even consumed after it, is no flush.
            crate::channel::release();
            let mut old = queues();
            old.bytes_mut()[0] = 0x42;
            let id = old.id;
            drop(old);
            crate::channel::consume(1);
            fresh(id, "reused after a release published before its return");
            crate::channel::publish();
            crate::channel::consume(1);
            fresh(id, "reused without a release after its return");
            crate::channel::release();
            crate::channel::consume(0);
            fresh(id, "reused before the later release was consumed");
            crate::channel::consume(1);
            let reused = queues();
            assert_eq!(reused.id, id, "not reused after a later release, after_release={after_release}");
            assert_eq!(reused.bytes[0], 0, "reused queue state is zeroed");
            drop(reused);
            // Retired graphs with releases between them never fall back to uncached records.
            for generation in 0..4 * POOL_SLOTS {
                let graph = queues();
                assert!(graph.lease.is_some(), "generation {generation} fell back to uncached records");
                drop(graph);
                crate::channel::release();
                crate::channel::consume(1);
            }
            assert!(crate::count(&snapshot(&pool), "cached_objects_2", "used=") < POOL_SLOTS as u64);
            pool.stop_after_firmware();
        }
        println!("cached queues: reused after a later consumed release, never before, under both fence policies");
    }

    /// Each return class decides the fence; reuse never waits on a met fence.
    pub fn return_classes() {
        let next = Cell::new(1);
        let alloc = Allocator { client: None, next: &next };
        let pool = Pool::new(true).unwrap();
        // Three records published, two of them consumed.
        crate::channel::set(3, 1);

        // Unseen: fence 0, reused at once with no further record.
        let object = work_state(&pool, &alloc);
        assert!(object.lease.is_some() && object.return_mark().is_some());
        let id = object.id;
        drop(object);
        assert_eq!(fence(&pool, Family::WorkState, id), Some(0), "an unseen work state needs no fence");
        let object = work_state(&pool, &alloc);
        assert_eq!(object.id, id, "an unseen work state is reused before any later record");
        assert!(object.return_mark().unwrap().0.load(Ordering::Relaxed) == ReturnMark::UNSEEN, "a reuse starts unseen");

        // Released: the witness at release, already met.
        let mark = object.return_mark().unwrap();
        mark.expose();
        mark.released(crate::channel::control_witnessed());
        drop(mark);
        drop(object);
        assert_eq!(fence(&pool, Family::WorkState, id), Some(1), "a released work state waits for its witness");
        let object = work_state(&pool, &alloc);
        assert_eq!(object.id, id, "a released work state is reused before any later record");

        // Strict: exposed without a release.
        object.return_mark().unwrap().expose();
        drop(object);
        assert_eq!(fence(&pool, Family::WorkState, id), Some(4), "an exposed work state keeps control_fence()");
        let fresh = work_state(&pool, &alloc);
        assert_ne!(fresh.id, id, "a waiting work state is not reused while there is room");
        assert!(fresh.lease.is_some());
        crate::channel::set(4, 4);
        let again = work_state(&pool, &alloc);
        assert_eq!(again.id, id, "reused once the firmware consumed a later record");

        // A release before a later exposure does not hold: strict again.
        let mark = again.return_mark().unwrap();
        mark.expose();
        mark.released(4);
        mark.expose();
        drop(mark);
        let id = again.id;
        drop(again);
        assert_eq!(fence(&pool, Family::WorkState, id), Some(5), "exposed after its release");

        // Retained by a queue record: strict whatever the owner does before or after.
        for order in 0..3 {
            let object = work_state(&pool, &alloc);
            let mark = object.return_mark().unwrap();
            match order {
                0 => { mark.expose(); mark.retain(); mark.released(4); }
                1 => { mark.expose(); mark.released(4); mark.retain(); }
                _ => { mark.retain(); mark.expose(); mark.released(4); }
            }
            drop(mark);
            let id = object.id;
            drop(object);
            assert_eq!(fence(&pool, Family::WorkState, id), Some(5), "a retained record's work state, order {order}");
        }
        // An unseen work state stays unseen through a release.
        let object = work_state(&pool, &alloc);
        object.return_mark().unwrap().released(4);
        let id = object.id;
        drop(object);
        assert_eq!(fence(&pool, Family::WorkState, id), Some(0));

        // Other families keep #1978's fence; only work states carry a mark.
        let object = descriptor(&pool, &alloc);
        assert!(object.return_mark().is_none());
        let id = object.id;
        drop(object);
        assert_eq!(fence(&pool, Family::Descriptor, id), Some(4), "descriptors wait for every record published");
        drop(fresh);
        let s = snapshot(&pool);
        assert_eq!(returns(&pool), [3, 1, 5], "return classes\n{s}");
        assert_eq!(crate::count(&s, "cached_objects_1 ", "overruns="), 0);
        println!("return classes: unseen 0, released at its witness, exposed or retained control_fence()");
    }

    /// A full family whose returned entries all wait leaves a new object uncached instead of
    /// reusing one, on every GPU. Its owner's drop keeps it mapped until `control_fence()`.
    pub fn full_family() {
        for after_release in [true, false] {
            for family in [Family::WorkState, Family::Descriptor] {
                let what = format!("{family:?}, after_release {after_release}");
                let line = format!("cached_objects_{} ", family as usize);
                let next = Cell::new(1);
                let alloc = Allocator { client: None, next: &next };
                let pool = Pool::new(after_release).unwrap();
                let get = || match family {
                    Family::WorkState => work_state(&pool, &alloc),
                    _ => descriptor(&pool, &alloc),
                };
                crate::forget_unmapped();
                crate::channel::set(10, 7);
                let mut live: Vec<_> = (0..POOL_SLOTS).map(|_| get()).collect();
                assert!(live.iter().all(|o| o.lease.is_some()));
                for object in &live {
                    if let Some(mark) = object.return_mark() { mark.expose(); }
                }
                let waiting: Vec<_> = live.drain(..POOL_SLOTS / 2).collect();
                drop(waiting);
                let s = snapshot(&pool);
                assert_eq!(crate::count(&s, &line, "waiting="), 32, "{what}\n{s}");
                assert_eq!(crate::count(&s, &line, "used="), 64, "{what}\n{s}");

                // No room and no met fence: a fresh object, uncached, never an overrun.
                let object = get();
                let s = snapshot(&pool);
                assert!(object.lease.is_none(), "{what}: a waiting entry was reused before its fence");
                assert_eq!(object.id, 65, "{what}");
                assert_eq!(crate::count(&s, &line, "overruns="), 0, "{what}\n{s}");
                assert_eq!(crate::count(&s, &line, "uncached="), 1, "{what}\n{s}");
                assert_eq!(crate::count(&s, &line, "returned="), 32, "{what}\n{s}");
                assert!(object.return_mark().is_none(), "an uncached work state has no mark");
                let (id, size) = (object.id, object.size());
                drop(object);
                assert!(!unmapped(id), "{what}: an uncached object was unmapped before its fence");
                let s = snapshot(&pool);
                assert_eq!(crate::count(&s, "uncached_objects_fenced", "waiting="), 1, "{what}\n{s}");
                assert_eq!(crate::count(&s, "uncached_objects_fenced", "bytes="), size as u64, "{what}\n{s}");

                // Still no progress: another uncached object, the first one stays mapped.
                let second = get();
                assert!(second.lease.is_none() && second.id == 66, "{what}");
                assert!(!unmapped(id), "{what}: unmapped before its fence");
                // Every record consumed but not the one after the drop: still mapped.
                crate::channel::set(10, 10);
                let third = get();
                if family == Family::Descriptor && after_release {
                    // A18 Pro descriptors wait for control_published() only: reused now.
                    assert!(third.lease.is_some(), "{what}");
                } else {
                    assert!(third.lease.is_none(), "{what}");
                }
                drop(third);
                assert!(!unmapped(id), "{what}: unmapped one record before its fence");
                // The next record is consumed: the next allocation unmaps it, and reuses.
                crate::channel::set(11, 11);
                let reused = get();
                assert!(reused.lease.is_some(), "{what}: a met fence is reused in a full family");
                assert!(unmapped(id), "{what}: a met fence unmaps the uncached object");
                assert!(crate::unmapped_at(id).unwrap() >= 11, "{what}: unmapped before its fence");
                let s = snapshot(&pool);
                assert_eq!(crate::count(&s, &line, "overruns="), 0, "{what}\n{s}");

                // Firmware stop unmaps what still waits; later drops unmap at once.
                let id = second.id;
                drop(second);
                assert!(!unmapped(id), "{what}");
                pool.stop_after_firmware();
                assert!(unmapped(id), "{what}: firmware stop releases deferred objects");
                assert_eq!(crate::count(&snapshot(&pool), "uncached_objects_fenced", "waiting="), 0);
                drop((reused, live));
                if !after_release {
                    assert_eq!(returns(&pool), [0, 0, 0], "work-state classes are counted on the A18 Pro only");
                }
            }

            // An uncached object kept until stop leaves the deferred list alone.
            let next = Cell::new(1);
            let alloc = Allocator { client: None, next: &next };
            let pool = Pool::new(after_release).unwrap();
            crate::forget_unmapped();
            crate::channel::set(10, 7);
            let live: Vec<_> = (0..POOL_SLOTS).map(|_| descriptor(&pool, &alloc)).collect();
            let mut kept = descriptor(&pool, &alloc);
            let late = descriptor(&pool, &alloc);
            assert!(kept.lease.is_none() && late.lease.is_none());
            kept.retain_until_stop(&pool);
            let id = kept.id;
            drop(kept);
            crate::channel::set(20, 20);
            drop(descriptor(&pool, &alloc));
            let s = snapshot(&pool);
            assert!(!unmapped(id), "a kept object is unmapped only at stop");
            assert_eq!(crate::count(&s, "firmware_linked_objects", "kept="), 1, "{s}");
            pool.stop_after_firmware();
            assert!(unmapped(id));
            let id = late.id;
            drop(late);
            assert!(unmapped(id), "after firmware stop an uncached object is unmapped at once");
            drop(live);
        }
        println!("full family: no family reuses a waiting entry; uncached objects stay mapped until control_fence() or stop");
    }

    #[derive(Clone, Copy, PartialEq, Debug)]
    enum Model { Unseen, Strict, Retained, Released(u64) }

    /// Random A18 Pro operations against the specified marks.
    pub fn model(seed: u64, steps: usize) {
        crate::channel::set(0, 0);
        let next = Cell::new(1);
        let alloc = Allocator { client: None, next: &next };
        let pool = Pool::new(true).unwrap();
        crate::forget_unmapped();
        let mut rng = crate::Rng(seed);
        let mut work: Vec<(PooledObject, Model)> = Vec::new();
        let mut others: Vec<PooledObject> = Vec::new();
        let mut expected = std::collections::HashMap::new();
        let mut classes = [0u64; 3];
        let mut uncached = 0;
        // Uncached objects their owner dropped, with the fence they must stay mapped for.
        let mut deferred: std::collections::HashMap<u64, u64> = std::collections::HashMap::new();
        let mut reaped = 0;
        for _ in 0..steps {
            for (id, fence) in deferred.clone() {
                if let Some(at) = crate::unmapped_at(id) {
                    assert!(at >= fence, "uncached object {id} unmapped at {at} before its fence {fence}");
                    deferred.remove(&id);
                    reaped += 1;
                }
            }
            let witnessed = crate::channel::control_witnessed();
            // Allocations outnumber drops below a full family and the reverse above it.
            let roll = rng.below(100);
            let roll = if work.len() < POOL_SLOTS { roll } else { (roll + 10) % 100 };
            match roll {
                0..=29 => {
                    let (reserved, ready) = {
                        let inner = pool.inner.lock();
                        let begin = Family::WorkState as usize * POOL_SLOTS;
                        (inner.reserved[1], inner.returned[begin..begin + POOL_SLOTS].iter().flatten()
                            .any(|e| e.ready(witnessed, crate::channel::release_witnessed())))
                    };
                    let object = work_state(&pool, &alloc);
                    match expected.remove(&object.id) {
                        Some(fence) => assert!(fence <= witnessed, "work state reused at {witnessed} before its fence {fence}"),
                        None => {
                            assert!(!ready, "a ready work state was not reused");
                            assert_eq!(object.lease.is_some(), reserved < POOL_SLOTS, "fresh work state caching");
                            uncached += u64::from(object.lease.is_none());
                        }
                    }
                    work.push((object, Model::Unseen));
                }
                30..=54 if !work.is_empty() => {
                    let index = rng.below(work.len() as u64) as usize;
                    let (object, mark) = work.swap_remove(index);
                    let published = crate::channel::control_published();
                    let cached = object.lease.is_some();
                    let (class, fence) = match mark {
                        Model::Unseen => (0, 0),
                        Model::Released(w) => (1, w),
                        Model::Strict | Model::Retained => (2, published + 1),
                    };
                    let id = object.id;
                    drop(object);
                    if cached {
                        classes[class] += 1;
                        assert_eq!(self::fence(&pool, Family::WorkState, id), Some(fence), "{mark:?}");
                        expected.insert(id, fence);
                    } else {
                        assert!(!unmapped(id), "an uncached work state was unmapped before its fence");
                        deferred.insert(id, published + 1);
                    }
                }
                55..=74 if !work.is_empty() => {
                    let index = rng.below(work.len() as u64) as usize;
                    let (object, mark) = &mut work[index];
                    let Some(handle) = object.return_mark() else { continue };
                    match rng.below(3) {
                        0 => { handle.expose(); if *mark != Model::Retained { *mark = Model::Strict; } }
                        1 => { handle.retain(); *mark = Model::Retained; }
                        _ => {
                            // The witness when the owner's release was found consumed.
                            handle.released(witnessed);
                            if *mark == Model::Strict { *mark = Model::Released(witnessed.max(1)); }
                        }
                    }
                }
                75..=82 => {
                    if others.len() < 80 && rng.below(2) == 0 {
                        others.push(descriptor(&pool, &alloc));
                    } else if !others.is_empty() {
                        let object = others.swap_remove(rng.below(others.len() as u64) as usize);
                        let (id, cached) = (object.id, object.lease.is_some());
                        let published = crate::channel::control_published();
                        drop(object);
                        if cached {
                            assert_eq!(fence(&pool, Family::Descriptor, id), Some(published));
                        } else {
                            assert!(!unmapped(id), "an uncached descriptor was unmapped before its fence");
                            deferred.insert(id, published + 1);
                        }
                    }
                }
                83..=90 => crate::channel::publish(),
                _ => crate::channel::consume(rng.below(3)),
            }
        }
        let s = snapshot(&pool);
        assert_eq!(crate::count(&s, "cached_objects_1 ", "overruns="), 0, "{s}");
        assert_eq!(crate::count(&s, "cached_objects_1 ", "uncached="), uncached, "{s}");
        assert_eq!(returns(&pool), classes, "{s}");
        assert_eq!(crate::count(&s, "uncached_objects_fenced", "waiting="), deferred.len() as u64, "{s}");
        pool.stop_after_firmware();
        assert!(deferred.keys().all(|&id| unmapped(id)), "firmware stop leaves deferred objects mapped");
        println!("model seed {seed}: classes unseen/released/strict {classes:?}, uncached {uncached}, \
                  reaped after fence {reaped}, overruns 0");
    }

    /// The context accessors, compiled from context.rs, against the pool above.
    pub mod context {
        use super::*;
        type Arc<T> = std::sync::Arc<T>;
        use crate::kernel::sync::Mutex;
        const UAT_PGSZ: usize = crate::mmu::UAT_PGSZ;
        const FREE: u32 = u32::MAX;
        const NODE_STRIDE: usize = 0x100;
        pub struct SchedulerStorage;
        pub mod mmu { pub struct ContextHold; }
        pub struct QosLease;
        pub struct WorkStorage { pub object: PooledObject }
        pub struct Kill;
@PAGES@
        pub struct Context {
            work: Arc<Mutex<WorkStorage>>,
            work_base: u64,
            work_mark: Option<Arc<ReturnMark>>,
            exposure: Arc<Exposure>,
            scheduler: Arc<SchedulerStorage>,
            hold: Arc<mmu::ContextHold>,
            qos: Arc<QosLease>,
            kill: Arc<Kill>,
            /// The work-list head the firmware left.
            head: Cell<[u64; 2]>,
        }
        impl Context {
            fn work_head(&self) -> Result<[u64; 2]> { Ok(self.head.get()) }
@METHODS@
        }
        pub struct WorkStateLease { context: Arc<Context>, word: core::sync::atomic::AtomicU32 }
        impl WorkStateLease {
            fn word(&self) -> u32 { self.word.load(Ordering::Acquire) }
@NODE@
        }

        fn new_context(pool: &kernel::sync::Arc<Pool>, alloc: &Allocator<'_>) -> (Arc<Context>, u64) {
            let mut object = super::work_state(pool, alloc);
            let exposure = Arc::new(Exposure::new());
            object.defer_once_exposed(&exposure);
            let (id, work_base, work_mark) = (object.id, object.gpu_va(), object.return_mark());
            let context = Arc::new(Context {
                work: Arc::new(Mutex::new(WorkStorage { object })), work_base, work_mark, exposure,
                scheduler: Arc::new(SchedulerStorage), hold: Arc::new(mmu::ContextHold), qos: Arc::new(QosLease), kill: Arc::new(Kill),
                head: Cell::new([0, work_base + (UAT_PGSZ + 0x400) as u64]),
            });
            (context, id)
        }

        pub fn accessors() {
            for after_release in [true, false] {
                let next = Cell::new(1);
                let alloc = Allocator { client: None, next: &next };
                let pool = Pool::new(after_release).unwrap();
                crate::forget_unmapped();
                crate::channel::set(6, 4);
                let strict = 7;
                let (unseen, released) = if after_release { (0, 4) } else { (7, 7) };
                let check = |id: u64, want: u64, what: &str| {
                    assert_eq!(super::fence(&pool, Family::WorkState, id), Some(want), "{what}, after_release {after_release}")
                };

                // Never published: the head is compared, never handed out.
                let (context, id) = new_context(&pool, &alloc);
                assert_eq!(context.work_head_address(), context.work_base + 0x4400);
                assert!(!context.retain_linked_work(&pool));
                drop(context);
                check(id, unseen, "a context that never exposed its work state");

                // A queue record names the head; the release is consumed with the list empty.
                let (context, id) = new_context(&pool, &alloc);
                assert_eq!(context.work_head_va(), context.work_head_address());
                assert!(!context.retain_linked_work(&pool));
                drop(context);
                check(id, released, "a released context");

                // A command names a node; the context goes without a consumed release.
                let (context, id) = new_context(&pool, &alloc);
                let lease = WorkStateLease { context: context.clone(), word: FREE.into() };
                assert!(lease.node_va().is_err());
                lease.word.store(5, Ordering::Release);
                assert_eq!(lease.node_va().unwrap(), context.work_base + 5 * NODE_STRIDE as u64);
                drop((lease, context));
                check(id, strict, "a command's work state");

                // A retained queue record names it, before or after the release.
                for before in [true, false] {
                    let (context, id) = new_context(&pool, &alloc);
                    let _ = context.work_head_va();
                    let pages = if before { Some(context.retain_firmware_pages()) } else { None };
                    assert!(!context.retain_linked_work(&pool));
                    let pages = pages.unwrap_or_else(|| context.retain_firmware_pages());
                    drop(context);
                    assert_eq!(super::fence(&pool, Family::WorkState, id), None, "the record's pages hold it");
                    drop(pages);
                    check(id, strict, "a retained record's work state");
                }

                // A linked list keeps the storage until stop.
                let (context, id) = new_context(&pool, &alloc);
                let _ = context.work_head_va();
                context.head.set([context.work_base, context.work_base + 0x98]);
                assert!(context.retain_linked_work(&pool));
                drop(context);
                assert_eq!(super::fence(&pool, Family::WorkState, id), None, "linked work is kept");
                assert!(!unmapped(id));
            }
            println!("context: records, commands and retained records mark the work state; a consumed release with an empty list releases it");
        }

        /// Queues created and closed without work publish no control record, so the control
        /// fence never moves. Once the work-state family is full of objects waiting for it,
        /// each further context gets an uncached work state: one never exposed is unmapped at
        /// once and the deferred list does not grow; one a record or a command exposed still
        /// waits for the fence.
        pub fn create_close_loop() {
            for after_release in [true, false] {
                let what = format!("after_release {after_release}");
                let next = Cell::new(1);
                let alloc = Allocator { client: None, next: &next };
                let pool = Pool::new(after_release).unwrap();
                crate::forget_unmapped();
                crate::channel::set(10, 7);
                // Fill the family with work states a queue record exposed and nothing released.
                let exposed: Vec<_> = (0..POOL_SLOTS).map(|_| new_context(&pool, &alloc)).collect();
                for (context, _) in &exposed {
                    let _ = context.work_head_va();
                }
                drop(exposed);
                let s = snapshot(&pool);
                assert_eq!(crate::count(&s, "cached_objects_1 ", "waiting="), POOL_SLOTS as u64, "{what}\n{s}");

                // The loop: create, compare the head (no exposure), close.
                for round in 0..4096u64 {
                    let (context, id) = new_context(&pool, &alloc);
                    assert!(context.work.lock().object.lease.is_none(), "{what}: full family, uncached");
                    assert_eq!(context.work_head_address(), context.work_base + 0x4400);
                    drop(context);
                    assert!(unmapped(id), "{what}: round {round}: an unexposed work state waits for a fence");
                }
                let s = snapshot(&pool);
                assert_eq!(crate::count(&s, "uncached_objects_fenced", "waiting="), 0, "{what}\n{s}");
                assert_eq!(crate::count(&s, "uncached_objects_fenced", "bytes="), 0, "{what}\n{s}");
                assert_eq!(crate::count(&s, "uncached_objects_fenced", "unexposed_freed="), 4096, "{what}\n{s}");
                assert_eq!(pool.inner.lock().deferred_reserved, 0, "{what}: no reservation is left behind");

                // A queue record names the head: it waits for the fence like any uncached object.
                let (context, id) = new_context(&pool, &alloc);
                let _ = context.work_head_va();
                drop(context);
                assert!(!unmapped(id), "{what}: an exposed uncached work state was unmapped before its fence");
                // A command names a node of another: the same.
                let (context, node_id) = new_context(&pool, &alloc);
                let lease = WorkStateLease { context: context.clone(), word: 5.into() };
                let _ = lease.node_va().unwrap();
                drop((lease, context));
                assert!(!unmapped(node_id), "{what}: a command's uncached work state was unmapped early");
                let s = snapshot(&pool);
                assert_eq!(crate::count(&s, "uncached_objects_fenced", "waiting="), 2, "{what}\n{s}");
                // The fence is met: the next allocation unmaps both.
                crate::channel::set(11, 11);
                drop(new_context(&pool, &alloc));
                assert!(unmapped(id) && unmapped(node_id), "{what}: unmapped once the fence is met");
                assert_eq!(crate::count(&snapshot(&pool), "uncached_objects_fenced", "waiting="), 0);
            }
            println!("context: 4096 queue create/close cycles without work leave no deferred object; exposed ones wait for the fence");
        }
    }
}

fn main() {
    now::client_pool_retirement();
    now::cached_queue_reuse();
    now::uncached_pooled();
    now::return_classes();
    now::full_family();
    let (mut allocations, mut uncached, mut overruns) = (0, 0, 0);
    for seed in 1..=24u64 {
        let ops = ops(seed.wrapping_mul(0x9e37_79b9_7f4a_7c15), 6000);
        let trace = now::differential(&ops, false);
        assert_eq!(base::differential(&ops, false), trace,
                   "decisions without after_release differ from the pool before #1978 (seed {seed})");
        allocations += trace.iter().filter(|line| line.starts_with("alloc")).count();
        uncached += trace.iter().filter(|line| line.ends_with("cached=false")).count();
        overruns += count(trace.last().unwrap(), "cached_objects_fenced", "overruns=");
    }
    assert!(uncached > 0, "the traces must fill families");
    assert_eq!(overruns, 0, "a reuse before its fence");
    println!("differential: without after_release, 24 random traces match the pool before linux#1978 \
              with reuse limited to met fences ({allocations} allocations, {uncached} uncached, 0 overruns)");
    for seed in 1..=24u64 {
        now::model(seed.wrapping_mul(0x2545_f491_4f6c_dd1d), 6000);
    }
    now::context::accessors();
    now::context::create_close_loop();
}
'''


def source_rules(context, observation, tree):
    """Every exposure of the work storage address goes through a marking accessor."""
    # Only these use work_base: the field, Context::new, the head and the node accessor.
    assert context.count('work_base') == 6, context.count('work_base')
    head = block(context, '    pub(crate) fn work_head_address(')
    node = block(context, '    pub(crate) fn node_va(&self) -> Result<u64> {')
    assert 'self.work_base + (UAT_PGSZ + 0x400) as u64' in head
    assert 'self.context.work_base + u64::from(word & 63) * NODE_STRIDE as u64' in node
    assert node.index('return Err(EINVAL);') < node.index('self.context.expose_work();') < node.index('Ok(')
    assert 'self.expose_work();' in block(context, '    pub(crate) fn work_head_va(')
    assert 'mark.retain();' in block(context, '    pub(crate) fn retain_firmware_pages(')
    # The only gpu_va reads of the work object: its base, and a node's own counter link.
    assert context.count('object.gpu_va()') == 2
    assert 'let work_base = object.gpu_va();' in context
    assert 'fw::WorkNode::new(self.object.gpu_va() + counter as u64, word)' in context
    # A release is marked only where retain_linked_work found the list empty.
    linked = block(context, '    pub(crate) fn retain_linked_work(')
    assert re.search(r'if linked \{\n\s+self\.work\.lock\(\)\.object\.retain_until_stop\(pool\);\n'
                     r'\s+\} else if let Some\(mark\) = &self\.work_mark \{\n'
                     r'\s+mark\.released\(super::channel::control_witnessed\(\)\);', linked), linked
    assert context.count('.released(') == 1 and context.count('.retain()') == 1
    # The non-marking address only feeds comparisons with the host's own reads.
    users = []
    for path in sorted(tree.rglob('*.rs')):
        for number, line in enumerate(path.read_text().splitlines(), 1):
            if 'work_head_address()' in line and 'fn work_head_address' not in line:
                users.append((path.relative_to(tree).as_posix(), line.strip()))
    assert all(name in ('g17/context.rs', 'g17/queue/render/observation.rs') for name, _ in users), users
    for name, line in users:
        assert ('== [0, ' in line or '!= [0, ' in line or line.startswith('must_retain(')
                or line == 'self.work_head_address()'), (name, line)
    assert len(users) == 4, users
    # Whatever may hand an address of the context's pages to the firmware exposes them: the
    # work storage's accessors (above), the scheduler page's only address reader, publication.
    assert context.count('scheduler.gpu_va()') == 1, context.count('scheduler.gpu_va()')
    assert 'self.exposure.expose();' in block(context, '    pub(crate) fn scheduler_va(')
    assert 'self.exposure.expose();' in block(context, '    fn expose_work(')
    assert 'self.exposure.expose();' in block(context, '    pub(crate) fn mark_published(')
    assert context.count('object.defer_once_exposed(&exposure);') == 2
    for path in sorted(tree.rglob('*.rs')):
        text = path.read_text()
        assert not re.search(r'scheduler_owner\(\)[^;]*gpu_va', text), path
    assert 'job_list_empty: head == [0, memory.context.work_head_address()],' in observation
    teardown = (tree / 'g17/runtime/teardown.rs').read_text()
    pub_rel = block(teardown, '    fn publish_release(')
    assert re.search(r'Rings::publish_control\([\s\S]*?SchedulerStateRelease[\s\S]*?\)\?;\s*'
                     r'crate::g17::channel::published_release\(\);', pub_rel), pub_rel
    print('source: records and commands mark the work state; only a consumed empty-list release releases it')


def cache_policy(context, compute, memory, render, prepare):
    """The firmware-cached prefix each pooled G17 object family gets. Returns the failures."""
    failures = []

    def need(text, pattern, what):
        if not re.search(pattern, text):
            failures.append(what)

    # Work nodes: uncached on M5, the node page cached on G17P; the counter page stays uncached.
    need(context, r'pool\.allocate\(\s*alloc,\s*Family::WorkState,\s*2 \* UAT_PGSZ,\s*'
         r'if alloc\.uat\.is_m5\(\) \{ 0 \} else \{ UAT_PGSZ \},', 'work nodes: M5 uncached, G17P node page cached')
    # M5 scheduler pages, which are zeroed and reinitialised on reuse, stay uncached.
    need(context, r'Family::Scheduler,\s*UAT_PGSZ,\s*0,', 'M5 scheduler pages uncached')
    # Compute descriptors: uncached on M5, cached on G17P.
    need(compute, r'Family::Descriptor,\s*size,\s*if alloc\.uat\.is_m5\(\) \{ 0 \} else \{ size \},',
         'compute descriptors: M5 uncached, G17P cached')
    # The compute graph, whose queue record is rebound in place, is an ordinary uncached allocation.
    need(compute, r'let mut graph = alloc\.kernel\(GRAPH_SIZE \+ mmu::UAT_PGSZ, page, prot, cpu\)\?;',
         'compute graph uncached')
    if 'Family::QueueState' in compute:
        failures.append('compute graph not pooled')
    # Render queue records: uncached on M5, the record pages cached on G17P.
    need(memory, r'Family::QueueState,\s*graph_size,\s*if m5 \{ 0 \} else \{ RECORD_BYTES \},\s*prot,',
         'render queue records: M5 uncached, G17P cached')
    # A G17P record is never stored to after a kick named it. The work slot is stored only
    # while the graph has none, and a different one is refused.
    slot = block(memory, 'pub(super) fn bind_work_slot(')
    need(slot, r'Some\(bound\) if bound != slot => return Err\(EINVAL\),\s*Some\(_\) => \{\}\s*None => \{'
         r'[^}]*\+ WORK_SLOT\)\?\s*\.store\(slot, Ordering::Relaxed\);\s*\}\s*'
         r'self\.graph\.work_slot = Some\(slot\);',
         'render work slot stored only before the first kick')
    if len(re.findall(r'WORK_SLOT\)', memory)) != 1 or 'write_unaligned' in memory:
        failures.append('render queue records stored outside the first work-slot binding')
    # Only the same context keeps a graph; any other gets new records.
    need(prepare, r'let foreign = !Arc::ptr_eq\(pair\.context\(\), &self\.context\);', 'new graph per context')
    need(render, r'let keep_graph = Arc::ptr_eq\(self\.context\(\), &context\);', 'graph kept per context')
    # The render channel of a pair keeps the slot its records carry.
    need(render, r'let required = self\.memory\.graph\.work_slot;\s*'
         r'let work_slot = work\.render_channel\(self\.slot, required,', 'render channel keeps the work slot')
    return failures


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n', 1)[0])
    ap.add_argument('--mutation', choices=sorted(MUTATIONS))
    args = ap.parse_args()

    obj = (DRIVER / 'g17/object.rs').read_text()
    ctx = (DRIVER / 'g17/context.rs').read_text()
    chan = (DRIVER / 'g17/channel.rs').read_text()
    observation = (DRIVER / 'g17/queue/render/observation.rs').read_text()
    base_text = subprocess.run(['git', '-C', str(ROOT), 'show', f'{BASE}:drivers/gpu/drm/asahi/g17/object.rs'],
                          check=True, capture_output=True, text=True).stdout
    # BASE's decisions with reuse limited to met fences: a full family never overruns.
    base = replace(base_text, 'Some((index, _, ready)) if ready || !room => {', 'Some((index, _, ready)) if ready => {')
    # BASE predates uncached queue state. A zero prefix keeps its lease and needs no conversion.
    base = replace(base, 'if !reserved {\n            return Ok(result);',
                   'if !reserved || prefix == 0 {\n            return Ok(result);')
    source_rules(ctx, observation, DRIVER)

    policy = {'context': ctx, 'compute': (DRIVER / 'g17/queue/compute.rs').read_text(),
              'memory': (DRIVER / 'g17/queue/render/memory.rs').read_text(),
              'render': (DRIVER / 'g17/queue/render.rs').read_text(),
              'prepare': (DRIVER / 'g17/runtime/render/prepare.rs').read_text()}
    if args.mutation and MUTATIONS[args.mutation][0].startswith('policy-'):
        where, old, new = MUTATIONS[args.mutation]
        policy[where[len('policy-'):]] = replace(policy[where[len('policy-'):]], old, new)
    failures = cache_policy(policy['context'], policy['compute'], policy['memory'], policy['render'],
                            policy['prepare'])
    for failure in failures:
        print(f'FAIL line 0: cache policy: {failure}')
    if failures:
        return 1
    print('cache policy: in-place rewritten records uncached everywhere; work nodes, compute descriptors and '
          'render queue records uncached on M5 and cached on G17P, render records never rewritten')
    if args.mutation and MUTATIONS[args.mutation][0].startswith('policy-'):
        return 0

    now = pool_source(obj)
    pages, methods, node = context_source(ctx)
    fw_chan = (DRIVER / 'g17/fw/channels.rs').read_text()
    slots_m = re.search(r'pub\(crate\) const DEVICE_CONTROL_SLOTS: u32 = (\d+);', fw_chan)
    assert slots_m, 'DEVICE_CONTROL_SLOTS not found in g17/fw/channels.rs'
    channel = '\n'.join(re.search(r'(?ms)^(?:///[^\n]*\n)*static ' + name + r': AtomicU64 = AtomicU64::new\(0\);', chan).group(0)
                        for name in ['CONTROL_PUBLISHED', 'CONTROL_CONSUMED', 'RELEASE_PUBLISHED', 'RELEASE_CONSUMED'])
    channel += '\n' + '\n'.join(block(chan, 'pub(crate) fn ' + sig)
                                for sig in ['control_fence()', 'control_published()', 'control_witnessed()',
                                            'release_witnessed()', 'published_release()',
                                            'observe_control(consumer: u32, producer: u32)'])
    if args.mutation:
        where, old, new = MUTATIONS[args.mutation]
        if where == 'object':
            now = replace(now, old, new)
        elif where == 'channel':
            channel = replace(channel, old, new)
        else:
            methods, node = (replace(methods, old, new), node) if old in methods else (methods, replace(node, old, new))
    code = (PRELUDE.replace('@DEVICE_CONTROL_SLOTS@', slots_m.group(1)).replace('@CHANNEL@', channel)
            .replace('@BASE@', pool_source(base)).replace('@NOW@', now)
            .replace('@PAGES@', pages).replace('@METHODS@', methods).replace('@NODE@', node))

    with tempfile.TemporaryDirectory() as work:
        fixture = Path(work) / 'object-fence.rs'
        fixture.write_text(code)
        binary = Path(work) / 'object-fence'
        built = subprocess.run([os.environ.get('RUSTC', 'rustc'), '--edition=2021', str(fixture), '-o', str(binary)],
                               capture_output=True, text=True)
        if built.returncode:
            print(built.stdout + built.stderr)
            print('object-fence harness did not compile')
            return 1
        ran = subprocess.run([str(binary)], capture_output=True, text=True)
        print(ran.stdout + ran.stderr, end='')
        return ran.returncode


if __name__ == '__main__':
    sys.exit(main())
