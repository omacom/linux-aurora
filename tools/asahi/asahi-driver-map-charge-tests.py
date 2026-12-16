#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Run the page-table charge of driver mappings and binds, actual bodies, at the memory limits.

The harness compiles from drivers/gpu/drm/asahi/pgtable.rs the page-table walk (walk(),
walk_inner(), free_table()) with alloc_pages(), prepare_map(), prepare_driver_map(), charge_to()
and Drop; from memacct.rs Ledger::reserve(), Charge::transfer(), Usage, try_add_within() and
sub(); and from mmu.rs VmInner::map_node(), which makes every mapping of the driver in a
client's address space. They run against a model of the page allocator that counts live pages.

What it shows:
- at the client's limit and at the device's, map_node() succeeds: its tables are allocated and
  charged, and nothing is counted as refused;
- at the same limits the tables of a bind (alloc_pages() and prepare_map()) are refused with
  ENOMEM, charged nothing and freed, also right after a driver mapping went past the limit;
- below the limits both paths charge the same;
- a driver mapping whose leaves are taken still fails with EBUSY before a table is allocated, and
  one the page allocator has no page for still fails with ENOMEM, charging only the tables kept;
- dropping the page table gives back every page and every charged byte;
- each refusal records the failing comparison, even when the charge is rolled back.
Source checks: bind_object() and sm_step_map() do not use the driver path.

Not shown: kernel or GPU execution, the memory cgroup, or which submissions need a new table.
"""
import argparse
import json
from pathlib import Path
import re
import subprocess

ROOT = Path(__file__).resolve().parents[2] / 'drivers/gpu/drm/asahi'

MUTATIONS = {
    'wrong-scope': ('memacct.rs', 'r.kernel.is_some(),', 'r.kernel.unwrap_or(0) != 0,'),
    'wrong-operation': ('memacct.rs', 'matches!(operation, Operation::Transfer),', 'false,'),
    'wrong-budget': ('memacct.rs', 'matches!(budget, Budget::Unreclaimable),', 'false,'),
    # The driver path refuses again.
    'admit-driver-map': ('pgtable.rs', 'self.prepare_tables(range, Missing::Commit)',
                         'self.prepare_tables(range, Missing::Admit)'),
    'map-node-admits': ('mmu.rs', 'self.page_table.prepare_driver_map(node.start()..end)?;',
                        'self.page_table.prepare_map(node.start()..end)?;'),
    # Binds are no longer bounded.
    'commit-prepared-bind': ('pgtable.rs', 'self.prepare_tables(range, Missing::Admit)',
                             'self.prepare_tables(range, Missing::Commit)'),
    'commit-bind': ('pgtable.rs', 'self.with_pages(iova_range, Missing::Admit, false, |_, _| Ok(()))',
                    'self.with_pages(iova_range, Missing::Commit, false, |_, _| Ok(()))'),
    # Driver tables are not counted.
    'uncharged-driver-map': ('pgtable.rs', 'charge.add(UAT_PGSZ as u64);', ''),
}


def item(source, signature):
    start = source.index(signature)
    opening = source.index('{', start)
    depth, end = 1, opening + 1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[start:end]


def optional(source, signature):
    return item(source, signature) if signature in source else ''


PRELUDE = r'''
#![allow(dead_code, unused_imports, unused_macros, unused_variables, unused_mut, unused_unsafe, unexpected_cfgs, unreachable_code)]
use std::cell::Cell;
use std::collections::HashMap;
use std::mem::size_of;
use std::ops::Range;
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
type Error = i32;
type Result<T = (), E = Error> = std::result::Result<T, E>;
const EIO: Error = -5;
const ENOMEM: Error = -12;
const EBUSY: Error = -16;
const EINVAL: Error = -22;
const EOVERFLOW: Error = -75;
type PhysicalAddr = u64;
type Gfp = u32;
const GFP_KERNEL: Gfp = 1;
const GFP_KERNEL_ACCOUNT: Gfp = 3;
const __GFP_ZERO: Gfp = 4;
macro_rules! pr_err { ($($t:tt)*) => { { let _ = format!($($t)*); } } }
macro_rules! pr_warn { ($($t:tt)*) => { panic!($($t)*) } }
macro_rules! mod_pr_debug { ($($t:tt)*) => { { let _ = format!($($t)*); } } }
macro_rules! dev_err { ($($t:tt)*) => { panic!("dev_err") } }
fn align(value: u64, to: u64) -> u64 { (value + to - 1) & !(to - 1) }
fn clean_poc(_: *const u8, _: usize) {}
fn poc_barrier() {}
mod mem { pub fn sync() {} }
struct KVec<T>(Vec<T>);
impl<T: PartialEq> KVec<T> {
    fn new() -> Self { Self(Vec::new()) }
    fn reserve(&mut self, n: usize, _: Gfp) -> Result { self.0.reserve(n); Ok(()) }
    fn push_within_capacity(&mut self, v: T) -> Result { self.0.push(v); Ok(()) }
    fn contains(&self, v: &T) -> bool { self.0.contains(v) }
    fn retain(&mut self, f: impl FnMut(&mut T) -> bool) { self.0.retain_mut(f) }
    fn swap_remove(&mut self, i: usize) -> T { self.0.swap_remove(i) }
    fn iter(&self) -> std::slice::Iter<'_, T> { self.0.iter() }
}
// The page allocator: fake physical addresses inside the 42-bit output range.
#[repr(C, align(16384))]
struct Frame([u8; 16384]);
thread_local! {
    static FRAMES: std::cell::RefCell<HashMap<u64, Box<Frame>>> = Default::default();
    static NEXT: Cell<u64> = const { Cell::new(0x8_0000_0000) };
    /// Pages the allocator still has.
    static ROOM: Cell<usize> = const { Cell::new(usize::MAX) };
}
fn live() -> usize { FRAMES.with(|f| f.borrow().len()) }
struct Page(u64);
impl Page {
    fn alloc_page(_: Gfp) -> Result<Page> {
        if ROOM.get() == 0 { return Err(ENOMEM); }
        ROOM.set(ROOM.get() - 1);
        let phys = NEXT.get();
        NEXT.set(phys + 16384);
        FRAMES.with(|f| f.borrow_mut().insert(phys, Box::new(Frame([0; 16384]))));
        Ok(Page(phys))
    }
    fn phys(&self) -> u64 { self.0 }
    fn into_phys(self) -> u64 { let p = self.0; std::mem::forget(self); p }
    unsafe fn from_phys(phys: u64) -> Page { Page(phys) }
    unsafe fn borrow_phys(phys: &u64) -> Option<u64> { FRAMES.with(|f| f.borrow().contains_key(phys)).then_some(*phys) }
    fn with_pointer_into_page<T>(&self, offset: usize, len: usize,
                                 f: impl FnOnce(*mut u8) -> Result<T>) -> Result<T> {
        assert!(offset + len <= 16384);
        let p = FRAMES.with(|m| m.borrow_mut().get_mut(&self.0).expect("live page").0.as_mut_ptr());
        f(unsafe { p.add(offset) })
    }
}
impl Drop for Page {
    fn drop(&mut self) { assert!(FRAMES.with(|f| f.borrow_mut().remove(&self.0)).is_some(), "double free"); }
}
struct ReservedTables;
impl ReservedTables { fn contains(&self, _: u64) -> bool { false } }
unsafe fn with_table<T>(_: Option<&ReservedTables>, phys: u64, offset: usize, len: usize,
                        f: impl FnOnce(*mut u8) -> Result<T>) -> Result<T> {
    std::mem::ManuallyDrop::new(Page(phys)).with_pointer_into_page(offset, len, f)
}
// A transfer of an unheld charge has no mm or page accounting.
type ARef<T> = Arc<T>;
struct Mm;
type Event = (u64, u64, u64, u64, bool, bool, bool);
thread_local! {
    static EVENTS: std::cell::RefCell<Vec<Event>> = const { std::cell::RefCell::new(Vec::new()) };
}
unsafe fn asahi_trace_memory_refused(bytes: u64, used: u64, kernel: u64, limit: u64,
                                     device: bool, unreclaimable: bool, transfer: bool) {
    EVENTS.with_borrow_mut(|v| v.push((bytes, used, kernel, limit, device, unreclaimable, transfer)));
}
struct Client { committed: AtomicU64, unreclaimable: AtomicU64, resident: AtomicU64 }
impl Client {
    fn new() -> Arc<Self> {
        Arc::new(Self { committed: AtomicU64::new(0), unreclaimable: AtomicU64::new(0), resident: AtomicU64::new(0) })
    }
    fn committed(&self) -> u64 { self.committed.load(Ordering::Relaxed) }
    fn resident(&self) -> u64 { self.resident.load(Ordering::Relaxed) }
}
'''

MODEL = r'''
// What map_node() needs of a VM: no firmware handoff, no invalidation.
struct UatInner { m4_adopted: bool, failed: AtomicBool }
impl UatInner { fn lock_m4_upper(&self, _: bool) -> Result<()> { Ok(()) } }
struct Dev;
impl Dev { fn as_ref(&self) -> &Dev { self } }
type Prot = u64;
struct KernelMappingInner { mapped_size: usize }
mod mm {
    pub struct Node<A, T> { pub start: u64, pub inner: T, pub a: std::marker::PhantomData<A> }
    impl<A, T> Node<A, T> { pub fn start(&self) -> u64 { self.start } }
    impl<A, T> std::ops::Deref for Node<A, T> { type Target = T; fn deref(&self) -> &T { &self.inner } }
}
struct VmInner { page_table: UatPageTable, uat_inner: Arc<UatInner>, is_kernel: bool, dev: Dev }
impl VmInner {
    fn mapping_mutation(&self) {}
    fn finish_failed_map(&mut self, _: u64, _: usize) {}
    fn tlbi_contexts_naming_root(&self, _: u64, _: usize) {}
    /// Stores the leaves; the tables must already exist.
    fn map_node_prepared(&mut self, node: &mm::Node<(), KernelMappingInner>, _: Prot) -> Result {
        let mut stored = 0;
        let range = node.start()..node.start() + node.mapped_size as u64;
        self.page_table.walk(range, SKIP, false, true, |_, ptes| {
            for pte in ptes { pte.store(0x403, Ordering::Relaxed); }
            stored += ptes.len() * UAT_PGSZ;
            Ok(())
        })?;
        assert_eq!(stored, node.mapped_size, "a leaf had no table");
        Ok(())
    }
'''

MAIN = r'''
}
const PG: u64 = UAT_PGSZ as u64;
const LEAF_SPAN: u64 = PG << UAT_LVBIT;
fn vm(ledger: &'static Ledger, client: &Arc<Client>) -> VmInner {
    ROOM.set(usize::MAX);
    let ttb = Page::alloc_page(GFP_KERNEL | __GFP_ZERO).unwrap().into_phys();
    let mut page_table = UatPageTable {
        ttb, ttb_owned: true, retained: false, reserved: None, native_gpu: false, driver_tables: None,
        va_range: 0..1u64 << 42, ias_mask: (1u64 << 42) - 1, oas_mask: (1u64 << 42) - 1,
        clean_poc: false, tables: 0, charge: None,
    };
    page_table.charge_to(Usage::new(ledger, client.clone()));
    VmInner { page_table, uat_inner: Arc::new(UatInner { m4_adopted: false, failed: AtomicBool::new(false) }),
              is_kernel: false, dev: Dev }
}
fn node(start: u64, size: u64) -> mm::Node<(), KernelMappingInner> {
    mm::Node { start, inner: KernelMappingInner { mapped_size: size as usize }, a: std::marker::PhantomData }
}
fn clear(vm: &mut VmInner, range: Range<u64>) {
    vm.page_table.walk(range, SKIP, false, true, |_, ptes| {
        for pte in ptes { pte.store(0, Ordering::Relaxed); }
        Ok(())
    }).unwrap();
}
fn at_limit(name: &str, limits: Limits) {
    let ledger: &'static Ledger = Box::leak(Box::new(Ledger::new()));
    ledger.set_limits(limits);
    let client = Client::new();
    let mut vm = vm(ledger, &client);
    assert_eq!(client.committed(), PG, "{name}: root");
    let (a, b) = (64 * LEAF_SPAN, 65 * LEAF_SPAN);
    // Two leaf tables below one level-1 table, all past the limit.
    assert_eq!(vm.map_node(&node(a, 2 * LEAF_SPAN), 0), Ok(()), "{name}: a driver mapping is refused at the limit");
    assert_eq!((client.committed(), client.resident()), (4 * PG, 4 * PG), "{name}: charged");
    assert_eq!(ledger.user_committed.load(Ordering::Relaxed), 4 * PG);
    assert_eq!(ledger.refused.load(Ordering::Relaxed), 0, "{name}: refusals");
    assert_eq!((vm.page_table.tables, live()), (3, 4));
    // The next mapping needs no table.
    clear(&mut vm, a..b);
    assert_eq!(vm.map_node(&node(a, PG), 0), Ok(()));
    assert_eq!(client.committed(), 4 * PG);
    // Binds stay bounded, also past the limit.
    let free = 70 * LEAF_SPAN;
    assert_eq!(vm.page_table.alloc_pages(free..free + PG), Err(ENOMEM), "{name}: a bind is admitted past the limit");
    assert_eq!(vm.page_table.prepare_map(free..free + PG), Err(ENOMEM), "{name}: a prepared bind is admitted past the limit");
    assert_eq!(ledger.refused.load(Ordering::Relaxed), 2);
    assert_eq!((client.committed(), vm.page_table.tables, live()), (4 * PG, 3, 4));
    clear(&mut vm, a..a + 2 * LEAF_SPAN);
    drop(vm);
    assert_eq!((client.committed(), client.resident(), live()), (0, 0, 0), "{name}: left behind");
    assert_eq!(ledger.user_committed.load(Ordering::Relaxed), 0);
    assert_eq!(ledger.user_resident.load(Ordering::Relaxed), 0);
}
fn below_the_limits() {
    let ledger: &'static Ledger = Box::leak(Box::new(Ledger::new()));
    ledger.set_limits(Limits { device: 100 * PG, client: 50 * PG });
    let client = Client::new();
    let mut vm = vm(ledger, &client);
    vm.map_node(&node(64 * LEAF_SPAN, PG), 0).unwrap();
    assert_eq!(client.committed(), 3 * PG);
    vm.page_table.alloc_pages(65 * LEAF_SPAN..65 * LEAF_SPAN + PG).unwrap();
    assert_eq!(client.committed(), 4 * PG);
    vm.page_table.prepare_map(66 * LEAF_SPAN..66 * LEAF_SPAN + PG).unwrap();
    assert_eq!((client.committed(), client.resident()), (5 * PG, 5 * PG));
    clear(&mut vm, 64 * LEAF_SPAN..67 * LEAF_SPAN);
    drop(vm);
    assert_eq!((client.committed(), live()), (0, 0));
}
fn other_errors() {
    let ledger: &'static Ledger = Box::leak(Box::new(Ledger::new()));
    ledger.set_limits(Limits { device: PG, client: PG });
    let client = Client::new();
    let mut vm = vm(ledger, &client);
    let at = 64 * LEAF_SPAN;
    assert_eq!(vm.map_node(&node(at + 1, PG), 0), Err(EINVAL));
    vm.map_node(&node(at + PG, PG), 0).unwrap();
    let before = (client.committed(), vm.page_table.tables, live());
    assert_eq!(vm.map_node(&node(at, 2 * LEAF_SPAN), 0), Err(EBUSY));
    assert_eq!((client.committed(), vm.page_table.tables, live()), before);
    // The page allocator fails after one more table: that one stays, and only it is charged.
    ROOM.set(1);
    assert_eq!(vm.map_node(&node(at + LEAF_SPAN, 2 * LEAF_SPAN), 0), Err(ENOMEM));
    assert_eq!((client.committed(), vm.page_table.tables, live()), (before.0 + PG, before.1 + 1, before.2 + 1));
    assert_eq!(ledger.refused.load(Ordering::Relaxed), 0);
    ROOM.set(usize::MAX);
    vm.map_node(&node(at + LEAF_SPAN, 2 * LEAF_SPAN), 0).unwrap();
    clear(&mut vm, at..at + 4 * LEAF_SPAN);
    drop(vm);
    assert_eq!((client.committed(), client.resident(), live()), (0, 0, 0));
}
fn refused_comparisons() {
    for (device, kernel) in [(false, 7), (true, 7), (true, 0)] {
        for unreclaimable in [false, true] {
            let ledger = Ledger::new();
            let client = Client::new();
            ledger.kernel_resident.store(kernel, Ordering::Relaxed);
            let limits = if device { Limits { device: 100, client: 0 } }
                         else { Limits { device: 0, client: 100 } };
            if unreclaimable { ledger.set_unreclaimable_limits(limits); }
            else { ledger.set_limits(limits); }
            // The two budgets and the two scopes have different starting balances.
            ledger.reserve(&client, 41, false).unwrap();
            ledger.reserve(&client, 10, true).unwrap();
            ledger.reserve(&Client::new(), 13, false).unwrap();
            let used = if unreclaimable { 41 } else { 51 } + if device { 13 } else { 0 };
            assert_eq!(ledger.reserve(&client, 64, false), Err(ENOMEM));
            let extra = if device { kernel } else { 0 };
            assert_eq!(EVENTS.take(), [(64, used, extra, 100, device, unreclaimable, false)]);
            assert_eq!(ledger.refused.load(Ordering::Relaxed), 1);
            assert_eq!(client.committed(), 51);
            assert_eq!(client.unreclaimable.load(Ordering::Relaxed), 41);
            assert_eq!(ledger.user_committed.load(Ordering::Relaxed), 64);
            assert_eq!(ledger.user_unreclaimable.load(Ordering::Relaxed), 54);
        }
    }
}
fn refused_transfers() {
    for unreclaimable in [false, true] {
        let ledger = Box::leak(Box::new(Ledger::new()));
        let limits = Limits { device: 0, client: 100 };
        if unreclaimable { ledger.set_unreclaimable_limits(limits); }
        else { ledger.set_limits(limits); }
        let from = Client::new();
        let to = Client::new();
        let commit = ledger.commit(&from, 64, false).unwrap();
        let mut charge = Charge {
            kind: Kind::User { commit, mm: None }, bytes: 64,
            held: AtomicU64::new(0), kept: AtomicBool::new(false),
        };
        let other = ledger.commit(&to, 41, false).unwrap();
        assert_eq!(charge.transfer(&to), Err(ENOMEM));
        assert_eq!(EVENTS.take(), [(64, 41, 0, 100, false, unreclaimable, true)]);
        assert_eq!((from.committed(), to.committed()), (64, 41));
        assert_eq!(to.unreclaimable.load(Ordering::Relaxed), 41);
        drop(other);
        charge.transfer(&to).unwrap();
        assert_eq!((from.committed(), to.committed()), (0, 64));
        assert!(EVENTS.take().is_empty());
        assert_eq!(ledger.refused.load(Ordering::Relaxed), 1);
    }
}
fn main() {
    refused_comparisons();
    refused_transfers();
    at_limit("client limit", Limits { device: 0, client: PG });
    at_limit("device limit", Limits { device: PG, client: 0 });
    at_limit("both limits", Limits { device: PG, client: PG });
    below_the_limits();
    other_errors();
    println!("ok: driver mappings are charged and not refused at the limits, binds are refused");
}
'''


def sources(mutation):
    text = {name: (ROOT / name).read_text() for name in ('pgtable.rs', 'memacct.rs', 'mmu.rs')}
    if mutation:
        name, old, new = MUTATIONS[mutation]
        assert text[name].count(old) == 1, f'{mutation}: {text[name].count(old)} matches'
        text[name] = text[name].replace(old, new)
    return text


def source_checks(mmu):
    for signature in ("pub(crate) fn bind_object<'drm>(", 'fn sm_step_map'):
        assert 'prepare_driver_map' not in item(mmu, signature), f'{signature} uses the driver path'


def harness(text):
    pt, acct, mmu = text['pgtable.rs'], text['memacct.rs'], text['mmu.rs']
    consts = '\n'.join(re.search(rf'^(?:pub\(crate\) )?const {name}: [^;]*;', pt, re.M).group(0) for name in (
        'UAT_PGBIT', 'UAT_PGSZ', 'UAT_PGMSK', 'PTE_BIT', 'PTE_SIZE', 'UAT_NPTE', 'UAT_LVBIT', 'UAT_LVSZ',
        'UAT_LVMSK', 'UAT_LEVELS', 'PTE_TYPE_BITS', 'PTE_TYPE_LEAF_TABLE'))
    # A tree without the driver path walks with a bool.
    missing = optional(pt, 'enum Missing {')
    if missing:
        missing = '#[derive(Clone, Copy, PartialEq, Eq)]\n' + missing + '\nconst SKIP: Missing = Missing::Skip;\n'
    else:
        missing = 'const SKIP: bool = false;\n'
    table = item(pt, 'pub(crate) struct UatPageTable {').replace('crate::memacct::', '')
    methods = [item(pt, 'pub(crate) fn charge_to('), item(pt, 'fn with_pages<F>('), item(pt, 'fn walk<F>('),
               item(pt, 'fn walk_inner<F>('), item(pt, 'fn cleans_poc('), item(pt, 'fn free_table('),
               item(pt, 'pub(crate) fn alloc_pages('), item(pt, 'pub(crate) fn prepare_map('),
               item(pt, 'pub(crate) fn ensure_unmapped('), item(pt, 'pub(crate) fn discard_partial_map('),
               optional(pt, 'pub(crate) fn prepare_driver_map('), optional(pt, 'fn prepare_tables(')]
    methods = '\n'.join(methods).replace('crate::memacct::', '').replace('crate::mem::sync()', 'mem::sync()')
    # Compile the admission and rollback paths with only the trace sink replaced.
    ledger = item(acct, 'pub(crate) struct Ledger {') + '\nimpl Ledger {\n' + '\n'.join(
        item(acct, s) for s in ('pub(crate) const fn new() -> Self {', 'pub(crate) fn set_limits(',
                                'fn reserve(&self', 'fn refuse(&self', 'pub(crate) fn set_unreclaimable_limits(',
                                'fn limits(&self)', 'fn unreclaimable_limits(&self)', 'fn commit(',
                                'fn release(&self')) + '\n}\n'
    ledger += '\n'.join(item(acct, s) for s in (
        'pub(crate) struct Limits {', 'fn try_add_within(', 'fn sub(', 'fn try_add_both(', 'struct Refusal {',
        'enum Budget {', 'enum Operation {', 'pub(crate) struct Commit {', 'impl Drop for Commit {',
        'enum Kind {', 'pub(crate) struct Charge {'))
    ledger += '\nimpl Charge {\n' + item(acct, 'pub(crate) fn transfer(') + '\n}\n'
    usage = '\n'.join(item(acct, s) for s in ('pub(crate) struct Usage {', 'impl Usage {', 'impl Drop for Usage {'))
    return '\n'.join([
        PRELUDE, consts, 'type Pte = AtomicU64;', missing, ledger, usage, table,
        'impl UatPageTable {', methods, '}', item(pt, 'impl Drop for UatPageTable {'),
        MODEL, item(mmu, 'fn map_node('), MAIN,
    ])


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--mutation', choices=MUTATIONS)
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    text = sources(args.mutation)
    source_checks(text['mmu.rs'])
    source, binary = args.out / 'driver_map_charge.rs', args.out / 'driver_map_charge'
    source.write_text(harness(text))
    built = subprocess.run(['rustc', '--edition=2021', '-Cdebug-assertions=on', str(source), '-o', str(binary)],
                           capture_output=True, text=True)
    if built.returncode:
        print(built.stderr[-6000:])
        raise SystemExit('BUILD FAILED')
    ran = subprocess.run([str(binary)], capture_output=True, text=True, timeout=60)
    print(ran.stdout, ran.stderr, end='')
    print(json.dumps({'mutation': args.mutation, 'exit': ran.returncode}))
    raise SystemExit(0 if ran.returncode == 0 else 1)


if __name__ == '__main__':
    main()
