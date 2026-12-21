#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Host tests for tracked VM_BIND sparse tiles, built from the driver's own code.

Failure modes guarded against:
- SPARSE_TILE accepted from a GPU that does not offer it, or without SINGLE_PAGE;
  CACHED accepted with a fill; unknown flag bits accepted.
- A GPU that accepts SPARSE_TILE without reporting DRM_ASAHI_FEATURE_SPARSE_TILES,
  or reports it without accepting it.
- A sparse tile whose zeroes are still in the CPU caches when a leaf can name it:
  a GPU that does not snoop reads stale RAM. Release by the last reference, once.
- A read-only fill naming the writable sink, or two VMs sharing a tile.
- A sparse-tile or page-table preflight failure changing user mappings.
"""
import os
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
ASAHI = ROOT / "drivers/gpu/drm/asahi"
HEADER = ROOT / "include/uapi/drm/asahi_drm.h"


def item(file, marker):
    """The brace-balanced item that starts at `marker`."""
    source = (ASAHI / file).read_text()
    start = source.index(marker)
    depth = 0
    for end in range(source.index("{", start), len(source)):
        depth += (source[end] == "{") - (source[end] == "}")
        if not depth:
            return source[start:end + 1]
    raise ValueError(marker)


def uapi(name):
    match = re.search(r"\b%s = \(1U?L\)? << (\d+)" % name, HEADER.read_text())
    return 1 << int(match.group(1))


def rustc(directory, name, source, *args):
    path = Path(directory) / (name + ".rs")
    path.write_text(source)
    subprocess.run([os.environ.get("RUSTC", "rustc"), "--edition=2021",
                    "-C", "overflow-checks=yes", "-D", "warnings", *args, str(path),
                    "--out-dir", str(directory)], check=True)


FLAGS = r"""
#![allow(dead_code, non_upper_case_globals)]
type Result<T = ()> = std::result::Result<T, i32>;
const EINVAL: i32 = 22;
macro_rules! cls_pr_debug { ($($t:tt)*) => {} }
FLAG_VALUES
mod uapi {
    use super::*;
    pub const drm_asahi_bind_flags_DRM_ASAHI_BIND_READ: u32 = READ;
    pub const drm_asahi_bind_flags_DRM_ASAHI_BIND_WRITE: u32 = WRITE;
    pub const drm_asahi_bind_flags_DRM_ASAHI_BIND_SINGLE_PAGE: u32 = SINGLE_PAGE;
    pub const drm_asahi_bind_flags_DRM_ASAHI_BIND_CACHED: u32 = CACHED;
}
const DRM_ASAHI_BIND_SPARSE_TILE: u32 = SPARSE_TILE;
CHECK_MAP_FLAGS

/// The contract, written independently of the code under test.
fn oracle(flags: u32, offered: bool) -> Result {
    use uapi::*;
    let known = drm_asahi_bind_flags_DRM_ASAHI_BIND_READ
        | drm_asahi_bind_flags_DRM_ASAHI_BIND_WRITE
        | drm_asahi_bind_flags_DRM_ASAHI_BIND_SINGLE_PAGE
        | drm_asahi_bind_flags_DRM_ASAHI_BIND_CACHED
        | DRM_ASAHI_BIND_SPARSE_TILE;
    let fill = flags & drm_asahi_bind_flags_DRM_ASAHI_BIND_SINGLE_PAGE != 0;
    let sparse = flags & DRM_ASAHI_BIND_SPARSE_TILE != 0;
    let cached = flags & drm_asahi_bind_flags_DRM_ASAHI_BIND_CACHED != 0;
    if flags & !known != 0 || (sparse && !(offered && fill)) || (cached && fill) {
        Err(EINVAL)
    } else {
        Ok(())
    }
}

#[test]
fn every_flag_word_matches_the_contract() {
    let mut accepted_sparse = 0;
    for flags in (0..=0xffu32).chain([1 << 6, 1 << 31, u32::MAX]) {
        for offered in [false, true] {
            assert_eq!(check_map_flags(flags, offered), oracle(flags, offered), "{flags:#x} {offered}");
            if offered && flags & DRM_ASAHI_BIND_SPARSE_TILE != 0 && check_map_flags(flags, offered).is_ok() {
                accepted_sparse += 1;
            }
        }
    }
    // READ/WRITE (4 combinations, checked later in vm_bind_g17) with SINGLE_PAGE, never CACHED.
    assert_eq!(accepted_sparse, 4);
}

#[test]
fn sparse_tile_needs_the_gpu_to_offer_it() {
    let fill = READ | WRITE | SINGLE_PAGE | SPARSE_TILE;
    assert_eq!(check_map_flags(fill, false), Err(EINVAL));
    assert_eq!(check_map_flags(fill, true), Ok(()));
    assert_eq!(check_map_flags(READ | SINGLE_PAGE | SPARSE_TILE, true), Ok(()));
    // Without SINGLE_PAGE, refused even where offered.
    assert_eq!(check_map_flags(READ | SPARSE_TILE, true), Err(EINVAL));
    // An ordinary fill is unaffected by the GPU's offer.
    assert_eq!(check_map_flags(READ | SINGLE_PAGE, false), Ok(()));
    assert_eq!(check_map_flags(fill | CACHED, true), Err(EINVAL));
}
"""

TILE_KERNEL = r"""
//! A CPU-only stand-in for the kernel crate: pages with a CPU cache view and a RAM view.
#![allow(non_camel_case_types, non_upper_case_globals, dead_code)]
use std::cell::RefCell;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Error(pub i32);
pub const ENOMEM: Error = Error(-12);
pub struct AllocError;
impl From<AllocError> for Error {
    fn from(_: AllocError) -> Self { ENOMEM }
}
pub type Result<T = ()> = core::result::Result<T, Error>;

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Event { Alloc, Map, Clean(usize, usize), Unmap, Barrier, Arc, Free }

pub struct Page { pub phys: u64, pub cache: Vec<u8>, pub ram: Vec<u8>, pub freed: usize }

#[derive(Default)]
pub struct State {
    pub fail_alloc: bool,
    pub fail_arc: bool,
    pub events: Vec<Event>,
    pub pages: Vec<Page>,
    pub cleaned: Vec<(u64, usize)>,
}
thread_local!(pub static STATE: RefCell<State> = RefCell::new(State::default()));
pub fn with<R>(f: impl FnOnce(&mut State) -> R) -> R { STATE.with(|s| f(&mut s.borrow_mut())) }
fn log(e: Event) { with(|s| s.events.push(e)) }

pub mod page { pub const PAGE_SIZE: usize = 4096; }

pub mod prelude {
    pub use super::{Error, Result, ENOMEM};
    #[derive(Clone, Copy)]
    pub struct Flags(pub u32);
    pub const GFP_KERNEL: Flags = Flags(1);
}

pub mod sync {
    pub struct Arc<T>(std::sync::Arc<T>);
    impl<T> Arc<T> {
        pub fn new(value: T, _: super::prelude::Flags) -> Result<Self, super::AllocError> {
            if super::with(|s| s.fail_arc) {
                drop(value);
                return Err(super::AllocError);
            }
            super::log(super::Event::Arc);
            Ok(Arc(std::sync::Arc::new(value)))
        }
    }
    impl<T> Clone for Arc<T> { fn clone(&self) -> Self { Arc(self.0.clone()) } }
    impl<T> core::ops::Deref for Arc<T> { type Target = T; fn deref(&self) -> &T { &self.0 } }
}

pub mod bindings {
    use super::*;
    pub struct page(usize);
    pub const GFP_KERNEL: u32 = 1;
    pub const __GFP_ZERO: u32 = 2;
    fn index(p: *mut page) -> usize { p as usize / 64 - 1 }
    pub unsafe fn alloc_pages(gfp: u32, order: u32) -> *mut page {
        assert_eq!(gfp, GFP_KERNEL | __GFP_ZERO);
        if with(|s| s.fail_alloc) { return core::ptr::null_mut(); }
        log(Event::Alloc);
        let len = super::page::PAGE_SIZE << order;
        with(|s| {
            let phys = 0x8_0000_0000 + 0x10_0000 * s.pages.len() as u64;
            // __GFP_ZERO writes zeroes through the CPU caches; RAM still holds old data.
            s.pages.push(Page { phys, cache: vec![0; len], ram: vec![0xa5; len], freed: 0 });
            (s.pages.len() * 64) as *mut page
        })
    }
    pub unsafe fn page_to_phys(p: *mut page) -> u64 { with(|s| s.pages[index(p)].phys) }
    pub unsafe fn kmap_local_page(p: *mut page) -> *mut core::ffi::c_void {
        log(Event::Map);
        with(|s| s.pages[index(p)].cache.as_mut_ptr().cast())
    }
    pub unsafe fn kunmap_local(_: *const core::ffi::c_void) { log(Event::Unmap) }
    pub unsafe fn __free_pages(p: *mut page, order: u32) {
        assert_eq!(super::page::PAGE_SIZE << order, 16384);
        log(Event::Free);
        with(|s| s.pages[index(p)].freed += 1);
    }
}

/// `clean_poc`: write the cache view of `[ptr, ptr + len)` back to RAM.
pub fn clean(ptr: *const u8, len: usize) {
    with(|s| {
        let page = s.pages.iter_mut().find(|p| {
            let base = p.cache.as_ptr() as usize;
            (base..base + p.cache.len()).contains(&(ptr as usize))
        }).expect("clean outside any allocated page");
        let offset = ptr as usize - page.cache.as_ptr() as usize;
        let end = offset + len;
        page.ram[offset..end].copy_from_slice(&page.cache[offset..end]);
        s.events.push(Event::Clean(offset, len));
    })
}
pub fn barrier() { log(Event::Barrier) }

/// What a non-snooping GPU reads at `phys`: RAM, and only once the clean was completed.
pub fn gpu_read(phys: u64) -> Vec<u8> {
    with(|s| {
        let barrier = s.events.iter().rposition(|e| *e == Event::Barrier);
        let clean = s.events.iter().rposition(|e| matches!(e, Event::Clean(..)));
        let page = s.pages.iter().find(|p| p.phys == phys).unwrap();
        match (clean, barrier) {
            (Some(c), Some(b)) if b > c => page.ram[..16384].to_vec(),
            _ => vec![0xa5; 16384],
        }
    })
}
"""

TILE_TESTS = r"""
mod pgtable {
    pub(crate) const UAT_PGSZ: usize = 16384;
    pub(crate) fn clean_poc(ptr: *const u8, len: usize) { kernel::clean(ptr, len) }
    pub(crate) fn poc_barrier() { kernel::barrier() }
}

mod mmu {
    #[path = "SPARSE_TILE_RS"]
    mod sparse_tile;
    use kernel::{with, Event::*, ENOMEM};
    use sparse_tile::SparseTile;

    fn reset(fail_alloc: bool, fail_arc: bool) {
        with(|s| *s = kernel::State { fail_alloc, fail_arc, ..Default::default() });
    }
    fn events() -> Vec<kernel::Event> { with(|s| s.events.clone()) }

    #[test]
    fn the_gpu_reads_zeroes_from_a_cleaned_tile() {
        reset(false, false);
        let tile = SparseTile::new().ok().unwrap();
        // Without the clean, a non-snooping reader sees what RAM held before.
        assert_ne!(kernel::gpu_read(tile.physical()), vec![0; 16384]);
        tile.clean_poc();
        // The whole UAT page is cleaned and the clean completed when clean_poc() returns.
        assert_eq!(events(), [Alloc, Arc, Map, Clean(0, 16384), Unmap, Barrier]);
        assert_eq!(kernel::gpu_read(tile.physical()), vec![0; 16384]);
    }

    #[test]
    fn page_allocation_failure_owns_nothing() {
        reset(true, false);
        assert_eq!(SparseTile::new().err(), Some(ENOMEM));
        assert_eq!(events(), []);
    }

    #[test]
    fn the_last_reference_frees_the_page_once() {
        reset(false, false);
        let tile = SparseTile::new().ok().unwrap();
        tile.clean_poc();
        let other = tile.clone();
        drop(tile);
        assert_eq!(with(|s| s.pages[0].freed), 0);
        drop(other);
        assert_eq!(with(|s| s.pages[0].freed), 1);
        assert_eq!(events().last(), Some(&Free));
    }
}
"""

BATCH = r"""
#![allow(dead_code)]
//! Production `VmInner::sparse_tile` and the batch preflight of
//! `commit_prepared_user_bind_batch`, around a model of the map callbacks that allocate on
//! demand. Allocation failure is injected at every allocation in turn.
use std::cell::Cell;
use std::collections::{BTreeMap, BTreeSet};

type Result<T = ()> = std::result::Result<T, i32>;
const ENOMEM: i32 = 12;
use std::rc::Rc as Arc;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
struct Prot(u8);
const PROT_GPU_SHARED_RO: Prot = Prot(1);
const PROT_GPU_SHARED_WO: Prot = Prot(2);
const PROT_GPU_SHARED_RW: Prot = Prot(3);

thread_local! {
    /// Allocations left before the next one fails, and the identity of the next tile.
    static BUDGET: Cell<usize> = Cell::new(usize::MAX);
    static NEXT: Cell<usize> = Cell::new(1);
}
fn allocate() -> Result {
    BUDGET.with(|b| match b.get() {
        0 => Err(ENOMEM),
        n => { b.set(n.saturating_sub(1)); Ok(()) }
    })
}

mod sparse_tile {
    use super::*;
    #[derive(Debug)]
    pub struct SparseTile(pub usize);
    impl SparseTile {
        pub fn new() -> Result<Arc<Self>> {
            allocate()?;
            Ok(Arc::new(SparseTile(NEXT.with(|n| { n.set(n.get() + 1); n.get() }))))
        }
        pub fn clean_poc(&self) {}
    }
}

const LEAF_SPAN: u64 = 2048 * 16384;

#[derive(Default, Clone, PartialEq, Eq, Debug)]
struct Tables(BTreeSet<u64>);
impl Tables {
    fn alloc_pages(&mut self, range: std::ops::Range<u64>) -> Result {
        for table in range.start / LEAF_SPAN..=(range.end - 1) / LEAF_SPAN {
            if !self.0.contains(&table) {
                allocate()?;
                self.0.insert(table);
            }
        }
        Ok(())
    }
}

#[derive(Default)]
struct VmInner {
    sparse_tiles: [Option<Arc<sparse_tile::SparseTile>>; 2],
    page_table: Tables,
    /// Page index -> what its leaf names: a tile identity, or 0 for a GEM page.
    leaves: BTreeMap<u64, usize>,
}
impl VmInner {
    SPARSE_TILE_FN

    /// The map callback: a sparse fill takes its tile, then every map writes its leaves.
    fn map(&mut self, map: &Map) -> Result {
        let tile = if map.sparse_tile { self.sparse_tile(map.prot)?.0 } else { 0 };
        self.page_table.alloc_pages(map.addr..map.addr + map.size)?;
        for page in map.addr / 16384..(map.addr + map.size) / 16384 {
            self.leaves.insert(page, tile);
        }
        Ok(())
    }
    fn state(&self) -> BTreeMap<u64, usize> { self.leaves.clone() }
}

struct Map { addr: u64, size: u64, prot: Prot, sparse_tile: bool }
enum PreparedUserBindOp { Map(Map), Unmap(u64, u64) }
struct Batch { ops: Vec<PreparedUserBindOp> }
struct Gpuvm(VmInner);
impl Gpuvm { fn data(&mut self) -> &mut VmInner { &mut self.0 } }
struct Inner { unique_gpuvm: Gpuvm }

fn apply(inner: &mut Inner, batch: &mut Batch) -> Result {
    for op in batch.ops.iter_mut() {
        let vm = inner.unique_gpuvm.data();
        match op {
            PreparedUserBindOp::Map(map) => vm.map(map)?,
            PreparedUserBindOp::Unmap(addr, size) => {
                for page in *addr / 16384..(*addr + *size) / 16384 {
                    vm.leaves.remove(&page);
                }
            }
        }
    }
    Ok(())
}

/// The production commit order: preflight, then the operations.
fn commit(inner: &mut Inner, batch: &mut Batch) -> Result {
    (|| {
        PREFLIGHT
        apply(inner, batch)
    })()
}

/// The same without the preflight, as before it existed.
fn commit_unprepared(inner: &mut Inner, batch: &mut Batch) -> Result {
    apply(inner, batch)
}

const RO: u64 = 1 << 36;
/// Residency updates as Borealis sends them: each RW fill followed by its RO shadow, mixed
/// with ordinary binds and unbinds, over several leaf tables.
fn batch() -> Batch {
    let mut ops = Vec::new();
    for i in 0..3u64 {
        let addr = 0x1_0000_0000 + i * 3 * LEAF_SPAN;
        let size = LEAF_SPAN + 16384;
        ops.push(PreparedUserBindOp::Map(Map { addr, size, prot: PROT_GPU_SHARED_RW, sparse_tile: true }));
        ops.push(PreparedUserBindOp::Map(Map { addr: addr + RO, size, prot: PROT_GPU_SHARED_RO, sparse_tile: true }));
    }
    ops.push(PreparedUserBindOp::Map(Map { addr: 0x2_0000_0000, size: 16384, prot: PROT_GPU_SHARED_RW, sparse_tile: false }));
    ops.push(PreparedUserBindOp::Unmap(0x1_0000_0000, 16384));
    Batch { ops }
}

fn run(commit: fn(&mut Inner, &mut Batch) -> Result, budget: usize) -> (Result, BTreeMap<u64, usize>) {
    let mut inner = Inner { unique_gpuvm: Gpuvm(VmInner::default()) };
    BUDGET.with(|b| b.set(budget));
    NEXT.with(|n| n.set(1));
    let result = commit(&mut inner, &mut batch());
    BUDGET.with(|b| b.set(usize::MAX));
    (result, inner.unique_gpuvm.0.state())
}

#[test]
fn a_preflight_allocation_failure_preserves_user_mappings() {
    let (ok, full) = run(commit, usize::MAX);
    assert_eq!(ok, Ok(()));
    let mut failures = 0;
    for budget in 0..64 {
        match run(commit, budget) {
            (Ok(()), state) => assert_eq!(state, full),
            (Err(e), state) => {
                assert_eq!(e, ENOMEM);
                assert!(state.is_empty(), "budget {budget}: {} leaves committed", state.len());
                failures += 1;
            }
        }
    }
    // Two tiles and every leaf table of the batch: each allocation was a failure point.
    assert!(failures >= 2 + 7, "{failures}");
}

#[test]
fn without_the_preflight_a_failure_commits_a_prefix() {
    // The model reaches the pre-existing behaviour, so the test above has teeth.
    let partial = (0..64).any(|budget| {
        let (result, state) = run(commit_unprepared, budget);
        result.is_err() && !state.is_empty()
    });
    assert!(partial);
}

#[test]
fn read_only_fills_never_name_the_writable_sink() {
    let mut a = VmInner::default();
    let mut b = VmInner::default();
    let ro = a.sparse_tile(PROT_GPU_SHARED_RO).unwrap().0;
    let rw = a.sparse_tile(PROT_GPU_SHARED_RW).unwrap().0;
    assert_ne!(ro, rw);
    // Every writable protection shares the sink; a tile is allocated once per VM and kind.
    assert_eq!(a.sparse_tile(PROT_GPU_SHARED_WO).unwrap().0, rw);
    assert_eq!(a.sparse_tile(PROT_GPU_SHARED_RO).unwrap().0, ro);
    // Another VM gets tiles of its own.
    let other = [b.sparse_tile(PROT_GPU_SHARED_RO).unwrap().0, b.sparse_tile(PROT_GPU_SHARED_RW).unwrap().0];
    assert!(!other.contains(&ro) && !other.contains(&rw));
    // A failed allocation records nothing and is retried on next use.
    let mut c = VmInner::default();
    BUDGET.with(|budget| budget.set(0));
    assert_eq!(c.sparse_tile(PROT_GPU_SHARED_RO).map(|t| t.0), Err(ENOMEM));
    BUDGET.with(|budget| budget.set(usize::MAX));
    assert!(c.sparse_tiles[0].is_none());
    assert!(c.sparse_tile(PROT_GPU_SHARED_RO).is_ok());

    // After a committed pair, RO shadow leaves name the zero tile and RW leaves the sink.
    let mut inner = Inner { unique_gpuvm: Gpuvm(VmInner::default()) };
    assert_eq!(commit(&mut inner, &mut batch()), Ok(()));
    let vm = &inner.unique_gpuvm.0;
    let (zero, sink) = (vm.sparse_tiles[0].as_ref().unwrap().0, vm.sparse_tiles[1].as_ref().unwrap().0);
    for (&page, &tile) in &vm.leaves {
        if page * 16384 >= RO {
            assert_eq!(tile, zero);
        } else if page * 16384 < 0x2_0000_0000 {
            assert_eq!(tile, sink);
        }
    }
}
"""


def preflight():
    """The preflight loop of `commit_prepared_user_bind_batch`."""
    commit = item("mmu/bind.rs", "pub(crate) fn commit_prepared_user_bind_batch(")
    body = commit[commit.index("let batch_result = (|| {"):]
    start = body.index("for op in batch.ops.iter() {")
    depth = 0
    for end in range(body.index("{", start), len(body)):
        depth += (body[end] == "{") - (body[end] == "}")
        if not depth:
            loop = body[start:end + 1]
            break
    # It must run before the first operation commits.
    assert body.index(loop) < body.index("for op in batch.ops.iter_mut()") < body.index("sm_map")
    return loop


def check_backends():
    """Acceptance (`Gpu::sparse_tiles`) and advertisement agree on every backend."""
    overrides = {}
    for path in sorted(ASAHI.rglob("*.rs")):
        for match in re.finditer(r"fn sparse_tiles\(&self\) -> bool \{\s*(.*?)\s*\}", path.read_text()):
            overrides[str(path.relative_to(ASAHI))] = match.group(1)
    assert overrides == {
        "gpu.rs": "false",
        "g16/mod.rs": "true",
        "g17/mod.rs": "true",
        "g18/drm.rs": "true",
    }, overrides
    file_rs = (ASAHI / "file.rs").read_text()
    assert "Self::vm_bind_g17(data, file, reg_data.gpu.sparse_tiles())" in file_rs
    assert "Self::check_map_flags(op.flags, sparse_tiles)?;" in file_rs
    # Only the backends that accept the flag report the bit, and each reports it
    # unconditionally (g16/g17/g18-sparse-tiles-tests.py check each backend).
    reporters = set()
    for path in sorted(ASAHI.rglob("*.rs")):
        code = re.sub(r"//.*", "", path.read_text())
        if re.search(r"\|\s*crate::file::DRM_ASAHI_FEATURE_SPARSE_TILES", code):
            reporters.add(str(path.relative_to(ASAHI)))
    assert reporters == {"g16/params.rs", "g17/mod.rs", "g18/drm.rs"}, reporters
    # Every tile is cleaned before it is stored, and so before any leaf can name it.
    tile_fn = item("mmu.rs", "fn sparse_tile(&mut self, prot: Prot)")
    order = [tile_fn.index(x) for x in
             ("SparseTile::new()?", "tile.clean_poc();", "self.sparse_tiles[kind] = Some")]
    assert order == sorted(order), order
    users = [str(p.relative_to(ASAHI)) for p in sorted(ASAHI.rglob("*.rs"))
             for _ in range(p.read_text().count("SparseTile::new()"))]
    assert users == ["mmu.rs"], users
    # G15 advertisement is staged separately. This profile must keep bit 19 clear.
    wire = (ASAHI / "g15/wire.rs").read_text()
    shared = wire.split("pub(crate) const SHARED_FEATURE_FLAGS", 1)[1].split(";", 1)[0]
    assert "DRM_ASAHI_FEATURE_SPARSE_TILES" not in shared
    assert uapi("DRM_ASAHI_FEATURE_SPARSE_TILES") == 1 << 19


def main():
    check_backends()
    flags = {name: uapi("DRM_ASAHI_BIND_" + name)
             for name in ["READ", "WRITE", "SINGLE_PAGE", "CACHED", "SPARSE_TILE"]}
    source = FLAGS.replace("CHECK_MAP_FLAGS", item("file.rs", "fn check_map_flags("))
    source = source.replace("FLAG_VALUES", "".join("const %s: u32 = %#x;\n" % kv
                                                    for kv in flags.items()))
    batch = BATCH.replace("SPARSE_TILE_FN", item("mmu.rs", "fn sparse_tile(&mut self, prot: Prot)"))
    batch = batch.replace("PREFLIGHT", preflight())
    with tempfile.TemporaryDirectory(prefix="asahi-sparse-tile-") as directory:
        rustc(directory, "flags", source, "--test")
        rustc(directory, "kernel", TILE_KERNEL, "--crate-type=rlib", "--crate-name=kernel")
        tests = TILE_TESTS.replace("SPARSE_TILE_RS", str(ASAHI / "mmu/sparse_tile.rs"))
        rustc(directory, "tile", tests, "--test", "--extern",
              "kernel=%s" % (Path(directory) / "libkernel.rlib"))
        rustc(directory, "batch", batch, "--test")
        for name in ["flags", "tile", "batch"]:
            subprocess.run([str(Path(directory) / name)], check=True)


if __name__ == "__main__":
    main()
