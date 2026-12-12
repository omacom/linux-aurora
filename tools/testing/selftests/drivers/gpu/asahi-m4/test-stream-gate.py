#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Compile the production M4 Rust stream gate against a mapped mock VM."""
from common import kernel_root, output_dir, rustc, frozen_bindings

import hashlib
import json
import os
import pathlib
import shlex
import subprocess
import tempfile

ROOT = kernel_root()
SOURCE = ROOT / 'drivers/gpu/drm/asahi/g16/gate.rs'
MMU_SOURCE = ROOT / 'drivers/gpu/drm/asahi/mmu.rs'
OUT = output_dir()

def extract_fn(text, marker):
    start = text.index(marker)
    line_start = text.rfind('\n', 0, start) + 1
    at = text.index('{', start)
    depth = 1
    end = at + 1
    while depth:
        depth += (text[end] == '{') - (text[end] == '}')
        end += 1
    return text[line_start:end]

pgtable = (MMU_SOURCE.parent / 'pgtable.rs').read_text()
mmu = MMU_SOURCE.read_text()
MMU_BATCH_FN = extract_fn(mmu, 'fn read_user_u32_batch_locked(')
MMU_SINGLE_FN = extract_fn(mmu, 'fn read_user_locked(')
READ_ONCE_FN = extract_fn(
    (MMU_SOURCE.parent / 'user_pages.c').read_text(), 'void asahi_copy_gpu_read_once('
)
SCOPE_GUARD = (ROOT / 'rust/kernel/types.rs').read_text()
SCOPE_GUARD = SCOPE_GUARD[SCOPE_GUARD.index('pub struct ScopeGuard'):
                          SCOPE_GUARD.index('/// Stores an opaque value')]
harness = r'''
#![allow(dead_code, unused_variables)]
extern crate core;
macro_rules! pr_warn { ($($x:tt)*) => {{}} }
#[macro_export]
macro_rules! mock_current { () => { crate::kernel::task::CurrentTask }; }
extern crate self as kernel;
pub use crate::mock_current as current;
pub mod task {
    use std::cell::Cell;
    std::thread_local! {
        static PENDING: Cell<bool> = const { Cell::new(false) };
        static SCHEDULED: Cell<usize> = const { Cell::new(0) };
    }
    pub struct CurrentTask;
    impl CurrentTask { pub fn signal_pending(&self) -> bool { PENDING.with(Cell::get) } }
    pub fn pending(value: bool) { PENDING.with(|p| p.set(value)); }
    pub fn might_sleep() { SCHEDULED.with(|p| p.set(p.get() + 1)); }
    pub fn scheduled() -> usize { SCHEDULED.with(Cell::get) }
}
pub mod prelude {
    pub type Error = i32;
    pub type Result<T = ()> = core::result::Result<T, Error>;
    pub const EINVAL: Error = -22;
    pub const EFAULT: Error = -14;
    pub const EACCES: Error = -13;
    pub const ERESTARTSYS: Error = -512;
}
mod mmu {
    use crate::kernel::prelude::*;
    pub const UAT_PGSZ: usize = 0x4000;
    pub const UAT_PGMSK: usize = UAT_PGSZ - 1;
    pub struct Region { pub base: u64, pub bytes: Vec<u8>, pub readable: bool }
    #[derive(Default)]
    pub struct Vm {
        pub regions: Vec<Region>,
        pub epoch: std::cell::Cell<Option<u64>>,
        pub lock_calls: std::cell::Cell<usize>,
        pub read_calls: std::cell::Cell<usize>,
        pub batch_read_calls: std::cell::Cell<usize>,
        pub poc_barriers: std::cell::Cell<usize>,
        pub poc_flushed_lines: std::cell::Cell<usize>,
        pub last_read_len: std::cell::Cell<usize>,
    }
    pub struct VmReadGuard<'a>(&'a Vm);
    impl VmReadGuard<'_> {
        pub fn epoch(&self) -> Option<u64> {
            self.0.epoch.get()
        }
        pub fn covers_range(&mut self, address: u64, size: u64, _read: bool, _write: bool) -> bool {
            address
                .checked_add(size)
                .is_some_and(|end| self.0.contains(address, end))
        }
        pub fn read_user(&mut self, va: u64, out: &mut [u8]) -> Result {
            self.0.read_user(va, out)
        }
        pub fn read_user_u32_batch(&mut self, vas: &[u64], out: &mut [u32]) -> Result {
            self.0.read_user_u32_batch(vas, out)
        }
    }
    impl Vm {
        pub fn region(&mut self, base: u64, bytes: Vec<u8>) {
            self.regions.push(Region { base, bytes, readable: true });
        }
        pub fn contains(&self, va: u64, end: u64) -> bool {
            self.regions.iter().any(|r| r.readable && va >= r.base
                && end >= va && end <= r.base + r.bytes.len() as u64)
        }
        pub fn read_lock(&self) -> Result<VmReadGuard<'_>> {
            self.lock_calls.set(self.lock_calls.get() + 1);
            Ok(VmReadGuard(self))
        }
        pub fn read_user(&self, va: u64, out: &mut [u8]) -> Result {
            self.read_calls.set(self.read_calls.get() + 1);
            self.last_read_len.set(out.len());
            self.poc_barriers.set(self.poc_barriers.get() + 1);
            let end = va.checked_add(out.len() as u64).ok_or(EFAULT)?;
            for r in &self.regions {
                if r.readable && va >= r.base && end <= r.base + r.bytes.len() as u64 {
                    let at = (va - r.base) as usize;
                    out.copy_from_slice(&r.bytes[at..at + out.len()]);
                    return Ok(());
                }
            }
            Err(EFAULT)
        }
        pub fn read_user_u32_batch(&self, vas: &[u64], out: &mut [u32]) -> Result {
            if vas.len() != out.len() {
                return Err(EINVAL);
            }
            if vas.is_empty() {
                return Ok(());
            }
            self.batch_read_calls.set(self.batch_read_calls.get() + 1);
            self.last_read_len.set(4);
            // Mirror production 64-byte cache-line dedup and single PoC barrier per 64-entry chunk.
            let line_mask = 63u64;
            for (va_chunk, out_chunk) in vas.chunks(64).zip(out.chunks_mut(64)) {
                let mut seen: Vec<u64> = Vec::with_capacity(va_chunk.len());
                let mut need_barrier = false;
                for &va in va_chunk {
                    let end = va.checked_add(4).ok_or(EFAULT)?;
                    if !self.contains(va, end) {
                        return Err(EFAULT);
                    }
                    let line0 = va & !line_mask;
                    let line1 = (va + 3) & !line_mask;
                    let already = line0 == line1
                        && seen.iter().any(|&p| {
                            (p & !line_mask) == line0 || ((p + 3) & !line_mask) == line0
                        });
                    if !already {
                        let lines = if line0 == line1 { 1 } else { 2 };
                        self.poc_flushed_lines.set(self.poc_flushed_lines.get() + lines);
                        need_barrier = true;
                    }
                    seen.push(va);
                }
                if need_barrier {
                    self.poc_barriers.set(self.poc_barriers.get() + 1);
                }
                for (i, &va) in va_chunk.iter().enumerate() {
                    let end = va + 4;
                    let mut raw = [0u8; 4];
                    let mut found = false;
                    for r in &self.regions {
                        if r.readable && va >= r.base && end <= r.base + r.bytes.len() as u64 {
                            let at = (va - r.base) as usize;
                            raw.copy_from_slice(&r.bytes[at..at + 4]);
                            found = true;
                            break;
                        }
                    }
                    if !found {
                        return Err(EFAULT);
                    }
                    out_chunk[i] = u32::from_le_bytes(raw);
                }
            }
            Ok(())
        }
    }
}
mod g16 {
    pub mod params { pub fn stream_gate() -> bool { true } }
    pub mod command {
        use crate::{mmu, kernel::prelude::*};
        use std::cell::Cell;
        pub const USC_WINDOW: u64 = 1 << 32;
        #[derive(Default)]
        pub struct SpanProof {
            epoch: Option<u64>,
            ranges: Vec<(u64, u64, u8)>,
        }
        impl SpanProof {
            pub fn new() -> Self { Self::default() }
            pub fn covers_aligned(&self, epoch: Option<u64>, first: u64, size: u64, access: u8) -> bool {
                self.epoch.is_some()
                    && self.epoch == epoch
                    && self.ranges.iter().any(|&(s, l, a)| {
                        (a & access) == access && first >= s && first + size <= s + l
                    })
            }
            pub fn record_one(&mut self, epoch: Option<u64>, first: u64, size: u64, access: u8) {
                if epoch.is_none() {
                    self.invalidate();
                    return;
                }
                if self.epoch != epoch {
                    self.epoch = epoch;
                    self.ranges.clear();
                }
                self.ranges.push((first, size, access));
            }
            pub fn invalidate(&mut self) {
                self.epoch = None;
                self.ranges.clear();
            }
        }
        std::thread_local! {
            static COVER_CALLS: Cell<usize> = const { Cell::new(0) };
        }
        pub fn reset_cover_calls() { COVER_CALLS.with(|c| c.set(0)); }
        pub fn cover_calls() -> usize { COVER_CALLS.with(Cell::get) }
        pub fn cover_locked(
            guard: &mut mmu::VmReadGuard<'_>,
            epoch: Option<u64>,
            mut proof: Option<&mut SpanProof>,
            start: u64,
            end: u64,
            read: bool,
            write: bool,
        ) -> Result {
            if end <= start || start < 0x4000 || end > (1u64 << 42) - 0x8000 {
                return Err(EINVAL);
            }
            let first = start & !(mmu::UAT_PGMSK as u64);
            let last = (end + mmu::UAT_PGMSK as u64) & !(mmu::UAT_PGMSK as u64);
            let size = last - first;
            let access = u8::from(read) | (u8::from(write) << 1);
            if start < 0x7100000000 && end > 0x7000000000
                || start < 0x1000010000 && end > 0x1000000000 {
                return Err(EACCES);
            }
            if proof.as_deref().is_some_and(|p| p.covers_aligned(epoch, first, size, access)) {
                return Ok(());
            }
            COVER_CALLS.with(|c| c.set(c.get() + 1));
            if guard.covers_range(start, end - start, read, write) {
                if let Some(p) = proof.as_deref_mut() {
                    p.record_one(epoch, first, size, access);
                }
                Ok(())
            } else {
                if let Some(p) = proof.as_deref_mut() {
                    p.invalidate();
                }
                Err(EFAULT)
            }
        }
    }
    #[path = "PRODUCTION_SOURCE"] pub mod gate;
}
const BASE: u64 = 0x200000000;
const USC: u64 = 0x2000000000;
fn bytes(words: &[u32]) -> Vec<u8> {
    words.iter().flat_map(|w| w.to_le_bytes()).collect()
}
fn launch(mode: u32, program: u64, indirect: u64) -> Vec<u32> {
    let mut w = vec![0x00080000 | (mode << 27), ((program >> 38) as u32) << 22,
        (program >> 6) as u32, 0x40000000 | ((program >> 40) & 0xff) as u32];
    if mode == 0 { w.extend([1, 2, 3, 4, 5, 6]); }
    else {
        w.extend([(indirect >> 32) as u32, indirect as u32]);
        if mode == 1 { w.extend([4, 5, 6]); }
    }
    w
}
fn vm_for(words: &[u32]) -> mmu::Vm {
    let mut vm = mmu::Vm::default();
    let mut stream = bytes(words); stream.resize((stream.len() + 0x3fff).max(0x4000) & !0x3fff, 0);
    vm.region(BASE, stream); vm.region(USC, vec![0; 0x4000]);
    vm.region(0x400000000, vec![0; 0x4000]); vm
}
fn cdm(vm: &mmu::Vm, usc: u64, base: u64, end: u64) -> kernel::prelude::Result {
    let mut guard = None;
    let mut epoch = None;
    g16::gate::cdm_locked(vm, &mut guard, &mut epoch, usc, base, end, None)
}
fn run(words: &[u32]) -> bool {
    cdm(&vm_for(words), USC, BASE, BASE + words.len() as u64 * 4).is_ok()
}
#[test]
fn direct_modes_and_program_split() {
    for program in [USC, USC + 64, USC + 0x3fc0] {
        let mut words = launch(0, program, 0); words.push(0x40000000);
        assert!(run(&words));
    }
    // Cross word1/word2's 38-bit split with a separate USC window.
    for usc in [0x3f00000000u64, 0x4000000000, 0x8100000000, 0x30000000000] {
        let mut words = launch(0, usc + 0x80, 0); words.push(0x40000000);
        let mut vm = vm_for(&words); vm.region(usc, vec![0; 0x4000]);
        assert!(cdm(&vm, usc, BASE, BASE + words.len() as u64 * 4).is_ok());
    }
}
#[test]
fn indirect_modes() {
    for mode in [1, 2] {
        let mut words = launch(mode, USC + 0x80, 0x400000000);
        words.push(0x40000000); assert!(run(&words));
        words[5] |= 1; assert!(!run(&words));
    }
    let mut words = launch(2, USC, 0x400003ff0); words.push(0x40000000);
    assert!(!run(&words)); // Whole six-word grid must fit, not only its first12 bytes.
}
#[test]
fn barriers_padding_and_links() {
    for barrier in [0x60000160, 0x60001560, 0x600201fe, 0x600215fe,
        0x60200160, 0x7fe01560] {
        assert!(run(&[barrier, 0x40000000]));
    }
    assert!(run(&[0xa0000000, 0xa0000007, 0x40000000]));
    let target = 0x600000000u64;
    let words = [0x20000000 | (target >> 32) as u32, target as u32];
    let mut vm = vm_for(&words);
    let mut linked = bytes(&[0x60000160, 0x40000000]); linked.resize(0x4000, 0);
    vm.region(target, linked);
    assert!(cdm(&vm, USC, BASE, BASE + 8).is_ok());
    assert!(!run(&[0x30000006, 0])); // Call/return form is not qualified.
}
#[test]
fn truncation_and_unknown_records_fail_closed() {
    for mode in [0, 1, 2] {
        let words = launch(mode, USC, 0x400000000);
        for count in 1..words.len() {
            assert!(!run(&words[..count]), "mode{mode} count{count}");
        }
        assert!(!run(&words)); // No terminate before the declared root end.
    }
    for word in [0x60000502, 0x60024102, 0xa0000008, 0x80000000,
        0xc0000000, 0xe0000000, 0x18080000] {
        assert!(!run(&[word, 0x40000000]), "{word:08x}");
    }
    assert!(!run(&[0x20000000]));
    assert!(!run(&[]));
}
#[test]
fn programs_permissions_and_sizes() {
    let mut words = launch(0, USC - 64, 0); words.push(0x40000000);
    assert!(!run(&words));
    let mut words = launch(0, USC + (1 << 32), 0); words.push(0x40000000);
    assert!(!run(&words));
    let mut words = launch(0, USC, 0); words[7] = 0x800; words.push(0x40000000);
    assert!(!run(&words));
    let mut words = launch(0, USC, 0); words.push(0x40000000);
    let mut vm = vm_for(&words); vm.regions[1].readable = false;
    assert!(cdm(&vm, USC, BASE, BASE + 44).is_err());
    let target = 0x7000000000u64;
    let words = [0x20000000 | (target >> 32) as u32, target as u32];
    let mut vm = vm_for(&words); vm.region(target, vec![0; 0x4000]);
    assert!(cdm(&vm, USC, BASE, BASE + 8).is_err());
}
#[test]
fn cycles_are_rejected() {
    let a = BASE; let b = BASE + 0x100;
    let words = [0x20000000 | (b >> 32) as u32, b as u32];
    let mut vm = vm_for(&words);
    vm.regions[0].bytes[0x100..0x108].copy_from_slice(&bytes(&[0x20000000 | (a >> 32) as u32, a as u32]));
    assert!(cdm(&vm, USC, BASE, BASE + 8).is_err());
    assert!(!run(&[0x20000000 | (a >> 32) as u32, a as u32]));
    // A loop beyond the old record budget must also be detected.
    let mut words = vec![0x60000160; 20000];
    words.extend([0x20000000 | (a >> 32) as u32, a as u32]);
    assert!(!run(&words));
}
#[test]
fn long_streams_are_fully_checked() {
    let mut words = Vec::new();
    for _ in 0..20000 { words.extend(launch(0, USC, 0)); }
    words.push(0x40000000);
    let scheduled = kernel::task::scheduled();
    assert!(run(&words));
    assert!(kernel::task::scheduled() > scheduled + 1);
    words.pop();
    assert!(!run(&words)); // Full walk still requires a terminator.
    words.push(0xe0000000); words.push(0x40000000);
    assert!(!run(&words)); // A bad suffix after 20k launches is not admitted.
    for count in [8191, 8192, 8193, 32768] {
        let mut words = vec![0x60000160; count]; words.push(0x40000000);
        assert!(run(&words));
    }
}
#[test]
fn long_link_chains_and_cycles() {
    let first = 0x600000000u64;
    let root = [0x20000000 | (first >> 32) as u32, first as u32];
    let mut vm = vm_for(&root);
    for index in 0..128u64 {
        let address = first + index * 0x10000;
        let target = address + 0x10000;
        let words = if index == 127 { vec![0x40000000] }
                    else { vec![0x60000160, 0x20000000 | (target >> 32) as u32, target as u32] };
        let mut data = bytes(&words); data.resize(0x4000, 0);
        vm.region(address, data);
    }
    assert!(cdm(&vm, USC, BASE, BASE + 8).is_ok());
    let tail = vm.regions.last_mut().unwrap();
    tail.bytes[..8].copy_from_slice(&bytes(&root));
    assert!(cdm(&vm, USC, BASE, BASE + 8).is_err());
}
#[test]
fn cached_window_reuses_page_coverage_without_rechecking_every_record() {
    let mut words = Vec::new();
    for _ in 0..5 {
        words.extend(launch(0, USC, 0));
    }
    words.push(0x40000000);
    // 5 launches * 40B + 4B terminate = 204 bytes, all within one 256-byte window.
    g16::command::reset_cover_calls();
    assert!(run(&words));
    // Expect 1 cover() call for the 256B stream window + 1 for the cached USC program page.
    assert_eq!(g16::command::cover_calls(), 2);
}
#[test]
fn pending_signal_interrupts_walk() {
    let words = [0x60000160, 0x40000000];
    let vm = vm_for(&words);
    kernel::task::pending(true);
    let result = cdm(&vm, USC, BASE, BASE + 8);
    kernel::task::pending(false);
    assert_eq!(result, Err(kernel::prelude::ERESTARTSYS));
    assert!(cdm(&vm, USC, BASE, BASE + 8).is_ok());
}
fn vdm_check(vm: &mmu::Vm, vas: &[u64]) -> kernel::prelude::Result {
    let mut guard = vm.read_lock()?;
    g16::gate::vdm_batch_locked(&mut guard, vas)
}
#[test]
fn vdm_m4_root_barrier() {
    for word in [0x21000960, 0x21000968] {
        assert!(vdm_check(&vm_for(&[word]), &[BASE]).is_ok());
    }
    for word in [0, 0x21000964, 0x40000000] {
        assert!(vdm_check(&vm_for(&[word]), &[BASE]).is_err());
    }
}
#[test]
fn vdm_batch_shares_lock_coalesces_poc_and_rejects_bad_root() {
    let mut vm = mmu::Vm::default();
    let mut page0 = vec![0u8; 0x4000];
    let mut page1 = vec![0u8; 0x4000];
    let root = 0x21000960u32.to_le_bytes();
    for off in [0usize, 0x20, 0x40, 0x80, 0x400, 0x800, 0x3ffc] {
        page0[off..off + 4].copy_from_slice(&root);
    }
    page1[0x10..0x14].copy_from_slice(&root);
    vm.region(BASE, page0);
    vm.region(BASE + 0x4000, page1);

    // Empty batch performs no reads or PoC barriers.
    assert!(vdm_check(&vm, &[]).is_ok());
    assert_eq!(vm.batch_read_calls.get(), 0);
    assert_eq!(vm.poc_barriers.get(), 0);

    // Four VDM roots share one lock, one batch read, one PoC barrier, and deduplicate
    // roots in the same 64-byte cache line (BASE and BASE + 0x20 share line 0).
    vm.lock_calls.set(0);
    assert!(vdm_check(&vm, &[BASE, BASE + 0x20, BASE + 0x40, BASE + 0x80]).is_ok());
    assert_eq!(vm.lock_calls.get(), 1);
    assert_eq!(vm.batch_read_calls.get(), 1);
    assert_eq!(vm.poc_barriers.get(), 1);
    assert_eq!(vm.poc_flushed_lines.get(), 3);

    // A bad root inside the batch is still rejected.
    vm.regions[0].bytes[0x80..0x84].copy_from_slice(&0xdeadbeefu32.to_le_bytes());
    assert_eq!(
        vdm_check(&vm, &[BASE, BASE + 0x20, BASE + 0x80]),
        Err(kernel::prelude::EINVAL)
    );
    vm.regions[0].bytes[0x80..0x84].copy_from_slice(&root);

    // Streams >256 B apart, cross-page, and end-of-page share one lock and one PoC barrier,
    // flushing only 1 line per distinct 4-byte root and never over-reading past UAT_PGSZ.
    vm.lock_calls.set(0);
    vm.batch_read_calls.set(0);
    vm.poc_barriers.set(0);
    vm.poc_flushed_lines.set(0);
    assert!(vdm_check(&vm, &[BASE, BASE + 0x400, BASE + 0x800, BASE + 0x3ffc, BASE + 0x4010]).is_ok());
    assert_eq!(vm.lock_calls.get(), 1);
    assert_eq!(vm.batch_read_calls.get(), 1);
    assert_eq!(vm.poc_barriers.get(), 1);
    assert_eq!(vm.poc_flushed_lines.get(), 5);

    // Page-crossing unaligned or wrapping VAs are rejected before reading.
    assert_eq!(vdm_check(&vm, &[BASE + 0x3ffd]), Err(kernel::prelude::EINVAL));
    assert_eq!(vdm_check(&vm, &[BASE + 0x3ffe]), Err(kernel::prelude::EINVAL));
    assert_eq!(vdm_check(&vm, &[u64::MAX - 2]), Err(kernel::prelude::EINVAL));

    // Unmapped VA fails with EFAULT.
    assert_eq!(vdm_check(&vm, &[BASE, BASE + 0x8000]), Err(kernel::prelude::EFAULT));

    // Batches larger than 64 entries chunk cleanly and still reject a bad root in chunk 2.
    let mut big = vec![BASE; 70];
    assert!(vdm_check(&vm, &big).is_ok());
    big[68] = BASE + 0x100; // zeroed -> invalid VDM root
    assert_eq!(vdm_check(&vm, &big), Err(kernel::prelude::EINVAL));
}
#[test]
fn cdm_batches_vm_read_lock_and_releases_on_resched() {
    let target = 0x600000000u64;
    let mut root = Vec::new();
    root.extend(launch(0, USC, 0));
    root.extend(launch(1, USC + 0x80, 0x400000000));
    root.extend(launch(2, USC + 0x100, 0x400000040));
    root.extend([0x20000000 | (target >> 32) as u32, target as u32]);
    let mut vm = vm_for(&root);
    let mut linked_words = launch(0, USC + 0x4000, 0);
    linked_words.push(0x40000000);
    let mut linked = bytes(&linked_words);
    linked.resize(0x4000, 0);
    vm.region(target, linked);
    vm.region(USC + 0x4000, vec![0; 0x4000]);

    // Multi-launch mode 0/1/2 + linked segment acquires the VM read lock only once.
    assert!(cdm(&vm, USC, BASE, BASE + root.len() as u64 * 4).is_ok());
    assert_eq!(vm.lock_calls.get(), 1);

    // Streams longer than CDM_RESCHED_RECORDS (1024) drop and re-acquire the lock on each resched.
    let mut long = vec![0x60000160; 2500];
    long.push(0x40000000);
    let long_vm = vm_for(&long);
    let sched_before = kernel::task::scheduled();
    assert!(cdm(&long_vm, USC, BASE, BASE + long.len() as u64 * 4).is_ok());
    let sched_delta = kernel::task::scheduled() - sched_before;
    assert_eq!(sched_delta, 3);
    assert_eq!(long_vm.lock_calls.get(), sched_delta);
}
#[test]
fn single_vdm_and_short_cdm_root_minimize_poc_read_len() {
    let vm = vm_for(&[0x21000960]);
    assert!(vdm_check(&vm, &[BASE]).is_ok());
    assert_eq!(vm.lock_calls.get(), 1);
    assert_eq!(vm.batch_read_calls.get(), 1);
    assert_eq!(vm.poc_barriers.get(), 1);
    assert_eq!(vm.poc_flushed_lines.get(), 1);
    assert_eq!(vm.last_read_len.get(), 4);

    let mut words = launch(0, USC, 0);
    words.push(0x40000000);
    let cdm_vm = vm_for(&words);
    assert!(cdm(&cdm_vm, USC, BASE, BASE + words.len() as u64 * 4).is_ok());
    assert_eq!(cdm_vm.lock_calls.get(), 1);
    assert_eq!(cdm_vm.read_calls.get(), 1);
    assert_eq!(cdm_vm.last_read_len.get(), words.len() * 4);
}
mod mmu_batch_poc_tests {
    use core::cell::Cell;
    use core::ops::Range;
    use crate::kernel::prelude::*;

    type PhysicalAddr = u64;
    const UAT_PGSZ: usize = 0x4000;
    const UAT_PGMSK: usize = UAT_PGSZ - 1;
    const PHYS_BASE: u64 = 0x1_0000_0000;

    std::thread_local! {
        static CLEAN_CALLS: Cell<usize> = const { Cell::new(0) };
        static CLEAN_LINES: Cell<usize> = const { Cell::new(0) };
        static BARRIERS: Cell<usize> = const { Cell::new(0) };
        static OUTSTANDING: Cell<usize> = const { Cell::new(0) };
        static COPIES: Cell<usize> = const { Cell::new(0) };
        static RAM_CHECKS: Cell<usize> = const { Cell::new(0) };
        static WALK_CALLS: Cell<usize> = const { Cell::new(0) };
        static MEM_PTR: Cell<usize> = const { Cell::new(0) };
        static MEM_PAGES: Cell<usize> = const { Cell::new(0) };
    }

    mod pgtable {
        use super::*;
        pub(super) fn dcache_line_size() -> usize { 64 }
        pub(super) fn clean_invalidate_poc(ptr: *const u8, len: usize) {
            CLEAN_CALLS.with(|c| c.set(c.get() + 1));
            OUTSTANDING.with(|c| c.set(c.get() + 1));
            let line = dcache_line_size();
            let start = ptr as usize & !(line - 1);
            let end = ptr as usize + len;
            let count = (end - start + line - 1) / line;
            CLEAN_LINES.with(|c| c.set(c.get() + count));
        }
        pub(super) fn poc_barrier() {
            BARRIERS.with(|c| c.set(c.get() + 1));
            OUTSTANDING.with(|c| c.set(0));
        }
    }

    mod kernel {
        pub mod types {
            use core::ops::{Deref, DerefMut};
            SCOPE_GUARD_PRODUCTION
        }

        pub mod page {
            use super::super::*;
            pub struct Page(usize);
            static PAGES: [Page; 4] = [Page(0), Page(1), Page(2), Page(3)];
            impl Page {
                pub unsafe fn borrow_phys(phys: &PhysicalAddr) -> Option<&'static Self> {
                    RAM_CHECKS.with(|c| c.set(c.get() + 1));
                    let off = phys.checked_sub(PHYS_BASE)?;
                    if off & (UAT_PGMSK as u64) != 0 {
                        return None;
                    }
                    let idx = (off / UAT_PGSZ as u64) as usize;
                    if idx < MEM_PAGES.with(Cell::get) {
                        PAGES.get(idx)
                    } else {
                        None
                    }
                }
                pub unsafe fn borrow_phys_unchecked(phys: &PhysicalAddr) -> &Self {
                    let idx = ((phys - PHYS_BASE) / UAT_PGSZ as u64) as usize;
                    assert!(idx < MEM_PAGES.with(Cell::get));
                    &PAGES[idx]
                }
                pub fn with_pointer_into_page<F>(&self, within: usize, count: usize, f: F) -> Result
                where
                    F: FnOnce(*const u8) -> Result,
                {
                    if within + count > UAT_PGSZ {
                        return Err(EINVAL);
                    }
                    let base = MEM_PTR.with(Cell::get) as *const u8;
                    let ptr = unsafe { base.add(self.0 * UAT_PGSZ + within) };
                    f(ptr)
                }
            }
        }
    }

    struct Prot(u64);
    impl Prot {
        fn from_pte(pte: u64) -> Self { Self(pte) }
        fn allows_gpu(&self, read: bool, _write: bool) -> bool { !read || (self.0 & 1) != 0 }
    }

    struct PageTable {
        oas_mask: u64,
        pages: Vec<(u64, Option<PhysicalAddr>, u64)>,
    }
    impl PageTable {
        fn leaf_entry(&self, page: u64) -> Result<u64> {
            WALK_CALLS.with(|c| c.set(c.get() + 1));
            self.pages.iter().find(|&&(va, _, _)| va == page)
                .and_then(|&(_, phys, flags)| phys.map(|pa| pa | flags | (1 << 55))).ok_or(EFAULT)
        }
        LEAF_PHYS_PRODUCTION
        TRANSLATE_IOVA_PRODUCTION
    }

    #[repr(C, align(64))]
    struct AlignedRam([u8; 2 * UAT_PGSZ]);

    struct VmInner {
        va_range: Range<u64>,
        page_table: PageTable,
        backing: Box<AlignedRam>,
    }

    struct Vm;
    impl Vm {
        MMU_SINGLE_PRODUCTION_FN
        MMU_BATCH_PRODUCTION_FN
    }

    unsafe fn asahi_copy_gpu_read_once(dst: *mut u8, src: *const u8, len: usize) {
        extern "C" {
            fn asahi_copy_gpu_read_once(dst: *mut u8, src: *const u8, len: usize);
        }
        assert_eq!(OUTSTANDING.with(Cell::get), 0);
        COPIES.with(|c| c.set(c.get() + 1));
        unsafe { asahi_copy_gpu_read_once(dst, src, len) };
    }

    fn reset_counters() {
        CLEAN_CALLS.with(|c| c.set(0));
        CLEAN_LINES.with(|c| c.set(0));
        BARRIERS.with(|c| c.set(0));
        COPIES.with(|c| c.set(0));
        assert_eq!(OUTSTANDING.with(Cell::get), 0);
        WALK_CALLS.with(|c| c.set(0));
        RAM_CHECKS.with(|c| c.set(0));
    }

    #[test]
    fn production_mmu_batch_coalesces_barrier_dedups_lines_and_handles_boundaries() {
        let mut backing = Box::new(AlignedRam([0u8; 2 * UAT_PGSZ]));
        // Page 0: aligned words across >256 B gaps, shared-line words, unaligned cache-line
        // crossing word at 0x3e..0x42, and end-of-page word at 0x3ffc..0x4000.
        backing.0[0x00..0x04].copy_from_slice(&0x21000960u32.to_le_bytes());
        backing.0[0x20..0x24].copy_from_slice(&0x21000968u32.to_le_bytes());
        backing.0[0x300..0x304].copy_from_slice(&0x11223344u32.to_le_bytes());
        backing.0[0x700..0x704].copy_from_slice(&0x55667788u32.to_le_bytes());
        backing.0[0x3e..0x42].copy_from_slice(&0x99aabbccu32.to_le_bytes());
        backing.0[0x3ffc..0x4000].copy_from_slice(&0x21000960u32.to_le_bytes());
        // Page 1: cross-page word.
        backing.0[UAT_PGSZ + 0x100..UAT_PGSZ + 0x104].copy_from_slice(&0x21000968u32.to_le_bytes());

        MEM_PTR.with(|p| p.set(backing.0.as_ptr() as usize));
        MEM_PAGES.with(|n| n.set(2));
        let base = 0x200000000u64;
        let mut inner = VmInner {
            va_range: base..(base + 2 * UAT_PGSZ as u64),
            page_table: PageTable { oas_mask: (1 << 42) - 1,
                pages: vec![
                    (base, Some(PHYS_BASE), 1),
                    (base + UAT_PGSZ as u64, Some(PHYS_BASE + UAT_PGSZ as u64), 1),
                ],
            },
            backing,
        };

        // 11-pass style multi-page batch: 1 single poc_barrier(), same-line dedup (0x00 and 0x20),
        // minimal 64B line per distinct 4B root, and 1 page-table walk per distinct page.
        reset_counters();
        let vas = [
            base,
            base + 0x20,
            base + 0x300,
            base + 0x700,
            base + 0x3ffc,
            base + UAT_PGSZ as u64 + 0x100,
        ];
        let mut out = [0u32; 6];
        assert_eq!(Vm::read_user_u32_batch_locked(&mut inner, &vas, &mut out), Ok(()));
        assert_eq!(out, [0x21000960, 0x21000968, 0x11223344, 0x55667788, 0x21000960, 0x21000968]);
        assert_eq!(BARRIERS.with(Cell::get), 1);
        assert_eq!(CLEAN_CALLS.with(Cell::get), 5); // 0x20 deduped with 0x00
        assert_eq!(CLEAN_LINES.with(Cell::get), 5); // 1 cache line (64B) each, not 256B
        assert_eq!(WALK_CALLS.with(Cell::get), 2); // 1 walk for page 0 + 1 walk for page 1
        assert_eq!(RAM_CHECKS.with(Cell::get), 2);
        assert_eq!(COPIES.with(Cell::get), vas.len());

        // A second VA for the same physical page shares maintenance, never the VA permission.
        let alias = base + UAT_PGSZ as u64;
        inner.page_table.pages[1].1 = Some(PHYS_BASE);
        reset_counters();
        let mut aliases = [0; 2];
        Vm::read_user_u32_batch_locked(&mut inner, &[base, alias + 0x20], &mut aliases).unwrap();
        assert_eq!(aliases, [0x21000960, 0x21000968]);
        assert_eq!(CLEAN_CALLS.with(Cell::get), 1);
        assert_eq!(WALK_CALLS.with(Cell::get), 2);
        inner.page_table.pages[1].2 = 0;
        assert_eq!(Vm::read_user_u32_batch_locked(&mut inner, &[base, alias], &mut aliases),
                   Err(EFAULT));
        inner.page_table.pages[1] = (alias, Some(PHYS_BASE + UAT_PGSZ as u64), 1);

        // Unaligned intra-page word straddling a 64-byte cache-line boundary (0x3e..0x42):
        // cleans both lines with 1 barrier and returns the exact word.
        reset_counters();
        let mut out1 = [0u32; 1];
        assert_eq!(Vm::read_user_u32_batch_locked(&mut inner, &[base + 0x3e], &mut out1), Ok(()));
        assert_eq!(out1, [0x99aabbcc]);
        assert_eq!(BARRIERS.with(Cell::get), 1);
        assert_eq!(CLEAN_CALLS.with(Cell::get), 1);
        assert_eq!(CLEAN_LINES.with(Cell::get), 2);
        assert_eq!(COPIES.with(Cell::get), 1);

        // Unaligned cross-page word at 0x3ffe..0x4002 falls back cleanly without failing.
        inner.backing.0[0x3ffe..0x4002].copy_from_slice(&0xdeadcafeu32.to_le_bytes());
        reset_counters();
        let mut out_cross = [0u32; 1];
        assert_eq!(
            Vm::read_user_u32_batch_locked(&mut inner, &[base + 0x3ffe], &mut out_cross),
            Ok(())
        );
        assert_eq!(out_cross, [0xdeadcafe]);
        assert_eq!(COPIES.with(Cell::get), 2);
        assert_eq!(BARRIERS.with(Cell::get), 2);

        // Length mismatch returns EINVAL; unmapped/non-readable returns EFAULT.
        assert_eq!(Vm::read_user_u32_batch_locked(&mut inner, &[base], &mut []), Err(EINVAL));
        assert_eq!(
            Vm::read_user_u32_batch_locked(&mut inner, &[base + 2 * UAT_PGSZ as u64], &mut out1),
            Err(EFAULT)
        );
        inner.page_table.pages[0].2 = 0;
        assert_eq!(Vm::read_user_u32_batch_locked(&mut inner, &[base], &mut out1), Err(EFAULT));
    }

    #[test]
    fn production_mmu_completes_maintenance_when_a_later_root_fails() {
        let backing = Box::new(AlignedRam([0u8; 2 * UAT_PGSZ]));
        MEM_PTR.with(|p| p.set(backing.0.as_ptr() as usize));
        MEM_PAGES.with(|n| n.set(1));
        let base = 0x200000000u64;
        let bad = base + UAT_PGSZ as u64;
        let mut inner = VmInner {
            va_range: base..(bad + UAT_PGSZ as u64),
            page_table: PageTable { oas_mask: (1 << 42) - 1, pages: vec![(base, Some(PHYS_BASE), 1)] },
            backing,
        };

        // Fail the leaf lookup, GPU permission, translation and RAM-page checks in turn.
        for entry in [None, Some((bad, None, 0)), Some((bad, None, 1)),
                      Some((bad, Some(PHYS_BASE + UAT_PGSZ as u64), 1))] {
            inner.page_table.pages.truncate(1);
            inner.page_table.pages.extend(entry);
            reset_counters();
            let mut out = [u32::MAX; 2];
            assert_eq!(Vm::read_user_u32_batch_locked(&mut inner, &[base, bad], &mut out), Err(EFAULT));
            assert_eq!(CLEAN_CALLS.with(Cell::get), 1);
            assert_eq!(BARRIERS.with(Cell::get), 1);
            assert_eq!(OUTSTANDING.with(Cell::get), 0);
            assert_eq!(COPIES.with(Cell::get), 0);
        }
    }

    #[test]
    fn production_mmu_reads_aligned_words_and_unaligned_edges_once() {
        extern "C" {
            fn test_read_counts() -> u32;
        }
        let mut backing = Box::new(AlignedRam([0u8; 2 * UAT_PGSZ]));
        backing.0[..8].copy_from_slice(&[0x10, 0x21, 0x32, 0x43, 0x54, 0x65, 0x76, 0x87]);
        MEM_PTR.with(|p| p.set(backing.0.as_ptr() as usize));
        MEM_PAGES.with(|n| n.set(1));
        let base = 0x200000000u64;
        let mut inner = VmInner {
            va_range: base..(base + UAT_PGSZ as u64),
            page_table: PageTable { oas_mask: (1 << 42) - 1, pages: vec![(base, Some(PHYS_BASE), 1)] },
            backing,
        };

        let mut bytes = [0u8; 8];
        reset_counters();
        assert_eq!(Vm::read_user_locked(&mut inner, base + 1, &mut bytes[..7]), Ok(()));
        assert_eq!(WALK_CALLS.with(Cell::get), 1);
        assert_eq!(bytes, [0x21, 0x32, 0x43, 0x54, 0x65, 0x76, 0x87, 0]);
        assert_eq!(unsafe { test_read_counts() }, (1 << 16) | 3);

        let mut out = [0u32; 2];
        assert_eq!(Vm::read_user_u32_batch_locked(&mut inner, &[base, base + 1], &mut out), Ok(()));
        assert_eq!(out, [0x43322110, 0x54433221]);
        assert_eq!(unsafe { test_read_counts() }, (1 << 16) | 4);
    }
}
#[test]
fn cdm_locked_shares_held_guard_and_hits_span_proof() {
    let mut words = launch(1, USC + 0x80, 0x400000000);
    words.push(0x40000000);
    let vm = vm_for(&words);
    vm.epoch.set(Some(7));
    let mut proof = g16::command::SpanProof::new();

    // Caller holds one VmReadGuard across two cdm_locked walks; first pass populates proof,
    // second pass hits proof with zero additional cover_locked walks and still 1 lock_calls.
    let mut guard = Some(vm.read_lock().unwrap());
    let mut epoch = guard.as_ref().and_then(|g| g.epoch());
    g16::command::reset_cover_calls();
    assert!(g16::gate::cdm_locked(
        &vm,
        &mut guard,
        &mut epoch,
        USC,
        BASE,
        BASE + words.len() as u64 * 4,
        Some(&mut proof),
    )
    .is_ok());
    assert_eq!(vm.lock_calls.get(), 1);
    assert_eq!(g16::command::cover_calls(), 3);

    assert!(g16::gate::cdm_locked(
        &vm,
        &mut guard,
        &mut epoch,
        USC,
        BASE,
        BASE + words.len() as u64 * 4,
        Some(&mut proof),
    )
    .is_ok());
    drop(guard);
    assert_eq!(vm.lock_calls.get(), 1);
    assert_eq!(g16::command::cover_calls(), 3);

    // Epoch bump invalidates the cached proof and forces cover_locked to re-verify spans.
    vm.epoch.set(Some(8));
    let mut guard = Some(vm.read_lock().unwrap());
    let mut epoch = guard.as_ref().and_then(|g| g.epoch());
    assert!(g16::gate::cdm_locked(
        &vm,
        &mut guard,
        &mut epoch,
        USC,
        BASE,
        BASE + words.len() as u64 * 4,
        Some(&mut proof),
    )
    .is_ok());
    assert_eq!(vm.lock_calls.get(), 2);
    assert_eq!(g16::command::cover_calls(), 6);
}
'''

with tempfile.TemporaryDirectory(prefix='m4-rust-gate-') as directory:
    directory = pathlib.Path(directory)
    test = directory / 'test.rs'
    test.write_text(
        harness.replace('PRODUCTION_SOURCE', str(SOURCE))
               .replace('LEAF_PHYS_PRODUCTION', extract_fn(pgtable, 'fn leaf_phys('))
               .replace('TRANSLATE_IOVA_PRODUCTION', extract_fn(pgtable, 'fn translate_iova('))
               .replace('MMU_BATCH_PRODUCTION_FN', MMU_BATCH_FN)
               .replace('MMU_SINGLE_PRODUCTION_FN', MMU_SINGLE_FN)
               .replace('SCOPE_GUARD_PRODUCTION', SCOPE_GUARD)
    )
    c_test = directory / 'read-once.c'
    c_test.write_text(r'''
#include <stddef.h>
#include <stdint.h>
#include <string.h>

typedef uint8_t u8;
typedef uint32_t u32;
static _Thread_local u32 reads;

u32 test_read_counts(void)
{
    u32 result = reads;
    reads = 0;
    return result;
}

#define IS_ALIGNED(value, size) (!((value) & ((size) - 1)))
#define READ_ONCE(value) ({ \
    reads += sizeof(value) == sizeof(u32) ? (1U << 16) : 1; \
    *(const volatile typeof(value) *)&(value); \
})
#define put_unaligned(value, dst) do { \
    u32 copy = (value); \
    memcpy(dst, &copy, sizeof(copy)); \
} while (0)
''' + READ_ONCE_FN)
    obj = directory / 'read-once.o'
    subprocess.run(shlex.split(os.environ.get('CC', 'cc')) +
                   ['-std=gnu11', '-Wall', '-Werror', '-c', str(c_test), '-o', str(obj)], check=True)
    binary = directory / 'test'
    subprocess.run(rustc() + ['--edition=2021', '--test', str(test),
                             '-C', f'link-arg={obj}', '-o', str(binary)], check=True)
    result = subprocess.run([str(binary), '--nocapture'], check=True, text=True, capture_output=True, timeout=60)
    print(result.stdout, end='')
    (OUT / 'stream-gate-host.log').write_text(result.stdout + result.stderr)
    (OUT / 'stream-gate-host.json').write_text(json.dumps({
        'source': str(SOURCE), 'sha256': hashlib.sha256(SOURCE.read_bytes()).hexdigest(),
        'result': 'pass', 'test_groups': 18,
        'mesa_sources': ['src/asahi/genxml/agx3_cmdstream.h', 'src/asahi/lib/agx3_cdm_decode_core.c',
                         'src/asahi/lib/agx_vdm_barrier_core.c'],
        'limitations': 'Host VM model validates parser, addresses, cycles and interruption; hardware and kernel cache behavior require target tests.'
    }, indent=2) + '\n')
