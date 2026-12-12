#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Handle-close unmapping drains gpuvm->bo_defer before returning.

GpuVmBo::dec_ref() uses drm_gpuvm_bo_put_deferred(), which queues the dying
drm_gpuvm_bo (and its GEM object reference + memacct charge) onto
gpuvm->bo_defer instead of destroying it synchronously. On VMs without
deferred job lifetimes (G13/G14), AsahiObject::close() calls
Vm::drop_mappings_now(); if it returns without draining bo_deferred_cleanup(),
all closed BOs stay pinned on gpuvm->bo_defer and their memacct charges stay
committed until an unrelated VM_BIND drains them, tripping ENOMEM on the next
GEM_CREATE (aurora-silicon/linux#2212).

This test extracts the real drop_mappings_now() and drop_mappings_before()
bodies from drivers/gpu/drm/asahi/mmu.rs, compiles them into a Rust harness
modeling GpuVmBo::dec_ref() -> bo_defer -> bo_deferred_cleanup() -> memacct
charge release, and checks:
- drop_mappings_now() drains bo_defer after dropping vm_exec and bo, freeing
  the GEM object's charge so the next GEM_CREATE within budget succeeds;
- drop_mappings_before() likewise drains bo_defer after dropping vm_exec and
  bo, and never runs bo_deferred_cleanup() while vm_exec is still held.

--mutation skip-now-cleanup / skip-before-cleanup / cleanup-under-lock inject
each regression and must be caught.
"""
import argparse
import os
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
MMU_RS = ROOT / 'drivers/gpu/drm/asahi/mmu.rs'


def extract_fn(source, signature):
    start = source.index(signature)
    begin = source.index('{', start)
    depth, end = 1, begin + 1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[start:end]


def build_harness(mmu_src):
    fn_now = extract_fn(mmu_src, '    fn drop_mappings_now(&self, gem: &gem::Object) -> Result {')
    fn_before = extract_fn(
        mmu_src,
        '    fn drop_mappings_before(&self, gem: &gem::Object, sequence: u64) -> Result {',
    )
    return '''#![allow(dead_code, unused_variables, unused_mut)]
use std::cell::{Cell, RefCell};
use std::rc::Rc;
use std::sync::atomic::{AtomicU64, Ordering};

const ENOMEM: i32 = 12;
type Result<T = ()> = std::result::Result<T, i32>;

macro_rules! mod_dev_dbg {
    ($($tt:tt)*) => {};
}

struct Prot;
impl Prot {
    fn default() -> Self { Self }
}

mod gem {
    use super::*;
    pub struct Object {
        pub size: u64,
        pub committed: Rc<Cell<u64>>,
    }
    impl Object {
        pub fn new(size: u64, committed: Rc<Cell<u64>>, limit: u64) -> Result<Rc<Self>> {
            let cur = committed.get();
            if cur + size > limit {
                return Err(ENOMEM);
            }
            committed.set(cur + size);
            Ok(Rc::new(Self { size, committed }))
        }
    }
    impl Drop for Object {
        fn drop(&mut self) {
            self.committed.set(self.committed.get() - self.size);
        }
    }
}

struct VmOpResources;
impl VmOpResources {
    fn without_gpuvas() -> Self { Self }
}

struct StepContext;
impl StepContext {
    fn new(_dev: Option<()>, _prot: Prot, _res: &mut VmOpResources) -> Result<Self> {
        Ok(Self)
    }
}

struct BoData {
    newest_bind: AtomicU64,
}

struct GpuVmBo {
    gem: Option<Rc<gem::Object>>,
    data: BoData,
    defer_queue: Rc<RefCell<Vec<Rc<gem::Object>>>>,
}

impl GpuVmBo {
    fn data(&self) -> &BoData {
        &self.data
    }
}

impl Drop for GpuVmBo {
    fn drop(&mut self) {
        // Models GpuVmBo::dec_ref() -> drm_gpuvm_bo_put_deferred():
        // transfers the GEM reference onto gpuvm->bo_defer instead of freeing it.
        if let Some(gem) = self.gem.take() {
            self.defer_queue.borrow_mut().push(gem);
        }
    }
}

struct UniqueGpuVm {
    mapped: Rc<RefCell<Option<Rc<gem::Object>>>>,
    defer_queue: Rc<RefCell<Vec<Rc<gem::Object>>>>,
    newest_bind: u64,
    unmap_err: Option<i32>,
    batching: bool,
}

impl UniqueGpuVm {
    fn with_deferred_tlbi(&mut self, unmap: impl FnOnce(&mut Self) -> Result) -> Result {
        self.batching = true;
        let result = unmap(self);
        self.batching = false;
        result
    }

    fn find_bo(&self, gem: &gem::Object) -> Option<GpuVmBo> {
        let mapped = self.mapped.borrow();
        let obj = mapped.as_ref()?;
        if std::ptr::eq(obj.as_ref(), gem) {
            Some(GpuVmBo {
                gem: Some(obj.clone()),
                data: BoData { newest_bind: AtomicU64::new(self.newest_bind) },
                defer_queue: self.defer_queue.clone(),
            })
        } else {
            None
        }
    }

    fn bo_unmap(&mut self, _ctx: &mut StepContext, _bo: &GpuVmBo) -> Result {
        assert!(self.batching);
        if let Some(err) = self.unmap_err {
            return Err(err);
        }
        // Unlink the VM's mapping reference; the local `bo` still retains one ref.
        self.mapped.borrow_mut().take();
        Ok(())
    }
}

struct VmExec {
    unique_gpuvm: UniqueGpuVm,
    lock_held: Rc<Cell<bool>>,
}

impl Drop for VmExec {
    fn drop(&mut self) {
        assert!(!self.unique_gpuvm.batching);
        self.lock_held.set(false);
    }
}

struct GpuVm {
    mapped: Rc<RefCell<Option<Rc<gem::Object>>>>,
    defer_queue: Rc<RefCell<Vec<Rc<gem::Object>>>>,
    lock_held: Rc<Cell<bool>>,
    newest_bind: Cell<u64>,
    unmap_err: Cell<Option<i32>>,
}

impl GpuVm {
    unsafe fn exec_lock_vm(&self, _ext: Option<()>, _intr: bool) -> Result<VmExec> {
        self.lock_held.set(true);
        Ok(VmExec {
            unique_gpuvm: UniqueGpuVm {
                mapped: self.mapped.clone(),
                defer_queue: self.defer_queue.clone(),
                newest_bind: self.newest_bind.get(),
                unmap_err: self.unmap_err.get(),
                batching: false,
            },
            lock_held: self.lock_held.clone(),
        })
    }
}

struct Vm {
    dev: (),
    gpuvm: GpuVm,
    cleanup_calls: Cell<usize>,
    low_mem_calls: Cell<usize>,
    filtered_calls: Cell<usize>,
}

impl Vm {
    fn new() -> Self {
        Self {
            dev: (),
            gpuvm: GpuVm {
                mapped: Rc::new(RefCell::new(None)),
                defer_queue: Rc::new(RefCell::new(Vec::new())),
                lock_held: Rc::new(Cell::new(false)),
                newest_bind: Cell::new(1),
                unmap_err: Cell::new(None),
            },
            cleanup_calls: Cell::new(0),
            low_mem_calls: Cell::new(0),
            filtered_calls: Cell::new(0),
        }
    }

    fn bind(&self, gem: &Rc<gem::Object>, seq: u64) {
        *self.gpuvm.mapped.borrow_mut() = Some(gem.clone());
        self.gpuvm.newest_bind.set(seq);
    }

    fn enter_retirement_residency(&self) -> () {}
    fn untrack_shared_object(&self, _gem: &gem::Object) {}
    fn untrack_shared_object_before(&self, _gem: &gem::Object, _seq: u64) {}

    fn bo_deferred_cleanup(&self) {
        // Must never drain deferred GEM puts while VM reservations are held.
        assert!(!self.gpuvm.lock_held.get(), "bo_deferred_cleanup called with vm_exec held");
        self.cleanup_calls.set(self.cleanup_calls.get() + 1);
        self.gpuvm.defer_queue.borrow_mut().clear();
    }

    fn drop_mappings_low_memory(&self, _gem: &gem::Object) -> Result {
        self.low_mem_calls.set(self.low_mem_calls.get() + 1);
        self.gpuvm.mapped.borrow_mut().take();
        self.bo_deferred_cleanup();
        Ok(())
    }

    fn drop_mappings_filtered(&self, _gem: &gem::Object, _seq: u64) -> Result {
        self.filtered_calls.set(self.filtered_calls.get() + 1);
        self.gpuvm.mapped.borrow_mut().take();
        self.bo_deferred_cleanup();
        Ok(())
    }

''' + fn_now + '\n\n' + fn_before + '''
}

fn main() {
    let limit = 100u64;
    let committed = Rc::new(Cell::new(0u64));

    // Case 1: G13/G14 GEM_CLOSE -> drop_mappings_now() must drain bo_defer so
    // the closed 80-byte buffer's memacct charge is freed before the next 40-byte GEM_CREATE.
    let vm = Vm::new();
    let cached = gem::Object::new(80, committed.clone(), limit).unwrap();
    vm.bind(&cached, 1);
    assert_eq!(committed.get(), 80);
    vm.drop_mappings_now(&cached).unwrap();
    drop(cached);
    assert_eq!(vm.gpuvm.defer_queue.borrow().len(), 0, "bo_defer leaked after drop_mappings_now");
    assert_eq!(committed.get(), 0, "memacct charge leaked after drop_mappings_now");
    let next = gem::Object::new(40, committed.clone(), limit)
        .expect("GEM_CREATE OOM after cache clear (drop_mappings_now)");
    drop(next);
    assert_eq!(committed.get(), 0);

    // Case 2: Deferred lifetime path drop_mappings_before() must also drain bo_defer
    // promptly after releasing vm_exec and bo.
    let vm2 = Vm::new();
    let cached2 = gem::Object::new(80, committed.clone(), limit).unwrap();
    vm2.bind(&cached2, 5);
    vm2.drop_mappings_before(&cached2, 5).unwrap();
    drop(cached2);
    assert_eq!(vm2.gpuvm.defer_queue.borrow().len(), 0, "bo_defer leaked after drop_mappings_before");
    assert_eq!(committed.get(), 0, "memacct charge leaked after drop_mappings_before");
    let next2 = gem::Object::new(40, committed.clone(), limit)
        .expect("GEM_CREATE OOM after cache clear (drop_mappings_before)");
    drop(next2);
    assert_eq!(committed.get(), 0);

    println!("drop_mappings deferred cleanup tests PASS");
}
'''


def mutate(src, mutation):
    if not mutation:
        return src
    if mutation == 'skip-now-cleanup':
        fn = extract_fn(src, '    fn drop_mappings_now(&self, gem: &gem::Object) -> Result {')
        mutated = fn.replace('            self.bo_deferred_cleanup();\n', '', 1)
        assert mutated != fn
        return src.replace(fn, mutated, 1)
    if mutation == 'skip-before-cleanup':
        fn = extract_fn(src, '    fn drop_mappings_before(&self, gem: &gem::Object, sequence: u64) -> Result {')
        mutated = fn.replace('        self.bo_deferred_cleanup();\n', '', 1)
        assert mutated != fn
        return src.replace(fn, mutated, 1)
    if mutation == 'cleanup-under-lock':
        fn = extract_fn(src, '    fn drop_mappings_now(&self, gem: &gem::Object) -> Result {')
        mutated = fn.replace(
            '            core::mem::drop(vm_exec);\n            core::mem::drop(bo);\n            self.bo_deferred_cleanup();',
            '            self.bo_deferred_cleanup();\n            core::mem::drop(vm_exec);\n            core::mem::drop(bo);',
            1,
        )
        assert mutated != fn
        return src.replace(fn, mutated, 1)
    raise ValueError(mutation)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path)
    parser.add_argument('--mutation', choices=['skip-now-cleanup', 'skip-before-cleanup', 'cleanup-under-lock'])
    parser.add_argument('--rustc', default=os.environ.get('RUSTC', 'rustc'))
    args = parser.parse_args()

    out = args.out or Path(tempfile.mkdtemp(prefix='asahi-drop-mappings-'))
    out.mkdir(parents=True, exist_ok=True)
    src = mutate(MMU_RS.read_text(), args.mutation)
    rs = out / 'test.rs'
    bin_path = out / 'test'
    rs.write_text(build_harness(src))
    subprocess.run([args.rustc, '--edition=2021', str(rs), '-o', str(bin_path)], check=True)
    run = subprocess.run([str(bin_path)], capture_output=True, text=True)
    sys.stdout.write(run.stdout)
    sys.stderr.write(run.stderr)
    return run.returncode


if __name__ == '__main__':
    sys.exit(main())
