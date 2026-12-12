#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Verify G18 post-publication allocation and lock-ordering fixes (#2859).

The harness extracts actual bodies from drivers/gpu/drm/asahi/g18:
- ApplicationOwner::new_user_vm() and G18Session::submit_application() (boot/session.rs);
- JobMappingGuard, G18Job, G18Job::run() and G18Queue::submit() (drm.rs);
- G18GraphicsJob::encode_into_scratch() (runtime/graphics_job.rs);
- ApplicationJob, prepare(), grow_parameter_buffer(), encode_application()
  and application_policy() (runtime/graphics_job_application.rs);
- G18ParameterBuffer::application_aliases() and grow() (queue/graphics_application.rs);
- G18UmaPoolMemory::application_aliases() (buffer/pool_application.rs).

It checks both structural invariants and a compiled Rust host model that
forbids GFP_KERNEL on post-publication paths, exercises GFP_NOWAIT ENOMEM
refusals, verifies session-lock release before Uat::new_vm(), verifies
zero-allocation steady-state render encoding, and verifies JobMappingGuard
drops VmJobGuard before Vm.

--mutations runs mutants for each invariant and requires every one to fail.
"""
import argparse
import importlib.util
import os
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location('g18_handoff', HERE / 'g18-client-handoff-tests.py')
handoff = importlib.util.module_from_spec(spec)
spec.loader.exec_module(handoff)

ROOT = handoff.ROOT
G18 = handoff.G18
item = handoff.item
sub = handoff.sub

DRM = G18 + 'drm.rs'
SESSION = G18 + 'boot/session.rs'
BOOT_MOD = G18 + 'boot/mod.rs'
JOB = G18 + 'runtime/graphics_job.rs'
APP_JOB = G18 + 'runtime/graphics_job_application.rs'
PB = G18 + 'queue/graphics_application.rs'
PB_BASE = G18 + 'queue/graphics.rs'
POOL_APP = G18 + 'buffer/pool_application.rs'
POOL_BASE = G18 + 'buffer/pool.rs'
T8152 = 'drivers/gpu/drm/asahi/mmu/t8152.rs'

MODEL = r'''
#![allow(dead_code, unused_variables, unused_mut, unused_imports, clippy::too_many_arguments)]
use std::cell::{Cell, RefCell};
use std::ops::Range;
use std::sync::atomic::{fence, Ordering, AtomicBool};

type Result<T = ()> = std::result::Result<T, i32>;
const EBUSY: i32 = 16;
const EINVAL: i32 = 22;
const ENOENT: i32 = 2;
const ENOMEM: i32 = 12;
const EIO: i32 = 5;
const EOVERFLOW: i32 = 75;
const EFAULT: i32 = 14;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
struct Flags(u8);
const GFP_KERNEL: Flags = Flags(1);
const GFP_NOWAIT: Flags = Flags(2);

thread_local! {
    static FORBID_GFP_KERNEL: Cell<bool> = Cell::new(false);
    static FAIL_NOWAIT: Cell<bool> = Cell::new(false);
    static ALLOC_COUNT: Cell<usize> = Cell::new(0);
    static SESSION_LOCKED: Cell<bool> = Cell::new(false);
    static FORBID_TRANSLATE_IOVA: Cell<bool> = Cell::new(false);
    static FORBID_SAME_VM_RESV_LOCK: Cell<bool> = Cell::new(false);
    static RESV_LOCK_COUNT: Cell<usize> = Cell::new(0);
    static PT_LOCK_DEPTH: Cell<usize> = Cell::new(0);
    static PT_MAX_LOCK_DEPTH: Cell<usize> = Cell::new(0);
    static PAGE_TABLES: RefCell<std::collections::HashMap<(u64, u64), u64>> =
        RefCell::new(std::collections::HashMap::new());
    static DROP_LOG: RefCell<Vec<&'static str>> = RefCell::new(Vec::new());
}

fn account_alloc(flags: Flags) -> Result {
    ALLOC_COUNT.with(|c| c.set(c.get() + 1));
    if flags == GFP_KERNEL && FORBID_GFP_KERNEL.with(|f| f.get()) {
        panic!("GFP_KERNEL allocation inside forbidden post-publication section");
    }
    if flags == GFP_NOWAIT && FAIL_NOWAIT.with(|f| f.get()) {
        return Err(ENOMEM);
    }
    Ok(())
}

type KBox<T> = Box<T>;
struct KVec<T>(Vec<T>);
impl<T> KVec<T> {
    fn new() -> Self { KVec(Vec::new()) }
    fn with_capacity(n: usize, flags: Flags) -> Result<Self> {
        account_alloc(flags)?;
        Ok(KVec(Vec::with_capacity(n)))
    }
    fn reserve(&mut self, additional: usize, flags: Flags) -> Result {
        account_alloc(flags)?;
        self.0.reserve(additional);
        Ok(())
    }
    fn push(&mut self, v: T, flags: Flags) -> Result {
        if self.0.len() == self.0.capacity() {
            account_alloc(flags)?;
        } else if flags == GFP_KERNEL && FORBID_GFP_KERNEL.with(|f| f.get()) {
            panic!("GFP_KERNEL passed to KVec::push inside forbidden post-publication section");
        }
        self.0.push(v);
        Ok(())
    }
    fn push_within_capacity(&mut self, v: T) -> std::result::Result<(), T> {
        if self.0.len() < self.0.capacity() {
            self.0.push(v);
            Ok(())
        } else {
            Err(v)
        }
    }
    fn clear(&mut self) { self.0.clear() }
    fn len(&self) -> usize { self.0.len() }
    fn is_empty(&self) -> bool { self.0.is_empty() }
    fn iter(&self) -> std::slice::Iter<'_, T> { self.0.iter() }
    fn iter_mut(&mut self) -> std::slice::IterMut<'_, T> { self.0.iter_mut() }
    fn fill(&mut self, v: T) where T: Clone { self.0.fill(v); }
    fn split_at_mut(&mut self, mid: usize) -> (&mut [T], &mut [T]) { self.0.split_at_mut(mid) }
}
impl<T> IntoIterator for KVec<T> {
    type Item = T;
    type IntoIter = std::vec::IntoIter<T>;
    fn into_iter(self) -> Self::IntoIter { self.0.into_iter() }
}

#[macro_export]
macro_rules! g18_kick_info { ($($t:tt)*) => {}; }

struct AsahiDrmDevice;
impl AsahiDrmDevice { fn as_ref(&self) -> &Self { self } }

mod mmu {
    use super::*;
    #[derive(Clone, Copy, PartialEq, Eq, Debug)] pub enum Prot { Rw, Ro }
    pub const PROT_GPU_SHARED_RW: Prot = Prot::Rw;
    pub const PROT_GPU_SHARED_RO: Prot = Prot::Ro;

    pub const UAT_PGBIT: usize = 14;
    pub const UAT_PGSZ: usize = 1 << UAT_PGBIT;
    pub const UAT_PGMSK: usize = UAT_PGSZ - 1;

    #[derive(Clone)]
    pub struct Vm { pub id: u64, pub log_drop: bool }
    impl Vm {
        pub fn id(&self) -> u64 { self.id }
        pub fn retain_t8140_job(&self) -> Result<T8140VmJobGuard> { Ok(T8140VmJobGuard { log_drop: false }) }
        pub fn translate_iova(&self, a: u64) -> Result<u64> {
            assert!(!FORBID_TRANSLATE_IOVA.with(|f| f.get()),
                "Vm::translate_iova() called in post-publication prepare path");
            Ok(a)
        }
        pub fn memory_client(&self) -> Option<&()> { None }
        pub fn with_t8152_lifetime(self) -> Result<Self> { Ok(self) }
        fn translate_pages_into(&self, start: u64, end: u64, out: &mut [u64]) -> Result {
            PT_LOCK_DEPTH.with(|d| {
                let next = d.get() + 1;
                d.set(next);
                PT_MAX_LOCK_DEPTH.with(|m| if next > m.get() { m.set(next); });
                assert!(next <= 1, "nested VM reservation lock in verify_pages");
            });
            let res = PAGE_TABLES.with(|pt| {
                let map = pt.borrow();
                let pages = ((end - start) >> UAT_PGBIT) as usize;
                if out.len() != pages { return Err(EINVAL); }
                for (i, slot) in out.iter_mut().enumerate() {
                    let va = start + ((i as u64) << UAT_PGBIT);
                    *slot = *map.get(&(self.id, va)).ok_or(EFAULT)?;
                }
                Ok(())
            });
            PT_LOCK_DEPTH.with(|d| d.set(d.get() - 1));
            res
        }
@@VERIFY_PAGES_MAPPED@@
@@VERIFY_PAGES_MATCH@@
    }

    pub mod rebind_model {
        use super::*;
        use std::sync::Arc;
        pub struct UatInner;
        pub struct GpuVmOwner { pub is_kernel: bool, pub uat_inner: Arc<UatInner> }
        pub struct GpuVm { pub owner: GpuVmOwner }
        impl GpuVm {
            pub fn lock_inner(&self) -> &GpuVmOwner {
                RESV_LOCK_COUNT.with(|c| c.set(c.get() + 1));
                assert!(!FORBID_SAME_VM_RESV_LOCK.with(|f| f.get()),
                    "G18ExecutionContext::rebind() took dma_resv_lock on same VM");
                &self.owner
            }
        }
        #[derive(Clone)]
        pub struct Vm { pub gpuvm: Arc<GpuVm>, pub ttb_val: u64 }
        pub struct Slot { pub inner: Arc<UatInner>, pub context: usize }
        pub fn context_roots(_ctx: usize, low: &Vm, high: &Vm) -> Result<[u64; 2]> {
            let _ = low.gpuvm.lock_inner();
            Ok([low.ttb_val, high.ttb_val])
        }
        pub struct G18ExecutionContext {
            pub slot: Slot,
            pub low: Vm,
            pub high: Vm,
            pub roots: [u64; 2],
            pub published: bool,
            pub retracts: usize,
        }
        impl G18ExecutionContext {
            pub fn matches(&self, vm: &Vm) -> bool {
                core::ptr::eq(&*self.low.gpuvm, &*vm.gpuvm)
            }
            pub fn retract(&mut self) {
                self.retracts += 1;
                self.published = false;
            }
@@CONTEXT_REBIND@@
        }
    }
    impl Drop for Vm {
        fn drop(&mut self) {
            if self.log_drop {
                DROP_LOG.with(|d| d.borrow_mut().push("vm"));
            }
        }
    }
    pub struct VmJobGuard { pub log_drop: bool }
    impl Drop for VmJobGuard {
        fn drop(&mut self) {
            if self.log_drop {
                DROP_LOG.with(|d| d.borrow_mut().push("vm_job"));
            }
        }
    }
    pub type T8140VmJobGuard = VmJobGuard;

    #[derive(Clone)]
    pub struct Uat { pub lower: Vm }
    impl Uat {
        pub fn kernel_lower_vm(&self) -> &Vm { &self.lower }
        pub fn new_vm(&self, id: u64, _: Range<u64>) -> Result<Vm> {
            assert!(!SESSION_LOCKED.with(|l| l.get()),
                "ApplicationOwner::new_user_vm() held session mutex across uat.new_vm()");
            Ok(Vm { id, log_drop: false })
        }
    }
    pub struct KernelMapping;
}

struct MappedObject { iova: u64, logical_size: usize, data: Vec<u8> }
impl MappedObject {
    fn new(iova: u64, size: usize) -> Self { Self { iova, logical_size: size, data: vec![0; size] } }
    fn iova(&self) -> u64 { self.iova }
    fn with_bytes_mut<R>(&mut self, f: impl FnOnce(&mut [u8]) -> Result<R>) -> Result<R> { f(&mut self.data) }
    fn map_alias_at(&mut self, _: &mmu::Vm, _: u64, _: mmu::Prot) -> Result<mmu::KernelMapping> {
        Ok(mmu::KernelMapping)
    }
    fn regrow_wc_at(&mut self, _: &AsahiDrmDevice, _: &mmu::Vm, _: u64, size: usize) -> Result {
        if size > self.logical_size { self.logical_size = size; self.data.resize(size, 0); }
        Ok(())
    }
}

mod g18 {
    pub mod address_map { pub const COMPACT_BIAS: u64 = 0x10_0000_0000; }
    pub mod uapi {
        pub mod graphics_scratch { #[derive(Clone, Copy)] pub struct G18RenderScratchSelection; }
        pub mod render_policy {
            pub const PB_GROW_BLOCKS: u32 = 2;
            pub const PB_MAX_BLOCKS: u32 = 8;
        }
    }
}
mod va {
    pub use crate::g18::address_map::COMPACT_BIAS;
    pub const GRAPHICS_JOB_LOW: u64 = 0x70_1200_0000;
    pub const GRAPHICS_TARGET_OFFSET: u64 = 0x0100_0000;
}

mod cmd {
    pub const G18_TA_COMMAND_BYTES: usize = 64;
    pub const G18_3D_COMMAND_BYTES: usize = 64;
    #[derive(Default)]
    pub struct Ta { pub pb_state: u64, pub uma_state: u64 }
    #[derive(Default)]
    pub struct Frag { pub pm_state: u64, pub uma_state: u64 }
    #[derive(Default)]
    pub struct G18RenderCommandInputs {
        pub context_id: u32,
        pub scheduler_record: u64,
        pub ta: Ta,
        pub fragment: Frag,
    }
}

mod regs {
    #[derive(Clone, Copy, Default)]
    pub struct StageCtrl { pub resource_word: u64 }
    #[derive(Clone, Copy, Default)]
    pub struct G18RenderControls { pub ta: StageCtrl, pub fragment: StageCtrl }
    pub fn initialize_g18_deflake(_: &mut [u8], _: u32, _: u32) -> Option<()> { Some(()) }
}

type M5SksmRce = u64;
struct EncodedJob { pub rce: [[M5SksmRce; 4]; 2] }

#[derive(Clone, Copy, Default)]
struct G17pRenderParameters {
    cycle: u64, record_index: u64, ta_hardware_buffer_id: u32, usc_flist_hardware_buffer_id: u32,
    scissor_array: u64, depth_bias_array: u64, depth_buffer: u64, depth_aux_buffer: u64,
    load_pipeline: u64, store_pipeline: u64, partial_load_pipeline: u64, partial_store_pipeline: u64,
    target: usize,
}
struct RenderTarget { width: u32, height: u32 }
struct G18ApplicationRender {
    parameters: G17pRenderParameters, controls: regs::G18RenderControls,
    scratch: Option<crate::g18::uapi::graphics_scratch::G18RenderScratchSelection>,
    target: RenderTarget, vdm_base: u64,
}

mod assembly {
    use super::*;
    pub const FRAGMENT_OFFSET: usize = 64;
    pub struct Workspace { pub words: [u64; 8] }
    pub struct Plan { pub offsets: [u64; 3], pub sizes: [usize; 3] }
    pub fn target_plan(p: &G17pRenderParameters) -> Option<Plan> {
        Some(Plan { offsets: [0, 0x10000, 0x20000], sizes: [p.target; 3] })
    }
    pub fn apply_target_plan(_: &mut G17pRenderParameters, _: &Plan) {}
    pub const TARGET_NAMES: [&str; 3] = ["a", "b", "c"];
    pub fn encode_into(
        ta: &mut [u8; cmd::G18_TA_COMMAND_BYTES],
        fr: &mut [u8; cmd::G18_3D_COMMAND_BYTES],
        _: &G17pRenderParameters,
        _: &regs::G18RenderControls,
        inputs: &cmd::G18RenderCommandInputs,
        ws: &mut Workspace,
    ) -> std::result::Result<[[M5SksmRce; 4]; 2], ()> {
        assert_eq!(ws.words, [0; 8], "workspace must be zeroed before each encode");
        ws.words[0] = inputs.scheduler_record;
        ta[0] = inputs.context_id as u8;
        fr[0] = (inputs.scheduler_record & 0xff) as u8;
        Ok([[inputs.scheduler_record; 4]; 2])
    }
}

#[derive(Clone, Copy)] struct Frame { generation: u32 }
impl Frame { fn new(generation: u32) -> Option<Self> { (generation != 0).then_some(Frame { generation }) } }
#[derive(Clone, Copy)] struct WalkKey;

struct Program { vm: mmu::Vm }
impl Program {
    fn matches_vm(&self, vm: &mmu::Vm) -> bool { self.vm.id == vm.id }
    fn rebind_retired(&mut self, vm: &mmu::Vm) -> Result { self.vm = vm.clone(); Ok(()) }
}

struct G18PbCommandFields { pb_slot: u32 }
#[derive(Clone, Copy)]
struct G18PbAddresses { page_list_low: u64, page_list_row: u64, metrics_low: u64, scene_scratch_low: u64, discard_low: u64 }
struct G18ParameterBuffer {
    page_list: MappedObject, metrics: MappedObject, scene_scratch: MappedObject,
    discard: MappedObject, blocks: KVec<MappedObject>, addresses: G18PbAddresses,
}
impl G18ParameterBuffer {
    fn application_scene(&mut self, _: Option<&[u8; 0x80]>) -> Result<[u8; 0x80]> { Ok([0; 0x80]) }
    fn scene_cycle(&self) -> u64 { 0 }
    fn metrics_record(&self) -> u64 { 0 }
    fn command_fields(&self) -> G18PbCommandFields { G18PbCommandFields { pb_slot: 0 } }
    fn clear_client_data(&mut self) -> Result { Ok(()) }
    fn grow(&mut self, _: &AsahiDrmDevice, _: &mmu::Vm, _: &mmu::Vm, _: Option<&()>, _: u32, _: u32)
        -> Result<(u32, KVec<mmu::KernelMapping>)> {
        let mut out = KVec::with_capacity(2, GFP_NOWAIT)?;
        let _ = out.push_within_capacity(mmu::KernelMapping);
        let _ = out.push_within_capacity(mmu::KernelMapping);
        Ok((2, out))
    }
@@PB_ALIASES@@
}

struct G18GraphicsJob {
    program: Program, targets: KVec<MappedObject>, aliases: KVec<mmu::KernelMapping>,
    graph: MappedObject, parameter_buffer: G18ParameterBuffer, parameters: G17pRenderParameters,
    controls: regs::G18RenderControls, signals: MappedObject, encoded: Option<EncodedJob>,
    workspace: assembly::Workspace, commands: KVec<u8>,
}
impl G18GraphicsJob {
    fn vm(&self) -> &mmu::Vm { &self.program.vm }
    fn context_id(&self) -> u8 { 3 }
@@ENCODE_INTO_SCRATCH@@
}

@@APP_JOB_STRUCT@@
impl ApplicationJob {
    fn encode_application(&mut self, _: &AsahiDrmDevice, frame: Frame) -> Result {
        let inputs = cmd::G18RenderCommandInputs {
            context_id: u32::from(self.job.context_id()),
            scheduler_record: 0x100 + u64::from(frame.generation),
            ta: cmd::Ta { pb_state: 0x1000, uma_state: 0x2000 },
            fragment: cmd::Frag { pm_state: 0x1000, uma_state: 0x2000 },
        };
        G18GraphicsJob::encode_into_scratch(
            u32::from(self.job.context_id()),
            inputs.scheduler_record,
            &self.job.parameters,
            &self.job.controls,
            &inputs,
            &mut self.job.workspace,
            &mut self.job.commands,
            &mut self.job.graph,
            &mut self.job.encoded,
        )
    }
    fn retired(&mut self) { self.retired = true; self.guard = None; }
    fn unpublished(&self) -> bool { self.retired && self.guard.is_none() }
@@GROW_PB@@
@@PREPARE@@
}

const DIRECTORY_BASE: u64 = 0x70_0200_0000;
const BLOCK_LIST_BASE: u64 = 0x70_0400_0000;
const BLOCK_DATA_BASE: u64 = 0x70_0500_0000;
const BLOCK_DATA_STRIDE: u64 = 0x20_0000;
struct Layout;
impl Layout { fn page_offset(&self, i: u32) -> Option<u64> { Some(u64::from(i) * 0x4000) } }
struct G18UmaPoolMemory {
    directory: KVec<MappedObject>, block_list: MappedObject, scratch: KVec<MappedObject>,
    scratch_plan: Option<()>, layout: Layout, render: bool,
}
impl G18UmaPoolMemory {
    fn clear_scratch_for(&mut self, _: &mmu::Vm) -> Result { Ok(()) }
    fn audit_render_mappings(&self, _: &mmu::Uat, _: &mmu::Vm) -> Result<usize> { Ok(0) }
@@POOL_ALIASES@@
}

struct TrackedGuard<'a, T> { inner: &'a mut T }
impl<T> std::ops::Deref for TrackedGuard<'_, T> { type Target = T; fn deref(&self) -> &T { self.inner } }
impl<T> Drop for TrackedGuard<'_, T> {
    fn drop(&mut self) { SESSION_LOCKED.with(|l| l.set(false)); }
}
struct TrackedMutex<T>(std::cell::UnsafeCell<T>);
impl<T> TrackedMutex<T> {
    fn lock(&self) -> TrackedGuard<'_, T> {
        SESSION_LOCKED.with(|l| l.set(true));
        TrackedGuard { inner: unsafe { &mut *self.0.get() } }
    }
}
struct SessionStub { uat: mmu::Uat }
struct Retained(Option<SessionStub>);
struct ApplicationOwner { session: TrackedMutex<Retained>, failed: AtomicBool }
impl ApplicationOwner {
@@NEW_USER_VM@@
}

@@JOB_MAPPING_GUARD@@

fn build_job() -> ApplicationJob {
    let mut blocks = KVec::with_capacity(2, GFP_KERNEL).unwrap();
    for i in 0..2u64 { blocks.push(MappedObject::new(0x70_2000_0000 + i * 0x80000, 64), GFP_KERNEL).unwrap(); }
    let pb = G18ParameterBuffer {
        page_list: MappedObject::new(0x70_3000_0000, 64), metrics: MappedObject::new(0x70_3100_0000, 64),
        scene_scratch: MappedObject::new(0x70_3200_0000, 64), discard: MappedObject::new(0x70_3300_0000, 64),
        blocks, addresses: G18PbAddresses {
            page_list_low: 0x70_3000_0000, page_list_row: 0x70_3000_0000 + va::COMPACT_BIAS,
            metrics_low: 0x70_3100_0000, scene_scratch_low: 0x70_3200_0000, discard_low: 0x70_3300_0000,
        },
    };
    let mut targets = KVec::with_capacity(3, GFP_KERNEL).unwrap();
    for offset in [0u64, 0x10000, 0x20000] {
        targets.push(MappedObject::new(va::GRAPHICS_TARGET_OFFSET + offset, 64), GFP_KERNEL).unwrap();
    }
    let mut aliases = KVec::with_capacity(1, GFP_KERNEL).unwrap();
    aliases.push(mmu::KernelMapping, GFP_KERNEL).unwrap();
    let job = G18GraphicsJob {
        program: Program { vm: mmu::Vm { id: 100, log_drop: false } },
        targets, aliases,
        graph: MappedObject::new(0xffff_0000, 128),
        parameter_buffer: pb,
        parameters: G17pRenderParameters::default(),
        controls: regs::G18RenderControls {
            ta: regs::StageCtrl { resource_word: 1 },
            fragment: regs::StageCtrl { resource_word: 1 },
        },
        signals: MappedObject::new(0, 0xc020),
        encoded: None,
        workspace: assembly::Workspace { words: [0; 8] },
        commands: KVec(vec![0u8; cmd::G18_TA_COMMAND_BYTES + cmd::G18_3D_COMMAND_BYTES]),
    };
    ApplicationJob {
        job: Box::new(job),
        storage: mmu::Vm { id: 100, log_drop: false },
        user_aliases: KVec::with_capacity(64, GFP_KERNEL).unwrap(),
        pool_aliases: KVec::with_capacity(64, GFP_KERNEL).unwrap(),
        guard: None, scene: [0; 0x80], generation: 0, retired: true,
        client_frames: 0, scratch: None, walked: None,
    }
}

fn build_pool() -> G18UmaPoolMemory {
    let mut dir = KVec::with_capacity(1, GFP_KERNEL).unwrap();
    dir.push(MappedObject::new(0, 64), GFP_KERNEL).unwrap();
    let mut scratch = KVec::with_capacity(2, GFP_KERNEL).unwrap();
    scratch.push(MappedObject::new(0, 64), GFP_KERNEL).unwrap();
    scratch.push(MappedObject::new(0x20_0000, 64), GFP_KERNEL).unwrap();
    G18UmaPoolMemory {
        directory: dir, block_list: MappedObject::new(0, 64), scratch,
        scratch_plan: Some(()), layout: Layout, render: true,
    }
}

fn render(target: usize) -> G18ApplicationRender {
    G18ApplicationRender {
        parameters: G17pRenderParameters {
            target,
            scissor_array: 0x5000,
            depth_bias_array: 0x6000,
            load_pipeline: 0x7000,
            ..G17pRenderParameters::default()
        },
        controls: regs::G18RenderControls {
            ta: regs::StageCtrl { resource_word: 1 },
            fragment: regs::StageCtrl { resource_word: 1 },
        },
        scratch: None,
        target: RenderTarget { width: 8, height: 8 },
        vdm_base: 0x4000,
    }
}

fn main() {
    // 1. new_user_vm() must release session mutex before calling uat.new_vm().
    let uat = mmu::Uat { lower: mmu::Vm { id: 0, log_drop: false } };
    let owner = ApplicationOwner {
        session: TrackedMutex(std::cell::UnsafeCell::new(Retained(Some(SessionStub { uat: uat.clone() })))),
        failed: AtomicBool::new(false),
    };
    let vm1 = owner.new_user_vm(1, 0..0x1000).unwrap();
    assert_eq!(vm1.id, 1);
    assert!(!SESSION_LOCKED.with(|l| l.get()));

    // 2. JobMappingGuard drops _vm_job strictly before vm.
    {
        let _g = JobMappingGuard {
            _vm_job: Some(mmu::VmJobGuard { log_drop: true }),
            vm: mmu::Vm { id: 7, log_drop: true },
        };
    }
    DROP_LOG.with(|d| assert_eq!(*d.borrow(), vec!["vm_job", "vm"],
        "JobMappingGuard must drop VmJobGuard before Vm"));

    // 3. Post-publication render prepare + encode + pool aliases + TVB grow must never use GFP_KERNEL
    //    and prepare() must never call vm.translate_iova() (dma_resv_lock).
    let mut job = build_job();
    let mut pool = build_pool();
    let vm2 = mmu::Vm { id: 2, log_drop: false };
    FORBID_GFP_KERNEL.with(|f| f.set(true));
    FORBID_TRANSLATE_IOVA.with(|f| f.set(true));

    job.prepare(&AsahiDrmDevice, &uat, &vm1, &render(64)).unwrap();
    job.pool_aliases = pool.application_aliases(&uat, &vm1).unwrap();
    assert_eq!(job.grow_parameter_buffer(&AsahiDrmDevice, 0, 3).unwrap(), 2);
    job.retired();

    // Steady-state same-VM frame must allocate 0 times (reuses EncodeScratch and aliases).
    let before = ALLOC_COUNT.with(|c| c.get());
    job.prepare(&AsahiDrmDevice, &uat, &vm1, &render(64)).unwrap();
    let after = ALLOC_COUNT.with(|c| c.get());
    assert_eq!(before, after, "steady-state same-VM render frame must perform 0 heap allocations");
    job.retired();

    // Cross-VM switch under FORBID_GFP_KERNEL must also use 0 GFP_KERNEL allocations.
    job.prepare(&AsahiDrmDevice, &uat, &vm2, &render(64)).unwrap();
    job.pool_aliases = pool.application_aliases(&uat, &vm2).unwrap();
    job.retired();

    // 4. GFP_NOWAIT ENOMEM refuses prepare() cleanly without publishing or advancing generation.
    let gen_before = job.generation;
    FAIL_NOWAIT.with(|f| f.set(true));
    let err = job.prepare(&AsahiDrmDevice, &uat, &vm1, &render(64)).unwrap_err();
    assert_eq!(err, ENOMEM);
    assert!(job.unpublished() && job.generation == gen_before);
    // TVB grow ENOMEM refuses cleanly without corrupting state.
    FAIL_NOWAIT.with(|f| f.set(false));
    job.prepare(&AsahiDrmDevice, &uat, &vm1, &render(64)).unwrap();
    let alias_len = job.user_aliases.len();
    FAIL_NOWAIT.with(|f| f.set(true));
    assert_eq!(job.grow_parameter_buffer(&AsahiDrmDevice, 0, 3).unwrap_err(), ENOMEM);
    assert_eq!(job.user_aliases.len(), alias_len);
    FAIL_NOWAIT.with(|f| f.set(false));
    job.retired();

    // 5. G18ExecutionContext::rebind() skips dma_resv_lock on steady-state same-VM jobs.
    {
        use std::sync::Arc;
        use mmu::rebind_model::*;
        let uat_inner = Arc::new(UatInner);
        let mk = |ttb_val: u64| Vm {
            gpuvm: Arc::new(GpuVm { owner: GpuVmOwner { is_kernel: false, uat_inner: uat_inner.clone() } }),
            ttb_val,
        };
        let v_a = mk(0x1000);
        let v_b = mk(0x2000);
        let v_hi = mk(0x9000);
        let mut ctx = G18ExecutionContext {
            slot: Slot { inner: uat_inner.clone(), context: 3 },
            low: v_a.clone(),
            high: v_hi,
            roots: [0x1000, 0x9000],
            published: true,
            retracts: 0,
        };
        RESV_LOCK_COUNT.with(|c| c.set(0));
        ctx.rebind(&v_b).unwrap();
        assert_eq!(ctx.roots, [0x2000, 0x9000]);
        assert!(!ctx.published && ctx.retracts == 1);
        assert!(RESV_LOCK_COUNT.with(|c| c.get()) > 0);
        ctx.published = true;
        let locks_before = RESV_LOCK_COUNT.with(|c| c.get());
        FORBID_SAME_VM_RESV_LOCK.with(|f| f.set(true));
        ctx.rebind(&v_b).unwrap();
        FORBID_SAME_VM_RESV_LOCK.with(|f| f.set(false));
        assert_eq!(RESV_LOCK_COUNT.with(|c| c.get()), locks_before);
        assert!(!ctx.published && ctx.retracts == 2);
    }

    // 6. Vm::verify_pages_mapped / verify_pages_match: 0 heap allocations, multi-chunk, no nested lock.
    {
        let pages = 70usize;
        let bytes = pages * mmu::UAT_PGSZ;
        let base_a = 0x1000_0000u64;
        let base_b = 0x2000_0000u64;
        let alias_a = base_a + va::COMPACT_BIAS;
        PAGE_TABLES.with(|pt| {
            let mut map = pt.borrow_mut();
            map.clear();
            for i in 0..pages {
                let off = (i as u64) << mmu::UAT_PGBIT;
                let pa = 0x8000_0000u64 + off;
                map.insert((1, base_a + off), pa);
                map.insert((1, alias_a + off), pa);
                map.insert((2, base_b + off), pa);
            }
        });
        PT_MAX_LOCK_DEPTH.with(|m| m.set(0));
        let allocs_before = ALLOC_COUNT.with(|c| c.get());
        assert_eq!(vm1.verify_pages_mapped(base_a, bytes).unwrap(), pages);
        assert_eq!(vm1.verify_pages_match(base_a, &vm2, base_b, bytes).unwrap(), pages);
        assert_eq!(vm1.verify_pages_match(base_a, &vm1, alias_a, bytes).unwrap(), pages);
        assert_eq!(ALLOC_COUNT.with(|c| c.get()), allocs_before,
            "verify_pages_mapped/verify_pages_match must perform 0 heap allocations");
        assert_eq!(PT_MAX_LOCK_DEPTH.with(|m| m.get()), 1);
        // Sub-page offset mismatch fails with EFAULT.
        assert_eq!(vm1.verify_pages_match(base_a + 0x100, &vm2, base_b + 0x200, mmu::UAT_PGSZ).unwrap_err(), EFAULT);
        // Physical address mismatch in 3rd chunk (page 65) fails with EFAULT.
        PAGE_TABLES.with(|pt| pt.borrow_mut().insert((2, base_b + (65u64 << mmu::UAT_PGBIT)), 0x9999_0000));
        assert_eq!(vm1.verify_pages_match(base_a, &vm2, base_b, bytes).unwrap_err(), EFAULT);
        // Unmapped page fails with EFAULT; address overflow fails with EINVAL.
        assert_eq!(vm1.verify_pages_mapped(0x3000_0000, mmu::UAT_PGSZ).unwrap_err(), EFAULT);
        assert_eq!(vm1.verify_pages_mapped(u64::MAX - (mmu::UAT_PGSZ as u64 - 1), mmu::UAT_PGSZ * 2).unwrap_err(), EINVAL);
    }

    println!("PASS model: new_user_vm lock order, JobMappingGuard drop order, 0 GFP_KERNEL on post-pub paths, 0 allocs on steady-state encode and page-table audits, 0 dma_resv_lock on steady-state rebind/prepare, clean GFP_NOWAIT ENOMEM refusals");
}
'''


def source_checks(read):
    drm = read(DRM)
    session = read(SESSION)
    boot_mod = read(BOOT_MOD)
    job = read(JOB)
    app_job = read(APP_JOB)
    pb = read(PB)
    pb_base = read(PB_BASE)
    pool_app = read(POOL_APP)
    pool_base = read(POOL_BASE)
    t8152 = read(T8152)

    # 1. new_user_vm clones uat and releases session lock before new_vm().
    new_vm = item(session, 'fn new_user_vm(')
    assert 'self.session.lock()' in new_vm
    assert '.uat.clone()' in new_vm, 'new_user_vm must clone uat before unlocking session'
    assert 'self.session.lock().0.as_ref().ok_or(EIO)?.uat.new_vm' not in new_vm, \
        'new_user_vm must not hold session mutex across uat.new_vm()'

    # 2. start_drm initializes application_job; submit_application does not lazily construct it.
    start_drm = item(session, 'pub(crate) fn start_drm(')
    assert 'init_application_job' in start_drm, 'start_drm must pre-initialize application_job'
    submit_app = item(session, 'fn submit_application(')
    assert 'ApplicationJob::new' not in submit_app, 'submit_application must not lazily allocate ApplicationJob'

    # 3. G18Job offloads vm + vm_job teardown via cleanup::Deferred<JobMappingGuard>.
    g18_job = item(drm, 'struct G18Job {')
    assert 'cleanup::Deferred<JobMappingGuard>' in g18_job, 'G18Job must defer JobMappingGuard teardown'
    assert 'vm: mmu::Vm' not in g18_job and 'vm_job: Option<mmu::VmJobGuard>' not in g18_job, \
        'G18Job must not drop raw Vm or VmJobGuard inline on the job worker'
    submit = item(drm, 'fn submit(')
    assert 'cleanup::Deferred::new(JobMappingGuard' in submit, \
        'G18Queue::submit must pre-allocate Deferred<JobMappingGuard> before publication'

    # 4. Zero GFP_KERNEL on post-publication render / grow / alias functions.
    no_gfp_kernel = [
        ('ApplicationJob::grow_parameter_buffer', item(app_job, 'pub(crate) fn grow_parameter_buffer(')),
        ('ApplicationJob::prepare', item(app_job, 'pub(crate) fn prepare(')),
        ('ApplicationJob::encode_application', item(app_job, 'fn encode_application(')),
        ('ApplicationJob::application_policy', item(app_job, 'fn application_policy(')),
        ('G18GraphicsJob::encode', item(job, 'pub(crate) fn encode(')),
        ('G18GraphicsJob::encode_scratch_inputs', item(job, 'pub(crate) fn encode_scratch_inputs(')),
        ('G18GraphicsJob::encode_into_scratch', item(job, 'fn encode_into_scratch(')),
        ('G18ParameterBuffer::application_aliases', item(pb, 'pub(crate) fn application_aliases(')),
        ('G18ParameterBuffer::grow', item(pb, 'pub(crate) fn grow(')),
        ('G18UmaPoolMemory::application_aliases', item(pool_app, 'pub(crate) fn application_aliases(')),
    ]
    for name, body in no_gfp_kernel:
        assert 'GFP_KERNEL' not in body, f'{name} still calls GFP_KERNEL'

    # 5. ApplicationJob::prepare must not re-translate user IOVAs (already checked in admit_render).
    prep_body = item(app_job, 'pub(crate) fn prepare(')
    assert 'translate_iova' not in prep_body, 'ApplicationJob::prepare must not call translate_iova()'

    # 6. Post-publication page-table audit paths must use zero-allocation verify_pages_*.
    for name, body in [
        ('ApplicationJob::audit', item(app_job, 'pub(crate) fn audit(')),
        ('G18UmaPoolMemory::audit_render_mappings', item(pool_base, 'pub(crate) fn audit_render_mappings(')),
        ('G18ParameterBuffer::audit_job_mappings', item(pb_base, 'pub(crate) fn audit_job_mappings(')),
    ]:
        assert 'translate_pages' not in body, f'{name} still calls allocating translate_pages()'
        assert 'GFP_KERNEL' not in body, f'{name} still calls GFP_KERNEL'
        assert 'verify_pages_match' in body, f'{name} must use verify_pages_match()'

    # 7. G18ExecutionContext::rebind short-circuits on same VM before taking gpuvm.lock_inner().
    rebind_body = item(t8152, 'pub(crate) fn rebind(')
    assert 'if self.matches(vm)' in rebind_body and rebind_body.index('if self.matches(vm)') < rebind_body.index('lock_inner()'), \
        'G18ExecutionContext::rebind must short-circuit same-VM rebind before lock_inner()'

    # 8. Crashlog dump on the job worker must use GFP_NOWAIT (non-reclaiming).
    assert 'KVVec::from_elem(0u8, length, GFP_NOWAIT)' in boot_mod, \
        'g18/boot/mod.rs crashlog scan must use GFP_NOWAIT'
    assert 'KVVec::from_elem(0u8, length, GFP_KERNEL)' not in boot_mod, \
        'g18/boot/mod.rs crashlog scan must not use GFP_KERNEL'

    print('PASS source: session lock order, boot-time ApplicationJob init, Deferred JobMappingGuard, zero GFP_KERNEL on post-publication render/grow/alias/audit/crashlog paths, and lockless same-VM rebind/prepare')


def build(read):
    drm = read(DRM)
    session = read(SESSION)
    job = read(JOB)
    app_job = read(APP_JOB)
    pb = read(PB)
    pool_app = read(POOL_APP)
    t8152 = read(T8152)

    code = MODEL
    replacements = {
        '@@PB_ALIASES@@': item(pb, 'pub(crate) fn application_aliases('),
        '@@ENCODE_INTO_SCRATCH@@': item(job, 'fn encode_into_scratch('),
        '@@APP_JOB_STRUCT@@': item(app_job, 'pub(crate) struct ApplicationJob {'),
        '@@GROW_PB@@': item(app_job, 'pub(crate) fn grow_parameter_buffer('),
        '@@PREPARE@@': item(app_job, 'pub(crate) fn prepare('),
        '@@POOL_ALIASES@@': item(pool_app, 'pub(crate) fn application_aliases('),
        '@@NEW_USER_VM@@': item(session, 'fn new_user_vm('),
        '@@JOB_MAPPING_GUARD@@': item(drm, 'struct JobMappingGuard {'),
        '@@CONTEXT_REBIND@@': item(t8152, 'pub(crate) fn rebind('),
        '@@VERIFY_PAGES_MAPPED@@': item(t8152, 'pub(crate) fn verify_pages_mapped('),
        '@@VERIFY_PAGES_MATCH@@': item(t8152, 'pub(crate) fn verify_pages_match('),
    }
    for marker, snippet in replacements.items():
        assert marker in code, marker
        code = code.replace(marker, snippet)
    return code


MUTATIONS = {
    'new-user-vm-holds-session-lock': (
        SESSION,
        sub(
            '        let uat=self.session.lock().0.as_ref().ok_or(EIO)?.uat.clone();\n'
            '        uat.new_vm(id,kernel_range)?.with_t8152_lifetime()',
            '        self.session.lock().0.as_ref().ok_or(EIO)?.uat.new_vm(id,kernel_range)?.with_t8152_lifetime()',
        ),
    ),
    'lazy-application-job': (
        SESSION,
        sub(
            '        let job=self.application_job.as_mut().ok_or(EIO)?;',
            '        if self.application_job.is_none() {\n'
            '            self.application_job=Some(ApplicationJob::new(self.render_job.take().ok_or(EIO)?,&self.uat)?);\n'
            '        }\n'
            '        let job=self.application_job.as_mut().ok_or(EIO)?;',
        ),
    ),
    'inline-vm-job-drop': (
        DRM,
        sub(
            '    mapping: Option<crate::cleanup::Deferred<JobMappingGuard>>,',
            '    vm: mmu::Vm,\n    vm_job: Option<mmu::VmJobGuard>,',
        ),
    ),
    'job-mapping-guard-drop-order': (
        DRM,
        sub(
            'struct JobMappingGuard {\n    _vm_job: Option<mmu::VmJobGuard>,\n    vm: mmu::Vm,\n}',
            'struct JobMappingGuard {\n    vm: mmu::Vm,\n    _vm_job: Option<mmu::VmJobGuard>,\n}',
        ),
    ),
    'prepare-gfp-kernel': (
        APP_JOB,
        sub('self.user_aliases.push(alias,GFP_NOWAIT)?;', 'self.user_aliases.push(alias,GFP_KERNEL)?;'),
    ),
    'grow-gfp-kernel': (
        APP_JOB,
        sub('self.user_aliases.reserve(2,GFP_NOWAIT)?;', 'self.user_aliases.reserve(2,GFP_KERNEL)?;'),
    ),
    'pb-aliases-gfp-kernel': (
        PB,
        sub(
            'let mut aliases = KVec::with_capacity(9 + self.blocks.len() * 2, GFP_NOWAIT)?;',
            'let mut aliases = KVec::with_capacity(9 + self.blocks.len() * 2, GFP_KERNEL)?;',
        ),
    ),
    'pool-aliases-gfp-kernel': (
        POOL_APP,
        sub(
            'let mut aliases=KVec::with_capacity(self.directory.len()+1+self.scratch.len(),GFP_NOWAIT)?;',
            'let mut aliases=KVec::with_capacity(self.directory.len()+1+self.scratch.len(),GFP_KERNEL)?;',
        ),
    ),
    'encode-gfp-kernel': (
        JOB,
        sub(
            '        commands.fill(0);',
            '        let _ = KVec::<u8>::with_capacity(64, GFP_KERNEL)?;\n        commands.fill(0);',
        ),
    ),
    'rebind-locks-same-vm': (
        T8152,
        sub(
            '        if self.matches(vm) {\n            self.retract();\n            return Ok(());\n        }\n',
            '',
        ),
    ),
    'prepare-translates-iova': (
        APP_JOB,
        sub(
            '        self.job.signals.with_bytes_mut(',
            '        if render.vdm_base!=0 {vm.translate_iova(render.vdm_base)?;}\n        self.job.signals.with_bytes_mut(',
        ),
    ),
    'verify-pages-allocs': (
        T8152,
        sub(
            '        let mut a = [0u64; CHUNK];',
            '        let _ = KVec::<u64>::with_capacity(CHUNK, GFP_KERNEL)?;\n        let mut a = [0u64; CHUNK];',
        ),
    ),
    'audit-uses-translate-pages': (
        APP_JOB,
        sub(
            '            let count = self.storage.verify_pages_match(\n'
            '                target.iova(), self.job.vm(), target.iova(), target.logical_size,\n'
            '            )?;',
            '            let count = self.storage.translate_pages(target.iova(), target.logical_size)?.len();',
        ),
    ),
    'crashlog-gfp-kernel': (
        BOOT_MOD,
        sub(
            'match KVVec::from_elem(0u8, length, GFP_NOWAIT) {',
            'match KVVec::from_elem(0u8, length, GFP_KERNEL) {',
        ),
    ),
}


def run_model_only(read, out, tag, rustc):
    result = handoff.compile_run(build(read), out, tag, rustc)
    if result.returncode != 0:
        reason = next((l for l in (result.stderr + '\n' + result.stdout).splitlines()
                       if l and 'panicked at' not in l and 'note:' not in l), '')
        return False, reason.strip() or f'rc={result.returncode}'
    return True, result.stdout.strip()


def run_once(read, out, tag, rustc):
    try:
        source_checks(read)
    except AssertionError as exc:
        return False, f'source check failed: {exc}'
    return run_model_only(read, out, tag, rustc)


MODEL_MUTATIONS = {
    'new-user-vm-holds-session-lock',
    'job-mapping-guard-drop-order',
    'prepare-gfp-kernel',
    'grow-gfp-kernel',
    'pb-aliases-gfp-kernel',
    'pool-aliases-gfp-kernel',
    'encode-gfp-kernel',
    'rebind-locks-same-vm',
    'prepare-translates-iova',
    'verify-pages-allocs',
}


def main():
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument('--output', type=Path, help='Work directory (default: a temporary one)')
    p.add_argument('--rustc', default=os.environ.get('HOSTRUSTC') or os.environ.get('RUSTC', 'rustc'))
    p.add_argument('--mutations', action='store_true',
                   help='Also require every mutant to fail')
    a = p.parse_args()
    out = (a.output or Path(tempfile.mkdtemp(prefix='g18-post-pub-alloc-'))).resolve()
    out.mkdir(parents=True, exist_ok=True)
    rustc = [a.rustc]

    def tip(path):
        return (ROOT / path).read_text()

    ok, msg = run_once(tip, out, 'fixed', rustc)
    if not ok:
        sys.exit(f'FAIL fixed code: {msg}')
    print(msg)
    if not a.mutations:
        return

    killed = 0
    for name, (target_path, mutator) in MUTATIONS.items():
        def mutated(path, tp=target_path, m=mutator):
            text = tip(path)
            return m(text) if path == tp else text
        runner = run_model_only if name in MODEL_MUTATIONS else run_once
        ok, reason = runner(mutated, out, 'mutant-' + name, rustc)
        if ok:
            sys.exit(f'FAIL mutant {name} survived!')
        print(f'PASS mutant killed: {name}: {reason}')
        killed += 1
    print(f'PASS {killed}/{len(MUTATIONS)} mutants killed')


if __name__ == '__main__':
    main()
