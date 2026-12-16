#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Compile the actual M4 resource allocators against a CPU-only allocation recorder."""
from common import kernel_root, output_dir, rustc
from pathlib import Path
from re import M, S, match, search
import argparse
import hashlib
import json
import os
import re
import subprocess
import tempfile

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--output', type=Path)
args = parser.parse_args()
root = kernel_root()
out = args.output or output_dir()
out.mkdir(parents=True, exist_ok=True)
def item(text, declaration):
    start = text.index(declaration)
    at = text.index('{', start)
    depth = 1
    end = at + 1
    while depth:
        depth += (text[end] == '{') - (text[end] == '}')
        end += 1
    return text[start:end]

def module(text, name):
    return item(text, 'pub(crate) mod ' + name + ' {')

hw = (root/'drivers/gpu/drm/asahi/g16/hw.rs').read_text()
production = root/'drivers/gpu/drm/asahi/g16'
graph_source = (production/'graph.rs').read_text()
# Qualified J713 noncached read/write leaf attributes, pinned independently
# of the production allocator and page-table implementation.
private_rw = 0x00c0000000000c8b
source = r'''
#![allow(dead_code, unused_imports, private_interfaces)]
extern crate self as kernel;
#[path = "__ROOT__/../rt_scs.rs"]
mod rt_scs;
#[derive(Copy,Clone,Debug,Eq,PartialEq)] pub struct Error(i32);
pub const EINVAL:Error=Error(22); pub const EAGAIN:Error=Error(11); pub const E2BIG:Error=Error(7);
pub const EBUSY:Error=Error(16); pub const EOVERFLOW:Error=Error(75); pub const EIO:Error=Error(5);
pub const ENOMEM:Error=Error(12); pub const ENOSPC:Error=Error(28);
pub const ETIMEDOUT:Error=Error(110);pub const ERESTARTSYS:Error=Error(512);
pub const GFP_KERNEL:u32=0;
pub type Result<T=()> = std::result::Result<T,Error>;
macro_rules! init { ($($tt:tt)*) => { $($tt)* }; }
pub mod prelude {pub use crate::{Result,KVec,KBox,GFP_KERNEL,EINVAL,EAGAIN,E2BIG,EBUSY,EOVERFLOW,EIO,ENOMEM,ENOSPC,ETIMEDOUT,ERESTARTSYS};}
std::thread_local!{
    pub static FAIL_KBOX_UNINIT:std::cell::Cell<bool>=const{std::cell::Cell::new(false)};
    pub static FAIL_KVEC_RESERVE:std::cell::Cell<bool>=const{std::cell::Cell::new(false)};
    pub static FAIL_UNIQUE_ARC_UNINIT:std::cell::Cell<u32>=const{std::cell::Cell::new(0)};
    pub static FAIL_ARC_NEW:std::cell::Cell<bool>=const{std::cell::Cell::new(false)};
    pub static ON_ARC_NEW_OOM:std::cell::RefCell<Option<Box<dyn FnOnce()>>>=const{std::cell::RefCell::new(None)};
}
pub struct KBox<T>(Box<T>);
impl<T>KBox<T>{
    pub fn new(x:T,_:u32)->Result<Self>{Ok(Self(Box::new(x)))}
    pub fn init(x:T,_:u32)->Result<Self>{Ok(Self(Box::new(x)))}
    pub fn new_uninit(_:u32)->Result<KBox<core::mem::MaybeUninit<T>>>{
        if FAIL_KBOX_UNINIT.with(|f|f.replace(false)){return Err(ENOMEM);}
        Ok(KBox(Box::new(core::mem::MaybeUninit::uninit())))
    }
    pub fn write(mut b:KBox<core::mem::MaybeUninit<T>>,x:T)->Self{
        b.0.write(x);
        // SAFETY: `write` just initialized `b.0`.
        Self(unsafe{Box::from_raw(Box::into_raw(b.0).cast::<T>())})
    }
}
impl<T>KBox<core::mem::MaybeUninit<T>>{
    pub unsafe fn assume_init(self)->KBox<T>{
        KBox(unsafe{Box::from_raw(Box::into_raw(self.0).cast::<T>())})
    }
}
impl<T>std::ops::Deref for KBox<T>{type Target=T;fn deref(&self)->&T{&self.0}}
impl<T>std::ops::DerefMut for KBox<T>{fn deref_mut(&mut self)->&mut T{&mut self.0}}
pub struct KVec<T>(Vec<T>);
impl<T>KVec<T>{
    pub fn new()->Self{Self(Vec::new())}
    pub fn with_capacity(n:usize,_:u32)->Result<Self>{Ok(Self(Vec::with_capacity(n)))}
    pub fn reserve(&mut self,n:usize,_:u32)->Result{
        if FAIL_KVEC_RESERVE.with(|f|f.replace(false)){return Err(ENOMEM);}
        self.0.reserve(n);
        Ok(())
    }
    pub fn push(&mut self,x:T,_:u32)->Result{self.0.push(x);Ok(())}
    pub fn push_within_capacity(&mut self,x:T)->std::result::Result<(),T>{
        if self.0.len()==self.0.capacity(){return Err(x);}
        self.0.push(x);
        Ok(())
    }
}
impl<T>std::ops::Deref for KVec<T>{type Target=Vec<T>;fn deref(&self)->&Vec<T>{&self.0}}
impl<T>std::ops::DerefMut for KVec<T>{fn deref_mut(&mut self)->&mut Vec<T>{&mut self.0}}
pub mod time {pub fn msecs_to_jiffies(n:u32)->u64{n as u64}}
pub mod sync {
    pub struct Mutex<T>(std::sync::Mutex<T>);
    pub struct Guard<'a,T>(Option<std::sync::MutexGuard<'a,T>>);
    impl<T>Mutex<T>{pub fn new(v:T)->Self{Self(std::sync::Mutex::new(v))}pub fn lock(&self)->Guard<'_,T>{Guard(Some(self.0.lock().unwrap()))}}
    impl<T>std::ops::Deref for Guard<'_,T>{type Target=T;fn deref(&self)->&T{self.0.as_ref().unwrap()}}
    impl<T>std::ops::DerefMut for Guard<'_,T>{fn deref_mut(&mut self)->&mut T{self.0.as_mut().unwrap()}}
    std::thread_local!{pub static FORCED_WAIT:std::cell::Cell<u8>=const{std::cell::Cell::new(0)};}
    pub enum CondVarTimeoutResult{Woken{jiffies:u64},Timeout,Signal{jiffies:u64}}
    pub struct CondVar(std::sync::Condvar);
    impl CondVar{pub fn new()->Self{Self(std::sync::Condvar::new())}pub fn notify_all(&self){self.0.notify_all()}
      pub fn wait_interruptible_timeout<T>(&self,g:&mut Guard<'_,T>,ms:u64)->CondVarTimeoutResult{
        match FORCED_WAIT.with(|v|v.replace(0)){1=>return CondVarTimeoutResult::Timeout,2=>return CondVarTimeoutResult::Signal{jiffies:ms},_=>{}}
        let start=std::time::Instant::now();let(v,t)=self.0.wait_timeout(g.0.take().unwrap(),std::time::Duration::from_millis(ms)).unwrap();g.0=Some(v);
        if t.timed_out(){CondVarTimeoutResult::Timeout}else{CondVarTimeoutResult::Woken{jiffies:ms.saturating_sub(start.elapsed().as_millis() as u64)}}
      }
    }

    pub struct Arc<T>{inner:std::sync::Arc<T>}
    impl<T>Arc<T>{
        pub fn new(v:T,_:u32)->crate::Result<Self>{
            if crate::FAIL_ARC_NEW.with(|f|f.replace(false)){
                drop(v);
                if let Some(hook)=crate::ON_ARC_NEW_OOM.with(|h|h.borrow_mut().take()){
                    hook();
                }
                return Err(crate::ENOMEM);
            }
            Ok(Self{inner:std::sync::Arc::new(v)})
        }
        pub fn strong_count(v:&Self)->usize{std::sync::Arc::strong_count(&v.inner)}
        pub fn ptr_eq(a:&Self,b:&Self)->bool{std::sync::Arc::ptr_eq(&a.inner,&b.inner)}
    }
    impl<T>Clone for Arc<T>{fn clone(&self)->Self{Self{inner:self.inner.clone()}}}
    impl<T>std::ops::Deref for Arc<T>{type Target=T;fn deref(&self)->&T{&self.inner}}
    pub struct UniqueArc<T>(core::mem::MaybeUninit<T>);
    pub struct InitUniqueArc<T>(T);
    impl<T>UniqueArc<T>{
        pub fn new_uninit(_:u32)->crate::Result<Self>{
            let fail=crate::FAIL_UNIQUE_ARC_UNINIT.with(|c|{
                let n=c.get();
                if n==1{c.set(0);true}else if n>1{c.set(n-1);false}else{false}
            });
            if fail{return Err(crate::ENOMEM);}
            Ok(Self(core::mem::MaybeUninit::uninit()))
        }
        pub fn write(self,v:T)->InitUniqueArc<T>{InitUniqueArc(v)}
    }
    impl<T>From<InitUniqueArc<T>>for Arc<T>{fn from(v:InitUniqueArc<T>)->Self{Self{inner:std::sync::Arc::new(v.0)}}}
    pub struct SetOnce<T>(std::sync::OnceLock<T>);
    impl<T>SetOnce<T>{pub fn new()->Self{Self(std::sync::OnceLock::new())}pub fn as_ref(&self)->Option<&T>{self.0.get()}pub fn populate(&self,v:T)->bool{self.0.set(v).is_ok()}}
    pub mod aref {pub struct ARef<T>(T);impl From<&crate::device::Device>for ARef<crate::device::Device>{fn from(v:&crate::device::Device)->Self{Self(v.clone())}}}
}
pub mod mmu {
    pub type Vm = crate::g16::vm::MockVm;
    #[derive(Clone)]
    pub struct VmBind{pub live:std::sync::Arc<std::sync::atomic::AtomicU32>,pub released:std::sync::Arc<std::sync::atomic::AtomicBool>}
    impl Drop for VmBind{fn drop(&mut self){use std::sync::atomic::Ordering;assert_eq!(self.live.load(Ordering::Acquire),1);self.released.store(true,Ordering::Release);}}
}
pub mod cleanup {pub struct Deferred<T>(T);impl<T>Deferred<T>{pub fn new(v:T)->crate::Result<Self>{Ok(Self(v))}}impl<T>std::ops::Deref for Deferred<T>{type Target=T;fn deref(&self)->&T{&self.0}}}
pub mod memacct {
    __HEADROOM__
}
pub mod device {#[derive(Clone)]pub struct Device;impl AsRef<Device> for Device {fn as_ref(&self)->&Device{self}}}
pub mod driver {pub struct AsahiDrmDevice(pub crate::device::Device);impl AsRef<crate::device::Device>for AsahiDrmDevice{fn as_ref(&self)->&crate::device::Device{&self.0}}}
pub mod g16 {
    pub mod hw {__HW__}
    pub mod fw {
        #[path="__ROOT__/fw/buffer.rs"]pub mod buffer;
        #[path="__ROOT__/fw/graph.rs"]pub mod graph;
        #[path="__ROOT__/fw/work.rs"]pub mod work;
    }
    pub mod object {
        use crate::*;use crate::sync::Arc;
        #[derive(Copy,Clone,Debug,Eq,PartialEq)]pub enum Class{Shared,Fw,FwCached,SharedCached,FwCoherent,Mmio}
        pub enum Placement{Anywhere}
        pub struct Request{pub size:usize,pub class:Class,pub placement:Placement,pub offset:usize,pub client:Option<(u64,u64)>,pub lower:Option<u64>,pub cpu:bool}
        pub struct FwObject{pub class:Class,pub client_leaf:Option<u64>,pub va:u64,pub gva:Option<u64>,pub lower_gva:Option<u64>,pub lower_leaf:Option<u64>,pub size:usize,pub mapped:usize,pub offset:usize,pub data:std::sync::Arc<std::sync::Mutex<Vec<u8>>>,pub fills:std::sync::Mutex<Vec<(usize,usize)>>,pub fail_fill:std::sync::atomic::AtomicBool,pub write_bytes:std::sync::atomic::AtomicUsize,pub reads:std::sync::atomic::AtomicUsize}
        impl FwObject{
            pub fn view(o:&Arc<Self>,offset:usize,size:usize)->Result<Arc<Self>>{Arc::new(Self{class:o.class,client_leaf:None,va:o.va+offset as u64,gva:None,lower_gva:None,lower_leaf:None,size,mapped:o.mapped,offset:o.offset+offset,data:o.data.clone(),fills:std::sync::Mutex::new(Vec::new()),fail_fill:std::sync::atomic::AtomicBool::new(false),write_bytes:std::sync::atomic::AtomicUsize::new(0),reads:std::sync::atomic::AtomicUsize::new(0)},0)}
            pub fn write(&self,o:usize,b:&[u8])->Result{self.write_bytes.fetch_add(b.len(),std::sync::atomic::Ordering::Relaxed);let mut d=self.data.lock().unwrap();d[self.offset+o..self.offset+o+b.len()].copy_from_slice(b);Ok(())}
            pub fn sync_for_cpu(&self,_o:usize,_n:usize)->Result{Ok(())}
            pub fn fill(&self,o:usize,v:u8,n:usize)->Result{if self.fail_fill.swap(false,std::sync::atomic::Ordering::Relaxed){return Err(EIO);}self.fills.lock().unwrap().push((o,n));let mut d=self.data.lock().unwrap();d[self.offset+o..self.offset+o+n].fill(v);Ok(())}
            pub fn w32(&self,o:usize,v:u32)->Result{self.write(o,&v.to_le_bytes())}
            pub fn w64(&self,o:usize,v:u64)->Result{self.write(o,&v.to_le_bytes())}
            pub fn r32(&self,o:usize)->Result<u32>{self.reads.fetch_add(1,std::sync::atomic::Ordering::Relaxed);let d=self.data.lock().unwrap();Ok(u32::from_le_bytes(d[self.offset+o..self.offset+o+4].try_into().unwrap()))}
            pub fn r64(&self,o:usize)->Result<u64>{self.reads.fetch_add(1,std::sync::atomic::Ordering::Relaxed);let d=self.data.lock().unwrap();Ok(u64::from_le_bytes(d[self.offset+o..self.offset+o+8].try_into().unwrap()))}
            pub fn snapshot(&self)->Vec<u8>{self.data.lock().unwrap().clone()}
        }
        pub struct FwLease(pub crate::cleanup::Deferred<Objects>);
        impl FwLease {
            pub fn new(mut objects: Objects) -> Result<Arc<Self>> {
                objects.finish_private()?;
                Arc::new(Self(crate::cleanup::Deferred::new(objects)?), 0)
            }
        }
        pub struct Factory { pub wide_render_scs: bool }
        #[allow(non_upper_case_globals)]
        pub const Factory: Factory = Factory { wide_render_scs: false };
        std::thread_local!{
            pub static RENDER_UMA_POOL: std::cell::RefCell<Option<Arc<super::resources::RenderUmaPool>>> = const { std::cell::RefCell::new(None) };
            pub static PB_RECORD_POOL: std::cell::RefCell<Option<Arc<super::resources::PbRecordPool>>> = const { std::cell::RefCell::new(None) };
            pub static NEXT_PERSISTENT_WINDOW: std::cell::RefCell<Option<Arc<crate::sync::Mutex<Window>>>> = const { std::cell::RefCell::new(None) };
            pub static FAIL_FW_ALLOC: std::cell::Cell<u32> = const { std::cell::Cell::new(0) };
        }
        impl Factory{
            pub fn compute_layout(&self)->&'static super::fw::work::compute::Layout{&super::fw::work::compute::V26B123}
            pub fn objects(&self,_:&super::vm::MockVm)->Objects{Objects::new()}
            pub fn objects_into(&self,vm:&super::vm::MockVm,dst:&mut core::mem::MaybeUninit<Objects>){dst.write(self.objects(vm));}
            pub fn fw_objects(&self)->Objects{Objects::new()}
            pub fn persistent_objects(&self)->Objects{
                if let Some(w)=NEXT_PERSISTENT_WINDOW.with(|nw|nw.borrow_mut().take()){
                    Objects::with_window(true,w)
                }else{
                    Objects::persistent()
                }
            }
            pub fn persistent_objects_probe(&self)->Objects{Objects::persistent()}
            pub fn render_uma_pool(&self)->Arc<super::resources::RenderUmaPool>{
                RENDER_UMA_POOL.with(|p|{
                    let mut p = p.borrow_mut();
                    p.get_or_insert_with(||super::resources::RenderUmaPool::new().unwrap()).clone()
                })
            }
            pub fn pb_record_pool(&self)->Arc<super::resources::PbRecordPool>{
                PB_RECORD_POOL.with(|p|{
                    let mut p = p.borrow_mut();
                    p.get_or_insert_with(||super::resources::PbRecordPool::new().unwrap()).clone()
                })
            }
            // resources::ComputeCmds::uma_records: two FwCoherent records per hardware UMA slot,
            // allocated once per test thread from the never-dropped allocator.
            pub fn compute_uma_records(&self,k:usize)->Result<[Arc<FwObject>;crate::g16::slots::UMA_RECORDS]>{
                if let Some(r)=UMA_RECORD_SETS.with(|p|p.borrow().iter().find(|e|e.0==k).map(|e|e.1.clone())){return Ok(r);}
                let r=PERSISTENT.with(|p|{
                    let mut p=p.borrow_mut();let o=p.get_or_insert_with(Objects::persistent);
                    let mut rec=||crate::g16::graph::alloc(o,crate::g16::fw::work::compute::DESCRIPTOR_SIZE,Class::FwCoherent,None,0,false);
                    Ok::<_,crate::Error>([rec()?,rec()?])
                })?;
                UMA_RECORD_SETS.with(|p|p.borrow_mut().push((k,r.clone())));Ok(r)
            }
        }
        pub static NEXT_VA: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0xfffffc2001000000);
        std::thread_local!{pub static ALL_OBJECTS:std::cell::RefCell<Vec<Arc<FwObject>>>=const{std::cell::RefCell::new(Vec::new())};}
        pub struct Window {
            pub fail_once: std::sync::atomic::AtomicBool,
            pub calls: std::sync::atomic::AtomicUsize,
            pub ranges: std::sync::Mutex<Vec<core::ops::Range<u64>>>,
        }
        impl Window {
            pub fn new() -> Self {
                Self {
                    fail_once: std::sync::atomic::AtomicBool::new(false),
                    calls: std::sync::atomic::AtomicUsize::new(0),
                    ranges: std::sync::Mutex::new(Vec::new()),
                }
            }
            pub fn sync_range(&self, _uat: &(), range: core::ops::Range<u64>) -> Result {
                self.calls.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                self.ranges.lock().unwrap().push(range);
                if self.fail_once.swap(false, std::sync::atomic::Ordering::AcqRel) {
                    return Err(EIO);
                }
                Ok(())
            }
        }
        pub struct Private {
            pub pending: Option<core::ops::Range<u64>>,
        }
        pub struct Objects{pub objects:Vec<Arc<FwObject>>,pub client_maps:Vec<u64>,pub persistent:bool,pub uat:(),pub window:Arc<crate::sync::Mutex<Window>>,pub private:Option<Private>}
        // Device-lifetime render and compute command records, per test thread (the production
        // tables are resources::RenderCmds and resources::ComputeCmds): one never-dropped
        // allocator owns them.
        std::thread_local!{
            pub static PERSISTENT:std::cell::RefCell<Option<Objects>>=const{std::cell::RefCell::new(None)};
            pub static PASS_CMDS:std::cell::RefCell<Vec<(u64,crate::g16::slots::PassCmds)>>=const{std::cell::RefCell::new(Vec::new())};
            pub static UNIT_CMDS:std::cell::RefCell<Vec<(u64,crate::g16::slots::UnitCmds)>>=const{std::cell::RefCell::new(Vec::new())};
            pub static UMA_RECORD_SETS:std::cell::RefCell<Vec<(usize,[Arc<FwObject>;crate::g16::slots::UMA_RECORDS])>>=const{std::cell::RefCell::new(Vec::new())};
            pub static ACTIVE_CLIENT_MAPS:std::cell::RefCell<Vec<u64>>=const{std::cell::RefCell::new(Vec::new())};
            pub static ON_OBJECTS_DROP:std::cell::RefCell<Option<Box<dyn FnMut(&[u64])>>>=const{std::cell::RefCell::new(None)};
            pub static FAIL_CLIENT_MAP:std::cell::Cell<bool>=const{std::cell::Cell::new(false)};
        }
        impl Drop for Objects{
            fn drop(&mut self){
                if !self.client_maps.is_empty(){
                    ACTIVE_CLIENT_MAPS.with(|m|{
                        let mut m=m.borrow_mut();
                        for gva in &self.client_maps{
                            let pos=m.iter().position(|x|x==gva).expect("client_map must be active at drop");
                            m.swap_remove(pos);
                        }
                    });
                    ON_OBJECTS_DROP.with(|h|{
                        if let Some(cb)=h.borrow_mut().as_mut(){
                            cb(&self.client_maps);
                        }
                    });
                }
            }
        }
        pub fn test_cmds(k:u64)->crate::g16::slots::PassCmds{
            if let Some(c)=PASS_CMDS.with(|p|p.borrow().iter().find(|e|e.0==k).map(|e|e.1.clone())){return c;}
            let c=PERSISTENT.with(|p|{let mut p=p.borrow_mut();crate::g16::slots::PassCmds::new(p.get_or_insert_with(Objects::persistent),k).unwrap()});
            PASS_CMDS.with(|p|p.borrow_mut().push((k,c.clone())));c
        }
        pub fn test_unit_cmds(k:u64)->crate::g16::slots::UnitCmds{
            if let Some(c)=UNIT_CMDS.with(|p|p.borrow().iter().find(|e|e.0==k).map(|e|e.1.clone())){return c;}
            let c=PERSISTENT.with(|p|{let mut p=p.borrow_mut();crate::g16::slots::UnitCmds::new(p.get_or_insert_with(Objects::persistent),k).unwrap()});
            UNIT_CMDS.with(|p|p.borrow_mut().push((k,c.clone())));c
        }
        impl Objects{
            pub fn new()->Self{Self::with_window(false,Arc::new(crate::sync::Mutex::new(Window::new()),0).unwrap())}
            pub fn persistent()->Self{Self::with_window(true,Arc::new(crate::sync::Mutex::new(Window::new()),0).unwrap())}
            pub fn with_window(persistent:bool,window:Arc<crate::sync::Mutex<Window>>)->Self{Self{objects:vec![],client_maps:vec![],persistent,uat:(),window,private:Some(Private{pending:None})}}
            __FINISH_PRIVATE__
            pub fn map_client_at(&mut self,object:&Arc<FwObject>,gva:u64)->Result{
                if FAIL_CLIENT_MAP.with(|f|f.replace(false)){return Err(ENOMEM);}
                if object.class==Class::FwCoherent||object.offset!=0{return Err(EINVAL);}
                let bytes=object.mapped;
                if bytes==0||bytes&0x3fff!=0||gva&0x3fff!=0{return Err(EINVAL);}
                let end=gva.checked_add(bytes as u64).and_then(|e|e.checked_add(super::hw::PAGE)).ok_or(EOVERFLOW)?;
                if gva<super::hw::client::DYNAMIC.start||end>super::hw::client::DYNAMIC.end{return Err(EINVAL);}
                ACTIVE_CLIENT_MAPS.with(|m|{
                    let mut m=m.borrow_mut();
                    assert!(!m.contains(&gva),"duplicate live client mapping at {gva:#x}");
                    m.push(gva);
                });
                self.client_maps.push(gva);
                Ok(())
            }
            pub fn alloc_dynamic_client(&mut self,size:usize)->Result<Arc<FwObject>>{self.alloc(Request{size,class:Class::Shared,placement:Placement::Anywhere,offset:0,client:Some((0x7040000000,super::hw::pte::LEAF_NC)),lower:None,cpu:true})}
            pub fn alloc(&mut self,r:Request)->Result<Arc<FwObject>>{let fail=FAIL_FW_ALLOC.with(|c|{let n=c.get();if n==1{c.set(0);true}else if n>1{c.set(n-1);false}else{false}});if fail{return Err(ENOMEM);}if r.class==Class::FwCoherent&&(!self.persistent||r.client.is_some()){return Err(EINVAL);}let bytes=(r.size+r.offset+0x3fff)&!0x3fff;let va=NEXT_VA.fetch_add(bytes as u64+0x4000,std::sync::atomic::Ordering::Relaxed);let x=Arc::new(FwObject{class:r.class,client_leaf:r.client.map(|c|c.1),va:va+r.offset as u64,gva:r.client.map(|c|c.0+r.offset as u64),lower_gva:r.lower.map(|g|g+r.offset as u64),lower_leaf:r.lower.map(|_|super::hw::pte::LOWER),size:r.size,mapped:bytes,offset:r.offset,data:std::sync::Arc::new(std::sync::Mutex::new(if r.cpu{vec![0;bytes]}else{vec![]})),fills:std::sync::Mutex::new(Vec::new()),fail_fill:std::sync::atomic::AtomicBool::new(false),write_bytes:std::sync::atomic::AtomicUsize::new(0),reads:std::sync::atomic::AtomicUsize::new(0)},0)?;if let Some(p)=self.private.as_mut(){let end=va+bytes as u64;p.pending=Some(match p.pending.take(){Some(range)=>range.start.min(va)..range.end.max(end),None=>va..end});}self.objects.push(x.clone());ALL_OBJECTS.with(|a|a.borrow_mut().push(x.clone()));Ok(x)}
        }
    }
    pub mod graph {
        use crate::*;use crate::sync::Arc;use super::object::*;
        use super::fw::graph::{self, job_list, notifier_page, qinfo, qstate, sched_ctx};
        use super::hw::{pte, sizes, tuning};
        #[derive(Copy, Clone)]
        pub(crate) struct FwAbi;
        impl FwAbi {
            pub(crate) fn qinfo(self) -> &'static graph::qinfo::Layout {
                &graph::qinfo::V25G83
            }
        }
        __CLIENT__
        __CMD_CLASSES__
        __ALLOC__
        __ALLOC_WORK__
        __GRAPH_TYPES__
    }
    pub mod encode {
        pub struct Geometry{pub tpc_bytes:u64,pub tilemap_bytes:u64}
        pub struct PassRefs{pub ta_work:u64,pub ta_work_gva:u64,pub fs_work:u64,pub fs_work_gva:u64,pub ta_seq:u64,pub fs_seq:u64,pub scene:u64,pub tpc_gva:u64,pub tilemap_gva:u64,pub heap_gva:u64,pub scene_user_gva:u64,pub scene_list:u64,pub pre_gva:[u64;3],pub fs_scratch_gva:u64,pub aux_gva:u64,pub its:u64,pub ta_scratch:u64,pub tpc_fw:u64,pub scratch_fw:u64}
    }
    pub mod vm {
        use crate::{mmu,sync::Arc};
        use core::sync::atomic::{AtomicBool,Ordering};
        use super::resources::reservations::Cache;
        pub struct MockVm {
            closed: AtomicBool,
            unpublished: AtomicBool,
            cache: Option<Arc<Cache>>,
            _live: Option<Arc<LiveToken>>,
        }
        impl MockVm{
            pub fn new() -> Self {
                Self {
                    closed: AtomicBool::new(false),
                    unpublished: AtomicBool::new(false),
                    cache: None,
                    _live: None,
                }
            }
            pub fn tracked(cache: Arc<Cache>) -> (Self, std::sync::Arc<AtomicBool>) {
                let live = std::sync::Arc::new(std::sync::atomic::AtomicU32::new(1));
                let released = std::sync::Arc::new(AtomicBool::new(false));
                let registry = Arc::new(Registry { live: live.clone() }, 0).unwrap();
                let bind = mmu::VmBind { live, released: released.clone() };
                let token = Arc::new(LiveToken { registry, bind: Some(bind), _place: Arc::new(FilePlace, 0).unwrap(), process: 0 }, 0).unwrap();
                (Self { cache: Some(cache), _live: Some(token), ..Self::new() }, released)
            }
            pub fn is_closed(&self)->bool{self.closed.load(Ordering::Acquire)}
            pub fn close(&self){self.closed.store(true,Ordering::Release);}
            // Accepted renders still unpublished (the VM cache's standby reservations).
            pub fn set_unpublished(&self,v:bool){self.unpublished.store(v,Ordering::Release);}
        }
        pub struct VmState{pub id:u64,pub slot:u32,pub generation:u8,pub vm:MockVm}
        impl VmState {
            pub fn renders_unpublished(&self) -> bool {
                self.vm.unpublished.load(Ordering::Acquire)
                    || self.vm.cache.as_ref().is_some_and(|cache| cache.renders_unpublished())
            }
        }
        pub struct Registry{pub live:std::sync::Arc<std::sync::atomic::AtomicU32>}impl Registry{fn release(&self,_process:usize){self.live.fetch_sub(1,Ordering::AcqRel);}}
        pub struct FilePlace;
        __LIVE_TOKEN__
        __LIVE_DROP__
        // A VM's live token charged to one file's admission count `live`.
        pub fn test_live_token_in(live: &std::sync::Arc<std::sync::atomic::AtomicU32>) -> (mmu::VmBind, Arc<LiveToken>, std::sync::Arc<AtomicBool>) {
            live.fetch_add(1, Ordering::AcqRel);
            let released = std::sync::Arc::new(AtomicBool::new(false));
            let registry = Arc::new(Registry { live: live.clone() }, 0).unwrap();
            let bind = mmu::VmBind { live: live.clone(), released: released.clone() };
            let token = Arc::new(LiveToken { registry, bind: Some(bind.clone()), _place: Arc::new(FilePlace, 0).unwrap(), process: 0 }, 0).unwrap();
            (bind, token, released)
        }
        pub fn test_live_token() -> (mmu::VmBind, Arc<LiveToken>, std::sync::Arc<AtomicBool>) {
            let live = std::sync::Arc::new(std::sync::atomic::AtomicU32::new(1));
            let released = std::sync::Arc::new(AtomicBool::new(false));
            let registry = Arc::new(Registry { live: live.clone() }, 0).unwrap();
            let bind = mmu::VmBind { live, released: released.clone() };
            let token = Arc::new(LiveToken { registry, bind: Some(bind.clone()), _place: Arc::new(FilePlace, 0).unwrap(), process: 0 }, 0).unwrap();
            (bind, token, released)
        }
        #[test]fn accounting_outlives_deferred_arenas_and_releases_binding_first(){
            use std::sync::atomic::{AtomicU32,AtomicBool};
            let count=std::sync::Arc::new(AtomicU32::new(1));let released=std::sync::Arc::new(AtomicBool::new(false));
            let registry=Arc::new(Registry{live:count.clone()},0).unwrap();
            let token=Arc::new(LiveToken{registry,_place:Arc::new(FilePlace,0).unwrap(),process:0,bind:Some(mmu::VmBind{live:count.clone(),released:released.clone()})},0).unwrap();
            let deferred_arena=token.clone();drop(token);
            assert_eq!(count.load(Ordering::Acquire),1);assert!(!released.load(Ordering::Acquire));
            drop(deferred_arena);assert!(released.load(Ordering::Acquire));assert_eq!(count.load(Ordering::Acquire),0);
        }
    }
    pub mod resources {
        use core::sync::atomic::{AtomicBool,AtomicU32,AtomicU64,Ordering};use crate::*;
        use crate::sync::{Arc,UniqueArc};
        use super::object::{Factory,FwObject,Objects};
        __RENDER_PB_POOLS__
        __UMA_POOL_TYPES__
        impl UmaPoolState {
            pub(crate) fn new(pool_va: u64, pieces: UmaPieces) -> Result<Arc<Self>> {
                Arc::new(Self {
                    pool_va,
                    backed: AtomicU32::new(super::pools::uma_shrink::FULL_PAGES),
                    pieces: crate::sync::Mutex::new(pieces),
                }, 0)
            }
        }
        use super::slots::Placement;
        use super::engine;
        __SHARED_COMPUTE_UMA__
        __COMPUTE_UMA_OCCUPANCY__
        pub struct PassDirty<'a>{pub tpc:&'a AtomicU64,pub tilemap:&'a AtomicU64,pub tilemap_last:&'a AtomicU64,pub tilemap_clean:&'a AtomicU64,pub heap:&'a AtomicU64,pub ct_meta:&'a AtomicU64}
        pub struct ComputeArena{pub compute:KVec<super::slots::ComputeSlot>,pub render:Option<crate::sync::Arc<RenderArena>>,pub hw_slots:Option<[usize;super::hw::sizes::SCS_COMPUTE_UNITS]>,pub shared_uma:Option<crate::sync::Arc<SharedComputeUma>>}
        // A job's compute units; here one arena.
        pub type Prepared=ComputeArena;
        #[derive(Clone)]
        pub enum PassOwnerArena{Base(crate::sync::Arc<RenderArena>)}
        pub struct PoolExtArena;
        #[derive(Clone)]
        pub enum PbOwnerArena{Base(crate::sync::Arc<RenderArena>),Ext(crate::sync::Arc<RenderArena>,crate::sync::Arc<PoolExtArena>)}
        impl PassOwnerArena{
            pub fn pass_and_dirty(&self,k:usize)->Option<(&super::slots::PassSlot,PassDirty<'_>)>{
                match self{Self::Base(a)=>Some((a.passes.get(k)?,PassDirty{tpc:a.tpc_dirty.get(k)?,tilemap:a.tilemap_dirty.get(k)?,tilemap_last:a.tilemap_last.get(k)?,tilemap_clean:a.tilemap_clean.get(k)?,heap:a.heap_dirty.get(k)?,ct_meta:a.ct_meta_dirty.get(k)?}))}
            }
        }
        std::thread_local!{
            pub static COMPUTE_OWNER_ARENA:std::cell::RefCell<
                Option<crate::sync::Arc<ComputeArena>>,
            >=const{std::cell::RefCell::new(None)};
            pub static COMPUTE_OWNER_ARENAS:std::cell::RefCell<
                Option<Vec<crate::sync::Arc<ComputeArena>>>,
            >=const{std::cell::RefCell::new(None)};
        }
        impl ComputeArena{
            pub fn compute_units(&self)->Result<usize>{Ok(self.compute.len())}
            pub fn compute_slot_mask(&self)->Result<u64>{
                if let Some(slots)=self.hw_slots {
                    let mut mask=0u64;
                    for slot in slots { mask |= 1u64 << slot; }
                    return Ok(mask);
                }
                let n=self.compute.len().min(super::hw::sizes::COMPUTE_UNITS);
                Ok(if n>=64 { u64::MAX } else { (1u64 << n) - 1 })
            }
            pub fn compute_unit(&self,k:usize)->Result<&super::slots::ComputeSlot>{
                if let Some(slots)=self.hw_slots {
                    let local=slots.iter().position(|&s|s==k).ok_or(EINVAL)?;
                    return self.compute.get(local).ok_or(EINVAL);
                }
                self.compute.get(k).ok_or(EINVAL)
            }
            pub fn compute_arena(&self,k:usize)->Option<crate::sync::Arc<ComputeArena>>{
                let idx=if let Some(slots)=self.hw_slots {
                    slots.iter().position(|&s|s==k)?
                } else { k };
                COMPUTE_OWNER_ARENAS
                    .with(|a|a.borrow().as_ref().and_then(|v|v.get(idx).cloned()))
                    .or_else(||COMPUTE_OWNER_ARENA.with(|a|a.borrow().clone()))
            }
            pub fn shared_compute_uma(&self)->Option<&crate::sync::Arc<SharedComputeUma>>{
                self.shared_uma.as_ref()
            }
            __COMPUTE_UMA_MASK__
            pub fn compute_uma_slot_for(&self,k:usize)->Option<usize>{
                if let Some(u)=&self.shared_uma {
                    Some(u.uma_slot_idx)
                } else {
                    self.compute_unit(k)
                        .ok()
                        .and_then(|u|u.private_uma.as_ref())
                        .map(|u|u.uma_slot_idx())
                }
            }
            pub fn render_arena(&self)->Option<crate::sync::Arc<RenderArena>>{self.render.clone()}
            pub fn render_passes(&self)->Result<usize>{self.render.as_deref().map(|r|r.passes.len()).ok_or(EINVAL)}
            pub fn render_pass(&self,k:usize)->Result<&super::slots::PassSlot>{self.render.as_deref().and_then(|r|r.passes.get(k)).ok_or(EINVAL)}
            pub fn render_pass_dirty(&self,k:usize)->Result<PassDirty<'_>>{let r=self.render.as_deref().ok_or(EINVAL)?;if k>=r.passes.len(){return Err(EINVAL);}Ok(PassDirty{tpc:&r.tpc_dirty[k],tilemap:&r.tilemap_dirty[k],tilemap_last:&r.tilemap_last[k],tilemap_clean:&r.tilemap_clean[k],heap:&r.heap_dirty[k],ct_meta:&r.ct_meta_dirty[k]})}
            pub fn set_pass_dirty(&self,k:usize,tpc:u64,tilemap:u64,heap:u64)->Result{let p=self.render_pass(k)?;if tpc>p.tpc.size as u64||tilemap>p.tilemap.size as u64||heap>p.heap.size as u64{return Err(E2BIG);}let d=self.render_pass_dirty(k)?;d.tpc.fetch_max(tpc,Ordering::Relaxed);d.tilemap.fetch_max(tilemap,Ordering::Relaxed);d.tilemap_last.store(tilemap,Ordering::Relaxed);d.tilemap_clean.store(0,Ordering::Relaxed);d.heap.fetch_max(heap,Ordering::Relaxed);Ok(())}
            pub fn pass_owner_arena(&self,_k:usize)->Option<PassOwnerArena>{self.render.as_ref().map(|r|PassOwnerArena::Base(r.clone()))}
        }
        pub struct RenderArena{pub passes:KVec<super::slots::PassSlot>,pub tpc_dirty:[AtomicU64;super::hw::sizes::RENDER_SLOTS],pub tilemap_dirty:[AtomicU64;super::hw::sizes::RENDER_SLOTS],pub tilemap_last:[AtomicU64;super::hw::sizes::RENDER_SLOTS],pub tilemap_clean:[AtomicU64;super::hw::sizes::RENDER_SLOTS],pub heap_dirty:[AtomicU64;super::hw::sizes::RENDER_SLOTS],pub ct_meta_dirty:[AtomicU64;super::hw::sizes::RENDER_SLOTS]}
        impl RenderArena{ __SET_DIRTY__ }
        pub(crate) const BASE_COMPUTE_UNITS: usize = 2;
        pub(crate) const BASE_RENDER_SLOTS: usize = super::hw::sizes::BASE_RENDER_SLOTS;
        const BASE_PB_SLOTS: usize = super::hw::sizes::BASE_PB_SLOTS;
        __RENDER_BURST__

        pub(crate) mod reservations {
            use super::{ComputeArena as ComputeUnitSet, PoolExtArena, RenderArena};
            use core::sync::atomic::AtomicU64;
            pub(crate) struct SharedComputeUma;
            use crate::{
                device::Device,
                driver::AsahiDrmDevice,
                g16::{budget::Budget, object::Factory, pools::{PbEpoch, Pools}, slots::Slots, vm::{MockVm, VmState}},
                sync::{Arc, CondVar, Mutex, SetOnce},
                EINVAL, KVec, Result,
            };
            use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};

            #[derive(Default)]
            pub(crate) struct Shared {
                closed_vm_reclaim: AtomicBool,
                publish_wake: AtomicBool,
                started: AtomicBool,
                sleeping: AtomicBool,
                poll_queued: AtomicBool,
            }
            impl Shared {
                __WAKE_PUBLISH__
                __WAKE_CLOSED_VM_RECLAIM__

                fn poll_now(&self) {
                    self.poll_queued.store(true, Ordering::Release);
                }
            }

            __MAX_PB_HEAP_SIZES__
            __STANDBY__
            __STANDBY_IMPL__
            __SPARE_EPOCHS__
            struct RenderExtArena;
            struct PbHeapExtArena;
            const EXT_RENDER_TIERS: [(); 0] = [];
            const PB_HEAP_EXT_TIERS: [(); 0] = [];
            const EXT_PB_SLOTS: usize = 1;

            pub(crate) struct Cache {
                standby: Mutex<Standby>,
                standby_available: CondVar,
                closed: AtomicBool,
                active_render_passes: AtomicU32,
                render_idle_since_ns: AtomicU64,
                shared: Arc<Shared>,
            }
            impl Standby {
                pub(crate) fn push_epoch(&mut self, epoch: Arc<PbEpoch>) {
                    self.epochs.push(epoch, 0).unwrap();
                }
            }
            impl Cache {
                pub(crate) fn test_new(shared: Arc<Shared>) -> Self {
                    Self {
                        standby: Mutex::new(Standby {
                            epochs: KVec::new(),
                            reserved: 0,
                            reserved_sizes: [(0, 0); MAX_PB_HEAP_SIZES],
                            waiters: 0,
                        }),
                        standby_available: CondVar::new(),
                        closed: AtomicBool::new(false),
                        active_render_passes: AtomicU32::new(0),
                        render_idle_since_ns: AtomicU64::new(0),
                        shared,
                    }
                }
                pub(crate) fn standby_mut(&self) -> crate::sync::Guard<'_, Standby> {
                    self.standby.lock()
                }
                __TAKE_STANDBY_FOR__
                __RELEASE_RESERVED__
                __RELEASE_RENDER_PASSES__
                __RENDERS_UNPUBLISHED__
            }

            __PREPARED__
            __DROP_PREPARED__
            impl Prepared {
                __COMMIT_RENDER__
                __DISCARD_UNPUBLISHED__
            }

            struct Engine {
                shared: Option<Arc<Shared>>,
            }
            struct Firmware {
                engine: Engine,
                pools: Pools,
                slots: Slots,
            }
            impl Firmware {
                __RECLAIM_CLOSED_VM_SLOTS__

                fn idle_poll(&mut self) {
                    let shared = self.engine.shared.as_ref().unwrap();
                    assert!(shared.poll_queued.swap(false, Ordering::AcqRel), "poll must be queued");
                    self.reclaim_closed_vm_slots();
                }
            }

            fn displaced_vm(credits: u32) -> (
                Firmware, Arc<Cache>, Arc<VmState>, Arc<PbEpoch>, std::sync::Arc<AtomicBool>, Prepared,
            ) {
                let shared = Arc::new(Shared::default(), 0).unwrap();
                shared.started.store(true, Ordering::Release);
                let cache = Arc::new(Cache {
                    standby: Mutex::new(Standby {
                        epochs: KVec::new(),
                        reserved: credits,
                        reserved_sizes: [(512, credits), (0, 0), (0, 0), (0, 0)],
                        waiters: 0,
                    }),
                    standby_available: CondVar::new(),
                    closed: AtomicBool::new(false),
                    active_render_passes: AtomicU32::new(credits),
                    render_idle_since_ns: AtomicU64::new(0),
                    shared: shared.clone(),
                }, 0).unwrap();
                let (vm, released) = MockVm::tracked(cache.clone());
                let vm = Arc::new(VmState { id: 1, slot: 1, generation: 1, vm }, 0).unwrap();
                let replacement = crate::resources::vm(2);
                let mut pools = Pools::new(&AsahiDrmDevice(Device));
                let budget = Budget::new().unwrap();
                for _ in 0..credits {
                    let credit = Budget::reserve(&budget, 1).unwrap().take().unwrap();
                    cache.standby.lock().epochs.push(PbEpoch::new(&Factory, &vm, credit).unwrap(), 0).unwrap();
                }
                let epoch = exposed_epoch(&budget, &vm, 0);
                let newer = exposed_epoch(&budget, &replacement, 0);
                for (owner, backing) in [(&vm, &epoch), (&replacement, &newer)] {
                    let binding = pools.bind(0, false);
                    pools.hold_alloc(0, owner, None, None).unwrap();
                    let sq=pools.publish_flight(0);
                    pools.retire_flight(0, sq, backing, binding, true).unwrap();
                }
                let firmware = Firmware {
                    engine: Engine { shared: Some(shared) },
                    pools,
                    slots: Slots::new().unwrap(),
                };
                let prepared = Prepared {
                    active_renders: AtomicU32::new(credits),
                    unpublished_renders: AtomicU32::new(credits),
                    pb_heap_blocks: 512,
                    cache: Some(cache.clone()),
                    compute: None,
                    compute_ext: None,
                    compute_uma: None,
                    compute_scs: false,
                    render: None,
                    render_scs: false,
                    render_ext: [],
                    pb_heap_ext: [],
                    pb_ext: [{
                        let ext = SetOnce::new();
                        ext.populate(Arc::new(PoolExtArena, 0).unwrap());
                        ext
                    }],
                };
                (firmware, cache, vm, epoch, released, prepared)
            }

            fn exposed_epoch(budget: &Arc<Budget>, vm: &Arc<VmState>, slot: usize) -> Arc<PbEpoch> {
                let credit = Budget::reserve(budget, 1).unwrap().take().unwrap();
                let e = PbEpoch::new(&Factory, vm, credit).unwrap();
                e.prepare(slot, crate::g16::hw::client::pb_heap(0), 512).unwrap();
                e.expose();
                e
            }

            #[test]
            fn cancel_last_unpublished_render_wakes_idle_reclaim_and_releases_asid() {
                let (mut fw, cache, vm, epoch, released, job) = displaced_vm(1);
                vm.vm.close();
                cache.closed.store(true, Ordering::Release);
                cache.shared.wake_closed_vm_reclaim();
                fw.idle_poll();
                assert!(cache.shared.closed_vm_reclaim.load(Ordering::Acquire));
                assert_eq!(Arc::strong_count(&epoch), 2, "vm_last still holds the epoch");
                assert!(!cache.shared.poll_queued.load(Ordering::Acquire));
                drop(epoch);
                drop(vm);
                assert!(!released.load(Ordering::Acquire));

                drop(job);
                assert_eq!(cache.standby.lock().reserved, 0);
                fw.idle_poll();
                assert!(!cache.shared.closed_vm_reclaim.load(Ordering::Acquire));
                assert!(released.load(Ordering::Acquire), "idle poll released the ASID and last PB epoch");
            }

            #[test]
            fn passed_abort_returns_unpublished_credits_and_preserves_quarantine() {
                let (mut fw, cache, vm, old_epoch, released, job) = displaced_vm(3);
                let aborted = cache.standby.lock().epochs.pop().unwrap();
                aborted.prepare(1, crate::g16::hw::client::pb_heap(0), 512).unwrap();
                aborted.expose();
                fw.pools.bind(1, false);
                fw.pools.hold_alloc(1, &vm, None, None).unwrap();
                fw.pools.publish_flight(1);
                job.commit_render(1);
                vm.vm.close();
                cache.closed.store(true, Ordering::Release);
                cache.shared.wake_closed_vm_reclaim();
                fw.idle_poll();
                assert_eq!(Arc::strong_count(&old_epoch), 2);
                assert_eq!(cache.standby.lock().reserved, 2);

                fw.pools.quarantine_flight(1, Some(aborted.clone()));
                let retained = Arc::new(job, 0).unwrap();
                retained.discard_unpublished_renders();
                retained.discard_unpublished_renders();
                let reserved = cache.standby.lock().reserved;
                assert_eq!(reserved, 0);
                assert_eq!(cache.active_render_passes.load(Ordering::Acquire), 1);
                fw.idle_poll();
                assert_eq!(Arc::strong_count(&old_epoch), 1, "vm_last released the displaced epoch");
                assert_eq!(fw.pools.quarantined_mask(), 1 << 1);
                assert_eq!(Arc::strong_count(&aborted), 2);
                assert!(retained.pb_ext[0].as_ref().is_some(), "retained job still owns its arena");
                drop(old_epoch);
                drop(aborted);
                drop(vm);
                assert!(!released.load(Ordering::Acquire), "quarantine pins the published ASID");
                drop(retained);
                assert_eq!(cache.active_render_passes.load(Ordering::Acquire), 0);
            }

            #[test]
            fn standby_depth_64_retains_without_churn_and_trims_above_ceiling() {
                assert_eq!(SPARE_EPOCHS, 64);
                let shared = Arc::new(Shared::default(), 0).unwrap();
                let cache = Arc::new(Cache::test_new(shared), 0).unwrap();
                let budget = crate::g16::budget::Budget::new().unwrap();
                let vm = crate::resources::vm(340);
                let mut allocs = 0usize;
                let prepare_one = |allocs: &mut usize| {
                    let deficit = {
                        let s = cache.standby.lock();
                        s.compat_deficit(512, 1)
                            .max((s.reserved as usize + 1).saturating_sub(s.epochs.len()))
                    };
                    if deficit != 0 {
                        let mut res = crate::g16::budget::Budget::reserve(&budget, deficit as u32)
                            .unwrap();
                        let mut s = cache.standby.lock();
                        for _ in 0..deficit {
                            let epoch = PbEpoch::new_for(
                                &Factory,
                                &vm,
                                res.take().unwrap(),
                                Some(512),
                            )
                            .unwrap();
                            s.epochs.push(epoch, 0).unwrap();
                            *allocs += 1;
                        }
                    }
                    cache.standby.lock().add_reserved(512, 1);
                };

                // Ramp to depth 64: allocates 64 standby epochs once.
                for _ in 0..64 {
                    prepare_one(&mut allocs);
                }
                assert_eq!(allocs, 64);
                assert_eq!(cache.standby.lock().epochs.len(), 64);
                assert_eq!(cache.standby.lock().reserved, 64);

                // Steady-state d=64 commit_render + prepare loop: zero evictions, zero reallocs.
                for _ in 0..128 {
                    cache.release_reserved(1, 512);
                    assert_eq!(cache.standby.lock().epochs.len(), 64);
                    prepare_one(&mut allocs);
                }
                assert_eq!(allocs, 64);
                assert_eq!(cache.standby.lock().epochs.len(), 64);

                // Burst above 64 (to 72) allocates 8 more, and draining trims back to SPARE_EPOCHS.
                for _ in 0..8 {
                    prepare_one(&mut allocs);
                }
                assert_eq!(allocs, 72);
                assert_eq!(cache.standby.lock().epochs.len(), 72);
                cache.release_reserved(72, 512);
                assert_eq!(cache.standby.lock().reserved, 0);
                assert_eq!(cache.standby.lock().epochs.len(), SPARE_EPOCHS);

                // Closing the VM drains all unreserved standby epochs immediately on next release.
                cache.standby.lock().add_reserved(512, 1);
                cache.closed.store(true, Ordering::Release);
                cache.release_reserved(1, 512);
                assert_eq!(cache.standby.lock().epochs.len(), 0);
            }
        }
    }
    pub mod boot {pub fn eproto()->crate::Error{crate::Error(71)}}
    pub mod regs {
        pub fn rmb() {
            core::sync::atomic::fence(core::sync::atomic::Ordering::SeqCst);
        }
        pub fn wmb() {
            super::engine::wmb();
        }
    }
    pub mod engine {
        use core::sync::atomic::{AtomicU32, AtomicU64, Ordering};
        pub static WMB_CALLS: AtomicU32 = AtomicU32::new(0);
        pub static NOW_NS: AtomicU64 = AtomicU64::new(1_000_000_000);
        pub fn wmb() {
            WMB_CALLS.fetch_add(1, Ordering::SeqCst);
            core::sync::atomic::fence(Ordering::SeqCst);
        }
        pub fn now_ns() -> u64 {
            NOW_NS.fetch_add(1000, Ordering::Relaxed)
        }
    }
    // Arenas here have the two base units.
    pub mod params {pub fn compute_units()->usize{2}pub fn pb_heap_blocks()->u32{2048}pub fn pb_posted_blocks(heap:u32)->u32{heap}}
    pub struct Events{pub grow:crate::KVec<[u32;18]>}
    pub struct Firmware{pub pools:pools::Pools,pub events:Events}
    pub mod budget{__BUDGET__}
    #[path="__ROOT__/rt.rs"]pub mod rt;
    #[path="__ROOT__/slots.rs"]pub mod slots;
    #[path="__ROOT__/pools.rs"]pub mod pools;
}
#[cfg(test)]mod resources {
    use super::*;use g16::{object::Objects,slots::{Slots,Claims},pools::PoolSet};
    struct Arenas{compute:g16::resources::ComputeArena,render:g16::resources::RenderArena}
    fn render_arena(passes:KVec<g16::slots::PassSlot>)->g16::resources::RenderArena{
        g16::resources::RenderArena{
            passes,
            tpc_dirty:[const{std::sync::atomic::AtomicU64::new(0)};g16::hw::sizes::RENDER_SLOTS],
            tilemap_dirty:[const{std::sync::atomic::AtomicU64::new(0)};g16::hw::sizes::RENDER_SLOTS],
            tilemap_last:[const{std::sync::atomic::AtomicU64::new(0)};g16::hw::sizes::RENDER_SLOTS],
            tilemap_clean:[const{std::sync::atomic::AtomicU64::new(0)};g16::hw::sizes::RENDER_SLOTS],
            heap_dirty:[const{std::sync::atomic::AtomicU64::new(0)};g16::hw::sizes::RENDER_SLOTS],
            ct_meta_dirty:[const{std::sync::atomic::AtomicU64::new(0)};g16::hw::sizes::RENDER_SLOTS],
        }
    }
    fn find_va(va:u64)->sync::Arc<g16::object::FwObject>{
        g16::object::ALL_OBJECTS.with(|a|a.borrow().iter().find(|obj|obj.va==va).unwrap().clone())
    }
    fn arenas(o:&mut Objects)->Arenas{
        let mut compute=KVec::new();let mut passes=KVec::new();
        let f=g16::object::Factory;
        for k in 0..2{compute.push(g16::slots::ComputeSlot::new(o,&f,k,&crate::g16::object::test_unit_cmds(k)).unwrap(),0).unwrap();passes.push(g16::slots::PassSlot::new(o, k, 1, &crate::g16::object::test_cmds((k) as u64), 0).unwrap(),0).unwrap();}
        Arenas{compute:g16::resources::ComputeArena{compute,render:None,hw_slots:None,shared_uma:None},render:render_arena(passes)}
    }
    fn retire_render(s:&mut Slots,k:usize){let mut c=Claims::new();c.pass[0]=k as u32;c.pass_mask=1<<k;s.publish(&mut c).unwrap();s.retire(&mut c).unwrap();}
    fn drain_scrubs(batch:g16::slots::ScrubBatch)->bool{let mut q=g16::slots::ScrubQueue::new();q.push_batch(batch);let mut wake=false;while let Some(mut item)=q.pop(){wake|=item.run_one();}wake}
    #[test]fn render_reuse_clears_only_previous_write_spans(){
        let mut o=Objects::new();let mut s=Slots::new().unwrap();let arena=arenas(&mut o);
        s.claim_pass(&arena.render,0).unwrap();
        let p=arena.render.passes[0].tpc.clone();let m=arena.render.passes[0].tilemap.clone();
        assert_eq!(*p.fills.lock().unwrap(),[(0,0)]);assert_eq!(*m.fills.lock().unwrap(),[(0,0)]);
        arena.render.set_dirty(0,0x8000,0x5000).unwrap();p.fill(0,0xa5,0x8000).unwrap();m.fill(0,0x5a,0x5000).unwrap();
        p.write(0x8000,&[0xf1]).unwrap();m.write(0x5000,&[0xf2]).unwrap();
        retire_render(&mut s,0);s.claim_pass(&arena.render,1).unwrap();retire_render(&mut s,1);s.claim_pass(&arena.render,0).unwrap();
        assert!(p.snapshot()[..0x8000].iter().all(|&b|b==0));assert!(m.snapshot()[..0x5000].iter().all(|&b|b==0));
        assert_eq!(p.snapshot()[0x8000],0xf1);assert_eq!(m.snapshot()[0x5000],0xf2);
        assert_eq!(p.fills.lock().unwrap().last(),Some(&(0,0x8000)));assert_eq!(m.fills.lock().unwrap().last(),Some(&(0,0x5000)));
        arena.render.set_dirty(0,0x2000,0x1000).unwrap();p.fill(0,0x45,0x2000).unwrap();m.fill(0,0x67,0x1000).unwrap();
        retire_render(&mut s,0);s.claim_pass(&arena.render,1).unwrap();retire_render(&mut s,1);s.claim_pass(&arena.render,0).unwrap();
        assert!(p.snapshot()[..0x8000].iter().all(|&b|b==0));assert!(m.snapshot()[..0x5000].iter().all(|&b|b==0));
        assert_eq!(p.fills.lock().unwrap().last(),Some(&(0,0x2000)));assert_eq!(m.fills.lock().unwrap().last(),Some(&(0,0x1000)));
        assert_eq!((s.stats.tpc_clear_bytes,s.stats.tilemap_clear_bytes,s.stats.pass_scrubs),(0xa000,0x6000,5));
    }
    #[test]fn cancelled_render_preparation_keeps_dirty_union(){
        let mut o=Objects::new();let mut s=Slots::new().unwrap();let arena=arenas(&mut o);s.claim_pass(&arena.render,0).unwrap();
        let p=arena.render.passes[0].tpc.clone();let m=arena.render.passes[0].tilemap.clone();
        arena.render.set_dirty(0,0x1000,0x3000).unwrap();arena.render.set_dirty(0,0x2000,0x1000).unwrap();
        p.fill(0,0x91,0x2000).unwrap();m.fill(0,0x92,0x3000).unwrap();
        let mut c=Claims::new();c.pass_mask=1;s.release(&mut c);s.claim_pass(&arena.render,0).unwrap();
        assert!(p.snapshot()[..0x2000].iter().all(|&b|b==0));assert!(m.snapshot()[..0x3000].iter().all(|&b|b==0));
        assert_eq!(p.fills.lock().unwrap().last(),Some(&(0,0x2000)));assert_eq!(m.fills.lock().unwrap().last(),Some(&(0,0x3000)));
    }
    #[test]fn failed_scrub_preserves_dirty_bounds_for_retry(){
        let mut o=Objects::new();let mut s=Slots::new().unwrap();let arena=arenas(&mut o);s.claim_pass(&arena.render,0).unwrap();
        let p=arena.render.passes[0].tpc.clone();let m=arena.render.passes[0].tilemap.clone();
        arena.render.set_dirty(0,0x1000,0x2000).unwrap();p.fill(0,0x31,0x1000).unwrap();m.fill(0,0x32,0x2000).unwrap();
        retire_render(&mut s,0);s.claim_pass(&arena.render,1).unwrap();retire_render(&mut s,1);
        m.fail_fill.store(true,std::sync::atomic::Ordering::Relaxed);assert_eq!(s.claim_pass(&arena.render,0),Err(EIO));
        s.claim_pass(&arena.render,0).unwrap();assert!(p.snapshot()[..0x1000].iter().all(|&b|b==0));assert!(m.snapshot()[..0x2000].iter().all(|&b|b==0));
        assert_eq!(p.fills.lock().unwrap().last(),Some(&(0,0x1000)));assert_eq!(m.fills.lock().unwrap().last(),Some(&(0,0x2000)));
        assert_eq!((s.stats.tpc_clear_bytes,s.stats.tilemap_clear_bytes,s.stats.pass_scrubs),(0x2000,0x2000,3));
    }
    #[test]fn dirty_bounds_reject_overflow_without_poisoning_next_claim(){
        let mut o=Objects::new();let mut s=Slots::new().unwrap();let arena=arenas(&mut o);s.claim_pass(&arena.render,0).unwrap();
        assert_eq!(arena.render.set_dirty(0,u64::MAX,0),Err(E2BIG));assert_eq!(arena.render.set_dirty(0,0,u64::MAX),Err(E2BIG));assert_eq!(arena.render.set_dirty(2,0,0),Err(EINVAL));
        let mut c=Claims::new();c.pass_mask=1;s.release(&mut c);s.claim_pass(&arena.render,0).unwrap();
        assert_eq!(arena.render.passes[0].tpc.fills.lock().unwrap().last(),Some(&(0,0)));assert_eq!(arena.render.passes[0].tilemap.fills.lock().unwrap().last(),Some(&(0,0)));
    }
    #[test]fn production_allocations_are_aligned_disjoint_and_in_mesa_hole(){
        let mut o=Objects::new();let slots=Slots::new().unwrap();let arena=arenas(&mut o);
        let pools=PoolSet::new(&mut o,&g16::object::Factory).unwrap();
        let mut aliases=Vec::new();
        for a in &o.objects{if let Some(g)=a.gva{assert_eq!(a.client_leaf,Some(__PRIVATE_RW__),"private GPU alias must match qualified J713 NC RW PTE");let base=g-a.offset as u64;assert_eq!(base&0x3fff,0);assert_eq!(a.mapped&0x3fff,0);assert!(base>=0x7000000000);assert!(base+a.mapped as u64<=0x7100000000);aliases.push((base,base+a.mapped as u64));}}
        aliases.push((0x1000000000,0x1000010000)); // Per-VM context store.
        aliases.sort();for a in aliases.windows(2){assert!(a[0].1<=a[1].0,"overlap {:x?} {:x?}",a[0],a[1]);}
        for (k,s) in arena.compute.compute.iter().enumerate(){let u=s.private_uma().unwrap();assert_eq!(s.work.lower_gva.unwrap()&0x3fff,0);assert_eq!(s.work.size,0x2000);assert_eq!(u.pool.size,0x2000000);assert_eq!(u.pool_state.size,0x20000);assert_eq!(u.page_list.size,0x4000);assert_eq!(s.context_store.size,0x40000);assert_eq!(u.pool_state.r32(0).unwrap()as u64 |((u.pool_state.r32(4).unwrap()as u64)<<32),u.pool.gva.unwrap());assert_eq!(pools.allocator_refs_for(k).unwrap().parameter_id,k as u32);}
        // One PB heap per VM, shared by both render allocators.
        assert_eq!(aliases.len(),42);
    }
    #[test]fn firmware_cached_render_records_are_device_lifetime_and_never_owned_by_vm_arenas(){
        use g16::object::{Class,Placement,Request};
        let req=|class,client:Option<(u64,u64)>,lower:Option<u64>|Request{size:0x40,class,placement:Placement::Anywhere,offset:0,client,lower,cpu:true};
        // A per-VM arena cannot map a firmware-cached record (its teardown would unmap it), and
        // a device-lifetime allocator cannot give one a client or lower alias.
        let mut vm=Objects::new();
        assert!(matches!(vm.alloc(req(Class::FwCoherent,None,None)),Err(EINVAL)));
        let mut dev=Objects::persistent();
        assert!(matches!(dev.alloc(req(Class::FwCoherent,Some((0x7040000000,g16::hw::pte::LEAF_NC)),None)),Err(EINVAL)));
        assert!(dev.alloc(req(Class::FwCoherent,None,Some(0x70f1000000))).is_ok());
        // Two VMs' pass slot 3 share index 3's records; neither VM arena owns any of them.
        let (mut a,mut b)=(Objects::new(),Objects::new());
        let pa=g16::slots::PassSlot::new(&mut a,3,1,&crate::g16::object::test_cmds(3), 0).unwrap();
        let pb=g16::slots::PassSlot::new(&mut b,3,1,&crate::g16::object::test_cmds(3), 0).unwrap();
        let records=|p:&g16::slots::PassSlot|[p.ta_seq.clone(),p.fs_seq.clone(),p.own_barrier.clone(),p.prev_barrier.clone(),p.ta_fs_barrier.clone(),p.fs_dep.clone(),p.compute_barrier.clone(),p.fs_compute_barrier.clone(),p.ta_work.clone(),p.fs_work.clone()];
        let (ra,rb)=(records(&pa),records(&pb));
        for (i,(x,y)) in ra.iter().zip(rb.iter()).enumerate(){
            assert!(crate::sync::Arc::ptr_eq(x,y));
            assert_eq!(x.class,Class::FwCoherent);
            assert_eq!((x.gva,x.client_leaf),(None,None));
            // Only the work images have the (uncached) kernel GPU task lower alias.
            assert_eq!(x.lower_gva.is_some(),i>=8);
        }
        assert!(ra[8..].iter().all(|o|o.lower_leaf==Some(g16::hw::pte::LOWER)));
        assert_eq!((pa.refs().ta_work_gva,pa.refs().fs_work_gva),(pb.refs().ta_work_gva,pb.refs().fs_work_gva));
        assert_eq!((pa.refs().ta_work,pa.refs().ta_work_gva),(ra[8].va,ra[8].lower_gva.unwrap()));
        assert!(a.objects.iter().chain(b.objects.iter()).all(|o|o.class!=Class::FwCoherent));
        assert!(a.objects.iter().chain(b.objects.iter()).all(|o|ra.iter().all(|r|!crate::sync::Arc::ptr_eq(o,r))));
        let pc=g16::slots::PassSlot::new(&mut b,4,1,&crate::g16::object::test_cmds(4), 0).unwrap();
        assert!(!crate::sync::Arc::ptr_eq(&pc.ta_seq,&pa.ta_seq)&&!crate::sync::Arc::ptr_eq(&pc.own_barrier,&pa.own_barrier));
        // Microsequences keep whole pages; the barrier records are disjoint 0x40-aligned
        // records of one page; the encoders name the shared records.
        assert_eq!((pa.ta_seq.va&0x3fff,pa.fs_seq.va&0x3fff),(0,0));
        let page=ra[2].va&!0x3fff;
        let mut spans:Vec<(u64,u64)>=ra[2..8].iter().map(|o|(o.va,o.va+o.size as u64)).collect();
        spans.sort();
        assert!(spans.windows(2).all(|w|w[0].1<=w[1].0));
        assert!(ra[2..8].iter().all(|o|o.va&!0x3fff==page&&o.va%0x40==0&&o.va+o.size as u64<=page+0x4000));
        assert_eq!((pa.refs().ta_seq,pa.refs().fs_seq),(pb.refs().ta_seq,pb.refs().fs_seq));
        assert_eq!((pa.refs().ta_seq,pa.refs().fs_seq),(pa.ta_seq.va,pa.fs_seq.va));
        // Closing VM a drops its arena and pass slot: the device table still owns and hands
        // out the same records, mapped by its never-dropped allocator.
        drop(pa);drop(a);
        let again=crate::g16::object::test_cmds(3);
        assert!(crate::sync::Arc::ptr_eq(&again.ta_seq,&rb[0])&&crate::sync::Arc::ptr_eq(&again.fs_dep,&rb[5]));
        crate::g16::object::PERSISTENT.with(|p|{
            let p=p.borrow();let owned=&p.as_ref().unwrap().objects;
            assert!(owned.iter().any(|o|crate::sync::Arc::ptr_eq(o,&rb[0])));
            assert!(owned.iter().any(|o|crate::sync::Arc::ptr_eq(o,&rb[1])));
            assert!(owned.iter().any(|o|crate::sync::Arc::ptr_eq(o,&rb[8])));
            assert!(owned.iter().any(|o|crate::sync::Arc::ptr_eq(o,&rb[9])));
            assert!(owned.iter().all(|o|o.class==Class::FwCoherent));
        });
        drop(pb);drop(pc);drop(b);
    }
    #[test]fn firmware_cached_compute_records_and_work_rings_are_device_lifetime_and_never_owned_by_vm_arenas(){
        use g16::graph::{ComputeGraph, RenderGraph};
        use g16::object::{Class, Placement, Request};
        use g16::slots::{ComputeSlot, Placement as SlotPlacement, UnitCmds};
        let mut vm_a = Objects::new();
        let mut vm_b = Objects::new();
        let f = g16::object::Factory;
        // Per-VM non-persistent allocator refuses UnitCmds (Class::FwCoherent).
        assert!(matches!(UnitCmds::new(&mut vm_a, 3), Err(EINVAL)));
        // Normal VM unit 3 and an SCS VM local unit 0 bound to hardware slot 3 share slot 3's
        // device-lifetime work + seq + barrier records; neither VM arena owns any FwCoherent object.
        let ca = ComputeSlot::new(&mut vm_a, &f, 3, &g16::object::test_unit_cmds(3)).unwrap();
        let cb = ComputeSlot::new_in(
            &mut vm_b,
            &f,
            0,
            3,
            SlotPlacement::Scs { seeds: 8192 },
            &g16::object::test_unit_cmds(3),
        )
        .unwrap();
        let ra = [ca.work.clone(), ca.seq.clone(), ca.barrier.clone()];
        let rb = [cb.work.clone(), cb.seq.clone(), cb.barrier.clone()];
        for (idx, (x, y)) in ra.iter().zip(rb.iter()).enumerate() {
            assert!(crate::sync::Arc::ptr_eq(x, y));
            assert_eq!(x.class, Class::FwCoherent);
            assert_eq!((x.gva, x.client_leaf), (None, None));
            assert_eq!(x.lower_gva.is_some(), idx == 0);
            assert_eq!(x.va & 0x3fff, 0);
        }
        assert_ne!(ca.work.va, ca.seq.va);
        assert_ne!(ca.seq.va, ca.barrier.va);
        assert_eq!(ca.private_uma().unwrap().descriptor.class, Class::Fw);
        assert_eq!(cb.private_uma().unwrap().descriptor.class, Class::Fw);
        assert_ne!(ca.private_uma().unwrap().descriptor.va, cb.private_uma().unwrap().descriptor.va);
        assert!(vm_a.objects.iter().chain(vm_b.objects.iter()).all(|o| o.class != Class::FwCoherent));
        assert!(vm_a
            .objects
            .iter()
            .chain(vm_b.objects.iter())
            .all(|o| ra.iter().all(|r| !crate::sync::Arc::ptr_eq(o, r))));
        // Distinct hardware slot gets distinct UnitCmds.
        let cc = ComputeSlot::new(&mut vm_b, &f, 4, &g16::object::test_unit_cmds(4)).unwrap();
        assert!(!crate::sync::Arc::ptr_eq(&cc.work, &ca.work));
        assert!(!crate::sync::Arc::ptr_eq(&cc.seq, &ca.seq));
        assert!(!crate::sync::Arc::ptr_eq(&cc.barrier, &ca.barrier));
        // Closing VM a leaves slot 3's UnitCmds owned by the device-lifetime allocator.
        drop(ca);
        drop(vm_a);
        let again = g16::object::test_unit_cmds(3);
        assert!(crate::sync::Arc::ptr_eq(&again.work, &rb[0]));
        assert!(crate::sync::Arc::ptr_eq(&again.seq, &rb[1]));
        assert!(crate::sync::Arc::ptr_eq(&again.barrier, &rb[2]));
        g16::object::PERSISTENT.with(|p| {
            let p = p.borrow();
            let owned = &p.as_ref().unwrap().objects;
            assert!(owned.iter().any(|o| crate::sync::Arc::ptr_eq(o, &rb[0])));
            assert!(owned.iter().any(|o| crate::sync::Arc::ptr_eq(o, &rb[1])));
            assert!(owned.iter().any(|o| crate::sync::Arc::ptr_eq(o, &rb[2])));
            assert!(owned.iter().all(|o| o.class == Class::FwCoherent));
        });
        // Work rings require a device-lifetime persistent allocator and never live in session o.
        let mut session = Objects::new();
        let mut non_persistent = Objects::new();
        let mut rings = Objects::persistent();
        let ctx = session
            .alloc(Request {
                size: 0x40,
                class: Class::Fw,
                placement: Placement::Anywhere,
                offset: 0,
                client: None,
                lower: None,
                cpu: true,
            })
            .unwrap();
        assert!(matches!(
            ComputeGraph::new(&mut session, &mut non_persistent, ctx.clone()),
            Err(EINVAL)
        ));
        assert!(matches!(
            RenderGraph::new(&mut session, &mut non_persistent, ctx.clone()),
            Err(EINVAL)
        ));
        let cg0 = ComputeGraph::new(&mut session, &mut rings, ctx.clone()).unwrap();
        let cg1 = ComputeGraph::new(&mut session, &mut rings, ctx.clone()).unwrap();
        let rg = RenderGraph::new(&mut session, &mut rings, ctx).unwrap();
        let all_persistent = [
            &cg0.ring,
            &cg0.fw_stamp,
            &cg1.ring,
            &cg1.fw_stamp,
            &rg.ring[0],
            &rg.ring[1],
            &rg.fw_stamp[1],
        ];
        assert_eq!(rings.objects.len(), 7);
        assert_eq!(rg.fw_stamp[0].class, Class::Shared);
        for obj in all_persistent {
            assert_eq!(obj.class, Class::FwCoherent);
            assert_eq!((obj.gva, obj.client_leaf, obj.lower_gva), (None, None, None));
            assert!(rings.objects.iter().any(|o| crate::sync::Arc::ptr_eq(o, obj)));
            assert!(session.objects.iter().all(|o| !crate::sync::Arc::ptr_eq(o, obj)));
        }
        drop(cb);
        drop(cc);
        drop(vm_b);
    }
    #[test]fn work_has_kernel_lower_alias_without_application_alias(){
        let mut o=Objects::new();let slots=Slots::new().unwrap();let arena=arenas(&mut o);
        assert!(arena.compute.compute.iter().all(|s|s.work.class==g16::object::Class::FwCoherent));
        assert!(arena.render.passes.iter().all(|s|s.ta_work.class==g16::object::Class::FwCoherent&&s.fs_work.class==g16::object::Class::FwCoherent));
        let work=arena.compute.compute.iter().map(|s|&s.work)
            .chain(arena.render.passes.iter().flat_map(|s|[&s.ta_work,&s.fs_work]));
        for object in work {
            assert_eq!(object.gva,None,"work must not enter the application alias inventory");
            assert_eq!(object.client_leaf,None);
            assert!(object.lower_gva.is_some());
            assert_eq!(object.lower_leaf,Some(0x00c0000000000c8b));
            assert!(object.class==g16::object::Class::Shared||object.class==g16::object::Class::FwCoherent);
            assert!(object.va>=0xfffffc2000000000);
            let lower=object.lower_gva.unwrap();
            for client in &o.objects {
                if let Some(gva)=client.gva {
                    assert!(lower<gva-client.offset as u64 || lower>=gva-client.offset as u64+client.mapped as u64,
                        "a second application alias exposes retained work backing");
                }
            }
        }
        for s in arena.compute.compute.iter() {
            let u = s.private_uma().unwrap();
            for object in [&s.preempt,&u.pool,&u.pool_state,&u.page_list,&s.context_store,&s.aux] {
                assert_eq!(object.client_leaf,Some(0x00c0000000000c8b));
                assert!(object.gva.is_some());
            }
        }
        for s in arena.render.passes.iter() {
            for object in [&s.tpc,&s.tilemap,&s.heap,&s.scene_user,&s.scene_list,&s.fs_scratch,&s.aux] {
                assert_eq!(object.client_leaf,Some(0x00c0000000000c8b));
                assert!(object.gva.is_some());
            }
            let refs=s.refs();
            assert_eq!(refs.ta_work_gva,s.ta_work.lower_gva.unwrap());
            assert_eq!(refs.fs_work_gva,s.fs_work.lower_gva.unwrap());
            assert_eq!(refs.scene_list,s.scene_list.gva.unwrap());
        }
    }
    #[test]fn allocator_metadata_is_firmware_only_and_shared_state_keeps_real_backing(){
        let mut o=Objects::new();let pools=PoolSet::new(&mut o,&g16::object::Factory).unwrap();
        let read64=|obj:&g16::object::FwObject,at:usize|->u64{obj.r32(at).unwrap()as u64|((obj.r32(at+4).unwrap()as u64)<<32)};
        for k in 0..2 {
            let refs=pools.allocator_refs_for(k).unwrap();
            let descriptor=find_va(refs.uma_mgr[0]);
            let auxiliary=o.objects.iter().find(|obj|obj.va+0x100==refs.uma_aux[0]).unwrap();
            assert_eq!(descriptor.class,g16::object::Class::FwCoherent);
            assert_eq!(descriptor.gva,None);assert_eq!(descriptor.client_leaf,None);
            assert_eq!(descriptor.size,g16::fw::graph::manager::SIZE);
            assert_eq!(auxiliary.class,g16::object::Class::Shared);
            assert_eq!(auxiliary.client_leaf,Some(__PRIVATE_RW__));
            assert_eq!(auxiliary.gva,Some(refs.uma_gpu));
            assert_eq!(refs.uma_aux,[auxiliary.va+0x100,auxiliary.va+0x200]);
            assert!(!std::ptr::eq(&descriptor.data,&auxiliary.data));
            // Shared auxiliary updates cannot change allocator pointers/counters.
            let metadata=descriptor.snapshot();
            {
                // The recorder allocates CPU-visible bytes only for cpu=true.
                // Materialize this GPU-only backing to model writes through its
                // writable client alias without requesting a CPU map in production.
                let mut gpu_bytes=auxiliary.data.lock().unwrap();
                gpu_bytes.resize(auxiliary.mapped,0);
                gpu_bytes[0x100..0x108].copy_from_slice(&0xabcdef0123456789u64.to_le_bytes());
                gpu_bytes[0x200..0x208].copy_from_slice(&0x76543210fedcba98u64.to_le_bytes());
            }
            assert_eq!(metadata,descriptor.snapshot());
            // Freelist and pool-table pointers still select writable client mappings.
            let state_va=read64(&descriptor,g16::fw::graph::manager::FREELIST);
            let list_va=read64(&descriptor,g16::fw::graph::manager::POOL_TABLE);
            for va in [list_va,state_va] {
                let shared=o.objects.iter().find(|obj|obj.gva==Some(va)).unwrap();
                assert_eq!(shared.class,g16::object::Class::Shared);
                assert_eq!(shared.client_leaf,Some(__PRIVATE_RW__));
            }
            let state=o.objects.iter().find(|obj|obj.gva==Some(state_va)).unwrap();
            let pool_va=read64(state,0);
            let pool=o.objects.iter().find(|obj|obj.gva==Some(pool_va)).unwrap();
            assert_eq!(pool.class,g16::object::Class::Shared);
            assert_eq!(pool.client_leaf,Some(__PRIVATE_RW__));
        }
    }
    #[test]fn reuse_preserves_pool_lists_counter_and_requires_full_displacement(){
        let mut o=Objects::new();let mut s=Slots::new().unwrap();let arena=arenas(&mut o);
        let u0=arena.compute.compute[0].private_uma().unwrap();
        u0.pool_state.w64(8,0xdeadbeef).unwrap();
        u0.page_list.w64(0x1000,0xaabbccdd).unwrap();
        let a=u0.pool_state.snapshot();let b=u0.page_list.snapshot();
        let mut c=Claims::new();assert_eq!(s.claim_compute(&arena.compute,&mut c,0).unwrap(),Some(0));s.publish(&mut c).unwrap();s.retire(&mut c).unwrap();
        assert_eq!(s.free_compute(),1);assert_eq!(s.claim_compute(&arena.compute,&mut c,0).unwrap(),Some(1));s.publish(&mut c).unwrap();s.retire(&mut c).unwrap();
        u0.counter.w64(0,91).unwrap();
        assert_eq!(s.claim_compute(&arena.compute,&mut c,0).unwrap(),Some(0));
        assert_eq!(a,u0.pool_state.snapshot());assert_eq!(b,u0.page_list.snapshot());assert_eq!(u0.counter.r32(0).unwrap(),91);
        s.publish(&mut c).unwrap();s.quarantine(&mut c);assert!(s.compute_exhausted());
    }
    #[test]fn production_render_descriptors_preserve_firmware_bytes_and_exact_counter(){
        let mut o=Objects::new();let pools=PoolSet::new(&mut o,&g16::object::Factory).unwrap();
        let a=pools.prepare(0,1).unwrap();assert!(a.init_buffer);assert_eq!(a.uma_submitted,2);
        assert!(!pools.retired(0).unwrap());pools.publish_batch(0,2,1).unwrap();
        assert!(pools.publish_batch(0,2,1).is_err());assert!(pools.prepare(0,2).is_err());
        let d=find_va(a.uma_mgr[0]);
        d.w64(0x60,0x5a5aa5a5).unwrap();
        let original=d.snapshot();
        pools.note_retired(0,2,1).unwrap();assert!(pools.retired(0).unwrap());
        let next=pools.prepare(0,2).unwrap();assert!(next.init_buffer);assert_eq!(next.uma_submitted,4);
        assert_eq!(original,d.snapshot());assert_eq!(pools.prepare(1,3).unwrap().parameter_id,1);
    }

    #[test]fn cross_vm_evidence_counts_only_noted_publication(){
        let mut o=Objects::new();let mut s=Slots::new().unwrap();let arena=arenas(&mut o);
        let a=sync::Arc::new(
            g16::vm::VmState{id:100,slot:1,generation:1,vm:g16::vm::MockVm::new()},0,
        ).unwrap();
        let b=sync::Arc::new(
            g16::vm::VmState{id:101,slot:2,generation:1,vm:g16::vm::MockVm::new()},0,
        ).unwrap();
        let c=sync::Arc::new(
            g16::vm::VmState{id:102,slot:3,generation:9,vm:g16::vm::MockVm::new()},0,
        ).unwrap();
        let mut claims=Claims::new();
        for vm in [&a,&b]{s.claim_compute(&arena.compute,&mut claims,0).unwrap().unwrap();s.hold_vm(&claims,vm).unwrap();s.publish(&mut claims).unwrap();s.note_published(&claims);s.retire(&mut claims).unwrap();}
        assert_eq!(s.stats.cross_vm_retargets,[0,0]);
        assert_eq!(s.claim_compute(&arena.compute,&mut claims,0).unwrap(),Some(0));
        s.hold_vm(&claims,&c).unwrap();assert_eq!(s.stats.cross_vm_retargets,[0,0]);
        s.publish(&mut claims).unwrap();assert_eq!(s.stats.cross_vm_retargets,[0,0]);
        s.note_published(&claims);assert_eq!(s.stats.cross_vm_retargets,[1,0]);
        let proof=s.stats.last_retarget[0];
        assert_eq!((proof.unit,proof.old_vm,proof.new_vm),(0,100,102));
        assert_eq!((proof.old_asid,proof.new_asid,proof.old_generation,proof.new_generation),(1,3,1,9));
        s.note_published(&claims);assert_eq!(s.stats.cross_vm_retargets,[1,0]);
        s.retire(&mut claims).unwrap();
        s.claim_compute(&arena.compute,&mut claims,0).unwrap().unwrap();s.hold_vm(&claims,&a).unwrap();
        s.release(&mut claims);s.note_published(&claims);assert_eq!(s.stats.cross_vm_retargets,[1,0]);
    }

    pub(super) fn vm(id:u64)->sync::Arc<g16::vm::VmState>{
        sync::Arc::new(
            g16::vm::VmState{id,slot:id as u32,generation:1,vm:g16::vm::MockVm::new()},0,
        ).unwrap()
    }
    #[test]fn previous_vm_lease_survives_replacement_publication_until_full_retirement(){
        let mut o=Objects::new();let arena=arenas(&mut o);let mut s=Slots::new().unwrap();
        let a=vm(1);let b=vm(2);let c=vm(3);let mut claims=Claims::new();
        for owner in [&a,&b]{s.claim_compute(&arena.compute,&mut claims,0).unwrap().unwrap();s.hold_vm(&claims,owner).unwrap();s.publish(&mut claims).unwrap();s.retire(&mut claims).unwrap();}
        assert_eq!(sync::Arc::strong_count(&a),2);
        assert_eq!(s.claim_compute(&arena.compute,&mut claims,0).unwrap(),Some(0));
        s.hold_vm(&claims,&c).unwrap();s.publish(&mut claims).unwrap();s.note_published(&claims);
        assert_eq!(sync::Arc::strong_count(&a),2,"publication cannot release old ASID/backing");
        assert_eq!(sync::Arc::strong_count(&c),2,"candidate must be held too");
        s.retire(&mut claims).unwrap();
        assert_eq!(sync::Arc::strong_count(&a),1);assert_eq!(sync::Arc::strong_count(&c),2);
    }
    #[test]fn cancel_releases_candidate_but_quarantine_preserves_both_vm_leases(){
        let mut o=Objects::new();let arena=arenas(&mut o);let mut s=Slots::new().unwrap();
        let a=vm(1);let b=vm(2);let c=vm(3);let mut claims=Claims::new();
        for owner in [&a,&b]{s.claim_compute(&arena.compute,&mut claims,0).unwrap().unwrap();s.hold_vm(&claims,owner).unwrap();s.publish(&mut claims).unwrap();s.retire(&mut claims).unwrap();}
        s.claim_compute(&arena.compute,&mut claims,0).unwrap();s.hold_vm(&claims,&c).unwrap();s.release(&mut claims);
        assert_eq!(sync::Arc::strong_count(&a),2);assert_eq!(sync::Arc::strong_count(&c),1);
        s.claim_compute(&arena.compute,&mut claims,0).unwrap();s.hold_vm(&claims,&c).unwrap();
        s.quarantine(&mut claims);s.release(&mut claims);
        assert_eq!(sync::Arc::strong_count(&a),2);assert_eq!(sync::Arc::strong_count(&c),2);
    }
    #[test]fn pb_installations_are_fresh_and_exposed_records_cannot_be_reinitialized(){
        let vm=vm(1);let factory=g16::object::Factory;let budget=g16::budget::Budget::new().unwrap();
        let a=g16::pools::PbEpoch::new(&factory,&vm,g16::budget::Budget::reserve(&budget,1).unwrap().take().unwrap()).unwrap();
        a.prepare(0,0x70c0000000,2048).unwrap();a.check_assignment(0).unwrap();a.expose();
        a.records_lease().cached_records.w64(0xb0,0x123456789abcdef0).unwrap();let saved=a.records_lease().cached_records.snapshot();
        assert_eq!(a.prepare(0,0x70c0000000,2048),Err(EINVAL));assert_eq!(saved,a.records_lease().cached_records.snapshot());
        let b=g16::pools::PbEpoch::new(&factory,&vm,g16::budget::Budget::reserve(&budget,1).unwrap().take().unwrap()).unwrap();b.prepare(0,0x70c0000000,2048).unwrap();
        assert!(!std::ptr::eq(&a.records_lease().cached_records.data,&b.records_lease().cached_records.data));
        assert_eq!(b.records_lease().cached_records.class,g16::object::Class::FwCoherent);assert_eq!(b.records_lease().cached_records.gva,None);
        assert_ne!(a.manager_va().unwrap(),b.manager_va().unwrap());
        let mut slots=g16::pools::Pools::new(&driver::AsahiDrmDevice(device::Device));
        slots.retire_binding(0,&a).unwrap();assert_eq!(sync::Arc::strong_count(&a),2);
        b.check_assignment(0).unwrap();b.expose();assert_eq!(sync::Arc::strong_count(&a),2);
        slots.retire_binding(0,&b).unwrap();assert_eq!(sync::Arc::strong_count(&a),1);
    }
    #[test]fn pb_reuse_needs_the_same_binding_vm_and_a_completed_render_and_holds_nothing(){
        let one=vm(1);let two=vm(2);let factory=g16::object::Factory;let budget=g16::budget::Budget::new().unwrap();
        let a=g16::pools::PbEpoch::new(&factory,&one,g16::budget::Budget::reserve(&budget,1).unwrap().take().unwrap()).unwrap();
        a.prepare(0,0x70c0000000,2048).unwrap();a.check_assignment(0).unwrap();a.expose();
        let mut p=g16::pools::Pools::new(&driver::AsahiDrmDevice(device::Device));
        let n=p.bind(0,false);p.retire_binding(0,&a).unwrap();p.retire_epoch(0,n,true);
        assert_eq!(sync::Arc::strong_count(&a),2,"only the owner lease");
        let r=p.reusable(0,&one).unwrap();assert!(sync::Arc::ptr_eq(&r,&a));drop(r);
        assert_eq!(sync::Arc::strong_count(&a),2);
        assert!(p.reusable(0,&two).is_none(),"another VM");assert!(p.reusable(1,&one).is_none(),"another slot");
        assert_eq!(p.bind(0,true),n);p.retire_epoch(0,n,true);assert!(p.reusable(0,&one).is_some());
        p.retire_epoch(0,n,false);assert!(p.reusable(0,&one).is_none(),"failed render");
        p.retire_epoch(0,n,true);p.forget(0);assert!(p.reusable(0,&one).is_none(),"aborted render");
        let m=p.bind(0,false);assert_ne!(m,n);p.retire_epoch(0,n,true);
        assert!(p.reusable(0,&one).is_none(),"a stale binding after a fresh one");
        p.retire_epoch(0,m,true);assert!(p.reusable(0,&one).is_some());
        p.invalidate();assert!(p.reusable(0,&one).is_none(),"recovery");
        p.retire_epoch(0,m,true);assert!(p.reusable(0,&one).is_none(),"a render retiring after recovery");
        assert_eq!(p.bind(0,true),m.wrapping_add(1));
        assert_eq!(sync::Arc::strong_count(&a),2);
    }

    #[test]fn standby_pool_reuses_epochs_at_depth_16_and_drains_on_close(){
        // Models Cache's Standby invariant: epochs.len() >= reserved while open or draining.
        let one=vm(1);let factory=g16::object::Factory;let budget=g16::budget::Budget::new().unwrap();
        let mut epochs:Vec<sync::Arc<g16::pools::PbEpoch>>=Vec::new();
        let mut reserved:u32=0;
        let mut allocs:u32=0;
        let prepare=|n:u32,epochs:&mut Vec<sync::Arc<g16::pools::PbEpoch>>,reserved:&mut u32,allocs:&mut u32|{
            let deficit=reserved.checked_add(n).unwrap().saturating_sub(epochs.len() as u32);
            if deficit!=0 {
                let mut res=g16::budget::Budget::reserve(&budget,deficit).unwrap();
                for _ in 0..deficit {
                    epochs.push(g16::pools::PbEpoch::new(&factory,&one,res.take().unwrap()).unwrap());
                    *allocs+=1;
                }
            }
            *reserved+=n;
            assert!(epochs.len()>=*reserved as usize);
        };
        // Ramp to depth 16: allocates 16 standby epochs once.
        for _ in 0..16 { prepare(1,&mut epochs,&mut reserved,&mut allocs); }
        assert_eq!((allocs,epochs.len(),reserved),(16,16,16));
        // Steady-state d=16 with PB reuse: 64 more submits allocate zero new epochs.
        for _ in 0..64 {
            reserved-=1; // previous render committed with reused PB
            prepare(1,&mut epochs,&mut reserved,&mut allocs);
        }
        assert_eq!((allocs,epochs.len(),reserved),(16,16,16));
        // One fresh InitBM consumes 1 standby epoch and commits 1 reservation; next submit refills 1.
        let fresh=epochs.pop().unwrap();
        assert!(fresh.unexposed());
        fresh.prepare(0,0x70c0000000,2048).unwrap();
        fresh.expose();
        reserved-=1;
        assert_eq!((epochs.len(),reserved),(15,15));
        prepare(1,&mut epochs,&mut reserved,&mut allocs);
        assert_eq!((allocs,epochs.len(),reserved),(17,16,16));
        // Unpublished rollback returns the unexposed epoch without losing capacity.
        let rolled=epochs.pop().unwrap();
        assert!(rolled.unexposed());
        epochs.push(rolled);
        assert_eq!(epochs.len(),16);
        // Closing trims surplus immediately while preserving reserved epochs until jobs finish.
        reserved=2;
        epochs.truncate(reserved as usize);
        assert_eq!(epochs.len(),2);
        reserved=0;
        epochs.truncate(reserved as usize);
        assert!(epochs.is_empty());
        drop(fresh);
        assert_eq!(sync::Arc::strong_count(&one),1);
    }

    #[test]fn compute_same_vm_reuse_skips_bulk_scrub_and_cross_vm_or_recovery_full_scrubs(){
        let mut o=Objects::new();let mut s=Slots::new().unwrap();let arena=arenas(&mut o);
        let a=vm(1);let b=vm(2);let mut c=Claims::new();
        // First use of units 0 and 1 runs full scrub (context_store + aux + preempt + seq + its).
        for _ in 0..2 {
            let k=s.claim_compute_for(&arena.compute,&mut c,Some(a.id)).unwrap().unwrap();
            assert_eq!(arena.compute.compute[k].context_store.fills.lock().unwrap().len(),1);
            assert_eq!(arena.compute.compute[k].its.fills.lock().unwrap().len(),1);
            s.hold_vm(&c,&a).unwrap();s.publish(&mut c).unwrap();s.retire(&mut c).unwrap();
        }
        // Same-VM clean reuse of unit 0 clears ONLY its (16 B), skipping context_store/aux/preempt/seq.
        let k=s.claim_compute_for(&arena.compute,&mut c,Some(a.id)).unwrap().unwrap();
        assert_eq!(k,0);
        assert!(!s.compute_needs_full_work(0));
        assert_eq!(arena.compute.compute[0].its.fills.lock().unwrap().len(),2);
        assert_eq!(arena.compute.compute[0].context_store.fills.lock().unwrap().len(),1);
        assert_eq!(arena.compute.compute[0].preempt.fills.lock().unwrap().len(),1);
        assert_eq!(arena.compute.compute[0].aux.fills.lock().unwrap().len(),1);
        s.hold_vm(&c,&a).unwrap();s.publish(&mut c).unwrap();s.retire(&mut c).unwrap();
        // Cross-VM switch on unit 1 runs full scrub.
        let k=s.claim_compute_for(&arena.compute,&mut c,Some(b.id)).unwrap().unwrap();
        assert_eq!(k,1);
        assert!(s.compute_needs_full_work(1));
        assert_eq!(arena.compute.compute[1].context_store.fills.lock().unwrap().len(),2);
        assert_eq!(arena.compute.compute[1].preempt.fills.lock().unwrap().len(),2);
        s.hold_vm(&c,&b).unwrap();s.publish(&mut c).unwrap();s.retire(&mut c).unwrap();
        // Firmware recovery forces full scrub even for same VM.
        s.invalidate_scrub();
        let k=s.claim_compute_for(&arena.compute,&mut c,Some(a.id)).unwrap().unwrap();
        assert_eq!(k,0);
        assert!(s.compute_needs_full_work(0));
        assert_eq!(arena.compute.compute[0].context_store.fills.lock().unwrap().len(),2);
        // Cancelled preparation forces full scrub on next claim.
        s.release(&mut c);
        let k=s.claim_compute_for(&arena.compute,&mut c,Some(a.id)).unwrap().unwrap();
        assert_eq!(k,0);
        assert!(s.compute_needs_full_work(0));
        assert_eq!(arena.compute.compute[0].context_store.fills.lock().unwrap().len(),3);
        s.hold_vm(&c,&a).unwrap();s.publish(&mut c).unwrap();s.retire(&mut c).unwrap();
    }

    #[test]fn pass_same_vm_reuse_skips_bulk_scrub_and_preserves_tpc_dirty_for_full_scrub(){
        let mut o=Objects::new();let mut s=Slots::new().unwrap();let arena=arenas(&mut o);
        let a=vm(1);let b=vm(2);
        let retire=|s:&mut Slots,k:usize,owner:&sync::Arc<g16::vm::VmState>|{
            let mut c=Claims::new();c.pass[0]=k as u32;c.pass_mask=1<<k;
            s.hold_vm(&c,owner).unwrap();s.publish(&mut c).unwrap();s.retire(&mut c).unwrap();
        };
        // First use of slots 0 and 1 runs full scrub.
        s.claim_pass_for(&arena.render,0,Some(a.id)).unwrap();
        arena.render.set_dirty(0,0x8000,0x4000).unwrap();
        retire(&mut s,0,&a);
        s.claim_pass_for(&arena.render,1,Some(a.id)).unwrap();
        retire(&mut s,1,&a);
        let p0=&arena.render.passes[0];
        assert_eq!(p0.aux.fills.lock().unwrap().len(),1);
        assert_eq!(p0.scene.fills.lock().unwrap().last(),Some(&(0,0x4000)));
        assert_eq!(p0.tpc.fills.lock().unwrap().len(),1);
        // Same-VM clean reuse of slot 0: clears tilemap and active heap(0x200) only; skips aux/tpc/scratch/scene/its/pre.
        s.claim_pass_for(&arena.render,0,Some(a.id)).unwrap();
        assert_eq!(p0.aux.fills.lock().unwrap().len(),1);
        assert_eq!(p0.scene.fills.lock().unwrap().len(),1);
        assert_eq!(p0.ta_scratch.fills.lock().unwrap().len(),1);
        assert_eq!(p0.fs_scratch.fills.lock().unwrap().len(),1);
        assert_eq!(p0.scene_user.fills.lock().unwrap().len(),1);
        assert_eq!(p0.scene_list.fills.lock().unwrap().len(),1);
        assert_eq!(p0.tpc.fills.lock().unwrap().len(),1);
        assert_eq!(p0.its.fills.lock().unwrap().len(),1);
        assert_eq!(p0.pre[0].fills.lock().unwrap().len(),1);
        assert_eq!(p0.pre[1].fills.lock().unwrap().len(),1);
        assert_eq!(p0.pre[2].fills.lock().unwrap().len(),1);
        assert_eq!(p0.tilemap.fills.lock().unwrap().last(),Some(&(0,0x4000)));
        assert_eq!(p0.heap.fills.lock().unwrap().last(),Some(&(0,0x200)));
        // Preserved tpc_dirty high-water mark is still cleared on cross-VM switch.
        arena.render.set_dirty(0,0x2000,0x1000).unwrap();
        retire(&mut s,0,&a);
        s.claim_pass_for(&arena.render,1,Some(a.id)).unwrap();
        retire(&mut s,1,&a);
        s.claim_pass_for(&arena.render,0,Some(b.id)).unwrap();
        assert_eq!(p0.aux.fills.lock().unwrap().len(),2);
        assert_eq!(p0.scene.fills.lock().unwrap().len(),2);
        assert_eq!(p0.scene_list.fills.lock().unwrap().len(),2);
        assert_eq!(p0.its.fills.lock().unwrap().len(),2);
        assert_eq!(p0.pre[0].fills.lock().unwrap().len(),2);
        assert_eq!(p0.tpc.fills.lock().unwrap().last(),Some(&(0,0x8000)));
        assert_eq!(p0.tilemap.fills.lock().unwrap().last(),Some(&(0,0x1000)));
        assert_eq!(p0.heap.fills.lock().unwrap().last(),Some(&(0,0x4000)));
    }

    #[test]fn forty_eight_render_passes_and_sixty_four_compute_units_are_disjoint_in_mesa_hole(){
        assert_eq!(g16::hw::sizes::RENDER_SLOTS, 48);
        assert_eq!(g16::hw::sizes::COMPUTE_UNITS, 64);
        assert_eq!(g16::hw::sizes::COMPUTE_PIPES, 16);
        assert_eq!(g16::hw::sizes::FLIGHTS, 64);
        let mut o=Objects::new();
        let pools=PoolSet::new(&mut o,&g16::object::Factory).unwrap();
        for idx in 0..g16::hw::sizes::EXT_PB_SLOTS {
            let local=(g16::hw::sizes::BASE_PB_SLOTS+idx) as u64;
            let hw_slot=(g16::hw::sizes::WARM_PB_SLOTS+idx) as u32;
            let ext=g16::pools::Allocator::new_at(&mut o,&g16::object::Factory,local,hw_slot,pools.heap(),g16::slots::Placement::Base).unwrap();
            assert_eq!(ext.refs().unwrap().parameter_id,hw_slot);
        }
        for k in 0..g16::hw::sizes::COMPUTE_UNITS as u64 {
            g16::slots::ComputeSlot::new_shared_in(&mut o,&g16::object::Factory,k,&crate::g16::object::test_unit_cmds(k)).unwrap();
        }
        let pl=g16::slots::Placement::Base;
        for w in 0..g16::hw::sizes::COMPUTE_UMA_WINDOWS as u64 {
            o.alloc(g16::object::Request{size:pl.pool_bytes(),class:g16::object::Class::Shared,placement:g16::object::Placement::Anywhere,offset:0,client:Some((pl.pool(w),g16::hw::pte::LEAF_NC)),lower:None,cpu:false}).unwrap();
            g16::graph::alloc(&mut o,pl.freelist_bytes(),g16::object::Class::Shared,g16::graph::Client::nc(pl.freelist(w)),0,false).unwrap();
            g16::graph::alloc(&mut o,0x4000,g16::object::Class::Shared,g16::graph::Client::nc(pl.state(w)+g16::hw::client::COMPUTE_LIST_OFF),0,false).unwrap();
        }
        let mut scene_lists=Vec::new();
        let count_client=|objs:&Objects|objs.objects.iter().filter(|a|a.gva.is_some()).count();
        for k in 0..g16::hw::sizes::RENDER_SLOTS as u64 {
            let pass=g16::slots::PassSlot::new(&mut o, k, 1, &crate::g16::object::test_cmds((k) as u64), 0).unwrap();
            let va=pass.refs().scene_list;
            assert_ne!(va,0);
            assert!(!scene_lists.contains(&va),"each pass slot must own a distinct scene_list");
            scene_lists.push(va);
        }
        // Every demand-grown extension tier stays strictly within MAX_CLIENT (512) per batch.
        for &(start, end) in &g16::resources::EXT_RENDER_TIERS {
            let mut ot = Objects::new();
            for k in start..end {
                g16::slots::PassSlot::new(&mut ot, k as u64, 1, &crate::g16::object::test_cmds((k as u64) as u64), 0).unwrap();
            }
            let tier_maps = count_client(&ot);
            assert!(
                tier_maps <= g16::hw::sizes::MAX_CLIENT,
                "tier {start}..{end} client maps {tier_maps} > MAX_CLIENT"
            );
        }
        let mut aliases=Vec::new();
        for a in &o.objects {
            if let Some(g)=a.gva {
                let base=g-a.offset as u64;
                assert_eq!(base&0x3fff,0);
                assert!(base>=0x7000000000 && base+a.mapped as u64<=0x7100000000);
                // Must stay disjoint from the dynamic client range 0x7040000000..0x7080000000.
                assert!(base+a.mapped as u64<=0x7040000000 || base>=0x7080000000,
                    "overlap with dynamic client range: {:#x}..{:#x}", base, base+a.mapped as u64);
                aliases.push((base,base+a.mapped as u64));
            }
        }
        aliases.sort();
        for w in aliases.windows(2) {
            assert!(w[0].1<=w[1].0,"overlap {:x?} {:x?}",w[0],w[1]);
        }
    }

    #[test]fn decoupled_pb_allocator_supports_same_vm_pipelining_cross_vm_displacement_and_abort(){
        let mut o=Objects::new();let pools=PoolSet::new(&mut o,&g16::object::Factory).unwrap();
        let vm1=vm(1);let vm2=vm(2);let factory=g16::object::Factory;let budget=g16::budget::Budget::new().unwrap();
        let e1=g16::pools::PbEpoch::new(&factory,&vm1,g16::budget::Budget::reserve(&budget,1).unwrap().take().unwrap()).unwrap();
        e1.prepare(0,0x70c0000000,2048).unwrap();e1.check_assignment(0).unwrap();e1.expose();
        let e2=g16::pools::PbEpoch::new(&factory,&vm2,g16::budget::Budget::reserve(&budget,1).unwrap().take().unwrap()).unwrap();
        e2.prepare(1,0x70c0000000,2048).unwrap();e2.check_assignment(1).unwrap();e2.expose();
        let mut p=g16::pools::Pools::new(&driver::AsahiDrmDevice(device::Device));
        // Priming render on slot 0 (VM1).
        assert_eq!(p.pick_slot(&vm1,false),Some(0));
        let b1=p.bind(0,false);
        let a1=pools.prepare_in_flight(0,1,false).unwrap();
        assert_eq!(a1.uma_submitted,2);
        pools.publish_batch(0,2,1).unwrap();let sq=p.publish_flight(0);
        let d0=find_va(a1.uma_mgr[0]);
        assert_eq!(d0.class,g16::object::Class::FwCoherent);
        assert!(pools.flight_retired(0,2,1,true).unwrap());
        pools.note_retired(0,2,1).unwrap();
        assert!(pools.retired(0).unwrap());
        p.retire_flight(0, sq,&e1,b1,true).unwrap();
        // Same-VM pipelining: 3 concurrent renders share slot 0 with cumulative uma_submitted (4, 6, 8).
        assert!(p.can_pipeline(&vm1));
        assert!(!p.can_pipeline(&vm2));
        let desc_reads_before=d0.reads.load(std::sync::atomic::Ordering::Relaxed);
        let mut seqs=Vec::new();
        for draw in 2..=4u64 {
            assert_eq!(p.pick_slot(&vm1,draw>2),Some(0));
            let refs=pools.prepare_in_flight(0,draw,draw>2).unwrap();
            assert_eq!(refs.uma_submitted,draw*2);
            pools.publish_batch(0,refs.uma_submitted,1).unwrap();
            seqs.push(p.publish_flight(0));
        }
        assert_eq!(d0.reads.load(std::sync::atomic::Ordering::Relaxed),desc_reads_before,"post-publication render never snoops ASC-cached descriptor");
        assert!(!pools.retired(0).unwrap());
        assert!(pools.flight_retired(0,4,1,false).unwrap());
        assert!(!pools.flight_retired(0,4,1,true).unwrap());
        assert!(!pools.flight_retired(0,6,1,false).unwrap());
        pools.note_retired(0,4,1).unwrap();
        p.retire_flight(0, seqs[0],&e1,b1,true).unwrap();
        assert!(pools.flight_retired(0,6,1,false).unwrap());
        pools.note_retired(0,6,1).unwrap();
        p.retire_flight(0, seqs[1],&e1,b1,true).unwrap();
        assert!(pools.flight_retired(0,8,1,true).unwrap());
        pools.note_retired(0,8,1).unwrap();
        assert!(pools.retired(0).unwrap());
        assert_eq!(d0.reads.load(std::sync::atomic::Ordering::Relaxed),desc_reads_before);
        p.retire_flight(0, seqs[2],&e1,b1,true).unwrap();
        // Cross-VM switch drains and switches to slot 1 (displacing slot 0 upon clean retirement).
        assert_eq!(p.pick_slot(&vm2,false),Some(1));
        let b2=p.bind(1,false);
        let sq=p.publish_flight(1);
        p.retire_flight(1, sq,&e2,b2,true).unwrap();
        assert!(!p.exhausted());
        assert_eq!(p.needed_slots(),g16::hw::sizes::BASE_PB_SLOTS);
        // Normal cross-VM switch back to VM1 reuses displaced slot 0 rather than claiming slot 2.
        assert_eq!(p.pick_slot(&vm1,false),Some(0));
    }

    // Runnable independently with --exact resources::g15c_scs_intervals.
    #[test]
    fn g15c_scs_intervals() {
        use g16::hw::{client as c, sizes};
        use g16::slots::Placement;
        use std::ops::Range;

        let lower = __LOWER_ALIAS__;
        let count = sizes::SCS_COMPUTE_UNITS as u64;
        let render = sizes::BASE_PB_SLOTS as u64;
        assert_eq!((count, render), (2, 2));
        let compute_pair = c::scs_compute_pool(0)..c::scs_compute_pool(count);
        let render_pair = c::scs_render_pool(0)..c::scs_render_pool(render);
        assert_eq!(compute_pair, 0x7060000000..0x7080000000);
        assert_eq!(render_pair, 0x70d0000000..0x70f0000000);
        assert_eq!(lower.start, 0x70f1000000);
        assert_eq!(lower.end, __SELF_CHECK__);
        assert!(lower.end + g16::hw::PAGE <= c::CLIENT_APERTURE.end);
        assert_eq!(c::DYNAMIC.end, compute_pair.start);
        assert_eq!(c::pb_heap(0) + c::PB_HEAP_SIZE, render_pair.start);
        let stride = c::SCS_POOL_WINDOW;
        let max = Placement::Scs { seeds: g16::rt::MAX_SCS_SEEDS };
        assert_eq!(max.check(), Ok(()));
        assert_eq!(max.seeds(), 64512);
        assert_eq!(Placement::Scs { seeds: max.seeds() + 512 }.check(), Err(E2BIG));
        let rows = max.seeds() as usize / g16::rt::SEEDS_PER_ROW as usize;
        assert!(rows * g16::fw::buffer::uma_pools::POOL_TABLE_STRIDE <= 0x4000);
        for i in 0..count {
            assert_eq!(max.freelist(i) + max.freelist_bytes() as u64, c::scs_compute_pool(i + 1));
            assert_eq!(c::scs_render_pool(i) + g16::rt::window_bytes(max.seeds()),
                       c::scs_render_pool(i + 1));
            assert!(max.list(i) + 0x4000 <= max.state(i) + c::COMPUTE_PREEMPT_OFF);
            assert!(max.state(i) + c::COMPUTE_CONTEXT_OFF + 0x80000 <= c::scs_compute_records(i + 1));
            let record = c::scs_render_records(i);
            assert!(record + c::RENDER_LIST_OFF + 0x4000 <= record + c::RENDER_DESCRIPTOR_OFF);
            assert!(record + c::RENDER_DESCRIPTOR_OFF + 0x4000 <= c::render_base(i + 1));
        }
        assert!(c::scs_compute_records(count) <= c::PB_HEAP);
        assert_eq!((sizes::BASE_RENDER_SLOTS, sizes::RENDER_SLOTS), (2, 48));
        for i in 0..sizes::RENDER_SLOTS as u64 {
            let (tpc, map) = if i < sizes::BASE_RENDER_SLOTS as u64 {
                (c::TPC_SIZE, c::TILEMAP_SIZE)
            } else {
                (c::TPC_SLOT_SIZE, c::TILEMAP_SLOT_SIZE)
            };
            assert!(c::TPC + c::pass_off(i) + tpc <= c::pass_tilemap(i));
            assert!(c::pass_tilemap(i) + map <= c::pass_base(i + 1));
            assert!(c::pass_base(i + 1) <= c::DYNAMIC.start);
        }

        // Half-open ranges allow touching endpoints. Mutate just the stride.
        let overlaps = |a: Range<u64>, b: Range<u64>| a.start < b.end && b.start < a.end;
        let ct = c::CT..c::CT + c::CT_SIZE;
        let large = c::large_compute_pool(0)..c::large_compute_pool(sizes::LARGE_COMPUTE_UMA_WINDOWS as u64);
        for (width, collision) in [(stride, false), (2 * stride, true)] {
            let pair = |start: u64, n: u64| start..start.checked_add(n.checked_mul(width).unwrap()).unwrap();
            assert_eq!(overlaps(pair(render_pair.start, render), ct.clone()), collision);
            assert_eq!(overlaps(pair(compute_pair.start, count), large.clone()), collision);
            assert_eq!(overlaps(pair(render_pair.start, render), lower.clone()), collision);
            assert_eq!(pair(render_pair.start, render).end > c::CLIENT_APERTURE.end, collision);
        }
    }

    #[test]
    fn g15c_render_scs_population_is_atomic_and_immutable() {
        use g16::{object::{Factory, FAIL_FW_ALLOC}, rt::ScsSeeds};
        __SCS_POOLS__
        struct Arena {
            pools: PoolSet,
            scs: sync::SetOnce<ScsPools>,
        }
        impl Arena {
            __ENSURE_SCS__
        }
        let vm = mmu::Vm::new();
        let mut base = Objects::new();
        let arena = Arena { pools: PoolSet::new(&mut base, &Factory).unwrap(), scs: sync::SetOnce::new() };
        let one = ScsSeeds { needed: 48640, pool: 48640 };
        // Warm both descriptor leases so failure indices cover just the private
        // auxiliary, pool, freelist and row table of each base allocator.
        let mut warm = Objects::new();
        drop(arena.pools.scs(&mut warm, &Factory, one.pool).unwrap());
        drop(warm);
        for failure in 1..=8 {
            FAIL_FW_ALLOC.with(|c| c.set(failure));
            assert_eq!(arena.ensure_scs(&Factory, &vm, one), Err(ENOMEM));
            assert!(arena.scs.as_ref().is_none());
            assert_eq!(arena.pools.seeds(), g16::rt::BASE_SEEDS);
        }
        arena.ensure_scs(&Factory, &vm, one).unwrap();
        let scs = arena.scs.as_ref().unwrap();
        let objects = &scs._objects.objects;
        for i in 0..2 {
            let start = g16::hw::client::scs_render_pool(i);
            for (address, size) in [(start, 190 << 20), (start + (190 << 20), 4 << 20)] {
                let obj = objects.iter().find(|obj| obj.gva == Some(address)).unwrap();
                assert_eq!(obj.size, size);
                assert!(base.objects.iter().all(|b| b.gva != obj.gva));
            }
        }
        arena.ensure_scs(&Factory, &vm, one).unwrap();
        let larger = ScsSeeds { needed: 49152, pool: 49152 };
        assert_eq!(arena.ensure_scs(&Factory, &vm, larger), Err(E2BIG));
        assert_eq!(arena.scs.as_ref().unwrap().pools.seeds(), one.pool);
        assert_eq!(arena.pools.seeds(), g16::rt::BASE_SEEDS);
    }

    #[test]fn render_allocators_use_distinct_uma_slots_within_firmware_window(){
        let mut o=Objects::new();
        let f=g16::object::Factory;
        let pools=PoolSet::new_with_slots(&mut o,&f,[7,8]).unwrap();
        assert_eq!(pools.unit(0).unwrap().id(),7);
        assert_eq!(pools.unit(1).unwrap().id(),8);
        let scs=pools.scs(&mut o,&f,g16::hw::sizes::FREELIST_SEED + 512).unwrap();
        assert_eq!(scs.unit(0).unwrap().id(),7);
        assert_eq!(scs.unit(1).unwrap().id(),8);
        assert_eq!(
            g16::pools::Allocator::new_at(
                &mut o,
                &f,
                g16::hw::sizes::MAX_VM_PB_SLOTS as u64,
                0,
                pools.heap(),
                g16::slots::Placement::Base
            ).err(),
            Some(EINVAL)
        );
        assert_eq!(
            g16::pools::Allocator::new_at(
                &mut o,
                &f,
                0,
                g16::hw::sizes::PB_SLOTS as u32,
                pools.heap(),
                g16::slots::Placement::Base
            ).err(),
            Some(EINVAL)
        );
        let mut uma_slots=Vec::new();
        for k in 0..g16::hw::sizes::PB_SLOTS {
            let local=(k % g16::hw::sizes::MAX_VM_PB_SLOTS) as u64;
            let alloc=g16::pools::Allocator::new_at(&mut o,&f,local,k as u32,pools.heap(),g16::slots::Placement::Base).unwrap();
            let refs=alloc.prepare_in_flight(1,false).unwrap();
            assert_eq!(refs.parameter_id,k as u32);
            let desc=find_va(refs.uma_mgr[0]);
            let slot_id=desc.r32(8).unwrap();
            let expected=g16::hw::engine::RENDER_UMA_SLOT+k as u32;
            assert_eq!(slot_id,expected);
            assert!(slot_id>=33 && slot_id<=64);
            assert!(!uma_slots.contains(&slot_id));
            uma_slots.push(slot_id);
            // Tampering with the descriptor UMA slot ID is rejected before publication.
            desc.write(8,&(expected+1).to_le_bytes()).unwrap();
            assert_eq!(alloc.prepare_in_flight(1,false).err(),Some(EINVAL));
        }
    }

    #[test]fn pb_slots_displace_in_publication_order_not_retirement_order(){
        // Renders on different render pairs can be observed retiring out of publication order.
        // Displacement follows the publication sequence: the later render displaces the
        // earlier slot, never the reverse.
        let vm1=vm(1);let vm2=vm(2);let vm3=vm(3);
        let factory=g16::object::Factory;let budget=g16::budget::Budget::new().unwrap();
        let mk_epoch=|owner:&sync::Arc<g16::vm::VmState>,slot:usize|{
            let e=g16::pools::PbEpoch::new(&factory,owner,g16::budget::Budget::reserve(&budget,1).unwrap().take().unwrap()).unwrap();
            e.prepare(slot,0x70c0000000,2048).unwrap();e.check_assignment(slot).unwrap();e.expose();
            e
        };
        let mut p=g16::pools::Pools::new(&driver::AsahiDrmDevice(device::Device));
        let e1=mk_epoch(&vm1,0);
        let b1=p.bind(0,false);let s1=p.publish_flight(0);
        let e2=mk_epoch(&vm2,1);
        let b2=p.bind(1,false);let s2=p.publish_flight(1);
        assert!(s2>s1);
        // The later render is observed first; the earlier slot is still in flight.
        p.retire_flight(1, s2, &e2, b2, true).unwrap();
        assert_eq!(p.pick_slot_in_mask_blocks_mode(&vm3,false,0b11,0,0,false),None);
        p.retire_flight(0, s1, &e1, b1, true).unwrap();
        // Slot 0 ran before slot 1's render: displaced. Slot 1 holds the newest render.
        assert_eq!(p.pick_slot_in_mask_blocks_mode(&vm3,false,0b11,0,0,false),Some(0));
        assert_eq!(p.pick_slot_in_mask_blocks_mode(&vm3,false,0b10,1,0,false),None);
        assert!(!p.exhausted_for_mask_mode(&vm3,0b11,0,false));
        // A render published after both displaces slot 1 too.
        let e3=mk_epoch(&vm3,2);
        let b3=p.bind(2,false);let s3=p.publish_flight(2);
        p.retire_flight(2, s3, &e3, b3, true).unwrap();
        assert_eq!(p.pick_slot_in_mask_blocks_mode(&vm3,false,0b10,1,0,false),Some(1));
    }

    #[test]fn abandoned_pb_slot_returns_after_a_later_render_retires(){
        // linux#5523: a passed abort quarantines its allocator slot only until a render
        // published after it retires normally on another slot, once none is left in flight.
        let vm1=vm(1);let vm2=vm(2);
        let factory=g16::object::Factory;let budget=g16::budget::Budget::new().unwrap();
        let mk_epoch=|owner:&sync::Arc<g16::vm::VmState>,slot:usize|{
            let e=g16::pools::PbEpoch::new(&factory,owner,g16::budget::Budget::reserve(&budget,1).unwrap().take().unwrap()).unwrap();
            e.prepare(slot,0x70c0000000,2048).unwrap();e.check_assignment(slot).unwrap();e.expose();
            e
        };
        let mut p=g16::pools::Pools::new(&driver::AsahiDrmDevice(device::Device));
        // vm2 renders on slot 0; vm1's two renders on slot 1 are in flight behind it.
        let e0=mk_epoch(&vm2,0);let b0=p.bind(0,false);let s0=p.publish_flight(0);
        let e1=mk_epoch(&vm1,1);p.bind(1,false);p.hold_alloc(1,&vm1,None,None).unwrap();
        p.publish_flight(1);p.publish_flight(1);
        // A recovery aborts the first.
        p.quarantine_flight(1,Some(e1.clone()));
        assert_eq!(p.quarantined_mask(),1<<1);
        assert_eq!(p.stats().quarantined,1);
        // Published before the abort: its retirement releases nothing.
        p.retire_flight(0,s0,&e0,b0,true).unwrap();
        assert_eq!(p.quarantined_mask(),1<<1);
        // A later render retires while slot 1 still has one in flight: not yet.
        let e2=mk_epoch(&vm2,2);let b2=p.bind(2,false);let s2=p.publish_flight(2);
        p.retire_flight(2,s2,&e2,b2,true).unwrap();
        assert_eq!(p.quarantined_mask(),1<<1);
        // The second aborts too. Only a render published after that releases the slot.
        p.quarantine_flight(1,None);
        assert_eq!(p.pick_slot_in_mask_blocks_mode(&vm1,false,1<<1,1,0,false),None);
        let e3=mk_epoch(&vm2,0);let b3=p.bind(0,false);let s3=p.publish_flight(0);
        p.retire_flight(0,s3,&e3,b3,true).unwrap();
        assert_eq!(p.quarantined_mask(),0);
        assert_eq!((p.stats().quarantined,p.stats().released),(0,1));
        // Healthy and displaced again; nothing on it is reused, so it starts a fresh epoch.
        assert!(p.reusable(1,&vm1).is_none());
        assert_eq!(p.pick_slot_in_mask_blocks_mode(&vm1,false,1<<1,1,0,false),Some(1));
        assert!(!p.exhausted());
        // Released once: a later render changes nothing.
        let e4=mk_epoch(&vm2,2);let b4=p.bind(2,false);let s4=p.publish_flight(2);
        p.retire_flight(2,s4,&e4,b4,true).unwrap();
        assert_eq!(p.stats().released,1);
    }

    #[test]fn multi_active_pools_allow_warm_cross_vm_reuse_and_gate_cold_initbm(){
        let vm1=vm(1);let vm2=vm(2);let vm3=vm(3);
        let factory=g16::object::Factory;let budget=g16::budget::Budget::new().unwrap();
        let mk_epoch=|owner:&sync::Arc<g16::vm::VmState>,slot:usize|{
            let e=g16::pools::PbEpoch::new(&factory,owner,g16::budget::Budget::reserve(&budget,1).unwrap().take().unwrap()).unwrap();
            e.prepare(slot,0x70c0000000,2048).unwrap();e.check_assignment(slot).unwrap();e.expose();
            e
        };
        let mut p=g16::pools::Pools::new(&driver::AsahiDrmDevice(device::Device));
        // Prime VM1 on slot 0 and VM2 on slot 1 (drained InitBM).
        let e1=mk_epoch(&vm1,0);
        assert_eq!(p.pick_slot_within(&vm1,false,2),Some(0));
        let b1=p.bind(0,false);let sq=p.publish_flight(0);p.retire_flight(0, sq,&e1,b1,true).unwrap();
        let e2=mk_epoch(&vm2,1);
        assert_eq!(p.pick_slot_within(&vm2,false,2),Some(1));
        let b2=p.bind(1,false);let sq=p.publish_flight(1);p.retire_flight(1, sq,&e2,b2,true).unwrap();
        // VM1 starts a render on warm slot 0 (no InitBM).
        assert_eq!(p.pick_slot_within(&vm1,false,2),Some(0));
        assert!(p.reusable(0,&vm1).is_some());
        let b1=p.bind(0,true);let s1=p.publish_flight(0);
        assert_eq!(p.slot_inflight(0),1);
        assert_eq!(p.slot_inflight(1),0);
        // While VM1 is live on slot 0 (behind=true):
        // - Warm VM2 pipelines onto its own slot 1 without InitBM or drain.
        // - Cold VM3 has no warm slot and returns None so the engine drains before InitBM.
        assert!(p.can_pipeline_within(&vm2,2));
        assert_eq!(p.pick_slot_within(&vm2,true,2),Some(1));
        assert!(!p.can_pipeline_within(&vm3,2));
        assert_eq!(p.pick_slot_within(&vm3,true,2),None);
        // VM2 publishes on slot 1 concurrently with VM1 on slot 0.
        let b2=p.bind(1,true);let s2=p.publish_flight(1);
        assert_eq!(p.slot_inflight(0),1);
        assert_eq!(p.slot_inflight(1),1);
        // Neither in-flight slot is displaced while live.
        assert!(!p.exhausted());
        // Both retire cleanly in order.
        p.retire_flight(0, s1,&e1,b1,true).unwrap();
        assert_eq!(p.slot_inflight(0),0);
        assert_eq!(p.slot_inflight(1),1);
        p.retire_flight(1, s2,&e2,b2,true).unwrap();
        assert_eq!(p.slot_inflight(1),0);
        // Recovery invalidation clears warm reuse for BOTH slots so both VMs drain for InitBM.
        p.invalidate();
        assert!(!p.can_pipeline_within(&vm1,2));
        assert!(!p.can_pipeline_within(&vm2,2));
    }

    #[test]fn render_hang_after_cross_vm_use_recovers_via_lazy_pb_slot_and_displaces_survivor(){
        let vm1=vm(1);let vm2=vm(2);let vm3=vm(3);let vm4=vm(4);
        let factory=g16::object::Factory;let budget=g16::budget::Budget::new().unwrap();
        let mk_epoch=|owner:&sync::Arc<g16::vm::VmState>,slot:usize|{
            let e=g16::pools::PbEpoch::new(&factory,owner,g16::budget::Budget::reserve(&budget,1).unwrap().take().unwrap()).unwrap();
            e.prepare(slot,0x70c0000000,2048).unwrap();e.check_assignment(slot).unwrap();e.expose();
            e
        };
        let mut p=g16::pools::Pools::new(&driver::AsahiDrmDevice(device::Device));
        // Exact live cross-VM sequence: VM1 on slot 0 -> VM2 on slot 1 -> VM1 on slot 0.
        let e1=mk_epoch(&vm1,0);
        assert_eq!(p.pick_slot_within(&vm1,false,2),Some(0));
        let b=p.bind(0,false);let sq=p.publish_flight(0);p.retire_flight(0, sq,&e1,b,true).unwrap();
        let e2=mk_epoch(&vm2,1);
        assert_eq!(p.pick_slot_within(&vm2,false,2),Some(1));
        let b=p.bind(1,false);let sq=p.publish_flight(1);p.retire_flight(1, sq,&e2,b,true).unwrap();
        let e1b=mk_epoch(&vm1,0);
        assert_eq!(p.pick_slot_within(&vm1,false,2),Some(0));
        let b=p.bind(0,false);let sq=p.publish_flight(0);p.retire_flight(0, sq,&e1b,b,true).unwrap();
        // VM3 switches to slot 1 with a fresh epoch and hangs: recovery invalidates epochs
        // and quarantines slot 1 while retaining BOTH the prior owner (e2) and fresh epoch (e3).
        let e3=mk_epoch(&vm3,1);
        assert_eq!(p.pick_slot_within(&vm3,false,2),Some(1));
        let _=p.bind(1,false);p.publish_flight(1);
        p.invalidate();
        p.quarantine_flight(1,Some(e3.clone()));
        // e2 is slot 1's prior owner and VM2's last retired epoch.
        assert_eq!(sync::Arc::strong_count(&e2),3,"prior slot owner epoch must stay mapped");
        assert_eq!(sync::Arc::strong_count(&e3),2,"aborted fresh epoch must stay mapped");
        // Render class must NOT wedge: slot 2 is fresh and needed_slots advances to 3.
        assert!(!p.exhausted());
        assert_eq!(p.needed_slots(),3);
        // Pre-hang job with only 2 prepared PB slots sees per-job exhaustion (no EAGAIN spin),
        // while a post-hang job with 3 prepared PB slots claims recovery slot 2.
        assert!(p.exhausted_for_within(&vm4,2));
        assert!(!p.exhausted_for_within(&vm4,3));
        assert_eq!(p.pick_slot_within(&vm4,false,3),Some(2));
        let e4=mk_epoch(&vm4,2);
        let b=p.bind(2,false);let sq=p.publish_flight(2);p.retire_flight(2, sq,&e4,b,true).unwrap();
        // Published after the hang, it also releases slot 1 (linux#5523); e2 and e3 stay mapped.
        assert_eq!(p.quarantined_mask(),0);
        assert_eq!(sync::Arc::strong_count(&e3),2,"aborted fresh epoch stays retained");
        // Clean retirement on slot 2 displaces surviving slot 0 back to reusable!
        assert!(!p.exhausted_for_within(&vm1,3));
        assert_eq!(p.pick_slot_within(&vm1,false,3),Some(0));
        let e1c=mk_epoch(&vm1,0);
        let b=p.bind(0,false);let sq=p.publish_flight(0);p.retire_flight(0, sq,&e1c,b,true).unwrap();
        // Subsequent cross-VM render reuses a displaced slot (does not consume slot 3).
        assert!(matches!(p.pick_slot_within(&vm2,false,3),Some(1|2)));
        // An unrelated compute hang calling invalidate() does not wedge render either.
        p.invalidate();
        assert!(!p.exhausted());
        assert!(matches!(p.pick_slot_within(&vm2,false,3),Some(1|2)));
    }

    #[test]fn pb_recovery_slots_survive_four_render_hangs_and_exhaust_cleanly_at_limit(){
        let vm1=vm(1);let vm2=vm(2);let vm3=vm(3);
        let factory=g16::object::Factory;let budget=g16::budget::Budget::new().unwrap();
        let mk_epoch=|owner:&sync::Arc<g16::vm::VmState>,slot:usize|{
            let e=g16::pools::PbEpoch::new(&factory,owner,g16::budget::Budget::reserve(&budget,1).unwrap().take().unwrap()).unwrap();
            e.prepare(slot,0x70c0000000,2048).unwrap();e.check_assignment(slot).unwrap();e.expose();
            e
        };
        let warm=g16::hw::sizes::WARM_PB_SLOTS;
        let ext=g16::hw::sizes::EXT_PB_SLOTS;
        let total=g16::hw::sizes::PB_SLOTS;
        let mut p=g16::pools::Pools::new(&driver::AsahiDrmDevice(device::Device));
        // A VM bound to [0, 1] with all 4 recovery spares (16..20) survives 4 hangs cleanly
        // and keeps 2 healthy slots (18, 19) for cross-VM switching.
        let vm_mask:u32=(1u32<<0)|(1u32<<1)|(((1u32<<ext)-1)<<warm);
        for (i,expected) in [0usize,1,warm,warm+1].iter().enumerate() {
            let slot=p.pick_slot_in_mask_blocks_mode(&vm1,false,vm_mask,0,0,false).unwrap();
            assert_eq!(slot,*expected);
            p.publish_flight(slot);
            p.invalidate();
            p.quarantine_flight(slot,None);
            assert_ne!(p.quarantined_mask() & (1u32<<slot), 0);
            assert!(!p.exhausted_for_mask_mode(&vm1,vm_mask,0,false));
            assert_eq!(p.needed_slots(),(2+i+1).min(total));
        }
        // The first clean render on a surviving spare, published after the hangs, releases all
        // four (linux#5523).
        let s_a=warm+2;
        assert_eq!(p.pick_slot_in_mask_blocks_mode(&vm1,false,vm_mask,0,0,false),Some(s_a));
        let ea=mk_epoch(&vm1,s_a);
        let b=p.bind(s_a,false);let sq=p.publish_flight(s_a);p.retire_flight(s_a, sq,&ea,b,true).unwrap();
        assert_eq!(p.quarantined_mask(),0);
        assert_eq!(p.stats().released,4);
        assert_eq!(p.needed_slots(),2);
        // A 5th hang, on s_a: the released slots carry every VM on.
        p.publish_flight(s_a);
        p.invalidate();
        p.quarantine_flight(s_a,None);
        assert_eq!(p.quarantined_mask(),1u32<<s_a);
        for v in [&vm1,&vm2,&vm3] {
            assert!(!p.exhausted_for_mask_mode(v,vm_mask,0,false));
        }

        // Hangs with no render retiring in between hold their slots: with all but the last
        // global slot quarantined, VM2 claims it, and its clean render releases the others.
        let mut q=g16::pools::Pools::new(&driver::AsahiDrmDevice(device::Device));
        for _ in 0..(total - 1) {
            let slot=q.pick_slot(&vm1,false).unwrap();
            q.publish_flight(slot);
            q.quarantine_flight(slot,None);
            assert!(!q.exhausted());
        }
        let last=total-1;
        assert_eq!(q.pick_slot(&vm2,false),Some(last));
        let qlast=mk_epoch(&vm2,last);
        let qb=q.bind(last,false);
        let sq=q.publish_flight(last);
        assert!(!q.exhausted_for(&vm3)); // in-flight: waits for drain first
        q.retire_flight(last, sq,&qlast,qb,true).unwrap();
        assert_eq!(q.quarantined_mask(),0);
        assert_eq!(q.stats().released,(total-1) as u64);
        assert!(!q.exhausted());
        assert!(!q.exhausted_for(&vm1));
        assert!(!q.exhausted_for(&vm3));
        // Every slot aborted with none left to run a later render: exhausted cleanly.
        let mut r=g16::pools::Pools::new(&driver::AsahiDrmDevice(device::Device));
        for _ in 0..total {
            let slot=r.pick_slot(&vm1,false).unwrap();
            r.publish_flight(slot);
            r.quarantine_flight(slot,None);
        }
        assert!(r.exhausted());
        assert!(r.exhausted_for(&vm2));
    }

    #[test]fn recovery_invalidate_scrub_survives_in_flight_retirement(){
        let mut o=Objects::new();let mut s=Slots::new().unwrap();let arena=arenas(&mut o);
        let a=vm(1);
        // Prime unit 0 and unit 1 so unit 0 is clean for same-VM reuse.
        let mut c0=Claims::new();
        assert_eq!(s.claim_compute_for(&arena.compute,&mut c0,Some(a.id)).unwrap(),Some(0));
        s.hold_vm(&c0,&a).unwrap();s.publish(&mut c0).unwrap();
        // Recovery fires while unit 0 is still in flight.
        s.invalidate_scrub();
        s.retire(&mut c0).unwrap();
        // Displace unit 0 via unit 1 (published after recovery -> clean).
        let mut c1=Claims::new();
        assert_eq!(s.claim_compute_for(&arena.compute,&mut c1,Some(a.id)).unwrap(),Some(1));
        s.hold_vm(&c1,&a).unwrap();s.publish(&mut c1).unwrap();s.retire(&mut c1).unwrap();
        // Next claim of unit 0 by the same VM must still perform a full scrub!
        let k=s.claim_compute_for(&arena.compute,&mut c0,Some(a.id)).unwrap().unwrap();
        assert_eq!(k,0);
        assert!(s.compute_needs_full_work(0));
        assert_eq!(arena.compute.compute[0].context_store.fills.lock().unwrap().len(),2);
        s.hold_vm(&c0,&a).unwrap();s.publish(&mut c0).unwrap();s.retire(&mut c0).unwrap();
        // Same invariant for render pass slots in flight across recovery.
        let mut r0=Claims::new();r0.pass[0]=0;r0.pass_mask=1;
        s.claim_pass_for(&arena.render,0,Some(a.id)).unwrap();
        s.hold_vm(&r0,&a).unwrap();s.publish(&mut r0).unwrap();
        s.invalidate_scrub();
        s.retire(&mut r0).unwrap();
        let mut r1=Claims::new();r1.pass[0]=1;r1.pass_mask=2;
        s.claim_pass_for(&arena.render,1,Some(a.id)).unwrap();
        s.hold_vm(&r1,&a).unwrap();s.publish(&mut r1).unwrap();s.retire(&mut r1).unwrap();
        s.claim_pass_for(&arena.render,0,Some(a.id)).unwrap();
        assert_eq!(arena.render.passes[0].scene.fills.lock().unwrap().len(),2);
    }

    #[test]fn pipelined_render_pass_slots_keep_forty_seven_in_flight(){
        let mut o=Objects::new();let mut s=Slots::new().unwrap();
        let mut passes=KVec::new();
        for k in 0..g16::hw::sizes::RENDER_SLOTS as u64 {
            let pass=g16::slots::PassSlot::new(&mut o, k, 1, &crate::g16::object::test_cmds((k) as u64), 0).unwrap();
            if k < g16::hw::sizes::BASE_RENDER_SLOTS as u64 {
                assert_eq!(pass.tpc.size as u64, g16::hw::client::TPC_SIZE);
                assert_eq!(pass.tilemap.size as u64, g16::hw::client::TILEMAP_SIZE);
            } else {
                assert_eq!(pass.tpc.size as u64, g16::hw::client::TPC_SLOT_SIZE);
                assert_eq!(pass.tilemap.size as u64, g16::hw::client::TILEMAP_SLOT_SIZE);
            }
            passes.push(pass,0).unwrap();
        }
        let arena=render_arena(passes);
        let a=vm(1);
        let b=vm(2);
        let mut live:Vec<Claims>=Vec::new();
        // Publish 47 concurrent passes in flight (slots 0..47), covering 4x11-pass and 6x7-pass
        // multi-pass bursts and exercising 64-bit pass_mask bits above bit 31. Claimed directly:
        // the pick functions keep two idle for a recovery and stop at 46.
        for k in 0..47usize {
            let mut c=Claims::new();
            c.pass[0]=k as u32;c.pass_mask=1u64<<k;
            s.claim_pass_for(&arena,k,Some(a.id)).unwrap();
            assert!(s.render_needs_full_work(k));
            s.hold_vm(&c,&a).unwrap();
            s.publish(&mut c).unwrap();
            live.push(c);
        }
        assert_eq!(s.render_published(),47);
        assert!(!s.pass_available(48)); // slot 47 is fresh, but one of the two kept idle
        assert!(!s.pass_available(47));
        // Retire 0 and 1 -> slot 0 is displaced and reusable while 45 others remain in flight.
        s.retire(&mut live[0]).unwrap();
        assert!(!s.pass_available(47)); // slot 0 not displaced yet
        s.retire(&mut live[1]).unwrap();
        assert!(s.pass_available(47)); // slot 0 displaced by slot 1!
        // Claim and publish bit 47 (slot 47) explicitly to prove zero 64-bit mask overflow.
        let mut c47=Claims::new();
        c47.pass[0]=47;c47.pass_count=1;c47.pass_mask=1u64<<47;
        s.claim_pass_for(&arena,47,Some(a.id)).unwrap();
        s.hold_vm(&c47,&a).unwrap();
        s.publish(&mut c47).unwrap();
        // Clean same-VM reuse of displaced slot 0 does not need full work write.
        s.claim_pass_for(&arena,0,Some(a.id)).unwrap();
        assert!(!s.render_needs_full_work(0));
        let mut c0=Claims::new();c0.pass[0]=0;c0.pass_mask=1;
        s.release(&mut c0);
        // Cancelled preparation or cross-VM switch forces full work write again.
        s.claim_pass_for(&arena,0,Some(b.id)).unwrap();
        assert!(s.render_needs_full_work(0));
        s.release(&mut c0);
        for c in live.iter_mut().skip(2) {
            s.retire(c).unwrap();
        }
        s.retire(&mut c47).unwrap();
        assert_eq!(s.render_published(),0);
    }

    #[test]fn abandoned_pass_slots_return_after_a_later_render_retires(){
        // linux#5523: a recovery aborts every pass slot in flight. The two kept idle leave one
        // to claim, and the next render that retires brings the abandoned ones back.
        let mut o=Objects::new();let mut s=Slots::new().unwrap();
        let mut passes=KVec::new();
        for k in 0..g16::hw::sizes::RENDER_SLOTS as u64 {
            passes.push(g16::slots::PassSlot::new(&mut o,k,1,&crate::g16::object::test_cmds(k), 0).unwrap(),0).unwrap();
        }
        let arena=render_arena(passes);
        let a=vm(1);let b=vm(2);
        let geo=g16::encode::Geometry{tpc_bytes:0x2000,tilemap_bytes:0x4000};
        let mut live:Vec<Claims>=Vec::new();
        let mut flight=0u64;
        while let Some(k)=s.pick_pass(&arena,&geo,0) {
            let mut c=Claims::new();c.pass[0]=k as u32;c.pass_count=1;c.pass_mask=1u64<<k;
            s.claim_pass_for(&arena,k,Some(a.id)).unwrap();
            s.hold_vm(&c,&a).unwrap();
            s.publish(&mut c).unwrap();
            flight|=1u64<<k;
            live.push(c);
        }
        assert_eq!(s.render_published(),46);
        for c in live.iter_mut() {
            s.abandon(c);
        }
        let counts=s.lifetime_counts()[1];
        assert_eq!((counts.abandoned,counts.fresh,counts.quarantined),(46,2,0));
        assert_eq!(s.quarantined_render_mask(),flight);
        assert!(!s.render_exhausted());
        // Another VM's render takes one of the two left; the other stays idle meanwhile.
        let k=s.pick_pass(&arena,&geo,0).unwrap();
        let mut c=Claims::new();c.pass[0]=k as u32;c.pass_count=1;c.pass_mask=1u64<<k;
        s.claim_pass_for(&arena,k,Some(b.id)).unwrap();
        s.hold_vm(&c,&b).unwrap();
        s.publish(&mut c).unwrap();
        assert!(s.pick_pass(&arena,&geo,0).is_none());
        assert!(!s.pass_available(48));
        s.retire(&mut c).unwrap();
        assert_eq!(s.stats.pass_releases,46);
        assert_eq!(s.quarantined_render_mask(),0);
        let counts=s.lifetime_counts()[1];
        assert_eq!((counts.abandoned,counts.retired,counts.fresh,counts.reusable),(0,47,1,47));
        assert!(s.pass_available(48));
        // A released slot is claimed again with a full scrub.
        let k=flight.trailing_zeros() as usize;
        s.claim_pass_for(&arena,k,Some(a.id)).unwrap();
        assert!(s.render_needs_full_work(k));
    }

    #[test]fn abandoned_compute_units_return_after_a_later_compute_retires(){
        let mut o=Objects::new();let mut s=Slots::new().unwrap();
        let a=vm(1);let b=vm(2);
        let factory=g16::object::Factory;
        let (bind_a, live_a, _) = g16::vm::test_live_token();
        let (bind_b, live_b, _) = g16::vm::test_live_token();
        let uma_a=g16::resources::SharedComputeUma::new(&factory,&bind_a,&a.vm,&live_a,0,0,g16::hw::sizes::BASE_COMPUTE_SEEDS).unwrap();
        let uma_b=g16::resources::SharedComputeUma::new(&factory,&bind_b,&b.vm,&live_b,1,0,g16::hw::sizes::BASE_COMPUTE_SEEDS).unwrap();
        drop(bind_a);drop(bind_b);
        let mut units_a=KVec::new();
        let mut units_b=KVec::new();
        for k in 0..g16::hw::sizes::COMPUTE_UNITS {
            units_a.push(g16::slots::ComputeSlot::new(&mut o,&factory,k as u64,&crate::g16::object::test_unit_cmds(k as u64)).unwrap(),0).unwrap();
            units_b.push(g16::slots::ComputeSlot::new(&mut o,&factory,k as u64,&crate::g16::object::test_unit_cmds(k as u64)).unwrap(),0).unwrap();
        }
        let prep_a=g16::resources::ComputeArena{compute:units_a,render:None,hw_slots:None,shared_uma:Some(uma_a)};
        let prep_b=g16::resources::ComputeArena{compute:units_b,render:None,hw_slots:None,shared_uma:Some(uma_b)};
        let mut live:Vec<Claims>=Vec::new();
        let mut flight=0u64;
        loop {
            let mut c=Claims::new();
            let Some(k)=s.claim_compute_for_pipe(&prep_a,&mut c,Some(a.id),0).unwrap() else { break; };
            c.compute_pipe=0;
            s.hold_vm(&c,&a).unwrap();
            s.hold_arenas(&c,&prep_a);
            s.publish(&mut c).unwrap();
            flight|=1u64<<k;
            live.push(c);
        }
        // COMPUTE_RESERVE = 1 leaves one fresh unit idle while 63 are published.
        assert_eq!(s.compute_published(),(g16::hw::sizes::COMPUTE_UNITS-1) as u32);
        for c in live.iter_mut() {
            s.abandon(c);
        }
        let counts=s.lifetime_counts()[0];
        assert_eq!((counts.abandoned,counts.fresh,counts.quarantined),((g16::hw::sizes::COMPUTE_UNITS-1) as u32,1,0));
        assert_eq!(s.quarantined_compute_mask(),flight);
        assert_eq!(s.abandoned_compute_pipes(),1);
        assert!(!s.compute_exhausted_within(g16::hw::sizes::COMPUTE_UNITS));
        // A clean compute on pipe 0 claims the reserved unit and releases all 63 abandoned units.
        let mut c=Claims::new();
        let k=s.claim_compute_for_pipe(&prep_b,&mut c,Some(b.id),0).unwrap().expect("reserved unit");
        assert_eq!(flight & (1u64<<k), 0);
        c.compute_pipe=0;
        s.hold_vm(&c,&b).unwrap();
        s.hold_arenas(&c,&prep_b);
        s.publish(&mut c).unwrap();
        assert!(!s.compute_available_in_mask(u64::MAX));
        s.retire(&mut c).unwrap();
        assert_eq!(s.stats.compute_releases,(g16::hw::sizes::COMPUTE_UNITS-1) as u64);
        assert_eq!(s.quarantined_compute_mask(),0);
        assert_eq!(s.abandoned_compute_pipes(),0);
        let k_rel=flight.trailing_zeros() as usize;
        let mut c2=Claims::new();
        let k2=s.claim_compute_for_pipe(&prep_b,&mut c2,Some(b.id),0).unwrap().expect("released unit");
        assert!(s.compute_needs_full_work(k2) || k2 != k_rel);
        s.release(&mut c2);
    }

    #[test]fn abandoned_compute_uma_slots_survive_forty_five_aborts_and_protect_dirty_records(){
        use core::sync::atomic::AtomicU32;
        use g16::hw::sizes::{BASE_COMPUTE_SEEDS, COMPUTE_UMA_SLOTS, COMPUTE_UNITS};
        use g16::resources::{pick_compute_uma_slot, ComputeArena, ComputeUmaOccupancy, SharedComputeUma};
        use g16::slots::ComputeSlot;
        let mut o=Objects::new();let mut s=Slots::new().unwrap();
        let factory=g16::object::Factory;
        let users=sync::Arc::new([const{AtomicU32::new(0)};COMPUTE_UMA_SLOTS],0).unwrap();
        let b=vm(5000);
        let (bind_b,live_b,_)=g16::vm::test_live_token();
        let occ_b=ComputeUmaOccupancy::acquire(&users,0);
        let uma_b=SharedComputeUma::new(&factory,&bind_b,&b.vm,&live_b,0,0,BASE_COMPUTE_SEEDS).unwrap();
        drop(bind_b);
        let mut units_b=KVec::new();
        for k in 0..COMPUTE_UNITS {
            units_b.push(ComputeSlot::new(&mut o,&factory,k as u64,&crate::g16::object::test_unit_cmds(k as u64)).unwrap(),0).unwrap();
        }
        let prep_b=ComputeArena{compute:units_b,render:None,hw_slots:None,shared_uma:Some(uma_b.clone())};
        // 45 consecutive faulting clients alongside bystander B on slot 0:
        // round 1 (1..=31) dirties rec 0 on slots 1..=31; after each fault, bystander B retires
        // on pipe 0 and releases the abandoned slot; round 2 (32..=45) picks rec 1 without
        // overwriting rec 0 and promotes a slot to permanent quarantine only after both records
        // are dirtied with no clean retirement on that slot in between.
        let mut first_rec:[Option<usize>;COMPUTE_UMA_SLOTS]=[None;COMPUTE_UMA_SLOTS];
        for i in 1..=45usize {
            let fvm=vm(5000 + i as u64);
            let (bind_f,live_f,_)=g16::vm::test_live_token();
            let slot=pick_compute_uma_slot(i, s.quarantined_compute_uma_mask(), &users).expect("free UMA slot");
            assert_ne!(slot, 0, "bystander slot 0 stays untouched");
            let occ_f=ComputeUmaOccupancy::acquire(&users, slot);
            let uma_f=SharedComputeUma::new(&factory,&bind_f,&fvm.vm,&live_f,slot,0,BASE_COMPUTE_SEEDS).unwrap();
            drop(bind_f);
            let mut uf=KVec::new();
            for k in 0..COMPUTE_UNITS {
                uf.push(ComputeSlot::new(&mut o,&factory,k as u64,&crate::g16::object::test_unit_cmds(k as u64)).unwrap(),0).unwrap();
            }
            let prep_f=ComputeArena{compute:uf,render:None,hw_slots:None,shared_uma:Some(uma_f.clone())};
            let rec=s.bind_compute_uma(&uma_f).unwrap().expect("clean UMA record");
            if let Some(prev_rec)=first_rec[slot] {
                assert_ne!(rec, prev_rec, "must not overwrite aborted record on slot {slot}");
            } else {
                first_rec[slot]=Some(rec);
            }
            let mut cf=Claims::new();
            let kf=s.claim_compute_for_pipe(&prep_f,&mut cf,Some(fvm.id),0).unwrap().expect("compute unit");
            cf.compute_pipe=0;
            cf.uma_rec=rec as u8;
            cf.uma_slot=slot as u8;
            s.hold_compute_slot(kf,&fvm,&prep_f).unwrap();
            s.publish(&mut cf).unwrap();
            s.note_compute_uma_published(&cf,&uma_f,1);
            s.abandon(&mut cf);
            drop(occ_f);
            assert!(s.compute_uma_quarantined(1u32 << slot));
            assert!(!s.compute_exhausted_within(COMPUTE_UNITS));
            // Bystander B retires cleanly on pipe 0 (slot 0), releasing slot if < 2 records dirty.
            let rec_b=s.bind_compute_uma(&uma_b).unwrap().expect("bystander record");
            let mut cb=Claims::new();
            let kb=s.claim_compute_for_pipe(&prep_b,&mut cb,Some(b.id),0).unwrap().expect("bystander unit");
            cb.compute_pipe=0;
            cb.uma_rec=rec_b as u8;
            cb.uma_slot=0;
            s.hold_compute_slot(kb,&b,&prep_b).unwrap();
            s.publish(&mut cb).unwrap();
            s.note_compute_uma_published(&cb,&uma_b,1);
            s.retire(&mut cb).unwrap();
            s.retire_compute_uma(&cb,&uma_b,1);
            if i <= 31 {
                assert!(!s.compute_uma_quarantined(1u32 << slot), "first abort on slot {slot} must release");
            } else {
                assert!(s.compute_uma_quarantined(1u32 << slot), "second consecutive abort on slot {slot} must permanently quarantine");
            }
        }
        // Clean retirement on a once-aborted slot clears its dirty record bit so it survives again.
        let clean_slot=20usize;
        assert!(!s.compute_uma_quarantined(1u32 << clean_slot));
        let cvm=vm(6000);
        let (bind_c,live_c,_)=g16::vm::test_live_token();
        let uma_c=SharedComputeUma::new(&factory,&bind_c,&cvm.vm,&live_c,clean_slot,0,BASE_COMPUTE_SEEDS).unwrap();
        drop(bind_c);
        let mut uc=KVec::new();
        for k in 0..COMPUTE_UNITS {
            uc.push(ComputeSlot::new(&mut o,&factory,k as u64,&crate::g16::object::test_unit_cmds(k as u64)).unwrap(),0).unwrap();
        }
        let prep_c=ComputeArena{compute:uc,render:None,hw_slots:None,shared_uma:Some(uma_c.clone())};
        let rec_c=s.bind_compute_uma(&uma_c).unwrap().expect("record 1 on once-aborted slot");
        assert_ne!(Some(rec_c), first_rec[clean_slot]);
        let mut cc=Claims::new();
        let kc=s.claim_compute_for_pipe(&prep_c,&mut cc,Some(cvm.id),0).unwrap().unwrap();
        cc.compute_pipe=0;cc.uma_rec=rec_c as u8;cc.uma_slot=clean_slot as u8;
        s.hold_compute_slot(kc,&cvm,&prep_c).unwrap();
        s.publish(&mut cc).unwrap();
        s.note_compute_uma_published(&cc,&uma_c,1);
        s.retire(&mut cc).unwrap();
        s.retire_compute_uma(&cc,&uma_c,1);
        // After a clean retirement on clean_slot, a later abort on clean_slot releases again.
        let rec_c2=s.bind_compute_uma(&uma_c).unwrap().expect("reset record");
        let mut cc2=Claims::new();
        let kc2=s.claim_compute_for_pipe(&prep_c,&mut cc2,Some(cvm.id),0).unwrap().unwrap();
        cc2.compute_pipe=0;cc2.uma_rec=rec_c2 as u8;cc2.uma_slot=clean_slot as u8;
        s.hold_compute_slot(kc2,&cvm,&prep_c).unwrap();
        s.publish(&mut cc2).unwrap();
        s.note_compute_uma_published(&cc2,&uma_c,1);
        s.abandon(&mut cc2);
        let rec_b=s.bind_compute_uma(&uma_b).unwrap().unwrap();
        let mut cb=Claims::new();
        let kb=s.claim_compute_for_pipe(&prep_b,&mut cb,Some(b.id),0).unwrap().unwrap();
        cb.compute_pipe=0;cb.uma_rec=rec_b as u8;cb.uma_slot=0;
        s.hold_compute_slot(kb,&b,&prep_b).unwrap();
        s.publish(&mut cb).unwrap();
        s.note_compute_uma_published(&cb,&uma_b,1);
        s.retire(&mut cb).unwrap();
        s.retire_compute_uma(&cb,&uma_b,1);
        assert!(!s.compute_uma_quarantined(1u32 << clean_slot));
        assert!(s.stats.compute_uma_releases >= 32);
        drop(occ_b);
    }

    #[test]fn compute_prefix_sizing_respects_reserve_after_retirement(){
        use g16::hw::sizes::COMPUTE_UNITS;
        use g16::resources::ComputeArena;
        use g16::slots::ComputeSlot;
        let mut o=Objects::new();let mut s=Slots::new().unwrap();
        let factory=g16::object::Factory;
        let mut units=KVec::new();
        for k in 0..COMPUTE_UNITS {
            units.push(ComputeSlot::new(&mut o,&factory,k as u64,&crate::g16::object::test_unit_cmds(k as u64)).unwrap(),0).unwrap();
        }
        let prep=ComputeArena{compute:units,render:None,hw_slots:None,shared_uma:None};
        let a=vm(6101);
        let mask=prep.compute_slot_mask().unwrap();
        // Retire one pipe-0 command so unit 0 holds the undisplaced retirement slot (63 units available).
        let mut c0=Claims::new();
        let k0=s.claim_compute_for_pipe(&prep,&mut c0,Some(a.id),0).unwrap().unwrap();
        s.hold_compute_slot(k0,&a,&prep).unwrap();
        s.publish(&mut c0).unwrap();
        s.retire(&mut c0).unwrap();
        // Across 3 consecutive attempts with a 63-command barrier-free batch, prefix sizing must
        // plan the exact reserve-adjusted count (1 head + 61 folded = 62) with zero EAGAIN/rollback.
        for _ in 0..3 {
            assert_eq!(s.free_compute_in_mask_for_pipe(mask,0) as usize, COMPUTE_UNITS - 2);
            let mut batch=Claims::new();
            let head=s.claim_compute_for_pipe(&prep,&mut batch,Some(a.id),0).unwrap().expect("head claim");
            s.hold_compute_slot(head,&a,&prep).unwrap();
            let more=s.free_compute_in_mask_for_pipe(mask,0) as usize;
            assert_eq!(more, COMPUTE_UNITS - 3, "reserve-adjusted fold count after head claim");
            let planned=more.min(62);
            for _ in 0..planned {
                let k=s.claim_compute_for_pipe(&prep,&mut batch,Some(a.id),0).unwrap().expect("planned fold claim must never hit EAGAIN");
                s.hold_compute_slot(k,&a,&prep).unwrap();
            }
            assert_eq!(batch.slot_count as usize, COMPUTE_UNITS - 2);
            assert_eq!(s.free_compute_in_mask_for_pipe(mask,0), 0);
            assert!(s.claim_compute_for_pipe(&prep,&mut batch,Some(a.id),0).unwrap().is_none());
            s.publish(&mut batch).unwrap();
            s.retire(&mut batch).unwrap();
        }
    }

    #[test]fn pre_abort_peer_retirement_preserves_dirty_uma_record_protection(){
        use g16::hw::sizes::{BASE_COMPUTE_SEEDS, COMPUTE_UNITS};
        use g16::resources::{ComputeArena, SharedComputeUma};
        use g16::slots::ComputeSlot;
        let mut o=Objects::new();let mut s=Slots::new().unwrap();
        let factory=g16::object::Factory;
        let v=vm(6102);
        let (bind_v,live_v,_)=g16::vm::test_live_token();
        let uma0=SharedComputeUma::new(&factory,&bind_v,&v.vm,&live_v,0,0,BASE_COMPUTE_SEEDS).unwrap();
        drop(bind_v);
        let mut uv=KVec::new();
        for k in 0..COMPUTE_UNITS {
            uv.push(ComputeSlot::new(&mut o,&factory,k as u64,&crate::g16::object::test_unit_cmds(k as u64)).unwrap(),0).unwrap();
        }
        let prep0=ComputeArena{compute:uv,render:None,hw_slots:None,shared_uma:Some(uma0.clone())};
        let b=vm(6103);
        let (bind_b,live_b,_)=g16::vm::test_live_token();
        let uma1=SharedComputeUma::new(&factory,&bind_b,&b.vm,&live_b,1,0,BASE_COMPUTE_SEEDS).unwrap();
        drop(bind_b);
        let mut ub=KVec::new();
        for k in 0..COMPUTE_UNITS {
            ub.push(ComputeSlot::new(&mut o,&factory,k as u64,&crate::g16::object::test_unit_cmds(k as u64)).unwrap(),0).unwrap();
        }
        let prep1=ComputeArena{compute:ub,render:None,hw_slots:None,shared_uma:Some(uma1.clone())};
        // Two pipes publish flights sharing record 0 on hardware compute UMA slot 0.
        let rec0=s.bind_compute_uma(&uma0).unwrap().expect("initial rec 0");
        assert_eq!(rec0, 0);
        let mut cp0=Claims::new();
        let kp0=s.claim_compute_for_pipe(&prep0,&mut cp0,Some(v.id),0).unwrap().unwrap();
        cp0.compute_pipe=0;cp0.uma_rec=rec0 as u8;cp0.uma_slot=0;
        s.hold_compute_slot(kp0,&v,&prep0).unwrap();
        s.publish(&mut cp0).unwrap();
        s.note_compute_uma_published(&cp0,&uma0,1);
        let rec_peer=s.bind_compute_uma(&uma0).unwrap().expect("live shared rec 0 for pipe 1 peer");
        assert_eq!(rec_peer, 0);
        let mut cp1=Claims::new();
        let kp1=s.claim_compute_for_pipe(&prep0,&mut cp1,Some(v.id),1).unwrap().unwrap();
        cp1.compute_pipe=1;cp1.uma_rec=rec_peer as u8;cp1.uma_slot=0;
        s.hold_compute_slot(kp1,&v,&prep0).unwrap();
        s.publish(&mut cp1).unwrap();
        s.note_compute_uma_published(&cp1,&uma0,1);
        // Pipe 0 aborts on record 0; then the pre-abort pipe-1 peer retires cleanly.
        s.abandon(&mut cp0);
        assert!(s.compute_uma_quarantined(1u32 << 0));
        s.retire(&mut cp1).unwrap();
        s.retire_compute_uma(&cp1,&uma0,1);
        // Bystander on slot 1 retires cleanly on pipe 0 to release slot 0's abandonment.
        let rec_b=s.bind_compute_uma(&uma1).unwrap().unwrap();
        let mut cb=Claims::new();
        let kb=s.claim_compute_for_pipe(&prep1,&mut cb,Some(b.id),0).unwrap().unwrap();
        cb.compute_pipe=0;cb.uma_rec=rec_b as u8;cb.uma_slot=1;
        s.hold_compute_slot(kb,&b,&prep1).unwrap();
        s.publish(&mut cb).unwrap();
        s.note_compute_uma_published(&cb,&uma1,1);
        s.retire(&mut cb).unwrap();
        s.retire_compute_uma(&cb,&uma1,1);
        assert!(!s.compute_uma_quarantined(1u32 << 0));
        // Dirty bit for record 0 must still be set: next bind must choose record 1, and aborting
        // record 1 must permanently quarantine slot 0 so bind_compute_uma cannot rebind record 0.
        let v2=vm(6104);
        let (bind_v2,live_v2,_)=g16::vm::test_live_token();
        let uma0_b=SharedComputeUma::new(&factory,&bind_v2,&v2.vm,&live_v2,0,0,BASE_COMPUTE_SEEDS).unwrap();
        drop(bind_v2);
        let mut uv2=KVec::new();
        for k in 0..COMPUTE_UNITS {
            uv2.push(ComputeSlot::new(&mut o,&factory,k as u64,&crate::g16::object::test_unit_cmds(k as u64)).unwrap(),0).unwrap();
        }
        let prep0_b=ComputeArena{compute:uv2,render:None,hw_slots:None,shared_uma:Some(uma0_b.clone())};
        let rec1=s.bind_compute_uma(&uma0_b).unwrap().expect("clean rec 1");
        assert_eq!(rec1, 1);
        let mut c2=Claims::new();
        let k2=s.claim_compute_for_pipe(&prep0_b,&mut c2,Some(v2.id),0).unwrap().unwrap();
        c2.compute_pipe=0;c2.uma_rec=rec1 as u8;c2.uma_slot=0;
        s.hold_compute_slot(k2,&v2,&prep0_b).unwrap();
        s.publish(&mut c2).unwrap();
        s.note_compute_uma_published(&c2,&uma0_b,1);
        s.abandon(&mut c2);
        // Even after another bystander retires on pipe 0, slot 0 stays permanently quarantined.
        let rec_b2=s.bind_compute_uma(&uma1).unwrap().unwrap();
        let mut cb2=Claims::new();
        let kb2=s.claim_compute_for_pipe(&prep1,&mut cb2,Some(b.id),0).unwrap().unwrap();
        cb2.compute_pipe=0;cb2.uma_rec=rec_b2 as u8;cb2.uma_slot=1;
        s.hold_compute_slot(kb2,&b,&prep1).unwrap();
        s.publish(&mut cb2).unwrap();
        s.note_compute_uma_published(&cb2,&uma1,1);
        s.retire(&mut cb2).unwrap();
        s.retire_compute_uma(&cb2,&uma1,1);
        assert!(s.compute_uma_quarantined(1u32 << 0), "pre-abort peer must not erase rec 0 dirty bit");
        let v3=vm(6105);
        let (bind_v3,live_v3,_)=g16::vm::test_live_token();
        let uma0_c=SharedComputeUma::new(&factory,&bind_v3,&v3.vm,&live_v3,0,0,BASE_COMPUTE_SEEDS).unwrap();
        drop(bind_v3);
        assert!(s.bind_compute_uma(&uma0_c).is_err(), "bind_compute_uma must not rebind dirty rec 0");
    }

    #[test]fn repeated_aborts_deduplicate_uma_leases_and_release_cleanly_on_drop_or_overwrite(){
        use g16::hw::sizes::{BASE_COMPUTE_SEEDS, COMPUTE_UNITS};
        use g16::resources::{ComputeArena, SharedComputeUma};
        use g16::slots::ComputeSlot;
        let mut o=Objects::new();
        let factory=g16::object::Factory;
        // Part A: two aborted flights sharing the same manager must not leak Arc references.
        let v=vm(6110);
        let (bind_v,live_v,_)=g16::vm::test_live_token();
        let uma_a=SharedComputeUma::new(&factory,&bind_v,&v.vm,&live_v,0,0,BASE_COMPUTE_SEEDS).unwrap();
        drop(bind_v);
        let lease_a=uma_a.uma_lease.clone();
        let mut uv=KVec::new();
        for k in 0..COMPUTE_UNITS {
            uv.push(ComputeSlot::new(&mut o,&factory,k as u64,&crate::g16::object::test_unit_cmds(k as u64)).unwrap(),0).unwrap();
        }
        let prep_a=ComputeArena{compute:uv,render:None,hw_slots:None,shared_uma:Some(uma_a.clone())};
        {
            let mut s=Slots::new().unwrap();
            let rec0=s.bind_compute_uma(&uma_a).unwrap().unwrap();
            let mut c0=Claims::new();
            let k0=s.claim_compute_for_pipe(&prep_a,&mut c0,Some(v.id),0).unwrap().unwrap();
            c0.compute_pipe=0;c0.uma_rec=rec0 as u8;c0.uma_slot=0;
            s.hold_compute_slot(k0,&v,&prep_a).unwrap();
            s.publish(&mut c0).unwrap();
            s.note_compute_uma_published(&c0,&uma_a,1);
            let rec1=s.bind_compute_uma(&uma_a).unwrap().unwrap();
            assert_eq!(rec1, rec0);
            let mut c1=Claims::new();
            let k1=s.claim_compute_for_pipe(&prep_a,&mut c1,Some(v.id),1).unwrap().unwrap();
            c1.compute_pipe=1;c1.uma_rec=rec1 as u8;c1.uma_slot=0;
            s.hold_compute_slot(k1,&v,&prep_a).unwrap();
            s.publish(&mut c1).unwrap();
            s.note_compute_uma_published(&c1,&uma_a,1);
            s.abandon(&mut c0);
            s.abandon(&mut c1);
            // Distinct slot ownership holds only one deduplicated copy each inside Slots.
            drop(prep_a);
            assert_eq!(sync::Arc::strong_count(&uma_a), 2, "deduplicated manager ref in Slots");
            assert_eq!(sync::Arc::strong_count(&lease_a), 3, "local + uma_a + deduplicated lease ref");
        }
        // Dropping Slots releases both manager and lease completely (zero leaked strong counts).
        assert_eq!(sync::Arc::strong_count(&uma_a), 1, "manager refcount clean after Slots drop");
        drop(uma_a);
        assert_eq!(sync::Arc::strong_count(&lease_a), 1, "lease refcount clean after Slots drop");

        // Part B: two distinct managers aborting consecutively stay retained until Slots drops,
        // and a clean post-abort overwrite on a once-aborted slot releases the prior aborted lease.
        let v1=vm(6111);
        let (b1,l1,_)=g16::vm::test_live_token();
        let uma1=SharedComputeUma::new(&factory,&b1,&v1.vm,&l1,0,0,BASE_COMPUTE_SEEDS).unwrap();
        drop(b1);
        let lease1=uma1.uma_lease.clone();
        let v2=vm(6112);
        let (b2,l2,_)=g16::vm::test_live_token();
        let uma2=SharedComputeUma::new(&factory,&b2,&v2.vm,&l2,0,0,BASE_COMPUTE_SEEDS).unwrap();
        drop(b2);
        let lease2=uma2.uma_lease.clone();
        let vb=vm(6113);
        let (bb,lb,_)=g16::vm::test_live_token();
        let umab=SharedComputeUma::new(&factory,&bb,&vb.vm,&lb,1,0,BASE_COMPUTE_SEEDS).unwrap();
        drop(bb);
        let mut u1=KVec::new();let mut u2=KVec::new();let mut ub=KVec::new();
        for k in 0..COMPUTE_UNITS {
            u1.push(ComputeSlot::new(&mut o,&factory,k as u64,&crate::g16::object::test_unit_cmds(k as u64)).unwrap(),0).unwrap();
            u2.push(ComputeSlot::new(&mut o,&factory,k as u64,&crate::g16::object::test_unit_cmds(k as u64)).unwrap(),0).unwrap();
            ub.push(ComputeSlot::new(&mut o,&factory,k as u64,&crate::g16::object::test_unit_cmds(k as u64)).unwrap(),0).unwrap();
        }
        let prep1=ComputeArena{compute:u1,render:None,hw_slots:None,shared_uma:Some(uma1.clone())};
        let prep2=ComputeArena{compute:u2,render:None,hw_slots:None,shared_uma:Some(uma2.clone())};
        let prepb=ComputeArena{compute:ub,render:None,hw_slots:None,shared_uma:Some(umab.clone())};
        {
            let mut s=Slots::new().unwrap();
            // Abort uma1 on slot 0 rec 0, release slot 0 via bystander on slot 1.
            let r1=s.bind_compute_uma(&uma1).unwrap().unwrap();
            let mut c1=Claims::new();
            let k1=s.claim_compute_for_pipe(&prep1,&mut c1,Some(v1.id),0).unwrap().unwrap();
            c1.compute_pipe=0;c1.uma_rec=r1 as u8;c1.uma_slot=0;
            s.hold_compute_slot(k1,&v1,&prep1).unwrap();
            s.publish(&mut c1).unwrap();
            s.note_compute_uma_published(&c1,&uma1,1);
            s.abandon(&mut c1);
            drop(prep1);
            let rb=s.bind_compute_uma(&umab).unwrap().unwrap();
            let mut cb=Claims::new();
            let kb=s.claim_compute_for_pipe(&prepb,&mut cb,Some(vb.id),0).unwrap().unwrap();
            cb.compute_pipe=0;cb.uma_rec=rb as u8;cb.uma_slot=1;
            s.hold_compute_slot(kb,&vb,&prepb).unwrap();
            s.publish(&mut cb).unwrap();
            s.note_compute_uma_published(&cb,&umab,1);
            s.retire(&mut cb).unwrap();
            s.retire_compute_uma(&cb,&umab,1);
            // Both uma1 and lease1 stay explicitly retained until slot 0 is cleanly overwritten.
            assert_eq!(sync::Arc::strong_count(&uma1), 2);
            // Clean post-abort retirement of uma2 on slot 0 rec 1 releases uma1 + lease1.
            let r2=s.bind_compute_uma(&uma2).unwrap().unwrap();
            assert_ne!(r2, r1);
            let mut c2=Claims::new();
            let k2=s.claim_compute_for_pipe(&prep2,&mut c2,Some(v2.id),0).unwrap().unwrap();
            c2.compute_pipe=0;c2.uma_rec=r2 as u8;c2.uma_slot=0;
            s.hold_compute_slot(k2,&v2,&prep2).unwrap();
            s.publish(&mut c2).unwrap();
            s.note_compute_uma_published(&c2,&uma2,1);
            s.retire(&mut c2).unwrap();
            s.retire_compute_uma(&c2,&uma2,1);
            drop(prep2);
            assert_eq!(sync::Arc::strong_count(&uma1), 1, "clean overwrite releases prior aborted manager");
            assert_eq!(sync::Arc::strong_count(&lease1), 2, "only local + uma1 hold lease1");
            assert_eq!(sync::Arc::strong_count(&uma2), 1, "clean manager dropped on retire");
            assert_eq!(sync::Arc::strong_count(&lease2), 3, "local + uma2 + retained_uma hold lease2");
            drop(prepb);
        }
        drop(uma1);
        drop(uma2);
        assert_eq!(sync::Arc::strong_count(&lease1), 1);
        assert_eq!(sync::Arc::strong_count(&lease2), 1);

        // Part C: two distinct managers aborting consecutively on slot 0 both stay retained until
        // Slots drops (permanent quarantine), with zero leaked references afterward.
        let v3=vm(6114);
        let (b3,l3,_)=g16::vm::test_live_token();
        let uma3=SharedComputeUma::new(&factory,&b3,&v3.vm,&l3,0,0,BASE_COMPUTE_SEEDS).unwrap();
        drop(b3);
        let lease3=uma3.uma_lease.clone();
        let v4=vm(6115);
        let (b4,l4,_)=g16::vm::test_live_token();
        let uma4=SharedComputeUma::new(&factory,&b4,&v4.vm,&l4,0,0,BASE_COMPUTE_SEEDS).unwrap();
        drop(b4);
        let lease4=uma4.uma_lease.clone();
        let mut u3=KVec::new();let mut u4=KVec::new();let mut ub2=KVec::new();
        for k in 0..COMPUTE_UNITS {
            u3.push(ComputeSlot::new(&mut o,&factory,k as u64,&crate::g16::object::test_unit_cmds(k as u64)).unwrap(),0).unwrap();
            u4.push(ComputeSlot::new(&mut o,&factory,k as u64,&crate::g16::object::test_unit_cmds(k as u64)).unwrap(),0).unwrap();
            ub2.push(ComputeSlot::new(&mut o,&factory,k as u64,&crate::g16::object::test_unit_cmds(k as u64)).unwrap(),0).unwrap();
        }
        let prep3=ComputeArena{compute:u3,render:None,hw_slots:None,shared_uma:Some(uma3.clone())};
        let prep4=ComputeArena{compute:u4,render:None,hw_slots:None,shared_uma:Some(uma4.clone())};
        let prepb2=ComputeArena{compute:ub2,render:None,hw_slots:None,shared_uma:Some(umab.clone())};
        {
            let mut s=Slots::new().unwrap();
            let r3=s.bind_compute_uma(&uma3).unwrap().unwrap();
            let mut c3=Claims::new();
            let k3=s.claim_compute_for_pipe(&prep3,&mut c3,Some(v3.id),0).unwrap().unwrap();
            c3.compute_pipe=0;c3.uma_rec=r3 as u8;c3.uma_slot=0;
            s.hold_compute_slot(k3,&v3,&prep3).unwrap();
            s.publish(&mut c3).unwrap();
            s.note_compute_uma_published(&c3,&uma3,1);
            s.abandon(&mut c3);
            drop(prep3);
            let rb=s.bind_compute_uma(&umab).unwrap().unwrap();
            let mut cb=Claims::new();
            let kb=s.claim_compute_for_pipe(&prepb2,&mut cb,Some(vb.id),0).unwrap().unwrap();
            cb.compute_pipe=0;cb.uma_rec=rb as u8;cb.uma_slot=1;
            s.hold_compute_slot(kb,&vb,&prepb2).unwrap();
            s.publish(&mut cb).unwrap();
            s.note_compute_uma_published(&cb,&umab,1);
            s.retire(&mut cb).unwrap();
            s.retire_compute_uma(&cb,&umab,1);
            let r4=s.bind_compute_uma(&uma4).unwrap().unwrap();
            assert_ne!(r4, r3);
            let mut c4=Claims::new();
            let k4=s.claim_compute_for_pipe(&prep4,&mut c4,Some(v4.id),0).unwrap().unwrap();
            c4.compute_pipe=0;c4.uma_rec=r4 as u8;c4.uma_slot=0;
            s.hold_compute_slot(k4,&v4,&prep4).unwrap();
            s.publish(&mut c4).unwrap();
            s.note_compute_uma_published(&c4,&uma4,1);
            s.abandon(&mut c4);
            drop(prep4);
            assert!(s.compute_uma_quarantined(1u32 << 0));
            assert_eq!(sync::Arc::strong_count(&uma3), 2, "first aborted manager stays pinned");
            assert_eq!(sync::Arc::strong_count(&uma4), 2, "second aborted manager stays pinned");
            assert_eq!(sync::Arc::strong_count(&lease3), 3, "first aborted lease stays pinned");
            assert_eq!(sync::Arc::strong_count(&lease4), 3, "second aborted lease stays pinned");
            drop(prepb2);
        }
        assert_eq!(sync::Arc::strong_count(&uma3), 1);
        assert_eq!(sync::Arc::strong_count(&uma4), 1);
        drop(uma3);
        drop(uma4);
        assert_eq!(sync::Arc::strong_count(&lease3), 1);
        assert_eq!(sync::Arc::strong_count(&lease4), 1);
    }

    #[test]fn private_scs_quarantined_uma_slot_routes_fresh_scs_around_held_slot(){
        use g16::hw::sizes::COMPUTE_UNITS;
        use g16::resources::{pick_scs_compute_slots, ComputeArena};
        use g16::slots::ComputeSlot;
        let mut o=Objects::new();let mut s=Slots::new().unwrap();
        let factory=g16::object::Factory;
        // Helper: private SCS arena bound to a single hardware unit/UMA slot `slot`.
        let make_scs = |o: &mut Objects, slots: [usize; 2]| {
            let mut units = KVec::new();
            for (local, &hw_slot) in slots.iter().enumerate() {
                units.push(
                    ComputeSlot::new_in(
                        o,
                        &factory,
                        local as u64,
                        hw_slot as u32,
                        g16::slots::Placement::Base,
                        &crate::g16::object::test_unit_cmds(hw_slot as u64),
                    )
                    .unwrap(),
                    0,
                )
                .unwrap();
            }
            ComputeArena { compute: units, render: None, hw_slots: Some(slots), shared_uma: None }
        };
        // Bystander on UMA slot 2 + 3 so pipe-0 retirement releases abandoned compute units.
        let vb = vm(6200);
        let prep_b = make_scs(&mut o, [2, 3]);
        // 4 distinct private SCS aborts on slot 0, each followed by a clean pipe-0 retirement on
        // slot 2/3, permanently quarantine UMA slot 0 while leaving compute unit 0 unquarantined.
        for i in 0..4u64 {
            let vf = vm(6210 + i);
            let prep_f = make_scs(&mut o, [0, 0]);
            let mut cf = Claims::new();
            let kf = s.claim_compute_for_pipe(&prep_f, &mut cf, Some(vf.id), 0).unwrap().unwrap();
            assert_eq!(kf, 0);
            cf.compute_pipe = 0;
            cf.uma_private = 1u32 << 0;
            s.hold_compute_slot(kf, &vf, &prep_f).unwrap();
            s.publish(&mut cf).unwrap();
            s.note_private_uma_published(&cf);
            s.abandon(&mut cf);
            let mut cb = Claims::new();
            let kb = s.claim_compute_for_pipe(&prep_b, &mut cb, Some(vb.id), 0).unwrap().unwrap();
            cb.compute_pipe = 0;
            cb.uma_private = 1u32 << kb;
            s.hold_compute_slot(kb, &vb, &prep_b).unwrap();
            s.publish(&mut cb).unwrap();
            s.note_private_uma_published(&cb);
            s.retire(&mut cb).unwrap();
            s.retire_private_uma(&cb);
        }
        assert_eq!(s.quarantined_compute_mask(), 0, "compute unit 0 released after clean pipe-0 retire");
        assert_eq!(s.quarantined_compute_uma_mask(), 1u32 << 0, "UMA slot 0 permanently quarantined after 4 distinct private leases");
        // Fresh SCS allocation must account for quarantined UMA slots and select [1, 2], not [0, 1].
        let chosen = pick_scs_compute_slots(
            s.quarantined_compute_mask(),
            s.quarantined_compute_uma_mask(),
            COMPUTE_UNITS,
        );
        assert_eq!(chosen, [1, 2]);
        assert!(!s.compute_uma_quarantined((1u32 << chosen[0]) | (1u32 << chosen[1])));
        let v_fresh = vm(6299);
        let prep_fresh = make_scs(&mut o, chosen);
        for _ in 0..2 {
            let mut cf = Claims::new();
            let kf = s.claim_compute_for_pipe(&prep_fresh, &mut cf, Some(v_fresh.id), 0).unwrap().unwrap();
            assert!(kf == 1 || kf == 2);
            cf.compute_pipe = 0;
            cf.uma_private = 1u32 << kf;
            s.hold_compute_slot(kf, &v_fresh, &prep_fresh).unwrap();
            s.publish(&mut cf).unwrap();
            s.note_private_uma_published(&cf);
            s.retire(&mut cf).unwrap();
            s.retire_private_uma(&cf);
        }
    }

    #[test]fn offlock_scrub_cleans_displaced_slot_and_skips_sync_scrub_on_same_vm_claim(){
        let mut o=Objects::new();let mut s=Slots::new().unwrap();let arena=arenas(&mut o);
        let render=sync::Arc::new(arena.render,0).unwrap();
        let prep=g16::resources::Prepared{compute:arena.compute.compute,render:Some(render.clone()),hw_slots:None,shared_uma:None};
        let a=vm(1);
        let geo=g16::encode::Geometry{tpc_bytes:0x2000,tilemap_bytes:0x4000};
        // Publish and retire slot 0: not displaced yet, so nothing is staged.
        let mut c0=Claims::new();c0.pass[0]=0;c0.pass_mask=1;
        s.claim_pass_in(&prep,0,Some(a.id),0x4000).unwrap();
        s.hold_vm(&c0,&a).unwrap();s.hold_arenas(&c0,&prep);s.publish(&mut c0).unwrap();
        render.set_dirty(0,0x2000,0x4000).unwrap();
        render.passes[0].tilemap.fill(0,0xab,0x4000).unwrap();
        render.passes[0].heap.fill(0,0xcd,0x200).unwrap();
        let its_before=render.passes[0].its.fills.lock().unwrap().len();
        let pre0_before=render.passes[0].pre[0].fills.lock().unwrap().len();
        s.retire(&mut c0).unwrap();
        s.stage_displaced_pass_scrubs();
        assert!(!s.scrubbing_active());
        assert!(!drain_scrubs(s.take_staged_scrubs()));
        // Publish and retire slot 1: displaces slot 0, staging slot 0 for off-lock scrub.
        let mut c1=Claims::new();c1.pass[0]=1;c1.pass_mask=2;
        s.claim_pass_in(&prep,1,Some(a.id),0x1000).unwrap();
        s.hold_vm(&c1,&a).unwrap();s.hold_arenas(&c1,&prep);s.publish(&mut c1).unwrap();
        s.retire(&mut c1).unwrap();
        s.stage_displaced_pass_scrubs();
        assert!(s.scrubbing_active());
        // While slot 0 scrubs off-lock it cannot be picked or claimed, and waiter is recorded.
        assert!(!s.pass_available(2));
        assert_eq!(s.pick_pass_in(&prep,&geo,0),None);
        assert_eq!(s.claim_pass_in(&prep,0,Some(a.id),0x4000),Err(EBUSY));
        let batch=s.take_staged_scrubs();
        assert!(drain_scrubs(batch));
        assert!(!s.scrubbing_active());
        assert!(render.passes[0].tilemap.snapshot()[..0x4000].iter().all(|&b|b==0));
        assert!(render.passes[0].heap.snapshot()[..0x200].iter().all(|&b|b==0));
        assert_eq!(render.passes[0].its.fills.lock().unwrap().len(),its_before);
        assert_eq!(render.passes[0].pre[0].fills.lock().unwrap().len(),pre0_before);
        assert_eq!(render.tilemap_dirty[0].load(std::sync::atomic::Ordering::Acquire),0);
        assert_eq!(render.heap_dirty[0].load(std::sync::atomic::Ordering::Acquire),0);
        // Next same-VM claim picks pre-cleaned slot 0 and performs zero WC fills under lock.
        let fills_before=render.passes[0].tilemap.fills.lock().unwrap().len();
        let heap_before=render.passes[0].heap.fills.lock().unwrap().len();
        assert_eq!(s.pick_pass_in(&prep,&geo,0),Some(0));
        s.claim_pass_in(&prep,0,Some(a.id),0x4000).unwrap();
        assert!(!s.render_needs_full_work(0));
        assert_eq!(render.passes[0].tilemap.fills.lock().unwrap().len(),fills_before);
        assert_eq!(render.passes[0].heap.fills.lock().unwrap().len(),heap_before);
        assert_eq!(render.passes[0].its.fills.lock().unwrap().len(),its_before);
        assert_eq!(render.passes[0].pre[0].fills.lock().unwrap().len(),pre0_before);
    }

    #[test]fn stage_displaced_pass_scrubs_prioritizes_pass_cursor_order(){
        let mut o=Objects::new();let mut s=Slots::new().unwrap();
        let mut passes=KVec::new();
        for k in 0..20 {
            passes.push(g16::slots::PassSlot::new(&mut o, k as u64, 1, &crate::g16::object::test_cmds((k as u64) as u64), 0).unwrap(), 0).unwrap();
        }
        let render=sync::Arc::new(render_arena(passes), 0).unwrap();
        let prep=g16::resources::Prepared{compute:KVec::new(),render:Some(render.clone()),hw_slots:None,shared_uma:None};
        let a=vm(1);
        // Publish and retire slots 0..20 in order so slots 0..19 are displaced dirty and
        // slot 19 is the undisplaced newest retired slot.
        for k in 0..20 {
            let mut c=Claims::new();c.pass[0]=k as u32;c.pass_count=1;c.pass_mask=1u64<<k;
            s.claim_pass_in(&prep,k,Some(a.id),0x2000).unwrap();
            s.hold_render_pass(k,&a,&prep).unwrap();
            s.publish(&mut c).unwrap();
            render.set_dirty(k,0x1000,0x2000).unwrap();
            render.passes[k].tilemap.fill(0,0x33,0x2000).unwrap();
            s.retire(&mut c).unwrap();
        }
        // Place pass_cursor at 11: the next pick_pass_in_for scan starts at 11, so the 8-slot
        // async scrub batch must prioritize displaced slots 11..19 instead of 0..8.
        s.pass_cursor = 11;
        s.stage_displaced_pass_scrubs();
        assert!(s.scrubbing_active());
        let _ = drain_scrubs(s.take_staged_scrubs());
        assert!(!s.scrubbing_active());
        for k in 11..19 {
            assert_eq!(render.tilemap_dirty[k].load(std::sync::atomic::Ordering::Acquire), 0, "cursor-upcoming slot {k} must be pre-scrubbed");
        }
        for k in 0..8 {
            assert_eq!(render.tilemap_dirty[k].load(std::sync::atomic::Ordering::Acquire), 0x2000, "distant slot {k} waits for later batch");
        }
        // Remaining displaced slots stay pending and scrub cleanly on subsequent calls.
        s.stage_displaced_pass_scrubs();
        assert!(s.scrubbing_active());
        let _ = drain_scrubs(s.take_staged_scrubs());
        for k in 0..8 {
            assert_eq!(render.tilemap_dirty[k].load(std::sync::atomic::Ordering::Acquire), 0, "remaining slot {k} scrubbed in next batch");
        }
    }

    #[test]fn offlock_scrub_falls_back_on_error_drop_recovery_and_cross_vm(){
        let mut o=Objects::new();let mut s=Slots::new().unwrap();let arena=arenas(&mut o);
        let render=sync::Arc::new(arena.render,0).unwrap();
        let prep=g16::resources::Prepared{compute:arena.compute.compute,render:Some(render.clone()),hw_slots:None,shared_uma:None};
        let a=vm(1);let b=vm(2);
        // Prime and displace slot 0.
        let mut c0=Claims::new();c0.pass[0]=0;c0.pass_mask=1;
        s.claim_pass_in(&prep,0,Some(a.id),0x2000).unwrap();
        s.hold_vm(&c0,&a).unwrap();s.hold_arenas(&c0,&prep);s.publish(&mut c0).unwrap();
        render.set_dirty(0,0x1000,0x2000).unwrap();
        render.passes[0].tilemap.fill(0,0x55,0x2000).unwrap();
        s.retire(&mut c0).unwrap();
        let mut c1=Claims::new();c1.pass[0]=1;c1.pass_mask=2;
        s.claim_pass_in(&prep,1,Some(a.id),0x1000).unwrap();
        s.hold_vm(&c1,&a).unwrap();s.hold_arenas(&c1,&prep);s.publish(&mut c1).unwrap();
        s.retire(&mut c1).unwrap();
        // Dropped batch clears scrubbing bit without marking clean.
        s.stage_displaced_pass_scrubs();
        assert!(s.scrubbing_active());
        drop(s.take_staged_scrubs());
        assert!(!s.scrubbing_active());
        // Failed off-lock scrub preserves tilemap_dirty and falls back synchronously.
        s.stage_displaced_pass_scrubs();
        render.passes[0].tilemap.fail_fill.store(true,std::sync::atomic::Ordering::Relaxed);
        assert!(!drain_scrubs(s.take_staged_scrubs()));
        assert_eq!(render.tilemap_dirty[0].load(std::sync::atomic::Ordering::Acquire),0x2000);
        let fills_before=render.passes[0].tilemap.fills.lock().unwrap().len();
        s.claim_pass_in(&prep,0,Some(a.id),0x2000).unwrap();
        assert!(render.passes[0].tilemap.fills.lock().unwrap().len()>fills_before);
        assert!(render.passes[0].tilemap.snapshot()[..0x2000].iter().all(|&b|b==0));
        // Cancel, re-displace, pre-scrub clean, then invalidate_scrub() or cross-VM forces full scrub.
        let mut c0=Claims::new();c0.pass[0]=0;c0.pass_mask=1;
        s.hold_vm(&c0,&a).unwrap();s.hold_arenas(&c0,&prep);s.publish(&mut c0).unwrap();s.retire(&mut c0).unwrap();
        let mut c1=Claims::new();c1.pass[0]=1;c1.pass_mask=2;
        s.claim_pass_in(&prep,1,Some(a.id),0x1000).unwrap();
        s.hold_vm(&c1,&a).unwrap();s.hold_arenas(&c1,&prep);s.publish(&mut c1).unwrap();s.retire(&mut c1).unwrap();
        s.stage_displaced_pass_scrubs();
        let _=drain_scrubs(s.take_staged_scrubs());
        s.invalidate_scrub();
        s.claim_pass_in(&prep,0,Some(a.id),0x2000).unwrap();
        assert!(s.render_needs_full_work(0));
        let mut c0=Claims::new();c0.pass[0]=0;c0.pass_mask=1;
        s.hold_vm(&c0,&a).unwrap();s.hold_arenas(&c0,&prep);s.publish(&mut c0).unwrap();s.retire(&mut c0).unwrap();
        let mut c1=Claims::new();c1.pass[0]=1;c1.pass_mask=2;
        s.claim_pass_in(&prep,1,Some(a.id),0x1000).unwrap();
        s.hold_vm(&c1,&a).unwrap();s.hold_arenas(&c1,&prep);s.publish(&mut c1).unwrap();s.retire(&mut c1).unwrap();
        s.stage_displaced_pass_scrubs();
        let _=drain_scrubs(s.take_staged_scrubs());
        s.claim_pass_in(&prep,0,Some(b.id),0x2000).unwrap();
        assert!(s.render_needs_full_work(0));
    }
    #[test]fn post_publish_scrub_staging_does_not_block_immediate_slot_reuse(){
        let mut o=Objects::new();let mut s=Slots::new().unwrap();let arena=arenas(&mut o);
        let render=sync::Arc::new(arena.render,0).unwrap();
        let prep=g16::resources::Prepared{compute:arena.compute.compute,render:Some(render.clone()),hw_slots:None,shared_uma:None};
        let a=vm(1);
        let geo=g16::encode::Geometry{tpc_bytes:0x1000,tilemap_bytes:0x2000};
        // Prime slot 0, then displace it by retiring slot 1; record retirement without staging yet.
        let mut c0=Claims::new();c0.pass[0]=0;c0.pass_mask=1;
        s.claim_pass_in(&prep,0,Some(a.id),0x2000).unwrap();
        s.hold_vm(&c0,&a).unwrap();s.hold_arenas(&c0,&prep);s.publish(&mut c0).unwrap();
        render.set_dirty(0,0x1000,0x2000).unwrap();
        render.passes[0].tilemap.fill(0,0x77,0x2000).unwrap();
        s.retire(&mut c0).unwrap();
        s.note_render_retired();
        let mut c1=Claims::new();c1.pass[0]=1;c1.pass_mask=2;
        s.claim_pass_in(&prep,1,Some(a.id),0x1000).unwrap();
        s.hold_vm(&c1,&a).unwrap();s.hold_arenas(&c1,&prep);s.publish(&mut c1).unwrap();
        s.retire(&mut c1).unwrap();
        s.note_render_retired();
        // Immediate publication in the same lock hold sees slot 0 available and NOT scrubbing.
        assert!(!s.scrubbing_active());
        assert!(s.pass_available(2));
        assert_eq!(s.pick_pass_in(&prep,&geo,0),Some(0));
        // Disallowed staging (fail-stop / frozen) stages nothing and clears pending flag.
        assert!(!drain_scrubs(s.stage_and_take_scrubs(false)));
        assert!(!s.scrubbing_active());
        // Allowed staging after publication stages idle displaced slot 0 and scrubs it off-lock.
        s.note_render_retired();
        let batch=s.stage_and_take_scrubs(true);
        assert!(s.scrubbing_active());
        assert!(!drain_scrubs(batch));
        assert!(!s.scrubbing_active());
        assert!(render.passes[0].tilemap.snapshot()[..0x2000].iter().all(|&b|b==0));
        // Calling stage_and_take_scrubs again without a new render retirement is a no-op.
        assert!(!drain_scrubs(s.stage_and_take_scrubs(true)));
        assert!(!s.scrubbing_active());
    }
    #[test]fn multi_unit_compute_horizon_claims_publish_retire_and_release(){
        use crate::g16::{hw, slots::ComputeSlot, resources::ComputeArena, vm};
        use crate::sync::Arc;
        let mut o=Objects::new();
        let mut units=KVec::new();
        for k in 0..hw::sizes::COMPUTE_UNITS {
            units.push(ComputeSlot::new(&mut o,&g16::object::Factory,k as u64,&crate::g16::object::test_unit_cmds(k as u64)).unwrap(),0).unwrap();
        }
        let prep=ComputeArena{compute:units,render:None,hw_slots:None,shared_uma:None};
        let a=Arc::new(
            vm::VmState{id:1,slot:1,generation:1,vm:vm::MockVm::new()},0,
        ).unwrap();
        let mut s=Slots::new().unwrap();
        // COMPUTE_RESERVE = 1 keeps one available unit idle while compute is in flight.
        assert_eq!(s.free_compute_in(hw::sizes::COMPUTE_UNITS),(hw::sizes::COMPUTE_UNITS-1) as u32);
        // Claim 4 units into one Claims for a compute horizon, publish, and retire in order.
        let mut claims=Claims::new();
        for i in 0..4 {
            let k=s.claim_compute_for(&prep,&mut claims,Some(a.id)).unwrap().expect("free unit");
            assert_eq!(k,i);
            assert_eq!(claims.slot_count,(i+1) as u32);
            assert_eq!(claims.slot[i],k as u32);
        }
        assert_eq!(s.free_compute_in(hw::sizes::COMPUTE_UNITS),(hw::sizes::COMPUTE_UNITS-5) as u32);
        s.hold_vm(&claims,&a).unwrap();
        s.hold_arenas(&claims,&prep);
        s.publish(&mut claims).unwrap();
        assert_eq!(s.compute_published(),4);
        s.retire(&mut claims).unwrap();
        assert_eq!(s.compute_published(),0);
        // Unit 3 (the newest retired) holds the displacement slot; COMPUTE_RESERVE = 1 keeps one
        // available unit idle while compute is in flight, so a batch claims COMPUTE_UNITS - 2.
        assert_eq!(s.free_compute_in(hw::sizes::COMPUTE_UNITS),(hw::sizes::COMPUTE_UNITS-2) as u32);
        // Claiming all admitted units then releasing restores availability cleanly.
        let mut batch=Claims::new();
        while s.claim_compute_for(&prep,&mut batch,Some(a.id)).unwrap().is_some() {}
        assert_eq!(batch.slot_count as usize,hw::sizes::COMPUTE_UNITS-2);
        assert_eq!(s.free_compute_in(hw::sizes::COMPUTE_UNITS),0);
        s.release(&mut batch);
        assert_eq!(s.free_compute_in(hw::sizes::COMPUTE_UNITS),(hw::sizes::COMPUTE_UNITS-2) as u32);
    }

    #[test]fn multi_pass_render_batch_claims_ordered_retirement_and_publish_batch(){
        use crate::g16::pools::PoolSet;
        let mut o=Objects::new();let mut s=Slots::new().unwrap();let arena=arenas(&mut o);
        let mut passes=KVec::new();
        for k in 0..g16::hw::sizes::RENDER_SLOTS as u64 {
            passes.push(g16::slots::PassSlot::new(&mut o, k, 1, &crate::g16::object::test_cmds((k) as u64), 0).unwrap(),0).unwrap();
        }
        let render=sync::Arc::new(render_arena(passes),0).unwrap();
        let prep=g16::resources::Prepared{compute:arena.compute.compute,render:Some(render),hw_slots:None,shared_uma:None};
        let a=vm(1);
        // Wrapped submission order [46, 47, 0]: retiring in order leaves slot 0 as last_retired
        // while high slots 46 and 47 (bits above 31) are displaced and reusable immediately.
        let order=[46usize,47,0];
        let mut c=Claims::new();
        for (i,&k) in order.iter().enumerate() {
            s.claim_pass_in(&prep,k,Some(a.id),0x1000).unwrap();
            c.pass[i]=k as u32;
            c.pass_count+=1;
            c.pass_mask|=1u64<<k;
            s.pass_busy|=1u64<<k;
        }
        // Mismatched pass_mask or duplicate slot is rejected by hold_vm.
        let mut bad=c;
        bad.pass_mask^=1u64<<1;
        assert_eq!(s.hold_vm(&bad,&a),Err(EINVAL));
        let mut dup=c;
        dup.pass[2]=46;
        assert_eq!(s.hold_vm(&dup,&a),Err(EINVAL));

        s.hold_vm(&c,&a).unwrap();
        s.hold_arenas(&c,&prep);
        s.publish(&mut c).unwrap();
        assert_eq!(s.render_published(),3);
        s.retire(&mut c).unwrap();
        assert_eq!(s.render_published(),0);
        assert_eq!(c.pass_count,0);
        assert_eq!(c.pass_mask,0);
        assert_eq!(s.pass_busy,0);
        // Slots 46 and 47 were displaced by slot 0 (newest), so 46 & 47 are claimable while 0 is held.
        assert_eq!(s.claim_pass_in(&prep,0,Some(a.id),0x1000),Err(EBUSY));
        s.claim_pass_in(&prep,46,Some(a.id),0x1000).unwrap();
        s.claim_pass_in(&prep,47,Some(a.id),0x1000).unwrap();
        let mut cancel=Claims::new();
        cancel.pass[0]=46;cancel.pass[1]=47;cancel.pass_count=2;cancel.pass_mask=(1u64<<46)|(1u64<<47);
        s.pass_busy|=cancel.pass_mask;
        s.release(&mut cancel);
        assert_eq!(cancel.pass_count,0);
        assert_eq!(s.pass_busy,0);
        s.claim_pass_in(&prep,46,Some(a.id),0x1000).unwrap();
        let mut cancel2=Claims::new();
        cancel2.pass[0]=46;cancel2.pass_count=1;cancel2.pass_mask=1u64<<46;
        s.release(&mut cancel2);

        // PoolSet::publish_batch advances submitted by 2 * renders and rejects invalid deltas.
        let pools=PoolSet::new(&mut o,&g16::object::Factory).unwrap();
        assert_eq!(pools.publish_batch(0,0,0),Err(EINVAL));
        assert_eq!(pools.publish_batch(0,4,3),Err(EINVAL));
        assert_eq!(pools.publish_batch(0,6,3),Ok(()));
        assert_eq!(pools.publish_batch(0,10,3),Err(EINVAL));
        assert_eq!(pools.publish_batch(0,12,3),Ok(()));
        assert!(!pools.retired(0).unwrap());
        assert!(pools.flight_retired(0,6,3,false).unwrap());
        assert!(!pools.flight_retired(0,6,3,true).unwrap());
        pools.note_retired(0,6,3).unwrap();
        assert!(pools.flight_retired(0,12,3,true).unwrap());
        pools.note_retired(0,12,3).unwrap();
        assert!(pools.retired(0).unwrap());
    }

    #[test]fn per_unit_hold_and_verify_held_match_batch_and_reject_unheld_slots(){
        let mut o=Objects::new();let mut s=Slots::new().unwrap();let arena=arenas(&mut o);
        let mut passes=KVec::new();
        for k in 0..g16::hw::sizes::RENDER_SLOTS as u64 {
            passes.push(g16::slots::PassSlot::new(&mut o, k, 1, &crate::g16::object::test_cmds((k) as u64), 0).unwrap(),0).unwrap();
        }
        let render=sync::Arc::new(render_arena(passes),0).unwrap();
        let prep=g16::resources::Prepared{compute:arena.compute.compute,render:Some(render),hw_slots:None,shared_uma:None};
        let a=vm(1);let b=vm(2);

        // Per-unit compute hold_compute_slot + verify_held + note_published.
        let mut cc=Claims::new();
        let k0=s.claim_compute_for(&prep,&mut cc,Some(a.id)).unwrap().unwrap();
        assert_eq!(s.verify_held(&cc),Err(EINVAL));
        assert_eq!(s.hold_compute_slot(g16::hw::sizes::COMPUTE_UNITS,&a,&prep),Err(EINVAL));
        s.hold_compute_slot(k0,&a,&prep).unwrap();
        s.verify_held(&cc).unwrap();
        s.publish(&mut cc).unwrap();
        s.note_published(&cc);
        s.retire(&mut cc).unwrap();

        // High render pass slots (46, 47) held individually via hold_render_pass.
        let mut cr=Claims::new();
        for (i,&k) in [46usize,47].iter().enumerate() {
            s.claim_pass_in(&prep,k,Some(a.id),0x1000).unwrap();
            cr.pass[i]=k as u32;
            cr.pass_count+=1;
            cr.pass_mask|=1u64<<k;
            s.pass_busy|=1u64<<k;
            assert_eq!(s.verify_held(&cr),Err(EINVAL));
            s.hold_render_pass(k,&a,&prep).unwrap();
            s.verify_held(&cr).unwrap();
        }
        assert_eq!(s.hold_render_pass(g16::hw::sizes::RENDER_SLOTS,&a,&prep),Err(EINVAL));
        let mut bad=cr;
        bad.pass_mask^=1u64<<1;
        assert_eq!(s.verify_held(&bad),Err(EINVAL));
        let mut dup=cr;
        dup.pass[1]=46;
        assert_eq!(s.verify_held(&dup),Err(EINVAL));
        s.publish(&mut cr).unwrap();
        s.note_published(&cr);
        s.retire(&mut cr).unwrap();

        // Cross-VM reuse of displaced slot 46 records retarget via bit-set note_published.
        let mut cr2=Claims::new();
        s.claim_pass_in(&prep,46,Some(b.id),0x1000).unwrap();
        cr2.pass[0]=46;cr2.pass_count=1;cr2.pass_mask=1u64<<46;s.pass_busy|=1u64<<46;
        s.hold_render_pass(46,&b,&prep).unwrap();
        s.verify_held(&cr2).unwrap();
        s.publish(&mut cr2).unwrap();
        s.note_published(&cr2);
        assert_eq!(s.stats.cross_vm_retargets[1],1);
        assert_eq!(s.stats.last_retarget[1].unit,46);
        assert_eq!(s.stats.last_retarget[1].old_vm,1);
        assert_eq!(s.stats.last_retarget[1].new_vm,2);
        s.retire(&mut cr2).unwrap();
    }

    #[test]fn render_ext_tiers_grow_on_demand_and_keep_shallow_clients_bounded(){
        use crate::g16::resources::{BASE_RENDER_SLOTS, EXT_RENDER_TIERS, target_render_slots};
        let tier0_end = EXT_RENDER_TIERS[0].1;
        let tier1_end = EXT_RENDER_TIERS[1].1;
        let tier2_end = EXT_RENDER_TIERS[2].1;
        let full_end = EXT_RENDER_TIERS[3].1;
        assert_eq!((BASE_RENDER_SLOTS, tier0_end, tier1_end, tier2_end, full_end), (2, 8, 18, 32, 48));

        // Steady 60 fps (16.67 ms) and 120 fps (8.33 ms) single-pass depth-1 clients
        // finish each frame before the next arrives (active_passes == 0) and stay on
        // the two base pass slots without allocating any RenderExtArena tier.
        for period_ns in [16_666_667u64, 8_333_333u64] {
            let mut last = 0u64;
            let mut burst = 0u32;
            for step in 1u64..=10 {
                assert_eq!(
                    target_render_slots(&mut last, &mut burst, step * period_ns, 1, 0, false, BASE_RENDER_SLOTS),
                    BASE_RENDER_SLOTS
                );
                assert_eq!(burst, 0);
            }
        }

        // A 2-pass compositor or shallow depth-2 overlap grows ONLY to Tier 0 (8 slots),
        // never allocating Tier 1 or Tier 2 until live concurrency actually requires them.
        let mut last = 0u64;
        let mut burst = 0u32;
        assert_eq!(
            target_render_slots(&mut last, &mut burst, 100_000_000, 2, 0, false, BASE_RENDER_SLOTS),
            tier0_end
        );
        // Back-to-back 2-pass frames with 2 active passes (need = 2 + 2 + 1 = 5 <= 8) stay on Tier 0.
        assert_eq!(
            target_render_slots(&mut last, &mut burst, 108_333_333, 2, 2, false, tier0_end),
            tier0_end
        );

        // Heavy multi-ms pipelined renders (5 ms and 16.6 ms apart) overlap an already-active
        // pass and grow progressively: Tier 0 -> Tier 1 -> Tier 2 only as depth climbs.
        let mut last = 0u64;
        let mut burst = 0u32;
        let mut backed = BASE_RENDER_SLOTS;
        backed = target_render_slots(&mut last, &mut burst, 1_000_000, 1, 0, false, backed);
        assert_eq!(backed, BASE_RENDER_SLOTS);
        backed = target_render_slots(&mut last, &mut burst, 6_000_000, 1, 1, false, backed);
        assert_eq!(backed, tier0_end);
        backed = target_render_slots(&mut last, &mut burst, 22_600_000, 1, 6, false, backed);
        assert_eq!(backed, tier0_end); // 6 + 1 + 1 == 8 fits in Tier 0
        backed = target_render_slots(&mut last, &mut burst, 39_200_000, 1, 7, false, backed);
        assert_eq!(backed, tier1_end); // 7 + 1 + 1 == 9 grows to Tier 1 (18 slots)
        backed = target_render_slots(&mut last, &mut burst, 55_800_000, 1, 16, false, backed);
        assert_eq!(backed, tier1_end); // 16 + 1 + 1 == 18 fits in Tier 1
        backed = target_render_slots(&mut last, &mut burst, 72_400_000, 1, 17, false, backed);
        assert_eq!(backed, tier2_end); // 17 + 1 + 1 == 19 grows to Tier 2 (32 slots)
        backed = target_render_slots(&mut last, &mut burst, 89_000_000, 1, 30, false, backed);
        assert_eq!(backed, tier2_end); // 30 + 1 + 1 == 32 fits in Tier 2
        backed = target_render_slots(&mut last, &mut burst, 105_600_000, 1, 31, false, backed);
        assert_eq!(backed, full_end); // 31 + 1 + 1 == 33 grows to Tier 3 (48 slots)

        // Sub-2 ms back-to-back single-pass bursts grow only to Tier 0 after 3 consecutive gaps.
        let mut last = 0u64;
        let mut burst = 0u32;
        assert_eq!(target_render_slots(&mut last, &mut burst, 1_000_000, 1, 0, false, BASE_RENDER_SLOTS), BASE_RENDER_SLOTS);
        assert_eq!(target_render_slots(&mut last, &mut burst, 2_000_000, 1, 0, false, BASE_RENDER_SLOTS), BASE_RENDER_SLOTS);
        assert_eq!(target_render_slots(&mut last, &mut burst, 3_000_000, 1, 0, false, BASE_RENDER_SLOTS), BASE_RENDER_SLOTS);
        assert_eq!(target_render_slots(&mut last, &mut burst, 4_000_000, 1, 0, false, BASE_RENDER_SLOTS), tier0_end);
        assert_eq!(burst, 3);
        assert_eq!(target_render_slots(&mut last, &mut burst, 5_000_000, 1, 0, false, tier0_end), tier0_end);

        // Multi-pass pipelined workloads stop at Tier 2 (32 slots) for 20-31 pass demand and
        // grow into Tier 3 (48 slots) only when live demand exceeds 32 slots:
        // 11-pass render.postfx: depth 2 (23) -> Tier 2, depth 3 (34) -> Tier 3;
        // 7-pass compress.bw array: depth 3 (22) -> Tier 2, depth 5 (36) -> Tier 3;
        // 4-pass render.shadow: depth 5 (21) -> Tier 2, depth 8 (33) -> Tier 3.
        let mut last = 0u64;
        let mut burst = 0u32;
        assert_eq!(target_render_slots(&mut last, &mut burst, 10_000_000, 11, 0, false, BASE_RENDER_SLOTS), tier1_end);
        assert_eq!(target_render_slots(&mut last, &mut burst, 15_000_000, 11, 11, false, tier1_end), tier2_end);
        assert_eq!(target_render_slots(&mut last, &mut burst, 18_000_000, 11, 22, false, tier2_end), full_end);
        assert_eq!(target_render_slots(&mut last, &mut burst, 20_000_000, 7, 7, false, tier1_end), tier1_end);
        assert_eq!(target_render_slots(&mut last, &mut burst, 25_000_000, 7, 14, false, tier1_end), tier2_end);
        assert_eq!(target_render_slots(&mut last, &mut burst, 28_000_000, 7, 28, false, tier2_end), full_end);
        assert_eq!(target_render_slots(&mut last, &mut burst, 30_000_000, 4, 12, false, tier1_end), tier1_end);
        assert_eq!(target_render_slots(&mut last, &mut burst, 35_000_000, 4, 16, false, tier1_end), tier2_end);
        assert_eq!(target_render_slots(&mut last, &mut burst, 38_000_000, 4, 28, false, tier2_end), full_end);
        assert_eq!(target_render_slots(&mut last, &mut burst, 40_000_000, 8, 0, false, BASE_RENDER_SLOTS), tier1_end);
        assert_eq!(target_render_slots(&mut last, &mut burst, 50_000_000, 20, 0, false, BASE_RENDER_SLOTS), tier2_end);
        assert_eq!(target_render_slots(&mut last, &mut burst, 60_000_000, 32, 0, false, BASE_RENDER_SLOTS), full_end);

        // Verify exact per-slot mapped backing bytes for Base vs Ext slots.
        let mut o_base = Objects::new();
        g16::slots::PassSlot::new(&mut o_base, 0, 1, &crate::g16::object::test_cmds((0) as u64), 0).unwrap();
        let base_slot_bytes: usize = o_base.objects.iter().map(|obj| obj.mapped).sum();
        // Microsequences and barrier records are the device-lifetime records of the index.
        assert_eq!(base_slot_bytes, (16 * 1024 + 8 * 1024 + 448) * 1024);
        let mut o_ext = Objects::new();
        g16::slots::PassSlot::new(&mut o_ext, 2, 1, &crate::g16::object::test_cmds((2) as u64), 0).unwrap();
        let ext_slot_bytes: usize = o_ext.objects.iter().map(|obj| obj.mapped).sum();
        assert_eq!(ext_slot_bytes, (2 * 1024 + 1024 + 448) * 1024);
        // Each index's device-lifetime records: two work image pages, two microsequence pages
        // and one barrier page.
        let indices = crate::g16::object::PASS_CMDS.with(|p| p.borrow().len());
        let device_bytes: usize = crate::g16::object::PERSISTENT
            .with(|p| p.borrow().as_ref().unwrap().objects.iter().map(|obj| obj.mapped).sum());
        assert_eq!((indices, device_bytes), (2, 2 * 5 * 16 * 1024));
        // Cumulative extension backing across the 4 demand-grown tiers:
        // Tier 0 (6 ext): 20.625 MiB, Tier 1 (16 ext): 55.00 MiB,
        // Tier 2 (30 ext): 103.125 MiB, Tier 3 (46 ext): 158.125 MiB.
        assert_eq!((tier0_end - BASE_RENDER_SLOTS) * ext_slot_bytes, 21_120 * 1024);
        assert_eq!((tier1_end - BASE_RENDER_SLOTS) * ext_slot_bytes, 56_320 * 1024);
        assert_eq!((tier2_end - BASE_RENDER_SLOTS) * ext_slot_bytes, 105_600 * 1024);
        assert_eq!((full_end - BASE_RENDER_SLOTS) * ext_slot_bytes, 161_920 * 1024);
    }

    #[test]fn base_compute_quarantine_expands_fresh_vm_and_recovers_displacement(){
        use crate::g16::resources::should_expand_compute_ext;
        let mut o=Objects::new();let mut s=Slots::new().unwrap();
        let mut units=KVec::new();
        for k in 0..4u64 {
            units.push(g16::slots::ComputeSlot::new(&mut o,&g16::object::Factory,k,&crate::g16::object::test_unit_cmds(k)).unwrap(),0).unwrap();
        }
        let prep_full=g16::resources::ComputeArena{compute:units,render:None,hw_slots:None,shared_uma:None};
        let a=vm(1);let b=vm(2);
        // Retire base unit 0, then hang and quarantine base unit 1 (or vice versa):
        // unit 0 is now retired-undisplaced and unit 1 is quarantined -> base [0..2] exhausted.
        let mut c=Claims::new();
        assert_eq!(s.claim_compute_for(&prep_full,&mut c,Some(a.id)).unwrap(),Some(0));
        s.hold_vm(&c,&a).unwrap();s.publish(&mut c).unwrap();s.retire(&mut c).unwrap();
        assert_eq!(s.claim_compute_for(&prep_full,&mut c,Some(a.id)).unwrap(),Some(1));
        s.hold_vm(&c,&a).unwrap();s.publish(&mut c).unwrap();s.quarantine(&mut c);
        assert!(s.base_compute_quarantined());
        assert!(s.compute_exhausted_within(2));
        assert!(!s.compute_exhausted_within(4));
        // Fresh single-command VM expands extension units immediately because a base unit is quarantined.
        let mut last=0u64;let mut burst=0u32;
        assert!(!should_expand_compute_ext(&mut last,&mut burst,10_000_000,1,false));
        let mut last=0u64;let mut burst=0u32;
        assert!(should_expand_compute_ext(&mut last,&mut burst,10_000_000,1,s.base_compute_quarantined()));
        // Expanded fresh VM claims unit 2, retires cleanly, and displaces base unit 0 back to reusable.
        assert_eq!(s.claim_compute_for(&prep_full,&mut c,Some(b.id)).unwrap(),Some(2));
        s.hold_vm(&c,&b).unwrap();s.publish(&mut c).unwrap();s.retire(&mut c).unwrap();
        assert!(!s.compute_exhausted_within(2));
        assert!(s.compute_available(2));
        // A base-only (2-unit) VM can now claim displaced base unit 0 again.
        let mut base_units=KVec::new();
        for k in 0..2u64 {
            base_units.push(g16::slots::ComputeSlot::new(&mut o,&g16::object::Factory,k,&crate::g16::object::test_unit_cmds(k)).unwrap(),0).unwrap();
        }
        let prep_base=g16::resources::ComputeArena{compute:base_units,render:None,hw_slots:None,shared_uma:None};
        assert_eq!(s.claim_compute_for(&prep_base,&mut c,Some(b.id)).unwrap(),Some(0));
        s.release(&mut c);
    }

    #[test]fn two_pipe_compute_out_of_order_retire_and_base_unit_isolation(){
        let mut o=Objects::new();let mut s=Slots::new().unwrap();
        let p1_start = g16::hw::sizes::PIPE1_COMPUTE_START;
        let mut units=KVec::new();
        for k in 0..(p1_start + 2) as u64 {
            units.push(g16::slots::ComputeSlot::new(&mut o,&g16::object::Factory,k,&crate::g16::object::test_unit_cmds(k)).unwrap(),0).unwrap();
        }
        let prep=g16::resources::ComputeArena{compute:units,render:None,hw_slots:None,shared_uma:None};
        let a=vm(1);let b=vm(2);
        // Pipe 0 claims unit 0; pipe 1 stays out of 0..PIPE1_COMPUTE_START and claims PIPE1_COMPUTE_START.
        let mut c0=Claims::new();
        let mut c1=Claims::new();
        assert_eq!(s.claim_compute_for_pipe(&prep,&mut c0,Some(a.id),0).unwrap(),Some(0));
        assert_eq!(c0.compute_pipe,0);
        s.hold_vm(&c0,&a).unwrap();s.publish(&mut c0).unwrap();
        assert_eq!(s.claim_compute_for_pipe(&prep,&mut c1,Some(a.id),1).unwrap(),Some(p1_start));
        assert_eq!(c1.compute_pipe,1);
        s.hold_vm(&c1,&a).unwrap();s.publish(&mut c1).unwrap();
        // Pipe 1 finishes ahead of still-running pipe 0: retire must succeed (no EINVAL).
        assert_eq!(s.retire(&mut c1),Ok(()));
        // Second pipe-1 flight claims PIPE1_COMPUTE_START + 1 and retires, displacing PIPE1_COMPUTE_START.
        let mut c1b=Claims::new();
        assert_eq!(s.claim_compute_for_pipe(&prep,&mut c1b,Some(a.id),1).unwrap(),Some(p1_start + 1));
        s.hold_vm(&c1b,&a).unwrap();s.publish(&mut c1b).unwrap();
        assert_eq!(s.retire(&mut c1b),Ok(()));
        assert!(s.compute_available_for_pipe(p1_start + 2,1));
        // Now pipe 0's unit 0 retires: pipe 1's newer retirement must NOT mark unit 0 reusable,
        // while base unit 1 remains fresh so a 2-unit base-only VM is never exhausted!
        assert_eq!(s.retire(&mut c0),Ok(()));
        assert!(!s.compute_exhausted_within(2));
        assert!(s.compute_available(2));
        // Pipe 0 claims base unit 1 (not undisplaced unit 0), publishes, and retires -> unit 0 displaced!
        let mut c0b=Claims::new();
        assert_eq!(s.claim_compute_for_pipe(&prep,&mut c0b,Some(b.id),0).unwrap(),Some(1));
        s.hold_vm(&c0b,&b).unwrap();s.publish(&mut c0b).unwrap();
        assert_eq!(s.retire(&mut c0b),Ok(()));
        assert!(!s.compute_exhausted_within(2));
        assert!(s.compute_available(2));
        // A 2-unit base-only VM can claim displaced base unit 0 on pipe 0, while pipe 1
        // reclaims displaced extension unit PIPE1_COMPUTE_START without touching 0..PIPE1_COMPUTE_START.
        let mut base_units=KVec::new();
        for k in 0..2u64 {
            base_units.push(g16::slots::ComputeSlot::new(&mut o,&g16::object::Factory,k,&crate::g16::object::test_unit_cmds(k)).unwrap(),0).unwrap();
        }
        let prep_base=g16::resources::ComputeArena{compute:base_units,render:None,hw_slots:None,shared_uma:None};
        let mut c0c=Claims::new();
        assert_eq!(s.claim_compute_for_pipe(&prep_base,&mut c0c,Some(b.id),0).unwrap(),Some(0));
        let mut c1c=Claims::new();
        assert_eq!(s.claim_compute_for_pipe(&prep,&mut c1c,Some(b.id),1).unwrap(),Some(p1_start));
        s.release(&mut c0c);
        s.release(&mut c1c);
    }

    #[test]fn scs_compute_and_base_pb_route_around_quarantined_slots(){
        use crate::g16::resources::{pick_base_pb_slots, pick_scs_compute_slots};
        let mut o=Objects::new();let mut s=Slots::new().unwrap();
        let p1_start = g16::hw::sizes::PIPE1_COMPUTE_START;
        let mut full_units=KVec::new();
        for k in 0..g16::hw::sizes::COMPUTE_UNITS as u64 {
            full_units.push(g16::slots::ComputeSlot::new(&mut o,&g16::object::Factory,k,&crate::g16::object::test_unit_cmds(k)).unwrap(),0).unwrap();
        }
        let prep_full=g16::resources::ComputeArena{compute:full_units,render:None,hw_slots:None,shared_uma:None};
        let bad=vm(1);let fresh=vm(2);let other=vm(3);
        // Exact dcp102b sequence: a prior process hangs and permanently quarantines compute unit 0.
        let mut c=Claims::new();
        assert_eq!(s.claim_compute_for_pipe(&prep_full,&mut c,Some(bad.id),0).unwrap(),Some(0));
        s.hold_vm(&c,&bad).unwrap();s.publish(&mut c).unwrap();s.quarantine(&mut c);
        assert_eq!(s.quarantined_compute_mask(), 1u64 << 0);
        // Pipe 1 runs concurrent non-SCS compute on PIPE1_COMPUTE_START..COMPUTE_UNITS.
        let mut c_p1=Claims::new();
        assert_eq!(s.claim_compute_for_pipe(&prep_full,&mut c_p1,Some(other.id),1).unwrap(),Some(p1_start));
        s.hold_vm(&c_p1,&other).unwrap();s.publish(&mut c_p1).unwrap();s.retire(&mut c_p1).unwrap();
        // Brand-new SCS compute VM skips quarantined unit 0 and binds [1, 2] (mask 0b110), both < PIPE1_COMPUTE_START.
        let scs_slots = pick_scs_compute_slots(
            s.quarantined_compute_mask(),
            s.quarantined_compute_uma_mask(),
            g16::hw::sizes::COMPUTE_UNITS,
        );
        assert_eq!(scs_slots, [1, 2]);
        let mut scs_units=KVec::new();
        for (local, &hw_slot) in scs_slots.iter().enumerate() {
            scs_units.push(g16::slots::ComputeSlot::new(&mut o,&g16::object::Factory,local as u64,&crate::g16::object::test_unit_cmds(hw_slot as u64)).unwrap(),0).unwrap();
        }
        let prep_scs=g16::resources::ComputeArena{compute:scs_units,render:None,hw_slots:Some(scs_slots),shared_uma:None};
        let scs_mask = prep_scs.compute_slot_mask().unwrap();
        assert_eq!(scs_mask, (1u64 << 1) | (1u64 << 2));
        // Execute two back-to-back SCS compute commands (e.g. rt.scene p_rt + p_comp) repeatedly:
        // must never hit compute_exhausted_in_mask and must ping-pong cleanly across [1, 2].
        for expected in [1usize, 2, 1, 2] {
            assert!(!s.compute_exhausted_in_mask(scs_mask));
            assert!(s.compute_available_in_mask(scs_mask));
            let mut cs=Claims::new();
            assert_eq!(s.claim_compute_for_pipe(&prep_scs,&mut cs,Some(fresh.id),0).unwrap(),Some(expected));
            s.hold_vm(&cs,&fresh).unwrap();s.publish(&mut cs).unwrap();s.retire(&mut cs).unwrap();
        }
        // Up to 4 quarantines in 0..PIPE1_COMPUTE_START stay inside pipe-0-exclusive 0..6; beyond that falls back cleanly.
        assert_eq!(pick_scs_compute_slots(0b001111, 0, g16::hw::sizes::COMPUTE_UNITS), [4, 5]);
        assert_eq!(pick_scs_compute_slots(0b111111, 0, g16::hw::sizes::COMPUTE_UNITS), [6, 7]);
        assert_eq!(pick_scs_compute_slots(0, 1u32 << 0, g16::hw::sizes::COMPUTE_UNITS), [1, 2]);
        assert_eq!(pick_scs_compute_slots(1u64 << 1, 1u32 << 0, g16::hw::sizes::COMPUTE_UNITS), [2, 3]);
        // Twin fix: pick_base_pb_slots skips quarantined warm PB slots and falls back to EXT_PB_SLOTS.
        assert_eq!(pick_base_pb_slots(0, 0), [0, 1]);
        assert_eq!(pick_base_pb_slots(3, 1u32 << 3), [4, 5]);
        assert_eq!(pick_base_pb_slots(3, (1u32 << 3) | (1u32 << 4)), [5, 6]);
        let all_warm_but_one = ((1u32 << g16::hw::sizes::WARM_PB_SLOTS) - 1) & !(1u32 << 7);
        assert_eq!(pick_base_pb_slots(0, all_warm_but_one), [7, g16::hw::sizes::WARM_PB_SLOTS]);
        // Confirm Pools::exhausted_for_mask_mode stays false for render_scs with picked healthy slots.
        let mut pools = g16::pools::Pools::new(&driver::AsahiDrmDevice(device::Device));
        let bad_vm = vm(10);
        let good_vm = vm(11);
        let factory = g16::object::Factory;
        let budget = g16::budget::Budget::new().unwrap();
        let ep = g16::pools::PbEpoch::new(
            &factory,
            &bad_vm,
            g16::budget::Budget::reserve(&budget, 1).unwrap().take().unwrap(),
        )
        .unwrap();
        ep.prepare(3, 0x70c0000000, 2048).unwrap();
        ep.expose();
        pools.publish_flight(3);
        pools.quarantine_flight(3, Some(ep));
        let picked = pick_base_pb_slots(3, pools.quarantined_mask());
        assert_eq!(picked, [4, 5]);
        let pb_mask = (1u32 << picked[0]) | (1u32 << picked[1]);
        assert!(!pools.exhausted_for_mask_mode(&good_vm, pb_mask, picked[0], true));
    }

    #[test]fn render_only_pb_routing_without_quarantine_matches_v29_for_any_boot_history(){
        use crate::g16::resources::pick_base_pb_slots;
        let warm = g16::hw::sizes::WARM_PB_SLOTS;
        // v29 (4310e041) gave a new render arena [start % WARM_PB_SLOTS, home + 1]. With nothing
        // quarantined the quarantine-aware picker must be that exact pair for every start.
        for start in 0..(4 * warm) {
            assert_eq!(pick_base_pb_slots(start, 0), [start % warm, (start + 1) % warm]);
        }
        // render.light [procs] d=16 (dcp103a, dcp103b) makes WARM_PB_SLOTS render-only VMs. Earlier
        // work in the same boot only moves `next_pb_slot`: whatever the start, every warm slot is
        // the home of exactly one of them and the alternate of exactly one other.
        for start in [0usize, 1, 7, 15, 16, 39, 1000] {
            let mut home = [0u32; 32];
            let mut alt = [0u32; 32];
            for vm in 0..warm {
                let [h, a] = pick_base_pb_slots(start + vm, 0);
                assert_ne!(h, a);
                home[h] += 1;
                alt[a] += 1;
            }
            assert!(home[..warm].iter().all(|&n| n == 1), "start {start}: {home:?}");
            assert!(alt[..warm].iter().all(|&n| n == 1), "start {start}: {alt:?}");
            assert!(home[warm..].iter().chain(&alt[warm..]).all(|&n| n == 0));
        }
    }

    #[test]fn base_render_quarantine_expands_fresh_vm_and_recovers_displacement(){
        use crate::g16::resources::{BASE_RENDER_SLOTS, EXT_RENDER_TIERS, target_render_slots_for};
        let mut o=Objects::new();let mut s=Slots::new().unwrap();
        let mut passes=KVec::new();
        for k in 0..4u64 {
            passes.push(g16::slots::PassSlot::new(&mut o, k, 1, &crate::g16::object::test_cmds((k) as u64), 0).unwrap(),0).unwrap();
        }
        let render=sync::Arc::new(render_arena(passes),0).unwrap();
        let prep=g16::resources::Prepared{compute:KVec::new(),render:Some(render),hw_slots:None,shared_uma:None};
        let a=vm(1);let b=vm(2);
        let geo=g16::encode::Geometry{tpc_bytes:0x1000,tilemap_bytes:0x1000};
        // Retire base pass slot 0, then hang and quarantine base pass slot 1 -> base [0..2] exhausted.
        let mut c0=Claims::new();c0.pass[0]=0;c0.pass_count=1;c0.pass_mask=1<<0;
        s.claim_pass_in(&prep,0,Some(a.id),0x1000).unwrap();
        s.hold_vm(&c0,&a).unwrap();s.publish(&mut c0).unwrap();s.retire(&mut c0).unwrap();
        let mut c1=Claims::new();c1.pass[0]=1;c1.pass_count=1;c1.pass_mask=1<<1;
        s.claim_pass_in(&prep,1,Some(a.id),0x1000).unwrap();
        s.hold_vm(&c1,&a).unwrap();s.publish(&mut c1).unwrap();s.quarantine(&mut c1);
        assert_eq!(s.quarantined_render_mask(), 1 << 1);
        assert!(s.render_exhausted_within(2));
        assert!(!s.render_exhausted_within(4));
        // Fresh single-pass VM expands Tier 0 RenderExtArena immediately because a base pass slot is quarantined.
        let mut last=0u64;let mut burst=0u32;
        assert_eq!(
            target_render_slots_for(&mut last,&mut burst,10_000_000,1,0,s.quarantined_render_mask(),BASE_RENDER_SLOTS,BASE_RENDER_SLOTS,1),
            (EXT_RENDER_TIERS[0].1, EXT_RENDER_TIERS[0].1)
        );
        // Expanded VM picks and retires pass slot 2, displacing base pass slot 0 back to reusable.
        let k=s.pick_pass_in(&prep,&geo,0).unwrap();
        assert_eq!(k,2);
        let mut c2=Claims::new();c2.pass[0]=k as u32;c2.pass_count=1;c2.pass_mask=1<<k;
        s.claim_pass_in(&prep,k,Some(b.id),0x1000).unwrap();
        s.hold_vm(&c2,&b).unwrap();s.publish(&mut c2).unwrap();s.retire(&mut c2).unwrap();
        assert!(!s.render_exhausted_within(2));
    }

    // A firmware recovery quarantines the pass slots of the flights it aborts, forever. Each `k` is
    // published by a faulting VM and aborted.
    fn quarantine_passes(s:&mut Slots,prep:&g16::resources::Prepared,slots:impl Iterator<Item=usize>){
        let bad=vm(900);
        for k in slots {
            let mut c=Claims::new();c.pass[0]=k as u32;c.pass_count=1;c.pass_mask=1u64<<k;
            s.claim_pass_in(prep,k,Some(bad.id),0x1000).unwrap();
            s.hold_vm(&c,&bad).unwrap();s.publish(&mut c).unwrap();s.quarantine(&mut c);
        }
    }
    fn all_passes(n:usize)->g16::resources::Prepared{
        let mut o=Objects::new();let mut passes=KVec::new();
        for k in 0..n {
            passes.push(g16::slots::PassSlot::new(&mut o, k as u64, 1, &crate::g16::object::test_cmds(k as u64), 0).unwrap(),0).unwrap();
        }
        let render=sync::Arc::new(render_arena(passes),0).unwrap();
        g16::resources::Prepared{compute:KVec::new(),render:Some(render),hw_slots:None,shared_uma:None}
    }
    /// Slots a fresh VM backs for its first, single-pass render.
    fn fresh_vm_slots(quarantined:u64)->(usize,usize){
        use crate::g16::resources::{BASE_RENDER_SLOTS, target_render_slots_for};
        let (mut last,mut burst)=(0u64,0u32);
        target_render_slots_for(&mut last,&mut burst,10_000_000,1,0,quarantined,BASE_RENDER_SLOTS,BASE_RENDER_SLOTS,1)
    }

    #[test]fn quarantined_tier0_backs_a_fresh_vm_from_a_higher_tier(){
        use crate::g16::resources::EXT_RENDER_TIERS;
        let tier0=EXT_RENDER_TIERS[0].1;let tier1=EXT_RENDER_TIERS[1].1;
        let mut s=Slots::new().unwrap();
        quarantine_passes(&mut s,&all_passes(g16::hw::sizes::RENDER_SLOTS),0..tier0);
        // The engine cancels (ECANCELED) a job whose backed pass slots can never be claimed again.
        assert!(s.render_exhausted_within(tier0));
        assert!(!s.render_exhausted());
        let (backed,single)=fresh_vm_slots(s.quarantined_render_mask());
        assert!(!s.render_exhausted_within(backed),"a fresh VM backs {backed} slots, all quarantined: ECANCELED");
        // The smallest tier that holds healthy slots; the PB heap still follows the VM's own demand.
        assert_eq!((backed,single),(tier1,tier0));
        // The VM renders from the healthy slots, again and again, and never from a quarantined one.
        let prep=all_passes(backed);let b=vm(2);
        let geo=g16::encode::Geometry{tpc_bytes:0x1000,tilemap_bytes:0x1000};
        for _ in 0..3*tier1 {
            assert!(s.pass_available(backed));
            let k=s.pick_pass_in_for(&prep,&geo,0,Some(b.id)).unwrap();
            assert!((tier0..tier1).contains(&k),"picked quarantined slot {k}");
            let mut c=Claims::new();c.pass[0]=k as u32;c.pass_count=1;c.pass_mask=1u64<<k;
            s.claim_pass_in(&prep,k,Some(b.id),0x1000).unwrap();
            s.hold_vm(&c,&b).unwrap();s.publish(&mut c).unwrap();s.retire(&mut c).unwrap();
            assert!(!s.render_exhausted_within(backed));
        }
        // Every faulted slot is still quarantined and can't be claimed, with or without the fix.
        assert_eq!(s.quarantined_render_mask(),(1u64<<tier0)-1);
        assert_eq!(s.lifetime_counts()[1].quarantined as usize,tier0);
        for k in 0..tier0 {
            assert!(s.claim_pass_in(&prep,k,Some(b.id),0x1000).is_err());
        }
    }

    #[test]fn render_tiers_count_only_slots_outside_quarantine(){
        use crate::g16::resources::{BASE_RENDER_SLOTS, EXT_RENDER_TIERS, target_render_slots_for};
        let ends=EXT_RENDER_TIERS.map(|(_,end)|end);let total=g16::hw::sizes::RENDER_SLOTS;
        let low=|n:usize|u64::MAX>>(64-n);
        assert_eq!(fresh_vm_slots(0),(BASE_RENDER_SLOTS,BASE_RENDER_SLOTS));
        // Slots above the ones a VM needs don't matter to it.
        assert_eq!(fresh_vm_slots(low(total)&!low(BASE_RENDER_SLOTS)),(BASE_RENDER_SLOTS,BASE_RENDER_SLOTS));
        // One render and the slot that displaces it: two healthy slots are enough, one is not, as the
        // last slot published stays with its owner until another one retires.
        assert_eq!(fresh_vm_slots(low(6)).0,ends[0]);
        assert_eq!(fresh_vm_slots(low(7)).0,ends[1]);
        assert_eq!(fresh_vm_slots(low(8)).0,ends[1]);
        assert_eq!(fresh_vm_slots(low(16)).0,ends[1]);
        assert_eq!(fresh_vm_slots(low(17)).0,ends[2]);
        assert_eq!(fresh_vm_slots(low(18)).0,ends[2]);
        assert_eq!(fresh_vm_slots(low(32)).0,ends[3]);
        // A tier with no healthy slot of its own is passed over, not stopped at.
        assert_eq!(fresh_vm_slots(low(total)&!(0b11<<18)).0,ends[2]);
        // Ten passes at once need 11 healthy slots: 18 hold them, 10 healthy of 18 do not.
        let need=|quarantined:u64,count:usize,active:u32|{
            let (mut last,mut burst)=(0u64,0u32);
            target_render_slots_for(&mut last,&mut burst,10_000_000,count,active,quarantined,BASE_RENDER_SLOTS,BASE_RENDER_SLOTS,1).0
        };
        assert_eq!((need(0,10,0),need(low(7),10,0),need(low(8),10,0)),(ends[1],ends[1],ends[2]));
        assert_eq!((need(0,4,6),need(low(7),4,6),need(low(8),4,6)),(ends[1],ends[1],ends[2]));
        // The J516s after 11 recoveries: 15 slots quarantined, every base and Tier 0 slot among them.
        let j516s=low(8)|(0x7f<<8);
        assert_eq!(j516s.count_ones(),15);
        assert_eq!(fresh_vm_slots(j516s).0,ends[1]);
        // Too few healthy slots anywhere: the ones there are, and no tier without any.
        assert_eq!(need(low(40),20,0),ends[3]);
        assert_eq!(fresh_vm_slots(low(total)&!(1<<9)).0,ends[1]);
        assert_eq!(fresh_vm_slots(low(total)).0,ends[0]);
        // A VM that already has more slots keeps them.
        let (mut last,mut burst)=(0u64,0u32);
        assert_eq!(target_render_slots_for(&mut last,&mut burst,10_000_000,1,0,low(8),ends[2],BASE_RENDER_SLOTS,1).0,ends[2]);
        // Without a quarantine no demand changes: the target holds the demand, or is every slot.
        for count in 1..=total { for active in 0..total as u32 {
            let t=need(0,count,active);
            assert!(t==total||t>=count+active as usize+1);
            assert!(t==BASE_RENDER_SLOTS||ends.contains(&t));
        }}
    }

    #[test]fn all_render_slots_quarantined_stays_exhausted(){
        let total=g16::hw::sizes::RENDER_SLOTS;
        let mut s=Slots::new().unwrap();let prep=all_passes(total);
        quarantine_passes(&mut s,&prep,0..total);
        assert_eq!(s.quarantined_render_mask(),u64::MAX>>(64-total));
        assert!(s.render_exhausted());
        let (backed,_)=fresh_vm_slots(s.quarantined_render_mask());
        assert!(s.render_exhausted_within(backed)&&s.render_exhausted_within(total));
        assert!(!s.pass_available(total));
        let geo=g16::encode::Geometry{tpc_bytes:0x1000,tilemap_bytes:0x1000};
        assert!(s.pick_pass_in(&prep,&geo,0).is_none());
    }

    #[test]fn async_scrub_queue_and_recovery_generation_guard(){
        use crate::g16::slots::ScrubQueue;
        let mut o=Objects::new();let mut s=Slots::new().unwrap();let arena=arenas(&mut o);
        let render=sync::Arc::new(arena.render,0).unwrap();
        let prep=g16::resources::Prepared{compute:arena.compute.compute,render:Some(render.clone()),hw_slots:None,shared_uma:None};
        let a=vm(1);
        let geo=g16::encode::Geometry{tpc_bytes:0x1000,tilemap_bytes:0x2000};
        // Prime and displace slot 0.
        let mut c0=Claims::new();c0.pass[0]=0;c0.pass_mask=1;
        s.claim_pass_in(&prep,0,Some(a.id),0x2000).unwrap();
        s.hold_vm(&c0,&a).unwrap();s.hold_arenas(&c0,&prep);s.publish(&mut c0).unwrap();
        render.set_dirty(0,0x1000,0x2000).unwrap();
        render.passes[0].tilemap.fill(0,0x66,0x2000).unwrap();
        s.retire(&mut c0).unwrap();
        let mut c1=Claims::new();c1.pass[0]=1;c1.pass_mask=2;
        s.claim_pass_in(&prep,1,Some(a.id),0x1000).unwrap();
        s.hold_vm(&c1,&a).unwrap();s.hold_arenas(&c1,&prep);s.publish(&mut c1).unwrap();
        s.retire(&mut c1).unwrap();

        // Hand staged scrub off via ScrubQueue; waiter is woken on completion and woke flag is set.
        s.stage_displaced_pass_scrubs();
        let batch=s.take_staged_scrubs();
        assert!(!batch.is_empty());
        let mut q=ScrubQueue::new();
        assert!(q.push_batch(batch));
        assert!(s.scrubbing_active());
        assert_eq!(s.pick_pass_in(&prep,&geo,0),None);
        let mut item=q.pop().expect("queued scrub");
        assert!(q.pop().is_none());
        let wmb_before=g16::engine::WMB_CALLS.load(std::sync::atomic::Ordering::SeqCst);
        assert!(item.run_one());
        assert!(g16::engine::WMB_CALLS.load(std::sync::atomic::Ordering::SeqCst)>wmb_before);
        assert!(!s.scrubbing_active());
        assert!(s.take_scrub_woke());
        assert!(!s.take_scrub_woke());
        assert_eq!(s.pick_pass_in(&prep,&geo,0),Some(0));
        s.claim_pass_in(&prep,0,Some(a.id),0x2000).unwrap();
        assert!(!s.render_needs_full_work(0));

        // Re-displace slot 0, stage scrub, then simulate recovery invalidate_scrub() BEFORE
        // the async scrub runs: it must clear scrubbing without marking clean, so next claim
        // performs a full scrub.
        let mut c0=Claims::new();c0.pass[0]=0;c0.pass_mask=1;
        s.hold_vm(&c0,&a).unwrap();s.hold_arenas(&c0,&prep);s.publish(&mut c0).unwrap();s.retire(&mut c0).unwrap();
        let mut c1=Claims::new();c1.pass[0]=1;c1.pass_mask=2;
        s.claim_pass_in(&prep,1,Some(a.id),0x1000).unwrap();
        s.hold_vm(&c1,&a).unwrap();s.hold_arenas(&c1,&prep);s.publish(&mut c1).unwrap();s.retire(&mut c1).unwrap();
        s.stage_displaced_pass_scrubs();
        assert!(q.push_batch(s.take_staged_scrubs()));
        assert!(s.scrubbing_active());
        s.invalidate_scrub();
        let mut stale=q.pop().expect("stale scrub");
        assert!(!stale.run_one());
        assert!(!s.scrubbing_active());
        s.claim_pass_in(&prep,0,Some(a.id),0x2000).unwrap();
        assert!(s.render_needs_full_work(0));
    }

    #[test]fn lazy_tilemap_prefix_scrub_and_classed_slot_selection_avoid_overscrub(){
        let mut o=Objects::new();let mut s=Slots::new().unwrap();
        let mut passes=KVec::new();
        for k in 0..3u64 {
            passes.push(g16::slots::PassSlot::new(&mut o, k, 1, &crate::g16::object::test_cmds((k) as u64), 0).unwrap(),0).unwrap();
        }
        let render=sync::Arc::new(render_arena(passes),0).unwrap();
        let prep=g16::resources::Prepared{compute:KVec::new(),render:Some(render.clone()),hw_slots:None,shared_uma:None};
        let a=vm(1);let b=vm(2);
        let pub_retire=|s:&mut Slots,k:usize,vm:&sync::Arc<g16::vm::VmState>|{
            let mut c=Claims::new();c.pass[0]=k as u32;c.pass_mask=1u64<<k;
            s.hold_vm(&c,vm).unwrap();s.hold_arenas(&c,&prep);s.publish(&mut c).unwrap();s.retire(&mut c).unwrap();
        };
        // Slot 0 runs a large pass (0x10000), then a small pass (0x2000) -> dirty=0x10000, last=0x2000.
        s.claim_pass_in(&prep,0,Some(a.id),0x10000).unwrap();
        prep.set_pass_dirty(0,0x2000,0x10000,0x200).unwrap();
        render.passes[0].tilemap.fill(0,0x55,0x10000).unwrap();
        pub_retire(&mut s,0,&a);
        s.claim_pass_in(&prep,1,Some(a.id),0x2000).unwrap();
        prep.set_pass_dirty(1,0x1000,0x2000,0x200).unwrap();
        pub_retire(&mut s,1,&a);
        // Synchronous small claim on slot 0 only zeroes 0..0x2000 and leaves 0x2000..0x10000 dirty.
        s.claim_pass_in(&prep,0,Some(a.id),0x2000).unwrap();
        assert_eq!(render.passes[0].tilemap.fills.lock().unwrap().last(),Some(&(0,0x2000)));
        assert_eq!(render.passes[0].tilemap.snapshot()[0x2000],0x55);
        prep.set_pass_dirty(0,0x1000,0x2000,0x1000).unwrap(); // multi-layer heap=0x1000
        render.passes[0].tilemap.fill(0,0x66,0x2000).unwrap();
        render.passes[0].heap.fill(0,0x77,0x1000).unwrap();
        pub_retire(&mut s,0,&a);
        // Slot 2 retires to displace slot 0; both slot 0 (partial) and slot 1 (fully clean) scrub off-lock.
        s.claim_pass_in(&prep,2,Some(a.id),0x2000).unwrap();
        prep.set_pass_dirty(2,0x1000,0x2000,0x200).unwrap();
        pub_retire(&mut s,2,&a);
        s.stage_displaced_pass_scrubs();
        let _=drain_scrubs(s.take_staged_scrubs());
        // Slot 0 off-lock scrubbed ONLY 0..0x2000 tilemap and 0..0x1000 heap; high-water 0x10000 preserved!
        assert_eq!(render.tilemap_dirty[0].load(std::sync::atomic::Ordering::Acquire),0x10000);
        assert_eq!(render.tilemap_clean[0].load(std::sync::atomic::Ordering::Acquire),0x2000);
        assert_eq!(render.heap_dirty[0].load(std::sync::atomic::Ordering::Acquire),0);
        assert!(render.passes[0].tilemap.snapshot()[..0x2000].iter().all(|&x|x==0));
        assert_eq!(render.passes[0].tilemap.snapshot()[0x2000],0x55);
        assert!(render.passes[0].heap.snapshot()[..0x1000].iter().all(|&x|x==0));
        // Slot 1 off-lock scrubbed fully (dirty=0, clean=0).
        assert_eq!(render.tilemap_dirty[1].load(std::sync::atomic::Ordering::Acquire),0);
        assert_eq!(render.tilemap_clean[1].load(std::sync::atomic::Ordering::Acquire),0);
        // Cursor starts at 0 (after slot 2): small pass (0x2000) picks slot 0 (exact clean prefix),
        // while large pass (0x8000) prefers slot 1 (zero sync delta) over partial-clean slot 0!
        let small=g16::encode::Geometry{tpc_bytes:0x1000,tilemap_bytes:0x2000};
        let large=g16::encode::Geometry{tpc_bytes:0x1000,tilemap_bytes:0x8000};
        assert_eq!(s.pick_pass_in(&prep,&small,0),Some(0));
        assert_eq!(s.pick_pass_in(&prep,&large,0),Some(1));
        // Claiming partial-clean slot 0 for a medium pass (0x6000) zeroes ONLY tail delta (0x2000, 0x4000)
        // and performs zero heap fills.
        let heap_before=render.passes[0].heap.fills.lock().unwrap().len();
        s.claim_pass_in(&prep,0,Some(a.id),0x6000).unwrap();
        assert_eq!(render.passes[0].tilemap.fills.lock().unwrap().last(),Some(&(0x2000,0x4000)));
        assert_eq!(render.passes[0].heap.fills.lock().unwrap().len(),heap_before);
        assert!(render.passes[0].tilemap.snapshot()[..0x6000].iter().all(|&x|x==0));
        assert_eq!(render.passes[0].tilemap.snapshot()[0x6000],0x55);
        pub_retire(&mut s,0,&a);
        // Cross-VM switch on slot 0 still full-scrubs the preserved high-water mark (0x10000) + full heap (0x4000).
        s.claim_pass_in(&prep,1,Some(a.id),0x2000).unwrap();
        pub_retire(&mut s,1,&a);
        s.claim_pass_in(&prep,0,Some(b.id),0x2000).unwrap();
        assert_eq!(render.passes[0].tilemap.fills.lock().unwrap().last(),Some(&(0,0x10000)));
        assert_eq!(render.passes[0].heap.fills.lock().unwrap().last(),Some(&(0,0x4000)));
        assert!(render.passes[0].tilemap.snapshot()[..0x10000].iter().all(|&x|x==0));
    }
    #[test]fn pick_pass_in_for_minimizes_sync_scrub_bytes_when_no_full_clean_slot(){
        let mut o=Objects::new();let mut s=Slots::new().unwrap();
        let mut passes=KVec::new();
        for k in 0..4u64 {
            passes.push(g16::slots::PassSlot::new(&mut o, k, 1, &crate::g16::object::test_cmds(k), 0).unwrap(),0).unwrap();
        }
        let render=sync::Arc::new(render_arena(passes),0).unwrap();
        let prep=g16::resources::Prepared{compute:KVec::new(),render:Some(render.clone()),hw_slots:None,shared_uma:None};
        let a=vm(1);
        let pub_retire=|s:&mut Slots,k:usize,vm:&sync::Arc<g16::vm::VmState>|{
            let mut c=Claims::new();c.pass[0]=k as u32;c.pass_mask=1u64<<k;
            s.hold_vm(&c,vm).unwrap();s.hold_arenas(&c,&prep);s.publish(&mut c).unwrap();s.retire(&mut c).unwrap();
        };
        // Slot 0: dirty 0x10000 (cursor starts at 0 after slot 3 retires).
        s.claim_pass_in(&prep,0,Some(a.id),0x10000).unwrap();
        prep.set_pass_dirty(0,0x1000,0x10000,0x200).unwrap();
        render.passes[0].tilemap.fill(0,0x55,0x10000).unwrap();
        pub_retire(&mut s,0,&a);
        // Slot 1: dirty 0x10000, then small sync pass 0x2000 -> after off-lock scrub, partial clean
        // (clean=0x2000, heap=0), so for 0x8000 pass sync delta = 0x6000.
        s.claim_pass_in(&prep,1,Some(a.id),0x10000).unwrap();
        prep.set_pass_dirty(1,0x1000,0x10000,0x200).unwrap();
        pub_retire(&mut s,1,&a);
        // Slot 2: dirty 0x2000 + heap 0x200 -> for 0x8000 pass sync cost = 0x2200 (< slot 1's 0x6000
        // and < slot 0's 0x8200).
        s.claim_pass_in(&prep,2,Some(a.id),0x2000).unwrap();
        prep.set_pass_dirty(2,0x1000,0x2000,0x200).unwrap();
        render.passes[2].tilemap.fill(0,0xaa,0x2000).unwrap();
        pub_retire(&mut s,2,&a);
        // Re-run small pass on slot 1 so tilemap_last=0x2000 while high-water=0x10000, then displace with slot 3.
        s.claim_pass_in(&prep,1,Some(a.id),0x2000).unwrap();
        prep.set_pass_dirty(1,0x1000,0x2000,0x200).unwrap();
        pub_retire(&mut s,1,&a);
        s.claim_pass_in(&prep,3,Some(a.id),0x2000).unwrap();
        prep.set_pass_dirty(3,0x1000,0x2000,0x200).unwrap();
        pub_retire(&mut s,3,&a);
        // Only slots 0, 1, 2 are displaced; stage scrub only for slot 1 by marking 0 & 2 dirty without scrubbing.
        let geo_big = g16::encode::Geometry{tpc_bytes:0x1000,tilemap_bytes:0x8000};
        // Before any off-lock scrub: slot 0 needs 0x8200, slot 1 needs 0x8200, slot 2 needs 0x2200 -> picks slot 2!
        assert_eq!(s.pick_pass_in_for(&prep,&geo_big,0,Some(a.id)),Some(2));
        // Claiming slot 2 still scrubs all 0x2000 dirty bytes synchronously.
        s.claim_pass_in(&prep,2,Some(a.id),0x8000).unwrap();
        assert!(render.passes[2].tilemap.snapshot()[..0x2000].iter().all(|&b|b==0));
        assert_eq!(render.tilemap_dirty[2].load(std::sync::atomic::Ordering::Acquire),0);
    }
    #[test]fn pick_pass_in_for_requires_clean_ct_meta_for_full_clean(){
        let mut o=Objects::new();let mut s=Slots::new().unwrap();
        let mut passes=KVec::new();
        for k in 0..3u64 {
            passes.push(g16::slots::PassSlot::new(&mut o, k, 1, &crate::g16::object::test_cmds(k), g16::hw::client::CT_META_2C_SIZE as usize).unwrap(),0).unwrap();
        }
        let render=sync::Arc::new(render_arena(passes),0).unwrap();
        let prep=g16::resources::Prepared{compute:KVec::new(),render:Some(render.clone()),hw_slots:None,shared_uma:None};
        let a=vm(1);
        let pub_retire=|s:&mut Slots,k:usize,vm:&sync::Arc<g16::vm::VmState>|{
            let mut c=Claims::new();c.pass[0]=k as u32;c.pass_mask=1u64<<k;
            s.hold_vm(&c,vm).unwrap();s.hold_arenas(&c,&prep);s.publish(&mut c).unwrap();s.retire(&mut c).unwrap();
        };
        // Own slots 0..3 for VM a; slot 2 displaces slots 0 and 1 so off-lock scrub cleans both
        // (including ct_meta_dirty on slot 1).
        for k in 0..3 {
            s.claim_pass_in(&prep,k,Some(a.id),0x4000).unwrap();
            prep.set_pass_dirty(k,0x1000,0x4000,0x200).unwrap();
            render.ct_meta_dirty[k].store(0x2800, std::sync::atomic::Ordering::Release);
            render.passes[k].ct_meta.as_deref().unwrap().fill(0, 0xbb, 0x2800).unwrap();
            pub_retire(&mut s,k,&a);
        }
        s.stage_displaced_pass_scrubs();
        let _=drain_scrubs(s.take_staged_scrubs());
        assert_eq!(render.ct_meta_dirty[0].load(std::sync::atomic::Ordering::Acquire),0);
        assert_eq!(render.ct_meta_dirty[1].load(std::sync::atomic::Ordering::Acquire),0);
        assert!(render.passes[1].ct_meta.as_deref().unwrap().snapshot()[..0x2800].iter().all(|&b|b==0));
        // Now dirty ct_meta on slot 0 while scrub.is_clean(0) is true: cursor starts at 0,
        // so slot 0 must NOT be treated as full_clean and pick_pass_in_for must select slot 1.
        render.ct_meta_dirty[0].store(0x2800, std::sync::atomic::Ordering::Release);
        render.passes[0].ct_meta.as_deref().unwrap().fill(0, 0xaa, 0x2800).unwrap();
        let geo = g16::encode::Geometry{tpc_bytes:0x1000,tilemap_bytes:0x4000};
        assert_eq!(s.pick_pass_in_for(&prep,&geo,0,Some(a.id)),Some(1));
        // Claiming slot 0 synchronously scrubs dirty ct_meta bytes and clears ct_meta_dirty.
        s.claim_pass_in(&prep,0,Some(a.id),0x4000).unwrap();
        assert!(render.passes[0].ct_meta.as_deref().unwrap().snapshot()[..0x2800].iter().all(|&b|b==0));
        assert_eq!(render.ct_meta_dirty[0].load(std::sync::atomic::Ordering::Acquire),0);
    }
    #[test]fn queue_graph_objects_cache_only_firmware_owned_records(){
        use g16::object::Class;
        use g16::graph::{ComputeGraph, FwAbi, RenderGraph, cmd_fw, cmd_shared, graph_fw, qinfo_cached};
        assert_eq!(graph_fw(), Class::FwCached);
        assert!(qinfo_cached());
        assert_eq!(cmd_fw(), Class::Fw);
        assert_eq!(cmd_shared(), Class::Shared);
        let mut o = Objects::new();
        let mut rings = Objects::persistent();
        let ctx = rings.alloc(g16::object::Request {
            size: g16::fw::graph::sched_ctx::SIZE,
            class: Class::FwCoherent,
            placement: g16::object::Placement::Anywhere,
            offset: 0,
            client: None,
            lower: None,
            cpu: true,
        }).unwrap();
        let c = ComputeGraph::new(&mut o, &mut rings, ctx.clone()).unwrap();
        let c1 = ComputeGraph::new(&mut o, &mut rings, ctx.clone()).unwrap();
        let r = RenderGraph::new(&mut o, &mut rings, ctx).unwrap();
        c.init(FwAbi, true).unwrap();
        c1.init(FwAbi, false).unwrap();
        r.init(FwAbi).unwrap();
        assert_eq!(c.sched_ctx.va, c1.sched_ctx.va);
        assert_ne!(c.qinfo.va, c1.qinfo.va);
        assert_ne!(c.fw_stamp.va, c1.fw_stamp.va);
        assert_eq!(c1.qinfo.class, Class::FwCached);
        assert_eq!(c1.qstate.class, Class::Fw);
        assert_eq!(c1.ring.class, Class::FwCoherent);
        assert_eq!(c1.fw_stamp.class, Class::FwCoherent);
        assert_eq!(c.qinfo.class, Class::FwCached);
        assert_eq!(c.qscratch.class, Class::FwCached);
        assert_eq!(c.job_list.class, Class::FwCached);
        assert_eq!(c.sched_ctx.class, Class::FwCoherent);
        assert_eq!(c.qstate.class, Class::Fw);
        assert_eq!(c.notifier.class, Class::FwCached);
        assert_eq!(c.threshold.class, Class::Fw);
        assert_eq!(c.ring.class, Class::FwCoherent);
        assert_eq!(c.user_stamp.class, Class::Shared);
        assert_eq!(c.fw_stamp.class, Class::FwCoherent);
        for stage in 0..2 {
            assert_eq!(r.qinfo[stage].class, Class::FwCached);
            assert_eq!(r.qscratch[stage].class, Class::FwCached);
            assert_eq!(r.job_list[stage].class, Class::FwCached);
            assert_eq!(r.qstate[stage].class, Class::Fw);
            assert_eq!(r.ring[stage].class, Class::FwCoherent);
            assert_eq!(r.user_stamp[stage].class, Class::Shared);
            assert_eq!(
                r.fw_stamp[stage].class,
                if stage == 0 { Class::Shared } else { Class::FwCoherent }
            );
        }
        assert_eq!(r.sched_ctx.class, Class::FwCoherent);
        assert_eq!(r.notifier.class, Class::Fw);
        assert_eq!(r.fs_notifier.class, Class::FwCached);
        assert_eq!(r.threshold.class, Class::Fw);
        assert_eq!(r.legacy_empty.class, Class::Shared);
        assert_eq!(r.registration_barrier.class, Class::Fw);
    }

    #[test]fn pb_heap_growth_rotates_to_expanded_epoch_and_falls_back_under_quarantine(){
        use g16::fw::buffer;
        use g16::hw::client;
        use g16::pools::{PbEpoch, Pools, alloc_pb_heap_chunk};

        // Demand-grown PB heap chunks map contiguously right after the 64 MiB base heap
        // inside PB_HEAP_SIZE (256 MiB) and reject out-of-range or zero-sized chunks.
        let mut o = Objects::new();
        let tier0 = alloc_pb_heap_chunk(&mut o, 512, 512).unwrap();
        let tier1 = alloc_pb_heap_chunk(&mut o, 1024, 1024).unwrap();
        assert_eq!(tier0.gva, Some(client::pb_heap(0) + 512 * buffer::BLOCK_BYTES));
        assert_eq!(tier0.size, 512 * buffer::BLOCK_BYTES as usize);
        assert_eq!(tier1.gva, Some(client::pb_heap(0) + 1024 * buffer::BLOCK_BYTES));
        assert_eq!(tier1.size, 1024 * buffer::BLOCK_BYTES as usize);
        assert!(alloc_pb_heap_chunk(&mut o, 512, 0).is_err());
        assert!(alloc_pb_heap_chunk(&mut o, 1024, 1025).is_err());

        // Start VM1 with a 512-block (64 MiB) warm epoch on slot 0.
        let factory = g16::object::Factory;
        let budget = g16::budget::Budget::new().unwrap();
        let vm1 = vm(1);
        let mut p = g16::pools::Pools::new(&driver::AsahiDrmDevice(device::Device));
        let e512 = PbEpoch::new(&factory, &vm1, g16::budget::Budget::reserve(&budget, 1).unwrap().take().unwrap()).unwrap();
        e512.prepare(0, client::pb_heap(0), 512).unwrap();
        assert_eq!(e512.heap_blocks(), 512);
        e512.expose();
        let b0 = p.bind(0, false);
        let sq=p.publish_flight(0);
        p.retire_flight(0, sq, &e512, b0, true).unwrap();

        // At 512 blocks VM1 pipelines cleanly on slot 0.
        assert!(p.can_pipeline_within_blocks(&vm1, 2, 512));
        assert_eq!(p.pick_slot_within_blocks(&vm1, true, 2, 512), Some(0));

        // Once VM1 expands its PB heap to 1024 blocks (128 MiB), slot 0's 512-block epoch
        // refuses pipelining so the engine drains once and rotates onto displaced slot 1.
        assert!(!p.can_pipeline_within_blocks(&vm1, 2, 1024));
        assert_eq!(p.pick_slot_within_blocks(&vm1, true, 2, 1024), None);
        assert_eq!(p.pick_slot_within_blocks(&vm1, false, 2, 1024), Some(1));
        assert!(p.reusable_for_within(0, &vm1, 2, 1024).is_none());

        let e1024 = PbEpoch::new(&factory, &vm1, g16::budget::Budget::reserve(&budget, 1).unwrap().take().unwrap()).unwrap();
        e1024.prepare(1, client::pb_heap(0), 1024).unwrap();
        assert_eq!(e1024.heap_blocks(), 1024);
        e1024.expose();
        let b1 = p.bind(1, false);
        let sq=p.publish_flight(1);
        p.retire_flight(1, sq, &e1024, b1, true).unwrap();

        // Slot 1 now pipelines at 1024 blocks; expanding to 2048 rotates cleanly back to displaced slot 0.
        assert!(p.can_pipeline_within_blocks(&vm1, 2, 1024));
        assert_eq!(p.pick_slot_within_blocks(&vm1, true, 2, 1024), Some(1));
        assert!(!p.can_pipeline_within_blocks(&vm1, 2, 2048));
        assert_eq!(p.pick_slot_within_blocks(&vm1, false, 2, 2048), Some(0));

        // Quarantine edge case: if slot 0 is quarantined so no displaced slot remains in 0..2,
        // VM1 safely falls back to reusing its warm 1024-block slot 1 instead of deadlocking.
        p.quarantine_flight(0, None);
        assert!(p.can_pipeline_within_blocks(&vm1, 2, 2048));
        assert_eq!(p.pick_slot_within_blocks(&vm1, true, 2, 2048), Some(1));
        assert!(p.reusable_for_within(1, &vm1, 2, 2048).is_some());
    }

    #[test]fn vm_affine_compute_claiming_keeps_four_interleaved_vms_warm(){
        let mut o = Objects::new();
        let mut s = Slots::new().unwrap();
        let mut units = KVec::new();
        for k in 0..g16::hw::sizes::COMPUTE_UNITS as u64 {
            units.push(g16::slots::ComputeSlot::new(&mut o, &g16::object::Factory, k, &crate::g16::object::test_unit_cmds(k)).unwrap(), 0).unwrap();
        }
        let prep = g16::resources::ComputeArena { compute: units, render: None, hw_slots: None, shared_uma: None };
        let vms = [vm(1), vm(2), vm(3), vm(4)];
        // Round 0 warms one unit per VM (4 units out of 24); VM2's retirement displaces VM1's
        // unit immediately so from round 1 onward every sequential interleaved claim is warm.
        for v in &vms {
            let mut c = Claims::new();
            let k = s.claim_compute_for(&prep, &mut c, Some(v.id)).unwrap().unwrap();
            assert!(s.compute_needs_full_work(k));
            s.hold_vm(&c, v).unwrap();
            s.publish(&mut c).unwrap();
            s.note_published(&c);
            s.retire(&mut c).unwrap();
        }
        assert_eq!(s.stats.cross_vm_retargets[0], 0);
        for _round in 0..4 {
            for v in &vms {
                let mut c = Claims::new();
                let k = s.claim_compute_for(&prep, &mut c, Some(v.id)).unwrap().unwrap();
                assert!(!s.compute_needs_full_work(k));
                s.hold_vm(&c, v).unwrap();
                s.publish(&mut c).unwrap();
                s.note_published(&c);
                s.retire(&mut c).unwrap();
            }
        }
        assert_eq!(s.stats.cross_vm_retargets[0], 0);
        // Pipelined depth-2 per VM across 4 concurrent VMs warms one additional unit per VM
        // from the unowned pool and then reuses warm VM-owned units with zero cross-VM scrubs.
        let mut live: Vec<Claims> = Vec::new();
        for (idx, v) in vms.iter().enumerate() {
            let mut c = Claims::new();
            let k = s.claim_compute_for(&prep, &mut c, Some(v.id)).unwrap().unwrap();
            if idx < 3 {
                assert!(!s.compute_needs_full_work(k));
            }
            s.hold_vm(&c, v).unwrap();
            s.publish(&mut c).unwrap();
            s.note_published(&c);
            live.push(c);
        }
        for _round in 0..4 {
            for (idx, v) in vms.iter().enumerate() {
                let mut c = Claims::new();
                let k = s.claim_compute_for(&prep, &mut c, Some(v.id)).unwrap().unwrap();
                if _round > 0 {
                    assert!(!s.compute_needs_full_work(k));
                }
                s.hold_vm(&c, v).unwrap();
                s.publish(&mut c).unwrap();
                s.note_published(&c);
                let mut old = std::mem::replace(&mut live[idx], c);
                s.retire(&mut old).unwrap();
            }
        }
        for mut c in live {
            s.retire(&mut c).unwrap();
        }
        assert_eq!(s.stats.cross_vm_retargets[0], 0);
    }

    #[test]fn warm_pb_pool_keeps_sixteen_concurrent_vms_warm_and_handles_overflow(){
        let warm = g16::hw::sizes::WARM_PB_SLOTS;
        assert_eq!(warm, 16);
        let factory = g16::object::Factory;
        let budget = g16::budget::Budget::new().unwrap();
        let mk_epoch = |owner: &sync::Arc<g16::vm::VmState>, slot: usize| {
            let e = g16::pools::PbEpoch::new(
                &factory,
                owner,
                g16::budget::Budget::reserve(&budget, 1).unwrap().take().unwrap(),
            ).unwrap();
            e.prepare(slot, g16::hw::client::pb_heap(0), 512).unwrap();
            e.check_assignment(slot).unwrap();
            e.expose();
            e
        };
        let mut p = g16::pools::Pools::new(&driver::AsahiDrmDevice(device::Device));
        let vms: Vec<_> = (0..20usize).map(|i| vm(100 + i as u64)).collect();
        let mask_for = |i: usize| -> (u32, usize) {
            let home = i % warm;
            let alt = (home + 1) % warm;
            ((1u32 << home) | (1u32 << alt), home)
        };
        // Prime 16 VMs arriving in scrambled (reverse) order: each claims its own home slot!
        let mut epochs = Vec::new();
        for i in (0..warm).rev() {
            let (mask, home) = mask_for(i);
            let slot = p.pick_slot_in_mask_blocks_mode(&vms[i], false, mask, home, 512, false).unwrap();
            assert_eq!(slot, home, "VM {i} must claim its home slot {home} despite reverse arrival");
            let e = mk_epoch(&vms[i], slot);
            let b = p.bind(slot, false);
            let sq=p.publish_flight(slot);
            p.retire_flight(slot, sq, &e, b, true).unwrap();
            epochs.push((i, e));
        }
        // All 16 VMs now pipeline concurrently (behind=true) on 16 disjoint warm slots with 0 InitBM.
        let mut binds = Vec::new();
        for &(i, ref _e) in &epochs {
            let (mask, home) = mask_for(i);
            assert!(p.can_pipeline_in_mask_blocks_mode(&vms[i], mask, home, 512, false));
            let slot = p.pick_slot_in_mask_blocks_mode(&vms[i], true, mask, home, 512, false).unwrap();
            assert_eq!(slot, home);
            assert!(p.reusable_for_mask_mode(slot, &vms[i], mask, 512, false).is_some());
            let b = p.bind(slot, true);
            let sq = p.publish_flight(slot);
            binds.push((i, slot, b, sq));
        }
        for (idx, (i, slot, b, sq)) in binds.into_iter().enumerate() {
            assert_eq!(p.slot_inflight(slot), 1);
            p.retire_flight(slot, sq, &epochs[idx].1, b, true).unwrap();
            assert_eq!(p.slot_inflight(slot), 0);
            let _ = i;
        }
        // Overflow d=20: VMs 16..20 share warm slots [0..4] cleanly on drained displaced rotation.
        for i in warm..20 {
            let (mask, home) = mask_for(i);
            assert!(!p.can_pipeline_in_mask_blocks_mode(&vms[i], mask, home, 512, false));
            let slot = p.pick_slot_in_mask_blocks_mode(&vms[i], false, mask, home, 512, false).unwrap();
            assert_ne!(mask & (1u32 << slot), 0);
            let e = mk_epoch(&vms[i], slot);
            let b = p.bind(slot, false);
            let sq=p.publish_flight(slot);
            p.retire_flight(slot, sq, &e, b, true).unwrap();
        }
    }

    #[test]fn vm_affine_render_pass_claiming_keeps_sixteen_vms_warm_and_scales_tier1(){
        use g16::resources::{BASE_RENDER_SLOTS, EXT_RENDER_TIERS, target_render_slots_for};
        // Steady 60 Hz depth-1 VM stays at BASE_RENDER_SLOTS even when 16 render VMs are active.
        let (mut last, mut burst) = (0u64, 0u32);
        let (eff, single) = target_render_slots_for(&mut last, &mut burst, 10_000_000, 1, 0, 0, BASE_RENDER_SLOTS, BASE_RENDER_SLOTS, 16);
        assert_eq!((eff, single), (BASE_RENDER_SLOTS, BASE_RENDER_SLOTS));
        // Bursting VM with 4 active render VMs stays at Tier 0 (8 slots).
        for step in 1..=3u64 {
            let (e, s) = target_render_slots_for(&mut last, &mut burst, 10_000_000 + step * 500_000, 1, 0, 0, BASE_RENDER_SLOTS, BASE_RENDER_SLOTS, 4);
            if step < 3 {
                assert_eq!((e, s), (BASE_RENDER_SLOTS, BASE_RENDER_SLOTS));
            } else {
                assert_eq!((e, s), (EXT_RENDER_TIERS[0].1, EXT_RENDER_TIERS[0].1));
            }
        }
        // Once active_render_vms reaches 8 or 16, a bursting VM expands effective target to Tier 1
        // (18 slots) while keeping single_vm_target at Tier 0 (8) so PB_HEAP_EXT_TIERS[1] stays off.
        let (eff8, single8) = target_render_slots_for(&mut last, &mut burst, 12_000_000, 1, 0, 0, EXT_RENDER_TIERS[0].1, EXT_RENDER_TIERS[0].1, 8);
        assert_eq!((eff8, single8), (EXT_RENDER_TIERS[1].1, EXT_RENDER_TIERS[0].1));
        let (eff16, single16) = target_render_slots_for(&mut last, &mut burst, 12_500_000, 1, 0, 0, eff8, single8, 16);
        assert_eq!((eff16, single16), (EXT_RENDER_TIERS[1].1, EXT_RENDER_TIERS[0].1));
        // Heavy single-VM multi-pass (8 passes) still advances single_vm_target to Tier 1.
        let (eff_heavy, single_heavy) = target_render_slots_for(&mut last, &mut burst, 13_000_000, 8, 0, 0, eff16, single16, 16);
        assert_eq!((eff_heavy, single_heavy), (EXT_RENDER_TIERS[1].1, EXT_RENDER_TIERS[1].1));

        // 16 concurrent VMs across 18 pass slots stay on 16 disjoint warm pass slots with 0 cross-VM retargets.
        let mut o = Objects::new();
        let mut s = Slots::new().unwrap();
        let mut passes = KVec::new();
        for k in 0..EXT_RENDER_TIERS[1].1 {
            passes.push(g16::slots::PassSlot::new(&mut o, k as u64, 1, &crate::g16::object::test_cmds((k as u64) as u64), 0).unwrap(), 0).unwrap();
        }
        let render = sync::Arc::new(render_arena(passes), 0).unwrap();
        let prep = g16::resources::ComputeArena {
            compute: KVec::new(),
            render: Some(render),
            hw_slots: None,
            shared_uma: None,
        };
        let geo = g16::encode::Geometry { tpc_bytes: 0x1000, tilemap_bytes: 0x2000 };
        let vms: Vec<_> = (0..16u64).map(|i| vm(200 + i)).collect();
        let mut vm_slots = [usize::MAX; 16];
        for (i, v) in vms.iter().enumerate() {
            let k = s.pick_pass_in_for(&prep, &geo, 0, Some(v.id)).unwrap();
            s.claim_pass_in(&prep, k, Some(v.id), geo.tilemap_bytes).unwrap();
            assert!(s.render_needs_full_work(k));
            let mut c = Claims::new();
            c.pass[0] = k as u32; c.pass_count = 1; c.pass_mask = 1u64 << k;
            s.hold_render_pass(k, v, &prep).unwrap();
            s.publish(&mut c).unwrap();
            s.retire(&mut c).unwrap();
            vm_slots[i] = k;
        }
        assert_eq!(s.stats.cross_vm_retargets[1], 0);
        // Subsequent interleaved rounds across all 16 VMs hit their own warm pass slots every time!
        for _round in 0..4 {
            for (i, v) in vms.iter().enumerate() {
                let k = s.pick_pass_in_for(&prep, &geo, 0, Some(v.id)).unwrap();
                assert_eq!(k, vm_slots[i], "VM {i} must stay on its warm pass slot");
                s.claim_pass_in(&prep, k, Some(v.id), geo.tilemap_bytes).unwrap();
                assert!(!s.render_needs_full_work(k));
                let mut c = Claims::new();
                c.pass[0] = k as u32; c.pass_count = 1; c.pass_mask = 1u64 << k;
                s.hold_render_pass(k, v, &prep).unwrap();
                s.publish(&mut c).unwrap();
                s.retire(&mut c).unwrap();
            }
        }
        assert_eq!(s.stats.cross_vm_retargets[1], 0);
    }

    #[test]fn optional_ext_headroom_keeps_16_render_procs_within_8gb_budget(){
        use g16::resources::{
            BASE_RENDER_SLOTS, EXT_RENDER_TIERS, PB_HEAP_EXT_TIERS,
            OPTIONAL_EXT_FW_VA_RESERVE, optional_ext_mem_reserve, optional_ext_admitted,
            pb_heap_ext_eligible, render_ext_tier_bytes, pb_heap_ext_tier_bytes,
            target_render_slots_for,
        };
        const MIB: u64 = 1024 * 1024;
        // J615 8 GB RAM parameters: 7465 MiB RAM -> 67% device (5001 MiB), 50% client (3732 MiB),
        // 4088 MiB private FW_ALLOC window.
        let dev_limit = 7465 * MIB * 67 / 100;
        let client_limit = 7465 * MIB / 2;
        let fw_va_total = 4088 * MIB;
        let base_render_arena = 177 * MIB;
        let user_bos_per_proc = 20 * MIB;

        // Test both simultaneous arrival (batch=16) and worst-case staggered arrival (8+8).
        for first_batch in [16usize, 8] {
            let mut dev_used = 378 * MIB; // compositor + kernel resident
            let mut fw_va_used = 220 * MIB; // session + compositor private arenas
            let mut active_vms: u32 = 1; // compositor
            let mut client_used = [0u64; 16];
            let mut slots = [BASE_RENDER_SLOTS; 16];
            let mut single_slots = [BASE_RENDER_SLOTS; 16];
            let mut pb_ext = [[false; PB_HEAP_EXT_TIERS.len()]; 16];
            let mut last_ns = [0u64; 16];
            let mut burst = [0u32; 16];

            let mut step_burst = |range: std::ops::Range<usize>,
                                  dev_used: &mut u64,
                                  fw_va_used: &mut u64,
                                  active_vms: &mut u32| {
                // Mandatory base RenderArena + Mesa user BOs for newly arriving processes.
                for i in range.clone() {
                    let mandatory = base_render_arena + user_bos_per_proc;
                    assert!(
                        *dev_used + mandatory <= dev_limit,
                        "batch={first_batch} VM {i} mandatory alloc hit ENOMEM: used={} MiB + {} MiB > {} MiB",
                        *dev_used / MIB, mandatory / MIB, dev_limit / MIB
                    );
                    assert!(
                        *fw_va_used + base_render_arena <= fw_va_total,
                        "batch={first_batch} VM {i} mandatory alloc exhausted FW_ALLOC"
                    );
                    *dev_used += mandatory;
                    client_used[i] += mandatory;
                    *fw_va_used += base_render_arena;
                    *active_vms += 1;
                }
                // Run 5 back-to-back single-pass light renders (< 2 ms gap) per live VM.
                for frame in 1..=5u64 {
                    for i in 0..range.end {
                        let now = 10_000_000 + frame * 500_000;
                        let (target, single) = target_render_slots_for(
                            &mut last_ns[i], &mut burst[i], now, 1, 0, 0,
                            slots[i], single_slots[i], *active_vms,
                        );
                        single_slots[i] = single_slots[i].max(single);
                        for (idx, &(start, end)) in EXT_RENDER_TIERS.iter().enumerate() {
                            if start >= target { break; }
                            if slots[i] <= start {
                                let (mem_b, va_b) = render_ext_tier_bytes(end - start);
                                let hr = crate::memacct::Headroom {
                                    device: Some((dev_limit.saturating_sub(*dev_used), dev_limit)),
                                    client: Some((client_limit.saturating_sub(client_used[i]), client_limit)),
                                };
                                if !optional_ext_admitted(hr, fw_va_total.saturating_sub(*fw_va_used), mem_b, va_b) {
                                    break;
                                }
                                *dev_used += mem_b;
                                client_used[i] += mem_b;
                                *fw_va_used += va_b;
                                slots[i] = end;
                            }
                            let _ = idx;
                        }
                        for (idx, &(start, end)) in PB_HEAP_EXT_TIERS.iter().enumerate() {
                            if !pb_heap_ext_eligible(single_slots[i], idx, *active_vms, false)
                                || slots[i] < EXT_RENDER_TIERS[idx].1
                            {
                                break;
                            }
                            if !pb_ext[i][idx] {
                                let (mem_b, va_b) = pb_heap_ext_tier_bytes(end - start);
                                let hr = crate::memacct::Headroom {
                                    device: Some((dev_limit.saturating_sub(*dev_used), dev_limit)),
                                    client: Some((client_limit.saturating_sub(client_used[i]), client_limit)),
                                };
                                if !optional_ext_admitted(hr, fw_va_total.saturating_sub(*fw_va_used), mem_b, va_b) {
                                    break;
                                }
                                *dev_used += mem_b;
                                client_used[i] += mem_b;
                                *fw_va_used += va_b;
                                pb_ext[i][idx] = true;
                            }
                        }
                    }
                }
            };

            step_burst(0..first_batch, &mut dev_used, &mut fw_va_used, &mut active_vms);
            if first_batch < 16 {
                step_burst(first_batch..16, &mut dev_used, &mut fw_va_used, &mut active_vms);
            }
            assert!(dev_used <= dev_limit, "total used {} MiB exceeded device limit", dev_used / MIB);
            assert!(
                fw_va_total - fw_va_used >= OPTIONAL_EXT_FW_VA_RESERVE,
                "FW_ALLOC headroom {} MiB dropped below 512 MiB reserve",
                (fw_va_total - fw_va_used) / MIB
            );
            // Under simultaneous 16-VM single-pass load, zero PB heap extensions are allocated
            // and the full 25% device memory reserve remains free for user GEM_CREATE.
            if first_batch == 16 {
                assert!(pb_ext.iter().all(|p| !p[0] && !p[1]));
                assert!(dev_limit - dev_used >= optional_ext_mem_reserve(dev_limit));
            }
        }
    }

    #[test]fn optional_ext_allows_single_heavy_vm_and_quarantine_escape(){
        use g16::resources::{
            BASE_RENDER_SLOTS, EXT_RENDER_TIERS, PB_HEAP_EXT_TIERS,
            optional_ext_admitted, pb_heap_ext_eligible, render_ext_tier_bytes,
            pb_heap_ext_tier_bytes, quarantine_required_render_slots,
        };
        const MIB: u64 = 1024 * 1024;
        let dev_limit = 7465 * MIB * 67 / 100;
        let client_limit = 7465 * MIB / 2;
        let fw_va_total = 4088 * MIB;

        // Single heavy 3D game on 8 GB (with 1.5 GiB textures + compositor) gets all 4 render
        // extension tiers (48 slots) and both PB heap extension tiers (256 MiB).
        let mut dev_used = 378 * MIB + 177 * MIB + 1536 * MIB;
        let mut client_used = 177 * MIB + 1536 * MIB;
        let mut fw_va_used = 220 * MIB + 177 * MIB;
        for &(start, end) in &EXT_RENDER_TIERS {
            let (mem_b, va_b) = render_ext_tier_bytes(end - start);
            let hr = crate::memacct::Headroom {
                device: Some((dev_limit - dev_used, dev_limit)),
                client: Some((client_limit - client_used, client_limit)),
            };
            assert!(optional_ext_admitted(hr, fw_va_total - fw_va_used, mem_b, va_b));
            dev_used += mem_b;
            client_used += mem_b;
            fw_va_used += va_b;
        }
        for (idx, &(start, end)) in PB_HEAP_EXT_TIERS.iter().enumerate() {
            assert!(pb_heap_ext_eligible(EXT_RENDER_TIERS[idx].1, idx, 2, true));
            let (mem_b, va_b) = pb_heap_ext_tier_bytes(end - start);
            let hr = crate::memacct::Headroom {
                device: Some((dev_limit - dev_used, dev_limit)),
                client: Some((client_limit - client_used, client_limit)),
            };
            assert!(optional_ext_admitted(hr, fw_va_total - fw_va_used, mem_b, va_b));
            dev_used += mem_b;
            client_used += mem_b;
            fw_va_used += va_b;
        }
        // Single-pass TVB benchmark at low concurrency (2 VMs) remains eligible for PB Tier 0.
        assert!(pb_heap_ext_eligible(EXT_RENDER_TIERS[0].1, 0, 2, false));
        // Multi-VM (8+ VMs) single-pass light render is NOT eligible, while multi-pass IS eligible.
        assert!(!pb_heap_ext_eligible(EXT_RENDER_TIERS[0].1, 0, 8, false));
        assert!(pb_heap_ext_eligible(EXT_RENDER_TIERS[0].1, 0, 8, true));
        // Tight FW_ALLOC refuses optional tiers while preserving the 512 MiB reserve.
        let (t0_mem, t0_va) = render_ext_tier_bytes(EXT_RENDER_TIERS[0].1 - EXT_RENDER_TIERS[0].0);
        assert!(!optional_ext_admitted(crate::memacct::Headroom::default(), 520 * MIB, t0_mem, t0_va));
        assert!(optional_ext_admitted(crate::memacct::Headroom::default(), 600 * MIB, t0_mem, t0_va));
        // Tight memory refuses optional tiers, while quarantine escape mandates Tier 0 (start < 8).
        let tight = crate::memacct::Headroom {
            device: Some((100 * MIB, dev_limit)),
            client: Some((100 * MIB, client_limit)),
        };
        assert!(!optional_ext_admitted(tight, fw_va_total, t0_mem, t0_va));
        let q_min = quarantine_required_render_slots(0b11);
        assert_eq!(q_min, EXT_RENDER_TIERS[0].1);
        assert!(EXT_RENDER_TIERS[0].0 < q_min);
        assert!(!(EXT_RENDER_TIERS[1].0 < q_min));
    }

    #[test]fn unrelated_high_slot_quarantine_respects_optional_ext_reserve(){
        use g16::resources::{
            BASE_RENDER_SLOTS, EXT_RENDER_TIERS, optional_ext_admitted,
            quarantine_required_render_slots, render_ext_tier_bytes, target_render_slots_for,
        };
        const MIB: u64 = 1024 * 1024;
        let low = |n: usize| u64::MAX >> (64 - n);

        // Exact replay of an unrelated high slot quarantined (slot 47) with 1 active pass,
        // 1 incoming pass, and 180 MiB remaining private FW_ALLOC VA (below the 512 MiB reserve).
        // target_render_slots_for picks Tier 0 (8 slots) with or without that quarantine, and
        // Tier 0 must NOT bypass the reserve because both base slots (0..2) remain healthy.
        let mut last_ns = 0u64;
        let mut burst = 0u32;
        let (target_clean, _) = target_render_slots_for(
            &mut last_ns, &mut burst, 1_000_000, 1, 1, 0, BASE_RENDER_SLOTS, BASE_RENDER_SLOTS, 1,
        );
        last_ns = 0;
        burst = 0;
        let (target_high_q, _) = target_render_slots_for(
            &mut last_ns, &mut burst, 1_000_000, 1, 1, 1u64 << 47, BASE_RENDER_SLOTS, BASE_RENDER_SLOTS, 1,
        );
        assert_eq!(target_clean, EXT_RENDER_TIERS[0].1);
        assert_eq!(target_high_q, EXT_RENDER_TIERS[0].1);

        let (t0_start, t0_end) = EXT_RENDER_TIERS[0];
        let (t0_mem, t0_va) = render_ext_tier_bytes(t0_end - t0_start);
        assert_eq!(t0_va, 23_003_136);
        let free_va = 180 * MIB;
        let reserve_check = optional_ext_admitted(crate::memacct::Headroom::default(), free_va, t0_mem, t0_va);
        assert!(!reserve_check);

        let q_min_high = quarantine_required_render_slots(1u64 << 47);
        assert_eq!(q_min_high, BASE_RENDER_SLOTS);
        let required_for_quarantine = t0_start < q_min_high;
        assert!(!required_for_quarantine);
        assert!(!(required_for_quarantine || reserve_check));

        // Quarantining slots strictly above the healthy base range (0..2) also never exempts
        // optional growth.
        assert_eq!(quarantine_required_render_slots(1u64 << 2), BASE_RENDER_SLOTS);
        assert_eq!(quarantine_required_render_slots(low(8) & !low(BASE_RENDER_SLOTS)), BASE_RENDER_SLOTS);

        // Genuine low-slot quarantines that drop healthy slots below BASE_RENDER_SLOTS still
        // exempt only the minimum contiguous tiers needed to restore two healthy slots.
        assert_eq!(quarantine_required_render_slots(1u64 << 0), EXT_RENDER_TIERS[0].1);
        assert_eq!(quarantine_required_render_slots(1u64 << 1), EXT_RENDER_TIERS[0].1);
        assert_eq!(quarantine_required_render_slots(low(BASE_RENDER_SLOTS)), EXT_RENDER_TIERS[0].1);
        assert_eq!(quarantine_required_render_slots(low(6)), EXT_RENDER_TIERS[0].1);
        // Only slot 0 (or only slot 7) healthy in 0..8 -> must also exempt Tier 1 (8..18).
        assert_eq!(quarantine_required_render_slots(low(8) & !1u64), EXT_RENDER_TIERS[1].1);
        assert_eq!(quarantine_required_render_slots(low(7)), EXT_RENDER_TIERS[1].1);
        assert_eq!(quarantine_required_render_slots(low(8)), EXT_RENDER_TIERS[1].1);
        assert!(EXT_RENDER_TIERS[0].0 < quarantine_required_render_slots(low(8)));
        assert!(EXT_RENDER_TIERS[1].0 < quarantine_required_render_slots(low(8)));
        assert!(!(EXT_RENDER_TIERS[2].0 < quarantine_required_render_slots(low(8))));
        // All 48 slots quarantined: no tier adds a healthy slot, so no tier is exempted.
        assert_eq!(
            quarantine_required_render_slots(low(g16::hw::sizes::RENDER_SLOTS)),
            BASE_RENDER_SLOTS,
        );
    }

    #[test]fn pb_epoch_prepare_seeds_active_prefix_and_clears_shrink_tail(){
        use g16::fw::buffer;
        let factory = g16::object::Factory;
        let budget = g16::budget::Budget::new().unwrap();
        let v = vm(300);
        g16::object::ALL_OBJECTS.with(|a| a.borrow_mut().clear());
        let e = g16::pools::PbEpoch::new(
            &factory,
            &v,
            g16::budget::Budget::reserve(&budget, 1).unwrap().take().unwrap(),
        ).unwrap();
        let page_obj = e.records_lease().pages.clone();
        let block_obj = e.records_lease().blocks.clone();
        let heap = g16::hw::client::pb_heap(0);
        // First prepare for 512 blocks writes ONLY 512*4*4 = 8192 page bytes and 512*8 = 4096 block bytes.
        e.prepare(0, heap, 512).unwrap();
        assert_eq!(page_obj.write_bytes.load(std::sync::atomic::Ordering::Relaxed), 512 * 4 * 4);
        assert_eq!(block_obj.write_bytes.load(std::sync::atomic::Ordering::Relaxed), 512 * 8);
        assert_eq!(page_obj.r32(512 * 4 * 4).unwrap(), 0);
        assert_eq!(block_obj.r32(512 * 8).unwrap(), 0);
        // Grow unpublished epoch to 1024 blocks, then shrink retry back to 512 blocks:
        // tail [512..1024] must be zeroed cleanly.
        e.prepare(1, heap, 1024).unwrap();
        assert_ne!(page_obj.r32(512 * 4 * 4).unwrap(), 0);
        assert_ne!(block_obj.r32(512 * 8).unwrap(), 0);
        e.prepare(2, heap, 512).unwrap();
        assert_eq!(page_obj.r32(512 * 4 * 4).unwrap(), 0);
        assert_eq!(block_obj.r32(512 * 8).unwrap(), 0);
        assert_eq!(page_obj.r32(1023 * 4 * 4).unwrap(), 0);
        assert_eq!(block_obj.r32(1023 * 8).unwrap(), 0);
    }

    #[test]fn closed_vms_reclaim_displaced_pb_render_and_compute_slots(){
        use g16::hw::sizes::{COMPUTE_UNITS, WARM_PB_SLOTS};
        use g16::resources::{COMPUTE_OWNER_ARENA, ComputeArena, PbOwnerArena};
        use g16::slots::{ComputeSlot, PassSlot};

        let factory = g16::object::Factory;
        let budget = g16::budget::Budget::new().unwrap();
        let mut p = g16::pools::Pools::new(&driver::AsahiDrmDevice(device::Device));
        let mut s = Slots::new().unwrap();
        let mut o = Objects::new();

        let mut compute_slots = KVec::new();
        for k in 0..COMPUTE_UNITS {
            compute_slots.push(ComputeSlot::new(&mut o, &g16::object::Factory, k as u64, &crate::g16::object::test_unit_cmds(k as u64)).unwrap(), 0).unwrap();
        }
        let mut passes = KVec::new();
        for k in 0..18 {
            passes.push(PassSlot::new(&mut o, k as u64, 1, &crate::g16::object::test_cmds((k as u64) as u64), 0).unwrap(), 0).unwrap();
        }
        let shared_prep_compute = ComputeArena { compute: compute_slots, render: None, hw_slots: None, shared_uma: None };
        let geo = g16::encode::Geometry { tpc_bytes: 0x1000, tilemap_bytes: 0x2000 };

        let mut vms = Vec::new();
        let mut epochs = Vec::new();
        let mut pb_arenas = Vec::new();
        let mut pass_arenas = Vec::new();
        let mut comp_arenas = Vec::new();

        // Bind and retire 16 concurrent VMs across 16 PB slots, 16 render passes, and 16 compute units.
        for i in 0..WARM_PB_SLOTS {
            let v = vm(400 + i as u64);
            let pb_arena = sync::Arc::new(render_arena(KVec::new()), 0).unwrap();
            let mut r_passes = KVec::new();
            for k in 0..18 {
                r_passes.push(PassSlot::new(&mut o, k as u64, 1, &crate::g16::object::test_cmds((k as u64) as u64), 0).unwrap(), 0).unwrap();
            }
            let r_arena = sync::Arc::new(render_arena(r_passes), 0).unwrap();
            let r_prep = ComputeArena { compute: KVec::new(), render: Some(r_arena.clone()), hw_slots: None, shared_uma: None };
            let c_arena = sync::Arc::new(
                ComputeArena { compute: KVec::new(), render: None, hw_slots: None, shared_uma: None }, 0,
            ).unwrap();

            // 1) PB warm slot i
            let mask = (1u32 << i) | (1u32 << ((i + 1) % WARM_PB_SLOTS));
            let pb_slot = p
                .pick_slot_in_mask_blocks_mode(&v, false, mask, i, 512, false)
                .unwrap();
            assert_eq!(pb_slot, i);
            let e = g16::pools::PbEpoch::new(
                &factory,
                &v,
                g16::budget::Budget::reserve(&budget, 1).unwrap().take().unwrap(),
            ).unwrap();
            e.prepare(pb_slot, g16::hw::client::pb_heap(0), 512).unwrap();
            e.expose();
            let b = p.bind(pb_slot, false);
            p.hold_alloc(pb_slot, &v, Some(PbOwnerArena::Base(pb_arena.clone())), None).unwrap();
            let sq=p.publish_flight(pb_slot);
            p.retire_flight(pb_slot, sq, &e, b, true).unwrap();

            // 2) Render pass slot i
            let pk = s.pick_pass_in_for(&r_prep, &geo, 0, Some(v.id)).unwrap();
            s.claim_pass_in(&r_prep, pk, Some(v.id), geo.tilemap_bytes).unwrap();
            let mut rc = Claims::new();
            rc.pass[0] = pk as u32;
            rc.pass_count = 1;
            rc.pass_mask = 1u64 << pk;
            s.hold_render_pass(pk, &v, &r_prep).unwrap();
            s.publish(&mut rc).unwrap();
            s.retire(&mut rc).unwrap();

            // 3) Compute unit i
            let mut cc = Claims::new();
            let ck = s
                .claim_compute_for(&shared_prep_compute, &mut cc, Some(v.id))
                .unwrap()
                .unwrap();
            COMPUTE_OWNER_ARENA.with(|a| *a.borrow_mut() = Some(c_arena.clone()));
            s.hold_compute_slot(ck, &v, &shared_prep_compute).unwrap();
            COMPUTE_OWNER_ARENA.with(|a| *a.borrow_mut() = None);
            s.publish(&mut cc).unwrap();
            s.retire(&mut cc).unwrap();

            vms.push(v);
            epochs.push(e);
            pb_arenas.push(pb_arena);
            pass_arenas.push(r_arena);
            comp_arenas.push(c_arena);
        }

        // Live VMs stay pinned and reusable across reclaim_closed().
        assert!(!p.reclaim_closed());
        assert!(!s.reclaim_closed());
        for i in 0..WARM_PB_SLOTS {
            assert!(sync::Arc::strong_count(&pb_arenas[i]) > 1);
            assert!(sync::Arc::strong_count(&pass_arenas[i]) > 1);
            assert!(sync::Arc::strong_count(&comp_arenas[i]) > 1);
            assert!(p.reusable(i, &vms[i]).is_some());
        }

        // Close all 16 VMs: displaced slots 0..15 reclaim immediately; undisplaced slot 15 stays.
        for v in &vms {
            v.vm.close();
        }
        assert!(p.reclaim_closed(), "undisplaced PB slot 15 remains");
        assert!(s.reclaim_closed(), "undisplaced render/compute slot 15 remain");
        // Displaced pass scrubs must skip closed VMs.
        s.stage_displaced_pass_scrubs();
        assert!(!s.scrubbing_active());

        for i in 0..(WARM_PB_SLOTS - 1) {
            assert_eq!(sync::Arc::strong_count(&pb_arenas[i]), 1, "PB arena {i} reclaimed");
            // pb_mgr_table[i] still names this epoch's manager: it stays until replaced.
            assert_eq!(sync::Arc::strong_count(&epochs[i]), 2, "PB epoch {i} still bound");
            assert_eq!(sync::Arc::strong_count(&pass_arenas[i]), 1, "pass arena {i} reclaimed");
            assert_eq!(sync::Arc::strong_count(&comp_arenas[i]), 1, "compute arena {i} reclaimed");
            // Drop our local epoch ref to confirm VmState itself has only our Vec ref left.
            assert_eq!(sync::Arc::strong_count(&vms[i]), 2);
        }
        // Final undisplaced slot 15 stays protected until displaced.
        let last = WARM_PB_SLOTS - 1;
        assert_eq!(sync::Arc::strong_count(&pb_arenas[last]), 2);
        assert_eq!(sync::Arc::strong_count(&pass_arenas[last]), 2);
        assert_eq!(sync::Arc::strong_count(&comp_arenas[last]), 2);

        // Live VM 17 runs 1 render + 1 compute, displacing slot 15 everywhere.
        let live = vm(500);
        let live_r_arena = sync::Arc::new(render_arena(passes), 0).unwrap();
        let live_r_prep = ComputeArena { compute: KVec::new(), render: Some(live_r_arena.clone()), hw_slots: None, shared_uma: None };
        let live_slot = p
            .pick_slot_in_mask_blocks_mode(&live, false, 0b11, 0, 512, false)
            .unwrap();
        assert_eq!(live_slot, 0);
        let live_e = g16::pools::PbEpoch::new(
            &factory,
            &live,
            g16::budget::Budget::reserve(&budget, 1).unwrap().take().unwrap(),
        ).unwrap();
        live_e.prepare(live_slot, g16::hw::client::pb_heap(0), 512).unwrap();
        live_e.expose();
        let lb = p.bind(live_slot, false);
        p.hold_alloc(live_slot, &live, Some(PbOwnerArena::Base(live_r_arena.clone())), None).unwrap();
        let sq=p.publish_flight(live_slot);
        p.retire_flight(live_slot, sq, &live_e, lb, true).unwrap();

        let lpk = s.pick_pass_in_for(&live_r_prep, &geo, 0, Some(live.id)).unwrap();
        s.claim_pass_in(&live_r_prep, lpk, Some(live.id), geo.tilemap_bytes).unwrap();
        let mut lrc = Claims::new();
        lrc.pass[0] = lpk as u32;
        lrc.pass_count = 1;
        lrc.pass_mask = 1u64 << lpk;
        s.hold_render_pass(lpk, &live, &live_r_prep).unwrap();
        s.publish(&mut lrc).unwrap();
        s.retire(&mut lrc).unwrap();

        let mut lcc = Claims::new();
        let lck = s
            .claim_compute_for(&shared_prep_compute, &mut lcc, Some(live.id))
            .unwrap()
            .unwrap();
        s.hold_compute_slot(lck, &live, &shared_prep_compute).unwrap();
        s.publish(&mut lcc).unwrap();
        s.retire(&mut lcc).unwrap();

        // Now slot 15 is displaced -> reclaim_closed() evicts it and returns false (0 remaining).
        assert!(!p.reclaim_closed());
        assert!(!s.reclaim_closed());
        assert_eq!(sync::Arc::strong_count(&pb_arenas[last]), 1);
        assert_eq!(sync::Arc::strong_count(&pass_arenas[last]), 1);
        assert_eq!(sync::Arc::strong_count(&comp_arenas[last]), 1);
        // VM 17's epoch replaced slot 0's; the other slots keep their closed owners' epochs.
        assert_eq!(sync::Arc::strong_count(&epochs[0]), 1, "replaced PB epoch 0 released");
        for i in 1..WARM_PB_SLOTS {
            assert_eq!(sync::Arc::strong_count(&epochs[i]), 2, "PB epoch {i} still bound");
        }
        // Each epoch is released once a newer epoch retires on its own slot.
        for i in 1..WARM_PB_SLOTS {
            let next = vm(520 + i as u64);
            let e = g16::pools::PbEpoch::new(
                &factory,
                &next,
                g16::budget::Budget::reserve(&budget, 1).unwrap().take().unwrap(),
            ).unwrap();
            e.prepare(i, g16::hw::client::pb_heap(0), 512).unwrap();
            e.expose();
            let b = p.bind(i, false);
            p.hold_alloc(i, &next, None, None).unwrap();
            let sq=p.publish_flight(i);
            p.retire_flight(i, sq, &e, b, true).unwrap();
            assert_eq!(sync::Arc::strong_count(&epochs[i]), 1, "replaced PB epoch {i} released");
        }
        assert!(!p.reclaim_closed());
        drop(epochs);
        for (i, v) in vms.iter().enumerate() {
            assert_eq!(sync::Arc::strong_count(v), 1, "closed VM {i} fully released");
        }

        // Active off-lock scrub on a closed VM's displaced pass slot waits for scrub completion.
        let mut s2 = Slots::new().unwrap();
        let mut sc_passes = KVec::new();
        for k in 0..2 {
            sc_passes.push(PassSlot::new(&mut o, k as u64, 1, &crate::g16::object::test_cmds((k as u64) as u64), 0).unwrap(), 0).unwrap();
        }
        let sc_arena = sync::Arc::new(render_arena(sc_passes), 0).unwrap();
        let sc_prep = ComputeArena { compute: KVec::new(), render: Some(sc_arena.clone()), hw_slots: None, shared_uma: None };
        let va = vm(600);
        let vb = vm(601);
        for (k, owner) in [(0usize, &va), (1usize, &vb)] {
            s2.claim_pass_in(&sc_prep, k, Some(owner.id), 0x2000).unwrap();
            sc_prep.set_pass_dirty(k, 0x1000, 0x2000, 0x200).unwrap();
            let mut c = Claims::new();
            c.pass[0] = k as u32;
            c.pass_count = 1;
            c.pass_mask = 1u64 << k;
            s2.hold_render_pass(k, owner, &sc_prep).unwrap();
            s2.publish(&mut c).unwrap();
            s2.retire(&mut c).unwrap();
        }
        // Stage off-lock scrub on displaced slot 0 while va is still open, then close va.
        s2.stage_displaced_pass_scrubs();
        assert!(s2.scrubbing_active());
        let batch = s2.take_staged_scrubs();
        va.vm.close();
        assert!(s2.reclaim_closed(), "must not evict slot 0 mid-scrub");
        assert_eq!(sync::Arc::strong_count(&va), 2);
        // Running the scrub wakes the reclaim waiter, then reclaim_closed() evicts slot 0.
        assert!(drain_scrubs(batch));
        assert!(s2.take_scrub_woke());
        assert!(!s2.reclaim_closed());
        assert_eq!(sync::Arc::strong_count(&va), 1);

        // Quarantined closed-VM slots stay pinned forever AND do not keep reclaim_closed() armed.
        let vq = vm(700);
        let mut pq = g16::pools::Pools::new(&driver::AsahiDrmDevice(device::Device));
        let eq = g16::pools::PbEpoch::new(
            &factory,
            &vq,
            g16::budget::Budget::reserve(&budget, 1).unwrap().take().unwrap(),
        ).unwrap();
        pq.hold_alloc(0, &vq, Some(PbOwnerArena::Base(sc_arena.clone())), None).unwrap();
        pq.publish_flight(0);
        pq.quarantine_flight(0, Some(eq.clone()));
        let mut cq = Claims::new();
        let qk = s2.claim_compute_for(&shared_prep_compute, &mut cq, Some(vq.id)).unwrap().unwrap();
        s2.hold_compute_slot(qk, &vq, &shared_prep_compute).unwrap();
        s2.publish(&mut cq).unwrap();
        s2.quarantine(&mut cq);
        vq.vm.close();
        assert!(!pq.reclaim_closed(), "quarantined PB slot must not spin reclaim");
        assert!(!s2.reclaim_closed(), "quarantined compute slot must not spin reclaim");
        assert!(sync::Arc::strong_count(&vq) > 1, "quarantined leases stay retained");
    }

    // An idle VM that stays open gives a pass slot tier back once every slot of it is displaced.
    #[test]fn idle_vm_releases_a_pass_tier_only_once_all_its_slots_are_displaced(){
        use g16::resources::{ComputeArena, EXT_RENDER_TIERS};
        use g16::slots::PassSlot;
        let mut s = Slots::new().unwrap();
        let mut o = Objects::new();
        let geo = g16::encode::Geometry { tpc_bytes: 0x1000, tilemap_bytes: 0x2000 };
        let mut prep = |n: usize| {
            let mut passes = KVec::new();
            for k in 0..n {
                passes.push(PassSlot::new(&mut o, k as u64, 1, &g16::object::test_cmds(k as u64), 0).unwrap(), 0).unwrap();
            }
            let arena = sync::Arc::new(render_arena(passes), 0).unwrap();
            (ComputeArena { compute: KVec::new(), render: Some(arena.clone()), hw_slots: None, shared_uma: None }, arena)
        };
        let hold = |s: &mut Slots, v: &sync::Arc<g16::vm::VmState>, prep: &ComputeArena, k: usize| {
            s.claim_pass_in(prep, k, Some(v.id), geo.tilemap_bytes).unwrap();
            let mut c = Claims::new();
            c.pass[0] = k as u32;
            c.pass_count = 1;
            c.pass_mask = 1u64 << k;
            s.hold_render_pass(k, v, prep).unwrap();
            c
        };
        let (a, b) = (vm(1), vm(2));
        let (pa, arena_a) = prep(18);
        let (pb, arena_b) = prep(18);
        let (t0, t1) = (EXT_RENDER_TIERS[0].0..EXT_RENDER_TIERS[0].1, EXT_RENDER_TIERS[1].0..EXT_RENDER_TIERS[1].1);
        let run = |s: &mut Slots, v: &sync::Arc<g16::vm::VmState>, p: &ComputeArena, k: usize| {
            let mut c = hold(s, v, p, k);
            s.publish(&mut c).unwrap();
            s.retire(&mut c).unwrap();
        };
        // B, then A with its last render in tier 1.
        run(&mut s, &b, &pb, 3);
        run(&mut s, &a, &pa, 4);
        run(&mut s, &a, &pa, 9);
        run(&mut s, &a, &pa, 10);
        let held = sync::Arc::strong_count(&arena_a);
        assert!(!s.release_idle_passes(a.id, t1.clone()), "A's last pass slot is not displaced");
        assert_eq!(sync::Arc::strong_count(&arena_a), held, "a refused release drops nothing");
        // A's own wakeup on a base slot displaces it. The render must have retired.
        let mut c = hold(&mut s, &a, &pa, 0);
        assert!(!s.release_idle_passes(a.id, 0..2));
        s.publish(&mut c).unwrap();
        assert!(!s.release_idle_passes(a.id, 0..2));
        assert!(!s.release_idle_passes(a.id, t1.clone()));
        s.retire(&mut c).unwrap();
        assert!(!s.release_idle_passes(a.id, 0..2));
        assert!(s.release_idle_passes(a.id, t1.clone()));
        assert!(s.release_idle_passes(a.id, t0.clone()));
        assert_eq!(sync::Arc::strong_count(&arena_a), held - 2, "only base slot 0 is leased");
        // B's lease in the same tier stays, and nothing hands A's old storage out again: the
        // slot it is on next gets a full scrub.
        assert_eq!(sync::Arc::strong_count(&arena_b), 3);
        assert!(s.release_idle_passes(a.id, t1));
        s.claim_pass_in(&pa, 9, Some(a.id), geo.tilemap_bytes).unwrap();
        assert!(s.render_needs_full_work(9));
        // A slot being scrubbed off the lock keeps its tier.
        s.note_render_retired();
        let batch = s.stage_and_take_scrubs(true);
        assert!(s.scrubbing_active());
        assert!(!s.release_idle_passes(b.id, t0.clone()));
        drop(batch);
        assert!(s.release_idle_passes(b.id, t0));
        assert_eq!(sync::Arc::strong_count(&arena_b), 2);
    }

    // An idle VM's grown PB heap goes only after the VM rendered with a smaller one.
    #[test]fn idle_vm_releases_its_grown_pb_heap_only_after_a_smaller_epoch_retired(){
        use g16::resources::PbOwnerArena;
        let factory = g16::object::Factory;
        let budget = g16::budget::Budget::new().unwrap();
        let mut p = g16::pools::Pools::new(&driver::AsahiDrmDevice(device::Device));
        let epoch = |v: &sync::Arc<g16::vm::VmState>, k: usize, blocks: u32| {
            let e = g16::pools::PbEpoch::new(
                &factory, v, g16::budget::Budget::reserve(&budget, 1).unwrap().take().unwrap(),
            ).unwrap();
            e.prepare(k, g16::hw::client::pb_heap(0), blocks).unwrap();
            e.expose();
            e
        };
        let arena = |r: &sync::Arc<g16::resources::RenderArena>| Some(PbOwnerArena::Base(r.clone()));
        let heap = || sync::Arc::new(render_arena(KVec::new()), 0).unwrap();
        let (a, b) = (vm(1), vm(2));
        let mask = 0b11;
        let pick = |p: &g16::pools::Pools| p.pick_slot_in_mask_blocks_mode(&a, false, mask, 0, 512, false);
        let run = |p: &mut g16::pools::Pools, v: &sync::Arc<g16::vm::VmState>, k: usize, blocks: u32,
                   r: &sync::Arc<g16::resources::RenderArena>, completed: bool| {
            let e = epoch(v, k, blocks);
            let bind = p.bind(k, false);
            p.hold_alloc(k, v, arena(r), None).unwrap();
            let sq = p.publish_flight(k);
            p.retire_flight(k, sq, &e, bind, completed).unwrap();
        };
        let (big, small, other) = (heap(), heap(), heap());
        run(&mut p, &a, 0, 2048, &big, true);
        assert_eq!(pick(&p), Some(0), "a larger epoch would serve a smaller heap's render");
        assert!(!p.release_idle_heap(&a, 512), "the slot still names the grown heap");
        assert!(p.reusable(0, &a).is_none(), "A must not reuse the epoch of the grown heap");
        assert!(!p.can_pipeline_in_mask_blocks_mode(&a, mask, 0, 512, false));
        assert_eq!(pick(&p), Some(1), "A's next render goes to its other slot");
        // Another VM displaces the slot, but A's context still has the old manager to write back.
        run(&mut p, &b, 5, 2048, &other, true);
        assert!(!p.release_idle_heap(&a, 512));
        assert_eq!(sync::Arc::strong_count(&big), 2);
        // A failed render need not have run its InitBM.
        run(&mut p, &a, 1, 512, &small, false);
        assert!(!p.release_idle_heap(&a, 512));
        run(&mut p, &b, 5, 2048, &other, true);
        // Nor has one in flight.
        let e = epoch(&a, 1, 512);
        let bind = p.bind(1, false);
        p.hold_alloc(1, &a, arena(&small), None).unwrap();
        let sq = p.publish_flight(1);
        assert!(!p.release_idle_heap(&a, 512));
        p.retire_flight(1, sq, &e, bind, true).unwrap();
        assert_eq!(sync::Arc::strong_count(&big), 2);
        let bind = p.bind(1, true);
        p.hold_alloc(1, &a, arena(&small), None).unwrap();
        let sq = p.publish_flight(1);
        assert!(!p.release_idle_heap(&a, 512), "A has a render in flight");
        p.retire_flight(1, sq, &e, bind, true).unwrap();
        assert!(p.release_idle_heap(&a, 512));
        assert_eq!(sync::Arc::strong_count(&big), 1, "the lease on the grown heap");
        // A's current slot and the other VM's grown heap are untouched.
        assert!(p.reusable(1, &a).is_some());
        assert_eq!(sync::Arc::strong_count(&small), 2);
        assert!(p.reusable(5, &b).is_some());
        assert_eq!(sync::Arc::strong_count(&other), 2);
        // Growing again works as for a new VM.
        assert_eq!(p.pick_slot_in_mask_blocks_mode(&a, false, mask, 0, 2048, false), Some(0));
        run(&mut p, &a, 0, 2048, &big, true);
        assert!(!p.release_idle_heap(&a, 512));

        // The grown epoch was published last but seen to retire first: it is still the one the
        // engines, and A's context, ran last, also after another VM displaced it.
        let (small, big) = (epoch(&a, 1, 512), epoch(&a, 0, 2048));
        let (bs, bb) = (p.bind(1, false), p.bind(0, false));
        let (ss, sb) = (p.publish_flight(1), p.publish_flight(0));
        p.retire_flight(0, sb, &big, bb, true).unwrap();
        p.retire_flight(1, ss, &small, bs, true).unwrap();
        assert!(!p.release_idle_heap(&a, 512));
        run(&mut p, &b, 5, 2048, &other, true);
        assert!(!p.release_idle_heap(&a, 512));
        let next = heap();
        run(&mut p, &a, 1, 512, &next, true);
        assert!(p.release_idle_heap(&a, 512));
    }

    #[test]fn dual_pipe_closed_compute_vms_pin_only_one_unit_per_pipe(){
        use g16::hw::sizes::COMPUTE_UNITS;
        use g16::resources::{COMPUTE_OWNER_ARENAS, ComputeArena};
        use g16::slots::ComputeSlot;

        let mut o = Objects::new();
        let mut s = Slots::new().unwrap();
        let mut compute_slots = KVec::new();
        for k in 0..COMPUTE_UNITS {
            compute_slots.push(ComputeSlot::new(&mut o, &g16::object::Factory, k as u64, &crate::g16::object::test_unit_cmds(k as u64)).unwrap(), 0).unwrap();
        }
        let prep = ComputeArena { compute: compute_slots, render: None, hw_slots: None, shared_uma: None };

        // Simulate 8 compute VMs, each owning 24 independent per-unit ComputeArenas
        // (matching production ComputeUnitSet), running across BOTH CDM pipes (0 and 1).
        let mut vms = Vec::new();
        let mut vm_unit_arenas: Vec<Vec<sync::Arc<ComputeArena>>> = Vec::new();
        for i in 0..8usize {
            let v = vm(800 + i as u64);
            let mut per_unit = Vec::with_capacity(COMPUTE_UNITS);
            for _ in 0..COMPUTE_UNITS {
                per_unit.push(
                    sync::Arc::new(
                        ComputeArena { compute: KVec::new(), render: None, hw_slots: None, shared_uma: None },
                        0,
                    )
                    .unwrap(),
                );
            }
            COMPUTE_OWNER_ARENAS.with(|a| *a.borrow_mut() = Some(per_unit.clone()));
            for pipe in [0usize, 1usize] {
                let mut c = Claims::new();
                let k = s.claim_compute_for_pipe(&prep, &mut c, Some(v.id), pipe).unwrap().unwrap();
                s.hold_compute_slot(k, &v, &prep).unwrap();
                s.publish(&mut c).unwrap();
                s.retire(&mut c).unwrap();
            }
            COMPUTE_OWNER_ARENAS.with(|a| *a.borrow_mut() = None);
            vms.push(v);
            vm_unit_arenas.push(per_unit);
        }

        // Close all 8 VMs and reclaim displaced leases:
        // - Pipe 0 and pipe 1 each retain 1 undisplaced last-retired unit -> reusable == 22.
        // - Out of 8 * 24 = 192 per-unit arenas, ONLY those 2 undisplaced units remain pinned
        //   (strong_count == 2); all 190 other units (including the other 23 units of each
        //   last-retired VM) drop immediately (strong_count == 1).
        for v in &vms {
            v.vm.close();
        }
        assert!(s.reclaim_closed(), "two undisplaced dual-pipe units remain");
        assert_eq!(s.lifetime_counts()[0].reusable, (COMPUTE_UNITS - 2) as u32);
        let pinned_units: usize = vm_unit_arenas
            .iter()
            .flat_map(|units| units.iter())
            .filter(|arena| sync::Arc::strong_count(arena) > 1)
            .count();
        assert_eq!(pinned_units, 2, "must pin exactly 1 unit per CDM pipe, never a whole VM set");
        for (i, units) in vm_unit_arenas.iter().enumerate() {
            let vm_pinned = units.iter().filter(|a| sync::Arc::strong_count(a) > 1).count();
            if i == 7 {
                assert_eq!(vm_pinned, 2, "last VM holds only its 2 undisplaced units");
            } else {
                assert_eq!(vm_pinned, 0, "displaced closed VM {i} holds 0 units");
                assert_eq!(sync::Arc::strong_count(&vms[i]), 1, "closed VM {i} fully released");
            }
        }

        // Displace pipe 0 and pipe 1 with a live VM -> all 8 closed VMs and 192 units release.
        let live = vm(900);
        for pipe in [0usize, 1usize] {
            let mut c = Claims::new();
            let k = s.claim_compute_for_pipe(&prep, &mut c, Some(live.id), pipe).unwrap().unwrap();
            s.hold_compute_slot(k, &live, &prep).unwrap();
            s.publish(&mut c).unwrap();
            s.retire(&mut c).unwrap();
        }
        assert!(!s.reclaim_closed(), "both dual-pipe closed leases displaced and reclaimed");
        let pinned_after: usize = vm_unit_arenas
            .iter()
            .flat_map(|units| units.iter())
            .filter(|arena| sync::Arc::strong_count(arena) > 1)
            .count();
        assert_eq!(pinned_after, 0);
        for (i, v) in vms.iter().enumerate() {
            assert_eq!(sync::Arc::strong_count(v), 1, "closed VM {i} fully released after displacement");
        }
    }

    #[test]fn closed_vm_reclaim_retains_firmware_pb_and_uma_leases_until_overwritten(){
        use g16::hw::sizes::{COMPUTE_UNITS, WARM_PB_SLOTS};
        use g16::resources::{COMPUTE_OWNER_ARENA, ComputeArena, PbOwnerArena};
        use g16::slots::ComputeSlot;

        let factory = g16::object::Factory;
        let budget = g16::budget::Budget::new().unwrap();
        let mut p = g16::pools::Pools::new(&driver::AsahiDrmDevice(device::Device));
        let mut s = Slots::new().unwrap();
        let mut o = Objects::new();

        // VM1 primes PB/UMA slot 0 and compute unit 0; VM2 displaces both via slot 1 / unit 1.
        let vm1 = vm(1001);
        let vm2 = vm(1002);
        let vm3 = vm(1003);

        let pools1 = PoolSet::new_with_slots(&mut o, &factory, [0, 1]).unwrap();
        let uma1 = pools1.unit(0).unwrap().uma_lease();
        let r_arena1 = sync::Arc::new(render_arena(KVec::new()), 0).unwrap();
        let e1 = g16::pools::PbEpoch::new(
            &factory,
            &vm1,
            g16::budget::Budget::reserve(&budget, 1).unwrap().take().unwrap(),
        ).unwrap();
        let pb_lease1 = e1.records_lease();
        e1.prepare(0, g16::hw::client::pb_heap(0), 512).unwrap();
        e1.expose();
        let b1 = p.bind(0, false);
        p.hold_alloc(0, &vm1, Some(PbOwnerArena::Base(r_arena1.clone())), Some(uma1.clone())).unwrap();
        let sq=p.publish_flight(0);
        p.retire_flight(0, sq, &e1, b1, true).unwrap();

        let pools2 = PoolSet::new_with_slots(&mut o, &factory, [1, 2]).unwrap();
        let uma2 = pools2.unit(0).unwrap().uma_lease();
        let r_arena2 = sync::Arc::new(render_arena(KVec::new()), 0).unwrap();
        let e2 = g16::pools::PbEpoch::new(
            &factory,
            &vm2,
            g16::budget::Budget::reserve(&budget, 1).unwrap().take().unwrap(),
        ).unwrap();
        e2.prepare(1, g16::hw::client::pb_heap(0), 512).unwrap();
        e2.expose();
        let b2 = p.bind(1, false);
        p.hold_alloc(1, &vm2, Some(PbOwnerArena::Base(r_arena2.clone())), Some(uma2.clone())).unwrap();
        let sq=p.publish_flight(1);
        p.retire_flight(1, sq, &e2, b2, true).unwrap();

        // Compute unit 0 owned by VM1, displaced by VM2 on unit 1.
        let mut units1 = KVec::new();
        for k in 0..COMPUTE_UNITS {
            units1.push(ComputeSlot::new(&mut o, &factory, k as u64, &crate::g16::object::test_unit_cmds(k as u64)).unwrap(), 0).unwrap();
        }
        let c_uma1 = units1[0].private_uma().unwrap().uma_lease();
        let prep1 = ComputeArena { compute: units1, render: None, hw_slots: None, shared_uma: None };
        let c_arena1 = sync::Arc::new(
            ComputeArena { compute: KVec::new(), render: None, hw_slots: None, shared_uma: None },
            0,
        )
        .unwrap();
        let mut cc1 = Claims::new();
        assert_eq!(s.claim_compute_for(&prep1, &mut cc1, Some(vm1.id)).unwrap(), Some(0));
        COMPUTE_OWNER_ARENA.with(|a| *a.borrow_mut() = Some(c_arena1.clone()));
        s.hold_compute_slot(0, &vm1, &prep1).unwrap();
        COMPUTE_OWNER_ARENA.with(|a| *a.borrow_mut() = None);
        s.publish(&mut cc1).unwrap();
        s.retire(&mut cc1).unwrap();

        let mut units2 = KVec::new();
        for k in 0..COMPUTE_UNITS {
            units2.push(ComputeSlot::new(&mut o, &factory, k as u64, &crate::g16::object::test_unit_cmds(k as u64)).unwrap(), 0).unwrap();
        }
        let prep2 = ComputeArena { compute: units2, render: None, hw_slots: None, shared_uma: None };
        let mut cc2 = Claims::new();
        assert_eq!(s.claim_compute_for(&prep2, &mut cc2, Some(vm2.id)).unwrap(), Some(1));
        s.hold_compute_slot(1, &vm2, &prep2).unwrap();
        s.publish(&mut cc2).unwrap();
        s.retire(&mut cc2).unwrap();

        let mut units3 = KVec::new();
        units3.push(ComputeSlot::new(&mut o, &factory, 0, &crate::g16::object::test_unit_cmds(0)).unwrap(), 0).unwrap();
        let c_uma3 = units3[0].private_uma().unwrap().uma_lease();
        let prep3 = ComputeArena { compute: units3, render: None, hw_slots: None, shared_uma: None };

        // Drop local arena/epoch/pool handles for VM1 and close VM1.
        drop(e1);
        drop(pools1);
        drop(prep1);
        vm1.vm.close();

        // Reclaim evicts VM1's RenderArena and ComputeArena immediately and retains its
        // firmware PB & UMA leases until overwritten. PB slot 0's epoch keeps VM1's VmState
        // (TTBAT slot) and page list until a newer epoch retires on slot 0.
        assert!(!p.reclaim_closed());
        assert!(!s.reclaim_closed());
        assert_eq!(sync::Arc::strong_count(&vm1), 2, "VM1 TTBAT slot stays with its PB epoch");
        assert_eq!(sync::Arc::strong_count(&r_arena1), 1, "VM1 RenderArena/PB heap must release");
        assert_eq!(sync::Arc::strong_count(&c_arena1), 1, "VM1 ComputeArena/32MiB pool must release");
        assert_eq!(sync::Arc::strong_count(&pb_lease1), 3, "pb_mgr_table[0] lease held by epoch + retained_pb");
        assert_eq!(sync::Arc::strong_count(&uma1), 2, "render uma_mgr_table[33] lease must stay mapped");
        assert_eq!(sync::Arc::strong_count(&c_uma1), 2, "compute uma_mgr_table[1] lease must stay mapped");

        // Cancelling an unpublished replacement on slot 0 / unit 0 must NOT release VM1's leases.
        let pools3 = PoolSet::new_with_slots(&mut o, &factory, [0, 2]).unwrap();
        let uma3 = pools3.unit(0).unwrap().uma_lease();
        let r_arena3 = sync::Arc::new(render_arena(KVec::new()), 0).unwrap();
        p.hold_alloc(0, &vm3, Some(PbOwnerArena::Base(r_arena3.clone())), Some(uma3.clone())).unwrap();
        p.cancel_alloc(0);
        assert_eq!(sync::Arc::strong_count(&uma1), 2);
        assert_eq!(sync::Arc::strong_count(&uma3), 2);
        assert_eq!(sync::Arc::strong_count(&vm1), 2);

        let mut cc3_cancel = Claims::new();
        assert_eq!(s.claim_compute_for(&prep3, &mut cc3_cancel, Some(vm3.id)).unwrap(), Some(0));
        s.hold_compute_slot(0, &vm3, &prep3).unwrap();
        s.release(&mut cc3_cancel);
        assert_eq!(sync::Arc::strong_count(&c_uma1), 2);

        // Once VM3 retires on exact hardware slot 0 / unit 0, firmware tables are overwritten and
        // VM1's old FwLeases drop cleanly while VM3's leases become retained.
        let e3 = g16::pools::PbEpoch::new(
            &factory,
            &vm3,
            g16::budget::Budget::reserve(&budget, 1).unwrap().take().unwrap(),
        ).unwrap();
        let pb_lease3 = e3.records_lease();
        e3.prepare(0, g16::hw::client::pb_heap(0), 512).unwrap();
        e3.expose();
        let b3 = p.bind(0, false);
        p.hold_alloc(0, &vm3, Some(PbOwnerArena::Base(r_arena3)), Some(uma3.clone())).unwrap();
        let sq=p.publish_flight(0);
        p.retire_flight(0, sq, &e3, b3, true).unwrap();
        assert_eq!(sync::Arc::strong_count(&pb_lease1), 1, "overwritten pb_mgr_table[0] lease dropped");
        assert_eq!(sync::Arc::strong_count(&vm1), 1, "replaced PB epoch releases VM1's TTBAT slot");
        assert_eq!(sync::Arc::strong_count(&uma1), 1, "overwritten render uma_mgr_table[33] lease dropped");
        assert_eq!(sync::Arc::strong_count(&pb_lease3), 3, "new PB lease held by epoch + retained_pb");
        assert_eq!(sync::Arc::strong_count(&uma3), 3, "new render UMA lease held by pool + retained_uma");

        let mut cc3 = Claims::new();
        assert_eq!(s.claim_compute_for(&prep3, &mut cc3, Some(vm3.id)).unwrap(), Some(0));
        s.hold_compute_slot(0, &vm3, &prep3).unwrap();
        s.publish(&mut cc3).unwrap();
        s.retire(&mut cc3).unwrap();
        assert_eq!(sync::Arc::strong_count(&c_uma1), 1, "overwritten compute uma_mgr_table[1] lease dropped");
        assert_eq!(sync::Arc::strong_count(&c_uma3), 3, "new compute UMA lease held by unit + retained_uma");
        let _ = WARM_PB_SLOTS;
    }


    // A closed VM's PB slot 3 is displaced by slot 4 and reclaimed. pb_mgr_table[3] still names
    // its epoch's manager; gPM_SP(0) wrote that manager's page list (DYNAMIC, 0x704000cb40)
    // through ctx 46 after the epoch was gone: "write unmapped level 0 unit 0xe0 ctx 46".
    #[test]fn closed_vm_pb_epoch_keeps_page_list_and_context_until_slot_replacement_retires(){
        use g16::resources::PbOwnerArena;

        let factory = g16::object::Factory;
        let budget = g16::budget::Budget::new().unwrap();
        let mut p = g16::pools::Pools::new(&driver::AsahiDrmDevice(device::Device));
        let epoch = |v: &sync::Arc<g16::vm::VmState>, k: usize| {
            let e = g16::pools::PbEpoch::new(
                &factory,
                v,
                g16::budget::Budget::reserve(&budget, 1).unwrap().take().unwrap(),
            ).unwrap();
            e.prepare(k, g16::hw::client::pb_heap(0), 512).unwrap();
            e.expose();
            e
        };

        // VM X (ctx 46) runs and retires on PB slot 3; VM Y then retires on slot 4.
        let x = vm(46);
        let x_arena = sync::Arc::new(render_arena(KVec::new()), 0).unwrap();
        let ex = epoch(&x, 3);
        let x_records = ex.records_lease();
        let bx = p.bind(3, false);
        p.hold_alloc(3, &x, Some(PbOwnerArena::Base(x_arena.clone())), None).unwrap();
        let sq=p.publish_flight(3);
        p.retire_flight(3, sq, &ex, bx, true).unwrap();
        let y = vm(47);
        let ey = epoch(&y, 4);
        let by = p.bind(4, false);
        p.hold_alloc(4, &y, None, None).unwrap();
        let sq=p.publish_flight(4);
        p.retire_flight(4, sq, &ey, by, true).unwrap();

        // X closes. Its arena and PB heap go, but not the epoch firmware still names.
        x.vm.close();
        assert!(!p.reclaim_closed(), "a retained owner epoch alone must not keep reclaim armed");
        assert!(!p.reclaim_closed());
        assert_eq!(sync::Arc::strong_count(&x_arena), 1, "closed VM's render arena reclaimed");
        assert_eq!(sync::Arc::strong_count(&ex), 2, "slot 3 epoch (page list) reclaimed early");
        assert_eq!(sync::Arc::strong_count(&x), 2, "ctx 46 released while its lists are named");
        assert!(sync::Arc::strong_count(&x_records) >= 2);
        assert!(p.reusable(3, &x).is_none());

        // A new VM's InitBM epoch rebinds slot 3. The old binding stays intact while that
        // render is in flight and goes only with its full retirement.
        let z = vm(48);
        assert_eq!(p.pick_slot_in_mask_blocks_mode(&z, false, 0b11000, 3, 512, false), Some(3));
        let ez = epoch(&z, 3);
        let bz = p.bind(3, false);
        p.hold_alloc(3, &z, None, None).unwrap();
        let sq = p.publish_flight(3);
        assert!(p.reclaim_closed(), "rebinding render still in flight");
        assert_eq!(sync::Arc::strong_count(&ex), 2);
        assert_eq!(sync::Arc::strong_count(&x), 2);
        p.retire_flight(3, sq, &ez, bz, true).unwrap();
        assert_eq!(sync::Arc::strong_count(&ex), 1, "replaced epoch released");
        drop(ex);
        assert_eq!(sync::Arc::strong_count(&x), 1, "closed VM released after replacement");
        assert_eq!(sync::Arc::strong_count(&x_records), 1);
        assert!(!p.reclaim_closed());
    }

    // Live cross-VM steal of a warm PB slot (display manager active: kwin, its helpers and 16
    // clients over 16 warm slots). VM A's epoch owns slot 3. VM B's fresh epoch rebinds slot 3
    // and retires, replacing owners[3] while A is still open. A's next render is a cold InitBM
    // on slot 4, the only flight; gPM_SP(0) then writes the old epoch's page list through A's
    // context: "write unmapped level 0 unit 0xe0 ctx 62 ... flights=1 live_vm=Some(108)".
    #[test]fn live_vm_displaced_pb_epoch_keeps_page_list_until_its_next_render_retires(){
        let factory = g16::object::Factory;
        let budget = g16::budget::Budget::new().unwrap();
        let mut p = g16::pools::Pools::new(&driver::AsahiDrmDevice(device::Device));
        let epoch = |v: &sync::Arc<g16::vm::VmState>, k: usize| {
            let e = g16::pools::PbEpoch::new(
                &factory,
                v,
                g16::budget::Budget::reserve(&budget, 1).unwrap().take().unwrap(),
            ).unwrap();
            e.prepare(k, g16::hw::client::pb_heap(0), 512).unwrap();
            e.expose();
            e
        };
        let run = |p: &mut g16::pools::Pools, v: &sync::Arc<g16::vm::VmState>, k: usize,
                   e: &sync::Arc<g16::pools::PbEpoch>, completed: bool| {
            let b = p.bind(k, false);
            p.hold_alloc(k, v, None, None).unwrap();
            let sq=p.publish_flight(k);
            p.retire_flight(k, sq, e, b, completed).unwrap();
        };

        let a = vm(62);
        let b = vm(5);
        let ea1 = epoch(&a, 3);
        run(&mut p, &a, 3, &ea1, true);
        let eb = epoch(&b, 3);
        run(&mut p, &b, 3, &eb, true);
        assert!(p.reusable(3, &a).is_none(), "slot 3 is bound to B's epoch");
        assert_eq!(sync::Arc::strong_count(&ea1), 2, "A's page list unmapped while A is open");
        assert_eq!(p.stats.kept, 1);

        // A's next render binds slot 4 with InitBM. The old list stays while it is in flight
        // and after a failed retirement, which need not have run the InitBM.
        let ea2 = epoch(&a, 4);
        let b2 = p.bind(4, false);
        p.hold_alloc(4, &a, None, None).unwrap();
        let sq = p.publish_flight(4);
        assert_eq!(sync::Arc::strong_count(&ea1), 2);
        p.retire_flight(4, sq, &ea2, b2, false).unwrap();
        assert_eq!(sync::Arc::strong_count(&ea1), 2, "a failed render released the old list");
        let ea3 = epoch(&a, 4);
        run(&mut p, &a, 4, &ea3, true);
        assert_eq!(sync::Arc::strong_count(&ea1), 1, "released after A's newer render retired");
        assert_eq!(sync::Arc::strong_count(&ea3), 3, "slot 4 owner and A's last epoch");
        assert_eq!(sync::Arc::strong_count(&eb), 3, "slot 3 owner and B's last epoch");
        // Warm reuse of the same epoch changes nothing.
        run(&mut p, &b, 3, &eb, true);
        assert_eq!(sync::Arc::strong_count(&eb), 3);
        assert_eq!(p.stats.kept, 1);
        // Open VMs never keep reclaim armed.
        assert!(!p.take_closed_vm_last());
        assert!(!p.reclaim_closed());
    }

    // A closed VM keeps its last epoch while a render it accepted waits for publication or
    // retirement, and loses it once none does, so its context and lists are not pinned.
    #[test]fn closed_vm_last_pb_epoch_waits_for_its_accepted_renders(){
        let factory = g16::object::Factory;
        let budget = g16::budget::Budget::new().unwrap();
        let mut p = g16::pools::Pools::new(&driver::AsahiDrmDevice(device::Device));
        let epoch = |v: &sync::Arc<g16::vm::VmState>, k: usize| {
            let e = g16::pools::PbEpoch::new(
                &factory,
                v,
                g16::budget::Budget::reserve(&budget, 1).unwrap().take().unwrap(),
            ).unwrap();
            e.prepare(k, g16::hw::client::pb_heap(0), 512).unwrap();
            e.expose();
            e
        };
        let run = |p: &mut g16::pools::Pools, v: &sync::Arc<g16::vm::VmState>, k: usize,
                   e: &sync::Arc<g16::pools::PbEpoch>| {
            let b = p.bind(k, false);
            p.hold_alloc(k, v, None, None).unwrap();
            let sq=p.publish_flight(k);
            p.retire_flight(k, sq, e, b, true).unwrap();
        };

        let a = vm(20);
        let b = vm(21);
        let ea1 = epoch(&a, 3);
        run(&mut p, &a, 3, &ea1);
        let eb = epoch(&b, 3);
        run(&mut p, &b, 3, &eb);
        assert_eq!(sync::Arc::strong_count(&ea1), 2);

        // A closes with an accepted render not yet published.
        a.vm.set_unpublished(true);
        a.vm.close();
        assert!(p.reclaim_closed(), "accepted render of the closed VM still unpublished");
        assert_eq!(sync::Arc::strong_count(&ea1), 2);
        // It publishes a fresh InitBM epoch on slot 4.
        a.vm.set_unpublished(false);
        let ea2 = epoch(&a, 4);
        let b2 = p.bind(4, false);
        p.hold_alloc(4, &a, None, None).unwrap();
        let sq = p.publish_flight(4);
        assert!(p.reclaim_closed(), "render of the closed VM in flight");
        assert_eq!(sync::Arc::strong_count(&ea1), 2);
        p.retire_flight(4, sq, &ea2, b2, true).unwrap();
        assert_eq!(sync::Arc::strong_count(&ea1), 1, "older epoch released after the InitBM");
        assert!(p.take_closed_vm_last(), "a closed VM's entry asks for another reclaim pass");
        assert!(!p.take_closed_vm_last());
        // B retires on slot 5, so slot 4 is displaced; nothing of A is pending any more.
        let eb5 = epoch(&b, 5);
        run(&mut p, &b, 5, &eb5);
        assert!(!p.reclaim_closed());
        assert_eq!(sync::Arc::strong_count(&ea2), 2, "only slot 4's owner keeps A's last epoch");
        drop(ea1);
        drop(ea2);
        // Slot 4's owner holds A until a newer epoch retires there.
        assert_eq!(sync::Arc::strong_count(&a), 2);
        let eb4 = epoch(&b, 4);
        run(&mut p, &b, 4, &eb4);
        assert_eq!(sync::Arc::strong_count(&a), 1, "closed VM fully released");
        assert!(!p.reclaim_closed());
    }

    #[test]fn render_uma_and_pb_record_pools_cache_and_recycle_only_settled_leases(){
        use g16::object::Class;
        use g16::pools::{Allocator, PbEpoch, PoolSet, Pools};

        let factory = g16::object::Factory;
        let budget = g16::budget::Budget::new().unwrap();
        let mut p = Pools::new(&driver::AsahiDrmDevice(device::Device));
        let mut o = Objects::new();
        let vm1 = vm(301);
        let vm2 = vm(302);

        // Fresh allocator & PB epoch: descriptor/cached_records(pb_mgr+initbm)/blocks = FwCoherent,
        // pages = Shared (unique DYNAMIC pages_gpu), submitted/ring/counter/misc = Fw.
        let pools1 = PoolSet::new_with_slots(&mut o, &factory, [0, 1]).unwrap();
        let u1 = pools1.unit(0).unwrap();
        let uma1 = u1.uma_lease();
        assert_eq!(uma1.descriptor.class, Class::FwCoherent);
        assert_eq!(uma1.submitted.class, Class::Fw);
        let e1 = PbEpoch::new_for(
            &factory,
            &vm1,
            g16::budget::Budget::reserve(&budget, 1).unwrap().take().unwrap(),
            Some(512),
        ).unwrap();
        let pb1 = e1.records_lease();
        assert_eq!(pb1.cached_records.class, Class::FwCoherent);
        assert_eq!(e1.initbm.class, Class::FwCoherent);
        assert_eq!(pb1.blocks.class, Class::FwCoherent);
        assert_eq!(pb1.pages.class, Class::Shared);
        assert!(pb1.pages_gpu >= g16::hw::client::DYNAMIC.start);
        assert!(pb1.pages_gpu + g16::fw::buffer::PAGE_LIST_SIZE as u64 + g16::hw::PAGE <= g16::hw::client::DYNAMIC.end);
        assert_eq!(e1.misc.class, Class::Fw);
        assert_eq!(pb1.ring.class, Class::Fw);
        assert_eq!(pb1.counter.class, Class::Fw);

        // Publish and cleanly retire a render on slot 0 -> both leases settle.
        e1.prepare(0, g16::hw::client::pb_heap(0), 512).unwrap();
        assert_eq!(e1.manager_va().unwrap(), pb1.cached_records.va);
        assert_eq!(pb1.counter.r64(0).unwrap(), 1, "freshly prepared PB counter stays 1");
        e1.expose();
        e1.publish_flight();
        assert_eq!(pb1.counter.r64(0).unwrap(), 1, "publish preserves PB counter 1 without per-flight unload");
        let b1 = p.bind(0, false);
        p.hold_alloc(0, &vm1, None, Some(uma1.clone())).unwrap();
        u1.publish_batch(2, 1).unwrap();
        let s1 = p.publish_flight(0);
        assert!(!uma1.settled(), "in-flight UMA lease must not settle");
        assert!(!pb1.settled(), "in-flight PB lease must not settle");
        u1.note_retired(2, 1).unwrap();
        e1.retire_flight();
        p.retire_flight(0, s1, &e1, b1, true).unwrap();
        assert!(uma1.settled());
        assert!(pb1.settled());

        // Publish an aborted render on slot 1 -> quarantined UMA and PB leases never settle.
        let u_bad = pools1.unit(1).unwrap();
        let uma_bad = u_bad.uma_lease();
        let e_bad = PbEpoch::new_for(
            &factory,
            &vm1,
            g16::budget::Budget::reserve(&budget, 1).unwrap().take().unwrap(),
            Some(512),
        ).unwrap();
        let pb_bad = e_bad.records_lease();
        e_bad.prepare(1, g16::hw::client::pb_heap(0), 512).unwrap();
        e_bad.expose();
        e_bad.publish_flight();
        let _b_bad = p.bind(1, false);
        p.hold_alloc(1, &vm1, None, Some(uma_bad.clone())).unwrap();
        u_bad.publish_batch(2, 1).unwrap();
        p.publish_flight(1);
        p.quarantine_flight(1, Some(e_bad.clone()));
        assert!(!uma_bad.settled(), "quarantined UMA lease must never recycle");
        assert!(!pb_bad.settled(), "quarantined PB lease must never recycle");

        // Record VAs before displacing slot 0 with VM2 and dropping VM1's handles.
        let uma1_va = uma1.descriptor.va;
        let pb1_va = pb1.cached_records.va;
        let uma_bad_va = uma_bad.descriptor.va;
        let pb_bad_va = pb_bad.cached_records.va;

        // Displace slot 0 with VM2 so retained_uma[0], retained_pb[0], owners[0] release VM1.
        let pools2 = PoolSet::new_with_slots(&mut o, &factory, [0, 2]).unwrap();
        let u2 = pools2.unit(0).unwrap();
        let e2 = PbEpoch::new_for(
            &factory,
            &vm2,
            g16::budget::Budget::reserve(&budget, 1).unwrap().take().unwrap(),
            Some(512),
        ).unwrap();
        e2.prepare(0, g16::hw::client::pb_heap(0), 512).unwrap();
        e2.expose();
        e2.publish_flight();
        let b2 = p.bind(0, false);
        p.hold_alloc(0, &vm2, None, Some(u2.uma_lease())).unwrap();
        u2.publish_batch(2, 1).unwrap();
        let s2 = p.publish_flight(0);
        u2.note_retired(2, 1).unwrap();
        e2.retire_flight();
        p.retire_flight(0, s2, &e2, b2, true).unwrap();

        // Drop VM1's handles and clear vm_last via closed-VM reclaim.
        let heap = pools2.heap().clone();
        drop(uma1);
        drop(pb1);
        drop(uma_bad);
        drop(pb_bad);
        drop(e1);
        drop(e_bad);
        drop(pools1);
        vm1.vm.close();
        p.reclaim_closed();

        // Next allocations recycle the cleanly settled slot-0 record sets with zeroed uncached state,
        // and never recycle the quarantined slot-1 record sets.
        let u_recycled = Allocator::new_at(&mut o, &factory, 0, 0, &heap, g16::slots::Placement::Base).unwrap();
        let e_recycled = PbEpoch::new_for(
            &factory,
            &vm2,
            g16::budget::Budget::reserve(&budget, 1).unwrap().take().unwrap(),
            Some(512),
        ).unwrap();
        assert_eq!(u_recycled.uma_lease().descriptor.va, uma1_va, "settled RenderUmaLease recycled");
        assert_eq!(u_recycled.uma_lease().submitted.r32(0).unwrap(), 0, "recycled submitted zeroed");
        assert_eq!(e_recycled.records_lease().cached_records.va, pb1_va, "settled PbRecordLease recycled");
        assert_eq!(e_recycled.records_lease().ring.r32(0).unwrap(), 0, "recycled ring zeroed");
        assert_eq!(e_recycled.records_lease().counter.r32(0).unwrap(), 0, "recycled counter zeroed");
        assert_ne!(u_recycled.uma_lease().descriptor.va, uma_bad_va);
        assert_ne!(e_recycled.records_lease().cached_records.va, pb_bad_va);
        // Drop Pools (which still holds quarantined slot 1): quarantined records STILL never recycle.
        drop(p);
        let u_fresh = Allocator::new_at(&mut o, &factory, 1, 2, &heap, g16::slots::Placement::Base).unwrap();
        let e_fresh = PbEpoch::new_for(
            &factory,
            &vm2,
            g16::budget::Budget::reserve(&budget, 1).unwrap().take().unwrap(),
            Some(512),
        ).unwrap();
        assert_ne!(u_fresh.uma_lease().descriptor.va, uma_bad_va);
        assert_ne!(e_fresh.records_lease().cached_records.va, pb_bad_va);
    }

    #[test]fn pb_epoch_immutable_cached_pb_mgr_recycles_without_host_overwrite_and_isolates_slots(){
        use g16::object::Class;
        use g16::pools::PbEpoch;
        use std::sync::atomic::Ordering;

        let factory = g16::object::Factory;
        let budget = g16::budget::Budget::new().unwrap();
        let v1 = vm(310);
        let v2 = vm(311);
        let heap = g16::hw::client::pb_heap(0);

        let e1 = PbEpoch::new_for(
            &factory,
            &v1,
            g16::budget::Budget::reserve(&budget, 1).unwrap().take().unwrap(),
            Some(512),
        ).unwrap();
        let lease = e1.records_lease();
        let cached_va = lease.cached_records.va;
        let pages_gpu = lease.pages_gpu;
        assert_eq!(lease.cached_records.class, Class::FwCoherent);
        assert_eq!(lease.initbm.class, Class::FwCoherent);
        assert_eq!(lease.blocks.class, Class::FwCoherent);
        assert_eq!(lease.pages.class, Class::Shared);
        assert_eq!(lease.misc.class, Class::Fw);

        e1.prepare(0, heap, 512).unwrap();
        assert_eq!(e1.manager_va().unwrap(), cached_va);
        assert_eq!(lease.counter.r64(0).unwrap(), 1);
        assert!(lease.settled());

        // Expose on slot 0 and run multiple flights; counter stays 1 and firmware mutates slot 0.
        e1.expose();
        assert_eq!(e1.bound_blocks(), 512);
        assert!(lease.slot_is_exposed(0));
        assert!(!lease.slot_is_exposed(3));
        // Simulate firmware updating completed_passes/cur_passes in ASC-cached managers[0].
        {
            let mut d = lease.cached_records.data.lock().unwrap();
            d[0..4].copy_from_slice(&7u32.to_le_bytes());
            d[0x14..0x18].copy_from_slice(&7u32.to_le_bytes());
        }
        let slot0_bytes = lease.cached_records.snapshot()[0..g16::resources::PB_MANAGER_STRIDE].to_vec();
        let blocks_bytes = lease.blocks.snapshot();
        let cached_writes_after_e1 = lease.cached_records.write_bytes.load(Ordering::Relaxed);
        let blocks_writes_after_e1 = lease.blocks.write_bytes.load(Ordering::Relaxed);

        e1.publish_flight();
        e1.publish_flight();
        assert_eq!(lease.counter.r64(0).unwrap(), 1);
        assert!(!lease.settled());
        e1.retire_flight();
        e1.retire_flight();
        assert!(lease.settled());
        drop(lease);
        drop(e1);

        // A different heap_blocks target (1024) must NOT recycle the 512-bound entry.
        let e_other = PbEpoch::new_for(
            &factory,
            &v2,
            g16::budget::Budget::reserve(&budget, 1).unwrap().take().unwrap(),
            Some(1024),
        ).unwrap();
        assert_ne!(e_other.records_lease().cached_records.va, cached_va);
        assert_ne!(e_other.records_lease().pages_gpu, pages_gpu);
        drop(e_other);

        // Matching heap_blocks (512) recycles the entry onto VM2 without touching managers[0] or blocks.
        let e2 = PbEpoch::new_for(
            &factory,
            &v2,
            g16::budget::Budget::reserve(&budget, 1).unwrap().take().unwrap(),
            Some(512),
        ).unwrap();
        let lease2 = e2.records_lease();
        assert_eq!(lease2.cached_records.va, cached_va);
        assert_eq!(lease2.pages_gpu, pages_gpu);
        assert_eq!(lease2.counter.r64(0).unwrap(), 0, "uncached counter zeroed on recycle");
        assert_eq!(lease2.cached_records.write_bytes.load(Ordering::Relaxed), cached_writes_after_e1, "recycle wrote 0 bytes to cached_records");
        assert_eq!(lease2.blocks.write_bytes.load(Ordering::Relaxed), blocks_writes_after_e1, "recycle wrote 0 bytes to blocks");

        // Mismatched heap_blocks / heap_gva / layout must be rejected cleanly.
        assert_eq!(e2.prepare(0, heap, 1024), Err(EINVAL));
        assert_eq!(e2.prepare(0, heap + 0x10000000, 512), Err(EINVAL));
        assert_eq!(e2.prepare_with_scs_for(&g16::fw::buffer::pb_manager::V26B123_G15S, 0, heap, 512, false), Err(EINVAL));

        // Preparing already-exposed slot 0 writes 0 bytes to cached_records and 0 bytes to blocks.
        e2.prepare(0, heap, 512).unwrap();
        assert_eq!(e2.manager_va().unwrap(), cached_va);
        assert_eq!(lease2.cached_records.write_bytes.load(Ordering::Relaxed), cached_writes_after_e1);
        assert_eq!(lease2.blocks.write_bytes.load(Ordering::Relaxed), blocks_writes_after_e1);
        assert_eq!(&lease2.cached_records.snapshot()[0..g16::resources::PB_MANAGER_STRIDE], slot0_bytes.as_slice());
        assert_eq!(lease2.blocks.snapshot(), blocks_bytes);

        // Retrying unexposed e2 on never-exposed slot 3 initializes ONLY managers[3] without touching managers[0].
        e2.prepare(3, heap, 512).unwrap();
        assert_eq!(e2.manager_va().unwrap(), cached_va + (3 * g16::resources::PB_MANAGER_STRIDE) as u64);
        assert_eq!(&lease2.cached_records.snapshot()[0..g16::resources::PB_MANAGER_STRIDE], slot0_bytes.as_slice());
        assert_eq!(lease2.blocks.write_bytes.load(Ordering::Relaxed), blocks_writes_after_e1);
        let slot3_off = 3 * g16::resources::PB_MANAGER_STRIDE;
        let slot3_id = u32::from_le_bytes(lease2.cached_records.snapshot()[slot3_off + 0xc..slot3_off + 0x10].try_into().unwrap());
        assert_eq!(slot3_id, 3, "managers[3] encoded with parameter_id 3");
        e2.expose();
        assert!(lease2.slot_is_exposed(0) && lease2.slot_is_exposed(3));
        let writes_after_slot3 = lease2.cached_records.write_bytes.load(Ordering::Relaxed);
        drop(lease2);
        drop(e2);

        // Next recycle onto slot 3 writes 0 bytes to cached_records as well.
        let e3 = PbEpoch::new_for(
            &factory,
            &v1,
            g16::budget::Budget::reserve(&budget, 1).unwrap().take().unwrap(),
            Some(512),
        ).unwrap();
        assert_eq!(e3.records_lease().cached_records.va, cached_va);
        e3.prepare(3, heap, 512).unwrap();
        assert_eq!(e3.records_lease().cached_records.write_bytes.load(Ordering::Relaxed), writes_after_slot3);
    }

    #[test]fn pb_epoch_drop_unmaps_client_pages_before_releasing_record_lease(){
        use g16::object::{ACTIVE_CLIENT_MAPS, FAIL_CLIENT_MAP, ON_OBJECTS_DROP};
        use g16::pools::PbEpoch;
        use std::sync::atomic::{AtomicBool, Ordering};

        let factory = g16::object::Factory;
        let budget = g16::budget::Budget::new().unwrap();
        let v = vm(320);

        let e1 = PbEpoch::new_for(
            &factory,
            &v,
            g16::budget::Budget::reserve(&budget, 1).unwrap().take().unwrap(),
            Some(512),
        ).unwrap();
        e1.prepare(0, g16::hw::client::pb_heap(0), 512).unwrap();
        e1.expose();
        let gva1 = e1.records_lease().pages_gpu;
        let cached1 = e1.records_lease().cached_records.va;
        assert!(ACTIVE_CLIENT_MAPS.with(|m| m.borrow().contains(&gva1)));

        // While PbEpochInner::_objects is dropping, gva1 must ALREADY be unmapped from the VM
        // and records_lease must NOT yet have marked the entry idle in PbRecordPool.
        let hook_ran = std::sync::Arc::new(AtomicBool::new(false));
        let hook_flag = hook_ran.clone();
        ON_OBJECTS_DROP.with(|h| {
            *h.borrow_mut() = Some(Box::new(move |unmapped: &[u64]| {
                if unmapped.contains(&gva1) {
                    assert!(!ACTIVE_CLIENT_MAPS.with(|m| m.borrow().contains(&gva1)));
                    let (probe, reused) = g16::object::Factory.pb_record_pool().take_for(&g16::object::Factory, Some(512)).unwrap();
                    assert!(!reused, "entry must remain in_use while _objects is unmapping client pages");
                    assert_ne!(probe.pages_gpu, gva1);
                    drop(probe);
                    hook_flag.store(true, Ordering::Release);
                }
            }));
        });
        drop(e1);
        ON_OBJECTS_DROP.with(|h| *h.borrow_mut() = None);
        assert!(hook_ran.load(Ordering::Acquire), "Objects::drop hook must fire on PbEpoch drop");

        // A map_client_at failure during recycle must release in_use without touching bound cached_records.
        FAIL_CLIENT_MAP.with(|f| f.set(true));
        assert_eq!(
            PbEpoch::new_for(
                &factory,
                &v,
                g16::budget::Budget::reserve(&budget, 1).unwrap().take().unwrap(),
                Some(512),
            ).err(),
            Some(ENOMEM),
        );

        // Immediately creating a new epoch on the SAME VM recycles gva1 cleanly with no mapping collision.
        let e2 = PbEpoch::new_for(
            &factory,
            &v,
            g16::budget::Budget::reserve(&budget, 1).unwrap().take().unwrap(),
            Some(512),
        ).unwrap();
        assert_eq!(e2.records_lease().cached_records.va, cached1);
        assert_eq!(e2.records_lease().pages_gpu, gva1);
        assert!(ACTIVE_CLIENT_MAPS.with(|m| m.borrow().contains(&gva1)));
    }

    #[test]fn pb_record_pool_dynamic_exhaustion_returns_enomem_without_wrapping(){
        use g16::object::ALL_OBJECTS;
        use g16::resources::PbRecordPool;

        let factory = g16::object::Factory;
        let pb_pool = PbRecordPool::new().unwrap();
        let stride = g16::fw::buffer::PAGE_LIST_SIZE as u64 + g16::hw::PAGE;
        let max_slots = (g16::hw::client::DYNAMIC.end - g16::hw::client::DYNAMIC.start) / stride;
        pb_pool.inner.lock().next_pages_slot = max_slots - 1;

        let (last, used) = pb_pool.take(&factory).unwrap();
        assert!(!used);
        assert_eq!(last.pages_gpu, g16::hw::client::DYNAMIC.start + (max_slots - 1) * stride);
        assert!(last.pages_gpu + stride <= g16::hw::client::DYNAMIC.end);

        let before = ALL_OBJECTS.with(|a| a.borrow().len());
        assert_eq!(pb_pool.take(&factory).err(), Some(ENOMEM));
        assert_eq!(ALL_OBJECTS.with(|a| a.borrow().len()), before, "DYNAMIC overflow must map nothing");
        assert_eq!(pb_pool.inner.lock().next_pages_slot, max_slots);
    }

    #[test]fn standby_growth_preserves_older_reservations_and_evicts_only_unreserved_stale(){
        let factory = g16::object::Factory;
        let budget = g16::budget::Budget::new().unwrap();
        let v = vm(330);
        let make_bound = |blocks: u32| {
            let e = g16::pools::PbEpoch::new_for(
                &factory,
                &v,
                g16::budget::Budget::reserve(&budget, 1).unwrap().take().unwrap(),
                Some(blocks),
            ).unwrap();
            e.prepare(0, g16::hw::client::pb_heap(0), blocks).unwrap();
            e.expose();
            drop(e);
            g16::pools::PbEpoch::new_for(
                &factory,
                &v,
                g16::budget::Budget::reserve(&budget, 1).unwrap().take().unwrap(),
                Some(blocks),
            ).unwrap()
        };
        let e512_a = make_bound(512);
        let e512_b = make_bound(512);
        let e1024 = make_bound(1024);
        assert_eq!(e512_a.bound_blocks(), 512);
        assert_eq!(e512_b.bound_blocks(), 512);
        assert_eq!(e1024.bound_blocks(), 1024);

        let shared = sync::Arc::new(g16::resources::reservations::Shared::default(), 0).unwrap();
        let cache = sync::Arc::new(g16::resources::reservations::Cache::test_new(shared), 0).unwrap();
        {
            let mut s = cache.standby_mut();
            s.push_epoch(e512_a);
            s.push_epoch(e512_b);
            s.add_reserved(512, 1);
            // 1 reserved 512 + 1 unreserved 512 spare -> growing to 1024 evicts ONLY the spare.
            assert_eq!(s.compat_deficit(1024, 1), 1);
            let stale = s.pop_evictable(Some(1024)).expect("unreserved 512 spare evicted");
            assert_eq!(stale.bound_blocks(), 512);
            assert!(s.pop_evictable(Some(1024)).is_none(), "reserved 512 epoch must not be evicted");
            s.push_epoch(e1024);
            assert_eq!(s.compat_deficit(1024, 1), 0);
            s.add_reserved(1024, 1);
        }
        // Both concurrent reservations (512 and 1024) take matching epochs cleanly.
        let taken_1024 = cache.take_standby_for(1024).unwrap();
        assert_eq!(taken_1024.bound_blocks(), 1024);
        let taken_512 = cache.take_standby_for(512).unwrap();
        assert_eq!(taken_512.bound_blocks(), 512);
    }

    #[test]fn render_uma_and_pb_pools_never_strand_mappings_on_alloc_or_sync_failure(){
        use g16::object::{ALL_OBJECTS, FAIL_FW_ALLOC, NEXT_PERSISTENT_WINDOW, Window};
        use g16::resources::{PbRecordPool, RenderUmaPool};
        use std::sync::atomic::Ordering;

        let factory = g16::object::Factory;

        // 1) RenderUmaPool: OOM before mapping creates 0 objects; mid-set alloc OOM and
        // finish_private() failure retain the pending set so retry reuses it without stranding.
        let uma_pool = RenderUmaPool::new().unwrap();
        let before = ALL_OBJECTS.with(|a| a.borrow().len());
        crate::FAIL_KVEC_RESERVE.with(|f| f.set(true));
        assert_eq!(uma_pool.take(&factory).err(), Some(ENOMEM));
        assert_eq!(ALL_OBJECTS.with(|a| a.borrow().len()), before, "reserve OOM maps nothing");
        crate::FAIL_UNIQUE_ARC_UNINIT.with(|c| c.set(1));
        assert_eq!(uma_pool.take(&factory).err(), Some(ENOMEM));
        assert_eq!(ALL_OBJECTS.with(|a| a.borrow().len()), before, "entry slot OOM maps nothing");
        crate::FAIL_UNIQUE_ARC_UNINIT.with(|c| c.set(2));
        assert_eq!(uma_pool.take(&factory).err(), Some(ENOMEM));
        assert_eq!(ALL_OBJECTS.with(|a| a.borrow().len()), before, "lease slot OOM maps nothing");

        // Fail second FwObject allocation (descriptor) after submitted mapped -> retry maps only 1 more.
        let win_u = sync::Arc::new(sync::Mutex::new(Window::new()), GFP_KERNEL).unwrap();
        win_u.lock().fail_once.store(true, Ordering::Release);
        NEXT_PERSISTENT_WINDOW.with(|nw| *nw.borrow_mut() = Some(win_u.clone()));
        FAIL_FW_ALLOC.with(|c| c.set(2));
        assert_eq!(uma_pool.take(&factory).err(), Some(ENOMEM));
        assert_eq!(ALL_OBJECTS.with(|a| a.borrow().len()) - before, 1);
        // Next take maps descriptor (total 2), then fails finish_private() once.
        assert_eq!(uma_pool.take(&factory).err(), Some(EIO));
        assert_eq!(ALL_OBJECTS.with(|a| a.borrow().len()) - before, 2);
        assert_eq!(win_u.lock().calls.load(Ordering::Relaxed), 1);
        // Even an OOM while pending is populated cannot strand the mapped set.
        crate::FAIL_KVEC_RESERVE.with(|f| f.set(true));
        assert_eq!(uma_pool.take(&factory).err(), Some(ENOMEM));
        // Retry succeeds with 0 additional FwObjects mapped and retries sync_range on same range.
        let (u_lease, u_used) = uma_pool.take(&factory).unwrap();
        assert!(!u_used);
        assert_eq!(ALL_OBJECTS.with(|a| a.borrow().len()) - before, 2);
        assert_eq!(win_u.lock().calls.load(Ordering::Relaxed), 2);
        let u_va = u_lease.descriptor.va;
        drop(u_lease);
        let (u_recycled, u_used2) = uma_pool.take(&factory).unwrap();
        assert!(u_used2);
        assert_eq!(u_recycled.descriptor.va, u_va);

        // 2) PbRecordPool: same guarantees for reserve/UniqueArc OOM, partial alloc, sync_range,
        // and preserving next_pages_slot across retries.
        let pb_pool = PbRecordPool::new().unwrap();
        let before_pb = ALL_OBJECTS.with(|a| a.borrow().len());
        crate::FAIL_KVEC_RESERVE.with(|f| f.set(true));
        assert_eq!(pb_pool.take(&factory).err(), Some(ENOMEM));
        assert_eq!(ALL_OBJECTS.with(|a| a.borrow().len()), before_pb);
        assert_eq!(pb_pool.inner.lock().next_pages_slot, 0);
        crate::FAIL_UNIQUE_ARC_UNINIT.with(|c| c.set(1));
        assert_eq!(pb_pool.take(&factory).err(), Some(ENOMEM));
        assert_eq!(ALL_OBJECTS.with(|a| a.borrow().len()), before_pb);
        crate::FAIL_UNIQUE_ARC_UNINIT.with(|c| c.set(2));
        assert_eq!(pb_pool.take(&factory).err(), Some(ENOMEM));
        assert_eq!(ALL_OBJECTS.with(|a| a.borrow().len()), before_pb);

        let win_p = sync::Arc::new(sync::Mutex::new(Window::new()), GFP_KERNEL).unwrap();
        win_p.lock().fail_once.store(true, Ordering::Release);
        NEXT_PERSISTENT_WINDOW.with(|nw| *nw.borrow_mut() = Some(win_p.clone()));
        FAIL_FW_ALLOC.with(|c| c.set(4));
        assert_eq!(pb_pool.take(&factory).err(), Some(ENOMEM));
        assert_eq!(ALL_OBJECTS.with(|a| a.borrow().len()) - before_pb, 3);
        assert_eq!(pb_pool.inner.lock().next_pages_slot, 0, "failed mid-set alloc must not burn DYNAMIC slot");
        assert_eq!(pb_pool.take(&factory).err(), Some(EIO));
        assert_eq!(ALL_OBJECTS.with(|a| a.borrow().len()) - before_pb, 4);
        assert_eq!(win_p.lock().calls.load(Ordering::Relaxed), 1);
        assert_eq!(pb_pool.inner.lock().next_pages_slot, 0, "failed finish_private must not burn DYNAMIC slot");
        crate::FAIL_UNIQUE_ARC_UNINIT.with(|c| c.set(1));
        assert_eq!(pb_pool.take(&factory).err(), Some(ENOMEM));
        let (p_lease, p_used) = pb_pool.take(&factory).unwrap();
        assert!(!p_used);
        assert_eq!(ALL_OBJECTS.with(|a| a.borrow().len()) - before_pb, 4);
        assert_eq!(win_p.lock().calls.load(Ordering::Relaxed), 2);
        assert_eq!(pb_pool.inner.lock().next_pages_slot, 1);
        assert_eq!(p_lease.pages_gpu, g16::hw::client::DYNAMIC.start);
        let p_va = p_lease.cached_records.va;
        drop(p_lease);
        let (p_recycled, p_used2) = pb_pool.take(&factory).unwrap();
        assert!(p_used2);
        assert_eq!(p_recycled.cached_records.va, p_va);
    }

    #[test]fn render_uma_and_pb_pools_idle_lease_oom_never_double_releases(){
        use g16::resources::{PbRecordPool, RenderUmaPool};

        let factory = g16::object::Factory;

        // 1) RenderUmaPool: OOM while taking an idle entry must never release the entry twice
        // or clobber a concurrent caller's claim on the same firmware record set.
        let uma_pool = RenderUmaPool::new().unwrap();
        let (u0, used0) = uma_pool.take(&factory).unwrap();
        assert!(!used0);
        let u0_va = u0.descriptor.va;
        drop(u0);

        let concurrent_u: std::sync::Arc<std::sync::Mutex<Option<sync::Arc<g16::resources::RenderUmaLease>>>> =
            std::sync::Arc::new(std::sync::Mutex::new(None));
        {
            let pool_hook = uma_pool.clone();
            let slot_hook = concurrent_u.clone();
            crate::ON_ARC_NEW_OOM.with(|h| {
                *h.borrow_mut() = Some(Box::new(move || {
                    let (lease, reused) = pool_hook.take(&g16::object::Factory).unwrap();
                    assert!(reused);
                    *slot_hook.lock().unwrap() = Some(lease);
                }));
            });
        }
        crate::FAIL_ARC_NEW.with(|f| f.set(true));
        crate::FAIL_UNIQUE_ARC_UNINIT.with(|c| c.set(1));
        assert_eq!(uma_pool.take(&factory).err(), Some(ENOMEM));
        crate::FAIL_ARC_NEW.with(|f| f.set(false));
        crate::FAIL_UNIQUE_ARC_UNINIT.with(|c| c.set(0));
        crate::ON_ARC_NEW_OOM.with(|h| *h.borrow_mut() = None);

        // If the OOM dropped a live Lease and the hook claimed u0, a second take must NEVER
        // receive u0_va again; if OOM failed before claiming, the next take gets u0_va once
        // and a concurrent second take gets a distinct VA.
        let live_u = concurrent_u.lock().unwrap().take().unwrap_or_else(|| {
            let (lease, reused) = uma_pool.take(&factory).unwrap();
            assert!(reused);
            lease
        });
        assert_eq!(live_u.descriptor.va, u0_va);
        let (other_u, other_used) = uma_pool.take(&factory).unwrap();
        assert!(!other_used);
        assert_ne!(other_u.descriptor.va, live_u.descriptor.va, "idle OOM must never allow two live owners of the same RenderUmaRecordSet");
        drop(other_u);
        drop(live_u);

        // 2) PbRecordPool: same double-release race test on idle entry reuse OOM.
        let pb_pool = PbRecordPool::new().unwrap();
        let (p0, pused0) = pb_pool.take(&factory).unwrap();
        assert!(!pused0);
        let p0_va = p0.cached_records.va;
        drop(p0);

        let concurrent_p: std::sync::Arc<std::sync::Mutex<Option<sync::Arc<g16::resources::PbRecordLease>>>> =
            std::sync::Arc::new(std::sync::Mutex::new(None));
        {
            let pool_hook = pb_pool.clone();
            let slot_hook = concurrent_p.clone();
            crate::ON_ARC_NEW_OOM.with(|h| {
                *h.borrow_mut() = Some(Box::new(move || {
                    let (lease, reused) = pool_hook.take(&g16::object::Factory).unwrap();
                    assert!(reused);
                    *slot_hook.lock().unwrap() = Some(lease);
                }));
            });
        }
        crate::FAIL_ARC_NEW.with(|f| f.set(true));
        crate::FAIL_UNIQUE_ARC_UNINIT.with(|c| c.set(1));
        assert_eq!(pb_pool.take(&factory).err(), Some(ENOMEM));
        crate::FAIL_ARC_NEW.with(|f| f.set(false));
        crate::FAIL_UNIQUE_ARC_UNINIT.with(|c| c.set(0));
        crate::ON_ARC_NEW_OOM.with(|h| *h.borrow_mut() = None);

        let live_p = concurrent_p.lock().unwrap().take().unwrap_or_else(|| {
            let (lease, reused) = pb_pool.take(&factory).unwrap();
            assert!(reused);
            lease
        });
        assert_eq!(live_p.cached_records.va, p0_va);
        let (other_p, other_pused) = pb_pool.take(&factory).unwrap();
        assert!(!other_pused);
        assert_ne!(other_p.cached_records.va, live_p.cached_records.va, "idle OOM must never allow two live owners of the same PbRecordSet");
    }

    mod compute_cmds_retry {
        use crate::*;
        use crate::sync::{Arc, Mutex};
        use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
        use crate::g16::object::{FwObject, Objects, Window};
        use crate::g16::slots::UnitCmds;
        pub(super) mod hw {
            pub(crate) use crate::g16::hw::sizes;
        }
        pub struct Factory {
            window: Arc<Mutex<Window>>,
            persistent_calls: AtomicUsize,
        }
        impl Factory {
            pub fn persistent_objects(&self) -> Objects {
                self.persistent_calls.fetch_add(1, Ordering::Relaxed);
                Objects::with_window(true, self.window.clone())
            }
        }
        __PERSISTENT_UNIT_CMDS__
        __PERSISTENT_UMA_RECORDS__
        __COMPUTE_CMDS_STRUCT__
        impl ComputeCmds {
            pub(crate) fn new() -> Result<Arc<Self>> {
                Arc::new(
                    Self {
                        sets: Mutex::new([const { None }; hw::sizes::COMPUTE_UNITS]),
                        uma: Mutex::new([const { None }; hw::sizes::COMPUTE_UMA_SLOTS]),
                    },
                    GFP_KERNEL,
                )
            }
            __COMPUTE_CMDS_GET__
            __COMPUTE_UMA_RECORDS_GET__
        }
        #[test]
        fn failed_finish_private_retries_sync_and_failed_kbox_skips_persistent_objects() {
            let window = Arc::new(Mutex::new(Window::new()), GFP_KERNEL).unwrap();
            window.lock().fail_once.store(true, Ordering::Release);
            let factory = Factory {
                window: window.clone(),
                persistent_calls: AtomicUsize::new(0),
            };
            let cmds = ComputeCmds::new().unwrap();

            // KBox::new_uninit OOM must fail before calling factory.persistent_objects().
            crate::FAIL_KBOX_UNINIT.with(|f| f.set(true));
            assert_eq!(cmds.get(&factory, 0).err(), Some(ENOMEM));
            assert_eq!(factory.persistent_calls.load(Ordering::Relaxed), 0);

            // First real call allocates work/seq/barrier (3 objects) and fails sync_range once.
            let before = crate::g16::object::ALL_OBJECTS.with(|a| a.borrow().len());
            assert_eq!(cmds.get(&factory, 0).err(), Some(EIO));
            assert_eq!(factory.persistent_calls.load(Ordering::Relaxed), 1);
            assert_eq!(crate::g16::object::ALL_OBJECTS.with(|a| a.borrow().len()) - before, 3);
            assert_eq!(window.lock().calls.load(Ordering::Relaxed), 1);

            // Retry must NOT re-allocate work/seq/barrier AND MUST retry sync_range on the
            // preserved pending range before marking finished = true.
            let first = cmds.get(&factory, 0).unwrap();
            assert_eq!(factory.persistent_calls.load(Ordering::Relaxed), 1);
            assert_eq!(crate::g16::object::ALL_OBJECTS.with(|a| a.borrow().len()) - before, 3);
            assert_eq!(window.lock().calls.load(Ordering::Relaxed), 2);
            {
                let w = window.lock();
                let ranges = w.ranges.lock().unwrap();
                assert_eq!(ranges.len(), 2);
                assert_eq!(ranges[0], ranges[1]);
            }

            // Third call hits finished fast-path without calling sync_range again.
            let second = cmds.get(&factory, 0).unwrap();
            assert_eq!(window.lock().calls.load(Ordering::Relaxed), 2);
            assert!(Arc::ptr_eq(&first.work, &second.work));
            assert!(Arc::ptr_eq(&first.seq, &second.seq));
            assert!(Arc::ptr_eq(&first.barrier, &second.barrier));
        }

        #[test]
        fn uma_records_allocate_once_per_slot_and_retry_a_failed_finish() {
            let window = Arc::new(Mutex::new(Window::new()), GFP_KERNEL).unwrap();
            window.lock().fail_once.store(true, Ordering::Release);
            let factory = Factory { window: window.clone(), persistent_calls: AtomicUsize::new(0) };
            let cmds = ComputeCmds::new().unwrap();
            crate::FAIL_KBOX_UNINIT.with(|f| f.set(true));
            assert_eq!(cmds.uma_records(&factory, 3).err(), Some(ENOMEM));
            assert_eq!(factory.persistent_calls.load(Ordering::Relaxed), 0);
            let before = crate::g16::object::ALL_OBJECTS.with(|a| a.borrow().len());
            assert_eq!(cmds.uma_records(&factory, 3).err(), Some(EIO));
            assert_eq!(crate::g16::object::ALL_OBJECTS.with(|a| a.borrow().len()) - before, 2);
            let first = cmds.uma_records(&factory, 3).unwrap();
            assert_eq!(crate::g16::object::ALL_OBJECTS.with(|a| a.borrow().len()) - before, 2, "retry maps nothing new");
            assert_eq!(window.lock().calls.load(Ordering::Relaxed), 2);
            let again = cmds.uma_records(&factory, 3).unwrap();
            assert_eq!(window.lock().calls.load(Ordering::Relaxed), 2);
            for (a, b) in first.iter().zip(again.iter()) { assert!(Arc::ptr_eq(a, b)); }
            for r in &first {
                assert_eq!(r.class, crate::g16::object::Class::FwCoherent);
                assert_eq!(r.size, crate::g16::fw::work::compute::DESCRIPTOR_SIZE);
                assert!(r.gva.is_none(), "firmware-only record");
            }
            assert_ne!(first[0].va & !0x3fff, first[1].va & !0x3fff, "each record alone on its page");
            let other = cmds.uma_records(&factory, 4).unwrap();
            assert!(!Arc::ptr_eq(&other[0], &first[0]));
            assert_eq!(factory.persistent_calls.load(Ordering::Relaxed), 2);
            assert_eq!(cmds.uma_records(&factory, hw::sizes::COMPUTE_UMA_SLOTS).err(), Some(EINVAL));
        }
    }

    #[test]
    fn compute_uma_slot_occupancy_avoids_live_collisions_and_shares_above_capacity() {
        use core::sync::atomic::{AtomicU32, Ordering};
        use g16::hw::sizes::COMPUTE_UMA_SLOTS;
        use g16::resources::{pick_compute_uma_slot, ComputeUmaOccupancy};

        let users = sync::Arc::new(
            [const { AtomicU32::new(0) }; COMPUTE_UMA_SLOTS],
            0,
        )
        .unwrap();
        let next = AtomicU32::new(0);

        // Long-lived VM #0 (e.g. compositor) acquires slot 0.
        let s0 = pick_compute_uma_slot(
            next.fetch_add(1, Ordering::Relaxed) as usize,
            0,
            &users,
        )
        .unwrap();
        assert_eq!(s0, 0);
        let vm0_occ = ComputeUmaOccupancy::acquire(&users, s0);

        // Churn 2 * COMPUTE_UMA_SLOTS short-lived VMs: none may collide with live VM #0
        // because free unquarantined slots are always preferred over occupied slots.
        for _ in 0..(2 * COMPUTE_UMA_SLOTS) {
            let start = next.fetch_add(1, Ordering::Relaxed) as usize;
            let slot = pick_compute_uma_slot(start, 0, &users).unwrap();
            assert_ne!(slot, s0, "short-lived VM must not share with live VM #0");
            let occ = ComputeUmaOccupancy::acquire(&users, slot);
            assert_eq!(users[slot].load(Ordering::Acquire), 1);
            drop(occ);
            assert_eq!(users[slot].load(Ordering::Acquire), 0);
        }

        // Open COMPUTE_UMA_SLOTS - 1 more live VMs concurrently so all slots are held once.
        let mut live_occs = vec![vm0_occ];
        for _ in 1..COMPUTE_UMA_SLOTS {
            let start = next.fetch_add(1, Ordering::Relaxed) as usize;
            let slot = pick_compute_uma_slot(start, 0, &users).unwrap();
            assert_eq!(users[slot].load(Ordering::Acquire), 0);
            live_occs.push(ComputeUmaOccupancy::acquire(&users, slot));
        }
        assert!(users.iter().all(|u| u.load(Ordering::Acquire) == 1));

        // 33rd and 34th concurrent live VMs share least-loaded healthy slots evenly (1 -> 2),
        // never piling onto a slot with 2 users while any slot still has 1.
        let s33 = pick_compute_uma_slot(
            next.fetch_add(1, Ordering::Relaxed) as usize,
            0,
            &users,
        )
        .unwrap();
        let occ33 = ComputeUmaOccupancy::acquire(&users, s33);
        assert_eq!(users[s33].load(Ordering::Acquire), 2);
        let s34 = pick_compute_uma_slot(s33, 0, &users).unwrap();
        assert_ne!(s34, s33, "34th VM must pick a 1-user slot instead of 2-user slot");
        let occ34 = ComputeUmaOccupancy::acquire(&users, s34);
        assert_eq!(users[s34].load(Ordering::Acquire), 2);

        // Quarantining all COMPUTE_UMA_SLOTS returns EIO.
        let all_mask = u32::MAX >> (32 - COMPUTE_UMA_SLOTS);
        assert_eq!(pick_compute_uma_slot(0, all_mask, &users), Err(EIO));

        drop(occ34);
        drop(occ33);
        drop(live_occs);
        assert!(users.iter().all(|u| u.load(Ordering::Acquire) == 0));
    }

    #[test]
    fn shared_compute_uma_quarantine_pins_aborted_pool_and_migrates_sharing_vms() {
        use core::sync::atomic::{AtomicU32, Ordering};
        use g16::hw::sizes::{COMPUTE_UMA_SLOTS, COMPUTE_UNITS};
        use g16::resources::{
            pick_compute_uma_slot, ComputeArena, ComputeUmaOccupancy, SharedComputeUma,
        };
        use g16::slots::ComputeSlot;

        let factory = g16::object::Factory;
        let users = sync::Arc::new(
            [const { AtomicU32::new(0) }; COMPUTE_UMA_SLOTS],
            0,
        )
        .unwrap();
        let mut s = Slots::new().unwrap();

        // Simulate 33+ concurrent VMs: VM A (slot 0) and innocent VM B both hold slot 0.
        let vm_a = vm(2001);
        let vm_b = vm(2002);
        let (bind_a, live_a, _) = g16::vm::test_live_token();
        let (bind_b, live_b, _) = g16::vm::test_live_token();
        let occ_a = ComputeUmaOccupancy::acquire(&users, 0);
        let occ_b = ComputeUmaOccupancy::acquire(&users, 0);
        assert_eq!(users[0].load(Ordering::Acquire), 2);

        let uma_a = SharedComputeUma::new(&factory, &bind_a, &vm_a.vm, &live_a, 0, 0, g16::hw::sizes::BASE_COMPUTE_SEEDS).unwrap();
        let uma_b0 = SharedComputeUma::new(&factory, &bind_b, &vm_b.vm, &live_b, 0, 0, g16::hw::sizes::BASE_COMPUTE_SEEDS).unwrap();
        let lease_a = uma_a.uma_lease.clone();
        drop(bind_a);

        let mut oa = Objects::new();
        let mut units_a = KVec::new();
        for k in 0..COMPUTE_UNITS {
            units_a
                .push(
                    ComputeSlot::new_shared_in(
                        &mut oa,
                        &g16::object::Factory,
                        k as u64,
                        &g16::object::test_unit_cmds(k as u64),
                    )
                    .unwrap(),
                    0,
                )
                .unwrap();
        }
        let prep_a = ComputeArena {
            compute: units_a,
            render: None,
            hw_slots: None,
            shared_uma: Some(uma_a.clone()),
        };

        let mut ob = Objects::new();
        let mut units_b = KVec::new();
        for k in 0..COMPUTE_UNITS {
            units_b
                .push(
                    ComputeSlot::new_shared_in(
                        &mut ob,
                        &g16::object::Factory,
                        k as u64,
                        &g16::object::test_unit_cmds(k as u64),
                    )
                    .unwrap(),
                    0,
                )
                .unwrap();
        }
        let mut prep_b = ComputeArena {
            compute: units_b,
            render: None,
            hw_slots: None,
            shared_uma: Some(uma_b0.clone()),
        };

        // Innocent VM B runs and retires cleanly on unit 1 using slot 0 first.
        let mut cb0 = Claims::new();
        let kb0 = s
            .claim_compute_for(&prep_b, &mut cb0, Some(vm_b.id))
            .unwrap()
            .unwrap();
        s.hold_compute_slot(kb0, &vm_b, &prep_b).unwrap();
        s.publish(&mut cb0).unwrap();
        s.retire(&mut cb0).unwrap();
        // Normal retirement drops pending_shared_uma (prep_b + local uma_b0 = 2).
        assert_eq!(sync::Arc::strong_count(&uma_b0), 2);

        // VM A claims unit, publishes, and hangs -> quarantine kills slot 0.
        let mut ca = Claims::new();
        let ka = s
            .claim_compute_for(&prep_a, &mut ca, Some(vm_a.id))
            .unwrap()
            .unwrap();
        s.hold_compute_slot(ka, &vm_a, &prep_a).unwrap();
        s.publish(&mut ca).unwrap();
        s.quarantine(&mut ca);
        let qmask = s.quarantined_compute_uma_mask();
        assert_eq!(qmask, 1u32 << 0);
        assert!(s.compute_uma_quarantined(1u32 << 0));
        assert!(!s.compute_exhausted_in_mask(prep_b.compute_slot_mask().unwrap()));

        // Aborted VM A closes: quarantine must pin both its SharedComputeUma pool and FwLease.
        drop(prep_a);
        drop(occ_a);
        vm_a.vm.close();
        let _ = s.reclaim_closed();
        assert_eq!(sync::Arc::strong_count(&uma_a), 2, "quarantined pool stays mapped");
        assert_eq!(sync::Arc::strong_count(&lease_a), 3, "quarantined FwLease stays mapped");

        // Innocent VM B sees slot 0 quarantined, migrates to fresh unquarantined slot s2 at
        // pool_va_idx = 1 (disjoint from pool_va_idx = 0 and from ComputeSlot records).
        let s2 = pick_compute_uma_slot(0, qmask, &users).unwrap();
        assert_ne!(s2, 0);
        assert!(!s.compute_uma_quarantined(1u32 << s2));
        let uma_b1 =
            SharedComputeUma::new(&factory, &bind_b, &vm_b.vm, &live_b, s2, 1, g16::hw::sizes::BASE_COMPUTE_SEEDS).unwrap();
        assert_ne!(uma_b1.pool.gva, uma_b0.pool.gva);
        assert_ne!(uma_b1.pool_state.gva, uma_b0.pool_state.gva);
        assert_ne!(uma_b1.page_list.gva, uma_b0.page_list.gva);
        let occ_b1 = ComputeUmaOccupancy::acquire(&users, s2);
        drop(occ_b);
        assert_eq!(users[0].load(Ordering::Acquire), 0);
        assert_eq!(users[s2].load(Ordering::Acquire), 1);

        // VM B swaps only its shared_uma (keeping existing ComputeSlots) and runs cleanly.
        prep_b.shared_uma = Some(uma_b1.clone());
        let mut cb1 = Claims::new();
        let kb1 = s
            .claim_compute_for(&prep_b, &mut cb1, Some(vm_b.id))
            .unwrap()
            .unwrap();
        assert!(
            s.compute_needs_full_work(kb1),
            "migrating to a fresh UMA slot must force a full work write"
        );
        s.hold_compute_slot(kb1, &vm_b, &prep_b).unwrap();
        s.publish(&mut cb1).unwrap();
        s.retire(&mut cb1).unwrap();
        let lease_b1 = uma_b1.uma_lease.clone();
        // Exhausting pool_va_idx >= COMPUTE_UMA_WINDOWS returns EIO.
        assert!(
            SharedComputeUma::new(
                &factory,
                &bind_b,
                &vm_b.vm,
                &live_b,
                s2,
                g16::hw::sizes::COMPUTE_UMA_WINDOWS,
                g16::hw::sizes::BASE_COMPUTE_SEEDS,
            )
            .is_err()
        );
        drop(bind_b);
        drop(prep_b);
        drop(uma_b1);
        drop(uma_b0);
        drop(occ_b1);
        assert_eq!(users[s2].load(Ordering::Acquire), 0);
        assert_eq!(sync::Arc::strong_count(&lease_b1), 2, "retired FwLease retained");
        drop(s);
        drop(uma_a);
    }

    // Compute UMA residency (slots.rs `bind_compute_uma`): the 26B123 firmware binds a manager by
    // loading its record only, never writes a displaced binding back, and saves a manager (copying
    // the hardware cursors into its record) only at a completion with COMPLETED == *counter. The
    // counter is the submission count, so a drained manager is saved and unbound.
    mod uma_residency {
        use super::*;
        use std::sync::atomic::{AtomicU32, Ordering};
        use g16::fw::graph::manager;
        use g16::resources::SharedComputeUma;
        type Uma = sync::Arc<SharedComputeUma>;
        pub(super) fn rd64(o: &g16::object::FwObject, off: usize) -> u64 {
            let d = o.snapshot();
            u64::from_le_bytes(d[o.offset + off..o.offset + off + 8].try_into().unwrap())
        }
        fn writes(o: &g16::object::FwObject) -> usize {
            o.write_bytes.load(Ordering::Relaxed)
        }
        // Host writes to a manager's slot records, freelist and pool rows.
        fn uma_writes(u: &SharedComputeUma) -> usize {
            u.records.iter().map(|r| writes(r)).sum::<usize>() + writes(&u.pool_state) + writes(&u.page_list)
        }
        fn new_uma(id: u64, slot: usize) -> (Uma, sync::Arc<g16::vm::VmState>, crate::mmu::VmBind, sync::Arc<g16::vm::LiveToken>) {
            let v = vm(id);
            let (bind, live, _) = g16::vm::test_live_token();
            let u = SharedComputeUma::new(&g16::object::Factory, &bind, &v.vm, &live, slot, 0, g16::hw::sizes::BASE_COMPUTE_SEEDS).unwrap();
            (u, v, bind, live)
        }
        // prefix_compute + the publication closure (counter at the submissions) +
        // note_compute_uma_published.
        pub(super) fn publish(s: &mut Slots, u: &Uma, count: u32) -> Option<Claims> {
            let rec = s.bind_compute_uma(u).unwrap()?;
            let mut c = Claims::new();
            c.uma_rec = rec as u8;
            c.uma_slot = u.uma_slot_idx as u8;
            let sub = u.submitted.load(Ordering::Acquire).checked_add(u64::from(count)).unwrap();
            u.submitted.store(sub, Ordering::Release);
            u.counter.w64(0, sub).unwrap();
            s.note_compute_uma_published(&c, u, count);
            Some(c)
        }
        // poll::retire_oldest; whether that drained the manager.
        pub(super) fn retire(s: &mut Slots, u: &SharedComputeUma, c: &Claims, count: u32) -> bool {
            s.retire_compute_uma(c, u, count);
            u.outstanding() == 0
        }
        // The record the host built for `u` before publishing `published` commands: the manager
        // image with the cursors at their seed and COMPLETED at the earlier submissions.
        fn assert_rebuilt(u: &SharedComputeUma, rec: usize, published: u64) {
            let r = &u.records[rec];
            let mut want = g16::fw::buffer::compute_uma_manager_image(
                r.va, u.uma_slot, u.pool_state.gva.unwrap(), u.page_list.gva.unwrap(), u.counter.va,
                u.seeds, g16::rt::freelist_records(u.seeds),
            );
            want[manager::COMPLETED..manager::COMPLETED + 8]
                .copy_from_slice(&(u.submitted.load(Ordering::Acquire) - published).to_le_bytes());
            let d = r.snapshot();
            assert_eq!(&d[r.offset..r.offset + manager::SIZE], &want[..]);
            let w = |o: usize| u32::from_le_bytes(d[r.offset + o..r.offset + o + 4].try_into().unwrap());
            assert_eq!((w(0x20), w(0x24), w(0x28), w(0x2c)), (0, u.seeds, 0, u.seeds));
        }
        // Freelist seed pattern and pool rows as `init_uma_pool` writes them.
        fn assert_seeded(u: &SharedComputeUma) {
            let pool = u.pool.gva.unwrap();
            for i in [0usize, 1, 63, 64, u.seeds as usize - 1] {
                assert_eq!(rd64(&u.pool_state, i * 8), pool + i as u64 * 0x1000, "freelist seed {i}");
            }
            assert_eq!(rd64(&u.page_list, 0), (1u64 << 61) | pool);
        }
        // What the hardware leaves in a manager's freelist ring after `returns` pages came back
        // since its record was built (slots.rs `uma_seed_intact`): taking a page reads its
        // record at the head; returning one writes the record at the tail, from record `seeds`
        // upwards, wrapping at the record count into the seed. Pages come back in another order
        // than they went out. Its hardware cursors are ahead of its record.
        fn run_on_gpu(u: &SharedComputeUma, returns: usize) {
            let records = g16::rt::freelist_records(u.seeds) as usize;
            let pool = u.pool.gva.unwrap();
            for i in 0..returns {
                let page = (i * 7 + 3) % u.seeds as usize;
                let at = (u.seeds as usize + i) % records;
                u.pool_state.w64(at * 8, pool + page as u64 * 0x1000).unwrap();
            }
        }
        // Returns past the end of the ring, `into` records into the seed.
        fn wrap_on_gpu(u: &SharedComputeUma, into: usize) {
            run_on_gpu(u, (g16::rt::freelist_records(u.seeds) - u.seeds) as usize + into);
        }
        fn record_writes(u: &SharedComputeUma) -> usize {
            u.records.iter().map(|r| writes(r)).sum()
        }

        // T6031: one 128 MiB pool per VM in 64 rows, a 0x80000-record (4 MiB) freelist whose
        // seed is checked at its last record, and 512 row words; the pool table after the
        // freelist in the first large window. The G15C work's pool words (+0x873, +0x87b:
        // 0x31cc000, 0x2308000) exceed the 32 MiB pool and not this one.
        #[test]
        fn t6031_shared_manager_has_a_128_mib_pool() {
            use g16::hw::{client, sizes};
            let seeds = sizes::T6031_COMPUTE_SEEDS;
            let v = vm(3201);
            let (bind, live, _) = g16::vm::test_live_token();
            let a = SharedComputeUma::new(&g16::object::Factory, &bind, &v.vm, &live, 7, 0, seeds).unwrap();
            let pool = client::large_compute_pool(0);
            assert_eq!(a.seeds, 32768);
            assert_eq!((a.pool.gva, a.pool.size), (Some(pool), 128 << 20));
            assert_eq!((a.pool_state.gva, a.pool_state.size), (Some(pool + (128 << 20)), 4 << 20));
            assert_eq!(a.page_list.gva, Some(pool + (132 << 20)));
            assert!([0x31cc000u64, 0x2308000].iter().all(|&w| w > sizes::POOL_BYTES && w <= a.pool.size as u64));
            for i in 0..64 {
                assert_eq!(rd64(&a.page_list, i * 0x40), (1u64 << 61) | (pool + i as u64 * 0x200000));
            }
            assert_eq!(rd64(&a.page_list, 64 * 0x40), 0, "64 rows");
            assert_seeded(&a);
            let last = (0x80000 - 1) * 8;
            assert_eq!(rd64(&a.pool_state, last), 0);
            let mut s = Slots::new().unwrap();
            let ca = publish(&mut s, &a, 4).unwrap();
            assert_rebuilt(&a, ca.uma_rec as usize, 4);
            let r = &a.records[ca.uma_rec as usize];
            let w = |o: usize| rd64(r, o) as u32;
            assert_eq!((w(0x1c), w(0x24), w(0x2c), w(manager::ROW_WORDS)), (0x80000, 32768, 32768, 512));
            // Returns past the end of the 0x80000 records: after a displacement the freelist
            // is reseeded and its last record cleared.
            wrap_on_gpu(&a, 3);
            assert!(retire(&mut s, &a, &ca, 4));
            let (b, _vb, _bb, _lb) = new_uma(3202, 7);
            let cb = publish(&mut s, &b, 1).unwrap();
            assert!(retire(&mut s, &b, &cb, 1));
            let before = writes(&a.pool_state);
            let ca2 = publish(&mut s, &a, 1).unwrap();
            assert_rebuilt(&a, ca2.uma_rec as usize, 1);
            assert_seeded(&a);
            assert_eq!(writes(&a.pool_state) - before, 32768 * 8 + 8, "whole freelist reseeded");
            assert_eq!(rd64(&a.pool_state, last), 0);
            assert!(retire(&mut s, &a, &ca2, 1));
            // Returns short of the last record: the seed is trusted, nothing reseeded.
            run_on_gpu(&a, 1000);
            let cb2 = publish(&mut s, &b, 1).unwrap();
            assert!(retire(&mut s, &b, &cb2, 1));
            let before = writes(&a.pool_state);
            let ca3 = publish(&mut s, &a, 1).unwrap();
            assert_rebuilt(&a, ca3.uma_rec as usize, 1);
            assert_eq!(writes(&a.pool_state), before, "no freelist record written");
            assert!(retire(&mut s, &a, &ca3, 1));
            // Six large windows; the seventh does not exist.
            assert!(SharedComputeUma::new(&g16::object::Factory, &bind, &v.vm, &live, 8, sizes::LARGE_COMPUTE_UMA_WINDOWS, seeds).is_err());
            drop(a);
            drop(bind);
            drop(live);
        }

        // A large placement is only a VM's shared compute pool: render allocators and compute
        // units refuse it, and it must hold more than the base seeds in whole rows that fit
        // its window.
        #[test]
        fn large_placement_is_refused_outside_the_shared_compute_pool() {
            use g16::slots::Placement;
            let seeds = g16::hw::sizes::T6031_COMPUTE_SEEDS;
            let large = Placement::Large { seeds };
            assert_eq!(Placement::shared_compute(seeds), large);
            assert_eq!(Placement::shared_compute(g16::hw::sizes::BASE_COMPUTE_SEEDS), Placement::Base);
            assert_eq!(large.check(), Ok(()));
            for bad in [8192, 32768 + 256, 34816] {
                assert_eq!(Placement::Large { seeds: bad }.check(), Err(E2BIG), "{bad}");
            }
            let mut o = Objects::new();
            let pools = PoolSet::new(&mut o, &g16::object::Factory).unwrap();
            for local in 0..g16::hw::sizes::MAX_VM_PB_SLOTS as u64 {
                assert!(g16::pools::Allocator::new_at(&mut o, &g16::object::Factory, local, local as u32, pools.heap(), large).is_err());
            }
            let cmds = g16::object::test_unit_cmds(2);
            assert!(g16::slots::ComputeSlot::new_in(&mut o, &g16::object::Factory, 2, 2, large, &cmds).is_err());
        }

        // Every shared compute UMA window of a VM, 26 of 32 MiB or six large ones of the T6031,
        // stays clear of the compute units' records, the SCS compute units, the render
        // allocators and pass slots, and of each other.
        #[test]
        fn shared_compute_uma_windows_are_disjoint_for_both_pool_sizes() {
            use g16::hw::{client, sizes};
            use g16::object::Class;
            for (seeds, windows) in [(sizes::BASE_COMPUTE_SEEDS, 26), (sizes::T6031_COMPUTE_SEEDS, 6)] {
                assert_eq!(sizes::compute_uma_windows(seeds), windows);
                let mut o = Objects::new();
                let pools = PoolSet::new(&mut o, &g16::object::Factory).unwrap();
                for idx in 0..sizes::EXT_PB_SLOTS {
                    let local = (sizes::BASE_PB_SLOTS + idx) as u64;
                    let hw_slot = (sizes::WARM_PB_SLOTS + idx) as u32;
                    g16::pools::Allocator::new_at(&mut o, &g16::object::Factory, local, hw_slot, pools.heap(), g16::slots::Placement::Base).unwrap();
                }
                for k in 0..sizes::RENDER_SLOTS as u64 {
                    g16::slots::PassSlot::new(&mut o, k, 1, &g16::object::test_cmds(k), 0).unwrap();
                }
                // Each unit's records, with the largest (four-cluster) context store.
                for k in 0..sizes::COMPUTE_UNITS as u64 {
                    for (va, size) in [(client::compute_preempt(k), 0x4000), (client::compute_aux(k), 0x4000), (client::compute_context(k), 0x80000)] {
                        g16::graph::alloc(&mut o, size, Class::Shared, g16::graph::Client::nc(va), 0, false).unwrap();
                    }
                }
                for k in 0..sizes::SCS_COMPUTE_UNITS as u64 {
                    let scs = g16::slots::Placement::Scs { seeds: g16::rt::MAX_SCS_SEEDS };
                    g16::slots::ComputeSlot::new_in(&mut o, &g16::object::Factory, k, k as u32, scs, &g16::object::test_unit_cmds(k)).unwrap();
                }
                let v = vm(3300 + seeds as u64);
                let (bind, live, _) = g16::vm::test_live_token();
                let umas: Vec<_> = (0..windows)
                    .map(|w| SharedComputeUma::new(&g16::object::Factory, &bind, &v.vm, &live, w % sizes::COMPUTE_UMA_SLOTS, w, seeds).unwrap())
                    .collect();
                assert!(SharedComputeUma::new(&g16::object::Factory, &bind, &v.vm, &live, 0, windows, seeds).is_err());
                let mut aliases = Vec::new();
                let objects = o.objects.iter().map(|a| &**a).chain(umas.iter().flat_map(|u| [&*u.pool, &*u.pool_state, &*u.page_list]));
                for a in objects {
                    if let Some(g) = a.gva {
                        let base = g - a.offset as u64;
                        assert!(base >= client::CLIENT_APERTURE.start && base + a.mapped as u64 <= client::CLIENT_APERTURE.end);
                        aliases.push((base, base + a.mapped as u64));
                    }
                }
                for u in &umas {
                    assert_eq!(u.seeds, seeds);
                    let end = u.page_list.gva.unwrap() + 0x4000;
                    assert!(end <= client::EXT_COMPUTE_REC_BASE, "{seeds}: {end:#x}");
                    assert!(u.pool.gva.unwrap() >= client::DYNAMIC.end || end <= client::DYNAMIC.start);
                }
                aliases.sort();
                for w in aliases.windows(2) {
                    assert!(w[0].1 <= w[1].0, "{seeds}: overlap {:x?} {:x?}", w[0], w[1]);
                }
                drop(umas);
                drop(bind);
                drop(live);
            }
        }

        #[test]
        fn return_after_displacement_rebuilds_record() {
            let mut s = Slots::new().unwrap();
            let (a, _va, _ba, _la) = new_uma(3001, 5);
            let (b, _vb, _bb, _lb) = new_uma(3002, 5);
            // A's returns wrap around the ring into the seed.
            let ca = publish(&mut s, &a, 2).unwrap();
            let ra = ca.uma_rec;
            assert_rebuilt(&a, ra as usize, 2);
            assert_eq!(rd64(&a.counter, 0), 2);
            wrap_on_gpu(&a, 64);
            a.page_list.w64(0, 0).unwrap();
            assert!(retire(&mut s, &a, &ca, 2), "drained");
            assert_eq!(rd64(&a.counter, 0), 2, "counter at the submissions");
            // B (a 33rd VM sharing the slot) binds a record the slot table does not name,
            // displacing A's binding: A's cursors are lost with it.
            let cb = publish(&mut s, &b, 1).unwrap();
            assert_ne!(cb.uma_rec, ra, "the record the slot table names is never rewritten");
            assert_rebuilt(&b, cb.uma_rec as usize, 1);
            assert!(retire(&mut s, &b, &cb, 1));
            // A returns: its record and its whole freelist are rebuilt, and the last record of
            // its ring is cleared.
            let before = (writes(&a.pool_state), writes(&a.page_list));
            let ca2 = publish(&mut s, &a, 1).unwrap();
            assert_ne!(ca2.uma_rec, cb.uma_rec, "B's binding keeps its record");
            assert_rebuilt(&a, ca2.uma_rec as usize, 1);
            assert_seeded(&a);
            assert_eq!(writes(&a.pool_state) - before.0, a.seeds as usize * 8 + 8, "whole freelist reseeded");
            assert_eq!(writes(&a.page_list) - before.1, (a.seeds / g16::rt::SEEDS_PER_ROW) as usize * 8, "every pool row");
            assert_eq!(rd64(&a.pool_state, (g16::rt::freelist_records(a.seeds) as usize - 1) * 8), 0);
            assert_eq!(rd64(&a.counter, 0), 3);
            assert!(retire(&mut s, &a, &ca2, 1));
            // B returns after A: rebuilt as well. Its returns stayed short of the end of the
            // ring, so its freelist still holds the seed and only its record and rows are
            // written.
            run_on_gpu(&b, 20);
            let wb = (record_writes(&b), writes(&b.pool_state));
            let cb2 = publish(&mut s, &b, 1).unwrap();
            assert_ne!(cb2.uma_rec, ca2.uma_rec);
            assert_eq!(record_writes(&b) - wb.0, manager::SIZE);
            assert_eq!(writes(&b.pool_state), wb.1, "no freelist record written");
            assert_rebuilt(&b, cb2.uma_rec as usize, 1);
            assert_seeded(&b);
            assert_eq!((s.stats.uma_rebuilds, s.stats.uma_reseeds), (4, 1));
        }

        #[test]
        fn same_manager_returns_without_writes() {
            let mut s = Slots::new().unwrap();
            let (a, _v, _b, _l) = new_uma(3011, 2);
            let c1 = publish(&mut s, &a, 1).unwrap();
            // Overlapping jobs of the bound manager: same record, nothing written.
            let w = uma_writes(&a);
            let c2 = publish(&mut s, &a, 3).unwrap();
            assert_eq!(c2.uma_rec, c1.uma_rec);
            assert_eq!(uma_writes(&a), w);
            assert_eq!(rd64(&a.counter, 0), 4);
            assert!(!retire(&mut s, &a, &c1, 1));
            assert_eq!(rd64(&a.counter, 0), 4, "past COMPLETED while commands run");
            assert!(retire(&mut s, &a, &c2, 3));
            assert_eq!(rd64(&a.counter, 0), 4);
            // Drained and current in this residency generation: one job at a time keeps
            // the record with no host write to the record, freelist or pool rows.
            for n in 0..4u64 {
                let c = publish(&mut s, &a, 1).unwrap();
                assert_eq!(c.uma_rec, c1.uma_rec);
                assert_eq!(rd64(&a.counter, 0), 5 + n);
                assert!(retire(&mut s, &a, &c, 1));
                assert_eq!(rd64(&a.counter, 0), 5 + n);
            }
            assert_eq!(uma_writes(&a), w);
        }

        #[test]
        fn private_unit_displaces_shared_manager_and_waits_for_it() {
            let mut s = Slots::new().unwrap();
            let (a, _v, _b, _l) = new_uma(3021, 7);
            let slot = a.uma_slot_idx;
            let ca = publish(&mut s, &a, 1).unwrap();
            assert!(!s.compute_uma_private_ready(slot), "SCS waits for shared commands in the slot");
            assert!(s.compute_uma_private_ready(slot + 1));
            assert!(retire(&mut s, &a, &ca, 1));
            assert!(s.compute_uma_private_ready(slot));
            // An SCS unit binds its own descriptor in the slot.
            let mut p = Claims::new();
            p.uma_private = 1u32 << slot;
            s.note_private_uma_published(&p);
            assert_eq!(s.bind_compute_uma(&a).unwrap(), None, "shared waits for the private unit");
            s.retire_private_uma(&p);
            run_on_gpu(&a, 40);
            let ca2 = publish(&mut s, &a, 1).unwrap();
            assert_rebuilt(&a, ca2.uma_rec as usize, 1);
            assert_seeded(&a);
            assert!(retire(&mut s, &a, &ca2, 1));
            // Every private unit in between costs the next shared job a rebuild.
            s.note_private_uma_published(&p);
            s.retire_private_uma(&p);
            let w = uma_writes(&a);
            let ca3 = publish(&mut s, &a, 1).unwrap();
            assert!(uma_writes(&a) > w);
            assert_rebuilt(&a, ca3.uma_rec as usize, 1);
        }

        #[test]
        fn invalidation_rebuilds_once_own_commands_retire() {
            let mut s = Slots::new().unwrap();
            let (a, _v, _b, _l) = new_uma(3031, 3);
            let (b, _vb, _bb, _lb) = new_uma(3032, 4);
            assert!(!s.compute_uma_held(), "no idle check until a shared manager is bound");
            let ca = publish(&mut s, &a, 1).unwrap();
            assert!(s.compute_uma_held());
            let cb = publish(&mut s, &b, 1).unwrap();
            assert!(retire(&mut s, &a, &ca, 1));
            assert!(retire(&mut s, &b, &cb, 1));
            assert!(s.compute_uma_held(), "drained managers stay bound");
            assert_eq!((s.stats.uma_rebuilds, s.stats.uma_invalidations), (2, 0), "first records");
            // An idle power-down: no binding is trusted. Each rebuilds in the record the slot
            // table does not name.
            s.invalidate_compute_uma();
            assert!(!s.compute_uma_held());
            assert_eq!(s.stats.uma_invalidations, 1);
            run_on_gpu(&a, 100);
            run_on_gpu(&b, 100);
            let (wa, wb) = (uma_writes(&a), uma_writes(&b));
            let ca2 = publish(&mut s, &a, 1).unwrap();
            let cb2 = publish(&mut s, &b, 1).unwrap();
            assert!(uma_writes(&a) > wa && uma_writes(&b) > wb);
            assert_ne!(ca2.uma_rec, ca.uma_rec);
            assert_ne!(cb2.uma_rec, cb.uma_rec);
            assert_rebuilt(&a, ca2.uma_rec as usize, 1);
            assert_rebuilt(&b, cb2.uma_rec as usize, 1);
            assert_seeded(&a);
            assert_seeded(&b);
            // Invalidated while its own commands run: it waits for them, then rebuilds.
            s.invalidate_compute_uma();
            assert_eq!(s.bind_compute_uma(&a).unwrap(), None);
            assert!(retire(&mut s, &a, &ca2, 1));
            let ca3 = publish(&mut s, &a, 1).unwrap();
            assert_ne!(ca3.uma_rec, ca2.uma_rec);
            assert_rebuilt(&a, ca3.uma_rec as usize, 1);
            assert_eq!((s.stats.uma_rebuilds, s.stats.uma_invalidations), (5, 2));
            // The same generation again: back on the fast path.
            assert!(retire(&mut s, &a, &ca3, 1));
            let w = uma_writes(&a);
            let ca4 = publish(&mut s, &a, 1).unwrap();
            assert_eq!(ca4.uma_rec, ca3.uma_rec);
            assert_eq!(uma_writes(&a), w);
            assert_eq!(s.stats.uma_rebuilds, 5, "the fast path rebuilds nothing");
            assert_eq!(s.stats.uma_reseeds, 0, "no freelist ever wrapped");
        }

        // Each rebuild restarts the cursors at their seed, so the returns between two rebuilds
        // fill the ring from record `seeds` again. As long as they stay short of its last
        // record, a rebuild after an idle invalidation writes the record and the pool rows and
        // no freelist record, however many returns there were in all.
        #[test]
        fn idle_rebuild_of_a_drained_manager_keeps_its_freelist() {
            let mut s = Slots::new().unwrap();
            let (a, _v, _b, _l) = new_uma(3051, 9);
            let past_seed = (g16::rt::freelist_records(a.seeds) - a.seeds) as usize;
            let rows = (a.seeds / g16::rt::SEEDS_PER_ROW) as usize * 8;
            let mut c = publish(&mut s, &a, 1).unwrap();
            for round in 0..4u64 {
                run_on_gpu(&a, past_seed - 1);
                a.page_list.w64(0, 0).unwrap();
                assert!(retire(&mut s, &a, &c, 1));
                s.invalidate_compute_uma();
                let before = (record_writes(&a), writes(&a.pool_state), writes(&a.page_list));
                c = publish(&mut s, &a, 1).unwrap();
                assert_rebuilt(&a, c.uma_rec as usize, 1);
                assert_eq!(record_writes(&a) - before.0, manager::SIZE, "the record");
                assert_eq!(writes(&a.pool_state), before.1, "no freelist record");
                assert_eq!(writes(&a.page_list) - before.2, rows, "the pool rows");
                assert_seeded(&a);
                assert_eq!((s.stats.uma_rebuilds, s.stats.uma_reseeds), (2 + round, 0));
            }
        }

        // Returns that reached the last record of the ring may continue into the seed, and a
        // take that wrote its record would show in the first: the next rebuild reseeds the
        // freelist and clears the last record, and the one after trusts the seed again.
        #[test]
        fn rebuild_reseeds_a_freelist_that_may_have_left_its_seed() {
            let mut s = Slots::new().unwrap();
            let (a, _v, _b, _l) = new_uma(3061, 10);
            let records = g16::rt::freelist_records(a.seeds) as usize;
            let last = (records - 1) * 8;
            let whole = a.seeds as usize * 8;
            let mut c = publish(&mut s, &a, 1).unwrap();
            let cases: [fn(&SharedComputeUma); 3] = [
                // Up to the last record: no proof the next return stays out of the seed.
                |u| run_on_gpu(u, (g16::rt::freelist_records(u.seeds) - u.seeds) as usize),
                // Around the ring and 3 records into the seed.
                |u| wrap_on_gpu(u, 3),
                // A take that wrote the first record.
                |u| u.pool_state.w64(0, 0).unwrap(),
            ];
            for (n, ran) in cases.into_iter().enumerate() {
                ran(&a);
                let cleared = if rd64(&a.pool_state, last) != 0 { 8 } else { 0 };
                assert!(retire(&mut s, &a, &c, 1));
                s.invalidate_compute_uma();
                let w = writes(&a.pool_state);
                c = publish(&mut s, &a, 1).unwrap();
                assert_rebuilt(&a, c.uma_rec as usize, 1);
                assert_eq!(writes(&a.pool_state) - w, whole + cleared, "case {n}");
                assert_eq!(rd64(&a.pool_state, last), 0, "case {n}");
                assert_seeded(&a);
                assert_eq!(s.stats.uma_reseeds, n as u64 + 1);
            }
            run_on_gpu(&a, 5);
            assert!(retire(&mut s, &a, &c, 1));
            s.invalidate_compute_uma();
            let w = writes(&a.pool_state);
            publish(&mut s, &a, 1).unwrap();
            assert_eq!(writes(&a.pool_state), w, "trusted again");
            assert_eq!((s.stats.uma_rebuilds, s.stats.uma_reseeds), (5, 3));
        }

        // A system sleep or a recovery (`Slots::restart_compute_uma`): every manager's next
        // rebuild reseeds its freelist, however intact it looks, once.
        #[test]
        fn rebuild_after_sleep_or_recovery_reseeds() {
            let mut s = Slots::new().unwrap();
            let (a, _va, _ba, _la) = new_uma(3071, 11);
            let (b, _vb, _bb, _lb) = new_uma(3072, 12);
            let whole = a.seeds as usize * 8;
            let ca = publish(&mut s, &a, 1).unwrap();
            let cb = publish(&mut s, &b, 1).unwrap();
            run_on_gpu(&a, 10);
            run_on_gpu(&b, 10);
            assert!(retire(&mut s, &a, &ca, 1));
            s.restart_compute_uma();
            assert!(!s.compute_uma_held());
            assert_eq!(s.stats.uma_invalidations, 1);
            let w = writes(&a.pool_state);
            let ca2 = publish(&mut s, &a, 1).unwrap();
            assert_ne!(ca2.uma_rec, ca.uma_rec);
            assert_rebuilt(&a, ca2.uma_rec as usize, 1);
            assert_eq!(writes(&a.pool_state) - w, whole);
            assert_seeded(&a);
            // B's command was in flight: it waits for it, then reseeds as well.
            assert_eq!(s.bind_compute_uma(&b).unwrap(), None);
            assert!(retire(&mut s, &b, &cb, 1));
            let w = writes(&b.pool_state);
            let cb2 = publish(&mut s, &b, 1).unwrap();
            assert_eq!(writes(&b.pool_state) - w, whole);
            assert_eq!(s.stats.uma_reseeds, 2);
            // An idle rebuild after it trusts the new seed.
            run_on_gpu(&a, 10);
            assert!(retire(&mut s, &a, &ca2, 1));
            assert!(retire(&mut s, &b, &cb2, 1));
            s.invalidate_compute_uma();
            let w = (writes(&a.pool_state), writes(&b.pool_state));
            publish(&mut s, &a, 1).unwrap();
            publish(&mut s, &b, 1).unwrap();
            assert_eq!((writes(&a.pool_state), writes(&b.pool_state)), w);
            assert_eq!((s.stats.uma_rebuilds, s.stats.uma_reseeds), (6, 2));
        }

        // A shared command that failed with a full receipt (`Slots::mark_dirty`) or was aborted
        // (`Slots::quarantine`): no rebuild after it trusts a seed. The aborted manager stays
        // with its quarantined slot; the other managers reseed.
        #[test]
        fn failed_or_aborted_shared_command_forces_a_reseed() {
            let mut s = Slots::new().unwrap();
            let (a, _va, _ba, _la) = new_uma(3081, 13);
            let (b, _vb, _bb, _lb) = new_uma(3082, 14);
            let whole = a.seeds as usize * 8;
            let cb = publish(&mut s, &b, 1).unwrap();
            assert!(retire(&mut s, &b, &cb, 1));
            let ca = publish(&mut s, &a, 1).unwrap();
            assert!(retire(&mut s, &a, &ca, 1));
            s.mark_dirty(&ca);
            s.invalidate_compute_uma();
            let w = (writes(&a.pool_state), writes(&b.pool_state));
            let ca2 = publish(&mut s, &a, 1).unwrap();
            let cb2 = publish(&mut s, &b, 1).unwrap();
            assert_eq!((writes(&a.pool_state) - w.0, writes(&b.pool_state) - w.1), (whole, whole));
            assert_eq!(s.stats.uma_reseeds, 2);
            assert!(retire(&mut s, &b, &cb2, 1));
            // A's next command is aborted.
            let mut aborted = ca2;
            s.quarantine(&mut aborted);
            s.invalidate_compute_uma();
            assert_eq!(s.bind_compute_uma(&a).unwrap(), None, "the aborted manager never rebuilds");
            let w = writes(&b.pool_state);
            let cb3 = publish(&mut s, &b, 1).unwrap();
            assert_eq!(writes(&b.pool_state) - w, whole);
            assert_eq!(s.stats.uma_reseeds, 3);
            assert!(retire(&mut s, &b, &cb3, 1));
            // A failed command that named no shared manager distrusts nothing.
            s.mark_dirty(&Claims::new());
            s.invalidate_compute_uma();
            let w = writes(&b.pool_state);
            publish(&mut s, &b, 1).unwrap();
            assert_eq!(writes(&b.pool_state), w);
            assert_eq!(s.stats.uma_reseeds, 3);
        }

        #[test]
        fn mixed_shared_and_private_retirement() {
            let mut s = Slots::new().unwrap();
            let (a, _v, _b, _l) = new_uma(3041, 1);
            let (c, _vc, _bc, _lc) = new_uma(3042, 6);
            // Flight 1: one shared command of A in slot 1 and an SCS unit in slot 6.
            let mut f1 = publish(&mut s, &a, 1).unwrap();
            f1.uma_private = 1u32 << 6;
            s.note_private_uma_published(&f1);
            assert_eq!(rd64(&a.counter, 0), 1);
            // Flight 2: one more shared command of A.
            let f2 = publish(&mut s, &a, 1).unwrap();
            assert_eq!(f2.uma_rec, f1.uma_rec);
            assert_eq!(a.outstanding(), 2);
            assert_eq!(rd64(&a.counter, 0), 2);
            assert!(!s.compute_uma_private_ready(1), "A's commands are in flight in slot 1");
            assert!(s.compute_uma_private_ready(6));
            assert_eq!(s.bind_compute_uma(&c).unwrap(), None, "the SCS unit holds slot 6");
            // Flight 2 retires first (another pipe): A is not drained, its counter stays.
            assert!(!retire(&mut s, &a, &f2, 1));
            assert_eq!((a.outstanding(), rd64(&a.counter, 0)), (1, 2));
            assert!(!s.compute_uma_private_ready(1));
            // Flight 1 retires: A drains, the SCS unit leaves slot 6.
            assert!(retire(&mut s, &a, &f1, 1));
            s.retire_private_uma(&f1);
            assert_eq!((a.outstanding(), rd64(&a.counter, 0)), (0, 2));
            assert!(s.compute_uma_private_ready(1));
            let fc = publish(&mut s, &c, 1).unwrap();
            assert_rebuilt(&c, fc.uma_rec as usize, 1);
        }

        // The admission checks at the top of engine.rs `publish_prefix_body`, verbatim, over the
        // real slot ledger: what a job meets before `prefix_compute` waits on that ledger.
        struct GateStatus(u32);
        impl GateStatus {
            fn get(&self) -> u32 {
                self.0
            }
        }
        struct GateVm {
            status: GateStatus,
        }
        struct GateJob<'a> {
            vm: GateVm,
            resources: &'a g16::resources::Prepared,
        }
        struct GatePools;
        impl GatePools {
            fn exhausted(&self) -> bool {
                false
            }
        }
        struct Gate<'a> {
            slots: &'a Slots,
            pools: GatePools,
        }
        impl Gate<'_> {
            fn admit(&self, job: &GateJob<'_>, render: bool) -> Result {
                __PREFIX_ADMISSION__
                Ok(())
            }
        }
        fn admit(s: &Slots, resources: &g16::resources::Prepared, render: bool) -> Result {
            let job = GateJob { vm: GateVm { status: GateStatus(0) }, resources };
            Gate { slots: s, pools: GatePools }.admit(&job, render)
        }
        fn scs_arena(o: &mut Objects, units: [usize; 2]) -> g16::resources::ComputeArena {
            use g16::resources::ComputeArena;
            let mut compute = KVec::new();
            for k in units {
                let cmds = g16::object::test_unit_cmds(k as u64);
                compute.push(g16::slots::ComputeSlot::new(o, &g16::object::Factory, k as u64, &cmds).unwrap(), 0).unwrap();
            }
            ComputeArena { compute, render: None, hw_slots: Some(units), shared_uma: None }
        }

        // A recovery aborts a flight with a shared command in UMA slot 0 on compute unit 6 (poll.rs
        // quarantines its claims; it never retires). Its command stays counted in slot 0 for
        // good, so an SCS command there and a rebuild of the manager would each wait forever.
        // Both fail with EIO before they wait; other slots and render work are admitted.
        #[test]
        fn aborted_shared_flight_fails_later_compute_in_its_slot() {
            use g16::hw::sizes::{COMPUTE_UNITS, PIPE1_COMPUTE_START};
            use g16::resources::ComputeArena;
            let mut s = Slots::new().unwrap();
            let mut o = Objects::new();
            let (a, va, _ba, _la) = new_uma(3051, 0);
            let mut units = KVec::new();
            for k in 0..COMPUTE_UNITS {
                let cmds = g16::object::test_unit_cmds(k as u64);
                units.push(g16::slots::ComputeSlot::new_shared_in(&mut o, &g16::object::Factory, k as u64, &cmds).unwrap(), 0).unwrap();
            }
            let prep_a = ComputeArena { compute: units, render: None, hw_slots: None, shared_uma: Some(a.clone()) };
            let scs01 = scs_arena(&mut o, [0, 1]);
            let mut c = Claims::new();
            let k = s.claim_compute_for_pipe(&prep_a, &mut c, Some(va.id), 1).unwrap().unwrap();
            assert!(k >= PIPE1_COMPUTE_START);
            s.hold_compute_slot(k, &va, &prep_a).unwrap();
            s.publish(&mut c).unwrap();
            let cu = publish(&mut s, &a, 1).unwrap();
            c.uma_rec = cu.uma_rec;
            c.uma_slot = cu.uma_slot;
            assert_eq!(admit(&s, &prep_a, false), Ok(()));
            assert_eq!(admit(&s, &scs01, false), Ok(()));
            s.quarantine(&mut c);
            s.invalidate_compute_uma();
            assert!(s.compute_uma_quarantined(1u32 << 0));
            assert!(!s.compute_exhausted_in_mask(0b11), "units 0 and 1 stay claimable");
            assert_eq!(a.outstanding(), 1, "the aborted command stays counted");
            assert!(!s.compute_uma_private_ready(0), "an SCS command in slot 0 would wait for good");
            assert_eq!(s.bind_compute_uma(&a).unwrap(), None, "a rebuild of A would wait for good");
            assert_eq!(admit(&s, &scs01, false), Err(EIO));
            assert_eq!(admit(&s, &prep_a, false), Err(EIO), "A's jobs prepared for slot 0");
            // Unchanged elsewhere: another VM's manager in slot 2, SCS units 2 and 3, render.
            let (b, _vb, _bb, _lb) = new_uma(3052, 2);
            let prep_b = ComputeArena { compute: KVec::new(), render: None, hw_slots: None, shared_uma: Some(b.clone()) };
            assert_eq!(admit(&s, &prep_b, false), Ok(()));
            assert!(publish(&mut s, &b, 1).is_some());
            assert_eq!(admit(&s, &scs_arena(&mut o, [2, 3]), false), Ok(()));
            assert_eq!(admit(&s, &prep_a, true), Ok(()));
        }

        // The same with an aborted SCS command in slot 4: a shared manager whose jobs were
        // prepared for slot 4 before the abort would wait for good to rebuild there.
        #[test]
        fn aborted_private_flight_fails_later_shared_jobs_in_its_slot() {
            use g16::resources::ComputeArena;
            let mut s = Slots::new().unwrap();
            let mut o = Objects::new();
            let (b, _vb, _bb, _lb) = new_uma(3061, 4);
            let prep_b = ComputeArena { compute: KVec::new(), render: None, hw_slots: None, shared_uma: Some(b.clone()) };
            let cb = publish(&mut s, &b, 1).unwrap();
            assert!(retire(&mut s, &b, &cb, 1));
            let scs = scs_arena(&mut o, [4, 5]);
            let v = vm(3062);
            let mut c = Claims::new();
            let k = s.claim_compute_for(&scs, &mut c, Some(v.id)).unwrap().unwrap();
            assert_eq!(k, 4);
            s.hold_compute_slot(k, &v, &scs).unwrap();
            s.publish(&mut c).unwrap();
            c.uma_private = 1u32 << 4;
            s.note_private_uma_published(&c);
            assert_eq!(admit(&s, &prep_b, false), Ok(()));
            s.quarantine(&mut c);
            s.invalidate_compute_uma();
            assert!(s.compute_uma_quarantined(1u32 << 4));
            assert_eq!(s.bind_compute_uma(&b).unwrap(), None, "a rebuild of B would wait for good");
            assert_eq!(admit(&s, &prep_b, false), Err(EIO));
            assert_eq!(admit(&s, &scs, false), Err(EIO));
            assert_eq!(admit(&s, &scs_arena(&mut o, [2, 3]), false), Ok(()));
        }

        #[test]
        fn closed_vms_release_admission_after_retirement() {
            use g16::hw::sizes::COMPUTE_UNITS;
            use g16::resources::ComputeArena;
            const MAX_VMS_PER_FILE: u32 = __MAX_VMS_PER_FILE__;
            let mut s = Slots::new().unwrap();
            let file = std::sync::Arc::new(AtomicU32::new(0));
            let mut last_rec = None;
            for i in 0..(MAX_VMS_PER_FILE as u64 + 4) {
                assert!(file.load(Ordering::Acquire) < MAX_VMS_PER_FILE, "ENOSPC on create {}", i + 1);
                let v = vm(3100 + i);
                let (bind, live, released) = g16::vm::test_live_token_in(&file);
                let u = SharedComputeUma::new(&g16::object::Factory, &bind, &v.vm, &live, 0, 0, g16::hw::sizes::BASE_COMPUTE_SEEDS).unwrap();
                let mut o = Objects::new();
                let mut units = KVec::new();
                for k in 0..COMPUTE_UNITS {
                    units.push(g16::slots::ComputeSlot::new_shared_in(&mut o, &g16::object::Factory, k as u64, &g16::object::test_unit_cmds(k as u64)).unwrap(), 0).unwrap();
                }
                let prep = ComputeArena { compute: units, render: None, hw_slots: None, shared_uma: Some(u.clone()) };
                let mut c = Claims::new();
                let k = s.claim_compute_for(&prep, &mut c, Some(v.id)).unwrap().unwrap();
                s.hold_compute_slot(k, &v, &prep).unwrap();
                s.publish(&mut c).unwrap();
                // Each VM is a new manager in the same slot: it never takes over the record
                // the previous VM's binding holds.
                let cu = publish(&mut s, &u, 1).unwrap();
                if let Some(r) = last_rec { assert_ne!(cu.uma_rec, r); }
                last_rec = Some(cu.uma_rec);
                c.uma_rec = cu.uma_rec;
                c.uma_slot = cu.uma_slot;
                assert!(retire(&mut s, &u, &c, 1));
                s.retire(&mut c).unwrap();
                // Close: the residency ledger keeps no VM storage alive.
                drop(prep);
                assert_eq!(sync::Arc::strong_count(&u), 1, "nothing outside the VM holds its manager");
                drop(u);
                drop(o);
                drop(bind);
                v.vm.close();
                drop(v);
                drop(live);
                assert!(released.load(Ordering::Acquire), "VM {} released its address space", i + 1);
                assert_eq!(file.load(Ordering::Acquire), 0, "VM {} released its admission", i + 1);
            }
        }
    }

    /// A fresh, exposed PB epoch of `vm` on slot 0.
    fn uma_epoch(vm: &sync::Arc<g16::vm::VmState>) -> sync::Arc<g16::pools::PbEpoch> {
        let budget = g16::budget::Budget::new().unwrap();
        let credit = g16::budget::Budget::reserve(&budget, 1).unwrap().take().unwrap();
        let epoch = g16::pools::PbEpoch::new(&g16::object::Factory, vm, credit).unwrap();
        epoch.prepare(0, 0x70c0_0000_00, 2048).unwrap();
        epoch.expose();
        epoch
    }
    fn uma_publish(
        fw: &mut g16::pools::Pools,
        unit: &g16::pools::Allocator,
        vm: &sync::Arc<g16::vm::VmState>,
    ) -> (u64, u64, u64) {
        let submitted = unit.refs().unwrap().uma_submitted;
        fw.hold_alloc(0, vm, None, Some(unit.uma_lease())).unwrap();
        unit.publish_batch(submitted, 1).unwrap();
        (submitted, fw.publish_flight(0), fw.bind(0, false))
    }
    fn uma_retire(
        fw: &mut g16::pools::Pools,
        unit: &g16::pools::Allocator,
        epoch: &sync::Arc<g16::pools::PbEpoch>,
        (submitted, seq, binding): (u64, u64, u64),
    ) {
        // Firmware advances COMPLETED before the stamp the render retires on.
        find_va(unit.refs().unwrap().uma_mgr[0])
            .write(g16::fw::buffer::uma_manager::COMPLETED, &submitted.to_le_bytes())
            .unwrap();
        unit.note_retired(submitted, 1).unwrap();
        fw.retire_flight(0, seq, epoch, binding, true).unwrap();
    }
    fn uma_gate<T>(
        fw: &g16::pools::Pools,
        unit: &g16::pools::Allocator,
        f: impl FnOnce() -> Result<T>,
    ) -> Result<Option<T>> {
        // Shared::with_uma_fw_safe() without the device lock.
        if fw.uma_slot_fw_safe(unit.id() as usize, &unit.uma_lease(), unit.published()) {
            f().map(Some)
        } else {
            Ok(None)
        }
    }
    fn uma_shrink(
        fw: &g16::pools::Pools,
        unit: &g16::pools::Allocator,
    ) -> g16::pools::UmaUnitShrink {
        use core::sync::atomic::AtomicU32;
        let (active, preparing) = (AtomicU32::new(0), AtomicU32::new(0));
        unit.uma_shrink_idle(&active, &preparing, false, |f| uma_gate(fw, unit, f))
            .unwrap()
    }
    /// The descriptor offers `pages` pages, each exactly once and inside the table rows that the
    /// pool table `o` holds for it.
    fn uma_assert_pages(o: &Objects, unit: &g16::pools::Allocator, pages: u32) {
        use g16::pools::uma_shrink;
        let desc = find_va(unit.refs().unwrap().uma_mgr[0]);
        let word = |o: &g16::object::FwObject, at: usize| {
            u64::from(o.r32(at).unwrap()) | u64::from(o.r32(at + 4).unwrap()) << 32
        };
        let find = |gva: u64| o.objects.iter().find(|x| x.gva == Some(gva)).unwrap().clone();
        let (state, list) = (find(word(&desc, 0x14)), find(word(&desc, 0x30)));
        let (w20, w24) = (desc.r32(0x20).unwrap(), desc.r32(0x24).unwrap());
        assert_eq!(uma_shrink::ring_free(w20, w24), pages);
        // The descriptor as it was made with `pages`, its completions level with the submissions.
        let mut image = g16::fw::buffer::uma_manager_image(
            desc.va,
            g16::hw::engine::RENDER_UMA_SLOT + unit.id(),
            state.gva.unwrap(),
            list.gva.unwrap(),
            unit.refs().unwrap().submitted_fw,
            pages,
            uma_shrink::RING_CAPACITY,
        );
        image[0x54..0x5c].copy_from_slice(&(unit.refs().unwrap().uma_submitted - 2).to_le_bytes());
        let held: Vec<u8> = (0..image.len())
            .step_by(4)
            .flat_map(|at| desc.r32(at).unwrap().to_le_bytes())
            .collect();
        assert_eq!(held, image);
        let pool_va = g16::hw::client::render_pool(0);
        let mut seen = vec![false; pages as usize];
        for i in 0..pages {
            let at = ((w20 + i) & uma_shrink::RING_MASK) as usize * 8;
            let page = (word(&state, at) - pool_va) / 0x1000;
            assert!(!std::mem::replace(&mut seen[page as usize], true));
        }
        for row in 0..uma_shrink::FULL_ROWS {
            let want = if row < (pages / 512) as usize {
                1 << 61 | (pool_va + row as u64 * 0x200000)
            } else {
                0
            };
            assert_eq!(word(&list, row * 64), want, "row {row}");
        }
    }

    #[test]
    fn render_uma_shrinks_only_when_quiescent_settled_and_displaced() {
        use core::sync::atomic::AtomicU32;
        use g16::pools::{uma_shrink, PoolSet, Pools, UmaUnitShrink};
        let (mut o, mut o_b) = (Objects::new(), Objects::new());
        let factory = g16::object::Factory;
        let mock_vm = g16::vm::MockVm::new();
        let set = |o: &mut Objects| {
            PoolSet::new_with_slots_shrinkable(o, &factory, &mock_vm, [0, 1]).unwrap()
        };
        let (a, b) = (set(&mut o), set(&mut o_b));
        let (unit, other) = (a.unit(0).unwrap(), b.unit(0).unwrap());
        uma_assert_pages(&o, unit, uma_shrink::FULL_PAGES);
        assert!(unit.uma_can_shrink() && !unit.uma_is_shrunk());

        // Active, preparing or unpublished renders block it.
        for (active, preparing, unpublished) in [(1, 0, false), (0, 1, false), (0, 0, true)] {
            let (active, preparing) = (AtomicU32::new(active), AtomicU32::new(preparing));
            assert_eq!(
                unit.uma_shrink_idle(&active, &preparing, unpublished, |f| f().map(Some)).unwrap(),
                UmaUnitShrink::Unsettled
            );
        }

        // So does a descriptor firmware still names, and so do pages not back in the ring.
        let dev = crate::driver::AsahiDrmDevice(crate::device::Device);
        let mut fw = Pools::new(&dev);
        let (vm_a, vm_b) = (vm(1), vm(2));
        let (ep_a, ep_b) = (uma_epoch(&vm_a), uma_epoch(&vm_b));
        let flight = uma_publish(&mut fw, unit, &vm_a);
        assert_eq!(uma_shrink(&fw, unit), UmaUnitShrink::FwRetained);
        uma_retire(&mut fw, unit, &ep_a, flight);
        assert_eq!(uma_shrink(&fw, unit), UmaUnitShrink::FwRetained);
        let flight = uma_publish(&mut fw, other, &vm_b);
        assert_eq!(uma_shrink(&fw, unit), UmaUnitShrink::FwRetained);
        uma_retire(&mut fw, other, &ep_b, flight);
        let desc = find_va(unit.refs().unwrap().uma_mgr[0]);
        desc.w32(0x20, 12000).unwrap();
        desc.w32(0x24, (12000 + uma_shrink::FULL_PAGES - 1) & uma_shrink::RING_MASK).unwrap();
        assert_eq!(uma_shrink(&fw, unit), UmaUnitShrink::Unsettled);
        assert!(unit.uma_can_shrink());

        desc.w32(0x24, (12000 + uma_shrink::FULL_PAGES) & uma_shrink::RING_MASK).unwrap();
        // What firmware saved with the cursors goes with them.
        desc.w32(0x28, 77).unwrap();
        assert_eq!(uma_shrink(&fw, unit), UmaUnitShrink::Shrunk);
        uma_assert_pages(&o, unit, uma_shrink::BASE_PAGES);
        assert!(!unit.uma_can_shrink() && unit.uma_is_shrunk());
        assert_eq!(uma_shrink(&fw, unit), UmaUnitShrink::AlreadyShrunk);
        assert_eq!(uma_shrink(&fw, other), UmaUnitShrink::FwRetained);
    }

    // Firmware keeps the descriptor from a render's publication until another lease retires on the
    // slot, which may be never: a pool that is short at publication stays short.
    #[test]
    fn render_uma_shrunk_pool_is_full_again_before_any_render_publishes() {
        use g16::pools::{uma_shrink, PoolSet, Pools, UmaUnitShrink};
        let (mut o, mut o_b) = (Objects::new(), Objects::new());
        let factory = g16::object::Factory;
        let mock_vm = g16::vm::MockVm::new();
        let set = |o: &mut Objects| {
            PoolSet::new_with_slots_shrinkable(o, &factory, &mock_vm, [0, 1]).unwrap()
        };
        let (a, b) = (set(&mut o), set(&mut o_b));
        let (unit, other) = (a.unit(0).unwrap(), b.unit(0).unwrap());
        let dev = crate::driver::AsahiDrmDevice(crate::device::Device);
        let mut fw = Pools::new(&dev);
        let (vm_a, vm_b) = (vm(1), vm(2));
        let (ep_a, ep_b) = (uma_epoch(&vm_a), uma_epoch(&vm_b));
        // One light render of the VM, then another VM takes the slot.
        let flight = uma_publish(&mut fw, unit, &vm_a);
        uma_retire(&mut fw, unit, &ep_a, flight);
        let flight = uma_publish(&mut fw, other, &vm_b);
        uma_retire(&mut fw, other, &ep_b, flight);
        assert_eq!(uma_shrink(&fw, unit), UmaUnitShrink::Shrunk);

        // The VM comes back while the other one has a render in flight on the slot. Its next
        // render, however light, gets the full pool, and so does every one after it.
        let busy = uma_publish(&mut fw, other, &vm_b);
        unit.uma_regrow(&factory, &mock_vm, |f| uma_gate(&fw, unit, f)).unwrap();
        uma_assert_pages(&o, unit, uma_shrink::FULL_PAGES);
        assert!(!unit.uma_is_shrunk());
        uma_retire(&mut fw, other, &ep_b, busy);
        let flight = uma_publish(&mut fw, unit, &vm_a);
        assert_eq!(uma_shrink(&fw, unit), UmaUnitShrink::FwRetained);
        uma_retire(&mut fw, unit, &ep_a, flight);
        for _ in 0..3 {
            let desc = find_va(unit.refs().unwrap().uma_mgr[0]);
            let stores = desc.write_bytes.load(core::sync::atomic::Ordering::Relaxed);
            unit.uma_regrow(&factory, &mock_vm, |f| uma_gate(&fw, unit, f)).unwrap();
            assert_eq!(uma_shrink(&fw, unit), UmaUnitShrink::FwRetained);
            assert_eq!(
                desc.write_bytes.load(core::sync::atomic::Ordering::Relaxed),
                stores,
                "a live descriptor must never be stored to"
            );
        }
        uma_assert_pages(&o, unit, uma_shrink::FULL_PAGES);

        // A hang quarantines the slot under the other VM: the idle VM's descriptor isn't part of
        // it, and a restore it can't have would fail every later SUBMIT of the VM.
        let flight = uma_publish(&mut fw, other, &vm_b);
        uma_retire(&mut fw, other, &ep_b, flight);
        assert_eq!(uma_shrink(&fw, unit), UmaUnitShrink::Shrunk);
        uma_publish(&mut fw, other, &vm_b);
        fw.quarantine_flight(0, Some(ep_b.clone()));
        unit.uma_regrow(&factory, &mock_vm, |f| uma_gate(&fw, unit, f)).unwrap();
        uma_assert_pages(&o, unit, uma_shrink::FULL_PAGES);
        assert_eq!(uma_shrink(&fw, other), UmaUnitShrink::FwRetained);
    }

    #[test]
    fn render_uma_failed_restore_leaves_the_pool_shrunk_and_fails() {
        use g16::pools::{uma_shrink, PoolSet, Pools, UmaUnitShrink};
        let mut o = Objects::new();
        let factory = g16::object::Factory;
        let mock_vm = g16::vm::MockVm::new();
        let a = PoolSet::new_with_slots_shrinkable(&mut o, &factory, &mock_vm, [0, 1]).unwrap();
        let unit = a.unit(0).unwrap();
        let dev = crate::driver::AsahiDrmDevice(crate::device::Device);
        let fw = Pools::new(&dev);
        // Never published: firmware can't have it.
        assert_eq!(uma_shrink(&fw, unit), UmaUnitShrink::Shrunk);
        FAIL_KBOX_UNINIT.with(|fail| fail.set(true));
        let oom = unit.uma_regrow(&factory, &mock_vm, |f| uma_gate(&fw, unit, f));
        FAIL_KBOX_UNINIT.with(|fail| fail.set(false));
        assert_eq!(oom, Err(ENOMEM));
        uma_assert_pages(&o, unit, uma_shrink::BASE_PAGES);
        assert_eq!(unit.uma_regrow(&factory, &mock_vm, |_| Ok(None)), Err(EIO));
        uma_assert_pages(&o, unit, uma_shrink::BASE_PAGES);
        assert!(unit.uma_is_shrunk());
        unit.uma_regrow(&factory, &mock_vm, |f| uma_gate(&fw, unit, f)).unwrap();
        uma_assert_pages(&o, unit, uma_shrink::FULL_PAGES);
    }

    // A second render on a slot whose first is still in flight fails before it is visible. The
    // first one still needs what the slot holds for it, or it retires without its descriptor.
    #[test]
    fn failed_pipelined_publication_keeps_the_hold_of_the_render_in_flight() {
        use g16::pools::{PoolSet, Pools};
        let mut o = Objects::new();
        let factory = g16::object::Factory;
        let pools = PoolSet::new(&mut o, &factory).unwrap();
        let earlier = PoolSet::new(&mut o, &factory).unwrap();
        let (unit, other) = (pools.unit(0).unwrap(), earlier.unit(0).unwrap());
        let dev = crate::driver::AsahiDrmDevice(crate::device::Device);
        let mut fw = Pools::new(&dev);
        let (vm_a, vm_b) = (vm(1), vm(2));
        let (ep_a, ep_b) = (uma_epoch(&vm_a), uma_epoch(&vm_b));
        let flight = uma_publish(&mut fw, other, &vm_b);
        uma_retire(&mut fw, other, &ep_b, flight);
        let flight = uma_publish(&mut fw, unit, &vm_a);
        fw.hold_alloc(0, &vm_a, None, Some(unit.uma_lease())).unwrap();
        fw.cancel_alloc(0);
        uma_retire(&mut fw, unit, &ep_a, flight);
        assert!(!fw.uma_slot_fw_safe(0, &unit.uma_lease(), unit.published()));

        // With nothing in flight the cancelled candidate goes.
        let held = sync::Arc::strong_count(&unit.uma_lease());
        fw.hold_alloc(0, &vm_a, None, Some(unit.uma_lease())).unwrap();
        fw.cancel_alloc(0);
        assert_eq!(sync::Arc::strong_count(&unit.uma_lease()), held);
    }

}
'''
poll_source = (production/'poll.rs').read_text()
mod_source = (production/'mod.rs').read_text()
sleep_source = (production/'sleep.rs').read_text()
assert 'scrubs.run()' not in poll_source, 'poll.rs must hand scrubs off asynchronously via enqueue_scrubs'
assert 'while let Some(mut item) = self.scrub_queue.lock().pop()' not in poll_source, 'run_scrubs must drop scrub_queue spinlock before run_one()'
assert 'self.enqueue_scrubs(scrubs)' in poll_source, 'poll.rs must enqueue scrubs asynchronously'
assert 'OwnedQueue::new_unbound_reclaim(c_str!("aurora_g16_scrub"), false)' in mod_source
assert 'self.scrub_wq.drain();' in sleep_source, 'sleep.rs::join_workers must drain scrub_wq'
assert 'closed_vm_reclaim' in mod_source
assert 'self.shared.wake_closed_vm_reclaim();' in item(mod_source, 'fn vm_closed(')
assert 'reclaim_closed_vm_slots' in poll_source
assert 'job.resources.discard_unpublished_renders();' in item(poll_source, 'if p.is_pending()')
lifetime_source = (production.parent / 'mmu' / 'lifetime.rs').read_text()
is_closed_fn = item(lifetime_source, 'pub(crate) fn is_closed(')
assert '.lock()' not in is_closed_fn, 'Vm::is_closed() must be lock-free'
assert 'lifetime.closed.load(Ordering::Acquire)' in is_closed_fn
unmap_fn = item(lifetime_source, 'pub(crate) fn unmap_user_ranges(')
assert 'lifetime.closed.store(true, Ordering::Release)' in unmap_fn
budget=(production/'budget.rs').read_text()
budget=budget.replace('new_condvar, new_mutex,','').replace('#[pin_data]','').replace('    #[pin]\n','')
constructor=item(budget,'pub(crate) fn new()')
budget=budget.replace(constructor, 'pub(crate) fn new()->Result<Arc<Self>>{Arc::new(Self{used:Mutex::new(0),available:CondVar::new()},GFP_KERNEL)}')
budget += r'''
#[test]fn blocked_reservation_wakes_only_after_deferred_credit_release(){
    let b=Budget::new().unwrap();let all=Budget::reserve(&b,LIMIT).unwrap();
    let other=b.clone();let(tx,rx)=std::sync::mpsc::channel();
    let thread=std::thread::spawn(move||{let permit=Budget::reserve(&other,1).unwrap();tx.send(()).unwrap();drop(permit);});
    assert!(rx.recv_timeout(std::time::Duration::from_millis(20)).is_err());
    drop(all);rx.recv_timeout(std::time::Duration::from_secs(1)).unwrap();thread.join().unwrap();
    assert_eq!(*b.used.lock(),0);
}
'''
budget += r'''
#[test]fn administrative_timeout_and_signal_do_not_spend_credits_or_poison_reuse(){
    let b=Budget::new().unwrap();let full=Budget::reserve(&b,LIMIT).unwrap();
    crate::sync::FORCED_WAIT.with(|v|v.set(1));assert!(matches!(Budget::reserve(&b,1),Err(EBUSY)));
    crate::sync::FORCED_WAIT.with(|v|v.set(2));assert!(matches!(Budget::reserve(&b,1),Err(ERESTARTSYS)));
    assert_eq!(*b.used.lock(),LIMIT);drop(full);
    assert!(Budget::reserve(&b,LIMIT).is_ok());assert_eq!(*b.used.lock(),0);
}
'''
source=source.replace('__BUDGET__',budget.replace('//!','//'))
source = source.replace('__LIVE_TOKEN__' ,item((production/'vm.rs').read_text(),'pub(crate) struct LiveToken')).replace('__LIVE_DROP__',item((production/'vm.rs').read_text(),'impl Drop for LiveToken'))
resources_source = (production/'resources.rs').read_text()
aliases = re.findall(r'^\s+(0x[0-9a-f]+\.\.0x[0-9a-f]+),$', (production/'object.rs').read_text(), re.M)
assert len(aliases) == 1, aliases
self_check = re.search(r'const SELF_CHECK_LOWER: u64 = (0x[0-9a-f]+);', hw)[1]
source = (source.replace('__LOWER_ALIAS__', aliases[0])
          .replace('__SELF_CHECK__', self_check)
          .replace('__SCS_POOLS__', item(resources_source, 'pub(crate) struct ScsPools {'))
          .replace('__ENSURE_SCS__', item(resources_source, 'fn ensure_scs(')
                   .replace('super::rt::ScsSeeds', 'ScsSeeds')))
for placeholder, source_text, declaration in (
    ('__WAKE_PUBLISH__', mod_source, 'pub(crate) fn wake_publish('),
    ('__WAKE_CLOSED_VM_RECLAIM__', mod_source, 'pub(crate) fn wake_closed_vm_reclaim('),
    ('__STANDBY__', resources_source, 'struct Standby {'),
    ('__STANDBY_IMPL__', resources_source, 'impl Standby {'),
    ('__TAKE_STANDBY_FOR__', resources_source, 'fn take_standby_for('),
    ('__RELEASE_RESERVED__', resources_source, 'fn release_reserved('),
    ('__RELEASE_RENDER_PASSES__', resources_source, 'fn release_render_passes('),
    ('__RENDERS_UNPUBLISHED__', resources_source, 'pub(crate) fn renders_unpublished('),
    ('__PREPARED__', resources_source, 'pub(crate) struct Prepared {'),
    ('__DROP_PREPARED__', resources_source, 'impl Drop for Prepared'),
    ('__COMMIT_RENDER__', resources_source, 'pub(crate) fn commit_render('),
    ('__DISCARD_UNPUBLISHED__', resources_source, 'pub(crate) fn discard_unpublished_renders('),
    ('__RECLAIM_CLOSED_VM_SLOTS__', poll_source, 'pub(crate) fn reclaim_closed_vm_slots('),
):
    method = item(source_text, declaration)
    if placeholder == '__STANDBY__':
        method = method.replace('struct Standby {', 'pub(crate) struct Standby {', 1)
    elif placeholder == '__STANDBY_IMPL__':
        method = method.replace('    fn ', '    pub(crate) fn ')
    elif placeholder == '__TAKE_STANDBY_FOR__':
        method = method.replace('fn take_standby_for(', 'pub(crate) fn take_standby_for(', 1)
    # The host Arc wrapper uses Deref without the kernel's arbitrary self types.
    source = source.replace(placeholder, method.replace('self: &Arc<Self>', '&self'))
source = source.replace('__MAX_PB_HEAP_SIZES__', next(
    line for line in resources_source.splitlines() if line.startswith('const MAX_PB_HEAP_SIZES:')))
source = source.replace('__SPARE_EPOCHS__', next(
    line for line in resources_source.splitlines() if line.startswith('const SPARE_EPOCHS:')))
object_source = (production/'object.rs').read_text()
# A firmware-cached object with an uncached GPU lower alias is cleaned to the point of
# coherency after every host store; only that combination sets the flag.
stored_fn = item(object_source, 'fn stored(&self')
assert 'crate::pgtable::clean_poc(' in stored_fn and 'crate::pgtable::poc_barrier()' in stored_fn, 'FwObject::stored must clean and complete'
for store in ('pub(crate) fn write(', 'pub(crate) fn fill(', 'pub(crate) fn w32(', 'pub(crate) fn w64('):
    assert 'self.stored(' in item(object_source, store), store + ' must clean firmware-cached GPU-aliased stores'
assert object_source.count('let clean = req.class == Class::FwCoherent && req.lower.is_some();') == 1, 'only FwCoherent work with a lower alias cleans its stores'
# Restoring a shrunk render UMA pool: before SUBMIT accepts a render, and it fails without it. The
# idle shrink follows GPU work after its full delay and reads what firmware holds under the lock.
prepare_fn = item(resources_source, 'pub(crate) fn prepare(\n        self: &Arc<Self>,')
regrow_call = 'base.regrow_uma(&self.shared, &self.factory, &vm.vm)?;'
assert prepare_fn.count(regrow_call) == 1, 'Cache::prepare must fail a SUBMIT whose render UMA pool it cannot restore'
assert prepare_fn.index('self.ready.lock()') < prepare_fn.index('if render && ready.render.is_none()') < prepare_fn.index(regrow_call) < prepare_fn.index('RenderPrepGuard::enter(self)'), 'Cache::prepare must restore the render UMA pool under ready, before it accepts the render'
assert prepare_fn[:prepare_fn.index(regrow_call)].rstrip().endswith('if !render_scs {\n                    if let Some(base) = ready.render.as_ref() {'), 'only SCS renders may skip the restore'
assert poll_source.count('arm_uma_shrink(') == 1 and 'self.arm_uma_shrink(super::pools::uma_shrink::IDLE_SHRINK_MS);' in poll_source, 'run_poll must arm the idle shrink with its full delay only'
fw_safe_fn = item(mod_source, 'pub(crate) fn with_uma_fw_safe<T>(')
assert fw_safe_fn.index('self.state.lock()') < fw_safe_fn.index('unit.published()') < fw_safe_fn.index('f().map(Some)'), 'with_uma_fw_safe must check the descriptor and run the rewrite under one lock hold'
assert 'pub(crate) struct ComputeUnitSet {' in resources_source, 'resources.rs must split compute units into per-unit ComputeArenas'
assert 'pub(crate) struct ComputeCmds {' in resources_source, 'resources.rs must retain device-lifetime ComputeCmds'
assert 'let cmds = factory.compute_cmds(hw_slot)?;' in resources_source, 'ComputeArena::new must fetch hardware-slot UnitCmds'
for chip, seeds in [('t8132', 'BASE'), ('t6030', 'BASE'), ('t6031', 'T6031'), ('t8122', 'BASE')]:
    assert f'compute_seeds: super::sizes::{seeds}_COMPUTE_SEEDS,' in module(hw, chip), f'{chip} shared compute UMA pool'
assert 'pub(crate) struct SharedComputeUma(' in resources_source, 'resources.rs must share one compute UMA descriptor/pool per VM'
assert 'ComputeArena::new(factory, bind, vm, live, k, k, placement, shared_uma)?' in resources_source, 'ComputeUnitSet::new must allocate one ComputeArena per unit'
assert 'for (local, &hw_slot) in hw_slots.iter().enumerate()' in resources_source, 'ComputeUnitSet::new_scs must bind UnitCmds by hw_slot'
assert 'compute_ext: Option<Arc<ComputeUnitSet>>' in resources_source, 'compute_ext must use ComputeUnitSet so undisplaced slots pin only one unit'
assert 'base.arena(k)' in resources_source and 'ext.arena(k - base.len())' in resources_source, 'Prepared::compute_arena must return the per-unit ComputeArena'
engine_source = (production/'engine.rs').read_text()
prefix_compute_fn = item(engine_source, 'fn prefix_compute(')
assert 'seq: s.seq.va,' in prefix_compute_fn, 'prefix_compute must point ComputeRefs::seq at firmware-cached s.seq'
assert 's.seq.write(0, q)?;' in prefix_compute_fn, 'prefix_compute must write encoded sequence into s.seq'
assert '&w[work::compute::BODY_ACTIVE_START..work::compute::SEQ_EMBEDDED]' in prefix_compute_fn, 'clean compute reuse must skip embedded sequence copy into WC work'
# A job naming a quarantined compute UMA slot fails before any wait on that slot's ledger, where
# an aborted flight's commands stay counted for good (`uma_residency` runs these checks).
assert 'self.slots.bind_compute_uma(' in prefix_compute_fn
assert 'self.slots.compute_uma_private_ready(' in prefix_compute_fn
publish_prefix_body_fn = item(engine_source, 'fn publish_prefix_body(')
admission_start = publish_prefix_body_fn.index('        if job.vm.status.get() != 0 {')
admission_end = publish_prefix_body_fn.index('        let channels: &[Channel] = if render {')
prefix_admission = publish_prefix_body_fn[admission_start:admission_end]
assert 'let uma_mask = job.resources.compute_uma_mask();' in prefix_admission
assert 'self.slots.compute_uma_quarantined(uma_mask)' in prefix_admission
assert publish_prefix_body_fn.count('compute_uma_quarantined(') == 1
for wait in ('self.wait_compute_stamps_for(', 'self.choose_compute_pipe(', 'self.prefix_compute('):
    assert admission_end < publish_prefix_body_fn.index(wait), wait + ' must follow the quarantine check'
compute_uma_mask_fn = item(resources_source, 'pub(crate) fn compute_uma_mask(')
assert compute_uma_mask_fn.count('self.compute_uma') == 1, compute_uma_mask_fn
source = (source
    .replace('__PREFIX_ADMISSION__', prefix_admission)
    .replace('__COMPUTE_UMA_MASK__', compute_uma_mask_fn.replace('self.compute_uma', 'self.shared_uma')))
graphs_finish_fn = item(graph_source, 'pub(crate) fn finish(')
assert 'core::mem::ManuallyDrop::new(factory.persistent_objects_probe())' in graphs_finish_fn, 'Graphs::finish must keep probe-time FwCoherent ring allocator in ManuallyDrop'
assert 'Class::FwCoherent' in graphs_finish_fn and 'sched_ctx::SIZE' in graphs_finish_fn, 'Graphs::finish must allocate shared sched_ctx as FwCoherent'
assert 'ring_objects.finish_private()?;' in graphs_finish_fn, 'Graphs::finish must publish persistent ring mappings'
register_ctx_fn = item(engine_source, 'pub(crate) fn register_context(')
assert register_ctx_fn.count('sched_ctx.sync_for_cpu(0, sched_ctx::SIZE)?;') == 2, 'register_context must sync FwCoherent sched_ctx before pre-post check and in poll loop'
alloc_private_in_fn = item(object_source, 'fn alloc_private_in(')
assert 'pub(crate) fn persistent_objects_probe(&self) -> Objects' in object_source, 'Factory must expose persistent_objects_probe for probe-time work rings'
assert 'if self.probe {' in alloc_private_in_fn and 'self.dev.registration_guard().ok_or(ENODEV)?' in alloc_private_in_fn, 'alloc_private_in must gate as_bound() on self.probe and keep registration_guard() otherwise'
assert alloc_private_in_fn.index('UniqueArc::<FwObject>::new_uninit(GFP_KERNEL)?') < alloc_private_in_fn.index('self.uat.kernel_vm().map_in_range('), 'alloc_private_in must pre-allocate UniqueArc before mapping firmware aperture'
assert alloc_private_in_fn.index('self.uat.kernel_lower_vm().map_in_range(') < alloc_private_in_fn.index('self.uat.kernel_vm().map_in_range('), 'alloc_private_in must map uncached aliases before firmware aperture'
assert alloc_private_in_fn.index('self.uat.kernel_vm().map_in_range(') < alloc_private_in_fn.index('self.mappings.push_within_capacity(firmware)'), 'alloc_private_in must commit mappings infallibly after firmware map'
shared_uma_code = (
    'pub(crate) struct SharedComputeUma(crate::cleanup::Deferred<SharedComputeUmaInner>);\n'
    + next(line for line in resources_source.splitlines() if line.startswith('static NEXT_SHARED_UMA_ID:'))
    + '\n'
    + item(resources_source, 'impl core::ops::Deref for SharedComputeUma {')
    + '\n'
    + item(resources_source, 'pub(crate) struct SharedComputeUmaInner {')
    + '\n'
    + item(resources_source, 'impl SharedComputeUma {')
    .replace('fn new(', 'pub(crate) fn new(')
    + '\n'
    + item(resources_source, 'impl SharedComputeUmaInner {')
)
occ_code = (
    'pub(crate) ' + item(resources_source, 'struct ComputeUmaOccupancy {')
    + '\n'
    + item(resources_source, 'impl ComputeUmaOccupancy {')
    .replace('fn acquire(', 'pub(crate) fn acquire(')
    + '\n'
    + item(resources_source, 'impl Drop for ComputeUmaOccupancy {')
)
map_client_at_fn = item(object_source, 'pub(crate) fn map_client_at(')
assert 'object.cached_cpu' in map_client_at_fn
assert 'hw::client::dynamic(private.wide_render_scs)' in map_client_at_fn
assert 'gva < dynamic.start || end > dynamic.end' in map_client_at_fn
assert map_client_at_fn.index('self.mappings.reserve(1, GFP_KERNEL)?;') < map_client_at_fn.index('vm.map_at('), 'map_client_at must reserve mapping storage before mapping'
pools_source = (production/'pools.rs').read_text()
pb_epoch_inner = item(pools_source, 'pub(crate) struct PbEpochInner {')
assert pb_epoch_inner.index('_objects: Objects,') < pb_epoch_inner.index('records_lease: Arc<PbRecordLease>,'), 'PbEpochInner must drop _objects (unmap pages_gpu) before records_lease (release entry.in_use)'
assert pb_epoch_inner.index('records_lease: Arc<PbRecordLease>,') < pb_epoch_inner.index('_vm: Arc<'), 'PbEpochInner must drop records_lease before _vm'
pb_record_consts = '\n'.join(
    line for line in resources_source.splitlines()
    if line.startswith(('pub(crate) const PB_MANAGER_STRIDE:', 'const PB_INITBM_OFF:', 'const PB_CACHED_SIZE:', 'const PB_PAGES_GPU_STRIDE:'))
)
pb_pool_inner_struct = item(resources_source, 'struct PbRecordPoolInner {').replace('struct PbRecordPoolInner {', 'pub(crate) struct PbRecordPoolInner {', 1).replace('next_pages_slot:', 'pub(crate) next_pages_slot:', 1)
render_pb_pools = (
    item(resources_source, 'pub(crate) struct RenderUmaRecordSet {')
    + '\n'
    + item(resources_source, 'struct RenderUmaEntry {')
    + '\n'
    + item(resources_source, 'struct PendingRenderUma {')
    + '\n'
    + item(resources_source, 'struct RenderUmaPoolInner {')
    + '\n'
    + 'pub(crate) struct RenderUmaPool { inner: crate::sync::Mutex<RenderUmaPoolInner> }\n'
    + 'impl RenderUmaPool {\n'
    + '    pub(crate) fn new() -> Result<crate::sync::Arc<Self>> {\n'
    + '        crate::sync::Arc::new(Self { inner: crate::sync::Mutex::new(RenderUmaPoolInner { entries: KVec::new(), pending: None }) }, 0)\n'
    + '    }\n'
    + item(resources_source, 'pub(crate) fn take(&self, factory: &Factory) -> Result<(Arc<RenderUmaLease>, bool)> {')
    + '\n}\n'
    + item(resources_source, 'pub(crate) struct RenderUmaLease {')
    + '\n'
    + item(resources_source, 'impl RenderUmaLease {')
    + '\n'
    + item(resources_source, 'impl core::ops::Deref for RenderUmaLease {')
    + '\n'
    + item(resources_source, 'impl Drop for RenderUmaLease {')
    + '\n'
    + pb_record_consts
    + '\n'
    + item(resources_source, 'pub(crate) struct PbRecordSet {')
    + '\n'
    + item(resources_source, 'impl PbRecordSet {')
    + '\n'
    + item(resources_source, 'struct PbRecordEntry {')
    + '\n'
    + item(resources_source, 'struct PendingPbRecord {')
    + '\n'
    + pb_pool_inner_struct
    + '\n'
    + 'pub(crate) struct PbRecordPool { pub(crate) inner: crate::sync::Mutex<PbRecordPoolInner> }\n'
    + 'impl PbRecordPool {\n'
    + '    pub(crate) fn new() -> Result<crate::sync::Arc<Self>> {\n'
    + '        crate::sync::Arc::new(Self { inner: crate::sync::Mutex::new(PbRecordPoolInner { entries: KVec::new(), pending: None, next_pages_slot: 0 }) }, 0)\n'
    + '    }\n'
    + item(resources_source, 'pub(crate) fn take(&self, factory: &Factory) -> Result<(Arc<PbRecordLease>, bool)> {')
    + '\n'
    + item(resources_source, 'pub(crate) fn take_for(')
    + '\n}\n'
    + item(resources_source, 'pub(crate) struct PbRecordLease {')
    + '\n'
    + item(resources_source, 'impl PbRecordLease {')
    + '\n'
    + item(resources_source, 'impl core::ops::Deref for PbRecordLease {')
    + '\n'
    + item(resources_source, 'impl Drop for PbRecordLease {')
)
assert 'pb.publish_flight();' in engine_source, 'render publication must track PB lease flight lifetime'
uma_take_fn = item(resources_source, 'pub(crate) fn take(&self, factory: &Factory) -> Result<(Arc<RenderUmaLease>, bool)> {')
pb_take_fn = item(resources_source, 'pub(crate) fn take_for(')
for name, fn_src in (('RenderUmaPool::take', uma_take_fn), ('PbRecordPool::take_for', pb_take_fn)):
    assert fn_src.index('UniqueArc::<') < fn_src.index('self.inner.lock()'), name + ' must pre-allocate lease UniqueArc before claiming an idle entry'
    assert fn_src.index('inner.entries.reserve(1, GFP_KERNEL)?;') < fn_src.index('factory.persistent_objects()'), name + ' must reserve tracking storage before creating persistent mappings'
    assert fn_src.index('UniqueArc::<') < fn_src.index('factory.persistent_objects()'), name + ' must pre-allocate UniqueArc slots before creating persistent mappings'
    assert 'push_within_capacity(' in fn_src, name + ' must commit entries infallibly via push_within_capacity'
source = (source
    .replace('__SHARED_COMPUTE_UMA__', shared_uma_code)
    .replace('__COMPUTE_UMA_OCCUPANCY__', occ_code)
    .replace('__RENDER_PB_POOLS__', render_pb_pools)
    .replace('__UMA_POOL_TYPES__', '\n'.join([
        item(resources_source, 'pub(crate) struct UmaPiece {'),
        next(line for line in resources_source.splitlines() if line.startswith('pub(crate) type UmaPieces =')),
        item(resources_source, 'pub(crate) struct UmaPoolState {').replace('    #[pin]\n', '').replace(' Mutex<', ' crate::sync::Mutex<'),
    ]))
    .replace('__FINISH_PRIVATE__', item(object_source, 'pub(crate) fn finish_private('))
    .replace('__PERSISTENT_UNIT_CMDS__', item(resources_source, 'struct PersistentUnitCmds {'))
    .replace('__COMPUTE_CMDS_STRUCT__', item(resources_source, 'pub(crate) struct ComputeCmds {').replace('#[pin]\n', '').replace('super::hw::', 'hw::'))
    .replace('__COMPUTE_CMDS_GET__', item(resources_source, 'pub(crate) fn get(&self, factory: &Factory, k: usize) -> Result<UnitCmds> {'))
    .replace('__PERSISTENT_UMA_RECORDS__', item(resources_source, 'struct PersistentUmaRecords {').replace('super::slots::', 'crate::g16::slots::'))
    .replace('__COMPUTE_UMA_RECORDS_GET__', item(resources_source, 'pub(crate) fn uma_records(')
        .replace('super::slots::', 'crate::g16::slots::').replace('super::graph::', 'crate::g16::graph::')
        .replace('super::fw::', 'crate::g16::fw::').replace('super::object::', 'crate::g16::object::')))
ext_tiers_start = resources_source.index('pub(crate) const EXT_RENDER_TIERS:')
ext_tiers_end = resources_source.index('];\n', ext_tiers_start) + 3
pb_heap_tiers_start = resources_source.index('pub(crate) const PB_HEAP_EXT_TIERS:')
pb_heap_tiers_end = resources_source.index(';\n', pb_heap_tiers_start) + 2
ext_pass_bytes_start = resources_source.index('const EXT_PASS_SLOT_BYTES: u64 =')
ext_pass_bytes_end = resources_source.index(';\n', ext_pass_bytes_start) + 2
render_burst_lines = (
    resources_source[ext_tiers_start:ext_tiers_end]
    + '\n'
    + resources_source[pb_heap_tiers_start:pb_heap_tiers_end]
    + '\n'
    + '\n'.join(
        line for line in resources_source.splitlines()
        if line.startswith((
            'const BURST_SUBMITS:', 'const BURST_GAP_NS:', 'const BURST_COMMANDS:',
            'const RENDER_BURST_COMMANDS:', 'const OPTIONAL_EXT_MEM_RESERVE_MIN:',
            'const OPTIONAL_EXT_FW_VA_RESERVE:', 'const EXT_PASS_SLOT_FW_VA_BYTES:',
        ))
    )
    + '\n'
    + resources_source[ext_pass_bytes_start:ext_pass_bytes_end]
    + '\npub(crate) ' + item(resources_source, 'fn pick_compute_uma_slot(')
    + '\npub(crate) ' + item(resources_source, 'fn pick_scs_compute_slots(')
    + '\npub(crate) ' + item(resources_source, 'fn pick_base_pb_slots(')
    + '\npub(crate) ' + item(resources_source, 'fn should_expand_compute_ext(')
    + '\npub(crate) ' + item(resources_source, 'fn target_render_slots(')
    + '\npub(crate) ' + item(resources_source, 'fn skip_quarantined_render_slots(')
    + '\npub(crate) ' + item(resources_source, 'fn quarantine_required_render_slots(')
    + '\npub(crate) ' + item(resources_source, 'fn target_render_slots_for(')
    + '\npub(crate) ' + item(resources_source, 'const fn optional_ext_mem_reserve(')
    + '\npub(crate) ' + item(resources_source, 'const fn render_ext_tier_bytes(')
    + '\npub(crate) ' + item(resources_source, 'const fn pb_heap_ext_tier_bytes(')
    + '\npub(crate) ' + item(resources_source, 'fn optional_ext_admitted(')
    + '\npub(crate) ' + item(resources_source, 'fn pb_heap_ext_eligible(')
)
prepare_fn = item(resources_source, 'pub(crate) fn prepare(')
for needle in (
    'quarantine_required_render_slots(hints.quarantined_render_mask)',
    'required_for_quarantine',
    'pb_heap_ext_eligible(',
):
    assert needle in prepare_fn, f'Cache::prepare must enforce {needle}'
admitted_fn = item(resources_source, 'fn ext_admitted(')
for needle in ('optional_ext_admitted(', 'unreclaimable_headroom(', 'fw_va_remaining()'):
    assert needle in admitted_fn, f'Cache::ext_admitted must enforce {needle}'
# Pass slots and PB heap, in the submit and in the worker.
for name, text in (('prepare', prepare_fn), ('build_ext', item(resources_source, 'fn build_ext('))):
    assert text.count('self.ext_admitted(') == 2, f'Cache::{name} must enforce ext_admitted'
assert 'skip_quarantined_render_slots(' not in prepare_fn, (
    'Cache::prepare must not use live_need with skip_quarantined_render_slots for quarantine exemption'
)
assert 'pub(crate) fn fw_va_remaining(' in object_source and 'impl Drop for Objects' in object_source, (
    'g16/object.rs must track and release private FW_ALLOC VA usage'
)
memacct_source = (root/'drivers/gpu/drm/asahi/memacct.rs').read_text()
headroom_struct = '#[derive(Debug, Copy, Clone, Default, PartialEq, Eq)]\n' + item(memacct_source, 'pub(crate) struct Headroom {')
render_burst_lines = render_burst_lines.replace(
    'const OPTIONAL_EXT_FW_VA_RESERVE:',
    'pub(crate) const OPTIONAL_EXT_FW_VA_RESERVE:',
    1,
)
source = source.replace('__HEADROOM__', headroom_struct)
source = source.replace('__CMD_CLASSES__', '\n'.join(item(graph_source, decl) for decl in ('pub(crate) const fn graph_fw(', 'pub(crate) const fn qinfo_cached(', 'pub(crate) const fn cmd_fw(', 'pub(crate) const fn cmd_shared('))).replace('__SET_DIRTY__',item(resources_source,'pub(crate) fn set_dirty(')).replace('__RENDER_BURST__', render_burst_lines)
graph_types = '\n'.join(
    item(graph_source, decl)
    for decl in (
        "pub(crate) struct StampCell<'a> {",
        "impl<'a> StampCell<'a> {",
        'pub(crate) struct ComputeGraph {',
        'struct QueueSession {',
        'impl QueueSession {',
        'struct QueueObjects {',
        'impl QueueObjects {',
        'fn init_queue(',
        'fn init_notifier(',
        'struct ComputeGraphSession {',
        'impl ComputeGraphSession {',
        'impl ComputeGraph {',
        'pub(crate) struct RenderGraph {',
        'struct RenderGraphSession {',
        'impl RenderGraphSession {',
        'impl RenderGraph {',
    )
).replace('fn new(', 'pub(crate) fn new(').replace('fn init(', 'pub(crate) fn init(')
source = source.replace('__GRAPH_TYPES__', graph_types)
source = source.replace('__ALLOC__',item(graph_source,'pub(crate) fn alloc(')).replace('__ALLOC_WORK__',item(graph_source,'pub(crate) fn alloc_work('))
source = source.replace('__HW__','\n'.join([module(hw,n) for n in ('client','sizes','engine','tuning','pte')] + [l for l in hw.splitlines() if l.startswith('pub(crate) const PAGE: u64')])).replace('__ROOT__',str(production)).replace('__PRIVATE_RW__',hex(private_rw)+'u64').replace('__CLIENT__', '#[derive(Copy,Clone)]\n'+item(graph_source, 'pub(crate) struct Client {')+'\n'+item(graph_source, 'impl Client {'))
vm_rs = (production/'vm.rs').read_text()
max_vms_per_file = next(line for line in vm_rs.splitlines() if line.startswith('const MAX_VMS_PER_FILE: u32 = ')).split('=')[1].strip().rstrip(';')
source = source.replace('__MAX_VMS_PER_FILE__', max_vms_per_file)
# Compile the actual VM reservations, VA limits and self-check extents alongside
# the allocation recorder. Only the alias allocator chooses addresses dynamically.
config = module(hw, 't6031')
assert 'supports_render_scs: false,' in config
assert 'max_mesh_workgroups: 0,' in config and 'deep_sleep: true,' in config
ias = int(search(r'uat_ias: (\d+),', config)[1])
alias = search(r'^\s+(0x[0-9a-f]+\.\.0x[0-9a-f]+),$', alloc_private_in_fn, M)[1]
checks = item(object_source, 'pub(crate) fn self_check(')
def check_pages(name):
    array = search(r'let ' + name + r' = \[(.*?)\];', checks, S)[1]
    return array.count('pte::')

limits = '\n'.join(line for line in hw.splitlines() if match(
    r'pub\(crate\) const (USER_RANGE|UPPER|HOST|HOST_SIZE):', line))
backend = (production / 'mod.rs').read_text()
assert backend.count('check_scs_kernel_range(self.cfg.wide_render_scs(), &kernel_range)?;') == 2
assert 'cfg.wide_render_scs(),' in item(backend, 'fn start_backend(')
assert 'Some(hw::client::dynamic(wide))' in item(object_source, 'pub(crate) fn alloc_dynamic_client(')
source += f'''
mod scs_inputs {{
    use crate::{{Result, EINVAL}};
    use std::ops::Range;
    {limits}
    {module(hw, 'va')}
    pub const IAS: u32 = {ias};
    pub const ALIASES: Range<u64> = {alias};
    pub const HIGH: u64 = {check_pages('window')};
    pub const LOW: u64 = {check_pages('lower')};
    pub mod vm {{
        use std::ops::Range;
        {item(vm_rs, 'pub(crate) fn reserved_ranges(')}
    }}
    pub(crate) {item(backend, 'fn check_scs_kernel_range(')}
    #[path="{production}/fw/initdata.rs"] pub mod initdata;
}}
'''
source += r'''
use g16::rt;
mod render_scs {
    //! Exercise the actual client placements and the allocation recorder together.
    //! Check owners first, then the objects inside each owner, including reserved slack.

    use crate::g16::{
        fw::buffer,
        hw::{client as c, sizes as z, PAGE},
        object::{test_cmds, test_unit_cmds, Factory, Objects},
        pools::{Allocator, PoolSet},
        resources::PbRecordPool,
        slots::{ComputeSlot, PassSlot, Placement},
    };
    use crate::scs_inputs::{self as input, va};
    use crate::{mmu, rt, rt_scs, sync::SetOnce, Result, E2BIG, EBUSY, EINVAL, ENOMEM};
    use std::ops::Range;

    type Span = Range<u64>;

    fn valid(bounds: Span, spans: &mut [Span]) -> bool {
        spans.sort_unstable_by_key(|s| s.start);
        let mut end = bounds.start;
        for s in spans {
            if s.start < end || s.start >= s.end || s.end > bounds.end || (s.start | s.end) % PAGE != 0
            {
                return false;
            }
            end = s.end;
        }
        true
    }

    fn objects(o: &Objects) -> Vec<Span> {
        o.objects
            .iter()
            .filter_map(|obj| {
                let start = obj.gva? - obj.offset as u64;
                Some(start..start.checked_add(obj.mapped as u64).unwrap())
            })
            .collect()
    }

    fn pool_spans(p: Placement, k: u64) -> [Span; 3] {
        let list = p.list(k);
        let free = p.freelist(k);
        [
            p.pool(k)..p.pool(k) + p.pool_bytes() as u64,
            free..free + p.freelist_bytes() as u64,
            list..list + PAGE,
        ]
    }

    fn passes(map: &mut Vec<Span>) {
        assert_eq!((z::BASE_RENDER_SLOTS, z::RENDER_SLOTS), (2, 48));
        for i in 0..z::RENDER_SLOTS as u64 {
            let mut o = Objects::new();
            let pass = PassSlot::new(&mut o, i, 1, &test_cmds(i), 0).unwrap();
            let (stride, tpc, tilemap) = if i < 2 { (32, 16, 8) } else { (8, 2, 1) };
            let slot = c::pass_base(i)..c::pass_base(i + 1);
            assert_eq!(slot.end - slot.start, stride << 20);
            assert_eq!(
                (pass.tpc.size, pass.tilemap.size),
                (tpc << 20, tilemap << 20)
            );
            let mut records = objects(&o);
            assert_eq!(records.len(), 10);
            // The work pages are hints for dynamic lower aliases. Reserve them here too.
            records.push(c::FS_WORK_PAGE + c::pass_off(i)..c::FS_WORK_PAGE + c::pass_off(i) + PAGE);
            records.push(c::TA_WORK_PAGE + c::pass_off(i)..c::TA_WORK_PAGE + c::pass_off(i) + PAGE);
            assert!(valid(slot.clone(), &mut records));
            map.push(slot);
        }
        assert_eq!(c::pass_base(48), 0x703b000000);
    }

    fn compute(map: &mut Vec<Span>, wide: bool) {
        let factory = Factory {
            wide_render_scs: wide,
        };
        assert_eq!(z::COMPUTE_UNITS, 64);
        assert_eq!((z::SCS_COMPUTE_UNITS, z::CT_BUFS), (2, 0));
        assert_eq!(
            c::scs_compute_pool(0)..c::scs_compute_pool(2),
            0x7060000000..0x7080000000
        );
        // Per-VM clustered tilemap sits between render SCS pools and context-0 work aperture.
        assert!(c::CT >= c::scs_render_pool(z::BASE_PB_SLOTS as u64));
        assert!(c::CT + c::CT_SIZE <= 0x70f1000000);
        map.push(c::CT..c::CT + c::CT_SIZE);
        let mut ordinary = Objects::new();
        for k in 0..z::COMPUTE_UNITS as u64 {
            ComputeSlot::new_shared_in(&mut ordinary, &factory, k, &test_unit_cmds(k)).unwrap();
        }
        assert_eq!(objects(&ordinary).len(), 3 * z::COMPUTE_UNITS);
        map.extend(objects(&ordinary));
        let scs = Placement::Scs {
            seeds: rt::MAX_SCS_SEEDS,
        };
        assert_eq!(scs.seeds(), 64512);
        for k in 0..2 {
            let mut o = Objects::new();
            ComputeSlot::new_in(&mut o, &factory, k, k as u32, scs, &test_unit_cmds(k)).unwrap();
            let spans = objects(&o);
            assert_eq!(spans.len(), 6);
            let [pool, free, table] = pool_spans(scs, k);
            assert!(spans.contains(&pool) && spans.contains(&free) && spans.contains(&table));
            assert_eq!(free.end, c::scs_compute_pool(k + 1));
            map.extend(spans);
        }
        // Mutually exclusive shared-pool formats. Each includes all replacement slots.
        for (seeds, count) in [(z::BASE_COMPUTE_SEEDS, 26), (z::T6031_COMPUTE_SEEDS, 6)] {
            let p = Placement::shared_compute(seeds);
            assert_eq!(z::compute_uma_windows(seeds), count);
            p.check().unwrap();
            let mut profile = map.clone();
            for k in 0..count as u64 {
                let mut spans = pool_spans(p, k);
                if count == 6 {
                    let window = c::large_compute_pool(k)..c::large_compute_pool(k + 1);
                    assert_eq!(window.end - window.start, 136 << 20);
                    assert!(valid(window.clone(), &mut spans));
                    profile.push(window);
                } else {
                    profile.extend(spans);
                }
            }
            for owner in &profile[map.len()..] {
                let mut bad = profile.clone();
                bad.push(owner.start..owner.start + PAGE);
                assert!(!valid(c::CLIENT_APERTURE, &mut bad));
            }
            assert!(valid(c::CLIENT_APERTURE, &mut profile));
            profile.push(c::CT..c::CT + c::CT_SIZE);
            assert!(!valid(c::CLIENT_APERTURE, &mut profile));
        }
    }

    fn dynamic_lists(wide: bool) -> Span {
        let range = c::dynamic(wide);
        let stride = buffer::PAGE_LIST_SIZE as u64 + PAGE;
        let count = (range.end - range.start) / stride;
        assert_eq!(count, if wide { 1706 } else { 10922 });
        let mut lists = Vec::new();
        for i in 0..count {
            let start = range.start + i * stride;
            let end = start + buffer::PAGE_LIST_SIZE as u64;
            lists.extend([start..end, end..end + PAGE]);
        }
        assert!(valid(range.clone(), &mut lists));
        lists[0].end += PAGE;
        assert!(!valid(range.clone(), &mut lists));
        let factory = Factory {
            wide_render_scs: wide,
        };
        let records = PbRecordPool::new().unwrap();
        let (first, _) = records.take(&factory).unwrap();
        assert_eq!(first.pages_gpu, range.start);
        records.inner.lock().next_pages_slot = count - 1;
        let (last, _) = records.take(&factory).unwrap();
        assert_eq!(last.pages_gpu + stride, range.start + count * stride);
        assert_eq!(records.take(&factory).err(), Some(ENOMEM));
        range
    }

    fn render(map: &mut Vec<Span>, wide: bool) {
        let factory = Factory {
            wide_render_scs: wide,
        };
        let mut base = Objects::new();
        let pools = PoolSet::new(&mut base, &factory).unwrap();
        for k in z::BASE_PB_SLOTS..z::MAX_VM_PB_SLOTS {
            Allocator::new(&mut base, &factory, k as u64, pools.heap(), Placement::Base).unwrap();
        }
        let mut ordinary = objects(&base);
        assert_eq!(ordinary.len(), 1 + z::MAX_VM_PB_SLOTS * 4);
        assert!(ordinary.contains(&(c::pb_heap(0)..c::pb_heap(1))));
        for k in 0..z::MAX_VM_PB_SLOTS as u64 {
            let pages = c::render_pb_pages(k);
            ordinary.push(pages..pages + c::PB_PAGE_LIST_SIZE);
        }
        map.extend(ordinary);
        let limit = rt::render_geometry(wide).max_seeds;
        assert_eq!(limit, if wide { 130048 } else { 64512 });
        let mut o = Objects::new();
        let pair = pools.scs(&mut o, &factory, limit).unwrap();
        assert_eq!(pair.seeds(), limit);
        let spans = objects(&o);
        assert_eq!(spans.len(), 8);
        for i in 0..2 {
            let pool = c::render_scs_pool(i, wide);
            let free = pool + u64::from(limit) * rt::SEED_BYTES;
            let end = free + rt::freelist_bytes(limit);
            let records = c::scs_render_records(i);
            assert!(spans.contains(&(pool..free)));
            assert!(spans.contains(&(free..end)));
            assert_eq!(end - pool, if wide { 512 << 20 } else { 256 << 20 });
            for off in [c::RENDER_LIST_OFF, c::RENDER_DESCRIPTOR_OFF] {
                assert!(spans.contains(&(records + off..records + off + PAGE)));
            }
        }
        map.extend(spans);
    }

    #[test]
    fn client_map() {
        let [context, hole] = input::vm::reserved_ranges();
        assert_eq!(hole, c::CLIENT_APERTURE);
        assert_eq!(hole, 0x7000000000..0x7100000000);
        assert_eq!(context, 0x1000000000..0x1000010000);
        assert_eq!(PAGE, 1 << 14);
        let top = 1u64 << input::IAS;
        assert_eq!(top, 1 << 42);
        assert_eq!(input::USER_RANGE, PAGE..top - 2 * PAGE);
        let mut exclusions = [context, hole.clone()];
        assert!(valid(input::USER_RANGE, &mut exclusions));
        assert!(valid(c::COMPACT_WINDOW, &mut exclusions));
        for range in exclusions {
            let below = range.start - PAGE;
            for request in [
                range.start..range.start + PAGE,
                range.end - PAGE..range.end,
                below..below + (512 << 20),
                below..range.end + PAGE,
            ] {
                assert_eq!(input::check_scs_kernel_range(true, &request), Err(EINVAL));
                assert_eq!(input::check_scs_kernel_range(false, &request), Ok(()));
            }
            assert!(input::check_scs_kernel_range(true, &(range.start - PAGE..range.start)).is_ok());
            assert!(input::check_scs_kernel_range(true, &(range.end..range.end + PAGE)).is_ok());
        }
        assert_eq!(input::UPPER, !(top - 1));
        assert_eq!(input::HOST_SIZE, 1 << 36);
        assert_eq!(input::HOST, 0xfffffc2000000000);
        assert_eq!(va::SELF_CHECK, 0xfffffc2ff8000000);
        assert_eq!(va::SELF_CHECK_LOWER, 0x70ff000000);
        let host = input::HOST..input::HOST.checked_add(input::HOST_SIZE).unwrap();
        assert_eq!(host.start, input::UPPER + 2 * input::HOST_SIZE);
        assert_eq!(va::FW_ALLOC.start, host.start);
        assert_eq!(va::FW_ALLOC.end, va::SELF_CHECK);
        assert!(valid(
            host,
            &mut [
                va::FW_ALLOC,
                va::SELF_CHECK..va::SELF_CHECK + input::HIGH * PAGE
            ]
        ));
        assert_eq!((input::HIGH, input::LOW), (5, 4));
        assert_eq!(input::ALIASES, 0x70f1000000..va::SELF_CHECK_LOWER);
        // Each of the 64 CDM and 96 TA/FS work images fits one page plus a guard.
        use crate::g16::fw::work::{compute, fs, ta};
        for size in [compute::WORK_SIZE, fs::WORK_SIZE, ta::WORK_SIZE] {
            assert!(size > 0 && size as u64 <= PAGE);
        }
        let mut aliases = Vec::new();
        for i in 0..z::COMPUTE_UNITS + 2 * z::RENDER_SLOTS {
            let p = input::ALIASES.start + i as u64 * 2 * PAGE;
            aliases.extend([p..p + PAGE, p + PAGE..p + 2 * PAGE]);
        }
        assert!(valid(input::ALIASES, &mut aliases));
        assert_eq!(c::dynamic(true), 0x705b000000..0x7060000000);
        assert_eq!(c::dynamic(false), 0x7040000000..0x7060000000);
        for wide in [false, true] {
            // G15C keeps the G15S UMA and parameter object sizes.
            use input::initdata::{id, BOOTSTRAP_START as boot, G15S_26B123 as abi};
            let mut map = vec![
                boot..boot + abi.object_size[id::UMA] as u64,
                boot + 0x8000..boot + 0x8000 + abi.object_size[id::PARAMETER] as u64,
                input::ALIASES,
                va::SELF_CHECK_LOWER..va::SELF_CHECK_LOWER + input::LOW * PAGE,
                dynamic_lists(wide),
            ];
            for k in 0..(z::COMPUTE_UNITS + z::SCS_COMPUTE_UNITS) as u64 {
                let work = c::WORK_PAGE + k * c::CWORK_STRIDE;
                map.push(work..work + PAGE);
            }
            passes(&mut map);
            render(&mut map, wide);
            compute(&mut map, wide);
            assert!(valid(hole.clone(), &mut map));
            // Force a collision with every single recorded owner, including later extensions.
            for i in 0..map.len() {
                let mut bad = map.clone();
                bad.push(map[i].start..map[i].start + PAGE);
                assert!(!valid(hole.clone(), &mut bad), "owner {i}");
            }
            for bad in [
                hole.start - PAGE..hole.start,
                hole.end..hole.end + PAGE,
                hole.start + 1..hole.start + PAGE,
                hole.start..hole.start,
                c::scs_render_pool(1)..c::scs_render_pool(1) + c::WIDE_RENDER_WINDOW,
                c::scs_compute_pool(1)..c::scs_compute_pool(1) + c::WIDE_RENDER_WINDOW,
            ] {
                let mut broken = map.clone();
                broken.push(bad);
                assert!(!valid(hole.clone(), &mut broken));
            }
            println!("wide={wide}: {} owners, each collision rejected", map.len());
        }
    }

    __SCS_POOLS__

    // Only the base pools and the VM's one-time slot participate in ensure_scs.
    struct Arena {
        pools: PoolSet,
        scs: SetOnce<ScsPools>,
    }

    impl Arena {
        __ENSURE_SCS__
    }

    #[test]
    fn queue_replacement() {
        let factory = Factory { wide_render_scs: true };
        let vm = mmu::Vm::new();
        let mut base = factory.objects(&vm);
        let arena = Arena {
            pools: PoolSet::new(&mut base, &factory).unwrap(),
            scs: SetOnce::new(),
        };
        let geometry = rt::render_geometry(factory.wide_render_scs);
        let seeds = |pages: [u16; 2]| rt::ScsSeeds {
            needed: rt_scs::required_seeds(&geometry, 40, &pages).unwrap(),
            pool: rt_scs::pool_seeds(&geometry, 40, pages).unwrap(),
        };
        let first = seeds([989, 0]);
        let both = seeds([989; 2]);
        assert_eq!((first.needed, first.pool), (48640, 88576));
        assert_eq!((both.needed, both.pool), (88576, 88576));
        arena.ensure_scs(&factory, &vm, first).unwrap();
        let installed = || &arena.scs.as_ref().unwrap().pools;
        assert_eq!(installed().seeds(), 88576);
        let owners = || [0, 1].map(|i| installed().unit(i).unwrap().uma_lease());
        let original = owners();

        // The single stage fits even though a fresh pool would reserve more.
        let later = seeds([1509, 0]);
        assert_eq!((later.needed, later.pool), (69120, 130048));
        arena.ensure_scs(&factory, &vm, later).unwrap();
        assert_eq!(installed().seeds(), 88576);
        for (old, current) in original.iter().zip(owners()) {
            assert!(crate::sync::Arc::ptr_eq(old, &current));
        }

        // Adding the other stage must reuse both owners, even after a refused growth.
        arena.ensure_scs(&factory, &vm, both).unwrap();
        assert_eq!(arena.ensure_scs(&factory, &vm, seeds([1509; 2])), Err(E2BIG));
        assert_eq!(installed().seeds(), 88576);
        arena.ensure_scs(&factory, &vm, both).unwrap();
        for (old, current) in original.iter().zip(owners()) {
            assert!(crate::sync::Arc::ptr_eq(old, &current));
        }
    }

    #[test]
    fn concurrent_render_pools() {
        use crate::g16::object::FAIL_FW_ALLOC;

        let factory = Factory {
            wide_render_scs: true,
        };
        let mut base = Objects::new();
        let pools = PoolSet::new_with_slots(&mut base, &factory, [5, 9]).unwrap();
        let mut o = Objects::new();
        for seeds in [0, 88575, 130049, 130560, u32::MAX] {
            assert_eq!(pools.scs(&mut o, &factory, seeds).err(), Some(E2BIG));
            assert!(o.objects.is_empty());
        }
        assert_eq!(pools.scs(&mut o, &Factory, 88576).err(), Some(E2BIG));
        assert_eq!(Placement::Scs { seeds: 88576 }.check(), Err(E2BIG));
        assert_eq!(Placement::Scs { seeds: 65024 }.check(), Err(E2BIG));

        // Warm descriptor leases, then interrupt each private allocation of both owners.
        let mut warm = Objects::new();
        drop(pools.scs(&mut warm, &factory, 88576).unwrap());
        drop(warm);
        for n in 1..=8 {
            let mut partial = Objects::new();
            FAIL_FW_ALLOC.with(|f| f.set(n));
            assert_eq!(pools.scs(&mut partial, &factory, 88576).err(), Some(ENOMEM));
        }
        let pair = pools.scs(&mut o, &factory, 88576).unwrap();
        let a = pair.prepare(0, 1).unwrap();
        let b = pair.prepare(1, 2).unwrap();
        assert_ne!(a.uma_mgr, b.uma_mgr);
        assert_ne!(a.submitted_fw, b.submitted_fw);
        assert_eq!([a.parameter_id, b.parameter_id], [5, 9]);
        let at = |gva| o.objects.iter().find(|x| x.gva == Some(gva)).unwrap();
        for (i, start) in [0x70d0000000u64, 0x703b000000].into_iter().enumerate() {
            let state = start + (346 << 20);
            let list = c::scs_render_records(i as u64) + c::RENDER_LIST_OFF;
            assert_eq!(at(start).size, 346 << 20);
            assert_eq!(at(state).size, 4 << 20);
            assert_eq!(at(list).size, PAGE as usize);
            let lease = pair.unit(i).unwrap().uma_lease();
            let d = &lease.descriptor;
            assert_eq!(d.r64(0x14).unwrap(), state);
            assert_eq!(d.r32(0x1c).unwrap(), 0x80000);
            assert_eq!(d.r32(0x24).unwrap(), 88576);
            assert_eq!(d.r32(0x2c).unwrap(), 88576);
            assert_eq!(d.r64(0x30).unwrap(), list);
            assert_eq!(d.r32(0x48).unwrap(), 1384);
            for row in 0..173 {
                let addr = start + ((row as u64) << 21);
                assert_eq!(at(list).r64(row * 64).unwrap(), addr | (1 << 61));
            }
            assert_eq!(at(list).r64(173 * 64).unwrap(), 0);
            assert_eq!(at(state).r64(0).unwrap(), start);
            assert_eq!(at(state).r64(88575 * 8).unwrap(), state - 4096);
            assert_eq!(at(state).r64(88576 * 8).unwrap(), 0);
            // The independent table capacity check also refuses a short object.
            let short = crate::g16::object::FwObject::view(at(list), 0, 173 * 64 - 1).unwrap();
            assert_eq!(
                crate::g16::slots::init_uma_rows(&short, start, 88576),
                Err(EINVAL)
            );
        }
        pair.publish_batch(0, a.uma_submitted, 1).unwrap();
        pair.publish_batch(1, b.uma_submitted, 1).unwrap();
        for i in 0..2 {
            assert!(!pair.retired(i).unwrap());
            assert_eq!(pair.prepare(i, 3).err(), Some(EBUSY));
        }
        pair.note_retired(1, b.uma_submitted, 1).unwrap();
        assert!(pair.retired(1).unwrap());
        assert!(!pair.retired(0).unwrap());
        pair.note_retired(0, a.uma_submitted, 1).unwrap();
        assert!(pair.retired(0).unwrap());
    }
}
'''
source = source.replace('__SCS_POOLS__', item(resources_source, 'pub(crate) struct ScsPools {'))
source = source.replace('__ENSURE_SCS__', item(resources_source, 'fn ensure_scs('))
(out/'check-resources.rs').write_text(source)
log = ''
for command in [
    rustc() + [ '--edition=2021', '--test', str(out/'check-resources.rs'), '-o', str(out/'check-resources')],
    [str(out/'check-resources'), '--nocapture'],
]:
    result = subprocess.run(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    log += result.stdout
    print(result.stdout, end='')
    (out/'resource-host.log').write_text(log)
    if result.returncode:
        raise SystemExit(result.returncode)
files = ['object.rs', 'rt.rs', 'graph.rs', 'slots.rs', 'pools.rs', 'pools/lifetime.rs', 'pools/uma_shrink.rs', 'fw/buffer.rs', 'fw/graph.rs', 'fw/work.rs', 'hw.rs', 'resources.rs', 'budget.rs', 'mod.rs', 'poll.rs', 'vm.rs']
test_count = int(next(line.split()[3] for line in log.splitlines() if line.startswith('test result: ok.')))
(out/'resource-host.json').write_text(json.dumps({
    'result': 'pass', 'tests': test_count,
    'scope': 'Actual production allocation, initialization and lifetime code against a CPU-only backing recorder; no hardware qualification.',
    'private_rw_pte': hex(private_rw),
    'private_rw_reference': 'Qualified J713 NC read/write leaf attributes',
    'source': {f: hashlib.sha256((production/f).read_bytes()).hexdigest() for f in files},
}, indent=2) + '\n')
