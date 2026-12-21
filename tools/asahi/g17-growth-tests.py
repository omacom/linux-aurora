#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Production growth abort/commit/vacancy at controlled allocation/MMIO boundaries."""
from pathlib import Path
import os
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2] / 'drivers/gpu/drm/asahi/g17'
def item(source, signature):
    start=source.index(signature);begin=source.index('{',start);depth=1;end=begin+1
    while depth:
        depth+=(source[end]=='{')-(source[end]=='}');end+=1
    return source[start:end]


def fixture():
    source = (ROOT / 'queue/compute.rs').read_text()
    text = r'''
#![allow(dead_code)]
use std::sync::{Arc,atomic::{AtomicU32,AtomicUsize,Ordering}};
type Result<T=()> = std::result::Result<T,i32>;
const EIO:i32=-5;const EBUSY:i32=-16;const EINVAL:i32=-22;
fn now_ns()->u64{123}
struct Context {live:Arc<AtomicUsize>}
// Live firmware-page sets: a parked ring's owner pages are freed exactly once.
static PAGES:AtomicUsize=AtomicUsize::new(0);
struct FirmwarePages;
impl Clone for FirmwarePages {fn clone(&self)->Self{PAGES.fetch_add(1,Ordering::SeqCst);FirmwarePages}}
impl Drop for FirmwarePages {fn drop(&mut self){assert!(PAGES.fetch_sub(1,Ordering::SeqCst)>0,"pages freed twice");}}
impl Context {fn note_compute_binding(&self,_:bool){} fn retain_firmware_pages(&self)->FirmwarePages{PAGES.fetch_add(1,Ordering::SeqCst);FirmwarePages} fn new(live:&Arc<AtomicUsize>)->Arc<Self>{live.fetch_add(1,Ordering::SeqCst);Arc::new(Self{live:live.clone()})}}
impl Drop for Context {fn drop(&mut self){self.live.fetch_sub(1,Ordering::SeqCst);}}
struct Binding {context:Arc<Context>,pool_alias:Option<u64>,descriptors:Option<u64>}
struct Previous {context:Arc<Context>,binding:Option<Binding>,publication:Option<(u64,u64)>,moved:bool}
// A G17P compute pool is sized in blocks; M5's geometry does not reach this queue.
#[derive(Clone,Copy,Debug,PartialEq)] enum ComputeCapacity{Blocks(usize)}
#[derive(Clone,Copy,PartialEq)] enum PoolPhase{Populated,ReleaseSent(u32),Vacant}
struct Fifo {len:usize}
struct Graph;
impl Graph {fn set_owner(&mut self,_:&Context)->Result{Ok(())}}
struct ReaderHint; impl ReaderHint {fn has_readers(&self,count:&AtomicU32)->bool{count.load(Ordering::Acquire)!=0}}
struct Queue {
 owner:Option<u64>,channel_index:u8,binding_noted:bool,installed:bool,growing:bool,channel_error:bool,growth:Option<ComputeCapacity>,free_list_generation:u64,config_cache:Option<()>,configuration:Option<()>,retained_owner:Option<FirmwarePages>,
 pool_phase:PoolPhase,release_sent_ns:Option<u64>,pool:Pool,binding:Option<Binding>,previous:Option<Previous>,graph:Graph,
 active:Fifo,replays:Fifo,quarantined:bool,released:bool,retirement_ready:bool,
 retired_by_teardown:bool,released_at:u64,exit:Option<()>,needs_fresh_backing:bool,
 source_hint:ReaderHint,source_readers:AtomicU32,backing_owner:Option<u64>,newest_kick:Option<u64>,newest_work:Option<Arc<WorkStateLease>>,
}
fn idle(live:&Arc<AtomicUsize>)->Queue{Queue{owner:Some(1),channel_index:0,binding_noted:false,installed:true,growing:false,channel_error:false,growth:None,
 free_list_generation:1,config_cache:Some(()),configuration:None,retained_owner:None,pool_phase:PoolPhase::Populated,release_sent_ns:None,pool:Pool{pages:Some(Pages(10,21)),fail:false},
 binding:Some(Binding{context:Context::new(live),pool_alias:Some(1),descriptors:Some(2)}),previous:None,graph:Graph,
 active:Fifo{len:0},replays:Fifo{len:0},quarantined:false,released:false,retirement_ready:true,
 retired_by_teardown:false,released_at:0,exit:None,needs_fresh_backing:false,source_hint:ReaderHint,source_readers:AtomicU32::new(0),backing_owner:Some(1),newest_kick:None,newest_work:None}}
impl Queue {
 fn kill_unfinished(&self)->bool{false}
 fn clear_binding_note(&mut self){if self.binding_noted{if let Some(binding)=&self.binding{binding.context.note_compute_binding(false);}self.binding_noted=false;}}
 fn clear_owner(&mut self,stamp:bool){self.clear_binding_note();self.owner=None;self.channel_index=0;if stamp{self.released_at=now_ns();}}
''' + item(source,'pub(crate) fn release_owner(') + item(source,'pub(crate) fn reusable(') + '\n}\n'
    methods = '\n'.join(item(source, sig) for sig in ['pub(crate) fn begin_growth(', 'pub(crate) fn finish_growth(', 'pub(crate) fn growth_token(', 'pub(crate) fn abort_growth(', 'pub(crate) fn observe_vacancy(', 'fn park_if_owed(']) 
    replace = item((ROOT / 'freelist.rs').read_text(), 'pub(crate) fn replace_pages(')
    observe = item((ROOT / 'runtime.rs').read_text(), 'pub(super) fn observe_pool_releases(').replace('pub(super) ', '').replace('super::initdata::', 'initdata::').replace('super::channel::', 'g17::channel::')
    return text + r'''
const EAGAIN:i32=-11;const EFAULT:i32=-14;
static CONSUMER:AtomicU32=AtomicU32::new(0);
static PRODUCER:AtomicU32=AtomicU32::new(3);
// A page list's address and its block count.
struct Pages(u64,usize);
struct PoolDescriptor;
impl Pages {
 fn page_list_va(&self)->u64{self.0}
 fn fits_capacity(&self,required:ComputeCapacity)->bool{let ComputeCapacity::Blocks(blocks)=required;self.1>=blocks}
 fn descriptor(&self,_:u16)->Result<PoolDescriptor>{Ok(PoolDescriptor)}
}
mod mmu {pub type KernelMapping=u64;}
mod g17 {
 pub fn now_ns()->u64{crate::now_ns()}
 pub mod channel {pub fn observe_control(_:u32,_:u32){}}
 pub mod freelist {pub(crate) use crate::Pages; pub fn control_consumed(c:u32,_:u32,t:u32)->crate::Result<bool>{Ok(c==t)}}
 pub mod initdata {
  pub struct InitData {pub fail:bool}
  impl InitData {
   pub fn control_consumer(&self)->crate::Result<&crate::AtomicU32>{Ok(&crate::CONSUMER)}
   pub fn control_producer(&self)->crate::Result<&crate::AtomicU32>{Ok(&crate::PRODUCER)}
   pub fn install_compute_pool(&self,_:crate::PoolDescriptor)->crate::Result{if self.fail{Err(crate::EIO)}else{Ok(())}}
  }
 }
}
use std::sync::atomic::fence;
use g17::initdata;
struct Pool {pages:Option<Pages>,fail:bool}
impl Pool {
 fn id(&self)->u16{1}
 fn release_record(&self,generation:u64)->u64{generation}
 fn take_pages(&mut self)->Option<Pages>{self.pages.take()}
 fn write_pages(&mut self,_:&Pages)->Result{if self.fail{Err(EIO)}else{Ok(())}}
''' + replace + r'''
}
enum ControlRecord {FreeListRelease(u64)}
static LAST_RELEASE_GEN:std::sync::atomic::AtomicU64=std::sync::atomic::AtomicU64::new(0);
struct Rings;
impl Rings {fn publish_control(_:&initdata::InitData,record:&ControlRecord)->Result<u32>{let ControlRecord::FreeListRelease(gen)=*record;LAST_RELEASE_GEN.store(gen,Ordering::SeqCst);Ok(3)}}
struct Vacated {_alias:Option<u64>,pages:Option<Pages>,_descriptors:Option<u64>,ring:Option<u64>,park:Option<ParkedRing>,_kit:Option<()>,owner:Option<u64>,returns:Option<()>}
// The owners' spare backing: what a queue gives back stays its owner's while it has commands.
fn keep_backing(_:&(),_:&mut Vacated){}
impl Vacated {
 fn parked(ring:ParkedRing)->Self{Self{_alias:None,pages:None,_descriptors:None,ring:None,park:Some(ring),_kit:None,owner:None,returns:None}}
 fn take_park(&mut self)->Option<ParkedRing>{self.park.take()}
}
thread_local!{static STAMP:std::cell::Cell<u32>=std::cell::Cell::new(0);}
impl Graph {fn vacate_ring(&mut self)->Option<u64>{Some(1)} fn stamp(&self)->Result<u32>{Ok(STAMP.with(|s|s.get()))}}
mod retirement {
 pub fn stamp_covers(word:u32,kick:u64)->bool{let d=word.wrapping_sub((kick as u32).wrapping_shl(8));d&0xff==0&&d<0x8000_0000}
}
struct WorkStateLease; impl WorkStateLease {fn stamps_due(&self)->Result<bool>{Ok(true)}}
type DescriptorRing=u64;
struct ParkedRing {_ring:u64,_owner:Option<FirmwarePages>,qid:u8,newest_kick:u64,work:Option<Arc<WorkStateLease>>}
''' + item(source,'fn stamp_owed(') + '\n' + item(source,'fn ring_owed(') + '\nimpl ParkedRing {\n' + item(source,'pub(crate) fn qid(&self) -> u8 {\n        self.qid') + '\n' + item(source,'pub(crate) fn releasable(') + '\n}\n' + r'''
''' + '#[derive(Clone, Copy)]\n' + item(source, 'pub(crate) struct Growth') + r'''
impl Queue {
 fn qid(&self)->u8{7}
 fn stores_due(&self)->Option<bool>{None}
 fn owes_stamps(&self)->bool{false}
 fn stamp(&self)->Option<u32>{self.graph.stamp().ok()}
''' + methods + r'''
}
struct Entry {queue:Option<Box<Queue>>}
struct Parked(Vec<ParkedRing>);
impl Parked {
 fn len(&self)->usize{self.0.len()}
 fn swap_remove(&mut self,i:usize)->ParkedRing{self.0.swap_remove(i)}
 fn push_within_capacity(&mut self,r:ParkedRing)->std::result::Result<(),ParkedRing>{if self.0.len()<compute::MAX_PARKED{self.0.push(r);Ok(())}else{Err(r)}}
}
impl std::ops::Index<usize> for Parked {type Output=ParkedRing; fn index(&self,i:usize)->&ParkedRing{&self.0[i]}}
impl std::ops::IndexMut<usize> for Parked {fn index_mut(&mut self,i:usize)->&mut ParkedRing{&mut self.0[i]}}
mod compute {pub(crate) use super::{ParkedRing,Vacated}; pub const MAX_PARKED:usize=1;}
struct Registry {compute:Vec<Option<Entry>>,reserves:(),parked:Parked}
struct DeferredBatch {vacated:Vec<Vacated>,capacity:usize}
impl DeferredBatch {
 fn vacated_room(&self)->bool{self.vacated.len()<self.capacity}
 fn defer_vacated(&mut self,v:Vacated){assert!(self.vacated_room());self.vacated.push(v)}
}
impl Registry {
 fn render_owes_stamps(&self)->bool{false}
 fn withheld(&self)->bool{self.compute.iter().flatten().filter_map(|e|e.queue.as_deref()).any(|q|q.owes_stamps())||self.render_owes_stamps()}
''' + observe + r'''
}
fn main(){
 let live=Arc::new(AtomicUsize::new(0));let init=initdata::InitData{fail:false};
 for close_first in [false,true] {for consumed_first in [false,true] {
  let mut q=idle(&live);q.retirement_ready=true;
  assert!(q.begin_growth(&init,ComputeCapacity::Blocks(40)).unwrap());let token=q.growth_token().unwrap();
  assert!(q.growing);assert!(q.pool_phase==PoolPhase::ReleaseSent(3));
  assert_eq!(q.release_sent_ns,Some(now_ns()),"exact publication starts the release deadline");
  assert_eq!(q.abort_growth(Growth{qid:8,phase:token.phase}).unwrap(),None,"wrong physical queue");
  assert_eq!(q.abort_growth(Growth{qid:token.qid,phase:PoolPhase::ReleaseSent(4)}).unwrap(),None,"stale release transaction");
  assert!(q.growing);
  assert!(q.begin_growth(&init,ComputeCapacity::Blocks(40)).is_err(),"another builder cannot steal growth");
  if close_first {q.release_owner().unwrap();}
  CONSUMER.store(if consumed_first{3}else{2},Ordering::SeqCst);
  assert!(q.observe_vacancy(CONSUMER.load(Ordering::SeqCst),3,false,true).unwrap().is_none(),"live builder owns growth");
  // Timeout, epoch invalidation, notify/MMIO error all run this same abort.
  assert_eq!(q.abort_growth(token).unwrap(),Some(false));
  assert!(!q.growing);assert!(q.owner.is_none());assert_eq!(q.growth,None);
  assert_eq!(q.abort_growth(token).unwrap(),None);
  assert!(q.pool.pages.is_some(),"abort must retain backing");
  assert_eq!(q.release_sent_ns,Some(now_ns()),"abort must not refresh or discard an owned deadline");
  assert!(!q.reusable(),"published release still owns backing");
  let mut registry=Registry{compute:vec![Some(Entry{queue:Some(Box::new(q))})],reserves:(),parked:Parked(vec![])};
  let mut deferred=DeferredBatch{vacated:vec![],capacity:0};
  assert_eq!(registry.observe_pool_releases(&init,&mut deferred).unwrap(),0,"collector pressure retains mappings");
  deferred.capacity=1;
  let freed=registry.observe_pool_releases(&init,&mut deferred).unwrap();
  assert_eq!(freed,usize::from(consumed_first));
  CONSUMER.store(3,Ordering::SeqCst);
  if !consumed_first {assert_eq!(registry.observe_pool_releases(&init,&mut deferred).unwrap(),1);}
  let q=registry.compute[0].as_ref().unwrap().queue.as_ref().unwrap();
  assert!(q.pool_phase==PoolPhase::Vacant);assert!(q.reusable());
  assert_eq!(q.release_sent_ns,None,"only the consumed release clears its deadline");
  assert_eq!(deferred.vacated[0].pages.as_ref().unwrap().0,10);
  drop(registry);drop(deferred);assert_eq!(live.load(Ordering::SeqCst),0);
 }}
 for failure in 0..2 {
  let mut q=idle(&live);q.retirement_ready=true;q.begin_growth(&init,ComputeCapacity::Blocks(40)).unwrap();
  let token=q.growth_token().unwrap();CONSUMER.store(3,Ordering::SeqCst);
  let mut pages=Some(Pages(20,40));let mut alias=Some(30);
  q.pool.fail=failure==0;
  assert!(q.finish_growth(&initdata::InitData{fail:failure==1},&mut pages,&mut alias).is_err());
  assert_eq!(pages.as_ref().unwrap().0,20,"failed rearm preserves tentative pages");
  assert_eq!(q.pool.pages.as_ref().unwrap().0,10,"failed rearm preserves old pages");
  assert_eq!(alias,Some(30));assert_eq!(q.binding.as_ref().unwrap().pool_alias,Some(1));
  q.abort_growth(token).unwrap();assert!(q.observe_vacancy(3,3,false,true).unwrap().is_some());
 }
 let mut q=idle(&live);q.retirement_ready=true;q.begin_growth(&init,ComputeCapacity::Blocks(40)).unwrap();
 assert_eq!(LAST_RELEASE_GEN.load(Ordering::SeqCst),1,"release carries the previously registered generation");
 assert_eq!(q.free_list_generation,2,"growth release advances the free-list generation");
 assert!(q.config_cache.is_none(),"growth release invalidates the cached QueueConfig");
 let token=q.growth_token().unwrap();let mut pages=Some(Pages(20,39));let mut alias=Some(30);
 // The fresh backing must hold what the growth began for.
 assert_eq!(q.finish_growth(&init,&mut pages,&mut alias).err(),Some(EAGAIN),"undersized backing must not commit");
 assert!(q.growing);assert_eq!(q.pool.pages.as_ref().unwrap().0,10);assert_eq!(alias,Some(30));
 let mut pages=Some(Pages(20,40));
 let old=q.finish_growth(&init,&mut pages,&mut alias).unwrap();
 assert_eq!(q.release_sent_ns,None,"committed replacement clears the witnessed release deadline");
 assert_eq!(old.pages.unwrap().0,10);assert_eq!(old._alias,Some(1));assert!(pages.is_none());assert!(alias.is_none());
 assert_eq!(q.pool.pages.as_ref().unwrap().0,20);assert_eq!(q.abort_growth(token).unwrap(),None,"committed growth cannot be aborted");
 // A ring the firmware may still store through is parked, and the queue is vacant at once.
 STAMP.with(|s|s.set(0x4d00));
 let mut q2=idle(&live);q2.retirement_ready=true;q2.newest_kick=Some(0x50);q2.release_owner().unwrap();
 q2.pool_phase=PoolPhase::ReleaseSent(3);CONSUMER.store(3,Ordering::SeqCst);
 let mut registry=Registry{compute:vec![Some(Entry{queue:Some(Box::new(q2))})],reserves:(),parked:Parked(vec![])};
 let mut deferred=DeferredBatch{vacated:vec![],capacity:4};
 assert_eq!(registry.observe_pool_releases(&init,&mut deferred).unwrap(),1);
 assert_eq!(registry.parked.len(),1,"an owed ring is parked, not returned");
 assert!(deferred.vacated[0].ring.is_none(),"the parked ring is not dropped");
 {let q=registry.compute[0].as_mut().unwrap().queue.as_mut().unwrap();assert!(q.pool_phase==PoolPhase::Vacant);assert!(q.newest_kick.is_none());
  // The next owner's bind drops the exited owner's binding and retained pages: the parked ring
  // still keeps the pages its late completions run in.
  drop(q.binding.take());drop(q.retained_owner.take());}
 assert_eq!(PAGES.load(Ordering::SeqCst),1,"a parked ring keeps its owner's firmware pages");
 assert_eq!(registry.observe_pool_releases(&init,&mut deferred).unwrap(),0,"still owed");
 STAMP.with(|s|s.set(0x5000));
 assert_eq!(registry.observe_pool_releases(&init,&mut deferred).unwrap(),1,"released once the stamp covers it");
 assert_eq!(registry.parked.len(),0);assert!(deferred.vacated.last().unwrap().park.is_some());
 assert_eq!(PAGES.load(Ordering::SeqCst),1,"kept until the released ring is dropped off-lock");
 drop(deferred);assert_eq!(PAGES.load(Ordering::SeqCst),0,"freed once with the released ring");
 // An exited owner's queue (binding detached) parks with its retained pages.
 STAMP.with(|s|s.set(0x4d00));
 let mut q3=idle(&live);q3.retirement_ready=true;q3.newest_kick=Some(0x50);q3.release_owner().unwrap();
 q3.binding=None;q3.retained_owner=Some(FirmwarePages);PAGES.fetch_add(1,Ordering::SeqCst);
 q3.pool_phase=PoolPhase::ReleaseSent(3);
 let mut registry=Registry{compute:vec![Some(Entry{queue:Some(Box::new(q3))})],reserves:(),parked:Parked(vec![])};
 let mut deferred=DeferredBatch{vacated:vec![],capacity:4};
 assert_eq!(registry.observe_pool_releases(&init,&mut deferred).unwrap(),1);
 drop(registry.compute[0].as_mut().unwrap().queue.as_mut().unwrap().retained_owner.take());
 assert_eq!(PAGES.load(Ordering::SeqCst),1,"an exited owner's retained pages stay with its parked ring");
 drop(registry);drop(deferred);assert_eq!(PAGES.load(Ordering::SeqCst),0);
 println!("PASS production growth: abort before/after consumption and close; stale witness/collector preserve backing; failed row/header rearm preserves both owners; commit invalidates abort token; an owed ring is parked with the queue vacant and its owner's firmware pages, released once covered");
}
'''


def main():
    source = fixture()
    runtime = (ROOT / 'runtime.rs').read_text()
    assert 'growth = queue.growth_token();' in runtime and 'queue.abort_growth(token)' in runtime
    cases = [('fixed', source),
             ('missing-abort-transfer', source.replace('self.growing = false;\n        self.growth = None;\n        self.release_owner().map(Some)', 'self.release_owner().map(Some)')),
             ('ignore-growth-target', source.replace('if !pages.as_ref().ok_or(EINVAL)?.fits_capacity(target) {', 'if false {')),
             ('ignore-consumption', source.replace('if !crate::g17::freelist::control_consumed(consumer, producer, cursor)? {', 'if false {')),
             ('ignore-collector-pressure', source.replace('if !deferred.vacated_room() { break; }', '')),
             ('park-without-owner', source.replace('let owner = self.binding.as_ref()', 'let owner: Option<FirmwarePages> = None; let _ = self.binding.as_ref()')),
             ('park-nothing', source.replace('if owed && !park_room {', 'if false {').replace('(Some(ring), Some(newest_kick)) if owed =>', '(Some(ring), Some(newest_kick)) if false =>'))]
    with tempfile.TemporaryDirectory(prefix='g17-growth-') as tmp:
        for name, code in cases:
            path=Path(tmp)/(name+'.rs');path.write_text(code);binary=path.with_suffix('')
            subprocess.run([os.environ.get('RUSTC','rustc'),'--edition=2021','-Awarnings',str(path),'-o',str(binary)],check=True)
            result=subprocess.run([str(binary)],capture_output=True,text=True,timeout=15)
            if name!='fixed':
                assert code!=source,f'vacuous mutation: {name}'
            if name=='fixed':
                assert result.returncode==0,result.stderr
                print(result.stdout.strip())
            else:
                assert result.returncode!=0,name
                print('PASS negative control:',name)

if __name__=='__main__':main()
