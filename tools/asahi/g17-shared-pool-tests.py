#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Compile production pressure reclaim with mock firmware/mapping boundaries.

The production eligibility loop must retain backing until release consumption,
exclude every borrower and defer mapping destruction until outside the lock.
"""
from pathlib import Path
import os
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2] / 'drivers/gpu/drm/asahi/g17'


def item(source, signature):
    start = source.index(signature)
    begin = source.index('{', start)
    depth, end = 1, begin + 1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[start:end]


def fixture():
    method = item((ROOT / 'runtime/render.rs').read_text(), 'pub(super) fn reclaim_idle_render_pools(').replace('pub(super) ', '')
    return r'''
#![allow(dead_code)]
use std::sync::{Arc, Mutex, atomic::{AtomicUsize, Ordering}};
type Result<T=()> = std::result::Result<T,i32>;
const EIO:i32=-5;
mod g17 {pub mod initdata {pub struct InitData;}}
struct Backing(Arc<AtomicUsize>);
impl Backing {fn new(used:&Arc<AtomicUsize>)->Self {used.fetch_add(1,Ordering::SeqCst);Self(used.clone())}}
impl Drop for Backing {fn drop(&mut self) {self.0.fetch_sub(1,Ordering::SeqCst);}}
struct Pool {id:u16, backing:Mutex<Option<Backing>>}
impl Pool {
 fn id(&self)->u16 {self.id}
 fn control_va(&self)->u64 {0}
 fn vacant(&self)->bool {self.backing.lock().unwrap().is_none()}
 fn vacate(&self)->Option<Backing> {self.backing.lock().unwrap().take()}
}
struct Context;
struct Pair {idle:Result<bool>}
impl Pair {fn context(&self)->&Context {&Context} fn idle_for_context(&self,_:&Context)->Result<bool>{self.idle}}
struct Reservation {owner:u64}
struct Entry {reservation:Reservation,pool:Option<Arc<Pool>>,pair:Option<Pair>,constructing:bool,growing:bool,preparing:Option<()>,pending_error:Option<()>,pending_timeout:bool}
struct Pools {consumed:bool,registered:bool}
impl Pools {fn observe(&mut self,_:&g17::initdata::InitData)->Result{Ok(())} fn released(&self,_:u32,_:u64)->bool{!self.registered||self.consumed}}
struct Render {entries:Vec<Option<Entry>>,pools:Pools}
struct Admission {active:bool}
impl Admission {fn owner_active(&self,_:u64)->bool {self.active}}
struct Registry {render:Render,admission:Admission}
struct DeferredBatch {backing:Vec<Backing>,cap:usize}
impl DeferredBatch {
 fn render_backing_room(&self)->bool{self.backing.len()<self.cap}
 fn defer_render_backing(&mut self,b:Backing){self.backing.push(b)}
 fn finish(&mut self){self.backing.clear()}
}
impl Registry {
''' + method + r'''
}
fn state(used:&Arc<AtomicUsize>,count:usize)->Registry {
 let entries=(0..count).map(|id|Some(Entry {
  reservation:Reservation{owner:id as u64+1},
  pool:Some(Arc::new(Pool{id:id as u16,backing:Mutex::new(Some(Backing::new(used)))})),
  pair:Some(Pair{idle:Ok(true)}),constructing:false,growing:false,preparing:None,pending_error:None,pending_timeout:false,
 })).collect();
 Registry {render:Render{entries,pools:Pools{consumed:true,registered:true}},admission:Admission{active:false}}
}
fn main(){
 let used=Arc::new(AtomicUsize::new(0));
 for guard in 0..10 {
  let mut registry=state(&used,1);
  let mut deferred=DeferredBatch{backing:vec![],cap:4};
  match guard {
   0=>registry.render.pools.consumed=false,
   1=>registry.admission.active=true,
   2=>registry.render.entries[0].as_mut().unwrap().constructing=true,
   3=>registry.render.entries[0].as_mut().unwrap().growing=true,
   4=>registry.render.entries[0].as_mut().unwrap().preparing=Some(()),
   5=>registry.render.entries[0].as_mut().unwrap().pending_error=Some(()),
   6=>registry.render.entries[0].as_mut().unwrap().pending_timeout=true,
   7=>registry.render.entries[0].as_mut().unwrap().pair.as_mut().unwrap().idle=Ok(false),
   8=>deferred.cap=0,
   9=>registry.render.entries.push(Some(Entry{reservation:Reservation{owner:1},pool:None,pair:None,constructing:true,growing:false,preparing:None,pending_error:None,pending_timeout:false})),
   _=>unreachable!(),
  }
  registry.reclaim_idle_render_pools(&g17::initdata::InitData,&mut deferred).unwrap();
  assert!(deferred.backing.is_empty(),"guard {} must retain pool backing",guard);
  assert!(!registry.render.entries[0].as_ref().unwrap().pool.as_ref().unwrap().vacant());
  assert_eq!(used.load(Ordering::SeqCst),1);
  drop(registry);assert_eq!(used.load(Ordering::SeqCst),0);
 }
 for _ in 0..512 {
  let mut registry=state(&used,4);
  let mut deferred=DeferredBatch{backing:vec![],cap:4};
  registry.reclaim_idle_render_pools(&g17::initdata::InitData,&mut deferred).unwrap();
  assert_eq!(deferred.backing.len(),4);
  assert_eq!(used.load(Ordering::SeqCst),4,"mapping destruction must remain off-lock");
  registry.reclaim_idle_render_pools(&g17::initdata::InitData,&mut deferred).unwrap();
  assert_eq!(deferred.backing.len(),4,"vacant pools cannot double-return");
  deferred.finish();assert_eq!(used.load(Ordering::SeqCst),0);
 }
 let mut unregistered=state(&used,1);
 unregistered.render.pools.registered=false;unregistered.render.pools.consumed=false;
 let mut deferred=DeferredBatch{backing:vec![],cap:4};
 unregistered.reclaim_idle_render_pools(&g17::initdata::InitData,&mut deferred).unwrap();
 assert_eq!(deferred.backing.len(),1,"never-registered backing has no firmware reference");
 deferred.finish();assert_eq!(used.load(Ordering::SeqCst),0);
 println!("PASS 512 four-client pool-sharing cycles and ten witness/borrower/collector guards; backing returns to baseline off-lock");
}
'''


def callers():
    """The reclaim only returns backing its batch has room for: both capacity
    waits must hand it a batch with room for both vacated compute pools and
    render pool backing, scale the lower-VA threshold to the GPU's pool span,
    and wake/retry immediately when backing is freed."""
    runtime = (ROOT / 'runtime.rs').read_text()
    submit = (ROOT / 'runtime/render/submit.rs').read_text()
    room = item(runtime, '    fn reclaim() -> Result<Self>')
    assert 'batch.vacated = KVVec::with_capacity(QIDS' in room, room
    assert 'batch.render = KVVec::with_capacity(crate::hw::t8140::queues::RENDER_SLOTS' in room, room
    for text, signature in [(runtime, '    fn reclaim_capacity('), (submit, '    pub(super) fn reclaim_render_capacity(')]:
        body = item(text, signature)
        assert 'reclaim_idle_render_pools(' in body, signature
        assert 'DeferredBatch::reclaim()?' in body and 'DeferredBatch::publication()' not in body, signature
        assert 'self.lower_window_short(' in body and 'if pools {' in body, signature
        assert 'self.shared.channels.notify()' in body, signature
        assert 'self.shared.queue_events()' in body, signature
    render_reclaim = item(submit, '    pub(super) fn reclaim_render_capacity(')
    assert 'Ok(freed)' in render_reclaim and 'published != 0\n' not in render_reclaim, render_reclaim
    assert 'self.render.len() < self.render.capacity()' in item(runtime, '    pub(super) fn render_backing_room('), 'room rule'
    assert 'self.vacated.len() < self.vacated.capacity()' in item(runtime, '    pub(super) fn vacated_room('), 'vacated room rule'
    short = item(runtime, '    fn lower_window_short(')
    assert 'lower_pressure()' in short and 'RENDER_POOL_SPAN' in short and 'min_span' in short and 'is_m5()' in short, short
    wait = item(runtime, '    fn wait_channels(')
    assert 'if self.reclaim_capacity(' in wait and 'return Ok(());' in wait, wait
    print('PASS both capacity waits give the reclaim a batch with room for vacated compute and render pools, scale the lower-VA threshold, and retry immediately when backing is freed')


def reclaim_flow_fixture():
    freelist = (ROOT / 'freelist.rs').read_text()
    runtime = (ROOT / 'runtime.rs').read_text()
    pool_span = item(freelist, 'pub(crate) const fn pool_span(').replace('pub(crate) ', '')
    render_span = item(runtime, 'pub(super) fn render_pool_lower_span(').replace('pub(super) ', '')
    compute_span = item(runtime, 'pub(super) fn compute_pool_lower_span(').replace('pub(super) ', '')
    short = item(runtime, '    fn lower_window_short(')
    wait = item(runtime, '    fn wait_channels(')
    observe = item(runtime, '    pub(super) fn observe_pool_releases(').replace('pub(super) ', '')
    return r'''
#![allow(dead_code, unused_imports, unused_variables, unused_mut)]
use std::sync::{Arc, Mutex, atomic::{AtomicBool, AtomicUsize, Ordering}};
type Result<T=()> = std::result::Result<T, i32>;
const EINVAL: i32 = -22;
const QIDS: usize = 128;
const TABLE_SIZE: usize = 0x21_0000;
const FREE_LIST_BLOCK_SIZE: usize = 0x10_0000;
const RENDER_BLOCKS: usize = 44;
const COMPUTE_BLOCKS: usize = 21;
mod mmu { pub const UAT_PGSZ: usize = 0x4000; }
pub ''' + pool_span + r'''
pub const RENDER_POOL_SPAN: u64 = pool_span(RENDER_BLOCKS);
mod super_mod {
    pub mod fw {
        pub mod freelist {
            pub const RENDER_BLOCKS: usize = 44;
            pub const COMPUTE_BLOCKS: usize = 21;
        }
        pub mod render_rt {
            pub fn base_blocks(active_cores: u32, clusters: u32) -> crate::Result<usize> {
                if active_cores == 0 || clusters == 0 { return Err(crate::EINVAL); }
                if clusters <= 2 { return Ok(44); }
                Ok(((active_cores as usize) * 3).max(44))
            }
        }
        pub mod compute_pool {
            pub fn base_blocks(base: usize, active_cores: u32) -> crate::Result<usize> {
                if active_cores == 0 { return Err(crate::EINVAL); }
                Ok(((active_cores as usize) * 3).max(base).max(21))
            }
        }
    }
    pub mod freelist {
        pub use crate::{pool_span, RENDER_POOL_SPAN};
        use std::sync::atomic::{AtomicBool, Ordering};
        pub static PRESSURE: AtomicBool = AtomicBool::new(false);
        pub fn lower_pressure() -> bool { PRESSURE.load(Ordering::Acquire) }
    }
    pub mod initdata {
        use std::sync::atomic::AtomicU32;
        pub struct InitData { pub consumer: AtomicU32, pub producer: AtomicU32 }
        impl InitData {
            pub fn control_consumer(&self) -> crate::Result<&AtomicU32> { Ok(&self.consumer) }
            pub fn control_producer(&self) -> crate::Result<&AtomicU32> { Ok(&self.producer) }
        }
    }
    pub mod channel {
        pub fn observe_control(_consumer: u32, _producer: u32) {}
    }
}
use super_mod as super_alias;
''' + render_span.replace('super::', 'super_mod::') + '\n' + compute_span.replace('super::', 'super_mod::') + r'''
fn fence(_: Ordering) {}
const EIO: i32 = -5;
// Parking of vacated descriptor rings the firmware may still store through (queue/compute.rs):
// none is owed here, so nothing parks.
struct ParkedRing;
impl ParkedRing {
    fn qid(&self) -> u8 { 0 }
    fn releasable(&mut self, _stamp: Option<Option<u32>>, _withheld: bool) -> bool { true }
}
mod compute {
    pub struct Vacated;
    impl Vacated {
        pub fn parked(_ring: super::ParkedRing) -> Self { Vacated }
        pub fn take_park(&mut self) -> Option<super::ParkedRing> { None }
    }
    pub const MAX_PARKED: usize = 2;
}
struct Parked(Vec<ParkedRing>);
impl Parked {
    fn len(&self) -> usize { self.0.len() }
    fn swap_remove(&mut self, i: usize) -> ParkedRing { self.0.swap_remove(i) }
    fn push_within_capacity(&mut self, r: ParkedRing) -> std::result::Result<(), ParkedRing> { self.0.push(r); Ok(()) }
}
impl std::ops::Index<usize> for Parked { type Output = ParkedRing; fn index(&self, i: usize) -> &ParkedRing { &self.0[i] } }
impl std::ops::IndexMut<usize> for Parked { fn index_mut(&mut self, i: usize) -> &mut ParkedRing { &mut self.0[i] } }
struct ComputeQueue { vacated: bool }
impl ComputeQueue {
    fn observe_vacancy(&mut self, _c: u32, _p: u32, _withheld: bool, _park_room: bool) -> Result<Option<compute::Vacated>> {
        if self.vacated { self.vacated = false; Ok(Some(compute::Vacated)) } else { Ok(None) }
    }
    fn qid(&self) -> u8 { 0 }
    fn stamp(&self) -> Option<u32> { None }
}
struct ComputeEntry { queue: Option<Box<ComputeQueue>> }
struct Registry { compute: Vec<Option<ComputeEntry>>, reserves: (), parked: Parked }
// What a vacated pool gives back goes to its owner's reserve; nothing is kept here.
fn keep_backing<R, V>(_: R, _: V) {}
struct DeferredBatch { vacated: Vec<compute::Vacated>, vacated_cap: usize }
impl DeferredBatch {
    fn new(vacated_cap: usize) -> Self { Self { vacated: Vec::with_capacity(vacated_cap), vacated_cap } }
    fn vacated_room(&self) -> bool { self.vacated.len() < self.vacated_cap }
    fn defer_vacated(&mut self, v: compute::Vacated) { assert!(self.vacated_room()); self.vacated.push(v); }
}
impl Registry {
    fn withheld(&self) -> bool { false }
''' + observe.replace('super::', 'super_mod::') + r'''
}
struct LowerVm { largest: u64 }
impl LowerVm { fn capacity(&self, _range: std::ops::Range<u64>) -> Result<(u64, u64)> { Ok((self.largest, self.largest)) } }
#[derive(Clone)]
struct Uat { largest: u64 }
impl Uat {
    fn kernel_lower_vm(&self) -> LowerVm { LowerVm { largest: self.largest } }
    fn kernel_lower_dynamic_range(&self) -> std::ops::Range<u64> { 0..1 }
}
struct Firmware { uat: Uat }
struct Shared {
    state: Mutex<Option<Box<Firmware>>>,
    channels: (),
    reclaim_freed: AtomicBool,
    wait_calls: AtomicUsize,
}
impl Shared {
    fn lock_state(&self) -> std::sync::MutexGuard<'_, Option<Box<Firmware>>> { self.state.lock().unwrap() }
}
struct StateLock(Mutex<Option<Box<Firmware>>>);
impl StateLock { fn lock(&self) -> std::sync::MutexGuard<'_, Option<Box<Firmware>>> { self.0.lock().unwrap() } }
struct SharedWrap {
    state: StateLock,
    channels: (),
    reclaim_freed: AtomicBool,
    wait_calls: AtomicUsize,
}
struct Context { m5: bool }
impl Context { fn is_m5(&self) -> bool { self.m5 } }
struct Admission<'a>(&'a ());
struct Backend { context: Context, shared: SharedWrap }
impl Backend {
    fn reclaim_capacity(&self, _admission: &Admission<'_>, _reclaim_backing: bool, _min_span: u64) -> Result<bool> {
        Ok(self.shared.reclaim_freed.load(Ordering::Acquire))
    }
    fn wait_release(&self, _domain: &(), _observed: u64, _admission: &Admission<'_>) -> Result {
        self.shared.wait_calls.fetch_add(1, Ordering::SeqCst);
        Ok(())
    }
''' + short.replace('super::', 'super_mod::') + '\n' + wait + r'''
}
fn backend(m5: bool, largest: u64) -> Backend {
    Backend {
        context: Context { m5 },
        shared: SharedWrap {
            state: StateLock(Mutex::new(Some(Box::new(Firmware { uat: Uat { largest } })))),
            channels: (),
            reclaim_freed: AtomicBool::new(false),
            wait_calls: AtomicUsize::new(0),
        },
    }
}
fn main() {
    let mib = 1024 * 1024u64;
    // 1. GPU-scaled pool spans: A18 Pro, M4 Pro 20-core, M4 Max 32-core, M4 Max 40-core.
    assert_eq!(render_pool_lower_span(5, 1, 44), RENDER_POOL_SPAN);
    assert_eq!(compute_pool_lower_span(5, 21, 0), RENDER_POOL_SPAN);
    assert_eq!(render_pool_lower_span(20, 2, 44), RENDER_POOL_SPAN);
    assert_eq!(compute_pool_lower_span(20, 21, 0), pool_span(60));
    assert_eq!(render_pool_lower_span(32, 4, 44), pool_span(96));
    assert_eq!(compute_pool_lower_span(32, 96, 0), pool_span(96));
    assert_eq!(render_pool_lower_span(40, 4, 44), pool_span(120));
    assert_eq!(compute_pool_lower_span(40, 160, 0), pool_span(160));
    assert_eq!(compute_pool_lower_span(40, 160, 192), pool_span(192));

    // 2. lower_window_short respects scaled spans on 40-core T6041 (122 MiB render, 162 MiB compute).
    super_mod::freelist::PRESSURE.store(false, Ordering::Release);
    let r_span = render_pool_lower_span(40, 4, 44);
    let c_span = compute_pool_lower_span(40, 160, 0);
    let b100 = backend(false, 100 * mib);
    assert!(b100.lower_window_short(r_span), "40-core render must see 100 MiB hole as short");
    assert!(b100.lower_window_short(c_span), "40-core compute must see 100 MiB hole as short");
    let b140 = backend(false, 140 * mib);
    assert!(!b140.lower_window_short(r_span), "40-core render fits in 140 MiB hole");
    assert!(b140.lower_window_short(c_span), "40-core compute must see 140 MiB hole as short");
    let b200 = backend(false, 200 * mib);
    assert!(!b200.lower_window_short(c_span), "40-core compute fits in 200 MiB hole");
    assert!(!backend(true, 16 * mib).lower_window_short(c_span), "M5 never marks lower window short");

    // 3. DeferredBatch::reclaim() must provide vacated room for observe_pool_releases().
    let init = super_mod::initdata::InitData { consumer: 1.into(), producer: 1.into() };
    let mut reg = Registry { compute: vec![Some(ComputeEntry { queue: Some(Box::new(ComputeQueue { vacated: true })) })], reserves: (), parked: Parked(Vec::new()) };
    let mut batch = DeferredBatch::new(QIDS);
    let freed = reg.observe_pool_releases(&init, &mut batch).unwrap();
    assert_eq!(freed, 1, "reclaim batch must observe and collect vacated compute pools");
    assert_eq!(batch.vacated.len(), 1, "reclaim batch must defer vacated compute pools");

    // 4. wait_channels must retry immediately when reclaim_capacity freed backing.
    let admission = Admission(&());
    let b = backend(false, 100 * mib);
    b.shared.reclaim_freed.store(true, Ordering::Release);
    b.wait_channels(0, &admission, true, c_span).unwrap();
    assert_eq!(b.shared.wait_calls.load(Ordering::SeqCst), 0, "must retry immediately when reclaim freed backing");
    b.shared.reclaim_freed.store(false, Ordering::Release);
    b.wait_channels(0, &admission, true, c_span).unwrap();
    assert_eq!(b.shared.wait_calls.load(Ordering::SeqCst), 1, "must wait when reclaim freed nothing");
    println!("PASS GPU-scaled lower_window_short, vacated compute pool reclaim, and immediate retry in wait_channels");
}
'''


def render_reclaim_fixture():
    submit = (ROOT / 'runtime/render/submit.rs').read_text()
    reclaim_fn = item(submit, '    pub(super) fn reclaim_render_capacity(').replace('pub(super) ', '', 1)
    return r'''
#![allow(dead_code, unused_imports, unused_variables, unused_mut)]
use std::sync::{Mutex, atomic::{AtomicBool, AtomicUsize, Ordering}};
type Result<T=()> = std::result::Result<T, i32>;
const ENODEV: i32 = -19;
const ENOMEM: i32 = -12;
const EAGAIN: i32 = -11;
mod g17 {
    pub const MSG_CONTROL_NOTIFY: u32 = 1;
    pub mod recovery {
        pub struct Memory;
        impl Memory {
            pub fn recovery_state(_init: &()) -> crate::Result<u32> { Ok(0) }
        }
    }
    pub mod runtime {
        pub fn now_ns() -> u64 { 1 }
    }
}
use g17::runtime::now_ns;
fn fence(_: Ordering) {}
static RECLAIM_ENOMEM: AtomicBool = AtomicBool::new(false);
// A vacated pool given back to an unclaimed owner frees its backing.
struct Vacated;
impl Vacated { fn frees_backing(&self) -> bool { true } }
struct DeferredBatch {
    render: Vec<u32>,
    vacated: Vec<Vacated>,
    bindings: Vec<u32>,
    finished: bool,
}
impl DeferredBatch {
    fn reclaim() -> Result<Self> {
        if RECLAIM_ENOMEM.load(Ordering::Acquire) { return Err(ENOMEM); }
        Ok(Self { render: Vec::new(), vacated: Vec::new(), bindings: Vec::new(), finished: false })
    }
    fn finish(mut self) { self.finished = true; }
}
struct Recovery;
impl Recovery { fn pending(&self) -> bool { false } }
struct Primary { notifies: AtomicUsize }
impl Primary { fn notify(&self, _: u32) -> Result { self.notifies.fetch_add(1, Ordering::SeqCst); Ok(()) } }
struct Queues {
    observe_frees: bool,
    publish_count: usize,
    vacate_eagain: bool,
}
impl Queues {
    fn observe_pool_releases(&mut self, _init: &(), deferred: &mut DeferredBatch) -> Result<usize> {
        if self.observe_frees { deferred.vacated.push(Vacated); Ok(1) } else { Ok(0) }
    }
    fn reclaim_idle_render_pools(&mut self, _init: &(), _deferred: &mut DeferredBatch) -> Result { Ok(()) }
    fn vacate_idle_pools(&mut self, _init: &(), _cap: usize, _now: u64, _expiry: u64) -> Result<(usize, usize)> {
        if self.vacate_eagain { return Err(EAGAIN); }
        Ok((self.publish_count, 0))
    }
    fn vacate_shareable_compute_pool(&mut self, _init: &(), _exclude_owner: Option<u64>) -> Result<usize> {
        Ok(0)
    }
}
struct Firmware {
    init: (),
    recovery: Recovery,
    queues: Queues,
    primary: Primary,
    backpressured: bool,
}
impl Firmware { fn render_control_backpressured(&self) -> bool { self.backpressured } }
struct Lease;
impl Lease { fn is_current(&self) -> bool { true } }
struct Preparations;
impl Preparations { fn try_enter(&self) -> Result<Lease> { Ok(Lease) } }
struct Channels { notifies: AtomicUsize }
impl Channels { fn notify(&self) { self.notifies.fetch_add(1, Ordering::SeqCst); } }
struct StateLock {
    inner: Mutex<Option<Box<Firmware>>>,
    locks: AtomicUsize,
}
impl StateLock {
    fn lock(&self) -> std::sync::MutexGuard<'_, Option<Box<Firmware>>> {
        self.locks.fetch_add(1, Ordering::SeqCst);
        self.inner.lock().unwrap()
    }
}
struct Shared {
    preparations: Preparations,
    state: StateLock,
    crashed: AtomicBool,
    channels: Channels,
    renders: Channels,
    events_queued: AtomicUsize,
}
impl Shared {
    fn queue_events(&self) { self.events_queued.fetch_add(1, Ordering::SeqCst); }
}
struct Backend { shared: Shared, short: bool }
impl Backend {
    fn render_lower_span(&self) -> u64 { 46 * 1024 * 1024 }
    fn lower_window_short(&self, _span: u64) -> bool { self.short }
''' + reclaim_fn.replace('crate::g17::', 'g17::').replace('super::super::', '') + r'''
}
fn make_backend(queues: Queues, short: bool) -> Backend {
    Backend {
        shared: Shared {
            preparations: Preparations,
            state: StateLock {
                inner: Mutex::new(Some(Box::new(Firmware {
                    init: (),
                    recovery: Recovery,
                    queues,
                    primary: Primary { notifies: AtomicUsize::new(0) },
                    backpressured: false,
                }))),
                locks: AtomicUsize::new(0),
            },
            crashed: AtomicBool::new(false),
            channels: Channels { notifies: AtomicUsize::new(0) },
            renders: Channels { notifies: AtomicUsize::new(0) },
            events_queued: AtomicUsize::new(0),
        },
        short,
    }
}
fn main() {
    // 1. Publishing a firmware release without freeing backing must return Ok(false)
    //    and queue the event worker (not spin caller or notify channels).
    RECLAIM_ENOMEM.store(false, Ordering::Release);
    let b = make_backend(Queues { observe_frees: false, publish_count: 1, vacate_eagain: false }, true);
    let freed = b.reclaim_render_capacity().unwrap();
    assert!(!freed, "publish-only reclaim must return Ok(false) so caller waits for consumption");
    assert_eq!(b.shared.events_queued.load(Ordering::SeqCst), 1, "publish-only reclaim must wake event worker");
    assert_eq!(b.shared.channels.notifies.load(Ordering::SeqCst), 0, "publish-only reclaim must not notify channels");
    assert_eq!(b.shared.renders.notifies.load(Ordering::SeqCst), 0, "publish-only reclaim must not notify renders");

    // 2. Observing consumed backing returns Ok(true) and notifies channels.
    let b = make_backend(Queues { observe_frees: true, publish_count: 0, vacate_eagain: false }, true);
    let freed = b.reclaim_render_capacity().unwrap();
    assert!(freed, "freed backing must return Ok(true)");
    assert_eq!(b.shared.channels.notifies.load(Ordering::SeqCst), 1, "freed backing must notify channels");
    assert_eq!(b.shared.renders.notifies.load(Ordering::SeqCst), 1, "freed backing must notify renders");
    assert_eq!(b.shared.events_queued.load(Ordering::SeqCst), 0, "no firmware publish means no extra event queue");

    // 3. EAGAIN after observing freed backing still reports freed=true.
    let b = make_backend(Queues { observe_frees: true, publish_count: 0, vacate_eagain: true }, true);
    let freed = b.reclaim_render_capacity().unwrap();
    assert!(freed, "EAGAIN after freeing backing must still report Ok(true)");
    assert_eq!(b.shared.channels.notifies.load(Ordering::SeqCst), 1, "EAGAIN after freeing must still notify channels");
    assert_eq!(b.shared.renders.notifies.load(Ordering::SeqCst), 1, "EAGAIN after freeing must still notify renders");

    // 4. ENOMEM in DeferredBatch::reclaim() exits cleanly without taking state.lock().
    RECLAIM_ENOMEM.store(true, Ordering::Release);
    let b = make_backend(Queues { observe_frees: false, publish_count: 0, vacate_eagain: false }, true);
    assert_eq!(b.reclaim_render_capacity(), Err(ENOMEM), "batch ENOMEM must propagate");
    assert_eq!(b.shared.state.locks.load(Ordering::SeqCst), 0, "batch ENOMEM must never lock device state");
    RECLAIM_ENOMEM.store(false, Ordering::Release);
    println!("PASS reclaim_render_capacity wakes event worker on publish, returns Ok(freed), and never locks on batch ENOMEM");
}
'''


def main():
    callers()
    source = fixture()
    mutations = [('fixed', source),
                 ('ignore-release-consumption', source.replace('!render.pools.released(u32::from(pool.id()), pool.control_va())', 'false')),
                 ('ignore-admission-borrower', source.replace('self.admission.owner_active(entry.reservation.owner)', 'false')),
                 ('ignore-constructor', source.replace('other.constructing', 'false'))]
    flow = reclaim_flow_fixture()
    flow_mutations = [
        ('flow-fixed', flow, None),
        ('reclaim-zero-vacated', flow.replace('DeferredBatch::new(QIDS)', 'DeferredBatch::new(0)'),
         'reclaim batch must observe and collect vacated compute pools'),
        ('hardcoded-44-block-span',
         flow.replace('min_span.max(super_mod::freelist::RENDER_POOL_SPAN)', 'super_mod::freelist::RENDER_POOL_SPAN'),
         '40-core render must see 100 MiB hole as short'),
        ('sleep-after-reclaim',
         flow.replace('if self.reclaim_capacity(admission, reclaim_backing, min_span)? {\n            return Ok(());\n        }',
                      'let _ = self.reclaim_capacity(admission, reclaim_backing, min_span)?;'),
         'must retry immediately when reclaim freed backing'),
    ]
    render_reclaim = render_reclaim_fixture()
    render_reclaim_mutations = [
        ('render-reclaim-fixed', render_reclaim, None),
        ('render-reclaim-return-published',
         render_reclaim.replace('Ok(_) => Ok(freed),', 'Ok(published) => Ok(published || freed),'),
         'publish-only reclaim must return Ok(false)'),
        ('render-reclaim-no-queue-events',
         render_reclaim.replace('self.shared.queue_events();', ''),
         'publish-only reclaim must wake event worker'),
        ('render-reclaim-eagain-drops-freed',
         render_reclaim.replace('Err(error) if error == EAGAIN => Ok(freed),', 'Err(error) if error == EAGAIN => Ok(false),'),
         'EAGAIN after freeing backing must still report Ok(true)'),
    ]
    with tempfile.TemporaryDirectory(prefix='g17-shared-pools-') as tmp:
        for name, code in mutations:
            path = Path(tmp) / (name + '.rs')
            binary = path.with_suffix('')
            path.write_text(code)
            subprocess.run([os.environ.get('RUSTC', 'rustc'), '--edition=2021', str(path), '-o', str(binary)], check=True)
            result = subprocess.run([str(binary)], capture_output=True, text=True)
            if name == 'fixed':
                assert result.returncode == 0, result.stderr
                print(result.stdout.strip())
            else:
                assert result.returncode != 0 and 'must retain pool backing' in result.stderr, result.stderr
                print('PASS negative control:', name)
        for name, code, expected_err in flow_mutations + render_reclaim_mutations:
            if expected_err is not None:
                base = flow if name in ('reclaim-zero-vacated', 'hardcoded-44-block-span', 'sleep-after-reclaim') else render_reclaim
                assert code != base, f'mutation {name} had no effect'
            path = Path(tmp) / (name + '.rs')
            binary = path.with_suffix('')
            path.write_text(code)
            subprocess.run([os.environ.get('RUSTC', 'rustc'), '--edition=2021', str(path), '-o', str(binary)], check=True)
            result = subprocess.run([str(binary)], capture_output=True, text=True)
            if expected_err is None:
                assert result.returncode == 0, result.stderr
                print(result.stdout.strip())
            else:
                assert result.returncode != 0 and expected_err in result.stderr, result.stderr
                print('PASS negative control:', name)


if __name__ == '__main__':
    main()
