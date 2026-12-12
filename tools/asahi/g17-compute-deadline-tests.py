#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Run production compute admission and gate waits with a controlled clock.

Firmware/allocation/locking boundaries are mocks. Binding theft is the review's
legal interleaving: every successful build loses its idle binding before publish.
The oracle measures one total budget, including nested waits, rather than a
fresh timeout per attempt. A publication attempt replays parked commands first;
a predecessor that fails there has its fence signalled from the attempt's batch,
off the device mutex, before any retry or wait, and then fails the packet.
Mutants must fail at the named assertion.
"""
from pathlib import Path
import os
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2] / 'drivers/gpu/drm/asahi/g17'


def item(text, signature):
    start = text.index(signature)
    begin = text.index('{', start)
    depth, end = 1, begin + 1
    while depth:
        depth += (text[end] == '{') - (text[end] == '}')
        end += 1
    return text[start:end]


def fixture():
    runtime = (ROOT / 'runtime.rs').read_text()
    preparation = (ROOT / 'preparation.rs').read_text()
    packet = item(runtime, '    fn compute_packet(')
    ensure = item(runtime, '    fn ensure_compute(')
    for old, new in [('super::job::Packet', 'Packet'),
                     ('super::command::Validated', 'Validated'),
                     ('super::recovery::Memory', 'Memory'),
                     ('super::fw::compute_pool::required_blocks', 'required_blocks'),
                     ('super::freelist::ComputeCapacity', 'ComputeCapacity'),
                     ('super::preparation::QUEUE_WAIT_NS', 'QUEUE_WAIT_NS'),
                     ('super::pairs::SIBLING_HEADROOM_BACKOFF_NS', 'SIBLING_HEADROOM_BACKOFF_NS')]:
        packet = packet.replace(old, new)
        ensure = ensure.replace(old, new)
    admission = (item(preparation, "pub(super) struct Admission<'a>") + '\n' +
                 item(preparation, "impl<'a> Admission<'a>")).replace('pub(super) ', '').replace('super::now_ns()', 'now_ns()').replace('super::timeout::', '')
    gate = item(preparation, 'pub(super) fn enter_until(').replace('pub(super) ', '')
    waits = '#[derive(Clone,Copy,Debug,PartialEq)]\n' + item(preparation, 'pub(super) enum AdmissionWait').replace('pub(super) ', '')
    waits += '\n' + next(line for line in preparation.splitlines() if 'const ADMISSION_WAITS:' in line).replace('pub(super) ', '')
    queue_wait = next(line for line in preparation.splitlines() if 'const QUEUE_WAIT_NS:' in line).replace('pub(super) ', '')
    return r'''
#![allow(dead_code,unused_variables,irrefutable_let_patterns)]
use std::cell::Cell;
use std::sync::{Arc,Mutex,MutexGuard,atomic::{AtomicBool,AtomicU64,AtomicUsize,Ordering}};
type Result<T=()> = std::result::Result<T,i32>;
const EINVAL:i32=-22;const ECANCELED:i32=-125;const EIO:i32=-5;const ENODEV:i32=-19;const EBUSY:i32=-16;const EAGAIN:i32=-11;
const RECOVERY_SETTLE_POLLS:usize=200;const WORK_RING_WAIT_NS:u64=2_000_000_000;
const RECOVERY_WAIT_MS:u32=26_000;const RECOVERY_WAIT_NS:u64=RECOVERY_WAIT_MS as u64*1_000_000;
''' + queue_wait + r'''
// A compute publication waits up to QUEUE_WAIT_NS, or a recovery's wait if that is longer.
const PUBLICATION_WAIT_NS:u64=if QUEUE_WAIT_NS>RECOVERY_WAIT_NS{QUEUE_WAIT_NS}else{RECOVERY_WAIT_NS};
static NOW:AtomicU64=AtomicU64::new(0);static CALLS:AtomicUsize=AtomicUsize::new(0);
static MODE:AtomicUsize=AtomicUsize::new(0);static CANCEL:AtomicU64=AtomicU64::new(u64::MAX);
static STATUS:AtomicU64=AtomicU64::new(u64::MAX);static CLOSED:AtomicBool=AtomicBool::new(false);
static REPORTED:AtomicUsize=AtomicUsize::new(usize::MAX);
// The refusal a failed predecessor meets, and whether its fence signalled.
static REFUSAL:AtomicUsize=AtomicUsize::new(NONE);static SIGNALLED:AtomicBool=AtomicBool::new(false);
// Where an attempt is refused with a failed predecessor queued in its batch.
const NONE:usize=0;const UNBOUND:usize=1;const SIBLING:usize=2;const OUTER:usize=3;const PUBLICATION:usize=4;
fn refusal()->usize{REFUSAL.load(Ordering::SeqCst)}
thread_local!{static STATE_HELD:Cell<bool>=const{Cell::new(false)};}
fn now_ns()->u64{NOW.load(Ordering::SeqCst)}
fn advance(ns:u64){NOW.fetch_add(ns,Ordering::SeqCst);assert!(now_ns()<=PUBLICATION_WAIT_NS+4_000_000_000,"admission budget exceeded");}
mod kernel{pub mod time{
 pub fn msecs_to_jiffies(ms:u32)->u32{ms}
 pub struct Delta(pub u64);impl Delta{pub fn from_millis(ms:u64)->Self{Self(ms*1_000_000)}pub fn from_micros(us:i64)->Self{Self(us as u64*1_000)}}
 pub mod delay{pub fn fsleep(d:super::Delta){crate::advance(d.0);}}
}}
''' + waits + '\n' + admission + r'''
struct Wait;
impl Wait{fn lock(&self){}}
struct Changed;
impl Changed{fn wait_timeout(&self,_:&mut (),_:u32){advance(1_000_000);assert!(now_ns()<=RECOVERY_WAIT_NS,"gate wake storm must remain bounded");}}
struct Gate{wait:Wait,changed:Changed}
struct Lease;
impl Lease{fn is_current(&self)->bool{true}}
impl Gate{
 fn try_enter(self:&Arc<Self>)->Result<Lease>{if CLOSED.load(Ordering::SeqCst){Err(EAGAIN)}else{Ok(Lease)}}
''' + gate + r'''
}
struct Scratch;impl Scratch{fn pages(&self)->u16{0}}
enum Validated{Compute{scratch:Scratch}}
struct Status;impl Status{fn get(&self)->i32{if now_ns()>=STATUS.load(Ordering::SeqCst){-5}else{0}}}
mod g17{pub mod job{#[derive(Clone,Copy,Debug,PartialEq)]pub enum Engine{Render,Compute}}pub mod context{#[derive(Clone,Copy,Debug,Eq,PartialEq)]pub enum WorkStateBusy{Order,Full}}}
use g17::context;
// A work-state node is taken per engine: compute admission must ask for a compute one.
static WORK_AVAIL:Available=Available;
struct Work;impl Work{
 fn acquire_detailed(&self,engine:g17::job::Engine)->Result<std::result::Result<u32,context::WorkStateBusy>>{assert_eq!(engine,g17::job::Engine::Compute,"compute admission takes a compute work state");if MODE.load(Ordering::SeqCst)==4{Ok(Err(context::WorkStateBusy::Full))}else{Ok(Ok(1))}}
 fn acquire(&self,engine:g17::job::Engine)->Result<u32>{match self.acquire_detailed(engine)?{Ok(w)=>Ok(w),Err(_)=>Err(EBUSY)}}
 fn returns(&self)->&Available{&WORK_AVAIL}
 fn turn_domain(&self)->&Available{&WORK_AVAIL}
}
struct Completion;impl Completion{fn status(&self)->Status{Status}fn work_state(&self)->Result<Work>{Ok(Work)}}
struct Order{wait_through:[Option<u64>;2]}
struct Packet{command:Validated,completion:Completion,order:Order,context:Context}
impl Packet{fn check_dependencies(&self)->Result{if SIGNALLED.load(Ordering::SeqCst){Err(PRODUCER_FAILED)}else{Ok(())}}fn cancel_requested(&self)->bool{now_ns()>=CANCEL.load(Ordering::SeqCst)}fn is_published(&self)->bool{false}}
const PRODUCER_FAILED:i32=ECANCELED;
#[derive(Default)]struct DeferredBatch{failed:usize}
type PublicationBatch<'a>=DeferredBatch;
impl DeferredBatch{
 fn publication()->Result<Self>{Ok(Self::default())}
 fn ensure(&mut self)->Result<&mut DeferredBatch>{Ok(self)}
 fn is_idle(&self)->bool{self.failed==0}
 fn finish(&mut self){
  assert!(!STATE_HELD.with(Cell::get),"fences signal off the device mutex");
  if self.failed!=0{self.failed=0;SIGNALLED.store(true,Ordering::SeqCst);}
 }
}
struct Recovery;impl Recovery{fn pending(&self)->bool{MODE.load(Ordering::SeqCst)==1}}
struct Init;impl Init{fn compute_vm_cached(&self,_:&())->bool{true}}
struct Context;impl Context{fn vm(&self)->&(){&()} fn outlived_firmware(&self)->bool{false}}
struct Memory;impl Memory{fn recovery_state(_:&Init)->Result<u32>{Ok(0)}}
struct Queues;
impl Queues{
 fn compute_bound(&self,_:u64,_:&Context,_:usize)->Result<bool>{Ok(MODE.load(Ordering::SeqCst)!=0&&refusal()!=UNBOUND)}
 fn compute(&self,_:u64)->Option<()>{if MODE.load(Ordering::SeqCst)==0{None}else{Some(())}}
 fn render_prefix(&self,_:u64,_:&Arc<Packet>)->Result<Vec<()>>{Ok(vec![])}
 fn release_compute_witness(&self,_:&Init,_:&(),_:u64,_:&mut DeferredBatch)->Result<bool>{Ok(MODE.load(Ordering::SeqCst)==2)}
 fn wants_compute_sibling(&self,_:u64,_:&Context,_:u8,_:usize)->bool{refusal()==SIBLING}
 fn has_compute_sibling_headroom(&self,_:u64,_:&Context,_:usize)->bool{true}
 fn bind_reusable_sibling(&mut self,_:u64,_:&Context,_:u8,_:usize)->Result<Option<bool>>{Ok(if refusal()==SIBLING{Some(false)}else{None})}
 fn compute_primary(&self,_:u64)->Option<Primary>{if refusal()==SIBLING{Some(Primary)}else{None}}
}
struct Primary;impl Primary{fn sustained(&self)->bool{true}}
const SIBLING_HEADROOM_BACKOFF_NS:u64=10_000_000;
struct Firmware{recovery:Recovery,init:Init,queues:Queues,port:()}
// Mode 6: the publication itself refuses with EBUSY (no recovery): an immediate error, not a spent budget.
// A parked predecessor whose replay fails queues its error in the attempt's batch, once.
impl Firmware{fn replay_compute(&mut self,deferred:&mut DeferredBatch)->Result{if refusal()!=NONE&&!SIGNALLED.load(Ordering::SeqCst){deferred.failed+=1;}Ok(())}fn publish_compute(&mut self,_:u64,_:Arc<Packet>,_:&[()],_:&mut DeferredBatch)->Result{if MODE.load(Ordering::SeqCst)==6{advance(5_000_000);Err(EBUSY)}else{Err(EAGAIN)}}}
struct Held<'a>(MutexGuard<'a,Option<Box<Firmware>>>);
impl Drop for Held<'_>{fn drop(&mut self){STATE_HELD.with(|held|held.set(false));}}
impl std::ops::Deref for Held<'_>{type Target=Option<Box<Firmware>>;fn deref(&self)->&Self::Target{&self.0}}
impl std::ops::DerefMut for Held<'_>{fn deref_mut(&mut self)->&mut Self::Target{&mut self.0}}
struct State(Mutex<Option<Box<Firmware>>>);impl State{fn lock(&self)->Held<'_>{let held=self.0.lock().unwrap();STATE_HELD.with(|flag|flag.set(true));Held(held)}}
struct Available;impl Available{fn observe(&self)->u64{now_ns()}}
struct Shared{preparations:Arc<Gate>,state:State,crashed:AtomicBool,compute_blocks:usize,active_cores:u32,progress:Available}impl Shared{fn queue_events(&self){}}
struct ComputeDemand;impl ComputeDemand{fn new(_:&Shared)->Self{Self}}
struct Backend{shared:Shared,owner:u64,context:Context,compute_channels:u8,sibling_backoff_until:AtomicU64}
fn required_blocks(_:usize,_:u32,_:u16)->Result<usize>{Ok(1)}
type ComputeCapacity=usize;
impl Backend{
 fn compute_capacity(&self,command:&Validated)->Result<ComputeCapacity>{let Validated::Compute{scratch}=command;required_blocks(self.shared.compute_blocks,self.shared.active_cores,scratch.pages())}
 // Off M5 there is no shared work ring: no outer domain, and a claim always holds.
 fn outer_domain(&self)->Option<Arc<Available>>{if refusal()==OUTER{Some(Arc::new(Available))}else{None}}
 fn claim_outer(&self,_:&Firmware,engine:g17::job::Engine)->Result<bool>{assert_eq!(engine,g17::job::Engine::Compute,"compute admission takes a compute work state");Ok(refusal()!=OUTER)}
 fn publish_claimed(&self,firmware:&mut Firmware,packet:&Arc<Packet>,dependencies:&[()],deferred:&mut DeferredBatch)->Result{firmware.publish_compute(self.owner,packet.clone(),dependencies,deferred)}
 fn compute_direct(&self,_:&Arc<Packet>,_:usize,_:&mut DeferredBatch)->Option<Result>{None}
 fn sources_published(&self,_:&Arc<Packet>)->Result<bool>{Ok(true)}
 fn remember_direct(&self,_:&Queues){}
 fn try_add_compute_sibling(&self,_:usize,_:&Admission<'_>)->Result<bool>{assert!(SIGNALLED.load(Ordering::SeqCst),"a failed predecessor ends the retry");Ok(false)}
 fn fans_out(&self,_:&Packet,primary_sustained:impl FnOnce()->bool)->bool{self.compute_channels>1&&primary_sustained()}
 fn wait_release(&self,_:&Available,_:u64,admission:&Admission<'_>)->Result{
  assert!(refusal()==NONE||SIGNALLED.load(Ordering::SeqCst),"no wait while a failed predecessor's fence is unsignalled");
  let _=admission.slice_ms()?;
  advance(1_000_000);
  admission.check()
 }
 fn admission_open(&self)->Result{Ok(())}
 // Records the wait the reported budget mostly went to (usize::MAX: no report).
 fn report_admission_expiry(&self,admission:&Admission<'_>){
  let (total,spent)=admission.spent_ms();
  // No wait timed: nothing to name (max_by_key would pick the last kind).
  let most=if spent.iter().all(|&ms|ms==0){usize::MAX-1}else{(0..ADMISSION_WAITS).max_by_key(|&w|spent[w]).unwrap()};
  assert!(spent.iter().sum::<u64>()<=total+1,"waits are timed once each");
  REPORTED.store(most,Ordering::SeqCst);
 }
 // The real ensure_compute forwards the original context into this allocation
 // boundary. Each success loses its binding before the publication mutex.
 fn build_compute(&self,_:usize,admission:&Admission<'_>)->Result{
  admission.check()?;CALLS.fetch_add(1,Ordering::SeqCst);advance(500_000_000);Ok(())
 }
''' + ensure + '\n' + packet + r'''
}
fn backend()->Backend{
 Backend{owner:1,context:Context,compute_channels:1,sibling_backoff_until:AtomicU64::new(0),shared:Shared{compute_blocks:21,active_cores:1,progress:Available,preparations:Arc::new(Gate{wait:Wait,changed:Changed}),state:State(Mutex::new(Some(Box::new(Firmware{recovery:Recovery,init:Init,queues:Queues,port:()})))),crashed:AtomicBool::new(false)}}
}
fn main(){
 let b=backend();
 let p=Arc::new(Packet{context:Context,command:Validated::Compute{scratch:Scratch},completion:Completion,order:Order{wait_through:[None,None]}});
 for mode in 0..4 {
  MODE.store(mode,Ordering::SeqCst);NOW.store(0,Ordering::SeqCst);CALLS.store(0,Ordering::SeqCst);REPORTED.store(usize::MAX,Ordering::SeqCst);
  let r=b.compute_packet(&p,&mut DeferredBatch::default());
  assert_eq!(r,Err(EBUSY),"one admission budget covers binding theft/recovery/publication");
  let named=[AdmissionWait::Channel,AdmissionWait::Recovery,AdmissionWait::Publication,AdmissionWait::Publication][mode];
  assert_eq!(REPORTED.load(Ordering::SeqCst),named as usize,"the report names the wait the budget went to");
  let budget=if mode==1{PUBLICATION_WAIT_NS}else{QUEUE_WAIT_NS};
  assert!(now_ns()>=budget&&now_ns()<=budget+10_000_000,"admission budget exceeded");
  if mode==0{assert_eq!(CALLS.load(Ordering::SeqCst),(QUEUE_WAIT_NS/500_000_000) as usize);assert_eq!(now_ns(),QUEUE_WAIT_NS);}
  println!("PASS mode={} result={:?} calls={} elapsed_ms={}",mode,r,CALLS.load(Ordering::SeqCst),now_ns()/1_000_000);
 }
 // A context without a free work state waits for one under the admission
 // deadline instead of failing the packet at once.
 MODE.store(4,Ordering::SeqCst);NOW.store(0,Ordering::SeqCst);CALLS.store(0,Ordering::SeqCst);REPORTED.store(usize::MAX,Ordering::SeqCst);
 let r=b.compute_packet(&p,&mut DeferredBatch::default());
 assert_eq!(r,Err(EBUSY),"a busy work state ends at the admission deadline");
 assert_eq!(REPORTED.load(Ordering::SeqCst),AdmissionWait::WorkState as usize,"the report names the wait the budget went to");
 assert!(now_ns()>=QUEUE_WAIT_NS&&now_ns()<=QUEUE_WAIT_NS+10_000_000,"a busy work state waits for the admission deadline");
 println!("PASS busy work state waits elapsed_ms={}",now_ns()/1_000_000);
 // An EBUSY refusal before the deadline is returned as before and is not a spent budget.
 MODE.store(6,Ordering::SeqCst);NOW.store(0,Ordering::SeqCst);REPORTED.store(usize::MAX,Ordering::SeqCst);
 let r=b.compute_packet(&p,&mut DeferredBatch::default());
 assert_eq!(r,Err(EBUSY),"a refusal is returned at once");
 assert!(now_ns()<QUEUE_WAIT_NS,"a refusal is returned at once");
 assert_eq!(REPORTED.load(Ordering::SeqCst),usize::MAX,"only a spent budget is reported");
 println!("PASS an early refusal is not reported elapsed_ms={}",now_ns()/1_000_000);
 for status in [false,true] {
  MODE.store(2,Ordering::SeqCst);NOW.store(0,Ordering::SeqCst);CALLS.store(0,Ordering::SeqCst);
  if status{STATUS.store(10_000_000,Ordering::SeqCst);}else{CANCEL.store(10_000_000,Ordering::SeqCst);}
  REPORTED.store(usize::MAX,Ordering::SeqCst);
  let r=b.compute_packet(&p,&mut DeferredBatch::default());
  assert_eq!(r,Err(if status{EIO}else{ECANCELED}),"nested unavailable-capacity wait must check packet");
  assert_eq!(REPORTED.load(Ordering::SeqCst),usize::MAX,"only a spent budget is reported");
  assert_eq!(now_ns(),10_000_000,"nested unavailable-capacity cancellation/status must be prompt");assert_eq!(CALLS.load(Ordering::SeqCst),0);
  STATUS.store(u64::MAX,Ordering::SeqCst);CANCEL.store(u64::MAX,Ordering::SeqCst);
 }
 // A predecessor that fails in an attempt fails the packet at once, wherever that attempt is
 // refused: its fence is signalled off the device mutex, and the dependencies are read again.
 let wide=Backend{compute_channels:2,..backend()};
 for at in [UNBOUND,SIBLING,OUTER,PUBLICATION] {
  MODE.store(2,Ordering::SeqCst);NOW.store(0,Ordering::SeqCst);CALLS.store(0,Ordering::SeqCst);REPORTED.store(usize::MAX,Ordering::SeqCst);
  SIGNALLED.store(false,Ordering::SeqCst);REFUSAL.store(at,Ordering::SeqCst);
  let mut deferred=DeferredBatch::default();
  let r=wide.compute_packet(&p,&mut deferred);
  assert_eq!(r,Err(PRODUCER_FAILED),"a failed predecessor ends the retry");
  assert!(deferred.is_idle()&&SIGNALLED.load(Ordering::SeqCst),"its fence signalled");
  assert_eq!(now_ns(),0,"a failed predecessor is met before any wait");
 }
 REFUSAL.store(NONE,Ordering::SeqCst);SIGNALLED.store(false,Ordering::SeqCst);
 let check=||Ok(());NOW.store(WORK_RING_WAIT_NS,Ordering::SeqCst);
 let admission=Admission::new(WORK_RING_WAIT_NS,&check);
 assert!(matches!(b.shared.preparations.enter_until(&admission),Err(EBUSY)),"spent budget before available gate");
 assert_eq!(b.ensure_compute(0,&admission),Err(EBUSY),"spent budget before nested admission");
 // A pending drain witness extends a shorter admission to the recovery wait.
 MODE.store(2,Ordering::SeqCst);NOW.store(0,Ordering::SeqCst);
 let admission=Admission::new(WORK_RING_WAIT_NS,&check);
 assert_eq!(b.ensure_compute(0,&admission),Err(EBUSY));
 assert!(now_ns()>=RECOVERY_WAIT_NS&&now_ns()<=RECOVERY_WAIT_NS+10_000_000,"a pending witness waits out the recovery extension");
 for cancel in [false,true] {
  NOW.store(0,Ordering::SeqCst);CLOSED.store(true,Ordering::SeqCst);
  let check=||{if cancel&&now_ns()>=10_000_000{Err(ECANCELED)}else{Ok(())}};
  let admission=Admission::new(20_000_000,&check);
  assert!(matches!(b.shared.preparations.enter_until(&admission),Err(e) if e==if cancel{ECANCELED}else{EBUSY}),"gate wake storm must check the recovery deadline and cancellation");
  assert_eq!(now_ns(),if cancel{10_000_000}else{RECOVERY_WAIT_NS});
 }
 println!("PASS spent budgets, nested capacity cancellation/status, gate recovery wake storms");
}
'''


# The batch checks of `compute_packet`, one per refusal, and what the mutants put there instead.
IDLE = 'if !deferred.is_idle() {'
NO_DRAIN = 'if false {'
DRAIN_UNBOUND = '''                    bound = false;
                    drop(state);
                    drop(lease);
                    if !deferred.is_idle() {'''
DRAIN_SIBLING = '''                                drop(state);
                                drop(lease);
                                if !deferred.is_idle() {'''
DRAIN_OUTER = '''                    // free it.
                    drop(state);
                    drop(lease);
                    if !deferred.is_idle() {'''
DRAIN_PUBLICATION = '''                    if !deferred.is_idle() {
                        // Inline `replay_compute` above may have queued a failed'''
CHECK_PUBLICATION = '''deferred.finish();
                        packet.check_dependencies()?;
                        continue;'''


def main():
    source = fixture()
    mutants = [
        ('fixed', source, ''),
        ('renew-on-binding-loss', source.replace('            loop {\n                admission.check()?;', '            loop {\n                let admission = Admission::new(now_ns().saturating_add(QUEUE_WAIT_NS), &check);\n                admission.check()?;'), 'admission budget exceeded'),
        ('ignore-deadline', source.replace('if now_ns() >= self.deadline.get()', 'if false'), 'admission budget exceeded'),
        ('render-work-state', source.replace('acquire_detailed(crate::g17::job::Engine::Compute)', 'acquire_detailed(crate::g17::job::Engine::Render)'), 'compute admission takes a compute work state'),
        ('omit-gate-check', source.replace('            admission.check()?;\n            match self.try_enter()', '            match self.try_enter()').replace('admission.slice_ms()?', '10'), 'gate wake storm'),
        ('no-recovery-extension', source.replace('admission.extend_for_recovery();', ''), 'recovery extension'),
        ('report-every-error', source.replace('if matches!(result, Err(error) if error == EBUSY) && !packet.is_published() && admission.expired() {', 'if result.is_err() {'), 'only a spent budget is reported'),
        ('report-without-expiry', source.replace(' && admission.expired() {', ' {'), 'only a spent budget is reported'),
        # The failed predecessor's fence is signalled under the device mutex, or not before the
        # retry or the wait of each refusal.
        ('finish-under-mutex', source.replace(DRAIN_UNBOUND, '                    deferred.finish();\n' + DRAIN_UNBOUND), 'fences signal off the device mutex'),
        ('unbound-keeps-batch', source.replace(DRAIN_UNBOUND, NO_DRAIN.join(DRAIN_UNBOUND.split(IDLE))), 'failed predecessor'),
        ('sibling-keeps-batch', source.replace(DRAIN_SIBLING, NO_DRAIN.join(DRAIN_SIBLING.split(IDLE))), 'failed predecessor'),
        ('outer-keeps-batch', source.replace(DRAIN_OUTER, NO_DRAIN.join(DRAIN_OUTER.split(IDLE))), 'failed predecessor'),
        ('publication-keeps-batch', source.replace(DRAIN_PUBLICATION, NO_DRAIN.join(DRAIN_PUBLICATION.split(IDLE))), 'failed predecessor'),
        ('publication-unchecked', source.replace(CHECK_PUBLICATION, 'deferred.finish();'), 'failed predecessor'),
        ('untimed-publication', source.replace('admission.timed(wait, || self.wait_release(progress, observed, &admission))?;', 'self.wait_release(progress, observed, &admission)?;'), 'the report names the wait'),
    ]
    # Bind the old unbounded mutant with the review's eventual cancellation.
    mutants[1] = (mutants[1][0], mutants[1][1].replace('for mode in 0..4 {', 'CANCEL.store(PUBLICATION_WAIT_NS+10_000_000_000,Ordering::SeqCst);\n for mode in 0..4 {'), mutants[1][2])
    with tempfile.TemporaryDirectory(prefix='g17-compute-deadline-') as tmp:
        for name, code, expected in mutants:
            if name != 'fixed':
                assert code != source, f'vacuous mutation: {name}'
            path = Path(tmp) / (name + '.rs')
            path.write_text(code)
            binary = path.with_suffix('')
            subprocess.run([os.environ.get('RUSTC', 'rustc'), '--edition=2021', '-Awarnings', str(path), '-o', str(binary)], check=True)
            result = subprocess.run([str(binary)], capture_output=True, text=True, timeout=10)
            if name == 'fixed':
                assert result.returncode == 0, result.stderr
                print(result.stdout.strip())
            else:
                assert result.returncode != 0 and expected in result.stderr, result.stderr
                print('PASS negative control:', name)


if __name__ == '__main__':
    main()
