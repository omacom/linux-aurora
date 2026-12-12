#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""G17P's device-wide compute objects are allocated in SUBMIT and installed at publication.

Runs the production `Backend::provision_shared` (SUBMIT) and `Backend::shared_compute`
(publication) against mocked firmware state, allocations and leases:

- SUBMIT allocates the shared aperture and the scheduler while neither is installed nor
  prepared, as device memory (the root memory cgroup), and nothing where the firmware's
  InitData has no aperture objects (M5, whose variants share G17P's compute program); an
  allocation failure is the SUBMIT's error and leaves nothing prepared, and a recovery
  during the allocation prepares again instead of failing the SUBMIT;
- publication installs the prepared aperture, never allocates, fails with EIO if none was
  prepared, and checks the admission, the crash flag and its lease before installing.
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
    methods = '\n'.join(item(runtime, sig) for sig in ['    fn provision_shared(', '    fn shared_compute('])
    methods = (methods.replace('super::object::Allocator', 'Allocator').replace('super::initdata::', '')
               .replace('super::freelist::ComputeCapacity', 'ComputeCapacity').replace('super::Firmware', 'Firmware')
               .replace('crate::memacct::device_memory', 'device_memory').replace('pub(super) ', ''))
    return r'''
#![allow(dead_code)]
use std::sync::{Mutex,MutexGuard,atomic::{AtomicBool,AtomicUsize,Ordering}};
type Result<T=()> = std::result::Result<T,i32>;
const EIO:i32=-5;const EAGAIN:i32=-11;const ENODEV:i32=-19;const ENOMEM:i32=-12;const ECANCELED:i32=-125;
static ALLOCATED:AtomicUsize=AtomicUsize::new(0);static REFUSE:AtomicBool=AtomicBool::new(false);
static DEVICE_SCOPE:AtomicBool=AtomicBool::new(false);static CANCEL:AtomicBool=AtomicBool::new(false);
static CURRENT:AtomicBool=AtomicBool::new(true);static STALE:AtomicUsize=AtomicUsize::new(0);
struct Admission<'a>(std::marker::PhantomData<&'a ()>);
const ADMISSION: Admission<'static> = Admission(std::marker::PhantomData);
impl Admission<'_>{fn check(&self)->Result{if CANCEL.load(Ordering::SeqCst){Err(ECANCELED)}else{Ok(())}}}
struct Gate;struct Lease;
impl Gate{fn enter(&self,_:bool)->Result<Lease>{Ok(Lease)} fn enter_until(&self,a:&Admission<'_>)->Result<Lease>{a.check()?;Ok(Lease)}}
impl Lease{fn is_current(&self)->bool{if STALE.load(Ordering::SeqCst)>0{STALE.fetch_sub(1,Ordering::SeqCst);return false;}CURRENT.load(Ordering::SeqCst)}}
struct State(Mutex<Option<Box<Firmware>>>);
impl State{fn lock(&self)->MutexGuard<'_,Option<Box<Firmware>>>{self.0.lock().unwrap()}}
struct Variant{compute:Layout}
struct Layout(bool);impl Layout{fn needs_shared_aperture(&self)->bool{self.0}}
struct Builder(Mutex<()>);impl Builder{fn lock(&self)->MutexGuard<'_,()>{self.0.lock().unwrap()}}
struct Shared{variant:Variant,compute_provision:Builder,preparations:Gate,state:State,crashed:AtomicBool}
impl Shared{fn drm(&self)->Result<()>{Ok(())}}
struct Context{m5:bool}impl Context{fn vm(&self)->&(){&()} fn is_m5(&self)->bool{self.m5}}
struct Backend{shared:Shared,context:Context}
struct ComputeCapacity;
struct Allocator<'a>{dev:&'a (),uat:&'a (),client:Option<&'a ()>}
fn no_scope<T>(f:impl FnOnce()->T)->T{f()}
fn device_memory<T>(f:impl FnOnce()->T)->T{DEVICE_SCOPE.store(true,Ordering::SeqCst);let r=f();DEVICE_SCOPE.store(false,Ordering::SeqCst);r}
fn allocate()->Result{
 assert!(DEVICE_SCOPE.load(Ordering::SeqCst),"device-wide objects must be device memory");
 if REFUSE.load(Ordering::SeqCst){return Err(ENOMEM);}ALLOCATED.fetch_add(1,Ordering::SeqCst);Ok(())
}
#[derive(Debug)]struct ComputeShared;#[derive(Debug)]struct ComputeScheduler;
impl ComputeShared{fn new()->Result<Self>{allocate()?;Ok(Self)}}
impl ComputeScheduler{fn new(a:&Allocator<'_>)->Result<Self>{assert!(a.client.is_none());allocate()?;Ok(Self)}}
struct Init{aperture:bool,shared:bool,scheduler:bool,cached:usize}
impl Init{
 fn hosts_compute_aperture(&self)->bool{self.aperture}
 fn has_compute_shared(&self)->bool{self.shared}
 fn has_compute_scheduler(&self)->bool{self.scheduler}
 fn cache_compute_vm(&mut self,_:&())->Result{self.cached+=1;Ok(())}
 fn install_compute_shared(&mut self,prepared:&mut Option<ComputeShared>)->Result{
  if self.shared{return Ok(());}if prepared.is_none(){return Err(EIO);}if !self.aperture{return Err(ENODEV);}
  *prepared=None;self.shared=true;Ok(())}
}
struct Queues{prepared_shared:Option<ComputeShared>,prepared_scheduler:Option<ComputeScheduler>}
struct Firmware{init:Init,uat:(),queues:Queues}
impl Backend{
''' + methods + r'''
}
// `g17p`: the variant's compute program is G17P's, which M5 variants share; only the InitData
// objects decide.
fn backend(m5:bool,shared:bool,scheduler:bool)->Backend{backend_of(m5,!m5,shared,scheduler)}
fn backend_of(m5:bool,g17p:bool,shared:bool,scheduler:bool)->Backend{
 Backend{context:Context{m5},shared:Shared{variant:Variant{compute:Layout(g17p)},compute_provision:Builder(Mutex::new(())),preparations:Gate,crashed:AtomicBool::new(false),state:State(Mutex::new(Some(Box::new(Firmware{uat:(),
  init:Init{aperture:!m5,shared,scheduler,cached:0},queues:Queues{prepared_shared:None,prepared_scheduler:None}}))))}}
}
fn fw<'a>(b:&'a Backend)->MutexGuard<'a,Option<Box<Firmware>>>{b.shared.state.lock()}
fn main(){
 // SUBMIT: allocates what is neither installed nor prepared, once.
 let b=backend(false,false,false);
 let start=std::sync::Barrier::new(8);
 std::thread::scope(|scope| {
     for _ in 0..8 {
         scope.spawn(|| { start.wait(); assert_eq!(b.provision_shared(),Ok(())); });
     }
 });
 assert_eq!(ALLOCATED.load(Ordering::SeqCst),2);
 assert!(fw(&b).as_ref().unwrap().queues.prepared_shared.is_some()&&fw(&b).as_ref().unwrap().queues.prepared_scheduler.is_some());
 assert_eq!(b.provision_shared(),Ok(()));
 assert_eq!(ALLOCATED.load(Ordering::SeqCst),2,"prepared objects must not be allocated again");
 // Publication installs the prepared aperture and allocates nothing.
 assert_eq!(b.shared_compute(&ADMISSION),Ok(()));
 {let g=fw(&b);let f=g.as_ref().unwrap();assert!(f.init.shared&&f.queues.prepared_shared.is_none()&&f.init.cached==1);}
 assert_eq!(b.shared_compute(&ADMISSION),Ok(()));
 assert_eq!(fw(&b).as_ref().unwrap().init.cached,2);
 assert_eq!(ALLOCATED.load(Ordering::SeqCst),2,"publication must not allocate");
 // Installed objects are not prepared again.
 let b=backend(false,true,true);
 assert_eq!(b.provision_shared(),Ok(()));
 assert_eq!(ALLOCATED.load(Ordering::SeqCst),2);
 // A refused allocation is the SUBMIT's error and prepares nothing.
 let b=backend(false,false,false);
 REFUSE.store(true,Ordering::SeqCst);
 assert_eq!(b.provision_shared(),Err(ENOMEM),"a refused allocation must fail the SUBMIT");
 REFUSE.store(false,Ordering::SeqCst);
 assert!(fw(&b).as_ref().unwrap().queues.prepared_shared.is_none());
 // Publication without a prepared aperture fails and installs nothing; it never builds one.
 assert_eq!(b.shared_compute(&ADMISSION),Err(EIO),"publication must not allocate an aperture SUBMIT did not prepare");
 assert!(!fw(&b).as_ref().unwrap().init.shared);
 // A cancelled admission, a stale lease or a crash installs nothing.
 assert_eq!(b.provision_shared(),Ok(()));
 CANCEL.store(true,Ordering::SeqCst);
 assert_eq!(b.shared_compute(&ADMISSION),Err(ECANCELED));
 CANCEL.store(false,Ordering::SeqCst);
 CURRENT.store(false,Ordering::SeqCst);
 assert_eq!(b.shared_compute(&ADMISSION),Err(EAGAIN));
 CURRENT.store(true,Ordering::SeqCst);
 b.shared.crashed.store(true,Ordering::SeqCst);
 assert_eq!(b.shared_compute(&ADMISSION),Err(EIO));
 b.shared.crashed.store(false,Ordering::SeqCst);
 assert!(!fw(&b).as_ref().unwrap().init.shared&&fw(&b).as_ref().unwrap().queues.prepared_shared.is_some(),"a refused publication must keep the prepared aperture");
 assert_eq!(b.shared_compute(&ADMISSION),Ok(()));
 assert!(fw(&b).as_ref().unwrap().init.shared);
 // M5 has neither, also with G17P's compute program: nothing is allocated or installed.
 for g17p in [false,true]{
  let before=ALLOCATED.load(Ordering::SeqCst);
  let b=backend_of(true,g17p,false,false);
  assert_eq!(b.provision_shared(),Ok(()),"M5 has neither");
  assert_eq!(b.shared_compute(&ADMISSION),Ok(()),"M5 has neither");
  assert_eq!(ALLOCATED.load(Ordering::SeqCst),before,"M5 has neither");
  assert!(!fw(&b).as_ref().unwrap().init.shared,"M5 has neither");
 }
 // A G17 variant whose compute program is not G17P's (V25F84) still has both.
 let before=ALLOCATED.load(Ordering::SeqCst);
 let b=backend_of(false,false,false,false);
 assert_eq!(b.provision_shared(),Ok(()));
 assert_eq!(ALLOCATED.load(Ordering::SeqCst),before+2,"V25F84 firmware has the aperture objects");
 assert_eq!(b.shared_compute(&ADMISSION),Ok(()));
 assert!(fw(&b).as_ref().unwrap().init.shared,"V25F84 firmware has the aperture objects");
 // A recovery while SUBMIT allocated: it prepares again for the new firmware, not EAGAIN.
 let before=ALLOCATED.load(Ordering::SeqCst);
 let b=backend(false,false,false);
 STALE.store(1,Ordering::SeqCst);
 assert_eq!(b.provision_shared(),Ok(()),"a stale lease must prepare again");
 assert_eq!(ALLOCATED.load(Ordering::SeqCst),before+4);
 assert!(fw(&b).as_ref().unwrap().queues.prepared_shared.is_some());
 println!("PASS G17P compute aperture and scheduler: SUBMIT prepares them once as device memory, fails on a refusal and prepares again after a recovery; publication installs the prepared aperture, never allocates, and keeps it on cancel, stale lease or crash; M5 has neither, whatever its compute program");
}
'''


def main():
    source = fixture()
    mutants = [
        ('fixed', source, ''),
        ('publication-builds', source.replace(
            'firmware.init.install_compute_shared(&mut firmware.queues.prepared_shared)?;',
            'if firmware.queues.prepared_shared.is_none() { firmware.queues.prepared_shared = '
            'Some(device_memory(ComputeShared::new)?); }\n'
            '        firmware.init.install_compute_shared(&mut firmware.queues.prepared_shared)?;'),
         'publication must not allocate'),
        ('charged-to-client', source.replace('= device_memory(|| -> Result<_>', '= no_scope(|| -> Result<_>'),
         'must be device memory'),
        ('swallow-refusal', source.replace(
            'shared.then(ComputeShared::new).transpose()?', 'shared.then(ComputeShared::new).transpose().unwrap_or(None)').replace(
            '(&alloc)).transpose()?', '(&alloc)).transpose().unwrap_or(None)'),
         'must fail the SUBMIT'),
        ('program-gate', source.replace(
            'let hosts = firmware.init.hosts_compute_aperture();',
            'let hosts = self.shared.variant.compute.needs_shared_aperture();'),
         'M5 has neither'),
        ('stale-lease-fails', source.replace(
            '            let current = lease.is_current();\n',
            '            let current = lease.is_current();\n            if !current { return Err(EAGAIN); }\n'),
         'a stale lease must prepare again'),
    ]
    with tempfile.TemporaryDirectory(prefix='g17-compute-constructors-') as tmp:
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
                assert result.returncode != 0 and expected in result.stderr, (name, result.stderr)
                print('PASS negative control:', name)


if __name__ == '__main__':
    main()
