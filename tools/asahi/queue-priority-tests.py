#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Compile the production queue admission gate with controlled credentials/backends."""
from pathlib import Path
import subprocess
import tempfile
root = Path(__file__).resolve().parents[2]
s = (root / 'drivers/gpu/drm/asahi/file.rs').read_text()
a = s.index('        if data.flags & !', s.index('pub(crate) fn queue_create('))
# Keep this credential/priority fixture scoped before queue-quota accounting.
b = s.index('        let share =', a)
gate = s[a:b]
predicate = (root / 'drivers/gpu/drm/asahi/m3/m3_drm.rs').read_text().split('pub(crate) fn supports_high_priority(&self) -> bool {', 1)[1].split('\n    }', 1)[0]
submit = (root / 'drivers/gpu/drm/asahi/m3/m3_submit.rs').read_text()
ordering = submit.split('        let urgency=', 1)[1].split('        Ok(Self', 1)[0]
ordering = 'let urgency=' + ordering
arm_push = submit.split('let mut job=job.arm();', 1)[1].split('job.push();', 1)[0]
assert 'set_dont_pipeline()' in arm_push, 'm3_submit must set DRM_SCHED_FENCE_DONT_PIPELINE between arm() and push()'
assert 'uapi::drm_asahi_priority_DRM_ASAHI_PRIORITY_REALTIME - data.priority' in s
unit = r'''
#![allow(dead_code, non_upper_case_globals)]
const EINVAL:i32=22; const EACCES:i32=13;
macro_rules! cls_pr_debug { ($($arg:tt)*) => {} }
mod uapi {
 pub const drm_asahi_priority_DRM_ASAHI_PRIORITY_REALTIME:u32=3;
 pub const drm_asahi_priority_DRM_ASAHI_PRIORITY_HIGH:u32=2;
 pub const drm_asahi_queue_create_flags_DRM_ASAHI_QUEUE_CREATE_ASYNC_SUBMIT:u32=1;
}
mod bindings { pub const CAP_SYS_NICE:u32=23;
 pub unsafe fn capable(_:i32)->bool { CAP.with(|c|c.get()) }
 thread_local! {pub static CAP:std::cell::Cell<bool>=const {std::cell::Cell::new(false)};}
}
mod drm { pub mod file {
 pub fn current_is_kms_master()->bool { KMS_MASTER.with(|c|c.get()) }
 thread_local! {pub static KMS_MASTER:std::cell::Cell<bool>=const {std::cell::Cell::new(false)};}
}}
mod g17 {pub struct Gpu;}
mod m3 {pub mod m3_drm {
 #[derive(PartialEq)] pub enum Profile {Legacy, Extended}
 pub struct Soc {pub chip_id:u32}
 pub struct Backend {pub soc:Soc,pub profile:Profile}
 impl Backend {pub fn supports_high_priority(&self)->bool { PREDICATE }}
}}
struct Gpu(bool);
impl Gpu {
 fn supports_high_priority(&self)->bool { self.0 }
}
struct Reg {gpu:Gpu}
struct Data {flags:u32,priority:u32}
struct File {master:bool}
impl File {
 fn is_current_master(&self)->bool {self.master}
}
fn admit(reg_data:&Reg,data:&Data,file:&File)->Result<(),i32> { GATE Ok(()) }
mod sched {
 #[derive(Debug,PartialEq)] pub enum Priority {Low,Normal,High,Kernel}
}
fn ordering(priority:u32)->Result<(u8,sched::Priority),i32> {
 ORDERING
 Ok((urgency,priority))
}
fn main() {
 use m3::m3_drm::*;
 let mut n=0;
 let m3_cases = [
  (Backend{soc:Soc{chip_id:0x8122},profile:Profile::Extended}, true),
  (Backend{soc:Soc{chip_id:0x8122},profile:Profile::Legacy}, false),
  (Backend{soc:Soc{chip_id:0x6030},profile:Profile::Extended}, false),
 ];
 for (backend, expected) in &m3_cases {
  assert_eq!(backend.supports_high_priority(), *expected);
 }
 for high_supported in [false,true] {
  for cap in [false,true] {
   for master in [false,true] {
    for kms_master in [false,true] {
     let reg=Reg{gpu:Gpu(high_supported)};
     bindings::CAP.with(|c|c.set(cap));
     drm::file::KMS_MASTER.with(|c|c.set(kms_master));
     for flags in [0,1,u32::MAX] { for priority in [0,1,2,3,4,u32::MAX] {
      // The async flag passes this gate; a backend without it refuses it later.
      let expected=if flags&!1!=0 || priority>=3 {Err(EINVAL)}
       else if priority!=2 {Ok(())}
       else if !high_supported {Err(EINVAL)}
       else if cap||master||kms_master {Ok(())} else {Err(EACCES)};
      assert_eq!(admit(&reg,&Data{flags,priority},&File{master}),expected,
       "high_supported={high_supported} cap={cap} master={master} kms_master={kms_master} flags={flags} priority={priority}"); n+=1;
     }}
    }
   }
  }
 }
 for (uapi,expected) in [(0,sched::Priority::Low),(1,sched::Priority::Normal),(2,sched::Priority::High)] {
  assert_eq!(ordering(3-uapi),Ok((uapi as u8,expected)));
 }
 assert_eq!(ordering(4),Err(EINVAL));
 println!("{n} actual admission cases and LOW/MEDIUM/HIGH host mappings passed");
}
'''.replace('PREDICATE', predicate.replace('super::m3_profile::Profile', 'Profile')).replace('GATE', gate).replace('ORDERING', ordering)
with tempfile.TemporaryDirectory(prefix='queue-priority-') as d:
    p = Path(d) / 'gate.rs'
    p.write_text(unit)
    for enabled in [False, True]:
        subprocess.run(['rustc', '--edition=2021', *(['--cfg', 'CONFIG_DRM_ASAHI_M3_T8122'] if enabled else []), str(p), '-o', str(p.with_suffix(''))], check=True)
        # Without M3 compiled only the G17 backend is admitted.
        subprocess.run([str(p.with_suffix(''))], check=True)
print('M3 enabled/disabled gate compilation passed')
