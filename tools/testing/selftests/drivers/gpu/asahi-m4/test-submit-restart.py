#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
# Copyright (C) 2026 Eryk Wieliczko
"""Compile the production submission boundary and observe output-sync side effects."""
from common import kernel_root, output_dir, rustc
import subprocess
s=(kernel_root()/'drivers/gpu/drm/asahi/g16/queue.rs').read_text();a=s.index('    fn submit(',s.index('impl crate::queue::Queue for Queue'));b=s.index('{',a);i=b+1;n=1
while n:n+=(s[i]=='{')-(s[i]=='}');i+=1
body=s[a:i]
r=r'''
#![allow(dead_code,unused_variables)]
use std::pin::Pin;use std::sync::atomic::{AtomicU32,Ordering};
type Result<T=()> = std::result::Result<T,i32>;const ERESTARTSYS:i32=512;const EBUSY:i32=16;const EIO:i32=5;const ENOMEM:i32=12;const ENOSPC:i32=28;
type KVec<T>=Vec<T>;type KVVec<T>=Vec<T>;type KBox<T>=Box<T>;
mod xarray{pub struct XArray<T>(pub T);}
mod file{pub struct SyncItem;pub struct Object;}
mod driver{pub struct AsahiRegData<'a>(pub &'a ());}
mod fence{use super::{Result,EIO,ENOMEM,ENOSPC};pub fn untouched_refusal(published:bool,result:&Result)->bool{!published&&matches!(result,Err(e)if *e==ENOMEM||*e==ENOSPC)}pub fn submit_result(published:bool,result:Result)->Result{match result{Err(e)if published&&(e==ENOMEM||e==ENOSPC)=>Err(EIO),r=>r}}}
static ACCEPTED:AtomicU32=AtomicU32::new(0);static REFUSED:AtomicU32=AtomicU32::new(0);
struct Syncs;impl Syncs{fn new(_v:Vec<file::SyncItem>,_n:usize)->Self{Self}fn publish(&mut self,_f:&u32)->Result{ACCEPTED.fetch_add(1,Ordering::SeqCst);Ok(())}fn refuse(&self,_t:&(),error:i32){assert_ne!(error,ERESTARTSYS);REFUSED.fetch_add(1,Ordering::SeqCst);}}
struct Status;impl Status{fn record_if_device_loss(&self,_e:i32){}}
struct Vm{status:Status}struct Queue{vm:Vm,timeline:(),next:Result<u32>}
mod queue{use super::*;impl Queue{fn submit_job(&self,_id:u64,syncs:&mut Syncs,_count:usize,_raw:&[u8],_objects:Pin<&xarray::XArray<KBox<file::Object>>>,outputs_published:&mut bool)->Result{let fence=self.next?;let r=syncs.publish(&fence);if r.is_ok(){*outputs_published=true;}r}
__SUBMIT__
}
#[test]fn restart_has_no_output_fence_and_retry_accepts_once(){
 let mut q=Queue{vm:Vm{status:Status},timeline:(),next:Err(ERESTARTSYS)};
 let data=driver::AsahiRegData(&());let objects=xarray::XArray(Box::new(file::Object));
 assert_eq!(q.submit(&data,1,vec![file::SyncItem],0,&[],Pin::new(&objects)),Err(ERESTARTSYS));
 assert_eq!(REFUSED.load(Ordering::SeqCst),0);assert_eq!(ACCEPTED.load(Ordering::SeqCst),0);
 q.next=Ok(42);q.submit(&data,1,vec![file::SyncItem],0,&[],Pin::new(&objects)).unwrap();
 assert_eq!(REFUSED.load(Ordering::SeqCst),0);assert_eq!(ACCEPTED.load(Ordering::SeqCst),1);
 q.next=Err(EBUSY);assert_eq!(q.submit(&data,2,vec![file::SyncItem],0,&[],Pin::new(&objects)),Err(EBUSY));
 assert_eq!(REFUSED.load(Ordering::SeqCst),1);assert_eq!(ACCEPTED.load(Ordering::SeqCst),1);
}}
'''.replace('__SUBMIT__',body)
out=output_dir();p=out/'submit-restart.rs';p.write_text(r);subprocess.run(rustc()+['--edition=2021','--test',str(p),'-o',str(out/'submit-restart')],check=True);subprocess.run([str(out/'submit-restart')],check=True)
