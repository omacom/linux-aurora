#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Compile the production G18 stage-9 worker lifecycle with host devres adapters."""
import argparse
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]

HEADER = r'''
#![allow(dead_code, unused_variables, unused_imports)]
extern crate self as kernel;

mod prelude {
    pub type Result<T = ()> = std::result::Result<T, i32>;
    pub const EIO: i32 = -5;
    pub const ENODEV: i32 = -19;
    pub const GFP_KERNEL: () = ();
}

pub use prelude::*;

#[macro_export]
macro_rules! new_mutex { ($v:expr $(, $name:expr)?) => { $crate::sync::Mutex::new($v) }; }
#[macro_export]
macro_rules! new_condvar { ($name:expr) => { $crate::sync::CondVar(std::sync::Condvar::new()) }; }
#[macro_export]
macro_rules! try_pin_init { ($($t:tt)*) => { $($t)* }; }
#[macro_export]
macro_rules! dev_info { ($($t:tt)*) => {}; }
#[macro_export]
macro_rules! dev_err { ($($t:tt)*) => {}; }

mod sync {
    pub struct Arc<T: ?Sized>(pub std::sync::Arc<T>);
    impl<T: ?Sized> Clone for Arc<T> { fn clone(&self) -> Self { Self(self.0.clone()) } }
    impl<T: ?Sized> std::ops::Deref for Arc<T> { type Target = T; fn deref(&self) -> &T { &self.0 } }
    impl<T> Arc<T> {
        pub fn pin_init(v: T, _: ()) -> crate::prelude::Result<Self> {
            Ok(Self(std::sync::Arc::new(v)))
        }
    }
    impl Arc<crate::G18Owner> {
        pub fn into_runtime(self) -> Arc<dyn crate::G18Runtime> {
            let r: std::sync::Arc<dyn crate::G18Runtime> = self.0;
            Arc(r)
        }
    }
    pub struct Mutex<T>(std::sync::Mutex<T>);
    impl<T> Mutex<T> {
        pub const fn new(v: T) -> Self { Self(std::sync::Mutex::new(v)) }
        pub fn lock(&self) -> Guard<'_, T> { Guard(Some(self.0.lock().unwrap())) }
    }
    pub struct Guard<'a, T>(Option<std::sync::MutexGuard<'a, T>>);
    impl<T> std::ops::Deref for Guard<'_, T> {
        type Target = T;
        fn deref(&self) -> &T { self.0.as_ref().unwrap() }
    }
    impl<T> std::ops::DerefMut for Guard<'_, T> {
        fn deref_mut(&mut self) -> &mut T { self.0.as_mut().unwrap() }
    }
    pub struct CondVar(pub std::sync::Condvar);
    impl CondVar {
        pub fn wait<T>(&self, g: &mut Guard<'_, T>) {
            let old = g.0.take().unwrap();
            g.0 = Some(self.0.wait(old).unwrap());
        }
        pub fn notify_all(&self) { self.0.notify_all(); }
    }
}

mod workqueue {
    use std::sync::Mutex;
    pub struct Queue;
    static HANDLES: Mutex<Vec<std::thread::JoinHandle<()>>> = Mutex::new(Vec::new());
    pub fn system_long() -> Queue { Queue }
    impl Queue {
        pub fn try_spawn<F>(&self, _: (), f: F) -> crate::prelude::Result
        where
            F: FnOnce() + Send + 'static,
        {
            let h = std::thread::spawn(f);
            HANDLES.lock().unwrap().push(h);
            Ok(())
        }
    }
    pub fn join_all() {
        let handles: Vec<_> = HANDLES.lock().unwrap().drain(..).collect();
        for h in handles {
            let _ = h.join();
        }
    }
}

mod device {
    pub struct Core<'a>(pub std::marker::PhantomData<&'a ()>);
    pub struct Device<T = ()>(pub std::marker::PhantomData<T>);
}

mod platform {
    use crate::device::Core;
    pub struct Device<T> {
        pub dev: super::device::Device<T>,
        pub devres_alive: std::sync::Arc<std::sync::atomic::AtomicBool>,
        pub stage: u32,
        pub run_delay_ms: u64,
        pub fail_run: Option<i32>,
        pub events: std::sync::Arc<std::sync::Mutex<Vec<&'static str>>>,
    }
    impl<'a> AsRef<super::device::Device<Core<'a>>> for Device<Core<'a>> {
        fn as_ref(&self) -> &super::device::Device<Core<'a>> { &self.dev }
    }
}

use crate::device::Core;
use std::sync::{atomic::{AtomicBool, Ordering}, Arc as StdArc, Mutex as StdMutex};
use kernel::sync::{Arc, CondVar, Mutex};

const STAGE_RENDER: u32 = 9;
const STAGE_HEARTBEAT: u32 = 4;
const STAGE_QUEUE_REGISTER: u32 = 5;
const STAGE_SCHEDULER_BIND: u32 = 6;
const STAGE_POOL_BIND: u32 = 7;

pub trait G18Runtime {}
pub struct G18Owner { session: Mutex<Retained> }
impl G18Runtime for G18Owner {}

struct T8152Probe { stage: u32 }

struct Memory {
    devres_alive: StdArc<AtomicBool>,
    events: StdArc<StdMutex<Vec<&'static str>>>,
}
impl Memory {
    fn log_trace_journal(&self, _: &()) {
        assert!(self.devres_alive.load(Ordering::SeqCst), "devres revoked before trace journal");
        self.events.lock().unwrap().push("journal");
    }
}

struct Session {
    dev: (),
    memory: Option<Memory>,
    devres_alive: StdArc<AtomicBool>,
    run_delay_ms: u64,
    fail_run: Option<i32>,
    events: StdArc<StdMutex<Vec<&'static str>>>,
}

impl Session {
    fn device(&self) -> &() { &self.dev }
    fn run(&mut self) -> Result {
        if self.run_delay_ms > 0 {
            std::thread::sleep(std::time::Duration::from_millis(self.run_delay_ms));
        }
        // Mirrors DevresIoMem::try_access().ok_or(ENODEV) during RTKit/encode MMIO.
        if !self.devres_alive.load(Ordering::SeqCst) {
            self.events.lock().unwrap().push("run_enodev");
            return Err(ENODEV);
        }
        self.events.lock().unwrap().push("run_ok");
        if let Some(err) = self.fail_run {
            return Err(err);
        }
        Ok(())
    }
    fn dump_fault_evidence(&mut self, _: &str) {
        assert!(self.devres_alive.load(Ordering::SeqCst), "devres revoked before fault dump");
        self.events.lock().unwrap().push("fault_dump");
    }
    fn drain(&mut self) -> Result {
        assert!(self.devres_alive.load(Ordering::SeqCst), "devres revoked before drain");
        Err(EIO)
    }
}

struct Retained(Option<Session>);
impl Retained {
    fn stop(&mut self, _: &str) -> Result {
        if let Some(s) = self.0.as_ref() {
            assert!(s.devres_alive.load(Ordering::SeqCst), "devres revoked before stop");
            s.events.lock().unwrap().push("stop");
        }
        Ok(())
    }
}
impl Drop for Retained {
    fn drop(&mut self) {
        if let Some(s) = self.0.as_ref() {
            if s.devres_alive.load(Ordering::SeqCst) {
                s.events.lock().unwrap().push("dropped");
            } else {
                s.events.lock().unwrap().push("dropped_after_revoke");
            }
        }
    }
}

fn prepare_firmware_session(
    pdev: &platform::Device<device::Core<'_>>,
    _probe: T8152Probe,
) -> Result<Retained> {
    let mem = Memory {
        devres_alive: pdev.devres_alive.clone(),
        events: pdev.events.clone(),
    };
    Ok(Retained(Some(Session {
        dev: (),
        memory: Some(mem),
        devres_alive: pdev.devres_alive.clone(),
        run_delay_ms: pdev.run_delay_ms,
        fail_run: pdev.fail_run,
        events: pdev.events.clone(),
    })))
}

fn run_probe(pdev: &platform::Device<device::Core<'_>>) -> Result {
    let ret = stage_firmware(pdev, T8152Probe { stage: pdev.stage }).map(|_| ());
    // Mirrors driver core revoking DevresIoMem as soon as probe returns Err.
    if ret.is_err() {
        pdev.devres_alive.store(false, Ordering::SeqCst);
        pdev.events.lock().unwrap().push("devres_revoked");
    }
    ret
}

'''

TESTS = r'''
fn make_pdev(delay_ms: u64, fail_run: Option<i32>) -> platform::Device<device::Core<'static>> {
    platform::Device {
        dev: device::Device(std::marker::PhantomData),
        devres_alive: StdArc::new(AtomicBool::new(true)),
        stage: STAGE_RENDER,
        run_delay_ms: delay_ms,
        fail_run,
        events: StdArc::new(StdMutex::new(Vec::new())),
    }
}

#[test]
fn stage9_keeps_devres_alive_until_worker_finishes() {
    let pdev = make_pdev(40, None);
    let ret = run_probe(&pdev);
    workqueue::join_all();
    assert_eq!(ret, Err(ENODEV));
    let events = pdev.events.lock().unwrap().clone();
    assert_eq!(events, vec!["run_ok", "stop", "journal", "dropped", "devres_revoked"]);
}

#[test]
fn stage9_propagates_worker_error_after_clean_unwind() {
    let pdev = make_pdev(20, Some(EIO));
    let ret = run_probe(&pdev);
    workqueue::join_all();
    assert_eq!(ret, Err(EIO));
    let events = pdev.events.lock().unwrap().clone();
    assert_eq!(
        events,
        vec!["run_ok", "fault_dump", "stop", "journal", "dropped", "devres_revoked"]
    );
}
'''


def extract_stage_firmware(source: str) -> str:
    start = source.index('struct StageRenderDone')
    end = source.index('/// Entry point called by the driver')
    chunk = source[start:end]
    out = []
    for line in chunk.splitlines():
        if line.strip() in ('#[pin_data]', '#[pin]'):
            continue
        line = line.replace(' <- ', ': ')
        line = line.replace('let owner: Arc<dyn G18Runtime> = owner;',
                            'let owner: Arc<dyn G18Runtime> = owner.into_runtime();')
        out.append(line)
    return '\n'.join(out)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out', type=Path)
    ap.add_argument('--mutation', choices=['no-wait', 'signal-before-drop'])
    args = ap.parse_args()
    work = (args.out or Path(tempfile.mkdtemp(prefix='g18-stage9-'))).resolve()
    work.mkdir(parents=True, exist_ok=True)
    src = (ROOT / 'drivers/gpu/drm/asahi/g18/boot/mod.rs').read_text()
    code = extract_stage_firmware(src)
    if args.mutation == 'no-wait':
        needle = '        let mut guard = completion.result.lock();\n        while guard.is_none() {\n            completion.done.wait(&mut guard);\n        }\n        let result = guard.take().unwrap_or(Err(EIO));\n        drop(guard);\n        return match result {\n            Ok(()) => {\n                dev_info!(\n                    dev,\n                    "G18 stage {} complete; exiting ENODEV with every owner retained\\n",\n                    stage\n                );\n                Err(ENODEV)\n            }\n            Err(error) => Err(error),\n        };'
        assert needle in code, 'no-wait mutation target missing'
        code = code.replace(needle, '        return Err(ENODEV);')
    elif args.mutation == 'signal-before-drop':
        needle = '            drop(retained);\n            *worker_done.result.lock() = Some(result);\n            worker_done.done.notify_all();'
        assert needle in code, 'signal-before-drop mutation target missing'
        code = code.replace(
            needle,
            '            *worker_done.result.lock() = Some(result);\n            worker_done.done.notify_all();\n            std::thread::sleep(std::time::Duration::from_millis(30));\n            drop(retained);',
        )
    (work / 'test.rs').write_text(HEADER + code + TESTS)
    subprocess.run(
        ['rustc', '--edition=2021', '--test', str(work / 'test.rs'), '-o', str(work / 'test')],
        check=True,
    )
    res = subprocess.run([str(work / 'test')])
    raise SystemExit(res.returncode)


if __name__ == '__main__':
    main()
