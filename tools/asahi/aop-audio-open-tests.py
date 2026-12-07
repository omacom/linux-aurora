#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Run the production aop_pcm_open() unwind logic against host mocks.

Extracts aop_pcm_open() verbatim from sound/soc/apple/aop_audio.rs and builds
it with rustc --test to verify that every error path after POWER_STATE_IDLE
releases any acquired DMA channel first and restores POWER_STATE_OFF ('idle'),
while the success path dismisses both guards and increments open_streams.
"""
import argparse
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
AOP_AUDIO = ROOT / 'sound/soc/apple/aop_audio.rs'


def extract_fn(source: str, signature: str) -> str:
    start = source.index(signature)
    brace = source.index('{', start)
    depth, end = 1, brace + 1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[start:end]


def apply_mutation(fn_src: str, mutation: str | None) -> str:
    if mutation is None:
        return fn_src
    if mutation == 'drop-power-guard':
        m = re.search(
            r'let power = ScopeGuard::new\(\|\| \{.*?\}\);',
            fn_src,
            flags=re.S,
        )
        if not m:
            raise RuntimeError('mutation site missing: drop-power-guard')
        return fn_src[:m.start()] + 'let power = ScopeGuard::new(|| {});' + fn_src[m.end():]
    if mutation == 'no-dismiss':
        if 'power.dismiss();' not in fn_src:
            raise RuntimeError('mutation site missing: no-dismiss')
        return fn_src.replace('power.dismiss();', 'let _ = &power;', 1)
    if mutation == 'swap-dma-power-order':
        m = re.search(
            r'let power = ScopeGuard::new\(\|\| \{.*?\}\);',
            fn_src,
            flags=re.S,
        )
        chan_marker = 'let channel = ScopeGuard::new(|| unsafe { bindings::dma_release_channel(dma_chan) });'
        if not m or chan_marker not in fn_src:
            raise RuntimeError('mutation site missing: swap-dma-power-order')
        power_stmt = m.group(0)
        without = fn_src[:m.start()] + fn_src[m.end():]
        return without.replace(chan_marker, chan_marker + '\n    ' + power_stmt, 1)
    raise RuntimeError(f'unknown mutation: {mutation}')


HARNESS = r'''
#![allow(dead_code, unused_imports, unused_variables, non_camel_case_types, non_upper_case_globals)]
use std::cell::RefCell;
use std::ffi::c_void;
use std::ptr;
use std::sync::atomic::{AtomicU32, Ordering::Relaxed};

const POWER_STATE_OFF: u32 = 0x69646c65;
const POWER_STATE_IDLE: u32 = 0x70773120;
const POWER_STATE_ON: u32 = 0x70777264;

#[derive(Clone, Copy, Debug)]
struct Error(i32);
impl Error {
    fn to_errno(self) -> i32 {
        self.0
    }
}
const EINVAL: Error = Error(-22);
const EIO: Error = Error(-5);
const ENOMEM: Error = Error(-12);
const ENODEV: Error = Error(-19);

macro_rules! dev_err {
    ($($tt:tt)*) => {};
}

struct ScopeGuard<F: FnOnce()> {
    func: Option<F>,
}
impl<F: FnOnce()> ScopeGuard<F> {
    fn new(func: F) -> Self {
        Self { func: Some(func) }
    }
    fn dismiss(mut self) {
        self.func = None;
    }
}
impl<F: FnOnce()> Drop for ScopeGuard<F> {
    fn drop(&mut self) {
        if let Some(f) = self.func.take() {
            f();
        }
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
enum Event {
    Power(u32, u32),
    DmaRequest,
    SetManagedBuffer,
    RefineHwparams,
    PcmOpen,
    DmaRelease,
    PcmCloseRelease,
}

#[derive(Default)]
struct FaultPlan {
    fail_idle: bool,
    fail_dma_req: bool,
    fail_buf_alloc: bool,
    fail_refine: bool,
    strip_float_fmt: bool,
    fail_pcm_open: bool,
    fail_power_on: bool,
}

thread_local! {
    static EVENTS: RefCell<Vec<Event>> = const { RefCell::new(Vec::new()) };
    static PLAN: RefCell<FaultPlan> = RefCell::new(FaultPlan::default());
}

fn push_event(ev: Event) {
    EVENTS.with(|e| e.borrow_mut().push(ev));
}

fn take_events() -> Vec<Event> {
    EVENTS.with(|e| std::mem::take(&mut *e.borrow_mut()))
}

struct SndSocAopData {
    dev: (),
    open_streams: AtomicU32,
}

impl SndSocAopData {
    fn set_audio_power(&self, pstate: u32, unk1: u32) -> Result<(), Error> {
        push_event(Event::Power(pstate, unk1));
        PLAN.with(|p| {
            let p = p.borrow();
            if pstate == POWER_STATE_IDLE && p.fail_idle {
                return Err(EIO);
            }
            if pstate == POWER_STATE_ON && p.fail_power_on {
                return Err(EIO);
            }
            Ok(())
        })
    }
    fn request_dma_channel(&self) -> Result<*mut bindings::dma_chan, Error> {
        push_event(Event::DmaRequest);
        PLAN.with(|p| {
            if p.borrow().fail_dma_req {
                Err(ENODEV)
            } else {
                Ok(Box::into_raw(Box::new(bindings::dma_chan {
                    device: Box::into_raw(Box::new(bindings::dma_device {
                        dev: ptr::null_mut(),
                    })),
                })))
            }
        })
    }
}

struct Arc<T>(std::marker::PhantomData<T>);
impl<T> Arc<T> {
    unsafe fn borrow<'a>(ptr: *const T) -> &'a T {
        unsafe { &*ptr }
    }
}

mod bindings {
    use super::*;
    pub const SNDRV_PCM_INFO_MMAP: u32 = 1;
    pub const SNDRV_PCM_INFO_MMAP_VALID: u32 = 2;
    pub const SNDRV_PCM_INFO_INTERLEAVED: u32 = 4;
    pub const BINDINGS_SNDRV_PCM_FMTBIT_FLOAT_LE: u64 = 1 << 14;
    pub const SNDRV_PCM_RATE_48000: u32 = 1 << 7;
    pub const SNDRV_DMA_TYPE_UNKNOWN: i32 = 0;
    pub const SNDRV_DMA_TYPE_DEV_IRAM: i32 = 4;

    #[derive(Default)]
    pub struct snd_pcm_hardware {
        pub info: u32,
        pub formats: u64,
        pub subformats: u32,
        pub rates: u32,
        pub rate_min: u32,
        pub rate_max: u32,
        pub channels_min: u32,
        pub channels_max: u32,
        pub periods_min: u32,
        pub buffer_bytes_max: usize,
        pub period_bytes_max: usize,
        pub periods_max: u32,
        pub period_bytes_min: usize,
        pub fifo_size: usize,
    }
    pub struct dma_device {
        pub dev: *mut c_void,
    }
    pub struct dma_chan {
        pub device: *mut dma_device,
    }
    pub struct snd_dma_device {
        pub type_: i32,
    }
    pub struct snd_dma_buffer {
        pub dev: snd_dma_device,
    }
    pub struct snd_pcm_runtime {
        pub hw: snd_pcm_hardware,
    }
    pub struct snd_pcm_substream {
        pub private_data: *mut c_void,
        pub dma_buffer: snd_dma_buffer,
        pub runtime: *mut snd_pcm_runtime,
    }
    #[derive(Default)]
    pub struct snd_dmaengine_dai_dma_data {
        pub dummy: u32,
    }

    pub unsafe fn dma_release_channel(chan: *mut dma_chan) {
        push_event(Event::DmaRelease);
        if !chan.is_null() {
            unsafe {
                let dev = (*chan).device;
                drop(Box::from_raw(chan));
                if !dev.is_null() {
                    drop(Box::from_raw(dev));
                }
            }
        }
    }
    pub unsafe fn snd_pcm_set_managed_buffer(
        _substream: *mut snd_pcm_substream,
        _type_: i32,
        _dev: *mut c_void,
        _size: usize,
        _max: usize,
    ) -> i32 {
        push_event(Event::SetManagedBuffer);
        PLAN.with(|p| if p.borrow().fail_buf_alloc { ENOMEM.to_errno() } else { 0 })
    }
    pub unsafe fn snd_dmaengine_pcm_refine_runtime_hwparams(
        _substream: *mut snd_pcm_substream,
        _dai: *mut snd_dmaengine_dai_dma_data,
        hw: *mut snd_pcm_hardware,
        _chan: *mut dma_chan,
    ) -> i32 {
        push_event(Event::RefineHwparams);
        PLAN.with(|p| {
            let p = p.borrow();
            if p.fail_refine {
                return EIO.to_errno();
            }
            if p.strip_float_fmt {
                unsafe { (*hw).formats = 0 };
            }
            0
        })
    }
    pub unsafe fn snd_dmaengine_pcm_open(
        _substream: *mut snd_pcm_substream,
        chan: *mut dma_chan,
    ) -> i32 {
        push_event(Event::PcmOpen);
        PLAN.with(|p| {
            if p.borrow().fail_pcm_open {
                EIO.to_errno()
            } else {
                // Ownership accepted; release mock allocation in mock close or here on success.
                unsafe {
                    let dev = (*chan).device;
                    drop(Box::from_raw(chan));
                    if !dev.is_null() {
                        drop(Box::from_raw(dev));
                    }
                }
                0
            }
        })
    }
    pub unsafe fn snd_dmaengine_pcm_close_release_chan(_substream: *mut snd_pcm_substream) -> i32 {
        push_event(Event::PcmCloseRelease);
        0
    }
}

__AOP_PCM_OPEN__

fn run_open(plan: FaultPlan) -> (i32, u32, Vec<Event>) {
    take_events();
    PLAN.with(|p| *p.borrow_mut() = plan);
    let data = SndSocAopData {
        dev: (),
        open_streams: AtomicU32::new(0),
    };
    let mut runtime = bindings::snd_pcm_runtime {
        hw: bindings::snd_pcm_hardware::default(),
    };
    let mut substream = bindings::snd_pcm_substream {
        private_data: (&data as *const SndSocAopData as *mut c_void),
        dma_buffer: bindings::snd_dma_buffer {
            dev: bindings::snd_dma_device {
                type_: bindings::SNDRV_DMA_TYPE_UNKNOWN,
            },
        },
        runtime: &mut runtime,
    };
    let ret = unsafe { aop_pcm_open(&mut substream) };
    (ret, data.open_streams.load(Relaxed), take_events())
}

#[test]
fn idle_power_failure_returns_without_off() {
    let (ret, open, ev) = run_open(FaultPlan { fail_idle: true, ..Default::default() });
    assert_eq!(ret, EIO.to_errno());
    assert_eq!(open, 0);
    assert_eq!(ev, vec![Event::Power(POWER_STATE_IDLE, 0)]);
}

#[test]
fn dma_request_failure_restores_idle_power() {
    let (ret, open, ev) = run_open(FaultPlan { fail_dma_req: true, ..Default::default() });
    assert_eq!(ret, ENODEV.to_errno());
    assert_eq!(open, 0);
    assert_eq!(
        ev,
        vec![
            Event::Power(POWER_STATE_IDLE, 0),
            Event::DmaRequest,
            Event::Power(POWER_STATE_OFF, 0),
        ]
    );
}

#[test]
fn buffer_alloc_failure_releases_dma_before_power_off() {
    let (ret, open, ev) = run_open(FaultPlan { fail_buf_alloc: true, ..Default::default() });
    assert_eq!(ret, ENOMEM.to_errno());
    assert_eq!(open, 0);
    assert_eq!(
        ev,
        vec![
            Event::Power(POWER_STATE_IDLE, 0),
            Event::DmaRequest,
            Event::SetManagedBuffer,
            Event::DmaRelease,
            Event::Power(POWER_STATE_OFF, 0),
        ]
    );
}

#[test]
fn refine_failure_releases_dma_before_power_off() {
    let (ret, open, ev) = run_open(FaultPlan { fail_refine: true, ..Default::default() });
    assert_eq!(ret, EIO.to_errno());
    assert_eq!(open, 0);
    assert_eq!(
        ev,
        vec![
            Event::Power(POWER_STATE_IDLE, 0),
            Event::DmaRequest,
            Event::SetManagedBuffer,
            Event::RefineHwparams,
            Event::DmaRelease,
            Event::Power(POWER_STATE_OFF, 0),
        ]
    );
}

#[test]
fn unsupported_format_releases_dma_before_power_off() {
    let (ret, open, ev) = run_open(FaultPlan { strip_float_fmt: true, ..Default::default() });
    assert_eq!(ret, EINVAL.to_errno());
    assert_eq!(open, 0);
    assert_eq!(
        ev,
        vec![
            Event::Power(POWER_STATE_IDLE, 0),
            Event::DmaRequest,
            Event::SetManagedBuffer,
            Event::RefineHwparams,
            Event::DmaRelease,
            Event::Power(POWER_STATE_OFF, 0),
        ]
    );
}

#[test]
fn dmaengine_open_failure_releases_dma_before_power_off() {
    let (ret, open, ev) = run_open(FaultPlan { fail_pcm_open: true, ..Default::default() });
    assert_eq!(ret, EIO.to_errno());
    assert_eq!(open, 0);
    assert_eq!(
        ev,
        vec![
            Event::Power(POWER_STATE_IDLE, 0),
            Event::DmaRequest,
            Event::SetManagedBuffer,
            Event::RefineHwparams,
            Event::PcmOpen,
            Event::DmaRelease,
            Event::Power(POWER_STATE_OFF, 0),
        ]
    );
}

#[test]
fn power_on_failure_closes_pcm_before_power_off() {
    let (ret, open, ev) = run_open(FaultPlan { fail_power_on: true, ..Default::default() });
    assert_eq!(ret, EIO.to_errno());
    assert_eq!(open, 0);
    assert_eq!(
        ev,
        vec![
            Event::Power(POWER_STATE_IDLE, 0),
            Event::DmaRequest,
            Event::SetManagedBuffer,
            Event::RefineHwparams,
            Event::PcmOpen,
            Event::Power(POWER_STATE_ON, 1),
            Event::PcmCloseRelease,
            Event::Power(POWER_STATE_OFF, 0),
        ]
    );
}

#[test]
fn success_dismisses_guards_and_increments_open_streams() {
    let (ret, open, ev) = run_open(FaultPlan::default());
    assert_eq!(ret, 0);
    assert_eq!(open, 1);
    assert_eq!(
        ev,
        vec![
            Event::Power(POWER_STATE_IDLE, 0),
            Event::DmaRequest,
            Event::SetManagedBuffer,
            Event::RefineHwparams,
            Event::PcmOpen,
            Event::Power(POWER_STATE_ON, 1),
        ]
    );
}
'''


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path)
    parser.add_argument(
        '--mutation',
        choices=('drop-power-guard', 'no-dismiss', 'swap-dma-power-order'),
    )
    args = parser.parse_args()

    src = AOP_AUDIO.read_text(encoding='utf-8')
    fn_src = extract_fn(src, 'unsafe extern "C" fn aop_pcm_open(')
    fn_src = apply_mutation(fn_src, args.mutation)
    code = HARNESS.replace('__AOP_PCM_OPEN__', fn_src)

    rustc = os.environ.get('RUSTC', 'rustc')
    with tempfile.TemporaryDirectory(prefix='aop-audio-open-') as tmp:
        out_dir = args.out if args.out else Path(tmp)
        out_dir.mkdir(parents=True, exist_ok=True)
        rs_path = out_dir / 'aop_audio_open_test.rs'
        bin_path = out_dir / 'aop_audio_open_test'
        rs_path.write_text(code, encoding='utf-8')

        comp = subprocess.run(
            [rustc, '--edition=2021', '--test', str(rs_path), '-o', str(bin_path)],
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
        )
        if comp.returncode != 0:
            sys.stdout.write(comp.stdout)
            return comp.returncode

        run = subprocess.run(
            [str(bin_path), '--test-threads=1'],
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
        )
        sys.stdout.write(run.stdout)
        return run.returncode


if __name__ == '__main__':
    raise SystemExit(main())
