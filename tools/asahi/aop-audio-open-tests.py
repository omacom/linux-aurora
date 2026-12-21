#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Run the array PCM open, prepare and trigger callbacks against host mocks.

Extracts aop_pcm_open() verbatim from sound/soc/apple/aop_audio.rs and builds
it with rustc --test to verify that every error path after POWER_STATE_IDLE
releases any acquired DMA channel first and restores POWER_STATE_OFF ('idle'),
while the success path dismisses both guards and increments open_streams.
The display indicator is requested before any firmware power request (a refusal
opens the PCM with only the DMA path powered, never the microphones) and
released only after the firmware confirmed 'idle'.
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
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering::{Acquire, Relaxed, Release}};

const POWER_STATE_OFF: u32 = 0x69646c65;
const POWER_STATE_IDLE: u32 = 0x70773120;
const POWER_STATE_ON: u32 = 0x70777264;
// The HQAI layout constants the PCM hardware initialiser uses, copied from aop_audio.rs.
__HQAI_CONSTS__

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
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
const EPERM: Error = Error(-1);
const EBUSY: Error = Error(-16);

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
    IndicatorOn,
    IndicatorOff,
    Trigger(u32),
    SyncStop,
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
    refuse_indicator: bool,
    fail_off: bool,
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

struct PowerLock;
impl PowerLock {
    fn lock(&self) {}
}

struct SndSocAopData {
    dev: (),
    open_streams: AtomicU32,
    power: PowerLock,
    indicator_held: AtomicBool,
    regate: AtomicBool,
    stop_unconfirmed: AtomicBool,
    deferred: AtomicBool,
    dma_paused: AtomicBool,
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
            if pstate == POWER_STATE_OFF && p.fail_off {
                return Err(EIO);
            }
            Ok(())
        })
    }
    fn indicator_on(&self) -> Result<(), Error> {
        if self.indicator_held.load(Acquire) {
            return Ok(());
        }
        push_event(Event::IndicatorOn);
        if PLAN.with(|p| p.borrow().refuse_indicator) {
            return Err(EPERM);
        }
        self.indicator_held.store(true, Release);
        Ok(())
    }
    fn indicator_off(&self) {
        if !self.indicator_held.load(Acquire) {
            return;
        }
        push_event(Event::IndicatorOff);
        self.indicator_held.store(false, Release);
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
    pub const SNDRV_PCM_INFO_PAUSE: u32 = 0x80000;
    pub const SNDRV_PCM_TRIGGER_STOP: u32 = 0;
    pub const SNDRV_PCM_TRIGGER_START: u32 = 1;
    pub const SNDRV_PCM_TRIGGER_PAUSE_PUSH: u32 = 2;
    pub const SNDRV_PCM_TRIGGER_PAUSE_RELEASE: u32 = 3;
    pub const SNDRV_PCM_TRIGGER_SUSPEND: u32 = 4;
    pub const SNDRV_PCM_TRIGGER_RESUME: u32 = 5;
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
        pub info: u32,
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
    pub unsafe fn snd_dmaengine_pcm_trigger(_substream: *mut snd_pcm_substream, cmd: i32) -> i32 {
        push_event(Event::Trigger(cmd as u32));
        0
    }
    pub unsafe fn snd_dmaengine_pcm_sync_stop(_substream: *mut snd_pcm_substream) -> i32 {
        push_event(Event::SyncStop);
        0
    }
}

__AOP_PCM_OPEN__

fn run_open(plan: FaultPlan) -> (i32, u32, Vec<Event>) {
    run_open_held(plan).0
}

fn run_open_held(plan: FaultPlan) -> ((i32, u32, Vec<Event>), bool) {
    with_pcm(plan, |stream, data| {
        let ret = unsafe { aop_pcm_open(stream) };
        ((ret, data.open_streams.load(Relaxed), take_events()), data.indicator_held.load(Relaxed))
    })
}

fn with_pcm<T>(plan: FaultPlan, run: impl FnOnce(&mut bindings::snd_pcm_substream, &SndSocAopData) -> T) -> T {
    take_events();
    PLAN.with(|p| *p.borrow_mut() = plan);
    let data = SndSocAopData {
        dev: (),
        open_streams: AtomicU32::new(0),
        power: PowerLock,
        indicator_held: AtomicBool::new(false),
        regate: AtomicBool::new(false),
        stop_unconfirmed: AtomicBool::new(false),
        deferred: AtomicBool::new(false),
        dma_paused: AtomicBool::new(false),
    };
    let mut runtime = bindings::snd_pcm_runtime {
        hw: bindings::snd_pcm_hardware::default(),
        info: bindings::SNDRV_PCM_INFO_PAUSE,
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
    run(&mut substream, &data)
}

fn trigger(stream: &mut bindings::snd_pcm_substream, cmd: u32) {
    assert_eq!(unsafe { aop_pcm_trigger(stream, cmd as i32) }, 0);
}

#[test]
fn prepare_after_suspend_retires_the_paused_transfer_before_start() {
    use bindings::*;
    for pause in [SNDRV_PCM_TRIGGER_SUSPEND, SNDRV_PCM_TRIGGER_PAUSE_PUSH] {
        with_pcm(FaultPlan::default(), |stream, _| {
            assert_eq!(unsafe { aop_pcm_open(stream) }, 0);
            trigger(stream, SNDRV_PCM_TRIGGER_START);
            // A stream already paused at suspend receives no extra trigger.
            trigger(stream, pause);
            take_events();
            // ALSA skips STOP when going from SUSPENDED to SETUP.
            assert_eq!(unsafe { aop_pcm_prepare(stream) }, 0);
            assert_eq!(unsafe { aop_pcm_prepare(stream) }, 0);
            trigger(stream, SNDRV_PCM_TRIGGER_START);
            assert_eq!(take_events(), vec![
                Event::Trigger(SNDRV_PCM_TRIGGER_STOP), Event::SyncStop,
                Event::Trigger(SNDRV_PCM_TRIGGER_START),
            ]);
        });
    }
}

#[test]
fn resume_reuses_the_transfer_and_normal_stop_needs_no_extra_stop() {
    use bindings::*;
    for (pause, resume) in [(SNDRV_PCM_TRIGGER_SUSPEND, SNDRV_PCM_TRIGGER_RESUME),
                            (SNDRV_PCM_TRIGGER_PAUSE_PUSH, SNDRV_PCM_TRIGGER_PAUSE_RELEASE)] {
        with_pcm(FaultPlan::default(), |stream, _| {
            assert_eq!(unsafe { aop_pcm_open(stream) }, 0);
            take_events();
            assert_eq!(unsafe { aop_pcm_prepare(stream) }, 0);
            trigger(stream, SNDRV_PCM_TRIGGER_START);
            trigger(stream, pause);
            trigger(stream, resume);
            trigger(stream, SNDRV_PCM_TRIGGER_STOP);
            assert_eq!(unsafe { aop_pcm_prepare(stream) }, 0);
            assert_eq!(take_events(), vec![
                Event::Trigger(SNDRV_PCM_TRIGGER_START), Event::Trigger(pause),
                Event::Trigger(resume), Event::Trigger(SNDRV_PCM_TRIGGER_STOP),
            ]);
        });
    }
}

#[test]
fn suspend_without_pause_already_terminated_the_transfer() {
    use bindings::*;
    with_pcm(FaultPlan::default(), |stream, _| {
        assert_eq!(unsafe { aop_pcm_open(stream) }, 0);
        unsafe { (*stream.runtime).info = 0 };
        trigger(stream, SNDRV_PCM_TRIGGER_START);
        trigger(stream, SNDRV_PCM_TRIGGER_SUSPEND);
        take_events();
        assert_eq!(unsafe { aop_pcm_prepare(stream) }, 0);
        assert!(take_events().is_empty());
    });
}

#[test]
fn refused_capture_has_no_dma_to_retire() {
    use bindings::*;
    with_pcm(FaultPlan { refuse_indicator: true, ..Default::default() }, |stream, _| {
        assert_eq!(unsafe { aop_pcm_open(stream) }, 0);
        take_events();
        assert_eq!(unsafe { aop_pcm_prepare(stream) }, 0);
        assert_eq!(unsafe { aop_pcm_trigger(stream, SNDRV_PCM_TRIGGER_START as i32) }, EPERM.to_errno());
        trigger(stream, SNDRV_PCM_TRIGGER_STOP);
        assert_eq!(take_events(), vec![Event::IndicatorOn]);
    });
}

#[test]
fn idle_power_failure_returns_without_off() {
    let (ret, open, ev) = run_open(FaultPlan { fail_idle: true, ..Default::default() });
    assert_eq!(ret, EIO.to_errno());
    assert_eq!(open, 0);
    assert_eq!(
        ev,
        vec![Event::IndicatorOn, Event::Power(POWER_STATE_IDLE, 0), Event::IndicatorOff]
    );
}

#[test]
fn refused_indicator_opens_without_powering_the_microphones() {
    // The PCM still opens (so a client probing it with the panel off keeps
    // the device). The array gets only 'pw1 ', which its DMA path needs, never
    // 'pwrd': trigger START refuses it until prepare gets the indicator.
    let ((ret, open, ev), held) =
        run_open_held(FaultPlan { refuse_indicator: true, ..Default::default() });
    assert_eq!(ret, 0);
    assert_eq!(open, 1);
    assert!(!held);
    assert_eq!(
        ev,
        vec![
            Event::IndicatorOn,
            Event::Power(POWER_STATE_IDLE, 0),
            Event::DmaRequest,
            Event::SetManagedBuffer,
            Event::RefineHwparams,
            Event::PcmOpen,
        ]
    );
    assert!(!ev.iter().any(|e| matches!(e, Event::Power(POWER_STATE_ON, _))));
}

#[test]
fn refused_indicator_with_dma_failure_unwinds_pw1() {
    let ((ret, open, ev), held) =
        run_open_held(FaultPlan { refuse_indicator: true, fail_dma_req: true, ..Default::default() });
    assert_eq!(ret, ENODEV.to_errno());
    assert_eq!(open, 0);
    assert!(!held);
    assert_eq!(
        ev,
        vec![
            Event::IndicatorOn,
            Event::Power(POWER_STATE_IDLE, 0),
            Event::DmaRequest,
            Event::Power(POWER_STATE_OFF, 0),
        ]
    );
}

#[test]
fn unconfirmed_idle_keeps_the_indicator() {
    let ((ret, open, ev), held) =
        run_open_held(FaultPlan { fail_dma_req: true, fail_off: true, ..Default::default() });
    assert_eq!(ret, ENODEV.to_errno());
    assert_eq!(open, 0);
    assert!(held);
    assert_eq!(
        ev,
        vec![
            Event::IndicatorOn,
            Event::Power(POWER_STATE_IDLE, 0),
            Event::DmaRequest,
            Event::Power(POWER_STATE_OFF, 0),
        ]
    );
}

#[test]
fn dma_request_failure_restores_idle_power() {
    let (ret, open, ev) = run_open(FaultPlan { fail_dma_req: true, ..Default::default() });
    assert_eq!(ret, ENODEV.to_errno());
    assert_eq!(open, 0);
    assert_eq!(
        ev,
        vec![
            Event::IndicatorOn,
            Event::Power(POWER_STATE_IDLE, 0),
            Event::DmaRequest,
            Event::Power(POWER_STATE_OFF, 0),
            Event::IndicatorOff,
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
            Event::IndicatorOn,
            Event::Power(POWER_STATE_IDLE, 0),
            Event::DmaRequest,
            Event::SetManagedBuffer,
            Event::DmaRelease,
            Event::Power(POWER_STATE_OFF, 0),
            Event::IndicatorOff,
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
            Event::IndicatorOn,
            Event::Power(POWER_STATE_IDLE, 0),
            Event::DmaRequest,
            Event::SetManagedBuffer,
            Event::RefineHwparams,
            Event::DmaRelease,
            Event::Power(POWER_STATE_OFF, 0),
            Event::IndicatorOff,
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
            Event::IndicatorOn,
            Event::Power(POWER_STATE_IDLE, 0),
            Event::DmaRequest,
            Event::SetManagedBuffer,
            Event::RefineHwparams,
            Event::DmaRelease,
            Event::Power(POWER_STATE_OFF, 0),
            Event::IndicatorOff,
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
            Event::IndicatorOn,
            Event::Power(POWER_STATE_IDLE, 0),
            Event::DmaRequest,
            Event::SetManagedBuffer,
            Event::RefineHwparams,
            Event::PcmOpen,
            Event::DmaRelease,
            Event::Power(POWER_STATE_OFF, 0),
            Event::IndicatorOff,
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
            Event::IndicatorOn,
            Event::Power(POWER_STATE_IDLE, 0),
            Event::DmaRequest,
            Event::SetManagedBuffer,
            Event::RefineHwparams,
            Event::PcmOpen,
            Event::Power(POWER_STATE_ON, 1),
            Event::PcmCloseRelease,
            Event::Power(POWER_STATE_OFF, 0),
            Event::IndicatorOff,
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
            Event::IndicatorOn,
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


def hqai_consts(src: str) -> str:
    """The HQAI_* constants aop_pcm_open()'s hardware initialiser uses, as aop_audio.rs defines them."""
    out = []
    for name in ('HQAI_CHANNELS', 'HQAI_RATE'):
        m = re.search(rf'^const {name}: u32 = [0-9_]+;$', src, re.M)
        if not m:
            raise RuntimeError(f'{name} not found in {AOP_AUDIO}')
        out.append(m.group(0))
    return '\n'.join(out)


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
    for name in ('aop_pcm_discard_pause', 'aop_pcm_prepare', 'aop_pcm_trigger'):
        fn_src += '\n' + extract_fn(src, f'unsafe extern "C" fn {name}(')
    code = HARNESS.replace('__AOP_PCM_OPEN__', fn_src).replace('__HQAI_CONSTS__', hqai_consts(src))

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
