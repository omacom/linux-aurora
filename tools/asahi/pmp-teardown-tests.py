#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Verify PMP RTKit and telemetry teardown ordering and lock-free draining.

Extracts PmpData::stop_rtkit() and PmpData::teardown() from
drivers/soc/apple/pmp.rs and runs them under rustc --test with mock
Mutex/RtKit/bindings that simulate an in-flight recv_message() acquiring
self.rtkit during apple_rtkit_free_retaining_buffers(), proving:
  - RtKit drops outside self.rtkit (no deadlock),
  - RETIRED is published before releasing the mailbox RX cookie,
  - live firmware DMA buffers are retained across teardown,
  - C power/sleep bridge unregister runs before stop_rtkit(),
  - telemetry teardown runs before PmpData drops MMIO mappings,
  - repeated teardown (unbind followed by Drop) is idempotent.
Also checks probe()/unbind()/Drop wiring and partial-failure cleanup in
drivers/soc/apple/pmp-telemetry.c.
"""
import argparse
import os
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
PMP_RS = ROOT / 'drivers/soc/apple/pmp.rs'
TELEMETRY_C = ROOT / 'drivers/soc/apple/pmp-telemetry.c'
REPORT_C = ROOT / 'drivers/pmdomain/apple/pmp-report.c'
REPORT_KCONFIG = ROOT / 'drivers/pmdomain/apple/Kconfig'


def extract_block(source: str, signature: str) -> str:
    start = source.index(signature)
    brace = source.index('{', start)
    depth, end = 1, brace + 1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[start:end]


HARNESS = r'''
#![allow(dead_code, unused_imports, unused_variables)]
use std::cell::{Cell, RefCell};
use std::ffi::c_void;
use std::mem;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};

type Error = i32;
const ENODEV: Error = 19;

static RETIRED: AtomicBool = AtomicBool::new(false);
static DROPPED_DMA: AtomicUsize = AtomicUsize::new(0);
static RETAINED_RTK: AtomicBool = AtomicBool::new(false);
static RTK_DROPPED: AtomicBool = AtomicBool::new(false);

thread_local! {
    static EVENTS: RefCell<Vec<&'static str>> = const { RefCell::new(Vec::new()) };
}

fn push_event(ev: &'static str) {
    EVENTS.with(|e| e.borrow_mut().push(ev));
}

fn take_events() -> Vec<&'static str> {
    EVENTS.with(|e| mem::take(&mut *e.borrow_mut()))
}

mod bindings {
    use std::ffi::c_void;
    use std::sync::atomic::Ordering;
    use super::{push_event, RETIRED};

    pub unsafe fn apple_pmp_unregister(_data: *const c_void) {
        push_event("apple_pmp_unregister");
    }

    pub unsafe fn apple_pmp_report_mark_retired() {
        RETIRED.store(true, Ordering::Release);
        push_event("apple_pmp_report_mark_retired");
    }

    pub unsafe fn apple_pmp_telemetry_unregister(_dev: *mut c_void) {
        push_event("apple_pmp_telemetry_unregister");
    }
}

struct MockDev;
impl MockDev {
    fn as_raw(&self) -> *mut c_void {
        core::ptr::null_mut()
    }
}

struct MockMutex<T> {
    locked: Cell<bool>,
    inner: RefCell<T>,
}
struct MockGuard<'a, T>(&'a MockMutex<T>, std::cell::RefMut<'a, T>);
impl<T> std::ops::Deref for MockGuard<'_, T> {
    type Target = T;
    fn deref(&self) -> &T { &self.1 }
}
impl<T> std::ops::DerefMut for MockGuard<'_, T> {
    fn deref_mut(&mut self) -> &mut T { &mut self.1 }
}
impl<T> Drop for MockGuard<'_, T> {
    fn drop(&mut self) {
        self.0.locked.set(false);
    }
}
impl<T> MockMutex<T> {
    fn new(v: T) -> Self {
        Self { locked: Cell::new(false), inner: RefCell::new(v) }
    }
    fn lock(&self) -> MockGuard<'_, T> {
        assert!(!self.locked.get(), "deadlock: lock re-entered while held");
        self.locked.set(true);
        MockGuard(self, self.inner.borrow_mut())
    }
    fn is_locked(&self) -> bool {
        self.locked.get()
    }
}

struct TrackedDma;
impl Drop for TrackedDma {
    fn drop(&mut self) {
        DROPPED_DMA.fetch_add(1, Ordering::SeqCst);
    }
}

struct MockRtKit<'a> {
    parent_lock: &'a MockMutex<Option<MockRtKit<'a>>>,
    retain: bool,
}
impl MockRtKit<'_> {
    fn retain_shared_buffers_on_drop(&mut self) {
        self.retain = true;
    }
}
impl Drop for MockRtKit<'_> {
    fn drop(&mut self) {
        // Simulate apple_rtkit_free_retaining_buffers() draining an in-flight
        // recv_message() callback that locks self.rtkit to send its reply.
        assert!(
            !self.parent_lock.is_locked(),
            "deadlock: RtKit dropped while self.rtkit mutex is still held"
        );
        assert!(
            RETIRED.load(Ordering::Acquire),
            "RETIRED must be set before releasing the mailbox RX cookie"
        );
        let _g = self.parent_lock.lock();
        RETAINED_RTK.store(self.retain, Ordering::SeqCst);
        RTK_DROPPED.store(true, Ordering::SeqCst);
        push_event("rtkit_drop");
    }
}

struct PmpState {
    iova_table: Option<TrackedDma>,
    allocs: Vec<TrackedDma>,
}

struct PmpData<'a> {
    dev: MockDev,
    rtkit: MockMutex<Option<MockRtKit<'a>>>,
    state: MockMutex<PmpState>,
}

impl<'a> PmpData<'a> {
    fn fail_display(&self, _err: Error) {
        push_event("fail_display");
    }

    __STOP_RTKIT__

    __TEARDOWN__
}

#[test]
fn teardown_orders_unregister_stop_and_telemetry_and_retains_dma() {
    RETIRED.store(false, Ordering::SeqCst);
    DROPPED_DMA.store(0, Ordering::SeqCst);
    RETAINED_RTK.store(false, Ordering::SeqCst);
    RTK_DROPPED.store(false, Ordering::SeqCst);
    let _ = take_events();

    let data = Box::pin(PmpData {
        dev: MockDev,
        rtkit: MockMutex::new(None),
        state: MockMutex::new(PmpState {
            iova_table: Some(TrackedDma),
            allocs: vec![TrackedDma, TrackedDma],
        }),
    });
    // Safety: test fixture lives until end of function.
    let data_ref: &'static PmpData<'static> = unsafe { &*(&*data as *const PmpData<'_>).cast() };
    *data_ref.rtkit.lock() = Some(MockRtKit {
        parent_lock: &data_ref.rtkit,
        retain: false,
    });

    data_ref.teardown(ENODEV);

    assert!(RTK_DROPPED.load(Ordering::SeqCst), "RtKit must be dropped");
    assert!(RETAINED_RTK.load(Ordering::SeqCst), "retain_shared_buffers_on_drop must be set");
    assert!(RETIRED.load(Ordering::Acquire), "RETIRED must remain set");
    assert_eq!(DROPPED_DMA.load(Ordering::SeqCst), 0, "live firmware DMA must be retained");
    assert!(data_ref.rtkit.lock().is_none());
    assert!(data_ref.state.lock().iova_table.is_none());
    assert!(data_ref.state.lock().allocs.is_empty());
    assert_eq!(
        take_events(),
        vec![
            "fail_display",
            "apple_pmp_unregister",
            "apple_pmp_report_mark_retired",
            "rtkit_drop",
            "apple_pmp_telemetry_unregister",
        ]
    );

    // Repeating teardown (unbind followed by Drop) must be idempotent.
    data_ref.teardown(ENODEV);
    assert_eq!(DROPPED_DMA.load(Ordering::SeqCst), 0);
    assert_eq!(
        take_events(),
        vec![
            "fail_display",
            "apple_pmp_unregister",
            "apple_pmp_telemetry_unregister",
        ]
    );
}
'''


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path)
    parser.add_argument(
        '--mutation',
        choices=(
            'drop-under-lock',
            'skip-retain-dma',
            'unregister-after-stop',
            'skip-retired-store',
            'skip-cpu-run-check',
            'cpu-run-after-bootargs',
            'skip-telemetry-unregister',
            'skip-drop-teardown',
        ),
    )
    args = parser.parse_args()

    src = PMP_RS.read_text(encoding='utf-8')
    tel_src = TELEMETRY_C.read_text(encoding='utf-8')
    rep_src = REPORT_C.read_text(encoding='utf-8')
    rep_kconfig = REPORT_KCONFIG.read_text(encoding='utf-8')
    stop_fn = extract_block(src, 'fn stop_rtkit(&self)')
    teardown_fn = extract_block(src, 'fn teardown(&self, err: Error)')
    drop_impl = extract_block(src, 'impl Drop for PmpDriver')
    unbind_fn = extract_block(src, "fn unbind<'bound>(")
    probe_fn = extract_block(src, "fn probe<'bound>(")

    if args.mutation == 'drop-under-lock':
        old = 'let rtk = self.rtkit.lock().take();\n        if let Some(mut rtk) = rtk {'
        if old not in stop_fn:
            raise RuntimeError('mutation site missing: drop-under-lock')
        stop_fn = stop_fn.replace(
            old,
            'if let Some(mut rtk) = self.rtkit.lock().take() {',
            1,
        )
    elif args.mutation == 'skip-retain-dma':
        old = 'rtk.retain_shared_buffers_on_drop();'
        if old not in stop_fn:
            raise RuntimeError('mutation site missing: skip-retain-dma')
        stop_fn = stop_fn.replace(old, '', 1)
    elif args.mutation == 'unregister-after-stop':
        old_u = 'unsafe { bindings::apple_pmp_unregister(core::ptr::from_ref(self).cast()) };'
        old_s = 'self.stop_rtkit();'
        if old_u not in teardown_fn or old_s not in teardown_fn:
            raise RuntimeError('mutation site missing: unregister-after-stop')
        teardown_fn = teardown_fn.replace(old_u, 'PLACEHOLDER_UNREG', 1)
        teardown_fn = teardown_fn.replace(old_s, old_u, 1)
        teardown_fn = teardown_fn.replace('PLACEHOLDER_UNREG', old_s, 1)
    elif args.mutation == 'skip-retired-store':
        old = 'unsafe { bindings::apple_pmp_report_mark_retired() };'
        if old not in stop_fn:
            raise RuntimeError('mutation site missing: skip-retired-store')
        stop_fn = stop_fn.replace(old, '', 1)
    elif args.mutation == 'skip-cpu-run-check':
        old = 'if asc_mmio.relaxed().read(ASC_CPU_CONTROL).cpu_run() != 0 {'
        if old not in probe_fn:
            raise RuntimeError('mutation site missing: skip-cpu-run-check')
        probe_fn = probe_fn.replace(old, 'if false {', 1)
    elif args.mutation == 'cpu-run-after-bootargs':
        old_c = (
            '        if asc_mmio.relaxed().read(ASC_CPU_CONTROL).cpu_run() != 0 {\n'
            '            dev_err!(dev, "PMP CPU is already running; reboot to reprobe\\n");\n'
            '            return Err(ENODEV);\n'
            '        }'
        )
        old_p = '        data.patch_bootargs(&pmp_mmio, &patches, cfg.check_bootargs_uuid)?;'
        if old_c not in probe_fn or old_p not in probe_fn:
            raise RuntimeError('mutation site missing: cpu-run-after-bootargs')
        probe_fn = probe_fn.replace(old_c, '', 1)
        probe_fn = probe_fn.replace(old_p, old_p + '\n' + old_c, 1)
    elif args.mutation == 'skip-telemetry-unregister':
        old = 'unsafe { bindings::apple_pmp_telemetry_unregister(self.dev.as_raw()) };'
        if old not in teardown_fn:
            raise RuntimeError('mutation site missing: skip-telemetry-unregister')
        teardown_fn = teardown_fn.replace(old, '', 1)
    elif args.mutation == 'skip-drop-teardown':
        old = 'self.0.teardown(ENODEV);'
        if old not in drop_impl:
            raise RuntimeError('mutation site missing: skip-drop-teardown')
        drop_impl = drop_impl.replace(old, '', 1)

    if 'static RETIRED' in src:
        print('FAIL line 0: retirement state must not live in modular pmp.rs')
        return 1
    if 'config APPLE_PMP_REPORT\n\tbool ' not in rep_kconfig:
        print('FAIL line 0b: APPLE_PMP_REPORT must remain built-in bool')
        return 1
    for required in (
        'void apple_pmp_report_mark_retired(void)',
        'atomic_set_release(&apple_pmp_retired, 1);',
        'EXPORT_SYMBOL_GPL(apple_pmp_report_mark_retired);',
        'bool apple_pmp_report_is_retired(void)',
        'atomic_read_acquire(&apple_pmp_retired)',
        'EXPORT_SYMBOL_GPL(apple_pmp_report_is_retired);',
    ):
        if required not in rep_src:
            print(f'FAIL line 0c: pmp-report.c missing {required}')
            return 1
    if 'data.teardown(err);' not in probe_fn:
        print('FAIL line 1: probe() error path must call data.teardown(err)')
        return 1
    if 'this.0.teardown(ENODEV);' not in unbind_fn:
        print('FAIL line 2: unbind() must call this.0.teardown(ENODEV)')
        return 1
    if 'self.0.teardown(ENODEV);' not in drop_impl:
        print('FAIL line 3: Drop for PmpDriver must call self.0.teardown(ENODEV)')
        return 1
    r_pos = probe_fn.find('bindings::apple_pmp_report_is_retired()')
    d_pos = probe_fn.find('PmpData::new(')
    if r_pos < 0 or d_pos < 0 or r_pos >= d_pos:
        print('FAIL line 4: probe() must check built-in retirement before initializing PmpData')
        return 1
    c_pos = probe_fn.find('asc_mmio.relaxed().read(ASC_CPU_CONTROL).cpu_run() != 0')
    b_pos = probe_fn.find('data.patch_bootargs(')
    if c_pos < 0 or b_pos < 0 or c_pos >= b_pos:
        print('FAIL line 4b: probe() must check ASC_CPU_CONTROL.cpu_run before patch_bootargs()')
        return 1
    tel_fn = extract_block(tel_src, 'static void apple_pmp_telemetry_teardown(')
    for required in (
        'platform_device_unregister(',
        'hwmon_device_unregister(',
        'cancel_delayed_work_sync(',
        'list_del_rcu(',
        'synchronize_rcu(',
    ):
        if required not in tel_fn:
            print(f'FAIL line 5: apple_pmp_telemetry_teardown missing {required}')
            return 1
    reg_fn = extract_block(tel_src, 'int apple_pmp_telemetry_register(')
    if 'goto err_teardown;' not in reg_fn:
        print('FAIL line 6: apple_pmp_telemetry_register must unwind partial failures')
        return 1

    code = HARNESS.replace('__STOP_RTKIT__', stop_fn).replace('__TEARDOWN__', teardown_fn)
    rustc = os.environ.get('RUSTC', 'rustc')
    with tempfile.TemporaryDirectory(prefix='pmp-teardown-') as tmp:
        out_dir = args.out if args.out else Path(tmp)
        out_dir.mkdir(parents=True, exist_ok=True)
        rs_path = out_dir / 'pmp_teardown_test.rs'
        bin_path = out_dir / 'pmp_teardown_test'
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
