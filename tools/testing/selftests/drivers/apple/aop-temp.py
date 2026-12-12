#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Run the production AOP temperature decoder, calibration selector, and stream state machine."""
import os
from pathlib import Path
import shlex
import subprocess
import tempfile


def block(source, marker):
    start = source.index(marker)
    brace = source.index("{", start)
    depth = 1
    end = brace + 1
    while depth:
        depth += (source[end] == "{") - (source[end] == "}")
        end += 1
    return source[start:end]


def const(source, name):
    start = source.index(f"const {name}")
    return source[start:source.index(";", start) + 1]


def main():
    root = Path(__file__).resolve().parents[5]
    temp = (root / "drivers/iio/common/aop_sensors/aop_temp.rs").read_text()
    probe_init = (
        block(temp, "fn probe_init(")
        .replace("self.stream.lock()", "self.stream.borrow_mut()")
        .replace("dev_err!", "probe_log!")
        .replace("dev_info!", "probe_log!")
    )
    parts = [
        "#[derive(Clone, Copy, Debug, PartialEq, Eq)]\nstruct Error(i32);",
        "type Result<T = ()> = std::result::Result<T, Error>;",
        "const ETIMEDOUT: Error = Error(-110);",
        "const EIO: Error = Error(-5);",
        const(temp, "REPORT_LEN"),
        const(temp, "TEMP_OFFSET"),
        const(temp, "DIRECT_IDLE_MS"),
        const(temp, "PROP_INTERVAL"),
        const(temp, "INTERVAL_US"),
        block(temp, "fn le_u32("),
        block(temp, "fn location0_packet("),
        block(temp, "fn decode_millicelsius("),
        block(temp, "#[derive(Clone, Copy, Debug, PartialEq, Eq)]\nenum SyncAction"),
        block(temp, "#[derive(Clone, Copy, Debug, PartialEq, Eq)]\nenum IdleStep"),
        block(temp, "#[derive(Clone, Copy, Debug, PartialEq, Eq)]\nenum RunState"),
        block(temp, "trait TempIo"),
        block(temp, "struct Stream<T>"),
        block(temp, "impl<T> Stream<T>"),
        r'''
use std::cell::RefCell;
use std::collections::VecDeque;

macro_rules! probe_log {
    ($dev:expr, $($args:tt)*) => {{
        let _ = (&$dev, format_args!($($args)*));
    }};
}

struct ProbeControl {
    dev: (),
    stream: RefCell<Stream<u64>>,
    interval_writes: RefCell<VecDeque<(u32, Result<u32>)>>,
}

impl ProbeControl {
    fn calibrate(&self) -> Result {
        Ok(())
    }

    fn write(&self, prop: u32, value: &[u8]) -> Result<u32> {
        let (interval, result) = self.interval_writes.borrow_mut().pop_front().unwrap();
        assert_eq!(prop, PROP_INTERVAL);
        assert_eq!(value, &interval.to_le_bytes());
        result
    }
}

#[test]
fn probe_retries_unacknowledged_idle_stop() {
    for (retry, result, state, on_demand) in [
        (Ok(0), Ok(()), RunState::Stopped, true),
        (Err(EIO), Err(ETIMEDOUT), RunState::Unknown, false),
    ] {
        let control = ProbeControl {
            dev: (),
            stream: RefCell::new(Stream::new()),
            interval_writes: RefCell::new(VecDeque::from([
                (INTERVAL_US, Ok(0)),
                (0, Err(ETIMEDOUT)),
                (0, retry),
            ])),
        };
        assert_eq!(control.probe_init(), result);
        let stream = control.stream.borrow();
        assert!(stream.calibrated);
        assert_eq!(stream.run_state, state);
        assert_eq!(stream.on_demand, on_demand);
        assert!(control.interval_writes.borrow().is_empty());
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Op {
    Calibrate,
    Start,
    Stop,
}

struct MockTempIo {
    ops: RefCell<Vec<Op>>,
    cal_results: RefCell<VecDeque<Result>>,
    start_results: RefCell<VecDeque<Result>>,
    stop_results: RefCell<VecDeque<Result>>,
}

impl MockTempIo {
    fn new() -> Self {
        Self {
            ops: RefCell::new(Vec::new()),
            cal_results: RefCell::new(VecDeque::new()),
            start_results: RefCell::new(VecDeque::new()),
            stop_results: RefCell::new(VecDeque::new()),
        }
    }

    fn take_ops(&self) -> Vec<Op> {
        std::mem::take(&mut *self.ops.borrow_mut())
    }
}

impl TempIo for MockTempIo {
    fn calibrate(&self) -> Result {
        self.ops.borrow_mut().push(Op::Calibrate);
        self.cal_results.borrow_mut().pop_front().unwrap_or(Ok(()))
    }

    fn start_reports(&self) -> Result {
        self.ops.borrow_mut().push(Op::Start);
        self.start_results.borrow_mut().pop_front().unwrap_or(Ok(()))
    }

    fn stop_reports(&self) -> Result {
        self.ops.borrow_mut().push(Op::Stop);
        self.stop_results.borrow_mut().pop_front().unwrap_or(Ok(()))
    }
}

fn report(q16_16: i32) -> Vec<u8> {
    let mut r = vec![0u8; REPORT_LEN];
    r[TEMP_OFFSET..TEMP_OFFSET + 4].copy_from_slice(&(q16_16 as u32).to_le_bytes());
    r
}

#[test]
fn decodes_signed_q16_16_celsius() {
    assert_eq!(decode_millicelsius(&report(25 << 16)), Some(25_000));
    assert_eq!(decode_millicelsius(&report((30 << 16) + 32_768)), Some(30_500));
    assert_eq!(decode_millicelsius(&report(-(5 << 16))), Some(-5_000));
    assert_eq!(decode_millicelsius(&vec![0u8; REPORT_LEN - 1]), None);
    assert_eq!(decode_millicelsius(&vec![0u8; REPORT_LEN + 1]), None);
}

#[test]
fn selects_location0_calibration_packet() {
    let mut c = vec![2, 0, 2, 1];
    c.extend_from_slice(&3u32.to_le_bytes());
    c.extend_from_slice(&2u32.to_le_bytes());
    c.extend_from_slice(&[0xaa, 0xbb]);
    c.extend_from_slice(&0u32.to_le_bytes());
    c.extend_from_slice(&3u32.to_le_bytes());
    c.extend_from_slice(&[1, 2, 3]);
    assert_eq!(location0_packet(&c), Some(&[1u8, 2, 3][..]));
    assert_eq!(location0_packet(&c[..c.len() - 1]), None);
}

#[test]
fn calibrates_once_and_idle_stops_direct_reads() {
    let mut s = Stream::<u64>::new();
    // Before on_demand is enabled, continuous mode wants reports on.
    assert_eq!(s.next_action(), SyncAction::Start { calibrate: true });

    // Probe calibrates once and enables on-demand idle-stop.
    s.calibrated = true;
    s.on_demand = true;
    assert_eq!(s.next_action(), SyncAction::None);

    // Direct read holds direct_readers while waiting, then sets direct_until.
    s.direct_readers = 1;
    assert_eq!(s.next_action(), SyncAction::Start { calibrate: false });
    s.run_state = RunState::Running;
    assert_eq!(s.next_action(), SyncAction::None);

    // Buffer enable then disable during an in-flight direct read keeps stream alive.
    s.buffer_on = true;
    s.direct_until = None;
    assert_eq!(s.next_action(), SyncAction::None);
    s.buffer_on = false;
    assert_eq!(s.next_action(), SyncAction::None);

    // Idle work firing while direct_readers > 0 rearms instead of stopping.
    s.direct_until = Some(5_000);
    assert_eq!(s.check_idle(0), IdleStep::RearmMs(DIRECT_IDLE_MS as u32));
    assert_eq!(s.next_action(), SyncAction::None);

    // Reader finishes and quiet passes the deadline -> stops stream.
    s.direct_readers = 0;
    assert_eq!(s.check_idle(3_000), IdleStep::RearmMs(3_000));
    assert_eq!(s.check_idle(0), IdleStep::Expire);
    assert_eq!(s.next_action(), SyncAction::Stop);
    s.run_state = RunState::Stopped;
    assert_eq!(s.next_action(), SyncAction::None);

    // Unacknowledged stop leaves state Unknown: re-enabling buffer reasserts Start,
    // while remaining idle reasserts Stop.
    s.run_state = RunState::Unknown;
    assert_eq!(s.next_action(), SyncAction::Stop);
    s.buffer_on = true;
    assert_eq!(s.next_action(), SyncAction::Start { calibrate: false });
}

#[test]
fn buffer_and_sleep_transitions() {
    let io = MockTempIo::new();
    let mut s = Stream::<u64>::new();
    s.calibrated = true;
    s.on_demand = true;
    s.buffer_on = true;
    let mut invalidated = 0;
    assert_eq!(s.sync_with(&io, || invalidated += 1), Ok(()));
    assert_eq!(invalidated, 1);
    assert_eq!(io.take_ops(), vec![Op::Start]);
    assert_eq!(s.run_state, RunState::Running);

    // Sleep parks active buffer stream.
    let (res, retry) = s.set_parked_with(&io, true, false, 5_000, || {});
    assert_eq!((res, retry), (Ok(()), false));
    assert_eq!(io.take_ops(), vec![Op::Stop]);
    assert_eq!(s.run_state, RunState::Stopped);

    // Firmware sleep clears calibration and reconciles via Unknown; resume re-calibrates and starts buffer.
    let (res, retry) = s.set_parked_with(&io, false, true, 5_000, || invalidated += 1);
    assert_eq!((res, retry), (Ok(()), false));
    assert_eq!(invalidated, 2);
    assert_eq!(io.take_ops(), vec![Op::Calibrate, Op::Start]);
    assert!(s.calibrated);
    assert_eq!(s.run_state, RunState::Running);

    // Disabling buffer stops stream.
    s.buffer_on = false;
    assert_eq!(s.sync_with(&io, || {}), Ok(()));
    assert_eq!(io.take_ops(), vec![Op::Stop]);
    assert_eq!(s.run_state, RunState::Stopped);

    // Idle firmware-sleep wake reconciles with Stop in case an AOP reset resumed default streaming.
    let (res, retry) = s.set_parked_with(&io, true, false, 10_000, || {});
    assert_eq!((res, retry), (Ok(()), false));
    assert!(io.take_ops().is_empty());
    let (res, retry) = s.set_parked_with(&io, false, true, 10_000, || {});
    assert_eq!((res, retry), (Ok(()), false));
    assert_eq!(io.take_ops(), vec![Op::Stop]);
    assert!(!s.calibrated);
    assert_eq!(s.run_state, RunState::Stopped);

    // Continuous fallback (stop refused at probe): stays on and re-calibrates after firmware sleep.
    s.on_demand = false;
    s.calibrated = true;
    assert_eq!(s.sync_with(&io, || {}), Ok(()));
    assert_eq!(io.take_ops(), vec![Op::Start]);
    assert_eq!(s.run_state, RunState::Running);
    let (res, retry) = s.set_parked_with(&io, true, false, 15_000, || {});
    assert_eq!((res, retry), (Ok(()), false));
    assert_eq!(io.take_ops(), vec![Op::Stop]);
    let (res, retry) = s.set_parked_with(&io, false, true, 15_000, || invalidated += 1);
    assert_eq!((res, retry), (Ok(()), false));
    assert_eq!(invalidated, 3);
    assert_eq!(io.take_ops(), vec![Op::Calibrate, Op::Start]);
    assert!(s.calibrated);
    assert_eq!(s.run_state, RunState::Running);
}

#[test]
fn failed_suspend_stop_reconciles_on_wake_including_fw_sleep_and_retries() {
    let io = MockTempIo::new();
    let mut s = Stream::<u64>::new();
    s.calibrated = true;
    s.on_demand = true;
    s.direct_until = Some(5_000);
    assert_eq!(s.sync_with(&io, || {}), Ok(()));
    io.take_ops();

    // Unacknowledged suspend stop leaves RunState::Unknown, then deep-suspend wake
    // (reset_cal = true, e.g. pm_test=devices or firmware sleep) preserves Unknown and
    // reconciles by issuing Stop rather than assuming Stopped.
    io.stop_results.borrow_mut().push_back(Err(ETIMEDOUT));
    let (res, retry) = s.set_parked_with(&io, true, false, 5_000, || {});
    assert_eq!((res, retry), (Err(ETIMEDOUT), false));
    assert_eq!(s.run_state, RunState::Unknown);
    assert_eq!(s.direct_until, None);
    assert_eq!(io.take_ops(), vec![Op::Stop]);

    let (res, retry) = s.set_parked_with(&io, false, true, 10_000, || {});
    assert_eq!((res, retry), (Ok(()), false));
    assert_eq!(io.take_ops(), vec![Op::Stop]);
    assert_eq!(s.run_state, RunState::Stopped);
    assert!(!s.calibrated);

    // Next direct read recalibrates before starting reports.
    s.direct_readers = 1;
    let mut invalidated = 0;
    assert_eq!(s.sync_with(&io, || invalidated += 1), Ok(()));
    assert_eq!(invalidated, 1);
    assert_eq!(io.take_ops(), vec![Op::Calibrate, Op::Start]);
    assert!(s.calibrated);
    assert_eq!(s.run_state, RunState::Running);

    // If both suspend stop and deep-suspend wake stop fail, wake arms the 5 s idle retry
    // and the expired idle timer finishes stopping the stream.
    s.direct_readers = 0;
    s.direct_until = Some(15_000);
    io.stop_results
        .borrow_mut()
        .extend([Err(ETIMEDOUT), Err(ETIMEDOUT)]);
    let (res, retry) = s.set_parked_with(&io, true, false, 15_000, || {});
    assert_eq!((res, retry), (Err(ETIMEDOUT), false));
    assert_eq!(s.run_state, RunState::Unknown);
    assert_eq!(io.take_ops(), vec![Op::Stop]);

    let (res, retry) = s.set_parked_with(&io, false, true, 20_000, || {});
    assert_eq!((res, retry), (Err(ETIMEDOUT), true));
    assert_eq!(s.run_state, RunState::Unknown);
    assert_eq!(s.direct_until, Some(20_000));
    assert!(!s.calibrated);
    assert_eq!(io.take_ops(), vec![Op::Stop]);

    assert_eq!(s.check_idle(0), IdleStep::Expire);
    assert_eq!(s.sync_with(&io, || {}), Ok(()));
    assert_eq!(io.take_ops(), vec![Op::Stop]);
    assert_eq!(s.run_state, RunState::Stopped);

    // s2idle wake (reset_cal = false) after an unacknowledged suspend stop also
    // reconciles Stop while preserving calibration.
    s.calibrated = true;
    s.direct_until = Some(25_000);
    assert_eq!(s.sync_with(&io, || {}), Ok(()));
    io.take_ops();
    io.stop_results.borrow_mut().push_back(Err(ETIMEDOUT));
    let (res, retry) = s.set_parked_with(&io, true, false, 25_000, || {});
    assert_eq!((res, retry), (Err(ETIMEDOUT), false));
    assert_eq!(s.run_state, RunState::Unknown);
    io.take_ops();

    let (res, retry) = s.set_parked_with(&io, false, false, 30_000, || {});
    assert_eq!((res, retry), (Ok(()), false));
    assert_eq!(io.take_ops(), vec![Op::Stop]);
    assert_eq!(s.run_state, RunState::Stopped);
    assert!(s.calibrated);
}

#[test]
fn backoff_caps_failed_direct_starts() {
    let mut s = Stream::<u64>::new();
    s.failed_until = Some((5_000, Error(-5)));
    assert_eq!(s.check_backoff(1_000), Some(Error(-5)));
    assert_eq!(s.check_backoff(0), None);
    assert!(s.failed_until.is_none());
}
''',
        f"impl ProbeControl {{\n{probe_init}\n}}",
    ]
    with tempfile.TemporaryDirectory(prefix="aop-temp-") as tmp:
        source = Path(tmp) / "test.rs"
        binary = Path(tmp) / "test"
        source.write_text("\n".join(parts))
        subprocess.run(
            shlex.split(os.environ.get("RUSTC", "rustc"))
            + ["--edition=2021", "--test", "-Dwarnings", str(source), "-o", str(binary)],
            check=True,
        )
        subprocess.run([str(binary)], check=True)


if __name__ == "__main__":
    main()
