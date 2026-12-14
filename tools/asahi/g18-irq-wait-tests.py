#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Compile and execute G18 RTKit interrupt-driven job wait host tests."""

import argparse
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]


def extract_block(text: str, marker: str) -> str:
    start = text.index(marker)
    idx = text.index("{", start) + 1
    depth = 1
    while depth:
        depth += (text[idx] == "{") - (text[idx] == "}")
        idx += 1
    return text[start:idx]


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument(
        "--mutation",
        choices=(
            "drop-early-events-wake",
            "drop-crash-wake",
            "drop-wait-event",
            "snapshot-after-poll",
            "drop-post-event-fine-fallback",
            "drop-acquire-barrier",
        ),
    )
    args = ap.parse_args()

    boot_text = (ROOT / "drivers/gpu/drm/asahi/g18/boot/mod.rs").read_text()
    rec_text = (ROOT / "drivers/gpu/drm/asahi/g18/boot/recovery.rs").read_text()
    c_text = (ROOT / "drivers/gpu/drm/asahi/g18/sync_input.c").read_text()

    if args.mutation == "drop-early-events-wake":
        block = extract_block(boot_text, "fn recv_message_early(")
        mutated_block = block.replace("data.drain_stats_ring();\n            data.events.wake();",
                                      "data.drain_stats_ring();", 1)
        assert mutated_block != block
        boot_text = boot_text.replace(block, mutated_block, 1)
    elif args.mutation == "drop-crash-wake":
        block = extract_block(boot_text, "fn crashed(\n        data:")
        mutated_block = block.replace("data.stats.note_crash();\n        data.events.wake();",
                                      "data.stats.note_crash();", 1)
        assert mutated_block != block
        boot_text = boot_text.replace(block, mutated_block, 1)
    elif args.mutation == "drop-wait-event":
        block = extract_block(rec_text, "pub(super) fn wait_job_with_timeout<F>(")
        mutated_block = block.replace(
            "self.events.wait_us(seen, wait_us);",
            "fsleep(Delta::from_micros(poll_interval_us(us)));",
            1,
        )
        assert mutated_block != block
        rec_text = rec_text.replace(block, mutated_block, 1)
    elif args.mutation == "snapshot-after-poll":
        block = extract_block(rec_text, "pub(super) fn wait_job_with_timeout<F>(")
        mutated_block = block.replace(
            "        loop {\n            let seen = self.events.seq();\n            if seen != last_event_seq {",
            "        loop {\n            if let Some(serviced) = self.poll_faults(label)? {\n            let seen = self.events.seq();",
            1,
        )
        assert mutated_block != block
        rec_text = rec_text.replace(block, mutated_block, 1)
    elif args.mutation == "drop-post-event-fine-fallback":
        block = extract_block(rec_text, "pub(super) const fn event_wait_fallback_us(")
        mutated_block = block.replace("return 15;", "return 200;", 1)
        assert mutated_block != block
        rec_text = rec_text.replace(block, mutated_block, 1)
    elif args.mutation == "drop-acquire-barrier":
        mutated = c_text.replace("smp_load_acquire(seq) != seen", "*seq != seen", 1)
        assert mutated != c_text
        c_text = mutated

    early_block = extract_block(boot_text, "fn recv_message_early(")
    recv_block = extract_block(boot_text, "fn recv_message(")
    crashed_block = extract_block(boot_text, "fn crashed(\n        data:")
    wait_block = extract_block(rec_text, "pub(super) fn wait_job_with_timeout<F>(")
    fallback_fn = extract_block(rec_text, "pub(super) const fn event_wait_fallback_us(").replace("pub(super) ", "")

    has_early_events_wake = (
        "message == MSG_EVENTS" in early_block
        and "data.drain_stats_ring();\n            data.events.wake();" in early_block
    )
    has_recv_wake = "data.events.wake();" in recv_block
    has_crash_wake = "data.stats.note_crash();\n        data.events.wake();" in crashed_block
    has_wait_event = "self.events.wait_us(seen, wait_us);" in wait_block
    seen_before_poll = (
        wait_block.find("let seen = self.events.seq();") != -1
        and wait_block.find("self.poll_faults(label)?") != -1
        and wait_block.find("let seen = self.events.seq();")
        < wait_block.find("self.poll_faults(label)?")
    )
    has_acqrel_wake = "self.seq.fetch_add(1, Ordering::AcqRel);" in boot_text
    has_c_hrtimeout = (
        "wait_event_hrtimeout(*wq, smp_load_acquire(seq) != seen" in c_text
        and "wake_up_all(wq);" in c_text
    )

    rust_src = f"""
{fallback_fn}

fn main() {{
    assert!({str(has_early_events_wake).lower()}, "recv_message_early(MSG_EVENTS) must wake G18EventWait");
    assert!({str(has_recv_wake).lower()}, "recv_message must wake G18EventWait");
    assert!({str(has_crash_wake).lower()}, "crashed callback must wake G18EventWait");
    assert!({str(has_wait_event).lower()}, "wait_job must sleep on G18EventWait::wait_us");
    assert!({str(seen_before_poll).lower()}, "wait_job must snapshot event seq before poll_faults to prevent lost wakeups");
    assert!({str(has_acqrel_wake).lower()}, "G18EventWait::wake must publish seq with AcqRel before wake_up_all");
    assert!({str(has_c_hrtimeout).lower()}, "C helper must use wait_event_hrtimeout with smp_load_acquire and wake_up_all");

    // Pre-event fallback avoids 20 us timer churn on short jobs while keeping a 200 us ceiling.
    assert_eq!(event_wait_fallback_us(0, None), 200);
    assert_eq!(event_wait_fallback_us(1_999, None), 200);
    assert_eq!(event_wait_fallback_us(2_000, None), 200);
    assert_eq!(event_wait_fallback_us(49_999, None), 200);
    assert_eq!(event_wait_fallback_us(50_000, None), 1_000);

    // Post-event settle window (< 200 us after an RTKit event) uses 15 us so
    // inner ring/pool visibility avoids a full hrtimer slack cycle, then
    // returns to sleeping wait_event_hrtimeout (200 / 1000 us) for multi-stage jobs.
    assert_eq!(event_wait_fallback_us(0, Some(0)), 15);
    assert_eq!(event_wait_fallback_us(4_322, Some(50)), 15);
    assert_eq!(event_wait_fallback_us(4_322, Some(199)), 15);
    assert_eq!(event_wait_fallback_us(4_322, Some(200)), 200);
    assert_eq!(event_wait_fallback_us(50_000, Some(200)), 1_000);

    println!("ok: g18 RTKit interrupt-driven job wait tests passed");
}}
"""

    with tempfile.TemporaryDirectory() as td:
        src = Path(td) / "test.rs"
        exe = Path(td) / "test"
        src.write_text(rust_src)
        subprocess.run(["rustc", "--edition=2021", str(src), "-o", str(exe)], check=True)
        run = subprocess.run([str(exe)])
        return run.returncode


if __name__ == "__main__":
    sys.exit(main())
