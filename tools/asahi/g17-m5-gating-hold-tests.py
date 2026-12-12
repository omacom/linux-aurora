#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Host contract tests for persistent M5 core gating hold lifecycle."""

import argparse
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
G17 = ROOT / "drivers/gpu/drm/asahi/g17"
REGS = ROOT / "drivers/gpu/drm/asahi/regs.rs"


def check(mutation: str | None) -> None:
    compute_rs = (G17 / "queue/compute.rs").read_text()
    runtime_rs = (G17 / "runtime.rs").read_text()
    port_rs = (G17 / "port.rs").read_text()
    sleep_rs = (G17 / "sleep.rs").read_text()
    mod_rs = (G17 / "mod.rs").read_text()
    regs_rs = REGS.read_text()

    if mutation == "configure-uses-persistent-hold":
        compute_rs = compute_rs.replace("host.configure_m5(&submission)", "host.submit_m5(&submission)", 1)
    elif mutation == "transient-sets-held-flag":
        port_rs = port_rs.replace(
            "regs.submit_m5_work_with_gating(submission)",
            "self.m5_gating_held.store(true, Ordering::Release); regs.submit_m5_work(submission)",
            1,
        )
    elif mutation == "skip-sleep-entry-release":
        sleep_rs = sleep_rs.replace("firmware.port.release_m5_gating()?;", "", 1)
    elif mutation == "skip-sleep-drain-release":
        sleep_rs = sleep_rs.replace(
            "if let Some(firmware) = (*self.state.lock()).as_deref_mut() {\n                    let _ = firmware.port.release_m5_gating();\n                }",
            "",
            1,
        )
    elif mutation == "skip-wake-cache-clear":
        sleep_rs = sleep_rs.replace("self.port.clear_m5_gating_cached();", "", 1)
    elif mutation == "skip-idle-release":
        mod_rs = mod_rs.replace("self.port.release_m5_gating()?;", "", 1)

    # 1. Cold compute configure-only must use configure_m5 -> transient balanced gating
    cfg_idx = compute_rs.index("HardwareSubmission::configure_compute(")
    cfg_window = compute_rs[cfg_idx : cfg_idx + 260]
    assert "host.configure_m5(&submission)" in cfg_window, "configure_compute must call host.configure_m5"
    assert "fn configure_m5(" in runtime_rs and "submit_m5_work_transient_locked" in runtime_rs
    assert "fn submit_m5_work_with_gating(" in regs_rs

    trans_idx = port_rs.index("fn submit_m5_work_transient_locked(")
    trans_body = port_rs[trans_idx : trans_idx + 520]
    assert "regs.submit_m5_work_with_gating(submission)" in trans_body, "transient path must use balanced gating"
    assert "m5_gating_held.store(true" not in trans_body, "transient path must not set persistent hold"

    # 2. Sleep entry must release hold after preparation drain and before sleep_leave_for_commit
    down_idx = sleep_rs.index("fn sleep_down(")
    down_body = sleep_rs[down_idx : down_idx + 2200]
    drain_pos = down_body.index("wait_drained_until(deadline)")
    wq_pos = down_body.index("self.wait_quiet(deadline)")
    commit_pos = down_body.index("self.sleep_leave_for_commit(firmware)")
    assert "firmware.port.release_m5_gating()" in down_body[drain_pos:wq_pos], (
        "sleep_down must release M5 gating hold once preparations drain"
    )
    assert "firmware.port.release_m5_gating()?;" in down_body[wq_pos:commit_pos], (
        "sleep_down must release M5 gating hold before sleep_leave_for_commit"
    )
    assert "self.port.clear_m5_gating_cached();" in sleep_rs, "wake must clear cached M5 gating hold"

    # 3. Idle, recovery, and shutdown must release the hold
    assert "self.port.release_m5_gating()?;" in mod_rs, "idle_check must release M5 gating hold"
    assert "firmware.port.release_m5_gating()" in mod_rs, "shutdown must release M5 gating hold"
    assert "release_m5_gating_synced()" in port_rs, "reset_m5_history / release_m5_gating must release hardware hold"


def main() -> None:
    import sys
    ap = argparse.ArgumentParser()
    ap.add_argument("--mutation", default=None)
    args = ap.parse_args()
    try:
        check(args.mutation)
    except AssertionError as exc:
        print(f"Assertion failed: {exc}", file=sys.stderr)
        sys.exit(1)
    print("ok")


if __name__ == "__main__":
    main()
