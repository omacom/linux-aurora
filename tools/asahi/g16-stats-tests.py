#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Compile and execute G16 qualified telemetry (agx_stats / gpu_freq) host tests."""

import argparse
from pathlib import Path
import re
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


def extract_chip_powered(hw_text: str, chip: str) -> str:
    m_mod = re.search(rf"pub\(crate\) mod {chip}\s*\{{(.*?)\n\}}", hw_text, re.S)
    if not m_mod:
        raise RuntimeError(f"mod {chip} missing in g16/hw.rs")
    m = re.search(r"^\s*powered:\s*([^,\n]+),\s*$", m_mod.group(1), re.M)
    if not m:
        raise RuntimeError(f"powered missing in g16/hw.rs {chip}::LAYOUT")
    return m.group(1).strip()


def mutate_chip_powered(hw_text: str, chip: str, old: str, new: str) -> str:
    m_mod = re.search(rf"(pub\(crate\) mod {chip}\s*\{{.*?\n\}})", hw_text, re.S)
    if not m_mod:
        raise RuntimeError(f"mod {chip} missing in g16/hw.rs")
    old_mod = m_mod.group(1)
    new_mod = old_mod.replace(f"powered: {old},", f"powered: {new},", 1)
    assert new_mod != old_mod
    return hw_text.replace(old_mod, new_mod, 1)


def extract_chip_protocol(hw_text: str, chip: str) -> str:
    m_mod = re.search(rf"pub\(crate\) mod {chip}\s*\{{(.*?)\n\}}", hw_text, re.S)
    if not m_mod:
        raise RuntimeError(f"mod {chip} missing in g16/hw.rs")
    m = re.search(r"^\s*telemetry_protocol:\s*([^,\n]+),\s*$", m_mod.group(1), re.M)
    if not m:
        raise RuntimeError(f"telemetry_protocol missing in g16/hw.rs {chip}::CONFIG")
    return m.group(1).strip().replace("crate::g17::telemetry::", "telemetry::")


def mutate_chip_protocol(hw_text: str, chip: str) -> str:
    m_mod = re.search(rf"(pub\(crate\) mod {chip}\s*\{{.*?\n\}})", hw_text, re.S)
    if not m_mod:
        raise RuntimeError(f"mod {chip} missing in g16/hw.rs")
    old_mod = m_mod.group(1)
    new_mod = old_mod.replace(
        "telemetry_protocol: crate::g17::telemetry::Protocol::PSTATE_8MS,",
        "telemetry_protocol: crate::g17::telemetry::Protocol::NONE,",
        1,
    )
    assert new_mod != old_mod
    return hw_text.replace(old_mod, new_mod, 1)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument(
        "--mutation",
        choices=(
            "drop-t8132-protocol",
            "drop-t6030-protocol",
            "set-t6030-powered-638",
            "drop-register-qualified",
            "drop-sleep-guard",
            "drop-handoff-guard",
        ),
    )
    args = ap.parse_args()

    hw_text = (ROOT / "drivers/gpu/drm/asahi/g16/hw.rs").read_text()
    driver_text = (ROOT / "drivers/gpu/drm/asahi/driver.rs").read_text()
    g16_stats_text = (ROOT / "drivers/gpu/drm/asahi/g16/stats.rs").read_text()
    boot_text = (ROOT / "drivers/gpu/drm/asahi/g16/boot.rs").read_text()
    g17_stats_text = (ROOT / "drivers/gpu/drm/asahi/g17/stats.rs").read_text()
    telemetry_path = ROOT / "drivers/gpu/drm/asahi/g17/telemetry.rs"

    if args.mutation == "drop-t8132-protocol":
        hw_text = mutate_chip_protocol(hw_text, "t8132")
    elif args.mutation == "drop-t6030-protocol":
        hw_text = mutate_chip_protocol(hw_text, "t6030")
    elif args.mutation == "set-t6030-powered-638":
        hw_text = mutate_chip_powered(hw_text, "t6030", "None", "Some(0x638)")
    elif args.mutation == "drop-register-qualified":
        probe = extract_block(driver_text, "pub(crate) fn probe_g16")
        mutated_probe = probe.replace(
            "crate::sysfs_exports::register_qualified(",
            "crate::sysfs_exports::register(",
            1,
        )
        assert mutated_probe != probe
        driver_text = driver_text.replace(probe, mutated_probe, 1)
    elif args.mutation == "drop-sleep-guard":
        mutated = g16_stats_text.replace(
            "if self.0.sleeping.load(Ordering::Acquire) {",
            "if false {",
            1,
        )
        assert mutated != g16_stats_text
        g16_stats_text = mutated
    elif args.mutation == "drop-handoff-guard":
        fn = extract_block(boot_text, "fn pstate(&self)")
        mutated_fn = fn.replace(
            "self.while_powered(regs::Regs::pstate)",
            "self.regs.pstate().map(Some)",
            1,
        )
        assert mutated_fn != fn
        boot_text = boot_text.replace(fn, mutated_fn, 1)

    t8132_protocol = extract_chip_protocol(hw_text, "t8132")
    t6030_protocol = extract_chip_protocol(hw_text, "t6030")
    t6030_powered_none = extract_chip_powered(hw_text, "t6030") == "None"
    probe_g16 = extract_block(driver_text, "pub(crate) fn probe_g16")
    read_firmware = extract_block(g16_stats_text, "fn read_firmware")
    gpu_powered = extract_block(boot_text, "pub(crate) fn gpu_powered")
    pstate_fn = extract_block(boot_text, "fn pstate(&self)")

    state_freqs_struct = extract_block(g17_stats_text, "pub(crate) struct StateFrequencies")
    state_freqs_impl = extract_block(g17_stats_text, "impl StateFrequencies")
    reports_pstate_fn = extract_block(g17_stats_text, "pub(crate) const fn reports_pstate")
    qualify_fn = extract_block(g17_stats_text, "pub(crate) fn qualify")
    qualify_fn = qualify_fn.replace("super::telemetry::", "telemetry::")
    reports_pstate_fn = reports_pstate_fn.replace("super::telemetry::", "telemetry::")

    has_register_qualified = "crate::sysfs_exports::register_qualified(" in probe_g16
    has_sleep_guard = "self.0.sleeping.load(Ordering::Acquire)" in read_firmware
    has_handoff_guard = (
        "self.pstate()" in gpu_powered
        and "self.while_powered(regs::Regs::pstate)" in pstate_fn
    )

    rust_src = f"""
#![allow(dead_code)]
#[path = "{telemetry_path}"]
mod telemetry;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
{state_freqs_struct}

{state_freqs_impl}

{reports_pstate_fn}

{qualify_fn}

fn main() {{
    // Structural safety invariants verified on real production source.
    assert!({str(has_register_qualified).lower()}, "probe_g16 must call sysfs_exports::register_qualified");
    assert!({str(has_sleep_guard).lower()}, "g16::stats::Reader::read_firmware must guard sleeping before MMIO/ring reads");
    assert!({str(has_handoff_guard).lower()}, "g16::boot::Session::gpu_powered must use while_powered PPL handoff guard");

    // T8132 (M4 / J773g) 11-row DVFS table: S0=0 (off), S1=338 .. S10=1578 MHz.
    let j773g_mhz: [u32; 11] = [0, 338, 492, 618, 796, 956, 1080, 1212, 1344, 1470, 1578];
    let freqs = StateFrequencies::new(j773g_mhz.iter().copied()).expect("11 states fit in StateFrequencies");
    assert_eq!(freqs.max_pstate(), 10);
    assert_eq!(freqs.hz(0), None);
    assert_eq!(freqs.hz(1), Some(338_000_000));
    assert_eq!(freqs.hz(10), Some(1_578_000_000));
    assert_eq!(freqs.hz(11), None);
    assert_eq!(freqs.max_hz(), Some(1_578_000_000));

    let proto = {t8132_protocol};
    assert!(proto.reports_pstate(), "T8132 telemetry_protocol must report pstate");

    const AGE: u64 = 16_000_000;
    let mut t = telemetry::Telemetry::new(proto, freqs.max_pstate());

    // Two 8 ms utilisation windows (192000 ticks @ 24 MHz) at 50% device utilisation.
    let mut u0 = [0u32; 18];
    u0[0] = 0x13;
    u0[1] = 1_000_000;
    u0[3] = 20;
    u0[4] = 40;
    u0[6] = 50;
    t.record(&u0, 1000, AGE);

    let mut u1 = u0;
    u1[1] += 192_000;
    t.record(&u1, 9_000_000, AGE);

    // Performance state interval (0x19) + report (0x1b) at S10 (1578 MHz).
    let mut interval = [0u32; 18];
    interval[0] = 0x19;
    interval[1] = 1_192_000;
    t.record(&interval, 9_000_000, AGE);

    let mut state = [0u32; 18];
    state[0] = 0x1b;
    state[1] = 10;
    state[3] = 10;
    t.record(&state, 9_000_000, AGE);

    let mut view = qualify(proto, t.read(9_000_000, AGE));
    assert_eq!(view.util_status, telemetry::VALID);
    assert_eq!((view.tiler, view.renderer, view.device), (20, 40, 50));
    assert_eq!(view.pstate_status, telemetry::VALID);
    assert_eq!(view.pstate, 10);
    assert_eq!(view.busy_status, telemetry::VALID);
    assert_eq!(view.busy_ns, 4_000_000);
    view.achieved_frequency_hz = freqs.hz(view.pstate).unwrap_or(0);
    assert_eq!(view.achieved_frequency_hz, 1_578_000_000);

    // Out-of-range pstate (11 > max_pstate 10) must be rejected.
    state[1] = 11;
    state[3] = 11;
    t.record(&state, 9_500_000, AGE);
    assert_eq!(qualify(proto, t.read(9_500_000, AGE)).pstate_status, telemetry::UNAVAILABLE);

    // Restore a valid pstate before testing idle gate and suspend invalidation.
    state[1] = 10;
    state[3] = 10;
    t.record(&state, 9_600_000, AGE);
    assert_eq!(qualify(proto, t.read(9_600_000, AGE)).pstate_status, telemetry::VALID);

    // Idle power-gating reads valid idle (0%) and off (state 0 -> 0 Hz) once last sample ages out.
    t.gate();
    let gated = qualify(proto, t.read(9_600_000 + AGE, AGE));
    assert_eq!(gated.util_status, telemetry::VALID);
    assert_eq!((gated.tiler, gated.renderer, gated.device), (0, 0, 0));
    assert_eq!((gated.pstate_status, gated.pstate), (telemetry::VALID, 0));

    // Suspend/sleep boundary invalidates both utilisation and pstate (never reads idle).
    t.invalidate();
    let invalidated = qualify(proto, t.read(9_600_000 + AGE + 1, AGE));
    assert_eq!(invalidated.util_status, telemetry::STALE);
    assert_eq!(invalidated.pstate_status, telemetry::STALE);

    // T6030 (M3 Pro / J516s) 9-row firmware DVFS table (NINE_ROW_LAYOUT): S0=0 (off), S1=338 .. S8=1380 MHz.
    assert!({str(t6030_powered_none).lower()}, "t6030::LAYOUT.powered must be None on G15S 26B123");
    let j516s_mhz: [u32; 9] = [0, 338, 618, 796, 924, 1056, 1182, 1312, 1380];
    let t6030_freqs = StateFrequencies::new(j516s_mhz.iter().copied()).expect("9 states fit in StateFrequencies");
    assert_eq!(t6030_freqs.max_pstate(), 8);
    assert_eq!(t6030_freqs.hz(0), None);
    assert_eq!(t6030_freqs.hz(1), Some(338_000_000));
    assert_eq!(t6030_freqs.hz(8), Some(1_380_000_000));
    assert_eq!(t6030_freqs.hz(9), None);
    assert_eq!(t6030_freqs.max_hz(), Some(1_380_000_000));

    let t6030_proto = {t6030_protocol};
    assert!(t6030_proto.reports_pstate(), "T6030 telemetry_protocol must report pstate");
    let mut t6030_tel = telemetry::Telemetry::new(t6030_proto, t6030_freqs.max_pstate());
    t6030_tel.record(&u0, 1000, AGE);
    t6030_tel.record(&u1, 9_000_000, AGE);
    t6030_tel.record(&interval, 9_000_000, AGE);
    let mut t6030_state = [0u32; 18];
    t6030_state[0] = 0x1b;
    t6030_state[1] = 8;
    t6030_state[3] = 8;
    t6030_tel.record(&t6030_state, 9_000_000, AGE);
    let mut t6030_view = qualify(t6030_proto, t6030_tel.read(9_000_000, AGE));
    assert_eq!(t6030_view.pstate_status, telemetry::VALID);
    assert_eq!(t6030_view.pstate, 8);
    t6030_view.achieved_frequency_hz = t6030_freqs.hz(t6030_view.pstate).unwrap_or(0);
    assert_eq!(t6030_view.achieved_frequency_hz, 1_380_000_000);
    t6030_state[1] = 9;
    t6030_state[3] = 9;
    t6030_tel.record(&t6030_state, 9_500_000, AGE);
    assert_eq!(qualify(t6030_proto, t6030_tel.read(9_500_000, AGE)).pstate_status, telemetry::UNAVAILABLE);

    // Unmeasured G15 26B123 chips on Protocol::NONE fail closed for pstate and busy_ns.
    let none = telemetry::Telemetry::new(telemetry::Protocol::NONE, 10);
    let none_view = qualify(telemetry::Protocol::NONE, none.read(0, AGE));
    assert_eq!(none_view.pstate_status, telemetry::UNSUPPORTED);
    assert_eq!(none_view.busy_status, telemetry::UNSUPPORTED);

    println!("ok: g16 qualified telemetry tests passed");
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
