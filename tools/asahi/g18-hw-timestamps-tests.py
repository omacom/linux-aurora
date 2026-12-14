#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Compile and execute G18 hardware stage timestamps and DRM fdinfo usage host tests."""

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
            "drop-ta-end-ptr",
            "drop-ta-end-encode",
            "drop-usage-vertex",
            "drop-usage-fragment",
            "drop-usage-compute",
            "use-cpu-counter-hz",
            "admit-zero-stage",
            "admit-reversed-stage",
        ),
    )
    args = ap.parse_args()

    render_cmd_text = (ROOT / "drivers/gpu/drm/asahi/g18/fw/render_command.rs").read_text()
    app_rt_text = (ROOT / "drivers/gpu/drm/asahi/g18/uapi/application_runtime.rs").read_text()
    app_text = (ROOT / "drivers/gpu/drm/asahi/g18/uapi/application.rs").read_text()
    drm_text = (ROOT / "drivers/gpu/drm/asahi/g18/drm.rs").read_text()
    session_text = (ROOT / "drivers/gpu/drm/asahi/g18/boot/session.rs").read_text()
    compute_session_text = (ROOT / "drivers/gpu/drm/asahi/g18/boot/compute_session.rs").read_text()
    usage_path = ROOT / "drivers/gpu/drm/asahi/usage.rs"

    if args.mutation == "drop-ta-end-ptr":
        mutated = app_rt_text.replace(
            "i.ta.ta_timestamp_end=crate::g18::address_map::GRAPHICS_SIGNALS+0xc008;",
            "",
            1,
        )
        assert mutated != app_rt_text
        app_rt_text = mutated
    elif args.mutation == "drop-ta-end-encode":
        mutated = render_cmd_text.replace("put64(out, 0x906, t.ta_timestamp_end);", "", 1)
        assert mutated != render_cmd_text
        render_cmd_text = mutated
    elif args.mutation == "drop-usage-vertex":
        mutated = drm_text.replace(
            "self.usage.add(crate::usage::Engine::Vertex, ta_start, ta_end, hz);",
            "",
            1,
        )
        assert mutated != drm_text
        drm_text = mutated
    elif args.mutation == "drop-usage-fragment":
        mutated = drm_text.replace(
            "self.usage.add(crate::usage::Engine::Fragment, frag_start, frag_end, hz);",
            "",
            1,
        )
        assert mutated != drm_text
        drm_text = mutated
    elif args.mutation == "drop-usage-compute":
        mutated = drm_text.replace(
            "self.usage.add(crate::usage::Engine::Compute, start, end, hz);",
            "",
            1,
        )
        assert mutated != drm_text
        drm_text = mutated
    elif args.mutation == "use-cpu-counter-hz":
        mutated = drm_text.replace(
            "slots.publish([ta_start, ta_end, frag_start, frag_end], COMMAND_TIMESTAMP_HZ);",
            "slots.publish([ta_start, ta_end, frag_start, frag_end], counter_frequency());",
            1,
        )
        assert mutated != drm_text
        drm_text = mutated
    elif args.mutation == "admit-zero-stage":
        mutated = app_text.replace("raw[0] != 0 && ", "", 1)
        assert mutated != app_text
        app_text = mutated
    elif args.mutation == "admit-reversed-stage":
        mutated = app_text.replace("raw[1] >= raw[0]", "true", 1)
        assert mutated != app_text
        app_text = mutated

    qualify_render = extract_block(app_text, "pub(crate) const fn qualify_render_stage_ticks")
    qualify_compute = extract_block(app_text, "pub(crate) const fn qualify_compute_stage_ticks")
    drm_execute = extract_block(drm_text, "fn execute(&mut self)")
    drm_new_queue = extract_block(drm_text, "fn new_queue(")
    session_submit_render = extract_block(session_text, "fn submit_render(")
    session_submit_compute = extract_block(session_text, "fn submit_compute(")

    has_ta_end_ptr = (
        "i.ta.ta_timestamp_end=crate::g18::address_map::GRAPHICS_SIGNALS+0xc008;" in app_rt_text
    )
    has_ta_end_encode = "put64(out, 0x906, t.ta_timestamp_end);" in render_cmd_text
    has_usage_vertex = "self.usage.add(crate::usage::Engine::Vertex, ta_start, ta_end, hz);" in drm_execute
    has_usage_fragment = (
        "self.usage.add(crate::usage::Engine::Fragment, frag_start, frag_end, hz);" in drm_execute
    )
    has_usage_compute = "self.usage.add(crate::usage::Engine::Compute, start, end, hz);" in drm_execute
    has_usage_wired = "usage: Arc<crate::usage::Client>" in drm_new_queue and "_usage:" not in drm_new_queue
    has_render_ret = "G18RenderRetirement {stage_ticks}" in session_submit_render
    has_compute_ret = "G18RenderRetirement {stage_ticks}" in session_submit_compute
    has_compute_qualify = "qualify_compute_stage_ticks(hw_timestamps)" in compute_session_text

    # Only charge usage inside `if let Some(...) = retired.stage_ticks`, never from CPU bracket fallback,
    # and always scale firmware hardware ticks by 24 MHz COMMAND_TIMESTAMP_HZ (not 1 GHz CNTFRQ_EL0).
    has_cmd_ts_hz = (
        "const COMMAND_TIMESTAMP_HZ: u64 = 24_000_000;" in drm_text
        and "let hz = COMMAND_TIMESTAMP_HZ as u32;" in drm_execute
        and "slots.publish([ta_start, ta_end, frag_start, frag_end], COMMAND_TIMESTAMP_HZ);" in drm_execute
        and "slots.publish([start, end, 0, 0], COMMAND_TIMESTAMP_HZ);" in drm_execute
    )
    charges_only_hw = (
        "if let Some([ta_start, ta_end, frag_start, frag_end]) = retired.stage_ticks" in drm_execute
        and "if let Some([start, _, _, end]) = retired.stage_ticks" in drm_execute
    )

    rust_src = f"""
#![allow(dead_code)]
#[path = "{usage_path}"]
mod usage;

{qualify_render}

{qualify_compute}

fn main() {{
    assert!({str(has_ta_end_ptr).lower()}, "application_runtime must bind TA end timestamp to GRAPHICS_SIGNALS+0xc008");
    assert!({str(has_ta_end_encode).lower()}, "render_command::encode_ta must encode ta_timestamp_end at +0x906");
    assert!({str(has_usage_wired).lower()}, "G18DrmGpu::new_queue must retain usage::Client");
    assert!({str(has_usage_vertex).lower()}, "G18Job::execute must charge Engine::Vertex");
    assert!({str(has_usage_fragment).lower()}, "G18Job::execute must charge Engine::Fragment");
    assert!({str(has_usage_compute).lower()}, "G18Job::execute must charge Engine::Compute");
    assert!({str(charges_only_hw).lower()}, "G18Job::execute must only charge authenticated hardware stage_ticks");
    assert!({str(has_cmd_ts_hz).lower()}, "G18Job::execute must scale firmware stage_ticks at 24 MHz COMMAND_TIMESTAMP_HZ");
    assert!({str(has_render_ret).lower()}, "ApplicationOwner::submit_render must forward stage_ticks");
    assert!({str(has_compute_ret).lower()}, "ApplicationOwner::submit_compute must forward stage_ticks");
    assert!({str(has_compute_qualify).lower()}, "compute_session must qualify completed timestamps");

    // 1. Render stage timestamp qualification (valid, equal, zero, reversed).
    let sample_render = [453_723_648u64, 453_723_939, 453_723_944, 453_726_406];
    assert_eq!(qualify_render_stage_ticks(sample_render), Some(sample_render));
    assert_eq!(qualify_render_stage_ticks([100, 100, 100, 100]), Some([100, 100, 100, 100]));
    assert_eq!(qualify_render_stage_ticks([0, 100, 200, 300]), None);
    assert_eq!(qualify_render_stage_ticks([100, 200, 0, 300]), None);
    assert_eq!(qualify_render_stage_ticks([200, 100, 300, 400]), None);
    assert_eq!(qualify_render_stage_ticks([100, 200, 400, 300]), None);

    // 2. Compute stage timestamp qualification (valid, equal, zero, reversed).
    assert_eq!(
        qualify_compute_stage_ticks([1_275_323_234, 1_275_325_074]),
        Some([1_275_323_234, 1_275_325_074, 1_275_323_234, 1_275_325_074])
    );
    assert_eq!(qualify_compute_stage_ticks([500, 500]), Some([500, 500, 500, 500]));
    assert_eq!(qualify_compute_stage_ticks([0, 500]), None);
    assert_eq!(qualify_compute_stage_ticks([600, 500]), None);

    // 3. End-to-end usage::Client accounting with 24 MHz architectural counter ticks.
    const HZ: u32 = 24_000_000;
    let client = usage::Client::new();
    let [ta_s, ta_e, fr_s, fr_e] = qualify_render_stage_ticks(sample_render).unwrap();
    client.add(usage::Engine::Vertex, ta_s, ta_e, HZ);
    client.add(usage::Engine::Fragment, fr_s, fr_e, HZ);
    let [c_s, _, _, c_e] = qualify_compute_stage_ticks([1_275_323_234, 1_275_325_074]).unwrap();
    client.add(usage::Engine::Compute, c_s, c_e, HZ);

    let [v_ns, f_ns, c_ns] = client.snapshot();
    assert_eq!(v_ns, 291 * 1_000_000_000 / u64::from(HZ));
    assert_eq!(f_ns, 2_462 * 1_000_000_000 / u64::from(HZ));
    assert_eq!(c_ns, 1_840 * 1_000_000_000 / u64::from(HZ));

    // Failed/unqualified stage_ticks (None) contributes nothing.
    assert!(qualify_render_stage_ticks([0, 0, 0, 0]).is_none());
    assert!(qualify_compute_stage_ticks([0, 0]).is_none());
    assert_eq!(client.snapshot(), [v_ns, f_ns, c_ns]);

    println!("ok: g18 hardware stage timestamps and fdinfo usage tests passed");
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
