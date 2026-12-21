#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Verify G18 FRAGMENT_BARRIERS, ORDERED_FRAGMENT_BARRIERS, and ORDERED_PARTIAL_RENDERS."""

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


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument(
        "--mutation",
        choices=(
            "drop-fragment-barriers",
            "drop-ordered-fragment-barriers",
            "drop-ordered-partial-renders",
            "drop-command-flag",
            "drop-application-flag",
            "wrong-flag-bit",
            "wrong-feature-bit",
        ),
    )
    args = ap.parse_args()

    drm_src = (ROOT / "drivers/gpu/drm/asahi/g18/drm.rs").read_text()
    cmd_src = (ROOT / "drivers/gpu/drm/asahi/g18/uapi/command.rs").read_text()
    app_src = (ROOT / "drivers/gpu/drm/asahi/g18/uapi/application.rs").read_text()
    uapi_h = (ROOT / "include/uapi/drm/asahi_drm.h").read_text()

    m_fb = re.search(
        r"DRM_ASAHI_FEATURE_FRAGMENT_BARRIERS\s*=\s*\(1UL\)\s*<<\s*(\d+)",
        uapi_h,
    )
    m_ofb = re.search(
        r"#define\s+DRM_ASAHI_FEATURE_ORDERED_FRAGMENT_BARRIERS\s+\(\(1ULL\)\s*<<\s*(\d+)\)",
        uapi_h,
    )
    m_opr = re.search(
        r"#define\s+DRM_ASAHI_FEATURE_ORDERED_PARTIAL_RENDERS\s+\(\(1ULL\)\s*<<\s*(\d+)\)",
        uapi_h,
    )
    m_rfb = re.search(
        r"DRM_ASAHI_RENDER_FRAGMENT_BARRIERS\s*=\s*\(1U\s*<<\s*(\d+)\)",
        uapi_h,
    )
    assert m_fb and m_ofb and m_opr and m_rfb, "expected UAPI definitions missing in asahi_drm.h"
    fb_shift = int(m_fb.group(1))
    ofb_shift = int(m_ofb.group(1))
    opr_shift = int(m_opr.group(1))
    rfb_shift = int(m_rfb.group(1))

    if args.mutation == "drop-fragment-barriers":
        mutated = drm_src.replace(
            "u64::from(uapi::drm_asahi_feature_DRM_ASAHI_FEATURE_FRAGMENT_BARRIERS)",
            "0u64",
            1,
        )
        assert mutated != drm_src
        drm_src = mutated
    elif args.mutation == "drop-ordered-fragment-barriers":
        mutated = drm_src.replace(
            "uapi::DRM_ASAHI_FEATURE_ORDERED_FRAGMENT_BARRIERS as u64",
            "0u64",
            1,
        )
        assert mutated != drm_src
        drm_src = mutated
    elif args.mutation == "drop-ordered-partial-renders":
        mutated = drm_src.replace(
            "uapi::DRM_ASAHI_FEATURE_ORDERED_PARTIAL_RENDERS as u64",
            "0u64",
            1,
        )
        assert mutated != drm_src
        drm_src = mutated
    elif args.mutation == "drop-command-flag":
        mutated = cmd_src.replace("| RENDER_FRAGMENT_BARRIERS", "", 1)
        assert mutated != cmd_src
        cmd_src = mutated
    elif args.mutation == "drop-application-flag":
        mutated = app_src.replace("| RENDER_FRAGMENT_BARRIERS", "", 1)
        assert mutated != app_src
        app_src = mutated
    elif args.mutation == "wrong-flag-bit":
        rfb_shift = 99
    elif args.mutation == "wrong-feature-bit":
        opr_shift = 99

    get_params_fn = extract_block(drm_src, "fn get_params(&self,")
    execute_fn = extract_block(drm_src, "fn execute(&mut self) -> Result")

    has_fb = "drm_asahi_feature_DRM_ASAHI_FEATURE_FRAGMENT_BARRIERS" in get_params_fn
    has_ofb = "DRM_ASAHI_FEATURE_ORDERED_FRAGMENT_BARRIERS" in get_params_fn
    has_opr = "DRM_ASAHI_FEATURE_ORDERED_PARTIAL_RENDERS" in get_params_fn
    has_cmd_flag = bool(
        re.search(r"const\s+RENDER_FRAGMENT_BARRIERS:\s*u32\s*=\s*1\s*<<\s*20;", cmd_src)
        and re.search(r"const\s+RENDER_FLAGS:\s*u32\s*=[\s\S]*?\|\s*RENDER_FRAGMENT_BARRIERS", cmd_src)
    )
    has_app_flag = bool(
        re.search(
            r"const\s+G18_RENDER_FLAGS:\s*u32\s*=[\s\S]*?\|\s*RENDER_FRAGMENT_BARRIERS",
            app_src,
        )
    )
    has_flag_assert = (
        "g17_uapi::RENDER_FRAGMENT_BARRIERS" in drm_src
        and "drm_asahi_render_flags_DRM_ASAHI_RENDER_FRAGMENT_BARRIERS" in drm_src
    )
    serializes_renders = (
        "let _serialized = self.submit_lock.lock();" in execute_fn
        and "self.runtime.submit_render(vm, &render)?;" in execute_fn
    )

    rust_src = f"""
#![allow(dead_code, unused_variables, non_upper_case_globals)]

fn main() {{
    assert_eq!({fb_shift}u32, 14, "DRM_ASAHI_FEATURE_FRAGMENT_BARRIERS must remain bit 14");
    assert_eq!({ofb_shift}u32, 44, "DRM_ASAHI_FEATURE_ORDERED_FRAGMENT_BARRIERS must remain bit 44");
    assert_eq!({opr_shift}u32, 45, "DRM_ASAHI_FEATURE_ORDERED_PARTIAL_RENDERS must remain bit 45");
    assert_eq!({rfb_shift}u32, 20, "DRM_ASAHI_RENDER_FRAGMENT_BARRIERS must remain bit 20");
    assert!({str(has_fb).lower()}, "G18DrmGpu::get_params() must advertise FRAGMENT_BARRIERS");
    assert!({str(has_ofb).lower()}, "G18DrmGpu::get_params() must advertise ORDERED_FRAGMENT_BARRIERS");
    assert!({str(has_opr).lower()}, "G18DrmGpu::get_params() must advertise ORDERED_PARTIAL_RENDERS");
    assert!({str(has_cmd_flag).lower()}, "g18/uapi/command.rs must admit RENDER_FRAGMENT_BARRIERS in RENDER_FLAGS");
    assert!({str(has_app_flag).lower()}, "g18/uapi/application.rs must admit RENDER_FRAGMENT_BARRIERS in G18_RENDER_FLAGS");
    assert!({str(has_flag_assert).lower()}, "g18/drm.rs must assert RENDER_FRAGMENT_BARRIERS matches UAPI");
    assert!({str(serializes_renders).lower()}, "G18Job::execute() must serialize renders to retirement");

    println!("ok: g18 ordered fragment barriers tests passed");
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
