#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Verify G18 DRM_ASAHI_FEATURE_PER_COMMAND_INPUT_SYNCS advertisement and contract."""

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
            "drop-feature",
            "drop-foreign-wait",
            "drop-input-error-check",
            "wrong-bit",
        ),
    )
    args = ap.parse_args()

    drm_src = (ROOT / "drivers/gpu/drm/asahi/g18/drm.rs").read_text()
    uapi_h = (ROOT / "include/uapi/drm/asahi_drm.h").read_text()

    m = re.search(
        r"DRM_ASAHI_FEATURE_PER_COMMAND_INPUT_SYNCS\s*=\s*\(1UL\)\s*<<\s*(\d+)",
        uapi_h,
    )
    assert m, "DRM_ASAHI_FEATURE_PER_COMMAND_INPUT_SYNCS shift not found in asahi_drm.h"
    uapi_shift = int(m.group(1))

    if args.mutation == "drop-feature":
        mutated = drm_src.replace(
            "u64::from(uapi::drm_asahi_feature_DRM_ASAHI_FEATURE_PER_COMMAND_INPUT_SYNCS)",
            "0u64",
            1,
        )
        assert mutated != drm_src
        drm_src = mutated
    elif args.mutation == "drop-foreign-wait":
        mutated = drm_src.replace(
            "wait_foreign_inputs(&fence, &syncs[..in_sync_count])?;",
            "",
            1,
        )
        assert mutated != drm_src
        drm_src = mutated
    elif args.mutation == "drop-input-error-check":
        mutated = drm_src.replace(
            "if status < 0 { return Err(Error::from_errno(status)); }",
            "",
            1,
        )
        assert mutated != drm_src
        drm_src = mutated
    elif args.mutation == "wrong-bit":
        uapi_shift = 99

    get_params_fn = extract_block(drm_src, "fn get_params(&self,")
    submit_fn = extract_block(drm_src, "fn submit(&mut self,")
    execute_fn = extract_block(drm_src, "fn execute(&mut self) -> Result")

    has_feature = (
        "drm_asahi_feature_DRM_ASAHI_FEATURE_PER_COMMAND_INPUT_SYNCS" in get_params_fn
    )
    has_foreign_wait = (
        "wait_foreign_inputs(&fence, &syncs[..in_sync_count])?;" in submit_fn
        and submit_fn.index("wait_foreign_inputs(") < submit_fn.index("self.jobs.push(")
    )
    has_input_error_before_cmds = (
        "for fence in &self.inputs" in execute_fn
        and "asahi_g18_fence_error(fence.raw())" in execute_fn
        and "if status < 0 { return Err(Error::from_errno(status)); }" in execute_fn
        and execute_fn.index("asahi_g18_fence_error(")
        < execute_fn.index("for command in self.commands.drain_all()")
    )

    rust_src = f"""
#![allow(dead_code, unused_variables, non_upper_case_globals)]

const EXPECTED_SHIFT: u32 = 10;
const UAPI_SHIFT: u32 = {uapi_shift};

fn main() {{
    assert_eq!(UAPI_SHIFT, EXPECTED_SHIFT,
        "DRM_ASAHI_FEATURE_PER_COMMAND_INPUT_SYNCS must remain bit 10 in asahi_drm.h");
    assert!({str(has_feature).lower()},
        "G18DrmGpu::get_params() must advertise DRM_ASAHI_FEATURE_PER_COMMAND_INPUT_SYNCS");
    assert!({str(has_foreign_wait).lower()},
        "G18Queue::submit() must wait for foreign inputs before pushing the job");
    assert!({str(has_input_error_before_cmds).lower()},
        "G18Job::execute() must check all input fences for errors before running commands");

    println!("ok: g18 per-command input syncs tests passed");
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
