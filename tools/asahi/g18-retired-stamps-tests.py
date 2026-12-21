#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Compile and execute G18 RETIRED_RENDER_STAMPS and COMPUTE_NO_QUERY_ACCESS tests."""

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
            "drop-retired-stamps",
            "drop-no-query-feature",
            "unconditional-no-query-feature",
            "drop-no-query-flag",
            "drop-nonzero-fallback",
        ),
    )
    args = ap.parse_args()

    drm_src = (ROOT / "drivers/gpu/drm/asahi/g18/drm.rs").read_text()

    if args.mutation == "drop-retired-stamps":
        mutated = drm_src.replace(
            "params.features |= uapi::DRM_ASAHI_FEATURE_RETIRED_RENDER_STAMPS as u64;",
            "",
            1,
        )
        assert mutated != drm_src
        drm_src = mutated
    elif args.mutation == "drop-no-query-feature":
        mutated = drm_src.replace(
            "params.features |= compute_no_query_access_feature(self.config.admit_compute);",
            "",
            1,
        )
        assert mutated != drm_src
        drm_src = mutated
    elif args.mutation == "unconditional-no-query-feature":
        mutated = drm_src.replace(
            "if admit_compute {\n        uapi::drm_asahi_feature_DRM_ASAHI_FEATURE_COMPUTE_NO_QUERY_ACCESS as u64\n    } else {\n        0\n    }",
            "uapi::drm_asahi_feature_DRM_ASAHI_FEATURE_COMPUTE_NO_QUERY_ACCESS as u64",
            1,
        )
        assert mutated != drm_src
        drm_src = mutated
    elif args.mutation == "drop-no-query-flag":
        mutated = drm_src.replace(
            "| file::DRM_ASAHI_COMPUTE_NO_QUERY_ACCESS",
            "",
            1,
        )
        assert mutated != drm_src
        drm_src = mutated
    elif args.mutation == "drop-nonzero-fallback":
        mutated = drm_src.replace(
            "let t0 = counter_ticks().max(1);",
            "let t0 = counter_ticks();",
            1,
        )
        assert mutated != drm_src
        drm_src = mutated

    fn_feature = extract_block(drm_src, "pub(crate) const fn compute_no_query_access_feature(")
    fn_flags = extract_block(drm_src, "pub(crate) const fn g18_compute_admitted_flags(")
    get_params_fn = extract_block(drm_src, "fn get_params(&self,")
    admit_compute_fn = extract_block(drm_src, "fn admit_compute(&self,")
    execute_fn = extract_block(drm_src, "fn execute(&mut self)")

    has_retired_feature = "DRM_ASAHI_FEATURE_RETIRED_RENDER_STAMPS" in get_params_fn
    has_no_query_feature = "compute_no_query_access_feature(self.config.admit_compute)" in get_params_fn
    uses_admitted_flags = (
        "let g18_flags = g18_compute_admitted_flags();" in admit_compute_fn
        and "if payload.flags & !g18_flags != 0" in admit_compute_fn
        and "untagged.flags &= !g18_flags;" in admit_compute_fn
    )
    has_nonzero_fallback = (
        "let t0 = counter_ticks().max(1);" in execute_fn
        and execute_fn.count("let t1 = counter_ticks().max(t0);") == 2
    )
    render_publishes_after_retire = (
        execute_fn.index("self.runtime.submit_render(vm, &render)?;")
        < execute_fn.index("slots.publish([ta_start, ta_end, frag_start, frag_end], COMMAND_TIMESTAMP_HZ);")
    )

    rust_src = f"""
#![allow(dead_code, non_upper_case_globals)]

mod uapi {{
    pub const drm_asahi_feature_DRM_ASAHI_FEATURE_COMPUTE_NO_QUERY_ACCESS: u64 = 1 << 30;
}}
mod file {{
    pub const DRM_ASAHI_COMPUTE_NO_QUERY_ACCESS: u32 = 1 << 4;
}}
mod g17_uapi {{
    pub const COMPUTE_G18_RESOURCES: u32 = 1 << 19;
}}
const G18_COMPUTE_TEXTURE_STATE: u32 = 1 << 18;

{fn_feature}

{fn_flags}

fn main() {{
    assert!({str(has_retired_feature).lower()}, "G18DrmGpu::get_params must advertise DRM_ASAHI_FEATURE_RETIRED_RENDER_STAMPS");
    assert!({str(has_no_query_feature).lower()}, "G18DrmGpu::get_params must gate COMPUTE_NO_QUERY_ACCESS on admit_compute");
    assert!({str(uses_admitted_flags).lower()}, "G18Queue::admit_compute must validate and strip g18_compute_admitted_flags()");
    assert!({str(has_nonzero_fallback).lower()}, "G18Job::execute must clamp CPU fallback timestamps >= 1");
    assert!({str(render_publishes_after_retire).lower()}, "G18Job::execute must publish render timestamps after submit_render returns");

    assert_eq!(compute_no_query_access_feature(true), 1u64 << 30);
    assert_eq!(compute_no_query_access_feature(false), 0);

    let admitted = g18_compute_admitted_flags();
    assert_ne!(admitted & file::DRM_ASAHI_COMPUTE_NO_QUERY_ACCESS, 0);
    assert_ne!(admitted & G18_COMPUTE_TEXTURE_STATE, 0);
    assert_ne!(admitted & g17_uapi::COMPUTE_G18_RESOURCES, 0);
    // Unadmitted compute flags (ADD3, AS_BUILD, USES_MATRIX, VISIBLE_COMPLETION) stay rejected.
    assert_eq!(admitted & (1 << 0), 0);
    assert_eq!(admitted & (1 << 2), 0);
    assert_eq!(admitted & (1 << 3), 0);
    assert_eq!(admitted & (1 << 20), 0);

    println!("ok: g18 retired render stamps and compute no-query-access tests passed");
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
