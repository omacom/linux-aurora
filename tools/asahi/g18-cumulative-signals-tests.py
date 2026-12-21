#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Verify G18 DRM_ASAHI_FEATURE_CUMULATIVE_SIGNALS wiring and contract."""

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
            "drop-file-admit",
            "drop-prepare",
            "drop-commit",
            "drop-fail",
            "drop-scope-walk",
            "drop-empty-scope-recheck",
        ),
    )
    args = ap.parse_args()

    drm_src = (ROOT / "drivers/gpu/drm/asahi/g18/drm.rs").read_text()
    file_src = (ROOT / "drivers/gpu/drm/asahi/file.rs").read_text()
    sync_in_src = (ROOT / "drivers/gpu/drm/asahi/g18/sync_input.c").read_text()
    uapi_h = (ROOT / "include/uapi/drm/asahi_drm.h").read_text()

    m = re.search(
        r"DRM_ASAHI_FEATURE_CUMULATIVE_SIGNALS\s*=\s*\(1UL\)\s*<<\s*(\d+)",
        uapi_h,
    )
    assert m, "DRM_ASAHI_FEATURE_CUMULATIVE_SIGNALS shift not found in asahi_drm.h"
    uapi_shift = int(m.group(1))

    if args.mutation == "drop-feature":
        mutated = drm_src.replace(
            "params.features |= crate::g17::sync_output::FEATURE_CUMULATIVE_SIGNALS;",
            "",
            1,
        )
        assert mutated != drm_src
        drm_src = mutated
    elif args.mutation == "drop-file-admit":
        mutated = file_src.replace(
            "let g18 = gpu.as_any().is::<crate::g18::drm::G18DrmGpu>();",
            "let g18 = false;",
            1,
        )
        assert mutated != file_src
        file_src = mutated
    elif args.mutation == "drop-prepare":
        mutated = drm_src.replace(
            "publication.prepare_cumulative(compute_only)?;",
            "",
            1,
        )
        assert mutated != drm_src
        drm_src = mutated
    elif args.mutation == "drop-commit":
        mutated = drm_src.replace("bundle.commit();", "", 1)
        assert mutated != drm_src
        drm_src = mutated
    elif args.mutation == "drop-fail":
        mutated = drm_src.replace("bundle.fail(&fence);", "", 1)
        assert mutated != drm_src
        drm_src = mutated
    elif args.mutation == "drop-scope-walk":
        mutated = sync_in_src.replace("asahi_g17_is_scope(fence)", "false", 1)
        assert mutated != sync_in_src
        sync_in_src = mutated
    elif args.mutation == "drop-empty-scope-recheck":
        mutated = sync_in_src.replace("if (!n) {", "if (false) {", 1)
        assert mutated != sync_in_src
        sync_in_src = mutated

    get_params_fn = extract_block(drm_src, "fn get_params(&self,")
    pub_impl = extract_block(drm_src, "impl OutputPublication")
    submit_fn = extract_block(drm_src, "fn submit(&mut self,")
    file_submit_fn = extract_block(file_src, "pub(crate) fn submit(")
    wait_fn = extract_block(sync_in_src, "static int wait_foreign_fences_depth(")
    err_fn = extract_block(sync_in_src, "static int fence_error_depth(")

    has_feature = "crate::g17::sync_output::FEATURE_CUMULATIVE_SIGNALS" in get_params_fn
    has_file_admit = (
        "gpu.as_any().is::<crate::g18::drm::G18DrmGpu>()" in file_submit_fn
    )
    has_prepare_before_push = (
        "publication.prepare_cumulative(compute_only)?;" in submit_fn
        and submit_fn.index("publication.prepare_cumulative(")
        < submit_fn.index("self.jobs.push(")
    )
    has_commit = "bundle.commit();" in pub_impl
    has_fail = "bundle.fail(&fence);" in pub_impl
    has_scope_walk = (
        "asahi_g17_is_scope(fence)" in wait_fn
        and "asahi_g17_scope_children(fence, children)" in wait_fn
        and "asahi_g17_is_scope(fence)" in err_fn
        and "asahi_g17_scope_children(fence, children)" in err_fn
    )
    has_empty_scope_recheck = (
        "if (!n) {" in err_fn
        and err_fn.index("if (!n) {") > err_fn.index("asahi_g17_scope_children(fence, children)")
        and "status = dma_fence_get_status(fence);" in err_fn[err_fn.index("if (!n) {"):]
    )

    rust_src = f"""
#![allow(dead_code)]

const EXPECTED_SHIFT: u32 = 29;
const UAPI_SHIFT: u32 = {uapi_shift};

fn main() {{
    assert_eq!(UAPI_SHIFT, EXPECTED_SHIFT,
        "DRM_ASAHI_FEATURE_CUMULATIVE_SIGNALS must remain bit 29");
    assert!({str(has_feature).lower()},
        "G18DrmGpu::get_params() must advertise FEATURE_CUMULATIVE_SIGNALS");
    assert!({str(has_file_admit).lower()},
        "file::submit() must enable cumulative_sync for G18DrmGpu");
    assert!({str(has_prepare_before_push).lower()},
        "G18Queue::submit() must prepare cumulative SignalBundle before jobs.push()");
    assert!({str(has_commit).lower()},
        "OutputPublication::install() must commit prepared SignalBundle");
    assert!({str(has_fail).lower()},
        "OutputPublication::install_failure() must fail SignalBundle on error");
    assert!({str(has_scope_walk).lower()},
        "g18/sync_input.c must unwrap cumulative scope children for waits and errors");
    assert!({str(has_empty_scope_recheck).lower()},
        "fence_error_depth() must re-read dma_fence_get_status() when scope children are empty");

    println!("ok: g18 cumulative signals tests passed");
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
