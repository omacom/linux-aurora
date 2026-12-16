#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Compile and execute G18 DRM_ASAHI_FEATURE_SUBMIT_REFUSAL_UNTOUCHED tests."""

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
            "drop-feature",
            "drop-install-guard",
            "always-refuse",
            "no-eio-rewrite",
            "drop-sync-rewrite",
            "drop-failed-rewrite",
        ),
    )
    args = ap.parse_args()

    drm_src = (ROOT / "drivers/gpu/drm/asahi/g18/drm.rs").read_text()

    if args.mutation == "drop-feature":
        mutated = drm_src.replace(
            "params.features |= uapi::DRM_ASAHI_FEATURE_SUBMIT_REFUSAL_UNTOUCHED as u64;",
            "",
            1,
        )
        assert mutated != drm_src
        drm_src = mutated
    elif args.mutation == "drop-install-guard":
        mutated = drm_src.replace(
            "if !untouched_refusal(false, &self.result) {\n            self.install_failure();\n        }",
            "self.install_failure();",
            1,
        )
        assert mutated != drm_src
        drm_src = mutated
    elif args.mutation == "always-refuse":
        mutated = drm_src.replace("!published && ", "", 1)
        assert mutated != drm_src
        drm_src = mutated
    elif args.mutation == "no-eio-rewrite":
        mutated = drm_src.replace(
            "Err(error) if published && (error == ENOMEM || error == ENOSPC) => Err(EIO),",
            "",
            1,
        )
        assert mutated != drm_src
        drm_src = mutated
    elif args.mutation == "drop-sync-rewrite":
        mutated = drm_src.replace(
            "errno => submit_result(true, Err(Error::from_errno(errno))),",
            "errno => Err(Error::from_errno(errno)),",
            1,
        )
        assert mutated != drm_src
        drm_src = mutated
    elif args.mutation == "drop-failed-rewrite":
        mutated = drm_src.replace(
            "errno => return submit_result(true, Err(Error::from_errno(errno))),",
            "errno => return Err(Error::from_errno(errno)),",
            1,
        )
        assert mutated != drm_src
        drm_src = mutated

    fn_untouched = extract_block(drm_src, "pub(crate) fn untouched_refusal(")
    fn_result = extract_block(drm_src, "pub(crate) fn submit_result<T>(")
    drop_pub = extract_block(drm_src, "impl Drop for OutputPublication")
    submit_fn = extract_block(drm_src, "fn submit(&mut self,")
    prepare_fn = extract_block(drm_src, "fn prepare(&self,")
    get_params_fn = extract_block(drm_src, "fn get_params(&self,")

    has_feature = "DRM_ASAHI_FEATURE_SUBMIT_REFUSAL_UNTOUCHED" in get_params_fn
    has_drop_guard = "if !untouched_refusal(false, &self.result)" in drop_pub and "self.install_failure();" in drop_pub
    has_sync_rewrite = "errno => submit_result(true, Err(Error::from_errno(errno)))," in submit_fn
    has_failed_rewrite = "errno => return submit_result(true, Err(Error::from_errno(errno)))," in prepare_fn
    has_submit_wait_guard = submit_fn.count("if !untouched_refusal(false, &publication.result)") == 2

    rust_src = f"""
#![allow(dead_code)]

type Error = i32;
type Result<T = ()> = std::result::Result<T, Error>;
const EIO: Error = -5;
const ENOMEM: Error = -12;
const EINVAL: Error = -22;
const ENOSPC: Error = -28;
const DRM_ASAHI_FEATURE_SUBMIT_REFUSAL_UNTOUCHED: u64 = 1 << 48;

{fn_untouched}

{fn_result}

fn main() {{
    assert!({str(has_feature).lower()}, "G18DrmGpu::get_params must advertise DRM_ASAHI_FEATURE_SUBMIT_REFUSAL_UNTOUCHED");
    assert!({str(has_drop_guard).lower()}, "OutputPublication::drop must skip install on untouched_refusal");
    assert!({str(has_sync_rewrite).lower()}, "G18Queue::submit must pass published worker errors through submit_result(true, ...)");
    assert!({str(has_failed_rewrite).lower()}, "G18Queue::prepare must pass prior async queue_failed through submit_result(true, ...)");
    assert!({str(has_submit_wait_guard).lower()}, "G18Queue::submit must guard pre-drop wait on !untouched_refusal");

    // Pre-publication ENOMEM/ENOSPC leave outputs untouched.
    assert!(untouched_refusal(false, &Err(ENOMEM)));
    assert!(untouched_refusal(false, &Err(ENOSPC)));
    // Non-refusal errors and successes still publish/install.
    assert!(!untouched_refusal(false, &Err(EINVAL)));
    assert!(!untouched_refusal(false, &Err(EIO)));
    assert!(!untouched_refusal(false, &Ok(())));
    // Published submissions are never untouched refusals.
    assert!(!untouched_refusal(true, &Err(ENOMEM)));
    assert!(!untouched_refusal(true, &Err(ENOSPC)));

    // Pre-publication errors pass through unchanged.
    assert_eq!(submit_result::<()>(false, Err(ENOMEM)), Err(ENOMEM));
    assert_eq!(submit_result::<()>(false, Err(ENOSPC)), Err(ENOSPC));
    assert_eq!(submit_result::<()>(false, Err(EINVAL)), Err(EINVAL));
    assert_eq!(submit_result(false, Ok(())), Ok(()));
    // Post-publication ENOMEM/ENOSPC rewrite to EIO.
    assert_eq!(submit_result::<()>(true, Err(ENOMEM)), Err(EIO));
    assert_eq!(submit_result::<()>(true, Err(ENOSPC)), Err(EIO));
    assert_eq!(submit_result::<()>(true, Err(EINVAL)), Err(EINVAL));
    assert_eq!(submit_result(true, Ok(())), Ok(()));

    println!("ok: g18 submit refusal untouched tests passed");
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
