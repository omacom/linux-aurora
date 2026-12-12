#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Compile and execute G16 DRM_ASAHI_FEATURE_SUBMIT_REFUSAL_UNTOUCHED tests."""

import argparse
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]


def extract_fn(source: str, signature: str) -> str:
    start = source.index(signature)
    brace = source.index("{", start)
    depth, end = 1, brace + 1
    while depth:
        depth += (source[end] == "{") - (source[end] == "}")
        end += 1
    return source[start:end]


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--mutation", choices=("drop-feature", "always-refuse", "no-eio-rewrite"))
    args = ap.parse_args()

    fence_src = (ROOT / "drivers/gpu/drm/asahi/g16/fence.rs").read_text()
    params_src = (ROOT / "drivers/gpu/drm/asahi/g16/params.rs").read_text()
    queue_src = (ROOT / "drivers/gpu/drm/asahi/g16/queue.rs").read_text()

    if args.mutation == "drop-feature":
        mutated = params_src.replace(
            "| uapi::DRM_ASAHI_FEATURE_SUBMIT_REFUSAL_UNTOUCHED as u64",
            "| 0u64",
            1,
        )
        assert mutated != params_src
        params_src = mutated
    elif args.mutation == "always-refuse":
        mutated = fence_src.replace(
            "!published && matches!(result, Err(error) if *error == ENOMEM || *error == ENOSPC)",
            "false",
            1,
        )
        assert mutated != fence_src
        fence_src = mutated
    elif args.mutation == "no-eio-rewrite":
        mutated = fence_src.replace(
            "Err(error) if published && (error == ENOMEM || error == ENOSPC) => Err(EIO),",
            "",
            1,
        )
        assert mutated != fence_src
        fence_src = mutated

    has_feature = "uapi::DRM_ASAHI_FEATURE_SUBMIT_REFUSAL_UNTOUCHED" in params_src
    has_queue_wiring = (
        "untouched_refusal(" in queue_src
        and "submit_result(" in queue_src
        and "*outputs_published = true;" in queue_src
    )

    fn_untouched = extract_fn(fence_src, "pub(crate) fn untouched_refusal(").replace("pub(crate) ", "")
    fn_result = extract_fn(fence_src, "pub(crate) fn submit_result(").replace("pub(crate) ", "")

    rust_src = f"""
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
    let advertised: u64 = if {"true" if has_feature else "false"} {{
        DRM_ASAHI_FEATURE_SUBMIT_REFUSAL_UNTOUCHED
    }} else {{
        0
    }};
    assert_ne!(
        advertised & DRM_ASAHI_FEATURE_SUBMIT_REFUSAL_UNTOUCHED,
        0,
        "g16/params.rs must advertise DRM_ASAHI_FEATURE_SUBMIT_REFUSAL_UNTOUCHED"
    );
    assert!(
        {"true" if has_queue_wiring else "false"},
        "g16/queue.rs must wire outputs_published, submit_result, and untouched_refusal"
    );

    assert!(untouched_refusal(false, &Err(ENOMEM)));
    assert!(untouched_refusal(false, &Err(ENOSPC)));
    assert!(!untouched_refusal(true, &Err(ENOMEM)));
    assert!(!untouched_refusal(true, &Err(ENOSPC)));
    assert!(!untouched_refusal(false, &Err(EIO)));
    assert!(!untouched_refusal(false, &Err(EINVAL)));
    assert!(!untouched_refusal(false, &Ok(())));

    assert_eq!(submit_result(true, Err(ENOMEM)), Err(EIO));
    assert_eq!(submit_result(true, Err(ENOSPC)), Err(EIO));
    assert_eq!(submit_result(false, Err(ENOMEM)), Err(ENOMEM));
    assert_eq!(submit_result(false, Err(ENOSPC)), Err(ENOSPC));
    assert_eq!(submit_result(true, Err(EINVAL)), Err(EINVAL));
    assert_eq!(submit_result(true, Ok(())), Ok(()));
    println!("ok: g16 submit refusal untouched");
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
