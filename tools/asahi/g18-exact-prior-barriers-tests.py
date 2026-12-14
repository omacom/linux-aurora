#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Verify G18 DRM_ASAHI_FEATURE_EXACT_PRIOR_BARRIERS advertisement and contract.

Extracts check_exact_prior() from drivers/gpu/drm/asahi/g18/drm.rs, compiles it
with rustc, and verifies:
- DRM_ASAHI_FEATURE_EXACT_PRIOR_BARRIERS is bit 12 in asahi_drm.h and advertised
  in G18DrmGpu::get_params();
- G18Queue::admit() calls check_exact_prior() for both render and compute
  commands using self.submitted (at ioctl entry, not counting earlier commands
  in the same submission);
- G18Queue::submit() advances self.submitted only after self.jobs.push()
  succeeds, preserving DRM_ASAHI_FEATURE_SUBMIT_REFUSAL_UNTOUCHED;
- check_exact_prior() accepts valid historical ordinals, rejects future or
  same-batch ordinals with EINVAL, and rejects u64 saturation with EOVERFLOW.
"""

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
            "drop-prior-check",
            "advance-before-push",
            "allow-same-batch-prior",
            "wrong-bit",
        ),
    )
    args = ap.parse_args()

    drm_src = (ROOT / "drivers/gpu/drm/asahi/g18/drm.rs").read_text()
    uapi_h = (ROOT / "include/uapi/drm/asahi_drm.h").read_text()

    m = re.search(
        r"DRM_ASAHI_FEATURE_EXACT_PRIOR_BARRIERS\s*=\s*\(1UL\)\s*<<\s*(\d+)",
        uapi_h,
    )
    assert m, "DRM_ASAHI_FEATURE_EXACT_PRIOR_BARRIERS shift not found in asahi_drm.h"
    uapi_shift = int(m.group(1))

    if args.mutation == "drop-feature":
        mutated = drm_src.replace(
            "u64::from(uapi::drm_asahi_feature_DRM_ASAHI_FEATURE_EXACT_PRIOR_BARRIERS)",
            "0u64",
            1,
        )
        assert mutated != drm_src
        drm_src = mutated
    elif args.mutation == "drop-prior-check":
        mutated = drm_src.replace(
            "if prior[0] > accepted[0] || prior[1] > accepted[1] {",
            "if false {",
            1,
        )
        assert mutated != drm_src
        drm_src = mutated
    elif args.mutation == "advance-before-push":
        mutated = drm_src.replace(
            "self.submitted[0] += batch[0];\n        self.submitted[1] += batch[1];\n        self.recent[self.next] = seq;",
            "self.recent[self.next] = seq;",
            1,
        )
        assert mutated != drm_src
        mutated = mutated.replace(
            "let seq = match self.jobs.push(room, publication, job) {",
            "self.submitted[0] += batch[0];\n        self.submitted[1] += batch[1];\n        let seq = match self.jobs.push(room, publication, job) {",
            1,
        )
        assert mutated != drm_src
        drm_src = mutated
    elif args.mutation == "allow-same-batch-prior":
        mutated = drm_src.replace(
            "if prior[0] > accepted[0] || prior[1] > accepted[1] {",
            "if prior[0] > accepted[0].saturating_add(batch[0]) || prior[1] > accepted[1].saturating_add(batch[1]) {",
            1,
        )
        assert mutated != drm_src
        drm_src = mutated
    elif args.mutation == "wrong-bit":
        uapi_shift = 99

    get_params_fn = extract_block(drm_src, "fn get_params(&self,")
    check_fn = extract_block(drm_src, "pub(crate) fn check_exact_prior(")
    admit_fn = extract_block(drm_src, "fn admit(&self,")
    submit_fn = extract_block(drm_src, "fn submit(&mut self,")

    has_feature = (
        "drm_asahi_feature_DRM_ASAHI_FEATURE_EXACT_PRIOR_BARRIERS" in get_params_fn
    )
    admit_checks_both = (
        admit_fn.count("check_exact_prior(") == 2
        and "self.submitted" in admit_fn
        and "payload.prior_vdm, payload.prior_cdm" in admit_fn
    )
    advances_after_push = (
        "self.submitted[0] += batch[0];" in submit_fn
        and "self.submitted[1] += batch[1];" in submit_fn
        and submit_fn.index("self.jobs.push(")
        < submit_fn.index("self.submitted[0] += batch[0];")
        and submit_fn.index("self.jobs.push(")
        < submit_fn.index("self.submitted[1] += batch[1];")
    )

    rust_src = f"""
#![allow(dead_code, unused_variables, non_upper_case_globals)]

type Error = i32;
type Result<T = ()> = std::result::Result<T, Error>;
const EINVAL: Error = -22;
const EOVERFLOW: Error = -75;

const EXPECTED_SHIFT: u32 = 12;
const UAPI_SHIFT: u32 = {uapi_shift};

{check_fn}

fn main() {{
    assert_eq!(UAPI_SHIFT, EXPECTED_SHIFT,
        "DRM_ASAHI_FEATURE_EXACT_PRIOR_BARRIERS must remain bit 12 in asahi_drm.h");
    assert!({str(has_feature).lower()},
        "G18DrmGpu::get_params() must advertise DRM_ASAHI_FEATURE_EXACT_PRIOR_BARRIERS");
    assert!({str(admit_checks_both).lower()},
        "G18Queue::admit() must validate prior_vdm/prior_cdm for both render and compute commands");
    assert!({str(advances_after_push).lower()},
        "G18Queue::submit() must advance submitted counts only after jobs.push() succeeds");

    // Initial queue state: only zero priors are valid.
    assert_eq!(check_exact_prior([0, 0], [0, 0], [0, 0], true), Ok([1, 0]));
    assert_eq!(check_exact_prior([0, 0], [0, 0], [0, 0], false), Ok([0, 1]));
    assert_eq!(check_exact_prior([0, 0], [0, 0], [1, 0], true), Err(EINVAL));
    assert_eq!(check_exact_prior([0, 0], [0, 0], [0, 1], false), Err(EINVAL));

    // Historical priors up to accepted counts succeed; earlier commands in the
    // same submission are not historical and must be rejected.
    let b1 = check_exact_prior([4, 7], [0, 0], [4, 7], false).unwrap();
    assert_eq!(b1, [0, 1]);
    assert_eq!(check_exact_prior([4, 7], b1, [4, 8], true), Err(EINVAL));
    assert_eq!(check_exact_prior([4, 7], b1, [5, 7], true), Err(EINVAL));
    let b2 = check_exact_prior([4, 7], b1, [3, 7], true).unwrap();
    assert_eq!(b2, [1, 1]);
    assert_eq!(check_exact_prior([4, 7], b2, [5, 0], false), Err(EINVAL));
    assert_eq!(check_exact_prior([4, 7], b2, [4, 7], false), Ok([1, 2]));

    // Counter saturation returns EOVERFLOW.
    assert_eq!(check_exact_prior([u64::MAX, 0], [0, 0], [0, 0], true), Err(EOVERFLOW));
    assert_eq!(check_exact_prior([0, u64::MAX - 1], [0, 1], [0, 0], false), Err(EOVERFLOW));

    println!("ok: g18 exact prior barriers tests passed");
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
