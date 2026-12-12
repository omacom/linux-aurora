#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Compile and execute T6030 max_mesh_workgroups g16::params::fill() wiring tests."""

import argparse
from pathlib import Path
import re
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]


def extract_t6030_block(text: str) -> str:
    m = re.search(r"pub\(crate\)\s+mod\s+t6030\s*\{", text)
    if not m:
        raise RuntimeError("mod t6030 missing in g16/hw.rs")
    start = m.start()
    brace = text.index("{", start)
    depth, end = 1, brace + 1
    while depth:
        depth += (text[end] == "{") - (text[end] == "}")
        end += 1
    return text[start:end]


def extract_t6030_bound(text: str) -> str:
    block = extract_t6030_block(text)
    m = re.search(r"^\s*max_mesh_workgroups:\s*([^,\n]+),\s*$", block, re.M)
    if not m:
        raise RuntimeError("max_mesh_workgroups missing in g16/hw.rs t6030::CONFIG")
    return m.group(1).strip()


def extract_forward_stmt(text: str) -> str:
    m = re.search(r"^\s*(params\.max_mesh_workgroups\s*=\s*[^;]+;)", text, re.M)
    if not m:
        raise RuntimeError("params.max_mesh_workgroups assignment missing in g16/params.rs")
    return m.group(1).strip()


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--mutation", choices=("zero-t6030", "drop-forward"))
    args = ap.parse_args()

    hw_text = (ROOT / "drivers/gpu/drm/asahi/g16/hw.rs").read_text()
    params_text = (ROOT / "drivers/gpu/drm/asahi/g16/params.rs").read_text()

    if args.mutation == "zero-t6030":
        block = extract_t6030_block(hw_text)
        mutated_block = re.sub(r"(max_mesh_workgroups:\s*)\d+", r"\g<1>0", block, count=1)
        assert mutated_block != block
        hw_text = hw_text.replace(block, mutated_block, 1)
    elif args.mutation == "drop-forward":
        mutated = params_text.replace(
            "params.max_mesh_workgroups = gpu.cfg.max_mesh_workgroups;",
            "params.max_mesh_workgroups = 0;",
            1,
        )
        assert mutated != params_text
        params_text = mutated

    bound_expr = extract_t6030_bound(hw_text)
    fwd_stmt = extract_forward_stmt(params_text)

    rust_src = f"""
struct Cfg {{
    max_mesh_workgroups: u32,
}}

#[derive(Default)]
struct Params {{
    max_mesh_workgroups: u32,
}}

struct Gpu {{
    cfg: Cfg,
}}

fn fill(gpu: &Gpu, params: &mut Params) {{
    {fwd_stmt}
}}

fn main() {{
    let gpu = Gpu {{
        cfg: Cfg {{
            max_mesh_workgroups: {bound_expr},
        }},
    }};
    let mut params = Params::default();
    fill(&gpu, &mut params);
    assert_eq!(
        params.max_mesh_workgroups, 128,
        "T6030 must advertise 128 concurrent mesh workgroups"
    );
    println!("ok: t6030 max_mesh_workgroups={{}}", params.max_mesh_workgroups);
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
