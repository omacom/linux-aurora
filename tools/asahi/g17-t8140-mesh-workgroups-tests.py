#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Compile and execute T8140 max_mesh_workgroups get_params() wiring tests."""

import argparse
from pathlib import Path
import re
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]


def extract_t8140_bound(text: str) -> str:
    m = re.search(r"^\s*max_mesh_workgroups:\s*([^,\n]+),\s*$", text, re.M)
    if not m:
        raise RuntimeError("max_mesh_workgroups missing in hw/t8140.rs")
    return m.group(1).strip()


def extract_forward_stmt(text: str) -> str:
    m = re.search(r"^\s*(params\.max_mesh_workgroups\s*=\s*[^;]+;)", text, re.M)
    if not m:
        raise RuntimeError("params.max_mesh_workgroups assignment missing in g17/mod.rs")
    return m.group(1).strip()


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--mutation", choices=("zero-t8140", "drop-forward"))
    args = ap.parse_args()

    t8140_text = (ROOT / "drivers/gpu/drm/asahi/hw/t8140.rs").read_text()
    mod_text = (ROOT / "drivers/gpu/drm/asahi/g17/mod.rs").read_text()

    if args.mutation == "zero-t8140":
        mutated = re.sub(r"(max_mesh_workgroups:\s*)\d+", r"\g<1>0", t8140_text, count=1)
        assert mutated != t8140_text
        t8140_text = mutated
    elif args.mutation == "drop-forward":
        mutated = mod_text.replace(
            "params.max_mesh_workgroups = self.cfg.max_mesh_workgroups;",
            "params.max_mesh_workgroups = 0;",
            1,
        )
        assert mutated != mod_text
        mod_text = mutated

    bound_expr = extract_t8140_bound(t8140_text)
    fwd_stmt = extract_forward_stmt(mod_text)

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

impl Gpu {{
    fn get_params(&self) -> Params {{
        let mut params = Params::default();
        {fwd_stmt}
        params
    }}
}}

fn main() {{
    let gpu = Gpu {{
        cfg: Cfg {{
            max_mesh_workgroups: {bound_expr},
        }},
    }};
    let params = gpu.get_params();
    assert_eq!(params.max_mesh_workgroups, 64, "T8140 must advertise 64 concurrent mesh workgroups");
    println!("ok: t8140 max_mesh_workgroups={{}}", params.max_mesh_workgroups);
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
