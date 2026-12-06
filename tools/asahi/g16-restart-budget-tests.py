#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Host tests for G16 recovery logic and per-VM restart budget admission."""
import argparse
from pathlib import Path
import subprocess


MUTATIONS = {
    "ignore-charged": (
        "    charged || admit(now, window_ns, count)",
        "    let _ = charged;\n    admit(now, window_ns, count)",
    ),
    "short-circuit-charge": (
        "        if !charge(owner) {\n            charged = false;\n        }",
        "        if !charge(owner) {\n            return false;\n        }",
    ),
}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--static", action="store_true", help="link without guest libraries")
    parser.add_argument("--mutation", choices=sorted(MUTATIONS))
    args = parser.parse_args()
    repo = Path(__file__).resolve().parents[2]
    src = repo / "drivers/gpu/drm/asahi/g16/recovery/logic.rs"
    args.out.mkdir(parents=True, exist_ok=True)
    entry = src
    if args.mutation:
        old, new = MUTATIONS[args.mutation]
        text = src.read_text()
        if old not in text:
            raise RuntimeError(f"mutation target missing for {args.mutation} in logic.rs")
        entry = args.out / f"logic_{args.mutation}.rs"
        entry.write_text(text.replace(old, new, 1))
    binary = args.out.resolve() / "tests"
    flags = ["-C", "target-feature=+crt-static"] if args.static else []
    subprocess.run(
        ["rustc", "--test", "--edition=2021", *flags, str(entry), "-o", str(binary)],
        check=True,
    )
    return subprocess.run([str(binary)], check=False).returncode


if __name__ == "__main__":
    raise SystemExit(main())
