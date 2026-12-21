#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Compare the G15 fence timeline of fence.rs with the old prefix-drain timeline on the host."""
import os
from pathlib import Path
import subprocess
import tempfile

G15 = Path(__file__).resolve().parents[6] / "drivers/gpu/drm/asahi/g15"


def item(text, marker):
    start = text.index(marker)
    depth = 0
    for end in range(text.index("{", start), len(text)):
        depth += (text[end] == "{") - (text[end] == "}")
        if not depth:
            return text[start:end + 1]
    raise ValueError(marker)


def main():
    here = Path(__file__).resolve().parent
    fence = (G15 / "fence.rs").read_text()
    pending = "\n".join(item(fence, marker) for marker in
                        ("struct Entry {", "struct Pending {", "impl Pending {"))
    fixture = (here / "fence_drain_fixture.rs").read_text().replace("/* pending */", pending)
    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp) / "fence.rs"
        path.write_text(fixture)
        exe = path.with_suffix("")
        subprocess.run([os.environ.get("HOSTRUSTC", "rustc"), "--edition=2021", "--test",
                        str(path), "-o", str(exe)], check=True)
        subprocess.run([exe], check=True)


if __name__ == "__main__":
    main()
