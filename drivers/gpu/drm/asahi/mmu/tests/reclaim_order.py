#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Exercise bind invalidation and reclaim admission using the driver's Rust bodies."""
import os
from pathlib import Path
import re
import subprocess
import tempfile


def body(text, name):
    start = text.index("fn " + name + "(")
    depth = 0
    for pos in range(text.index("{", start), len(text)):
        depth += (text[pos] == "{") - (text[pos] == "}")
        if not depth:
            return text[start:pos + 1]
    raise ValueError(name)


def main():
    here = Path(__file__).resolve().parent
    directory = here.parent
    mmu = directory.with_suffix(".rs").read_text()
    bind = body((directory / "bind.rs").read_text(), "commit_prepared_user_bind_batch")
    residency = (directory / "residency.rs").read_text()
    fixture = (here / "reclaim_fixture.rs").read_text()
    setup = bind.split("mapping_addition();", 1)[1].split("let batch_result", 1)[0]
    fixture = fixture.replace("/* setup */", setup)
    fixture = fixture.replace("/* invalidate */", body(mmu, "invalidate_or_defer"))
    fixture = fixture.replace("/* aliases */", body(residency, "reclaimable_aliases"))
    for name, release in [("purge_advised_pages", "purge_locked"),
                          ("reclaim_idle_pages", "release_idle_pages_locked")]:
        path = body(residency, name)
        visitor = path.split("for_each_private_bo(|inner, bo|", 1)[1]
        guard = re.search(r"if (!object\.idle_reclaim_candidate\(\).*?)\s*\{\s*return Ok\(true\);",
                          visitor, re.S)
        assert guard, name
        # The visitor must read every alias before the first flag/PTE mutation,
        # keep the SG lease until invalidation succeeds and then release backing.
        positions = [guard.start(), visitor.index("invalidate_private_bo_mappings"),
                     visitor.index("discard_partial_map"), visitor.index("tlbi_context_mask"),
                     visitor.index("*segments = None"), visitor.index("object." + release)]
        assert positions == sorted(positions), name
        fixture = fixture.replace(f'unimplemented!("{name}")', guard[1])
    for name in ("unmap_gpuva", "sm_step_remap"):
        source = mmu[mmu.index("fn " + name):].split("\n    }", 1)[0]
        assert source.index(".unmap_pages(") < source.index("self.invalidate_or_defer("), name
    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp) / "test.rs"
        path.write_text(fixture)
        exe = path.with_suffix("")
        subprocess.run([os.environ.get("HOSTRUSTC", "rustc"), "--edition=2021", "--test",
                        str(path), "-o", str(exe)], check=True)
        subprocess.run([exe], check=True)


if __name__ == "__main__":
    main()
