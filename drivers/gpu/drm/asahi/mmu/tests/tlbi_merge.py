#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Exercise the merged deferred TLB flush in VM_BIND and teardown using the driver's Rust bodies."""
import os
from pathlib import Path
import subprocess
import tempfile


def item(text, signature):
    start = text.index(signature)
    start = text.rindex("\n", 0, start) + 1
    depth = 0
    for pos in range(text.index("{", start), len(text)):
        depth += (text[pos] == "{") - (text[pos] == "}")
        if not depth:
            return text[start:pos + 1]
    raise ValueError(signature)


def body(text, name):
    return item(text, "fn " + name + "(")


def line(text, prefix):
    return next(entry for entry in text.splitlines() if entry.startswith(prefix))


def main():
    here = Path(__file__).resolve().parent
    asahi = here.parents[1]
    mmu = (asahi / "mmu.rs").read_text()
    mem = (asahi / "mem.rs").read_text()
    lifetime = (asahi / "mmu/lifetime.rs").read_text()
    merge = line(mmu, "const DEFERRED_TLBI_MAX_RANGES") + "\n" + body(mmu, "merge_tlbi_ranges")
    fixture = (here / "tlbi_merge_fixture.rs").read_text()
    fixture = fixture.replace("/* merge */", merge.replace("KVec<(u64, u64)>", "KVec"))
    fixture = fixture.replace("/* flush */", body(mmu, "flush_deferred_tlbi"))
    fixture = fixture.replace("/* invalidate */", body(mmu, "invalidate_or_defer"))
    fixture = fixture.replace("/* batch */", item(mmu, "trait UnmapBatch {"))
    fixture = fixture.replace("/* close */", body(lifetime, "unmap_user_ranges_now"))
    fixture = fixture.replace("/* drain */", body(lifetime, "drain_unmaps"))
    fixture = fixture.replace("/* mem */", line(mem, "const UAT_UPPER_HALF") + "\n" +
                              body(mem, "may_be_global"))
    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp) / "test.rs"
        path.write_text(fixture)
        exe = path.with_suffix("")
        subprocess.run([os.environ.get("HOSTRUSTC", "rustc"), "--edition=2021", "--test",
                        str(path), "-o", str(exe)], check=True)
        subprocess.run([exe], check=True)


if __name__ == "__main__":
    main()
