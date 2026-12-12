#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""Host-side unit and mutation tests for nvkm_falcon_oneinit() and PMC reset.

nvkm_falcon_oneinit() caches a falcon's HWCFG geometry.  A falcon whose engine
is still held in PMC reset does not decode its registers, so the reads must
only happen once the engine is enabled.  The model below returns 0 and counts
a PRI fault for any falcon register read while the engine is in reset.
"""

import argparse
import pathlib
import re
import shutil
import subprocess
import sys
import tempfile

REPO = pathlib.Path(__file__).resolve().parents[2]
BASE_C = REPO / "drivers/gpu/drm/nouveau/nvkm/falcon/base.c"


def extract_function(text: str, name: str) -> str:
    m = re.search(rf"^[a-zA-Z0-9_*\t ]*\n{name}\s*\([^)]*\)\n\{{", text, re.M)
    if not m:
        raise RuntimeError(f"could not locate {name}()")
    start = m.start()
    depth = 0
    i = text.index("{", start)
    while i < len(text):
        if text[i] == "{":
            depth += 1
        elif text[i] == "}":
            depth -= 1
            if depth == 0:
                return text[start:i + 1]
        i += 1
    raise RuntimeError(f"unterminated {name}()")


ENABLE_LINE = "nvkm_mc_enable(device, subdev->type, subdev->inst);"


def build_source(mutation: str | None) -> str:
    fn = extract_function(BASE_C.read_text(), "nvkm_falcon_oneinit")
    if ENABLE_LINE not in fn:
        raise RuntimeError("nvkm_falcon_oneinit() no longer enables a PMC-reset falcon")

    if mutation == "drop-pmc-enable":
        fn = fn.replace(ENABLE_LINE, "{ }")
    elif mutation == "drop-reset-pmc-check":
        fn = fn.replace("func->reset_pmc && ", "")
    elif mutation == "drop-enabled-check":
        fn = fn.replace(" && !nvkm_mc_enabled(device, subdev->type, subdev->inst)", "")

    return f"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

typedef uint32_t u32;
#define ENODEV 19
#define WARN_ON(x) (x)

struct nvkm_device {{ bool in_reset; int faults; int enables; }};
struct nvkm_subdev {{ struct nvkm_device *device; int type; int inst; }};
struct nvkm_falcon_func {{ bool reset_pmc; u32 debug; }};
struct nvkm_falcon_mem {{ u32 ports; u32 limit; }};
struct nvkm_falcon {{
	const struct nvkm_falcon_func *func;
	const struct nvkm_subdev *owner;
	u32 addr;
	u32 version, secret, debug;
	struct nvkm_falcon_mem code, data;
}};

static u32 nvkm_top_addr(struct nvkm_device *d, int t, int i) {{ return 0x084000; }}
static bool nvkm_mc_enabled(struct nvkm_device *d, int t, int i) {{ return !d->in_reset; }}
static void nvkm_mc_enable(struct nvkm_device *d, int t, int i) {{ d->in_reset = false; d->enables++; }}

static u32 nvkm_falcon_rd32(struct nvkm_falcon *f, u32 reg)
{{
	struct nvkm_device *d = f->owner->device;

	if (d->in_reset) {{
		d->faults++;
		return 0;
	}}
	switch (reg) {{
	case 0x12c: return 0x00002236; /* version 6, secret 3, 2 code / 2 data ports */
	case 0x108: return 0x00010080; /* 32 KiB IMEM, 32 KiB DMEM */
	case 0xc08: return 0x00100000; /* debug */
	}}
	return 0;
}}

{fn}

static int run(bool reset_pmc, bool in_reset, struct nvkm_falcon *f, struct nvkm_device *d)
{{
	static struct nvkm_falcon_func func;
	static struct nvkm_subdev subdev;

	func.reset_pmc = reset_pmc;
	func.debug = 0xc08;
	*d = (struct nvkm_device){{ .in_reset = in_reset }};
	subdev = (struct nvkm_subdev){{ .device = d, .type = 1, .inst = 0 }};
	*f = (struct nvkm_falcon){{ .func = &func, .owner = &subdev }};
	return nvkm_falcon_oneinit(f);
}}

int main(void)
{{
	struct nvkm_falcon f;
	struct nvkm_device d;

	/* PMC-reset falcon still in reset (NVDEC on a host with no VBIOS POST) */
	assert(run(true, true, &f, &d) == 0);
	assert(d.faults == 0);
	assert(d.enables == 1);
	assert(f.addr == 0x084000);
	assert(f.version == 6 && f.secret == 3);
	assert(f.code.ports == 2 && f.data.ports == 2);
	assert(f.code.limit == 0x8000 && f.data.limit == 0x8000);
	assert(f.debug == 1);

	/* already enabled: no extra PMC write */
	assert(run(true, false, &f, &d) == 0);
	assert(d.faults == 0 && d.enables == 0);
	assert(f.version == 6 && f.code.limit == 0x8000);

	/* falcons without reset_pmc keep today's behaviour (no PMC access) */
	run(false, true, &f, &d);
	assert(d.enables == 0);

	printf("nouveau falcon oneinit tests: PASS\\n");
	return 0;
}}
"""


MUTATIONS = ("drop-pmc-enable", "drop-reset-pmc-check", "drop-enabled-check")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", help="optional output scratch directory")
    ap.add_argument("--mutation", choices=MUTATIONS)
    args = ap.parse_args()

    compilers = [c for c in ("clang", "gcc") if shutil.which(c)]
    if not compilers:
        raise RuntimeError("no clang or gcc found")

    if args.out:
        out_dir = pathlib.Path(args.out)
        out_dir.mkdir(parents=True, exist_ok=True)
        td_ctx = None
        td = str(out_dir)
    else:
        td_ctx = tempfile.TemporaryDirectory()
        td = td_ctx.name

    try:
        src = pathlib.Path(td) / "test.c"
        src.write_text(build_source(args.mutation))
        for cc in compilers:
            bin_path = pathlib.Path(td) / f"test_{cc}"
            subprocess.run(
                [
                    cc, "-std=gnu11", "-O2", "-g", "-Wall", "-Wextra", "-Werror",
                    "-Wno-unused-parameter", "-Wno-unused-function", "-fsanitize=address,undefined",
                    "-fno-omit-frame-pointer", str(src), "-o", str(bin_path),
                ],
                check=True,
            )
            res = subprocess.run([str(bin_path)], capture_output=True, text=True)
            if res.returncode != 0:
                sys.stdout.write(res.stdout)
                sys.stderr.write(res.stderr)
                return res.returncode
            print(f"[{cc}] {res.stdout.strip()}")
    finally:
        if td_ctx is not None:
            td_ctx.cleanup()
    return 0


if __name__ == "__main__":
    sys.exit(main())
