#!/usr/bin/env python3
"""Host-side unit and mutation tests for Pascal GP10x PCIe Gen3 link training."""

import argparse
import pathlib
import re
import shutil
import subprocess
import sys
import tempfile

REPO = pathlib.Path(__file__).resolve().parents[2]
GP100_PCI = REPO / "drivers/gpu/drm/nouveau/nvkm/subdev/pci/gp100.c"
PCIE_C = REPO / "drivers/gpu/drm/nouveau/nvkm/subdev/pci/pcie.c"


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


def build_source(mutation: str | None) -> str:
    gp100_src = GP100_PCI.read_text()
    pcie_src = PCIE_C.read_text()

    fn_speed = extract_function(pcie_src, "nvkm_pcie_speed")
    fn_ver = extract_function(gp100_src, "gp100_pcie_version_supported")
    fn_init = extract_function(gp100_src, "gp100_pcie_init")
    fn_set = extract_function(gp100_src, "gp100_pcie_set_link")

    m_gate = re.search(r"device->chipset >= 0x130 && device->chipset < 0x140", gp100_src)
    if not m_gate:
        raise RuntimeError("missing Pascal chipset gate in gp100_pci_new()")
    gate_expr = m_gate.group(0)

    if mutation == "drop-gen5-speed-clamp":
        fn_speed = fn_speed.replace("\tcase PCIE_SPEED_32_0GT:\n", "")
        fn_speed = fn_speed.replace("\tcase PCIE_SPEED_64_0GT:\n", "")
    elif mutation == "drop-gp100-ver-bit16":
        fn_ver = fn_ver.replace(" || (val & 0x00030000) >= 0x00020000", "")
    elif mutation == "drop-pascal-chipset-gate":
        gate_expr = "device->chipset >= 0x130"

    return f"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

typedef uint8_t u8;
typedef uint32_t u32;

enum pci_bus_speed {{
	PCIE_SPEED_2_5GT = 0x14,
	PCIE_SPEED_5_0GT = 0x15,
	PCIE_SPEED_8_0GT = 0x16,
	PCIE_SPEED_16_0GT = 0x17,
	PCIE_SPEED_32_0GT = 0x18,
	PCIE_SPEED_64_0GT = 0x19,
	PCI_SPEED_UNKNOWN = 0xff,
}};

enum nvkm_pcie_speed {{
	NVKM_PCIE_SPEED_2_5 = 0,
	NVKM_PCIE_SPEED_5_0 = 1,
	NVKM_PCIE_SPEED_8_0 = 2,
}};

struct nvkm_device {{
	u32 chipset;
	u32 reg_8c1c0;
	u32 reg_8c040;
	u32 cur_speed_reg;
	int poll_left;
}};

struct nvkm_subdev {{
	struct nvkm_device *device;
}};

struct nvkm_pci {{
	struct nvkm_subdev subdev;
	struct {{
		int speed;
		u8 width;
	}} pcie;
}};

static u32 nvkm_rd32(struct nvkm_device *dev, u32 addr)
{{
	if (addr == 0x8c1c0)
		return dev->reg_8c1c0;
	if (addr == 0x8c040) {{
		if (dev->poll_left > 0) {{
			dev->poll_left--;
			return dev->reg_8c040 | 0x11;
		}}
		return dev->reg_8c040 & ~0x11U;
	}}
	return 0;
}}

static enum nvkm_pcie_speed g84_pcie_cur_speed(struct nvkm_pci *pci)
{{
	switch (pci->subdev.device->cur_speed_reg & 0x30000) {{
	case 0x30000: return NVKM_PCIE_SPEED_8_0;
	case 0x20000: return NVKM_PCIE_SPEED_5_0;
	default: return NVKM_PCIE_SPEED_2_5;
	}}
}}

static int gk104_pcie_init(struct nvkm_pci *pci)
{{
	(void)pci;
	return 0;
}}

static int gk104_pcie_set_link(struct nvkm_pci *pci, enum nvkm_pcie_speed speed, u8 width)
{{
	(void)width;
	if (speed == NVKM_PCIE_SPEED_8_0)
		pci->subdev.device->cur_speed_reg = 0x10430140;
	else if (speed == NVKM_PCIE_SPEED_5_0)
		pci->subdev.device->cur_speed_reg = 0x10420140;
	else
		pci->subdev.device->cur_speed_reg = 0x10410140;
	return 0;
}}

static void usleep_range(unsigned long min_us, unsigned long max_us)
{{
	(void)min_us;
	(void)max_us;
}}

#define nvkm_info(s, fmt, ...) do {{ (void)(s); if (0) printf(fmt, ##__VA_ARGS__); }} while (0)

{fn_speed}

{fn_ver}

{fn_init}

{fn_set}

static bool is_pascal_chipset(struct nvkm_device *device)
{{
	return ({gate_expr});
}}

int main(void)
{{
	/* 1. Gen1..Gen6 PCIe bus speed mapping clamps Gen4/5/6 to Gen3 (8.0 GT/s). */
	assert(nvkm_pcie_speed(PCIE_SPEED_2_5GT) == NVKM_PCIE_SPEED_2_5);
	assert(nvkm_pcie_speed(PCIE_SPEED_5_0GT) == NVKM_PCIE_SPEED_5_0);
	assert(nvkm_pcie_speed(PCIE_SPEED_8_0GT) == NVKM_PCIE_SPEED_8_0);
	assert(nvkm_pcie_speed(PCIE_SPEED_16_0GT) == NVKM_PCIE_SPEED_8_0);
	assert(nvkm_pcie_speed(PCIE_SPEED_32_0GT) == NVKM_PCIE_SPEED_8_0);
	assert(nvkm_pcie_speed(PCIE_SPEED_64_0GT) == NVKM_PCIE_SPEED_8_0);
	assert((int)nvkm_pcie_speed(PCI_SPEED_UNKNOWN) == -1);

	/* 2. GP104 reports 0x8c1c0=0x00030032 (bit 2 clear, bits 17:16=3 -> Gen3). */
	struct nvkm_device dev = {{
		.chipset = 0x134,
		.reg_8c1c0 = 0x00030032,
		.reg_8c040 = 0x80505800,
		.cur_speed_reg = 0x10410140,
		.poll_left = 3,
	}};
	struct nvkm_pci pci = {{
		.subdev = {{ .device = &dev }},
		.pcie = {{ .speed = -1, .width = 0 }},
	}};
	assert(gp100_pcie_version_supported(&pci) == 2);

	/* 3. Init selects Gen3 default and preserves explicit override. */
	assert(gp100_pcie_init(&pci) == 0);
	assert(pci.pcie.speed == NVKM_PCIE_SPEED_8_0);
	pci.pcie.speed = NVKM_PCIE_SPEED_5_0;
	assert(gp100_pcie_init(&pci) == 0);
	assert(pci.pcie.speed == NVKM_PCIE_SPEED_5_0);

	/* 4. Link training polls 0x8c040 retrain completion and reaches 8.0 GT/s. */
	assert(gp100_pcie_set_link(&pci, NVKM_PCIE_SPEED_8_0, 0) == 0);
	assert(dev.poll_left == 0);
	assert(g84_pcie_cur_speed(&pci) == NVKM_PCIE_SPEED_8_0);

	/* 5. Pascal-only chipset gate leaves Maxwell and Volta/Turing+ untouched. */
	dev.chipset = 0x124; assert(!is_pascal_chipset(&dev));
	dev.chipset = 0x130; assert(is_pascal_chipset(&dev));
	dev.chipset = 0x134; assert(is_pascal_chipset(&dev));
	dev.chipset = 0x138; assert(is_pascal_chipset(&dev));
	dev.chipset = 0x140; assert(!is_pascal_chipset(&dev));
	dev.chipset = 0x162; assert(!is_pascal_chipset(&dev));

	printf("nouveau-gp10x-pcie-tests: ALL PASSED\\n");
	return 0;
}}
"""


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", help="optional output scratch directory")
    ap.add_argument(
        "--mutation",
        choices=[
            "drop-gen5-speed-clamp",
            "drop-gp100-ver-bit16",
            "drop-pascal-chipset-gate",
        ],
    )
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
                    "-fsanitize=address,undefined", "-fno-omit-frame-pointer",
                    str(src), "-o", str(bin_path),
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
