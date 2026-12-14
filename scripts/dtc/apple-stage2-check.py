#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Compose Stage 2 for every M2 board with the DTBs from the kernel under test."""

import argparse
from functools import cache
import gzip
from pathlib import Path
import re
import runpy
import sys

import libfdt

ROOT = Path(__file__).resolve().parents[2]
DTS = ROOT / "arch/arm64/boot/dts/apple"
# The GPU maps whole UAT pages (drivers/gpu/drm/asahi/pgtable.rs).
UAT_PAGE = 16 * 1024

# Independent of the kernel Makefile so dropping a whole board cannot pass.
# These are the board identities in the 26B123 restore manifest. Each row
# also names the GPU compatibility string expected by the firmware handoff.
FAMILY = (
    ("t8112", "g14g", ("j413", "j415", "j473", "j493")),
    ("t6020", "g14s", ("j414s", "j416s", "j474s")),
    ("t6021", "g14c", ("j414c", "j416c", "j475c")),
    ("t6022", "g14d", ("j180d", "j475d")),
)


# The mini has a second name for the same tree. The laptops must retain
# separate keyboard handoff profiles, including a bootable legacy tree.
FW27 = {"j413", "j415", "j473", "j493"}
MTP_PROFILES = {"j413", "j415", "j493"}


def check_profile(dt, path, board):
    if board not in MTP_PROFILES:
        return
    node = depth = 0
    while depth >= 0:
        compat = dt.getprop(node, "compatible", quiet=(libfdt.NOTFOUND,))
        if isinstance(compat, libfdt.Property) and "apple,mtp" in compat.as_stringlist():
            status = dt.getprop(node, "status", quiet=(libfdt.NOTFOUND,))
            if isinstance(status, libfdt.Property) and status.as_str() not in ("okay", "ok"):
                raise ValueError(f"{path.name}: enable the MTP helper")
            keep = dt.getprop(node, "apple,rtkit-keep-running", quiet=(libfdt.NOTFOUND,))
            if isinstance(keep, libfdt.Property) != path.stem.endswith("-fw27"):
                raise ValueError(f"{path.name}: only the fw27 MTP should carry "
                                 "apple,rtkit-keep-running")
            return
        node, depth = dt.next_node(node, depth, quiet=(libfdt.NOTFOUND,))
    raise ValueError(f"{path.name}: missing MTP helper")


@cache
def primary_sgx_windows():
    """Use the same register descriptions as the driver table check."""
    checker = runpy.run_path(str(ROOT / "tools/aurora-fwabi/gpu-regslot-check.py"))
    facts = checker["load_facts"](ROOT / checker["FACTS"])
    windows = {}
    for (build, _), (relative, chips) in facts.items():
        for soc, (_, host) in chips.items():
            # The DT resource names the primary SGX aperture. Extra banks
            # on other dies cannot be addressed by enlarging this range.
            slots = dict(relative)
            slots.update((slot, (bases[0], size)) for slot, (bases, size) in host.items())
            for slot, (offset, size) in slots.items():
                end = (offset + size + UAT_PAGE - 1) & -UAT_PAGE
                windows.setdefault(soc, []).append((build, slot, end))
    return windows


def check_sgx(dt, node, path, soc):
    names = dt.getprop(node, "reg-names").as_stringlist()
    reg = dt.getprop(node, "reg")
    bus = dt.parent_offset(node)
    address_cells = dt.getprop(bus, "#address-cells").as_uint32()
    size_cells = dt.getprop(bus, "#size-cells").as_uint32()
    stride = (address_cells + size_cells) * 4
    if (names.count("sgx") != 1 or not address_cells or not size_cells or
            len(reg) != len(names) * stride):
        raise ValueError(f"{path.name}: restore the named sgx register range")
    end = (names.index("sgx") + 1) * stride
    start = end - stride
    split = end - size_cells * 4
    base = int.from_bytes(reg[start:split], "big")
    span = int.from_bytes(reg[split:end], "big")
    if not base or base % UAT_PAGE:
        raise ValueError(f"{path.name}: restore the page-aligned sgx base")
    windows = primary_sgx_windows().get(soc)
    if not windows:
        raise ValueError(f"{path.name}: missing sgx register facts for {soc}")
    for build, slot, required in windows:
        if span < required:
            raise ValueError(f"{path.name}: sgx size {span:#x} misses {build} slot {slot}, "
                             f"restore coverage through {required - 1:#x}")


def check_tree(path, soc, board, gpu, listed):
    if not path.is_file():
        raise ValueError(f"{path.name}: restore the missing DTB to the build")
    if path.name not in listed:
        raise ValueError(f"restore {path.name} to the Apple DTB Makefile")
    dt = libfdt.Fdt(path.read_bytes())
    root = dt.getprop(0, "compatible").as_stringlist()
    if root[:2] != [f"apple,{board}", f"apple,{soc}"]:
        raise ValueError(f"{path.name}: wrong board or SoC in {root}")
    check_profile(dt, path, board)
    node = dt.get_alias("gpu")
    if not node:
        raise ValueError(f"{path.name}: restore the GPU alias")
    node = dt.path_offset(node)
    compat = dt.getprop(node, "compatible").as_stringlist()
    if compat[0] != f"apple,agx-{soc}" or f"apple,agx-{gpu}" not in compat:
        raise ValueError(f"{path.name}: expected the {soc} / {gpu} GPU, got {compat}")
    check_sgx(dt, node, path, soc)
    clpc = dt.path_offset("/performance-controller")
    if "apple,clpc" not in dt.getprop(clpc, "compatible").as_stringlist():
        raise ValueError(f"{path.name}: restore the CLPC compatible")


def check(args):
    compose = runpy.run_path(str(args.composer))["compose"]
    listed = set(re.findall(r"^dtb-\$\(CONFIG_ARCH_APPLE\)\s*\+=\s*(\S+\.dtb)\b",
                            (DTS / "Makefile").read_text(), re.M))
    for soc, gpu, boards in FAMILY:
        for board in boards:
            stem = f"{soc}-{board}"
            trees = [args.dtb_dir / f"{stem}.dtb"]
            # Require the existing profile set even if a source disappears.
            # Also exercise any new profiles, including ones on other SoCs.
            variants = {src.with_suffix(".dtb").name for src in DTS.glob(f"{stem}-*.dts")}
            if board in FW27:
                variants.add(f"{stem}-fw27.dtb")
            trees.extend(args.dtb_dir / v for v in sorted(variants))
            for path in trees:
                try:
                    check_tree(path, soc, board, gpu, listed)
                except libfdt.FdtException as err:
                    raise ValueError(f"{path.name}: check DT nodes and properties ({err})") from err

            alias = args.dtb_dir / f"{stem}-fw27.dtb"
            if board == "j473" and trees[0].read_bytes() != alias.read_bytes():
                raise ValueError(f"{stem}: keep the compatibility alias identical to the base DTB")
            image, receipt = compose(args.aura, trees, args.uboot, args.commit)
            prefix = args.aura.read_bytes() + b"".join(p.read_bytes() for p in trees)
            if (not image.startswith(prefix) or
                    gzip.decompress(image[len(prefix):]) != args.uboot.read_bytes()):
                raise ValueError(f"{stem}: Stage 2 does not contain the original components")
            print(f"PASS {stem} {len(trees)} DTBs {receipt['sha256']}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dtb-dir", type=Path, required=True)
    parser.add_argument("--composer", type=Path, required=True)
    parser.add_argument("--aura", type=Path, required=True)
    parser.add_argument("--uboot", type=Path, required=True)
    parser.add_argument("--commit", required=True)
    try:
        check(parser.parse_args())
    except (OSError, ValueError) as error:
        sys.exit(f"Stage 2: {error}")
