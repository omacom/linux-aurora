#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Write the KUnit fixture headers of H14 programs.

Two forms, both from mil-hwx-compiler H14 HWX output:

  h14-fixture.py hwx NAME PROGRAM.hwx DESCRIPTION...
      The whole HWX and the four LOAD sections that h16-sections.py builds
      for it, as runs of nonzero bytes (four or more zero bytes end a run),
      in the form of ane_h14_add_fixture.h. --text-only zeroes every byte
      outside the load commands and the task stream (the constants), which
      no validator reads.

  h14-fixture.py streams GUARD NAME=PROGRAM.hwx...
      Only each program's task stream, as little-endian u32 words, and the
      buffer size the operation section binds to each BAR slot: a surface's
      allocation, the __DATA scratch's size, the __TEXT/__const size on the
      constants slot. Enough to run the DMA bound on its own.

The header goes to stdout.
"""

import argparse
import hashlib
import importlib.util
import pathlib
import struct
import sys

HERE = pathlib.Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location("h16_sections", HERE / "h16-sections.py")
sections = importlib.util.module_from_spec(spec)
spec.loader.exec_module(sections)
u32, u64, cstr = sections.u32, sections.u64, sections.cstr


def runs(data):
    """(offset, bytes) runs of nonzero bytes; four zero bytes end a run."""
    out, i, n = [], 0, len(data)
    while i < n:
        if not data[i]:
            i += 1
            continue
        start = end = i
        while i < n:
            if data[i]:
                end = i
                i += 1
            elif i - end > 3:
                break
            else:
                i += 1
        out.append((start, data[start:end + 1]))
    return out


def emit_runs(name, data):
    lines = ["static const struct ane_h16_sparse_run %s[] = {" % name]
    for off, chunk in runs(data):
        lines.append("\t{ %#x, %d, (const u8[]){" % (off, len(chunk)))
        for k in range(0, len(chunk), 12):
            lines.append("\t\t  " + " ".join("0x%02x," % b for b in chunk[k:k + 12]))
        lines.append("\t\t} },")
    lines.append("};")
    return lines


def emit_bytes(name, data):
    lines = ["static const u8 %s[] = {" % name]
    for k in range(0, len(data), 8):
        lines.append("\t" + " ".join("0x%02x," % b for b in data[k:k + 8]))
    lines.append("};")
    return lines


def text_and_slots(hwx):
    """The task stream and the size each bound BAR slot carries."""
    surfaces, (text_vm, text_size, text_off), kernel, scratch, desc, constants = \
        sections.parse(hwx)
    const_size, pos = 0, 32
    for _ in range(u32(hwx, 16)):
        cmd, size = u32(hwx, pos), u32(hwx, pos + 4)
        if cmd == 0x19 and cstr(hwx[pos + 8:pos + 24]) == "__TEXT":
            for i in range(u32(hwx, pos + 64)):
                at = pos + 72 + 80 * i
                if cstr(hwx[at:at + 16]) == "__const":
                    const_size = u64(hwx, at + 40)
        pos += size
    slots = {}
    _, _, refs, tasks = sections.build(hwx)
    for slot, _ in refs:
        base = u64(hwx, desc + 0x10 * (slot + 1))
        hit = [s["allocation"] for s in surfaces if s["vm"] == base]
        if hit:
            slots[slot] = hit[0]
        elif scratch and base == scratch[0]:
            slots[slot] = scratch[1]
        elif base == constants:
            slots[slot] = const_size
        else:
            raise sections.HwxError("slot %d binds nothing this fixture knows" % slot)
    return hwx[text_off:text_off + text_size], slots, tasks, text_off, text_size


def hwx_header(args):
    hwx = args.hwx.read_bytes()
    digest = hashlib.sha256(hwx).digest()
    secs, _, _, _ = sections.build(hwx)
    guard = "__ANE_%s_FIXTURE_H__" % args.name.upper()
    upper = args.name.upper()
    if args.text_only:
        _, _, _, text_off, text_size = text_and_slots(hwx)
        keep = bytearray(len(hwx))
        commands = 32 + u32(hwx, 20)
        keep[:commands] = hwx[:commands]
        keep[text_off:text_off + text_size] = hwx[text_off:text_off + text_size]
        hwx = bytes(keep)
    out = ["/* SPDX-License-Identifier: GPL-2.0-only OR MIT */", "#ifndef " + guard,
           "#define " + guard, "", "/*"]
    out += [(" * " + line).rstrip() for line in " ".join(args.description).split("\\n")]
    out += [" */", '#include "ane_h16_add128_fixture.h"', "",
            "#define %s_HWX_SIZE %d" % (upper, len(hwx))]
    if not args.text_only:
        out += emit_bytes("%s_hwx_sha256" % args.name, digest)
    out += [""] + emit_runs("%s_hwx_runs" % args.name, hwx)
    for kind, data in zip(("generic", "operation", "procedure", "properties"), secs):
        out += ["", "#define %s_%s_SIZE %#x" % (upper, kind.upper(), len(data))]
        out += emit_runs("%s_%s_runs" % (args.name, kind), data)
    out += ["", "#endif /* %s */" % guard]
    print("\n".join(out))


def streams_header(args):
    guard = "__ANE_%s_FIXTURE_H__" % args.guard.upper()
    out = ["/* SPDX-License-Identifier: GPL-2.0-only OR MIT */", "#ifndef " + guard,
           "#define " + guard, "", "/*"]
    out += [(" * " + line).rstrip() for line in " ".join(args.description).split("\\n")]
    out += [" */", "", "#include <linux/types.h>"]
    for item in args.programs:
        name, path = item.split("=", 1)
        hwx = pathlib.Path(path).read_bytes()
        text, slots, tasks, _, _ = text_and_slots(hwx)
        out += ["", "/* %s: %d task%s, HWX SHA-256 %s */" %
                (name, tasks, "s" if tasks > 1 else "", hashlib.sha256(hwx).hexdigest()[:16])]
        out += ["static const u32 %s_text[] = {" % name]
        words = struct.unpack("<%dI" % (len(text) // 4), text)
        for k in range(0, len(words), 6):
            out.append("\t" + " ".join("0x%08x," % w for w in words[k:k + 6]))
        out += ["};", "", "static const u64 %s_slots[][2] = {" % name]
        out += ["\t{ %d, %#x }," % kv for kv in sorted(slots.items())]
        out += ["};"]
    out += ["", "#endif /* %s */" % guard]
    print("\n".join(out))


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="form", required=True)
    one = sub.add_parser("hwx")
    one.add_argument("--text-only", action="store_true")
    one.add_argument("name")
    one.add_argument("hwx", type=pathlib.Path)
    one.add_argument("description", nargs="+", help="comment text; \\n breaks a line")
    many = sub.add_parser("streams")
    many.add_argument("guard")
    many.add_argument("--description", nargs="+", required=True)
    many.add_argument("programs", nargs="+", help="NAME=PROGRAM.hwx")
    args = parser.parse_args()
    try:
        (hwx_header if args.form == "hwx" else streams_header)(args)
    except sections.HwxError as e:
        print(f"FAIL: {e}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
