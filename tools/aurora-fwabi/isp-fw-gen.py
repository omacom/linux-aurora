#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Check the ISP driver's firmware interface against drivers/media/platform/apple/isp/isp-fw-facts.json.

The facts are computed from the restore images (see their comment): the
opcode the firmware gives each command, and the size of the set-file-load
command the macOS camera driver builds per release.

--check (the default) proves:
1. every opcode in the facts equals the driver's CISP_CMD_* define
   (KNOWN_DIFFERENCES lists the reviewed exceptions);
2. the driver's two set-file-load structs are 0x14 and 0x18 bytes, and it
   picks the 0x18 one from the release isp-cmd.c names (13.5) on;
3. every release in the facts that isp_read_fw_version() admits maps to a
   layout whose set-file-load size is the release's fact. A release it
   does not admit is listed: the driver fails closed there.

Usage: tools/aurora-fwabi/isp-fw-gen.py [--check] [--facts JSON] [--dir DIR]
"""
import argparse
import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
ISP = ROOT / 'drivers/media/platform/apple/isp'

# define: (the value the driver carries, why it differs from the firmware's number for that name)
KNOWN_DIFFERENCES = {
    'CISP_CMD_SET_DSID_CLR_REG_BASE': (0x3205, 'the driver sends the firmware\'s BC variant of this command '
                                       '(hardware-validated); the plain command is 0x3203 in every image'),
}


def load(path):
    facts = json.loads(Path(path).read_text())
    assert facts.get('kind') == 'isp', f"{path}: not an ISP facts file (kind {facts.get('kind')!r})"
    return facts


def enum_order(header):
    m = re.search(r'enum isp_firmware_version\s*\{(.*?)\};', header, re.S)
    assert m, 'enum isp_firmware_version not found'
    return re.findall(r'\b(ISP_FIRMWARE_V_\w+)\b', m[1])


def version_rules(source):
    """(major, minor, op, patch, enum) of each 'ver[0] == A && ver[1] == B && ver[2] <op> C' test of
    isp_read_fw_version() with the enum its branch returns."""
    m = re.search(r'isp_read_fw_version\(.*?\n\}\n', source, re.S)
    assert m, 'isp_read_fw_version() not found'
    out = []
    for t in re.finditer(r'ver\[0\]\s*==\s*(\d+)\s*&&\s*ver\[1\]\s*==\s*(\d+)\s*&&\s*ver\[2\]\s*(==|<=)\s*(\d+)\)'
                         r'(.*?)return\s+(ISP_FIRMWARE_V_\w+)', m[0], re.S):
        out.append((int(t[1]), int(t[2]), t[3], int(t[4]), t[6]))
    assert out, 'no version tests in isp_read_fw_version()'
    return out


def admitted(rules, release):
    v = [int(x) for x in release.split('.')] + [0] * (3 - release.count('.') - 1)
    for a, b, op, c, e in rules:
        if v[0] == a and v[1] == b and (v[2] == c if op == '==' else v[2] <= c):
            return e
    return None


def check(facts, d):
    header = (d / 'isp-cmd.h').read_text()
    errors, notes = [], []
    defines = {m[1]: int(m[2], 16) for m in re.finditer(r'#define\s+(CISP_CMD_\w+)\s+(0x[0-9a-fA-F]+)', header)}
    for name, op in facts['opcodes'].items():
        op = int(op, 16)
        if name not in defines:
            errors.append(f'{name}: not defined in isp-cmd.h')
        elif name in KNOWN_DIFFERENCES:
            want = KNOWN_DIFFERENCES[name][0]
            if defines[name] != want:
                errors.append(f'{name}: {defines[name]:#x} is not the reviewed {want:#x} (firmware {op:#x})')
        elif defines[name] != op:
            errors.append(f'{name}: driver {defines[name]:#x} != firmware {op:#x}')
    sizes = {m[1]: int(m[2], 16) for m in
             re.finditer(r'static_assert\(sizeof\(struct (cmd_ch_set_file_load\w*)\)\s*==\s*(0x[0-9a-fA-F]+)\)', header)}
    small, big = sizes.get('cmd_ch_set_file_load'), sizes.get('cmd_ch_set_file_load64')
    if (small, big) != (0x14, 0x18):
        errors.append(f'set-file-load structs are {small and hex(small)} / {big and hex(big)}, not 0x14 / 0x18')
    m = re.search(r'fw_compat\s*>=\s*(ISP_FIRMWARE_V_\w+)\)\s*\{\s*struct cmd_ch_set_file_load64',
                  (d / 'isp-cmd.c').read_text())
    order = enum_order((d / 'isp-drv.h').read_text())
    if not m or m[1] not in order:
        return errors + ['isp-cmd.c: the set-file-load layout switch (fw_compat >= ISP_FIRMWARE_V_...) not found'], notes
    switch = order.index(m[1])
    rules = version_rules((d / 'isp-drv.c').read_text())
    for r in facts['set_file_load']:
        e = admitted(rules, r['release'])
        if e is None:
            notes.append(f"{r['release']} ({r['build']}): not admitted by isp_read_fw_version(); "
                         f"computed size {r['size']:#x}")
            continue
        drv = 0x18 if order.index(e) >= switch else 0x14
        if drv != r['size']:
            errors.append(f"{r['release']} ({r['build']}): the driver maps it to {e} and sends {drv:#x}; "
                          f"the release's camera driver sends {r['size']:#x}")
    return errors, notes


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--facts', default=ISP / 'isp-fw-facts.json')
    ap.add_argument('--dir', default=ISP, type=Path)
    ap.add_argument('--check', action='store_true', help='check the driver (the default)')
    a = ap.parse_args()
    facts = load(a.facts)
    errors, notes = check(facts, a.dir)
    for n in notes:
        print('NOTE', n)
    for e in errors:
        print('MISMATCH', e)
    print(f"{len(facts['opcodes'])} opcodes, {len(facts['set_file_load'])} releases: "
          f"{'equal' if not errors else f'{len(errors)} mismatches'}")
    return 1 if errors else 0


if __name__ == '__main__':
    sys.exit(main())
