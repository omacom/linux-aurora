#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Check the macOS 27 AVE command layouts against drivers/media/platform/apple/ave/ave-command-facts.json.

The facts give, per macOS build and codec, the size of the Start and Process
commands the macOS driver builds and the words it reads or writes in them.
Each `.bytes` of ave_layout_26a428 and ave_layout_26b123 must be such a size.
AVE_LAYOUT_26A428_FIELDS is expanded for each build with that build's own
arguments (ARGS pins them: a build that stops or starts writing a field must
change ARGS too). Each offset the expansion selects must be a word of that
build: a word starts there, or a word of 8 bytes or more covers it. Where
ave-writer.c stores a field with ave_put16/32/64 (or the ave_start_ forms),
the macOS access must be at least that wide. Both codecs' Process commands
end in the same picture block, so each picture offset must sit at the same
place in it.

OPEN lists the offsets no macOS driver word shows, because the driver only
copies them in bulk from user space. The list must be exact.

Usage: tools/aurora-fwabi/ave-command-check.py
"""
import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
LAYOUT = 'drivers/media/platform/apple/ave/ave-layout.c'
WRITER = 'drivers/media/platform/apple/ave/ave-writer.c'
# The AVE_LAYOUT_26A428_FIELDS(rate_copy, hevc_low_delay, dyn_rc) arguments of each build.
ARGS = {'ave_layout_26a428': ('0x320c', '0xce4', '0'), 'ave_layout_26b123': ('0', '0', '1')}
FACTS = 'drivers/media/platform/apple/ave/ave-command-facts.json'
BUILDS = {'26A428': 'ave_layout_26a428', '26B123': 'ave_layout_26b123'}
CODECS = ('AVC', 'HEVC')
COMMANDS = ('Start', 'Process')
OPEN = {
    'AVC Start': {'codec'},
    'HEVC Start': {'codec', 'hevc_pad', 'hevc_compat_a', 'hevc_compat_b', 'hevc_width_ctb', 'hevc_height_ctb',
                   'hevc_dpb_minus1', 'hevc_vui'},
    'AVC Process': {'fps_int', 'limits', 'limit_bytes', 'limit_secs', 'force_key', 'extra', 'frame_buf', 'frame_size'},
    'HEVC Process': {'fps_int', 'limits', 'limit_bytes', 'limit_secs', 'force_key', 'extra'},
}


# Fields ave-writer.c stores wider than the macOS driver's access there: label -> {field: reason}. Must be exact.
_BYTE = 'ave_start_put32(); the macOS 27 driver stores only the low byte, and no macOS access covers the bytes above it'
NARROW = {
    'AVC Start': {'geometry_depth': _BYTE},
    'HEVC Start': {'geometry_depth': _BYTE, 'hevc_conf': _BYTE, 'hevc_refs': _BYTE,
                   'hevc_rc_9608': 'ave_start_put32() of 0 or 0x10000; the macOS 27 driver stores the three low '
                                   'bytes one by one, and no macOS access covers the top byte'},
    'HEVC Process': {'crop': 'ave_put32(); the macOS 27 driver stores the three low bytes one by one, and no macOS '
                             'access covers the top byte'},
}
# Offsets a build's arguments select that this build's macOS driver does not touch, with where they come from:
# (build, label) -> {field: source}. Must be exact.
TRACED = {
    ('26A428', 'HEVC Process'): {'low_delay': 'the hevc_low_delay argument: a macOS 27.2.1 trace on the M5 (J815), '
                                              'not the 26A428 driver'},
}


def fail(msg):
    raise AssertionError(msg)


def strip(text):
    return re.sub(r'/\*.*?\*/', ' ', text, flags=re.S)


def section(text, key):
    """The balanced braces after `.key = {`."""
    at = text.find(f'.{key} = {{')
    if at < 0:
        fail(f'{LAYOUT}: no .{key}')
    start = text.index('{', at)
    depth = 0
    for i in range(start, len(text)):
        depth += {'{': 1, '}': -1}.get(text[i], 0)
        if not depth:
            return text[start + 1:i]
    fail(f'{LAYOUT}: .{key} does not end')


def codec_body(text, n):
    m = re.search(rf'\[{n}\] = \{{', text)
    if not m:
        fail(f'{LAYOUT}: no codec {n}')
    return section('.x = {' + text[m.end():], 'x')


def offsets(body):
    """(name, offset) of every offset in one codec's initializer."""
    out = []
    for m in re.finditer(r'\.(\w+) = (\{[^{}]*\}|[^,{}]+(?:\([^()]*\))?)', body):
        name, value = m[1], m[2]
        if name == 'numerator':
            continue
        # AVE_SURFACE(offset, stride): the stride is no offset. A condition's other arm is 0 (not written).
        value = re.sub(r'(AVE_SURFACE\(\s*\w+),\s*\w+\)', r'\1)', value)
        inner = re.findall(r'\.(\w+) = (0x[0-9a-fA-F]+)\b', value)
        if value.startswith('{') and inner:
            out += [(f'{name}.{leaf}', int(x, 16)) for leaf, x in inner]
            continue
        found = [int(x, 16) for x in re.findall(r'\b0x[0-9a-fA-F]+\b', value)]
        out += [(name, x) for x in found]
    return out


def words(facts, build, key):
    entry = facts['builds'][build][key]
    if isinstance(entry, str):
        entry = facts['builds'][entry][key]
    return int(entry['size'], 16), {int(w[0], 16): w[1:] for w in entry['words']}


def known(acc, off, width=1):
    """A store of width bytes at off matches the macOS accesses: a macOS word starts at off, or a word of 8 bytes or
    more covers off; and either one macOS access holds the whole store, or every byte of it lies in macOS accesses
    that all stay inside it (a 32-bit store over four single-byte accesses counts, one spilling into the next word
    does not)."""
    spans = [(a, a + size) for a in range(off - 15, off + width) for size in acc.get(a, ())]
    if not any(a == off or (a <= off < e and e - a >= 8) for a, e in spans):
        return False
    if any(a <= off and off + width <= e for a, e in spans):
        return True
    touching = [(a, e) for a, e in spans if a < off + width and off < e]
    return (all(off <= a and e <= off + width for a, e in touching)
            and all(any(a <= x < e for a, e in touching) for x in range(off, off + width)))


def widths(writer):
    """field path (`l->path`) -> the widest store ave-writer.c makes to it."""
    seen = {}
    for w, path in re.findall(r'ave_(?:start_)?put(8|16|32|64)\(\s*cmd,\s*l->([\w.]+)\b(?!\s*[+\[])', writer):
        seen.setdefault(path, set()).add(int(w) // 8)
    return {path: max(ws) for path, ws in seen.items()}


def expand(fields, params, args):
    """The macro body with one build's arguments; a `(arg) ? off : 0` arm is resolved."""
    for p, a in zip(params, args):
        fields = re.sub(rf'\b{p}\b', a, fields)
    return re.sub(r'\(\s*(\w+)\s*\)\s*\?\s*(\w+)\s*:\s*0\b',
                  lambda m: m[2] if int(m[1], 0) else '0', fields)


def check(facts, text, writer=''):
    text = strip(text)
    m = re.search(r'#define AVE_LAYOUT_26A428_FIELDS\((.*?)\)(.*?)\n(?!.*\\\n)', text, re.S)
    if not m:
        fail(f'{LAYOUT}: no AVE_LAYOUT_26A428_FIELDS')
    params = [p.strip() for p in m[1].split(',')]
    fields = text[m.end(1):text.index('const struct ave_fw_layout ave_layout_26a428')]
    common = re.search(r'#define AVE_26A428_START_COMMON\((.*?)\)[ \t]*\\\n(.*?)(?=\n#define AVE_LAYOUT_26A428_FIELDS)', text, re.S)
    if common:
        cparam = common[1].strip()
        cbody = common[2]
        fields = re.sub(
            r'AVE_26A428_START_COMMON\(([^()]*)\)',
            lambda cm: re.sub(rf'\b{re.escape(cparam)}\b', cm[1].strip(), cbody),
            fields,
        )
    width = widths(strip(writer))
    expanded = {}
    n = 0
    for build, name in BUILDS.items():
        m = re.search(rf'struct ave_fw_layout {name} = \{{(.*?)\n\}};', text, re.S)
        if not m:
            fail(f'{LAYOUT}: no {name}')
        size = re.search(r'\.bytes = \{ \{ (\w+), (\w+) \}, \{ (\w+), (\w+) \} \}', m[1])
        call = re.search(r'AVE_LAYOUT_26A428_FIELDS\(([^()]*)\)', m[1])
        if not size or not call:
            fail(f'{name}: no .bytes or fields')
        args = tuple(a.strip() for a in call[1].split(','))
        if args != ARGS[name]:
            fail(f'{name}: AVE_LAYOUT_26A428_FIELDS{args}, the check expects {ARGS[name]}')
        expanded[build] = expand(fields, params, args)
        n += 1
        for i, (codec, command) in enumerate((c, k) for c in CODECS for k in COMMANDS):
            want, _ = words(facts, build, f'{codec} {command}')
            if int(size[i + 1], 16) != want:
                fail(f'{name}: {codec} {command} is {size[i + 1]} bytes, the macOS driver\'s is {want:#x}')
            n += 1
    if len(width) < 40:
        fail(f'{WRITER}: only {len(width)} field store widths read')
    proc = {}
    for command, key in zip(COMMANDS, ('start', 'process')):
        for i, codec in enumerate(CODECS):
            label = f'{codec} {command}'
            for build in BUILDS:
                got = offsets(codec_body(section(expanded[build], key), i))
                if len(got) < 15:
                    fail(f'{LAYOUT}: only {len(got)} {label} offsets read for {build}')
                if command == 'Process':
                    base = dict(got)['first_frame']
                    proc[build, codec] = {a: b - base for a, b in got if b >= base}
                limit, acc = words(facts, build, label)
                # the whole store, before any OPEN, NARROW or TRACED exemption
                over = [a for a, b in got if b + width.get(a, 1) > limit]
                if over:
                    fail(f'{label}: {over} past the end of the {build} command')
                bad = {a for a, b in got if not known(acc, b, width.get(a, 1))}
                narrow = NARROW.get(label, {})
                for a in narrow:
                    b = dict(got).get(a)
                    if b is None or not known(acc, b) or a not in bad:
                        fail(f'{label}: NARROW {a} is stale for {build}')
                bad -= narrow.keys()
                for a in TRACED.get((build, label), {}):
                    b = dict(got).get(a)
                    if b is None or known(acc, b):
                        fail(f'{label}: TRACED {a} is stale for {build}')
                    bad.discard(a)
                if bad - OPEN[label]:
                    fail(f'{label}: the {build} macOS driver has no word of the stored width at '
                         f'{sorted(bad - OPEN[label])}')
                present = {a for a, _ in got}
                if (OPEN[label] & present) - bad:
                    fail(f'{label}: {sorted((OPEN[label] & present) - bad)} is open but the {build} macOS driver has it')
                n += len(got) - sum(a in OPEN[label] for a, _ in got)
    for build in BUILDS:
        avc, hevc = proc[build, 'AVC'], proc[build, 'HEVC']
        for name in avc.keys() & hevc.keys():
            if avc[name] != hevc[name]:
                fail(f'{build} Process {name}: {avc[name]:#x} in the AVC picture block, {hevc[name]:#x} in the HEVC one')
            n += 1
    return n


def main():
    n = check(json.loads((ROOT / FACTS).read_text()), (ROOT / LAYOUT).read_text(), (ROOT / WRITER).read_text())
    print(f'PASS: {n} AVE command sizes and offsets match, {sum(map(len, OPEN.values()))} open')


if __name__ == '__main__':
    try:
        sys.exit(main())
    except AssertionError as e:
        sys.exit(f'FAIL: {e}')
