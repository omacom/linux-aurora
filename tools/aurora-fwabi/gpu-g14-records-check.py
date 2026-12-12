#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Check the G14G 27.2 compute and render stream records in drivers/gpu/drm/asahi/g14_v27_2_abi.rs
and g14_v27_2_render.rs against drivers/gpu/drm/asahi/gpu-g14-stream-records.json.

The facts list, per build, the StartCompute, Timestamp and FinishCompute
records and the StartVertex/FinalizeVertex and StartFragment/FinalizeFragment
records the macOS GPU driver writes into its streams: the opcode at +0,
how far it advances its stream cursor past the record, and the fields it
stores to. For every build with facts this check proves:

  OPCODES      START_COMPUTE, TIMESTAMP, FINISH_COMPUTE and STREAM_END equal
               the words the driver stores at +0, and TIMESTAMP |
               TIMESTAMP_START equals the Timestamp word with its start flag
  SIZES        START_COMPUTE_BYTES, TIMESTAMP_BYTES, FINISH_COMPUTE_BYTES and
               WORD_OP_BYTES (the end word) equal the cursor advance, and each
               record's last field ends there
  FIELDS       each StartCompute word constant (G14G, no start shift) is a
               builder field of its width: a field starts there, or an
               8-byte word sits in either half of a 16-byte store
  LITERALS     every literal-offset write encode_compute makes into the
               Timestamp and FinishCompute records (`at + 0x..`,
               `finish + 0x..`) passes the same field test
  RENDER       encode_vertex and encode_fragment store the macOS opcodes at
               +0 of their Start and Finalize records, RENDER_G14G start_bytes
               and FINALIZE_VERTEX_RECORD / FINALIZE_FRAGMENT_RECORD equal the
               cursor advances, and every literal-offset write into a Start
               record (`0x..`, `sv(0x..)?`, `sf(0x..)?`; G14G has no start
               shift) or a Finalize record (`fin + 0x..`) passes the field test;
               the render timestamp_op stores both Timestamp words and its
               `at + 0x..` writes pass the field test
  G14X         for a G14X build (StartCompute and FinishCompute records
               only): START_COMPUTE and FINISH_COMPUTE equal its opcodes,
               START_COMPUTE_BYTES + COMPUTE_G14X.start_shift and
               FINISH_COMPUTE_BYTES equal its advances, each shifted
               StartCompute word (FIELDS but the pointee and parameters
               pointers, which only the G14G layout writes) is a field at its
               offset + start_shift, START_REGISTERS and START_EVENT_SLOT_G14X
               are fields at their own offsets, and the FinishCompute literal
               writes pass the field test

Usage: tools/aurora-fwabi/gpu-g14-records-check.py [--facts JSON] [--source FILE] [--render FILE]
"""
import argparse
import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SOURCE = ROOT / 'drivers/gpu/drm/asahi/g14_v27_2_abi.rs'
RENDER_SOURCE = ROOT / 'drivers/gpu/drm/asahi/g14_v27_2_render.rs'
FACTS = ROOT / 'drivers/gpu/drm/asahi/gpu-g14-stream-records.json'
ENCODER = 'encode_compute'
OPCODES = [('START_COMPUTE', 'start_compute'), ('TIMESTAMP', 'timestamp'),
           ('FINISH_COMPUTE', 'finish_compute'), ('STREAM_END', 'stream_end')]
SIZES = [('START_COMPUTE_BYTES', 'start_compute'), ('TIMESTAMP_BYTES', 'timestamp'),
         ('FINISH_COMPUTE_BYTES', 'finish_compute'), ('WORD_OP_BYTES', 'stream_end')]
START_FLAG = 'TIMESTAMP_START'
RENDER_TIMESTAMP = 'timestamp_op'
# (record, constant, width): the G14G StartCompute words encode_compute writes.
FIELDS = [
    ('start_compute', 'START_POINTEE', 8),
    ('start_compute', 'START_PARAMETERS', 8),
    ('start_compute', 'START_STATE', 8),
    ('start_compute', 'START_QUEUE', 8),
    ('start_compute', 'START_CONTEXT', 4),
    ('start_compute', 'START_UNK_28', 4),
    ('start_compute', 'START_SLOT', 4),
    ('start_compute', 'START_JOB_PARAMETERS2', 8),
    ('start_compute', 'START_FLAG', 8),
    ('start_compute', 'START_SEQUENCE', 8),
]
# G14X: the layout whose start_shift moves FIELDS, the FIELDS it does not write (G14G parameter setup) and the
# (record, constant, width) words it writes at their own offsets.
G14X_LAYOUT = 'COMPUTE_G14X'
G14X_SKIP = ('START_POINTEE', 'START_PARAMETERS')
G14X_FIELDS = [('start_compute', 'START_REGISTERS', 8), ('start_compute', 'START_EVENT_SLOT_G14X', 4)]
# encode_compute's record base variable -> record.
LITERAL_BASES = {'at': 'timestamp', 'finish': 'finish_compute'}
# render encoder -> (RENDER_G14G member, start record, finalize record, start helper, finalize size constant)
RENDER = [
    ('encode_vertex', 'vertex', 'start_vertex', 'finalize_vertex', 'sv', 'FINALIZE_VERTEX_RECORD'),
    ('encode_fragment', 'fragment', 'start_fragment', 'finalize_fragment', 'sf', 'FINALIZE_FRAGMENT_RECORD'),
]
RENDER_LAYOUT = 'RENDER_G14G'
# START_FLAG (`1 << 31`) is checked but is not an inventory row.
BINDINGS = sorted({('g14_v27_2_abi.rs', s) for s, _ in OPCODES + SIZES} |
                  {('g14_v27_2_abi.rs', f[1]) for f in FIELDS + G14X_FIELDS} |
                  {('g14_v27_2_abi.rs', r[5]) for r in RENDER})


def consts(text):
    """{name: value} of `const NAME: usize|u32 = <int>|1 << <int>;` lines."""
    out = {}
    for m in re.finditer(r'^\s*(?:pub\(crate\) )?const (\w+): (?:usize|u32) = '
                         r'(?:(0x[0-9a-fA-F_]+|\d[\d_]*)|1 << (\d+));', text, re.M):
        out[m.group(1)] = int(m.group(2).replace('_', ''), 0) if m.group(2) else 1 << int(m.group(3))
    return out


def num(v):
    """A facts number: an int or a hex string."""
    return v if isinstance(v, int) else int(v, 16)


def fn_body(text, name):
    m = re.search(r'\bfn ' + re.escape(name) + r'\s*\(', text)
    if not m:
        return None
    i = text.index('{', text.index(')', m.end()))
    depth = 0
    for j in range(i, len(text)):
        depth += {'{': 1, '}': -1}.get(text[j], 0)
        if depth == 0:
            return text[i:j + 1]
    return None


def literal_writes(body):
    """(record, offset, width) of each `put32/put64(stream, <base>[ + 0x..], ..)` with a known base."""
    out = []
    for m in re.finditer(r'put(32|64)\(\s*stream,\s*(\w+)(?:\s*\+\s*(0x[0-9a-fA-F]+))?\s*,', body):
        if m.group(2) in LITERAL_BASES:
            out.append((LITERAL_BASES[m.group(2)], int(m.group(3), 16) if m.group(3) else 0, int(m.group(1)) // 8))
    return out


def render_writes(body, helper):
    """(opcodes, writes): opcodes {'start'|'finalize': value} from `put32(s, 0|fin, N)`;
    writes [('start'|'finalize', offset, width)] of literal-offset puts and byte stores."""
    ops, out = {}, []
    for m in re.finditer(r'put32\(s,\s*(0|fin),\s*(0x[0-9a-fA-F_]+|\d+)\)', body):
        ops['start' if m.group(1) == '0' else 'finalize'] = int(m.group(2).replace('_', ''), 0)
    for m in re.finditer(r'put(32|64)\(s,\s*(?:(0x[0-9a-fA-F]+)|' + helper +
                         r'\((0x[0-9a-fA-F]+)\)\?|fin\s*\+\s*(0x[0-9a-fA-F]+))\s*,', body):
        rec = 'finalize' if m.group(4) else 'start'
        out.append((rec, int(m.group(2) or m.group(3) or m.group(4), 16), int(m.group(1)) // 8))
    for m in re.finditer(r's\[fin\s*\+\s*(0x[0-9a-fA-F]+)\]\s*=', body):
        out.append(('finalize', int(m.group(1), 16), 1))
    return ops, out


def start_bytes(abi, member):
    """RENDER_G14G.<member>.start_bytes, or None."""
    body = re.search(r'const ' + RENDER_LAYOUT + r': RenderLayout = RenderLayout \{(.*?)\n\};', abi, re.S)
    m = body and re.search(r'\b' + member + r': RenderCommand \{[^}]*?start_bytes: (0x[0-9a-fA-F_]+|\d+),', body.group(1))
    return int(m.group(1).replace('_', ''), 0) if m else None


def is_field(fields, off, width):
    """A field starts at off and holds width bytes, or an 8-byte word fills one half of a 16-byte store."""
    if any(o == off and z >= width for o, z in fields):
        return True
    return width <= 8 and any(z == 16 and off in (o, o + 8) for o, z in fields)


def render_timestamp(body):
    """((start word, word), [('timestamp', offset, width)]) of timestamp_op."""
    m = re.search(r'put32\(\s*s,\s*at,\s*if start \{\s*(0x[0-9a-fA-F_]+|\d+)\s*\} else \{\s*(0x[0-9a-fA-F_]+|\d+)\s*\}', body)
    words = tuple(int(x.replace('_', ''), 0) for x in m.groups()) if m else None
    writes = [('timestamp', int(w.group(2), 16), int(w.group(1)) // 8) for w in
              re.finditer(r'put(32|64)\(\s*s,\s*at\s*\+\s*(0x[0-9a-fA-F]+)\s*,', body)]
    return words, writes


def check_render(abi, render, build, where, fields, errs):
    rec, c = build['records'], consts(abi)
    body = fn_body(render, RENDER_TIMESTAMP)
    if body is None:
        errs.append(f'{RENDER_TIMESTAMP} not found in {RENDER_SOURCE.name}')
    else:
        words, writes = render_timestamp(body)
        want = (num(rec['timestamp']['start_opcode']), num(rec['timestamp']['opcode']))
        if words != want:
            errs.append(f'{RENDER_TIMESTAMP} stores {words and tuple(map(hex, words))}, but the {where} driver stores {tuple(map(hex, want))} (start, plain)')
        if not writes:
            errs.append(f'{RENDER_TIMESTAMP}: no literal-offset writes found')
        for _, off, width in writes:
            if not is_field(fields['timestamp'], off, width):
                errs.append(f'{RENDER_TIMESTAMP} writes timestamp +{off:#x} ({width} bytes), not a field the {where} driver stores')
    for enc, member, start, final, helper, size in RENDER:
        body = fn_body(render, enc)
        if body is None:
            errs.append(f'{enc} not found in {RENDER_SOURCE.name}')
            continue
        if start not in rec or final not in rec:
            errs.append(f'facts {where}: no {start}/{final} records')
            continue
        ops, writes = render_writes(body, helper)
        for r, kind in ((start, 'start'), (final, 'finalize')):
            if ops.get(kind) != num(rec[r]['opcode']):
                errs.append(f'{enc} stores opcode {ops.get(kind)} for {r}, but the {where} driver stores {rec[r]["opcode"]}')
            end = max(o + z for o, z in fields[r])
            if end != int(rec[r]['advance'], 16):
                errs.append(f'facts {where}: {r} fields end at {end:#x}, not at the advance {rec[r]["advance"]}')
        sb, adv = start_bytes(abi, member), int(rec[start]['advance'], 16)
        if sb != adv:
            errs.append(f'{RENDER_LAYOUT}.{member}.start_bytes = {sb if sb is None else hex(sb)}, but the {where} driver advances {adv:#x} past {start}')
        v, adv = c.get(size), int(rec[final]['advance'], 16)
        if v != adv:
            errs.append(f'{size} = {v if v is None else hex(v)}, but the {where} driver advances its stream {adv:#x} past {final}')
        if not writes:
            errs.append(f'{enc}: no literal-offset record writes found')
        for kind, off, width in writes:
            r = start if kind == 'start' else final
            if not is_field(fields[r], off, width):
                errs.append(f'{enc} writes {r} +{off:#x} ({width} bytes), not a field the {where} driver stores')


def start_shift(text):
    """COMPUTE_G14X.start_shift, or None."""
    body = re.search(r'const ' + G14X_LAYOUT + r': ComputeLayout = ComputeLayout \{(.*?)\n\};', text, re.S)
    m = body and re.search(r'\bstart_shift: (0x[0-9a-fA-F_]+|\d+),', body.group(1))
    return int(m.group(1).replace('_', ''), 0) if m else None


def check_g14x(text, build, where, fields, lits, errs):
    rec, c = build['records'], consts(text)
    shift = start_shift(text)
    if shift is None:
        errs.append(f'{G14X_LAYOUT}.start_shift not found in {SOURCE.name}')
        return
    for sym, r in OPCODES[:1] + OPCODES[2:3]:
        if c.get(sym) != num(rec[r]['opcode']):
            errs.append(f'{sym} = {c.get(sym)}, but the {where} driver stores {num(rec[r]["opcode"]):#x} at +0 of {r}')
    for sym, r, add in (('START_COMPUTE_BYTES', 'start_compute', shift), ('FINISH_COMPUTE_BYTES', 'finish_compute', 0)):
        adv = int(rec[r]['advance'], 16)
        if c.get(sym) is None or c[sym] + add != adv:
            errs.append(f'{sym} + {add:#x} = {c.get(sym)}, but the {where} driver advances its stream {adv:#x} past {r}')
        if max(o + z for o, z in fields[r]) != adv:
            errs.append(f'facts {where}: {r} fields end at {max(o + z for o, z in fields[r]):#x}, not at the advance {adv:#x}')
    words = [(r, sym, w, shift) for r, sym, w in FIELDS if sym not in G14X_SKIP] + [(r, sym, w, 0) for r, sym, w in G14X_FIELDS]
    for r, sym, width, add in words:
        v = c.get(sym)
        if v is None:
            errs.append(f'{sym}: not an integer constant in {SOURCE.name}')
        elif not is_field(fields[r], v + add, width):
            errs.append(f'{sym} + {add:#x} = {v + add:#x} ({width} bytes) is not a field the {where} driver stores in {r}')
    for r, off, width in lits:
        if r in fields and not is_field(fields[r], off, width):
            errs.append(f'{ENCODER} writes {r} +{off:#x} ({width} bytes), not a field the {where} driver stores')


def check(text, facts, render=None):
    errs = []
    c = consts(text)
    body = fn_body(text, ENCODER)
    if body is None:
        return [f'{ENCODER} not found in {SOURCE.name}']
    lits = literal_writes(body)
    if not lits:
        errs.append(f'{ENCODER}: no Timestamp/FinishCompute literal writes found')
    for build in facts['builds']:
        where = f'{build["build"]} {build["gpu"]}'
        rec = build['records']
        fields = {k: [(int(o, 16), z) for o, z in v['fields']] for k, v in rec.items()}
        if build['gpu'] == 'G14X':
            check_g14x(text, build, where, fields, lits, errs)
            continue
        def val(sym):
            if sym not in c:
                errs.append(f'{sym}: not an integer constant in {SOURCE.name}')
            return c.get(sym)
        for sym, r in OPCODES:
            v = val(sym)
            if v is not None and v != num(rec[r]['opcode']):
                errs.append(f'{sym} = {v:#x}, but the {where} driver stores {num(rec[r]["opcode"]):#x} at +0 of {r}')
        flag, ts = val(START_FLAG), c.get('TIMESTAMP')
        if flag is not None and ts is not None and ts | flag != num(rec['timestamp']['start_opcode']):
            errs.append(f'TIMESTAMP | {START_FLAG} = {ts | flag:#x}, but the {where} driver stores '
                        f'{num(rec["timestamp"]["start_opcode"]):#x} for a start Timestamp')
        for sym, r in SIZES:
            v, adv = val(sym), int(rec[r]['advance'], 16)
            if v is not None and v != adv:
                errs.append(f'{sym} = {v:#x}, but the {where} driver advances its stream {adv:#x} past {r}')
            end = max(o + z for o, z in fields[r])
            if end != adv:
                errs.append(f'facts {where}: {r} fields end at {end:#x}, not at the advance {adv:#x}')
        for r, sym, width in FIELDS:
            v = val(sym)
            if v is not None and not is_field(fields[r], v, width):
                errs.append(f'{sym} = {v:#x} ({width} bytes) is not a field the {where} driver stores in {r}')
        for r, off, width in lits:
            if not is_field(fields[r], off, width):
                errs.append(f'{ENCODER} writes {r} +{off:#x} ({width} bytes), not a field the {where} driver stores')
        if render is not None:
            check_render(text, render, build, where, fields, errs)
    return errs


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--facts', type=Path, default=FACTS)
    ap.add_argument('--source', type=Path, default=SOURCE)
    ap.add_argument('--render', type=Path, default=RENDER_SOURCE)
    a = ap.parse_args()
    text, render = a.source.read_text(), a.render.read_text()
    errs = check(text, json.loads(a.facts.read_text()), render)
    for e in errs:
        print(f'FAIL: {e}')
    if errs:
        return 1
    lits = literal_writes(fn_body(text, ENCODER))
    rw = sum(len(render_writes(fn_body(render, r[0]), r[4])[1]) for r in RENDER)
    rw += len(render_timestamp(fn_body(render, RENDER_TIMESTAMP))[1])
    print(f'PASS: {len(OPCODES) + 1} opcode words, {len(SIZES)} record sizes, {len(FIELDS)} StartCompute words and '
          f'{len(lits)} Timestamp/FinishCompute literal writes match the builder records; '
          f'G14X: {len(FIELDS) - len(G14X_SKIP)} shifted and {len(G14X_FIELDS)} own StartCompute words; '
          f'render: {2 * len(RENDER) + 2} opcode words, {2 * len(RENDER)} record sizes and {rw} literal writes match')
    return 0


if __name__ == '__main__':
    sys.exit(main())
