#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Check the per-version (#[ver]) fields of the classic GPU firmware structs against the firmware facts.

The classic asahi driver (drivers/gpu/drm/asahi/fw/) defines each firmware struct once, with
#[ver(...)] conditions on the fields that exist only for some GPU generations (G) and firmware
versions (V). rust/macros/versions.rs lists the order of both and the (G, V) combinations the
driver instantiates. drivers/gpu/drm/asahi/gpu-ver-fields.json gives, for each combination and
each covered struct, the offsets and widths of every load and store made to the object by the
macOS side of that firmware release: the AGX kext of the release's restore-image kernelcache
(objects it builds or resets) or the ARM GPU firmware of the same restore image (objects it reads,
e.g. each microsequence op through the interpreter's op pointer, each Run* work command and the
objects its pointers lead to, the device-control messages per case of the firmware's dispatch).
Kind 'ptr' marks a load whose value the firmware then uses as the base of further accesses. A
'size' is the stride of the firmware ring that carries the object (one message per entry).

For each struct in STRUCTS this check computes its layout per combination from the Rust
definition (repr(C), the packed(1) pointer and U32/U64 types, Pad<N>, Array<N, T> with literal,
const, version-dependent const (`NAME::ver`) or constant-expression N, [T; N], nested and tuple
structs, repr(u32) enums, repr(C, u32) tagged enums (a u32 tag, then the variant payloads; a
variant's discriminant is its index among the variants present in that combination); op headers
are u32; a struct name resolves in its own file first) and proves:

  FIT       every access lands on the start of a field of that combination's layout and is no
            wider than the field, or covers whole consecutive fields exactly (a paired access), or
            lies inside one opaque byte array, or reads the high word of an 8-byte field; a 'ptr'
            access must be 8 bytes at the start of a GPU pointer field (or inside an opaque byte
            array); for a tagged enum, the accesses of each firmware case must fit the variant whose
            discriminant is the case number (cases past the last variant are not compared); a
            'size' must equal the layout size; an access
            that starts inside a field listed in UNMATCHED (with the reason) may miss, and is then
            not used as evidence;
  GATES     every #[ver] field of the struct and of the structs embedded in it (also every #[ver]
            variant and variant field of a tagged enum, and every arm of a version-dependent const
            those fields name) is either needed by the facts (in some combination, flipping its
            condition makes an access or a size miss; flipping a const arm makes the other arm's
            value apply where this one did, and this one's where it did not) or listed in
            UNEVIDENCED with its reason; a listed field that the facts need fails. A field name
            that repeats (one arm per version) is `name#k`, the k-th of that name.

BINDINGS are the source files whose every #[ver] is a field gate of a struct in STRUCTS or of a
struct embedded in one, and the DRIVER_FILES whose every #[ver] gates the code that fills such a field,
under the field's own condition: their inventory row (`#[ver(`) is proven by this check.

Usage: tools/aurora-fwabi/gpu-ver-layout-check.py [--facts JSON] [--root DIR]
"""
import argparse
import functools
import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
FACTS = 'drivers/gpu/drm/asahi/gpu-ver-fields.json'
FW = 'drivers/gpu/drm/asahi/fw'
MACRO = 'rust/macros/versions.rs'
# Driver files outside fw/ that define types the firmware structs embed (EventValue).
EXTRA = ['drivers/gpu/drm/asahi/event.rs', 'drivers/gpu/drm/asahi/g17/fw/initdata.rs']

# Covered object (facts key: `module::Struct`, or the bare struct name in its own module) -> its
# source under drivers/gpu/drm/asahi.
STRUCTS = {
    'QueueInfo': 'fw/workqueue.rs',
    'initdata::HwDataA': 'fw/initdata.rs',
    'initdata::HwDataB': 'fw/initdata.rs',
    'initdata::Globals': 'fw/initdata.rs',
    'initdata::RuntimePointers': 'fw/initdata.rs',
    'initdata::GpuGlobalStatsFrag': 'fw/initdata.rs',
    'initdata::InitData': 'fw/initdata.rs',
    'microseq::Timestamp': 'fw/microseq.rs',
    'microseq::StartVertex': 'fw/microseq.rs',
    'microseq::FinalizeVertex': 'fw/microseq.rs',
    'microseq::StartFragment': 'fw/microseq.rs',
    'microseq::FinalizeFragment': 'fw/microseq.rs',
    'microseq::StartCompute': 'fw/microseq.rs',
    'microseq::FinalizeCompute': 'fw/microseq.rs',
    'vertex::RunVertex': 'fw/vertex.rs',
    'vertex::JobParameters1': 'fw/vertex.rs',
    'vertex::TilingParameters': 'fw/vertex.rs',
    'fragment::RunFragment': 'fw/fragment.rs',
    'fragment::JobParameters1': 'fw/fragment.rs',
    'fragment::JobParameters2': 'fw/fragment.rs',
    'compute::RunCompute': 'fw/compute.rs',
    'compute::JobParameters1': 'fw/compute.rs',
    'compute::JobParameters2': 'fw/compute.rs',
    'buffer::Info': 'fw/buffer.rs',
    'buffer::Scene': 'fw/buffer.rs',
    'event::Notifier': 'fw/event.rs',
    'channels::DeviceControlMsg': 'fw/channels.rs',
    'channels::RunWorkQueueMsg': 'fw/channels.rs',
    'channels::StatsMsg': 'fw/channels.rs',
}
# Driver files that only fill covered structs (under drivers/gpu/drm/asahi): each #[ver] there gates `<field>: ...`
# under the condition of a covered field of that name, or starts a line listed here that the firmware never sees.
DRIVER_FILES = {
    'buffer.rs': (),
    'fw/buffer.rs': (),      # also the driver's own Scene, which owns the pages the raw one points to
    'workqueue.rs': ('let preempt_auto = true;', 'let preempt_auto = false;'),
}
# Gated fields no access needs, with the reason: struct -> {field: reason}.
UNEVIDENCED = {
    'QueueInfo': {
        'unk_b0': 'last field: it changes only the struct size, and the kext neither touches it nor '
                  'sizes the object by itself (the clear covers the whole channel block)',
    },
    'FinalizeCompute': {
        'unk_79': 'last field (V >= V13_0B4): it changes only the op size; no firmware access '
                  'lies in it',
    },
    'RunVertex': {
        f: 'trailing (V >= V13_0B4): it changes only the command size; the firmware accesses end at '
           '0x594 (0x880 on G14X), before it'
        for f in ('unk_ts', 'unk_5dd_8')
    },
    'RunCompute': {
        'unk_flag': 'accessed as 4 bytes at 0x305 (0x865 on G14X), but with the gate flipped that '
                    'access lies inside the opaque unk_pad array, so it fits either way; V12 '
                    'accesses end at 0x2d1, before it',
        'unk_pad': 'last field (V >= V13_0B4): it changes only the command size; the firmware '
                   'accesses end at 0x309 (0x869 on G14X), before it',
    },
    'Scene': {
        f: 'trailing pad (G < G14X): it changes only the object size; the firmware accesses end at 0x38 (0x30 on V12), '
           'before it'
        for f in ('unk_30', 'unk_38')
    },
    'NotifierState': {
        'unk_a8_g14_0': 'trailing Pad<4> (G >= G14, V < V13_0B4): it changes only the object size; '
                        'the firmware accesses end at 0xbc, before it',
        'unk_buf': 'last field (V >= V13_0B4): it changes only the object size; the firmware '
                   'accesses end at 0xa8, before it',
    },
    'Globals': {
        f: 'trailing (V >= V13_0B4): it changes only the object size; the accesses end before it'
        for f in ('unk_11d40', 'unk_11edc', 'unk_11ee0', 'unk_11efc', 'unk_11f00')
    },
    'HwDataB': {
        **{f: 'trailing: it changes only the object size; the accesses end at 0x1794, before it'
           for f in ('unk_c3c_0', 'unk_c3c_8', 'unk_c3c_18', 'unk_c3c')},
        **{f: 'one u32 among u32 words: the accesses after it are whole words or opaque bytes, so they fit with or '
              'without it' for f in ('unk_b38_0', 'unk_b38_4', 'unk_b38_8')},
        'unk_b6c': 'opaque bytes between others: the accesses in it fit the opaque bytes after it too',
    },
    'HwDataA': {
        'unk_3ce0_0': 'one u32 among u32 words: the accesses after it are whole words or opaque bytes, so they fit '
                      'with or without it',
        'unk_3d34_0': 'opaque bytes before more opaque bytes: the accesses there fit with or without it',
    },
    'GpuStatsFrag': {
        'unk1_0': 'opaque bytes: without it the G14X accesses after it (cur_stamp_id at 0xa18 and the unk3 array) lie in '
                  'the opaque unk3 array, so they fit either way',
    },
    'InitData': {
        f: 'only the 27.2 firmware has it (or lacks it), and no combination here is 27.2'
        for f in ('host_mapped_fw_allocations#1', 'unk_ac', 'unk_b0', 'unk_b4', 'unk_b8', 'status_record', 'control',
                  'power', 'extra')
    },
}
# Accesses that do not fit the Rust split of a region, with the reason (they are not evidence):
# object -> {field: reason}. A listed field excuses the accesses that start inside it and do not fit
# (in any combination); accesses there that fit stay evidence. A listed field must excuse one.
UNMATCHED = {
    'initdata::HwDataA': {
        **{f: 'a paired store covers the end of one opaque or unnamed region and the start of the next field'
           for f in ('unk_900', 'avg_power_filter_tc_ms', 'avg_power_filter_tc_clks', 'unk_d54', 'unk_d54_4',
                     'unk_e10_0.unk_c8')},
        'unk_e2c': 'a Pad: macOS writes it, the driver leaves it zero',
        **{f: 'macOS 13.5 (G13, G14) splits the 24 bytes at 0xbec as one u32, then two 8-byte words; Rust declares '
              'two 8-byte words, then two u32'
           for f in ('unk_ba0', 'unk_ba8')},
    },
    'initdata::HwDataB': {
        **{f: 'a Pad: macOS writes it, the driver leaves it zero'
           for f in ('pad_40', 'pad_1c8', 'pad_498', 'pad_4b0', 'unk_9f4_0', 'pad_ad4', 'pad_afc')},
        'pad_ac4': 'a paired store covers its second half and the next field',
        'unk_b0c': 'a paired store covers it and the start of the opaque bytes after it',
    },
    'initdata::Globals': {
        'unk_118dc': 'a 16-byte load covers it and the start of the opaque bytes after it',
    },
    'initdata::RuntimePointers': {
        **{f: 'a Pad: macOS or the firmware uses it as scratch, the driver leaves it zero'
           for f in ('__pad1', 'gpu_scratch.unkpad_6a88', 'gpu_scratch.pad_6b00', 'gpu_scratch.pad_6b3c')},
        'gpu_scratch.unk_6b38': 'an unaligned 16-byte clear starts one byte into it and runs on into the Pad after it',
    },
    'microseq::FinalizeVertex': {
        f: 'the firmware loads the 32 bytes at 0x4c..0x6c as four 8-byte words (0x4c, 0x54, 0x5c, '
           '0x64); Rust splits 0x48..0x6c into U64 and u32 fields on other boundaries (the last word, '
           '0x64, happens to cover unk_64 and unk_68 and is kept)'
        for f in ('unk_48', 'unk_54', 'unk_58')
    },
    'vertex::JobParameters1': {
        'unk_118': 'the firmware loads 8 bytes at unk_118 (0x118 on G13, 0xd0 on G14); Rust declares '
                   'it as u32 followed by padding',
    },
    'buffer::Info': {
        'unk_8c': 'the kext stores 8 bytes at 0x8c (0x88 on G13 and G14 13.5); Rust declares unk_8c as u32, followed '
                  'by the opaque unk_90 array',
    },
    'compute::JobParameters1': {
        'iogpu_unk_40': 'the firmware loads 8 bytes at 0x60; Rust declares iogpu_unk_40 as u32 '
                        'followed by padding',
    },
    'channels::DeviceControlMsg': {
        'RecoverChannel.work_queue': 'the 12.x firmware (V12_3, V12_4) loads the work-queue pointer of '
                                     'this message at 0xc and the 13.5 firmware at 0x8; Rust declares it '
                                     'at 0x8 for every version (the driver never sends this message)',
    },
    'compute::JobParameters2': {
        'unk_0_0': 'the firmware stores 8 bytes at 0x0 (V >= V13_0B4); Rust splits them into '
                   'unk_0_0 (u32) and the start of the opaque unk_0 array',
    },
    'microseq::FinalizeCompute': {
        'has_attachments': 'the firmware loads 8 bytes at 0x5d and at 0x65 (V >= V13_0B4); Rust declares '
                           'has_attachments as u32 at 0x5c, so 0x5d straddles it (0x65 lies inside the '
                           'opaque unk_64 array and is kept)',
    },
}


PRIM = {'u8': (1, 1), 'i8': (1, 1), 'u16': (2, 2), 'i16': (2, 2), 'u32': (4, 4), 'i32': (4, 4),
        'F32': (4, 4), 'u64': (8, 8), 'i64': (8, 8), 'bool': (1, 1), 'usize': (8, 8),
        'AtomicU32': (4, 4), 'AtomicI32': (4, 4), 'AtomicU64': (8, 8),
        # repr(C, packed(1)) wrappers (types.rs, object.rs).
        'U32': (4, 1), 'U64': (8, 1), 'GpuPointer': (8, 1), 'GpuWeakPointer': (8, 1)}


def agx_versions(root):
    """(gens, versions, combos) from rust/macros/versions.rs AGX_VERSIONS."""
    text = (root / MACRO).read_text()
    m = re.search(r'static AGX_VERSIONS: VersionConfig = VersionConfig \{(.*?)\n\};', text, re.S)
    assert m, f'{MACRO}: no AGX_VERSIONS'
    body = m[1]
    enums = re.search(r'enums: &\[(.*?)\],\n\s*versions:', body, re.S)[1]
    lists = [re.findall(r'"(\w+)"', x) for x in re.findall(r'&\[([^\]]*)\]', enums)]
    assert len(lists) == 2, f'{MACRO}: expected the G and V enums'
    combos = [tuple(re.findall(r'"(\w+)"', x)) for x in
              re.findall(r'&\[([^\]]*)\]', re.search(r'versions: &\[(.*?)\n\s*\],', body, re.S)[1])]
    assert combos and all(len(c) == 2 for c in combos), f'{MACRO}: no (G, V) combinations'
    return lists[0], lists[1], combos


def split_key(key, path):
    """(module, struct name) of a STRUCTS key."""
    mod, _, name = key.rpartition('::')
    return (mod or Path(path).stem), name


class Model:
    """Struct layouts of the classic firmware sources for one module (its own file first)."""

    def __init__(self, text, gens, vers):
        self.gens, self.vers = gens, vers
        self.structs, self.consts = {}, {}
        for m in re.finditer(r'((?:#\[[^\]]*\]\s*)*)pub\(crate\)\s+struct\s+(\w+)(?:<[^>{]*>)?\s*\{(.*?)\n\s*\}',
                             text, re.S):
            attrs, name, body = m.groups()
            fields, cond = [], None
            for line in re.sub(r':\n\s+', ': ', body).splitlines():      # a type on its own line
                line = re.sub(r'\s*//.*$', '', line).strip()
                if not line:
                    continue
                c = re.fullmatch(r'#\[ver\((.*)\)\]', line)
                if c:
                    cond = c[1]
                    continue
                f = re.fullmatch(r'(?:pub(?:\(crate\))?\s+)?(\w+)\s*:\s*(.+?),', line)
                if f:
                    fields.append((f[1], f[2], cond))
                    cond = None
            self.structs.setdefault(name, (fields, 'packed' in attrs and 'repr(C, packed' in attrs))
        for m in re.finditer(r'((?:#\[[^\]]*\]\s*)*)pub\(crate\)\s+struct\s+(\w+)\s*\(([^;]*?)\);', text, re.S):
            attrs, name, body = m.groups()
            tys = [re.sub(r'^pub(?:\(crate\))?\s+', '', x.strip()) for x in body.split(',') if x.strip()]
            self.structs.setdefault(name, ([(f'{i}', t, None) for i, t in enumerate(tys)],
                                           'repr(C, packed' in attrs))
        self.enums = set(re.findall(r'#\[repr\(u32\)\]\s*(?:#\[[^\]]*\]\s*)*pub\(crate\)\s+enum\s+(\w+)', text))
        # repr(C, u32) enums: name -> [(variant, cond)]; each variant's payload is the struct `Enum::Variant`.
        self.tagged = {}
        for m in re.finditer(r'#\[repr\(C, u32\)\]\s*(?:#\[[^\]]*\]\s*)*pub\(crate\)\s+enum\s+(\w+)\s*\{(.*?)\n\}',
                             text, re.S):
            parsed = self.tagged_enum(m[1], m[2])
            if parsed is not None:
                self.tagged.setdefault(m[1], parsed)
        # Consts whose value depends on the version: name -> [(cond, value)].
        self.gconsts = {}
        self.memo, self.reached = {}, {}
        for m in re.finditer(r'\bconst\s+(\w+)\s*:\s*usize\s*=\s*\{((?:(?!\bconst\s).)*?)\n\s*\};', text, re.S):
            arms = re.findall(r'#\[ver\((.*?)\)\]\s*\{\s*(0x[0-9a-fA-F]+|\d+)\s*\}', m[2])
            if arms:
                self.gconsts.setdefault(m[1], [(c, int(x, 0)) for c, x in arms])
        for m in re.finditer(r'\bconst\s+(\w+)\s*:\s*usize\s*=\s*(0x[0-9a-fA-F]+|\d+)\s*;', text):
            self.consts.setdefault(m[1], int(m[2], 0))

    def tagged_enum(self, name, body):
        """[(variant, cond)] of a repr(C, u32) enum body, registering each payload as the struct
        `name::Variant`; None if a line is not understood (the enum is then not modelled)."""
        variants, structs, cur, cond = [], {}, None, None
        for line in body.splitlines():
            line = re.sub(r'\s*//.*$', '', line).strip()
            c = re.fullmatch(r'#\[ver\((.*)\)\]', line)
            if not line or c:
                cond = c[1] if c else cond
                continue
            if cur is not None:
                if line.startswith('}'):
                    cur = None
                    continue
                f = re.fullmatch(r'(\w+)\s*:\s*(.+?),', line)
                if not f:
                    return None
                structs[cur][0].append((f[1], f[2], cond))
                cond = None
                continue
            v = (re.fullmatch(r'(\w+)\s*\{', line) or re.fullmatch(r'(\w+)\((.+)\),', line)
                 or re.fullmatch(r'(\w+),', line))
            if not v:
                return None
            variants.append((v[1], cond))
            structs[f'{name}::{v[1]}'] = ([('0', v[2], None)] if v.re.groups == 2 else [], False)
            cur, cond = (f'{name}::{v[1]}' if line.endswith('{') else None), None
        for k, val in structs.items():
            self.structs.setdefault(k, val)
        return variants

    def holds(self, cond, g, v):
        if cond is None:
            return True
        e = re.sub(r'\bV\s*(>=|<=|<|>|==|!=)\s*(V\w+)',
                   lambda m: f'{self.vers.index(v)} {m[1]} {self.vers.index(m[2])}', cond)
        e = re.sub(r'\bG\s*(>=|<=|<|>|==|!=)\s*(G\w+)',
                   lambda m: f'{self.gens.index(g)} {m[1]} {self.gens.index(m[2])}', e)
        assert re.fullmatch(r'[\d\s<>=!&|()]+', e), f'condition not understood: {cond}'
        return eval(e.replace('&&', ' and ').replace('||', ' or '))

    def gconst(self, name, g, v, flip=None):
        """Value of a version-dependent const; flip = (name, arm) negates that arm's condition, so where
        it held the other arm's value applies and where it did not its own value does."""
        arms = self.gconsts[name]
        on = [self.holds(c, g, v) != (flip == (name, k)) for k, (c, _) in enumerate(arms)]
        if isinstance(flip, tuple) and flip[0] == name and on[flip[1]]:
            return arms[flip[1]][1]
        k = next((k for k, o in enumerate(on) if o), None)
        if k is None:
            k = next(k for k in range(len(arms)) if flip != (name, k))
        return arms[k][1]

    def count(self, n, g=None, v=None, flip=None):
        """Array length: a literal, a usize const, a version-dependent const (`NAME::ver`), or a constant
        expression of those."""
        n = n.strip()
        if n in self.consts:
            return self.consts[n]
        e = re.sub(r'\b(\w+)::ver\b', lambda m: str(self.gconst(m[1], g, v, flip)), n.strip('{} '))
        assert re.fullmatch(r'[0-9a-fA-Fx+*\- ()]+', e), f'array length not understood: {n}'
        return eval(e, {'__builtins__': {}})

    @staticmethod
    def norm(t):
        t = t.strip()
        if re.fullmatch(r'op::\w+', t):
            return 'u32'           # microseq op header: struct Name(OpHeader), OpHeader(u32)
        for _ in range(3):
            t = re.sub(r"<'\w+>$", '', t)
            t = re.sub(r'::ver$', '', t)
            t = re.sub(r'^(?:super::|crate::|raw::|[a-z_]\w*::)+(?=[A-Z])', '', t)
        m = re.fullmatch(r'Option<(.+)>', t)
        if m and re.match(r'Gpu\w*Pointer\b', m[1]):
            t = m[1]
        if t.startswith('ChannelRing<'):
            return 'ChannelRing'   # two pointers whatever its type arguments
        if re.match(r'Gpu(?:Weak)?Pointer\b', t):
            t = 'GpuWeakPointer' if t.startswith('GpuWeak') else 'GpuPointer'
        return t

    def layout(self, t, g, v, flip=None, pre=''):
        """(size, align, [(offset, size, path, kind)]) of type t; flip = (struct, field) negates that
        field's gate. kind is 'bytes' for a byte array (one leaf for the whole array), 'ptr' for a GPU
        pointer, 'pad' for a Pad, '' otherwise."""
        t = self.norm(t)
        if flip is not None and flip[0] not in self.reach(t):
            flip = None             # the flip changes nothing in t
        key = (t, g, v, flip, pre)
        if key not in self.memo:
            self.memo[key] = self.compute_layout(t, g, v, flip, pre)
        return self.memo[key]

    def reach(self, t):
        """What a flip must name to change type t: the structs and enums in it and their version-dependent consts."""
        if t not in self.reached:
            types = self.embedded(t)
            self.reached[t] = types | set(re.findall(r'\b(\w+)::ver\b', t)).union(*(self.gconsts_of(x) for x in types))
        return self.reached[t]

    def compute_layout(self, t, g, v, flip, pre):
        if t in PRIM:
            return PRIM[t][0], PRIM[t][1], [(0, PRIM[t][0], pre, 'ptr' if t.startswith('Gpu') else '')]
        if t in self.enums:
            return 4, 4, [(0, 4, pre, '')]
        if t in self.tagged:
            off, align, _ = self.payload(t, g, v, flip)
            size = off + max(self.layout(f'{t}::{n}', g, v, flip)[0] for n in self.variants(t, g, v, flip))
            return -(-size // align) * align, align, [(0, 4, f'{pre}.tag' if pre else 'tag', '')]
        m = re.fullmatch(r'Pad<(.+)>', t)
        if m:
            n = self.count(m[1], g, v, flip)
            return n, 1, [(0, n, pre, 'pad')]
        m = re.fullmatch(r'Array<([^,]+),\s*(.+)>', t) or re.fullmatch(r'\[(.+);\s*([^;]+)\]', t)
        if m:
            n, et = ((self.count(m[1], g, v, flip), m[2]) if t.startswith('Array')
                     else (self.count(m[2], g, v, flip), m[1]))
            if self.norm(et) in ('u8', 'i8'):
                return n, 1, [(0, n, pre, 'bytes')]
            sz, al, leaves = self.layout(et, g, v, flip, pre + '[0]')
            return sz * n, al, [(k * sz + o, s, re.sub(r'\[0\]', f'[{k}]', p, count=1) if k else p, q)
                                for k in range(n) for o, s, p, q in leaves]
        assert t in self.structs, f'type not understood: {t}'
        fields, packed = self.structs[t]
        off, align, out = 0, 1, []
        for (name, ft, cond), ident in zip(fields, self.idents(t)):
            on = self.holds(cond, g, v)
            if flip == (t, ident):
                on = not on
            if not on:
                continue
            sz, al, leaves = self.layout(ft, g, v, flip, f'{pre}.{name}' if pre else name)
            al = 1 if packed else al
            off = -(-off // al) * al
            out += [(off + o, s, p, q) for o, s, p, q in leaves]
            off += sz
            align = max(align, al)
        return -(-off // align) * align, align, out

    def idents(self, t):
        """Field identities of struct t: the name, or `name#k` (k-th of that name) when a name repeats
        (one field per version, e.g. two `__pad` arms)."""
        names = [f for f, _, _ in self.structs[t][0]]
        seen = {}
        out = []
        for f in names:
            seen[f] = seen.get(f, 0) + 1
            out.append(f if names.count(f) == 1 else f'{f}#{seen[f] - 1}')
        return out

    def variants(self, t, g, v, flip=None):
        """Variants of tagged enum t present in (g, v), in discriminant order."""
        return [n for n, c in self.tagged[t] if self.holds(c, g, v) != (flip == (t, n))]

    def payload(self, t, g, v, flip=None):
        """(payload offset, enum alignment, variants) of tagged enum t: a u32 tag, then the union of the
        variant structs (repr(C, u32))."""
        names = self.variants(t, g, v, flip)
        align = max([4] + [self.layout(f'{t}::{n}', g, v, flip)[1] for n in names])
        return -(-4 // align) * align, align, names

    def variant_layout(self, t, n, g, v, flip=None):
        """Leaves of the message `t::n`: the tag at 0 and the variant's fields after it."""
        off, _, _ = self.payload(t, g, v, flip)
        _, _, leaves = self.layout(f'{t}::{n}', g, v, flip, n)
        return [(0, 4, 'tag', '')] + [(off + o, s, p, q) for o, s, p, q in leaves]

    def gconsts_of(self, t):
        """Version-dependent consts the fields of struct t name."""
        return {c for _, ft, _ in self.structs.get(t, ([], 0))[0]
                for c in re.findall(r'\b(\w+)::ver\b', ft) if c in self.gconsts}

    def embedded(self, t, seen=None):
        """Struct names embedded by value in t (t included)."""
        seen = set() if seen is None else seen
        t = self.norm(t)
        m = re.fullmatch(r'Array<[^,]+,\s*(.+)>', t) or re.fullmatch(r'\[(.+);\s*[^;]+\]', t)
        if m:
            return self.embedded(m[1], seen)
        if t in self.structs and t not in seen:
            seen.add(t)
            for _, ft, _ in self.structs[t][0]:
                self.embedded(ft, seen)
        if t in self.tagged and t not in seen:
            seen.add(t)
            for n, _ in self.tagged[t]:
                self.embedded(f'{t}::{n}', seen)
        return seen


def models(root, gens, vers):
    """module -> Model, with that module's file first so its own definitions win."""
    files = sorted((root / FW).glob('*.rs'))
    extra = '\n'.join((root / p).read_text() for p in EXTRA if (root / p).exists())
    cache = {}

    def get(mod):
        if mod not in cache:
            own = [p for p in files if p.stem == mod]
            text = '\n'.join(p.read_text() for p in own + [p for p in files if p.stem != mod])
            cache[mod] = Model(text + '\n' + extra, gens, vers)
        return cache[mod]
    return get


INDEX = {}                      # id(leaves) -> (leaves, their index); the list is kept, so its id stays its own


def index(leaves):
    """({offset: [(size, kind)]} of the fields, [(offset, size)] of the opaque byte arrays); a Pad is no
    field: the driver leaves it zero."""
    if id(leaves) not in INDEX:
        starts, arrays = {}, []
        for o, s, _, q in leaves:
            if q == 'pad':
                continue
            if q == 'bytes':
                arrays.append((o, s))
            starts.setdefault(o, []).append((s, q))
        INDEX[id(leaves)] = (leaves, (starts, arrays))
    return INDEX[id(leaves)][1]


def fits(leaves, off, width, kind='ld'):
    """An access fits when it lies inside one opaque byte array, or (kind 'ptr', a load the firmware
    uses as a base) starts a GPU pointer field and is 8 bytes wide, or (other kinds) starts a field
    and is no wider, covers whole consecutive fields exactly, or is the high word of an 8-byte
    field."""
    starts, arrays = index(leaves)
    if any(o <= off and off + width <= o + s for o, s in arrays):
        return True
    if kind != 'ptr' and width == 4 and any(s == 8 for s, _ in starts.get(off - 4, ())):
        return True
    starts = {o: starts[o][0] for o in range(off, off + width) if o in starts}
    if kind == 'ptr':
        return starts.get(off) == (8, 'ptr') and width == 8
    starts = {o: s for o, (s, _) in starts.items()}
    if off not in starts:
        return False
    if width <= starts[off]:
        return True
    pos = off
    while pos < off + width:
        if pos not in starts:
            return False
        pos += starts[pos]
    return pos == off + width


def check(root, facts):
    """(errors, accesses checked, gates proven)."""
    gens, vers, combos = agx_versions(root)
    model_of = models(root, gens, vers)
    errs, n, proven = [], 0, 0
    names = [f"{c['gen']} {c['version']}" for c in facts['combos']]
    missing = [f'{g} {v}' for g, v in combos if f'{g} {v}' not in names]
    if missing:
        errs.append(f'facts lack the instantiated combinations {", ".join(missing)}')
    gates = {}                      # (module, struct, field) -> needed by some object's facts
    for key, path in STRUCTS.items():
        obj = facts['objects'].get(key)
        if obj is None:
            errs.append(f'{key}: not in the facts')
            continue
        mod, struct = split_key(key, path)
        model = model_of(mod)
        listed = UNMATCHED.get(key, {})

        def holder(leaves, off):
            return next((p for o, s, p, _ in leaves if o <= off < o + s), None)

        def views(g, v, flip=None):
            """[(label, leaves, accesses)] of one combination: the object's accesses against its layout,
            or for a tagged enum each firmware case against the variant of that discriminant (cases
            past the last variant have no Rust message and are not compared)."""
            fact = obj.get(f'{g} {v}', {})
            if struct not in model.tagged:
                return [('', model.layout(struct, g, v, flip)[2], fact.get('access', []))]
            names = model.variants(struct, g, v, flip)
            return [(f' case {c} ({names[int(c, 16)]})', model.variant_layout(struct, names[int(c, 16)], g, v, flip), a)
                    for c, a in fact.get('cases', {}).items() if int(c, 16) < len(names)]

        @functools.cache
        def unmatched(g, v):
            return [(lbl, a) for lbl, leaves, acc in views(g, v) for a in acc
                    if not fits(leaves, int(a[0], 16), a[1], a[2]) and holder(leaves, int(a[0], 16)) in listed]

        def misses(flip=None):
            bad = []
            for g, v in combos:
                skip = unmatched(g, v)
                for (lbl, leaves, acc), (_, base, _) in zip(views(g, v, flip), views(g, v)):
                    bad += [(g, v, f'{lbl}: {a[2]} {a[0]} width {a[1]} is not a field of the layout')
                            for a in acc if (lbl, a) not in skip and not fits(leaves, int(a[0], 16), a[1], a[2])]
                size = obj.get(f'{g} {v}', {}).get('size')
                if size is not None and int(size, 16) != model.layout(struct, g, v, flip)[0]:
                    bad.append((g, v, f': size {size} (ring stride) is not the layout size '
                                      f'{model.layout(struct, g, v, flip)[0]:#x}'))
            return bad
        for g, v, what in misses():
            errs.append(f'{key} ({g} {v}){what}')
        seen = set()
        for g, v in combos:
            for lbl, leaves, acc in views(g, v):
                seen |= {holder(leaves, int(a[0], 16)) for a in acc if (lbl, a) in unmatched(g, v)}
        for f in listed:
            if f not in seen:
                errs.append(f'{key}: UNMATCHED {f} excuses no access of the facts (remove it)')
        n += sum(len(acc) for g, v in combos for _, _, acc in views(g, v))
        n -= sum(len(unmatched(g, v)) for g, v in combos)
        n += sum('size' in obj.get(f'{g} {v}', {}) for g, v in combos)
        for t in sorted(model.embedded(struct)):
            members = ([(i, None, c) for i, (_, _, c) in zip(model.idents(t), model.structs[t][0])]
                       if t in model.structs else []) + [(name, None, c) for name, c in model.tagged.get(t, [])]
            for f, _, c in members:
                if c:
                    k = (mod, t, f)
                    gates[k] = gates.get(k, False) or bool(misses((t, f)))
            for name in model.gconsts_of(t):
                for g, v in combos:
                    on = sum(model.holds(c, g, v) for c, _ in model.gconsts[name])
                    msg = f'const {name}: {on} arms hold in {g} {v} (exactly one must)'
                    if on != 1 and msg not in errs:
                        errs.append(msg)
                for arm in range(len(model.gconsts[name])):
                    k = (mod, name, f'#{arm}')
                    gates[k] = gates.get(k, False) or bool(misses((name, arm)))
    for (mod, t, f), needed in sorted(gates.items()):
        why = UNEVIDENCED.get(t, {})
        if needed and f in why:
            errs.append(f'{t}.{f} is listed as unevidenced, but the facts need its gate')
        elif not needed and f not in why:
            errs.append(f'{t}.{f}: no access needs its #[ver] gate (list it in UNEVIDENCED with a reason)')
        proven += needed
    for t, why in UNEVIDENCED.items():
        for f in why:
            if not any(k[1] == t and k[2] == f for k in gates):
                errs.append(f'{t}.{f} is listed in UNEVIDENCED but is not a gated field of a covered struct')
    return errs, n, proven


def bindings(root):
    """[(path under drivers/gpu/drm/asahi, '#[ver(')] for each file whose every #[ver] gates a field of a
    struct in STRUCTS or of a struct embedded in one (a variant or a variant field of a covered tagged
    enum, an arm of a version-dependent const such a field names), or gates `s.<field> = ...` or `<field>: ...` in that
    struct's `impl Default` under the field's own condition (it exists exactly when the field does)."""
    gens, vers, _ = agx_versions(root)
    model_of = models(root, gens, vers)
    out = []
    for path in sorted(set(STRUCTS.values())):
        text = (root / 'drivers/gpu/drm/asahi' / path).read_text()
        covered, model = set(), model_of(Path(path).stem)
        for key, p in STRUCTS.items():
            if p == path:
                mod, struct = split_key(key, p)
                covered |= model_of(mod).embedded(struct)
        inside = 0
        consts = set().union(*(model.gconsts_of(s) for s in covered))
        for c in consts:
            m = re.search(rf'\bconst\s+{c}\s*:\s*usize\s*=\s*\{{(.*?)\n\s*\}};', text, re.S)
            inside += len(re.findall(r'#\[ver\(', m[1])) if m else 0
        for s in covered:
            if s in model.tagged:
                m = re.search(rf'pub\(crate\)\s+enum\s+{s}\s*\{{(.*?)\n\}}', text, re.S)
                inside += len(re.findall(r'#\[ver\(', m[1])) if m else 0
                continue
            if '::' in s:
                continue        # an enum variant: counted with its enum
            m = re.search(rf'pub\(crate\)\s+struct\s+{s}\b[^{{;(]*\{{(.*?)\n\s*\}}', text, re.S)
            inside += len(re.findall(r'#\[ver\(', m[1])) if m else 0
            m = re.search(rf'impl\s+Default\s+for\s+{s}(?:::ver)?\s*\{{(.*?)\n\s*\}}', text, re.S)
            if m:
                conds = {f: c for f, _, c in model.structs[s][0]}
                inside += sum(conds.get(f) == c for c, f in
                              re.findall(r'#\[ver\((.*?)\)\]\s*(?:s\.)?(\w+)(?:\s*=|:\s)', m[1]))
        if inside and inside == len(re.findall(r'#\[ver\(', text)):
            out.append((path, '#[ver('))
    gated = set()
    for key, path in STRUCTS.items():
        mod, struct = split_key(key, path)
        model = model_of(mod)
        gated |= {(f, c) for s in model.embedded(struct) if s in model.structs for f, _, c in model.structs[s][0] if c}
    for path, lines in DRIVER_FILES.items():
        found = re.findall(r'#\[ver\((.*)\)\]\s*(.*)', (root / 'drivers/gpu/drm/asahi' / path).read_text())
        if found and all(x in lines or (re.match(r'(?:pub\(crate\) )?(\w*)', x)[1], c) in gated for c, x in found):
            out.append((path, '#[ver('))
    return out


BINDINGS = bindings(ROOT)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--facts', default=None)
    ap.add_argument('--root', type=Path, default=ROOT)
    a = ap.parse_args()
    facts = json.loads(Path(a.facts or a.root / FACTS).read_text())
    assert facts.get('kind') == 'gpu-ver-fields', 'not a gpu-ver-fields facts file'
    errs, n, proven = check(a.root, facts)
    for e in errs:
        print(f'FAIL: {e}')
    if errs:
        return 1
    print(f'PASS: {n} kext/firmware accesses fit {len(STRUCTS)} struct layouts in every instantiated (G, V); '
          f'{proven} #[ver] gates needed by the facts, {sum(len(x) for x in UNEVIDENCED.values())} listed; '
          f'{len(bindings(a.root))} files bound')
    return 0


if __name__ == '__main__':
    sys.exit(main())
