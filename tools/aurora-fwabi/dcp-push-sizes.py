#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Check the payload sizes the DCP driver pushes against dcp-fw-facts.json.

dcp-fw-gen.py --check proves the 27.2 method table names only real methods.
This is the size half: every dcp_push()/dcp_push_try() call compiled into a
firmware interface's object (iomfb_v27.o by default) passes an input and an
output length, and for a method of that interface's table those must equal
the firmware's (input, output) sizes in the facts.

A call names its method by handle (looked up in the table), through a
dcp_method_entry of its own (a static one with a character tag, or the
enclosing function's, declared with one or filled in by iomfb_v27_tag()),
or as a peer helper with a literal tag (PEER); the last two are compared by
that tag. The 27.x peer code writes 27.0 tags, which iomfb_v27_tag()
renumbers for the engine's table (recorded as "~Annn"): --tag-table
dcp_methods_27_0 maps those, and only those, to --table's tag of the same
handle; an entry declared with a character tag is sent as written. On 27.0
iomfb_v27_tag() sends every tag unchanged, so run 27.0 without --tag-table.
--only GLOB keeps the call sites of matching files, so the peer code
compiled into dcp.c can be checked alone:

    dcp-push-sizes.py BUILD --source dcp.c --only dcp-peer-v26_6.inc \
        --table-source iomfb_v26_6_desktop.c --interface 26.6.2 --table dcp_methods
    dcp-push-sizes.py BUILD --source dcp.c --only 'dcp-peer-*v27.inc' \
        --table-source iomfb_v27.c --interface 27.2 --table dcp_methods_27_2 \
        --tag-table dcp_methods_27_0

The call sites are found by the compiler, not by reading the source: the tool
preprocesses the source with the kernel's own command line (from the .cmd
file of an existing build), wraps each call in a static record of its method
handle, its constant lengths and its source line, compiles that, and reads
the records back from the object. Lengths that are not compile-time constants
are reported as '?' and not compared.

A build directory that has compiled the object for arm64 (CONFIG_DRM_APPLE)
is needed, e.g.

    make ARCH=arm64 LLVM=1 O=BUILD drivers/gpu/drm/apple/iomfb_v27.o

Each driver method table's source, table and interface are listed in
dcp-fw-gen.py BINDINGS (e.g. iomfb_h17p.c, dcp_methods, 26.6.2-h17p).

Usage: tools/aurora-fwabi/dcp-push-sizes.py BUILD [--source iomfb_v27.c]
       [--interface 27.2] [--table dcp_methods_27_2] [--table-source FILE]
       [--tag-table TABLE] [--only GLOB] [--work DIR]
Exit status 1 if a call site of the table disagrees with the facts.
"""
import argparse
import fnmatch
import json
import re
import shlex
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
DCP = ROOT / 'drivers/gpu/drm/apple'
REC = struct.Struct('<96sqqi64s4x')
# Calls with a literal tag: argument index of the tag, the input and the output
# size, and whether the helper renumbers the tag with iomfb_v27_tag().
PEER = {
    'dcp_peer_call': (1, 3, 5, False),          # (dcp, "Annn", in, in_size, out, out_size)
    'dcp_peer_call_oob': (1, 3, 5, False),
    'dcp_peer_video_call': (1, 3, 5, True),
    'dcp_peer_video_call_stream': (2, 4, 6, True),  # (dcp, independent, "Annn", ...)
    'dcp_peer_both_v27': (2, 4, 6, True),       # (dcp, peer, "Annn", ..., status)
}
# A recorded handle "~Annn" is a 27.0 tag that iomfb_v27_tag() renumbers for the
# engine's table; a plain "Annn" is sent as written.
RENUMBERED = '~'
CALL = re.compile(r'\b(dcp_push_try|dcp_push|' + '|'.join(sorted(PEER, key=len, reverse=True)) + r')\s*\(')
MARK = re.compile(r'^# (\d+) "([^"]+)"', re.M)


def kernel_cmd(build, source):
    obj = f'drivers/gpu/drm/apple/{Path(source).stem}.o'
    cmd = Path(build) / Path(obj).with_name(f'.{Path(obj).name}.cmd')
    assert cmd.exists(), f'{build}: no compile command for {obj} (build it first)'
    m = re.search(r'^savedcmd_\S+ := (.*)$', cmd.read_text(), re.M)
    assert m, f'{build}: no compile command for {obj} (build it first)'
    argv = shlex.split(m[1])
    out, skip = [], False
    for a in argv[1:]:
        if skip:
            skip = False
        elif a in ('-o', '-include'):
            skip = True
        elif not (a.startswith('-Wp,-MMD') or a == '-c' or a.endswith(source)):
            out.append(a)
    return argv, out


def call_args(src, j):
    depth, parts, cur = 1, [], []
    while depth:
        c = src[j]
        if c in '([{':
            depth += 1
        elif c in ')]}':
            depth -= 1
        if depth == 1 and c == ',':
            parts.append(''.join(cur))
            cur = []
        elif depth:
            cur.append(c)
        j += 1
    parts.append(''.join(cur))
    return parts, j


def functions(src):
    """(start, end, name) of every top-level function body of preprocessed @src: a '{' at depth 0 right after a
    parameter list ')' (attributes after it skipped), named by the identifier before that list's '('."""
    out, depth, i, n = [], 0, 0, len(src)
    start = name = None
    while i < n:
        c = src[i]
        if c in '"\'':
            j = i + 1
            while j < n and src[j] != c:
                j += 2 if src[j] == '\\' else 1
            i = j + 1
            continue
        if c == '{':
            if depth == 0:
                name, k = None, i - 1
                while True:   # skip whitespace and any __attribute__((...)) after the parameter list
                    while k >= 0 and src[k].isspace():
                        k -= 1
                    if k < 0 or src[k] != ')':
                        break
                    k0, d = k, 0
                    while k >= 0:
                        d += {')': 1, '(': -1}.get(src[k], 0)
                        if d == 0:
                            break
                        k -= 1
                    j = k - 1
                    while j >= 0 and src[j].isspace():
                        j -= 1
                    if src[max(0, j - 12):j + 1].endswith('__attribute__'):
                        k = j - 13
                        continue
                    if src[j:j + 1] == '(' and src[max(0, j - 13):j].endswith('__attribute__'):
                        k = j - 14
                        continue
                    m = re.search(r'(\w+)\s*$', src[max(0, j - 200):j + 1])
                    name = m[1] if m else None
                    break
                start = i
            depth += 1
        elif c == '}':
            depth -= 1
            if depth == 0 and name:
                out.append((start, i, name))
        i += 1
    return out


def char_tag(src, name, start=0, end=None, prefix='', filled=True):
    """The tag last given to the dcp_method_entry @name in src[start:end]: a
    declaration (after @prefix) with a character tag ({ 'A', '4', '0', '6' }),
    or, with @filled (a function's own entry), an iomfb_v27_tag(methods,
    "Annn", @name.tag) that fills it in (a 27.0 tag, see --tag-table). None if
    neither is there."""
    pat = (rf'{prefix}struct dcp_method_entry\s+{name}\s*=\s*\{{[^;]*?'
           r"\.tag\s*=\s*\{\s*'(A)'\s*,\s*'(\d)'\s*,\s*'(\d)'\s*,\s*'(\d)'\s*\}")
    if filled:
        pat += rf'|\biomfb_v27_tag\s*\([^;]*?"(A\d{{3}})"\s*,\s*{name}\s*\.\s*tag\s*\)'
    m = None
    for m in re.finditer(pat, src[start:end]):
        pass
    if not m:
        return None
    g = m.groups()
    # The fill-in alternative, when there is one, is the fifth group.
    return RENUMBERED + g[4] if len(g) > 4 and g[4] else ''.join(g[:4])


def instrument(src):
    """Wrap every call (not declaration) in a statement expression that also
    emits a record into section .fwabi_push."""
    out = ['struct fwabi_rec { char m[96]; long in, out; int line; char file[64]; };\n']
    sites, fns = [], functions(src)
    marks = [(m.start(), m.end(), int(m[1]), m[2]) for m in MARK.finditer(src)]
    pos, n, k = 0, 0, 0
    for m in CALL.finditer(src):
        if m.start() < pos:
            continue
        parts, end = call_args(src, m.end())
        peer = PEER.get(m[1])
        if len(parts) < (max(peer[:3]) + 1 if peer else 5) or parts[0].strip().startswith('struct'):
            continue
        while k + 1 < len(marks) and marks[k + 1][0] < m.start():
            k += 1
        line, fname = 0, '?'
        if marks and marks[k][0] < m.start():
            line = marks[k][2] + src.count('\n', marks[k][1], m.start()) - 1
            fname = Path(marks[k][3]).name[:63]
        if peer:
            h = re.fullmatch(r'\s*"(A\d{3})"\s*', parts[peer[0]])
            sizes = parts[peer[1]], parts[peer[2]]
        else:
            h = re.search(r'\b(dcpep_\w+|iomfbep_\w+)', parts[2])
            sizes = parts[3], parts[4]
        handle = ((RENUMBERED if peer and peer[3] else '') + h[1]) if h else '?'
        v = re.fullmatch(r'\s*&\s*(\w+)\s*', parts[2])
        if not h and v:
            # A method entry of its own: the enclosing function's, else the file's.
            a, b = next(((a, b) for a, b, _f in fns if a < m.start() < b), (0, 0))
            handle = (char_tag(src, v[1], a, m.start()) if b else None) or \
                char_tag(src, v[1], prefix=r'\bstatic\s+const\s+', filled=False) or '?'
        const = lambda x: f'__builtin_choose_expr(__builtin_constant_p({x}), (long)({x}), -1L)'
        rec = (f'({{ static const struct fwabi_rec __fwabi{n} '
               f'__attribute__((section(".fwabi_push"), used, aligned(8))) = '
               f'{{ "{handle}", {const(sizes[0])}, {const(sizes[1])}, {line}, "{fname}" }}; '
               f'(void)&__fwabi{n}; ')
        out.append(src[pos:m.start()] + rec + src[m.start():end] + '; })')
        fn = next((f for a, b, f in fns if a < m.start() < b), '?')
        sites.append((handle, fname, line, fn))
        pos, n = end, n + 1
    out.append(src[pos:])
    return ''.join(out), sites


def records(build, work, source):
    argv, flags = kernel_cmd(build, source)
    cc, src = argv[0], next(a for a in argv if a.endswith(source))
    inc = [argv[i + 1] for i, a in enumerate(argv) if a == '-include']
    w = Path(work)
    pre = w / (Path(source).stem + '.i')
    subprocess.run([cc, *flags, *sum((['-include', i] for i in inc), []), '-E', src, '-o', pre],
                   cwd=build, check=True)
    text, sites = instrument(pre.read_text())
    assert sites, 'no dcp_push call sites found'
    probe, obj, raw = w / 'probe.c', w / 'probe.o', w / 'records.bin'
    probe.write_text(text)
    # Preprocessed kernel code trips warnings that macro locations normally hide.
    subprocess.run([cc, *flags, '-w', '-Wno-error', '-c', '-x', 'c', probe, '-o', obj], cwd=build, check=True)
    objcopy = 'llvm-objcopy' if 'clang' in Path(cc).name else 'objcopy'
    subprocess.run([objcopy, '-O', 'binary', '--only-section=.fwabi_push', obj, raw], check=True)
    nm = 'llvm-nm' if 'clang' in Path(cc).name else 'nm'
    symbols = set(subprocess.run([nm, '--defined-only', '-j', obj], check=True, capture_output=True,
                                 text=True).stdout.split())
    blob = raw.read_bytes()
    out = []
    for off in range(0, len(blob), REC.size):
        h, i, o, line, f = REC.unpack_from(blob, off)
        out.append((h.split(b'\0')[0].decode(), i, o, f.split(b'\0')[0].decode(), line))
    return reconcile(sites, out, symbols)


def defined_functions(symbols):
    """Function names of @symbols, a GCC clone (foo.constprop.0, foo.isra.0,
    foo.part.0) counted as foo itself."""
    return {x.split('.')[0] for x in symbols}


def reconcile(sites, recs, symbols=None):
    """A call in a function the compiler drops (an unused static) leaves no
    record: it is not in the object, so it is listed but not compared. A missing
    record is only accepted when @symbols (the object's defined symbols, None to
    skip the check) lacks the call's enclosing function; otherwise the read-back
    lost it, which is an error."""
    out = list(recs)
    if symbols is not None:
        symbols = defined_functions(symbols)
    left = [(h, f, line) for h, _i, _o, f, line in recs]
    lost, dropped = [], []
    for h, f, line, fn in sites:
        if (h, f, line) in left:
            left.remove((h, f, line))
        elif symbols is not None and (fn == '?' or fn in symbols):
            lost.append((h, f, line, fn))
        else:
            dropped.append((h, f, line, fn))
            out.append((h, None, None, f, line))
    assert not left, f'records that match no call site: {left}'
    assert not lost, f'call sites in compiled functions with no record (read-back lost them): {lost}'
    for h, f, line, fn in dropped:
        print(f'not-compiled: {f}:{line} {h} in {fn}()', file=sys.stderr)
    return out


def table_map(table_src):
    return re.findall(r'IOMFB_METHOD\("(A\d{3})",\s*(\w+)\)', table_src)


def resolve(h, h2t, t2h):
    """The firmware tag of handle @h: a method handle through the table; a
    literal as written; a renumbered literal ("~Annn") as written, or with @t2h
    (the table it is written in, e.g. 27.0's) the table's tag of the same
    handle, as iomfb_v27_tag() does."""
    m = re.fullmatch(rf'({re.escape(RENUMBERED)})?(A\d{{3}})', h)
    if not m:
        return h2t.get(h)
    if m[1] and t2h is not None:
        return h2t.get(t2h.get(m[2]))
    return m[2]


def compare(recs, table_src, facts, tag_src=None):
    h2t = dict((h, t) for t, h in table_map(table_src))
    t2h = dict(table_map(tag_src)) if tag_src is not None else None
    bad, counts = 0, {}
    for h, i, o, f, line in sorted(recs, key=lambda r: (r[3], r[4])):
        tag = resolve(h, h2t, t2h)
        fw = facts.get(tag)
        drv = tuple('?' if v is None or v < 0 else v for v in (i, o))
        if i is None:
            st = 'not-compiled'
        elif tag is None:
            st = 'not-in-table'
        elif fw is None or None in fw:
            st = 'no-fact'
        elif all(d == '?' or d == w for d, w in zip(drv, fw)):
            st = 'ok'
        else:
            st, bad = 'MISMATCH', bad + 1
        counts[st] = counts.get(st, 0) + 1
        print(f'{st:12} {f}:{line:<5} {h:42} {tag or "-":5} driver {drv} firmware {fw}')
    return bad, counts


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('build')
    ap.add_argument('--source', default='iomfb_v27.c',
                    help='the interface source file in drivers/gpu/drm/apple')
    ap.add_argument('--interface', default='27.2')
    ap.add_argument('--table', default='dcp_methods_27_2')
    ap.add_argument('--table-source', help='the file holding --table (default: --source)')
    ap.add_argument('--tag-table', metavar='TABLE',
                    help='the table the literal tags are written in (e.g. dcp_methods_27_0; '
                         'iomfb_v27_tag() maps them to --table); default: --table itself')
    ap.add_argument('--only', metavar='GLOB',
                    help='compare only the call sites in files matching GLOB (e.g. dcp-peer-v26_6.inc)')
    ap.add_argument('--facts', default=str(DCP / 'dcp-fw-facts.json'))
    ap.add_argument('--work')
    a = ap.parse_args()
    facts = json.loads(Path(a.facts).read_text())
    assert facts.get('kind') == 'dcp', f'{a.facts}: not a DCP facts file'
    assert a.interface in facts['interfaces'], f'{a.interface}: no such interface in {a.facts}'
    fw = {t: (i, o) for t, i, o in facts['interfaces'][a.interface]['methods']}
    src = (DCP / (a.table_source or a.source)).read_text()
    body = {}
    for t in {a.table, a.tag_table or a.table}:
        m = re.search(rf'{t}\[\w+\]\s*=\s*\{{(.*?)\n\}};', src, re.S)
        assert m, f'{t}: no such method table'
        body[t] = m[1]
    with tempfile.TemporaryDirectory(dir=a.work) as d:
        recs = records(Path(a.build).resolve(), d, a.source)
    if a.only:
        recs = [r for r in recs if fnmatch.fnmatch(r[3], a.only)]
        assert recs, f'{a.only}: no call sites in {a.source}'
    bad, counts = compare(recs, body[a.table], fw, body[a.tag_table] if a.tag_table else None)
    print(f'{len(recs)} call sites, {bad} disagree with the {a.interface} firmware sizes ('
          + ', '.join(f'{v} {k}' for k, v in sorted(counts.items())) + ')')
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main())
