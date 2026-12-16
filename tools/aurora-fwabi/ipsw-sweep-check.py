#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Check the tree's firmware constants against the stored IPSW validation sweep.

The sweep (tools/aurora-fwabi/ipsw-sweep.json) records, for every macOS
firmware generation the drivers support, the values the firmware-ABI ingest
computed from Apple's restore images (and, for builds swept before the
kernelcache scan was proven, their debug kits; see README.md, Inventory):

  identity   every firmware identity constant the drivers ship (DCP/PMP UUIDs,
             AVE TEXT CRCs, GPU normalized TEXT digests, ANE code pins), its
             verdict (MATCH: computed from the build it names; LOADED: a
             per-board loaded-image digest whose layout matches the image)
  methods    the DCP host-to-firmware method tags of each build
  tables     which builds each DCP method table serves
  gpu_abi    GPU InitData allocation tables and version words per build/chip

This check re-reads the constants from the tree and fails when:
  - a swept constant changed value (the tree no longer carries the value the
    IPSW gave for that name);
  - a DCP method table names a tag that is not a method of a build it serves;
  - a GPU allocation table or version word the sweep matched no longer equals
    any computed table.
A constant the sweep has not seen yet is a warning: run the sweep (private
tooling, docs/fw-abi/DESIGN.md) and refresh ipsw-sweep.json.

Usage: tools/aurora-fwabi/ipsw-sweep-check.py [--tree DIR] [--sweep FILE] [--strict]
  --strict  warnings fail too
"""
import argparse
import importlib.util
import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SCAN = ['drivers/gpu/drm/apple', 'drivers/soc/apple', 'include/linux/soc/apple', 'drivers/gpu/drm/asahi',
        'drivers/media/platform/apple', 'drivers/accel/ane']
UUID = re.compile(r'"([0-9A-Fa-f]{8}-[0-9A-Fa-f]{4}-[0-9A-Fa-f]{4}-[0-9A-Fa-f]{4}-[0-9A-Fa-f]{12})"')
TEST = re.compile(r'(^|/)(tests?/|[^/]*[_-]test\.c$|[^/]*_tests?\.rs$|[^/]*kunit[^/]*)')


def num(x):
    return int(x.replace('_', ''), 0)


def strip_comments(text, nested=False):
    """Strip // and /* ... */ comments while leaving quoted literals intact.
    Returns None if a block comment is unterminated."""
    out = []
    i, n = 0, len(text)
    while i < n:
        c = text[i]
        # Rust raw string literals: r"...", r#"..."#, br#"..."#
        if nested and c in ('r', 'b'):
            rm = re.match(r'b?r(#*)"', text[i:])
            if rm:
                end_tok = '"' + rm[1]
                end = text.find(end_tok, i + len(rm[0]))
                if end == -1:
                    out.append(text[i:])
                    break
                end += len(end_tok)
                out.append(text[i:end])
                i = end
                continue
        # Single-character literals ('x', '\n', '\"', '\'') without catching Rust lifetimes ('a)
        if c == "'":
            cm = re.match(r"'(?:\\.|[^'\\\n])'", text[i:])
            if cm:
                out.append(cm[0])
                i += len(cm[0])
                continue
        if c == '"':
            out.append(c)
            i += 1
            while i < n:
                ch = text[i]
                out.append(ch)
                i += 1
                if ch == '\\' and i < n:
                    out.append(text[i])
                    i += 1
                elif ch == '"':
                    break
            continue
        if c == '/' and i + 1 < n and text[i + 1] == '/':
            i += 2
            while i < n and text[i] != '\n':
                i += 1
            continue
        if c == '/' and i + 1 < n and text[i + 1] == '*':
            depth = 1
            i += 2
            while i < n and depth > 0:
                if nested and text[i] == '/' and i + 1 < n and text[i + 1] == '*':
                    depth += 1
                    i += 2
                elif text[i] == '*' and i + 1 < n and text[i + 1] == '/':
                    depth -= 1
                    i += 2
                else:
                    i += 1
            if depth > 0:
                return None
            out.append(' ')
            continue
        out.append(c)
        i += 1
    return ''.join(out)


def _enclosing_parens(t):
    if not (t.startswith('(') and t.endswith(')')):
        return False
    depth = 0
    for idx, ch in enumerate(t):
        if ch == '(':
            depth += 1
        elif ch == ')':
            depth -= 1
            if depth == 0 and idx != len(t) - 1:
                return False
    return depth == 0


def lit(text, c_octal=False):
    """The value of an integer literal however it is spelled: 0x/0X, 0b/0B, 0o/0O, C11 octal (when
    c_octal=True), digit separators, C/Rust suffixes (U, L, ULL, u64), inline comments, wrapping
    parentheses. None if it is not a single valid literal."""
    cleaned = strip_comments(text, nested=not c_octal)
    if cleaned is None:
        return None
    t = re.sub(r'\s+', '', cleaned)
    while _enclosing_parens(t):
        t = t[1:-1]
    if c_octal:
        m = re.fullmatch(
            r'(0[xX][0-9a-fA-F_]+|0[bB][01_]+|0[0-7_]*|[1-9][0-9_]*)'
            r'(?:[uU](?:ll|LL|[lL])?|(?:ll|LL|[lL])[uU]?)?',
            t,
        )
        if not m:
            return None
        body = m[1].replace('_', '')
        if body.startswith(('0x', '0X')):
            base = 16
        elif body.startswith(('0b', '0B')):
            base = 2
        elif len(body) > 1 and body.startswith('0'):
            base = 8
        else:
            base = 10
    else:
        m = re.fullmatch(
            r'(0[xX][0-9a-fA-F_]+|0[oO][0-7_]+|0[bB][01_]+|\d[\d_]*)'
            r'(?:_?(?:[ui](?:8|16|32|64|128|size)))?',
            t,
        )
        if not m:
            return None
        body = m[1].replace('_', '')
        if body.startswith(('0x', '0X')):
            base = 16
        elif body.startswith(('0o', '0O')):
            base = 8
        elif body.startswith(('0b', '0B')):
            base = 2
        else:
            base = 10
    try:
        return int(body, base)
    except ValueError:
        return None


def files(tree):
    for d in SCAN:
        for p in sorted((tree / d).rglob('*')):
            rel = p.relative_to(tree).as_posix()
            if p.is_file() and p.suffix in ('.c', '.h', '.rs', '.inc') and not TEST.search(rel):
                t = p.read_text(errors='replace')
                if p.suffix == '.rs':
                    # unit-test modules repeat the shipped values; keep the shipped tables only
                    cut = re.search(r'^\s*#\[(?:cfg\(test\)|kunit_tests)', t, re.M)
                    t = t[:cut.start()] if cut else t
                yield rel, t


def name_at(t, pos):
    line = t[t.rfind('\n', 0, pos) + 1:t.find('\n', pos)]
    m = re.search(r'#define\s+(\w+)', line) or re.search(r'\bchar\s+(\w+)\s*\[', line) \
        or re.search(r'(?:const|static|let)\s+(?:mut\s+)?(\w+)', line) or re.search(r'(\w+)\s*[:=]', line)
    if m:
        return m[1]
    prev = t[max(0, pos - 400):pos]
    m = re.findall(r'(?:const|static)\s+(?:mut\s+)?(\w+)|(\w+)\s*:\s*\[', prev)
    return (m[-1][0] or m[-1][1]) if m else line.strip()[:60]


def identity(tree):
    """Every firmware identity constant in the tree: (kind, file, name) -> set of values."""
    out = {}
    def add(kind, rel, name, value):
        out.setdefault((kind, rel, name), set()).add(value)
    for rel, t in files(tree):
        for m in UUID.finditer(t):
            add('uuid', rel, name_at(t, m.start()), m[1].upper())
        for m in re.finditer(r'#define\s+(AVE_FW_TEXT_CRC_\w+)[ \t]+([^\n]*)', t):
            v = lit(m[2], c_octal=True)
            add('ave-crc', rel, m[1], f'0x{v:08x}' if v is not None else f'unreadable: {m[2].strip()}')
        for m in re.finditer(r'\[\s*((?:0[xX][0-9a-fA-F]{2}\s*,\s*){31}0[xX][0-9a-fA-F]{2})\s*,?\s*\]', t):
            before = t[max(0, m.start() - 1200):m.start()]
            if not re.search(r'sha256|digest', before[-300:], re.I):
                continue   # keys, test vectors, page lists
            if re.search(r'Template\s*=\s*Template\s*\{', before[-400:]):
                continue   # self-check of a generated board-data template
            nm = re.findall(r'name:\s*"([^"]+)"', before) or re.findall(r'(?:const|static)\s+(?:mut\s+)?(\w+)', before)
            add('gpu-sha256', rel, nm[-1] if nm else '?', ''.join(re.findall(r'0[xX]([0-9a-fA-F]{2})', m[1])).lower())
        if rel.startswith('drivers/accel/ane/'):
            for m in re.finditer(r'static\s+const\s+u8\s+(\w*(?:pin|code)\w*)\s*\[\s*\]\s*=\s*\{(.*?)\};', t, re.S):
                by = re.findall(r'0[xX]([0-9a-fA-F]{2})', m[2])
                if len(by) >= 8:
                    add('ane-pin', rel, m[1], ''.join(by).lower())
    return out


def method_tables(tree, names):
    res = {}
    for key in names:
        fn, sym = key.split(':')
        p = tree / 'drivers/gpu/drm/apple' / fn
        if not p.exists():
            res[key] = None
            continue
        m = re.search(rf'\b{sym}\s*\[[^\]]*\]\s*=\s*\{{(.*?)\n\}};', p.read_text(), re.S)
        if not m:
            res[key] = None
            continue
        body = re.sub(r"\{\s*'(A)'\s*,\s*'(\d)'\s*,\s*'(\d)'\s*,\s*'(\d)'\s*\}", r'"\1\2\3\4"', m[1])
        res[key] = sorted(set(re.findall(r'"(A\d{3})"', body)))
    return res


def gpu_abi(tree):
    arrs, words = {}, {}
    for rel, t in files(tree):
        if not rel.startswith('drivers/gpu/drm/asahi/'):
            continue
        cleaned = strip_comments(t, nested=True)
        src = cleaned if cleaned is not None else t
        for m in re.finditer(r'const\s+(ABI_ALLOCATION_SIZES\w*)\s*:\s*\[[^\]]*\]\s*=\s*\[(.*?)\];', src, re.S):
            items = [x for x in m[2].split(',') if x.strip()]
            vals = [lit(x) for x in items]
            arrs[m[1]] = None if None in vals else vals   # None: declared but not readable
        for m in re.finditer(r'const\s+(\w*VERSION_WORD\w*)\s*:\s*u64\s*=\s*([^;]+);', src):
            words[m[1]] = lit(m[2])
    return arrs, words


def gpu_tables(tree, sweep):
    """Bind known allocation names to their own swept build and GPU."""
    spec = importlib.util.spec_from_file_location('gpu_fw_gen', Path(__file__).with_name('gpu-fw-gen.py'))
    gen = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(gen)
    facts = Path(tree) / 'drivers/gpu/drm/asahi/gpu-fw-facts.json'
    # A partial tree may contain only the source under test.
    index = json.loads((facts if facts.exists() else gen.ASAHI / facts.name).read_text())['allocation_index']
    tables = {}
    for _, name, form, build, gpu, _ in gen.BINDINGS:
        if form == 'array' and name.startswith('ABI_ALLOCATION_SIZES'):
            chips = sweep['gpu_abi'][build]
            tables[name] = gen.driver_sizes(index, build, chips, gpu)
    return tables


def check(tree, sweep):
    fails, warns = [], []
    # identity: compare per (kind, file, name) group
    stored = {}
    for e in sweep['identity']:
        stored.setdefault((e['kind'], e['file'], e['name']), {})[e['value']] = e
    have = identity(tree)
    for key, vals in sorted(have.items()):
        known = stored.get(key, {})
        new, gone = vals - set(known), set(known) - vals
        where = f'{key[1]} {key[2]}'
        bad = {v for v in new if v.startswith('unreadable')}
        if bad:
            (fails if known else warns).append(f'{key[0]} {where}: declared, but its value is not readable: {sorted(bad)}')
            new -= bad
        if new and gone:
            loaded = all(known[g]['verdict'].startswith('LOADED') for g in gone)
            (warns if loaded else fails).append(
                f'{key[0]} {where}: value changed from the swept {sorted(gone)} to {sorted(new)}'
                + (' (loaded-image digest: re-capture and re-sweep)' if loaded else ' (no longer what the IPSW gives)'))
        elif new:
            warns.append(f'{key[0]} {where}: {len(new)} value(s) not in the sweep yet: run it and refresh ipsw-sweep.json')
    # DCP method tables
    tabs = method_tables(tree, sweep['tables'])
    for t, builds in sorted(sweep['tables'].items()):
        tags = tabs.get(t)
        if tags is None:
            warns.append(f'{t}: table not found (removed or renamed?)')
            continue
        for b in builds:
            miss = [x for x in tags if x not in sweep['methods'][b]]
            if miss:
                fails.append(f'{t}: tag(s) {" ".join(miss)} are not methods of {b}')
    # GPU allocation tables and version words
    arrs, words = gpu_abi(tree)
    try:
        tables = gpu_tables(tree, sweep)
    except (KeyError, ValueError) as err:
        fails.append(f'cannot resolve swept GPU tables: {err}')
        tables = {}
    comp_sizes = [r['sizes'] for chips in sweep['gpu_abi'].values() for r in chips.values() if r.get('sizes')]
    comp_words = {w for chips in sweep['gpu_abi'].values() for r in chips.values() for w in r.get('version_words', [])}
    for name, v in sorted(list(arrs.items()) + list(words.items())):
        if v is None:   # a declaration the check cannot read is never skipped silently
            (fails if name in sweep['gpu_matched'] else warns).append(f'{name}: declared, but its value is not readable')
    arrs = {k: v for k, v in arrs.items() if v is not None}
    words = {k: v for k, v in words.items() if v is not None}
    for name, v in sorted(arrs.items()):
        if name in tables:
            if v != tables[name]:
                fails.append(f'{name}: differs from its swept allocation table')
        elif v not in comp_sizes:
            (fails if name in sweep['gpu_matched'] else warns).append(
                f'{name}: equals no allocation table computed for any swept build')
    for name, v in sorted(words.items()):
        if v not in comp_words:
            (fails if name in sweep['gpu_matched'] else warns).append(
                f'{name} = {v:#x}: no swept build has this version word')
    n_id = sum(len(v) for v in have.values())
    return fails, warns, n_id, len(sweep['tables']), len(arrs) + len(words)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--tree', default=str(ROOT))
    ap.add_argument('--sweep', default=str(ROOT / 'tools/aurora-fwabi/ipsw-sweep.json'))
    ap.add_argument('--strict', action='store_true')
    a = ap.parse_args()
    sweep = json.loads(Path(a.sweep).read_text())
    fails, warns, n_id, n_tab, n_gpu = check(Path(a.tree), sweep)
    for w in warns:
        print(f'WARN {w}')
    for f in fails:
        print(f'FAIL {f}')
    print(f"{'FAIL' if fails or (a.strict and warns) else 'PASS'}: {n_id} identity constants, {n_tab} DCP method "
          f"tables, {n_gpu} GPU ABI constants against the {len(sweep['builds'])}-build sweep {sweep['run']}"
          f" ({len(fails)} failure(s), {len(warns)} warning(s))")
    return 1 if fails or (a.strict and warns) else 0


if __name__ == '__main__':
    sys.exit(main())
