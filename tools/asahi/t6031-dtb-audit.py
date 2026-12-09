#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Static multi-board DTB audit for the M3 Max (T6031) external display pipes.

Builds the kernel's own dtc (scripts/dtc, which takes the float literals in
t6030-gpu.dtsi that a stock dtc 1.8 rejects), compiles the J516C, J514C,
J514M, J516M and J514S device trees and checks them.

  --mode baseline   Shared invariants must hold and the Goal 1 checks must
                    fail with exactly the deltas known on the baseline
                    (base); every delta is printed.
  --mode target     Shared invariants and every Goal 1/2 check must hold.

Shared invariants (both modes):
  * every board compiles with the kernel dtc;
  * dcpext0..3 sit at the J516C ADT's coprocessor addresses, IRQs and
    apple,dcp-index 1..4, with aliases;
  * PMP report entries 0x11..0x14 (pmp-dispext0..3);
  * power domains FE -> CPU -> SYS, mbox/DART on FE, resets on CPU;
  * dcpext0 is unit 0 (<0 0 0>) on all three Type-C crossbars;
  * every typec-route endpoint is reciprocal (typec0..2 port@3 endpoint@N
    <-> dcpextN route@k) and so is the HDMI atcphy3 <-> dcpext0 link;
  * hardware facts match the live omaxy FDT (addresses, IRQs, PMP reports);
  * T6034 (J514M, J516M) and T6030 (J514S) compile to a DTB identical to the
    one built from --drift-ref (default 1a7ab9adbe32): zero unintended drift.

Goal checks (target mode; reported as deltas in baseline mode):
  * dcpext0..3 apple,typec-mux-indices = <0 0 0>, <2 2 2>, <4 4 4>, <6 6 6>
    (selector = 2 * endpoint + (unit & 1), unit 0);
  * mux indices per crossbar distinct, even and < 8;
  * dcpext1..3 "disabled" (display-gate-owned), never "fail".
"""
import argparse
import difflib
import hashlib
import json
import os
from pathlib import Path
import shutil
import struct
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
REPO = ROOT.parent
DTS_DIR = 'arch/arm64/boot/dts/apple'
BOARDS = ['t6031-j516c', 't6031-j514c', 't6034-j514m', 't6034-j516m', 't6030-j514s']
T6031_BOARDS = ['t6031-j516c', 't6031-j514c']
DRIFT_BOARDS = ['t6034-j514m', 't6034-j516m', 't6030-j514s']
DEFAULT_LIVE = Path('/sys/firmware/fdt')

# T6031 J516C/J514C: coproc MMIO, DART IRQ, mailbox IRQs, PMP report, PMGR.
ENGINES = {
    0: dict(coproc=0x306c00000, dart_irq=1047, mbox_irq=(1068, 1069, 1070, 1071), pmp=0x11,
            pmgr=dict(sys=0x440, cpu=0x4a8, fe=0x4a0)),
    1: dict(coproc=0x44ac00000, dart_irq=1083, mbox_irq=(1104, 1105, 1106, 1107), pmp=0x12,
            pmgr=dict(sys=0x470, cpu=0x4f8, fe=0x4f0)),
    2: dict(coproc=0x44ec00000, dart_irq=1119, mbox_irq=(1140, 1141, 1142, 1143), pmp=0x13,
            pmgr=dict(sys=0x478, cpu=0x508, fe=0x500)),
    3: dict(coproc=0x2cac00000, dart_irq=1155, mbox_irq=(1176, 1177, 1178, 1179), pmp=0x14,
            pmgr=dict(sys=0x420, cpu=0x488, fe=0x480)),
}
TARGET_MUX = {0: 0, 1: 2, 2: 4, 3: 6}
# The exact Goal 1 deltas on baseline (per board). Baseline mode requires these
# and nothing else to fail, so a partially landed fix is noticed as well.
BASELINE_DELTAS = {
    board: sorted(
        ['goal:mux-indices:dcpext1', 'goal:mux-indices:dcpext2', 'goal:mux-indices:dcpext3',
         'goal:xbar-even:atcphy0_xbar', 'goal:xbar-even:atcphy1_xbar',
         'goal:xbar-even:atcphy2_xbar'] +
        (['goal:status:dcpext1', 'goal:status:dcpext2', 'goal:status:dcpext3']
         if board == 't6031-j516c' else []))
    for board in T6031_BOARDS
}


# ---------------------------------------------------------------- FDT parsing
class Node:
    def __init__(self, name, parent):
        self.name, self.parent, self.props, self.children = name, parent, {}, []

    @property
    def path(self):
        if self.parent is None:
            return '/'
        base = self.parent.path
        return (base if base != '/' else '') + '/' + self.name

    def child(self, name):
        for c in self.children:
            if c.name == name:
                return c
        return None

    def cells(self, prop):
        raw = self.props.get(prop)
        if raw is None:
            return None
        return list(struct.unpack('>%dI' % (len(raw) // 4), raw[:len(raw) // 4 * 4]))

    def string(self, prop):
        raw = self.props.get(prop)
        return None if raw is None else raw.rstrip(b'\0').decode(errors='replace')

    def strings(self, prop):
        raw = self.props.get(prop)
        return [] if raw is None else [s.decode() for s in raw.rstrip(b'\0').split(b'\0')]

    def walk(self):
        yield self
        for c in self.children:
            yield from c.walk()


class Fdt:
    def __init__(self, blob):
        (magic, _, off_struct, off_strings, _, _, _, _, size_strings, size_struct) = \
            struct.unpack('>10I', blob[:40])
        if magic != 0xd00dfeed:
            raise ValueError('not an FDT')
        strings = blob[off_strings:off_strings + size_strings]
        pos, end = off_struct, off_struct + size_struct
        self.root, cur = None, None
        while pos < end:
            token, = struct.unpack('>I', blob[pos:pos + 4])
            pos += 4
            if token == 1:
                nul = blob.index(b'\0', pos)
                name = blob[pos:nul].decode()
                pos = (nul + 4) & ~3
                node = Node(name, cur)
                if cur is None:
                    self.root = node
                else:
                    cur.children.append(node)
                cur = node
            elif token == 2:
                cur = cur.parent
            elif token == 3:
                length, nameoff = struct.unpack('>II', blob[pos:pos + 8])
                pos += 8
                pname = strings[nameoff:strings.index(b'\0', nameoff)].decode()
                cur.props[pname] = blob[pos:pos + length]
                pos = (pos + length + 3) & ~3
            elif token == 4:
                continue
            elif token == 9:
                break
            else:
                raise ValueError('bad FDT token %d' % token)
        self.phandles = {}
        for node in self.root.walk():
            ph = node.cells('phandle')
            if ph:
                self.phandles[ph[0]] = node

    def find(self, path):
        node = self.root
        for part in [p for p in path.split('/') if p]:
            node = node.child(part)
            if node is None:
                return None
        return node

    def label(self, label):
        sym = self.root.child('__symbols__')
        if sym is None or label not in sym.props:
            return None
        return self.find(sym.string(label))

    def alias(self, name):
        aliases = self.root.child('aliases')
        if aliases is None or name not in aliases.props:
            return None
        return self.find(aliases.string(name))

    def by_unit(self, compatible, unit):
        for node in self.root.walk():
            if compatible in node.strings('compatible') and node.name.endswith('@%x' % unit):
                return node
        return None


# --------------------------------------------------------------- dtc + builds
def build_dtc(work):
    src = ROOT / 'scripts/dtc'
    out = work / 'dtc-build'
    out.mkdir(parents=True, exist_ok=True)
    dtc = out / 'dtc'
    stamp = hashlib.sha256()
    for name in sorted(os.listdir(src)):
        if name.endswith(('.c', '.h', '.l', '.y')):
            stamp.update((src / name).read_bytes())
    if dtc.exists() and (out / 'stamp').exists() and \
            (out / 'stamp').read_text() == stamp.hexdigest():
        return dtc
    subprocess.run(['bison', '-d', '-o', str(out / 'dtc-parser.tab.c'),
                    str(src / 'dtc-parser.y')], check=True)
    subprocess.run(['flex', '-o', str(out / 'dtc-lexer.lex.c'),
                    str(src / 'dtc-lexer.l')], check=True)
    objs = ['dtc.c', 'flattree.c', 'fstree.c', 'data.c', 'livetree.c', 'treesource.c',
            'srcpos.c', 'checks.c', 'util.c']
    subprocess.run(['cc', '-O2', '-DNO_YAML', '-I', str(src), '-I', str(src / 'libfdt'),
                    '-I', str(out), '-o', str(dtc)] + [str(src / o) for o in objs] +
                   [str(out / 'dtc-lexer.lex.c'), str(out / 'dtc-parser.tab.c')], check=True)
    (out / 'stamp').write_text(stamp.hexdigest())
    return dtc


def compile_board(dtc, tree, board, out):
    pre = out / (board + '.pp.dts')
    dtb = out / (board + '.dtb')
    subprocess.run(['cpp', '-nostdinc', '-I', str(tree / 'arch/arm64/boot/dts'),
                    '-I', str(tree / DTS_DIR), '-I', str(tree / 'scripts/dtc/include-prefixes'),
                    '-undef', '-D__DTS__', '-x', 'assembler-with-cpp', '-P',
                    str(tree / DTS_DIR / (board + '.dts')), '-o', str(pre)], check=True)
    run = subprocess.run([str(dtc), '-q', '-@', '-I', 'dts', '-O', 'dtb', '-o', str(dtb),
                          str(pre)], capture_output=True, text=True)
    if run.returncode:
        raise RuntimeError('%s: dtc failed:\n%s' % (board, run.stderr))
    return dtb


def ref_tree(ref, work):
    """Extract the DT sources of a git ref (kernel/ subtree) into work."""
    dest = work / ('ref-' + ref)
    if dest.exists():
        shutil.rmtree(dest)
    dest.mkdir(parents=True)
    prefix = subprocess.check_output(['git', 'rev-parse', '--show-prefix'], cwd=ROOT,
                                     text=True).strip()
    paths = [prefix + p for p in (DTS_DIR, 'include/dt-bindings', 'scripts/dtc/include-prefixes')]
    top = subprocess.check_output(['git', 'rev-parse', '--show-toplevel'], cwd=ROOT,
                                  text=True).strip()
    archive = subprocess.run(['git', 'archive', '--format=tar', ref] + paths, cwd=top,
                             capture_output=True, check=True).stdout
    subprocess.run(['tar', '-x', '-C', str(dest)], input=archive, check=True)
    return dest / prefix if prefix else dest


def dts_text(dtc, dtb):
    return subprocess.run([str(dtc), '-q', '-I', 'dtb', '-O', 'dts', '-s', str(dtb)],
                          capture_output=True, text=True, check=True).stdout


# ------------------------------------------------------------------- checks
class Audit:
    def __init__(self):
        self.rows = []

    def check(self, board, key, ok, detail):
        self.rows.append(dict(board=board, key=key, ok=bool(ok), detail=detail))
        return ok

    def failures(self, board=None, prefix=None):
        return sorted(r['key'] for r in self.rows if not r['ok'] and
                      (board is None or r['board'] == board) and
                      (prefix is None or r['key'].startswith(prefix)))


def irq_numbers(node):
    cells = node.cells('interrupts') or []
    return tuple(cells[i + 2] for i in range(0, len(cells), 4))


def reg_base(node):
    cells = node.cells('reg') or []
    return (cells[0] << 32 | cells[1]) if len(cells) >= 2 else None


def audit_t6031(a, board, fdt, live):
    xbar_users = {}
    for n in range(4):
        name = 'dcpext%d' % n
        e = ENGINES[n]
        dcp = fdt.label(name)
        if not a.check(board, 'inv:present:' + name, dcp is not None, 'label %s' % name):
            continue
        a.check(board, 'inv:alias:' + name, fdt.alias(name) is dcp, 'aliases/%s' % name)
        a.check(board, 'inv:coproc:' + name, reg_base(dcp) == e['coproc'],
                'reg 0x%x (want 0x%x)' % (reg_base(dcp) or 0, e['coproc']))
        compat = dcp.strings('compatible')
        a.check(board, 'inv:compatible:' + name, compat[:1] == ['apple,t6031-dcpext'],
                'compatible %s' % compat)
        a.check(board, 'inv:dcp-index:' + name, dcp.cells('apple,dcp-index') == [n + 1],
                'apple,dcp-index %s' % dcp.cells('apple,dcp-index'))
        # PMP report
        pmp = fdt.phandles.get((dcp.cells('apple,pmp-report') or [0])[0])
        a.check(board, 'inv:pmp:' + name,
                pmp is not None and pmp.cells('reg') == [e['pmp']] and
                pmp.string('label') == 'pmp-dispext%d' % n,
                'pmp-report %s reg %s label %s' % (
                    pmp.path if pmp else None, pmp.cells('reg') if pmp else None,
                    pmp.string('label') if pmp else None))
        # FE -> CPU -> SYS
        def pd(node, prop='power-domains'):
            cells = node.cells(prop) if node else None
            return fdt.phandles.get(cells[0]) if cells else None
        fe = pd(dcp)
        cpu = pd(fe)
        sys_ = pd(cpu)
        chain = [x.string('label') if x else None for x in (fe, cpu, sys_)]
        want = ['dispext%d_fe' % n, 'dispext%d_cpu' % n, 'dispext%d_sys' % n]
        regs = [x.cells('reg')[0] if x else None for x in (fe, cpu, sys_)]
        a.check(board, 'inv:power-chain:' + name,
                chain == want and regs == [e['pmgr']['fe'], e['pmgr']['cpu'], e['pmgr']['sys']],
                'FE->CPU->SYS %s regs %s' % (chain, [hex(r) if r else r for r in regs]))
        a.check(board, 'inv:reset-cpu:' + name, pd(dcp, 'resets') is cpu,
                'resets -> %s' % (pd(dcp, 'resets').string('label') if pd(dcp, 'resets') else None))
        mbox = fdt.phandles.get((dcp.cells('mboxes') or [0])[0])
        dart = fdt.phandles.get((dcp.cells('iommus') or [0])[0])
        a.check(board, 'inv:mbox-fe:' + name, mbox is not None and pd(mbox) is fe and
                irq_numbers(mbox) == e['mbox_irq'],
                'mbox %s irqs %s' % (mbox.path if mbox else None,
                                     irq_numbers(mbox) if mbox else None))
        a.check(board, 'inv:dart-fe:' + name, dart is not None and pd(dart) is fe and
                irq_numbers(dart) == (e['dart_irq'],) and
                (dcp.cells('iommus') or [0, 0])[1] == 5,
                'dart %s irqs %s sid %s' % (dart.path if dart else None,
                                            irq_numbers(dart) if dart else None,
                                            (dcp.cells('iommus') or [None, None])[1]))
        # Live omaxy cross-check (hardware facts only).
        if live is not None:
            lnode = live.by_unit('apple,t6031-dcpext', e['coproc'])
            a.check(board, 'inv:live-coproc:' + name, lnode is not None,
                    'live dcp@%x %s' % (e['coproc'], 'found' if lnode else 'missing'))
            if mbox is not None:
                lm = live.find(mbox.path)
                a.check(board, 'inv:live-mbox-irq:' + name,
                        lm is not None and irq_numbers(lm) == irq_numbers(mbox),
                        'live %s irqs %s' % (mbox.path, irq_numbers(lm) if lm else None))
            if dart is not None:
                ld = live.find(dart.path)
                a.check(board, 'inv:live-dart-irq:' + name,
                        ld is not None and irq_numbers(ld) == irq_numbers(dart),
                        'live %s irqs %s' % (dart.path, irq_numbers(ld) if ld else None))
            lp = [x for x in live.root.walk()
                  if x.string('label') == 'pmp-dispext%d' % n and x.cells('reg')]
            a.check(board, 'inv:live-pmp:' + name,
                    len(lp) == 1 and lp[0].cells('reg') == [e['pmp']],
                    'live pmp-dispext%d reg %s' % (n, lp[0].cells('reg') if lp else None))
        # Type-C mux indices
        names = dcp.strings('mux-control-names')
        ctrls = dcp.cells('mux-controls') or []
        typec = [(names[i], ctrls[2 * i], ctrls[2 * i + 1]) for i in range(len(names))
                 if names[i] in ('typec0', 'typec1', 'typec2')]
        idx = dcp.cells('apple,typec-mux-indices') or []
        a.check(board, 'inv:typec-ports:' + name,
                [t[0] for t in typec] == ['typec0', 'typec1', 'typec2'] and
                all(t[2] == 0 for t in typec) and len(idx) == 3 and
                dcp.cells('apple,typec-dptx-phys') == [0, 1, 2],
                'typec ctls %s mux-indices %s' % ([t[0] for t in typec], idx))
        for (pname, ph, _), mi in zip(typec, idx):
            xbar = fdt.phandles.get(ph)
            xbar_users.setdefault(xbar.string('__label') or xbar.path, []).append((name, mi))
        if n == 0:
            a.check(board, 'inv:mux-unit0:dcpext0', idx == [0, 0, 0],
                    'dcpext0 apple,typec-mux-indices %s' % idx)
        else:
            a.check(board, 'goal:mux-indices:' + name, idx == [TARGET_MUX[n]] * 3,
                    '%s apple,typec-mux-indices %s (want <%d %d %d>)' %
                    ((name, idx) + (TARGET_MUX[n],) * 3))
        status = dcp.string('status')
        if n == 0:
            a.check(board, 'inv:status:dcpext0', status == 'disabled',
                    'dcpext0 status %r' % status)
        else:
            a.check(board, 'goal:status:' + name, status == 'disabled',
                    '%s status %r (want "disabled", display-gate owned)' % (name, status))
        # Reciprocal Type-C endpoints.
        routes = dcp.child('typec-routes')
        got = []
        for route in (routes.children if routes else []):
            port = route.child('port')
            ep = port.child('endpoint') if port else None
            remote = fdt.phandles.get((ep.cells('remote-endpoint') or [0])[0]) if ep else None
            back = fdt.phandles.get((remote.cells('remote-endpoint') or [0])[0]) if remote else None
            conn = remote.parent.parent.parent if remote else None
            got.append((route.name, conn.string('label') or conn.name if conn else None,
                        remote.name if remote else None, back is ep))
        want_routes = [('route@%d' % k, None, 'endpoint@%d' % n, True) for k in range(3)]
        a.check(board, 'inv:typec-reciprocal:' + name,
                len(got) == 3 and all(g[0] == w[0] and g[2] == w[2] and g[3]
                                      for g, w in zip(got, want_routes)),
                'routes %s' % got)
    # Per-crossbar mux-index uniqueness (unit 0: even, < 8, distinct).
    sym = fdt.root.child('__symbols__')
    path_label = {v.rstrip(b'\0').decode(): k for k, v in sym.props.items()} if sym else {}
    for xbar_path, users in sorted(xbar_users.items()):
        label = path_label.get(xbar_path, xbar_path)
        values = [u[1] for u in users]
        a.check(board, 'goal:xbar-even:' + label,
                len(set(values)) == len(values) and all(v % 2 == 0 and v < 8 for v in values),
                '%s users %s' % (label, users))
        a.check(board, 'inv:xbar-range:' + label, all(v < 8 for v in values),
                '%s mux indices < 8: %s' % (label, values))
    # HDMI (atcphy3 <-> dcpext0), J516C fixed; J514C parity advisory.
    atc3 = fdt.label('atcphy3')
    dcp0 = fdt.label('dcpext0')
    ep = None
    if atc3 is not None and atc3.child('ports') and atc3.child('ports').child('port@2'):
        ep = atc3.child('ports').child('port@2').child('endpoint')
    if ep is None:
        atc3 = None
    if atc3 is not None:
        remote = fdt.phandles.get(ep.cells('remote-endpoint')[0])
        back = fdt.phandles.get(remote.cells('remote-endpoint')[0])
        a.check(board, 'inv:hdmi-reciprocal', remote.parent.parent.parent is dcp0 and back is ep,
                'atcphy3 port@2 -> %s -> %s' % (remote.path, back.path))
        names = dcp0.strings('mux-control-names')
        a.check(board, 'inv:hdmi-dcpext0',
                names[:1] == ['dp-xbar'] and dcp0.cells('mux-index') == [0] and
                dcp0.cells('apple,dptx-phy') == [3] and
                dcp0.string('apple,connector-type') == 'HDMI-A',
                'dcpext0 HDMI dp-xbar mux-index %s dptx-phy %s' % (
                    dcp0.cells('mux-index'), dcp0.cells('apple,dptx-phy')))
    a.check(board, 'advisory:hdmi-present', atc3 is not None,
            'atcphy3 HDMI %s' % ('described' if atc3 is not None else
                                 'NOT described (J514C HDMI parity, WAVE1 RC-2)'))


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--mode', choices=('baseline', 'target'), required=True)
    parser.add_argument('--live-dtb', type=Path, default=DEFAULT_LIVE)
    parser.add_argument('--no-live', action='store_true', help='skip the omaxy cross-check')
    parser.add_argument('--drift-ref', default='1a7ab9adbe32')
    parser.add_argument('--tree', type=Path, default=ROOT,
                        help='kernel tree to audit (default: this one)')
    parser.add_argument('--strict-j514c-hdmi', action='store_true',
                        help='make J514C HDMI parity a hard check')
    parser.add_argument('--out', type=Path)
    parser.add_argument('--json', action='store_true')
    args = parser.parse_args()

    tmp = None
    if args.out is None:
        tmp = tempfile.TemporaryDirectory(prefix='t6031-dtb-audit-')
        args.out = Path(tmp.name)
    args.out.mkdir(parents=True, exist_ok=True)
    dtc = build_dtc(args.out)
    a = Audit()
    dtbs = {}
    for board in BOARDS:
        try:
            dtbs[board] = compile_board(dtc, args.tree, board, args.out)
            a.check(board, 'inv:compile', True, 'kernel dtc ok (%d bytes)' %
                    dtbs[board].stat().st_size)
        except (RuntimeError, subprocess.CalledProcessError) as err:
            a.check(board, 'inv:compile', False, str(err))
    live = None
    if not args.no_live:
        if not args.live_dtb.exists():
            a.check('live', 'inv:live-dtb', False, 'missing %s' % args.live_dtb)
        else:
            live = Fdt(args.live_dtb.read_bytes())
            a.check('live', 'inv:live-dtb',
                    live.root.strings('compatible')[:2] == ['apple,j516c', 'apple,t6031'],
                    'live root %s' % live.root.strings('compatible'))
    for board in T6031_BOARDS:
        if board in dtbs:
            fdt = Fdt(dtbs[board].read_bytes())
            audit_t6031(a, board, fdt, live if board == 't6031-j516c' else None)
    # Drift against the reference build.
    ref = ref_tree(args.drift_ref, args.out)
    refout = args.out / 'ref-dtb'
    refout.mkdir(exist_ok=True)
    drift_diffs = {}
    for board in DRIFT_BOARDS + T6031_BOARDS:
        if board not in dtbs:
            continue
        base = compile_board(dtc, ref, board, refout)
        old, new = dts_text(dtc, base), dts_text(dtc, dtbs[board])
        diff = list(difflib.unified_diff(old.splitlines(), new.splitlines(),
                                         'ref/' + board, 'tree/' + board, lineterm='', n=1))
        drift_diffs[board] = diff
        if board in DRIFT_BOARDS:
            a.check(board, 'inv:no-drift', not diff,
                    'identical to %s' % args.drift_ref if not diff else
                    '%d diff lines vs %s' % (len(diff), args.drift_ref))
        else:
            a.check(board, 'info:drift', True, '%d diff lines vs %s' % (len(diff), args.drift_ref))

    hard_fail = []
    for r in a.rows:
        if r['ok']:
            continue
        if r['key'].startswith('inv:'):
            hard_fail.append(r)
        elif r['key'].startswith('goal:') and args.mode == 'target':
            hard_fail.append(r)
        elif r['key'] == 'advisory:hdmi-present' and args.strict_j514c_hdmi:
            hard_fail.append(r)
    if args.mode == 'baseline':
        for board in T6031_BOARDS:
            got = a.failures(board, 'goal:')
            want = BASELINE_DELTAS[board]
            if got != want:
                hard_fail.append(dict(board=board, key='baseline:deltas', ok=False,
                                      detail='Goal 1 deltas %s != expected %s' % (got, want)))

    for r in a.rows:
        tag = 'PASS' if r['ok'] else ('DELTA' if r['key'].startswith('goal:') and
                                      args.mode == 'baseline' else
                                      'WARN' if r['key'].startswith('advisory:') else 'FAIL')
        print('%-5s %-12s %-34s %s' % (tag, r['board'], r['key'], r['detail']))
    for board, diff in drift_diffs.items():
        if diff and board in DRIFT_BOARDS:
            print('\n'.join(['--- drift: ' + board] + diff[:80]))
    if args.mode == 'baseline':
        print('\nGoal 1 deltas on this tree (must equal the baseline set):')
        for board in T6031_BOARDS:
            for r in a.rows:
                if r['board'] == board and r['key'].startswith('goal:') and not r['ok']:
                    print('  %s %s: %s' % (board, r['key'], r['detail']))
    summary = dict(mode=args.mode, checks=len(a.rows),
                   passed=sum(r['ok'] for r in a.rows),
                   hard_failures=[f['board'] + ':' + f['key'] for f in hard_fail],
                   goal_deltas={b: a.failures(b, 'goal:') for b in T6031_BOARDS},
                   advisories=[r['board'] + ':' + r['key'] for r in a.rows
                               if r['key'].startswith('advisory:') and not r['ok']],
                   dtb_sha256={b: hashlib.sha256(p.read_bytes()).hexdigest()
                               for b, p in dtbs.items()})
    (args.out / 'audit.json').write_text(json.dumps(dict(summary=summary, rows=a.rows),
                                                    indent=2) + '\n')
    if args.json:
        print(json.dumps(summary, indent=2))
    for f in hard_fail:
        if f['key'] == 'baseline:deltas':
            print('FAIL %s %s: %s' % (f['board'], f['key'], f['detail']))
    print('\n%s: %s mode, %d/%d checks pass, %d hard failure(s)' % (
        'PASS' if not hard_fail else 'FAIL', args.mode, summary['passed'], summary['checks'],
        len(hard_fail)))
    return 1 if hard_fail else 0


if __name__ == '__main__':
    sys.exit(main())
