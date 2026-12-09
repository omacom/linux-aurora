#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Golden vectors for the T6031 / DCP 14.7 dual-pipe (VFTGMerge) contract.

  --mode reference      Build tools/asahi/dcp-v14-split/tests.c against the
                        embedded reference model (dcp-split-v14-ref.h), then
                        prove every mutation of the model is caught.
  --header PATH         Build the same vectors against a production header
                        (drivers/gpu/drm/apple/dcp-split-v14.h). Mutations
                        whose anchor text exists in that header are applied
                        too; the others are reported as not applicable.

Covered: the 0e 0c 08 00 directional peer table (16 ordered pairs, 6 legal
edges, self/downward/panel/die/busy/manual-DART refusals, lowest-free pick),
the 144-byte SetTiledDisplayHints reply (+0x60 main, +0x64 peer, +0x68 u8
extraPipes keeping +0x69..+0x6b, caps 6144/1438000000/1274019840 at +0x6c/
+0x70/+0x74, status 0 at +0x80, +0x40/+0x44 rate decode, HPD removal echo,
tiled refusal), getExtraPipeCount, A362 half timing, D115/D116 ev1/ev2 and
the relay, A357/A358 max sync, A366 dsc bit, the NormalModeActive barrier,
teardown and FB retirement.
"""
import argparse
import hashlib
import json
from pathlib import Path
import resource
import shutil
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
DIR = ROOT / 'tools/asahi/dcp-v14-split'
REFERENCE = DIR / 'dcp-split-v14-ref.h'

# name: [(old, new), ...]; each old must occur exactly once in the header.
MUTATIONS = {
    'peer-self-allowed': [('0x0e, 0x0c, 0x08, 0x00,', '0x0f, 0x0c, 0x08, 0x00,')],
    'peer-downward-allowed': [('0x0e, 0x0c, 0x08, 0x00,', '0x0e, 0x0d, 0x08, 0x00,')],
    'peer-helper3-main': [('0x0e, 0x0c, 0x08, 0x00,', '0x0e, 0x0c, 0x08, 0x01,')],
    'peer-busy-ignored': [('\tif (peer->busy)\n\t\treturn DCP_V14_SPLIT_REJ_BUSY;\n', '')],
    'peer-manual-dart-ignored': [('if (main->manual_dart || peer->manual_dart)',
                                  'if (main->manual_dart)')],
    'peer-die-ignored': [('if (main->die != peer->die)', 'if (0)')],
    'peer-panel-ignored': [('if (main->panel || peer->panel)', 'if (0)')],
    'pick-highest': [('for (u32 i = 0; i < nr; i++)\n\t\tif (dcp_v14_split_peer_reject',
                      'for (u32 i = nr; i-- > 0;)\n\t\tif (dcp_v14_split_peer_reject')],
    'extra-off-by-one': [('return value ? (value - 1) / cap : 0;', 'return value / cap;')],
    'extra-signed-pclk': [('u32 t = dcp_v14_split_extra_one(total, DCP_V14_SPLIT_MAX_TOTAL);',
                           'u32 t = (s32)total < 0 ? 0 : '
                           'dcp_v14_split_extra_one(total, DCP_V14_SPLIT_MAX_TOTAL);')],
    'extra-ignores-width': [('u32 m = w > t ? w : t;', 'u32 m = t; (void)w;')],
    'interlace-ignored': [('if (extra != 1 || (m->width & 1) || m->interlaced)',
                           'if (extra != 1 || (m->width & 1))')],
    'odd-width-accepted': [('if (extra != 1 || (m->width & 1) || m->interlaced)',
                            'if (extra != 1 || m->interlaced)')],
    'three-pipes-accepted': [('if (extra != 1 || (m->width & 1) || m->interlaced)',
                              'if ((m->width & 1) || m->interlaced)')],
    'tiles-v-ignored': [('if (m->tiles_h > 1 || m->tiles_v > 1)', 'if (m->tiles_h > 1)')],
    'extra-pipes-word-store': [('buf[DCP_V14_HINT_EXTRA_PIPES] = grant ? 1 : 0;',
                                'put_unaligned_le32(grant ? 1 : 0, '
                                'buf + DCP_V14_HINT_EXTRA_PIPES);')],
    'ufp-fields-swapped': [('#define DCP_V14_HINT_MAIN_UFP\t\t0x60',
                            '#define DCP_V14_HINT_MAIN_UFP\t\t0x64'),
                           ('#define DCP_V14_HINT_PEER_UFP\t\t0x64',
                            '#define DCP_V14_HINT_PEER_UFP\t\t0x60')],
    'rates-swapped': [('#define DCP_V14_HINT_TOTAL_RATE\t\t0x40',
                       '#define DCP_V14_HINT_TOTAL_RATE\t\t0x44'),
                      ('#define DCP_V14_HINT_ACTIVE_RATE\t0x44',
                       '#define DCP_V14_HINT_ACTIVE_RATE\t0x40')],
    'removal-sets-valid': [('if (!r.valid)\n\t\treturn DCP_V14_HINT_REMOVAL;',
                            'if (!r.valid) {\n\t\tput_unaligned_le32(1, buf);\n'
                            '\t\treturn DCP_V14_HINT_REMOVAL;\n\t}')],
    'removal-zeroes-allocation': [('if (!r.valid)\n\t\treturn DCP_V14_HINT_REMOVAL;',
                                   'if (!r.valid) {\n\t\tbuf[DCP_V14_HINT_EXTRA_PIPES] = 0;\n'
                                   '\t\treturn DCP_V14_HINT_REMOVAL;\n\t}')],
    'status-not-written': [('put_unaligned_le32(0, buf + DCP_V14_HINT_STATUS);', '')],
    'cap-width': [('#define DCP_V14_SPLIT_MAX_WIDTH\t\t6144u',
                   '#define DCP_V14_SPLIT_MAX_WIDTH\t\t6143u')],
    'cap-active': [('#define DCP_V14_SPLIT_MAX_ACTIVE\t1274019840u',
                    '#define DCP_V14_SPLIT_MAX_ACTIVE\t1274019841u')],
    'grant-ignores-direction': [('dcp_v14_split_classify(&m) == DCP_V14_SPLIT_DUAL &&\n'
                                 '\t\tdcp_v14_split_peer_allowed(main_ufp, peer_ufp);',
                                 'dcp_v14_split_classify(&m) == DCP_V14_SPLIT_DUAL;')],
    'short-payload-accepted': [('if (len < DCP_V14_HINTS_LEN)\n\t\treturn -EINVAL;\n\tr->valid',
                                'if (len < 0x48)\n\t\treturn -EINVAL;\n\tr->valid')],
    'half-word0': [('{ 0x04, 0x08, 0x0c, 0x10, 0x14, 0x1c, 0x44 }',
                    '{ 0x00, 0x04, 0x08, 0x0c, 0x10, 0x14, 0x1c, 0x44 }')],
    'half-vertical': [('{ 0x04, 0x08, 0x0c, 0x10, 0x14, 0x1c, 0x44 }',
                       '{ 0x04, 0x08, 0x0c, 0x10, 0x14, 0x1c, 0x28, 0x44 }')],
    'half-skips-0x1c': [('{ 0x04, 0x08, 0x0c, 0x10, 0x14, 0x1c, 0x44 }',
                         '{ 0x04, 0x08, 0x0c, 0x10, 0x14, 0x44 }')],
    'half-signed-as-unsigned': [
        ('put_unaligned_le32((u32)((s32)get_unaligned_le32(full + DCP_V14_TIMING_SIGNED) / 2),',
         'put_unaligned_le32(get_unaligned_le32(full + DCP_V14_TIMING_SIGNED) / 2,')],
    'half-signed-shift': [
        ('(s32)get_unaligned_le32(full + DCP_V14_TIMING_SIGNED) / 2)',
         '(s32)get_unaligned_le32(full + DCP_V14_TIMING_SIGNED) >> 1)')],
    'half-odd-pclk-accepted': [('\t    (get_unaligned_le32(full + DCP_V14_TIMING_PCLK) & 1) ||\n',
                                '')],
    'id-double-offset': [('if (id >= DCP_V14_SPLIT_ID_OFFSET)\n\t\treturn -EINVAL;',
                          'if (id > U32_MAX - DCP_V14_SPLIT_ID_OFFSET)\n\t\treturn -EINVAL;')],
    'ids-swapped': [('put_unaligned_le32(tid, req + DCP_V14_A362_TIMING_ID);',
                     'put_unaligned_le32(cid, req + DCP_V14_A362_TIMING_ID);')],
    'a362-ok-nonzero': [('get_unaligned_le32(out + DCP_V14_A362_OK) == 1;',
                         'get_unaligned_le32(out + DCP_V14_A362_OK) != 0;')],
    'ev2-x-stored': [('*val = r->main ? 0 : r->half_width;', '*val = r->table[para];')],
    'ev2-reads-own': [('ret = peer ? dcp_v14_split_tiling_value(peer, para, val)',
                       'ret = peer ? dcp_v14_split_tiling_value(own, para, val)')],
    'ev2-primary-stored': [('*val = r->main ? 1 : 0;', '*val = r->table[para];')],
    'relay-twice': [('own->relay_armed && !own->relay_done', 'own->relay_armed')],
    'relay-on-helper': [('if (own->main && ev == 2 && para == DCP_V14_TILING_STATE',
                         'if (ev == 2 && para == DCP_V14_TILING_STATE'),
                        ('if (own->main && para == DCP_V14_TILING_STATE && val',
                         'if (para == DCP_V14_TILING_STATE && val')],
    'relay-on-ev1': [('if (own->main && ev == 2 && para == DCP_V14_TILING_STATE',
                      'if (own->main && para == DCP_V14_TILING_STATE')],
    'swap-sync-min': [('return mctr > hctr ? mctr : hctr;', 'return mctr < hctr ? mctr : hctr;')],
    'swap-sync-main-only': [('*set_main = mctr < hctr;', '*set_main = false;')],
    'dsc-nonzero': [('return dsc_on & 1;', 'return dsc_on != 0;')],
    'barrier-main-only': [('if (sm->helper_normal && sm->main_normal) {',
                           'if (sm->main_normal) {')],
    'barrier-either': [('if (sm->helper_normal && sm->main_normal) {',
                        'if (sm->helper_normal || sm->main_normal) {')],
    'timeout-no-latch': [('\t\tsm->latched_off = true;\n', '')],
    'replug-keeps-latch': [('\t\tsm->latched_off = false;\n', '')],
    'teardown-leaks-peer': [('sm->state = DCP_V14_SPLIT_IDLE;\n\t\tsm->peer_reserved = false;\n'
                             '\t\tsm->helper_normal',
                             'sm->state = DCP_V14_SPLIT_IDLE;\n\t\tsm->helper_normal')],
    'teardown-skips-a472': [('\t} else if (sm->state != DCP_V14_SPLIT_IDLE) {\n'
                             '\t\tsm->state = DCP_V14_SPLIT_TEARDOWN;',
                             '\t} else if (sm->state != DCP_V14_SPLIT_IDLE) {\n'
                             '\t\tsm->state = DCP_V14_SPLIT_IDLE;')],
    'drop-keeps-live': [('\tsm->mode_live = false;\n\tif (sm->state == DCP_V14_SPLIT_RESERVED)',
                         '\tif (sm->state == DCP_V14_SPLIT_RESERVED)')],
    'reserved-not-released': [('\t\tsm->state = DCP_V14_SPLIT_IDLE;\n\t\tsm->peer_reserved = false;\n'
                               '\t} else',
                               '\t\tsm->state = DCP_V14_SPLIT_IDLE;\n\t} else')],
    'unbind-allows-grant': [('if (sm->unbinding)\n\t\t\treturn -ENODEV;', 'if (0)\n\t\t\treturn -ENODEV;')],
    'fb-early-release': [('if (main_done && helper_done)\n\t\treturn 1;',
                          'if (main_done)\n\t\treturn 1;')],
    'fb-unbounded': [('if (q->n >= DCP_V14_SPLIT_FB_STASH) {', 'if (q->n > DCP_V14_SPLIT_FB_STASH) {')],
    'fb-teardown-keeps': [('\tq->n = 0;\n\treturn n;', '\treturn n;')],
}


def no_core():
    resource.setrlimit(resource.RLIMIT_CORE, (0, 0))


def build_and_run(header, out, name):
    binary = out / name
    cmd = ['cc', '-std=gnu11', '-g', '-O1', '-Wall', '-Wextra', '-Werror',
           '-fsanitize=address,undefined', '-fno-omit-frame-pointer',
           '-fno-sanitize-recover=undefined',
           '-I', str(DIR / 'shim'), '-I', str(header.parent),
           '-DDCP_SPLIT_HEADER="%s"' % header, str(DIR / 'tests.c'), '-o', str(binary)]
    comp = subprocess.run(cmd, capture_output=True, text=True)
    if comp.returncode:
        return dict(stage='compile', exit=comp.returncode, output=comp.stderr)
    try:
        run = subprocess.run([str(binary)], capture_output=True, text=True, timeout=60,
                             preexec_fn=no_core)
    except subprocess.TimeoutExpired:
        return dict(stage='run', exit=-1, output='timeout')
    return dict(stage='run', exit=run.returncode, output=run.stdout + run.stderr)


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    group = parser.add_mutually_exclusive_group()
    group.add_argument('--mode', choices=('reference',), default=None)
    group.add_argument('--header', type=Path,
                       help='production dcp-split-v14.h to verify instead of the reference')
    parser.add_argument('--out', type=Path)
    parser.add_argument('--no-mutations', action='store_true')
    args = parser.parse_args()
    header = (args.header or REFERENCE).resolve()
    if not header.exists():
        sys.exit('missing header: %s' % header)
    tmp = None
    if args.out is None:
        tmp = tempfile.TemporaryDirectory(prefix='dcp-v14-split-')
        args.out = Path(tmp.name)
    args.out.mkdir(parents=True, exist_ok=True)

    text = header.read_text()
    print('header: %s (sha256 %s)' % (header, hashlib.sha256(text.encode()).hexdigest()[:16]))
    base = build_and_run(header, args.out, 'golden')
    print(base['output'], end='')
    failed = base['exit'] != 0
    if failed:
        print('FAIL: golden vectors (%s stage, exit %d)' % (base['stage'], base['exit']))

    results = {}
    if not args.no_mutations and not failed:
        mdir = args.out / 'mutants'
        for name, edits in MUTATIONS.items():
            mutated, applicable = text, True
            for old, new in edits:
                count = mutated.count(old)
                if count != 1:
                    applicable = False
                    break
                mutated = mutated.replace(old, new)
            if not applicable:
                if args.header is None:
                    print('FAIL stale mutation (reference): %s' % name)
                    failed = True
                results[name] = 'not-applicable'
                continue
            hdir = mdir / name
            if hdir.exists():
                shutil.rmtree(hdir)
            # Keep sibling headers resolvable for production headers.
            shutil.copytree(header.parent, hdir, ignore=shutil.ignore_patterns('*.c', '*.o'))
            (hdir / header.name).write_text(mutated)
            res = build_and_run(hdir / header.name, args.out, 'mutant-' + name)
            killed = res['exit'] != 0
            results[name] = 'killed' if killed else 'SURVIVED'
            first = next((line for line in res['output'].splitlines()
                          if line.startswith('FAIL [') or 'error' in line), res['stage'])
            print('%s negative control: %-28s %s' % ('PASS' if killed else 'FAIL', name,
                                                    first.strip()[:110]))
            failed |= not killed
    killed = sum(v == 'killed' for v in results.values())
    receipt = dict(header=str(header), header_sha256=hashlib.sha256(text.encode()).hexdigest(),
                   tests_sha256=hashlib.sha256((DIR / 'tests.c').read_bytes()).hexdigest(),
                   golden_exit=base['exit'], golden_output=base['output'],
                   mutations=results, killed=killed,
                   applicable=sum(v != 'not-applicable' for v in results.values()))
    (args.out / 'receipt.json').write_text(json.dumps(receipt, indent=2) + '\n')
    print('%s: %s, golden %s, %d/%d mutations killed%s' % (
        'FAIL' if failed else 'PASS', 'reference' if args.header is None else 'header',
        'pass' if base['exit'] == 0 else 'FAIL', killed, receipt['applicable'],
        '' if args.header is None else
        ' (%d not applicable)' % (len(results) - receipt['applicable'])))
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
