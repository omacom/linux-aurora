#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Host tests for dcp-push-sizes.py that need no kernel build.

The control instruments a made-up preprocessed source, reconciles made-up
records with its call sites and classifies them against a made-up method
table and facts: each status (ok, MISMATCH, no-fact, not-in-table) must come
out where it belongs, with the counts the summary prints. A call through a
method entry of its own (a character tag, the function's own before the
file's) and a dcp_peer_call() with a literal tag are compared by that tag.
Each --mutation changes one input and must make the control fail: a fact
size, a table entry, a record lost from a function the object still defines
(an error), a function the compiler dropped (its call comes back as
not-compiled), peer calls not recognised, or a function's own method entry
looked up in the whole file. The 27.x half: entries filled in by
iomfb_v27_tag() and the stream/both peer helpers are recorded by their 27.0
tag and marked renumbered ("~"), and --tag-table maps each to the engine
table's tag of the same handle; an entry declared with a character tag is
sent as written and never mapped. A run without the map, without fill-ins,
with the 26.6 argument positions for every helper, or mapping the declared
literals too (map-literals) must fail. A record lost from a GCC clone of a defined
function (foo.constprop.0) is lost, not dropped (mutation clone-names).

Usage: tools/aurora-fwabi/dcp-push-sizes-tests.py [--mutation NAME]
"""
import argparse
import contextlib
import importlib.util
import io
import re
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location('dcp_push_sizes', HERE / 'dcp-push-sizes.py')
dps = importlib.util.module_from_spec(spec)
spec.loader.exec_module(dps)

SOURCE = '''# 1 "drivers/gpu/drm/apple/iomfb_template.c"
int dcp_push(struct apple_dcp *dcp, int ctx, int h, long in, long out);
static void a(void *d) { dcp_push(d, 0, dcpep_alpha, 8, 4); }
static void b(void *d) { dcp_push(d, 0, dcpep_beta, 16, 4); }
static void c(void *d) { dcp_push_try(d, 0, iomfbep_gamma, 0, 4); }
static void __attribute__((unused)) e(void *d) { if (d) { dcp_push(d, 0, dcpep_delta, 4, 0); } }
static void f(void *d) { dcp_push(d, 0, dcpep_eps, 12, 12); }
static const struct dcp_method_entry m_zeta = { .name = "zeta", .tag = { 'A', '1', '0', '4' }, };
static int dcp_peer_call(struct apple_dcp *dcp, const char *tag, void *in, long in_size, void *out, long out_size);
static void g(void *d) { dcp_push(d, 0, &m_zeta, 4, 4); }
static void h(void *d) { struct dcp_method_entry method = { .tag = { 'A', '1', '0', '5' } }; dcp_push(d, 0, &method, 8, 0); }
static void i(void *d) { struct dcp_method_entry method = { .tag = { 'A', '1', '0', '6' } }; dcp_push(d, 0, &method, 4, 8); }
static void p(void *d) { dcp_peer_call(d, "A103", 0, 12, 0, 12); }
'''
TABLE = '''
	IOMFB_METHOD("A100", dcpep_alpha),
	IOMFB_METHOD("A101", dcpep_beta),
	IOMFB_METHOD("A102", iomfbep_gamma),
	IOMFB_METHOD("A103", dcpep_eps),
'''
FACTS = {'A100': (8, 4), 'A101': (12, 4), 'A103': (12, 12), 'A104': (4, 4), 'A105': (8, 0), 'A106': (4, 8)}
WANT = {'ok': 6, 'MISMATCH': 1, 'no-fact': 1, 'not-in-table': 1}
SIZES = {'dcpep_alpha': (8, 4), 'dcpep_beta': (16, 4), 'iomfbep_gamma': (0, 4), 'dcpep_delta': (4, 0),
         'dcpep_eps': (12, 12), 'A104': (4, 4), 'A105': (8, 0), 'A106': (4, 8), 'A103': (12, 12)}


# 27.x peer code: literal 27.0 tags that iomfb_v27_tag() renumbers for the engine's table.
SOURCE27 = '''# 1 "drivers/gpu/drm/apple/dcp-peer-x-v27.inc"
static void q(void *d) { struct dcp_method_entry method = { .name = "q" }; iomfb_v27_tag(0, "A107", method.tag); dcp_push(d, 0, &method, 4, 0); }
static void r(void *d) { dcp_peer_video_call_stream(d, 1, "A108", 0, 8, 0, 4); }
static void s(void *d) { dcp_peer_both_v27(d, d, "A108", 0, 8, 0, 4, 1); }
static void t(void *d) { struct dcp_method_entry method = { .tag = { 'A', '1', '0', '8' } }; dcp_push(d, 0, &method, 4, 4); }
'''
TAG_TABLE = '''
	IOMFB_METHOD("A107", dcpep_kappa),
	IOMFB_METHOD("A108", dcpep_lambda),
'''
TABLE27 = '''
	IOMFB_METHOD("A207", dcpep_kappa),
	IOMFB_METHOD("A208", dcpep_lambda),
'''
FACTS27 = {'A107': (8, 8), 'A108': (4, 4), 'A207': (4, 0), 'A208': (8, 4)}


def run27(mutation):
    """Each literal 27.0 tag is compared as the engine table's tag of the same handle."""
    tag_table = TAG_TABLE
    if mutation == 'no-tag-table':
        tag_table = None
    elif mutation == 'no-fill':
        whole = dps.char_tag
        dps.char_tag = lambda *a, **k: whole(*a, **dict(k, filled=False))
    elif mutation == 'peer-args':
        dps.PEER = {k: (1, 3, 5, v[3]) for k, v in dps.PEER.items()}
    elif mutation == 'map-literals':
        renumbered = dps.resolve
        dps.resolve = lambda h, h2t, t2h: renumbered(dps.RENUMBERED + h if re.fullmatch(r'A\d{3}', h) else h, h2t, t2h)
    text, sites = dps.instrument(SOURCE27)
    assert [s[0] for s in sites] == ['~A107', '~A108', '~A108', 'A108'], sites
    recs = [(h, *{'~A107': (4, 0), '~A108': (8, 4), 'A108': (4, 4)}[h], f, line) for h, f, line, _fn in sites]
    with contextlib.redirect_stdout(io.StringIO()):
        bad, counts = dps.compare(recs, TABLE27, FACTS27, tag_table)
    assert counts == {'ok': 4}, counts
    return counts


def run(mutation):
    if mutation == 'clone-names':
        dps.defined_functions = set
    if mutation == 'no-peer':
        dps.PEER = {}
    elif mutation == 'file-scope-tag':
        whole = dps.char_tag
        dps.char_tag = lambda src, name, start=0, end=None, prefix='': whole(src, name, prefix=prefix)
    text, sites = dps.instrument(SOURCE)
    assert [s[0] for s in sites] == ['dcpep_alpha', 'dcpep_beta', 'iomfbep_gamma', 'dcpep_delta',
                                     'dcpep_eps', 'A104', 'A105', 'A106', 'A103'], sites
    assert [s[2] for s in sites] == [2, 3, 4, 5, 6, 9, 10, 11, 12], sites
    assert [s[3] for s in sites] == ['a', 'b', 'c', 'e', 'f', 'g', 'h', 'i', 'p'], sites
    assert text.count('section(".fwabi_push")') == 9
    facts, table = dict(FACTS), TABLE
    # records as the object gives them back: (handle, in, out, file, line)
    recs = [(h, *SIZES[h], f, line) for h, f, line, _fn in sites]
    want, symbols = dict(WANT), {'a', 'b', 'c', 'e', 'f', 'g', 'h', 'i', 'p', 'unrelated'}
    if mutation == 'fact-size':
        facts['A100'] = (8, 8)
    elif mutation == 'unmapped':
        table = TABLE.replace('IOMFB_METHOD("A101", dcpep_beta),', '')
    elif mutation == 'drop-record':
        recs = recs[:-1]
    elif mutation == 'drop-function':
        recs, symbols = recs[:-1], symbols - {'p'}
    # A record lost from a GCC clone of a defined function is still lost.
    try:
        with contextlib.redirect_stderr(io.StringIO()):
            dps.reconcile(sites, recs[:-1], symbols - {'p'} | {'p.constprop.0'})
    except AssertionError:
        pass
    else:
        raise AssertionError('a record lost from a cloned function (p.constprop.0) passed as not-compiled')
    with contextlib.redirect_stderr(io.StringIO()):
        recs = dps.reconcile(sites, recs, symbols)
    with contextlib.redirect_stdout(io.StringIO()):
        bad, counts = dps.compare(recs, table, facts)
    assert counts == want, counts
    assert bad == want['MISMATCH'], bad
    return counts


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--mutation', choices=('fact-size', 'unmapped', 'drop-record', 'drop-function',
                                               'no-peer', 'file-scope-tag', 'no-tag-table', 'no-fill',
                                               'peer-args', 'clone-names', 'map-literals'))
    a = ap.parse_args()
    counts = run(a.mutation)
    run27(a.mutation)
    print('PASS: dcp-push-sizes classifies ' + ', '.join(f'{v} {k}' for k, v in sorted(counts.items()))
          + '; renumbered 27.0 tags map to the engine table, declared ones stay')
    return 0


if __name__ == '__main__':
    try:
        sys.exit(main())
    except AssertionError as e:
        tb = e.__traceback__
        while tb.tb_next:
            tb = tb.tb_next
        print(f'FAIL line {tb.tb_lineno} ({Path(tb.tb_frame.f_code.co_filename).name}): {e}')
        sys.exit(1)
