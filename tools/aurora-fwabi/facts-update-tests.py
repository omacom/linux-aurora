#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""facts-update.py must merge new builds and refuse to change released ones.

Control, for each kind on the facts files in the tree: re-merging a build
already in the file changes nothing; a new build with the same values is
recorded as the same interface (also / same_as / builds); a new build with
other values is appended; and the result still passes the generator check
where one applies. A fragment that changes a released build's values is a
conflict. A DCP build is in one interface per SoC group. Mutations: a merge
that overwrites instead of refusing, one that appends a duplicate instead of
recording the same interface, one that ignores build-name case and one that
ignores SoC groups must fail.

Usage: tools/aurora-fwabi/facts-update-tests.py [--mutation NAME]
"""
import argparse
import copy
import importlib.util
import json
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
HERE = Path(__file__).resolve().parent


def module(name):
    spec = importlib.util.spec_from_file_location(name.replace('-', '_'), HERE / f'{name}.py')
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


up = module('facts-update')
FILES = {
    'ane': 'drivers/accel/ane/ane-fw-facts.json',
    'ave': 'drivers/media/platform/apple/ave/ave-fw-facts.json',
    'gpu': 'drivers/gpu/drm/asahi/gpu-fw-facts.json',
    'dcp': 'drivers/gpu/drm/apple/dcp-fw-facts.json',
}


def load(kind):
    return json.loads((ROOT / FILES[kind]).read_text())


def fragments(kind, facts):
    """(already present, same values under a new build, new values, conflicting) fragments."""
    f = lambda body: {'kind': kind, **body}
    if kind in ('ane', 'ave'):
        e = facts['builds'][0]
        same = dict(e, build='99Z999')
        same.pop('also', None)
        other = dict(same, text_size=hex(int(e['text_size'], 16) + 0x4000))
        other['build'] = '99Z998'
        bad = dict(e, text_size=hex(int(e['text_size'], 16) + 0x4000))
        return (f({'builds': [copy.deepcopy(e)]}), f({'builds': [same]}),
                f({'builds': [other]}), f({'builds': [bad]}))
    if kind == 'gpu':
        b = next(x for x in facts['builds'] if 'chips' in x)
        other = copy.deepcopy(b['chips'])
        g = next(iter(other))
        # Every GPU entry has a version word (struct-model GPUs have nothing else).
        other[g]['version_word'] = hex(int(other[g]['version_word'], 16) ^ 1)
        return (f({'builds': [copy.deepcopy(b)]}), f({'builds': [dict(b, build='99Z999')]}),
                f({'builds': [{'build': '99Z998', 'chips': other}]}),
                f({'builds': [dict(b, chips=other)]}))
    name, i = next(iter(facts['interfaces'].items()))
    other = dict(i, builds=['99Z998'], methods=i['methods'][:-1])
    return (f({'interfaces': {name: copy.deepcopy(i)}}),
            f({'interfaces': {'99.9': dict(i, builds=['99Z999'])}}),
            f({'interfaces': {'99.8': other}}),
            f({'interfaces': {name: dict(i, methods=i['methods'][:-1])}}))


def refused(facts, frag, what):
    try:
        up.merge(facts, frag)
    except up.Conflict:
        return
    raise AssertionError(f'{what}: not refused')


def soc_groups(dcp):
    """A build is in one interface per SoC group, never twice in one group."""
    name, i = next((n, x) for n, x in dcp['interfaces'].items() if 'soc' not in x)
    soc = next(x for x in dcp['interfaces'].values() if 'soc' in x)
    f = copy.deepcopy(dcp)
    try:
        added = up.merge(f, {'kind': 'dcp', 'interfaces': {'99.7-x': {
            'soc': 'X', 'builds': list(i['builds']), 'methods': i['methods'][:-1]}}})
    except up.Conflict as e:
        raise AssertionError(f'dcp: a default-group build refused for another SoC group: {e}')
    assert added and f['interfaces']['99.7-x']['builds'] == i['builds'], \
        f'dcp: a default-group build refused for another SoC group: {added}'
    refused(f, {'kind': 'dcp', 'interfaces': {'99.6-x': {
        'soc': 'X', 'builds': [i['builds'][0]], 'methods': i['methods'][:-2]}}}, 'dcp build twice in one SoC group')
    f = copy.deepcopy(dcp)
    plain = {'builds': ['99Z996'], 'methods': soc['methods']}
    added = up.merge(f, {'kind': 'dcp', 'interfaces': {'99.5': plain}})
    assert added and f['interfaces'].get('99.5') == plain, \
        f'dcp: a default-group build joined a SoC interface with the same methods: {added}'


def edge_cases():
    """Build names in another case, partial overlaps and duplicates within a fragment."""
    dcp = load('dcp')
    name, i = next(iter(dcp['interfaces'].items()))
    known = i['builds'][-1]
    f = copy.deepcopy(dcp)
    added = up.merge(f, {'kind': 'dcp', 'interfaces': {'x': dict(i, builds=[known, '99Z997'])}})
    assert '99Z997' in f['interfaces'][name]['builds'] and added, f'dcp partial overlap dropped a build: {added}'
    refused(copy.deepcopy(dcp), {'kind': 'dcp', 'interfaces': {
        'x': dict(i, builds=[known.lower()], methods=i['methods'][:-1])}}, 'dcp lower-case released build')
    soc_groups(dcp)
    gpu = load('gpu')
    b = next(x for x in gpu['builds'] if 'chips' in x)
    other = copy.deepcopy(b['chips'])
    g = next(iter(other))
    other[g]['version_word'] = hex(int(other[g]['version_word'], 16) ^ 1)
    refused(copy.deepcopy(gpu), {'kind': 'gpu', 'builds': [
        {'build': b['build'].lower(), 'chips': other}]}, 'gpu lower-case released build')
    alias = next(x for x in gpu['builds'] if 'same_as' in x)
    refused(copy.deepcopy(gpu), {'kind': 'gpu', 'builds': [
        {'build': alias['build'].lower(), 'chips': other}]}, 'gpu same_as build with other values')
    f = copy.deepcopy(gpu)
    up.merge(f, {'kind': 'gpu', 'builds': [{'build': '99Z1', 'chips': other}, {'build': '99Z1', 'chips': other}]})
    assert sum(x['build'] == '99Z1' for x in f['builds']) == 1, 'gpu duplicate within a fragment appended twice'
    f = copy.deepcopy(gpu)
    up.merge(f, {'kind': 'gpu', 'builds': [{'build': '99Z2', 'chips': b['chips']}]})
    assert 'release' not in f['builds'][-1], 'same_as entry carries an empty release'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--mutation', choices=['overwrite', 'duplicate', 'case', 'soc-group'])
    a = ap.parse_args()
    if a.mutation == 'overwrite':
        up.Conflict = type('NeverRaised', (Exception,), {})
        real = up.merge_soc_builds
        up.MERGE['ane'] = lambda facts, frag: (facts['builds'].__setitem__(0, frag['builds'][0]), [])[1] \
            if any(e['build'] == frag['builds'][0]['build'] for e in facts['builds']) else real(facts, frag)
    if a.mutation == 'case':
        up.norm_build = lambda b: b
    if a.mutation == 'soc-group':
        up.same_group = lambda x, y: True
    if a.mutation == 'duplicate':
        up.MERGE['ane'] = lambda facts, frag: (facts['builds'].extend(frag['builds']), ['dup'])[1]
    for kind in FILES:
        facts = load(kind)
        present, same, new, bad = fragments(kind, facts)
        f = copy.deepcopy(facts)
        assert up.merge(f, present) == [] and f == facts, f'{kind}: re-merge changed the file'
        f = copy.deepcopy(facts)
        added = up.merge(f, same)
        assert len(added) == 1 and 'same' in added[0], f'{kind}: same values not recorded as the same interface: {added}'
        assert len(json.dumps(f)) - len(json.dumps(facts)) < 200, f'{kind}: same-interface build copied its values'
        f = copy.deepcopy(facts)
        added = up.merge(f, new)
        assert len(added) == 1 and 'new' in added[0], f'{kind}: new values not appended: {added}'
        f = copy.deepcopy(facts)
        try:
            up.merge(f, bad)
        except up.Conflict:
            pass
        else:
            raise AssertionError(f'{kind}: a changed released build was not refused')
    edge_cases()
    gpu = module('gpu-fw-gen')
    f = load('gpu')
    up.merge(f, fragments('gpu', f)[1])
    with tempfile.NamedTemporaryFile('w', suffix='.json') as t:
        t.write(json.dumps(f))
        t.flush()
        index, builds, aliases = gpu.load(t.name)
    errors, _ = gpu.check(index, builds, gpu.ASAHI)
    assert not errors and '99Z999' in aliases, errors
    print(f'PASS: facts-update merges and refuses correctly for {", ".join(FILES)}')
    return 0


if __name__ == '__main__':
    try:
        sys.exit(main())
    except (AssertionError, up.Conflict) as e:
        # A Conflict here is a merge the control expects to succeed.
        tb = e.__traceback__
        while tb.tb_next:
            tb = tb.tb_next
        print(f'FAIL line {tb.tb_lineno} ({Path(tb.tb_frame.f_code.co_filename).name}): {e}')
        sys.exit(1)
