#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Merge a new firmware build's facts into a facts file (ane, ave, dcp, gpu).

The fragment is a facts file of the same kind holding only the new build's
entries (what an fwabi ingest emits). Per kind:

  ane, ave  builds[]: one entry per (soc, build). An entry equal to an
            existing one of the same SoC in everything but the build adds the
            build to that entry's "also" list (same firmware interface).
            Otherwise it is appended.
  gpu       builds[]: one entry per build. Chips equal to an existing build's
            add {"build": B, "same_as": OLD}; otherwise the build is appended.
  dcp       interfaces{}: a method list equal to an existing interface's adds
            the fragment's builds to it; otherwise the interface is added
            under the fragment's name. An interface with a "soc" field holds
            that SoC alone (its display driver numbers methods apart, e.g.
            H17P); a build is in one interface per such group, so the same
            build can be in the default interface and in a "soc" one.

Facts of a released build never change: an entry that names a build already
in the file with different values is a conflict, and nothing is written.

Exit status: 0 merged or unchanged, 2 conflict. --dry-run writes nothing.

Usage: tools/aurora-fwabi/facts-update.py FACTS FRAGMENT [--dry-run]
"""
import argparse
import json
import sys
from pathlib import Path


class Conflict(Exception):
    pass


def norm_build(b):
    return b.upper()


def strip(e, *keys):
    return {k: v for k, v in e.items() if k not in keys}


def merge_soc_builds(facts, frag):
    added = []
    for e in frag['builds']:
        soc, build = e['soc'], norm_build(e['build'])
        mine = [x for x in facts['builds'] if x['soc'] == soc]
        named = [x for x in mine if build == norm_build(x['build'])
                 or build in map(norm_build, x.get('also', []))]
        body = strip(e, 'build', 'also')
        if named:
            if any(strip(x, 'build', 'also') != body for x in named):
                raise Conflict(f'{soc} {build}: already in the file with different values')
            continue
        same = next((x for x in mine if strip(x, 'build', 'also') == body), None)
        if same:
            same.setdefault('also', []).append(e['build'])
            added.append(f'{soc} {build}: same as {same["build"]}')
        else:
            facts['builds'].append(e)
            added.append(f'{soc} {build}: new entry')
    return added


def merge_gpu(facts, frag):
    added = []

    def chips_of(build):
        """The chips recorded for @build (following same_as), or None if it is not in the file."""
        for b in facts['builds']:
            if norm_build(b['build']) == build:
                if 'chips' in b:
                    return b['chips']
                return chips_of(norm_build(b['same_as']))
        return None

    for b in frag['builds']:
        if 'chips' not in b:
            raise Conflict(f"{b['build']}: a fragment build must carry its chips")
        build = norm_build(b['build'])
        have = chips_of(build)
        if have is not None:
            if have != b['chips']:
                raise Conflict(f"{b['build']}: already in the file with different values")
            continue
        twin = next((o for o in facts['builds'] if 'chips' in o and o['chips'] == b['chips']), None)
        if twin:
            entry = {'build': b['build'], 'same_as': twin['build']}
            if b.get('release'):
                entry['release'] = b['release']
            facts['builds'].append(entry)
            added.append(f"{b['build']}: same as {twin['build']}")
        else:
            facts['builds'].append(b)
            added.append(f"{b['build']}: new interface")
    return added


def same_group(a, b):
    return a.get('soc') == b.get('soc')


def merge_dcp(facts, frag):
    added = []
    for name, i in frag['interfaces'].items():
        builds = [norm_build(b) for b in i['builds']]
        # A build is in one interface per SoC group: the default group (no
        # 'soc') and each SoC whose display driver numbers its methods apart.
        group = {n: x for n, x in facts['interfaces'].items() if same_group(x, i)}
        holder = [n for n, x in group.items()
                  if set(builds) & {norm_build(b) for b in x['builds']}]
        if holder:
            if any(facts['interfaces'][n]['methods'] != i['methods'] for n in holder):
                raise Conflict(f'{i["builds"]}: already in the file with different methods')
            if len(holder) > 1:
                raise Conflict(f'{i["builds"]}: span interfaces {holder}')
            twin = holder[0]
        else:
            twin = next((n for n, x in group.items() if x['methods'] == i['methods']), None)
        if twin:
            known = {norm_build(b) for b in facts['interfaces'][twin]['builds']}
            new = [b for b in i['builds'] if norm_build(b) not in known]
            if new:
                facts['interfaces'][twin]['builds'] += new
                added.append(f'{"/".join(new)}: same methods as interface {twin}')
        else:
            if name in facts['interfaces']:
                raise Conflict(f'interface {name}: exists with other methods')
            facts['interfaces'][name] = i
            added.append(f'{"/".join(i["builds"])}: new interface {name}')
    return added


MERGE = {'ane': merge_soc_builds, 'ave': merge_soc_builds, 'gpu': merge_gpu, 'dcp': merge_dcp}


def merge(facts, frag):
    kind = facts.get('kind')
    if kind not in MERGE or frag.get('kind') != kind:
        raise Conflict(f'kinds differ or unknown: {kind!r} / {frag.get("kind")!r}')
    return MERGE[kind](facts, frag)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('facts', type=Path)
    ap.add_argument('fragment', type=Path)
    ap.add_argument('--dry-run', action='store_true')
    a = ap.parse_args()
    facts = json.loads(a.facts.read_text())
    try:
        added = merge(facts, json.loads(a.fragment.read_text()))
    except Conflict as e:
        print(f'CONFLICT {e}')
        return 2
    for line in added:
        print('ADD', line)
    if not added:
        print('unchanged')
    elif not a.dry_run:
        a.facts.write_text(json.dumps(facts, indent=1) + '\n')
    return 0


if __name__ == '__main__':
    sys.exit(main())
