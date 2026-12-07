#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""The ceiling on GPU-held memory evicts idle backing and never refuses.

KUnit (asahi_memacct) checks Ledger::populate itself. This checks how it is
wired, which KUnit cannot reach without a GPU:

- a user VM bind populates through Ledger::populate with evict_idle
  (gem.rs, held_user_sg_table);
- every VM shrinker owner joins the eviction list when it is registered and
  leaves it before its shrinkers are freed (mmu/residency.rs); evict_idle
  dereferences listed owners, so leaving it late would be a use after free;
- a look for idle backing that came up short is not repeated by the next bind:
  a look visits every mapping of every user VM (mmu/residency.rs, evict_idle).
  A bind checks before it takes the list lock (the cheap path), and again under
  it, since another bind may have looked between its first check and the lock;
- Ledger::populate fails only with populate's own error: the ceiling starts
  eviction and refuses nothing (memacct.rs);
- asahi.mem_limit_pct sets only the threshold, never a refusing device limit
  (memacct.rs, configured);
- every GPU platform driver probe entry configures LEDGER before constructing
  its GPU (driver.rs, g18/probe.rs).

--mutation skip-populate / skip-g16-ledger / no-unregister / late-unregister /
every-bind-looks / unlocked-look-check / refuse / mem-pct-refuses inject each
fault and must be caught.
"""
import argparse
import sys
from pathlib import Path

ASAHI = Path(__file__).resolve().parents[2] / 'drivers/gpu/drm/asahi'


def item(source, signature):
    start = source.index(signature)
    begin = source.index('{', start)
    depth, end = 1, begin + 1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[start:end]


def sources(mutation):
    files = {
        n: (ASAHI / n).read_text()
        for n in ('gem.rs', 'mmu/residency.rs', 'memacct.rs', 'driver.rs', 'g18/probe.rs')
    }
    if mutation == 'skip-populate':
        files['gem.rs'] = files['gem.rs'].replace('if adds == 0 {', 'if true {', 1)
    elif mutation == 'skip-g16-ledger':
        probe = item(files['driver.rs'], 'pub(crate) fn probe_g16')
        files['driver.rs'] = files['driver.rs'].replace(
            probe, probe.replace('crate::memacct::LEDGER.configure();\n', '', 1), 1)
    elif mutation == 'no-unregister':
        files['mmu/residency.rs'] = files['mmu/residency.rs'].replace(
            'IDLE_VMS.lock().retain(|owner| *owner != this);', '', 1)
    elif mutation == 'late-unregister':
        r = files['mmu/residency.rs']
        line = '        IDLE_VMS.lock().retain(|owner| *owner != this);\n'
        r = r.replace(line, '', 1)
        r = r.replace('                unsafe { kernel::bindings::shrinker_free(raw) };\n            }\n        }\n',
                      '                unsafe { kernel::bindings::shrinker_free(raw) };\n            }\n        }\n' + line, 1)
        files['mmu/residency.rs'] = r
    elif mutation == 'every-bind-looks':
        files['mmu/residency.rs'] = files['mmu/residency.rs'].replace(
            'NEXT_LOOK.store(next_look(now_ns(), target), Ordering::Relaxed);', '', 1)
    elif mutation == 'unlocked-look-check':
        # Only the check before the lock: a bind that passed it looks again after another's look.
        r = files['mmu/residency.rs']
        look = r.index('IDLE_VMS.try_lock()')
        files['mmu/residency.rs'] = r[:look] + r[look:].replace(
            'if now_ns() < NEXT_LOOK.load(Ordering::Relaxed) {\n        return;\n    }\n', '', 1)
    elif mutation == 'mem-pct-refuses':
        files['memacct.rs'] = files['memacct.rs'].replace(
            'limits_for(total_ram, 0, client_pct)', 'limits_for(total_ram, mem_pct, client_pct)', 1)
    elif mutation == 'refuse':
        files['memacct.rs'] = files['memacct.rs'].replace(
            'evict(held - limit);', 'evict(held - limit);\n            return Err(ENOMEM);', 1)
    return files


def check(files):
    failures = []
    bind = item(files['gem.rs'], 'pub(crate) fn held_user_sg_table')
    guard = bind.find('let adds = gem.charge.adds_held();\n    if adds == 0 {')
    via = bind.find('memacct::LEDGER.populate(adds, mmu::evict_idle,')
    if guard < 0 or via < 0 or 'return mapped_sg_table' not in bind[guard:via]:
        failures.append('FAIL line 1: a user bind does not populate through Ledger::populate')
    res = files['mmu/residency.rs']
    new = item(res, 'pub(crate) fn new(vm: &crate::mmu::Vm) -> Result<KBox<Self>>')
    if 'IDLE_VMS' not in new or new.find('IDLE_VMS') < new.find('shrinker_register(kept)'):
        failures.append('FAIL line 2: a shrinker owner does not join the eviction list after registering')
    drop = item(res, 'impl Drop for VmShrinker')
    leave = drop.find('IDLE_VMS.lock().retain(|owner| *owner != this);')
    if leave < 0 or leave > drop.find('shrinker_free'):
        failures.append('FAIL line 3: a shrinker owner leaves the eviction list late or never')
    configured = item(files['memacct.rs'], 'fn configured(')
    if ('limits_for(total_ram, 0, client_pct)' not in configured
            or 'held_ceiling(total_ram, mem_pct)' not in configured):
        failures.append('FAIL line 5: asahi.mem_limit_pct refuses instead of only moving the threshold')
    evict = item(res, 'pub(crate) fn evict_idle(')
    if 'IDLE_VMS.try_lock()' not in evict:
        failures.append('FAIL: bind waits behind another reclaim walk')
    check = 'if now_ns() < NEXT_LOOK.load(Ordering::Relaxed) {\n        return;'
    skip = evict.find(check)
    lock = evict.find('IDLE_VMS.try_lock()')
    recheck = evict.find(check, max(lock, 0))
    look = evict.find('for &owner in owners.iter()')
    again = evict.find('NEXT_LOOK.store(next_look(now_ns(), target), Ordering::Relaxed);')
    if not 0 <= skip < lock < again:
        failures.append('FAIL line 6: every bind past the ceiling looks for idle backing again')
    if not 0 <= lock < recheck < look:
        failures.append('FAIL line 7: a bind that checked before another looked repeats the look')
    populate = item(files['memacct.rs'], 'pub(crate) fn populate<T>(')
    body = populate[populate.index('{'):]
    if 'Err(' in body or '?' in body or not body.rstrip('}').rstrip().endswith('populate()'):
        failures.append('FAIL line 4: Ledger::populate can fail other than through populate()')
    for fname, sig, before in (
        ('driver.rs', 'fn probe<', 'AsahiPlatformDriver::probe_g17'),
        ('driver.rs', 'pub(crate) fn probe_g15', 'crate::g15::Gpu::new'),
        ('driver.rs', 'pub(crate) fn probe_g16', 'crate::g16::Gpu::new'),
        ('g18/probe.rs', 'fn probe<', 'AsahiPlatformDriver::probe_g18'),
    ):
        fn = item(files[fname], sig)
        cfg_pos = fn.find('crate::memacct::LEDGER.configure();')
        gpu_pos = fn.find(before)
        if cfg_pos < 0 or gpu_pos < 0 or cfg_pos > gpu_pos:
            failures.append(f'FAIL line 8: {fname} {sig} does not configure LEDGER before GPU init')
    return failures


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--mutation', choices=['skip-populate', 'skip-g16-ledger', 'no-unregister',
                                               'late-unregister', 'every-bind-looks',
                                               'unlocked-look-check', 'refuse',
                                               'mem-pct-refuses'])
    args = parser.parse_args()
    failures = check(sources(args.mutation))
    for f in failures:
        print(f)
    if failures:
        sys.exit(1)
    print('ok: binds evict past the ceiling and are never refused for it')


if __name__ == '__main__':
    main()
