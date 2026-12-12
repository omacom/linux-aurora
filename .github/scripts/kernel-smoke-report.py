# SPDX-License-Identifier: GPL-2.0-only
"""Check all smoke guests against the release kernel's modules.order."""
import fnmatch
import json
import re
import sys
from collections import Counter
from pathlib import Path

out, shards, kernel, shard_failed = sys.argv[1:]
expected_file = Path(__file__).with_name('kernel-smoke-expected.txt')
shard_logs = Path(out, 'shards')
problems = []
if shard_failed == '1':
    problems.append('one or more smoke shards failed or their evidence could not be verified')
planned = []
canonical = (Path(out) / 'modules.order').read_text().splitlines()
finished = True
results = []
dmesg_shards = []
with open(f'{out}/console.log', 'w') as console:
    for shard in range(int(shards)):
        boot_file = shard_logs / f'console.{shard}.log'
        results_file = shard_logs / f'results.{shard}.log'
        if not boot_file.is_file() or not results_file.is_file():
            problems.append(f'shard {shard}: missing log files')
        boot_log = boot_file.read_text(errors='replace') if boot_file.is_file() else ''
        text = results_file.read_text(errors='replace') if results_file.is_file() else ''
        if re.findall(r'^SMOKE-SHARD (.*)$', text, re.M) != [f'{shard}/{shards}']:
            problems.append(f'shard {shard}: incorrect or missing guest identity')
        console.write(f'\n=== Smoke guest {shard} ===\n' + boot_log)
        console.write(f'\n=== Smoke guest {shard} results ===\n' + text)
        order = (shard_logs / f'modules.{shard}').read_text().splitlines()
        names = [Path(name).name.split('.ko', 1)[0] for name in order]
        planned.extend(order)
        begin = re.search(r'^SMOKE-BEGIN (\S+) (\d+) modules$', text, re.M)
        if not begin or (begin[1], int(begin[2])) != (kernel, len(names)):
            problems.append(f'shard {shard}: incorrect or missing smoke init marker')
        if not re.search(r'^SMOKE-END$', text, re.M):
            finished = False
            problems.append(f'shard {shard}: did not finish')
        matches = re.findall(r'^SMOKE-(OK|NODEV|FAIL|HANG|SKIP) (\S+)(.*)$', text, re.M)
        observed = Counter(name for _, name, _ in matches)
        wanted = Counter(names)
        if observed != wanted:
            missing = sorted((wanted - observed).elements())
            extra = sorted((observed - wanted).elements())
            problems.append(f'shard {shard}: missing module results {missing[:10]} and extra results {extra[:10]}')
        elif [name for _, name, _ in matches] != names:
            problems.append(f'shard {shard}: module results are out of order')
        results.extend(matches)
        dmesg = re.search(r'^SMOKE-DMESG-BEGIN$(.*?)^SMOKE-DMESG-END$', text, re.M | re.S)
        if not dmesg:
            problems.append(f'shard {shard}: no complete kernel log')
        dmesg_shards.append(dmesg[1] if dmesg else boot_log)
if not canonical or Counter(planned) != Counter(canonical):
    problems.append('shard assignments do not cover the release modules.order exactly')
exp = {'skip': {}, 'fail': {}, 'warn': {}, 'kunit': {}}
for line in expected_file.read_text().splitlines():
    line = line.strip()
    if not line or line.startswith('#'):
        continue
    kind, name, *why = line.split(None, 2)
    exp[kind][name] = why[0] if why else ''
def expected(kind, name):
    return any(fnmatch.fnmatchcase(name, pat) for pat in exp[kind])
res = {name: (status, message.strip()) for status, name, message in results}
if len(res) != len(results):
    problems.append('module names are duplicated across shards')
dmesg = '\n'.join(f'=== Smoke guest {shard} ==={dmesg}' for shard, dmesg in enumerate(dmesg_shards))
open(f'{out}/dmesg.txt', 'w').write(dmesg)
strip = lambda l: re.sub(r'^\[\s*[\d.]+\]\s?', '', l)
kunit = {}
kunit_failed = set()
# Kernel warnings, oopses and stalls, attributed to the module being loaded
# (the init writes "smoke-load <module>" to /dev/kmsg before each modprobe).
EVENT = re.compile(r'^(WARNING:|Oops|BUG:|Kernel panic|Unable to handle kernel|INFO: task .* blocked for more than|watchdog: BUG: soft lockup|rcu: INFO: .*detected stall)')
# KUnit modules provoke warnings and KFENCE reports on purpose; for them the
# suite results below are the verdict.
events, kunit_mods = [], set()
for shard, dmesg in enumerate(dmesg_shards):
    cur = None
    for line in map(strip, dmesg.splitlines()):
        m = re.match(r'^smoke-load (\S+)$', line)
        if m:
            cur = m.group(1)
            continue
        verdict = re.match(r'^(not ok|ok) \d+ (\S+)(.*)$', line)
        if verdict:
            name = verdict[2]
            kunit[name] = 'SKIP' if '# SKIP' in verdict[3] else ('PASS' if verdict[1] == 'ok' else 'FAIL')
            if kunit[name] == 'FAIL':
                kunit_failed.add(name)
        if line.startswith('KTAP version') and cur:
            kunit_mods.add((shard, cur))
        if EVENT.search(line):
            events.append((shard, cur, line))
bad_kernel, tolerated, kunit_warn = [], [], 0
for shard, mod, l in events:
    if (shard, mod) in kunit_mods:
        kunit_warn += 1
    elif mod and expected('warn', mod):
        tolerated.append(f'{mod}: {l}')
    else:
        bad_kernel.append(f'{mod}: {l}')
counts = {}
for name, (st, msg) in res.items():
    counts[st] = counts.get(st, 0) + 1
    if (st == 'SKIP') != expected('skip', name):
        problems.append(f'module {name}: unexpected skip status {st}')
    if st in ('FAIL', 'HANG') and not expected('fail', name):
        problems.append(f'module {name}: {st} {msg}')
stale = [n for n in exp['fail'] if res.get(n, ('', ''))[0] == 'OK']
kfail = [s for s in sorted(kunit_failed) if not expected('kunit', s)]
problems += [f'KUnit suite {s}: FAIL' for s in kfail]
if bad_kernel:
    problems += [f'kernel: {l}' for l in bad_kernel[:40]]
kc = {}
for r in kunit.values():
    kc[r] = kc.get(r, 0) + 1
summary = {'kernel': kernel, 'modules': len(canonical),
           'finished': finished, 'shards': int(shards), 'loads': counts, 'kunit_suites': kc,
           'kunit_modules': len(kunit_mods), 'kunit_module_warnings': kunit_warn,
           'stale_expected_failures': stale, 'tolerated_warnings': tolerated,
           'kernel_warnings': bad_kernel[:50], 'problems': problems}
json.dump(summary, open(f'{out}/smoke-summary.json', 'w'), indent=1)
with open(f'{out}/smoke-results.tsv', 'w') as f:
    for name, (st, msg) in sorted(res.items()):
        f.write(f'{name}\t{st}\t{msg}\n')
    for s, r in sorted(kunit.items()):
        f.write(f'kunit:{s}\t{r}\t\n')
print(json.dumps({k: v for k, v in summary.items() if k != 'kernel_warnings'}, indent=1)[:6000])
sys.exit(1 if problems else 0)
