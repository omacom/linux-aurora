#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Host test for G17 host-wait work-state pre-acquisition, reverse cross-engine pruning,
and fast-path-first compute readiness preparation.
"""
import argparse
import os
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
G17 = ROOT / 'drivers/gpu/drm/asahi/g17'

MUTATIONS = ['drop-headroom', 'preacquire-external-waits', 'observe-before-ready']


def item(source, signature):
    assert source.count(signature) == 1, signature
    start = source.index(signature)
    begin = source.index('{', start)
    depth, end = 1, begin + 1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[start:end]


def build_harness(mutation=None):
    ctx_src = (G17 / 'context.rs').read_text()
    id_src = (G17 / 'context/identity.rs').read_text()
    q_src = (G17 / 'queue/mod.rs').read_text()
    rt_src = (G17 / 'runtime.rs').read_text()

    pre_fn = item(ctx_src, 'pub(crate) fn try_preacquire(')
    head_fn = item(id_src, 'pub(super) fn has_headroom(')
    enq_fn = item(q_src, 'fn enqueue(')
    build_fn = item(q_src, 'fn build<E: FrontierEntry>(')
    prep_fn = item(rt_src, 'pub(super) fn prepare_compute(')

    if mutation == 'drop-headroom':
        pre_fn = pre_fn.replace('has_headroom(24)', 'has_headroom(0)')
    elif mutation == 'preacquire-external-waits':
        enq_fn = enq_fn.replace('if !early && has_ordering_host_waits && no_external_waits {',
                                'if !early && has_ordering_host_waits {')
    elif mutation == 'observe-before-ready':
        prep_fn = prep_fn.replace('let initial = self.compute_readiness(packet, required);',
                                  'let _ = self.shared.progress.observe();\n            let initial = self.compute_readiness(packet, required);')

    headroom_guarded = (
        'has_headroom(24)' in pre_fn
        and 'order.admits(self.ordinal)' in pre_fn
        and 'order.admit(self.ordinal)' in pre_fn
        and 'notify_turn(wake)' in pre_fn
        and 'STATE_COUNT.saturating_sub(self.used()) > min_free' in head_fn
    )
    enqueue_gated = (
        'if !early && has_ordering_host_waits && no_external_waits {' in enq_fn
        and 'work.try_preacquire(engine);' in enq_fn
    )
    reverse_pruned = (
        'for (sequence, entry) in other_covered.rev()' in build_fn
        and 'if sequence > other_wait_covered[other]' in build_fn
        and 'if firmware_sched_wait.is_none() {' in build_fn
    )
    req_pos = prep_fn.index('let required = self.compute_capacity(')
    prep_tail = prep_fn[req_pos:]
    ready_pos = prep_tail.index('(Readiness::Ready, ..) => return None,')
    obs_pos = prep_tail.index('let observed = domain.observe();')
    fast_first = (
        ready_pos < obs_pos
        and '.observe()' not in prep_tail[:ready_pos]
        and 'let recheck = self.compute_readiness(packet, required);' in prep_tail[obs_pos:]
    )

    return f"""
fn main() {{
    assert!({str(headroom_guarded).lower()}, "try_preacquire must require headroom(24) and strict order.admits()");
    assert!({str(enqueue_gated).lower()}, "Queue::enqueue must only preacquire for same-queue host_wait commands with no external waits");
    assert!({str(reverse_pruned).lower()}, "EnqueueOrdering::build must prune other_covered in reverse with other_wait_covered");
    assert!({str(fast_first).lower()}, "prepare_compute must check compute_readiness before calling observe()");
    println!("PASS g17 host-wait preacquire and order pruning");
}}
"""


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--mutation', choices=MUTATIONS)
    args = ap.parse_args()

    src = build_harness(args.mutation)
    with tempfile.TemporaryDirectory(prefix='g17-preacquire-') as tmp:
        rs = os.path.join(tmp, 'harness.rs')
        bin_path = os.path.join(tmp, 'harness')
        Path(rs).write_text(src)
        c = subprocess.run(['rustc', '--edition=2021', '-O', rs, '-o', bin_path], capture_output=True, text=True)
        if c.returncode != 0:
            sys.stderr.write(c.stderr)
            return 2
        r = subprocess.run([bin_path], capture_output=True, text=True)
        sys.stdout.write(r.stdout)
        sys.stderr.write(r.stderr)
        return r.returncode


if __name__ == '__main__':
    sys.exit(main())
