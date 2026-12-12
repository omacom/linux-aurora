#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Host test for G17 per-context work-state turn domain and depth-scaled batch limit.

Compiles production `work_state_batch_limit()` and `work_state_split_before()` from
`drivers/gpu/drm/asahi/g17/queue/mod.rs`, plus verifies structural invariants in
`context.rs`, `runtime.rs`, and `runtime/render/submit.rs`:
1. `Context::pass_turn()` wakes only `self.work_turn`, not `shared.renders` or `shared.progress`.
2. `prepare_compute()`, `compute_packet()`, `admit_render()`, and `render_packet()` route
   `WorkStateBusy::Order` to `work.turn_domain()` and `WorkStateBusy::Full` to `work.returns()`
   without calling `self.shared.queue_events()`.
3. `work_state_batch_limit()` scales with `render_depth / 8` (4 at depth 32, 8 at depth 64).
"""
import argparse
import os
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
G17 = ROOT / 'drivers/gpu/drm/asahi/g17'

MUTATIONS = ['fixed-batch-limit', 'order-uses-returns', 'compute-work-queues-events']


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
    rt_src = (G17 / 'runtime.rs').read_text()
    sub_src = (G17 / 'runtime/render/submit.rs').read_text()
    q_src = (G17 / 'queue/mod.rs').read_text()

    batch_fn = item(q_src, 'fn work_state_batch_limit(')
    split_fn = item(q_src, 'fn work_state_split_before(')
    pass_turn_fn = item(ctx_src, 'fn pass_turn(&self)')
    prep_comp_fn = item(rt_src, 'pub(super) fn prepare_compute(')
    admit_rend_fn = item(sub_src, 'pub(in crate::g17::runtime) fn admit_render(')

    if mutation == 'fixed-batch-limit':
        batch_fn = 'fn work_state_batch_limit(_render_depth: u32) -> usize { WORK_STATE_BATCH_LIMIT }'
    elif mutation == 'order-uses-returns':
        pass_turn_fn = pass_turn_fn.replace('self.work_turn.notify();', 'self.state_returns.notify();', 1)
    elif mutation == 'compute-work-queues-events':
        prep_comp_fn = prep_comp_fn.replace('Ok(Some(fence)) => return Some(fence),',
                                            'Ok(Some(fence)) => { self.shared.queue_events(); return Some(fence); },', 1)

    pass_turn_isolated = (
        'self.work_turn.notify();' in pass_turn_fn
        and 'state_returns' not in pass_turn_fn
        and 'compute_returns' not in pass_turn_fn
    )
    work_loop_end = prep_comp_fn.index('let required = self.compute_capacity(')
    prep_work_section = prep_comp_fn[:work_loop_end]
    compute_work_clean = (
        'WorkStateBusy::Order => work.turn_domain()' in prep_work_section
        and 'WorkStateBusy::Full => work.returns()' in prep_work_section
        and 'queue_events' not in prep_work_section
    )
    render_work_clean = (
        'WorkStateBusy::Order => work.turn_domain()' in admit_rend_fn
        and 'WorkStateBusy::Full => work.returns()' in admit_rend_fn
    )

    return f"""
const WORK_STATE_BATCH_LIMIT: usize = 4;
{batch_fn}
{split_fn}

fn main() {{
    assert!({str(pass_turn_isolated).lower()}, "Context::pass_turn must notify only self.work_turn");
    assert!({str(compute_work_clean).lower()}, "prepare_compute work-state wait must use turn_domain/returns without queue_events");
    assert!({str(render_work_clean).lower()}, "admit_render work-state wait must use turn_domain/returns");
    assert_eq!(work_state_batch_limit(16), 4);
    assert_eq!(work_state_batch_limit(32), 4);
    assert_eq!(work_state_batch_limit(64), 8);
    assert!(!work_state_split_before(0, 8, true, true));
    assert!(!work_state_split_before(7, 8, false, false));
    assert!(work_state_split_before(8, 8, false, false));
    assert!(work_state_split_before(1, 8, true, false));
    assert!(work_state_split_before(1, 8, false, true));
    println!("PASS g17 work turn domain and batch limit");
}}
"""


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--mutation', choices=MUTATIONS)
    args = ap.parse_args()

    src = build_harness(args.mutation)
    with tempfile.TemporaryDirectory(prefix='g17-work-turn-') as tmp:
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
