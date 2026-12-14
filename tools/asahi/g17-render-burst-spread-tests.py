#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""G17 render_heavy_run hysteresis and independent render burst spreading tests.

Compiles the real `render_heavy_run` / `sustained` logic from `g17/pairs.rs`,
the real `Footprint` from `g17/hazard.rs`, `Order::contains` from `g17/job.rs`,
and `BurstCmd` / `renders_independent_at` / `independent_render_burst_mask` /
`State::acquire_for_burst` / `State::pick_for_burst` from `g17/queue/admission.rs`.

Verifies:
1. `render_heavy_run` hysteresis saturates at `SIBLING_SUSTAINED_KICKS * 2` (4),
   preserves `sustained()` across 1-2 isolated `< 20 us` clears/blits, closes on
   the 3rd consecutive short render, and resets immediately on missing/backwards
   timestamps (`start == 0` or `end < start`).
2. `independent_render_burst_mask` detects independent multi-render bursts
   sharing a common prior render with disjoint footprints, rejects dependent
   chains, overlapping footprints, missing footprints, and compute-mediated
   dependencies (`R0 -> C -> R1` and multi-hop `R0 -> C1 -> C2 -> R1`), while
   allowing unrelated intervening computes that `R1` does not wait on.
3. `State::pick_for_burst` spreads independent bursts evenly across 2 pairs even
   when `sustained == 0`, pins dependent chains to pair 0, honors `Plan::Join`,
   keeps `pairs == 1` (wide) renders on one pair, and respects `render_capacity`
   when sibling promotion is gated.
"""
import argparse
import os
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
G17 = ROOT / 'drivers/gpu/drm/asahi/g17'


def item(source: str, signature: str) -> str:
    start = source.index(signature)
    begin = source.index('{', start)
    depth, end = 1, begin + 1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[start:end]


MUTATIONS = {
    'drop-hysteresis': (
        'pairs.rs',
        '    } else if end.saturating_sub(start) >= RENDER_SIBLING_EXECUTION_TICKS {\n        run.saturating_add(1).min(SIBLING_SUSTAINED_KICKS * 2)\n    } else {\n        run.saturating_sub(1)',
        '    } else if end.saturating_sub(start) >= RENDER_SIBLING_EXECUTION_TICKS {\n        run.saturating_add(1).min(SIBLING_SUSTAINED_KICKS * 2)\n    } else {\n        0',
    ),
    'drop-spread': (
        'admission.rs',
        'if pairs > 1 && owner_live != 0 && !spread {',
        'if pairs > 1 && owner_live != 0 {',
    ),
    'ignore-overlap': (
        'admission.rs',
        '(Some(fa), Some(fb)) if !fa.shares_span(fb) => {}',
        '(Some(_), Some(_)) => {}',
    ),
    'ignore-compute-mediated': (
        'admission.rs',
        'if let Some(comp_wait) = b.order.wait_through[1] {',
        'if let Some(comp_wait) = Option::<u64>::None {',
    ),
}


def check_queue_submit_order(queue_mod: str) -> None:
    submit = item(queue_mod, 'fn submit(')
    mask_pos = submit.index('admission::independent_render_burst_mask(')
    enq_pos = submit.index('self.enqueue(')
    assert mask_pos < enq_pos, 'burst_mask must be computed before enqueue moves commands/footprints'


def build_fixture(sources: dict[str, str]) -> str:
    hw = (ROOT / 'drivers/gpu/drm/asahi/hw/t8140.rs').read_text()
    constants = '\n'.join(
        re.search(r'pub\(crate\) const ' + name + r': [^;]+;', hw).group(0)
        for name in ['RENDER_SLOTS', 'RENDER_PAIRS_MAX', 'RENDER_DEPTH', 'COMMAND_TIMESTAMP_HZ']
    )

    pairs = sources['pairs.rs']
    pairs_body = '\n'.join([
        re.search(r'pub\(crate\) const SIBLING_SUSTAINED_KICKS: [^;]+;', pairs).group(0),
        item(pairs, 'pub(crate) fn sustained('),
        re.search(r'pub\(crate\) const RENDER_SIBLING_EXECUTION_NS: [^;]+;', pairs).group(0),
        re.search(r'const RENDER_SIBLING_EXECUTION_TICKS: [^;]+;', pairs).group(0),
        item(pairs, 'pub(crate) fn render_heavy_run('),
        re.search(r'const SIBLING_BACKLOG: [^;]+;', pairs).group(0),
        'static BACKLOG: core::sync::atomic::AtomicU8 = core::sync::atomic::AtomicU8::new(SIBLING_BACKLOG);',
        item(pairs, 'pub(crate) fn sibling_backlog('),
    ])

    hazard = sources['hazard.rs']
    hazard_body = '\n'.join([
        re.search(r'const MAX_SPANS: [^;]+;', hazard).group(0),
        '#[derive(Clone, Copy)]',
        item(hazard, 'struct Span {'),
        item(hazard, 'pub(crate) struct Footprint {'),
        item(hazard, 'impl Footprint {'),
        '#[derive(Clone, Copy, PartialEq, Eq)]',
        item(hazard, 'pub(crate) enum Plan {'),
    ])

    job = sources['job.rs']
    order_body = '\n'.join([
        item(job, 'pub(crate) struct Order {'),
        'impl Order {\n' + item(job, 'pub(crate) fn contains(') + '\n}',
    ])

    adm = sources['admission.rs']
    state_struct = item(adm, 'struct State {')
    state_mask = re.search(r'    const MASK: u64 = .*;', adm).group(0)
    state_methods = '\n'.join(
        item(adm, name)
        for name in [
            'const fn new(',
            'fn owns_live(',
            'fn has_live_owner(',
            'fn live_owners(',
            'fn live_siblings(',
            'fn exhausted(',
            'fn owner_quarantine(',
            'fn owner_released(',
            'fn refusal(',
            'fn advance(',
            'fn set_owner(',
            'fn take_idle(',
            'fn acquire_for(',
            'fn acquire_for_burst(',
            'fn unavailable_released(',
            'fn reclaimable_siblings_in(',
            'fn reclaimable_siblings(',
            'fn promotes_reclaimable_sibling(',
            'fn can_lease_slot(',
            'fn total_pair_demand(',
            'fn pair_demand(',
            'fn claim_sibling(',
            'fn wide(',
            'fn mark_wide(',
            'fn pick_for(',
            'fn pick_for_burst(',
            'fn usable(',
            'fn join_for(',
            'fn release(',
        ]
    )

    burst_code = '\n'.join([
        '#[derive(Clone, Copy)]',
        item(adm, 'pub(crate) struct BurstCmd<\'a> {'),
        item(adm, 'fn renders_independent_at<\'a>('),
        item(adm, 'pub(crate) fn independent_render_burst_mask<\'a>('),
    ])

    return f'''
#![allow(dead_code, unused_imports, unused_variables)]
use core::sync::atomic::Ordering::Relaxed;

type Result<T = ()> = core::result::Result<T, i32>;
const EIO: i32 = -5;
const ENOSPC: i32 = -28;
type KVec<T> = Vec<T>;

pub mod hw {{
    pub mod t8140 {{
        pub mod queues {{
            {constants}
        }}
        pub mod resources {{
            pub(crate) const COMMAND_TIMESTAMP_HZ: u64 = super::queues::COMMAND_TIMESTAMP_HZ;
        }}
    }}
}}

pub mod g17 {{
    pub mod capacity {{
        pub enum Site {{ RenderSlots }}
        pub fn refused(_: Site) -> i32 {{ super::super::ENOSPC }}
    }}
    pub mod trace {{
        pub fn teardown(_: u32, _: u64, _: u64, _: u64) {{}}
    }}
    pub mod pairs {{
        use core::sync::atomic::Ordering::Relaxed;
        {pairs_body}
    }}
    pub mod hazard {{
        {hazard_body}
    }}
    pub mod job {{
        #[derive(Clone, Copy)]
        {order_body}
    }}
    pub mod admission {{
        use super::hazard::{{Footprint, Plan}};
        use super::job::Order;
        use crate::hw::t8140::queues as cfg;
        use crate::{{EIO, KVec, Result}};
        pub struct InFlight;
        {burst_code}
        {state_struct}
        impl State {{
            {state_mask}
            {state_methods}
        }}
        pub fn run_tests() {{
            // 1. render_heavy_run hysteresis tests.
            let heavy = crate::g17::pairs::RENDER_SIBLING_EXECUTION_NS * 24 / 1_000;
            let short = heavy - 1;
            let mut run = 0u8;
            for _ in 0..6 {{
                run = crate::g17::pairs::render_heavy_run(run, 1000, 1000 + heavy);
            }}
            assert_eq!(run, crate::g17::pairs::SIBLING_SUSTAINED_KICKS * 2);
            // 1 and 2 isolated < 20 us clears/blits keep sustained fan-out active.
            run = crate::g17::pairs::render_heavy_run(run, 2000, 2000 + short);
            assert_eq!(run, 3, "first short render must preserve hysteresis");
            assert!(crate::g17::pairs::sustained(run));
            run = crate::g17::pairs::render_heavy_run(run, 3000, 3000 + short);
            assert_eq!(run, 2, "second short render must stay sustained");
            assert!(crate::g17::pairs::sustained(run));
            // 3rd consecutive short render closes the gate.
            run = crate::g17::pairs::render_heavy_run(run, 4000, 4000 + short);
            assert_eq!(run, 1);
            assert!(!crate::g17::pairs::sustained(run));
            // Missing or backwards timestamps reset immediately.
            assert_eq!(crate::g17::pairs::render_heavy_run(4, 0, heavy * 2), 0);
            assert_eq!(crate::g17::pairs::render_heavy_run(4, 9_000, 1_000), 0);

            let mk_fp = |base: u64| {{
                let mut fp = Footprint::new(1, false);
                fp.push_vm(base, base + 0x1000);
                fp
            }};
            let mk_order = |seq: u64, rwait: Option<u64>, cwait: Option<u64>| Order {{
                sequence: seq,
                wait_through: [rwait, cwait],
                tiling_wait_through: [rwait, cwait],
            }};

            // 2. 6 independent renders sharing prior render 10, disjoint footprints.
            let fps = [
                mk_fp(0x10_0000),
                mk_fp(0x11_0000),
                mk_fp(0x12_0000),
                mk_fp(0x13_0000),
                mk_fp(0x14_0000),
                mk_fp(0x15_0000),
            ];
            let burst: [BurstCmd<'_>; 6] = core::array::from_fn(|i| BurstCmd {{
                render: true,
                order: mk_order(11 + i as u64, Some(10), None),
                footprint: Some(&fps[i]),
            }});
            let mask = independent_render_burst_mask(burst.len(), |idx| burst[idx]);
            assert_eq!(mask, 0b11_1111, "all 6 independent renders must be marked");

            let mut state = State::new();
            let primary = state.acquire_for(1, 2, 0).unwrap();
            let sibling = (1..cfg::RENDER_SLOTS)
                .find(|s| *s != usize::from(primary) && state.owns_live(1, *s))
                .unwrap() as u8;
            state.release(primary);
            assert_eq!(state.sustained, 0);
            let mut picked = [0u8; 6];
            for ci in 0..6 {{
                let spread = (mask & (1u64 << ci)) != 0;
                picked[ci] = state.pick_for_burst(1, 2, 0, Plan::Any, spread).unwrap();
            }}
            assert_eq!(
                picked,
                [primary, sibling, primary, sibling, primary, sibling],
                "independent burst must alternate across both pairs even when sustained == 0"
            );
            assert_eq!((state.refs[usize::from(primary)], state.refs[usize::from(sibling)]), (3, 3));

            // 3. Dependent chain stays on primary pair.
            let chain: [BurstCmd<'_>; 6] = core::array::from_fn(|i| BurstCmd {{
                render: true,
                order: mk_order(11 + i as u64, Some(10 + i as u64), None),
                footprint: Some(&fps[i]),
            }});
            assert_eq!(independent_render_burst_mask(chain.len(), |idx| chain[idx]), 0);
            let mut dep_state = State::new();
            let dep_primary = dep_state.acquire_for(1, 2, 0).unwrap();
            dep_state.release(dep_primary);
            for _ in 0..6 {{
                assert_eq!(dep_state.pick_for_burst(1, 2, 0, Plan::Any, false), Some(dep_primary));
            }}
            assert_eq!(dep_state.refs[usize::from(dep_primary)], 6);

            // 4. Overlapping footprints block burst spreading; Plan::Join pins to overlapping pair.
            let ov_a = mk_fp(0x20_0000);
            let ov_b = mk_fp(0x20_0800);
            let overlap = [
                BurstCmd {{ render: true, order: mk_order(11, Some(10), None), footprint: Some(&ov_a) }},
                BurstCmd {{ render: true, order: mk_order(12, Some(10), None), footprint: Some(&ov_b) }},
            ];
            assert_eq!(independent_render_burst_mask(overlap.len(), |idx| overlap[idx]), 0);
            assert_eq!(
                dep_state.pick_for_burst(1, 2, 0, Plan::Join(dep_primary), true),
                Some(dep_primary)
            );

            // Two whole-attachment footprints targeting the same span must not spread.
            let mut whole_a = Footprint::new(1, true);
            whole_a.push_vm(0x30_0000, 0x30_1000);
            let mut whole_b = Footprint::new(1, true);
            whole_b.push_vm(0x30_0000, 0x30_1000);
            assert!(!whole_a.overlaps(&whole_b));
            assert!(whole_a.shares_span(&whole_b));
            let whole_same = [
                BurstCmd {{ render: true, order: mk_order(11, Some(10), None), footprint: Some(&whole_a) }},
                BurstCmd {{ render: true, order: mk_order(12, Some(10), None), footprint: Some(&whole_b) }},
            ];
            assert_eq!(independent_render_burst_mask(whole_same.len(), |idx| whole_same[idx]), 0);

            // 5. Missing footprint is conservatively excluded.
            let missing_fp = [
                BurstCmd {{ render: true, order: mk_order(11, Some(10), None), footprint: Some(&fps[0]) }},
                BurstCmd {{ render: true, order: mk_order(12, Some(10), None), footprint: None }},
            ];
            assert_eq!(independent_render_burst_mask(missing_fp.len(), |idx| missing_fp[idx]), 0);

            // 6. Compute-mediated dependency (direct and multi-hop) blocks burst spreading.
            let mediated = [
                BurstCmd {{ render: true, order: mk_order(11, Some(10), None), footprint: Some(&fps[0]) }},
                BurstCmd {{ render: false, order: mk_order(5, Some(11), None), footprint: None }},
                BurstCmd {{ render: true, order: mk_order(12, Some(10), Some(5)), footprint: Some(&fps[1]) }},
            ];
            assert_eq!(independent_render_burst_mask(mediated.len(), |idx| mediated[idx]), 0);

            let multihop = [
                BurstCmd {{ render: true, order: mk_order(11, Some(10), None), footprint: Some(&fps[0]) }},
                BurstCmd {{ render: false, order: mk_order(5, Some(11), None), footprint: None }},
                BurstCmd {{ render: false, order: mk_order(6, None, Some(5)), footprint: None }},
                BurstCmd {{ render: true, order: mk_order(12, Some(10), Some(6)), footprint: Some(&fps[1]) }},
            ];
            assert_eq!(independent_render_burst_mask(multihop.len(), |idx| multihop[idx]), 0);

            // Unrelated intervening compute (R12 waits only on compute 4 < 5) does not block spreading.
            let unrelated_comp = [
                BurstCmd {{ render: true, order: mk_order(11, Some(10), None), footprint: Some(&fps[0]) }},
                BurstCmd {{ render: false, order: mk_order(5, Some(11), None), footprint: None }},
                BurstCmd {{ render: true, order: mk_order(12, Some(10), Some(4)), footprint: Some(&fps[1]) }},
            ];
            assert_eq!(independent_render_burst_mask(unrelated_comp.len(), |idx| unrelated_comp[idx]), 0b101);

            // 7. Single-pair / wide renders never spread onto sibling, and capacity-gated siblings stack on primary.
            let mut cap_state = State::new();
            cap_state.render_capacity = 2;
            let p1 = cap_state.acquire_for(1, 2, 1).unwrap();
            let sib1 = (1..cfg::RENDER_SLOTS)
                .find(|s| *s != usize::from(p1) && cap_state.owns_live(1, *s))
                .unwrap() as u8;
            // With 2 open queues and render_capacity == 2, promoting idle sibling would exceed cap.
            assert_eq!(cap_state.pick_for_burst(1, 2, 2, Plan::Any, true), Some(p1));
            assert_eq!(cap_state.refs[usize::from(sib1)], 0);
            // Wide (pairs == 1) render stays pinned on its marked slot even with spread == true.
            cap_state.render_capacity = 4;
            cap_state.release(p1);
            cap_state.release(p1);
            let wide = cap_state.pick_for_burst(1, 1, 1, Plan::Any, true).unwrap();
            assert_eq!(cap_state.pick_for_burst(1, 1, 1, Plan::Any, true), Some(wide));
        }}
    }}
}}

fn main() {{
    g17::admission::run_tests();
}}
'''


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--mutation', choices=sorted(MUTATIONS))
    args = ap.parse_args()

    sources = {
        'pairs.rs': (G17 / 'pairs.rs').read_text(),
        'hazard.rs': (G17 / 'hazard.rs').read_text(),
        'job.rs': (G17 / 'job.rs').read_text(),
        'admission.rs': (G17 / 'queue/admission.rs').read_text(),
        'queue_mod.rs': (G17 / 'queue/mod.rs').read_text(),
    }
    check_queue_submit_order(sources['queue_mod.rs'])

    if args.mutation:
        fname, old, new = MUTATIONS[args.mutation]
        assert sources[fname].count(old) == 1, f'mutation anchor not unique: {args.mutation}'
        sources[fname] = sources[fname].replace(old, new, 1)

    code = build_fixture(sources)
    with tempfile.TemporaryDirectory(prefix='g17-render-burst-spread-') as tmp:
        src = Path(tmp) / 'test.rs'
        binary = Path(tmp) / 'test'
        src.write_text(code)
        subprocess.run(
            [os.environ.get('RUSTC', 'rustc'), '--edition=2021', str(src), '-o', str(binary)],
            check=True,
        )
        res = subprocess.run([str(binary)])
        if res.returncode:
            raise SystemExit(res.returncode)


if __name__ == '__main__':
    main()
