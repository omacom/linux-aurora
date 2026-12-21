#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Host test for staged, compute-prefixed, and 2-pair sibling renders on G17 render_direct.

Compiles production `Pair::own_dependencies()` and `RenderDependencies::extend_render()`
(`queue/render.rs`), `SiblingRenderDependencies` and
`Registry::sibling_render_dependencies()` (`runtime/render/dependencies.rs`),
and `Registry::render_dependencies()` (`runtime/render/submit.rs`), and
inspects `render_direct()` / `lend_render()` (`runtime/render/direct.rs`) to
verify:
1. `render_direct()` admits staged, compute-prefixed, and 2-pair sibling renders.
2. `lend_render()` snapshots sibling-pair prefix dependencies before sampling host
   growth, resolves both `tiling_wait_through[1]` and `wait_through[1]` across
   every compute queue owned by `owner` under the device mutex (returning
   `Ok(None)` on `EAGAIN` or non-zero recovery state), and `render_direct()`
   merges the sibling snapshot and copies compute dependencies into
   `RenderDependencies`.
3. Direct-vs-mutex parity: on 1-pair and 2-pair setups (live resident sibling,
   borrowed sibling via `borrowed_dependencies`, tiling-only prefix, staged and
   fragment_barriers renders, and failed sibling predecessors), merging
   `Pair::own_dependencies()` with `Registry::sibling_render_dependencies()`
   produces identical `(render, render_tiling, tiling)` sets to
   `Registry::render_dependencies()`.
"""
import argparse
import os
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
G17 = ROOT / 'drivers/gpu/drm/asahi/g17'

MUTATIONS = [
    'reject-staged',
    'skip-render-tiling',
    'skip-tiling-prefix',
    'skip-compute-resolve',
    'skip-eagain-fallback',
    'skip-sibling-merge',
    'skip-borrowed-sibling',
    'skip-tiling-sibling',
]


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
    render_src = (G17 / 'queue/render.rs').read_text()
    direct_src = (G17 / 'runtime/render/direct.rs').read_text()
    deps_src = (G17 / 'runtime/render/dependencies.rs').read_text()
    submit_src = (G17 / 'runtime/render/submit.rs').read_text()

    own_fn = item(render_src, 'pub(crate) fn own_dependencies(')
    lend_fn = item(direct_src, 'fn lend_render(')
    direct_fn = item(direct_src, 'pub(in crate::g17::runtime) fn render_direct(')
    sib_struct = item(deps_src, 'pub(in crate::g17::runtime) struct SiblingRenderDependencies')
    sib_impl = item(deps_src, 'impl SiblingRenderDependencies {')
    sib_fn = item(deps_src, 'pub(in crate::g17::runtime) fn sibling_render_dependencies(')
    reg_deps_fn = item(submit_src, 'fn render_dependencies(')

    if mutation == 'reject-staged':
        old = '|| self.admission_open().is_err()'
        assert old in direct_fn
        direct_fn = direct_fn.replace(old, '|| pass.stage_prefixes\n            ' + old, 1)
    elif mutation == 'skip-render-tiling':
        old = 'if staged {'
        assert old in own_fn
        own_fn = own_fn.replace(old, 'if false && staged {', 1)
    elif mutation == 'skip-tiling-prefix':
        old = 'if staged\n            ||'
        assert old in own_fn
        own_fn = own_fn.replace(old, 'if false\n            ||', 1)
    elif mutation == 'skip-compute-resolve':
        old = 'dependencies.compute_count = loan.compute_count;'
        assert old in direct_fn
        direct_fn = direct_fn.replace(old, 'dependencies.compute_count = 0;', 1)
    elif mutation == 'skip-eagain-fallback':
        old = 'Err(error) if error == EAGAIN => return Ok(None),'
        assert old in lend_fn
        lend_fn = lend_fn.replace(old, 'Err(error) if error == EAGAIN => return Err(error),', 1)
    elif mutation == 'skip-sibling-merge':
        old = 'loan.sibling.merge_into(&mut dependencies)?;'
        assert old in direct_fn
        direct_fn = direct_fn.replace(old, 'let _ = &loan.sibling;', 1)
    elif mutation == 'skip-borrowed-sibling':
        old = 'else if let Some(dependencies) = entry.borrowed_dependencies.as_ref() {'
        assert old in sib_fn
        sib_fn = sib_fn.replace(
            old,
            'else if let Some(dependencies) = None::<&BorrowedDeps> {',
            1,
        )
    elif mutation == 'skip-tiling-sibling':
        old = 'packet.order.tiling_wait_through[0],'
        assert sib_fn.count(old) == 2, sib_fn.count(old)
        sib_fn = sib_fn.replace(old, 'None,')

    guard_end = direct_fn.index('return None;\n        }')
    direct_guard = direct_fn[:guard_end]
    admits_staged_and_compute = (
        'stage_prefixes' not in direct_guard
        and 'wait_through[1]' not in direct_guard
        and 'tiling_wait_through[1]' not in direct_guard
    )
    snapshots_sibling_before_growth = (
        'let sibling = self.queues.sibling_render_dependencies(slot, owner, packet)?;' in lend_fn
        and lend_fn.index('sibling_render_dependencies(slot, owner, packet)')
        < lend_fn.index('host_growth_target(packet)')
        and 'loan.sibling.merge_into(&mut dependencies)?;' in direct_fn
    )
    resolves_compute_in_lend = (
        'packet.order.tiling_wait_through[1]' in lend_fn
        and 'packet.order.wait_through[1]' in lend_fn
        and 'self\n                .queues\n                .compute' in lend_fn
        and lend_fn.count('Err(error) if error == EAGAIN => return Ok(None),') == 2
        and 'dependencies.compute_count = loan.compute_count;' in direct_fn
        and 'dependencies.fragment_compute_count = loan.fragment_compute_count;' in direct_fn
    )

    own_host = (
        own_fn
        .replace('pub(crate) ', '')
        .replace('crate::g17::dependency::Frontier', 'Frontier')
    )
    sib_struct_host = (
        sib_struct
        .replace('pub(in crate::g17::runtime) ', '')
    )
    sib_impl_host = (
        sib_impl
        .replace('pub(in crate::g17::runtime) ', '')
        .replace('crate::g17::queue::render::RenderDependencies', 'RenderDependencies')
    )
    sib_fn_host = sib_fn.replace('pub(in crate::g17::runtime) ', '')
    reg_deps_host = (
        reg_deps_fn
        .replace('crate::g17::queue::render::RenderDependencies', 'RenderDependencies')
        .replace('crate::g17::command::Validated', 'Validated')
    )

    return f'''
use std::sync::Arc;

const EOVERFLOW: i32 = -75;
const ECANCELED: i32 = -125;
type Result<T = ()> = std::result::Result<T, i32>;

#[derive(Copy, Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
struct KickDependency(u64);
impl KickDependency {{
    const ZERO: Self = Self(0);
}}

struct Pass {{
    stage_prefixes: bool,
    fragment_barriers: bool,
}}

enum Validated {{
    Render {{ pass: Pass }},
}}

struct Order {{
    wait_through: [Option<u64>; 2],
    tiling_wait_through: [Option<u64>; 2],
}}

struct Completion;
impl Completion {{
    fn status(&self) -> u32 {{ 0 }}
}}

struct Packet {{
    command: Validated,
    order: Order,
    completion: Completion,
}}

struct Frontier(Vec<KickDependency>);
impl Frontier {{
    fn new() -> Self {{ Self(Vec::new()) }}
    fn as_slice(&self) -> &[KickDependency] {{ &self.0 }}
}}

{sib_struct_host}
{sib_impl_host}

#[derive(Debug, PartialEq, Eq)]
struct RenderDependencies {{
    render: [KickDependency; 2],
    render_count: usize,
    render_tiling: [KickDependency; 2],
    render_tiling_count: usize,
    tiling: [KickDependency; 2],
    tiling_count: usize,
    compute: [KickDependency; 3],
    compute_count: usize,
    fragment_compute: [KickDependency; 3],
    fragment_compute_count: usize,
}}

impl RenderDependencies {{
    const EMPTY: Self = Self {{
        render: [KickDependency::ZERO; 2],
        render_count: 0,
        render_tiling: [KickDependency::ZERO; 2],
        render_tiling_count: 0,
        tiling: [KickDependency::ZERO; 2],
        tiling_count: 0,
        compute: [KickDependency::ZERO; 3],
        compute_count: 0,
        fragment_compute: [KickDependency::ZERO; 3],
        fragment_compute_count: 0,
    }};
    fn normalized(&self) -> (Vec<KickDependency>, Vec<KickDependency>, Vec<KickDependency>) {{
        let mut r = self.render[..self.render_count].to_vec();
        let mut rt = self.render_tiling[..self.render_tiling_count].to_vec();
        let mut t = self.tiling[..self.tiling_count].to_vec();
        r.sort();
        rt.sort();
        t.sort();
        (r, rt, t)
    }}
}}

#[derive(Clone)]
struct Pair {{
    owner: u64,
    qid_base: u64,
    seqs: Vec<(u64, i32)>,
}}

impl Pair {{
    fn collect_dependencies(&self, owner: u64, _status: u32, prefix: Option<u64>, out: &mut Frontier, _compute: bool) -> Result {{
        if self.owner != owner {{ return Ok(()); }}
        if let Some(p) = prefix {{
            let mut latest: Option<u64> = None;
            for &(s, st) in &self.seqs {{
                if s <= p {{
                    if st < 0 {{ return Err(ECANCELED); }}
                    if st == 0 {{
                        latest = Some(latest.map_or(s, |prev| prev.max(s)));
                    }}
                }}
            }}
            if let Some(s) = latest {{
                out.0.push(KickDependency(self.qid_base + 100 + s));
            }}
        }}
        Ok(())
    }}
    fn collect_tiling_dependencies(&self, owner: u64, _status: u32, prefix: Option<u64>, out: &mut Frontier) -> Result {{
        if self.owner != owner {{ return Ok(()); }}
        if let Some(p) = prefix {{
            let mut latest: Option<u64> = None;
            for &(s, st) in &self.seqs {{
                if s <= p {{
                    if st < 0 {{ return Err(ECANCELED); }}
                    if st == 0 {{
                        latest = Some(latest.map_or(s, |prev| prev.max(s)));
                    }}
                }}
            }}
            if let Some(s) = latest {{
                out.0.push(KickDependency(self.qid_base + 200 + s));
            }}
        }}
        Ok(())
    }}
    {own_host}
}}

#[derive(Clone)]
struct BorrowedDeps {{
    pair: Pair,
}}

impl BorrowedDeps {{
    fn collect(&self, owner: u64, status: u32, prefix: Option<u64>, out: &mut Frontier, compute: bool) -> Result {{
        self.pair.collect_dependencies(owner, status, prefix, out, compute)
    }}
    fn collect_tiling(&self, owner: u64, status: u32, prefix: Option<u64>, out: &mut Frontier) -> Result {{
        self.pair.collect_tiling_dependencies(owner, status, prefix, out)
    }}
}}

struct Reservation {{
    owner: u64,
}}

struct RenderEntry {{
    reservation: Reservation,
    pair: Option<Pair>,
    borrowed_dependencies: Option<BorrowedDeps>,
}}

struct RenderState {{
    entries: Vec<Option<RenderEntry>>,
    populated_mask: u64,
}}
impl RenderState {{
    fn from_entries(entries: Vec<Option<RenderEntry>>) -> Self {{
        let populated_mask = entries.iter().enumerate().fold(0u64, |m, (i, e)| if e.is_some() {{ m | (1u64 << i) }} else {{ m }});
        Self {{ entries, populated_mask }}
    }}
}}

struct ComputeQueue;
impl ComputeQueue {{
    fn owner(&self) -> Option<u64> {{ None }}
    fn dependency(&self, _owner: u64, _status: u32, _prefix: Option<u64>, _state: u32) -> Result<Option<KickDependency>> {{
        Ok(None)
    }}
}}

struct ComputeEntry {{
    queue: Option<Box<ComputeQueue>>,
}}

struct Registry {{
    render: RenderState,
    compute: Vec<Option<ComputeEntry>>,
}}

impl Registry {{
    fn render_prefix(&self, owner: u64, packet: &Arc<Packet>) -> Result<Frontier> {{
        self.render_prefix_at(owner, packet, packet.order.wait_through[0])
    }}
    fn render_prefix_at(&self, owner: u64, packet: &Arc<Packet>, prefix: Option<u64>) -> Result<Frontier> {{
        let mut frontier = Frontier::new();
        for entry in self.render.entries.iter().flatten() {{
            if let Some(pair) = entry.pair.as_ref() {{
                pair.collect_dependencies(owner, packet.completion.status(), prefix, &mut frontier, false)?;
            }} else if let Some(deps) = entry.borrowed_dependencies.as_ref() {{
                deps.collect(owner, packet.completion.status(), prefix, &mut frontier, false)?;
            }}
        }}
        Ok(frontier)
    }}
    fn tiling_prefix(&self, owner: u64, packet: &Arc<Packet>) -> Result<Frontier> {{
        let mut frontier = Frontier::new();
        for entry in self.render.entries.iter().flatten() {{
            if let Some(pair) = entry.pair.as_ref() {{
                pair.collect_tiling_dependencies(owner, packet.completion.status(), packet.order.wait_through[0], &mut frontier)?;
            }} else if let Some(deps) = entry.borrowed_dependencies.as_ref() {{
                deps.collect_tiling(owner, packet.completion.status(), packet.order.wait_through[0], &mut frontier)?;
            }}
        }}
        Ok(frontier)
    }}
    {sib_fn_host}
    {reg_deps_host}
}}

fn direct_combined(reg: &Registry, slot: u8, own: &Pair, owner: u64, pkt: &Arc<Packet>) -> Result<RenderDependencies> {{
    let sib = reg.sibling_render_dependencies(slot, owner, pkt)?;
    let mut deps = own.own_dependencies(owner, pkt)?;
    sib.merge_into(&mut deps)?;
    Ok(deps)
}}

fn staged_pkt(whole: Option<u64>, tiling: Option<u64>) -> Arc<Packet> {{
    Arc::new(Packet {{
        command: Validated::Render {{ pass: Pass {{ stage_prefixes: true, fragment_barriers: false }} }},
        order: Order {{ wait_through: [whole, None], tiling_wait_through: [tiling, None] }},
        completion: Completion,
    }})
}}

fn main() {{
    assert!({str(admits_staged_and_compute).lower()}, "render_direct must admit staged and compute-prefixed renders");
    assert!({str(snapshots_sibling_before_growth).lower()}, "lend_render must snapshot sibling dependencies before host_growth_target and render_direct must merge them");
    assert!({str(resolves_compute_in_lend).lower()}, "lend_render must resolve all owner compute prefixes with EAGAIN fallback");

    // 1. Single-pair staged render: direct == mutex.
    let slot1_pair = Pair {{ owner: 1, qid_base: 1000, seqs: vec![(3, 0), (5, 0)] }};
    let reg_single = Registry {{
        render: RenderState::from_entries(vec![
            None,
            Some(RenderEntry {{ reservation: Reservation {{ owner: 1 }}, pair: Some(slot1_pair.clone()), borrowed_dependencies: None }}),
        ]),
        compute: vec![],
    }};
    let staged = staged_pkt(Some(5), Some(3));
    let direct_deps = direct_combined(&reg_single, 1, &slot1_pair, 1, &staged).unwrap();
    let mutex_deps = reg_single.render_dependencies(1, &staged, 0).unwrap();
    assert_eq!(direct_deps.normalized(), mutex_deps.normalized());
    assert_eq!(&direct_deps.render[..direct_deps.render_count], &[KickDependency(1105)]);
    assert_eq!(&direct_deps.render_tiling[..direct_deps.render_tiling_count], &[KickDependency(1103)]);
    assert_eq!(&direct_deps.tiling[..direct_deps.tiling_count], &[KickDependency(1205)]);

    // 2. Non-staged render without fragment_barriers keeps render_tiling and tiling empty.
    let plain = Arc::new(Packet {{
        command: Validated::Render {{ pass: Pass {{ stage_prefixes: false, fragment_barriers: false }} }},
        order: Order {{ wait_through: [Some(5), None], tiling_wait_through: [Some(5), None] }},
        completion: Completion,
    }});
    let plain_direct = direct_combined(&reg_single, 1, &slot1_pair, 1, &plain).unwrap();
    let plain_mutex = reg_single.render_dependencies(1, &plain, 0).unwrap();
    assert_eq!(plain_direct.normalized(), plain_mutex.normalized());
    assert_eq!(plain_direct.render_tiling_count, 0);
    assert_eq!(plain_direct.tiling_count, 0);

    // 3. 2-pair live resident sibling (slot 2) holding seq 3 belonging to wait_through[0] & tiling_wait_through[0]:
    //    direct_combined MUST capture both pairs' exact KickDependencies and match Registry::render_dependencies().
    let slot1_only5 = Pair {{ owner: 1, qid_base: 1000, seqs: vec![(5, 0)] }};
    let sib_seq3 = Pair {{ owner: 1, qid_base: 2000, seqs: vec![(3, 0)] }};
    let reg_live_sib = Registry {{
        render: RenderState::from_entries(vec![
            None,
            Some(RenderEntry {{ reservation: Reservation {{ owner: 1 }}, pair: Some(slot1_only5.clone()), borrowed_dependencies: None }}),
            Some(RenderEntry {{ reservation: Reservation {{ owner: 1 }}, pair: Some(sib_seq3.clone()), borrowed_dependencies: None }}),
        ]),
        compute: vec![],
    }};
    let direct_two = direct_combined(&reg_live_sib, 1, &slot1_only5, 1, &staged).unwrap();
    let mutex_two = reg_live_sib.render_dependencies(1, &staged, 0).unwrap();
    assert_eq!(direct_two.normalized(), mutex_two.normalized(), "2-pair live sibling direct must match mutex");
    assert_eq!(&direct_two.render_tiling[..direct_two.render_tiling_count], &[KickDependency(2103)]);
    assert_eq!(direct_two.render_count, 2);
    assert_eq!(direct_two.tiling_count, 2);

    // 4. Tiling-only prefix scope (wait_through[0]=None, tiling_wait_through[0]=Some(3)) on live sibling:
    let tiling_only = staged_pkt(None, Some(3));
    let direct_to = direct_combined(&reg_live_sib, 1, &slot1_only5, 1, &tiling_only).unwrap();
    let mutex_to = reg_live_sib.render_dependencies(1, &tiling_only, 0).unwrap();
    assert_eq!(direct_to.normalized(), mutex_to.normalized());
    assert_eq!(&direct_to.render_tiling[..direct_to.render_tiling_count], &[KickDependency(2103)]);
    assert_eq!(direct_to.render_count, 0);

    // 5. Borrowed sibling pair (slot 2 lent out, pair=None, borrowed_dependencies=Some) holding seq 3:
    let reg_borrowed_sib = Registry {{
        render: RenderState::from_entries(vec![
            None,
            Some(RenderEntry {{ reservation: Reservation {{ owner: 1 }}, pair: Some(slot1_only5.clone()), borrowed_dependencies: None }}),
            Some(RenderEntry {{ reservation: Reservation {{ owner: 1 }}, pair: None, borrowed_dependencies: Some(BorrowedDeps {{ pair: sib_seq3.clone() }}) }}),
        ]),
        compute: vec![],
    }};
    let direct_bor = direct_combined(&reg_borrowed_sib, 1, &slot1_only5, 1, &staged).unwrap();
    let mutex_bor = reg_borrowed_sib.render_dependencies(1, &staged, 0).unwrap();
    assert_eq!(direct_bor.normalized(), mutex_bor.normalized(), "borrowed sibling direct must match mutex");
    assert_eq!(&direct_bor.render_tiling[..direct_bor.render_tiling_count], &[KickDependency(2103)]);

    // 6. fragment_barriers=true, stage_prefixes=false where own pair is empty and sibling holds seq 3:
    let slot1_empty = Pair {{ owner: 1, qid_base: 1000, seqs: vec![] }};
    let reg_frag_bar = Registry {{
        render: RenderState::from_entries(vec![
            None,
            Some(RenderEntry {{ reservation: Reservation {{ owner: 1 }}, pair: Some(slot1_empty.clone()), borrowed_dependencies: None }}),
            Some(RenderEntry {{ reservation: Reservation {{ owner: 1 }}, pair: Some(sib_seq3), borrowed_dependencies: None }}),
        ]),
        compute: vec![],
    }};
    let frag_bar = Arc::new(Packet {{
        command: Validated::Render {{ pass: Pass {{ stage_prefixes: false, fragment_barriers: true }} }},
        order: Order {{ wait_through: [Some(5), None], tiling_wait_through: [None, None] }},
        completion: Completion,
    }});
    let direct_fb = direct_combined(&reg_frag_bar, 1, &slot1_empty, 1, &frag_bar).unwrap();
    let mutex_fb = reg_frag_bar.render_dependencies(1, &frag_bar, 0).unwrap();
    assert_eq!(direct_fb.normalized(), mutex_fb.normalized(), "fragment_barriers sibling-only must match mutex");
    assert_eq!(&direct_fb.render[..direct_fb.render_count], &[KickDependency(2103)]);
    assert_eq!(&direct_fb.tiling[..direct_fb.tiling_count], &[KickDependency(2203)]);

    // 7. Failed sibling predecessor propagates ECANCELED.
    let sib_failed = Pair {{ owner: 1, qid_base: 2000, seqs: vec![(3, -5)] }};
    let reg_failed_sib = Registry {{
        render: RenderState::from_entries(vec![
            None,
            Some(RenderEntry {{ reservation: Reservation {{ owner: 1 }}, pair: Some(slot1_only5.clone()), borrowed_dependencies: None }}),
            Some(RenderEntry {{ reservation: Reservation {{ owner: 1 }}, pair: Some(sib_failed), borrowed_dependencies: None }}),
        ]),
        compute: vec![],
    }};
    assert_eq!(reg_failed_sib.sibling_render_dependencies(1, 1, &staged).err(), Some(ECANCELED));

    // 8. Sibling pair holding only newer work (seq 10 > wait_through[0]=5): sibling empty, matches mutex.
    let sib_newer = Pair {{ owner: 1, qid_base: 2000, seqs: vec![(10, 0)] }};
    let reg_newer_sib = Registry {{
        render: RenderState::from_entries(vec![
            None,
            Some(RenderEntry {{ reservation: Reservation {{ owner: 1 }}, pair: Some(slot1_pair.clone()), borrowed_dependencies: None }}),
            Some(RenderEntry {{ reservation: Reservation {{ owner: 1 }}, pair: Some(sib_newer), borrowed_dependencies: None }}),
        ]),
        compute: vec![],
    }};
    let sib_empty = reg_newer_sib.sibling_render_dependencies(1, 1, &staged).unwrap();
    assert_eq!(sib_empty.render_count, 0);
    assert_eq!(sib_empty.render_tiling_count, 0);
    assert_eq!(sib_empty.tiling_count, 0);
    assert_eq!(
        direct_combined(&reg_newer_sib, 1, &slot1_pair, 1, &staged).unwrap().normalized(),
        reg_newer_sib.render_dependencies(1, &staged, 0).unwrap().normalized()
    );

    println!("PASS g17 direct render stage_prefixes + compute prefixes + 2-pair sibling merge");
}}
'''


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--mutation', choices=MUTATIONS)
    args = ap.parse_args()

    src = build_harness(args.mutation)
    with tempfile.TemporaryDirectory(prefix='g17-direct-staged-') as tmp:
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
