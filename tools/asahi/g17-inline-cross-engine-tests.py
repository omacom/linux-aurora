#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Host test for G17 inline cross-engine publication behind already-published producers.

Compiles production `has_host_dependencies()` (`job.rs`), the firmware-producer
dependency filtering in `queue/mod.rs`, and the early-publication guards in
`try_compute_early()` (`runtime.rs`) and `try_render_early()`
(`runtime/render/submit.rs`) to prove:
1. Already-inline-published or already-scheduled cross-engine producers do not
   add `scheduled` waits to `dependencies`, so consumers stay eligible for
   inline publication while retaining producer failure tracking.
2. Unpublished cross-engine producers still add their `scheduled` fence to
   `dependencies` so the consumer waits for producer publication in `drm_sched`.
3. `try_compute_early()` and `try_render_early()` gate on host dependencies
   only (`has_host_dependencies()`), allowing firmware-ordered cross-engine
   packets to publish inline while still keeping host-waited packets on
   `drm_sched`.
4. Failed firmware producers are caught by `check_firmware_producers()` in both
   `try_compute_early()` and `try_render_early()`, failing the consumer
   unpublished before any hardware publication.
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
    'always-wait-scheduled',
    'skip-unpublished-scheduled',
    'block-firmware-early',
    'skip-compute-producer-check',
    'skip-render-producer-check',
    'copy-try-early-bool',
    'host-deps-skip-shared',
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
    job_src = (G17 / 'job.rs').read_text()
    queue_src = (G17 / 'queue/mod.rs').read_text()
    runtime_src = (G17 / 'runtime.rs').read_text()
    submit_src = (G17 / 'runtime/render/submit.rs').read_text()

    has_host_fn = item(job_src, 'pub(crate) fn has_host_dependencies(')
    has_deps_fn = item(job_src, 'pub(crate) fn has_dependencies(')
    inputs_fn = item(job_src, 'fn inputs(&self)')
    comp_early_fn = item(runtime_src, 'pub(super) fn try_compute_early(')
    rend_early_fn = item(submit_src, 'pub(in crate::g17) fn try_render_early(')

    # Extract the firmware_sched_wait selection/filtering and producer_check.
    sel_start = queue_src.index('let firmware_sched_wait = ordering')
    sel_end = queue_src.index(';', sel_start) + 1
    sched_filter = queue_src[sel_start:sel_end]
    check_start = queue_src.index('let producer_check =')
    check_end = queue_src.index(';', check_start) + 1
    producer_check = queue_src[check_start:check_end]
    producer_check = producer_check.replace('order.wait_through[other]', 'prefix')

    # Extract the exact inline_published expression from Scheduler::enqueue()
    # (both the M5 RtScheduler fast path and the drm_sched fallback path must agree).
    inline_pub_sig = '            inline_published: '
    exprs = []
    pos = 0
    while True:
        idx = job_src.find(inline_pub_sig, pos)
        if idx < 0:
            break
        ip_start = idx + len(inline_pub_sig)
        ip_end = job_src.index(',', ip_start)
        exprs.append(job_src[ip_start:ip_end].strip())
        pos = ip_end
    assert len(exprs) == 2 and exprs[0] == exprs[1], exprs
    inline_pub_expr = exprs[0]

    inline_gate = 'if !*published'
    if mutation == 'always-wait-scheduled':
        inline_gate = 'if true'
        old = '.filter(|scheduled| job::fence_status(scheduled) <= 0)'
        assert old in sched_filter
        sched_filter = sched_filter.replace(old, '', 1)
    elif mutation == 'skip-unpublished-scheduled':
        old = '.filter(|scheduled| job::fence_status(scheduled) <= 0)'
        assert old in sched_filter
        sched_filter = sched_filter.replace(old, '.filter(|_| false)', 1)
    elif mutation == 'block-firmware-early':
        old = 'packet.has_host_dependencies()'
        assert old in comp_early_fn and old in rend_early_fn
        comp_early_fn = comp_early_fn.replace(old, 'packet.has_dependencies()', 1)
        rend_early_fn = rend_early_fn.replace(old, 'packet.has_dependencies()', 1)
    elif mutation == 'skip-compute-producer-check':
        old = 'if let Err(error) = packet.check_firmware_producers() {'
        assert old in comp_early_fn
        comp_early_fn = comp_early_fn.replace(old, 'if let Err::<(), i32>(error) = Ok(()) {', 1)
    elif mutation == 'skip-render-producer-check':
        old = 'if let Err(error) = packet.check_firmware_producers() {'
        assert old in rend_early_fn
        rend_early_fn = rend_early_fn.replace(old, 'if let Err::<(), i32>(error) = Ok(()) {', 1)
    elif mutation == 'host-deps-skip-shared':
        old = 'self.inputs().next().is_some()'
        assert old in has_host_fn
        has_host_fn = has_host_fn.replace(old, '!self.inputs.is_empty()', 1)
    elif mutation == 'copy-try-early-bool':
        assert inline_pub_expr == 'inline && packet.is_published()', inline_pub_expr
        inline_pub_expr = 'inline'

    # Verify structural pieces that feed into inline_published.
    fences_has_inline = (
        'pub(crate) inline_published: bool,' in job_src
        and 'if !entry.inline_published() {' in queue_src
        and 'firmware_sched_wait = Some(entry.scheduled());' in queue_src
    )

    # Extract the guard prefix of try_compute_early and try_render_early up to begin_publication.
    comp_guard_start = comp_early_fn.index('{') + 1
    comp_guard_end = comp_early_fn.index('let mut deferred =', comp_guard_start)
    comp_guard = comp_early_fn[comp_guard_start:comp_guard_end]

    rend_guard_start = rend_early_fn.index('{') + 1
    rend_guard_end = rend_early_fn.index('let admission =', rend_guard_start)
    rend_guard = rend_early_fn[rend_guard_start:rend_guard_end]

    sched_filter_std = sched_filter

    return f'''
use std::cell::Cell;
use std::sync::atomic::{{AtomicUsize, Ordering}};

const ECANCELED: i32 = -125;
type Result<T = ()> = std::result::Result<T, i32>;

#[derive(Clone, Copy)]
struct Fence {{
    id: u32,
    status: i32,
}}

mod job {{
    use super::Fence;
    pub fn fence_status(f: &Fence) -> i32 {{
        f.status
    }}
}}

struct ProducerWaits {{
    last: Option<Fence>,
}}

impl ProducerWaits {{
    fn new() -> Self {{ Self {{ last: None }} }}
    fn producer(&mut self, fence: &Fence, mut emit: impl FnMut(&Fence) -> Result) -> Result {{
        if let Some(prev) = self.last.replace(*fence) {{
            emit(&prev)?;
        }}
        Ok(())
    }}
    fn finish(self, mut emit: impl FnMut(&Fence) -> Result) -> Result {{
        if let Some(last) = self.last {{
            emit(&last)?;
        }}
        Ok(())
    }}
}}

struct Completion {{
    failed_unpublished: Cell<Option<i32>>,
}}

impl Completion {{
    fn sources(&self) -> Option<()> {{ None }}
    fn fail_unpublished(&self, err: i32) {{
        self.failed_unpublished.set(Some(err));
    }}
}}

/// A command's share of its submission's input fences.
struct CommandInputs(Vec<Fence>);

impl CommandInputs {{
    fn fences(&self) -> &[Fence] {{
        &self.0
    }}
}}

struct Packet {{
    inputs: Vec<Fence>,
    shared_inputs: Option<CommandInputs>,
    producers: Option<Result>,
    began: Cell<bool>,
    published: Cell<bool>,
    early_result: Cell<Option<Result>>,
    completion: Completion,
}}

impl Packet {{
    {has_deps_fn.replace('pub(crate) ', '')}
    {has_host_fn.replace('pub(crate) ', '')}
    {inputs_fn}
    fn check_firmware_producers(&self) -> Result {{
        self.producers.unwrap_or(Ok(()))
    }}
    fn begin_publication(&self) -> bool {{
        let ok = !self.began.get();
        self.began.set(true);
        ok
    }}
    fn is_published(&self) -> bool {{
        self.published.get()
    }}
    fn set_early_result(&self, res: Result) {{
        self.early_result.set(Some(res));
    }}
}}

fn compute_inline_published(inline: bool, packet: &Packet) -> bool {{
    {inline_pub_expr}
}}

struct Backend {{
    backlog: AtomicUsize,
    compute_backlog: AtomicUsize,
    traversal_ok: bool,
}}

impl Backend {{
    fn sources_published(&self, _: &Packet) -> Result<bool> {{ unreachable!() }}
    fn traversal_inline(&self, _packet: &Packet) -> bool {{
        self.traversal_ok
    }}
    fn run_compute_early_guard(&self, packet: &Packet) -> bool {{
        {comp_guard}
        true
    }}
    fn run_render_early_guard(&self, packet: &Packet) -> bool {{
        {rend_guard}
        true
    }}
}}

struct OrderingStub<'a> {{
    firmware_sched_wait: Option<&'a Fence>,
}}
fn filter_producers(
    ordering_firmware_waits: &[(Fence, Fence)],
    ordering_firmware_published: &[bool],
) -> (Vec<Fence>, Option<(u64, Option<u64>)>) {{
    let mut dependencies: Vec<Fence> = Vec::new();
    let mut firmware_sched_wait: Option<&Fence> = None;
    let ordering_has_firmware_waits = !ordering_firmware_waits.is_empty();
    for ((scheduled, _), published) in ordering_firmware_waits.iter().zip(ordering_firmware_published.iter()) {{
        {inline_gate} {{
            firmware_sched_wait = Some(scheduled);
        }}
    }}
    let ordering = OrderingStub {{ firmware_sched_wait }};
    {sched_filter_std}
    if let Some(scheduled) = firmware_sched_wait {{
        dependencies.push(scheduled);
    }}
    let since = 3;
    let prefix = Some(10);
    {producer_check}
    (dependencies, producer_check)
}}

fn pkt(inputs: Vec<Fence>, producers: Option<Result>) -> Packet {{
    pkt_shared(inputs, None, producers)
}}

fn pkt_shared(inputs: Vec<Fence>, shared: Option<Vec<Fence>>, producers: Option<Result>) -> Packet {{
    Packet {{
        inputs,
        shared_inputs: shared.map(CommandInputs),
        producers,
        began: Cell::new(false),
        published: Cell::new(false),
        early_result: Cell::new(None),
        completion: Completion {{ failed_unpublished: Cell::new(None) }},
    }}
}}

fn main() {{
    assert!({str(fences_has_inline).lower()}, "Fences::inline_published must flow into EnqueueOrdering");

    let sched_pending = Fence {{ id: 10, status: 0 }};
    let sched_done = Fence {{ id: 11, status: 1 }};
    let comp_pending = Fence {{ id: 20, status: 0 }};

    // 1. Producer published inline: no scheduled dependency, failure log tracked.
    let (deps, check) = filter_producers(&[(sched_pending, comp_pending)], &[true]);
    assert!(deps.is_empty(), "inline-published producer must not add scheduled dependency");
    assert_eq!(check, Some((3, Some(10))));

    // 2. Producer already scheduled via drm_sched: no scheduled dependency, log tracked.
    let (deps, check) = filter_producers(&[(sched_done, comp_pending)], &[false]);
    assert!(deps.is_empty(), "already-scheduled producer must not add scheduled dependency");
    assert_eq!(check, Some((3, Some(10))));

    // 3. Producer neither inline-published nor scheduled: MUST wait on scheduled fence.
    let (deps, check) = filter_producers(&[(sched_pending, comp_pending)], &[false]);
    assert_eq!(deps.len(), 1, "unpublished producer must add scheduled dependency");
    assert_eq!(deps[0].id, 10);
    assert_eq!(check, Some((3, Some(10))));

    let (deps, check) = filter_producers(&[], &[]);
    assert!(deps.is_empty());
    assert_eq!(check, None);

    // 4. Early guards allow firmware-only cross-engine dependencies, block host waits.
    let b = Backend {{
        backlog: AtomicUsize::new(0),
        compute_backlog: AtomicUsize::new(0),
        traversal_ok: true,
    }};
    let p_fw_c = pkt(vec![], Some(Ok(())));
    assert!(b.run_compute_early_guard(&p_fw_c), "compute must publish inline with firmware-only deps");
    assert!(p_fw_c.completion.failed_unpublished.get().is_none());

    let p_fw_r = pkt(vec![], Some(Ok(())));
    assert!(b.run_render_early_guard(&p_fw_r), "render must publish inline with firmware-only deps");
    assert!(p_fw_r.completion.failed_unpublished.get().is_none());

    let p_host = pkt(vec![sched_pending], Some(Ok(())));
    assert!(!b.run_compute_early_guard(&p_host), "compute with host dep must stay on drm_sched");
    assert!(!b.run_render_early_guard(&p_host), "render with host dep must stay on drm_sched");

    // A submission's own inputs, shared by its commands, are host waits too.
    let p_shared = pkt_shared(vec![], Some(vec![sched_pending]), Some(Ok(())));
    assert!(!b.run_compute_early_guard(&p_shared), "compute with a shared input must stay on drm_sched");
    assert!(!b.run_render_early_guard(&p_shared), "render with a shared input must stay on drm_sched");

    // 5. Failed firmware producer fails consumer unpublished in both compute and render.
    let p_err_c = pkt(vec![], Some(Err(ECANCELED)));
    assert!(b.run_compute_early_guard(&p_err_c));
    assert_eq!(p_err_c.completion.failed_unpublished.get(), Some(ECANCELED), "compute must catch failed producer");
    assert_eq!(p_err_c.early_result.get(), Some(Err(ECANCELED)));

    let p_err_r = pkt(vec![], Some(Err(ECANCELED)));
    assert!(b.run_render_early_guard(&p_err_r));
    assert_eq!(p_err_r.completion.failed_unpublished.get(), Some(ECANCELED), "render must catch failed producer");
    assert_eq!(p_err_r.early_result.get(), Some(Err(ECANCELED)));

    // 6. Early failed producer (try_early returned true without hardware publication)
    //    followed by a cross-engine consumer: inline_published MUST be false so the
    //    consumer keeps its scheduled-fence wait and never omits it.
    assert!(!p_err_c.is_published(), "early failed producer was never published to firmware");
    let prod_inline_pub = compute_inline_published(true, &p_err_c);
    assert!(!prod_inline_pub, "inline_published must be false when try_early failed unpublished");
    let (deps, check) = filter_producers(&[(sched_pending, comp_pending)], &[prod_inline_pub]);
    assert_eq!(deps.len(), 1, "consumer after early-failed producer must keep scheduled wait");
    assert_eq!(deps[0].id, 10);
    assert_eq!(check, Some((3, Some(10))));

    // Confirm a genuinely firmware-published inline producer sets inline_published = true.
    let p_ok = pkt(vec![], None);
    p_ok.published.set(true);
    assert!(compute_inline_published(true, &p_ok));
    assert!(!compute_inline_published(false, &p_ok));

    println!("PASS g17 inline cross-engine publication");
}}
'''


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--mutation', choices=MUTATIONS)
    args = ap.parse_args()

    src = build_harness(args.mutation)
    with tempfile.TemporaryDirectory(prefix='g17-inline-xeng-') as tmp:
        rs = os.path.join(tmp, 'harness.rs')
        bin_path = os.path.join(tmp, 'harness')
        Path(rs).write_text(src)
        c = subprocess.run(['rustc', '-O', rs, '-o', bin_path], capture_output=True, text=True)
        if c.returncode != 0:
            sys.stderr.write(c.stderr)
            return 2
        r = subprocess.run([bin_path], capture_output=True, text=True)
        sys.stdout.write(r.stdout)
        sys.stderr.write(r.stderr)
        return r.returncode


if __name__ == '__main__':
    sys.exit(main())
