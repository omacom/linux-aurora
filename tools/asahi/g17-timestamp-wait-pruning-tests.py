#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Host test for pruned timestamp waits and lockless completion status in EnqueueOrdering.

Extracts `collect_timestamp_waits` and `EnqueueOrdering::build` directly from
`drivers/gpu/drm/asahi/g17/queue/mod.rs` and verifies:
1. Lockless `job::completion_fence_status` (backed by `asahi_g17_completion_fence_status`)
   is used for timestamp-wait filtering; `job::fence_status` is never called there.
2. `collect_timestamp_waits` receives the already-probed `publication` directly instead of
   re-probing `entry.pending_publication()`, and `other_covered` skips probing when
   `!host_waits && !same_wait`.
3. Covered entries (`sequence <= covered[engine_index]`) skip both `pending_publication()`
   and `collect_timestamp_waits()` across `has_outputs`, `!has_outputs`, `same_wait`
   (`query_access`), `cross_chain`, and `!cross_chain` (`host_waits`), without ever dropping
   a timestamp writer or a settled-then-failed entry.
"""
import argparse
import os
import subprocess
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
G17 = ROOT / 'drivers/gpu/drm/asahi/g17'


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
    queue_src = (G17 / 'queue/mod.rs').read_text()
    job_src = (G17 / 'job.rs').read_text()
    scope_c = (G17 / 'sync_scope.c').read_text()

    # Structural check: completion_fence_status wraps asahi_g17_completion_fence_status,
    # which uses dma_fence_test_signaled_flag without taking fence->lock.
    comp_status_fn = item(job_src, 'pub(crate) fn completion_fence_status(')
    assert 'asahi_g17_completion_fence_status(fence.raw())' in comp_status_fn
    c_fn = item(scope_c, 'int asahi_g17_completion_fence_status(')
    assert 'dma_fence_test_signaled_flag(fence)' in c_fn
    assert 'spin_lock' not in c_fn and 'dma_fence_is_signaled(' not in c_fn

    push_unique = item(queue_src, 'fn push_unique_fence(')
    collect_ts = item(queue_src, 'fn collect_timestamp_waits<E: FrontierEntry>(')
    cross_wait = item(queue_src, 'const fn cross_engine_wait_completed(')
    cross_chain = item(queue_src, 'const fn cross_engine_chain_publication(')
    same_wait = item(queue_src, 'const fn same_engine_wait_completed(')
    build_fn = item(queue_src, 'fn build<E: FrontierEntry>(')

    if mutation == 'locked-fence-status':
        old = 'job::completion_fence_status(fence) <= 0'
        assert collect_ts.count(old) == 1
        collect_ts = collect_ts.replace(old, 'job::fence_status(fence) <= 0', 1)
    elif mutation == 'unpruned-same-chain':
        old = """                } else if status == 0 && sequence > covered[index] {
                    if let Some(publication) = entry.pending_publication() {
                        if keep(&mut predecessors, &mut covered, sequence, index, publication)? {
                            collect_timestamp_waits(
                                entry,
                                publication,
                                &mut inherited_timestamp_waits,
                            )?;
                        }"""
        new = """                } else if status == 0 {
                    if let Some(publication) = entry.pending_publication() {
                        let _ = keep(&mut predecessors, &mut covered, sequence, index, publication)?;
                        collect_timestamp_waits(
                            entry,
                            publication,
                            &mut inherited_timestamp_waits,
                        )?;"""
        assert build_fn.count(old) == 1
        build_fn = build_fn.replace(old, new, 1)
    elif mutation == 'unpruned-cross-chain':
        old = """                if sequence <= covered[other] {
                    break;
                }
                if entry.status() <= 0 {
                    if let Some(publication) = entry.pending_publication() {
                        if keep(&mut predecessors, &mut covered, sequence, other, publication)? {
                            collect_timestamp_waits(
                                entry,
                                publication,
                                &mut inherited_timestamp_waits,
                            )?;
                        }
                    }
                }"""
        new = """                if entry.status() <= 0 {
                    if let Some(publication) = entry.pending_publication() {
                        let _ = keep(&mut predecessors, &mut covered, sequence, other, publication)?;
                        collect_timestamp_waits(
                            entry,
                            publication,
                            &mut inherited_timestamp_waits,
                        )?;
                    }
                }"""
        assert build_fn.count(old) == 1
        build_fn = build_fn.replace(old, new, 1)
    elif mutation == 'double-probe':
        old = 'if publication.has_outputs() {'
        new = 'let _ = entry.pending_publication();\n    if publication.has_outputs() {'
        assert collect_ts.count(old) == 1
        collect_ts = collect_ts.replace(old, new, 1)
    elif mutation == 'skip-settled-failure':
        old = """                    if entry.pending_publication().is_none() {
                        push_unique_fence(&mut host, entry.completed())?;
                    }"""
        assert build_fn.count(old) == 1
        build_fn = build_fn.replace(old, '', 1)

    return f'''#![allow(warnings)]
use std::sync::Arc;
use std::sync::atomic::{{AtomicBool, AtomicI32, AtomicU64, AtomicUsize, Ordering}};

type Result<T = ()> = std::result::Result<T, i32>;
const GFP_KERNEL_ACCOUNT: () = ();
type KVVec<T> = KVec<T>;

struct KVec<T>(Vec<T>);
impl<T> KVec<T> {{
    fn new() -> Self {{ Self(Vec::new()) }}
    fn with_capacity(n: usize, _: ()) -> Result<Self> {{ Ok(Self(Vec::with_capacity(n))) }}
    fn push(&mut self, v: T, _: ()) -> Result {{ self.0.push(v); Ok(()) }}
    fn iter(&self) -> std::slice::Iter<'_, T> {{ self.0.iter() }}
    fn len(&self) -> usize {{ self.0.len() }}
    fn is_empty(&self) -> bool {{ self.0.is_empty() }}
    fn as_slice(&self) -> &[T] {{ self.0.as_slice() }}
}}
impl<T> std::ops::Index<usize> for KVec<T> {{
    type Output = T;
    fn index(&self, idx: usize) -> &T {{ &self.0[idx] }}
}}

#[derive(Clone)]
struct Fence {{
    id: usize,
    status: Arc<AtomicI32>,
}}
impl Fence {{
    fn new(id: usize, status: i32) -> Self {{
        Self {{ id, status: Arc::new(AtomicI32::new(status)) }}
    }}
    fn raw(&self) -> usize {{ self.id }}
    fn set_status(&self, s: i32) {{ self.status.store(s, Ordering::Release); }}
}}

static FENCE_STATUS_CALLS: AtomicUsize = AtomicUsize::new(0);
static COMPLETION_STATUS_CALLS: AtomicUsize = AtomicUsize::new(0);
static PENDING_PROBES: AtomicUsize = AtomicUsize::new(0);

mod job {{
    use super::*;
    pub(crate) fn fence_status(fence: &Fence) -> i32 {{
        FENCE_STATUS_CALLS.fetch_add(1, Ordering::Relaxed);
        fence.status.load(Ordering::Acquire)
    }}
    pub(crate) fn completion_fence_status(fence: &Fence) -> i32 {{
        COMPLETION_STATUS_CALLS.fetch_add(1, Ordering::Relaxed);
        fence.status.load(Ordering::Acquire)
    }}
}}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Engine {{ Render, Compute }}
impl Engine {{
    fn index(self) -> usize {{
        match self {{ Self::Render => 0, Self::Compute => 1 }}
    }}
}}

#[derive(Clone, Copy)]
struct Order {{
    sequence: u64,
    wait_through: [Option<u64>; 2],
    tiling_wait_through: [Option<u64>; 2],
}}
impl Order {{
    fn contains(prefix: Option<u64>, sequence: u64) -> bool {{
        sequence != 0 && prefix.is_some_and(|last| sequence <= last)
    }}
}}

struct Publication {{
    has_outputs: bool,
    pending: AtomicBool,
    reach: [AtomicU64; 2],
}}
impl Publication {{
    fn new(has_outputs: bool) -> Arc<Self> {{
        Arc::new(Self {{
            has_outputs,
            pending: AtomicBool::new(true),
            reach: [AtomicU64::new(0), AtomicU64::new(0)],
        }})
    }}
    fn has_outputs(&self) -> bool {{ self.has_outputs }}
    fn is_pending(&self) -> bool {{
        PENDING_PROBES.fetch_add(1, Ordering::Relaxed);
        self.pending.load(Ordering::Acquire)
    }}
    fn set_pending(&self, v: bool) {{ self.pending.store(v, Ordering::Release); }}
    fn reach(&self, engine: usize) -> u64 {{ self.reach[engine].load(Ordering::Relaxed) }}
    fn set_reach(&self, reach: [u64; 2]) {{
        self.reach[0].store(reach[0], Ordering::Relaxed);
        self.reach[1].store(reach[1], Ordering::Relaxed);
    }}
}}

mod outstanding {{
    pub(crate) trait Status {{
        fn status(&self) -> i32;
    }}
}}

struct Outstanding<T>(Vec<(u64, T)>);
impl<T> Outstanding<T> {{
    fn new() -> Self {{ Self(Vec::new()) }}
    fn push(&mut self, seq: u64, entry: T) {{ self.0.push((seq, entry)); }}
    fn prefix(&self, prefix: Option<u64>) -> impl DoubleEndedIterator<Item = (u64, &T)> + Clone {{
        let end = self.0.partition_point(|(seq, _)| Order::contains(prefix, *seq));
        self.0[..end].iter().map(|(seq, entry)| (*seq, entry))
    }}
}}

trait FrontierEntry: outstanding::Status {{
    fn ready_is_completed(&self) -> bool;
    fn publication(&self) -> Option<&Arc<Publication>>;
    fn pending_publication(&self) -> Option<&Arc<Publication>> {{
        self.publication().filter(|publication| publication.is_pending())
    }}
    fn timestamp_waits(&self) -> &[Fence] {{ &[] }}
    fn completed(&self) -> &Fence;
    fn scheduled(&self) -> &Fence;
    fn inline_published(&self) -> bool {{ false }}
}}

struct Entry {{
    ready_is_completed: bool,
    scheduled: Fence,
    completed: Fence,
    publication: Option<Arc<Publication>>,
    timestamp_waits: Vec<Fence>,
}}
impl outstanding::Status for Entry {{
    fn status(&self) -> i32 {{
        self.completed.status.load(Ordering::Acquire)
    }}
}}
impl FrontierEntry for Entry {{
    fn ready_is_completed(&self) -> bool {{ self.ready_is_completed }}
    fn publication(&self) -> Option<&Arc<Publication>> {{ self.publication.as_ref() }}
    fn timestamp_waits(&self) -> &[Fence] {{ &self.timestamp_waits }}
    fn completed(&self) -> &Fence {{ &self.completed }}
    fn scheduled(&self) -> &Fence {{ &self.scheduled }}
}}

{cross_wait}
{cross_chain}
{same_wait}
{push_unique}
{collect_ts}

struct EnqueueOrdering<'a> {{
    predecessors: KVec<&'a Arc<Publication>>,
    reach: [u64; 2],
    host_waits: KVec<Fence>,
    has_firmware_waits: bool,
    firmware_sched_wait: Option<&'a Fence>,
    inherited_timestamp_waits: KVec<Fence>,
}}

impl<'a> EnqueueOrdering<'a> {{
    {build_fn}
}}

fn reset_counters() {{
    FENCE_STATUS_CALLS.store(0, Ordering::Relaxed);
    COMPLETION_STATUS_CALLS.store(0, Ordering::Relaxed);
    PENDING_PROBES.store(0, Ordering::Relaxed);
}}

fn next_id() -> usize {{
    static NEXT: AtomicUsize = AtomicUsize::new(1);
    NEXT.fetch_add(1, Ordering::Relaxed)
}}

fn submit(
    lists: &mut [Outstanding<Entry>; 2],
    seq: u64,
    engine: Engine,
    wait_through: [Option<u64>; 2],
    host_waits: bool,
    query_access: bool,
    has_outputs: bool,
) -> (Arc<Publication>, Fence, Vec<usize>, Vec<usize>) {{
    let idx = engine.index();
    let order = Order {{ sequence: seq, wait_through, tiling_wait_through: wait_through }};
    let (reach, host_ids, inherited_fences, inherited_ids) = {{
        let plan = EnqueueOrdering::build(
            &lists[idx], &lists[1 - idx], order, engine, host_waits, query_access,
        ).unwrap();
        let host_ids: Vec<usize> = plan.host_waits.iter().map(Fence::raw).collect();
        let inherited_ids: Vec<usize> = plan.inherited_timestamp_waits.iter().map(Fence::raw).collect();
        let inherited_fences: Vec<Fence> = plan.inherited_timestamp_waits.0;
        (plan.reach, host_ids, inherited_fences, inherited_ids)
    }};
    let pub_arc = Publication::new(has_outputs);
    pub_arc.set_reach(reach);
    let completed = Fence::new(next_id(), 0);
    let scheduled = Fence::new(next_id(), 0);
    let entry = Entry {{
        ready_is_completed: has_outputs,
        scheduled,
        completed: completed.clone(),
        publication: Some(pub_arc.clone()),
        timestamp_waits: if has_outputs {{ Vec::new() }} else {{ inherited_fences }},
    }};
    lists[idx].push(seq, entry);
    (pub_arc, completed, host_ids, inherited_ids)
}}

fn main() {{
    // 1. has_outputs chain: R1(ts) -> R2(ts) -> R3(!ts):
    // R3 keeps only R2, probes only R2 (1 probe), and inherits only [R2.completed].
    {{
        let mut lists = [Outstanding::new(), Outstanding::new()];
        let (_p1, _f1, _, _) = submit(&mut lists, 1, Engine::Render, [None, None], false, true, true);
        let (_p2, f2, _, _) = submit(&mut lists, 2, Engine::Render, [Some(1), None], false, true, true);
        reset_counters();
        let (_p3, _f3, host, inh) = submit(&mut lists, 3, Engine::Render, [Some(2), None], false, true, false);
        assert!(host.is_empty());
        assert_eq!(inh, vec![f2.raw()], "R3 must inherit only R2.completed, not covered R1.completed");
        assert_eq!(PENDING_PROBES.load(Ordering::Relaxed), 1, "only R2 should be probed once");
        assert_eq!(FENCE_STATUS_CALLS.load(Ordering::Relaxed), 0, "never call locked fence_status");
    }}

    // 2. Deep !has_outputs chain (32 timestamp-free renders behind R1(ts)):
    // R34 probes only R33 (1 probe), inherits [R1.completed] via lockless completion_fence_status.
    {{
        let mut lists = [Outstanding::new(), Outstanding::new()];
        let (_p1, f1, _, _) = submit(&mut lists, 1, Engine::Render, [None, None], false, true, true);
        for seq in 2..=33 {{
            let (_, _, _, inh) = submit(
                &mut lists, seq, Engine::Render, [Some(seq - 1), None], false, true, false,
            );
            assert_eq!(inh, vec![f1.raw()]);
        }}
        reset_counters();
        let (_, _, host, inh) = submit(
            &mut lists, 34, Engine::Render, [Some(33), None], false, true, false,
        );
        assert!(host.is_empty());
        assert_eq!(inh, vec![f1.raw()]);
        assert_eq!(PENDING_PROBES.load(Ordering::Relaxed), 1, "deep chain must probe O(1) entries");
        assert_eq!(FENCE_STATUS_CALLS.load(Ordering::Relaxed), 0, "must not call locked fence_status");
        assert!(COMPLETION_STATUS_CALLS.load(Ordering::Relaxed) >= 1, "must use lockless completion_fence_status");
    }}

    // 3. Cross-engine cross_chain: C1(ts) -> R1..R16(!ts) -> C2(!query_access) covering [Some(16), Some(1)]:
    // C2's cross_chain breaks immediately after R16 and other_covered loop does ZERO pending_publication probes.
    {{
        let mut lists = [Outstanding::new(), Outstanding::new()];
        let (_pc1, fc1, _, _) = submit(&mut lists, 1, Engine::Compute, [None, None], false, false, true);
        for seq in 1..=16 {{
            let prior_r = (seq > 1).then_some(seq - 1);
            let (_, _, _, inh) = submit(
                &mut lists, seq, Engine::Render, [prior_r, Some(1)], false, true, false,
            );
            assert_eq!(inh, vec![fc1.raw()]);
        }}
        reset_counters();
        let (_, _, host, inh) = submit(
            &mut lists, 2, Engine::Compute, [Some(16), Some(1)], false, false, false,
        );
        assert!(host.is_empty());
        assert_eq!(inh, vec![fc1.raw()]);
        // C1 (same_covered: 1 probe) + R16 (other_covered cross_chain: 1 probe, then break)
        // + 0 probes in other_covered firmware loop.
        assert_eq!(PENDING_PROBES.load(Ordering::Relaxed), 2, "cross_chain must break on covered prefix and skip firmware-loop probes");
        assert_eq!(FENCE_STATUS_CALLS.load(Ordering::Relaxed), 0);
    }}

    // 4. same_wait (query_access=true) over a 16-deep compute chain behind C1(ts):
    // Q waits ONLY on [C1.completed], probes only C16 (1 probe), and leaves Q.reach == [0, 0].
    {{
        let mut lists = [Outstanding::new(), Outstanding::new()];
        let (_pc1, fc1, _, _) = submit(&mut lists, 1, Engine::Compute, [None, None], false, false, true);
        for seq in 2..=16 {{
            let (_, _, _, inh) = submit(
                &mut lists, seq, Engine::Compute, [None, Some(seq - 1)], false, false, false,
            );
            assert_eq!(inh, vec![fc1.raw()]);
        }}
        reset_counters();
        let (pq, _fq, host, inh) = submit(
            &mut lists, 17, Engine::Compute, [None, Some(16)], false, true, false,
        );
        assert_eq!(host, vec![fc1.raw()]);
        assert!(inh.is_empty());
        assert_eq!(pq.reach(0), 0);
        assert_eq!(pq.reach(1), 0);
        assert_eq!(PENDING_PROBES.load(Ordering::Relaxed), 1, "same_wait must prune covered timestamp-free entries");
        assert_eq!(FENCE_STATUS_CALLS.load(Ordering::Relaxed), 0);
    }}

    // 5. Cross-engine query_access=true over R1(ts) -> R2(!ts):
    // Q host-waits only on R1.completed, orders behind R2 in firmware, probes each entry at most once.
    {{
        let mut lists = [Outstanding::new(), Outstanding::new()];
        let (_pr1, fr1, _, _) = submit(&mut lists, 1, Engine::Render, [None, None], false, true, true);
        let (_pr2, _fr2, _, _) = submit(&mut lists, 2, Engine::Render, [Some(1), None], false, true, false);
        reset_counters();
        let plan = EnqueueOrdering::build(
            &lists[1],
            &lists[0],
            Order {{ sequence: 1, wait_through: [Some(2), None], tiling_wait_through: [None, None] }},
            Engine::Compute,
            false,
            true,
        ).unwrap();
        assert_eq!(plan.host_waits.len(), 1);
        assert_eq!(plan.host_waits[0].raw(), fr1.raw());
        assert!(plan.has_firmware_waits && plan.firmware_sched_wait.is_some());
        // R1 and R2 probed once each (not 2x or 3x!).
        assert_eq!(PENDING_PROBES.load(Ordering::Relaxed), 2, "other_covered query_access must probe each entry at most once");
        assert_eq!(FENCE_STATUS_CALLS.load(Ordering::Relaxed), 0);
    }}

    // 6. Edge case: host_waits == true (!cross_chain) and query_access == true (!same_chain, !cross_chain)
    // NEVER set reach over unlinked engines, so later commands never drop older writers!
    {{
        let mut lists = [Outstanding::new(), Outstanding::new()];
        let (_pr1, fr1, _, _) = submit(&mut lists, 1, Engine::Render, [None, None], false, true, true);
        let (pc_host, fc_host, host, _) = submit(
            &mut lists, 1, Engine::Compute, [Some(1), None], true, false, true,
        );
        assert_eq!(host, vec![fr1.raw()]);
        assert_eq!(pc_host.reach(0), 0, "host_waits=true must not claim Render reach");
        let (pc_q, fc_q, host_q, _) = submit(
            &mut lists, 2, Engine::Compute, [Some(1), Some(1)], false, true, true,
        );
        assert_eq!(pc_q.reach(0), 0, "query_access=true must not claim Render reach");
        assert_eq!(pc_q.reach(1), 0, "query_access=true must not claim Compute reach");
        assert!(host_q.contains(&fr1.raw()));
        assert!(host_q.contains(&fc_host.raw()));
        let (_, _, _, inh) = submit(
            &mut lists, 2, Engine::Render, [Some(1), Some(2)], false, true, false,
        );
        assert!(inh.contains(&fr1.raw()), "R1 must NOT be dropped behind host_waits/query_access computes");
        assert!(inh.contains(&fc_host.raw()));
        assert!(inh.contains(&fc_q.raw()));
    }}

    // 7. Settled-then-failed entry covered by a newer publication's reach:
    // R1(!ts) settled clean before R2(!ts) enqueued (R2.reach[0] = 1, did not link R1),
    // then R1 fails in hardware (status < 0, pending == false). R3 covering [Some(2), None]
    // MUST still capture R1.completed in host_waits!
    {{
        let mut lists = [Outstanding::new(), Outstanding::new()];
        let (pr1, fr1, _, _) = submit(&mut lists, 1, Engine::Render, [None, None], false, true, false);
        pr1.set_pending(false);
        let (_pr2, _fr2, _, _) = submit(&mut lists, 2, Engine::Render, [Some(1), None], false, true, false);
        fr1.set_status(-5); // -EIO after settlement
        let plan = EnqueueOrdering::build(
            &lists[0],
            &lists[1],
            Order {{ sequence: 3, wait_through: [Some(2), None], tiling_wait_through: [None, None] }},
            Engine::Render,
            false,
            true,
        ).unwrap();
        assert_eq!(plan.host_waits.len(), 1, "settled-then-failed R1 must be captured in host_waits");
        assert_eq!(plan.host_waits[0].raw(), fr1.raw());
    }}

    // 8. Signalled (> 0) timestamp waits are dropped while pending (0) and failed (< 0) are kept.
    {{
        let mut lists = [Outstanding::new(), Outstanding::new()];
        let (_pr1, fr1, _, _) = submit(&mut lists, 1, Engine::Render, [None, None], false, true, true);
        let (_pr2, fr2, _, _) = submit(&mut lists, 2, Engine::Render, [None, None], false, true, true);
        let (_pr3, fr3, _, _) = submit(&mut lists, 3, Engine::Render, [None, None], false, true, true);
        let (_pr4, _fr4, _, inh4) = submit(&mut lists, 4, Engine::Render, [Some(3), None], false, true, false);
        assert_eq!(inh4.len(), 3);
        fr1.set_status(1);  // cleanly signalled -> dropped
        fr2.set_status(-5); // failed -> kept
        // fr3 stays 0 (pending) -> kept
        reset_counters();
        let (_, _, _, inh5) = submit(&mut lists, 5, Engine::Render, [Some(4), None], false, true, false);
        assert_eq!(inh5.len(), 2);
        assert!(!inh5.contains(&fr1.raw()));
        assert!(inh5.contains(&fr2.raw()));
        assert!(inh5.contains(&fr3.raw()));
        assert_eq!(FENCE_STATUS_CALLS.load(Ordering::Relaxed), 0);
        assert_eq!(COMPLETION_STATUS_CALLS.load(Ordering::Relaxed), 3);
    }}

    println!("PASS g17-timestamp-wait-pruning");
}}
'''


MUTATIONS = (
    'locked-fence-status',
    'unpruned-same-chain',
    'unpruned-cross-chain',
    'double-probe',
    'skip-settled-failure',
)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n', 1)[0])
    ap.add_argument('--mutation', choices=MUTATIONS)
    args = ap.parse_args()
    code = build_harness(args.mutation)
    with tempfile.TemporaryDirectory(prefix='g17-ts-prune-') as tmp:
        src = Path(tmp) / 'ts_prune.rs'
        exe = Path(tmp) / 'ts_prune'
        src.write_text(code)
        subprocess.run(
            [os.environ.get('RUSTC', 'rustc'), '--edition=2021', str(src), '-o', str(exe)],
            check=True,
        )
        res = subprocess.run([str(exe)])
        if res.returncode:
            raise SystemExit(res.returncode)


if __name__ == '__main__':
    main()
