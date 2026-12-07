#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Host test for lazy G17 Publication attachment and single-atomic phase state.

Verifies `drivers/gpu/drm/asahi/g17/completion/publication.rs`:
1. `Prepared::activate()` defers predecessor attachment on the successor with
   `Link::target = None` so unfinished teardown never forms an `Arc` cycle and
   in-order completions skip predecessor mutex locks via a single `AtomicU8`
   phase load (`PHASE_SETTLED_CLEAN`).
2. `Publication::claim_locked()` atomically transitions `phase` to
   `PHASE_FAILING_*` and clears `upstream_released` before `publish(Err)`
   signals the error fence off-lock, so late attachments wait on
   `state.successors`, queries see `is_pending() == true`, and probes wait until
   `publish(Err)` transitions to `PHASE_FAILED_*`.
3. `Publication::add_successor()` + `Publication::subscribe()` iteratively
   subscribe an arbitrarily deep deferred chain without recursion or allocation
   when a waiter queues on an unfinished timestamp-free publication.
4. `Publication::pending_within()` bounds probe depth, consumes published
   failures without looping, and releases already-attached successors on clean
   settlement.
"""
import argparse
import os
import subprocess
import sys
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
    pub_src = (G17 / 'completion/publication.rs').read_text()

    activate_fn = item(pub_src, 'pub(crate) fn activate(self)')
    new_prep_fn = item(pub_src, "pub(crate) fn new<'a>(")
    finish_fn = item(pub_src, 'pub(crate) fn finish(self: &Arc<Self>,')
    claim_fn = item(pub_src, 'fn claim_locked(&self, state: &mut State)')
    publish_fn = item(pub_src, 'fn publish(&self, result: Result<[u64; 4]>) -> Links')
    is_pending_fn = item(pub_src, 'fn pending_within(&self, depth: usize) -> bool')
    add_succ_fn = item(pub_src, 'fn add_successor(&self, link: NonNull<Link>) -> bool')
    subscribe_fn = item(pub_src, 'fn subscribe(mut stack: Option<Arc<Publication>>)')
    link_fn = item(pub_src, 'fn link_deferred(')

    if mutation == 'eager-activate':
        activate_fn = activate_fn.replace(
            'state.deferred_links = links;',
            'predecessor.add_successor(links);',
            1,
        )
    elif mutation == 'cycle-target-some':
        new_prep_fn = new_prep_fn.replace(
            'target: None,',
            'target: Some(target.clone()),',
            1,
        )
    elif mutation == 'skip-error-phase':
        publish_fn = publish_fn.replace(
            'PHASE_FAILED_AFTER_SETTLE',
            'PHASE_SETTLED_CLEAN',
            1,
        )
    elif mutation == 'defer-error-revoke':
        claim_fn = claim_fn.replace('state.upstream_released = false;', '', 1)
        claim_fn = claim_fn.replace('PHASE_FAILING_AFTER_SETTLE', 'PHASE_SETTLED_CLEAN', 1)
    elif mutation == 'retry-failed-pred':
        is_pending_fn = is_pending_fn.replace(
            'Some((index, PHASE_FAILED_PENDING | PHASE_FAILED_AFTER_SETTLE)) => {',
            'Some((index, u8::MAX)) => {',
            1,
        )
    elif mutation == 'keep-attached-successors':
        is_pending_fn = is_pending_fn.replace(
            'Probe::Settled(old, state.successors.take())',
            'Probe::Settled(old, None)',
            1,
        )
    elif mutation == 'no-subscribe':
        add_succ_fn = add_succ_fn.replace('&& state.deferred_links.is_some();', '&& false;', 1)
    elif mutation == 'skip-fast-check':
        link_fn = link_fn.replace(
            'Some(predecessor) if !predecessor.is_settled_clean() =>',
            'Some(predecessor) if true =>',
            1,
        )

    src_checks = {
        'single_atomic_phase': 'phase: AtomicU8,' in pub_src
            and 'pending: AtomicBool' not in pub_src
            and 'settled_clean: AtomicBool' not in pub_src,
        'lazy_activate': 'state.deferred_links = links;' in activate_fn
            and 'predecessor.add_successor' not in activate_fn,
        'no_cycle_prep': 'target: None,' in new_prep_fn,
        'fast_settled_check': 'Some(predecessor) if !predecessor.is_settled_clean() =>' in link_fn,
        'error_phase_on_publish': 'PHASE_FAILED_AFTER_SETTLE' in publish_fn
            and 'PHASE_FAILED_PENDING' in publish_fn,
        'revoke_clean_on_claim_err': 'state.upstream_released = false;' in claim_fn
            and 'PHASE_FAILING_AFTER_SETTLE' in claim_fn
            and 'PHASE_FAILING_PENDING' in claim_fn,
        'finish_takes_deferred': 'core::mem::take(&mut state.deferred_links)' in finish_fn,
        'is_pending_settles': 'state.upstream_released = true;' in is_pending_fn
            and 'self.phase.store(PHASE_SETTLED_CLEAN, Ordering::Release);' in is_pending_fn,
        'bounded_probe': 'pred.pending_within(depth - 1)' in is_pending_fn,
        'consume_failed': 'Some((index, PHASE_FAILED_PENDING | PHASE_FAILED_AFTER_SETTLE)) => {' in is_pending_fn
            and 'Probe::Consumed(state.unlink_deferred(index))' in is_pending_fn
            and 'let first_unclean =' in is_pending_fn,
        'subscribe_deferred': '&& state.deferred_links.is_some();' in add_succ_fn
            and 'state.subscribe_queued |= subscribe;' in add_succ_fn
            and '*stack = Some(predecessor);' in link_fn
            and 'node.link_deferred(deferred, &mut stack);' in subscribe_fn
            and 'depth' not in subscribe_fn and 'depth' not in link_fn,
        'release_attached': 'Probe::Settled(old, state.successors.take())' in is_pending_fn
            and 'Self::drain(Self::released_ok(successors));' in is_pending_fn,
    }

    eager_activate = mutation == 'eager-activate'
    cycle_target_some = mutation == 'cycle-target-some'
    skip_err_phase = mutation == 'skip-error-phase'
    defer_err_revoke = mutation == 'defer-error-revoke'
    skip_fast = mutation == 'skip-fast-check'
    retry_failed = mutation == 'retry-failed-pred'
    no_subscribe = mutation == 'no-subscribe'
    bounded_subscribe = mutation == 'bounded-subscribe'
    keep_attached = mutation == 'keep-attached-successors'

    return f'''
use std::sync::{{Arc, Mutex, Weak, atomic::{{AtomicI32, AtomicU8, AtomicUsize, Ordering}}}};

const PRODUCER_FAILED: i32 = -5;
const EIO: i32 = -5;
const PENDING_PROBE_DEPTH: usize = 4;

const PHASE_PENDING: u8 = 0;
const PHASE_SETTLED_CLEAN: u8 = 1;
const PHASE_FAILING_PENDING: u8 = 2;
const PHASE_FAILED_PENDING: u8 = 3;
const PHASE_FAILING_AFTER_SETTLE: u8 = 4;
const PHASE_FAILED_AFTER_SETTLE: u8 = 5;

type Links = Option<Box<Link>>;

enum Probe {{
    Consumed((Arc<Publication>, Box<Link>)),
    Settled(Vec<(Arc<Publication>, Box<Link>)>, Links),
    Next(Arc<Publication>),
}}

struct Link {{
    target: Option<Arc<Publication>>,
    result: Result<(), i32>,
    next: Links,
    resume: Links,
}}

struct State {{
    deferred_links: Vec<(Arc<Publication>, Box<Link>)>,
    remaining: usize,
    result: Option<Result<(), i32>>,
    predecessor_error: Option<i32>,
    claimed: bool,
    published: Option<Result<(), i32>>,
    upstream_released: bool,
    successors: Links,
    subscribe_queued: bool,
}}

impl State {{
    fn claim(&mut self) -> Option<Result<(), i32>> {{
        if self.remaining != 0 || self.claimed {{
            return None;
        }}
        let result = self.result.take()?;
        self.claimed = true;
        Some(match (result, self.predecessor_error) {{
            (Ok(()), Some(err)) => Err(err),
            (res, _) => res,
        }})
    }}
}}

struct Publication {{
    has_outputs: bool,
    phase: AtomicU8,
    fence_status: AtomicI32,
    add_succ_calls: AtomicUsize,
    state: Mutex<State>,
}}

impl Publication {{
    fn new(has_outputs: bool) -> Arc<Self> {{
        Arc::new(Self {{
            has_outputs,
            phase: AtomicU8::new(PHASE_PENDING),
            fence_status: AtomicI32::new(0),
            add_succ_calls: AtomicUsize::new(0),
            state: Mutex::new(State {{
                deferred_links: Vec::new(),
                remaining: 1,
                result: None,
                predecessor_error: None,
                claimed: false,
                published: None,
                upstream_released: false,
                successors: None,
                subscribe_queued: false,
            }}),
        }})
    }}

    fn is_settled_clean(&self) -> bool {{
        self.phase.load(Ordering::Acquire) == PHASE_SETTLED_CLEAN
    }}

    fn failed_after_release(&self) -> bool {{
        matches!(
            self.phase.load(Ordering::Acquire),
            PHASE_FAILED_PENDING | PHASE_FAILED_AFTER_SETTLE
        )
    }}

    fn is_pending(&self) -> bool {{
        self.pending_within(PENDING_PROBE_DEPTH)
    }}

    fn pending_within(&self, depth: usize) -> bool {{
        match self.phase.load(Ordering::Acquire) {{
            PHASE_SETTLED_CLEAN | PHASE_FAILED_AFTER_SETTLE => return false,
            PHASE_FAILING_PENDING | PHASE_FAILED_PENDING | PHASE_FAILING_AFTER_SETTLE => {{
                return true;
            }}
            _ => {{}}
        }}
        if self.has_outputs {{
            return true;
        }}
        loop {{
            let step = {{
                let mut state = self.state.lock().unwrap();
                match self.phase.load(Ordering::Acquire) {{
                    PHASE_SETTLED_CLEAN | PHASE_FAILED_AFTER_SETTLE => return false,
                    PHASE_FAILING_PENDING | PHASE_FAILED_PENDING | PHASE_FAILING_AFTER_SETTLE => {{
                        return true;
                    }}
                    _ => {{}}
                }}
                if state.published.is_some() || state.claimed || state.deferred_links.is_empty() {{
                    return true;
                }}
                let first_unclean = state
                    .deferred_links
                    .iter()
                    .enumerate()
                    .find_map(|(index, (p, _))| {{
                        let phase = p.phase.load(Ordering::Acquire);
                        (phase != PHASE_SETTLED_CLEAN).then_some((index, phase))
                    }});
                match first_unclean {{
                    Some((index, PHASE_FAILED_PENDING | PHASE_FAILED_AFTER_SETTLE))
                        if !{str(retry_failed).lower()} =>
                    {{
                        if state.predecessor_error.is_none() {{
                            state.predecessor_error = Some(PRODUCER_FAILED);
                        }}
                        Probe::Consumed(state.deferred_links.swap_remove(index))
                    }}
                    Some((index, _)) => {{
                        let p = &state.deferred_links[index].0;
                        if !p.has_outputs {{
                            Probe::Next(p.clone())
                        }} else {{
                            return true;
                        }}
                    }}
                    None if state.predecessor_error.is_none() => {{
                        let old = std::mem::take(&mut state.deferred_links);
                        state.upstream_released = true;
                        self.phase.store(PHASE_SETTLED_CLEAN, Ordering::Release);
                        let succ = if {str(keep_attached).lower()} {{
                            None
                        }} else {{
                            state.successors.take()
                        }};
                        Probe::Settled(old, succ)
                    }}
                    None => return true,
                }}
            }};
            match step {{
                Probe::Consumed(link) => drop(link),
                Probe::Settled(old, successors) => {{
                    drop(old);
                    Self::drain(Self::released_ok(successors));
                    return false;
                }}
                Probe::Next(p) => {{
                    if depth == 0 || p.pending_within(depth - 1) {{
                        return true;
                    }}
                }}
            }}
        }}
    }}

    fn released_ok(mut links: Links) -> Links {{
        let mut next = links.as_mut();
        while let Some(link) = next {{
            link.result = Ok(());
            next = link.next.as_mut();
        }}
        links
    }}

    fn claim_locked(&self, state: &mut State) -> Option<Result<(), i32>> {{
        let ready = state.claim()?;
        if ready.is_err() && !{str(defer_err_revoke).lower()} && !{str(skip_err_phase).lower()} {{
            let was_clean_upstream = self.phase.load(Ordering::Relaxed) == PHASE_SETTLED_CLEAN
                || (!self.has_outputs && state.predecessor_error.is_none());
            state.upstream_released = false;
            self.phase.store(
                if was_clean_upstream {{
                    PHASE_FAILING_AFTER_SETTLE
                }} else {{
                    PHASE_FAILING_PENDING
                }},
                Ordering::Release,
            );
        }}
        Some(ready)
    }}

    fn finish(self: &Arc<Self>, result: Result<(), i32>) {{
        let (ready, to_attach) = {{
            let mut state = self.state.lock().unwrap();
            if state.claimed || state.result.is_some() {{
                return;
            }}
            state.result = Some(result);
            let deferred = std::mem::take(&mut state.deferred_links);
            if deferred.is_empty() {{
                (self.claim_locked(&mut state), deferred)
            }} else {{
                state.remaining += 1 + deferred.len();
                (None, deferred)
            }}
        }};
        if let Some(res) = ready {{
            Self::drain(self.publish(res));
            return;
        }}
        if !to_attach.is_empty() {{
            self.attach_deferred(to_attach);
        }}
    }}

    fn attach_deferred(self: &Arc<Self>, deferred: Vec<(Arc<Publication>, Box<Link>)>) {{
        let mut stack = Vec::new();
        self.link_deferred(deferred, &mut stack, 0);
        Self::subscribe(stack);
    }}

    fn link_deferred(
        self: &Arc<Self>,
        deferred: Vec<(Arc<Publication>, Box<Link>)>,
        stack: &mut Vec<(Arc<Publication>, usize)>,
        level: usize,
    ) {{
        let mut fast_ok = 0usize;
        for (pred, mut link) in deferred {{
            if !{str(skip_fast).lower()} && pred.is_settled_clean() {{
                fast_ok += 1;
                drop(link);
            }} else {{
                link.target = Some(self.clone());
                if pred.add_successor(link)
                    && !({str(bounded_subscribe).lower()} && level >= PENDING_PROBE_DEPTH)
                {{
                    stack.push((pred, level + 1));
                }}
            }}
        }}
        Self::drain(self.predecessors_done_ok(1 + fast_ok));
    }}

    fn subscribe(mut stack: Vec<(Arc<Publication>, usize)>) {{
        while let Some((node, level)) = stack.pop() {{
            let deferred = {{
                let mut state = node.state.lock().unwrap();
                if state.result.is_some()
                    || state.claimed
                    || state.published.is_some()
                    || state.upstream_released
                    || state.deferred_links.is_empty()
                {{
                    continue;
                }}
                let deferred = std::mem::take(&mut state.deferred_links);
                state.remaining += 1 + deferred.len();
                deferred
            }};
            node.link_deferred(deferred, &mut stack, level);
        }}
    }}

    fn publish(&self, result: Result<(), i32>) -> Links {{
        self.fence_status.store(
            match result {{
                Ok(()) => 1,
                Err(e) => e,
            }},
            Ordering::Release,
        );
        let mut links = {{
            let mut state = self.state.lock().unwrap();
            state.published = Some(result);
            let next_phase = if result.is_ok() {{
                PHASE_SETTLED_CLEAN
            }} else if {str(skip_err_phase).lower()} {{
                PHASE_SETTLED_CLEAN
            }} else if self.phase.load(Ordering::Relaxed) == PHASE_FAILING_AFTER_SETTLE {{
                PHASE_FAILED_AFTER_SETTLE
            }} else {{
                PHASE_FAILED_PENDING
            }};
            self.phase.store(next_phase, Ordering::Release);
            state.successors.take()
        }};
        let mut next = links.as_mut();
        while let Some(link) = next {{
            link.result = result;
            next = link.next.as_mut();
        }}
        links
    }}

    fn predecessors_done_ok(&self, count: usize) -> Links {{
        let (ready, settled) = {{
            let mut state = self.state.lock().unwrap();
            state.remaining -= count;
            if let Some(ready) = self.claim_locked(&mut state) {{
                (Some(ready), None)
            }} else if state.remaining == 0
                && !self.has_outputs
                && state.predecessor_error.is_none()
                && !state.upstream_released
                && !state.claimed
            {{
                state.upstream_released = true;
                self.phase.store(PHASE_SETTLED_CLEAN, Ordering::Release);
                (None, state.successors.take())
            }} else {{
                (None, None)
            }}
        }};
        if let Some(res) = ready {{
            return self.publish(res);
        }}
        Self::released_ok(settled)
    }}

    fn predecessor_done(&self, result: Result<(), i32>) -> Links {{
        if result.is_ok() {{
            return self.predecessors_done_ok(1);
        }}
        let ready = {{
            let mut state = self.state.lock().unwrap();
            if state.predecessor_error.is_none() {{
                state.predecessor_error = Some(PRODUCER_FAILED);
            }}
            state.remaining -= 1;
            self.claim_locked(&mut state)
        }};
        if let Some(res) = ready {{
            return self.publish(res);
        }}
        None
    }}

    fn add_successor(&self, mut link: Box<Link>) -> bool {{
        self.add_succ_calls.fetch_add(1, Ordering::Relaxed);
        let mut state = self.state.lock().unwrap();
        let immediate = if let Some(res) = state.published {{
            Some(res)
        }} else if state.upstream_released {{
            Some(Ok(()))
        }} else {{
            None
        }};
        if let Some(res) = immediate {{
            drop(state);
            if let Some(target) = link.target.take() {{
                Self::drain(target.predecessor_done(res));
            }}
            return false;
        }}
        link.next = state.successors.take();
        state.successors = Some(link);
        let subscribe = !{str(no_subscribe).lower()}
            && !self.has_outputs
            && !state.subscribe_queued
            && !state.claimed
            && state.result.is_none()
            && !state.deferred_links.is_empty();
        state.subscribe_queued |= subscribe;
        subscribe
    }}

    fn drain(mut pending: Links) {{
        let mut frames: Links = None;
        loop {{
            if let Some(mut link) = pending.take() {{
                pending = link.next.take();
                let children = link
                    .target
                    .take()
                    .map_or(None, |t| t.predecessor_done(link.result));
                if children.is_some() {{
                    link.resume = pending.take();
                    link.next = frames.take();
                    frames = Some(link);
                    pending = children;
                }}
            }} else if let Some(mut frame) = frames.take() {{
                frames = frame.next.take();
                pending = frame.resume.take();
            }} else {{
                break;
            }}
        }}
    }}
}}

fn activate(target: &Arc<Publication>, preds: &[Arc<Publication>]) {{
    let mut links = Vec::with_capacity(preds.len());
    for p in preds {{
        links.push((
            p.clone(),
            Box::new(Link {{
                target: if {str(cycle_target_some).lower()} {{
                    Some(target.clone())
                }} else {{
                    None
                }},
                result: Ok(()),
                next: None,
                resume: None,
            }}),
        ));
    }}
    if {str(eager_activate).lower()} {{
        {{
            let mut st = target.state.lock().unwrap();
            st.remaining += links.len();
        }}
        for (p, mut l) in links {{
            l.target = Some(target.clone());
            p.add_successor(l);
        }}
        Publication::drain(target.predecessor_done(Ok(())));
        return;
    }}
    let attach_now = {{
        let mut st = target.state.lock().unwrap();
        st.remaining -= 1;
        if st.result.is_some() {{
            if links.is_empty() {{
                let ready = target.claim_locked(&mut st);
                drop(st);
                if let Some(res) = ready {{
                    Publication::drain(target.publish(res));
                }}
                return;
            }}
            st.remaining += 1 + links.len();
            Some(links)
        }} else {{
            if links.is_empty() && !target.has_outputs {{
                st.upstream_released = true;
                target.phase.store(PHASE_SETTLED_CLEAN, Ordering::Release);
            }} else {{
                st.deferred_links = links;
            }}
            None
        }}
    }};
    if let Some(links) = attach_now {{
        target.attach_deferred(links);
    }}
}}

fn main() {{
    // Static contract checks on actual kernel sources.
    assert!({str(src_checks['single_atomic_phase']).lower()}, "Publication must use a single AtomicU8 phase");
    assert!({str(src_checks['lazy_activate']).lower()}, "Prepared::activate must defer links instead of eager add_successor");
    assert!({str(src_checks['no_cycle_prep']).lower()}, "Prepared::new must set link.target = None");
    assert!({str(src_checks['fast_settled_check']).lower()}, "link_deferred must fast-path PHASE_SETTLED_CLEAN predecessors");
    assert!({str(src_checks['error_phase_on_publish']).lower()}, "publish(Err) must record PHASE_FAILED_*");
    assert!({str(src_checks['revoke_clean_on_claim_err']).lower()}, "claim_locked(Err) must atomically revoke upstream_released and clean phase");
    assert!({str(src_checks['finish_takes_deferred']).lower()}, "finish() must take deferred_links before attaching");
    assert!({str(src_checks['is_pending_settles']).lower()}, "is_pending() must settle clean deferred chains");
    assert!({str(src_checks['bounded_probe']).lower()}, "is_pending() must bound its predecessor probe");
    assert!({str(src_checks['consume_failed']).lower()}, "is_pending() must consume a published failure");
    assert!({str(src_checks['subscribe_deferred']).lower()}, "a queued waiter must subscribe a deferred publication to its predecessors");
    assert!({str(src_checks['release_attached']).lower()}, "early settlement must release attached successors");

    // 1. In-order writer finish drains 0 links and successors skip add_successor completely.
    let writer = Publication::new(true);
    activate(&writer, &[]);
    let mut chain = Vec::new();
    let mut prev = writer.clone();
    for _ in 0..32 {{
        let node = Publication::new(false);
        activate(&node, &[prev.clone()]);
        prev = node.clone();
        chain.push(node);
    }}
    assert_eq!(writer.add_succ_calls.load(Ordering::Relaxed), 0, "lazy activate must not lock predecessor");
    writer.finish(Ok(()));
    assert_eq!(writer.fence_status.load(Ordering::Acquire), 1);
    for node in &chain {{
        node.finish(Ok(()));
        assert_eq!(node.fence_status.load(Ordering::Acquire), 1);
    }}
    assert_eq!(writer.add_succ_calls.load(Ordering::Relaxed), 0, "in-order finish must skip predecessor lock");

    // 2. Out-of-order consumer finishing before producer fails when producer fails.
    let p2 = Publication::new(true);
    activate(&p2, &[]);
    let c2 = Publication::new(false);
    activate(&c2, &[p2.clone()]);
    c2.finish(Ok(()));
    assert_eq!(c2.fence_status.load(Ordering::Acquire), 0);
    p2.finish(Err(EIO));
    assert_eq!(c2.fence_status.load(Ordering::Acquire), PRODUCER_FAILED);

    // 3. Settled consumer failing later delivers error to late successor and keeps is_pending() false.
    let w3 = Publication::new(true);
    activate(&w3, &[]);
    let cons3 = Publication::new(false);
    activate(&cons3, &[w3.clone()]);
    w3.finish(Ok(()));
    assert!(!cons3.is_pending());
    cons3.finish(Err(EIO));
    assert!(!cons3.is_pending());
    let late3 = Publication::new(false);
    activate(&late3, &[cons3.clone()]);
    late3.finish(Ok(()));
    assert_eq!(late3.fence_status.load(Ordering::Acquire), PRODUCER_FAILED);

    // 4. Activated-then-dropped publication without finish() has zero Arc self-cycle.
    let w4 = Publication::new(true);
    activate(&w4, &[]);
    let weak_c4: Weak<Publication>;
    {{
        let c4 = Publication::new(false);
        activate(&c4, &[w4.clone()]);
        weak_c4 = Arc::downgrade(&c4);
    }}
    assert!(weak_c4.upgrade().is_none(), "unfinished deferred publication leaked via Arc self-cycle");

    // 5. B released its successors early (writer A clean) and then failed. P, still deferred on B,
    // must end its probe (not retry B forever) and publish B's failure.
    {{
        let a = Publication::new(true);
        activate(&a, &[]);
        let b = Publication::new(false);
        activate(&b, &[a.clone()]);
        let p = Publication::new(false);
        activate(&p, &[b.clone()]);
        a.finish(Ok(()));
        assert!(!b.is_pending());
        b.finish(Err(EIO));
        assert!(b.failed_after_release());
        let probe = p.clone();
        let (tx, rx) = std::sync::mpsc::channel();
        std::thread::spawn(move || {{ let _ = tx.send(probe.is_pending()); }});
        let pending = rx
            .recv_timeout(std::time::Duration::from_secs(5))
            .expect("probe of a predecessor that failed after releasing never ended");
        assert!(pending);
        p.finish(Ok(()));
        assert_eq!(p.fence_status.load(Ordering::Acquire), PRODUCER_FAILED);
    }}

    // 6. Chains of 4, 5 and 6 deferred intermediaries between writer W and waiter S: W's
    // completion alone must signal S (no probe, no intermediary completion), and an
    // intermediary failing afterwards must not change S's result.
    for depth in [PENDING_PROBE_DEPTH, PENDING_PROBE_DEPTH + 1, PENDING_PROBE_DEPTH + 2] {{
        let w = Publication::new(true);
        activate(&w, &[]);
        let mut nodes = vec![w.clone()];
        for _ in 0..depth {{
            let n = Publication::new(false);
            activate(&n, &[nodes.last().unwrap().clone()]);
            nodes.push(n);
        }}
        let s = Publication::new(true);
        activate(&s, &[nodes.last().unwrap().clone()]);
        s.finish(Ok(()));
        assert_eq!(s.fence_status.load(Ordering::Acquire), 0);
        w.finish(Ok(()));
        assert_eq!(s.fence_status.load(Ordering::Acquire), 1,
            "writer completion alone must signal waiter through {{}} deferred intermediaries", depth);
        nodes[1].finish(Err(EIO));
        for n in &nodes[2..] {{
            n.finish(Ok(()));
        }}
        assert_eq!(s.fence_status.load(Ordering::Acquire), 1);
    }}

    // 7. A successor queued on B before B subscribes is released when a probe settles B.
    {{
        let a = Publication::new(true);
        activate(&a, &[]);
        let b = Publication::new(false);
        activate(&b, &[a.clone()]);
        let s = Publication::new(true);
        activate(&s, &[]);
        let link = Box::new(Link {{ target: Some(s.clone()), result: Ok(()), next: None, resume: None }});
        {{
            let mut st = s.state.lock().unwrap();
            st.remaining += 1;
            st.result = Some(Ok(()));
        }}
        let _ = b.add_successor(link);
        a.finish(Ok(()));
        assert_eq!(s.fence_status.load(Ordering::Acquire), 0);
        assert!(!b.is_pending());
        assert_eq!(s.fence_status.load(Ordering::Acquire), 1);
    }}

    // 8. Late attachment and probes in the window after claiming Err(EIO) and before publish()
    // signals the error fence must see PHASE_FAILING_AFTER_SETTLE (is_pending == true,
    // is_settled_clean == false, failed_after_release == false) and wait until publish(Err).
    {{
        let a = Publication::new(true);
        activate(&a, &[]);
        let b = Publication::new(false);
        activate(&b, &[a.clone()]);
        let early = Publication::new(false);
        activate(&early, &[b.clone()]);
        let late = Publication::new(false);
        activate(&late, &[b.clone()]);
        a.finish(Ok(()));
        assert!(!b.is_pending());
        assert!(!early.is_pending());

        let claimed = {{
            let mut st = b.state.lock().unwrap();
            st.result = Some(Err(EIO));
            b.claim_locked(&mut st).unwrap()
        }};
        assert_eq!(b.phase.load(Ordering::Acquire), PHASE_FAILING_AFTER_SETTLE);
        assert!(b.is_pending());
        assert!(!b.is_settled_clean());
        assert!(!b.failed_after_release());
        assert!(late.is_pending());
        late.finish(Ok(()));
        assert_eq!(late.fence_status.load(Ordering::Acquire), 0);
        early.finish(Ok(()));
        assert_eq!(early.fence_status.load(Ordering::Acquire), 1);

        Publication::drain(b.publish(claimed));
        assert_eq!(b.phase.load(Ordering::Acquire), PHASE_FAILED_AFTER_SETTLE);
        assert!(!b.is_pending());
        assert!(b.failed_after_release());
        assert_eq!(b.fence_status.load(Ordering::Acquire), EIO);
        assert_eq!(late.fence_status.load(Ordering::Acquire), PRODUCER_FAILED);
    }}

    // 9. Timestamp-free B failing after A succeeded (without any intervening probe) clears
    // is_pending() to PHASE_FAILED_AFTER_SETTLE just like eager settlement.
    {{
        let a = Publication::new(true);
        activate(&a, &[]);
        let b = Publication::new(false);
        activate(&b, &[a.clone()]);
        a.finish(Ok(()));
        b.finish(Err(EIO));
        assert_eq!(b.phase.load(Ordering::Acquire), PHASE_FAILED_AFTER_SETTLE);
        assert!(!b.is_pending());
        assert!(b.failed_after_release());
    }}

    println!("PASS g17-publication-lazy-tests");
    std::process::exit(0);
}}
'''


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--mutation', choices=[
        'eager-activate',
        'cycle-target-some',
        'skip-error-phase',
        'defer-error-revoke',
        'skip-fast-check',
        'retry-failed-pred',
        'keep-attached-successors',
        'no-subscribe',
        'bounded-subscribe',
    ])
    args = parser.parse_args()
    src = build_harness(args.mutation)
    rustc = os.environ.get('HOSTRUSTC', 'rustc')
    with tempfile.TemporaryDirectory(prefix='g17-pub-lazy-') as td:
        rs = Path(td) / 'test.rs'
        exe = Path(td) / 'test'
        rs.write_text(src)
        subprocess.run([rustc, '-O', '-o', str(exe), str(rs)], check=True)
        res = subprocess.run([str(exe)])
        sys.exit(res.returncode)


if __name__ == '__main__':
    main()
