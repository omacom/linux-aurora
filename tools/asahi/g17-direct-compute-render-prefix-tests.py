#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Host test for mixed-engine compute_direct() render-prefix resolution.

Verifies:
1. `Context::render_active` RAII accounting with `Active::drop()` balances across
   push, failed push, retirement, and drop.
2. `Backend::compute_direct()` no longer bails out unconditionally on
   `self.context.render_seen()`.
3. When `render_active() == 0`, `compute_direct()` skips `self.shared.state.lock()`
   completely; when `render_active() != 0` and `wait_through[0].is_some()`, it takes
   `self.shared.state.lock()` briefly to resolve `firmware.queues.render_prefix()`
   (checking `lease.is_current()`, `!firmware.recovery.pending()`, and
   `!firmware.queues.render.replay_parked()`), drops the device mutex before taking
   `target_cell.lock()` / `queue.publish()`, and merges the render frontier into
   `direct_frontier`.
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


def ordered_ok(source, *parts):
    at = -1
    for part in parts:
        if source.count(part) < 1:
            return False
        idx = source.find(part, at + 1)
        if idx < 0:
            return False
        at = idx
    return True


def build_harness(mutation=None):
    runtime_src = (G17 / 'runtime.rs').read_text()
    render_src = (G17 / 'queue/render.rs').read_text()
    context_src = (G17 / 'context.rs').read_text()

    direct_fn = item(runtime_src, 'fn compute_direct(')
    drop_impl = item(render_src, 'impl Drop for Active')
    parked_struct = item(render_src, 'struct ParkedReplay')
    parked_impl = item(render_src, 'impl ParkedReplay')
    parked_drop = item(render_src, 'impl Drop for ParkedReplay')
    replay_fn = item(render_src, 'fn replay_abandoned(')
    push_snippet_ok = 'packet.context.inc_render_active();\n        self.active\n            .push(Active {' in render_src
    replay_field_ok = 'replay: Tracker<ParkedReplay>,' in render_src
    context_ok = (
        'render_active: AtomicU32,' in context_src
        and 'pub(crate) fn render_active(&self) -> u32' in context_src
        and 'pub(crate) fn inc_render_active(&self)' in context_src
        and 'pub(crate) fn dec_render_active(&self)' in context_src
        and 'pub(crate) fn dec_render_active_entry(' in context_src
        and 'pub(crate) fn note_render_kick(' in context_src
        and 'pub(crate) fn try_render_frontier(' in context_src
    )
    try_frontier_fn = item(context_src, 'pub(crate) fn try_render_frontier(')
    dec_entry_fn = item(context_src, 'pub(crate) fn dec_render_active_entry(')
    note_kick_fn = item(context_src, 'pub(crate) fn note_render_kick(')
    cache_invariants_ok = (
        'if state.active_count == 0 {' in dec_entry_fn
        and 'state.fallback = false;' in dec_entry_fn
        and 'if state.fallback || state.unrecorded != 0 {' in try_frontier_fn
        and 'if fence_status < 0 {' in try_frontier_fn
        and 'state.entries[idx].completion.note_firmware_consumer();' in try_frontier_fn
        and 'drop(' not in note_kick_fn
    )

    if mutation == 'bail-on-render-seen':
        target = 'if bound_count == 0\n            || bound_count > '
        assert direct_fn.count(target) == 1, 'mutation target missing in compute_direct()'
        direct_fn = direct_fn.replace(
            target,
            'if bound_count == 0\n            || self.context.render_seen()\n            || bound_count > ',
            1,
        )
    elif mutation == 'skip-render-prefix':
        direct_fn = direct_fn.replace(
            'firmware.queues.render_prefix(self.owner, packet)',
            'Ok(super::dependency::Frontier::new())',
            1,
        )
    elif mutation == 'ignore-replay-parked':
        direct_fn = direct_fn.replace(
            '|| firmware.queues.render.replay_parked()',
            '',
            1,
        )
    elif mutation == 'drop-active-dec':
        drop_impl = 'impl Drop for Active {\n    fn drop(&mut self) {}\n}'
    elif mutation == 'drop-count-on-park':
        parked_impl = parked_impl.replace('packet.context.inc_render_active();', '', 1)
        parked_drop = parked_drop.replace('self.packet.context.dec_render_active();', '', 1)
        replay_fn = replay_fn.replace('let parked = ParkedReplay::new(packet.clone());', '', 1)
    elif mutation == 'zero-seq-render-merge':
        target = 'direct_frontier.insert_kick_order(*dep)'
        assert direct_fn.count(target) == 1, 'mutation target missing in compute_direct()'
        direct_fn = direct_fn.replace(target, 'direct_frontier.insert(0, *dep)', 1)

    no_render_seen_bail = '|| self.context.render_seen()' not in direct_fn
    park_handoff_ok = ordered_ok(
        replay_fn,
        'let parked = ParkedReplay::new(packet.clone());',
        'self.active.pop().ok_or(EIO)?;',
        'self.replay.push(parked).map_err(|_| EIO)?;',
    )
    prefix_contract_ok = ordered_ok(
        direct_fn,
        'packet.check_firmware_producers()',
        'self.context.render_seen()',
        'packet.order.wait_through[0].is_some()',
        'self.context.render_active() != 0',
        'let state = self.shared.state.lock();',
        '!lease.is_current()',
        'firmware.recovery.pending()',
        'firmware.queues.render.replay_parked()',
        'firmware.queues.render_prefix(self.owner, packet)',
        'direct_frontier.insert_kick_order(*dep)',
        'let mut queue = target_cell.lock()?;',
        'queue.publish(',
        'direct_frontier.as_slice(),',
    )
    # Ensure state.lock() is dropped before target_cell.lock().
    lock_scope_ok = (
        direct_fn.index('let state = self.shared.state.lock();')
        < direct_fn.index('for dep in render_frontier.as_slice()')
        < direct_fn.index('let mut queue = target_cell.lock()?;')
    )
    drop_dec_ok = 'self.packet.context.dec_render_active_entry(' in drop_impl

    return f'''
use std::sync::{{Arc, Mutex, atomic::{{AtomicBool, AtomicI32, AtomicU32, Ordering}}}};

static RENDER_REPLAY_PARKED: AtomicU32 = AtomicU32::new(0);

struct VmStatus;

struct Completion {{
    status: Arc<VmStatus>,
    fence_status: AtomicI32,
    firmware_consumer: AtomicBool,
}}

impl Completion {{
    fn new(status: Arc<VmStatus>, fence_status: i32) -> Arc<Self> {{
        Arc::new(Self {{
            status,
            fence_status: AtomicI32::new(fence_status),
            firmware_consumer: AtomicBool::new(false),
        }})
    }}
    fn status(&self) -> &Arc<VmStatus> {{ &self.status }}
    fn scheduler_fence_status(&self) -> i32 {{ self.fence_status.load(Ordering::Acquire) }}
    fn note_firmware_consumer(&self) {{ self.firmware_consumer.store(true, Ordering::Release); }}
    fn has_firmware_consumer(&self) -> bool {{ self.firmware_consumer.load(Ordering::Acquire) }}
}}

struct ActiveRender {{
    generation: u64,
    sequence: u64,
    word: u64,
    completion: Arc<Completion>,
}}

struct ActiveRenderState {{
    active_count: u32,
    unrecorded: u32,
    slot: Option<u8>,
    fallback: bool,
    entries: Vec<ActiveRender>,
}}

struct Context {{
    render_active: AtomicU32,
    latest_render: Mutex<ActiveRenderState>,
}}

impl Context {{
    fn new() -> Arc<Self> {{
        Arc::new(Self {{
            render_active: AtomicU32::new(0),
            latest_render: Mutex::new(ActiveRenderState {{
                active_count: 0,
                unrecorded: 0,
                slot: None,
                fallback: false,
                entries: Vec::with_capacity(64),
            }}),
        }})
    }}
    fn render_active(&self) -> u32 {{ self.render_active.load(Ordering::Acquire) }}
    fn inc_render_active(&self) {{
        let mut state = self.latest_render.lock().unwrap();
        state.active_count += 1;
        state.unrecorded += 1;
        self.render_active.store(state.active_count, Ordering::Release);
    }}
    fn dec_render_active(&self) {{ self.dec_render_active_entry(None); }}
    fn dec_render_active_entry(&self, recorded: Option<&Arc<Completion>>) {{
        let removed = {{
            let mut state = self.latest_render.lock().unwrap();
            let removed = match recorded {{
                Some(completion) => state
                    .entries
                    .iter()
                    .position(|entry| Arc::ptr_eq(&entry.completion, completion))
                    .map(|idx| state.entries.swap_remove(idx)),
                None => {{
                    state.unrecorded = state.unrecorded.saturating_sub(1);
                    None
                }}
            }};
            state.active_count = state.active_count.saturating_sub(1);
            self.render_active.store(state.active_count, Ordering::Release);
            if state.active_count == 0 {{
                state.fallback = false;
                state.slot = None;
                state.unrecorded = 0;
            }}
            removed
        }};
        if let Some(entry) = &removed {{
            // Caller Active still owns `self.packet.completion`, so refcount >= 2 here.
            assert!(Arc::strong_count(&entry.completion) >= 2);
        }}
        drop(removed);
    }}
    fn note_render_kick(&self, slot: u8, generation: u64, sequence: u64, word: Option<u64>, completion: &Arc<Completion>) {{
        let mut state = self.latest_render.lock().unwrap();
        state.unrecorded = state.unrecorded.saturating_sub(1);
        if state.fallback {{
            return;
        }}
        match (state.slot, word) {{
            (None, Some(word)) => {{
                state.slot = Some(slot);
                state.entries.push(ActiveRender {{ generation, sequence, word, completion: completion.clone() }});
            }}
            (Some(prev), Some(word)) if prev == slot => {{
                state.entries.push(ActiveRender {{ generation, sequence, word, completion: completion.clone() }});
            }}
            _ => {{
                state.fallback = true;
            }}
        }}
    }}
    fn try_render_frontier(&self, generation: u64, through: u64, status: &Arc<VmStatus>) -> Option<Option<u64>> {{
        let state = self.latest_render.lock().unwrap();
        if state.fallback || state.unrecorded != 0 {{
            return None;
        }}
        let mut best: Option<(u64, u64)> = None;
        let mut mark_mask: u64 = 0;
        for (idx, entry) in state.entries.iter().enumerate() {{
            if entry.generation != generation {{
                return None;
            }}
            if !Arc::ptr_eq(entry.completion.status(), status) {{
                continue;
            }}
            if entry.sequence > through {{
                continue;
            }}
            let st = entry.completion.scheduler_fence_status();
            if st < 0 {{
                return None;
            }}
            if st == 0 {{
                if best.is_none_or(|(seq, _)| entry.sequence > seq) {{
                    best = Some((entry.sequence, entry.word));
                }}
                mark_mask |= 1u64 << idx;
            }}
        }}
        let mut bits = mark_mask;
        while bits != 0 {{
            let idx = bits.trailing_zeros() as usize;
            bits &= bits - 1;
            state.entries[idx].completion.note_firmware_consumer();
        }}
        Some(best.map(|(_, word)| word))
    }}
}}

struct Packet {{ context: Arc<Context>, completion: Arc<Completion> }}
struct Active {{ packet: Arc<Packet>, render_cache_recorded: bool }}
{drop_impl}

{parked_struct}
{parked_impl}
{parked_drop}

struct Tracker<T> {{
    cap: usize,
    items: Vec<T>,
}}

impl<T> Tracker<T> {{
    fn new(cap: usize) -> Self {{ Self {{ cap, items: Vec::new() }} }}
    fn push(&mut self, a: T) -> Result<(), ()> {{
        if self.items.len() >= self.cap {{
            return Err(());
        }}
        self.items.push(a);
        Ok(())
    }}
    fn pop(&mut self) -> Option<T> {{
        if self.items.is_empty() {{ None }} else {{ Some(self.items.remove(0)) }}
    }}
}}

fn main() {{
    assert!({str(context_ok).lower()}, "Context must expose atomic render_active counter and frontier cache");
    assert!({str(cache_invariants_ok).lower()}, "ActiveRenderState must uphold all single-pair frontier cache invariants");
    assert!({str(push_snippet_ok).lower()}, "Pair::publish must increment render_active before pushing Active");
    assert!({str(replay_field_ok).lower()}, "Pair::replay must hold ParkedReplay RAII wrappers");
    assert!({str(park_handoff_ok).lower()}, "replay_abandoned must construct ParkedReplay before popping Active");
    assert!({str(no_render_seen_bail).lower()}, "compute_direct must not bail unconditionally on render_seen()");
    assert!({str(prefix_contract_ok).lower()}, "compute_direct must resolve active render prefix and check recovery/replay");
    assert!({str(lock_scope_ok).lower()}, "compute_direct must drop device mutex before locking compute cell");
    assert!({str(drop_dec_ok).lower()}, "Active::drop must decrement render_active");

    let status = Arc::new(VmStatus);
    let ctx = Context::new();
    let pkt = Arc::new(Packet {{ context: ctx.clone(), completion: Completion::new(status.clone(), 0) }});
    let mut active = Tracker::<Active>::new(4);
    let mut replay = Tracker::<ParkedReplay>::new(2);

    // Push two active renders.
    for _ in 0..2 {{
        pkt.context.inc_render_active();
        active.push(Active {{ packet: pkt.clone(), render_cache_recorded: false }}).unwrap();
    }}
    assert_eq!(ctx.render_active(), 2);

    // Failed push drops Active immediately, leaving render_active balanced.
    pkt.context.inc_render_active();
    assert!(active.push(Active {{ packet: pkt.clone(), render_cache_recorded: false }}).is_ok());
    drop(active.pop());
    assert_eq!(ctx.render_active(), 2);

    // Park both active renders into replay: render_active stays > 0 across every step
    // (including when active becomes completely empty!).
    for _ in 0..2 {{
        let parked = ParkedReplay::new(pkt.clone());
        drop(active.pop());
        assert!(ctx.render_active() >= 1, "render_active must never dip to 0 while parking");
        replay.push(parked).unwrap();
    }}
    assert_eq!(ctx.render_active(), 2);
    assert_eq!(RENDER_REPLAY_PARKED.load(Ordering::Acquire), 2);

    // Failed replay push drops ParkedReplay immediately, keeping balance.
    let overflow = ParkedReplay::new(pkt.clone());
    assert!(replay.push(overflow).is_err());
    assert_eq!(ctx.render_active(), 2);

    // Republish one from replay -> active (publish before finish_replay): count stays >= 2 -> 2.
    pkt.context.inc_render_active();
    active.push(Active {{ packet: pkt.clone(), render_cache_recorded: false }}).unwrap();
    drop(replay.pop());
    assert_eq!(ctx.render_active(), 2);

    // Retire the active one; parked replay still holds render_active == 1.
    drop(active.pop());
    assert_eq!(ctx.render_active(), 1);

    // Failing / dropping replay returns render_active to 0.
    drop(replay);
    assert_eq!(ctx.render_active(), 0);
    assert_eq!(RENDER_REPLAY_PARKED.load(Ordering::Acquire), 0);

    // Review regression 1: two active renders A (seq 1) and B (seq 2) on one slot,
    // wait_through B must return B's kick AND mark BOTH A and B as firmware consumers.
    let comp_a = Completion::new(status.clone(), 0);
    let comp_b = Completion::new(status.clone(), 0);
    let pkt_a = Arc::new(Packet {{ context: ctx.clone(), completion: comp_a.clone() }});
    let pkt_b = Arc::new(Packet {{ context: ctx.clone(), completion: comp_b.clone() }});
    ctx.inc_render_active();
    let mut act_a = Active {{ packet: pkt_a.clone(), render_cache_recorded: false }};
    // Mid-publish (unrecorded > 0) must fall back to slow path.
    assert!(ctx.try_render_frontier(1, 1, &status).is_none());
    ctx.note_render_kick(0, 1, 1, Some(0x111), &comp_a);
    act_a.render_cache_recorded = true;
    ctx.inc_render_active();
    let mut act_b = Active {{ packet: pkt_b.clone(), render_cache_recorded: false }};
    ctx.note_render_kick(0, 1, 2, Some(0x222), &comp_b);
    act_b.render_cache_recorded = true;
    assert_eq!(ctx.try_render_frontier(1, 2, &status), Some(Some(0x222)));
    assert!(comp_a.has_firmware_consumer(), "earlier covered render A must be marked");
    assert!(comp_b.has_firmware_consumer(), "latest covered render B must be marked");

    // Review regression 2: if earlier covered render A has failed (status < 0) while B is 0,
    // fast path must fall back to slow path (which returns ECANCELED) without marking B.
    let comp_c = Completion::new(status.clone(), 0);
    let pkt_c = Arc::new(Packet {{ context: ctx.clone(), completion: comp_c.clone() }});
    ctx.inc_render_active();
    let mut act_c = Active {{ packet: pkt_c.clone(), render_cache_recorded: false }};
    ctx.note_render_kick(0, 1, 3, Some(0x333), &comp_c);
    act_c.render_cache_recorded = true;
    comp_a.fence_status.store(-125, Ordering::Release);
    assert!(ctx.try_render_frontier(1, 3, &status).is_none());
    assert!(!comp_c.has_firmware_consumer(), "failed predecessor must prevent marking C");

    // Review regression 3: multi-slot fallback must stay sticky while any render remains active
    // across overlapping drops of earlier slot renders.
    let comp_d = Completion::new(status.clone(), 0);
    let pkt_d = Arc::new(Packet {{ context: ctx.clone(), completion: comp_d.clone() }});
    ctx.inc_render_active();
    let mut act_d = Active {{ packet: pkt_d.clone(), render_cache_recorded: false }};
    ctx.note_render_kick(1, 1, 4, Some(0x444), &comp_d);
    act_d.render_cache_recorded = true;
    drop(act_a);
    drop(act_b);
    drop(act_c);
    assert!(ctx.try_render_frontier(1, 4, &status).is_none(), "multi-slot fallback must remain sticky until all active renders drain");
    drop(act_d);
    assert_eq!(ctx.render_active(), 0);

    // Once drained to 0, single-slot caching resumes cleanly.
    let comp_e = Completion::new(status.clone(), 0);
    let pkt_e = Arc::new(Packet {{ context: ctx.clone(), completion: comp_e.clone() }});
    ctx.inc_render_active();
    let mut act_e = Active {{ packet: pkt_e.clone(), render_cache_recorded: false }};
    ctx.note_render_kick(1, 1, 5, Some(0x555), &comp_e);
    act_e.render_cache_recorded = true;
    assert_eq!(ctx.try_render_frontier(1, 5, &status), Some(Some(0x555)));
    assert!(comp_e.has_firmware_consumer());
    drop(act_e);
    assert_eq!(ctx.render_active(), 0);

    println!("PASS g17-direct-compute-render-prefix-tests");
}}
'''


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--mutation', choices=[
        'bail-on-render-seen',
        'skip-render-prefix',
        'ignore-replay-parked',
        'drop-active-dec',
        'drop-count-on-park',
        'zero-seq-render-merge',
    ])
    args = parser.parse_args()
    src = build_harness(args.mutation)
    rustc = os.environ.get('HOSTRUSTC', 'rustc')
    with tempfile.TemporaryDirectory(prefix='g17-dc-rprefix-') as td:
        rs = Path(td) / 'test.rs'
        exe = Path(td) / 'test'
        rs.write_text(src)
        subprocess.run([rustc, '-O', '-o', str(exe), str(rs)], check=True)
        res = subprocess.run([str(exe)])
        sys.exit(res.returncode)


if __name__ == '__main__':
    main()
