#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Host test for host-only retained M5 render kicks (no outer work ring or doorbell).

Verifies:
1. `Pair::publish()` (`queue/render.rs`):
   - `sparse_inner` requires `host_only_render_kicks`, an active pass
     (`self.active.front().is_some()`), no `previous`, matching `registered`
     priority, and no context/identity/config/lead updates.
   - `previous_published` is captured from `self.active.back()` before pushing
     the new `Active` entry, and `try_host_only` checks
     `!retirement::stamp_covers(stamps[1], published)` right before dispatching
     to `host.advance_host_only_pair(...)`.
   - `Pair::announce_publication()` takes `outer = outer_next.map(...)`:
     - `None` (host-only succeeded) -> sets `outer_published = true` and calls
       `finish_host_only_pair()` with 0 outer-ring writes and 0 doorbells.
     - `Some(...)` (ordinary outer publish OR post-MMIO TOCTOU fallback) ->
       calls `publish_retained_pair()`, sets `outer_published = true`, and
       calls `notify_render()`.
2. `G17Resources::m5_host_powered()` (`regs.rs`) reads `G17_HOST_IRQ_SUMMARY`
   through the ordered SGX view (`try_read32`) and tests `G17_HOST_POWERED`.
3. `Port::advance_m5_render_pair()` (`port.rs`) and
   `Firmware::advance_m5_render_pair()` (`mod.rs`):
   - Reserve/validate the outer ring slots, `HardwareSubmission::advance_pair`,
     and the fragment stamp view BEFORE `commit_accounting()`.
   - Issue `fence(Ordering::SeqCst)` then `submit_m5_work(&submission)`.
   - After `submit_m5_work`, perform an ordered `m5_host_powered()` readback,
     `fence(Ordering::SeqCst)`, and re-read the fragment completion stamp:
     - If `powered && !stamp_covers(frag_stamp, previous_published)` -> return
       `Ok(None)` without touching the outer ring.
     - Otherwise (hardware finished `previous_published` or power-gated in the
       race window) -> prepare the two reserved outer slots WITHOUT calling
       `submit_m5_work` again and return `Ok(Some(next))`.
4. `DirectHost::finish_host_only_pair()` (`runtime/render/direct.rs`) and
   `Host::finish_host_only_pair()` (`runtime/render.rs`) record M5 submission
   history and release locks/registration without calling `.notify(`.
5. Compiled `retirement::stamp_covers()` state-machine tests cover steady-state
   host-only kicks, pre-drained hardware stamps, mid-publish stamp-advance
   TOCTOU races, mid-publish core power-gating TOCTOU races, cold/rebind/config
   fallbacks, and error propagation.
"""
import argparse
import os
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
ASAHI = ROOT / 'drivers/gpu/drm/asahi'
G17 = ASAHI / 'g17'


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
        if source.count(part) != 1:
            return False
        idx = source.index(part)
        if idx <= at:
            return False
        at = idx
    return True


def build_harness(mutation=None):
    regs_src = (ASAHI / 'regs.rs').read_text()
    render_src = (G17 / 'queue/render.rs').read_text()
    retire_src = (G17 / 'queue/render/retirement.rs').read_text()
    port_src = (G17 / 'port.rs').read_text()
    mod_src = (G17 / 'mod.rs').read_text()
    direct_src = (G17 / 'runtime/render/direct.rs').read_text()
    rt_render_src = (G17 / 'runtime/render.rs').read_text()

    powered_fn = item(regs_src, 'pub(crate) fn m5_host_powered(')
    publish_fn = item(render_src, 'pub(crate) fn publish(')
    announce_fn = item(render_src, 'fn announce_publication(')
    stamp_covers_fn = item(retire_src, 'pub(crate) const fn stamp_covers(')
    port_adv = item(port_src, 'pub(super) fn advance_m5_render_pair(')
    mod_adv = item(mod_src, 'fn advance_m5_render_pair(')
    direct_adv = item(direct_src, 'fn advance_host_only_pair(')
    direct_fin = item(direct_src, 'fn finish_host_only_pair(')
    rt_adv = item(rt_render_src, 'fn advance_host_only_pair(')
    rt_fin = item(rt_render_src, 'fn finish_host_only_pair(')

    if mutation == 'skip-pre-stamp-check':
        publish_fn = publish_fn.replace(
            '!retirement::stamp_covers(stamps[1], published)',
            'true',
            1,
        )
    elif mutation == 'skip-post-stamp-check':
        port_adv = port_adv.replace(
            '!super::queue::render::retirement::stamp_covers(frag_stamp, previous_published)',
            'true',
            1,
        )
    elif mutation == 'skip-post-powered-check':
        port_adv = port_adv.replace('let powered = regs.m5_host_powered()?;', 'let powered = true;', 1)
    elif mutation == 'missing-fence-before-mmio':
        port_adv = port_adv.replace('fence(Ordering::SeqCst);', '', 1)
    elif mutation == 'doorbell-in-host-only-finish':
        direct_fin = direct_fin.replace('Ok(())', 'self.port.notify(0)', 1)
    elif mutation == 'skip-outer-published-flag':
        announce_fn = announce_fn.replace(
            '} else {\n                self.active.back_mut().ok_or(EIO)?.outer_published = true;',
            '} else {',
            1,
        )
    elif mutation == 'skip-history-in-finish':
        direct_fin = direct_fin.replace(
            'note_m5_submission_history_locked(geometry, 2)',
            'Ok(())',
            1,
        )
    elif mutation == 'hold-locks-in-finish':
        direct_fin = direct_fin.replace('self.m5_outer = None;', '', 1)
    elif mutation is not None:
        raise SystemExit(f'unknown mutation: {mutation}')

    powered_ok = (
        'try_read32(G17_HOST_IRQ_SUMMARY)? & G17_HOST_POWERED != 0' in powered_fn
        and '.relaxed()' not in powered_fn
    )

    publish_guard_ok = (
        'host_only_render_kicks' in publish_fn
        and 'self.active.front().is_some()' in publish_fn
        and 'self.previous.is_none()' in publish_fn
        and 'self.registered == Some(policy.priority())' in publish_fn
        and '!self.context_update' in publish_fn
        and '!self.identity_update' in publish_fn
        and '!present.into_iter().any(|value| value)' in publish_fn
        and '!leads.into_iter().any(|value| value)' in publish_fn
        and ordered_ok(
            publish_fn,
            'let previous_published = sparse_inner',
            'self.active\n            .push(Active {',
            'let try_host_only = previous_published.filter(|&published| {',
            '!retirement::stamp_covers(stamps[1], published)',
            'host.advance_host_only_pair(',
            'host.publish_outer_pair(',
            'let outer = outer_next.map(|next| (&fragment_slot, &tiling_slot, next));',
            'self.announce_publication(',
        )
    )

    announce_ok = (
        ordered_ok(
            announce_fn,
            'host.activate_render_pool(self.free_list.id(), free_list_generation)?;',
            'if let Some((fragment_slot, tiling_slot, outer_next)) = outer {',
            'host.publish_retained_pair(priority, fragment_slot, tiling_slot, outer_next)?;',
            'host.notify_render(priority)?;',
            '} else {',
            'host.finish_host_only_pair()?;',
        )
        and announce_fn.count('self.active.back_mut().ok_or(EIO)?.outer_published = true;') == 2
    )

    port_adv_ok = (
        ordered_ok(
            port_adv,
            'let (_, ring) = self.ring(room.priority)?;',
            'HardwareSubmission::advance_pair(',
            'let _ = self.stamp(fragment.qid)?;',
            'commit_accounting()?;',
            'self.submit_m5_work_held_locked(m5_outer, &submission)?;',
            'let powered = regs.m5_host_powered()?;',
            'let frag_stamp = self.stamp(fragment.qid)?;',
            '!super::queue::render::retirement::stamp_covers(frag_stamp, previous_published)',
            'return Ok(None);',
            'core::ptr::copy_nonoverlapping(',
            'Ok(Some(room.next))',
        )
        and port_adv.count('fence(Ordering::SeqCst);') == 2
        and port_adv.count('submit_m5_work_held_locked(') == 1
        and 'ring.producer' not in port_adv
    )

    mod_adv_ok = (
        ordered_ok(
            mod_adv,
            'm5_work_pair(priority, &records[0], &records[1], cursors)?;',
            'HardwareSubmission::advance_pair(records[0].qid, records[1].qid)?;',
            'let stamp_word = self.init.stamp(records[0].qid)?;',
            'commit_accounting()?;',
            'self.port.submit_m5_work_held_with_outer(&submission)?;',
            'let powered = self.bridge.regs.m5_host_powered()?;',
            'let frag_stamp = stamp_word.load(Ordering::Relaxed);',
            'core::sync::atomic::fence(Ordering::Acquire);',
            '!queue::render::retirement::stamp_covers(frag_stamp, previous_published)',
            'return Ok(None);',
            'pair.prepare();',
            'Ok(Some(pair.next()))',
        )
        and mod_adv.count('core::sync::atomic::fence(Ordering::SeqCst);') == 2
        and mod_adv.count('submit_m5_work_held_with_outer(') == 1
    )

    direct_ok = (
        'let DirectTarget::M5(room) = &self.target' in direct_adv
        and 'self.port.advance_m5_render_pair(' in direct_adv
        and 'previous_published,' in direct_adv
        and ordered_ok(
            direct_fin,
            'note_m5_submission_history_locked(geometry, 2)',
            'self.m5_outer = None;',
            'self.render = None;',
        )
        and '.notify(' not in direct_fin
    )

    rt_ok = (
        'self.m5_registration.is_some()' in rt_adv
        and 'self.room_cursors(priority)' in rt_adv
        and 'self.firmware.advance_m5_render_pair(' in rt_adv
        and ordered_ok(
            rt_fin,
            'self.release_registration();',
            'note_m5_submission_history(2)',
        )
        and '.notify(' not in rt_fin
    )

    rust_src = f'''
{stamp_covers_fn.replace("pub(crate) ", "")}

#[derive(Default)]
struct MockHost {{
    mmio_advances: usize,
    outer_writes: usize,
    outer_exposes: usize,
    doorbells: usize,
    host_only_finishes: usize,
    history_samples: usize,
    locks_held: bool,
    fail_advance: bool,
    fail_finish: bool,
}}

#[derive(Clone, Copy)]
struct State {{
    host_only_render_kicks: bool,
    active_back_ordinal: Option<u64>,
    previous: bool,
    registered: Option<u8>,
    context_update: bool,
    identity_update: bool,
    present: [bool; 2],
    leads: [bool; 2],
    pre_frag_stamp: u32,
    post_frag_stamp: u32,
    post_powered: bool,
}}

fn decide_sparse_inner(s: &State, priority: u8) -> bool {{
    s.host_only_render_kicks
        && s.active_back_ordinal.is_some()
        && !s.previous
        && s.registered == Some(priority)
        && !s.context_update
        && !s.identity_update
        && !s.present.into_iter().any(|v| v)
        && !s.leads.into_iter().any(|v| v)
}}

fn run_publish(s: &State, priority: u8, host: &mut MockHost) -> Result<bool, &'static str> {{
    let sparse_inner = decide_sparse_inner(s, priority);
    let previous_published = sparse_inner
        .then(|| s.active_back_ordinal.and_then(|ord| ord.checked_add(1)))
        .flatten();
    host.locks_held = true;
    let try_host_only = previous_published
        .filter(|&published| !stamp_covers(s.pre_frag_stamp, published));
    let outer_next = if let Some(published) = try_host_only {{
        if host.fail_advance {{
            return Err("advance");
        }}
        host.mmio_advances += 1;
        if s.post_powered && !stamp_covers(s.post_frag_stamp, published) {{
            None
        }} else {{
            // Mid-publish TOCTOU fallback: prepare reserved outer slots without a 2nd MMIO write.
            host.outer_writes += 1;
            Some([1u32, 2u32])
        }}
    }} else {{
        host.outer_writes += 1;
        host.mmio_advances += 1;
        Some([1u32, 2u32])
    }};
    let outer_published;
    if let Some(_next) = outer_next {{
        host.outer_exposes += 1;
        outer_published = true;
        host.history_samples += 1;
        host.locks_held = false;
        host.doorbells += 1;
    }} else {{
        outer_published = true;
        if host.fail_finish {{
            return Err("finish");
        }}
        host.host_only_finishes += 1;
        host.history_samples += 1;
        host.locks_held = false;
    }}
    Ok(outer_published)
}}

fn main() {{
    assert!({str(powered_ok).lower()}, "G17Resources::m5_host_powered must use ordered try_read32 on G17_HOST_IRQ_SUMMARY");
    assert!({str(publish_guard_ok).lower()}, "Pair::publish must separate sparse_inner from try_host_only and pass previous_published");
    assert!({str(announce_ok).lower()}, "Pair::announce_publication must expose+notify on Some(outer) and finish_host_only_pair on None");
    assert!({str(port_adv_ok).lower()}, "Port::advance_m5_render_pair must validate upfront, submit_m5_work once, recheck m5_host_powered+stamp, and fall back to reserved outer slots");
    assert!({str(mod_adv_ok).lower()}, "Firmware::advance_m5_render_pair must reserve m5_work_pair upfront, submit_m5_work once, recheck m5_host_powered+stamp, and fall back via pair.prepare()");
    assert!({str(direct_ok).lower()}, "DirectHost host-only path must forward room+previous_published and skip port.notify on host-only finish");
    assert!({str(rt_ok).lower()}, "Firmware Host host-only path must guard m5_registration, forward cursors+previous_published, and skip primary.notify on host-only finish");

    // 1. Steady-state active pass (ordinal 10 -> published 11, stamp still 10 << 8 both pre & post).
    let steady = State {{
        host_only_render_kicks: true,
        active_back_ordinal: Some(10),
        previous: false,
        registered: Some(2),
        context_update: false,
        identity_update: false,
        present: [false, false],
        leads: [false, false],
        pre_frag_stamp: 10 << 8,
        post_frag_stamp: 10 << 8,
        post_powered: true,
    }};
    let mut host = MockHost::default();
    assert_eq!(run_publish(&steady, 2, &mut host), Ok(true));
    assert_eq!(host.mmio_advances, 1);
    assert_eq!(host.host_only_finishes, 1);
    assert_eq!(host.history_samples, 1);
    assert_eq!(host.outer_writes, 0);
    assert_eq!(host.outer_exposes, 0);
    assert_eq!(host.doorbells, 0);
    assert!(!host.locks_held);

    // 2. Pre-drained hardware stamp (already 11 << 8 before submit): full outer + doorbell.
    let pre_drained = State {{ pre_frag_stamp: 11 << 8, post_frag_stamp: 11 << 8, ..steady }};
    let mut host = MockHost::default();
    assert_eq!(run_publish(&pre_drained, 2, &mut host), Ok(true));
    assert_eq!(host.mmio_advances, 1);
    assert_eq!(host.host_only_finishes, 0);
    assert_eq!(host.outer_writes, 1);
    assert_eq!(host.outer_exposes, 1);
    assert_eq!(host.doorbells, 1);
    assert!(!host.locks_held);

    // 3. Mid-publish TOCTOU race: stamp lags before submit (10 << 8), then reaches 11 << 8
    //    before the post-MMIO recheck -> must fall back to reserved outer slots + doorbell
    //    with exactly ONE host-port MMIO advance.
    let toctou_stamp = State {{ post_frag_stamp: 11 << 8, ..steady }};
    let mut host = MockHost::default();
    assert_eq!(run_publish(&toctou_stamp, 2, &mut host), Ok(true));
    assert_eq!(host.mmio_advances, 1);
    assert_eq!(host.host_only_finishes, 0);
    assert_eq!(host.outer_writes, 1);
    assert_eq!(host.outer_exposes, 1);
    assert_eq!(host.doorbells, 1);
    assert!(!host.locks_held);

    // 4. Mid-publish TOCTOU race: cores power-gated (!post_powered) even if stamp word lagged
    //    -> must fall back to reserved outer slots + doorbell with ONE host-port MMIO advance.
    let toctou_gated = State {{ post_powered: false, ..steady }};
    let mut host = MockHost::default();
    assert_eq!(run_publish(&toctou_gated, 2, &mut host), Ok(true));
    assert_eq!(host.mmio_advances, 1);
    assert_eq!(host.host_only_finishes, 0);
    assert_eq!(host.outer_writes, 1);
    assert_eq!(host.outer_exposes, 1);
    assert_eq!(host.doorbells, 1);
    assert!(!host.locks_held);

    // 5. Cold/drained (no active pass), non-host-only board, config update, lead, rebind, class change.
    for case in [
        State {{ active_back_ordinal: None, ..steady }},
        State {{ host_only_render_kicks: false, ..steady }},
        State {{ previous: true, ..steady }},
        State {{ registered: Some(1), ..steady }},
        State {{ context_update: true, ..steady }},
        State {{ identity_update: true, ..steady }},
        State {{ present: [true, false], ..steady }},
        State {{ leads: [false, true], ..steady }},
    ] {{
        let mut h = MockHost::default();
        assert_eq!(run_publish(&case, 2, &mut h), Ok(true));
        assert_eq!(h.mmio_advances, 1);
        assert_eq!(h.host_only_finishes, 0);
        assert_eq!(h.outer_writes, 1);
        assert_eq!(h.doorbells, 1);
    }}

    // 6. Error propagation from advance_host_only_pair and finish_host_only_pair.
    let mut fail_adv = MockHost {{ fail_advance: true, ..Default::default() }};
    assert_eq!(run_publish(&steady, 2, &mut fail_adv), Err("advance"));
    let mut fail_fin = MockHost {{ fail_finish: true, ..Default::default() }};
    assert_eq!(run_publish(&steady, 2, &mut fail_fin), Err("finish"));

    println!("PASS g17-host-only-render-kick-tests");
}}
'''
    return rust_src


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--mutation', default=None)
    args = parser.parse_args()
    rust_src = build_harness(args.mutation)
    with tempfile.TemporaryDirectory(prefix='g17-host-only-kick-') as td:
        src = Path(td) / 'test.rs'
        exe = Path(td) / 'test'
        src.write_text(rust_src)
        subprocess.run(['rustc', '--edition=2021', '-O', str(src), '-o', str(exe)], check=True)
        env = os.environ.copy()
        res = subprocess.run([str(exe)], env=env)
        sys.exit(res.returncode)


if __name__ == '__main__':
    main()
