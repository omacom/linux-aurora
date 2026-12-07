#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Host test for time-bounded render event_masks clearing and recovery preservation.

Extracts `should_clear_render_event_masks` and `next_render_observation_in` from
`drivers/gpu/drm/asahi/g17/runtime/render/observe.rs` and verifies:
1. Within the 500 us grace window (`RENDER_EVENT_MASK_GRACE_NS`), an in-flight
   pair retains `event_masks` across repeated scans (multi-slot loops,
   unrelated compute events, or coalesced back-to-back completions with lagged
   memory stamps).
2. Once `now_ns - event_noted_ns >= RENDER_EVENT_MASK_GRACE_NS` and no stamp
   wait is active, `event_masks` clears so `render_needs_rescan()` stops
   spinning at 20 kHz.
3. While `stamp_waiting` is active, a non-empty pair retains `event_masks` past
   the grace window until the stamp wait resolves.
4. When firmware `recovery_state != 0`, `next_render_observation_in()` returns
   `Ok(None)` early without clearing `event_masks`.
"""
import argparse
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
OBSERVE = ROOT / 'drivers/gpu/drm/asahi/g17/runtime/render/observe.rs'

MUTATIONS = [
    'never-clear-inflight',
    'clear-before-grace',
    'clear-while-stamp-waiting',
    'clear-during-recovery',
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
    src = OBSERVE.read_text()
    helper = item(src, 'pub(in crate::g17::runtime) fn should_clear_render_event_masks')
    helper = helper.replace('pub(in crate::g17::runtime) fn ', 'fn ', 1)
    next_obs = item(src, 'fn next_render_observation_in(')
    for old, new in [
        ('crate::g17::recovery::Memory::recovery_state(&self.init)', 'self.init.recovery_state()'),
        ('crate::g17::queue::render::completion_noted', 'completion_noted'),
        ('crate::g17::now_ns()', 'now_ns()'),
    ]:
        next_obs = next_obs.replace(old, new)

    if mutation == 'never-clear-inflight':
        old = '&& now_ns.saturating_sub(event_noted_ns) >= RENDER_EVENT_MASK_GRACE_NS'
        assert old in helper
        helper = helper.replace(old, '&& false', 1)
    elif mutation == 'clear-before-grace':
        old = 'now_ns.saturating_sub(event_noted_ns) >= RENDER_EVENT_MASK_GRACE_NS'
        assert old in helper
        helper = helper.replace(old, 'true', 1)
    elif mutation == 'clear-while-stamp-waiting':
        old = '!waiting'
        assert old in helper
        helper = helper.replace(old, 'true', 1)
    elif mutation == 'clear-during-recovery':
        old = 'if state != 0 {\n            return Ok(None);\n        }'
        assert old in next_obs
        next_obs = next_obs.replace(old, '', 1)

    return f"""
use std::sync::atomic::{{AtomicU32, AtomicU64, Ordering}};

type Result<T = ()> = std::result::Result<T, i32>;
const EIO: i32 = -5;
const RENDER_EVENT_MASK_GRACE_NS: u64 = 500_000;

static CLOCK_NS: AtomicU64 = AtomicU64::new(1_000_000);
fn now_ns() -> u64 {{ CLOCK_NS.load(Ordering::Relaxed) }}
fn set_now_ns(v: u64) {{ CLOCK_NS.store(v, Ordering::Relaxed); }}

fn completion_noted(qids: [u8; 2], masks: [u64; 2]) -> bool {{
    let q = usize::from(qids[1]);
    (masks[q / 64] & (1u64 << (q % 64))) != 0
}}

{helper}

struct Recovery {{ pending: bool }}
impl Recovery {{ fn pending(&self) -> bool {{ self.pending }} }}

struct Init {{ stamps: [AtomicU32; 4], recovery: u32 }}
impl Init {{
    fn recovery_state(&self) -> Result<u32> {{ Ok(self.recovery) }}
    fn stamp(&self, qid: u8) -> Result<&AtomicU32> {{ Ok(&self.stamps[usize::from(qid)]) }}
}}

struct Pair {{
    qids: [u8; 2],
    in_flight: bool,
    stamp_waiting: bool,
    ready: bool,
}}
impl Pair {{
    fn qids(&self) -> [u8; 2] {{ self.qids }}
    fn published_in_flight(&self) -> bool {{ self.in_flight }}
    fn in_flight(&self) -> bool {{ self.in_flight }}
    fn stamp_waiting(&self) -> bool {{ self.stamp_waiting }}
    fn observation_packet(&self, _m: [u64; 2], _s: [u32; 2], state: u32) -> Result<Option<()>> {{
        Ok((state == 0 && self.ready).then_some(()))
    }}
    fn note_stamp_wait(&mut self, _s: [u32; 2], _state: u32, _now: u64) -> Result<bool> {{
        Ok(false)
    }}
}}

struct Entry {{
    pair: Option<Pair>,
    preparing: Option<()>,
    growing: bool,
    event_masks: [u64; 2],
    event_noted_ns: u64,
}}

struct Render {{ entries: Vec<Option<Entry>>, mask: u64 }}
impl Render {{
    fn populated_in(&self, start: usize, end: usize) -> u64 {{
        let mut out = 0u64;
        for i in start..end.min(self.entries.len()) {{
            if (self.mask & (1u64 << i)) != 0 {{ out |= 1u64 << i; }}
        }}
        out
    }}
}}

struct Queues {{ render: Render }}
struct Firmware {{ recovery: Recovery, init: Init, queues: Queues }}

impl Firmware {{
    {next_obs}
}}

fn make_fw(recovery: u32, stamp_waiting: bool, noted_ns: u64) -> Firmware {{
    let e = Entry {{
        pair: Some(Pair {{ qids: [0, 1], in_flight: true, stamp_waiting, ready: false }}),
        preparing: None,
        growing: false,
        event_masks: [1u64 << 1, 0],
        event_noted_ns: noted_ns,
    }};
    Firmware {{
        recovery: Recovery {{ pending: false }},
        init: Init {{ stamps: [const {{ AtomicU32::new(0) }}; 4], recovery }},
        queues: Queues {{ render: Render {{ entries: vec![None, Some(e)], mask: 1u64 << 1 }} }},
    }}
}}

fn main() {{
    assert!(should_clear_render_event_masks(true, false, true, 1_000_000, 1_000_000));
    assert!(should_clear_render_event_masks(true, true, true, 1_000_000, 1_000_000));

    set_now_ns(1_000_000);
    let mut fw = make_fw(0, false, 1_000_000);
    for t in [1_000_000, 1_002_000, 1_100_000, 1_499_999] {{
        set_now_ns(t);
        assert_eq!(fw.next_render_observation_in(1, 2), Ok(None));
        assert_eq!(fw.queues.render.entries[1].as_ref().unwrap().event_masks, [2, 0]);
    }}

    set_now_ns(1_500_000);
    assert_eq!(fw.next_render_observation_in(1, 2), Ok(None));
    assert_eq!(fw.queues.render.entries[1].as_ref().unwrap().event_masks, [0, 0]);
    assert_eq!(fw.queues.render.entries[1].as_ref().unwrap().event_noted_ns, 0);

    set_now_ns(5_000_000);
    let mut fw = make_fw(0, true, 1_000_000);
    assert_eq!(fw.next_render_observation_in(1, 2), Ok(None));
    assert_eq!(fw.queues.render.entries[1].as_ref().unwrap().event_masks, [2, 0]);

    set_now_ns(5_000_000);
    let mut fw = make_fw(1, false, 1_000_000);
    assert_eq!(fw.next_render_observation_in(1, 2), Ok(None));
    assert_eq!(fw.queues.render.entries[1].as_ref().unwrap().event_masks, [2, 0]);
}}
"""


def run_one(mutation=None):
    code = build_harness(mutation)
    with tempfile.TemporaryDirectory(prefix='g17-render-rescan-') as td:
        src = Path(td) / 'harness.rs'
        exe = Path(td) / 'harness'
        src.write_text(code)
        r = subprocess.run(['rustc', '--edition=2021', str(src), '-o', str(exe)],
                           capture_output=True, text=True)
        if r.returncode != 0:
            sys.stderr.write(r.stderr)
            return r.returncode
        r = subprocess.run([str(exe)], capture_output=True, text=True)
        if r.returncode != 0:
            sys.stderr.write(r.stderr)
        return r.returncode


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--mutation', choices=MUTATIONS)
    args = ap.parse_args()
    if args.mutation:
        sys.exit(0 if run_one(args.mutation) == 0 else 1)
    rc = run_one(None)
    if rc != 0:
        sys.exit(rc)
    for m in MUTATIONS:
        if run_one(m) == 0:
            sys.stderr.write(f'FAIL: mutation {m} unexpectedly passed\n')
            sys.exit(1)
    print('ok: g17-render-rescan-storm-tests (base + 4 mutations caught)')
    return 0


if __name__ == '__main__':
    sys.exit(main())
