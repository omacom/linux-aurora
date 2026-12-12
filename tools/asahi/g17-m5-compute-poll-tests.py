#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Host test for M5 compute retirement polling and front_finished() stamp gating.

Extracts `retirement_polling` and `front_finished` from
`drivers/gpu/drm/asahi/g17/queue/compute.rs` and verifies:
1. On M5, an observed completion record or consumed ring cursor whose
   completion stamp has not yet covered the front kick does not trigger
   20 kHz retirement polling (`retirement_polling() == false`,
   `front_finished() == false`), because M5 never retires on record alone.
2. On M5, once `stamp_covers(stamp, ticket.kick)` holds, `front_finished()`
   returns true so lagging records/cursors still poll to completion.
3. On non-M5 graphs, `observed.is_some()` and `cursors.consumed()` keep
   triggering retirement polling as before.
"""
import argparse
import os
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
COMPUTE = ROOT / 'drivers/gpu/drm/asahi/g17/queue/compute.rs'

MUTATIONS = ['poll-on-observed', 'poll-on-consumed']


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
    src = COMPUTE.read_text()
    ret_poll = item(src, 'pub(crate) fn retirement_polling(&self) -> bool')
    front_fin = item(src, 'fn front_finished(&self) -> bool')

    if mutation == 'poll-on-observed':
        old = '!self.graph.m5'
        assert old in ret_poll
        ret_poll = ret_poll.replace(old, 'true', 1)
    elif mutation == 'poll-on-consumed':
        old = 'if self.graph.m5 {'
        assert old in front_fin
        front_fin = front_fin.replace(old, 'if false {', 1)

    return f'''
mod retirement {{
    pub fn stamp_covers(stamp: u32, kick: u32) -> bool {{
        stamp.wrapping_sub(kick) < 0x8000_0000
    }}
}}

struct Cursors {{
    consumed: bool,
}}
impl Cursors {{
    fn consumed(&self, _p: u32, _c: u32) -> Option<bool> {{
        Some(self.consumed)
    }}
}}

struct Graph {{
    m5: bool,
    stamp: u32,
    consumed: bool,
}}
impl Graph {{
    fn stamp(&self) -> Result<u32, i32> {{ Ok(self.stamp) }}
    fn cursors(&self) -> Option<Cursors> {{ Some(Cursors {{ consumed: self.consumed }}) }}
}}

#[derive(Copy, Clone)]
struct Ticket {{
    kick: u32,
    item_producer: u32,
    item_count: u32,
}}

struct Active {{
    observed: Option<u8>,
    ticket: Option<Ticket>,
}}

struct Ring {{
    front: Option<Active>,
}}
impl Ring {{
    fn front(&self) -> Option<&Active> {{ self.front.as_ref() }}
}}

struct Queue {{
    configuration: Option<u8>,
    quarantined: bool,
    retire_pending: bool,
    graph: Graph,
    active: Ring,
}}

impl Queue {{
    {ret_poll}
    {front_fin}
}}

fn mk(m5: bool, observed: bool, consumed: bool, stamp: u32, kick: u32) -> Queue {{
    Queue {{
        configuration: None,
        quarantined: false,
        retire_pending: false,
        graph: Graph {{ m5, stamp, consumed }},
        active: Ring {{
            front: Some(Active {{
                observed: observed.then_some(1),
                ticket: Some(Ticket {{ kick, item_producer: 1, item_count: 1 }}),
            }}),
        }},
    }}
}}

fn main() {{
    // M5: observed record + consumed cursor before completion stamp must NOT poll.
    let q_m5_waiting = mk(true, true, true, 9, 10);
    assert!(!q_m5_waiting.retirement_polling(), "M5 must not poll on observed record alone");
    assert!(!q_m5_waiting.front_finished(), "M5 must not poll on consumed cursor before stamp");

    // M5: once completion stamp covers front kick, front_finished() must be true.
    let q_m5_stamped = mk(true, false, false, 10, 10);
    assert!(q_m5_stamped.front_finished(), "M5 must poll once stamp covers front kick");

    // Non-M5: preserve record/cursor polling for record-aged retirement.
    let q_legacy_obs = mk(false, true, false, 9, 10);
    assert!(q_legacy_obs.retirement_polling());
    assert!(q_legacy_obs.front_finished());
    let q_legacy_cons = mk(false, false, true, 9, 10);
    assert!(q_legacy_cons.front_finished());
}}
'''


def run_case(mutation=None):
    code = build_harness(mutation)
    with tempfile.TemporaryDirectory(prefix='g17-m5-compute-poll-') as td:
        rs = Path(td) / 'test.rs'
        exe = Path(td) / 'test'
        rs.write_text(code)
        c = subprocess.run(['rustc', '--edition=2021', str(rs), '-o', str(exe)],
                           capture_output=True, text=True)
        if c.returncode != 0:
            sys.stderr.write(c.stderr)
            return c.returncode
        r = subprocess.run([str(exe)], capture_output=True, text=True)
        if r.stdout:
            sys.stdout.write(r.stdout)
        if r.stderr:
            sys.stderr.write(r.stderr)
        return r.returncode


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--mutation', choices=MUTATIONS)
    args = ap.parse_args()
    return run_case(args.mutation)


if __name__ == '__main__':
    sys.exit(main())
