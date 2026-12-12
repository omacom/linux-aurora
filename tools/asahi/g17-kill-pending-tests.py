#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""A closed context's kill stays pending until the firmware acknowledged it.

`Context::kill_pending` decides whether the work waiting behind a closed failed context's
published work is spared (`timeout::Head::kill_pending`) or timed out as its own failure. The
production `Kill` and the `Context` kill methods (context.rs) are compiled against a stub
scheduler page that holds only its killed word. This is not GPU execution.

Checks:
- An open context's kill is never pending.
- A closed context's kill is pending with no kill published, with the kill published and not
  acknowledged, and after another kill's acknowledgement, whatever the page's killed word says.
  On the M4 Pro the word read set before the host could have seen a kill's acknowledgement; it
  does not prove this kill finished.
- It ends once the firmware acknowledged this kill's own cookie, whatever the page word says.
"""
from pathlib import Path
import argparse
import os
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2] / 'drivers/gpu/drm/asahi/g17'


def item(source, signature, after=None):
    if after is not None:
        source = source[source.index(after):]
    assert source.count(signature) == 1, signature
    start = source.index(signature)
    begin = source.index('{', start)
    depth, end = 1, begin + 1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[start:end]


CONTEXT_METHODS = ['pub(crate) fn note_kill_published(', 'pub(crate) fn acknowledge_kill(',
                   'pub(crate) fn kill_acknowledged(', 'pub(crate) fn note_closed(',
                   'pub(crate) fn is_closed(', 'pub(crate) fn kill_pending(']


def fixture():
    context = (ROOT / 'context.rs').read_text()
    kill = '\n'.join(item(context, name) for name in ['pub(crate) struct Kill {', 'impl Kill {'])
    methods = '\n'.join(item(context, name, after='impl Context {') for name in CONTEXT_METHODS) \
        .replace('super::queue::compute::exit::State::read', 'State::read')
    return r'''
#![allow(dead_code, unused_imports, unused_variables)]
use std::cell::Cell;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
type Result<T = ()> = std::result::Result<T, i32>;

/// The scheduler page: only its killed word (State 0x34).
pub struct SchedulerStorage { killed: Cell<u32> }
pub struct State { killed: u32 }
impl State {
    fn read(context: &Context) -> Result<Self> { Ok(Self { killed: context.scheduler.killed.get() }) }
}
''' + item(context, 'fn close_once(') + r'''
''' + kill + r'''
pub struct Context { kill: Arc<Kill>, closed_generation: AtomicU64, scheduler: Arc<SchedulerStorage> }
impl Context {
''' + methods + r'''
}

const COOKIE: u64 = 7;

/// A context, `closed` or open, whose page shows it killed (`page`), with this kill `published`,
/// then acknowledged: by this kill's cookie (`Some(true)`) or another's (`Some(false)`).
fn context(closed: bool, page: bool, published: bool, acknowledged: Option<bool>) -> Context {
    let context = Context { kill: Arc::new(Kill::new()), closed_generation: AtomicU64::new(u64::MAX),
        scheduler: Arc::new(SchedulerStorage { killed: Cell::new(u32::from(page)) }) };
    if closed {
        context.note_closed(2);
    }
    if published {
        context.note_kill_published(COOKIE);
    }
    match acknowledged {
        Some(own) => context.acknowledge_kill(if own { COOKIE } else { COOKIE + 1 }),
        None => {}
    }
    context
}

fn main() {
    for page in [false, true] {
        assert!(!context(false, page, true, None).kill_pending(), "an open context's kill is pending (page {page})");
    }
    println!("PASS open: an open context's kill is never pending");
    for page in [false, true] {
        assert!(context(true, page, false, None).kill_pending(), "no kill published, not pending (page {page})");
        assert!(context(true, page, true, None).kill_pending(), "an unacknowledged kill, not pending (page {page})");
        assert!(context(true, page, true, Some(false)).kill_pending(),
            "another kill's acknowledgement ended it (page {page})");
    }
    println!("PASS pending: with no kill, an unacknowledged kill or another kill's acknowledgement, whatever the page word");
    for page in [false, true] {
        assert!(!context(true, page, true, Some(true)).kill_pending(),
            "the kill's own acknowledgement left it pending (page {page})");
    }
    println!("PASS acknowledged: the kill's own acknowledgement ends it, whatever the page word");
}
'''


# Each restores part of the old rule; the run must then fail.
MUTATIONS = {
    # The page's killed word ends the pending kill again.
    'page-word': ('        self.is_closed() && !self.kill_acknowledged()\n',
                  '        self.is_closed() && !State::read(self).is_ok_and(|state| state.killed != 0)\n'),
}


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n', 1)[0])
    ap.add_argument('--mutation', choices=sorted(MUTATIONS))
    args = ap.parse_args()
    code = fixture()
    if args.mutation:
        old, new = MUTATIONS[args.mutation]
        assert code.count(old) == 1, old
        code = code.replace(old, new)
    with tempfile.TemporaryDirectory(prefix='g17-kill-pending-') as tmp:
        path = Path(tmp) / 'pending.rs'
        path.write_text(code)
        binary = path.with_suffix('')
        built = subprocess.run([os.environ.get('RUSTC', 'rustc'), '--edition=2021', '-Awarnings', str(path),
                                '-o', str(binary)], capture_output=True, text=True)
        if built.returncode:
            print(built.stdout + built.stderr)
            print('kill-pending harness did not compile')
            return 1
        ran = subprocess.run([str(binary)], capture_output=True, text=True)
        print(ran.stdout + ran.stderr, end='')
        return ran.returncode


if __name__ == '__main__':
    sys.exit(main())
