#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Host test for which of a submission's inputs one G17 command waits on.

Compiles production `command_inputs()` (`sync_input.rs`) against a model of
`Inputs` (an unsignalled-input list, shared through an `Arc`) to prove:
1. A command whose compute sources take over none of the inputs shares the
   submission's list. Without firmware sources it shares without scanning.
2. A command whose sources take over some inputs waits only on the others, in a
   list of its own.
3. A command whose sources take over every input not yet signalled waits on
   nothing.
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
    'scan-without-sources',
    'wait-on-covered',
    'always-share',
]


def item(source, signature):
    assert source.count(signature) == 1, signature
    start = source.index(signature)
    begin = source.index('{', source.index(')', start))
    depth, end = 1, begin + 1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[start:end]


def build_harness(mutation=None):
    src = (G17 / 'sync_input.rs').read_text()
    select = item(src, 'pub(crate) fn command_inputs<')

    if mutation == 'scan-without-sources':
        old = 'let Some(covered) = covered else {'
        assert old in select
        select = select.replace(old, old + '\n        let _ = inputs.clone().next();', 1)
    elif mutation == 'wait-on-covered':
        old = '.filter(|fence| !covered(fence))'
        assert old in select
        select = select.replace(old, '.filter(|_| true)', 1)
    elif mutation == 'always-share':
        old = 'if !inputs.clone().any(|fence| covered(fence)) {'
        assert old in select
        select = select.replace(old, 'if true {', 1)

    return f'''
type Result<T = ()> = std::result::Result<T, i32>;

mod kernel {{
    pub mod sync {{
        pub use std::sync::Arc;
    }}
}}

#[derive(Clone, Copy, Debug, PartialEq)]
struct Fence {{
    id: u32,
    status: i32,
}}

/// The queue budget the lists are charged to; not modelled.
struct Budget;

/// A submission's input fences not yet signalled without error.
struct Inputs {{
    fences: Vec<Fence>,
}}

impl Inputs {{
    fn new<'a>(
        inputs: impl IntoIterator<Item = &'a Fence>,
        _budget: Option<&kernel::sync::Arc<Budget>>,
    ) -> Result<Option<kernel::sync::Arc<Self>>> {{
        let fences: Vec<Fence> = inputs.into_iter().filter(|fence| fence.status <= 0).copied().collect();
        Ok((!fences.is_empty()).then(|| kernel::sync::Arc::new(Self {{ fences }})))
    }}
    fn for_command(self: &kernel::sync::Arc<Self>) -> Result<CommandInputs> {{
        Ok(CommandInputs(self.clone()))
    }}
}}

struct CommandInputs(kernel::sync::Arc<Inputs>);

{select.replace('pub(crate) ', '')}

fn ids(inputs: &Option<CommandInputs>) -> Vec<u32> {{
    inputs.as_ref().map_or(Vec::new(), |inputs| inputs.0.fences.iter().map(|fence| fence.id).collect())
}}

fn main() {{
    let a = Fence {{ id: 1, status: 0 }};
    let b = Fence {{ id: 2, status: 0 }};
    let done = Fence {{ id: 3, status: 1 }};
    let all = [a, b, done];
    let shared = Inputs::new(all.iter(), None).unwrap();

    let without_sources = command_inputs(
        shared.as_ref(),
        std::iter::once_with(|| panic!("a command without firmware sources must not visit inputs")),
        None::<fn(&Fence) -> bool>,
        None,
    ).unwrap().unwrap();
    assert!(std::sync::Arc::ptr_eq(&without_sources.0, shared.as_ref().unwrap()));

    // Sources are present but none covers an input: still share the submission's list.
    let none = command_inputs(shared.as_ref(), all.iter(), Some(|_: &Fence| false), None).unwrap();
    assert!(std::sync::Arc::ptr_eq(&none.as_ref().unwrap().0, shared.as_ref().unwrap()),
            "an uncovered command must share the submission's list");
    assert_eq!(ids(&none), vec![1, 2]);

    // 2. Sources cover a: the command waits on b only, in a list of its own.
    let part = command_inputs(shared.as_ref(), all.iter(), Some(|fence: &Fence| fence.id == 1), None).unwrap();
    assert_eq!(ids(&part), vec![2], "a partly covered command must wait on its uncovered inputs only");
    assert!(!std::sync::Arc::ptr_eq(&part.as_ref().unwrap().0, shared.as_ref().unwrap()));

    // 3. Sources cover a and b; done has signalled: nothing to wait for.
    let covered = command_inputs(shared.as_ref(), all.iter(), Some(|fence: &Fence| fence.id != 3), None).unwrap();
    assert!(covered.is_none(), "a command its sources cover must wait on no input");

    // 4. Nothing unsignalled in the submission: nothing to wait for.
    assert!(command_inputs(None, [done].iter(), None::<fn(&Fence) -> bool>, None).unwrap().is_none());

    println!("PASS g17 command inputs");
}}
'''


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--mutation', choices=MUTATIONS)
    args = ap.parse_args()

    src = build_harness(args.mutation)
    with tempfile.TemporaryDirectory(prefix='g17-command-inputs-') as tmp:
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
