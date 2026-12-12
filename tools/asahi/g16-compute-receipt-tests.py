#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Compile the G16 compute receipt with host mocks: GPU ticks are timing, never a receipt.

On 26B123 the firmware stores a compute command's start and end ticks in the command's work
image, which is ASC-cached (`Class::FwCoherent`). After the firmware has served the command (its
uncached service stamp reached the target), the ticks can still sit in the ASC's cache, and the
host then reads 0/0 until something evicts the line. On a GPU with nothing else to run, nothing
does. A receipt that waits for the ticks never completes: the flight stays pending, and the
compute host deadline fail-stops a GPU that finished its work (J773g, 12-10: pipe 3 and pipe 11
at their targets, queue and channel receipts passed, ticks 0/0, shared compute UMA).

The receipt's tail in `retired_snapshot_at()` (g16/poll.rs, from `full &= served;` through its
`if full` block) and `compute_interval()` are copied from the tree and built with rustc against
mocks. A served command must retire whatever the ticks read (0/0, end before start, a torn
read), keep its interval only when it is one, and a private UMA whose host-readable manager
words disagree must still hold the receipt. A flight still suspect after a recovery is the
exception: the firmware can move the stamps of compute it cancelled to their targets, so its
receipt keeps waiting for every unit's interval (the abort grace, outside this tail, bounds it).

--root reads another tree; main before this change has no `compute_interval` and fails.
--mutations also runs the checks against each mutant below and expects every one to fail.
"""
import argparse
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]


def item(source, signature):
    start = source.index(signature)
    begin = source.index('{', start)
    depth, end = 1, begin + 1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[start:end]


def receipt_tail(poll):
    body = item(poll, 'fn retired_snapshot_at(')
    start = body.index('full &= served;')
    gate = body.index('if full {', start)
    begin = body.index('{', gate)
    depth, end = 1, begin + 1
    while depth:
        depth += (body[end] == '{') - (body[end] == '}')
        end += 1
    return body[start:end]


GATE = '                        if f.recovery_suspect && interval.is_none() {\n'
MUTANTS = {
    # The tick gate this change narrows, back for every flight in either branch.
    'gate-shared': (GATE, GATE.replace('f.recovery_suspect && ', ''), 0),
    'gate-private': (GATE, GATE.replace('f.recovery_suspect && ', ''), 1),
    # A recovery-suspect flight retires on stamps alone, in either branch.
    'drop-suspect-shared': (GATE, GATE.replace('f.recovery_suspect', 'false'), 0),
    'drop-suspect-private': (GATE, GATE.replace('f.recovery_suspect', 'false'), 1),
    # The private UMA's host-readable manager words stop holding the receipt.
    'drop-private-counter': (
        '|| uma.descriptor.r64(manager::COMPLETED)? != submitted', '|| false', 0),
    # A torn tick read becomes an interval.
    'torn-interval': (
        "        Ok((start, end)) if start != 0 && end >= start => Some([start, end, 0, 0]),\n        _ => None,",
        "        Ok((start, end)) if start != 0 && end >= start => Some([start, end, 0, 0]),\n        Err(_) => Some([1, 1, 0, 0]),\n        _ => None,", 0),
}

HARNESS = r'''
#![allow(dead_code, unused_variables, unused_mut, unused_assignments)]
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
struct Error(i32);
const EIO: Error = Error(5);
const EINVAL: Error = Error(22);
type Result<T = ()> = std::result::Result<T, Error>;

mod manager { pub const COMPLETED: usize = 0x10; pub const COUNTER: usize = 0x18; }

struct Obj { words: std::collections::HashMap<usize, u64>, va: u64 }
impl Obj { fn r64(&self, o: usize) -> Result<u64> { Ok(*self.words.get(&o).unwrap_or(&0)) } }
struct Uma { counter: Obj, descriptor: Obj }
struct Unit { ticks: Result<(u64, u64)>, uma: Option<Uma> }
impl Unit { fn private_uma(&self) -> Result<&Uma> { self.uma.as_ref().ok_or(EINVAL) } }
struct Resources { shared: bool, units: Vec<Unit> }
impl Resources {
    fn has_shared_compute_uma(&self) -> bool { self.shared }
    fn compute_unit(&self, k: usize) -> Result<&Unit> { self.units.get(k).ok_or(EINVAL) }
}
struct Job { resources: Resources }
struct Claims { slot_count: u32, slot: [u32; 4] }
struct Flight { claims: Claims, computes: u32, csubmitted: [u64; 4], job: Job, recovery_suspect: bool }
struct Fw;
impl Fw { fn compute_ticks(&self, unit: &Unit) -> Result<(u64, u64)> { unit.ticks } }

/*INTERVAL*/

fn receipt(this: &Fw, f: &Flight, served: bool) -> Result<(bool, [u64; 4])> {
    let mut full = true;
    let mut ticks = [0u64; 4];
    {
        let self_ = this;
/*TAIL*/
    }
    Ok((full, ticks))
}

fn uma(submitted: u64, completed: u64) -> Option<Uma> {
    let counter = Obj { words: [(0usize, submitted)].into_iter().collect(), va: 0x9000 };
    let descriptor = Obj {
        words: [(manager::COMPLETED, completed), (manager::COUNTER, 0x9000)].into_iter().collect(),
        va: 0,
    };
    Some(Uma { counter, descriptor })
}

fn flight(shared: bool, units: Vec<Unit>, submitted: u64) -> Flight {
    let n = units.len() as u32;
    Flight {
        claims: Claims { slot_count: n, slot: [0, 1, 2, 3] },
        computes: n,
        csubmitted: [submitted; 4],
        job: Job { resources: Resources { shared, units } },
        recovery_suspect: false,
    }
}

fn suspect(mut f: Flight) -> Flight { f.recovery_suspect = true; f }

fn check(name: &str, got: Result<(bool, [u64; 4])>, want: Result<(bool, [u64; 4])>) -> bool {
    if got != want { println!("FAIL line {}: {:?}, want {:?}", name, got, want); false } else { true }
}

fn main() {
    let fw = Fw;
    let mut ok = true;
    let su = |t| Unit { ticks: t, uma: None };
    // Shared compute UMA (the J773g wedges): ticks never hold a served receipt.
    ok &= check("shared ticks unwritten", receipt(&fw, &flight(true, vec![su(Ok((0, 0)))], 7), true), Ok((true, [0; 4])));
    ok &= check("shared ticks reversed", receipt(&fw, &flight(true, vec![su(Ok((9, 3)))], 7), true), Ok((true, [0; 4])));
    ok &= check("shared ticks torn", receipt(&fw, &flight(true, vec![su(Err(EIO))], 7), true), Ok((true, [0; 4])));
    ok &= check("shared ticks valid", receipt(&fw, &flight(true, vec![su(Ok((3, 9)))], 7), true), Ok((true, [3, 9, 0, 0])));
    ok &= check("shared two units", receipt(&fw, &flight(true, vec![su(Ok((0, 0))), su(Ok((0, 0)))], 7), true), Ok((true, [0; 4])));
    ok &= check("shared not served", receipt(&fw, &flight(true, vec![su(Ok((3, 9)))], 7), false), Ok((false, [0; 4])));
    // Private compute UMA (SCS): its host-readable manager words still hold the receipt.
    let pu = |t, s, c| Unit { ticks: t, uma: uma(s, c) };
    ok &= check("private ticks unwritten", receipt(&fw, &flight(false, vec![pu(Ok((0, 0)), 7, 7)], 7), true), Ok((true, [0; 4])));
    ok &= check("private ticks valid", receipt(&fw, &flight(false, vec![pu(Ok((3, 9)), 7, 7)], 7), true), Ok((true, [3, 9, 0, 0])));
    ok &= check("private not completed", receipt(&fw, &flight(false, vec![pu(Ok((3, 9)), 7, 6)], 7), true), Ok((false, [0; 4])));
    ok &= check("private counter behind", receipt(&fw, &flight(false, vec![pu(Ok((3, 9)), 6, 7)], 7), true), Ok((false, [0; 4])));
    // A flight still suspect after a recovery: stamps at target can mean cancelled, not run.
    ok &= check("shared suspect ticks unwritten", receipt(&fw, &suspect(flight(true, vec![su(Ok((0, 0)))], 7)), true), Ok((false, [0; 4])));
    ok &= check("shared suspect second unit unwritten", receipt(&fw, &suspect(flight(true, vec![su(Ok((3, 9))), su(Ok((0, 0)))], 7)), true), Ok((false, [0; 4])));
    ok &= check("shared suspect ticks valid", receipt(&fw, &suspect(flight(true, vec![su(Ok((3, 9)))], 7)), true), Ok((true, [3, 9, 0, 0])));
    ok &= check("private suspect ticks unwritten", receipt(&fw, &suspect(flight(false, vec![pu(Ok((0, 0)), 7, 7)], 7)), true), Ok((false, [0; 4])));
    ok &= check("private suspect ticks valid", receipt(&fw, &suspect(flight(false, vec![pu(Ok((3, 9)), 7, 7)], 7)), true), Ok((true, [3, 9, 0, 0])));
    // The interval helper.
    ok &= check("interval torn", Ok((compute_interval(Err(EIO)).is_none(), [0; 4])), Ok((true, [0; 4])));
    ok &= check("interval empty", Ok((compute_interval(Ok((5, 5))) == Some([5, 5, 0, 0]), [0; 4])), Ok((true, [0; 4])));
    if !ok { std::process::exit(1); }
    println!("17/17 receipt checks pass");
}
'''


def fixture(root, mutation):
    poll = (root / 'drivers/gpu/drm/asahi/g16/poll.rs').read_text()
    if mutation:
        old, new, nth = MUTANTS[mutation]
        at = -1
        for _ in range(nth + 1):
            at = poll.find(old, at + 1)
            if at < 0:
                raise RuntimeError(f'mutation site changed: {mutation}')
        poll = poll[:at] + new + poll[at + len(old):]
    interval = item(poll, 'pub(crate) fn compute_interval(').replace('pub(crate) fn', 'fn', 1)
    tail = receipt_tail(poll).replace('self.', 'self_.')
    return HARNESS.replace('/*INTERVAL*/', interval).replace('/*TAIL*/', tail)


def run(root, mutation, work):
    name = mutation or 'control'
    src = Path(work) / f'{name}.rs'
    exe = Path(work) / name
    src.write_text(fixture(root, mutation))
    build = subprocess.run(['rustc', '--edition=2021', '-O', '-C', 'overflow-checks=on',
                            '-o', str(exe), str(src)], capture_output=True, text=True)
    if build.returncode:
        raise RuntimeError(f'{name} does not compile:\n{build.stderr}')
    result = subprocess.run([str(exe)], capture_output=True, text=True, timeout=60)
    return result.returncode, result.stdout + result.stderr


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mutations', action='store_true')
    parser.add_argument('--root', type=Path, default=ROOT)
    args = parser.parse_args()
    with tempfile.TemporaryDirectory(prefix='g16-compute-receipt-') as work:
        try:
            code, output = run(args.root, None, work)
        except (RuntimeError, ValueError) as error:
            print(error)
            print('FAIL control')
            return 1
        print(output.strip())
        if code:
            print('FAIL control')
            return 1
        print('PASS control')
        if not args.mutations:
            return 0
        killed = 0
        for name in MUTANTS:
            code, output = run(args.root, name, work)
            if code and 'FAIL line' in output:
                killed += 1
                print(f'KILLED {name}: ' + next(line for line in output.splitlines() if 'FAIL line' in line))
            else:
                print(f'SURVIVED {name}:\n{output}')
        print(f'{killed}/{len(MUTANTS)} mutants killed')
        return 0 if killed == len(MUTANTS) else 1


if __name__ == '__main__':
    raise SystemExit(main())
