#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Host test: G18 post-recovery compute owner state synchronization.

Compiles the production `retire_recovered_application_compute()` from
`drivers/gpu/drm/asahi/g18/initdata/application_compute.rs` against stubbed
owner state and verifies wiring in `drivers/gpu/drm/asahi/g18/boot/compute_session.rs`.

Verifies that:
- `compute_session.rs` runs `probe.compute_unready(pool, command.context_id, generation + 1)`
  before `retire_recovered_application_compute(generation, command.context_id, unready.is_none())`;
- when `binding_verified == true` (`unready.is_none()`): `bound_context` advances
  to the verified `context` (preventing permanent `G18_APP_COMPUTE_UNREADY` after
  generation-1 or context-switch recovery), `successful_retirement` becomes `true`
  (preventing spurious `EBUSY` on the next client's pool replacement),
  `previous_pool`/`previous_binding` are released, and VM alias/preempt caches
  remain invalidated;
- when `binding_verified == false` (`unready.is_some()`): `bound_context` is
  unchanged, `successful_retirement` is `false`, `previous_pool`/`previous_binding`
  remain retained while the caller quarantines compute, and VM caches are still
  cleared.

Each mutation breaks one invariant and must be killed by an assertion failure.
"""
import argparse
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
ASAHI = ROOT / 'drivers/gpu/drm/asahi'
APP_COMPUTE = ASAHI / 'g18/initdata/application_compute.rs'
COMPUTE_SESSION = ASAHI / 'g18/boot/compute_session.rs'

MUTATIONS = {
    'drop-bound-context': [
        ('application_compute.rs',
         '            job.bound_context = context;\n',
         ''),
    ],
    'drop-successful-retirement': [
        ('application_compute.rs',
         '            job.successful_retirement = true;\n',
         '            job.successful_retirement = false;\n'),
    ],
    'drop-previous-pool-clear': [
        ('application_compute.rs',
         '            job.previous_pool = None;\n            job.previous_binding = None;\n',
         ''),
    ],
    'clear-unverified-pool': [
        ('application_compute.rs',
         '        } else {\n            job.successful_retirement = false;\n        }\n',
         '        } else {\n            job.successful_retirement = false;\n            job.previous_pool = None;\n            job.previous_binding = None;\n        }\n'),
    ],
    'advance-unverified-context': [
        ('application_compute.rs',
         '        } else {\n            job.successful_retirement = false;\n        }\n',
         '        } else {\n            job.bound_context = context;\n            job.successful_retirement = false;\n        }\n'),
    ],
    'keep-aliases': [
        ('application_compute.rs',
         '        job.retired = true;\n        job.aliases.clear();\n',
         '        job.retired = true;\n'),
    ],
    'always-verified-session': [
        ('compute_session.rs',
         '.retire_recovered_application_compute(generation, command.context_id, unready.is_none())?;',
         '.retire_recovered_application_compute(generation, command.context_id, true)?;'),
    ],
}


def item(source, signature):
    assert source.count(signature) == 1, signature
    start = source.index(signature)
    begin = source.index('{', start)
    depth, end = 1, begin + 1
    while depth:
        depth += (source[end] == '{') - (source[end] == '}')
        end += 1
    return source[start:end]


def load_sources(mutation):
    files = {
        'application_compute.rs': APP_COMPUTE.read_text(),
        'compute_session.rs': COMPUTE_SESSION.read_text(),
    }
    for name, old, new in MUTATIONS.get(mutation, []):
        assert old in files[name], (mutation, name, old)
        files[name] = files[name].replace(old, new, 1)
    return files


def build_harness(files):
    app = files['application_compute.rs']
    sess = files['compute_session.rs']

    retire_fn = item(app, '    pub(crate) fn retire_recovered_application_compute(')
    retire_fn = retire_fn.replace('pub(crate) ', '')

    submit_fn = item(sess, '    pub(super) fn submit_application_compute(')
    unready_call = 'let unready = probe.compute_unready(pool, command.context_id, generation + 1)?;'
    retire_call = '.retire_recovered_application_compute(generation, command.context_id, unready.is_none())?;'

    has_unready = unready_call in submit_fn
    has_retire = retire_call in submit_fn
    ordered = has_unready and has_retire and submit_fn.index(unready_call) < submit_fn.index(retire_call)

    return (
        TEMPLATE
        .replace('@@RETIRE_FN@@', retire_fn)
        .replace('@@HAS_UNREADY@@', str(has_unready).lower())
        .replace('@@HAS_RETIRE@@', str(has_retire).lower())
        .replace('@@ORDERED@@', str(ordered).lower())
    )


TEMPLATE = r'''
type Error = i32;
type Result<T = ()> = core::result::Result<T, Error>;
const EIO: Error = -5;
const EINVAL: Error = -22;

#[derive(Default)]
struct ComputeRuntime {
    recovered_calls: u32,
}
impl ComputeRuntime {
    fn retire_recovered(&mut self) -> Result {
        self.recovered_calls += 1;
        Ok(())
    }
}

struct ApplicationCompute {
    guard: Option<u32>,
    aliases: Vec<u32>,
    aliases_vm_id: Option<u64>,
    aliases_pool_gen: u64,
    driver_preempt: Option<u32>,
    previous_pool: Option<u32>,
    previous_binding: Option<u32>,
    bound_context: u32,
    successful_retirement: bool,
    generation: u32,
    retired: bool,
}

struct G18FirmwareMemory {
    compute: ComputeRuntime,
    application_compute: Option<Box<ApplicationCompute>>,
}

impl G18FirmwareMemory {
@@RETIRE_FN@@
}

fn make_mem(gen: u32, bound_ctx: u32, prev_pool: bool) -> G18FirmwareMemory {
    G18FirmwareMemory {
        compute: ComputeRuntime::default(),
        application_compute: Some(Box::new(ApplicationCompute {
            guard: Some(1),
            aliases: vec![1, 2, 3],
            aliases_vm_id: Some(7),
            aliases_pool_gen: 2,
            driver_preempt: Some(9),
            previous_pool: prev_pool.then_some(42),
            previous_binding: prev_pool.then_some(43),
            bound_context: bound_ctx,
            successful_retirement: true,
            generation: gen,
            retired: false,
        })),
    }
}

fn main() {
    assert!(@@HAS_UNREADY@@, "compute_session must check probe.compute_unready before retiring recovered owner");
    assert!(@@HAS_RETIRE@@, "compute_session must pass (generation, context_id, unready.is_none()) to retire_recovered_application_compute");
    assert!(@@ORDERED@@, "probe.compute_unready must run before retire_recovered_application_compute");

    // Case 1: generation 1 recovery with verified binding updates bound_context from 0 -> 3
    // and keeps successful_retirement=true so the next client can replace the pool.
    let mut mem = make_mem(1, 0, false);
    mem.retire_recovered_application_compute(1, 3, true).unwrap();
    let job = mem.application_compute.as_ref().unwrap();
    assert!(job.retired);
    assert_eq!(job.bound_context, 3);
    assert!(job.successful_retirement);
    assert!(job.previous_pool.is_none());
    assert!(job.previous_binding.is_none());
    assert!(job.aliases.is_empty());
    assert!(job.driver_preempt.is_none());
    assert!(job.aliases_vm_id.is_none());
    assert_eq!(job.aliases_pool_gen, 0);
    assert!(job.guard.is_none());
    assert_eq!(mem.compute.recovered_calls, 1);

    // Case 2: context-switch + pool-replacement recovery with verified binding advances
    // bound_context (3 -> 4), releases previous_pool, and allows future pool replacement.
    let mut mem = make_mem(4, 3, true);
    mem.retire_recovered_application_compute(4, 4, true).unwrap();
    let job = mem.application_compute.as_ref().unwrap();
    assert!(job.retired);
    assert_eq!(job.bound_context, 4);
    assert!(job.successful_retirement);
    assert!(job.previous_pool.is_none());
    assert!(job.previous_binding.is_none());
    assert!(job.aliases.is_empty());

    // Case 3: unverified binding (unready=Some) keeps bound_context unchanged, sets
    // successful_retirement=false, retains previous_pool/previous_binding, and clears caches.
    let mut mem = make_mem(5, 3, true);
    mem.retire_recovered_application_compute(5, 4, false).unwrap();
    let job = mem.application_compute.as_ref().unwrap();
    assert!(job.retired);
    assert_eq!(job.bound_context, 3);
    assert!(!job.successful_retirement);
    assert_eq!(job.previous_pool, Some(42));
    assert_eq!(job.previous_binding, Some(43));
    assert!(job.aliases.is_empty());
    assert!(job.driver_preempt.is_none());
    assert!(job.guard.is_none());

    // Case 4: mismatched generation or already-retired owner returns EINVAL.
    assert_eq!(mem.retire_recovered_application_compute(5, 4, true), Err(EINVAL));
    let mut mem2 = make_mem(6, 3, false);
    assert_eq!(mem2.retire_recovered_application_compute(5, 3, true), Err(EINVAL));

    println!("ok: G18 post-recovery compute state contract verified");
}
'''


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--mutation', choices=sorted(MUTATIONS))
    args = parser.parse_args()

    src = build_harness(load_sources(args.mutation))
    with tempfile.TemporaryDirectory() as tmp:
        rs = Path(tmp) / 'harness.rs'
        exe = Path(tmp) / 'harness'
        rs.write_text(src)
        subprocess.run(['rustc', '--edition=2021', '-O', str(rs), '-o', str(exe)], check=True)
        res = subprocess.run([str(exe)])
        sys.exit(res.returncode)


if __name__ == '__main__':
    main()
