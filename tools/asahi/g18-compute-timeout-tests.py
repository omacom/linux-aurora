#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Host test: G18 per-queue compute watchdog allowance (DRM_ASAHI_FEATURE_COMPUTE_TIMEOUT).

Compiles the production `JOB_WATCHDOG_MS`, `compute_timeout_feature()`, and
`compute_timeout_allowance_ms()` from `drivers/gpu/drm/asahi/g18/` and checks
structural wiring across `drm.rs`, `boot/session.rs`, `boot/compute_session.rs`,
and `boot/recovery.rs`.

Verifies that:
- `G18DrmGpu::get_params()` advertises `DRM_ASAHI_FEATURE_COMPUTE_TIMEOUT` iff
  `admit_compute` is true;
- `compute_timeout_allowance_ms()` clamps requests to `compute_timeout_max_ms`
  and never drops below `JOB_WATCHDOG_MS` (10 s);
- `G18Queue::set_compute_timeout()` rejects disabled compute (`EINVAL`) and
  post-submission changes (`EBUSY`), and forwards the queue's allowance through
  `G18Job` -> `submit_compute` -> `submit_application_compute` ->
  `wait_job_with_timeout`;
- `wait_job_with_timeout` enforces `watchdog_ms` (floored at `JOB_WATCHDOG_MS`).

Each mutation breaks one invariant and must be killed by an assertion failure.
"""
import argparse
import re
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
ASAHI = ROOT / 'drivers/gpu/drm/asahi'
G18_DRM = ASAHI / 'g18/drm.rs'
G18_SESSION = ASAHI / 'g18/boot/session.rs'
G18_COMPUTE = ASAHI / 'g18/boot/compute_session.rs'
G18_RECOVERY = ASAHI / 'g18/boot/recovery.rs'
UAPI = ROOT / 'include/uapi/drm/asahi_drm.h'

REPORT_LINE = '        params.features |= compute_timeout_feature(self.config.admit_compute);'

MUTATIONS = {
    'drop-feature': [
        ('g18/drm.rs', REPORT_LINE + '\n', ''),
    ],
    'always-on': [
        ('g18/drm.rs',
         '    if admit_compute {\n        crate::file::DRM_ASAHI_FEATURE_COMPUTE_TIMEOUT',
         '    if true {\n        crate::file::DRM_ASAHI_FEATURE_COMPUTE_TIMEOUT'),
    ],
    'drop-floor': [
        ('g18/drm.rs',
         '    if clamped > floor { clamped } else { floor }',
         '    clamped'),
    ],
    'drop-ceiling': [
        ('g18/drm.rs',
         '    let clamped = if requested_ms < maximum_ms { requested_ms } else { maximum_ms };',
         '    let clamped = requested_ms;'),
    ],
    'drop-admit-gate': [
        ('g18/drm.rs',
         '        if !self.config.admit_compute {\n            return Err(EINVAL);\n        }\n',
         ''),
    ],
    'drop-busy-gate': [
        ('g18/drm.rs',
         '        if self.last != 0 {\n            return Err(EBUSY);\n        }\n',
         ''),
    ],
    'drop-wait-timeout': [
        ('g18/boot/recovery.rs',
         '            } else if ms >= watchdog_ms {',
         '            } else if ms >= JOB_WATCHDOG_MS {'),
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
        'g18/drm.rs': G18_DRM.read_text(),
        'g18/boot/session.rs': G18_SESSION.read_text(),
        'g18/boot/compute_session.rs': G18_COMPUTE.read_text(),
        'g18/boot/recovery.rs': G18_RECOVERY.read_text(),
        'uapi': UAPI.read_text(),
    }
    for name, old, new in MUTATIONS.get(mutation, []):
        assert old in files[name], (mutation, name, old)
        files[name] = files[name].replace(old, new, 1)
    return files


def build_harness(files):
    uapi = files['uapi']
    m = re.search(r'#define\s+DRM_ASAHI_FEATURE_COMPUTE_TIMEOUT\s+\(\(1ULL\)\s*<<\s*(\d+)\)', uapi)
    assert m, 'DRM_ASAHI_FEATURE_COMPUTE_TIMEOUT missing from UAPI header'
    bit = int(m.group(1))

    drm = files['g18/drm.rs']
    session = files['g18/boot/session.rs']
    compute = files['g18/boot/compute_session.rs']
    recovery = files['g18/boot/recovery.rs']

    m_wd = re.search(r'pub\(crate\)\s+const\s+JOB_WATCHDOG_MS:\s*u32\s*=\s*([0-9_]+);', recovery)
    assert m_wd, 'JOB_WATCHDOG_MS missing from g18/boot/recovery.rs'
    watchdog_const = f'const JOB_WATCHDOG_MS: u32 = {m_wd.group(1)};'

    feature_fn = item(drm, 'pub(crate) const fn compute_timeout_feature(')
    feature_fn = feature_fn.replace('pub(crate) ', '').replace(
        'crate::file::DRM_ASAHI_FEATURE_COMPUTE_TIMEOUT', 'DRM_ASAHI_FEATURE_COMPUTE_TIMEOUT'
    )
    allowance_fn = item(drm, 'pub(crate) const fn compute_timeout_allowance_ms(')
    allowance_fn = allowance_fn.replace('pub(crate) ', '').replace(
        'crate::g18::boot::JOB_WATCHDOG_MS', 'JOB_WATCHDOG_MS'
    )

    get_params = item(drm, '    fn get_params(&self, params: &mut uapi::drm_asahi_params_global)')
    set_timeout = item(drm, '    fn set_compute_timeout(&mut self, requested_ms: u32)')
    execute_fn = item(drm, '    fn execute(&mut self)')
    session_submit = item(session, '    fn submit_compute(')
    compute_submit = item(compute, '    pub(super) fn submit_application_compute(')
    wait_fn = item(recovery, '    pub(super) fn wait_job_with_timeout<F>(')

    checks = [
        (REPORT_LINE in get_params, 'get_params must report compute_timeout_feature'),
        ('if !self.config.admit_compute' in set_timeout, 'set_compute_timeout must gate on admit_compute'),
        ('if self.last != 0' in set_timeout, 'set_compute_timeout must reject post-submit changes with EBUSY'),
        ('compute_timeout_allowance_ms(requested_ms, maximum)' in set_timeout, 'set_compute_timeout must clamp allowance'),
        ('self.runtime.submit_compute(vm, &command, self.compute_timeout_ms)' in execute_fn, 'G18Job::execute must pass compute_timeout_ms'),
        ('session.submit_application_compute(vm,command,timeout_ms)' in session_submit, 'ApplicationOwner::submit_compute must forward timeout_ms'),
        ('self.wait_job_with_timeout("application compute completion", timeout_ms,' in compute_submit, 'submit_application_compute must pass timeout_ms to wait_job_with_timeout'),
        ('let watchdog_ms = watchdog_ms.max(JOB_WATCHDOG_MS);' in wait_fn, 'wait_job_with_timeout must floor at JOB_WATCHDOG_MS'),
        ('} else if ms >= watchdog_ms {' in wait_fn, 'wait_job_with_timeout must enforce watchdog_ms'),
    ]
    check_stmts = '\n'.join(
        f'    assert!({str(ok).lower()}, "{msg}");' for ok, msg in checks
    )

    return TEMPLATE.format(
        bit=bit,
        watchdog_const=watchdog_const,
        feature_fn=feature_fn,
        allowance_fn=allowance_fn,
        check_stmts=check_stmts,
    )


TEMPLATE = r'''
const DRM_ASAHI_FEATURE_COMPUTE_TIMEOUT: u64 = 1u64 << {bit};
{watchdog_const}

{feature_fn}

{allowance_fn}

fn main() {{
{check_stmts}

    assert_eq!(DRM_ASAHI_FEATURE_COMPUTE_TIMEOUT, 1u64 << 36);
    assert_eq!(JOB_WATCHDOG_MS, 10_000);

    // Feature bit advertised iff admit_compute is enabled.
    assert_eq!(compute_timeout_feature(true), DRM_ASAHI_FEATURE_COMPUTE_TIMEOUT);
    assert_eq!(compute_timeout_feature(false), 0);

    // Clamping: floor at JOB_WATCHDOG_MS, ceiling at compute_timeout_max_ms.
    assert_eq!(compute_timeout_allowance_ms(1, 30_000), JOB_WATCHDOG_MS);
    assert_eq!(compute_timeout_allowance_ms(9_999, 30_000), JOB_WATCHDOG_MS);
    assert_eq!(compute_timeout_allowance_ms(10_000, 30_000), 10_000);
    assert_eq!(compute_timeout_allowance_ms(20_000, 30_000), 20_000);
    assert_eq!(compute_timeout_allowance_ms(30_000, 30_000), 30_000);
    assert_eq!(compute_timeout_allowance_ms(60_000, 30_000), 30_000);
    assert_eq!(compute_timeout_allowance_ms(25_000, 5_000), JOB_WATCHDOG_MS);
    assert_eq!(compute_timeout_allowance_ms(u32::MAX, 30_000), 30_000);

    println!("ok: G18 compute timeout contract verified");
}}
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
