#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Host test: G18 per-client syncobj wait hint wiring (`G18DrmGpu::client_wait_hint`).

Extracts `client_wait_hint` (if implemented) from `impl gpu::Gpu for G18DrmGpu`
in `drivers/gpu/drm/asahi/g18/drm.rs` and compiles it together with the
production `WaitHint` state machine from `drivers/gpu/drm/asahi/wait_hint.rs`
under host `rustc`.

Verifies that:
- `G18DrmGpu` overrides `gpu::Gpu::client_wait_hint()` and delegates to
  `client.after_submit()` rather than inheriting the default `None`;
- `G18DrmGpu` does not install a device-wide `syncobj_wait_hint()`;
- Back-to-back submissions arm the per-client hint on the 8th submit, cap at
  the smallest CPU capacity (matching T8152 E-core capacity), linger for 8 ms,
  and never arm for paced 60/120 Hz clients.

Each mutation breaks one invariant and must be killed by a Rust assertion panic.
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
WAIT_HINT = ASAHI / 'wait_hint.rs'

METHOD_BLOCK = (
    '    fn client_wait_hint(&self, client: &crate::wait_hint::WaitHint) -> Option<(u32, u32)> {\n'
    '        client.after_submit()\n'
    '    }\n'
)

MUTATIONS = {
    'drop-client-wait-hint': [
        ('g18/drm.rs', METHOD_BLOCK, ''),
    ],
    'return-none': [
        ('g18/drm.rs',
         '    fn client_wait_hint(&self, client: &crate::wait_hint::WaitHint) -> Option<(u32, u32)> {\n'
         '        client.after_submit()\n'
         '    }\n',
         '    fn client_wait_hint(&self, _client: &crate::wait_hint::WaitHint) -> Option<(u32, u32)> {\n'
         '        None\n'
         '    }\n'),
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
        'wait_hint.rs': WAIT_HINT.read_text(),
    }
    for name, old, new in MUTATIONS.get(mutation, []):
        assert old in files[name], (mutation, name, old)
        files[name] = files[name].replace(old, new, 1)
    return files


def extract_client_wait_hint(gpu_impl):
    if 'fn client_wait_hint(' not in gpu_impl:
        return ''
    return item(gpu_impl, 'fn client_wait_hint(')


def build_harness(files):
    gpu_impl = item(files['g18/drm.rs'], 'impl gpu::Gpu for G18DrmGpu')
    override = extract_client_wait_hint(gpu_impl).replace('crate::wait_hint::', 'wait_hint::')
    has_device_hint = 'fn syncobj_wait_hint(' in gpu_impl

    # Strip kernel-only imports and #[cfg(not(test))] blocks so host rustc runs
    # WaitHint::note_submit with a controllable monotonic clock & capacity.
    wh_src = files['wait_hint.rs']
    wh_src = wh_src.split('#[cfg(test)]')[0]
    wh_src = re.sub(r'#\[cfg\(not\(test\)\)\]\s*use kernel::[^;]+;\n', '', wh_src)
    wh_src = re.sub(r'#\[cfg\(not\(test\)\)\]\s*extern "C" \{[^}]*\}\n', '', wh_src)
    wh_src = re.sub(
        r'#\[cfg\(not\(test\)\)\]\s*pub\(crate\) fn after_submit\(&self\) -> Option<\(u32, u32\)> \{[\s\S]*?\n    \}\n',
        '''    pub(crate) fn after_submit(&self) -> Option<(u32, u32)> {
        let now = crate::MOCK_NOW_NS.load(Ordering::Relaxed);
        let cap = crate::MOCK_MIN_CAP.load(Ordering::Relaxed);
        self.note_submit(now, cap)
    }
''',
        wh_src,
    )

    return f'''#![allow(dead_code, unused_variables)]
use std::sync::atomic::{{AtomicU32, AtomicU64, Ordering}};

pub(crate) static MOCK_NOW_NS: AtomicU64 = AtomicU64::new(0);
pub(crate) static MOCK_MIN_CAP: AtomicU32 = AtomicU32::new(628);

mod wait_hint {{
{wh_src}
}}

trait Gpu {{
    fn client_wait_hint(&self, _client: &wait_hint::WaitHint) -> Option<(u32, u32)> {{
        None
    }}
}}

struct G18DrmGpu;

impl Gpu for G18DrmGpu {{
{override}
}}

fn main() {{
    const HAS_DEVICE_HINT: bool = {'true' if has_device_hint else 'false'};
    assert!(!HAS_DEVICE_HINT, "G18DrmGpu must use per-client client_wait_hint, not device-wide syncobj_wait_hint");

    let gpu = G18DrmGpu;
    let client = wait_hint::WaitHint::new();
    const MS: u64 = 1_000_000;

    // 7 back-to-back submits do not arm yet; the 8th arms with UTIL_MIN (512 <= 628).
    for i in 0..7u64 {{
        MOCK_NOW_NS.store(1 + i * MS, Ordering::Relaxed);
        assert_eq!(gpu.client_wait_hint(&client), None);
    }}
    MOCK_NOW_NS.store(1 + 7 * MS, Ordering::Relaxed);
    assert_eq!(gpu.client_wait_hint(&client), Some((512, 8)));

    // Smaller E-core capacity caps the hint below 512.
    MOCK_MIN_CAP.store(456, Ordering::Relaxed);
    MOCK_NOW_NS.store(1 + 8 * MS, Ordering::Relaxed);
    assert_eq!(gpu.client_wait_hint(&client), Some((456, 8)));

    // A paced 60 Hz client never arms the hint.
    let paced = wait_hint::WaitHint::new();
    for i in 0..64u64 {{
        MOCK_NOW_NS.store(1 + i * 16_667_000, Ordering::Relaxed);
        assert_eq!(gpu.client_wait_hint(&paced), None);
    }}

    println!("ok: G18 per-client syncobj wait hint verified");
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
