#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Host test: G18 GET_PARAMS advertises DRM_ASAHI_FEATURE_G18_COMPUTE_RESOURCES
exactly where the G18 backend admits DRM_ASAHI_COMPUTE_G18_RESOURCES.

Compiles the production `compute_resources_feature()` from
`drivers/gpu/drm/asahi/g18/drm.rs`, every `DRM_ASAHI_FEATURE_*` bit from
`include/uapi/drm/asahi_drm.h`, and the production `UapiComputeCommand::parse()`
from `drivers/gpu/drm/asahi/g18/uapi/command.rs`. It verifies that:
- `DRM_ASAHI_FEATURE_G18_COMPUTE_RESOURCES` is defined in the UAPI header at
  bit 52 and is distinct from every other `DRM_ASAHI_FEATURE_*` bit;
- `G18DrmGpu::get_params()` reports the bit when `admit_compute` is true and
  omits it when `admit_compute` is false;
- no other `gpu::Gpu` backend (G13, G14, G15, G16, G17, M5) nor `file.rs`
  reports `DRM_ASAHI_FEATURE_G18_COMPUTE_RESOURCES`;
- `UapiComputeCommand::parse()` accepts the 264-byte flagged payload and
  extracts all 16 resource words, rejects truncated flagged payloads with
  `PayloadTruncated`, accepts unflagged plain compute payloads (128 or 200
  bytes) with zero resources, and rejects unflagged payloads carrying nonzero
  suffix bytes with `PayloadTail`.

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
G18_CMD = ASAHI / 'g18/uapi/command.rs'
UAPI = ROOT / 'include/uapi/drm/asahi_drm.h'

FEATURE_NAME = 'DRM_ASAHI_FEATURE_G18_COMPUTE_RESOURCES'
REPORT_LINE = '        params.features |= compute_resources_feature(self.config.admit_compute);'

MUTATIONS = {
    'drop-g18': [
        ('g18/drm.rs', REPORT_LINE + '\n', ''),
    ],
    'always-on': [
        ('g18/drm.rs', '    if admit_compute {\n        uapi::DRM_ASAHI_FEATURE_G18_COMPUTE_RESOURCES as u64',
         '    if true {\n        uapi::DRM_ASAHI_FEATURE_G18_COMPUTE_RESOURCES as u64'),
    ],
    'report-g17': [
        ('g17/mod.rs',
         '    fn get_params(&self, params: &mut uapi::drm_asahi_params_global) -> Result {\n',
         '    fn get_params(&self, params: &mut uapi::drm_asahi_params_global) -> Result {\n'
         '        params.features |= uapi::DRM_ASAHI_FEATURE_G18_COMPUTE_RESOURCES as u64;\n'),
    ],
    'colliding-bit': [
        ('uapi', '#define DRM_ASAHI_FEATURE_G18_COMPUTE_RESOURCES ((1ULL) << 52)',
         '#define DRM_ASAHI_FEATURE_G18_COMPUTE_RESOURCES ((1ULL) << 51)'),
    ],
    'drop-parse-flag': [
        ('g18/uapi/command.rs',
         'let has_resources = raw.len() >= 4 && get_u32(raw, 0) & COMPUTE_G18_RESOURCES != 0;',
         'let has_resources = false;'),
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
        'uapi': UAPI.read_text(),
        'file.rs': (ASAHI / 'file.rs').read_text(),
        'g18/uapi/command.rs': G18_CMD.read_text(),
    }
    for path in sorted(ASAHI.rglob('*.rs')):
        rel = str(path.relative_to(ASAHI))
        text = path.read_text()
        if 'fn get_params(&self, params: &mut uapi::drm_asahi_params_global)' in text:
            files[rel] = text
    for name, old, new in MUTATIONS.get(mutation, []):
        assert name in files, (mutation, name)
        assert files[name].count(old) == 1, (mutation, name, old)
        files[name] = files[name].replace(old, new)
    return files


def build_harness(files):
    uapi = files['uapi']
    drm = files['g18/drm.rs']
    cmd = files['g18/uapi/command.rs']

    bits = re.findall(r'^\s*(DRM_ASAHI_FEATURE_\w+)\s*=\s*\(1U?L{0,2}\)\s*<<\s*(\d+),', uapi, re.M)
    bits += re.findall(r'^#define\s+(DRM_ASAHI_FEATURE_\w+)\s+\(\(1ULL\)\s*<<\s*(\d+)\)', uapi, re.M)
    names = [name for name, _ in bits]
    uapi_mod = '\n'.join(f'    pub const {name}: u64 = 1 << {bit};' for name, bit in bits)
    table = ',\n'.join(f'    ("{name}", 1u64 << {bit})' for name, bit in bits)

    feature_fn = item(drm, 'pub(crate) const fn compute_resources_feature(').replace('pub(crate) ', '')
    g18_get_params = item(drm, 'fn get_params(&self, params: &mut uapi::drm_asahi_params_global)')
    g18_admit_compute = item(drm, 'fn admit_compute(')

    non_g18_reports = []
    for rel, text in sorted(files.items()):
        if rel in ('uapi', 'g18/drm.rs', 'g18/uapi/command.rs'):
            continue
        if FEATURE_NAME in text:
            non_g18_reports.append(rel)

    structure = {
        'the UAPI header defines DRM_ASAHI_FEATURE_G18_COMPUTE_RESOURCES': FEATURE_NAME in names,
        'G18DrmGpu::get_params() wires compute_resources_feature(self.config.admit_compute)':
            REPORT_LINE.strip() in g18_get_params,
        'G18DrmGpu::admit_compute() gates compute on self.config.admit_compute':
            'if !self.config.admit_compute' in g18_admit_compute,
        'G18DrmGpu::admit_compute() accepts COMPUTE_G18_RESOURCES':
            'g17_uapi::COMPUTE_G18_RESOURCES' in g18_admit_compute,
        'no non-G18 backend or file.rs reports DRM_ASAHI_FEATURE_G18_COMPUTE_RESOURCES':
            len(non_g18_reports) == 0,
    }
    checks = '\n'.join(
        f'    assert!({str(ok).lower()}, "structure: {desc} (non_g18={non_g18_reports!r})");'
        for desc, ok in structure.items()
    )

    parse_consts = '\n'.join([
        re.search(r'pub\(crate\) const UAPI_COMPUTE_SIZE: usize = \d+;', cmd).group(0),
        re.search(r'const COMPUTE_TIMESTAMP_COPIES:[^;]+;', cmd).group(0),
        re.search(r'const COMPUTE_SCS_LAYOUT:[^;]+;', cmd).group(0),
        re.search(r'const COMPUTE_PRIOR_VDM:[^;]+;', cmd).group(0),
        re.search(r'const COMPUTE_PRIOR_CDM:[^;]+;', cmd).group(0),
        re.search(r'const COMPUTE_UNSUPPORTED:[^;]+;', cmd).group(0),
        re.search(r'pub\(crate\) const UAPI_G18_COMPUTE_SIZE: usize = [^;]+;', cmd).group(0),
        re.search(r'pub\(crate\) const COMPUTE_G18_RESOURCES: u32 = [^;]+;', cmd).group(0),
        '#[derive(Debug, Copy, Clone, PartialEq, Eq)]\n' + item(cmd, 'struct UapiHelperProgram {'),
        '#[derive(Debug, Copy, Clone, PartialEq, Eq)]\n' + item(cmd, 'struct UapiTimestamp {'),
        '#[derive(Debug, Copy, Clone, PartialEq, Eq)]\n' + item(cmd, 'struct UapiTimestamps {'),
        '#[derive(Debug, Copy, Clone, PartialEq, Eq)]\n' + item(cmd, 'pub(crate) struct UapiComputeCommand {'),
        item(cmd, 'fn get_u32('),
        item(cmd, 'fn get_u64('),
        item(cmd, 'fn padded_payload<'),
        item(cmd, 'fn helper('),
        item(cmd, 'fn timestamps('),
        item(cmd, 'impl UapiComputeCommand {'),
    ]).replace('pub(crate) ', '')

    return (
        TEMPLATE
        .replace('@@UAPI@@', uapi_mod)
        .replace('@@TABLE@@', table)
        .replace('@@FEATURE_FN@@', feature_fn)
        .replace('@@PARSE@@', parse_consts)
        .replace('@@STRUCTURE@@', checks)
    )


TEMPLATE = r'''
#![allow(dead_code)]

mod uapi {
@@UAPI@@
}

const FEATURES: &[(&str, u64)] = &[
@@TABLE@@
];

@@FEATURE_FN@@

#[derive(Debug, Copy, Clone, PartialEq, Eq)]
enum UapiTranslateError {
    PayloadTruncated,
    PayloadTail,
}

@@PARSE@@

fn put_u32(buf: &mut [u8], off: usize, val: u32) {
    buf[off..off + 4].copy_from_slice(&val.to_le_bytes());
}

fn put_u64(buf: &mut [u8], off: usize, val: u64) {
    buf[off..off + 8].copy_from_slice(&val.to_le_bytes());
}

fn main() {
@@STRUCTURE@@

    // Bit 52 is defined and distinct from every other DRM_ASAHI_FEATURE_* bit.
    assert_eq!(uapi::DRM_ASAHI_FEATURE_G18_COMPUTE_RESOURCES, 1u64 << 52,
               "DRM_ASAHI_FEATURE_G18_COMPUTE_RESOURCES must be bit 52");
    for (name, val) in FEATURES {
        if *name != "DRM_ASAHI_FEATURE_G18_COMPUTE_RESOURCES" {
            assert_ne!(*val, uapi::DRM_ASAHI_FEATURE_G18_COMPUTE_RESOURCES,
                       "feature bit collides with {}", name);
        }
    }

    // G18DrmGpu advertises the bit iff admit_compute is enabled.
    assert_eq!(compute_resources_feature(true),
               uapi::DRM_ASAHI_FEATURE_G18_COMPUTE_RESOURCES,
               "G18 must advertise DRM_ASAHI_FEATURE_G18_COMPUTE_RESOURCES when compute is admitted");
    assert_eq!(compute_resources_feature(false), 0,
               "G18 must not advertise DRM_ASAHI_FEATURE_G18_COMPUTE_RESOURCES when compute is disabled");

    // UapiComputeCommand::parse() accepts 264-byte flagged payload with all 16 words.
    assert_eq!(UAPI_COMPUTE_SIZE, 200);
    assert_eq!(UAPI_G18_COMPUTE_SIZE, 264);
    assert_eq!(COMPUTE_G18_RESOURCES, 1u32 << 19);

    let mut flagged = [0u8; UAPI_G18_COMPUTE_SIZE];
    put_u32(&mut flagged, 0, COMPUTE_G18_RESOURCES);
    put_u64(&mut flagged, 8, 0x10000);
    put_u64(&mut flagged, 16, 0x10040);
    for i in 0..16usize {
        put_u32(&mut flagged, UAPI_COMPUTE_SIZE + i * 4, (i as u32) + 1);
    }
    let parsed = UapiComputeCommand::parse(&flagged).expect("264-byte flagged payload must parse");
    assert_eq!(parsed.flags, COMPUTE_G18_RESOURCES);
    for i in 0..16usize {
        assert_eq!(parsed.g18_resources[i], (i as u32) + 1, "resource word {} mismatch", i);
    }

    // Truncated flagged payload (< 264 bytes) is rejected with PayloadTruncated.
    assert_eq!(UapiComputeCommand::parse(&flagged[..UAPI_COMPUTE_SIZE]),
               Err(UapiTranslateError::PayloadTruncated),
               "flagged payload shorter than 264 bytes must fail with PayloadTruncated");

    // Plain unflagged 128-byte and 200-byte payloads parse cleanly with zero resources.
    let mut plain = [0u8; UAPI_COMPUTE_SIZE];
    put_u64(&mut plain, 8, 0x10000);
    put_u64(&mut plain, 16, 0x10040);
    let parsed_plain_128 = UapiComputeCommand::parse(&plain[..128])
        .expect("plain 128-byte compute payload must parse");
    assert_eq!(parsed_plain_128.flags, 0);
    assert_eq!(parsed_plain_128.g18_resources, [0u32; 16]);
    let parsed_plain_200 = UapiComputeCommand::parse(&plain)
        .expect("plain 200-byte compute payload must parse");
    assert_eq!(parsed_plain_200.flags, 0);
    assert_eq!(parsed_plain_200.g18_resources, [0u32; 16]);

    // Unflagged 264-byte payload carrying nonzero suffix bytes fails with PayloadTail.
    let mut bad_tail = flagged;
    put_u32(&mut bad_tail, 0, 0);
    assert_eq!(UapiComputeCommand::parse(&bad_tail),
               Err(UapiTranslateError::PayloadTail),
               "unflagged payload with nonzero suffix must fail with PayloadTail");

    println!("ok: DRM_ASAHI_FEATURE_G18_COMPUTE_RESOURCES contract verified");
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
