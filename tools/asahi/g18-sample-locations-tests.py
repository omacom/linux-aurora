#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Host test: G18 GET_PARAMS advertises DRM_ASAHI_FEATURE_G18_SAMPLE_LOCATIONS
and G18 render admission accepts custom packed sample positions within each
sample count's byte mask (0xff for 1x, 0xffff for 2x, 0xffffffff for 4x) while
rejecting nonzero upper bits.

Compiles production `sample_locations_feature()` from `g18/drm.rs`, every
`DRM_ASAHI_FEATURE_*` bit from `include/uapi/drm/asahi_drm.h`, production
`g18_msaa2()`, `g18_msaa4()`, `g18_multisample()`, and `validate()` from
`g18/fw/render.rs`, and `is_multisample_command()` from
`g18/uapi/application.rs`.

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
G18_RENDER = ASAHI / 'g18/fw/render.rs'
G18_APP = ASAHI / 'g18/uapi/application.rs'
UAPI = ROOT / 'include/uapi/drm/asahi_drm.h'

FEATURE_NAME = 'DRM_ASAHI_FEATURE_G18_SAMPLE_LOCATIONS'
REPORT_LINE = '        params.features |= sample_locations_feature(self.config.admit_msaa4);'

MUTATIONS = {
    'drop-g18': [
        ('g18/drm.rs', REPORT_LINE + '\n', ''),
    ],
    'always-on': [
        ('g18/drm.rs',
         '    if admit_msaa4 {\n        uapi::DRM_ASAHI_FEATURE_G18_SAMPLE_LOCATIONS as u64',
         '    if true {\n        uapi::DRM_ASAHI_FEATURE_G18_SAMPLE_LOCATIONS as u64'),
    ],
    'report-g17': [
        ('g17/mod.rs',
         '    fn get_params(&self, params: &mut uapi::drm_asahi_params_global) -> Result {\n',
         '    fn get_params(&self, params: &mut uapi::drm_asahi_params_global) -> Result {\n'
         '        params.features |= uapi::DRM_ASAHI_FEATURE_G18_SAMPLE_LOCATIONS as u64;\n'),
    ],
    'colliding-bit': [
        ('uapi', '#define DRM_ASAHI_FEATURE_G18_SAMPLE_LOCATIONS ((1ULL) << 54)',
         '#define DRM_ASAHI_FEATURE_G18_SAMPLE_LOCATIONS ((1ULL) << 53)'),
    ],
    'reject-1x-custom': [
        ('g18/fw/render.rs',
         '|| p.multisample_control & !G18_MULTISAMPLE_CONTROL_1X_MASK != 0))',
         '|| p.multisample_control != 0x88))'),
    ],
    'allow-1x-overflow': [
        ('g18/fw/render.rs',
         'pub(crate) const G18_MULTISAMPLE_CONTROL_1X_MASK: u64 = 0xff;',
         'pub(crate) const G18_MULTISAMPLE_CONTROL_1X_MASK: u64 = 0x1ff;'),
    ],
    'allow-2x-overflow': [
        ('g18/fw/render.rs',
         'pub(crate) const G18_MULTISAMPLE_CONTROL_2X_MASK: u64 = 0xffff;',
         'pub(crate) const G18_MULTISAMPLE_CONTROL_2X_MASK: u64 = 0x1_ffff;'),
    ],
    'allow-4x-overflow': [
        ('g18/fw/render.rs',
         'pub(crate) const G18_MULTISAMPLE_CONTROL_4X_MASK: u64 = 0xffff_ffff;',
         'pub(crate) const G18_MULTISAMPLE_CONTROL_4X_MASK: u64 = 0x1_ffff_ffff;'),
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
        'g18/fw/render.rs': G18_RENDER.read_text(),
        'g18/uapi/application.rs': G18_APP.read_text(),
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
    render = files['g18/fw/render.rs']
    app = files['g18/uapi/application.rs']

    bits = re.findall(r'^\s*(DRM_ASAHI_FEATURE_\w+)\s*=\s*\(1U?L{0,2}\)\s*<<\s*(\d+),', uapi, re.M)
    bits += re.findall(r'^#define\s+(DRM_ASAHI_FEATURE_\w+)\s+\(\(1ULL\)\s*<<\s*(\d+)\)', uapi, re.M)
    names = [name for name, _ in bits]
    uapi_mod = '\n'.join(f'    pub const {name}: u64 = 1 << {bit};' for name, bit in bits)
    table = ',\n'.join(f'    ("{name}", 1u64 << {bit})' for name, bit in bits)

    feature_fn = item(drm, 'pub(crate) const fn sample_locations_feature(').replace('pub(crate) ', '')
    g18_get_params = item(drm, 'fn get_params(&self, params: &mut uapi::drm_asahi_params_global)')
    app_admit = item(app, 'fn admit_envelope(')

    non_g18_reports = []
    for rel, text in sorted(files.items()):
        if rel in ('uapi', 'g18/drm.rs', 'g18/fw/render.rs', 'g18/uapi/application.rs'):
            continue
        if FEATURE_NAME in text:
            non_g18_reports.append(rel)

    structure = {
        'the UAPI header defines DRM_ASAHI_FEATURE_G18_SAMPLE_LOCATIONS': FEATURE_NAME in names,
        'G18DrmGpu::get_params() wires sample_locations_feature(self.config.admit_msaa4)':
            REPORT_LINE.strip() in g18_get_params,
        'admit_envelope() validates 1x multisample_control via G18_MULTISAMPLE_CONTROL_1X_MASK':
            'command.multisample_control & !g18_render::G18_MULTISAMPLE_CONTROL_1X_MASK != 0' in app_admit,
        'no non-G18 backend or file.rs reports DRM_ASAHI_FEATURE_G18_SAMPLE_LOCATIONS':
            len(non_g18_reports) == 0,
    }
    checks = '\n'.join(
        f'    assert!({str(ok).lower()}, "structure: {desc} (non_g18={non_g18_reports!r})");'
        for desc, ok in structure.items()
    )

    render_consts = '\n'.join([
        re.search(r'pub\(crate\) const G18_MSAA4_UTILE:[^;]+;', render).group(0),
        re.search(r'pub\(crate\) const G18_MSAA4_UTILE_CONFIG:[^;]+;', render).group(0),
        re.search(r'pub\(crate\) const G18_MULTISAMPLE_CONTROL_1X_MASK:[^;]+;', render).group(0),
        re.search(r'pub\(crate\) const G18_MULTISAMPLE_CONTROL_2X_MASK:[^;]+;', render).group(0),
        re.search(r'pub\(crate\) const G18_MULTISAMPLE_CONTROL_4X_MASK:[^;]+;', render).group(0),
        re.search(r'pub\(crate\) const G18_MSAA4_SAMPLE_SIZE:[^;]+;', render).group(0),
        re.search(r'pub\(crate\) const G18_MSAA_WIDE_SAMPLE_SIZE:[^;]+;', render).group(0),
        re.search(r'pub\(crate\) const G18_MSAA_MRT_SAMPLE_SIZE:[^;]+;', render).group(0),
        re.search(r'pub\(crate\) const G18_MSAA2_UTILE:[^;]+;', render).group(0),
        re.search(r'pub\(crate\) const G18_MSAA2_UTILE_CONFIG:[^;]+;', render).group(0),
        item(render, 'pub(crate) fn g18_msaa2('),
        item(render, 'pub(crate) fn g18_multisample('),
        item(render, 'pub(crate) fn g18_msaa4('),
        item(render, 'fn validate('),
    ]).replace('pub(crate) ', 'pub ')

    is_msaa_fn = item(app, 'fn is_multisample_command(')

    return (
        TEMPLATE
        .replace('@@UAPI@@', uapi_mod)
        .replace('@@TABLE@@', table)
        .replace('@@FEATURE_FN@@', feature_fn)
        .replace('@@RENDER@@', render_consts)
        .replace('@@IS_MSAA@@', is_msaa_fn)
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

mod g17_uapi {
    #[derive(Default)]
    pub struct UapiZlsBuffer {
        pub base: u64,
        pub compression_base: u64,
    }
    #[derive(Default)]
    pub struct UapiRenderCommand {
        pub samples: u8,
        pub utile_width: u8,
        pub utile_height: u8,
        pub multisample_control: u64,
        pub sample_size: u8,
        pub layers: u16,
        pub depth: UapiZlsBuffer,
        pub stencil: UapiZlsBuffer,
    }
}

mod g18_render {
    #[derive(Debug, PartialEq, Eq)]
    pub enum G18RenderError {
        UnsupportedGeometry,
        UnsupportedFeature,
    }
    #[derive(Default)]
    pub struct G17pRenderParameters {
        pub width: u32,
        pub height: u32,
        pub layers: u16,
        pub samples: u8,
        pub utile_width: u8,
        pub utile_height: u8,
        pub utile_config: u64,
        pub multisample_control: u64,
        pub sampler_count: u32,
        pub sampler_array: u64,
        pub occlusion_query_base: u64,
        pub ta_timestamp_start: u64,
        pub ta_timestamp_end: u64,
        pub fragment_timestamp_start: u64,
        pub fragment_timestamp_end: u64,
        pub absolute_pointers: bool,
        pub native_ta_registers: u64,
        pub bg_resource_prefix: u64,
        pub stencil_aux_buffer: u64,
        pub stencil_stride: u64,
        pub stencil_aux_stride: u64,
        pub stencil_clear_value: u64,
    }
@@RENDER@@
    pub fn check_validate(p: &G17pRenderParameters) -> Result<(), G18RenderError> {
        validate(p)
    }
}

@@IS_MSAA@@

fn base_render_params() -> g18_render::G17pRenderParameters {
    g18_render::G17pRenderParameters {
        width: 64,
        height: 64,
        layers: 1,
        samples: 1,
        utile_width: 32,
        utile_height: 32,
        utile_config: 0xa000,
        multisample_control: 0x88,
        ..Default::default()
    }
}

fn base_uapi_cmd(samples: u8, utile: (u8, u8), ms_ctrl: u64) -> g17_uapi::UapiRenderCommand {
    g17_uapi::UapiRenderCommand {
        samples,
        utile_width: utile.0,
        utile_height: utile.1,
        multisample_control: ms_ctrl,
        sample_size: g18_render::G18_MSAA4_SAMPLE_SIZE,
        layers: 1,
        ..Default::default()
    }
}

fn main() {
@@STRUCTURE@@

    assert_eq!(uapi::DRM_ASAHI_FEATURE_G18_SAMPLE_LOCATIONS, 1u64 << 54,
               "DRM_ASAHI_FEATURE_G18_SAMPLE_LOCATIONS must be bit 54");
    for (name, val) in FEATURES {
        if *name != "DRM_ASAHI_FEATURE_G18_SAMPLE_LOCATIONS" {
            assert_ne!(*val, uapi::DRM_ASAHI_FEATURE_G18_SAMPLE_LOCATIONS,
                       "feature bit collides with {}", name);
        }
    }

    assert_eq!(sample_locations_feature(true), uapi::DRM_ASAHI_FEATURE_G18_SAMPLE_LOCATIONS);
    assert_eq!(sample_locations_feature(false), 0);

    // 1x: accept any packed 8-bit (x, y) nibble pair, reject upper bits.
    for ms in [0x00u64, 0x12, 0x88, 0xff] {
        let mut p = base_render_params();
        p.multisample_control = ms;
        assert_eq!(g18_render::check_validate(&p), Ok(()), "1x ms={:#x}", ms);
        assert!(!g18_render::g18_multisample(&p));
    }
    for bad in [0x100u64, 0x44cc, 0xeaa2_6e26, u64::MAX] {
        let mut p = base_render_params();
        p.multisample_control = bad;
        assert_eq!(g18_render::check_validate(&p),
                   Err(g18_render::G18RenderError::UnsupportedGeometry),
                   "1x bad ms={:#x}", bad);
    }

    // 2x: accept any packed 16-bit positions, reject upper bits.
    for ms in [0x0000u64, 0x1234, 0x44cc, 0xffff] {
        let mut p = base_render_params();
        p.utile_config = g18_render::G18_MSAA2_UTILE_CONFIG;
        p.multisample_control = ms;
        assert!(g18_render::g18_msaa2(&p), "2x ms={:#x}", ms);
        assert_eq!(g18_render::check_validate(&p), Ok(()), "2x validate ms={:#x}", ms);
        assert!(is_multisample_command(&base_uapi_cmd(2, g18_render::G18_MSAA2_UTILE, ms)));
    }
    for bad in [0x1_0000u64, 0xeaa2_6e26, u64::MAX] {
        let mut p = base_render_params();
        p.utile_config = g18_render::G18_MSAA2_UTILE_CONFIG;
        p.multisample_control = bad;
        assert!(!g18_render::g18_msaa2(&p), "2x bad ms={:#x}", bad);
        assert_eq!(g18_render::check_validate(&p),
                   Err(g18_render::G18RenderError::UnsupportedGeometry));
        assert!(!is_multisample_command(&base_uapi_cmd(2, g18_render::G18_MSAA2_UTILE, bad)));
    }

    // 4x: accept any packed 32-bit positions, reject upper bits.
    for ms in [0x0000_0000u64, 0x1234_5678, 0xeaa2_6e26, 0xffff_ffff] {
        let mut p = base_render_params();
        p.utile_width = g18_render::G18_MSAA4_UTILE.0;
        p.utile_height = g18_render::G18_MSAA4_UTILE.1;
        p.utile_config = g18_render::G18_MSAA4_UTILE_CONFIG;
        p.multisample_control = ms;
        assert!(g18_render::g18_msaa4(&p), "4x ms={:#x}", ms);
        assert_eq!(g18_render::check_validate(&p), Ok(()), "4x validate ms={:#x}", ms);
        assert!(is_multisample_command(&base_uapi_cmd(4, g18_render::G18_MSAA4_UTILE, ms)));
    }
    for bad in [0x1_0000_0000u64, u64::MAX] {
        let mut p = base_render_params();
        p.utile_width = g18_render::G18_MSAA4_UTILE.0;
        p.utile_height = g18_render::G18_MSAA4_UTILE.1;
        p.utile_config = g18_render::G18_MSAA4_UTILE_CONFIG;
        p.multisample_control = bad;
        assert!(!g18_render::g18_msaa4(&p), "4x bad ms={:#x}", bad);
        assert_eq!(g18_render::check_validate(&p),
                   Err(g18_render::G18RenderError::UnsupportedGeometry));
        assert!(!is_multisample_command(&base_uapi_cmd(4, g18_render::G18_MSAA4_UTILE, bad)));
    }

    println!("PASS: G18 sample locations feature bit 54 and 1x/2x/4x admission bounds");
}
'''


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--mutation', choices=sorted(MUTATIONS))
    args = parser.parse_args()

    files = load_sources(args.mutation)
    src = build_harness(files)
    with tempfile.TemporaryDirectory(prefix='g18-sl-test-') as tmp:
        rs = Path(tmp) / 'test.rs'
        exe = Path(tmp) / 'test'
        rs.write_text(src)
        subprocess.run(['rustc', '--edition=2021', '-O', str(rs), '-o', str(exe)], check=True)
        res = subprocess.run([str(exe)])
        sys.exit(res.returncode)


if __name__ == '__main__':
    main()
