#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Host test: G18 render admission accepts layered (2..=2048) 2x/4x MSAA renders
with 8/16/48-byte samples and optional uncompressed D16/D32/S8 depth/stencil,
while enforcing full per-sample layered ZLS stride and address-range bounds and
keeping compressed multisample metadata and unsupported depth formats refused.

Compiles production `is_multisample_command()`, `uncompressed_plane_bytes()`,
`validate_layered_zls_plane()`, and `admit_envelope()` from
`drivers/gpu/drm/asahi/g18/uapi/application.rs`.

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
G18_RENDER = ASAHI / 'g18/fw/render.rs'
G18_APP = ASAHI / 'g18/uapi/application.rs'
G18_DRM = ASAHI / 'g18/drm.rs'
UAPI_H = ROOT / 'include/uapi/drm/asahi_drm.h'
FEATURE_NAME = 'DRM_ASAHI_FEATURE_G18_LAYERED_MSAA_48B'
REPORT_LINE = '        params.features |= layered_msaa_48b_feature(self.config.admit_msaa4);'

MUTATIONS = {
    'drop-layered-mrt': [
        ('g18/uapi/application.rs',
         '        && (1..=2048).contains(&command.layers)',
         '        && (command.layers == 1 || ((2..=2048).contains(&command.layers) && command.sample_size != g18_render::G18_MSAA_MRT_SAMPLE_SIZE))'),
    ],
    'ignore-msaa-samples-in-zls': [
        ('g18/uapi/application.rs',
         'let data_bytes = uncompressed_plane_bytes(width, height, bytes_per_sample, samples);',
         'let data_bytes = uncompressed_plane_bytes(width, height, bytes_per_sample, 1);'),
    ],
    'allow-compressed-msaa-zls': [
        ('g18/uapi/application.rs',
         'if samples != 1 || plane.compression_base & 0x7f != 0',
         'if plane.compression_base & 0x7f != 0'),
    ],
    'allow-bad-layered-depth-fmt': [
        ('g18/uapi/application.rs',
         '&& !matches!(command.zls_control & ZLS_DEPTH_FORMAT, 0 | 0x0400_0000)))) {',
         '&& false))) {'),
    ],
    'drop-msaa4-gate': [
        ('g18/uapi/application.rs',
         '&& !(msaa4 && is_multisample_command(command)))',
         '&& !is_multisample_command(command))'),
    ],
    'advertise-feature-when-msaa-off': [
        ('g18/drm.rs',
         '    if admit_msaa4 {\n        uapi::DRM_ASAHI_FEATURE_G18_LAYERED_MSAA_48B as u64',
         '    if true {\n        uapi::DRM_ASAHI_FEATURE_G18_LAYERED_MSAA_48B as u64'),
    ],
    'wrong-feature-bit': [
        ('uapi',
         '#define DRM_ASAHI_FEATURE_G18_LAYERED_MSAA_48B ((1ULL) << 55)',
         '#define DRM_ASAHI_FEATURE_G18_LAYERED_MSAA_48B ((1ULL) << 54)'),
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
        'g18/fw/render.rs': G18_RENDER.read_text(),
        'g18/uapi/application.rs': G18_APP.read_text(),
        'g18/drm.rs': G18_DRM.read_text(),
        'uapi': UAPI_H.read_text(),
    }
    for name, old, new in MUTATIONS.get(mutation, []):
        assert name in files, (mutation, name)
        assert files[name].count(old) == 1, (mutation, name, old)
        files[name] = files[name].replace(old, new)
    return files


def build_harness(files):
    render = files['g18/fw/render.rs']
    app = files['g18/uapi/application.rs']
    drm = files['g18/drm.rs']
    uapi = files['uapi']

    m_bit = re.search(rf'#define\s+{FEATURE_NAME}\s+\(\(1ULL\)\s*<<\s*(\d+)\)', uapi)
    assert m_bit, f'missing {FEATURE_NAME} in asahi_drm.h'
    feature_bit = int(m_bit.group(1))
    assert REPORT_LINE in drm, 'G18DrmGpu::get_params() must wire layered_msaa_48b_feature'
    feature_fn = item(drm, 'pub(crate) const fn layered_msaa_48b_feature(').replace('pub(crate) ', '')

    render_consts = '\n'.join([
        re.search(r'pub\(crate\) const G18_MSAA4_UTILE:[^;]+;', render).group(0),
        re.search(r'pub\(crate\) const G18_MULTISAMPLE_CONTROL_1X_MASK:[^;]+;', render).group(0),
        re.search(r'pub\(crate\) const G18_MULTISAMPLE_CONTROL_2X_MASK:[^;]+;', render).group(0),
        re.search(r'pub\(crate\) const G18_MULTISAMPLE_CONTROL_4X_MASK:[^;]+;', render).group(0),
        re.search(r'pub\(crate\) const G18_MSAA4_SAMPLE_SIZE:[^;]+;', render).group(0),
        re.search(r'pub\(crate\) const G18_MSAA_WIDE_SAMPLE_SIZE:[^;]+;', render).group(0),
        re.search(r'pub\(crate\) const G18_MSAA_MRT_SAMPLE_SIZE:[^;]+;', render).group(0),
        re.search(r'pub\(crate\) const G18_MSAA2_UTILE:[^;]+;', render).group(0),
    ]).replace('pub(crate) ', 'pub ')

    app_consts = '\n'.join([
        'const RENDER_PROCESS_EMPTY_TILES: u32 = 1 << 0;',
        'const RENDER_RSRC_SPEC_HI: u32 = 1 << 6;',
        'const RENDER_DBIAS_IS_INT: u32 = 1 << 7;',
        'const RENDER_FRAGMENT_BARRIERS: u32 = 1 << 20;',
        re.search(r'const G18_MAX_RENDER_DIMENSION:[^;]+;', app).group(0),
        re.search(r'const G18_RENDER_FLAGS:[^;]+;', app).group(0),
        re.search(r'const ZLS_STENCIL_TRANSFER:[^;]+;', app).group(0),
        re.search(r'const ZLS_DEPTH_FORMAT:[^;]+;', app).group(0),
        re.search(r'const ISP_BGOBJVALS_BASE:[^;]+;', app).group(0),
        '#[derive(Debug, Copy, Clone, PartialEq, Eq)]\n'
        + item(app, 'pub(crate) enum G18ApplicationRefusal').replace('pub(crate) ', 'pub '),
    ])

    app_fns = '\n\n'.join([
        item(app, 'fn is_multisample_command('),
        item(app, 'fn uncompressed_plane_bytes('),
        item(app, 'fn validate_layered_zls_plane<'),
        item(app, 'fn admit_envelope('),
    ])

    translate_fn = item(app, 'pub(crate) fn translate_g18_render_admitting<')
    passes_samples = 'bytes_per_sample, command.samples,' in translate_fn

    return (
        TEMPLATE
        .replace('@@RENDER_CONSTS@@', render_consts)
        .replace('@@APP_CONSTS@@', app_consts)
        .replace('@@APP_FNS@@', app_fns)
        .replace('@@PASSES_SAMPLES@@', str(passes_samples).lower())
        .replace('@@FEATURE_BIT@@', str(feature_bit))
        .replace('@@FEATURE_FN@@', feature_fn)
    )


TEMPLATE = r'''
#![allow(dead_code)]

mod g17_uapi {
    #[derive(Debug, Copy, Clone, PartialEq, Eq)]
    pub enum GpuAccess {
        Read,
        Write,
        ReadWrite,
    }

    #[derive(Debug, Copy, Clone, PartialEq, Eq)]
    pub enum UapiTranslateError {
        ZlsFields,
        AddressRange,
        AddressAlignment,
    }

    pub trait GpuAddressSpace {
        fn covers(&self, base: u64, size: u64, access: GpuAccess) -> bool;
    }

    #[derive(Default, Copy, Clone, PartialEq, Eq)]
    pub struct UapiHelperProgram {
        pub binary: u64,
        pub config: u64,
        pub data: u64,
    }

    #[derive(Default, Copy, Clone)]
    pub struct UapiZlsBuffer {
        pub base: u64,
        pub compression_base: u64,
        pub stride: u32,
        pub compression_stride: u32,
    }

    #[derive(Default, Copy, Clone)]
    pub struct UapiRenderCommand {
        pub flags: u32,
        pub width: u16,
        pub height: u16,
        pub layers: u16,
        pub samples: u8,
        pub utile_width: u8,
        pub utile_height: u8,
        pub sample_size: u8,
        pub multisample_control: u64,
        pub vertex_helper: UapiHelperProgram,
        pub fragment_helper: UapiHelperProgram,
        pub sampler_heap: u64,
        pub sampler_count: u16,
        pub occlusion_query_base: u64,
        pub zls_control: u64,
        pub stencil_clear: u32,
        pub depth: UapiZlsBuffer,
        pub stencil: UapiZlsBuffer,
    }
}

mod g18_render {
@@RENDER_CONSTS@@
}

@@APP_CONSTS@@

@@APP_FNS@@

struct Window {
    base: u64,
    size: u64,
}

impl g17_uapi::GpuAddressSpace for Window {
    fn covers(&self, base: u64, size: u64, _access: g17_uapi::GpuAccess) -> bool {
        let Some(end) = base.checked_add(size) else { return false; };
        let Some(wend) = self.base.checked_add(self.size) else { return false; };
        base >= self.base && end <= wend
    }
}

fn encode_stride(bytes: u64) -> u32 {
    if bytes >= 0x4000 && bytes % 0x4000 == 0 {
        (((bytes / 0x4000) - 1) << 14) as u32 | 1
    } else {
        assert_eq!(bytes % 0x80, 0);
        (((bytes / 0x80) - 1) << 14) as u32
    }
}

fn base_msaa_cmd(samples: u8, sample_size: u8, layers: u16) -> g17_uapi::UapiRenderCommand {
    let (utile, ms_ctrl) = match samples {
        2 => (g18_render::G18_MSAA2_UTILE, 0x44cc),
        4 => (g18_render::G18_MSAA4_UTILE, 0xeaa2_6e26),
        _ => panic!("bad samples"),
    };
    g17_uapi::UapiRenderCommand {
        width: 64,
        height: 64,
        layers,
        samples,
        utile_width: utile.0,
        utile_height: utile.1,
        sample_size,
        multisample_control: ms_ctrl,
        stencil_clear: ISP_BGOBJVALS_BASE,
        ..Default::default()
    }
}

fn main() {
    assert!(@@PASSES_SAMPLES@@, "translate_g18_render_admitting must pass command.samples to validate_layered_zls_plane");

    // 1. Layered 2x/4x MSAA with 8/16/48-byte samples (color only and with D32/D16/S8).
    for samples in [2u8, 4u8] {
        for sample_size in [
            g18_render::G18_MSAA4_SAMPLE_SIZE,
            g18_render::G18_MSAA_WIDE_SAMPLE_SIZE,
            g18_render::G18_MSAA_MRT_SAMPLE_SIZE,
        ] {
            for layers in [1u16, 2, 6, 2048] {
                let mut cmd = base_msaa_cmd(samples, sample_size, layers);
                assert!(is_multisample_command(&cmd));
                assert_eq!(admit_envelope(&cmd, true), Ok(()));
                if layers > 1 {
                    assert_eq!(admit_envelope(&cmd, false),
                               Err(G18ApplicationRefusal::Layers(layers)),
                               "msaa4=false must refuse layered MSAA with Layers");
                } else {
                    assert_eq!(admit_envelope(&cmd, false),
                               Err(G18ApplicationRefusal::Samples(samples)),
                               "msaa4=false must refuse single-layer MSAA with Samples");
                }

                // Uncompressed D32 + S8.
                cmd.depth.base = 0x10_0000;
                cmd.stencil.base = 0x20_0000;
                cmd.zls_control = (1 << 15) | (1 << 19) | (1 << 14) | (1 << 18);
                assert!(is_multisample_command(&cmd));
                assert_eq!(admit_envelope(&cmd, true), Ok(()));

                // Uncompressed D16.
                cmd.stencil.base = 0;
                cmd.zls_control = 0x0400_0000 | (1 << 15) | (1 << 19);
                assert!(is_multisample_command(&cmd));
                assert_eq!(admit_envelope(&cmd, true), Ok(()));

                // Unsupported ZLS depth format must still be refused on layered MSAA.
                if layers > 1 {
                    cmd.zls_control = 0x0200_0000 | (1 << 15) | (1 << 19);
                    assert_eq!(admit_envelope(&cmd, true), Err(G18ApplicationRefusal::Layers(layers)));
                }

                // Compressed depth or stencil must stay refused for MSAA.
                cmd.zls_control = (1 << 15) | (1 << 19);
                cmd.depth.compression_base = 0x30_0000;
                assert!(!is_multisample_command(&cmd));
                assert!(admit_envelope(&cmd, true).is_err());
                cmd.depth.compression_base = 0;
                cmd.stencil.base = 0x20_0000;
                cmd.stencil.compression_base = 0x40_0000;
                assert!(!is_multisample_command(&cmd));
                assert!(admit_envelope(&cmd, true).is_err());
            }
        }
    }

    // Out-of-range layer counts must stay refused.
    for bad_layers in [0u16, 2049u16] {
        let cmd = base_msaa_cmd(4, g18_render::G18_MSAA4_SAMPLE_SIZE, bad_layers);
        assert!(!is_multisample_command(&cmd));
        assert_eq!(admit_envelope(&cmd, true), Err(G18ApplicationRefusal::Layers(bad_layers)));
    }

    // 2. Per-sample layered ZLS stride and range validation.
    for &(samples, bps, w, h, layers) in &[
        (2u8, 4u64, 64u64, 64u64, 6u16), // 2x D32 64x64 -> 2 * 16KiB = 32KiB/layer
        (4u8, 4u64, 64u64, 64u64, 6u16), // 4x D32 64x64 -> 4 * 16KiB = 64KiB/layer
        (4u8, 2u64, 64u64, 64u64, 6u16), // 4x D16 64x64 -> 2 * 16KiB = 32KiB/layer
        (4u8, 1u64, 64u64, 64u64, 6u16), // 4x S8  64x64 -> 1 * 16KiB = 16KiB/layer
        (4u8, 4u64, 16u64, 16u64, 6u16), // 4x D32 16x16 miptail -> 4096B/layer (cacheline stride)
        (2u8, 1u64, 16u64, 16u64, 6u16), // 2x S8  16x16 miptail -> 512B/layer (cacheline stride)
    ] {
        let msaa_bytes = uncompressed_plane_bytes(w, h, bps, samples);
        let one_x_bytes = uncompressed_plane_bytes(w, h, bps, 1);
        assert!(msaa_bytes > one_x_bytes, "test case must distinguish MSAA from 1x");

        let exact_total = msaa_bytes * u64::from(layers);
        let win = Window { base: 0x100_0000, size: exact_total };
        let good = g17_uapi::UapiZlsBuffer {
            base: 0x100_0000,
            stride: encode_stride(msaa_bytes),
            ..Default::default()
        };
        assert_eq!(validate_layered_zls_plane(good, w, h, bps, samples, layers, &win), Ok(()));

        // 1x-sized stride must be rejected for MSAA.
        let too_small_stride = g17_uapi::UapiZlsBuffer {
            base: 0x100_0000,
            stride: encode_stride(one_x_bytes),
            ..Default::default()
        };
        assert_eq!(
            validate_layered_zls_plane(too_small_stride, w, h, bps, samples, layers, &win),
            Err(g17_uapi::UapiTranslateError::ZlsFields)
        );

        // One byte short on the final layer must be rejected.
        let short_win = Window { base: 0x100_0000, size: exact_total - 1 };
        assert_eq!(
            validate_layered_zls_plane(good, w, h, bps, samples, layers, &short_win),
            Err(g17_uapi::UapiTranslateError::AddressRange)
        );

        // Compressed metadata on MSAA must be rejected even if mapped.
        let big_win = Window { base: 0x100_0000, size: 0x100_0000 };
        let compressed = g17_uapi::UapiZlsBuffer {
            base: 0x100_0000,
            stride: encode_stride(msaa_bytes),
            compression_base: 0x180_0000,
            compression_stride: encode_stride(0x1000),
        };
        assert_eq!(
            validate_layered_zls_plane(compressed, w, h, bps, samples, layers, &big_win),
            Err(g17_uapi::UapiTranslateError::ZlsFields)
        );
    }

    check_feature_bit();
    println!("PASS: G18 layered MSAA 48B MRT and uncompressed D16/D32/S8 admission");
}

mod uapi {
    pub const DRM_ASAHI_FEATURE_G18_LAYERED_MSAA_48B: u64 = 1u64 << @@FEATURE_BIT@@;
}

@@FEATURE_FN@@

fn check_feature_bit() {
    assert_eq!(uapi::DRM_ASAHI_FEATURE_G18_LAYERED_MSAA_48B, 1u64 << 55,
               "DRM_ASAHI_FEATURE_G18_LAYERED_MSAA_48B must be bit 55");
    assert_eq!(layered_msaa_48b_feature(true), uapi::DRM_ASAHI_FEATURE_G18_LAYERED_MSAA_48B);
    assert_eq!(layered_msaa_48b_feature(false), 0);
}
'''


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--mutation', choices=sorted(MUTATIONS))
    args = parser.parse_args()

    files = load_sources(args.mutation)
    src = build_harness(files)
    with tempfile.TemporaryDirectory(prefix='g18-lmsaa-test-') as tmp:
        rs = Path(tmp) / 'test.rs'
        exe = Path(tmp) / 'test'
        rs.write_text(src)
        subprocess.run(['rustc', '--edition=2021', '-O', str(rs), '-o', str(exe)], check=True)
        res = subprocess.run([str(exe)])
        sys.exit(res.returncode)


if __name__ == '__main__':
    main()
