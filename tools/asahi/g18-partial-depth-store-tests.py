#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Host test: G18 partial-render programs force depth store (bit 19, plus
compressed store bit 6 when a depth aux buffer is attached) on partial-store
and depth load (bit 15, plus compressed load bit 2 when a depth aux buffer is
attached) on partial-load, even when the render-pass boundary ZLS word clears
depth store (e.g. STORE_OP_DONT_CARE / zls_precise), and G18 GET_PARAMS
advertises DRM_ASAHI_FEATURE_G18_PARTIAL_DEPTH_STORE (bit 56).

Compiles production `fragment_partials()` from `drivers/gpu/drm/asahi/g18/fw/render.rs`
and every `DRM_ASAHI_FEATURE_*` bit from `include/uapi/drm/asahi_drm.h`.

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
G18_DRM = ASAHI / 'g18/drm.rs'
UAPI = ROOT / 'include/uapi/drm/asahi_drm.h'

FEATURE_NAME = 'DRM_ASAHI_FEATURE_G18_PARTIAL_DEPTH_STORE'
REPORT_LINE = '        params.features |= uapi::DRM_ASAHI_FEATURE_G18_PARTIAL_DEPTH_STORE as u64;'

MUTATIONS = {
    'drop-store-depth-bit': [
        ('g18/fw/render.rs',
         '        | if p.depth_buffer != 0 { 1 << 19 } else { 0 }',
         '        | 0'),
    ],
    'drop-store-depth-compress-bit': [
        ('g18/fw/render.rs',
         '        | if p.depth_buffer != 0 && p.depth_aux_buffer != 0 { 1 << 6 } else { 0 };',
         '        | 0;'),
    ],
    'force-store-without-depth-buffer': [
        ('g18/fw/render.rs',
         '        | if p.depth_buffer != 0 { 1 << 19 } else { 0 }',
         '        | (1 << 19)'),
    ],
    'drop-load-depth-bit': [
        ('g18/fw/render.rs',
         '        | if p.depth_buffer != 0 { 1 << 15 } else { 0 }',
         '        | 0'),
    ],
    'force-load-store-bit': [
        ('g18/fw/render.rs',
         '        &m5_render::build_partial_load_registers(&load_p, &load_mc)?,',
         '        &m5_render::build_partial_load_registers(p, &load_mc)?,'),
    ],
    'drop-g18-feature': [
        ('g18/drm.rs', REPORT_LINE + '\n', ''),
    ],
    'report-g17': [
        ('g17/mod.rs',
         '    fn get_params(&self, params: &mut uapi::drm_asahi_params_global) -> Result {\n',
         '    fn get_params(&self, params: &mut uapi::drm_asahi_params_global) -> Result {\n'
         '        params.features |= uapi::DRM_ASAHI_FEATURE_G18_PARTIAL_DEPTH_STORE as u64;\n'),
    ],
    'colliding-bit': [
        ('uapi', '#define DRM_ASAHI_FEATURE_G18_PARTIAL_DEPTH_STORE ((1ULL) << 56)',
         '#define DRM_ASAHI_FEATURE_G18_PARTIAL_DEPTH_STORE ((1ULL) << 55)'),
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
        'g18/fw/render.rs': G18_RENDER.read_text(),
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

    bits = re.findall(r'^\s*(DRM_ASAHI_FEATURE_\w+)\s*=\s*\(1U?L{0,2}\)\s*<<\s*(\d+),', uapi, re.M)
    bits += re.findall(r'^#define\s+(DRM_ASAHI_FEATURE_\w+)\s+\(\(1ULL\)\s*<<\s*(\d+)\)', uapi, re.M)
    uapi_mod = '\n'.join(f'    pub const {name}: u64 = 1 << {bit};' for name, bit in bits)
    table = ',\n'.join(f'    ("{name}", 1u64 << {bit})' for name, bit in bits)

    g18_advertises = REPORT_LINE in drm
    other_advertisers = [
        rel for rel, text in files.items()
        if rel.endswith('.rs') and rel != 'g18/drm.rs' and FEATURE_NAME in text
    ]
    g18_advertises_rs = 'true' if g18_advertises else 'false'
    other_advertisers_rs = ', '.join(f'"{r}"' for r in other_advertisers)

    fragment_partials_fn = item(render, 'fn fragment_partials(')

    return f'''#![allow(dead_code, unused_variables)]

mod uapi {{
{uapi_mod}
}}

const FEATURE_BITS: &[(&str, u64)] = &[
{table}
];

const G18_ADVERTISES_FEATURE: bool = {g18_advertises_rs};
const NON_G18_ADVERTISERS: &[&str] = &[{other_advertisers_rs}];

#[derive(Debug, Copy, Clone, PartialEq, Eq)]
struct RegisterWrite {{
    number: u32,
    value: u64,
}}

#[derive(Debug, Copy, Clone, PartialEq, Eq)]
enum G18RenderError {{
    RegisterLayout,
}}

#[derive(Debug, Copy, Clone, PartialEq, Eq)]
struct G18Program<const N: usize> {{
    registers: [RegisterWrite; N],
    rce_count: u16,
    command_offset: u32,
}}

impl<const N: usize> G18Program<N> {{
    const fn empty() -> Self {{
        Self {{
            registers: [RegisterWrite {{ number: 0, value: 0 }}; N],
            rce_count: 0,
            command_offset: 0,
        }}
    }}
}}

#[derive(Debug, Copy, Clone, PartialEq, Eq)]
struct G18FragmentPrograms {{
    main: G18Program<92>,
    store: G18Program<17>,
    resume: G18Program<24>,
    load: G18Program<12>,
}}

struct List<'a, const N: usize> {{
    program: &'a mut G18Program<N>,
    len: usize,
}}

impl<'a, const N: usize> List<'a, N> {{
    fn new(program: &'a mut G18Program<N>) -> Self {{
        Self {{ program, len: 0 }}
    }}
    fn push(&mut self, number: u32, value: u64) -> Result<(), G18RenderError> {{
        if self.len == N {{
            return Err(G18RenderError::RegisterLayout);
        }}
        self.program.registers[self.len] = RegisterWrite {{ number, value }};
        self.len += 1;
        Ok(())
    }}
    fn finish(self, expected: u16, offset: u32) -> Result<(), G18RenderError> {{
        if self.len != expected as usize {{
            return Err(G18RenderError::RegisterLayout);
        }}
        self.program.rce_count = expected;
        self.program.command_offset = offset;
        Ok(())
    }}
}}

#[derive(Debug, Copy, Clone, Default)]
struct G17pRenderParameters {{
    tile_config: u64,
    depth_buffer: u64,
    depth_aux_buffer: u64,
    stencil_buffer: u64,
    stencil_aux_buffer: u64,
    depth_flags: u64,
    partial_depth_flags: u64,
    store_pipeline_bind: u64,
    store_pipeline: u64,
    partial_store_pipeline_bind: u64,
    partial_store_pipeline: u64,
    msaa: bool,
}}

#[derive(Debug, Copy, Clone, Default)]
struct G18RenderControls {{
    dummy: u64,
}}

#[derive(Debug, Copy, Clone, Default)]
struct M5RenderControls {{
    partial_store_pipeline_2_bind: u64,
    partial_store_pipeline_2: u64,
}}

const G18_MSAA4_LOAD_TILE_FLAG: u64 = 1 << 16;

fn m5_controls(_c: &G18RenderControls) -> M5RenderControls {{
    M5RenderControls::default()
}}

fn g18_multisample(p: &G17pRenderParameters) -> bool {{
    p.msaa
}}

mod m5_render {{
    use super::{{G17pRenderParameters, G18RenderError, M5RenderControls, RegisterWrite}};

    pub fn build_partial_store_registers(
        p: &G17pRenderParameters,
        _mc: &M5RenderControls,
    ) -> Result<[RegisterWrite; 18], G18RenderError> {{
        let mut out = [RegisterWrite {{ number: 0x1000, value: 0 }}; 18];
        out[0] = RegisterWrite {{ number: 0x15359, value: 0x20 }};
        out[1] = RegisterWrite {{ number: 0x10039, value: p.tile_config }};
        out[2] = RegisterWrite {{ number: 0x15319, value: p.partial_depth_flags }};
        Ok(out)
    }}

    pub fn build_partial_resume_registers(
        p: &G17pRenderParameters,
        _mc: &M5RenderControls,
    ) -> Result<[RegisterWrite; 25], G18RenderError> {{
        let mut out = [RegisterWrite {{ number: 0x1000, value: 0 }}; 25];
        out[0] = RegisterWrite {{ number: 0x15359, value: 0x20 }};
        out[1] = RegisterWrite {{ number: 0x10039, value: p.tile_config & 0xffff }};
        out[2] = RegisterWrite {{ number: 0x15319, value: p.partial_depth_flags }};
        Ok(out)
    }}

    pub fn build_partial_load_registers(
        p: &G17pRenderParameters,
        _mc: &M5RenderControls,
    ) -> Result<[RegisterWrite; 13], G18RenderError> {{
        let mut out = [RegisterWrite {{ number: 0x1000, value: 0 }}; 13];
        out[0] = RegisterWrite {{ number: 0x15359, value: 0x20 }};
        out[1] = RegisterWrite {{ number: 0x10039, value: p.tile_config & 0xffff }};
        out[2] = RegisterWrite {{ number: 0x15319, value: p.partial_depth_flags }};
        Ok(out)
    }}
}}

{fragment_partials_fn}

fn zls<const N: usize>(prog: &G18Program<N>) -> u64 {{
    prog.registers.iter().find(|r| r.number == 0x15319).unwrap().value
}}

fn run_partials(p: &G17pRenderParameters) -> G18FragmentPrograms {{
    let mut programs = G18FragmentPrograms {{
        main: G18Program::empty(),
        store: G18Program::empty(),
        resume: G18Program::empty(),
        load: G18Program::empty(),
    }};
    fragment_partials(&mut programs, p, &G18RenderControls::default()).unwrap();
    programs
}}

fn main() {{
    // 1. Feature bit 56 is unique, advertised by G18DrmGpu::get_params(), and
    //    not advertised by any non-G18 driver.
    assert!(G18_ADVERTISES_FEATURE, "G18DrmGpu::get_params() must advertise {FEATURE_NAME}");
    assert!(NON_G18_ADVERTISERS.is_empty(), "non-G18 files advertise {FEATURE_NAME}: {{NON_G18_ADVERTISERS:?}}");
    assert_eq!(uapi::DRM_ASAHI_FEATURE_G18_PARTIAL_DEPTH_STORE, 1u64 << 56);
    for (i, (na, ba)) in FEATURE_BITS.iter().enumerate() {{
        for (nb, bb) in &FEATURE_BITS[i + 1..] {{
            assert_ne!(ba, bb, "feature bit collision: {{na}} vs {{nb}}");
        }}
    }}

    // 2. Uncompressed depth with STORE_OP_DONT_CARE (depth_flags = 0):
    //    store forces bit 19 only; resume forces bits 15|19; load forces bit 15 only.
    let mut p = G17pRenderParameters::default();
    p.depth_buffer = 0x1000_0000;
    p.depth_flags = 0;
    p.partial_depth_flags = (1 << 15) | (1 << 19);
    let progs = run_partials(&p);
    assert_eq!(zls(&progs.store), 1 << 19);
    assert_eq!(zls(&progs.resume), (1 << 15) | (1 << 19));
    assert_eq!(zls(&progs.load), 1 << 15);

    // 3. Read-only depth (loadOp=LOAD, storeOp=NONE -> depth_flags = 1<<15):
    //    store preserves bit 15 and forces bit 19; load keeps bit 15 without bit 19.
    p.depth_flags = 1 << 15;
    p.partial_depth_flags = (1 << 15) | (1 << 19);
    let progs = run_partials(&p);
    assert_eq!(zls(&progs.store), (1 << 15) | (1 << 19));
    assert_eq!(zls(&progs.resume), (1 << 15) | (1 << 19));
    assert_eq!(zls(&progs.load), 1 << 15);

    // 4. Compressed depth with STORE_OP_DONT_CARE (depth_flags = 0x4, aux present):
    //    store forces bit 19 and compressed store bit 6; load forces bit 15 and bit 2.
    p.depth_aux_buffer = 0x2000_0000;
    p.depth_flags = 0x4;
    p.partial_depth_flags = 0x44 | (1 << 15) | (1 << 19);
    let progs = run_partials(&p);
    assert_eq!(zls(&progs.store), 0x44 | (1 << 19));
    assert_eq!(zls(&progs.resume), 0x44 | (1 << 15) | (1 << 19));
    assert_eq!(zls(&progs.load), 0x4 | (1 << 15));

    // 5. GearsG1 capture parity (depth_flags = 0x80044, partial_depth_flags = 0x88044):
    //    store = 0x80044, resume = 0x88044, load = 0x88044.
    p.depth_flags = 0x80044;
    p.partial_depth_flags = 0x88044;
    let progs = run_partials(&p);
    assert_eq!(zls(&progs.store), 0x80044);
    assert_eq!(zls(&progs.resume), 0x88044);
    assert_eq!(zls(&progs.load), 0x88044);

    // 6. Combined depth + stencil with both STORE_OP_DONT_CARE:
    //    store forces bits 18|19; resume forces 14|15|18|19; load forces 14|15 only.
    p.depth_aux_buffer = 0;
    p.stencil_buffer = 0x3000_0000;
    p.depth_flags = 0;
    p.partial_depth_flags = (1 << 14) | (1 << 15) | (1 << 18) | (1 << 19);
    let progs = run_partials(&p);
    assert_eq!(zls(&progs.store), (1 << 18) | (1 << 19));
    assert_eq!(zls(&progs.resume), (1 << 14) | (1 << 15) | (1 << 18) | (1 << 19));
    assert_eq!(zls(&progs.load), (1 << 14) | (1 << 15));

    // 7. No depth buffer (stencil-only): depth bits 15 and 19 stay clear.
    p.depth_buffer = 0;
    p.depth_aux_buffer = 0;
    p.depth_flags = 0;
    p.partial_depth_flags = (1 << 14) | (1 << 18);
    let progs = run_partials(&p);
    assert_eq!(zls(&progs.store), 1 << 18);
    assert_eq!(zls(&progs.resume), (1 << 14) | (1 << 18));
    assert_eq!(zls(&progs.load), 1 << 14);
}}
'''


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--mutation', choices=sorted(MUTATIONS))
    args = ap.parse_args()

    files = load_sources(args.mutation)
    source = build_harness(files)
    with tempfile.TemporaryDirectory(prefix='g18-partial-depth-store-') as tmp:
        rs = Path(tmp) / 'harness.rs'
        exe = Path(tmp) / 'harness'
        rs.write_text(source)
        subprocess.run(['rustc', '--edition=2021', '-O', str(rs), '-o', str(exe)], check=True)
        res = subprocess.run([str(exe)])
        if res.returncode == 0:
            print('PASS: g18 partial depth store')
        sys.exit(res.returncode)


if __name__ == '__main__':
    main()
