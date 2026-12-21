#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Host tests for legacy AGX firmware-compat validation before ASC CPU start.

Extracts and compiles the production `LegacyGpuManagerKind` and
`select_legacy_gpu_manager` selector from `drivers/gpu/drm/asahi/driver.rs`,
verifies that unsupported `(gpu_gen, gpu_variant, compat)` tuples (including
T6020/T6021/T6022 and T600x with `[27, 2, 0]`) are rejected cleanly, and checks
that `AsahiPlatformDriver::probe` validates `select_legacy_gpu_manager` before
`regs::Resources::new`, `resources.init_mmio`, `regs::AscControl::new`, and
`asc.start_cpu`.
"""
import argparse
import os
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
DRIVER_RS = ROOT / 'drivers/gpu/drm/asahi/driver.rs'

MUTATIONS = (
    'start-cpu-before-select',
    'accept-g14x-27-2',
)


def extract_item(source: str, signature: str, attributes: bool = False) -> str:
    count = source.count(signature)
    assert count == 1, f'expected 1 occurrence of {signature!r}, found {count}'
    start = source.index(signature)
    if attributes:
        while True:
            line = source.rfind('\n', 0, start - 1) + 1
            stripped = source[line:start].strip()
            if not (stripped.startswith('#[') or stripped.startswith('///') or stripped.startswith('//')):
                break
            start = line
    begin = source.index('{', start)
    depth, end = 1, begin + 1
    in_str = False
    in_line_comment = False
    while depth > 0:
        ch = source[end]
        nxt = source[end + 1] if end + 1 < len(source) else ''
        if in_line_comment:
            if ch == '\n':
                in_line_comment = False
        elif in_str:
            if ch == '\\':
                end += 1
            elif ch == '"':
                in_str = False
        else:
            if ch == '/' and nxt == '/':
                in_line_comment = True
                end += 1
            elif ch == '"':
                in_str = True
            elif ch == '{':
                depth += 1
            elif ch == '}':
                depth -= 1
        end += 1
    return source[start:end]


def probe_order_flags(probe_src: str, mutation: str | None) -> tuple[bool, bool, bool, bool]:
    select_pos = probe_src.index('select_legacy_gpu_manager(')
    res_new_pos = probe_src.index('regs::Resources::new(pdev)')
    init_mmio_pos = probe_src.index('resources.init_mmio()')
    asc_new_pos = probe_src.index('regs::AscControl::new(pdev)')
    start_cpu_pos = probe_src.index('asc.start_cpu()')
    if mutation == 'start-cpu-before-select':
        select_pos, start_cpu_pos = start_cpu_pos, select_pos
    return (
        select_pos < res_new_pos,
        select_pos < init_mmio_pos,
        select_pos < asc_new_pos,
        select_pos < start_cpu_pos,
    )


def build_harness(mutation: str | None) -> str:
    driver_src = DRIVER_RS.read_text()
    kind_enum = extract_item(driver_src, 'enum LegacyGpuManagerKind', attributes=True)
    selector_fn = extract_item(driver_src, 'fn select_legacy_gpu_manager(')
    probe_fn = extract_item(driver_src, "fn probe<'bound>(")
    layout_fn = extract_item((DRIVER_RS.parent / 'g14_v27_2.rs').read_text(), 'fn family_layout(')

    if mutation == 'accept-g14x-27-2':
        needle = '(hw::GpuGen::G14, _, &[13, 5, 0]) => Some(LegacyGpuManagerKind::G14XV13_5),'
        assert selector_fn.count(needle) == 1
        selector_fn = selector_fn.replace(
            needle,
            needle + '\n        (hw::GpuGen::G14, _, &[27, 2, 0]) => Some(LegacyGpuManagerKind::G14XV13_5),',
            1,
        )

    before_res, before_mmio, before_asc, before_cpu = probe_order_flags(probe_fn, mutation)

    return f"""
mod hw {{
    #[derive(Copy, Clone, Debug, PartialEq, Eq)]
    pub enum GpuGen {{
        G13,
        G14,
    }}

    #[derive(Copy, Clone, Debug, PartialEq, Eq)]
    pub enum GpuVariant {{
        G,
        S,
        C,
        D,
    }}

    pub struct HwConfig {{
        pub gpu_gen: GpuGen,
        pub gpu_variant: GpuVariant,
    }}
}}

mod g14_v27_2_abi {{
    pub type Layout = u8;
    pub const LAYOUT_G14G: Layout = 1;
    pub const LAYOUT_G14X: Layout = 2;
}}

type Result<T> = core::result::Result<T, i32>;
const ENODEV: i32 = -19;
{layout_fn}

{kind_enum}

{selector_fn}

fn main() {{
    // Probe ordering: legacy compat validation must precede hardware setup and ASC CPU start.
    assert!({str(before_res).lower()}, "select_legacy_gpu_manager must run before Resources::new");
    assert!({str(before_mmio).lower()}, "select_legacy_gpu_manager must run before init_mmio");
    assert!({str(before_asc).lower()}, "select_legacy_gpu_manager must run before AscControl::new");
    assert!({str(before_cpu).lower()}, "select_legacy_gpu_manager must run before start_cpu");

    // Supported legacy combinations keep their exact manager selection.
    for v in [hw::GpuVariant::G, hw::GpuVariant::S, hw::GpuVariant::C, hw::GpuVariant::D] {{
        assert_eq!(
            select_legacy_gpu_manager(hw::GpuGen::G13, v, &[12, 3, 0]),
            Some(LegacyGpuManagerKind::G13V12_3)
        );
        assert_eq!(
            select_legacy_gpu_manager(hw::GpuGen::G13, v, &[13, 5, 0]),
            Some(LegacyGpuManagerKind::G13V13_5)
        );
    }}
    assert_eq!(
        select_legacy_gpu_manager(hw::GpuGen::G14, hw::GpuVariant::G, &[12, 4, 0]),
        Some(LegacyGpuManagerKind::G14V12_4)
    );
    assert_eq!(
        select_legacy_gpu_manager(hw::GpuGen::G14, hw::GpuVariant::G, &[13, 5, 0]),
        Some(LegacyGpuManagerKind::G14V13_5)
    );
    for v in [hw::GpuVariant::S, hw::GpuVariant::C, hw::GpuVariant::D] {{
        assert_eq!(
            select_legacy_gpu_manager(hw::GpuGen::G14, v, &[13, 5, 0]),
            Some(LegacyGpuManagerKind::G14XV13_5)
        );
        // G14X on 12.4 is unsupported.
        assert_eq!(select_legacy_gpu_manager(hw::GpuGen::G14, v, &[12, 4, 0]), None);
    }}

    // Firmware 27.2 (and other non-legacy versions) must be rejected cleanly by the legacy path
    // so Legacy probe entries (T600x, T6020/T6021/T6022) never start the ASC CPU without a driver.
    for g in [hw::GpuGen::G13, hw::GpuGen::G14] {{
        for v in [hw::GpuVariant::G, hw::GpuVariant::S, hw::GpuVariant::C, hw::GpuVariant::D] {{
            assert_eq!(select_legacy_gpu_manager(g, v, &[27, 2, 0]), None);
            assert_eq!(select_legacy_gpu_manager(g, v, &[26, 6, 2]), None);
            assert_eq!(select_legacy_gpu_manager(g, v, &[0, 0, 0]), None);
        }}
    }}

    // A 27.2 handoff has its own layout, separate from the legacy manager.
    let layout = |gpu_gen, gpu_variant| family_layout(&hw::HwConfig {{gpu_gen, gpu_variant}});
    for v in [hw::GpuVariant::G, hw::GpuVariant::S, hw::GpuVariant::C, hw::GpuVariant::D] {{
        assert_eq!(layout(hw::GpuGen::G13, v), Ok(&g14_v27_2_abi::LAYOUT_G14G));
    }}
    assert_eq!(layout(hw::GpuGen::G14, hw::GpuVariant::G), Ok(&g14_v27_2_abi::LAYOUT_G14G));
    for v in [hw::GpuVariant::S, hw::GpuVariant::C, hw::GpuVariant::D] {{
        assert_eq!(layout(hw::GpuGen::G14, v), Ok(&g14_v27_2_abi::LAYOUT_G14X));
    }}

    println!("legacy-probe-compat-tests: PASS");
}}
"""


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('--mutation', choices=MUTATIONS, default=None)
    ap.add_argument('--out', default=None)
    args = ap.parse_args()

    src = build_harness(args.mutation)
    with tempfile.TemporaryDirectory(dir=args.out) as td:
        rs_path = Path(td) / 'test.rs'
        bin_path = Path(td) / 'test_bin'
        rs_path.write_text(src)
        comp = subprocess.run(
            ['rustc', '--edition=2021', '-O', str(rs_path), '-o', str(bin_path)],
            capture_output=True,
            text=True,
        )
        if comp.returncode != 0:
            sys.stderr.write(comp.stdout + comp.stderr)
            return comp.returncode
        run = subprocess.run([str(bin_path)], capture_output=True, text=True)
        sys.stdout.write(run.stdout)
        sys.stderr.write(run.stderr)
        return run.returncode


if __name__ == '__main__':
    raise SystemExit(main())
