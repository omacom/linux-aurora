#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Compile and execute G18 GEM_USERPTR admission and guard tests."""

import argparse
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]


def extract_block(text: str, marker: str) -> str:
    start = text.index(marker)
    idx = text.index("{", start) + 1
    depth = 1
    while depth:
        depth += (text[idx] == "{") - (text[idx] == "}")
        idx += 1
    return text[start:idx]


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument(
        "--mutation",
        choices=(
            "drop-g18-userptr",
            "drop-feature-bits",
            "drop-cached-guard",
            "drop-ro-guard",
            "drop-timestamp-guard",
        ),
    )
    args = ap.parse_args()

    file_src = (ROOT / "drivers/gpu/drm/asahi/file.rs").read_text()
    gem_src = (ROOT / "drivers/gpu/drm/asahi/gem.rs").read_text()
    drm_src = (ROOT / "drivers/gpu/drm/asahi/g18/drm.rs").read_text()
    ts_src = (ROOT / "drivers/gpu/drm/asahi/timestamp.rs").read_text()

    if args.mutation == "drop-g18-userptr":
        target = (
            "        #[cfg(CONFIG_DRM_ASAHI_G18)]\n"
            "        if reg_data.gpu.as_any().is::<crate::g18::drm::G18DrmGpu>() {\n"
            "            return true;\n"
            "        }\n"
        )
        assert target in file_src
        file_src = file_src.replace(target, "", 1)
    elif args.mutation == "drop-feature-bits":
        target = (
            "            params.features |= uapi::DRM_ASAHI_FEATURE_USERPTR as u64\n"
            "                | uapi::DRM_ASAHI_FEATURE_USERPTR_NO_MEMLOCK as u64;"
        )
        assert target in file_src
        file_src = file_src.replace(target, "", 1)
    elif args.mutation == "drop-cached-guard":
        target = "if cached && !gem::allows_cached_user_bind(&object) {"
        assert target in file_src
        file_src = file_src.replace(target, "if false {", 1)
    elif args.mutation == "drop-ro-guard":
        target = "if gem.user_memory.as_ref().is_some_and(|user| !user.writable)"
        assert target in gem_src
        gem_src = gem_src.replace(target, "if false", 1)
    elif args.mutation == "drop-timestamp-guard":
        target = "let _ = gem::held_sg_table(&gem, parent.as_ref())?;"
        assert target in ts_src
        ts_src = ts_src.replace(target, "", 1)

    supports_fn = extract_block(file_src, "fn supports_user_memory(")
    get_params_fn = extract_block(file_src, "pub(crate) fn get_params(")
    gem_userptr_fn = extract_block(file_src, "pub(crate) fn gem_userptr(")
    vm_bind_g17_fn = extract_block(file_src, "fn vm_bind_g17(")
    gem_mmap_fn = extract_block(file_src, "pub(crate) fn gem_mmap_offset(")
    held_sg_fn = extract_block(gem_src, "pub(crate) fn held_sg_table<")
    held_user_sg_fn = extract_block(gem_src, "pub(crate) fn held_user_sg_table<")
    g18_impl_gpu = extract_block(drm_src, "impl gpu::Gpu for G18DrmGpu")

    has_feature_wire = (
        "if Self::supports_user_memory(reg_data)" in get_params_fn
        and "DRM_ASAHI_FEATURE_USERPTR" in get_params_fn
        and "DRM_ASAHI_FEATURE_USERPTR_NO_MEMLOCK" in get_params_fn
    )
    has_ioctl_gate = "if !Self::supports_user_memory(reg_data)" in gem_userptr_fn
    has_mmap_guard = "if gem.is_user_memory()" in gem_mmap_fn
    has_cached_guard = (
        "if cached && !gem::allows_cached_user_bind(&object)" in vm_bind_g17_fn
        and "if prot.is_gpu_cached() && !allows_cached_user_bind(gem)" in held_user_sg_fn
    )
    has_ro_guard = (
        "if gem.user_memory.as_ref().is_some_and(|user| !user.writable)" in held_user_sg_fn
        and "prot.as_uncached() != mmu::PROT_GPU_SHARED_RO" in held_user_sg_fn
    )
    has_held_sg_guard = "if gem.user_memory.is_some()" in held_sg_fn
    has_timestamp_guard = "gem::held_sg_table(&gem, parent.as_ref())?" in ts_src
    g18_tracked = "fn tracked_submission(&self) -> bool { true }" in g18_impl_gpu

    rust_src = f"""
#![allow(dead_code)]

use std::any::Any;

trait GpuTrait {{
    fn as_any(&self) -> &dyn Any;
}}

mod g15 {{
    pub struct Gpu;
    impl super::GpuTrait for Gpu {{
        fn as_any(&self) -> &dyn std::any::Any {{ self }}
    }}
}}
mod g16 {{
    pub struct Gpu;
    impl super::GpuTrait for Gpu {{
        fn as_any(&self) -> &dyn std::any::Any {{ self }}
    }}
}}
mod g17 {{
    pub struct Gpu;
    impl super::GpuTrait for Gpu {{
        fn as_any(&self) -> &dyn std::any::Any {{ self }}
    }}
}}
mod g18 {{
    pub mod drm {{
        pub struct G18DrmGpu;
        impl super::super::GpuTrait for G18DrmGpu {{
            fn as_any(&self) -> &dyn std::any::Any {{ self }}
        }}
    }}
}}
struct LegacyGpu;
impl GpuTrait for LegacyGpu {{
    fn as_any(&self) -> &dyn Any {{ self }}
}}

mod driver {{
    pub struct AsahiDrmRegistrationData<'a> {{
        pub gpu: &'a dyn super::GpuTrait,
    }}
}}

struct File;
impl File {{
{supports_fn}
}}

fn main() {{
    let g15 = g15::Gpu;
    let g16 = g16::Gpu;
    let g17 = g17::Gpu;
    let g18 = g18::drm::G18DrmGpu;
    let legacy = LegacyGpu;

    assert!(File::supports_user_memory(&driver::AsahiDrmRegistrationData {{ gpu: &g18 }}),
        "G18DrmGpu must be admitted by File::supports_user_memory()");
    assert!(File::supports_user_memory(&driver::AsahiDrmRegistrationData {{ gpu: &g17 }}),
        "G17 Gpu must remain admitted by File::supports_user_memory()");
    assert!(File::supports_user_memory(&driver::AsahiDrmRegistrationData {{ gpu: &g16 }}),
        "G16 Gpu must remain admitted by File::supports_user_memory()");
    assert!(!File::supports_user_memory(&driver::AsahiDrmRegistrationData {{ gpu: &g15 }}),
        "G15 Gpu must stay excluded from File::supports_user_memory()");
    assert!(!File::supports_user_memory(&driver::AsahiDrmRegistrationData {{ gpu: &legacy }}),
        "Legacy GPUs must stay excluded from File::supports_user_memory()");

    assert!({str(has_feature_wire).lower()}, "get_params() must advertise USERPTR and USERPTR_NO_MEMLOCK");
    assert!({str(has_ioctl_gate).lower()}, "gem_userptr() must gate on supports_user_memory()");
    assert!({str(has_mmap_guard).lower()}, "gem_mmap_offset() must refuse user-memory objects");
    assert!({str(has_cached_guard).lower()}, "vm_bind_g17/held_user_sg_table must reject BIND_CACHED on userptr");
    assert!({str(has_ro_guard).lower()}, "held_user_sg_table must enforce EACCES for writable bind of RO userptr");
    assert!({str(has_held_sg_guard).lower()}, "held_sg_table must refuse user-memory objects for driver/firmware mappings");
    assert!({str(has_timestamp_guard).lower()}, "timestamp resolution must route through gem::held_sg_table()");
    assert!({str(g18_tracked).lower()}, "G18DrmGpu::tracked_submission() must route binds through vm_bind_g17()");

    println!("ok: g18 userptr admission and guard tests passed");
}}
"""

    with tempfile.TemporaryDirectory() as td:
        src = Path(td) / "test.rs"
        exe = Path(td) / "test"
        src.write_text(rust_src)
        subprocess.run(
            [
                "rustc",
                "--edition=2021",
                "--cfg",
                "CONFIG_DRM_ASAHI_G16",
                "--cfg",
                "CONFIG_DRM_ASAHI_G18",
                str(src),
                "-o",
                str(exe),
            ],
            check=True,
        )
        run = subprocess.run([str(exe)])
        return run.returncode


if __name__ == "__main__":
    sys.exit(main())
