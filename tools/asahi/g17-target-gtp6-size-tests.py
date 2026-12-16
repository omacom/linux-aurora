#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Host unit and mutation tests for G17 Target GTP6_SIZE and bounded WC clears.

Compiles the real `g17/buffer/target.rs` and `g17/fw/m5/target.rs` modules with
`rustc --test` against an in-memory `KernelObject` shim so the exact production
`Layout`, `GTP6_SIZE`, `Target::gtp_va`, and `Target::prepare` clearing logic
executes directly on the host.
"""
import argparse
import subprocess
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2] / 'drivers/gpu/drm/asahi'
G17 = ROOT / 'g17'


def mutate_once(src: str, old: str, new: str, name: str) -> str:
    assert old in src, f'mutation {name!r} target snippet not found'
    return src.replace(old, new, 1)


def build_and_run(mutation: str | None = None):
    target_rs = (G17 / 'buffer/target.rs').read_text()
    m5_target_rs = (G17 / 'fw/m5/target.rs').read_text()

    target_rs = target_rs.replace(
        'use kernel::prelude::*;',
        'use crate::kernel::prelude::*;',
    )
    target_rs = target_rs.replace(
        '#[kernel::macros::kunit_tests(asahi_g17_target_capacity)]',
        '#[cfg(test)]',
    )

    if mutation == 'divisor-24':
        target_rs = mutate_once(
            target_rs,
            '/ 0x1800 * 8 + 8',
            '/ 24 * 8 + 8',
            mutation,
        )
    elif mutation == 'below-macos-floor':
        target_rs = mutate_once(
            target_rs,
            'const GTP6_MACOS_MIN: usize = 0x1c00;',
            'const GTP6_MACOS_MIN: usize = 0x400;',
            mutation,
        )
    elif mutation == 'under-clear-used':
        target_rs = mutate_once(
            target_rs,
            'Ok(aligned(used, RECORD_CLEAR_ALIGN)?.min(stride))',
            'Ok(used.saturating_sub(0x100).min(stride))',
            mutation,
        )
    elif mutation == 'page-round-used':
        target_rs = mutate_once(
            target_rs,
            'Ok(aligned(used, RECORD_CLEAR_ALIGN)?.min(stride))',
            'Ok(aligned(used, mmu::UAT_PGSZ)?.min(stride))',
            mutation,
        )
    elif mutation is not None:
        raise ValueError(f'unknown mutation: {mutation}')

    # Append host-side Target::prepare and cross-module verification tests
    # inside target.rs so they can inspect private fields and backings directly.
    extra_tests = r'''
#[cfg(test)]
mod host_target_tests {
    use super::*;
    use crate::driver::AsahiDrmDevice;
    use crate::g17::fw::m5::target::TargetSlices;
    use crate::mmu;

    fn make_pass(width: u32, height: u32, layers: u16, uw: u8, uh: u8) -> RenderPass {
        let mut p: RenderPass = unsafe { core::mem::zeroed() };
        p.width = width;
        p.height = height;
        p.layers = layers;
        p.utile_width = uw;
        p.utile_height = uh;
        p
    }

    #[test]
    fn gtp6_derived_matches_m5_target_slices_formula() {
        let pb_bytes = cfg::TVB_MAX_BLOCKS * cfg::TVB_BLOCK_SIZE;
        let m5 = TargetSlices::new(0x1000, 0x1000, 1, 4, GTP_SLOTS as u32, pb_bytes).unwrap();
        assert_eq!(GTP6_DERIVED, m5.sizes[6]);
        assert_eq!(GTP6_DERIVED, 0x800);
        assert_eq!(GTP6_SIZE, 0x1c00);
        assert!(GTP6_SIZE >= 0x1c00, "must preserve macOS M4 Pro/Max 0x1c00 floor");
        assert!(GTP6_SIZE < 0x1_0000, "must not suffer 256x / 24 inflation");
    }

    #[test]
    fn all_gtp_regions_fit_aligned_and_disjoint_across_m4_profiles() {
        let dev = AsahiDrmDevice;
        let vm = mmu::Vm::new();
        let sizes = [
            (80, 45),
            (640, 360),
            (1280, 720),
            (1728, 1117),
            (1920, 1080),
            (2560, 1440),
            (3456, 2234),
            (10240, 10240),
        ];
        for (w, h) in sizes {
            for (uw, uh) in [(32, 32), (32, 16), (16, 16)] {
                for layers in [1u16, 2u16] {
                    for clusters in [1u32, 2u32, 4u32] {
                        let p = make_pass(w, h, layers, uw, uh);
                        let layout = Layout::new(&p, clusters, RegisterPrograms::V25G83).unwrap();
                        if layout.tpc_capacity().is_err() {
                            continue;
                        }
                        let shared_cap = layout.tpc_capacity().unwrap();
                        let meta_cap = layout.meta_capacity().unwrap();
                        let split = layout.meta_base();

                        // Check meta size is bounded (not 407.5 KiB inflated).
                        let meta_active = layout.tpc_end - layout.gtp[4].unwrap();
                        if clusters <= 2 {
                            assert!(
                                meta_active <= 0x3300,
                                "2-cluster meta_active too big: {:#x}",
                                meta_active
                            );
                        } else if w <= 3456 && h <= 2234 {
                            assert!(
                                meta_active <= 0x9600,
                                "4-cluster meta_active too big: {:#x}",
                                meta_active
                            );
                        }

                        // Verify every sub-buffer in gtp[0..8] is aligned, in bounds,
                        // and strictly non-overlapping with the next sub-buffer.
                        let utiles = (32 / uw as usize) * (32 / uh as usize);
                        let tiles_x = (w as usize).div_ceil(32);
                        let tiles_y = (h as usize).div_ceil(32);
                        let [meta2, meta3, meta4, meta1] = if clusters > 2 {
                            let meta1_blocks = (aligned(tiles_x, 2).unwrap()
                                * aligned(tiles_y, 4).unwrap()
                                * utiles)
                                .div_ceil(0x1980);
                            [
                                GTP_MULTI_CLUSTER_SIZES[0],
                                GTP_MULTI_CLUSTER_SIZES[1],
                                GTP_MULTI_CLUSTER_SIZES[2].max(GTP6_SIZE),
                                aligned(meta1_blocks * META1_BLOCK_SIZE, 0x80)
                                    .unwrap()
                                    .max(META1_MIN_SIZE),
                            ]
                        } else {
                            GTP_FIXED_SIZES
                        };
                        let gtp_sizes = [
                            layout.tpc_size,
                            layout.tilemap_size * 64,
                            if layers > 1 { 0x4000 } else { 0 },
                            0,
                            meta2,
                            meta3,
                            meta4,
                            meta1,
                        ];
                        let mut prev_end = 0usize;
                        for (i, (&align, &sz)) in GTP_ALIGNMENTS.iter().zip(&gtp_sizes).enumerate() {
                            if let Some(off) = layout.gtp[i] {
                                assert!(sz > 0, "gtp[{i}] present with zero size");
                                assert_eq!(off % align, 0, "gtp[{i}] unaligned");
                                assert!(off >= prev_end, "gtp[{i}] overlaps previous region");
                                if i < 4 {
                                    assert!(off + sz <= layout.shared_end(), "gtp[{i}] crossed into meta");
                                    assert!(off + sz <= shared_cap, "gtp[{i}] past tpc_capacity");
                                } else {
                                    assert!(off >= split, "gtp[{i}] before meta_base");
                                    assert_eq!((off - split) % align, 0, "gtp[{i}] meta offset unaligned");
                                    assert!(off + sz - split <= meta_cap, "gtp[{i}] past meta_capacity");
                                    assert!(off + sz <= layout.tpc_end, "gtp[{i}] past tpc_end");
                                }
                                prev_end = off + sz;
                            } else {
                                assert_eq!(sz, 0, "gtp[{i}] missing despite non-zero size");
                            }
                        }

                        // Validate Target::gtp_va addresses across rotating ordinals.
                        if w <= 3456 && layers == 1 && uw == 32 && uh == 32 {
                            let target = Target::new(&dev, &vm, &layout, 32).unwrap();
                            let va0 = target.gtp_va(0, &layout).unwrap();
                            let va1 = target.gtp_va(1, &layout).unwrap();
                            let va32 = target.gtp_va(32, &layout).unwrap();
                            // Shared TPC/tilemap sub-buffers stay constant across ordinals.
                            assert_eq!(va0[0], va1[0]);
                            assert_eq!(va0[1], va1[1]);
                            // Meta sub-buffers rotate per ordinal mod 32 and wrap cleanly.
                            for idx in 4..8 {
                                assert_eq!(va1[idx] - va0[idx], target.meta_stride as u64);
                                assert_eq!(va32[idx], va0[idx]);
                            }
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn target_prepare_clears_exact_256b_span_and_active_meta_only() {
        let dev = AsahiDrmDevice;
        let vm = mmu::Vm::new();
        let big_pass = make_pass(2560, 1440, 1, 32, 32);
        let small_pass = make_pass(80, 45, 1, 32, 32);
        let big = Layout::new(&big_pass, 4, RegisterPrograms::V25G83).unwrap();
        let small = Layout::new(&small_pass, 4, RegisterPrograms::V25G83).unwrap();
        assert!(small.used < mmu::UAT_PGSZ);
        assert!(big.used > mmu::UAT_PGSZ);
        assert!(big.used < aligned(big.used, mmu::UAT_PGSZ).unwrap());

        let mut target = Target::new(&dev, &vm, &big, 4).unwrap();
        let stride = target.stride;

        // Fill records and meta with non-zero sentinel bytes.
        target.records.backing.bytes_mut().fill(0xaa);
        target.meta.as_mut().unwrap().backing.bytes_mut().fill(0xbb);

        // Prepare small pass on ordinal 1 (slot 1): must clear exactly [0..span_small]
        // and NOT round up to UAT_PGSZ (0x4000).
        let span_small = record_clear_span(small.used, stride).unwrap();
        assert_eq!(span_small, 0x1200);
        let _ = target.prepare(1, &small).unwrap();

        let rec = target.records.backing.bytes();
        let slot1 = stride;
        assert!(
            rec[slot1..slot1 + small.used].iter().all(|&b| b == 0),
            "all active bytes in [0..small.used] must be zeroed"
        );
        assert!(
            rec[slot1..slot1 + span_small].iter().all(|&b| b == 0),
            "all bytes in [0..span_small] must be zeroed"
        );
        assert!(
            rec[slot1 + span_small..slot1 + stride].iter().all(|&b| b == 0xaa),
            "bytes past 256B-aligned layout.used must NOT be cleared (avoid page-round WC waste)"
        );
        // Adjacent slot 0 must stay untouched.
        assert!(rec[..stride].iter().all(|&b| b == 0xaa));

        // Verify meta clear zeroed exact [start - split .. tpc_end - split] for slot 1.
        let meta = target.meta.as_ref().unwrap().backing.bytes();
        let mbase = target.meta_offset(1);
        let split = small.meta_base();
        let mstart = mbase + small.gtp[4].unwrap() - split;
        let mend = mbase + small.tpc_end - split;
        assert_eq!(mend - mstart, 0x9580);
        assert!(meta[mstart..mend].iter().all(|&b| b == 0));
        assert!(meta[..target.meta_stride].iter().all(|&b| b == 0xbb));

        // Retire ordinal 1 and reuse slot 1 with the larger 2560x1440 pass (ordinal 5).
        target.retire(1).unwrap();
        target.records.backing.bytes_mut()[slot1..slot1 + stride].fill(0xcc);
        let span_big = record_clear_span(big.used, stride).unwrap();
        assert!(span_big >= big.used);
        assert!(span_big < aligned(big.used, mmu::UAT_PGSZ).unwrap());
        let _ = target.prepare(5, &big).unwrap();

        let rec = target.records.backing.bytes();
        assert!(
            rec[slot1..slot1 + big.used].iter().all(|&b| b == 0),
            "subsequent larger render must zero full [0..big.used]"
        );
        assert!(
            rec[slot1 + span_big..slot1 + stride].iter().all(|&b| b == 0xcc),
            "trailing bytes beyond 256B-aligned big.used must stay untouched"
        );
    }
}
'''
    target_rs = target_rs + extra_tests

    harness = r'''
#![allow(dead_code, unused_imports, unused_variables, unused_parens)]

pub mod kernel {
    pub mod prelude {
        pub type Error = i32;
        pub type Result<T = ()> = core::result::Result<T, Error>;
        pub const EINVAL: Error = -22;
        pub const EOVERFLOW: Error = -75;
        pub const ENOMEM: Error = -12;
        pub const ERANGE: Error = -34;
        pub const EBUSY: Error = -16;
        pub const GFP_KERNEL: u32 = 0;

        pub struct KBox<T>(pub Box<T>);
        impl<T> KBox<T> {
            pub fn new(val: T, _flags: u32) -> Result<Self> {
                Ok(Self(Box::new(val)))
            }
        }
        impl<T> core::ops::Deref for KBox<T> {
            type Target = T;
            fn deref(&self) -> &T { &self.0 }
        }
        impl<T> core::ops::DerefMut for KBox<T> {
            fn deref_mut(&mut self) -> &mut T { &mut self.0 }
        }

        pub struct KVec<T>(pub Vec<T>);
        impl<T> KVec<T> {
            pub fn new() -> Self { Self(Vec::new()) }
            pub fn with_capacity(cap: usize, _flags: u32) -> Result<Self> {
                Ok(Self(Vec::with_capacity(cap)))
            }
            pub fn reserve(&mut self, additional: usize, _flags: u32) -> Result {
                self.0.reserve(additional);
                Ok(())
            }
            pub fn push(&mut self, val: T, _flags: u32) -> Result {
                self.0.push(val);
                Ok(())
            }
            pub fn remove(&mut self, index: usize) -> Result<T> {
                Ok(self.0.remove(index))
            }
        }
        impl<T> core::ops::Deref for KVec<T> {
            type Target = [T];
            fn deref(&self) -> &[T] { &self.0 }
        }
        impl<T> core::ops::DerefMut for KVec<T> {
            fn deref_mut(&mut self) -> &mut [T] { &mut self.0 }
        }
        impl<'a, T> IntoIterator for &'a mut KVec<T> {
            type Item = &'a mut T;
            type IntoIter = core::slice::IterMut<'a, T>;
            fn into_iter(self) -> Self::IntoIter { self.0.iter_mut() }
        }
    }
}

pub mod driver {
    pub struct AsahiDrmDevice;
}

pub mod mmu {
    use core::sync::atomic::{AtomicU64, Ordering};
    pub const UAT_PGSZ: usize = 0x4000;
    pub const PROT_GPU_FW_SHARED_RW: u32 = 0;

    static NEXT_IOVA: AtomicU64 = AtomicU64::new(0x10_5000_0000);

    pub struct Vm;
    impl Vm {
        pub fn new() -> Self { Self }
        pub fn memory_client(&self) -> () { () }
    }

    pub struct KernelMapping {
        iova: u64,
    }
    impl KernelMapping {
        pub fn alloc(size: usize, align: usize) -> Self {
            let aligned = (size + align - 1) & !(align - 1);
            let iova = NEXT_IOVA.fetch_add(aligned as u64, Ordering::Relaxed);
            Self { iova }
        }
        pub fn iova(&self) -> u64 { self.iova }
    }
}

pub mod hw {
    pub mod t8140 {
        pub mod queues {
            pub const RENDER_DEPTH_MAX: u8 = 64;
        }
        pub mod resources {
            pub const TVB_PAGE: u64 = 0x8000;
            pub const TARGET_RECORD_MIN: usize = TVB_PAGE as usize;
            pub const TARGET_RECORD_MAX: usize = 0x80_0000;
            pub const TPC_MIN: usize = 0x3_0000;
            pub const TPC_MAX: usize = 0x200_0000;
            pub const TVB_BLOCK_SIZE: usize = 0x2_0000;
            pub const TVB_BLOCK_SLOTS: usize = 0xd1a;
            pub const TVB_MAX_BLOCKS: usize = TVB_BLOCK_SLOTS - 1;
            pub const TVB_INITIAL_PAGES: [u32; 32] = [0; 32];
        }
    }
}

pub mod g17 {
    pub mod object {
        use crate::driver::AsahiDrmDevice;
        use crate::kernel::prelude::*;

        #[derive(Clone, Copy)]
        pub enum CpuMap {
            WriteCombined,
        }

        pub struct KernelObject {
            data: Vec<u8>,
        }
        impl KernelObject {
            pub fn backing(_dev: &AsahiDrmDevice, size: usize, _cpu: CpuMap) -> Result<Self> {
                Ok(Self { data: vec![0u8; size] })
            }
            pub fn client_backing(_dev: &AsahiDrmDevice, size: usize, _client: ()) -> Result<Self> {
                Ok(Self { data: vec![0u8; size] })
            }
            pub fn size(&self) -> usize { self.data.len() }
            pub fn bytes(&self) -> &[u8] { &self.data }
            pub fn bytes_mut(&mut self) -> &mut [u8] { &mut self.data }
        }
    }

    pub mod fw {
        pub mod render {
            #[derive(Copy, Clone, Debug, PartialEq, Eq)]
            pub enum RegisterPrograms {
                G17P,
                V25G83,
            }
            #[derive(Copy, Clone, Debug)]
            pub struct RenderPass {
                pub width: u32,
                pub height: u32,
                pub layers: u16,
                pub utile_width: u8,
                pub utile_height: u8,
            }
        }
        pub mod m5 {
            #[path = "m5_target.rs"]
            pub mod target;

            pub mod render_registers {
                pub struct TaExtra {
                    pub gtp1: u64,
                    pub gtp2: u64,
                    pub gtp4: u64,
                    pub gtp5: u64,
                    pub gtp6: u64,
                    pub gtp7: u64,
                    pub segment_control: u64,
                    pub segment_index: u64,
                    pub min_free_tvb_pages: u64,
                    pub scs_bracket: u64,
                    pub matrix_bracket: u64,
                    pub j813: bool,
                }
            }
        }
    }

    pub mod buffer {
        use crate::g17::object::KernelObject;
        use crate::kernel::prelude::*;
        use crate::mmu;

        pub struct BlockGeometry;
        impl BlockGeometry {
            pub const M5_COMPACT: core::ops::Range<u64> = 0x10_0000_0000..0x11_0000_0000;
        }

        pub mod compact {
            use crate::g17::object::KernelObject;
            use crate::kernel::prelude::*;
            use crate::mmu;

            #[derive(Clone, Copy)]
            pub enum PairObject {
                Records,
                Tpc,
            }
            impl PairObject {
                pub fn check_room(&self, _vm: &mmu::Vm, _size: usize, _count: usize) -> Result {
                    Ok(())
                }
                pub fn map(
                    &self,
                    _backing: &KernelObject,
                    _vm: &mmu::Vm,
                    range: core::ops::Range<usize>,
                    _prot: u32,
                ) -> Result<mmu::KernelMapping> {
                    Ok(mmu::KernelMapping::alloc(range.end - range.start, mmu::UAT_PGSZ))
                }
            }
        }

        pub fn compact_alias(
            _backing: &KernelObject,
            _vm: &mmu::Vm,
            range: core::ops::Range<usize>,
            align: u64,
            _prot: u32,
            _page: usize,
        ) -> Result<mmu::KernelMapping> {
            Ok(mmu::KernelMapping::alloc(range.end - range.start, align as usize))
        }

        pub fn append_reserved<T>(vec: &mut KVec<T>, val: T) {
            vec.0.push(val);
        }

        #[path = "target.rs"]
        pub mod target;
    }
}
'''

    with tempfile.TemporaryDirectory() as tmp:
        td = Path(tmp)
        (td / 'g17').mkdir()
        (td / 'g17/fw').mkdir()
        (td / 'g17/fw/m5').mkdir()
        (td / 'g17/buffer').mkdir()
        (td / 'g17/fw/m5/m5_target.rs').write_text(m5_target_rs)
        (td / 'g17/buffer/target.rs').write_text(target_rs)
        (td / 'lib.rs').write_text(harness)
        bin_path = td / 'tests'
        subprocess.run(
            ['rustc', '--edition=2021', '--test', str(td / 'lib.rs'), '-o', str(bin_path)],
            check=True,
        )
        res = subprocess.run([str(bin_path), '--nocapture'], capture_output=True, text=True)
        if res.returncode != 0:
            print(res.stdout)
            print(res.stderr)
            raise SystemExit(res.returncode)
        print(res.stdout.strip().splitlines()[-1])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--mutation', default=None)
    args = ap.parse_args()
    build_and_run(args.mutation)


if __name__ == '__main__':
    main()
