// SPDX-License-Identifier: GPL-2.0-only

//! Wire-accurate InitData builders for:
//!   - Classic 27.2 (26B123: M4 T8132, M3 Pro T6030, M3 T8122)
//!   - SKSM HAL200 (26A428: A18 Pro T8140, M4 Pro/Max)
//!   - SKSM HAL300 (27.0/27.2/27.3: M5, M5 Pro/Max/Ultra)

use crate::abi::{
    self, fill_words, put_u16, put_u32, put_u64, AbiProfile, FwAbiId, FwChanEntry, FwDevctlRec,
    FwEventRecord, FwRegmapEntry, FwRingState, FwRoot, FwUatLevel, SksmWorkSlot,
};
use crate::chip::{
    ChipSpec, ClassicLayout, OppTable, Topology, CHIP_F_DUAL_ASC, CHIP_F_IDLE_POWER_OFF, PAGE_MASK,
    PAGE_SHIFT, PAGE_SIZE,
};
use crate::uat::{
    Uat, PTE_FW_MMIO_RO, PTE_FW_MMIO_RW, PTE_FW_SHARED_RW, PTE_GPU_FW_SHARED_RW, PTE_GPU_SHARED_RW,
};

macro_rules! wr {
    ($b:expr; $($k:ident $o:expr => $v:expr),* $(,)?) => {{
        $(wr!(@o $b, $k, $o, $v);)*
    }};
    (@o $b:expr, w, $o:expr, $v:expr) => { put_u16($b, $o, $v); };
    (@o $b:expr, d, $o:expr, $v:expr) => { put_u32($b, $o, $v); };
    (@o $b:expr, q, $o:expr, $v:expr) => { put_u64($b, $o, $v); };
}

pub(crate) const FW_MMIO_APERTURE_42BIT: u64 = 0xffff_fc21_8000_0000;
pub(crate) const FW_SCRATCH_VA_42BIT: u64 = 0xffff_fc21_8100_0000;
pub(crate) const CLASSIC_HOST_END: u64 = 0xffff_fc2f_fc00_0000;
pub(crate) const CLASSIC_LOWER_UMA_VA: u64 = 0x70_0000_0000;
pub(crate) const CLASSIC_LOWER_PARAM_VA: u64 = 0x70_0000_8000;
pub(crate) const CLASSIC_LOG_BUF_SIZE: usize = 0x10000;
pub(crate) const CLASSIC_PRIV_CLUSTER_SIZE: usize = 0x100000;

pub(crate) const LOW_PB_DESCRIPTORS: u64 = 0x70_0183_8000;
pub(crate) const LOW_PAGE_POOL_DESCRIPTORS: u64 = 0x70_0184_0000;
pub(crate) const COMMON26_LOW_PB_DESCRIPTORS: u64 = 0x72_0183_8000;
pub(crate) const COMMON26_LOW_PAGE_POOL_DESCRIPTORS: u64 = 0x72_0184_0000;
pub(crate) const COMMON26_LOW_COMP_BASE: u64 = 0x72_0184_8000;
pub(crate) const LOW_COMPLETION_RINGS: [u64; 2] = [0x70_03f0_0000, 0x70_03f2_8000];
pub(crate) const LOW_RENDER_PAGE_LIST: u64 = 0x70_0000_0000;
pub(crate) const LOW_COMPUTE_POOL_PAGE_LIST: u64 = 0x70_0200_0000;
/// Primary StatusA offset inside `priv_cluster` for Common 26B123 (`0x00f180`).
pub(crate) const COMMON26B123_PRI_STATUS_A_OFF: usize = 0x00f180;

pub(crate) fn populate_mmio_regmap(
    spec: &ChipSpec, sgx_phys: u64, uat: Option<&Uat>, hw: &mut [u8],
) {
    let entry_sz = core::mem::size_of::<FwRegmapEntry>();
    if hw.len() < 0x640 + 53 * entry_sz {
        return;
    }

    let profile = spec.mmio;
    let wins = profile.windows;
    let max_slots = profile.max_slots as usize;
    let force_rw_pte = profile.force_rw_pte;
    let empty_rw_mask = profile.empty_rw_mask;
    let sgx_base_pa = if sgx_phys != 0 { sgx_phys } else { spec.default_sgx_phys };

    let mut cursor_va = FW_MMIO_APERTURE_42BIT;

    for w in wins {
        let slot = w.slot as usize;
        if slot >= max_slots {
            continue;
        }
        let pa = |i: usize| {
            if w.sgx_rel {
                sgx_base_pa + w.instance(i)
            } else {
                w.instance(i)
            }
        };
        let base_pa = pa(0);
        let subpage = base_pa & ((PAGE_SIZE as u64) - 1);
        let va_start = cursor_va + subpage;
        let total_sz = w.elem_size * w.count() as u32;

        if let Some(u) = uat {
            let mut map_va = cursor_va;
            let pte_attr = if force_rw_pte || w.rw { PTE_FW_MMIO_RW } else { PTE_FW_MMIO_RO };
            for inst in 0..w.count() {
                let inst_pa = pa(inst) & PAGE_MASK;
                let map_sz =
                    (subpage + u64::from(w.elem_size) + (PAGE_SIZE as u64) - 1) & PAGE_MASK;
                let _ = u.map_kernel_fw_range(map_va - spec.ttb1_base, inst_pa, map_sz, pte_attr);
                map_va += map_sz;
            }
        }

        let off = 0x640 + slot * entry_sz;
        wr!(hw;
            q off => base_pa, q off + 0x08 => va_start, d off + 0x10 => total_sz,
            d off + 0x14 => w.elem_size, q off + 0x18 => u64::from(w.tag),
            d off + 0x20 => if w.rw { 2 } else { 0 }, d off + 0x24 => 0,
        );

        let aligned_end = ((subpage + u64::from(total_sz) + (PAGE_SIZE as u64) - 1) & PAGE_MASK)
            + (PAGE_SIZE as u64);
        cursor_va = (cursor_va + aligned_end + 0x7fff) & !0x7fff;
    }

    for s in 0..max_slots.min(64) {
        if (empty_rw_mask & (1u64 << s)) != 0 {
            put_u32(hw, 0x640 + s * entry_sz + 0x20, 2);
        }
    }
}

fn fill_uat_level(shift: u8, entries: u16, pa_mask: u64) -> FwUatLevel {
    FwUatLevel {
        config: [8, PAGE_SHIFT as u8, PAGE_SHIFT as u8, shift],
        entries: entries.to_le(),
        page_size: (PAGE_SIZE as u16).to_le(),
        unk_08: 1u64.to_le(),
        pa_mask: pa_mask.to_le(),
        va_mask: ((u64::from(entries) - 1) << shift).to_le(),
    }
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn fill_fw_root(
    dst: &mut [u8], spec: &ChipSpec, prof: &AbiProfile, region_a_va: u64, main_cfg_va: u64,
    region_c_va: u64, status_a_va: u64, status_b_va: u64, extra0_va: u64, extra1_va: u64,
    role: u32,
) {
    let l1_entries: u16 = crate::uat::L1_ENTRIES as u16;
    let pa_mask: u64 = (1u64 << crate::uat::UAT_OAS_BITS) - (PAGE_SIZE as u64);
    let root = FwRoot {
        version: abi::root_version_word(spec, prof).to_le(),
        region_a_va: region_a_va.to_le(),
        reserved_10: 0,
        main_config_va: main_cfg_va.to_le(),
        region_c_va: region_c_va.to_le(),
        role: role.to_le(),
        flag_2c: 1u32.to_le(),
        page_size: (PAGE_SIZE as u16).to_le(),
        page_bits: PAGE_SHIFT as u8,
        num_levels: 3,
        levels: [
            fill_uat_level(36, l1_entries, pa_mask),
            fill_uat_level(25, 2048, pa_mask),
            fill_uat_level(14, 2048, pa_mask),
        ],
        reserved_94: [0; 0x14],
        status_a_va: status_a_va.to_le(),
        status_b_va: status_b_va.to_le(),
        power_state_va: extra0_va.to_le(),
        dynamic_va: extra1_va.to_le(),
    };
    let sz = core::mem::size_of::<FwRoot>();
    // SAFETY: `FwRoot` is a `#[repr(C, packed)]` plain-old-data struct.
    let bytes = unsafe {
        core::slice::from_raw_parts(core::ptr::from_ref::<FwRoot>(&root).cast::<u8>(), sz)
    };
    dst[..sz].copy_from_slice(bytes);
}

#[rustfmt::skip]
static G17P_POWER_HEAD: &[(usize, u32, usize)] = &[
    (0x4, 0x5dc00, 2), (0x10, 4, 1), (0x14, 0x3f80_0000, 1), (0x2c, 1, 2), (0x40, 0x64, 1),
    (0x44, 1, 1), (0x48, 0x3e8, 1), (0x50, 0x64, 1), (0x60, 4, 1), (0x64, 0x3f80_0000, 1),
    (0x6c, 1, 2), (0x80, 0x64, 1), (0x84, 1, 1), (0x88, 0x3e8, 1), (0x90, 0x64, 1),
    (0xc0, 0x3f82_8f5c, 11), (0x9b8, 0x271, 1), (0x9c4, 0x3f7f_2e9f, 1), (0x9cc, 0x3b51_6154, 1),
    (0x9d4, 0x3ca5_9586, 1), (0x9e0, 0x4615_3800, 1), (0x9e4, 0x40a9_0fdb, 1),
    (0x9ec, 0xbdd6_7344, 1), (0x9f0, 0x28, 1), (0x9f4, 0x3e8, 2), (0xa04, 0x254e, 1),
    (0xa38, 0x3e8, 1), (0xa70, 4, 1), (0xa84, 0x3f80_0000, 1), (0xa8c, 0x40cc_cccd, 1),
    (0xa98, 0x4780_0000, 1), (0xa9c, 0x3f00_0000, 1), (0xaa8, 0x28, 1), (0xaac, 0x3e8, 1),
    (0xabc, 0x254e, 1), (0xac8, 0x10, 1), (0xad0, 0x5dc00, 1), (0xb28, 0x5c, 1), (0xb30, 0x64, 1),
    (0xb34, 0x22, 1), (0xb38, 6, 1), (0xb40, 6, 1), (0xb44, 1, 1), (0xb4c, 0x3f4c_cccd, 1),
    (0xb50, 0x3f7d_f3b6, 1), (0xb54, 0x3e4c_cccd, 1), (0xb58, 0x3c03_126f, 1),
    (0xb5c, 0x3f69_d4d8, 2), (0xb68, 0x42be_0000, 1), (0xb6c, 0x4064_f5c3, 2),
    (0xb74, 0x4117_9436, 1), (0xb78, 0x64, 1), (0xb7c, 0x3e8, 1), (0xb80, 0x64, 1),
    (0xb8c, 0x5c, 1), (0xbc0, 0x64, 1), (0xbe0, 0x401, 1), (0xbe4, 0x6400, 1),
    (0xbec, 0x1f4000, 1), (0xbf0, 0xc800, 1), (0xbf4, 0xfa000, 1), (0xbf8, 0xc800, 1),
    (0xbfc, 0x7d000, 1), (0xc00, 0xc800, 1), (0xc04, 0x3e800, 1), (0xc08, 0xc800, 1),
    (0xc0c, 0x100, 1), (0xc64, 1, 1), (0xc90, 1, 1), (0x1c94, 0xff00_0000, 1),
    (0x1c98, 0xff7f_ff7f, 74),
];

#[rustfmt::skip]
static G17P_POWER_TAIL: &[(usize, u32, usize)] = &[
    (0x0, 0xff7f_ff7f, 181), (0x2d4, 0x007f_ff7f, 1), (0x4d8, 0x4780_0000, 1),
    (0x4dc, 0x4220_0000, 1), (0x4e0, 0x447a_0000, 1), (0x4e4, 0x5be, 1), (0x4f8, 0x28, 1),
    (0x500, 0x42c8_0000, 1), (0x504, 0x3e8, 1), (0x50c, 0x3f4c_cccd, 1), (0x510, 0x3e4c_cccd, 1),
    (0x550, 0x82a, 1), (0x558, 8000, 1), (0x560, 4, 1), (0x574, 0x3f80_0000, 1),
    (0x57c, 0x4116_0419, 1), (0x588, 0x4780_0000, 1), (0x58c, 0x41a2_b852, 1), (0x598, 0x28, 1),
    (0x59c, 0x3e8, 2), (0x5ac, 11000, 1), (0x5e0, 0x3e8, 1), (0x7fc, 0x4200_0006, 1),
    (0xa10, 0xb852_0000, 1), (0xa14, 0x3f7e, 1), (0xa18, 0xd70a_0000, 1), (0xa1c, 0x3ba3, 1),
    (0xa24, 0x43c8, 1), (0xa30, 0x4780, 1), (0xa34, 0x42c8, 1), (0xa3c, 0x0384_bac8, 1),
    (0xa40, 0x03e8_0000, 2), (0xa4c, 0x8000_0000, 1), (0xa50, 0x26ac_453b, 1),
    (0xa84, 0x03e8_0000, 1), (0xaa0, 0x00c8_0000, 1), (0xb58, 0x3e8, 1), (0xb6c, 1, 1),
    (0xba0, 0x101, 1), (0xba4, 0x400, 1), (0xbbc, 0x23f00, 1), (0xbc0, 0x100, 2),
    (0xbdc, 0x24000, 1), (0xbe0, 0x100, 2), (0xbfc, 0x24100, 1), (0xc48, 1, 1),
    (0xc50, 0x254e, 3), (0xc68, 0x3f80_0000, 1), (0xc6c, 4, 1), (0xc70, 0x10, 1),
    (0xc74, 0x5dc00, 1), (0xd44, 0x3c, 1), (0xd50, 0x3f6e_eeef, 1), (0xd58, 0x3d88_8889, 1),
    (0xd60, 0x3f00_0000, 1), (0xd6c, 0x4780_0000, 1), (0xd70, 0x4088_0000, 1), (0xd7c, 0x28, 1),
    (0xd80, 0x3e8, 2), (0xd8c, 0x4615_3800, 1), (0xd90, 0x254e, 1), (0xd9c, 0xf0, 1),
    (0xda4, 0x57e400, 1), (0xdc4, 0x3e8, 1), (0xe04, 1, 1), (0xed4, 0x32, 1), (0xed8, 1, 1),
    (0xee0, 0x3f63_8e39, 1), (0xee4, 0x3f2a_aaab, 1), (0xee8, 0x3de3_8e39, 1),
    (0xeec, 0x3eaa_aaab, 1), (0xef0, 0xbf4c_cccd, 2), (0xefc, 0x4780_0000, 1),
    (0xf00, 0xc0a0_0000, 2), (0xf0c, 0x64, 1), (0xf10, 0x3e8, 1), (0xf14, 0x64, 1),
    (0xf1c, 0x467a_0000, 1), (0xf20, 0x578, 1), (0xf2c, 0x90, 1), (0xf30, 0x30, 1),
    (0xf34, 0x34bc00, 1), (0xf3c, 0x119400, 1), (0xf48, 0x4780_0000, 1), (0xf70, 0x3e80, 1),
    (0xf74, 2, 1), (0xf78, 0x9c4, 1), (0xf7c, 0x20d, 1), (0xf80, 2, 1), (0xf84, 4, 1),
    (0xf88, 0x32, 1), (0xfb8, 0x4780_0000, 1), (0xfc8, 0x28, 1), (0xfcc, 0x3e8, 1),
];

#[rustfmt::skip]
static G17P_POWER_STATE: &[(usize, u32, usize)] = &[
    (0x10, 0xf, 1), (0x14, 0x3f00_0000, 1), (0x18, 0x4088_0000, 1), (0x1c, 0x28, 1), (0x20, 1, 1),
    (0xc8, 11000, 1), (0xcc, 8000, 1), (0xd8, 0x41a2_b852, 1), (0xdc, 0x4116_0419, 1),
    (0xf0, 0x26ac, 1), (0xf4, 0xc8, 1), (0x108, 0x42c8_0000, 1), (0x10c, 0x43c8_0000, 1),
    (0x110, 0xc8, 1), (0x128, 1, 1), (0x12c, 0x2616, 1), (0x130, 0x3f00_0000, 1),
    (0x134, 0x40cc_cccd, 1), (0x14c, 1, 1), (0x1c0, 1, 2), (0x1c8, 4, 1), (0x1cc, 1, 4),
    (0x4e4, 1, 1), (0x4e8, 0x1f4, 1), (0x4ec, 6, 1), (0x4f0, 0x30d4, 6), (0x51c, 0x30d4, 5),
    (0x530, 1, 1), (0x58c, 6, 1), (0x590, 0xdac, 1), (0x594, 0x3e8, 1), (0x598, 0xbb8, 1),
    (0x59c, 0x64, 1), (0x5cc, 1, 1), (0x5d0, 4, 1), (0x5dc, 0x1f40, 1), (0x5e0, 0xc8, 1),
    (0x5e4, 0xfa0, 1), (0x5e8, 0xc8, 1), (0x5ec, 0x7d0, 1), (0x5f0, 0xc8, 1), (0x5f4, 0x3e8, 1),
    (0x5f8, 0xc8, 1), (0x604, 0x4170_0000, 1), (0x608, 0x40a0_0000, 1), (0x60c, 0x20, 1),
    (0x610, 0x3e8, 1), (0x620, 0x384, 1),
];

#[rustfmt::skip]
static G17P_HW_AUX: &[(usize, u32, usize)] = &[
    (0xac, 6, 1), (0xb8, 1, 1), (0x174, 0xac00_0000, 1), (0x178, 0xe800_000d, 1),
    (0x17c, 0xb800_0003, 1), (0x180, 0xe800_000b, 1), (0x184, 0xe800_0003, 1),
    (0x188, 0x6400_0003, 1), (0x18c, 0x2000_0000, 1), (0x1b4, 4, 1), (0x1c0, 0x3f78_0000, 1),
    (0x1c8, 0x3d00_0000, 1), (0x1d0, 0x40a0_0000, 1), (0x1dc, 0x4780_0000, 1),
    (0x1e0, 0x4170_0000, 1), (0x1ec, 0x384, 1), (0x1f0, 0x3e8, 2), (0x200, 0x3e8, 1),
    (0x234, 0x3e8, 1), (0x274, 0x64, 1), (0x290, 0x82a, 1), (0x298, 0x7d, 1), (0x29c, 1, 1),
    (0xee0, 0x18ae, 1), (0xee8, 1, 1), (0x2eec, 0x41c8_cccd, 2), (0x35e4, 1, 1),
    (0x35e8, 0x1f4, 1), (0x35ec, 6, 1), (0x35f0, 0x30d4, 6), (0x3608, 0xfa0, 1),
    (0x361c, 0x30d4, 5), (0x3630, 1, 1), (0x37a8, 1, 1), (0x37b4, 0x424c_cccd, 1),
    (0x37f4, 0x4406_8000, 1), (0x3834, 0x41c9_999a, 1), (0x38e0, 0x186a, 1),
];

#[rustfmt::skip]
static G17P_SEC_CFG: &[(usize, u32, usize)] = &[
    (0x14, 1, 1), (0x2c, 1, 2), (0x40, 1, 1), (0x4c, 1, 1), (0x50, 0x186a, 1),
];

#[derive(Copy, Clone, Default)]
pub(crate) struct FwBuf {
    pub(crate) cpu: *mut u8,
    pub(crate) pages_ptr: *const u64,
    pub(crate) nr_pages: usize,
    pub(crate) gpu_va: u64,
    pub(crate) size: usize,
}

impl FwBuf {
    pub(crate) const fn empty() -> Self {
        Self {
            cpu: core::ptr::null_mut(),
            pages_ptr: core::ptr::null(),
            nr_pages: 0,
            gpu_va: 0,
            size: 0,
        }
    }

    #[inline]
    #[allow(clippy::mut_from_ref)]
    /// # Safety
    /// Caller must ensure exclusive mutable access to `self.cpu[..self.size]`.
    pub(crate) unsafe fn as_mut_slice(&self) -> &mut [u8] {
        // SAFETY: `cpu` is a valid coherent allocation of `size` bytes owned by `InitData`;
        unsafe { core::slice::from_raw_parts_mut(self.cpu, self.size) }
    }

    #[inline]
    pub(crate) fn pages(&self) -> &[u64] {
        if self.pages_ptr.is_null() || self.nr_pages == 0 {
            &[]
        } else {
            // SAFETY: `pages_ptr` points into backing `FwObj::pages` for `InitData` lifetime.
            unsafe { core::slice::from_raw_parts(self.pages_ptr, self.nr_pages) }
        }
    }

    #[inline]
    pub(crate) fn pages_slice(&self, byte_off: usize, byte_len: usize) -> &[u64] {
        let all = self.pages();
        let start = byte_off >> PAGE_SHIFT;
        let count = (byte_len + PAGE_SIZE - 1) >> PAGE_SHIFT;
        let end = start.saturating_add(count).min(all.len());
        if start >= end {
            &[]
        } else {
            &all[start..end]
        }
    }
}

pub(crate) struct InitData {
    pub(crate) profile: &'static AbiProfile,
    pub(crate) root: FwBuf,
    pub(crate) region_a: FwBuf,
    pub(crate) fwctl: FwBuf,
    pub(crate) log_buf: FwBuf,
    pub(crate) bundle: FwBuf,
    pub(crate) priv_cluster: FwBuf,
    pub(crate) hwdata_b: FwBuf,
    pub(crate) policy: FwBuf,
    pub(crate) qos: FwBuf,
    pub(crate) zero_page: FwBuf,
    pub(crate) pb_desc: FwBuf,
    pub(crate) page_pool_desc: FwBuf,
    pub(crate) comp_ring0: FwBuf,
    pub(crate) comp_ring1: FwBuf,
    pub(crate) lower_uma: FwBuf,
    pub(crate) lower_param: FwBuf,

    pub(crate) pri_ctrl_state: *mut FwRingState,
    pub(crate) sec_ctrl_state: *mut FwRingState,
    pub(crate) pri_devctl_ring: *mut FwDevctlRec,
    pub(crate) sec_devctl_ring: *mut FwDevctlRec,
    pub(crate) event_state: *mut FwRingState,
    pub(crate) event_ring: *mut FwEventRecord,
    pub(crate) sec_event_state: *mut FwRingState,
    pub(crate) sec_event_ring: *mut FwEventRecord,
    pub(crate) work_states: [*mut FwRingState; 12],
    pub(crate) work_rings: [*mut SksmWorkSlot; 12],
    pub(crate) ready_ctrl_word: *mut u32,
    pub(crate) pri_devctl_prod: u32,
}

// SAFETY: Buffers are coherent device-lifetime memory synchronized by per-ring / DevCtl locks.
unsafe impl Send for InitData {}
// SAFETY: Concurrent access is strictly partitioned across distinct rings and atomic words.
unsafe impl Sync for InitData {}

fn populate_g17p_hwdata(
    spec: &ChipSpec, opp: &OppTable, hw: &mut [u8], rc: &mut [u8], comp0_va: u64, comp1_va: u64,
    qos_va: u64,
) {
    const UNK_E0: [u16; 24] = [
        0x2008, 0, 0, 0, 0, 0x2008, 0, 0, 0, 0, 0x2008, 0, 0x24cb, 0, 0x2cfa, 0xc98a, 0x24cb,
        0xf4f6, 0xe917, 0x1877, 0x24cb, 0x38d9, 0, 0xbdab,
    ];
    const UNK_2D8: [u16; 12] = [
        0x2000, 0xfff8, 0x2cdb, 0xd32d, 0x2000, 0xf500, 0xe926, 0x21da, 0x2000, 0x38b6, 8, 0xc742,
    ];
    const UNK_3E0: [u16; 24] = [
        0x7fe0, 0, 0, 0, 0, 0x7fe0, 0, 0, 0, 0, 0x7fe0, 0, 0x8000, 0, 0, 0, 0, 0x8000, 0, 0, 0, 0,
        0x8000, 0,
    ];
    const UNK_5D8: [u16; 12] = [
        0x2645, 0x4b23, 0x0e98, 0, 0xea5f, 0xd5a2, 0x3fff, 0x4000, 0x4000, 0xca5e, 0xf5a2, 0x4000,
    ];
    #[rustfmt::skip]
    const FIXED: &[(usize, u32)] = &[
        (0x0e94, 1), (0x0e98, 1), (0x0ea0, 1), (0x0ea4, 1), (0x0eb8, 1), (0x0ec0, 1), (0x0ec8, 1),
        (0x0ed0, 0x5dc0), (0x0ed4, 1), (0x0ed8, 0x10), (0x0ee0, 1), (0x0ee4, 1), (0x0ee8, 1),
        (0x0f04, 0x1f), (0x0f24, 4), (0x0f34, 1), (0x0f38, 1), (0x0f4c, 0x31), (0x0f6c, 1),
        (0x0f88, 6), (0x0f8c, 1), (0x0fac, 1), (0x0fb8, 0x1e), (0x0fbc, 4), (0x0fc0, 6),
        (0x2544, 4), (0x2548, 6), (0x254c, 3), (0x2550, 7), (0x2554, 7), (0x2568, 5), (0x2570, 1),
        (0x2594, 1), (0x2598, 1), (0x259c, 1), (0x25a4, 1), (0x25a8, 1), (0x25ac, 1), (0x25f4, 1),
        (0x2600, 1), (0x2608, 1), (0x2610, 0x100), (0x26b4, 1), (0x26b8, 1), (0x26e8, 1),
        (0x3d98, u32::MAX), (0x3db0, u32::MAX),
    ];
    const STATES_A: [usize; 11] = [0, 1, 2, 3, 4, 5, 7, 9, 11, 13, 15];
    const STATES_B: [usize; 11] = [0, 1, 2, 3, 4, 5, 6, 8, 10, 12, 14];
    const REL_A: [u32; 11] = [0, 15, 22, 29, 42, 56, 74, 86, 90, 92, 100];
    const REL_B: [u32; 11] = [0, 0, 13, 24, 40, 52, 63, 73, 83, 88, 100];

    wr!(hw;
        q 0x00 => 0x6f_0000_0000, q 0x08 => 0xffc0_0000, q 0x10 => 0x10_0000_0000,
        q 0x18 => 0x10_0000_0000, q 0x20 => 0x2ff_ffff_8000, q 0x28 => 0xffff_fc21_8140_0000,
    );

    for (i, &v) in UNK_E0.iter().enumerate() {
        put_u16(hw, 0xe0 + i * 2, v);
    }
    for (i, &v) in UNK_2D8.iter().enumerate() {
        put_u16(hw, 0x2d8 + i * 2, v);
    }
    for (i, &v) in UNK_3E0.iter().enumerate() {
        put_u16(hw, 0x3e0 + i * 2, v);
    }
    for (i, &v) in UNK_5D8.iter().enumerate() {
        put_u16(hw, 0x5d8 + i * 2, v);
    }

    put_u32(hw, 0xe90, spec.chip_id);
    for &(off, val) in FIXED {
        put_u32(hw, off, val);
    }
    put_u16(hw, 0x258e, 12);
    for i in 0..12 {
        put_u32(hw, 0x25b4 + i * 4, u32::MAX);
    }

    wr!(hw; d 0xfc4 => 10, d 0x1cd8 => 10);
    let max_idx = opp.count.saturating_sub(1);
    for i in 0..11 {
        let ia = if opp.count >= 16 { STATES_A[i] } else { i.min(max_idx) };
        let ib = if opp.count >= 16 { STATES_B[i] } else { i.min(max_idx) };

        wr!(hw;
            d 0xfc4 + 4 + i * 4 => opp.freq_mhz[ia], d 0x1cd8 + 4 + i * 4 => opp.freq_mhz[ib],
            d 0x1808 + i * 4 => opp.freq_mhz[ib], d 0x1848 + i * 4 => 0x3f82_8f5c,
            d 0x18c8 + i * 4 => REL_A[i], d 0x1908 + i * 4 => REL_B[i],
            d 0x19c8 + i * 4 => ia as u32, d 0x1a08 + i * 4 => ib as u32,
        );

        let smv_a = opp.sram_mv[ia].max(765);
        let smv_b = opp.sram_mv[ib].max(765);
        for lane in 0..16 {
            wr!(hw;
                d 0xfc4 + 0x44 + (i * 16 + lane) * 4 => opp.volt_mv[ia],
                d 0xfc4 + 0x444 + (i * 16 + lane) * 4 => smv_a,
            );
        }
        wr!(hw;
            d 0x1cd8 + 0x44 + (i * 16) * 4 => opp.volt_mv[ib],
            d 0x1cd8 + 0x444 + (i * 16) * 4 => smv_b,
        );
    }

    for (slot, (low_va, high_va)) in [
        (0usize, (LOW_COMPLETION_RINGS[0], comp0_va)),
        (2usize, (LOW_COMPLETION_RINGS[1], comp1_va)),
    ] {
        let base = 0x2614 + slot * 0x20;
        wr!(hw;
            q base => low_va, q base + 0x08 => high_va, d base + 0x10 => 0x800,
            d base + 0x14 => 0x40, d base + 0x18 => slot as u32, d base + 0x1c => 0,
        );
    }
    put_u64(hw, 0x26ac, qos_va);

    fill_words(&mut hw[0x5240..0x7000], G17P_POWER_HEAD);
    fill_words(&mut hw[0x7000..0x8000], G17P_POWER_TAIL);
    hw.copy_within(0x5240..0x7000, 0xd240);

    fill_words(&mut hw[0x8000..0xbc80], G17P_HW_AUX);

    if rc.len() >= 0x1000 {
        wr!(rc;
            d 0x0024 => 0xbb8, d 0x0030 => 1, d 0x0034 => 1, d 0x003c => 0x78, w 0x0054 => 0xffff,
            w 0x0056 => 0x28, w 0x0058 => 0xffff, d 0x005e => 1, d 0x0062 => 1, d 0x0066 => 3,
        );
        rc[0x006a] = 1;
        wr!(rc;
            d 0x0078 => 1, d 0x007c => 1, d 0x0080 => 1, d 0x0084 => 9550, d 0x0088 => 0x3e8,
            d 0x008c => 0x3e8, d 0x0098 => 0x3e8, d 0x009c => 0x3000_001d,
            d 0x00a0 => 0x3100_0002, d 0x07c4 => 0x7d0, d 0x07c8 => 0x3f80_0000,
            d 0x07cc => 0x3f4c_cccd, d 0x07d0 => 0x3e4c_cccd, d 0x07d4 => 0x3f66_6666,
            d 0x07d8 => 0x3dcc_cccd, d 0x07dc => 0x3e80_0000, d 0x07e0 => 0x3f19_999a,
            d 0x07e4 => 0x3f66_6666, d 0x07e8 => 6, d 0x07ec => 1, d 0x07f0 => 1,
            d 0x07f4 => 0x64, d 0x07f8 => 0x64, d 0x0998 => 0x28, d 0x099c => 0x0a,
            d 0x09a0 => 0xfa, d 0x09a4 => 1, d 0x09b8 => 2, d 0x09bc => 40, d 0x09c0 => 5,
            d 0x09c8 => 0x28, d 0x09cc => 50, d 0x09d0 => 1, d 0x0e1d => 1, d 0x0e39 => 3,
            d 0x0e3d => 1,
        );
    }
}

#[inline]
const fn m5_hw_reloc_for(off: usize, insert: bool) -> usize {
    let base = if off < 0x640 {
        off
    } else if off < 0xe90 {
        off + 0x118
    } else if off < 0xebc {
        off + 0x120
    } else if off < 0xf5c {
        off + 0x11c
    } else if off < 0xf60 {
        off + 0x124
    } else if off < 0xf98 {
        off + 0x11c
    } else if off < 0xfac {
        off + 0x120
    } else if off < 0x25f8 {
        off + 0x11c
    } else if off < 0x26b4 {
        off + 0x120
    } else if off < 0x26f0 {
        off + 0x128
    } else {
        off + 0x12c
    };
    if insert && base >= 0x267c {
        base + 8
    } else {
        base
    }
}

#[rustfmt::skip]
static M5_STATUS_CONFIG_WORDS: &[(usize, u32)] = &[
    (0x010, 0x0000_001f), (0x014, 0x3e0a_3d71), (0x018, 0x401a_e148), (0x01c, 0x0000_0028),
    (0x020, 0x0000_0001), (0x0c8, 0x0000_2af8), (0x0cc, 0x0000_1f40), (0x0d8, 0x4198_0000),
    (0x0dc, 0x3d0f_5c28), (0x0f0, 0x0000_26ac), (0x0f4, 0x0000_00c8), (0x108, 0x42c8_0000),
    (0x10c, 0x43c8_0000), (0x110, 0x0000_00c8), (0x128, 0x0000_0001), (0x12c, 0x0000_5eb0),
    (0x130, 0x3e80_0000), (0x134, 0x3f99_999a), (0x158, 0x0000_000e), (0x1c0, 0x0000_0001),
    (0x1c4, 0x0000_0001), (0x1c8, 0x0000_0002), (0x1cc, 0x0000_0001), (0x1d0, 0x0000_0001),
    (0x1d4, 0x0000_0001), (0x1d8, 0x0000_0001), (0x5a4, 0x0000_0001), (0x5a8, 0x0000_000a),
    (0x5ac, 0x0000_0dac), (0x5b0, 0x0000_03e8), (0x5b4, 0x0000_0bb8), (0x5b8, 0x0000_02bc),
    (0x5e4, 0x0000_0001), (0x5e8, 0x0000_0004), (0x5f4, 0x0000_1f40), (0x5f8, 0x0000_00c8),
    (0x5fc, 0x0000_0fa0), (0x600, 0x0000_012c), (0x604, 0x0000_07d0), (0x608, 0x0000_012c),
    (0x60c, 0x0000_03e8), (0x610, 0x0000_012c), (0x618, 0x0000_0001), (0x61c, 0x4170_0000),
    (0x620, 0x40a0_0000), (0x624, 0x0000_0020), (0x628, 0x0000_04b0), (0x638, 0x0000_044c),
];

#[inline]
pub(crate) const fn m5_uses_27_2_layout(abi: FwAbiId) -> bool {
    matches!(abi, FwAbiId::V27_2 | FwAbiId::V27_3)
}

#[inline]
pub(crate) const fn m5_shared_post_policy_delta(abi: FwAbiId) -> usize {
    if m5_uses_27_2_layout(abi) {
        0x80
    } else {
        0
    }
}

#[inline]
pub(crate) const fn m5_priv_post_status_cfg_delta(abi: FwAbiId) -> usize {
    if m5_uses_27_2_layout(abi) {
        0x40
    } else {
        0
    }
}

#[inline]
pub(crate) const fn m5_pri_status_a_off(abi: FwAbiId) -> usize {
    0x00f200 + m5_priv_post_status_cfg_delta(abi)
}

#[inline]
pub(crate) const fn m5_submission_history_offs(abi: FwAbiId) -> (usize, usize, usize) {
    if m5_uses_27_2_layout(abi) {
        (0x74c, 0x75c, 0x760)
    } else {
        (0x73c, 0x74c, 0x750)
    }
}

fn relocate_in_place(buf: &mut [u8], bands: &[(usize, usize, usize)]) {
    for &(start, end, delta) in bands.iter().rev() {
        buf.copy_within(start..end, start + delta);
    }
    let mut prev_end = 0usize;
    for &(start, end, delta) in bands {
        let dst = start + delta;
        buf[prev_end..dst].fill(0);
        prev_end = dst + (end - start);
    }
    buf[prev_end..].fill(0);
}

const M5_27_2_POLICY_SIZE: usize = 0x12728;
const M5_27_2_POLICY_BANDS: &[(usize, usize, usize)] = &[
    (0x0000, 0x4910, 0x00),
    (0x4910, 0x491c, 0x10),
    (0x491c, 0x49b8, 0x14),
    (0x49b8, 0x4a98, 0x18),
    (0x4a98, 0x12668, 0x30),
    (0x12668, 0x126b0, 0x78),
];
const M5_27_2_POLICY_WORDS: &[(usize, u32)] = &[(0x492c, 5000), (0x4a14, 1600)];
const M5_27_2_POLICY_WORDS_G17D: &[(usize, u32)] = &[
    (0x4920, 2500),
    (0x4928, 800),
    (0x492c, 1100),
    (0x49e4, 0),
    (0x4a14, 1600),
];

pub(crate) fn m5_27_2_policy_words(board: &crate::chip::M5Board) -> &'static [(usize, u32)] {
    const M5_CORE_TYPE_G17D: u32 = 0x1a;
    if board.core_revision.0 == M5_CORE_TYPE_G17D {
        M5_27_2_POLICY_WORDS_G17D
    } else {
        M5_27_2_POLICY_WORDS
    }
}

const M5_27_2_STATUS_CONFIG_SIZE: usize = 0x790;
const M5_27_2_STATUS_CONFIG_BANDS: &[(usize, usize, usize)] = &[
    (0x000, 0x5dc, 0x00),
    (0x5dc, 0x608, 0x04),
    (0x608, 0x638, 0x08),
    (0x638, 0x664, 0x0c),
    (0x664, 0x780, 0x10),
];
const M5_27_2_STATUS_CONFIG_WORDS: &[(usize, u32)] =
    &[(0x5dc, 0), (0x60c, 5000), (0x640, 0), (0x670, 0)];

const M5_HW_DATA_SIZE: usize = 0x2850;
const M5_27_3_HW_DATA_BANDS: &[(usize, usize, usize)] =
    &[(0x0000, 0x2720, 0x00), (0x2720, 0x284c, 0x04)];
const M5_27_3_HW_FORCED_IDLE_TIMEOUT_OFF: usize = 0x2720;
const M5_27_3_HW_FORCED_IDLE_TIMEOUT_MS: u32 = 5000;

/* Common 26A428 -> 26B123 policy and status-config tables & bands (for single-cluster common26
 * boards such as J700 26B123). */
const COMMON26B123_POLICY_SIZE: usize = 0x7860;
const COMMON26_STATUS_CONFIG_SIZE: usize = 0x6d0;
const COMMON26B123_STATUS_CONFIG_SIZE: usize = 0x6d8;
const COMMON26_POLICY_STATE_PTR: usize = 0x3d30;
const COMMON26_POLICY_AON_PTD_PTR: usize = 0x64d8;
const COMMON26_STATUS_CONFIG_LINK_WORD: usize = 0x6c4;
const COMMON26_STATUS_CONFIG_LINK_PTR: usize = 0x6c8;

#[rustfmt::skip]
const M5_25G76_STATUS_CONFIG_WORDS: &[(usize, u32)] = &[
    (0x010, 0x0000_001f), (0x014, 0x3e0a_3d71), (0x018, 0x401a_e148),
    (0x01c, 0x0000_0028), (0x020, 0x0000_0001), (0x0c8, 0x0000_2af8),
    (0x0cc, 0x0000_1f40), (0x0d8, 0x4198_0000), (0x0dc, 0x3d0f_5c28),
    (0x0f0, 0x0000_26ac), (0x0f4, 0x0000_00c8), (0x108, 0x42c8_0000),
    (0x10c, 0x43c8_0000), (0x110, 0x0000_00c8), (0x128, 0x0000_0001),
    (0x12c, 0x0000_5eb0), (0x130, 0x3e80_0000), (0x134, 0x3f99_999a),
    (0x158, 0x0000_000e), (0x1c0, 0x0000_0001), (0x1c4, 0x0000_0001),
    (0x1c8, 0x0000_0002), (0x1cc, 0x0000_0001), (0x1d0, 0x0000_0001),
    (0x1d4, 0x0000_0001), (0x1d8, 0x0000_0001), (0x588, 0x0000_0001),
    (0x58c, 0x0000_000a), (0x590, 0x0000_0dac), (0x594, 0x0000_03e8),
    (0x598, 0x0000_0bb8), (0x59c, 0x0000_02bc), (0x5cc, 0x0000_0001),
    (0x5d0, 0x0000_0004), (0x5dc, 0x0000_1f40), (0x5e0, 0x0000_00c8),
    (0x5e4, 0x0000_0fa0), (0x5e8, 0x0000_012c), (0x5ec, 0x0000_07d0),
    (0x5f0, 0x0000_012c), (0x5f4, 0x0000_03e8), (0x5f8, 0x0000_012c),
    (0x600, 0x0000_0001), (0x604, 0x4170_0000), (0x608, 0x40a0_0000),
    (0x60c, 0x0000_0020), (0x610, 0x0000_04b0), (0x620, 0x0000_044c),
];

#[rustfmt::skip]
const M5_25G76_POLICY_WORDS: &[(usize, u32)] = &[
    (0x3d98, 0xffff_ffff), (0x3db0, 0xffff_ffff), (0x5244, 0x0003_0d40),
    (0x5248, 0x0003_0d40), (0x5250, 0x0000_0004), (0x5254, 0x3f80_0000),
    (0x526c, 0x0000_0001), (0x5270, 0x0000_0001), (0x5280, 0x0000_0064),
    (0x5284, 0x0000_0001), (0x5288, 0x0000_04b0), (0x5290, 0x0000_0064),
    (0x52a0, 0x0000_0004), (0x52a4, 0x3f80_0000), (0x52ac, 0x0000_0001),
    (0x52b0, 0x0000_0001), (0x52c0, 0x0000_0064), (0x52c4, 0x0000_0001),
    (0x52c8, 0x0000_04b0), (0x52d0, 0x0000_0064), (0x5300, 0x3f82_8f5c),
    (0x5304, 0x3f82_8f5c), (0x5308, 0x3f82_8f5c), (0x530c, 0x3f82_8f5c),
    (0x5310, 0x3f82_8f5c), (0x5314, 0x3f82_8f5c), (0x5318, 0x3f82_8f5c),
    (0x531c, 0x3f82_8f5c), (0x5320, 0x3f82_8f5c), (0x5324, 0x3f82_8f5c),
    (0x5328, 0x3f82_8f5c), (0x532c, 0x3f82_8f5c), (0x5330, 0x3f82_8f5c),
    (0x5bf8, 0x0000_0271), (0x5c04, 0x3f7f_2e9f), (0x5c0c, 0x3b51_6154),
    (0x5c14, 0x3ca5_9586), (0x5c20, 0x46bd_6000), (0x5c24, 0x40a9_0fe4),
    (0x5c2c, 0xbd4a_c5b4), (0x5c30, 0x0000_0028), (0x5c34, 0x0000_04b0),
    (0x5c38, 0x0000_04b0), (0x5c44, 0x0000_5eb0), (0x5c78, 0x0000_04b0),
    (0x5cb0, 0x0000_0008), (0x5cbc, 0x3f00_0000), (0x5cc4, 0x3f00_0000),
    (0x5ccc, 0x3f99_999a), (0x5cd8, 0x4780_0000), (0x5cdc, 0x3e80_0000),
    (0x5ce8, 0x0000_0028), (0x5cec, 0x0000_04b0), (0x5cfc, 0x0000_5eb0),
    (0x5d08, 0x0000_0010), (0x5d10, 0x0005_dc00), (0x5d68, 0x0000_004a),
    (0x5d70, 0x0000_005a), (0x5d74, 0x0000_0032), (0x5d78, 0x0000_0006),
    (0x5d80, 0x0000_0006), (0x5d84, 0x0000_0001), (0x5d8c, 0x3f4c_cccd),
    (0x5d90, 0x3f7e_b852), (0x5d94, 0x3e4c_cccd), (0x5d98, 0x3ba3_d70a),
    (0x5d9c, 0x3f14_4b3c), (0x5da0, 0x3f14_4b3c), (0x5da8, 0x42be_0000),
    (0x5dac, 0x4029_eb85), (0x5db0, 0x4029_eb85), (0x5db4, 0x4139_435e),
    (0x5db8, 0x0000_0064), (0x5dbc, 0x0000_04b0), (0x5dc0, 0x0000_0064),
    (0x5dcc, 0x0000_004a), (0x5dd4, 0x0000_0001), (0x5e00, 0x0000_0064),
    (0x5e20, 0x0000_0401), (0x5e24, 0x0000_6400), (0x5e2c, 0x001f_4000),
    (0x5e30, 0x0000_c800), (0x5e34, 0x000f_a000), (0x5e38, 0x0001_2c00),
    (0x5e3c, 0x0007_d000), (0x5e40, 0x0001_2c00), (0x5e44, 0x0003_e800),
    (0x5e48, 0x0001_2c00), (0x5e4c, 0x0000_0100), (0x5ea4, 0x0000_0001),
    (0x5ed0, 0x0000_0001), (0x74d8, 0x4780_0000), (0x74dc, 0x4220_0000),
    (0x74e0, 0x4496_0000), (0x74e4, 0x0000_062a), (0x74f8, 0x0000_0028),
    (0x7500, 0x42c8_0000), (0x7504, 0x0000_04b0), (0x750c, 0x3f4c_cccd),
    (0x7510, 0x3e4c_cccd), (0x7550, 0xdcdc_fbfa), (0x7558, 0x0000_1f40),
    (0x7560, 0x0000_0004), (0x7574, 0x3f80_0000), (0x757c, 0x3d0f_5c28),
    (0x7588, 0x4780_0000), (0x758c, 0x4198_0000), (0x7598, 0x0000_0028),
    (0x759c, 0x0000_04b0), (0x75a0, 0x0000_04b0), (0x75ac, 0x0000_2af8),
    (0x75e0, 0x0000_04b0), (0x77f8, 0x0000_0002), (0x77fc, 0x4200_0006),
    (0x7a10, 0xb852_0000), (0x7a14, 0x0000_3f7e), (0x7a18, 0xd70a_0000),
    (0x7a1c, 0x0000_3ba3), (0x7a24, 0x0000_43c8), (0x7a30, 0x0000_4780),
    (0x7a34, 0x0000_42c8), (0x7a3c, 0x0384_bac8), (0x7a40, 0x03e8_0000),
    (0x7a44, 0x03e8_0000), (0x7a4c, 0x8000_0000), (0x7a50, 0x26ac_453b),
    (0x7a84, 0x03e8_0000), (0x7aa0, 0x00c8_0000), (0x7b58, 0x0000_04b0),
    (0x7b6c, 0x0000_0001), (0x7ba0, 0x0000_0101), (0x7ba4, 0x0000_0200),
    (0x7bbc, 0x0002_3f00), (0x7bc0, 0x0000_0100), (0x7bc4, 0x0000_0100),
    (0x7bdc, 0x0002_4000), (0x7be0, 0x0000_0100), (0x7be4, 0x0000_0100),
    (0x7bfc, 0x0002_4100), (0x7c48, 0x0000_0001), (0x7c50, 0x0000_5eb0),
    (0x7c54, 0x0000_5eb0), (0x7c58, 0x0000_5eb0), (0x7c68, 0x3f80_0000),
    (0x7c6c, 0x0000_0004), (0x7c70, 0x0000_0008), (0x7c74, 0x0002_ee00),
    (0x7d44, 0x0000_007c), (0x7d50, 0x3f77_bdef), (0x7d58, 0x3d04_2108),
    (0x7d60, 0x3e0a_3d71), (0x7d6c, 0x4780_0000), (0x7d70, 0x401a_e148),
    (0x7d7c, 0x0000_0028), (0x7d80, 0x0000_04b0), (0x7d84, 0x0000_04b0),
    (0x7d8c, 0x46bd_6000), (0x7d90, 0x0000_5eb0), (0x7d9c, 0x0000_00f8),
    (0x7da4, 0x005a_d200), (0x7dc4, 0x0000_04b0), (0x7e04, 0x0000_0001),
    (0x7ed4, 0x0000_0032), (0x7ed8, 0x0000_0001), (0x7ee0, 0x3f63_8e39),
    (0x7ee4, 0x3f2a_aaab), (0x7ee8, 0x3de3_8e39), (0x7eec, 0x3eaa_aaab),
    (0x7ef0, 0xbecc_cccd), (0x7ef4, 0xbf4c_cccd), (0x7efc, 0x4780_0000),
    (0x7f00, 0xc0a0_0000), (0x7f04, 0xc0a0_0000), (0x7f0c, 0x0000_0064),
    (0x7f10, 0x0000_04b0), (0x7f14, 0x0000_0064), (0x7f1c, 0x45fa_0000),
    (0x7f20, 0x0000_0578), (0x7f28, 0x0000_000e), (0x7f2c, 0x0000_0048),
    (0x7f30, 0x0000_0018), (0x7f34, 0x001a_5e00), (0x7f3c, 0x0008_ca00),
    (0x7f48, 0x4780_0000), (0x7f70, 0x0000_1f40), (0x7f74, 0x0000_0004),
    (0x7f78, 0x0000_09c4), (0x7f7c, 0x0000_0258), (0x7f80, 0x0000_0002),
    (0x7f84, 0x0000_0004), (0x7f88, 0x0000_0032), (0x7fb8, 0x4780_0000),
    (0x7fc8, 0x0000_0028), (0x7fcc, 0x0000_04b0), (0x8098, 0x0000_0001),
    (0x80ac, 0x0000_000a), (0x80b8, 0x0000_0001), (0x8174, 0xac00_0000),
    (0x8178, 0xe800_000d), (0x817c, 0xb800_0003), (0x8180, 0xb000_000b),
    (0x8184, 0xb000_0004), (0x8188, 0xbc00_0004), (0x818c, 0x2000_0002),
    (0x8198, 0x0000_0001), (0x81b4, 0x0000_0004), (0x81c0, 0x3f78_0000),
    (0x81c8, 0x3d00_0000), (0x81d0, 0x40a0_0000), (0x81dc, 0x4780_0000),
    (0x81e0, 0x4170_0000), (0x81ec, 0x0000_044c), (0x81f0, 0x0000_04b0),
    (0x81f4, 0x0000_04b0), (0x8200, 0x0000_04b0), (0x8234, 0x0000_04b0),
    (0x827c, 0x0000_0064), (0x8290, 0xdcdc_fbfa), (0x8298, 0x0000_007d),
    (0x829c, 0x0000_0001), (0x8ee0, 0xdcdc_fbfb), (0x8ee8, 0x0000_0001),
    (0xaeec, 0x41c8_0000), (0xaef0, 0x41c8_0000), (0xb6a8, 0x6730_5452),
    (0xb6e8, 0x0000_0001), (0xb728, 0x5243_464c), (0xb72c, 0x4758_464c),
    (0xb738, 0x4758_4c50), (0xb748, 0x0000_0001), (0xb7a8, 0x0000_0001),
    (0xb7b4, 0x42b7_3333), (0xb7f4, 0x449b_8000), (0xb834, 0x42bc_0000),
    (0xb8e0, 0x0000_186a),
];

const COMMON26_POLICY_BANDS: &[(usize, usize, isize)] = &[
    (0x0000, 0x009c, 0),
    (0x00a0, 0x0200, 0x10),
    (0x09b8, 0x295c, 0x10),
    (0x2960, 0x29c1, 0x29),
    (0x2a01, 0x2a05, 0x8d),
    (0x2a08, 0x2e5c, 0x90),
    (0x2e6c, 0x2e70, 0x9c),
    (0x2e78, 0x2e7c, 0x74),
    (0x2f37, 0x2f43, -0x2b),
    (0x2f43, 0x2f53, 0x71),
    (0x2f58, 0x3260, 0x70),
    (0x3c98, 0x3cac, 0x98),
    (0x5cac, 0x5cb4, 0x98),
    (0x63a4, 0x63f4, 0xa0),
    (0x6458, 0x645c, 0x78),
    (0x6460, 0x6468, 0x78),
    (0x651c, 0x66a8, 0x6f8),
    (0x6a18, 0x6a1c, 0x710),
];
const COMMON26_POLICY_NEW_WORDS: &[(usize, u32)] = &[
    (0x009c, 1),
    (0x00a0, 1),
    (0x00a4, 1),
    (0x00a8, 1),
    (0x0104, 0x3f82_8f5c),
    (0x0b4c, 1),
    (0x2a88, 0x7148_0000),
    (0x2a90, 0x0064_0000),
    (0x30b0, 0x42c8_0000),
    (0x6520, 1),
];
const COMMON26B123_POLICY_BANDS: &[(usize, usize, usize)] = &[
    (0x0000, 0x2f0c, 0x00),
    (0x2f0c, 0x2f18, 0x10),
    (0x2fb4, 0x6da0, 0x18),
];
const COMMON26B123_POLICY_NEW_WORDS: &[(usize, u32)] = &[(0x2f28, 5000)];

const COMMON26_STATUS_CONFIG_BANDS: &[(usize, usize, isize)] = &[
    (0x000, 0x1dc, 0),
    (0x4e0, 0x518, 0x0c),
    (0x518, 0x528, 0x14),
    (0x530, 0x534, 0x0c),
    (0x554, 0x584, 0x0c),
    (0x584, 0x5a8, 0x1c),
    (0x5cc, 0x628, 0x18),
];
const COMMON26_STATUS_CONFIG_NEW_WORDS: &[(usize, u32)] =
    &[(0x1dc, 1), (0x1e0, 29000), (0x4e8, 0x0001_0001)];
const COMMON26B123_STATUS_CONFIG_BANDS: &[(usize, usize, usize)] = &[
    (0x000, 0x59c, 0),
    (0x59c, 0x5b4, 4),
    (0x5b4, 0x6d0, 8),
];
const COMMON26B123_STATUS_CONFIG_NEW_WORDS: &[(usize, u32)] = &[(0x5b8, 5000)];
const COMMON26_REGION_C_NEW_WORDS: &[(usize, u32)] =
    &[(0x038, 1), (0x9b0, 0x200), (0x9dc, 50), (0xe0c, 250)];

fn relocate_signed(bands: &[(usize, usize, isize)], off: usize) -> Option<usize> {
    for &(start, end, delta) in bands {
        if off >= start && off < end {
            return off.checked_add_signed(delta);
        }
    }
    None
}

fn write_relocated_signed(
    words: &[(usize, u32)], source_base: usize, bands: &[(usize, usize, isize)], out: &mut [u8],
) {
    for &(off, val) in words {
        if off < source_base {
            continue;
        }
        for (i, byte) in val.to_le_bytes().into_iter().enumerate() {
            if byte == 0 {
                continue;
            }
            if let Some(target) = relocate_signed(bands, off - source_base + i) {
                if let Some(slot) = out.get_mut(target) {
                    *slot = byte;
                }
            }
        }
    }
}

/// Relocate a Common26 26A428 block into its 26B123 layout (handles sparse bands with gaps).
fn relayout_common26_sparse(
    buf: &mut [u8], bands: &[(usize, usize, usize)], new_words: &[(usize, u32)],
) {
    for &(start, end, delta) in bands.iter().rev() {
        buf.copy_within(start..end, start + delta);
    }
    let mut prev_end = 0usize;
    for &(start, end, delta) in bands {
        let dst = start + delta;
        if dst > prev_end {
            buf[prev_end..dst].fill(0);
        }
        prev_end = dst + (end - start);
    }
    if prev_end < buf.len() {
        buf[prev_end..].fill(0);
    }
    for &(off, val) in new_words {
        put_u32(buf, off, val);
    }
}

/// Encode the Common 26B123 policy block (`0x7860` B at `bundle + 0x5380`) from the 25G76
/// policy words, Common26 additions, and 26B123 band relocation.
pub(crate) fn encode_common26b123_policy(
    bundle: &mut [u8], policy_state_va: u64, aon_ptd_va: u64,
) {
    const M5_25G76_POLICY_BASE: usize = 0x5240;
    const M5_25G76_POLICY_END: usize = 0x5240 + 0x6a40;
    for &(off, val) in M5_25G76_POLICY_WORDS {
        if (0x3380..0x4400).contains(&off) {
            put_u32(bundle, 0x34c0 + (off - 0x3380), val);
        }
    }
    let pol = 0x5380usize;
    if bundle.len() < pol + COMMON26B123_POLICY_SIZE {
        return;
    }
    let p = &mut bundle[pol..pol + COMMON26B123_POLICY_SIZE];
    p.fill(0);
    for &(off, val) in M5_25G76_POLICY_WORDS {
        if (M5_25G76_POLICY_BASE..M5_25G76_POLICY_END).contains(&off) {
            write_relocated_signed(&[(off, val)], M5_25G76_POLICY_BASE, COMMON26_POLICY_BANDS, p);
        }
    }
    for index in 0..512usize {
        for (bi, byte) in (i16::MAX as u16).to_le_bytes().into_iter().enumerate() {
            if let Some(target) = relocate_signed(COMMON26_POLICY_BANDS, 0x1c97 + index * 2 + bi) {
                if let Some(slot) = p.get_mut(target) {
                    *slot = byte;
                }
            }
        }
    }
    for &(off, val) in COMMON26_POLICY_NEW_WORDS {
        put_u32(p, off, val);
    }
    wr!(p; q COMMON26_POLICY_STATE_PTR => policy_state_va, q COMMON26_POLICY_AON_PTD_PTR => aon_ptd_va);
    relayout_common26_sparse(p, COMMON26B123_POLICY_BANDS, COMMON26B123_POLICY_NEW_WORDS);
}

/// Encode the Common 26B123 Region C (`0xe60` B extent for G17P) from J700's 25G83 Region C
/// shifted by +4 at `0x38..0xe78` plus Common26 additions.
pub(crate) fn encode_common26_g17p_region_c(rc: &mut [u8]) {
    if rc.len() < 0x1000 {
        return;
    }
    rc.fill(0);
    wr!(rc;
        d 0x0024 => 0xbb8, d 0x0030 => 1, d 0x0034 => 1, d 0x003c => 0x78,
        w 0x0054 => 0xffff, w 0x0056 => 0x28, w 0x0058 => 0xffff,
        d 0x005e => 1, d 0x0062 => 1, d 0x0066 => 3,
    );
    rc[0x006a] = 1;
    wr!(rc;
        d 0x0078 => 1, d 0x007c => 1, d 0x0080 => 1, d 0x0084 => 9550,
        d 0x0088 => 0x3e8, d 0x008c => 0x3e8, d 0x0098 => 0x3e8,
        d 0x009c => 0x3000_001d, d 0x00a0 => 0x3100_0002,
        d 0x07c4 => 0x7d0, d 0x07c8 => 0x3f80_0000, d 0x07cc => 0x3f4c_cccd,
        d 0x07d0 => 0x3e4c_cccd, d 0x07d4 => 0x3f66_6666, d 0x07d8 => 0x3dcc_cccd,
        d 0x07dc => 0x3e80_0000, d 0x07e0 => 0x3f19_999a, d 0x07e4 => 0x3f66_6666,
        d 0x07e8 => 6, d 0x07ec => 1, d 0x07f0 => 1, d 0x07f4 => 0x64, d 0x07f8 => 0x64,
        d 0x0998 => 0x28, d 0x099c => 0x0a, d 0x09a0 => 0xfa, d 0x09a4 => 1,
        d 0x09b8 => 2, d 0x09bc => 40, d 0x09c0 => 5, d 0x09c8 => 0x28,
        d 0x09cc => 50, d 0x09d0 => 1, d 0x0e1d => 1, d 0x0e39 => 3, d 0x0e3d => 1,
    );
    rc.copy_within(0x0038..0x0e78, 0x003c);
    rc[0x0038..0x003c].fill(0);
    for &(off, val) in COMMON26_REGION_C_NEW_WORDS {
        put_u32(rc, off, val);
    }
}

/// Encode the Common 26B123 `status_config` (`0x6d8` B at `priv_cluster + 0x00ea80`).
pub(crate) fn encode_common26b123_status_config(sc: &mut [u8], status_b_va: u64) {
    if sc.len() < COMMON26B123_STATUS_CONFIG_SIZE {
        return;
    }
    sc.fill(0);
    write_relocated_signed(
        M5_25G76_STATUS_CONFIG_WORDS,
        0,
        COMMON26_STATUS_CONFIG_BANDS,
        &mut sc[..COMMON26_STATUS_CONFIG_SIZE],
    );
    for &(off, val) in COMMON26_STATUS_CONFIG_NEW_WORDS {
        put_u32(sc, off, val);
    }
    let words: [u32; 6] = core::array::from_fn(|i| {
        let at = 0x5a4 + i * 4;
        u32::from_le_bytes([sc[at], sc[at + 1], sc[at + 2], sc[at + 3]])
    });
    for (i, val) in [words[0], words[5], words[1], words[2], words[3], words[4], 0, 0]
        .into_iter()
        .enumerate()
    {
        put_u32(sc, 0x59c + i * 4, val);
    }
    for row in 0..16usize {
        for col in 0..16usize {
            let active = row != 0 && col != 0;
            put_u16(
                sc,
                0x1e8 + 2 * (row * 16 + col),
                if active { (col * 0x1000 - 1) as u16 } else { 0 },
            );
            sc[0x3e8 + row * 16 + col] = if active { (col * 0x10 - 1) as u8 } else { 0 };
        }
    }
    wr!(sc;
        d COMMON26_STATUS_CONFIG_LINK_WORD => 1,
        q COMMON26_STATUS_CONFIG_LINK_PTR => status_b_va + 0xe71c,
    );
    relayout_common26_sparse(
        &mut sc[..COMMON26B123_STATUS_CONFIG_SIZE],
        COMMON26B123_STATUS_CONFIG_BANDS,
        COMMON26B123_STATUS_CONFIG_NEW_WORDS,
    );
}

const fn bands_valid(bands: &[(usize, usize, usize)], final_size: usize) -> bool {
    if bands.is_empty() {
        return false;
    }
    let mut prev_end = 0usize;
    let mut prev_delta = 0usize;
    let mut i = 0usize;
    while i < bands.len() {
        let (start, end, delta) = bands[i];
        if start != prev_end || end < start || delta < prev_delta {
            return false;
        }
        prev_end = end;
        prev_delta = delta;
        i += 1;
    }
    prev_end + prev_delta == final_size
}

const COMMON26_POLICY_SIZE_27_0: usize = 0x7800;
const COMMON26_POLICY_SIZE_27_2: usize = 0x7860;
const COMMON26_POLICY_BANDS_27_2: &[(usize, usize, usize)] = &[
    (0x0000, 0x2f0c, 0x00),
    (0x2f0c, 0x2fb4, 0x10),
    (0x2fb4, 0x7848, 0x18),
];
const COMMON26_STATUS_CONFIG_SIZE_27_2: usize = 0x6d8;
const COMMON26_STATUS_CONFIG_BANDS_27_2: &[(usize, usize, usize)] = &[
    (0x000, 0x59c, 0x00),
    (0x59c, 0x5b4, 0x04),
    (0x5b4, 0x6d0, 0x08),
];

/// Common 26A428 policy words for T8142 (J813 template; stock `encode_common26_bundle_policy`
/// without the 14x 0x3f82_8f5c scale run at 0xd0..0x108 and 512x 0x7fff table at 0x1ca7..0x20a7).
#[rustfmt::skip]
static COMMON26_POL_CTRL: &[(u16, u32)] = &[
    (0x0004, 0x0003_0d40), (0x0008, 0x0003_0d40), (0x0010, 0x0000_0004), (0x0014, 0x3f80_0000),
    (0x002c, 0x0000_0001), (0x0030, 0x0000_0001), (0x0040, 0x0000_0064), (0x0044, 0x0000_0001),
    (0x0048, 0x0000_04b0), (0x0050, 0x0000_0064), (0x0060, 0x0000_0004), (0x0064, 0x3f80_0000),
    (0x006c, 0x0000_0001), (0x0070, 0x0000_0001), (0x0080, 0x0000_0064), (0x0084, 0x0000_0001),
    (0x0088, 0x0000_04b0), (0x0090, 0x0000_0064), (0x009c, 0x0000_0001), (0x00a0, 0x0000_0001),
    (0x00a4, 0x0000_0001), (0x00a8, 0x0000_0001), (0x09c8, 0x0000_0271), (0x09d4, 0x3f7f_2e9f),
    (0x09dc, 0x3b51_6154), (0x09e4, 0x3ca5_9586), (0x09f0, 0x46bd_6000), (0x09f4, 0x40a9_0fe4),
    (0x09fc, 0xbd4a_c5b4), (0x0a00, 0x0000_0028), (0x0a04, 0x0000_04b0), (0x0a08, 0x0000_04b0),
    (0x0a14, 0x0000_5eb0), (0x0a48, 0x0000_04b0), (0x0a80, 0x0000_0008), (0x0a8c, 0x3f00_0000),
    (0x0a94, 0x3f00_0000), (0x0a9c, 0x3f99_999a), (0x0aa8, 0x4780_0000), (0x0aac, 0x3e80_0000),
    (0x0ab8, 0x0000_0028), (0x0abc, 0x0000_04b0), (0x0acc, 0x0000_5eb0), (0x0ad8, 0x0000_0010),
    (0x0ae0, 0x0005_dc00), (0x0b38, 0x0000_004a), (0x0b40, 0x0000_005a), (0x0b44, 0x0000_0032),
    (0x0b48, 0x0000_0006), (0x0b4c, 0x0000_0001), (0x0b50, 0x0000_0006), (0x0b54, 0x0000_0001),
    (0x0b5c, 0x3f4c_cccd), (0x0b60, 0x3f7e_b852), (0x0b64, 0x3e4c_cccd), (0x0b68, 0x3ba3_d70a),
    (0x0b6c, 0x3f14_4b3c), (0x0b70, 0x3f14_4b3c), (0x0b78, 0x42be_0000), (0x0b7c, 0x4029_eb85),
    (0x0b80, 0x4029_eb85), (0x0b84, 0x4139_435e), (0x0b88, 0x0000_0064), (0x0b8c, 0x0000_04b0),
    (0x0b90, 0x0000_0064), (0x0b9c, 0x0000_004a), (0x0ba4, 0x0000_0001), (0x0bd0, 0x0000_0064),
    (0x0bf0, 0x0000_0401), (0x0bf4, 0x0000_6400), (0x0bfc, 0x001f_4000), (0x0c00, 0x0000_c800),
    (0x0c04, 0x000f_a000), (0x0c08, 0x0001_2c00), (0x0c0c, 0x0007_d000), (0x0c10, 0x0001_2c00),
    (0x0c14, 0x0003_e800), (0x0c18, 0x0001_2c00), (0x0c1c, 0x0000_0100), (0x0c74, 0x0000_0001),
    (0x0ca0, 0x0000_0001), (0x22a8, 0x4780_0000), (0x22ac, 0x4220_0000), (0x22b0, 0x4496_0000),
    (0x22b4, 0x0000_062a), (0x22c8, 0x0000_0028), (0x22d0, 0x42c8_0000), (0x22d4, 0x0000_04b0),
    (0x22dc, 0x3f4c_cccd), (0x22e0, 0x3e4c_cccd), (0x2320, 0xdcdc_fbfa), (0x2328, 0x0000_1f40),
    (0x2330, 0x0000_0004), (0x2344, 0x3f80_0000), (0x234c, 0x3d0f_5c28), (0x2358, 0x4780_0000),
    (0x235c, 0x4198_0000), (0x2368, 0x0000_0028), (0x236c, 0x0000_04b0), (0x2370, 0x0000_04b0),
    (0x237c, 0x0000_2af8), (0x23b0, 0x0000_04b0), (0x25c8, 0x0000_0002), (0x25cc, 0x4200_0006),
    (0x27e0, 0xb852_0000), (0x27e4, 0x0000_3f7e), (0x27e8, 0xd70a_0000), (0x27ec, 0x0000_3ba3),
    (0x27f4, 0x0000_43c8), (0x2800, 0x0000_4780), (0x2804, 0x0000_42c8), (0x280c, 0x0384_bac8),
    (0x2810, 0x03e8_0000), (0x2814, 0x03e8_0000), (0x281c, 0x8000_0000), (0x2820, 0x26ac_453b),
    (0x2854, 0x03e8_0000), (0x2870, 0x00c8_0000), (0x2928, 0x0000_04b0), (0x293c, 0x0000_0001),
    (0x2988, 0x0001_0100), (0x298c, 0x0002_0000), (0x29a4, 0x023f_0000), (0x29a8, 0x0001_0000),
    (0x29ac, 0x0001_0000), (0x29c4, 0x0240_0000), (0x29c8, 0x0001_0000), (0x29cc, 0x0001_0000),
    (0x29e4, 0x0241_0000), (0x2a88, 0x7148_0000), (0x2a90, 0x0064_0000), (0x2a98, 0x0000_0001),
    (0x2aa0, 0x0000_5eb0), (0x2aa4, 0x0000_5eb0), (0x2aa8, 0x0000_5eb0), (0x2ab8, 0x3f80_0000),
    (0x2abc, 0x0000_0004), (0x2ac0, 0x0000_0008), (0x2ac4, 0x0002_ee00), (0x2b94, 0x0000_007c),
    (0x2ba0, 0x3f77_bdef), (0x2ba8, 0x3d04_2108), (0x2bb0, 0x3e0a_3d71), (0x2bbc, 0x4780_0000),
    (0x2bc0, 0x401a_e148), (0x2bcc, 0x0000_0028), (0x2bd0, 0x0000_04b0), (0x2bd4, 0x0000_04b0),
    (0x2bdc, 0x46bd_6000), (0x2be0, 0x0000_5eb0), (0x2bec, 0x0000_00f8), (0x2bf4, 0x005a_d200),
    (0x2c14, 0x0000_04b0), (0x2c54, 0x0000_0001), (0x2d24, 0x0000_0032), (0x2d28, 0x0000_0001),
    (0x2d30, 0x3f63_8e39), (0x2d34, 0x3f2a_aaab), (0x2d38, 0x3de3_8e39), (0x2d3c, 0x3eaa_aaab),
    (0x2d40, 0xbecc_cccd), (0x2d44, 0xbf4c_cccd), (0x2d4c, 0x4780_0000), (0x2d50, 0xc0a0_0000),
    (0x2d54, 0xc0a0_0000), (0x2d5c, 0x0000_0064), (0x2d60, 0x0000_04b0), (0x2d64, 0x0000_0064),
    (0x2d6c, 0x45fa_0000), (0x2d70, 0x0000_0578), (0x2d78, 0x0000_000e), (0x2d7c, 0x0000_0048),
    (0x2d80, 0x0000_0018), (0x2d84, 0x001a_5e00), (0x2d8c, 0x0008_ca00), (0x2d98, 0x4780_0000),
    (0x2dc0, 0x0000_1f40), (0x2dc4, 0x0000_0004), (0x2dc8, 0x0000_09c4), (0x2dcc, 0x0000_0258),
    (0x2dd0, 0x0000_0002), (0x2dd4, 0x0000_0004), (0x2dd8, 0x0000_0032), (0x2e08, 0x4780_0000),
    (0x2e18, 0x0000_0028), (0x2e1c, 0x0000_04b0), (0x2ee8, 0x0000_0001), (0x2eec, 0x0000_0001),
    (0x2f08, 0x0000_000a), (0x2f0c, 0x0000_0dac), (0x2f10, 0x0000_03e8), (0x2f14, 0x0000_0bb8),
    (0x2fb4, 0x0000_04b0), (0x2fb8, 0x0000_04b0), (0x2fbc, 0x0000_02bc), (0x2fc0, 0x0000_0020),
    (0x2fc8, 0x0000_0001), (0x2fe4, 0x0000_0004), (0x2ff0, 0x3f78_0000), (0x2ff8, 0x3d00_0000),
    (0x3000, 0x40a0_0000), (0x300c, 0x4780_0000), (0x3010, 0x4170_0000), (0x301c, 0x0000_044c),
    (0x3020, 0x0000_04b0), (0x3024, 0x0000_04b0), (0x3030, 0x0000_04b0), (0x3064, 0x0000_04b0),
    (0x30ac, 0x0000_0064), (0x30b0, 0x42c8_0000), (0x30c0, 0xdcdc_fbfa), (0x30c8, 0x0000_007d),
    (0x30cc, 0x0000_0001), (0x3d38, 0xdcdc_fbfb), (0x3d40, 0x0000_0001), (0x5d44, 0x41c8_0000),
    (0x5d48, 0x41c8_0000), (0x6520, 0x0000_0001), (0x6c60, 0x0000_0001), (0x6c6c, 0x42b7_3333),
    (0x6cac, 0x449b_8000), (0x6cec, 0x42bc_0000), (0x6d98, 0x0000_186a),
];

const _: () = {
    assert!(bands_valid(M5_27_2_POLICY_BANDS, M5_27_2_POLICY_SIZE));
    assert!(bands_valid(M5_27_2_STATUS_CONFIG_BANDS, M5_27_2_STATUS_CONFIG_SIZE));
    assert!(bands_valid(M5_27_3_HW_DATA_BANDS, M5_HW_DATA_SIZE));
    assert!(bands_valid(COMMON26_POLICY_BANDS_27_2, COMMON26_POLICY_SIZE_27_2));
    assert!(bands_valid(COMMON26_STATUS_CONFIG_BANDS_27_2, COMMON26_STATUS_CONFIG_SIZE_27_2));
};

#[allow(clippy::too_many_arguments)]
fn populate_m5_hwdata(
    spec: &ChipSpec, abi_id: FwAbiId, topo: &Topology, opp: &OppTable, hw: &mut [u8],
    rc: &mut [u8], comp0_va: u64, comp1_va: u64, qos_va: u64, kick_shared_va: u64,
    policy_state_va: u64, aon_ptd_va: u64,
) {
    #[rustfmt::skip]
    const M5_PLAT: &[(usize, u32)] = &[
        (0x0004, 0x0000_006f), (0x0008, 0xffc0_0000), (0x0014, 0x0000_0010),
        (0x001c, 0x0000_0010), (0x0020, 0xffff_8000), (0x0024, 0x0000_02ff),
        (0x0028, 0x8140_0000), (0x002c, 0xffff_fc21), (0x00e0, 0x0000_2008),
        (0x00e8, 0x2008_0000), (0x00f4, 0x0000_2008), (0x00f8, 0x0000_24cb),
        (0x00fc, 0xc98a_2cfa), (0x0100, 0xf4f6_24cb), (0x0104, 0x1877_e917),
        (0x0108, 0x38d9_24cb), (0x010c, 0xbdab_0000), (0x02d8, 0xfff8_2000),
        (0x02dc, 0xd32d_2cdb), (0x02e0, 0xf500_2000), (0x02e4, 0x21da_e926),
        (0x02e8, 0x38b6_2000), (0x02ec, 0xc742_0008), (0x03e0, 0x0000_7fe0),
        (0x03e8, 0x7fe0_0000), (0x03f4, 0x0000_7fe0), (0x03f8, 0x0000_8000),
        (0x0400, 0x8000_0000), (0x040c, 0x0000_8000), (0x05d8, 0x4b23_2645),
        (0x05dc, 0x0000_0e98), (0x05e0, 0xd5a2_ea5f), (0x05e4, 0x4000_3fff),
        (0x05e8, 0xca5e_4000), (0x05ec, 0x4000_f5a2), (0x0e94, 0x0000_0002),
        (0x0ea0, 0x0000_0001), (0x0ea4, 0x0000_0001), (0x0eb8, 0x0000_0001),
        (0x0ec0, 0x0000_0001), (0x0ec8, 0x0000_0001), (0x0ed0, 0x0000_5dc0),
        (0x0ed4, 0x0000_0001), (0x0ed8, 0x0000_0008), (0x0ee0, 0x0000_0001),
        (0x0ee4, 0x0000_0001), (0x0ee8, 0x0000_0001), (0x0f04, 0x0000_001f),
        (0x0f24, 0x0780_0004), (0x0f28, 0x0000_000c), (0x0f34, 0x0000_0001),
        (0x0f38, 0x0000_0001), (0x0f4c, 0x0000_0031), (0x0f6c, 0x0000_0001),
        (0x0f8c, 0x0000_000f), (0x0fbc, 0x0000_0005), (0x0fc0, 0x0000_000a),
        (0x2544, 0x0000_0004), (0x2548, 0x0000_0006), (0x254c, 0x0000_0003),
        (0x2550, 0x0000_0007), (0x2554, 0x0000_0007), (0x2570, 0x0000_0001),
        (0x258c, 0x0018_0000), (0x2594, 0x0000_0001), (0x2598, 0x0000_0001),
        (0x259c, 0x0000_0001), (0x25a4, 0x0000_0001), (0x25a8, 0x0000_0001),
        (0x25ac, 0x0000_0001), (0x25f4, 0x0000_0001), (0x2600, 0x0000_0001),
        (0x2608, 0x0000_0001), (0x2610, 0x0000_0100), (0x26b4, 0x0000_0001),
        (0x26b8, 0x0000_0001), (0x26e0, 0x0000_03e8), (0x26e8, 0x0000_0001),
    ];

    let board = spec.m5.unwrap_or(&crate::chip::M5_J714);
    let j813 = board.j813_forms;
    let insert = board.hw_data_insert;
    let hw_off = |off: usize| if !insert && off >= 0x267c + 8 { off - 8 } else { off };
    for &(off, val) in M5_PLAT {
        put_u32(hw, m5_hw_reloc_for(off, insert), val);
    }
    for i in 0..12 {
        put_u32(hw, m5_hw_reloc_for(0x25b4 + i * 4, insert), u32::MAX);
    }

    let rows = opp.m5_rows.map(|r| r.states);
    let aux_rows = opp.m5_rows.and_then(|r| r.aux);
    let has_aux = aux_rows.is_some() || opp.aux_count >= 2;
    let n_states: u32 = if board.perf_states.is_some() {
        board.perf_state_count
    } else {
        (opp.count.saturating_sub(1)).clamp(1, 13) as u32
    };
    let total_cores: u32 = board.gpu_cores;
    let enabled_cores: u32 = topo.num_cores_total.max(1);
    wr!(hw;
        d 0x0fb0 => spec.chip_id, d 0x0fb4 => 1, d 0x0fb8 => 1, d 0x10a4 => total_cores,
        d 0x10d4 => board.core_revision.0, d 0x10d8 => board.core_revision.1,
        d 0x10dc => total_cores, d 0x10e0 => n_states,
    );
    if let Some(mask) = board.mcc_mask {
        put_u64(hw, 0x10a8, mask);
    }
    if let Some((word, cores)) = board.topology_words {
        wr!(hw; d 0x100c => word, d 0x1048 => cores);
    }
    wr!(hw;
        d 0x2660 => 0, d hw_off(0x268c) => enabled_cores,
        d hw_off(0x26b0) => board.min_parameter_buffer,
        d hw_off(0x271c) => if j813 && !board.g17p_regs { 0x96 } else { 2000 },
        d hw_off(0x2728) => 0, d hw_off(0x272c) => 1,
        d hw_off(0x283a + 8) => 1, d hw_off(0x283e + 8) => 1,
    );
    if j813 {
        /* Common26 KSM kick-queue seed: KickTimestamp::FIRST (1) and KICK_SLOTS (256). */
        wr!(hw; q hw_off(0x2730) => 1, d hw_off(0x2738) => 256);
    }

    let max_idx = opp.count.saturating_sub(1);
    let used = (n_states as usize) + 1;
    for (index, &curve) in board.rel_freq.iter().enumerate() {
        let rel = if index < used { curve } else { 0 };
        put_u32(hw, 0x1a24 + index * 4, rel);
        if has_aux {
            put_u32(hw, 0x1aa4 + index * 4, rel);
        }
    }
    for st in 0..used {
        let idx = st.min(max_idx);
        let freq = match rows {
            Some(r) => r[st].0,
            None => opp.freq_mhz[idx],
        };
        wr!(hw; d 0x10e4 + st * 4 => freq, d 0x1964 + st * 4 => 0x3f82_8f5c);
        if let Some(r) = rows {
            let (_, core, sram) = r[st];
            for lane in 0..16 {
                let t = if lane < board.perf_tables { lane } else { 0 };
                wr!(hw;
                    d 0x1124 + (st * 16 + lane) * 4 => core[t],
                    d 0x1524 + (st * 16 + lane) * 4 => sram[t],
                );
            }
            continue;
        }
        let v0 = opp.volt_mv[idx];
        let s0 = opp.sram_mv[idx].max(v0).max(720);
        let v1 = opp.volt1_mv[idx];
        let s1 = opp.sram1_mv[idx].max(v1).max(720);
        for lane in 0..16 {
            let use_l1 = opp.lanes >= 2 && lane == 1;
            wr!(hw;
                d 0x1124 + (st * 16 + lane) * 4 => if use_l1 { v1 } else { v0 },
                d 0x1524 + (st * 16 + lane) * 4 => if use_l1 { s1 } else { s0 },
            );
        }
    }
    const RELATIVE_POWER_MAIN: [u32; 16] = [
        0x0000_0000, 0x4106_f651, 0x413e_a3b9, 0x4180_c1c6, 0x41b4_33fc, 0x41cc_af2d, 0x41f7_a8ee,
        0x4210_4b59, 0x4228_d2f7, 0x4249_56c5, 0x426d_29a9, 0x428d_a278, 0x42b4_e595, 0x42c8_0000,
        0x0000_0000, 0x0000_0000,
    ];
    const RELATIVE_POWER_AUX: [u32; 16] = [
        0x0000_0000, 0x4105_a0ed, 0x414a_36f5, 0x418b_74a8, 0x41c1_510d, 0x41df_97fb, 0x420b_e387,
        0x4223_193c, 0x423c_c4e6, 0x4260_4354, 0x427e_f922, 0x4295_7243, 0x42b6_ec22, 0x42c8_0000,
        0x0000_0000, 0x0000_0000,
    ];
    for i in 0..16usize {
        let (main, aux) = match board.rel_power {
            Some(curves) => (
                curves[0].get(i).copied().unwrap_or(0),
                curves[1].get(i).copied().unwrap_or(0),
            ),
            None => (RELATIVE_POWER_MAIN[i], RELATIVE_POWER_AUX[i]),
        };
        wr!(hw; d 0x19e4 + i * 4 => main, d 0x1a64 + i * 4 => aux);
    }
    for index in 0..16usize {
        put_u32(hw, 0x1ae4 + index * 4, index as u32);
    }
    if let Some(aux) = aux_rows {
        let aux_base = 0x1cacusize;
        hw[aux_base..aux_base + 0x148].fill(0);
        wr!(hw; d aux_base => 13, d aux_base + 0x04 => 14);
        for (st, &(mhz, core, sram)) in aux.iter().enumerate() {
            put_u32(hw, aux_base + 0x08 + st * 4, mhz);
            for lane in 0..2 {
                wr!(hw;
                    d aux_base + 0x48 + st * 8 + lane * 4 => core[lane],
                    d aux_base + 0xc8 + st * 8 + lane * 4 => sram[lane],
                );
            }
        }
    } else if opp.aux_count >= 2 {
        let aux_base = 0x1cacusize;
        let aux_n = opp.aux_count.min(14);
        wr!(hw; d aux_base => (aux_n - 1) as u32, d aux_base + 0x04 => aux_n as u32);
        let floor = opp.aux_sram_floor_mv;
        for st in 0..aux_n {
            put_u32(hw, aux_base + 0x08 + st * 4, opp.aux_freq_mhz[st]);
            let c0 = opp.aux_volt0_mv[st];
            let s0 = c0.max(floor);
            wr!(hw; d aux_base + 0x48 + st * 8 => c0, d aux_base + 0xc8 + st * 8 => s0);
            if opp.aux_lanes >= 2 {
                let c1 = opp.aux_volt1_mv[st];
                let s1 = c1.max(floor);
                wr!(hw;
                    d aux_base + 0x48 + st * 8 + 4 => c1, d aux_base + 0xc8 + st * 8 + 4 => s1,
                );
            }
        }
    }

    const M5_LOW_COMP_BASE: u64 = 0x70_0184_8000;
    const M5_COMP_STRIDE: u64 = 0x2_8000;
    let _ = comp1_va;
    let low_comp_base = if j813 { COMMON26_LOW_COMP_BASE } else { M5_LOW_COMP_BASE };
    for slot in 0..4usize {
        let base = hw_off(0x2734 + 8) + slot * 0x20;
        let low_va = low_comp_base + (slot as u64) * M5_COMP_STRIDE;
        let high_va = comp0_va + (slot as u64) * M5_COMP_STRIDE;
        wr!(hw;
            q base => low_va, q base + 0x08 => high_va, d base + 0x10 => 0x800,
            d base + 0x14 => 0x40, d base + 0x18 => slot as u32,
        );
    }
    wr!(hw; q hw_off(0x27cc + 8) => qos_va, q hw_off(0x27dc) => kick_shared_va);
    for &(off, val) in board.hw_words {
        put_u32(hw, off, val);
    }
    if !j813 && abi_id == FwAbiId::V27_3 && hw.len() >= M5_HW_DATA_SIZE {
        relocate_in_place(&mut hw[..M5_HW_DATA_SIZE], M5_27_3_HW_DATA_BANDS);
        put_u32(hw, M5_27_3_HW_FORCED_IDLE_TIMEOUT_OFF, M5_27_3_HW_FORCED_IDLE_TIMEOUT_MS);
    }

    if board.common26_graph {
        encode_common26b123_policy(hw, policy_state_va, aon_ptd_va);
        encode_common26_g17p_region_c(rc);
        return;
    }

    for off in [0x3d98usize, 0x3db0] {
        put_u32(hw, off - 0x3380 + 0x34c0, u32::MAX);
    }

    let pol = 0x5380usize;
    let pol_27_2 = m5_uses_27_2_layout(abi_id);
    if j813 {
        let pol_size = if pol_27_2 { COMMON26_POLICY_SIZE_27_2 } else { COMMON26_POLICY_SIZE_27_0 };
        if hw.len() >= pol + pol_size {
            let p = &mut hw[pol..pol + pol_size];
            for &(off, val) in COMMON26_POL_CTRL {
                put_u32(p, usize::from(off), val);
            }
            for i in 0..14usize {
                put_u32(p, 0xd0 + i * 4, 0x3f82_8f5c);
            }
            for i in 0..512usize {
                put_u16(p, 0x1ca7 + i * 2, i16::MAX as u16);
            }
            if let Some(rec) = spec.aon_ptd_records.first() {
                put_u32(p, 0x64e0, rec[0]);
            }
            for &(off, val) in board.policy_words {
                put_u32(p, off, val);
            }
            wr!(p; q 0x3d30 => policy_state_va, q 0x64d8 => aon_ptd_va);
            if pol_27_2 {
                relocate_in_place(p, COMMON26_POLICY_BANDS_27_2);
                put_u32(p, 0x2f28, 5000);
            }
        }
    } else if hw.len() >= pol + if pol_27_2 { M5_27_2_POLICY_SIZE } else { 0x126b0 } {
        let pol_size = if pol_27_2 { M5_27_2_POLICY_SIZE } else { 0x126b0 };
        let p = &mut hw[pol..pol + pol_size];
        let max_pct = n_states * 100;
        let max_pwr: u32 = if spec.max_power_budget != 0 {
            spec.max_power_budget
        } else {
            0x0001_8244
        };
        wr!(p;
            d 0x04 => 200_000, d 0x08 => 200_000, d 0x10 => 4, d 0x14 => 0x3f80_0000, d 0x2c => 1,
            d 0x30 => 1, d 0x40 => 100, d 0x44 => 1, d 0x48 => max_pct, d 0x50 => 100,
            d 0x60 => 4, d 0x64 => 0x3f80_0000, d 0x6c => 1, d 0x70 => 1, d 0x80 => 100,
            d 0x84 => 1, d 0x88 => max_pct, d 0x90 => 100, d 0x9c => 1, d 0xa0 => 1, d 0xa4 => 1,
            d 0xa8 => 1,
        );
        for i in 0..14usize {
            put_u32(p, 0xd4 + i * 4, 0x3f82_8f5c);
        }
        for i in 0..512usize {
            put_u16(p, 0x1cab + i * 2, i16::MAX as u16);
        }
        #[rustfmt::skip]
        const M5_POL_CTRL: &[(usize, u32)] = &[
            (0x09cc, 0x0000_0271), (0x09d8, 0x3f7f_2e9f), (0x09e0, 0x3b51_6154),
            (0x09e8, 0x3ca5_9586), (0x09f4, 0x47c1_2200), (0x09f8, 0x40a9_0fdb),
            (0x0a00, 0xbc57_6554), (0x0a04, 0x0000_0028), (0x0a84, 0x0000_0008),
            (0x0a90, 0x3f00_0000), (0x0a98, 0x3f00_0000), (0x0aa0, 0x3e0b_4396),
            (0x0aac, 0x4780_0000), (0x0ab0, 0x3e99_999a), (0x0abc, 0x0000_0028),
            (0x0adc, 0x0000_0010), (0x0ae4, 0x0005_dc00), (0x0b3c, 0x0000_004b),
            (0x0b44, 0x0000_0055), (0x0b48, 0x0000_0032), (0x0b4c, 0x0000_0006),
            (0x0b50, 0x0000_0001), (0x0b54, 0x0000_0006), (0x0b58, 0x0000_0001),
            (0x0b60, 0x3f4c_cccd), (0x0b64, 0x3f7e_b852), (0x0b68, 0x3e4c_cccd),
            (0x0b6c, 0x3ba3_d70a), (0x0b70, 0x3f85_0e56), (0x0b74, 0x3f85_0e56),
            (0x0b7c, 0x42be_0000), (0x0b80, 0x4060_0000), (0x0b84, 0x4060_0000),
            (0x0b88, 0x414a_1af3), (0x0b8c, 0x0000_0064), (0x0b94, 0x0000_0064),
            (0x0ba0, 0x0000_004a), (0x0ba8, 0x0000_0001), (0x0bd4, 0x0000_0064),
            (0x0bf4, 0x0000_0401), (0x0bf8, 0x0000_6400), (0x0bfc, 0x0000_0a00),
            (0x0c00, 0x001f_4000), (0x0c04, 0x0001_2c00), (0x0c08, 0x000f_a000),
            (0x0c0c, 0x0001_2c00), (0x0c10, 0x0007_d000), (0x0c14, 0x0001_2c00),
            (0x0c18, 0x0003_e800), (0x0c1c, 0x0001_9000), (0x0c20, 0x0000_0100),
            (0x0c78, 0x0000_0001), (0x22ac, 0x4780_0000), (0x22b0, 0x42c8_0000),
            (0x22b4, 0x44a2_8000), (0x22b8, 0x0000_0654), (0x22cc, 0x0000_0064),
            (0x22d4, 0x42c8_0000), (0x22e0, 0x3f4c_cccd), (0x22e4, 0x3e4c_cccd),
            (0x2328, 0x6fcc_3fcc), (0x232c, 0x6fcc_3fcc), (0x234c, 0x0000_1f40),
            (0x2354, 0x0000_0004), (0x2368, 0x3f80_0000), (0x2370, 0x40ad_5555),
            (0x237c, 0x4780_0000), (0x2380, 0x4208_0000), (0x238c, 0x0000_0028),
            (0x23a0, 0x0000_2af8), (0x2cec, 0x0000_0020), (0x2cf0, 0x4200_0006),
            (0x2cfc, 0x0000_0003), (0x2d24, 0x0000_1f40), (0x2d2c, 0x0000_0004),
            (0x2d40, 0x3f80_0000), (0x2d48, 0x4085_5555), (0x2d54, 0x4780_0000),
            (0x2d58, 0x4208_0000), (0x2d64, 0x0000_0064), (0x2d78, 0x0000_2bc0),
            (0x36c4, 0x0000_0020), (0x36c8, 0x4200_0006), (0x3fdc, 0xb852_0000),
            (0x3fe0, 0x0000_3f7e), (0x3fe4, 0xd70a_0000), (0x3fe8, 0x0000_3ba3),
            (0x3ff0, 0x0000_43c8), (0x3ffc, 0x0000_4780), (0x4000, 0x0000_42c8),
            (0x4008, 0x0384_bac8), (0x400c, 0x0514_0000), (0x4010, 0x03e8_0000),
            (0x4018, 0x8000_0000), (0x401c, 0x26ac_453b), (0x4050, 0x0514_0000),
            (0x406c, 0x00c8_0000), (0x4138, 0x0000_0001), (0x41cc, 0x0001_0001),
            (0x41d0, 0x0004_0000), (0x41e8, 0x023f_0000), (0x41ec, 0x0001_0000),
            (0x41f0, 0x0001_0000), (0x4208, 0x0240_0000), (0x420c, 0x0001_0000),
            (0x4210, 0x0001_0000), (0x4228, 0x0241_0000), (0x42d4, 0x0064_0000),
            (0x42f8, 0x0000_0001), (0x438c, 0x0001_0001), (0x4390, 0x0004_0000),
            (0x43a8, 0x025b_0000), (0x43ac, 0x0001_0000), (0x43b0, 0x0001_0000),
            (0x43c8, 0x025c_0000), (0x43cc, 0x0001_0000), (0x43d0, 0x0001_0000),
            (0x43e8, 0x025d_0000), (0x4494, 0x0064_0000), (0x449c, 0x0000_0001),
            (0x44bc, 0x3f80_0000), (0x44c0, 0x0000_0004), (0x44c4, 0x0000_0008),
            (0x44c8, 0x0002_ee00), (0x4598, 0x0000_007c), (0x45a4, 0x3f77_bdef),
            (0x45ac, 0x3d04_2108), (0x45b4, 0x3cf5_c290), (0x45c0, 0x4780_0000),
            (0x45c4, 0x3f19_999a), (0x45d0, 0x0000_0028), (0x45e0, 0x47c1_2200),
            (0x45f0, 0x0000_00f8), (0x45f8, 0x005a_d200), (0x4658, 0x0000_0001),
            (0x4728, 0x0000_0032), (0x472c, 0x0000_0001), (0x4734, 0x3f63_8e39),
            (0x4738, 0x3f2a_aaab), (0x473c, 0x3de3_8e39), (0x4740, 0x3eaa_aaab),
            (0x4744, 0xbecc_cccd), (0x4748, 0xbecc_cccd), (0x4750, 0x4780_0000),
            (0x4754, 0xc0a0_0000), (0x4758, 0xc0a0_0000), (0x4760, 0x0000_0064),
            (0x4768, 0x0000_0064), (0x4770, 0x45fa_0000), (0x4774, 0x0000_0578),
            (0x477c, 0x0000_000e), (0x4780, 0x0000_0048), (0x4784, 0x0000_0018),
            (0x4788, 0x001a_5e00), (0x4790, 0x0008_ca00), (0x479c, 0x4780_0000),
            (0x47c4, 0x0000_1f40), (0x47c8, 0x0000_0004), (0x47cc, 0x0000_09c4),
            (0x47d0, 0x0000_0258), (0x47d4, 0x0000_0002), (0x47d8, 0x0000_0004),
            (0x47dc, 0x0000_0032), (0x480c, 0x4780_0000), (0x481c, 0x0000_0028),
            (0x48ec, 0x0000_0001), (0x48f0, 0x0000_0001), (0x4910, 0x0000_0dac),
            (0x4914, 0x0000_03e8), (0x4918, 0x0000_0bb8), (0x49c0, 0x0000_0064),
            (0x49c4, 0x0000_0020), (0x49cc, 0x0000_0001), (0x49d0, 0x0000_0001),
            (0x49fc, 0x0000_01f4), (0x4aa0, 0x0000_0064), (0x4aa4, 0x0000_0020),
            (0x4ac8, 0x0000_0004), (0x4ad4, 0x3f78_0000), (0x4adc, 0x3d00_0000),
            (0x4ae4, 0x40a0_0000), (0x4af0, 0x4780_0000), (0x4af4, 0x4170_0000),
            (0x4b00, 0x0000_04b0), (0x4b94, 0x42c8_0000), (0x4ba4, 0x0000_0003),
            (0x4ba8, 0x6fcc_3fcc), (0x4bac, 0x6fcc_3fcc), (0x4bcc, 0x0000_007d),
            (0x4bd0, 0x0000_0001), (0x11a24, 0x6730_5452), (0x11a28, 0x6731_5452),
            (0x11a6c, 0x7230_5452), (0x121a4, 0x0000_0001), (0x121b0, 0x44d5_c000),
            (0x121b4, 0x44d2_0000), (0x12230, 0x4314_0000), (0x12234, 0x4314_0000),
            (0x12280, 0x43d6_0000), (0x122e0, 0x0000_186a),
        ];
        for &(off, val) in M5_POL_CTRL {
            put_u32(p, off, val);
        }
        for &off in &[
            0x0a08usize, 0x0a0c, 0x0a4c, 0x0ac0, 0x0b90, 0x22d8, 0x2390, 0x2394, 0x23d4, 0x2d68,
            0x2d6c, 0x2dac, 0x4124, 0x45d4, 0x45d8, 0x4618, 0x4764, 0x4820, 0x49b8, 0x49bc,
            0x4a98, 0x4a9c, 0x4b04, 0x4b08, 0x4b14, 0x4b48,
        ] {
            put_u32(p, off, max_pct);
        }
        for &off in &[0x0a18usize, 0x0ad0, 0x44a4, 0x44a8, 0x44ac, 0x45e4] {
            put_u32(p, off, max_pwr);
        }
        for &off in &[0x09f4usize, 0x45e0] {
            put_u32(p, off, board.max_power_f32);
        }
        for &(off, val) in board.controller_words {
            put_u32(p, off, val);
        }
        wr!(p; q 0x8254 => policy_state_va, q 0x11a1c => aon_ptd_va);
        if pol_27_2 {
            relocate_in_place(p, M5_27_2_POLICY_BANDS);
            for &(off, val) in m5_27_2_policy_words(board) {
                put_u32(p, off, val);
            }
        }
    }

    let max_pwr: u32 = if spec.max_power_budget != 0 {
        spec.max_power_budget
    } else {
        0x0001_8244
    };
    encode_m5_region_c_for(rc, n_states, max_pwr, board.idle_standby_us, j813, board.region_c_words);
}

#[cfg(CONFIG_KUNIT = "y")]
pub(crate) fn encode_m5_region_c(rc: &mut [u8], n_states: u32, max_pwr: u32, idle_standby_us: u32) {
    encode_m5_region_c_for(rc, n_states, max_pwr, idle_standby_us, false, &[]);
}

pub(crate) fn encode_m5_region_c_for(
    rc: &mut [u8], n_states: u32, max_pwr: u32, idle_standby_us: u32, common26: bool,
    board_words: &[(usize, u32)],
) {
    if rc.len() < 0x1ca0 {
        return;
    }
    rc.fill(0);

    wr!(rc; d 0x0024 => 0xbb8, d 0x0030 => 1, d 0x0034 => 1, d 0x003c => 0x78);
    const RC_RUN_0054: [u8; 24] = [
        0xff, 0xff, 0x28, 0x00, 0xff, 0xff, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x01,
        0x00, 0x00, 0x00, 0x03, 0x00, 0x00, 0x00, 0x01, 0x00,
    ];
    rc[0x0054..0x006c].copy_from_slice(&RC_RUN_0054);
    wr!(rc;
        d 0x0078 => 1, d 0x0084 => 0x254e, d 0x0088 => 0x03e8, d 0x008c => 0x03e8,
        d 0x0098 => 0x03e8,
    );

    const RC_RUN_07C4: [u32; 14] = [
        0x0000_07d0, 0x3f80_0000, 0x3f4c_cccd, 0x3e4c_cccd, 0x3f66_6666, 0x3dcc_cccd, 0x3e80_0000,
        0x3f19_999a, 0x3f66_6666, 0x0000_0006, 0x0000_0001, 0x0000_0001, 0x0000_0064, 0x0000_0064,
    ];
    for (i, &w) in RC_RUN_07C4.iter().enumerate() {
        put_u32(rc, 0x07c4 + i * 4, w);
    }
    const RC_RUN_0998: [u32; 4] = [0x28, 0x0a, 0xfa, 1];
    for (i, &w) in RC_RUN_0998.iter().enumerate() {
        put_u32(rc, 0x0998 + i * 4, w);
    }
    const RC_RUN_09B8: [u32; 7] = [2, 0x28, 5, 0, 0x28, 0x32, 1];
    for (i, &w) in RC_RUN_09B8.iter().enumerate() {
        put_u32(rc, 0x09b8 + i * 4, w);
    }
    wr!(rc; d 0x0e1c => 0x0000_0100, d 0x0e38 => 0x0000_0300, d 0x0e3c => 0x0000_0100);

    for &(off, val) in &[
        (0x0084usize, 0x0000_5eb0u32),
        (0x0088, 0x0000_04b0),
        (0x008c, 0x0000_04b0),
        (0x0098, 0x0000_04b0),
        (0x07c4, 0x0000_04e2),
        (0x07e0, 0x3f33_3333),
        (0x09a8, 0x0000_0333),
        (0x0e38, 0),
        (0x0e3c, 0),
        (0x0e58, 0x0000_0300),
        (0x0e5c, 0x0000_0100),
    ] {
        put_u32(rc, off, val);
    }

    rc.copy_within(0x0038..0x0e78, 0x003c);
    rc[0x0038..0x003c].fill(0);
    if common26 {
        wr!(rc; d 0x0038 => 1, d 0x09b0 => 0x200, d 0x09dc => 50, d 0x0e0c => 250);
        for &(off, val) in board_words {
            put_u32(rc, off, val);
        }
        return;
    }
    wr!(rc; d 0x07c8 => 1500, d 0x07e4 => 0x3f4c_cccd, d 0x009c => 1300);

    rc.copy_within(0x0e10..0x0e78, 0x1c34);
    rc[0x09e4..0x1c34].fill(0);
    rc.copy_within(0x07f4..0x09e4, 0x07f8);
    wr!(rc; d 0x07f4 => 1, d 0x09e0 => 50);

    wr!(rc;
        d 0x0034 => 1, d 0x0038 => 1, d 0x0088 => max_pwr, d 0x008c => n_states * 100,
        d 0x0090 => n_states * 100, d 0x009c => (n_states + 1) * 100, d 0x07c8 => idle_standby_us,
        d 0x07e4 => 0x3f19_999a, d 0x1c30 => 250,
    );
    const FW_UTIL: [u8; 32] = [
        1, 0, 0, 0, 0, 2, 2, 1, 1, 40, 10, 1, 1, 1, 2, 40, 10, 1, 1, 1, 2, 40, 10, 1, 1, 1, 1, 40,
        10, 1, 1, 0,
    ];
    rc[0x09e8..0x0a08].copy_from_slice(&FW_UTIL);
}

pub(crate) fn populate_sksm_bundle(
    spec: &ChipSpec, topo: &Topology, uat: Option<&Uat>, opp: &OppTable, out: &mut InitData,
) {
    let is_m5 = spec.is_m5_family();
    let j813 = spec.is_j813_forms();
    let abi_id = out.profile.abi_id;
    let m5_27_2 = is_m5 && m5_uses_27_2_layout(abi_id);
    let sh_delta = if is_m5 { m5_shared_post_policy_delta(abi_id) } else { 0 };
    let pr_delta = if is_m5 && !j813 { m5_priv_post_status_cfg_delta(abi_id) } else { 0 };
    let bva = out.bundle.gpu_va;
    let pva = out.priv_cluster.gpu_va;
    let pri_mc_off: usize = if j813 {
        0x1f4c0 + sh_delta
    } else if is_m5 {
        0x2a380 + sh_delta
    } else {
        0x1e5c0
    };
    let sec_mc_off: usize = if j813 {
        0x23980 + sh_delta
    } else if is_m5 {
        0x2e840 + sh_delta
    } else {
        0x22a80
    };
    let rep_off: usize = if j813 {
        0x0d400 + sh_delta
    } else if is_m5 {
        0x182c0 + sh_delta
    } else {
        0x0c500
    };
    let policy_off: usize = if is_m5 { 0x05380 } else { 0x05240 };
    let pri_status_a_off: usize = if j813 {
        COMMON26B123_PRI_STATUS_A_OFF
    } else if is_m5 {
        m5_pri_status_a_off(abi_id)
    } else {
        0x00ee40
    };
    let sec_status_a_off: usize = if j813 {
        0x0c3440
    } else if is_m5 {
        0x0c34c0 + pr_delta
    } else {
        0x0c3100
    };
    let sec_ctrl_off: usize = if j813 {
        0x177700
    } else if is_m5 {
        0x177780 + pr_delta
    } else {
        0x1770c0 + 0x300
    };
    let sec_cfg_off: usize = if j813 {
        0x177740
    } else if is_m5 {
        0x1777c0 + pr_delta
    } else {
        0x1770c0 + 0x340
    };
    let sec_aux_status_off: usize = if j813 {
        0x1777c0
    } else if is_m5 {
        0x177880 + pr_delta
    } else {
        0x1770c0 + 0x3c0
    };
    let pwr_state_off: usize = if is_m5 { 0x00ea80 } else { 0x00e780 };
    let low_pb = if j813 { COMMON26_LOW_PB_DESCRIPTORS } else { LOW_PB_DESCRIPTORS };
    let low_pp = if j813 { COMMON26_LOW_PAGE_POOL_DESCRIPTORS } else { LOW_PAGE_POOL_DESCRIPTORS };
    let low_comp = if j813 { COMMON26_LOW_COMP_BASE } else { 0x70_0184_8000 };

    const M5_WORK_OFFS: [usize; 12] = [
        0x1cb80, 0x22b80, 0x28b80, 0x1b380, 0x21380, 0x27380, 0x19b80, 0x1fb80, 0x25b80, 0x18380,
        0x1e380, 0x24380,
    ];
    const COMMON26_WORK_OFFS: [usize; 12] = [
        0x11cc0, 0x17cc0, 0x1dcc0, 0x104c0, 0x164c0, 0x1c4c0, 0x0ecc0, 0x14cc0, 0x1acc0, 0x0d4c0,
        0x134c0, 0x194c0,
    ];
    const HAL200_WORK_OFFS: [usize; 12] = [
        0x10dc0, 0x16dc0, 0x1cdc0, 0x0f5c0, 0x155c0, 0x1b5c0, 0x0ddc0, 0x13dc0, 0x19dc0, 0x0c5c0,
        0x125c0, 0x185c0,
    ];
    const GRID_OFFS: [usize; 12] = [
        0x0c0, 0x1c0, 0x2c0, 0x080, 0x180, 0x280, 0x040, 0x140, 0x240, 0x000, 0x100, 0x200,
    ];
    const M5_VIEWS: [u64; 5] = [0x2880, 0x34c0, 0x4540, 0x17a40, 0x17ac0];
    const COMMON26_VIEWS: [u64; 5] = [0x2880, 0x34c0, 0x4540, 0xcb80, 0xcc00];
    const HAL200_VIEWS: [u64; 5] = [0x2740, 0x3380, 0x4400, 0xbc80, 0xbd00];

    if !out.pb_desc.cpu.is_null() && !out.page_pool_desc.cpu.is_null() {
        // SAFETY: each `InitData` buffer is its own allocation and this is its only live slice.
        let pb = unsafe { out.pb_desc.as_mut_slice() };
        wr!(pb;
            d 0x00 => 0x1_9000, d 0x04 => 0x20, d 0x10 => 0x7_7000, d 0x14 => 0x80,
            d 0x18 => 0x17, d 0x1c => 0x17,
        );

        // SAFETY: each `InitData` buffer is its own allocation and this is its only live slice.
        let pp = unsafe { out.page_pool_desc.as_mut_slice() };
        wr!(pp;
            q 0x00 => (0x4_0000u64 << 41) | (LOW_RENDER_PAGE_LIST >> 7),
            q 0x08 => 0x3d40_0000_3400, q 0x10 => 0x1d00,
        );
        let c_pages: u64 = 21 * 0x100;
        wr!(pp;
            q 0x20 => (0x4_0000u64 << 41) | (LOW_COMPUTE_POOL_PAGE_LIST >> 7),
            q 0x28 => c_pages << 33, q 0x30 => c_pages,
        );

        if let Some(u) = uat {
            let _ = u.map_lower_fw_pages(low_pb, out.pb_desc.pages(), PTE_GPU_SHARED_RW);
            let _ = u.map_lower_fw_pages(low_pp, out.page_pool_desc.pages(), PTE_GPU_SHARED_RW);
            if is_m5 {
                for slot in 0..4u64 {
                    let off = slot * 0x2_8000;
                    let _ = u.map_lower_fw_pages(
                        low_comp + off,
                        out.comp_ring0.pages_slice(off as usize, 0x2_0000),
                        PTE_GPU_SHARED_RW,
                    );
                }
            }
        }
    }

    // SAFETY: each `InitData` buffer is distinct and these are their only live slices.
    let (bundle, priv_buf, rc) = unsafe {
        (out.bundle.as_mut_slice(), out.priv_cluster.as_mut_slice(), out.policy.as_mut_slice())
    };

    if !is_m5 {
        populate_g17p_hwdata(
            spec,
            opp,
            bundle,
            rc,
            out.comp_ring0.gpu_va,
            out.comp_ring1.gpu_va,
            out.qos.gpu_va,
        );
    } else {
        let has_aon = spec.m5.is_none_or(|b| b.aon_ptd);
        let aon_ptd_va = if has_aon {
            // SAFETY: each `InitData` buffer is its own allocation and this is its only live slice.
            let ra = unsafe { out.region_a.as_mut_slice() };
            if ra.len() >= 0x2000 + spec.aon_ptd_records.len() * 12 {
                for (i, rec) in spec.aon_ptd_records.iter().enumerate() {
                    for (w, &val) in rec.iter().enumerate() {
                        put_u32(ra, 0x2000 + i * 12 + w * 4, val);
                    }
                }
            }
            out.region_a.gpu_va + 0x2000
        } else {
            0
        };
        populate_m5_hwdata(
            spec,
            abi_id,
            topo,
            opp,
            bundle,
            rc,
            out.comp_ring0.gpu_va,
            out.comp_ring1.gpu_va,
            out.qos.gpu_va,
            out.lower_uma.gpu_va,
            pva + sec_aux_status_off as u64,
            aon_ptd_va,
        );
    }

    let work_offs = if j813 {
        &COMMON26_WORK_OFFS
    } else if is_m5 {
        &M5_WORK_OFFS
    } else {
        &HAL200_WORK_OFFS
    };
    let views = if j813 {
        &COMMON26_VIEWS
    } else if is_m5 {
        &M5_VIEWS
    } else {
        &HAL200_VIEWS
    };

    wr!(bundle;
        q pri_mc_off => bva, q pri_mc_off + 0x008 => bva + rep_off as u64,
        q pri_mc_off + 0x010 => bva + rep_off as u64,
    );

    let put_ch = |buf: &mut [u8], base: usize, ch: usize, p: [u64; 4]| {
        let o = base + 0x20 + ch * core::mem::size_of::<FwChanEntry>();
        wr!(buf; q o => p[0], q o + 8 => p[1], q o + 16 => p[2], q o + 24 => p[3]);
    };

    for ch in 0..12 {
        let st_va = pva + GRID_OFFS[ch] as u64;
        let ring_off = work_offs[ch] + sh_delta;
        put_ch(
            bundle,
            pri_mc_off,
            ch,
            [st_va, st_va + 0x10, st_va + 0x20, bva + ring_off as u64],
        );
        // SAFETY: offsets are inside `priv_cluster` and `bundle` allocations.
        unsafe {
            out.work_states[ch] = out.priv_cluster.cpu.add(GRID_OFFS[ch]).cast();
            out.work_rings[ch] = out.bundle.cpu.add(ring_off).cast();
        }
    }
    put_ch(
        bundle,
        pri_mc_off,
        12,
        [
            pva + 0x300,
            pva + 0x310,
            pva + 0x320,
            bva + (pri_mc_off + 0x4c0) as u64,
        ],
    );
    let psa = pva + pri_status_a_off as u64;
    put_ch(bundle, pri_mc_off, 13, [psa + 0x40, psa + 0x2c0, psa + 0x80, psa + 0x4ac0]);
    put_ch(bundle, pri_mc_off, 14, [psa + 0x240, psa + 0xa6ac0, psa + 0x280, psa + 0xafac0]);
    put_ch(bundle, pri_mc_off, 15, [psa + 0x2d2c0, 0, 0, 0]);

    for (i, &v) in views.iter().enumerate() {
        let off = if i >= 3 { v + sh_delta as u64 } else { v };
        put_u64(bundle, pri_mc_off + 0x254 + i * 8, bva + off);
    }
    wr!(bundle;
        q pri_mc_off + 0x2d0 => if out.zero_page.gpu_va != 0 {
            out.zero_page.gpu_va
        } else {
            out.region_a.gpu_va
        },
        q pri_mc_off + 0x2d8 => low_pb, q pri_mc_off + 0x2e0 => out.pb_desc.gpu_va,
        q pri_mc_off + 0x2e8 => low_pp,
        q pri_mc_off + 0x2f0 => out.page_pool_desc.gpu_va, d pri_mc_off + 0x32c => 1,
        d pri_mc_off + 0x344 => 0xabcd_abcd, d pri_mc_off + 0x3e0 => 0xff,
    );

    wr!(bundle;
        q sec_mc_off => bva, q sec_mc_off + 0x008 => bva + rep_off as u64,
        q sec_mc_off + 0x010 => bva + rep_off as u64,
    );
    let sc = pva + sec_ctrl_off as u64;
    put_ch(bundle, sec_mc_off, 12, [sc, sc + 0x10, sc + 0x20, bva + (sec_mc_off + 0x4c0) as u64]);
    let ssa = pva + sec_status_a_off as u64;
    put_ch(bundle, sec_mc_off, 13, [ssa + 0x40, ssa + 0x2c0, ssa + 0x80, ssa + 0x4ac0]);
    put_ch(bundle, sec_mc_off, 14, [ssa + 0x240, ssa + 0xa6ac0, ssa + 0x280, ssa + 0xafac0]);
    put_ch(bundle, sec_mc_off, 15, [ssa + 0x2d2c0, 0, 0, 0]);
    wr!(bundle;
        q sec_mc_off + 0x2d8 => low_pb,
        q sec_mc_off + 0x2e8 => low_pp,
        d sec_mc_off + 0x300 => spec.m5.map_or(if is_m5 { 0x0c } else { 0x04 }, |b| b.secondary_kind),
        q sec_mc_off + if is_m5 { 0x481 } else { 0x471 } => bva + policy_off as u64,
    );

    wr!(bundle;
        d pri_mc_off + 0x4c0 => if is_m5 {
            abi::DEVCTL_M5_OPEN_PRI
        } else {
            abi::DEVCTL_HAL200_OPEN_PRI
        },
        d sec_mc_off + 0x4c0 => abi::DEVCTL_SKSM_OPEN_SEC,
    );
    wr!(priv_buf; d 0x300 + 0x20 => 1, d sec_ctrl_off + 0x20 => 1);
    out.pri_devctl_prod = 1;

    wr!(priv_buf;
        d pri_status_a_off + 0x04 => 1, d sec_status_a_off + 0x04 => 1, d 0x340 + 0x04 => 1,
    );
    if spec.is_common26_graph() {
        let status_b_va = pva + 0x340;
        let cfg_rel = pwr_state_off - 0x340;
        /* 26B123 status_config shifts 0x6c4 -> 0x6cc (+8). */
        let link_off = COMMON26_STATUS_CONFIG_LINK_WORD + 8;
        wr!(priv_buf;
            q 0x340 + 0x4ac0 => out.fwctl.gpu_va, q 0x340 + 0x4ac8 => out.fwctl.gpu_va + 0x40,
            d 0x340 + 0xe714 => 1, d 0x340 + 0xe71c => 0,
            q 0x340 + 0xe720 => status_b_va + (cfg_rel + link_off) as u64,
        );
        if priv_buf.len() >= pwr_state_off + COMMON26B123_STATUS_CONFIG_SIZE {
            encode_common26b123_status_config(
                &mut priv_buf[pwr_state_off..pwr_state_off + COMMON26B123_STATUS_CONFIG_SIZE],
                status_b_va,
            );
        }
        if sec_cfg_off + 0x80 <= priv_buf.len() {
            fill_words(&mut priv_buf[sec_cfg_off..sec_cfg_off + 0x80], G17P_SEC_CFG);
            put_u32(priv_buf, sec_cfg_off + 0x10, 2);
        }
    } else if is_m5 {
        let status_b_va = pva + 0x340;
        let cfg_rel = pwr_state_off - 0x340;
        let link_off = if j813 {
            if m5_27_2 { 0x6cc } else { 0x6c4 }
        } else if m5_27_2 {
            0x784
        } else {
            0x774
        };
        wr!(priv_buf;
            q 0x340 + 0x4ac0 => out.fwctl.gpu_va, q 0x340 + 0x4ac8 => out.fwctl.gpu_va + 0x40,
            d 0x340 + 0xe714 => 1, d 0x340 + 0xe71c => 0,
            q 0x340 + 0xe720 => status_b_va + (cfg_rel + link_off) as u64,
        );
        for &(off, val) in M5_STATUS_CONFIG_WORDS {
            put_u32(priv_buf, pwr_state_off + off, val);
        }
        if j813 {
            for &(off, val) in &[
                (0x1dcusize, 1u32), (0x1e0, 29_000), (0x4e8, 0x0001_0001), (0x59c, 1),
                (0x5a0, 0x2bc), (0x5a4, 0xa), (0x5a8, 0xdac), (0x5ac, 0x3e8), (0x5b0, 0xbb8),
                (0x5b4, 0), (0x5b8, 0),
            ] {
                put_u32(priv_buf, pwr_state_off + off, val);
            }
            /* Common26 16x16 status_config tables at +0x1e8 (u16) and +0x3e8 (u8), enabled by
             * +0x4e8 = 0x0001_0001 (stock g17/fw/m5/initdata.rs:2833-2842). */
            if priv_buf.len() >= pwr_state_off + 0x4e8 {
                let sc = &mut priv_buf[pwr_state_off..pwr_state_off + 0x4e8];
                for row in 0..16usize {
                    for col in 0..16usize {
                        let active = row != 0 && col != 0;
                        put_u16(
                            sc,
                            0x1e8 + 2 * (row * 16 + col),
                            if active { (col * 0x1000 - 1) as u16 } else { 0 },
                        );
                        sc[0x3e8 + row * 16 + col] =
                            if active { (col * 0x10 - 1) as u8 } else { 0 };
                    }
                }
            }
            wr!(priv_buf;
                d pwr_state_off + 0x6c4 => 1, q pwr_state_off + 0x6c8 => status_b_va + 0xe71c,
            );
            if m5_27_2 && priv_buf.len() >= pwr_state_off + COMMON26_STATUS_CONFIG_SIZE_27_2 {
                let sc =
                    &mut priv_buf[pwr_state_off..pwr_state_off + COMMON26_STATUS_CONFIG_SIZE_27_2];
                relocate_in_place(sc, COMMON26_STATUS_CONFIG_BANDS_27_2);
                put_u32(sc, 0x5b8, 5000);
            }
        } else {
            wr!(priv_buf;
                d pwr_state_off + 0x774 => 1, q pwr_state_off + 0x778 => status_b_va + 0xe71c,
            );
            if m5_27_2 && priv_buf.len() >= pwr_state_off + M5_27_2_STATUS_CONFIG_SIZE {
                let sc = &mut priv_buf[pwr_state_off..pwr_state_off + M5_27_2_STATUS_CONFIG_SIZE];
                relocate_in_place(sc, M5_27_2_STATUS_CONFIG_BANDS);
                for &(off, val) in M5_27_2_STATUS_CONFIG_WORDS {
                    put_u32(sc, off, val);
                }
            }
        }
        if sec_cfg_off + 0x80 <= priv_buf.len() {
            fill_words(&mut priv_buf[sec_cfg_off..sec_cfg_off + 0x80], G17P_SEC_CFG);
            put_u32(priv_buf, sec_cfg_off + 0x10, 2);
        }
    } else {
        wr!(priv_buf;
            q 0x340 + 0x48e0 => out.fwctl.gpu_va, q 0x340 + 0x48e8 => out.fwctl.gpu_va + 0x40,
            d 0x340 + 0xe434 => 1,
        );
        fill_words(&mut priv_buf[pwr_state_off..pwr_state_off + 0x6c0], G17P_POWER_STATE);
        if sec_cfg_off + 0x80 <= priv_buf.len() {
            fill_words(&mut priv_buf[sec_cfg_off..sec_cfg_off + 0x80], G17P_SEC_CFG);
        }
        if bundle.len() >= 0x8ee0 {
            put_u64(bundle, 0x8000 + 0xed8, pva + sec_aux_status_off as u64);
        }
    }

    // SAFETY: offsets are inside `priv_cluster` and `bundle` allocations.
    unsafe {
        out.pri_ctrl_state = out.priv_cluster.cpu.add(0x300).cast();
        out.sec_ctrl_state = out.priv_cluster.cpu.add(sec_ctrl_off).cast();
        out.pri_devctl_ring = out.bundle.cpu.add(pri_mc_off + 0x4c0).cast();
        out.sec_devctl_ring = out.bundle.cpu.add(sec_mc_off + 0x4c0).cast();
        out.event_state = out.priv_cluster.cpu.add(pri_status_a_off + 0x40).cast();
        out.event_ring = out.priv_cluster.cpu.add(pri_status_a_off + 0x2c0).cast();
        out.sec_event_state = out.priv_cluster.cpu.add(sec_status_a_off + 0x40).cast();
        out.sec_event_ring = out.priv_cluster.cpu.add(sec_status_a_off + 0x2c0).cast();
    }

    // SAFETY: each `InitData` buffer is its own allocation and this is its only live slice.
    let root_buf = unsafe { out.root.as_mut_slice() };
    fill_fw_root(
        root_buf,
        spec,
        out.profile,
        out.region_a.gpu_va,
        bva + pri_mc_off as u64,
        out.policy.gpu_va,
        psa,
        pva + 0x340,
        0,
        0,
        0,
    );
    if spec.has_flag(CHIP_F_DUAL_ASC) && root_buf.len() >= 0x8000 + core::mem::size_of::<FwRoot>() {
        fill_fw_root(
            &mut root_buf[0x8000..],
            spec,
            out.profile,
            out.region_a.gpu_va,
            bva + sec_mc_off as u64,
            out.policy.gpu_va,
            ssa,
            0,
            pva + pwr_state_off as u64,
            pva + sec_cfg_off as u64,
            1,
        );
    }
}

#[inline]
const fn c27_main_off(off: usize) -> usize {
    if off < 0x640 {
        off
    } else if off < 0xe90 {
        off + 0x118
    } else if off < 0xebc {
        off + 0x120
    } else if off < 0x25b4 {
        off + 0x11c
    } else if off < 0x263c {
        off + 0x120
    } else {
        off + 0x124
    }
}

#[inline]
const fn c27_glob_off(off: usize, is_g15: bool, tail_shift: usize) -> usize {
    if off < 0x38 {
        off
    } else if is_g15 && off >= 0xe28 {
        off + 5 + tail_shift
    } else {
        off + 4
    }
}

#[inline]
const fn c27_pwr_off_for(off: usize, cl: &ClassicLayout) -> usize {
    if off < 0x9c {
        off
    } else if off < 0x2270 {
        off + 0x10
    } else if off < 0x2310 {
        off + 0x10 + cl.power_sensor_mask_shift
    } else if off < 0x2868 {
        off + 0x10
    } else if off < 0x28b0 {
        off + 0x10 + cl.power_ctrl_shift
    } else if off < 0x2d08 {
        off + 0x28 + cl.power_ctrl_shift
    } else if off < 0x3b50 {
        off + 0x20
    } else if off < 0x62c4 {
        off + 0x48 + cl.power_temp_shift
    } else if off < 0x63cc {
        off + 0x28
    } else {
        off + 0x6a8
    }
}

/// Integer-only IEEE-754 single-precision encoding of `num / den` (round-to-nearest-even).
pub(crate) const fn f32_bits(num: u32, den: u32) -> u32 {
    if num == 0 {
        return 0;
    }
    let (mut n, mut d) = (num as u64, den as u64);
    let mut exponent: i32 = 0;
    while n >= 2 * d {
        d *= 2;
        exponent += 1;
    }
    while n < d {
        n *= 2;
        exponent -= 1;
    }
    let scaled = n << 23;
    let (mut mantissa, rest) = (scaled / d, scaled % d);
    if 2 * rest > d || (2 * rest == d && mantissa & 1 == 1) {
        mantissa += 1;
    }
    if mantissa == 1 << 24 {
        mantissa >>= 1;
        exponent += 1;
    }
    (((exponent + 127) as u32) << 23) | (mantissa as u32 & 0x7f_ffff)
}

const _: () = assert!(
    f32_bits(28, 29) == 0x3f77_2c23
        && f32_bits(1, 29) == 0x3d0d_3dcb
        && f32_bits(8333, 1) == 0x4602_3400
);

/// Validates that `opp` and `spec.mmio` supply every machine-specific ADT table a Classic
/// layout requires before booting firmware (multi-cluster voltage tables, CS/AFR auxiliary
/// tables, power-sampling parameters, and memory-controller count matching any banked MMIO window).
pub(crate) fn validate_classic_fabric(spec: &ChipSpec, opp: &OppTable, num_cores_total: u32) -> bool {
    let cl = spec.classic_layout();
    if cl.voltage_lanes > 1
        && (opp.tables != cl.voltage_lanes as usize || !(2..=11).contains(&opp.count))
    {
        return false;
    }
    if cl.aux_tables.is_some()
        && (!(2..=16).contains(&opp.cs_count)
            || !(2..=16).contains(&opp.afr_count)
            || opp.cs_dies != cl.aux_dies as usize
            || opp.afr_dies != cl.aux_dies as usize)
    {
        return false;
    }
    if cl.power_up_topology.is_some() {
        if num_cores_total == 0 || !(1..=64).contains(&opp.memory_controllers) {
            return false;
        }
        let mut saw_mcc = false;
        for w in spec.mmio.windows {
            if w.slot == 3 {
                saw_mcc = true;
                if w.count() != opp.memory_controllers as usize {
                    return false;
                }
            }
        }
        if !saw_mcc {
            return false;
        }
    }
    if cl.require_power_sampling && opp.classic_power_sampling().is_none() {
        return false;
    }
    true
}

fn encode_classic_aux_table(
    main: &mut [u8],
    at: usize,
    dies: usize,
    count: usize,
    freq_mhz: &[u32; 16],
    volt_mv: &[[u32; 16]; 2],
    sram_floor_mv: &[u32; 2],
) {
    if !(1..=2).contains(&dies) || !(2..=16).contains(&count) {
        return;
    }
    let top = (count - 1) as u32;
    put_u32(main, at, top);
    put_u32(main, at + 4, top);
    for i in 0..count {
        put_u32(main, at + 0x08 + i * 4, freq_mhz[i]);
        let row = i * 8;
        for lane in 0..dies {
            put_u32(main, at + 0x48 + row + lane * 4, volt_mv[lane][i]);
            put_u32(
                main,
                at + 0xc8 + row + lane * 4,
                volt_mv[lane][i].max(sram_floor_mv[lane]),
            );
        }
    }
}

pub(crate) fn populate_classic_bundle(
    spec: &ChipSpec, sgx_phys: u64, uat: Option<&Uat>, opp: &OppTable, num_cores_total: u32,
    out: &mut InitData,
) {
    #[rustfmt::skip]
    const GLOB_FIXED: &[(usize, u32)] = &[
        (0x0024, 3000), (0x0078, 1), (0x0998, 40), (0x099c, 10), (0x09a0, 250), (0x09b8, 2),
        (0x09bc, 40), (0x09c0, 5), (0x09c8, 750), (0x09cc, 800), (0x0e28, 3),
    ];
    const PWR_CEILING_OFFS: &[usize] = &[
        0x09f0, 0x09f4, 0x0a38, 0x0aa8, 0x0aac, 0x0af0, 0x0b78, 0x0b7c, 0x0b80, 0x0bc0, 0x22b0,
        0x22b4, 0x22f8, 0x2210, 0x2870, 0x2a3c, 0x2b84, 0x2b88, 0x2b8c, 0x2bcc, 0x2c40, 0x2c44,
        0x2c88, 0x279e,
    ];

    let cl = spec.classic_layout();
    let is_g15_abi = spec.is_classic_g15();
    let is_mc_hb = spec.is_multicluster_host_block();
    let is_ring_hdr = spec.has_classic_ring_header_tx();
    let is_g15 = spec.gpu_gen == 15;
    let bva = out.bundle.gpu_va;
    let pva = out.priv_cluster.gpu_va;
    let comp_off: u64 = if is_ring_hdr { 0x08 } else { 0x10 };
    let ring_hdr: u64 = if is_ring_hdr { 0x08 } else { 0x00 };
    let ceiling = (opp.count.saturating_sub(1)).clamp(1, 10);

    let sgx_base_pa = if sgx_phys != 0 { sgx_phys } else { spec.default_sgx_phys };
    let scratch_va = FW_SCRATCH_VA_42BIT;
    let scratch_ptr = if is_mc_hb { scratch_va + 0x12068 } else { scratch_va };

    if let Some(u) = uat {
        if !out.lower_uma.cpu.is_null() && !out.lower_param.cpu.is_null() {
            let _ = u.map_lower_fw_pages(
                CLASSIC_LOWER_UMA_VA,
                out.lower_uma.pages(),
                PTE_GPU_FW_SHARED_RW,
            );
            let _ = u.map_lower_fw_pages(
                CLASSIC_LOWER_PARAM_VA,
                out.lower_param.pages(),
                PTE_GPU_FW_SHARED_RW,
            );
        }
        if is_mc_hb {
            let _ = u.map_kernel_fw_range(
                scratch_va - spec.ttb1_base,
                sgx_base_pa + 0xd6_0000,
                0x14000,
                PTE_FW_SHARED_RW,
            );
            let _ = u.map_kernel_fw_range(
                (scratch_va + 0x18000) - spec.ttb1_base,
                sgx_base_pa + 0xd7_4000,
                0x0c000,
                PTE_FW_SHARED_RW,
            );
        } else {
            let _ = u.map_kernel_fw_range(
                scratch_va - spec.ttb1_base,
                sgx_base_pa + 0xd6_0000,
                0x08000,
                PTE_FW_SHARED_RW,
            );
        }
    }

    // SAFETY: each `InitData` buffer is distinct and these are their only live slices.
    let (bundle, priv_buf, glob, pwr) = unsafe {
        (
            out.bundle.as_mut_slice(),
            out.priv_cluster.as_mut_slice(),
            out.policy.as_mut_slice(),
            out.hwdata_b.as_mut_slice(),
        )
    };

    let rt = 0x3000usize;
    put_u64(bundle, rt, bva);
    if is_mc_hb {
        put_u64(bundle, rt + 0x008, bva + 0x2800);
    }
    wr!(bundle; q rt + 0x010 => bva + 0x2800, q rt + 0x018 => scratch_ptr);

    for i in 0..12usize {
        let st_va = pva + 0x400 + (i as u64) * 0x40;
        let rg_va = pva + 0x31000 + (i as u64) * 0x2000;
        let o = rt + 0x20 + i * 0x20;
        wr!(bundle;
            q o => st_va, q o + 8 => st_va + comp_off,
            q o + 16 => if ring_hdr != 0 { rg_va } else { st_va + 0x20 },
            q o + 24 => rg_va + ring_hdr,
        );
    }
    wr!(bundle;
        q rt + 0x1a0 => pva, q rt + 0x1a8 => pva + comp_off, q rt + 0x1b0 => pva + 0x20,
        q rt + 0x1b8 => pva + 0x1000,
    );

    wr!(bundle;
        q rt + 0x1c0 => pva + 0x00040, q rt + 0x1c8 => pva + 0x05000,
        q rt + 0x1d0 => pva + 0x00180, q rt + 0x1d8 => pva + 0x4c000,
        q rt + 0x1e0 => pva + 0x000c0, q rt + 0x1e8 => pva + 0x0a000,
        q rt + 0x1f0 => pva + 0x00100, q rt + 0x1f8 => pva + 0xf4000,
        q rt + 0x200 => pva + 0x78000,
    );

    wr!(bundle;
        d rt + 0x250 => 1, q rt + 0x254 => pva + 0x2c000, q rt + 0x25c => pva + 0x2d000,
        q rt + 0x264 => pva + 0x2f000, q rt + 0x26c => pva + 0x30000,
        q rt + 0x2c8 => pva + 0x28000, q rt + 0x2d0 => CLASSIC_LOWER_PARAM_VA,
        q rt + 0x2d8 => out.lower_param.gpu_va, q rt + 0x2e0 => CLASSIC_LOWER_UMA_VA,
        q rt + 0x2e8 => out.lower_uma.gpu_va, d rt + 0x2f8 => 4,
        q rt + 0x479 => out.hwdata_b.gpu_va,
    );

    wr!(priv_buf; d 0x2d000 + 0xc18 => u32::MAX, d 0x2d000 + 0xc30 => u32::MAX);

    wr!(priv_buf;
        q 0x18000 + 0x5168 => out.fwctl.gpu_va, q 0x18000 + 0x5170 => out.fwctl.gpu_va + 0x40,
        d 0x18000 + 0x51b4 => 1,
    );

    wr!(bundle;
        q 0x28 => CLASSIC_HOST_END, q 0xfa8 => CLASSIC_LOG_BUF_SIZE as u64,
        d c27_main_off(0x0ea0) => 1, d c27_main_off(0x0ea4) => 1, d c27_main_off(0x0eb8) => 1,
        d c27_main_off(0x0ed0) => 24000, d c27_main_off(0x0ed4) => 1, d c27_main_off(0x0ed8) => 8,
        d c27_main_off(0x0ee0) => 1,
        q c27_main_off(0x0f24) => if is_mc_hb { 4 } else { 0x0000_0006_0700_2004 },
        d c27_main_off(0x0fc0) => cl.main_core_slots.unwrap_or(opp.count as u32),
        d c27_main_off(0x0fc4) => ceiling as u32,
    );

    for i in 0..=ceiling {
        put_u32(bundle, c27_main_off(0x0fc8 + i * 4), opp.freq_mhz[i]);
        let aux_f = if opp.main_aux_freq_mhz[i] != 0 {
            opp.main_aux_freq_mhz[i]
        } else {
            opp.freq_mhz[i]
        };
        put_u32(bundle, c27_main_off(0x1808 + i * 4), aux_f);
        for lane in 0..16 {
            let (v, s) = opp.classic_lane(lane, i);
            put_u32(bundle, c27_main_off(0x1008 + (i * 16 + lane) * 4), v);
            put_u32(bundle, c27_main_off(0x1408 + (i * 16 + lane) * 4), s);
        }
    }
    if let Some([cs_off, afr_off]) = cl.aux_tables {
        encode_classic_aux_table(
            bundle,
            c27_main_off(cs_off),
            opp.cs_dies,
            opp.cs_count,
            &opp.cs_freq_mhz,
            &opp.cs_volt_mv,
            &opp.cs_sram_floor_mv,
        );
        encode_classic_aux_table(
            bundle,
            c27_main_off(afr_off),
            opp.afr_dies,
            opp.afr_count,
            &opp.afr_freq_mhz,
            &opp.afr_volt_mv,
            &opp.afr_sram_floor_mv,
        );
    }
    if let Some(topo_off) = cl.power_up_topology {
        if (1..=64).contains(&opp.memory_controllers) {
            let at = c27_main_off(topo_off);
            put_u32(bundle, at, num_cores_total);
            put_u64(bundle, at + 4, u64::MAX >> (64 - opp.memory_controllers));
        }
    }
    wr!(bundle;
        d c27_main_off(0x2544) => if is_mc_hb { 5 } else { 4 }, d c27_main_off(0x2548) => 6,
        d c27_main_off(0x254c) => 3, d c27_main_off(0x2550) => 7, d c27_main_off(0x2554) => 7,
        d c27_main_off(0x2568) => if is_mc_hb { 0 } else { 8 },
        d c27_main_off(0x2570) => if is_mc_hb { num_cores_total } else { 1 },
        d c27_main_off(0x259c) => 1,
    );
    if is_mc_hb {
        wr!(bundle; d 0x275c => 1, d 0x2786 => 1, d 0x278a => 1);
    } else {
        put_u32(bundle, 0x277e, 1);
    }

    for &(off, val) in GLOB_FIXED {
        put_u32(glob, c27_glob_off(off, is_g15, cl.globals_tail_shift), val);
    }
    if spec.has_flag(CHIP_F_IDLE_POWER_OFF) {
        put_u32(glob, c27_glob_off(0x09b8, is_g15, cl.globals_tail_shift), 40);
        put_u32(glob, c27_glob_off(0x09bc, is_g15, cl.globals_tail_shift), 2);
    }
    wr!(glob; d 0x8c => 100, d 0x90 => 100, d 0x9c => 100);
    if is_mc_hb {
        put_u32(glob, 0xe31 + cl.globals_tail_shift, 1);
    }

    /* 5. POWER_PERFORMANCE */
    let (sample_clks, sample_us, filter_samples) =
        opp.classic_power_sampling().unwrap_or((200_000, 8333, 29));
    put_u64(pwr, c27_pwr_off_for(0x3b50, cl), pva + 0x140);
    put_u32(pwr, c27_pwr_off_for(0x04, cl), sample_clks);
    put_u32(pwr, c27_pwr_off_for(0x08, cl), sample_clks);
    put_u32(pwr, c27_pwr_off_for(0x10, cl), 4);
    put_u32(pwr, c27_pwr_off_for(0x14, cl), 0x3f80_0000);
    put_u32(pwr, c27_pwr_off_for(0x2c, cl), ceiling as u32);
    put_u32(pwr, c27_pwr_off_for(0x30, cl), ceiling as u32);
    let ceil_offs = if cl.power_skip_tail_ceiling {
        &PWR_CEILING_OFFS[..PWR_CEILING_OFFS.len() - 1]
    } else {
        PWR_CEILING_OFFS
    };
    for &off in ceil_offs {
        put_u32(pwr, c27_pwr_off_for(off, cl), 100 * (ceiling as u32));
    }
    put_u32(pwr, 0x09c, 1);
    put_u32(pwr, 0x0a0, 1);
    put_u32(pwr, 0x0a4, 1);
    put_u32(pwr, 0x0a8, 1);
    let ps = cl.power_ctrl_shift;
    put_u32(pwr, 0x2b48 + ps, sample_us);
    put_u32(pwr, 0x2c10 + ps, sample_us);
    put_u32(pwr, 0x2bbc + ps, f32_bits(sample_us, 1));
    put_u32(pwr, 0x29e4 + ps, filter_samples * 4);
    put_u32(
        pwr,
        0x29f0 + ps,
        f32_bits(filter_samples - 1, filter_samples),
    );
    put_u32(pwr, 0x29f8 + ps, f32_bits(1, filter_samples));
    put_u32(pwr, 0x0a80, 4);
    put_u32(pwr, 0x0a8c, 0);
    put_u32(pwr, 0x0a94, 0x3f80_0000);
    put_u32(pwr, 0x0a9c, 0x3c03_126f);
    put_u32(pwr, 0x0aa8, 0x4780_0000);
    put_u32(pwr, 0x0aac, 0x3f80_0000);
    put_u32(pwr, 0x0ad8, 8);
    put_u32(pwr, 0x0ae0, 192_000);
    if is_g15_abi && !is_ring_hdr {
        /* G15G 26B123 adds two power-policy words plus the shared3 state bound (opp.count)
         * required before firmware accepts device-control records (g16/fw/initdata.rs). */
        wr!(pwr;
            d 0x2f34 => 1,
            d 0x6ac8 => 1,
            d 0x62b4 => opp.count as u32,
        );
    }

    wr!(priv_buf; d 0x1000 => abi::DEVCTL_CLASSIC_NOP, d 0x0020 => 1);
    out.pri_devctl_prod = 1;

    // SAFETY: offsets are inside `priv_cluster`.
    unsafe {
        out.pri_ctrl_state = out.priv_cluster.cpu.cast();
        out.pri_devctl_ring = out.priv_cluster.cpu.add(0x1000).cast();
        out.event_state = out.priv_cluster.cpu.add(0x0040).cast();
        out.event_ring = out.priv_cluster.cpu.add(0x5000).cast();
        out.ready_ctrl_word = out.priv_cluster.cpu.add(0x0080 + 0x14).cast();
    }

    fill_fw_root(
        // SAFETY: each `InitData` buffer is its own allocation and this is its only live slice.
        unsafe { out.root.as_mut_slice() },
        spec,
        out.profile,
        out.region_a.gpu_va,
        bva + 0x3000,
        out.policy.gpu_va,
        pva + 0x080,
        pva + 0x18000,
        bva + 0x3800,
        bva + 0x4000,
        0,
    );
}
