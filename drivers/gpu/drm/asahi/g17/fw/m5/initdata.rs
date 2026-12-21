// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! M5 firmware initialization encodings and allocation layout.
//! Opaque initialized words have no inferred meaning. Runtime ownership is
//! provided by the common G17 KernelObject and GPUVM paths.

#![allow(dead_code)]

use core::ops::Range;
use core::result::Result;

use crate::g17::fw::variant::M5Layouts;
use crate::g17::fw::kick::{KickTimestamp, KICK_SLOTS};

pub(crate) const ROOT_SIZE_PRIMARY: usize = 0x0b8;

pub(crate) const ROOT_SIZE_SECONDARY: usize = 0x0c8;

pub(crate) const MAIN_CONFIG_SIZE: usize = 0x600;

pub(crate) const G17P_QOS_RESOURCE_SIZE: usize = 0xe40;

pub(crate) const REGION_C_SIZE: usize = 0x1000;

pub(crate) const STATUS_BLOCK_SIZE: usize = 0x80;

pub(crate) const HW_DATA_BUNDLE_MIN_ALLOC: usize = 0x10000;

pub(crate) const INITDATA_VERSION_WORD: u64 = 0x0c8a_a322_0396_04c0;

#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub(crate) enum RootProfile {
    J700G17P,

    J813G17G25G76,

    J873G18G26A428,

    J714G17S26A428,

    /// The M5 graph of the macOS 27.2 firmware (26B123): the 26A428 graph with a larger power
    /// policy and status config ([`ABI_ALLOCATION_SIZES_26B123_M5`]).
    J714G17S26B123,

    /// The M5 graph of the macOS 27.3 beta 1 firmware (26C5035r): the 26B123 graph with one more
    /// HW data word ([`M5_26C5035_HW_DATA_BANDS`]). It takes the same interface version word as
    /// 26B123's, so only the firmware's identity tells them apart.
    J714G17S26C5035,

    /// The common interface of macOS 27.2 (26B123, RTKit 3514.41.1): the
    /// [`Self::J873G18G26A428`] graph with a longer policy and status config
    /// ([`COMMON26B123_LAYOUTS`]). The J813's G17G build runs it as the J873's G18G one does.
    J873G18G26B123,

    /// The A18 Pro's (G17P) build of the macOS 27.2 common interface (26B123): the
    /// [`Self::J873G18G26B123`] graph under the G17P interface version word
    /// ([`G17P26B123_INITDATA_VERSION_WORD`]), with the J700's primary sentinels and secondary
    /// kind.
    J700G17P26B123,
}

/// The interface version word of the G17P 26B123 build. A per-generation constant: the G16X
/// builds carry the same word, the G17G/G18G ones the common 26B123 word.
pub(crate) const G17P26B123_INITDATA_VERSION_WORD: u64 = 0x0c8b_6339_8398_04c0;

impl RootProfile {
    /// The M5 graph profile of a firmware build's InitData layouts.
    pub(crate) const fn for_m5_layouts(layouts: super::super::variant::M5Layouts) -> Self {
        use super::super::variant::M5Layouts;
        match layouts {
            M5Layouts::V26A428 => Self::J714G17S26A428,
            M5Layouts::V26B123 => Self::J714G17S26B123,
            M5Layouts::V26C5035 => Self::J714G17S26C5035,
        }
    }

    /// The layout of an M5 graph profile, `None` for the others.
    pub(crate) const fn m5_layout(self) -> Option<&'static M5Layout> {
        match self {
            Self::J714G17S26A428 => Some(&M5_LAYOUT_26A428),
            Self::J714G17S26B123 => Some(&M5_LAYOUT_26B123),
            Self::J714G17S26C5035 => Some(&M5_LAYOUT_26C5035),
            Self::J700G17P
            | Self::J813G17G25G76
            | Self::J873G18G26A428
            | Self::J873G18G26B123 | Self::J700G17P26B123 => None,
        }
    }

    pub(crate) const fn version_word(self) -> u64 {
        match self {
            Self::J700G17P => INITDATA_VERSION_WORD,
            Self::J813G17G25G76 => 0x0c8a_a322_039e_04c0,
            Self::J873G18G26A428 => COMMON26_INITDATA_VERSION_WORD,
            Self::J873G18G26B123 => COMMON26B123_INITDATA_VERSION_WORD,
            Self::J700G17P26B123 => G17P26B123_INITDATA_VERSION_WORD,
            Self::J714G17S26A428 => M5_INITDATA_VERSION_WORD,
            Self::J714G17S26B123 | Self::J714G17S26C5035 => M5_26B123_INITDATA_VERSION_WORD,
        }
    }

    /// Either common-interface build, 26A428 or 26B123.
    pub(crate) const fn is_common26(self) -> bool {
        matches!(self, Self::J873G18G26A428 | Self::J873G18G26B123 | Self::J700G17P26B123)
    }

    /// The shared, private and per-object layouts of a common-interface build.
    pub(crate) const fn common26_layouts(self) -> Option<&'static Common26Layouts> {
        match self {
            Self::J873G18G26A428 => Some(&COMMON26_LAYOUTS),
            Self::J873G18G26B123 | Self::J700G17P26B123 => Some(&COMMON26B123_LAYOUTS),
            Self::J700G17P
            | Self::J813G17G25G76
            | Self::J714G17S26A428
            | Self::J714G17S26B123
            | Self::J714G17S26C5035 => None,
        }
    }

    pub(crate) const fn root_size(self, role: InstanceRole) -> usize {
        match self {
            Self::J873G18G26A428 | Self::J873G18G26B123 | Self::J700G17P26B123 => COMMON26_ROOT_SIZE,
            Self::J714G17S26A428 | Self::J714G17S26B123 | Self::J714G17S26C5035 => M5_ROOT_SIZE,
            Self::J700G17P | Self::J813G17G25G76 => root_size(role),
        }
    }

    pub(crate) const fn control_opening_opcode(self, role: InstanceRole) -> u32 {
        match (self, role) {
            (Self::J873G18G26A428 | Self::J873G18G26B123 | Self::J700G17P26B123, InstanceRole::Primary) => {
                COMMON26_CONTROL_OPENING_OPCODE_PRIMARY
            }
            (Self::J873G18G26A428 | Self::J873G18G26B123 | Self::J700G17P26B123, InstanceRole::Secondary) => {
                COMMON26_CONTROL_OPENING_OPCODE_SECONDARY
            }
            (
                Self::J714G17S26A428 | Self::J714G17S26B123 | Self::J714G17S26C5035,
                InstanceRole::Primary,
            ) => M5_CONTROL_OPENING_OPCODE_PRIMARY,
            (
                Self::J714G17S26A428 | Self::J714G17S26B123 | Self::J714G17S26C5035,
                InstanceRole::Secondary,
            ) => M5_CONTROL_OPENING_OPCODE_SECONDARY,
            (_, InstanceRole::Primary) => CONTROL_OPENING_OPCODE_PRIMARY,
            (_, InstanceRole::Secondary) => CONTROL_OPENING_OPCODE_SECONDARY,
        }
    }

    pub(crate) const fn control_register_opcode(self) -> Option<u32> {
        match self {
            Self::J873G18G26A428
            | Self::J873G18G26B123 | Self::J700G17P26B123
            | Self::J714G17S26A428
            | Self::J714G17S26B123
            | Self::J714G17S26C5035 => None,
            Self::J700G17P | Self::J813G17G25G76 => Some(CONTROL_OPENING_PRIMARY_REGISTER_OPCODE),
        }
    }

    pub(crate) const fn bundle_view_offsets(self) -> [usize; 5] {
        if let Some(layout) = self.m5_layout() {
            return layout.bundle_view_offsets();
        }
        match self {
            Self::J873G18G26A428 => COMMON26_BUNDLE_VIEW_OFFSETS,
            Self::J873G18G26B123 | Self::J700G17P26B123 => COMMON26B123_BUNDLE_VIEW_OFFSETS,
            _ => BUNDLE_VIEW_OFFSETS,
        }
    }

    pub(crate) const fn bundle_view_extents(self) -> [usize; 5] {
        if let Some(layout) = self.m5_layout() {
            return layout.bundle_view_extents();
        }
        match self {
            // 26B123 grows only the policy and the status config; the five views keep their sizes.
            Self::J873G18G26A428 | Self::J873G18G26B123 | Self::J700G17P26B123 => COMMON26_BUNDLE_VIEW_EXTENTS,
            _ => BUNDLE_VIEW_EXTENTS,
        }
    }

    /// The GPU-visible aliases of the firmware's own tables the main config names.
    pub(crate) const fn region_view_low_addrs(self) -> [u64; 2] {
        match self {
            Self::J873G18G26A428 | Self::J873G18G26B123 | Self::J700G17P26B123 => COMMON26_REGION_VIEW_LOW_ADDRS,
            Self::J714G17S26A428
            | Self::J714G17S26B123
            | Self::J714G17S26C5035
            | Self::J700G17P
            | Self::J813G17G25G76 => {
                REGION_VIEW_LOW_ADDRS
            }
        }
    }

    pub(crate) const fn repeated_region_bundle_offset(self) -> usize {
        if let Some(layout) = self.m5_layout() {
            return layout.shared.block_88;
        }
        match self {
            Self::J873G18G26A428 => COMMON26_SHARED_LAYOUT.block_88,
            Self::J873G18G26B123 | Self::J700G17P26B123 => COMMON26B123_SHARED_LAYOUT.block_88,
            _ => MAIN_REPEATED_REGION_BUNDLE_OFFSET,
        }
    }

    pub(crate) const fn work_ring_bundle_offsets(self) -> [usize; WORK_CHANNEL_COUNT] {
        if let Some(layout) = self.m5_layout() {
            return work_ring_offsets(&layout.shared);
        }
        match self {
            Self::J873G18G26A428 => COMMON26_WORK_RING_BUNDLE_OFFSETS,
            Self::J873G18G26B123 | Self::J700G17P26B123 => COMMON26B123_WORK_RING_BUNDLE_OFFSETS,
            _ => WORK_RING_BUNDLE_OFFSETS,
        }
    }

    /// Status-config layout of the M5 graph built for this profile.
    pub(crate) const fn m5_status_config(self) -> &'static M5StatusConfigMap {
        match self {
            Self::J714G17S26B123 | Self::J714G17S26C5035 => &M5_26B123_STATUS_CONFIG,
            Self::J714G17S26A428
            | Self::J700G17P
            | Self::J813G17G25G76
            | Self::J873G18G26A428
            | Self::J873G18G26B123 | Self::J700G17P26B123 => &M5_26A428_STATUS_CONFIG,
        }
    }
}

const INITDATA_ADDR_MASK: u64 = 0x0000_0fff_ffff_ffff;

const INITDATA_ADDR_PREFIX: u64 = 0xffff_f000_0000_0000;

const ROOT_VERSION: usize = 0x00;

const ROOT_REGION_A: usize = 0x08;

const ROOT_MAIN_CONFIG: usize = 0x18;

const ROOT_REGION_C: usize = 0x20;

const ROOT_INSTANCE_KIND: usize = 0x28;

const ROOT_FIXED_WORD: usize = 0x2c;

const ROOT_PAGE_SIZE: usize = 0x30;

const ROOT_PAGE_BITS: usize = 0x32;

const ROOT_LEVEL_COUNT: usize = 0x33;

const ROOT_LEVELS: usize = 0x34;

const ROOT_STATUS_A: usize = 0xa8;

const ROOT_STATUS_B: usize = 0xb0;

const ROOT_SECONDARY_EXTRA_0: usize = 0xb8;

const ROOT_SECONDARY_EXTRA_1: usize = 0xc0;

pub(crate) const UAT_PAGE_SIZE: u16 = 0x4000;

pub(crate) const UAT_PAGE_BITS: u8 = 14;

pub(crate) const UAT_LEVEL_COUNT: usize = 3;

pub(crate) const UAT_LEVELS: [(u8, u16); UAT_LEVEL_COUNT] = [(36, 64), (25, 2048), (14, 2048)];

pub(crate) const UAT_LEVEL_DESC_SIZE: usize = 0x20;

pub(crate) const UAT_LEVEL_PHYS_MASK: u64 = 0x0000_03ff_ffff_c000;

const MAIN_HW_DATA: usize = 0x00;

const MAIN_REPEATED_0: usize = 0x08;

const MAIN_REPEATED_1: usize = 0x10;

pub(crate) const MAIN_REPEATED_REGION_BUNDLE_OFFSET: usize = 0xc500;

const MAIN_CHANNEL_TABLE: usize = 0x20;

const MAIN_BUNDLE_VIEWS: usize = 0x254;

const MAIN_REGION_VIEWS: usize = 0x2d0;

const MAIN_SECONDARY_KIND: usize = 0x300;

const MAIN_SECONDARY_KIND_VALUE: u32 = 4;

const MAIN_PRIMARY_MASK: usize = 0x3e0;

const MAIN_PRIMARY_MASK_VALUE: u32 = 0xff;

const MAIN_PRIMARY_SENTINEL_A: usize = 0x32c;

const MAIN_PRIMARY_SENTINEL_B: usize = 0x344;

const MAIN_SECONDARY_EXTRA_PTR: usize = 0x471;

pub(crate) const SECONDARY_EXTRA_VIEW_INDEX: usize = 2;

pub(crate) const SECONDARY_EXTRA_VIEW_OFFSET: usize = 0xe40;

const MAIN_CONTROL_RING: usize = 0x4c0;

pub(crate) const CONTROL_OPENING_OPCODE_PRIMARY: u32 = 0x16;

pub(crate) const CONTROL_OPENING_OPCODE_SECONDARY: u32 = 0x2a;

pub(crate) const CONTROL_RECORD_SIZE: usize = 0x40;

pub(crate) const CONTROL_OPENING_PRIMARY_PRODUCER: u32 = 1;

pub(crate) const CONTROL_OPENING_SECONDARY_PRODUCER: u32 = 1;

pub(crate) const CONTROL_OPENING_PRIMARY_REGISTER_OPCODE: u32 = 0x20;

pub(crate) const BUNDLE_VIEW_OFFSETS: [usize; 5] = [0x2740, 0x3380, 0x4400, 0xbc80, 0xbd00];

pub(crate) const BUNDLE_VIEW_EXTENTS: [usize; 5] = [0x18c0, 0x0c80, 0x3c00, 0x3380, 0x3300];

pub(crate) const REGION_VIEW_LOW_ADDRS: [u64; 2] = [0x70_0183_8000, 0x70_0184_0000];
/// The GPU-visible aliases of the firmware's own tables on the J813: macOS 27.0 publishes them
/// 8 GiB above where the 25G76 trace had them (the J813's own completion table, read under aura).
pub(crate) const COMMON26_REGION_VIEW_LOW_ADDRS: [u64; 2] = [0x72_0183_8000, 0x72_0184_0000];

pub(crate) const CHANNEL_TABLE_ENTRIES: usize = 17;

pub(crate) const CHANNEL_ENTRY_SIZE: usize = 0x20;

pub(crate) const CHANNEL_ENTRY_STATE_COUNT: usize = 3;

pub(crate) const CHANNEL_STATE_SPACING: usize = 0x10;

pub(crate) const CHANNEL_STATE_PRODUCER: usize = 2;

pub(crate) const WORK_CHANNEL_COUNT: usize = 12;

pub(crate) const CONTROL_CHANNEL_INDEX: usize = 12;

pub(crate) const REPORT_CHANNEL_INDICES: [usize; 2] = [13, 14];

pub(crate) const PARTIAL_CHANNEL_INDEX: usize = 15;

pub(crate) const WORK_STATE_GRID_OFFSETS: [usize; 13] = [
    0x0c0, 0x1c0, 0x2c0,
    0x080, 0x180, 0x280,
    0x040, 0x140, 0x240,
    0x000, 0x100, 0x200,
    0x300,
];

pub(crate) const REPORT_STATE_STATUS_A_OFFSETS: [[usize; 3]; 2] =
    [[0x00040, 0x002c0, 0x00080], [0x00240, 0xa6ac0, 0x00280]];

pub(crate) const REPORT_RING_STATUS_A_OFFSETS: [usize; 2] = [0x04ac0, 0xafac0];

pub(crate) const PARTIAL_STATE_STATUS_A_OFFSET: usize = 0x2d2c0;

pub(crate) const WORK_RING_BUNDLE_OFFSETS: [usize; 12] = [
    0x10dc0, 0x16dc0, 0x1cdc0, 0x0f5c0, 0x155c0, 0x1b5c0, 0x0ddc0, 0x13dc0, 0x19dc0, 0x0c5c0,
    0x125c0, 0x185c0,
];

pub(crate) const HW_REGISTER_MAP_OFFSET: usize = 0x640;

pub(crate) const HW_REGISTER_MAP_ENTRY_SIZE: usize = 0x28;

pub(crate) const HW_REGISTER_APERTURE: Range<u64> = 0xffff_fc21_8000_0000..0xffff_fc21_9000_0000;

pub(crate) const G17P_KSM_COMPLETION_DESCRIPTOR_STRIDE: usize = 0x20;

#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub(crate) struct G17PKsmCompletionAliases {
    pub(crate) low: u64,
    pub(crate) high: u64,
}

pub(crate) const M5_25G76_COMPLETION_QUEUE_COUNT: usize = 4;

pub(crate) const M5_25G76_COMPLETION_BACKING_SIZE: usize = 0x800 * 0x40;

pub(crate) fn encode_m5_25g76_completion_table(
    aliases: [G17PKsmCompletionAliases; M5_25G76_COMPLETION_QUEUE_COUNT],
    out: &mut [u8],
) -> Result<(), InitdataError> {
    if out.len() != M5_25G76_COMPLETION_QUEUE_COUNT * 0x20 {
        return Err(InitdataError::BufferSize);
    }
    let extent = M5_25G76_COMPLETION_BACKING_SIZE as u64;

    for (i, alias) in aliases.iter().enumerate() {
        for address in [alias.low, alias.high] {
            required_address(address)?;
            let end = address.checked_add(extent).ok_or(InitdataError::AddressOutOfRange)?;
            required_address(end - 1)?;
        }
        for prior in &aliases[..i] {
            if (alias.low < prior.low + extent && prior.low < alias.low + extent)
                || (alias.high < prior.high + extent && prior.high < alias.high + extent)
            {
                return Err(InitdataError::PairAliasedObject);
            }
        }
    }
    out.fill(0);
    for (ordinal, alias) in aliases.iter().enumerate() {
        let offset = ordinal * 0x20;
        put_u64(out, offset, alias.low);
        put_u64(out, offset + 8, alias.high);
        put_u32(out, offset + 0x10, 0x800);
        put_u32(out, offset + 0x14, 0x40);
        put_u32(out, offset + 0x18, ordinal as u32);
    }
    Ok(())
}

pub(crate) const STATUS_BLOCK_ONE_OFFSET: usize = 0x04;

#[derive(Debug, Copy, Clone, PartialEq, Eq)]
#[repr(u32)]
pub(crate) enum InstanceRole {

    Primary = 0,

    Secondary = 1,
}

pub(crate) const fn root_size(role: InstanceRole) -> usize {
    match role {
        InstanceRole::Primary => ROOT_SIZE_PRIMARY,
        InstanceRole::Secondary => ROOT_SIZE_SECONDARY,
    }
}

#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub(crate) struct SharedAddresses {

    pub(crate) region_a: u64,

    pub(crate) region_c: u64,

    pub(crate) hw_data_bundle: u64,

    pub(crate) hw_data_bundle_alloc: usize,
}

#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub(crate) struct InstanceAddresses {

    pub(crate) root: u64,
    pub(crate) main_config: u64,
    pub(crate) status_a: u64,

    pub(crate) status_b: u64,

    pub(crate) secondary_extras: [u64; 2],
}

#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub(crate) struct ChannelEntry {
    pub(crate) states: [u64; 3],
    pub(crate) ring: u64,
}

impl ChannelEntry {
    pub(crate) const EMPTY: ChannelEntry = ChannelEntry {
        states: [0; 3],
        ring: 0,
    };
}

#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub(crate) struct PrimaryRegionViews {
    pub(crate) sentinel_high: u64,
    pub(crate) alias_high: [u64; 2],
}

#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub(crate) struct RegisterWindow {
    pub(crate) slot: usize,
    pub(crate) phys: u64,
    pub(crate) device_va: u64,

    pub(crate) size: u32,

    pub(crate) unk_18: u64,
    pub(crate) flag: u32,
}

pub(crate) const M5_25G76_HW_DATA_SIZE: usize = 0x2708;

pub(crate) const M5_25G76_AON_PTD_SIZE: usize = 0xe4;

pub(crate) fn encode_m5_25g76_aon_ptd(out: &mut [u8]) -> Result<(), InitdataError> {
    if out.len() != M5_25G76_AON_PTD_SIZE {
        return Err(InitdataError::BufferSize);
    }
    out.fill(0);
    put_u32(out, 0, 0x6730_5452);
    put_u32(out, 4, 0x001d_0001);
    put_u32(out, 8, 0x0000_1401);
    Ok(())
}

const M5_25G76_STATUS_CONFIG_WORDS: &[(usize, u32)] = &[
    (0x010, 0x0000001f), (0x014, 0x3e0a3d71), (0x018, 0x401ae148),
    (0x01c, 0x00000028), (0x020, 0x00000001), (0x0c8, 0x00002af8),
    (0x0cc, 0x00001f40), (0x0d8, 0x41980000), (0x0dc, 0x3d0f5c28),
    (0x0f0, 0x000026ac), (0x0f4, 0x000000c8), (0x108, 0x42c80000),
    (0x10c, 0x43c80000), (0x110, 0x000000c8), (0x128, 0x00000001),
    (0x12c, 0x00005eb0), (0x130, 0x3e800000), (0x134, 0x3f99999a),
    (0x158, 0x0000000e), (0x1c0, 0x00000001), (0x1c4, 0x00000001),
    (0x1c8, 0x00000002), (0x1cc, 0x00000001), (0x1d0, 0x00000001),
    (0x1d4, 0x00000001), (0x1d8, 0x00000001), (0x588, 0x00000001),
    (0x58c, 0x0000000a), (0x590, 0x00000dac), (0x594, 0x000003e8),
    (0x598, 0x00000bb8), (0x59c, 0x000002bc), (0x5cc, 0x00000001),
    (0x5d0, 0x00000004), (0x5dc, 0x00001f40), (0x5e0, 0x000000c8),
    (0x5e4, 0x00000fa0), (0x5e8, 0x0000012c), (0x5ec, 0x000007d0),
    (0x5f0, 0x0000012c), (0x5f4, 0x000003e8), (0x5f8, 0x0000012c),
    (0x600, 0x00000001), (0x604, 0x41700000), (0x608, 0x40a00000),
    (0x60c, 0x00000020), (0x610, 0x000004b0), (0x620, 0x0000044c),
];

#[derive(Clone, Copy)]
pub(crate) struct M5PolicyBindings {
    pub state: u64,
    pub aon_ptd: u64,
    pub boot_timestamp: u64,
}

const M5_25G76_POLICY_WORDS: &[(usize, u32)] = &[
    (0x3d98, 0xffffffff), (0x3db0, 0xffffffff), (0x5244, 0x00030d40),
    (0x5248, 0x00030d40), (0x5250, 0x00000004), (0x5254, 0x3f800000),
    (0x526c, 0x00000001), (0x5270, 0x00000001), (0x5280, 0x00000064),
    (0x5284, 0x00000001), (0x5288, 0x000004b0), (0x5290, 0x00000064),
    (0x52a0, 0x00000004), (0x52a4, 0x3f800000), (0x52ac, 0x00000001),
    (0x52b0, 0x00000001), (0x52c0, 0x00000064), (0x52c4, 0x00000001),
    (0x52c8, 0x000004b0), (0x52d0, 0x00000064), (0x5300, 0x3f828f5c),
    (0x5304, 0x3f828f5c), (0x5308, 0x3f828f5c), (0x530c, 0x3f828f5c),
    (0x5310, 0x3f828f5c), (0x5314, 0x3f828f5c), (0x5318, 0x3f828f5c),
    (0x531c, 0x3f828f5c), (0x5320, 0x3f828f5c), (0x5324, 0x3f828f5c),
    (0x5328, 0x3f828f5c), (0x532c, 0x3f828f5c), (0x5330, 0x3f828f5c),
    (0x5bf8, 0x00000271), (0x5c04, 0x3f7f2e9f), (0x5c0c, 0x3b516154),
    (0x5c14, 0x3ca59586), (0x5c20, 0x46bd6000), (0x5c24, 0x40a90fe4),
    (0x5c2c, 0xbd4ac5b4), (0x5c30, 0x00000028), (0x5c34, 0x000004b0),
    (0x5c38, 0x000004b0), (0x5c44, 0x00005eb0), (0x5c78, 0x000004b0),
    (0x5cb0, 0x00000008), (0x5cbc, 0x3f000000), (0x5cc4, 0x3f000000),
    (0x5ccc, 0x3f99999a), (0x5cd8, 0x47800000), (0x5cdc, 0x3e800000),
    (0x5ce8, 0x00000028), (0x5cec, 0x000004b0), (0x5cfc, 0x00005eb0),
    (0x5d08, 0x00000010), (0x5d10, 0x0005dc00), (0x5d68, 0x0000004a),
    (0x5d70, 0x0000005a), (0x5d74, 0x00000032), (0x5d78, 0x00000006),
    (0x5d80, 0x00000006), (0x5d84, 0x00000001), (0x5d8c, 0x3f4ccccd),
    (0x5d90, 0x3f7eb852), (0x5d94, 0x3e4ccccd), (0x5d98, 0x3ba3d70a),
    (0x5d9c, 0x3f144b3c), (0x5da0, 0x3f144b3c), (0x5da8, 0x42be0000),
    (0x5dac, 0x4029eb85), (0x5db0, 0x4029eb85), (0x5db4, 0x4139435e),
    (0x5db8, 0x00000064), (0x5dbc, 0x000004b0), (0x5dc0, 0x00000064),
    (0x5dcc, 0x0000004a), (0x5dd4, 0x00000001), (0x5e00, 0x00000064),
    (0x5e20, 0x00000401), (0x5e24, 0x00006400), (0x5e2c, 0x001f4000),
    (0x5e30, 0x0000c800), (0x5e34, 0x000fa000), (0x5e38, 0x00012c00),
    (0x5e3c, 0x0007d000), (0x5e40, 0x00012c00), (0x5e44, 0x0003e800),
    (0x5e48, 0x00012c00), (0x5e4c, 0x00000100), (0x5ea4, 0x00000001),
    (0x5ed0, 0x00000001), (0x74d8, 0x47800000), (0x74dc, 0x42200000),
    (0x74e0, 0x44960000), (0x74e4, 0x0000062a), (0x74f8, 0x00000028),
    (0x7500, 0x42c80000), (0x7504, 0x000004b0), (0x750c, 0x3f4ccccd),
    (0x7510, 0x3e4ccccd), (0x7550, 0xdcdcfbfa), (0x7558, 0x00001f40),
    (0x7560, 0x00000004), (0x7574, 0x3f800000), (0x757c, 0x3d0f5c28),
    (0x7588, 0x47800000), (0x758c, 0x41980000), (0x7598, 0x00000028),
    (0x759c, 0x000004b0), (0x75a0, 0x000004b0), (0x75ac, 0x00002af8),
    (0x75e0, 0x000004b0), (0x77f8, 0x00000002), (0x77fc, 0x42000006),
    (0x7a10, 0xb8520000), (0x7a14, 0x00003f7e), (0x7a18, 0xd70a0000),
    (0x7a1c, 0x00003ba3), (0x7a24, 0x000043c8), (0x7a30, 0x00004780),
    (0x7a34, 0x000042c8), (0x7a3c, 0x0384bac8), (0x7a40, 0x03e80000),
    (0x7a44, 0x03e80000), (0x7a4c, 0x80000000), (0x7a50, 0x26ac453b),
    (0x7a84, 0x03e80000), (0x7aa0, 0x00c80000), (0x7b58, 0x000004b0),
    (0x7b6c, 0x00000001), (0x7ba0, 0x00000101), (0x7ba4, 0x00000200),
    (0x7bbc, 0x00023f00), (0x7bc0, 0x00000100), (0x7bc4, 0x00000100),
    (0x7bdc, 0x00024000), (0x7be0, 0x00000100), (0x7be4, 0x00000100),
    (0x7bfc, 0x00024100), (0x7c48, 0x00000001), (0x7c50, 0x00005eb0),
    (0x7c54, 0x00005eb0), (0x7c58, 0x00005eb0), (0x7c68, 0x3f800000),
    (0x7c6c, 0x00000004), (0x7c70, 0x00000008), (0x7c74, 0x0002ee00),
    (0x7d44, 0x0000007c), (0x7d50, 0x3f77bdef), (0x7d58, 0x3d042108),
    (0x7d60, 0x3e0a3d71), (0x7d6c, 0x47800000), (0x7d70, 0x401ae148),
    (0x7d7c, 0x00000028), (0x7d80, 0x000004b0), (0x7d84, 0x000004b0),
    (0x7d8c, 0x46bd6000), (0x7d90, 0x00005eb0), (0x7d9c, 0x000000f8),
    (0x7da4, 0x005ad200), (0x7dc4, 0x000004b0), (0x7e04, 0x00000001),
    (0x7ed4, 0x00000032), (0x7ed8, 0x00000001), (0x7ee0, 0x3f638e39),
    (0x7ee4, 0x3f2aaaab), (0x7ee8, 0x3de38e39), (0x7eec, 0x3eaaaaab),
    (0x7ef0, 0xbecccccd), (0x7ef4, 0xbf4ccccd), (0x7efc, 0x47800000),
    (0x7f00, 0xc0a00000), (0x7f04, 0xc0a00000), (0x7f0c, 0x00000064),
    (0x7f10, 0x000004b0), (0x7f14, 0x00000064), (0x7f1c, 0x45fa0000),
    (0x7f20, 0x00000578), (0x7f28, 0x0000000e), (0x7f2c, 0x00000048),
    (0x7f30, 0x00000018), (0x7f34, 0x001a5e00), (0x7f3c, 0x0008ca00),
    (0x7f48, 0x47800000), (0x7f70, 0x00001f40), (0x7f74, 0x00000004),
    (0x7f78, 0x000009c4), (0x7f7c, 0x00000258), (0x7f80, 0x00000002),
    (0x7f84, 0x00000004), (0x7f88, 0x00000032), (0x7fb8, 0x47800000),
    (0x7fc8, 0x00000028), (0x7fcc, 0x000004b0), (0x8098, 0x00000001),
    (0x80ac, 0x0000000a), (0x80b8, 0x00000001), (0x8174, 0xac000000),
    (0x8178, 0xe800000d), (0x817c, 0xb8000003), (0x8180, 0xb000000b),
    (0x8184, 0xb0000004), (0x8188, 0xbc000004), (0x818c, 0x20000002),
    (0x8198, 0x00000001), (0x81b4, 0x00000004), (0x81c0, 0x3f780000),
    (0x81c8, 0x3d000000), (0x81d0, 0x40a00000), (0x81dc, 0x47800000),
    (0x81e0, 0x41700000), (0x81ec, 0x0000044c), (0x81f0, 0x000004b0),
    (0x81f4, 0x000004b0), (0x8200, 0x000004b0), (0x8234, 0x000004b0),
    (0x827c, 0x00000064), (0x8290, 0xdcdcfbfa), (0x8298, 0x0000007d),
    (0x829c, 0x00000001), (0x8ee0, 0xdcdcfbfb), (0x8ee8, 0x00000001),
    (0xaeec, 0x41c80000), (0xaef0, 0x41c80000), (0xb6a8, 0x67305452),
    (0xb6e8, 0x00000001), (0xb728, 0x5243464c), (0xb72c, 0x4758464c),
    (0xb738, 0x47584c50), (0xb748, 0x00000001), (0xb7a8, 0x00000001),
    (0xb7b4, 0x42b73333), (0xb7f4, 0x449b8000), (0xb834, 0x42bc0000),
    (0xb8e0, 0x0000186a),
];

const M5_25G76_HW_PLATFORM_WORDS: &[(usize, u32)] = &[
    (0x0004, 0x0000006f), (0x0008, 0xffc00000), (0x0014, 0x00000010),
    (0x001c, 0x00000010), (0x0020, 0xffff8000), (0x0024, 0x000002ff),
    (0x0028, 0x81400000), (0x002c, 0xfffffc21), (0x00e0, 0x00002008),
    (0x00e8, 0x20080000), (0x00f4, 0x00002008), (0x00f8, 0x000024cb),
    (0x00fc, 0xc98a2cfa), (0x0100, 0xf4f624cb), (0x0104, 0x1877e917),
    (0x0108, 0x38d924cb), (0x010c, 0xbdab0000), (0x02d8, 0xfff82000),
    (0x02dc, 0xd32d2cdb), (0x02e0, 0xf5002000), (0x02e4, 0x21dae926),
    (0x02e8, 0x38b62000), (0x02ec, 0xc7420008), (0x03e0, 0x00007fe0),
    (0x03e8, 0x7fe00000), (0x03f4, 0x00007fe0), (0x03f8, 0x00008000),
    (0x0400, 0x80000000), (0x040c, 0x00008000), (0x05d8, 0x4b232645),
    (0x05dc, 0x00000e98), (0x05e0, 0xd5a2ea5f), (0x05e4, 0x40003fff),
    (0x05e8, 0xca5e4000), (0x05ec, 0x4000f5a2), (0x0e90, 0x00008142),
    (0x0e94, 0x00000002), (0x0ea0, 0x00000001), (0x0ea4, 0x00000001),
    (0x0eb8, 0x00000001), (0x0ec0, 0x00000001), (0x0ec8, 0x00000001),
    (0x0ed0, 0x00005dc0), (0x0ed4, 0x00000001), (0x0ed8, 0x00000008),
    (0x0ee0, 0x00000001), (0x0ee4, 0x00000001), (0x0ee8, 0x00000001),
    (0x0f04, 0x0000001f), (0x0f24, 0x07800004), (0x0f28, 0x0000000c),
    (0x0f34, 0x00000001), (0x0f38, 0x00000001), (0x0f4c, 0x00000031),
    (0x0f6c, 0x00000001), (0x0f8c, 0x0000000f),
    (0x0fac, 0x00000001), (0x0fb8, 0x00000020), (0x0fbc, 0x00000005),
    (0x0fc0, 0x0000000a), (0x0fc4, 0x0000000c), (0x2544, 0x00000004),
    (0x2548, 0x00000006), (0x254c, 0x00000003), (0x2550, 0x00000007),
    (0x2554, 0x00000007), (0x2570, 0x00000001),
    (0x258c, 0x00180000), (0x2594, 0x00000001), (0x2598, 0x00000001),
    (0x259c, 0x00000001), (0x25a4, 0x00000001), (0x25a8, 0x00000001),
    (0x25ac, 0x00000001), (0x25b4, 0xffffffff), (0x25b8, 0xffffffff),
    (0x25bc, 0xffffffff), (0x25c0, 0xffffffff), (0x25c4, 0xffffffff),
    (0x25c8, 0xffffffff), (0x25cc, 0xffffffff), (0x25d0, 0xffffffff),
    (0x25d4, 0xffffffff), (0x25d8, 0xffffffff), (0x25dc, 0xffffffff),
    (0x25e0, 0xffffffff), (0x25f4, 0x00000001), (0x2600, 0x00000001),
    (0x2608, 0x00000001), (0x2610, 0x00000100), (0x26b4, 0x00000001),
    (0x26b8, 0x00000001), (0x26e0, 0x000003e8), (0x26e8, 0x00000001),
];

#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub(crate) enum InitdataError {
    BufferSize,
    AddressOutOfRange,
    NullRequiredAddress,
    RoleSpecificAddress,
    BundleAllocationTooSmall,
    ChannelTableShape,
    RegisterWindow,
    PairRootSeparation,
    PairAliasedObject,
    SharedRegionSeparation,
    InterfaceMismatch,
    HostMappedAllocationsDisabled,
}

fn address_representable(address: u64) -> bool {
    let high = address & !INITDATA_ADDR_MASK;
    high == 0 || high == INITDATA_ADDR_PREFIX
}

fn required_address(address: u64) -> Result<(), InitdataError> {
    if address == 0 {
        Err(InitdataError::NullRequiredAddress)
    } else if !address_representable(address) {
        Err(InitdataError::AddressOutOfRange)
    } else {
        Ok(())
    }
}

fn put_u16(bytes: &mut [u8], offset: usize, value: u16) {
    bytes[offset..offset + 2].copy_from_slice(&value.to_le_bytes());
}

fn put_u32(bytes: &mut [u8], offset: usize, value: u32) {
    bytes[offset..offset + 4].copy_from_slice(&value.to_le_bytes());
}

fn put_u64(bytes: &mut [u8], offset: usize, value: u64) {
    bytes[offset..offset + 8].copy_from_slice(&value.to_le_bytes());
}

fn write_runs(bytes: &mut [u8], runs: &[(usize, &[u8])]) {
    for (offset, data) in runs {
        bytes[*offset..*offset + data.len()].copy_from_slice(data);
    }
}

fn validate_shared(shared: &SharedAddresses) -> Result<(), InitdataError> {
    required_address(shared.region_a)?;
    required_address(shared.region_c)?;
    required_address(shared.hw_data_bundle)?;
    if shared.hw_data_bundle_alloc < HW_DATA_BUNDLE_MIN_ALLOC {
        return Err(InitdataError::BundleAllocationTooSmall);
    }
    Ok(())
}

fn validate_instance(role: InstanceRole, inst: &InstanceAddresses) -> Result<(), InitdataError> {
    required_address(inst.root)?;
    required_address(inst.main_config)?;
    required_address(inst.status_a)?;
    match role {
        InstanceRole::Primary => {

            if inst.secondary_extras != [0, 0] {
                return Err(InitdataError::RoleSpecificAddress);
            }
            required_address(inst.status_b)?;
        }
        InstanceRole::Secondary => {

            if inst.status_b != 0 {
                return Err(InitdataError::RoleSpecificAddress);
            }
            for extra in inst.secondary_extras {
                required_address(extra)?;
            }
        }
    }
    Ok(())
}

fn encode_uat_level_descriptor(bytes: &mut [u8], offset: usize, shift: u8, entries: u16) {
    bytes[offset] = 8;
    bytes[offset + 1] = UAT_PAGE_BITS;
    bytes[offset + 2] = UAT_PAGE_BITS;
    bytes[offset + 3] = shift;
    put_u16(bytes, offset + 0x04, entries);
    put_u16(bytes, offset + 0x06, UAT_PAGE_SIZE);
    put_u64(bytes, offset + 0x08, 1);
    put_u64(bytes, offset + 0x10, UAT_LEVEL_PHYS_MASK);
    put_u64(bytes, offset + 0x18, (entries as u64 - 1) << shift);
}

pub(crate) fn encode_root_for_profile(
    profile: RootProfile,
    role: InstanceRole,
    shared: &SharedAddresses,
    inst: &InstanceAddresses,
    out: &mut [u8],
) -> Result<(), InitdataError> {

    if out.len() != profile.root_size(role) {
        return Err(InitdataError::BufferSize);
    }
    validate_shared(shared)?;
    validate_instance(role, inst)?;

    out.fill(0);
    put_u64(out, ROOT_VERSION, profile.version_word());
    put_u64(out, ROOT_REGION_A, shared.region_a);

    put_u64(out, ROOT_MAIN_CONFIG, inst.main_config);
    put_u64(out, ROOT_REGION_C, shared.region_c);
    put_u32(out, ROOT_INSTANCE_KIND, role as u32);
    put_u32(out, ROOT_FIXED_WORD, 1);
    put_u16(out, ROOT_PAGE_SIZE, UAT_PAGE_SIZE);
    out[ROOT_PAGE_BITS] = UAT_PAGE_BITS;
    out[ROOT_LEVEL_COUNT] = UAT_LEVEL_COUNT as u8;
    for (index, (shift, entries)) in UAT_LEVELS.iter().enumerate() {
        encode_uat_level_descriptor(
            out,
            ROOT_LEVELS + index * UAT_LEVEL_DESC_SIZE,
            *shift,
            *entries,
        );
    }
    put_u64(out, ROOT_STATUS_A, inst.status_a);
    put_u64(out, ROOT_STATUS_B, inst.status_b);
    if role == InstanceRole::Secondary {
        put_u64(out, ROOT_SECONDARY_EXTRA_0, inst.secondary_extras[0]);
        put_u64(out, ROOT_SECONDARY_EXTRA_1, inst.secondary_extras[1]);
    }
    Ok(())
}

pub(crate) fn derive_channel_table(
    role: InstanceRole,
    state_grid: u64,
    status_a: u64,
    main_config: u64,
    bundle: u64,
) -> [ChannelEntry; CHANNEL_TABLE_ENTRIES] {
    let mut table = [ChannelEntry::EMPTY; CHANNEL_TABLE_ENTRIES];
    let grid_states = |index: usize| {
        let base = state_grid + WORK_STATE_GRID_OFFSETS[index] as u64;
        [
            base,
            base + CHANNEL_STATE_SPACING as u64,
            base + 2 * CHANNEL_STATE_SPACING as u64,
        ]
    };
    if role == InstanceRole::Primary {
        for index in 0..WORK_CHANNEL_COUNT {
            table[index] = ChannelEntry {
                states: grid_states(index),
                ring: bundle + WORK_RING_BUNDLE_OFFSETS[index] as u64,
            };
        }
    }
    table[CONTROL_CHANNEL_INDEX] = ChannelEntry {
        states: grid_states(CONTROL_CHANNEL_INDEX),
        ring: main_config + MAIN_CONTROL_RING as u64,
    };
    for (slot, index) in REPORT_CHANNEL_INDICES.iter().enumerate() {
        let mut states = [0u64; 3];
        for (word, offset) in states.iter_mut().zip(REPORT_STATE_STATUS_A_OFFSETS[slot]) {
            *word = status_a + offset as u64;
        }
        table[*index] = ChannelEntry {
            states,
            ring: status_a + REPORT_RING_STATUS_A_OFFSETS[slot] as u64,
        };
    }
    table[PARTIAL_CHANNEL_INDEX] = ChannelEntry {
        states: [status_a + PARTIAL_STATE_STATUS_A_OFFSET as u64, 0, 0],
        ring: 0,
    };
    table
}

pub(crate) fn derive_channel_table_for_profile(
    profile: RootProfile,
    role: InstanceRole,
    state_grid: u64,
    status_a: u64,
    main_config: u64,
    bundle: u64,
) -> [ChannelEntry; CHANNEL_TABLE_ENTRIES] {
    let mut table = derive_channel_table(role, state_grid, status_a, main_config, bundle);
    if role == InstanceRole::Primary {
        let rings = profile.work_ring_bundle_offsets();
        for (index, entry) in table.iter_mut().take(WORK_CHANNEL_COUNT).enumerate() {
            entry.ring = bundle + rings[index] as u64;
        }
    }
    table
}

fn validate_populated_entry(entry: &ChannelEntry) -> Result<(), InitdataError> {

    for state in entry.states {
        if state == 0 {
            return Err(InitdataError::ChannelTableShape);
        }
        if !address_representable(state) {
            return Err(InitdataError::AddressOutOfRange);
        }
    }
    required_address(entry.ring)
}

fn validate_channel_table(
    role: InstanceRole,
    main_config: u64,
    channels: &[ChannelEntry; CHANNEL_TABLE_ENTRIES],
) -> Result<(), InitdataError> {
    for (index, entry) in channels.iter().enumerate() {
        match index {
            0..=11 => match role {
                InstanceRole::Primary => validate_populated_entry(entry)?,

                InstanceRole::Secondary => {
                    if *entry != ChannelEntry::EMPTY {
                        return Err(InitdataError::ChannelTableShape);
                    }
                }
            },
            12 => {
                validate_populated_entry(entry)?;

                if entry.ring != main_config + MAIN_CONTROL_RING as u64 {
                    return Err(InitdataError::ChannelTableShape);
                }
            }
            13 | 14 => validate_populated_entry(entry)?,
            15 => {

                required_address(entry.states[0])?;
                if entry.states[1] != 0 || entry.states[2] != 0 || entry.ring != 0 {
                    return Err(InitdataError::ChannelTableShape);
                }
            }
            _ => {
                if *entry != ChannelEntry::EMPTY {
                    return Err(InitdataError::ChannelTableShape);
                }
            }
        }
    }
    Ok(())
}

pub(crate) fn encode_main_config_for_profile(
    profile: RootProfile,
    role: InstanceRole,
    shared: &SharedAddresses,
    inst: &InstanceAddresses,
    channels: &[ChannelEntry; CHANNEL_TABLE_ENTRIES],
    region_views: Option<&PrimaryRegionViews>,
    out: &mut [u8],
) -> Result<(), InitdataError> {
    if out.len() != MAIN_CONFIG_SIZE {
        return Err(InitdataError::BufferSize);
    }
    validate_shared(shared)?;
    validate_instance(role, inst)?;
    validate_channel_table(role, inst.main_config, channels)?;
    match (role, region_views) {
        (InstanceRole::Primary, Some(views)) => {
            required_address(views.sentinel_high)?;
            for high in views.alias_high {
                required_address(high)?;
            }
        }
        (InstanceRole::Secondary, None) => {}
        _ => return Err(InitdataError::RoleSpecificAddress),
    }

    let view_offsets = profile.bundle_view_offsets();
    for (offset, extent) in view_offsets.iter().zip(profile.bundle_view_extents()) {
        if offset + extent > shared.hw_data_bundle_alloc {
            return Err(InitdataError::BundleAllocationTooSmall);
        }
    }

    out.fill(0);

    let bundle = shared.hw_data_bundle;
    put_u64(out, MAIN_HW_DATA, bundle);
    let repeated = bundle + profile.repeated_region_bundle_offset() as u64;
    put_u64(out, MAIN_REPEATED_0, repeated);
    put_u64(out, MAIN_REPEATED_1, repeated);

    for (index, entry) in channels.iter().enumerate() {
        let base = MAIN_CHANNEL_TABLE + index * CHANNEL_ENTRY_SIZE;
        for (word, state) in entry.states.iter().enumerate() {
            put_u64(out, base + word * 8, *state);
        }
        put_u64(out, base + CHANNEL_ENTRY_STATE_COUNT * 8, entry.ring);
    }

    match (role, region_views) {
        (InstanceRole::Primary, Some(views)) => {

            for (index, offset) in view_offsets.iter().enumerate() {
                put_u64(out, MAIN_BUNDLE_VIEWS + index * 8, bundle + *offset as u64);
            }

            put_u64(out, MAIN_REGION_VIEWS, views.sentinel_high);
            put_u64(out, MAIN_REGION_VIEWS + 0x08, profile.region_view_low_addrs()[0]);
            put_u64(out, MAIN_REGION_VIEWS + 0x10, views.alias_high[0]);
            put_u64(out, MAIN_REGION_VIEWS + 0x18, profile.region_view_low_addrs()[1]);
            put_u64(out, MAIN_REGION_VIEWS + 0x20, views.alias_high[1]);
            // J714's firmware takes both primary sentinels too; they are not
            // exclusive to the older J700 ABI.
            // The G17P firmware writes these sentinels itself on 25G83 and 26B123 alike.
            if matches!(profile, RootProfile::J700G17P | RootProfile::J700G17P26B123)
                || profile.m5_layout().is_some()
            {
                put_u32(out, MAIN_PRIMARY_SENTINEL_A, 1);
                put_u32(out, MAIN_PRIMARY_SENTINEL_B, 0xabcd_abcd);
            }

            put_u32(out, MAIN_PRIMARY_MASK, MAIN_PRIMARY_MASK_VALUE);
            put_u32(out, MAIN_CONTROL_RING, profile.control_opening_opcode(role));
        }
        (InstanceRole::Secondary, _) => {

            put_u64(out, MAIN_REGION_VIEWS + 0x08, profile.region_view_low_addrs()[0]);
            put_u64(out, MAIN_REGION_VIEWS + 0x18, profile.region_view_low_addrs()[1]);
            put_u32(out, MAIN_SECONDARY_KIND, match profile {
                // G17P keeps its kind 4 on 26B123 (G17G and the common builds take 0xc).
                RootProfile::J700G17P | RootProfile::J700G17P26B123 => MAIN_SECONDARY_KIND_VALUE,
                RootProfile::J813G17G25G76 => 0xc,

                RootProfile::J873G18G26A428
                | RootProfile::J873G18G26B123
                | RootProfile::J714G17S26A428
                | RootProfile::J714G17S26B123
                | RootProfile::J714G17S26C5035 => COMMON26_MAIN_SECONDARY_KIND,
            });
            if let Some(layout) = profile.m5_layout() {

                put_u64(out, COMMON26_MAIN_SECONDARY_POLICY_PTR,
                        bundle + layout.shared.policy as u64);
            } else if let Some(layouts) = profile.common26_layouts() {

                put_u64(out, COMMON26_MAIN_SECONDARY_POLICY_PTR,
                        bundle + layouts.shared.policy as u64);
            } else {

                let extra = bundle
                    + BUNDLE_VIEW_OFFSETS[SECONDARY_EXTRA_VIEW_INDEX] as u64
                    + SECONDARY_EXTRA_VIEW_OFFSET as u64;
                put_u64(out, MAIN_SECONDARY_EXTRA_PTR, extra);
            }
            put_u32(out, MAIN_CONTROL_RING, profile.control_opening_opcode(role));
        }
        _ => unreachable!(),
    }
    Ok(())
}

pub(crate) fn encode_region_c_for_profile(
    profile: RootProfile,
    out: &mut [u8],
) -> Result<(), InitdataError> {
    if out.len() != REGION_C_SIZE {
        return Err(InitdataError::BufferSize);
    }
    if profile.is_common26() {

        return encode_common26_region_c(out);
    }
    if profile.m5_layout().is_some() {

        return Err(InitdataError::BufferSize);
    }
    out.fill(0);
    write_runs(out, REGION_C_RUNS);
    if profile == RootProfile::J813G17G25G76 {

        for (offset, value) in [
            (0x084, 0x0000_5eb0),
            (0x088, 0x0000_04b0),
            (0x08c, 0x0000_04b0),
            (0x098, 0x0000_04b0),
            (0x7c4, 0x0000_04e2),
            (0x7e0, 0x3f33_3333),
            (0x9a8, 0x0000_0333),
            (0xe38, 0),
            (0xe3c, 0),
            (0xe58, 0x0000_0300),
            (0xe5c, 0x0000_0100),
        ] {
            put_u32(out, offset, value);
        }
        return Ok(());
    }

    if 1 == 0 {
        put_u32(out, 0x9cc, 0);
    }

    if 0 != 0 {
        out[0xe21] = 1;
    }
    for (offset, value) in [
        (0x7c, 1),
        (0x80, 1),
        (0x9c, 0x3000_001d),
        (0xa0, 0x3100_0002),
    ] {
        put_u32(out, offset, value);
    }
    Ok(())
}

pub(crate) fn encode_status_block(out: &mut [u8]) -> Result<(), InitdataError> {
    if out.len() != STATUS_BLOCK_SIZE {
        return Err(InitdataError::BufferSize);
    }
    out.fill(0);
    put_u32(out, STATUS_BLOCK_ONE_OFFSET, 1);
    Ok(())
}

pub(crate) fn encode_secondary_root_extra_1_for_profile(
    profile: RootProfile,
    out: &mut [u8],
) -> Result<(), InitdataError> {
    if out.len() != STATUS_BLOCK_SIZE {
        return Err(InitdataError::BufferSize);
    }
    out.fill(0);
    write_runs(out, SECONDARY_ROOT_EXTRA_1_RUNS);

    if profile == RootProfile::J813G17G25G76 || profile.is_common26() {
        put_u32(out, 0x10, 2);
    }
    Ok(())
}

pub(crate) const REGION_C_RUNS: &[(usize, &[u8])] = &[
    (0x0024, &[0xb8, 0x0b, 0x00, 0x00]),
    (
        0x0030,
        &[
            0x01, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x78, 0x00,
            0x00, 0x00,
        ],
    ),
    (
        0x0054,
        &[
            0xff, 0xff, 0x28, 0x00, 0xff, 0xff, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00,
            0x01, 0x00, 0x00, 0x00, 0x03, 0x00, 0x00, 0x00, 0x01, 0x00,
        ],
    ),
    (0x0078, &[0x01, 0x00, 0x00, 0x00]),
    (
        0x0084,
        &[
            0x4e, 0x25, 0x00, 0x00, 0xe8, 0x03, 0x00, 0x00, 0xe8, 0x03, 0x00, 0x00,
        ],
    ),
    (0x0098, &[0xe8, 0x03, 0x00, 0x00]),
    (
        0x07c4,
        &[
            0xd0, 0x07, 0x00, 0x00, 0x00, 0x00, 0x80, 0x3f, 0xcd, 0xcc, 0x4c, 0x3f, 0xcd, 0xcc,
            0x4c, 0x3e, 0x66, 0x66, 0x66, 0x3f, 0xcd, 0xcc, 0xcc, 0x3d, 0x00, 0x00, 0x80, 0x3e,
            0x9a, 0x99, 0x19, 0x3f, 0x66, 0x66, 0x66, 0x3f, 0x06, 0x00, 0x00, 0x00, 0x01, 0x00,
            0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x64, 0x00, 0x00, 0x00, 0x64, 0x00, 0x00, 0x00,
        ],
    ),
    (
        0x0998,
        &[
            0x28, 0x00, 0x00, 0x00, 0x0a, 0x00, 0x00, 0x00, 0xfa, 0x00, 0x00, 0x00, 0x01, 0x00,
            0x00, 0x00,
        ],
    ),
    (
        0x09b8,
        &[
            0x02, 0x00, 0x00, 0x00, 0x28, 0x00, 0x00, 0x00, 0x05, 0x00, 0x00, 0x00, 0x00, 0x00,
            0x00, 0x00, 0x28, 0x00, 0x00, 0x00, 0x32, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00,
        ],
    ),
    (0x0e1c, &[0x00, 0x01, 0x00, 0x00]),
    (0x0e38, &[0x00, 0x03, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00]),
    (0x0e50, &[0x00, 0x00, 0x00, 0x00]),
];

pub(crate) const SECONDARY_ROOT_EXTRA_1_RUNS: &[(usize, &[u8])] = &[
    (0x14, &[0x01]),
    (0x2c, &[0x01]),
    (0x30, &[0x01]),
    (0x40, &[0x01]),
    (0x4c, &[0x01]),
    (0x50, &[0x6a, 0x18]),
];

pub(crate) const COMMON26_INITDATA_VERSION_WORD: u64 = 0x0c8b_4339_83a0_04c0;

pub(crate) const COMMON26_ROOT_SIZE: usize = 0xc8;

#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub(crate) enum Evidence {
    FirmwareProven,
    ProducerChecked,
    AdtProven,
    Inferred,
    Guessed,
}

pub(crate) const ABI_ALLOCATION_SIZES_25G76: [usize; 24] = [
    0x2708, 0x0c18, 0x1048, 0x0e10, 0x6a30, 0x0068, 0x0800, 0x0088, 0x1800, 0x04c0, 0x4000, 0x0030,
    0xe440, 0x06a8, 0x0020, 0x01b0, 0x4800, 0x28800, 0x79800, 0x9000, 0x0060, 0x0008, 0x0e78, 0x00e4,
];

pub(crate) const ABI_ALLOCATION_SIZES_26A428: [usize; 24] = [
    0x2848, 0x0c18, 0x1048, 0x0e10, 0x7800, 0x0068, 0x0800, 0x0088, 0x1800, 0x04c0, 0x4000, 0x0030,
    0xe730, 0x06d0, 0x0020, 0x01b0, 0x4800, 0x28800, 0x79800, 0x9000, 0x0060, 0x0008, 0x0e80, 0x00e4,
];

pub(crate) const ALLOC_HW_DATA: usize = 0;

pub(crate) const ALLOC_BLOCK_C18: usize = 1;

pub(crate) const ALLOC_BLOCK_1048: usize = 2;

pub(crate) const ALLOC_BLOCK_E10: usize = 3;

pub(crate) const ALLOC_POLICY: usize = 4;

pub(crate) const ALLOC_BLOCK_68: usize = 5;

pub(crate) const ALLOC_BLOCK_800: usize = 6;

pub(crate) const ALLOC_BLOCK_88: usize = 7;

pub(crate) const ALLOC_DM_RING: usize = 8;

pub(crate) const ALLOC_MAIN_CONFIG: usize = 9;

pub(crate) const ALLOC_CONTROL_RING: usize = 10;

pub(crate) const ALLOC_RING_STATE: usize = 11;

pub(crate) const ALLOC_STATUS_B: usize = 12;

pub(crate) const ALLOC_STATUS_CONFIG: usize = 13;

pub(crate) const ALLOC_STATUS_A: usize = 14;

pub(crate) const ALLOC_LOG_STATE: usize = 15;

pub(crate) const ALLOC_RING_4800: usize = 16;

pub(crate) const ALLOC_BUFFER_28800: usize = 17;

pub(crate) const ALLOC_BUFFER_79800: usize = 18;

pub(crate) const ALLOC_RING_9000: usize = 19;

pub(crate) const ALLOC_SECONDARY_EXTRA_1: usize = 20;

pub(crate) const ALLOC_POLICY_STATE: usize = 21;

pub(crate) const ALLOC_REGION_C: usize = 22;

pub(crate) const ALLOC_AON_PTD: usize = 23;

pub(crate) const ABI_BRN_TABLE_SIZE: usize = 0;

pub(crate) const ABI_ALLOCATION_PAGE: usize = 0x4000;

pub(crate) const SHARED_ALLOCATION_ENTRIES: usize = 25;

pub(crate) const PRIVATE_ALLOCATION_ENTRIES: usize = 38;

const ROLE_SET_ENTRIES: usize = 10;

const fn round_up_usize(value: usize, alignment: usize) -> usize {
    (value + alignment - 1) & !(alignment - 1)
}

pub(crate) const fn next_packed_allocation(offset: usize, size: usize) -> usize {
    round_up_usize(offset + size, 0x40)
}

pub(crate) const fn packed_allocation_offsets<const N: usize>(sizes: &[usize; N]) -> [usize; N] {
    let mut out = [0usize; N];
    let mut index = 1;
    while index < N {
        out[index] = next_packed_allocation(out[index - 1], sizes[index - 1]);
        index += 1;
    }
    out
}

pub(crate) const fn shared_allocation_sizes(table: &[usize; 24]) -> [usize; SHARED_ALLOCATION_ENTRIES] {
    let mut sizes = [0usize; SHARED_ALLOCATION_ENTRIES];
    sizes[0] = table[ALLOC_HW_DATA];
    sizes[1] = table[ALLOC_BLOCK_C18];
    sizes[2] = table[ALLOC_BLOCK_1048];
    sizes[3] = table[ALLOC_BLOCK_E10];
    sizes[4] = table[ALLOC_POLICY];
    sizes[5] = table[ALLOC_BLOCK_68];
    sizes[6] = table[ALLOC_BLOCK_800];
    sizes[7] = ABI_BRN_TABLE_SIZE;
    sizes[8] = table[ALLOC_BLOCK_88];
    let mut ring = 0;
    while ring < WORK_CHANNEL_COUNT {
        sizes[9 + ring] = table[ALLOC_DM_RING];
        ring += 1;
    }
    sizes[21] = table[ALLOC_MAIN_CONFIG];
    sizes[22] = table[ALLOC_CONTROL_RING];
    sizes[23] = table[ALLOC_MAIN_CONFIG];
    sizes[24] = table[ALLOC_CONTROL_RING];
    sizes
}

pub(crate) const fn private_allocation_sizes(table: &[usize; 24]) -> [usize; PRIVATE_ALLOCATION_ENTRIES] {
    let mut sizes = [0usize; PRIVATE_ALLOCATION_ENTRIES];
    let mut state = 0;
    while state <= WORK_CHANNEL_COUNT {
        sizes[state] = table[ALLOC_RING_STATE];
        state += 1;
    }
    sizes[13] = table[ALLOC_STATUS_B];
    sizes[14] = table[ALLOC_STATUS_CONFIG];
    let role_set = [
        table[ALLOC_STATUS_A], table[ALLOC_RING_STATE], table[ALLOC_LOG_STATE], table[ALLOC_RING_STATE],
        table[ALLOC_RING_STATE], table[ALLOC_RING_4800], table[ALLOC_BUFFER_28800],
        table[ALLOC_BUFFER_79800], table[ALLOC_RING_9000], table[ALLOC_RING_4800],
    ];
    let mut role = 0;
    while role < 2 {
        let mut entry = 0;
        while entry < ROLE_SET_ENTRIES {
            sizes[15 + role * ROLE_SET_ENTRIES + entry] = role_set[entry];
            entry += 1;
        }
        role += 1;
    }
    sizes[35] = table[ALLOC_RING_STATE];
    sizes[36] = table[ALLOC_SECONDARY_EXTRA_1];
    sizes[37] = table[ALLOC_POLICY_STATE];
    sizes
}

#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub(crate) struct SharedClusterLayout {
    pub(crate) hw_data: usize,
    pub(crate) block_c18: usize,
    pub(crate) block_1048: usize,
    pub(crate) block_e10: usize,
    pub(crate) policy: usize,
    pub(crate) block_68: usize,
    pub(crate) block_800: usize,
    pub(crate) brn_table: usize,
    pub(crate) block_88: usize,

    pub(crate) dm_rings: [usize; WORK_CHANNEL_COUNT],
    pub(crate) main_config: [usize; 2],
    pub(crate) control_ring: [usize; 2],
    pub(crate) end: usize,
    pub(crate) total: usize,
}

#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub(crate) struct RoleSetLayout {

    pub(crate) status_a: usize,

    pub(crate) event_state: usize,

    pub(crate) log_state: usize,

    pub(crate) trace_state: usize,
    pub(crate) state_30: usize,

    pub(crate) event_ring: usize,
    pub(crate) buffer_28800: usize,

    pub(crate) buffer_79800: usize,

    pub(crate) trace_ring: usize,
    pub(crate) buffer_4800: usize,
}

#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub(crate) struct PrivateClusterLayout {
    pub(crate) dm_ring_states: [usize; WORK_CHANNEL_COUNT],

    pub(crate) control_state: usize,

    pub(crate) status_b: usize,

    pub(crate) status_config: usize,
    pub(crate) roles: [RoleSetLayout; 2],

    pub(crate) secondary_control_state: usize,

    pub(crate) secondary_extra_1: usize,

    pub(crate) policy_state: usize,
    pub(crate) end: usize,
    pub(crate) total: usize,
}

pub(crate) const fn shared_cluster_layout(table: &[usize; 24]) -> SharedClusterLayout {
    let sizes = shared_allocation_sizes(table);
    let offsets = packed_allocation_offsets(&sizes);
    let mut dm_rings = [0usize; WORK_CHANNEL_COUNT];
    let mut ring = 0;
    while ring < WORK_CHANNEL_COUNT {
        dm_rings[ring] = offsets[9 + ring];
        ring += 1;
    }
    let end = offsets[24] + sizes[24];
    SharedClusterLayout {
        hw_data: offsets[0],
        block_c18: offsets[1],
        block_1048: offsets[2],
        block_e10: offsets[3],
        policy: offsets[4],
        block_68: offsets[5],
        block_800: offsets[6],
        brn_table: offsets[7],
        block_88: offsets[8],
        dm_rings,
        main_config: [offsets[21], offsets[23]],
        control_ring: [offsets[22], offsets[24]],
        end,
        total: round_up_usize(end, ABI_ALLOCATION_PAGE),
    }
}

const fn role_set_layout(offsets: &[usize; PRIVATE_ALLOCATION_ENTRIES], first: usize) -> RoleSetLayout {
    RoleSetLayout {
        status_a: offsets[first],
        event_state: offsets[first + 1],
        log_state: offsets[first + 2],
        trace_state: offsets[first + 3],
        state_30: offsets[first + 4],
        event_ring: offsets[first + 5],
        buffer_28800: offsets[first + 6],
        buffer_79800: offsets[first + 7],
        trace_ring: offsets[first + 8],
        buffer_4800: offsets[first + 9],
    }
}

pub(crate) const fn private_cluster_layout(table: &[usize; 24]) -> PrivateClusterLayout {
    let sizes = private_allocation_sizes(table);
    let offsets = packed_allocation_offsets(&sizes);
    let mut dm_ring_states = [0usize; WORK_CHANNEL_COUNT];
    let mut state = 0;
    while state < WORK_CHANNEL_COUNT {
        dm_ring_states[state] = offsets[state];
        state += 1;
    }
    let end = offsets[37] + sizes[37];
    PrivateClusterLayout {
        dm_ring_states,
        control_state: offsets[12],
        status_b: offsets[13],
        status_config: offsets[14],
        roles: [role_set_layout(&offsets, 15), role_set_layout(&offsets, 25)],
        secondary_control_state: offsets[35],
        secondary_extra_1: offsets[36],
        policy_state: offsets[37],
        end,
        total: round_up_usize(end, ABI_ALLOCATION_PAGE),
    }
}

pub(crate) const WORK_CHANNEL_DM_INDEX: [usize; WORK_CHANNEL_COUNT] =
    [3, 7, 11, 2, 6, 10, 1, 5, 9, 0, 4, 8];

pub(crate) const fn work_ring_offsets(layout: &SharedClusterLayout) -> [usize; WORK_CHANNEL_COUNT] {
    let mut rings = [0usize; WORK_CHANNEL_COUNT];
    let mut channel = 0;
    while channel < WORK_CHANNEL_COUNT {
        rings[channel] = layout.dm_rings[WORK_CHANNEL_DM_INDEX[channel]];
        channel += 1;
    }
    rings
}

pub(crate) const M5_25G76_SHARED_LAYOUT: SharedClusterLayout =
    shared_cluster_layout(&ABI_ALLOCATION_SIZES_25G76);

pub(crate) const COMMON26_SHARED_LAYOUT: SharedClusterLayout =
    shared_cluster_layout(&ABI_ALLOCATION_SIZES_26A428);

pub(crate) const COMMON26_HW_DATA_SIZE: usize = ABI_ALLOCATION_SIZES_26A428[ALLOC_HW_DATA];

pub(crate) const COMMON26_BUNDLE_VIEW_OFFSETS: [usize; 5] = [
    COMMON26_SHARED_LAYOUT.block_c18,
    COMMON26_SHARED_LAYOUT.block_1048,
    COMMON26_SHARED_LAYOUT.block_e10,
    COMMON26_SHARED_LAYOUT.block_68,
    COMMON26_SHARED_LAYOUT.block_800,
];

pub(crate) const COMMON26_BUNDLE_VIEW_EXTENTS: [usize; 5] = [
    ABI_ALLOCATION_SIZES_26A428[ALLOC_BLOCK_C18],
    ABI_ALLOCATION_SIZES_26A428[ALLOC_BLOCK_1048],
    ABI_ALLOCATION_SIZES_26A428[ALLOC_BLOCK_E10],
    ABI_ALLOCATION_SIZES_26A428[ALLOC_BLOCK_68],
    ABI_ALLOCATION_SIZES_26A428[ALLOC_BLOCK_800],
];

pub(crate) const COMMON26_WORK_RING_BUNDLE_OFFSETS: [usize; WORK_CHANNEL_COUNT] =
    work_ring_offsets(&COMMON26_SHARED_LAYOUT);

pub(crate) const COMMON26_MAIN_SECONDARY_POLICY_PTR: usize = 0x481;

pub(crate) const COMMON26_MAIN_SECONDARY_KIND: u32 = 0xc;

pub(crate) const COMMON26_FWCTL_RING_OFFSET: usize = 0x40;

pub(crate) const COMMON26_STATUS_B_FWCTL_STATE: usize = 0x4ac0;

pub(crate) const COMMON26_STATUS_B_FWCTL_RING: usize = 0x4ac8;

pub(crate) const COMMON26_STATUS_B_CONFIG_HEADER: usize = 0xe714;

pub(crate) const COMMON26_STATUS_B_LINK_WORD: usize = 0xe71c;

pub(crate) const COMMON26_STATUS_B_LINK_PTR: usize = 0xe720;

#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub(crate) struct LayoutBand {
    pub(crate) start: usize,
    pub(crate) end: usize,
    pub(crate) delta: isize,
    pub(crate) evidence: Evidence,
}

const fn band(start: usize, end: usize, delta: isize, evidence: Evidence) -> LayoutBand {
    LayoutBand { start, end, delta, evidence }
}

pub(crate) const fn relocate_by_bands(bands: &[LayoutBand], offset: usize) -> Option<usize> {
    let mut index = 0;
    while index < bands.len() {
        let band = bands[index];
        if band.start <= offset && offset < band.end {
            return Some((offset as isize + band.delta) as usize);
        }
        index += 1;
    }
    None
}

pub(crate) const COMMON26_HW_DATA_BANDS: &[LayoutBand] = &[

    band(0x000, 0x640, 0, Evidence::Inferred),

    band(0xe88, 0xe90, 0x118, Evidence::ProducerChecked),

    band(0xe90, 0xebc, 0x120, Evidence::FirmwareProven),

    band(0xec0, 0xf5c, 0x11c, Evidence::FirmwareProven),
    band(0xf5c, 0xf60, 0x124, Evidence::ProducerChecked),

    band(0xf68, 0xf98, 0x11c, Evidence::FirmwareProven),
    band(0xf98, 0xfac, 0x120, Evidence::FirmwareProven),

    band(0xfb0, 0x25f8, 0x11c, Evidence::FirmwareProven),
    band(0x25f8, 0x26b4, 0x120, Evidence::FirmwareProven),
    band(0x26b4, 0x26f0, 0x128, Evidence::FirmwareProven),
    band(0x26f0, M5_25G76_HW_DATA_SIZE, 0x12c, Evidence::FirmwareProven),
];

pub(crate) const COMMON26_STATUS_CONFIG_BANDS: &[LayoutBand] = &[
    band(0x000, 0x1dc, 0, Evidence::ProducerChecked),
    band(0x4e0, 0x518, 0xc, Evidence::ProducerChecked),
    band(0x518, 0x528, 0x14, Evidence::ProducerChecked),
    band(0x530, 0x534, 0xc, Evidence::ProducerChecked),
    band(0x554, 0x584, 0xc, Evidence::ProducerChecked),
    band(0x584, 0x5a8, 0x1c, Evidence::ProducerChecked),
    band(0x5cc, 0x628, 0x18, Evidence::ProducerChecked),
];

/// Status config 26A428 -> 26B123 (macOS 27.2), in 26A428 offsets. The status config grows from 0x780 to 0x790 bytes (allocation size table entry 13).
///
/// From +0x5b4 the object holds two controller blocks, at +0x5b4 and +0x610, of 0x5c bytes
/// each. 26B123 inserts two words into each block, an override slot at block +0x28 and its
/// value at block +0x58, so a block grows to 0x64 bytes and everything after the second one
/// moves by 0x10, the link word and pointer (0x774/0x778 -> 0x784/0x788) and the submission
/// history (0x73c/0x74c/0x750 -> 0x74c/0x75c/0x760) included.
///
/// InitData captured from macOS 27.2 on a J716s shows the link pointer at 0x788 (the word at
/// 0x778, where 26A428 keeps it, is null) and the link word 1 at 0x784. The capture does not
/// separate a block of 0x64 bytes from one of 0x5c, so where inside the two blocks the 0x10 bytes
/// sit, and the history offsets that follow from the same shift, are not confirmed.
pub(crate) const M5_26B123_STATUS_CONFIG_BANDS: &[LayoutBand] = &[
    band(0x000, 0x5dc, 0, Evidence::Inferred),
    band(0x5dc, 0x608, 0x4, Evidence::Inferred),
    band(0x608, 0x638, 0x8, Evidence::Inferred),
    band(0x638, 0x664, 0xc, Evidence::Inferred),
    band(0x664, M5_STATUS_CONFIG_SIZE, 0x10, Evidence::Inferred),
];

/// Status-config size of 26B123 (entry 13 of its allocation size table).
pub(crate) const M5_26B123_STATUS_CONFIG_SIZE: usize =
    ABI_ALLOCATION_SIZES_26B123_M5[ALLOC_STATUS_CONFIG];

/// The words 26B123 has and 26A428 does not, at 26B123 offsets: the override slot of each
/// controller block (0x5dc and 0x640, zero) and its value (0x60c = 5000 and 0x670 = 0), as read
/// from InitData captured from macOS 27.2 on a J716s.
pub(crate) const M5_26B123_STATUS_CONFIG_INSERTED: &[(usize, u32)] =
    &[(0x5dc, 0), (0x60c, 5000), (0x640, 0), (0x670, 0)];

fn write_relocated_words(
    words: &[(usize, u32)],
    source_base: usize,
    bands: &[LayoutBand],
    out: &mut [u8],
) -> Result<(), InitdataError> {
    for &(offset, value) in words {
        for (index, byte) in value.to_le_bytes().into_iter().enumerate() {
            if byte == 0 {
                continue;
            }
            let source = offset
                .checked_sub(source_base)
                .ok_or(InitdataError::BufferSize)?
                + index;
            if let Some(target) = relocate_by_bands(bands, source) {
                *out.get_mut(target).ok_or(InitdataError::BufferSize)? = byte;
            }
        }
    }
    Ok(())
}

pub(crate) const COMMON26_HW_REGISTER_MAP_SLOTS: usize = 60;

pub(crate) const COMMON26_HW_REGISTER_MAP_END: usize =
    HW_REGISTER_MAP_OFFSET + COMMON26_HW_REGISTER_MAP_SLOTS * HW_REGISTER_MAP_ENTRY_SIZE;

pub(crate) const COMMON26_HW_CHIP_ID_OFFSET: usize = 0xfb0;

pub(crate) const COMMON26_HW_PERF_STATE_COUNT: usize = 0x10e0;

pub(crate) const COMMON26_HW_PERF_FREQUENCY: usize = 0x10e4;

pub(crate) const COMMON26_HW_PERF_CORE_VOLTAGE: usize = 0x1124;

pub(crate) const COMMON26_HW_PERF_SRAM_VOLTAGE: usize = 0x1524;

pub(crate) const COMMON26_HW_PERF_ROWS: usize = 16;

pub(crate) const COMMON26_HW_PERF_ROW_STRIDE: usize = 0x40;

pub(crate) const COMMON26_HW_PERF_LANES: usize = 16;

pub(crate) const COMMON26_HW_PERF_SCALE: usize = 0x1964;

pub(crate) const COMMON26_HW_PERF_RELATIVE_A: usize = 0x19e4;

pub(crate) const COMMON26_HW_PERF_RELATIVE_B: usize = 0x1a24;

const M5_HW_AUX_RELATIVE_FREQUENCY: usize = 0x1aa4;
const M5_HW_AUX_PERF_STATE: usize = 0x1cac;
const M5_HW_AUX_PERF_STATE_SIZE: usize = 0x148;

// Clock-domain 2: MHz, core mV, SRAM mV. The second voltage lane is unused.
const J714_AUX_PERF_STATES: [M5AuxPerfState; 14] = one_lane([
    (24, 125, 775), (338, 590, 775), (486, 620, 775), (636, 645, 775),
    (796, 685, 775), (888, 700, 775), (988, 745, 775), (1084, 770, 775),
    (1182, 795, 795), (1278, 835, 835), (1374, 860, 860),
    (1470, 900, 900), (1578, 960, 960), (1620, 990, 990),
]);

// J716c ADT afr-perf-states (identical to cs-perf-states). SRAM is
// max(775, core), the rule the J714 column follows.
const J716C_AUX_PERF_STATES: [M5AuxPerfState; 14] = one_lane([
    (24, 125, 775), (338, 590, 775), (486, 625, 775), (636, 640, 775),
    (796, 690, 775), (888, 700, 775), (988, 740, 775), (1084, 765, 775),
    (1182, 780, 780), (1278, 830, 830), (1374, 875, 875),
    (1470, 910, 910), (1578, 975, 975), (1620, 1020, 1020),
]);

/// An auxiliary-domain performance state: MHz, then core and SRAM mV of each of its two voltage
/// lanes. A one-lane board leaves the second lane 0.
pub(crate) type M5AuxPerfState = (u32, [u32; 2], [u32; 2]);

// J775D ADT afr-perf-states / cs-perf-states: one lane per die, mV; SRAM floor 775 mV.
const J775D_AUX_PERF_STATES: [M5AuxPerfState; 14] = [
    (24, [125, 125], [775, 775]), (338, [600, 600], [775, 775]),
    (486, [660, 655], [775, 775]), (636, [670, 665], [775, 775]),
    (796, [710, 705], [775, 775]), (888, [720, 720], [775, 775]),
    (988, [755, 765], [775, 775]), (1084, [800, 795], [800, 795]),
    (1182, [810, 820], [810, 820]), (1278, [850, 860], [850, 860]),
    (1374, [905, 915], [905, 915]), (1470, [945, 955], [945, 955]),
    (1578, [1030, 1040], [1030, 1040]), (1620, [1075, 1085], [1075, 1085]),
];

/// One-lane auxiliary tables.
const fn one_lane(states: [(u32, u32, u32); 14]) -> [M5AuxPerfState; 14] {
    let mut out = [(0, [0; 2], [0; 2]); 14];
    let mut state = 0;
    while state < 14 {
        let (frequency, core, sram) = states[state];
        out[state] = (frequency, [core, 0], [sram, 0]);
        state += 1;
    }
    out
}

// Evaluate the frequency-only curve at compile time; no kernel FPU use.
// Conversion uses Hz before the single-precision multiply and divide. The curve is based at
// `floor`, the lowest state the performance controllers run the GPU at: states at and below it
// read 0.
const fn relative_frequency(states: &[M5PerfState; 14], floor: usize) -> [u32; 16] {
    let mut values = [0; 16];
    let base = states[floor].0 as u64 * 1_000_000;
    let maximum = states[13].0 as u64 * 1_000_000;
    let denominator = (maximum - base) as f32;
    let mut state = floor + 1;
    while state < 14 {
        let frequency = states[state].0 as u64 * 1_000_000;
        values[state] = (((frequency - base) as f32 * 100.0) / denominator).to_bits();
        state += 1;
    }
    values
}

/// The performance rows the HW data carries: the board's tables, or the same states with the
/// voltages the boot loader read from this part's ADT ([`M5PerfRows::with_loader_voltages`]).
#[derive(Clone, Copy)]
pub(crate) struct M5PerfRows {
    states: [M5PerfState; 14],
    aux: Option<[M5AuxPerfState; 14]>,
}

/// One operating point of a loader-filled DT table: Hz, and µV per voltage cell.
#[derive(Clone, Copy, Default)]
pub(crate) struct LoaderOpp {
    pub(crate) hz: u64,
    pub(crate) core_uv: [u32; M5_PERF_LANES],
    pub(crate) sram_uv: [u32; M5_PERF_LANES],
    /// Cells of `opp-microvolt`.
    pub(crate) cells: usize,
    /// Cells of `opp-microvolt-sram`, 0 where the table has none.
    pub(crate) sram_cells: usize,
}

/// Why loader-filled operating points were not taken.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum LoaderOppError {
    /// The DT tables are still the zero placeholders: no loader filled them.
    NotFilled,
    /// A table has the wrong number of states or voltage cells.
    Shape,
    /// The state's frequency is not the board's.
    State(usize),
    /// The state's voltage is not whole mV or is far from the board's.
    Voltage(usize),
}

/// How far a loader voltage may lie from the board's table. Parts of one board differ by a few
/// steps of 5 mV (the K116s is 15 mV from the J714 table at most); more than this is a table
/// from another part or a misread ADT, not calibration.
const LOADER_VOLTAGE_SLACK_MV: u32 = 50;

/// The same on a board that starts only on the loader's voltages, where a refusal costs the GPU:
/// the J700 measured is already 45 mV from its board's table.
const LOADER_REQUIRED_SLACK_MV: u32 = 100;

fn loader_mv(uv: u32, board_mv: u32, slack_mv: u32) -> Option<u32> {
    let mv = uv / 1000;
    (uv % 1000 == 0 && mv != 0 && mv.abs_diff(board_mv) <= slack_mv).then_some(mv)
}

fn loader_opps_unfilled(opps: &[LoaderOpp]) -> bool {
    opps.iter().all(|opp| opp.hz == 0 && opp.core_uv.iter().chain(&opp.sram_uv).all(|&uv| uv == 0))
}

impl M5PerfRows {
    /// The board's own tables.
    pub(crate) fn of_board(board: &Board) -> Self {
        Self { states: *board.perf_states, aux: board.aux_perf_states.copied() }
    }

    /// The loader's rows, or the board's where the board may run on its own tables.
    pub(crate) fn or_board(board: &Board, loader: Result<Self, LoaderOppError>) -> Option<Self> {
        match loader {
            Ok(rows) => Some(rows),
            Err(_) if board.loader_required => None,
            Err(_) => Some(Self::of_board(board)),
        }
    }

    /// The board's states with the loader's voltages. `main` is the GPU's operating points (one
    /// core and one SRAM cell per voltage table); `aux` the CS/AFR domain's (one core cell per
    /// lane) and its SRAM floor in µV, which a board with CS/AFR domains must have. Every
    /// frequency must be the board's: only the voltages are per part.
    pub(crate) fn with_loader_voltages(
        board: &Board,
        main: &[LoaderOpp],
        aux: Option<(&[LoaderOpp], u32)>,
    ) -> Result<Self, LoaderOppError> {
        if loader_opps_unfilled(main) {
            return Err(LoaderOppError::NotFilled);
        }
        let mut rows = Self::of_board(board);
        let slack = if board.loader_required {
            LOADER_REQUIRED_SLACK_MV
        } else {
            LOADER_VOLTAGE_SLACK_MV
        };
        let used = board.perf_state_count as usize + 1;
        let fits = match board.loader_rows {
            None => main.len() == used,
            Some(map) => map.len() == used && map.iter().all(|&row| row < main.len()),
        };
        if !fits {
            return Err(LoaderOppError::Shape);
        }
        for state in 0..used {
            let opp = &main[board.loader_rows.map_or(state, |map| map[state])];
            let row = &mut rows.states[state];
            if opp.cells != board.perf_tables || opp.sram_cells != board.perf_tables {
                return Err(LoaderOppError::Shape);
            }
            if opp.hz != u64::from(row.0) * 1_000_000 {
                return Err(LoaderOppError::State(state));
            }
            for table in 0..board.perf_tables {
                let core = loader_mv(opp.core_uv[table], row.1[table], slack)
                    .ok_or(LoaderOppError::Voltage(state))?;
                let sram = loader_mv(opp.sram_uv[table], row.2[table], slack)
                    .ok_or(LoaderOppError::Voltage(state))?;
                row.1[table] = core;
                row.2[table] = sram;
            }
        }

        let Some(board_aux) = rows.aux.as_mut() else {
            return Ok(rows);
        };
        let (opps, floor_uv) = aux.ok_or(LoaderOppError::Shape)?;
        if opps.len() != board_aux.len() || floor_uv % 1000 != 0 {
            return Err(LoaderOppError::Shape);
        }
        let floor = floor_uv / 1000;
        let lanes = if board_aux.iter().any(|state| state.1[1] != 0) { 2 } else { 1 };
        for (state, opp) in opps.iter().enumerate() {
            let row = &mut board_aux[state];
            if opp.cells != lanes {
                return Err(LoaderOppError::Shape);
            }
            if opp.hz != u64::from(row.0) * 1_000_000 {
                return Err(LoaderOppError::State(state));
            }
            for lane in 0..lanes {
                let core = loader_mv(opp.core_uv[lane], row.1[lane], slack)
                    .ok_or(LoaderOppError::Voltage(state))?;
                // The SRAM rule the board tables follow: the floor, or the core voltage above it.
                // A floor far from the board's (zero, or misread) shows in the result.
                let sram = core.max(floor);
                if sram.abs_diff(row.2[lane]) > slack {
                    return Err(LoaderOppError::Voltage(state));
                }
                row.1[lane] = core;
                row.2[lane] = sram;
            }
        }
        Ok(rows)
    }

    /// States whose voltages differ from the board's tables.
    pub(crate) fn changed_states(&self, board: &Board) -> usize {
        let main = self.states.iter().zip(board.perf_states.iter()).filter(|(a, b)| a != b);
        let aux = match (&self.aux, board.aux_perf_states) {
            (Some(a), Some(b)) => a.iter().zip(b.iter()).filter(|(a, b)| a != b).count(),
            _ => 0,
        };
        main.count() + aux
    }
}

fn encode_m5_aux_perf_states(perf: &M5PerfRows, out: &mut [u8]) {
    let table = &mut out[M5_HW_AUX_PERF_STATE..
        M5_HW_AUX_PERF_STATE + M5_HW_AUX_PERF_STATE_SIZE];
    table.fill(0);
    // Without CS/AFR domains (M5) the table stays zero, as in the J813's 25G76 HW data.
    let Some(aux_perf_states) = perf.aux.as_ref() else {
        return;
    };
    put_u32(table, 0, 13);
    put_u32(table, 4, 14);
    for (state, &(frequency, core, sram)) in aux_perf_states.iter().enumerate() {
        put_u32(table, 8 + state * 4, frequency);
        for lane in 0..2 {
            put_u32(table, 0x48 + state * 8 + lane * 4, core[lane]);
            put_u32(table, 0xc8 + state * 8 + lane * 4, sram[lane]);
        }
    }
}

pub(crate) const COMMON26_HW_PERF_INDEX_MAP: usize = 0x1ae4;

pub(crate) const COMMON26_KSM_COMPLETION_TABLE_OFFSET: usize = 0x2734;

pub(crate) const COMMON26_QOS_POINTER_OFFSET: usize = 0x27cc;

pub(crate) const COMMON26_HW_FIXED_WORD_OFFSET: usize = 0x2714;

pub(crate) const COMMON26_HW_FIXED_WORD_VALUE: u32 = 0x96;

pub(crate) const J873_GPU_NUM_PERF_STATES: u32 = 13;

const COMMON26_PERF_SCALE_VALUE: u32 = 0x3f82_8f5c;

#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub(crate) struct RegisterWindowSpec {
    pub(crate) slot: usize,
    pub(crate) phys: u64,

    pub(crate) size_10: u32,

    pub(crate) size_14: u32,

    pub(crate) unk_18: u64,

    pub(crate) flag: u32,
}

const fn spec(slot: usize, phys: u64, size: u32, unk_18: u64, flag: u32) -> RegisterWindowSpec {
    RegisterWindowSpec { slot, phys, size_10: size, size_14: size, unk_18, flag }
}

pub(crate) const COMMON26_REGION_C_ADT_WORDS: [(usize, u32); 3] = [
    (0x7c8, 1500),
    (0x7e4, 0x3f4c_cccd),
    (0x09c, J873_GPU_NUM_PERF_STATES * 100),
];

pub(crate) fn encode_common26_region_c(out: &mut [u8]) -> Result<(), InitdataError> {
    if out.len() != REGION_C_SIZE {
        return Err(InitdataError::BufferSize);
    }
    encode_region_c_for_profile(RootProfile::J813G17G25G76, out)?;

    let shifted = ABI_ALLOCATION_SIZES_25G76[ALLOC_REGION_C];
    if out[shifted..].iter().any(|byte| *byte != 0) {
        return Err(InitdataError::BufferSize);
    }
    out.copy_within(0x38..shifted, 0x3c);
    out[0x38..0x3c].fill(0);
    for (offset, value) in COMMON26_REGION_C_ADT_WORDS {
        put_u32(out, offset, value);
    }
    Ok(())
}

// J714 descriptors carry device-specific AON table indices.
const J714_AON_RECORDS: [[u32; 3]; 3] = [
    [0x6730_5452, 0x0079_0001, 0x0000_1401],
    [0x6731_5452, 0x00bc_0001, 0x0000_1401],
    [0x7230_5452, 0x00ce_0001, 0x0000_1401],
];

// J813's row tagged RT0g (one GPU cluster), as its 25G76 AON block carries.
const J813_AON_RECORDS: [[u32; 3]; 1] = [[0x6730_5452, 0x001d_0001, 0x0000_1401]];

// J716c's rows tagged RT0g, RT1g and RT0r.
const J716C_AON_RECORDS: [[u32; 3]; 3] = [
    [0x6730_5452, 0x0058_0001, 0x0000_1401],
    [0x6731_5452, 0x00a3_0001, 0x0000_1401],
    [0x7230_5452, 0x00b8_0001, 0x0000_1401],
];

// J775D: both dies' records, g0TR-g3TR and r0TR-r1TR.
const J775D_AON_RECORDS: [[u32; 3]; 6] = [
    [0x6730_5452, 0x019f_0001, 0x0000_1401],
    [0x6731_5452, 0x01bb_0001, 0x0000_1401],
    [0x6732_5452, 0x00a7_0001, 0x0000_1401],
    [0x6733_5452, 0x00c3_0001, 0x0000_1401],
    [0x7230_5452, 0x0113_0001, 0x0000_1401],
    [0x7231_5452, 0x001b_0001, 0x0000_1401],
];

pub(crate) fn encode_common26_aon_ptd(board: &Board, out: &mut [u8]) -> Result<(), InitdataError> {
    if out.len() != M5_AON_PTD_SIZE || board.aon_records.len() * 12 > out.len() {
        return Err(InitdataError::BufferSize);
    }
    out.fill(0);
    for (index, record) in board.aon_records.iter().enumerate() {
        for (word, value) in record.iter().enumerate() {
            put_u32(out, index * 12 + word * 4, *value);
        }
    }
    Ok(())
}

pub(crate) const COMMON26_CONTROL_OPENING_OPCODE_PRIMARY: u32 = 0x15;

pub(crate) const COMMON26_CONTROL_OPENING_OPCODE_SECONDARY: u32 = 0x2a;

pub(crate) const M5_CONTROL_OPENING_OPCODE_PRIMARY: u32 = COMMON26_CONTROL_OPENING_OPCODE_PRIMARY;

pub(crate) const M5_CONTROL_OPENING_OPCODE_SECONDARY: u32 =
    COMMON26_CONTROL_OPENING_OPCODE_SECONDARY;

pub(crate) const M5_INITDATA_VERSION_WORD: u64 = 0x0c8e_0339_8728_04c0;

/// The interface version word, at root+0, of the 27.2 (26B123) M5 firmware: the 26A428 word with
/// bit 46 set. Both roots of InitData captured from macOS 27.2 on a J716s carry it.
pub(crate) const M5_26B123_INITDATA_VERSION_WORD: u64 = 0x0c8e_4339_8728_04c0;

pub(crate) const M5_ROOT_SIZE: usize = 0xc8;

pub(crate) const ABI_ALLOCATION_SIZES_26A428_M5: [usize; 24] = [
    0x2850, 0x0c18, 0x1048, 0x0e10, 0x126b0, 0x0068, 0x0800, 0x0088, 0x1800, 0x04c0, 0x4000, 0x0030,
    0xe730, 0x0780, 0x0020, 0x01b0, 0x4800, 0x28800, 0x79800, 0x9000, 0x00a8, 0x0008, 0x1ca0, 0x00e4,
];

/// The allocation size table of the 27.2 (26B123) M5 firmware, indexed like
/// [`ABI_ALLOCATION_SIZES_26A428_M5`]. Only two entries differ from it: the power policy (index 4,
/// 0x126b0 -> 0x12728) and the status config (index 13, 0x780 -> 0x790). In InitData captured from
/// macOS 27.2 on a J716s, the spacing of all eight objects whose distance depends on these two
/// sizes matches this table and none matches 26A428's.
pub(crate) const ABI_ALLOCATION_SIZES_26B123_M5: [usize; 24] = [
    0x2850, 0x0c18, 0x1048, 0x0e10, 0x12728, 0x0068, 0x0800, 0x0088, 0x1800, 0x04c0, 0x4000,
    0x0030, 0xe730, 0x0790, 0x0020, 0x01b0, 0x4800, 0x28800, 0x79800, 0x9000, 0x00a8, 0x0008,
    0x1ca0, 0x00e4,
];

const _: () = {
    let mut index = 0;
    while index < ABI_ALLOCATION_SIZES_26B123_M5.len() {
        let same = ABI_ALLOCATION_SIZES_26B123_M5[index] == ABI_ALLOCATION_SIZES_26A428_M5[index];
        assert!(same == (index != ALLOC_POLICY && index != ALLOC_STATUS_CONFIG));
        index += 1;
    }
};

/// The HW data of the 27.3 beta 1 firmware (26C5035r) is 26A428's with one u32 inserted at 0x2720
/// ([`M5_26C5035_HW_FORCED_IDLE_TIMEOUT`]): every later field moves by 4 (the kick-shared pointer
/// from 0x27dc to 0x27e0, the last moved word from 0x2846 to 0x284a), and the four zero bytes past
/// 0x284c fall off the end.
pub(crate) const M5_26C5035_HW_DATA_BANDS: &[LayoutBand] = &[
    band(0x0000, 0x2720, 0, Evidence::Inferred),
    band(0x2720, 0x284c, 4, Evidence::Inferred),
];

/// The 26C5035r HW data word for the time the GPU may take to reach a forced idle after a sleep
/// request, ms; 0 disables the wait. 26A428 and 26B123 HW data have no such word.
pub(crate) const M5_26C5035_HW_FORCED_IDLE_TIMEOUT: usize = 0x2720;

/// The forced-idle wait written to the HW data, in seconds (5000 ms).
pub(crate) const M5_GPU_TIMEOUT_SECONDS: u32 = 5;

/// The forced-idle word for a wait of `seconds`: seconds x 1000 ms, saturating to u32::MAX.
pub(crate) const fn m5_forced_idle_timeout_ms(seconds: u32) -> u32 {
    seconds.saturating_mul(1000)
}

/// The InitData layout of one M5 firmware build: its allocation size table, the packed clusters
/// derived from it, and how its HW data differs from the 26A428 encoding.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub(crate) struct M5Layout {
    /// The allocation size table.
    pub(crate) sizes: [usize; 24],
    /// The shared cluster (the HW data bundle).
    pub(crate) shared: SharedClusterLayout,
    /// The private cluster.
    pub(crate) private: PrivateClusterLayout,
    /// Moves the 26A428 HW data encoding to this build's offsets; empty where they are the same.
    pub(crate) hw_data_bands: &'static [LayoutBand],
    /// Words this build adds to HW data, at this build's offsets.
    pub(crate) hw_data_words: &'static [(usize, u32)],
}

impl M5Layout {
    const fn new(
        sizes: [usize; 24],
        hw_data_bands: &'static [LayoutBand],
        hw_data_words: &'static [(usize, u32)],
    ) -> Self {
        Self {
            sizes,
            shared: shared_cluster_layout(&sizes),
            private: private_cluster_layout(&sizes),
            hw_data_bands,
            hw_data_words,
        }
    }

    pub(crate) const fn policy_size(&self) -> usize {
        self.sizes[ALLOC_POLICY]
    }

    pub(crate) const fn status_config_size(&self) -> usize {
        self.sizes[ALLOC_STATUS_CONFIG]
    }

    /// The bundle up to its BRN table: HW data, the four views and the power policy.
    pub(crate) const fn shared_prefix_size(&self) -> usize {
        self.shared.brn_table
    }

    pub(crate) const fn bundle_view_offsets(&self) -> [usize; 5] {
        [
            self.shared.block_c18,
            self.shared.block_1048,
            self.shared.block_e10,
            self.shared.block_68,
            self.shared.block_800,
        ]
    }

    pub(crate) const fn bundle_view_extents(&self) -> [usize; 5] {
        [
            self.sizes[ALLOC_BLOCK_C18],
            self.sizes[ALLOC_BLOCK_1048],
            self.sizes[ALLOC_BLOCK_E10],
            self.sizes[ALLOC_BLOCK_68],
            self.sizes[ALLOC_BLOCK_800],
        ]
    }

    pub(crate) const fn private_status_a(&self) -> [usize; 2] {
        [
            self.private.roles[0].status_a,
            self.private.roles[1].status_a,
        ]
    }

    pub(crate) const fn private_state_grids(&self) -> [usize; 2] {
        [
            self.private.dm_ring_states[0],
            self.private.secondary_control_state - WORK_STATE_GRID_OFFSETS[CONTROL_CHANNEL_INDEX],
        ]
    }

    pub(crate) const fn status_config_in_status_b(&self) -> usize {
        self.private.status_config - self.private.status_b
    }

    pub(crate) const fn status_b_span(&self) -> usize {
        self.private.roles[0].status_a - self.private.status_b
    }

    /// Where this build's HW data holds the field the 26A428 encoding holds at `offset`.
    pub(crate) const fn hw_data_offset(&self, offset: usize) -> Option<usize> {
        if self.hw_data_bands.is_empty() {
            return Some(offset);
        }
        relocate_by_bands(self.hw_data_bands, offset)
    }
}

/// The 27.0 (26A428) M5 layout.
pub(crate) const M5_LAYOUT_26A428: M5Layout =
    M5Layout::new(ABI_ALLOCATION_SIZES_26A428_M5, &[], &[]);

/// The 27.2 (26B123) M5 layout.
pub(crate) const M5_LAYOUT_26B123: M5Layout =
    M5Layout::new(ABI_ALLOCATION_SIZES_26B123_M5, &[], &[]);

/// The 27.3 beta 1 (26C5035r) M5 layout.
pub(crate) const M5_LAYOUT_26C5035: M5Layout = M5Layout::new(
    ABI_ALLOCATION_SIZES_26B123_M5,
    M5_26C5035_HW_DATA_BANDS,
    &[(
        M5_26C5035_HW_FORCED_IDLE_TIMEOUT,
        m5_forced_idle_timeout_ms(M5_GPU_TIMEOUT_SECONDS),
    )],
);

const _: () = {
    // The bundle and the private cluster keep the sizes of their fixed windows.
    assert!(M5_LAYOUT_26B123.shared.total == M5_LAYOUT_26A428.shared.total);
    assert!(M5_LAYOUT_26B123.private.total == M5_LAYOUT_26A428.private.total);
    assert!(M5_LAYOUT_26C5035.shared.total == M5_LAYOUT_26A428.shared.total);
    assert!(M5_LAYOUT_26C5035.private.total == M5_LAYOUT_26A428.private.total);
    assert!(matches!(
        M5_LAYOUT_26C5035.hw_data_offset(M5_KICK_SHARED_POINTER),
        Some(0x27e0)
    ));
};

const _: () = {
    use super::super::variant::M5Layouts;
    // Every M5 build's policy map and status-config map fill the allocations of its size table,
    // and the policy starts where the encoders write its 26A428 form.
    let builds = [M5Layouts::V26A428, M5Layouts::V26B123, M5Layouts::V26C5035];
    let mut index = 0;
    while index < builds.len() {
        let profile = RootProfile::for_m5_layouts(builds[index]);
        let layout = match profile.m5_layout() {
            Some(layout) => layout,
            None => panic!("an M5 build without an M5 layout"),
        };
        assert!(m5_policy_size(builds[index]) == layout.policy_size());
        assert!(profile.m5_status_config().size == layout.status_config_size());
        assert!(layout.shared.policy == M5_SHARED_LAYOUT.policy);
        index += 1;
    }
};

pub(crate) const M5_SHARED_LAYOUT: SharedClusterLayout = M5_LAYOUT_26A428.shared;

pub(crate) const M5_PRIVATE_LAYOUT: PrivateClusterLayout = M5_LAYOUT_26A428.private;

pub(crate) const M5_SHARED_CLUSTER_SIZE: usize = M5_SHARED_LAYOUT.total;

pub(crate) const M5_PRIVATE_CLUSTER_SIZE: usize = M5_PRIVATE_LAYOUT.total;

pub(crate) const M5_HW_DATA_SIZE: usize = ABI_ALLOCATION_SIZES_26A428_M5[ALLOC_HW_DATA];

pub(crate) const M5_KICK_SHARED_SIZE: usize = 0x2000;
pub(crate) const M5_KICK_SHARED_POINTER: usize = 0x27dc;

pub(crate) fn set_m5_kick_shared(
    layout: &M5Layout,
    board: &Board,
    out: &mut [u8],
    address: u64,
) -> Result<(), InitdataError> {
    if out.len() != M5_HW_DATA_SIZE {
        return Err(InitdataError::BufferSize);
    }
    required_address(address)?;
    let end = address.checked_add(M5_KICK_SHARED_SIZE as u64 - 1)
        .ok_or(InitdataError::AddressOutOfRange)?;
    required_address(end)?;
    if address & (UAT_PAGE_SIZE as u64 - 1) != 0 {
        return Err(InitdataError::AddressOutOfRange);
    }
    let offset = layout
        .hw_data_offset(hw_offset(board, M5_KICK_SHARED_POINTER))
        .ok_or(InitdataError::BufferSize)?;
    put_u64(out, offset, address);
    Ok(())
}

pub(crate) const M5_POLICY_SIZE: usize = ABI_ALLOCATION_SIZES_26A428_M5[ALLOC_POLICY];

pub(crate) const M5_STATUS_CONFIG_SIZE: usize =
    ABI_ALLOCATION_SIZES_26A428_M5[ALLOC_STATUS_CONFIG];

pub(crate) const M5_REGION_C_ALLOCATION: usize =
    ABI_ALLOCATION_SIZES_26A428_M5[ALLOC_REGION_C];

pub(crate) const M5_AON_PTD_SIZE: usize = ABI_ALLOCATION_SIZES_26A428_M5[ALLOC_AON_PTD];

pub(crate) const M5_SHARED_PREFIX_SIZE: usize = M5_SHARED_LAYOUT.brn_table;

pub(crate) const M5_BUNDLE_VIEW_OFFSETS: [usize; 5] = [
    M5_SHARED_LAYOUT.block_c18,
    M5_SHARED_LAYOUT.block_1048,
    M5_SHARED_LAYOUT.block_e10,
    M5_SHARED_LAYOUT.block_68,
    M5_SHARED_LAYOUT.block_800,
];

pub(crate) const M5_BUNDLE_VIEW_EXTENTS: [usize; 5] = COMMON26_BUNDLE_VIEW_EXTENTS;

pub(crate) const M5_WORK_RING_BUNDLE_OFFSETS: [usize; WORK_CHANNEL_COUNT] =
    work_ring_offsets(&M5_SHARED_LAYOUT);

pub(crate) const M5_MAIN_BUNDLE_OFFSETS: [usize; 2] = M5_SHARED_LAYOUT.main_config;

pub(crate) const M5_CONTROL_RING_BUNDLE_OFFSETS: [usize; 2] =
    M5_SHARED_LAYOUT.control_ring;

pub(crate) const M5_PRIVATE_STATUS_A: [usize; 2] = [
    M5_PRIVATE_LAYOUT.roles[0].status_a,
    M5_PRIVATE_LAYOUT.roles[1].status_a,
];

pub(crate) const M5_PRIVATE_STATE_GRIDS: [usize; 2] = [
    M5_PRIVATE_LAYOUT.dm_ring_states[0],
    M5_PRIVATE_LAYOUT.secondary_control_state - WORK_STATE_GRID_OFFSETS[CONTROL_CHANNEL_INDEX],
];

pub(crate) const M5_STATUS_CONFIG_IN_STATUS_B: usize =
    M5_PRIVATE_LAYOUT.status_config - M5_PRIVATE_LAYOUT.status_b;

pub(crate) const M5_STATUS_B_SPAN: usize =
    M5_PRIVATE_LAYOUT.roles[0].status_a - M5_PRIVATE_LAYOUT.status_b;

pub(crate) const M5_RECOVERY_STATE: usize = 0x4ae0;
/// The firmware's progress word in the primary status B, beside the recovery state: the
/// firmware moves it as it works, and a reader that finds it changed since its previous read
/// counts the GPU as progressing.
pub(crate) const M5_PROGRESS: usize = 0x4b00;
pub(crate) const M5_HOST_RECOVERY: usize = 0x4af0;
pub(crate) const M5_RECOVERY_INFO: usize = 0x4298;
pub(crate) const M5_RECOVERY_SLOT_MASK: usize = 0x4ab8;

/// The rest of the M5 firmware's recovery record in the primary status B, beside the slot mask,
/// read while the firmware waits in recovery state 1:
///
/// - +0x4aa0: the number of busy slots the firmware walked;
/// - +0x4aa8: a word describing the slot the record names, or 0 without one;
/// - +0x4aac: the recovery reason (`recovery::cause`); 5 was read here from every recovery of a
///   ten-minute mixed client load on a J716s with the 27.3 beta 1 firmware;
/// - +0x4ab0: a u64 the reason's raiser leaves (for a page fault, its latched MMU fault status).
///
/// A record that reads all zero, slot mask included, is logged as none recorded. Only the reason
/// has been read from a running firmware; the other words and their meanings are
/// not yet confirmed from captured InitData.
pub(crate) const M5_RECOVERY_SLOTS_WALKED: usize = 0x4aa0;
pub(crate) const M5_RECOVERY_SLOT_WORD: usize = 0x4aa8;
pub(crate) const M5_RECOVERY_REASON: usize = 0x4aac;
pub(crate) const M5_RECOVERY_DETAIL: usize = 0x4ab0;

pub(crate) const M5_STATUS_CONFIG_LINK_WORD: usize = 0x774;

pub(crate) const M5_STATUS_CONFIG_LINK_PTR: usize = 0x778;

/// Fast host power-target words in the status config of the common-interface builds
/// (`RootProfile::is_common26()`, inside their unshifted `0x000..0x1dc` band): enable flag,
/// target in mW, and policy reason word.
pub(crate) const M5_STATUS_CONFIG_POWER_TARGET_ENABLE: usize = 0x128;
pub(crate) const M5_STATUS_CONFIG_POWER_TARGET_MW: usize = 0x12c;
pub(crate) const M5_STATUS_CONFIG_POWER_TARGET_REASON: usize = 0x144;

/// The same three words in the M5 Pro and Max (G17X) status config, 26A428 and 26B123 alike
/// (`M5_26B123_STATUS_CONFIG_BANDS` leaves `0x000..0x5dc` in place). That object holds 0x28
/// more bytes from about +0xec, so the block sits at +0x150; its +0x128 and +0x12c are other
/// words, and the macOS driver for these GPUs never touches +0x144.
pub(crate) const M5PRO_STATUS_CONFIG_POWER_TARGET_ENABLE: usize = 0x150;
pub(crate) const M5PRO_STATUS_CONFIG_POWER_TARGET_MW: usize = 0x154;
pub(crate) const M5PRO_STATUS_CONFIG_POWER_TARGET_REASON: usize = 0x16c;

/// Status-config offsets of the power-target enable, target and reason words of an M5 graph:
/// the common-interface layout when `common26`, else the M5 Pro/Max one.
pub(crate) const fn m5_power_target_words(common26: bool) -> [usize; 3] {
    if common26 {
        [
            M5_STATUS_CONFIG_POWER_TARGET_ENABLE,
            M5_STATUS_CONFIG_POWER_TARGET_MW,
            M5_STATUS_CONFIG_POWER_TARGET_REASON,
        ]
    } else {
        [
            M5PRO_STATUS_CONFIG_POWER_TARGET_ENABLE,
            M5PRO_STATUS_CONFIG_POWER_TARGET_MW,
            M5PRO_STATUS_CONFIG_POWER_TARGET_REASON,
        ]
    }
}

/// Submission-history period and slot count (two u64), its generation word and its per-slot
/// bytes in the status config, at 26A428 offsets.
pub(crate) const M5_STATUS_CONFIG_HISTORY: usize = 0x73c;
pub(crate) const M5_STATUS_CONFIG_HISTORY_GENERATION: usize = 0x74c;
pub(crate) const M5_STATUS_CONFIG_HISTORY_SLOTS: usize = 0x750;

/// Where one firmware build keeps the status-config fields the driver knows by their 26A428
/// offsets.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub(crate) struct M5StatusConfigMap {
    /// Allocation size (entry 13 of the build's allocation size table).
    pub(crate) size: usize,
    /// 26A428 offset -> this build's offset; empty for 26A428 itself.
    pub(crate) bands: &'static [LayoutBand],
    /// Words this build has and 26A428 does not, at this build's offsets.
    pub(crate) inserted: &'static [(usize, u32)],
}

impl M5StatusConfigMap {
    /// This build's offset of the 26A428 status-config offset `offset`.
    pub(crate) const fn relocate(&self, offset: usize) -> Option<usize> {
        if !self.bands.is_empty() {
            return relocate_by_bands(self.bands, offset);
        }
        if offset < self.size {
            Some(offset)
        } else {
            None
        }
    }
}

pub(crate) const M5_26A428_STATUS_CONFIG: M5StatusConfigMap = M5StatusConfigMap {
    size: M5_STATUS_CONFIG_SIZE,
    bands: &[],
    inserted: &[],
};

pub(crate) const M5_26B123_STATUS_CONFIG: M5StatusConfigMap = M5StatusConfigMap {
    size: M5_26B123_STATUS_CONFIG_SIZE,
    bands: M5_26B123_STATUS_CONFIG_BANDS,
    inserted: M5_26B123_STATUS_CONFIG_INSERTED,
};

pub(crate) const M5_HW_DATA_INSERT: usize = 0x267c;

pub(crate) const M5_HW_DATA_INSERT_LEN: usize = 8;

/// The HW data word that bounds how long the GPU may take to pause scheduling, us. The M5
/// encoding holds the inherited fixed word (150) there: [`COMMON26_HW_FIXED_WORD_OFFSET`] moved
/// by the M5 insert. Measured on a J716s under a ten-minute mixed client load: with 150 here, three
/// GPU recoveries occurred, all with firmware reason 5 (a scheduling pause that timed out); with
/// 2000 here, the same load produced none. One run each. This is the M5 Pro's offset; a board
/// without the insert has the word eight bytes lower ([`hw_offset`]).
pub(crate) const M5_HW_PAUSE_TIMEOUT_US: usize = 0x271c;

const _: () = assert!(
    M5_HW_DATA_INSERT < COMMON26_HW_FIXED_WORD_OFFSET
        && COMMON26_HW_FIXED_WORD_OFFSET + M5_HW_DATA_INSERT_LEN == M5_HW_PAUSE_TIMEOUT_US
);

/// The common 26A428 private cluster (J873, J813): status config 0x6d0 bytes, the secondary
/// root's second extra 0x60.
pub(crate) const COMMON26_PRIVATE_LAYOUT: PrivateClusterLayout =
    private_cluster_layout(&ABI_ALLOCATION_SIZES_26A428);

pub(crate) const COMMON26_POLICY_SIZE: usize = ABI_ALLOCATION_SIZES_26A428[ALLOC_POLICY];

const COMMON26_STATUS_CONFIG_SIZE: usize = ABI_ALLOCATION_SIZES_26A428[ALLOC_STATUS_CONFIG];

const COMMON26_STATUS_CONFIG_IN_STATUS_B: usize =
    COMMON26_PRIVATE_LAYOUT.status_config - COMMON26_PRIVATE_LAYOUT.status_b;

const COMMON26_STATUS_B_SPAN: usize =
    COMMON26_PRIVATE_LAYOUT.roles[0].status_a - COMMON26_PRIVATE_LAYOUT.status_b;

/// Status config +0x6c4 = 1 and +0x6c8 = the FW VA of status B +0xe71c.
const COMMON26_STATUS_CONFIG_LINK_WORD: usize = 0x6c4;
const COMMON26_STATUS_CONFIG_LINK_PTR: usize = 0x6c8;

/// The policy block's FW VA of the private-cluster policy state (25G76 +0x3c98).
const COMMON26_POLICY_STATE_PTR: usize = 0x3d30;
/// The policy block's FW VA of the AON PTD (25G76 +0x6460).
const COMMON26_POLICY_AON_PTD_PTR: usize = 0x64d8;
/// The policy block's boot mach_absolute_time (25G76 +0x651c).
const COMMON26_POLICY_BOOT_TIMESTAMP: usize = 0x6c14;

/// The 25G76 policy block (relative to the block) in the common 26A428 one, by the kext's
/// initPowerAndPerformanceData stores (the G18 backend's G18G_26A428_POLICY_BANDS). 26A428
/// inserts 0x680 bytes between the AON PTD pointer and the boot timestamp; the 25G76 words
/// there have no place.
pub(crate) const COMMON26_POLICY_BANDS: &[LayoutBand] = &[
    band(0x0000, 0x009c, 0, Evidence::ProducerChecked),
    band(0x00a0, 0x0200, 0x10, Evidence::ProducerChecked),
    band(0x09b8, 0x295c, 0x10, Evidence::ProducerChecked),
    band(0x2960, 0x29c1, 0x29, Evidence::ProducerChecked),
    band(0x2a01, 0x2a05, 0x8d, Evidence::ProducerChecked),
    band(0x2a08, 0x2e5c, 0x90, Evidence::ProducerChecked),
    band(0x2e6c, 0x2e70, 0x9c, Evidence::ProducerChecked),
    band(0x2e78, 0x2e7c, 0x74, Evidence::Inferred),
    band(0x2f37, 0x2f43, -0x2b, Evidence::ProducerChecked),
    band(0x2f43, 0x2f53, 0x71, Evidence::ProducerChecked),
    band(0x2f58, 0x3260, 0x70, Evidence::ProducerChecked),
    band(0x3c98, 0x3cac, 0x98, Evidence::ProducerChecked),
    band(0x5cac, 0x5cb4, 0x98, Evidence::ProducerChecked),
    band(0x63a4, 0x63f4, 0xa0, Evidence::ProducerChecked),
    band(0x6458, 0x645c, 0x78, Evidence::ProducerChecked),
    band(0x6460, 0x6468, 0x78, Evidence::ProducerChecked),
    band(0x651c, 0x66a8, 0x6f8, Evidence::ProducerChecked),
    band(0x6a18, 0x6a1c, 0x710, Evidence::ProducerChecked),
];

/// Policy fields the common 26A428 interface added: macOS sets them on J873 where the
/// relocated 25G76 words leave zeros. +0x64e0 is the AON row tag (RT0g, set from the board).
const COMMON26_POLICY_NEW_WORDS: [(usize, u32); 10] = [
    (0x009c, 1), (0x00a0, 1), (0x00a4, 1), (0x00a8, 1),
    (0x0104, COMMON26_PERF_SCALE_VALUE), (0x0b4c, 1),
    (0x2a88, 0x7148_0000), (0x2a90, 0x0064_0000), (0x30b0, 0x42c8_0000),
    (0x6520, 1),
];

/// Status-config fields the common 26A428 interface added, as macOS sets them on J873:
/// +0x1dc/+0x1e0 after the secondary power-control inputs, +0x4e8 the two table enables.
const COMMON26_STATUS_CONFIG_NEW_WORDS: [(usize, u32); 3] =
    [(0x1dc, 1), (0x1e0, 29000), (0x4e8, 0x0001_0001)];

/// Region-C fields the common 26A428 interface added, as macOS sets them on J873 (+0x38 is
/// the new feature bit; the M5 Pro's region C carries +0x9dc and +0xe0c at +0x9e0 and
/// +0x1c30).
const COMMON26_REGION_C_NEW_WORDS: [(usize, u32); 4] =
    [(0x038, 1), (0x9b0, 0x200), (0x9dc, 50), (0xe0c, 250)];

/// The InitData layout a board's firmware build reads.
pub(crate) struct Graph {
    /// The root, main-config and channel-table encodings.
    pub(crate) profile: RootProfile,
    pub(crate) private: PrivateClusterLayout,
    pub(crate) shared: SharedClusterLayout,
    pub(crate) policy_size: usize,
    /// The five shared blocks main +0x254 points at.
    pub(crate) bundle_view_offsets: [usize; 5],
    pub(crate) bundle_view_extents: [usize; 5],
    pub(crate) work_ring_offsets: [usize; WORK_CHANNEL_COUNT],
    /// Each role's channel-state grid in the private cluster.
    pub(crate) state_grids: [usize; 2],
    /// Region C's power-assert tally.
    pub(crate) power_assert_tally: usize,
    /// Region C's allocation in the build's table: the encoders leave everything past it zero.
    pub(crate) region_c_size: usize,
    /// Whether the build allocates the AON block the policy names. Without it the policy's AON
    /// pointer and row tag stay zero, as on the J700's 25G83 build.
    pub(crate) aon_ptd: bool,
}

const fn state_grids(layout: &PrivateClusterLayout) -> [usize; 2] {
    [
        layout.dm_ring_states[0],
        layout.secondary_control_state - WORK_STATE_GRID_OFFSETS[CONTROL_CHANNEL_INDEX],
    ]
}

/// The M5 Pro's 26A428 build (J714, J716c, J775D).
pub(crate) const M5_GRAPH: Graph = Graph {
    profile: RootProfile::J714G17S26A428,
    private: M5_PRIVATE_LAYOUT,
    shared: M5_SHARED_LAYOUT,
    policy_size: M5_POLICY_SIZE,
    bundle_view_offsets: M5_BUNDLE_VIEW_OFFSETS,
    bundle_view_extents: M5_BUNDLE_VIEW_EXTENTS,
    work_ring_offsets: M5_WORK_RING_BUNDLE_OFFSETS,
    state_grids: M5_PRIVATE_STATE_GRIDS,
    power_assert_tally: super::power::POWER_ASSERT_TALLY,
    region_c_size: ABI_ALLOCATION_SIZES_26A428_M5[ALLOC_REGION_C],
    aon_ptd: true,
};

/// Select the M5 Pro/Max/Ultra graph from the identified firmware build.
pub(crate) const fn m5_graph(layouts: M5Layouts) -> &'static Graph {
    match layouts {
        M5Layouts::V26A428 => &M5_GRAPH,
        M5Layouts::V26B123 => &M5_GRAPH_26B123,
        M5Layouts::V26C5035 => &M5_GRAPH_26C5035,
    }
}

const fn graph_for_m5_layout(layouts: M5Layouts, layout: &M5Layout) -> Graph {
    Graph {
        profile: RootProfile::for_m5_layouts(layouts),
        private: layout.private,
        shared: layout.shared,
        policy_size: layout.policy_size(),
        bundle_view_offsets: layout.bundle_view_offsets(),
        bundle_view_extents: layout.bundle_view_extents(),
        work_ring_offsets: work_ring_offsets(&layout.shared),
        state_grids: layout.private_state_grids(),
        power_assert_tally: super::power::POWER_ASSERT_TALLY,
        region_c_size: layout.sizes[ALLOC_REGION_C],
        aon_ptd: true,
    }
}

pub(crate) const M5_GRAPH_26B123: Graph =
    graph_for_m5_layout(M5Layouts::V26B123, &M5_LAYOUT_26B123);

pub(crate) const M5_GRAPH_26C5035: Graph =
    graph_for_m5_layout(M5Layouts::V26C5035, &M5_LAYOUT_26C5035);

/// The common 26A428 build (J873's interface; the J813).
pub(crate) const COMMON26_GRAPH: Graph = Graph {
    profile: RootProfile::J873G18G26A428,
    private: COMMON26_PRIVATE_LAYOUT,
    shared: COMMON26_SHARED_LAYOUT,
    policy_size: COMMON26_POLICY_SIZE,
    bundle_view_offsets: COMMON26_BUNDLE_VIEW_OFFSETS,
    bundle_view_extents: COMMON26_BUNDLE_VIEW_EXTENTS,
    work_ring_offsets: COMMON26_WORK_RING_BUNDLE_OFFSETS,
    state_grids: state_grids(&COMMON26_PRIVATE_LAYOUT),
    // The M5 Pro's tally sits in the block its region C moves from common +0xe10 to +0x1c34.
    power_assert_tally: super::power::POWER_ASSERT_TALLY - 0x1c34 + 0xe10,
    region_c_size: ABI_ALLOCATION_SIZES_26A428[ALLOC_REGION_C],
    aon_ptd: true,
};

const _: () = {
    assert!(M5_GRAPH.state_grids[0] == M5_PRIVATE_STATE_GRIDS[0]);
    assert!(M5_GRAPH.state_grids[1] == state_grids(&M5_PRIVATE_LAYOUT)[1]);
    assert!(COMMON26_PRIVATE_LAYOUT.total == 0x178000);
    assert!(COMMON26_STATUS_CONFIG_IN_STATUS_B + COMMON26_STATUS_CONFIG_SIZE
        <= COMMON26_STATUS_B_SPAN);
};

// --- The common interface of macOS 27.2 (26B123, RTKit 3514.41.1) -------------------------------
//
// Against 26A428, the same changes as the J873's G18G build of this release:
//
// - Both roles expect the InitData root version word with bit 45 set.
// - The policy grows by 0x60 (0x7168 -> 0x71c8 for G17G; 0x7800 -> 0x7860 in the common table)
//   and the status config by 8 (0x6d0 -> 0x6d8); the other 22 allocations keep their sizes.
// - Policy and status-config fields move as the bands below describe. The new words carry a new
//   accelerator power-controller field (accel +0x1122c), which the generic power and performance
//   setup sets to 5000 and the G17G one leaves alone.
// - Every other InitData object keeps its field offsets.

/// FW_PROVEN 26B123: u16 {0x04c0, 0x83a0, 0x6339, 0x0c8b}.
pub(crate) const COMMON26B123_INITDATA_VERSION_WORD: u64 = 0x0c8b_6339_83a0_04c0;

/// The common 26A428 table with the 26B123 policy and status config.
pub(crate) const ABI_ALLOCATION_SIZES_26B123: [usize; 24] = [
    0x2848, 0x0c18, 0x1048, 0x0e10, 0x7860, 0x0068, 0x0800, 0x0088, 0x1800, 0x04c0, 0x4000, 0x0030,
    0xe730, 0x06d8, 0x0020, 0x01b0, 0x4800, 0x28800, 0x79800, 0x9000, 0x0060, 0x0008, 0x0e80, 0x00e4,
];

/// Everything after the policy in the shared cluster moves by 0x80 (64-byte packing); the page
/// total is unchanged.
pub(crate) const COMMON26B123_SHARED_LAYOUT: SharedClusterLayout =
    shared_cluster_layout(&ABI_ALLOCATION_SIZES_26B123);
/// 0x6d8 packs to the 0x700 that 0x6d0 took: the private cluster is the 26A428 one.
pub(crate) const COMMON26B123_PRIVATE_LAYOUT: PrivateClusterLayout =
    private_cluster_layout(&ABI_ALLOCATION_SIZES_26B123);

pub(crate) const COMMON26B123_BUNDLE_VIEW_OFFSETS: [usize; 5] = [
    COMMON26B123_SHARED_LAYOUT.block_c18,
    COMMON26B123_SHARED_LAYOUT.block_1048,
    COMMON26B123_SHARED_LAYOUT.block_e10,
    COMMON26B123_SHARED_LAYOUT.block_68,
    COMMON26B123_SHARED_LAYOUT.block_800,
];

pub(crate) const COMMON26B123_WORK_RING_BUNDLE_OFFSETS: [usize; WORK_CHANNEL_COUNT] =
    work_ring_offsets(&COMMON26B123_SHARED_LAYOUT);

/// Policy 26A428 -> 26B123.
///
/// - +0x2f08 stays; the accelerator's power-controller words at +0x2f0c..+0x2f17 move by 0x10
///   and the new field is the u32 at +0x2f28.
/// - +0x2f18..+0x2fb3 holds nothing the host writes in either build.
/// - From +0x2fb4 to the last 26A428 store (+0x6d98, u64) everything moves by 0x18, among them
///   the policy state pointer, the AON PTD pointer and the boot timestamp. The host writes
///   nothing past +0x6da0.
const COMMON26B123_POLICY_BANDS: &[LayoutBand] = &[
    band(0x0000, 0x2f0c, 0, Evidence::ProducerChecked),
    band(0x2f0c, 0x2f18, 0x10, Evidence::ProducerChecked),
    band(0x2fb4, 0x6da0, 0x18, Evidence::ProducerChecked),
];
const COMMON26B123_POLICY_NEW_WORDS: &[(usize, u32)] = &[(0x2f28, 5000)];

/// Status config 26A428 -> 26B123: +0x59c..+0x5b3 move by 4 and +0x5b4 to the end by 8 (the
/// link word and pointer among them). The new +0x59c stays zero (only the zeroing of
/// +0x590..+0x59f covers it); +0x5b8 is the new accelerator field.
const COMMON26B123_STATUS_CONFIG_BANDS: &[LayoutBand] = &[
    band(0x000, 0x59c, 0, Evidence::ProducerChecked),
    band(0x59c, 0x5b4, 4, Evidence::ProducerChecked),
    band(0x5b4, 0x6d0, 8, Evidence::ProducerChecked),
];
const COMMON26B123_STATUS_CONFIG_NEW_WORDS: &[(usize, u32)] = &[(0x5b8, 5000)];

/// How a later build moves the blocks the 26A428 encoders produce.
pub(crate) struct Common26Relayout {
    policy_bands: &'static [LayoutBand],
    policy_new_words: &'static [(usize, u32)],
    status_config_bands: &'static [LayoutBand],
    status_config_new_words: &'static [(usize, u32)],
}

/// The layouts of one common-interface build.
pub(crate) struct Common26Layouts {
    pub(crate) shared: SharedClusterLayout,
    pub(crate) private: PrivateClusterLayout,
    pub(crate) policy_size: usize,
    pub(crate) status_config_size: usize,
    /// None for 26A428, which the encoders produce directly.
    relayout: Option<Common26Relayout>,
}

pub(crate) const COMMON26_LAYOUTS: Common26Layouts = Common26Layouts {
    shared: COMMON26_SHARED_LAYOUT,
    private: COMMON26_PRIVATE_LAYOUT,
    policy_size: COMMON26_POLICY_SIZE,
    status_config_size: COMMON26_STATUS_CONFIG_SIZE,
    relayout: None,
};

pub(crate) const COMMON26B123_LAYOUTS: Common26Layouts = Common26Layouts {
    shared: COMMON26B123_SHARED_LAYOUT,
    private: COMMON26B123_PRIVATE_LAYOUT,
    policy_size: ABI_ALLOCATION_SIZES_26B123[ALLOC_POLICY],
    status_config_size: ABI_ALLOCATION_SIZES_26B123[ALLOC_STATUS_CONFIG],
    relayout: Some(Common26Relayout {
        policy_bands: COMMON26B123_POLICY_BANDS,
        policy_new_words: COMMON26B123_POLICY_NEW_WORDS,
        status_config_bands: COMMON26B123_STATUS_CONFIG_BANDS,
        status_config_new_words: COMMON26B123_STATUS_CONFIG_NEW_WORDS,
    }),
};

/// The A18 Pro's (G17P) 26B123 allocation table: the common 26B123 table with a 0xe60 region C
/// (0xe80 in the common one) and no AON PTD allocation, so 23 entries. The 25G83 G17P build
/// differs from the J813's 25G76 one in the same two places (region C 0xe58 against 0xe78, no AON
/// PTD). Every other entry, and so both clusters' layouts, is the common table's. Like the J813's
/// G17G build, the G17P build sizes its policy at 0x71c8; the driver keeps the common table's
/// 0x7860 there, the extent the J813 runs on 27.2.
pub(crate) const ABI_ALLOCATION_SIZES_26B123_G17P: [usize; 23] = [
    0x2848, 0x0c18, 0x1048, 0x0e10, 0x7860, 0x0068, 0x0800, 0x0088, 0x1800, 0x04c0, 0x4000, 0x0030,
    0xe730, 0x06d8, 0x0020, 0x01b0, 0x4800, 0x28800, 0x79800, 0x9000, 0x0060, 0x0008, 0x0e60,
];

const _: () = {
    let mut index = 0;
    while index < ABI_ALLOCATION_SIZES_26B123_G17P.len() {
        assert!(
            index == ALLOC_REGION_C
                || ABI_ALLOCATION_SIZES_26B123_G17P[index] == ABI_ALLOCATION_SIZES_26B123[index]
        );
        index += 1;
    }
    assert!(ABI_ALLOCATION_SIZES_26B123_G17P.len() == ALLOC_AON_PTD);
};

/// The A18 Pro's build of the common 26B123 interface: the common layouts under its own root
/// profile, with its own region C extent and no AON PTD.
pub(crate) const COMMON26B123_G17P_GRAPH: Graph = Graph {
    profile: RootProfile::J700G17P26B123,
    region_c_size: ABI_ALLOCATION_SIZES_26B123_G17P[ALLOC_REGION_C],
    aon_ptd: ABI_ALLOCATION_SIZES_26B123_G17P.len() > ALLOC_AON_PTD,
    ..COMMON26B123_GRAPH
};

/// The common 26B123 build (macOS 27.2; the J813).
pub(crate) const COMMON26B123_GRAPH: Graph = Graph {
    profile: RootProfile::J873G18G26B123,
    private: COMMON26B123_PRIVATE_LAYOUT,
    shared: COMMON26B123_SHARED_LAYOUT,
    policy_size: COMMON26B123_LAYOUTS.policy_size,
    bundle_view_offsets: COMMON26B123_BUNDLE_VIEW_OFFSETS,
    bundle_view_extents: COMMON26_BUNDLE_VIEW_EXTENTS,
    work_ring_offsets: COMMON26B123_WORK_RING_BUNDLE_OFFSETS,
    state_grids: state_grids(&COMMON26B123_PRIVATE_LAYOUT),
    power_assert_tally: COMMON26_GRAPH.power_assert_tally,
    region_c_size: ABI_ALLOCATION_SIZES_26B123[ALLOC_REGION_C],
    aon_ptd: true,
};

const _: () = {
    let (old, new) = (COMMON26_SHARED_LAYOUT, COMMON26B123_SHARED_LAYOUT);
    assert!(new.total == old.total && new.policy == old.policy);
    assert!(new.block_68 == old.block_68 + 0x80 && new.main_config[0] == old.main_config[0] + 0x80);
    assert!(COMMON26B123_PRIVATE_LAYOUT.total == COMMON26_PRIVATE_LAYOUT.total);
    assert!(COMMON26B123_PRIVATE_LAYOUT.status_config == COMMON26_PRIVATE_LAYOUT.status_config);
    assert!(COMMON26B123_PRIVATE_LAYOUT.roles[0].status_a == COMMON26_PRIVATE_LAYOUT.roles[0].status_a);
    assert!(COMMON26B123_PRIVATE_LAYOUT.policy_state == COMMON26_PRIVATE_LAYOUT.policy_state);
    assert!(COMMON26_STATUS_CONFIG_IN_STATUS_B + COMMON26B123_LAYOUTS.status_config_size
        <= COMMON26_STATUS_B_SPAN);
    assert!(bands_fit(COMMON26B123_POLICY_BANDS, COMMON26_POLICY_SIZE,
                      COMMON26B123_LAYOUTS.policy_size));
    assert!(bands_fit(COMMON26B123_STATUS_CONFIG_BANDS, COMMON26_STATUS_CONFIG_SIZE,
                      COMMON26B123_LAYOUTS.status_config_size));
};

/// Whether `bands` are ascending, move no byte down, keep their order once moved and land
/// inside `new_size`, so [`relayout_by_bands`] can move them in place.
const fn bands_fit(bands: &[LayoutBand], old_size: usize, new_size: usize) -> bool {
    let mut index = 0;
    while index < bands.len() {
        let band = bands[index];
        if band.delta < 0 || band.start >= band.end || band.end > old_size
            || band.end + band.delta as usize > new_size {
            return false;
        }
        if index > 0 {
            let previous = bands[index - 1];
            if previous.end > band.start
                || previous.end + previous.delta as usize > band.start + band.delta as usize {
                return false;
            }
        }
        index += 1;
    }
    true
}

/// Move a block encoded in the 26A428 layout (the first `old_size` bytes of `out`) to the layout
/// `bands` describe, in place, and zero what the bands leave behind. A nonzero byte no band
/// carries has no place in the new layout and is refused.
fn relayout_by_bands(bands: &[LayoutBand], old_size: usize, out: &mut [u8])
    -> Result<(), InitdataError> {
    let old = out.get(..old_size).ok_or(InitdataError::BufferSize)?;
    if old.iter().enumerate().any(|(offset, byte)| {
        *byte != 0 && relocate_by_bands(bands, offset).is_none()
    }) {
        return Err(InitdataError::InterfaceMismatch);
    }
    for band in bands.iter().rev() {
        let delta = band.delta as usize;
        if delta == 0 {
            continue;
        }
        let target = band.start + delta;
        if target + (band.end - band.start) > out.len() {
            return Err(InitdataError::BufferSize);
        }
        out.copy_within(band.start..band.end, target);
        out[band.start..band.end.min(target)].fill(0);
    }
    Ok(())
}

/// Bring a block the 26A428 encoder produced to the build's layout and set the words the build
/// added.
fn relayout_common26(
    bands: &[LayoutBand],
    new_words: &[(usize, u32)],
    old_size: usize,
    out: &mut [u8],
) -> Result<(), InitdataError> {
    relayout_by_bands(bands, old_size, out)?;
    for &(offset, value) in new_words {
        put_u32(out, offset, value);
    }
    Ok(())
}

impl Graph {
    pub(crate) fn is_common26(&self) -> bool {
        self.profile.is_common26()
    }
}

/// Encode the common primary status-B span: status B, status config and the gap to status A. The
/// status config carries the board's 25G76 words relocated, the fields 26A428 added and its new
/// cross-link to status B, moved to the layout of the build `layouts` describes.
fn encode_common26_primary_status_b(
    layouts: &Common26Layouts,
    fwctl_state: u64,
    fwctl_ring: u64,
    status_b: u64,
    out: &mut [u8],
) -> Result<(), InitdataError> {
    if out.len() != COMMON26_STATUS_B_SPAN {
        return Err(InitdataError::BufferSize);
    }
    required_address(fwctl_state)?;
    required_address(fwctl_ring)?;
    required_address(status_b)?;
    let config = COMMON26_STATUS_CONFIG_IN_STATUS_B;
    // Where the build keeps the status config's half of the cross-link.
    let link_word = match &layouts.relayout {
        Some(relayout) => relocate_by_bands(relayout.status_config_bands,
                                            COMMON26_STATUS_CONFIG_LINK_WORD)
            .ok_or(InitdataError::InterfaceMismatch)?,
        None => COMMON26_STATUS_CONFIG_LINK_WORD,
    };
    out.fill(0);
    encode_status_block(&mut out[..STATUS_BLOCK_SIZE])?;
    put_u64(out, COMMON26_STATUS_B_FWCTL_STATE, fwctl_state);
    put_u64(out, COMMON26_STATUS_B_FWCTL_RING, fwctl_ring);
    put_u32(out, COMMON26_STATUS_B_CONFIG_HEADER, 1);
    put_u32(out, COMMON26_STATUS_B_LINK_WORD, 0);
    put_u64(out, COMMON26_STATUS_B_LINK_PTR, status_b + (config + link_word) as u64);
    // The 26A428 encoding fills the first COMMON26_STATUS_CONFIG_SIZE bytes; a later build's
    // layout is made from it below.
    let status_config = out.get_mut(config..config + layouts.status_config_size)
        .ok_or(InitdataError::BufferSize)?;
    write_relocated_words(M5_25G76_STATUS_CONFIG_WORDS, 0, COMMON26_STATUS_CONFIG_BANDS,
                          status_config)?;
    for (offset, value) in COMMON26_STATUS_CONFIG_NEW_WORDS {
        put_u32(status_config, offset, value);
    }
    // 26A428 moved the last of the six 25G76 words at +0x588..+0x59c to the second place:
    // on J873 +0x59c..+0x5b8 read 1, 700, 12, 5000, 2000, 5000, 0, 0, where the bands carry
    // the board's six words to +0x5a4.
    let words: [u32; 6] = core::array::from_fn(|index| {
        let at = 0x5a4 + index * 4;
        u32::from_le_bytes(status_config[at..at + 4].try_into().unwrap_or([0; 4]))
    });
    for (index, value) in [words[0], words[5], words[1], words[2], words[3], words[4], 0, 0]
        .into_iter().enumerate() {
        put_u32(status_config, 0x59c + index * 4, value);
    }
    // The two 16x16 tables 26A428 copies in at +0x1e8 and +0x3e8 (the 25G76 words have none):
    // zero first row and column, linear elsewhere, as on J873.
    for row in 0..16 {
        for col in 0..16 {
            let active = row != 0 && col != 0;
            put_u16(status_config, 0x1e8 + 2 * (row * 16 + col),
                    if active { (col * 0x1000 - 1) as u16 } else { 0 });
            status_config[0x3e8 + row * 16 + col] = if active { (col * 0x10 - 1) as u8 } else { 0 };
        }
    }
    put_u32(status_config, COMMON26_STATUS_CONFIG_LINK_WORD, 1);
    put_u64(status_config, COMMON26_STATUS_CONFIG_LINK_PTR,
            status_b + COMMON26_STATUS_B_LINK_WORD as u64);
    if let Some(relayout) = &layouts.relayout {
        relayout_common26(relayout.status_config_bands, relayout.status_config_new_words,
                          COMMON26_STATUS_CONFIG_SIZE, status_config)?;
    }
    Ok(())
}

/// Encode the private cluster of the common build `profile` mapped at `private_base`: the
/// status-B span, both status A blocks, the secondary root's 0x60 object and one opening-producer
/// entry per control channel.
pub(crate) fn encode_common26_private_cluster(
    profile: RootProfile,
    private_base: u64,
    fwctl_state: u64,
    out: &mut [u8],
) -> Result<(), InitdataError> {
    let layouts = profile.common26_layouts().ok_or(InitdataError::InterfaceMismatch)?;
    let layout = layouts.private;
    if out.len() != layout.total {
        return Err(InitdataError::BufferSize);
    }
    required_address(private_base)?;
    let private_end = private_base
        .checked_add(layout.total as u64)
        .ok_or(InitdataError::AddressOutOfRange)?;
    required_address(private_end - 1)?;
    required_address(fwctl_state)?;
    let fwctl_ring = fwctl_state
        .checked_add(COMMON26_FWCTL_RING_OFFSET as u64)
        .ok_or(InitdataError::AddressOutOfRange)?;
    required_address(fwctl_ring)?;
    if fwctl_state < private_end && private_base < fwctl_ring + CONTROL_RECORD_SIZE as u64 {
        return Err(InitdataError::PairAliasedObject);
    }
    out.fill(0);
    let status_b = layout.status_b;
    let status_a = layout.roles[0].status_a;
    encode_common26_primary_status_b(layouts, fwctl_state, fwctl_ring,
                                     private_base + status_b as u64,
                                     &mut out[status_b..status_a])?;
    for role in layout.roles {
        encode_status_block(&mut out[role.status_a..role.status_a + STATUS_BLOCK_SIZE])?;
    }
    let extra = layout.secondary_extra_1;
    encode_secondary_root_extra_1_for_profile(profile,
        &mut out[extra..extra + STATUS_BLOCK_SIZE])?;
    put_u32(out, layout.control_state + CHANNEL_STATE_PRODUCER * CHANNEL_STATE_SPACING,
            CONTROL_OPENING_PRIMARY_PRODUCER);
    put_u32(out, layout.secondary_control_state + CHANNEL_STATE_PRODUCER * CHANNEL_STATE_SPACING,
            CONTROL_OPENING_SECONDARY_PRODUCER);
    Ok(())
}

/// Encode the six common blocks after the HW data (0xc18, 0x1048, 0xe10, perf/policy, 0x68,
/// 0x800): the board's 25G76 policy words relocated, the fields 26A428 added and the owned
/// pointers, in the layout of the board's build. Preserves the HW data and everything from the
/// BRN table on.
pub(crate) fn encode_common26_bundle_policy(
    board: &Board,
    bindings: M5PolicyBindings,
    out: &mut [u8],
) -> Result<(), InitdataError> {
    let layouts = board.graph.profile.common26_layouts()
        .ok_or(InitdataError::InterfaceMismatch)?;
    let layout = layouts.shared;
    if out.len() < layout.brn_table {
        return Err(InitdataError::BufferSize);
    }
    required_address(bindings.state)?;
    let state_end = bindings.state.checked_add(STATUS_BLOCK_SIZE as u64)
        .ok_or(InitdataError::AddressOutOfRange)?;
    required_address(state_end - 1)?;
    if board.graph.aon_ptd {
        required_address(bindings.aon_ptd)?;
        let aon_end = bindings.aon_ptd.checked_add(M5_AON_PTD_SIZE as u64)
            .ok_or(InitdataError::AddressOutOfRange)?;
        required_address(aon_end - 1)?;
        if bindings.state < aon_end && bindings.aon_ptd < state_end {
            return Err(InitdataError::PairAliasedObject);
        }
    } else if bindings.aon_ptd != 0 {
        return Err(InitdataError::InterfaceMismatch);
    }
    out[layout.block_c18..layout.brn_table].fill(0);
    let m5 = M5_25G76_SHARED_LAYOUT;
    let m5_policy_end = m5.policy + ABI_ALLOCATION_SIZES_25G76[ALLOC_POLICY];
    for &(offset, value) in M5_25G76_POLICY_WORDS {
        if (m5.block_1048..m5.block_e10).contains(&offset) {
            put_u32(out, layout.block_1048 + (offset - m5.block_1048), value);
        } else if !(m5.policy..m5_policy_end).contains(&offset) {
            return Err(InitdataError::BufferSize);
        }
    }
    // The 26A428 encoding fills the first COMMON26_POLICY_SIZE bytes; a later build's layout is
    // made from it below.
    let policy = out.get_mut(layout.policy..layout.policy + layouts.policy_size)
        .ok_or(InitdataError::BufferSize)?;
    for &(offset, value) in M5_25G76_POLICY_WORDS {
        if (m5.policy..m5_policy_end).contains(&offset) {
            write_relocated_words(&[(offset, value)], m5.policy, COMMON26_POLICY_BANDS, policy)?;
        }
    }
    // The 25G76 block's 512 x 0x7fff u16 table at +0x1c97 moves with its band.
    for index in 0..512 {
        for (byte_index, byte) in 0x7fffu16.to_le_bytes().into_iter().enumerate() {
            let source = 0x1c97 + index * 2 + byte_index;
            let target = relocate_by_bands(COMMON26_POLICY_BANDS, source)
                .ok_or(InitdataError::BufferSize)?;
            *policy.get_mut(target).ok_or(InitdataError::BufferSize)? = byte;
        }
    }
    for (offset, value) in COMMON26_POLICY_NEW_WORDS {
        put_u32(policy, offset, value);
    }
    // The AON row the policy names: the board's first record (RT0g on J813 and J873). A build
    // without the AON PTD names none.
    if board.graph.aon_ptd {
        let record = board.aon_records.first().ok_or(InitdataError::BufferSize)?;
        put_u32(policy, 0x64e0, record[0]);
    }
    for &(offset, value) in board.policy_words {
        if offset + 4 > COMMON26_POLICY_SIZE {
            return Err(InitdataError::BufferSize);
        }
        put_u32(policy, offset, value);
    }
    put_u64(policy, COMMON26_POLICY_STATE_PTR, bindings.state);
    put_u64(policy, COMMON26_POLICY_AON_PTD_PTR, bindings.aon_ptd);
    put_u64(policy, COMMON26_POLICY_BOOT_TIMESTAMP, bindings.boot_timestamp);
    if let Some(relayout) = &layouts.relayout {
        relayout_common26(relayout.policy_bands, relayout.policy_new_words, COMMON26_POLICY_SIZE,
                          policy)?;
    }
    Ok(())
}

/// Encode a common 26A428 region C from the board's 25G76 one: the fields from +0x38 on move up
/// by four, plus the fields 26A428 added. Unlike [`encode_common26_region_c`] it keeps the
/// board's own tunables (standby timer, minimum confidence, state counts).
pub(crate) fn encode_common26_board_region_c(
    board: &Board,
    out: &mut [u8],
) -> Result<(), InitdataError> {
    if out.len() != REGION_C_SIZE {
        return Err(InitdataError::BufferSize);
    }
    encode_region_c_for_profile(board.region_c_source, out)?;
    let shifted = ABI_ALLOCATION_SIZES_25G76[ALLOC_REGION_C];
    if out[shifted..].iter().any(|byte| *byte != 0) {
        return Err(InitdataError::BufferSize);
    }
    out.copy_within(0x38..shifted, 0x3c);
    out[0x38..0x3c].fill(0);
    for (offset, value) in COMMON26_REGION_C_NEW_WORDS {
        put_u32(out, offset, value);
    }
    // Nothing past the build's own region C allocation.
    let extent = board.graph.region_c_size.min(out.len());
    if out[extent..].iter().any(|byte| *byte != 0) {
        return Err(InitdataError::BufferSize);
    }
    Ok(())
}

/// The board's offset of a field at `offset` of the M5 Pro's HW data: below the insert they
/// agree, past it a board without the insert has the field eight bytes lower.
const fn hw_offset(board: &Board, offset: usize) -> usize {
    if !board.hw_data_insert && offset >= M5_HW_DATA_INSERT + M5_HW_DATA_INSERT_LEN {
        offset - M5_HW_DATA_INSERT_LEN
    } else {
        offset
    }
}

/// What the M5 graph's HW data and power policy depend on per board. Every board is a T6050
/// running the same firmware build; [`crate::g17::Config::m5`] names the board's.
pub(crate) struct Board {
    /// The chip ID the HW data names.
    chip_id: u32,
    /// The InitData layout the board's firmware build reads.
    pub(crate) graph: &'static Graph,
    /// Whether the board's HW data has the M5 Pro firmware's eight bytes at
    /// [`M5_HW_DATA_INSERT`]; the common 26A428 interface (J813) has not.
    hw_data_insert: bool,
    /// GPU clusters.
    pub(crate) clusters: u32,
    /// Cores of all clusters.
    pub(crate) gpu_cores: u32,
    /// The core type and firmware revision the HW data names.
    core_revision: (u32, u32),
    /// Performance states after the off state, the HW data's count.
    perf_state_count: u32,
    /// Main-domain performance states. A board with fewer than 13 repeats its top state.
    pub(crate) perf_states: &'static [M5PerfState; 14],
    /// Voltage tables in [`Board::perf_states`].
    perf_tables: usize,
    /// Auxiliary-domain (CS/AFR) performance states, where the GPU has those domains.
    aux_perf_states: Option<&'static [M5AuxPerfState; 14]>,
    /// The relative-frequency curve of [`Board::perf_states`].
    relative_frequency: [u32; 16],
    /// Each state's relative performance in percent (IEEE single), as the board's own firmware
    /// data has it; without one, the frequency ratio in whole percent.
    relative_power: Option<&'static [u32; 14]>,
    /// Rows of the board's AON table the firmware reads.
    aon_records: &'static [[u32; 3]],
    /// Register windows the firmware maps, in device-VA order.
    register_windows: &'static [M5RegisterWindowSpec],
    /// The smallest parameter buffer, bytes. Renders carry it in pages too
    /// (`target::min_parameter_buffer_pages()`).
    min_parameter_buffer: u32,
    /// Render block size and private-memory address inventory of the board's
    /// render pools, bytes.
    pub(crate) render_pool: (usize, u64),
    /// The policy controllers' configuration, where the board has one.
    pub(crate) controller_defaults: Option<fn(&mut [u8]) -> Result<(), InitdataError>>,

    /// The flag of every register-map slot, whether or not a window uses it. Only boards whose
    /// own firmware's map has been read carry one.
    pub(crate) register_slot_flags: Option<&'static [u32; COMMON26_HW_REGISTER_MAP_SLOTS]>,
    /// Region C's idle standby timer where the board's differs from the image's 1500 us, us.
    pub(crate) idle_standby_us: Option<u32>,
    /// The active memory cache controller mask, where it differs from the inherited 0xf.
    mcc_mask: Option<u64>,
    /// The two topology words (16, and the core count), where the board sets them.
    topology_words: Option<(u32, u32)>,
    /// The board's own 25G76 HW data words where the inherited ones are the M5 Pro's, at their
    /// offsets in the board's HW data.
    hw_words: &'static [(usize, u32)],
    /// Power-policy words at their common 26A428 offsets where the board's own differ from the
    /// common template's (J813's): its power limits, state counts and leakage inputs. Only boards
    /// on the common 26A428 interface carry them; later builds' layouts are made from them.
    policy_words: &'static [(usize, u32)],
    /// Region C words where the board's own differ from the common template's.
    pub(crate) region_c_words: &'static [(usize, u32)],
    /// The hotspot at which the thermal governor's fan curve starts, millidegrees C.
    pub(crate) fan_curve_start_mc: i32,
    /// Whether the host encodings are the G17D ones measured on the M5 Ultra
    /// ([`Board::g17d_forms`]).
    g17d_forms: bool,
    /// Whether firmware accepts tiling kicks without an entry signal and retained
    /// render pairs kicked through the host port alone.
    pub(crate) host_only_render_kicks: bool,
    /// Firmware compute queues of one context over which a single command queue's independent
    /// kicks may run ([`Board::compute_channels`]).
    compute_channels: u8,
    /// Whether the board's register programs and queues take the single-cluster common-G17
    /// forms ([`Board::j813_forms`]).
    j813_forms: bool,
    /// The 25G-era region C whose tunables [`encode_common26_board_region_c`] moves to the
    /// common layout: the board's own firmware generation's.
    region_c_source: RootProfile,
    /// Where the loader's GPU table lists more states than the board's main table (both of a
    /// two-table GPU, in firmware order): the table row of each board state.
    loader_rows: Option<&'static [usize]>,
    /// Whether the GPU starts only on voltages the boot loader read from this machine: the
    /// board's own tables then check them and are never programmed.
    loader_required: bool,
    /// Kernel-owned portion of the 4 GiB M5 compact window (`0x10_0000_0000..0x11_0000_0000`):
    /// M5 boards own the entire aperture, while A18 Pro (G17P, HAL200) shares it with userspace's
    /// native render context (`+0..+512 KiB`) and VDM alias heap (`+8..+32 MiB` and `+2..+4 GiB`),
    /// reserving `+32 MiB..+2 GiB` (`0x10_0200_0000..0x10_8000_0000`) for kernel compact objects.
    pub(crate) compact_window: (u64, u64),
    /// Whether userspace on this board may omit or zero-fill M5 render-resource tables (G17P
    /// HAL200 clients), requiring the kernel to fold the render pass's tilebuffer demand into the
    /// default M5 render plan.
    default_render_resources: bool,
    /// Whether the GPU silicon is G17P (A18 Pro, HAL200) rather than M5 (HAL300): G17P uses
    /// 9-bit `0x1c069`/`0x1c071` macro-tile block fields, G17P `0x16068` tile-state bit positions,
    /// `0x10051` tile-buffer block counts, and the original `0x100b1`/`0x100d9`/`0x100b8`
    /// fragment register addresses without M5's `0x1ca50..0x1ca78` or `0x153b1`/`0x153b9` writes.
    g17p_regs: bool,
}

/// M5 Pro: two clusters of ten cores.
pub(crate) const J714: Board = Board {
    chip_id: 0x6050,
    graph: &M5_GRAPH,
    hw_data_insert: true,
    clusters: 2,
    gpu_cores: 20,
    core_revision: (0x18, 4),
    perf_state_count: J714_GPU_NUM_PERF_STATES,
    perf_states: &J714_GPU_PERF_STATES,
    perf_tables: 2,
    aux_perf_states: Some(&J714_AUX_PERF_STATES),
    relative_frequency: relative_frequency(&J714_GPU_PERF_STATES, 1),
    relative_power: None,
    aon_records: &J714_AON_RECORDS,
    register_windows: &J714_REGISTER_WINDOWS,
    register_slot_flags: None,
    min_parameter_buffer: 0x0020_0000,
    render_pool: (0x40_0000, 1 << 32),
    controller_defaults: Some(encode_m5_policy_controller_defaults),
    // Match J775D: keep GPU cores awake across 1.5-3.5 ms inter-frame submit gaps.
    idle_standby_us: Some(3500),
    mcc_mask: None,
    topology_words: None,
    hw_words: &[],
    policy_words: &[],
    region_c_words: &[],
    fan_curve_start_mc: 84_000,
    g17d_forms: false,
    host_only_render_kicks: true,
    // macOS runs one M5 Pro command queue on up to three firmware compute queues of the same
    // context, created on demand and sharing one completion ordinal (its own kicks under aura).
    compute_channels: 3,
    j813_forms: false,
    region_c_source: RootProfile::J813G17G25G76,
    loader_rows: None,
    loader_required: false,
    compact_window: (0x10_0000_0000, 0x11_0000_0000),
    default_render_resources: false,
    g17p_regs: false,
};

/// M5 Max: four clusters of ten cores.
pub(crate) const J716C: Board = Board {
    chip_id: 0x6050,
    graph: &M5_GRAPH,
    hw_data_insert: true,
    clusters: 4,
    gpu_cores: 40,
    core_revision: (0x19, 4),
    perf_state_count: J714_GPU_NUM_PERF_STATES,
    perf_states: &J716C_GPU_PERF_STATES,
    perf_tables: 4,
    aux_perf_states: Some(&J716C_AUX_PERF_STATES),
    relative_frequency: relative_frequency(&J716C_GPU_PERF_STATES, 1),
    relative_power: None,
    aon_records: &J716C_AON_RECORDS,
    register_windows: &J716C_REGISTER_WINDOWS,
    register_slot_flags: None,
    min_parameter_buffer: 0x0030_0000,
    render_pool: (0x80_0000, 1 << 33),
    // Its own controller configuration.
    controller_defaults: Some(encode_m5_policy_controller_defaults_j716c),
    idle_standby_us: None,
    // The ADT GPU node's active-mcc-bit-vector: eight memory cache controllers.
    mcc_mask: Some(0xff),
    topology_words: Some((16, 40)),
    hw_words: &[],
    policy_words: &[],
    region_c_words: &[],
    fan_curve_start_mc: 84_000,
    g17d_forms: false,
    // Qualified on G17C's 26A428 image. G17S uses completion-class inputs,
    // G17D has distinct kick encodings, and common 26A428 publishes descriptors
    // on the item ring. Qualify those interfaces separately.
    host_only_render_kicks: true,
    compute_channels: 1,
    j813_forms: false,
    region_c_source: RootProfile::J813G17G25G76,
    loader_rows: None,
    loader_required: false,
    compact_window: (0x10_0000_0000, 0x11_0000_0000),
    default_render_resources: false,
    g17p_regs: false,
};

/// J775D's performance controllers run from P3.
const J775D_PERF_FLOOR: usize = 3;

/// M5 Ultra: two dies of four clusters of ten cores (G17D). Values from the J775D ADT.
pub(crate) const J775D: Board = Board {
    chip_id: 0x6050,
    graph: &M5_GRAPH,
    hw_data_insert: true,
    clusters: 8,
    gpu_cores: 80,
    // Firmware revision 2 for raw revision 0x11.
    core_revision: (0x1a, 2),
    perf_state_count: J714_GPU_NUM_PERF_STATES,
    perf_states: &J775D_GPU_PERF_STATES,
    // One voltage table per cluster.
    perf_tables: 8,
    aux_perf_states: Some(&J775D_AUX_PERF_STATES),
    relative_frequency: relative_frequency(&J775D_GPU_PERF_STATES, J775D_PERF_FLOOR),
    relative_power: None,
    aon_records: &J775D_AON_RECORDS,
    register_windows: &J775D_REGISTER_WINDOWS,
    register_slot_flags: None,
    // The minimum parameter buffer for eight clusters.
    min_parameter_buffer: 0x0050_0000,
    // 16 MiB render blocks in a 16 GiB inventory.
    render_pool: (0x100_0000, 1 << 34),
    // The power model's synthetic leakage inputs.
    controller_defaults: Some(encode_m5_policy_controller_defaults_j775d),
    idle_standby_us: Some(3500),
    // The ADT GPU node's active-mcc-bit-vector: eight memory cache controllers.
    mcc_mask: Some(0xff),
    topology_words: None,
    hw_words: &[],
    // The SMC raises the fans in its automatic mode from a 97 C hotspot under a sustained
    // full-chip load, with the CPU and GPU still at their top states: the curve starts there,
    // above the SMC's own start rather than below it.
    policy_words: &[],
    region_c_words: &[],
    fan_curve_start_mc: 97_000,
    g17d_forms: true,
    host_only_render_kicks: false,
    compute_channels: 1,
    j813_forms: false,
    region_c_source: RootProfile::J813G17G25G76,
    loader_rows: None,
    loader_required: false,
    compact_window: (0x10_0000_0000, 0x11_0000_0000),
    default_render_resources: false,
    g17p_regs: false,
};

/// M5 (T8142, MacBook Air J813): one cluster of ten core slots, eight enabled. Values from the
/// J813 ADT (27.0) and its 25G76 HW data (core type 0x20 revision 5, twelve states).
/// Bring-up: no policy controller configuration yet.
pub(crate) const J813: Board = Board {
    chip_id: 0x8142,
    // The J813's 26A428 firmware compares root +0x00 with 0x0c8b_4339_83a0_04c0 (movz/movk at
    // TEXT 0x21ed8 in both roles): the common 26A428 interface J873 also runs, not the M5 Pro's.
    graph: &COMMON26_GRAPH,
    // The common 26A428 HW data, without the M5 Pro's insert.
    hw_data_insert: false,
    clusters: 1,
    gpu_cores: 10,
    core_revision: (0x20, 5),
    perf_state_count: 12,
    perf_states: &J813_GPU_PERF_STATES,
    perf_tables: 1,
    aux_perf_states: None,
    relative_frequency: relative_frequency(&J813_GPU_PERF_STATES, 1),
    relative_power: Some(&J813_GPU_RELATIVE_POWER),
    aon_records: &J813_AON_RECORDS,
    register_windows: &J813_REGISTER_WINDOWS,
    register_slot_flags: Some(&J813_HW_REGISTER_SLOT_FLAGS),
    min_parameter_buffer: (super::target::min_parameter_buffer_pages(1) << 15) as u32,
    // Half J714's: 2 MiB render blocks in a 2 GiB inventory.
    render_pool: (0x20_0000, 1 << 31),
    controller_defaults: None,
    idle_standby_us: None,
    // One memory cache controller (/arm-io/sgx active-mcc-bit-vector; 25G76 +0xf8c = 1).
    mcc_mask: Some(0x1),
    topology_words: None,
    // Words of macOS 27.0's own hardware data on this machine, read out of its bundle under
    // aura, that the inherited 25G76 template and the generic encoding leave different.
    hw_words: &[(0x0fa8, 0x8000), (0x0fb4, 2), (0x0fb8, 0), (0x1044, 0xc),
                (0x10d4, 0x17), (0x1118, 0), (0x2660, 4), (0x2720, 1), (0x2724, 0)],
    policy_words: &[],
    region_c_words: &[],
    fan_curve_start_mc: 84_000,
    g17d_forms: false,
    host_only_render_kicks: false,
    compute_channels: 1,
    j813_forms: true,
    region_c_source: RootProfile::J813G17G25G76,
    loader_rows: None,
    loader_required: false,
    compact_window: (0x10_0000_0000, 0x11_0000_0000),
    default_render_resources: false,
    g17p_regs: false,
};

/// The J813 on its macOS 27.2 (26B123) firmware: the same board on the common 26B123 graph.
pub(crate) const J813_26B123: Board = Board {
    graph: &COMMON26B123_GRAPH,
    ..J813
};

/// The J704 (MacBook Pro 14-inch, M5): the J813's GPU (T8142 G17G, one cluster of ten cores) with
/// thirteen performance states and the higher current limit. Every value that differs from the
/// J813 follows from the J704's ADT (`/arm-io/sgx` `perf-states`, `perf-states-sram`,
/// `gpu-num-perf-states` = 13, `gpu-supports-higher-mA`; `/arm-io/aon-ptd` `ptd_data_table`) and
/// the GPU power model below; see the constants.
pub(crate) const J704: Board = Board {
    perf_state_count: J704_GPU_NUM_PERF_STATES,
    perf_states: &J704_GPU_PERF_STATES,
    relative_frequency: relative_frequency(&J704_GPU_PERF_STATES, 1),
    relative_power: Some(&J704_GPU_RELATIVE_POWER),
    aon_records: &J704_AON_RECORDS,
    // The J813's words without its +0x1118 clear: with thirteen states that word is state 13's
    // frequency, which the perf-state rows write.
    hw_words: &[(0x0fa8, 0x8000), (0x0fb4, 2), (0x0fb8, 0), (0x1044, 0xc),
                (0x10d4, 0x17), (0x2660, 4), (0x2720, 1), (0x2724, 0)],
    policy_words: J704_POLICY_WORDS,
    region_c_words: &J704_REGION_C_WORDS,
    ..J813
};

/// The J704 on its macOS 27.2 (26B123) firmware.
pub(crate) const J704_26B123: Board = Board {
    graph: &COMMON26B123_GRAPH,
    ..J704
};

/// `/arm-io/sgx` table-A `perf-states` (MHz, mV) of the J700, the T8140 configuration's table A,
/// with the SRAM voltages that go with them; the rows past the top state repeat it. They only
/// check the boot loader's: 26B123 runs on the machine's own voltages or not at all.
const J700_GPU_PERF_STATES: [M5PerfState; 14] = one_table([
    (0, 125, 765), (338, 605, 765), (492, 630, 765), (618, 650, 765),
    (796, 695, 765), (928, 745, 765), (1056, 800, 800), (1170, 845, 845),
    (1278, 885, 885), (1338, 905, 905), (1470, 975, 975),
    (1470, 975, 975), (1470, 975, 975), (1470, 975, 975),
]);

/// Relative performance of the J700 table-A rows, in percent (IEEE single).
const J700_GPU_RELATIVE_POWER: [u32; 14] = [
    0,
    15.0_f32.to_bits(),
    22.0_f32.to_bits(),
    29.0_f32.to_bits(),
    42.0_f32.to_bits(),
    56.0_f32.to_bits(),
    74.0_f32.to_bits(),
    86.0_f32.to_bits(),
    90.0_f32.to_bits(),
    92.0_f32.to_bits(),
    100.0_f32.to_bits(),
    0,
    0,
    0,
];

const J700_GPU_BASE: u64 = 0x4_8000_0000;

/// J700's register windows in the 60-slot common 26B123 register map.
/// Slots below 26 keep their 25G83 indices; slots 26..=41 shift up by five,
/// matching the J813 and T6041 26B123 register maps.
const J700_REGISTER_WINDOWS: [M5RegisterWindowSpec; 18] = {
    const G: u64 = J700_GPU_BASE;
    [
        jw(0, &[0x3_0101_4000], 0x4000, 0, 2),
        jw(3, &[0x2_2010_4000], 0x18000, 0, 2),
        jw(9, &[0x3_003d_0000], 0x1000, 0, 2),
        jw(10, &[0x3_003c_0000], 0x2000, 0, 0),
        jw(12, &[0x4_0165_c000], 0x4000, 0, 2),
        jw(14, &[0x3_0028_0000], 0x8000, 0, 0),
        jw(17, &[G], 0x21400, 0, 2),
        jw(22, &[G + 0x100_0000], 0x8000, 0, 2),
        jw(31, &[G + 0xd0_4000], 0x8000, 0xd0_4000, 2),
        jw(32, &[G + 0xd0_d000], 0x1000, 0xd0_d000, 2),
        jw(33, &[G + 0xd5_8000], 0x8000, 0xd5_8000, 2),
        jw(34, &[G + 0xd1_0000], 0x4000, 0xd1_0000, 2),
        jw(36, &[G + 0xd4_0000], 0x4000, 0xd4_0000, 2),
        jw(37, &[G + 0xd6_0000], 0x4000, 0xd6_0000, 2),
        jw(40, &[G + 0xe0_0000], 0x4000, 0xe0_0000, 2),
        jw(44, &[G + 0xe0_8000], 0x8000, 0, 2),
        jw(45, &[G + 0xe1_c000], 0x4000, 0xe1_c000, 2),
        jw(46, &[G + 0xe1_f800], 0x4000, 0, 0),
    ]
};

/// Register-map slots reserved by the J700 26B123 graph but not backed by a window.
const J700_RESERVED_REGISTER_SLOTS: [usize; 20] =
    [2, 5, 6, 7, 8, 25, 26, 27, 35, 38, 39, 42, 43, 47, 48, 52, 53, 54, 55, 58];

const fn j700_register_slot_flags() -> [u32; COMMON26_HW_REGISTER_MAP_SLOTS] {
    let mut flags = [0; COMMON26_HW_REGISTER_MAP_SLOTS];
    let mut index = 0;
    while index < J700_REGISTER_WINDOWS.len() {
        let window = J700_REGISTER_WINDOWS[index];
        flags[window.slot] = window.flag;
        index += 1;
    }
    index = 0;
    while index < J700_RESERVED_REGISTER_SLOTS.len() {
        flags[J700_RESERVED_REGISTER_SLOTS[index]] = 2;
        index += 1;
    }
    flags
}

const J700_HW_REGISTER_SLOT_FLAGS: [u32; COMMON26_HW_REGISTER_MAP_SLOTS] =
    j700_register_slot_flags();

/// J700 on macOS 27.2 (26B123): one cluster of six core slots on the A18 Pro's build of the
/// common 26B123 graph. The loader fills the GPU's operating points with all sixteen ADT
/// perf-states rows of both tables in firmware order, core and SRAM voltages; the main table is
/// rows [`J700_LOADER_ROWS`]. Without them the GPU does not start.
pub(crate) const J700_26B123: Board = Board {
    chip_id: 0x8140,
    graph: &COMMON26B123_G17P_GRAPH,
    hw_data_insert: false,
    clusters: 1,
    gpu_cores: 6,
    core_revision: (0x1e, 4),
    perf_state_count: 10,
    perf_states: &J700_GPU_PERF_STATES,
    perf_tables: 1,
    aux_perf_states: None,
    relative_frequency: relative_frequency(&J700_GPU_PERF_STATES, 1),
    relative_power: Some(&J700_GPU_RELATIVE_POWER),
    // The G17P build has no AON PTD (see ABI_ALLOCATION_SIZES_26B123_G17P).
    aon_records: &[],
    register_windows: &J700_REGISTER_WINDOWS,
    register_slot_flags: Some(&J700_HW_REGISTER_SLOT_FLAGS),
    min_parameter_buffer: (super::target::min_parameter_buffer_pages(1) << 15) as u32,
    render_pool: (0x10_0000, 1 << 30),
    controller_defaults: None,
    idle_standby_us: None,
    mcc_mask: Some(1),
    topology_words: None,
    // G17P hardware-data words that the inherited 25G76 M5 template and the
    // non-inserted encode_m5_hw_data() overrides (0x2660, 0x2720, 0x2724)
    // otherwise leave different from g17::fw::initdata::HwData (relocated via
    // COMMON26_HW_DATA_BANDS) and J813/J704.
    hw_words: &[
        (0x0ff4, 0x10),
        (0x1040, 4),
        (0x1044, 0),
        (0x10a4, 6),
        (0x2660, 4),
        (0x2684, 5),
        (0x2720, 1),
        (0x2724, 0),
    ],
    policy_words: &[],
    region_c_words: &[],
    fan_curve_start_mc: 84_000,
    g17d_forms: false,
    host_only_render_kicks: false,
    compute_channels: 1,
    j813_forms: true,
    region_c_source: RootProfile::J700G17P,
    loader_rows: Some(&J700_LOADER_ROWS),
    loader_required: true,
    // Mesa's G17P HAL200 VA map places its native render context at +0..+512 KiB and its VDM
    // alias heap at +8..+32 MiB and +2..+4 GiB, reserving +32 MiB..+2 GiB for kernel compact
    // render objects (AGX_G17P_VDM_ALIAS_RESERVED_START..END).
    compact_window: (0x10_0200_0000, 0x10_8000_0000),
    default_render_resources: true,
    g17p_regs: true,
};

/// The rows of the J700's loader-filled GPU table (both perf-states tables in firmware order)
/// that make its main table: the existing T8140 configuration's table A.
const J700_LOADER_ROWS: [usize; 11] = [0, 1, 2, 3, 4, 5, 7, 9, 11, 13, 15];

/// `/arm-io/sgx` `gpu-num-perf-states` on the J704.
const J704_GPU_NUM_PERF_STATES: u32 = 13;

/// `/arm-io/sgx` `perf-states` (MHz, mV) and `perf-states-sram` (mV) of the J704. The boot loader
/// replaces the voltages with the part's own ones from the same tables.
const J704_GPU_PERF_STATES: [M5PerfState; 14] = one_table([
    (0, 125, 770), (338, 610, 770), (486, 625, 770), (636, 655, 770),
    (796, 700, 770), (888, 725, 770), (988, 745, 770), (1084, 775, 775),
    (1182, 805, 805), (1278, 840, 840), (1374, 885, 885), (1470, 940, 940),
    (1578, 1010, 1010), (1620, 1030, 1030),
]);

/// The J704's rows of `/arm-io/aon-ptd` `ptd_data_table` the firmware reads: RT0g first (the
/// row the policy names), then LFCR, LFXG and PLXG, each as the table holds it (tag,
/// `index << 16 | 1`, flags).
const J704_AON_RECORDS: [[u32; 3]; 4] = [
    [0x6730_5452, 0x0028_0001, 0x0000_1401],
    [0x5243_464c, 0x00b1_0001, 0x0000_ff01],
    [0x4758_464c, 0x014f_0001, 0x0000_ff01],
    [0x4758_4c50, 0x014e_0001, 0x0000_ff01],
];

/// The J704's maximum GPU power, mW: the top state's voltage times the current limit,
/// 1.030 V x 37000 mA (37000 mA with `gpu-supports-higher-mA`, 24000 mA without: the J813's
/// 1.010 V x 24000 mA = 24240 mW).
const J704_MAX_POWER_MW: u32 = 38110;
/// `gpu-num-perf-states` x 100.
const J704_PERF_LIMIT: u32 = J704_GPU_NUM_PERF_STATES * 100;

/// Each state's power relative to the top state, percent (IEEE single), from the M5 GPU power
/// model at 110 C: per state, the current is the dynamic part, 23.37 x V^1.28 x f(MHz) x
/// cores / 10 mA, plus the leakage at V for the part's leakage input, held to the current limit;
/// the power is V times that current. The leakage input is 1533, the sum of the two leakage
/// efuse fields (below) of the J704 the other values were checked on; it moves the lower
/// states by a few percent between parts, not the maximum power, which the current limit sets.
const J704_GPU_RELATIVE_POWER: [u32; 14] = [
    0, 0x4138_5b11, 0x4172_22f9, 0x41a0_41e5, 0x41d9_6af3, 0x41ff_232c, 0x4213_732e,
    0x422d_41a8, 0x424a_568b, 0x426d_5038, 0x428e_b19f, 0x42ae_ef46, 0x42c4_1dd3, 0x42c8_0000,
];

/// The J704's power-policy words (common 26A428 offsets) where they differ from the J813's: the
/// same quantities as the J813's from its own state count and maximum power. The J813 template
/// has 1200 (12 x 100) where these have 1300, 1100 where 1200, 24240 where 38110.
const J704_POLICY_WORDS: &[(usize, u32)] = &[
    // gpu-num-perf-states x 100.
    (0x0048, J704_PERF_LIMIT), (0x0088, J704_PERF_LIMIT), (0x0a04, J704_PERF_LIMIT),
    (0x0a08, J704_PERF_LIMIT), (0x0a48, J704_PERF_LIMIT), (0x0abc, J704_PERF_LIMIT),
    (0x0b8c, J704_PERF_LIMIT), (0x22d4, J704_PERF_LIMIT), (0x236c, J704_PERF_LIMIT),
    (0x2370, J704_PERF_LIMIT), (0x23b0, J704_PERF_LIMIT), (0x2928, J704_PERF_LIMIT),
    (0x2bd0, J704_PERF_LIMIT), (0x2bd4, J704_PERF_LIMIT), (0x2c14, J704_PERF_LIMIT),
    (0x2d60, J704_PERF_LIMIT), (0x2e1c, J704_PERF_LIMIT), (0x2fb4, J704_PERF_LIMIT),
    (0x2fb8, J704_PERF_LIMIT), (0x3020, J704_PERF_LIMIT), (0x3024, J704_PERF_LIMIT),
    (0x3030, J704_PERF_LIMIT), (0x3064, J704_PERF_LIMIT),
    // The same as a float and in 16.16.
    (0x22b0, 0x44a2_8000), (0x2810, J704_PERF_LIMIT << 16), (0x2854, J704_PERF_LIMIT << 16),
    // (gpu-num-perf-states - 1) x 100.
    (0x301c, (J704_GPU_NUM_PERF_STATES - 1) * 100),
    // The maximum power, mW, and as a float.
    (0x0a14, J704_MAX_POWER_MW), (0x0acc, J704_MAX_POWER_MW), (0x2aa0, J704_MAX_POWER_MW),
    (0x2aa4, J704_MAX_POWER_MW), (0x2aa8, J704_MAX_POWER_MW), (0x2be0, J704_MAX_POWER_MW),
    (0x09f0, 0x4714_de00), (0x2bdc, 0x4714_de00),
    // -(gpu-num-perf-states x 100) / maximum power: -1300 / 38110 (J813: -1200 / 24240).
    (0x09fc, 0xbd0b_b8cc),
    // (gpu-num-perf-states - 1) x 100 / 95: 1200 / 95 (J813: 1100 / 95).
    (0x0b84, 0x414a_1af3),
    // The top state's frequency, MHz.
    (0x22b4, 1620),
    // Leakage inputs: the GPU leakage efuse fields at 0x3882c8000 of that J704, as single-precision
    // floats: (word 0xfc >> 14 & 0x1fff) x 0.2 = 561 x 0.2, (word 0x100 & 0x1fff) x 2 = 716 x 2 and
    // (word 0x124 >> 18 & 0x1ff) = 101.
    (0x6c6c, 0x42e0_6667), (0x6cac, 0x44b3_0000), (0x6cec, 0x42ca_0000),
];

/// Region C where the J704's differs from the J813's: the maximum power (+0x88) and the state
/// limit (+0x8c, +0x90, +0x9c), as in the policy.
const J704_REGION_C_WORDS: [(usize, u32); 4] = [
    (0x088, J704_MAX_POWER_MW), (0x08c, J704_PERF_LIMIT), (0x090, J704_PERF_LIMIT),
    (0x09c, J704_PERF_LIMIT),
];

// Every board runs at least one compute channel per command queue and no more than the per-owner
// channel arrays hold.
const _: () = {
    // Policy words are common 26A428 offsets: the M5 graph's boards have none.
    assert!(J714.policy_words.is_empty() && J716C.policy_words.is_empty());
    assert!(J775D.policy_words.is_empty());
    assert!(J704.graph.profile.is_common26() && J704_26B123.graph.profile.is_common26());
    let mut boards = [&J714, &J716C, &J775D, &J813, &J813_26B123, &J704, &J704_26B123].as_slice();
    while let [board, rest @ ..] = boards {
        assert!(board.compute_channels >= 1);
        assert!(board.compute_channels as usize <= crate::g17::pairs::COMPUTE_CHANNELS_MAX);
        boards = rest;
    }
};

const _: () = {
    use super::target::min_parameter_buffer_pages;
    assert!(J714.min_parameter_buffer as u64 == min_parameter_buffer_pages(J714.clusters) << 15);
    assert!(J716C.min_parameter_buffer as u64 == min_parameter_buffer_pages(J716C.clusters) << 15);
    assert!(J775D.min_parameter_buffer as u64 == min_parameter_buffer_pages(J775D.clusters) << 15);
};

// Completion inputs follow the firmware interface and host encodings: the M5 graph's G17S and
// G17C boards take them, the G17D and the common-interface boards keep their own forms.
const _: () = {
    assert!(J714.completion_inputs() && J716C.completion_inputs());
    assert!(!J775D.completion_inputs() && !J813.completion_inputs());
    assert!(!J813_26B123.completion_inputs());
};

/// HW-data offset of the GPU core-slot count (`board.gpu_cores`, matching `num_frags` in the
/// G13/G14 27.2 HW-data layout), in M5 Pro (inserted) offsets.
pub(crate) const M5_HW_CORE_SLOTS: usize = 0x10a4;
/// HW-data offset of the enabled GPU core count across all clusters, in M5 Pro (inserted)
/// offsets; boards without [`M5_HW_DATA_INSERT`] hold it eight bytes lower ([`hw_offset`]).
pub(crate) const M5_HW_ENABLED_CORES: usize = 0x268c;

// Single-source ownership for the two HW-data core-count words: neither the inherited 25G76
// template, any board's `hw_words`, nor any build layout's `hw_data_words` may write them.
const _: () = {
    let common26_enabled = hw_offset(&J813, M5_HW_ENABLED_CORES);
    let mut wi = 0;
    while wi < M5_25G76_HW_PLATFORM_WORDS.len() {
        let off = M5_25G76_HW_PLATFORM_WORDS[wi].0;
        if let Some(rel) = relocate_by_bands(COMMON26_HW_DATA_BANDS, off) {
            assert!(rel != M5_HW_CORE_SLOTS && rel != common26_enabled);
        }
        wi += 1;
    }
    let boards = [&J714, &J716C, &J775D, &J813, &J813_26B123, &J704, &J704_26B123];
    let mut bi = 0;
    while bi < boards.len() {
        let board = boards[bi];
        assert!(board.gpu_cores > 0);
        let enabled_at = hw_offset(board, M5_HW_ENABLED_CORES);
        let mut hi = 0;
        while hi < board.hw_words.len() {
            let off = board.hw_words[hi].0;
            assert!(off != M5_HW_CORE_SLOTS && off != M5_HW_ENABLED_CORES && off != enabled_at);
            hi += 1;
        }
        bi += 1;
    }
    let layouts = [&M5_LAYOUT_26A428, &M5_LAYOUT_26B123, &M5_LAYOUT_26C5035];
    let mut li = 0;
    while li < layouts.len() {
        let layout = layouts[li];
        let slots_at = match layout.hw_data_offset(M5_HW_CORE_SLOTS) {
            Some(off) => off,
            None => panic!("unmapped core-slots offset"),
        };
        let enabled_at = match layout.hw_data_offset(M5_HW_ENABLED_CORES) {
            Some(off) => off,
            None => panic!("unmapped enabled-cores offset"),
        };
        let common26_enabled_at = match layout.hw_data_offset(common26_enabled) {
            Some(off) => off,
            None => panic!("unmapped common26 enabled-cores offset"),
        };
        let mut di = 0;
        while di < layout.hw_data_words.len() {
            let off = layout.hw_data_words[di].0;
            assert!(off != slots_at && off != enabled_at && off != common26_enabled_at);
            di += 1;
        }
        li += 1;
    }
};

/// Populate the GPU core-slot count (`board.gpu_cores`) and enabled core count (`enabled`)
/// across all clusters, relocated for `board` and `layout`.
pub(crate) fn set_m5_core_counts(
    layout: &M5Layout,
    board: &Board,
    out: &mut [u8],
    enabled: u32,
) -> Result<(), InitdataError> {
    if out.len() != M5_HW_DATA_SIZE {
        return Err(InitdataError::BufferSize);
    }
    let core_slots = board.gpu_cores;
    if core_slots == 0 || enabled == 0 || enabled > core_slots {
        return Err(InitdataError::InterfaceMismatch);
    }
    let slots_offset = layout
        .hw_data_offset(hw_offset(board, M5_HW_CORE_SLOTS))
        .ok_or(InitdataError::BufferSize)?;
    let enabled_offset = layout
        .hw_data_offset(hw_offset(board, M5_HW_ENABLED_CORES))
        .ok_or(InitdataError::BufferSize)?;
    if slots_offset > out.len() - 4 || enabled_offset > out.len() - 4 {
        return Err(InitdataError::BufferSize);
    }
    put_u32(out, slots_offset, core_slots);
    put_u32(out, enabled_offset, enabled);
    Ok(())
}

pub(crate) const M5_POLICY_STATE_PTR: usize = 0x8254;

pub(crate) const M5_POLICY_AON_PTD_PTR: usize = 0x11a1c;

/// Power policy 26A428 -> 26B123 (macOS 27.2), in 26A428 offsets. The policy grows from 0x126b0 to 0x12728 bytes (allocation size table entry 4); five
/// inserts move the words above them:
///
/// - +0x4910, 0x10 bytes (two u64 words). The three controller input words at 0x4910..0x4918
///   (3500, 1000 and 3000 in the J714 defaults) move to 0x4920.
/// - +0x491c, 4 bytes: a controller input word, at 0x492c in 26B123
///   ([`M5_26B123_POLICY_CONTROLLER_WORDS`]).
/// - 4 bytes between 0x494c and 0x49b8, and 0x18 bytes between 0x4a00 and 0x4a98, in space the M5
///   encoders do not write: the bands start at the next written offset (0x4948 -> 0x495c,
///   0x49b8 -> 0x49d0, 0x49fc -> 0x4a14, 0x4a98 -> 0x4ac8), and no word the M5 encoders write
///   falls in either range.
/// - +0x12668, 0x48 bytes: the table at +0x122f0 (24-byte entries) grows from 37 to 40 entries,
///   its trailing fields moving from +0x378/+0x37c/+0x37d/+0x380 to +0x3c0/+0x3c4/+0x3c5/+0x3c8.
///   The new entries are assumed to sit at the end.
///
/// The state and AON PTD pointers move with their band, 0x8254 -> 0x8284 and 0x11a1c -> 0x11a4c.
/// The 26B123 policy may use words of its own at 0x94e4..0x954c, in space the M5 encoders do not
/// write in 26A428 (0x94b4..0x951c); they stay zero here.
///
/// InitData captured from macOS 27.2 on a J716s shows the state pointer at 0x8284 and the AON PTD
/// pointer at 0x11a4c, and the maximum power word at 0xa18 where it was; the bands between them
/// follow from these anchors and the sizes and are not otherwise observed.
pub(crate) const M5_26B123_POLICY_BANDS: &[LayoutBand] = &[
    band(0x0000, 0x4910, 0, Evidence::Inferred),
    band(0x4910, 0x491c, 0x10, Evidence::Inferred),
    band(0x491c, 0x49b8, 0x14, Evidence::Inferred),
    band(0x49b8, 0x4a98, 0x18, Evidence::Inferred),
    band(0x4a98, 0x12668, 0x30, Evidence::Inferred),
    band(0x12668, M5_POLICY_SIZE, 0x78, Evidence::Inferred),
];

/// Power-policy size of 26B123 (entry 4 of its allocation size table).
pub(crate) const M5_26B123_POLICY_SIZE: usize = ABI_ALLOCATION_SIZES_26B123_M5[ALLOC_POLICY];

/// The 26B123 policy controller input words the 26A428 controller defaults do not write, at 26B123
/// offsets:
///
/// - 0x492c, the word of the 4-byte insert at 26A428 +0x491c: 5000.
/// - 0x4a14 (26A428 0x49fc, which the J714 defaults write as 500): 1600.
///
/// Both read as given in InitData captured from macOS 27.2 on a J716s (G17S).
pub(crate) const M5_26B123_POLICY_CONTROLLER_WORDS: &[(usize, u32)] =
    &[(0x492c, 5000), (0x4a14, 1600)];

/// The 26B123 policy controller input words for the G17D core type (M5 Ultra), at 26B123
/// offsets: 2500 at 0x4920 and 800 at 0x4928 (26A428 0x4910 and 0x4918, 3500 and 3000 in the J714
/// defaults), 1100 at 0x492c, 0 at 0x49e4 (26A428 0x49cc, 1 in the J714 defaults) and 1600 at
/// 0x4a14. The J716s capture was taken on a G17S part (HW data core type 0x18) and does not cover
/// these values.
pub(crate) const M5_26B123_POLICY_CONTROLLER_WORDS_G17D: &[(usize, u32)] = &[
    (0x4920, 2500),
    (0x4928, 800),
    (0x492c, 1100),
    (0x49e4, 0),
    (0x4a14, 1600),
];

/// The HW-data core type of the G17D (M5 Ultra) parts.
const M5_CORE_TYPE_G17D: u32 = 0x1a;

/// Where one firmware build keeps the power-policy words the M5 encoders write at their 26A428
/// offsets.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub(crate) struct M5PolicyMap {
    /// Allocation size (entry 4 of the build's allocation size table).
    pub(crate) size: usize,
    /// 26A428 offset -> this build's offset; empty for 26A428 itself.
    pub(crate) bands: &'static [LayoutBand],
    /// Words of this build's controller configuration the 26A428 controller defaults do not
    /// write, at this build's offsets: for core types with words of their own, then for every
    /// other core type.
    pub(crate) controller_words_by_core: &'static [(u32, &'static [(usize, u32)])],
    pub(crate) controller_words: &'static [(usize, u32)],
}

impl M5PolicyMap {
    /// This build's offset of the 26A428 policy offset `offset`.
    pub(crate) const fn relocate(&self, offset: usize) -> Option<usize> {
        if !self.bands.is_empty() {
            return relocate_by_bands(self.bands, offset);
        }
        if offset < self.size {
            Some(offset)
        } else {
            None
        }
    }

    /// This build's controller-configuration words for `board`.
    fn controller_words_for(&self, board: &Board) -> &'static [(usize, u32)] {
        for &(core, words) in self.controller_words_by_core {
            if core == board.core_revision.0 {
                return words;
            }
        }
        self.controller_words
    }
}

pub(crate) const M5_26A428_POLICY: M5PolicyMap = M5PolicyMap {
    size: M5_POLICY_SIZE,
    bands: &[],
    controller_words_by_core: &[],
    controller_words: &[],
};

pub(crate) const M5_26B123_POLICY: M5PolicyMap = M5PolicyMap {
    size: M5_26B123_POLICY_SIZE,
    bands: M5_26B123_POLICY_BANDS,
    controller_words_by_core: &[(M5_CORE_TYPE_G17D, M5_26B123_POLICY_CONTROLLER_WORDS_G17D)],
    controller_words: M5_26B123_POLICY_CONTROLLER_WORDS,
};

/// The power-policy map of an M5 firmware build.
pub(crate) const fn m5_policy(layouts: M5Layouts) -> &'static M5PolicyMap {
    match layouts {
        M5Layouts::V26A428 => &M5_26A428_POLICY,
        _ => &M5_26B123_POLICY,
    }
}

/// The power-policy allocation size of an M5 firmware build.
pub(crate) const fn m5_policy_size(layouts: M5Layouts) -> usize {
    m5_policy(layouts).size
}

/// Whether `bands` lay `source` bytes out over `target` bytes in place: contiguous from 0 to
/// `source`, with shifts that never shrink, ending at `target`.
const fn expands_in_place(bands: &[LayoutBand], source: usize, target: usize) -> bool {
    let mut index = 0;
    let mut end = 0;
    let mut delta: isize = 0;
    while index < bands.len() {
        let band = bands[index];
        if band.start != end || band.end <= band.start || band.delta < delta {
            return false;
        }
        end = band.end;
        delta = band.delta;
        index += 1;
    }
    end == source && (end as isize + delta) as usize == target
}

const _: () = {
    assert!(expands_in_place(
        M5_26B123_POLICY_BANDS,
        M5_POLICY_SIZE,
        M5_26B123_POLICY_SIZE
    ));
    assert!(matches!(
        M5_26B123_POLICY.relocate(M5_POLICY_STATE_PTR),
        Some(0x8284)
    ));
    assert!(matches!(
        M5_26B123_POLICY.relocate(M5_POLICY_AON_PTD_PTR),
        Some(0x11a4c)
    ));
    assert!(matches!(
        M5_26B123_POLICY.relocate(M5_POLICY_MAXIMUM_POWER),
        Some(0xa18)
    ));
};

/// Lays out the power policy the M5 encoders wrote at 26A428 offsets into `policy[..0x126b0]`
/// as `map` says, in place: every band moves, highest first, and the bytes no band covers are
/// zeroed. With `controller_defaults`, the build's controller-configuration words for `board`
/// follow. For 26A428 nothing changes.
pub(crate) fn relayout_m5_policy(
    map: &M5PolicyMap,
    board: &Board,
    controller_defaults: bool,
    policy: &mut [u8],
) -> Result<(), InitdataError> {
    if policy.len() != map.size {
        return Err(InitdataError::BufferSize);
    }
    if map.bands.is_empty() {
        return Ok(());
    }
    if !expands_in_place(map.bands, M5_POLICY_SIZE, map.size) {
        return Err(InitdataError::BufferSize);
    }
    // A band's target lies over its own source and the higher bands, which have moved already.
    for band in map.bands.iter().rev() {
        let target = band
            .start
            .checked_add_signed(band.delta)
            .ok_or(InitdataError::BufferSize)?;
        policy.copy_within(band.start..band.end, target);
    }
    let mut end = 0;
    for band in map.bands {
        let target = band
            .start
            .checked_add_signed(band.delta)
            .ok_or(InitdataError::BufferSize)?;
        policy[end..target].fill(0);
        end = target + (band.end - band.start);
    }
    policy[end..].fill(0);
    if controller_defaults {
        for &(offset, value) in map.controller_words_for(board) {
            if offset
                .checked_add(4)
                .is_none_or(|word_end| word_end > policy.len())
            {
                return Err(InitdataError::BufferSize);
            }
            put_u32(policy, offset, value);
        }
    }
    Ok(())
}

/// Moves an HW data encoding by `bands`, which are in ascending order and move their bytes up by
/// non-negative deltas, none smaller than the band before it. The bytes no band moves anything to
/// are cleared; the bytes past the last band have to be zero, as the move drops them.
fn relocate_hw_data(bands: &[LayoutBand], out: &mut [u8]) -> Result<(), InitdataError> {
    let Some(last) = bands.last() else {
        return Ok(());
    };
    let dropped = out.get(last.end..).ok_or(InitdataError::BufferSize)?;
    if dropped.iter().any(|byte| *byte != 0) {
        return Err(InitdataError::BufferSize);
    }
    let mut floor = (0, 0);
    for band in bands {
        let delta = usize::try_from(band.delta).map_err(|_| InitdataError::BufferSize)?;
        if band.start < floor.0 || band.end < band.start || delta < floor.1 {
            return Err(InitdataError::BufferSize);
        }
        if band.end + delta > out.len() {
            return Err(InitdataError::BufferSize);
        }
        floor = (band.end, delta);
    }
    for band in bands.iter().rev() {
        out.copy_within(band.start..band.end, band.start + band.delta as usize);
    }
    let mut moved = 0;
    for band in bands {
        let start = band.start + band.delta as usize;
        out[moved..start].fill(0);
        moved = band.end + band.delta as usize;
    }
    out[moved..].fill(0);
    Ok(())
}

pub(crate) const J714_GPU_POWER_SAMPLE_PERIOD_AIC_CLOCKS: u32 = 200_000;

pub(crate) const J714_GPU_PERF_BASE_PSTATE: u32 = 1;

const J714_POWER_POLICY_MINIMUM_TABLE: usize = 0x1cab;

const J714_POWER_POLICY_MINIMUM_ENTRIES: usize = 16 * 32;

pub(crate) const J714_GPU_NUM_PERF_STATES: u32 = 13;

/// A main-domain performance state: MHz, then core and SRAM mV for each voltage table. HW perf
/// lane n carries table n; lanes past the board's table count carry table 0.
pub(crate) type M5PerfState = (u32, [u32; M5_PERF_LANES], [u32; M5_PERF_LANES]);

/// Voltage tables an [`M5PerfState`] can hold.
pub(crate) const M5_PERF_LANES: usize = 8;

/// Two-table states (MHz, two core-voltage tables, two SRAM-voltage tables), the rest 0.
const fn two_tables(states: [(u32, u32, u32, u32, u32); 14]) -> [M5PerfState; 14] {
    let mut out = [(0, [0; M5_PERF_LANES], [0; M5_PERF_LANES]); 14];
    let mut state = 0;
    while state < 14 {
        let (frequency, core0, core1, sram0, sram1) = states[state];
        out[state].0 = frequency;
        out[state].1[0] = core0;
        out[state].1[1] = core1;
        out[state].2[0] = sram0;
        out[state].2[1] = sram1;
        state += 1;
    }
    out
}

// Frequency in MHz, two core-voltage tables, two SRAM-voltage tables (mV).
pub(crate) const J714_GPU_PERF_STATES: [M5PerfState; 14] = two_tables([
    (0, 125, 125, 775, 775), (338, 605, 605, 775, 775),
    (486, 620, 635, 775, 775), (636, 655, 655, 775, 775),
    (796, 705, 705, 775, 775), (888, 715, 715, 775, 775),
    (988, 745, 745, 775, 775), (1084, 770, 770, 775, 775),
    (1182, 800, 800, 800, 800), (1278, 840, 840, 840, 840),
    (1374, 880, 880, 880, 880), (1470, 925, 925, 925, 925),
    (1578, 1000, 1000, 1000, 1000), (1620, 1025, 1040, 1025, 1040),
]);

/// One-table states (MHz, core voltage, SRAM voltage), the rest 0.
const fn one_table(states: [(u32, u32, u32); 14]) -> [M5PerfState; 14] {
    let mut out = [(0, [0; M5_PERF_LANES], [0; M5_PERF_LANES]); 14];
    let mut state = 0;
    while state < 14 {
        let (frequency, core, sram) = states[state];
        out[state].0 = frequency;
        out[state].1[0] = core;
        out[state].2[0] = sram;
        state += 1;
    }
    out
}

// J813 ADT sgx perf-states and perf-states-sram (MHz, mV): twelve states after the off state.
// The encoder's table has fourteen; the last repeats the top state, which the HW data's count
// of twelve leaves out.
/// The J813's per-state relative performance, read out of macOS 27.0's own hardware data under
/// aura (bundle +0x19e4): 19.4 % at the lowest state up to 100 % at the top, state 13 unused.
/// It is neither the frequency ratio nor f*V or f*V^2: characterization data.
const J813_GPU_RELATIVE_POWER: [u32; 14] = [
    0, 0x419b_36eb, 0x41d0_6202, 0x4205_907a, 0x4227_4b32, 0x4247_eae1, 0x426b_0873,
    0x428a_5bac, 0x42a4_5b3f, 0x42ab_4981, 0x42b0_3cd5, 0x42bb_20f3, 0x42c8_0000, 0,
];

pub(crate) const J813_GPU_PERF_STATES: [M5PerfState; 14] = one_table([
    (0, 125, 770), (338, 660, 770), (486, 675, 770), (636, 690, 770),
    (796, 705, 770), (888, 735, 770), (988, 760, 770), (1084, 790, 790),
    (1182, 830, 830), (1278, 865, 865), (1374, 890, 890), (1470, 945, 945),
    (1578, 1010, 1010), (1578, 1010, 1010),
]);

/// Four-table states (MHz, four core-voltage tables, four SRAM-voltage tables), the rest 0.
const fn four_tables(states: [(u32, [u32; 4], [u32; 4]); 14]) -> [M5PerfState; 14] {
    let mut out = [(0, [0; M5_PERF_LANES], [0; M5_PERF_LANES]); 14];
    let mut state = 0;
    while state < 14 {
        let (frequency, core, sram) = states[state];
        out[state].0 = frequency;
        let mut table = 0;
        while table < 4 {
            out[state].1[table] = core[table];
            out[state].2[table] = sram[table];
            table += 1;
        }
        state += 1;
    }
    out
}

// J716c ADT perf-states / perf-states-sram: four tables (0 == 3, 1 == 2).
pub(crate) const J716C_GPU_PERF_STATES: [M5PerfState; 14] = four_tables([
    (0, [125, 125, 125, 125], [775, 775, 775, 775]),
    (338, [635, 635, 635, 635], [775, 775, 775, 775]),
    (486, [655, 640, 640, 655], [775, 775, 775, 775]),
    (636, [680, 665, 665, 680], [775, 775, 775, 775]),
    (796, [730, 715, 715, 730], [775, 775, 775, 775]),
    (888, [740, 725, 725, 740], [775, 775, 775, 775]),
    (988, [775, 760, 760, 775], [775, 775, 775, 775]),
    (1084, [785, 785, 785, 785], [785, 785, 785, 785]),
    (1182, [805, 810, 810, 805], [805, 810, 810, 805]),
    (1278, [840, 840, 840, 840], [840, 840, 840, 840]),
    (1374, [875, 865, 865, 875], [875, 865, 865, 875]),
    (1470, [920, 905, 905, 920], [920, 905, 905, 920]),
    (1578, [995, 980, 980, 995], [995, 980, 980, 995]),
    (1620, [1015, 1015, 1015, 1015], [1015, 1015, 1015, 1015]),
]);

// J775D ADT sgx perf-states (one table per cluster) and perf-states-sram, mV.
pub(crate) const J775D_GPU_PERF_STATES: [M5PerfState; 14] = [
    (0, [125, 125, 125, 125, 125, 125, 125, 125], [775, 775, 775, 775, 775, 775, 775, 775]),
    (338, [615, 615, 615, 615, 615, 610, 610, 615], [775, 775, 775, 775, 775, 775, 775, 775]),
    (486, [670, 655, 655, 670, 650, 665, 665, 650], [775, 775, 775, 775, 775, 775, 775, 775]),
    (636, [695, 690, 690, 695, 690, 690, 690, 690], [775, 775, 775, 775, 775, 775, 775, 775]),
    (796, [760, 745, 745, 760, 745, 740, 740, 745], [775, 775, 775, 775, 775, 775, 775, 775]),
    (888, [770, 755, 755, 770, 750, 750, 750, 750], [775, 775, 775, 775, 775, 775, 775, 775]),
    (988, [795, 780, 780, 795, 775, 775, 775, 775], [795, 780, 780, 795, 775, 775, 775, 775]),
    (1084, [805, 805, 805, 805, 815, 800, 800, 815], [805, 805, 805, 805, 815, 800, 800, 815]),
    (1182, [815, 810, 810, 815, 825, 820, 820, 825], [815, 810, 810, 815, 825, 820, 820, 825]),
    (1278, [860, 845, 845, 860, 870, 855, 855, 870], [860, 845, 845, 860, 870, 855, 855, 870]),
    (1374, [885, 885, 885, 885, 895, 895, 895, 895], [885, 885, 885, 885, 895, 895, 895, 895]),
    (1470, [930, 930, 930, 930, 940, 935, 935, 940], [930, 930, 930, 930, 940, 935, 935, 940]),
    (1578, [1020, 1005, 1005, 1020, 1030, 1015, 1015, 1030],
        [1020, 1005, 1005, 1020, 1030, 1015, 1015, 1030]),
    (1620, [1045, 1040, 1040, 1045, 1065, 1050, 1050, 1065],
        [1045, 1040, 1040, 1045, 1065, 1050, 1050, 1065]),
];

pub(crate) const J714_GPU_BASE: u64 = 0x23_0000_0000;

#[derive(Copy, Clone)]
pub(crate) struct M5RegisterWindowSpec {
    pub(crate) slot: usize,

    pub(crate) instances: &'static [u64],
    pub(crate) size: u32,

    pub(crate) unk_18: u64,
    pub(crate) flag: u32,
}

const fn jw(slot: usize, instances: &'static [u64], size: u32, unk_18: u64, flag: u32)
    -> M5RegisterWindowSpec {
    M5RegisterWindowSpec { slot, instances, size, unk_18, flag }
}

const G: u64 = J714_GPU_BASE;

const J714_REGISTER_WINDOW_SPECS: [M5RegisterWindowSpec; 29] = [
    jw(0, &[0x2_8041_4000], 0x4000, 0, 2),
    jw(3, &[0x22_2010_4000, 0x22_2210_4000, 0x22_2410_4000, 0x22_2610_4000], 0x18000, 0, 2),
    jw(4, &[0x2_8046_8000], 0x4000, 0, 0),
    jw(9, &[0x2_8425_0000], 0x4000, 0, 2),
    jw(10, &[0x2_8424_0000], 0x4000, 0, 0),
    jw(11, &[0x2_8425_8000], 0x4000, 0, 2),
    jw(12, &[0x5_0965_c000], 0x4000, 0, 2),
    jw(14, &[0x23_8030_0000], 0x8000, 0, 0),
    jw(15, &[0x2_8cdc_0000], 0x24000, 0, 2),
    jw(17, &[G], 0x21500, 0, 2),
    jw(18, &[G + 0xeb_4000], 0x4000, 0, 2),
    jw(20, &[0x23_0300_0000, 0x23_0320_0000], 0x40000, 0, 2),
    jw(22, &[G + 0x100_0000], 0x8000, 0, 2),
    jw(23, &[G + 0xf0_0000], 0x10000, 0, 2),
    jw(24, &[G + 0xec_0000, G + 0xed_0000], 0x10000, 0, 2),
    jw(31, &[G + 0xd0_4000], 0x8000, 0xd0_4000, 2),
    jw(33, &[G + 0xd5_0000], 0x10000, 0xd5_0000, 2),
    jw(34, &[G + 0xd1_0000], 0x4000, 0xd1_0000, 2),
    jw(36, &[G + 0xd4_0000], 0x4000, 0xd4_0000, 2),
    jw(37, &[G + 0xd6_0000], 0x20000, 0xd6_0000, 2),
    jw(38, &[G + 0xd4_4000], 0x4000, 0xd4_4000, 2),
    jw(39, &[G + 0xd4_c000], 0x200, 0xd4_c000, 2),
    jw(40, &[G + 0xe0_0000], 0x4000, 0xe0_0000, 2),
    jw(42, &[G + 0xe4_0000], 0x4000, 0xe4_0000, 2),
    jw(44, &[G + 0xe0_8000, G + 0xe1_0000], 0x8000, 0, 2),
    jw(46, &[G + 0xe3_3800], 0x4000, 0, 2),
    jw(48, &[G + 0xe6_0000], 0x58, 0xe6_0000, 2),
    jw(52, &[G + 0xe4_8000], 0x8000, 0, 2),
    jw(53, &[G + 0x2_3d00], 0x200, 0x2_3d00, 2),
];

const J714_REGISTER_WINDOW_58: M5RegisterWindowSpec =
    jw(58, &[G + 0xe7_3800], 0x4000, 0, 2);

/// J714's windows, ending with slot 58.
const J714_REGISTER_WINDOWS: [M5RegisterWindowSpec; 30] = {
    let mut windows = [J714_REGISTER_WINDOW_58; 30];
    let mut index = 0;
    while index < J714_REGISTER_WINDOW_SPECS.len() {
        windows[index] = J714_REGISTER_WINDOW_SPECS[index];
        index += 1;
    }
    windows
};

/// J813: J714's 26A428 slots at the J813's addresses, matched through its ADT and its 25G76
/// windows (M5_25G76_REGISTER_WINDOWS: from the ID registers up, 26A428 numbers each GPU block
/// five slots higher). Slots 4 and 11 sit where J714's do, AIC + 0x68000 and MCC reg 9 +
/// 0x8000. Bring-up: slot 20, per cluster on T6050, is left out. From the common 26A428 map
/// (J873, same GPU base): slot 17 0x36000, DPEP (29) and ADCLK (30), and slot 32, the J813's
/// 25G76 slot 27, which J714's list lacks.
const J813_GPU_BASE: u64 = 0x5_8000_0000;
/// The J813's windows, read out of macOS 27.0's own hardware-data bundle under aura (its live
/// UAT maps exactly these, at exactly the device VAs [`m5_register_windows`] computes).
const J813_REGISTER_WINDOWS: [M5RegisterWindowSpec; 22] = {
    const G: u64 = J813_GPU_BASE;
    [
        jw(0, &[0x3_8101_4000], 0x4000, 0, 2),
        jw(3, &[0x2_2010_4000], 0x18000, 0, 2),
        jw(8, &[0x3_a135_0000], 0x4000, 0, 2),
        jw(9, &[0x3_803d_0000], 0x4000, 0, 2),
        jw(10, &[0x3_803c_0000], 0x4000, 0, 0),
        jw(12, &[0x4_2165_c000], 0x4000, 0, 2),
        jw(14, &[0x3_8028_0000], 0x8000, 0, 0),
        jw(15, &[0x3_8c84_0000], 0x24000, 0, 2),
        // Ends right above the KSM block the firmware programs, as on 25G76.
        jw(17, &[G], 0x21400, 0, 2),
        jw(22, &[G + 0x100_0000], 0x8000, 0, 2),
        jw(24, &[G + 0xec_0000], 0x10000, 0, 2),
        jw(31, &[G + 0xd0_4000], 0x8000, 0xd0_4000, 2),
        jw(32, &[G + 0xd0_d000], 0x1000, 0xd0_d000, 2),
        jw(33, &[G + 0xd5_0000], 0x10000, 0xd5_0000, 2),
        jw(34, &[G + 0xd1_0000], 0x4000, 0xd1_0000, 2),
        jw(36, &[G + 0xd4_0000], 0x4000, 0xd4_0000, 2),
        jw(37, &[G + 0xd6_0000], 0x8000, 0xd6_0000, 2),
        jw(40, &[G + 0xe0_0000], 0x4000, 0xe0_0000, 2),
        jw(44, &[G + 0xe0_8000, G + 0xe1_0000], 0x8000, 0, 2),
        jw(46, &[G + 0xe3_3800], 0x4000, 0, 2),
        jw(47, &[G + 0xe3_5000], 0x4000, 0, 2),
        jw(56, &[G + 0x1_4400], 0x400, 0x1_4400, 0),
    ]
};

/// The flag every one of the J813's slots carries, used or not, from macOS 27.0's own bundle; a
/// used slot's own flag agrees with it.
const J813_HW_REGISTER_SLOT_FLAGS: [u32; COMMON26_HW_REGISTER_MAP_SLOTS] = [
    2, 0, 2, 2, 0, 2, 2, 2, 2, 2, 0, 0, 2, 0, 0, 2, 0, 2, 0, 0, 0, 0, 2, 0, 2, 2, 2, 2, 0, 0, 0, 2,
    2, 2, 2, 2, 2, 2, 2, 2, 2, 0, 2, 2, 2, 2, 2, 2, 2, 0, 0, 0, 2, 2, 2, 2, 0, 0, 2, 0,
];

/// J714 with all eight AMCCs in slot 3 (J716c amcc-enable-mask 0xff, MCC
/// reg[14..21] + 0x104000) and four instances, one per cluster, in slots 20 and
/// 24, where J714 has two at the same stride. Slot 44 is a fixed pair on every M5
/// part.
const J716C_REGISTER_WINDOW_SPECS: [M5RegisterWindowSpec; 29] = {
    let mut specs = J714_REGISTER_WINDOW_SPECS;
    assert!(specs[1].slot == 3 && specs[11].slot == 20 && specs[14].slot == 24);
    specs[1] = jw(3, &[0x22_2010_4000, 0x22_2210_4000, 0x22_2410_4000, 0x22_2610_4000,
                       0x22_2810_4000, 0x22_2a10_4000, 0x22_2c10_4000, 0x22_2e10_4000],
                  0x18000, 0, 2);
    specs[11] = jw(20, &[0x23_0300_0000, 0x23_0320_0000, 0x23_0340_0000, 0x23_0360_0000],
                   0x40000, 0, 2);
    specs[14] = jw(24, &[G + 0xec_0000, G + 0xed_0000, G + 0xee_0000, G + 0xef_0000],
                   0x10000, 0, 2);
    specs
};

/// J716c's windows, ending with slot 58.
const J716C_REGISTER_WINDOWS: [M5RegisterWindowSpec; 30] = {
    let mut windows = [J714_REGISTER_WINDOW_58; 30];
    let mut index = 0;
    while index < J716C_REGISTER_WINDOW_SPECS.len() {
        windows[index] = J716C_REGISTER_WINDOW_SPECS[index];
        index += 1;
    }
    windows
};

/// Second die of J775D.
const D: u64 = 0x40_0000_0000;

/// J775D: the explicit instances of both dies (ADT), in device-VA order.
const J775D_REGISTER_WINDOWS: [M5RegisterWindowSpec; 32] = [
    jw(0, &[0x2_8041_4000], 0x4000, 0, 2),
    // One per active memory cache controller.
    jw(3, &[0x22_2010_4000, 0x22_2210_4000, 0x22_2410_4000, 0x22_2610_4000,
            0x22_2810_4000, 0x22_2a10_4000, 0x22_2c10_4000, 0x22_2e10_4000], 0x18000, 0, 2),
    jw(4, &[0x2_8046_8000], 0x4000, 0, 0),
    jw(9, &[0x2_8425_0000], 0x4000, 0, 2),
    jw(10, &[0x2_8424_0000], 0x4000, 0, 0),
    jw(11, &[0x2_8425_8000], 0x4000, 0, 2),
    jw(12, &[0x5_0965_c000], 0x4000, 0, 2),
    jw(13, &[0x45_0965_c000], 0x4000, 0, 2),
    jw(14, &[0x23_8030_0000], 0x8000, 0, 0),
    jw(15, &[0x2_8cdc_0000], 0x24000, 0, 2),
    jw(17, &[G], 0x21500, 0, 2),
    jw(18, &[G + 0xeb_4000, G + 0xeb_4000 + D], 0x4000, 0, 2),
    jw(20, &[G + 0x300_0000, G + 0x320_0000, G + 0x340_0000, G + 0x360_0000,
             G + 0x380_0000, G + 0x3a0_0000, G + 0x3c0_0000, G + 0x3e0_0000,
             0x23_035a_8000, 0x23_037a_8000, 0x23_03da_8000, 0x23_03fa_8000], 0x40000, 0, 2),
    jw(22, &[G + 0x100_0000], 0x8000, 0, 2),
    jw(23, &[G + 0xf0_0000, G + 0xf0_0000 + D], 0x10000, 0, 2),
    jw(24, &[G + 0xec_0000, G + 0xed_0000, G + 0xee_0000, G + 0xef_0000,
             G + 0xec_0000 + D, G + 0xed_0000 + D, G + 0xee_0000 + D, G + 0xef_0000 + D],
       0x10000, 0, 2),
    jw(31, &[G + 0xd0_4000], 0x8000, 0xd0_4000, 2),
    jw(33, &[G + 0xd5_0000], 0x10000, 0xd5_0000, 2),
    jw(34, &[G + 0xd1_0000], 0x4000, 0xd1_0000, 2),
    jw(36, &[G + 0xd4_0000], 0x4000, 0xd4_0000, 2),
    jw(37, &[G + 0xd6_0000], 0x20000, 0xd6_0000, 2),
    jw(38, &[G + 0xd4_4000], 0x4000, 0xd4_4000, 2),
    jw(39, &[G + 0xd4_c000], 0x200, 0xd4_c000, 2),
    jw(40, &[G + 0xe0_0000], 0x4000, 0xe0_0000, 2),
    jw(42, &[G + 0xe4_0000], 0x4000, 0xe4_0000, 2),
    jw(44, &[G + 0xe0_8000, G + 0xe1_0000], 0x8000, 0, 2),
    jw(46, &[G + 0xe3_3800], 0x4000, 0, 2),
    jw(48, &[G + 0xe6_0000], 0x58, 0xe6_0000, 2),
    jw(52, &[G + 0xe4_8000], 0x8000, 0, 2),
    jw(53, &[G + 0x2_3d00], 0x200, 0x2_3d00, 2),
    jw(58, &[G + 0xe7_3800], 0x4000, 0, 2),
    jw(59, &[0x23_0358_0000, 0x23_0378_0000, 0x23_03d8_0000, 0x23_03f8_0000], 0x60000, 0, 2),
];

#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub(crate) struct M5RegisterWindow {
    pub(crate) slot: usize,
    pub(crate) device_va: u64,
    pub(crate) count: usize,
    pub(crate) size: u32,
    pub(crate) unk_18: u64,
    pub(crate) flag: u32,
}

/// The most register windows of any board.
pub(crate) const M5_MAX_REGISTER_WINDOWS: usize = J775D_REGISTER_WINDOWS.len();

impl Board {
    /// Whether the board takes the host encodings measured on the M5 Ultra (G17D) where they
    /// differ from J714's, as `super::compute` and the render registers read them.
    pub(crate) const fn g17d_forms(&self) -> bool {
        self.g17d_forms
    }

    /// Whether a kick's explicit waits on other kicks (inputs from other queues, other-engine
    /// producers) take the completion class, which holds them in firmware until those kicks
    /// complete. A wait on another queue's compute stays in firmware only for work that declares
    /// a visible completion (DRM_ASAHI_COMPUTE_VISIBLE_COMPLETION); others wait on the host.
    ///
    /// This keys on the board's static graph family and host encodings: every board on [`M5_GRAPH`]
    /// (whose static profile is [`RootProfile::J714G17S26A428`]) without the G17D host encodings
    /// (`!self.g17d_forms`) takes these waits, with the counted descriptor forms
    /// [`super::compute::kick_tuple`] gives them. Any other graph family keeps them off until its
    /// kicks are known to take that form.
    /// - The common interface (the J813) encodes its kicks in its own forms
    ///   ([`Board::j813_forms`]) and has no retired-parent relaxation, which the M5 graph's form
    ///   adds; its waits stay in firmware by [`Board::firmware_cross_waits`] instead.
    /// - The G17D host encodings ([`Board::g17d_forms`]) run compute only with the qualified
    ///   tuple and the entry-signal gate, and take their firmware waits in the pipelined class
    ///   ([`super::compute::explicit_dependency`]); the counted G17S form's tuple does not apply
    ///   there and has not been run on a G17D, where a wrong kick form never completes.
    pub(crate) const fn completion_inputs(&self) -> bool {
        matches!(self.graph.profile, RootProfile::J714G17S26A428) && !self.g17d_forms
    }

    /// Firmware compute queues of one context over which a single command queue's independent
    /// kicks may run, each with its own preemption, operand, usage, status and stamp state and all
    /// of them sharing the context's completion ordinal. 1 where the board's own macOS driver has
    /// not been seen to spread a command queue: one firmware compute queue per command queue.
    pub(crate) const fn compute_channels(&self) -> u8 {
        self.compute_channels
    }

    /// Whether the board's register programs take the single-cluster common 26A428 forms (the
    /// J813's, read out of macOS 27.0's own kicks under aura) rather than the M5 Pro's.
    pub(crate) const fn j813_forms(&self) -> bool {
        self.j813_forms
    }

    /// Kernel-owned portion of the 4 GiB M5 compact window (`BlockGeometry::M5_COMPACT`).
    pub(crate) const fn compact_window(&self) -> core::ops::Range<u64> {
        self.compact_window.0..self.compact_window.1
    }

    /// Size of [`Board::compact_window`], in bytes.
    pub(crate) const fn compact_window_bytes(&self) -> u64 {
        self.compact_window.1 - self.compact_window.0
    }

    /// Whether renders on this board accept absent/zero-filled M5 render-resource tables and fold
    /// the pass's tilebuffer demand into the default M5 render plan.
    pub(crate) const fn default_render_resources(&self) -> bool {
        self.default_render_resources
    }

    /// Whether render register programs target G17P (A18 Pro) silicon rather than M5 silicon.
    pub(crate) const fn g17p_regs(&self) -> bool {
        self.g17p_regs
    }

    /// Whether a kick's waits on other queues' and the other engine's kicks stay in firmware
    /// (the completion class) instead of on the host: the [`Board::completion_inputs`] boards,
    /// and the J813 forms ([`Board::j813_forms`]), whose compute kicks carry a nonzero
    /// submission sequence and whose TA and 3D dependencies take the completion class, as
    /// macOS 27.0's own J813/J815 kicks do (traced under aura). As on the M5 Pro, a
    /// wait on another queue's compute stays in firmware only for work that declares a visible
    /// completion (DRM_ASAHI_COMPUTE_VISIBLE_COMPLETION); others wait on the host.
    pub(crate) const fn firmware_cross_waits(&self) -> bool {
        self.completion_inputs() || self.j813_forms()
    }

    /// The board's `index`th register window.
    pub(crate) fn register_window_spec(&self, index: usize) -> Option<&'static M5RegisterWindowSpec> {
        self.register_windows.get(index)
    }

    /// The board's register windows: the first [`Board::register_window_count`] entries.
    pub(crate) fn register_windows(&self) -> [M5RegisterWindow; M5_MAX_REGISTER_WINDOWS] {
        m5_register_windows(self.register_windows, self.graph.is_common26())
    }

    /// Register windows of the board.
    pub(crate) fn register_window_count(&self) -> usize {
        self.register_windows.len()
    }
}

fn m5_register_windows(specs: &'static [M5RegisterWindowSpec], common26: bool)
    -> [M5RegisterWindow; M5_MAX_REGISTER_WINDOWS]
{
    let mask = UAT_PAGE_SIZE as u64 - 1;
    let mut out = [M5RegisterWindow { slot: 0, device_va: 0, count: 0, size: 0, unk_18: 0, flag: 0 };
                   M5_MAX_REGISTER_WINDOWS];
    let mut next: u64 = 0;
    for (window, spec) in out.iter_mut().zip(specs) {
        let va = next + (spec.instances[0] & mask);
        let size = if common26 { spec.size as u64 } else { (spec.size as u64 + mask) & !mask };
        let span = spec.instances.len() as u64 * size;
        *window = M5RegisterWindow {
            slot: spec.slot,
            device_va: HW_REGISTER_APERTURE.start + va,
            count: spec.instances.len(),
            size: spec.size,
            unk_18: spec.unk_18,
            flag: spec.flag,
        };
        // In the common 26A428 bundle the guard page follows the window's own bytes, before
        // either is rounded up: a window whose size is not a whole number of pages does not push
        // the next one past its page (macOS 27.0's J813 bundle, where slot 32's 0x1000 bytes
        // leave the next window at the end of its own page).
        let end = if common26 { va + span } else { (va + span + mask) & !mask };
        next = (end + UAT_PAGE_SIZE as u64 + 0x7fff) & !0x7fff;
    }
    out
}

pub(crate) fn encode_m5_register_map(
    board: &Board,
    windows: &[M5RegisterWindow],
    out: &mut [u8],
) -> Result<(), InitdataError> {
    if out.len() != COMMON26_HW_REGISTER_MAP_SLOTS * HW_REGISTER_MAP_ENTRY_SIZE {
        return Err(InitdataError::BufferSize);
    }
    out.fill(0);
    if let Some(flags) = board.register_slot_flags {
        for (slot, flag) in flags.iter().enumerate() {
            put_u32(out, slot * HW_REGISTER_MAP_ENTRY_SIZE + 0x20, *flag);
        }
    }
    for (index, window) in windows.iter().enumerate() {
        let spec = board.register_windows.get(index).ok_or(InitdataError::RegisterWindow)?;
        if window.slot >= COMMON26_HW_REGISTER_MAP_SLOTS
            || !HW_REGISTER_APERTURE.contains(&window.device_va)
        {
            return Err(InitdataError::RegisterWindow);
        }
        let base = window.slot * HW_REGISTER_MAP_ENTRY_SIZE;
        put_u64(out, base, spec.instances[0]);
        put_u64(out, base + 0x08, window.device_va);
        put_u32(out, base + 0x10, window.count as u32 * window.size);
        put_u32(out, base + 0x14, window.size);
        put_u64(out, base + 0x18, window.unk_18);
        put_u32(out, base + 0x20, window.flag);
    }
    Ok(())
}

pub(crate) fn encode_m5_hw_data(
    layout: &M5Layout,
    board: &Board,
    perf: &M5PerfRows,
    aliases: [G17PKsmCompletionAliases; M5_25G76_COMPLETION_QUEUE_COUNT],
    qos_high: u64,
    windows: &[M5RegisterWindow],
    out: &mut [u8],
) -> Result<(), InitdataError> {
    if out.len() != M5_HW_DATA_SIZE {
        return Err(InitdataError::BufferSize);
    }
    required_address(qos_high)?;
    let qos_end = qos_high
        .checked_add(G17P_QOS_RESOURCE_SIZE as u64)
        .ok_or(InitdataError::AddressOutOfRange)?;
    required_address(qos_end - 1)?;
    let mut completion = [0; M5_25G76_COMPLETION_QUEUE_COUNT * G17P_KSM_COMPLETION_DESCRIPTOR_STRIDE];
    encode_m5_25g76_completion_table(aliases, &mut completion)?;
    for alias in aliases {
        if qos_high < alias.high + M5_25G76_COMPLETION_BACKING_SIZE as u64 && alias.high < qos_end {
            return Err(InitdataError::PairAliasedObject);
        }
    }

    let g18 = &mut out[..COMMON26_HW_DATA_SIZE];
    g18.fill(0);
    write_relocated_words(M5_25G76_HW_PLATFORM_WORDS, 0, COMMON26_HW_DATA_BANDS, g18)?;
    encode_m5_register_map(board, windows,
        &mut g18[HW_REGISTER_MAP_OFFSET..COMMON26_HW_REGISTER_MAP_END])?;
    put_u32(g18, COMMON26_HW_CHIP_ID_OFFSET, board.chip_id);
    put_u32(g18, COMMON26_HW_PERF_STATE_COUNT, board.perf_state_count);
    put_u32(g18, COMMON26_HW_FIXED_WORD_OFFSET, COMMON26_HW_FIXED_WORD_VALUE);

    put_u32(g18, 0x0fb4, 1);
    // J714's 26A428 HW data carries 1 here. The firmware copies this
    // header at initialization.
    put_u32(g18, 0x0fb8, 1);
    let (core_type, revision) = board.core_revision;
    put_u32(g18, 0x10d4, core_type);
    put_u32(g18, 0x10d8, revision);
    // M5 holds total core slots here (unlike G14 27.2, which writes active cores).
    put_u32(g18, 0x10dc, board.gpu_cores);
    put_u32(g18, 0x283a, 1);
    put_u32(g18, 0x283e, 1);
    let states = &perf.states;
    // Off and the board's `perf_state_count` states: the rows above them stay zero, as in macOS
    // 27.0's J813 bundle, whose twelve states leave state 13 empty where the padded table repeats
    // its top state. (Every other board has 13 states, so all fourteen rows.)
    let used = board.perf_state_count as usize + 1;
    for (state, &(frequency, core, sram)) in states.iter().enumerate().take(used) {
        put_u32(g18, COMMON26_HW_PERF_FREQUENCY + state * 4, frequency);
        put_u32(g18, COMMON26_HW_PERF_SCALE + state * 4, COMMON26_PERF_SCALE_VALUE);

        let relative = match board.relative_power {
            Some(table) => table[state],
            None => frequency * 100 / states[13].0,
        };
        put_u32(g18, COMMON26_HW_PERF_RELATIVE_A + state * 4, relative);
        for lane in 0..COMMON26_HW_PERF_LANES {
            let row = state * COMMON26_HW_PERF_ROW_STRIDE + lane * 4;
            let table = if lane < board.perf_tables { lane } else { 0 };
            put_u32(g18, COMMON26_HW_PERF_CORE_VOLTAGE + row, core[table]);
            put_u32(g18, COMMON26_HW_PERF_SRAM_VOLTAGE + row, sram[table]);
        }
    }
    for index in 0..COMMON26_HW_PERF_ROWS {
        put_u32(g18, COMMON26_HW_PERF_INDEX_MAP + index * 4, index as u32);
        let relative = if index < used { board.relative_frequency[index] } else { 0 };
        put_u32(g18, COMMON26_HW_PERF_RELATIVE_B + index * 4, relative);
        if perf.aux.is_some() {
            put_u32(g18, M5_HW_AUX_RELATIVE_FREQUENCY + index * 4, relative);
        }
    }
    encode_m5_aux_perf_states(perf, g18);
    let table = COMMON26_KSM_COMPLETION_TABLE_OFFSET;
    g18[table..table + completion.len()].copy_from_slice(&completion);
    put_u64(g18, COMMON26_QOS_POINTER_OFFSET, qos_high);

    if board.hw_data_insert {
        let insert = M5_HW_DATA_INSERT;
        let len = M5_HW_DATA_INSERT_LEN;
        out.copy_within(insert..COMMON26_HW_DATA_SIZE, insert + len);
        out[insert..insert + len].fill(0);
    }
    put_u32(out, 0x2660, 0);
    put_u32(out, hw_offset(board, 0x2728), 0);
    put_u32(out, hw_offset(board, 0x272c), 1);
    // On the J813 macOS 27.0's initFirmwareData also seeds the KSM kick queues
    // here: the NextTimestamp of each queue's first kick and the ring's entry
    // count, taken from the driver's kick-queue setup. The firmware copies the
    // timestamp to context +0xb80, where it seeds all 128 queue states.
    if board.graph.is_common26() {
        put_u64(out, hw_offset(board, 0x2730), KickTimestamp::FIRST.get());
        put_u32(out, hw_offset(board, 0x2738), KICK_SLOTS as u32);
    }
    if let Some(mask) = board.mcc_mask {
        put_u64(out, 0x10a8, mask);
    }
    if let Some((word, cores)) = board.topology_words {
        put_u32(out, 0x100c, word);
        put_u32(out, 0x1048, cores);
    }
    for &(offset, value) in board.hw_words {
        put_u32(out, offset, value);
    }
    // The inherited J813 minimum parameter-buffer size is replaced per board.
    put_u32(out, hw_offset(board, 0x26b0), board.min_parameter_buffer);
    // Apply any build-specific HW data layout relocation and inserted words.
    relocate_hw_data(layout.hw_data_bands, out)?;
    for &(offset, value) in layout.hw_data_words {
        if offset + 4 > out.len() {
            return Err(InitdataError::BufferSize);
        }
        put_u32(out, offset, value);
    }
    Ok(())
}

pub(crate) const M5_POLICY_MAXIMUM_POWER: usize = 0xa18;

/// Region C's idle standby timer: how long the idle GPU waits before it goes to standby, us.
pub(crate) fn set_m5_region_idle_standby(out: &mut [u8], microseconds: u32)
    -> Result<(), InitdataError> {
    if out.len() < M5_REGION_C_ALLOCATION { return Err(InitdataError::BufferSize); }
    if microseconds == 0 { return Err(InitdataError::InterfaceMismatch); }
    put_u32(out, 0x7c8, microseconds);
    Ok(())
}

/// Apply the calibrated maximum shared by the policy and host power input.
/// Write a board's own region C words over the template's.
pub(crate) fn set_m5_region_words(out: &mut [u8], words: &[(usize, u32)])
    -> Result<(), InitdataError> {
    for &(offset, value) in words {
        if offset + 4 > REGION_C_SIZE || offset + 4 > out.len() {
            return Err(InitdataError::BufferSize);
        }
        put_u32(out, offset, value);
    }
    Ok(())
}

pub(crate) fn set_m5_region_maximum_power(out: &mut [u8], maximum: u32)
    -> Result<(), InitdataError> {
    if out.len() < M5_REGION_C_ALLOCATION { return Err(InitdataError::BufferSize); }
    if maximum == 0 { return Err(InitdataError::InterfaceMismatch); }
    put_u32(out, 0x88, maximum);
    Ok(())
}

pub(crate) fn encode_m5_region_c(out: &mut [u8]) -> Result<(), InitdataError> {
    if out.len() < M5_REGION_C_ALLOCATION {
        return Err(InitdataError::BufferSize);
    }
    out.fill(0);
    encode_common26_region_c(&mut out[..REGION_C_SIZE])?;

    out.copy_within(0xe10..0xe78, 0x1c34);
    out[0x9e4..0x1c34].fill(0);
    out.copy_within(0x7f4..0x9e4, 0x7f8);
    put_u32(out, 0x7f4, 1);

    put_u32(out, 0x9e0, 50);

    put_u32(out, 0x08c, J714_GPU_NUM_PERF_STATES * 100);
    put_u32(out, 0x090, J714_GPU_NUM_PERF_STATES * 100);
    put_u32(out, 0x09c, (J714_GPU_NUM_PERF_STATES + 1) * 100);
    put_u32(out, 0x034, 1);
    put_u32(out, 0x038, 1);
    put_u32(out, 0x7e4, 0x3f19_999a);
    put_u32(out, 0x1c30, 250);
    const FW_UTIL_TUNABLES: [u8; 32] = [
        1, 0, 0, 0, 0, 2, 2, 1, 1, 40, 10, 1, 1, 1, 2, 40,
        10, 1, 1, 1, 2, 40, 10, 1, 1, 1, 1, 40, 10, 1, 1, 0,
    ];
    out[0x9e8..0xa08].copy_from_slice(&FW_UTIL_TUNABLES);
    Ok(())
}

/// Encodes the primary status-B span (`out`, from status B to the primary status A) of a build
/// whose status config sits at `config` in the span and is laid out as `map` says.
pub(crate) fn encode_m5_primary_status_b_for(
    map: &M5StatusConfigMap,
    config: usize,
    fwctl_state: u64,
    fwctl_ring: u64,
    status_b: u64,
    out: &mut [u8],
) -> Result<(), InitdataError> {
    let end = config
        .checked_add(map.size)
        .ok_or(InitdataError::BufferSize)?;
    if end > out.len() {
        return Err(InitdataError::BufferSize);
    }
    let link_word = map
        .relocate(M5_STATUS_CONFIG_LINK_WORD)
        .ok_or(InitdataError::BufferSize)?;
    let link_ptr = map
        .relocate(M5_STATUS_CONFIG_LINK_PTR)
        .ok_or(InitdataError::BufferSize)?;
    required_address(fwctl_state)?;
    required_address(fwctl_ring)?;
    required_address(status_b)?;
    out.fill(0);
    encode_status_block(&mut out[..STATUS_BLOCK_SIZE])?;
    put_u64(out, COMMON26_STATUS_B_FWCTL_STATE, fwctl_state);
    put_u64(out, COMMON26_STATUS_B_FWCTL_RING, fwctl_ring);
    put_u32(out, COMMON26_STATUS_B_CONFIG_HEADER, 1);
    put_u32(out, COMMON26_STATUS_B_LINK_WORD, 0);
    put_u64(
        out,
        COMMON26_STATUS_B_LINK_PTR,
        status_b + (config + link_word) as u64,
    );
    write_m5_status_config_words(map, &mut out[config..end])?;
    put_u32(out, config + link_word, 1);
    put_u64(
        out,
        config + link_ptr,
        status_b + COMMON26_STATUS_B_LINK_WORD as u64,
    );
    Ok(())
}

/// Writes the 25G76 status-config words through the 26A428 bands and then `map`, followed by
/// the words the build inserted. For 26A428 this is
/// `write_relocated_words(M5_25G76_STATUS_CONFIG_WORDS, 0, COMMON26_STATUS_CONFIG_BANDS, out)`.
fn write_m5_status_config_words(
    map: &M5StatusConfigMap,
    out: &mut [u8],
) -> Result<(), InitdataError> {
    if out.len() != map.size {
        return Err(InitdataError::BufferSize);
    }
    for &(offset, value) in M5_25G76_STATUS_CONFIG_WORDS {
        for (index, byte) in value.to_le_bytes().into_iter().enumerate() {
            if byte == 0 {
                continue;
            }
            let target = relocate_by_bands(COMMON26_STATUS_CONFIG_BANDS, offset + index)
                .and_then(|source| map.relocate(source));
            if let Some(target) = target {
                *out.get_mut(target).ok_or(InitdataError::BufferSize)? = byte;
            }
        }
    }
    for &(offset, value) in map.inserted {
        if offset.checked_add(4).is_none_or(|end| end > out.len()) {
            return Err(InitdataError::BufferSize);
        }
        put_u32(out, offset, value);
    }
    Ok(())
}

pub(crate) fn encode_m5_private_cluster_for_profile(
    profile: RootProfile,
    private_base: u64,
    fwctl_state: u64,
    out: &mut [u8],
) -> Result<(), InitdataError> {
    let layout = profile
        .m5_layout()
        .ok_or(InitdataError::InterfaceMismatch)?
        .private;
    if out.len() != layout.total {
        return Err(InitdataError::BufferSize);
    }
    required_address(private_base)?;
    let private_end = private_base
        .checked_add(layout.total as u64)
        .ok_or(InitdataError::AddressOutOfRange)?;
    required_address(private_end - 1)?;
    required_address(fwctl_state)?;
    let fwctl_ring = fwctl_state
        .checked_add(COMMON26_FWCTL_RING_OFFSET as u64)
        .ok_or(InitdataError::AddressOutOfRange)?;
    required_address(fwctl_ring)?;
    if fwctl_state < private_end && private_base < fwctl_ring + CONTROL_RECORD_SIZE as u64 {
        return Err(InitdataError::PairAliasedObject);
    }
    out.fill(0);
    let status_b = layout.status_b;
    let status_a = layout.roles[0].status_a;
    encode_m5_primary_status_b_for(
        profile.m5_status_config(),
        layout.status_config - status_b,
        fwctl_state,
        fwctl_ring,
        private_base + status_b as u64,
        &mut out[status_b..status_a],
    )?;
    for role in layout.roles {
        encode_status_block(&mut out[role.status_a..role.status_a + STATUS_BLOCK_SIZE])?;
    }

    let extra = layout.secondary_extra_1;
    encode_secondary_root_extra_1_for_profile(RootProfile::J873G18G26A428,
        &mut out[extra..extra + STATUS_BLOCK_SIZE])?;
    put_u32(out, layout.control_state + CHANNEL_STATE_PRODUCER * CHANNEL_STATE_SPACING,
            CONTROL_OPENING_PRIMARY_PRODUCER);
    put_u32(out, layout.secondary_control_state + CHANNEL_STATE_PRODUCER * CHANNEL_STATE_SPACING,
            CONTROL_OPENING_SECONDARY_PRODUCER);
    Ok(())
}

pub(crate) fn encode_m5_bundle_policy_for_layout(
    m5_layout: &M5Layout,
    bindings: M5PolicyBindings,
    out: &mut [u8],
) -> Result<(), InitdataError> {
    let layout = m5_layout.shared;
    let prefix = m5_layout.shared_prefix_size();
    if out.len() < prefix {
        return Err(InitdataError::BufferSize);
    }
    required_address(bindings.state)?;
    required_address(bindings.aon_ptd)?;
    out[layout.block_c18..prefix].fill(0);
    let m5 = M5_25G76_SHARED_LAYOUT;
    for &(offset, value) in M5_25G76_POLICY_WORDS {
        if (m5.block_1048..m5.block_e10).contains(&offset) {
            put_u32(out, layout.block_1048 + (offset - m5.block_1048), value);
        }
    }
    let policy = &mut out[layout.policy..layout.policy + m5_layout.policy_size()];
    put_u32(policy, 0x04, J714_GPU_POWER_SAMPLE_PERIOD_AIC_CLOCKS);
    put_u32(policy, 0x08, J714_GPU_POWER_SAMPLE_PERIOD_AIC_CLOCKS);

    for (offset, value) in [
        (0x10, 4), (0x14, 0x3f80_0000), (0x2c, 1), (0x30, 1),
        (0x40, J714_GPU_PERF_BASE_PSTATE * 100), (0x44, 1),
        (0x48, J714_GPU_NUM_PERF_STATES * 100), (0x50, 100),
        (0x60, 4), (0x64, 0x3f80_0000), (0x6c, 1), (0x70, 1),
        (0x80, J714_GPU_PERF_BASE_PSTATE * 100), (0x84, 1),
        (0x88, J714_GPU_NUM_PERF_STATES * 100), (0x90, 100),

        (0x9c, 1), (0xa0, 1), (0xa4, 1), (0xa8, 1),
    ] {
        put_u32(policy, offset, value);
    }

    for index in 0..J714_POWER_POLICY_MINIMUM_ENTRIES {
        put_u16(policy, J714_POWER_POLICY_MINIMUM_TABLE + index * 2, i16::MAX as u16);
    }

    for (offset, value) in [
        (0xb58, 1),
        (0xb60, 0x3f4c_cccd),
        (0xb64, 0x3f7e_b852),
        (0xb68, 0x3e4c_cccd),
        (0xb6c, 0x3ba3_d70a),
        (0xb70, 0x3f85_0e56),
        (0xb74, 0x3f85_0e56),
        (0xb80, 0x4060_0000),
        (0xb84, 0x4060_0000),
    ] {
        put_u32(policy, offset, value);
    }
    put_u64(policy, M5_POLICY_STATE_PTR, bindings.state);
    put_u64(policy, M5_POLICY_AON_PTD_PTR, bindings.aon_ptd);
    Ok(())
}

/// The power policy in `out` (a bundle) in its 26A428 form, which the controller defaults write
/// and [`relayout_m5_policy`] then lays out for the firmware build. Every M5 layout starts the
/// policy at the same offset.
fn m5_policy_source(out: &mut [u8]) -> Result<&mut [u8], InitdataError> {
    out.get_mut(M5_SHARED_LAYOUT.policy..M5_SHARED_LAYOUT.policy + M5_POLICY_SIZE)
        .ok_or(InitdataError::BufferSize)
}

/// Initial controller inputs for J714, applied on every part. The leakage inputs are those of the
/// part they were read from (calibration words 0xd2035701 0xac3a1280 0x0a281d81). The firmware
/// holds its power estimate, not the draw, to the maximum: a part that leaks more draws more than
/// the estimate; the emergency clamp still applies.
pub(crate) fn encode_m5_policy_controller_defaults(out: &mut [u8]) -> Result<(), InitdataError> {
    if out.len() < M5_SHARED_PREFIX_SIZE { return Err(InitdataError::BufferSize); }
    // Both calibrated hardware curves, as J714's firmware expects them.
    const RELATIVE_POWER_MAIN: [u32; 16] = [
        0x00000000, 0x4106f651, 0x413ea3b9, 0x4180c1c6,
        0x41b433fc, 0x41ccaf2d, 0x41f7a8ee, 0x42104b59,
        0x4228d2f7, 0x424956c5, 0x426d29a9, 0x428da278,
        0x42b4e595, 0x42c80000, 0x00000000, 0x00000000,
    ];
    for (index, &value) in RELATIVE_POWER_MAIN.iter().enumerate() { put_u32(out, 0x19e4 + index * 4, value); }
    const RELATIVE_POWER_AUX: [u32; 16] = [
        0x00000000, 0x4105a0ed, 0x414a36f5, 0x418b74a8,
        0x41c1510d, 0x41df97fb, 0x420be387, 0x4223193c,
        0x423cc4e6, 0x42604354, 0x427ef922, 0x42957243,
        0x42b6ec22, 0x42c80000, 0x00000000, 0x00000000,
    ];
    for (index, &value) in RELATIVE_POWER_AUX.iter().enumerate() { put_u32(out, 0x1a64 + index * 4, value); }
    let policy = m5_policy_source(out)?;
    const INITIAL: &[(usize, u32)] = &[
        (0xd4, 0x3f828f5c),
        (0xd8, 0x3f828f5c),
        (0xdc, 0x3f828f5c),
        (0xe0, 0x3f828f5c),
        (0xe4, 0x3f828f5c),
        (0xe8, 0x3f828f5c),
        (0xec, 0x3f828f5c),
        (0xf0, 0x3f828f5c),
        (0xf4, 0x3f828f5c),
        (0xf8, 0x3f828f5c),
        (0xfc, 0x3f828f5c),
        (0x100, 0x3f828f5c),
        (0x104, 0x3f828f5c),
        (0x108, 0x3f828f5c),
        (0x9cc, 0x271),
        (0x9d8, 0x3f7f2e9f),
        (0x9e0, 0x3b516154),
        (0x9e8, 0x3ca59586),
        (0x9f4, 0x47c12200),
        (0x9f8, 0x40a90fdb),
        (0xa00, 0xbc576554),
        (0xa04, 0x28),
        (0xa08, J714_GPU_NUM_PERF_STATES * 100),
        (0xa0c, J714_GPU_NUM_PERF_STATES * 100),
        (M5_POLICY_MAXIMUM_POWER, 0x18244),
        (0xa4c, J714_GPU_NUM_PERF_STATES * 100),
        (0xa84, 0x8),
        (0xa90, 0x3f000000),
        (0xa98, 0x3f000000),
        (0xaa0, 0x3e0b4396),
        (0xaac, 0x47800000),
        (0xab0, 0x3e99999a),
        (0xabc, 0x28),
        (0xac0, J714_GPU_NUM_PERF_STATES * 100),
        (0xad0, 0x18244),
        (0xadc, 0x10),
        (0xae4, 0x5dc00),
        (0xb3c, 0x4b),
        (0xb44, 0x55),
        (0xb48, 0x32),
        (0xb4c, 0x6),
        (0xb50, 0x1),
        (0xb54, 0x6),
        (0xb7c, 0x42be0000),
        (0xb88, 0x414a1af3),
        (0xb8c, 0x64),
        (0xb90, J714_GPU_NUM_PERF_STATES * 100),
        (0xb94, 0x64),
        (0xba0, 0x4a),
        (0xba8, 0x1),
        (0xbd4, 0x64),
        (0xbf4, 0x401),
        (0xbf8, 0x6400),
        (0xbfc, 0xa00),
        (0xc00, 0x1f4000),
        (0xc04, 0x12c00),
        (0xc08, 0xfa000),
        (0xc0c, 0x12c00),
        (0xc10, 0x7d000),
        (0xc14, 0x12c00),
        (0xc18, 0x3e800),
        (0xc1c, 0x19000),
        (0xc20, 0x100),
        (0xc78, 0x1),
        (0x22ac, 0x47800000),
        (0x22b0, 0x42c80000),
        (0x22b4, 0x44a28000),
        (0x22b8, 0x654),
        (0x22cc, 0x64),
        (0x22d4, 0x42c80000),
        (0x22d8, J714_GPU_NUM_PERF_STATES * 100),
        (0x22e0, 0x3f4ccccd),
        (0x22e4, 0x3e4ccccd),
        (0x2328, 0x6fcc3fcc),
        (0x232c, 0x6fcc3fcc),
        (0x234c, 0x1f40),
        (0x2354, 0x4),
        (0x2368, 0x3f800000),
        (0x2370, 0x40ad5555),
        (0x237c, 0x47800000),
        (0x2380, 0x42080000),
        (0x238c, 0x28),
        (0x2390, J714_GPU_NUM_PERF_STATES * 100),
        (0x2394, J714_GPU_NUM_PERF_STATES * 100),
        (0x23a0, 0x2af8),
        (0x23d4, J714_GPU_NUM_PERF_STATES * 100),
        (0x2cec, 0x20),
        (0x2cf0, 0x42000006),
        (0x2cfc, 0x3),
        (0x2d24, 0x1f40),
        (0x2d2c, 0x4),
        (0x2d40, 0x3f800000),
        (0x2d48, 0x40855555),
        (0x2d54, 0x47800000),
        (0x2d58, 0x42080000),
        (0x2d64, 0x64),
        (0x2d68, J714_GPU_NUM_PERF_STATES * 100),
        (0x2d6c, J714_GPU_NUM_PERF_STATES * 100),
        (0x2d78, 0x2bc0),
        (0x2dac, J714_GPU_NUM_PERF_STATES * 100),
        (0x36c4, 0x20),
        (0x36c8, 0x42000006),
        (0x3fdc, 0xb8520000),
        (0x3fe0, 0x3f7e),
        (0x3fe4, 0xd70a0000),
        (0x3fe8, 0x3ba3),
        (0x3ff0, 0x43c8),
        (0x3ffc, 0x4780),
        (0x4000, 0x42c8),
        (0x4008, 0x384bac8),
        (0x400c, 0x5140000),
        (0x4010, 0x3e80000),
        (0x4018, 0x80000000),
        (0x401c, 0x26ac453b),
        (0x4050, 0x5140000),
        (0x406c, 0xc80000),
        (0x4124, J714_GPU_NUM_PERF_STATES * 100),
        (0x4138, 0x1),
        (0x41cc, 0x10001),
        (0x41d0, 0x40000),
        (0x41e8, 0x23f0000),
        (0x41ec, 0x10000),
        (0x41f0, 0x10000),
        (0x4208, 0x2400000),
        (0x420c, 0x10000),
        (0x4210, 0x10000),
        (0x4228, 0x2410000),
        (0x42d4, 0x640000),
        (0x42f8, 0x1),
        (0x438c, 0x10001),
        (0x4390, 0x40000),
        (0x43a8, 0x25b0000),
        (0x43ac, 0x10000),
        (0x43b0, 0x10000),
        (0x43c8, 0x25c0000),
        (0x43cc, 0x10000),
        (0x43d0, 0x10000),
        (0x43e8, 0x25d0000),
        (0x4494, 0x640000),
        (0x449c, 0x1),
        (0x44a4, 0x18244),
        (0x44a8, 0x18244),
        (0x44ac, 0x18244),
        (0x44bc, 0x3f800000),
        (0x44c0, 0x4),
        (0x44c4, 0x8),
        (0x44c8, 0x2ee00),
        (0x4598, 0x7c),
        (0x45a4, 0x3f77bdef),
        (0x45ac, 0x3d042108),
        (0x45b4, 0x3cf5c290),
        (0x45c0, 0x47800000),
        (0x45c4, 0x3f19999a),
        (0x45d0, 0x28),
        (0x45d4, J714_GPU_NUM_PERF_STATES * 100),
        (0x45d8, J714_GPU_NUM_PERF_STATES * 100),
        (0x45e0, 0x47c12200),
        (0x45e4, 0x18244),
        (0x45f0, 0xf8),
        (0x45f8, 0x5ad200),
        (0x4618, J714_GPU_NUM_PERF_STATES * 100),
        (0x4658, 0x1),
        (0x4728, 0x32),
        (0x472c, 0x1),
        (0x4734, 0x3f638e39),
        (0x4738, 0x3f2aaaab),
        (0x473c, 0x3de38e39),
        (0x4740, 0x3eaaaaab),
        (0x4744, 0xbecccccd),
        (0x4748, 0xbecccccd),
        (0x4750, 0x47800000),
        (0x4754, 0xc0a00000),
        (0x4758, 0xc0a00000),
        (0x4760, 0x64),
        (0x4764, J714_GPU_NUM_PERF_STATES * 100),
        (0x4768, 0x64),
        (0x4770, 0x45fa0000),
        (0x4774, 0x578),
        (0x477c, 0xe),
        (0x4780, 0x48),
        (0x4784, 0x18),
        (0x4788, 0x1a5e00),
        (0x4790, 0x8ca00),
        (0x479c, 0x47800000),
        (0x47c4, 0x1f40),
        (0x47c8, 0x4),
        (0x47cc, 0x9c4),
        (0x47d0, 0x258),
        (0x47d4, 0x2),
        (0x47d8, 0x4),
        (0x47dc, 0x32),
        (0x480c, 0x47800000),
        (0x481c, 0x28),
        (0x4820, J714_GPU_NUM_PERF_STATES * 100),
        (0x48ec, 0x1),
        (0x48f0, 0x1),
        (0x4910, 0xdac),
        (0x4914, 0x3e8),
        (0x4918, 0xbb8),
        (0x49b8, J714_GPU_NUM_PERF_STATES * 100),
        (0x49bc, J714_GPU_NUM_PERF_STATES * 100),
        (0x49c0, 0x64),
        (0x49c4, 0x20),
        (0x49cc, 0x1),
        (0x49d0, 0x1),
        (0x49fc, 0x1f4),
        (0x4a98, J714_GPU_NUM_PERF_STATES * 100),
        (0x4a9c, J714_GPU_NUM_PERF_STATES * 100),
        (0x4aa0, 0x64),
        (0x4aa4, 0x20),
        (0x4ac8, 0x4),
        (0x4ad4, 0x3f780000),
        (0x4adc, 0x3d000000),
        (0x4ae4, 0x40a00000),
        (0x4af0, 0x47800000),
        (0x4af4, 0x41700000),
        (0x4b00, 0x4b0),
        (0x4b04, J714_GPU_NUM_PERF_STATES * 100),
        (0x4b08, J714_GPU_NUM_PERF_STATES * 100),
        (0x4b14, J714_GPU_NUM_PERF_STATES * 100),
        (0x4b48, J714_GPU_NUM_PERF_STATES * 100),
        (0x4b94, 0x42c80000),
        (0x4ba4, 0x3),
        (0x4ba8, 0x6fcc3fcc),
        (0x4bac, 0x6fcc3fcc),
        (0x4bcc, 0x7d),
        (0x4bd0, 0x1),
        (0x11a24, 0x67305452),
        (0x11a28, 0x67315452),
        (0x11a6c, 0x72305452),
        (0x121a4, 0x1),
        (0x122e0, 0x186a),
        (0x121b0, 0x44d5c000),
        (0x121b4, 0x44d20000),
        (0x12230, 0x43140000),
        (0x12234, 0x43140000),
        (0x12280, 0x43d60000),
    ];
    for &(offset, value) in INITIAL { put_u32(policy, offset, value); }
    Ok(())
}

/// Initial controller inputs for J716c, applied on every part: the J714
/// defaults, including the relative power curves, with the reference part's leakage
/// values (clusters 0-3, base, AFR) and its maximum power (196098 mW), and the
/// found masks of its AON PTD records (RT0g and RT1g, then RT0r) next to their
/// tags.
pub(crate) fn encode_m5_policy_controller_defaults_j716c(out: &mut [u8]) -> Result<(), InitdataError> {
    encode_m5_policy_controller_defaults(out)?;
    let policy = m5_policy_source(out)?;
    const MAXIMUM_POWER: u32 = 196_098;
    const MAXIMUM_POWER_F32: u32 = 0x483f_8080;
    for offset in [M5_POLICY_MAXIMUM_POWER, 0xad0, 0x44a4, 0x44a8, 0x44ac, 0x45e4] {
        put_u32(policy, offset, MAXIMUM_POWER);
    }
    for offset in [0x9f4, 0x45e0] {
        put_u32(policy, offset, MAXIMUM_POWER_F32);
    }
    for (index, value) in [0x4524_9000, 0x451f_9000, 0x451f_9000, 0x4524_9000].into_iter().enumerate() {
        put_u32(policy, 0x121b0 + index * 4, value);
    }
    for index in 0..4 {
        put_u32(policy, 0x12230 + index * 4, 0x434d_8000);
    }
    put_u32(policy, 0x12280, 0x44b1_8000);
    put_u32(policy, 0x11a64, 3);
    put_u32(policy, 0x11a74, 1);
    Ok(())
}

/// Controller inputs for J775D: the J714 defaults, with the Ultra's power model over them. The
/// model covers the main and auxiliary operating points of both dies (64 cores, 110 C) with
/// synthetic leakage inputs (1350 per cluster core and per die auxiliary domain, 51 per cluster
/// SRAM), which hold for every J775D: P13 sums to 345262 mW. Then the relative power curves of
/// that model, the controllers' gains and utilization thresholds, and the temperature-sensor
/// channel masks of both dies (160 GPU and 8 auxiliary-domain channels; the hotspot set is both).
pub(crate) fn encode_m5_policy_controller_defaults_j775d(out: &mut [u8]) -> Result<(), InitdataError> {
    encode_m5_policy_controller_defaults(out)?;
    const RELATIVE_POWER_MAIN: [u32; 14] = [
        0x0000_0000, 0x4107_2435, 0x414b_7ecd, 0x4187_dfa6, 0x41be_759c, 0x41d6_f4a2, 0x41ff_340b,
        0x4215_4139, 0x4226_cc22, 0x4247_2db8, 0x426b_3fa4, 0x428b_aed3, 0x42b6_c65b, 0x42c8_0000,
    ];
    for (index, &value) in RELATIVE_POWER_MAIN.iter().enumerate() { put_u32(out, 0x19e4 + index * 4, value); }
    const RELATIVE_POWER_AUX: [u32; 14] = [
        0x0000_0000, 0x4106_2d7e, 0x4154_96b9, 0x4189_3d11, 0x41ba_e22e, 0x41d5_33ed, 0x4202_7bcd,
        0x421c_12dd, 0x4230_6915, 0x4250_6a36, 0x427d_e40c, 0x4294_0cc0, 0x42bd_bd8e, 0x42c8_0000,
    ];
    for (index, &value) in RELATIVE_POWER_AUX.iter().enumerate() { put_u32(out, 0x1a64 + index * 4, value); }
    let policy = m5_policy_source(out)?;
    const MAXIMUM_POWER: u32 = 345_262;
    const MAXIMUM_POWER_F32: u32 = 0x48a8_95c0;
    for offset in [M5_POLICY_MAXIMUM_POWER, 0xad0, 0x44a4, 0x44a8, 0x44ac, 0x45e4] {
        put_u32(policy, offset, MAXIMUM_POWER);
    }
    for offset in [0x9f4, 0x45e0] {
        put_u32(policy, offset, MAXIMUM_POWER_F32);
    }
    // Leakage: eight clusters' cores (1350.0) and SRAM (51.0), then each die's auxiliary domain.
    for index in 0..8 {
        put_u32(policy, 0x121b0 + index * 4, 0x44a8_c000);
        put_u32(policy, 0x12230 + index * 4, 0x424c_0000);
    }
    for index in 0..2 {
        put_u32(policy, 0x12280 + index * 4, 0x44a8_c000);
    }
    // The power controller's integral and proportional gains (0.08, 0.005), the second
    // controller's (0.01, 0.28), and the utilization thresholds 75 and 95.
    for (offset, value) in [(0xaa0, 0x3da3_d70b), (0xab0, 0x3ba3_d70a), (0x45b4, 0x3c23_d70b),
        (0x45c4, 0x3e8f_5c29), (0xb44, 75), (0xb48, 95)] {
        put_u32(policy, offset, value);
    }
    // The performance controllers' floor, P3, as state x 100 in the three floor words (the last
    // byte-packed in the boost block); HwData's relative-frequency tables are based at it too.
    for offset in [0xb94, 0xbd4, 0xbf9] {
        put_u32(policy, offset, J775D_PERF_FLOOR as u32 * 100);
    }
    // The fast-active boost may continue while the GPU idles for 20 percent of a boost window
    // (byte-packed in the boost block) on the Ultra's core type; the default is 10.
    policy[0xbfd] = 20;
    // The AON temperature records the GPU's and the auxiliary domain's controllers read, with
    // each list's found mask: both dies' g0TR-g3TR and r0TR-r1TR, the six records of J775D's
    // AON table (encode_common26_aon_ptd).
    for (index, tag) in [0x6730_5452, 0x6731_5452, 0x6732_5452, 0x6733_5452].into_iter().enumerate() {
        put_u32(policy, 0x11a24 + index * 4, tag);
    }
    put_u32(policy, 0x11a64, 0xf);
    for (index, tag) in [0x7230_5452, 0x7231_5452].into_iter().enumerate() {
        put_u32(policy, 0x11a6c + index * 4, tag);
    }
    put_u32(policy, 0x11a74, 0x3);
    const DIE_CHANNELS: u64 = 0x6fcc_3fcc_6fcc_3fcc;
    for (offset, words) in [
        (0x2324, [0x6fcc_3fcc_0000_0000, DIE_CHANNELS, DIE_CHANNELS, DIE_CHANNELS, 0x6fcc_3fcc]),
        (0x2cfc, [0x0303_0303, 0, 0, 0, 0]),
        (0x4ba4, [0x6fcc_3fcc_0303_0303, DIE_CHANNELS, DIE_CHANNELS, DIE_CHANNELS, 0x6fcc_3fcc]),
    ] {
        for (index, word) in words.into_iter().enumerate() {
            put_u64(policy, offset + index * 8, word);
        }
    }
    Ok(())
}

#[kernel::macros::kunit_tests(asahi_g17_m5_core_counts)]
mod core_count_tests {
    use super::*;
    use kernel::alloc::{flags::GFP_KERNEL, KVec};

    const SHIFTED_BANDS: &[LayoutBand] = &[
        band(0x0000, 0x10a0, 0, Evidence::Inferred),
        band(0x10a0, 0x2680, 4, Evidence::Inferred),
        band(0x2680, 0x2840, 8, Evidence::Inferred),
    ];
    const SHIFTED_LAYOUT: M5Layout =
        M5Layout::new(ABI_ALLOCATION_SIZES_26A428_M5, SHIFTED_BANDS, &[]);
    const UNMAPPED_BANDS: &[LayoutBand] = &[band(0x0000, 0x1000, 0, Evidence::Inferred)];
    const UNMAPPED_LAYOUT: M5Layout =
        M5Layout::new(ABI_ALLOCATION_SIZES_26A428_M5, UNMAPPED_BANDS, &[]);

    fn filled_hw_data(byte: u8) -> KVec<u8> {
        KVec::from_elem(byte, M5_HW_DATA_SIZE, GFP_KERNEL).unwrap()
    }

    fn read_u32(bytes: &[u8], offset: usize) -> u32 {
        u32::from_le_bytes(bytes[offset..offset + 4].try_into().unwrap())
    }

    fn first_unexpected_nonzero(bytes: &[u8], first: usize, second: usize) -> Option<usize> {
        for (idx, &byte) in bytes.iter().enumerate() {
            let in_first = (first..first + 4).contains(&idx);
            let in_second = (second..second + 4).contains(&idx);
            if !in_first && !in_second && byte != 0 {
                return Some(idx);
            }
        }
        None
    }

    #[test]
    fn binned_and_full_parts_write_slots_and_enabled_separately() {
        let cases: &[(&M5Layout, &Board, u32, usize)] = &[
            (&M5_LAYOUT_26A428, &J813, 8, 0x2684),
            (&M5_LAYOUT_26A428, &J813_26B123, 8, 0x2684),
            (&M5_LAYOUT_26A428, &J704, 10, 0x2684),
            (&M5_LAYOUT_26A428, &J704_26B123, 10, 0x2684),
            (&M5_LAYOUT_26A428, &J714, 20, 0x268c),
            (&M5_LAYOUT_26A428, &J714, 16, 0x268c),
            (&M5_LAYOUT_26A428, &J716C, 40, 0x268c),
            (&M5_LAYOUT_26A428, &J716C, 32, 0x268c),
            (&M5_LAYOUT_26A428, &J775D, 64, 0x268c),
            (&M5_LAYOUT_26A428, &J775D, 80, 0x268c),
            (&M5_LAYOUT_26B123, &J775D, 64, 0x268c),
            (&M5_LAYOUT_26C5035, &J775D, 64, 0x268c),
        ];
        for &(layout, board, enabled, enabled_offset) in cases {
            let mut out = filled_hw_data(0);
            assert_eq!(set_m5_core_counts(layout, board, &mut out, enabled), Ok(()));
            assert_eq!(read_u32(&out, M5_HW_CORE_SLOTS), board.gpu_cores);
            assert_eq!(read_u32(&out, enabled_offset), enabled);
            assert_eq!(first_unexpected_nonzero(&out, M5_HW_CORE_SLOTS, enabled_offset), None);
        }
    }

    #[test]
    fn custom_hw_data_bands_relocate_both_core_counts() {
        let mut out = filled_hw_data(0);
        assert_eq!(set_m5_core_counts(&SHIFTED_LAYOUT, &J775D, &mut out, 64), Ok(()));
        assert_eq!(read_u32(&out, 0x10a8), 80);
        assert_eq!(read_u32(&out, 0x2694), 64);
        assert_eq!(first_unexpected_nonzero(&out, 0x10a8, 0x2694), None);

        let mut out = filled_hw_data(0);
        assert_eq!(set_m5_core_counts(&SHIFTED_LAYOUT, &J813, &mut out, 8), Ok(()));
        assert_eq!(read_u32(&out, 0x10a8), 10);
        assert_eq!(read_u32(&out, 0x268c), 8);
        assert_eq!(first_unexpected_nonzero(&out, 0x10a8, 0x268c), None);

        let mut out = filled_hw_data(0x55);
        assert_eq!(
            set_m5_core_counts(&UNMAPPED_LAYOUT, &J775D, &mut out, 64),
            Err(InitdataError::BufferSize),
        );
        assert!(out.iter().all(|&b| b == 0x55));
    }

    #[test]
    fn invalid_counts_and_sizes_leave_buffer_untouched() {
        let mut out = filled_hw_data(0x55);
        for &(board, bad_enabled) in &[(&J813, 0), (&J813, 11), (&J775D, 0), (&J775D, 81)] {
            assert_eq!(
                set_m5_core_counts(&M5_LAYOUT_26A428, board, &mut out, bad_enabled),
                Err(InitdataError::InterfaceMismatch),
            );
            assert!(out.iter().all(|&b| b == 0x55));
        }
        assert_eq!(
            set_m5_core_counts(
                &M5_LAYOUT_26A428,
                &J775D,
                &mut out[..M5_HW_DATA_SIZE - 4],
                64,
            ),
            Err(InitdataError::BufferSize),
        );
        assert!(out.iter().all(|&b| b == 0x55));
    }

    #[test]
    fn encode_then_set_core_counts_writes_native_values_end_to_end() {
        const BASE: u64 = 0xffff_fc20_0000_0000;
        const QOS: u64 = BASE + 0x1c_8000;
        const STRIDE: u64 = 0x2_8000;
        let mut aliases = [G17PKsmCompletionAliases { low: 0, high: 0 };
            M5_25G76_COMPLETION_QUEUE_COUNT];
        for (i, pair) in aliases.iter_mut().enumerate() {
            pair.low = 0x70_0184_8000 + i as u64 * STRIDE;
            pair.high = BASE + 0xc080_0000 + i as u64 * STRIDE;
        }

        for &(layout, board, enabled, enabled_offset) in &[
            (&M5_LAYOUT_26A428, &J775D, 64u32, 0x268cusize),
            (&M5_LAYOUT_26B123, &J775D, 64u32, 0x268cusize),
            (&M5_LAYOUT_26C5035, &J775D, 64u32, 0x268cusize),
            (&M5_LAYOUT_26A428, &J813, 8u32, 0x2684usize),
        ] {
            let perf = M5PerfRows::of_board(board);
            let windows = board.register_windows();
            let windows = &windows[..board.register_window_count()];
            let mut out = filled_hw_data(0);
            assert_eq!(
                encode_m5_hw_data(layout, board, &perf, aliases, QOS, windows, &mut out),
                Ok(()),
            );
            assert_eq!(read_u32(&out, M5_HW_CORE_SLOTS), 0);
            assert_eq!(read_u32(&out, enabled_offset), 0);
            assert_eq!(set_m5_core_counts(layout, board, &mut out, enabled), Ok(()));
            assert_eq!(read_u32(&out, M5_HW_CORE_SLOTS), board.gpu_cores);
            assert_eq!(read_u32(&out, 0x10dc), board.gpu_cores);
            assert_eq!(read_u32(&out, enabled_offset), enabled);
        }
    }
}

#[kernel::macros::kunit_tests(asahi_g17_j700_26b123)]
mod j700_26b123_tests {
    use super::*;
    use kernel::alloc::{flags::GFP_KERNEL, KVec};

    /// The J700's loader-filled GPU table: both perf-states tables in firmware order (MHz, mV),
    /// with every core voltage 5 mV off the board's, as another part's would be.
    fn j700_loader_table() -> [LoaderOpp; 16] {
        const ROWS: [(u64, u32); 16] = [
            (0, 125), (338, 605), (492, 630), (618, 650), (796, 695), (928, 745), (952, 800),
            (1056, 800), (1053, 845), (1170, 845), (1152, 885), (1278, 885), (1204, 905),
            (1338, 905), (1326, 975), (1470, 975),
        ];
        let mut table = [LoaderOpp::default(); 16];
        for (opp, (mhz, mv)) in table.iter_mut().zip(ROWS) {
            opp.hz = mhz * 1_000_000;
            opp.core_uv[0] = (if mhz == 0 { mv } else { mv - 5 }) * 1000;
            opp.sram_uv[0] = opp.core_uv[0].max(765_000);
            opp.cells = 1;
            opp.sram_cells = 1;
        }
        table
    }

    #[test]
    fn j700_26b123_is_the_common_graph_under_the_g17p_word() {
        let profile = J700_26B123.graph.profile;
        assert_eq!(profile, RootProfile::J700G17P26B123);
        assert_eq!(profile.version_word(), 0x0c8b_6339_8398_04c0);
        assert_eq!(
            RootProfile::J873G18G26B123.version_word() - profile.version_word(),
            0x8_0000
        );
        assert!(profile.is_common26());
        assert!(core::ptr::eq(
            profile.common26_layouts().unwrap(),
            RootProfile::J873G18G26B123.common26_layouts().unwrap()
        ));
        assert_eq!(J700_26B123.graph.policy_size, COMMON26B123_GRAPH.policy_size);
        assert_eq!(J700_26B123.graph.state_grids, COMMON26B123_GRAPH.state_grids);
        assert!(J700_26B123.j813_forms());
        assert!(!J714.j813_forms() && J813.j813_forms() && J813_26B123.j813_forms());
    }

    #[test]
    fn j700_takes_table_a_voltages_from_the_loader() {
        let table = j700_loader_table();
        let rows = M5PerfRows::with_loader_voltages(&J700_26B123, &table, None).unwrap();
        assert_eq!(rows.changed_states(&J700_26B123), 10);
        for (state, &row) in J700_LOADER_ROWS.iter().enumerate() {
            let core = table[row].core_uv[0] / 1000;
            assert_eq!(rows.states[state].0, J700_GPU_PERF_STATES[state].0);
            assert_eq!(rows.states[state].1[0], core);
            assert_eq!(rows.states[state].2[0], table[row].sram_uv[0] / 1000);
        }
    }

    #[test]
    fn j700_refuses_a_table_of_another_shape() {
        let table = j700_loader_table();
        // Only the main table's eleven rows: the board's rows name the full table's.
        assert_eq!(
            M5PerfRows::with_loader_voltages(&J700_26B123, &table[..11], None).err(),
            Some(LoaderOppError::Shape)
        );
        // A device tree without SRAM cells.
        let mut sram = table;
        sram[3].sram_cells = 0;
        assert_eq!(
            M5PerfRows::with_loader_voltages(&J700_26B123, &sram, None).err(),
            Some(LoaderOppError::Shape)
        );
        // Another part's bin is taken, a voltage far from the board's is not.
        let mut binned = table;
        binned[5].core_uv[0] -= 80_000;
        assert!(M5PerfRows::with_loader_voltages(&J700_26B123, &binned, None).is_ok());
        binned[5].core_uv[0] -= 40_000;
        assert_eq!(
            M5PerfRows::with_loader_voltages(&J700_26B123, &binned, None).err(),
            Some(LoaderOppError::Voltage(5))
        );
        // SRAM cells no loader filled, under the core voltages the device tree comes with.
        let mut unfilled = table;
        for opp in unfilled.iter_mut() {
            opp.sram_uv[0] = 0;
        }
        assert_eq!(
            M5PerfRows::with_loader_voltages(&J700_26B123, &unfilled, None).err(),
            Some(LoaderOppError::Voltage(0))
        );
        // Table B's frequency where table A's is due.
        let mut swapped = table;
        swapped.swap(6, 7);
        assert_eq!(
            M5PerfRows::with_loader_voltages(&J700_26B123, &swapped, None).err(),
            Some(LoaderOppError::State(6))
        );
        // The zero placeholders: nothing to take.
        assert_eq!(
            M5PerfRows::with_loader_voltages(&J700_26B123, &[LoaderOpp::default(); 16], None)
                .err(),
            Some(LoaderOppError::NotFilled)
        );
    }

    #[test]
    fn j700_26b123_starts_only_on_the_machines_voltages() {
        let table = j700_loader_table();
        let taken = M5PerfRows::with_loader_voltages(&J700_26B123, &table, None);
        assert!(M5PerfRows::or_board(&J700_26B123, taken).is_some());
        for why in [LoaderOppError::NotFilled, LoaderOppError::Shape, LoaderOppError::Voltage(0)] {
            assert!(M5PerfRows::or_board(&J700_26B123, Err(why)).is_none());
            assert!(M5PerfRows::or_board(&J813_26B123, Err(why)).is_some());
        }
    }

    #[test]
    fn j700_26b123_takes_the_g17p_allocation_table() {
        let graph = J700_26B123.graph;
        assert_eq!(ABI_ALLOCATION_SIZES_26B123_G17P.len(), 23);
        assert_eq!(graph.region_c_size, 0xe60);
        assert!(!graph.aon_ptd);
        // The common build keeps its 0xe80 region C and its AON PTD.
        assert_eq!(J813_26B123.graph.region_c_size, 0xe80);
        assert!(J813_26B123.graph.aon_ptd);
        // Region C and the AON PTD are objects of their own: both clusters are the common ones.
        assert_eq!(graph.shared.total, COMMON26B123_GRAPH.shared.total);
        assert_eq!(graph.shared.policy, COMMON26B123_GRAPH.shared.policy);
        assert_eq!(graph.private.total, COMMON26B123_GRAPH.private.total);
        assert_eq!(graph.bundle_view_offsets, COMMON26B123_GRAPH.bundle_view_offsets);
        assert_eq!(graph.work_ring_offsets, COMMON26B123_GRAPH.work_ring_offsets);
    }

    #[test]
    fn j700_26b123_policy_names_no_aon_ptd() {
        let layouts = J700_26B123.graph.profile.common26_layouts().unwrap();
        let relayout = layouts.relayout.as_ref().unwrap();
        let pointer = relocate_by_bands(relayout.policy_bands, COMMON26_POLICY_AON_PTD_PTR).unwrap();
        let tag = relocate_by_bands(relayout.policy_bands, 0x64e0).unwrap();
        let state = relocate_by_bands(relayout.policy_bands, COMMON26_POLICY_STATE_PTR).unwrap();
        let policy = layouts.shared.policy;
        let bindings = |aon_ptd| M5PolicyBindings {
            state: 0xffff_fc20_0002_0000, aon_ptd, boot_timestamp: 0,
        };
        let mut bundle = KVec::from_elem(0xa5u8, layouts.shared.brn_table, GFP_KERNEL).unwrap();

        encode_common26_bundle_policy(&J700_26B123, bindings(0), &mut bundle).unwrap();
        let word = |bytes: &[u8], offset: usize| {
            u64::from_le_bytes(bytes[offset..offset + 8].try_into().unwrap())
        };
        let read_u32 = |bytes: &[u8], offset: usize| {
            u32::from_le_bytes(bytes[offset..offset + 4].try_into().unwrap())
        };
        assert_eq!(word(&bundle, policy + pointer), 0);
        assert_eq!(read_u32(&bundle, policy + tag), 0);
        assert_eq!(word(&bundle, policy + state), 0xffff_fc20_0002_0000);

        // An AON object the build does not allocate is refused.
        assert_eq!(
            encode_common26_bundle_policy(&J700_26B123, bindings(0xffff_fc20_c07b_8000), &mut bundle).err(),
            Some(InitdataError::InterfaceMismatch)
        );
        // The common build still requires its AON PTD.
        assert_eq!(
            encode_common26_bundle_policy(&J813_26B123, bindings(0), &mut bundle).err(),
            Some(InitdataError::NullRequiredAddress)
        );
        encode_common26_bundle_policy(&J813_26B123, bindings(0xffff_fc20_c07b_8000), &mut bundle).unwrap();
        assert_eq!(word(&bundle, policy + pointer), 0xffff_fc20_c07b_8000);
        assert_ne!(read_u32(&bundle, policy + tag), 0);
    }

    #[test]
    fn j700_26b123_region_c_fits_its_allocation() {
        let mut region = [0u8; REGION_C_SIZE];
        encode_common26_board_region_c(&J700_26B123, &mut region).unwrap();
        assert!(region[0xe60..].iter().all(|byte| *byte == 0));
        // The J813's 25G76 tunables reach +0xe5c, +0xe60 in the common layout: past the G17P
        // build's region C.
        let j813_on_g17p = Board { graph: &COMMON26B123_G17P_GRAPH, ..J813_26B123 };
        assert_eq!(
            encode_common26_board_region_c(&j813_on_g17p, &mut region).err(),
            Some(InitdataError::BufferSize)
        );
        encode_common26_board_region_c(&J813_26B123, &mut region).unwrap();
    }

    #[test]
    fn j700_26b123_region_c_keeps_board_values() {
        let mut region = [0u8; REGION_C_SIZE];
        encode_common26_board_region_c(&J700_26B123, &mut region).unwrap();
        let word = |offset: usize| u32::from_le_bytes(region[offset..offset + 4].try_into().unwrap());
        // The common layout's enable word at +0x38 moves the J700's maximum power input from
        // +0x84 to +0x88.
        assert_eq!(word(0x38), 1);
        assert_eq!(word(0x88), 9550);
        assert_eq!(word(0x7c8), 2000);
    }

    #[test]
    fn j700_26b123_register_map_uses_60_slot_indices() {
        const G: u64 = J700_GPU_BASE;
        let expected_shifted = [
            (31, G + 0xd0_4000),
            (32, G + 0xd0_d000),
            (33, G + 0xd5_8000),
            (34, G + 0xd1_0000),
            (36, G + 0xd4_0000),
            (37, G + 0xd6_0000),
            (40, G + 0xe0_0000),
            (44, G + 0xe0_8000),
            (45, G + 0xe1_c000),
            (46, G + 0xe1_f800),
        ];
        for (slot, phys) in expected_shifted {
            let window = J700_REGISTER_WINDOWS
                .iter()
                .find(|w| w.slot == slot)
                .expect("shifted 26B123 slot present");
            assert_eq!(window.instances[0], phys);
        }
        for window in J700_REGISTER_WINDOWS {
            assert!(window.slot < COMMON26_HW_REGISTER_MAP_SLOTS);
            assert!(!J700_RESERVED_REGISTER_SLOTS.contains(&window.slot));
            assert_eq!(J700_HW_REGISTER_SLOT_FLAGS[window.slot], window.flag);
        }
        for &slot in &J700_RESERVED_REGISTER_SLOTS {
            assert!(slot < COMMON26_HW_REGISTER_MAP_SLOTS);
            assert_eq!(J700_HW_REGISTER_SLOT_FLAGS[slot], 2);
        }
    }

    #[test]
    fn j700_26b123_hw_data_encodes_ieee754_relative_ladders() {
        let mut out = KVec::with_capacity(M5_HW_DATA_SIZE, GFP_KERNEL).unwrap();
        out.resize(M5_HW_DATA_SIZE, 0, GFP_KERNEL).unwrap();
        let perf = M5PerfRows::of_board(&J700_26B123);
        let windows = J700_26B123.register_windows();
        let windows = &windows[..J700_26B123.register_window_count()];
        let mut aliases = [G17PKsmCompletionAliases { low: 0, high: 0 };
            M5_25G76_COMPLETION_QUEUE_COUNT];
        for (i, pair) in aliases.iter_mut().enumerate() {
            pair.low = 0x70_0184_8000 + i as u64 * 0x2_8000;
            pair.high = 0xffff_fc20_c080_0000 + i as u64 * 0x2_8000;
        }
        encode_m5_hw_data(
            &M5_LAYOUT_26A428,
            &J700_26B123,
            &perf,
            aliases,
            0xffff_fc20_001c_8000,
            windows,
            &mut out,
        )
        .unwrap();
        let word = |offset: usize| u32::from_le_bytes(out[offset..offset + 4].try_into().unwrap());
        // State 10 (top active state) encodes 100.0f32 (0x42c8_0000) in both ladders;
        // inactive state 11 stays zero.
        assert_eq!(word(COMMON26_HW_PERF_RELATIVE_A + 4), 15.0_f32.to_bits());
        assert_eq!(word(COMMON26_HW_PERF_RELATIVE_A + 10 * 4), 100.0_f32.to_bits());
        assert_eq!(word(COMMON26_HW_PERF_RELATIVE_A + 11 * 4), 0);
        assert_eq!(word(COMMON26_HW_PERF_RELATIVE_B + 4), 0);
        assert_eq!(word(COMMON26_HW_PERF_RELATIVE_B + 10 * 4), 100.0_f32.to_bits());
        assert_eq!(word(COMMON26_HW_PERF_RELATIVE_B + 11 * 4), 0);
        // Register map entry 44 (MTR) carries its physical base 0x4_80e0_8000.
        let slot44 = HW_REGISTER_MAP_OFFSET + 44 * HW_REGISTER_MAP_ENTRY_SIZE;
        let phys44 = u64::from_le_bytes(out[slot44..slot44 + 8].try_into().unwrap());
        assert_eq!(phys44, J700_GPU_BASE + 0xe0_8000);
        // G17P hardware-data overrides survive encode_m5_hw_data()'s non-inserted writes.
        assert_eq!(word(0x0ff4), 0x10);
        assert_eq!(word(0x1040), 4);
        assert_eq!(word(0x1044), 0);
        assert_eq!(word(0x10a4), 6);
        assert_eq!(word(0x2660), 4);
        assert_eq!(word(0x2684), 5);
        assert_eq!(word(0x2720), 1);
        assert_eq!(word(0x2724), 0);
    }

    #[test]
    fn compact_window_preserves_g17p_userspace_ranges_and_keeps_m5_full() {
        use crate::g17::buffer::{compact, BlockGeometry};

        // BlockGeometry::M5_COMPACT.start remains the 32-bit compact offset base on every board.
        assert_eq!(BlockGeometry::M5_COMPACT.start, 0x10_0000_0000);
        assert_eq!(compact::WINDOW, 0x10_0000_0000..0x11_0000_0000);
        assert_eq!(compact::WINDOW_BYTES, 1u64 << 32);

        // M5 (HAL300) boards keep the entire 4 GiB compact aperture untouched.
        for board in [&J714, &J716C, &J775D, &J813, &J813_26B123, &J704, &J704_26B123] {
            assert_eq!(board.compact_window(), BlockGeometry::M5_COMPACT);
            assert_eq!(board.compact_window_bytes(), 1u64 << 32);
            assert!(!board.default_render_resources());
            assert!(!board.g17p_regs());
        }

        // J700 (G17P HAL200) uses +32 MiB..+2 GiB (AGX_G17P_VDM_ALIAS_RESERVED_START..END),
        // strictly disjoint from Mesa's native render context (+0..+512 KiB) and both VDM alias
        // heap ranges (+8..+32 MiB and +2..+4 GiB).
        let j700 = J700_26B123.compact_window();
        assert_eq!(j700, 0x10_0200_0000..0x10_8000_0000);
        assert_eq!(J700_26B123.compact_window_bytes(), 0x7e00_0000);
        assert!(J700_26B123.default_render_resources());
        assert!(J700_26B123.g17p_regs());
        let mesa_ranges = [
            0x10_0000_0000u64..0x10_0008_0000u64,
            0x10_0080_0000u64..0x10_0200_0000u64,
            0x10_8000_0000u64..0x11_0000_0000u64,
        ];
        for r in mesa_ranges {
            assert!(j700.end <= r.start || j700.start >= r.end);
        }
        assert!(j700.start >= BlockGeometry::M5_COMPACT.start);
        assert!(j700.end <= BlockGeometry::M5_COMPACT.end);
        for object in compact::PairObject::ALL {
            assert_eq!(j700.start % object.align(), 0);
        }
    }
}
