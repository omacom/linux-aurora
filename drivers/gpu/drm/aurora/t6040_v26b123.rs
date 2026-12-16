// SPDX-License-Identifier: GPL-2.0-only

//! HAL200 (26B123) merged-root InitData and T6040 calibration.
//! Write directly into firmware buffers to keep large objects off the stack.

use crate::abi::{put_u16, put_u32, put_u64};
use crate::chip::{PAGE_MASK, PAGE_SHIFT, PAGE_SIZE};
use kernel::error::code::EINVAL;
use kernel::error::Result;

pub(crate) const ROOT_VER_V26B123_HAL200: u64 = 0x0c8b_6339_8398_04c0;

pub(crate) const V26B123_PRIV_CLUSTER_SIZE: usize = 0xd4000;
pub(crate) const STATUS_B_OFF: usize = 0x1_0000;
pub(crate) const STATUS_A_OFF: usize = 0x1_f180;
pub(crate) const CONFIG_OFF: usize = 0xd_3440;
pub(crate) const MAIN_HEADER_OFF: usize = 0x8000;

pub(crate) const STATUS_B_FWCTL_STATE_OFF: usize = 0x48e0;
pub(crate) const STATUS_B_FWCTL_RING_OFF: usize = 0x48e8;
pub(crate) const FWCTL_RING_OFF: u64 = 0x40;

pub(crate) const V26B123_BUNDLE_SIZE: usize = 0x34000;
pub(crate) const WORK_RINGS_OFF: usize = 0xc5c0;
pub(crate) const WORK_RING_SIZE: usize = 0x1800;
pub(crate) const MAIN_CONFIG_OFF: usize = 0x1e5c0;
pub(crate) const MAIN_CONFIG_SIZE: usize = 0x4c0;
pub(crate) const DEVCTL_RING_OFF: usize = 0x1ea80;

pub(crate) const V26B123_HWDATA_SIZE: usize = 0x2850;
pub(crate) const V26B123_HWDATA_ALLOC_SIZE: usize = 0x4000;
pub(crate) const V26B123_POWER_CONFIG_SIZE: usize = 0x6c48;
pub(crate) const V26B123_POWER_CONFIG_ALLOC_SIZE: usize = 0x8000;
pub(crate) const V26B123_POWER_STATE_SIZE: usize = 0x6d8;
pub(crate) const V26B123_POWER_STATE_ALLOC_SIZE: usize = 0x4000;
pub(crate) const V26B123_REGION_C_SIZE: usize = 0x1000;
pub(crate) const V26B123_AON_TABLE_SIZE: usize = 0xe4;
pub(crate) const V26B123_MERGED_ROOT_SIZE: usize = 0xc8;

pub(crate) const V26B123_REGION_C_EFFORT_OFF: usize = 0x00e8;
pub(crate) const V26B123_REGION_C_EFFORT_ZERO_OFF: usize = 0x00ec;
pub(crate) const V26B123_REGION_C_POWER_ASSERT_TALLY_OFF: usize = 0x0e55;

pub(crate) const V26B123_REGISTER_MAP_OFF: usize = 0x640;
pub(crate) const V26B123_REGISTER_MAP_SLOTS: usize = 60;
pub(crate) const V26B123_REGISTER_MAP_ENTRY_SIZE: usize = 0x28;
pub(crate) const V26B123_REGISTER_MAP_SIZE: usize =
    V26B123_REGISTER_MAP_SLOTS * V26B123_REGISTER_MAP_ENTRY_SIZE;

pub(crate) const GPTBAT_PHYS: u64 = 0x2_88d6_0000;
pub(crate) const GPTBAT_SIZE: u32 = 0x8000;

pub(crate) const PM_METRICS_VA: u64 = 0x10_0008_0000;
pub(crate) const PM_METRICS_SIZE: usize = 0x8000;

pub(crate) const T6040_DEFAULT_SGX_PHYS: u64 = 0x2_8800_0000;
pub(crate) const V26B123_MMIO_APERTURE: u64 = 0xffff_fc21_8000_0000;
pub(crate) const V26B123_TIMESTAMP_WINDOW_VA: u64 = 0xffff_fc21_8140_0000;

pub(crate) const V26B123_KW_POWER_STATE: u64 = 0x17_0000;
pub(crate) const V26B123_KW_VIEWS: [u64; 5] =
    [0x41_4000, 0x40_0000, 0x40_4000, 0x40_8000, 0x40_c000];
pub(crate) const V26B123_KW_FIRMWARE_AREA: u64 = 0x41_0000;
pub(crate) const V26B123_KW_AON_TABLE: u64 = 0xc050_0000;

pub(crate) const V26B123_PERF_STATES: usize = 11;
pub(crate) const V26B123_PERF_LANES: usize = 16;
pub(crate) const V26B123_RAW_OPPS: usize = 16;
pub(crate) const V26B123_AUX_PERF_STATES: usize = 16;
pub(crate) const V26B123_AON_MAX_ROWS: usize = 19;

pub(crate) const V26B123_WORK_CHANNELS: usize = 12;
pub(crate) const V26B123_CONTROL_STATE_OFF: usize = 0x300;
pub(crate) const SKSM_INIT_BUFFER_MANAGER_TAG: u32 = 5;
pub(crate) const SKSM_INIT_BUFFER_MANAGER_SIZE: usize = 0x18;

const POWER_TEMP_SENSOR_MASK: u32 = 0x2a22_2aa2;

// Shared slots include reserved entries without mappings.
pub(crate) const V26B123_SHARED_SLOTS: [usize; 38] = [
    0, 2, 3, 5, 6, 7, 8, 9, 11, 12, 17, 20, 22, 25, 26, 27, 31, 32, 33, 34, 35, 36, 37, 38, 39, 40,
    42, 43, 44, 45, 46, 47, 48, 52, 53, 54, 55, 58,
];

pub(crate) const fn v26b123_register_slot(old: usize) -> Option<usize> {
    match old {
        0 | 3 | 4 | 9..=12 | 14 | 15 | 17 | 20 | 22 => Some(old),
        26 | 28 | 29 | 31..=35 | 37 | 39..=41 | 43 => Some(old + 5),
        _ => None,
    }
}

// Firmware groups channels by three engines and reverses the four priorities.
pub(crate) const fn v26b123_work_slot(channel: usize) -> usize {
    (channel % 3) * 4 + (3 - channel / 3)
}

pub(crate) const fn v26b123_work_state_offset(channel: usize) -> usize {
    v26b123_work_slot(channel) * 0x40
}

pub(crate) const fn v26b123_work_ring_rel_offset(channel: usize) -> usize {
    v26b123_work_slot(channel) * WORK_RING_SIZE
}

pub(crate) const fn v26b123_work_ring_offset(channel: usize) -> usize {
    WORK_RINGS_OFF + v26b123_work_ring_rel_offset(channel)
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub(crate) struct V26b123Window {
    pub(crate) slot: usize,
    pub(crate) phys: u64,
    pub(crate) va: u64,
    pub(crate) size: u32,
    pub(crate) instances: u32,
    pub(crate) phys_stride: u64,
    pub(crate) tag: u64,
    pub(crate) flags: u32,
    pub(crate) sgx_rel: bool,
}

impl V26b123Window {
    #[rustfmt::skip]
    const fn single(slot: usize, phys: u64, va_off: u64, size: u32, tag: u64,
                    flags: u32, sgx_rel: bool) -> Self {
        Self {
            slot, phys, va: V26B123_MMIO_APERTURE + va_off, size,
            instances: 1, phys_stride: 0, tag, flags, sgx_rel,
        }
    }

    const fn multi(mut self, instances: u32, phys_stride: u64) -> Self {
        self.instances = instances;
        self.phys_stride = phys_stride;
        self
    }

    pub(crate) const fn resolved_phys(&self, sgx_phys: u64) -> Option<u64> {
        if !self.sgx_rel || sgx_phys == 0 || sgx_phys == T6040_DEFAULT_SGX_PHYS {
            return Some(self.phys);
        }
        match self.phys.checked_sub(T6040_DEFAULT_SGX_PHYS) {
            Some(rel) => sgx_phys.checked_add(rel),
            None => None,
        }
    }

    /// Page-aligned (physical base, GPU VA, span) for one instance.
    pub(crate) const fn mapping(&self, instance: u32, sgx_phys: u64) -> Option<(u64, u64, u64)> {
        let Some(base) = self.resolved_phys(sgx_phys) else {
            return None;
        };
        let Some(offset) = self.phys_stride.checked_mul(instance as u64) else {
            return None;
        };
        let Some(phys) = base.checked_add(offset) else {
            return None;
        };
        let Some(va) = self.va.checked_add(self.size as u64 * instance as u64) else {
            return None;
        };
        if (phys ^ va) & !PAGE_MASK != 0 || va.checked_add(self.size as u64).is_none() {
            return None;
        }
        Some((phys & PAGE_MASK, va & PAGE_MASK, self.span(phys)))
    }

    const fn span(&self, phys: u64) -> u64 {
        ((phys & !PAGE_MASK) + self.size as u64 + !PAGE_MASK) & PAGE_MASK
    }
}

pub(crate) const T6040_REGISTER_WINDOWS: [V26b123Window; 25] = [
    V26b123Window::single(0, 0x5_0241_4000, 0x20_0000, 0x4000, 0, 2, false),
    V26b123Window::single(3, 0x2_201c_4000, 0x20_8000, 0x1_8000, 0, 2, false).multi(4, 0x200_0000),
    V26b123Window::single(4, 0x5_0244_c000, 0x26_c000, 0x4000, 0, 0, false),
    V26b123Window::single(9, 0x5_003d_0000, 0x27_4000, 0x4000, 0, 2, false),
    V26b123Window::single(10, 0x5_003c_0000, 0x27_c000, 0x4000, 0, 0, false),
    V26b123Window::single(11, 0x5_003d_8000, 0x28_4000, 0x4000, 0, 2, false),
    V26b123Window::single(12, 0x4_8565_c000, 0x28_c000, 0x4000, 0, 2, false),
    V26b123Window::single(14, 0x5_0040_0000, 0x29_4000, 0x1_0000, 0, 0, false),
    V26b123Window::single(15, 0x5_0cdc_0000, 0x2a_8000, 0x4000, 0, 0, false),
    V26b123Window::single(17, 0x2_8800_0000, 0x2b_0000, 0x2_1400, 0, 2, true),
    V26b123Window::single(20, 0x2_8b00_0000, 0x2d_8000, 0x4_0000, 0, 2, true).multi(4, 0x20_0000),
    V26b123Window::single(22, 0x2_8900_0000, 0x3d_c000, 0x8000, 0, 2, true),
    V26b123Window::single(26, 0x2_88d0_4000, 0x3e_8000, 0x8000, 0xd0_4000, 2, true),
    V26b123Window::single(28, 0x2_88d5_8000, 0x3f_4000, 0x8000, 0xd5_8000, 2, true),
    V26b123Window::single(29, 0x2_88d1_0000, 0x40_0000, 0x4000, 0xd1_0000, 2, true),
    V26b123Window::single(31, 0x2_88d4_0000, 0x40_8000, 0x4000, 0xd4_0000, 2, true),
    V26b123Window::single(32, 0x2_88d6_0000, 0x41_0000, 0x2_0000, 0xd6_0000, 2, true),
    V26b123Window::single(33, 0x2_88d4_4000, 0x43_4000, 0x4000, 0xd4_4000, 2, true),
    V26b123Window::single(34, 0x2_88d4_c000, 0x43_c000, 0x200, 0xd4_c000, 2, true),
    V26b123Window::single(35, 0x2_88e0_0000, 0x44_4000, 0x4000, 0xe0_0000, 2, true),
    V26b123Window::single(37, 0x2_88e4_0000, 0x44_c000, 0x4000, 0xe4_0000, 2, true),
    V26b123Window::single(39, 0x2_88e0_8000, 0x45_4000, 0x8000, 0, 2, true),
    V26b123Window::single(40, 0x2_88e1_c000, 0x46_0000, 0x4000, 0xe1_c000, 2, true),
    V26b123Window::single(41, 0x2_88e1_f800, 0x46_b800, 0x4000, 0, 2, true),
    V26b123Window::single(43, 0x2_88e6_0000, 0x47_4000, 0x58, 0xe6_0000, 2, true),
];

/// Four-cluster T6041 (M4 Max) 26B123 register map (8 MCC default; `apply_mcc` resizes slot 3
/// and shifts following VAs to 6 MCC for 32-core parts via `apple,active-mcc-bit-vector`).
pub(crate) const T6041_REGISTER_WINDOWS: [V26b123Window; 25] = [
    V26b123Window::single(0, 0x5_0241_4000, 0x20_0000, 0x4000, 0, 2, false),
    V26b123Window::single(3, 0x2_201c_4000, 0x20_8000, 0x1_8000, 0, 2, false).multi(8, 0x200_0000),
    V26b123Window::single(4, 0x5_0244_c000, 0x2c_c000, 0x4000, 0, 0, false),
    V26b123Window::single(9, 0x5_003d_0000, 0x2d_4000, 0x4000, 0, 2, false),
    V26b123Window::single(10, 0x5_003c_0000, 0x2d_c000, 0x4000, 0, 0, false),
    V26b123Window::single(11, 0x5_003d_8000, 0x2e_4000, 0x4000, 0, 2, false),
    V26b123Window::single(12, 0x4_8565_c000, 0x2e_c000, 0x4000, 0, 2, false),
    V26b123Window::single(14, 0x5_0040_0000, 0x2f_4000, 0x1_0000, 0, 0, false),
    V26b123Window::single(15, 0x5_0cdc_0000, 0x30_8000, 0x4000, 0, 0, false),
    V26b123Window::single(17, 0x2_8800_0000, 0x31_0000, 0x2_1400, 0, 2, true),
    V26b123Window::single(20, 0x2_8b00_0000, 0x33_8000, 0x4_0000, 0, 2, true).multi(4, 0x20_0000),
    V26b123Window::single(22, 0x2_8900_0000, 0x43_c000, 0x8000, 0, 2, true),
    V26b123Window::single(26, 0x2_88d0_4000, 0x44_8000, 0x8000, 0xd0_4000, 2, true),
    V26b123Window::single(28, 0x2_88d5_8000, 0x45_4000, 0x8000, 0xd5_8000, 2, true),
    V26b123Window::single(29, 0x2_88d1_0000, 0x46_0000, 0x4000, 0xd1_0000, 2, true),
    V26b123Window::single(31, 0x2_88d4_0000, 0x46_8000, 0x4000, 0xd4_0000, 2, true),
    V26b123Window::single(32, 0x2_88d6_0000, 0x47_0000, 0x2_0000, 0xd6_0000, 2, true),
    V26b123Window::single(33, 0x2_88d4_4000, 0x49_4000, 0x4000, 0xd4_4000, 2, true),
    V26b123Window::single(34, 0x2_88d4_c000, 0x49_c000, 0x200, 0xd4_c000, 2, true),
    V26b123Window::single(35, 0x2_88e0_0000, 0x4a_4000, 0x4000, 0xe0_0000, 2, true),
    V26b123Window::single(37, 0x2_88e4_0000, 0x4a_c000, 0x4000, 0xe4_0000, 2, true),
    V26b123Window::single(39, 0x2_88e0_8000, 0x4b_4000, 0x8000, 0, 2, true),
    V26b123Window::single(40, 0x2_88e1_c000, 0x4c_0000, 0x4000, 0xe1_c000, 2, true),
    V26b123Window::single(41, 0x2_88e1_f800, 0x4c_b800, 0x4000, 0, 2, true),
    V26b123Window::single(43, 0x2_88e6_0000, 0x4d_4000, 0x58, 0xe6_0000, 2, true),
];

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub(crate) struct V26b123AonSensor {
    pub(crate) key: [u8; 4],
    pub(crate) selector: u32,
    pub(crate) config: u32,
}

#[rustfmt::skip]
pub(crate) const T6040_AON_SENSORS: [V26b123AonSensor; 3] = [
    V26b123AonSensor { key: *b"g0TR", selector: 0x006b_0001, config: 0x1401 },
    V26b123AonSensor { key: *b"g1TR", selector: 0x00b5_0001, config: 0x1401 },
    V26b123AonSensor { key: *b"r0TR", selector: 0x00c1_0001, config: 0x1401 },
];

pub(crate) const T6041_AON_KEYS: [u32; 5] = [
    u32::from_be_bytes(*b"g0TR"),
    u32::from_be_bytes(*b"g1TR"),
    u32::from_be_bytes(*b"g2TR"),
    u32::from_be_bytes(*b"g3TR"),
    u32::from_be_bytes(*b"r0TR"),
];

#[rustfmt::skip]
pub(crate) const T6041_AON_SENSORS: [V26b123AonSensor; 5] = [
    V26b123AonSensor { key: *b"g0TR", selector: 0x00c2_0001, config: 0x1401 },
    V26b123AonSensor { key: *b"g1TR", selector: 0x0097_0001, config: 0x1401 },
    V26b123AonSensor { key: *b"g2TR", selector: 0x0092_0001, config: 0x1401 },
    V26b123AonSensor { key: *b"g3TR", selector: 0x00c7_0001, config: 0x1401 },
    V26b123AonSensor { key: *b"r0TR", selector: 0x012c_0001, config: 0x1401 },
];

pub(crate) fn v26b123_check_aon_keys(table: &[u32; 15]) -> bool {
    T6041_AON_KEYS.iter().enumerate().all(|(i, &key)| table[i * 3] == key)
}

pub(crate) fn v26b123_aon_sensors_from_table(table: &[u32; 15]) -> [V26b123AonSensor; 5] {
    core::array::from_fn(|i| V26b123AonSensor {
        key: table[i * 3].to_be_bytes(),
        selector: table[i * 3 + 1],
        config: table[i * 3 + 2],
    })
}

/// Four-cluster T6041 power configuration words that differ from the two-cluster 25G83 base.
pub(crate) const T6041_POWER_CONFIG_WORDS: &[(usize, u32, usize)] = &[
    (0x3b5c, 0x2a22_2aa2, 1),
    (0x6328, u32::from_be_bytes(*b"g2TR"), 1),
    (0x632c, u32::from_be_bytes(*b"g3TR"), 1),
    (0x6360, 0x5, 1),
];

pub(crate) struct V26b123SocProfile {
    pub(crate) windows: &'static [V26b123Window; 25],
    pub(crate) aon_sensors: &'static [V26b123AonSensor],
    pub(crate) power_overlay: &'static [(usize, u32, usize)],
    pub(crate) hwdata_overrides: &'static [(usize, u32)],
    pub(crate) power_state_overrides: &'static [(usize, u32)],
    pub(crate) region_c: &'static V26b123RegionCConfig,
}

pub(crate) const T6040_PROFILE: V26b123SocProfile = V26b123SocProfile {
    windows: &T6040_REGISTER_WINDOWS,
    aon_sensors: &T6040_AON_SENSORS,
    power_overlay: &[],
    hwdata_overrides: &T6040_HWDATA_OVERRIDES,
    power_state_overrides: &T6040_POWER_STATE_OVERRIDES,
    region_c: &T6040_REGION_C,
};

pub(crate) const T6041_PROFILE: V26b123SocProfile = V26b123SocProfile {
    windows: &T6041_REGISTER_WINDOWS,
    aon_sensors: &T6041_AON_SENSORS,
    power_overlay: T6041_POWER_CONFIG_WORDS,
    hwdata_overrides: &[],
    power_state_overrides: &[],
    region_c: &T6040_REGION_C,
};

pub(crate) fn v26b123_profile(clusters: usize) -> Result<&'static V26b123SocProfile> {
    match clusters {
        2 => Ok(&T6040_PROFILE),
        4 => Ok(&T6041_PROFILE),
        _ => Err(EINVAL),
    }
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub(crate) struct V26b123RegionCConfig {
    pub(crate) unk_54: u16,
    pub(crate) unk_78: [u32; 3],
    pub(crate) max_power_mw: u32,
    pub(crate) unk_9c: u32,
    pub(crate) unk_a0: u32,
    pub(crate) unk_7c4: u32,
    pub(crate) unk_9e0: [u32; 8],
}

#[rustfmt::skip]
pub(crate) const T6040_REGION_C: V26b123RegionCConfig = V26b123RegionCConfig {
    unk_54: 0x0fa0,
    unk_78: [1, 0, 0],
    max_power_mw: 0,
    unk_9c: 0,
    unk_a0: 0,
    unk_7c4: 1500,
    unk_9e0: [
        1, 0x0102_0200, 0x010a_2801, 0x2802_0101,
        0x0101_010a, 0x010a_2802, 0x2801_0101, 0x0001_010a,
    ],
};

#[rustfmt::skip]
pub(crate) const T6040_POWER_STATE_OVERRIDES: [(usize, u32); 6] = [
    (0x014, 0x3d25_bea1), (0x018, 0x3f4f_2e49), (0x0d8, 0x4214_0000), (0x0dc, 0x414e_eeee),
    (0x130, 0x3ecf_2e49), (0x134, 0x3e3b_d7b3),
];

pub(crate) const T6040_HWDATA_OVERRIDES: [(usize, u32); 1] = [(0x10d4, 19)];

#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub(crate) struct V26b123Opp {
    pub(crate) freq_hz: u64,
    pub(crate) volt_uv: [u32; V26B123_PERF_LANES],
    pub(crate) cells: usize,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) struct V26b123Calibration {
    pub(crate) states_a: [u8; V26B123_PERF_STATES],
    pub(crate) states_b: [u8; V26B123_PERF_STATES],
    pub(crate) relative_a: [u32; V26B123_PERF_STATES],
    pub(crate) relative_b: [u32; V26B123_PERF_STATES],
    pub(crate) sram_min_mv: u32,
    pub(crate) leakage: [u32; 56],
    pub(crate) max_power_mw: u32,
    pub(crate) active_mcc_mask: Option<u32>,
    pub(crate) aon_table: Option<[u32; 15]>,
    pub(crate) clusters: usize,
    pub(crate) core_mask: u64,
    pub(crate) base_pstate: usize,
}

pub(crate) type T6040Calibration = V26b123Calibration;

fn require(valid: bool) -> Result {
    valid.then_some(()).ok_or(EINVAL)
}

pub(crate) fn v26b123_active_11(
    raw: &[u32; V26B123_RAW_OPPS],
) -> Result<[u32; V26B123_PERF_STATES]> {
    require(raw[V26B123_PERF_STATES..].iter().all(|&v| v == 0))?;
    raw[..V26B123_PERF_STATES].try_into().map_err(|_| EINVAL)
}

pub(crate) fn v26b123_parse_perf_map(
    raw: &[u32; V26B123_RAW_OPPS],
) -> Result<[u8; V26B123_PERF_STATES]> {
    let vals = v26b123_active_11(raw)?;
    require(vals[0] == 0 && vals[V26B123_PERF_STATES - 1] == V26B123_RAW_OPPS as u32 - 1)?;
    require(vals.windows(2).all(|p| p[0] < p[1]))?;
    Ok(vals.map(|v| v as u8))
}

pub(crate) fn v26b123_relative_valid(values: &[u32; V26B123_PERF_STATES]) -> bool {
    values[0] == 0 && values[V26B123_PERF_STATES - 1] == 100 && values.is_sorted()
}

impl V26b123Calibration {
    pub(crate) fn check_cores(&self, masks: &[u32]) -> Result {
        require(masks.len() == self.clusters && masks.len() <= u64::BITS.div_ceil(10) as usize)?;
        for (i, &mask) in masks.iter().enumerate() {
            require(mask == ((self.core_mask >> (10 * i)) & 0x3ff) as u32)?;
        }
        Ok(())
    }

    pub(crate) fn check_opps(&self, opps: &[V26b123Opp]) -> Result {
        require(opps.len() == V26B123_RAW_OPPS && opps[0].freq_hz == 0)?;
        require((1..=V26B123_PERF_LANES).contains(&self.clusters))?;
        require(self.base_pstate < V26B123_PERF_STATES)?;
        require(opps.iter().all(|opp| opp.cells == self.clusters))?;
        for map in [&self.states_a, &self.states_b] {
            let mut previous = 0u64;
            for &index in &map[1..] {
                let opp = opps.get(usize::from(index)).ok_or(EINVAL)?;
                let mhz = opp.freq_hz / 1_000_000;
                require(mhz > previous)?;
                for &uv in &opp.volt_uv[..self.clusters] {
                    require((400_000..=1_300_000).contains(&uv))?;
                }
                previous = mhz;
            }
        }
        let freq = |i: u8| {
            opps.get(usize::from(i))
                .map(|o| o.freq_hz / 1_000_000)
                .ok_or(EINVAL)
        };
        let base = freq(self.states_a[self.base_pstate])?;
        let top = freq(self.states_a[V26B123_PERF_STATES - 1])?;
        require(top > base)?;
        for (i, &index) in self.states_a.iter().enumerate() {
            let mhz = freq(index)?;
            let expected = if i < self.base_pstate {
                0
            } else {
                100 * mhz.checked_sub(base).ok_or(EINVAL)? / (top - base)
            };
            require(u64::from(self.relative_b[i]) == expected)?;
        }
        Ok(())
    }

    pub(crate) fn apply_mcc(&self, windows: &mut [V26b123Window], sgx_phys: u64) -> Result {
        let Some(mask) = self.active_mcc_mask else {
            return Ok(());
        };
        let instances = mask.count_ones();
        let mut slots = windows.iter().enumerate().filter(|(_, w)| w.slot == 3);
        let (index, _) = slots.next().ok_or(EINVAL)?;
        require(instances != 0 && slots.next().is_none())?;
        let slot = &mut windows[index];
        let old = core::mem::replace(&mut slot.instances, instances);
        slot.mapping(instances - 1, sgx_phys).ok_or(EINVAL)?;
        let span = slot.span(slot.phys);
        let size = span * u64::from(instances);
        let end = slot.va.checked_add(size).ok_or(EINVAL)?;
        let change = u64::from(instances.abs_diff(old));
        let delta = span.checked_mul(change).ok_or(EINVAL)?;
        for window in &mut windows[index + 1..] {
            window.va = if instances >= old {
                window.va.checked_add(delta)
            } else {
                window.va.checked_sub(delta)
            }
            .ok_or(EINVAL)?;
            require(window.va >= end)?;
        }
        Ok(())
    }
}

// Both conversions round halfway magnitudes up, as in asahi/float.rs. Add the
// implicit bit to an exponent biased one lower so a carry renormalizes the result.
pub(crate) const fn u32_to_f32_bits(v: u32) -> u32 {
    if v == 0 {
        return 0;
    }
    let shift = v.leading_zeros();
    let mantissa = ((v << shift) as u64 + 0x80) >> 8;
    ((127 + 31 - shift - 1) << 23) + mantissa as u32
}

pub(crate) const fn neg_1000_div_u32_f32_bits(v: u32) -> u32 {
    if v == 0 {
        return 0xff80_0000;
    }
    // Divide by the rounded f32 denominator. Normalize 1000 (exponent 9)
    // one bit further when its significand is smaller. All results are normal.
    let bits = u32_to_f32_bits(v);
    let den = ((bits & 0x7f_ffff) | 0x80_0000) as u64;
    let shift = (den > 1000 << (23 - 9)) as u32;
    let exp = 2 * 127 + 9 - (bits >> 23) - shift;
    let num = 1000u64 << (2 * 23 - 9 + shift);
    0x8000_0000 | (((exp - 1) << 23) + ((num + den / 2) / den) as u32)
}

fn words(dst: &mut [u8], off: usize, values: &[u32]) {
    for (i, &value) in values.iter().enumerate() {
        put_u32(dst, off + 4 * i, value);
    }
}

fn pointers(dst: &mut [u8], off: usize, values: &[u64]) {
    for (i, &value) in values.iter().enumerate() {
        put_u64(dst, off + 8 * i, value);
    }
}

fn apply_override_words(dst: &mut [u8], overrides: &[(usize, u32)]) -> Result {
    for &(off, val) in overrides {
        require(off & 3 == 0 && off <= dst.len() - 4)?;
        put_u32(dst, off, val);
    }
    Ok(())
}

/// Map each instance via map_fn(va, phys, span, flags), then publish its window.
pub(crate) fn populate_v26b123_register_table<F>(
    hw_buf: &mut [u8],
    windows: &[V26b123Window],
    sgx_phys: u64,
    mut map_fn: F,
) -> Result
where
    F: FnMut(u64, u64, u64, u32) -> Result,
{
    require(windows.len() == T6040_REGISTER_WINDOWS.len())?;
    let range = V26B123_REGISTER_MAP_OFF..REGMAP_END;
    let table = hw_buf.get_mut(range).ok_or(EINVAL)?;
    table.fill(0);
    for &slot in &V26B123_SHARED_SLOTS {
        put_u32(table, slot * V26B123_REGISTER_MAP_ENTRY_SIZE + 0x20, 2);
    }
    let mut used = 0u64;
    for w in windows {
        let slot = v26b123_register_slot(w.slot).ok_or(EINVAL)?;
        let phys = w.resolved_phys(sgx_phys).ok_or(EINVAL)?;
        require(phys != 0 && w.va != 0 && w.size != 0 && w.instances != 0)?;
        require(used & (1 << slot) == 0)?;
        let size = w.size.checked_mul(w.instances).ok_or(EINVAL)?;
        used |= 1 << slot;
        for i in 0..w.instances {
            let (pa, va, span) = w.mapping(i, sgx_phys).ok_or(EINVAL)?;
            map_fn(va, pa, span, w.flags)?;
        }
        let off = slot * V26B123_REGISTER_MAP_ENTRY_SIZE;
        pointers(table, off, &[phys, w.va]);
        words(table, off + 0x10, &[size, w.size]);
        put_u64(table, off + 0x18, w.tag);
        put_u32(table, off + 0x20, w.flags);
    }
    Ok(())
}

pub(crate) struct V26b123HwDataArgs<'a> {
    pub(crate) chip_id: u32,
    pub(crate) active_cores: u32,
    pub(crate) opps: &'a [V26b123Opp],
    pub(crate) cs_opps: Option<&'a [V26b123Opp]>,
    pub(crate) afr_opps: &'a [V26b123Opp],
    pub(crate) cal: &'a V26b123Calibration,
    pub(crate) perf_a_replicate_lanes: bool,
    pub(crate) gptbat_va: u64,
    pub(crate) gptbat_size: u32,
    pub(crate) completion_low: [u64; 2],
    pub(crate) completion_high: [u64; 2],
    pub(crate) qos_va: u64,
    pub(crate) auxiliary_va: u64,
    pub(crate) relative_words: Option<([u32; V26B123_PERF_STATES], [u32; V26B123_PERF_STATES])>,
    pub(crate) legacy_hw_overlay: &'a [(usize, u32, usize)],
    pub(crate) overrides: &'a [(usize, u32)],
}

const REGMAP_END: usize = V26B123_REGISTER_MAP_OFF + V26B123_REGISTER_MAP_SIZE;

// Only relocate whole legacy words. An overlay can start at an unaligned offset.
const fn v26b123_hwdata_reloc(off: usize) -> Option<usize> {
    match off {
        0..=0x63c => Some(off),
        0xe90..=0xeb8 | 0x2618..=0x26bc => Some(off + 0x120),
        0xec0..=0x2614 => Some(off + 0x11c),
        0x26c0..=0x2724 => Some(off + 0x128),
        _ => None,
    }
}

fn perf_group(dst: &mut [u8], args: &V26b123HwDataArgs<'_>, map: &[u8], repeat: bool) -> Result {
    let opps = args.opps;
    let first = opps.get(usize::from(map[0])).ok_or(EINVAL)?.cells;
    require((2..=V26B123_PERF_LANES).contains(&first))?;
    put_u32(dst, 0, (V26B123_PERF_STATES - 1) as u32);
    for (i, &index) in map.iter().enumerate() {
        let opp = opps.get(usize::from(index)).ok_or(EINVAL)?;
        require((1..=V26B123_PERF_LANES).contains(&opp.cells))?;
        let mhz = u32::try_from(opp.freq_hz / 1_000_000).map_err(|_| EINVAL)?;
        put_u32(dst, 4 + i * 4, mhz);
        let mut lane_mv = |lane, mv: u32| {
            let off = 4 * (i * V26B123_PERF_LANES + lane);
            put_u32(dst, 0x44 + off, mv);
            put_u32(dst, 0x444 + off, mv.max(args.cal.sram_min_mv));
        };
        for (lane, &uv) in opp.volt_uv[..opp.cells].iter().enumerate() {
            lane_mv(lane, uv / 1000);
        }
        if repeat {
            for lane in first..V26B123_PERF_LANES {
                lane_mv(lane, opp.volt_uv[0] / 1000);
            }
        }
    }
    Ok(())
}

fn fill_aux_perf_table(dst: &mut [u8], opps: &[V26b123Opp], sram_min_mv: u32) -> Result {
    require((2..=V26B123_AUX_PERF_STATES).contains(&opps.len()))?;
    let max_state = (opps.len() as u32) - 1;
    words(dst, 0, &[max_state; 2]);
    for (index, opp) in opps.iter().enumerate() {
        require(opp.cells == 1)?;
        let freq_mhz = u32::try_from(opp.freq_hz / 1_000_000).map_err(|_| EINVAL)?;
        let mv = opp.volt_uv[0] / 1000;
        put_u32(dst, 0x08 + index * 4, freq_mhz);
        put_u32(dst, 0x48 + index * 8, mv);
        put_u32(dst, 0xc8 + index * 8, mv.max(sram_min_mv));
    }
    Ok(())
}

// Preserve the register map regardless of which builder ran first.
pub(crate) fn populate_v26b123_hwdata(hw_buf: &mut [u8], args: &V26b123HwDataArgs<'_>) -> Result {
    let dst = hw_buf.get_mut(..V26B123_HWDATA_SIZE).ok_or(EINVAL)?;
    require(args.gptbat_size == GPTBAT_SIZE && args.gptbat_va != 0)?;
    require(args.qos_va != 0 && args.auxiliary_va != 0)?;
    dst[..V26B123_REGISTER_MAP_OFF].fill(0);
    dst[REGMAP_END..].fill(0);
    pointers(dst, 0, &[0x6f_0000_0000, 0xffc0_0000]);
    pointers(dst, 0x10, &[0x10_0000_0000; 2]);
    pointers(dst, 0x20, &[0x2ff_ffff_8000, V26B123_TIMESTAMP_WINDOW_VA]);
    put_u64(dst, 0xfa0, args.gptbat_va);
    put_u32(dst, 0xfa8, args.gptbat_size);
    put_u32(dst, 0xfb0, args.chip_id);
    #[rustfmt::skip]
    const FIXED: &[(usize, u32)] = &[
        (0x0fb4, 1), (0x0fb8, 1), (0x0fc0, 1), (0x0fc4, 1), (0x0fd8, 1),
        (0x0fdc, 1), (0x0fe4, 1), (0x0fec, 0x5dc0), (0x0ff0, 1), (0x0ff4, 8), (0x0ffc, 1),
        (0x1000, 1), (0x1004, 1), (0x1020, 0x1f), (0x1040, 0x0700_2004), (0x1044, 6), (0x1050, 1),
        (0x1054, 1), (0x1068, 0x31), (0x10a8, 0x0f), (0x10d4, 0x1c), (0x10d8, 4), (0x2660, 5),
        (0x2664, 6), (0x2668, 3), (0x266c, 7), (0x2670, 7), (0x2694, 1), (0x26b8, 1), (0x26bc, 1),
        (0x26c0, 1), (0x26c8, 1), (0x26cc, 1), (0x26d0, 1), (0x2710, 2), (0x2718, 1), (0x2730, 1),
    ];
    for &(off, val) in FIXED {
        put_u32(dst, off, val);
    }
    for off in [0x10a4, 0x10dc, 0x268c] {
        put_u32(dst, off, args.active_cores);
    }
    dst[0x26d8..0x26d8 + V26B123_WORK_CHANNELS * 4].fill(0xff);

    let cal = args.cal;
    let replicate = args.perf_a_replicate_lanes;
    perf_group(&mut dst[0x10e0..], args, &cal.states_a, replicate)?;
    perf_group(&mut dst[0x1df4..], args, &cal.states_b, false)?;
    // Both the index and MHz conversion were validated by perf_group above.
    for i in 0..V26B123_PERF_STATES {
        let opp = &args.opps[usize::from(cal.states_b[i])];
        put_u32(dst, 0x1924 + i * 4, (opp.freq_hz / 1_000_000) as u32);
        put_u32(dst, 0x1964 + i * 4, 0x3f82_8f5c);
        put_u32(dst, 0x1ae4 + i * 4, cal.states_a[i].into());
        put_u32(dst, 0x1b24 + i * 4, cal.states_b[i].into());
    }
    if let Some(cs) = args.cs_opps {
        fill_aux_perf_table(&mut dst[0x1b64..], cs, cal.sram_min_mv)?;
    }
    fill_aux_perf_table(&mut dst[0x1cac..], args.afr_opps, cal.sram_min_mv)?;

    put_u32(dst, 0x273c, 0x100);
    words(dst, 0x27e8, &[1, 1]);
    put_u32(dst, 0x281c, 1);
    let write_pointers = |buf: &mut [u8]| {
        for (i, off) in [0x2740, 0x2780].into_iter().enumerate() {
            pointers(buf, off, &[args.completion_low[i], args.completion_high[i]]);
        }
        pointers(buf, 0x27d8, &[args.qos_va, args.auxiliary_va]);
    };
    write_pointers(dst);
    for (off, id) in [(0x2750, 0), (0x2790, 2)] {
        words(dst, off, &[0x800, 0x40, id]); // Ring entries, stride and queue ID.
    }
    for &(legacy_off, val, repeat) in args.legacy_hw_overlay {
        for i in 0..repeat {
            let src = legacy_off.checked_add(i * 4).ok_or(EINVAL)?;
            require(src < 0x3db4)?;
            if let Some(dst_off) = v26b123_hwdata_reloc(src) {
                put_u32(dst, dst_off, val);
            }
        }
    }

    // Firmware policy and pointers take precedence over legacy overlays.
    #[rustfmt::skip]
    const POLICY: &[(usize, u32)] = &[
        (0x1044, 12), (0x10c8, 0), (0x10d4, 20), (0x271c, 150), (0x272c, 0),
        (0x2734, 1), (0x2844, 0x10000), (0x2848, 0x10000),
    ];
    for &(off, val) in POLICY {
        put_u32(dst, off, val);
    }
    if !args.legacy_hw_overlay.is_empty() {
        write_pointers(dst);
    }
    if let Some((a, b)) = &args.relative_words {
        words(dst, 0x19e4, a);
        words(dst, 0x1a24, b);
    } else {
        words(dst, 0x19e4, &cal.relative_a.map(u32_to_f32_bits));
        words(dst, 0x1a24, &cal.relative_b.map(u32_to_f32_bits));
    }
    apply_override_words(dst, args.overrides)
}

pub(crate) struct V26b123PowerConfigArgs<'a> {
    pub(crate) config_va: u64,
    pub(crate) aon_va: u64,
    pub(crate) startup_word: u32,
    pub(crate) max_power_mw: u32,
    pub(crate) leakage: &'a [u32; 56],
    pub(crate) legacy_power_overlay: &'a [(usize, u32, usize)],
}

const fn v26b123_power_reloc(off: usize) -> Option<usize> {
    match off {
        4..=0x98 => Some(off),
        0xa0..=0xe8 | 0x924..=0x2874 => Some(off + 0x10),
        0x2878..=0x2c84 | 0x6320..=0x63c4 => Some(off + 0x28),
        0x2d00..=0x313c => Some(off + 0x20),
        0x3b50..=0x62c0 => Some(off + 0x48),
        0x642c..=0x6508 => Some(off + 0x6a8),
        _ => None,
    }
}

// Legacy byte offset, value, repeat count in words.
#[rustfmt::skip]
static V25G83_POWER_CONFIG_WORDS: &[(usize, u32, usize)] = &[
    (0x0004, 200_000, 2), (0x0010, 0x4, 1), (0x0014, 0x3f80_0000, 1), (0x002c, 0x1, 2),
    (0x0040, 0x64, 1), (0x0044, 0x1, 1), (0x0048, 0x3e8, 1), (0x0050, 0x64, 1), (0x0060, 0x4, 1),
    (0x0064, 0x3f80_0000, 1), (0x006c, 0x1, 2), (0x0080, 0x64, 1), (0x0084, 0x1, 1),
    (0x0088, 0x3e8, 1), (0x0090, 0x64, 1), (0x00c0, 0x3f82_8f5c, 11), (0x09b8, 0x271, 1),
    (0x09c4, 0x3f7f_2e9f, 1), (0x09cc, 0x3b51_6154, 1), (0x09d4, 0x3ca5_9586, 1),
    (0x09e4, 0x40a9_0fdb, 1), (0x09f0, 0x64, 1), (0x09f4, 0x3e8, 2), (0x0a38, 0x3e8, 1),
    (0x0a70, 0x8, 1), (0x0a7c, 0x3f00_0000, 1), (0x0a84, 0x3f00_0000, 1), (0x0a8c, 0x3e3b_d7b3, 1),
    (0x0a98, 0x4780_0000, 1), (0x0a9c, 0x3ecf_2e49, 1), (0x0aa8, 0x64, 1), (0x0aac, 0x3e8, 1),
    (0x0ac8, 0x10, 1), (0x0ad0, 0x5dc00, 1), (0x0b28, 0x50, 1), (0x0b30, 0x55, 1),
    (0x0b34, 0x32, 1), (0x0b38, 0x6, 1), (0x0b40, 0x6, 1), (0x0b44, 0x1, 1),
    (0x0b4c, 0x3f4c_cccd, 1), (0x0b50, 0x3f7e_b852, 1), (0x0b54, 0x3e4c_cccd, 1),
    (0x0b58, 0x3ba3_d70a, 1), (0x0b5c, 0x3f64_c986, 2), (0x0b68, 0x42be_0000, 1),
    (0x0b6c, 0x403e_a7f0, 2), (0x0b74, 0x4117_9436, 1), (0x0b78, 0x64, 1), (0x0b7c, 0x3e8, 1),
    (0x0b80, 0x64, 1), (0x0b8c, 0x50, 1), (0x0bc0, 0x64, 1), (0x1bec, 0xff00_0000, 1),
    (0x1bf0, 0xff7f_ff7f, 255), (0x1fec, 0x007f_ff7f, 1), (0x21f0, 0x4780_0000, 1),
    (0x21f4, 0x42c8_0000, 1), (0x21f8, 0x447a_0000, 1), (0x21fc, 0x62a, 1), (0x2210, 0x64, 1),
    (0x2218, 0x42c8_0000, 1), (0x221c, 0x3e8, 1), (0x2224, 0x3f4c_cccd, 1),
    (0x2228, 0x3e4c_cccd, 1), (0x2268, POWER_TEMP_SENSOR_MASK, 1), (0x2270, 0x1f40, 1),
    (0x2278, 0x4, 1), (0x228c, 0x3f80_0000, 1), (0x2294, 0x414e_eeee, 1), (0x22a0, 0x4780_0000, 1),
    (0x22a4, 0x4214_0000, 1), (0x22b0, 0x64, 1), (0x22b4, 0x3e8, 2), (0x22c4, 0x2af8, 1),
    (0x22f8, 0x3e8, 1), (0x2728, 0xb852_0000, 1), (0x272c, 0x3f7e, 1), (0x2730, 0xd70a_0000, 1),
    (0x2734, 0x3ba3, 1), (0x273c, 0x43c8, 1), (0x2748, 0x4780, 1), (0x274c, 0x42c8, 1),
    (0x2754, 0x0384_bac8, 1), (0x2758, 0x03e8_0000, 2), (0x2764, 0x8000_0000, 1),
    (0x2768, 0x26ac_453b, 1), (0x279c, 0x03e8_0000, 1), (0x27b8, 0x00c8_0000, 1),
    (0x2870, 0x3e8, 1), (0x28c0, 0x1, 1), (0x28e0, 0x3f80_0000, 1), (0x28e4, 0x4, 1),
    (0x28e8, 0x8, 1), (0x28ec, 0x2ee00, 1), (0x29bc, 0x7c, 1), (0x29c8, 0x3f77_bdef, 1),
    (0x29d0, 0x3d04_2108, 1), (0x29d8, 0x3d25_bea1, 1), (0x29e4, 0x4780_0000, 1),
    (0x29e8, 0x3f4f_2e49, 1), (0x29f4, 0x28, 1), (0x29f8, 0x3e8, 2), (0x2a14, 0xf8, 1),
    (0x2a1c, 0x5ad200, 1), (0x2a3c, 0x3e8, 1), (0x2b4c, 0x32, 1), (0x2b50, 0x1, 1),
    (0x2b58, 0x3f63_8e39, 1), (0x2b5c, 0x3f2a_aaab, 1), (0x2b60, 0x3de3_8e39, 1),
    (0x2b64, 0x3eaa_aaab, 1), (0x2b68, 0xbecc_cccd, 2), (0x2b74, 0x4780_0000, 1),
    (0x2b78, 0xc0a0_0000, 2), (0x2b84, 0x64, 1), (0x2b88, 0x3e8, 1), (0x2b8c, 0x64, 1),
    (0x2b94, 0x45fa_0000, 1), (0x2b98, 0x578, 1), (0x2ba4, 0x48, 1), (0x2ba8, 0x18, 1),
    (0x2bac, 0x1a5e00, 1), (0x2bb4, 0x8ca00, 1), (0x2bc0, 0x4780_0000, 1), (0x2be8, 0x1f40, 1),
    (0x2bec, 0x4, 1), (0x2bf0, 0x9c4, 1), (0x2bf4, 0x258, 1), (0x2bf8, 0x2, 1), (0x2bfc, 0x4, 1),
    (0x2c00, 0x32, 1), (0x2c30, 0x4780_0000, 1), (0x2c40, 0x64, 1), (0x2c44, 0x3e8, 1),
    (0x2e2c, 0x4, 1), (0x2e38, 0x3f78_0000, 1), (0x2e40, 0x3d00_0000, 1), (0x2e48, 0x40a0_0000, 1),
    (0x2e54, 0x4780_0000, 1), (0x2e58, 0x4170_0000, 1), (0x2e64, 0x384, 1), (0x2e68, 0x3e8, 2),
    (0x2e78, 0x3e8, 1), (0x2eac, 0x3e8, 1), (0x2eec, 0x64, 1), (0x2f08, POWER_TEMP_SENSOR_MASK, 1),
    (0x2f10, 0x7d, 1), (0x2f14, 0x1, 1), (0x3b58, POWER_TEMP_SENSOR_MASK, 1), (0x3b60, 0x1, 1),
    (0x5b64, 0x40a0_0000, 1), (0x6320, u32::from_be_bytes(*b"g0TR"), 1),
    (0x6324, u32::from_be_bytes(*b"g1TR"), 1), (0x6360, 0x3, 1),
    (0x6368, u32::from_be_bytes(*b"r0TR"), 1), (0x6370, 0x1, 1), (0x6420, 0x1, 1),
];

fn power_words(dst: &mut [u8], entries: &[(usize, u32, usize)]) {
    for &(off, val, count) in entries {
        for i in 0..count {
            if let Some(pos) = v26b123_power_reloc(off + i * 4) {
                put_u32(dst, pos, val);
            }
        }
    }
}

pub(crate) fn populate_v26b123_power_config(
    dst: &mut [u8],
    args: &V26b123PowerConfigArgs<'_>,
) -> Result {
    let dst = dst.get_mut(..V26B123_POWER_CONFIG_SIZE).ok_or(EINVAL)?;
    require(args.config_va != 0 && args.aon_va != 0 && args.max_power_mw != 0)?;
    let status_va = args.config_va.checked_add(0x80).ok_or(EINVAL)?;

    // Reject overlays touching the derived slope before writing any bytes.
    for &(legacy_off, _, repeat) in args.legacy_power_overlay {
        let span = repeat.checked_mul(4).ok_or(EINVAL)?;
        let end = legacy_off.checked_add(span).ok_or(EINVAL)?;
        require(end <= 0x6510 && !(legacy_off..end).contains(&0x9ec))?;
    }

    dst.fill(0);
    power_words(dst, V25G83_POWER_CONFIG_WORDS);
    words(dst, 0x6ad4, args.leakage);
    let mw = args.max_power_mw;
    for off in [0xa14, 0xacc, 0x28f0, 0x28f4, 0x28f8, 0x2a30] {
        put_u32(dst, off, mw);
    }
    put_u32(dst, 0x9f0, u32_to_f32_bits(mw));
    put_u32(dst, 0x9fc, neg_1000_div_u32_f32_bits(mw));
    power_words(dst, args.legacy_power_overlay);

    // Native cold-start policy wins over the relocated table and chip overlay.
    #[rustfmt::skip]
    const CLEAR: &[(usize, usize)] = &[
        (0x0ac8, 0x0acc), (0x0ad0, 0x0ad4), (0x0af0, 0x0b34), (0x0b3c, 0x0b40), (0x0b98, 0x0b9c),
        (0x0ba0, 0x0ba4), (0x0bd8, 0x0be8), (0x2274, 0x2278), (0x22d8, 0x22dc), (0x2878, 0x287c),
        (0x2884, 0x2888), (0x2900, 0x2904), (0x2a34, 0x2a38), (0x2a54, 0x2a58), (0x2a6c, 0x2b70),
        (0x2bc4, 0x2bc8), (0x2bec, 0x2bf8),
    ];
    for &(start, end) in CLEAR {
        dst[start..end].fill(0);
    }
    #[rustfmt::skip]
    const POLICY: &[(usize, u32)] = &[
        (0x0a80, 8), (0x0a8c, 0x3f00_0000), (0x0a94, 0x3f00_0000), (0x0ae0, 0x5dc00),
        (0x2204, 0x42c8_0000), (0x2220, 100), (0x29e4, 124), (0x29f0, 0x3f77_bdef),
        (0x29f8, 0x3d04_2108), (0x2bbc, 0x45fa_0000), (0x2c10, 8000), (0x2f0c, 0x42c8_0000),
        (0x0044, 1), (0x009c, 1), (0x00a0, 1), (0x00a4, 1), (0x00a8, 1), (0x2f34, 1), (0x6ac8, 1),
    ];
    for &(off, val) in POLICY {
        put_u32(dst, off, val);
    }
    dst.copy_within(0x09f0..0x09f4, 0x2a2c);
    put_u64(dst, 0x3b98, status_va);
    put_u64(dst, 0x6340, args.aon_va);
    put_u32(dst, 0x6a7c, args.startup_word);
    Ok(())
}

pub(crate) fn populate_v26b123_power_state(
    dst: &mut [u8],
    max_power_mw: u32,
    overrides: &[(usize, u32)],
) -> Result {
    let dst = dst.get_mut(..V26B123_POWER_STATE_SIZE).ok_or(EINVAL)?;
    dst.fill(0);
    words(dst, 0x010, &[31, 0x3cf5_c290, 0x3f19_999a, 40, 1]);
    words(dst, 0x0c8, &[11000, 8000]);
    words(dst, 0x0d8, &[0x4208_0000, 0x40ba_aaaa]);
    words(dst, 0x0f0, &[9900, 200]);
    words(dst, 0x108, &[0x42c8_0000, 0x43c8_0000, 200]);
    words(dst, 0x128, &[1, max_power_mw, 0x3e99_999a, 0x3e0b_4396]);
    words(dst, 0x624, &[0x4170_0000, 0x40a0_0000, 32, 1000]);
    put_u32(dst, 0x640, 900);
    apply_override_words(dst, overrides)
}

/// The extra word at 0x38 shifts the remaining legacy Region C fields by four bytes.
pub(crate) fn populate_v26b123_region_c(
    dst: &mut [u8],
    cfg: &V26b123RegionCConfig,
    max_power_mw: u32,
) -> Result {
    dst.get_mut(..V26B123_REGION_C_SIZE).ok_or(EINVAL)?.fill(0);
    put_u32(dst, 0x24, 3000);
    words(dst, 0x30, &[1, 1, 1]);
    put_u32(dst, 0x40, 0x78);
    put_u16(dst, 0x58, cfg.unk_54);
    put_u16(dst, 0x5a, 0x28);
    put_u16(dst, 0x5c, 0xffff);
    words(dst, 0x62, &[1, 1, 3]);
    dst[0x6e] = 1; // Context switch timer multiplier.
    words(dst, 0x7c, &cfg.unk_78);
    words(dst, 0x88, &[max_power_mw, 1000, 1000]);
    words(dst, 0x9c, &[1000, cfg.unk_9c, cfg.unk_a0]);
    put_u32(dst, 0x7c8, cfg.unk_7c4);
    #[rustfmt::skip]
    const COEFFICIENTS: &[u32] = &[
        0x3f80_0000, 0x3f4c_cccd, 0x3e4c_cccd, 0x3f66_6666,
        0x3dcc_cccd, 0x3e80_0000, 0x3f19_999a, 0x3f66_6666,
    ];
    words(dst, 0x7cc, COEFFICIENTS);
    words(dst, 0x7ec, &[6, 1, 1, 100, 100]);
    words(dst, 0x99c, &[40, 10, 250, 1]);
    words(dst, 0x9bc, &[2, 40, 5]);
    words(dst, 0x9cc, &[40, 50, 1]);
    put_u32(dst, 0x9dc, 50);
    words(dst, 0x9e4, &cfg.unk_9e0);
    put_u32(dst, 0xe0c, 250);
    put_u32(dst, 0xe21, 1);
    words(dst, 0xe3d, &[3, 1]);
    Ok(())
}

pub(crate) fn populate_v26b123_aon_table(dst: &mut [u8], sensors: &[V26b123AonSensor]) -> Result {
    require(sensors.len() <= V26B123_AON_MAX_ROWS)?;
    dst.get_mut(..V26B123_AON_TABLE_SIZE).ok_or(EINVAL)?.fill(0);
    for (i, s) in sensors.iter().enumerate() {
        require(s.key != [0; 4] && !sensors[..i].iter().any(|row| row.key == s.key))?;
        let row = [u32::from_be_bytes(s.key), s.selector, s.config];
        words(dst, i * 12, &row);
    }
    Ok(())
}

pub(crate) struct V26b123MainConfigArgs {
    pub(crate) hw_data_va: u64,
    pub(crate) main_config_va: u64,
    pub(crate) state_grid_va: u64,
    pub(crate) status_a_va: u64,
    pub(crate) work_rings_va: u64,
    pub(crate) view_va: [u64; 5],
    pub(crate) firmware_area_va: [u64; 2],
    pub(crate) zero_page_va: u64,
    pub(crate) pb_descriptors_low_va: u64,
    pub(crate) pb_descriptors_va: u64,
    pub(crate) page_pool_descriptors_low_va: u64,
    pub(crate) page_pool_descriptors_va: u64,
    pub(crate) power_config_va: u64,
}

pub(crate) fn populate_v26b123_main_config(dst: &mut [u8], args: &V26b123MainConfigArgs) -> Result {
    dst.get_mut(..MAIN_CONFIG_SIZE).ok_or(EINVAL)?.fill(0);
    put_u64(dst, 0, args.hw_data_va);
    pointers(dst, 8, &args.firmware_area_va);

    // Channels 0..11 carry work. Channel 12 controls the device.
    let add = |base: u64, off: usize| base.checked_add(off as u64).ok_or(EINVAL);
    let mut channel = |ch, state, ring| -> Result {
        let va = add(args.state_grid_va, state)?;
        let row = [va, add(va, 0x10)?, add(va, 0x20)?, ring];
        pointers(dst, 0x20 + ch * 0x20, &row);
        Ok(())
    };
    for ch in 0..V26B123_WORK_CHANNELS {
        let ring = add(args.work_rings_va, v26b123_work_ring_rel_offset(ch))?;
        channel(ch, v26b123_work_state_offset(ch), ring)?;
    }
    let control = add(args.main_config_va, MAIN_CONFIG_SIZE)?;
    channel(12, V26B123_CONTROL_STATE_OFF, control)?;

    // Status A event/log, trace/stats, and auxiliary channels.
    let sa = |off| add(args.status_a_va, off);
    let event_log = [sa(0x40)?, sa(0x2c0)?, sa(0x80)?, sa(0x4ac0)?];
    pointers(dst, 0x1c0, &event_log);
    let trace_stats = [sa(0x240)?, sa(0xa6ac0)?, sa(0x280)?, sa(0xafac0)?];
    pointers(dst, 0x1e0, &trace_stats);
    put_u64(dst, 0x200, sa(0x2d2c0)?);
    pointers(dst, 0x254, &args.view_va);
    put_u64(dst, 0x2d0, args.zero_page_va);
    put_u64(dst, 0x2d8, args.pb_descriptors_low_va);
    put_u64(dst, 0x2e0, args.pb_descriptors_va);
    put_u64(dst, 0x2e8, args.page_pool_descriptors_low_va);
    put_u64(dst, 0x2f0, args.page_pool_descriptors_va);
    put_u32(dst, 0x300, 4);
    put_u32(dst, 0x3e0, 0xff);
    put_u64(dst, 0x481, args.power_config_va);
    Ok(())
}

pub(crate) struct V26b123MergedRootArgs {
    pub(crate) region_a_va: u64,
    pub(crate) main_config_va: u64,
    pub(crate) region_c_va: u64,
    pub(crate) status_a_va: u64,
    pub(crate) status_b_va: u64,
    pub(crate) power_state_va: u64,
    pub(crate) config_va: u64,
    pub(crate) uat_ias: u32,
    pub(crate) uat_oas: u32,
}

pub(crate) fn populate_v26b123_merged_root(dst: &mut [u8], args: &V26b123MergedRootArgs) -> Result {
    require((37..=48).contains(&args.uat_ias) && (15..=48).contains(&args.uat_oas))?;
    let dst = dst.get_mut(..V26B123_MERGED_ROOT_SIZE).ok_or(EINVAL)?;
    dst.fill(0);

    let bits = PAGE_SHIFT - 3;
    let pa_mask = ((1u64 << args.uat_oas) - 1) & PAGE_MASK;
    pointers(dst, 0, &[ROOT_VER_V26B123_HAL200, args.region_a_va]);
    pointers(dst, 0x18, &[args.main_config_va, args.region_c_va]);
    put_u32(dst, 0x2c, 1);
    put_u16(dst, 0x30, PAGE_SIZE as u16);
    dst[0x32] = PAGE_SHIFT as u8;
    dst[0x33] = 3;
    let widths = [args.uat_ias - PAGE_SHIFT - 2 * bits, bits, bits];
    for (level, width) in widths.into_iter().enumerate() {
        let shift = PAGE_SHIFT + (2 - level as u32) * bits;
        let entries = 1u64 << width;
        let off = 0x34 + level * 0x20;
        dst[off..off + 4].copy_from_slice(&[8, PAGE_SHIFT as u8, PAGE_SHIFT as u8, shift as u8]);
        put_u16(dst, off + 4, entries as u16);
        put_u16(dst, off + 6, PAGE_SIZE as u16);
        pointers(dst, off + 8, &[1, pa_mask, (entries - 1) << shift]);
    }
    pointers(dst, 0xa8, &[args.status_a_va, args.status_b_va]);
    pointers(dst, 0xb8, &[args.power_state_va, args.config_va]);
    Ok(())
}

pub(crate) fn encode_sksm_init_buffer_manager(
    dst: &mut [u8],
    ctx_id: u32,
    pb_slot: u32,
    pb_va: u64,
    stamp_val: u32,
) -> Result {
    require(dst.len() >= SKSM_INIT_BUFFER_MANAGER_SIZE)?;
    crate::cmd::encode_sksm_init_buffer_manager(dst, ctx_id, pb_slot, pb_va, stamp_val);
    Ok(())
}

const _: () = {
    assert!(REGMAP_END == 0xfa0 && V26B123_REGISTER_MAP_SLOTS <= 64);
    assert!(WORK_RINGS_OFF + V26B123_WORK_CHANNELS * WORK_RING_SIZE == MAIN_CONFIG_OFF);
    assert!(MAIN_CONFIG_OFF + MAIN_CONFIG_SIZE == DEVCTL_RING_OFF);
    assert!(DEVCTL_RING_OFF + 256 * 0x40 <= V26B123_BUNDLE_SIZE);
    assert!(CONFIG_OFF + 0x80 <= V26B123_PRIV_CLUSTER_SIZE);
    assert!(V26B123_HWDATA_SIZE <= V26B123_HWDATA_ALLOC_SIZE);
    assert!(V26B123_POWER_CONFIG_SIZE <= V26B123_POWER_CONFIG_ALLOC_SIZE);
    assert!(V26B123_POWER_STATE_SIZE <= V26B123_POWER_STATE_ALLOC_SIZE);
    assert!(V26B123_AON_MAX_ROWS * 12 == V26B123_AON_TABLE_SIZE);
    assert!(u32_to_f32_bits(0x0100_0001) == 0x4b80_0001);
    assert!(u32_to_f32_bits(u32::MAX) == 0x4f80_0000);
    assert!(neg_1000_div_u32_f32_bits(70_000) == 0xbc6a_0ea1);

    let mut next = V26B123_MMIO_APERTURE + 0x20_0000;
    let mut windows = T6040_REGISTER_WINDOWS.as_slice();
    while let [w, rest @ ..] = windows {
        assert!(w.va == next + (w.phys & !PAGE_MASK));
        next += w.span(w.phys) * w.instances as u64 + PAGE_SIZE as u64;
        windows = rest;
    }
};
