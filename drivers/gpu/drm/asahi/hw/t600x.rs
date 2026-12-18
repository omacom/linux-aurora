// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! Hardware configuration for t600x (M1 Pro/Max/Ultra) platforms.

use crate::f32;

use super::*;

/// The analog temperature sensor controller the GPU firmware reads on T6001 and T6002 (per die).
const ANALOG_TEMP_T6001: usize = 0x28e494000;
/// The analog temperature sensor controller on T6000, which sits lower than on T6001/T6002.
const ANALOG_TEMP_T6000: usize = 0x28e488000;

const fn iomaps(mcc_count: usize, has_die1: bool, analog_temp: usize) -> [Option<IOMapping>; 20] {
    [
        Some(IOMapping::new(0x404d00000, false, 1, 0x1c000, 0, true)), // Fender
        Some(IOMapping::new(0x20e100000, false, 1, 0x4000, 0, false)), // AICTimer
        Some(IOMapping::new(0x28e104000, false, 1, 0x4000, 0, true)),  // AICSWInt
        Some(IOMapping::new(0x404000000, false, 1, 0x20000, 0, true)), // RGX
        None,                                                          // UVD
        None,                                                          // unused
        None,                                                          // DisplayUnderrunWA
        Some(IOMapping::new(analog_temp, true, 1, 0x4000, 0, false)), // AnalogTempSensorControllerRegs
        None,                                                         // PMPDoorbell
        Some(IOMapping::new(0x404d80000, false, 1, 0x8000, 0, true)), // MetrologySensorRegs
        Some(IOMapping::new(0x204d61000, false, 1, 0x1000, 0, true)), // GMGIFAFRegs
        Some(IOMapping::new(
            0x200000000,
            true,
            mcc_count,
            0xd8000,
            0x1000000,
            true,
        )), // MCache registers
        None,                                                         // AICBankedRegisters
        None,                                                         // PMGRScratch
        Some(IOMapping::new(0x2643c4000, false, 1, 0x1000, 0, true)), // NIA Special agent idle register die 0
        if has_die1 {
            // NIA Special agent idle register die 1
            Some(IOMapping::new(0x22643c4000, false, 1, 0x1000, 0, true))
        } else {
            None
        },
        None,                                                          // CRE registers
        None,                                                          // Streaming codec registers
        Some(IOMapping::new(0x28e3d0000, false, 1, 0x1000, 0, true)),  // ?
        Some(IOMapping::new(0x28e3c0000, false, 1, 0x2000, 0, false)), // ?
    ]
}

pub(crate) const HWCONFIG_T6002: super::HwConfig = HwConfig {
    sleep_restart: false,
    chip_id: 0x6002,
    gpu_gen: GpuGen::G13,
    gpu_variant: GpuVariant::D,
    gpu_core: GpuCore::G13C,

    base_clock_hz: 24_000_000,
    uat_ias: 39,
    uat_oas: 42,
    num_dies: 2,
    max_num_clusters: 8,
    max_num_cores: 8,
    max_num_frags: 8,
    max_num_gps: 4,

    preempt1_size: 0x540,
    preempt2_size: 0x280,
    preempt3_size: 0x20,
    compute_preempt1_size: 0x3bd00,
    clustering: Some(HwClusteringConfig {
        meta1_blocksize: 0x44,
        meta2_size: 0xc0 * 8,
        meta3_size: 0x280 * 8,
        meta4_size: 0x30 * 16,
        max_splits: 16,
    }),

    render: HwRenderConfig {
        tiling_control: 0xa540,
    },

    da: HwConfigA {
        unk_87c: 900,
        unk_8cc: 11000,
        unk_e24: 125,
    },
    db: HwConfigB {
        unk_454: 1,
        unk_4e0: 4,
        unk_534: 1,
        unk_ab8: 0x2084,
        unk_abc: 0x80,
        unk_b30: 0,
    },
    shared1_tab: &[
        0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff,
        0xffff, 0xffff, 0xffff, 0xffff, 0xffff,
    ],
    shared1_a4: 0xffff,
    shared2_tab: &[-1, -1, -1, -1, 0x2aa, 0xaaa, -1, -1, 0, 0],
    shared2_unk_508: 0xcc00001,
    shared2_curves: None,
    shared3_unk: 0,
    shared3_tab: &[],
    idle_off_standby_timer_default: 0,
    unk_hws2_4: None,
    unk_hws2_24: 0,
    global_unk_54: 0xffff,
    sram_k: f32!(1.02),
    unk_coef_a: &[
        &f32!([9.838]),
        &f32!([9.819]),
        &f32!([9.826]),
        &f32!([9.799]),
        &f32!([9.799]),
        &f32!([9.826]),
        &f32!([9.819]),
        &f32!([9.838]),
    ],
    unk_coef_b: &[
        &f32!([13.0]),
        &f32!([13.0]),
        &f32!([13.0]),
        &f32!([13.0]),
        &f32!([13.0]),
        &f32!([13.0]),
        &f32!([13.0]),
        &f32!([13.0]),
    ],
    global_tab: Some(&[
        0, 1, 2, 1, 1, 90, 75, 1, 1, 1, 2, 90, 75, 1, 1, 1, 1, 90, 75, 1, 1,
    ]),
    has_csafr: false,
    fast_sensor_mask: [0x8080808080808080, 0],
    fast_sensor_mask_alt: [0x9090909090909090, 0],
    fast_die0_sensor_present: 0xff,
    io_mappings: &iomaps(8, true, ANALOG_TEMP_T6001),
    sram_base: None,
    sram_size: None,
    #[cfg(CONFIG_DRM_ASAHI_G14_V27_2)]
    v27_2: Some(HwConfigV27_2 {
        registers: REGISTERS_V27_2_T6002,
        writable: WRITABLE_V27_2_T6002,
        active_mccs: Some(ACTIVE_MCCS_V27_2_T6002),
    }),
};

/// Memory cache controllers (MCCs) on T600x SoCs (T6002 has 8 per die).
const MCC_COUNT_T6000: usize = 4;
const MCC_COUNT_T6001: usize = 8;
const MCC_COUNT_T6002: usize = 16;

pub(crate) const HWCONFIG_T6001: super::HwConfig = HwConfig {
    // Parked and restarted as on T6000. Its sleep controller is still untested.
    sleep_restart: true,
    chip_id: 0x6001,
    gpu_variant: GpuVariant::C,
    gpu_core: GpuCore::G13C,

    num_dies: 1,
    max_num_clusters: 4,
    fast_sensor_mask: [0x80808080, 0],
    fast_sensor_mask_alt: [0x90909090, 0],
    fast_die0_sensor_present: 0x0f,
    io_mappings: &iomaps(MCC_COUNT_T6001, false, ANALOG_TEMP_T6001),
    #[cfg(CONFIG_DRM_ASAHI_G14_V27_2)]
    v27_2: Some(HwConfigV27_2 {
        registers: REGISTERS_V27_2_T6001,
        writable: WRITABLE_V27_2_T600X,
        active_mccs: Some(ACTIVE_MCCS_V27_2_T6001),
    }),
    ..HWCONFIG_T6002
};

pub(crate) const HWCONFIG_T6000: super::HwConfig = HwConfig {
    chip_id: 0x6000,
    // Qualified on the M1 Pro; T6001 shares the path untested, T6002 has no sleep controller.
    sleep_restart: true,
    gpu_variant: GpuVariant::S,
    gpu_core: GpuCore::G13S,

    max_num_clusters: 2,
    fast_sensor_mask: [0x8080, 0],
    fast_sensor_mask_alt: [0x9090, 0],
    fast_die0_sensor_present: 0x03,
    io_mappings: &iomaps(MCC_COUNT_T6000, false, ANALOG_TEMP_T6000),
    #[cfg(CONFIG_DRM_ASAHI_G14_V27_2)]
    v27_2: Some(HwConfigV27_2 {
        registers: REGISTERS_V27_2_T6000,
        writable: WRITABLE_V27_2_T600X,
        active_mccs: Some(ACTIVE_MCCS_V27_2_T6000),
    }),
    ..HWCONFIG_T6001
};

#[cfg(CONFIG_DRM_ASAHI_G14_V27_2)]
const fn reg(
    slot: usize,
    base: RegisterBaseV27_2,
    size: u32,
    relative: u64,
    install: Option<u64>,
) -> RegisterV27_2 {
    RegisterV27_2 {
        slot,
        base,
        size,
        relative,
        install,
        die_stride: 0,
    }
}

#[cfg(CONFIG_DRM_ASAHI_G14_V27_2)]
const fn reg_dual(
    slot: usize,
    base: RegisterBaseV27_2,
    size: u32,
    relative: u64,
    install: Option<u64>,
) -> RegisterV27_2 {
    RegisterV27_2 {
        slot,
        base,
        size,
        relative,
        install,
        die_stride: DIE_STRIDE_V27_2,
    }
}

/// The firmware 27.2 register table for T6000 (G13S, M1 Pro). SGX-relative windows match G13G;
/// physical windows are T6000's: AIC software interrupts (0), analog temperature controller (1,
/// at T6000's 0x28e488000), MCache (3, unmapped), NIA special-agent idle die 0 (6), push
/// telemetry and readback (9, 10), ANE0 doorbell (12, unmapped) and metrology sensors (44).
#[cfg(CONFIG_DRM_ASAHI_G14_V27_2)]
const REGISTERS_V27_2_T6000: &[RegisterV27_2] = {
    use RegisterBaseV27_2::{Physical, Sgx};
    &[
        reg(0, Physical(0x28e104000), 0x4000, 0, Some(0)), // AIC software interrupt
        reg(1, Physical(0x28e488000), 0x4000, 0, Some(0)), // Analog temperature controller
        reg(3, Physical(0x200004000), 0x14000, 0, None),   // Memory cache (bank 0)
        reg(6, Physical(0x2643c4000), 0x1000, 0, Some(0)), // NIA special-agent idle die 0
        reg(9, Physical(0x28e3d0000), 0x1000, 0, Some(0x10_0000)), // Push telemetry
        reg(10, Physical(0x28e3c0000), 0x2000, 0, Some(0)), // Push telemetry readback
        reg(12, Physical(0x28545c000), 0x4000, 0, None),    // ANE0 doorbell
        reg(17, Sgx(0), 0x20000, 0, Some(0)),               // GPU core
        reg(31, Sgx(0xd04000), 0xc000, 0xd04000, Some(0)),  // Fender configuration
        reg(32, Sgx(0xd61000), 0x1000, 0xd61000, Some(0)),  // GIFAF
        reg(34, Sgx(0xd10000), 0x4000, 0xd10000, Some(0)),  // CPMS
        reg(37, Sgx(0xe10000), 0x1000, 0xe10000, Some(0)),  // Fender scratch RAM
        reg(38, Sgx(0xd18000), 0x4000, 0xd18000, Some(0)),  // Fender clock/power
        reg(40, Sgx(0xd00000), 0x4000, 0xd00000, Some(0)),  // Fender multi-GPU configuration
        reg(44, Sgx(0xd80000), 0x8000, 0, Some(0)),         // Metrology sensors
    ]
};

/// The firmware 27.2 register table for T6001 (G13C, M1 Max): same as T6000 except for the
/// analog temperature controller at 0x28e494000.
#[cfg(CONFIG_DRM_ASAHI_G14_V27_2)]
const REGISTERS_V27_2_T6001: &[RegisterV27_2] = {
    use RegisterBaseV27_2::{Physical, Sgx};
    &[
        reg(0, Physical(0x28e104000), 0x4000, 0, Some(0)), // AIC software interrupt
        reg(1, Physical(0x28e494000), 0x4000, 0, Some(0)), // Analog temperature controller
        reg(3, Physical(0x200004000), 0x14000, 0, None),   // Memory cache (bank 0)
        reg(6, Physical(0x2643c4000), 0x1000, 0, Some(0)), // NIA special-agent idle die 0
        reg(9, Physical(0x28e3d0000), 0x1000, 0, Some(0x10_0000)), // Push telemetry
        reg(10, Physical(0x28e3c0000), 0x2000, 0, Some(0)), // Push telemetry readback
        reg(12, Physical(0x28545c000), 0x4000, 0, None),    // ANE0 doorbell
        reg(17, Sgx(0), 0x20000, 0, Some(0)),               // GPU core
        reg(31, Sgx(0xd04000), 0xc000, 0xd04000, Some(0)),  // Fender configuration
        reg(32, Sgx(0xd61000), 0x1000, 0xd61000, Some(0)),  // GIFAF
        reg(34, Sgx(0xd10000), 0x4000, 0xd10000, Some(0)),  // CPMS
        reg(37, Sgx(0xe10000), 0x1000, 0xe10000, Some(0)),  // Fender scratch RAM
        reg(38, Sgx(0xd18000), 0x4000, 0xd18000, Some(0)),  // Fender clock/power
        reg(40, Sgx(0xd00000), 0x4000, 0xd00000, Some(0)),  // Fender multi-GPU configuration
        reg(44, Sgx(0xd80000), 0x8000, 0, Some(0)),         // Metrology sensors
    ]
};

/// The firmware 27.2 register table for T6002 (G13D, M1 Ultra): T6001's windows plus the
/// die-1 analog temperature controller mapped contiguously in slot 1 (`0x28e494000` and
/// `0x228e494000`, `0x4000` per die), the die-1 NIA special-agent idle register (slot 7),
/// and the die-1 ANE doorbell (slot 13, unmapped).
#[cfg(CONFIG_DRM_ASAHI_G14_V27_2)]
const REGISTERS_V27_2_T6002: &[RegisterV27_2] = {
    use RegisterBaseV27_2::{Physical, Sgx};
    &[
        reg(0, Physical(0x28e104000), 0x4000, 0, Some(0)), // AIC software interrupt
        reg_dual(1, Physical(0x28e494000), 0x4000, 0, Some(0)), // Analog temperature controller (die 0 + die 1)
        reg(3, Physical(0x200004000), 0x14000, 0, None),   // Memory cache (bank 0)
        reg(6, Physical(0x2643c4000), 0x1000, 0, Some(0)), // NIA special-agent idle die 0
        reg(7, Physical(0x22643c4000), 0x1000, 0, Some(0)), // NIA special-agent idle die 1
        reg(9, Physical(0x28e3d0000), 0x1000, 0, Some(0x10_0000)), // Push telemetry
        reg(10, Physical(0x28e3c0000), 0x2000, 0, Some(0)), // Push telemetry readback
        reg(12, Physical(0x28545c000), 0x4000, 0, None),    // ANE0 doorbell
        reg(13, Physical(0x228545c000), 0x4000, 0, None),   // ANE1 doorbell
        reg(17, Sgx(0), 0x20000, 0, Some(0)),               // GPU core
        reg(31, Sgx(0xd04000), 0xc000, 0xd04000, Some(0)),  // Fender configuration
        reg(32, Sgx(0xd61000), 0x1000, 0xd61000, Some(0)),  // GIFAF
        reg(34, Sgx(0xd10000), 0x4000, 0xd10000, Some(0)),  // CPMS
        reg(37, Sgx(0xe10000), 0x1000, 0xe10000, Some(0)),  // Fender scratch RAM
        reg(38, Sgx(0xd18000), 0x4000, 0xd18000, Some(0)),  // Fender clock/power
        reg(40, Sgx(0xd00000), 0x4000, 0xd00000, Some(0)),  // Fender multi-GPU configuration
        reg(44, Sgx(0xd80000), 0x8000, 0, Some(0)),         // Metrology sensors
    ]
};

#[cfg(CONFIG_DRM_ASAHI_G14_V27_2)]
const ACTIVE_MCCS_V27_2_T6000: u64 = (1 << MCC_COUNT_T6000) - 1;

#[cfg(CONFIG_DRM_ASAHI_G14_V27_2)]
const ACTIVE_MCCS_V27_2_T6001: u64 = (1 << MCC_COUNT_T6001) - 1;

#[cfg(CONFIG_DRM_ASAHI_G14_V27_2)]
const ACTIVE_MCCS_V27_2_T6002: u64 = (1 << MCC_COUNT_T6002) - 1;

/// Slots of the T600x 27.2 register table whose mode is read-write: T8103's set plus slot 9
/// (push telemetry dashboard). Analog temperature (1) and telemetry readback (10) stay read-only.
#[cfg(CONFIG_DRM_ASAHI_G14_V27_2)]
const WRITABLE_V27_2_T600X: u64 = {
    let mut mask = 0u64;
    let mut slot = 0;
    while slot < 60 {
        if matches!(
            slot,
            0 | 2 | 3 | 5..=9 | 12 | 17 | 25..=27 | 31..=40 | 42..=48 | 52..=55 | 58
        ) {
            mask |= 1 << slot;
        }
        slot += 1;
    }
    mask
};

/// T6002 adds slot 13 (ANE1 doorbell) as read-write.
#[cfg(CONFIG_DRM_ASAHI_G14_V27_2)]
const WRITABLE_V27_2_T6002: u64 = WRITABLE_V27_2_T600X | (1 << 13);
