// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! Hardware configuration for t600x (M1 Pro/Max/Ultra) platforms.

use crate::f32;

use super::*;

const fn iomaps(chip_id: u32, mcc_count: usize) -> [Option<IOMapping>; 24] {
    [
        Some(IOMapping::new(0x404d00000, false, 1, 0x144000, 0, true)), // Fender
        Some(IOMapping::new(0x20e100000, false, 1, 0x4000, 0, false)),  // AICTimer
        Some(IOMapping::new(0x28e106000, false, 1, 0x4000, 0, true)),   // AICSWInt
        Some(IOMapping::new(0x404000000, false, 1, 0x20000, 0, true)),  // RGX
        None,                                                           // UVD
        None,                                                           // unused
        None,                                                           // DisplayUnderrunWA
        Some(match chip_id {
            0x6020 => IOMapping::new(0x28e460000, true, 1, 0x4000, 0, false),
            _ => IOMapping::new(0x28e478000, true, 1, 0x4000, 0, false),
        }), // AnalogTempSensorControllerRegs
        None,                                                           // PMPDoorbell
        Some(IOMapping::new(0x404e08000, false, 1, 0x8000, 0, true)),   // MetrologySensorRegs
        None,                                                           // GMGIFAFRegs
        Some(IOMapping::new(
            0x200000000,
            true,
            mcc_count,
            0xd8000,
            0x1000000,
            true,
        )), // MCache registers
        Some(IOMapping::new(0x28e118000, false, 1, 0x4000, 0, false)),  // AICBankedRegisters
        None,                                                           // PMGRScratch
        None, // NIA Special agent idle register die 0
        None, // NIA Special agent idle register die 1
        None, // CRE registers
        None, // Streaming codec registers
        Some(IOMapping::new(0x28e3d0000, false, 1, 0x4000, 0, true)), // ?
        Some(IOMapping::new(0x28e3c0000, false, 1, 0x4000, 0, false)), // ?
        Some(IOMapping::new(0x28e3d8000, false, 1, 0x4000, 0, true)), // ?
        Some(IOMapping::new(0x404eac000, true, 1, 0x4000, 0, true)), // ?
        None,
        None,
    ]
}

// TODO: Tentative
pub(crate) const HWCONFIG_T6022: super::HwConfig = HwConfig {
    sleep_restart: false,
    chip_id: 0x6022,
    gpu_gen: GpuGen::G14,
    gpu_variant: GpuVariant::D,
    gpu_core: GpuCore::G14D,

    base_clock_hz: 24_000_000,
    uat_ias: 39,
    uat_oas: 42,
    num_dies: 2,
    max_num_clusters: 8,
    max_num_cores: 10,
    max_num_frags: 10,
    max_num_gps: 4,

    preempt1_size: 0x540,
    preempt2_size: 0x280,
    preempt3_size: 0x40,
    compute_preempt1_size: 0x25980 * 2, // Conservative guess
    clustering: Some(HwClusteringConfig {
        meta1_blocksize: 0x44,
        meta2_size: 0xc0 * 16,
        meta3_size: 0x280 * 16,
        meta4_size: 0x10 * 128,
        max_splits: 64,
    }),

    render: HwRenderConfig {
        tiling_control: 0x180340,
    },

    da: HwConfigA {
        unk_87c: 500,
        unk_8cc: 11000,
        unk_e24: 125,
    },
    db: HwConfigB {
        unk_454: 1,
        unk_4e0: 4,
        unk_534: 0,
        unk_ab8: 0, // Unused
        unk_abc: 0, // Unused
        unk_b30: 0,
    },
    shared1_tab: &[
        0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff,
        0xffff, 0xffff, 0xffff, 0xffff, 0xffff,
    ],
    shared1_a4: 0,
    shared2_tab: &[0x800, 0x1555, -1, -1, -1, -1, -1, -1, 0xaaaaa, 0],
    shared2_unk_508: 0xc00007,
    shared2_curves: Some(HwConfigShared2Curves {
        t1_coef: 11000,
        t2: &[
            0xf07, 0x4c0, 0x680, 0x8c0, 0xa80, 0xc40, 0xd80, 0xec0, 0xf40,
        ],
        t3_coefs: &[0, 20, 27, 36, 43, 50, 55, 60, 62],
        t3_scales: &[9, 3209, 10400],
    }),
    shared3_unk: 8,
    shared3_tab: &[
        125, 125, 125, 125, 125, 125, 125, 125, 7500, 125, 125, 125, 125, 125, 125, 125,
    ],
    idle_off_standby_timer_default: 700,
    unk_hws2_4: Some(f32!([1.0, 0.8, 0.2, 0.9, 0.1, 0.25, 0.5, 0.9])),
    unk_hws2_24: 6,
    global_unk_54: 4000,
    sram_k: f32!(1.02),
    unk_coef_a: &[
        &f32!([0.0, 8.2, 0.0, 6.9, 6.9]),
        &f32!([0.0, 0.0, 0.0, 6.9, 6.9]),
        &f32!([0.0, 8.2, 0.0, 6.9, 0.0]),
        &f32!([0.0, 0.0, 0.0, 6.9, 0.0]),
        &f32!([0.0, 0.0, 0.0, 6.9, 0.0]),
        &f32!([0.0, 8.2, 0.0, 6.9, 0.0]),
        &f32!([0.0, 0.0, 0.0, 6.9, 6.9]),
        &f32!([0.0, 8.2, 0.0, 6.9, 6.9]),
    ],
    unk_coef_b: &[
        &f32!([0.0, 9.0, 0.0, 8.0, 8.0]),
        &f32!([0.0, 0.0, 0.0, 8.0, 8.0]),
        &f32!([0.0, 9.0, 0.0, 8.0, 0.0]),
        &f32!([0.0, 0.0, 0.0, 8.0, 0.0]),
        &f32!([0.0, 0.0, 0.0, 8.0, 0.0]),
        &f32!([0.0, 9.0, 0.0, 8.0, 0.0]),
        &f32!([0.0, 0.0, 0.0, 8.0, 8.0]),
        &f32!([0.0, 9.0, 0.0, 8.0, 8.0]),
    ],
    global_tab: Some(&[
        0, 2, 2, 1, 1, 90, 75, 1, 1, 1, 2, 90, 75, 1, 1, 1, 2, 90, 75, 1, 1, 1, 1, 90, 75, 1, 1,
    ]),
    has_csafr: true,
    fast_sensor_mask: [0x40005000c000d00, 0xd000c0005000400],
    // Apple typo? Should probably be 0x140015001c001d00
    fast_sensor_mask_alt: [0x140015001d001d00, 0x1d001c0015001400],
    fast_die0_sensor_present: 0, // Unused
    io_mappings: &iomaps(0x6022, 8),
    sram_base: Some(0x404d60000),
    sram_size: Some(0x20000),
    #[cfg(CONFIG_DRM_ASAHI_G14_V27_2)]
    v27_2: Some(HwConfigV27_2 {
        registers: REGISTERS_V27_2_T6022,
        writable: WRITABLE_V27_2_T6022,
        active_mccs: Some(ACTIVE_MCCS_V27_2_T6022),
    }),
};

/// Memory cache controllers (MCCs) on T6022 (8 per die).
#[cfg(CONFIG_DRM_ASAHI_G14_V27_2)]
const MCC_COUNT_T6022: usize = 16;

pub(crate) const HWCONFIG_T6021: super::HwConfig = HwConfig {
    chip_id: 0x6021,
    gpu_variant: GpuVariant::C,
    gpu_core: GpuCore::G14C,

    num_dies: 1,
    max_num_clusters: 4,
    compute_preempt1_size: 0x25980,
    unk_hws2_4: Some(f32!([1.0, 0.8, 0.2, 0.9, 0.1, 0.25, 0.7, 0.9])),
    fast_sensor_mask: [0x40005000c000d00, 0],
    fast_sensor_mask_alt: [0x140015001d001d00, 0],
    io_mappings: &iomaps(0x6021, MCC_COUNT_T6021),
    #[cfg(CONFIG_DRM_ASAHI_G14_V27_2)]
    v27_2: Some(HwConfigV27_2 {
        registers: REGISTERS_V27_2_T6021,
        writable: WRITABLE_V27_2_T6020,
        active_mccs: Some(ACTIVE_MCCS_V27_2_T6021),
    }),
    ..HWCONFIG_T6022
};

/// Memory cache controllers (MCCs) on T6021, one MCache register bank each.
const MCC_COUNT_T6021: usize = 8;

/// Memory cache controllers (MCCs) on T6020, one MCache register bank each.
const MCC_COUNT_T6020: usize = 4;

pub(crate) const HWCONFIG_T6020: super::HwConfig = HwConfig {
    chip_id: 0x6020,
    gpu_variant: GpuVariant::S,
    gpu_core: GpuCore::G14S,

    db: HwConfigB {
        unk_454: 0,
        ..HWCONFIG_T6021.db
    },

    max_num_clusters: 2,
    fast_sensor_mask: [0xc000d00, 0],
    fast_sensor_mask_alt: [0x1d001d00, 0],
    io_mappings: &iomaps(0x6020, MCC_COUNT_T6020),
    #[cfg(CONFIG_DRM_ASAHI_G14_V27_2)]
    v27_2: Some(HwConfigV27_2 {
        registers: REGISTERS_V27_2_T6020,
        writable: WRITABLE_V27_2_T6020,
        active_mccs: Some(ACTIVE_MCCS_V27_2_T6020),
    }),
    ..HWCONFIG_T6021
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

/// The firmware 27.2 register table for T6020 (G14S). The SGX windows sit at the slots the
/// G14S firmware addresses them by; the other windows are T6020's: AIC software
/// interrupts (0), the analog temperature controller (1), MCache (3, four banks 1 << 24 apart),
/// AIC banked registers (4), the push-telemetry dashboard (9, 10, 11), the ANE doorbell (12),
/// the AFR clock generator (18, SGX + 0xeac000) and the metrology sensors (44, SGX +
/// 0xe08000). Unlike G14G, the G14S firmware programs the AIC software-interrupt window at
/// initialization (it masks and unmasks its AIC interrupt 0x537 there), so slot 0 is mapped,
/// read-write as 13.5 maps it. The firmware checks the ANE doorbells for a null VA and makes
/// no static use of MCache, so those stay unmapped as on T8112; slot 9 is mapped apart from
/// the others.
#[cfg(CONFIG_DRM_ASAHI_G14_V27_2)]
const REGISTERS_V27_2_T6020: &[RegisterV27_2] = {
    use RegisterBaseV27_2::{Physical, Sgx};
    &[
        reg(0, Physical(0x28e106000), 0x4000, 0, Some(0)), // AIC software interrupt
        reg(1, Physical(0x28e460000), 0x4000, 0, Some(0)), // Analog temperature controller
        reg(3, Physical(0x2001c4000), 0x18000, 0, None),   // Memory cache (bank 0)
        reg(4, Physical(0x28e118000), 0x4000, 0, Some(0)), // AIC banked registers
        reg(9, Physical(0x28e3d0000), 0x4000, 0, Some(0x10_0000)), // Push telemetry
        reg(10, Physical(0x28e3c0000), 0x4000, 0, Some(0)), // Push telemetry readback
        reg(11, Physical(0x28e3d8000), 0x4000, 0, Some(0)), // Push telemetry configuration
        reg(12, Physical(0x28545c000), 0x4000, 0, None),   // ANE doorbell
        reg(17, Sgx(0), 0x20000, 0, Some(0)),              // GPU core
        reg(18, Sgx(0xeac000), 0x4000, 0, Some(0)),        // AFR clock generator
        reg(31, Sgx(0xd04000), 0x8000, 0xd04000, Some(0)), // Fender configuration
        reg(33, Sgx(0xd50000), 0x4000, 0xd50000, Some(0)), // CRE
        reg(34, Sgx(0xd10000), 0x4000, 0xd10000, Some(0)), // CPMS
        reg(36, Sgx(0xd40000), 0x4000, 0xd40000, Some(0)),
        reg(37, Sgx(0xd60000), 0x20000, 0xd60000, Some(0)), // Fender SRAM
        reg(38, Sgx(0xd44000), 0x4000, 0xd44000, Some(0)),
        reg(39, Sgx(0xd4c000), 0x200, 0xd4c000, Some(0)),
        reg(40, Sgx(0xe40000), 0x4000, 0xe40000, Some(0)),
        reg(42, Sgx(0xe00000), 0x4000, 0xe00000, Some(0)),
        reg(44, Sgx(0xe08000), 0x8000, 0, Some(0)), // Metrology sensors
    ]
};

/// The firmware 27.2 register table for T6021 (G14C). The G14S, G14C and G14D firmware is one
/// G14X build, and its register table for T6021 is T6020's except for the analog temperature
/// controller (1), which is at 0x28e478000 on T6021. MCache bank 0 is at the same address.
#[cfg(CONFIG_DRM_ASAHI_G14_V27_2)]
const REGISTERS_V27_2_T6021: &[RegisterV27_2] = {
    use RegisterBaseV27_2::{Physical, Sgx};
    &[
        reg(0, Physical(0x28e106000), 0x4000, 0, Some(0)), // AIC software interrupt
        reg(1, Physical(0x28e478000), 0x4000, 0, Some(0)), // Analog temperature controller
        reg(3, Physical(0x2001c4000), 0x18000, 0, None),   // Memory cache (bank 0)
        reg(4, Physical(0x28e118000), 0x4000, 0, Some(0)), // AIC banked registers
        reg(9, Physical(0x28e3d0000), 0x4000, 0, Some(0x10_0000)), // Push telemetry
        reg(10, Physical(0x28e3c0000), 0x4000, 0, Some(0)), // Push telemetry readback
        reg(11, Physical(0x28e3d8000), 0x4000, 0, Some(0)), // Push telemetry configuration
        reg(12, Physical(0x28545c000), 0x4000, 0, None),   // ANE doorbell
        reg(17, Sgx(0), 0x20000, 0, Some(0)),              // GPU core
        reg(18, Sgx(0xeac000), 0x4000, 0, Some(0)),        // AFR clock generator
        reg(31, Sgx(0xd04000), 0x8000, 0xd04000, Some(0)), // Fender configuration
        reg(33, Sgx(0xd50000), 0x4000, 0xd50000, Some(0)), // CRE
        reg(34, Sgx(0xd10000), 0x4000, 0xd10000, Some(0)), // CPMS
        reg(36, Sgx(0xd40000), 0x4000, 0xd40000, Some(0)),
        reg(37, Sgx(0xd60000), 0x20000, 0xd60000, Some(0)), // Fender SRAM
        reg(38, Sgx(0xd44000), 0x4000, 0xd44000, Some(0)),
        reg(39, Sgx(0xd4c000), 0x200, 0xd4c000, Some(0)),
        reg(40, Sgx(0xe40000), 0x4000, 0xe40000, Some(0)),
        reg(42, Sgx(0xe00000), 0x4000, 0xe00000, Some(0)),
        reg(44, Sgx(0xe08000), 0x8000, 0, Some(0)), // Metrology sensors
    ]
};

/// The firmware 27.2 register table for T6022 (G14D, M2 Ultra): T6021's windows with
/// dual-die contiguous mappings for the analog temperature controller (slot 1: `0x28e478000`
/// and `0x228e478000`) and the AFR clock generator (slot 18: `SGX + 0xeac000` on die 0 and
/// die 1), plus the die-1 ANE doorbell (slot 13, unmapped).
#[cfg(CONFIG_DRM_ASAHI_G14_V27_2)]
const REGISTERS_V27_2_T6022: &[RegisterV27_2] = {
    use RegisterBaseV27_2::{Physical, Sgx};
    &[
        reg(0, Physical(0x28e106000), 0x4000, 0, Some(0)), // AIC software interrupt
        reg_dual(1, Physical(0x28e478000), 0x4000, 0, Some(0)), // Analog temperature controller (die 0 + die 1)
        reg(3, Physical(0x2001c4000), 0x18000, 0, None),   // Memory cache (bank 0)
        reg(4, Physical(0x28e118000), 0x4000, 0, Some(0)), // AIC banked registers
        reg(9, Physical(0x28e3d0000), 0x4000, 0, Some(0x10_0000)), // Push telemetry
        reg(10, Physical(0x28e3c0000), 0x4000, 0, Some(0)), // Push telemetry readback
        reg(11, Physical(0x28e3d8000), 0x4000, 0, Some(0)), // Push telemetry configuration
        reg(12, Physical(0x28545c000), 0x4000, 0, None),   // ANE0 doorbell
        reg(13, Physical(0x228545c000), 0x4000, 0, None),  // ANE1 doorbell
        reg(17, Sgx(0), 0x20000, 0, Some(0)),              // GPU core
        reg_dual(18, Sgx(0xeac000), 0x4000, 0, Some(0)),   // AFR clock generator (die 0 + die 1)
        reg(31, Sgx(0xd04000), 0x8000, 0xd04000, Some(0)), // Fender configuration
        reg(33, Sgx(0xd50000), 0x4000, 0xd50000, Some(0)), // CRE
        reg(34, Sgx(0xd10000), 0x4000, 0xd10000, Some(0)), // CPMS
        reg(36, Sgx(0xd40000), 0x4000, 0xd40000, Some(0)),
        reg(37, Sgx(0xd60000), 0x20000, 0xd60000, Some(0)), // Fender SRAM
        reg(38, Sgx(0xd44000), 0x4000, 0xd44000, Some(0)),
        reg(39, Sgx(0xd4c000), 0x200, 0xd4c000, Some(0)),
        reg(40, Sgx(0xe40000), 0x4000, 0xe40000, Some(0)),
        reg(42, Sgx(0xe00000), 0x4000, 0xe00000, Some(0)),
        reg(44, Sgx(0xe08000), 0x8000, 0, Some(0)), // Metrology sensors
    ]
};

/// The memory caches the T6022 GPU uses, one bit per MCC (8 per die, 0xffff).
#[cfg(CONFIG_DRM_ASAHI_G14_V27_2)]
const ACTIVE_MCCS_V27_2_T6022: u64 = (1 << MCC_COUNT_T6022) - 1;

/// The memory caches the T6021 GPU uses, one bit per MCC: every MCC (0xff), as T6020's mask
/// is every one of its 4.
#[cfg(CONFIG_DRM_ASAHI_G14_V27_2)]
const ACTIVE_MCCS_V27_2_T6021: u64 = (1 << MCC_COUNT_T6021) - 1;

/// The memory caches the T6020 GPU uses, one bit per MCC. When the 27.2 firmware powers the
/// GPU up it programs the MCW (SGX + 0xd40008) with this mask from HwDataB +0x10a8: every MCC
/// (0xf on T6020), the value the 13.5 firmware wrote there itself.
#[cfg(CONFIG_DRM_ASAHI_G14_V27_2)]
const ACTIVE_MCCS_V27_2_T6020: u64 = (1 << MCC_COUNT_T6020) - 1;

/// Slots of the T6020 27.2 register table whose mode is read-write: the T8112 set, plus
/// the telemetry configuration window (11) and the AFR clock generator (18), read-write in the
/// 13.5 T602x mappings. The AIC banked registers (4) stay read-only, as 13.5 maps them.
#[cfg(CONFIG_DRM_ASAHI_G14_V27_2)]
const WRITABLE_V27_2_T6020: u64 = {
    let mut mask = 0u64;
    let mut slot = 0;
    while slot < 60 {
        if matches!(
            slot,
            0 | 2 | 3 | 5..=9 | 11 | 12 | 17 | 18 | 25..=27 | 31..=40 | 42..=48 | 52..=55 | 58
        ) {
            mask |= 1 << slot;
        }
        slot += 1;
    }
    mask
};

/// T6022 adds slot 13 (ANE1 doorbell) as read-write.
#[cfg(CONFIG_DRM_ASAHI_G14_V27_2)]
const WRITABLE_V27_2_T6022: u64 = WRITABLE_V27_2_T6020 | (1 << 13);
