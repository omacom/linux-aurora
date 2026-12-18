// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! Hardware configuration for t8103 platforms (M1).

use crate::f32;

use super::*;

pub(crate) const HWCONFIG: super::HwConfig = HwConfig {
    sleep_restart: false,
    chip_id: 0x8103,
    gpu_gen: GpuGen::G13,
    gpu_variant: GpuVariant::G,
    gpu_core: GpuCore::G13G,

    base_clock_hz: 24_000_000,
    uat_ias: 39,
    uat_oas: 40,
    num_dies: 1,
    max_num_clusters: 1,
    max_num_cores: 8,
    max_num_frags: 8,
    max_num_gps: 4,

    preempt1_size: 0x540,
    preempt2_size: 0x280,
    preempt3_size: 0x20,
    compute_preempt1_size: 0x7f80,
    clustering: None,

    render: HwRenderConfig {
        // bit 0: disable clustering (always)
        tiling_control: 0xa041,
    },

    da: HwConfigA {
        unk_87c: -220,
        unk_8cc: 9880,
        unk_e24: 112,
    },
    db: HwConfigB {
        unk_454: 1,
        unk_4e0: 0,
        unk_534: 0,
        unk_ab8: 0x48,
        unk_abc: 0x8,
        unk_b30: 0,
    },
    shared1_tab: &[
        -1, 0x7282, 0x50ea, 0x370a, 0x25be, 0x1c1f, 0x16fb, -1, -1, -1, -1, -1, -1, -1, -1, -1,
    ],
    shared1_a4: 0xffff,
    shared2_tab: &[0x800, 0x1555, -1, -1, -1, -1, -1, -1, 0, 0],
    shared2_unk_508: 0xc00007,
    shared2_curves: None,
    shared3_unk: 0,
    shared3_tab: &[],
    idle_off_standby_timer_default: 0,
    unk_hws2_4: None,
    unk_hws2_24: 0,
    global_unk_54: 0xffff,
    sram_k: f32!(1.02),
    unk_coef_a: &[],
    unk_coef_b: &[],
    global_tab: None,
    has_csafr: false,
    fast_sensor_mask: [0x12, 0],
    fast_sensor_mask_alt: [0x12, 0],
    fast_die0_sensor_present: 0x01,
    io_mappings: &[
        Some(IOMapping::new(0x204d00000, false, 1, 0x1c000, 0, true)), // Fender
        Some(IOMapping::new(0x20e100000, false, 1, 0x4000, 0, false)), // AICTimer
        Some(IOMapping::new(0x23b104000, false, 1, 0x4000, 0, true)),  // AICSWInt
        Some(IOMapping::new(0x204000000, false, 1, 0x20000, 0, true)), // RGX
        None,                                                          // UVD
        None,                                                          // unused
        None,                                                          // DisplayUnderrunWA
        Some(IOMapping::new(0x23b2e8000, false, 1, 0x1000, 0, false)), // AnalogTempSensorControllerRegs
        Some(IOMapping::new(0x23bc00000, false, 1, 0x1000, 0, true)),  // PMPDoorbell
        Some(IOMapping::new(0x204d80000, false, 1, 0x5000, 0, true)),  // MetrologySensorRegs
        Some(IOMapping::new(0x204d61000, false, 1, 0x1000, 0, true)),  // GMGIFAFRegs
        Some(IOMapping::new(0x200000000, false, 1, 0xd6400, 0, true)), // MCache registers
        None,                                                          // AICBankedRegisters
        Some(IOMapping::new(0x23b738000, false, 1, 0x1000, 0, true)),  // PMGRScratch
        None, // NIA Special agent idle register die 0
        None, // NIA Special agent idle register die 1
        None, // CRE registers
        None, // Streaming codec registers
        None, //
        None, //
    ],
    sram_base: None,
    sram_size: None,
    #[cfg(CONFIG_DRM_ASAHI_G14_V27_2)]
    v27_2: Some(HwConfigV27_2 {
        registers: REGISTERS_V27_2,
        writable: WRITABLE_V27_2,
        active_mccs: None,
    }),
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

/// The firmware 27.2 register table for T8103 (G13G). Writable windows outside SGX and the
/// PMP/PMGR telemetry apertures (slots 2 and 5) are left unmapped.
#[cfg(CONFIG_DRM_ASAHI_G14_V27_2)]
const REGISTERS_V27_2: &[RegisterV27_2] = {
    use RegisterBaseV27_2::{Physical, Sgx};
    &[
        reg(0, Physical(0x23b104000), 0x4000, 0, None), // AIC software interrupt
        reg(1, Physical(0x23b2e8000), 0x1000, 0, Some(0)), // Analog temperature controller
        reg(2, Physical(0x23bc00000), 0x1000, 0, Some(0)), // PMP doorbell
        reg(3, Physical(0x200004000), 0x50000, 0, None), // Memory cache
        reg(5, Physical(0x23b738000), 0x1000, 0, Some(0)), // PMGR scratch / PMP telemetry
        reg(12, Physical(0x26b45c000), 0x4000, 0, None), // ANE doorbell
        reg(17, Sgx(0), 0x20000, 0, Some(0)), // GPU core
        reg(31, Sgx(0xd04000), 0xc000, 0xd04000, Some(0)), // Fender configuration
        reg(32, Sgx(0xd61000), 0x1000, 0xd61000, Some(0)), // GIFAF
        reg(34, Sgx(0xd10000), 0x4000, 0xd10000, Some(0)), // CPMS
        reg(37, Sgx(0xe10000), 0x1000, 0xe10000, Some(0)), // Fender scratch RAM
        reg(38, Sgx(0xd18000), 0x4000, 0xd18000, Some(0)), // Fender clock/power
        reg(40, Sgx(0xd00000), 0x4000, 0xd00000, Some(0)), // Fender multi-GPU configuration
        reg(44, Sgx(0xd80000), 0x5000, 0, Some(0)), // Metrology sensors
    ]
};

/// Slots of the T8103 27.2 register table whose stock mode is read-write (no slot 9 telemetry).
#[cfg(CONFIG_DRM_ASAHI_G14_V27_2)]
const WRITABLE_V27_2: u64 = {
    let mut mask = 0u64;
    let mut slot = 0;
    while slot < 60 {
        if matches!(
            slot,
            0 | 2 | 3 | 5..=8 | 12 | 17 | 25..=27 | 31..=40 | 42..=48 | 52..=55 | 58
        ) {
            mask |= 1 << slot;
        }
        slot += 1;
    }
    mask
};
