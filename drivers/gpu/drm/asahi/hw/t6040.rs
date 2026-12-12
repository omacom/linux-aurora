// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! Hardware configuration for t6040 platforms (M4 Pro).
//!
//! The M4 Pro runs the macOS 26.6 GPU firmware (25G83), which has the A18 Pro firmware's
//! interface; [`fw::variant::V25G83`] describes where it differs. On a macOS 27.2 (26B123)
//! boot stub it runs the 26B123 image with the M4 Max's 26B123 graph ([`CONFIG_26B123`]).

use crate::g17::fw::{
    self,
    initdata::{v25g83, v26b123, PerfConfig, RegionCConfig, RegisterWindow},
};
use crate::g17::{Config, CoreLayout, CrashBuffers, FixedBuffer, Identity};
use crate::hw::{GpuGen, GpuVariant};
use super::t604x::{instances, window};
use crate::mmu::UatQuirks;

/// Static configuration of the T6040 GPU: [`BASE`], with the 26B123 image admitted with
/// [`CONFIG_26B123`].
pub(crate) const CONFIG: Config = Config {
    firmware: fw::variant::Firmware::Identified(&[
        BUILD_25G83,
        fw::variant::Build {
            config: Some(&CONFIG_26B123),
            ..BUILD_26B123
        },
    ]),
    ..BASE
};

/// The T6040 GPU on 25G83.
const BASE: Config = Config {
    chip_id: CHIP_ID,
    identity: Identity {
        family: 0xa,
        // ID register 0x0a03_1100: family 0xa, variant 3, revision 0x11 (B1).
        variant: 3,
        num_dies: 1,
        gpu_variant: GpuVariant::S,
        usc_generation: 3,
        hal_generation: 200,
    },
    uat_ias: 42,
    uat_oas: 42,
    // One coprocessor carries both firmware roles; `pagetables` holds only its root.
    secondary_root_offset: None,
    crash_buffers: CrashBuffers::FirmwareData,
    // Read by the firmware through the kernel lower root, whose top-level entries it only
    // samples when it starts.
    profile: crate::g17::FirmwareProfile::PublishedRoots,
    pm_metrics: Some(FixedBuffer {
        va: 0x10_0008_0000,
        size: 0x8000,
    }),
    windows: &REGISTER_WINDOWS,
    reserved_slots: &[],
    perf: Some(&PERF),
    opps: OPPS,
    // The no-map tables are needed until the boot loader adds the UAT ranges to /memory. The
    // rest is the policy the M4 Pro has run with; none of it was tested otherwise.
    uat_quirks: UatQuirks {
        reserved_tables: true,
        clean_tables: true,
        page_tlbi: true,
        handoff_lock: false,
        handoff_slot: 0xffff_ffff,
        handoff_unk2: 0,
        native_gpu_permissions: true,
        narrow_pool_window: true,
    },
    region_c: Some(&REGION_C),
    chip: None,
    m5: None,
    adopt_root_entries: false,
    fabric_bridge: false,
    sleep_restart: true,
    hib_keep_clients: true,
    // The firmware's per-slot recovery keys are not known for this build; recovery relies on
    // the firmware's own blame.
    recovery_slot_keys: None,
    // Userspace drives this GPU as a G16 part.
    gpu_generation: GpuGen::G16,
    // Measured on a 20-core M4 Pro (firmware 25G83, m4.212): mesh draws of 1000 and 2048
    // workgroups whose workgroups count themselves in and out with atomics never had more than
    // 256 running at once, with 32 or 64 invocations and 0 to 28 KiB of shared memory each;
    // 128-invocation workgroups peaked at 124-204.
    max_mesh_workgroups: 256,
    firmware: fw::variant::Firmware::Identified(&[BUILD_25G83]),
    // Measured on the 20-core M4 Pro; the alternative below remains experimental.
    core_layout: CoreLayout {
        cores: Some((2, 20)),
        // Admit two clusters of ten slots with eight enabled cores in each cluster.
        // Reusing the measured 20-core buffers on it remains experimental.
        alternate_core_masks: Some((10, 8)),
        operand_state: fw::compute::OperandState::TWO_BY_TEN,
        deflake: fw::render::Deflake::TWO_CLUSTERS,
        compute_blocks: fw::freelist::COMPUTE_BLOCKS,
    },
};

/// Chip identifier written to the hardware data.
pub(crate) const CHIP_ID: u32 = 0x6040;

/// Register windows the firmware maps, by register-map slot. Slot 3 holds the four memory
/// controllers (ADT /arm-io/mcc), slot 20 the four AFR blocks.
pub(crate) const REGISTER_WINDOWS: [RegisterWindow; 25] = [
    window(0, 0x5_0241_4000, 0x20_0000, 0x4000, 0, 2),
    instances(
        window(3, 0x2_201c_4000, 0x20_8000, 0x1_8000, 0, 2),
        4,
        0x200_0000,
    ),
    window(4, 0x5_0244_c000, 0x26_c000, 0x4000, 0, 0),
    window(9, 0x5_003d_0000, 0x27_4000, 0x4000, 0, 2),
    window(10, 0x5_003c_0000, 0x27_c000, 0x4000, 0, 0),
    window(11, 0x5_003d_8000, 0x28_4000, 0x4000, 0, 2),
    window(12, 0x4_8565_c000, 0x28_c000, 0x4000, 0, 2),
    window(14, 0x5_0040_0000, 0x29_4000, 0x1_0000, 0, 0),
    window(15, 0x5_0cdc_0000, 0x2a_8000, 0x4000, 0, 0),
    window(17, 0x2_8800_0000, 0x2b_0000, 0x2_1400, 0, 2),
    instances(
        window(20, 0x2_8b00_0000, 0x2d_8000, 0x4_0000, 0, 2),
        4,
        0x20_0000,
    ),
    window(22, 0x2_8900_0000, 0x3d_c000, 0x8000, 0, 2),
    window(26, 0x2_88d0_4000, 0x3e_8000, 0x8000, 0xd0_4000, 2),
    window(28, 0x2_88d5_8000, 0x3f_4000, 0x8000, 0xd5_8000, 2),
    window(29, 0x2_88d1_0000, 0x40_0000, 0x4000, 0xd1_0000, 2),
    window(31, 0x2_88d4_0000, 0x40_8000, 0x4000, 0xd4_0000, 2),
    window(32, 0x2_88d6_0000, 0x41_0000, 0x2_0000, 0xd6_0000, 2),
    window(33, 0x2_88d4_4000, 0x43_4000, 0x4000, 0xd4_4000, 2),
    window(34, 0x2_88d4_c000, 0x43_c000, 0x200, 0xd4_c000, 2),
    window(35, 0x2_88e0_0000, 0x44_4000, 0x4000, 0xe0_0000, 2),
    window(37, 0x2_88e4_0000, 0x44_c000, 0x4000, 0xe4_0000, 2),
    window(39, 0x2_88e0_8000, 0x45_4000, 0x8000, 0, 2),
    window(40, 0x2_88e1_c000, 0x46_0000, 0x4000, 0xe1_c000, 2),
    window(41, 0x2_88e1_f800, 0x46_b800, 0x4000, 0, 2),
    window(43, 0x2_88e6_0000, 0x47_4000, 0x58, 0xe6_0000, 2),
];

/// Inert defaults. The 25G83 builder requires the loader's per-chip performance maps.
pub(crate) const PERF: PerfConfig = PerfConfig {
    states_a: [0; 11],
    states_b: [0; 11],
    relative_a: [0; 11],
    relative_b: [0; 11],
    sram_min_mv: 810,
};

/// Operating points the performance tables reference.
pub(crate) const OPPS: usize = 16;

/// Region C.
const REGION_C: RegionCConfig = RegionCConfig {
    unk_54: 0x0fa0,
    unk_78: [1, 0, 0],
    max_power_mw: 0,
    unk_9c: 0,
    unk_a0: 0,
    unk_7c4: 1500,
    unk_9e0: [
        1,
        0x0102_0200,
        0x010a_2801,
        0x2802_0101,
        0x0101_010a,
        0x010a_2802,
        0x2801_0101,
        0x0001_010a,
    ],
};

/// The ranges iBoot fills in the 25G83 G16S TEXT: 0x224, 0x23c, the 39 boot parameter records from
/// 0x59839 and the two tunable tables at 0x59a6a/0x59dba.
pub(crate) const BOOT_FILLED_25G83: &[(u32, u32)] = &[
    (0x224, 4),
    (0x23c, 8),
    (0x59841, 8),
    (0x59851, 8),
    (0x59861, 8),
    (0x59871, 8),
    (0x59881, 8),
    (0x59891, 8),
    (0x598a1, 8),
    (0x598b1, 4),
    (0x598bd, 1),
    (0x598c6, 8),
    (0x598d6, 8),
    (0x598e6, 4),
    (0x598f2, 8),
    (0x59902, 1),
    (0x5990b, 1),
    (0x59914, 8),
    (0x59924, 8),
    (0x59934, 8),
    (0x59944, 8),
    (0x59954, 8),
    (0x59964, 8),
    (0x59974, 8),
    (0x59984, 8),
    (0x59994, 8),
    (0x599a4, 8),
    (0x599b4, 8),
    (0x599c4, 8),
    (0x599d4, 4),
    (0x599e0, 8),
    (0x599f0, 4),
    (0x599fc, 4),
    (0x59a08, 8),
    (0x59a18, 8),
    (0x59a28, 1),
    (0x59a31, 8),
    (0x59a41, 8),
    (0x59a51, 4),
    (0x59a5d, 1),
    (0x59a66, 4),
    (0x59a6d, 1),
    (0x59a6e, 0x34c),
    (0x59dbd, 1),
    (0x59dbe, 0x34c),
];

/// The macOS 26.6.2 boot firmware (iBoot mBoot-18000.161.10) loads the 25G83 GPU firmware.
const BUILD_25G83: fw::variant::Build = fw::variant::Build {
    os_version: [26, 6, 2],
    name: "macOS 26.6.2 (25G83, iBoot mBoot-18000.161.10)",
    images: &[
        // Build b000 of armfw_g16s.im4p in 25G83 with every range iBoot fills zeroed, so one
        // digest covers every T6040 board. A 20-core J616s booted with only this entry admitted
        // and matched it. The per-board entries below stay until a second T6040 board (J614s or
        // J773s) boots the same way.
        crate::fwid::FirmwareBuild {
            name: "Apple GFX 25G83 for T6040 (build b000, iBoot-filled ranges zeroed)",
            text_size: 0x60000,
            data_size: 0x138000,
            entropy: &[[0x59839, 0x5991c]],
            boot_filled: BOOT_FILLED_25G83,
            text_sha256: [
                0x05, 0x63, 0x4f, 0x4a, 0x10, 0xb9, 0x68, 0xb1, 0xff, 0xef, 0x31, 0x08, 0xc3, 0x1a,
                0x1d, 0xc0, 0x4a, 0xca, 0x8e, 0x4f, 0xe2, 0x1c, 0x6d, 0x72, 0xe3, 0xce, 0x80, 0x0f,
                0x33, 0x81, 0x0e, 0xae,
            ],
        },
        crate::fwid::FirmwareBuild {
            name: "Apple GFX 25G83 for T6040 (normalized loaded image)",
            text_size: 0x60000,
            data_size: 0x138000,
            entropy: &[[0x59839, 0x5991c]],
            boot_filled: &[],
            text_sha256: [
                0x03, 0xdf, 0x75, 0x48, 0x4a, 0x7f, 0xdd, 0x6e, 0x4b, 0x47, 0x7f, 0x95, 0x6c, 0xaa,
                0x5b, 0x44, 0x06, 0xdf, 0xff, 0x4d, 0x19, 0x17, 0x28, 0x62, 0x7f, 0x53, 0x10, 0xe0,
                0x63, 0x87, 0x6d, 0xcd,
            ],
        },
        crate::fwid::FirmwareBuild {
            name: "Apple GFX 25G83 for T6040 (normalized loaded image, alternate J616s fill)",
            text_size: 0x60000,
            data_size: 0x138000,
            entropy: &[[0x59839, 0x5991c]],
            boot_filled: &[],
            text_sha256: [
                0x19, 0x0c, 0xef, 0x19, 0x46, 0xa2, 0x3d, 0xfb, 0xde, 0x18, 0x05, 0x92, 0x62, 0x96,
                0x31, 0xc3, 0xb2, 0x8d, 0x05, 0x09, 0xa1, 0x7e, 0xb7, 0x61, 0x08, 0xb7, 0xc9, 0xa5,
                0x2a, 0xcc, 0xd9, 0xac,
            ],
        },
        crate::fwid::FirmwareBuild {
            name:
                "Apple GFX 25G83 for T6040 (normalized loaded image, second alternate J616s fill)",
            text_size: 0x60000,
            data_size: 0x138000,
            entropy: &[[0x59839, 0x5991c]],
            boot_filled: &[],
            text_sha256: [
                0xd7, 0x25, 0x26, 0x4d, 0x48, 0x31, 0xb9, 0x5a, 0x5b, 0x8a, 0x37, 0x5a, 0xbf, 0x2f,
                0xb5, 0xcd, 0xfb, 0xd6, 0xd7, 0xcb, 0xc7, 0xf1, 0xba, 0xa2, 0xcc, 0x8b, 0x37, 0xee,
                0x5d, 0x6e, 0x5e, 0x98,
            ],
        },
        crate::fwid::FirmwareBuild {
            name: "Apple GFX 25G83 for T6040 (normalized loaded image, third alternate J616s fill)",
            text_size: 0x60000,
            data_size: 0x138000,
            entropy: &[[0x59839, 0x5991c]],
            boot_filled: &[],
            text_sha256: [
                0x19, 0xd9, 0x97, 0x49, 0x3e, 0x00, 0x76, 0x3d, 0xe3, 0x1f, 0x40, 0x0a, 0x59, 0x2d,
                0x8a, 0xea, 0xe6, 0xbd, 0x11, 0x72, 0xc5, 0x85, 0x96, 0x61, 0x78, 0x1b, 0x42, 0x15,
                0xde, 0xbc, 0x87, 0x0b,
            ],
        },
    ],
    variant: &fw::variant::V25G83,
    config: None,
};

/// The ranges iBoot fills in the 26B123 G16S TEXT: 0x224, 0x23c, the 39 boot parameter records
/// from 0x5d88c and the two tunable tables at 0x5dabd/0x5de0d.
pub(crate) const BOOT_FILLED_26B123: &[(u32, u32)] = &[
    (0x224, 4),
    (0x23c, 8),
    (0x5d894, 8),
    (0x5d8a4, 8),
    (0x5d8b4, 8),
    (0x5d8c4, 8),
    (0x5d8d4, 8),
    (0x5d8e4, 8),
    (0x5d8f4, 8),
    (0x5d904, 4),
    (0x5d910, 1),
    (0x5d919, 8),
    (0x5d929, 8),
    (0x5d939, 4),
    (0x5d945, 8),
    (0x5d955, 1),
    (0x5d95e, 1),
    (0x5d967, 8),
    (0x5d977, 8),
    (0x5d987, 8),
    (0x5d997, 8),
    (0x5d9a7, 8),
    (0x5d9b7, 8),
    (0x5d9c7, 8),
    (0x5d9d7, 8),
    (0x5d9e7, 8),
    (0x5d9f7, 8),
    (0x5da07, 8),
    (0x5da17, 8),
    (0x5da27, 4),
    (0x5da33, 8),
    (0x5da43, 4),
    (0x5da4f, 4),
    (0x5da5b, 8),
    (0x5da6b, 8),
    (0x5da7b, 1),
    (0x5da84, 8),
    (0x5da94, 8),
    (0x5daa4, 4),
    (0x5dab0, 1),
    (0x5dab9, 4),
    (0x5dac0, 1),
    (0x5dac1, 0x34c),
    (0x5de10, 1),
    (0x5de11, 0x34c),
];

/// The macOS 27.2 boot firmware (iBoot mBoot-20457.41.3) loads the 26B123 GPU firmware: the
/// M4 Max's TEXT and DATA sizes, record offsets and interface.
const BUILD_26B123: fw::variant::Build = fw::variant::Build {
    os_version: [27, 2, 0],
    name: "macOS 27.2 (26B123, iBoot mBoot-20457.41.3)",
    images: &[
        // Build b000 of armfw_g16s.im4p in 26B123 (26B131 carries the same image) with every
        // range iBoot fills zeroed, so one digest covers every T6040 board. The per-board entry
        // below stays until a T6040 board boots with only this entry admitted and matches it.
        crate::fwid::FirmwareBuild {
            name: "Apple GFX 26B123 for T6040 (build b000, iBoot-filled ranges zeroed)",
            text_size: 0x64000,
            data_size: 0xcc000,
            entropy: &[[0x5d88c, 0x5d96f]],
            boot_filled: BOOT_FILLED_26B123,
            text_sha256: [
                0x7b, 0x99, 0x6e, 0xe7, 0x65, 0x38, 0x2c, 0x13, 0xb3, 0x6c, 0x5d, 0xc8, 0xc3, 0xa5,
                0xb1, 0x4e, 0x63, 0x59, 0x5d, 0x1f, 0xd3, 0x24, 0x79, 0xa4, 0x61, 0xa4, 0xa9, 0x68,
                0x22, 0x6d, 0x83, 0x4b,
            ],
        },
        // 20-core J616s: the same digest on two boots of its 26B123 stub under system
        // firmware 27.2.
        crate::fwid::FirmwareBuild {
            name: "Apple GFX 26B123 for T6040 (normalized loaded image)",
            text_size: 0x64000,
            data_size: 0xcc000,
            entropy: &[[0x5d88c, 0x5d96f]],
            boot_filled: &[],
            text_sha256: [
                0xed, 0xa5, 0x3a, 0x91, 0xe2, 0x77, 0xd1, 0x18, 0xd9, 0xc2, 0xdd, 0x4f, 0x15, 0x6f,
                0x3c, 0x5b, 0x24, 0xa6, 0x7b, 0x42, 0xe5, 0x15, 0xda, 0xef, 0x53, 0x75, 0xfe, 0xb0,
                0xf1, 0xe8, 0x23, 0x8d,
            ],
        },
    ],
    // TA mode 0, as on 25G83: TA mode 1 (the M4 Max's 26B123 rule) ran GPU-bound glmark2
    // scenes 6-13% slower on the J616s at the same clock.
    variant: &fw::variant::Variant {
        render_id_at_create: true,
        ..fw::variant::V26B123
    },
    config: None,
};

/// The M4 Pro on 26B123: [`CONFIG`] with the 26B123 image and [`CHIP`]. Its power limit,
/// leakage and performance tables still come from the loader.
const CONFIG_26B123: Config = Config {
    firmware: fw::variant::Firmware::Identified(&[BUILD_26B123]),
    chip: Some(&CHIP),
    ..BASE
};

/// What the 26B123 graph needs on top of the loader's calibration. The 25G83 builder keeps the
/// values it uses on 26.6.2: no measured overlays, the CS performance table and no AON table
/// (26B123 builds its own from [`CHIP_26B123`]).
const CHIP: v25g83::Chip = v25g83::Chip {
    max_power_mw: None,
    leakage: None,
    aon_table: false,
    hw_data_words: &[],
    power_config_words: &[],
    perf_a_replicate_lanes: false,
    cs_perf_table: true,
    v26b123: Some(&CHIP_26B123),
};

/// The 26B123 values of the M4 Pro, read from the InitData of a native macOS 27.2 boot of a
/// 20-core J616s: two GPU clusters, the AON rows (identical to the ADT's /arm-io/aon-ptd
/// ptd_data_table g0TR, g1TR and r0TR), and the words that differ from the M4 Max.
const CHIP_26B123: v26b123::Chip = v26b123::Chip {
    clusters: 2,
    aon_sensors: &[
        v26b123::AonSensor {
            key: *b"g0TR",
            selector: 0x006b0001,
            config: 0x1401,
        },
        v26b123::AonSensor {
            key: *b"g1TR",
            selector: 0x00b50001,
            config: 0x1401,
        },
        v26b123::AonSensor {
            key: *b"r0TR",
            selector: 0x00c10001,
            config: 0x1401,
        },
    ],
    // The loader always calibrates T6040, so its integer ladders are used (as f32).
    relative: None,
    hardware_words: &[(0x10d4, 19)],
    power_state_words: &[
        (0x14, 0x3d25bea1),
        (0x18, 0x3f4f2e49),
        (0xd8, 0x42140000),
        (0xdc, 0x414eeeee),
        (0x130, 0x3ecf2e49),
        (0x134, 0x3e3bd7b3),
    ],
};
