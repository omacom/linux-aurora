// SPDX-License-Identifier: GPL-2.0-only OR MIT

use crate::g17::fw::{
    self,
    initdata::{v25g83, v26b123, PerfConfig, RegionCConfig, RegisterWindow, PERF_STATES},
};
use crate::g17::{Config, CoreLayout, CrashBuffers, FixedBuffer, Identity};
use crate::hw::{GpuGen, GpuVariant};
use super::t604x::{instances, window};
use crate::mmu::UatQuirks;

/// What the configurations of the firmware builds share: the 40-core M4 Max measured with
/// 25F84. The 40-core 25G83 configuration only has its own register map.
pub(super) const BASE: Config = Config {
    chip_id: CHIP_ID,
    identity: Identity {
        family: 0xa,
        variant: 4,
        num_dies: 1,
        gpu_variant: GpuVariant::C,
        usc_generation: 3,
        hal_generation: 200,
    },
    uat_ias: 42,
    uat_oas: 42,
    secondary_root_offset: None,
    crash_buffers: CrashBuffers::FirmwareData,
    // Unverified placement; use the M4 Pro layout.
    profile: crate::g17::FirmwareProfile::PublishedRoots,
    pm_metrics: Some(FixedBuffer {
        va: 0x10_0008_0000,
        size: 0x8000,
    }),
    windows: &REGISTER_WINDOWS,
    reserved_slots: &RESERVED_SLOTS,
    perf: Some(&PERF),
    opps: OPPS,
    uat_quirks: UatQuirks {
        reserved_tables: true,
        clean_tables: true,
        page_tlbi: true,
        handoff_lock: false,
        handoff_slot: 0xffff_ffff,
        handoff_unk2: 0,
        native_gpu_permissions: true,
        narrow_pool_window: false,
    },
    region_c: Some(&REGION_C),
    chip: Some(&CHIP),
    m5: None,
    adopt_root_entries: false,
    fabric_bridge: false,
    sleep_restart: false,
    hib_keep_clients: false,
    recovery_slot_keys: None,
    gpu_generation: GpuGen::G16,
    max_mesh_workgroups: 0,
    firmware: fw::variant::Firmware::Identified(&[]),
    core_layout: CoreLayout {
        cores: Some((4, 40)),
        alternate_core_masks: None,
        operand_state: fw::compute::OperandState::FOUR_BY_TEN,
        deflake: fw::render::Deflake::FOUR_CLUSTERS,
        compute_blocks: 160,
    },
};

/// The 40-core M4 Max. 25F84 runs this configuration; 25G83 runs [`CONFIG_25G83`], 26B123 runs
/// [`CONFIG_26B123`], and a 32-core part runs [`super::t6041_25g83::CONFIG`] on both 25G83 and
/// 26B123.
pub(crate) const CONFIG: Config = Config {
    firmware: fw::variant::Firmware::Identified(&BUILDS),
    ..BASE
};

/// The 25G83 and 26B123 images are admitted twice, with the configuration of each core layout;
/// the one that matches the probed cores is used.
const BUILDS: [fw::variant::Build; 5] = [
    BUILD_25F84,
    fw::variant::Build {
        config: Some(&CONFIG_25G83),
        ..BUILD_25G83
    },
    fw::variant::Build {
        config: Some(&super::t6041_25g83::CONFIG),
        ..BUILD_25G83_32CORE
    },
    fw::variant::Build {
        config: Some(&CONFIG_26B123),
        ..BUILD_26B123
    },
    fw::variant::Build {
        name: "macOS 27.2 (26B123, iBoot mBoot-20457.41.3), 32 cores",
        config: Some(&super::t6041_25g83::CONFIG),
        ..BUILD_26B123
    },
];

pub(super) const BUILD_26B123: fw::variant::Build = fw::variant::Build {
    os_version: [27, 2, 0],
    name: "macOS 27.2 (26B123, iBoot mBoot-20457.41.3)",
    images: &[
        // Build b000 (G16C B1) of armfw_g16c.im4p, with every range iBoot fills zeroed
        // (`BOOT_FILLED_26B123`): the digest of the shipped image with the same ranges zeroed,
        // which any Mac that loads it has.
        crate::fwid::FirmwareBuild {
            name: "Apple GFX 26B123 for T6041 (build b000, iBoot-filled ranges zeroed)",
            text_size: 0x64000,
            data_size: 0xcc000,
            entropy: &[[0x5d88c, 0x5d96f]],
            boot_filled: BOOT_FILLED_26B123,
            text_sha256: [
                0x9a, 0x56, 0x06, 0x13, 0xa5, 0xc7, 0x4d, 0x8f, 0x0a, 0x54, 0xda, 0x43, 0xce, 0x5e,
                0x06, 0x89, 0x68, 0x1d, 0x76, 0xbe, 0x41, 0x18, 0xb3, 0xde, 0x59, 0x12, 0xc3, 0x55,
                0x4d, 0x9b, 0xed, 0x6f,
            ],
        },
        // The per-Mac measurements below stay until a Mac has booted with only the entry above.
        // 40-core J616C.
        crate::fwid::FirmwareBuild {
            name: "Apple GFX 26B123 for T6041 (normalized loaded image)",
            text_size: 0x64000,
            data_size: 0xcc000,
            entropy: &[[0x5d88c, 0x5d96f]],
            boot_filled: &[],
            text_sha256: [
                0xcc, 0x4c, 0xb8, 0x28, 0x54, 0x6d, 0x5e, 0xc6, 0x39, 0xfa, 0x14, 0xc1, 0xcc, 0x6c,
                0xef, 0xc7, 0x27, 0x40, 0x40, 0xfd, 0xbd, 0x5c, 0xb5, 0xa6, 0xec, 0xc4, 0x38, 0xb0,
                0x3c, 0x84, 0x90, 0x3b,
            ],
        },
        // 32-core J616C: the same digest on ten probes over two boots of a 26B123 stub
        // under system firmware 27.2.
        crate::fwid::FirmwareBuild {
            name: "Apple GFX 26B123 for T6041 (normalized loaded image, 32-core J616C)",
            text_size: 0x64000,
            data_size: 0xcc000,
            entropy: &[[0x5d88c, 0x5d96f]],
            boot_filled: &[],
            text_sha256: [
                0xc6, 0x5e, 0x9d, 0x34, 0xde, 0x7f, 0xa3, 0x30, 0x1a, 0x7e, 0x22, 0x44, 0xe5, 0x5a,
                0x96, 0xba, 0x79, 0x50, 0x84, 0x0c, 0x1f, 0x38, 0xdb, 0x7c, 0x2f, 0xa5, 0x00, 0x8e,
                0x91, 0x6e, 0x29, 0xdd,
            ],
        },
    ],
    variant: &fw::variant::Variant {
        ta_mode_1: true,
        render_id_at_create: true,
        ..fw::variant::V26B123
    },
    config: None,
};

/// What iBoot writes into the 26B123 build b000 TEXT it loads, in TEXT order: the same header
/// words, 39 boot parameter records and two tunable tables as on T8132
/// (`g16::hw::t8132::BOOT_FILLED_26B123_B000`), the records from 0x5d88c and the tables from
/// 0x5dabd.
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

const BUILD_25F84: fw::variant::Build = fw::variant::Build {
    os_version: [26, 5, 2],
    name: "macOS 26.5.2 (25F84, iBoot mBoot-18000.121.3)",
    images: &[crate::fwid::FirmwareBuild {
        name: "Apple GFX 25F84 for T6041 (normalized loaded image)",
        text_size: 0x60000,
        data_size: 0x138000,
        entropy: &[[0x5983a, 0x5991d]],
        boot_filled: &[],
        text_sha256: [
            0x6d, 0xa4, 0xd4, 0x42, 0x35, 0x35, 0x14, 0x44, 0xf6, 0xec, 0x00, 0x33, 0xf1, 0x9c,
            0xbf, 0x98, 0xd3, 0x43, 0x91, 0x28, 0x83, 0xe4, 0xe2, 0x94, 0xc1, 0x8b, 0xb8, 0xb8,
            0xa3, 0xc1, 0x83, 0xe8,
        ],
    }],
    // macOS writes these tiler segment values on this machine, not the two-cluster ones.
    variant: &fw::variant::Variant {
        ta_mode_1: true,
        ..fw::variant::V25F84
    },
    config: None,
};

/// The macOS 26.6.2 boot firmware (iBoot mBoot-18000.161.10) loads the 25G83 build the M4 Pro
/// runs. iBoot fills part of the loaded TEXT for each Mac, so each admitted image is a
/// measurement. Five are listed: the 32-core J616C's, which runs via [`BUILD_25G83_32CORE`]
/// with [`super::t6041_25g83::CONFIG`], and the 40-core J616C's, J614C's and J575C's, which
/// run with [`CONFIG_25G83`]. The J575C's is measured with its boot-filled ranges zeroed, as
/// are the 40-core J616C's and the J614C's under system firmware 27.2, whose iBoot fills the
/// same ranges.
pub(super) const BUILD_25G83: fw::variant::Build = fw::variant::Build {
    os_version: [26, 6, 2],
    name: "macOS 26.6.2 (25G83, iBoot mBoot-18000.161.10)",
    images: &[
        crate::fwid::FirmwareBuild {
            name: "Apple GFX 25G83 for T6041 (normalized loaded image, 32-core J616C)",
            text_size: 0x60000,
            data_size: 0x138000,
            entropy: &[[0x59839, 0x5991c]],
            boot_filled: &[],
            text_sha256: [
                0xaa, 0x11, 0x3e, 0xd6, 0x20, 0x79, 0xbc, 0xfd, 0xee, 0xf0, 0xf8, 0x6c, 0x2a, 0x8d,
                0x7e, 0xae, 0x9f, 0x90, 0x7b, 0x03, 0xbe, 0x28, 0xcc, 0xf2, 0x98, 0xc9, 0x43, 0x95,
                0x1d, 0x0e, 0xff, 0xc5,
            ],
        },
        crate::fwid::FirmwareBuild {
            name: "Apple GFX 25G83 for T6041 (normalized loaded image, 40-core J614C)",
            text_size: 0x60000,
            data_size: 0x138000,
            entropy: &[[0x59839, 0x5991c]],
            boot_filled: &[],
            text_sha256: [
                0x7c, 0x04, 0x36, 0x0e, 0x05, 0xa6, 0xb8, 0x62, 0x8f, 0x61, 0x26, 0x2d, 0x0a, 0x24,
                0x41, 0x66, 0x18, 0x7a, 0xd8, 0x7a, 0x73, 0x47, 0x16, 0xd8, 0x91, 0x09, 0x08, 0xe9,
                0x4f, 0xfe, 0xc0, 0x8a,
            ],
        },
        crate::fwid::FirmwareBuild {
            name: "Apple GFX 25G83 for T6041 (normalized loaded image, 40-core J575C)",
            text_size: 0x60000,
            data_size: 0x138000,
            entropy: &[[0x59839, 0x5991c]],
            // On this Mac iBoot also changes the header's load field and the SLID record from
            // boot to boot, so the header field and the whole record block are zeroed, as the
            // M5 builds do.
            boot_filled: &[(0x224, 4), (0x59839, 0x231)],
            text_sha256: [
                0x9f, 0x23, 0xd1, 0x88, 0x92, 0xd4, 0x82, 0x81, 0x78, 0xa4, 0x98, 0xb6, 0x7a, 0x14,
                0xe3, 0xe6, 0xa8, 0x36, 0x7c, 0xc4, 0x6a, 0x6b, 0x13, 0xae, 0x91, 0x02, 0xa4, 0x72,
                0x74, 0x0a, 0x3c, 0xcd,
            ],
        },
        crate::fwid::FirmwareBuild {
            name: "Apple GFX 25G83 for T6041 (normalized loaded image, 40-core J616C)",
            text_size: 0x60000,
            data_size: 0x138000,
            entropy: &[[0x59839, 0x5991c]],
            // 16-inch M4 Max (apple,j616c), 40-core, booted from macOS 26.6.2: iBoot fills the
            // J575C's two ranges here too, so the normalization is the same and one measurement
            // admits the image. A 16-inch M4 Max with this part came up with the desktop on this
            // entry's shape (render node, Vulkan via the Asahi ICD); see the pull request.
            boot_filled: &[(0x224, 4), (0x59839, 0x231)],
            text_sha256: [
                0xc3, 0x0b, 0x06, 0x01, 0x00, 0xad, 0x43, 0x36, 0xf8, 0xe1, 0x7f, 0xcf, 0xf8, 0x54,
                0x5b, 0xbb, 0x6f, 0x8e, 0xaa, 0xa0, 0x0c, 0x7f, 0x47, 0x80, 0xab, 0x79, 0x78, 0x49,
                0x42, 0xba, 0x3f, 0x88,
            ],
        },
        crate::fwid::FirmwareBuild {
            name: "Apple GFX 25G83 for T6041 (normalized loaded image, 40-core J614C, iBoot 27.2)",
            text_size: 0x60000,
            data_size: 0x138000,
            entropy: &[[0x59839, 0x5991c]],
            // Under system firmware 27.2 (mBoot-20457.41.3) iBoot fills the J614C's header load
            // field and SLID record block as it does on the J575C, so they are zeroed the same way.
            boot_filled: &[(0x224, 4), (0x59839, 0x231)],
            text_sha256: [
                0x1b, 0x54, 0x21, 0x51, 0x66, 0x75, 0x20, 0x5e, 0x0d, 0x90, 0x25, 0xd5, 0x5a, 0xf8,
                0x91, 0x10, 0xe1, 0xaf, 0xdf, 0x89, 0xda, 0xdb, 0x09, 0xf4, 0x81, 0xc6, 0x3d, 0x36,
                0x15, 0xa5, 0x2c, 0x7d,
            ],
        },
    ],
    // 40-core T6041 parts (J614C, J575C) stay on TA mode 1 until clustered tiling is tested on
    // 40-core hardware; 32-core parts run [`BUILD_25G83_32CORE`] below.
    variant: &fw::variant::Variant {
        ta_mode_1: true,
        ..fw::variant::V25G83
    },
    config: None,
};

/// 32-core T6041 (J616C) on 25G83: inherits the 25G83 image list (the 32- vs 40-core config
/// is chosen by probed core count) and tiles clustered with the four-cluster segment words
/// (`fw::m5::target::cluster_control`). A clustered RD32 Minecraft frame needs ~1600-2200 heap
/// blocks, past the 0x45e normal maximum, and at that maximum a four-cluster pass never starts
/// (reason 0 recoveries), so the heap may use every slot of the block table.
pub(super) const BUILD_25G83_32CORE: fw::variant::Build = fw::variant::Build {
    name: "macOS 26.6.2 (25G83, iBoot mBoot-18000.161.10), 32 cores",
    variant: &fw::variant::Variant {
        ta_mode_1: false,
        tvb_normal_blocks: crate::g17::fw::buffer::NORMAL_MAX_BLOCKS_FOUR_CLUSTERS,
        ..*BUILD_25G83.variant
    },
    ..BUILD_25G83
};

/// The 40-core M4 Max on 25G83: the 25F84 configuration with the 25G83 register map and
/// [`CHIP_25G83`].
const CONFIG_25G83: Config = Config {
    windows: &REGISTER_WINDOWS_25G83,
    reserved_slots: &[],
    chip: Some(&CHIP_25G83),
    firmware: fw::variant::Firmware::Identified(&[BUILD_25G83]),
    // The GPU is restarted after a real sleep, as on the 32-core part.
    sleep_restart: true,
    hib_keep_clients: false,
    ..BASE
};

/// The 40-core M4 Max on 26B123: [`BASE`] with GPU sleep restart enabled, matching the 32-core
/// 26B123 and 40-core 25G83 configurations.
const CONFIG_26B123: Config = Config {
    firmware: fw::variant::Firmware::Identified(&[BUILD_26B123]),
    sleep_restart: true,
    ..BASE
};

pub(crate) const CHIP_ID: u32 = 0x6041;

pub(crate) const REGISTER_WINDOWS: [RegisterWindow; 25] = [
    window(0, 0x5_0241_4000, 0x0, 0x4000, 0, 2),
    instances(
        window(3, 0x2_201c_4000, 0x8000, 0x1_8000, 0, 2),
        8,
        0x200_0000,
    ),
    window(4, 0x5_0244_c000, 0xd_0000, 0x4000, 0, 0),
    window(9, 0x5_003d_0000, 0xd_8000, 0x4000, 0, 2),
    window(10, 0x5_003c_0000, 0xe_0000, 0x4000, 0, 0),
    window(11, 0x5_003d_8000, 0xe_8000, 0x4000, 0, 2),
    window(12, 0x4_8565_c000, 0xf_0000, 0x4000, 0, 2),
    window(14, 0x5_0040_0000, 0xf_8000, 0x1_0000, 0, 0),
    window(15, 0x5_0cdc_0000, 0x11_0000, 0x4000, 0, 0),
    window(17, 0x2_8800_0000, 0x11_8000, 0x2_1400, 0, 2),
    instances(
        window(20, 0x2_8b00_0000, 0x14_0000, 0x4_0000, 0, 2),
        4,
        0x20_0000,
    ),
    window(22, 0x2_8900_0000, 0x24_8000, 0x8000, 0, 2),
    window(26, 0x2_88d0_4000, 0x25_8000, 0x8000, 0xd0_4000, 2),
    window(28, 0x2_88d5_8000, 0x26_8000, 0x8000, 0xd5_8000, 2),
    window(29, 0x2_88d1_0000, 0x27_8000, 0x4000, 0xd1_0000, 2),
    window(31, 0x2_88d4_0000, 0x28_0000, 0x4000, 0xd4_0000, 2),
    window(32, 0x2_88d6_0000, 0x28_8000, 0x2_0000, 0xd6_0000, 2),
    window(33, 0x2_88d4_4000, 0x2b_0000, 0x4000, 0xd4_4000, 2),
    window(34, 0x2_88d4_c000, 0x2b_8000, 0x200, 0xd4_c000, 2),
    window(35, 0x2_88e0_0000, 0x2c_0000, 0x4000, 0xe0_0000, 2),
    window(37, 0x2_88e4_0000, 0x2c_8000, 0x4000, 0xe4_0000, 2),
    window(39, 0x2_88e0_8000, 0x2d_0000, 0x8000, 0, 2),
    window(40, 0x2_88e1_c000, 0x2e_0000, 0x4000, 0xe1_c000, 2),
    window(41, 0x2_88e1_f800, 0x2e_b800, 0x4000, 0, 2),
    window(43, 0x2_88e6_0000, 0x2f_8000, 0x58, 0xe6_0000, 2),
];

/// The register map of the 25G83 build: the windows of [`REGISTER_WINDOWS`] (slot 3 holds the
/// eight memory controllers) laid out as 25G83 lays them out on the M4 Pro
/// ([`super::t6040::REGISTER_WINDOWS`]), from `+0x20_0000`, each window followed by a 16K
/// guard page, with no reserved slots. The windows after slot 3 lie 0x60000 further than the M4
/// Pro's, for its four more controllers.
pub(crate) const REGISTER_WINDOWS_25G83: [RegisterWindow; 25] = [
    window(0, 0x5_0241_4000, 0x20_0000, 0x4000, 0, 2),
    instances(
        window(3, 0x2_201c_4000, 0x20_8000, 0x1_8000, 0, 2),
        8,
        0x200_0000,
    ),
    window(4, 0x5_0244_c000, 0x2c_c000, 0x4000, 0, 0),
    window(9, 0x5_003d_0000, 0x2d_4000, 0x4000, 0, 2),
    window(10, 0x5_003c_0000, 0x2d_c000, 0x4000, 0, 0),
    window(11, 0x5_003d_8000, 0x2e_4000, 0x4000, 0, 2),
    window(12, 0x4_8565_c000, 0x2e_c000, 0x4000, 0, 2),
    window(14, 0x5_0040_0000, 0x2f_4000, 0x1_0000, 0, 0),
    window(15, 0x5_0cdc_0000, 0x30_8000, 0x4000, 0, 0),
    window(17, 0x2_8800_0000, 0x31_0000, 0x2_1400, 0, 2),
    instances(
        window(20, 0x2_8b00_0000, 0x33_8000, 0x4_0000, 0, 2),
        4,
        0x20_0000,
    ),
    window(22, 0x2_8900_0000, 0x43_c000, 0x8000, 0, 2),
    window(26, 0x2_88d0_4000, 0x44_8000, 0x8000, 0xd0_4000, 2),
    window(28, 0x2_88d5_8000, 0x45_4000, 0x8000, 0xd5_8000, 2),
    window(29, 0x2_88d1_0000, 0x46_0000, 0x4000, 0xd1_0000, 2),
    window(31, 0x2_88d4_0000, 0x46_8000, 0x4000, 0xd4_0000, 2),
    window(32, 0x2_88d6_0000, 0x47_0000, 0x2_0000, 0xd6_0000, 2),
    window(33, 0x2_88d4_4000, 0x49_4000, 0x4000, 0xd4_4000, 2),
    window(34, 0x2_88d4_c000, 0x49_c000, 0x200, 0xd4_c000, 2),
    window(35, 0x2_88e0_0000, 0x4a_4000, 0x4000, 0xe0_0000, 2),
    window(37, 0x2_88e4_0000, 0x4a_c000, 0x4000, 0xe4_0000, 2),
    window(39, 0x2_88e0_8000, 0x4b_4000, 0x8000, 0, 2),
    window(40, 0x2_88e1_c000, 0x4c_0000, 0x4000, 0xe1_c000, 2),
    window(41, 0x2_88e1_f800, 0x4c_b800, 0x4000, 0, 2),
    window(43, 0x2_88e6_0000, 0x4d_4000, 0x58, 0xe6_0000, 2),
];

// The 25G83 map holds the 25F84 windows, laid out as 25G83 lays out the M4 Pro's.
const _: () = {
    assert!(super::t604x::laid_out_25g83(
        &super::t6040::REGISTER_WINDOWS
    ));
    assert!(super::t604x::laid_out_25g83(&REGISTER_WINDOWS_25G83));
    let mut index = 0;
    while index < REGISTER_WINDOWS.len() {
        let (f84, g83) = (&REGISTER_WINDOWS[index], &REGISTER_WINDOWS_25G83[index]);
        assert!(
            f84.slot == g83.slot
                && f84.phys == g83.phys
                && f84.size == g83.size
                && f84.unk_18 == g83.unk_18
                && f84.unk_20 == g83.unk_20
                && f84.instances == g83.instances
                && f84.phys_stride == g83.phys_stride
        );
        index += 1;
    }
};

const RESERVED_SLOTS: [usize; 14] = [2, 5, 6, 7, 8, 27, 30, 38, 42, 46, 47, 48, 49, 52];

pub(crate) const PERF: PerfConfig = PerfConfig {
    states_a: [0, 1, 2, 3, 4, 6, 8, 10, 12, 14, 15],
    states_b: [0, 1, 2, 3, 4, 6, 7, 9, 11, 13, 15],
    relative_a: [0, 10, 18, 25, 31, 40, 50, 62, 70, 78, 100],
    relative_b: [0, 0, 22, 36, 47, 57, 68, 78, 84, 91, 100],
    sram_min_mv: 810,
};

pub(crate) const OPPS: usize = 16;

const _: () = {
    let mut index = 0;
    while index < PERF_STATES {
        assert!((PERF.states_a[index] as usize) < OPPS);
        assert!((PERF.states_b[index] as usize) < OPPS);
        index += 1;
    }
};

const MAX_POWER_MW: u32 = 129_702;

pub(super) const REGION_C: RegionCConfig = RegionCConfig {
    unk_54: 0x0fa0,
    unk_78: [1, 0, 0],
    max_power_mw: MAX_POWER_MW,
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

const CHIP: v25g83::Chip = v25g83::Chip {
    max_power_mw: Some(MAX_POWER_MW),
    leakage: Some({
        let mut words = [0; 56];
        words[0] = 0x44f9_c000;
        words[1] = 0x44f7_2000;
        words[2] = 0x44f4_b000;
        words[3] = 0x44f1_5000;
        words[32] = 0x43e4_0000;
        words[33] = 0x43e4_0000;
        words[34] = 0x43e4_0000;
        words[35] = 0x43e4_0000;
        words[52] = 0x4404_0000;
        words[54] = 0x43df_8000;
        words
    }),
    aon_table: false,
    hw_data_words: HW_DATA_WORDS,
    power_config_words: POWER_CONFIG_WORDS,
    perf_a_replicate_lanes: true,
    cs_perf_table: false,
    v26b123: Some(&CHIP_26B123),
};

/// The 26B123 values of both T6041 parts: four GPU clusters (g0TR..g3TR) and the SoC sensor,
/// and the relative-performance calibration observed on native 40-core 26B123 boots.
pub(super) const CHIP_26B123: v26b123::Chip = v26b123::Chip {
    clusters: 4,
    aon_sensors: &[
        v26b123::AonSensor {
            key: *b"g0TR",
            selector: 0x00c20001,
            config: 0x1401,
        },
        v26b123::AonSensor {
            key: *b"g1TR",
            selector: 0x00970001,
            config: 0x1401,
        },
        v26b123::AonSensor {
            key: *b"g2TR",
            selector: 0x00920001,
            config: 0x1401,
        },
        v26b123::AonSensor {
            key: *b"g3TR",
            selector: 0x00c70001,
            config: 0x1401,
        },
        v26b123::AonSensor {
            key: *b"r0TR",
            selector: 0x012c0001,
            config: 0x1401,
        },
    ],
    relative: Some(v26b123::RelativeCalibration {
        cores: 40,
        a: [
            0, 0x41219d11, 0x4194a46c, 0x41cd5835, 0x41f9b2d3, 0x42220d2d, 0x424ab13c, 0x4279cf40,
            0x428cb17b, 0x429da759, 0x42c80000,
        ],
        b: [
            0, 0, 0x41b4a529, 0x4213bdf0, 0x423d0842, 0x42679ce6, 0x42882108, 0x429d18c6,
            0x42a81085, 0x42b694a5, 0x42c80000,
        ],
    }),
    // T6041 is the reference the 26B123 builders encode.
    hardware_words: &[],
    power_state_words: &[],
};

/// [`CHIP`] for 25G83: its hardware data has 0 at `+0x2610`, and its power configuration keeps
/// the 25G83 starting values of the performance limiter ([`POWER_CONFIG_WORDS_25G83`]).
///
/// 25F84 runs with 1 there. On 25G83 the 40-core J614C then accepts work and marks it done,
/// but the GPU never runs it: no completion, no fault, every job times out. With 0, which is
/// also what the J616C's 25G83 contents have, compute and render work run.
const CHIP_25G83: v25g83::Chip = v25g83::Chip {
    hw_data_words: HW_DATA_WORDS_25G83,
    power_config_words: POWER_CONFIG_WORDS_25G83,
    ..CHIP
};

/// [`POWER_CONFIG_WORDS`] without its first three words, `+0x0 = 1`, `+0x44 = 0xc` and
/// `+0x9c = 338.0`.
///
/// They are state the firmware writes into its performance limiter while it runs (it sets
/// `+0x44` to 0xc itself, and `+0x9c` reaches 338.0 once the limit is at its floor), measured
/// from a running 25F84. Started with them, the 25G83 firmware lowers the limit at `+0x48`
/// (1000 at boot) on cold GPU power-ups and never raises it again: on the 40-core J575C it
/// reached 162 after 6,000 short Vulkan clients and the GPU ran at 46 % of its speed until a
/// reboot. With the 25G83 starting values (`+0x44 = 1`, as the M4 Pro and the J616C run),
/// the limit stays at 1000.
const POWER_CONFIG_WORDS_25G83: &[(usize, u32, usize)] = match POWER_CONFIG_WORDS {
    [(0x0, 0x1, 1), (0x44, 0xc, 1), (0x9c, 0x43a9_0000, 1), rest @ ..] => rest,
    _ => panic!("the first T6041 power configuration words must be +0x0, +0x44 and +0x9c"),
};

/// [`HW_DATA_WORDS`] without its last word, `+0x2610 = 1`.
const HW_DATA_WORDS_25G83: &[(usize, u32, usize)] = match HW_DATA_WORDS.split_last() {
    Some((&(0x2610, 1, 1), rest)) => rest,
    _ => panic!("the last T6041 hardware data word must be +0x2610"),
};

const HW_DATA_WORDS: &[(usize, u32, usize)] = &[
    (0xe0, 0x2008, 1),
    (0xe8, 0x20080000, 1),
    (0xf4, 0x2008, 1),
    (0xf8, 0x24cb, 1),
    (0xfc, 0xc98a2cfa, 1),
    (0x100, 0xf4f624cb, 1),
    (0x104, 0x1877e917, 1),
    (0x108, 0x38d924cb, 1),
    (0x10c, 0xbdab0000, 1),
    (0x2d8, 0xfff82000, 1),
    (0x2dc, 0xd32d2cdb, 1),
    (0x2e0, 0xf5002000, 1),
    (0x2e4, 0x21dae926, 1),
    (0x2e8, 0x38b62000, 1),
    (0x2ec, 0xc7420008, 1),
    (0x3e0, 0x7fe0, 1),
    (0x3e8, 0x7fe00000, 1),
    (0x3f4, 0x7fe0, 1),
    (0x3f8, 0x8000, 1),
    (0x400, 0x80000000, 1),
    (0x40c, 0x8000, 1),
    (0x5d8, 0x4b232645, 1),
    (0x5dc, 0xe98, 1),
    (0x5e0, 0xd5a2ea5f, 1),
    (0x5e4, 0x40003fff, 1),
    (0x5e8, 0xca5e4000, 1),
    (0x5ec, 0x4000f5a2, 1),
    (0xf6c, 0x1, 1),
    (0xf8c, 0xff, 1),
    (0xfac, 0x1, 1),
    (0xfb8, 0x1d, 1),
    (0x2594, 0x2e0000, 1),
    (0x2610, 0x1, 1),
];

const POWER_CONFIG_WORDS: &[(usize, u32, usize)] = &[
    (0x0, 0x1, 1),
    (0x44, 0xc, 1),
    (0x9c, 0x43a90000, 1),
    (0x200, 0x1, 1),
    (0x208, 0x162, 1),
    (0x210, 0xd89165f9, 1),
    (0x218, 0x1254c, 1),
    (0x698, 0xd8917807, 1),
    (0x69c, 0x13, 1),
    (0x6a8, 0x129a8, 1),
    (0x728, 0x4a714, 1),
    (0x7a8, 0x4a714, 1),
    (0x920, 0x3dd00000, 1),
    (0x9f0, 0x28, 1),
    (0xa70, 0x4, 1),
    (0xa7c, 0x0, 1),
    (0xa84, 0x3f800000, 1),
    (0xa8c, 0x3e0b4396, 1),
    (0xa9c, 0x3e99999a, 1),
    (0xaa8, 0x28, 1),
    (0xab8, 0x43b10000, 1),
    (0xac0, 0x162, 1),
    (0xad0, 0x0, 1),
    (0xae0, 0xc7fca200, 1),
    (0xaf0, 0x3e8, 1),
    (0xafc, 0x3f800000, 1),
    (0xb00, 0x3e0b4396, 1),
    (0xb04, 0x3e99999a, 1),
    (0xb08, 0x162, 1),
    (0xb2c, 0x2, 1),
    (0xb88, 0x42a00000, 1),
    (0xb90, 0x7, 1),
    (0xbc8, 0x3f7eb852, 1),
    (0xbcc, 0x3ba3d70a, 1),
    (0xbd0, 0x3f64c986, 1),
    (0xbd4, 0x403ea7f0, 1),
    (0x21f4, 0x42200000, 1),
    (0x2210, 0x28, 1),
    (0x2264, 0x1020, 1),
    (0x226c, 0x2a222aa2, 1),
    (0x2294, 0x40baaaaa, 1),
    (0x22a4, 0x42080000, 1),
    (0x22b0, 0x28, 1),
    (0x22c8, 0x1020, 1),
    (0x2868, 0x389d8, 1),
    (0x2874, 0x154, 1),
    (0x28d8, 0x47fd5300, 1),
    (0x29bc, 0x74, 1),
    (0x29c8, 0x3f772c23, 1),
    (0x29d0, 0x3d0d3dcb, 1),
    (0x29d8, 0x3cf5c290, 1),
    (0x29e8, 0x3f19999a, 1),
    (0x2a04, 0x4304ad79, 1),
    (0x2a0c, 0x162, 1),
    (0x2a2c, 0xc7fd10a9, 1),
    (0x2a44, 0x3f772c23, 1),
    (0x2a48, 0x3d0d3dcb, 1),
    (0x2a4c, 0x3cf5c290, 1),
    (0x2a50, 0x3f19999a, 1),
    (0x2a54, 0x162, 1),
    (0x2b18, 0x2ef94, 2),
    (0x2b20, 0x2e89, 1),
    (0x2b24, 0xe36, 1),
    (0x2b40, 0x1, 1),
    (0x2b94, 0x46023400, 1),
    (0x2b9c, 0x208d, 1),
    (0x2bc4, 0x47800000, 1),
    (0x2bcc, 0x3e8, 1),
    (0x2be8, 0x208d, 1),
    (0x2c40, 0x28, 1),
    (0x2c88, 0x3e8, 1),
    (0x2cec, 0x1, 1),
    (0x2cf0, 0xf, 1),
    (0x2cf4, 0x3, 1),
    (0x2cfc, 0x6, 1),
    (0x2f0c, 0x2a222aa2, 1),
    (0x3140, 0x29, 1),
    (0x3144, 0x24dd, 1),
    (0x3148, 0x4, 1),
    (0x314c, 0x20, 1),
    (0x3150, 0x29, 1),
    (0x3154, 0x10d2c39d, 1),
    (0x315c, 0x1d441, 1),
    (0x31e0, 0x29, 1),
    (0x31e4, 0x24a0, 1),
    (0x31e8, 0x4, 1),
    (0x31ec, 0x20, 1),
    (0x31f0, 0x29, 1),
    (0x31f4, 0x10f5cfb4, 1),
    (0x31fc, 0x1d4d8, 1),
    (0x3230, 0x29, 1),
    (0x3234, 0x24ba, 1),
    (0x3238, 0x4, 1),
    (0x323c, 0x20, 1),
    (0x3240, 0x29, 1),
    (0x3244, 0x10fe2d62, 1),
    (0x324c, 0x1d554, 1),
    (0x3280, 0x28, 1),
    (0x3284, 0x245c, 1),
    (0x3288, 0x4, 1),
    (0x328c, 0x20, 1),
    (0x3290, 0x28, 1),
    (0x3294, 0x10ec3bb1, 1),
    (0x329c, 0x1d5bc, 1),
    (0x32d0, 0x28, 1),
    (0x32d4, 0x246e, 1),
    (0x32d8, 0x4, 1),
    (0x32dc, 0x20, 1),
    (0x32e0, 0x29, 1),
    (0x32e4, 0x1101cc20, 1),
    (0x32ec, 0x1d640, 1),
    (0x3320, 0x28, 1),
    (0x3324, 0x2439, 1),
    (0x3328, 0x4, 1),
    (0x332c, 0x20, 1),
    (0x3330, 0x28, 1),
    (0x3334, 0x10f01dbd, 1),
    (0x333c, 0x1d6dd, 1),
    (0x33c0, 0x29, 1),
    (0x33c4, 0x2497, 1),
    (0x33c8, 0x4, 1),
    (0x33cc, 0x20, 1),
    (0x33d0, 0x29, 1),
    (0x33d4, 0x111077fe, 1),
    (0x33dc, 0x1d847, 1),
    (0x3460, 0x29, 1),
    (0x3464, 0x2480, 1),
    (0x3468, 0x4, 1),
    (0x346c, 0x20, 1),
    (0x3470, 0x29, 1),
    (0x3474, 0x110f91ba, 1),
    (0x347c, 0x1d8fa, 1),
    (0x3500, 0x28, 1),
    (0x3504, 0x243a, 1),
    (0x3508, 0x4, 1),
    (0x350c, 0x20, 1),
    (0x3510, 0x28, 1),
    (0x3514, 0x10f2bfe8, 1),
    (0x351c, 0x1d9a7, 1),
    (0x3550, 0x28, 1),
    (0x3554, 0x246d, 1),
    (0x3558, 0x4, 1),
    (0x355c, 0x20, 1),
    (0x3560, 0x28, 1),
    (0x3564, 0x113b3172, 1),
    (0x356c, 0x1da43, 1),
    (0x35a0, 0x28, 1),
    (0x35a4, 0x2483, 1),
    (0x35a8, 0x4, 1),
    (0x35ac, 0x20, 1),
    (0x35b0, 0x29, 1),
    (0x35b4, 0x114027af, 1),
    (0x35bc, 0x1dace, 1),
    (0x3640, 0x28, 1),
    (0x3644, 0x2486, 1),
    (0x3648, 0x4, 1),
    (0x364c, 0x20, 1),
    (0x3650, 0x29, 1),
    (0x3654, 0x112421ab, 1),
    (0x365c, 0x1db07, 1),
    (0x36e0, 0x29, 1),
    (0x36e4, 0x24ce, 1),
    (0x36e8, 0x4, 1),
    (0x36ec, 0x20, 1),
    (0x36f0, 0x29, 1),
    (0x36f4, 0x114de7b5, 1),
    (0x36fc, 0x1dbaa, 1),
    (0x3730, 0x29, 1),
    (0x3734, 0x24a1, 1),
    (0x3738, 0x4, 1),
    (0x373c, 0x20, 1),
    (0x3740, 0x29, 1),
    (0x3744, 0x11342213, 1),
    (0x374c, 0x1dc2e, 1),
    (0x3780, 0x28, 1),
    (0x3784, 0x2446, 1),
    (0x3788, 0x4, 1),
    (0x378c, 0x20, 1),
    (0x3790, 0x28, 1),
    (0x3794, 0x111ec867, 1),
    (0x379c, 0x1dcb7, 1),
    (0x37d0, 0x28, 1),
    (0x37d4, 0x2453, 1),
    (0x37d8, 0x4, 1),
    (0x37dc, 0x20, 1),
    (0x37e0, 0x29, 1),
    (0x37e4, 0x11273f2d, 1),
    (0x37ec, 0x1dd49, 1),
    (0x3820, 0x28, 1),
    (0x3824, 0x2470, 1),
    (0x3828, 0x4, 1),
    (0x382c, 0x20, 1),
    (0x3830, 0x28, 1),
    (0x3834, 0x1131becf, 1),
    (0x383c, 0x1ddc8, 1),
    (0x38c0, 0x29, 1),
    (0x38c4, 0x249c, 1),
    (0x38c8, 0x4, 1),
    (0x38cc, 0x20, 1),
    (0x38d0, 0x29, 1),
    (0x38d4, 0x1153d78e, 1),
    (0x38dc, 0x1df60, 1),
    (0x3960, 0x29, 1),
    (0x3964, 0x2484, 1),
    (0x3968, 0x4, 1),
    (0x396c, 0x20, 1),
    (0x3970, 0x29, 1),
    (0x3974, 0x114b8bd5, 1),
    (0x397c, 0x1dfe3, 1),
    (0x3a00, 0x29, 1),
    (0x3a04, 0x2522, 1),
    (0x3a08, 0x4, 1),
    (0x3a0c, 0x20, 1),
    (0x3a10, 0x29, 1),
    (0x3a14, 0x116ebefa, 1),
    (0x3a1c, 0x1e077, 1),
    (0x3a50, 0x29, 1),
    (0x3a54, 0x2494, 1),
    (0x3a58, 0x4, 1),
    (0x3a5c, 0x20, 1),
    (0x3a60, 0x29, 1),
    (0x3a64, 0x11455238, 1),
    (0x3a6c, 0x1e0d8, 1),
    (0x3aa0, 0x29, 1),
    (0x3aa4, 0x24a1, 1),
    (0x3aa8, 0x4, 1),
    (0x3aac, 0x20, 1),
    (0x3ab0, 0x29, 1),
    (0x3ab4, 0x1157064b, 1),
    (0x3abc, 0x1e165, 1),
    (0x3b1c, 0x2522, 1),
    (0x3b20, 0x4, 1),
    (0x3b24, 0x20, 1),
    (0x3b28, 0x29, 1),
    (0x3b2c, 0x116cd390, 1),
    (0x3b34, 0x1dbf1, 1),
    (0x3b40, 0x29, 1),
    (0x3b44, 0x34, 1),
    (0x3b5c, 0x2a222aa2, 1),
    (0x62c4, 0x1000000, 1),
    (0x62cc, 0x1010202, 1),
    (0x62d0, 0x1010a28, 1),
    (0x62d4, 0xa280201, 1),
    (0x62d8, 0x2010101, 1),
    (0x62dc, 0x1010a28, 1),
    (0x62e0, 0xa280101, 1),
    (0x62e4, 0x45000101, 1),
    (0x62e8, 0x4000200, 1),
    (0x62f4, 0x4a000000, 1),
    (0x62f8, 0x100, 1),
    (0x6304, 0xd7000000, 1),
    (0x6308, 0x29, 1),
    (0x6328, 0x67325452, 1),
    (0x632c, 0x67335452, 1),
    (0x6360, 0xf, 1),
    (0x63c8, 0x1, 1),
    (0x63cc, 0xd88be35c, 1),
    (0x63d0, 0x13, 1),
    (0x63d8, 0x13, 1),
    (0x63dc, 0xd891fc7b, 1),
    (0x63e0, 0x13, 1),
    (0x63e4, 0xd8633257, 1),
    (0x63e8, 0x13, 1),
    (0x63ec, 0xd863f8ef, 1),
    (0x63f0, 0x13, 1),
    (0x63f4, 0xd8903ed2, 1),
    (0x63f8, 0x13, 1),
    (0x63fc, 0xd89165f9, 1),
    (0x6400, 0x13, 1),
    (0x6404, 0xd891fc7b, 1),
    (0x6408, 0x13, 1),
    (0x6414, 0xab2ab62, 1),
    (0x6418, 0x7, 1),
    (0x641c, 0x30d40, 1),
    (0x6428, 0x1, 1),
    (0x650c, 0x89778246, 1),
];
