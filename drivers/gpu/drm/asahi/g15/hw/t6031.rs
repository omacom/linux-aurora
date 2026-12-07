// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! T6031 (M3 Max, G15C) configuration, on every T6031 board whose boot loader hands the
//! native display over.
//!
//! One die, four clusters of ten core slots. The firmware is the same RTKit 2419 generation as
//! the T6030's and the initdata graph keeps the T6030 canonical VAs; what differs is the SoC
//! identity, the 40-bit enabled-core mask (two words), the source of the GPU regions (the
//! device tree node the boot loader fills, not an ADT export), the GPU power (its power domain;
//! there is no PMP vote), the initdata root version, a longer HardwareData record (0xb480
//! bytes, its fourth view at +0xb400) placed aligned and ASC-cached, the IOMapping table (17
//! slots at the T6031 register blocks) and the board images, built from the device tree, the
//! ADT's sensor rows and the J516C reference words. Every
//! value was measured on a J516C: the SGX identification
//! registers, the loaded firmware segment, the device tree the boot loader hands over and the
//! initdata of that machine.
//!
//! Admission is by SoC, as on T6030: the first start waits for the T6031 native display, which
//! the display gate enables only where the boot loader marked the handoff, and the loaded
//! firmware, the hardware identity, the core mask and the device tree's GPU regions must check
//! out. What is per machine comes from the device tree the boot loader fills from that
//! machine's ADT (operating points, voltages, gains, power zones, sensor rows). The few record
//! words neither carries (maximum power, relative powers, MTR masks; see `board::record`) are
//! the J516C reference machine's on every board, as the T6030 templates' machine's words are on
//! the J514S.

use super::super::Config;
use super::{FirmwareBuild, HwId, IoMap, Layout};

/// SGX register window (the `sgx` resource), physical.
const SGX: u64 = 0x4_0800_0000;
/// The die 0 interrupt controller.
const AIC: u64 = 0x2_9240_0000;

/// Base of the IOMapping firmware VAs and the gap left between consecutive mappings.
const IOMAP_BASE: u64 = 0xfffffc2068000000;
const IOMAP_GAP: u64 = 0x4000;
const PAGE: u64 = 0x4000;

/// Mappings in slot order: slot, physical address, mapped bytes (rounded up to pages below),
/// element bytes, writable. Slots 0 (Fender, 0x144000), 1 (AIC timer page), 2 (AIC software
/// interrupts), 3 (RGX), 7, 9 (metrology sensors), 11 (memory cache, eight 0xd8000
/// instances), 12 (AIC banked registers), 18-20 (telemetry dashboard), 21, 24, 25 (ANE), 26
/// (PMS metrology), 28 and 29 (GPU clock generator at `sgx + 0xe1c000`). The record carries
/// each slot's physical address, sizes and access flag.
const SLOTS: [(u8, u64, u64, u64, bool); 17] = [
    (0, SGX + 0xd0_0000, 0x14_4000, 0x14_4000, true),
    (1, 0x2_0e10_0000, 0x4000, 0x4000, false),
    (2, AIC + 0x1_4000, 0x4000, 0x4000, true),
    (3, SGX, 0x2_0000, 0x2_0000, true),
    (7, 0x2_9044_4000, 0x4000, 0x4000, false),
    (9, SGX + 0xe0_8000, 0x8000, 0x8000, true),
    (11, 0x2_2000_0000, 8 * 0xd_8000, 0xd_8000, true),
    (12, AIC + 0x4_c000, 0x4000, 0x4000, false),
    (18, 0x2_903d_0000, 0x4000, 0x4000, true),
    (19, 0x2_903c_0000, 0x4000, 0x4000, false),
    (20, 0x2_903d_8000, 0x4000, 0x4000, true),
    (21, SGX + 0xeb_4000, 0x4000, 0x4000, true),
    (24, SGX + 0x100_0000, 0x8000, 0x8000, true),
    (25, 0x3_c945_c000, 0x4000, 0x4000, true),
    (26, 0x2_9040_0000, 0x8000, 0x8000, false),
    (28, 0x2_a4dc_0000, 0x2_4000, 0x2_4000, false),
    (29, SGX + 0xe1_c000, 0x4000, 0x4000, false),
];

/// The record's per-slot sizes and access flags, in [`SLOTS`] order.
const fn record_slots() -> [(u32, u32, bool); 17] {
    let mut out = [(0, 0, false); 17];
    let mut i = 0;
    while i < SLOTS.len() {
        let (_, _, total, element, writable) = SLOTS[i];
        out[i] = (total as u32, element as u32, writable);
        i += 1;
    }
    out
}
const RECORD_SLOTS: [(u32, u32, bool); 17] = record_slots();

/// Unmapped slots whose IOMapping flag word the J516C record holds as 1.
const RECORD_EMPTY_WRITABLE: [u8; 9] = [4, 6, 8, 10, 13, 14, 15, 16, 17];

/// Packs the slots' firmware VAs: consecutive from [`IOMAP_BASE`], each mapping followed by one
/// unmapped page.
const fn iomaps() -> [IoMap; 17] {
    let mut out = [IoMap {
        slot: 0,
        pa: 0,
        map_bytes: 0,
        va: 0,
        delta: 0,
    }; 17];
    let mut va = IOMAP_BASE;
    let mut i = 0;
    while i < SLOTS.len() {
        let (slot, pa, bytes, _, _) = SLOTS[i];
        let delta = pa & (PAGE - 1);
        let map_bytes = (delta + bytes + PAGE - 1) & !(PAGE - 1);
        out[i] = IoMap {
            slot,
            pa: pa & !(PAGE - 1),
            map_bytes,
            va,
            delta,
        };
        va += map_bytes + IOMAP_GAP;
        i += 1;
    }
    out
}

/// HardwareDataB IOMapping records of the J516C.
pub(crate) const IOMAPS: [IoMap; 17] = iomaps();

/// The J516C initdata layout: the T6030 graph with the root version this firmware's host
/// driver sends and the longer HardwareData record, placed 16-byte aligned (the firmware's MTR
/// alarm handler does a 64-bit atomic in HardwareDataA; at the T6030 placement the record is
/// 4-byte aligned, which faulted on T8122) and mapped ASC-cached as a whole.
pub(crate) const LAYOUT: Layout = Layout {
    root_magic: 0x0c08e21e84820490,
    hwdata_va: 0xfffffc20406fb580,
    hwdata_size: 0xb480,
    hwdata_cached: None,
    hwdata_view: 0xb400,
    iomaps: &IOMAPS,
    record_slots: &RECORD_SLOTS,
    record_empty_writable: &RECORD_EMPTY_WRITABLE,
};

/// What iBoot writes into the macOS 14.x G15C b000 TEXT (RTKit-2419.140.12, LC_UUID
/// f9bea4a3-d65b-386d-b884-ecf2df7b159e) at load time, in TEXT order:
/// - the ImageInfo boot word at 0x4224 and the __DATA physical address at 0x423c;
/// - the values of the 34 patchbay TLV records in 0x5cf28..0x5d110 (tags and lengths stay
///   hashed);
/// - the entry count and 0x2d4-byte body of the two tunable tables at 0x5d110 and 0x5d3e8
///   (the 3-byte table headers stay hashed).
pub(crate) const BOOT_FILLED_14_G15C_B000: &[(u32, u32)] = &[
    (0x4224, 4),
    (0x423c, 8),
    (0x5cf30, 8),
    (0x5cf40, 8),
    (0x5cf50, 8),
    (0x5cf60, 4),
    (0x5cf6c, 1),
    (0x5cf75, 8),
    (0x5cf85, 8),
    (0x5cf95, 4),
    (0x5cfa1, 8),
    (0x5cfb1, 1),
    (0x5cfba, 1),
    (0x5cfc3, 8),
    (0x5cfd3, 8),
    (0x5cfe3, 8),
    (0x5cff3, 8),
    (0x5d003, 8),
    (0x5d013, 8),
    (0x5d023, 8),
    (0x5d033, 8),
    (0x5d043, 8),
    (0x5d053, 8),
    (0x5d063, 8),
    (0x5d073, 8),
    (0x5d083, 8),
    (0x5d093, 4),
    (0x5d09f, 8),
    (0x5d0af, 4),
    (0x5d0bb, 4),
    (0x5d0c7, 4),
    (0x5d0d3, 8),
    (0x5d0e3, 8),
    (0x5d0f3, 1),
    (0x5d0fc, 8),
    (0x5d10c, 4),
    (0x5d113, 1),
    (0x5d114, 0x2d4),
    (0x5d3eb, 1),
    (0x5d3ec, 0x2d4),
];

pub(crate) const CONFIG: Config = Config {
    name: "T6031 G15C",
    chip_id: 0x6031,
    gpu_variant: crate::hw::GpuVariant::C,
    gpu_revision: 0x12,
    uat_ias: 42,
    uat_oas: 42,
    num_clusters: 4,
    num_cores_per_cluster: 10,
    hw_ids: &[HwId {
        version: 0x07041100,
        counts: 0x0021040a,
    }],
    // Measured per-unit GKTS-only digests first, followed by the normalized macOS 14.x G15C b000
    // image (LC_UUID f9bea4a3-d65b-386d-b884-ecf2df7b159e) with every range iBoot fills zeroed
    // (`BOOT_FILLED_14_G15C_B000`), so all T6031 boards and memory sizes share one digest
    // independent of DRAM carveouts, chip ID/revision words and board tunables. A further build
    // can still be admitted for one boot with `g15_accept_text_prefix`, which logs its digest.
    firmware: &[
        FirmwareBuild {
            name: "macOS 14.7 stub firmware (iBoot-10151.140.19.700.2), J516C",
            machine: Some(kernel::c_str!("apple,j516c")),
            text_size: 0x64000,
            data_size: 0x140000,
            marker: 0x5cf28,
            boot_filled: &[],
            text_sha256: [
                0xc2, 0x6e, 0xc8, 0x9c, 0x11, 0x50, 0xeb, 0x65, 0x49, 0xcf, 0x60, 0x2e, 0x01,
                0x2d, 0x0c, 0x5f, 0x49, 0xeb, 0x75, 0x6e, 0x89, 0x6d, 0x6b, 0xb8, 0x34, 0x2c,
                0xb2, 0xc5, 0xd9, 0x8b, 0x33, 0x2c,
            ],
        },
        FirmwareBuild {
            name: "macOS 14.8 stub firmware, J516C",
            machine: Some(kernel::c_str!("apple,j516c")),
            text_size: 0x64000,
            data_size: 0x140000,
            marker: 0x5cf28,
            boot_filled: &[],
            text_sha256: [
                0x1b, 0xf2, 0xfd, 0x34, 0x76, 0xbe, 0xfe, 0x73, 0x6b, 0xc2, 0xc0, 0x70, 0xba,
                0xd4, 0x5f, 0x8b, 0xe3, 0x6b, 0x68, 0xcd, 0x11, 0xbc, 0xff, 0x16, 0xc9, 0x02,
                0x9d, 0x6b, 0xcd, 0xa0, 0x26, 0xcf,
            ],
        },
        // Two J516Cs (iBoot2 iBoot-10151.140.19.700.2, OS firmware 14.7; iBoot1 mBoot-20457.1.29
        // and mBoot-20457.41.3) load this TEXT. On the second, 10 boots, glxinfo on the M3 Max
        // renderer and a GLES compute job with no mismatches, no GPU faults (#289).
        FirmwareBuild {
            name: "J516C stub firmware, TEXT 125f0497 (seen with iBoot-10151.140.19.700.2)",
            machine: Some(kernel::c_str!("apple,j516c")),
            text_size: 0x64000,
            data_size: 0x140000,
            marker: 0x5cf28,
            boot_filled: &[],
            text_sha256: [
                0x12, 0x5f, 0x04, 0x97, 0xc7, 0x90, 0x4f, 0xde, 0x87, 0xb0, 0x5a, 0x92, 0x64,
                0xa8, 0x8c, 0xf0, 0x3b, 0xdb, 0x35, 0x72, 0xa1, 0x71, 0x5c, 0xec, 0x91, 0xbd,
                0x0f, 0x9b, 0x78, 0x24, 0x55, 0x44,
            ],
        },
        // Measured by the normal driver on J514C's 14.7 boot chain (system
        // firmware 26.5.2). Short native GL/Vulkan and normal-login checks passed;
        // power/thermal qualification remains open. Exact board identity is required.
        FirmwareBuild {
            name: "J514C macOS 14.7 boot-chain firmware",
            machine: Some(kernel::c_str!("apple,j514c")),
            text_size: 0x64000,
            data_size: 0x140000,
            marker: 0x5cf28,
            boot_filled: &[],
            text_sha256: [
                0x66, 0x99, 0x13, 0xfb, 0xa2, 0x73, 0x6e, 0x4b, 0x8f, 0x8a, 0x0f, 0x81,
                0xea, 0xdc, 0x5a, 0xc0, 0x0c, 0x9d, 0xc5, 0x1f, 0xdd, 0x4c, 0x9d, 0x37,
                0x70, 0xc6, 0x6d, 0x2b, 0x0a, 0x1e, 0x87, 0x86,
            ],
        },
        // The same TEXT as the J516C row above, on one J514C (OS firmware 14.7, system firmware
        // 26.6.2). With `g15_accept_text_prefix`, 3 boots with the GPU up; OpenGL 4.6 accelerated
        // and no asahi-g15 errors on the one checked; idle only. Exact board identity is
        // required; Vulkan, load and power/thermal qualification remain open.
        FirmwareBuild {
            name: "J514C stub firmware, TEXT 125f0497",
            machine: Some(kernel::c_str!("apple,j514c")),
            text_size: 0x64000,
            data_size: 0x140000,
            marker: 0x5cf28,
            boot_filled: &[],
            text_sha256: [
                0x12, 0x5f, 0x04, 0x97, 0xc7, 0x90, 0x4f, 0xde, 0x87, 0xb0, 0x5a, 0x92, 0x64,
                0xa8, 0x8c, 0xf0, 0x3b, 0xdb, 0x35, 0x72, 0xa1, 0x71, 0x5c, 0xec, 0x91, 0xbd,
                0x0f, 0x9b, 0x78, 0x24, 0x55, 0x44,
            ],
        },
        FirmwareBuild {
            name: "macOS 14.x G15C b000 firmware (RTKit-2419.140.12, boot-filled normalized)",
            machine: None,
            text_size: 0x64000,
            data_size: 0x140000,
            marker: 0x5cf28,
            boot_filled: BOOT_FILLED_14_G15C_B000,
            text_sha256: [
                0x5a, 0xef, 0x3e, 0xea, 0x32, 0x62, 0xf1, 0x86, 0x63, 0x34, 0xce, 0xfb, 0xa7,
                0x10, 0x07, 0x8d, 0xa9, 0x98, 0xde, 0xdc, 0x12, 0x7f, 0xc3, 0x07, 0x72, 0x34,
                0x20, 0x87, 0x0a, 0x54, 0xde, 0xfc,
            ],
        },
    ],
    // The SoC, as on T6030: the native display handoff, the firmware and hardware identity and
    // the device tree decide the rest (see the module comment).
    machine: kernel::c_str!("apple,t6031"),
    platform: super::Platform::DeviceTree,
    layout: &LAYOUT,
    board: super::Board::DeviceTree(&super::super::board::record::J516C),
    // Four clusters: the saved-state pointers at +0x2980 of the preemption buffer (0xd80 plus
    // 0x700 per cluster), UMA PTC 0x6000400020, DUPM 0x3c000000140 (32 N | 96 N << 32 for
    // N = 10 cores per cluster) and 0x1a0e9 = 0, with the saved-state pointers and the
    // 0x12091/0x101d9 words zero in every command, as this machine's driver encodes a queue's
    // first command. Read from 38 compute commands on a J516C; the two-cluster values fault
    // the first job on this GPU.
    compute: super::ComputeRegs {
        tail: 0x2980,
        ptc: 0x6000400020,
        dupm: 0x3c000000140,
        reg_1a0e9: 0,
        fresh: true,
    },
};
