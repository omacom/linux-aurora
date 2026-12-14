// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! T6034 (M3 Max, G15C), the 30-core part on J514M and J516M.
//!
//! The four physical clusters share the T6031 command layout. Six memory
//! channels need a shorter cache mapping and repacked subsequent VAs.
//! Only full firmware identities measured on each board are admitted.
//! The inherited J516C power reference remains unqualified on T6034.

use super::super::Config;
use super::{FirmwareBuild, HwId, IoMap, Layout};

/// Six memory-cache elements, rather than the T6031 reference's eight.
const MCC_BYTES: u64 = 6 * 0xd_8000;
const IOMAP_GAP: u64 = 0x4000;

/// Keep the shared G15C physical apertures and pack firmware VAs after the
/// smaller memory-cache aperture. No seventh or eighth element is mapped.
const fn iomaps() -> [IoMap; 17] {
    let mut out = super::t6031::IOMAPS;
    let mut va = out[0].va;
    let mut k = 0;
    while k < out.len() {
        if out[k].slot == 11 {
            out[k].map_bytes = MCC_BYTES;
        }
        out[k].va = va;
        va += out[k].map_bytes + IOMAP_GAP;
        k += 1;
    }
    out
}

pub(crate) const IOMAPS: [IoMap; 17] = iomaps();

const fn record_slots() -> [(u32, u32, bool); 17] {
    let mut out = [(0, 0, false); 17];
    let mut k = 0;
    while k < out.len() {
        out[k] = super::t6031::LAYOUT.record_slots[k];
        if IOMAPS[k].slot == 11 {
            out[k].0 = MCC_BYTES as u32;
        }
        k += 1;
    }
    out
}

const RECORD_SLOTS: [(u32, u32, bool); 17] = record_slots();

pub(crate) const LAYOUT: Layout = Layout {
    iomaps: &IOMAPS,
    record_slots: &RECORD_SLOTS,
    ..super::t6031::LAYOUT
};

pub(crate) const CONFIG: Config = Config {
    name: "T6034 G15C",
    chip_id: 0x6034,
    gpu_variant: crate::hw::GpuVariant::C,
    // ID_VERSION's silicon revision byte: (0x07041100 >> 8) & 0xff.
    gpu_revision: 0x11,
    uat_ias: 42,
    uat_oas: 42,
    num_clusters: 4,
    num_cores_per_cluster: 10,
    hw_ids: &[HwId {
        version: 0x07041100,
        counts: 0x0021040a,
    }],
    // Measured raw digest first, followed by the normalized macOS 14.x G15C b000 image shared
    // by both T6034 boards (J514M and J516M).
    firmware: &[
        FirmwareBuild {
            name: "T6034 RTKit 2419.140.12 (J514M and J516M)",
            machine: None,
            text_size: 0x64000,
            data_size: 0x140000,
            marker: 0x5cf28,
            boot_filled: &[],
            text_sha256: [
                0x4c, 0xa2, 0x4b, 0x65, 0x8f, 0x8e, 0xbe, 0x7c, 0x27, 0x37, 0x5f, 0xdf, 0x38, 0xe4,
                0x1e, 0x5d, 0xaf, 0x86, 0x32, 0x51, 0x50, 0x77, 0xb5, 0x37, 0xca, 0x19, 0xe6, 0xd0,
                0xdc, 0x77, 0x04, 0xb7,
            ],
        },
        FirmwareBuild {
            name: "macOS 14.x G15C b000 firmware (RTKit-2419.140.12, boot-filled normalized)",
            machine: None,
            text_size: 0x64000,
            data_size: 0x140000,
            marker: 0x5cf28,
            boot_filled: super::t6031::BOOT_FILLED_14_G15C_B000,
            text_sha256: [
                0x5a, 0xef, 0x3e, 0xea, 0x32, 0x62, 0xf1, 0x86, 0x63, 0x34, 0xce, 0xfb, 0xa7, 0x10,
                0x07, 0x8d, 0xa9, 0x98, 0xde, 0xdc, 0x12, 0x7f, 0xc3, 0x07, 0x72, 0x34, 0x20, 0x87,
                0x0a, 0x54, 0xde, 0xfc,
            ],
        },
    ],
    machine: kernel::c_str!("apple,t6034"),
    platform: super::Platform::DeviceTree,
    layout: &LAYOUT,
    board: super::Board::DeviceTree(&super::super::board::record::J516C),
    // Binning changes enabled masks, not the four physical clusters or the
    // ten slots per cluster used by these G15C command words.
    compute: super::t6031::CONFIG.compute,
};

/// Fuse positions vary between Macs. Each admitted part has 30 enabled cores.
pub(crate) fn valid_core_count(cores: u64) -> bool {
    cores.count_ones() == 30
}
