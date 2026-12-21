// SPDX-License-Identifier: GPL-2.0-only OR MIT

use crate::g17::fw::initdata::RegisterWindow;

const MMIO_APERTURE: u64 = 0xffff_fc21_8000_0000;

pub(super) const fn window(
    slot: usize,
    phys: u64,
    offset: u64,
    size: u32,
    unk_18: u64,
    unk_20: u32,
) -> RegisterWindow {
    RegisterWindow {
        slot,
        phys,
        va: MMIO_APERTURE + offset,
        size,
        unk_18,
        unk_20,
        instances: 1,
        phys_stride: 0,
    }
}

pub(super) const fn instances(window: RegisterWindow, instances: u32, phys_stride: u64) -> RegisterWindow {
    RegisterWindow {
        instances,
        phys_stride,
        ..window
    }
}

/// Whether `windows` are laid out as the 25G83 build lays out its register map: in order from
/// `+0x20_0000`, the pages of each window's instances followed by a 16K guard page.
pub(super) const fn laid_out_25g83(windows: &[RegisterWindow]) -> bool {
    let mut next = MMIO_APERTURE + 0x20_0000;
    let mut index = 0;
    while index < windows.len() {
        let window = &windows[index];
        let page_offset = window.phys & 0x3fff;
        if window.va != next + page_offset {
            return false;
        }
        let pages = (page_offset + window.size as u64 + 0x3fff) & !0x3fff;
        next += pages * window.instances as u64 + 0x4000;
        index += 1;
    }
    true
}

/// Ranges iBoot fills in the 26B123 build b000 G16S/G16C TEXT, in TEXT order: the header words
/// at 0x224 and 0x23c, the 39 boot parameter records from 0x5d88c, and the two tunable tables
/// at 0x5dabd/0x5de0d. Shared by T6040 and T6041.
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
