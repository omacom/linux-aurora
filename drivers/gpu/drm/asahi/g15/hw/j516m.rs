// SPDX-License-Identifier: GPL-2.0-only OR MIT

//! Measured J516M/T6034 30-core profile. Shares the six-channel G15C layout and
//! the firmware row with J514M, with its own machine.
//! Native rendering is verified; inherited J516C power/reference values remain
//! unqualified for sustained power and thermal behavior on this board.

use super::super::Config;

pub(crate) const CONFIG: Config = Config {
    machine: kernel::c_str!("apple,j516m"),
    ..super::t6034::CONFIG
};

/// The 14-core-CPU, 30-core-GPU J516M: its G15C revision and counts, and exactly 30 enabled
/// cores. Which cores are fused off differs between Macs of the same bin, so the mask itself is
/// not pinned (the per-cluster plausibility check in `start()` still applies).
pub(crate) const ENABLED_CORES: u32 = 30;

pub(crate) fn identity_matches(version: u32, counts: u32, cores: u64) -> bool {
    version == 0x07041100 && counts == 0x0021040a && cores.count_ones() == ENABLED_CORES
}
