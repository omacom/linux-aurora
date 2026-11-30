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
