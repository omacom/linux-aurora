#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Build T6041 initialization data and compare it with captures when given.

The 32-core 25G83 configuration is also built from the operating points the loader publishes
from the J616C's ADT, and must give the contents that unit ran with."""

import argparse
import re
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

DRIVER = Path(__file__).resolve().parents[2] / "drivers/gpu/drm/asahi"


def item(source, start):
    """Extract an item and its attributes."""
    at = source.index(start)
    line = source.rfind("\n", 0, at) + 1
    while True:
        previous = source.rfind("\n", 0, line - 1) + 1
        if line == 0 or not source[previous:line].lstrip().startswith("#["):
            break
        line = previous
    depth = 0
    end = at
    while True:
        c = source[end]
        if c in "([{":
            depth += 1
        elif c in ")]}":
            depth -= 1
            if depth == 0 and c == "}" and not re.match(
                r"(pub\(crate\) )?(const|static) (?!fn )", source[at:]
            ):
                return source[line : end + 1]
        elif c == ";" and depth == 0:
            return source[line : end + 1]
        end += 1


HEADER = r"""
#![allow(dead_code, unused_imports, unused_variables, clippy::all)]
use core::mem::size_of;
#[derive(Debug)]
pub struct Error(i32);
pub const EINVAL: Error = Error(-22);
pub const EOVERFLOW: Error = Error(-75);
impl From<core::num::TryFromIntError> for Error {
    fn from(_: core::num::TryFromIntError) -> Self { EINVAL }
}
pub type Result<T = ()> = core::result::Result<T, Error>;
pub unsafe trait Zeroable {}
macro_rules! static_assert { ($e:expr $(,)?) => { const _: () = assert!($e); }; }
pub fn clear<T: Zeroable>(object: &mut T) {
    unsafe { core::ptr::write_bytes(object as *mut T, 0, 1) }
}
const PAGE_SIZE: usize = 0x4000;
"""

INITDATA_ITEMS = [
    "pub(crate) const REGISTER_MAP_SLOTS",
    "pub(crate) struct RegisterWindow",
    "const RESERVED_SLOT_UNK_20",
    "pub(crate) struct RegisterMapEntry",
    "unsafe impl Zeroable for RegisterMapEntry",
    "impl RegisterMapEntry",
    "pub(crate) const PERF_STATES",
    "const PERF_LANES",
    "pub(crate) const OPP_CELLS",
    "pub(crate) struct Opp ",
    "pub(crate) struct PerfConfig",
    "pub(crate) struct PerfGroup",
    "unsafe impl Zeroable for PerfGroup",
    "struct PerfState",
    "impl PerfGroup",
    "fn perf_states",
    "pub(crate) struct CompletionRingDescriptor",
    "unsafe impl Zeroable for CompletionRingDescriptor",
    "const COMPLETION_RING_DESCRIPTORS",
    "pub(crate) const COMPLETION_RING_INDEX",
    "const COMPLETION_RING_ENTRIES",
    "const COMPLETION_RING_ENTRY_SIZE",
    "pub(crate) struct CompletionRing ",
    "pub(crate) struct HwDataArgs",
    "type Words",
    "fn fill_words",
    "pub(crate) const CONTEXT_SWITCH_TIMER_MASK",
    "pub(crate) const CONTEXT_SWITCH_TIMER_MULTIPLIER",
    "pub(crate) struct RegionCConfig",
    "pub(crate) struct RegionC ",
    "unsafe impl Zeroable for RegionC ",
    "impl RegionC ",
]

SOC_ITEMS = [
    "pub(crate) const CHIP_ID",
    "pub(crate) const REGISTER_WINDOWS",
    "pub(crate) const PERF",
    "pub(crate) const OPPS",
    "const REGION_C",
]

T6041_ITEMS = SOC_ITEMS + [
    "pub(crate) const REGISTER_WINDOWS_25G83",
    "const RESERVED_SLOTS",
    "const MAX_POWER_MW",
    "const CHIP: ",
    "const CHIP_25G83: ",
    "const CHIP_26B123: ",
    "const HW_DATA_WORDS: ",
    "const HW_DATA_WORDS_25G83: ",
    "const POWER_CONFIG_WORDS: ",
    "const POWER_CONFIG_WORDS_25G83: ",
]

V26B123_ITEMS = [
    "pub(crate) const REGISTER_MAP_SLOTS",
    "pub(crate) const GPTBAT_SIZE",
    "const SHARED_SLOTS",
    "pub(crate) fn register_slot",
    "pub(crate) struct RegisterTable",
    "unsafe impl Zeroable for RegisterTable",
    "impl RegisterTable",
    "pub(crate) struct HardwareArgs",
    "pub(crate) struct HardwareData",
    "unsafe impl Zeroable for HardwareData",
    "impl HardwareData",
    "fn override_words(",
    "pub(crate) struct Chip ",
    "pub(crate) struct RelativeCalibration",
    "pub(crate) struct AonSensor",
]

J616C_ITEMS = [
    "const REGISTER_WINDOWS: [",
    "const REGION_C",
    "const CHIP: ",
    "const POWER_CONFIG_WORDS",
]

T6041_OPP_HZ = [0, 338, 618, 796, 924, 952, 1056, 1062, 1182, 1182, 1312, 1242, 1380, 1326,
                1470, 1578]
T6041_OPP_MV = [
    [125, 600, 665, 705, 725, 770, 770, 810, 810, 860, 860, 900, 900, 940, 940, 1020],
    [125, 600, 665, 705, 725, 770, 770, 810, 810, 860, 860, 895, 895, 925, 925, 1020],
    [125, 600, 660, 700, 715, 770, 770, 805, 805, 860, 860, 900, 900, 940, 940, 1020],
    [125, 600, 660, 705, 730, 780, 780, 810, 810, 860, 860, 900, 900, 940, 940, 1020],
]
T6041_AUX = [(24, 585000), (338, 585000), (618, 635000), (796, 685000), (992, 720000),
             (1188, 770000), (1380, 855000), (1470, 885000)]

# The 32-core J616C's ADT /arm-io/sgx: perf-states (one table per cluster) and cs-perf-states
# (afr-perf-states is the same), as the loader publishes them in the device tree.
J616C_OPP_HZ = [0, 338, 618, 796, 924, 952, 1056, 1062, 1182, 1182, 1312, 1242, 1380, 1326,
                1470, 1578]
J616C_OPP_MV = [
    [125, 600, 650, 695, 720, 770, 770, 815, 815, 870, 870, 910, 910, 950, 950, 1030],
    [125, 595, 645, 690, 720, 760, 760, 805, 805, 850, 850, 890, 890, 930, 930, 1025],
    [125, 615, 660, 705, 725, 775, 775, 805, 805, 855, 855, 895, 895, 935, 935, 1030],
    [125, 600, 660, 700, 715, 770, 770, 805, 805, 860, 860, 900, 900, 940, 940, 1020],
]
J616C_AUX = [(24, 585000), (338, 585000), (618, 630000), (796, 680000), (992, 720000),
             (1188, 770000), (1380, 865000), (1470, 900000)]


def opps(name, hz, mv):
    rows = []
    for index, freq in enumerate(hz):
        cells = [m[index] * 1000 for m in mv] + [0] * (16 - len(mv))
        rows.append(
            "Opp { freq_hz: %d, volt_uv: [%s], cells: %d }"
            % (freq * 1_000_000, ", ".join(map(str, cells)), len(mv))
        )
    return "const %s: [Opp; %d] = [%s];\n" % (name, len(rows), ",\n".join(rows))


def aux(name, rows):
    body = ",\n".join(
        "Opp { freq_hz: %d, volt_uv: [%d, 0,0,0,0,0,0,0,0,0,0,0,0,0,0,0], cells: 1 }"
        % (mhz * 1_000_000, uv)
        for mhz, uv in rows
    )
    return "const %s: [Opp; %d] = [%s];\n" % (name, len(rows), body)


MAIN = r"""
fn build(
    chip_id: u32,
    windows: &[RegisterWindow],
    reserved: &[usize],
    perf: &PerfConfig,
    opps: &[Opp],
    aux: &[Opp],
    chip: &v25g83::Chip,
    region_c: &RegionCConfig,
    max_power_mw: u32,
    leakage: &[u32; 56],
    cores: u32,
) -> (Vec<u8>, Vec<u8>, Vec<u8>) {
    let args = HwDataArgs {
        chip_id,
        windows,
        reserved_slots: reserved,
        opps,
        perf,
        completion_rings: [
            CompletionRing { low_va: 0x70_03f0_0000, high_va: 0xffff_fc20_0000_0000 },
            CompletionRing { low_va: 0x70_03f2_8000, high_va: 0xffff_fc20_0002_8000 },
        ],
        qos_va: 0xffff_fc20_0004_0000,
    };
    let ext = v25g83::HwDataArgs25G83 { active_cores: cores, cs_opps: aux, afr_opps: aux, chip: Some(chip) };
    let mut hw: Box<v25g83::HwData25G83> = unsafe { Box::new(core::mem::zeroed()) };
    hw.init(&args, &ext).unwrap();
    let mut power: Box<v25g83::PowerConfig25G83> = unsafe { Box::new(core::mem::zeroed()) };
    power.init(0xffff_fc20_000d_3440, 0, 0, max_power_mw, leakage);
    power.apply_chip(chip).unwrap();
    let mut region: Box<RegionC> = unsafe { Box::new(core::mem::zeroed()) };
    region.init(region_c);
    region.max_power_mw = max_power_mw;
    let hw_bytes = unsafe {
        core::slice::from_raw_parts((&*hw as *const v25g83::HwData25G83).cast::<u8>(),
                                    size_of::<v25g83::HwData25G83>())
    }.to_vec();
    let region_bytes = unsafe {
        core::slice::from_raw_parts((&*region as *const RegionC).cast::<u8>(), size_of::<RegionC>())
    }.to_vec();
    (hw_bytes, power.0.to_vec(), region_bytes)
}

fn main() {
    let out = std::env::args().nth(1).unwrap();
    let word = |bytes: &[u8], at: usize| u32::from_le_bytes(bytes[at..at + 4].try_into().unwrap());

    // 40-core T6041 retains its measured static capture data and computes 0x9ec dynamically.
    let t6041_mw = t6041::CHIP.max_power_mw.unwrap();
    let t6041_leakage = t6041::CHIP.leakage.as_ref().unwrap();
    assert!(!t6041::CHIP.aon_table);
    assert!(!t6041::POWER_CONFIG_WORDS.iter().any(|&(off, _, _)| off == 0x9ec));
    let (hw, power, region) = build(t6041::CHIP_ID, &t6041::REGISTER_WINDOWS,
        &t6041::RESERVED_SLOTS, &t6041::PERF, &T6041_OPPS, &T6041_AUX, &t6041::CHIP,
        &t6041::REGION_C, t6041_mw, t6041_leakage, 40);
    assert_eq!(word(&power, 0x9ec), 0xbbfc_a403, "40-core dynamic 0x9ec must match 129702 mW");
    println!("T6041 initialization objects built");
    std::fs::write(format!("{}/t6041-hwdata.bin", out), &hw).unwrap();
    std::fs::write(format!("{}/t6041-power-config.bin", out), &power).unwrap();
    std::fs::write(format!("{}/t6041-region-c.bin", out), &region).unwrap();

    // 25G83: the same configuration with its own register map, and 0 at +0x2610.
    let (hw_g83, power_g83, region_g83) = build(t6041::CHIP_ID, &t6041::REGISTER_WINDOWS_25G83,
        &[], &t6041::PERF, &T6041_OPPS, &T6041_AUX, &t6041::CHIP_25G83, &t6041::REGION_C,
        t6041_mw, t6041_leakage, 40);
    println!("T6041 25G83 initialization objects built");
    // The power configuration keeps the 25G83 starting values of the performance limiter.
    let word = |b: &[u8], at: usize| u32::from_le_bytes(b[at..at + 4].try_into().unwrap());
    let changed = (0..power.len() / 4).map(|i| 4 * i)
        .filter(|&at| word(&power, at) != word(&power_g83, at)).collect::<Vec<_>>();
    assert_eq!(changed, [0x0, 0x44, 0x9c], "25G83 power configuration: only the limiter start");
    assert_eq!([word(&power, 0x0), word(&power, 0x44), word(&power, 0x9c)], [1, 0xc, 0x43a9_0000],
               "25F84 limiter state");
    assert_eq!([word(&power_g83, 0x0), word(&power_g83, 0x44), word(&power_g83, 0x9c)], [0, 1, 0],
               "25G83 limiter start");
    assert_eq!(region_g83, region, "the register map changes only the hardware data");
    let map = 0x640..0x640 + REGISTER_MAP_SLOTS * core::mem::size_of::<RegisterMapEntry>();
    let outside = |a: &[u8], b: &[u8]| a.iter().zip(b).enumerate()
        .filter(|(i, (x, y))| x != y && !map.contains(i)).map(|(i, _)| i).collect::<Vec<_>>();
    assert_eq!(outside(&hw_g83, &hw), [0x2610],
               "the 25G83 hardware data differs only in its register map and +0x2610");
    assert_eq!((hw[0x2610], hw_g83[0x2610]), (1, 0), "+0x2610: 1 on 25F84, 0 on 25G83");
    std::fs::write(format!("{}/t6041-25g83-hwdata.bin", out), &hw_g83).unwrap();

    // 32-core J616C (t6041_25g83) has NO static power, leakage, or 0x9ec fallback.
    assert!(t6041_25g83::CHIP.max_power_mw.is_none());
    assert!(t6041_25g83::CHIP.leakage.is_none());
    assert!(t6041_25g83::CHIP.aon_table);
    assert_eq!(t6041_25g83::REGION_C.max_power_mw, 0);
    assert_eq!(
        t6041_25g83::POWER_CONFIG_WORDS.iter().map(|&(off, _, _)| off).collect::<Vec<_>>(),
        vec![0x3b5c, 0x6328, 0x632c, 0x6360],
        "t6041_25g83 must carry only the four 4-cluster T6041 words"
    );

    // Build 32-core J616C from synthetic v2 DT calibration inputs and verify every dynamic word.
    let v2_perf = PerfConfig {
        states_a: [0, 1, 2, 3, 4, 6, 8, 10, 12, 14, 15],
        states_b: [0, 1, 2, 3, 4, 5, 7, 9, 11, 13, 15],
        relative_a: [0, 10, 18, 25, 31, 40, 50, 62, 70, 78, 100],
        relative_b: [0, 0, 22, 36, 47, 57, 68, 78, 84, 91, 100],
        sram_min_mv: 810,
    };
    let v2_mw = 95_432u32;
    let mut v2_leakage = [0u32; 56];
    v2_leakage[0..4].copy_from_slice(&[0x44f1_0000, 0x44f2_0000, 0x44f3_0000, 0x44f4_0000]);
    v2_leakage[32..36].copy_from_slice(&[0x4381_0000, 0x4382_0000, 0x4383_0000, 0x4384_0000]);
    v2_leakage[52] = 0x4390_0000;
    v2_leakage[54] = 0x43c0_0000;
    let (hw32_v2, power32_v2, region32_v2) = build(t6041::CHIP_ID, &t6041_25g83::REGISTER_WINDOWS, &[],
        &v2_perf, &J616C_OPPS, &J616C_AUX, &t6041_25g83::CHIP,
        &t6041_25g83::REGION_C, v2_mw, &v2_leakage, 32);
    assert_eq!(word(&power32_v2, 0xa04), v2_mw);
    assert_eq!(word(&power32_v2, 0x9e0), (v2_mw as f32).to_bits());
    assert_eq!(word(&power32_v2, 0x9ec), (-1000.0f32 / v2_mw as f32).to_bits());
    assert_eq!(word(&power32_v2, 0x3b5c), 0x2a22_2aa2);
    assert_eq!(word(&power32_v2, 0x6328), u32::from_be_bytes(*b"g2TR"));
    assert_eq!(word(&power32_v2, 0x632c), u32::from_be_bytes(*b"g3TR"));
    assert_eq!(word(&power32_v2, 0x6360), 0x5);
    for (i, &val) in v2_leakage.iter().enumerate() {
        assert_eq!(word(&power32_v2, 0x642c + 4 * i), val);
    }
    assert_eq!(word(&region32_v2, core::mem::offset_of!(RegionC, max_power_mw)), v2_mw);

    // Regression check: feeding the historical Oct 2026 calibration fixture reproduces the
    // exact J616C object hashes without keeping any static fallback constants in the driver.
    let hist_perf = PerfConfig {
        states_a: [0, 1, 2, 3, 4, 6, 8, 10, 12, 14, 15],
        states_b: [0, 1, 2, 3, 4, 5, 7, 9, 11, 13, 15],
        relative_a: [0, 9, 16, 23, 29, 38, 49, 60, 69, 79, 100],
        relative_b: [0, 0, 22, 36, 47, 57, 68, 78, 84, 91, 100],
        sram_min_mv: 810,
    };
    let hist_mw = 110_586u32;
    let mut hist_leakage = [0u32; 56];
    hist_leakage[0..4].copy_from_slice(&[0x44f0_3000, 0x44f3_0000, 0x44f0_3000, 0x44f3_0000]);
    hist_leakage[32..36].copy_from_slice(&[0x4373_0000; 4]);
    hist_leakage[52] = 0x437b_0000;
    hist_leakage[54] = 0x43bd_c000;
    let (hw32, power32, region32) = build(t6041::CHIP_ID, &t6041_25g83::REGISTER_WINDOWS, &[],
        &hist_perf, &J616C_OPPS, &J616C_AUX, &t6041_25g83::CHIP,
        &t6041_25g83::REGION_C, hist_mw, &hist_leakage, 32);
    println!("T6041 25G83 32-core initialization objects built");
    let fnv = |bytes: &[u8], skip: &[(usize, usize)]| {
        bytes.iter().enumerate().filter(|(i, _)| !skip.iter().any(|&(at, n)| (at..at + n).contains(i)))
            .fold(0xcbf2_9ce4_8422_2325u64, |h, (_, &b)| (h ^ u64::from(b)).wrapping_mul(0x100_0000_01b3))
    };
    assert_eq!(fnv(&hw32, &[(0x2620, 0x80), (0x26b8, 8)]), 0xd781_973f_9983_1e35,
               "the J616C hardware data");
    assert_eq!(fnv(&power32, &[(0x3b50, 8), (0x6318, 8), (0x63d4, 4)]), 0xc36d_7dba_a597_aac4,
               "the J616C power configuration");
    assert_eq!(fnv(&region32, &[]), 0x91a4_c670_17e3_0a24, "the J616C region C");
    assert_eq!(word(&power32, 0x9ec), (-1000.0 / hist_mw as f32).to_bits());
    assert!(t604x::laid_out_25g83(&t6041_25g83::REGISTER_WINDOWS));
    println!("T6041 25G83 32-core v2 calibrated objects verified");
    std::fs::write(format!("{}/t6041-25g83-32-hwdata.bin", out), &hw32_v2).unwrap();
    std::fs::write(format!("{}/t6041-25g83-32-power-config.bin", out), &power32_v2).unwrap();
    // Both T6041 configurations the 26B123 build admits carry its values: four clusters' and
    // the SoC's AON rows, and the calibration of the 40-core part only.
    for chip in [&t6041::CHIP, &t6041_25g83::CHIP] {
        let soc = chip.v26b123.expect("26B123 values");
        assert_eq!(soc.clusters, 4);
        let keys: Vec<[u8; 4]> = soc.aon_sensors.iter().map(|sensor| sensor.key).collect();
        assert_eq!(keys, [*b"g0TR", *b"g1TR", *b"g2TR", *b"g3TR", *b"r0TR"]);
        let relative = soc.relative.as_ref().expect("40-core calibration");
        assert_eq!((relative.cores, relative.a[10], relative.b[10]), (40, 0x42c8_0000, 0x42c8_0000));
    }
    // 26B123 HardwareData::init() must encode relative ladders as IEEE-754 f32 even
    // when no per-core native calibration table matches (e.g. 32-core J616C), while
    // preserving exact native calibration words when supplied (40-core T6041).
    let hw32_legacy: Box<v25g83::HwData25G83> = unsafe {
        let mut boxed: Box<v25g83::HwData25G83> = Box::new(core::mem::zeroed());
        core::ptr::copy_nonoverlapping(
            hw32.as_ptr(),
            (&mut *boxed as *mut v25g83::HwData25G83).cast::<u8>(),
            hw32.len(),
        );
        boxed
    };
    let mut table: Box<v26b123::RegisterTable> = unsafe { Box::new(core::mem::zeroed()) };
    table.init(&t6041_25g83::REGISTER_WINDOWS).unwrap();
    let mut hw26_none: Box<v26b123::HardwareData> = unsafe { Box::new(core::mem::zeroed()) };
    let args_none = v26b123::HardwareArgs {
        gptbat_va: 0xffff_fc20_0005_0000,
        gptbat_size: v26b123::GPTBAT_SIZE,
        completion_low: [0x70_03f0_0000, 0x70_03f2_8000],
        completion_high: [0xffff_fc20_0000_0000, 0xffff_fc20_0002_8000],
        qos_va: 0xffff_fc20_0004_0000,
        auxiliary_va: 0xffff_fc20_0006_0000,
        relative_words: None,
        overrides: &[],
    };
    hw26_none.init(&hw32_legacy, &table, &args_none).unwrap();
    let w26 = |b: &[u8], at: usize| u32::from_le_bytes(b[at..at + 4].try_into().unwrap());
    for i in 0..11 {
        let expected_a = (hist_perf.relative_a[i] as f32).to_bits();
        let expected_b = (hist_perf.relative_b[i] as f32).to_bits();
        assert_eq!(w26(&hw26_none.0, 0x19e4 + i * 4), expected_a,
                   "26B123 fallback relative_a[{i}] must be IEEE-754 f32");
        assert_eq!(w26(&hw26_none.0, 0x1a24 + i * 4), expected_b,
                   "26B123 fallback relative_b[{i}] must be IEEE-754 f32");
    }
    assert_eq!(w26(&hw26_none.0, 0x19e4 + 10 * 4), 0x42c8_0000);
    assert_eq!(w26(&hw26_none.0, 0x1a24 + 10 * 4), 0x42c8_0000);
    let native = t6041_25g83::CHIP.v26b123.unwrap().relative.as_ref().unwrap();
    let mut hw26_some: Box<v26b123::HardwareData> = unsafe { Box::new(core::mem::zeroed()) };
    let args_some = v26b123::HardwareArgs {
        relative_words: Some((native.a, native.b)),
        ..args_none
    };
    hw26_some.init(&hw32_legacy, &table, &args_some).unwrap();
    for i in 0..11 {
        assert_eq!(w26(&hw26_some.0, 0x19e4 + i * 4), native.a[i]);
        assert_eq!(w26(&hw26_some.0, 0x1a24 + i * 4), native.b[i]);
    }
    println!("T6041 26B123 values and HardwareData relative f32 conversion verified");
}
"""


def program():
    initdata = (DRIVER / "g17/fw/initdata.rs").read_text()
    v25g83 = (DRIVER / "g17/fw/initdata/v25g83.rs").read_text()
    t6041 = (DRIVER / "hw/t6041.rs").read_text()
    v25g83 = re.sub(r"use super::\{[^}]*\};", "use super::*;", v25g83, count=1)
    v25g83 = v25g83.replace("use kernel::prelude::*;", "")
    float_source = (DRIVER / "float.rs").read_text().split("impl<'a> TryFrom<of::Property")[0]
    float_source = re.sub(r"use kernel::\{.*?\};", "use super::*;", float_source, flags=re.S)
    code = [HEADER, "mod float {\n" + float_source + "\n}\n"]
    code += [item(initdata, name) for name in INITDATA_ITEMS]
    common = (DRIVER / "hw/t604x.rs").read_text().replace("use crate::g17::fw::initdata::RegisterWindow;", "use super::RegisterWindow;")
    code.append("mod t604x {\n%s\n}\n" % common)
    code.append("pub mod v25g83 {\n%s\n}\n" % v25g83)
    v26b123 = (DRIVER / "g17/fw/initdata/v26b123.rs").read_text()
    v26b123_use = (
        "use super::{clear, size_of, EINVAL, RegisterMapEntry, RegisterWindow, Result, Zeroable};"
    )
    code.append(
        "pub mod v26b123 {\n%s\n%s\n}\n"
        % (v26b123_use, "\n".join(item(v26b123, i) for i in V26B123_ITEMS))
    )
    j616c = (DRIVER / "hw/t6041_25g83.rs").read_text()
    for name, source, items in (("t6041", t6041, T6041_ITEMS), ("t6041_25g83", j616c, J616C_ITEMS)):
        body = "\n".join(item(source, i) for i in items)
        body = re.sub(r"(?m)^const ", "pub(crate) const ", body)
        code.append("pub mod %s {\nuse super::*;\nuse super::t604x::{instances, window};\n%s\n}\n" % (name, body))
    code.append(opps("T6041_OPPS", T6041_OPP_HZ, T6041_OPP_MV))
    code.append(aux("T6041_AUX", T6041_AUX))
    code.append(opps("J616C_OPPS", J616C_OPP_HZ, J616C_OPP_MV))
    code.append(aux("J616C_AUX", J616C_AUX))
    code.append(MAIN)
    return "\n".join(code)


def words(data):
    return struct.unpack("<%dI" % (len(data) // 4), data[: len(data) // 4 * 4])


def volatile(first, second):
    """Words that differ between two captures of the same object taken ~60 s apart: the
    firmware rewrites them while it runs."""
    a, b = Path(first).read_bytes(), Path(second).read_bytes()
    return [(4 * i, 4 * i + 3) for i, (x, y) in enumerate(zip(words(a), words(b))) if x != y]


def in_ranges(offset, ranges):
    return any(lo <= offset + 3 and offset <= hi for lo, hi in ranges)


def compress(diffs):
    """(offset, value) pairs to (offset, value, repeat) runs."""
    runs = []
    for offset, value in diffs:
        if runs and runs[-1][1] == value and runs[-1][0] + 4 * runs[-1][2] == offset:
            runs[-1][2] += 1
        else:
            runs.append([offset, value, 1])
    return runs


HW_RUNTIME = [(0xe88, 0xe8f), (0x2620, 0x269f), (0x26b8, 0x26bf)]
POWER_RUNTIME = [(0x3b50, 0x3b57), (0x6318, 0x631f), (0x63d4, 0x63d7)]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--mc", help="native configuration capture")
    parser.add_argument("--ha", help="native hardware-data capture")
    parser.add_argument("--ha-repeat", help="repeated hardware-data capture")
    parser.add_argument("--out")
    parser.add_argument("--overlay", action="store_true")
    args = parser.parse_args()
    captures = (args.mc, args.ha, args.ha_repeat)
    if any(captures) and not all(captures):
        parser.error("--mc, --ha and --ha-repeat go together")

    with tempfile.TemporaryDirectory() as tmp:
        tmp = Path(tmp)
        (tmp / "check.rs").write_text(program())
        subprocess.run(
            ["rustc", "--edition=2021", "-O", "-o", str(tmp / "check"), str(tmp / "check.rs")],
            check=True,
        )
        out = Path(args.out) if args.out else tmp
        out.mkdir(parents=True, exist_ok=True)
        subprocess.run([str(tmp / "check"), str(out)], check=True)
        hw = (out / "t6041-hwdata.bin").read_bytes()
        power = (out / "t6041-power-config.bin").read_bytes()

    if not args.mc:
        return
    mc = Path(args.mc).read_bytes()[:0x2718]
    ha = Path(args.ha).read_bytes()
    churn = volatile(args.ha, args.ha_repeat)
    failures = 0
    report = {}
    for name, ours, theirs, runtime, rewritten in (
        ("hwdata", hw, mc, HW_RUNTIME, []),
        ("power-config", power, ha, POWER_RUNTIME, churn),
    ):
        length = min(len(ours), len(theirs))
        ours_w, theirs_w = words(ours[:length]), words(theirs[:length])
        diffs, skipped = [], []
        for index, (a, b) in enumerate(zip(ours_w, theirs_w)):
            if a == b:
                continue
            offset = 4 * index
            if in_ranges(offset, runtime):
                skipped.append((offset, a, b, "host pointer/random"))
            else:
                diffs.append((offset, a, b))
        tail = [i for i, w in enumerate(words(theirs[length:])) if w]
        report[name] = (diffs, skipped, length, len(ours), len(theirs), tail)
        if args.overlay:
            print("// %s" % name)
            for offset, value, repeat in compress([(o, b) for o, a, b in diffs]):
                print("    (0x%x, 0x%x, %d)," % (offset, value, repeat))
            continue
        print("%s: compared 0x%x bytes (ours 0x%x, macOS 0x%x): %d words differ, %d skipped"
              % (name, length, len(ours), len(theirs), len(diffs), len(skipped)))
        moving = [i for i in range(length // 4) if in_ranges(4 * i, rewritten)]
        if moving:
            print("  %d of the compared words change while the firmware runs (macOS's first "
                  "capture is used)" % len(moving))
        for offset, a, b in diffs:
            print("  DIFF +0x%04x ours %#010x macOS %#010x" % (offset, a, b))
        for offset, a, b, why in skipped:
            print("  skip +0x%04x ours %#010x macOS %#010x (%s)" % (offset, a, b, why))
        if tail:
            print("  macOS has %d non-zero words past our object (firmware-rewritten: %s)"
                  % (len(tail), all(in_ranges(length + 4 * i, rewritten) for i in tail)))
        failures += len(diffs)
    if not args.overlay:
        print("RESULT: %s" % ("PASS" if failures == 0 else "%d differences" % failures))
        sys.exit(1 if failures else 0)


if __name__ == "__main__":
    main()
