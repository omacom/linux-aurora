#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Test real preserved-ADT GPU binning, rejection and the actual firmware table encoder."""
from common import HERE, kernel_root, output_dir, rustc, sha
import hashlib
import json
import struct
import subprocess

root = kernel_root()
out = output_dir()
fixture = HERE / 'fixtures/m4-perf-source.json'
if sha(fixture) != '9ddbafa50e3f517baafa7982c07d021609ae0a3c13828c1a2f05da50dc4f77e3':
    raise RuntimeError('Independently acquired original ADT performance fixture changed')
metadata = json.loads(fixture.read_text())
assert metadata['provenance']['source_sha256'] == '19c11cbd5e4bedc74670b6e188a8deb0f84207014728baed59344420bbfd225f'
properties = {name: bytes.fromhex(value) for name, value in metadata['properties_hex'].items()}

def node(props, children=()):
    image = struct.pack('<II', len(props), len(children))
    for name, value in props.items():
        image += name.encode().ljust(32, b'\0') + struct.pack('<I', len(value))
        image += value + b'\0' * (-len(value) % 4)
    return image + b''.join(children)

# Minimal synthetic envelope around exact measured properties, with no unrelated machine data.
image = node({'name': b'device-tree\0'}, [node({'name': b'arm-io\0'}, [node({'name': b'sgx\0', **properties})])])
blob = out / 'measured-perf.adt'
blob.write_bytes(image)
clpc_props = {
    'cpu-avg-limiter-input-tc': struct.pack('<I', 248),
    'cpu-lowpeak-limiter-input-tc': struct.pack('<I', 16),
    'cpu-lowpeak-limiter-ki': struct.pack('<I', 134217),
    'cpu-lowpeak-limiter-kp': struct.pack('<I', 33554),
}
sgx_with_power = dict(properties)
sgx_with_power['gpu-pwr-sample-period-aic-clks'] = struct.pack('<I', 200000)
sgx_with_power['gpu-power-sample-period'] = struct.pack('<I', 8)
image_clpc = node({'name': b'device-tree\0'}, [node({'name': b'arm-io\0'}, [
    node({'name': b'sgx\0', **sgx_with_power}),
    node({'name': b'pmgr\0'}, [node({'name': b'clpc\0', **clpc_props})]),
    node({'name': b'gfx-asc\0'}, [node({'name': b'iop-gfx-nub\0',
                                        'coredump-copy-buffer': struct.pack('<I', 0x8000)})]),
])])
blob_clpc = out / 'measured-perf-clpc.adt'
blob_clpc.write_bytes(image_clpc)
# One voltage table per cluster and the numbered firmware nub, as on T6031.
sgx_tables = dict(properties)
sgx_tables['perf-state-table-count'] = struct.pack('<I', 4)
def raised(table, mv):
    """The measured table with every voltage `mv` higher."""
    words = struct.unpack(f'<{len(table) // 4}I', table)
    return struct.pack(f'<{len(words)}I', *(w + mv * (i & 1) for i, w in enumerate(words)))
def aux_states(count):
    """{u64 dies, u64 count}, {u64 uV, u64 Hz}... and the SRAM floor in uV."""
    words = [1, count]
    for i in range(count):
        words += [605000 + 40000 * i, (24 + 200 * i) * 1000000]
    return struct.pack(f'<{len(words) + 1}Q', *words, 815000)
for name in ('perf-states', 'perf-states-sram'):
    sgx_tables[name] = b''.join(raised(properties[name], 5 * k) for k in range(4))
sgx_tables['cs-perf-states'] = aux_states(7)
sgx_tables['afr-perf-states'] = aux_states(6)
# Three other windows, then the eight memory controllers (the T6031 `mcc` node's shape).
mcc_reg = [(0x903c0000, 0x20000), (0x904d0000, 0x149c), (0x92818000, 0x4000)]
mcc_reg += [(0x20000000 + 0x2000000 * i, 0x2000000) for i in range(8)]
image_tables = node({'name': b'device-tree\0'}, [node({'name': b'arm-io\0'}, [
    node({'name': b'sgx\0', **sgx_tables}),
    node({'name': b'mcc\0', 'reg': b''.join(struct.pack('<2Q', *w) for w in mcc_reg)}),
    node({'name': b'gfx-asc\0'}, [node({'name': b'iop-gfx-nub0\0',
                                        'coredump-copy-buffer': struct.pack('<I', 0x8000)})]),
])])
blob_tables = out / 'measured-perf-tables.adt'
blob_tables.write_bytes(image_tables)
backend = root / 'drivers/gpu/drm/asahi/g16'
source = r'''
#![allow(dead_code)]
mod backend {
    pub mod adt { #[path = "@PARSER@"] pub mod perf; }
    pub mod fw { #[path = "@ENCODER@"] pub mod initdata; }
    pub mod board { #[path = "@SELECT@"] pub mod data; }
}
use backend::{adt::perf, board::data, fw::initdata as wire};
const MEASURED: &[u8] = include_bytes!("@FIXTURE@");
const MEASURED_CLPC: &[u8] = include_bytes!("@FIXTURE_CLPC@");
const MEASURED_TABLES: &[u8] = include_bytes!("@FIXTURE_TABLES@");
fn put32(out: &mut [u8], at: usize, value: u32) { out[at..at+4].copy_from_slice(&value.to_le_bytes()); }
fn property_offset(data: &[u8], name: &[u8]) -> usize {
    data.windows(32).position(|value| value.starts_with(name) && value[name.len()..].iter().all(|&x| x==0)).unwrap()
}
fn set_cell(data: &mut [u8], name: &[u8], value: u32) {
    let at = property_offset(data, name) + 36; put32(data, at, value);
}
fn source() -> perf::Source { perf::parse(MEASURED, b"gpu,t8132", 1).unwrap() }
fn tables() -> wire::Performance { data::select(&source()).unwrap() }
fn input(performance: wire::Performance) -> wire::Input {
    const HOST: u64 = wire::HOST_START;
    wire::Input {
        performance,
        va: core::array::from_fn(|i| HOST + 0x100000 + i as u64 * 0x100000),
        channel_state: core::array::from_fn(|i| HOST + 0x4000000 + i as u64 * 0x10000),
        channel_ring: core::array::from_fn(|i| HOST + 0x4004000 + i as u64 * 0x10000),
        loader_va: core::array::from_fn(|i| if wire::LOADERS[i].length==0 {0} else {HOST+0x5000000+i as u64*0x100000+(wire::LOADERS[i].pa&0x3fff)}),
        scratch: HOST+0xa000000, lower_uma: wire::BOOTSTRAP_START,
        lower_parameter: wire::BOOTSTRAP_START+0x8000, ktrace_mask:0, progress_recovery:1,
        enabled_cores: 10,
        aux: None, memory_controllers: 0,
        power_sample_clks:200_000, power_sample_us:8333, power_sample_period_ms:8,
        timebase_khz:24_000, avg_power_filter_tc_ms:248, lowpeak_limiter_tc_ms:16,
        lowpeak_limiter_ki_q16:134_217, lowpeak_limiter_kp_q16:33_554, coredump_copy_size:0x8000,
    }
}
fn encode(performance: wire::Performance) -> Result<[Vec<u8>; wire::OBJECT_COUNT], ()> {
    let mut buffers = wire::OBJECT_SIZE.map(|size| vec![0xa5; size]);
    wire::encode(&mut buffers.each_mut().map(|b| b.as_mut_slice()), &input(performance), 9)?;
    Ok(buffers)
}
fn get32(bytes: &[u8], at: usize) -> u32 { u32::from_le_bytes(bytes[at..at+4].try_into().unwrap()) }
#[test] fn measured_original_adt_produces_qualified_tables() {
    let s=source(); assert_eq!(s.count,16);
    // Keep the original frequency layout but use synthetic voltage bins.
    let mut s=s;
    s.core_mv[..16].copy_from_slice(&[100,600,650,700,750,750,800,800,850,850,900,900,950,950,1000,1000]);
    s.sram_mv[..16].copy_from_slice(&[800,800,800,800,800,800,800,800,850,850,900,900,950,950,1000,1000]);
    let p=data::select(&s).unwrap(); assert_eq!(p.count,10);
    assert_eq!(p.frequency,[0,338,618,796,928,1056,1170,1278,1338,1470,0]);
    assert_eq!(p.auxiliary,[0,338,618,796,836,952,1053,1152,1204,1326,0]);
    assert_eq!(p.voltage,[100,600,650,700,750,800,850,900,950,1000,0]);
    assert_eq!(p.sram,[800,800,800,800,800,800,850,900,950,1000,0]);
    assert_eq!(get32(&encode(p).unwrap()[wire::id::MAIN],0xfc0),10);
}
// J773g frequency layout with synthetic voltage bins, both with eleven groups.
fn j773g(core: [u32; 16], sram: [u32; 16]) -> perf::Source {
    let mhz=[0,338,618,796,928,952,1056,1053,1170,1152,1278,1204,1338,1326,1470,1578];
    let mut s=source(); s.count=16;
    s.frequency_mhz=[0;perf::MAX_STATES]; s.sram_frequency_mhz=[0;perf::MAX_STATES];
    s.core_mv=[0;perf::MAX_STATES]; s.sram_mv=[0;perf::MAX_STATES];
    s.frequency_mhz[..16].copy_from_slice(&mhz); s.sram_frequency_mhz[..16].copy_from_slice(&mhz);
    s.core_mv[..16].copy_from_slice(&core); s.sram_mv[..16].copy_from_slice(&sram);
    s
}
#[test] fn j773g_synthetic_bins_produce_eleven_rows_and_encode_all_of_them() {
    for (core,sram,voltage,row_sram) in [
        ([100,600,620,660,700,750,750,800,800,850,850,900,900,950,950,1000],
         [740,740,740,740,740,750,750,800,800,850,850,900,900,950,950,1000],
         [100,600,620,660,700,750,800,850,900,950,1000],
         [740,740,740,740,740,750,800,850,900,950,1000]),
        ([100,590,630,650,690,730,730,790,790,840,840,890,890,940,940,990],
         [760,760,760,760,760,760,760,790,790,840,840,890,890,940,940,990],
         [100,590,630,650,690,730,790,840,890,940,990],
         [760,760,760,760,760,760,790,840,890,940,990]),
    ] {
        let (p,name)=data::select_named(&j773g(core,sram)).unwrap();
        assert_eq!(name,"11-row"); assert_eq!(p.count,11);
        assert_eq!(p.frequency,[0,338,618,796,928,1056,1170,1278,1338,1470,1578]);
        assert_eq!(p.auxiliary,[0,338,618,796,928,952,1053,1152,1204,1326,1578]);
        assert_eq!(p.voltage,voltage); assert_eq!(p.sram,row_sram);
        let mut buffers=wire::OBJECT_SIZE.map(|size|vec![0xa5;size]);
        wire::encode(&mut buffers.each_mut().map(|b|b.as_mut_slice()),&input(p.clone()),10).unwrap();
        let main=&buffers[wire::id::MAIN];
        assert_eq!(get32(main,0xfc0),11); assert_eq!(get32(main,0xfc4),10);
        for i in 0..11 {
            assert_eq!(get32(main,0xfc8+i*4),p.frequency[i]);
            assert_eq!(get32(main,0x1808+i*4),p.auxiliary[i]);
            assert_eq!(get32(main,0x1008+i*16*4),p.voltage[i]);
            assert_eq!(get32(main,0x1408+(i*16+15)*4),p.sram[i]);
        }
    }
}
#[test] fn the_row_count_bounds_the_encoded_ceiling() {
    let j713=tables(); let j773g=data::select_named(&j773g(
        [100,600,620,660,700,750,750,800,800,850,850,900,900,950,950,1000],
        [740,740,740,740,740,750,750,800,800,850,850,900,900,950,950,1000])).unwrap().0;
    for (p,good,bad) in [(j713,[1,9],[0,10]),(j773g,[1,10],[0,11])] {
        for ceiling in good {
            let mut buffers=wire::OBJECT_SIZE.map(|size|vec![0xa5;size]);
            assert!(wire::encode(&mut buffers.each_mut().map(|b|b.as_mut_slice()),&input(p.clone()),ceiling).is_ok());
            assert_eq!(get32(&buffers[wire::id::MAIN],0xfc0),p.count as u32);
        }
        for ceiling in bad {
            let mut buffers=wire::OBJECT_SIZE.map(|size|vec![0xa5;size]);
            assert!(wire::encode(&mut buffers.each_mut().map(|b|b.as_mut_slice()),&input(p.clone()),ceiling).is_err());
            assert!(buffers.iter().all(|buffer|buffer.iter().all(|&byte|byte==0xa5)));
        }
    }
    // Rows past the count must stay zero, and the count must match the rows.
    let mut p=tables(); p.frequency[10]=1500; assert!(!p.valid());
    let mut p=tables(); p.count=11; assert!(!p.valid());
}
#[test]
fn g15s_power_config_uses_the_encoded_ceiling_and_machine_adt_limiter() {
    let mut sgx = source();
    sgx.count = 14;
    let (performance, shape) = data::select_named(&sgx).unwrap();
    assert_eq!((performance.count, shape), (9, "9-row"));
    assert_eq!(performance.frequency[8], sgx.frequency_mhz[13]);
    assert_eq!(performance.auxiliary[8], sgx.frequency_mhz[12]);
    sgx.core_mv[12] += 1;
    assert_eq!(data::select(&sgx), Err(perf::Error::Shape));

    let layout = &wire::G15S_26B123;
    let mut input = input(performance);
    input.enabled_cores = 18;
    // T6030 ADT /arm-io/pmgr/clpc & /arm-io/sgx limiter properties (24 MHz timebase).
    input.avg_power_filter_tc_ms = 300;
    input.lowpeak_limiter_tc_ms = 30;
    input.lowpeak_limiter_ki_q16 = 171_128;
    input.lowpeak_limiter_kp_q16 = 11_073;
    for (i, loader) in layout.loaders.iter().enumerate() {
        input.loader_va[i] = if loader.length != 0 && layout.slot(i).is_some() {
            wire::HOST_START + 0x5000000 + i as u64 * 0x100000 + (loader.pa & 0x3fff)
        } else {
            0
        };
    }
    let mut buffers = layout.object_size.map(|size| vec![0; size]);
    wire::encode_for(layout, &mut buffers.each_mut().map(|b| b.as_mut_slice()), &input, 8).unwrap();
    let power = &buffers[wire::id::POWER_PERFORMANCE];
    assert_eq!(get32(power, 0x04), 200_000);
    assert_eq!(get32(power, 0x08), 200_000);
    assert_eq!(get32(power, 0xb90), 800);
    assert_eq!(get32(power, 0x2c), 8);
    assert_eq!(get32(power, 0x30), 8);
    // Average-power filter: (300 * 1000) / 8333 = 36 samples -> 144, 35/36, 1/36.
    assert_eq!(get32(power, 0x29e4), 36 * 4);
    assert_eq!(get32(power, 0x29f0), wire::f32_bits(35, 36));
    assert_eq!(get32(power, 0x29f8), wire::f32_bits(1, 36));
    // Low-peak limiter: 30 / 8 = 3 periods -> 12, 2/3, 1/3, ki*dt, kp, 30 ms, 576000 clks.
    assert_eq!(get32(power, 0xa80), 3 * 4);
    assert_eq!(get32(power, 0xa8c), wire::f32_bits(2, 3));
    assert_eq!(get32(power, 0xa94), wire::f32_bits(1, 3));
    assert_eq!(get32(power, 0xa9c), wire::f32_bits(171_128 * 8, 65536 * 1000));
    assert_eq!(get32(power, 0xaac), wire::f32_bits(11_073, 65536));
    assert_eq!(get32(power, 0xad8), 30);
    assert_eq!(get32(power, 0xae0), 3 * 8 * 24_000);

    // Missing ADT power limiter / sampling inputs must fail closed on G15S as well.
    for bad in 0..5 {
        let mut bad_input = wire::Input {
            performance: input.performance.clone(),
            ..input
        };
        match bad {
            0 => bad_input.avg_power_filter_tc_ms = 0,
            1 => bad_input.lowpeak_limiter_tc_ms = 0,
            2 => bad_input.lowpeak_limiter_ki_q16 = 0,
            3 => bad_input.lowpeak_limiter_kp_q16 = 0,
            _ => bad_input.power_sample_period_ms = 0,
        }
        let mut out_bufs = layout.object_size.map(|size| vec![0xa5; size]);
        assert!(wire::encode_for(layout, &mut out_bufs.each_mut().map(|b| b.as_mut_slice()), &bad_input, 8).is_err());
        assert!(out_bufs.iter().all(|b| b.iter().all(|&x| x == 0xa5)));
    }
}
#[test] fn different_real_bin_values_reach_all_firmware_lanes() {
    let mut raw=MEASURED.to_vec();
    for name in [b"perf-states".as_slice(),b"perf-states-sram".as_slice()] {
        let at=property_offset(&raw,name)+36;
        for i in 0..16 {
            let hz=get32(&raw,at+i*8);let mv=get32(&raw,at+i*8+4);
            put32(&mut raw,at+i*8,if i==0 {0}else{hz+1_000_000});
            put32(&mut raw,at+i*8+4,mv+5);
        }
    }
    let p=data::select(&perf::parse(&raw, b"gpu,t8132", 1).unwrap()).unwrap();
    let encoded=encode(p.clone()).unwrap();let main=&encoded[wire::id::MAIN];
    for i in 0..10 {
        assert_eq!(get32(main,0xfc8+i*4),p.frequency[i]);
        assert_eq!(get32(main,0x1808+i*4),p.auxiliary[i]);
        for lane in 0..16 {
            assert_eq!(get32(main,0x1008+(i*16+lane)*4),p.voltage[i]);
            assert_eq!(get32(main,0x1408+(i*16+lane)*4),p.sram[i]);
        }
    }
    assert_eq!(p.frequency[9],1471);assert_eq!(p.voltage[9],975);
}
#[test] fn truncations_and_overflowing_tree_headers_reject_without_panic() {
    for end in 0..MEASURED.len() {assert!(perf::parse(&MEASURED[..end], b"gpu,t8132", 1).is_err());}
    for at in [0,4,40,property_offset(MEASURED,b"perf-states")+32,property_offset(MEASURED,b"compatible")+32] {
        let mut bad=MEASURED.to_vec();put32(&mut bad,at,u32::MAX);
        assert!(perf::parse(&bad, b"gpu,t8132", 1).is_err());
    }
    assert!(perf::parse(&vec![0;0x20_0001], b"gpu,t8132", 1).is_err());
    let mut deep=Vec::new();
    for _ in 0..34 {deep.extend_from_slice(&0u32.to_le_bytes());deep.extend_from_slice(&1u32.to_le_bytes());}
    deep.extend_from_slice(&[0;8]);assert!(perf::parse(&deep, b"gpu,t8132", 1).is_err());
    let mut padded=MEASURED.to_vec();padded.extend_from_slice(&[0;4096]);assert_eq!(perf::parse(&padded, b"gpu,t8132", 1),Ok(source()));
}
#[test] fn missing_wrong_identity_and_duplicate_required_properties_reject() {
    for name in [b"compatible".as_slice(),b"perf-state-count",b"perf-states",b"perf-states-sram"] {
        let mut bad=MEASURED.to_vec();let at=property_offset(&bad,name);bad[at]=b'X';
        assert!(perf::parse(&bad, b"gpu,t8132", 1).is_err());
    }
    let mut bad=MEASURED.to_vec();let at=property_offset(&bad,b"compatible")+36;bad[at]=b'X';
    assert_eq!(perf::parse(&bad, b"gpu,t8132", 1),Err(perf::Error::Identity));
    let mut bad=MEASURED.to_vec();let at=property_offset(&bad,b"perf-states-sram");
    bad[at..at+32].fill(0);bad[at..at+11].copy_from_slice(b"perf-states");
    assert_eq!(perf::parse(&bad, b"gpu,t8132", 1),Err(perf::Error::Duplicate));
}
#[test] fn metadata_shape_frequency_units_off_state_and_voltage_ranges_reject() {
    for (name,value) in [(b"perf-state-count".as_slice(),0),(b"perf-state-count",33),(b"perf-state-count",15),(b"perf-state-table-count",2),(b"gpu-num-perf-states",14)] {
        let mut bad=MEASURED.to_vec();set_cell(&mut bad,name,value);assert!(perf::parse(&bad, b"gpu,t8132", 1).is_err());
    }
    let at=property_offset(MEASURED,b"perf-states")+36;
    for (offset,value) in [(0,1),(8,0),(8,338_000_001),(8,3_001_000_000),(12,99),(12,1101)] {
        let mut bad=MEASURED.to_vec();put32(&mut bad,at+offset,value);assert!(perf::parse(&bad, b"gpu,t8132", 1).is_err());
    }
}
#[test] fn unsupported_shape_pairs_and_ordering_reject_before_encoding() {
    let mut s=source();s.count=15;assert!(data::select(&s).is_err());
    let mut s=source();s.core_mv[4]+=1;assert!(data::select(&s).is_err());
    let mut s=source();s.sram_mv[4]+=1;assert!(data::select(&s).is_err());
    let mut s=source();s.sram_frequency_mhz[4]+=1;assert!(data::select(&s).is_err());
    let mut s=source();s.frequency_mhz[4]=s.frequency_mhz[5]+1;s.sram_frequency_mhz[4]=s.frequency_mhz[4];assert!(data::select(&s).is_err());
    let mut s=source();s.frequency_mhz[7]=s.frequency_mhz[5];s.sram_frequency_mhz[7]=s.frequency_mhz[7];assert!(data::select(&s).is_err());
    let mut s=source();s.core_mv[14]=600;s.core_mv[15]=600;assert!(data::select(&s).is_err());
    // Three states at one voltage, and split pairs, match no layout.
    let mut s=source();s.core_mv[6]=s.core_mv[5];s.sram_mv[6]=s.sram_mv[5];assert!(data::select(&s).is_err());
    let mut s=source();s.core_mv[4]-=1;s.core_mv[6]-=1;assert!(data::select(&s).is_err());
}
#[test] fn eleven_row_shape_selects_all_eleven_rows_from_adt_without_board_check() {
    assert_eq!(data::select_named(&source()).unwrap().1,"10-row");
    // 11-row shape (J604/J773g): five low states, equal-voltage pairs 5/6 to 13/14, single top 15.
    let mhz=[0,338,618,796,928,952,1056,1053,1170,1152,1278,1204,1338,1326,1470,1578];
    let mv=[125,625,640,680,725,780,780,825,825,865,865,895,895,970,970,1045];
    let mut s=source();
    for i in 0..16 {
        s.frequency_mhz[i]=mhz[i];s.sram_frequency_mhz[i]=mhz[i];
        s.core_mv[i]=mv[i];s.sram_mv[i]=mv[i].max(780);
    }
    let (p,name)=data::select_named(&s).unwrap();
    assert_eq!(name,"11-row"); assert_eq!(p.count,11);
    assert_eq!(p.frequency,[0,338,618,796,928,1056,1170,1278,1338,1470,1578]);
    assert_eq!(p.auxiliary,[0,338,618,796,928,952,1053,1152,1204,1326,1578]);
    assert_eq!(p.voltage,[125,625,640,680,725,780,825,865,895,970,1045]);
    assert_eq!(p.sram,[780,780,780,780,780,780,825,865,895,970,1045]);
    let mut buffers=wire::OBJECT_SIZE.map(|size|vec![0xa5;size]);
    assert!(wire::encode(&mut buffers.each_mut().map(|b|b.as_mut_slice()),&input(p.clone()),10).is_ok());
    // An 11-row shape with one unequal pair matches no layout.
    let mut bad=s;bad.core_mv[9]+=1;bad.sram_mv[9]+=1;
    assert_eq!(data::select(&bad),Err(perf::Error::Shape));
}
#[test] fn invalid_encoder_input_is_refused_without_mutating_output() {
    for variant in 0..5 {
        let mut p=tables(); match variant {0=>p.frequency[1]=0,1=>p.auxiliary[5]=p.frequency[5]+1,2=>p.voltage[9]=1101,3=>p.sram[9]=100,_=>p.frequency[0]=1};
        let mut buffers=wire::OBJECT_SIZE.map(|size|vec![0xa5;size]);
        assert!(wire::encode(&mut buffers.each_mut().map(|b|b.as_mut_slice()),&input(p),9).is_err());
        assert!(buffers.iter().all(|buffer|buffer.iter().all(|&byte|byte==0xa5)));
    }
}
#[test] fn clpc_and_sgx_power_limiter_properties_parse_and_reject_zero() {
    let minimal = source();
    assert_eq!(minimal.avg_power_filter_tc_ms, None);
    assert_eq!(minimal.lowpeak_limiter_tc_ms, None);
    let full = perf::parse(MEASURED_CLPC, b"gpu,t8132", 1).unwrap();
    assert_eq!(full.power_sample_clks, Some(200_000));
    assert_eq!(full.power_sample_period_ms, Some(8));
    assert_eq!(full.avg_power_filter_tc_ms, Some(248));
    assert_eq!(full.lowpeak_limiter_tc_ms, Some(16));
    assert_eq!(full.lowpeak_limiter_ki_q16, Some(134_217));
    assert_eq!(full.lowpeak_limiter_kp_q16, Some(33_554));
    assert_eq!(full.coredump_copy_size, Some(0x8000));
    for name in [
        b"gpu-pwr-sample-period-aic-clks".as_slice(),
        b"gpu-power-sample-period",
        b"cpu-avg-limiter-input-tc",
        b"cpu-lowpeak-limiter-input-tc",
        b"cpu-lowpeak-limiter-ki",
        b"cpu-lowpeak-limiter-kp",
        b"coredump-copy-buffer",
    ] {
        let mut bad = MEASURED_CLPC.to_vec();
        set_cell(&mut bad, name, 0);
        assert_eq!(perf::parse(&bad, b"gpu,t8132", 1), Err(perf::Error::Range));
    }
    let mut unaligned = MEASURED_CLPC.to_vec();
    set_cell(&mut unaligned, b"coredump-copy-buffer", 0x8001);
    assert_eq!(perf::parse(&unaligned, b"gpu,t8132", 1), Err(perf::Error::Range));
}
#[test] fn one_voltage_table_per_cluster_is_selected_with_its_voltages() {
    let s=perf::parse(MEASURED_TABLES, b"gpu,t8132", 4).unwrap();
    assert_eq!((s.count,s.tables),(16,4));
    // The first table is as before; the numbered nub's crash copy buffer is found.
    let one=source();
    assert_eq!((s.frequency_mhz,s.core_mv,s.sram_mv),(one.frequency_mhz,one.core_mv,one.sram_mv));
    assert_eq!(s.coredump_copy_size,Some(0x8000));
    // Cluster k+1 of the fixture is 5 * (k + 1) mV above the first.
    let (first,p)=(data::select(&one).unwrap(),data::select(&s).unwrap());
    assert_eq!((p.tables,p.voltage,p.frequency),(4,first.voltage,first.frequency));
    for (k,cluster) in p.clusters.iter().enumerate() {
        for i in 0..p.count {
            assert_eq!(cluster.voltage[i],first.voltage[i]+5*(k as u32+1));
            assert_eq!(cluster.sram[i],first.sram[i]+5*(k as u32+1));
        }
    }
    assert!(p.valid());
    // A cluster whose pair does not share its voltage, and one with other frequencies.
    let mut bad=s.clone(); bad.clusters[1].core_mv[4]+=1;
    assert_eq!(data::select(&bad),Err(perf::Error::Shape));
    let mut bad=MEASURED_TABLES.to_vec();
    let at=property_offset(&bad,b"perf-states")+36+16*8*2+5*8;
    let hz=get32(&bad,at)+1_000_000; put32(&mut bad,at,hz);
    assert_eq!(perf::parse(&bad, b"gpu,t8132", 4),Err(perf::Error::Shape));
    // The count the row expects, and nothing else.
    for tables in [0,1,2,3,5,usize::MAX] {
        assert!(perf::parse(MEASURED_TABLES, b"gpu,t8132", tables).is_err());
    }
    assert!(perf::parse(MEASURED, b"gpu,t8132", 4).is_err());
    let mut bad=MEASURED_TABLES.to_vec();set_cell(&mut bad,b"perf-state-table-count",3);
    assert!(perf::parse(&bad, b"gpu,t8132", 3).is_err());
}
#[test] fn the_cs_and_afr_states_and_the_memory_controllers_parse() {
    let f=perf::parse_fabric(MEASURED_TABLES).unwrap();
    assert_eq!(f.memory_controllers,8);
    for (aux,count) in f.aux.iter().zip([7,6]) {
        assert_eq!((aux.count,aux.sram_floor_mv),(count,815));
        assert_eq!((aux.frequency_mhz[0],aux.mv[0]),(24,605));
        assert_eq!((aux.frequency_mhz[count-1],aux.mv[count-1]),(24+200*(count as u32-1),605+40*(count as u32-1)));
        assert_eq!(aux.frequency_mhz[count],0);
    }
    // A tree without them, or with a table of another shape, is refused.
    assert_eq!(perf::parse_fabric(MEASURED),Err(perf::Error::Missing));
    for (name,at,value) in [(b"cs-perf-states".as_slice(),0,2),(b"afr-perf-states",8,5),(b"cs-perf-states",8,17),
                            (b"afr-perf-states",16,99_999),(b"cs-perf-states",16+7*16,1_400_000),(b"reg",8+64,0x1000000)] {
        let mut bad=MEASURED_TABLES.to_vec();
        let at=property_offset(&bad,name)+36+at; put32(&mut bad,at,value);
        assert!(perf::parse_fabric(&bad).is_err(),"{name:?} {at:#x}");
    }
}
'''
for marker, value in {'PARSER': backend / 'adt/perf.rs', 'ENCODER': backend / 'fw/initdata.rs',
                      'SELECT': backend / 'board/data.rs', 'FIXTURE': blob,
                      'FIXTURE_CLPC': blob_clpc, 'FIXTURE_TABLES': blob_tables}.items():
    source = source.replace('@' + marker + '@', str(value))
path = out / 'perf.rs'
path.write_text(source)
binary = out / 'perf-tests'
subprocess.run(rustc() + ['--edition=2021', '--test', '-C', 'overflow-checks=yes', str(path), '-o', str(binary)], check=True)
run = subprocess.run([str(binary), '--test-threads=1'], text=True, capture_output=True)
print(run.stdout, end='')
print(run.stderr, end='')
run.check_returncode()
report = {'passed': True, 'test_groups': 13, 'hardware_validated': False,
          'fixture_sha256': sha(fixture), 'original_adt_sha256': metadata['provenance']['source_sha256'],
          'production_sha256': {str(p.relative_to(root)): sha(p) for p in
              [backend / 'adt.rs', backend / 'adt/perf.rs', backend / 'board.rs', backend / 'board/data.rs', backend / 'initdata.rs', backend / 'fw/initdata.rs']}}
(out / 'perf-results.json').write_text(json.dumps(report, indent=2) + '\n')
print(json.dumps(report))
