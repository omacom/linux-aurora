#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Host tests for G15 boot-filled TEXT normalization and streaming lookup.

Compiles production drivers/gpu/drm/asahi/g15/identity/{matching,lookup}.rs
directly with rustc and checks the actual BOOT_FILLED_14_G15S_B000 and
BOOT_FILLED_14_G15C_B000 range tables extracted from hw.rs and hw/t6031.rs
against a real streaming SHA-256 implementation on synthetic images.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
G15 = ROOT / "drivers/gpu/drm/asahi/g15"


def extract_const(text: str, name: str) -> str:
    m = re.search(rf"pub\(crate\) const {name}:[^=]+=\s*&\[(.*?)\];", text, re.S)
    if not m:
        raise SystemExit(f"missing {name}")
    return m.group(0)


def extract_ranges(const_src: str):
    return [
        (int(a, 0), int(b, 0))
        for a, b in re.findall(
            r"\(\s*(0x[0-9a-fA-F]+|\d+)\s*,\s*(0x[0-9a-fA-F]+|\d+)\s*\)",
            const_src,
        )
    ]


def check_table(name: str, ranges, text_size: int, marker: int, pb_size: int):
    assert len(ranges) == 40, f"{name}: expected 40 ranges, got {len(ranges)}"
    prev_end = 0
    for off, ln in ranges:
        assert ln > 0, f"{name}: zero-length range at {off:#x}"
        assert off >= prev_end, f"{name}: unsorted or overlapping range {off:#x} < {prev_end:#x}"
        assert off + ln <= text_size, f"{name}: range {off:#x}+{ln:#x} exceeds {text_size:#x}"
        prev_end = off + ln
    # ImageInfo magic/UUID/patchbay-header (0x4200..0x4224 and 0x4228..0x423c) must stay hashed.
    for protected in (0x4200, 0x4204, 0x4208, 0x4214, 0x4223, 0x422c, 0x4230, 0x4234):
        assert not any(off <= protected < off + ln for off, ln in ranges), (
            f"{name}: protected ImageInfo byte {protected:#x} covered by boot_filled"
        )
    # GKTS tag+len (marker..marker+8) must stay hashed; entropy (marker+8..marker+16) is covered.
    for b in range(marker, marker + 8):
        assert not any(off <= b < off + ln for off, ln in ranges), (
            f"{name}: GKTS tag/len byte {b:#x} must remain hashed"
        )
    assert (marker + 8, 8) in ranges, f"{name}: missing GKTS value range"
    # Every patchbay TLV value range must leave its preceding 8-byte tag+len unzeroed.
    pb_end = marker + pb_size
    pb_ranges = [(o, l) for o, l in ranges if marker <= o < pb_end]
    assert len(pb_ranges) == 34, f"{name}: expected 34 patchbay TLV values, got {len(pb_ranges)}"
    cursor = marker
    for o, l in pb_ranges:
        assert o == cursor + 8, f"{name}: patchbay gap/overlap at {o:#x} (expected {cursor + 8:#x})"
        cursor = o + l
    assert cursor == pb_end, f"{name}: patchbay ended at {cursor:#x}, expected {pb_end:#x}"
    # Both tunable table 3-byte headers (pb_end..+3, pb_end+0x2d8..+3) must remain hashed.
    for hdr_base in (pb_end, pb_end + 0x2d8):
        for b in range(hdr_base, hdr_base + 3):
            assert not any(off <= b < off + ln for off, ln in ranges), (
                f"{name}: tunable header byte {b:#x} must remain hashed"
            )
        assert (hdr_base + 3, 1) in ranges and (hdr_base + 4, 0x2d4) in ranges


TEST_HARNESS = r'''
#[path = "@MATCHING@"]
mod matching;
#[path = "@LOOKUP@"]
mod lookup;

@G15S_CONST@
@G15C_CONST@

use lookup::{Measured, Verdict};

struct Sha256 {
    h: [u32; 8],
    buf: [u8; 64],
    buf_len: usize,
    total_len: u64,
}

impl Sha256 {
    const K: [u32; 64] = [
        0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5,
        0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174,
        0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
        0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967,
        0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85,
        0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
        0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
        0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2,
    ];

    fn new() -> Self {
        Self {
            h: [
                0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a,
                0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19,
            ],
            buf: [0u8; 64],
            buf_len: 0,
            total_len: 0,
        }
    }

    fn compress(&mut self, block: &[u8; 64]) {
        let mut w = [0u32; 64];
        for i in 0..16 {
            w[i] = u32::from_be_bytes([block[4 * i], block[4 * i + 1], block[4 * i + 2], block[4 * i + 3]]);
        }
        for i in 16..64 {
            let s0 = w[i - 15].rotate_right(7) ^ w[i - 15].rotate_right(18) ^ (w[i - 15] >> 3);
            let s1 = w[i - 2].rotate_right(17) ^ w[i - 2].rotate_right(19) ^ (w[i - 2] >> 10);
            w[i] = w[i - 16].wrapping_add(s0).wrapping_add(w[i - 7]).wrapping_add(s1);
        }
        let [mut a, mut b, mut c, mut d, mut e, mut f, mut g, mut h] = self.h;
        for i in 0..64 {
            let s1 = e.rotate_right(6) ^ e.rotate_right(11) ^ e.rotate_right(25);
            let ch = (e & f) ^ ((!e) & g);
            let t1 = h.wrapping_add(s1).wrapping_add(ch).wrapping_add(Self::K[i]).wrapping_add(w[i]);
            let s0 = a.rotate_right(2) ^ a.rotate_right(13) ^ a.rotate_right(22);
            let maj = (a & b) ^ (a & c) ^ (b & c);
            let t2 = s0.wrapping_add(maj);
            h = g; g = f; f = e; e = d.wrapping_add(t1);
            d = c; c = b; b = a; a = t1.wrapping_add(t2);
        }
        for (dst, add) in self.h.iter_mut().zip([a, b, c, d, e, f, g, h]) {
            *dst = dst.wrapping_add(add);
        }
    }

    fn update(&mut self, mut data: &[u8]) {
        self.total_len += data.len() as u64;
        if self.buf_len > 0 {
            let take = (64 - self.buf_len).min(data.len());
            self.buf[self.buf_len..self.buf_len + take].copy_from_slice(&data[..take]);
            self.buf_len += take;
            data = &data[take..];
            if self.buf_len == 64 {
                let block = self.buf;
                self.compress(&block);
                self.buf_len = 0;
            }
        }
        while data.len() >= 64 {
            let mut block = [0u8; 64];
            block.copy_from_slice(&data[..64]);
            self.compress(&block);
            data = &data[64..];
        }
        if !data.is_empty() {
            self.buf[..data.len()].copy_from_slice(data);
            self.buf_len = data.len();
        }
    }

    fn finish(mut self) -> [u8; 32] {
        let bits = self.total_len * 8;
        self.update(&[0x80]);
        let pad = if self.buf_len <= 56 { 56 - self.buf_len } else { 120 - self.buf_len };
        let zeros = [0u8; 64];
        if pad > 0 {
            self.update(&zeros[..pad]);
        }
        self.update(&bits.to_be_bytes());
        let mut out = [0u8; 32];
        for (i, word) in self.h.iter().enumerate() {
            out[4 * i..4 * i + 4].copy_from_slice(&word.to_be_bytes());
        }
        out
    }
}

fn sha256(data: &[u8]) -> [u8; 32] {
    let mut h = Sha256::new();
    h.update(data);
    h.finish()
}

fn sha256_normalized(image: &[u8], ranges: &[(u32, u32)]) -> Option<[u8; 32]> {
    lookup::validate_boot_filled(image.len(), ranges).then(|| {
        let mut h = Sha256::new();
        assert!(lookup::stream_boot_filled(image, ranges, |chunk| h.update(chunk)));
        h.finish()
    })
}

fn synthetic_image(text_size: usize, marker: usize, uuid_byte: u8) -> Vec<u8> {
    let mut img = vec![0x33u8; text_size];
    img[0x4200..0x4204].copy_from_slice(&0x1400_0011u32.to_le_bytes());
    img[0x4204..0x4208].copy_from_slice(&0x6469_7575u32.to_le_bytes());
    img[0x4214..0x4224].copy_from_slice(&[uuid_byte; 16]);
    img[marker..marker + 8].copy_from_slice(&lookup::MARKER);
    img
}

fn exercise_boot_filled_table(
    text_size: usize,
    data_size: u64,
    marker: usize,
    uuid_byte: u8,
    ranges: &'static [(u32, u32)],
    protected_offsets: &[usize],
) {
    let base = synthetic_image(text_size, marker, uuid_byte);

    // Reference copy zeroed directly in memory must produce the exact same SHA-256 as streaming.
    let mut reference = base.clone();
    for &(off, len) in ranges {
        reference[off as usize..off as usize + len as usize].fill(0);
    }
    let pinned_digest = sha256(&reference);
    assert_eq!(sha256_normalized(&base, ranges), Some(pinned_digest));

    let pinned = Measured {
        text_size: text_size as u64,
        data_size,
        marker: marker as u32,
        sha256: pinned_digest,
    };

    // Simulate distinct Macs with different DRAM carveouts, chip ID/revision, DATA PA and tunables.
    for variant in [0x11u8, 0x7eu8] {
        let mut loaded = base.clone();
        for &(off, len) in ranges {
            loaded[off as usize..off as usize + len as usize].fill(variant);
        }
        assert_eq!(lookup::marker(&loaded), Ok(marker));
        loaded[marker + 8..marker + 16].fill(0);
        let raw_measured = Measured {
            text_size: text_size as u64,
            data_size,
            marker: marker as u32,
            sha256: sha256(&loaded),
        };
        assert_ne!(raw_measured.sha256, pinned_digest);
        let v = lookup::verdict_normalized(
            &raw_measured,
            [(pinned, true, ranges)],
            0,
            |r| sha256_normalized(&loaded, r),
        );
        assert_eq!(v, Verdict::Pinned(0));
    }

    // Mutating ANY protected byte outside the boot-filled ranges must be refused.
    for &protected in protected_offsets {
        let mut tampered = base.clone();
        tampered[protected] ^= 0x01;
        tampered[marker + 8..marker + 16].fill(0);
        let raw_measured = Measured {
            text_size: text_size as u64,
            data_size,
            marker: marker as u32,
            sha256: sha256(&tampered),
        };
        let v = lookup::verdict_normalized(
            &raw_measured,
            [(pinned, true, ranges)],
            0,
            |r| sha256_normalized(&tampered, r),
        );
        assert_eq!(v, Verdict::Refused, "protected offset {protected:#x} must not be ignored");
    }

    // An unpinned non-b000 image (different UUID/code bytes) is refused with override disabled.
    let mut non_b000 = synthetic_image(text_size, marker, uuid_byte ^ 0x5a);
    non_b000[marker + 8..marker + 16].fill(0);
    let non_b000_measured = Measured {
        text_size: text_size as u64,
        data_size,
        marker: marker as u32,
        sha256: sha256(&non_b000),
    };
    let v = lookup::verdict_normalized(
        &non_b000_measured,
        [(pinned, true, ranges)],
        0,
        |r| sha256_normalized(&non_b000, r),
    );
    assert_eq!(v, Verdict::Refused, "non-b000 image must be refused without override");
}

#[test]
fn sha256_matches_nist_abc_vector() {
    assert_eq!(
        sha256(b"abc"),
        [
            0xba, 0x78, 0x16, 0xbf, 0x8f, 0x01, 0xcf, 0xea,
            0x41, 0x41, 0x40, 0xde, 0x5d, 0xae, 0x22, 0x23,
            0xb0, 0x03, 0x61, 0xa3, 0x96, 0x17, 0x7a, 0x9c,
            0xb4, 0x10, 0xff, 0x61, 0xf2, 0x00, 0x15, 0xad,
        ],
    );
}

#[test]
fn g15c_boot_filled_admits_varied_iboot_bytes_and_refuses_outside_edits() {
    exercise_boot_filled_table(
        0x64000,
        0x140000,
        0x5cf28,
        0xf9,
        BOOT_FILLED_14_G15C_B000,
        &[0x200, 0x4200, 0x4214, 0x5cf28, 0x5cf38, 0x5d110, 0x5d3e8, 0x5d6c0],
    );
}

#[test]
fn g15s_boot_filled_admits_varied_iboot_bytes_and_refuses_outside_edits() {
    exercise_boot_filled_table(
        0x5c000,
        0x114000,
        0x58e88,
        0xdb,
        BOOT_FILLED_14_G15S_B000,
        &[0x200, 0x4200, 0x4214, 0x58e88, 0x58e98, 0x59070, 0x59348, 0x59620],
    );
    let short = vec![0xaa; 0x59000];
    assert!(sha256_normalized(&short, BOOT_FILLED_14_G15S_B000).is_none());
}
'''

# Each mutant maps to (before, after, expected_failed_test).
MUTANTS = {
    "skip-zeroing": (
        "        let mut rem = len as usize;\n"
        "        while rem > 0 {\n"
        "            let n = rem.min(ZEROS.len());\n"
        "            update(&ZEROS[..n]);\n"
        "            rem -= n;\n"
        "        }",
        "        update(&image[start..end]);",
        "g15c_boot_filled_admits_varied_iboot_bytes_and_refuses_outside_edits",
    ),
    "drop-validate-before-emit": (
        "    if !validate_boot_filled(image.len(), ranges) {\n"
        "        return false;\n"
        "    }\n"
        "    const ZEROS: [u8; 64] = [0u8; 64];\n"
        "    let mut cursor = 0usize;\n"
        "    for &(off, len) in ranges {\n"
        "        let start = off as usize;\n"
        "        let end = start + len as usize;\n"
        "        if start > cursor {\n"
        "            update(&image[cursor..start]);\n"
        "        }\n"
        "        let mut rem = len as usize;\n"
        "        while rem > 0 {\n"
        "            let n = rem.min(ZEROS.len());\n"
        "            update(&ZEROS[..n]);\n"
        "            rem -= n;\n"
        "        }\n"
        "        cursor = end;\n"
        "    }\n"
        "    if cursor < image.len() {\n"
        "        update(&image[cursor..]);\n"
        "    }\n"
        "    true",
        "    const ZEROS: [u8; 64] = [0u8; 64];\n"
        "    let mut prev_end = 0usize;\n"
        "    let mut cursor = 0usize;\n"
        "    for &(off, len) in ranges {\n"
        "        let start = off as usize;\n"
        "        if len == 0 || start < prev_end { return false; }\n"
        "        let Some(end) = start.checked_add(len as usize) else { return false; };\n"
        "        if end > image.len() { return false; }\n"
        "        if start > cursor { update(&image[cursor..start]); }\n"
        "        let mut rem = len as usize;\n"
        "        while rem > 0 { let n = rem.min(ZEROS.len()); update(&ZEROS[..n]); rem -= n; }\n"
        "        prev_end = end;\n"
        "        cursor = end;\n"
        "    }\n"
        "    if cursor < image.len() { update(&image[cursor..]); }\n"
        "    true",
        "lookup::tests::stream_boot_filled_rejects_invalid_ranges_without_emitting",
    ),
    "ignore-boot-filled": (
        "        let Some(actual) = hash(boot_filled) else {\n"
        "            continue;\n"
        "        };",
        "        let _ = (&mut hash, boot_filled);\n"
        "        let actual = m.sha256;",
        "g15c_boot_filled_admits_varied_iboot_bytes_and_refuses_outside_edits",
    ),
    "drop-raw-pin-priority": (
        "    for (i, (q, machine, boot_filled)) in qualified.clone().into_iter().enumerate() {\n"
        "        if !boot_filled.is_empty() {\n"
        "            continue;\n"
        "        }\n"
        "        if matching::exact(\n"
        "            (q.text_size, q.data_size),\n"
        "            (m.text_size, m.data_size),\n"
        "            q.marker,\n"
        "            m.marker as usize,\n"
        "            &q.sha256,\n"
        "            &m.sha256,\n"
        "            machine,\n"
        "        ) {\n"
        "            return Verdict::Pinned(i);\n"
        "        }\n"
        "    }",
        "    let _ = qualified.clone();",
        "lookup::tests::verdict_normalized_prioritizes_raw_pins_and_normalizes_fallback",
    ),
}


def run_variant(out: Path, name: str, lookup_src: str, g15s_const: str, g15c_const: str):
    lookup_path = out / f"{name}_lookup.rs"
    lookup_path.write_text(lookup_src)
    code = (
        TEST_HARNESS
        .replace("@MATCHING@", str(G15 / "identity/matching.rs"))
        .replace("@LOOKUP@", str(lookup_path))
        .replace("@G15S_CONST@", g15s_const)
        .replace("@G15C_CONST@", g15c_const)
    )
    src = out / f"{name}.rs"
    binary = out / name
    src.write_text(code)
    comp = subprocess.run(
        [os.environ.get("HOSTRUSTC", "rustc"), "--edition=2021", "--test", str(src), "-o", str(binary)],
        capture_output=True,
        text=True,
    )
    if comp.returncode != 0:
        raise RuntimeError(f"{name} failed to compile:\n{comp.stderr}")
    return subprocess.run([str(binary)], capture_output=True, text=True)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--output", type=Path)
    p.add_argument("--mutations", action="store_true")
    a = p.parse_args()

    hw_src = (G15 / "hw.rs").read_text()
    t6031_src = (G15 / "hw/t6031.rs").read_text()
    lookup_src = (G15 / "identity/lookup.rs").read_text()
    g15s_const = extract_const(hw_src, "BOOT_FILLED_14_G15S_B000")
    g15c_const = extract_const(t6031_src, "BOOT_FILLED_14_G15C_B000")

    check_table("BOOT_FILLED_14_G15S_B000", extract_ranges(g15s_const), 0x5c000, 0x58e88, 0x1e8)
    check_table("BOOT_FILLED_14_G15C_B000", extract_ranges(g15c_const), 0x64000, 0x5cf28, 0x1e8)

    out = (a.output or Path(tempfile.mkdtemp(prefix="g15-boot-filled-"))).resolve()
    out.mkdir(parents=True, exist_ok=True)
    actual = run_variant(out, "actual", lookup_src, g15s_const, g15c_const)
    if actual.returncode != 0:
        raise SystemExit(actual.stdout + actual.stderr)
    receipt = {
        "scope": __doc__.strip(),
        "sources": {
            name: hashlib.sha256((G15 / name).read_bytes()).hexdigest()
            for name in ("hw.rs", "hw/t6031.rs", "identity.rs", "identity/lookup.rs", "identity/matching.rs")
        },
        "variants": {
            "actual": {"exit": actual.returncode, "stdout": actual.stdout.strip()},
        },
    }
    if a.mutations:
        for name, (before, after, expected_test) in MUTANTS.items():
            if lookup_src.count(before) != 1:
                raise RuntimeError(f"mutation site changed: {name}")
            mutated = lookup_src.replace(before, after, 1)
            r = run_variant(out, name, mutated, g15s_const, g15c_const)
            if r.returncode == 0:
                raise RuntimeError(f"mutant survived: {name}")
            needle = f"test {expected_test} ... FAILED"
            if needle not in r.stdout:
                raise RuntimeError(
                    f"mutant {name} did not trigger expected assertion ({needle}):\n{r.stdout}\n{r.stderr}"
                )
            receipt["variants"][name] = {
                "exit": r.returncode,
                "caught_by": expected_test,
                "intended_failure": True,
            }
    (out / "result.json").write_text(json.dumps(receipt, indent=2) + "\n")
    print(json.dumps(receipt, indent=2))


if __name__ == "__main__":
    main()
