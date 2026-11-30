#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Exercise production full firmware lookup against the actual T6031 rows.

Only public table identities are read, never firmware images. --table allows
integration checks against a table containing another proposed firmware row.
"""
import argparse
from pathlib import Path
import re
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]
hw = root / "drivers/gpu/drm/asahi/g15"
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--table", type=Path, default=hw / "hw/t6031.rs")
args = parser.parse_args()
rows = []
for match in re.finditer(
        r"FirmwareBuild\s*\{(.*?)text_sha256:\s*\[(.*?)\],\s*\}",
        args.table.read_text(), re.S):
    body, raw = match.groups()
    digest = re.findall(r"0x[0-9a-f]+", raw)
    assert len(digest) == 32
    fields = {
        key: re.search(r"\b" + key + r":\s*(0x[0-9a-f]+)", body).group(1)
        for key in ("text_size", "data_size", "marker")
    }
    machine = re.search(r'machine:\s*Some\(kernel::c_str!\("([^"]+)"\)\)', body)
    rows.append((fields, digest, machine.group(1) if machine else None))
# Both T6031 MacBook Pros take every row (4 measured raw + 1 normalized b000); the digests stay distinct.
assert len(rows) == 5
assert all(machine is None for _, _, machine in rows)
assert len({tuple(digest) for _, digest, _ in rows}) == len(rows)
measurements = []
machines = []
for fields, digest, machine in rows:
    measurements.append(
        "Measured {text_size:" + fields["text_size"] + ",data_size:"
        + fields["data_size"] + ",marker:" + fields["marker"]
        + ",sha256:[" + ",".join(digest) + "]}"
    )
    machines.append("None" if machine is None else 'Some("' + machine + '")')
code = r'''#[path="MATCHING"] mod matching;
#[path="LOOKUP"] mod lookup;
use lookup::{Measured, Verdict};
const MACHINES: [Option<&str>; ROW_COUNT] = [BOARD_BINDINGS];
fn rows(board: &str) -> Vec<(Measured, bool)> {
    let measurements = [MEASUREMENTS];
    measurements.into_iter().zip(MACHINES).map(|(m, b)| {
        (m, b.map_or(true, |b| b == board))
    }).collect()
}
// A digest may be bound to more than one board (one row per board); the expected
// verdict on `board` is the first row with that digest bound to it or to no board.
fn expected(sha256: &[u8; 32], board: &str) -> Verdict {
    let all = rows(board);
    match all.iter().zip(MACHINES).position(|((m, _), b)| {
        &m.sha256 == sha256 && b.map_or(true, |b| b == board)
    }) {
        Some(i) => Verdict::Pinned(i),
        None => Verdict::Refused,
    }
}
#[test]
fn every_row_on_both_t6031_boards() {
  for index in 0..MACHINES.len() {
    let exact = rows("apple,j516c")[index].0;
    for board in ["apple,j514c", "apple,j516c"] {
      assert_eq!(lookup::verdict(&exact, rows(board), 0), Verdict::Pinned(index));
      assert_eq!(lookup::verdict(&exact, rows(board), 0), expected(&exact.sha256, board));
      let mut bad = exact; bad.sha256[31] ^= 1;
      assert_eq!(lookup::verdict(&bad, rows(board), 0), Verdict::Refused);
      let mut bad = exact; bad.text_size += 0x4000;
      assert_eq!(lookup::verdict(&bad, rows(board), 0), Verdict::Refused);
      let mut bad = exact; bad.data_size += 0x4000;
      assert_eq!(lookup::verdict(&bad, rows(board), 0), Verdict::Refused);
      let mut bad = exact; bad.marker += 8;
      assert_eq!(lookup::verdict(&bad, rows(board), 0), Verdict::Refused);
    }
  }
}
'''
for token, replacement in {
        "MATCHING": str(hw / "identity/matching.rs"),
        "LOOKUP": str(hw / "identity/lookup.rs"),
        "ROW_COUNT": str(len(rows)),
        "MEASUREMENTS": ",".join(measurements),
        "BOARD_BINDINGS": ",".join(machines),
}.items():
    code = code.replace(token, replacement)
with tempfile.TemporaryDirectory(prefix="g15-fw-") as directory:
    path = Path(directory)
    (path / "test.rs").write_text(code)
    subprocess.run([
        "rustc", "--edition=2021", "--test", str(path / "test.rs"),
        "-o", str(path / "test"),
    ], check=True)
    subprocess.run([str(path / "test")], check=True)
