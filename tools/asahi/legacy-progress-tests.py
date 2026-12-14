#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Check the progress intervals emitted by every legacy AGX Globals builder."""

import subprocess
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


def main():
    init = (ROOT / 'drivers/gpu/drm/asahi/initdata.rs').read_text()
    start = init.index('progress_check_interval_3d:')
    end = init.index(',', init.index('progress_check_interval_cl:', start)) + 1
    fields = init[start:end]
    policy = '\n'.join(line for line in init.splitlines()
                       if line.startswith('const TA_PROGRESS_POLLS:'))
    versions = (ROOT / 'rust/macros/versions.rs').read_text()

    with tempfile.TemporaryDirectory() as tmp:
        out = Path(tmp)
        (out / 'versions.rs').write_text('extern crate proc_macro;\nmod agx {\n' + versions + '''
}
#[proc_macro_attribute]
pub fn versions(a: proc_macro::TokenStream, b: proc_macro::TokenStream) -> proc_macro::TokenStream {
    agx::versions(a, b)
}
''')
        (out / 'check.rs').write_text(policy + '''
use versions::versions;
struct Intervals {
    progress_check_interval_3d: u32,
    progress_check_interval_ta: u32,
    progress_check_interval_cl: u32,
}
#[versions(AGX)]
const INTERVALS: Intervals = Intervals {
''' + fields + '''
};
fn main() {
    for v in [INTERVALSG13V12_3, INTERVALSG14V12_4, INTERVALSG13V13_5,
              INTERVALSG14V13_5, INTERVALSG14XV13_5] {
        assert_eq!((v.progress_check_interval_3d, v.progress_check_interval_ta,
                    v.progress_check_interval_cl), (40, 100, 250));
    }
}
''')
        subprocess.run(['rustc', '--edition=2021', '--crate-type=proc-macro', 'versions.rs'],
                       cwd=out, check=True)
        subprocess.run(['rustc', '--edition=2021', '--extern', 'versions=libversions.so',
                        'check.rs'], cwd=out, check=True)
        subprocess.run([out / 'check'], check=True)


if __name__ == '__main__':
    main()
