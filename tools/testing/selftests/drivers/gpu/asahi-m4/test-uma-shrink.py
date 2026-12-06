#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Exercise production G16 render UMA idle-shrink and re-grow invariants."""
from common import kernel_root, output_dir, rustc, sha
import json
import subprocess

root = kernel_root()
out = output_dir()
out.mkdir(parents=True, exist_ok=True)
source = root / 'drivers/gpu/drm/asahi/g16/pools/uma_shrink.rs'
binary = out / 'check-uma-shrink'

subprocess.run(
    rustc() + ['--edition=2021', '--test', str(source), '-o', str(binary)],
    check=True,
)
result = subprocess.run(
    [str(binary), '--nocapture'],
    check=True,
    stdout=subprocess.PIPE,
    stderr=subprocess.STDOUT,
    text=True,
)
print(result.stdout, end='')
(out / 'uma-shrink.json').write_text(
    json.dumps(
        {
            'passed': True,
            'cpu_only': True,
            'source_sha256': {'pools/uma_shrink.rs': sha(source)},
        },
        indent=2,
    )
    + '\n'
)
