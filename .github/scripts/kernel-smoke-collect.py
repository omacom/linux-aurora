# SPDX-License-Identifier: GPL-2.0-only
"""Fetch only the raw logs identified by the successful artifact uploads."""
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile
import zipfile


def collect(directory, count, build, receipts):
    expected = {f'part_{i}' for i in range(count)}
    if receipts.keys() != expected:
        raise ValueError(f'incorrect shard receipts: missing {sorted(expected - receipts.keys())}, '
                         f'extra {sorted(receipts.keys() - expected)}')
    seen = set()
    for i in range(count):
        fields = receipts[f'part_{i}'].split(':')
        if len(fields) != 3:
            raise ValueError(f'shard {i}: malformed receipt')
        source, artifact, digest = fields
        if (source != build or not re.fullmatch(r'[1-9][0-9]*', artifact)
                or not re.fullmatch(r'[0-9a-f]{64}', digest) or artifact in seen):
            raise ValueError(f'shard {i}: invalid kernel, artifact ID or digest')
        seen.add(artifact)
        # The ID and digest came from the matrix job outputs, independently
        # of the downloaded ZIP. Keep those identities across failed-job retries.
        with tempfile.TemporaryFile() as download:
            subprocess.run(['gh', 'api', f'repos/{os.environ["GITHUB_REPOSITORY"]}/actions/artifacts/{artifact}/zip'],
                           stdout=download, check=True)
            download.seek(0)
            if hashlib.file_digest(download, 'sha256').hexdigest() != digest:
                raise ValueError(f'shard {i}: artifact {artifact} digest mismatch')
            download.seek(0)
            with zipfile.ZipFile(download) as archive:
                names = sorted([f'console.{i}.log', f'results.{i}.log'])
                if sorted(archive.namelist()) != names:
                    raise ValueError(f'shard {i}: unexpected or duplicate log files')
                for name in names:
                    with archive.open(name) as src, (directory / name).open('xb') as dst:
                        shutil.copyfileobj(src, dst)


if __name__ == '__main__':
    collect(Path(sys.argv[1]), int(os.environ['SMOKE_SHARDS']), os.environ['KERNEL_ARTIFACT'],
            json.loads(os.environ['SHARD_RECEIPTS']))
