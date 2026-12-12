# SPDX-License-Identifier: GPL-2.0-only
"""Offline regressions for the release smoke gate."""
import hashlib
import io
import json
import os
from pathlib import Path
import runpy
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch
import zipfile

HERE = Path(__file__).resolve().parent
collect = runpy.run_path(str(HERE / 'kernel-smoke-collect.py'))['collect']


class SmokeGate(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.out = Path(temp.name)
        self.shards = self.out / 'shards'
        self.shards.mkdir()
        self.order = self.out / 'modules.order'
        self.order.write_text('kernel/lib/raid6_kunit.ko\nkernel/drivers/example.ko\n')
        subprocess.run(['awk', '-v', 'shards=2', '-v', f'out={self.shards}', '-f',
                        str(HERE / 'kernel-smoke-plan.awk'), str(self.order)], check=True)
        self.archives = {}
        self.receipts = {}
        for i, module in enumerate(('raid6_kunit', 'example')):
            data = io.BytesIO()
            with zipfile.ZipFile(data, 'w') as archive:
                archive.writestr(f'console.{i}.log', 'boot\n')
                archive.writestr(f'results.{i}.log', f'SMOKE-SHARD {i}/2\nSMOKE-BEGIN test 1 modules\n'
                                 f'SMOKE-OK {module}\nSMOKE-DMESG-BEGIN\nSMOKE-DMESG-END\nSMOKE-END\n')
            artifact = str(i + 100)
            self.archives[artifact] = data.getvalue()
            self.receipts[f'part_{i}'] = f'91:{artifact}:{hashlib.sha256(data.getvalue()).hexdigest()}'

    def fetch(self, receipts):
        def download(args, stdout, check):
            stdout.write(self.archives[args[-1].split('/')[-2]])
        with patch.dict(os.environ, GITHUB_REPOSITORY='example/linux'), patch('subprocess.run', download):
            collect(self.shards, 2, '91', receipts)

    def report(self, failed='0'):
        result = subprocess.run([sys.executable, str(HERE / 'kernel-smoke-report.py'),
                                 str(self.out), '2', 'test', failed], capture_output=True, text=True)
        summary = json.loads((self.out / 'smoke-summary.json').read_text())
        self.assertEqual(result.returncode, int(bool(summary['problems'])), result.stderr)
        return summary['problems']

    def test_reject_incomplete_or_unverified_receipts(self):
        first, second = self.receipts.values()
        for receipts in ({'part_0': first}, {**self.receipts, 'part_2': second},
                         {**self.receipts, 'part_0': first.replace('91:', '92:')},
                         {**self.receipts, 'part_0': first[:-64] + '0' * 64},
                         {'part_0': first, 'part_1': first}):
            with self.subTest(receipts=receipts), self.assertRaises(ValueError):
                self.fetch(receipts)
            for path in self.shards.glob('*.log'):
                path.unlink()

    def test_module_coverage_and_guest_status(self):
        self.fetch(self.receipts)
        self.assertEqual(self.report(), [])
        self.assertTrue(self.report(failed='1'))
        results = self.shards / 'results.1.log'
        good = results.read_text()
        for old, new in [('1/2', '0/2'), ('BEGIN test', 'BEGIN other'),
                         ('SMOKE-OK example', ''), ('SMOKE-OK example', 'SMOKE-OK example\nSMOKE-OK example'),
                         ('SMOKE-OK example', 'SMOKE-HANG example'), ('SMOKE-OK example', 'SMOKE-SKIP example'),
                         ('SMOKE-END', ''), ('SMOKE-DMESG-END', 'not ok 1 broken\nSMOKE-DMESG-END')]:
            with self.subTest(change=(old, new)):
                results.write_text(good.replace(old, new))
                self.assertTrue(self.report())
        results.write_text(good)
        with self.order.open('a') as order:
            order.write('kernel/drivers/omitted.ko\n')
        self.assertTrue(self.report())


if __name__ == '__main__':
    unittest.main()
