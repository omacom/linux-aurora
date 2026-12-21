# SPDX-License-Identifier: GPL-2.0-only
"""Exercise ABI 3 verification with synthetic LOAD replies and EXEC buffers."""

import contextlib
import ctypes
import importlib.util
import io
import pathlib
import struct
import tempfile
import unittest
from unittest import mock


spec = importlib.util.spec_from_file_location(
    "ane_run", pathlib.Path(__file__).with_name("ane-run.py"))
runner = importlib.util.module_from_spec(spec)
spec.loader.exec_module(runner)

DATA = struct.pack("<2e", 1, 2)


class StrictTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = pathlib.Path(tmp.name)
        self.hwx = self.root / "program"
        self.hwx.write_bytes(struct.pack("<3I", runner.HWX_MAGIC, 0, 6))
        for _, name in runner.SECTIONS:
            (self.root / name).write_bytes(b"section")
        self.source = self.root / "input"
        self.source.write_bytes(DATA)
        self.reference = self.root / "expected"
        self.reference.write_bytes(DATA)
        self.case = f"{self.source}:{self.reference}"
        self.directions = (1, 2)
        self.results = [DATA] * 3
        self.calls = 0

    def ioctl(self, fd, op, arg):
        self.assertEqual(fd, 42)
        if op == runner.IOCTL_GET_CAPS:
            runner.GET_CAPS.pack_into(arg, 0, 0, 0, 3, 15, 0, 0, 0, 0)
        elif op == runner.IOCTL_H16_LOAD:
            fields = list(runner.LOAD.unpack(arg))
            fields[5] = len(self.directions)
            fields[7:11] = [len(DATA)] * 4
            fields[11:11 + fields[5]] = self.directions
            runner.LOAD.pack_into(arg, 0, *fields)
        else:
            self.assertEqual(op, runner.IOCTL_H16_EXEC)
            addr, count, flags = runner.EXEC.unpack(arg)
            self.assertEqual((count, flags), (2, 0))
            table = ctypes.string_at(addr, count * runner.BUFFER.size)
            src, size = runner.BUFFER.unpack_from(table)
            self.assertEqual(ctypes.string_at(src, size), DATA)
            dst, size = runner.BUFFER.unpack_from(table, runner.BUFFER.size)
            self.assertEqual(ctypes.string_at(dst, size), b"\xff" * size)
            data = self.results[self.calls]
            self.calls += 1
            if isinstance(data, OSError):
                raise data
            if data is not None:
                ctypes.memmove(dst, data, size)
        return 0

    def check(self, expected, *extra):
        argv = ["ane-run.py", "--device", "mock", "--strict", "--hwx", str(self.hwx),
                "--sections", str(self.root), "--runs", "3", "--case", self.case, *extra]
        self.calls = 0
        with (mock.patch.object(runner.sys, "argv", argv),
              mock.patch.object(runner.os, "open", return_value=42),
              mock.patch.object(runner.os, "close") as close,
              mock.patch.object(runner.fcntl, "ioctl", self.ioctl),
              contextlib.redirect_stdout(io.StringIO()) as log):
            self.assertEqual(runner.main(), expected, log.getvalue())
            if "device mock" in log.getvalue():
                close.assert_called_once_with(42)
            if expected:
                self.assertNotIn("PASS", log.getvalue())

    def test_success_with_padding(self):
        self.reference.write_bytes(DATA[:2] + b"\xff\xff")
        self.check(0)
        self.assertEqual(self.calls, 3)

    def test_invalid_options(self):
        self.check(1, "--runs", "0")
        self.check(1, "--max-ulp", "-1")

    def test_input_coverage(self):
        self.case = str(self.source)
        self.check(1)
        self.case = f":{self.reference}"
        self.check(1)
        self.case = f"{self.source}:{self.reference}"
        for value in (b"", DATA[:2], DATA * 2):
            self.source.write_bytes(value)
            self.check(1)

    def test_reference_coverage(self):
        for value in (b"", DATA[:2], DATA[:3], DATA * 2, b"\xff" * 4,
                      struct.pack("<2e", 1, float("inf"))):
            with self.subTest(value=value):
                self.reference.write_bytes(value)
                self.check(1, "--max-ulp", "65535")

    def test_every_run(self):
        for value in (None, struct.pack("<2e", 1, float("nan")),
                      struct.pack("<2e", 1, float("inf"))):
            self.results[1] = value
            self.check(1, "--max-ulp", "65535")
        self.results[1] = bytes(4)
        self.check(1)
        self.assertEqual(self.calls, 2)

    def test_output_count(self):
        for directions in ((1,), (1, 2, 2)):
            self.directions = directions
            self.check(1)
            self.assertEqual(self.calls, 0)

    def test_exec_error(self):
        self.results[1] = OSError(5, "mock")
        self.check(1)
        self.assertEqual(self.calls, 2)


if __name__ == "__main__":
    unittest.main()
