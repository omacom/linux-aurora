# SPDX-License-Identifier: GPL-2.0-only
"""Generate tiny software controls. No encoder node or firmware required."""

from pathlib import Path
import subprocess
import tempfile
import unittest

from validate_main10 import validate


class Main10Test(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        tmp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(tmp.cleanup)
        cls.root = Path(tmp.name)
        cls.ten = cls.root / "ten.hevc"
        cls.eight = cls.root / "eight.hevc"
        cls.false_positive = cls.root / "main10.mp4"
        for path, fmt in ((cls.ten, "yuv420p10le"), (cls.eight, "yuv420p")):
            subprocess.run([
                "ffmpeg", "-nostdin", "-v", "error", "-f", "lavfi", "-i",
                f"testsrc2=size=96x64:rate=3,format={fmt}", "-frames:v", "3",
                "-c:v", "libx265", "-preset", "ultrafast", "-x265-params",
                "pools=none:frame-threads=1:log-level=error:keyint=2", path
            ], check=True)
        subprocess.run(["ffmpeg", "-nostdin", "-v", "error", "-i", cls.eight,
                        "-c", "copy", cls.false_positive], check=True)

    def test_ten(self):
        validate(self.ten, "P010", "HEVC", "Main 10", 3)

    def test_eight(self):
        for path in (self.eight, self.false_positive):
            with self.subTest(path=path), self.assertRaises(ValueError):
                validate(path, "P010", "HEVC", "Main 10", 3)

    def test_negotiation(self):
        for raw, coded, profile in (("", "HEVC", "Main 10"), ("NV12", "HEVC", "Main 10"),
                                    ("P010", "H264", "Main 10"), ("P010", "HEVC", "Main")):
            with self.subTest(raw=raw, coded=coded, profile=profile), self.assertRaises(ValueError):
                validate(self.ten, raw, coded, profile, 3)

    def test_count(self):
        for frames in (0, 2, 4):
            with self.assertRaises(ValueError):
                validate(self.ten, "P010", "HEVC", "Main 10", frames)

    def test_damage(self):
        stream = self.ten.read_bytes()
        bad = self.root / "bad.hevc"
        for data in (stream[:24], stream[:len(stream) // 2], stream + self.eight.read_bytes()):
            bad.write_bytes(data)
            with self.assertRaises(ValueError):
                validate(bad, "P010", "HEVC", "Main 10", 6 if len(data) > len(stream) else 3)

    def test_changed_parameter_set(self):
        # Preserve the first headers. Change only the final VPS or SPS profile_idc.
        for nal, offset in ((32, 6), (33, 3)):
            data = bytearray(self.ten.read_bytes())
            start = data.rindex(b"\x00\x00\x01" + bytes([nal << 1, 1])) + 3
            self.assertEqual(data[start + offset] & 31, 2)
            data[start + offset] -= 1
            bad = self.root / "changed.hevc"
            bad.write_bytes(data)
            with self.assertRaisesRegex(ValueError, "general_profile_idc"):
                validate(bad, "P010", "HEVC", "Main 10", 3)


if __name__ == "__main__":
    unittest.main()
