#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Exercise the attestation ABI boundary without touching a SEP or key store."""

import contextlib
import errno
import importlib.machinery
import importlib.util
import io
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest
from unittest import mock

SCRIPT = Path(__file__).resolve().parents[1] / "aurora-sep-export-attestation"
UAPI = Path(__file__).resolve().parents[3] / "include/uapi/linux/apple-sep.h"
LOADER = importlib.machinery.SourceFileLoader("export_attestation", str(SCRIPT))
SPEC = importlib.util.spec_from_loader(LOADER.name, LOADER)
EXPORT = importlib.util.module_from_spec(SPEC)
LOADER.exec_module(EXPORT)

# Public NIST P-256 generator; no private key or device identity is used.
POINT = bytes.fromhex(
    "04"
    "6b17d1f2e12c4247f8bce6e563a440f277037d812deb33a0f4a13945d898c296"
    "4fe342e2fe1a7f9b8ee7eb4a7c0f9e162bce33576b315ececbb6406837bf51f5"
)
# A version-2 envelope is deliberately accepted as opaque DER, not decoded as
# a supposed plaintext X.509 certificate.
ENVELOPE = bytes.fromhex("300a02010230050403616263")
# Real attestations exceed 127 bytes and use the long-form DER length.
LONG_ENVELOPE = b"\x30\x81\x80" + bytes(range(128))
LONGER_ENVELOPE = b"\x30\x82\x01\x00" + bytes(256)
SIK = b"opaque SIK public data"
UIK = b"opaque committed UIK public data"


def response(der=ENVELOPE, length=None):
    if length is None:
        length = len(der)
    return bytearray(EXPORT.HEADER.pack(1, length, POINT, bytes(7))
                     + der.ljust(EXPORT.DER_MAX, b"\0"))


REAL_OPEN = os.open
REAL_CLOSE = os.close
FAKE_FD = 1000003


def system_reply(request, data, version=1):
    """What the driver writes back: the request's selector, then the data."""
    _, system_key_type, generation, key_len = EXPORT.SYSTEM_HEADER.unpack_from(request)
    assert key_len == 0
    return (EXPORT.SYSTEM_HEADER.pack(version, system_key_type, generation, len(data))
            + data.ljust(EXPORT.DER_MAX, b"\0"))


class FakeDevice:
    """Stands in for /dev/sep-bio: records every ioctl and answers it."""

    def __init__(self, attestation=None, system=None):
        self.attestation = response() if attestation is None else attestation
        self.system = system or {(1, 1): SIK, (2, 2): UIK}
        self.calls = []
        self.closed = []

    def open(self, path, flags, *args, **kwargs):
        if path != "/dev/sep-bio":
            return REAL_OPEN(path, flags, *args, **kwargs)
        self.path, self.flags = path, flags
        return FAKE_FD

    def close(self, fd):
        if fd != FAKE_FD:
            return REAL_CLOSE(fd)
        self.closed.append(fd)
        return None

    def ioctl(self, fd, request, buffer, mutate):
        self.assert_fd = fd
        self.calls.append((request, bytes(buffer[:EXPORT.SYSTEM_HEADER.size]), mutate))
        if request == EXPORT.EXPORT_ATTESTATION:
            if isinstance(self.attestation, OSError):
                raise self.attestation
            buffer[:] = self.attestation
        elif request == EXPORT.SYSTEM_PUBLIC_KEY:
            selector = EXPORT.SYSTEM_HEADER.unpack_from(buffer)[1:3]
            data = self.system[selector]
            if isinstance(data, OSError):
                raise data
            buffer[:] = system_reply(buffer, data)
        else:
            raise OSError(errno.ENOTTY, "unknown ioctl")
        return 0

    @contextlib.contextmanager
    def installed(self):
        with mock.patch.object(EXPORT.os, "open", self.open), \
                mock.patch.object(EXPORT.os, "close", self.close), \
                mock.patch.object(EXPORT.fcntl, "ioctl", self.ioctl):
            yield self


class FakeSysfs:
    """A Touch ID diag attribute, the refkey_v2 parameter and ref-key files."""

    def __init__(self, root, touchid="ready", refkey_v2="0", refkeys=("v1",)):
        self.root = Path(root)
        diag = self.root / "devices" / "sep.sep" / "diag"
        diag.mkdir(parents=True)
        if touchid is not None:
            (diag / "touchid").write_text(touchid + "\n")
        self.param = self.root / "refkey_v2"
        self.param.write_text(refkey_v2 + "\n")
        self.paths = {False: str(self.root / "refkey.bin"),
                      True: str(self.root / "refkey-v2.bin")}
        for name in refkeys:
            Path(self.paths[name == "v2"]).write_bytes(b"opaque")
        self.glob = str(self.root / "devices" / "*.sep" / "diag" / "touchid")

    def check(self):
        EXPORT.check_activated(str(self.param), self.paths, self.glob)

    @contextlib.contextmanager
    def installed(self):
        with mock.patch.object(EXPORT, "REFKEY_V2_PARAM", str(self.param)), \
                mock.patch.object(EXPORT, "REFKEY_PATHS", self.paths), \
                mock.patch.object(EXPORT, "TOUCHID_DIAG_GLOB", self.glob):
            yield self


@contextlib.contextmanager
def activated():
    with tempfile.TemporaryDirectory() as root, FakeSysfs(root).installed() as sysfs:
        yield sysfs


def run_main(*argv):
    stdout, stderr = io.StringIO(), io.StringIO()
    with mock.patch.object(sys, "argv", ["aurora-sep-export-attestation", *argv]), \
            contextlib.redirect_stdout(stdout), contextlib.redirect_stderr(stderr):
        code = EXPORT.main()
    return code, stdout.getvalue(), stderr.getvalue()


class ExportBoundaryTest(unittest.TestCase):
    def test_preserves_encrypted_der_and_matching_public_point(self):
        der, point = EXPORT.decode_response(response())
        self.assertEqual(der, ENVELOPE)
        self.assertEqual(point, POINT)
        self.assertEqual(EXPORT.RESPONSE_SIZE, 4176)
        self.assertEqual(EXPORT.EXPORT_ATTESTATION, 0x9050B10C)

    def test_rejects_transport_framing_instead_of_silently_exporting_it(self):
        framed = (0).to_bytes(4, "little") + len(ENVELOPE).to_bytes(4, "little") + ENVELOPE
        with self.assertRaisesRegex(ValueError, "complete DER"):
            EXPORT.decode_response(response(framed))

    def test_system_public_data_rejects_bad_length_size_and_version(self):
        def reply(length, version=1, data=b"x"):
            return bytearray(EXPORT.SYSTEM_HEADER.pack(version, 2, 2, length)
                             + data.ljust(EXPORT.DER_MAX, b"\0"))
        cases = [
            (reply(0, data=b""), "invalid system public-key length"),
            (reply(EXPORT.DER_MAX + 1), "invalid system public-key length"),
            (reply(1)[:-1], "response size"),
            (reply(1) + b"\0", "response size"),
            (reply(1, version=2), "response version"),
        ]
        for data, message in cases:
            with self.subTest(message=message):
                with self.assertRaisesRegex(ValueError, message):
                    EXPORT.decode_system_key_response(data, 2, 2)
        full = bytes(range(256)) * (EXPORT.DER_MAX // 256)
        self.assertEqual(EXPORT.decode_system_key_response(
            reply(EXPORT.DER_MAX, data=full), 2, 2), full)

    def test_system_public_data_is_opaque_but_selector_and_bounds_are_checked(self):
        data = b"opaque public data, no point or DER assumption"
        reply = bytearray(EXPORT.SYSTEM_HEADER.pack(1, 2, 2, len(data))
                          + data.ljust(EXPORT.DER_MAX, b"\0"))
        self.assertEqual(EXPORT.decode_system_key_response(reply, 2, 2), data)
        self.assertEqual(EXPORT.SYSTEM_PUBLIC_KEY, 0xD010B10D)
        with self.assertRaisesRegex(ValueError, "selector"):
            EXPORT.decode_system_key_response(reply, 1, 1)
        reply[-1] = 1
        with self.assertRaisesRegex(ValueError, "unused"):
            EXPORT.decode_system_key_response(reply, 2, 2)

    def test_rejects_length_and_initialisation_failures(self):
        reserved = response()
        reserved[73] = 1
        tail = response()
        tail[-1] = 1
        version = response()
        version[0] = 2
        point = response()
        point[8] = 2
        invalid = [
            (response(length=0), "invalid attestation length"),
            (response(length=4097), "invalid attestation length"),
            (response()[:-1], "response size"),
            (reserved, "reserved"),
            (version, "version"),
            (point, "uncompressed P-256"),
            (tail, "unused response bytes"),
        ]
        for data, message in invalid:
            with self.subTest(message=message):
                with self.assertRaisesRegex(ValueError, message):
                    EXPORT.decode_response(data)

    def test_accepts_long_form_der_lengths(self):
        for envelope in [LONG_ENVELOPE, LONGER_ENVELOPE]:
            with self.subTest(length=len(envelope)):
                der, point = EXPORT.decode_response(response(envelope))
                self.assertEqual(der, envelope)
                self.assertEqual(point, POINT)
        # The largest DER the fixed buffer holds.
        largest = b"\x30\x82\x0f\xfc" + bytes(EXPORT.DER_MAX - 4)
        self.assertEqual(EXPORT.decode_response(response(largest))[0], largest)

    def test_ioctl_numbers_match_the_uapi_header(self):
        compiler = shutil.which("cc") or shutil.which("gcc")
        if compiler is None or not UAPI.exists():
            self.skipTest("needs a C compiler and the kernel source tree")
        source = f"""
#include <stdio.h>
#include "{UAPI}"
int main(void)
{{
	printf("%lu %lu %zu %zu\\n",
	       (unsigned long)SEP_BIO_EXPORT_ATTESTATION,
	       (unsigned long)SEP_BIO_SYSTEM_PUBLIC_KEY,
	       sizeof(struct sep_bio_export_attestation),
	       sizeof(struct sep_bio_system_public_key));
	return 0;
}}
"""
        with tempfile.TemporaryDirectory() as root:
            program = Path(root) / "ioctls"
            built = subprocess.run(
                [compiler, "-x", "c", "-", "-o", str(program)],
                input=source, text=True, capture_output=True)
            if built.returncode != 0:
                self.skipTest(f"uapi header does not build here: {built.stderr.strip()}")
            output = subprocess.run([str(program)], text=True, capture_output=True,
                                    check=True).stdout.split()
        export, system, export_size, system_size = map(int, output)
        self.assertEqual(export, EXPORT.EXPORT_ATTESTATION)
        self.assertEqual(system, EXPORT.SYSTEM_PUBLIC_KEY)
        self.assertEqual(export_size, EXPORT.RESPONSE_SIZE)
        self.assertEqual(system_size, EXPORT.SYSTEM_RESPONSE_SIZE)

    def test_rejects_truncation_padding_and_noncanonical_der(self):
        for data in [ENVELOPE[:-1], ENVELOPE + b"\0", b"\x30\x80\0\0",
                     b"\x30\x81\x01\0", b"\x30\x82\0\x80" + bytes(128)]:
            with self.subTest(data_length=len(data)):
                with self.assertRaisesRegex(ValueError, "complete DER"):
                    EXPORT.decode_response(response(data))

    def test_saves_privately_and_never_overwrites_an_existing_bundle(self):
        with tempfile.TemporaryDirectory() as root:
            directory = Path(root) / "bundle"
            EXPORT.save_bundle(directory, ENVELOPE, POINT)
            self.assertEqual((directory / "attestation.der").read_bytes(), ENVELOPE)
            self.assertEqual((directory / "public-key.x963").read_bytes(), POINT)
            self.assertEqual(os.stat(directory).st_mode & 0o777, 0o700)
            for path in directory.iterdir():
                self.assertEqual(os.stat(path).st_mode & 0o777, 0o600)
            with self.assertRaises(FileExistsError):
                EXPORT.save_bundle(directory, b"replacement", POINT)
            self.assertEqual((directory / "attestation.der").read_bytes(), ENVELOPE)
            metadata = json.loads((directory / "metadata.json").read_text())
            self.assertEqual(metadata["attestation_bytes"], len(ENVELOPE))
            self.assertEqual(metadata["public_key_bytes"], 65)
            self.assertIs(metadata["private_key_exported"], False)
            self.assertNotIn("system_public_keys", metadata)

    def test_saves_system_keys_under_their_own_names(self):
        with tempfile.TemporaryDirectory() as root:
            directory = Path(root) / "bundle"
            EXPORT.save_bundle(directory, ENVELOPE, POINT, {"SIKPub": SIK, "UIKPub": UIK})
            self.assertEqual((directory / "SIKPub.bin").read_bytes(), SIK)
            self.assertEqual((directory / "UIKPub.bin").read_bytes(), UIK)
            metadata = json.loads((directory / "metadata.json").read_text())
            self.assertEqual(metadata["system_public_keys"]["SIKPub"]["bytes"], len(SIK))
            self.assertEqual(metadata["system_public_keys"]["UIKPub"]["bytes"], len(UIK))

    def test_a_failed_save_leaves_nothing_and_keeps_its_error(self):
        with tempfile.TemporaryDirectory() as root:
            directory = Path(root) / "bundle"
            with self.assertRaisesRegex(ValueError, "both SIKPub and UIKPub"):
                EXPORT.save_bundle(directory, ENVELOPE, POINT, {"SIKPub": SIK})
            self.assertFalse(directory.exists())

            # A write fails after one file landed, and so does its cleanup:
            # the write error is the one reported.
            real_fdopen = os.fdopen
            opened = []

            def fdopen(fd, *args, **kwargs):
                opened.append(fd)
                if len(opened) == 2:
                    os.close(fd)
                    raise OSError(errno.ENOSPC, "disk full")
                return real_fdopen(fd, *args, **kwargs)

            with mock.patch.object(EXPORT.os, "fdopen", fdopen), \
                    mock.patch.object(Path, "unlink", side_effect=OSError(errno.EIO, "unlink")):
                with self.assertRaisesRegex(OSError, "disk full"):
                    EXPORT.save_bundle(directory, ENVELOPE, POINT)

    def test_a_write_failure_after_one_file_really_removes_the_bundle(self):
        with tempfile.TemporaryDirectory() as root:
            directory = Path(root) / "bundle"
            real_fdopen = os.fdopen
            opened = []

            def fdopen(fd, *args, **kwargs):
                opened.append(fd)
                if len(opened) == 2:
                    os.close(fd)
                    raise OSError(errno.ENOSPC, "disk full")
                return real_fdopen(fd, *args, **kwargs)

            with mock.patch.object(EXPORT.os, "fdopen", fdopen):
                with self.assertRaisesRegex(OSError, "disk full"):
                    EXPORT.save_bundle(directory, ENVELOPE, POINT)
            self.assertEqual(len(opened), 2)
            self.assertFalse(directory.exists())
            self.assertEqual(os.listdir(root), [])

    def test_save_syncs_the_bundle_and_its_parent_directory(self):
        with tempfile.TemporaryDirectory() as root:
            directory = Path(root) / "bundle"
            synced = []
            real_fsync = os.fsync

            def fsync(fd):
                synced.append(os.path.realpath(f"/proc/self/fd/{fd}"))
                return real_fsync(fd)

            with mock.patch.object(EXPORT.os, "fsync", fsync):
                EXPORT.save_bundle(directory, ENVELOPE, POINT)
            if not all(path.startswith("/") for path in synced):
                self.skipTest("needs /proc/self/fd")
            self.assertIn(os.path.realpath(directory), synced)
            self.assertIn(os.path.realpath(root), synced)


class ExportIoctlTest(unittest.TestCase):
    def test_export_reads_the_attestation_only_by_default(self):
        with FakeDevice().installed() as device:
            der, point, system = EXPORT.export("/dev/sep-bio")
        self.assertEqual((der, point, system), (ENVELOPE, POINT, {}))
        self.assertEqual(device.path, "/dev/sep-bio")
        self.assertEqual(device.flags & os.O_ACCMODE, os.O_RDONLY)
        self.assertEqual([call[0] for call in device.calls], [EXPORT.EXPORT_ATTESTATION])
        self.assertTrue(all(call[2] for call in device.calls))
        self.assertEqual(device.closed, [FAKE_FD])

    def test_export_requests_sik_and_uik_with_their_selectors(self):
        with FakeDevice().installed() as device:
            der, point, system = EXPORT.export("/dev/sep-bio", True)
        self.assertEqual(system, {"SIKPub": SIK, "UIKPub": UIK})
        requests = [(call[0], EXPORT.SYSTEM_HEADER.unpack(call[1]))
                    for call in device.calls[1:]]
        self.assertEqual(requests, [
            (EXPORT.SYSTEM_PUBLIC_KEY, (1, 1, 1, 0)),
            (EXPORT.SYSTEM_PUBLIC_KEY, (1, 2, 2, 0)),
        ])

    def test_export_closes_the_device_on_failure(self):
        device = FakeDevice(attestation=response(length=0))
        with device.installed(), self.assertRaises(ValueError):
            EXPORT.export("/dev/sep-bio")
        self.assertEqual(device.closed, [FAKE_FD])

    def test_enotty_names_the_ioctl_that_is_missing(self):
        device = FakeDevice(attestation=OSError(errno.ENOTTY, "ENOTTY"))
        with device.installed(), self.assertRaises(EXPORT.MissingIoctl) as caught:
            EXPORT.export("/dev/sep-bio", True)
        self.assertEqual(caught.exception.ioctl_name, "SEP_BIO_EXPORT_ATTESTATION")
        device = FakeDevice(system={(1, 1): OSError(errno.ENOTTY, "ENOTTY")})
        with device.installed(), self.assertRaises(EXPORT.MissingIoctl) as caught:
            EXPORT.export("/dev/sep-bio", True)
        self.assertEqual(caught.exception.ioctl_name, "SEP_BIO_SYSTEM_PUBLIC_KEY")


class ActivationTest(unittest.TestCase):
    def check(self, **kwargs):
        with tempfile.TemporaryDirectory() as root:
            FakeSysfs(root, **kwargs).check()

    def test_accepts_an_activated_touch_id_with_its_ref_key(self):
        self.check(touchid="ready")
        self.check(touchid="not-ready")
        self.check(refkey_v2="1", refkeys=("v2",))
        self.check(refkey_v2="Y", refkeys=("v2",))

    def test_refuses_to_be_the_first_opener(self):
        cases = [
            (dict(touchid="unknown"), "not been activated"),
            (dict(touchid="failed"), "activation failed"),
            (dict(touchid=None), "no diag/touchid"),
            (dict(refkeys=()), "no machine ref-key"),
            (dict(refkey_v2="1", refkeys=("v1",)), "refkey-v2.bin"),
            (dict(refkey_v2="0", refkeys=("v2",)), "refkey.bin"),
        ]
        for kwargs, message in cases:
            with self.subTest(**{k: str(v) for k, v in kwargs.items()}):
                with self.assertRaisesRegex(EXPORT.NotActivated, message):
                    self.check(**kwargs)

    def test_main_never_opens_the_device_before_activation(self):
        with tempfile.TemporaryDirectory() as root, \
                FakeSysfs(root, touchid="unknown").installed(), \
                FakeDevice().installed() as device:
            directory = Path(root) / "bundle"
            code, _, err = run_main("--output-dir", str(directory))
        self.assertEqual(code, 1)
        self.assertIn("aurora-sep-ready.service", err)
        self.assertFalse(hasattr(device, "path"))
        self.assertEqual(device.calls, [])
        with tempfile.TemporaryDirectory() as root, \
                FakeSysfs(root, refkeys=()).installed(), \
                FakeDevice().installed() as device:
            code, _, err = run_main("--output-dir", str(Path(root) / "bundle"))
        self.assertEqual(code, 1)
        self.assertIn("no machine ref-key", err)
        self.assertFalse(hasattr(device, "path"))


class MainTest(unittest.TestCase):
    def setUp(self):
        context = activated()
        context.__enter__()
        self.addCleanup(context.__exit__, None, None, None)

    def test_main_refuses_a_dangling_symlink_output(self):
        with tempfile.TemporaryDirectory() as root, FakeDevice().installed() as device:
            link = Path(root) / "bundle"
            target = Path(root) / "elsewhere"
            link.symlink_to(target)
            code, _, err = run_main("--output-dir", str(link))
            self.assertEqual(code, 1)
            self.assertIn("already exists", err)
            self.assertFalse(target.exists())
            self.assertTrue(link.is_symlink())
            self.assertFalse(hasattr(device, "path"))

    def test_main_saves_a_bundle_and_reports_it(self):
        with tempfile.TemporaryDirectory() as root, FakeDevice().installed():
            directory = Path(root) / "bundle"
            code, out, err = run_main("--output-dir", str(directory),
                                      "--include-system-public-keys")
            self.assertEqual(code, 0, err)
            self.assertIn(f"Exported {len(ENVELOPE)} attestation bytes", out)
            self.assertEqual((directory / "UIKPub.bin").read_bytes(), UIK)

    def test_main_refuses_an_existing_or_parentless_output_before_export(self):
        with tempfile.TemporaryDirectory() as root, FakeDevice().installed() as device:
            code, _, err = run_main("--output-dir", root)
            self.assertEqual(code, 1)
            self.assertIn("already exists", err)
            code, _, err = run_main("--output-dir", str(Path(root) / "missing" / "bundle"))
            self.assertEqual(code, 1)
            self.assertIn("parent directory does not exist", err)
            self.assertEqual(device.calls, [])

    def test_main_reports_device_errors(self):
        cases = [
            (OSError(errno.ENOTTY, "ENOTTY"), "does not implement SEP_BIO_EXPORT_ATTESTATION"),
            (OSError(errno.ENOKEY, "Required key not available"), "Required key not available"),
            (response(length=0), "invalid attestation length"),
        ]
        for answer, message in cases:
            with self.subTest(message=message), tempfile.TemporaryDirectory() as root, \
                    FakeDevice(attestation=answer).installed():
                directory = Path(root) / "bundle"
                code, _, err = run_main("--output-dir", str(directory))
                self.assertEqual(code, 1)
                self.assertIn(message, err)
                self.assertFalse(directory.exists())


if __name__ == "__main__":
    unittest.main()
