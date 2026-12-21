"""Offline safety and format tests for the bundled calibration extractor."""

import importlib.util
import contextlib
import io
import os
from pathlib import Path
import stat
import struct
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch


SCRIPT = Path(__file__).resolve().parents[1] / "extract-mesa-calibration.py"
SPEC = importlib.util.spec_from_file_location("extract_mesa_calibration", SCRIPT)
extractor = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(extractor)


def tlv(tag, content):
    length = len(content)
    if length < 128:
        encoded_length = bytes([length])
    else:
        width = (length.bit_length() + 7) // 8
        encoded_length = bytes([0x80 | width]) + length.to_bytes(width, "big")
    identifier = bytes([tag]) if isinstance(tag, int) else tag
    return identifier + encoded_length + content


def ia5(value):
    return tlv(0x16, value)


def synthetic_record(with_manifest=True):
    """Build a structural fixture, not a cryptographically signed IMG4."""
    im4p = tlv(0x30, ia5(b"IM4P") + ia5(b"FSCl") + ia5(b"test")
                + tlv(0x04, b"CALB" + b"x" * 64))
    manifest = ia5(b"IM4M") + ia5(b"FSCl") if with_manifest else b""
    img4 = tlv(0x30, ia5(b"IMG4") + im4p + manifest)
    fdrd = tlv(0x30, ia5(b"fdrd") + tlv(0x04, img4))
    secb = tlv(0x30, ia5(b"secb"))
    return tlv(0x30, ia5(b"comb") + fdrd + secb)


def synthetic_fsc2_image(kind=b"FSC2", with_manifest=True, payload=None,
                         manifest=None, im4p_tail=b"", image_tail=b""):
    """A standalone IMG4 as the MacBook Neo stores it, structurally."""
    if payload is None:
        payload = b"CALB" + b"x" * 64
    im4p = tlv(0x30, ia5(b"IM4P") + ia5(kind) + ia5(b"test")
                + tlv(0x04, payload) + im4p_tail)
    if manifest is None:
        manifest = tlv(0xA0, tlv(0x30, ia5(b"IM4M"))) if with_manifest else b""
    return tlv(0x30, ia5(b"IMG4") + im4p + manifest + image_tail)


def wrap_comb(image):
    fdrd = tlv(0x30, ia5(b"fdrd") + tlv(0x04, image))
    return tlv(0x30, ia5(b"comb") + fdrd + tlv(0x30, ia5(b"secb")))


def private_tag(number):
    parts = [number & 0x7f]
    number >>= 7
    while number:
        parts.append(0x80 | (number & 0x7f))
        number >>= 7
    return b"\xff" + bytes(reversed(parts))


def fragmented_record():
    im4p = tlv(0x30, ia5(b"IM4P") + ia5(b"FSCl") + ia5(b"test")
               + tlv(0x04, b"CALB" + b"x" * 5000))
    return wrap_comb(tlv(0x30, ia5(b"IMG4") + im4p + ia5(b"IM4M") + ia5(b"FSCl")))


def apfs_image(record, unindexed=b"", extents=(7, 9), more_files=(), extent_blocks=1, tree_depth=0):
    """A minimal valid APFS container whose one file holds record, with its first
    block in 7 and its second in 9. unindexed follows, in no file. more_files gives
    the extents of further files, each extent_blocks long."""
    bs = 4096

    def seal(block):
        b = bytearray(block)
        struct.pack_into("<Q", b, 0, extractor._apfs_fletcher64(bytes(b)))
        return bytes(b)

    def btree_node(entries, fixed=False, level=0, root=True):
        b = bytearray(bs)
        flags = (extractor.APFS_BTNODE_ROOT if root else 0) | (0x2 if level == 0 else 0)
        flags |= extractor.APFS_BTNODE_FIXED if fixed else 0
        struct.pack_into("<HHI", b, 32, flags, level, len(entries))
        toc_len = len(entries) * (4 if fixed else 8)
        struct.pack_into("<HH", b, 40, 0, toc_len)
        key_start = 56 + toc_len
        val_end = bs - 40 if root else bs
        kcur = 0
        vcur = 0
        for idx, (k, v) in enumerate(entries):
            b[key_start + kcur:key_start + kcur + len(k)] = k
            vcur += len(v)
            b[val_end - vcur:val_end - vcur + len(v)] = v
            if fixed:
                struct.pack_into("<HH", b, 56 + idx * 4, kcur, vcur)
            else:
                struct.pack_into("<HHHH", b, 56 + idx * 8, kcur, len(k), vcur, len(v))
            kcur += len(k)
        if root and level:
            struct.pack_into("<I", b, bs - 40, extractor.APFS_BTREE_PHYSICAL)
        return seal(b)

    # Layout:
    # 0: NXSB, 1: nx_omap, 2: nx_omap_tree, 3: APSB, 4: vol_omap,
    # 5: vol_omap_tree, 6: fs_root, 7: extent0 (first 4096 bytes),
    # 8: decoy, 9: extent1 (remaining bytes), 10: unindexed
    blocks = [bytes(bs) for _ in range(11)]

    nx = bytearray(bs)
    struct.pack_into("<Q", nx, 16, 1)
    nx[32:36] = b"NXSB"
    struct.pack_into("<I", nx, 36, bs)
    struct.pack_into("<Q", nx, 160, 1)
    struct.pack_into("<Q", nx, 184, 100)
    blocks[0] = seal(nx)

    nx_om = bytearray(bs)
    struct.pack_into("<Q", nx_om, 48, 2)
    blocks[1] = seal(nx_om)
    blocks[2] = btree_node([
        (struct.pack("<QQ", 100, 1), struct.pack("<IIQ", 0, bs, 3)),
    ], fixed=True)

    vol = bytearray(bs)
    struct.pack_into("<Q", vol, 16, 1)
    vol[32:36] = b"APSB"
    struct.pack_into("<QQ", vol, 128, 4, 200)
    struct.pack_into("<Q", vol, 264, extractor.APFS_FS_UNENCRYPTED)
    blocks[3] = seal(vol)

    vol_om = bytearray(bs)
    struct.pack_into("<Q", vol_om, 48, 5)
    blocks[4] = seal(vol_om)
    blocks[5] = btree_node([
        (struct.pack("<QQ", 200, 1), struct.pack("<IIQ", 0, bs, 6)),
    ], fixed=True)

    file_type = extractor.APFS_TYPE_FILE_EXTENT << 60
    blocks[6] = btree_node([
        (struct.pack("<QQ", file_type | (42 + i), n * length),
         struct.pack("<QQ", length, block))
        for i, file_extents in enumerate((extents, *more_files))
        for length in [extent_blocks * bs if i else bs]
        for n, block in enumerate(file_extents)
    ], root=tree_depth == 0)
    for level in range(1, tree_depth + 1):
        child = len(blocks)
        blocks.append(blocks[6])
        blocks[6] = btree_node([(struct.pack("<QQ", file_type | 42, 0), struct.pack("<Q", child))],
                               level=level, root=level == tree_depth)

    blocks[7] = record[:bs]
    blocks[8] = b"\x55" * bs
    blocks[9] = record[bs:].ljust(bs, b"\x00")
    blocks[10] = unindexed.ljust(bs, b"\x00")
    return b"".join(blocks)


class CalibrationExtractorTests(unittest.TestCase):
    def test_scans_only_complete_manifest_marked_record(self):
        record = synthetic_record()
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory) / "isc.img"
            source.write_bytes(b"prefix" + record + b"suffix")
            self.assertEqual(extractor.scan_input(source), [(6, record)])

    def test_rejects_record_without_manifest_markers(self):
        self.assertEqual(extractor.find_calibrations(synthetic_record(False)), [])

    def test_scans_a_standalone_fsc2_image(self):
        image = synthetic_fsc2_image()
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory) / "isc.img"
            source.write_bytes(b"prefix" + image + b"suffix")
            self.assertEqual(extractor.scan_input(source), [(6, image)])

    def test_rejects_fsc2_image_without_manifest_or_of_another_type(self):
        self.assertEqual(extractor.find_calibrations(synthetic_fsc2_image(with_manifest=False)), [])
        self.assertEqual(extractor.find_calibrations(synthetic_fsc2_image(kind=b"FSCx")), [])

    def test_the_fscl_image_inside_a_comb_record_is_found_once(self):
        record = synthetic_record()
        self.assertEqual(extractor.find_calibrations(record), [(0, len(record))])

    def test_rejects_untyped_manifest_marker(self):
        image = synthetic_fsc2_image(manifest=tlv(0xA0, b"junkIM4Mjunk"))
        self.assertEqual(extractor.find_calibrations(image), [])

    def test_rejects_manifest_with_wrong_marker_tag_or_prefix(self):
        for contents in (tlv(0x04, b"IM4M"), ia5(b"notIM4M")):
            with self.subTest(contents=contents):
                image = synthetic_fsc2_image(manifest=tlv(0xA0, tlv(0x30, contents)))
                self.assertEqual(extractor.find_calibrations(image), [])

    def test_rejects_manifest_wrapper_with_two_sequences(self):
        manifest = tlv(0xA0, tlv(0x30, ia5(b"IM4M")) * 2)
        self.assertEqual(extractor.find_calibrations(
            synthetic_fsc2_image(manifest=manifest)), [])

    def test_rejects_truncated_manifest_child(self):
        manifest = tlv(0xA0, tlv(0x30, ia5(b"IM4M") + b"\x04\x05x"))
        self.assertEqual(extractor.find_calibrations(
            synthetic_fsc2_image(manifest=manifest)), [])

    def test_accepts_bounded_manifest_fields_without_signature_verification(self):
        contents = (ia5(b"IM4M") + tlv(0x02, b"\x00") + tlv(0x31, b"")
                    + tlv(0x04, b"synthetic") + tlv(0x30, b""))
        image = synthetic_fsc2_image(manifest=tlv(0xA0, tlv(0x30, contents)))
        self.assertEqual(extractor.find_calibrations(image), [(0, len(image))])

    def test_rejects_malformed_nested_manifest_der(self):
        contents = ia5(b"IM4M") + tlv(0x30, b"\x04\x05x")
        image = synthetic_fsc2_image(manifest=tlv(0xA0, tlv(0x30, contents)))
        self.assertEqual(extractor.find_calibrations(image), [])
        self.assert_cli_rejects_without_write(image)

    def test_rejects_malformed_nested_optional_im4p_der(self):
        image = synthetic_fsc2_image(im4p_tail=tlv(0x30, b"\x04\x05x"))
        self.assertEqual(extractor.find_calibrations(image), [])
        self.assert_cli_rejects_without_write(image)

    def assert_cli_rejects_without_write(self, image):
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory) / "synthetic.der"
            output = Path(directory) / "calibration.bin"
            source.write_bytes(image)
            with patch("sys.argv", [str(SCRIPT), str(source), "-o", str(output)]), contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
                self.assertEqual(extractor.main(), 1)
            self.assertFalse(output.exists())

    def test_accepts_bounded_private_high_tag_manifest_properties(self):
        manp = tlv(private_tag(int.from_bytes(b"MANP", "big")),
                   tlv(0x30, ia5(b"MANP") + tlv(0x31, b"")))
        manb = tlv(private_tag(int.from_bytes(b"MANB", "big")),
                   tlv(0x30, ia5(b"MANB") + tlv(0x31, manp)))
        contents = ia5(b"IM4M") + tlv(0x02, b"\x00") + tlv(0x31, manb)
        image = synthetic_fsc2_image(manifest=tlv(0xA0, tlv(0x30, contents)))
        self.assertEqual(extractor.find_calibrations(image), [(0, len(image))])

    def test_rejects_malformed_high_tag_identifiers(self):
        for field in (b"\xff\x80\x01\x00", b"\xff\x01\x00", b"\xff\x81",
                      b"\xff" + b"\x81" * 6):
            with self.subTest(field=field):
                contents = ia5(b"IM4M") + tlv(0x31, field)
                image = synthetic_fsc2_image(manifest=tlv(0xA0, tlv(0x30, contents)))
                self.assertEqual(extractor.find_calibrations(image), [])

    def test_rejects_constructed_depth_beyond_limit(self):
        field = tlv(0x02, b"\x00")
        for _ in range(40):
            field = tlv(0x30, field)
        image = synthetic_fsc2_image(im4p_tail=field)
        self.assertEqual(extractor.find_calibrations(image), [])
        self.assert_cli_rejects_without_write(image)

    def test_constructed_node_budget_is_bounded(self):
        contents = ia5(b"IM4M") + tlv(0x31, tlv(0x02, b"\x00") * 8)
        image = synthetic_fsc2_image(manifest=tlv(0xA0, tlv(0x30, contents)))
        with patch.object(extractor, "DER_MAX_NODES", 4):
            self.assertEqual(extractor.find_calibrations(image), [])
        self.assertEqual(extractor.find_calibrations(image), [(0, len(image))])

    def test_primitive_payload_and_signature_bytes_remain_opaque(self):
        malformed = b"\x30\x03\x04\x05x"
        contents = ia5(b"IM4M") + tlv(0x04, malformed)
        image = synthetic_fsc2_image(payload=b"CALB" + malformed,
                                     manifest=tlv(0xA0, tlv(0x30, contents)))
        self.assertEqual(extractor.find_calibrations(image), [(0, len(image))])

    def test_rejects_truncated_im4p_tail(self):
        image = synthetic_fsc2_image(im4p_tail=b"\x04\x05x")
        self.assertEqual(extractor.find_calibrations(image), [])

    def test_accepts_bounded_optional_im4p_fields(self):
        image = synthetic_fsc2_image(im4p_tail=tlv(0x30, tlv(0x02, b"\x01")))
        self.assertEqual(extractor.find_calibrations(image), [(0, len(image))])

    def test_rejects_data_after_fsc2_manifest(self):
        for tail in (ia5(b"extra"), b"\x04\x05x"):
            with self.subTest(tail=tail):
                self.assertEqual(extractor.find_calibrations(
                    synthetic_fsc2_image(image_tail=tail)), [])

    def test_requires_calb_within_fsc2_header(self):
        for payload in (b"x" * 300, b"x" * 253 + b"CALB"):
            self.assertEqual(extractor.find_calibrations(
                synthetic_fsc2_image(payload=payload)), [])
        image = synthetic_fsc2_image(payload=b"x" * 252 + b"CALB")
        self.assertEqual(extractor.find_calibrations(image), [(0, len(image))])

    def test_rejects_negative_and_malformed_der_bounds(self):
        with self.assertRaises(extractor.DERError):
            extractor.TLV(b"\x30\x00", -1)
        malformed = (b"", b"\x30", b"\x30\x80", b"\x30\x81", b"\x30\x81\x01x",
                     b"\x30\x82\x00\x80", b"\x30\x85" + b"x" * 5,
                     b"\x30\x84\xff\xff\xff\xff" + ia5(b"IMG4"))
        for data in malformed:
            with self.subTest(data=data):
                self.assertEqual(extractor.find_calibrations(data), [])

    def test_rejects_every_truncated_fsc2_prefix(self):
        image = synthetic_fsc2_image()
        for end in range(len(image)):
            with self.subTest(end=end):
                self.assertEqual(extractor.find_calibrations(image[:end]), [])

    def test_does_not_carve_fsc2_from_an_unsupported_comb(self):
        record = wrap_comb(synthetic_fsc2_image())
        self.assertEqual(extractor.find_calibrations(record), [])

    def test_does_not_carve_fsc2_from_a_truncated_comb(self):
        image = synthetic_fsc2_image()
        record = wrap_comb(image)
        self.assertEqual(extractor.find_calibrations(record[:-1]), [])

    def test_nested_fsc2_in_legacy_comb_is_not_a_second_candidate(self):
        nested = synthetic_fsc2_image()
        im4p = tlv(0x30, ia5(b"IM4P") + ia5(b"FSCl") + ia5(b"test")
                    + tlv(0x04, b"CALB" + nested + b"x" * 320))
        record = wrap_comb(tlv(0x30, ia5(b"IMG4") + im4p + ia5(b"IM4M") + ia5(b"FSCl")))
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory) / "synthetic.der"
            source.write_bytes(b"x" * 110 + record)
            with patch.object(extractor, "SCAN_CHUNK_SIZE", 64), patch.object(extractor, "SCAN_OVERLAP", 1024):
                self.assertEqual(extractor.scan_input(source), [(110, record)])

    def test_preserves_nested_legacy_comb_candidates(self):
        nested = synthetic_record()
        im4p = tlv(0x30, ia5(b"IM4P") + ia5(b"FSCl") + ia5(b"test")
                    + tlv(0x04, b"CALB" + nested + b"x" * 320))
        record = wrap_comb(tlv(0x30, ia5(b"IMG4") + im4p + ia5(b"IM4M") + ia5(b"FSCl")))
        offset = record.index(nested)
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory) / "synthetic.der"
            source.write_bytes(record)
            with patch.object(extractor, "SCAN_CHUNK_SIZE", 64), patch.object(extractor, "SCAN_OVERLAP", 1024):
                self.assertEqual(extractor.scan_input(source), [(0, record), (offset, nested)])

    def test_standalone_fsc2_across_chunk_and_der_header_boundaries(self):
        image = synthetic_fsc2_image()
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory) / "synthetic.der"
            with patch.object(extractor, "SCAN_CHUNK_SIZE", 64), patch.object(extractor, "SCAN_OVERLAP", 256):
                for offset in range(54, 70):
                    with self.subTest(offset=offset):
                        source.write_bytes(b"x" * offset + image + b"x" * 300)
                        self.assertEqual(extractor.scan_input(source), [(offset, image)])

    def test_rejected_parent_img4_cannot_expose_a_nested_fsc2(self):
        inner = synthetic_fsc2_image(payload=b"CALBinner")
        malformed = tlv(0xA0, tlv(0x30, ia5(b"IM4M") + tlv(0x30, b"\x04\x05x")))
        outer = synthetic_fsc2_image(payload=b"CALB" + inner, manifest=malformed)
        self.assertEqual(extractor.find_calibrations(outer), [])
        self.assert_cli_rejects_without_write(outer)

    def test_incomplete_parent_img4_across_chunks_cannot_expose_nested_fsc2(self):
        inner = synthetic_fsc2_image(payload=b"CALBinner")
        outer = synthetic_fsc2_image(payload=b"CALB" + inner + b"x" * 320)[:-1]
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory) / "synthetic.der"
            source.write_bytes(outer)
            with patch.object(extractor, "SCAN_CHUNK_SIZE", 64), patch.object(extractor, "SCAN_OVERLAP", 1024):
                self.assertEqual(extractor.scan_input(source), [])
        self.assert_cli_rejects_without_write(outer)

    def test_nested_standalone_image_is_not_carved_twice(self):
        nested = synthetic_fsc2_image()
        outer = synthetic_fsc2_image(payload=b"CALB" + nested + b"x" * 320)
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory) / "synthetic.der"
            source.write_bytes(outer)
            with patch.object(extractor, "SCAN_CHUNK_SIZE", 64), patch.object(extractor, "SCAN_OVERLAP", 1024):
                self.assertEqual(extractor.scan_input(source), [(0, outer)])

    def test_main_deduplicates_identical_copies_and_rejects_different_ones(self):
        image = synthetic_fsc2_image()
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory) / "synthetic.der"
            output = Path(directory) / "calibration.bin"
            for second, expected in ((image, 0), (synthetic_fsc2_image(payload=b"CALBy"), 1)):
                source.write_bytes(image + b"padding" + second)
                with patch("sys.argv", [str(SCRIPT), str(source), "-o", str(output)]), contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
                    self.assertEqual(extractor.main(), expected)
                self.assertEqual(output.read_bytes(), image)
                self.assertEqual(stat.S_IMODE(output.stat().st_mode), 0o600)

    def test_packaged_extractor_is_identical(self):
        packaged = SCRIPT.parent / "aurora-touchid" / "extract-mesa-calibration"
        self.assertEqual(SCRIPT.read_bytes(), packaged.read_bytes())

    def test_rejects_input_output_aliases_and_symlinks(self):
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory) / "isc.img"
            source.write_bytes(synthetic_record())
            with self.assertRaises(RuntimeError):
                extractor.validate_output(source, [source])
            symlink = Path(directory) / "output.bin"
            symlink.symlink_to(source)
            with self.assertRaises(RuntimeError):
                extractor.validate_output(symlink, [source])

    def test_private_output_mode(self):
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / "mesa_calibration.bin"
            extractor.write_private(output, b"sample")
            self.assertEqual(output.read_bytes(), b"sample")
            self.assertEqual(stat.S_IMODE(output.stat().st_mode), 0o600)

    def scan_image(self, image):
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory) / "isc.img"
            source.write_bytes(image)
            with source.open("rb") as opened:
                return extractor.scan_apfs_input(opened.fileno()), extractor.scan_input(source)

    def test_reassembles_fragmented_fscl_record_from_apfs_container(self):
        # The FSCl comb record spans 2 non-contiguous physical blocks, so raw
        # linear scanning cannot find it while APFS extent reading does.
        record = fragmented_record()
        self.assertGreater(len(record), 4096)
        found = [(7 * 4096, record)]
        self.assertEqual(self.scan_image(apfs_image(record)), (found, found))

    def test_contiguous_apfs_record_is_found_once(self):
        record = synthetic_record()
        found = [(7 * 4096, record)]
        self.assertEqual(self.scan_image(apfs_image(record, extents=(7,))), (found, found))

    def test_linear_and_apfs_scans_use_the_same_open_file(self):
        record = fragmented_record()
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory) / "isc.img"
            source.write_bytes(apfs_image(record))
            decoy = Path(directory) / "decoy"
            decoy.touch()
            scan = extractor.find_calibrations

            def replace_during_scan(data):
                if decoy.exists():
                    decoy.replace(source)
                return scan(data)

            with patch.object(extractor, "find_calibrations", replace_during_scan):
                self.assertEqual(extractor.scan_input(source), [(7 * 4096, record)])

    def test_apfs_record_does_not_hide_a_different_linear_one(self):
        # An unindexed FSC2 next to an indexed FSCl stays ambiguous.
        record, other = fragmented_record(), synthetic_fsc2_image()
        image = apfs_image(record, other)
        indexed = [(7 * 4096, record)]
        self.assertEqual(self.scan_image(image), (indexed, indexed + [(10 * 4096, other)]))
        with tempfile.TemporaryDirectory() as directory:
            source, output = Path(directory) / "isc.img", Path(directory) / "out.bin"
            source.write_bytes(image)
            args = extractor.argparse.Namespace(input=source, output=output)
            with patch.object(extractor, "parse_args", return_value=args), \
                    contextlib.redirect_stderr(io.StringIO()) as errors:
                self.assertEqual(extractor.main(), 1)
            self.assertIn("different calibrations", errors.getvalue())
            self.assertFalse(output.exists())

    def test_apfs_files_sharing_their_first_block_stay_separate(self):
        # Like a clone with one block rewritten: the second file swaps in block 8.
        record = fragmented_record()
        image = bytearray(apfs_image(record, more_files=((7, 8),)))
        other = record[4096:].replace(b"x", b"y")
        image[8 * 4096:9 * 4096] = other.ljust(4096, b"\x00")
        found = [(7 * 4096, record), (7 * 4096, record[:4096] + other)]
        self.assertEqual(self.scan_image(bytes(image)), (found, found))

    def test_apfs_files_larger_than_their_container_are_refused(self):
        # Files share their blocks, so only the bytes exceed the 10-block container.
        record = synthetic_record()
        found = [(7 * 4096, record)]
        image = apfs_image(record, extents=(7,), more_files=((7,),) * 4, extent_blocks=2)
        self.assertEqual(self.scan_image(image), (found, found))
        image = apfs_image(record, extents=(7,), more_files=((7,),) * 5, extent_blocks=2)
        with self.assertRaisesRegex(RuntimeError, "exceed their container"):
            self.scan_image(image)

    def test_apfs_scan_limits_do_not_leave_only_the_linear_record(self):
        # An indexed fragmented calibration next to an unindexed FSC2 is ambiguous.
        # Dropping the indexed one at a limit would leave one candidate to accept.
        record, other = fragmented_record(), synthetic_fsc2_image()
        for limit, nodes, clones in (("exceed their container", extractor.APFS_MAX_NODES, 8),
                                     ("more APFS extents", extractor.APFS_MAX_NODES, 16),
                                     ("node budget", 1, 0)):
            image = apfs_image(record, other, more_files=((7,),) * clones, extent_blocks=2)
            with self.subTest(limit), patch.object(extractor, "APFS_MAX_NODES", nodes), \
                    tempfile.TemporaryDirectory() as directory:
                source, output = Path(directory) / "isc.img", Path(directory) / "out.bin"
                source.write_bytes(image)
                args = extractor.argparse.Namespace(input=source, output=output)
                with patch.object(extractor, "parse_args", return_value=args), \
                        contextlib.redirect_stderr(io.StringIO()) as errors, \
                        contextlib.redirect_stdout(io.StringIO()):
                    self.assertEqual(extractor.main(), 1)
                self.assertIn(limit, errors.getvalue())
                self.assertFalse(output.exists())

    def test_apfs_depth_limits_refuse_linear_fallback(self):
        record, other = fragmented_record(), synthetic_fsc2_image()
        image = apfs_image(record, other, tree_depth=2)
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory) / "isc.img"
            source.write_bytes(image)
            self.assertEqual(extractor.scan_input(source), [(7 * 4096, record), (10 * 4096, other)])
            for depth, message in [(0, "omap too deep"), (1, "FS tree too deep")]:
                with self.subTest(depth=depth), patch.object(extractor, "APFS_MAX_TREE_DEPTH", depth):
                    with self.assertRaisesRegex(RuntimeError, message):
                        extractor.scan_input(source)

    def test_apfs_holes_and_excess_extents_are_refused(self):
        record = fragmented_record()
        for extents in ((7, 0), (7, 99)):
            with self.subTest(extents=extents):
                self.assertEqual(self.scan_image(apfs_image(record, extents=extents)), ([], []))
        with self.assertRaisesRegex(RuntimeError, "more APFS extents"):
            self.scan_image(apfs_image(record, extents=(7, 9) * 6))

    def test_discover_isc_inputs_ignores_usb_pcie_loop_decoys_and_partlabel(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            sys_bus = root / "sys/bus/platform"
            (sys_bus / "drivers").mkdir(parents=True)
            sys_block = root / "sys/class/block"
            sys_block.mkdir(parents=True)
            dev_root = root / "dev"
            dev_root.mkdir(parents=True)

            def add_part(name, rel_dev, plat_rel, driver, devtype="partition"):
                dev_dir = root / "sys/devices" / rel_dev
                dev_dir.mkdir(parents=True, exist_ok=True)
                if plat_rel is not None:
                    plat = root / "sys/devices" / plat_rel
                    plat.mkdir(parents=True, exist_ok=True)
                    if not (plat / "subsystem").exists():
                        (plat / "subsystem").symlink_to(sys_bus)
                    if driver is not None:
                        drv = sys_bus / "drivers" / driver
                        drv.mkdir(parents=True, exist_ok=True)
                        if not (plat / "driver").exists():
                            (plat / "driver").symlink_to(drv)
                (dev_dir / "uevent").write_text(
                    f"DEVNAME={name}\nDEVTYPE={devtype}\nMAJOR=259\nMINOR=1\n"
                    f"PARTNAME={extractor.ISC_PARTITION_NAME}\n"
                )
                (sys_block / name).symlink_to(dev_dir)
                node = dev_root / name
                node.write_bytes(b"")
                return node

            usb = add_part(
                "sda1",
                "platform/soc/382280000.usb/xhci-hcd.0.auto/usb1/block/sda/sda1",
                "platform/soc/382280000.usb/xhci-hcd.0.auto",
                "xhci-hcd",
            )
            add_part(
                "nvme1n1p1",
                "platform/soc/690000000.pcie/pci0000:00/nvme/nvme1/nvme1n1/nvme1n1p1",
                "platform/soc/690000000.pcie",
                "pcie-apple",
            )
            add_part("loop0p1", "virtual/block/loop0/loop0p1", None, None)
            by_partlabel = dev_root / "disk/by-partlabel"
            by_partlabel.mkdir(parents=True)
            (by_partlabel / extractor.ISC_PARTITION_NAME).symlink_to(usb)

            self.assertEqual(extractor.discover_isc_inputs(sys_block, dev_root), {})

            ans = add_part(
                "nvme0n1p1",
                "platform/soc/27bcc0000.nvme/nvme/nvme0/nvme0n1/nvme0n1p1",
                "platform/soc/27bcc0000.nvme",
                "nvme-apple",
            )
            inputs = extractor.discover_isc_inputs(sys_block, dev_root)
            self.assertEqual(inputs, {ans: (259, 1)})
            uevent = sys_block / ans.name / "uevent"
            uevent.write_text(uevent.read_text().replace("MAJOR=259\n", ""))
            with self.assertRaisesRegex(RuntimeError, "device number"):
                extractor.discover_isc_inputs(sys_block, dev_root)

    def test_auto_scan_checks_the_opened_device_but_explicit_dumps_still_work(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "isc"
            record = synthetic_record()
            path.write_bytes(record)
            self.assertEqual(extractor.scan_input(path), [(0, record)])
            with self.assertRaisesRegex(RuntimeError, "internal block device"):
                extractor.scan_input(path, (259, 1))
            block = SimpleNamespace(st_mode=stat.S_IFBLK, st_rdev=os.makedev(259, 1))
            with patch.object(extractor.os, "fstat", return_value=block):
                with self.assertRaisesRegex(RuntimeError, "internal block device"):
                    extractor.scan_input(path, (8, 1))
                self.assertEqual(extractor.scan_input(path, (259, 1)), [(0, record)])


if __name__ == "__main__":
    unittest.main()
