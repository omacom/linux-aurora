#!/usr/bin/env python3
"""Carve the per-device Mesa calibration from an Apple iBoot System Container.

Most Macs keep it as a comb record wrapping an FSCl IMG4. The MacBook Neo
(J700) keeps it as a standalone IMG4 whose IM4P type is FSC2. Manifest
presence is checked; cryptographic signatures are not verified.
"""

import argparse
import hashlib
import os
from pathlib import Path
import stat
import struct
import sys
import tempfile


ISC_PARTITION_NAME = "iBootSystemContainer"
ANS_DRIVER = "nvme-apple"
SYS_BLOCK = Path("/sys/class/block")
DEV_ROOT = Path("/dev")
SCAN_CHUNK_SIZE = 4 * 1024 * 1024
SCAN_OVERLAP = 4 * 1024 * 1024
DER_MAX_DEPTH = 32
DER_MAX_NODES = 16384
APFS_FLETCHER_MOD = 0xffffffff
APFS_FS_UNENCRYPTED = 0x1
APFS_BTNODE_ROOT = 0x1
APFS_BTNODE_FIXED = 0x4
APFS_BTREE_PHYSICAL = 0x10
APFS_OMAP_VAL_DELETED = 0x1
APFS_OMAP_VAL_ENCRYPTED = 0x4
APFS_OMAP_VAL_NOHEADER = 0x8
APFS_TYPE_FILE_EXTENT = 8
APFS_MAX_TREE_DEPTH = 16
APFS_MAX_NODES = 4096
APFS_MAX_FILE_BYTES = 4 * 1024 * 1024


class DERError(ValueError):
    pass


class TLV:
    def __init__(self, data, start, require_complete=True, allow_high_tag=False):
        if start < 0:
            raise DERError("negative DER offset")
        self.start = start
        try:
            self.tag = data[start]
        except IndexError as error:
            raise DERError("truncated DER header") from error

        length_at = start + 1
        if allow_high_tag and self.tag & 0x1f == 0x1f:
            number = 0
            for width in range(5):
                if length_at >= len(data):
                    raise DERError("truncated DER identifier")
                part = data[length_at]
                length_at += 1
                if width == 0 and part == 0x80:
                    raise DERError("non-minimal DER identifier")
                number = (number << 7) | (part & 0x7f)
                if not part & 0x80:
                    break
            else:
                raise DERError("unreasonably large DER identifier")
            if number < 31:
                raise DERError("non-minimal DER identifier")
        if length_at >= len(data):
            raise DERError("truncated DER header")
        first_length = data[length_at]
        if first_length < 0x80:
            length = first_length
            header_length = length_at - start + 1
        else:
            length_bytes = first_length & 0x7f
            if length_bytes == 0:
                raise DERError("indefinite DER length")
            if length_bytes > 4:
                raise DERError("unreasonably large DER length")
            length_start = length_at + 1
            length_end = length_start + length_bytes
            if length_end > len(data):
                raise DERError("truncated DER length")
            encoded = data[length_start:length_end]
            if encoded[0] == 0:
                raise DERError("non-minimal DER length")
            length = int.from_bytes(encoded, "big")
            if length < 0x80:
                raise DERError("non-minimal DER length")
            header_length = length_at - start + 1 + length_bytes

        self.content_start = start + header_length
        self.end = self.content_start + length
        if require_complete and self.end > len(data):
            raise DERError("DER value extends beyond input")

    def content(self, data):
        return data[self.content_start:self.end]


def child_tlvs(data, container, allow_high_tag=False):
    offset = container.content_start
    while offset < container.end:
        child = TLV(data, offset, allow_high_tag=allow_high_tag)
        if child.end > container.end:
            raise DERError("DER child extends beyond its container")
        yield child
        offset = child.end
    if offset != container.end:
        raise DERError("malformed DER container")


def take_child(data, children, tag, value=None):
    try:
        child = next(children)
    except StopIteration as error:
        raise DERError("missing DER child") from error
    if child.tag != tag:
        raise DERError(f"unexpected DER tag 0x{child.tag:02x}")
    if value is not None and child.content(data) != value:
        raise DERError("unexpected DER value")
    return child

def validate_calibration(data, start):
    """Return the end offset if data[start:] begins with a Mesa calibration."""
    outer = TLV(data, start)
    if outer.tag != 0x30:
        raise DERError("outer object is not a sequence")
    outer_children = child_tlvs(data, outer)
    take_child(data, outer_children, 0x16, b"comb")

    fdrd = take_child(data, outer_children, 0x30)
    fdrd_children = child_tlvs(data, fdrd)
    take_child(data, fdrd_children, 0x16, b"fdrd")
    img4_octets = take_child(data, fdrd_children, 0x04)
    try:
        next(fdrd_children)
    except StopIteration:
        pass
    else:
        raise DERError("unexpected data in fdrd container")

    secb = take_child(data, outer_children, 0x30)
    secb_children = child_tlvs(data, secb)
    take_child(data, secb_children, 0x16, b"secb")
    try:
        next(outer_children)
    except StopIteration:
        pass
    else:
        raise DERError("unexpected data after secb container")

    img4 = TLV(data, img4_octets.content_start)
    if img4.tag != 0x30 or img4.end != img4_octets.end:
        raise DERError("fdrd is not one complete IMG4 sequence")
    img4_children = child_tlvs(data, img4)
    take_child(data, img4_children, 0x16, b"IMG4")

    im4p = take_child(data, img4_children, 0x30)
    im4p_children = child_tlvs(data, im4p)
    take_child(data, im4p_children, 0x16, b"IM4P")
    take_child(data, im4p_children, 0x16, b"FSCl")
    take_child(data, im4p_children, 0x16)
    payload = take_child(data, im4p_children, 0x04).content(data)
    if b"CALB" not in payload[:64]:
        raise DERError("FSCl payload lacks its CALB header")

    # An FSCl calibration has IM4M manifest markers after the IM4P. Requiring
    # both markers avoids accepting an arbitrary, truncated FSCl object.
    remainder = data[im4p.end:img4.end]
    if b"IM4M" not in remainder or b"FSCl" not in remainder:
        raise DERError("IMG4 lacks an FSCl manifest")

    return outer.end


def validate_der_tree(data, value, budget, depth=0):
    """Bound constructed DER fields; primitive payload bytes remain opaque."""
    if depth > DER_MAX_DEPTH or budget[0] <= 0:
        raise DERError("DER constructed fields exceed validation limits")
    budget[0] -= 1
    if value.tag & 0x20:
        for child in child_tlvs(data, value, allow_high_tag=True):
            validate_der_tree(data, child, budget, depth + 1)


def validate_fsc2_image(data, start):
    """Validate an FSC2 IMG4 structure and manifest presence, not its signature."""
    img4 = TLV(data, start)
    if img4.tag != 0x30:
        raise DERError("IMG4 is not a sequence")
    img4_children = child_tlvs(data, img4)
    take_child(data, img4_children, 0x16, b"IMG4")

    im4p = take_child(data, img4_children, 0x30)
    im4p_children = child_tlvs(data, im4p, allow_high_tag=True)
    take_child(data, im4p_children, 0x16, b"IM4P")
    take_child(data, im4p_children, 0x16, b"FSC2")
    take_child(data, im4p_children, 0x16)
    payload = take_child(data, im4p_children, 0x04).content(data)
    if b"CALB" not in payload[:256]:
        raise DERError("FSC2 payload lacks its CALB header")

    # Optional IM4P fields must still be bounded DER objects.
    budget = [DER_MAX_NODES]
    for field in im4p_children:
        validate_der_tree(data, field, budget)
    manifest = take_child(data, img4_children, 0xA0)
    manifest_children = child_tlvs(data, manifest)
    im4m = take_child(data, manifest_children, 0x30)
    im4m_children = child_tlvs(data, im4m)
    take_child(data, im4m_children, 0x16, b"IM4M")
    validate_der_tree(data, im4m, budget)
    if next(manifest_children, None) is not None:
        raise DERError("manifest wrapper contains more than one IM4M")
    if next(img4_children, None) is not None:
        raise DERError("unexpected data after FSC2 manifest")
    return img4.end


def find_container_ranges(data, name):
    """Recognize enclosing ranges even when a body spans scan windows."""
    ranges = set()
    signature = b"\x16" + bytes([len(name)]) + name
    search_at = 0
    while True:
        marker = data.find(signature, search_at)
        if marker < 0:
            break
        for header_length in range(2, 7):
            start = marker - header_length
            if start < 0 or data[start] != 0x30:
                continue
            try:
                outer = TLV(data, start, require_complete=False)
                if outer.content_start != marker:
                    continue
                child = TLV(data, marker)
                if child.end > outer.end:
                    continue
            except DERError:
                continue
            ranges.add((start, outer.end))
        search_at = marker + 1
    return ranges


def find_comb_ranges(data):
    return find_container_ranges(data, b"comb")


def find_calibrations(data):
    results = find_comb_calibrations(data)
    container_ranges = find_comb_ranges(data) | find_container_ranges(data, b"IMG4")
    # Reject nested images even when their enclosing IMG4 is malformed.
    signature = b"\x16\x04IMG4"
    search_at = 0
    while True:
        marker = data.find(signature, search_at)
        if marker < 0:
            break
        for header_length in range(2, 7):
            start = marker - header_length
            if start < 0 or data[start] != 0x30:
                continue
            if (any(begin < start < end for begin, end in container_ranges)
                    or any(begin <= start < end for begin, end in results)):
                continue
            try:
                end = validate_fsc2_image(data, start)
            except DERError:
                continue
            candidate = (start, end)
            if candidate not in results:
                results.append(candidate)
        search_at = marker + 1
    return results


def find_comb_calibrations(data):
    results = []
    signature = b"\x16\x04comb"
    search_at = 0
    while True:
        marker = data.find(signature, search_at)
        if marker < 0:
            break
        # The outer SEQUENCE header immediately precedes the comb IA5String.
        # Try every legal header width supported by TLV above.
        for header_length in range(2, 7):
            start = marker - header_length
            if start < 0 or data[start] != 0x30:
                continue
            try:
                end = validate_calibration(data, start)
            except DERError:
                continue
            candidate = (start, end)
            if candidate not in results:
                results.append(candidate)
        search_at = marker + 1
    return results


def _is_ans_internal(block_device):
    """True iff the nearest platform-bus ancestor is bound to nvme-apple."""
    try:
        cur = block_device.resolve()
    except OSError:
        return False
    while cur.parent != cur:
        cur = cur.parent
        subsystem = cur / "subsystem"
        if not subsystem.exists():
            continue
        try:
            subsys_name = subsystem.resolve().name
        except OSError:
            continue
        if subsys_name != "platform":
            continue
        driver = cur / "driver"
        if not driver.exists():
            return False
        try:
            return driver.resolve().name == ANS_DRIVER
        except OSError:
            return False
    return False


def discover_isc_inputs(sys_block=SYS_BLOCK, dev_root=DEV_ROOT):
    """Map internal iBootSystemContainer device paths to their sysfs device numbers.

    Mirrors drivers/soc/apple/store_shim.c: ignores USB, PCIe/Thunderbolt, and
    loop decoys even when /dev/disk/by-partlabel/iBootSystemContainer points at
    one. Pass an explicit path on the command line for raw dumps or chroots.
    """
    candidates = {}
    try:
        block_devices = sorted(sys_block.iterdir())
    except OSError as error:
        raise RuntimeError(
            f"cannot inspect {sys_block}: {error}; pass the iSC block device "
            "or a raw partition dump explicitly"
        ) from error

    for block_device in block_devices:
        try:
            properties = {}
            for line in (block_device / "uevent").read_text().splitlines():
                key, separator, value = line.partition("=")
                if separator:
                    properties[key] = value
        except OSError:
            continue
        if properties.get("DEVTYPE") != "partition":
            continue
        if properties.get("PARTNAME") != ISC_PARTITION_NAME:
            continue
        if not _is_ans_internal(block_device):
            continue
        device_name = properties.get("DEVNAME", block_device.name)
        if device_name.startswith("/dev/"):
            device_name = device_name[5:]
        if not device_name or "/" in device_name or device_name in (".", ".."):
            continue
        device = dev_root / device_name
        if not device.exists():
            continue
        try:
            candidates[device] = (int(properties["MAJOR"]), int(properties["MINOR"]))
        except (KeyError, ValueError) as error:
            raise RuntimeError(f"no valid device number for {device}") from error
    return candidates


def _apfs_fletcher64(buf):
    s1 = s2 = 0
    for val in struct.unpack(f"<{len(buf) // 4 - 2}I", buf[8:]):
        s1 = (s1 + val) % APFS_FLETCHER_MOD
        s2 = (s2 + s1) % APFS_FLETCHER_MOD
    c1 = (APFS_FLETCHER_MOD - (s1 + s2) % APFS_FLETCHER_MOD) % APFS_FLETCHER_MOD
    c2 = (APFS_FLETCHER_MOD - (s1 + c1) % APFS_FLETCHER_MOD) % APFS_FLETCHER_MOD
    return (c2 << 32) | c1


def _apfs_read_block(fd, paddr, bs, total_blocks, verify=True):
    if paddr < 0 or paddr >= total_blocks:
        raise ValueError("APFS block out of range")
    data = os.pread(fd, bs, paddr * bs)
    if len(data) != bs:
        raise ValueError("short APFS block read")
    if verify and struct.unpack_from("<Q", data, 0)[0] != _apfs_fletcher64(data):
        raise ValueError("APFS checksum mismatch")
    return data


def _apfs_node_entries(buf, bs, fixed_klen=16, fixed_vlen=16):
    flags, level, count = struct.unpack_from("<HHI", buf, 32)
    fixed = bool(flags & APFS_BTNODE_FIXED)
    root = bool(flags & APFS_BTNODE_ROOT)
    toc_off, toc_len = struct.unpack_from("<HH", buf, 40)
    start = 56 + toc_off
    key_start = start + toc_len
    val_end = bs - (40 if root else 0)
    stride = 4 if fixed else 8
    if count > 4096 or start < 56 or start + stride * count > key_start or key_start > val_end:
        raise ValueError("invalid APFS B-tree table")
    vlen_fixed = 8 if level > 0 else fixed_vlen
    entries = []
    for i in range(count):
        at = start + i * stride
        if fixed:
            koff, voff = struct.unpack_from("<HH", buf, at)
            klen, vlen = fixed_klen, vlen_fixed
        else:
            koff, klen, voff, vlen = struct.unpack_from("<HHHH", buf, at)
        kbeg, vbeg = key_start + koff, val_end - voff
        if not (key_start <= kbeg <= kbeg + klen <= val_end
                and key_start <= vbeg <= vbeg + vlen <= val_end):
            raise ValueError("invalid APFS B-tree key/value bounds")
        entries.append((buf[kbeg:kbeg + klen], buf[vbeg:vbeg + vlen]))
    bt_flags = struct.unpack_from("<I", buf, bs - 40)[0] if root else 0
    return level, bt_flags, entries


def _apfs_omap_lookup(fd, bs, total_blocks, omap_paddr, oid, max_xid, budget):
    omap = _apfs_read_block(fd, omap_paddr, bs, total_blocks)
    paddr = struct.unpack_from("<Q", omap, 48)[0]
    prev_level = None
    for _ in range(APFS_MAX_TREE_DEPTH):
        if budget[0] <= 0:
            raise RuntimeError("APFS node budget exceeded")
        budget[0] -= 1
        node = _apfs_read_block(fd, paddr, bs, total_blocks)
        level, _, entries = _apfs_node_entries(node, bs, 16, 16)
        if prev_level is not None and level != prev_level - 1:
            raise ValueError("APFS omap level jump")
        prev_level = level
        best = None
        for key, val in entries:
            ko, kx = struct.unpack_from("<QQ", key, 0)
            if (ko, kx) <= (oid, max_xid):
                best = (ko, val)
            else:
                break
        if best is None:
            raise ValueError("object not in APFS omap")
        if level == 0:
            if best[0] != oid:
                raise ValueError("object not in APFS omap")
            vflags, _size, target = struct.unpack_from("<IIQ", best[1], 0)
            if vflags & APFS_OMAP_VAL_DELETED:
                raise ValueError("APFS object deleted")
            return target, vflags
        paddr = struct.unpack_from("<Q", best[1], 0)[0]
    raise RuntimeError("APFS omap too deep")


def _apfs_collect_extents(fd, bs, total_blocks, vol_omap, root_oid, vol_xid, budget):
    root_paddr, root_flags = _apfs_omap_lookup(
        fd, bs, total_blocks, vol_omap, root_oid, vol_xid, budget
    )
    if root_flags & APFS_OMAP_VAL_ENCRYPTED:
        return {}
    root_buf = _apfs_read_block(
        fd, root_paddr, bs, total_blocks, verify=not bool(root_flags & APFS_OMAP_VAL_NOHEADER)
    )
    level, bt_flags, entries = _apfs_node_entries(root_buf, bs)
    physical = bool(bt_flags & APFS_BTREE_PHYSICAL)
    extents_by_id = {}
    extents = 0

    def walk(cur_level, cur_entries, depth):
        nonlocal extents
        if depth > APFS_MAX_TREE_DEPTH:
            raise RuntimeError("APFS FS tree too deep")
        if cur_level == 0:
            for key, val in cur_entries:
                if len(key) < 16 or len(val) < 16:
                    continue
                hdr = struct.unpack_from("<Q", key, 0)[0]
                if (hdr >> 60) != APFS_TYPE_FILE_EXTENT:
                    continue
                private_id = hdr & ((1 << 60) - 1)
                logical = struct.unpack_from("<Q", key, 8)[0]
                len_flags, phys = struct.unpack_from("<QQ", val, 0)
                length = len_flags & ((1 << 56) - 1)
                # A node may be reached more than once: bound what it can add.
                extents += 1
                if extents > total_blocks:
                    raise RuntimeError("more APFS extents than blocks")
                extents_by_id.setdefault(private_id, []).append((logical, length, phys))
            return
        for _key, val in cur_entries:
            if len(val) < 8:
                continue
            if budget[0] <= 0:
                raise RuntimeError("APFS node budget exceeded")
            budget[0] -= 1
            child_ref = struct.unpack_from("<Q", val, 0)[0]
            if physical:
                child_buf = _apfs_read_block(fd, child_ref, bs, total_blocks)
            else:
                cpaddr, cflags = _apfs_omap_lookup(
                    fd, bs, total_blocks, vol_omap, child_ref, vol_xid, budget
                )
                if cflags & APFS_OMAP_VAL_ENCRYPTED:
                    continue
                child_buf = _apfs_read_block(
                    fd, cpaddr, bs, total_blocks,
                    verify=not bool(cflags & APFS_OMAP_VAL_NOHEADER),
                )
            clevel, _, centries = _apfs_node_entries(child_buf, bs)
            if clevel != cur_level - 1:
                raise ValueError("APFS FS tree level jump")
            walk(clevel, centries, depth + 1)

    walk(level, entries, 0)
    return extents_by_id


def scan_apfs_input(fd):
    """Read Mesa FSCl/FSC2 files through APFS so fragmented files reassemble."""
    try:
        size = os.lseek(fd, 0, os.SEEK_END)
        if size < 4096:
            return []
        probe = os.pread(fd, 4096, 0)
        if len(probe) < 4096 or probe[32:36] != b"NXSB":
            return []
        bs = struct.unpack_from("<I", probe, 36)[0]
        if bs < 4096 or bs > 65536 or (bs & (bs - 1)) != 0 or size < bs:
            return []
        total_blocks = size // bs
        base = _apfs_read_block(fd, 0, bs, total_blocks)
        if base[32:36] != b"NXSB":
            return []
        best_xid = struct.unpack_from("<Q", base, 16)[0]
        sb = base
        desc_base = struct.unpack_from("<Q", base, 112)[0]
        desc_count = struct.unpack_from("<I", base, 104)[0]
        if 1 <= desc_count <= 1024 and desc_base + desc_count <= total_blocks:
            for paddr in range(desc_base, desc_base + desc_count):
                try:
                    blk = _apfs_read_block(fd, paddr, bs, total_blocks)
                except ValueError:
                    continue
                if blk[32:36] == b"NXSB" and struct.unpack_from("<I", blk, 36)[0] == bs:
                    xid = struct.unpack_from("<Q", blk, 16)[0]
                    if xid >= best_xid:
                        best_xid = xid
                        sb = blk

        nx_omap = struct.unpack_from("<Q", sb, 160)[0]
        fs_oids = [oid for oid in struct.unpack_from("<100Q", sb, 184) if oid]
        found = set()
        unread = size
        budget = [APFS_MAX_NODES]
        for fs_oid in fs_oids:
            try:
                vol_paddr, vol_flags = _apfs_omap_lookup(
                    fd, bs, total_blocks, nx_omap, fs_oid, best_xid, budget
                )
                if vol_flags & APFS_OMAP_VAL_ENCRYPTED:
                    continue
                vol = _apfs_read_block(fd, vol_paddr, bs, total_blocks)
                if vol[32:36] != b"APSB":
                    continue
                if not (struct.unpack_from("<Q", vol, 264)[0] & APFS_FS_UNENCRYPTED):
                    continue
                vol_xid = struct.unpack_from("<Q", vol, 16)[0]
                vol_omap, root_oid = struct.unpack_from("<QQ", vol, 128)
                extents_by_id = _apfs_collect_extents(
                    fd, bs, total_blocks, vol_omap, root_oid, vol_xid, budget
                )
            except (OSError, ValueError, struct.error):
                continue

            for exts in extents_by_id.values():
                exts.sort()
                if not exts or exts[0][0] != 0:
                    continue
                expected = 0
                valid = True
                for logical, length, phys in exts:
                    # Block 0 is a hole, not the container superblock's bytes.
                    if (logical != expected or length == 0 or (length % bs) != 0 or phys == 0
                            or expected + length > APFS_MAX_FILE_BYTES
                            or phys + (length // bs) > total_blocks):
                        valid = False
                        break
                    expected += length
                if not valid or expected < 64:
                    continue
                first_phys = exts[0][2]
                head = os.pread(fd, 64, first_phys * bs)
                if len(head) < 16 or head[0] != 0x30 or (b"comb" not in head and b"IMG4" not in head):
                    continue
                # Files may share blocks: bound what they add up to.
                unread -= expected
                if unread < 0:
                    raise RuntimeError("APFS files exceed their container")
                chunks = [os.pread(fd, length, phys * bs) for _logical, length, phys in exts]
                if sum(len(c) for c in chunks) != expected:
                    continue
                data = b"".join(chunks)
                for start, end in find_calibrations(data):
                    found.add((first_phys * bs + start, bytes(data[start:end])))
        return sorted(found)
    except (OSError, ValueError, struct.error):
        return []


def scan_input(path, expected_device=None):
    """Scan a file or block device without retaining the whole iSC in memory."""
    mode = path.stat().st_mode
    if not (stat.S_ISREG(mode) or stat.S_ISBLK(mode)):
        raise RuntimeError(f"{path} is not a regular file or block device")

    candidates = {}
    comb_ranges = set()
    image_ranges = set()
    overlap = b""
    total = 0
    with path.open("rb", buffering=0) as source:
        if expected_device is not None:
            info = os.fstat(source.fileno())
            actual_device = (os.major(info.st_rdev), os.minor(info.st_rdev))
            if not stat.S_ISBLK(info.st_mode) or actual_device != expected_device:
                raise RuntimeError(f"{path} does not match the internal block device")
        while True:
            chunk = source.read(SCAN_CHUNK_SIZE)
            if not chunk:
                break
            total += len(chunk)
            window = overlap + chunk
            window_start = total - len(window)
            comb_ranges.update((window_start + start, window_start + end)
                               for start, end in find_comb_ranges(window))
            image_ranges.update((window_start + start, window_start + end)
                                for start, end in find_container_ranges(window, b"IMG4"))
            for start, end in find_calibrations(window):
                absolute_start = window_start + start
                candidates.setdefault(absolute_start, bytes(window[start:end]))
            overlap = window[-SCAN_OVERLAP:]
        # One open file for both passes, even if the device name changes.
        indexed = scan_apfs_input(source.fileno())
    # A nested image can be complete before its enclosing object is complete.
    enclosing_ranges = comb_ranges | image_ranges | {(start, start + len(blob))
                                      for start, blob in candidates.items()}
    # Keep every legacy comb candidate, including pre-existing ambiguity.
    comb_starts = {begin for begin, _ in comb_ranges}
    found = {(start, blob) for start, blob in candidates.items()
             if start in comb_starts
             or not any(begin < start < end for begin, end in enclosing_ranges)}
    # APFS adds the fragmented records the linear scan misses. It never hides a
    # linear one: main() still refuses different calibrations. A scan that hits a
    # limit raises RuntimeError, as it could have missed one.
    return sorted(found | set(indexed))


def write_private(path, blob):
    path.parent.mkdir(parents=True, exist_ok=True)
    old_umask = os.umask(0o077)
    temporary = None
    try:
        fd, name = tempfile.mkstemp(prefix=f".{path.name}.", dir=path.parent)
        temporary = Path(name)
        with os.fdopen(fd, "wb") as output:
            output.write(blob)
            output.flush()
            os.fsync(output.fileno())
        os.chmod(temporary, stat.S_IRUSR | stat.S_IWUSR)
        os.replace(temporary, path)
        temporary = None
    finally:
        os.umask(old_umask)
        if temporary is not None:
            temporary.unlink(missing_ok=True)


def validate_output(path, inputs):
    """Reject output targets that could replace an input or special file."""
    if path.is_symlink():
        raise RuntimeError(f"output {path} is a symbolic link")
    if not path.exists():
        return
    for input_path in inputs:
        try:
            if os.path.samefile(path, input_path):
                raise RuntimeError(f"output {path} aliases input {input_path}")
        except FileNotFoundError:
            pass
    if not stat.S_ISREG(path.stat().st_mode):
        raise RuntimeError(f"output {path} is not a regular file")


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "input", nargs="?", type=Path,
        help=(
            "raw iBoot System Container or dump; omit to discover all "
            "iBootSystemContainer partitions"
        ),
    )
    parser.add_argument(
        "-o", "--output", type=Path, default=Path("mesa_calibration.bin"),
        help="output file (default: ./mesa_calibration.bin)",
    )
    return parser.parse_args(argv)


def main():
    args = parse_args()
    try:
        inputs = {args.input: None} if args.input is not None else discover_isc_inputs()
        if not inputs:
            raise RuntimeError(
                "no iBootSystemContainer partition found; pass its block device "
                "or a raw partition dump explicitly"
            )
        validate_output(args.output, inputs)

        candidates = []
        for input_path, expected_device in inputs.items():
            for offset, blob in scan_input(input_path, expected_device):
                candidates.append((input_path, offset, blob))
        if not candidates:
            raise RuntimeError(
                "no manifest-marked Mesa FSCl or FSC2 calibration found; expected the raw "
                "iBoot System Container (Apple Silicon boot partition)"
            )
        blobs = {}
        for input_path, offset, blob in candidates:
            blobs.setdefault(blob, []).append((input_path, offset))
        if len(blobs) != 1:
            locations = ", ".join(
                f"{input_path}@0x{offset:x}"
                for input_path, offset, _ in candidates
            )
            raise RuntimeError(
                f"found different calibrations at {locations}; "
                "pass the intended iSC explicitly"
            )

        blob, locations = next(iter(blobs.items()))
        write_private(args.output, blob)
    except (OSError, RuntimeError) as error:
        print(f"error: {error}", file=sys.stderr)
        return 1

    digest = hashlib.sha256(blob).hexdigest()
    formatted_locations = ", ".join(
        f"{input_path}@0x{offset:x}" for input_path, offset in locations
    )
    print(f"found Mesa calibration at {formatted_locations}")
    print(f"wrote {len(blob)} bytes to {args.output}")
    print(f"sha256 {digest}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
