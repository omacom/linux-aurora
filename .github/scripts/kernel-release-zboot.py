# SPDX-License-Identifier: GPL-2.0-only
"""Stage the fleet's EFI wrapper only if it carries the released ARM64 Image."""
import gzip
from pathlib import Path
import struct
import subprocess
import sys


def stage(boot, archive, output):
    image = (boot / 'Image').read_bytes()
    wrapper = (boot / 'vmlinuz.efi').read_bytes()
    if image[56:60] != b'ARM\x64':
        raise ValueError('expected an ARM64 Image')
    if (len(wrapper) < 64 or wrapper[:2] != b'MZ' or wrapper[4:8] != b'zimg'
            or wrapper[24:32].rstrip(b'\0') != b'zstd'):
        raise ValueError('expected a Zstandard EFI wrapper')
    pe, = struct.unpack_from('<I', wrapper, 60)
    if wrapper[pe:pe + 6] != b'PE\0\0\x64\xaa':
        raise ValueError('expected an ARM64 PE header')

    # Makefile.zboot pads Image through BSS before compression. The zimg
    # length excludes the little-endian size appended by zstd22_with_size.
    offset, size = struct.unpack_from('<II', wrapper, 8)
    end = offset + size
    if offset < pe + 6 or not size or end + 4 > len(wrapper):
        raise ValueError('invalid payload bounds')
    memory_size, = struct.unpack_from('<Q', image, 16)
    trailer, = struct.unpack_from('<I', wrapper, end)
    if trailer != memory_size or memory_size < len(image):
        raise ValueError('uncompressed size differs from Image header')
    payload = subprocess.check_output(['zstd', '-qd'], input=wrapper[offset:end])
    if (len(payload) != memory_size or not payload.startswith(image)
            or payload.count(b'\0', len(image)) != memory_size - len(image)):
        raise ValueError('payload differs from zero-padded Image')

    # The Arch staging path may have unpacked the wrapper, retaining BSS.
    with gzip.open(archive, 'rb') as stream:
        if stream.read() not in (image, payload):
            raise ValueError('release archive differs from Image')
    output.write_bytes(wrapper)


if __name__ == '__main__':
    try:
        stage(*map(Path, sys.argv[1:]))
    except (ValueError, OSError, EOFError, subprocess.CalledProcessError) as exc:
        sys.exit(f'zboot: {exc}')
