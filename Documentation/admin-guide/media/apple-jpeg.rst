.. SPDX-License-Identifier: GPL-2.0-only

:orphan:

Apple JPEG codec
================

The driver exposes one V4L2 memory-to-memory encoder per JPEG engine, plus a
second V4L2 memory-to-memory decoder node on engines whose decode layout is
enabled.

The encoder takes full-range single-buffer NV12 (4:2:0) or NV16 (4:2:2) input
and produces baseline JPEG with the standard Huffman tables. Quality and
restart interval are V4L2 controls.

The decoder accepts baseline (SOF0) 8-bit single-interleaved-scan YCbCr
4:2:0 (``2x2 / 1x1 / 1x1``), horizontal 4:2:2 (``2x1 / 1x1 / 1x1``), 4:4:4
(``1x1 / 1x1 / 1x1``), and greyscale (``1x1``) streams, outputting NV12, NV16,
or NV24. Unsupported streams (including progressive SOF2, 4:1:1, and
non-standard vertical-chroma 4:2:2 such as ``2x2 / 1x2 / 1x2``) are completed
with ``VB2_BUF_STATE_ERROR`` without consuming a CAPTURE buffer.

The device compatible selects immutable register-layout and identity data:

===================  =========  ========================  ========
Compatible           Layout     Masked HWREV              Decode
===================  =========  ========================  ========
apple,t8103-jpeg      legacy32   0x0d0013                  yes
apple,t6000-jpeg      legacy32   0x0d0013                  yes
apple,t8112-jpeg      wide64     0x0e0008                  yes
apple,t6020-jpeg      wide64     0x0e0010                  yes
apple,t6021-jpeg      wide64     0x0e0010                  yes
apple,t6022-jpeg      wide64     0x0e0010                  yes
apple,t8122-jpeg      wide64     0x0f0008                  yes
apple,t6030-jpeg      wide64     0x0f0008                  yes
apple,t6031-jpeg      wide64     0x0f0008                  yes
apple,t6032-jpeg      wide64     0x0f0008                  yes
apple,t6041-jpeg      wide64     0x100008                  yes
apple,t8132-jpeg      wide64     0x100008                  yes
apple,t8140-jpeg      wide64     0x110000                  yes
apple,t6050-jpeg      wide64     0x110010                  yes
apple,t8142-jpeg      wide64     0x110010                  yes
apple,t8152-jpeg      wide64     0x120008                  no
===================  =========  ========================  ========

On the wide64 engines the HWREV readback equals the hardware description's
``hw-type`` with the stepping nibble masked (read back on T8112, T6020, T8122,
T6030, T6041, T8140, T8142, and T6050). T6020's engines read ``0x0e0010``, not
T8112's ``0x0e0008``; T6021 and T6022 bind the T6020 data without a readback.
T8132 has the T6041 identity and shares its data. T8142 (read back on a J815 and J813) has the T6050 identity and shares its
data: macOS 27.2.1 programs its engines with T6050's reset image and job
sequence, write for write. T6050 and T8142 decode jobs use the T6050 job
layout, programming output dimensions at ``0x360``/``0x364`` instead of the
removed ``0x064``/``0x068``/``0x078``/``0x07c`` plane-size registers, keeping
the reset/DMA-ID pipe limits intact, and setting ``AJ_IO_FLAGS_T6050``. T8152
shares the T6050 layout and remains encode-only until its hardware decode row
is qualified. T8103 binds the T6000
``legacy32`` variant; engines whose hardware reports an unexpected HWREV
(including the legacy selector ``0x0a0103``) are refused at probe.

Identification powers the domain, writes MODE=0x147 and reads the selected
layout's HWREV register. The mask is 0xffff0fff: bits 12 through 15 are ignored.
Zero, all-ones and other identities are refused. The legacy selector 0x0a0103
is not a HWREV. The wide64 variants share register and reset data; legacy32
uses compact 32-bit DMA addresses and a separate reset image. DMA addresses
and inclusive boundaries must fit the selected address width. They are never
truncated to fit a register.

The legacy32 reset image is complete: 111 static defaults, including the
sparse scratch block, plus the tiling write the helper appends. Unlisted
registers in that block are left unwritten. T6000 completes jobs with
interrupt status bit 31.

Each engine has a 16 KiB MMIO resource and a DART stream (dedicated adjacent
DART at SID 0 on M1-M4 / A18 Pro; shared DART SIDs 0 and 1 on T6050 / T8142).
The engine's resource must not include the DART window. Engines are enabled in
their SoC/board device trees; a wrong identity is refused at probe, so an
unexpected revision leaves the engine unused rather than misprogrammed.

KUnit
-----

``VIDEO_APPLE_JPEG_KUNIT_TEST`` checks layout sharing, register offsets,
HWREV admission, quantisation tables, 4:2:0 and 4:2:2 encode job programming,
decode header parsing and job programming (legacy32 and wide64), and
address/capacity rejection. No JPEG hardware is needed. An arm64 QEMU run can
use the configuration fragment next to the driver::

  tools/testing/kunit/kunit.py run --arch=arm64 --make_options LLVM=1 \
    --kunitconfig=drivers/media/platform/apple/jpeg/.kunitconfig \
    --jobs=8 'apple-jpeg*'

Qualification
-------------

Before enabling a new board, qualify both instances: record raw HWREV,
terminal interrupt status (bit 30 or bit 31 for initial older-family
qualification), reset/idle handshakes, runtime PM, geometry, output-capacity
checks and error recovery. T8140 and T6000 use their qualified bit-31
completion mask. The other variants accept bits 30 and 31; status/error and
output-capacity checks still apply.

Check each encoder's advertised formats and use its actual video node. For
example, with a GStreamer V4L2 JPEG encoder element available::

  gst-launch-1.0 -e videotestsrc num-buffers=1 ! \
    'video/x-raw,format=NV12,width=640,height=480,colorimetry=1:4:5:4' ! \
    v4l2jpegenc device=/dev/videoN ! filesink location=encoded.jpg
  ffmpeg -v error -i encoded.jpg -frames:v 1 -f null -

Repeat with both supported sampling formats, 1920x1080, non-MCU-aligned
heights, consecutive jobs, quality/restart controls and undersized capture
buffers. Record negotiated range/caps. Verify that failed reset polls and
watchdog timeouts stop DMA authority before returning buffers. The current
watchdog's stop-and-defer-reset behavior still needs a reset/power-cycle
recovery implementation before new production enablement.
