#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Validate a saved HEVC stream against the final V4L2 readbacks.

Supply OUTPUT and CAPTURE fourccs and the HEVC profile from the same
session. These are caller-provided evidence, not proof of hardware origin.
The first video stream is inspected and decoded in software without a
pixel format conversion. Run on the elementary stream and again after mux.
"""

import argparse
import json
from pathlib import Path
import re
import subprocess


def run(*args):
    result = subprocess.run(args, capture_output=True, text=True, errors="replace")
    if result.returncode:
        raise ValueError(f"{args[0]} failed: {result.stderr[-500:]}")
    return result


def check_headers(trace):
    expected = {
        "Video": {"general_profile_idc": 2},
        "Sequence": {"general_profile_idc": 2, "chroma_format_idc": 1,
                     "bit_depth_luma_minus8": 2, "bit_depth_chroma_minus8": 2},
    }
    seen = set()
    missing = {}
    for line in trace.splitlines():
        if not line.startswith("[trace_headers "):
            continue
        header = re.search(r"] (Video|Sequence|Picture) Parameter Set$", line)
        if header:
            if missing:
                raise ValueError(f"incomplete parameter set: {list(missing)}")
            kind = header[1]
            seen.add(kind)
            missing = expected.get(kind, {}).copy()
            continue
        field = re.search(r"]\s+\d+\s+(\w+)\s+[01]+ = (\d+)$", line)
        if field and field[1] in missing and int(field[2]) != missing.pop(field[1]):
            raise ValueError(f"unexpected {field[1]} = {field[2]}")
    if missing or not seen.issuperset(expected):
        raise ValueError("missing or incomplete VPS/SPS")


def validate(path, raw, coded, profile, frames):
    if (raw, coded, profile) != ("P010", "HEVC", "Main 10") or frames <= 0:
        raise ValueError("require P010, HEVC, Main 10 readbacks and positive frame count")
    source = ("-protocol_whitelist", "file", "-i", str(path.resolve(strict=True)))
    ffmpeg = ("ffmpeg", "-nostdin", "-hide_banner", "-xerror")
    trace = run(*ffmpeg, *source, "-map", "0:v:0", "-c:v", "copy",
                "-bsf:v", "trace_headers", "-f", "null", "-")
    check_headers(trace.stderr)
    probe = run("ffprobe", "-v", "error", "-select_streams", "v:0", "-show_entries",
                "stream=codec_name,profile,pix_fmt", "-of", "json", *source)
    streams = json.loads(probe.stdout).get("streams", [])
    if len(streams) != 1 or any(streams[0].get(k) != v for k, v in (
            ("codec_name", "hevc"), ("profile", "Main 10"), ("pix_fmt", "yuv420p10le"))):
        raise ValueError("expected HEVC Main 10 yuv420p10le")
    decoded = run(*ffmpeg, "-v", "error", "-hwaccel", "none", "-c:v", "hevc",
                  "-err_detect", "explode", *source, "-map", "0:v:0", "-fps_mode",
                  "passthrough", "-f", "framemd5", "-")
    count = sum(line.startswith("0,") for line in decoded.stdout.splitlines())
    if count != frames or decoded.stderr:
        raise ValueError(f"decoded {count}/{frames} frames: {decoded.stderr[-500:]}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stream", type=Path)
    parser.add_argument("--output", required=True, help="negotiated raw fourcc")
    parser.add_argument("--capture", required=True, help="negotiated coded fourcc")
    parser.add_argument("--profile", required=True, help="negotiated HEVC profile")
    parser.add_argument("--frames", type=int, required=True)
    args = parser.parse_args()
    try:
        validate(args.stream, args.output, args.capture, args.profile, args.frames)
    except (OSError, ValueError) as error:
        parser.error(str(error))
    print(f"PASS: {args.frames} Main 10 frames, 10-bit 4:2:0")


if __name__ == "__main__":
    main()
