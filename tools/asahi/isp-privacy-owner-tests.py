#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Check ISP ownership before capture and across live display changes."""

from pathlib import Path
import subprocess
import tempfile


ROOT = Path(__file__).resolve().parents[2]
source = (ROOT / "drivers/media/platform/apple/isp/isp-v4l2.c").read_text()
start = source.index("static ssize_t capture_privacy_indicator_show(")
end = source.index("\n}", start) + len("\n}")

PREAMBLE = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include <sys/types.h>

struct apple_isp {
	bool unsupported;
	unsigned long state;
	struct device *dcp;
};
struct device {
	struct apple_isp *isp;
	bool visible;
};
struct device_attribute;

static bool bypass;

bool apple_capture_privacy_bypassed(void)
{
	return bypass;
}

static bool apple_isp_indicator_unsupported(struct apple_isp *isp)
{
	return isp->unsupported;
}

#define ISP_STATE_STREAMING 0
#define APPLE_DCP_CAPTURE_CAMERA 0
static bool apple_dcp_capture_indicator_visible(struct device *dcp, int kind)
{
	return dcp && dcp->visible && kind == APPLE_DCP_CAPTURE_CAMERA;
}

#define READ_ONCE(value) (value)
#define test_bit(bit, address) (*(address) & (1UL << (bit)))
#define to_video_device(dev) (dev)
#define video_get_drvdata(dev) ((dev)->isp)
#define sysfs_emit(buf, ...) sprintf(buf, __VA_ARGS__)
"""

CASES = r"""
static void expect_owner(struct device *dev, const char *expected)
{
	char buffer[16];

	assert(capture_privacy_indicator_show(dev, NULL, buffer) == strlen(expected));
	assert(strcmp(buffer, expected) == 0);
}

int main(void)
{
	struct device dcp = {};
	struct apple_isp isp = { .dcp = &dcp };
	struct device camera = { .isp = &isp }, desk_view = { .isp = &isp };

	expect_owner(&camera, "kernel\n");
	isp.state = 1UL << ISP_STATE_STREAMING;
	expect_owner(&camera, "none\n");
	expect_owner(&desk_view, "none\n");
	dcp.visible = true;
	expect_owner(&camera, "kernel\n");
	expect_owner(&desk_view, "kernel\n");
	dcp.visible = false;
	expect_owner(&camera, "none\n");
	dcp.visible = true;
	expect_owner(&desk_view, "kernel\n");
	bypass = true;
	expect_owner(&camera, "none\n");
	isp.unsupported = true;
	expect_owner(&desk_view, "none\n");
	bypass = false;
	expect_owner(&camera, "none\n");
	return 0;
}
"""

with tempfile.TemporaryDirectory() as directory:
    test = Path(directory) / "ownership.c"
    binary = test.with_suffix("")
    test.write_text("\n".join((PREAMBLE, source[start:end], CASES)))
    subprocess.run(["cc", "-std=c11", "-Wall", "-Werror", str(test), "-o", str(binary)],
                   check=True, timeout=30)
    subprocess.run([str(binary)], check=True, timeout=10)

print("PASS ISP camera and Desk View ownership follows confirmed panel coverage")
