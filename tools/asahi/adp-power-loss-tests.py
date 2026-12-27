#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Build and run, from the driver's own code, the Touch Bar pipe's choice after a power loss.

A display pipe whose DT has apple,dcs-scanout-after-power-loss scans out by DCS command
transfers after it lost power and never tries the video-mode re-init; without it, the re-init
runs as before. A DCS frame holds the DSI link, so no other message cuts it. The MIPI wrapper
saves and restores only the words apple,mipi-top-size gives. Only J493 carries either property,
with its D-PHY values from its own ADT.
"""
from pathlib import Path
import argparse
import re
import resource
import subprocess
import sys
import tempfile

# python3 -I, as run-host-tests.py runs it, leaves this directory off sys.path.
sys.path.insert(0, str(Path(__file__).resolve().parent))
from sleep_test_utils import function  # noqa: E402

DRV = "drivers/gpu/drm/adp/adp_drv.c"
MIPI = "drivers/gpu/drm/adp/adp-mipi.c"
DTS = "arch/arm64/boot/dts/apple/"
J493 = DTS + "t8112-j493.dts"
J293 = DTS + "t8103-j293.dts"
DCS = "apple,dcs-scanout-after-power-loss"
TOP = "apple,mipi-top-size"
DPHY = ("apple,dphy-test = <1 0xad 0x02>,\n\t\t\t  <2 0x72 0x00>,\n\t\t\t  <2 0x6b 0x47>,\n"
        "\t\t\t  <3 0x10 0x0e>,\n\t\t\t  <5 0x0b 0x0e>;")

MUTATIONS = {
    # The property is read but doesn't keep the re-init from running.
    "flag-ignored": (DRV, "if (!adp->summit || adp->dcs_after_power_loss)", "if (!adp->summit)"),
    # A pipe with no panel to send DCS frames to is re-initialized.
    "summit-unchecked": (DRV, "if (!adp->summit || adp->dcs_after_power_loss)",
                         "if (adp->dcs_after_power_loss)"),
    # A re-init that failed counts as restored.
    "restore-inverted": (DRV, "return adp_reinit_video_mode(adp) == 0;",
                         "return adp_reinit_video_mode(adp) != 0;"),
    # The property is never read.
    "property-unread": (DRV, "\tadp->dcs_after_power_loss = of_property_read_bool(dev->of_node,\n"
                        "\t\t\t\t\t\t\t  \"" + DCS + "\");\n", ""),
    # The bind re-initializes whatever the DT says.
    "bind-reinit": (DRV, "adp->summit && readl(adp->fe + ADP_SCREEN_SIZE) != SUMMIT_SCREEN_SIZE) {\n"
                    "\t\tif (adp_restore_video_mode(adp)) {",
                    "adp->summit && readl(adp->fe + ADP_SCREEN_SIZE) != SUMMIT_SCREEN_SIZE) {\n"
                    "\t\tif (adp_reinit_video_mode(adp) == 0) {"),
    # The resume re-initializes whatever the DT says.
    "complete-reinit": (DRV, "\tif (readl(adp->fe + ADP_SCREEN_SIZE) != SUMMIT_SCREEN_SIZE) {\n"
                        "\t\tif (adp_restore_video_mode(adp)) {",
                        "\tif (readl(adp->fe + ADP_SCREEN_SIZE) != SUMMIT_SCREEN_SIZE) {\n"
                        "\t\tif (adp->summit && adp_reinit_video_mode(adp) == 0) {"),
    # The wrapper size is read but the default kept.
    "top-size-ignored": (MIPI, "\tadp->top_words = size / 4;\n", "\tadp->top_words = ADP_MIPI_TOP_WORDS;\n"),
    # A size that stops before the PLL control word is taken.
    "top-size-short": (MIPI, "size / 4 <= ADP_MIPI_TOP_PLL_CTL / 4", "size / 4 < ADP_MIPI_TOP_PLL_CTL / 4"),
    # A size past the saved words is taken.
    "top-size-long": (MIPI, "size / 4 > ADP_MIPI_TOP_WORDS ||", "size / 4 > ADP_MIPI_TOP_WORDS + 1 ||"),
    # A size that is no whole number of words is taken.
    "top-size-unaligned": (MIPI, "if (size % 4 || size / 4 > ", "if (size / 4 > "),
    # An invalid size keeps the 24 words.
    "invalid-keeps-default": (MIPI, "\t\tadp->top_words = 0;\n\t\treturn;\n", "\t\treturn;\n"),
    # The save reads the 24 words whatever the size.
    "save-ignores-size": (MIPI, "\t\tfor (i = 0; i < adp->top_words; i++)\n\t\t\tadp->saved_top[i]",
                          "\t\tfor (i = 0; i < ADP_MIPI_TOP_WORDS; i++)\n\t\t\tadp->saved_top[i]"),
    # With no valid size, the empty save still counts as one.
    "save-without-size": (MIPI, "\tif (adp->top_words &&\n\t    adp->mipi_size", "\tif (adp->mipi_size"),
    # The restore writes the 24 words whatever the size.
    "resume-ignores-size": (MIPI, "\tfor (i = 0; i < adp->top_words; i++) {\n",
                            "\tfor (i = 0; i < ADP_MIPI_TOP_WORDS; i++) {\n"),
    # The probe never reads the size.
    "top-size-unparsed": (MIPI, "\tadp_mipi_parse_top_size(&pdev->dev, adp);\n", ""),
    # A property that is there but no u32 counts as absent: 24 words.
    "malformed-kept": (MIPI, "\t\tsize = 0;\n\tif (size % 4", "\t\treturn;\n\tif (size % 4"),
    # Only the first cell is read: <0x5c 0> passes as 0x5c.
    "extra-cells-accepted": (MIPI, "\tif (of_property_count_u32_elems(dev->of_node, \"apple,mipi-top-size\") != 1 ||\n\t    of_property_read_u32(",
                             "\tif (of_property_read_u32("),
    # A bind that picks DCS frames says nothing.
    "bind-silent": (DRV, "\t\t\tadp->command_scanout = true;\n\t\t\tdrm_info(drm, \"using DCS frame transfers after display pipe power loss\\n\");\n",
                    "\t\t\tadp->command_scanout = true;\n"),
    # Every wake in DCS mode logs the switch again.
    "logs-every-wake": (DRV, "\t\t\tif (!adp->command_scanout)\n\t\t\t\tdrm_info(drm, \"using DCS",
                        "\t\t\tif (1)\n\t\t\t\tdrm_info(drm, \"using DCS"),
    # A frame doesn't hold the link: a brightness write can land inside it.
    "frame-unlocked": (MIPI, "\tmutex_lock(&adp->transfer_lock);\n\tWRITE_ONCE(adp->frame_owner, current);",
                       "\tWRITE_ONCE(adp->frame_owner, current);"),
    # A frame's own writes take the lock it already holds.
    "owner-relocks": (MIPI, "\tif (READ_ONCE(adp->frame_owner) == current)\n\t\treturn adp_dsi_host_send(adp, msg);\n", ""),
    # The sender stays the owner after its frame: its later messages skip the lock.
    "owner-kept": (MIPI, "\tWRITE_ONCE(adp->frame_owner, NULL);\n", ""),
    # The DCS frame never holds the link.
    "frame-unused": (DRV, "\tadp_mipi_frame_begin(adp->summit->host);\n", ""),
    # The DCS frame never lets it go.
    "frame-not-ended": (DRV, "\tadp_mipi_frame_end(adp->summit->host);\n", ""),
    # J493 re-initializes after a deep sleep, as before.
    "j493-dcs-missing": (J493, "\t" + DCS + ";\n", ""),
    # J293's pipe drops to DCS frames too.
    "j293-dcs-added": (J293, "&display_dfr {\n\tstatus = \"okay\";\n",
                       "&display_dfr {\n\tstatus = \"okay\";\n\t" + DCS + ";\n"),
    # J493's wrapper size is missing: the save reads past its block.
    "j493-top-size-missing": (J493, "\t" + TOP + " = <0x5c>;\n", ""),
    # J493's D-PHY values are missing: its panel never attaches for a resume.
    "j493-dphy-missing": (J493, "\t" + DPHY + "\n", ""),
}

parser = argparse.ArgumentParser()
parser.add_argument("--mutation", choices=sorted(MUTATIONS))
args = parser.parse_args()

resource.setrlimit(resource.RLIMIT_CORE, (0, 0))
root = Path(__file__).resolve().parents[2]
# Sources only: an in-tree DTB build leaves hidden .dtb.dts.tmp files beside them.
dt_names = sorted(str(f.relative_to(root)) for f in (root / DTS).iterdir()
                  if not f.name.startswith(".") and f.suffix in (".dts", ".dtsi"))
files = {name: (root / name).read_text() for name in [DRV, MIPI] + dt_names}
if args.mutation:
    path, old, new = MUTATIONS[args.mutation]
    assert files[path].count(old) == 1, args.mutation
    files[path] = files[path].replace(old, new)
drv, mipi = files[DRV], files[MIPI]

failed = False


def check(ok, what):
    global failed
    if not ok:
        # The runner counts a mutation as caught by "Assertion" or "FAIL line N" in the output.
        print("Assertion failed: " + what)
        failed = True


# The bind and the resume both decide through adp_restore_video_mode(); the probe reads the
# property and the wrapper size; the restore writes only the saved words.
for name in ("adp_drm_bind", "adp_complete"):
    body = function(drv, name)
    check("if (adp_restore_video_mode(adp)) {" in body and "adp_reinit_video_mode(" not in body,
          name + "() doesn't decide through adp_restore_video_mode()")
check('"' + DCS + '"' in function(drv, "adp_parse_of"), "adp_parse_of() doesn't read " + DCS)
probe = function(mipi, "adp_mipi_probe")
check("adp_mipi_parse_top_size(&pdev->dev, adp);" in probe
      and probe.find("adp_mipi_parse_top_size(") < probe.find("adp_mipi_save_boot_state("),
      "adp_mipi_probe() doesn't read the wrapper size before the save")
check("for (i = 0; i < adp->top_words; i++) {" in function(mipi, "adp_mipi_resume"),
      "adp_mipi_resume() writes words past the wrapper size")
check("adp->command_scanout = true;\n\t\t\tdrm_info(drm, \"using DCS frame transfers"
      in function(drv, "adp_drm_bind"), "adp_drm_bind() doesn't log the switch to DCS")
check("if (!adp->command_scanout)\n\t\t\t\tdrm_info(drm, \"using DCS frame transfers"
      in function(drv, "adp_complete"), "adp_complete() logs the switch to DCS at every wake")
summit = function(drv, "adp_write_summit")
check("\tadp_mipi_frame_begin(adp->summit->host);\n\tret = mipi_dsi_dcs_set_column_address(" in summit,
      "adp_write_summit() doesn't hold the link for its frame")
check("out:\n\tadp_mipi_frame_end(adp->summit->host);\n" in summit,
      "adp_write_summit() doesn't let the link go after its frame")

# The DT: only J493 asks for DCS frames and gives a wrapper size; its D-PHY values are its ADT's,
# the same as J293's.
NODE = re.compile(r"^&(\w+) \{\n(.*?)^\};", re.S | re.M)
for name in dt_names:
    nodes = {m[1]: m[2] for m in NODE.finditer(files[name])}
    if name == J493:
        check(("\t" + DCS + ";\n") in nodes.get("display_dfr", ""), "J493's display_dfr lacks " + DCS)
        check(("\t" + TOP + " = <0x5c>;\n") in nodes.get("displaydfr_mipi", ""),
              "J493's displaydfr_mipi lacks " + TOP + " = <0x5c>")
        check(DPHY in nodes.get("displaydfr_mipi", ""), "J493's displaydfr_mipi lacks its D-PHY values")
    else:
        check(DCS not in files[name], name + " carries " + DCS)
        check(TOP not in files[name], name + " carries " + TOP)
check(DPHY in files[J293], "J293's D-PHY values changed")

defines = ""
for name in ("ADP_MIPI_TOP_OFFSET", "ADP_MIPI_TOP_WORDS", "ADP_MIPI_TOP_PLL_CTL"):
    m = re.search(r"^#define " + name + r"\s.*$", mipi, re.M)
    check(m, name + " not in " + MIPI)
    defines += (m[0] if m else "") + "\n"
m = re.search(r"^static const u16 adp_mipi_save_offs\[\] = \{.*?\};$", mipi, re.S | re.M)
check(m, "adp_mipi_save_offs not in " + MIPI)
defines += (m[0] if m else "") + "\n"

actual = "".join(function(mipi, name) for name in (
    "adp_mipi_parse_top_size", "adp_mipi_save_boot_state", "adp_dsi_host_transfer",
    "adp_mipi_frame_begin", "adp_mipi_frame_end")) + function(drv, "adp_restore_video_mode")

fixture = r'''
#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
typedef uint16_t u16;
typedef uint32_t u32;
typedef size_t resource_size_t;
#include <sys/types.h>
#define __iomem
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define container_of(p, t, m) ((t *)((char *)(p) - offsetof(t, m)))
#define READ_ONCE(x) (x)
#define WRITE_ONCE(x, v) ((x) = (v))
#define EXPORT_SYMBOL_GPL(x)
static char msg[256];
static int warns;
#define dev_warn(dev, ...) ((void)(dev), warns++, snprintf(msg, sizeof(msg), __VA_ARGS__))
/* DEFINES */
/* The property as of.h sees it: there or not, its length in bytes, and its first cell. */
struct device_node { bool has_size; unsigned int len; u32 size; };
struct device { struct device_node *of_node; };
static inline bool of_property_present(const struct device_node *np, const char *name)
{
	return !strcmp(name, "apple,mipi-top-size") && np->has_size;
}
static inline int of_property_count_u32_elems(const struct device_node *np, const char *name)
{
	if (!of_property_present(np, name))
		return -EINVAL;
	if (!np->len)
		return -ENODATA;
	if (np->len % 4)
		return -EINVAL;
	return np->len / 4;
}
/* Like of_property_read_u32(): the first cell of a longer property reads fine. */
static int of_property_read_u32(const struct device_node *np, const char *name, u32 *val)
{
	if (!of_property_present(np, name))
		return -EINVAL;
	if (!np->len)
		return -ENODATA;
	if (np->len < 4)
		return -EOVERFLOW;
	*val = np->size;
	return 0;
}
/* One thread runs the test; current says whose turn it is. A lock another task holds is a
 * wait, which is counted rather than taken. */
struct task_struct { int id; };
static struct task_struct *current, task_a, task_b;
struct mutex { bool held; struct task_struct *holder; unsigned int taken, waits, self_deadlocks; };
static void mutex_lock(struct mutex *m)
{
	if (m->held) {
		if (m->holder == current)
			m->self_deadlocks++;
		else
			m->waits++;
		return;
	}
	m->held = true;
	m->holder = current;
	m->taken++;
}
static void mutex_unlock(struct mutex *m)
{
	if (m->held && m->holder == current) {
		m->held = false;
		m->holder = NULL;
	}
}
static void guard_release(struct mutex **m)
{
	mutex_unlock(*m);
}
#define guard_take(m) (mutex_lock(m), (m))
#define guard(type) struct mutex *__guard __attribute__((cleanup(guard_release))) = guard_take
struct mipi_dsi_host { int unused; };
struct mipi_dsi_msg { int unused; };
/* A wrapper that is never mapped: each read records its offset. */
static char wrapper;
static unsigned int top_reads, top_max;
static u32 readl(const void *p)
{
	size_t off = (const char *)p - &wrapper;

	if (off >= ADP_MIPI_TOP_OFFSET) {
		top_reads++;
		if (off > top_max)
			top_max = off;
	}
	return 0;
}
struct adp_mipi_drv_private {
	struct mipi_dsi_host dsi;
	struct mutex transfer_lock;
	struct task_struct *frame_owner;
	void __iomem *mipi;
	resource_size_t mipi_size;
	u32 saved_dsi[ARRAY_SIZE(adp_mipi_save_offs)];
	u32 saved_top[ADP_MIPI_TOP_WORDS];
	unsigned int top_words;
	bool has_saved_state;
};
static struct adp_mipi_drv_private *mipi_to_adp(struct mipi_dsi_host *host)
{
	return container_of(host, struct adp_mipi_drv_private, dsi);
}
static unsigned int sends, locked_sends;
static ssize_t adp_dsi_host_send(struct adp_mipi_drv_private *adp, const struct mipi_dsi_msg *msg)
{
	sends++;
	if (adp->transfer_lock.held && adp->transfer_lock.holder == current)
		locked_sends++;
	return 1;
}
struct adp_drv_private { void *summit; bool dcs_after_power_loss; };
static int reinits, reinit_result;
static int adp_reinit_video_mode(struct adp_drv_private *adp)
{
	reinits++;
	return reinit_result;
}
/* ACTUAL_FUNCTIONS */
#define CHECK(x) do { \
	if (!(x)) { printf("FAIL line %d: %s\n", __LINE__, #x); return 1; } \
} while (0)
static unsigned int top_words_len(bool has, unsigned int len, u32 size)
{
	struct device_node np = { .has_size = has, .len = len, .size = size };
	struct device dev = { .of_node = &np };
	struct adp_mipi_drv_private adp = { .top_words = 99 };

	adp_mipi_parse_top_size(&dev, &adp);
	return adp.top_words;
}
#define top_words(has, size) top_words_len(has, 4, size)
static bool saves(unsigned int words, unsigned int *reads)
{
	struct adp_mipi_drv_private adp = {
		.mipi = &wrapper, .mipi_size = 0x100000, .top_words = words,
	};

	top_reads = top_max = 0;
	adp_mipi_save_boot_state(&adp);
	*reads = top_reads;
	return adp.has_saved_state;
}
int main(void)
{
	struct adp_drv_private pipe = { .summit = &pipe };
	struct adp_mipi_drv_private link = {};
	struct mipi_dsi_msg m = {};
	unsigned int reads, taken;

	/* Outside a frame each message takes the link's lock for itself. */
	current = &task_a;
	CHECK(adp_dsi_host_transfer(&link.dsi, &m) == 1 && locked_sends == 1);
	CHECK(link.transfer_lock.taken == 1 && !link.transfer_lock.held);
	/* A frame holds it; the frame's own writes go through under it, without taking it again. */
	adp_mipi_frame_begin(&link.dsi);
	CHECK(link.transfer_lock.held && link.transfer_lock.holder == &task_a);
	CHECK(adp_dsi_host_transfer(&link.dsi, &m) == 1 && locked_sends == 2);
	CHECK(adp_dsi_host_transfer(&link.dsi, &m) == 1 && locked_sends == 3);
	CHECK(link.transfer_lock.self_deadlocks == 0 && link.transfer_lock.held);
	/* Anyone else's message, a brightness write, waits for the frame's end. */
	current = &task_b;
	adp_dsi_host_transfer(&link.dsi, &m);
	CHECK(link.transfer_lock.waits == 1);
	current = &task_a;
	adp_mipi_frame_end(&link.dsi);
	CHECK(!link.transfer_lock.held && link.frame_owner == NULL);
	/* After it, the sender's own messages take the lock again. */
	taken = link.transfer_lock.taken;
	CHECK(adp_dsi_host_transfer(&link.dsi, &m) == 1 && link.transfer_lock.taken == taken + 1);
	CHECK(sends == 5 && locked_sends == 4);

	/* No property: the 24 words. J493's 0x5c: 23. Sizes that cover the PLL control word. */
	CHECK(top_words(false, 0) == ADP_MIPI_TOP_WORDS && warns == 0);
	CHECK(top_words(true, 0x5c) == 23);
	CHECK(top_words(true, 0x60) == 24);
	CHECK(top_words(true, 0x58) == 22 && warns == 0);
	/* Too short for the PLL control word, too long, or not whole words: nothing saved. */
	CHECK(top_words(true, 0x54) == 0 && warns == 1);
	CHECK(top_words(true, 0x64) == 0 && warns == 2);
	CHECK(top_words(true, 0x5a) == 0 && warns == 3);
	CHECK(!strcmp(msg, "invalid apple,mipi-top-size 0x5a: no restore after a power loss\n"));
	/* There but not exactly one u32: nothing saved either, not the 24 words. */
	CHECK(top_words_len(true, 0, 0x5c) == 0 && warns == 4);
	CHECK(top_words_len(true, 2, 0x5c) == 0 && warns == 5);
	CHECK(top_words_len(true, 8, 0x5c) == 0 && warns == 6);
	CHECK(top_words_len(true, 5, 0x5c) == 0 && warns == 7);

	/* The save reads exactly the wrapper's words, and with none it saves nothing. */
	CHECK(saves(23, &reads) && reads == 23 && top_max == ADP_MIPI_TOP_OFFSET + 22 * 4);
	CHECK(saves(24, &reads) && reads == 24 && top_max == ADP_MIPI_TOP_OFFSET + 23 * 4);
	CHECK(!saves(0, &reads) && reads == 0);

	/* Without the property: the re-init runs, and its result decides. */
	reinit_result = 0;
	CHECK(adp_restore_video_mode(&pipe) && reinits == 1);
	reinit_result = -ENODEV;
	CHECK(!adp_restore_video_mode(&pipe) && reinits == 2);
	/* With it: DCS frames, and the re-init never runs, even where it would read back right. */
	pipe.dcs_after_power_loss = true;
	reinit_result = 0;
	CHECK(!adp_restore_video_mode(&pipe) && reinits == 2);
	/* No panel to send frames to: no re-init either way. */
	pipe.summit = NULL;
	pipe.dcs_after_power_loss = false;
	CHECK(!adp_restore_video_mode(&pipe) && reinits == 2);
	return 0;
}
'''

with tempfile.TemporaryDirectory(prefix="adp-power-loss-") as tmp:
    c, exe = Path(tmp) / "test.c", Path(tmp) / "test"
    c.write_text(fixture.replace("/* DEFINES */", defines).replace("/* ACTUAL_FUNCTIONS */", actual))
    subprocess.run(["cc", "-std=gnu11", "-Wall", "-Werror", str(c), "-o", str(exe)], check=True)
    sys.stdout.flush()
    rc = subprocess.run([str(exe)]).returncode
    if rc < 0:
        print(f"Assertion failed: the test died of signal {-rc}")
    if rc:
        failed = True
sys.exit(1 if failed else 0)
