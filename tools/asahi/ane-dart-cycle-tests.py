#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Replay the ANE power cycle with DARTs that lose every stream on a system reset."""
import argparse
import os
from pathlib import Path
import shlex
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[2]
BACKEND = ROOT / "drivers/accel/ane/ane_h16_backend.c"

MOCK = r"""
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#define ARRAY_SIZE(x) (sizeof(x) / sizeof((x)[0]))
#define dev_err(...) ((void)0)
#define MEMREMAP_WB 0
#define memremap(phys, size, mode) (memory)
#define memunmap(address) ((void)(address))

struct soc { bool sys_parent, dart_reattach; size_t preload_size[2]; };
struct transport { void (*write_barrier)(void *ctx); };
struct ane_h16_boot { struct soc *soc; struct transport *transport_ops; void *ctx; };
struct device { unsigned int streams[16], saved[16]; };
struct ane_h16_device {
	struct ane_h16_boot boot;
	struct { bool added; unsigned int offs; } genpd[5];
	struct { void *cpu; size_t size; } heap_tail;
	unsigned long preload_phys[2];
	unsigned int powered, rtk, tx_read, tx_write;
	bool engine_on, sys_on, attached, rtk_failed, mode_stopped;
	void *pristine_data, *dev, *domain;
	struct device *dart[3];
};
static struct device controllers[3];
static unsigned int original[3][16];
static unsigned char source[16], memory[16];
static unsigned int saves, restores, cycles, attaches, released;
static bool powered;
enum failure { NONE, SAVE, POWER_DOWN, CHILD, CYCLE, POWER, RESTORE, ATTACH };
static enum failure fault;

static void barrier(void *ctx) { (void)ctx; }

static int apple_dart_state_save(struct device *d)
{
	assert(powered);
	saves++;
	if (fault == SAVE && d == &controllers[1])
		return -EIO;
	memcpy(d->saved, d->streams, sizeof(d->saved));
	return 0;
}

static int apple_dart_state_restore(struct device *d)
{
	assert(powered && cycles == 1);
	restores++;
	if (fault == RESTORE && d == &controllers[1])
		return -EIO;
	memcpy(d->streams, d->saved, sizeof(d->streams));
	return 0;
}

static int ane_h16_power_down(struct ane_h16_device *h)
{
	if (fault == POWER_DOWN)
		return -EBUSY;
	for (unsigned int i = 1; i < h->powered; i++)
		if (i != 2 || fault != CHILD)
			h->genpd[i].offs++;
	powered = false;
	return 0;
}

static int ane_h16_sys_cycle(struct ane_h16_device *h)
{
	assert(!powered);
	cycles++;
	for (unsigned int i = 0; i < ARRAY_SIZE(h->dart); i++)
		memset(h->dart[i]->streams, 0, sizeof(h->dart[i]->streams));
	return fault == CYCLE ? -EBUSY : 0;
}

static int ane_h16_power_up(struct ane_h16_device *h)
{
	(void)h;
	powered = fault != POWER;
	return powered ? 0 : -EPERM;
}

static void iommu_detach_device(void *domain, void *dev)
{
	assert(powered && domain && dev);
}

static int iommu_attach_device(void *domain, void *dev)
{
	assert(powered && domain && dev);
	attaches++;
	if (fault == ATTACH)
		return -EIO;
	/* The device tree assigns only SID0 to the ANE. */
	for (unsigned int i = 0; i < ARRAY_SIZE(controllers); i++)
		controllers[i].streams[0] = original[i][0];
	return 0;
}

static int ane_h16_dapf(struct ane_h16_boot *b, bool program)
{
	assert(b && program && powered);
	for (unsigned int i = 0; i < ARRAY_SIZE(controllers); i++)
		assert(!memcmp(controllers[i].streams, original[i], sizeof(original[i])));
	return 0;
}

static int ane_h16_rvbar_ready(struct ane_h16_device *h)
{
	assert(h->attached && powered);
	released++;
	return 0;
}
"""

CASES = r"""
static void run(bool verify, bool legacy, bool attached, enum failure error,
		int expected, unsigned int saved, unsigned int reset, unsigned int restored)
{
	struct soc soc = { .dart_reattach = legacy, .preload_size = { 16, 16 } };
	struct transport ops = { barrier };
	struct ane_h16_device h = {
		.boot = { &soc, &ops, NULL }, .powered = 5, .engine_on = true,
		.attached = attached, .domain = &ops, .dev = &soc, .pristine_data = source,
	};

	powered = true;
	fault = error;
	attaches = saves = cycles = restores = released = 0;
	memset(controllers, 0, sizeof(controllers));
	for (unsigned int i = 0; i < h.powered; i++)
		h.genpd[i].added = true;
	for (unsigned int i = 0; i < ARRAY_SIZE(controllers); i++) {
		h.dart[i] = &controllers[i];
		for (unsigned int j = 0; j < ARRAY_SIZE(original[i]); j++)
			original[i][j] = controllers[i].streams[j] = 1 + 16 * i + j;
	}
	assert(ane_h16_power_cycle(&h, verify) == expected);
	assert(saves == saved && cycles == reset && restores == restored);
	assert(released == !expected);
	if (error == ATTACH)
		assert(!h.attached);
	if (!expected)
		assert(attaches == legacy);
}

int main(void)
{
	run(true, false, true, NONE, 0, 3, 1, 3);
	run(false, false, true, NONE, 0, 0, 0, 0);
	run(false, true, true, NONE, 0, 0, 0, 0);
	run(true, true, true, NONE, 0, 3, 1, 3);
	run(true, false, true, SAVE, -EIO, 2, 0, 0);
	run(true, false, true, POWER_DOWN, -EBUSY, 3, 0, 0);
	run(true, false, true, CHILD, -EIO, 3, 0, 0);
	run(true, false, true, CYCLE, -EBUSY, 3, 1, 3);
	run(true, false, true, POWER, -EPERM, 3, 1, 0);
	run(true, false, true, RESTORE, -EIO, 3, 1, 3);
	run(true, true, true, ATTACH, -EIO, 3, 1, 3);
	run(true, false, false, NONE, -ENODEV, 0, 0, 0);
	puts("PASS: ANE direct domain reset preserves all three DARTs and refuses unsafe boots");
}
"""


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mutation", choices=("skip-last", "ignore-error", "skip-restore", "ignore-cycle"))
    mutation = parser.parse_args().mutation
    src = BACKEND.read_text()
    begin = src.index("static int ane_h16_save_darts(")
    end = src.index("\n}", src.index("static int ane_h16_power_cycle(", begin)) + 2
    unit = src[begin:end]
    if mutation:
        old, new = {
            "skip-last": ("ret = apple_dart_state_restore", "if (i == 2) break;\n\t\t\tret = apple_dart_state_restore"),
            "ignore-error": ("if (error)\n\t\t\treturn error;", "(void)error;"),
            "skip-restore": ("if (sys_cycled) {", "if (!sys_cycled) {"),
            "ignore-cycle": ("if (ret || cycle_error)", "if (ret)"),
        }[mutation]
        assert unit.count(old) == 1
        unit = unit.replace(old, new)
    with tempfile.TemporaryDirectory() as tmp:
        host = Path(tmp) / "cycle.c"
        exe = host.with_suffix("")
        host.write_text(MOCK + unit + CASES)
        subprocess.run(shlex.split(os.environ.get("CC", "cc")) +
                       ["-std=gnu11", "-Wall", "-Wextra", "-Werror", "-fsanitize=address,undefined",
                        str(host), "-o", str(exe)], check=True)
        os.execv(exe, [str(exe)])


if __name__ == "__main__":
    main()
