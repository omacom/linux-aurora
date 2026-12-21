#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""Host tests for AGX fabric (GFXCAXI2AF) sleep snapshot/restore in g17/fabric_sleep.h."""
import os
import shlex
import subprocess
from common import kernel_root, output_dir

ROOT = kernel_root()
OUT = output_dir()

SHIM = OUT / 'fabric-sleep-include' / 'linux'
SHIM.mkdir(parents=True, exist_ok=True)

(SHIM / 'types.h').write_text(
    '#pragma once\n'
    '#include <stdbool.h>\n'
    '#include <stddef.h>\n'
    '#include <stdint.h>\n'
    'typedef uint8_t u8;\n'
    'typedef uint16_t u16;\n'
    'typedef uint32_t u32;\n'
    'typedef uint64_t u64;\n'
)

(SHIM / 'kernel.h').write_text(
    '#pragma once\n'
    '#include <linux/types.h>\n'
    '#define ARRAY_SIZE(x) (sizeof(x) / sizeof((x)[0]))\n'
)

(SHIM / 'io.h').write_text(
    '#pragma once\n'
    '#include <linux/types.h>\n'
    '#define __iomem\n'
    'u32 fake_readl(const volatile void *addr);\n'
    'void fake_writel(u32 val, volatile void *addr);\n'
    '#define readl(addr) fake_readl(addr)\n'
    '#define writel(val, addr) fake_writel((val), (addr))\n'
)

HARNESS = r'''
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/types.h>

#include "drivers/gpu/drm/asahi/g17/fabric_sleep.h"

struct mmio_event {
	bool is_write;
	u16 off;
	u32 val;
};

static u8 fake_page[SGX_AGX_FABRIC_SIZE];
static struct mmio_event log_buf[256];
static size_t log_len;

static void reset_log(void)
{
	log_len = 0;
}

static void set_reg(u16 off, u32 val)
{
	assert(off + 4 <= SGX_AGX_FABRIC_SIZE && (off & 3) == 0);
	memcpy(fake_page + off, &val, sizeof(val));
}

static u32 get_reg(u16 off)
{
	u32 val;

	assert(off + 4 <= SGX_AGX_FABRIC_SIZE && (off & 3) == 0);
	memcpy(&val, fake_page + off, sizeof(val));
	return val;
}

u32 fake_readl(const volatile void *addr)
{
	ptrdiff_t off = (const u8 *)addr - fake_page;
	u32 val;

	assert(off >= 0 && off + 4 <= SGX_AGX_FABRIC_SIZE && (off & 3) == 0);
	val = get_reg((u16)off);
	assert(log_len < ARRAY_SIZE(log_buf));
	log_buf[log_len++] = (struct mmio_event){ false, (u16)off, val };
	return val;
}

void fake_writel(u32 val, volatile void *addr)
{
	ptrdiff_t off = (const u8 *)addr - fake_page;

	assert(off >= 0 && off + 4 <= SGX_AGX_FABRIC_SIZE && (off & 3) == 0);
	set_reg((u16)off, val);
	assert(log_len < ARRAY_SIZE(log_buf));
	log_buf[log_len++] = (struct mmio_event){ true, (u16)off, val };
}

static void load_t8122_cold_boot(void)
{
	static const struct { u16 off; u32 val; } cold[] = {
		{ 0x000, 0x00000211 }, { 0x034, 0x00050014 }, { 0x038, 0x000a003c },
		{ 0x104, 0x00000001 }, { 0x108, 0x00180031 },
		{ 0x200, 0x0000004c }, { 0x204, 0x001c000c }, { 0x208, 0x001c000c },
		{ 0x20c, 0x001c000c }, { 0x210, 0x001c000c },
		{ 0x240, 0x00000034 }, { 0x244, 0x00280004 }, { 0x248, 0x00280004 },
		{ 0x24c, 0x00280004 }, { 0x250, 0x00280004 }, { 0x254, 0x00000028 },
		{ 0x280, 0x0000004c }, { 0x284, 0x001c000c }, { 0x288, 0x001c000c },
		{ 0x28c, 0x001c000c }, { 0x290, 0x001c000c },
		{ 0x2c0, 0x00000034 }, { 0x2c4, 0x00280004 }, { 0x2c8, 0x00280004 },
		{ 0x2cc, 0x00280004 }, { 0x2d0, 0x00280004 }, { 0x2d4, 0x00000028 },
		{ 0x600, 0xc0310001 }, { 0xc00, 0x01ffffff },
	};
	size_t i;

	memset(fake_page, 0, sizeof(fake_page));
	for (i = 0; i < ARRAY_SIZE(cold); i++)
		set_reg(cold[i].off, cold[i].val);
}

static void simulate_t8122_deep_sleep_reset(void)
{
	static const struct { u16 off; u32 val; } reset[] = {
		{ 0x000, 0x00000011 }, { 0x034, 0x0000ffff }, { 0x038, 0x0000ffff },
		{ 0x104, 0x00000001 }, { 0x108, 0xffff0031 },
		{ 0x200, 0x00000034 }, { 0x204, 0x00130008 }, { 0x208, 0x00130008 },
		{ 0x20c, 0x00130008 }, { 0x210, 0x00130008 },
		{ 0x240, 0x0000002c }, { 0x244, 0x00200004 }, { 0x248, 0x00200004 },
		{ 0x24c, 0x00200004 }, { 0x250, 0x00200004 }, { 0x254, 0x00000020 },
		{ 0x280, 0x00000034 }, { 0x284, 0x00130008 }, { 0x288, 0x00130008 },
		{ 0x28c, 0x00130008 }, { 0x290, 0x00130008 },
		{ 0x2c0, 0x0000002c }, { 0x2c4, 0x00200004 }, { 0x2c8, 0x00200004 },
		{ 0x2cc, 0x00200004 }, { 0x2d0, 0x00200004 }, { 0x2d4, 0x00000020 },
		{ 0x600, 0x02000008 }, { 0xc00, 0x00000000 },
	};
	size_t i;

	for (i = 0; i < ARRAY_SIZE(reset); i++)
		set_reg(reset[i].off, reset[i].val);
}

int main(void)
{
	struct asahi_g16_fabric_snapshot snap = { 0 };
	size_t i, j, writes;
	bool saw_600 = false;
	u16 last_write_off = 0xffff;
	unsigned int restored;

	/* 1. Offset table invariants: aligned, in-bounds, unique, +0x600 present, +0x000 last. */
	assert(ARRAY_SIZE(asahi_g16_fabric_offs) == 29);
	for (i = 0; i < ARRAY_SIZE(asahi_g16_fabric_offs); i++) {
		u16 off = asahi_g16_fabric_offs[i];

		assert((off & 3) == 0);
		assert(off + 4 <= SGX_AGX_FABRIC_SIZE);
		if (off == 0x600)
			saw_600 = true;
		for (j = i + 1; j < ARRAY_SIZE(asahi_g16_fabric_offs); j++)
			assert(off != asahi_g16_fabric_offs[j]);
	}
	assert(saw_600);
	assert(asahi_g16_fabric_offs[ARRAY_SIZE(asahi_g16_fabric_offs) - 1] == 0x000);

	/* 2. Uninitialized snapshot is a strict no-op (zero MMIO reads/writes). */
	load_t8122_cold_boot();
	reset_log();
	restored = asahi_g16_fabric_snapshot_restore(&snap, fake_page);
	assert(restored == 0);
	assert(log_len == 0);

	/* 3. Capture reads every table word once and marks snapshot valid. */
	reset_log();
	asahi_g16_fabric_snapshot_capture(&snap, fake_page);
	assert(snap.valid);
	assert(log_len == ARRAY_SIZE(asahi_g16_fabric_offs));
	for (i = 0; i < log_len; i++)
		assert(!log_buf[i].is_write);

	/* 4. Unchanged registers (s2idle / refused sleep) produce zero writes. */
	reset_log();
	restored = asahi_g16_fabric_snapshot_restore(&snap, fake_page);
	assert(restored == 0);
	for (i = 0; i < log_len; i++)
		assert(!log_buf[i].is_write);

	/* 5. Simulated T8122 committed deep-sleep reset restores exact 28 changed words, +0x000 last. */
	simulate_t8122_deep_sleep_reset();
	reset_log();
	restored = asahi_g16_fabric_snapshot_restore(&snap, fake_page);
	assert(restored == 28);
	writes = 0;
	for (i = 0; i < log_len; i++) {
		if (log_buf[i].is_write) {
			assert(log_buf[i].off != 0x104);
			last_write_off = log_buf[i].off;
			writes++;
		}
	}
	assert(writes == 28);
	assert(last_write_off == 0x000);
	/* Final completion barrier read targets +0x000 after the final write. */
	assert(!log_buf[log_len - 1].is_write);
	assert(log_buf[log_len - 1].off == 0x000);
	assert(get_reg(0x600) == 0xc0310001);
	assert(get_reg(0x000) == 0x00000211);
	assert(get_reg(0x034) == 0x00050014);
	assert(get_reg(0x038) == 0x000a003c);
	assert(get_reg(0x108) == 0x00180031);
	assert(get_reg(0xc00) == 0x01ffffff);
	assert(get_reg(0x200) == 0x0000004c);
	assert(get_reg(0x2d4) == 0x00000028);

	/* 6. Immediate second restore is idempotent (zero writes). */
	reset_log();
	assert(asahi_g16_fabric_snapshot_restore(&snap, fake_page) == 0);
	for (i = 0; i < log_len; i++)
		assert(!log_buf[i].is_write);

	/* 7. Repeated deep sleep restores all 28 again from the preserved golden snapshot. */
	simulate_t8122_deep_sleep_reset();
	reset_log();
	assert(asahi_g16_fabric_snapshot_restore(&snap, fake_page) == 28);
	assert(get_reg(0x600) == 0xc0310001);
	assert(get_reg(0x000) == 0x00000211);

	/* 8. Partial reset (only +0x104 and +0x600) writes strictly those two words. */
	set_reg(0x104, 0x00000000);
	set_reg(0x600, 0x02000008);
	reset_log();
	assert(asahi_g16_fabric_snapshot_restore(&snap, fake_page) == 2);
	writes = 0;
	for (i = 0; i < log_len; i++) {
		if (log_buf[i].is_write) {
			assert(log_buf[i].off == 0x104 || log_buf[i].off == 0x600);
			writes++;
		}
	}
	assert(writes == 2);
	assert(get_reg(0x104) == 0x00000001);
	assert(get_reg(0x600) == 0xc0310001);

	puts("8 g17/fabric_sleep AGX fabric save/restore cases pass");
	return 0;
}
'''

src = OUT / 'check-agx-fabric-sleep.c'
binary = OUT / 'check-agx-fabric-sleep'
src.write_text(HARNESS)

cmd = shlex.split(os.environ.get('CC', 'cc'))
cmd += [
    '-std=gnu11', '-O2', '-Wall', '-Wextra', '-Werror',
    '-I', str(SHIM.parent),
    '-I', str(ROOT),
    str(src), '-o', str(binary),
]
subprocess.run(cmd, check=True)
subprocess.run([str(binary)], check=True)
