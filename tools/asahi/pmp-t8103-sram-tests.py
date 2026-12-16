#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Verify T8103 PMPv1 PMS SRAM range resolution, backup, and restore."""

import argparse
import os
import re
import resource
import subprocess
import tempfile
from pathlib import Path

SOURCE = Path(__file__).resolve().parents[2] / "drivers/soc/apple/pmp-t8103.c"

HARNESS = r"""
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef uint32_t u32;
typedef uint64_t u64;
#define __iomem
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))

/* DEFINES */

struct device {
	bool has_sram_keep;
	int sram_keep_count;
	u32 sram_keep[4];
	int sram_keep_err;
	unsigned int errors;
};

struct t8103_pmp {
	struct device *dev;
	void __iomem *sram;
	u32 *sram_buf;
	u32 sram_off;
	unsigned int sram_words;
	bool sram_saved;
};

static u32 sram_mem[PMP_SRAM_SIZE / sizeof(u32)];
static u32 ro_end_bytes;
static u32 stuck_word_off = UINT32_MAX;
static unsigned int ro_writes;
static unsigned int rw_writes;

static int dev_err_probe(struct device *dev, int err, const char *fmt, ...)
{
	(void)fmt;
	dev->errors++;
	return err;
}

static bool device_property_present(const struct device *dev, const char *prop)
{
	assert(!strcmp(prop, "apple,sram-keep"));
	return dev->has_sram_keep;
}

static int device_property_count_u32(const struct device *dev, const char *prop)
{
	assert(!strcmp(prop, "apple,sram-keep"));
	if (dev->sram_keep_err)
		return dev->sram_keep_err;
	return dev->sram_keep_count;
}

static int device_property_read_u32_array(const struct device *dev,
					  const char *prop, u32 *val, size_t nval)
{
	assert(!strcmp(prop, "apple,sram-keep"));
	if (dev->sram_keep_err)
		return dev->sram_keep_err;
	assert(nval <= ARRAY_SIZE(dev->sram_keep));
	memcpy(val, dev->sram_keep, nval * sizeof(u32));
	return 0;
}

static u32 readl_relaxed(const void *addr)
{
	uintptr_t off = (const uint8_t *)addr - (const uint8_t *)sram_mem;

	assert(off < PMP_SRAM_SIZE && (off & 3U) == 0);
	return sram_mem[off / sizeof(u32)];
}

static void writel_relaxed(u32 val, void *addr)
{
	uintptr_t off = (uint8_t *)addr - (uint8_t *)sram_mem;

	assert(off < PMP_SRAM_SIZE && (off & 3U) == 0);
	if (off < ro_end_bytes) {
		ro_writes++;
		return;
	}
	rw_writes++;
	if (off == stuck_word_off)
		return;
	sram_mem[off / sizeof(u32)] = val;
}

/* FUNCTIONS */

static void seed_sram(u32 data_off)
{
	unsigned int k;

	ro_end_bytes = data_off;
	stuck_word_off = UINT32_MAX;
	ro_writes = 0;
	rw_writes = 0;

	for (k = 0; k < ARRAY_SIZE(sram_mem); k++)
		sram_mem[k] = 0x10000000U + k * 0x101U;

	/* RTKit header: 0x234=__DATA offset, 0x23c..0x244=__DATA cold phys addr. */
	sram_mem[PMP_SRAM_HDR_DATA_START / 4] = data_off;
	sram_mem[(PMP_SRAM_HDR_DATA_START + 4) / 4] = 0;
	sram_mem[0x23c / 4] = 0x3b500000U + data_off;
	sram_mem[0x240 / 4] = 0x00000002U;
}

static void simulate_deep_sleep_wake(u32 data_off)
{
	unsigned int k;

	/*
	 * S2R boot object reloads clean __TEXT (0..data_off) with 0x23c..0x244
	 * cleared and locks __TEXT read-only; writable __DATA loses power.
	 */
	sram_mem[0x23c / 4] = 0;
	sram_mem[0x240 / 4] = 0;
	for (k = data_off / sizeof(u32); k < ARRAY_SIZE(sram_mem); k++)
		sram_mem[k] ^= 0x5a5a0101U;
}

static void test_fw_layout(u32 data_off, unsigned int cycles)
{
	struct device dev = {};
	struct t8103_pmp p = { .dev = &dev, .sram = sram_mem };
	u32 off = 0, size = 0;
	u32 *expected;
	unsigned int c, k;
	int ret;

	seed_sram(data_off);
	ret = t8103_pmp_resolve_sram_range(&dev, p.sram, PMP_SRAM_SIZE, &off, &size);
	assert(ret == 0);
	assert(off == data_off);
	assert(size == PMP_SRAM_SIZE - data_off);

	p.sram_off = off;
	p.sram_words = size / sizeof(u32);
	p.sram_buf = calloc(p.sram_words, sizeof(u32));
	expected = calloc(p.sram_words, sizeof(u32));
	assert(p.sram_buf && expected);

	for (c = 0; c < cycles; c++) {
		/* Mutate a few __DATA words between sleeps to ensure fresh backup. */
		sram_mem[data_off / 4] = 0xbeef0000U + c;
		sram_mem[(PMP_SRAM_SIZE - 4) / 4] = 0xcafe0000U + c;
		memcpy(expected, &sram_mem[data_off / 4], size);

		t8103_pmp_sram_save(&p);
		assert(p.sram_saved);
		simulate_deep_sleep_wake(data_off);

		ro_writes = 0;
		rw_writes = 0;
		ret = t8103_pmp_sram_restore(&p);
		assert(ret == 0);
		assert(ro_writes == 0);
		assert(rw_writes == p.sram_words);
		assert(sram_mem[0x23c / 4] == 0 && sram_mem[0x240 / 4] == 0);
		for (k = 0; k < p.sram_words; k++)
			assert(sram_mem[data_off / 4 + k] == expected[k]);
	}

	/* If SRAM did not lose contents, restore skips writes cleanly. */
	ro_writes = 0;
	rw_writes = 0;
	assert(t8103_pmp_sram_restore(&p) == 0);
	assert(ro_writes == 0 && rw_writes == 0);

	/* A stuck writable word inside __DATA must still be caught as -EIO. */
	simulate_deep_sleep_wake(data_off);
	stuck_word_off = data_off + 0x1000U;
	assert(t8103_pmp_sram_restore(&p) == -EIO);
	stuck_word_off = UINT32_MAX;

	free(expected);
	free(p.sram_buf);
}

static void test_sram_keep_dt(void)
{
	struct device dev = {
		.has_sram_keep = true,
		.sram_keep_count = 2,
		.sram_keep = { 0x2c000U, 0x30000U },
	};
	struct t8103_pmp p = { .dev = &dev, .sram = sram_mem };
	u32 off = 0, size = 0;
	u32 tail_marker;

	seed_sram(0x2f000U);
	ro_end_bytes = 0x2c000U;
	assert(t8103_pmp_resolve_sram_range(&dev, p.sram, PMP_SRAM_SIZE, &off, &size) == 0);
	assert(off == 0x2c000U && size == 0x30000U);

	p.sram_off = off;
	p.sram_words = size / sizeof(u32);
	p.sram_buf = calloc(p.sram_words, sizeof(u32));
	assert(p.sram_buf);

	t8103_pmp_sram_save(&p);
	simulate_deep_sleep_wake(0x2c000U);
	tail_marker = sram_mem[0x5c000 / 4];
	ro_writes = 0;
	rw_writes = 0;
	assert(t8103_pmp_sram_restore(&p) == 0);
	assert(ro_writes == 0 && rw_writes == p.sram_words);
	/* Words beyond apple,sram-keep must not be overwritten. */
	assert(sram_mem[0x5c000 / 4] == tail_marker);
	free(p.sram_buf);

	/* Invalid apple,sram-keep shapes must return -EINVAL. */
	struct {
		int count;
		u32 off;
		u32 size;
	} bad_dt[] = {
		{ 1, 0x2c000U, 0x30000U },
		{ 3, 0x2c000U, 0x30000U },
		{ 2, 0x2c000U, 0U },
		{ 2, 0x2c002U, 0x1000U },
		{ 2, 0x2c000U, 0x1002U },
		{ 2, PMP_SRAM_SIZE, 0x1000U },
		{ 2, 0x70000U, 0x20000U },
		{ 2, 0xfffff000U, 0x2000U },
	};
	for (unsigned int i = 0; i < ARRAY_SIZE(bad_dt); i++) {
		struct device bdev = {
			.has_sram_keep = true,
			.sram_keep_count = bad_dt[i].count,
			.sram_keep = { bad_dt[i].off, bad_dt[i].size },
		};

		assert(t8103_pmp_resolve_sram_range(&bdev, sram_mem, PMP_SRAM_SIZE,
						    &off, &size) == -EINVAL);
		assert(bdev.errors == 1);
	}
}

static void test_bad_headers(void)
{
	u32 off = 0, size = 0;
	struct {
		u32 lo;
		u32 hi;
	} bad_hdr[] = {
		{ 0x00000000U, 0x00000000U },
		{ 0x0002c800U, 0x00000000U },
		{ 0x0002c004U, 0x00000000U },
		{ PMP_SRAM_SIZE, 0x00000000U },
		{ 0x00090000U, 0x00000000U },
		{ 0x0002c000U, 0x00000001U },
		{ 0x00000000U, 0x00000001U },
	};

	for (unsigned int i = 0; i < ARRAY_SIZE(bad_hdr); i++) {
		struct device dev = {};

		seed_sram(0x2c000U);
		sram_mem[PMP_SRAM_HDR_DATA_START / 4] = bad_hdr[i].lo;
		sram_mem[(PMP_SRAM_HDR_DATA_START + 4) / 4] = bad_hdr[i].hi;
		assert(t8103_pmp_resolve_sram_range(&dev, sram_mem, PMP_SRAM_SIZE,
						    &off, &size) == -EINVAL);
		assert(dev.errors == 1);
	}
}

int main(void)
{
	test_fw_layout(0x2c000U, 3);
	test_fw_layout(0x2f000U, 3);
	test_sram_keep_dt();
	test_bad_headers();
	puts("T8103 PMP SRAM tests: 13.5 (0x2c000), 27.2 (0x2f000), apple,sram-keep, invalid headers, and EIO check passed");
	return 0;
}
"""


def extract_function(source: str, signature_prefix: str) -> str:
    start = source.index(signature_prefix)
    end = source.index("\n}\n", start) + 3
    return source[start:end]


def apply_mutation(funcs: str, mutation: str) -> str:
    if mutation == "fixed-2f000":
        old = (
            "data_off = readl_relaxed(sram + PMP_SRAM_HDR_DATA_START) |\n"
            "\t\t   ((u64)readl_relaxed(sram + PMP_SRAM_HDR_DATA_START + sizeof(u32)) << 32);"
        )
        new = "(void)sram; data_off = 0x2f000U;"
    elif mutation == "include-text":
        old = "void __iomem *sram_data = p->sram + p->sram_off;"
        new = "void __iomem *sram_data = p->sram;"
    elif mutation == "drop-verify":
        old = "return t8103_pmp_sram_count_diffs(sram, buf, words);"
        new = "return 0;"
    elif mutation == "ignore-sram-keep":
        old = 'if (device_property_present(dev, "apple,sram-keep")) {'
        new = 'if (0 && device_property_present(dev, "apple,sram-keep")) {'
    elif mutation == "drop-hi-check":
        old = "((u64)readl_relaxed(sram + PMP_SRAM_HDR_DATA_START + sizeof(u32)) << 32);"
        new = "0ULL;"
    else:
        raise SystemExit(f"unknown mutation: {mutation}")
    mutated = funcs.replace(old, new)
    if mutated == funcs:
        raise SystemExit(f"mutation {mutation} had no effect")
    return mutated


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--mutation", default=None)
    args = parser.parse_args()

    source = SOURCE.read_text()
    defines = re.findall(r"^#define PMP_SRAM_(?:SIZE|HDR_DATA_START|DATA_PAGE_MASK)\s+[^\n]+",
                         source, re.M)
    assert len(defines) == 3, f"expected 3 PMP_SRAM_* defines, got {defines}"

    funcs = "\n".join([
        extract_function(source, "static int t8103_pmp_sram_range_validate("),
        extract_function(source, "static int t8103_pmp_resolve_sram_range("),
        extract_function(source, "static unsigned int t8103_pmp_sram_count_diffs("),
        extract_function(source, "static unsigned int t8103_pmp_sram_restore_range("),
        extract_function(source, "static void t8103_pmp_sram_save("),
        extract_function(source, "static int t8103_pmp_sram_restore("),
    ])

    if args.mutation:
        funcs = apply_mutation(funcs, args.mutation)

    code = HARNESS.replace("/* DEFINES */", "\n".join(defines))
    code = code.replace("/* FUNCTIONS */", funcs)

    resource.setrlimit(resource.RLIMIT_CORE, (0, 0))
    with tempfile.TemporaryDirectory(prefix="pmp-t8103-sram-") as outdir:
        cfile = Path(outdir) / "pmp_sram_test.c"
        binary = Path(outdir) / "pmp_sram_test"
        cfile.write_text(code)
        subprocess.run(
            [os.environ.get("CC", "cc"), "-std=gnu11", "-Wall", "-Wextra",
             "-Werror", str(cfile), "-o", str(binary)],
            check=True,
        )
        res = subprocess.run([str(binary)])
        raise SystemExit(res.returncode)


if __name__ == "__main__":
    main()
