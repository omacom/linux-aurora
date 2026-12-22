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

typedef uint8_t u8;
typedef uint32_t u32;
typedef uint64_t u64;
#define __iomem
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define U64_MAX UINT64_MAX
#define READ_ONCE(x) (x)
#define WRITE_ONCE(x, v) ((x) = (v))
#define BIT(n) (1U << (n))

/* DEFINES */

struct completion {
	unsigned int done;
};

struct apple_rtkit {
	bool running;
	bool rx_held;
	bool polled;
	int send_err_at;
	int send_err;
	int poll_err_at;
	int poll_err;
	int poll_return;
	int exchange_err_at;
	int exchange_err;
	int sleep_return_err;
	bool crash_on_flush;
	bool tx_full;
	bool tx_stuck;
	bool polled_echoes;
	int polled_echo_err;
	unsigned int room_polls;
	unsigned int hold_calls;
	unsigned int flush_calls;
	unsigned int resume_rx_calls;
	unsigned int polled_begin_calls;
	unsigned int polled_end_calls;
	unsigned int send_calls;
	unsigned int poll_calls;
	unsigned int exchange_calls;
	unsigned int sleep_return_calls;
	struct t8103_pmp *owner;
};

struct device {
	void *drvdata;
	bool has_sram_keep;
	int sram_keep_count;
	u32 sram_keep[4];
	int sram_keep_err;
	unsigned int errors;
};

struct t8103_pmp {
	struct device *dev;
	void __iomem *asc;
	void __iomem *sram;
	struct apple_rtkit *rtk;
	u32 *sram_buf;
	u32 sram_off;
	unsigned int sram_words;
	bool sram_saved;
	struct completion ready;
	struct completion reply;
	int error;
	bool sleep_registered;
	bool rx_held;
};

static u32 asc_regs[0x20];
static bool pm_suspend_fw = true;
static bool pm_resume_fw = true;
static bool sleep_ready;
static bool sleep_stopped;
static unsigned int coproc_crashed_calls;
static int awake_queries_err;
static unsigned int awake_queries_calls;

static void *dev_get_drvdata(const struct device *dev)
{
	return dev->drvdata;
}

static void dev_err(struct device *dev, const char *fmt, ...)
{
	(void)fmt;
	dev->errors++;
}

static void complete(struct completion *c)
{
	c->done++;
}

static bool pm_suspend_via_firmware(void)
{
	return pm_suspend_fw;
}

static bool pm_resume_via_firmware(void)
{
	return pm_resume_fw;
}

static void apple_sleep_coproc_crashed(struct device *dev)
{
	(void)dev;
	coproc_crashed_calls++;
}

static void apple_sleep_coproc_set_ready(struct device *dev, bool ready)
{
	(void)dev;
	sleep_ready = ready;
	sleep_stopped = false;
}

static bool apple_sleep_coproc_stopped(struct device *dev)
{
	(void)dev;
	return sleep_stopped;
}

static bool apple_rtkit_is_running(struct apple_rtkit *rtk)
{
	return rtk->running;
}

static void t8103_pmp_crashed(void *cookie, const void *crashlog, size_t len);

static void apple_rtkit_hold_rx(struct apple_rtkit *rtk)
{
	rtk->hold_calls++;
	rtk->rx_held = true;
}

static void apple_rtkit_flush_rx(struct apple_rtkit *rtk)
{
	rtk->flush_calls++;
	if (rtk->crash_on_flush) {
		rtk->crash_on_flush = false;
		rtk->running = false;
		t8103_pmp_crashed(rtk->owner, NULL, 16);
	}
}

static void apple_rtkit_resume_rx(struct apple_rtkit *rtk)
{
	rtk->resume_rx_calls++;
	rtk->rx_held = false;
}

static void apple_rtkit_polled_begin(struct apple_rtkit *rtk)
{
	assert(!rtk->polled);
	rtk->polled = true;
	rtk->polled_begin_calls++;
}

static void apple_rtkit_polled_end(struct apple_rtkit *rtk)
{
	assert(rtk->polled);
	rtk->polled = false;
	rtk->polled_end_calls++;
}

static int apple_rtkit_polled_exchange(struct apple_rtkit *rtk, u8 ep, u64 msg,
				       u64 mask, u64 want)
{
	(void)ep; (void)msg; (void)mask; (void)want;
	assert(rtk->polled);
	rtk->exchange_calls++;
	if (rtk->exchange_err_at &&
	    (int)rtk->exchange_calls == rtk->exchange_err_at)
		return rtk->exchange_err;
	return 0;
}

static int apple_rtkit_send_message(struct apple_rtkit *rtk, u8 ep, u64 msg,
				    struct completion *c, bool atomic)
{
	(void)ep; (void)msg; (void)c;
	assert(atomic && rtk->polled);
	/* The atomic mailbox sender only waits for TX, it cannot drain RX. */
	if (rtk->tx_full)
		return -ETIMEDOUT;
	rtk->send_calls++;
	if (rtk->send_err_at && (int)rtk->send_calls == rtk->send_err_at)
		return rtk->send_err;
	return 0;
}

static int apple_rtkit_poll(struct apple_rtkit *rtk)
{
	assert(rtk->polled);
	rtk->poll_calls++;
	if (rtk->poll_err_at && (int)rtk->poll_calls == rtk->poll_err_at)
		return rtk->poll_err;
	return rtk->poll_return;
}

#define kfifo_is_empty(fifo) (!*(fifo))
#define udelay(us) ((void)(us))

static bool apple_rtkit_polled_ready(struct apple_rtkit *rtk)
{
	return !rtk->tx_full;
}

static void apple_rtkit_polled_step(struct apple_rtkit *rtk)
{
	assert(rtk->polled);
	rtk->room_polls++;
	if (!rtk->tx_stuck) {
		rtk->tx_full = false;
		rtk->polled_echoes = false;
	}
}

static int apple_rtkit_sleep_return(struct apple_rtkit *rtk, void __iomem *ctl)
{
	(void)ctl;
	rtk->sleep_return_calls++;
	return rtk->sleep_return_err;
}

static int t8103_pmp_awake_queries(struct t8103_pmp *p)
{
	(void)p;
	awake_queries_calls++;
	return awake_queries_err;
}

static u32 readl(const void __iomem *addr)
{
	uintptr_t off = (const uint8_t *)addr - (const uint8_t *)asc_regs;

	assert(off < sizeof(asc_regs) && (off & 3U) == 0);
	return asc_regs[off / sizeof(u32)];
}

#define readl_poll_timeout_atomic(addr, val, cond, delay_us, timeout_us) ({ \
	(void)(delay_us); (void)(timeout_us); \
	(val) = readl(addr); \
	(cond) ? 0 : -ETIMEDOUT; \
})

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

	/*
	 * RTKit header: 0x234=u32 __DATA offset, 0x238=adjacent u32 field
	 * (non-zero 0x40 on OS firmware 27.2), 0x23c..0x244=__DATA cold phys addr.
	 */
	sram_mem[PMP_SRAM_HDR_DATA_START / 4] = data_off;
	sram_mem[(PMP_SRAM_HDR_DATA_START + 4) / 4] = 0x40U;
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
	u32 bad_hdr[] = {
		0x00000000U,
		0x0002c800U,
		0x0002c004U,
		PMP_SRAM_SIZE,
		0x00090000U,
	};

	for (unsigned int i = 0; i < ARRAY_SIZE(bad_hdr); i++) {
		struct device dev = {};

		seed_sram(0x2c000U);
		sram_mem[PMP_SRAM_HDR_DATA_START / 4] = bad_hdr[i];
		assert(t8103_pmp_resolve_sram_range(&dev, sram_mem, PMP_SRAM_SIZE,
						    &off, &size) == -EINVAL);
		assert(dev.errors == 1);
	}
}

static void setup_sleep_pmp(struct device *dev, struct apple_rtkit *rtk,
			    struct t8103_pmp *p, u32 *buf)
{
	memset(dev, 0, sizeof(*dev));
	memset(rtk, 0, sizeof(*rtk));
	memset(p, 0, sizeof(*p));
	memset(asc_regs, 0, sizeof(asc_regs));

	seed_sram(0x2c000U);
	asc_regs[ASC_CPU_STATUS / sizeof(u32)] = ASC_CPU_STATUS_DOWN;
	pm_suspend_fw = true;
	pm_resume_fw = true;
	sleep_ready = false;
	sleep_stopped = false;
	coproc_crashed_calls = 0;
	awake_queries_err = 0;
	awake_queries_calls = 0;

	rtk->running = true;
	rtk->owner = p;
	p->dev = dev;
	p->asc = asc_regs;
	p->sram = sram_mem;
	p->rtk = rtk;
	p->sram_off = 0x2c000U;
	p->sram_words = (PMP_SRAM_SIZE - 0x2c000U) / sizeof(u32);
	p->sram_buf = buf;
	p->sleep_registered = true;
	dev->drvdata = p;
}

static void test_sleep_health_and_poll(void)
{
	struct device dev;
	struct apple_rtkit rtk;
	struct t8103_pmp p;
	u32 *buf = calloc((PMP_SRAM_SIZE - 0x2c000U) / sizeof(u32), sizeof(u32));

	assert(buf);

	/* 1. Healthy deep sleep polls RTKit on all 8 no-reply commands (>0 ok). */
	setup_sleep_pmp(&dev, &rtk, &p, buf);
	rtk.poll_return = 2;
	assert(!t8103_pmp_deep_vetoed(&dev));
	assert(t8103_pmp_suspend_late(&dev) == 0);
	assert(p.rx_held && sleep_ready && rtk.hold_calls == 1 && rtk.flush_calls == 1);
	assert(t8103_pmp_commit_stop(&p) == 0);
	assert(rtk.polled_begin_calls == 1 && rtk.polled_end_calls == 1 && !rtk.polled);
	assert(rtk.send_calls == 8 && rtk.poll_calls == 8 && rtk.exchange_calls == 3);
	assert(p.sram_saved && p.error == 0);
	simulate_deep_sleep_wake(0x2c000U);
	sleep_stopped = true;
	assert(t8103_pmp_resume_early(&dev) == 0);
	assert(!sleep_ready && !p.rx_held && !p.sram_saved && p.error == 0);
	assert(rtk.sleep_return_calls == 1 && awake_queries_calls == 1);
	assert(!t8103_pmp_deep_vetoed(&dev));

	/* Firmware blocked on RX makes progress only if we poll before sending. */
	setup_sleep_pmp(&dev, &rtk, &p, buf);
	rtk.tx_full = true;
	assert(t8103_pmp_suspend_late(&dev) == 0);
	assert(t8103_pmp_commit_stop(&p) == 0);
	assert(rtk.room_polls && rtk.send_calls == 8 && rtk.poll_calls == 8);
	assert(p.sram_saved && !p.error && !rtk.polled);

	/* A stuck FIFO must time out without submitting a command or saving SRAM. */
	setup_sleep_pmp(&dev, &rtk, &p, buf);
	rtk.tx_full = rtk.tx_stuck = true;
	assert(t8103_pmp_suspend_late(&dev) == 0);
	assert(t8103_pmp_commit_stop(&p) == -ETIMEDOUT);
	assert(rtk.room_polls && !rtk.send_calls && !rtk.poll_calls && !rtk.exchange_calls);
	assert(!p.sram_saved && p.error == -ETIMEDOUT && !rtk.polled);

	/* A lost echo is fatal even with room for the next command. */
	setup_sleep_pmp(&dev, &rtk, &p, buf);
	rtk.polled_echo_err = -ENOSPC;
	assert(t8103_pmp_suspend_late(&dev) == 0);
	assert(t8103_pmp_commit_stop(&p) == -ENOSPC);
	assert(!rtk.send_calls && !p.sram_saved && p.error == -ENOSPC && !rtk.polled);

	/* 2. Crashed PMP is refused in suspend_late without arming ready. */
	setup_sleep_pmp(&dev, &rtk, &p, buf);
	t8103_pmp_crashed(&p, NULL, 64);
	assert(p.error == -EIO && coproc_crashed_calls == 1);
	assert(t8103_pmp_deep_vetoed(&dev));
	pm_suspend_fw = false;
	assert(t8103_pmp_suspend_late(&dev) == 0);
	assert(!p.rx_held && !sleep_ready && !rtk.hold_calls);
	pm_suspend_fw = true;
	assert(t8103_pmp_suspend_late(&dev) == -EIO);
	assert(!sleep_ready && !p.rx_held && rtk.hold_calls == 0);

	/* 3. Stopped RTKit (even with error == 0) is refused in suspend_late. */
	setup_sleep_pmp(&dev, &rtk, &p, buf);
	rtk.running = false;
	assert(t8103_pmp_deep_vetoed(&dev));
	assert(t8103_pmp_suspend_late(&dev) == -EIO);
	assert(!sleep_ready && !p.rx_held && rtk.hold_calls == 0);

	/* 4. Crash arriving during flush_rx resumes RX and refuses suspend. */
	setup_sleep_pmp(&dev, &rtk, &p, buf);
	rtk.crash_on_flush = true;
	assert(!t8103_pmp_deep_vetoed(&dev));
	assert(t8103_pmp_suspend_late(&dev) == -EIO);
	assert(t8103_pmp_deep_vetoed(&dev));
	assert(!sleep_ready && !p.rx_held && !rtk.rx_held);
	assert(rtk.hold_calls == 1 && rtk.flush_calls == 1 && rtk.resume_rx_calls == 1);

	/* 5. Poll error during no-reply sleep command aborts commit_stop and latches error. */
	setup_sleep_pmp(&dev, &rtk, &p, buf);
	rtk.poll_err_at = 3;
	rtk.poll_err = -ENODEV;
	assert(t8103_pmp_suspend_late(&dev) == 0);
	assert(t8103_pmp_commit_stop(&p) == -ENODEV);
	assert(rtk.polled_end_calls == 1 && !rtk.polled && !p.sram_saved);
	assert(p.error == -ENODEV && rtk.send_calls == 3 && rtk.poll_calls == 3);
	/* Uncommitted abort resumes RX but keeps latched error for next suspend. */
	sleep_stopped = false;
	assert(t8103_pmp_resume_early(&dev) == 0);
	assert(!p.rx_held && p.error == -ENODEV);
	assert(t8103_pmp_deep_vetoed(&dev));
	assert(t8103_pmp_suspend_late(&dev) == -EIO);
	assert(!sleep_ready);

	/* 6. ASC_CPU_STATUS_DOWN timeout latches error and blocks later suspends. */
	setup_sleep_pmp(&dev, &rtk, &p, buf);
	asc_regs[ASC_CPU_STATUS / sizeof(u32)] = 0;
	assert(t8103_pmp_suspend_late(&dev) == 0);
	assert(t8103_pmp_commit_stop(&p) == -ETIMEDOUT);
	assert(p.error == -ETIMEDOUT && !p.sram_saved);
	sleep_stopped = false;
	assert(t8103_pmp_resume_early(&dev) == 0);
	assert(t8103_pmp_suspend_late(&dev) == -EIO);
	assert(!sleep_ready);

	/* 7. resume_early failure in SRAM restore latches error and blocks next suspend. */
	setup_sleep_pmp(&dev, &rtk, &p, buf);
	assert(t8103_pmp_suspend_late(&dev) == 0);
	assert(t8103_pmp_commit_stop(&p) == 0);
	simulate_deep_sleep_wake(0x2c000U);
	stuck_word_off = 0x2c000U;
	sleep_stopped = true;
	assert(t8103_pmp_resume_early(&dev) == -EIO);
	assert(p.error == -EIO && !p.rx_held && rtk.resume_rx_calls == 1);
	assert(t8103_pmp_deep_vetoed(&dev));
	assert(t8103_pmp_suspend_late(&dev) == -EIO);
	assert(!sleep_ready);

	/* 8. resume_early failure in apple_rtkit_sleep_return latches error. */
	setup_sleep_pmp(&dev, &rtk, &p, buf);
	assert(t8103_pmp_suspend_late(&dev) == 0);
	assert(t8103_pmp_commit_stop(&p) == 0);
	simulate_deep_sleep_wake(0x2c000U);
	rtk.sleep_return_err = -ETIMEDOUT;
	sleep_stopped = true;
	assert(t8103_pmp_resume_early(&dev) == -ETIMEDOUT);
	assert(p.error == -ETIMEDOUT);
	assert(t8103_pmp_suspend_late(&dev) == -EIO);
	assert(!sleep_ready);

	/* 9. resume_early failure in awake_queries latches error. */
	setup_sleep_pmp(&dev, &rtk, &p, buf);
	assert(t8103_pmp_suspend_late(&dev) == 0);
	assert(t8103_pmp_commit_stop(&p) == 0);
	simulate_deep_sleep_wake(0x2c000U);
	awake_queries_err = -ETIMEDOUT;
	sleep_stopped = true;
	assert(t8103_pmp_resume_early(&dev) == -ETIMEDOUT);
	assert(p.error == -ETIMEDOUT);
	assert(t8103_pmp_suspend_late(&dev) == -EIO);
	assert(!sleep_ready);

	/* 10. resume_early !pm_resume_via_firmware() latches -EPROTO. */
	setup_sleep_pmp(&dev, &rtk, &p, buf);
	assert(t8103_pmp_suspend_late(&dev) == 0);
	assert(t8103_pmp_commit_stop(&p) == 0);
	pm_resume_fw = false;
	sleep_stopped = true;
	assert(t8103_pmp_resume_early(&dev) == -EPROTO);
	assert(p.error == -EPROTO && !p.rx_held && rtk.resume_rx_calls == 1);
	assert(t8103_pmp_suspend_late(&dev) == -EIO);
	assert(!sleep_ready);

	free(buf);
}

int main(void)
{
	test_fw_layout(0x2c000U, 3);
	test_fw_layout(0x2f000U, 3);
	test_sram_keep_dt();
	test_bad_headers();
	test_sleep_health_and_poll();
	puts("T8103 PMP SRAM and sleep tests passed");
	return 0;
}
"""


def extract_function(source: str, signature_prefix: str) -> str:
    start = source.index(signature_prefix)
    end = source.index("\n}\n", start) + 3
    return source[start:end]


def apply_mutation(funcs: str, mutation: str) -> str:
    if mutation == "fixed-2f000":
        old = "data_off = readl_relaxed(sram + PMP_SRAM_HDR_DATA_START);"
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
    elif mutation == "read-u64":
        old = "\tu32 data_off;"
        new = "\tu64 data_off;"
        funcs = funcs.replace(old, new, 1)
        old = "data_off = readl_relaxed(sram + PMP_SRAM_HDR_DATA_START);"
        new = (
            "data_off = readl_relaxed(sram + PMP_SRAM_HDR_DATA_START) |\n"
            "\t\t   ((u64)readl_relaxed(sram + PMP_SRAM_HDR_DATA_START + sizeof(u32)) << 32);"
        )
    elif mutation == "skip-suspend-health":
        old = "err = t8103_pmp_sleep_error(p);"
        new = "err = 0;"
    elif mutation == "skip-noreply-poll":
        old = "ret = apple_rtkit_poll(p->rtk);"
        new = "(void)apple_rtkit_poll; ret = 0;"
    elif mutation == "skip-noreply-room":
        old = "ret = apple_rtkit_polled_room(rtk);"
        new = "(void)apple_rtkit_polled_room; ret = 0;"
    elif mutation == "drop-resume-error-latch":
        old = "WRITE_ONCE(p->error, ret);"
        new = "(void)ret;"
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
    defines = re.findall(
        r"^#define (?:ASC_CPU_CONTROL|ASC_CPU_STATUS(?:_STOPPED|_IDLE|_DOWN)?|PMP_EP|"
        r"PMP_SLEEP_IDLE_US|PMP_SRAM_(?:SIZE|HDR_DATA_START|DATA_PAGE_MASK))\s+[^\n]+",
        source, re.M,
    )
    assert len(defines) == 10, f"expected 10 PMP/ASC defines, got {defines}"
    rtkit = SOURCE.with_name("rtkit.c").read_text()
    defines += re.findall(r"^#define APPLE_RTKIT_POLLED_(?:STEP_US|LOOPS)\s+[^\n]+", rtkit, re.M)

    funcs = "\n".join([
        extract_function(rtkit, "static int apple_rtkit_polled_room("),
        extract_function(rtkit, "int apple_rtkit_polled_send("),
        extract_function(source, "static void t8103_pmp_crashed("),
        extract_function(source, "static int t8103_pmp_sram_range_validate("),
        extract_function(source, "static int t8103_pmp_resolve_sram_range("),
        extract_function(source, "static unsigned int t8103_pmp_sram_count_diffs("),
        extract_function(source, "static unsigned int t8103_pmp_sram_restore_range("),
        extract_function(source, "static void t8103_pmp_sram_save("),
        extract_function(source, "static int t8103_pmp_sram_restore("),
        extract_function(source, "static int t8103_pmp_sleep_error("),
        extract_function(source, "static bool t8103_pmp_deep_vetoed("),
        extract_function(source, "static int t8103_pmp_commit_stop("),
        extract_function(source, "static int t8103_pmp_suspend_late("),
        extract_function(source, "static int t8103_pmp_resume_early("),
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
            [os.environ.get("CC", "cc"), "-std=gnu11", "-Wall", "-Wextra", "-Wno-unused-parameter",
             "-Werror", str(cfile), "-o", str(binary)],
            check=True,
        )
        res = subprocess.run([str(binary)])
        raise SystemExit(res.returncode)


if __name__ == "__main__":
    main()
