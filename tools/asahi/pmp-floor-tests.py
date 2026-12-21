#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only OR MIT
"""PMP CPU memory floor: governor and admission logic on the host.

Compiles drivers/pmdomain/apple/pmp-floor-gov.h (the production header,
unmodified unless --mutant names a deliberate defect) into a harness that
drives it with synthetic time, CPU/GPU load traces and PMP tables. Also checks
the driver source statically: one read of the request word, every store
through the single update helper, and floor 0 on every exit path.
"""
import argparse
import os
import re
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
HDR = ROOT / 'drivers/pmdomain/apple/pmp-floor-gov.h'
SRC = ROOT / 'drivers/pmdomain/apple/pmp-report.c'
FLOOR_SRC = ROOT / 'drivers/pmdomain/apple/pmp-floor.c'

MUTANTS = {
    # Accept a floor whose levels are all 0 (a request for nothing) from the DT.
    'zero-ok': ('	if (w == PMP_FLOOR_VALID)\n		return false;\n', ''),
    # Accept a level wider than its 4-bit lane.
    'lane-wide': ('		    level > PMP_FLOOR_LEVEL_MAX || seen', '		    seen'),
    # Accept a request class twice.
    'class-twice': ('seen & (1U << (cls - PMP_FLOOR_CLASS_FIRST)))', '((void)seen, 0))'),
    # Drop as soon as demand stops, ignoring the hold time.
    'no-hold': ('now - g->last_demand_ns >= c->hold_ms * PMP_FLOOR_NS_PER_MS', '1'),
    # Never defer a transition.
    'no-rate': ('if (!pmp_floor_rate_ok(g, c, now)) {', 'if (0) {'),
    # Raise on the first demand sample.
    'no-streak': ('g->streak >= (c->raise_samples ? c->raise_samples : 1)', '1'),
    # Lose the valid bit.
    'bad-word': ('unsigned long long w = PMP_FLOOR_VALID;', 'unsigned long long w = 0;'),
    # Accept a foreign producer's request.
    'foreign-ok': ('return word == 0 || word == PMP_FLOOR_VALID;', 'return (void)word, 1;'),
    # Ignore the cluster sum.
    'no-sum': ('(c->cpu_sum_pct && cluster_sum_pct >= c->cpu_sum_pct)', '(cluster_sum_pct && 0)'),
    # Skip the CPU-client name check.
    'no-names': ('return "CPU clients EACC0/PACC0 not named once";', '(void)0;'),
    # Accept only the macOS 14/15 E-cluster name (refuses 27.2 J516C).
    'eacc0-only': ('ordered ? "EACC" : "EACC0"', '"EACC0"'),
    # Accept the EACC alias on legacy tables too.
    'eacc-everywhere': ('ordered ? "EACC" : "EACC0"', '"EACC"'),
    # Accept EACC0 and EACC together as one client.
    'either-twice': ('ordered ? "EACC" : "EACC0", &cpu[0]) != 1', 'ordered ? "EACC" : "EACC0", &cpu[0]) == 0'),
    # Trust record names for the SOC-DEV-DVFS slots.
    'no-slots': ('if (ordered && !pmp_floor_slots_owned(', 'if (0 && !pmp_floor_slots_owned('),
    # Check slot ownership on legacy tables too.
    'slots-legacy': ('if (ordered && !pmp_floor_slots_owned(', 'if (!pmp_floor_slots_owned('),
    # Accept a table with fewer DVFS-eligible records than CPU clients.
    'slot-short': ('\treturn slot == n;', '\treturn true;'),
}

HARNESS = r'''
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#define BIT_ULL(x) (1ULL << (x))
#include "gov.h"

#define CHECK(c) do { if (!(c)) { printf("Assertion failed line %d: %s\n", __LINE__, #c); return 1; } } while (0)
#define MS 1000000ULL

static struct pmp_floor_gov_cfg cfg(void)
{
	struct pmp_floor_gov_cfg c = { .cpu_busy_pct = 80, .cpu_sum_pct = 90, .gpu_busy_pct = 40,
		.raise_samples = 2, .hold_ms = 500, .min_interval_ms = 100 };
	return c;
}

#define LANE(cls, level) ((unsigned long long)(level) << (32 + 4 * ((cls) - 0x21)))

static int words(void)
{
	/* apple,cpu-memory-floor: J613 <0x21 2 0x25 4>, T6000 <0x21 3 0x25 2>. */
	const unsigned int j613[] = { 0x21, 2, 0x25, 4 }, t6000[] = { 0x21, 3, 0x25, 2 };
	const unsigned int zero[] = { 0x21, 0, 0x25, 0 }, twice[] = { 0x21, 1, 0x21, 2 };
	const unsigned int wide[] = { 0x21, 16 }, low[] = { 0x20, 1 }, high[] = { 0x26, 1 };
	unsigned long long w = 0, j;

	CHECK(pmp_floor_word_of(j613, 4, &w) && w == (PMP_FLOOR_VALID | LANE(0x21, 2) | LANE(0x25, 4)));
	/* The word the J613 floor has always written. */
	CHECK(w == 0x2004000200000000ULL);
	j = w;
	CHECK(pmp_floor_word_of(t6000, 4, &w) && w == (PMP_FLOOR_VALID | LANE(0x21, 3) | LANE(0x25, 2)));
	CHECK(pmp_floor_level(w, 0x21) == 3 && pmp_floor_level(w, 0x25) == 2 && pmp_floor_level(w, 0x22) == 0);
	w = 1;
	CHECK(!pmp_floor_word_of(zero, 4, &w) && !pmp_floor_word_of(twice, 4, &w));
	CHECK(!pmp_floor_word_of(wide, 2, &w) && !pmp_floor_word_of(low, 2, &w) && !pmp_floor_word_of(high, 2, &w));
	CHECK(!pmp_floor_word_of(j613, 3, &w) && !pmp_floor_word_of(j613, 0, &w) && !pmp_floor_word_of(0, 2, &w));
	CHECK(w == 1);
	CHECK(pmp_floor_initial_ok(0) && pmp_floor_initial_ok(PMP_FLOOR_VALID));
	CHECK(!pmp_floor_initial_ok(j) && !pmp_floor_initial_ok(1));
	CHECK(pmp_floor_clamp(9, 1, 4) == 4 && pmp_floor_clamp(0, 1, 4) == 1 && pmp_floor_clamp(3, 0, 2) == 2);
	/* Measured J613 responses: 0x3224 held (0x25 at 4, 0x21 at 2), 0x3204 part-way, 0x3200 released. */
	CHECK(pmp_floor_raise_confirmed(0x3224, j) && !pmp_floor_raise_confirmed(0x3204, j));
	CHECK(!pmp_floor_raise_confirmed(0x3200, j));
	CHECK(pmp_floor_raise_confirmed(0x3204, PMP_FLOOR_VALID | LANE(0x25, 4)));
	CHECK(pmp_floor_drop_confirmed(0x3200, 0x3204) && !pmp_floor_drop_confirmed(0x3204, 0x3204));
	return 0;
}

static int busy(void)
{
	struct pmp_floor_gov_cfg c = cfg();

	/* One thread split 50/45 over two CPUs of a cluster: the sum is demand. */
	CHECK(!pmp_floor_cpu_demand(&c, 50, 0) && pmp_floor_cpu_demand(&c, 50, 95));
	CHECK(pmp_floor_cpu_demand(&c, 80, 0) && !pmp_floor_cpu_demand(&c, 79, 89));
	/* Light work over four CPUs (4 x 20 %) is not. */
	CHECK(!pmp_floor_cpu_demand(&c, 20, 80));
	c.cpu_sum_pct = 0;
	CHECK(!pmp_floor_cpu_demand(&c, 50, 400));
	CHECK(pmp_floor_busy_pct(0, 0) == 0 && pmp_floor_busy_pct(5, 10) == 50);
	CHECK(pmp_floor_busy_pct(20, 10) == 100);
	CHECK(pmp_floor_cpu_pct(100, 1000, 106, 1030) == 80);	/* 24/30 busy */
	CHECK(pmp_floor_cpu_pct(100, 1000, 130, 1030) == 0);	/* idle */
	CHECK(pmp_floor_cpu_pct(100, 1000, 140, 1030) == 0);	/* idle > wall */
	CHECK(pmp_floor_cpu_pct(100, 1000, 90, 1030) == 0);	/* idle went back */
	CHECK(pmp_floor_cpu_pct(100, 1000, 100, 1000) == 0);	/* no time */
	/* Firmware and host use the architectural counter. Delivery can be late. */
	CHECK(!pmp_floor_fw_span(500, 1500, 3001, 3000, 1000));
	CHECK(!pmp_floor_fw_span(1500, 2500, 3001, 3000, 1000));
	CHECK(!pmp_floor_fw_span(2500, 3500, 3501, 3000, 1000));
	CHECK(!pmp_floor_fw_span(3000, 3500, 3400, 3000, 1000));
	CHECK(!pmp_floor_fw_span(3000, 3000, 3001, 3000, 1000));
	CHECK(pmp_floor_fw_span(3000, 3100, 3110, 3000, 1000) == 100);
	CHECK(!pmp_floor_fw_live(3100, 100, 3099));
	CHECK(pmp_floor_fw_live(3100, 100, 3199));
	CHECK(!pmp_floor_fw_live(3100, 100, 3200));
	CHECK(pmp_floor_fw_span(3000, 6000, 6100, 3000, 1000) == 1000);
	CHECK(!pmp_floor_fw_live(6000, 1000, 8000));
	/* Large counters above ULLONG_MAX / 100 must not overflow busy * 100. */
	CHECK(pmp_floor_busy_pct(~0ULL - 1, ~0ULL) == 99);
	CHECK(pmp_floor_busy_pct((~0ULL / 100) * 100, ~0ULL) == 99);
	CHECK(pmp_floor_busy_pct(~0ULL / 2, ~0ULL) == 49);
	CHECK(pmp_floor_busy_pct(~0ULL / 2 + 1, ~0ULL) == 50);
	CHECK(pmp_floor_busy_pct(198000000000000000ULL, 200000000000000000ULL) == 99);
	CHECK(pmp_floor_busy_pct(197999999999999999ULL, 200000000000000000ULL) == 98);
	return 0;
}

/* Run @n samples of @period ms with @demand; returns the count of each action. */
static void run(struct pmp_floor_gov *g, struct pmp_floor_gov_cfg *c, unsigned long long *t,
		unsigned int n, unsigned int period, bool demand, unsigned int *raise, unsigned int *drop)
{
	while (n--) {
		*t += period * MS;
		switch (pmp_floor_gov_step(g, c, *t, demand)) {
		case PMP_FLOOR_RAISE: (*raise)++; break;
		case PMP_FLOOR_DROP: (*drop)++; break;
		default: break;
		}
	}
}

static int governor(void)
{
	struct pmp_floor_gov_cfg c = cfg();
	struct pmp_floor_gov g = { 0 };
	unsigned long long t = 0;
	unsigned int r = 0, d = 0, i;

	/* One demand sample is a burst, not demand. */
	run(&g, &c, &t, 1, 30, true, &r, &d);
	CHECK(!r && !g.raised);
	run(&g, &c, &t, 3, 30, false, &r, &d);
	CHECK(!r);
	/* Two consecutive samples raise, on the second. */
	t += 30 * MS; CHECK(pmp_floor_gov_step(&g, &c, t, true) == PMP_FLOOR_KEEP);
	t += 30 * MS; CHECK(pmp_floor_gov_step(&g, &c, t, true) == PMP_FLOOR_RAISE);
	CHECK(g.raised);
	/* Held under demand. */
	run(&g, &c, &t, 100, 30, true, &r, &d);
	CHECK(!d && g.raised);
	/* No drop before the hold time... */
	unsigned long long last = t;
	for (i = 0; i < 16; i++) {
		t += 30 * MS;
		CHECK(pmp_floor_gov_step(&g, &c, t, false) == PMP_FLOOR_KEEP);
	}
	CHECK(t - last == 480 * MS && g.raised);
	/* ...and the drop at the first sample past it. */
	t += 30 * MS; CHECK(pmp_floor_gov_step(&g, &c, t, false) == PMP_FLOOR_DROP);
	CHECK(!g.raised);
	/* Demand inside the hold window extends it. */
	struct pmp_floor_gov h = { 0 };
	t = 0;
	run(&h, &c, &t, 2, 30, true, &r, &d);
	CHECK(h.raised);
	run(&h, &c, &t, 10, 30, false, &r, &d);
	run(&h, &c, &t, 1, 30, true, &r, &d);
	run(&h, &c, &t, 16, 30, false, &r, &d);
	CHECK(h.raised);
	run(&h, &c, &t, 1, 30, false, &r, &d);
	CHECK(!h.raised);
	/* Backwards timestamp must not underflow the hold timer into a drop. */
	struct pmp_floor_gov b = { 0 };
	struct pmp_floor_gov_cfg cb = c;
	cb.raise_samples = 1;
	cb.min_interval_ms = 0;
	CHECK(pmp_floor_gov_step(&b, &cb, 1000 * MS, true) == PMP_FLOOR_RAISE);
	CHECK(pmp_floor_gov_step(&b, &cb, 900 * MS, false) == PMP_FLOOR_KEEP && b.raised);
	return 0;
}

static int rate_limit(void)
{
	struct pmp_floor_gov_cfg c = cfg();
	struct pmp_floor_gov g = { 0 };
	unsigned long long t = 0;
	unsigned int r = 0, d = 0;

	c.hold_ms = 100;
	c.min_interval_ms = 300;
	c.raise_samples = 1;
	run(&g, &c, &t, 1, 10, true, &r, &d);
	CHECK(r == 1);
	/* Hold passes at 100 ms, but the drop waits for min_interval (300 ms). */
	run(&g, &c, &t, 20, 10, false, &r, &d);
	CHECK(!d && g.raised && g.rate_limited);
	run(&g, &c, &t, 10, 10, false, &r, &d);
	CHECK(d == 1 && !g.raised);
	/* A new raise right after the drop is deferred too, then applied. */
	unsigned long long dropped = t;
	run(&g, &c, &t, 1, 10, true, &r, &d);
	CHECK(r == 1);
	while (!g.raised)
		run(&g, &c, &t, 1, 10, true, &r, &d);
	CHECK(r == 2 && t - dropped >= 300 * MS);
	/* Out-of-band release is immediate and resets the streak. */
	pmp_floor_gov_reset(&g, t);
	CHECK(!g.raised && !g.streak);
	/* Backwards timestamp after reset must not underflow and bypass min_interval. */
	CHECK(!pmp_floor_rate_ok(&g, &c, t - 10 * MS));
	CHECK(pmp_floor_gov_step(&g, &c, t - 10 * MS, true) == PMP_FLOOR_KEEP && !g.raised);
	return 0;
}

/*
 * Load traces at 30 ms sampling with default thresholds: a CPU STREAM run
 * raises within two samples and releases within hold + one sample; a
 * compositor-like GPU duty cycle (12%) never raises; a flapping input never
 * makes transitions closer than min_interval.
 */
static int traces(void)
{
	struct pmp_floor_gov_cfg c = cfg();
	struct pmp_floor_gov g = { 0 };
	unsigned long long t = 0, raised_at = 0, stop, last_tr = 0;
	unsigned int i, r = 0, d = 0, gpu_pct;
	bool have_tr = false;

	run(&g, &c, &t, 50, 30, false, &r, &d);
	for (i = 0; i < 500 && !g.raised; i++) {
		t += 30 * MS;
		if (pmp_floor_gov_step(&g, &c, t, pmp_floor_cpu_pct(0, 0, 0, 30000) >= c.cpu_busy_pct) == PMP_FLOOR_RAISE)
			raised_at = t;
	}
	CHECK(g.raised && raised_at == (50 + 2) * 30 * MS);
	run(&g, &c, &t, 500, 30, true, &r, &d);	/* 15 s of STREAM */
	stop = t;
	while (g.raised)
		run(&g, &c, &t, 1, 30, false, &r, &d);
	CHECK(t - stop <= (500 + 30) * MS);

	/* Compositor: 2 ms of GPU work per 16.7 ms frame. */
	struct pmp_floor_gov q = { 0 };
	t = 0; r = 0;
	gpu_pct = pmp_floor_busy_pct(2 * 2 * MS, 30 * MS);
	CHECK(gpu_pct < c.gpu_busy_pct);
	run(&q, &c, &t, 2000, 30, gpu_pct >= c.gpu_busy_pct, &r, &d);
	CHECK(!r && !q.raised);

	/* Flapping: demand for 2 samples, then 18 idle, for a minute. */
	struct pmp_floor_gov f = { 0 };
	t = 0; r = d = 0;
	c.hold_ms = 100;
	for (i = 0; i < 2000; i++) {
		enum pmp_floor_action a;

		t += 30 * MS;
		a = pmp_floor_gov_step(&f, &c, t, (i % 20) < 2);
		if (a != PMP_FLOOR_KEEP) {
			CHECK(!have_tr || t - last_tr >= c.min_interval_ms * MS);
			have_tr = true;
			last_tr = t;
			r += a == PMP_FLOOR_RAISE;
			d += a == PMP_FLOOR_DROP;
		}
	}
	CHECK(r == 100 && d == 100);
	return 0;
}

static void put32(unsigned char *p, unsigned int v)
{
	for (int i = 0; i < 4; i++)
		p[i] = v >> (8 * i);
}

/* A synthetic 20-record soc-device table and PTD range table, J613-shaped (T6000 has the same ids). */
#define RECORDS 20
static unsigned char dev[RECORDS * PMP_FLOOR_REC_SIZE], rng[6 * 32];

static void tables(void)
{
	static const unsigned int ids[RECORDS] = { 1, 2, 9, 10, 11, 12, 3, 4, 5, 6, 7, 8, 13, 14, 15, 16, 17, 18, 19, 20 };
	memset(dev, 0, sizeof(dev));
	memset(rng, 0, sizeof(rng));
	for (int i = 0; i < RECORDS; i++)
		put32(dev + i * PMP_FLOOR_REC_SIZE, ids[i]);
	memcpy(dev + 6 * PMP_FLOOR_REC_SIZE + PMP_FLOOR_REC_NAME, "EACC0", 5);
	memcpy(dev + 7 * PMP_FLOOR_REC_SIZE + PMP_FLOOR_REC_NAME, "PACC0", 5);
	memcpy(dev + 8 * PMP_FLOOR_REC_SIZE + PMP_FLOOR_REC_NAME, "AGX", 3);
	/* PMP-STATUS, PS-REQ, PS-ACK, DVFS-STATE, SOC-DEV-DVFS, filler. */
	unsigned int r[6][3] = { { 1, 1, 1 }, { 10, 0x100, 8 }, { 11, 0x108, 8 }, { 3, 8, 4 }, { 12, 0x110, 16 }, { 40, 0x200, 4 } };
	const char *n[6] = { "PMP-STATUS", "SOC-DEV-PS-REQ", "SOC-DEV-PS-ACK", "DVFS-STATE", "SOC-DEV-DVFS", "OTHER" };
	for (int i = 0; i < 6; i++) {
		put32(rng + PMP_FLOOR_RANGE_SIZE * i, r[i][0]);
		put32(rng + PMP_FLOOR_RANGE_SIZE * i + PMP_FLOOR_RANGE_BASE, r[i][1]);
		put32(rng + PMP_FLOOR_RANGE_SIZE * i + PMP_FLOOR_RANGE_COUNT, r[i][2]);
		memcpy(rng + PMP_FLOOR_RANGE_SIZE * i + 16, n[i], strlen(n[i]));
	}
}

static struct pmp_floor_layout lay;

#define CHECKED() pmp_floor_tables_check(dev, sizeof(dev), rng, sizeof(rng), &lay)
#define REFUSED(why) do { CHECK(CHECKED() && !strcmp(CHECKED(), why)); tables(); } while (0)

static int admission(void)
{
	tables();
	CHECK(CHECKED() == NULL);
	/* Discovered from the tables, not assumed. */
	CHECK(lay.cpu_first == 0x110 && lay.state_first == 8);
	CHECK(pmp_floor_req_update(&lay) == 0x10888 && pmp_floor_req_read(&lay) == 0x1110);
	CHECK(pmp_floor_state_read(&lay, 0) == 0x80 && pmp_floor_state_read(&lay, 3) == 0xb0);
	CHECK(pmp_floor_layout_end(&lay) == 0x10890);
	/* Another table's bases move every address with them. */
	put32(rng + PMP_FLOOR_RANGE_SIZE * 4 + 4, 0x120); put32(rng + PMP_FLOOR_RANGE_SIZE * 3 + 4, 0x10);
	CHECK(CHECKED() == NULL && pmp_floor_req_update(&lay) == 0x10908 &&
	      pmp_floor_req_read(&lay) == 0x1210 && pmp_floor_state_read(&lay, 0) == 0x100);
	tables();
	/* Records may be in any order; only the names matter. */
	memcpy(dev + 7 * PMP_FLOOR_REC_SIZE + PMP_FLOOR_REC_NAME, "\0\0\0\0\0", 5);
	memcpy(dev + 15 * PMP_FLOOR_REC_SIZE + PMP_FLOOR_REC_NAME, "PACC0", 5);
	CHECK(CHECKED() == NULL);
	tables();
	CHECK(!strcmp(pmp_floor_tables_check(dev, sizeof(dev) - 1, rng, sizeof(rng), &lay), "soc-device table size"));
	CHECK(!strcmp(pmp_floor_tables_check(NULL, 0, rng, sizeof(rng), &lay), "soc-device table size"));
	dev[7 * PMP_FLOOR_REC_SIZE + PMP_FLOOR_REC_NAME] = 'E'; REFUSED("CPU clients EACC0/PACC0 not named once");
	dev[7 * PMP_FLOOR_REC_SIZE + PMP_FLOOR_REC_NAME + 5] = 'X'; REFUSED("CPU clients EACC0/PACC0 not named once");
	memcpy(dev + 9 * PMP_FLOOR_REC_SIZE + PMP_FLOOR_REC_NAME, "EACC0", 5); REFUSED("CPU clients EACC0/PACC0 not named once");
	memcpy(dev + 9 * PMP_FLOOR_REC_SIZE + PMP_FLOOR_REC_NAME, "PACC1", 5);
	memcpy(dev + 10 * PMP_FLOOR_REC_SIZE + PMP_FLOOR_REC_NAME, "PACC1", 5);
	REFUSED("CPU client PACC1 named more than once");
	put32(rng + PMP_FLOOR_RANGE_SIZE * 4 + 8, 1); REFUSED("SOC-DEV-DVFS range");
	rng[PMP_FLOOR_RANGE_SIZE * 4 + 16] = 'X'; REFUSED("SOC-DEV-DVFS range");
	put32(rng + PMP_FLOOR_RANGE_SIZE * 5, 12); REFUSED("SOC-DEV-DVFS range");	/* duplicate id */
	put32(rng + PMP_FLOOR_RANGE_SIZE * 4, 13); REFUSED("SOC-DEV-DVFS range");	/* missing */
	put32(rng + PMP_FLOOR_RANGE_SIZE * 3 + 8, 3); REFUSED("DVFS-STATE range");
	memcpy(rng + PMP_FLOOR_RANGE_SIZE * 3 + 16, "DVFS-STATX", 10); REFUSED("DVFS-STATE range");
	put32(rng + PMP_FLOOR_RANGE_SIZE * 4 + 4, 0xfffffff0); REFUSED("ptd-range base out of range");
	CHECK(!strcmp(pmp_floor_tables_check(dev, sizeof(dev), rng, sizeof(rng) - 1, &lay), "ptd-range table size"));
	CHECK(!strcmp(pmp_floor_tables_check(dev, sizeof(dev), NULL, 0, &lay), "ptd-range table size"));
	memcpy(dev + 9 * PMP_FLOOR_REC_SIZE + PMP_FLOOR_REC_NAME, "PACC1", 5);
	CHECK(pmp_floor_cpu_ps_mask(dev, sizeof(dev), BIT_ULL(6) | BIT_ULL(7) | BIT_ULL(8) | BIT_ULL(9)) ==
	      (BIT_ULL(6) | BIT_ULL(7) | BIT_ULL(9)));
	CHECK(pmp_floor_cpu_ps_mask(dev, sizeof(dev), BIT_ULL(7) | BIT_ULL(9)) == (BIT_ULL(7) | BIT_ULL(9)));
	CHECK(pmp_floor_cpu_ps_mask(dev, sizeof(dev), 0) == 0);
	CHECK(pmp_floor_cpu_ps_mask(NULL, 0, BIT_ULL(7)) == 0);
	CHECK(pmp_floor_cpu_ps_mask(dev, sizeof(dev) - 1, BIT_ULL(7)) == 0);
	return 0;
}

/* J516C (T6031): 35 records in ID order, EACC0/EACC, PACC0, PACC1, AGX at 10..13. */
#define J516C_RECORDS 35
static unsigned char jdev[J516C_RECORDS * PMP_FLOOR_REC_SIZE], jrng[2 * 32];

static void j516c_tables(const char *eacc)
{
	memset(jdev, 0, sizeof(jdev));
	memset(jrng, 0, sizeof(jrng));
	for (int i = 0; i < J516C_RECORDS; i++)
		put32(jdev + i * PMP_FLOOR_REC_SIZE, i + 1);
	memcpy(jdev + 10 * PMP_FLOOR_REC_SIZE + PMP_FLOOR_REC_NAME, eacc, strlen(eacc));
	memcpy(jdev + 11 * PMP_FLOOR_REC_SIZE + PMP_FLOOR_REC_NAME, "PACC0", 5);
	memcpy(jdev + 12 * PMP_FLOOR_REC_SIZE + PMP_FLOOR_REC_NAME, "PACC1", 5);
	memcpy(jdev + 13 * PMP_FLOOR_REC_SIZE + PMP_FLOOR_REC_NAME, "AGX", 3);
	/* Both ADTs: selector 2 from record 10 (ISP, record 15, has 1), none on 29..32. */
	for (int i = 10; i < J516C_RECORDS; i++)
		if (i < 29 || i > 32)
			put32(jdev + i * PMP_FLOOR_REC_SIZE + PMP_FLOOR_REC_DVFS, i == 15 ? 1 : 2);
	/* DVFS-STATE at PTD 0x8 (4), SOC-DEV-DVFS at PTD 0x210 (48): both J516C ADTs. */
	put32(jrng, 3);
	put32(jrng + PMP_FLOOR_RANGE_BASE, 8);
	put32(jrng + PMP_FLOOR_RANGE_COUNT, 4);
	memcpy(jrng + 16, "DVFS-STATE", 10);
	put32(jrng + PMP_FLOOR_RANGE_SIZE, 12);
	put32(jrng + PMP_FLOOR_RANGE_SIZE + PMP_FLOOR_RANGE_BASE, 0x210);
	put32(jrng + PMP_FLOOR_RANGE_SIZE + PMP_FLOOR_RANGE_COUNT, 48);
	memcpy(jrng + PMP_FLOOR_RANGE_SIZE + 16, "SOC-DEV-DVFS", 12);
}

#define J516C_CHECKED() pmp_floor_tables_check_ordered(jdev, sizeof(jdev), jrng, sizeof(jrng), &lay, true)
#define J516C_LEGACY() pmp_floor_tables_check(jdev, sizeof(jdev), jrng, sizeof(jrng), &lay)
#define J516C_REFUSED(why) CHECK(J516C_CHECKED() && !strcmp(J516C_CHECKED(), why))
#define SLOTS "SOC-DEV-DVFS entries not owned by the CPU clients"
#define SELECTOR(rec, v) put32(jdev + (rec) * PMP_FLOOR_REC_SIZE + PMP_FLOOR_REC_DVFS, (v))

static int j516c(void)
{
	/* 23G93 (macOS 14.7) names the E cluster EACC0, 26B123 (macOS 27.2) EACC. */
	const char *names[] = { "EACC0", "EACC" };

	for (int i = 0; i < 2; i++) {
		j516c_tables(names[i]);
		memset(&lay, 0, sizeof(lay));
		CHECK(J516C_CHECKED() == NULL);
		CHECK(lay.clients == 3 && lay.cpu_first == 0x210 && lay.state_first == 8);
		CHECK(pmp_floor_req_update(&lay) == 0x11088 && pmp_floor_layout_end(&lay) <= 0x30000);
	}
	/* Both names, or either name twice, is not one E-cluster client. */
	j516c_tables("EACC0");
	memcpy(jdev + 20 * PMP_FLOOR_REC_SIZE + PMP_FLOOR_REC_NAME, "EACC", 4);
	CHECK(J516C_CHECKED() && !strcmp(J516C_CHECKED(), "CPU clients EACC0/PACC0 not named once"));
	j516c_tables("EACC");
	memcpy(jdev + 20 * PMP_FLOOR_REC_SIZE + PMP_FLOOR_REC_NAME, "EACC", 4);
	CHECK(J516C_CHECKED() && !strcmp(J516C_CHECKED(), "CPU clients EACC0/PACC0 not named once"));

	/* A cleared CPU selector shifts the slots: AGX would take a CPU entry. */
	for (int rec = 10; rec <= 12; rec++) {
		j516c_tables("EACC");
		SELECTOR(rec, 0);
		J516C_REFUSED(SLOTS);
	}
	/* A foreign DVFS record before the CPUs takes entry 0. */
	j516c_tables("EACC0");
	SELECTOR(3, 1);
	J516C_REFUSED(SLOTS);
	/* CPUs out of order: PACC0 before the E cluster. */
	j516c_tables("EACC0");
	memcpy(jdev + 10 * PMP_FLOOR_REC_SIZE + PMP_FLOOR_REC_NAME, "PACC0", 5);
	memcpy(jdev + 11 * PMP_FLOOR_REC_SIZE + PMP_FLOOR_REC_NAME, "EACC0", 5);
	J516C_REFUSED(SLOTS);
	/* Fewer DVFS records than CPU clients. */
	j516c_tables("EACC");
	for (int rec = 12; rec < J516C_RECORDS; rec++)
		SELECTOR(rec, 0);
	J516C_REFUSED(SLOTS);
	/* PACC1 twice, with or without its own selector. */
	j516c_tables("EACC");
	memcpy(jdev + 20 * PMP_FLOOR_REC_SIZE + PMP_FLOOR_REC_NAME, "PACC1\0\0", 7);
	J516C_REFUSED("CPU client PACC1 named more than once");
	SELECTOR(20, 0);
	J516C_REFUSED("CPU client PACC1 named more than once");
	/* No PACC1: two clients, entries 0 and 1 still the E cluster and PACC0. */
	j516c_tables("EACC");
	memset(jdev + 12 * PMP_FLOOR_REC_SIZE + PMP_FLOOR_REC_NAME, 0, 8);
	CHECK(J516C_CHECKED() == NULL && lay.clients == 2);

	/*
	 * Differential: the legacy (unordered) contract is unchanged. It refuses
	 * EACC alone, admits EACC0 with EACC, refuses a duplicate PACC1 and
	 * ignores the selectors; the ordered (T6031) path differs only there.
	 */
	j516c_tables("EACC");
	CHECK(J516C_LEGACY() && !strcmp(J516C_LEGACY(), "CPU clients EACC0/PACC0 not named once"));
	j516c_tables("EACC0");
	memcpy(jdev + 20 * PMP_FLOOR_REC_SIZE + PMP_FLOOR_REC_NAME, "EACC", 4);
	CHECK(J516C_LEGACY() == NULL && lay.clients == 3);
	j516c_tables("EACC0");
	memcpy(jdev + 20 * PMP_FLOOR_REC_SIZE + PMP_FLOOR_REC_NAME, "PACC1", 5);
	CHECK(J516C_LEGACY() && !strcmp(J516C_LEGACY(), "CPU client PACC1 named more than once"));
	j516c_tables("EACC0");
	SELECTOR(10, 0);
	SELECTOR(3, 1);
	CHECK(J516C_LEGACY() == NULL && lay.clients == 3);
	tables();
	CHECK(CHECKED() == NULL);
	CHECK(pmp_floor_tables_check_ordered(dev, sizeof(dev), rng, sizeof(rng), &lay, true) &&
	      !strcmp(pmp_floor_tables_check_ordered(dev, sizeof(dev), rng, sizeof(rng), &lay, true),
		      SLOTS));
	return 0;
}

int main(void)
{
	int (*t[])(void) = { words, busy, governor, rate_limit, traces, admission, j516c };
	for (unsigned int i = 0; i < sizeof(t) / sizeof(t[0]); i++)
		if (t[i]())
			return 1;
	printf("pmp-floor: %zu groups passed\n", sizeof(t) / sizeof(t[0]));
	return 0;
}
'''


def block(text, start):
    i = text.index(start)
    j = text.index('\n}\n', i)
    return text[i:j + 3]


def static_checks():
    rep_src = SRC.read_text()
    floor = FLOOR_SRC.read_text()
    src = floor + '\n' + rep_src
    req_reads = re.findall(r'readq\([^;]*pmp_floor_req_read\(', src)
    assert len(req_reads) == 1, f'request-word reads: {len(req_reads)}'
    assert not re.search(r'readq\([^;]*0x111[0-9a-f]', src), 'literal request-alias read'
    # Every store in the floor code goes through pmp_floor_write().
    writes = re.findall(r'\bwrite[bwlq](?:_relaxed)?\(', floor)
    assert writes == ['writeq(', 'writeq('], writes
    w = block(floor, 'static void pmp_floor_write(')
    assert 'writeq(word, f->update);' in w and 'writeq(word, f->other[i]);' in w and 'readq' not in w
    assert floor.count('f->other[f->others++] = ') == 1
    # The update alias is the PACC0 word only.
    assert floor.count('f->update = ') == 1
    assert 'f->update = rep->base + pmp_floor_req_update(&f->layout);' in floor
    # The request read happens before any write could have been issued: in admit,
    # which runs only before f->admitted is set.
    admit = block(floor, 'static int pmp_floor_admit(')
    assert 'pmp_floor_req_read(&f->layout)' in admit
    assert 'pmp_floor_write' not in admit
    # Every exit path publishes floor 0 through pmp_floor_release().
    for fn, needle in [('static void pmp_floor_stop(', 'pmp_floor_release('),
                       ('static int apple_pmp_report_suspend(', 'pmp_floor_release('),
                       ('static void pmp_floor_fault(', 'pmp_floor_release('),
                       ('static ssize_t enable_store(', 'pmp_floor_release(')]:
        assert needle in block(src, fn), fn
    rel = block(floor, 'static void pmp_floor_release(')
    assert 'pmp_floor_write(f, PMP_FLOOR_VALID);' in rel
    assert '.shutdown = apple_pmp_report_shutdown' in src
    assert 'devm_register_reboot_notifier' in floor and 'devm_add_action_or_reset(dev, pmp_floor_remove' in floor
    assert 'pm_sleep_ptr(&apple_pmp_report_pm_ops)' in src
    # Only the DT selects the floor: no machine or board match, no module
    # parameter, and the levels come from apple,cpu-memory-floor.
    probe = block(floor, 'static int pmp_floor_probe(')
    assert 'of_property_present(dev->of_node, "apple,cpu-memory-floor")' in probe
    assert 'pmp_floor_word_of(cells, n, &on)' in probe
    assert 'of_machine_is_compatible' not in floor and 'module_param' not in floor
    assert 'j613_floor' not in src and 'floor_default' not in src
    # T600x floors every CPU client and never reads a request entry: the
    # single request read sits after the all-clients return in admit.
    assert admit.index('if (f->all) {') < admit.index('pmp_floor_req_read(&f->layout)')
    assert 'request' not in block(floor, 'static void pmp_floor_raise(')
    print('pmp-floor: static source checks passed')



def sampling_checks():
    # Failure modes: absent/removed policy, leaked reference, mask use after
    # put, hotplug during iteration, stale utilization after CPU re-online,
    # CPUFreq-disabled builds, lost iowait or changed counter/wall ordering.
    src = block(FLOOR_SRC.read_text(), 'static void pmp_floor_sample_cpus(')
    # Exact CPUFreq io_busy=0 accounting is the reference, not a new formula.
    reference = block((ROOT / 'drivers/cpufreq/cpufreq.c').read_text(),
                      'u64 get_cpu_idle_time(')
    reference = reference.replace('u64 get_cpu_idle_time(',
                                  'u64 reference_cpu_idle_time(', 1)
    harness = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#define BIT_ULL(x) (1ULL << (x))
#define u64 uint64_t
#define NSEC_PER_USEC 1000
#define nr_cpu_ids 2
#define max(a,b) ((a) > (b) ? (a) : (b))
#define for_each_possible_cpu(cpu) for ((cpu)=0; (cpu)<2; (cpu)++)
#define for_each_online_cpu(cpu) for_each_possible_cpu(cpu) if (cpu_online(cpu))
static bool online[2] = {true, true}, locked, present = true, remove_on_get;
static int refs, gets, puts;
static unsigned int mask = 0;
struct cpufreq_policy { unsigned int *related_cpus; } policy = { &mask };
struct pmp_floor { bool primed; u64 cpu_idle[2], cpu_wall[2]; unsigned int cluster_sum[2]; };
static void cpus_read_lock(void) { assert(!locked); locked = true; }
static void cpus_read_unlock(void) { assert(locked && !refs); locked = false; }
static bool cpu_online(unsigned int cpu) { assert(locked); return online[cpu]; }
static struct cpufreq_policy *cpufreq_cpu_get(unsigned int cpu)
{
    (void)cpu; assert(locked); gets++;
    if (!present) return 0;
    refs++;
    if (remove_on_get) present = false; /* Unpublish after referenced lookup. */
    return &policy;
}
static unsigned int cpumask_first(unsigned int *m)
{ assert(locked && refs == 1 && m == &mask); return *m; }
static void cpufreq_cpu_put(struct cpufreq_policy *p)
{ assert(p == &policy && refs == 1); refs--; puts++; }
static unsigned int counter_phase[2];
static u64 sample_idle = 60, sample_iowait = 40, sample_wall = 1030;
static u64 get_cpu_idle_time_us(int cpu, u64 *wall)
{
    assert(locked && cpu >= 0 && cpu < 2 && !wall && !counter_phase[cpu]);
    counter_phase[cpu] = 1;
    return sample_idle;
}
static u64 get_cpu_iowait_time_us(int cpu, u64 *wall)
{
    assert(locked && wall && counter_phase[cpu] == 1);
    counter_phase[cpu] = 0;
    *wall = sample_wall;
    return sample_iowait;
}
""" + reference + r"""
/* cpufreq.h exposes this wrapper only when CONFIG_CPU_FREQ is enabled. */
#ifdef CONFIG_CPU_FREQ
u64 get_cpu_idle_time(unsigned int cpu, u64 *wall, int io)
{ return reference_cpu_idle_time(cpu, wall, io); }
#endif
#include "gov.h"
""" + src + r"""
int main(void)
{
    struct pmp_floor f = { .primed = true, .cpu_idle = {100,100}, .cpu_wall = {1000,1000} };
    unsigned int pct = 0, sum = 0;
    pmp_floor_sample_cpus(&f, 30000000, &pct, &sum);
    assert(pct == 100 && sum == 200 && gets == 2 && puts == 2 && !refs);
    present = false; pct = sum = 0; f.cpu_wall[0] = f.cpu_wall[1] = 1000;
    pmp_floor_sample_cpus(&f, 30000000, &pct, &sum);
    assert(pct == 100 && sum == 200 && puts == 2 && !refs);
    present = remove_on_get = true; pct = sum = 0; f.cpu_wall[0] = f.cpu_wall[1] = 1000;
    pmp_floor_sample_cpus(&f, 30000000, &pct, &sum);
    assert(pct == 100 && sum == 200 && puts == 3 && !refs);
    online[1] = false; f.cpu_wall[1] = 1000;
    pmp_floor_sample_cpus(&f, 30000000, &pct, &sum);
    assert(f.cpu_wall[1] == 0);
    online[1] = true; pct = sum = 0;
    pmp_floor_sample_cpus(&f, 30000000, &pct, &sum);
    assert(pct == 0 && sum == 0 && f.cpu_wall[1] == 1030 && !locked && !refs);
    const u64 vectors[][3] = {
        {0, 0, 1030}, {60, 40, 1030}, {UINT64_MAX, 0, UINT64_MAX},
        {UINT64_MAX, 1, 1030}, {1, UINT64_MAX, 1030},
        {UINT64_MAX, UINT64_MAX, 1030}, {0, UINT64_MAX, 0},
        {UINT64_MAX - 10, 20, UINT64_MAX},
    };
    for (unsigned int i = 0; i < sizeof(vectors) / sizeof(vectors[0]); i++) {
        sample_idle = vectors[i][0]; sample_iowait = vectors[i][1]; sample_wall = vectors[i][2];
        u64 wall;
        cpus_read_lock();
        u64 expected = reference_cpu_idle_time(0, &wall, 0);
        cpus_read_unlock();
        f.primed = false; pct = sum = 0;
        pmp_floor_sample_cpus(&f, 30000000, &pct, &sum);
        for (unsigned int cpu = 0; cpu < 2; cpu++)
            assert(f.cpu_idle[cpu] == expected && f.cpu_wall[cpu] == wall && !counter_phase[cpu]);
    }
    return 0;
}
"""
    with tempfile.TemporaryDirectory() as d:
        d = Path(d)
        (d / 'gov.h').write_text(HDR.read_text())
        (d / 'sample.c').write_text(harness)
        for config, flags in [('no-cpufreq', []), ('cpufreq', ['-DCONFIG_CPU_FREQ'])]:
            subprocess.run([os.environ.get('CC', 'cc'), '-std=gnu11', '-Wall', '-Wextra',
                            '-Werror', '-fsanitize=undefined', '-fno-sanitize-recover=all',
                            *flags, str(d / 'sample.c'), '-o', str(d / 'sample')], check=True)
            subprocess.run([str(d / 'sample')], check=True)
            print(f'pmp-floor: {config} referenced sampling/counter accounting passed')
    print('pmp-floor: referenced sampling, removal and hotplug passed')


HOTPLUG_HARNESS = r"""
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>
#define NCPU 4
#define for_each_possible_cpu(cpu) for ((cpu) = 0; (cpu) < NCPU; (cpu)++)
#define for_each_online_cpu(cpu) for_each_possible_cpu(cpu) if (cpu_online(cpu))
#define __percpu
#define READ_ONCE(x) (x)
#define xchg(p, v) __atomic_exchange_n((p), (v), __ATOMIC_SEQ_CST)
#define container_of(p, t, m) ((t *)((char *)(p) - offsetof(t, m)))
#define hlist_entry_safe(p, t, m) ((p) ? container_of(p, t, m) : NULL)
#define per_cpu_ptr(p, cpu) (&(p)[cpu])
#define msecs_to_jiffies(ms) (ms)
#define PMP_FLOOR_SAMPLE_MS 30
struct hlist_node { int unused; };
struct workqueue_struct { int unused; } wq_, *system_freezable_power_efficient_wq = &wq_;
struct delayed_work { bool pending; int cpu; };
struct pmp_floor_idle { struct delayed_work work; void *f; };
struct pmp_floor {
	bool enabled, stopped, suspended, faulted, primed;
	unsigned long next_sample;
	int lock;
	bool fw_demand;
	struct { bool raised; } gov;
	unsigned int gpu_pct;
	struct { unsigned int gpu_busy_pct; } cfg;
	struct delayed_work work;
	struct pmp_floor_idle *idle;
	struct hlist_node hp_node;
	int hp_state;
};
static bool online[NCPU], read_locked, hotplug_held, registered;
static int fired[NCPU], removes;
static bool pmp_floor_fw_demand(struct pmp_floor *f) { return f->fw_demand; }
static unsigned long jiffies, samples;
#define time_after_eq(a, b) ((long)((a) - (b)) >= 0)
static void mutex_lock(int *lock) { assert(!*lock); *lock = 1; }
static void mutex_unlock(int *lock) { assert(*lock); *lock = 0; }
static bool apple_sleep_pmp_sram_ok(void) { return true; }
static void pmp_floor_sample(struct pmp_floor *f) { samples++; f->primed = true; }
static void cpus_read_lock(void) { assert(!read_locked && !hotplug_held); read_locked = true; }
static void cpus_read_unlock(void) { assert(read_locked); read_locked = false; }
static bool cpu_online(unsigned int cpu) { assert(read_locked); return online[cpu]; }
static bool queue_delayed_work_on(int cpu, struct workqueue_struct *wq, struct delayed_work *w, unsigned long d)
{ (void)wq; (void)d; if (w->pending) return false; w->pending = true; w->cpu = cpu; return true; }
static bool queue_delayed_work(struct workqueue_struct *wq, struct delayed_work *w, unsigned long d)
{ return queue_delayed_work_on(-1, wq, w, d); }
static bool cancel_delayed_work(struct delayed_work *w) { bool was = w->pending; w->pending = false; return was; }
static void cpuhp_state_remove_instance_nocalls(int state, struct hlist_node *n)
{ assert(state == 7 && registered); (void)n; registered = false; removes++; }
static void cpuhp_remove_multi_state(int state) { assert(state == 7 && !registered); }
"""


def hotplug_checks():
    # Failure modes: a CPU that comes online after the last pmp_floor_queue()
    # never gets a sampler (only it busy => the floor never rises), an
    # outgoing CPU's sampler survives (its timer migrates), a callback takes
    # the CPU hotplug lock it already runs under, callbacks after stop.
    src = FLOOR_SRC.read_text() + '\n' + SRC.read_text()
    fns = ''.join(block(src, f) for f in ('static bool pmp_floor_cancel_idle(',
                                          'static void pmp_floor_queue(',
                                          'static void pmp_floor_run(',
                                          'static int pmp_floor_cpu_online(',
                                          'static int pmp_floor_cpu_offline(',
                                          'static void pmp_floor_hp_remove('))
    stop = block(src, 'static void pmp_floor_stop(')
    assert stop.index('pmp_floor_hp_remove(f);') < stop.index('pmp_floor_cancel(f);')
    probe = block(src, 'static int pmp_floor_probe(')
    assert 'cpuhp_state_add_instance_nocalls(f->hp_state, &f->hp_node)' in probe
    assert 'devm_add_action_or_reset(dev, pmp_floor_hp_remove_action, f)' in probe
    main = r"""
/* The hotplug core: callbacks run on the CPU with CPU hotplug held. */
static void cpu_up(struct pmp_floor *f, unsigned int cpu)
{ online[cpu] = true; if (registered) { hotplug_held = true; pmp_floor_cpu_online(cpu, &f->hp_node); hotplug_held = false; } }
static void cpu_down(struct pmp_floor *f, unsigned int cpu)
{ if (registered) { hotplug_held = true; pmp_floor_cpu_offline(cpu, &f->hp_node); hotplug_held = false; } online[cpu] = false; }
/* A deferrable timer fires only on its own CPU while that CPU runs. */
static void run_only(struct pmp_floor *f, unsigned int cpu)
{ struct delayed_work *w = &f->idle[cpu].work; if (w->pending && w->cpu == (int)cpu) { w->pending = false; fired[cpu]++; } }
int main(void)
{
	struct pmp_floor_idle idle[NCPU] = {0};
	struct pmp_floor f = { .enabled = true, .idle = idle, .hp_state = 7,
		.cfg.gpu_busy_pct = 40 };
	/* A qualifying first GPU sample needs another timed sample on idle CPUs. */
	f.gpu_pct = 60;
	jiffies = 30;
	pmp_floor_run(&f);
	assert(samples == 1 && f.work.pending);
	pmp_floor_run(&f);
	jiffies = 59;
	pmp_floor_run(&f);
	assert(samples == 1);
	jiffies = 60;
	pmp_floor_run(&f);
	assert(samples == 2);
	/* Early timed work sees the newest report even before a due sample. */
	f.work.pending = false;
	f.gpu_pct = 0;
	f.fw_demand = true;
	jiffies = 61;
	pmp_floor_run(&f);
	assert(samples == 2 && f.work.pending);
	f.fw_demand = false;
	pmp_floor_queue(&f);
	assert(f.work.pending);
	f.gpu_pct = 0;
	/* A firmware report may have queued this timer concurrently. */
	pmp_floor_queue(&f);
	assert(f.work.pending);
	f.work.pending = false;
	registered = true;
	online[0] = true;				/* CPU0 only, at admission */
	pmp_floor_queue(&f);
	assert(idle[0].work.pending && !idle[1].work.pending && !f.work.pending);
	cpu_up(&f, 1);					/* online while idle */
	assert(idle[1].work.pending && idle[1].work.cpu == 1);
	run_only(&f, 1);				/* control: only the new CPU is busy */
	assert(fired[1] == 1 && fired[0] == 0);
	pmp_floor_queue(&f);				/* its sampler re-arms itself */
	assert(idle[1].work.pending && idle[0].work.pending);
	cpu_down(&f, 1);				/* outgoing CPU: sampler dropped */
	assert(!idle[1].work.pending);
	pmp_floor_queue(&f);
	assert(!idle[1].work.pending && idle[0].work.pending);
	f.gov.raised = true; pmp_floor_queue(&f);	/* raised: regular worker only */
	assert(!idle[0].work.pending && f.work.pending);
	cpu_up(&f, 2);					/* extra sampler while raised is harmless */
	f.gov.raised = false; f.work.pending = false; idle[2].work.pending = false;
	f.enabled = false; cpu_up(&f, 3);		/* not admitted/enabled: nothing armed */
	assert(!idle[3].work.pending);
	f.enabled = true; f.stopped = true;
	pmp_floor_hp_remove(&f); pmp_floor_hp_remove(&f);
	assert(removes == 1 && f.hp_state == -1);
	cpu_down(&f, 3); cpu_up(&f, 3);			/* no callbacks after stop */
	assert(!idle[3].work.pending);
	printf("pmp-floor: CPU hotplug sampler coverage passed\n");
	return 0;
}
"""
    mutants = {
        'online-not-armed': ('if (READ_ONCE(f->enabled) && !READ_ONCE(f->stopped)',
                             'if (0 && READ_ONCE(f->enabled) && !READ_ONCE(f->stopped)'),
        'offline-kept': ('cancel_delayed_work(&per_cpu_ptr(f->idle, cpu)->work);\n\treturn 0;',
                         '(void)cpu;\n\treturn 0;'),
    }
    with tempfile.TemporaryDirectory() as d:
        d = Path(d)
        for name, (old, new) in [('production', ('', ''))] + list(mutants.items()):
            body = fns
            if old:
                assert body.count(old) == 1, name
                body = body.replace(old, new)
            (d / 'hp.c').write_text(HOTPLUG_HARNESS + body + main)
            subprocess.run([os.environ.get('CC', 'cc'), '-std=gnu11', '-Wall', '-Wextra', '-Werror',
                            '-Wno-unused-function', '-fsanitize=undefined', '-fno-sanitize-recover=all',
                            *([] if name == 'production' else ['-Wno-unused']),
                            str(d / 'hp.c'), '-o', str(d / 'hp')], check=True)
            r = subprocess.run([str(d / 'hp')], capture_output=True, text=True)
            if name == 'production':
                assert r.returncode == 0, r.stderr
                print(r.stdout.strip())
            else:
                assert r.returncode != 0, f'hotplug mutant {name} survived'
                print(f'pmp-floor: hotplug mutant {name} killed')


START_HARNESS = r"""
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#define BIT_ULL(x) (1ULL << (x))
#define u8 uint8_t
#define u64 unsigned long long
#define __iomem
#define HZ 100
#define EINVAL 22
#define EIO 5
#define EBUSY 16
#define EAGAIN 11
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define PMP_REPORT_READY 0x1
#define IORESOURCE_MEM 0x200
#define lockdep_assert_held(l) assert(*(l))
#define container_of(p, t, m) ((t *)((char *)(p) - offsetof(t, m)))
#define to_delayed_work(w) container_of(w, struct delayed_work, work)
#define WRITE_ONCE(x, v) ((x) = (v))
#define dev_warn(d, ...) (warns++, (void)(d))
#define dev_info(d, ...) (infos++, (void)(d))
#define dev_dbg(d, ...) ((void)(d))
#include "gov.h"
struct work_struct { int unused; };
struct workqueue_struct { int unused; } wq_, *system_freezable_power_efficient_wq = &wq_;
struct delayed_work { struct work_struct work; bool pending; };
struct device { int unused; };
struct device_node { int unused; };
struct resource { u64 size; };
struct apple_pmp_report_offsets { unsigned int status, actual, tgt_read; bool devices_ordered, floor_ordered_slots; };
struct apple_pmp_report { void __iomem *base; const struct apple_pmp_report_offsets *offsets; };
struct pmp_floor {
	struct apple_pmp_report *rep;
	struct device *dev;
	struct device_node *pmp;
	void __iomem *update, *other[PMP_FLOOR_CLIENTS_MAX - 1], *state;
	unsigned int others;
	int lock;
	struct delayed_work start_work;
	struct pmp_floor_gov_cfg cfg;
	struct pmp_floor_layout layout;
	u64 on;
	bool all, admitted, enabled, stopped, suspended;
	const char *why;
	unsigned int start_polls;
	u64 initial, word, resp[4], ps_mask, ps_claimed;
};
static int warns, infos, queued, primes;
static bool fw_valid = true;
static bool invalidate_on_claim;
static u64 group;
static unsigned int fail_id;
static bool apple_pmp_report_fw_valid(const struct apple_pmp_report *r)
{
	(void)r;
	return fw_valid;
}
static u64 get_unaligned_le64(const u8 *p)
{
	return pmp_floor_le32(p) | ((u64)pmp_floor_le32(p + 4) << 32);
}
static int apple_pmp_report_set_state(struct apple_pmp_report *r, unsigned int id,
				      bool enable, bool no_ack)
{
	u64 *req = r->base + r->offsets->tgt_read;

	assert(no_ack != enable);
	if (enable) {
		*req |= BIT_ULL(id);
		if (invalidate_on_claim)
			fw_valid = false;
	} else {
		*req &= ~BIT_ULL(id);
	}
	return enable && id == fail_id ? -EIO : 0;
}
static u64 regs[0x30000 / 8];
static unsigned char sdev[14 * PMP_FLOOR_REC_SIZE], srng[2 * PMP_FLOOR_RANGE_SIZE];
static struct resource res = { 0x30000 };
static struct device fdev;
static struct device_node fpmp;
static u64 readq(const void __iomem *a) { return *(const u64 *)a; }
static bool apple_sleep_pmp_sram_ok(void) { return true; }
static void mutex_lock(int *l) { assert(!*l); *l = 1; }
static void mutex_unlock(int *l) { assert(*l); *l = 0; }
static bool queue_delayed_work(struct workqueue_struct *wq, struct delayed_work *w, unsigned long d)
{ (void)wq; (void)d; queued++; if (w->pending) return false; w->pending = true; return true; }
static struct device *to_platform_device(struct device *d) { return d; }
static struct resource *platform_get_resource(struct device *d, unsigned int t, unsigned int n)
{ assert(d == &fdev && t == IORESOURCE_MEM && !n); return &res; }
static u64 resource_size(const struct resource *r) { return r->size; }
static const void *of_get_property(const struct device_node *np, const char *name, int *len)
{
	assert(np == &fpmp);
	if (!strcmp(name, "apple,tunable-soc-device-ps-group")) {
		*len = sizeof(group);
		return group ? &group : NULL;
	}
	if (!strcmp(name, "apple,tunable-soc-device")) { *len = sizeof(sdev); return sdev; }
	assert(!strcmp(name, "apple,tunable-ptd-range"));
	*len = sizeof(srng);
	return srng;
}
static void pmp_floor_prime(struct pmp_floor *f) { (void)f; primes++; }
static void pmp_floor_queue(struct pmp_floor *f) { (void)f; }
static void put32(unsigned char *p, unsigned int v) { for (int i = 0; i < 4; i++) p[i] = v >> (8 * i); }
"""

START_MAIN = r"""
static const struct apple_pmp_report_offsets offs = {
	.status = 0x10, .actual = 0x2080, .tgt_read = 0x2000,
	.devices_ordered = true, .floor_ordered_slots = true,
};
/* T6030: ID-ordered records, but the legacy floor admission. */
static const struct apple_pmp_report_offsets offs_t6030 = { .status = 0x10, .devices_ordered = true };
/* T602x: the T6031 apertures and ordered slots, without the record-ID order. */
static const struct apple_pmp_report_offsets offs_t602x = {
	.status = 0x10, .actual = 0x2080, .tgt_read = 0x2000, .floor_ordered_slots = true,
};
static struct apple_pmp_report rep = { regs, &offs };
static struct pmp_floor f;

/* T6031-shaped: E, PACC0, PACC1 and AGX own SOC-DEV-DVFS entries 0..3. */
static void reset(void)
{
	static const char *names[] = { "EACC", "PACC0", "PACC1", "AGX" };

	memset(sdev, 0, sizeof(sdev));
	memset(srng, 0, sizeof(srng));
	memset(regs, 0, sizeof(regs));
	for (int i = 0; i < 14; i++)
		put32(sdev + i * PMP_FLOOR_REC_SIZE, i + 1);
	for (int i = 0; i < 4; i++) {
		memcpy(sdev + (10 + i) * PMP_FLOOR_REC_SIZE + PMP_FLOOR_REC_NAME, names[i], strlen(names[i]));
		put32(sdev + (10 + i) * PMP_FLOOR_REC_SIZE + PMP_FLOOR_REC_DVFS, 2);
	}
	put32(srng, PMP_FLOOR_STATE_RANGE);
	put32(srng + PMP_FLOOR_RANGE_BASE, 8);
	put32(srng + PMP_FLOOR_RANGE_COUNT, 4);
	memcpy(srng + PMP_FLOOR_RANGE_NAME, "DVFS-STATE", 10);
	put32(srng + PMP_FLOOR_RANGE_SIZE, PMP_FLOOR_CPU_RANGE);
	put32(srng + PMP_FLOOR_RANGE_SIZE + PMP_FLOOR_RANGE_BASE, 0x210);
	put32(srng + PMP_FLOOR_RANGE_SIZE + PMP_FLOOR_RANGE_COUNT, 48);
	memcpy(srng + PMP_FLOOR_RANGE_SIZE + PMP_FLOOR_RANGE_NAME, "SOC-DEV-DVFS", 12);
	memset(&f, 0, sizeof(f));
	rep.offsets = &offs;
	f.rep = &rep;
	f.dev = &fdev;
	f.pmp = &fpmp;
	f.all = true;
	group = fail_id = 0;
	fw_valid = true;
	invalidate_on_claim = false;
	warns = infos = queued = primes = 0;
}

/* One run of the start worker, as the workqueue would. */
static void poll(void)
{
	f.start_work.pending = false;
	pmp_floor_start_work(&f.start_work.work);
	assert(!f.lock);
}

int main(void)
{
	/* READY, then DVFS-STATE[0] valid only on the fourth poll: retried, then admitted. */
	reset();
	regs[0x10 / 8] = PMP_REPORT_READY;
	for (int i = 0; i < 3; i++) {
		poll();
		assert(!f.admitted && !f.why && f.start_work.pending && f.start_polls == (unsigned int)i + 1);
	}
	/* Still transient: resume's re-arm condition holds, nothing terminal recorded. */
	assert(!f.stopped && !f.admitted && !f.why);
	regs[0x80 / 8] = 0x1234;
	poll();
	assert(f.admitted && f.enabled && !f.why && !f.start_work.pending && !warns && infos == 1);
	assert(f.layout.clients == 3 && f.others == 2 && primes == 1 && f.resp[0] == 0x1234);
	assert((char *)f.update == (char *)regs + 0x11088);
	assert((char *)f.other[0] == (char *)regs + 0x11080 && (char *)f.other[1] == (char *)regs + 0x11090);

	/* Keep pending and acknowledged requests owned by other clients. */
	reset();
	group = 0x3c00;
	regs[offs.status / 8] = PMP_REPORT_READY;
	regs[0x80 / 8] = 0x1234;
	regs[offs.actual / 8] = BIT_ULL(10);
	regs[offs.tgt_read / 8] = BIT_ULL(11);
	poll();
	assert(f.admitted && f.ps_mask == 0x1c00 && f.ps_claimed == BIT_ULL(12));
	pmp_floor_unclaim_ps(&f);
	assert(!f.ps_claimed && regs[offs.tgt_read / 8] == BIT_ULL(11));

	/* The last request takes effect but its ACK times out. Roll back all three. */
	reset();
	group = 0x3c00;
	regs[offs.status / 8] = PMP_REPORT_READY;
	regs[0x80 / 8] = 0x1234;
	fail_id = 12;
	poll();
	assert(!f.admitted && warns == 1 && !f.ps_claimed && !regs[offs.tgt_read / 8]);

	/* READY but DVFS-STATE[0] never valid: refused only once the polls run out. */
	reset();
	regs[0x10 / 8] = PMP_REPORT_READY;
	for (unsigned int i = 1; i < PMP_FLOOR_START_POLLS; i++) {
		poll();
		assert(!f.why && f.start_work.pending);
	}
	poll();
	assert(!f.admitted && f.why && !strcmp(f.why, "DVFS-STATE not ready"));
	assert(!f.start_work.pending && warns == 1 && f.start_polls == PMP_FLOOR_START_POLLS);

	/* Never READY: the existing bound and reason. */
	reset();
	for (unsigned int i = 0; i < PMP_FLOOR_START_POLLS; i++)
		poll();
	assert(!f.admitted && f.why && !strcmp(f.why, "PMP never reported READY") && warns == 1);

	/* Stale SRAM READY with invalid firmware must not admit. */
	reset();
	fw_valid = false;
	regs[0x10 / 8] = PMP_REPORT_READY;
	regs[0x80 / 8] = 0x1234;
	for (unsigned int i = 0; i < PMP_FLOOR_START_POLLS; i++)
		poll();
	assert(!f.admitted && f.why && !strcmp(f.why, "PMP never reported READY") && warns == 1);

	/* Firmware invalidation mid-PS-claim unwinds claims and never admits. */
	reset();
	group = 0x3c00;
	regs[offs.status / 8] = PMP_REPORT_READY;
	regs[0x80 / 8] = 0x1234;
	invalidate_on_claim = true;
	poll();
	assert(!f.admitted && !f.enabled && !f.ps_claimed && !regs[offs.tgt_read / 8]);
	assert(f.start_work.pending && f.start_polls == 1);

	/* A table error is terminal at once, even with DVFS-STATE not yet valid. */
	reset();
	regs[0x10 / 8] = PMP_REPORT_READY;
	put32(sdev + 10 * PMP_FLOOR_REC_SIZE + PMP_FLOOR_REC_DVFS, 0);
	poll();
	assert(!f.admitted && f.why && !strcmp(f.why, "SOC-DEV-DVFS entries not owned by the CPU clients"));
	assert(!f.start_work.pending && warns == 1 && f.start_polls == 0);

	/* T6030 keeps the legacy contract: EACC alone is not EACC0, selectors are ignored. */
	reset();
	rep.offsets = &offs_t6030;
	regs[0x10 / 8] = PMP_REPORT_READY;
	regs[0x80 / 8] = 0x1234;
	poll();
	assert(!f.admitted && f.why && !strcmp(f.why, "CPU clients EACC0/PACC0 not named once"));
	reset();
	rep.offsets = &offs_t6030;
	regs[0x10 / 8] = PMP_REPORT_READY;
	regs[0x80 / 8] = 0x1234;
	memcpy(sdev + 10 * PMP_FLOOR_REC_SIZE + PMP_FLOOR_REC_NAME, "EACC0", 5);
	put32(sdev + 10 * PMP_FLOOR_REC_SIZE + PMP_FLOOR_REC_DVFS, 0);
	poll();
	assert(f.admitted && !f.why && f.layout.clients == 3);

	/*
	 * J414c (T6021): seven records without a DVFS slot, then EACC0, PACC0,
	 * PACC1 and AGX. Its PS group holds both P clusters but not EACC0: the
	 * word goes to all three entries, and only the P clusters are claimed.
	 */
	reset();
	memset(sdev, 0, sizeof(sdev));
	{
		static const char *names[] = { "DCS", "AMCC", "IOA0", "IOA1", "IOA2", "IOA3", "IOA6",
					       "EACC0", "PACC0", "PACC1", "AGX", "ANE0", "ISP0", "DISP0" };

		for (int i = 0; i < 14; i++) {
			put32(sdev + i * PMP_FLOOR_REC_SIZE, i + 1);
			memcpy(sdev + i * PMP_FLOOR_REC_SIZE + PMP_FLOOR_REC_NAME, names[i], strlen(names[i]));
			if (i >= 7)
				put32(sdev + i * PMP_FLOOR_REC_SIZE + PMP_FLOOR_REC_DVFS, i == 12 ? 1 : 2);
		}
	}
	rep.offsets = &offs_t602x;
	group = 0x07fffe01e3ffff00ULL;
	regs[offs_t602x.status / 8] = PMP_REPORT_READY;
	regs[0x80 / 8] = 0x1234;
	poll();
	assert(f.admitted && !f.why && f.layout.clients == 3 && f.others == 2 && !warns);
	assert((char *)f.update == (char *)regs + 0x11088);
	assert((char *)f.other[0] == (char *)regs + 0x11080 && (char *)f.other[1] == (char *)regs + 0x11090);
	assert(f.ps_mask == (BIT_ULL(8) | BIT_ULL(9)) && f.ps_claimed == f.ps_mask);
	assert(regs[offs_t602x.tgt_read / 8] == f.ps_mask);

	printf("pmp-floor: start worker transient DVFS-STATE retry passed\n");
	return 0;
}
"""


def start_checks():
    # Failure modes: READY with DVFS-STATE[0] still 0 ends admission for the
    # boot (no retry, f->why blocks resume), the retry is unbounded, or a
    # table error becomes retryable.
    src = FLOOR_SRC.read_text() + '\n' + SRC.read_text()
    polls = re.search(r'#define PMP_FLOOR_START_POLLS\s+(\d+)', src).group(1)
    fns = ''.join(block(src, f) for f in ('static void pmp_floor_read_state(',
                                          'static int pmp_floor_admit(',
                                          'static void pmp_floor_unclaim_ps(struct pmp_floor *f)\n{',
                                          'static int pmp_floor_claim_ps(struct pmp_floor *f)\n{',
                                          'static void pmp_floor_start_work('))
    mutants = {
        'transient-terminal': ('\t\tif (!f->resp[0])\n\t\t\treturn -EAGAIN;',
                               '\t\tif (!f->resp[0])\n\t\t\treturn -EIO;'),
        'no-retry': ('if (ret == -EAGAIN) {', 'if (status != PMP_REPORT_READY) {'),
        'unbounded': ('if (++f->start_polls >= PMP_FLOOR_START_POLLS) {',
                      'if (++f->start_polls >= PMP_FLOOR_START_POLLS * 2) {'),
        'unordered-admit': ('&f->layout, rep->offsets->floor_ordered_slots);', '&f->layout, false);'),
        # Gate the 27.2 rules on record order, which also takes T6030.
        'devices-ordered-admit': ('&f->layout, rep->offsets->floor_ordered_slots);',
                                  '&f->layout, rep->offsets->devices_ordered);'),
    }
    with tempfile.TemporaryDirectory() as d:
        d = Path(d)
        (d / 'gov.h').write_text(HDR.read_text())
        for name, (old, new) in [('production', ('', ''))] + list(mutants.items()):
            body = fns
            if old:
                assert body.count(old) == 1, name
                body = body.replace(old, new)
            (d / 'st.c').write_text(START_HARNESS + f'#define PMP_FLOOR_START_POLLS {polls}\n' +
                                    body + START_MAIN)
            subprocess.run([os.environ.get('CC', 'cc'), '-std=gnu11', '-Wall', '-Wextra', '-Werror',
                            '-Wno-unused-function', '-fsanitize=address,undefined',
                            '-fno-sanitize-recover=all', str(d / 'st.c'), '-o', str(d / 'st')],
                           check=True)
            r = subprocess.run([str(d / 'st')], capture_output=True, text=True)
            if name == 'production':
                assert r.returncode == 0, r.stderr
                print(r.stdout.strip())
            else:
                assert r.returncode != 0, f'start mutant {name} survived'
                print(f'pmp-floor: start mutant {name} killed')


FW_ACCOUNT_HARNESS = r"""
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#define BIT_ULL(x) (1ULL << (x))
#define u32 uint32_t
#define u64 uint64_t
#define NCPU 2
#define for_each_possible_cpu(cpu) for ((cpu) = 0; (cpu) < NCPU; (cpu)++)
#define per_cpu_ptr(p, cpu) (&(p)[cpu])
#define msecs_to_jiffies(ms) (ms)
#define PMP_FLOOR_SAMPLE_MS 30
#define lockdep_assert_held(l) assert(*(l))
#define spin_lock_irqsave(l, flags) do { (void)(l); (flags) = 0; } while (0)
#define spin_unlock_irqrestore(l, flags) do { (void)(l); (void)(flags); } while (0)
#include "gov.h"
struct workqueue_struct { int unused; } wq_, *system_freezable_power_efficient_wq = &wq_;
struct delayed_work { bool pending; };
struct pmp_floor_idle { struct delayed_work work; void *f; };
struct pmp_floor {
	int lock;
	struct { unsigned int gpu_busy_pct; } cfg;
	struct delayed_work work;
	struct pmp_floor_idle *idle;
	u64 fw_busy_ns, fw_admitted, fw_end, fw_span;
	unsigned int fw_gpu_pct;
	bool fw_active;
};
static struct {
	int lock;
	bool busy;
	u64 since, busy_ns, edges;
	struct pmp_floor *wake;
} pmp_floor_gpu;
static u64 mock_fw_now;
static u32 mock_arch_rate = 1000;
static u64 pmp_floor_fw_now(void) { return mock_fw_now; }
static u32 arch_timer_get_rate(void) { return mock_arch_rate; }
static bool cancel_delayed_work(struct delayed_work *w)
{ bool was = w->pending; w->pending = false; return was; }
static bool queue_delayed_work(struct workqueue_struct *wq, struct delayed_work *w, unsigned long d)
{ (void)wq; (void)d; if (w->pending) return false; w->pending = true; return true; }
"""


SLEEP_HARNESS = r"""
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#define BIT_ULL(x) (1ULL << (x))
#define u64 unsigned long long
#define __iomem
#define NSEC_PER_MSEC 1000000ULL
#define WRITE_ONCE(x, v) ((x) = (v))
#define lockdep_assert_held(l) assert(*(l))
#define div_u64(a, b) ((a) / (b))
#define dev_dbg(d, ...) ((void)(d))
#define dev_warn(d, ...) (warns++, (void)(d))
#define __ratelimit(r) (!(r))
#include "gov.h"
struct device { void *drvdata; };
struct delayed_work { bool pending; };
struct workqueue_struct { int unused; } wq_, *system_freezable_power_efficient_wq = &wq_;
struct apple_pmp_report_offsets { unsigned int tgt_read; };
struct apple_pmp_report { char *base; const struct apple_pmp_report_offsets *offsets; struct pmp_floor *floor; };
struct pmp_floor {
	struct apple_pmp_report *rep;
	struct device *dev;
	void __iomem *update, *other[PMP_FLOOR_CLIENTS_MAX - 1];
	unsigned int others;
	int lock, rs;
	struct delayed_work start_work;
	struct pmp_floor_gov gov;
	u64 word, writes, superseded, confirm_since, drops, raised_at, held_ns, ps_claimed, ps_reclaimed;
	bool confirm, confirm_raise, confirm_drop, admitted, stopped, suspended, sleep_raised;
	const char *why;
};
static int warns, primes, queues, claims, cancels;
static u64 clock_ns, regs[0x12000 / 8];
static u64 ktime_get_ns(void) { return clock_ns += 1000000; }
static bool apple_sleep_pmp_sram_ok(void) { return true; }
static bool apple_pmp_report_fw_valid(const struct apple_pmp_report *r) { (void)r; return true; }
static u64 readq(const void __iomem *a) { return *(const u64 *)a; }
static void writeq(u64 v, void __iomem *a) { *(u64 *)a = v; }
static void mutex_lock(int *l) { assert(!*l); *l = 1; }
static void mutex_unlock(int *l) { assert(*l); *l = 0; }
static void pmp_floor_fw_enable(struct pmp_floor *f, bool on) { (void)f; (void)on; }
static bool queue_delayed_work(struct workqueue_struct *wq, struct delayed_work *w, unsigned long d)
{ (void)wq; (void)d; w->pending = true; return true; }
static void pmp_floor_prime(struct pmp_floor *f) { (void)f; primes++; }
static void pmp_floor_queue(struct pmp_floor *f) { assert(!f->suspended); queues++; }
static void pmp_floor_cancel(struct pmp_floor *f) { (void)f; cancels++; }
static void *dev_get_drvdata(struct device *d) { return d->drvdata; }
static int apple_pmp_report_set_state(struct apple_pmp_report *r, unsigned int id, bool en, bool no_ack)
{ assert(en && !no_ack); *(u64 *)(r->base + r->offsets->tgt_read) |= BIT_ULL(id); claims++; return 0; }
"""

SLEEP_MAIN = r"""
#define ON 0x2003000300000000ULL
#define PSREQ regs[0x2000 / 8]
#define CLIENT(i) regs[(0x11080 + 8 * (i)) / 8]
static const struct apple_pmp_report_offsets offs = { .tgt_read = 0x2000 };
static struct apple_pmp_report rep = { (char *)regs, &offs, NULL };
static struct device dev = { &rep };
static struct pmp_floor f;
static bool all_are(u64 w) { return CLIENT(0) == w && CLIENT(1) == w && CLIENT(2) == w; }

int main(void)
{
	/* J414c-shaped: three CPU clients raised by demand, PS bits 8 and 9 claimed. */
	f.rep = &rep; f.dev = &dev; rep.floor = &f;
	f.update = &CLIENT(1); f.other[0] = &CLIENT(0); f.other[1] = &CLIENT(2); f.others = 2;
	f.admitted = true; f.ps_claimed = 0x300; PSREQ = 0x60003300;
	CLIENT(0) = CLIENT(1) = CLIENT(2) = f.word = ON; f.writes = 1; f.gov.raised = true;

	/* Suspend publishes the valid level 0 to every client and stops the governor. */
	assert(!apple_pmp_report_suspend(&dev));
	assert(f.suspended && !f.gov.raised && all_are(PMP_FLOOR_VALID) && f.drops == 1 && cancels == 1);
	/* Deep: the commit cleared SOC-DEV-PS-REQ and the replay did not restore it: claim both again. */
	PSREQ = 0x60003000;
	assert(!apple_pmp_report_resume(&dev));
	assert(!f.suspended && PSREQ == 0x60003300 && f.ps_reclaimed == 2 && claims == 2 && !warns);
	assert(primes == 1 && queues == 1 && all_are(PMP_FLOOR_VALID));
	/* s2idle, or a deep wake whose replay restored them: nothing claimed. */
	assert(!apple_pmp_report_suspend(&dev) && !apple_pmp_report_resume(&dev));
	assert(f.ps_reclaimed == 2 && claims == 2 && primes == 2 && queues == 2);
	/* One lost bit: only that one. */
	assert(!apple_pmp_report_suspend(&dev));
	PSREQ &= ~BIT_ULL(9);
	assert(!apple_pmp_report_resume(&dev));
	assert(f.ps_reclaimed == 3 && claims == 3 && PSREQ == 0x60003300);
	/* A floor that was never admitted claims nothing; a stopped one neither. */
	f.admitted = false;
	assert(!apple_pmp_report_suspend(&dev));
	PSREQ = 0;
	assert(!apple_pmp_report_resume(&dev) && claims == 3 && f.start_work.pending);
	f.admitted = true; f.stopped = true;
	assert(!apple_pmp_report_suspend(&dev) && !apple_pmp_report_resume(&dev) && claims == 3);
	printf("pmp-floor: sleep release and PS re-claim passed\n");
	return 0;
}
"""


def sleep_checks():
    # Failure modes: suspend leaves the floor up, resume never re-asserts a PS
    # request a deep sleep's commit cleared (the P clusters then ignore the
    # floor), resume re-claims bits the PMP still has, or claims for a floor
    # that is not admitted or already stopped.
    src = FLOOR_SRC.read_text() + '\n' + SRC.read_text()
    fns = ''.join(block(src, f) for f in ('static void pmp_floor_write(',
                                          'static void pmp_floor_expect(',
                                          'static void pmp_floor_release(',
                                          'static void pmp_floor_reclaim_ps(',
                                          'static int apple_pmp_report_suspend(',
                                          'static int apple_pmp_report_resume('))
    mutants = {
        'no-reclaim': ('\t\tpmp_floor_reclaim_ps(f);\n', '\t\t(void)f;\n'),
        'reclaim-all': ('lost = f->ps_claimed & ~readq(', 'lost = f->ps_claimed | 0 * readq('),
        'reclaim-unadmitted': ('if (f->admitted && !f->stopped)\n\t\tpmp_floor_reclaim_ps(f);',
                               'if (!f->stopped)\n\t\tpmp_floor_reclaim_ps(f);'),
        'suspend-keeps-floor': ('\t\tpmp_floor_release(f, ktime_get_ns(), "suspend");\n',
                                '\t\t(void)0;\n'),
    }
    with tempfile.TemporaryDirectory() as d:
        d = Path(d)
        (d / 'gov.h').write_text(HDR.read_text())
        for name, (old, new) in [('production', ('', ''))] + list(mutants.items()):
            body = fns
            if old:
                assert body.count(old) == 1, name
                body = body.replace(old, new)
            (d / 's.c').write_text(SLEEP_HARNESS + body + SLEEP_MAIN)
            subprocess.run([os.environ.get('CC', 'cc'), '-std=gnu11', '-Wall', '-Wextra', '-Werror',
                            '-Wno-unused-function', '-Wno-unused-parameter',
                            '-fsanitize=address,undefined', '-fno-sanitize-recover=all',
                            str(d / 's.c'), '-o', str(d / 's')], check=True)
            r = subprocess.run([str(d / 's')], capture_output=True, text=True)
            if name == 'production':
                assert r.returncode == 0, r.stdout + r.stderr
                print(r.stdout.strip())
            else:
                assert r.returncode != 0, f'sleep mutant {name} survived'
                print(f'pmp-floor: sleep mutant {name} killed')


def fw_account_checks():
    # Failure modes: duplicate endpoint or invalid/older report clears live GPU
    # demand, power-transition reset fails to clear live demand, invalid/duplicate
    # report credits busy_ns, or natural expiry is broken.
    src = FLOOR_SRC.read_text() + '\n' + SRC.read_text()
    fns = ''.join(block(src, f) for f in ('static bool pmp_floor_cancel_idle(',
                                          'static bool pmp_floor_fw_demand(',
                                          'void apple_pmp_floor_gpu_account(',
                                          'static u64 pmp_floor_gpu_busy_ns(',
                                          'static void pmp_floor_fw_enable('))
    main = r"""
int main(void)
{
	struct pmp_floor_idle idle[NCPU] = {0};
	struct pmp_floor f = {
		.lock = 1,
		.cfg.gpu_busy_pct = 40,
		.idle = idle,
	};
	unsigned int fw_pct = 0;
	u64 fw_busy = 0;

	pmp_floor_gpu.wake = &f;

	/* Admit at tick 2000 with a 1000 Hz counter. */
	mock_fw_now = 2000;
	mock_arch_rate = 1000;
	pmp_floor_fw_enable(&f, true);
	assert(f.fw_active && f.fw_admitted == 2000 && f.fw_span == 0);
	assert(!pmp_floor_fw_demand(&f));

	/* Deliver a valid 75% window [2100, 2200] at tick 2201. */
	idle[0].work.pending = true;
	mock_fw_now = 2201;
	apple_pmp_floor_gpu_account(2100, 2200, 1000, 75000000ULL, 75);
	assert(f.fw_span == 100 && f.fw_end == 2200 && f.fw_gpu_pct == 75);
	assert(f.fw_busy_ns == 75000000ULL);
	assert(!idle[0].work.pending && f.work.pending);
	assert(pmp_floor_fw_demand(&f));

	/* Duplicate endpoint start==end==2200 at tick 2202 must preserve demand. */
	f.work.pending = false;
	mock_fw_now = 2202;
	apple_pmp_floor_gpu_account(2200, 2200, 1000, 0, 0);
	assert(f.fw_span == 100 && f.fw_end == 2200 && f.fw_gpu_pct == 75);
	assert(f.fw_busy_ns == 75000000ULL && !f.work.pending);
	assert(pmp_floor_fw_demand(&f));

	/* Repeated identical window, older window, overlapping start, bad hz/pct/end. */
	mock_fw_now = 2203;
	apple_pmp_floor_gpu_account(2100, 2200, 1000, 75000000ULL, 0);
	apple_pmp_floor_gpu_account(2050, 2150, 1000, 10000000ULL, 10);
	apple_pmp_floor_gpu_account(2150, 2203, 1000, 10000000ULL, 10);
	apple_pmp_floor_gpu_account(2200, 2203, 2000, 1000000ULL, 10);
	apple_pmp_floor_gpu_account(2200, 2203, 1000, 1000000ULL, 101);
	apple_pmp_floor_gpu_account(2200, 2250, 1000, 1000000ULL, 10);
	apple_pmp_floor_gpu_account(2202, 2201, 1000, 0, 0);
	apple_pmp_floor_gpu_account(0, 0, 0, 0, 1);
	apple_pmp_floor_gpu_account(0, 0, 1000, 0, 0);
	assert(f.fw_span == 100 && f.fw_end == 2200 && f.fw_gpu_pct == 75);
	assert(f.fw_busy_ns == 75000000ULL);
	assert(pmp_floor_fw_demand(&f));

	/* Previous window remains live through tick 2299 and expires naturally at 2300. */
	mock_fw_now = 2299;
	assert(pmp_floor_fw_demand(&f));
	pmp_floor_gpu_busy_ns(&f, 0, NULL, &fw_pct, &fw_busy);
	assert(fw_pct == 75 && fw_busy == 75000000ULL);
	mock_fw_now = 2300;
	assert(!pmp_floor_fw_demand(&f));
	pmp_floor_gpu_busy_ns(&f, 0, NULL, &fw_pct, &fw_busy);
	assert(fw_pct == 0 && fw_busy == 75000000ULL);

	/* New live window [2200, 2300], then explicit all-zero power-transition reset. */
	mock_fw_now = 2301;
	apple_pmp_floor_gpu_account(2200, 2300, 1000, 80000000ULL, 80);
	assert(f.fw_span == 100 && f.fw_end == 2300 && f.fw_gpu_pct == 80);
	assert(f.fw_busy_ns == 155000000ULL && pmp_floor_fw_demand(&f));

	mock_fw_now = 2305;
	apple_pmp_floor_gpu_account(0, 0, 0, 0, 0);
	assert(f.fw_span == 0 && f.fw_gpu_pct == 0 && f.fw_busy_ns == 155000000ULL);
	assert(!pmp_floor_fw_demand(&f));
	pmp_floor_gpu_busy_ns(&f, 0, NULL, &fw_pct, &fw_busy);
	assert(fw_pct == 0 && fw_busy == 155000000ULL);

	/* Stale pre-reset window cannot resurrect demand; post-reset window succeeds. */
	mock_fw_now = 2306;
	apple_pmp_floor_gpu_account(2150, 2250, 1000, 50000000ULL, 90);
	assert(!pmp_floor_fw_demand(&f) && f.fw_busy_ns == 155000000ULL);

	mock_fw_now = 2401;
	apple_pmp_floor_gpu_account(2310, 2400, 1000, 60000000ULL, 67);
	assert(f.fw_span == 90 && f.fw_end == 2400 && f.fw_gpu_pct == 67);
	assert(f.fw_busy_ns == 215000000ULL && pmp_floor_fw_demand(&f));

	/* A valid 0% window replaces demand cleanly. */
	mock_fw_now = 2451;
	apple_pmp_floor_gpu_account(2400, 2450, 1000, 0, 0);
	assert(f.fw_span == 50 && f.fw_end == 2450 && f.fw_gpu_pct == 0);
	assert(!pmp_floor_fw_demand(&f));

	printf("pmp-floor: firmware GPU window accounting passed\n");
	return 0;
}
"""
    mutants = {
        'dup-clears-demand': ('if (span && pct <= 100 && start >= f->fw_end) {',
                              'if (1) {'),
        'reset-ignored': ('if (!start && !end && !hz && !busy_ns && !pct) {',
                          'if (0 && !start && !end && !hz && !busy_ns && !pct) {'),
        'older-overwrites': ('if (span && pct <= 100 && start >= f->fw_end) {',
                             'if (span && pct <= 100) {'),
    }
    with tempfile.TemporaryDirectory() as d:
        d = Path(d)
        (d / 'gov.h').write_text(HDR.read_text())
        for name, (old, new) in [('production', ('', ''))] + list(mutants.items()):
            body = fns
            if old:
                assert body.count(old) == 1, name
                body = body.replace(old, new)
            (d / 'fw.c').write_text(FW_ACCOUNT_HARNESS + body + main)
            subprocess.run([os.environ.get('CC', 'cc'), '-std=gnu11', '-Wall', '-Wextra', '-Werror',
                            '-Wno-unused-function', '-fsanitize=undefined', '-fno-sanitize-recover=all',
                            *([] if name == 'production' else ['-Wno-unused']),
                            str(d / 'fw.c'), '-o', str(d / 'fw')], check=True)
            r = subprocess.run([str(d / 'fw')], capture_output=True, text=True)
            if name == 'production':
                assert r.returncode == 0, r.stderr
                print(r.stdout.strip())
            else:
                assert r.returncode != 0, f'fw-account mutant {name} survived'
                print(f'pmp-floor: fw-account mutant {name} killed')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--mutant', choices=sorted(MUTANTS))
    ap.add_argument('--out')
    a = ap.parse_args()
    hdr = HDR.read_text()
    if a.mutant:
        old, new = MUTANTS[a.mutant]
        assert hdr.count(old) == 1, a.mutant
        hdr = hdr.replace(old, new)
    else:
        static_checks()
        sampling_checks()
        hotplug_checks()
        start_checks()
        sleep_checks()
        fw_account_checks()
    with tempfile.TemporaryDirectory(dir=a.out) as d:
        d = Path(d)
        (d / 'gov.h').write_text(hdr)
        (d / 'h.c').write_text(HARNESS)
        cc = os.environ.get('CC', 'cc')
        subprocess.run([cc, '-std=gnu11', '-O1', '-Wall', '-Wextra', '-Werror', '-Wno-unused-function',
                        '-fsanitize=undefined', '-fno-sanitize-recover=all',
                        '-o', str(d / 'h'), str(d / 'h.c')], check=True)
        r = subprocess.run([str(d / 'h')])
        sys.exit(r.returncode)


if __name__ == '__main__':
    main()
