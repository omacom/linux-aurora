#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Exercise GP10x clock measurements across loss of register access."""

import argparse
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]
CLK = ROOT / "drivers/gpu/drm/nouveau/nvkm/subdev/clk/gp100.c"

HARNESS = r"""
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>

typedef uint32_t u32;
#define U32_MAX UINT32_MAX
#define BIT(n) (1U << (n))
#define nvkm_debug(...) ((void)0)
#define udelay(us) ((void)0)
#define usleep_range(a, b) ((void)0)

struct nvkm_device {
	u32 cfg, sample;
	int reads, writes, fail_at, probes, requests;
	bool locked, lost, isolated, stuck;
};
struct nvkm_subdev { struct nvkm_device *device; };
struct nvkm_clk { struct nvkm_subdev subdev; };
struct gp100_slave_clk {
	u32 boot_khz, boot_cfg, boot_coeff, boot_mux;
	u32 boot_alt_src, boot_alt_div, boot_sel_vco;
	bool is_sys;
};
struct gp100_clk {
	struct nvkm_clk base;
	struct nvkm_device *lock;
	u32 boot_gpc_khz, boot_gpcpll_cfg, boot_gpcpll_coeff;
	u32 boot_gpc_mux, boot_nafll_sel, boot_alt_src, boot_alt_div;
};

static void mutex_lock(struct nvkm_device **lock)
{
	assert(!(*lock)->locked);
	(*lock)->locked = true;
}

static void mutex_unlock(struct nvkm_device **lock)
{
	assert((*lock)->locked);
	(*lock)->locked = false;
}

bool gp100_clk_device_lost(struct nvkm_clk *base)
{
	struct nvkm_device *d = base->subdev.device;

	assert(d->locked);
	d->probes++;
	return d->lost;
}

enum { CFG, CNT };

static u32 nvkm_rd32(struct nvkm_device *d, u32 reg)
{
	assert(d->locked);
	if (++d->reads == d->fail_at) {
		d->lost = !d->isolated;
		return U32_MAX;
	}
	if (d->lost)
		return U32_MAX;
	if (reg == CFG)
		return d->cfg;
	assert(reg == CNT);
	return d->cfg & GP100_CNTR_CFG_ENABLE ? d->sample : d->stuck;
}

static void nvkm_wr32(struct nvkm_device *d, u32 reg, u32 value)
{
	assert(d->locked && !d->lost);
	assert(reg == CFG && value != U32_MAX);
	d->cfg = value;
	d->writes++;
}
"""

TEST = r"""
static int measure(struct nvkm_device *d, u32 scale)
{
	struct gp100_clk clk = { .base.subdev.device = d, .lock = d };
	int ret = gp100_clk_measure_cntr(&clk, CFG, CNT, 0, scale);

	assert(!d->locked);
	return ret;
}

enum { nv_clk_src_gpc };

static int nvkm_clk_read(struct nvkm_clk *base, int src)
{
	assert(src == nv_clk_src_gpc);
	return measure(base->subdev.device, 1);
}

static int gp100_clk_set_gpc_khz(struct nvkm_clk *base, u32 khz, u32 *actual)
{
	struct nvkm_device *d = base->subdev.device;

	assert(!d->lost && khz < d->sample * GP100_CNTR_KHZ_PER_TICK);
	d->requests++;
	*actual = khz;
	return 0;
}

/* INITIAL_KHZ */

static void test_devfreq_start(void)
{
	struct nvkm_device d = { .sample = 123456 };
	struct nvkm_clk clk = { .subdev.device = &d };

	assert(gp100_devfreq_initial_khz(&clk, 1234560) == 1234560);
	assert(gp100_devfreq_initial_khz(&clk, 1600000) == 1234560);
	assert(!d.requests);
	assert(gp100_devfreq_initial_khz(&clk, 1000000) == 1000000);
	assert(d.requests == 1);

	d = (struct nvkm_device){ .stuck = true };
	assert(gp100_devfreq_initial_khz(&clk, 1600000) == 0);
	assert(!d.requests);
	d = (struct nvkm_device){ .sample = 123456, .fail_at = 5, .isolated = true };
	assert(gp100_devfreq_initial_khz(&clk, 1600000) == 0);
	assert(gp100_devfreq_initial_khz(&clk, 1600000) == 1234560);
	assert(!d.requests);
	d = (struct nvkm_device){ .fail_at = 5 };
	assert(gp100_devfreq_initial_khz(&clk, 1600000) == -ENODEV);
	assert(!d.requests);
}

static void test_boot_state(void)
{
	struct gp100_clk clk = {};
	struct gp100_slave_clk s = {};
	u32 *gpc[] = {
		&clk.boot_gpcpll_cfg, &clk.boot_gpcpll_coeff, &clk.boot_gpc_mux,
		&clk.boot_nafll_sel, &clk.boot_alt_src, &clk.boot_alt_div,
	};
	u32 *slave[] = {
		&s.boot_cfg, &s.boot_coeff, &s.boot_mux, &s.boot_alt_src, &s.boot_alt_div,
	};

	assert(!gp100_clk_boot_valid(&clk));
	assert(!gp100_slave_boot_valid(&s));
	clk.boot_gpc_khz = 810000;
	s.boot_khz = 405000;
	assert(gp100_clk_boot_valid(&clk));
	assert(gp100_slave_boot_valid(&s));

	for (unsigned i = 0; i < sizeof(gpc) / sizeof(*gpc); i++) {
		*gpc[i] = U32_MAX;
		assert(!gp100_clk_boot_valid(&clk));
		*gpc[i] = 0;
	}
	for (unsigned i = 0; i < sizeof(slave) / sizeof(*slave); i++) {
		*slave[i] = U32_MAX;
		assert(!gp100_slave_boot_valid(&s));
		*slave[i] = 0;
	}
	/* Only XBAR uses the shared VCO select bit. */
	s.boot_sel_vco = U32_MAX;
	assert(!gp100_slave_boot_valid(&s));
	s.is_sys = true;
	assert(gp100_slave_boot_valid(&s));
}

int main(void)
{
	struct nvkm_device d = { .cfg = 7, .sample = 123456 };
	int reads;

	test_boot_state();
	test_devfreq_start();
	assert(measure(&d, 1) == 1234560);
	assert(d.probes == 1 && d.writes == 4 && d.cfg == 7);
	reads = d.reads;
	assert(reads == 7);
	d.sample = 0xfffff;
	assert(measure(&d, 4) == 41943000);

	/* Lost while waiting for the clock lock. */
	d = (struct nvkm_device){ .lost = true };
	assert(measure(&d, 1) == -ENODEV);
	assert(!d.reads && !d.writes);

	/* Link failure on each read, including both restore flushes. */
	for (int i = 1; i <= reads; i++) {
		d = (struct nvkm_device){ .fail_at = i, .sample = 123456 };
		assert(measure(&d, 4) == -ENODEV);
		assert(d.reads == i && d.probes == 2);
	}

	/* A bad TRIM read alone must not declare the GPU gone. */
	for (int i = 1; i <= reads; i++) {
		d = (struct nvkm_device){
			.cfg = 7, .sample = 123456, .isolated = true, .fail_at = i,
		};
		assert(measure(&d, 1) == 0);
		assert(!d.lost && d.cfg == 7 && d.probes == 2);
		if (i == 1)
			assert(!d.writes);
		assert(measure(&d, 1) == 1234560);
	}
	d = (struct nvkm_device){ .cfg = 7, .stuck = true };
	assert(measure(&d, 1) == 0);
	assert(d.cfg == 7 && d.probes == 1);
	return 0;
}
"""


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", required=True, type=Path)
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    text = CLK.read_text()
    defines = "\n".join(line for line in text.splitlines()
                        if line.startswith("#define GP100_CNTR_"))
    start = text.rindex("\n", 0, text.index("\ngp100_clk_measure_cntr("))
    end = text.index("\n}", text.index("\ngp100_clk_measure_cntr(")) + 2
    boot = text[text.index("static bool\ngp100_clk_boot_valid("):
                text.index("static int\ngp100_clk_init(")]
    devfreq = CLK.with_name("gp100_devfreq.c").read_text()
    pos = devfreq.index("\ngp100_devfreq_initial_khz(")
    initial = devfreq[devfreq.rindex("\n", 0, pos):devfreq.index("\n}", pos) + 2]
    src = args.out / "counter.c"
    src.write_text("\n".join([defines, HARNESS, text[start:end], boot,
                              TEST.replace("/* INITIAL_KHZ */", initial)]))
    exe = args.out / "counter"
    subprocess.run(["cc", "-std=gnu11", "-Wall", "-Wextra", "-Werror",
                    str(src), "-o", str(exe)], check=True)
    return subprocess.run([str(exe)]).returncode


if __name__ == "__main__":
    sys.exit(main())
