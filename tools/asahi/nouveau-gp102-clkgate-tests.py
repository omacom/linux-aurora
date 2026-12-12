#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Host tests for GP102..GP108 ELCG/BLCG/SLCG clock gating."""

import argparse
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]


MUTATIONS = {
    "skip-surprise-guard": (
        "\tif (nvkm_rd32(device, 0x000000) == 0xffffffff)\n\t\treturn;\n",
        "\t/* mutated: surprise guard dropped */\n",
    ),
    "elcg-leave-run": (
        "GP102_THERM_GATE_CTRL_ENG_CLK_AUTO |",
        "0 |",
    ),
    "elcg-no-restore": (
        "cg->gate_ctrl[i]);",
        "cg->gate_ctrl[i] | GP102_THERM_GATE_CTRL_ENG_CLK_AUTO);",
    ),
    "sys-no-restore": (
        "gp102_clkgate_sys_regs[i].addr, cg->sys[i]);",
        "gp102_clkgate_sys_regs[i].addr,\n"
        "\t\t\t  gp102_clkgate_sys_regs[i].prod);",
    ),
    "fini-without-enable": (
        "\tif (!cg->saved)\n\t\treturn;\n",
        "",
    ),
    "oob-engine": (
        "info->engine >= GP102_CLKGATE_ENGINES",
        "info->engine >= 1024",
    ),
    "elcg-gate-sec2": (
        "\t\tif ((info->type != NVKM_ENGINE_GR &&\n"
        "\t\t     info->type != NVKM_ENGINE_CE) ||\n",
        "\t\tif (info->type == NVKM_SUBDEV_NR ||\n",
    ),
    "dedup-engine": (
        "\t\tif (cg->engines & BIT(info->engine))\n\t\t\tcontinue;\n",
        "\t\tif (0 && (cg->engines & BIT(info->engine)))\n\t\t\tcontinue;\n",
    ),
}


HARNESS_HEAD = r"""
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef uint8_t u8;
typedef uint32_t u32;

#define BIT(n) (((unsigned int)(n) < 32U) ? (1U << ((unsigned int)(n) & 31U)) : 0U)
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define NVKM_ENGINE_GR 1
#define NVKM_ENGINE_CE 2
#define NVKM_ENGINE_SEC2 3
#define NVKM_SUBDEV_NR 99

struct list_head {
	struct list_head *next, *prev;
};

#define container_of(ptr, type, member) \
	((type *)((char *)(ptr) - offsetof(type, member)))
#define list_for_each_entry(pos, head, member) \
	for (pos = container_of((head)->next, typeof(*pos), member); \
	     &pos->member != (head); \
	     pos = container_of(pos->member.next, typeof(*pos), member))

struct nvkm_top_device {
	int type;
	int engine;
	struct list_head head;
};

struct nvkm_top {
	struct list_head device;
};

struct nvkm_device {
	struct nvkm_top *top;
};

struct nvkm_subdev {
	struct nvkm_device *device;
};

struct nvkm_therm {
	struct nvkm_subdev subdev;
};

#define BUILD_BUG_ON(c) _Static_assert(!(c), #c)

struct reg_write {
	u32 addr;
	u32 val;
};

#define MAX_WRITES 512
static struct reg_write writes[MAX_WRITES];
static size_t nr_writes;
static u32 fake_boot0 = 0x134000a1U;
static u32 gate_ctrl_regs[32];
static u32 bar0[0x200000 / 4];

static void reset_log(void)
{
	nr_writes = 0;
	memset(writes, 0, sizeof(writes));
}

static u32 nvkm_rd32(struct nvkm_device *dev, u32 addr)
{
	(void)dev;
	if (addr == 0x000000)
		return fake_boot0;
	if (addr >= 0x020200U && addr < 0x020200U + 32U * 4U)
		return gate_ctrl_regs[(addr - 0x020200U) / 4U];
	assert(addr < sizeof(bar0));
	return bar0[addr / 4U];
}

static void nvkm_wr32(struct nvkm_device *dev, u32 addr, u32 val)
{
	(void)dev;
	assert(nr_writes < MAX_WRITES);
	writes[nr_writes].addr = addr;
	writes[nr_writes].val = val;
	nr_writes++;
	if (addr >= 0x020200U && addr < 0x020200U + 32U * 4U)
		gate_ctrl_regs[(addr - 0x020200U) / 4U] = val;
	assert(addr < sizeof(bar0));
	bar0[addr / 4U] = val;
}

static u32 nvkm_mask(struct nvkm_device *dev, u32 addr, u32 mask, u32 val)
{
	u32 cur = nvkm_rd32(dev, addr);
	u32 nxt = (cur & ~mask) | val;
	nvkm_wr32(dev, addr, nxt);
	return cur;
}
"""

HARNESS_TESTS = r"""
static size_t count_writes_to(u32 addr)
{
	size_t i, n = 0;
	for (i = 0; i < nr_writes; i++)
		if (writes[i].addr == addr)
			n++;
	return n;
}

static bool has_write(u32 addr, u32 val)
{
	size_t i;
	for (i = 0; i < nr_writes; i++)
		if (writes[i].addr == addr && writes[i].val == val)
			return true;
	return false;
}

static void list_init(struct list_head *h) { h->next = h->prev = h; }
static void list_add_tail(struct list_head *n, struct list_head *h)
{
	n->next = h;
	n->prev = h->prev;
	h->prev->next = n;
	h->prev = n;
}

int main(void)
{
	struct nvkm_top top;
	struct nvkm_device dev = { .top = &top };
	struct gp100_therm gt = { .base = { .subdev = { .device = &dev } } };
	struct nvkm_therm *therm = &gt.base;
	struct nvkm_top_device e0 = { .type = NVKM_ENGINE_GR, .engine = 0 };
	struct nvkm_top_device e1 = { .type = NVKM_ENGINE_CE, .engine = 1 };
	struct nvkm_top_device e1_dup = { .type = NVKM_ENGINE_CE, .engine = 1 };
	struct nvkm_top_device e_sec2 = { .type = NVKM_ENGINE_SEC2, .engine = 2 };
	struct nvkm_top_device e_bad_type = { .type = NVKM_SUBDEV_NR, .engine = 3 };
	struct nvkm_top_device e_neg = { .type = NVKM_ENGINE_CE, .engine = -1 };
	struct nvkm_top_device e_oob = { .type = NVKM_ENGINE_CE, .engine = 32 };
	size_t i;

	list_init(&top.device);
	list_add_tail(&e0.head, &top.device);
	list_add_tail(&e1.head, &top.device);
	list_add_tail(&e1_dup.head, &top.device);
	list_add_tail(&e_sec2.head, &top.device);
	list_add_tail(&e_bad_type.head, &top.device);
	list_add_tail(&e_neg.head, &top.device);
	list_add_tail(&e_oob.head, &top.device);

	for (i = 0; i < 32; i++)
		gate_ctrl_regs[i] = 0x22000044U;
	for (i = 0; i < ARRAY_SIZE(gp102_clkgate_sys_regs); i++)
		bar0[gp102_clkgate_sys_regs[i].addr / 4U] = 0xa5000000U + i;
	bar0[GP102_THERM_FECS_IDLE_FILTER / 4U] = 0x1000U;
	bar0[GP102_THERM_HUBMMU_IDLE_FILTER / 4U] = 0x2000U;

	/* 0. Fini without a previous enable writes nothing. */
	reset_log();
	gp102_clkgate_fini(therm, false);
	assert(nr_writes == 0);

	/* 1. Surprise removal: zero BAR0 writes on enable and fini. */
	fake_boot0 = 0xffffffffU;
	reset_log();
	gp102_clkgate_enable(therm);
	assert(nr_writes == 0);
	gp102_clkgate_fini(therm, false);
	assert(nr_writes == 0);

	/* 2. Enable: all sys SLCG/BLCG prod values + ELCG AUTO + idle filters. */
	fake_boot0 = 0x134000a1U;
	reset_log();
	gp102_clkgate_enable(therm);
	for (i = 0; i < ARRAY_SIZE(gp102_clkgate_sys_regs); i++)
		assert(has_write(gp102_clkgate_sys_regs[i].addr,
				 gp102_clkgate_sys_regs[i].prod));
	assert(gate_ctrl_regs[0] == 0x22002245U);
	assert(gate_ctrl_regs[1] == 0x22002245U);
	/* SEC2 (engine 2) and NVKM_SUBDEV_NR (engine 3) must NOT be ELCG-gated. */
	assert(gate_ctrl_regs[2] == 0x22000044U);
	assert(gate_ctrl_regs[3] == 0x22000044U);
	/* Engine 1 duplicated in PTOP: must be written only once (2 masks: filt+clk). */
	assert(count_writes_to(GP102_THERM_GATE_CTRL(1)) == 2);
	/* OOB engine 32 must never be written. */
	assert(count_writes_to(GP102_THERM_GATE_CTRL(32)) == 0);
	assert(has_write(GP102_THERM_FECS_IDLE_FILTER, 0));
	assert(has_write(GP102_THERM_HUBMMU_IDLE_FILTER, 0));

	/* 3. Fini: every register back to the value enable found there. */
	reset_log();
	gp102_clkgate_fini(therm, false);
	for (i = 0; i < 32; i++)
		assert(gate_ctrl_regs[i] == 0x22000044U);
	for (i = 0; i < ARRAY_SIZE(gp102_clkgate_sys_regs); i++)
		assert(has_write(gp102_clkgate_sys_regs[i].addr,
				 0xa5000000U + i));
	assert(has_write(GP102_THERM_FECS_IDLE_FILTER, 0x1000U));
	assert(has_write(GP102_THERM_HUBMMU_IDLE_FILTER, 0x2000U));

	/* 4. A second fini is a no-op; suspend/resume re-saves and restores. */
	reset_log();
	gp102_clkgate_fini(therm, false);
	assert(nr_writes == 0);
	gp102_clkgate_enable(therm);
	assert(gate_ctrl_regs[0] == 0x22002245U);
	gp102_clkgate_fini(therm, true);
	assert(gate_ctrl_regs[0] == 0x22000044U);

	/* 5. Surprise removal after enable: fini writes nothing. */
	gp102_clkgate_enable(therm);
	fake_boot0 = 0xffffffffU;
	reset_log();
	gp102_clkgate_fini(therm, false);
	assert(nr_writes == 0);

	puts("PASS: all nouveau GP102 clkgate host tests");
	return 0;
}
"""


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--mutation", choices=sorted(MUTATIONS))
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)

    gp102_c = ROOT / "drivers/gpu/drm/nouveau/nvkm/subdev/therm/gp102.c"
    therm_h = gp102_c.with_name("gp100.h").read_text()
    structs = therm_h[therm_h.index("#define GP102_CLKGATE_SYS_REGS"):
                      therm_h.index("#endif")]
    text = gp102_c.read_text()
    code = text[text.index("#define GP102_THERM_GATE_CTRL(i)"):]
    structs += ("#define gp100_therm(p) "
                "container_of((p), struct gp100_therm, base)\n")
    if args.mutation:
        old, new = MUTATIONS[args.mutation]
        assert old in code, f"{args.mutation}: mutation target missing"
        code = code.replace(old, new, 1)

    src = args.out / "test_gp102_clkgate.c"
    src.write_text(HARNESS_HEAD + "\n" + structs + "\n" + code + "\n" + HARNESS_TESTS)

    for cc in ("clang", "gcc"):
        exe = args.out / f"test_gp102_clkgate_{cc}"
        cmd = [cc, "-std=gnu11", "-Wall", "-Wextra", "-Werror",
               "-Wno-unused-function", "-Wno-sign-compare", "-Wno-unused-parameter",
               "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
               # Report a bad index, but run on to the assertion it breaks.
               "-fsanitize-recover=bounds",
               "-O1", "-g", str(src), "-o", str(exe)]
        r = subprocess.run(cmd, capture_output=True, text=True)
        if r.returncode != 0:
            sys.stderr.write(r.stdout + r.stderr)
            return 1
        r = subprocess.run([str(exe)], capture_output=True, text=True)
        sys.stdout.write(r.stdout)
        sys.stderr.write(r.stderr)
        if r.returncode != 0 or "runtime error:" in r.stderr:
            return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
