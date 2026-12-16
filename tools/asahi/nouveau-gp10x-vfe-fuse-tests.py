#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Host tests for GP10x VBIOS VFE PMU-sensed speed-bin selection."""

import argparse
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]


MUTATIONS = {
    "round-integer": (
        "bits > 24 &&", "false && bits > 24 &&",
    ),
    "cache-rounded": (
        "if (!nvbios_vfe_fuse_valid(&fuse, val))",
        "if (nvbios_f32_cmp(nvbios_f32_from_s64(val), fuse.rmax) > 0)",
    ),
    "accept-low": (
        "return nvbios_f32_cmp(f, fuse->rmin) >= 0 &&", "return",
    ),
    "partial-field": (
        "if (vf->addr)\n\t\t\treturn -EOPNOTSUPP;", "",
    ),
    "short-reg-table": (
        "(u32)rcnt * resz > bios->size - rtbl - 3", "false",
    ),
    "raw-width": (
        "raw >= BIT_ULL(fuse->val.hi - fuse->val.lo + 1) ||", "",
    ),
    "wrap-offset": (
        "(s64)raw + fuse->offset != val", "(s32)(raw + fuse->offset) != val",
    ),
    "ignore-scaling": (
        "fuse->scale != 0x1000", "false",
    ),
    "ignore-effective": (
        "(s64)raw + fuse->offset != val", "false",
    ),
    "signed-reply": (
        "fuse->is_signed || fuse->scale", "false || fuse->scale",
    ),
    "skip-type-check": (
        "\tif (nvbios_rd08(bios, v + 0x00) != NVBIOS_VFE_VAR_FUSE)\n\t\treturn -EINVAL;\n",
        "\t/* mutated: accept non-fuse var */\n",
    ),
    "ignore-override": (
        "\t\t\tif (bios->vfe_fuse_mask & BIT(i)) {\n",
        "\t\t\tif (0 && (bios->vfe_fuse_mask & BIT(i))) {\n",
    ),
    "vfield-any-id": (
        "\t\tif (nvbios_rd08(bios, f) != id)\n\t\t\tcontinue;\n",
        "\t\t/* mutated: first field wins */\n",
    ),
    "vfield-any-reg": (
        "\t\tif ((nvbios_rd08(bios, r) >> 5) != 1 ||",
        "\t\tif ((nvbios_rd08(bios, r) >> 5) > 7 ||",
    ),
    "parse-any-range": (
        "\t    nvbios_f32_cmp(fuse->rmin, 0) <= 0 ||\n",
        "",
    ),
    "parse-swap-ver": (
        "nvbios_vfield_reg(bios, (p0 >> 8) & 0xff, &fuse->ver)",
        "nvbios_vfield_reg(bios, p0 & 0xff, &fuse->ver)",
    ),
    "valid-no-max": (
        "\treturn nvbios_f32_cmp(f, fuse->rmin) >= 0 &&\n\t       nvbios_f32_cmp(f, fuse->rmax) <= 0;\n",
        "\treturn nvbios_f32_cmp(f, fuse->rmin) >= 0;\n",
    ),
    "wrong-version": (
        "(ver & 0xff) == fuse->expected_ver && ", "",
    ),
    "ignore-mismatch": (
        "!(ver & 0xff00) &&", "",
    ),
    "map-after-set": (
        "if (gp102_pmu_device_lost(subdev->device))\n\t\treturn -ENODEV;\n\toff = NV_PMU_SS_OFF_VFE_VAR_STATUS;",
        "off = NV_PMU_SS_OFF_VFE_VAR_STATUS;",
    ),
    "read-after-status": (
        "if (gp102_pmu_device_lost(subdev->device))\n\t\treturn -ENODEV;\n\toff += NV_PMU_VFE_VAR_HDR_SIZE;\n\tnvkm_kmap(gp102->ss_mem);\n\teff =",
        "off += NV_PMU_VFE_VAR_HDR_SIZE;\n\tnvkm_kmap(gp102->ss_mem);\n\teff =",
    ),
    "empty-raw": (
        "raw && nvbios_vfe_fuse_valid", "nvbios_vfe_fuse_valid",
    ),
    "no-clear": (
        "\tif (bios)\n\t\tbios->vfe_fuse_mask = 0;\n",
        "\t(void)bios;\n",
    ),
}


TRANSPORT = r"""
#define nvkm_debug(sd, fmt, ...) ((void)(sd))
struct nvkm_bar { int flushes; };
struct nvkm_device { struct nvkm_bar *bar; };
struct nvkm_subdev { struct nvkm_device *device; };
struct nvkm_pmu { struct nvkm_subdev subdev; };
struct gp102_pmu { struct nvkm_pmu base; void *ss_mem; };

enum link_point { OK, BEFORE_SET, SET_FLUSH, AFTER_SET, STATUS_FLUSH, AFTER_STATUS, BAD_STATUS };
static enum link_point lose_at;
static bool gone, mapped;
static int commands, status_reads;

static bool gp102_pmu_device_lost(struct nvkm_device *d) { return gone; }
static void nvkm_kmap(void *m) { assert(!gone && !mapped); mapped = true; }
static void nvkm_done(void *m) { assert(mapped); mapped = false; }
static void nvkm_fo64(void *m, u32 off, u64 val, u32 count)
{
	assert(!gone && !mapped);
	assert(off == NV_PMU_SS_OFF_VFE_VAR_SET || off == NV_PMU_SS_OFF_VFE_VAR_STATUS);
}
static void nvkm_wo32(void *m, u32 off, u32 v) { assert(mapped && !gone); }
static u32 nvkm_ro32(void *m, u32 off)
{
	assert(mapped && !gone && commands == 2);
	status_reads++;
	switch (off - NV_PMU_SS_OFF_VFE_VAR_STATUS - NV_PMU_VFE_VAR_HDR_SIZE) {
	case 0x10: return 1797;
	case 0x18: return 1800;
	case 0x1c: return lose_at == BAD_STATUS ? 0x101 : 1;
	default: assert(0); return 0;
	}
}
static void nvkm_bar_flush(struct nvkm_bar *bar)
{
	assert(!mapped && !gone);
	bar->flushes++;
	if ((bar->flushes == 1 && lose_at == SET_FLUSH) ||
	    (bar->flushes == 2 && lose_at == STATUS_FLUSH))
		gone = true;
}
static int gp102_pmu_vfe_var_cmd(struct nvkm_pmu *pmu, u8 cmd, u32 size)
{
	assert(!mapped);
	if (gone)
		return -ENODEV;
	assert((!commands && cmd == NV_PMU_BOARD_OBJ_GRP_CMD_SET) ||
	       (commands == 1 && cmd == NV_PMU_BOARD_OBJ_GRP_CMD_GET_STATUS));
	commands++;
	if ((commands == 1 && lose_at == AFTER_SET) ||
	    (commands == 2 && lose_at == AFTER_STATUS))
		gone = true;
	return 0;
}
"""


HARNESS_HEAD = r"""
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
typedef int32_t s32;
typedef int64_t s64;

#define BIT(n) (1U << (n))
#define BIT_ULL(n) (1ULL << (n))
#define U32_MAX UINT32_MAX
#define S32_MAX INT32_MAX
#define S32_MIN INT32_MIN
#define min_t(t, a, b) ((t)(a) < (t)(b) ? (t)(a) : (t)(b))
#define swap(a, b) do { typeof(a) __t = (a); (a) = (b); (b) = __t; } while (0)

static int fls64(u64 x)
{
	int r = 0;
	while (x) {
		r++;
		x >>= 1;
	}
	return r;
}

struct nvkm_bios {
	u8 data[4096];
	u32 size;
	u32 image0_size;
	u32 imaged_addr;
	u32 vfe_fuse_mask;
	u32 vfe_fuse_f32[32];
};

@VFE_H@
struct bit_entry {
	u8 id[2];
	u8 version;
	u8 length;
	u16 offset;
};

static u8 nvbios_rd08(struct nvkm_bios *b, u32 a) { return b->data[a]; }
static u16 nvbios_rd16(struct nvkm_bios *b, u32 a)
{
	return (u16)b->data[a] | ((u16)b->data[a + 1] << 8);
}
static u32 nvbios_rd32(struct nvkm_bios *b, u32 a)
{
	return (u32)b->data[a] | ((u32)b->data[a + 1] << 8) |
	       ((u32)b->data[a + 2] << 16) | ((u32)b->data[a + 3] << 24);
}

static int bit_entry(struct nvkm_bios *b, u8 type, struct bit_entry *bit)
{
	(void)b;
	memset(bit, 0, sizeof(*bit));
	if (type == 'C') {
		bit->version = 2;
		bit->length = 0x10;
		bit->offset = 0x40;
		return 0;
	}
	if (type == 'V') {
		bit->version = 1;
		bit->length = 6;
		bit->offset = 0xc0;
		return 0;
	}
	if (type == 'P') {
		bit->version = 2;
		bit->length = 0x24;
		bit->offset = 0x80;
		return 0;
	}
	return -ENOENT;
}
"""

HARNESS_TESTS = r"""
static void wr16(struct nvkm_bios *b, u32 a, u16 v)
{
	b->data[a] = v & 0xff;
	b->data[a + 1] = (v >> 8) & 0xff;
}

static void wr32(struct nvkm_bios *b, u32 a, u32 v)
{
	b->data[a] = v & 0xff;
	b->data[a + 1] = (v >> 8) & 0xff;
	b->data[a + 2] = (v >> 16) & 0xff;
	b->data[a + 3] = (v >> 24) & 0xff;
}

static u32 f32(float x)
{
	u32 u;
	memcpy(&u, &x, sizeof(u));
	return u;
}

/*
 * Build a minimal Pascal BIT 'C' + 'P' VFE 3.0 image:
 *   var 0: FUSE (speedo) in [1000, 2000]
 *   var 1: VOLT (uV)
 *   equ 0: QUAD on var 0: freq_2x_mhz = 2200 + 1.0 * speedo (next=1)
 *   equ 1: QUAD on var 1: + 0.0005 * uv (so at 950000 uV, +475 MHz 2x)
 *     - worst bin (1000): 2200 + 1000 + 475 = 3675 MHz gpc2 (1837.5 core)
 *     - mid bin   (1500): 2200 + 1500 + 475 = 4175 MHz gpc2 (2087.5 core)
 *     - best bin  (2000): 2200 + 2000 + 475 = 4675 MHz gpc2 (2337.5 core)
 */
static void build_test_bios(struct nvkm_bios *b)
{
	const u32 dom_tbl = 0x100;
	const u32 prog_tbl = 0x140;
	const u32 vfe = 0x200;
	const u8 hsz = 8, vsz = 0x11, vcnt = 2, esz = 0x17, ecnt = 2;
	u32 v0, v1, e0, e1;

	memset(b, 0, sizeof(*b));
	b->size = sizeof(b->data);

	/* BIT 'C' @ 0x40 */
	wr32(b, 0x40 + 0x08, dom_tbl);
	wr32(b, 0x40 + 0x0c, prog_tbl);

	/* Clock Domain Table 1.0 @ dom_tbl */
	b->data[dom_tbl + 0] = 0x10;
	b->data[dom_tbl + 1] = 4;
	b->data[dom_tbl + 2] = 0x09;
	b->data[dom_tbl + 3] = 1;
	b->data[dom_tbl + 4 + 2] = 0; /* prog_last = 0 */

	/* Clock Prog Table 1.0 @ prog_tbl */
	b->data[prog_tbl + 0] = 0x10;
	b->data[prog_tbl + 1] = 8;
	b->data[prog_tbl + 2] = 4;
	b->data[prog_tbl + 3] = 1;
	b->data[prog_tbl + 4] = 0;
	b->data[prog_tbl + 5] = 0;
	b->data[prog_tbl + 6] = 1;
	b->data[prog_tbl + 7] = 1;
	wr16(b, prog_tbl + 8 + 1, 5000); /* fmax_mhz = 5000 */
	b->data[prog_tbl + 8 + 4] = 0;   /* vfe_idx = 0 */

	/* BIT 'P' @ 0x80 */
	wr32(b, 0x80 + 0x20, vfe);

	/* VFE 3.0 @ vfe */
	b->data[vfe + 0] = 0x30;
	b->data[vfe + 1] = hsz;
	b->data[vfe + 2] = vsz;
	b->data[vfe + 3] = vcnt;
	b->data[vfe + 4] = esz;
	b->data[vfe + 5] = ecnt;

	v0 = vfe + hsz;
	b->data[v0 + 0] = NVBIOS_VFE_VAR_FUSE;
	wr32(b, v0 + 1, f32(1000.0f));
	wr32(b, v0 + 5, f32(2000.0f));

	v1 = v0 + vsz;
	b->data[v1 + 0] = NVBIOS_VFE_VAR_VOLT;
	wr32(b, v1 + 1, f32(600000.0f));
	wr32(b, v1 + 5, f32(1200000.0f));

	e0 = vfe + hsz + vcnt * vsz;
	b->data[e0 + 0] = NVBIOS_VFE_EQU_QUAD;
	b->data[e0 + 1] = 0; /* var 0 = FUSE */
	b->data[e0 + 2] = 1; /* next = equ 1 */
	wr32(b, e0 + 3, f32(0.0f));
	wr32(b, e0 + 7, f32(5000.0f));
	wr32(b, e0 + 11, f32(2200.0f));
	wr32(b, e0 + 15, f32(1.0f));
	wr32(b, e0 + 19, f32(0.0f));

	e1 = e0 + esz;
	b->data[e1 + 0] = NVBIOS_VFE_EQU_QUAD;
	b->data[e1 + 1] = 1;    /* var 1 = VOLT */
	b->data[e1 + 2] = 0xff; /* end */
	wr32(b, e1 + 3, f32(0.0f));
	wr32(b, e1 + 7, f32(5000.0f));
	wr32(b, e1 + 11, f32(0.0f));
	wr32(b, e1 + 15, f32(0.0005f));
	wr32(b, e1 + 19, f32(0.0f));
}

/*
 * The fuse half of a GTX 1080 image: a 25-byte var 0 reading VFIELD 7
 * (0x4004 [11:0]) with version VFIELD 8 (0x4008 [2:0]), and a var 1 fuse
 * with an unbounded range, as that card has for IDDQ.
 */
static void build_fuse_bios(struct nvkm_bios *b)
{
	const u32 vfe = 0x200, v0 = vfe + 8, v1 = v0 + 0x19, ft = 0x300, rt = 0x340;

	memset(b, 0, sizeof(*b));
	b->size = sizeof(b->data);
	wr32(b, 0x80 + 0x20, vfe);
	b->data[vfe + 0] = 0x30;
	b->data[vfe + 1] = 8;
	b->data[vfe + 2] = 0x19;
	b->data[vfe + 3] = 2;

	b->data[v0] = NVBIOS_VFE_VAR_FUSE;
	wr32(b, v0 + 1, f32(1650.5f));
	wr32(b, v0 + 5, f32(2082.5f));
	wr32(b, v0 + 9, 0x00010807);
	wr32(b, v0 + 0xd, 0x680);
	wr32(b, v0 + 0x11, 0x1000);
	wr32(b, v0 + 0x15, (u32)-3);

	b->data[v1] = NVBIOS_VFE_VAR_FUSE;
	wr32(b, v1 + 1, f32(-3.0e38f));
	wr32(b, v1 + 5, f32(3.0e38f));
	wr32(b, v1 + 9, 0x00010807);

	wr16(b, 0xc0, ft);
	wr16(b, 0xc2, rt);
	b->data[ft] = 0x10;
	b->data[ft + 1] = 3;
	b->data[ft + 2] = 3;
	b->data[ft + 3] = 1;			/* some other field */
	wr16(b, ft + 4, 0 << 10 | 4 << 5 | 2);
	b->data[ft + 6] = 7;
	wr16(b, ft + 7, 1 << 10 | 11 << 5 | 0);
	b->data[ft + 9] = 8;
	wr16(b, ft + 10, 2 << 10 | 2 << 5 | 0);
	b->data[rt] = 0x10;
	b->data[rt + 1] = 13;
	b->data[rt + 2] = 3;
	b->data[rt + 3] = 0x34;
	wr32(b, rt + 4, 0x4000);
	b->data[rt + 16] = 0x34;
	wr32(b, rt + 17, 0x4004);
	b->data[rt + 29] = 0x34;
	wr32(b, rt + 30, 0x4008);
}

static void test_fuse_transport(const struct nvbios_vfe_fuse *fuse)
{
	struct nvkm_bar bar;
	struct nvkm_device dev = { .bar = &bar };
	struct gp102_pmu pmu = { .base.subdev.device = &dev };
	const int expected_cmds[] = { 2, 0, 0, 1, 1, 2, 2 };

	for (lose_at = OK; lose_at <= BAD_STATUS; lose_at++) {
		s32 val = -1;
		int ret;

		gone = lose_at == BEFORE_SET;
		commands = status_reads = bar.flushes = 0;
		ret = gp102_pmu_vfe_fuse_read(&pmu, 0, fuse, &val);
		assert(!mapped && commands == expected_cmds[lose_at]);
		if (lose_at == OK) {
			assert(!ret && val == 1797 && status_reads == 3);
		} else if (lose_at == BAD_STATUS) {
			assert(ret == -ERANGE && val == -1 && status_reads == 3);
		} else {
			assert(ret == -ENODEV && val == -1 && !status_reads);
		}
	}
}

static void test_fuse_parse(void)
{
	struct nvbios_vfe_fuse fuse;
	struct nvkm_bios b;

	build_fuse_bios(&b);
	assert(nvbios_vfe_fuse_parse(&b, 0, &fuse) == 0);
	assert(fuse.rmin == f32(1650.5f) && fuse.rmax == f32(2082.5f));
	assert(fuse.val.id == 7 && fuse.val.addr == 0x4004);
	assert(fuse.val.lo == 0 && fuse.val.hi == 11);
	assert(fuse.ver.id == 8 && fuse.ver.addr == 0x4008);
	assert(fuse.ver.lo == 0 && fuse.ver.hi == 2);
	assert(fuse.expected_ver == 1 && !fuse.use_default && !fuse.is_signed);
	assert(fuse.def == 0x680 && fuse.scale == 0x1000 && fuse.offset == -3);

	test_fuse_transport(&fuse);

	/* The PMU reports a version byte and a separate failure flag. */
	assert(gp102_pmu_vfe_fuse_valid(&fuse, 1, 1800, 1797));
	assert(!gp102_pmu_vfe_fuse_valid(&fuse, 2, 1800, 1797));
	assert(!gp102_pmu_vfe_fuse_valid(&fuse, 0x101, 1800, 1797));
	assert(!gp102_pmu_vfe_fuse_valid(&fuse, 1, 1800, 2082));
	fuse.offset = 1797;
	assert(!gp102_pmu_vfe_fuse_valid(&fuse, 1, 0, 1797));
	fuse.offset = 1797 - 4096;
	assert(!gp102_pmu_vfe_fuse_valid(&fuse, 1, 4096, 1797));
	fuse.offset = -3;
	fuse.scale = 0x800;
	assert(!gp102_pmu_vfe_fuse_valid(&fuse, 1, 1800, 1797));
	fuse.scale = 0x1000;
	fuse.is_signed = true;
	assert(!gp102_pmu_vfe_fuse_valid(&fuse, 1, 1800, 1797));
	fuse.is_signed = false;
	fuse.val.hi = 31;
	fuse.offset = 1798;
	assert(!gp102_pmu_vfe_fuse_valid(&fuse, 1, U32_MAX, 1797));
	fuse.offset = -3;
	assert(gp102_pmu_vfe_fuse_valid(&fuse, 1, 1800, 1797));
	assert(!gp102_pmu_vfe_fuse_valid(&fuse, 1, 2086, 2083));

	/* A read outside the curve's range is refused, not rounded into it. */
	assert(nvbios_vfe_fuse_valid(&fuse, 1651) && nvbios_vfe_fuse_valid(&fuse, 2082));
	assert(!nvbios_vfe_fuse_valid(&fuse, 1650) && !nvbios_vfe_fuse_valid(&fuse, 2083));
	assert(!nvbios_vfe_fuse_valid(&fuse, 0) && !nvbios_vfe_fuse_valid(&fuse, 0xfff));
	assert(!nvbios_vfe_fuse_valid(&fuse, -1));

	/* No usable range: skipped.  Past the end: stop. */
	assert(nvbios_vfe_fuse_parse(&b, 1, &fuse) == -ENODATA);
	assert(nvbios_vfe_fuse_parse(&b, 2, &fuse) == -ENOENT);

	/* Signed/default flags come from the same word. */
	wr32(&b, 0x208 + 9, 0x03010807);
	assert(nvbios_vfe_fuse_parse(&b, 0, &fuse) == 0);
	assert(fuse.use_default && fuse.is_signed);

	/* One request carries only a single segment per field. */
	build_fuse_bios(&b);
	b.data[0x303] = 7;
	assert(nvbios_vfe_fuse_parse(&b, 0, &fuse) == -ENODATA);
	b.data[0x303] = 8;
	assert(nvbios_vfe_fuse_parse(&b, 0, &fuse) == -ENODATA);
	build_fuse_bios(&b);
	wr32(&b, 0x208 + 9, 0x00010707);
	assert(nvbios_vfe_fuse_parse(&b, 0, &fuse) == -ENODATA);
	build_fuse_bios(&b);
	b.size = 0x340 + 3 + 3 * 13 - 1;
	assert(nvbios_vfe_fuse_parse(&b, 0, &fuse) == -ENODATA);
	b.size = 0x200 + 8 + 2 * 0x19 - 1;
	assert(nvbios_vfe_fuse_parse(&b, 0, &fuse) == -ENOENT);

	/* Only plain 32-bit registers are understood. */
	build_fuse_bios(&b);
	b.data[0x340 + 16] = 0x54;
	assert(nvbios_vfe_fuse_parse(&b, 0, &fuse) == -ENODATA);
	build_fuse_bios(&b);
	wr32(&b, 0x208 + 9, 0x00010809);	/* no such VFIELD */
	assert(nvbios_vfe_fuse_parse(&b, 0, &fuse) == -ENODATA);
}

static void test_exact_fuse_bounds(void)
{
	struct nvbios_vfe_fuse fuse;
	struct nvkm_bios b;

	build_fuse_bios(&b);
	wr32(&b, 0x208 + 5, f32(33554432.0f));
	wr32(&b, 0x208 + 0x15, 0);
	wr16(&b, 0x307, 1 << 10 | 25 << 5);
	assert(!nvbios_vfe_fuse_parse(&b, 0, &fuse));
	assert(gp102_pmu_vfe_fuse_valid(&fuse, 1, 33554432, 33554432));
	assert(!gp102_pmu_vfe_fuse_valid(&fuse, 1, 33554433, 33554433));
	assert(nvbios_vfe_set_fuse_val(&b, 0, 33554433) == -ERANGE);
	assert(!b.vfe_fuse_mask);
	assert(!nvbios_vfe_set_fuse_val(&b, 0, 33554432));
	assert(b.vfe_fuse_mask == 1 && b.vfe_fuse_f32[0] == f32(33554432.0f));
	nvbios_vfe_clear_fuse_vals(&b);

	/* The value just below the minimum can round up to it as well. */
	wr32(&b, 0x208 + 1, f32(33554432.0f));
	assert(!nvbios_vfe_fuse_parse(&b, 0, &fuse));
	assert(!nvbios_vfe_fuse_valid(&fuse, 33554431));
	assert(nvbios_vfe_set_fuse_val(&b, 0, 33554431) == -ERANGE);
	assert(!b.vfe_fuse_mask);
	fuse.rmax = f32(2147483648.0f);
	assert(nvbios_vfe_fuse_valid(&fuse, 1 << 30));
	assert(!nvbios_vfe_fuse_valid(&fuse, S32_MAX));
}

int main(void)
{
	struct nvkm_bios bios;
	u32 f_base = 0, f_mid = 0, f_hi = 0, f_lo = 0, f_clr = 0;
	u32 uv_base = 0, uv_mid = 0;

	test_exact_fuse_bounds();
	test_fuse_parse();
	build_test_bios(&bios);

	/* 1. Default (no PMU fuse): uses worst-bin rmin=1000 -> 3675 MHz. */
	assert(nvbios_vfe_gpc_max_khz(&bios, 950000, 50, &f_base) == 0);
	assert(f_base == 3675000U);

	/* 2. Reject setting a non-FUSE variable (var 1 is VOLT). */
	assert(nvbios_vfe_set_fuse_val(&bios, 1, 1500) == -EINVAL);
	assert(nvbios_vfe_set_fuse_val(&bios, 31, 1500) == -EINVAL);

	/* 3. Valid PMU-sensed fuse (1500): lifts ceiling to 4175 MHz and lowers min_uv. */
	assert(nvbios_vfe_set_fuse_val(&bios, 0, 1500) == 0);
	assert(nvbios_vfe_gpc_max_khz(&bios, 950000, 50, &f_mid) == 0);
	assert(f_mid == 4175000U);

	assert(nvbios_vfe_gpc_min_uv(&bios, 3675000U, 50, 700000, 1050000, &uv_mid) == 0);
	assert(uv_mid == 700000U);

	/* Invalid replies must never select a higher bin. */
	nvbios_vfe_clear_fuse_vals(&bios);
	assert(nvbios_vfe_set_fuse_val(&bios, 0, 9999) == -ERANGE);
	assert(nvbios_vfe_gpc_max_khz(&bios, 950000, 50, &f_hi) == 0);
	assert(f_hi == f_base);

	/* A negative value is outside the valid range. */
	assert(nvbios_vfe_set_fuse_val(&bios, 0, -500) == -ERANGE);
	assert(nvbios_vfe_gpc_max_khz(&bios, 950000, 50, &f_lo) == 0);
	assert(f_lo == 3675000U);

	/* 6. Clear reverts cleanly back to worst-bin rmin. */
	assert(nvbios_vfe_set_fuse_val(&bios, 0, 1500) == 0);
	nvbios_vfe_clear_fuse_vals(&bios);
	assert(nvbios_vfe_gpc_max_khz(&bios, 950000, 50, &f_clr) == 0);
	assert(f_clr == f_base);
	assert(nvbios_vfe_gpc_min_uv(&bios, 3675000U, 50, 700000, 1050000, &uv_base) == 0);
	assert(uv_base >= 943750U && uv_base <= 956250U);

	puts("PASS: all nouveau GP10x VFE fuse host tests");
	return 0;
}
"""


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--mutation", choices=sorted(MUTATIONS))
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)

    vfe_c = ROOT / "drivers/gpu/drm/nouveau/nvkm/subdev/bios/vfe.c"
    lines = vfe_c.read_text().splitlines(keepends=True)
    body = "".join(l for l in lines if not l.startswith("#include "))
    pmu = (vfe_c.parent.parent / "pmu/gp102.c").read_text()
    header = (ROOT / "drivers/gpu/drm/nouveau/include/nvfw/pmu.h").read_text()
    constants = header[header.index("#define NV_PMU_PERF_RPC_BOARD_OBJ_GRP_CMD"):
                       header.index("struct nv_pmu_rpc_perf_board_obj_grp_cmd {")]
    start = pmu.index("static void\ngp102_pmu_vfe_var_hdr(")
    end = pmu.index("\n}", pmu.index("static int\ngp102_pmu_vfe_fuse_read(")) + 2
    body += "\n" + constants + TRANSPORT + pmu[start:end]
    if args.mutation:
        old, new = MUTATIONS[args.mutation]
        assert old in body, f"{args.mutation}: mutation target missing"
        body = body.replace(old, new, 1)

    src = args.out / "test_gp10x_vfe_fuse.c"
    vfe_h = (ROOT / "drivers/gpu/drm/nouveau/include/nvkm/subdev/bios/vfe.h").read_text()
    start = vfe_h.index("struct nvbios_vfield {")
    structs = vfe_h[start:vfe_h.index("int nvbios_vfe_gpc_max_khz")]
    src.write_text(HARNESS_HEAD.replace("@VFE_H@", structs) + "\n" + body + "\n" + HARNESS_TESTS)

    for cc in ("clang", "gcc"):
        exe = args.out / f"test_gp10x_vfe_fuse_{cc}"
        cmd = [cc, "-std=gnu11", "-Wall", "-Wextra", "-Werror",
               "-Wno-unused-function", "-Wno-unused-parameter",
               "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
               "-O1", "-g", str(src), "-o", str(exe)]
        r = subprocess.run(cmd, capture_output=True, text=True)
        if r.returncode != 0:
            sys.stderr.write(r.stdout + r.stderr)
            return 1
        r = subprocess.run([str(exe)], capture_output=True, text=True)
        sys.stdout.write(r.stdout)
        sys.stderr.write(r.stderr)
        if r.returncode != 0:
            return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
