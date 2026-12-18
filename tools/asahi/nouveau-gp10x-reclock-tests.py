#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Host tests for GP102/GP104/GP106/GP107 VBIOS MCLK, FBPA, PATRAM, and PLL logic."""

import argparse
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]


def extract_func(path, signature):
    lines = path.read_text().splitlines(keepends=True)
    matches = [i for i, l in enumerate(lines) if l.startswith(signature)]
    assert len(matches) == 1, f"expected 1 match for {signature!r} in {path}, got {len(matches)}"
    s = matches[0]
    # Walk back one line if the return type sits on the preceding line.
    if s > 0 and lines[s - 1].startswith("static "):
        s -= 1
    e = next(i for i in range(s + 1, len(lines)) if lines[i] == "}\n")
    return "".join(lines[s:e + 1])


def extract_block(path, start_marker, end_marker):
    lines = path.read_text().splitlines(keepends=True)
    s = next(i for i, l in enumerate(lines) if start_marker in l)
    e = next(i for i in range(s + 1, len(lines)) if end_marker in lines[i])
    return "".join(lines[s:e])


def mutate(code, name):
    if name == "drop-fbvddq-match-guard":
        old = "\t\t\t/* Skip DRAMPLL ranges that require an FBVDDQ step. */\n\t\t\tif ((cand_cfg.flags2 & 0x04) != (boot_fbvddq & 0x04))\n\t\t\t\tcontinue;"
        new = "\t\t\t/* mutated: FBVDDQ guard dropped */"
        assert old in code, "fbvddq match guard target missing"
        return code.replace(old, new, 1)
    if name == "drop-gddr5-type04-req":
        old = "\t\tu16 want_mask = (ram->type == NVKM_RAM_TYPE_GDDR5) ?\n\t\t\t\tGP100_FBPA_TRAIN_PAT_GDDR5 :\n\t\t\t\tGP100_FBPA_TRAIN_PAT_GDDR5X;"
        new = "\t\tu16 want_mask = GP100_FBPA_TRAIN_PAT_GDDR5X;"
        assert old in code, "gddr5 type04 mask target missing"
        return code.replace(old, new, 1)
    if name == "drop-fbpa-fuse-mask":
        old = "\t\tif (fbpo & BIT(fbp))\n\t\t\tcontinue;"
        new = "\t\t/* mutated: fbp disable ignored */"
        assert old in code, "fbpa fuse mask target missing"
        return code.replace(old, new, 1)
    if name == "truncate-pll-opp":
        old = "best_khz++;"
        assert old in code
        return code.replace(old, "(void)0;", 1)
    if name == "drop-qdr-mr8-bits":
        old = "\t\tcfg->mr8 = (cur_mr8 & ~0x00000223U) |\n\t\t\t   ((wr & 0x10) >> 3) | ((cl & 0x10) >> 4) |\n\t\t\t   0x00000220U;"
        new = "\t\tcfg->mr8 = (cur_mr8 & ~0x00000003U) |\n\t\t\t   ((wr & 0x10) >> 3) | ((cl & 0x10) >> 4);"
        assert old in code, "qdr mr8 target missing"
        return code.replace(old, new, 1)
    if name == "drop-nonqdr-stepdown-r200":
        old = "\tlow->r200 = (cur->r200 & ~0x18000000U) | 0x00008000U;"
        new = "\t/* mutated: r200 DRAMPLL bits not cleared */"
        assert old in code, "nonqdr stepdown r200 target missing"
        return code.replace(old, new, 1)
    raise ValueError(f"unknown mutation: {name}")


HARNESS_HEAD = r"""
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef uint8_t  u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
typedef int16_t  s16;
typedef int64_t  s64;

#define BIT(n) (1U << (n))
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define U32_MAX ((u32)~0U)
#define max_t(type, x, y) ({ type _x = (x); type _y = (y); _x > _y ? _x : _y; })
#define min_t(type, x, y) ({ type _x = (x); type _y = (y); _x < _y ? _x : _y; })
#define DIV_ROUND_CLOSEST_ULL(x, d) (((x) + ((d) / 2ULL)) / (d))
static inline u64 div_u64(u64 a, u32 b) { return a / b; }
#define kzalloc_obj(x) calloc(1, sizeof(x))
#define kfree(p) free(p)

enum nvkm_ram_type {
	NVKM_RAM_TYPE_UNKNOWN = 0,
	NVKM_RAM_TYPE_GDDR5,
	NVKM_RAM_TYPE_GDDR5X,
};

struct nvkm_bios {
	u8 *data;
	u32 size;
};

enum {
	CLK_SEL, CLK_DIV, CLK_SRC, CLK_MUX, CLK_CFG, CLK_COEFF,
	GPC_DIV, GPC_SRC, GPC_SEL, GPC_MUX, GPC_CFG, GPC_COEFF, CLK_COUNT
};

struct nvkm_iccsense {
	bool data_valid, rails;
	u32 power_w_max, power_w_crit;
	int sample;
};

struct nvkm_device {
	struct nvkm_iccsense *iccsense;
	struct nvkm_bios *bios;
	void *pmu;
	u32 chipset;
	u32 reg_fbps;
	u32 reg_fbpas_per_fbp;
	u32 reg_fbp_dis;
	u32 reg_fbpa_dis;
	u32 loop1_writes;
	u32 loop2_writes;
	u32 clk_regs[CLK_COUNT];
	bool reject_main, reject_boot_mux, stale_main;
	u32 gpc_cfg_writes;
	u32 bad_read, bad_bits;
	u32 fail_reg, fail_at, reads;
};

struct nvkm_subdev {
	struct nvkm_device *device;
};

struct nvkm_fb {
	struct nvkm_subdev subdev;
};

struct nvkm_ram {
	struct nvkm_fb *fb;
	enum nvkm_ram_type type;
};

struct bit_entry {
	u8 id;
	u8 version;
	u16 length;
	u16 offset;
};

struct nvbios_pll_vco {
	u32 min_freq;
	u32 max_freq;
	u32 min_inputfreq;
	u32 max_inputfreq;
	u8  min_m;
	u8  max_m;
	u8  min_n;
	u8  max_n;
};

struct nvbios_pll {
	u32 refclk;
	u8  min_p;
	u8  max_p;
	struct nvbios_pll_vco vco1;
};

struct nvbios_perfE {
	u8 pstate;
};

struct nvbios_perfS {
	struct {
		u32 nom;
	} v50;
};

struct nvbios_M0205E {
	u8 type;
};

struct nvbios_M0205S {
	u8 data;
};

struct nvbios_M0209E {
	u8 v02_07;
	u8 v03;
	u8 modulo;
};

struct nvbios_ramcfg {
	unsigned rammap_ver;
	unsigned rammap_hdr;
	unsigned rammap_min;
	unsigned rammap_max;
	unsigned rammap_10_04_02:1;
	unsigned rammap_10_04_08:1;
	unsigned rammap_11_08_01:1;
	unsigned rammap_11_08_0c:2;
	unsigned rammap_11_08_10:1;
	unsigned rammap_11_09_01ff:9;
	unsigned rammap_11_0a_03fe:9;
	unsigned rammap_11_0a_0400:1;
	unsigned rammap_11_0a_0800:1;
	unsigned rammap_11_0b_01f0:5;
	unsigned rammap_11_0b_0200:1;
	unsigned rammap_11_0b_0400:1;
	unsigned rammap_11_0b_0800:1;
	unsigned rammap_11_0d:8;
	unsigned rammap_11_0e:8;
	unsigned rammap_11_0f:8;
	unsigned rammap_11_11_0c:2;
};

struct nvbios_M0209S {
	u32 data[0x100];
};

static u8 g_strap;
static struct bit_entry g_bit_P;
static struct bit_entry g_bit_C;
static bool g_has_bit_P, g_has_bit_C;
static u32 g_rammap_off;
static u8  g_rammap_ver, g_rammap_hdr, g_rammap_cnt, g_rammap_len, g_rammap_snr, g_rammap_ssz;

struct mock_perf_item {
	u8  ver;
	u32 mclk_khz;
};
static struct mock_perf_item g_perfs[16];
static int g_nperfs;

struct mock_m0205 {
	u8 type;
	u8 m0209_idx;
};
static struct mock_m0205 g_m0205[16];
static int g_nm0205;
static u8 g_m0209_mode[16];

static u8 nvbios_rd08(struct nvkm_bios *b, u32 off)
{
	assert(off < b->size);
	return b->data[off];
}

static u16 nvbios_rd16(struct nvkm_bios *b, u32 off)
{
	assert(off + 2 <= b->size);
	return (u16)b->data[off] | ((u16)b->data[off + 1] << 8);
}

static u32 nvbios_rd32(struct nvkm_bios *b, u32 off)
{
	assert(off + 4 <= b->size);
	return (u32)b->data[off] | ((u32)b->data[off + 1] << 8) |
	       ((u32)b->data[off + 2] << 16) | ((u32)b->data[off + 3] << 24);
}

static int bit_entry(struct nvkm_bios *b, u8 id, struct bit_entry *out)
{
	(void)b;
	if (id == 'P' && g_has_bit_P) {
		*out = g_bit_P;
		return 0;
	}
	if (id == 'C' && g_has_bit_C) {
		*out = g_bit_C;
		return 0;
	}
	return -ENOENT;
}

static u32 nvbios_rammapTe(struct nvkm_bios *b, u8 *ver, u8 *hdr, u8 *cnt,
			   u8 *len, u8 *snr, u8 *ssz)
{
	(void)b;
	*ver = g_rammap_ver;
	*hdr = g_rammap_hdr;
	*cnt = g_rammap_cnt;
	*len = g_rammap_len;
	*snr = g_rammap_snr;
	*ssz = g_rammap_ssz;
	return g_rammap_off;
}

static u32 nvbios_rammapEe(struct nvkm_bios *bios, int idx,
			   u8 *ver, u8 *hdr, u8 *cnt, u8 *len)
{
	u8 snr, ssz;
	u32 rammap = nvbios_rammapTe(bios, ver, hdr, cnt, len, &snr, &ssz);

	if (rammap && idx < *cnt) {
		rammap = rammap + *hdr + (idx * (*len + (snr * ssz)));
		*hdr = *len;
		*cnt = snr;
		*len = ssz;
		return rammap;
	}
	return 0;
}

static u32 nvbios_rammapEp(struct nvkm_bios *bios, int idx,
			   u8 *ver, u8 *hdr, u8 *cnt, u8 *len,
			   struct nvbios_ramcfg *p)
{
	u32 data = nvbios_rammapEe(bios, idx, ver, hdr, cnt, len), temp;

	memset(p, 0, sizeof(*p));
	p->rammap_ver = *ver;
	p->rammap_hdr = *hdr;
	if (!data || *ver != 0x11)
		return 0;
	p->rammap_min = nvbios_rd16(bios, data + 0x00);
	p->rammap_max = nvbios_rd16(bios, data + 0x02);
	if (*hdr >= 0x10) {
		temp = nvbios_rd32(bios, data + 0x09);
		p->rammap_11_09_01ff = (temp & 0x000001ffU) >> 0;
		p->rammap_11_0a_03fe = (temp & 0x0003fe00U) >> 9;
		p->rammap_11_0a_0400 = (temp & 0x00040000U) >> 18;
		p->rammap_11_0a_0800 = (temp & 0x00080000U) >> 19;
		p->rammap_11_0b_01f0 = (temp & 0x01f00000U) >> 20;
		p->rammap_11_0b_0200 = (temp & 0x02000000U) >> 25;
		p->rammap_11_0b_0400 = (temp & 0x04000000U) >> 26;
		p->rammap_11_0b_0800 = (temp & 0x08000000U) >> 27;
		p->rammap_11_0d = nvbios_rd08(bios, data + 0x0d);
		p->rammap_11_0e = nvbios_rd08(bios, data + 0x0e);
		p->rammap_11_0f = nvbios_rd08(bios, data + 0x0f);
	}
	return data;
}

static u8 nvbios_ramcfg_index(struct nvkm_subdev *s)
{
	(void)s;
	return g_strap;
}

static u32 nvbios_perfEp(struct nvkm_bios *b, int idx, u8 *ver, u8 *hdr,
			 u8 *cnt, u8 *len, struct nvbios_perfE *e)
{
	(void)b;
	if (idx < 0 || idx >= g_nperfs)
		return 0;
	*ver = g_perfs[idx].ver;
	*hdr = 8;
	*cnt = 4;
	*len = 4;
	e->pstate = (u8)idx;
	return (u32)(idx + 1);
}

static u32 nvbios_perfSp(struct nvkm_bios *b, u32 data, u8 dom, u8 *ver,
			 u8 *hdr, u8 cnt, u8 len, struct nvbios_perfS *s)
{
	int idx = (int)data - 1;
	(void)b; (void)dom; (void)ver; (void)hdr; (void)cnt; (void)len;
	if (idx < 0 || idx >= g_nperfs)
		return 0;
	s->v50.nom = g_perfs[idx].mclk_khz;
	return data;
}

static u32 nvbios_M0205Ep(struct nvkm_bios *b, int idx, u8 *ver, u8 *hdr,
			  u8 *cnt, u8 *len, struct nvbios_M0205E *e)
{
	(void)b;
	if (idx < 0 || idx >= g_nm0205)
		return 0;
	*ver = 0x10; *hdr = 4; *cnt = 1; *len = 1;
	e->type = g_m0205[idx].type;
	return (u32)(idx + 1);
}

static u32 nvbios_M0205Sp(struct nvkm_bios *b, int idx, u8 ramcfg, u8 *ver,
			  u8 *hdr, struct nvbios_M0205S *s)
{
	(void)b; (void)ramcfg;
	if (idx < 0 || idx >= g_nm0205)
		return 0;
	*ver = 0x10; *hdr = 1;
	s->data = g_m0205[idx].m0209_idx;
	return (u32)(idx + 1);
}

static u32 nvbios_M0209Ep(struct nvkm_bios *b, int idx, u8 *ver, u8 *hdr,
			  u8 *cnt, u8 *len, struct nvbios_M0209E *e)
{
	(void)b;
	if (idx < 0 || idx >= 16)
		return 0;
	*ver = 0x10; *hdr = 4; *cnt = 1; *len = 4;
	e->v02_07 = g_m0209_mode[idx] ? g_m0209_mode[idx] : 1;
	e->v03 = 0;
	e->modulo = 1;
	return (u32)(idx + 1);
}

static u32 nvbios_M0209Sp(struct nvkm_bios *b, int idx, int sub, u8 *ver,
			  u8 *hdr, struct nvbios_M0209S *s)
{
	int i;
	(void)b; (void)sub;
	*ver = 0x10; *hdr = 4;
	for (i = 0; i < 0x100; i++)
		s->data[i] = (u32)((idx + i) & 0x0f);
	return (u32)(idx + 1);
}

static u32 clk_reg(u32 reg)
{
	switch (reg) {
	case GP100_TRIM_SYS_SEL_VCO: return CLK_SEL;
	case GP100_TRIM_GPC_ALT_DIV: return GPC_DIV;
	case GP100_TRIM_GPC_ALT_SRC: return GPC_SRC;
	case GP100_TRIM_GPC_NAFLL_SEL: return GPC_SEL;
	case GP100_GPC_NAFLL_MUX: return GPC_MUX;
	case GP100_GPCPLL_CFG: return GPC_CFG;
	case GP100_GPCPLL_COEFF: return GPC_COEFF;
	default: return reg;
	}
}

static u32 nvkm_rd32(struct nvkm_device *d, u32 reg)
{
	reg = clk_reg(reg);
	if (d->fail_at && reg == d->fail_reg && ++d->reads == d->fail_at)
		return U32_MAX;
	if (reg == GPC_SEL && d->stale_main)
		return d->clk_regs[reg] | GP100_TRIM_GPC_NAFLL_SEL_EN;
	if ((reg == CLK_CFG || reg == GPC_CFG) && (d->clk_regs[reg] & GP100_PLL_CFG_ENABLE))
		return d->clk_regs[reg] | GP100_PLL_CFG_LOCK;
	if (reg < ARRAY_SIZE(d->clk_regs))
		return d->clk_regs[reg] ^ (reg == d->bad_read ? d->bad_bits : 0);
	if (reg == 0x022438) return d->reg_fbps;
	if (reg == 0x022458) return d->reg_fbpas_per_fbp;
	if (reg == 0x021d38) return d->reg_fbp_dis;
	if (reg == 0x021c14) return d->reg_fbpa_dis;
	return 0;
}

static void nvkm_wr32(struct nvkm_device *d, u32 reg, u32 val)
{
	reg = clk_reg(reg);
	if (reg == GPC_CFG)
		d->gpc_cfg_writes++;
	if (reg == GPC_SEL && d->reject_main && (val & GP100_TRIM_GPC_NAFLL_SEL_EN))
		return;
	if (reg == GPC_MUX && d->reject_boot_mux && (val & GP100_GPC_NAFLL_MUX_NAFLL))
		return;
	if (reg < ARRAY_SIZE(d->clk_regs))
		d->clk_regs[reg] = val;
	if (reg == 0x9a0918 || reg == 0x9a091c)
		d->loop1_writes++;
	else if (reg == 0x9a0900 || reg == 0x9a0904)
		d->loop2_writes++;
}
"""

CLOCK_STUBS = r"""
enum gp100_power_poll {
	GP100_POWER_INIT = 0,
	GP100_POWER_REQUEST,
	GP100_POWER_GUARD,
};

struct gp100_clk {
	struct { struct nvkm_subdev subdev; u32 boost_khz; } base;
	u32 base_gpc_khz, hw_max_khz, pwr_cap_khz, boost_accum_ms;
	bool pwr_sustained_capped, pwr_sensor_ok;
	int64_t pwr_last_tick;
	u32 boot_gpc_khz, sppll0_khz;
	bool boot_saved, gpc_writable, gpcpll_valid, gpcpll_dirty, reclocked;
	bool pmu_nafll, nafll_dirty;
	u32 boot_gpcpll_cfg, boot_gpcpll_coeff, boot_gpc_mux;
	u32 boot_nafll_sel, boot_alt_div, boot_alt_src;
	u32 cur_khz, cur_ddiv, cur_gpcpll_coeff;
	enum gp100_clk_src_mode cur_src;
	struct gp100_slave_clk sys, xbar;
};

static inline bool nvkm_pmu_nafll_ready(void *pmu) { (void)pmu; return false; }
static inline int nvkm_pmu_nafll_set_khz(void *pmu, u32 khz) { (void)pmu; (void)khz; return -ENODEV; }

#define min(a, b) min_t(u32, a, b)
#define max_t(type, x, y) ({ type _x = (x); type _y = (y); _x > _y ? _x : _y; })
typedef int64_t ktime_t;
typedef int64_t s64;
static ktime_t now_ms;
#define ktime_get() now_ms
#define ktime_add_ms(t, ms) ((t) + (ms))
#define ktime_ms_delta(t, last) ((t) - (last))
#define list_empty(rails) (!*(rails))
#define nvkm_iccsense_read_all(icc) ((icc)->sample)
#define DEFINE_RATELIMIT_STATE(name, ...) int name
#define __ratelimit(rs) (*(rs))
#define nvkm_info(sd, ...) ((void)(sd))
#define nvkm_error(sd, ...) ((void)(sd))
#define nvkm_warn(sd, ...) ((void)(sd))
#define nvkm_debug(sd, ...) ((void)(sd))
#define usleep_range(a, b) ((void)0)
#define udelay(us) ((void)0)
#define WRITE_ONCE(x, v) ((x) = (v))
#define gp100_clk_refresh_temp(c, p, uv, d) ((void)(c), (void)(p), (void)(uv), (void)(d), true)
#define gp100_clk_device_lost(b) ((void)(b), false)
"""

HARNESS_TESTS = r"""
static void wr16(u8 *buf, u32 off, u16 v)
{
	buf[off] = v & 0xff;
	buf[off + 1] = (v >> 8) & 0xff;
}

static void wr32(u8 *buf, u32 off, u32 v)
{
	buf[off] = v & 0xff;
	buf[off + 1] = (v >> 8) & 0xff;
	buf[off + 2] = (v >> 16) & 0xff;
	buf[off + 3] = (v >> 24) & 0xff;
}

static struct nvbios_pll make_refmpll(void)
{
	struct nvbios_pll p = {};
	p.refclk = 27000;
	p.min_p = 1;
	p.max_p = 63;
	p.vco1.min_m = 1;
	p.vco1.max_m = 2;
	p.vco1.min_n = 20;
	p.vco1.max_n = 120;
	p.vco1.min_freq = 800000;
	p.vco1.max_freq = 1620000;
	p.vco1.min_inputfreq = 13500;
	p.vco1.max_inputfreq = 27000;
	return p;
}

static struct nvbios_pll make_drampll(u32 max_vco_khz)
{
	struct nvbios_pll p = {};
	p.refclk = 27000;
	p.min_p = 1;
	p.max_p = 2;
	p.vco1.min_m = 1;
	p.vco1.max_m = 1;
	p.vco1.min_n = 2;
	p.vco1.max_n = 16;
	p.vco1.min_freq = 1600000;
	p.vco1.max_freq = max_vco_khz;
	p.vco1.min_inputfreq = 250000;
	p.vco1.max_inputfreq = 1000000;
	return p;
}

struct synth_range {
	u16 lo, hi;
	u8  base_flags1;
	u8  cmd_bank;
	u8  bank;
	u8  tidx;
	u8  flags1, flags2, flags7, flags8;
};

static void build_synth_ram_rom(u8 *rom, u32 rom_sz,
				const struct synth_range *ranges, int nranges,
				bool has_cmd, u8 telen,
				const u32 *perf_khz, int nperfs)
{
	u32 scripts_off = 0x100;
	u32 cmd_off = 0x140;
	u32 tbase = 0x200;
	u32 rbase = 0x600;
	u8  hdr = has_cmd ? 0x1a : 0x15;
	u8  len = has_cmd ? 0x14 : 0x12;
	u8  snr = 2, ssz = 9;
	int i;

	memset(rom, 0, rom_sz);
	g_strap = 0;

	/* BIT 'P' at 0x040: +8 points to timing table tbase */
	g_has_bit_P = true;
	g_bit_P.id = 'P';
	g_bit_P.version = 2;
	g_bit_P.length = 0x20;
	g_bit_P.offset = 0x040;
	wr32(rom, 0x040 + 8, tbase);

	/* Script offsets table: bank i -> 0x1000 + i * 0x10 */
	for (i = 0; i < 4; i++)
		wr32(rom, scripts_off + i * 4, 0x1000U + (u32)i * 0x10U);
	for (i = 0; i < 4; i++)
		wr32(rom, cmd_off + i * 4, 0x1200U + (u32)i * 0x10U);

	/* Timing table v0x20 at tbase */
	rom[tbase + 0] = 0x20;
	rom[tbase + 1] = 8;
	rom[tbase + 2] = telen;
	rom[tbase + 3] = 4;
	rom[tbase + 5] = 4;
	for (i = 0; i < 4; i++) {
		u32 te = tbase + 8 + (u32)i * telen;
		/* wl=3 (bits 11:7), cl=12 (bits 4:0) */
		wr32(rom, te + 0x04, (3U << 7) | 12U);
		/* wr=16 (bits 22:16) */
		wr32(rom, te + 0x08, (16U << 16));
		wr32(rom, te + 0x24, 0x11223344U);
		wr16(rom, te + 0x2c, 0x0105);
		rom[te + 0x2e] = 0x41;
		rom[te + 0x2f] = 0x02;
		rom[te + 0x30] = 0x23;
		wr16(rom, te + 0x31, 0x1234);
		if (telen >= 0x40)
			wr32(rom, te + 0x3c, 0xaa0000bbU);
	}

	/* RamMap v0x11 at rbase */
	g_rammap_off = rbase;
	g_rammap_ver = 0x11;
	g_rammap_hdr = hdr;
	g_rammap_cnt = (u8)nranges;
	g_rammap_len = len;
	g_rammap_snr = snr;
	g_rammap_ssz = ssz;

	wr32(rom, rbase + 0x10, scripts_off);
	rom[rbase + 0x14] = 4;
	if (has_cmd) {
		wr32(rom, rbase + 0x15, cmd_off);
		rom[rbase + 0x19] = 4;
	}

	for (i = 0; i < nranges; i++) {
		u32 e = rbase + hdr + (u32)i * ((u32)len + (u32)snr * ssz);
		u32 se = e + len + (u32)g_strap * ssz;

		wr16(rom, e + 0, ranges[i].lo);
		wr16(rom, e + 2, ranges[i].hi);
		wr32(rom, e + 4, 0x1000U + (u32)ranges[i].bank * 0x10U);
		rom[e + 0x11] = ranges[i].base_flags1;
		if (len > 0x13)
			rom[e + 0x13] = ranges[i].cmd_bank;
		rom[se + 0] = ranges[i].tidx;
		rom[se + 1] = ranges[i].flags1;
		rom[se + 2] = ranges[i].flags2;
		rom[se + 7] = ranges[i].flags7;
		rom[se + 8] = ranges[i].flags8;
	}

	g_nperfs = nperfs;
	for (i = 0; i < nperfs; i++) {
		g_perfs[i].ver = 0x50;
		g_perfs[i].mclk_khz = perf_khz[i];
	}
}

static void build_synth_clk_rom(u8 *rom, u32 rom_sz,
				u8 prog_type, u8 xbar_r_or_lo, u16 xbar_val,
				u8 sys_r_or_lo, u16 sys_val,
				u16 gpc_fmax_mhz, u16 xbar_max_mhz,
				u16 sys_max_mhz)
{
	u32 dom_tbl = 0x100;
	u32 prog_tbl = 0x200;
	u8  esz = 9;
	u8  pesz = 13, ssz = 3, scnt = 2, vfsz = 0, vfcnt = 0;
	u32 stride = pesz + ssz * scnt;
	u32 pe;

	memset(rom, 0, rom_sz);
	g_has_bit_C = true;
	g_bit_C.id = 'C';
	g_bit_C.version = 2;
	g_bit_C.length = 0x10;
	g_bit_C.offset = 0x080;
	wr32(rom, 0x080 + 0x08, dom_tbl);
	wr32(rom, 0x080 + 0x0c, prog_tbl);

	/* Clock Domain Table v0x10, hal=2, cnt=4 */
	rom[dom_tbl + 0] = 0x10;
	rom[dom_tbl + 1] = 7;
	rom[dom_tbl + 2] = esz;
	rom[dom_tbl + 3] = 4;
	rom[dom_tbl + 4] = 2;

	/* dom 0 = GPC2CLK MASTER, prog entries 0..1 */
	rom[dom_tbl + 7 + 0 * esz + 0] = 1;
	rom[dom_tbl + 7 + 0 * esz + 1] = 0;
	rom[dom_tbl + 7 + 0 * esz + 2] = 1;
	/* dom 1 = XBAR2CLK SLAVE of dom 0, prog entry 2..2 */
	rom[dom_tbl + 7 + 1 * esz + 0] = 2;
	rom[dom_tbl + 7 + 1 * esz + 1] = 2;
	rom[dom_tbl + 7 + 1 * esz + 2] = 2;
	rom[dom_tbl + 7 + 1 * esz + 3] = 0;
	/* dom 3 = SYS2CLK SLAVE of dom 0, prog entry 3..3 */
	rom[dom_tbl + 7 + 3 * esz + 0] = 2;
	rom[dom_tbl + 7 + 3 * esz + 1] = 3;
	rom[dom_tbl + 7 + 3 * esz + 2] = 3;
	rom[dom_tbl + 7 + 3 * esz + 3] = 0;

	/* Clock Programming Table v0x10: 4 entries */
	rom[prog_tbl + 0] = 0x10;
	rom[prog_tbl + 1] = 8;
	rom[prog_tbl + 2] = pesz;
	rom[prog_tbl + 3] = 4;
	rom[prog_tbl + 4] = ssz;
	rom[prog_tbl + 5] = scnt;
	rom[prog_tbl + 6] = vfsz;
	rom[prog_tbl + 7] = vfcnt;

	/* Entry 0: lower boot range (fmax = 800 MHz) with lower ratio 50/45 */
	pe = prog_tbl + 8 + 0 * stride;
	rom[pe + 0] = prog_type;
	wr16(rom, pe + 1, 800);
	rom[pe + pesz + 0] = 1;
	if (prog_type == 0)
		rom[pe + pesz + 1] = xbar_r_or_lo;
	else
		wr16(rom, pe + pesz + 1, 400);
	rom[pe + pesz + ssz + 0] = 3;
	if (prog_type == 0)
		rom[pe + pesz + ssz + 1] = sys_r_or_lo;
	else
		wr16(rom, pe + pesz + ssz + 1, 360);

	/* Entry 1: boost range (fmax = gpc_fmax_mhz) */
	pe = prog_tbl + 8 + 1 * stride;
	rom[pe + 0] = prog_type;
	wr16(rom, pe + 1, gpc_fmax_mhz);
	rom[pe + pesz + 0] = 1;
	if (prog_type == 0)
		rom[pe + pesz + 1] = (u8)xbar_val;
	else
		wr16(rom, pe + pesz + 1, xbar_val);
	rom[pe + pesz + ssz + 0] = 3;
	if (prog_type == 0)
		rom[pe + pesz + ssz + 1] = (u8)sys_val;
	else
		wr16(rom, pe + pesz + ssz + 1, sys_val);

	/* Entry 2: XBAR SLAVE max */
	pe = prog_tbl + 8 + 2 * stride;
	rom[pe + 0] = 2;
	wr16(rom, pe + 1, xbar_max_mhz);

	/* Entry 3: SYS SLAVE max */
	pe = prog_tbl + 8 + 3 * stride;
	rom[pe + 0] = 2;
	wr16(rom, pe + 1, sys_max_mhz);
}

static void setup_patram(bool include_type04)
{
	static const u8 g5x_types[] = { 0x00, 0x01, 0x06, 0x07, 0x08, 0x09 };
	int i, n = 0;

	memset(g_m0205, 0, sizeof(g_m0205));
	memset(g_m0209_mode, 0, sizeof(g_m0209_mode));
	for (i = 0; i < (int)ARRAY_SIZE(g5x_types); i++) {
		g_m0205[n].type = g5x_types[i];
		g_m0205[n].m0209_idx = (u8)n;
		n++;
	}
	if (include_type04) {
		g_m0205[n].type = 0x04;
		g_m0205[n].m0209_idx = (u8)n;
		n++;
	}
	g_nm0205 = n;
}

static void test_fbpa_topologies(void)
{
	struct nvkm_device d = {};

	/* GP102 full TITAN Xp: 6 FBP x 2 FBPA = 12 active */
	d.reg_fbps = 6; d.reg_fbpas_per_fbp = 2; d.reg_fbp_dis = 0; d.reg_fbpa_dis = 0;
	assert(gp100_ram_active_fbpa_mask(&d) == 0x0fffU);

	/* GP102 GTX 1080 Ti: 11 active (FBPA 5 fused off -> non-contiguous) */
	d.reg_fbps = 6; d.reg_fbpas_per_fbp = 2; d.reg_fbp_dis = 0; d.reg_fbpa_dis = BIT(5);
	assert(gp100_ram_active_fbpa_mask(&d) == 0x0fdfU);

	/* GP104 GTX 1080: 4 FBP x 2 FBPA = 8 active */
	d.reg_fbps = 4; d.reg_fbpas_per_fbp = 2; d.reg_fbp_dis = 0; d.reg_fbpa_dis = 0;
	assert(gp100_ram_active_fbpa_mask(&d) == 0x00ffU);

	/* GP106 GTX 1060 6GB (6 active) and harvested 5-active */
	d.reg_fbps = 3; d.reg_fbpas_per_fbp = 2; d.reg_fbp_dis = 0; d.reg_fbpa_dis = 0;
	assert(gp100_ram_active_fbpa_mask(&d) == 0x003fU);
	d.reg_fbpa_dis = BIT(5);
	assert(gp100_ram_active_fbpa_mask(&d) == 0x001fU);

	/* GP107 GTX 1050 Ti (4 active) and 1050 2GB (FBP 1 disabled -> 2 active) */
	d.reg_fbps = 2; d.reg_fbpas_per_fbp = 2; d.reg_fbp_dis = 0; d.reg_fbpa_dis = 0;
	assert(gp100_ram_active_fbpa_mask(&d) == 0x000fU);
	d.reg_fbp_dis = BIT(1);
	assert(gp100_ram_active_fbpa_mask(&d) == 0x0003U);

	/* Lost-GPU 0xffffffff fuses and overflow (>16 parts) must return 0 */
	d.reg_fbp_dis = 0xffffffffU;
	assert(gp100_ram_active_fbpa_mask(&d) == 0U);
	d.reg_fbp_dis = 0; d.reg_fbpa_dis = 0xffffffffU;
	assert(gp100_ram_active_fbpa_mask(&d) == 0U);
	d.reg_fbps = 9; d.reg_fbpas_per_fbp = 2; d.reg_fbpa_dis = 0;
	assert(gp100_ram_active_fbpa_mask(&d) == 0U);
}

static void test_gp102_gddr5x(void)
{
	u8 rom[0x1000];
	struct nvkm_bios bios = { .data = rom, .size = sizeof(rom) };
	struct nvkm_device dev = { .bios = &bios, .chipset = 0x132 };
	struct nvkm_fb fb = { .subdev = { .device = &dev } };
	struct nvkm_ram ram = { .fb = &fb, .type = NVKM_RAM_TYPE_GDDR5X };
	struct nvbios_pll ref = make_refmpll();
	struct nvbios_pll dram = make_drampll(4000000);
	struct gp100_ram_saved s = {};
	struct gp100_refmpll_plan rplan = {};
	struct gp100_drampll_plan dplan = {};
	struct gp100_ram_vbios_cfg cfg = {}, boot_cfg = {};
	u32 target = 0;
	/* GP102 GTX 1080 Ti: boot 405, mid 810, DRAMPLL 2000..3500, QDR 5508 */
	const struct synth_range ranges[] = {
		{  350,  500, 0x00, 0, 0, 0, 0, 0x04, 0x00, 0 },
		{  700, 1080, 0x00, 1, 1, 1, 0, 0x04, 0x00, 0 },
		{ 1800, 3500, 0x00, 2, 2, 2, 0, 0x04, 0x08, 0 },
		{ 4500, 5600, 0x80, 3, 3, 3, 0, 0x04, 0x08, 0 }, /* QDR */
	};
	const u32 perfs[] = { 405000, 810000, 5508000 };

	build_synth_ram_rom(rom, sizeof(rom), ranges, 4, true, 0x40, perfs, 3);
	s.mr3 = 0x00300123U;
	s.mr5 = 0x00500180U;
	s.mr8 = 0x00800220U;
	assert(gp100_ram_vbios_timing(&fb.subdev, 405, 0, 0, s.mr3, s.mr5, 0, s.mr8, &boot_cfg) == 0);
	assert(!boot_cfg.use_drampll && !boot_cfg.is_qdr);
	/* Non-QDR timings must preserve MR3/MR5 and non-QDR MR8 bits (0x220) */
	assert(boot_cfg.mr3 == s.mr3);
	assert(boot_cfg.mr5 == s.mr5);
	assert((boot_cfg.mr8 & 0x00800220U) == 0x00800220U);
	assert(gp100_ram_select_vbios_target(&fb.subdev, &ref, &dram, true,
					     boot_cfg.flags2 & 0x04, &s,
					     &target, &rplan, &dplan, &cfg) == 0);
	assert(cfg.use_drampll && !cfg.is_qdr);
	assert(cfg.has_cmd_bank && cfg.cmd_bank == 2);
	assert(cfg.t3c_2f8 != 0);
	assert(target >= 3400 && target <= 3500);
	assert(dplan.out_khz / 1000 == target);

	/* GDDR5X PATRAM succeeds WITHOUT type04 and never writes Loop 2 */
	setup_patram(false);
	dev.loop1_writes = 0; dev.loop2_writes = 0;
	assert(gp100_ram_train_load(&ram) == 0);
	assert(dev.loop1_writes > 0);
	assert(dev.loop2_writes == 0);
}

static void test_gp104_gddr5x_qdr_5005(void)
{
	u8 rom[0x1000];
	struct nvkm_bios bios = { .data = rom, .size = sizeof(rom) };
	struct nvkm_device dev = { .bios = &bios, .chipset = 0x134 };
	struct nvkm_fb fb = { .subdev = { .device = &dev } };
	struct nvbios_pll ref = make_refmpll();
	struct nvbios_pll dram = make_drampll(5000000);
	dram.vco1.max_n = 255;
	struct gp100_ram_saved s = {
		.mr0 = 0x00000025U,
		.mr1 = 0x00100030U,
		.mr3 = 0x00300023U,
		.mr5 = 0x00500180U,
		.mr7 = 0x00700088U,
		.mr8 = 0x00800400U,
	};
	struct gp100_refmpll_plan rplan = {};
	struct gp100_drampll_plan dplan = {};
	struct gp100_ram_vbios_cfg cfg = {}, boot_cfg = {};
	u32 target = 0;
	const struct synth_range ranges[] = {
		{    0,  540, 0x03, 0, 0, 0, 0x64, 0x9e, 0x81, 0x85 },
		{ 1300, 3350, 0x4b, 0, 2, 2, 0x20, 0x06, 0x0a, 0xc8 },
		{ 4500, 6000, 0xcb, 1, 2, 3, 0x00, 0x06, 0x0a, 0xc8 }, /* QDR */
	};
	const u32 perfs[] = { 405000, 810000, 5005000 };

	build_synth_ram_rom(rom, sizeof(rom), ranges, 3, true, 0x44, perfs, 3);
	assert(gp100_ram_vbios_timing(&fb.subdev, 405, s.mr0, s.mr1, s.mr3,
				      s.mr5, s.mr7, s.mr8, &boot_cfg) == 0);
	assert(!boot_cfg.use_drampll && !boot_cfg.is_qdr);
	assert(gp100_ram_select_vbios_target(&fb.subdev, &ref, &dram, true,
					     boot_cfg.flags2 & 0x04, &s,
					     &target, &rplan, &dplan, &cfg) == 0);
	assert(cfg.use_drampll && cfg.is_qdr);
	assert(cfg.has_cmd_bank && cfg.cmd_bank == 1);
	assert(target == 5005);
	/* SDM trims REFMPLL so DRAMPLL VCO stays strictly <= 5000 MHz */
	assert(dplan.use_sdm && dplan.ref_sdm < 0);
	assert(dplan.dram_vco_khz >= 4990000 && dplan.dram_vco_khz <= 5000000);
	assert((cfg.mr8 & 0x00000220U) == 0x00000220U);
	assert((cfg.mr3 & 0x00000120U) == 0x00000100U);
	assert((cfg.mr5 & 0x00000980U) == 0x00000800U);
}

static void test_gp104_inherited_nonqdr_stepdown(void)
{
	u8 rom[0x1000];
	struct nvkm_bios bios = { .data = rom, .size = sizeof(rom) };
	struct nvkm_device dev = { .bios = &bios, .chipset = 0x134 };
	struct nvkm_fb fb = { .subdev = { .device = &dev } };
	struct nvbios_pll ref = make_refmpll();
	struct gp100_refmpll_plan low_rplan = {};
	struct gp100_ram_vbios_cfg cur_cfg = {}, low_cfg = {};
	struct gp100_ram_saved cur_s = {}, low_s = {};
	u32 low_mhz = 0;
	const struct synth_range ranges[] = {
		{    0,  540, 0x03, 0, 0, 0, 0x64, 0x9e, 0x81, 0x85 },
		{ 1300, 3350, 0x4b, 0, 1, 2, 0x20, 0x06, 0x0a, 0xc8 },
		{ 4500, 6000, 0xcb, 1, 2, 3, 0x00, 0x06, 0x0a, 0xc8 }, /* QDR */
	};
	const u32 perfs[] = { 405000, 810000, 5005000 };

	build_synth_ram_rom(rom, sizeof(rom), ranges, 3, true, 0x44, perfs, 3);
	/* Inherited state left by non-QDR 3337 MHz DRAMPLL */
	cur_s.drampll_reg = 0x98010001U;
	cur_s.r1373ec = 0x00030000U;
	cur_s.r1373f0 = 0x00000002U;
	cur_s.rd40 = 0x00000020U;
	cur_s.r800 = 0x00000004U;
	cur_s.r808 = 0x7a880070U;
	cur_s.r200 = 0x1a8f1802U;
	cur_s.r824 = 0xf78c8f85U;
	cur_s.r82c = 0x00050000U;
	cur_s.r830 = 0x0067a090U;
	cur_s.r60c = 0xfd002050U;
	cur_s.r610 = 0x30033e77U;
	cur_s.r614 = 0x30033e77U;
	cur_s.r100778 = 0x00000333U;
	cur_s.r250 = 0x07d000a2U;
	cur_s.r978 = 0x887e1e0fU;
	cur_s.mr0 = 0x00000875U;
	cur_s.mr1 = 0x001000b0U;
	cur_s.mr3 = 0x00300023U;
	cur_s.mr5 = 0x00500180U;
	cur_s.mr7 = 0x00700000U;
	cur_s.mr8 = 0x00800400U;
	cur_s.has_mem_vref = true;
	cur_s.mem_vref_high = 0x2000U;
	cur_s.mem_vref_low = 0x1000U;
	cur_s.mem_vref_bits = 0x2000U;

	assert(gp100_ram_vbios_timing(&fb.subdev, 3337, cur_s.mr0, cur_s.mr1,
				      cur_s.mr3, cur_s.mr5, cur_s.mr7,
				      cur_s.mr8, &cur_cfg) == 0);
	assert(cur_cfg.use_drampll && !cur_cfg.is_qdr);
	assert(gp100_ram_select_vbios_low_refmpll(&fb.subdev, &ref,
						  cur_cfg.flags2 & 0x04,
						  &cur_s, &low_mhz,
						  &low_rplan, &low_cfg) == 0);
	assert(low_mhz == 405);
	assert(!low_cfg.use_drampll && !low_cfg.is_qdr);
	assert(low_rplan.out_khz == 405000);

	gp100_ram_build_low_refmpll_state(&cur_s, &low_cfg, &low_s);
	assert(low_s.drampll_reg == 0x98010002U);
	assert(low_s.r1373ec == 0x00010000U);
	assert(low_s.r1373f0 == 0x00000001U);
	assert((low_s.rd40 & 0x00000020U) == 0);
	assert(low_s.r808 == 0x48000070U);
	assert(low_s.r200 == 0x028f9802U);
	assert(low_s.r824 == 0x40848fe7U);
	assert(low_s.r82c == 0x00150000U);
	assert(low_s.r830 == 0x00271091U);
	assert(low_s.r250 == 0x07d000a3U);
	assert(low_s.r978 == 0x887a3e0fU);
	assert(low_s.mem_vref_bits == cur_s.mem_vref_low);
	assert((low_s.mr8 & 0x00000220U) == 0);
}

static void test_gp106_gddr5_fixed_fbvddq(void)
{
	u8 rom[0x1000];
	struct nvkm_bios bios = { .data = rom, .size = sizeof(rom) };
	struct nvkm_device dev = { .bios = &bios, .chipset = 0x136 };
	struct nvkm_fb fb = { .subdev = { .device = &dev } };
	struct nvkm_ram ram = { .fb = &fb, .type = NVKM_RAM_TYPE_GDDR5 };
	struct nvbios_pll ref = make_refmpll();
	struct nvbios_pll dram = make_drampll(3600000);
	struct gp100_ram_saved s = {};
	struct gp100_refmpll_plan rplan = {};
	struct gp100_drampll_plan dplan = {};
	struct gp100_ram_vbios_cfg cfg = {}, boot_cfg = {};
	u32 target = 0;
	/* GP106 GTX 1060 GDDR5: fixed FBVDDQ (flags2=0x00), P0 = 2002 MHz DRAMPLL, short telen=0x33 */
	const struct synth_range ranges[] = {
		{  350,  500, 0x00, 0, 0, 0, 0, 0x00, 0x00, 0 },
		{  700, 1080, 0x00, 0, 1, 1, 0, 0x00, 0x00, 0 },
		{ 1600, 2100, 0x00, 1, 2, 2, 0, 0x00, 0x08, 0 },
	};
	const u32 perfs[] = { 405000, 810000, 2002000 };

	build_synth_ram_rom(rom, sizeof(rom), ranges, 3, true, 0x33, perfs, 3);
	assert(gp100_ram_vbios_timing(&fb.subdev, 405, 0, 0, 0, 0, 0, 0, &boot_cfg) == 0);
	assert((boot_cfg.flags2 & 0x04) == 0);
	assert(gp100_ram_select_vbios_target(&fb.subdev, &ref, &dram, true,
					     boot_cfg.flags2 & 0x04, &s,
					     &target, &rplan, &dplan, &cfg) == 0);
	assert(cfg.use_drampll);
	assert(target == 2002);
	assert(dplan.out_khz >= 1980000 && dplan.out_khz <= 2002000);
	assert(cfg.t3c_508 == 0); /* telen=0x33 omits 0x3c */

	/* GDDR5 PATRAM MUST reject missing type04 and MUST write Loop 2 when present */
	setup_patram(false);
	assert(gp100_ram_train_load(&ram) == -EINVAL);
	setup_patram(true);
	dev.loop1_writes = 0; dev.loop2_writes = 0;
	assert(gp100_ram_train_load(&ram) == 0);
	assert(dev.loop1_writes > 0);
	assert(dev.loop2_writes > 0);
}

static void test_gp107_gddr5_and_fbvddq_guard(void)
{
	u8 rom[0x1000];
	struct nvkm_bios bios = { .data = rom, .size = sizeof(rom) };
	struct nvkm_device dev = { .bios = &bios, .chipset = 0x137 };
	struct nvkm_fb fb = { .subdev = { .device = &dev } };
	struct nvbios_pll ref = make_refmpll();
	struct nvbios_pll dram = make_drampll(3600000);
	struct gp100_ram_saved s = {};
	struct gp100_refmpll_plan rplan = {};
	struct gp100_drampll_plan dplan = {};
	struct gp100_ram_vbios_cfg cfg = {}, boot_cfg = {};
	u32 target = 0;
	/* Case A: GP107 GTX 1050 Ti with hdr=0x15 (no cmd_bank), fixed FBVDDQ=0, P0=1752 MHz */
	const struct synth_range ranges_ok[] = {
		{  350,  500, 0x00, 0, 0, 0, 0, 0x00, 0x00, 0 },
		{  700, 1080, 0x00, 0, 1, 1, 0, 0x00, 0x00, 0 },
		{ 1400, 1800, 0x00, 0, 2, 2, 0, 0x00, 0x08, 0 },
	};
	const u32 perfs[] = { 405000, 810000, 1752000 };

	build_synth_ram_rom(rom, sizeof(rom), ranges_ok, 3, false, 0x33, perfs, 3);
	assert(gp100_ram_vbios_timing(&fb.subdev, 405, 0, 0, 0, 0, 0, 0, &boot_cfg) == 0);
	assert(gp100_ram_select_vbios_target(&fb.subdev, &ref, &dram, true,
					     boot_cfg.flags2 & 0x04, &s,
					     &target, &rplan, &dplan, &cfg) == 0);
	assert(cfg.use_drampll);
	assert(!cfg.has_cmd_bank);
	assert(target == 1752);

	/* Case B: DRAMPLL range requires FBVDDQ step (boot 0x00 -> target 0x04): MUST fall back to REFMPLL 810 */
	const struct synth_range ranges_step[] = {
		{  350,  500, 0x00, 0, 0, 0, 0, 0x00, 0x00, 0 },
		{  700, 1080, 0x00, 0, 1, 1, 0, 0x00, 0x00, 0 },
		{ 1400, 1800, 0x00, 0, 2, 2, 0, 0x04, 0x08, 0 },
	};
	build_synth_ram_rom(rom, sizeof(rom), ranges_step, 3, false, 0x33, perfs, 3);
	assert(gp100_ram_vbios_timing(&fb.subdev, 405, 0, 0, 0, 0, 0, 0, &boot_cfg) == 0);
	assert(gp100_ram_select_vbios_target(&fb.subdev, &ref, &dram, true,
					     boot_cfg.flags2 & 0x04, &s,
					     &target, &rplan, &dplan, &cfg) == 0);
	assert(!cfg.use_drampll);
	assert(target == 810);
}

static void test_pll_opp_roundtrip(void)
{
	const struct nvbios_pll pll = {
		.refclk = 25000, .min_p = 1, .max_p = 2,
		.vco1 = {
			.min_freq = 900000, .max_freq = 1100000,
			.min_inputfreq = 8000, .max_inputfreq = 9000,
			.min_m = 3, .max_m = 3, .min_n = 108, .max_n = 132,
		},
	};
	const u32 targets[] = { 1010000, 1000000, 505000, 500000, 1100000, 1200000 };

	assert(!gp100_pll_calc_mnp(&pll, 449999, NULL, NULL, NULL));

	for (unsigned int i = 0; i < ARRAY_SIZE(targets); i++) {
		u8 m, n, p, m2, n2, p2;
		u32 opp, rate;
		u64 numerator;

		rate = gp100_pll_calc_mnp(&pll, targets[i], &m, &n, &p);
		opp = gp100_pll_calc_mnp(&pll, targets[i], NULL, NULL, NULL);
		assert(opp && opp == rate && opp <= targets[i]);
		assert(gp100_pll_calc_mnp(&pll, opp, &m2, &n2, &p2) == rate);
		assert(m == m2 && n == n2 && p == p2);
		numerator = (u64)pll.refclk * n;
		assert((u64)(opp - 1) * m * p < numerator);
		assert((u64)opp * m * p >= numerator);
	}

	/* N = 121 needs the first whole kHz above 1008333 1/3. */
	assert(gp100_pll_calc_mnp(&pll, 1008334, NULL, NULL, NULL) == 1008334);
	assert(gp100_pll_calc_mnp(&pll, 1008333, NULL, NULL, NULL) == 1000000);
}

static void test_slave_clocks_and_bounds(void)
{
	u8 rom[0x400];
	struct nvkm_bios bios = { .data = rom, .size = sizeof(rom) };
	u8 xr = 0, sr = 0;
	u32 xm = 0, sm = 0;

	/* GP102/GP104 MASTER_RATIO: picks highest-fmax range (96%/90%, not boot 50%/45%) */
	build_synth_clk_rom(rom, sizeof(rom), 0, 50, 96, 45, 90, 1911, 1850, 1720);
	gp100_bios_parse_slaves(&bios, &xr, &xm, &sr, &sm);
	assert(xr == 96 && sr == 90);
	assert(xm == 1850000U && sm == 1720000U);

	/* GP106/GP107 MASTER_TABLE fallback: derives ratio from boost slave/master MHz */
	build_synth_clk_rom(rom, sizeof(rom), 1, 0, 1600, 0, 1400, 2000, 1650, 1450);
	gp100_bios_parse_slaves(&bios, &xr, &xm, &sr, &sm);
	assert(xr == 80 && sr == 70);
	assert(xm == 1650000U && sm == 1450000U);

	/* Truncated ROM past bios->size must safely return 0 without OOB read */
	bios.size = 0x205;
	gp100_bios_parse_slaves(&bios, &xr, &xm, &sr, &sm);
	assert(xr == 0 && sr == 0 && xm == 0 && sm == 0);
}

static void test_clock_read_errors(void)
{
	struct nvkm_device d = {};
	struct gp100_clk clk = {
		.base.subdev.device = &d, .boot_gpc_khz = 800000, .sppll0_khz = 1600000,
		.boot_saved = true, .gpc_writable = true, .gpcpll_valid = true,
		.boot_gpc_mux = GP100_GPC_NAFLL_MUX_NAFLL,
		.boot_nafll_sel = GP100_TRIM_GPC_NAFLL_SEL_EN,
	};
	struct gp100_clk_plan plan = { .m = 1, .n = 100, .p = 1, .khz = 2700000 };

	/* An unreadable boot mux must not authorize PLL powerdown. */
	assert(!gp100_clk_apply_gpcpll_locked(&clk, &plan, 1000000));
	d.fail_reg = GPC_MUX;
	d.fail_at = 1;
	d.gpc_cfg_writes = 0;
	assert(gp100_clk_restore_boot_locked(&clk) == -EIO);
	assert(clk.gpcpll_dirty && !d.gpc_cfg_writes);
	assert(!gp100_clk_restore_boot_locked(&clk));

	/* Keep cleanup pending through either failed configuration flush. */
	for (u32 i = 1; i <= 2; i++) {
		d.fail_at = 0;
		assert(!gp100_clk_apply_gpcpll_locked(&clk, &plan, 1000000));
		d.fail_reg = GPC_CFG;
		d.fail_at = i;
		d.reads = 0;
		assert(gp100_clk_restore_boot_locked(&clk) == -EIO);
		assert(clk.gpcpll_dirty);
		assert(!gp100_clk_restore_boot_locked(&clk));
	}

	/* The main select write took effect but could not be verified. */
	d.fail_reg = GPC_SEL;
	d.fail_at = 3;
	d.reads = 0;
	assert(gp100_clk_apply_gpcpll_locked(&clk, &plan, 1000000) == -EIO);
	assert(clk.cur_src == GP100_SRC_UNKNOWN && clk.gpcpll_dirty);
	assert(d.clk_regs[GPC_CFG] & GP100_PLL_CFG_ENABLE);
	assert(!gp100_clk_restore_boot_locked(&clk));

	/* The initial configuration and both lock checks must be readable. */
	d.fail_reg = GPC_CFG;
	for (u32 i = 1; i <= 6; i++) {
		d.fail_at = i;
		d.reads = 0;
		d.gpc_cfg_writes = 0;
		assert(gp100_pll_lock_offline(&d, GPC_CFG, GPC_COEFF, 1) == -EIO);
		assert(i != 1 || !d.gpc_cfg_writes);
		d.clk_regs[GPC_CFG] = 0;
	}
}

static void test_parked_pll_cleanup(void)
{
	struct nvkm_device d = {};
	struct gp100_clk clk = {
		.base.subdev.device = &d, .boot_gpc_khz = 800000, .sppll0_khz = 1600000,
		.boot_saved = true, .gpc_writable = true, .gpcpll_valid = true,
		.boot_gpc_mux = GP100_GPC_NAFLL_MUX_NAFLL,
		.boot_nafll_sel = GP100_TRIM_GPC_NAFLL_SEL_EN,
	};
	struct gp100_clk_plan plan = { .m = 1, .n = 100, .p = 1, .khz = 2700000 };

	for (int i = 0; i < 3; i++) {
		assert(!gp100_clk_apply_gpcpll_locked(&clk, &plan, 1000000));
		d.gpc_cfg_writes = 0;
		gp100_gpcpll_recover_locked(&clk);
		assert(!d.gpc_cfg_writes && clk.gpcpll_dirty);

		d.reject_boot_mux = true;
		assert(gp100_clk_restore_boot_locked(&clk) == -EIO);
		assert(clk.cur_src == GP100_SRC_SPPLL0 && clk.gpcpll_dirty);
		gp100_gpcpll_recover_locked(&clk);
		assert(!d.gpc_cfg_writes && clk.gpcpll_dirty);

		d.reject_boot_mux = false;
		d.fail_reg = GPC_SEL;
		d.reads = 0;
		d.fail_at = i == 1;
		d.stale_main = i == 2;
		gp100_gpcpll_recover_locked(&clk);
		if (i) {
			assert(clk.cur_src == GP100_SRC_UNKNOWN && clk.gpcpll_dirty);
			assert(!d.gpc_cfg_writes);
			d.stale_main = false;
			gp100_gpcpll_recover_locked(&clk);
			assert(!d.gpc_cfg_writes);
		} else {
			assert(clk.cur_src == GP100_SRC_SPPLL0 && !clk.gpcpll_dirty);
			assert(!(d.clk_regs[GPC_CFG] & GP100_PLL_CFG_ENABLE));
			d.reads = 0;
			d.fail_at = 1;
			gp100_gpcpll_recover_locked(&clk);
			assert(!d.reads);
		}
		d.fail_at = 0;
		assert(!gp100_clk_restore_boot_locked(&clk));
	}
}

static void test_unverified_boost(void)
{
	struct nvkm_iccsense icc = { .data_valid = true, .rails = true,
				     .power_w_max = 180000, .sample = -EIO };
	struct nvkm_device d = { .iccsense = &icc, .fail_reg = GPC_SEL, .fail_at = 3 };
	struct gp100_clk clk = {
		.base.subdev.device = &d, .boot_gpc_khz = 800000, .sppll0_khz = 1600000,
		.boot_saved = true, .gpc_writable = true, .gpcpll_valid = true,
		.boot_gpc_mux = GP100_GPC_NAFLL_MUX_NAFLL,
		.boot_nafll_sel = GP100_TRIM_GPC_NAFLL_SEL_EN,
		.cur_khz = 800000, .hw_max_khz = 2700000, .base_gpc_khz = 2200000,
		.base.boost_khz = 2400000, .pwr_last_tick = 1,
		.boost_accum_ms = GP100_PWR_SENSORLESS_BOOST_MS - 1000,
	};
	struct gp100_clk_plan plan = { .m = 1, .n = 100, .p = 1, .khz = 2700000 };
	struct gp100_clk lost;

	/* Hardware selected the PLL, but the last verified rate was idle. */
	d.clk_regs[GPC_SEL] = clk.boot_nafll_sel;
	assert(gp100_clk_apply_gpcpll_locked(&clk, &plan, 1000000) == -EIO);
	assert(d.clk_regs[GPC_SEL] & GP100_TRIM_GPC_NAFLL_SEL_EN);
	assert(clk.cur_src == GP100_SRC_UNKNOWN && clk.cur_khz <= clk.sppll0_khz);
	now_ms = 1001;
	lost = clk;
	lost.pwr_sensor_ok = true;
	gp100_clk_update_power_cap_locked(&lost, GP100_POWER_GUARD);
	assert(!lost.pwr_sensor_ok && lost.pwr_cap_khz == lost.base.boost_khz);

	/* Sensor failure must not relax a tighter measured power cap. */
	lost = clk;
	lost.pwr_sensor_ok = true;
	lost.pwr_cap_khz = lost.base_gpc_khz;
	gp100_clk_update_power_cap_locked(&lost, GP100_POWER_GUARD);
	assert(!lost.pwr_sensor_ok && lost.pwr_cap_khz == lost.base_gpc_khz);

	gp100_clk_update_power_cap_locked(&clk, GP100_POWER_GUARD);
	assert(clk.pwr_sustained_capped && clk.pwr_cap_khz == clk.base.boost_khz);
	now_ms += 1000;
	gp100_clk_update_power_cap_locked(&lost, GP100_POWER_GUARD);
	assert(lost.pwr_cap_khz == lost.base_gpc_khz);

	gp100_clk_update_power_cap_locked(&clk, GP100_POWER_GUARD);
	assert(clk.boost_accum_ms == GP100_PWR_SENSORLESS_BOOST_MS);
	assert(!gp100_clk_restore_boot_locked(&clk));
	now_ms += 1000;
	gp100_clk_update_power_cap_locked(&clk, GP100_POWER_GUARD);
	assert(clk.boost_accum_ms == GP100_PWR_SENSORLESS_BOOST_MS - 1000);
}

static void test_gpc_reselect(void)
{
	struct nvkm_device d = {};
	struct gp100_clk clk = {
		.base.subdev.device = &d, .boot_gpc_khz = 800000, .sppll0_khz = 1600000,
		.boot_saved = true, .gpc_writable = true, .gpcpll_valid = true,
		.boot_gpc_mux = GP100_GPC_NAFLL_MUX_NAFLL,
		.boot_nafll_sel = GP100_TRIM_GPC_NAFLL_SEL_EN,
	};
	struct gp100_clk_plan plan = { .m = 1, .n = 100, .p = 1, .khz = 2700000 };

	assert(!gp100_clk_apply_gpcpll_locked(&clk, &plan, 1000000));

	/* The select write succeeds but its readback still shows main. */
	d.stale_main = true;
	assert(gp100_clk_restore_boot_locked(&clk) == -EIO);
	assert(!(d.clk_regs[GPC_SEL] & GP100_TRIM_GPC_NAFLL_SEL_EN));

	/* The original coefficients alone cannot prove the PLL is selected. */
	d.stale_main = false;
	assert(!gp100_clk_apply_gpcpll_locked(&clk, &plan, 1000000));
	assert(d.clk_regs[GPC_SEL] & GP100_TRIM_GPC_NAFLL_SEL_EN);
	assert(d.clk_regs[GPC_CFG] & GP100_PLL_CFG_ENABLE);

	/* A failed park must still block PLL writes on the next restore. */
	d.bad_read = GPC_DIV;
	d.bad_bits = GP100_TRIM_GPC_ALT_DIV_EN;
	d.gpc_cfg_writes = 0;
	assert(gp100_clk_restore_boot_locked(&clk) == -EIO);
	assert(gp100_clk_restore_boot_locked(&clk) == -EIO);
	assert(!d.gpc_cfg_writes);
	d.bad_bits = 0;
	assert(!gp100_clk_restore_boot_locked(&clk));
	assert(d.clk_regs[GPC_CFG] == clk.boot_gpcpll_cfg);

	/* A partial divider restore also invalidates a known ALT rate. */
	clk.boot_nafll_sel = 0;
	clk.boot_alt_src = GP100_TRIM_GPC_ALT_SRC_SPPLL0;
	clk.boot_alt_div = GP100_TRIM_GPC_ALT_DIV_EN | 2;
	assert(!gp100_clk_park_sppll0_locked(&clk, 6));
	clk.cur_src = GP100_SRC_SPPLL0;
	clk.cur_ddiv = 6;
	d.bad_bits = GP100_TRIM_GPC_ALT_DIV_EN;
	assert(gp100_clk_restore_boot_locked(&clk) == -EIO);
	assert(d.clk_regs[GPC_DIV] == clk.boot_alt_div);
	assert(clk.cur_src != GP100_SRC_SPPLL0);
	d.bad_bits = 0;
	assert(!gp100_clk_restore_boot_locked(&clk));
}

static void test_gpc_restore(bool reject_main)
{
	struct nvkm_device d = { .reject_main = reject_main, .reject_boot_mux = reject_main };
	struct gp100_clk clk = {
		.base.subdev.device = &d, .boot_gpc_khz = 800000, .sppll0_khz = 1600000,
		.boot_saved = true, .gpc_writable = true, .gpcpll_valid = true,
		.boot_gpc_mux = GP100_GPC_NAFLL_MUX_NAFLL, .boot_gpcpll_cfg = GP100_PLL_CFG_IDDQ,
		.boot_nafll_sel = GP100_TRIM_GPC_NAFLL_SEL_EN, .boot_gpcpll_coeff = 1,
	};
	struct gp100_clk_plan plan = { .m = 1, .n = 100, .p = 1, .khz = 2700000 };

	d.clk_regs[GPC_MUX] = clk.boot_gpc_mux;
	d.clk_regs[GPC_SEL] = clk.boot_nafll_sel;
	d.clk_regs[GPC_CFG] = clk.boot_gpcpll_cfg;
	d.clk_regs[GPC_COEFF] = clk.boot_gpcpll_coeff;

	if (reject_main) {
		/* The PLL locks but selecting it and rolling back both fail. */
		assert(gp100_clk_apply_gpcpll_locked(&clk, &plan, 1000000) == -EIO);
	} else {
		assert(!gp100_clk_apply_gpcpll_locked(&clk, &plan, 1000000));
		d.reject_boot_mux = true;
		assert(gp100_clk_restore_boot_locked(&clk) == -EIO);
	}
	assert(clk.cur_src == GP100_SRC_SPPLL0);
	d.gpc_cfg_writes = 0;
	assert(gp100_clk_restore_boot_locked(&clk) == -EIO);
	assert(!d.gpc_cfg_writes);
	assert(d.clk_regs[GPC_CFG] & GP100_PLL_CFG_ENABLE);
	assert(!(d.clk_regs[GPC_SEL] & GP100_TRIM_GPC_NAFLL_SEL_EN));

	/* A later boot restore must also finish the offline PLL cleanup. */
	d.reject_main = d.reject_boot_mux = false;
	assert(!gp100_clk_restore_boot_locked(&clk));
	assert(d.clk_regs[GPC_CFG] == clk.boot_gpcpll_cfg);
	assert(d.clk_regs[GPC_COEFF] == clk.boot_gpcpll_coeff);
	assert(d.clk_regs[GPC_MUX] == clk.boot_gpc_mux);
	assert(d.clk_regs[GPC_SEL] == clk.boot_nafll_sel);

	d.gpc_cfg_writes = 0;
	assert(!gp100_clk_restore_boot_locked(&clk));
	assert(!d.gpc_cfg_writes);
}

static void test_slave_recovery(bool sys)
{
	struct nvkm_device d = {};
	struct gp100_clk clk = { .base.subdev.device = &d, .boot_gpc_khz = 800000 };
	struct gp100_slave_clk *s = sys ? &clk.sys : &clk.xbar;
	u32 boot = clk.boot_gpc_khz, boost = 2000000;

	*s = (struct gp100_slave_clk) {
		.enabled = true, .is_sys = sys, .pll = make_refmpll(),
		.ratio_pct = 50, .boot_khz = 400000, .max_khz = 1600000,
		.alt_div = CLK_DIV, .alt_src = CLK_SRC, .nafll_mux = CLK_MUX,
		.pll_cfg = CLK_CFG, .pll_coeff = CLK_COEFF,
		.boot_mux = GP100_SLAVE_NAFLL_MUX_NAFLL,
		.boot_alt_src = sys ? GP100_TRIM_SYS_ALT_SRC_MAIN | GP100_TRIM_SYS_ALT_SRC_PLL : 0,
	};
	d.clk_regs[CLK_SEL] = GP100_TRIM_SYS_SEL_VCO_XBAR;
	d.clk_regs[CLK_SRC] = s->boot_alt_src;
	d.clk_regs[CLK_MUX] = s->boot_mux;
	assert(gp100_clk_slaves_synced(&clk, boot));

	/* The first divider write can take effect even on a bad readback. */
	d.bad_read = CLK_DIV;
	d.bad_bits = GP100_TRIM_GPC_ALT_DIV_EN;
	assert(!gp100_clk_sync_slaves_locked(&clk, boost));
	assert(!gp100_clk_slaves_synced(&clk, boot));
	d.bad_bits = 0;
	assert(gp100_clk_sync_slaves_locked(&clk, boot));
	assert(d.clk_regs[CLK_DIV] == s->boot_alt_div);

	/* Both the PLL transition and its fallback fail the mux check. */
	d.bad_read = CLK_MUX;
	d.bad_bits = GP100_SLAVE_NAFLL_MUX_NAFLL;
	assert(!gp100_clk_sync_slaves_locked(&clk, boost));
	assert(!gp100_clk_slaves_synced(&clk, boot));
	assert(!gp100_clk_sync_slaves_locked(&clk, boot));
	d.bad_bits = 0;
	assert(gp100_clk_sync_slaves_locked(&clk, boot));
	assert(gp100_clk_slaves_synced(&clk, boot));
	assert(d.clk_regs[CLK_DIV] == s->boot_alt_div);

	/* An all-ones mux read must not qualify either domain for a drop. */
	assert(gp100_clk_sync_slaves_locked(&clk, boost));
	d.fail_reg = CLK_MUX;
	d.fail_at = 1;
	assert(!gp100_clk_sync_slaves_locked(&clk, boot));
	assert(!gp100_clk_slaves_synced(&clk, boot));
	assert(d.clk_regs[CLK_CFG] & GP100_PLL_CFG_ENABLE);
	assert(gp100_clk_sync_slaves_locked(&clk, boot));

	/* A failed main select may already be driving the slave from its PLL. */
	d.fail_reg = sys ? CLK_SRC : CLK_SEL;
	d.fail_at = sys ? 2 : 4;
	d.reads = 0;
	assert(!gp100_clk_sync_slaves_locked(&clk, boost));
	assert(!gp100_clk_slaves_synced(&clk, boot));
	assert(!gp100_clk_slaves_synced(&clk, boost));
	assert(d.clk_regs[CLK_CFG] & GP100_PLL_CFG_ENABLE);
	assert(gp100_clk_sync_slaves_locked(&clk, boot));

	/* A failed return to boot must invalidate the old PLL match too. */
	assert(gp100_clk_sync_slaves_locked(&clk, boost));
	assert(gp100_clk_slaves_synced(&clk, boost));
	d.bad_bits = GP100_SLAVE_NAFLL_MUX_NAFLL;
	assert(!gp100_clk_sync_slaves_locked(&clk, boot));
	assert(!gp100_clk_slaves_synced(&clk, boost));
	assert(!gp100_clk_sync_slaves_locked(&clk, boost));
	d.bad_bits = 0;
	assert(gp100_clk_sync_slaves_locked(&clk, boost));
	assert(gp100_clk_slaves_synced(&clk, boost));
	assert(sys ? d.clk_regs[CLK_SRC] & GP100_TRIM_SYS_ALT_SRC_MAIN :
		     d.clk_regs[CLK_SEL] & GP100_TRIM_SYS_SEL_VCO_XBAR);
}

int main(void)
{
	test_clock_read_errors();
	test_parked_pll_cleanup();
	test_unverified_boost();
	test_gpc_reselect();
	test_gpc_restore(false);
	test_gpc_restore(true);
	test_slave_recovery(false);
	test_slave_recovery(true);
	test_fbpa_topologies();
	test_gp102_gddr5x();
	test_gp104_gddr5x_qdr_5005();
	test_gp104_inherited_nonqdr_stepdown();
	test_gp106_gddr5_fixed_fbvddq();
	test_gp107_gddr5_and_fbvddq_guard();
	test_pll_opp_roundtrip();
	test_slave_clocks_and_bounds();
	puts("PASS: all nouveau GP102/GP104/GP106/GP107 host tests");
	return 0;
}
"""


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--mutation", choices=("drop-fbvddq-match-guard",
                                               "drop-gddr5-type04-req",
                                               "drop-fbpa-fuse-mask",
                                               "truncate-pll-opp",
                                               "drop-qdr-mr8-bits",
                                               "drop-nonqdr-stepdown-r200"))
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)

    ram_c = ROOT / "drivers/gpu/drm/nouveau/nvkm/subdev/fb/ramgp100.c"
    clk_c = ROOT / "drivers/gpu/drm/nouveau/nvkm/subdev/clk/gp100.c"

    defs = extract_block(ram_c, "#define GP100_PTOP_SCAL_NUM_FBPS",
                         "struct gp100_ram_saved {")
    saved_struct = extract_block(ram_c, "struct gp100_ram_saved {",
                                 "static bool")

    funcs = "\n".join([
        extract_block(clk_c, "enum gp100_clk_src_mode {", "struct gp100_clk {"),
        CLOCK_STUBS,
        extract_block(clk_c, "#define GP100_PWR_STEP_KHZ", "#define GP100_THERM_STEP_KHZ"),
        next(line for line in clk_c.with_suffix(".h").read_text().splitlines()
             if line.startswith("#define GP100_GPC2CLK_MIN_KHZ")),
        extract_func(clk_c, "gp100_clk_lowest_opp_khz(u32 sppll0_khz)\n"),
        extract_func(clk_c, "gp100_clk_sustained_cap_khz("),
        extract_func(clk_c, "gp100_clk_base_cap_khz("),
        extract_func(clk_c, "gp100_clk_power_mw_to_uw("),
        extract_func(clk_c, "gp100_clk_update_power_cap_locked("),
        extract_func(clk_c, "gp100_pll_calc_mnp("),
        *(extract_func(clk_c, f"gp100_{name}(") for name in (
            "gpc_mux_switch", "pll_lock_offline", "clk_park_sppll0_locked",
            "gpcpll_powerdown_locked", "gpcpll_recover_locked",
            "clk_select_sppll0_khz", "clk_restore_boot_locked",
            "clk_apply_gpcpll_locked",
            "slave_clk_target_khz", "slave_clk_park_sppll0_locked", "slave_mux_switch",
            "slave_clk_enable_main_locked", "slave_clk_powerdown_locked",
            "slave_clk_restore_boot_locked", "slave_clk_apply_locked", "slave_clk_synced",
            "clk_slaves_synced", "clk_sync_slaves_locked")),
        extract_func(ram_c, "gp100_ram_plan_refmpll("),
        extract_func(ram_c, "gp100_ram_plan_drampll_try("),
        extract_func(ram_c, "gp100_ram_plan_drampll("),
        extract_func(ram_c, "gp100_ram_vbios_timing("),
        extract_func(ram_c, "gp100_ram_train_type("),
        extract_func(ram_c, "gp100_ram_train_load("),
        extract_func(ram_c, "gp100_ram_active_fbpa_mask("),
        extract_func(ram_c, "gp100_ram_select_vbios_target("),
        extract_func(ram_c, "gp100_ram_select_vbios_low_refmpll("),
        extract_func(ram_c, "gp100_ram_build_low_refmpll_state("),
        extract_func(clk_c, "gp100_bios_parse_slaves("),
    ])

    if args.mutation:
        funcs = mutate(funcs, args.mutation)

    src = args.out / "test_gp10x_reclock.c"
    clock_defs = extract_block(clk_c, "#define GP100_PLL_CFG_ENABLE",
                               "#define GP100_TRIM_GPC_CNTR_CFG")
    src.write_text(clock_defs + HARNESS_HEAD + "\n" + defs + "\n" + saved_struct + "\n" +
                   funcs + "\n" + HARNESS_TESTS)

    for cc in ("clang", "gcc"):
        exe = args.out / f"test_gp10x_reclock_{cc}"
        cmd = [cc, "-std=gnu11", "-Wall", "-Wextra", "-Werror",
               "-Wno-unused-function", "-Wno-sign-compare",
               "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
               "-O1", "-g", str(src), "-o", str(exe)]
        r = subprocess.run(cmd, capture_output=True, text=True)
        if r.returncode != 0:
            sys.stderr.write(f"COMPILE FAIL ({cc}):\n{r.stderr}\n")
            return 1
        r = subprocess.run([str(exe)], capture_output=True, text=True)
        sys.stdout.write(r.stdout)
        sys.stderr.write(r.stderr)
        if r.returncode != 0:
            return r.returncode
    return 0


if __name__ == "__main__":
    sys.exit(main())
