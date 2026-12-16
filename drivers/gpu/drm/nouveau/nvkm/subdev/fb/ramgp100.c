/*
 * Copyright 2013 Red Hat Inc.
 *
 * Permission is hereby granted, free of charge, to any person obtaining a
 * copy of this software and associated documentation files (the "Software"),
 * to deal in the Software without restriction, including without limitation
 * the rights to use, copy, modify, merge, publish, distribute, sublicense,
 * and/or sell copies of the Software, and to permit persons to whom the
 * Software is furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.  IN NO EVENT SHALL
 * THE COPYRIGHT HOLDER(S) OR AUTHOR(S) BE LIABLE FOR ANY CLAIM, DAMAGES OR
 * OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE,
 * ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR
 * OTHER DEALINGS IN THE SOFTWARE.
 *
 * Authors: Ben Skeggs
 */
#include "ram.h"

#include <linux/delay.h>
#include <linux/jiffies.h>
#include <linux/math64.h>
#include <linux/mutex.h>
#include <linux/rwsem.h>
#include <linux/slab.h>

#include <engine/fifo.h>
#include <subdev/bios.h>
#include <subdev/bios/bit.h>
#include <subdev/bios/gpio.h>
#include <subdev/bios/init.h>
#include <subdev/bios/M0205.h>
#include <subdev/bios/M0209.h>
#include <subdev/bios/perf.h>
#include <subdev/bios/pll.h>
#include <subdev/bios/ramcfg.h>
#include <subdev/bios/rammap.h>
#include <subdev/gpio.h>

#define GP100_DRAMPLL_REG		0x132000
#define GP100_DRAMPLL_COEFF		0x132004
#define GP100_DRAMPLL_CFG2		0x132008
#define GP100_DRAMPLL_CFG4		0x132014
#define GP100_REFMPLL_REG		0x132020
#define GP100_REFMPLL_COEFF		0x132024
#define GP100_REFMPLL_CFG2		0x132028
#define GP100_REFMPLL_CFG3		0x13202c
#define GP100_REFMPLL_SSD0		0x132030
#define GP100_REFMPLL_SSD1		0x132034
#define GP100_TRIM_FBPA_CNTR_CFG	0x132128
#define GP100_TRIM_FBPA_CNTR_CNT	0x13212c
#define GP100_TRIM_MCLK_DIV		0x137270
#define GP100_TRIM_MCLK_ALT		0x137300
#define GP100_TRIM_MCLK_PLL_LOCK	0x137390
#define GP100_TRIM_MCLK_EC		0x1373ec
#define GP100_TRIM_MCLK_F0		0x1373f0
#define GP100_TRIM_MCLK_SEL		0x1373f4

#define GP100_PPWR_OUTPUT_SET		0x10a7e0
#define GP100_PPWR_OUTPUT_CLR		0x10a7e4
#define GP100_PPWR_OUTPUT_STAT		0x10a7c4
#define GP100_PPWR_FB_PAUSE		BIT(2)
#define GP100_PFIFO_FB_IFACE		0x0026f0
#define GP100_PGRAPH_BUSY		0x40060c
#define GP100_PGRAPH_STATUS		0x400700
#define GP100_FBPA_TRAIN_CMD_STOP	0x000c0000U

#define GP100_PTOP_SCAL_NUM_FBPS	0x022438
#define GP100_PTOP_SCAL_NUM_FBPAS_PER_FBP 0x022458
#define GP100_FUSE_OPT_FBP_DISABLE	0x021d38
#define GP100_FUSE_OPT_FBPA_DISABLE	0x021c14

#define GP100_FBPA_MAX_PARTS		16
#define GP100_FBPA_STRIDE		0x4000
#define GP100_FBPA_TRAIN_CMD_LOW	0x800a0000U
#define GP100_FBPA_TRAIN_CMD_QUSE_RW	0xa40e0000U
#define GP100_FBPA_TRAIN_CMD_RD		0xa4040000U
#define GP100_FBPA_TRAIN_CMD_WR		0xa4080000U
#define GP100_FBPA_TRAIN_CMD_QDR_QUSE_RW 0xa50e0000U
#define GP100_FBPA_TRAIN_CMD_QDR_RD	0xa5040000U
#define GP100_FBPA_TRAIN_CMD_QDR_WR	0xa5080000U
#define GP100_FBPA_TRAIN_CMD_TRACK	0x250c0000U
#define GP100_FBPA_QDR_PHASE_MASK	0x33330000U
#define GP100_FBPA_TRAIN_PAT_GDDR5X	0x03c3U
#define GP100_FBPA_TRAIN_PAT_GDDR5	0x03d3U
#define GP100_BIOS_MCLK_DOMAIN		0x02
#define GP100_DCB_GPIO_MEM_VREF		0x2e

#define GP100_PDISP_CAP			0x612004
#define GP100_PDISP_SOR_ARM(i)		(0x640200 + ((i) * 0x20))
#define GP100_PDISP_SOR_ASY(i)		(0x660200 + ((i) * 0x20))
#define GP100_PDISP_HEAD_ARM_CLK(h)	(0x640450 + ((h) * 0x300))
#define GP100_PDISP_HEAD_ASY_CLK(h)	(0x660450 + ((h) * 0x300))

#define GP100_MCLK_IDLE_QUIET_MS	2500U

struct gp100_ram_vbios_cfg {
	u32 tregs[10];
	u32 mr0;
	u32 mr1;
	u32 mr3;
	u32 mr5;
	u32 mr7;
	u32 mr8;
	u32 ec4;
	u32 t24_2e8;
	u32 t34_390;
	u32 t3c_2f8;
	u32 t3c_508;
	u16 rammap_lo;
	u16 rammap_hi;
	u16 r09_01ff;
	u16 r0a_03fe;
	u8  r0a_0400;
	u8  r0a_0800;
	u8  r0b_01f0;
	u8  r0b_0200;
	u8  r0b_0400;
	u8  r0b_0800;
	u8  r0d;
	u8  r0e;
	u8  r0f;
	u8  tidx;
	u8  bank;
	u8  cmd_bank;
	u8  base_flags1;
	u8  flags1;
	u8  flags2;
	u8  flags7;
	u8  flags8;
	u8  t2c_3f;
	u8  t2c_1fc0;
	u8  t30_07;
	u8  t30_f8;
	u8  ec8;
	bool has_cmd_bank;
	bool use_drampll;
	bool is_qdr;
};

struct gp100_refmpll_plan {
	u8  m;
	u8  n;
	u8  p;
	u32 vco_khz;
	u32 out_khz;
};

struct gp100_drampll_plan {
	u8  ref_m;
	u8  ref_n;
	u8  ref_p;
	s16 ref_sdm;
	u8  dram_n;
	u8  dram_p;
	bool use_sdm;
	u32 ref_out_khz;
	u32 dram_vco_khz;
	u32 out_khz;
};

struct gp100_ram_train {
	u16 mask;
	struct nvbios_M0209S remap;
	struct nvbios_M0209S type00;
	struct nvbios_M0209S type01;
	struct nvbios_M0209S type04;
	struct nvbios_M0209S type06;
	struct nvbios_M0209S type07;
	struct nvbios_M0209S type08;
	struct nvbios_M0209S type09;
};

struct gp100_ram_saved {
	u32 r050[GP100_FBPA_MAX_PARTS];
	u32 r200;
	u32 r090;
	u32 r250;
	u32 r2e8;
	u32 r2f8;
	u32 r390;
	u32 r400;
	u32 r410;
	u32 r420;
	u32 r430;
	u32 r440;
	u32 r444;
	u32 r468;
	u32 r508;
	u32 r590;
	u32 r604;
	u32 r60c;
	u32 r610;
	u32 r614;
	u32 r670;
	u32 r698;
	u32 r69c;
	u32 r800;
	u32 r808;
	u32 r824;
	u32 r82c;
	u32 r830;
	u32 r8d0;
	u32 r978;
	u32 rb00;
	u32 rb04;
	u32 rb08;
	u32 rb14;
	u32 rb18;
	u32 rd40;
	u32 rec4;
	u32 rec8;
	u32 r100778;
	u32 drampll_reg;
	u32 drampll_cfg2;
	u32 drampll_cfg4;
	u32 trim_div;
	u32 trim_alt;
	u32 r1373ec;
	u32 r1373f0;
	u32 coeff;
	u32 ssd0;
	u32 ssd1;
	u32 mr0;
	u32 mr1;
	u32 mr3;
	u32 mr5;
	u32 mr7;
	u32 mr8;
	u32 mem_vref_gaddr;
	u32 mem_vref_bits;
	u32 mem_vref_high;
	u32 mem_vref_low;
	bool has_mem_vref;
};

static bool
gp100_ram_poll_mask(struct nvkm_device *device, u32 reg, u32 mask, u32 val,
		    unsigned int timeout_us)
{
	unsigned int i;
	u32 v;

	for (i = 0; i < timeout_us; i += 5) {
		v = nvkm_rd32(device, reg);
		if (v == U32_MAX)
			return false;
		if ((v & mask) == val)
			return true;
		udelay(5);
	}
	v = nvkm_rd32(device, reg);
	return v != U32_MAX && (v & mask) == val;
}

static u32
gp100_ram_measure_mclk_mhz(struct nvkm_device *device)
{
	u32 save = nvkm_rd32(device, GP100_TRIM_FBPA_CNTR_CFG);
	u32 cnt, mhz = 0;
	int i;

	if (save == U32_MAX)
		return 0;

	nvkm_wr32(device, GP100_TRIM_FBPA_CNTR_CFG, BIT(24));
	for (i = 0; i < 20; i++) {
		usleep_range(5, 10);
		cnt = nvkm_rd32(device, GP100_TRIM_FBPA_CNTR_CNT);
		if (!cnt || cnt == U32_MAX)
			break;
	}
	/* Only start a measurement after observing the counter at zero. */
	if (cnt)
		goto restore;

	nvkm_wr32(device, GP100_TRIM_FBPA_CNTR_CFG,
		  BIT(20) | BIT(16) | 2700 | 0x30000000);
	usleep_range(200, 300);
	cnt = nvkm_rd32(device, GP100_TRIM_FBPA_CNTR_CNT);
	if (cnt != U32_MAX)
		mhz = ((cnt & 0x000fffff) * 40) / 1000;

restore:
	if (cnt == U32_MAX && nvkm_rd32(device, 0x000000) == U32_MAX)
		return 0;
	nvkm_wr32(device, GP100_TRIM_FBPA_CNTR_CFG, BIT(24));
	nvkm_wr32(device, GP100_TRIM_FBPA_CNTR_CFG, save);
	return mhz;
}

static void
gp100_ram_fb_flush(struct nvkm_device *device)
{
	nvkm_wr32(device, 0x070000, 0x00000001);
	gp100_ram_poll_mask(device, 0x070000, 0x00000002, 0, 20000);
}

static int
gp100_ram_plan_refmpll(const struct nvbios_pll *lim, u32 target_khz,
		       struct gp100_refmpll_plan *plan)
{
	u32 best_err = U32_MAX;
	u32 p, m;
	bool found = false;

	if (!lim->refclk || !target_khz || !lim->min_p || !lim->vco1.min_m)
		return -EINVAL;
	if (lim->vco1.min_freq > lim->vco1.max_freq)
		return -EINVAL;

	for (p = lim->min_p; p <= lim->max_p && p <= 63; p++) {
		u64 want_vco = (u64)target_khz * p;

		if (want_vco < lim->vco1.min_freq ||
		    want_vco > lim->vco1.max_freq)
			continue;

		for (m = lim->vco1.min_m; m <= lim->vco1.max_m && m <= 2; m++) {
			u32 upd = lim->refclk / m;
			u32 n, vco, actual, err;

			if (!upd)
				continue;
			n = DIV_ROUND_CLOSEST_ULL(want_vco, upd);
			if (n < lim->vco1.min_n || n > lim->vco1.max_n ||
			    n > 255)
				continue;
			vco = upd * n;
			if (vco < lim->vco1.min_freq ||
			    vco > lim->vco1.max_freq)
				continue;
			actual = vco / p;
			err = actual > target_khz ?
			      actual - target_khz : target_khz - actual;
			if (!found || err < best_err) {
				best_err = err;
				plan->m = m;
				plan->n = n;
				plan->p = p;
				plan->vco_khz = vco;
				plan->out_khz = actual;
				found = true;
			}
		}
	}

	return found ? 0 : -ERANGE;
}

static void
gp100_ram_plan_drampll_try(const struct nvbios_pll *reflim,
			   const struct nvbios_pll *dramlim,
			   u32 target_khz, u32 max_khz, u32 dp, u32 rp, u32 rm,
			   u32 *best_m, u32 *best_err, bool *found,
			   struct gp100_drampll_plan *plan)
{
	u32 eff_max = dramlim->vco1.max_freq / dp;
	u32 eff_target;
	u64 want_vco;
	u32 rn;

	if (max_khz && max_khz < eff_max)
		eff_max = max_khz;
	eff_target = min_t(u32, target_khz, eff_max);
	want_vco = (u64)eff_target * dp;

	for (rn = reflim->vco1.min_n; rn <= reflim->vco1.max_n && rn <= 255;
	     rn++) {
		/* REFMPLL with SSD0=0x4, SSD1=0 runs at (N+0.5)*refclk/(M*P). */
		u64 rvco = div_u64((u64)reflim->refclk * (2 * rn + 1), 2 * rm);
		u32 rin, dn, dvco, actual, err;
		s16 sdm = 0;
		bool use_sdm = false;

		if (rvco < reflim->vco1.min_freq ||
		    rvco > reflim->vco1.max_freq)
			continue;
		rin = div_u64(rvco, rp);
		if (!rin || rin < dramlim->vco1.min_inputfreq ||
		    rin > dramlim->vco1.max_inputfreq)
			continue;
		dn = DIV_ROUND_CLOSEST_ULL(want_vco, rin);
		if (dn < dramlim->vco1.min_n || dn > dramlim->vco1.max_n ||
		    dn > 255)
			continue;
		dvco = rin * dn;
		actual = dvco / dp;
		/*
		 * If the integer (N+0.5) REFMPLL point slightly overshoots the
		 * DRAMPLL VCO ceiling or target cap (e.g. 5005.8 MHz vs a 5000
		 * MHz VCO limit on GDDR5X), trim REFMPLL with a signed 13-bit
		 * SDM offset (SSD0=2, SSD1=sdm<<16) so both PLLs stay strictly
		 * inside VBIOS limits.
		 */
		if (dvco > dramlim->vco1.max_freq ||
		    (eff_max && actual > eff_max)) {
			u64 want_rin = div_u64(want_vco, dn);
			u64 want_rvco = want_rin * rp;
			u64 want_q13 = div_u64(want_rvco * 8192ULL * rm,
					       reflim->refclk);
			u64 base_q13 = (u64)(2 * rn + 1) * 4096ULL;
			s64 delta = (s64)want_q13 - (s64)base_q13;

			if (delta >= -4096 && delta <= 4095 &&
			    want_rvco >= reflim->vco1.min_freq &&
			    want_rvco <= reflim->vco1.max_freq &&
			    want_rin >= dramlim->vco1.min_inputfreq &&
			    want_rin <= dramlim->vco1.max_inputfreq) {
				u64 sdm_rvco = div_u64((u64)reflim->refclk *
						       (u64)(base_q13 + delta),
						       8192U * rm);
				u32 sdm_rin = div_u64(sdm_rvco, rp);
				u32 sdm_dvco = sdm_rin * dn;
				u32 sdm_act = sdm_dvco / dp;

				if (sdm_rvco >= reflim->vco1.min_freq &&
				    sdm_rvco <= reflim->vco1.max_freq &&
				    sdm_rin >= dramlim->vco1.min_inputfreq &&
				    sdm_rin <= dramlim->vco1.max_inputfreq &&
				    sdm_dvco >= dramlim->vco1.min_freq &&
				    sdm_dvco <= dramlim->vco1.max_freq &&
				    (!eff_max || sdm_act <= eff_max)) {
					rin = sdm_rin;
					dvco = sdm_dvco;
					actual = sdm_act;
					sdm = (s16)delta;
					use_sdm = true;
				}
			}
			if (!use_sdm) {
				if (dn <= dramlim->vco1.min_n)
					continue;
				dn--;
				dvco = rin * dn;
				if (dvco < dramlim->vco1.min_freq ||
				    dvco > dramlim->vco1.max_freq)
					continue;
				actual = dvco / dp;
				if (eff_max && actual > eff_max)
					continue;
			}
		}
		if (dvco < dramlim->vco1.min_freq ||
		    dvco > dramlim->vco1.max_freq)
			continue;
		err = actual > target_khz ?
		      actual - target_khz : target_khz - actual;
		/* Prefer smallest REFMPLL M divider (highest PFD rate). */
		if (!*found || rm < *best_m ||
		    (rm == *best_m && err < *best_err)) {
			*best_m = rm;
			*best_err = err;
			plan->ref_m = rm;
			plan->ref_n = rn;
			plan->ref_p = rp;
			plan->ref_sdm = sdm;
			plan->use_sdm = use_sdm;
			plan->dram_n = dn;
			plan->dram_p = dp;
			plan->ref_out_khz = rin;
			plan->dram_vco_khz = dvco;
			plan->out_khz = actual;
			*found = true;
		}
	}
}

static int
gp100_ram_plan_drampll(const struct nvbios_pll *reflim,
		       const struct nvbios_pll *dramlim,
		       u32 target_khz, u32 max_khz,
		       struct gp100_drampll_plan *plan)
{
	u32 best_err = U32_MAX;
	u32 best_m = U32_MAX;
	u32 dp, rp, rm;
	bool found = false;

	if (!reflim->refclk || !target_khz || !reflim->min_p ||
	    !reflim->vco1.min_m || !dramlim->min_p || !dramlim->vco1.min_n)
		return -EINVAL;
	if (dramlim->vco1.min_m > 1 || dramlim->vco1.max_m < 1)
		return -EINVAL;
	if (reflim->vco1.min_freq > reflim->vco1.max_freq ||
	    dramlim->vco1.min_freq > dramlim->vco1.max_freq ||
	    dramlim->vco1.min_inputfreq > dramlim->vco1.max_inputfreq)
		return -EINVAL;

	for (dp = dramlim->min_p; dp <= dramlim->max_p && dp <= 2; dp++) {
		u32 eff_max = dramlim->vco1.max_freq / dp;
		u64 want_vco;

		if (max_khz && max_khz < eff_max)
			eff_max = max_khz;
		want_vco = (u64)min_t(u32, target_khz, eff_max) * dp;

		if (want_vco < dramlim->vco1.min_freq ||
		    want_vco > dramlim->vco1.max_freq)
			continue;

		for (rp = reflim->min_p; rp <= reflim->max_p && rp <= 63; rp++) {
			for (rm = reflim->vco1.min_m;
			     rm <= reflim->vco1.max_m && rm <= 2; rm++) {
				u32 upd = reflim->refclk / rm;

				if (!upd)
					continue;
				if (reflim->vco1.min_inputfreq &&
				    upd < reflim->vco1.min_inputfreq)
					continue;
				if (reflim->vco1.max_inputfreq &&
				    upd > reflim->vco1.max_inputfreq)
					continue;
				gp100_ram_plan_drampll_try(reflim, dramlim,
							   target_khz, max_khz,
							   dp, rp, rm,
							   &best_m, &best_err,
							   &found, plan);
			}
		}
	}

	return found ? 0 : -ERANGE;
}

static int
gp100_ram_vbios_timing(struct nvkm_subdev *subdev, u32 target_mhz,
		       u32 cur_mr0, u32 cur_mr1, u32 cur_mr3, u32 cur_mr5,
		       u32 cur_mr7, u32 cur_mr8,
		       struct gp100_ram_vbios_cfg *cfg)
{
	struct nvkm_bios *bios = subdev->device->bios;
	struct bit_entry bit_p;
	u8 ver, hdr, cnt, len, snr, ssz;
	u8 tver, thdr, telen, tcnt, strap, tidx = 0xff;
	u8 scripts_cnt = 0, cmd_cnt = 0;
	u32 rbase, tbase, te, script_off = 0, scripts_ptr = 0, cmd_ptr = 0;
	u16 t2c, t31;
	u8 t2e, t2f, t30;
	bool bank_found = false;
	int wl, cl, wr, at0, at1, dt, ds, xd, vh, lf, rq, i;

	memset(cfg, 0, sizeof(*cfg));

	rbase = nvbios_rammapTe(bios, &ver, &hdr, &cnt, &len, &snr, &ssz);
	if (!rbase || ver != 0x11 || !cnt || !snr || hdr < 0x15)
		return -ENOENT;
	if (rbase + hdr + (u32)cnt * ((u32)len + (u32)snr * ssz) > bios->size)
		return -EINVAL;

	scripts_ptr = nvbios_rd32(bios, rbase + 0x10);
	scripts_cnt = nvbios_rd08(bios, rbase + 0x14);
	if (hdr >= 0x1a) {
		cmd_ptr = nvbios_rd32(bios, rbase + 0x15);
		cmd_cnt = nvbios_rd08(bios, rbase + 0x19);
	}

	strap = nvbios_ramcfg_index(subdev);
	if (strap >= snr)
		return -EINVAL;

	for (i = 0; i < cnt; i++) {
		struct nvbios_ramcfg ramcfg;
		u8 ever, ehdr, ecnt, elen;
		u32 e = nvbios_rammapEp(bios, i, &ever, &ehdr, &ecnt, &elen,
					&ramcfg);

		if (!e || ever != 0x11)
			break;
		if (ramcfg.rammap_max && target_mhz >= ramcfg.rammap_min &&
		    target_mhz <= ramcfg.rammap_max) {
			u32 se = e + ehdr + strap * elen;

			cfg->rammap_lo = ramcfg.rammap_min;
			cfg->rammap_hi = ramcfg.rammap_max;
			script_off = nvbios_rd32(bios, e + 4);
			if (ehdr >= 0x10) {
				cfg->r09_01ff = ramcfg.rammap_11_09_01ff;
				cfg->r0a_03fe = ramcfg.rammap_11_0a_03fe;
				cfg->r0a_0400 = ramcfg.rammap_11_0a_0400;
				cfg->r0a_0800 = ramcfg.rammap_11_0a_0800;
				cfg->r0b_01f0 = ramcfg.rammap_11_0b_01f0;
				cfg->r0b_0200 = ramcfg.rammap_11_0b_0200;
				cfg->r0b_0400 = ramcfg.rammap_11_0b_0400;
				cfg->r0b_0800 = ramcfg.rammap_11_0b_0800;
				cfg->r0d = ramcfg.rammap_11_0d;
				cfg->r0e = ramcfg.rammap_11_0e;
				cfg->r0f = ramcfg.rammap_11_0f;
			}
			if (ehdr > 0x11)
				cfg->base_flags1 = nvbios_rd08(bios, e + 0x11);
			if (ehdr > 0x13)
				cfg->cmd_bank = nvbios_rd08(bios, e + 0x13) & 3;
			tidx = nvbios_rd08(bios, se + 0);
			if (elen > 1)
				cfg->flags1 = nvbios_rd08(bios, se + 1);
			if (elen > 2)
				cfg->flags2 = nvbios_rd08(bios, se + 2);
			if (elen > 7)
				cfg->flags7 = nvbios_rd08(bios, se + 7);
			if (elen > 8)
				cfg->flags8 = nvbios_rd08(bios, se + 8);
			break;
		}
	}
	if (tidx == 0xff)
		return -ERANGE;

	/* QDR (CK=MCLK/4, 16n prefetch) ranges set base_flags1 bit 7. */
	cfg->is_qdr = !!(cfg->base_flags1 & 0x80);
	cfg->use_drampll = !!(cfg->flags7 & 0x08);
	if (cmd_cnt > 16) {
		if (cfg->use_drampll)
			return -EINVAL;
		cmd_cnt = 0;
	}
	if (cmd_cnt && cmd_ptr && len > 0x13) {
		if (cfg->cmd_bank >= cmd_cnt)
			return -EINVAL;
		cfg->has_cmd_bank = true;
	}

	if (scripts_cnt &&
	    (scripts_ptr >= bios->size ||
	     scripts_ptr + (u32)scripts_cnt * 4 > bios->size))
		return -EINVAL;
	for (i = 0; i < scripts_cnt; i++) {
		if (nvbios_rd32(bios, scripts_ptr + i * 4) == script_off) {
			cfg->bank = i;
			bank_found = true;
			break;
		}
	}
	if (!bank_found || cfg->bank >= 16)
		return -ENOENT;

	if (bit_entry(bios, 'P', &bit_p) || bit_p.version != 2)
		return -ENOENT;

	tbase = nvbios_rd32(bios, bit_p.offset + 8);
	if (!tbase || tbase + 6 > bios->size)
		return -ENOENT;

	tver = nvbios_rd08(bios, tbase + 0);
	thdr = nvbios_rd08(bios, tbase + 1);
	telen = nvbios_rd08(bios, tbase + 2);
	tcnt = nvbios_rd08(bios, tbase + 5);
	if (!tcnt)
		tcnt = nvbios_rd08(bios, tbase + 3);
	if (tver != 0x20 || telen < 0x33 || tidx >= tcnt)
		return -EINVAL;

	te = tbase + thdr + tidx * telen;
	if (te + telen > bios->size)
		return -EINVAL;
	cfg->tregs[0] = nvbios_rd32(bios, te + 0x00); /* 0x9a0290 */
	cfg->tregs[1] = nvbios_rd32(bios, te + 0x04); /* 0x9a0294 */
	cfg->tregs[2] = nvbios_rd32(bios, te + 0x08); /* 0x9a0298 */
	cfg->tregs[3] = nvbios_rd32(bios, te + 0x0c); /* 0x9a029c */
	cfg->tregs[4] = nvbios_rd32(bios, te + 0x10); /* 0x9a02a0 */
	cfg->tregs[5] = nvbios_rd32(bios, te + 0x14); /* 0x9a02a4 */
	cfg->tregs[6] = nvbios_rd32(bios, te + 0x18); /* 0x9a02a8 */
	cfg->tregs[7] = nvbios_rd32(bios, te + 0x1c); /* 0x9a02ac */
	cfg->tregs[8] = nvbios_rd32(bios, te + 0x20); /* 0x9a02cc */
	cfg->tregs[9] = nvbios_rd32(bios, te + 0x28); /* 0x9a0248 */

	t2c = nvbios_rd16(bios, te + 0x2c);
	t2e = nvbios_rd08(bios, te + 0x2e);
	t2f = nvbios_rd08(bios, te + 0x2f);
	t30 = nvbios_rd08(bios, te + 0x30);
	t31 = nvbios_rd16(bios, te + 0x31);
	cfg->t2c_3f = t2c & 0x003f;
	cfg->t2c_1fc0 = (t2c & 0x1fc0) >> 6;
	cfg->t30_07 = t30 & 0x07;
	cfg->t30_f8 = (t30 & 0xf8) >> 3;
	cfg->ec4 = (((t31 >> 11) & 0x01) << 26) |
		   (((t31 >> 7) & 0x0f) << 17) |
		   (((t31 >> 3) & 0x0f) << 8) |
		   (t31 & 0x07);
	cfg->ec8 = (((t31 >> 15) & 0x01) << 5) | ((t31 >> 12) & 0x07);
	cfg->t24_2e8 = nvbios_rd32(bios, te + 0x24);
	if (telen >= 0x38)
		cfg->t34_390 = nvbios_rd32(bios, te + 0x34);
	if (telen >= 0x40) {
		u32 raw3c = nvbios_rd32(bios, te + 0x3c);

		cfg->t3c_2f8 = ((raw3c & 0x000000ffU) << 24) |
			       ((raw3c & 0x0000ff00U) << 8) |
			       ((raw3c & 0x00ff0000U) >> 8) |
			       ((raw3c & 0xff000000U) >> 24);
		cfg->t3c_508 = raw3c;
	}
	cfg->tidx = tidx;

	wl = (cfg->tregs[1] & 0x00000f80) >> 7;
	cl = cfg->tregs[1] & 0x0000001f;
	wr = (cfg->tregs[2] & 0x007f0000) >> 16;
	if (wl < 1 || wl > 7 || cl < 5 || cl > 36 || wr < 4 || wr > 35)
		return -EINVAL;
	cl -= 5;
	wr -= 4;

	at0 = (t2e & 0xc0) >> 6;
	at1 = (t2e & 0x30) >> 4;
	dt = t2e & 0x03;
	ds = t2f & 0x03;
	xd = !((cfg->flags1 >> 5) & 0x01);
	vh = (cfg->flags2 >> 4) & 0x01;
	lf = (cfg->flags1 >> 6) & 0x01;
	rq = target_mhz < 1000;

	cfg->mr0 = (cur_mr0 & ~0x00000f7fU) |
		   ((wr & 0x0f) << 8) | ((cl & 0x0f) << 3) | (wl & 0x07);
	cfg->mr1 = (cur_mr1 & ~0x000000bfU) |
		   ((xd & 0x01) << 7) |
		   (((cfg->is_qdr ? at1 : at0) & 0x03) << 4) |
		   ((dt & 0x03) << 2) | (ds & 0x03);
	cfg->mr3 = cur_mr3;
	cfg->mr5 = cur_mr5;
	cfg->mr7 = (cur_mr7 & ~0x00000088U) |
		   ((vh & 0x01) << 7) | ((lf & 0x01) << 3);
	if (cfg->is_qdr) {
		cfg->mr3 = (cur_mr3 & ~0x00000120U) | ((rq & 0x01) << 5) |
			   0x00000100U;
		cfg->mr5 = (cur_mr5 & ~0x00000180U) | 0x00000800U;
		cfg->mr8 = (cur_mr8 & ~0x00000223U) |
			   ((wr & 0x10) >> 3) | ((cl & 0x10) >> 4) |
			   0x00000220U;
	} else {
		cfg->mr8 = (cur_mr8 & ~0x00000003U) |
			   ((wr & 0x10) >> 3) | ((cl & 0x10) >> 4);
	}
	return 0;
}

static int
gp100_ram_train_type(struct nvkm_ram *ram, int i, u8 ramcfg,
		     struct gp100_ram_train *train)
{
	struct nvkm_bios *bios = ram->fb->subdev.device->bios;
	struct nvbios_M0205E m0205e;
	struct nvbios_M0205S m0205s;
	struct nvbios_M0209E m0209e, remap_e;
	struct nvbios_M0209S *remap = &train->remap;
	struct nvbios_M0209S *value;
	u8 ver, hdr, cnt, len;
	u32 data;

	data = nvbios_M0205Ep(bios, i, &ver, &hdr, &cnt, &len, &m0205e);
	if (!data)
		return -ENOENT;

	switch (m0205e.type) {
	case 0x00:
		value = &train->type00;
		break;
	case 0x01:
		value = &train->type01;
		break;
	case 0x04:
		value = &train->type04;
		break;
	case 0x06:
		value = &train->type06;
		break;
	case 0x07:
		value = &train->type07;
		break;
	case 0x08:
		value = &train->type08;
		break;
	case 0x09:
		value = &train->type09;
		break;
	default:
		return 0;
	}

	if (!nvbios_M0205Sp(bios, i, ramcfg, &ver, &hdr, &m0205s))
		return -EINVAL;
	i = m0205s.data;

	if (!nvbios_M0209Ep(bios, i, &ver, &hdr, &cnt, &len, &m0209e) ||
	    !m0209e.modulo)
		return -EINVAL;

	if (!nvbios_M0209Sp(bios, i, 0, &ver, &hdr, value))
		return -EINVAL;

	if (m0209e.v02_07 == 2) {
		if (!nvbios_M0209Ep(bios, m0209e.v03, &ver, &hdr, &cnt, &len,
				    &remap_e) || !remap_e.modulo)
			return -EINVAL;
		if (!nvbios_M0209Sp(bios, m0209e.v03, 0, &ver, &hdr, remap))
			return -EINVAL;
		for (i = 0; i < ARRAY_SIZE(value->data); i++) {
			if (value->data[i] >= ARRAY_SIZE(remap->data))
				return -EINVAL;
			value->data[i] = remap->data[value->data[i]];
		}
	} else if (m0209e.v02_07 != 1) {
		return -EINVAL;
	}

	train->mask |= BIT(m0205e.type);
	return 0;
}

static int
gp100_ram_train_load(struct nvkm_ram *ram)
{
	struct nvkm_subdev *subdev = &ram->fb->subdev;
	struct nvkm_device *device = subdev->device;
	u8 ramcfg = nvbios_ramcfg_index(subdev);
	struct gp100_ram_train *train;
	int ret = 0, i, j;

	train = kzalloc_obj(*train);
	if (!train)
		return -ENOMEM;

	for (i = 0; i < 0x100; i++) {
		ret = gp100_ram_train_type(ram, i, ramcfg, train);
		if (ret == -ENOENT) {
			ret = 0;
			break;
		}
		if (ret)
			break;
	}

	{
		u16 want_mask = (ram->type == NVKM_RAM_TYPE_GDDR5) ?
				GP100_FBPA_TRAIN_PAT_GDDR5 :
				GP100_FBPA_TRAIN_PAT_GDDR5X;

		if (!ret && (train->mask & want_mask) != want_mask)
			ret = -EINVAL;
	}

	if (!ret) {
		int pat_cnt = (ram->type == NVKM_RAM_TYPE_GDDR5X) ? 0x60 : 0x30;

		/*
		 * Load Loop 1 (0x9a0918/0x9a0920 via 0x9a0968/0x9a096c):
		 * 48 entries (0..0x2f) on GDDR5 and 96 entries (0..0x5f) on
		 * GDDR5X (double PATRAM depth for QDR burst length). Do not
		 * run the legacy Kepler/GDDR5 Loop 2 (0x9a0900/0x9a0904) on
		 * GDDR5X, where writing 0x9a0900/0x9a0904 corrupts SubP0/SubP1
		 * write-training state in 0x900940..954.
		 */
		for (i = 0; i < pat_cnt; i++) {
			for (j = 0; j < 8; j += 4) {
				nvkm_wr32(device, 0x9a0968 + j, i << 8);
				nvkm_wr32(device, 0x9a0920 + j,
					  (train->type08.data[i] << 4) |
					  train->type06.data[i]);
				nvkm_wr32(device, 0x9a0918 + j,
					  train->type00.data[i]);
				nvkm_wr32(device, 0x9a0920 + j, 0x00000100 |
					  (train->type09.data[i] << 4) |
					  train->type07.data[i]);
				nvkm_wr32(device, 0x9a0918 + j,
					  train->type01.data[i]);
			}
		}
		if (ram->type == NVKM_RAM_TYPE_GDDR5) {
			for (j = 0; j < 8; j += 4) {
				for (i = 0; i < 0x100; i++) {
					nvkm_wr32(device, 0x9a0968 + j, i);
					nvkm_wr32(device, 0x9a0900 + j,
						  train->type04.data[i]);
				}
			}
		}
	}

	kfree(train);
	return ret;
}

static void
gp100_ram_save_mem_vref(struct nvkm_device *device, struct gp100_ram_saved *s)
{
	struct dcb_gpio_func gpio;

	if (!device->gpio)
		return;
	if (nvkm_gpio_find(device->gpio, 0, GP100_DCB_GPIO_MEM_VREF,
			   DCB_GPIO_UNUSED, &gpio))
		return;
	if (gpio.line >= 32)
		return;

	s->mem_vref_gaddr = 0x00d610 + (gpio.line * 4);
	s->mem_vref_bits = nvkm_rd32(device, s->mem_vref_gaddr) & 0x00003000U;
	s->mem_vref_high = (gpio.log[1] ^ 2) << 12;
	s->mem_vref_low = (gpio.log[0] ^ 2) << 12;
	s->has_mem_vref = true;
}

static void
gp100_ram_write_mem_vref(struct nvkm_device *device, u32 gaddr, u32 bits)
{
	if ((nvkm_rd32(device, gaddr) & 0x00003000U) == bits)
		return;
	nvkm_mask(device, gaddr, 0x00003000U, bits);
	nvkm_wr32(device, 0x00d604, 0x00000001);
	udelay(20);
}

static void
gp100_ram_write_rammap_cfg(struct nvkm_device *device,
			   const struct gp100_ram_vbios_cfg *cfg)
{
	nvkm_mask(device, 0x9a0468, 0x001ff1ffU,
		  ((u32)cfg->r0a_03fe << 12) | cfg->r09_01ff);
	nvkm_mask(device, 0x9a0420, 0x00000001U, cfg->r0a_0400);
	nvkm_mask(device, 0x9a0430, 0x00000001U, cfg->r0a_0800);
	nvkm_mask(device, 0x9a0400, 0x0000001fU, cfg->r0b_01f0);
	nvkm_mask(device, 0x9a0410, 0x00000200U, (u32)cfg->r0b_0200 << 9);
	nvkm_mask(device, 0x9a0440, 0x00ffff00U,
		  ((u32)cfg->r0d << 16) | ((u32)cfg->r0f << 8));
	nvkm_mask(device, 0x9a0444, 0x0000ffa0U,
		  ((u32)cfg->r0e << 8) | ((u32)cfg->r0b_0800 << 7) |
		  ((u32)cfg->r0b_0400 << 5));
}

static void
gp100_ram_write_timings(struct nvkm_device *device,
			const struct gp100_ram_vbios_cfg *cfg)
{
	u32 t24c_hi = (cfg->tregs[9] & 0x7f000000) >> 24;
	u32 t24c;

	if (t24c_hi < cfg->t2c_1fc0)
		t24c_hi = cfg->t2c_1fc0;
	t24c = (nvkm_rd32(device, 0x9a024c) & ~0x7f000000U) | (t24c_hi << 24);

	nvkm_wr32(device, 0x9a0248, cfg->tregs[9]);
	nvkm_wr32(device, 0x9a0290, cfg->tregs[0]);
	nvkm_wr32(device, 0x9a0294, cfg->tregs[1]);
	nvkm_wr32(device, 0x9a0298, cfg->tregs[2]);
	nvkm_wr32(device, 0x9a029c, cfg->tregs[3]);
	nvkm_wr32(device, 0x9a02a0,
		  cfg->is_qdr ? (cfg->tregs[4] & ~BIT(28)) : cfg->tregs[4]);
	nvkm_wr32(device, 0x9a02a4, cfg->tregs[5]);
	nvkm_wr32(device, 0x9a02a8, cfg->tregs[6]);
	nvkm_wr32(device, 0x9a02ac, cfg->tregs[7]);
	nvkm_wr32(device, 0x9a02cc, cfg->tregs[8]);
	if (cfg->t24_2e8)
		nvkm_wr32(device, 0x9a02e8, cfg->t24_2e8);
	if (cfg->is_qdr) {
		if (cfg->t34_390)
			nvkm_wr32(device, 0x9a0390, cfg->t34_390);
		if (cfg->t3c_508)
			nvkm_wr32(device, 0x9a0508, cfg->t3c_508);
	} else {
		if (cfg->t3c_2f8)
			nvkm_wr32(device, 0x9a02f8, cfg->t3c_2f8);
	}
	nvkm_mask(device, 0x9a0250, 0x000003f0, cfg->t2c_3f << 4);
	nvkm_wr32(device, 0x9a024c, t24c);
	nvkm_mask(device, 0x9a0224, 0x001f0000, cfg->t30_f8 << 16);
}

static u32
gp100_ram_active_fbpa_mask(struct nvkm_device *device)
{
	u32 fbps = nvkm_rd32(device, GP100_PTOP_SCAL_NUM_FBPS);
	u32 fbpas = nvkm_rd32(device, GP100_PTOP_SCAL_NUM_FBPAS_PER_FBP);
	u32 fbpo = nvkm_rd32(device, GP100_FUSE_OPT_FBP_DISABLE);
	u32 fbpao = nvkm_rd32(device, GP100_FUSE_OPT_FBPA_DISABLE);
	u32 mask = 0;
	u32 fbp, k;

	if (!fbps || !fbpas || fbps > GP100_FBPA_MAX_PARTS ||
	    fbpas > GP100_FBPA_MAX_PARTS ||
	    fbps > GP100_FBPA_MAX_PARTS / fbpas)
		return 0;
	if (fbpo == 0xffffffffU || fbpao == 0xffffffffU)
		return 0;

	for (fbp = 0; fbp < fbps; fbp++) {
		if (fbpo & BIT(fbp))
			continue;
		for (k = 0; k < fbpas; k++) {
			u32 fbpa = fbp * fbpas + k;

			if (!(fbpao & BIT(fbpa)))
				mask |= BIT(fbpa);
		}
	}

	return mask;
}

static bool
gp100_ram_train_partitions(struct nvkm_device *device, u32 fbpa_mask, u32 cmd)
{
	bool ok = true;
	int i;

	for (i = 0; i < GP100_FBPA_MAX_PARTS; i++) {
		if (!(fbpa_mask & BIT(i)))
			continue;
		nvkm_wr32(device, 0x900910 + i * GP100_FBPA_STRIDE, cmd);
		nvkm_wr32(device, 0x900914 + i * GP100_FBPA_STRIDE, cmd);
	}
	for (i = 0; i < GP100_FBPA_MAX_PARTS; i++) {
		if (!(fbpa_mask & BIT(i)))
			continue;
		if (!gp100_ram_poll_mask(device,
					 0x900974 + i * GP100_FBPA_STRIDE,
					 0x0000000f, 0, 50000))
			ok = false;
	}
	return ok;
}

static void
gp100_ram_enter_self_refresh(struct nvkm_device *device, u32 v200_base)
{
	u32 v200 = v200_base & ~0x00000800U;

	nvkm_wr32(device, 0x9a0200, v200);
	nvkm_wr32(device, 0x9a0210, 0x00000000);
	udelay(2);
	nvkm_wr32(device, 0x9a0310, 0x00000001);
	udelay(2);
	nvkm_wr32(device, 0x9a0200, v200 | 0x80000000U);
	nvkm_wr32(device, 0x9a0314, 0x00000001);
	nvkm_wr32(device, 0x9a0200, v200);
	nvkm_wr32(device, 0x9a0090, 0x00000061);
	nvkm_wr32(device, 0x9a0090, 0xc000007f);
	udelay(5);
}

static bool
gp100_ram_switch_refmpll(struct nvkm_device *device, u32 fbpa_mask,
			 const struct gp100_ram_vbios_cfg *cfg,
			 u32 target_coeff, u32 target_ssd0, u32 target_ssd1,
			 const struct gp100_ram_saved *s, bool from_drampll,
			 bool from_qdr, bool drampll_active, bool rollback,
			 bool *pll_ok)
{
	u32 base_824 = s->r824 & ~0x800b0000U;
	u32 d808 = 0;
	u32 bval = (cfg->bank << 4) | cfg->bank;
	u32 cval = (cfg->cmd_bank << 4) | cfg->cmd_bank;
	bool train_ok;

	/* Pre-PLL FBIO DIGDLL reset (preserving card's own bit 18). */
	nvkm_wr32(device, 0x9a0698, 0x00000000);
	nvkm_wr32(device, 0x9a069c, 0x00000000);
	nvkm_wr32(device, 0x9a0824, base_824 | 0x00030000);
	nvkm_wr32(device, 0x9a1f38, 0x00010000);
	nvkm_wr32(device, 0x9a1f34, 0x00010000);
	nvkm_wr32(device, 0x9a0d34, 0x00000000);
	nvkm_wr32(device, 0x9a0824, base_824 | 0x800b0000);
	nvkm_wr32(device, 0x9a0824, base_824 | 0x00030000);
	if (from_drampll) {
		if (drampll_active) {
			nvkm_wr32(device, GP100_TRIM_MCLK_SEL, 0x00001112);
			nvkm_wr32(device, GP100_TRIM_MCLK_SEL, 0x00001110);
			nvkm_wr32(device, GP100_TRIM_MCLK_SEL, 0x00001100);
		}
		nvkm_wr32(device, GP100_DRAMPLL_REG,
			  from_qdr ? 0x98030000 : 0x98010000);
		nvkm_wr32(device, GP100_DRAMPLL_REG, s->drampll_reg);
		if (from_qdr) {
			nvkm_wr32(device, GP100_DRAMPLL_CFG2, s->drampll_cfg2);
			nvkm_wr32(device, GP100_DRAMPLL_CFG4, s->drampll_cfg4);
			nvkm_wr32(device, GP100_TRIM_MCLK_DIV, s->trim_div);
		}
		nvkm_wr32(device, GP100_TRIM_MCLK_ALT, s->trim_alt);
		nvkm_wr32(device, 0x9a0d40, s->rd40);
		nvkm_wr32(device, 0x9a0808, s->r808);
		nvkm_wr32(device, 0x9a0200, s->r200 & ~0x00000800U);
		nvkm_wr32(device, 0x9a0800, s->r800);
		nvkm_wr32(device, 0x9a0830, s->r830 | 0x01000000);
		nvkm_wr32(device, 0x9a0830, s->r830);
	} else {
		nvkm_wr32(device, GP100_TRIM_MCLK_SEL, 0x00010011);
		nvkm_wr32(device, GP100_TRIM_MCLK_SEL, 0x00010010);
		nvkm_wr32(device, GP100_TRIM_MCLK_SEL, 0x00010000);
	}

	/* Reprogram REFMPLL while bypassed. */
	nvkm_wr32(device, GP100_REFMPLL_REG, 0x20030000);
	nvkm_wr32(device, 0x137320, 0x00000000);
	nvkm_wr32(device, GP100_REFMPLL_SSD0, target_ssd0);
	nvkm_wr32(device, GP100_REFMPLL_SSD1, target_ssd1);
	nvkm_wr32(device, GP100_REFMPLL_COEFF, target_coeff);
	nvkm_wr32(device, GP100_REFMPLL_CFG3, 0x00000100);
	nvkm_wr32(device, GP100_REFMPLL_CFG2, 0x10080010);
	nvkm_wr32(device, GP100_REFMPLL_REG, 0x20030001);
	*pll_ok = gp100_ram_poll_mask(device, GP100_TRIM_MCLK_PLL_LOCK,
				      0x00020000, 0x00020000, 50000);
	if (!*pll_ok) {
		if (from_drampll && s->has_mem_vref)
			gp100_ram_write_mem_vref(device, s->mem_vref_gaddr,
						 s->mem_vref_bits);
		return false;
	}
	nvkm_wr32(device, GP100_REFMPLL_CFG3, 0x00000300);
	nvkm_wr32(device, GP100_REFMPLL_CFG2, 0x10040010);
	nvkm_wr32(device, GP100_TRIM_MCLK_SEL, 0x00010100);
	nvkm_wr32(device, GP100_TRIM_MCLK_SEL, 0x00010110);
	if (from_drampll)
		nvkm_wr32(device, GP100_TRIM_MCLK_F0, s->r1373f0);
	if (rollback)
		nvkm_wr32(device, GP100_TRIM_MCLK_EC, s->r1373ec);
	else
		nvkm_mask(device, GP100_TRIM_MCLK_EC, 0x00030000, 0x00010000);
	nvkm_wr32(device, GP100_TRIM_MCLK_SEL, 0x00010111);
	nvkm_wr32(device, GP100_TRIM_MCLK_SEL,
		  from_drampll ? 0x00000011 : 0x00000111);

	/* Restore boot MEM_VREF only after downclocking back to REFMPLL. */
	if (from_drampll && s->has_mem_vref)
		gp100_ram_write_mem_vref(device, s->mem_vref_gaddr,
					 s->mem_vref_bits);

	/* Select VBIOS shadow bank and release FBIO DIGDLL to re-lock. */
	nvkm_wr32(device, 0x9a065c, bval);
	if (cfg->has_cmd_bank)
		nvkm_mask(device, 0x9a08e0, 0x000000ff, cval);
	nvkm_wr32(device, 0x9a0670, s->r670 | 0x80000000);
	nvkm_wr32(device, 0x9a0698, rollback ? s->r698 : 0x00000000);
	nvkm_wr32(device, 0x9a069c, rollback ? s->r69c : 0x00000000);
	nvkm_wr32(device, 0x9a0ed4, 0x40000000);
	nvkm_wr32(device, 0x9a0ed4, 0x00000000);
	nvkm_wr32(device, 0x9a0824, base_824);
	udelay(from_drampll ? 300 : 15);
	nvkm_wr32(device, 0x9a0670, s->r670);

	if (from_drampll) {
		nvkm_wr32(device, 0x9a082c, s->r82c);
		if (from_qdr) {
			int i;

			nvkm_wr32(device, 0x9a08d0, s->r8d0);
			nvkm_wr32(device, 0x9a0590, s->r590);
			nvkm_wr32(device, 0x9a0508, s->r508);
			nvkm_wr32(device, 0x9a0390, s->r390);
			nvkm_wr32(device, 0x9a0468, s->r468);
			nvkm_wr32(device, 0x9a0420, s->r420);
			nvkm_wr32(device, 0x9a0430, s->r430);
			nvkm_wr32(device, 0x9a0400, s->r400);
			nvkm_wr32(device, 0x9a0410, s->r410);
			nvkm_wr32(device, 0x9a0440, s->r440);
			nvkm_wr32(device, 0x9a0444, s->r444);
			for (i = 0; i < GP100_FBPA_MAX_PARTS; i++) {
				if (fbpa_mask & BIT(i))
					nvkm_wr32(device,
						  0x900050 +
						  i * GP100_FBPA_STRIDE,
						  s->r050[i]);
			}
		}
		nvkm_wr32(device, 0x9a0614, s->r614);
		nvkm_wr32(device, 0x9a0610, s->r610);
		nvkm_wr32(device, 0x100778, s->r100778);
		nvkm_wr32(device, 0x9a0ec8, s->rec8);
		nvkm_wr32(device, 0x9a0ec4, s->rec4);
		nvkm_wr32(device, 0x9a0250, s->r250);
		nvkm_wr32(device, 0x9a0604, s->r604);
		nvkm_wr32(device, 0x9a060c, s->r60c);
		nvkm_wr32(device, 0x9a0b00, s->rb00);
		if (from_qdr) {
			nvkm_wr32(device, 0x9a0b04, s->rb04);
			nvkm_wr32(device, 0x9a0b08, s->rb08);
			nvkm_wr32(device, 0x9a0b14, s->rb14);
			nvkm_wr32(device, 0x9a0b18, s->rb18);
		}
	} else if (rollback) {
		nvkm_wr32(device, 0x9a0808, s->r808);
	} else {
		/* VBIOS-driven 0x9a0808 FBIO mode bits (matches ramgk104). */
		if (!(cfg->flags1 & 0x04))
			d808 |= 0x20200000;
		if (!(cfg->flags7 & 0x80))
			d808 |= 0x12800000;
		nvkm_mask(device, 0x9a0808, 0x33f00000, d808);
	}

	gp100_ram_write_timings(device, cfg);
	if (rollback) {
		nvkm_wr32(device, 0x9a02e8, s->r2e8);
		if (from_qdr) {
			nvkm_wr32(device, 0x9a0390, s->r390);
			nvkm_wr32(device, 0x9a0508, s->r508);
		} else {
			nvkm_wr32(device, 0x9a02f8, s->r2f8);
		}
	}

	/* Exit self-refresh and update GDDR5/GDDR5X mode registers. */
	nvkm_wr32(device, 0x9a0090, s->r090);
	udelay(5);
	nvkm_wr32(device, 0x9a0314, 0x00000001);
	nvkm_wr32(device, 0x9a0310, 0x00000001);
	nvkm_wr32(device, 0x9a0210, 0x80000000);
	udelay(2);

	/*
	 * Program MR8 first when exiting QDR mode so GDDR5X leaves QDR before
	 * MR0..MR7 are latched, with a settle + refresh cycle so the DRAM
	 * internal DLL/mode switch completes cleanly. Non-QDR boards keep the
	 * original MR0/MR8 (+ MR1/MR7 on DRAMPLL exit) sequence untouched.
	 */
	if (from_qdr) {
		u32 mr8_val = rollback ? s->mr8 : cfg->mr8;

		nvkm_wr32(device, 0x9a0354, mr8_val);
		udelay(1000);
		nvkm_wr32(device, 0x9a0200,
			  (s->r200 & ~0x00000800U) | 0x80000000);
		nvkm_wr32(device, 0x9a0318, 0x00000001);
		nvkm_wr32(device, 0x9a0200, s->r200 & ~0x00000800U);
		udelay(200);
		nvkm_wr32(device, 0x9a0354, mr8_val);
		udelay(500);
		nvkm_wr32(device, 0x9a0300, rollback ? s->mr0 : cfg->mr0);
		nvkm_wr32(device, 0x9a0330, rollback ? s->mr1 : cfg->mr1);
		nvkm_wr32(device, 0x9a0338, rollback ? s->mr3 : cfg->mr3);
		nvkm_wr32(device, 0x9a0340, rollback ? s->mr5 : cfg->mr5);
		nvkm_wr32(device, 0x9a0348, rollback ? s->mr7 : cfg->mr7);
		udelay(50);
	} else {
		nvkm_wr32(device, 0x9a0300, rollback ? s->mr0 : cfg->mr0);
		nvkm_wr32(device, 0x9a0354, rollback ? s->mr8 : cfg->mr8);
		if (from_drampll) {
			nvkm_wr32(device, 0x9a0330, s->mr1);
			nvkm_wr32(device, 0x9a0348, s->mr7);
		}
		udelay(2);
	}

	nvkm_wr32(device, 0x9a0200, (s->r200 & ~0x00000800U) | 0x80000000);
	nvkm_wr32(device, 0x9a0318, 0x00000001);
	nvkm_wr32(device, 0x9a0200, s->r200 & ~0x00000800U);
	udelay(2);

	/* Execute FBPA link training and latch trained delays. */
	if (from_drampll)
		nvkm_wr32(device, 0x9a0978, s->r978);
	nvkm_wr32(device, 0x9a0830, s->r830 | 0x00000001);
	train_ok = gp100_ram_train_partitions(device, fbpa_mask,
					      GP100_FBPA_TRAIN_CMD_LOW);
	udelay(500);
	nvkm_wr32(device, 0x9a0830, s->r830 | 0x01000000);
	nvkm_wr32(device, 0x9a0830, s->r830);
	return train_ok;
}

static bool
gp100_ram_switch_drampll(struct nvkm_device *device, u32 fbpa_mask,
			 const struct gp100_ram_vbios_cfg *cfg,
			 const struct gp100_drampll_plan *plan,
			 const struct gp100_ram_saved *s, bool *pll_ok)
{
	u32 ref_coeff = ((u32)plan->ref_p << 16) | ((u32)plan->ref_n << 8) |
			plan->ref_m;
	u32 dram_coeff = (((u32)plan->dram_p - 1) << 28) | (1U << 16) |
			 ((u32)plan->dram_n << 8) | 1U;
	u32 v200_post = cfg->is_qdr ?
			((s->r200 & ~0x00088800U) | 0x00000003U) :
			((s->r200 & ~0x00008800U) | 0x18800000U);
	u32 v808 = s->r808 & ~0x33f00000U;
	u32 v830_pre = (s->r830 & ~0x00800001U) | 0x00408010U;
	u32 v830_post = v830_pre & ~0x00007000U;
	u32 v824_hold = (s->r824 & ~0x770b0000U) | 0xb7080000U | 0x40000000U;
	u32 bval = (cfg->bank << 4) | cfg->bank;
	u32 cval = (cfg->cmd_bank << 4) | cfg->cmd_bank;
	u32 t30 = cfg->t30_07 & 7;
	bool ref_ok, dram_ok, train_ok;
	int i;

	if (!(cfg->flags1 & 0x04))
		v808 |= cfg->is_qdr ? 0x00200000U : 0x20200000U;
	if (!(cfg->flags7 & 0x80))
		v808 |= cfg->is_qdr ? 0x02800000U : 0x12800000U;
	v808 |= 0x00080000U;

	if (cfg->flags8 & 0x08)
		v830_post |= 0x00002000U;
	if (cfg->flags8 & 0x04)
		v830_post |= 0x00001000U;
	if (cfg->flags8 & 0x02)
		v830_post |= 0x00004000U;

	if (s->has_mem_vref)
		gp100_ram_write_mem_vref(device, s->mem_vref_gaddr,
					 !(cfg->flags2 & 0x08) ?
					 s->mem_vref_high : s->mem_vref_low);

	nvkm_wr32(device, 0x9a0698, 0x00000000);
	nvkm_wr32(device, 0x9a069c, 0x00000000);
	nvkm_wr32(device, 0x9a0824, v824_hold);
	nvkm_mask(device, 0x9a0d40, 0x00000020, 0x00000020);
	nvkm_mask(device, 0x9a0800, 0x00000004, 0x00000000);
	nvkm_wr32(device, GP100_TRIM_MCLK_F0, 0x00000003);
	nvkm_wr32(device, 0x9a0830, v830_pre);

	/* Bypass REFMPLL and reprogram it as the DRAMPLL input clock. */
	nvkm_wr32(device, GP100_TRIM_MCLK_SEL, 0x00010011);
	nvkm_wr32(device, GP100_TRIM_MCLK_SEL, 0x00010010);
	nvkm_wr32(device, GP100_TRIM_MCLK_SEL, 0x00010000);
	nvkm_wr32(device, GP100_REFMPLL_REG, 0x20030000);
	nvkm_wr32(device, 0x137320, 0x00000000);
	nvkm_wr32(device, GP100_REFMPLL_SSD0,
		  plan->use_sdm ? 0x00000002 : 0x00000004);
	nvkm_wr32(device, GP100_REFMPLL_SSD1,
		  plan->use_sdm ? ((u32)(u16)plan->ref_sdm << 16) : 0x00000000);
	nvkm_wr32(device, GP100_REFMPLL_COEFF, ref_coeff);
	nvkm_wr32(device, GP100_REFMPLL_CFG3, 0x00000100);
	nvkm_wr32(device, GP100_REFMPLL_CFG2, 0x10080010);
	nvkm_wr32(device, GP100_REFMPLL_REG, 0x20030001);
	ref_ok = gp100_ram_poll_mask(device, GP100_TRIM_MCLK_PLL_LOCK,
				     0x00020000, 0x00020000, 50000);
	if (!ref_ok) {
		*pll_ok = false;
		return false;
	}
	nvkm_wr32(device, GP100_REFMPLL_CFG3, 0x00000300);
	nvkm_wr32(device, GP100_REFMPLL_CFG2, 0x10040010);

	/* Lock DRAMPLL across all active FBPA partitions. */
	nvkm_wr32(device, GP100_TRIM_MCLK_SEL, 0x00000000);
	nvkm_wr32(device, GP100_DRAMPLL_REG,
		  cfg->is_qdr ? 0x98030000 : 0x98010000);
	if (cfg->is_qdr) {
		nvkm_mask(device, GP100_DRAMPLL_CFG2, 0x10000000, 0x10000000);
		nvkm_wr32(device, GP100_DRAMPLL_CFG4, 0x00000fff);
	}
	nvkm_wr32(device, GP100_DRAMPLL_COEFF, dram_coeff);
	nvkm_wr32(device, GP100_DRAMPLL_REG,
		  cfg->is_qdr ? 0x98030001 : 0x98010001);
	dram_ok = gp100_ram_poll_mask(device, GP100_TRIM_MCLK_PLL_LOCK,
				      0x00000002, 0x00000002, 50000);
	if (!dram_ok) {
		nvkm_wr32(device, GP100_DRAMPLL_REG, 0x18010000);
		*pll_ok = false;
		return false;
	}
	*pll_ok = true;

	/* Switch MCLK mux to DRAMPLL. */
	if (cfg->is_qdr)
		nvkm_mask(device, GP100_TRIM_MCLK_DIV, 0x0000000f, 0x00000003);
	nvkm_wr32(device, GP100_TRIM_MCLK_SEL, 0x00001100);
	nvkm_wr32(device, GP100_TRIM_MCLK_SEL, 0x00001110);
	nvkm_mask(device, GP100_TRIM_MCLK_EC, 0x00030000, 0x00030000);
	nvkm_wr32(device, GP100_TRIM_MCLK_F0, 0x00000002);
	nvkm_wr32(device, GP100_TRIM_MCLK_SEL, 0x00001112);
	nvkm_wr32(device, GP100_TRIM_MCLK_SEL, 0x00000012);

	/* Configure FBIO mode, DRAMPLL config (never bit 29), and DIGDLL. */
	nvkm_wr32(device, 0x9a0808, v808);
	nvkm_wr32(device, 0x9a0200, v200_post);
	nvkm_wr32(device, 0x9a0824, v824_hold & ~0x00000002U);
	nvkm_wr32(device, 0x9a0824, v824_hold & ~0x00000062U);
	nvkm_wr32(device, 0x9a1f38, 0x00010000);
	nvkm_wr32(device, 0x9a1f34, 0x00010000);
	nvkm_wr32(device, 0x9a0d34, 0x00000000);
	udelay(300);

	/* Select VBIOS FBIO delay and CMD delay banks and re-lock DIGDLL. */
	nvkm_wr32(device, 0x9a065c, bval);
	if (cfg->has_cmd_bank)
		nvkm_mask(device, 0x9a08e0, 0x000000ff, cval);
	nvkm_wr32(device, 0x9a0670, s->r670 | 0x80000000);
	nvkm_wr32(device, 0x9a0ed4, 0x40000000);
	nvkm_wr32(device, 0x9a0ed4, 0x00000000);
	udelay(300);
	nvkm_wr32(device, 0x9a0670, s->r670);

	nvkm_mask(device, 0x9a082c, cfg->is_qdr ? 0x00108000 : 0x00100000,
		  ((cfg->flags8 & 0x01) ? 0x00100000 : 0x00000000) |
		  (cfg->is_qdr ? 0x00008000 : 0x00000000));
	if (cfg->is_qdr) {
		nvkm_wr32(device, 0x9a08d0, 0x000f000f);
		nvkm_mask(device, 0x9a0590, 0x00020000, 0x00020000);
		for (i = 0; i < GP100_FBPA_MAX_PARTS; i++) {
			if (fbpa_mask & BIT(i))
				nvkm_wr32(device,
					  0x900050 + i * GP100_FBPA_STRIDE,
					  (s->r050[i] & ~0x0000ff00U) |
					  0x00005000U);
		}
		gp100_ram_write_rammap_cfg(device, cfg);
	}

	gp100_ram_write_timings(device, cfg);
	nvkm_mask(device, 0x9a060c, 0x00000080,
		  (cfg->flags8 & 0x10) ? 0x00000080 : 0x00000000);
	nvkm_mask(device, 0x9a0614, 0x70077000,
		  (t30 << 28) | (t30 << 16) | (t30 << 12));
	nvkm_mask(device, 0x9a0610, 0x70077000,
		  (t30 << 28) | (t30 << 16) | (t30 << 12));
	nvkm_mask(device, 0x100778, 0x00000777,
		  (t30 << 8) | (t30 << 4) | t30);
	nvkm_mask(device, 0x9a0ec8, 0x00000027, cfg->ec8);
	nvkm_mask(device, 0x9a0ec4, 0x041e0f07, cfg->ec4);
	if (!cfg->is_qdr)
		nvkm_mask(device, 0x9a0250, 0x00000001, 0x00000000);

	/* Exit self-refresh and program VBIOS GDDR5/GDDR5X mode registers. */
	nvkm_wr32(device, 0x9a0090, s->r090);
	udelay(5);
	nvkm_wr32(device, 0x9a0314, 0x00000001);
	nvkm_wr32(device, 0x9a0310, 0x00000001);
	nvkm_wr32(device, 0x9a0210, 0x80000000);
	udelay(2);

	if (cfg->is_qdr) {
		nvkm_wr32(device, 0x9a0354, cfg->mr8);
		udelay(1000);
		nvkm_wr32(device, 0x9a0348, cfg->mr7);
		udelay(200);
		nvkm_wr32(device, 0x9a0300, cfg->mr0);
		nvkm_wr32(device, 0x9a0330, cfg->mr1);
		nvkm_wr32(device, 0x9a0338, cfg->mr3);
		nvkm_wr32(device, 0x9a0340, cfg->mr5);
		udelay(200);
	} else {
		nvkm_wr32(device, 0x9a0300, cfg->mr0);
		nvkm_wr32(device, 0x9a0354, cfg->mr8);
		nvkm_wr32(device, 0x9a0330, cfg->mr1);
		nvkm_wr32(device, 0x9a0348, cfg->mr7);
		udelay(2);
	}

	nvkm_wr32(device, 0x9a0200, v200_post | 0x80000000U);
	nvkm_wr32(device, 0x9a0318, 0x00000001);
	nvkm_wr32(device, 0x9a0200, v200_post);
	udelay(cfg->is_qdr ? 200 : 2);

	/*
	 * 3-step DRAMPLL link training: QUSE+RD+WR, RD, then WR+WR_VREF.
	 * On GDDR5X QDR ranges, switch the 0x9a0b04/b08/b14/b18 upper 16-bit
	 * clock phase pattern from 2-phase (0x5555) to 4-phase QDR (0x3333)
	 * and issue QDR training commands (bit 24 set: 0xa50e/0xa504/0xa508).
	 */
	nvkm_wr32(device, 0x9a0830, v830_post);
	nvkm_mask(device, 0x9a0978, 0x0004200f, 0x0004000f);
	if (cfg->is_qdr) {
		nvkm_wr32(device, 0x9a0b04, GP100_FBPA_QDR_PHASE_MASK);
		nvkm_wr32(device, 0x9a0b08, GP100_FBPA_QDR_PHASE_MASK);
		nvkm_wr32(device, 0x9a0b14, GP100_FBPA_QDR_PHASE_MASK);
		nvkm_wr32(device, 0x9a0b18, GP100_FBPA_QDR_PHASE_MASK);
		gp100_ram_train_partitions(device, fbpa_mask,
					   GP100_FBPA_TRAIN_CMD_QDR_QUSE_RW);
		udelay(300);
		gp100_ram_train_partitions(device, fbpa_mask,
					   GP100_FBPA_TRAIN_CMD_QDR_RD);
		udelay(300);
		train_ok = gp100_ram_train_partitions(device, fbpa_mask,
						      GP100_FBPA_TRAIN_CMD_QDR_WR);
		udelay(500);
	} else {
		gp100_ram_train_partitions(device, fbpa_mask,
					   GP100_FBPA_TRAIN_CMD_QUSE_RW);
		udelay(200);
		gp100_ram_train_partitions(device, fbpa_mask,
					   GP100_FBPA_TRAIN_CMD_RD);
		udelay(200);
		train_ok = gp100_ram_train_partitions(device, fbpa_mask,
						      GP100_FBPA_TRAIN_CMD_WR);
		udelay(500);
	}

	if (train_ok) {
		if (cfg->is_qdr)
			nvkm_mask(device, 0x9a0800, 0x00000004, 0x00000004);
		for (i = 0; i < GP100_FBPA_MAX_PARTS; i++) {
			if (!(fbpa_mask & BIT(i)))
				continue;
			nvkm_wr32(device, 0x900910 + i * GP100_FBPA_STRIDE,
				  GP100_FBPA_TRAIN_CMD_TRACK);
			nvkm_wr32(device, 0x900914 + i * GP100_FBPA_STRIDE,
				  GP100_FBPA_TRAIN_CMD_TRACK);
		}
	}

	return train_ok;
}

static int
gp100_ram_select_vbios_target(struct nvkm_subdev *subdev,
			      const struct nvbios_pll *refmpll,
			      const struct nvbios_pll *drampll,
			      bool allow_drampll, u8 boot_fbvddq,
			      const struct gp100_ram_saved *s,
			      u32 *target_mhz,
			      struct gp100_refmpll_plan *rplan,
			      struct gp100_drampll_plan *dplan,
			      struct gp100_ram_vbios_cfg *cfg)
{
	struct nvkm_bios *bios = subdev->device->bios;
	struct nvbios_perfE perfe;
	struct nvbios_perfS perfs;
	struct gp100_refmpll_plan cand_rplan;
	struct gp100_drampll_plan cand_dplan;
	struct gp100_ram_vbios_cfg cand_cfg;
	u32 best_mhz = 0, max_perf_mhz = 0;
	u8 ver, hdr, cnt, len, snr, ssz;
	u32 rbase;
	int idx = 0, i;

	while (true) {
		u8 pver, phdr, pcnt, plen, sver, shdr;
		u32 data, subd, mhz;

		data = nvbios_perfEp(bios, idx++, &pver, &phdr, &pcnt, &plen,
				     &perfe);
		if (!data)
			break;
		if (pver < 0x50)
			continue;

		sver = pver;
		shdr = phdr;
		subd = nvbios_perfSp(bios, data, GP100_BIOS_MCLK_DOMAIN,
				     &sver, &shdr, pcnt, plen, &perfs);
		if (!subd || !perfs.v50.nom)
			continue;

		mhz = perfs.v50.nom / 1000;
		if (mhz > max_perf_mhz)
			max_perf_mhz = mhz;
		if (mhz <= best_mhz)
			continue;
		if (gp100_ram_vbios_timing(subdev, mhz, s->mr0, s->mr1, s->mr3,
					   s->mr5, s->mr7, s->mr8, &cand_cfg))
			continue;

		if (cand_cfg.use_drampll) {
			u32 max_khz = min_t(u32, perfs.v50.nom,
					    (u32)cand_cfg.rammap_hi * 1000);

			if (!allow_drampll || !drampll)
				continue;
			/* Skip DRAMPLL ranges that require an FBVDDQ step. */
			if ((cand_cfg.flags2 & 0x04) != (boot_fbvddq & 0x04))
				continue;
			if (gp100_ram_plan_drampll(refmpll, drampll, mhz * 1000,
						   max_khz, &cand_dplan))
				continue;
			if (cand_dplan.out_khz / 1000 < cand_cfg.rammap_lo ||
			    cand_dplan.out_khz / 1000 > cand_cfg.rammap_hi ||
			    cand_dplan.out_khz / 1000 <= best_mhz)
				continue;
			*dplan = cand_dplan;
		} else {
			if (gp100_ram_plan_refmpll(refmpll, mhz * 1000,
						   &cand_rplan))
				continue;
			*rplan = cand_rplan;
		}

		best_mhz = mhz;
		*cfg = cand_cfg;
	}

	/*
	 * When the card's highest Perf v0x50 P-states use QDR or require an
	 * FBVDDQ step, select the highest compatible non-QDR DRAMPLL range
	 * below max_perf_mhz from RamMap v0x11.
	 */
	if (allow_drampll && drampll && max_perf_mhz > best_mhz) {
		rbase = nvbios_rammapTe(bios, &ver, &hdr, &cnt, &len,
					&snr, &ssz);
		if (rbase && ver == 0x11 && cnt && snr && hdr >= 0x15 &&
		    rbase + hdr + (u32)cnt * ((u32)len + (u32)snr * ssz) <=
		    bios->size) {
			for (i = 0; i < cnt; i++) {
				u32 e = rbase + hdr + i * (len + snr * ssz);
				u16 lo = nvbios_rd16(bios, e + 0);
				u16 hi = nvbios_rd16(bios, e + 2);
				u32 cap_mhz;

				if (!hi || lo > max_perf_mhz)
					continue;
				cap_mhz = min_t(u32, max_perf_mhz, hi);
				if (cap_mhz <= best_mhz)
					continue;
				if (gp100_ram_vbios_timing(subdev, cap_mhz,
							   s->mr0, s->mr1,
							   s->mr3, s->mr5,
							   s->mr7, s->mr8,
							   &cand_cfg))
					continue;
				if (!cand_cfg.use_drampll)
					continue;
				if ((cand_cfg.flags2 & 0x04) !=
				    (boot_fbvddq & 0x04))
					continue;
				if (gp100_ram_plan_drampll(refmpll, drampll,
							   cap_mhz * 1000,
							   cap_mhz * 1000,
							   &cand_dplan))
					continue;
				if (cand_dplan.out_khz / 1000 < lo ||
				    cand_dplan.out_khz / 1000 <= best_mhz)
					continue;

				best_mhz = cand_dplan.out_khz / 1000;
				*dplan = cand_dplan;
				*cfg = cand_cfg;
			}
		}
	}

	if (!best_mhz)
		return -ENOENT;

	*target_mhz = best_mhz;
	return 0;
}

static int
gp100_ram_select_vbios_low_refmpll(struct nvkm_subdev *subdev,
				   const struct nvbios_pll *refmpll,
				   u8 boot_fbvddq,
				   const struct gp100_ram_saved *s,
				   u32 *low_mhz,
				   struct gp100_refmpll_plan *rplan,
				   struct gp100_ram_vbios_cfg *cfg)
{
	struct nvkm_bios *bios = subdev->device->bios;
	struct nvbios_perfE perfe;
	struct nvbios_perfS perfs;
	struct gp100_refmpll_plan cand_rplan;
	struct gp100_ram_vbios_cfg cand_cfg;
	u32 best_mhz = 0;
	int idx = 0;

	while (true) {
		u8 pver, phdr, pcnt, plen, sver, shdr;
		u32 data, subd, mhz;

		data = nvbios_perfEp(bios, idx++, &pver, &phdr, &pcnt, &plen,
				     &perfe);
		if (!data)
			break;
		if (pver < 0x50)
			continue;

		sver = pver;
		shdr = phdr;
		subd = nvbios_perfSp(bios, data, GP100_BIOS_MCLK_DOMAIN,
				     &sver, &shdr, pcnt, plen, &perfs);
		if (!subd || !perfs.v50.nom)
			continue;

		mhz = perfs.v50.nom / 1000;
		if (best_mhz && mhz >= best_mhz)
			continue;
		if (gp100_ram_vbios_timing(subdev, mhz, s->mr0, s->mr1, s->mr3,
					   s->mr5, s->mr7, s->mr8, &cand_cfg))
			continue;
		if (cand_cfg.use_drampll || cand_cfg.is_qdr)
			continue;
		if ((cand_cfg.flags2 & 0x04) != (boot_fbvddq & 0x04))
			continue;
		if (gp100_ram_plan_refmpll(refmpll, mhz * 1000, &cand_rplan))
			continue;

		best_mhz = mhz;
		*rplan = cand_rplan;
		*cfg = cand_cfg;
	}

	if (!best_mhz)
		return -ENOENT;

	*low_mhz = best_mhz;
	return 0;
}

static void
gp100_ram_build_low_refmpll_state(const struct gp100_ram_saved *cur,
				  const struct gp100_ram_vbios_cfg *low_cfg,
				  struct gp100_ram_saved *low)
{
	u32 t30 = low_cfg->t30_07 & 7;

	*low = *cur;
	low->drampll_reg = (cur->drampll_reg & ~0x00000001U) | 0x00000002U;
	low->r1373ec = (cur->r1373ec & ~0x00030000U) | 0x00010000U;
	low->r1373f0 = 0x00000001U;
	low->rd40 = cur->rd40 & ~0x00000020U;
	low->r800 = cur->r800 | 0x00000004U;
	low->r808 = cur->r808 & ~0x33f80000U;
	if (!(low_cfg->flags1 & 0x04))
		low->r808 |= 0x20200000U;
	if (!(low_cfg->flags7 & 0x80))
		low->r808 |= 0x12800000U;
	low->r200 = (cur->r200 & ~0x18000000U) | 0x00008000U;
	/*
	 * Restore REFMPLL 0x9a0824/0x9a0830 bits from upstream ramgk104.c:
	 * - 0x9a0824 bit 30 (0x40000000) matches ramgk104.c (!ramcfg_11_07_08
	 *   and 0x10f978 BIT(23)), and 0x00000062 reverses the DRAMPLL entry
	 *   hold clear in gp100_ram_switch_drampll();
	 * - 0x9a0830 bits 0x00200001 match ramgk104.c (from == 2 && mode != 2:
	 *   ram_mask(fuc, 0x10f830, 0x00c00000, 0x00240001)).
	 */
	low->r824 = (cur->r824 & ~0xb70b0000U) | 0x40000062U;
	low->r82c = (cur->r82c & ~0x00108000U) |
		    ((low_cfg->flags8 & 0x01) ? 0x00100000U : 0U);
	low->r830 = (cur->r830 & ~0x00c0f000U) | 0x00200001U;
	if (low_cfg->flags8 & 0x08)
		low->r830 |= 0x00002000U;
	if (low_cfg->flags8 & 0x04)
		low->r830 |= 0x00001000U;
	if (low_cfg->flags8 & 0x02)
		low->r830 |= 0x00004000U;
	low->r60c = (cur->r60c & ~0x00000080U) |
		    ((low_cfg->flags8 & 0x10) ? 0x00000080U : 0U);
	low->r610 = (cur->r610 & ~0x70077000U) |
		    (t30 << 28) | (t30 << 16) | (t30 << 12);
	low->r614 = (cur->r614 & ~0x70077000U) |
		    (t30 << 28) | (t30 << 16) | (t30 << 12);
	low->r100778 = (cur->r100778 & ~0x00000777U) |
		       (t30 << 8) | (t30 << 4) | t30;
	low->rec4 = (cur->rec4 & ~0x041e0f07U) | low_cfg->ec4;
	low->rec8 = (cur->rec8 & ~0x00000027U) | low_cfg->ec8;
	low->r250 = cur->r250 | 0x00000001U;
	low->r978 = (cur->r978 & ~0x00042000U) | 0x00002000U;
	low->mr0 = low_cfg->mr0;
	low->mr1 = low_cfg->mr1;
	low->mr3 = low_cfg->mr3;
	low->mr5 = low_cfg->mr5;
	low->mr7 = low_cfg->mr7;
	low->mr8 = low_cfg->mr8;
	if (cur->has_mem_vref)
		low->mem_vref_bits = !(low_cfg->flags2 & 0x08) ?
				     cur->mem_vref_high : cur->mem_vref_low;
}

static void
gp100_ram_save_state(struct nvkm_device *device, u32 fbpa_mask,
		     bool save_mem_vref, struct gp100_ram_saved *s)
{
	int i;

	for (i = 0; i < GP100_FBPA_MAX_PARTS; i++) {
		if (fbpa_mask & BIT(i))
			s->r050[i] = nvkm_rd32(device,
					       0x900050 +
					       i * GP100_FBPA_STRIDE);
	}
	s->r200 = nvkm_rd32(device, 0x9a0200);
	s->r090 = nvkm_rd32(device, 0x9a0090);
	s->r250 = nvkm_rd32(device, 0x9a0250);
	s->r2e8 = nvkm_rd32(device, 0x9a02e8);
	s->r2f8 = nvkm_rd32(device, 0x9a02f8);
	s->r390 = nvkm_rd32(device, 0x9a0390);
	s->r400 = nvkm_rd32(device, 0x9a0400);
	s->r410 = nvkm_rd32(device, 0x9a0410);
	s->r420 = nvkm_rd32(device, 0x9a0420);
	s->r430 = nvkm_rd32(device, 0x9a0430);
	s->r440 = nvkm_rd32(device, 0x9a0440);
	s->r444 = nvkm_rd32(device, 0x9a0444);
	s->r468 = nvkm_rd32(device, 0x9a0468);
	s->r508 = nvkm_rd32(device, 0x9a0508);
	s->r590 = nvkm_rd32(device, 0x9a0590);
	s->r604 = nvkm_rd32(device, 0x9a0604);
	s->r60c = nvkm_rd32(device, 0x9a060c);
	s->r610 = nvkm_rd32(device, 0x9a0610);
	s->r614 = nvkm_rd32(device, 0x9a0614);
	s->r670 = nvkm_rd32(device, 0x9a0670);
	s->r698 = nvkm_rd32(device, 0x9a0698);
	s->r69c = nvkm_rd32(device, 0x9a069c);
	s->r800 = nvkm_rd32(device, 0x9a0800);
	s->r808 = nvkm_rd32(device, 0x9a0808);
	s->r824 = nvkm_rd32(device, 0x9a0824);
	s->r82c = nvkm_rd32(device, 0x9a082c);
	s->r830 = nvkm_rd32(device, 0x9a0830);
	s->r8d0 = nvkm_rd32(device, 0x9a08d0);
	s->r978 = nvkm_rd32(device, 0x9a0978);
	s->rb00 = nvkm_rd32(device, 0x9a0b00);
	s->rb04 = nvkm_rd32(device, 0x9a0b04);
	s->rb08 = nvkm_rd32(device, 0x9a0b08);
	s->rb14 = nvkm_rd32(device, 0x9a0b14);
	s->rb18 = nvkm_rd32(device, 0x9a0b18);
	s->rd40 = nvkm_rd32(device, 0x9a0d40);
	s->rec4 = nvkm_rd32(device, 0x9a0ec4);
	s->rec8 = nvkm_rd32(device, 0x9a0ec8);
	s->r100778 = nvkm_rd32(device, 0x100778);
	s->drampll_reg = nvkm_rd32(device, GP100_DRAMPLL_REG);
	s->drampll_cfg2 = nvkm_rd32(device, GP100_DRAMPLL_CFG2);
	s->drampll_cfg4 = nvkm_rd32(device, GP100_DRAMPLL_CFG4);
	s->trim_div = nvkm_rd32(device, GP100_TRIM_MCLK_DIV);
	s->trim_alt = nvkm_rd32(device, GP100_TRIM_MCLK_ALT);
	s->r1373ec = nvkm_rd32(device, GP100_TRIM_MCLK_EC);
	s->r1373f0 = nvkm_rd32(device, GP100_TRIM_MCLK_F0);
	s->coeff = nvkm_rd32(device, GP100_REFMPLL_COEFF);
	s->ssd0 = nvkm_rd32(device, GP100_REFMPLL_SSD0);
	s->ssd1 = nvkm_rd32(device, GP100_REFMPLL_SSD1);
	if (save_mem_vref)
		gp100_ram_save_mem_vref(device, s);
}

static int
gp100_ram_step_down_nonqdr_drampll(struct nvkm_ram *ram, u32 fbpa_mask,
				   u32 cur_mhz,
				   const struct gp100_ram_vbios_cfg *cur_cfg,
				   const struct gp100_refmpll_plan *low_rplan,
				   const struct gp100_ram_vbios_cfg *low_cfg)
{
	struct nvkm_subdev *subdev = &ram->fb->subdev;
	struct nvkm_device *device = subdev->device;
	struct gp100_ram_saved cur_s = {}, low_s = {};
	u32 cur_dram_coeff;
	u32 low_coeff = ((u32)low_rplan->p << 16) |
			((u32)low_rplan->n << 8) | low_rplan->m;
	u32 final_200;
	bool pll_ok = false, train_ok = false, resumed;
	bool rb_pll_ok = false, rb_train_ok = false;
	u32 mclk_low;

	cur_s.mr0 = nvkm_rd32(device, 0x9a0300);
	cur_s.mr1 = nvkm_rd32(device, 0x9a0330);
	cur_s.mr3 = nvkm_rd32(device, 0x9a0338);
	cur_s.mr5 = nvkm_rd32(device, 0x9a0340);
	cur_s.mr7 = nvkm_rd32(device, 0x9a0348);
	cur_s.mr8 = nvkm_rd32(device, 0x9a0354);
	cur_dram_coeff = nvkm_rd32(device, GP100_DRAMPLL_COEFF);
	gp100_ram_save_state(device, fbpa_mask, true, &cur_s);
	gp100_ram_build_low_refmpll_state(&cur_s, low_cfg, &low_s);

	gp100_ram_train_partitions(device, fbpa_mask,
				   GP100_FBPA_TRAIN_CMD_STOP);
	usleep_range(500, 600);
	gp100_ram_fb_flush(device);
	nvkm_wr32(device, GP100_PPWR_OUTPUT_SET, GP100_PPWR_FB_PAUSE);
	if (!gp100_ram_poll_mask(device, GP100_PPWR_OUTPUT_STAT,
				 GP100_PPWR_FB_PAUSE, GP100_PPWR_FB_PAUSE,
				 10000)) {
		nvkm_wr32(device, GP100_PPWR_OUTPUT_CLR, GP100_PPWR_FB_PAUSE);
		gp100_ram_train_partitions(device, fbpa_mask,
					   GP100_FBPA_TRAIN_CMD_TRACK);
		nvkm_warn(subdev,
			  "ram: FB_PAUSE ACK timeout stepping down %u MHz DRAMPLL; keeping inherited clocks\n",
			  cur_mhz);
		return -EBUSY;
	}
	usleep_range(50, 75);

	gp100_ram_enter_self_refresh(device, cur_s.r200);
	train_ok = gp100_ram_switch_refmpll(device, fbpa_mask, low_cfg,
					    low_coeff, 0x00000004, 0x00000000,
					    &low_s, true, false, true, false,
					    &pll_ok);
	final_200 = low_s.r200;

	if (!pll_ok || !train_ok) {
		struct gp100_drampll_plan cur_dplan = {
			.ref_m = cur_s.coeff & 0xff,
			.ref_n = (cur_s.coeff >> 8) & 0xff,
			.ref_p = (cur_s.coeff >> 16) & 0x3f,
			.ref_sdm = (s16)(cur_s.ssd1 >> 16),
			.dram_n = (cur_dram_coeff >> 8) & 0xff,
			.dram_p = ((cur_dram_coeff >> 28) & 0x0f) + 1,
			.use_sdm = !!(cur_s.ssd0 & 0x00000002),
		};

		nvkm_warn(subdev,
			  "ram: step-down from inherited %u MHz DRAMPLL failed (pll_ok=%d train_ok=%d); restoring inherited DRAMPLL\n",
			  cur_mhz, pll_ok, train_ok);
		if (pll_ok)
			gp100_ram_enter_self_refresh(device, low_s.r200);
		nvkm_wr32(device, GP100_DRAMPLL_REG, 0x98010000);
		(void)nvkm_rd32(device, GP100_DRAMPLL_REG);
		nvkm_wr32(device, GP100_TRIM_MCLK_ALT, cur_s.trim_alt);
		rb_train_ok = gp100_ram_switch_drampll(device, fbpa_mask,
						       cur_cfg, &cur_dplan,
						       &cur_s, &rb_pll_ok);
		final_200 = cur_s.r200;
	}

	nvkm_wr32(device, GP100_PPWR_OUTPUT_CLR, GP100_PPWR_FB_PAUSE);
	resumed = gp100_ram_poll_mask(device, GP100_PPWR_OUTPUT_STAT,
				      GP100_PPWR_FB_PAUSE, 0, 10000);
	nvkm_wr32(device, 0x9a0200, final_200);
	if (!resumed) {
		nvkm_error(subdev,
			   "ram: FB_PAUSE release ACK timeout after %u MHz DRAMPLL step-down\n",
			   cur_mhz);
		return -ETIMEDOUT;
	}
	if (!pll_ok || !train_ok) {
		if (rb_pll_ok && rb_train_ok) {
			nvkm_warn(subdev,
				  "ram: restored inherited %u MHz DRAMPLL after step-down failure\n",
				  cur_mhz);
			return -EBUSY;
		}
		nvkm_error(subdev,
			   "ram: rollback to inherited %u MHz DRAMPLL failed (pll_ok=%d train_ok=%d)\n",
			   cur_mhz, rb_pll_ok, rb_train_ok);
		return -EIO;
	}

	mclk_low = gp100_ram_measure_mclk_mhz(device);
	nvkm_info(subdev,
		  "ram: stepped down inherited %u -> %u MHz REFMPLL before boot reclock\n",
		  cur_mhz, mclk_low);
	return 0;
}

struct gp100_ram_idle {
	struct mutex mclk_lock; /* serializes runtime idle MCLK park/unpark */
	struct rw_semaphore pause_lock; /* read: PMU VRAM access; write: FB_PAUSE */
	struct gp100_ram_saved saved;
	struct gp100_ram_vbios_cfg boot_cfg;
	struct gp100_ram_vbios_cfg high_cfg;
	struct gp100_refmpll_plan rplan;
	struct gp100_drampll_plan dplan;
	u32 fbpa_mask;
	u32 boot_mhz;
	u32 high_mhz;
	u32 high_200;
	unsigned long last_active_jiffies;
	atomic_t fb_active_count;
	bool use_drampll;
	bool idle_park_ready;
	bool parked;
	bool transitioning;
};

static int
gp100_ram_boot_mclk(struct nvkm_ram *ram, bool allow_qdr)
{
	struct nvkm_subdev *subdev = &ram->fb->subdev;
	struct nvkm_device *device = subdev->device;
	struct nvbios_pll refmpll, drampll;
	struct gp100_refmpll_plan rplan = {};
	struct gp100_drampll_plan dplan = {};
	struct gp100_ram_vbios_cfg cfg, boot_cfg;
	struct gp100_ram_idle *gr = ram->gp100_idle;
	struct gp100_ram_idle *new_idle __free(kfree) = NULL;
	struct gp100_ram_saved s = {};
	u32 fbpa_mask;
	u32 mclk_before, mclk_after, target_mhz, target_out_mhz;
	u32 final_200;
	bool has_drampll, patram_loaded = false;
	bool pll_ok = false, train_ok = false;
	bool rb_pll_ok = false, rb_train_ok = false;
	bool resumed;
	int ret;

	if (device->chipset < 0x132 || device->chipset > 0x138)
		return 0;
	if (ram->type != NVKM_RAM_TYPE_GDDR5 &&
	    ram->type != NVKM_RAM_TYPE_GDDR5X)
		return 0;

	ret = nvbios_pll_parse(device->bios, GP100_REFMPLL_REG, &refmpll);
	if (ret) {
		nvkm_warn(subdev, "ram: REFMPLL VBIOS limits unavailable: %d\n",
			  ret);
		return 0;
	}

	has_drampll = !nvbios_pll_parse(device->bios, GP100_DRAMPLL_REG,
					&drampll);

	s.mr0 = nvkm_rd32(device, 0x9a0300);
	s.mr1 = nvkm_rd32(device, 0x9a0330);
	s.mr3 = nvkm_rd32(device, 0x9a0338);
	s.mr5 = nvkm_rd32(device, 0x9a0340);
	s.mr7 = nvkm_rd32(device, 0x9a0348);
	s.mr8 = nvkm_rd32(device, 0x9a0354);

	mclk_before = gp100_ram_measure_mclk_mhz(device);
	if (!mclk_before) {
		nvkm_warn(subdev,
			  "ram: unable to measure boot MCLK; keeping stock clocks\n");
		return 0;
	}

	ret = gp100_ram_vbios_timing(subdev, mclk_before,
				     s.mr0, s.mr1, s.mr3, s.mr5, s.mr7, s.mr8,
				     &boot_cfg);
	if (ret) {
		nvkm_warn(subdev,
			  "ram: boot MCLK %u MHz VBIOS timing lookup failed (%d); keeping stock clocks\n",
			  mclk_before, ret);
		return 0;
	}
	if (boot_cfg.use_drampll) {
		struct gp100_refmpll_plan low_rplan = {};
		struct gp100_ram_vbios_cfg low_cfg = {};
		u32 low_mhz;

		if (boot_cfg.is_qdr)
			return 0;

		ret = gp100_ram_select_vbios_target(subdev, &refmpll,
						    has_drampll ? &drampll : NULL,
						    has_drampll,
						    boot_cfg.flags2 & 0x04,
						    &s, &target_mhz, &rplan,
						    &dplan, &cfg);
		if (ret)
			return 0;
		target_out_mhz = cfg.use_drampll ? dplan.out_khz / 1000 :
						   rplan.out_khz / 1000;
		if (mclk_before + 25 >= target_out_mhz)
			return 0;
		if (cfg.is_qdr && !allow_qdr)
			return 0;

		fbpa_mask = gp100_ram_active_fbpa_mask(device);
		if (!fbpa_mask)
			return 0;

		ret = gp100_ram_select_vbios_low_refmpll(subdev, &refmpll,
							 boot_cfg.flags2 & 0x04,
							 &s, &low_mhz,
							 &low_rplan, &low_cfg);
		if (ret)
			return 0;

		if (cfg.use_drampll) {
			ret = gp100_ram_train_load(ram);
			if (ret) {
				nvkm_warn(subdev,
					  "ram: VBIOS M0205/M0209 PATRAM load failed (%d); keeping inherited %u MHz DRAMPLL\n",
					  ret, mclk_before);
				return 0;
			}
			patram_loaded = true;
		}

		ret = gp100_ram_step_down_nonqdr_drampll(ram, fbpa_mask,
							 mclk_before, &boot_cfg,
							 &low_rplan, &low_cfg);
		if (ret == -EBUSY)
			return 0;
		if (ret)
			return ret;

		s.mr0 = nvkm_rd32(device, 0x9a0300);
		s.mr1 = nvkm_rd32(device, 0x9a0330);
		s.mr3 = nvkm_rd32(device, 0x9a0338);
		s.mr5 = nvkm_rd32(device, 0x9a0340);
		s.mr7 = nvkm_rd32(device, 0x9a0348);
		s.mr8 = nvkm_rd32(device, 0x9a0354);
		mclk_before = gp100_ram_measure_mclk_mhz(device);
		if (!mclk_before)
			return -EIO;
		ret = gp100_ram_vbios_timing(subdev, mclk_before,
					     s.mr0, s.mr1, s.mr3, s.mr5,
					     s.mr7, s.mr8, &boot_cfg);
		if (ret || boot_cfg.use_drampll)
			return 0;
	}

	ret = gp100_ram_select_vbios_target(subdev, &refmpll,
					    has_drampll ? &drampll : NULL,
					    has_drampll, boot_cfg.flags2 & 0x04,
					    &s, &target_mhz, &rplan, &dplan,
					    &cfg);
	if (ret)
		return 0;

	target_out_mhz = cfg.use_drampll ? dplan.out_khz / 1000 :
					   rplan.out_khz / 1000;
	if (mclk_before + 25 >= target_out_mhz)
		return 0;
	if (cfg.is_qdr && !allow_qdr)
		return 0;

	fbpa_mask = gp100_ram_active_fbpa_mask(device);
	if (!fbpa_mask)
		return 0;
	if (!gr) {
		/* Reserve the state needed to park MCLK before raising it. */
		new_idle = kzalloc_obj(*new_idle);
		if (!new_idle)
			return 0;
	}

	if (cfg.use_drampll && !patram_loaded) {
		ret = gp100_ram_train_load(ram);
		if (ret) {
			nvkm_warn(subdev,
				  "ram: VBIOS M0205/M0209 PATRAM load failed (%d); falling back to REFMPLL\n",
				  ret);
			ret = gp100_ram_select_vbios_target(subdev, &refmpll,
							    NULL, false,
							    boot_cfg.flags2 & 0x04,
							    &s, &target_mhz,
							    &rplan, &dplan,
							    &cfg);
			if (ret)
				return 0;
			target_out_mhz = rplan.out_khz / 1000;
			if (mclk_before + 25 >= target_out_mhz)
				return 0;
		}
	}

	gp100_ram_save_state(device, fbpa_mask, cfg.use_drampll, &s);

	if (cfg.use_drampll) {
		nvkm_wr32(device, GP100_DRAMPLL_REG, 0x98010000);
		(void)nvkm_rd32(device, GP100_DRAMPLL_REG);
		(void)nvkm_rd32(device, GP100_DRAMPLL_REG);
		usleep_range(20, 30);
		nvkm_wr32(device, GP100_TRIM_MCLK_ALT, 0x20000103);
		(void)nvkm_rd32(device, GP100_TRIM_MCLK_ALT);
	}

	gp100_ram_fb_flush(device);
	nvkm_wr32(device, GP100_PPWR_OUTPUT_SET, GP100_PPWR_FB_PAUSE);
	if (!gp100_ram_poll_mask(device, GP100_PPWR_OUTPUT_STAT,
				 GP100_PPWR_FB_PAUSE, GP100_PPWR_FB_PAUSE,
				 10000)) {
		nvkm_wr32(device, GP100_PPWR_OUTPUT_CLR, GP100_PPWR_FB_PAUSE);
		if (cfg.use_drampll) {
			nvkm_wr32(device, GP100_TRIM_MCLK_ALT, s.trim_alt);
			nvkm_wr32(device, GP100_DRAMPLL_REG, s.drampll_reg);
		}
		nvkm_warn(subdev, "ram: FB_PAUSE ACK timeout; aborting\n");
		return 0;
	}
	udelay(50);

	gp100_ram_enter_self_refresh(device, s.r200);

	if (cfg.use_drampll) {
		train_ok = gp100_ram_switch_drampll(device, fbpa_mask, &cfg,
						    &dplan, &s, &pll_ok);
		final_200 = cfg.is_qdr ?
			    ((s.r200 & ~0x00088800U) | 0x00000003U) :
			    ((s.r200 & ~0x00008800U) | 0x18800000U |
			     (s.r200 & 0x00000800U));
	} else {
		u32 target_coeff = ((u32)rplan.p << 16) | ((u32)rplan.n << 8) |
				   rplan.m;

		train_ok = gp100_ram_switch_refmpll(device, fbpa_mask, &cfg,
						    target_coeff, 0x00000004,
						    0x00000000, &s, false,
						    false, false, false,
						    &pll_ok);
		final_200 = s.r200;
	}

	if (!pll_ok || !train_ok) {
		u32 rb_200 = cfg.use_drampll ?
			     (cfg.is_qdr ?
			      ((s.r200 & ~0x00088800U) | 0x00000003U) :
			      ((s.r200 & ~0x00008800U) | 0x18800000U)) :
			     s.r200;

		nvkm_warn(subdev,
			  "ram: boot MCLK %u MHz failed (pll_ok=%d train_ok=%d); rolling back to %u MHz\n",
			  target_mhz, pll_ok, train_ok, mclk_before);
		if (pll_ok)
			gp100_ram_enter_self_refresh(device, rb_200);
		rb_train_ok = gp100_ram_switch_refmpll(device, fbpa_mask,
						       &boot_cfg, s.coeff,
						       s.ssd0, s.ssd1, &s,
						       cfg.use_drampll,
						       cfg.is_qdr,
						       cfg.use_drampll && pll_ok,
						       true, &rb_pll_ok);
		if (!rb_pll_ok || !rb_train_ok) {
			nvkm_error(subdev,
				   "ram: rollback to %u MHz failed (pll_ok=%d train_ok=%d); releasing FB pause and aborting probe\n",
				   mclk_before, rb_pll_ok, rb_train_ok);
		}
		final_200 = s.r200;
	}

	nvkm_wr32(device, GP100_PPWR_OUTPUT_CLR, GP100_PPWR_FB_PAUSE);
	resumed = gp100_ram_poll_mask(device, GP100_PPWR_OUTPUT_STAT,
				      GP100_PPWR_FB_PAUSE, 0, 10000);
	nvkm_wr32(device, 0x9a0200, final_200);
	if (!resumed) {
		nvkm_error(subdev, "ram: FB_PAUSE release ACK timeout\n");
		return -ETIMEDOUT;
	}
	if ((!pll_ok || !train_ok) && (!rb_pll_ok || !rb_train_ok))
		return -EIO;

	mclk_after = gp100_ram_measure_mclk_mhz(device);
	if (pll_ok && train_ok) {
		if (!gr) {
			gr = no_free_ptr(new_idle);
			mutex_init(&gr->mclk_lock);
			init_rwsem(&gr->pause_lock);
			ram->gp100_idle = gr;
		}

		mutex_lock(&gr->mclk_lock);
		gr->saved = s;
		gr->boot_cfg = boot_cfg;
		gr->high_cfg = cfg;
		gr->rplan = rplan;
		gr->dplan = dplan;
		gr->fbpa_mask = fbpa_mask;
		gr->boot_mhz = mclk_before;
		gr->high_mhz = mclk_after;
		gr->high_200 = final_200;
		gr->use_drampll = cfg.use_drampll;
		gr->last_active_jiffies = jiffies;
		gr->parked = false;
		gr->transitioning = false;
		gr->idle_park_ready = true;
		mutex_unlock(&gr->mclk_lock);
	}
	if (cfg.use_drampll)
		nvkm_info(subdev,
			  "ram: boot MCLK %u -> %u MHz (target=%u MHz, %sDRAMPLL ref=%u/%u/%u sdm=%d N=%u P=%u, bank=%u, cmd=%u, timing=%u, pll_ok=%d, train_ok=%d)\n",
			  mclk_before, mclk_after, target_mhz,
			  cfg.is_qdr ? "QDR " : "",
			  dplan.ref_m, dplan.ref_n, dplan.ref_p,
			  dplan.use_sdm ? dplan.ref_sdm : 0,
			  dplan.dram_n, dplan.dram_p, cfg.bank, cfg.cmd_bank,
			  cfg.tidx, pll_ok, train_ok);
	else
		nvkm_info(subdev,
			  "ram: boot MCLK %u -> %u MHz (target=%u MHz, REFMPLL M=%u N=%u P=%u, bank=%u, timing=%u, pll_ok=%d, train_ok=%d)\n",
			  mclk_before, mclk_after, target_mhz,
			  rplan.m, rplan.n, rplan.p, cfg.bank, cfg.tidx,
			  pll_ok, train_ok);
	return 0;
}

int
gp100_ram_boot_mclk_qdr(struct nvkm_ram *ram)
{
	if (!ram)
		return 0;
	return gp100_ram_boot_mclk(ram, true);
}

bool
gp100_ram_display_active(struct nvkm_device *device)
{
	u32 cap, heads, sors;
	int i;

	if (!device)
		return true;
	if (nvkm_rd32(device, 0x000000) == 0xffffffffU)
		return true;
	if (!device->disp)
		return false;

	cap = nvkm_rd32(device, GP100_PDISP_CAP);
	if (cap == 0xffffffffU || (cap & 0xffff0000U) == 0xbadf0000U)
		return true;

	heads = cap & 0x0000000fU;
	for (i = 0; i < 4; i++) {
		if (!(heads & BIT(i)))
			continue;
		if (nvkm_rd32(device, GP100_PDISP_HEAD_ARM_CLK(i)) ||
		    nvkm_rd32(device, GP100_PDISP_HEAD_ASY_CLK(i)))
			return true;
	}

	sors = (cap >> 8) & 0x000000ffU;
	for (i = 0; i < 8; i++) {
		if (!(sors & BIT(i)))
			continue;
		if ((nvkm_rd32(device, GP100_PDISP_SOR_ARM(i)) & 0xfU) ||
		    (nvkm_rd32(device, GP100_PDISP_SOR_ASY(i)) & 0xfU))
			return true;
	}

	return false;
}

static bool
gp100_ram_engines_idle(struct nvkm_device *device)
{
	u32 pmc, gr_stat;

	/* Reading PGRAPH_STATUS flushes PFIFO_ENGINE_STATUS (0x002640). */
	if (nvkm_rd32(device, GP100_PGRAPH_STATUS) == 0xffffffffU)
		return false;

	pmc = nvkm_rd32(device, 0x000200);
	if (pmc == 0xffffffffU)
		return false;
	if (pmc & 0x00001000U) {
		gr_stat = nvkm_rd32(device, GP100_PGRAPH_BUSY);
		if (gr_stat == 0xffffffffU || (gr_stat & 0x1U))
			return false;
	}

	return nvkm_fifo_idle(device->fifo);
}

static bool
gp100_ram_wait_engines_idle(struct nvkm_device *device, unsigned int timeout_us)
{
	unsigned int i;

	for (i = 0; i < timeout_us; i += 50) {
		if (gp100_ram_engines_idle(device))
			return true;
		usleep_range(50, 75);
	}
	return gp100_ram_engines_idle(device);
}

bool
gp100_ram_idle_park_supported(struct nvkm_ram *ram)
{
	struct gp100_ram_idle *gr;
	bool ready;

	if (!ram || !ram->gp100_idle)
		return false;

	gr = ram->gp100_idle;
	mutex_lock(&gr->mclk_lock);
	ready = gr->idle_park_ready;
	mutex_unlock(&gr->mclk_lock);
	return ready;
}

bool
gp100_ram_is_idle_parked(struct nvkm_ram *ram)
{
	struct gp100_ram_idle *gr;
	bool parked;

	if (!ram || !ram->gp100_idle)
		return false;

	gr = ram->gp100_idle;
	mutex_lock(&gr->mclk_lock);
	parked = gr->idle_park_ready && gr->parked;
	mutex_unlock(&gr->mclk_lock);
	return parked;
}

static int
gp100_ram_set_idle_park_locked(struct nvkm_ram *ram, bool park, bool force)
{
	struct gp100_ram_idle *gr = ram->gp100_idle;
	struct nvkm_subdev *subdev = &ram->fb->subdev;
	struct nvkm_device *device = subdev->device;
	bool pll_ok = false, train_ok = false, resumed;
	u32 final_200;
	int ret = 0;

	if (!gr->idle_park_ready || gr->parked == park)
		return 0;

	if (nvkm_rd32(device, 0x000000) == 0xffffffffU) {
		WRITE_ONCE(gr->idle_park_ready, false);
		return -ENODEV;
	}

	if (park) {
		u32 pfifo_sav;
		unsigned long quiet_until;

		WRITE_ONCE(gr->transitioning, true);
		/*
		 * Pairs with smp_mb() in gp100_ram_idle_touch(): either any
		 * concurrent submitter sees transitioning == true and blocks
		 * on mclk_lock, or we observe its updated last_active_jiffies.
		 */
		smp_mb();

		quiet_until = READ_ONCE(gr->last_active_jiffies) +
			      msecs_to_jiffies(GP100_MCLK_IDLE_QUIET_MS);

		/*
		 * Never pause FB while a recent submission is pending, any
		 * BAR1-mappable VRAM BO is CPU-mapped or an active FIFO/MMU
		 * operation holds an fb_active pin (BAR1 reads bypass
		 * PFIFO_FB_IFACE and return 0xffffffff during FB_PAUSE), any
		 * display CRTC/SOR is scanning out, or any engine is active.
		 * Thermal-safety boot-clock parking (force=true) runs during
		 * device init before userspace opens and skips the quiet wait.
		 */
		if ((!force && time_is_after_jiffies(quiet_until)) ||
		    atomic_read(&gr->fb_active_count) > 0 ||
		    gp100_ram_display_active(device) ||
		    !gp100_ram_engines_idle(device)) {
			WRITE_ONCE(gr->transitioning, false);
			return -EBUSY;
		}

		down_write(&gr->pause_lock);
		if (gr->use_drampll) {
			gp100_ram_train_partitions(device, gr->fbpa_mask,
						   GP100_FBPA_TRAIN_CMD_STOP);
			usleep_range(500, 600);
		}
		gp100_ram_fb_flush(device);
		pfifo_sav = nvkm_rd32(device, GP100_PFIFO_FB_IFACE);
		nvkm_wr32(device, GP100_PFIFO_FB_IFACE, pfifo_sav & ~1U);
		nvkm_wr32(device, GP100_PPWR_OUTPUT_SET, GP100_PPWR_FB_PAUSE);
		if (!gp100_ram_poll_mask(device, GP100_PPWR_OUTPUT_STAT,
					 GP100_PPWR_FB_PAUSE,
					 GP100_PPWR_FB_PAUSE, 10000)) {
			nvkm_wr32(device, GP100_PPWR_OUTPUT_CLR,
				  GP100_PPWR_FB_PAUSE);
			nvkm_wr32(device, GP100_PFIFO_FB_IFACE, pfifo_sav);
			if (gr->use_drampll)
				gp100_ram_train_partitions(device,
							   gr->fbpa_mask,
							   GP100_FBPA_TRAIN_CMD_TRACK);
			up_write(&gr->pause_lock);
			WRITE_ONCE(gr->transitioning, false);
			return -EBUSY;
		}
		usleep_range(50, 75);

		gp100_ram_enter_self_refresh(device, gr->high_200);
		train_ok = gp100_ram_switch_refmpll(device, gr->fbpa_mask,
						    &gr->boot_cfg,
						    gr->saved.coeff,
						    gr->saved.ssd0,
						    gr->saved.ssd1,
						    &gr->saved,
						    gr->use_drampll,
						    gr->high_cfg.is_qdr,
						    gr->use_drampll,
						    true, &pll_ok);
		final_200 = gr->saved.r200;

		nvkm_wr32(device, GP100_PPWR_OUTPUT_CLR, GP100_PPWR_FB_PAUSE);
		resumed = gp100_ram_poll_mask(device, GP100_PPWR_OUTPUT_STAT,
					      GP100_PPWR_FB_PAUSE, 0, 10000);
		nvkm_wr32(device, 0x9a0200, final_200);
		nvkm_wr32(device, GP100_PFIFO_FB_IFACE, pfifo_sav);
		up_write(&gr->pause_lock);

		if (!pll_ok || !train_ok || !resumed) {
			nvkm_warn(subdev,
				  "ram: idle MCLK park failed (pll_ok=%d train_ok=%d resumed=%d); disabling idle park\n",
				  pll_ok, train_ok, resumed);
			gr->idle_park_ready = false;
			ret = -EIO;
		} else {
			WRITE_ONCE(gr->parked, true);
			nvkm_debug(subdev, "ram: idle MCLK parked %u -> %u MHz\n",
				   gr->high_mhz,
				   gp100_ram_measure_mclk_mhz(device));
		}
		WRITE_ONCE(gr->transitioning, false);
	} else {
		u32 pfifo_sav;

		WRITE_ONCE(gr->transitioning, true);
		if (!gp100_ram_wait_engines_idle(device, 2000)) {
			WRITE_ONCE(gr->transitioning, false);
			return -EBUSY;
		}

		if (gr->use_drampll) {
			nvkm_wr32(device, GP100_DRAMPLL_REG, 0x98010000);
			(void)nvkm_rd32(device, GP100_DRAMPLL_REG);
			(void)nvkm_rd32(device, GP100_DRAMPLL_REG);
			usleep_range(20, 30);
			nvkm_wr32(device, GP100_TRIM_MCLK_ALT, 0x20000103);
			(void)nvkm_rd32(device, GP100_TRIM_MCLK_ALT);
		}

		down_write(&gr->pause_lock);
		gp100_ram_fb_flush(device);
		pfifo_sav = nvkm_rd32(device, GP100_PFIFO_FB_IFACE);
		nvkm_wr32(device, GP100_PFIFO_FB_IFACE, pfifo_sav & ~1U);
		nvkm_wr32(device, GP100_PPWR_OUTPUT_SET, GP100_PPWR_FB_PAUSE);
		if (!gp100_ram_poll_mask(device, GP100_PPWR_OUTPUT_STAT,
					 GP100_PPWR_FB_PAUSE,
					 GP100_PPWR_FB_PAUSE, 10000)) {
			nvkm_wr32(device, GP100_PPWR_OUTPUT_CLR,
				  GP100_PPWR_FB_PAUSE);
			nvkm_wr32(device, GP100_PFIFO_FB_IFACE, pfifo_sav);
			if (gr->use_drampll) {
				nvkm_wr32(device, GP100_TRIM_MCLK_ALT,
					  gr->saved.trim_alt);
				nvkm_wr32(device, GP100_DRAMPLL_REG,
					  gr->saved.drampll_reg);
			}
			up_write(&gr->pause_lock);
			WRITE_ONCE(gr->transitioning, false);
			return -EBUSY;
		}
		usleep_range(50, 75);

		gp100_ram_enter_self_refresh(device, gr->saved.r200);
		if (gr->use_drampll) {
			train_ok = gp100_ram_switch_drampll(device,
							    gr->fbpa_mask,
							    &gr->high_cfg,
							    &gr->dplan,
							    &gr->saved,
							    &pll_ok);
			final_200 = gr->high_200;
		} else {
			u32 target_coeff = ((u32)gr->rplan.p << 16) |
					   ((u32)gr->rplan.n << 8) |
					   gr->rplan.m;

			train_ok = gp100_ram_switch_refmpll(device,
							    gr->fbpa_mask,
							    &gr->high_cfg,
							    target_coeff,
							    0x00000004,
							    0x00000000,
							    &gr->saved,
							    false, false, false,
							    false, &pll_ok);
			final_200 = gr->saved.r200;
		}

		if (!pll_ok || !train_ok) {
			bool rb_pll_ok = false, rb_train_ok;

			nvkm_warn(subdev,
				  "ram: idle MCLK unpark failed (pll_ok=%d train_ok=%d); rolling back to %u MHz\n",
				  pll_ok, train_ok, gr->boot_mhz);
			if (pll_ok)
				gp100_ram_enter_self_refresh(device,
							     gr->high_200);
			rb_train_ok = gp100_ram_switch_refmpll(device,
							       gr->fbpa_mask,
							       &gr->boot_cfg,
							       gr->saved.coeff,
							       gr->saved.ssd0,
							       gr->saved.ssd1,
							       &gr->saved,
							       gr->use_drampll,
							       gr->high_cfg.is_qdr,
							       gr->use_drampll && pll_ok,
							       true, &rb_pll_ok);
			gr->idle_park_ready = false;
			final_200 = gr->saved.r200;
			ret = (rb_pll_ok && rb_train_ok) ? -EIO : -ENODEV;
		}

		nvkm_wr32(device, GP100_PPWR_OUTPUT_CLR, GP100_PPWR_FB_PAUSE);
		resumed = gp100_ram_poll_mask(device, GP100_PPWR_OUTPUT_STAT,
					      GP100_PPWR_FB_PAUSE, 0, 10000);
		nvkm_wr32(device, 0x9a0200, final_200);
		nvkm_wr32(device, GP100_PFIFO_FB_IFACE, pfifo_sav);
		up_write(&gr->pause_lock);

		if (!resumed) {
			nvkm_error(subdev, "ram: FB_PAUSE release ACK timeout on unpark\n");
			gr->idle_park_ready = false;
			ret = -ETIMEDOUT;
		} else if (!ret) {
			WRITE_ONCE(gr->parked, false);
			nvkm_debug(subdev, "ram: idle MCLK unparked %u -> %u MHz\n",
				   gr->boot_mhz,
				   gp100_ram_measure_mclk_mhz(device));
		}
		WRITE_ONCE(gr->transitioning, false);
	}

	return ret;
}

int
gp100_ram_set_idle_park(struct nvkm_ram *ram, bool park)
{
	struct gp100_ram_idle *gr;
	int ret;

	if (!ram || !ram->gp100_idle)
		return 0;

	gr = ram->gp100_idle;
	mutex_lock(&gr->mclk_lock);
	ret = gp100_ram_set_idle_park_locked(ram, park, false);
	mutex_unlock(&gr->mclk_lock);
	return ret;
}

int
gp100_ram_force_boot_mclk(struct nvkm_ram *ram)
{
	struct gp100_ram_idle *gr;
	struct nvkm_subdev *subdev;
	int ret = 0;

	if (!ram)
		return 0;

	subdev = &ram->fb->subdev;
	if (!ram->gp100_idle) {
		u32 mclk = gp100_ram_measure_mclk_mhz(subdev->device);

		if (mclk > 1000)
			nvkm_warn(subdev,
				  "ram: thermal-safety boot MCLK park unavailable (inherited %u MHz without saved boot state)\n",
				  mclk);
		return 0;
	}

	gr = ram->gp100_idle;
	mutex_lock(&gr->mclk_lock);
	if (gr->idle_park_ready && !gr->parked) {
		ret = gp100_ram_set_idle_park_locked(ram, true, true);
		if (!ret)
			nvkm_info(subdev,
				  "ram: restored boot MCLK %u -> %u MHz\n",
				  gr->high_mhz, gr->boot_mhz);
	}
	if (ret != -EBUSY)
		WRITE_ONCE(gr->idle_park_ready, false);
	mutex_unlock(&gr->mclk_lock);
	return ret;
}

void
gp100_ram_idle_mark_busy(struct nvkm_ram *ram)
{
	struct gp100_ram_idle *gr;

	if (!ram || !ram->gp100_idle)
		return;

	gr = ram->gp100_idle;
	WRITE_ONCE(gr->last_active_jiffies, jiffies);
	/*
	 * Pairs with smp_mb() in gp100_ram_set_idle_park_locked(): publish
	 * kernel/userspace DMA activity so idle park sees the updated timestamp.
	 */
	smp_mb();
}

void
gp100_ram_idle_touch(struct nvkm_ram *ram)
{
	struct gp100_ram_idle *gr;

	if (!ram || !ram->gp100_idle)
		return;

	gr = ram->gp100_idle;
	WRITE_ONCE(gr->last_active_jiffies, jiffies);
	/*
	 * Pairs with smp_mb() in gp100_ram_set_idle_park_locked(): ensure
	 * last_active_jiffies is visible before testing parked/transitioning.
	 */
	smp_mb();
	if (likely(!READ_ONCE(gr->idle_park_ready) ||
		   (!READ_ONCE(gr->parked) && !READ_ONCE(gr->transitioning))))
		return;

	mutex_lock(&gr->mclk_lock);
	WRITE_ONCE(gr->last_active_jiffies, jiffies);
	if (gr->idle_park_ready && gr->parked)
		gp100_ram_set_idle_park_locked(ram, false, false);
	mutex_unlock(&gr->mclk_lock);
}

/*
 * ram->gp100_idle is allocated once during gp100_ram_init() before any
 * userspace mapping or FIFO submission can exist and freed only in
 * gp100_ram_dtor(), so get/put pairs always observe the same pointer.
 */
void
gp100_ram_fb_active_get(struct nvkm_ram *ram)
{
	struct gp100_ram_idle *gr;

	if (!ram || !ram->gp100_idle)
		return;

	gr = ram->gp100_idle;
	atomic_inc(&gr->fb_active_count);
	/*
	 * Pairs with smp_mb() in gp100_ram_set_idle_park_locked(): either any
	 * concurrent parker sees fb_active_count > 0 and aborts before
	 * FB_PAUSE, or we observe parked/transitioning and synchronize via
	 * gp100_ram_idle_touch() before proceeding.
	 */
	smp_mb__after_atomic();
	gp100_ram_idle_touch(ram);
}

void
gp100_ram_fb_active_put(struct nvkm_ram *ram)
{
	struct gp100_ram_idle *gr;

	if (!ram || !ram->gp100_idle)
		return;

	gr = ram->gp100_idle;
	WRITE_ONCE(gr->last_active_jiffies, jiffies);
	/*
	 * Publish last_active_jiffies before decrementing so idle park waits
	 * the full quiet window after the last active pin drops.
	 */
	smp_mb__before_atomic();
	WARN_ON_ONCE(atomic_dec_return(&gr->fb_active_count) < 0);
}

void
gp100_ram_fb_pause_lock(struct nvkm_ram *ram)
{
	if (ram && ram->gp100_idle)
		down_read(&ram->gp100_idle->pause_lock);
}

void
gp100_ram_fb_pause_unlock(struct nvkm_ram *ram)
{
	if (ram && ram->gp100_idle)
		up_read(&ram->gp100_idle->pause_lock);
}

int
gp100_ram_init(struct nvkm_ram *ram)
{
	struct nvkm_subdev *subdev = &ram->fb->subdev;
	struct nvkm_device *device = subdev->device;
	struct nvkm_bios *bios = device->bios;
	u8  ver, hdr, cnt, len, snr, ssz;
	u32 rbase, data;
	int i;

	/* run a bunch of tables from rammap table.  there's actually
	 * individual pointers for each rammap entry too, but, nvidia
	 * seem to just run the last two entries' scripts early on in
	 * their init, and never again.. we'll just run 'em all once
	 * for now.
	 *
	 * i strongly suspect that each script is for a separate mode
	 * (likely selected by 0x9a065c's lower bits?), and the
	 * binary driver skips the one that's already been setup by
	 * the init tables.
	 */
	rbase = nvbios_rammapTe(bios, &ver, &hdr, &cnt, &len, &snr, &ssz);
	if (!rbase || hdr < 0x15)
		return -EINVAL;

	cnt  = nvbios_rd08(bios, rbase + 0x14); /* guess at count */
	data = nvbios_rd32(bios, rbase + 0x10); /* guess u32... */
	if (cnt) {
		u32 save = nvkm_rd32(device, 0x9a065c) & 0x000000f0;

		for (i = 0; i < cnt; i++, data += 4) {
			if (i != save >> 4) {
				nvkm_mask(device, 0x9a065c, 0x000000f0, i << 4);
				nvbios_init(subdev, nvbios_rd32(bios, data));
			}
		}
		nvkm_mask(device, 0x9a065c, 0x000000f0, save);
	}

	if (device->chipset >= 0x132 && device->chipset <= 0x138 &&
	    ver == 0x11 && hdr >= 0x1a) {
		u8 cmd_cnt = nvbios_rd08(bios, rbase + 0x19);
		u32 cmd_data = nvbios_rd32(bios, rbase + 0x15);

		if (cmd_cnt && cmd_cnt <= 16 && cmd_data) {
			u32 save = nvkm_rd32(device, 0x9a08e0) & 0x000000f0;

			for (i = 0; i < cmd_cnt; i++, cmd_data += 4) {
				if (i != save >> 4) {
					nvkm_mask(device, 0x9a08e0,
						  0x000000f0, i << 4);
					nvbios_init(subdev,
						    nvbios_rd32(bios, cmd_data));
				}
			}
			nvkm_mask(device, 0x9a08e0, 0x000000f0, save);
		}
	}

	nvkm_mask(device, 0x9a0584, 0x11000000, 0x00000000);
	nvkm_wr32(device, 0x10ecc0, 0xffffffff);
	nvkm_mask(device, 0x9a0160, 0x00000010, 0x00000010);

	/*
	 * Defer QDR boot training until gp100_clk_init() (after THERM probes
	 * fan control) so boards with degraded fan control never train up to
	 * QDR at boot. Non-QDR targets still run here unchanged.
	 */
	return gp100_ram_boot_mclk(ram, !device->clk);
}

static u32
gp100_ram_probe_fbpa(struct nvkm_device *device, int fbpa)
{
	return nvkm_rd32(device, 0x90020c + (fbpa * 0x4000));
}

void *
gp100_ram_dtor(struct nvkm_ram *ram)
{
	if (ram->gp100_idle) {
		mutex_destroy(&ram->gp100_idle->mclk_lock);
		kfree(ram->gp100_idle);
		ram->gp100_idle = NULL;
	}
	return ram;
}

static const struct nvkm_ram_func
gp100_ram = {
	.upper = 0x1000000000ULL,
	.probe_fbp = gm107_ram_probe_fbp,
	.probe_fbp_amount = gm200_ram_probe_fbp_amount,
	.probe_fbpa_amount = gp100_ram_probe_fbpa,
	.dtor = gp100_ram_dtor,
	.init = gp100_ram_init,
	.fb_active_get = gp100_ram_fb_active_get,
	.fb_active_put = gp100_ram_fb_active_put,
	.fb_pause_lock = gp100_ram_fb_pause_lock,
	.fb_pause_unlock = gp100_ram_fb_pause_unlock,
};

int
gp100_ram_new(struct nvkm_fb *fb, struct nvkm_ram **pram)
{
	struct nvkm_ram *ram;

	ram = kzalloc_obj(*ram);
	if (!ram)
		return -ENOMEM;

	*pram = ram;
	return gf100_ram_ctor(&gp100_ram, fb, ram);
}
