// SPDX-License-Identifier: MIT
/*
 * Copyright (c) 2026 Aurora Silicon
 *
 * Pascal (GP10x) clock readout, P-state reporting, and VBIOS-bounded core
 * reclocking across SPPLL0 ALT (idle/low) and GPCPLL (base through boost)
 * with coordinated VBIOS VFE voltage scaling.
 */
#define gp100_clk(p) container_of((p), struct gp100_clk, base)
#include "gp100.h"

#include <linux/delay.h>
#include <linux/jiffies.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/mutex.h>
#include <linux/power_supply.h>
#include <linux/ratelimit.h>
#include <linux/workqueue.h>

#include <subdev/bios.h>
#include <subdev/bios/bit.h>
#include <subdev/bios/perf.h>
#include <subdev/bios/pll.h>
#include <subdev/bios/vfe.h>
#include <subdev/bios/vpstate.h>
#include <subdev/iccsense.h>
#include <subdev/therm.h>
#include <subdev/volt.h>

#define GP100_SPPLL0_CFG		0x00e800
#define GP100_SPPLL0_COEFF		0x00e804
#define GP100_SPPLL0_ENABLE		BIT(0)

#define GP100_PLL_CFG_ENABLE		BIT(0)
#define GP100_PLL_CFG_IDDQ		BIT(1)
#define GP100_PLL_CFG_SYNC_MODE		BIT(2)
#define GP100_PLL_CFG_EN_LCKDET		BIT(4)
#define GP100_PLL_CFG_LOCK		BIT(17)
#define GP100_PLL_COEFF_MNP_MASK	0x001fffff
#define GP100_PLL_LOCK_TIMEOUT_US	2000

#define GP100_GPCPLL_CFG		0x132800
#define GP100_GPCPLL_COEFF		0x132804
#define GP100_GPC_NAFLL_MUX		0x132810
#define GP100_GPC_NAFLL_MUX_NAFLL	BIT(0)
#define GP100_TRIM_GPC_NAFLL_SEL	0x132844
#define GP100_TRIM_GPC_NAFLL_SEL_EN	BIT(0)
#define GP100_TRIM_GPC_BCAST_PLM	0x132940
#define GP100_TRIM_SYS_PLM		0x137f30
#define GP100_TRIM_PLM_W_L0		BIT(4)

#define GP100_XBARPLL_CFG		0x137040
#define GP100_XBARPLL_COEFF		0x137044
#define GP100_XBAR_NAFLL_MUX		0x137050

#define GP100_SYSPLL_CFG		0x1370e0
#define GP100_SYSPLL_COEFF		0x1370e4
#define GP100_SYS_NAFLL_MUX		0x1370f0
#define GP100_SLAVE_NAFLL_MUX_NAFLL	BIT(0)

#define GP100_TRIM_SYS_SEL_VCO		0x137100
#define GP100_TRIM_SYS_SEL_VCO_XBAR	BIT(2)

#define GP100_TRIM_GPC_ALT_SRC		0x137160
#define GP100_TRIM_XBAR_ALT_SRC		0x137168
#define GP100_TRIM_SYS_ALT_SRC		0x13717c
#define GP100_TRIM_GPC_ALT_SRC_MASK	0x00000103
#define GP100_TRIM_GPC_ALT_SRC_SPPLL0	0x00000003
#define GP100_TRIM_SYS_ALT_SRC_MAIN	BIT(8)
#define GP100_TRIM_SYS_ALT_SRC_PLL	BIT(30)
#define GP100_TRIM_GPC_ALT_DIV		0x1371d0
#define GP100_TRIM_XBAR_ALT_DIV		0x1371d8
#define GP100_TRIM_SYS_ALT_DIV		0x1371ec
#define GP100_TRIM_GPC_ALT_DIV_EN	BIT(31)
#define GP100_TRIM_GPC_ALT_DIV_MASK	0x0000003f

#define GP100_TRIM_GPC_CNTR_CFG		0x132924
#define GP100_TRIM_GPC_CNTR_CNT		0x132928
#define GP100_TRIM_GPC_CNTR_SRC_GPC2CLK	0x70000000

#define GP100_TRIM_SYS_CNTR_CFG		0x1373b0
#define GP100_TRIM_SYS_CNTR_CNT		0x1373b4
#define GP100_TRIM_SYS_CNTR_SRC_SYS2CLK	0x00000000

#define GP100_TRIM_XBAR_CNTR_CFG	0x1373c0
#define GP100_TRIM_XBAR_CNTR_CNT	0x1373c4
#define GP100_TRIM_XBAR_CNTR_SRC_XBAR2	0x20000000

#define GP100_TRIM_FBPA_CNTR_CFG	0x132128
#define GP100_TRIM_FBPA_CNTR_CNT	0x13212c
#define GP100_TRIM_FBPA_CNTR_SRC_DRAM4	0x30000000

#define GP100_CNTR_CFG_NOOFIPCLKS_MASK	0x0000ffff
#define GP100_CNTR_CFG_WRITE_EN		BIT(16)
#define GP100_CNTR_CFG_ENABLE		BIT(20)
#define GP100_CNTR_CFG_RESET		BIT(24)

/*
 * 2700 cycles at 27 MHz XTAL = 100 us window => 10 kHz per count.
 * Keeps the 20-bit TRIM counter below overflow up to 10.48 GHz.
 */
#define GP100_CNTR_XTAL_CLKS		2700
#define GP100_CNTR_KHZ_PER_TICK		10
#define GP100_CNTR_SETTLE_RETRIES	20

/* Matches nvkm_therm_temp_set_defaults() down-clock threshold if VBIOS omits it. */
#define GP100_THERM_DEFAULT_THROTTLE_C	95
#define GP100_GUARD_POLL_MS		1000
#define GP100_PWR_STEP_KHZ		100000U
#define GP100_PWR_SENSORLESS_BOOST_MS	30000U
#define GP100_PWR_MAX_TICK_MS		5000U
/* One thermal-cap step per guard poll: 25 MHz core (GPC2CLK = 2x core). */
#define GP100_THERM_STEP_KHZ		50000U

enum gp100_clk_apply_mode {
	GP100_APPLY_MANUAL,
	GP100_APPLY_AUTO,
	GP100_APPLY_GUARD,
};

enum gp100_clk_src_mode {
	GP100_SRC_NAFLL = 0,
	GP100_SRC_SPPLL0,
	GP100_SRC_GPCPLL,
};

struct gp100_clk_plan {
	enum gp100_clk_src_mode src;
	u32 ddiv;
	u8 m;
	u8 n;
	u8 p;
	u32 khz;
	u32 req_uv;
	int temp_c;
	bool need_volt;
};

struct gp100_slave_clk {
	const char *name;
	u32 pll_cfg;
	u32 pll_coeff;
	u32 nafll_mux;
	u32 alt_src;
	u32 alt_div;
	bool is_sys;
	bool enabled;
	bool active;
	struct nvbios_pll pll;
	u8 ratio_pct;
	u32 max_khz;
	u32 boot_cfg;
	u32 boot_coeff;
	u32 boot_mux;
	u32 boot_sel_vco;
	u32 boot_alt_src;
	u32 boot_alt_div;
	u32 boot_khz;
	u32 cur_coeff;
	u32 cur_khz;
};

struct gp100_clk {
	struct nvkm_clk base;
	struct mutex lock; /* serializes TRIM counter, PLL, mux and V/F state */
	struct delayed_work guard_work;
	bool guard_active;
	atomic_t lost;
	struct gp100_devfreq *devfreq;
	/* Time with at least one waited-on fence outstanding. */
	spinlock_t busy_lock;
	unsigned int busy_count;
	ktime_t busy_since;
	u64 busy_ns;
	struct nvbios_pll gpcpll;
	bool gpcpll_valid;
	bool gpc_writable;
	bool sys_writable;
	bool boot_saved;
	bool ustate_initialized;
	bool reclocked;

	struct gp100_slave_clk xbar;
	struct gp100_slave_clk sys;

	u32 boot_gpcpll_cfg;
	u32 boot_gpcpll_coeff;
	u32 boot_gpc_mux;
	u32 boot_nafll_sel;
	u32 boot_alt_src;
	u32 boot_alt_div;
	u32 boot_gpc_khz;
	u32 boot_uv;

	enum gp100_clk_src_mode cur_src;
	u32 cur_ddiv;
	u32 cur_gpcpll_coeff;
	u32 cur_khz;

	u32 sppll0_khz;
	u32 vfe_max_khz;
	u32 hw_max_khz;
	u32 base_gpc_khz;
	u32 pwr_cap_khz;
	u32 pwr_limit_mw;
	u32 pwr_crit_mw;
	bool pwr_sensor_ok;
	bool pwr_sustained_capped;
	u32 boost_accum_ms;
	ktime_t pwr_last_tick;
	int therm_target_c;
	int therm_throttle_c;
	int therm_hyst_c;
	u32 therm_cap_khz;
	ktime_t therm_last_tick;
	/* Last GPC clock asked for by devfreq or a manual pstate. */
	u32 want_khz;
	/* Inputs of the last upward re-plan of a pinned clock. */
	u32 pin_up_khz;
	int pin_up_temp_c;
	u32 pin_up_max_uv;
	ktime_t pin_up_tick;
	bool pin_up_failed;

	/* Staged request validated by calc() and re-planned under lock in prog(). */
	bool staged_valid;
	u32 staged_req_khz;
};

/*
 * NV_PMC_BOOT_0 never reads all-ones on a live GPU, but every register does
 * once the link is gone (surprise removal, Thunderbolt link loss). Latch it
 * so the guard and devfreq stop reading garbage as temperature/PLL state and
 * stop programming the clock tree of a device that is no longer there.
 */
bool
gp100_clk_device_lost(struct nvkm_clk *base)
{
	struct gp100_clk *clk = gp100_clk(base);

	if (atomic_read(&clk->lost))
		return true;
	if (nvkm_rd32(base->subdev.device, 0x000000) != 0xffffffff)
		return false;

	WRITE_ONCE(clk->guard_active, false);
	if (!atomic_xchg(&clk->lost, 1))
		nvkm_warn(&base->subdev, "GPU lost, stopping clock management\n");
	return true;
}

bool
gp100_clk_is_pinned(struct nvkm_clk *base)
{
	int ustate = power_supply_is_system_supplied()
		     ? READ_ONCE(base->ustate_ac)
		     : READ_ONCE(base->ustate_dc);

	return ustate >= 0;
}

static int
gp100_bios_therm_policy_rated_c(struct nvkm_bios *bios)
{
	struct bit_entry bit_P;
	u32 tbl, entry;
	u8 ver, hdr, esz, ecnt, idx, cls, ch;
	u16 rated_fxp;
	int rated_c;

	if (!bios || bit_entry(bios, 'P', &bit_P) || bit_P.version != 2 ||
	    bit_P.length < 0x54)
		return 0;

	tbl = nvbios_rd32(bios, bit_P.offset + 0x50);
	if (!tbl)
		return 0;

	ver  = nvbios_rd08(bios, tbl + 0x00);
	hdr  = nvbios_rd08(bios, tbl + 0x01);
	esz  = nvbios_rd08(bios, tbl + 0x02);
	ecnt = nvbios_rd08(bios, tbl + 0x03);
	if (ver != 0x10 || hdr < 5 || esz < 8 || !ecnt)
		return 0;

	idx = nvbios_rd08(bios, tbl + 0x04);
	if (idx >= ecnt)
		return 0;

	entry = tbl + hdr + (u32)idx * esz;
	cls = nvbios_rd08(bios, entry + 0x00);
	ch  = nvbios_rd08(bios, entry + 0x01);
	if (cls != 0x01 || ch != 0x00)
		return 0;

	rated_fxp = nvbios_rd16(bios, entry + 0x02);
	rated_c = rated_fxp >> 5;
	if (rated_c < 50 || rated_c > 105)
		return 0;

	return rated_c;
}

static int
gp100_clk_therm_hyst_c(struct nvkm_device *device)
{
	/* nvkm_therm enforces a VBIOS-or-default hysteresis of >= 2 C. */
	if (device->therm && device->therm->bios_sensor.thrs_down_clock.hysteresis)
		return device->therm->bios_sensor.thrs_down_clock.hysteresis;
	return 2;
}

/*
 * The rated temperature in the VBIOS thermal policy is the one to regulate
 * to under sustained load, not a limit: let the graduated cap work there, and
 * keep the fail-safe step-down two hysteresis bands above it. Without a
 * policy, regulate one band below the sensor's down-clock threshold.
 */
static void
gp100_clk_therm_setup(struct gp100_clk *clk)
{
	struct nvkm_device *device = clk->base.subdev.device;
	int limit = GP100_THERM_DEFAULT_THROTTLE_C;
	int hyst = gp100_clk_therm_hyst_c(device);
	int policy_c;

	if (device->therm) {
		if (device->therm->bios_sensor.thrs_down_clock.temp > 0)
			limit = device->therm->bios_sensor.thrs_down_clock.temp;
		if (device->therm->bios_sensor.thrs_critical.temp > 0 &&
		    device->therm->bios_sensor.thrs_critical.temp < limit)
			limit = device->therm->bios_sensor.thrs_critical.temp;
	}

	clk->therm_hyst_c = hyst;
	clk->therm_throttle_c = limit;
	clk->therm_target_c = limit - hyst;

	policy_c = gp100_bios_therm_policy_rated_c(device->bios);
	if (policy_c > 0 && policy_c < clk->therm_target_c) {
		clk->therm_target_c = policy_c;
		clk->therm_throttle_c = min(limit, policy_c + 2 * hyst);
	}
}

static u32
gp100_clk_lowest_opp_khz(u32 sppll0_khz);

static void
gp100_bios_parse_slaves(struct nvkm_bios *bios, u8 *xbar_ratio, u32 *xbar_max,
			u8 *sys_ratio, u32 *sys_max)
{
	struct bit_entry bit_C;
	u32 dom_tbl, prog_tbl, stride, o;
	u8 ver, hdr, esz, cnt, hal;
	u8 pver, phdr, pesz, pcnt, ssz, scnt, vfsz, vfcnt;
	u8 gpc_lo, gpc_hi, xbar_lo = 0, xbar_hi = 0, sys_lo = 0, sys_hi = 0;
	bool have_xbar = false, have_sys = false;
	u32 i;

	*xbar_ratio = 0;
	*xbar_max = 0;
	*sys_ratio = 0;
	*sys_max = 0;

	if (!bios || bit_entry(bios, 'C', &bit_C) || bit_C.version != 2 ||
	    bit_C.length < 0x10)
		return;

	dom_tbl = nvbios_rd32(bios, bit_C.offset + 0x08);
	prog_tbl = nvbios_rd32(bios, bit_C.offset + 0x0c);
	if (!dom_tbl || !prog_tbl ||
	    dom_tbl + 5 > bios->size || prog_tbl + 8 > bios->size)
		return;

	ver = nvbios_rd08(bios, dom_tbl + 0x00);
	hdr = nvbios_rd08(bios, dom_tbl + 0x01);
	esz = nvbios_rd08(bios, dom_tbl + 0x02);
	cnt = nvbios_rd08(bios, dom_tbl + 0x03);
	hal = nvbios_rd08(bios, dom_tbl + 0x04);
	if (ver != 0x10 || hdr < 7 || esz < 9 || cnt < 4 || hal != 2 ||
	    dom_tbl + hdr + (u32)cnt * esz > bios->size)
		return;

	/* Domain 0 = gpc2clk (MASTER), 1 = xbar2clk (SLAVE), 3 = sys2clk (SLAVE). */
	o = dom_tbl + hdr;
	if ((nvbios_rd08(bios, o) & 0x1f) != 1)
		return;
	gpc_lo = nvbios_rd08(bios, o + 1);
	gpc_hi = nvbios_rd08(bios, o + 2);
	if (gpc_lo > gpc_hi)
		return;

	o = dom_tbl + hdr + esz;
	if ((nvbios_rd08(bios, o) & 0x1f) == 2 &&
	    (nvbios_rd08(bios, o + 3) & 0x0f) == 0) {
		xbar_lo = nvbios_rd08(bios, o + 1);
		xbar_hi = nvbios_rd08(bios, o + 2);
		if (xbar_lo <= xbar_hi)
			have_xbar = true;
	}

	o = dom_tbl + hdr + 3U * esz;
	if ((nvbios_rd08(bios, o) & 0x1f) == 2 &&
	    (nvbios_rd08(bios, o + 3) & 0x0f) == 0) {
		sys_lo = nvbios_rd08(bios, o + 1);
		sys_hi = nvbios_rd08(bios, o + 2);
		if (sys_lo <= sys_hi)
			have_sys = true;
	}

	if (!have_xbar && !have_sys)
		return;

	pver = nvbios_rd08(bios, prog_tbl + 0x00);
	phdr = nvbios_rd08(bios, prog_tbl + 0x01);
	pesz = nvbios_rd08(bios, prog_tbl + 0x02);
	pcnt = nvbios_rd08(bios, prog_tbl + 0x03);
	ssz = nvbios_rd08(bios, prog_tbl + 0x04);
	scnt = nvbios_rd08(bios, prog_tbl + 0x05);
	vfsz = nvbios_rd08(bios, prog_tbl + 0x06);
	vfcnt = nvbios_rd08(bios, prog_tbl + 0x07);
	if (pver != 0x10 || phdr < 8 || pesz < 13 || !pcnt || ssz < 3 ||
	    !scnt || scnt > 16)
		return;

	stride = (u32)pesz + (u32)ssz * scnt + (u32)vfsz * vfcnt;
	if (prog_tbl + phdr + (u32)pcnt * stride > bios->size)
		return;

	{
		u16 best_xbar_fmax = 0, best_sys_fmax = 0;
		u16 tbl_xbar_fmax = 0, tbl_sys_fmax = 0;
		u8 tbl_xbar_ratio = 0, tbl_sys_ratio = 0;

		for (i = gpc_lo; i <= gpc_hi && i < pcnt; i++) {
			u32 pe = prog_tbl + phdr + i * stride;
			u8 f0 = nvbios_rd08(bios, pe);
			u8 type = f0 & 0x0f;
			u16 fmax_mhz = nvbios_rd16(bios, pe + 1);
			u8 s;

			if (type != 0 && type != 1)
				continue;

			for (s = 0; s < scnt; s++) {
				u32 se = pe + pesz + (u32)s * ssz;
				u8 dom = nvbios_rd08(bios, se + 0);

				if (type == 0) { /* MASTER_RATIO */
					u8 ratio = nvbios_rd08(bios, se + 1);

					if (ratio < 25 || ratio > 100)
						continue;
					if (dom == 1 && have_xbar &&
					    fmax_mhz >= best_xbar_fmax) {
						*xbar_ratio = ratio;
						best_xbar_fmax = fmax_mhz;
					} else if (dom == 3 && have_sys &&
						   fmax_mhz >= best_sys_fmax) {
						*sys_ratio = ratio;
						best_sys_fmax = fmax_mhz;
					}
				} else if (fmax_mhz) { /* MASTER_TABLE */
					u16 slave_mhz = nvbios_rd16(bios,
								    se + 1);
					u32 ratio = ((u32)slave_mhz * 100U) /
						    fmax_mhz;

					if (ratio < 25 || ratio > 100)
						continue;
					if (dom == 1 && have_xbar &&
					    fmax_mhz >= tbl_xbar_fmax) {
						tbl_xbar_ratio = ratio;
						tbl_xbar_fmax = fmax_mhz;
					} else if (dom == 3 && have_sys &&
						   fmax_mhz >= tbl_sys_fmax) {
						tbl_sys_ratio = ratio;
						tbl_sys_fmax = fmax_mhz;
					}
				}
			}
		}

		if (!*xbar_ratio && tbl_xbar_ratio)
			*xbar_ratio = tbl_xbar_ratio;
		if (!*sys_ratio && tbl_sys_ratio)
			*sys_ratio = tbl_sys_ratio;
	}

	if (have_xbar && *xbar_ratio) {
		for (i = xbar_lo; i <= xbar_hi && i < pcnt; i++) {
			u32 pe = prog_tbl + phdr + i * stride;
			u8 f0 = nvbios_rd08(bios, pe);
			u32 fmax = (u32)nvbios_rd16(bios, pe + 1) * 1000U;

			if ((f0 & 0x0f) == 2 && fmax > *xbar_max)
				*xbar_max = fmax;
		}
	}

	if (have_sys && *sys_ratio) {
		for (i = sys_lo; i <= sys_hi && i < pcnt; i++) {
			u32 pe = prog_tbl + phdr + i * stride;
			u8 f0 = nvbios_rd08(bios, pe);
			u32 fmax = (u32)nvbios_rd16(bios, pe + 1) * 1000U;

			if ((f0 & 0x0f) == 2 && fmax > *sys_max)
				*sys_max = fmax;
		}
	}
}

static u32
gp100_clk_bios_base_khz(struct nvkm_clk *base)
{
	struct nvkm_bios *bios = base->subdev.device->bios;
	struct nvbios_vpstate_header h;
	struct nvbios_vpstate_entry e;

	if (base->base_khz >= GP100_GPC2CLK_MIN_KHZ)
		return base->base_khz;

	if (!bios || nvbios_vpstate_parse(bios, &h))
		return 0;

	if (!nvbios_vpstate_entry(bios, &h, h.base_id, &e) && e.clock_mhz)
		return (u32)e.clock_mhz * 1000U;

	if (!nvbios_vpstate_entry(bios, &h, h.tdp_id, &e) && e.clock_mhz)
		return (u32)e.clock_mhz * 1000U;

	return 0;
}

/*
 * Sustained (sensorless) GPC ceiling: the VBIOS rated boost clock when the
 * performance table provides one above the base clock, else the base clock.
 * The rated boost clock is the operating point the board's cooling and power
 * delivery are specified for; base remains the floor of this cap.
 */
static u32
gp100_clk_sustained_cap_khz(const struct gp100_clk *clk)
{
	u32 cap = (clk->base_gpc_khz >= GP100_GPC2CLK_MIN_KHZ)
		  ? clk->base_gpc_khz
		  : clk->sppll0_khz;

	if (clk->base_gpc_khz >= GP100_GPC2CLK_MIN_KHZ &&
	    clk->base.boost_khz > clk->base_gpc_khz)
		cap = clk->base.boost_khz;

	if (clk->hw_max_khz)
		cap = min(cap, clk->hw_max_khz);
	return cap;
}

/* VBIOS base clock: the ceiling once measured power reaches critical. */
static u32
gp100_clk_base_cap_khz(const struct gp100_clk *clk)
{
	u32 cap = (clk->base_gpc_khz >= GP100_GPC2CLK_MIN_KHZ)
		  ? clk->base_gpc_khz
		  : clk->sppll0_khz;

	if (clk->hw_max_khz)
		cap = min(cap, clk->hw_max_khz);
	return cap;
}

enum gp100_power_poll {
	GP100_POWER_REQUEST,
	GP100_POWER_GUARD,
	GP100_POWER_INIT,
};

static u64
gp100_clk_power_mw_to_uw(u32 val)
{
	/* VBIOS power_budget entries store mW while iccsense reads uW. */
	return (val < 1000000U) ? (u64)val * 1000ULL : (u64)val;
}

static void
gp100_clk_update_power_cap_locked(struct gp100_clk *clk, enum gp100_power_poll poll)
{
	static DEFINE_RATELIMIT_STATE(pwr_rs, 5 * HZ, 1);
	static DEFINE_RATELIMIT_STATE(sens_rs, 30 * HZ, 1);
	struct nvkm_subdev *subdev = &clk->base.subdev;
	struct nvkm_device *device = subdev->device;
	struct nvkm_iccsense *icc = device->iccsense;
	ktime_t now = ktime_get();
	s64 delta_ms;
	u32 sustained, base_cap, floor_khz;
	bool use_sensor;

	if (!clk->hw_max_khz)
		return;

	if (!clk->pwr_cap_khz)
		clk->pwr_cap_khz = clk->hw_max_khz;

	delta_ms = clk->pwr_last_tick ? ktime_ms_delta(now, clk->pwr_last_tick) : 0;
	use_sensor = clk->pwr_sensor_ok && icc && icc->data_valid &&
		     !list_empty(&icc->rails) && icc->power_w_max;

	if (use_sensor) {
		if (poll == GP100_POWER_REQUEST && delta_ms < 500)
			return;
		clk->pwr_last_tick = now;
	} else {
		if (!clk->pwr_last_tick) {
			clk->pwr_last_tick = now;
			return;
		}
		if (delta_ms <= 0)
			return;
		clk->pwr_last_tick = ktime_add_ms(clk->pwr_last_tick,
						  (u64)delta_ms);
	}

	sustained = gp100_clk_sustained_cap_khz(clk);
	base_cap = gp100_clk_base_cap_khz(clk);
	floor_khz = gp100_clk_lowest_opp_khz(clk->sppll0_khz);
	if (!floor_khz)
		floor_khz = GP100_GPC2CLK_MIN_KHZ;

	if (use_sensor) {
		int uw = nvkm_iccsense_read_all(icc);

		/*
		 * Nonpositive shunt or bus samples can contribute zero on
		 * every rail. A zero total cannot establish power headroom.
		 * Keep polling and retain any tighter measured cap.
		 */
		if (!uw) {
			if (sustained)
				clk->pwr_cap_khz = min(sustained, clk->pwr_cap_khz);
			return;
		}

		if (uw > 0) {
			u64 limit_uw = gp100_clk_power_mw_to_uw(icc->power_w_max);
			u64 crit_uw = icc->power_w_crit
				      ? gp100_clk_power_mw_to_uw(icc->power_w_crit)
				      : 0;
			u32 ref_khz = clk->cur_khz
				      ? min(clk->pwr_cap_khz, clk->cur_khz)
				      : clk->pwr_cap_khz;
			bool critical = crit_uw && (u64)uw >= crit_uw;

			if (critical || (u64)uw >= limit_uw) {
				if (ref_khz > floor_khz + GP100_PWR_STEP_KHZ)
					clk->pwr_cap_khz = ref_khz - GP100_PWR_STEP_KHZ;
				else
					clk->pwr_cap_khz = floor_khz;
				/* The base ceiling must never weaken the normal step. */
				if (critical && base_cap && ref_khz > base_cap)
					clk->pwr_cap_khz = min(clk->pwr_cap_khz, base_cap);
				if (__ratelimit(&pwr_rs))
					nvkm_warn(subdev,
						  "power guard: %d mW >= %s %llu mW; capping GPC to %u MHz core\n",
						  uw / 1000, critical ? "crit" : "limit",
						  div_u64(critical ? crit_uw : limit_uw, 1000),
						  clk->pwr_cap_khz / 2000);
			} else if (clk->pwr_cap_khz < clk->hw_max_khz &&
				   (u64)uw <= div_u64(limit_uw * 9ULL, 10ULL)) {
				clk->pwr_cap_khz = min(clk->hw_max_khz,
						       clk->pwr_cap_khz +
						       GP100_PWR_STEP_KHZ);
			}
			return;
		}

		clk->pwr_sensor_ok = false;
		/* An unreadable probe starts with the normal sensorless budget. */
		if (poll == GP100_POWER_INIT)
			return;

		/* A zero sample may already have brought us down to the
		 * rated clock. Account for that cap so idle can recharge it.
		 */
		if (sustained && sustained < clk->hw_max_khz &&
		    (clk->cur_khz > sustained || clk->pwr_cap_khz == sustained)) {
			clk->boost_accum_ms = GP100_PWR_SENSORLESS_BOOST_MS;
			clk->pwr_sustained_capped = true;
			/* A measured power clamp may still be taking effect. */
			clk->pwr_cap_khz = min(clk->pwr_cap_khz, sustained);
		}
		if (__ratelimit(&sens_rs))
			nvkm_warn(subdev,
				  "power sensor read failed (%d); switching to sensorless VBIOS rated boost cap\n",
				  uw);
		return;
	}

	/*
	 * Without a readable board power sensor (e.g., when firmware locks
	 * the I2C power-sensor bus against Level-0 writes), allow short burst
	 * boost above the VBIOS rated boost clock and cap sustained load back
	 * to it (lowering both frequency and Vcore). Charge full elapsed
	 * boost time up to the remaining budget so delayed guard work cannot
	 * undercount sustained boost; recharge only at idle/low clocks
	 * (<= SPPLL0), bounded per tick.
	 */
	if (!sustained || clk->hw_max_khz <= sustained)
		return;

	/* Keep a tighter measured limit until the sensor is probed again. */
	if (clk->pwr_cap_khz < sustained)
		return;

	if (clk->cur_khz > sustained) {
		u32 remain = GP100_PWR_SENSORLESS_BOOST_MS -
			     min(clk->boost_accum_ms,
				 GP100_PWR_SENSORLESS_BOOST_MS);
		u32 charge_ms = (u32)min_t(s64, delta_ms, remain);

		clk->boost_accum_ms += charge_ms;
		if (clk->boost_accum_ms >= GP100_PWR_SENSORLESS_BOOST_MS &&
		    !clk->pwr_sustained_capped) {
			clk->pwr_sustained_capped = true;
			clk->pwr_cap_khz = sustained;
			if (__ratelimit(&pwr_rs))
				nvkm_info(subdev,
					  "power guard: no readable power sensor; capping sustained load to VBIOS rated boost (%u MHz core)\n",
					  sustained / 2000);
		}
	} else if (clk->cur_khz <= clk->sppll0_khz) {
		u32 recharge_ms = (u32)min_t(s64, delta_ms,
					     GP100_PWR_MAX_TICK_MS);

		if (clk->boost_accum_ms > recharge_ms) {
			clk->boost_accum_ms -= recharge_ms;
		} else {
			clk->boost_accum_ms = 0;
			if (clk->pwr_sustained_capped) {
				clk->pwr_sustained_capped = false;
				clk->pwr_cap_khz = clk->hw_max_khz;
				nvkm_debug(subdev,
					   "power guard: sustained boost window recharged (%u MHz core)\n",
					   clk->hw_max_khz / 2000);
			}
		}
	}
}

static void
gp100_clk_init_power_cap(struct gp100_clk *clk)
{
	struct nvkm_iccsense *icc = clk->base.subdev.device->iccsense;

	clk->pwr_cap_khz = clk->hw_max_khz;
	clk->boost_accum_ms = 0;
	clk->pwr_sustained_capped = false;
	clk->pwr_last_tick = 0;
	clk->pwr_limit_mw = icc ? icc->power_w_max : 0;
	clk->pwr_crit_mw = icc ? icc->power_w_crit : 0;
	clk->pwr_sensor_ok = icc && icc->data_valid && !list_empty(&icc->rails) &&
			     icc->power_w_max;

	/* Requests use the cached cap until the next poll. Apply the probe
	 * sample before devfreq or a pinned request can raise the clock.
	 */
	gp100_clk_update_power_cap_locked(clk, GP100_POWER_INIT);
}

/*
 * Graduated thermal control around the target temperature: one step down
 * per guard poll while the GPU is at or above it, one step back up once the
 * GPU is a hysteresis band below, hold in between.
 * Temperature also lowers the VFE ceiling and the reliability voltage on its
 * own; this cap keeps sustained load from reaching the limit, where the
 * fail-safe step-down to SPPLL0 in gp100_clk_plan_gpc_locked() takes over.
 */
static void
gp100_clk_update_therm_cap_locked(struct gp100_clk *clk, int temp_c)
{
	static DEFINE_RATELIMIT_STATE(therm_cap_rs, 30 * HZ, 1);
	struct nvkm_subdev *subdev = &clk->base.subdev;
	int soft_c = clk->therm_target_c;
	ktime_t now = ktime_get();
	u32 floor_khz, ref_khz;

	if (!clk->hw_max_khz)
		return;

	if (!clk->therm_cap_khz)
		clk->therm_cap_khz = clk->hw_max_khz;

	/* A failed read is handled as a thermal fault by the planner. */
	if (temp_c < 0)
		return;

	/* One step per guard period, however often the guard is called. */
	if (clk->therm_last_tick &&
	    ktime_ms_delta(now, clk->therm_last_tick) < GP100_GUARD_POLL_MS)
		return;
	clk->therm_last_tick = now;

	floor_khz = gp100_clk_lowest_opp_khz(clk->sppll0_khz);
	if (!floor_khz)
		floor_khz = GP100_GPC2CLK_MIN_KHZ;

	if (temp_c >= soft_c) {
		/*
		 * Step down only while the GPU is busy: something asked for
		 * more than the lowest operating point and for at least the
		 * clock it now runs at. A hot but idle GPU keeps its cap so
		 * the next load is not stranded at the floor.
		 */
		if (clk->want_khz <= floor_khz || clk->want_khz < clk->cur_khz)
			return;
		/*
		 * Step from the clock actually running when the live VFE
		 * ceiling holds it below the cap, so the first step bites.
		 */
		ref_khz = clk->therm_cap_khz;
		if (clk->cur_khz && clk->cur_khz < ref_khz)
			ref_khz = clk->cur_khz;
		clk->therm_cap_khz = (ref_khz > floor_khz + GP100_THERM_STEP_KHZ)
				     ? ref_khz - GP100_THERM_STEP_KHZ
				     : floor_khz;
		if (__ratelimit(&therm_cap_rs))
			nvkm_info(subdev,
				  "thermal control: %d C (target %d C); capping GPC to %u MHz core\n",
				  temp_c, clk->therm_target_c,
				  clk->therm_cap_khz / 2000);
	} else if (temp_c <= soft_c - clk->therm_hyst_c &&
		   clk->therm_cap_khz < clk->hw_max_khz) {
		clk->therm_cap_khz = min(clk->hw_max_khz,
					 clk->therm_cap_khz + GP100_THERM_STEP_KHZ);
	}
}

/*
 * A pinned clock below its request is re-planned when its capped target,
 * the temperature or the voltage headroom (both feed the live VFE
 * ceiling) changed since the last attempt, so a rate the PLL cannot hit
 * is not re-planned on every poll. A failed attempt is retried once per
 * guard period.
 */
static bool
gp100_clk_pin_replan_due(struct gp100_clk *clk, u32 up_khz, int temp_c,
			 u32 max_uv)
{
	ktime_t now = ktime_get();

	if (up_khz <= clk->cur_khz)
		return false;
	if (up_khz == clk->pin_up_khz && temp_c == clk->pin_up_temp_c &&
	    max_uv == clk->pin_up_max_uv &&
	    (!clk->pin_up_failed ||
	     ktime_ms_delta(now, clk->pin_up_tick) < GP100_GUARD_POLL_MS))
		return false;
	clk->pin_up_khz = up_khz;
	clk->pin_up_temp_c = temp_c;
	clk->pin_up_max_uv = max_uv;
	clk->pin_up_tick = now;
	clk->pin_up_failed = false;
	return true;
}

static u32
gp100_clk_measure_cntr(struct gp100_clk *clk, u32 cfg_reg, u32 cnt_reg,
		       u32 src_field, u32 scale)
{
	struct nvkm_subdev *subdev = &clk->base.subdev;
	struct nvkm_device *device = subdev->device;
	u32 save, val, cnt = 0;
	int retries;

	mutex_lock(&clk->lock);

	save = nvkm_rd32(device, cfg_reg);

	/* Reset and disable the counter before sampling. */
	nvkm_wr32(device, cfg_reg, GP100_CNTR_CFG_RESET);
	(void)nvkm_rd32(device, cfg_reg);

	for (retries = GP100_CNTR_SETTLE_RETRIES; retries > 0; retries--) {
		udelay(5);
		if (!nvkm_rd32(device, cnt_reg))
			break;
	}

	if (!retries) {
		nvkm_debug(subdev, "clk counter 0x%06x failed to reset\n",
			   cfg_reg);
		goto out_restore;
	}

	val = GP100_CNTR_CFG_ENABLE | GP100_CNTR_CFG_WRITE_EN |
	      (GP100_CNTR_XTAL_CLKS & GP100_CNTR_CFG_NOOFIPCLKS_MASK) |
	      src_field;
	nvkm_wr32(device, cfg_reg, val);
	(void)nvkm_rd32(device, cfg_reg);

	usleep_range(120, 200);

	cnt = (nvkm_rd32(device, cnt_reg) & 0x000fffff) *
	      GP100_CNTR_KHZ_PER_TICK * scale;

out_restore:
	nvkm_wr32(device, cfg_reg, GP100_CNTR_CFG_RESET);
	(void)nvkm_rd32(device, cfg_reg);
	nvkm_wr32(device, cfg_reg, save);
	(void)nvkm_rd32(device, cfg_reg);

	mutex_unlock(&clk->lock);
	return cnt;
}

static u32
gp100_clk_read_sppll0(struct nvkm_device *device)
{
	u32 ctrl = nvkm_rd32(device, GP100_SPPLL0_CFG);
	u32 coef = nvkm_rd32(device, GP100_SPPLL0_COEFF);
	u32 n = (coef >> 8) & 0xff;
	u32 m = coef & 0xff;
	u32 khz;

	if (!(ctrl & GP100_SPPLL0_ENABLE) || !m || !n || !device->crystal)
		return 0;

	khz = device->crystal * n / m;
	if (khz < 800000 || khz > 2000000)
		return 0;

	return khz;
}

static u32
gp100_pll_calc_mnp(const struct nvbios_pll *pll, u32 target_khz,
		   u8 *m_out, u8 *n_out, u8 *p_out)
{
	u32 best_khz = 0;
	u8 best_m = 0, best_n = 0, best_p = 0;
	u32 m, p;

	if (!pll->refclk || !pll->vco1.max_freq || !target_khz)
		return 0;

	for (p = max_t(u32, pll->min_p, 1); p <= pll->max_p && p <= 31; p++) {
		u64 vco_target = (u64)target_khz * p;

		if (vco_target < pll->vco1.min_freq)
			continue;
		if (vco_target > pll->vco1.max_freq)
			vco_target = pll->vco1.max_freq;

		for (m = max_t(u32, pll->vco1.min_m, 1);
		     m <= pll->vco1.max_m && m <= 255; m++) {
			u32 fin = pll->refclk / m;
			u64 n_raw;
			u32 n, vco, actual;

			if (fin < pll->vco1.min_inputfreq ||
			    fin > pll->vco1.max_inputfreq)
				continue;

			/* Floor N so actual_khz never exceeds target_khz. */
			n_raw = div_u64(vco_target * m, pll->refclk);
			if (n_raw < pll->vco1.min_n)
				continue;
			n = (u32)min_t(u64, n_raw, pll->vco1.max_n);
			if (n > 255)
				n = 255;

			vco = (u32)div_u64((u64)pll->refclk * n, m);
			if (vco < pll->vco1.min_freq ||
			    vco > pll->vco1.max_freq)
				continue;

			actual = vco / p;
			if (actual > target_khz)
				continue;

			if (actual > best_khz ||
			    (actual == best_khz && p < best_p)) {
				best_khz = actual;
				best_m = (u8)m;
				best_n = (u8)n;
				best_p = (u8)p;
			}
		}
	}

	if (best_khz) {
		if (m_out)
			*m_out = best_m;
		if (n_out)
			*n_out = best_n;
		if (p_out)
			*p_out = best_p;
	}

	return best_khz;
}

static int
gp100_gpc_mux_switch(struct nvkm_device *device, u32 val)
{
	u32 rb;

	nvkm_wr32(device, GP100_GPC_NAFLL_MUX, val);
	rb = nvkm_rd32(device, GP100_GPC_NAFLL_MUX);
	if ((rb & GP100_GPC_NAFLL_MUX_NAFLL) !=
	    (val & GP100_GPC_NAFLL_MUX_NAFLL))
		return -EIO;

	usleep_range(20, 40);
	return 0;
}

static int
gp100_pll_lock_offline(struct nvkm_device *device, u32 cfg_reg, u32 coeff_reg,
		       u32 coeff)
{
	u32 cfg;
	int wait_us;

	/* Disable and bring out of IDDQ while off-line. */
	cfg = nvkm_rd32(device, cfg_reg);
	cfg &= ~(GP100_PLL_CFG_ENABLE | GP100_PLL_CFG_IDDQ |
		 GP100_PLL_CFG_SYNC_MODE);
	nvkm_wr32(device, cfg_reg, cfg);
	(void)nvkm_rd32(device, cfg_reg);
	udelay(5);

	nvkm_wr32(device, coeff_reg, coeff);
	if (nvkm_rd32(device, coeff_reg) != coeff)
		return -EIO;

	cfg |= GP100_PLL_CFG_ENABLE | GP100_PLL_CFG_EN_LCKDET;
	nvkm_wr32(device, cfg_reg, cfg);
	(void)nvkm_rd32(device, cfg_reg);

	for (wait_us = 0; wait_us < GP100_PLL_LOCK_TIMEOUT_US; wait_us += 10) {
		if (nvkm_rd32(device, cfg_reg) & GP100_PLL_CFG_LOCK)
			break;
		usleep_range(10, 20);
	}

	if (!(nvkm_rd32(device, cfg_reg) & GP100_PLL_CFG_LOCK)) {
		nvkm_wr32(device, cfg_reg, cfg & ~GP100_PLL_CFG_ENABLE);
		(void)nvkm_rd32(device, cfg_reg);
		return -ETIMEDOUT;
	}

	cfg |= GP100_PLL_CFG_SYNC_MODE;
	nvkm_wr32(device, cfg_reg, cfg);
	(void)nvkm_rd32(device, cfg_reg);
	usleep_range(20, 40);
	return 0;
}

static int
gp100_clk_read(struct nvkm_clk *base, enum nv_clk_src src)
{
	struct gp100_clk *clk = gp100_clk(base);
	struct nvkm_device *device = base->subdev.device;

	switch (src) {
	case nv_clk_src_crystal:
		return device->crystal;
	case nv_clk_src_href:
		return 100000;
	default:
		break;
	}

	if (gp100_clk_device_lost(base))
		return -ENODEV;

	switch (src) {
	case nv_clk_src_gpc:
		return gp100_clk_measure_cntr(clk,
					      GP100_TRIM_GPC_CNTR_CFG,
					      GP100_TRIM_GPC_CNTR_CNT,
					      GP100_TRIM_GPC_CNTR_SRC_GPC2CLK,
					      1);
	case nv_clk_src_rop:
		return gp100_clk_measure_cntr(clk,
					      GP100_TRIM_XBAR_CNTR_CFG,
					      GP100_TRIM_XBAR_CNTR_CNT,
					      GP100_TRIM_XBAR_CNTR_SRC_XBAR2,
					      1);
	case nv_clk_src_mem:
		return gp100_clk_measure_cntr(clk,
					      GP100_TRIM_FBPA_CNTR_CFG,
					      GP100_TRIM_FBPA_CNTR_CNT,
					      GP100_TRIM_FBPA_CNTR_SRC_DRAM4,
					      4);
	case nv_clk_src_hubk07:
		return gp100_clk_measure_cntr(clk,
					      GP100_TRIM_SYS_CNTR_CFG,
					      GP100_TRIM_SYS_CNTR_CNT,
					      GP100_TRIM_SYS_CNTR_SRC_SYS2CLK,
					      1);
	default:
		return 0;
	}
}

static int
gp100_clk_park_sppll0_locked(struct gp100_clk *clk, u32 ddiv)
{
	struct nvkm_subdev *subdev = &clk->base.subdev;
	struct nvkm_device *device = subdev->device;
	u32 div_val, nafll, rb;

	/*
	 * Always program and verify ALT_DIV (with divider enable BIT(31))
	 * before programming and verifying ALT_SRC, and verify both before
	 * clearing NAFLL_SEL so an ignored write or XTAL->SPPLL0 switch can
	 * never expose an undivided SPPLL0 clock.
	 */
	div_val = (clk->boot_alt_div & ~GP100_TRIM_GPC_ALT_DIV_MASK) |
		  GP100_TRIM_GPC_ALT_DIV_EN |
		  (ddiv & GP100_TRIM_GPC_ALT_DIV_MASK);
	nafll = nvkm_rd32(device, GP100_TRIM_GPC_NAFLL_SEL);

	nvkm_wr32(device, GP100_TRIM_GPC_ALT_DIV, div_val);
	rb = nvkm_rd32(device, GP100_TRIM_GPC_ALT_DIV);
	if ((rb & (GP100_TRIM_GPC_ALT_DIV_EN | GP100_TRIM_GPC_ALT_DIV_MASK)) !=
	    (div_val & (GP100_TRIM_GPC_ALT_DIV_EN |
			GP100_TRIM_GPC_ALT_DIV_MASK))) {
		nvkm_error(subdev,
			   "GPC ALT_DIV readback mismatch (0x%08x != 0x%08x)\n",
			   rb, div_val);
		return -EIO;
	}

	nvkm_wr32(device, GP100_TRIM_GPC_ALT_SRC,
		  GP100_TRIM_GPC_ALT_SRC_SPPLL0);
	rb = nvkm_rd32(device, GP100_TRIM_GPC_ALT_SRC);
	if ((rb & GP100_TRIM_GPC_ALT_SRC_MASK) !=
	    GP100_TRIM_GPC_ALT_SRC_SPPLL0) {
		nvkm_error(subdev,
			   "GPC ALT_SRC readback mismatch (0x%08x)\n", rb);
		return -EIO;
	}

	if (nafll & GP100_TRIM_GPC_NAFLL_SEL_EN) {
		nvkm_wr32(device, GP100_TRIM_GPC_NAFLL_SEL,
			  clk->boot_nafll_sel & ~GP100_TRIM_GPC_NAFLL_SEL_EN);
		rb = nvkm_rd32(device, GP100_TRIM_GPC_NAFLL_SEL);
		if (rb & GP100_TRIM_GPC_NAFLL_SEL_EN) {
			nvkm_error(subdev,
				   "failed to clear GPC NAFLL select (0x%08x)\n",
				   rb);
			return -EIO;
		}
	}

	usleep_range(20, 50);
	return 0;
}

static int
gp100_gpcpll_powerdown_locked(struct gp100_clk *clk)
{
	struct nvkm_device *device = clk->base.subdev.device;
	int ret;

	if (!clk->gpcpll_valid)
		return 0;

	/* Restore GPC_NAFLL_MUX off GPCPLL before powering GPCPLL down. */
	ret = gp100_gpc_mux_switch(device, clk->boot_gpc_mux);
	if (ret)
		return ret;

	nvkm_wr32(device, GP100_GPCPLL_CFG,
		  clk->boot_gpcpll_cfg & ~GP100_PLL_CFG_ENABLE);
	(void)nvkm_rd32(device, GP100_GPCPLL_CFG);
	nvkm_wr32(device, GP100_GPCPLL_COEFF, clk->boot_gpcpll_coeff);
	nvkm_wr32(device, GP100_GPCPLL_CFG, clk->boot_gpcpll_cfg);
	(void)nvkm_rd32(device, GP100_GPCPLL_CFG);
	clk->cur_gpcpll_coeff = 0;
	return 0;
}

static u32
gp100_clk_select_sppll0_khz(u32 sppll0_khz, u32 target_khz, u32 min_khz,
			    u32 *ddiv_out)
{
	u32 ddiv;

	if (!sppll0_khz)
		return 0;

	/*
	 * Pick the smallest half-step divider ddiv in [0..62] such that
	 * sppll0_khz * 2 / (2 + ddiv) <= target_khz (never rounding up past
	 * the VFE ceiling).
	 */
	for (ddiv = 0; ddiv <= 62; ddiv++) {
		u32 actual_khz = (sppll0_khz * 2) / (2 + ddiv);

		if (actual_khz <= target_khz) {
			if (actual_khz < min_khz)
				return 0;
			if (ddiv_out)
				*ddiv_out = ddiv;
			return actual_khz;
		}
	}

	return 0;
}

static int
gp100_clk_restore_boot_locked(struct gp100_clk *clk)
{
	struct nvkm_subdev *subdev = &clk->base.subdev;
	struct nvkm_device *device = subdev->device;
	u32 rb;

	if (!clk->boot_saved || !clk->gpc_writable)
		return 0;

	/*
	 * If currently running on GPCPLL, park cleanly on SPPLL0 ALT before
	 * flipping GPC_NAFLL_MUX (0x132810) back to boot NAFLL and powering
	 * down GPCPLL.
	 */
	if (clk->cur_src == GP100_SRC_GPCPLL) {
		u32 park_ddiv = 2, park_khz;
		int ret;

		park_khz = gp100_clk_select_sppll0_khz(clk->sppll0_khz,
						       clk->boot_gpc_khz
						       ? clk->boot_gpc_khz
						       : clk->sppll0_khz,
						       1, &park_ddiv);
		ret = gp100_clk_park_sppll0_locked(clk, park_ddiv);
		if (ret) {
			nvkm_error(subdev,
				   "failed to park GPC on SPPLL0 before boot restore (%d); keeping GPCPLL active\n",
				   ret);
			return ret;
		}
		clk->cur_src = GP100_SRC_SPPLL0;
		clk->cur_ddiv = park_ddiv;
		WRITE_ONCE(clk->cur_khz,
			   park_khz ? park_khz
				    : (clk->sppll0_khz * 2) / (2 + park_ddiv));

		ret = gp100_gpcpll_powerdown_locked(clk);
		if (ret) {
			nvkm_error(subdev,
				   "failed to switch GPC_NAFLL_MUX off GPCPLL (%d); keeping SPPLL0 park\n",
				   ret);
			return ret;
		}
	}

	if (clk->boot_nafll_sel & GP100_TRIM_GPC_NAFLL_SEL_EN) {
		int ret = gp100_gpc_mux_switch(device, clk->boot_gpc_mux);

		if (ret) {
			nvkm_error(subdev,
				   "failed to restore GPC_NAFLL_MUX (%d)\n",
				   ret);
			return ret;
		}

		nvkm_wr32(device, GP100_TRIM_GPC_NAFLL_SEL,
			  clk->boot_nafll_sel);
		rb = nvkm_rd32(device, GP100_TRIM_GPC_NAFLL_SEL);
		if (!(rb & GP100_TRIM_GPC_NAFLL_SEL_EN)) {
			nvkm_error(subdev,
				   "failed to restore GPC NAFLL select (0x%08x)\n",
				   rb);
			return -EIO;
		}
		usleep_range(20, 50);
		nvkm_wr32(device, GP100_TRIM_GPC_ALT_DIV, clk->boot_alt_div);
		nvkm_wr32(device, GP100_TRIM_GPC_ALT_SRC, clk->boot_alt_src);
		(void)nvkm_rd32(device, GP100_TRIM_GPC_ALT_SRC);
	} else {
		if ((clk->boot_alt_src & GP100_TRIM_GPC_ALT_SRC_MASK) !=
		    GP100_TRIM_GPC_ALT_SRC_SPPLL0) {
			nvkm_wr32(device, GP100_TRIM_GPC_ALT_SRC,
				  clk->boot_alt_src);
			rb = nvkm_rd32(device, GP100_TRIM_GPC_ALT_SRC);
			if ((rb & GP100_TRIM_GPC_ALT_SRC_MASK) !=
			    (clk->boot_alt_src & GP100_TRIM_GPC_ALT_SRC_MASK)) {
				nvkm_error(subdev,
					   "failed to restore GPC ALT_SRC (0x%08x != 0x%08x)\n",
					   rb, clk->boot_alt_src);
				return -EIO;
			}
			nvkm_wr32(device, GP100_TRIM_GPC_ALT_DIV,
				  clk->boot_alt_div);
			(void)nvkm_rd32(device, GP100_TRIM_GPC_ALT_DIV);
		} else {
			nvkm_wr32(device, GP100_TRIM_GPC_ALT_DIV,
				  clk->boot_alt_div);
			rb = nvkm_rd32(device, GP100_TRIM_GPC_ALT_DIV);
			if ((rb & (GP100_TRIM_GPC_ALT_DIV_EN |
				   GP100_TRIM_GPC_ALT_DIV_MASK)) !=
			    (clk->boot_alt_div &
			     (GP100_TRIM_GPC_ALT_DIV_EN |
			      GP100_TRIM_GPC_ALT_DIV_MASK))) {
				nvkm_error(subdev,
					   "failed to restore GPC ALT_DIV (0x%08x != 0x%08x)\n",
					   rb, clk->boot_alt_div);
				return -EIO;
			}
			nvkm_wr32(device, GP100_TRIM_GPC_ALT_SRC,
				  clk->boot_alt_src);
			rb = nvkm_rd32(device, GP100_TRIM_GPC_ALT_SRC);
			if ((rb & GP100_TRIM_GPC_ALT_SRC_MASK) !=
			    (clk->boot_alt_src & GP100_TRIM_GPC_ALT_SRC_MASK)) {
				nvkm_error(subdev,
					   "failed to restore GPC ALT_SRC (0x%08x != 0x%08x)\n",
					   rb, clk->boot_alt_src);
				return -EIO;
			}
		}
		nvkm_wr32(device, GP100_TRIM_GPC_NAFLL_SEL,
			  clk->boot_nafll_sel);
		rb = nvkm_rd32(device, GP100_TRIM_GPC_NAFLL_SEL);
		if (rb & GP100_TRIM_GPC_NAFLL_SEL_EN) {
			nvkm_error(subdev,
				   "failed to restore GPC NAFLL select (0x%08x)\n",
				   rb);
			return -EIO;
		}
		usleep_range(20, 50);
	}

	clk->cur_src = GP100_SRC_NAFLL;
	clk->cur_ddiv = 0;
	clk->cur_gpcpll_coeff = 0;
	WRITE_ONCE(clk->reclocked, false);
	WRITE_ONCE(clk->cur_khz, clk->boot_gpc_khz);
	return 0;
}

static u32
gp100_slave_clk_target_khz(const struct gp100_clk *clk,
			   const struct gp100_slave_clk *s, u32 gpc_khz)
{
	u32 scaled, cap;

	if (!s->enabled || !gpc_khz || gpc_khz <= clk->boot_gpc_khz)
		return s->boot_khz;

	scaled = (u32)div_u64((u64)gpc_khz * s->ratio_pct, 100);
	cap = min(s->max_khz, s->pll.vco1.max_freq);
	if (scaled > cap)
		scaled = cap;
	if (scaled <= s->boot_khz)
		return s->boot_khz;

	return scaled;
}

static int
gp100_slave_clk_park_sppll0_locked(struct gp100_clk *clk,
				   struct gp100_slave_clk *s, u32 ddiv)
{
	struct nvkm_subdev *subdev = &clk->base.subdev;
	struct nvkm_device *device = subdev->device;
	u32 div_val, rb;

	div_val = (s->boot_alt_div & ~GP100_TRIM_GPC_ALT_DIV_MASK) |
		  GP100_TRIM_GPC_ALT_DIV_EN |
		  (ddiv & GP100_TRIM_GPC_ALT_DIV_MASK);
	nvkm_wr32(device, s->alt_div, div_val);
	rb = nvkm_rd32(device, s->alt_div);
	if ((rb & (GP100_TRIM_GPC_ALT_DIV_EN | GP100_TRIM_GPC_ALT_DIV_MASK)) !=
	    (div_val & (GP100_TRIM_GPC_ALT_DIV_EN |
			GP100_TRIM_GPC_ALT_DIV_MASK))) {
		nvkm_error(subdev, "%s ALT_DIV readback mismatch (0x%08x != 0x%08x)\n",
			   s->name, rb, div_val);
		return -EIO;
	}

	if (s->is_sys) {
		u32 src_val = (s->boot_alt_src & ~GP100_TRIM_GPC_ALT_SRC_MASK) |
			      GP100_TRIM_GPC_ALT_SRC_SPPLL0;

		nvkm_wr32(device, s->alt_src, src_val);
		rb = nvkm_rd32(device, s->alt_src);
		if ((rb & GP100_TRIM_GPC_ALT_SRC_MASK) !=
		    GP100_TRIM_GPC_ALT_SRC_SPPLL0) {
			nvkm_error(subdev, "%s ALT_SRC park failed (0x%08x)\n",
				   s->name, rb);
			return -EIO;
		}
	} else {
		u32 vco;

		nvkm_wr32(device, s->alt_src, GP100_TRIM_GPC_ALT_SRC_SPPLL0);
		rb = nvkm_rd32(device, s->alt_src);
		if ((rb & GP100_TRIM_GPC_ALT_SRC_MASK) !=
		    GP100_TRIM_GPC_ALT_SRC_SPPLL0) {
			nvkm_error(subdev, "%s ALT_SRC mismatch (0x%08x)\n",
				   s->name, rb);
			return -EIO;
		}

		vco = nvkm_rd32(device, GP100_TRIM_SYS_SEL_VCO);
		if (vco & GP100_TRIM_SYS_SEL_VCO_XBAR) {
			nvkm_wr32(device, GP100_TRIM_SYS_SEL_VCO,
				  vco & ~GP100_TRIM_SYS_SEL_VCO_XBAR);
			rb = nvkm_rd32(device, GP100_TRIM_SYS_SEL_VCO);
			if (rb & GP100_TRIM_SYS_SEL_VCO_XBAR) {
				nvkm_error(subdev, "%s SEL_VCO park failed (0x%08x)\n",
					   s->name, rb);
				return -EIO;
			}
		}
	}

	usleep_range(20, 50);
	return 0;
}

static int
gp100_slave_mux_switch(struct nvkm_device *device, u32 reg, u32 val)
{
	u32 rb;

	nvkm_wr32(device, reg, val);
	rb = nvkm_rd32(device, reg);
	if ((rb & GP100_SLAVE_NAFLL_MUX_NAFLL) !=
	    (val & GP100_SLAVE_NAFLL_MUX_NAFLL))
		return -EIO;
	usleep_range(20, 40);
	return 0;
}

static int
gp100_slave_clk_enable_main_locked(struct gp100_clk *clk,
				   struct gp100_slave_clk *s)
{
	struct nvkm_subdev *subdev = &clk->base.subdev;
	struct nvkm_device *device = subdev->device;
	u32 rb;

	if (s->is_sys) {
		nvkm_wr32(device, s->alt_src,
			  s->boot_alt_src | GP100_TRIM_SYS_ALT_SRC_MAIN);
		rb = nvkm_rd32(device, s->alt_src);
		if (!(rb & GP100_TRIM_SYS_ALT_SRC_MAIN)) {
			nvkm_error(subdev, "%s main select rejected (0x%08x)\n",
				   s->name, rb);
			return -EIO;
		}
	} else {
		u32 vco = nvkm_rd32(device, GP100_TRIM_SYS_SEL_VCO);

		nvkm_wr32(device, GP100_TRIM_SYS_SEL_VCO,
			  vco | GP100_TRIM_SYS_SEL_VCO_XBAR);
		rb = nvkm_rd32(device, GP100_TRIM_SYS_SEL_VCO);
		if (!(rb & GP100_TRIM_SYS_SEL_VCO_XBAR)) {
			nvkm_error(subdev, "%s SEL_VCO main rejected (0x%08x)\n",
				   s->name, rb);
			return -EIO;
		}
	}

	usleep_range(20, 50);
	return 0;
}

static int
gp100_slave_clk_powerdown_locked(struct gp100_clk *clk,
				 struct gp100_slave_clk *s)
{
	struct nvkm_device *device = clk->base.subdev.device;
	int ret;

	ret = gp100_slave_mux_switch(device, s->nafll_mux, s->boot_mux);
	if (ret)
		return ret;

	nvkm_wr32(device, s->pll_cfg, s->boot_cfg & ~GP100_PLL_CFG_ENABLE);
	(void)nvkm_rd32(device, s->pll_cfg);
	nvkm_wr32(device, s->pll_coeff, s->boot_coeff);
	nvkm_wr32(device, s->pll_cfg, s->boot_cfg);
	(void)nvkm_rd32(device, s->pll_cfg);
	s->cur_coeff = 0;
	return 0;
}

static int
gp100_slave_clk_restore_boot_locked(struct gp100_clk *clk,
				    struct gp100_slave_clk *s)
{
	struct nvkm_device *device = clk->base.subdev.device;
	u32 park_ddiv = 2;
	int ret;

	if (!s->enabled || !s->active)
		return 0;

	(void)gp100_clk_select_sppll0_khz(clk->sppll0_khz,
					  s->boot_khz ? s->boot_khz : clk->sppll0_khz,
					  1, &park_ddiv);
	ret = gp100_slave_clk_park_sppll0_locked(clk, s, park_ddiv);
	if (ret)
		return ret;

	ret = gp100_slave_clk_powerdown_locked(clk, s);
	if (ret)
		return ret;

	ret = gp100_slave_clk_enable_main_locked(clk, s);
	if (ret)
		return ret;

	nvkm_wr32(device, s->alt_div, s->boot_alt_div);
	if (!s->is_sys)
		nvkm_wr32(device, s->alt_src, s->boot_alt_src);
	(void)nvkm_rd32(device, s->alt_div);

	s->active = false;
	s->cur_coeff = 0;
	s->cur_khz = s->boot_khz;
	return 0;
}

static int
gp100_slave_clk_apply_locked(struct gp100_clk *clk, struct gp100_slave_clk *s,
			     u32 gpc_khz)
{
	struct nvkm_subdev *subdev = &clk->base.subdev;
	struct nvkm_device *device = subdev->device;
	u32 target_khz, actual_khz, coeff, park_ddiv = 2;
	u8 m = 0, n = 0, p = 0;
	int ret;

	if (!s->enabled)
		return 0;

	target_khz = gp100_slave_clk_target_khz(clk, s, gpc_khz);
	if (target_khz <= s->boot_khz)
		return gp100_slave_clk_restore_boot_locked(clk, s);

	actual_khz = gp100_pll_calc_mnp(&s->pll, target_khz, &m, &n, &p);
	if (!actual_khz || actual_khz <= s->boot_khz)
		return gp100_slave_clk_restore_boot_locked(clk, s);

	coeff = (s->boot_coeff & ~GP100_PLL_COEFF_MNP_MASK) |
		((u32)p << 16) | ((u32)n << 8) | m;
	if (s->active && s->cur_coeff == coeff)
		return 0;

	(void)gp100_clk_select_sppll0_khz(clk->sppll0_khz,
					  s->boot_khz ? s->boot_khz : clk->sppll0_khz,
					  1, &park_ddiv);
	ret = gp100_slave_clk_park_sppll0_locked(clk, s, park_ddiv);
	if (ret)
		return ret;

	ret = gp100_slave_mux_switch(device, s->nafll_mux,
				     s->boot_mux | GP100_SLAVE_NAFLL_MUX_NAFLL);
	if (ret) {
		nvkm_warn(subdev, "%s NAFLL mux park failed (%d)\n", s->name, ret);
		goto err_restore;
	}

	ret = gp100_pll_lock_offline(device, s->pll_cfg, s->pll_coeff, coeff);
	if (ret) {
		nvkm_warn(subdev, "%s PLL lock failed for N=%u (%d)\n",
			  s->name, n, ret);
		goto err_restore;
	}

	ret = gp100_slave_mux_switch(device, s->nafll_mux,
				     s->boot_mux & ~GP100_SLAVE_NAFLL_MUX_NAFLL);
	if (ret) {
		nvkm_warn(subdev, "%s PLL mux select failed (%d)\n", s->name, ret);
		goto err_restore;
	}

	ret = gp100_slave_clk_enable_main_locked(clk, s);
	if (ret)
		goto err_restore;

	s->active = true;
	s->cur_coeff = coeff;
	s->cur_khz = actual_khz;
	nvkm_debug(subdev, "%s reclock -> PLL M=%u N=%u P=%u (%u kHz)\n",
		   s->name, m, n, p, actual_khz);
	return 0;

err_restore:
	if (!gp100_slave_clk_powerdown_locked(clk, s) &&
	    !gp100_slave_clk_enable_main_locked(clk, s)) {
		nvkm_wr32(device, s->alt_div, s->boot_alt_div);
		if (!s->is_sys)
			nvkm_wr32(device, s->alt_src, s->boot_alt_src);
		s->active = false;
		s->cur_coeff = 0;
		s->cur_khz = s->boot_khz;
	}
	return ret;
}

static bool
gp100_slave_clk_synced(const struct gp100_clk *clk,
		       const struct gp100_slave_clk *s, u32 gpc_khz)
{
	u32 target_khz, actual_khz, coeff;
	u8 m = 0, n = 0, p = 0;

	if (!s->enabled)
		return true;

	target_khz = gp100_slave_clk_target_khz(clk, s, gpc_khz);
	if (target_khz <= s->boot_khz)
		return !s->active;

	actual_khz = gp100_pll_calc_mnp(&s->pll, target_khz, &m, &n, &p);
	if (!actual_khz || actual_khz <= s->boot_khz)
		return !s->active;

	coeff = (s->boot_coeff & ~GP100_PLL_COEFF_MNP_MASK) |
		((u32)p << 16) | ((u32)n << 8) | m;
	return s->active && s->cur_coeff == coeff;
}

static bool
gp100_clk_slaves_synced(const struct gp100_clk *clk, u32 gpc_khz)
{
	return gp100_slave_clk_synced(clk, &clk->xbar, gpc_khz) &&
	       gp100_slave_clk_synced(clk, &clk->sys, gpc_khz);
}

static bool
gp100_clk_sync_slaves_locked(struct gp100_clk *clk, u32 gpc_khz)
{
	int r1 = gp100_slave_clk_apply_locked(clk, &clk->xbar, gpc_khz);
	int r2 = gp100_slave_clk_apply_locked(clk, &clk->sys, gpc_khz);

	return !r1 && !r2;
}

static void
gp100_clk_restore_boot(struct gp100_clk *clk)
{
	struct nvkm_subdev *subdev = &clk->base.subdev;
	struct nvkm_device *device = subdev->device;
	int ret, rx, rs;

	mutex_lock(&clk->lock);
	rx = gp100_slave_clk_restore_boot_locked(clk, &clk->xbar);
	rs = gp100_slave_clk_restore_boot_locked(clk, &clk->sys);
	ret = gp100_clk_restore_boot_locked(clk);
	/*
	 * Lower Vcore only after verifying that gpc2clk, xbar2clk, and sys2clk
	 * have all safely left boost. If any PLL could not be parked, keep
	 * Vcore untouched across clk_fini and volt_fini.
	 */
	if (!rx && !rs &&
	    (!ret || (clk->cur_src == GP100_SRC_SPPLL0 &&
		      clk->boot_gpc_khz && clk->cur_khz <= clk->boot_gpc_khz))) {
		if (device->volt) {
			WRITE_ONCE(device->volt->keep_on_fini, false);
			if (nvkm_volt_can_set(device->volt) && clk->boot_uv)
				(void)nvkm_volt_set_uv(device->volt,
						       clk->boot_uv, -1);
		}
	} else {
		if (device->volt)
			WRITE_ONCE(device->volt->keep_on_fini, true);
		nvkm_error(subdev,
			   "clock restore failed (gpc=%d xbar=%d sys=%d); preserving Vcore for active clock (%u kHz)\n",
			   ret, rx, rs, clk->cur_khz);
	}
	mutex_unlock(&clk->lock);
}

static u32
gp100_clk_lowest_opp_khz(u32 sppll0_khz)
{
	u32 ddiv, lowest = 0;

	if (!sppll0_khz)
		return 0;

	for (ddiv = 0; ddiv <= 62; ddiv++) {
		u32 rate_khz = (sppll0_khz * 2) / (2 + ddiv);

		if (rate_khz < GP100_GPC2CLK_MIN_KHZ)
			break;
		lowest = rate_khz;
	}

	return lowest;
}

static int
gp100_clk_plan_safe_stepdown(struct gp100_clk *clk, u32 req_khz,
			     u32 ceiling_khz, bool has_ceiling, int temp_c,
			     struct gp100_clk_plan *plan)
{
	struct nvkm_device *device = clk->base.subdev.device;
	u32 cur_khz = READ_ONCE(clk->cur_khz);
	u32 max_allowed = clk->sppll0_khz;
	u32 lowest_opp, step_target, ddiv, actual_khz;

	memset(plan, 0, sizeof(*plan));
	plan->temp_c = temp_c;
	plan->need_volt = device->volt && nvkm_volt_can_set(device->volt);
	plan->req_uv = clk->boot_uv;

	if (cur_khz)
		max_allowed = min(max_allowed, cur_khz);
	if (req_khz)
		max_allowed = min(max_allowed, req_khz);
	if (has_ceiling)
		max_allowed = min(max_allowed, ceiling_khz);

	lowest_opp = gp100_clk_lowest_opp_khz(clk->sppll0_khz);
	step_target = lowest_opp ? min(max_allowed, lowest_opp) : max_allowed;

	actual_khz = gp100_clk_select_sppll0_khz(clk->sppll0_khz, step_target,
						 1, &ddiv);
	if (actual_khz) {
		plan->src = GP100_SRC_SPPLL0;
		plan->ddiv = ddiv;
		plan->khz = actual_khz;
		return 0;
	}

	if (clk->boot_gpc_khz && clk->boot_gpc_khz <= max_allowed) {
		plan->src = GP100_SRC_NAFLL;
		plan->khz = clk->boot_gpc_khz;
		return 0;
	}

	return -EINVAL;
}

/* A host PWM write can fail after clock initialization. Check both
 * fresh requests and the periodic guard for an already running clock.
 */
static bool
gp100_clk_therm_fault(struct nvkm_therm *therm, int temp, int limit)
{
	return !therm || temp < 0 || temp >= limit || nvkm_therm_fan_degraded(therm);
}

static int
gp100_clk_plan_gpc_locked(struct gp100_clk *clk, u32 req_khz,
			  struct gp100_clk_plan *plan)
{
	static DEFINE_RATELIMIT_STATE(therm_rs, 5 * HZ, 1);
	static DEFINE_RATELIMIT_STATE(vfe_rs, 5 * HZ, 1);
	static DEFINE_RATELIMIT_STATE(ceil_rs, 5 * HZ, 1);
	struct nvkm_subdev *subdev = &clk->base.subdev;
	struct nvkm_device *device = subdev->device;
	struct nvkm_bios *bios = device->bios;
	u32 ceiling_khz = 0, hw_cap_khz, target_khz, ddiv, actual_khz;
	u32 max_uv = 0, min_uv = 0;
	int temp = 50, cur_uv = -ENODEV;
	bool has_ceiling = false, volt_rw;

	memset(plan, 0, sizeof(*plan));

	if (!clk->gpc_writable || !clk->sppll0_khz || !clk->boot_saved)
		return -EOPNOTSUPP;

	if (gp100_clk_device_lost(&clk->base))
		return -ENODEV;

	if (device->therm)
		temp = nvkm_therm_temp_get(device->therm);

	volt_rw = device->volt && nvkm_volt_can_set(device->volt);
	if (device->volt) {
		cur_uv = nvkm_volt_get(device->volt);
		min_uv = max(device->volt->min_uv, clk->boot_uv);
		max_uv = volt_rw ? nvkm_volt_max_uv(device->volt,
						    temp >= 0 ? temp : 50)
				 : (cur_uv > 0 ? (u32)cur_uv : 0);
	}

	hw_cap_khz = clk->gpcpll_valid
		     ? max(clk->sppll0_khz, clk->gpcpll.vco1.max_freq)
		     : clk->sppll0_khz;

	if (bios && max_uv > 0 && temp >= 0 &&
	    !nvbios_vfe_gpc_max_khz(bios, max_uv, temp, &ceiling_khz)) {
		ceiling_khz = min(ceiling_khz, hw_cap_khz);
		has_ceiling = true;
	}

	if (gp100_clk_therm_fault(device->therm, temp, clk->therm_throttle_c)) {
		if (__ratelimit(&therm_rs))
			nvkm_warn(subdev,
				  "thermal guard (%d C, limit %d C): stepping down GPC clock\n",
				  temp, clk->therm_throttle_c);
		return gp100_clk_plan_safe_stepdown(clk, req_khz, ceiling_khz,
						    has_ceiling,
						    temp >= 0 ? temp : 50, plan);
	}

	if (!has_ceiling) {
		if (__ratelimit(&vfe_rs))
			nvkm_warn(subdev,
				  "live VFE ceiling unavailable (uv=%d, temp=%d C): stepping down GPC clock\n",
				  cur_uv, temp);
		return gp100_clk_plan_safe_stepdown(clk, req_khz, 0, false,
						    temp >= 0 ? temp : 50, plan);
	}

	gp100_clk_update_power_cap_locked(clk, GP100_POWER_REQUEST);
	if (clk->pwr_cap_khz)
		ceiling_khz = min(ceiling_khz, clk->pwr_cap_khz);
	if (clk->therm_cap_khz)
		ceiling_khz = min(ceiling_khz, clk->therm_cap_khz);

	target_khz = min(req_khz, ceiling_khz);
	plan->temp_c = temp;
	plan->need_volt = volt_rw;
	plan->req_uv = clk->boot_uv ? clk->boot_uv : min_uv;

	/*
	 * Use GPCPLL for targets above SPPLL0 whenever GPCPLL limits are
	 * parsed and the VBIOS VFE curve supplies a legal voltage <= max_uv.
	 */
	if (clk->gpcpll_valid && target_khz > clk->sppll0_khz) {
		u8 m, n, p;
		u32 pll_khz = gp100_pll_calc_mnp(&clk->gpcpll, target_khz,
						 &m, &n, &p);

		if (pll_khz > clk->sppll0_khz) {
			u32 req_uv = clk->boot_uv;
			int ret;

			if (volt_rw) {
				u32 lo_uv = min(min_uv, max_uv);

				ret = nvbios_vfe_gpc_min_uv(bios, pll_khz, temp,
							    lo_uv, max_uv,
							    &req_uv);
			} else {
				u32 cur_ceil = 0;

				ret = (cur_uv > 0 &&
				       !nvbios_vfe_gpc_max_khz(bios, cur_uv,
							       temp, &cur_ceil) &&
				       pll_khz <= cur_ceil) ? 0 : -ERANGE;
				req_uv = (cur_uv > 0) ? (u32)cur_uv : 0;
			}

			if (!ret) {
				plan->src = GP100_SRC_GPCPLL;
				plan->m = m;
				plan->n = n;
				plan->p = p;
				plan->khz = pll_khz;
				plan->req_uv = max(req_uv, clk->boot_uv);
				return 0;
			}
		}
		target_khz = min(target_khz, clk->sppll0_khz);
	}

	/*
	 * Stay on boot NAFLL whenever boot itself fits within the live
	 * ceiling and the requested target matches boot clock within 25 MHz
	 * (e.g. P8 = 1215 MHz gpc2clk / 607.5 MHz core).
	 */
	if (clk->boot_gpc_khz && clk->boot_gpc_khz <= ceiling_khz &&
	    abs((int)target_khz - (int)clk->boot_gpc_khz) <= 25000) {
		plan->src = GP100_SRC_NAFLL;
		plan->khz = clk->boot_gpc_khz;
		return 0;
	}

	actual_khz = gp100_clk_select_sppll0_khz(clk->sppll0_khz, target_khz,
						 GP100_GPC2CLK_MIN_KHZ, &ddiv);
	if (!actual_khz) {
		actual_khz = gp100_clk_select_sppll0_khz(clk->sppll0_khz,
							 target_khz, 1, &ddiv);
		if (!actual_khz) {
			u32 min_div_khz = (clk->sppll0_khz * 2) / 64;

			if (min_div_khz && min_div_khz <= ceiling_khz) {
				ddiv = 62;
				actual_khz = min_div_khz;
			} else if (clk->boot_gpc_khz &&
				   clk->boot_gpc_khz <= ceiling_khz) {
				plan->src = GP100_SRC_NAFLL;
				plan->khz = clk->boot_gpc_khz;
				return 0;
			}
			if (!actual_khz) {
				if (__ratelimit(&ceil_rs))
					nvkm_warn(subdev,
						  "live GPC ceiling %u kHz below selectable range (min %u kHz)\n",
						  ceiling_khz, min_div_khz);
				return -EINVAL;
			}
		}
	}

	plan->src = GP100_SRC_SPPLL0;
	plan->ddiv = ddiv;
	plan->khz = actual_khz;
	return 0;
}

static int
gp100_clk_apply_gpcpll_locked(struct gp100_clk *clk,
			      const struct gp100_clk_plan *plan)
{
	struct nvkm_subdev *subdev = &clk->base.subdev;
	struct nvkm_device *device = subdev->device;
	u32 coeff = ((u32)plan->p << 16) | ((u32)plan->n << 8) | plan->m;
	u32 park_ddiv = 2, rb;
	int ret;

	if (clk->cur_src == GP100_SRC_GPCPLL &&
	    clk->cur_gpcpll_coeff == coeff)
		return 0;

	/*
	 * Park gpc2clk glitch-free on SPPLL0 ALT (<= boot_gpc_khz) while
	 * GPCPLL is reprogrammed and locked off-line.
	 */
	(void)gp100_clk_select_sppll0_khz(clk->sppll0_khz,
					  clk->boot_gpc_khz
					  ? clk->boot_gpc_khz
					  : clk->sppll0_khz,
					  1, &park_ddiv);
	ret = gp100_clk_park_sppll0_locked(clk, park_ddiv);
	if (ret)
		return ret;

	/* Move GPC_NAFLL_MUX off GPCPLL before disabling/reprogramming it. */
	ret = gp100_gpc_mux_switch(device,
				   clk->boot_gpc_mux | GP100_GPC_NAFLL_MUX_NAFLL);
	if (ret) {
		nvkm_error(subdev, "GPC_NAFLL_MUX park failed (%d)\n", ret);
		clk->cur_src = GP100_SRC_SPPLL0;
		clk->cur_ddiv = park_ddiv;
		WRITE_ONCE(clk->cur_khz, (clk->sppll0_khz * 2) / (2 + park_ddiv));
		return ret;
	}

	ret = gp100_pll_lock_offline(device, GP100_GPCPLL_CFG,
				     GP100_GPCPLL_COEFF, coeff);
	if (ret) {
		nvkm_error(subdev, "GPCPLL lock failed for N=%u (%d)\n",
			   plan->n, ret);
		gp100_gpcpll_powerdown_locked(clk);
		clk->cur_src = GP100_SRC_SPPLL0;
		clk->cur_ddiv = park_ddiv;
		WRITE_ONCE(clk->cur_khz, (clk->sppll0_khz * 2) / (2 + park_ddiv));
		return ret;
	}

	/* Select GPCPLL over NAFLL on the main path, then switch main path on. */
	ret = gp100_gpc_mux_switch(device,
				   clk->boot_gpc_mux & ~GP100_GPC_NAFLL_MUX_NAFLL);
	if (ret) {
		nvkm_error(subdev, "GPC_NAFLL_MUX PLL select failed (%d)\n",
			   ret);
		gp100_gpcpll_powerdown_locked(clk);
		clk->cur_src = GP100_SRC_SPPLL0;
		clk->cur_ddiv = park_ddiv;
		WRITE_ONCE(clk->cur_khz, (clk->sppll0_khz * 2) / (2 + park_ddiv));
		return ret;
	}

	nvkm_wr32(device, GP100_TRIM_GPC_NAFLL_SEL,
		  clk->boot_nafll_sel | GP100_TRIM_GPC_NAFLL_SEL_EN);
	rb = nvkm_rd32(device, GP100_TRIM_GPC_NAFLL_SEL);
	if (!(rb & GP100_TRIM_GPC_NAFLL_SEL_EN)) {
		nvkm_error(subdev, "GPC main path select rejected (0x%08x)\n",
			   rb);
		gp100_gpcpll_powerdown_locked(clk);
		clk->cur_src = GP100_SRC_SPPLL0;
		clk->cur_ddiv = park_ddiv;
		WRITE_ONCE(clk->cur_khz, (clk->sppll0_khz * 2) / (2 + park_ddiv));
		return -EIO;
	}
	usleep_range(20, 50);

	clk->cur_src = GP100_SRC_GPCPLL;
	clk->cur_gpcpll_coeff = coeff;
	WRITE_ONCE(clk->reclocked, true);
	WRITE_ONCE(clk->cur_khz, plan->khz);

	nvkm_debug(subdev,
		   "GPC reclock -> GPCPLL M=%u N=%u P=%u (%u kHz, core %u MHz, %u uV)\n",
		   plan->m, plan->n, plan->p, plan->khz, plan->khz / 2000,
		   plan->req_uv);
	return 0;
}

static int
gp100_clk_apply_plan_locked(struct gp100_clk *clk,
			    const struct gp100_clk_plan *plan,
			    enum gp100_clk_apply_mode mode)
{
	struct nvkm_subdev *subdev = &clk->base.subdev;
	struct nvkm_device *device = subdev->device;
	struct nvkm_bios *bios = device->bios;
	int cur_uv = -ENODEV;
	int ret;

	if (!clk->gpc_writable || !clk->boot_saved)
		return -EOPNOTSUPP;

	if (mode == GP100_APPLY_AUTO && gp100_clk_is_pinned(&clk->base))
		return -EBUSY;

	if (device->volt)
		cur_uv = nvkm_volt_get(device->volt);

	if (mode == GP100_APPLY_GUARD && clk->cur_khz &&
	    plan->khz >= clk->cur_khz &&
	    gp100_clk_slaves_synced(clk, clk->cur_khz) &&
	    (!plan->need_volt || cur_uv <= 0 || plan->req_uv >= (u32)cur_uv))
		return 0;

	/* Fast no-op path when clock, slaves, and voltage already match target. */
	if (plan->src == clk->cur_src &&
	    (plan->src == GP100_SRC_NAFLL ||
	     (plan->src == GP100_SRC_SPPLL0 && plan->ddiv == clk->cur_ddiv) ||
	     (plan->src == GP100_SRC_GPCPLL &&
	      (((u32)plan->p << 16) | ((u32)plan->n << 8) | plan->m) ==
	      clk->cur_gpcpll_coeff)) &&
	    gp100_clk_slaves_synced(clk, plan->khz) &&
	    (!plan->need_volt ||
	     (cur_uv > 0 &&
	      ((plan->req_uv <= clk->boot_uv && (u32)cur_uv <= clk->boot_uv) ||
	       (plan->req_uv > clk->boot_uv && (u32)cur_uv >= plan->req_uv &&
		(u32)cur_uv - plan->req_uv < 25000U)))))
		return 0;

	/*
	 * Strict V/F invariant: raise voltage and verify VFE headroom BEFORE
	 * raising clock frequency.
	 */
	if (plan->need_volt && plan->req_uv &&
	    (cur_uv < 0 || plan->req_uv > (u32)cur_uv)) {
		u32 verified_khz = 0;
		int new_uv;

		ret = nvkm_volt_set_uv(device->volt, plan->req_uv, 1);
		if (ret) {
			nvkm_warn(subdev, "failed to raise Vcore to %u uV (%d)\n",
				  plan->req_uv, ret);
			return ret;
		}

		new_uv = nvkm_volt_get(device->volt);
		if (new_uv <= 0 || !bios ||
		    nvbios_vfe_gpc_max_khz(bios, new_uv, plan->temp_c,
					   &verified_khz) ||
		    verified_khz < plan->khz) {
			nvkm_warn(subdev,
				  "post-raise Vcore %d uV insufficient for %u kHz (VFE max %u kHz)\n",
				  new_uv, plan->khz, verified_khz);
			return -EIO;
		}
		cur_uv = new_uv;
	}

	/* Lower slave clocks before lowering GPC or Vcore. */
	if (plan->khz < clk->cur_khz)
		(void)gp100_clk_sync_slaves_locked(clk, plan->khz);

	if (plan->src == GP100_SRC_NAFLL) {
		ret = gp100_clk_restore_boot_locked(clk);
		if (ret)
			return ret;
		nvkm_debug(subdev, "GPC reclock -> boot NAFLL (%u kHz)\n",
			   plan->khz);
	} else if (plan->src == GP100_SRC_GPCPLL) {
		ret = gp100_clk_apply_gpcpll_locked(clk, plan);
		if (ret)
			return ret;
	} else {
		ret = gp100_clk_park_sppll0_locked(clk, plan->ddiv);
		if (ret)
			return ret;

		if (clk->cur_src == GP100_SRC_GPCPLL)
			gp100_gpcpll_powerdown_locked(clk);

		clk->cur_src = GP100_SRC_SPPLL0;
		clk->cur_ddiv = plan->ddiv;
		WRITE_ONCE(clk->reclocked, true);
		WRITE_ONCE(clk->cur_khz, plan->khz);

		nvkm_debug(subdev,
			   "GPC reclock -> SPPLL0 ddiv=%u (%u kHz, core %u MHz)\n",
			   plan->ddiv, plan->khz, plan->khz / 2000);
	}

	/* Raise slave clocks (or retry stepdown) once GPC is at target. */
	(void)gp100_clk_sync_slaves_locked(clk, clk->cur_khz);

	/*
	 * Strict V/F invariant: lower voltage ONLY AFTER GPC and slave clocks
	 * are down and VFE confirms the new voltage covers the active point.
	 */
	if (plan->need_volt && plan->req_uv && cur_uv > 0 &&
	    plan->req_uv < (u32)cur_uv &&
	    gp100_clk_slaves_synced(clk, clk->cur_khz)) {
		u32 verified_khz = 0;

		if ((plan->req_uv <= clk->boot_uv &&
		     clk->cur_khz <= clk->boot_gpc_khz) ||
		    (bios &&
		     !nvbios_vfe_gpc_max_khz(bios, plan->req_uv, plan->temp_c,
					     &verified_khz) &&
		     verified_khz >= clk->cur_khz))
			(void)nvkm_volt_set_uv(device->volt, plan->req_uv, -1);
	}

	return 0;
}

void
gp100_clk_enforce_guard(struct nvkm_clk *base)
{
	struct gp100_clk *clk = gp100_clk(base);
	struct nvkm_device *device = base->subdev.device;
	struct nvkm_bios *bios = device->bios;
	struct gp100_clk_plan plan;
	u32 cur_khz, ceiling_khz = 0, hw_cap_khz, max_uv = 0;
	int temp = 50, cur_uv = -ENODEV;
	bool need_stepdown = false;

	mutex_lock(&clk->lock);

	if (!clk->gpc_writable || !clk->sppll0_khz || !clk->boot_saved)
		goto out_unlock;

	if (gp100_clk_device_lost(base))
		goto out_unlock;

	gp100_clk_update_power_cap_locked(clk, GP100_POWER_GUARD);

	if (device->therm) {
		temp = nvkm_therm_temp_get(device->therm);
		gp100_clk_update_therm_cap_locked(clk, temp);
	}

	if (!clk->reclocked && !gp100_clk_is_pinned(base))
		goto out_unlock;

	cur_khz = clk->cur_khz;

	if (gp100_clk_therm_fault(device->therm, temp, clk->therm_throttle_c))
		need_stepdown = true;

	if (!need_stepdown && clk->pwr_cap_khz && cur_khz > clk->pwr_cap_khz)
		need_stepdown = true;

	if (!need_stepdown && clk->therm_cap_khz && cur_khz > clk->therm_cap_khz)
		need_stepdown = true;

	if (!need_stepdown) {
		if (device->volt) {
			cur_uv = nvkm_volt_get(device->volt);
			max_uv = nvkm_volt_can_set(device->volt)
				 ? nvkm_volt_max_uv(device->volt, temp)
				 : (cur_uv > 0 ? (u32)cur_uv : 0);
		}
		hw_cap_khz = clk->gpcpll_valid
			     ? max(clk->sppll0_khz, clk->gpcpll.vco1.max_freq)
			     : clk->sppll0_khz;
		if (!bios || cur_uv <= 0 ||
		    (device->volt && nvkm_volt_can_set(device->volt) && !max_uv) ||
		    (max_uv && (u32)cur_uv > max_uv) ||
		    nvbios_vfe_gpc_max_khz(bios, cur_uv, temp, &ceiling_khz)) {
			need_stepdown = true;
		} else {
			ceiling_khz = min(ceiling_khz, hw_cap_khz);
			if (cur_khz > ceiling_khz)
				need_stepdown = true;
		}
	}

	if (need_stepdown) {
		u32 step_req = cur_khz ? cur_khz : clk->sppll0_khz;

		if (clk->pwr_cap_khz)
			step_req = min(step_req, clk->pwr_cap_khz);
		if (clk->therm_cap_khz)
			step_req = min(step_req, clk->therm_cap_khz);
		if (ceiling_khz && ceiling_khz < step_req)
			step_req = ceiling_khz;

		clk->pin_up_khz = 0;
		if (!gp100_clk_plan_gpc_locked(clk, step_req, &plan))
			gp100_clk_apply_plan_locked(clk, &plan,
						    GP100_APPLY_GUARD);
	} else if (gp100_clk_is_pinned(base) && clk->want_khz > cur_khz) {
		/*
		 * Nothing re-requests a pinned clock, so restore it here as
		 * the power and thermal caps recover.
		 */
		u32 up_khz = clk->want_khz;

		if (clk->pwr_cap_khz)
			up_khz = min(up_khz, clk->pwr_cap_khz);
		if (clk->therm_cap_khz)
			up_khz = min(up_khz, clk->therm_cap_khz);
		if (gp100_clk_pin_replan_due(clk, up_khz, temp, max_uv)) {
			int ret = gp100_clk_plan_gpc_locked(clk, up_khz, &plan);

			if (!ret && plan.khz > cur_khz)
				ret = gp100_clk_apply_plan_locked(clk, &plan,
								  GP100_APPLY_MANUAL);
			if (ret)
				clk->pin_up_failed = true;
		}
	}

out_unlock:
	mutex_unlock(&clk->lock);
}

static void
gp100_clk_guard_work(struct work_struct *work)
{
	struct gp100_clk *clk = container_of(work, struct gp100_clk,
					     guard_work.work);

	if (!READ_ONCE(clk->guard_active))
		return;

	gp100_clk_enforce_guard(&clk->base);

	if (READ_ONCE(clk->guard_active))
		schedule_delayed_work(&clk->guard_work,
				      msecs_to_jiffies(GP100_GUARD_POLL_MS));
}

static void
gp100_clk_update_pstates(struct gp100_clk *clk)
{
	struct nvkm_clk *base = &clk->base;
	struct nvkm_bios *bios = base->subdev.device->bios;
	struct nvkm_pstate *pstate;
	struct nvbios_perfE perfE;
	struct nvbios_perfS perfS;
	int idx = 0;

	if (!bios || !clk->hw_max_khz)
		return;

	list_for_each_entry(pstate, &base->states, head) {
		u8 ver, hdr, cnt, len, sver, shdr;
		u32 data, subd, hi;

		data = nvbios_perfEp(bios, idx++, &ver, &hdr, &cnt, &len,
				     &perfE);
		if (!data || ver < 0x50)
			continue;

		sver = ver;
		shdr = hdr;
		subd = nvbios_perfSp(bios, data, 0x00, &sver, &shdr, cnt, len,
				     &perfS);
		if (!subd || !perfS.v50.max)
			continue;

		hi = min(perfS.v50.max, clk->hw_max_khz);
		if (hi > pstate->base.domain[nv_clk_src_gpc])
			pstate->base.domain[nv_clk_src_gpc] = hi;
	}
}

static int
gp100_clk_init(struct nvkm_clk *base)
{
	struct gp100_clk *clk = gp100_clk(base);
	struct nvkm_subdev *subdev = &base->subdev;
	struct nvkm_device *device = subdev->device;
	struct nvkm_bios *bios = device->bios;
	int cur_uv = -ENODEV;
	int temp = 50, tbl_temp;
	s32 tmin_c;
	u32 plm, max_uv = 0;
	bool volt_rw;

	base->astate = base->state_nr ? base->state_nr - 1 : 0;
	base->dstate = 0;
	base->pstate = -1;
	atomic_set(&clk->lost, 0);

	plm = nvkm_rd32(device, GP100_TRIM_GPC_BCAST_PLM);
	clk->gpc_writable = !!(plm & GP100_TRIM_PLM_W_L0);
	clk->sys_writable = !!(nvkm_rd32(device, GP100_TRIM_SYS_PLM) &
			       GP100_TRIM_PLM_W_L0);
	clk->sppll0_khz = gp100_clk_read_sppll0(device);
	gp100_clk_therm_setup(clk);
	clk->base_gpc_khz = gp100_clk_bios_base_khz(base);

	if (!clk->boot_saved) {
		int xbar_khz, sys_khz;

		clk->boot_gpcpll_cfg = nvkm_rd32(device, GP100_GPCPLL_CFG);
		clk->boot_gpcpll_coeff = nvkm_rd32(device, GP100_GPCPLL_COEFF);
		clk->boot_gpc_mux = nvkm_rd32(device, GP100_GPC_NAFLL_MUX);
		clk->boot_nafll_sel = nvkm_rd32(device, GP100_TRIM_GPC_NAFLL_SEL);
		clk->boot_alt_src = nvkm_rd32(device, GP100_TRIM_GPC_ALT_SRC);
		clk->boot_alt_div = nvkm_rd32(device, GP100_TRIM_GPC_ALT_DIV);
		clk->boot_gpc_khz = gp100_clk_read(base, nv_clk_src_gpc);
		clk->cur_src = GP100_SRC_NAFLL;

		clk->xbar.name = "XBAR";
		clk->xbar.pll_cfg = GP100_XBARPLL_CFG;
		clk->xbar.pll_coeff = GP100_XBARPLL_COEFF;
		clk->xbar.nafll_mux = GP100_XBAR_NAFLL_MUX;
		clk->xbar.alt_src = GP100_TRIM_XBAR_ALT_SRC;
		clk->xbar.alt_div = GP100_TRIM_XBAR_ALT_DIV;
		clk->xbar.is_sys = false;
		clk->xbar.boot_cfg = nvkm_rd32(device, GP100_XBARPLL_CFG);
		clk->xbar.boot_coeff = nvkm_rd32(device, GP100_XBARPLL_COEFF);
		clk->xbar.boot_mux = nvkm_rd32(device, GP100_XBAR_NAFLL_MUX);
		clk->xbar.boot_sel_vco = nvkm_rd32(device, GP100_TRIM_SYS_SEL_VCO);
		clk->xbar.boot_alt_src = nvkm_rd32(device, GP100_TRIM_XBAR_ALT_SRC);
		clk->xbar.boot_alt_div = nvkm_rd32(device, GP100_TRIM_XBAR_ALT_DIV);
		xbar_khz = gp100_clk_read(base, nv_clk_src_rop);
		clk->xbar.boot_khz = xbar_khz > 0 ? (u32)xbar_khz : 0;
		clk->xbar.cur_khz = clk->xbar.boot_khz;

		clk->sys.name = "SYS";
		clk->sys.pll_cfg = GP100_SYSPLL_CFG;
		clk->sys.pll_coeff = GP100_SYSPLL_COEFF;
		clk->sys.nafll_mux = GP100_SYS_NAFLL_MUX;
		clk->sys.alt_src = GP100_TRIM_SYS_ALT_SRC;
		clk->sys.alt_div = GP100_TRIM_SYS_ALT_DIV;
		clk->sys.is_sys = true;
		clk->sys.boot_cfg = nvkm_rd32(device, GP100_SYSPLL_CFG);
		clk->sys.boot_coeff = nvkm_rd32(device, GP100_SYSPLL_COEFF);
		clk->sys.boot_mux = nvkm_rd32(device, GP100_SYS_NAFLL_MUX);
		clk->sys.boot_alt_src = nvkm_rd32(device, GP100_TRIM_SYS_ALT_SRC);
		clk->sys.boot_alt_div = nvkm_rd32(device, GP100_TRIM_SYS_ALT_DIV);
		sys_khz = gp100_clk_read(base, nv_clk_src_hubk07);
		clk->sys.boot_khz = sys_khz > 0 ? (u32)sys_khz : 0;
		clk->sys.cur_khz = clk->sys.boot_khz;

		clk->boot_saved = true;
	}
	WRITE_ONCE(clk->cur_khz, clk->boot_gpc_khz);

	if (bios && !nvbios_pll_parse(bios, GP100_GPCPLL_CFG, &clk->gpcpll)) {
		clk->gpcpll_valid = true;
		nvkm_debug(subdev,
			   "GPCPLL: ref=%u kHz VCO=%u..%u kHz M=%u..%u N=%u..%u P=%u..%u\n",
			   clk->gpcpll.refclk,
			   clk->gpcpll.vco1.min_freq, clk->gpcpll.vco1.max_freq,
			   clk->gpcpll.vco1.min_m, clk->gpcpll.vco1.max_m,
			   clk->gpcpll.vco1.min_n, clk->gpcpll.vco1.max_n,
			   clk->gpcpll.min_p, clk->gpcpll.max_p);
	}

	clk->xbar.enabled = false;
	clk->xbar.active = false;
	clk->xbar.cur_coeff = 0;
	clk->xbar.cur_khz = clk->xbar.boot_khz;
	clk->sys.enabled = false;
	clk->sys.active = false;
	clk->sys.cur_coeff = 0;
	clk->sys.cur_khz = clk->sys.boot_khz;
	if (bios && clk->sys_writable && clk->sppll0_khz) {
		u8 xbar_ratio = 0, sys_ratio = 0;
		u32 xbar_max = 0, sys_max = 0;

		gp100_bios_parse_slaves(bios, &xbar_ratio, &xbar_max,
					&sys_ratio, &sys_max);

		if (xbar_ratio && xbar_max && clk->xbar.boot_khz &&
		    (clk->xbar.boot_mux & GP100_SLAVE_NAFLL_MUX_NAFLL) &&
		    (clk->xbar.boot_sel_vco & GP100_TRIM_SYS_SEL_VCO_XBAR) &&
		    !nvbios_pll_parse(bios, GP100_XBARPLL_CFG, &clk->xbar.pll)) {
			clk->xbar.ratio_pct = xbar_ratio;
			clk->xbar.max_khz = xbar_max;
			clk->xbar.enabled = true;
		}

		if (sys_ratio && sys_max && clk->sys.boot_khz &&
		    (clk->sys.boot_mux & GP100_SLAVE_NAFLL_MUX_NAFLL) &&
		    (clk->sys.boot_alt_src & GP100_TRIM_SYS_ALT_SRC_MAIN) &&
		    (clk->sys.boot_alt_src & GP100_TRIM_SYS_ALT_SRC_PLL) &&
		    !nvbios_pll_parse(bios, GP100_SYSPLL_CFG, &clk->sys.pll)) {
			clk->sys.ratio_pct = sys_ratio;
			clk->sys.max_khz = sys_max;
			clk->sys.enabled = true;
		}

		if (clk->xbar.enabled || clk->sys.enabled)
			nvkm_info(subdev,
				  "slave clocks: XBAR %s (ratio=%u%% max=%u MHz), SYS %s (ratio=%u%% max=%u MHz)\n",
				  clk->xbar.enabled ? "enabled" : "disabled",
				  clk->xbar.ratio_pct,
				  clk->xbar.max_khz / 2000,
				  clk->sys.enabled ? "enabled" : "disabled",
				  clk->sys.ratio_pct,
				  clk->sys.max_khz / 2000);
	}

	if (device->therm) {
		int t = nvkm_therm_temp_get(device->therm);

		if (t > 0 && t < 120)
			temp = t;
	}
	base->temp = temp;

	/*
	 * The operating-point table spans the whole VBIOS V/F curve: take its
	 * ceiling at the coolest temperature the curve is defined for, not at
	 * the temperature of this init, so a warm (re)load does not shrink
	 * the table until the next one. The planner applies the live ceiling
	 * (current temperature and voltage headroom) to every request.
	 */
	tbl_temp = temp;
	if (bios && !nvbios_vfe_temp_min_c(bios, &tmin_c) && tmin_c < temp)
		tbl_temp = tmin_c;

	volt_rw = device->volt && nvkm_volt_can_set(device->volt);
	if (device->volt) {
		cur_uv = nvkm_volt_get(device->volt);
		if (cur_uv > 0 && !clk->boot_uv)
			clk->boot_uv = (u32)cur_uv;
		max_uv = volt_rw ? nvkm_volt_max_uv(device->volt, tbl_temp)
				 : (cur_uv > 0 ? (u32)cur_uv : 0);
	}

	if (bios && max_uv > 0 &&
	    !nvbios_vfe_gpc_max_khz(bios, max_uv, tbl_temp,
				    &clk->vfe_max_khz)) {
		clk->hw_max_khz = 0;
		if (clk->gpc_writable && clk->sppll0_khz) {
			u32 sppll_ceil = min(clk->sppll0_khz, clk->vfe_max_khz);
			u32 sppll_max = gp100_clk_select_sppll0_khz(clk->sppll0_khz,
								    sppll_ceil,
								    GP100_GPC2CLK_MIN_KHZ,
								    NULL);
			u32 boot_max = (clk->boot_gpc_khz >= GP100_GPC2CLK_MIN_KHZ &&
					clk->boot_gpc_khz <= clk->vfe_max_khz)
				       ? clk->boot_gpc_khz : 0;
			u32 gpcpll_max = 0;

			if (clk->gpcpll_valid) {
				u32 pll_ceil = min(clk->vfe_max_khz,
						   clk->gpcpll.vco1.max_freq);

				gpcpll_max = gp100_pll_calc_mnp(&clk->gpcpll,
								pll_ceil,
								NULL, NULL,
								NULL);
			}

			clk->hw_max_khz = max3(sppll_max, boot_max, gpcpll_max);
		}

		if (!device->therm || nvkm_therm_fan_degraded(device->therm)) {
			nvkm_warn(subdev,
				  "thermal monitoring or fan control unavailable; keeping boot core clocks\n");
			base->allow_reclock = false;
		} else if (clk->hw_max_khz >= GP100_GPC2CLK_MIN_KHZ) {
			base->allow_reclock = true;
			gp100_clk_init_power_cap(clk);
			clk->therm_cap_khz = clk->hw_max_khz;
			gp100_clk_update_pstates(clk);
		} else {
			clk->hw_max_khz = 0;
			clk->pwr_cap_khz = 0;
			clk->therm_cap_khz = 0;
			base->allow_reclock = false;
		}

		nvkm_info(subdev,
			  "GPC VFE ceiling @ %u uV, %d C (now %d C, therm limit %d C): %u kHz (core %u MHz), SPPLL0=%u kHz, reclock %s (max core %u MHz, base %u MHz, volt %s)\n",
			  max_uv, tbl_temp, temp, clk->therm_throttle_c,
			  clk->vfe_max_khz, clk->vfe_max_khz / 2000,
			  clk->sppll0_khz,
			  base->allow_reclock ? "enabled" : "disabled",
			  clk->hw_max_khz / 2000,
			  gp100_clk_sustained_cap_khz(clk) / 2000,
			  volt_rw ? "rw" : "ro");
		if (base->allow_reclock) {
			if (clk->pwr_sensor_ok)
				nvkm_info(subdev,
					  "power guard: iccsense limit %u mW (crit %u mW)\n",
					  clk->pwr_limit_mw, clk->pwr_crit_mw);
			else
				nvkm_info(subdev,
					  "power guard: no readable power sensor; capping sustained boost > %u s to VBIOS rated boost %u MHz core\n",
					  GP100_PWR_SENSORLESS_BOOST_MS / 1000,
					  gp100_clk_sustained_cap_khz(clk) / 2000);
		}
	} else {
		base->allow_reclock = false;
	}

	if (base->allow_reclock) {
		if (!clk->ustate_initialized) {
			nvkm_clk_ustate_init(base);
			clk->ustate_initialized = true;
		}
		if (device->volt)
			WRITE_ONCE(device->volt->keep_on_fini, false);
		WRITE_ONCE(clk->guard_active, true);
		schedule_delayed_work(&clk->guard_work,
				      msecs_to_jiffies(GP100_GUARD_POLL_MS));
		gp100_devfreq_init(base, &clk->devfreq);
		if (gp100_clk_is_pinned(base))
			nvkm_clk_pwrsrc(device);
	}

	return 0;
}

static void
gp100_clk_fini(struct nvkm_clk *base)
{
	struct gp100_clk *clk = gp100_clk(base);

	gp100_devfreq_fini(base, &clk->devfreq);
	WRITE_ONCE(clk->guard_active, false);
	cancel_delayed_work_sync(&clk->guard_work);
	mutex_lock(&clk->lock);
	clk->boost_accum_ms = 0;
	clk->pwr_sustained_capped = false;
	clk->pwr_cap_khz = clk->hw_max_khz;
	clk->pwr_last_tick = 0;
	mutex_unlock(&clk->lock);
	if (!gp100_clk_device_lost(base))
		gp100_clk_restore_boot(clk);
}

static int
gp100_clk_calc(struct nvkm_clk *base, struct nvkm_cstate *cstate)
{
	struct gp100_clk *clk = gp100_clk(base);
	u32 req_khz = cstate->domain[nv_clk_src_gpc];
	struct gp100_clk_plan plan;
	int ret = 0;

	mutex_lock(&clk->lock);
	clk->staged_valid = false;
	if (req_khz) {
		ret = gp100_clk_plan_gpc_locked(clk, req_khz, &plan);
		if (!ret) {
			clk->staged_req_khz = req_khz;
			clk->staged_valid = true;
		}
	}
	mutex_unlock(&clk->lock);
	return ret;
}

static int
gp100_clk_prog(struct nvkm_clk *base)
{
	struct gp100_clk *clk = gp100_clk(base);
	struct gp100_clk_plan plan;
	u32 req_khz;
	int ret;

	mutex_lock(&clk->lock);
	if (!clk->staged_valid) {
		mutex_unlock(&clk->lock);
		return 0;
	}
	req_khz = clk->staged_req_khz;
	clk->staged_valid = false;
	clk->want_khz = req_khz;

	ret = gp100_clk_plan_gpc_locked(clk, req_khz, &plan);
	if (!ret)
		ret = gp100_clk_apply_plan_locked(clk, &plan,
						  GP100_APPLY_MANUAL);
	mutex_unlock(&clk->lock);
	return ret;
}

static void
gp100_clk_tidy(struct nvkm_clk *base)
{
	struct gp100_clk *clk = gp100_clk(base);

	mutex_lock(&clk->lock);
	clk->staged_valid = false;
	mutex_unlock(&clk->lock);
}

int
gp100_clk_set_gpc_khz(struct nvkm_clk *base, u32 gpc2_khz, u32 *actual_khz)
{
	struct gp100_clk *clk = gp100_clk(base);
	struct gp100_clk_plan plan;
	int ret;

	mutex_lock(&clk->lock);

	if (gp100_clk_is_pinned(base)) {
		mutex_unlock(&clk->lock);
		return -EBUSY;
	}

	clk->want_khz = gpc2_khz;
	ret = gp100_clk_plan_gpc_locked(clk, gpc2_khz, &plan);
	if (!ret)
		ret = gp100_clk_apply_plan_locked(clk, &plan, GP100_APPLY_AUTO);

	mutex_unlock(&clk->lock);

	if (!ret && actual_khz)
		*actual_khz = plan.khz;

	return ret;
}

u32
gp100_clk_boot_gpc_khz(struct nvkm_clk *base)
{
	return gp100_clk(base)->boot_gpc_khz;
}

u32
gp100_clk_base_gpc_khz(struct nvkm_clk *base)
{
	return gp100_clk_sustained_cap_khz(gp100_clk(base));
}

u32
gp100_clk_sppll0_khz(struct nvkm_clk *base)
{
	return gp100_clk(base)->sppll0_khz;
}

u32
gp100_clk_max_gpc_khz(struct nvkm_clk *base)
{
	return gp100_clk(base)->hw_max_khz;
}

u32
gp100_clk_snap_gpcpll_khz(struct nvkm_clk *base, u32 target_khz)
{
	struct gp100_clk *clk = gp100_clk(base);

	if (!clk->gpcpll_valid)
		return 0;

	return gp100_pll_calc_mnp(&clk->gpcpll, target_khz, NULL, NULL, NULL);
}

static void
gp100_clk_busy(struct nvkm_clk *base, bool busy)
{
	struct gp100_clk *clk = gp100_clk(base);
	ktime_t now = ktime_get();
	unsigned long flags;

	spin_lock_irqsave(&clk->busy_lock, flags);
	if (busy) {
		if (!clk->busy_count++)
			clk->busy_since = now;
	} else if (clk->busy_count && !--clk->busy_count) {
		clk->busy_ns += ktime_to_ns(ktime_sub(now, clk->busy_since));
	}
	spin_unlock_irqrestore(&clk->busy_lock, flags);
}

/* Fence-outstanding time since the previous call, in ns. */
u64
gp100_clk_take_busy_ns(struct nvkm_clk *base)
{
	struct gp100_clk *clk = gp100_clk(base);
	ktime_t now = ktime_get();
	unsigned long flags;
	u64 ns;

	spin_lock_irqsave(&clk->busy_lock, flags);
	ns = clk->busy_ns;
	if (clk->busy_count) {
		ns += ktime_to_ns(ktime_sub(now, clk->busy_since));
		clk->busy_since = now;
	}
	clk->busy_ns = 0;
	spin_unlock_irqrestore(&clk->busy_lock, flags);
	return ns;
}

struct gp100_devfreq *
gp100_clk_get_devfreq(struct nvkm_clk *base)
{
	return gp100_clk(base)->devfreq;
}

/*
 * Domain indices follow Pascal VBIOS Clock Table 1.0 (HAL 0x02):
 *   0=gpc2clk, 1=xbar2clk, 2=mclk, 3=sys2clk, 4=hub2clk, 5=nvdclk,
 *   6=pwrclk, 7=dispclk, 8=pciegenclk.
 */
static const struct nvkm_clk_func
gp100_clk = {
	.init = gp100_clk_init,
	.fini = gp100_clk_fini,
	.read = gp100_clk_read,
	.calc = gp100_clk_calc,
	.prog = gp100_clk_prog,
	.tidy = gp100_clk_tidy,
	.busy = gp100_clk_busy,
	.domains = {
		{ nv_clk_src_crystal, 0xff },
		{ nv_clk_src_href, 0xff },
		{ nv_clk_src_gpc, 0x00,
		  NVKM_CLK_DOM_FLAG_CORE | NVKM_CLK_DOM_FLAG_VPSTATE,
		  "core", 2000 },
		{ nv_clk_src_rop, 0x01, NVKM_CLK_DOM_FLAG_CORE, "xbar", 2000 },
		{ nv_clk_src_mem, 0x02, 0, "memory", 1000 },
		{ nv_clk_src_hubk07, 0x03, NVKM_CLK_DOM_FLAG_CORE, "sys", 2000 },
		{ nv_clk_src_max }
	}
};

int
gp100_clk_new(struct nvkm_device *device, enum nvkm_subdev_type type, int inst,
	      struct nvkm_clk **pclk)
{
	struct gp100_clk *clk;

	clk = kzalloc_obj(*clk);
	if (!clk)
		return -ENOMEM;

	mutex_init(&clk->lock);
	spin_lock_init(&clk->busy_lock);
	INIT_DELAYED_WORK(&clk->guard_work, gp100_clk_guard_work);
	*pclk = &clk->base;

	/*
	 * Defer TRIM/SPPLL0 MMIO probing until gp100_clk_init(), after
	 * devinit/PRIVRING initialization has completed.
	 */
	return nvkm_clk_ctor(&gp100_clk, device, type, inst, false, &clk->base);
}
