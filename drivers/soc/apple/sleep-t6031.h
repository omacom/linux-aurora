/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/*
 * Apple T6031 (M3 Max) system suspend-to-RAM provider. Included by sleep.c.
 *
 * Uses the four-bank region model (ps0, ps1, ps-aon, ps-gpu) and T6031
 * commit/wake register sequences. Qualified boards opt in via DT
 * apple,sleep-tested; unqualified boards keep s2idle default.
 */

#include "sleep-t6031-quiesce.h"
#include "sleep-t6031-tables.h"

#define T6031_AMCC_COUNT		8
#define T6031_AMCC_PLANES		4
#define T6031_SLC_PLANES		(T6031_AMCC_COUNT * T6031_AMCC_PLANES)
#define T6031_SLC_MC_OFF		0x1c1c00
#define T6031_SLC_STATUS_MASK		0x3ff0
#define T6031_SLC_STATUS_ON		0x18c0	/* (12 << 9) | (12 << 4) */
#define T6031_DCS_CH_PER_AMCC		4
#define T6031_DCS_CH0_OFF		0x200000
#define T6031_DCS_CH_STRIDE		0x200000
#define T6031_DCS_CH_WAKE_OFF		0x20
#define T6031_DCS_CH_WAKE_VAL		0x070a1100
#define T6031_AMCC_WAY_MASK_VAL		0x00000ff000000000ULL
#define T6031_AMCC_STAGE_CFG_VAL	0x00103fff00000000ULL

#define T6031_CLUSTER_E			0x00
#define T6031_CLUSTER_P0		0x04
#define T6031_CLUSTER_P1		0x08
#define T6031_CLUSTER_COUNT		3

#define T6031_PWRGATE_WAKE0		0x000
#define T6031_PWRGATE_WAKE1		0x040
#define T6031_PWRGATE_CL0		0x100
#define T6031_PWRGATE_CL1		0x108
#define T6031_PWRGATE_CL2		0x110
#define T6031_PWRGATE_ENABLE		BIT(31)

#define T6031_WAKE_MASK			0x0c
#define T6031_WAKE_STATUS		0x30
#define T6031_WAKE_WORDS		9

#define T6031_PTD_READ_OFF		0x00000
#define T6031_PTD_UPDATE_OFF		0x10000
#define T6031_PTD_CTRL_OFF		0x18000
#define T6031_PTD_MIN_SIZE		0x20000
#define T6031_PTD_TGT_READ		0x2000
#define T6031_PTD_ACTUAL		0x2080
#define T6031_PTD_REQ			0x1000
#define T6031_PTD_DVFS0			0x1080
#define T6031_PTD_DVFS1			0x1088
#define T6031_PTD_DVFS2			0x1090
#define T6031_PTD_DVFS3			0x10a0
#define T6031_PTD_DVFS_ZERO		BIT_ULL(61)
#define T6031_PTD_CTRL_SET		0x24c
#define T6031_PTD_CTRL_SET2		0x250
#define T6031_PTD_CTRL_CLR		0x34c
#define T6031_PTD_CTRL_CFG0		0x538
#define T6031_PTD_CTRL_CFG1		0x540

#define T6031_SWEEP_PAIRS		35
#define T6031_SWEEP_STRIDE		0x44

#define T6031_PS_GPU_PERF_CTL		0x10000
#define T6031_PS_GPU_PERF_OFF		0x00030000
#define T6031_PS_GPU_PERF_ON		0x00030001
#define T6031_PS_GPU_AFR_ENTRY		0x1004030f
#define T6031_PS_GPU_AFR_ON		0x0f0000ff
#define T6031_PS_GPU_AFR_AUTO		0x1f0000ff
#define T6031_PS_GPU_GPX_ON		0x1f0000ff
#define T6031_PS_GPU_GFX_OFF		0x0f0003f0

#define T6031_GP_CLK_CTRL		0x00
#define T6031_GP_CLK_START		0x04
#define T6031_GP_CLK_ENABLE		BIT(0)
#define T6031_GP_CLK_OFF		BIT(1)
#define T6031_GP_CLK_OFF2		BIT(2)
#define T6031_GP_CLK_RUN		BIT(5)
#define T6031_GP_CLK_BUSY		BIT(31)
#define T6031_GP_CLK_GO			BIT(31)
#define T6031_GP_AXI_CTRL		0x600
#define T6031_GP_AXI_ENABLE		BIT(16)
#define T6031_GP_PHY_CTRL		0x00
#define T6031_GP_PHY_RUN		0x04
#define T6031_GP_PHY_READY		0x08
#define T6031_GP_PHY_REQ0		BIT(0)
#define T6031_GP_PHY_REQ1		BIT(1)
#define T6031_GP_PHY_ACK0		BIT(2)
#define T6031_GP_PHY_ACK1		BIT(3)
#define T6031_GP_PHY_RESET		BIT(7)
#define T6031_GP_PHY_UP			BIT(9)
#define T6031_GP_PHY_RUN_EN		BIT(0)
#define T6031_GP_PHY_RUN_EN2		BIT(4)
#define T6031_GP_PHY_IP_6C		0x6c
#define T6031_GP_PHY_IP_7C		0x7c
#define T6031_GP_POLL_US		1000
#define T6031_GP_PERST_PORTS		2

#define T6031_CPM_CTL_DEFAULT		0xa800000000000000ULL
#define T6031_RECOMMIT_US		560
#define T6031_LAST_I2C6			0x3f0
#define T6031_SPMI_WAKE_ACK0		BIT(2)
#define T6031_SPMI_A0_WAKE_ACK1		BIT(5)
#define T6031_NCO_COMPATIBLE		"apple,t6031-nco"
#define T6031_NCO_ACTIVE_CHANS		4
#define T6031_NCO_FIRST_OFF		0x4000
#define T6031_NCO_STRIDE		0x4000
#define T6031_MCA_SWITCH_OFF		0x118
#define T6031_PS_ATC1_PCIE		T6031_W(T6031_PS1, 0x4c8)
#define T6031_PS_ATC2_PCIE		T6031_W(T6031_PS1, 0x4d8)

#define T6031_DISPEXT_COUNT		4
#define T6031_DISPEXT_GATE_SLOTS	7
#define T6031_DISPEXT_GATE_BASE		0x0a18
#define T6031_DISPEXT_GATE_STRIDE	0x0380
#define T6031_DISPEXT_SLOT_STRIDE	0x0080
#define T6031_DISPEXT_GATE_BIT		BIT(30)

#define T6031_PERF_BUSY			BIT(31)
#define T6031_PERF_ACTUAL		GENMASK(11, 8)
#define T6031_AON_AP_DEADLINE		0x08
#define T6031_PS_DEV_DISABLE		BIT(10)

#define T6031_DVFM_CMD			0x020
#define T6031_DVFM_CMD_BUSY		BIT_ULL(31)
#define T6031_DVFM_CMD_SET		BIT_ULL(25)
#define T6031_DVFM_CMD_SLEEP		BIT_ULL(23)
#define T6031_DVFM_CTL			0x660
#define T6031_DVFM_CTL_SLEEP		0x500ULL
#define T6031_SPMI_EXTRA_COUNT		7

static struct apple_sleep_smc_policy t6031_smc_policy;

static void t6031_spin_us(u32 us)
{
	u64 ticks = div_u64((u64)us * arch_timer_get_cntfrq(), USEC_PER_SEC);
	u64 end = __arch_counter_get_cntpct() + ticks;

	while (__arch_counter_get_cntpct() < end)
		cpu_relax();
}

/* Power-domain words on PS_AON gating the extra SPMI buses (0 = always-on AOP bus). */
static const u32 t6031_spmi_extra_ps[T6031_SPMI_EXTRA_COUNT] = {
	T6031_W(T6031_PS_AON, 0x0f0), /* ps_nub_spmi2 */
	T6031_W(T6031_PS_AON, 0x0f8), /* ps_nub_spmi3 */
	T6031_W(T6031_PS_AON, 0x100), /* ps_nub_spmi4 */
	T6031_W(T6031_PS_AON, 0x078), /* ps_nub_spmi_a1 */
	T6031_W(T6031_PS_AON, 0x080), /* ps_nub_spmi_a2 */
	0,                            /* aop-spmi0 */
	0,                            /* aop-spmi1 */
};

static const struct {
	u32 sys, fe, cpu;
	u32 ret_ff, ret_mem;
	u32 child[7];
} t6031_dispext_info[T6031_DISPEXT_COUNT] = {
	{
		.sys = T6031_W(T6031_PS1, 0x440),
		.fe = T6031_W(T6031_PS1, 0x4a0),
		.cpu = T6031_W(T6031_PS1, 0x4a8),
		.ret_ff = 0x0ab4, .ret_mem = 0x0ad8,
		.child = {
			T6031_W(T6031_PS1, 0x648), T6031_W(T6031_PS1, 0x640),
			T6031_W(T6031_PS1, 0x590), T6031_W(T6031_PS1, 0x588),
			T6031_W(T6031_PS1, 0x580), T6031_W(T6031_PS1, 0x578),
			T6031_W(T6031_PS1, 0x570),
		},
	},
	{
		.sys = T6031_W(T6031_PS1, 0x470),
		.fe = T6031_W(T6031_PS1, 0x4f0),
		.cpu = T6031_W(T6031_PS1, 0x4f8),
		.ret_ff = 0x0e34, .ret_mem = 0x0e58,
		.child = {
			T6031_W(T6031_PS1, 0x658), T6031_W(T6031_PS1, 0x650),
			T6031_W(T6031_PS1, 0x5f8), T6031_W(T6031_PS1, 0x5f0),
			T6031_W(T6031_PS1, 0x5e8), T6031_W(T6031_PS1, 0x5e0),
			T6031_W(T6031_PS1, 0x5d8),
		},
	},
	{
		.sys = T6031_W(T6031_PS1, 0x478),
		.fe = T6031_W(T6031_PS1, 0x500),
		.cpu = T6031_W(T6031_PS1, 0x508),
		.ret_ff = 0x11b4, .ret_mem = 0x11d8,
		.child = {
			T6031_W(T6031_PS1, 0x668), T6031_W(T6031_PS1, 0x660),
			T6031_W(T6031_PS1, 0x620), T6031_W(T6031_PS1, 0x618),
			T6031_W(T6031_PS1, 0x610), T6031_W(T6031_PS1, 0x608),
			T6031_W(T6031_PS1, 0x600),
		},
	},
	{
		.sys = T6031_W(T6031_PS1, 0x420),
		.fe = T6031_W(T6031_PS1, 0x480),
		.cpu = T6031_W(T6031_PS1, 0x488),
		.ret_ff = 0x1534, .ret_mem = 0x1558,
		.child = {
			T6031_W(T6031_PS1, 0x630), T6031_W(T6031_PS1, 0x628),
			T6031_W(T6031_PS1, 0x530), T6031_W(T6031_PS1, 0x528),
			T6031_W(T6031_PS1, 0x520), T6031_W(T6031_PS1, 0x518),
			T6031_W(T6031_PS1, 0x510),
		},
	},
};

static const u32 t6031_i2c6_regs[] = { 0x38, 0x30, 0x2c };

struct t6031_amcc_way_save {
	u64 mask;
	u64 rule[4];
	u64 rule_mask[4];
};

struct t6031_amcc_stage_save {
	u64 en;
	u64 cfg810;
	u64 cfg858;
	u64 cfg860;
};

struct t6031_dcs0_save {
	u32 en580;
	u32 en584;
	u32 en588;
	u32 flt[ARRAY_SIZE(t6031_dcs0_filters)][5];
};

static struct t6031_sleep {
	void __iomem *spmi1;
	void __iomem *clk_mux;
	void __iomem *b48;
	void __iomem *perf_ring;
	void __iomem *sw0, *sw1;
	void __iomem *perf_r3, *perf_east, *perf_main;
	void __iomem *cpm[T6031_CLUSTER_COUNT];
	void __iomem *dvfm[T6031_CLUSTER_COUNT];
	void __iomem *amcc[T6031_AMCC_COUNT];
	void __iomem *pmp_mbox, *dart_sep, *mtp_dart, *i2c6, *nco;
	void __iomem *ptd_read, *ptd_update, *ptd_ctrl;
	void __iomem *perf_soc, *aon_misc, *aon_gate0, *pmgr54, *pmgr_aux;
	void __iomem *spmi_extra[T6031_SPMI_EXTRA_COUNT];
	void __iomem *aop_gpio, *dart_pmp0, *dart_sio, *dart_aop;
	void __iomem *sio_mbox, *sio_asc;
	u32 sio_mbox_114_saved;
	bool sio_mbox_staged;

	/* GP/GE PCIe host recovery windows and 5 ADT tunable tables */
	void __iomem *gp_axi, *ge_axi, *gp_pll, *gp_clk, *gp_common, *gp_phy, *gp_ip, *gp_rc;
	void __iomem *gp_phy2, *gp_phy3;
	struct apple_tunable *gp_axi_t, *gp_pll_t, *gp_clk_t;
	struct apple_tunable *gp_ip_pll_t, *gp_ip_lanes_t;
	u32 perst_pin[T6031_GP_PERST_PORTS];
	bool perst_valid[T6031_GP_PERST_PORTS];
	void __iomem *qblk[T6031_QBLK_COUNT];
	int gp_park_ret;

	bool pcie_host_owned;
	bool slc_disabled;

	u32 notify_saved[3];
	u32 spmi_extra_saved[T6031_SPMI_EXTRA_COUNT];
	u8 spmi_extra_mask;
	u32 spmi_mask0_saved;
	u32 spmi_a0_masks_saved[3];
	u32 spmi_a1_mask2_saved;
	bool notify_staged;
	u32 wake_saved[T6031_WAKE_WORDS];
	bool wake_masks_staged;
	u32 wake_status[T6031_WAKE_WORDS];

	u8 alarm_compare[4];
	bool alarm_valid;
	bool pmu_wake_pending;

	u32 ptd_ctrl_saved;
	bool ptd_ctrl_staged;

	u32 dart_sep_err_mask_saved, dart_sep_704_saved;
	bool dart_sep_staged;

	u32 macos_on_saved[ARRAY_SIZE(t6031_macos_on_ps)];
	bool macos_on_staged;

	u32 mca_switch_saved[T6030_MCA_SWITCHES];
	bool mca_switch_staged;
	u8 mca_switch_stuck;

	u32 spi2_ps_saved;
	bool spi2_ps_staged;

	u32 i2c6_ps_saved;
	u32 i2c6_regs_saved[ARRAY_SIZE(t6031_i2c6_regs)];
	bool i2c6_ps_staged;
	bool i2c6_saved;

	u32 atc0_saved[4];
	u32 atc0_lowered;

	u32 commit_off_saved[ARRAY_SIZE(t6031_commit_off_ps)];
	DECLARE_BITMAP(commit_off_lowered, ARRAY_SIZE(t6031_commit_off_ps));

	u32 disp_child_saved[ARRAY_SIZE(t6031_disp_children)];
	u64 disp_child_lowered;

	u32 media_ps_saved[3];
	u8 media_ps_lowered;

	u64 cpm_cnt0[T6031_CLUSTER_COUNT];
	u64 cpm_cnt1[T6031_CLUSTER_COUNT];
	u64 cpm_ctl[T6031_CLUSTER_COUNT];
	u64 cpm_b63[T6031_CLUSTER_COUNT][4];
	u64 dvfm_020[T6031_CLUSTER_COUNT];
	u64 dvfm_660[T6031_CLUSTER_COUNT];
	bool dvfm_saved;
	u32 pmgr54_220_saved;
	bool pmgr54_staged;
	u32 b48_saved[ARRAY_SIZE(t6031_b48_groups)][3];
	u32 sw0_saved[T6031_SWEEP_PAIRS];
	u32 sw1_saved[T6031_SWEEP_PAIRS];
	u32 perf_regs_saved[ARRAY_SIZE(t6031_perf_regs)];
	u32 gpu_perf_ctl_saved;
	u32 perf_rings_saved[ARRAY_SIZE(t6031_perf_rings)];
	bool pmgr_state_saved;
	u32 dart_pmp_104_saved, dart_pmp_704_saved;
	bool dart_pmp_staged;
	u32 dart_sio_104_saved, dart_sio_704_saved;
	bool dart_sio_staged;
	u32 dart_aop_104_saved, dart_aop_704_saved;
	bool dart_aop_staged;

	/* Saved active AMCC ways (17 planes), stages (24 planes), and DCS0 */
	struct t6031_amcc_way_save way_save[17];
	struct t6031_amcc_stage_save stage_save[24];
	struct t6031_dcs0_save dcs0_save;
	bool mem_saved;

	bool disp_ext_staged;
	u32 perf_ring_20000_saved;
	u64 ptd_disp_cleared;
	u32 perf_soc_saved;
	u32 perf_dcs_saved;
	bool perf_staged;
	u32 ps_sep_saved;
	bool sep_staged;
} t6031;

static const struct apple_sleep_region_profile t6031_region_profile = {
	.region = t6031_regions,
	.count = ARRAY_SIZE(t6031_regions),
	.power = SLEEP_WORDS(t6031_ps_all),
};

static const u8 t6031_cpu_start_first[] = { 0, 4, 10 };

static bool t6031_sleep_cpu_valid(u64 mpidr)
{
	u64 hw = mpidr & MPIDR_HWID_BITMASK;
	unsigned int cluster = (hw >> 8) & 0xff;
	unsigned int core = hw & 0xff;

	if (cluster >= ARRAY_SIZE(t6031_cpu_start_first))
		return false;
	if ((hw >> 16) != !!cluster)
		return false;
	return core < (cluster ? 6U : 4U);
}

/* Cache maintenance across the 4-bank region state and provider state. */
static void t6031_sleep_clean(struct apple_sleep *s)
{
	struct apple_sleep_region_state *r = s->region;
	unsigned int i, stash_n = mpidr_hash_size();
	size_t pcpu = __per_cpu_end - __per_cpu_start;
	u64 hid4 = t6030_dc_unblock();

	t6030_clean_range((unsigned long)_sdata, (unsigned long)_end);
	for_each_possible_cpu(i)
		t6030_clean_obj(__per_cpu_start + per_cpu_offset(i), pcpu);
	t6030_clean_obj(task_stack_page(current), THREAD_SIZE);
	t6030_clean_obj(current, sizeof(*current));
	t6030_clean_obj(s, sizeof(*s));
	if (r) {
		unsigned int n = s->soc->regions->power.count;

		t6030_clean_obj(r, sizeof(*r));
		t6030_clean_obj(r->saved, n * sizeof(*r->saved));
		t6030_clean_obj(r->woke, n * sizeof(*r->woke));
		t6030_clean_obj(r->done, n * sizeof(*r->done));
		t6030_clean_obj(r->late, n * sizeof(*r->late));
		t6030_clean_obj(r->driver_down, BITS_TO_LONGS(n) * sizeof(*r->driver_down));
		t6030_clean_obj(r->manager_down, BITS_TO_LONGS(n) * sizeof(*r->manager_down));
	}
	if (s->pins_saved && s->npins)
		t6030_clean_obj(s->pins_saved, s->npins * sizeof(*s->pins_saved));
	if (s->pins_skip && s->npins)
		t6030_clean_obj(s->pins_skip,
				BITS_TO_LONGS(s->npins) * sizeof(*s->pins_skip));
	t6030_clean_obj(&t6031, sizeof(t6031));
	if (sleep_save_stash) {
		t6030_clean_obj(sleep_save_stash, stash_n * sizeof(*sleep_save_stash));
		for (i = 0; i < stash_n; i++)
			t6030_clean_obj((void *)READ_ONCE(sleep_save_stash[i]),
					sizeof(struct sleep_stack_data));
	}
	t6030_clean_obj(&sleep_save_stash, sizeof(sleep_save_stash));
	t6030_clean_obj(&mpidr_hash, sizeof(mpidr_hash));
	t6030_clean_obj(s->mbox, sizeof(*s->mbox));
	t6030_clean_all_levels();
	t6030_dc_reblock(hid4);
}

/* SPMI / PMU helpers (USID 0xb, gen-3 controller). */
static int t6031_pmu_xfer(struct apple_sleep *s, u32 mask, u8 opcode, u16 address,
			  const u8 *wr, u8 *rd, unsigned int len)
{
	return t6030_spmi_xfer(s->spmi, s->soc->pmu_usid, mask, opcode, address, wr, rd, len);
}

static void t6031_last_pmu_boot(struct apple_sleep *s)
{
	u32 runtime = readl(s->spmi + SPMI_NOTIFY_ENABLE);
	u8 stage = 0, v = 0, stat[4] = {}, zero[4] = {};

	t6031_pmu_xfer(s, runtime & ~T6030_SPMI_DONE, T6030_SPMI_EXT_READL, 0xf801,
		       NULL, &stage, 1);
	t6031_pmu_xfer(s, runtime & ~T6030_SPMI_DONE, T6030_SPMI_EXT_READL, 0xf803,
		       NULL, &v, 1);
	t6031_pmu_xfer(s, runtime & ~T6030_SPMI_DONE, T6030_SPMI_EXT_READL, 0xf808,
		       NULL, stat, 4);
	t6031_pmu_xfer(s, runtime & ~T6030_SPMI_DONE, T6030_SPMI_EXT_WRITEL, 0xf803,
		       zero, NULL, 1);
	t6031_pmu_xfer(s, runtime & ~T6030_SPMI_DONE, T6030_SPMI_EXT_WRITEL, 0xf808,
		       zero, NULL, 4);
	writel(runtime, s->spmi + SPMI_NOTIFY_ENABLE);
	dev_dbg(s->dev, "T6031: PMU boot 0xf801=%#x 0xf803=%#x 0xf808=%*phN\n",
		stage, v, (int)sizeof(stat), stat);
}

static void t6031_last_pmu_reads(struct apple_sleep *s)
{
	static const struct { u16 reg; u8 len; } reads[] = {
		{ 0xf801, 1 }, { 0xf808, 4 }, { 0xf802, 1 }, { 0xf818, 1 },
		{ 0xf819, 2 }, { 0xf800, 1 }, { 0xf81f, 1 },
	};
	u32 runtime = readl(s->spmi + SPMI_NOTIFY_ENABLE);
	u32 mask = runtime & ~T6030_SPMI_DONE;
	u8 buf[4];
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(reads); i++)
		t6031_pmu_xfer(s, mask, T6030_SPMI_EXT_READL, reads[i].reg, NULL, buf,
			       reads[i].len);
	writel(runtime, s->spmi + SPMI_NOTIFY_ENABLE);
}

static void t6031_alarm_snapshot(struct apple_sleep *s, u32 runtime_mask)
{
	u32 mask = runtime_mask & ~T6030_SPMI_DONE;
	u8 ctl = 0, rmask = 0, ticks[6] = {};
	u32 compare, now;

	t6031.alarm_valid = false;
	if (t6031_pmu_xfer(s, mask, T6030_SPMI_EXT_READL, T6030_RTC_CTL, NULL, &ctl, 1) ||
	    t6031_pmu_xfer(s, mask, T6030_SPMI_EXT_READL, T6030_RTC_MASK, NULL, &rmask, 1) ||
	    t6031_pmu_xfer(s, mask, T6030_SPMI_EXT_READL, T6030_RTC_COMPARE, NULL,
			   t6031.alarm_compare, 4) ||
	    t6031_pmu_xfer(s, mask, T6030_SPMI_EXT_READL, T6030_RTC_COUNTER, NULL, ticks, 6))
		goto out;
	compare = get_unaligned_le32(t6031.alarm_compare);
	now = get_unaligned_le32(ticks + 2);
	t6031.alarm_valid = (ctl & T6030_RTC_CTL_ARMED) && !(rmask & BIT(0)) &&
			    (s32)(compare - now) > 0;
out:
	writel(runtime_mask, s->spmi + SPMI_NOTIFY_ENABLE);
}

static void t6031_last_alarm_disarm(struct apple_sleep *s)
{
	u32 runtime = readl(s->spmi + SPMI_NOTIFY_ENABLE);
	u8 v = 0x01;

	t6031_pmu_xfer(s, runtime & ~T6030_SPMI_DONE, T6030_SPMI_EXT_WRITEL, T6030_RTC_CTL,
		       &v, NULL, 1);
	writel(runtime, s->spmi + SPMI_NOTIFY_ENABLE);
}

/* 3-cluster CPM and DVFM helpers (E, P0, P1). */
static void t6031_cpm_b63(unsigned int c, u16 off, bool on)
{
	u64 v = readq(t6031.cpm[c] + off);

	writeq(on ? v | T6030_CPM_B63 : v & ~T6030_CPM_B63, t6031.cpm[c] + off);
}

static void t6031_cpm_boot_init(void)
{
	unsigned int c, i;

	for (c = 0; c < T6031_CLUSTER_COUNT; c++) {
		if (!t6031.cpm[c])
			return;
	}
	for (c = 0; c < T6031_CLUSTER_COUNT; c++) {
		writeq(0, t6031.cpm[c] + T6030_CPM_CNT0);
		writeq(0, t6031.cpm[c] + T6030_CPM_CNT1);
		writeq(T6031_CPM_CTL_DEFAULT, t6031.cpm[c] + T6030_CPM_CTL);
		t6031_cpm_b63(c, T6030_CPM_B63_0, true);
		t6031_cpm_b63(c, T6030_CPM_B63_1, true);
		t6031_cpm_b63(c, T6030_CPM_B63_2, true);
		t6031_cpm_b63(c, T6030_CPM_B63_3, true);
		writeq(1, t6031.cpm[c] + T6030_CPM_ENA);
		for (i = 0; i < ARRAY_SIZE(t6030_cpm_table); i++)
			writeq(t6030_cpm_table[i],
			       t6031.cpm[c] + T6030_CPM_TABLE + T6030_CPM_TABLE_STRIDE * i);
		for (i = 0; i < ARRAY_SIZE(t6030_cpm_cfg); i++)
			writeq(t6030_cpm_cfg[i], t6031.cpm[c] + T6030_CPM_CFG + 8 * i);
		writeq(T6030_CPM_CFG_ON, t6031.cpm[c] + T6030_CPM_CFG);
	}
}

static void t6031_pwrgate_clusters(struct apple_sleep *s)
{
	writel(readl(s->pwrgate + T6031_PWRGATE_CL0) | T6031_PWRGATE_ENABLE,
	       s->pwrgate + T6031_PWRGATE_CL0);
	writel(readl(s->pwrgate + T6031_PWRGATE_CL1) | T6031_PWRGATE_ENABLE,
	       s->pwrgate + T6031_PWRGATE_CL1);
	writel(readl(s->pwrgate + T6031_PWRGATE_CL2) | T6031_PWRGATE_ENABLE,
	       s->pwrgate + T6031_PWRGATE_CL2);
}

static void t6031_cpm_save(void)
{
	unsigned int c;

	for (c = 0; c < T6031_CLUSTER_COUNT; c++) {
		if (!t6031.cpm[c])
			continue;
		t6031.cpm_cnt0[c] = readq(t6031.cpm[c] + T6030_CPM_CNT0);
		t6031.cpm_cnt1[c] = readq(t6031.cpm[c] + T6030_CPM_CNT1);
		t6031.cpm_ctl[c] = readq(t6031.cpm[c] + T6030_CPM_CTL);
		t6031.cpm_b63[c][0] = readq(t6031.cpm[c] + T6030_CPM_B63_0);
		t6031.cpm_b63[c][1] = readq(t6031.cpm[c] + T6030_CPM_B63_1);
		t6031.cpm_b63[c][2] = readq(t6031.cpm[c] + T6030_CPM_B63_2);
		t6031.cpm_b63[c][3] = readq(t6031.cpm[c] + T6030_CPM_B63_3);
	}
}

static const u64 t6031_dvfm_sleep_cmd[T6031_CLUSTER_COUNT] = {
	0x00c00101ULL, /* E: pstate 1, BIT(23) sleep */
	0x00c00102ULL, /* P0: pstate 2, BIT(23) sleep */
	0x00c04102ULL, /* P1: pstate 2, BIT(23) sleep */
};

static void t6031_dvfm_save_and_drop(void)
{
	static const u64 sleep_ps[T6031_CLUSTER_COUNT] = { 1, 2, 2 };
	unsigned int c;
	u64 v;

	t6031.dvfm_saved = false;
	for (c = 0; c < T6031_CLUSTER_COUNT; c++) {
		if (!t6031.dvfm[c])
			continue;
		t6031.dvfm_020[c] = readq(t6031.dvfm[c] + T6031_DVFM_CMD);
		t6031.dvfm_660[c] = readq(t6031.dvfm[c] + T6031_DVFM_CTL);
	}
	t6031.dvfm_saved = true;
	/* Drop all 3 clusters to sleep P-states (E=1, P0=2, P1=2) while ON. */
	for (c = 0; c < T6031_CLUSTER_COUNT; c++) {
		u64 cmd;

		if (!t6031.dvfm[c])
			continue;
		cmd = (t6031.dvfm_020[c] &
		       ~(0x1fULL | T6031_DVFM_CMD_SLEEP | T6031_DVFM_CMD_BUSY)) |
		      T6031_DVFM_CMD_SET | sleep_ps[c];
		writeq(cmd, t6031.dvfm[c] + T6031_DVFM_CMD);
		readq_poll_timeout_atomic(t6031.dvfm[c] + T6031_DVFM_CMD, v,
					  !(v & T6031_DVFM_CMD_BUSY), 1, 400);
	}
}

static void t6031_cpm_cluster_park(struct apple_sleep *s, unsigned int c)
{
	if (!t6031.cpm[c])
		return;
	if (t6031.dvfm[c])
		writeq(T6031_DVFM_CTL_SLEEP, t6031.dvfm[c] + T6031_DVFM_CTL);
	writeq(0, t6031.cpm[c] + T6030_CPM_CTL);
	writeq(t6031.cpm_b63[c][3] & ~T6030_CPM_B63, t6031.cpm[c] + T6030_CPM_B63_3);
	writeq(t6031.cpm_b63[c][2] & ~T6030_CPM_B63, t6031.cpm[c] + T6030_CPM_B63_2);
	writeq(t6031.cpm_b63[c][0] & ~T6030_CPM_B63, t6031.cpm[c] + T6030_CPM_B63_0);
	writeq(t6031.cpm_b63[c][1] & ~T6030_CPM_B63, t6031.cpm[c] + T6030_CPM_B63_1);
	if (t6031.dvfm[c])
		writeq(t6031_dvfm_sleep_cmd[c], t6031.dvfm[c] + T6031_DVFM_CMD);
	t6031_pwrgate_clusters(s);
}

static void t6031_cpm_entry_p0(struct apple_sleep *s, bool early)
{
	if (!early && (readl(s->cluster + T6031_CLUSTER_E) & 0xf))
		t6031_cpm_cluster_park(s, 0);
	if (t6031.ptd_update)
		writeq(0, t6031.ptd_update + T6031_PTD_REQ);
	t6031_cpm_cluster_park(s, 1);
	if (t6031.ptd_update)
		writeq(0, t6031.ptd_update + T6031_PTD_REQ);
	if (!early && (readl(s->cluster + T6031_CLUSTER_P1) & 0xf))
		t6031_cpm_cluster_park(s, 2);
	if (t6031.dvfm[0] && (readl(s->cluster + T6031_CLUSTER_E) & 0xf))
		writeq(t6031_dvfm_sleep_cmd[0], t6031.dvfm[0] + T6031_DVFM_CMD);
	if (t6031.dvfm[1])
		writeq(t6031_dvfm_sleep_cmd[1], t6031.dvfm[1] + T6031_DVFM_CMD);
}

static void t6031_cpm_wake(void)
{
	static const u64 wake_cmd[T6031_CLUSTER_COUNT] = {
		0x00401101ULL, 0x00404101ULL, 0x00404101ULL,
	};
	unsigned int c, i;

	for (c = 0; c < T6031_CLUSTER_COUNT; c++) {
		u64 ctl;

		if (!t6031.cpm[c])
			continue;
		if (t6031.dvfm_saved && t6031.dvfm[c])
			writeq(T6031_DVFM_CTL_SLEEP, t6031.dvfm[c] + T6031_DVFM_CTL);
		ctl = t6031.cpm_ctl[c] ?: T6031_CPM_CTL_DEFAULT;
		writeq(t6031.cpm_cnt0[c], t6031.cpm[c] + T6030_CPM_CNT0);
		writeq(t6031.cpm_cnt1[c], t6031.cpm[c] + T6030_CPM_CNT1);
		writeq(ctl, t6031.cpm[c] + T6030_CPM_CTL);
		writeq(t6031.cpm_b63[c][0] | T6030_CPM_B63, t6031.cpm[c] + T6030_CPM_B63_0);
		writeq(t6031.cpm_b63[c][1] | T6030_CPM_B63, t6031.cpm[c] + T6030_CPM_B63_1);
		writeq(t6031.cpm_b63[c][2] | T6030_CPM_B63, t6031.cpm[c] + T6030_CPM_B63_2);
		writeq(t6031.cpm_b63[c][3] | T6030_CPM_B63, t6031.cpm[c] + T6030_CPM_B63_3);
		if (t6031.ptd_update) {
			if (c == 1)
				writeq(0x800, t6031.ptd_update + T6031_PTD_REQ);
			else if (c == 2)
				writeq(0x1800, t6031.ptd_update + T6031_PTD_REQ);
		}
		writeq(1, t6031.cpm[c] + T6030_CPM_ENA);
		for (i = 0; i < ARRAY_SIZE(t6030_cpm_table); i++)
			writeq(t6030_cpm_table[i],
			       t6031.cpm[c] + T6030_CPM_TABLE + T6030_CPM_TABLE_STRIDE * i);
		for (i = 0; i < ARRAY_SIZE(t6030_cpm_cfg); i++)
			writeq(t6030_cpm_cfg[i], t6031.cpm[c] + T6030_CPM_CFG + 8 * i);
		writeq(T6030_CPM_CFG_ON, t6031.cpm[c] + T6030_CPM_CFG);
		if (t6031.dvfm_saved && t6031.dvfm[c]) {
			writeq(t6031.dvfm_660[c], t6031.dvfm[c] + T6031_DVFM_CTL);
			writeq(wake_cmd[c], t6031.dvfm[c] + T6031_DVFM_CMD);
		}
	}
	if (t6031.dvfm_saved) {
		for (c = 0; c < T6031_CLUSTER_COUNT; c++) {
			u64 v;

			if (!t6031.dvfm[c])
				continue;
			writeq((t6031.dvfm_020[c] & ~(T6031_DVFM_CMD_SLEEP | T6031_DVFM_CMD_BUSY)) |
			       T6031_DVFM_CMD_SET, t6031.dvfm[c] + T6031_DVFM_CMD);
			readq_poll_timeout_atomic(t6031.dvfm[c] + T6031_DVFM_CMD, v,
						  !(v & T6031_DVFM_CMD_BUSY), 1, 400);
		}
		t6031.dvfm_saved = false;
	}
}

static void t6031_pwrgate_init(struct apple_sleep *s)
{
	writel(readl(s->pwrgate + T6031_PWRGATE_WAKE0) | T6031_PWRGATE_ENABLE,
	       s->pwrgate + T6031_PWRGATE_WAKE0);
	writel(readl(s->pwrgate + T6031_PWRGATE_WAKE1) | T6031_PWRGATE_ENABLE,
	       s->pwrgate + T6031_PWRGATE_WAKE1);
	readl(s->pwrgate + T6031_PWRGATE_WAKE1);
}

/* 8-AMCC / 32-plane SLC multicast disable/enable (12 cache ways = 0x18c0). */
static void __iomem *t6031_slc_plane(unsigned int p)
{
	void __iomem *amcc = t6031.amcc[p / T6031_AMCC_PLANES];

	return amcc ? amcc + (p % T6031_AMCC_PLANES) * 0x40000 : NULL;
}

static bool t6031_slc_set(bool enable)
{
	unsigned int a, p;
	u32 v, target = enable ? T6031_SLC_STATUS_ON : 0;
	bool ok = true;

	for (a = 0; a < T6031_AMCC_COUNT; a++)
		writel(enable, t6031.amcc[a] + T6031_SLC_MC_OFF);
	/* Complete all 8 multicast writes before polling per-plane status. */
	mb();
	for (p = 0; p < T6031_SLC_PLANES; p++) {
		void __iomem *pl = t6031_slc_plane(p);

		if (enable) {
			if (readl_poll_timeout_atomic(pl + T6030_SLC_PLANE_STATUS, v,
						      (v & T6031_SLC_STATUS_MASK) == target,
						      1, 10000))
				ok = false;
		} else {
			if (readl_poll_timeout_atomic(pl + T6030_SLC_PLANE_STATUS, v,
						      !v, 1, 10000))
				ok = false;
		}
	}
	return ok;
}

static int t6031_slc_off(void)
{
	unsigned int a, p;

	for (a = 0; a < T6031_AMCC_COUNT; a++)
		if (!t6031.amcc[a])
			return -ENODEV;
	t6031.slc_disabled = false;
	for (p = 0; p < T6031_SLC_PLANES; p++)
		if (readl(t6031_slc_plane(p) + T6030_SLC_PLANE_STATUS))
			t6031.slc_disabled = true;
	return t6031_slc_set(false) ? 0 : -ETIMEDOUT;
}

static void t6031_slc_on(struct apple_sleep *s)
{
	if (t6031.slc_disabled) {
		if (!t6031_slc_set(true))
			dev_err(s->dev, "T6031: SLC did not return on wake\n");
		t6031.slc_disabled = false;
	}
}

/* AMCC way/stage/tail + DCS0 filter + 32-channel DCS configuration. */
static void t6031_mem_tail_apply(void)
{
	unsigned int k, a, ch;
	void __iomem *amcc0 = t6031.amcc[0];

	if (!amcc0)
		return;
	writeq(0x10000000ULL, amcc0 + 0x27018);
	writeq(0x100ULL, amcc0 + 0x27008);
	writeq(0x11ULL, amcc0 + 0x27000);
	for (k = 1; k < 16; k++) {
		void __iomem *base = t6031.amcc[k / 4];
		u32 off = 0x27000 + (k % 4) * 0x40000;

		if (!base)
			continue;
		writeq(0x100ULL + 2ULL * k, base + off + 0x8);
		writeq(0x1ULL, base + off);
	}
	for (a = 0; a < T6031_AMCC_COUNT; a++) {
		if (!t6031.amcc[a])
			continue;
		for (ch = 0; ch < T6031_DCS_CH_PER_AMCC; ch++)
			writel(T6031_DCS_CH_WAKE_VAL,
			       t6031.amcc[a] + T6031_DCS_CH0_OFF +
			       ch * T6031_DCS_CH_STRIDE + T6031_DCS_CH_WAKE_OFF);
	}
}

static void t6031_mem_config_apply(void)
{
	void __iomem *dcs0 = t6031.amcc[0] ? t6031.amcc[0] + T6031_DCS_CH0_OFF : NULL;
	unsigned int i;

	for (i = 0; i < T6031_AMCC_COUNT; i++)
		if (!t6031.amcc[i])
			return;
	/* 66 AMCC way-filters (AMCC0..3 P0..3, AMCC4 P0) */
	for (i = 0; i < ARRAY_SIZE(t6031_amcc_ways); i++) {
		const struct t6031_amcc_way *w = &t6031_amcc_ways[i];
		void __iomem *pl = t6031.amcc[w->amcc] + w->plane_off;
		u32 slot_off = 0x10 + 0x10 * w->bit;
		u64 mask = (1ULL << (w->bit + 1)) - 1;

		writeq(w->val, pl + slot_off);
		writeq(T6031_AMCC_WAY_MASK_VAL, pl + slot_off + 0x8);
		writeq(mask, pl);
	}
	/* 24 AMCC stage enables (AMCC0..5 P0..3, bit 0) */
	for (i = 0; i < ARRAY_SIZE(t6031_amcc_stages); i++) {
		const struct t6031_amcc_stage *st = &t6031_amcc_stages[i];
		void __iomem *pl = t6031.amcc[st->amcc] + st->plane_off;

		writeq(st->val, pl + 0x58);
		writeq(T6031_AMCC_STAGE_CFG_VAL, pl + 0x10);
		writeq(T6031_AMCC_WAY_MASK_VAL, pl + 0x60);
		writeq(0x1ULL, pl);
	}
	/* DCS0 filter table + 0x588 tail */
	for (i = 0; i < ARRAY_SIZE(t6031_dcs0_filters); i++) {
		const struct t6031_dcs0_filter *f = &t6031_dcs0_filters[i];

		writel(f->r0, dcs0 + f->off);
		writel(0, dcs0 + f->off + 0x4);
		writel(f->r8, dcs0 + f->off + 0x8);
		writel(0, dcs0 + f->off + 0xc);
		writel(0, dcs0 + f->off + 0x10);
		writel(0x71, dcs0 + 0x580);
		writel((1U << (i + 1)) - 1, dcs0 + 0x584);
	}
	writel(0x100, dcs0 + 0x588);
	writel(0x1, dcs0 + 0x588);
	writel(0x1001, dcs0 + 0x588);
	writel(0x11, dcs0 + 0x588);
	t6031_mem_tail_apply();
}

static void t6031_mem_entry(void)
{
	void __iomem *dcs0 = t6031.amcc[0] ? t6031.amcc[0] + T6031_DCS_CH0_OFF : NULL;
	unsigned int p, b, i;

	if (!dcs0)
		return;
	/* Save & clear 17 AMCC way planes (AMCC0..3 P0..3: 4 ways, AMCC4 P0: 2 ways) */
	for (p = 0; p < 17; p++) {
		unsigned int amcc = p / 4, pl_idx = p % 4;
		unsigned int nbits = (p == 16) ? 2 : 4;
		void __iomem *pl = t6031.amcc[amcc] + 0x24000 + pl_idx * 0x40000;
		struct t6031_amcc_way_save *sv = &t6031.way_save[p];

		sv->mask = readq(pl);
		for (b = 0; b < nbits; b++) {
			sv->rule[b] = readq(pl + 0x10 + 0x10 * b);
			sv->rule_mask[b] = readq(pl + 0x18 + 0x10 * b);
		}
		for (b = 0; b < nbits; b++) {
			void __iomem *way = pl + 0x1000 + 8 * b;

			readq(way);
			writeq(readq(pl) & ~BIT_ULL(b), pl);
			readq(way);
		}
	}
	/* Save & clear 24 AMCC stage planes (AMCC0..5 P0..3, bit 0) */
	for (p = 0; p < 24; p++) {
		unsigned int amcc = p / 4, pl_idx = p % 4;
		void __iomem *pl = t6031.amcc[amcc] + 0x24800 + pl_idx * 0x40000;
		struct t6031_amcc_stage_save *sv = &t6031.stage_save[p];

		sv->en = readq(pl);
		sv->cfg810 = readq(pl + 0x10);
		sv->cfg858 = readq(pl + 0x58);
		sv->cfg860 = readq(pl + 0x60);
		writeq(sv->en & ~BIT_ULL(0), pl);
	}
	/* Save & clear DCS0 0x584 (bits 0..8) and 0x588 (bits 0, 4) */
	t6031.dcs0_save.en580 = readl(dcs0 + 0x580);
	t6031.dcs0_save.en584 = readl(dcs0 + 0x584);
	t6031.dcs0_save.en588 = readl(dcs0 + 0x588);
	for (i = 0; i < ARRAY_SIZE(t6031_dcs0_filters); i++) {
		u32 off = t6031_dcs0_filters[i].off;
		unsigned int w;

		for (w = 0; w < 5; w++)
			t6031.dcs0_save.flt[i][w] = readl(dcs0 + off + 4 * w);
	}
	for (b = 0; b < 9; b++)
		writel(readl(dcs0 + 0x584) & ~BIT(b), dcs0 + 0x584);
	writel(readl(dcs0 + 0x588) & ~BIT(0), dcs0 + 0x588);
	writel(readl(dcs0 + 0x588) & ~BIT(4), dcs0 + 0x588);
	t6031.mem_saved = true;
}

static void t6031_mem_wake(void)
{
	void __iomem *dcs0 = t6031.amcc[0] ? t6031.amcc[0] + T6031_DCS_CH0_OFF : NULL;
	unsigned int p, b, i;

	if (!dcs0 || !t6031.mem_saved)
		return;
	t6031.mem_saved = false;
	for (p = 0; p < 17; p++) {
		unsigned int amcc = p / 4, pl_idx = p % 4;
		unsigned int nbits = (p == 16) ? 2 : 4;
		void __iomem *pl = t6031.amcc[amcc] + 0x24000 + pl_idx * 0x40000;
		const struct t6031_amcc_way_save *sv = &t6031.way_save[p];

		for (b = 0; b < nbits; b++) {
			if (!(sv->mask & BIT_ULL(b)))
				continue;
			writeq(sv->rule[b], pl + 0x10 + 0x10 * b);
			writeq(sv->rule_mask[b], pl + 0x18 + 0x10 * b);
			readq(pl + 0x1000 + 8 * b);
			writeq(readq(pl) | BIT_ULL(b), pl);
		}
	}
	for (p = 0; p < 24; p++) {
		unsigned int amcc = p / 4, pl_idx = p % 4;
		void __iomem *pl = t6031.amcc[amcc] + 0x24800 + pl_idx * 0x40000;
		const struct t6031_amcc_stage_save *sv = &t6031.stage_save[p];

		if (!(sv->en & BIT_ULL(0)))
			continue;
		writeq(sv->cfg858, pl + 0x58);
		writeq(sv->cfg810, pl + 0x10);
		writeq(sv->cfg860, pl + 0x60);
		writeq(readq(pl) | BIT_ULL(0), pl);
	}
	for (i = 0; i < ARRAY_SIZE(t6031_dcs0_filters); i++) {
		u32 off = t6031_dcs0_filters[i].off;
		unsigned int w;

		if (!(t6031.dcs0_save.en584 & BIT(i)))
			continue;
		for (w = 0; w < 5; w++)
			writel(t6031.dcs0_save.flt[i][w], dcs0 + off + 4 * w);
		writel(t6031.dcs0_save.en580, dcs0 + 0x580);
		writel(readl(dcs0 + 0x584) | BIT(i), dcs0 + 0x584);
	}
	if (t6031.dcs0_save.en588 & BIT(0)) {
		writel(readl(dcs0 + 0x588) | 0x100, dcs0 + 0x588);
		writel(readl(dcs0 + 0x588) | 0x1, dcs0 + 0x588);
	}
	if (t6031.dcs0_save.en588 & BIT(4)) {
		writel(readl(dcs0 + 0x588) | 0x1000, dcs0 + 0x588);
		writel(readl(dcs0 + 0x588) | 0x10, dcs0 + 0x588);
	}
	t6031_mem_tail_apply();
}

/* PMGR auxiliary sequences (perf globals, perf rings, bank-48, 35-pair sweep, NCO). */
static void __iomem *t6031_perf_reg_va(const struct t6031_perf_reg *r)
{
	switch (r->bank) {
	case T6031_PERF_R3:
		return t6031.perf_r3 ? t6031.perf_r3 + r->off : NULL;
	case T6031_PERF_EAST:
		return t6031.perf_east ? t6031.perf_east + r->off : NULL;
	default:
		return t6031.perf_main ? t6031.perf_main + r->off : NULL;
	}
}

static void t6031_perf_globals_set(struct apple_sleep *s, bool enable)
{
	void __iomem *gpu = s->region->base[T6031_PS_GPU];
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(t6031_perf_regs); i++) {
		void __iomem *va = t6031_perf_reg_va(&t6031_perf_regs[i]);

		if (va)
			writel(enable ? 1 : 0, va);
	}
	if (gpu)
		writel(enable ? T6031_PS_GPU_PERF_ON : T6031_PS_GPU_PERF_OFF,
		       gpu + T6031_PS_GPU_PERF_CTL);
}

static void t6031_perf_rings_set(struct apple_sleep *s, bool enable)
{
	void __iomem *gpu = s->region->base[T6031_PS_GPU];
	int i;

	if (!enable) {
		for (i = 0; i < ARRAY_SIZE(t6031_perf_rings); i++) {
			const struct t6031_perf_ring *r = &t6031_perf_rings[i];
			void __iomem *base = r->gpu ? gpu : t6031.perf_ring;
			u32 v;

			if (!base)
				continue;
			writel(0, base + r->off);
			if (!r->gpu)
				readl_poll_timeout_atomic(base + r->off + 0x250, v,
							  !(v & BIT(1)), 1, 1000);
		}
	} else {
		for (i = ARRAY_SIZE(t6031_perf_rings) - 1; i >= 0; i--) {
			const struct t6031_perf_ring *r = &t6031_perf_rings[i];
			void __iomem *base = r->gpu ? gpu : t6031.perf_ring;

			if (base)
				writel(1, base + r->off);
		}
	}
}

static void t6031_b48_set(bool enable)
{
	unsigned int i;

	if (!t6031.b48)
		return;
	for (i = 0; i < ARRAY_SIZE(t6031_b48_groups); i++) {
		const struct t6031_b48_group *g = &t6031_b48_groups[i];
		void __iomem *base = t6031.b48 + g->base;

		if (!enable) {
			writel(g->w3 & ~BIT(0), base + 0x300);
			writel(g->w0 & ~BIT(0), base + 0x000);
			writel(g->w2 & ~BIT(0), base + 0x200);
		} else {
			writel(g->w2, base + 0x200);
			writel(g->w0, base + 0x000);
			writel(g->w3, base + 0x300);
		}
	}
}

static void t6031_sweep_pairs_set(u32 val)
{
	unsigned int k;

	if (!t6031.sw0 || !t6031.sw1)
		return;
	for (k = 0; k < T6031_SWEEP_PAIRS; k++) {
		writel(val, t6031.sw0 + k * T6031_SWEEP_STRIDE);
		writel(val, t6031.sw1 + k * T6031_SWEEP_STRIDE);
	}
}

static void t6031_nco_wake(void)
{
	unsigned int ch;

	if (!t6031.nco)
		return;
	for (ch = 0; ch < T6031_NCO_ACTIVE_CHANS; ch++) {
		void __iomem *reg = t6031.nco + T6031_NCO_FIRST_OFF + ch * T6031_NCO_STRIDE;

		writel(0, reg);
		writel(BIT(31), reg);
	}
}

/* 4-bank PMGR power-state helpers. */
static bool t6031_ps_wait_state(void __iomem *reg, u32 actual, bool check_busy)
{
	u32 v;

	return !readl_poll_timeout_atomic(reg, v,
					  FIELD_GET(PS_ACTUAL, v) == actual &&
					  (!check_busy || !(v & PS_BUSY)),
					  1, PS_OFF_TIMEOUT_US);
}

static bool t6031_ps_set_off(struct apple_sleep *s, u32 word, u32 pre, u32 off_val)
{
	void __iomem *r = sleep_region_reg(s, word);
	u32 v = readl(r);

	if (!FIELD_GET(PS_ACTUAL, v) && !FIELD_GET(PS_TARGET, v))
		return true;
	if (pre) {
		writel(pre, r);
		t6031_ps_wait_state(r, 0xf, false);
	}
	writel(off_val, r);
	if (!t6031_ps_wait_state(r, 0, false))
		return false;
	readl_poll_timeout_atomic(r, v, !(v & PS_BUSY), 1, 500);
	return true;
}

static bool t6031_ps_set_on(struct apple_sleep *s, u32 word, u32 active, u32 auto_val)
{
	void __iomem *r = sleep_region_reg(s, word);
	bool ok;

	writel(active, r);
	ok = t6031_ps_wait_state(r, 0xf, true);
	if (ok && auto_val) {
		writel(auto_val, r);
		readl(r);
	}
	return ok;
}

static bool t6031_ps_lower_off_reg(void __iomem *reg)
{
	u32 v = readl(reg);

	if (!FIELD_GET(PS_ACTUAL, v) && !FIELD_GET(PS_TARGET, v))
		return true;
	if ((v & PS_AUTO_ENABLE) && FIELD_GET(PS_ACTUAL, v)) {
		v &= ~(PS_AUTO_ENABLE | PS_FLAGS | PS_BUSY);
		writel(v, reg);
		t6031_ps_wait_state(reg, FIELD_GET(PS_TARGET, v), false);
	}
	writel((v & ~(PS_AUTO_ENABLE | PS_FLAGS | PS_BUSY | PS_TARGET)) | PS_FLAGS, reg);
	return t6031_ps_wait_state(reg, 0, false);
}

static bool t6031_perf_set_hi(void __iomem *reg, u32 hi, u32 lo)
{
	u32 v;

	if (!reg)
		return false;
	v = readl(reg);
	if (!(v & T6031_PERF_BUSY) && FIELD_GET(T6031_PERF_ACTUAL, v) == lo &&
	    ((v >> 12) & 0xfU) == hi)
		return true;
	writel((v & ~(0xf000U | 0xfU)) | ((hi & 0xfU) << 12) | (lo & 0xfU), reg);
	return !readl_poll_timeout_atomic(reg, v,
					  !(v & T6031_PERF_BUSY) &&
					  FIELD_GET(T6031_PERF_ACTUAL, v) == lo,
					  1, 5000);
}

static void t6031_perf_down(void)
{
	if (!t6031.perf_soc)
		return;
	if (!t6031.perf_staged) {
		t6031.perf_soc_saved = readl(t6031.perf_soc + 0x0);
		t6031.perf_dcs_saved = readl(t6031.perf_soc + 0x400);
		t6031.perf_staged = true;
	}
	/* Two-step SOC (4->3) and DCS (8->6) transition before commit. */
	t6031_perf_set_hi(t6031.perf_soc + 0x0, 4, 4);
	t6031_perf_set_hi(t6031.perf_soc + 0x400, 7, 8);
	t6031_perf_set_hi(t6031.perf_soc + 0x0, 3, 3);
	t6031_perf_set_hi(t6031.perf_soc + 0x400, 6, 6);
}

static void t6031_perf_up(void)
{
	u32 soc_hi, soc_lo, dcs_hi, dcs_lo;

	if (!t6031.perf_soc || !t6031.perf_staged)
		return;
	t6031.perf_staged = false;
	soc_hi = (t6031.perf_soc_saved >> 12) & 0xfU;
	soc_lo = t6031.perf_soc_saved & 0xfU;
	dcs_hi = (t6031.perf_dcs_saved >> 12) & 0xfU;
	dcs_lo = t6031.perf_dcs_saved & 0xfU;
	t6031_perf_set_hi(t6031.perf_soc + 0x0, 4, 4);
	if (soc_lo != 4 || soc_hi != 4)
		t6031_perf_set_hi(t6031.perf_soc + 0x0, soc_hi, soc_lo);
	t6031_perf_set_hi(t6031.perf_soc + 0x400, 5, 8);
	if (dcs_lo != 8 || dcs_hi != 5)
		t6031_perf_set_hi(t6031.perf_soc + 0x400, dcs_hi, dcs_lo);
}

static void t6031_disp_children_down(struct apple_sleep *s)
{
	int i;

	t6031.disp_child_lowered = 0;
	for (i = ARRAY_SIZE(t6031_disp_children) - 1; i >= 0; i--) {
		void __iomem *reg = sleep_region_reg(s, t6031_disp_children[i]);
		u32 v = readl(reg);

		if (!FIELD_GET(PS_ACTUAL, v) && !FIELD_GET(PS_TARGET, v))
			continue;
		t6031.disp_child_saved[i] = v;
		t6031.disp_child_lowered |= BIT_ULL(i);
		t6031_ps_lower_off_reg(reg);
	}
}

static u8 t6031_dispext_gate_mask(struct apple_sleep *s, unsigned int idx)
{
	u32 base = T6031_DISPEXT_GATE_BASE + idx * T6031_DISPEXT_GATE_STRIDE;
	unsigned int slot;
	u8 mask = 0;

	for (slot = 0; slot < T6031_DISPEXT_GATE_SLOTS; slot++) {
		if (readl(s->pwrgate + base + slot * T6031_DISPEXT_SLOT_STRIDE) &
		    T6031_DISPEXT_GATE_BIT)
			mask |= BIT(slot);
	}
	return mask;
}

static void t6031_dispext_cycle_one(struct apple_sleep *s, unsigned int idx)
{
	void __iomem *sys = sleep_region_reg(s, t6031_dispext_info[idx].sys);
	void __iomem *fe = sleep_region_reg(s, t6031_dispext_info[idx].fe);
	void __iomem *cpu = sleep_region_reg(s, t6031_dispext_info[idx].cpu);
	unsigned int j;

	/*
	 * Bring SYS -> CPU (RUN=0) -> FE up so children can drain and power-gate,
	 * then run the FE -> retention -> CPU -> SYS teardown sequence.
	 */
	writel(0x0000000f, sys);
	t6031_ps_wait_state(sys, 0xf, true);
	writel(0, s->pwrgate + t6031_dispext_info[idx].ret_ff);
	writel(1, s->pwrgate + t6031_dispext_info[idx].ret_mem);
	writel(0x0f0000ff, cpu);
	t6031_ps_wait_state(cpu, 0xf, true);
	writel(0x0000000f, fe);
	t6031_ps_wait_state(fe, 0xf, true);

	for (j = 0; j < ARRAY_SIZE(t6031_dispext_info[idx].child); j++)
		t6031_ps_lower_off_reg(sleep_region_reg(s, t6031_dispext_info[idx].child[j]));

	writel(0x000003f0, fe);
	t6031_ps_wait_state(fe, 0, true);
	writel(0x0f0000ff, cpu);
	t6031_ps_wait_state(cpu, 0xf, true);
	writel(3, s->pwrgate + t6031_dispext_info[idx].ret_ff);
	writel(0, s->pwrgate + t6031_dispext_info[idx].ret_mem);
	writel(0x0f0003f0, cpu);
	t6031_ps_wait_state(cpu, 0, true);
	writel(0x000003f0, sys);
	t6031_ps_wait_state(sys, 0, true);
}

static void t6031_dispext_quiesce(struct apple_sleep *s)
{
	unsigned int idx;

	t6031_disp_children_down(s);
	for (idx = 0; idx < T6031_DISPEXT_COUNT; idx++) {
		if (t6031_dispext_gate_mask(s, idx) != 0x7f)
			t6031_dispext_cycle_one(s, idx);
	}
}

static void t6031_disp_children_up(struct apple_sleep *s)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(t6031_disp_children); i++) {
		if (!(t6031.disp_child_lowered & BIT_ULL(i)))
			continue;
		sleep_ps_restore(sleep_region_reg(s, t6031_disp_children[i]),
				 t6031.disp_child_saved[i]);
	}
	t6031.disp_child_lowered = 0;
}

static const u32 t6031_media_off_ps[3] = {
	T6031_W(T6031_PS1, 0x490), /* SCODEC_STREAMING */
	T6031_W(T6031_PS1, 0x428), /* SCODEC (notify_pmp=1, PTD 0x1b) */
	T6031_W(T6031_PS1, 0x438), /* PRORES (notify_pmp=1, PTD 0x1c) */
};

static void t6031_media_down(struct apple_sleep *s)
{
	unsigned int i;

	t6031.media_ps_lowered = 0;
	for (i = 0; i < ARRAY_SIZE(t6031_media_off_ps); i++) {
		void __iomem *reg = sleep_region_reg(s, t6031_media_off_ps[i]);
		u32 v = readl(reg);

		if (!FIELD_GET(PS_ACTUAL, v) && !FIELD_GET(PS_TARGET, v))
			continue;
		t6031.media_ps_saved[i] = v;
		t6031.media_ps_lowered |= BIT(i);
		t6031_ps_lower_off_reg(reg);
	}
}

static void t6031_media_up(struct apple_sleep *s)
{
	int i;

	for (i = ARRAY_SIZE(t6031_media_off_ps) - 1; i >= 0; i--) {
		void __iomem *reg;

		if (!(t6031.media_ps_lowered & BIT(i)))
			continue;
		reg = sleep_region_reg(s, t6031_media_off_ps[i]);
		if (FIELD_GET(PS_ACTUAL, readl(reg)) !=
		    FIELD_GET(PS_TARGET, t6031.media_ps_saved[i]))
			sleep_ps_restore(reg, t6031.media_ps_saved[i]);
	}
	t6031.media_ps_lowered = 0;
}

static void t6031_boot_replay_pulse(struct apple_sleep *s, u32 word,
				    const char *name, unsigned int hold_us)
{
	void __iomem *va = sleep_region_reg(s, word);

	if (FIELD_GET(PS_ACTUAL, readl(va)))
		return;
	writel(0xf, va);
	if (!t6030_replay_actual(va, 0xf, 10000))
		dev_warn(s->dev, "T6031 boot replay: %s not on: %#x\n", name, readl(va));
	writel(0x1000000f, va);
	readl(va);
	fsleep(hold_us);
	writel(0x3f0, va);
	if (!t6030_replay_actual(va, 0, 10000))
		dev_warn(s->dev, "T6031 boot replay: %s not off: %#x\n", name, readl(va));
}

static void t6031_boot_replay(struct apple_sleep *s)
{
	void __iomem *dwi = sleep_region_reg(s, T6031_PS_DWI);

	/* DWI boot pulse matching T6030 and macOS 27.2 wake-early. */
	writel(0x340, dwi);
	readl(dwi);
	fsleep(8500);
	writel(0xf, dwi);
	if (!t6030_replay_actual(dwi, 0xf, 10000))
		dev_warn(s->dev, "T6031 boot replay: DWI not on: %#x\n", readl(dwi));
	writel(0x1000000f, dwi);
	readl(dwi);

	t6031_boot_replay_pulse(s, T6031_PS_ATC2_PCIE, "ATC2_PCIE", 15200);
	t6031_boot_replay_pulse(s, T6031_PS_ATC1_PCIE, "ATC1_PCIE", 8400);
}

static void t6031_mca_switch_park(unsigned int i)
{
	void __iomem *reg = t6031.clk_mux + T6031_MCA_SWITCH_OFF + 4 * i;
	void __iomem *ctrl = NULL;
	u32 v = readl(reg), src = FIELD_GET(T6030_MCA_SWITCH_SRC, v), nco = 0;

	t6031.mca_switch_saved[i] = v;
	if (t6031.nco && src >= T6030_MCA_SWITCH_SRC_NCO0 &&
	    src < T6030_MCA_SWITCH_SRC_NCO0 + T6030_NCO_CHANS) {
		ctrl = t6031.nco + (src - T6030_MCA_SWITCH_SRC_NCO0) * T6030_NCO_STRIDE;
		nco = readl(ctrl);
		writel(nco | T6030_NCO_CTRL_EN, ctrl);
	}
	writel(0, reg);
	if (readl_poll_timeout_atomic(reg, v, !(v & T6030_MCA_SWITCH_BUSY), 1,
				      T6030_MCA_SWITCH_POLL_US))
		t6031.mca_switch_stuck++;
	if (ctrl)
		writel(nco, ctrl);
}

static void t6031_mca_switch_restore(struct apple_sleep *s)
{
	unsigned int i;

	if (!t6031.mca_switch_staged)
		return;
	t6031.mca_switch_staged = false;
	for (i = 0; i < T6030_MCA_SWITCHES; i++)
		writel(t6031.mca_switch_saved[i] & ~T6030_MCA_SWITCH_BUSY,
		       t6031.clk_mux + T6031_MCA_SWITCH_OFF + 4 * i);
	if (t6031.mca_switch_stuck)
		dev_warn(s->dev, "T6031: %u MCA clock mux(es) did not park for commit\n",
			 t6031.mca_switch_stuck);
}

static void t6031_boot_auto_probe(struct apple_sleep *s)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(t6031_boot_auto_ps); i++)
		t6030_ps_auto_set(sleep_region_reg(s, t6031_boot_auto_ps[i]));
	{
		void __iomem *nf = sleep_region_reg(s, T6031_PS_AON_NUB_FABRIC);

		writel(0x0f0000ff, nf);
		readl(nf);
		writel(0x1f0000ff, nf);
		readl(nf);
	}
	/* NUB_SRAM needs MIN_STATE=0 + AUTO_ENABLE to idle off across sleep. */
	if (s->ps_aon) {
		void __iomem *r = s->ps_aon + 0x120;
		u32 v = readl(r);

		if (FIELD_GET(PS_ACTUAL, v) &&
		    (!(v & PS_AUTO_ENABLE) || FIELD_GET(GENMASK(19, 16), v))) {
			writel(0x0f0000ff, r);
			readl(r);
			writel(0x1f0000ff, r);
		}
	}
}

/* GP PCIe per-port quiesce, PHY/clock park, and cold wake restore. */
static void t6031_quiesce_run(const struct t6031_quiesce_write *w, unsigned int n)
{
	unsigned int i;

	for (i = 0; i < n; i++) {
		void __iomem *base = t6031.qblk[w[i].blk];

		if (!base)
			continue;
		t6030_delay_us(w[i].delay_us);
		writel(w[i].val, base + w[i].off);
		readl(base + w[i].off);
	}
}

static void t6031_perst_assert(struct apple_sleep *s, unsigned int port, unsigned int delay_us)
{
	void __iomem *pinctrl = t6031.qblk[T6031_QBLK_PINCTRL];

	if (!pinctrl || port >= T6031_GP_PERST_PORTS || !t6031.perst_valid[port] ||
	    !sleep_ps_on(s, T6031_PS_GPIO))
		return;
	t6030_delay_us(delay_us);
	/* Keep PERST# asserted LOW (DATA=0, OUTPUT=1) while quiescing the port. */
	writel(0x76a02, pinctrl + 4 * t6031.perst_pin[port]);
	readl(pinctrl + 4 * t6031.perst_pin[port]);
}

static void t6031_quiesce_post_port(const struct t6031_quiesce_write *w, unsigned int n)
{
	u32 v;

	if (n < 3) {
		t6031_quiesce_run(w, n);
		return;
	}
	t6031_quiesce_run(w, 1);
	if (t6031.gp_axi) {
		v = readl(t6031.gp_axi + T6031_GP_AXI_CTRL);
		writel(v & ~T6031_GP_AXI_ENABLE, t6031.gp_axi + T6031_GP_AXI_CTRL);
		readl(t6031.gp_axi + T6031_GP_AXI_CTRL);
	}
	t6031_quiesce_run(w + 1, n - 2);
	if (t6031.gp_axi) {
		v = readl(t6031.gp_axi + T6031_GP_AXI_CTRL);
		writel(v | T6031_GP_AXI_ENABLE, t6031.gp_axi + T6031_GP_AXI_CTRL);
		readl(t6031.gp_axi + T6031_GP_AXI_CTRL);
	}
	t6031_quiesce_run(w + n - 1, 1);
}

static void t6031_quiesce_pcie_ports(struct apple_sleep *s)
{
	if (!sleep_ps_on(s, T6031_PS_APCIE_PHY_SW))
		return;
	/* Take manual ownership of GP domains before quiescing ports and PHYs. */
	if (!t6031_ps_set_on(s, T6031_PS_APCIE_GP, 0x0000000f, 0) ||
	    !t6031_ps_set_on(s, T6031_PS_APCIE_SYS_GP, 0x0f0000ff, 0) ||
	    !t6031_ps_set_on(s, T6031_PS_APCIE_PHY_SW, 0x0f00000f, 0)) {
		dev_warn(s->dev, "T6031 sleep: GP PCIe power-on for quiesce timed out\n");
		return;
	}
	t6031_quiesce_run(t6031_quiesce_sd_pre, ARRAY_SIZE(t6031_quiesce_sd_pre));
	t6031_perst_assert(s, 1, 2559);
	t6031_quiesce_post_port(t6031_quiesce_sd_post, ARRAY_SIZE(t6031_quiesce_sd_post));
	t6031_quiesce_run(t6031_quiesce_wifi_pre, ARRAY_SIZE(t6031_quiesce_wifi_pre));
	t6031_perst_assert(s, 0, 2438);
	t6031_quiesce_post_port(t6031_quiesce_wifi_post, ARRAY_SIZE(t6031_quiesce_wifi_post));
	if (t6031.gp_phy2 && (readl(t6031.gp_phy2) & 0x60f))
		writel(0x0c000070, t6031.gp_phy2);
	if (t6031.gp_phy3 && (readl(t6031.gp_phy3) & 0x60f))
		writel(0x0c000070, t6031.gp_phy3);
}

static void t6031_gp_phy_park(struct apple_sleep *s)
{
	void __iomem *phy = t6031.gp_phy;
	void __iomem *ip = t6031.gp_ip;
	int ret = 0;
	u32 v;

	t6031.gp_park_ret = -ENODEV;
	if (!phy || !ip || !sleep_ps_on(s, T6031_PS_APCIE_PHY_SW))
		return;

	writel(readl(phy + T6031_GP_PHY_CTRL), phy + T6031_GP_PHY_CTRL);
	writel(readl(ip + T6031_GP_PHY_IP_6C) & ~GENMASK(3, 2), ip + T6031_GP_PHY_IP_6C);
	writel(readl(ip + T6031_GP_PHY_IP_7C) | GENMASK(27, 24), ip + T6031_GP_PHY_IP_7C);
	writel(readl(phy + T6031_GP_PHY_CTRL) | T6031_GP_PHY_RESET, phy + T6031_GP_PHY_CTRL);
	writel(readl(phy + T6031_GP_PHY_CTRL) & ~T6031_GP_PHY_REQ1, phy + T6031_GP_PHY_CTRL);
	ret |= readl_poll_timeout_atomic(phy + T6031_GP_PHY_CTRL, v, !(v & T6031_GP_PHY_ACK1),
					 1, T6031_GP_POLL_US);
	writel(readl(phy + T6031_GP_PHY_CTRL) & ~T6031_GP_PHY_REQ0, phy + T6031_GP_PHY_CTRL);
	ret |= readl_poll_timeout_atomic(phy + T6031_GP_PHY_CTRL, v, !(v & T6031_GP_PHY_ACK0),
					 1, T6031_GP_POLL_US);
	writel(readl(phy + T6031_GP_PHY_CTRL) & ~T6031_GP_PHY_UP, phy + T6031_GP_PHY_CTRL);
	writel(readl(phy + T6031_GP_PHY_RUN) & ~T6031_GP_PHY_RUN_EN2, phy + T6031_GP_PHY_RUN);
	writel(readl(phy + T6031_GP_PHY_RUN) & ~T6031_GP_PHY_RUN_EN, phy + T6031_GP_PHY_RUN);
	t6031.gp_park_ret = ret ? -ETIMEDOUT : 0;
}

static void t6031_gp_clk_off(struct apple_sleep *s)
{
	void __iomem *clk = t6031.gp_clk;
	u32 v;

	if (t6031.gp_park_ret == -ENODEV || !clk || !t6031.gp_axi)
		return;
	writel(readl(t6031.gp_axi + T6031_GP_AXI_CTRL) & ~T6031_GP_AXI_ENABLE,
	       t6031.gp_axi + T6031_GP_AXI_CTRL);
	if (t6031.ge_axi && sleep_ps_on(s, T6031_PS_APCIE_SYS_GE))
		writel(readl(t6031.ge_axi + T6031_GP_AXI_CTRL) & ~T6031_GP_AXI_ENABLE,
		       t6031.ge_axi + T6031_GP_AXI_CTRL);
	writel(readl(clk + T6031_GP_CLK_CTRL) & ~T6031_GP_CLK_RUN, clk + T6031_GP_CLK_CTRL);
	writel(readl(clk + T6031_GP_CLK_CTRL) | T6031_GP_CLK_OFF, clk + T6031_GP_CLK_CTRL);
	if (readl_poll_timeout_atomic(clk + T6031_GP_CLK_CTRL, v, v & T6031_GP_CLK_BUSY,
				      1, T6031_GP_POLL_US))
		t6031.gp_park_ret = -ETIMEDOUT;
	writel(readl(clk + T6031_GP_CLK_CTRL) & ~T6031_GP_CLK_ENABLE, clk + T6031_GP_CLK_CTRL);
	if (readl_poll_timeout_atomic(clk + T6031_GP_CLK_CTRL, v, !(v & T6031_GP_CLK_BUSY),
				      1, T6031_GP_POLL_US))
		t6031.gp_park_ret = -ETIMEDOUT;
	writel(readl(clk + T6031_GP_CLK_CTRL) | T6031_GP_CLK_OFF2, clk + T6031_GP_CLK_CTRL);
}

static bool t6031_gp_poll(struct apple_sleep *s, void __iomem *r, u32 bit, const char *what)
{
	u32 v;

	if (!readl_poll_timeout_atomic(r, v, v != ~0U && (v & bit), 1, T6031_GP_POLL_US))
		return true;
	dev_warn(s->dev, "T6031 wake: GP PCIe %s timed out: %#x\n", what, v);
	return false;
}

static bool t6031_gp_clocks_wake(struct apple_sleep *s)
{
	void __iomem *k = t6031.gp_clk;
	u32 v;

	sleep_tunable_apply_changed(t6031.gp_axi, t6031.gp_axi_t);
	sleep_tunable_apply_changed(t6031.gp_pll, t6031.gp_pll_t);
	sleep_tunable_apply_changed(k, t6031.gp_clk_t);
	writel(readl(k + T6031_GP_CLK_START) | T6031_GP_CLK_GO, k + T6031_GP_CLK_START);
	writel(readl(k + T6031_GP_CLK_CTRL) & ~(T6031_GP_CLK_OFF2 | T6031_GP_CLK_OFF),
	       k + T6031_GP_CLK_CTRL);
	if (readl_poll_timeout_atomic(k + T6031_GP_CLK_CTRL, v, !(v & T6031_GP_CLK_BUSY),
				      1, T6031_GP_POLL_US)) {
		dev_warn(s->dev, "T6031 wake: GP clkgen busy after ungate: %#x\n", v);
		return false;
	}
	writel(readl(k + T6031_GP_CLK_CTRL) | T6031_GP_CLK_ENABLE, k + T6031_GP_CLK_CTRL);
	if (readl_poll_timeout_atomic(k + T6031_GP_CLK_CTRL, v, !(v & T6031_GP_CLK_BUSY),
				      1, T6031_GP_POLL_US)) {
		dev_warn(s->dev, "T6031 wake: GP clkgen busy after enable: %#x\n", v);
		return false;
	}
	writel(readl(k + T6031_GP_CLK_CTRL) | T6031_GP_CLK_RUN, k + T6031_GP_CLK_CTRL);
	return true;
}

static bool t6031_gp_common_wake(struct apple_sleep *s)
{
	void __iomem *ctrl = t6031.gp_phy + T6031_GP_PHY_CTRL;
	void __iomem *run = t6031.gp_phy + T6031_GP_PHY_RUN;
	void __iomem *common = t6031.gp_common;
	void __iomem *rc = t6031.gp_rc;

	writel(0, rc + APCIE_RC_ZERO);
	if (!t6031_gp_poll(s, common, BIT(31), "reference clock"))
		return false;
	writel(readl(ctrl) | T6031_GP_PHY_REQ0, ctrl);
	if (!t6031_gp_poll(s, ctrl, T6031_GP_PHY_ACK0, "CLK0"))
		return false;
	writel(readl(ctrl) | T6031_GP_PHY_REQ1, ctrl);
	if (!t6031_gp_poll(s, ctrl, T6031_GP_PHY_ACK1, "CLK1"))
		return false;
	writel(readl(ctrl) & ~T6031_GP_PHY_RESET, ctrl);

	writel(readl(run) | T6031_GP_PHY_RUN_EN, run);
	sleep_tunable_apply_changed(t6031.gp_ip, t6031.gp_ip_pll_t);
	sleep_tunable_apply_changed(t6031.gp_ip, t6031.gp_ip_lanes_t);
	writel(readl(run) | T6031_GP_PHY_RUN_EN2, run);
	if (!t6031_gp_poll(s, t6031.gp_phy + T6031_GP_PHY_READY, BIT(0), "PHY ready"))
		return false;
	writel(readl(common) | BIT(0), common);
	writel(readl(ctrl) | T6031_GP_PHY_UP, ctrl);

	writel(0x140, rc + APCIE_RC_READY_CFG);
	writel(BIT(0), rc + APCIE_RC_READY_START);
	return t6031_gp_poll(s, rc + APCIE_RC_READY_STAT, BIT(0), "root complex");
}

static void t6031_apcie_wake(struct apple_sleep *s)
{
	static const struct {
		u32 off;
		u32 val;
	} ge_axi_wake[] = {
		{ 0x0000, 0x00000211 }, { 0x000c, 0x00001681 },
		{ 0x0010, 0x00001680 }, { 0x0014, 0x000001e0 },
		{ 0x0018, 0x000001e0 }, { 0x0108, 0x00120031 },
		{ 0x010c, 0x00001681 }, { 0x0110, 0x00001680 },
		{ 0x0114, 0x000001e0 }, { 0x0118, 0x000001e0 },
		{ 0x0200, 0x80000040 }, { 0x0204, 0x8017000a },
		{ 0x0208, 0x8017000a }, { 0x020c, 0x8017000a },
		{ 0x0210, 0x8017000a }, { 0x0240, 0x8000001e },
		{ 0x0244, 0x80180002 }, { 0x0248, 0x80180002 },
		{ 0x024c, 0x80180002 }, { 0x0250, 0x80180002 },
		{ 0x0254, 0x8000002c }, { 0x0600, 0xc0310010 },
		{ 0x0c00, 0x01ffffff }, { 0x4008, 0x00000001 },
	};
	void __iomem *pinctrl = t6031.qblk[T6031_QBLK_PINCTRL];
	bool gpio_on = sleep_ps_on(s, T6031_PS_GPIO);
	unsigned int i;
	bool ps_ok = true, phy_ok, common_ok = false;

	for (i = 0; i < ARRAY_SIZE(t6031_pcie_on_ps); i++) {
		if (!t6031_ps_set_on(s, t6031_pcie_on_ps[i].word,
				     t6031_pcie_on_ps[i].active,
				     t6031_pcie_on_ps[i].auto_val))
			ps_ok = false;
	}

	if (t6031.ge_axi && sleep_ps_on(s, T6031_PS_APCIE_SYS_GE)) {
		for (i = 0; i < ARRAY_SIZE(ge_axi_wake); i++)
			writel(ge_axi_wake[i].val, t6031.ge_axi + ge_axi_wake[i].off);
	}

	/*
	 * Hold PHY_SW low for 10.7 ms, then re-program GP PCIe PERST# pins low
	 * (DATA=0, OUTPUT=1) until pcie-apple deasserts reset-gpios on resume.
	 */
	t6031_ps_set_off(s, T6031_PS_APCIE_PHY_SW, 0, 0x0f000340);
	mdelay(10);
	t6030_delay_us(700);
	if (pinctrl && gpio_on) {
		for (i = 0; i < T6031_GP_PERST_PORTS; i++) {
			void __iomem *pin;

			if (!t6031.perst_valid[i])
				continue;
			pin = pinctrl + 4 * t6031.perst_pin[i];
			readl(pin);
			writel(0x76802, pin);
			writel(0x76a02, pin);
		}
	}
	t6030_delay_us(1600);

	if (s->gp_pcie_undescribed || !t6031.gp_phy || !ps_ok)
		return;
	if (!t6031_gp_clocks_wake(s))
		return;
	phy_ok = t6031_ps_set_on(s, T6031_PS_APCIE_PHY_SW, 0x0f00000f, 0);
	if (phy_ok)
		common_ok = t6031_gp_common_wake(s);
	if (!common_ok)
		return;
	/*
	 * Re-enable AUTO_ENABLE on APCIE_GP once PHY & RC are ready. Keep
	 * APCIE_SYS_GP (apple,no-auto-pm) and APCIE_PHY_SW in manual ON state
	 * so they do not auto-gate before a subsequent sleep cycle.
	 */
	writel(0x1000000f, sleep_region_reg(s, T6031_PS_APCIE_GP));
}

/* DT resource mapping and one-time boot hardware setup. */
static void __iomem *t6031_map_nco(struct apple_sleep *s)
{
	struct device_node *np = of_find_compatible_node(NULL, NULL, T6031_NCO_COMPATIBLE);
	void __iomem *base = NULL;
	struct resource res;

	if (np && of_device_is_available(np) && !of_address_to_resource(np, 0, &res) &&
	    resource_size(&res) >= T6031_NCO_FIRST_OFF + T6031_NCO_ACTIVE_CHANS * T6031_NCO_STRIDE)
		base = t6030_ioremap(s->dev, &res);
	of_node_put(np);
	return base;
}

static void t6031_gp_map(struct apple_sleep *s)
{
	struct device_node *host = of_parse_phandle(s->dev->of_node, "apple,pcie-host", 0);
	struct device_node *pinctrl_np, *port;

	if (!host) {
		s->gp_pcie_undescribed = true;
		return;
	}
	t6031.gp_axi = t6030_map_node_name(s, host, "axi2af");
	t6031.gp_pll = t6030_map_node_name(s, host, "cio3pll");
	t6031.gp_clk = t6030_map_node_name(s, host, "clkgen");
	t6031.gp_common = t6030_map_node_name(s, host, "phy-common");
	t6031.gp_phy = t6030_map_node_name(s, host, "phy-shared");
	t6031.gp_ip = t6030_map_node_name(s, host, "phy-ip");
	t6031.gp_rc = t6030_map_node_name(s, host, "rc");

	/* T6031 has 5 ADT GP tables (no separate phy-block table). */
	t6031.gp_axi_t = apple_sleep_apcie_tunable(s, host, "axi2af", "apple,tunable-axi2af");
	t6031.gp_pll_t = apple_sleep_apcie_tunable(s, host, "cio3pll", "apple,tunable-cio3pll");
	t6031.gp_clk_t = apple_sleep_apcie_tunable(s, host, "clkgen", "apple,tunable-clkgen");
	t6031.gp_ip_pll_t = apple_sleep_apcie_tunable(s, host, "phy-ip",
						      "apple,tunable-phy-ip-pll");
	t6031.gp_ip_lanes_t = apple_sleep_apcie_tunable(s, host, "phy-ip",
							"apple,tunable-phy-ip-auspma");
	if (!t6031.gp_axi_t || !t6031.gp_pll_t || !t6031.gp_clk_t ||
	    !t6031.gp_ip_pll_t || !t6031.gp_ip_lanes_t ||
	    !t6031.gp_axi || !t6031.gp_pll || !t6031.gp_clk ||
	    !t6031.gp_common || !t6031.gp_phy || !t6031.gp_ip || !t6031.gp_rc) {
		dev_warn(s->dev, "T6031: GP PCIe tunables/windows incomplete, deep sleep becomes s2idle\n");
		s->gp_pcie_undescribed = true;
	}

	t6031.qblk[T6031_QBLK_PCIE_PORT0] = t6030_map_node_name(s, host, "port0");
	t6031.qblk[T6031_QBLK_PCIE_PORT1] = t6030_map_node_name(s, host, "port1");
	t6031.qblk[T6031_QBLK_PCIE_PHY0] = t6030_map_node_name(s, host, "phy0");
	t6031.qblk[T6031_QBLK_PCIE_PHY1] = t6030_map_node_name(s, host, "phy1");
	t6031.gp_phy2 = t6030_map_node_name(s, host, "phy2");
	t6031.gp_phy3 = t6030_map_node_name(s, host, "phy3");
	t6031.qblk[T6031_QBLK_PCIE_INTR0] = t6030_map_node_name(s, s->dev->of_node, "pcie-intr0");
	t6031.qblk[T6031_QBLK_PCIE_INTR1] = t6030_map_node_name(s, s->dev->of_node, "pcie-intr1");

	pinctrl_np = of_parse_phandle(s->dev->of_node, "apple,pinctrl", 0);
	for_each_child_of_node(host, port) {
		struct of_phandle_args args;
		unsigned int slot;
		u32 reg0;

		if (of_property_read_u32_index(port, "reg", 0, &reg0))
			continue;
		slot = (reg0 >> 11) & 0x1f;
		if (slot >= T6031_GP_PERST_PORTS)
			continue;
		if (!of_parse_phandle_with_args(port, "reset-gpios", "#gpio-cells", 0, &args)) {
			if (pinctrl_np && args.np == pinctrl_np && args.args_count >= 1) {
				t6031.perst_pin[slot] = args.args[0];
				t6031.perst_valid[slot] = true;
			}
			of_node_put(args.np);
		}
	}
	of_node_put(pinctrl_np);
	of_node_put(host);
}

static void t6031_pmgr_aux_init(void)
{
	if (t6031.pmgr_aux) {
		writel(0x00ffffff, t6031.pmgr_aux + 0x64);
		writel(0x00ffffff, t6031.pmgr_aux + 0x68);
	}
	if (t6031.aon_gate0 && readl(t6031.aon_gate0) != 0x30001) {
		u32 off;

		for (off = 0x100; off <= 0x450; off += 0x10)
			writel(1, t6031.aon_gate0 + off);
		for (off = 0x460; off <= 0x520; off += 0x10)
			writel(((off - 0x460) / 0x10) & 1 ? 1 : 3, t6031.aon_gate0 + off);
		writel(0x30001, t6031.aon_gate0);
	}
}

static int t6031_sleep_map_regs(struct apple_sleep *s)
{
	static const struct {
		const char *name;
		size_t offset;
	} regs[] = {
		{ "commit", offsetof(struct apple_sleep, commit) },
		{ "cpu-start", offsetof(struct apple_sleep, cpu_start) },
		{ "pwrgate", offsetof(struct apple_sleep, pwrgate) },
		{ "cluster", offsetof(struct apple_sleep, cluster) },
		{ "wdt", offsetof(struct apple_sleep, wdt) },
		{ "spmi", offsetof(struct apple_sleep, spmi) },
		{ "spmi-a0", offsetof(struct apple_sleep, spmi_a0) },
		{ "ptd", offsetof(struct apple_sleep, ptd) },
		{ "wake", offsetof(struct apple_sleep, wake) },
	};
	struct device_node *np = s->dev->of_node;
	struct resource res;
	u32 v[6];
	unsigned int i;
	char name[12];
	int idx, ret;

	memset(&t6031, 0, sizeof(t6031));
	for (i = 0; i < ARRAY_SIZE(regs); i++) {
		void __iomem **field = (void __iomem **)((u8 *)s + regs[i].offset);

		*field = apple_sleep_map(s->dev, regs[i].name);
		if (IS_ERR(*field))
			return dev_err_probe(s->dev, PTR_ERR(*field), "no %s registers\n",
					     regs[i].name);
	}
	ret = sleep_region_map(s);
	if (ret)
		return ret;
	s->ps = s->region->base[T6031_PS0];
	s->ps_aon = s->region->base[T6031_PS_AON];

	idx = of_property_match_string(np, "reg-names", "ptd");
	if (idx < 0 || of_address_to_resource(np, idx, &res) ||
	    resource_size(&res) < T6031_PTD_MIN_SIZE)
		return dev_err_probe(s->dev, -EINVAL, "PTD window too small\n");
	t6031.ptd_read = s->ptd + T6031_PTD_READ_OFF;
	t6031.ptd_update = s->ptd + T6031_PTD_UPDATE_OFF;
	t6031.ptd_ctrl = s->ptd + T6031_PTD_CTRL_OFF;

	if (of_property_read_u32_array(np, "apple,smc-sleep-policy", v, ARRAY_SIZE(v)))
		return dev_err_probe(s->dev, -ENODATA, "no apple,smc-sleep-policy in DT\n");
	t6031_smc_policy = (struct apple_sleep_smc_policy) {
		.pmvc = v[0], .warn_to_pmvc_us = v[1], .pmvc_to_slpa_us = v[2],
		.slpa_to_idle_us = v[3], .idle_to_timer_us = v[4], .waka_to_pmvc_us = v[5],
	};

	t6031.spmi1 = t6030_map_node_name(s, np, "spmi1");
	t6031.clk_mux = t6030_map_node_name(s, np, "clk-mux");
	t6031.b48 = t6030_map_node_name(s, np, "pmgr-b48");
	t6031.perf_ring = t6030_map_node_name(s, np, "pmgr-ring");
	t6031.sw0 = t6030_map_node_name(s, np, "pmgr-sw0");
	t6031.sw1 = t6030_map_node_name(s, np, "pmgr-sw1");
	t6031.perf_r3 = t6030_map_node_name(s, np, "pmgr-r3-perf");
	t6031.perf_east = t6030_map_node_name(s, np, "pmgr-east");
	t6031.perf_main = t6030_map_node_name(s, np, "pmgr-perf");
	t6031.cpm[0] = t6030_map_node_name(s, np, "cpm-e");
	t6031.cpm[1] = t6030_map_node_name(s, np, "cpm-p0");
	t6031.cpm[2] = t6030_map_node_name(s, np, "cpm-p1");
	t6031.pmp_mbox = t6030_map_node_name(s, np, "pmp-mbox");
	for (i = 0; i < T6031_AMCC_COUNT; i++) {
		snprintf(name, sizeof(name), "amcc%u", i);
		t6031.amcc[i] = t6030_map_node_name(s, np, name);
		if (!t6031.amcc[i])
			return dev_err_probe(s->dev, -ENOMEM, "cannot map %s\n", name);
	}
	if (!t6031.clk_mux || !t6031.b48 || !t6031.perf_ring || !t6031.sw0 || !t6031.sw1 ||
	    !t6031.cpm[0] || !t6031.cpm[1] || !t6031.cpm[2])
		return dev_err_probe(s->dev, -ENOMEM, "missing T6031 commit reg blocks\n");

	t6031_gp_map(s);
	t6031.nco = t6031_map_nco(s);
	t6031.dart_sep = t6030_map_phandle(s, "apple,sep-dart", 0);
	t6031.mtp_dart = t6030_map_phandle(s, "apple,mtp-dart", 0);
	t6031.i2c6 = t6030_map_phandle(s, "apple,i2c6", 0);
	t6031.perf_soc = t6030_map_node_name(s, np, "perf-soc");
	t6031.aon_misc = t6030_map_node_name(s, np, "aon-misc");
	t6031.aon_gate0 = t6030_map_node_name(s, np, "aon-gate0");
	t6031.pmgr54 = s->region->base[T6031_PS_GPU] + 0xc000;
	for (i = 0; i < T6031_CLUSTER_COUNT; i++)
		t6031.dvfm[i] = t6030_map_phandle(s, "apple,dvfms", i);
	for (i = 0; i < T6031_SPMI_EXTRA_COUNT; i++)
		t6031.spmi_extra[i] = t6030_map_phandle(s, "apple,spmi-extra", i);
	t6031.aop_gpio = t6030_map_phandle(s, "apple,aop-pinctrl", 0);
	t6031.dart_pmp0 = t6030_map_phandle(s, "apple,pmp-dart", 0);
	t6031.dart_sio = t6030_map_phandle(s, "apple,sio-dart", 0);
	t6031.dart_aop = t6030_map_phandle(s, "apple,aop-dart", 0);
	t6031.ge_axi = t6030_map_node_name(s, np, "ge-axi");
	t6031.sio_mbox = t6030_map_phandle(s, "apple,sio-mbox", 0);
	t6031.sio_asc = t6030_map_phandle(s, "apple,sio", 0);
	t6031.qblk[T6031_QBLK_PINCTRL] = t6030_map_phandle(s, "apple,pinctrl", 0);
	t6031.qblk[T6031_QBLK_PCIE_DART0] = t6030_map_phandle(s, "apple,pcie-darts", 0);
	t6031.qblk[T6031_QBLK_PCIE_DART1] = t6030_map_phandle(s, "apple,pcie-darts", 1);

	{
		u64 hid4;

		preempt_disable();
		hid4 = t6030_dc_unblock();
		t6030_clean_range((unsigned long)t8142_el1_wfi_stub,
				  (unsigned long)t8142_el1_wfi_stub_end);
		t6030_dc_reblock(hid4);
		preempt_enable();
	}

	ret = apple_sleep_read_wake_sources(s);
	if (ret)
		return ret;

	/* Initialize PMGR aux sleep mask, AON gate table, and residency counter. */
	t6031.pmgr_aux = t6030_map_node_name(s, np, "pmgr-aux");
	t6031_pmgr_aux_init();
	for (i = 0; i < 6; i++) {
		u32 cv = readl(s->cluster + 4 * i);

		if (cv & BIT(5))
			writel(cv, s->cluster + 4 * i);
	}
	t6031_pwrgate_init(s);
	t6031_cpm_boot_init();
	t6031_boot_replay(s);
	t6031_boot_auto_probe(s);
	t6031_mem_config_apply();
	t6031_last_pmu_boot(s);
	return 0;
}

/* Entry & commit callbacks. */
static void t6031_sleep_failed(const char *what)
{
	panic("T6031 sleep: %s failed, not committing", what);
}

static void t6031_sleep_check_stops(void)
{
	struct apple_sleep_coproc *c = apple_sleep_coprocs_stop_failed();

	if (!c)
		return;
	sleep_note_at(apple_sleep, 4, min(-c->stop_ret, 0xff));
	panic("T6031 sleep: %s's stop failed (%d), not committing", dev_name(c->dev), c->stop_ret);
}

/*
 * The ANE can drop its last SYS reference in PM_SUSPEND_PREPARE. On
 * J516c both levels reached zero with BUSY still set (0x0f000b00), then
 * the next power-up stalled at 0x0f000b4f. ANE_SYS uses manual power.
 * Wait for a completed switch without trying to reset the shared domain.
 */
static bool t6031_ane_settled(u32 v)
{
	u32 levels = v & (PS_ACTUAL | PS_TARGET);

	if (v & (PS_BUSY | PS_UNLATCH | PS_RESET | PS_DEV_DISABLE | PS_AUTO_ENABLE))
		return false;
	return !levels || levels == (PS_ACTUAL | PS_TARGET);
}

static int t6031_ane_check(struct apple_sleep *s, bool final)
{
	void __iomem *sys = sleep_region_reg(s, T6031_PS_ANE_SYS);
	u32 v;
	int ret;

	/* Both the real and dry entry paths can safely sample this word. */
	if (final)
		ret = readl_poll_timeout_atomic(sys, v, t6031_ane_settled(v), 1,
						PS_OFF_TIMEOUT_US);
	else
		ret = readl_poll_timeout(sys, v, t6031_ane_settled(v), 10, PS_OFF_TIMEOUT_US);
	if (ret && s->dev)
		dev_err(s->dev, "T6031: ANE_SYS unsettled before %s (%#x)\n",
			final ? "commit" : "device suspend", v);
	return ret;
}

static int t6031_sleep_begin(struct apple_sleep *s)
{
	int ret = t6031_ane_check(s, false);

	if (ret)
		return ret;
	s->region->attempt_active = true;
	if (s->gp_pcie_undescribed) {
		dev_err(s->dev, "T6031 sleep: refusing deep sleep without GP PCIe tunables\n");
		return -EBUSY;
	}
	t6031.pcie_host_owned = t6030_pcie_darts_host_owned(s);
	if (!t6031.pcie_host_owned)
		return -EBUSY;
	return 0;
}

static int t6031_sleep_display_off(struct apple_sleep *s)
{
	unsigned int i, bad = 0;

	t6031.macos_on_staged = true;
	for (i = 0; i < ARRAY_SIZE(t6031_macos_on_ps); i++) {
		const struct t6031_ps_wake_pair *p = &t6031_macos_on_ps[i];

		t6031.macos_on_saved[i] = readl(sleep_region_reg(s, p->word));
		if (!t6031_ps_set_on(s, p->word, p->active, p->auto_val))
			bad++;
	}
	if (bad)
		dev_warn(s->dev, "T6031 display off: %u/%zu staged ON words failed\n",
			 bad, ARRAY_SIZE(t6031_macos_on_ps));
	s->regs_staged = true;
	return 0;
}

static void t6031_sleep_before_enclave(struct apple_sleep *s)
{
	void __iomem *d = t6031.dart_sep;

	if (!d)
		return;
	t6031.dart_sep_err_mask_saved = readl(d + T6030_DART_ERROR_MASK);
	t6031.dart_sep_704_saved = readl(d + T6030_DART_704);
	t6031.dart_sep_staged = true;
	writel(0xffffffff, d + T6030_DART_ERROR_MASK);
	readl(d + T6030_DART_ERROR_MASK);
	readl(d + T6030_DART_ERROR);
	writel(T6030_DART_SEP_ERROR_CLEAR, d + T6030_DART_ERROR);
	readl(d + T6030_DART_ERROR);
	writel(0xffffffff, d + T6030_DART_704);
	readl(d + T6030_DART_704);
}

static int t6031_sleep_final_check(struct apple_sleep *s)
{
	int ret;

	if (!t6031.pcie_host_owned)
		return -EBUSY;
	if (!s->smc.held || !s->smc.saved_ops || !s->smc.saved_ops->check)
		return -EBUSY;
	/* genpd may have switched SYS during device suspend. */
	ret = t6031_ane_check(s, true);
	if (ret)
		return ret;
	return s->smc.saved_ops->check(s->smc.data);
}

static void t6031_wake_masks_set(struct apple_sleep *s)
{
	u32 val[T6031_WAKE_WORDS];
	unsigned int i;

	if (t6031.wake_masks_staged)
		return;
	for (i = 0; i < T6031_WAKE_WORDS; i++) {
		t6031.wake_saved[i] = readl(s->wake + T6031_WAKE_MASK + 4 * i);
		val[i] = U32_MAX;
	}
	for (i = 0; i < s->wake_enable_count; i++) {
		u32 src = s->wake_enable[i];

		if (src < T6031_WAKE_WORDS * 32)
			val[src / 32] &= ~BIT(src % 32);
	}
	if (s->soc->wake_last_word)
		val[T6031_WAKE_WORDS - 1] &= s->soc->wake_last_word;
	if (readl(s->wake + 0x0))
		writel(0, s->wake + 0x0);
	t6031.wake_masks_staged = true;
	for (i = 0; i < T6031_WAKE_WORDS; i++) {
		if (i < ARRAY_SIZE(s->wake_armed))
			s->wake_armed[i] = ~val[i];
		writel(val[i], s->wake + T6031_WAKE_MASK + 4 * i);
	}
}

static void t6031_wake_masks_restore(struct apple_sleep *s)
{
	unsigned int i;

	if (!t6031.wake_masks_staged)
		return;
	for (i = 0; i < T6031_WAKE_WORDS; i++)
		writel(t6031.wake_saved[i], s->wake + T6031_WAKE_MASK + 4 * i);
	t6031.wake_masks_staged = false;
}

static void t6031_sleep_prepare_regs(struct apple_sleep *s)
{
	u32 v;

	/* Re-assert AUTO_ENABLE on core ON domains in case pmgr-pwrstate cleared it. */
	t6031_boot_auto_probe(s);
	/*
	 * Lower display child power-state words, clear display/media PTD votes
	 * while PMP is still running, lower SCODEC/PRORES, and drop DISP_INT and
	 * DISP_EXT clusters.
	 */
	t6031_dispext_quiesce(s);
	t6031.ptd_disp_cleared = 0;
	if (t6031.ptd_read && t6031.ptd_update) {
		u64 mask = GENMASK_ULL(23, 16) | GENMASK_ULL(29, 27);
		u64 req = readq(t6031.ptd_read + T6031_PTD_TGT_READ);
		u64 ack;

		t6031.ptd_disp_cleared = req & mask;
		if (t6031.ptd_disp_cleared) {
			writeq(req & ~mask, t6031.ptd_update + T6031_PTD_REQ);
			readq_poll_timeout_atomic(t6031.ptd_read + T6031_PTD_ACTUAL,
						  ack, !(ack & mask),
						  100, T6030_PTD_ACK_US);
		}
	}
	t6031_media_down(s);
	writel(0x20, s->cluster + 0x10);
	readl_poll_timeout_atomic(s->cluster + 0x10, v, !(v & BIT(4)), 1, 5000);
	t6031.perf_ring_20000_saved = readl(t6031.perf_ring + 0x20000);
	writel(0x00, t6031.perf_ring + 0x20000);
	readl_poll_timeout_atomic(t6031.perf_ring + 0x20250, v, !(v & BIT(1)), 1, 2000);
	writel(0x00, s->cluster + 0x14);
	readl_poll_timeout_atomic(s->cluster + 0x14, v, !(v & BIT(4)), 1, 5000);
	t6031.disp_ext_staged = true;

	t6031_quiesce_pcie_ports(s);
	if (t6031.ptd_ctrl) {
		t6031.ptd_ctrl_saved = readl(t6031.ptd_ctrl + T6031_PTD_CTRL_CLR);
		t6031.ptd_ctrl_staged = true;
		writel(0x40000, t6031.ptd_ctrl + T6031_PTD_CTRL_CLR);
	}
	t6031.spi2_ps_saved = readl(sleep_region_reg(s, T6031_PS_SPI2));
	t6031.spi2_ps_staged = true;
	sleep_ps_lower(s, T6031_PS_SPI2);
	t6030_sleep_clean_ram();
}

static void t6031_spmi_extra_restore(struct apple_sleep *s, u8 extra_mask)
{
	unsigned int i;

	for (i = 0; i < T6031_SPMI_EXTRA_COUNT; i++) {
		if (!(extra_mask & BIT(i)) || !t6031.spmi_extra[i])
			continue;
		if (t6031_spmi_extra_ps[i] &&
		    !sleep_ps_on(s, t6031_spmi_extra_ps[i]))
			continue;
		writel(t6031.spmi_extra_saved[i],
		       t6031.spmi_extra[i] + SPMI_NOTIFY_ENABLE);
		if (i == 3)
			writel(t6031.spmi_a1_mask2_saved,
			       t6031.spmi_extra[3] + T6030_SPMI_MASK(2));
	}
}

static void t6031_sleep_undo_regs(struct apple_sleep *s)
{
	u32 v;

	t6031_wake_masks_restore(s);
	if (t6031.notify_staged) {
		u8 extra_mask = t6031.spmi_extra_mask;

		t6031.spmi_extra_mask = 0;
		if (t6031.spmi1)
			writel(t6031.notify_saved[2], t6031.spmi1 + SPMI_NOTIFY_ENABLE);
		writel(t6031.notify_saved[1], s->spmi + SPMI_NOTIFY_ENABLE);
		writel(t6031.notify_saved[0], s->spmi_a0 + SPMI_NOTIFY_ENABLE);
		writel(t6031.spmi_mask0_saved, s->spmi + T6030_SPMI_MASK(0));
		writel(t6031.spmi_a0_masks_saved[0], s->spmi_a0 + T6030_SPMI_MASK(0));
		writel(t6031.spmi_a0_masks_saved[1], s->spmi_a0 + T6030_SPMI_MASK(1));
		writel(t6031.spmi_a0_masks_saved[2], s->spmi_a0 + T6030_SPMI_MASK(2));
		if (extra_mask)
			t6031_spmi_extra_restore(s, extra_mask);
		t6031.notify_staged = false;
	}
	if (t6031.dart_pmp_staged && t6031.dart_pmp0) {
		if (sleep_ps_on(s, T6031_PS_PMP)) {
			writel(t6031.dart_pmp_104_saved,
			       t6031.dart_pmp0 + T6030_DART_ERROR_MASK);
			writel(t6031.dart_pmp_704_saved,
			       t6031.dart_pmp0 + T6030_DART_704);
		}
		t6031.dart_pmp_staged = false;
	}
	if (t6031.dart_sio_staged && t6031.dart_sio) {
		if (sleep_ps_on(s, T6031_PS_SIO)) {
			writel(t6031.dart_sio_104_saved,
			       t6031.dart_sio + T6030_DART_ERROR_MASK);
			writel(t6031.dart_sio_704_saved,
			       t6031.dart_sio + T6030_DART_704);
		}
		t6031.dart_sio_staged = false;
	}
	if (t6031.sio_mbox_staged && t6031.sio_mbox) {
		if (sleep_ps_full(s, T6031_PS_SIO_CPU))
			writel(t6031.sio_mbox_114_saved,
			       t6031.sio_mbox + T6030_MBOX_I2A_CONTROL);
		t6031.sio_mbox_staged = false;
	}
	if (t6031.dart_aop_staged && t6031.dart_aop) {
		writel(t6031.dart_aop_104_saved,
		       t6031.dart_aop + T6030_DART_ERROR_MASK);
		writel(t6031.dart_aop_704_saved,
		       t6031.dart_aop + T6030_DART_704);
		t6031.dart_aop_staged = false;
	}
	if (t6031.pmgr54_staged && t6031.pmgr54) {
		if (sleep_ps_on(s, T6031_PS_AFR))
			writel(t6031.pmgr54_220_saved, t6031.pmgr54 + 0x220);
		t6031.pmgr54_staged = false;
	}
	t6031_mca_switch_restore(s);
	if (t6031.ptd_ctrl_staged && t6031.ptd_ctrl) {
		writel(0x40000, t6031.ptd_ctrl + T6031_PTD_CTRL_SET);
		t6031.ptd_ctrl_staged = false;
	}
	if (t6031.spi2_ps_staged) {
		sleep_ps_restore(sleep_region_reg(s, T6031_PS_SPI2), t6031.spi2_ps_saved);
		t6031.spi2_ps_staged = false;
	}
	if (t6031.disp_ext_staged) {
		if (!(readl(s->cluster + 0x10) & 0xf)) {
			writel(0x0f, s->cluster + 0x10);
			readl_poll_timeout_atomic(s->cluster + 0x10, v, !(v & BIT(4)), 1, 5000);
			writel(0x2f, s->cluster + 0x10);
		}
		if (!(readl(s->cluster + 0x14) & 0xf)) {
			writel(0x0f, s->cluster + 0x14);
			readl_poll_timeout_atomic(s->cluster + 0x14, v, !(v & BIT(4)), 1, 5000);
			writel(0x2f, s->cluster + 0x14);
		}
		writel(t6031.perf_ring_20000_saved, t6031.perf_ring + 0x20000);
		t6031_disp_children_up(s);
		t6031_media_up(s);
		if (t6031.ptd_disp_cleared && t6031.ptd_read && t6031.ptd_update) {
			u64 req = readq(t6031.ptd_read + T6031_PTD_TGT_READ);

			writeq(req | t6031.ptd_disp_cleared,
			       t6031.ptd_update + T6031_PTD_REQ);
			t6031.ptd_disp_cleared = 0;
		}
		t6031.disp_ext_staged = false;
	}
	if (t6031.macos_on_staged) {
		int j;

		for (j = ARRAY_SIZE(t6031_macos_on_ps) - 1; j >= 0; j--)
			sleep_ps_restore(sleep_region_reg(s, t6031_macos_on_ps[j].word),
					 t6031.macos_on_saved[j]);
		t6031.macos_on_staged = false;
	}
	if (t6031.dart_sep_staged && t6031.dart_sep) {
		writel(t6031.dart_sep_err_mask_saved, t6031.dart_sep + T6030_DART_ERROR_MASK);
		writel(t6031.dart_sep_704_saved, t6031.dart_sep + T6030_DART_704);
		t6031.dart_sep_staged = false;
	}
	t6031_perf_up();
	if (t6031.sep_staged) {
		writel(t6031.ps_sep_saved, sleep_region_reg(s, T6031_PS_SEP));
		t6031.sep_staged = false;
	}
	t6031.pcie_host_owned = false;
}

static void t6031_spmi_ack_all(void __iomem *spmi)
{
	unsigned int j;

	for (j = 0; j < 8; j++) {
		u32 pend = readl(spmi + T6030_SPMI_ACK(j));

		if (pend)
			writel(pend, spmi + T6030_SPMI_ACK(j));
	}
	writel(readl(spmi + SPMI_NOTIFY_ACK), spmi + SPMI_NOTIFY_ACK);
}

static void t6031_sleep_after_ans(struct apple_sleep *s)
{
	unsigned int i;

	t6031_sleep_check_stops();
	if (t6031.ptd_read && t6031.ptd_update) {
		u64 req = readq(t6031.ptd_read + T6031_PTD_TGT_READ);
		u64 target = 0x1800ULL;
		u64 ack;

		if (req != target) {
			writeq(target, t6031.ptd_update + T6031_PTD_REQ);
			readq_poll_timeout_atomic(t6031.ptd_read + T6031_PTD_ACTUAL,
						  ack, ack == target, 100,
						  T6030_PTD_ACK_US);
		}
	}
	apple_sleep_smc_until_before_slpa(s, T6030_LATE_TO_SLPA_US);
	/* Zero DVFS votes on all 4 channels and clear PTD ctrl bit 16. */
	if (t6031.ptd_update) {
		writeq(T6031_PTD_DVFS_ZERO, t6031.ptd_update + T6031_PTD_DVFS0);
		for (i = 0; i < 2; i++) {
			writeq(T6031_PTD_DVFS_ZERO, t6031.ptd_update + T6031_PTD_DVFS0);
			writeq(T6031_PTD_DVFS_ZERO, t6031.ptd_update + T6031_PTD_DVFS1);
			writeq(T6031_PTD_DVFS_ZERO, t6031.ptd_update + T6031_PTD_DVFS2);
			writeq(T6031_PTD_DVFS_ZERO, t6031.ptd_update + T6031_PTD_DVFS3);
		}
	}
	if (t6031.ptd_ctrl)
		writel(0x10000, t6031.ptd_ctrl + T6031_PTD_CTRL_CLR);

	t6031_alarm_snapshot(s, readl(s->spmi + SPMI_NOTIFY_ENABLE));
	if (t6031.alarm_valid)
		t6031_last_alarm_disarm(s);
	writel(0, s->wdt + WDT_WD0_COUNT);
	writel(0, s->wdt + WDT_WD1_COUNT);
	sleep_pmu_write(s, s->soc->pmu_sleep_reg, s->soc->pmu_sleep_val);
	t6031_last_pmu_reads(s);

	t6031.i2c6_ps_saved = readl(sleep_region_reg(s, T6031_PS_I2C6));
	t6031.i2c6_ps_staged = FIELD_GET(PS_ACTUAL, t6031.i2c6_ps_saved) == 0xf;
	t6031.i2c6_saved = false;
	if (t6031.i2c6 && t6031.i2c6_ps_staged) {
		for (i = 0; i < ARRAY_SIZE(t6031_i2c6_regs); i++)
			t6031.i2c6_regs_saved[i] = readl(t6031.i2c6 + t6031_i2c6_regs[i]);
		t6031.i2c6_saved = true;
	}
	writel(T6031_LAST_I2C6, sleep_region_reg(s, T6031_PS_I2C6));
	readl(sleep_region_reg(s, T6031_PS_I2C6));

	/* Park all 4 MCA clock muxes off NCO 0..3 onto source 0. */
	t6031.mca_switch_stuck = 0;
	t6031.mca_switch_staged = true;
	for (i = 0; i < T6030_MCA_SWITCHES; i++)
		t6031_mca_switch_park(i);

	t6031.notify_saved[0] = readl(s->spmi_a0 + SPMI_NOTIFY_ENABLE);
	t6031.notify_saved[1] = readl(s->spmi + SPMI_NOTIFY_ENABLE);
	t6031.notify_saved[2] = t6031.spmi1 ? readl(t6031.spmi1 + SPMI_NOTIFY_ENABLE) : 0;
	t6031.spmi_mask0_saved = readl(s->spmi + T6030_SPMI_MASK(0));
	t6031.spmi_extra_mask = 0;
	for (i = 0; i < T6031_SPMI_EXTRA_COUNT; i++) {
		if (!t6031.spmi_extra[i])
			continue;
		if (t6031_spmi_extra_ps[i] && !sleep_ps_on(s, t6031_spmi_extra_ps[i]))
			continue;
		t6031.spmi_extra_saved[i] =
			readl(t6031.spmi_extra[i] + SPMI_NOTIFY_ENABLE);
		t6031.spmi_extra_mask |= BIT(i);
	}
	t6031.notify_staged = true;
	t6031_wake_masks_set(s);
	t6031_spmi_ack_all(s->spmi);
	writel(t6031.spmi_mask0_saved | T6031_SPMI_WAKE_ACK0,
	       s->spmi + T6030_SPMI_MASK(0));
	t6031.spmi_a0_masks_saved[0] = readl(s->spmi_a0 + T6030_SPMI_MASK(0));
	t6031.spmi_a0_masks_saved[1] = readl(s->spmi_a0 + T6030_SPMI_MASK(1));
	t6031.spmi_a0_masks_saved[2] = readl(s->spmi_a0 + T6030_SPMI_MASK(2));
	writel(0, s->spmi_a0 + T6030_SPMI_MASK(0));
	writel(t6031.spmi_a0_masks_saved[1] & 0x2820U, s->spmi_a0 + T6030_SPMI_MASK(1));
	writel(t6031.spmi_a0_masks_saved[2] & 0x82000000U, s->spmi_a0 + T6030_SPMI_MASK(2));
	writel(t6031.spmi_a0_masks_saved[0], s->spmi_a0 + T6030_SPMI_ACK(0));
	writel(t6031.spmi_a0_masks_saved[1] & ~0x2820U, s->spmi_a0 + T6030_SPMI_ACK(1));
	writel(t6031.spmi_a0_masks_saved[2] & ~0x82000000U, s->spmi_a0 + T6030_SPMI_ACK(2));
	t6031_spmi_ack_all(s->spmi_a0);
	if (t6031.spmi1)
		t6031_spmi_ack_all(t6031.spmi1);
	for (i = 0; i < T6031_SPMI_EXTRA_COUNT; i++) {
		if (!(t6031.spmi_extra_mask & BIT(i)) || !t6031.spmi_extra[i])
			continue;
		if (i == 3) {
			t6031.spmi_a1_mask2_saved =
				readl(t6031.spmi_extra[3] + T6030_SPMI_MASK(2));
			writel(t6031.spmi_a1_mask2_saved & 0xa0U,
			       t6031.spmi_extra[3] + T6030_SPMI_MASK(2));
			writel(t6031.spmi_a1_mask2_saved & ~0xa0U,
			       t6031.spmi_extra[3] + T6030_SPMI_ACK(2));
		}
		t6031_spmi_ack_all(t6031.spmi_extra[i]);
	}
	writel(s->soc->spmi_notify_sleep, s->spmi_a0 + SPMI_NOTIFY_ENABLE);
	writel(s->soc->spmi_notify_sleep, s->spmi + SPMI_NOTIFY_ENABLE);
	if (t6031.spmi1)
		writel(s->soc->spmi_notify_sleep, t6031.spmi1 + SPMI_NOTIFY_ENABLE);
	for (i = 0; i < T6031_SPMI_EXTRA_COUNT; i++)
		if ((t6031.spmi_extra_mask & BIT(i)) && t6031.spmi_extra[i])
			writel(s->soc->spmi_notify_sleep,
			       t6031.spmi_extra[i] + SPMI_NOTIFY_ENABLE);
}

static void t6031_sleep_after_early(struct apple_sleep *s)
{
	t6031_sleep_check_stops();
	if (t6031.ptd_update) {
		writeq(T6031_PTD_DVFS_ZERO, t6031.ptd_update + T6031_PTD_DVFS0);
		writeq(T6031_PTD_DVFS_ZERO, t6031.ptd_update + T6031_PTD_DVFS1);
		writeq(T6031_PTD_DVFS_ZERO, t6031.ptd_update + T6031_PTD_DVFS2);
	}
	t6031.sio_mbox_staged = false;
	if (t6031.sio_mbox || t6031.sio_asc) {
		void __iomem *sio_cpu = sleep_region_reg(s, T6031_PS_SIO_CPU);
		u32 sv = readl(sio_cpu);
		bool forced = false;

		if (FIELD_GET(PS_ACTUAL, sv) != 0xf && (sv & PS_AUTO_ENABLE)) {
			writel(0x0f0000ff, sio_cpu);
			if (t6031_ps_wait_state(sio_cpu, 0xf, false))
				forced = true;
		}
		if (sleep_ps_full(s, T6031_PS_SIO_CPU)) {
			if (t6031.sio_mbox) {
				t6031.sio_mbox_114_saved =
					readl(t6031.sio_mbox + T6030_MBOX_I2A_CONTROL);
				t6031.sio_mbox_staged = true;
				writel(t6031.sio_mbox_114_saved & ~T6030_MBOX_I2A_IRQ,
				       t6031.sio_mbox + T6030_MBOX_I2A_CONTROL);
			}
			if (t6031.sio_asc) {
				writel(0, t6031.sio_asc + ASC_CPU_CONTROL);
				writel(0, t6031.sio_asc + ASC_CPU_CONTROL);
			}
		}
		if (forced) {
			writel(0x1f0000ff, sio_cpu);
			readl(sio_cpu);
		}
	}
	t6031.dart_sio_staged = false;
	if (t6031.dart_sio && sleep_ps_on(s, T6031_PS_SIO)) {
		void __iomem *d = t6031.dart_sio;

		t6031.dart_sio_104_saved = readl(d + T6030_DART_ERROR_MASK);
		t6031.dart_sio_704_saved = readl(d + T6030_DART_704);
		t6031.dart_sio_staged = true;
		writel(0xffffffff, d + T6030_DART_ERROR_MASK);
		writel(readl(d + T6030_DART_ERROR) | 0x10200000, d + T6030_DART_ERROR);
		writel(0xffffffff, d + T6030_DART_704);
		writel(1, d + 0xc20);
		writel(2, d + 0xc20);
		writel(4, d + 0xc20);
		writel(0x2000, d + 0x080);
	}
}

static struct apple_sleep_coproc *t6031_pmp_coproc(void)
{
	int i;

	for (i = 0; i < SLEEP_COPROCS; i++) {
		struct apple_sleep_coproc *c = &apple_sleep_coprocs[i];

		if (c->dev && c->ready &&
		    of_device_is_compatible(c->dev->of_node, "apple,t6031-pmp-v2"))
			return c;
	}
	return NULL;
}

static void t6031_pmp_idle(struct apple_sleep *s)
{
	void __iomem *mb = t6031.pmp_mbox;

	if (t6031_pmp_coproc() || !mb || !sleep_ps_on(s, T6031_PS_PMP))
		return;
	if (!t6030_pmp_mgmt(mb, T6030_RTKIT_SET_AP_PWR, T6030_RTKIT_SET_AP_PWR))
		t6030_pmp_mgmt(mb, T6030_RTKIT_SET_IOP_PWR, T6030_RTKIT_SET_IOP_PWR_ACK);
	writel(readl(mb + T6030_MBOX_I2A_CONTROL) & ~T6030_MBOX_I2A_IRQ,
	       mb + T6030_MBOX_I2A_CONTROL);
	readl(mb);
}

static void t6031_mtp_dart_quiet(void)
{
	void __iomem *d = t6031.mtp_dart;

	if (!d)
		return;
	writel(0xffffffff, d + T6030_DART_ERROR_MASK);
	readl(d + T6030_DART_ERROR_MASK);
	readl(d + T6030_DART_ERROR);
	writel(T6030_DART_MTP_ERROR_CLEAR, d + T6030_DART_ERROR);
	writel(0xffffffff, d + T6030_DART_704);
	readl(d + T6030_DART_704);
}

static int t6031_sleep_commit_notice(struct apple_sleep *s)
{
	int ret;

	t6031_sleep_check_stops();
	t6031_pmp_idle(s);
	t6031.dart_pmp_staged = false;
	if (t6031.dart_pmp0 && sleep_ps_on(s, T6031_PS_PMP)) {
		void __iomem *d = t6031.dart_pmp0;

		t6031.dart_pmp_104_saved = readl(d + T6030_DART_ERROR_MASK);
		t6031.dart_pmp_704_saved = readl(d + T6030_DART_704);
		t6031.dart_pmp_staged = true;
		writel(0xffffffff, d + T6030_DART_ERROR_MASK);
		writel(0x00c00000, d + T6030_DART_ERROR);
		writel(0xffffffff, d + T6030_DART_704);
		writel(1, d + 0xc20);
		writel(2, d + 0xc20);
		writel(0x2000, d + 0x080);
	}
	ret = apple_sleep_smc_commit_notice(s);
	if (ret)
		return ret;
	if (!s->smc_idle_sent || s->smc_idle_ack < s->smc_idle_sent)
		return -EPROTO;
	t6031_mtp_dart_quiet();
	t6031.dart_aop_staged = false;
	if (t6031.dart_aop) {
		void __iomem *d = t6031.dart_aop;

		t6031.dart_aop_104_saved = readl(d + T6030_DART_ERROR_MASK);
		t6031.dart_aop_704_saved = readl(d + T6030_DART_704);
		t6031.dart_aop_staged = true;
		writel(0xffffffff, d + T6030_DART_ERROR_MASK);
		writel(readl(d + T6030_DART_ERROR) | 0x10200000, d + T6030_DART_ERROR);
		writel(0xffffffff, d + T6030_DART_704);
	}
	/* Debug link cut ran before slpw and SMC outbox drain in macsmc suspend_noirq. */
	return 0;
}

static void __iomem *t6031_atc0_reg(struct apple_sleep *s, unsigned int i)
{
	switch (i) {
	case 0:
		return sleep_region_reg(s, T6031_PS_AON_ATC0_USB);
	case 1:
		return sleep_region_reg(s, T6031_PS_AON_ATC0_USB_AON);
	case 2:
		return sleep_region_reg(s, T6031_PS_ATC0_COMMON);
	default:
		return sleep_region_reg(s, T6031_W(T6031_PS_AON, 0x160));
	}
}

static void t6031_atc0_down(struct apple_sleep *s)
{
	unsigned int i;

	t6031.atc0_lowered = 0;
	for (i = 0; i < 4; i++) {
		void __iomem *reg = t6031_atc0_reg(s, i);
		u32 v = readl(reg);

		t6031.atc0_saved[i] = v;
		if (!FIELD_GET(PS_ACTUAL, v))
			continue;
		if (i == 1 && t6030_usb_aon_kept_port(0)) {
			t6030_ps_auto_set(reg);
			continue;
		}
		t6031.atc0_lowered |= BIT(i);
		if (!t6031_ps_lower_off_reg(reg) && i < 3)
			t6031_sleep_failed("ATC0 power word failed to turn off");
	}
}

static void t6031_atc0_up(struct apple_sleep *s)
{
	int i;

	for (i = 3; i >= 0; i--) {
		void __iomem *reg = t6031_atc0_reg(s, i);

		if (!(t6031.atc0_lowered & BIT(i)))
			continue;
		writel(t6031.atc0_saved[i] & ~PS_FLAGS, reg);
		if (!t6031_ps_wait_state(reg, FIELD_GET(PS_TARGET, t6031.atc0_saved[i]), false) &&
		    i < 3)
			t6031_sleep_failed("ATC0 power word failed to return");
	}
	t6031.atc0_lowered = 0;
}

static bool t6031_is_auto_kept_ps(u32 w)
{
	if (SLEEP_REGION(w) != T6031_PS0)
		return false;
	switch (SLEEP_REGION_OFFSET(w)) {
	case 0x278: /* SPI_P */
	case 0x280: /* UART_P */
	case 0x288: /* AUDIO_P */
	case 0x290: /* AES */
	case 0x2e0: /* UART_N */
	case 0x2e8: /* UART0 */
	case 0x2f0: /* UART1 */
	case 0x2f8: /* UART2 */
	case 0x300: /* UART3 */
	case 0x308: /* UART4 */
	case 0x310: /* UART5 */
	case 0x318: /* UART6 */
		return true;
	default:
		return false;
	}
}

static void t6031_ps_commit_off(struct apple_sleep *s)
{
	unsigned int i;

	bitmap_zero(t6031.commit_off_lowered, ARRAY_SIZE(t6031_commit_off_ps));
	for (i = 0; i < ARRAY_SIZE(t6031_commit_off_ps); i++) {
		u32 w = t6031_commit_off_ps[i];
		void __iomem *r = sleep_region_reg(s, w);
		u32 v;

		if (t6031_is_auto_kept_ps(w)) {
			t6030_ps_auto_set(r);
			continue;
		}
		if (SLEEP_REGION(w) == T6031_PS_AON &&
		    SLEEP_REGION_OFFSET(w) >= 0x0d0 && SLEEP_REGION_OFFSET(w) <= 0x0e8 &&
		    t6030_usb_aon_kept_port((SLEEP_REGION_OFFSET(w) - 0x0d0) / 8)) {
			t6030_ps_auto_set(r);
			continue;
		}
		v = readl(r);
		if (!FIELD_GET(PS_ACTUAL, v) && !FIELD_GET(PS_TARGET, v))
			continue;
		t6031.commit_off_saved[i] = v;
		__set_bit(i, t6031.commit_off_lowered);
		t6031_ps_lower_off_reg(r);
	}
}

static void t6031_deep_wfi_arm(void)
{
	if (is_kernel_in_hyp_mode()) {
		write_sysreg_s(ARCH_TIMER_CTRL_IT_MASK, SYS_CNTP_CTL_EL02);
		write_sysreg_s(ARCH_TIMER_CTRL_IT_MASK, SYS_CNTV_CTL_EL02);
		write_sysreg_s(0xf, T8142_VM_TMR_FIQ_ENA);
	}
	write_sysreg_s(0, SYS_APL_SIQ_CFG_EL1);
	write_sysreg_s(3, T8142_UPMCR0);
	write_sysreg_s(0, T8142_PMCR0);
	isb();
	sysreg_clear_set_s(T6030_CYC_OVRD,
			   T6030_CYC_OVRD_WFI_MODE | T6030_CYC_OVRD_DISABLE_WFI_RET,
			   FIELD_PREP(T6030_CYC_OVRD_WFI_MODE, 3));
	sysreg_clear_set_s(SYS_APL_DEEP_SLEEP, 0, DEEP_SLEEP_ENABLE);
	isb();
	if (is_kernel_in_hyp_mode()) {
		dsb(sy);
		t8142_el1_wfi();
	}
}

static void t6031_pmgr_state_save(struct apple_sleep *s)
{
	void __iomem *gpu = s->region->base[T6031_PS_GPU];
	unsigned int k;

	if (t6031.b48) {
		for (k = 0; k < ARRAY_SIZE(t6031_b48_groups); k++) {
			void __iomem *base = t6031.b48 + t6031_b48_groups[k].base;

			t6031.b48_saved[k][0] = readl(base + 0x000);
			t6031.b48_saved[k][1] = readl(base + 0x200);
			t6031.b48_saved[k][2] = readl(base + 0x300);
		}
	}
	if (t6031.sw0 && t6031.sw1) {
		for (k = 0; k < T6031_SWEEP_PAIRS; k++) {
			t6031.sw0_saved[k] = readl(t6031.sw0 + k * T6031_SWEEP_STRIDE);
			t6031.sw1_saved[k] = readl(t6031.sw1 + k * T6031_SWEEP_STRIDE);
		}
	}
	for (k = 0; k < ARRAY_SIZE(t6031_perf_regs); k++) {
		void __iomem *va = t6031_perf_reg_va(&t6031_perf_regs[k]);

		t6031.perf_regs_saved[k] = va ? readl(va) : 0;
	}
	t6031.gpu_perf_ctl_saved = (gpu && sleep_ps_on(s, T6031_PS_GPX)) ?
		readl(gpu + T6031_PS_GPU_PERF_CTL) : 0;
	for (k = 0; k < ARRAY_SIZE(t6031_perf_rings); k++) {
		const struct t6031_perf_ring *pr = &t6031_perf_rings[k];
		void __iomem *b = pr->gpu ? gpu : t6031.perf_ring;

		if (!pr->gpu && pr->off == 0x20000 && t6031.disp_ext_staged)
			t6031.perf_rings_saved[k] = t6031.perf_ring_20000_saved;
		else
			t6031.perf_rings_saved[k] = b ? readl(b + pr->off) : 0;
	}
	t6031.pmgr_state_saved = true;
}

static void t6031_restore_b48_saved(void)
{
	unsigned int i;

	if (!t6031.b48 || !t6031.pmgr_state_saved) {
		t6031_b48_set(true);
		return;
	}
	for (i = 0; i < ARRAY_SIZE(t6031_b48_groups); i++) {
		void __iomem *base = t6031.b48 + t6031_b48_groups[i].base;

		writel(t6031.b48_saved[i][1], base + 0x200);
		writel(t6031.b48_saved[i][0], base + 0x000);
		writel(t6031.b48_saved[i][2], base + 0x300);
	}
}

static void t6031_restore_sw_saved(void)
{
	unsigned int i;

	if (!t6031.sw0 || !t6031.sw1 || !t6031.pmgr_state_saved) {
		t6031_sweep_pairs_set(1);
		return;
	}
	for (i = 0; i < T6031_SWEEP_PAIRS; i++) {
		writel(t6031.sw0_saved[i], t6031.sw0 + i * T6031_SWEEP_STRIDE);
		writel(t6031.sw1_saved[i], t6031.sw1 + i * T6031_SWEEP_STRIDE);
	}
}

static void t6031_restore_perf_saved(struct apple_sleep *s)
{
	void __iomem *gpu = s->region->base[T6031_PS_GPU];
	unsigned int i;

	if (!t6031.pmgr_state_saved) {
		t6031_perf_globals_set(s, true);
		return;
	}
	for (i = 0; i < ARRAY_SIZE(t6031_perf_regs); i++) {
		void __iomem *va = t6031_perf_reg_va(&t6031_perf_regs[i]);

		if (va)
			writel(t6031.perf_regs_saved[i], va);
	}
	if (gpu && sleep_ps_on(s, T6031_PS_GPX))
		writel(t6031.gpu_perf_ctl_saved, gpu + T6031_PS_GPU_PERF_CTL);
}

static void t6031_restore_rings_saved(struct apple_sleep *s)
{
	void __iomem *gpu = s->region->base[T6031_PS_GPU];
	unsigned int i;

	if (!t6031.pmgr_state_saved) {
		t6031_perf_rings_set(s, true);
		return;
	}
	for (i = ARRAY_SIZE(t6031_perf_rings); i-- > 0;) {
		const struct t6031_perf_ring *pr = &t6031_perf_rings[i];
		void __iomem *b = pr->gpu ? gpu : t6031.perf_ring;

		if (b)
			writel(t6031.perf_rings_saved[i], b + pr->off);
	}
}

static void t6031_sleep_commit_regs(struct apple_sleep *s)
{
	void __iomem *gpu = s->region->base[T6031_PS_GPU];
	bool early = s->soc->early_cpu_wfi && READ_ONCE(sleep_early_wfi);
	unsigned int i;
	int slc_ret;
	u32 v;

	if (s->cpus_stop_ret)
		t6031_sleep_failed("the other cores' stop");

	/* Snapshot all 4 PMGR banks before lowering PCIe/SIO/ATC domains. */
	sleep_region_snapshot(s);

	/*
	 * Save all 3 clusters' CPM & DVFM state while E, P0, P1 are ON, and drop
	 * DVFM to sleep P-states (E=1, P0=2, P1=2). When early secondary WFI is
	 * active, park and power off E and P1 before SLC off and perf globals off.
	 */
	t6031_cpm_save();
	t6031_dvfm_save_and_drop();
	t6031_pmgr_state_save(s);
	if (early) {
		t6031_cpm_cluster_park(s, 0);
		writel(readl(s->cluster + T6031_CLUSTER_E) & ~0xfU,
		       s->cluster + T6031_CLUSTER_E);
		readl_poll_timeout_atomic(s->cluster + T6031_CLUSTER_E, v,
					  !(v & BIT(4)), 1, 5000);
		if (t6031.ptd_update)
			writeq(0x800ULL, t6031.ptd_update + T6031_PTD_REQ);

		t6031_cpm_cluster_park(s, 2);
		writel(readl(s->cluster + T6031_CLUSTER_P1) & ~0xfU,
		       s->cluster + T6031_CLUSTER_P1);
		readl_poll_timeout_atomic(s->cluster + T6031_CLUSTER_P1, v,
					  !(v & BIT(4)), 1, 5000);
	}

	/* ACK pending AOP GPIO IRQs before GP PCIe park. */
	if (t6031.aop_gpio) {
		writel(0xffffffff, t6031.aop_gpio + 0x900);
		writel(0xffffffff, t6031.aop_gpio + 0x904);
		writel(0xffffffff, t6031.aop_gpio + 0x908);
		writel(0xffffffff, t6031.aop_gpio + 0x90c);
	}

	/* GP PHY park, PHY_SW, clocks, and 8 PCIe/ANS domains. */
	t6031_gp_phy_park(s);
	if (t6031.gp_park_ret && t6031.gp_park_ret != -ENODEV)
		t6031_sleep_failed("GP PCIe PHY park");
	if (!t6031_ps_set_off(s, T6031_PS_APCIE_PHY_SW, 0x0400004f, 0x04000340))
		t6031_sleep_failed("APCIE_PHY_SW power word");
	t6031_gp_clk_off(s);
	if (t6031.gp_park_ret && t6031.gp_park_ret != -ENODEV)
		t6031_sleep_failed("GP PCIe clock gate");
	for (i = 0; i < ARRAY_SIZE(t6031_pcie_off_ps); i++) {
		if (!t6031_ps_set_off(s, t6031_pcie_off_ps[i].word,
				      t6031_pcie_off_ps[i].active,
				      t6031_pcie_off_ps[i].auto_val))
			t6031_sleep_failed("PCIe/ANS power word");
	}

	/* Lower non-essential peripherals and ATC0 before SLC/AMCC/DCS off. */
	t6031_ps_commit_off(s);
	t6031_atc0_down(s);
	{
		void __iomem *sio = sleep_region_reg(s, T6031_PS_SIO);
		u32 sv = readl(sio);

		if (!(sv & PS_AUTO_ENABLE) || FIELD_GET(GENMASK(19, 16), sv)) {
			sv &= ~(PS_FLAGS | PS_BUSY | GENMASK(19, 16));
			writel(sv | PS_AUTO_ENABLE, sio);
		}
		readl_poll_timeout_atomic(sio, v, FIELD_GET(PS_ACTUAL, v) <= 4,
					  1, 5000);
	}
	writel(0x00, t6031.perf_ring + 0x20000);
	readl_poll_timeout_atomic(t6031.perf_ring + 0x20250, v, !(v & BIT(1)), 1, 2000);
	if (readl(s->cluster + 0x14) & ~0x20U) {
		writel(0x00, s->cluster + 0x14);
		readl_poll_timeout_atomic(s->cluster + 0x14, v, !(v & BIT(4)), 1, 5000);
	}

	t6031.perf_staged = false;
	{
		void __iomem *sep = sleep_region_reg(s, T6031_PS_SEP);
		u32 sv = readl(sep);

		t6031.ps_sep_saved = sv;
		t6031.sep_staged = true;
		if (!(sv & T6031_PS_DEV_DISABLE))
			writel(sv | T6031_PS_DEV_DISABLE, sep);
	}

	writel(0, s->wdt + WDT_WD0_COUNT);
	writel(0, s->wdt + WDT_WD0_CTL);

	slc_ret = t6031_slc_off();
	if (slc_ret)
		t6031_sleep_failed("SLC off");
	t6031_mem_entry();

	t6031_perf_globals_set(s, false);
	t6031_cpm_entry_p0(s, early);
	t6031_perf_rings_set(s, false);
	t6031_perf_down();

	t6031.pmgr54_staged = false;
	if (t6031.pmgr54 && sleep_ps_on(s, T6031_PS_GPX)) {
		t6031.pmgr54_220_saved = readl(t6031.pmgr54 + 0x220);
		t6031.pmgr54_staged = true;
		writel(0, t6031.pmgr54 + 0x220);
		readl(t6031.pmgr54 + 0x220);
	}

	writel(T6031_PS_GPU_AFR_ENTRY, gpu + 0x100);
	writel(0, gpu + 0x100);

	writel(0x00, s->cluster + 0x0c);
	readl_poll_timeout_atomic(s->cluster + 0x0c, v, !(v & BIT(4)), 1, 2000);
	if (readl(s->cluster + 0x10)) {
		writel(0x20, s->cluster + 0x10);
		readl_poll_timeout_atomic(s->cluster + 0x10, v, !(v & BIT(4)), 1, 5000);
	}
	writel(0x00, t6031.perf_ring + 0x20000);
	if (readl(s->cluster + 0x14) & ~0x20U) {
		writel(0x00, s->cluster + 0x14);
		readl_poll_timeout_atomic(s->cluster + 0x14, v, !(v & BIT(4)), 1, 5000);
	}
}

static int t6031_arm_rtc_pmu(struct apple_sleep *s, u32 mask)
{
	u8 ctl = 0, v;
	int ret;

	ret = t6031_pmu_xfer(s, mask, T6030_SPMI_EXT_READL, T6030_RTC_CTL, NULL, &ctl, 1);
	if (!ret && (ctl & T6030_RTC_CTL_FIRED)) {
		v = 0x43;
		ret = t6031_pmu_xfer(s, mask, T6030_SPMI_EXT_WRITEL, T6030_RTC_CTL, &v, NULL, 1);
	}
	if (!ret)
		ret = t6031_pmu_xfer(s, mask, T6030_SPMI_EXT_WRITEL, T6030_RTC_COMPARE,
				     t6031.alarm_compare, NULL, 4);
	if (!ret) {
		v = 0;
		ret = t6031_pmu_xfer(s, mask, T6030_SPMI_EXT_WRITEL, T6030_RTC_MASK, &v, NULL, 1);
	}
	if (!ret) {
		v = 0x41;
		ret = t6031_pmu_xfer(s, mask, T6030_SPMI_EXT_WRITEL, T6030_RTC_CTL, &v, NULL, 1);
	}
	return ret;
}

static void t6031_sleep_pre_commit(struct apple_sleep *s)
{
	u64 freq = arch_timer_get_cntfrq();
	u64 at = s->smc_idle_sent + freq *
		 s->soc->smc_policy->idle_to_timer_us / USEC_PER_SEC;
	void __iomem *sio, *sio_cpu;
	unsigned int i;

	t6031_sleep_clean(s);
	while (__arch_counter_get_cntpct() < at)
		cpu_relax();

	if (t6031.aon_misc)
		writel(0, t6031.aon_misc + T6031_AON_AP_DEADLINE);

	write_sysreg_s(0, SYS_APL_SIQ_CFG_EL1);
	write_sysreg_s(3, T8142_UPMCR0);
	writel((readl(s->cluster + 0x00) & ~0xfU) | 0x10, s->cluster + 0x00);
	writel(readl(s->cluster + 0x04) & ~0xfU, s->cluster + 0x04);
	writel((readl(s->cluster + 0x08) & ~0xfU) | 0x10, s->cluster + 0x08);
	writel(0x00, s->cluster + 0x0c);
	writel(0x20, s->cluster + 0x10);
	writel(0x00, t6031.perf_ring + 0x20000);
	writel(0x00, s->cluster + 0x14);
	t6031_b48_set(false);
	sio = sleep_region_reg(s, T6031_PS_SIO);
	sio_cpu = sleep_region_reg(s, T6031_PS_SIO_CPU);
	writel(0x0400024f, sio);
	writel(0x0400024f, sio_cpu);
	if (!t6031.sio_mbox_staged && t6031.sio_mbox &&
	    t6031_ps_wait_state(sio_cpu, 0xf, false)) {
		u64 hid4;

		t6031.sio_mbox_114_saved =
			readl(t6031.sio_mbox + T6030_MBOX_I2A_CONTROL);
		t6031.sio_mbox_staged = true;
		writel(t6031.sio_mbox_114_saved & ~T6030_MBOX_I2A_IRQ,
		       t6031.sio_mbox + T6030_MBOX_I2A_CONTROL);
		hid4 = t6030_dc_unblock();
		t6030_clean_obj(&t6031, sizeof(t6031));
		t6030_dc_reblock(hid4);
	}
	for (i = 0; i < ARRAY_SIZE(t6031_clk_mux_park); i++)
		writel(0x80100000, t6031.clk_mux + t6031_clk_mux_park[i]);
	t6031_sweep_pairs_set(0);
}

static void t6031_sleep_post_timer(struct apple_sleep *s)
{
	u32 mask = s->soc->spmi_notify_sleep & ~T6030_SPMI_DONE;

	t6031_spin_us(1200);
	writel(1, s->commit);
	t6031_spin_us(510);
	if (t6031.alarm_valid)
		t6031_arm_rtc_pmu(s, mask);
	t6031_spmi_ack_all(s->spmi);
	t6031_spmi_ack_all(s->spmi_a0);
	if (t6031.spmi1)
		t6031_spmi_ack_all(t6031.spmi1);
	writel(mask, s->spmi + SPMI_NOTIFY_ENABLE);
	t6031_spin_us(130);
	writel(1, s->commit);
}

static void t6031_sleep_wfi_again(struct apple_sleep *s)
{
	writel(1, s->commit);
}

/* Wake callbacks. */
static void t6031_ps_restore_remaining(struct apple_sleep *s)
{
	const struct apple_sleep_region_profile *p = s->soc->regions;
	struct apple_sleep_region_state *r = s->region;
	unsigned int i, pass;

	if (!r || !r->snapshot_valid)
		return;
	memset(r->done, 0, p->power.count * sizeof(*r->done));
	memset(r->late, 0, p->power.count * sizeof(*r->late));
	s->ps_rewoken = 0;
	s->ps_rewake_timeouts = 0;
	for (i = 0; i < p->power.count; i++)
		r->woke[i] = readl(sleep_region_reg(s, p->power.offset[i]));

	for (pass = 0; pass < 3; pass++) {
		for (i = 0; i < p->power.count; i++) {
			u32 w = p->power.offset[i];
			u32 saved = r->saved[i];

			if (w == T6031_PS_GFX || w == T6031_PS_SEP ||
			    w == T6031_PS_DISP_CPU || w == T6031_PS_DISP_FE ||
			    w == T6031_PS_DISP_SYS || w == T6031_PS_DISPEXT0_CPU ||
			    w == T6031_PS_DISPEXT0_FE || w == T6031_PS_DISPEXT0_SYS)
				continue;
			if (test_bit(i, r->driver_down) || test_bit(i, r->manager_down))
				continue;
			if (!FIELD_GET(PS_TARGET, saved))
				continue;
			if (r->done[i] && !r->late[i])
				continue;
			if (!sleep_ps_dropped(saved, readl(sleep_region_reg(s, w)))) {
				r->done[i] = true;
				r->late[i] = false;
				continue;
			}
			if (!r->done[i])
				s->ps_rewoken++;
			r->done[i] = true;
			r->late[i] = !!sleep_ps_restore(sleep_region_reg(s, w), saved);
		}
	}
	for (i = 0; i < p->power.count; i++) {
		if (r->late[i]) {
			s->ps_rewake_timeouts++;
			dev_err(s->dev, "T6031 wake: power word %#x not on: %#x\n",
				p->power.offset[i], readl(sleep_region_reg(s, p->power.offset[i])));
		}
	}
	r->snapshot_valid = false;
}

static void t6031_sleep_wake(struct apple_sleep *s)
{
	void __iomem *gpu = s->region->base[T6031_PS_GPU];
	u8 spmi_extra_mask = 0;
	unsigned int i;
	int j;
	u32 v;

	/*
	 * Do not touch s->spmi before step 11: NUB_SPMI_AHB_FAB is off until
	 * step 3 and SPMI stays idle until after GP PCIe wake.
	 */

	/* 1. Earliest CPU power-gate words and SEP. */
	t6031_pwrgate_init(s);
	writel(0x1000030f, sleep_region_reg(s, T6031_PS_SEP));

	/* 2. 14x3 PMGR bank-48 restore. */
	t6031_restore_b48_saved();

	/* 3. Core SOC / AON / SIO / PMP / PMS_SRAM / GPU AFR restore. */
	for (i = 0; i < ARRAY_SIZE(t6031_wake_early_ps); i++)
		t6031_ps_set_on(s, t6031_wake_early_ps[i].word,
				t6031_wake_early_ps[i].active,
				t6031_wake_early_ps[i].auto_val);
	writel(T6031_PS_GPU_GPX_ON, gpu + 0x000);
	t6031_ps_set_on(s, T6031_PS_AFR, T6031_PS_GPU_AFR_ON, T6031_PS_GPU_AFR_AUTO);
	writel(T6031_PS_GPU_GFX_OFF, gpu + 0x110);
	if (t6031.pmgr54_staged && t6031.pmgr54) {
		if (readl(t6031.pmgr54 + 0x220) != t6031.pmgr54_220_saved)
			writel(t6031.pmgr54_220_saved, t6031.pmgr54 + 0x220);
		t6031.pmgr54_staged = false;
	}

	t6031_pmgr_aux_init();

	/* 4. Early wake force-off pass (APCIE_PHY_SW/ST/GE/GP). */
	for (i = 0; i < ARRAY_SIZE(t6031_wake_park_ps); i++) {
		void __iomem *r = sleep_region_reg(s, t6031_wake_park_ps[i].word);

		writel(t6031_wake_park_ps[i].val, r);
		t6031_ps_wait_state(r, 0, true);
	}

	/* 5. Cluster wake states and ensure E/P1 are back on. */
	writel(0x20, s->cluster + 0x0c);
	writel(0x00, t6031.perf_ring + 0x20000);
	writel(0x20, s->cluster + 0x14);
	if (!(readl(s->cluster + T6031_CLUSTER_E) & 0xf)) {
		writel(0xf, s->cluster + T6031_CLUSTER_E);
		readl_poll_timeout_atomic(s->cluster + T6031_CLUSTER_E, v,
					  !(v & BIT(4)), 1, 5000);
	}
	if (!(readl(s->cluster + T6031_CLUSTER_P1) & 0xf)) {
		writel(0xf, s->cluster + T6031_CLUSTER_P1);
		readl_poll_timeout_atomic(s->cluster + T6031_CLUSTER_P1, v,
					  !(v & BIT(4)), 1, 5000);
		writel(0x2f, s->cluster + T6031_CLUSTER_P1);
	}

	/* 6. Re-enable 20 perf globals, 3-cluster CPM/DVFM, 10 perf rings, pwrgates. */
	t6031_restore_perf_saved(s);
	t6031_cpm_wake();
	t6031_restore_rings_saved(s);
	t6031_pwrgate_clusters(s);

	/* 7. 35 dual-bank gate sweeps back on. */
	t6031_restore_sw_saved();

	/* 8. SLC, AMCC ways/stages, DCS0, AMCC tail, 32 DCS channels, 4 NCOs, SOC/DCS perf. */
	t6031_slc_on(s);
	t6031_mem_wake();
	t6031_nco_wake();
	t6031_perf_up();
	t6031.sep_staged = false;

	/* 9. Bring back 8 PCIe/ANS domains, PERST# low, GP clocks, PHY_SW, GP PHY & RC. */
	t6031_apcie_wake(s);

	/* 10. Restore AP GPIO pins after GP PCIe is up. */
	s->pins_lost = s->pins_saved_valid;
	apple_sleep_restore_pins();

	/* 11. Read 9 wake-status words, ACK SPMI wake IRQs, restore wake/SPMI/PTD masks. */
	for (i = 0; i < T6031_WAKE_WORDS; i++) {
		t6031.wake_status[i] = readl(s->wake + T6031_WAKE_STATUS + 4 * i);
		if (i < ARRAY_SIZE(s->wake_status))
			s->wake_status[i] = t6031.wake_status[i];
	}
	if (readl(s->spmi + T6030_SPMI_ACK(0)) & T6031_SPMI_WAKE_ACK0)
		t6031_spmi_ack_all(s->spmi);
	if (readl(s->spmi_a0 + T6030_SPMI_ACK(1)) & T6031_SPMI_A0_WAKE_ACK1)
		writel(T6031_SPMI_A0_WAKE_ACK1, s->spmi_a0 + T6030_SPMI_ACK(1));
	t6031_wake_masks_restore(s);
	if (t6031.notify_staged) {
		spmi_extra_mask = t6031.spmi_extra_mask;
		t6031.spmi_extra_mask = 0;
		writel(t6031.notify_saved[1], s->spmi + SPMI_NOTIFY_ENABLE);
		writel(t6031.notify_saved[0], s->spmi_a0 + SPMI_NOTIFY_ENABLE);
		if (t6031.spmi1)
			writel(t6031.notify_saved[2], t6031.spmi1 + SPMI_NOTIFY_ENABLE);
		writel(t6031.spmi_mask0_saved, s->spmi + T6030_SPMI_MASK(0));
		writel(t6031.spmi_a0_masks_saved[0], s->spmi_a0 + T6030_SPMI_MASK(0));
		writel(t6031.spmi_a0_masks_saved[1], s->spmi_a0 + T6030_SPMI_MASK(1));
		writel(t6031.spmi_a0_masks_saved[2], s->spmi_a0 + T6030_SPMI_MASK(2));
		t6031.notify_staged = false;
	}
	if (t6031.dart_pmp_staged && t6031.dart_pmp0) {
		if (sleep_ps_on(s, T6031_PS_PMP)) {
			writel(t6031.dart_pmp_104_saved,
			       t6031.dart_pmp0 + T6030_DART_ERROR_MASK);
			writel(t6031.dart_pmp_704_saved,
			       t6031.dart_pmp0 + T6030_DART_704);
		}
		t6031.dart_pmp_staged = false;
	}
	if (t6031.dart_sio_staged && t6031.dart_sio) {
		if (sleep_ps_on(s, T6031_PS_SIO)) {
			writel(t6031.dart_sio_104_saved,
			       t6031.dart_sio + T6030_DART_ERROR_MASK);
			writel(t6031.dart_sio_704_saved,
			       t6031.dart_sio + T6030_DART_704);
		}
		t6031.dart_sio_staged = false;
	}
	if (t6031.sio_mbox_staged && t6031.sio_mbox) {
		if (sleep_ps_full(s, T6031_PS_SIO_CPU))
			writel(t6031.sio_mbox_114_saved,
			       t6031.sio_mbox + T6030_MBOX_I2A_CONTROL);
		t6031.sio_mbox_staged = false;
	}
	if (t6031.dart_aop_staged && t6031.dart_aop) {
		writel(t6031.dart_aop_104_saved,
		       t6031.dart_aop + T6030_DART_ERROR_MASK);
		writel(t6031.dart_aop_704_saved,
		       t6031.dart_aop + T6030_DART_704);
		t6031.dart_aop_staged = false;
	}
	/* Keep ptd_ctrl matching boot state; do not set CFG0/CFG1/SET2. */
	t6031.ptd_ctrl_staged = false;

	/* 12. Restore remaining pre-sleep active PS domains, I2C6, and ATC0. */
	t6031_atc0_up(s);
	if (t6031.spi2_ps_staged) {
		sleep_ps_restore(sleep_region_reg(s, T6031_PS_SPI2), t6031.spi2_ps_saved);
		t6031.spi2_ps_staged = false;
	}
	if (t6031.i2c6_ps_staged) {
		sleep_ps_restore(sleep_region_reg(s, T6031_PS_I2C6), t6031.i2c6_ps_saved);
		t6031.i2c6_ps_staged = false;
	}
	if (t6031.i2c6_saved) {
		t6031.i2c6_saved = false;
		if (t6031.i2c6 &&
		    FIELD_GET(PS_ACTUAL, readl(sleep_region_reg(s, T6031_PS_I2C6))) == 0xf) {
			for (i = 0; i < ARRAY_SIZE(t6031_i2c6_regs); i++) {
				writel(t6031.i2c6_regs_saved[i],
				       t6031.i2c6 + t6031_i2c6_regs[i]);
				readl(t6031.i2c6 + t6031_i2c6_regs[i]);
			}
		}
	}
	t6031_ps_restore_remaining(s);
	if (spmi_extra_mask)
		t6031_spmi_extra_restore(s, spmi_extra_mask);
	for (j = ARRAY_SIZE(t6031_commit_off_ps) - 1; j >= 0; j--) {
		void __iomem *r;
		u32 w = t6031_commit_off_ps[j];

		if (!test_bit(j, t6031.commit_off_lowered))
			continue;
		r = sleep_region_reg(s, w);
		if (sleep_ps_dropped(t6031.commit_off_saved[j], readl(r)))
			sleep_ps_restore(r, t6031.commit_off_saved[j]);
	}
	bitmap_zero(t6031.commit_off_lowered, ARRAY_SIZE(t6031_commit_off_ps));
	/*
	 * Bring back all three auxiliary cluster power words (+0x0c, +0x10, +0x14)
	 * lowered at commit: +0x0c gates ANE (ps_ane_base stalls at 0x30f and
	 * blocks subsequent sleep cycles if left off), while +0x10/+0x14 gate the
	 * display/DCP blocks. Clear any latched BIT(5) completion flags across all
	 * six cluster words to match boot state.
	 */
	for (i = 0; i < 3; i++) {
		u32 off = 0x0c + 4 * i;

		if (!(readl(s->cluster + off) & 0xf)) {
			writel(0x0f, s->cluster + off);
			readl_poll_timeout_atomic(s->cluster + off, v,
						  !(v & BIT(4)), 1, 5000);
			writel(0x2f, s->cluster + off);
		}
	}
	for (i = 0; i < 6; i++) {
		u32 cv = readl(s->cluster + 4 * i);

		if (cv & BIT(5))
			writel(cv, s->cluster + 4 * i);
	}
	t6031_disp_children_up(s);
	t6031_media_up(s);
	t6031.ptd_disp_cleared = 0;
	t6031.disp_ext_staged = false;
	t6031_mca_switch_restore(s);
	t6031.macos_on_staged = false;
	t6031.dart_sep_staged = false;
	t6031.pcie_host_owned = false;

	/* AP_TMM only returns ON after a genuine deep sleep cycle. */
	s->deep_ran = FIELD_GET(PS_ACTUAL, readl(sleep_region_reg(s, T6031_PS_AP_TMM))) == 0xf;
	apple_sleep_set_wd2(s, WDT_SUSPEND_SECS);
	t6031.pmu_wake_pending = true;
}

static void t6031_sleep_pmu_wake(struct apple_sleep *s)
{
	u32 runtime;
	u8 ctl = 0, stage = 0xfe;
	int ret;

	if (!t6031.pmu_wake_pending)
		return;
	t6031.pmu_wake_pending = false;
	runtime = readl(s->spmi + SPMI_NOTIFY_ENABLE);
	ret = t6031_pmu_xfer(s, runtime & ~T6030_SPMI_DONE, T6030_SPMI_EXT_READL,
			     T6030_RTC_CTL, NULL, &ctl, 1);
	t6031_pmu_xfer(s, runtime & ~T6030_SPMI_DONE, T6030_SPMI_EXT_WRITEL, 0xf801,
		       &stage, NULL, 1);
	writel(runtime, s->spmi + SPMI_NOTIFY_ENABLE);
	t6031_last_pmu_reads(s);
	if (ret)
		dev_warn(s->dev, "T6031: PMU wake RTC control read failed (%d)\n", ret);
	else
		dev_dbg(s->dev, "T6031: PMU wake RTC control %#x\n", ctl);
}

static void t6031_sleep_finish(struct apple_sleep *s)
{
	if (s->region)
		s->region->attempt_active = false;
}

static const struct apple_sleep_gate_coproc t6031_gate_coprocs[] = {
	{ .path = "/soc/dcp@386c00000", .must_stop = true,
	  .ps = T6031_PS_DISP_CPU },
	{ .path = "/soc/dcp@306c00000", .must_stop = true,
	  .ps = T6031_PS_DISPEXT0_CPU },
	{ .path = "/soc/dma-controller@391c00000", .must_stop = true,
	  .ps = T6031_PS_SIO_CPU,
	  .explicit_run_index = true, .run_index = 0 },
	{ .path = "/soc/nvme@34dcc0000", .must_stop = true,
	  .ps = T6031_PS_ANS,
	  .explicit_run_index = true, .run_index = 1 },
	{ .path = "/soc/pmp@290700000", .must_stop = true,
	  .ps = T6031_PS_PMP,
	  .explicit_run_index = true, .run_index = 1 },
	{ .path = "/soc/sep@38a400000",
	  .ps = T6031_PS_SEP, .strict_unbound = true },
	{ .path = "/soc/mtp@2ac400000" },
	{ .path = "/soc/aop@2a8c00000" },
	{ .path = "/soc/smc@2a4400000" },
	{ .path = "/soc/gpu@40a400000", .must_stop = true,
	  .ps = T6031_PS_GFX },
};

static const struct apple_sleep_ops t6031_sleep_ops = {
	.deep_wfi_arm = t6031_deep_wfi_arm,
	.resume = cpu_resume,
	.aic_mask_all = aic_sleep_mask_all,
	.aic_ack = aic_sleep_ack,
	.aic_restore = aic_sleep_restore,
	.map_regs = t6031_sleep_map_regs,
	.begin = t6031_sleep_begin,
	.display_off = t6031_sleep_display_off,
	.before_enclave = t6031_sleep_before_enclave,
	.final_check = t6031_sleep_final_check,
	.prepare_regs = t6031_sleep_prepare_regs,
	.undo_regs = t6031_sleep_undo_regs,
	.after_ans = t6031_sleep_after_ans,
	.after_early = t6031_sleep_after_early,
	.commit_notice = t6031_sleep_commit_notice,
	.commit_regs = t6031_sleep_commit_regs,
	.pre_commit = t6031_sleep_pre_commit,
	.post_timer = t6031_sleep_post_timer,
	.wfi_again = t6031_sleep_wfi_again,
	.wake = t6031_sleep_wake,
	.pmu_wake = t6031_sleep_pmu_wake,
	.finish = t6031_sleep_finish,
	.cpu_prepare = t6030_sleep_cpu_prepare,
	.cpu_restore = t6030_sleep_cpu_restore,
};

static const struct apple_sleep_soc t6031_sleep_soc = {
	.ops = &t6031_sleep_ops,
	.smc_policy = &t6031_smc_policy,
	.untested = true,
	.derived = true,
	.early_context = true,
	.own_wake = true,
	.pen_deep = true,
	.early_cpu_wfi = true,
	.el1_wfi = true,
	.boot_wfi_delay_ms = 0,
	.wdt_wd1 = true,
	.gp_host_apart = true,
	.ans_retained_halted = true,
	.failed_stop_ends_sleep = true,
	.no_pmu_notes = true,
	.gate_fail_closed = true,
	.ps_aon_debug_switch = T6031_PS_AON_DEBUG_SWITCH,
	.wake_mask = T6031_WAKE_MASK,
	.wake_status = T6031_WAKE_STATUS,
	.wake_words = T6031_WAKE_WORDS,
	.wake_last_word = GENMASK(13, 0),
	.wake_names = t6031_wake_names,
	.nwake_names = ARRAY_SIZE(t6031_wake_names),
	.pmu_usid = 0xb,
	.pmu_sleep_reg = 0xf801,
	.pmu_sleep_val = 0x50,
	.spmi_notify_sleep = 0x2000001,
	.cpu_cluster_affinity = 1,
	.cpu_clusters = 3,
	.cpu_cores_per_cluster = 6,
	.cpu_start_first_bit = t6031_cpu_start_first,
	.cpu_start_every_cluster = true,
	.cpu_valid = t6031_sleep_cpu_valid,
	.cluster_cpu = { T6031_CLUSTER_E, T6031_CLUSTER_P0, T6031_CLUSTER_P1 },
	.ncluster_cpu = 3,
	.ndisp = 2,
	.regions = &t6031_region_profile,
	.ps = {
		.disp = {
			{ T6031_PS_DISP_CPU, T6031_PS_DISP_FE, T6031_PS_DISP_SYS },
			{ T6031_PS_DISPEXT0_CPU, T6031_PS_DISPEXT0_FE, T6031_PS_DISPEXT0_SYS },
		},
		.sio_cpu = T6031_PS_SIO_CPU,
		.sep = T6031_PS_SEP,
		.ap_tmm = T6031_PS_AP_TMM,
		.gpio = T6031_PS_GPIO,
		.ans = T6031_PS_ANS,
		.apcie_gp = T6031_PS_APCIE_GP,
		.apcie_sys_gp = T6031_PS_APCIE_SYS_GP,
		.apcie_st = T6031_PS_APCIE_ST,
		.apcie_sys_st = T6031_PS_APCIE_SYS_ST,
		.apcie_phy_sw = T6031_PS_APCIE_PHY_SW,
	},
	.gate_coprocs = t6031_gate_coprocs,
	.ngate_coprocs = ARRAY_SIZE(t6031_gate_coprocs),
	.gate_off = t6031_gate_off,
	.ngate_off = ARRAY_SIZE(t6031_gate_off),
};

#undef T6031_W
