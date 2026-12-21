/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/*
 * T8103 (M1): suspend-to-RAM through the PMGR's S2R timer. Included by sleep.c after the
 * other profiles, so every shared helper is in scope.
 *
 * At .prepare (0x87, after SEP's sleep and before the SMC's last keys) the coprocessors no
 * driver stops are idled and stopped, and the domains Linux leaves on that the sleep needs
 * off are lowered. The commit then steps the memory clock down, quiesces the memory
 * controller and cache, arms the AOP wake mask, parks the SoC clock muxes, quiesces the CPU
 * complexes, turns CPM power gating on, takes both CPU clusters' targets off, AUTO_ENABLE off
 * on three always-on words, clears SEP's power-gate wait, arms the watchdog and the PMU RTC
 * alarm's SPMI vector, and writes the S2R timer. The cores power down without retention
 * through CYC_OVRD and ACC_OVRD, after writing back their caches, as on the other
 * Firestorm/Icestorm SoCs. Based on the t6000 suspend-to-RAM reference by Andreas Fernandez.
 *
 * A timed wake is the PMU RTC's alarm (wake source 54), set by its RTC driver.
 */

/* "wake": five mask words, then five status words */
#define T8103_WAKE_MASK		0x08
#define T8103_WAKE_STATUS	0x1c
#define T8103_WAKE_WORDS	5

/* "clk-mux": the SoC clock muxes, parked in this order */
#define T8103_MUX_PARK_VAL	0x80100000U
#define T8103_MUX_BUSY		BIT(30)
#define T8103_MUX_TIMEOUT_US	192000
/* The SoC clock muxes: 40 words from here in the clock block */
#define T8103_MUX_SOC		0x40100

/* "ps": the CPM power gating, the CPU clusters and the SEP power-gate wait */
#define T8103_CPM_GATING	BIT(31)
#define T8103_CLUSTER_E		0x18000
#define T8103_CLUSTER_P		0x18004
#define T8103_CLUSTER_BUSY	BIT(4)
#define T8103_SEP_PG		0x4c200
#define T8103_SEP_PG_WAIT	BIT(2)
/* SEP's own power state word, and how long commit polls self-gating before fallback */
#define T8103_SEP_PS		0xc00
#define T8103_SEP_GATE_US	500000

/* "ps-aon": the S2R timer, the commit */
#define T8103_S2R_TIMER		0x44000

/* "spmi" (nub, gen 1): vector enable words from +0x20, the PMU RTC alarm is vector 2 */
#define T8103_SPMI_VEC_ENABLE	0x20
#define T8103_SPMI0_VEC1_ENABLE	0x24
#define T8103_SPMI_VEC_RTC	BIT(2)
#define T8103_SPMI0_VEC1_BAT	BIT(30)
#define T8103_SPMI_VEC_ACK	0x60
#define T8103_SPMI0_VEC1_ACK	0x64
#define T8103_SPMI1		0x23d0e1300ULL
#define T8103_SPMI1_VEC0_ENABLE	0x20
#define T8103_SPMI1_VEC0_ACK	0x60
#define T8103_SPMI1_VEC0_SIM	BIT(2)
#define T8103_SPMI_WAKE_EN	0x38
#define T8103_SPMI_WAKE_ACK	0x78
/*
 * The reply notification is vector 192 here, as on t6000: its enable and ack words are the
 * seventh, not gen 1's ninth.
 */
#define T8103_SPMI_NOTIFY_ENABLE	(0x20 + 4 * (192 / 32))
#define T8103_SPMI_NOTIFY_ACK		(0x60 + 4 * (192 / 32))
#define T8103_SPMI_EXT_WRITEL	0x30

/* Second watchdog register block cleared alongside wdt at commit */
#define T8103_WDT_EXTRA		0x23d2b8000ULL

/* The PMU's boot-stage byte: 0x50 while the AP sleeps */
#define T8103_PMU_USID		0xf
#define T8103_PMU_BOOT_STAGE	0x9f01
#define T8103_PMU_STAGE_SLEEP	0x50
/* The watchdog from the commit to the wake, and from the wake to .end */
#define T8103_WDT_COMMIT_SECS	60
#define T8103_WDT_RESUME_SECS	35

/* "wake": word 0 bit 0 keeps DRAM up through the sleep (SLP_DDR) */
#define T8103_WAKE_SLP_DDR	0x00
#define T8103_WAKE_SLP_DDR_ON	BIT(0)

/* Each core's external debug block: 1 MiB apart, the clusters 16 MiB apart */
#define T8103_ED		0x210010000ULL
#define T8103_ED_CORE		0x100000ULL
#define T8103_ED_CLUSTER	0x1000000ULL

/* Per-core power-down controls */
#define T8103_CYC_OVRD			sys_reg(3, 5, 15, 5, 0)
#define T8103_CYC_DISABLE_WFI_RET	BIT_ULL(0)
#define T8103_CYC_FIQ_MODE		GENMASK_ULL(21, 20)
#define T8103_CYC_IRQ_MODE		GENMASK_ULL(23, 22)
#define T8103_CYC_WFI_MODE		GENMASK_ULL(25, 24)
#define T8103_ACC_OVRD			sys_reg(3, 5, 15, 6, 0)
#define T8103_PMCR0			sys_reg(3, 1, 15, 0, 0)
#define T8103_ACC_PWR_DN_SRM		GENMASK_ULL(14, 13)
#define T8103_ACC_DIS_L2_FLUSH		GENMASK_ULL(16, 15)
#define T8103_ACC_TRAIN_DOWN_LINK	GENMASK_ULL(18, 17)
#define T8103_ACC_POWER_DOWN_CPM	GENMASK_ULL(26, 25)
#define T8103_ACC_DISABLE_PIO_ON_WFI	BIT_ULL(32)
#define T8103_ACC_DEEP_SLEEP		BIT_ULL(34)

/* Apple Silicon HID4/EHID4 data cache maintenance disable bits (icestorm/firestorm) */
#define T8103_SYS_HID4			sys_reg(3, 0, 15, 4, 0)
#define T8103_SYS_EHID4			sys_reg(3, 0, 15, 4, 1)
#define T8103_HID4_DISABLE_DC_MVA	BIT_ULL(11)
#define T8103_HID4_DISABLE_DC_SW_L2	BIT_ULL(44)
#define T8103_HID4_DC_MASK		(T8103_HID4_DISABLE_DC_MVA | T8103_HID4_DISABLE_DC_SW_L2)
#define T8103_MPIDR_P_CORE		BIT_ULL(16)

static __always_inline bool t8103_is_pcore(void)
{
	return !!(read_sysreg(mpidr_el1) & T8103_MPIDR_P_CORE);
}

static __always_inline u64 t8103_read_hid4(bool pcore)
{
	return pcore ? read_sysreg_s(T8103_SYS_HID4)
		     : read_sysreg_s(T8103_SYS_EHID4);
}

static __always_inline void t8103_write_hid4(bool pcore, u64 val)
{
	if (pcore)
		write_sysreg_s(val, T8103_SYS_HID4);
	else
		write_sysreg_s(val, T8103_SYS_EHID4);
	isb();
}

static __always_inline void t8103_clean_range_slc(unsigned long start, unsigned long end)
{
	unsigned long line = 4UL << ((read_sysreg(ctr_el0) >> 16) & 0xf);
	unsigned int dpb = read_sysreg(id_aa64isar1_el1) & 0xf;
	unsigned long addr = start & ~(line - 1);

	if (dpb >= 2) {
		for (; addr < end; addr += line)
			asm volatile("sys #3, c7, c13, #1, %0" : : "r"(addr) : "memory");
	} else if (dpb >= 1) {
		for (; addr < end; addr += line)
			asm volatile("sys #3, c7, c12, #1, %0" : : "r"(addr) : "memory");
	} else {
		for (; addr < end; addr += line)
			asm volatile("dc civac, %0" : : "r"(addr) : "memory");
	}
	/* Order cache clean past PoC/PoP before re-enabling HID4 overrides. */
	dsb(sy);
}

/*
 * Register-only dc csw across all implemented data/unified cache levels
 * (L1 + L2 on T8103). Must run with HID4/EHID4 DISABLE_DC_SW_L2 cleared so
 * set/way L2 maintenance instructions are not ignored as NOPs.
 */
static __always_inline void t8103_dcache_clean_all_levels(void)
{
	u64 r_clidr, r_ccidx, r_lvl, r_ctype, r_ccsidr, r_lshift;
	u64 r_way, r_mset, r_wshift, r_set, r_tmp;

	asm volatile("dsb sy\n\t"
		"mrs %[clidr], clidr_el1\n\t"
		"mrs %[ccidx], id_aa64mmfr2_el1\n\t"
		"ubfx %[ccidx], %[ccidx], #20, #4\n\t"
		"mov %[lvl], #0\n\t"
		"1:\n\t"
		"cmp %[lvl], #7\n\t"
		"b.hs 5f\n\t"
		"add %[tmp], %[lvl], %[lvl], lsl #1\n\t"
		"lsr %[ctype], %[clidr], %[tmp]\n\t"
		"and %[ctype], %[ctype], #7\n\t"
		"cbz %[ctype], 5f\n\t"
		"cmp %[ctype], #2\n\t"
		"b.lo 4f\n\t"
		"cmp %[ctype], #4\n\t"
		"b.hi 4f\n\t"
		"lsl %[tmp], %[lvl], #1\n\t"
		"msr csselr_el1, %[tmp]\n\t"
		"isb\n\t"
		"mrs %[ccsidr], ccsidr_el1\n\t"
		"and %[lshift], %[ccsidr], #7\n\t"
		"add %[lshift], %[lshift], #4\n\t"
		"cbnz %[ccidx], 20f\n\t"
		"ubfx %[way], %[ccsidr], #3, #10\n\t"
		"ubfx %[mset], %[ccsidr], #13, #15\n\t"
		"b 21f\n\t"
		"20:\n\t"
		"ubfx %[way], %[ccsidr], #3, #21\n\t"
		"ubfx %[mset], %[ccsidr], #32, #24\n\t"
		"21:\n\t"
		"clz %w[wshift], %w[way]\n\t"
		"2:\n\t"
		"mov %[set], %[mset]\n\t"
		"lsl %[ctype], %[way], %[wshift]\n\t"
		"orr %[ctype], %[ctype], %[lvl], lsl #1\n\t"
		"3:\n\t"
		"lsl %[tmp], %[set], %[lshift]\n\t"
		"orr %[tmp], %[ctype], %[tmp]\n\t"
		"dc csw, %[tmp]\n\t"
		"subs %[set], %[set], #1\n\t"
		"b.ge 3b\n\t"
		"subs %[way], %[way], #1\n\t"
		"b.ge 2b\n\t"
		"dsb sy\n\t"
		"4:\n\t"
		"add %[lvl], %[lvl], #1\n\t"
		"b 1b\n\t"
		"5:\n\t"
		"msr csselr_el1, xzr\n\t"
		"dsb sy\n\t"
		"isb\n\t"
		: [clidr] "=&r"(r_clidr),
		  [ccidx] "=&r"(r_ccidx),
		  [lvl] "=&r"(r_lvl),
		  [ctype] "=&r"(r_ctype),
		  [ccsidr] "=&r"(r_ccsidr),
		  [lshift] "=&r"(r_lshift),
		  [way] "=&r"(r_way),
		  [mset] "=&r"(r_mset),
		  [wshift] "=&r"(r_wshift),
		  [set] "=&r"(r_set),
		  [tmp] "=&r"(r_tmp)
		:
		: "cc", "memory");
}

/* The valid sources in each wake mask word */
static const u32 t8103_wake_valid[T8103_WAKE_WORDS] = {
	0xffffffff, 0xffffffff, 0xffffffff, 0xffffffff, 0x03ffffff,
};

/*
 * The mask the platform keeps at every sleep, as macOS sets it (a set bit masks): the AOP, NUB
 * (the wake timer, the watchdog, SPMI0 SW3), SMC and ATC port sources left on.
 */
static const u32 t8103_wake_platform[T8103_WAKE_WORDS] = {
	0xf3ffafff, 0xffb97eff, 0xfffdeffe, 0xffffffff, 0x03ffff87,
};

static const u32 t8103_mux_park[] = { 0x40140, 0x40144, 0x40148, 0x4014c, 0x40154 };

/* The always-on words whose AUTO_ENABLE goes off for the sleep, in this order */
static const u32 t8103_auto_off[] = { 0x1c8, 0x1c0, 0x1d0 };

static const u32 t8103_cpm[] = { 0x1c080, 0x1c088 };

static const u32 t8103_cluster[] = { T8103_CLUSTER_E, T8103_CLUSTER_P };

/*
 * The CPU complexes' and voltage monitors' quiesce, as macOS runs it between the mux park and
 * CPM gating: per cluster the energy accumulator, the
 * fixed-frequency PLL relock and three throttlers off; the DCS, GFX, DISP and SOC voltage
 * monitors off, each waited idle; then each cluster's APSC off, waited. ACC blocks at
 * 0x210e20000 (E) and 0x211e20000 (P).
 */
#define T8103_ACC_E		0x210e20000ULL
#define T8103_ACC_P		0x211e20000ULL
#define T8103_ACC_LEN		0x30000
#define T8103_ACC_DVFS		0x00020
#define T8103_ACC_DVFS_RELOCK	BIT_ULL(42)
#define T8103_ACC_DVFS_APSC_OFF	BIT_ULL(22)
#define T8103_ACC_DVFS_PENDING	BIT_ULL(7)
#define T8103_ACC_AMX_THRTL	0x20250
#define T8103_ACC_LLC_THRTL	0x20240
#define T8103_ACC_PPT_THRTL	0x28400
#define T8103_ACC_ENERGY	0x28080
#define T8103_ACC_ENERGY_EN	(BIT_ULL(63) | BIT_ULL(61))
#define T8103_THRTL_EN		BIT_ULL(63)
/* In "ps": DCS, GFX, DISP, SOC, in macOS's order; idle at +0x3e0 bit 1 */
static const u32 t8103_tvm[] = { 0x48400, 0x48800, 0x48c00, 0x48000 };
#define T8103_TVM_EN		BIT(0)
#define T8103_TVM_IDLE_OFF	0x3e0
#define T8103_TVM_BUSY		BIT(1)
#define T8103_QUIESCE_US	10000
static const u32 t8103_acc_thrtl[] = { T8103_ACC_AMX_THRTL, T8103_ACC_LLC_THRTL,
				       T8103_ACC_PPT_THRTL };

/*
 * The PMP: the boot loader starts its firmware and no Linux driver owns it here, and a commit
 * with it running resets the SoC (as T8140 found). Idled over its RTKit management endpoint,
 * then its CPU stopped; its domains stay on. The SIO and the display coprocessors likewise.
 */
#define T8103_PMP_ASC		0x23bc00000ULL
#define T8103_PMP_MBOX		0x23bc08000ULL
#define T8103_SIO_ASC		0x236400000ULL
#define T8103_SIO_MBOX		0x236408000ULL
#define T8103_DCP_MBOX		0x231c08000ULL
#define T8103_DCPEXT_ASC	0x271c00000ULL
#define T8103_DCPEXT_MBOX	0x271c08000ULL
/* The display coprocessors' CPU power words, in "ps" */
#define T8103_DISP0_CPU_PS	0x10018
#define T8103_DISPEXT_CPU_PS	0x378
#define T8103_ASC_CPU_CONTROL	0x44
#define T8103_ASC_CPU_RUN	BIT(4)
#define T8103_ASC_CPU_STATUS	0x48
#define T8103_ASC_CPU_IDLE	GENMASK(1, 0)
#define T8103_MBOX_A2I_CONTROL	0x110
#define T8103_MBOX_I2A_CONTROL	0x114
#define T8103_MBOX_FULL		BIT(16)
#define T8103_MBOX_EMPTY	BIT(17)
#define T8103_MBOX_RECV_ENABLE	BIT(0)
#define T8103_MBOX_A2I_SEND0	0x800
#define T8103_MBOX_A2I_SEND1	0x808
#define T8103_MBOX_I2A_RECV0	0x830
#define T8103_MBOX_I2A_RECV1	0x838
#define T8103_RTKIT_TYPE	GENMASK_ULL(59, 52)
#define T8103_RTKIT_SET_IOP_PWR	6
#define T8103_RTKIT_IOP_PWR_ACK	7
#define T8103_RTKIT_PWR		GENMASK_ULL(15, 0)
#define T8103_RTKIT_PWR_IDLE	0x201
#define T8103_PMP_ACK_US	200000
#define T8103_PMP_IDLE_US	10000

/* AGX fabric tunables programmed by the boot loader; lost when ps_gfx powers off. */
#define T8103_AGX_FABRIC	0x205000000ULL
static const u32 t8103_agx_regs[] = { 0x30, 0x34, 0x400, 0x600, 0x738, 0x798, 0x800 };

/*
 * ANS2 AFC-AIU fabric tunables programmed by the boot loader; lost across deep
 * sleep, leaving ps_ans2 unable to auto-power-gate until restored.
 */
#define T8103_PS_ANS2		0x3f0
#define T8103_ANS_FABRIC	0x279000000ULL
static const u32 t8103_ans_regs[] = {
	0x0, 0x38, 0x3c, 0x1400, 0x1600, 0x1738, 0x1798, 0x17f8, 0x1900,
};

/*
 * CLK_PERF_DCS (T8103_DCS_PERF) holds the memory clock's performance state: target in bits 3:0,
 * busy in bit 31. Moving it by more than one state in a single write leaves memory unusable on
 * this SoC, while single steps don't. The SoC's own sleep entry moves it to T8103_DCS_SLEEP in
 * one write and its wake leaves it at T8103_DCS_WAKE, so it is stepped down to the sleep state
 * before the commit and back up after the wake, one state at a time.
 */
#define T8103_DCS_PERF		0x23b05c000ULL
#define T8103_DCS_SLEEP		4
#define T8103_DCS_WAKE		5

u32 apple_sleep_perf_step(void __iomem *reg, u32 state);

/* Single steps to @target, each finished before the next. Returns false if one didn't finish. */
static bool t8103_dcs_step_to(void __iomem *reg, unsigned int target, u32 *last)
{
	unsigned int cur = readl(reg) & 0xf;
	u32 v = 0;

	while (cur != target) {
		cur = cur < target ? cur + 1 : cur - 1;
		v = apple_sleep_perf_step(reg, cur);
		if (v & BIT(31)) {
			*last = v;
			return false;
		}
	}
	*last = readl(reg);
	return true;
}

/*
 * Domains genpd keeps on for an unbound consumer (sync_state) or stopped display/USB/PCIe blocks
 * that macOS has off at its commit. Lowered children-before-parents after every stop.
 */
static const u32 t8103_commit_off[] = {
	0x3f8,		/* 0: gfx */
	0x10018,	/* 1: disp0_cpu0 */
	0x360,		/* 2: disp0_fe */
	0x378,		/* 3: dispext_cpu0 */
	0x368,		/* 4: dispext_fe */
	0x450,		/* 5: atc1_pcie */
	0x448,		/* 6: atc1_common */
	0x428,		/* 7: atc0_pcie */
	0x420,		/* 8: atc0_common */
	0x350,		/* 9: rmx (parent of disp0_fe, dispext_fe) */
	0x3d8,		/* 10: pmp (parent of gfx, disp0_fe, dispext_fe) */
	0x3e8,		/* 11: apcie_gp */
	0x348,		/* 12: apcie (parent of apcie_gp) */
	0x1a0,		/* 13: pcie_ref (parent of apcie) */
	0x130,		/* 14: gpio (retained at commit; offset checked by KUnit) */
};

#define T8103_COMMIT_OFF_APCIE_START	11
/*
 * The display front ends' parents (pmp, rmx): genpd still counts them on after the wake, so
 * nothing else raises them, and the DCP driver's power-up of DISP0 hangs without them. Put
 * back as the commit found them, pmp first.
 */
#define T8103_COMMIT_OFF_GFX		0
#define T8103_COMMIT_OFF_PMP		10
#define T8103_COMMIT_OFF_RMX		9

/* The PMGR's fabric bridge blocks: +0x14=1, +0x2bc=1,2,4 before their domain powers off */
static const struct {
	u64 pa;
	u32 ps_off;
} t8103_bridges[] = {
	{ 0x205008000ULL, 0x3f8 },	/* reg[40]: gfx */
	{ 0x232008000ULL, 0x360 },	/* reg[39]: disp0_fe */
	{ 0x272008000ULL, 0x368 },	/* reg[44]: dispext_fe */
	{ 0x68c008000ULL, 0x348 },	/* reg[41]: apcie */
};

#define T8103_BRIDGE_SIO	0x234008000ULL
#define T8103_BRIDGE_ANS	0x279008000ULL
#define T8103_BRIDGE_8014	0x014
#define T8103_BRIDGE_82BC	0x2bc
#define T8103_ACC_QUIESCE_660	0x660
#define T8103_CLUSTER_STATE0	0x38004
#define T8103_CLUSTER_STATE1	0x38008

/* pmgr_mini (ps_aon) domains left on by USB/debug/msg that must go off */
static const u32 t8103_aon_commit_off[] = {
	0x98,		/* 0: atc0_usb */
	0xa0,		/* 1: atc1_usb */
	0x88,		/* 2: atc0_usb_aon */
	0x90,		/* 3: atc1_usb_aon */
	0xb8,		/* 4: debug_usb */
	0xc0,		/* 5: debug_auth */
	0x58,		/* 6: debug */
	0x78,		/* 7: msg */
};

/*
 * Domains that may remain powered at sleep entry because an enabled but unbound
 * peripheral node (aes, jpeg0/1, ave_dma) keeps PMGR sync_state() pending.
 * Children precede parents so lowering turns children off first and reverse
 * restore raises parents first. fpwm0 is in t8103_cg_commit_off and dwi is
 * always-on, so neither is listed here.
 */
static const struct apple_sleep_word t8103_stray[] = {
	{ "aes", 0x238 }, { "jpg", 0x3c0 }, { "venc_me1", 0x8020 }, { "venc_me0", 0x8018 },
	{ "venc_pipe5", 0x8010 }, { "venc_pipe4", 0x8008 }, { "venc_dma", 0x8000 },
	{ "venc_sys", 0x408 },
	{ "mipi_dsi", 0x3b8 }, { "dispdfr_be", 0x3b0 }, { "dispdfr_fe", 0x3a8 },
};

/* Clock-gated ps domains (0x244) Linux leaves at actual 4, lowered to 0 as macOS has them */
static const u32 t8103_cg_commit_off[] = {
	0x118,		/* 0: soc_spmi0 */
	0x120,		/* 1: soc_spmi1 */
	0x128,		/* 2: soc_spmi2 */
	0x148,		/* 3: pms_fpwm0 */
	0x150,		/* 4: pms_fpwm1 */
	0x158,		/* 5: pms_fpwm2 */
	0x160,		/* 6: pms_fpwm3 */
	0x168,		/* 7: pms_fpwm4 */
	0x1a8,		/* 8: aft0 */
	0x1b0,		/* 9: devc0_ivdmc */
	0x1d8,		/* 10: fpwm0 */
	0x1e8,		/* 11: fpwm2 */
};

/*
 * The memory cache (SLC): its ways off before the CPU complexes' quiesce, as macOS has it,
 * and back on at the wake. Broadcast control at 0x200100000, the four planes
 * at 0x200000000 + 0x40000 * p; each plane reports its ways at +0x1c04 bits 14:10 and 9:5.
 */
#define T8103_MCC_BCAST		0x200100000ULL
#define T8103_MCC_BCAST_A	0x0c
#define T8103_MCC_BCAST_B	0x14
#define T8103_MCC_AMCNP_ERR	0x55000
#define T8103_MCC_PLANES	0x200000000ULL
#define T8103_MCC_NPLANES	4
#define T8103_MCC_STRIDE	0x40000
#define T8103_MCC_WAYS		0x1c00
#define T8103_MCC_WAYS_STATUS	0x1c04
#define T8103_MCC_WAYS_A	GENMASK(14, 10)
#define T8103_MCC_WAYS_B	GENMASK(9, 5)
#define T8103_MCC_SLEEP_CFG	0x14004
#define T8103_MCC_ERR_EN0	0x21000
#define T8103_MCC_ERR_EN1	0x21008
#define T8103_MCC_GATE0		0x24000
#define T8103_MCC_GATE1		0x24008
#define T8103_MCC_TIMEOUT_US	100000

/* DCS channels, 8 x 0x40000 from 0x200200000 */
#define T8103_DCS_BASE		0x200200000ULL
#define T8103_DCS_NCHAN		8
#define T8103_DCS_STRIDE	0x40000
#define T8103_DCS_CTL		0x00c
#define T8103_DCS_CTL_LP	0x1100
#define T8103_DCS_GATE		0x584
#define T8103_DCS_ERR_EN	0x7a0
#define T8103_DCS_LP_DBC	0xdbc
#define T8103_DCS_LP_DC4	0xdc4

/*
 * NCO channels 0..4 clock the externally-clocked MCA PMGR domains (ps_mca0..5). The SoC sleep
 * entry sequence writes and polls those domains; if a channel's enable bit was cleared after
 * an audio stream closed, the PMGR transition hangs busy and resets the SoC. Enable any
 * disabled channel across the commit and turn it back off on wake.
 */
#define T8103_NCO		0x23b044000ULL
#define T8103_NCO_CHANS		5
#define T8103_NCO_STRIDE	0x4000
#define T8103_NCO_CTRL_EN	BIT(31)

/* AIC: each CPU's IPI mask set at +0x5024 and its status at +0x5004, 0x80 per CPU */
#define T8103_AIC_CPU		0x23b105000ULL
#define T8103_AIC_CPU_STRIDE	0x80
#define T8103_AIC_CPU_STATUS	0x04
#define T8103_AIC_CPU_MASK_SET	0x24
#define T8103_AIC_CPU_MASK_CLR	0x28
#define T8103_AIC_CPU_PENDING	GENMASK(18, 16)
#define T8103_AIC_IPI_MASK	0x80000001
#define T8103_AIC_CPUS		8

/* Always-on domains meant to run with AUTO_ENABLE that the boot loader leaves without it */
static const u32 t8103_ps_boot_auto[] = {
	0x100, /* sbr */
	0x138, /* pms_busif */
	0x140, /* pms */
	0x1b8, /* imx */
	0x2f8, /* mcc */
	0x300, /* dcs0 */
	0x308, /* dcs2 */
	0x310, /* dcs1 */
	0x318, /* dcs3 */
	0x320, /* dcs4 */
	0x328, /* dcs6 */
	0x330, /* dcs5 */
	0x338, /* dcs7 */
	0x340, /* smx */
	0x3e0, /* pms_sram */
};

static const u32 t8103_aon_boot_auto[] = {
	0x60,  /* nub_spmi0 */
	0x68,  /* nub_spmi1 */
	0x70,  /* nub_aon */
	0xa8,  /* nub_fabric */
	0xb0,  /* nub_sram */
};

static const struct {
	u32 off;
	unsigned int count;
} t8103_mcc_pmu_ctl[] = {
	{ 0x27000, 14 },
	{ 0x67000, 14 },
	{ 0xa7000, 2 },
};

static struct t8103_sleep {
	void __iomem *mcc_bcast, *mcc_planes, *dcs, *aic_cpu, *nco;
	void __iomem *wdt_extra, *spmi1, *bridge_sio, *bridge_ans;
	void __iomem *bridges[ARRAY_SIZE(t8103_bridges)];
	u8 nco_forced;
	/* The SoC clock muxes from T8103_MUX_SOC at the commit, and those the wake put back */
	u32 mux_snap[40];
	u64 mux_fixed;
	u32 slc_ways, aic_ipi_mask[T8103_AIC_CPUS];
	u32 amcnp_err_saved, mcc_14004_saved, dcs_584_saved;
	u64 mcc_24000_saved, mcc_24008_saved;
	u32 amcc_err0_saved[T8103_MCC_NPLANES], amcc_err1_saved[T8103_MCC_NPLANES];
	u32 dcs_ctl_saved[T8103_DCS_NCHAN], dcs_err_saved[T8103_DCS_NCHAN];
	u32 dcs_dc4_saved[T8103_DCS_NCHAN], dcs_dbc_saved[T8103_DCS_NCHAN];
	bool dcs_quiesced;
	u8 slc_result, aic_result;
	void __iomem *pmp_asc, *pmp_mbox, *sio_asc, *sio_mbox;
	void __iomem *dcp_mbox, *dcpext_asc, *dcpext_mbox;
	void __iomem *agx_fabric;
	u32 agx_saved[ARRAY_SIZE(t8103_agx_regs)];
	bool agx_saved_valid;
	void __iomem *ans_fabric;
	u32 ans_ps_saved;
	u32 ans_saved[ARRAY_SIZE(t8103_ans_regs)];
	bool ans_saved_valid;
	int ans_wake_err;
	int gfx_wake_err;
	/* Each coprocessor's stop result */
	bool pmp_bound;
	bool aop_bound;
	u8 pmp_result, sio_result, dcp_result, dcpext_result;
	/* The t8103_commit_off and t8103_cg_commit_off words found or taken off */
	u16 commit_off, cg_commit_off;
	/* The t8103_commit_off words this commit lowered, as it found them */
	u16 commit_lowered;
	u32 commit_saved[ARRAY_SIZE(t8103_commit_off)];
	u8 aon_lowered;
	u32 aon_saved[ARRAY_SIZE(t8103_aon_commit_off)];
	u32 cg_saved[ARRAY_SIZE(t8103_cg_commit_off)];
	/* The quiesce's blocks, what it found there, and whether it ran */
	void __iomem *acc[2];
	void __iomem *ed[2][4];
	u64 acc_660[2], acc_dvfs[2], acc_energy[2], acc_thrtl[2][ARRAY_SIZE(t8103_acc_thrtl)];
	u32 tvm[ARRAY_SIZE(t8103_tvm)];
	u32 cluster_state_saved[2];
	bool quiesced;
	unsigned int quiesce_timeouts;
	/* The sources apple,wake-enable leaves on, by mask word */
	u32 wanted[T8103_WAKE_WORDS];
	struct platform_device *gpu;
	struct platform_device *pmp;
	struct platform_device *aop;

	/* As prepare_regs found them, for the wake */
	bool saved;
	u32 wake_mask[T8103_WAKE_WORDS];
	u32 wake_slp_ddr;
	bool wake_slp_ddr_changed;
	u32 mux[ARRAY_SIZE(t8103_mux_park)];
	void __iomem *dcs_perf;
	u32 dcs_perf_saved;
	u32 dcs_perf_down_val, dcs_perf_wake_val, dcs_perf_up_val;
	bool dcs_perf_down, dcs_perf_down_ok, dcs_perf_up_ok;
	u32 auto_word[ARRAY_SIZE(t8103_auto_off)];
	u32 cpm[ARRAY_SIZE(t8103_cpm)];
	u32 cluster[ARRAY_SIZE(t8103_cluster)];
	u32 sep_pg;
	u32 spmi_vec, spmi0_vec1, spmi1_vec0;

	/* This attempt: the commit's results, read back at the wake and reported once */
	bool attempt, committed, sep_pg_cleared;
	int sep_ps_gated;
	u32 sep_ps;
	u32 wake_entry[T8103_WAKE_WORDS];
	u8 mux_timeouts;
	int cluster_wake_ret[ARRAY_SIZE(t8103_cluster)];
	u8 mux_wake_timeouts;
	/* Every interrupt line masked once for this commit (E14 before the timer) */
	bool aic_masked;
} t8103_sleep;

/*
 * A one-byte PMU write on nub-spmi0 by hand, in the commit, where nothing else talks SPMI: its
 * reply notification masked, a stale reply read first, the command and its data, the reply
 * checked, nothing left in the FIFO, the notification acknowledged and its enable put back.
 */
static int t8103_pmu_write(struct apple_sleep *s, u16 address, u8 val)
{
	u32 enable, status, reply, command = T8103_SPMI_EXT_WRITEL;
	unsigned int i;
	int ret = 0;

	enable = readl(s->spmi + T8103_SPMI_NOTIFY_ENABLE);
	writel(enable & ~SPMI_NOTIFY_REPLY, s->spmi + T8103_SPMI_NOTIFY_ENABLE);
	for (i = 0; i < SPMI_DRAIN_MAX && !(readl(s->spmi + SPMI_STATUS) & SPMI_STATUS_RX_EMPTY);
	     i++)
		readl(s->spmi + SPMI_REPLY);

	writel(command | FIELD_PREP(SPMI_CMD_USID, T8103_PMU_USID) | (u32)address << 16 |
	       SPMI_CMD_ACTIVE, s->spmi + SPMI_CMD);
	writel(val, s->spmi + SPMI_CMD);

	if (readl_poll_timeout_atomic(s->spmi + SPMI_STATUS, status,
				      !(status & SPMI_STATUS_RX_EMPTY), 1, 1000)) {
		ret = -ETIMEDOUT;
		goto out;
	}
	reply = readl(s->spmi + SPMI_REPLY);
	if ((reply & 0xff) != command || ((reply >> 8) & 0x7f) != T8103_PMU_USID ||
	    !(reply & SPMI_CMD_ACTIVE))
		ret = -EIO;
out:
	if (ret)
		udelay(SPMI_POLL_US / 10);
	for (i = 0; i < SPMI_DRAIN_MAX && !(readl(s->spmi + SPMI_STATUS) & SPMI_STATUS_RX_EMPTY);
	     i++)
		readl(s->spmi + SPMI_REPLY);
	writel(1, s->spmi + T8103_SPMI_NOTIFY_ACK);
	writel(enable, s->spmi + T8103_SPMI_NOTIFY_ENABLE);
	return ret;
}

static bool t8103_sleep_cpu_valid(u64 mpidr)
{
	/* E cores 0.0.n, P cores 1.1.n */
	return !(mpidr & ~MPIDR_HWID_BITMASK) && !MPIDR_AFFINITY_LEVEL(mpidr, 3) &&
	       MPIDR_AFFINITY_LEVEL(mpidr, 1) == MPIDR_AFFINITY_LEVEL(mpidr, 2);
}

/* Each core's power-down controls as Linux has them, back after a refusal or a reset */
struct t8103_cpu_control {
	u64 cyc, acc;
	bool saved;
};

static DEFINE_PER_CPU(struct t8103_cpu_control, t8103_cpu_control);

static int t8103_sleep_cpu_prepare(u64 mpidr)
{
	struct t8103_cpu_control *c = this_cpu_ptr(&t8103_cpu_control);

	if (!is_kernel_in_hyp_mode())
		return -EOPNOTSUPP;
	if (!c->saved) {
		c->cyc = read_sysreg_s(T8103_CYC_OVRD);
		c->acc = read_sysreg_s(T8103_ACC_OVRD);
		c->saved = true;
	}
	return 0;
}

static void t8103_sleep_cpu_restore(u64 mpidr)
{
	struct t8103_cpu_control *c = this_cpu_ptr(&t8103_cpu_control);

	if (!c->saved)
		return;
	if (read_sysreg_s(T8103_ACC_OVRD) != c->acc)
		write_sysreg_s(c->acc, T8103_ACC_OVRD);
	if (read_sysreg_s(T8103_CYC_OVRD) != c->cyc)
		write_sysreg_s(c->cyc, T8103_CYC_OVRD);
	isb();
	c->saved = false;
}

/*
 * void t8103_cpu_off(u64 cyc_ovrd, u64 acc_ovrd): a core's last instructions.
 * Turn the data cache off, walk all CLIDR_EL1 cache levels (with CCIDX geometry
 * decoding: dc cisw on L1, dc csw on shared L2+), turn off timers, write the
 * power-down controls, and execute WFI until power drops. Never returns.
 */
asm(
"	.pushsection .text, \"ax\"\n"
"	.type	t8103_cpu_off, %function\n"
"t8103_cpu_off:\n"
"	msr	daifset, #0xf\n"
"	mrs	x3, sctlr_el1\n"
"	bic	x3, x3, #(1 << 2)\n"
"	msr	sctlr_el1, x3\n"
"	isb\n"
"	dsb	sy\n"
"	mrs	x3, clidr_el1\n"
"	mrs	x4, id_aa64mmfr2_el1\n"
"	ubfx	x4, x4, #20, #4\n"
"	mov	x5, #0\n"
"1:	cmp	x5, #7\n"
"	b.hs	5f\n"
"	add	x6, x5, x5, lsl #1\n"
"	lsr	x7, x3, x6\n"
"	and	x7, x7, #7\n"
"	cbz	x7, 5f\n"
"	cmp	x7, #2\n"
"	b.lo	4f\n"
"	cmp	x7, #4\n"
"	b.hi	4f\n"
"	lsl	x6, x5, #1\n"
"	msr	csselr_el1, x6\n"
"	isb\n"
"	mrs	x8, ccsidr_el1\n"
"	and	x9, x8, #7\n"
"	add	x9, x9, #4\n"
"	cbnz	x4, 20f\n"
"	ubfx	x10, x8, #3, #10\n"
"	ubfx	x11, x8, #13, #15\n"
"	b	21f\n"
"20:	ubfx	x10, x8, #3, #21\n"
"	ubfx	x11, x8, #32, #24\n"
"21:	clz	w12, w10\n"
"2:	mov	x13, x11\n"
"	lsl	x14, x10, x12\n"
"	orr	x14, x14, x5, lsl #1\n"
"3:	lsl	x15, x13, x9\n"
"	orr	x15, x14, x15\n"
"	cbnz	x5, 30f\n"
"	dc	cisw, x15\n"
"	b	31f\n"
"30:	dc	csw, x15\n"
"31:	subs	x13, x13, #1\n"
"	b.ge	3b\n"
"	subs	x10, x10, #1\n"
"	b.ge	2b\n"
"	dsb	sy\n"
"4:	add	x5, x5, #1\n"
"	b	1b\n"
"5:	msr	csselr_el1, xzr\n"
"	dsb	sy\n"
"	isb\n"
"	msr	cntp_ctl_el0, xzr\n"
"	msr	cntv_ctl_el0, xzr\n"
"	mrs	x3, CurrentEL\n"
"	cmp	x3, #(2 << 2)\n"
"	b.ne	6f\n"
"	msr	s3_5_c14_c2_1, xzr\n"	/* CNTP_CTL_EL02 */
"	msr	s3_5_c14_c3_1, xzr\n"	/* CNTV_CTL_EL02 */
"6:	msr	s3_5_c15_c6_0, x1\n"	/* ACC_OVRD */
"	msr	s3_5_c15_c5_0, x0\n"	/* CYC_OVRD */
"	isb\n"
"	mov	x9, #1\n"
"7:	msr	s3_5_c15_c1_1, x9\n"	/* IPI_SR: a fast IPI ends WFI */
"	dsb	sy\n"
"	isb\n"
"	wfi\n"
"	b	7b\n"
"	.size	t8103_cpu_off, . - t8103_cpu_off\n"
"	.popsection\n"
);
void t8103_cpu_off(u64 cyc_ovrd, u64 acc_ovrd);

/*
 * The cores' PAC control registers (APCTL_EL1, APCTL_EL2) come back from the core reset of a
 * wake at their reset values, not the ones the kernel's return addresses were signed with.
 * Saved here right before the commit; t8103_resume_stub puts them back, MMU off, before
 * cpu_resume. [2] says they're valid.
 */
static __used u64 t8103_pac_saved[3] __aligned(64);

/* E10, on every core before its last WFI: power down without retention, woken by a reset. */
static void t8103_deep_wfi_arm(void)
{
	u64 mpidr = read_cpuid_mpidr() & MPIDR_HWID_BITMASK;
	unsigned int cluster = MPIDR_AFFINITY_LEVEL(mpidr, 2);
	unsigned int core = MPIDR_AFFINITY_LEVEL(mpidr, 0);
	bool pcore = t8103_is_pcore();
	u64 hid4 = t8103_read_hid4(pcore);
	u64 cyc = read_sysreg_s(T8103_CYC_OVRD), acc = read_sysreg_s(T8103_ACC_OVRD);

	/*
	 * The core's external debug block: unlocked, then its power-down request bits cleared,
	 * so a debugger's request doesn't hold the core's power on.
	 */
	if (cluster < 2 && core < 4 && t8103_sleep.ed[cluster][core]) {
		writel_relaxed(0xc5acce55U, t8103_sleep.ed[cluster][core] + 0xfb0);
		writel_relaxed(0, t8103_sleep.ed[cluster][core] + 0x310);
		/* Ensure debug unlock/power-down clear hits the block before WFI. */
		dsb(sy);
	}

	/* The WFI mode and no retention, with the IRQ and FIQ modes cleared as t6000 has them */
	cyc &= ~(T8103_CYC_WFI_MODE | T8103_CYC_IRQ_MODE | T8103_CYC_FIQ_MODE);
	cyc |= FIELD_PREP(T8103_CYC_WFI_MODE, 3) | T8103_CYC_DISABLE_WFI_RET;
	/* The PMU counters and their interrupt off */
	write_sysreg_s(0, T8103_PMCR0);
	acc &= ~(T8103_ACC_PWR_DN_SRM | T8103_ACC_DIS_L2_FLUSH | T8103_ACC_TRAIN_DOWN_LINK |
		 T8103_ACC_POWER_DOWN_CPM);
	acc |= FIELD_PREP(T8103_ACC_PWR_DN_SRM, 3) | FIELD_PREP(T8103_ACC_DIS_L2_FLUSH, 2) |
	       FIELD_PREP(T8103_ACC_TRAIN_DOWN_LINK, 3) | FIELD_PREP(T8103_ACC_POWER_DOWN_CPM, 3) |
	       T8103_ACC_DISABLE_PIO_ON_WFI | T8103_ACC_DEEP_SLEEP;
	/*
	 * Ensure DISABLE_DC_MVA | DISABLE_DC_SW_L2 are clear so set/way L2
	 * clean in t8103_cpu_off() is not suppressed, and clean boot core
	 * resume state past SLC/PoP before powering down the core.
	 */
	t8103_write_hid4(pcore, hid4 & ~T8103_HID4_DC_MASK);
	if (cluster == 0 && core == 0) {
		struct apple_sleep *s = apple_sleep;

		if (s && s->mbox)
			t8103_clean_range_slc((unsigned long)s->mbox,
					      (unsigned long)(s->mbox + 1));
		t8103_clean_range_slc((unsigned long)t8103_pac_saved,
				      (unsigned long)(t8103_pac_saved +
						      ARRAY_SIZE(t8103_pac_saved)));
		if (s)
			t8103_clean_range_slc((unsigned long)s, (unsigned long)(s + 1));
		t8103_clean_range_slc((unsigned long)&t8103_sleep,
				      (unsigned long)(&t8103_sleep + 1));
		t8103_clean_range_slc((unsigned long)current,
				      (unsigned long)current + sizeof(*current));
		t8103_clean_range_slc((unsigned long)task_stack_page(current),
				      (unsigned long)task_stack_page(current) + THREAD_SIZE);
	}
	t8103_cpu_off(cyc, acc);
	unreachable();
}

/*
 * The first thing Linux runs after a wake, MMU off and no stack: the PAC controls put back,
 * then cpu_resume.
 */
asm(
"	.pushsection .text, \"ax\"\n"
"	.type	t8103_resume_stub, %function\n"
"t8103_resume_stub:\n"
"	adrp	x0, t8103_pac_saved\n"
"	add	x0, x0, :lo12:t8103_pac_saved\n"
/* The PAC controls are back at their reset values: put back what the kernel signed with */
"	ldr	x1, [x0, #16]\n"
"	cbz	x1, 8f\n"
"	ldr	x1, [x0]\n"
"	msr	s3_4_c15_c0_4, x1\n"
"	ldr	x1, [x0, #8]\n"
"	msr	s3_6_c15_c12_2, x1\n"
"	isb\n"
"8:\n"
"	b	cpu_resume\n"
"	.size	t8103_resume_stub, . - t8103_resume_stub\n"
"	.popsection\n"
);
void t8103_resume_stub(void);

/* Right before the timer: PAC controls and resume state cleaned past caches to PoP/PoC */
static void t8103_pre_commit(struct apple_sleep *s)
{
	struct t8103_sleep *t = &t8103_sleep;
	bool pcore = t8103_is_pcore();
	u64 hid4_orig = t8103_read_hid4(pcore);

	t8103_pac_saved[0] = read_sysreg_s(sys_reg(3, 4, 15, 0, 4));
	t8103_pac_saved[1] = read_sysreg_s(sys_reg(3, 6, 15, 12, 2));
	t8103_pac_saved[2] = 1;
	t8103_write_hid4(pcore, hid4_orig & ~T8103_HID4_DC_MASK);
	t8103_clean_range_slc((unsigned long)t8103_pac_saved,
			      (unsigned long)(t8103_pac_saved + ARRAY_SIZE(t8103_pac_saved)));
	if (s->mbox)
		t8103_clean_range_slc((unsigned long)s->mbox,
				      (unsigned long)(s->mbox + 1));
	t8103_clean_range_slc((unsigned long)s, (unsigned long)(s + 1));
	t8103_clean_range_slc((unsigned long)t, (unsigned long)(t + 1));
	if (sleep_save_stash)
		t8103_clean_range_slc((unsigned long)sleep_save_stash,
				      (unsigned long)sleep_save_stash +
				      mpidr_hash_size() * sizeof(*sleep_save_stash));
	t8103_clean_range_slc((unsigned long)current,
			      (unsigned long)current + sizeof(*current));
	t8103_clean_range_slc((unsigned long)task_stack_page(current),
			      (unsigned long)task_stack_page(current) + THREAD_SIZE);
	t8103_write_hid4(pcore, hid4_orig);
}

/* E14 once, before the timer: the shared commit's call after it then changes nothing. */
static void t8103_aic_mask_all(void)
{
	if (t8103_sleep.aic_masked)
		return;
	aic_sleep_mask_all();
	t8103_sleep.aic_masked = true;
}

static void t8103_aic_restore(void)
{
	if (!t8103_sleep.aic_masked)
		return;
	aic_sleep_restore();
	t8103_sleep.aic_masked = false;
}

static void __iomem *t8103_map(struct apple_sleep *s, const char *name, resource_size_t min,
			       struct resource *res)
{
	struct device_node *np = s->dev->of_node;
	int index = of_property_match_string(np, "reg-names", name);

	if (index < 0 || of_address_to_resource(np, index, res))
		return IOMEM_ERR_PTR(-ENODEV);
	if (resource_size(res) < min)
		return IOMEM_ERR_PTR(-EINVAL);
	/* Shared with the drivers of these blocks, so not claimed. */
	return apple_sleep_map(s->dev, name);
}

/* Mapped for good, non-posted (a posted write to these blocks is an SError), or NULL */
static void __iomem *t8103_ioremap(struct apple_sleep *s, phys_addr_t pa, size_t len)
{
	void __iomem *base = ioremap_np(pa, len);

	if (base && devm_add_action_or_reset(s->dev, apple_sleep_iounmap, (void __force *)base))
		return NULL;
	return base;
}

static int t8103_sleep_map_regs(struct apple_sleep *s)
{
	struct t8103_sleep *t = &t8103_sleep;
	struct resource res;
	struct device_node *np;
	int i, c, ret;

	s->ps = t8103_map(s, "ps", T8103_SEP_PG + 4, &res);
	s->ps_aon = t8103_map(s, "ps-aon", T8103_S2R_TIMER + 4, &res);
	s->clk_mux = t8103_map(s, "clk-mux", T8103_MUX_SOC + 4 * ARRAY_SIZE(t->mux_snap), &res);
	s->wake = t8103_map(s, "wake", T8103_WAKE_STATUS + 4 * T8103_WAKE_WORDS, &res);
	s->cpu_start = t8103_map(s, "cpu-start", CPU_START_CLUSTER(1) + 4, &res);
	s->wdt = t8103_map(s, "wdt", WDT_WD1_CTL + 4, &res);
	s->spmi = t8103_map(s, "spmi", SPMI_NOTIFY_ACK + 4, &res);
	if (IS_ERR(s->ps) || IS_ERR(s->ps_aon) || IS_ERR(s->clk_mux) || IS_ERR(s->wake) ||
	    IS_ERR(s->cpu_start) || IS_ERR(s->wdt) || IS_ERR(s->spmi))
		return dev_err_probe(s->dev, -EINVAL,
				     "ps, ps-aon, clk-mux, wake, cpu-start, wdt and spmi must all be mapped\n");
	/*
	 * The CPU complexes' blocks and the cores' external debug blocks, the memory controller
	 * and cache, the AIC's per-CPU words, the memory clock's performance state, the
	 * coprocessors stopped at the commit and the fabric bridges: none of them in the sleep
	 * node's reg, each shared with its own driver where it has one, so not claimed.
	 */
	for (i = 0; i < 2; i++) {
		t->acc[i] = t8103_ioremap(s, i ? T8103_ACC_P : T8103_ACC_E, T8103_ACC_LEN);
		if (!t->acc[i])
			return dev_err_probe(s->dev, -ENOMEM, "ACC blocks not mapped\n");
		for (c = 0; c < 4; c++)
			t->ed[i][c] = t8103_ioremap(s, T8103_ED + i * T8103_ED_CLUSTER +
						       c * T8103_ED_CORE, 0x1000);
	}
	t->mcc_bcast = t8103_ioremap(s, T8103_MCC_BCAST, 0x60000);
	t->mcc_planes = t8103_ioremap(s, T8103_MCC_PLANES, T8103_MCC_NPLANES * T8103_MCC_STRIDE);
	t->dcs = t8103_ioremap(s, T8103_DCS_BASE, T8103_DCS_NCHAN * T8103_DCS_STRIDE);
	t->aic_cpu = t8103_ioremap(s, T8103_AIC_CPU, T8103_AIC_CPUS * T8103_AIC_CPU_STRIDE);
	t->nco = t8103_ioremap(s, T8103_NCO, T8103_NCO_CHANS * T8103_NCO_STRIDE);
	if (!t->mcc_bcast || !t->mcc_planes || !t->dcs || !t->aic_cpu || !t->nco)
		return dev_err_probe(s->dev, -ENOMEM,
				     "MCC, DCS, AIC CPU or NCO block not mapped\n");
	t->dcs_perf = t8103_ioremap(s, T8103_DCS_PERF, 4);
	t->pmp_asc = t8103_ioremap(s, T8103_PMP_ASC, 0x100);
	t->pmp_mbox = t8103_ioremap(s, T8103_PMP_MBOX, 0x1000);
	t->sio_asc = t8103_ioremap(s, T8103_SIO_ASC, 0x100);
	t->sio_mbox = t8103_ioremap(s, T8103_SIO_MBOX, 0x1000);
	t->dcp_mbox = t8103_ioremap(s, T8103_DCP_MBOX, 0x1000);
	t->dcpext_asc = t8103_ioremap(s, T8103_DCPEXT_ASC, 0x100);
	t->dcpext_mbox = t8103_ioremap(s, T8103_DCPEXT_MBOX, 0x1000);
	for (i = 0; i < ARRAY_SIZE(t8103_bridges); i++)
		t->bridges[i] = t8103_ioremap(s, t8103_bridges[i].pa, 0x1000);
	t->agx_fabric = t8103_ioremap(s, T8103_AGX_FABRIC, 0x1000);
	t->ans_fabric = t8103_ioremap(s, T8103_ANS_FABRIC, 0x2000);
	t->wdt_extra = t8103_ioremap(s, T8103_WDT_EXTRA, 0x100);
	t->spmi1 = t8103_ioremap(s, T8103_SPMI1, 0x100);
	t->bridge_sio = t8103_ioremap(s, T8103_BRIDGE_SIO, 0x1000);
	t->bridge_ans = t8103_ioremap(s, T8103_BRIDGE_ANS, 0x1000);
	/* The commit word is the S2R timer, the clusters' words are in "ps". */
	s->commit = s->ps_aon + T8103_S2R_TIMER;
	s->cluster = s->ps;

	ret = apple_sleep_read_wake_sources(s);
	if (ret)
		return ret;
	for (i = 0; i < s->wake_enable_count; i++) {
		u32 id = s->wake_enable[i];

		if (id / 32 >= T8103_WAKE_WORDS || !(t8103_wake_valid[id / 32] & BIT(id % 32)))
			return dev_err_probe(s->dev, -EINVAL, "wake source %u is not valid\n", id);
		t->wanted[id / 32] |= BIT(id % 32);
	}

	np = of_find_compatible_node(NULL, NULL, "apple,agx-t8103");
	if (np) {
		t->gpu = of_find_device_by_node(np);
		of_node_put(np);
	}
	if (t->gpu &&
	    devm_add_action_or_reset(s->dev, apple_sleep_put_device, &t->gpu->dev))
		return -ENOMEM;

	np = of_find_compatible_node(NULL, NULL, "apple,t8103-pmp");
	if (np) {
		t->pmp = of_find_device_by_node(np);
		of_node_put(np);
	}
	if (t->pmp &&
	    devm_add_action_or_reset(s->dev, apple_sleep_put_device, &t->pmp->dev))
		return -ENOMEM;

	np = of_find_compatible_node(NULL, NULL, "apple,t8103-aop");
	if (np && of_device_is_available(np))
		t->aop = of_find_device_by_node(np);
	of_node_put(np);
	if (t->aop &&
	    devm_add_action_or_reset(s->dev, apple_sleep_put_device, &t->aop->dev))
		return -ENOMEM;

	/*
	 * The AP pins' controller stays powered through the noirq phase: SEP answers its sleep
	 * request at 0x85 only with the GPIO domain on, and the commit retains it.
	 */
	np = of_parse_phandle(s->dev->of_node, "apple,pinctrl", 0);
	if (np) {
		struct platform_device *pctl = of_find_device_by_node(np);

		if (pctl) {
			dev_pm_syscore_device(&pctl->dev, true);
			put_device(&pctl->dev);
		}
		of_node_put(np);
	}

	dev_info(s->dev, "T8103: wake sources %08x %08x %08x %08x %08x\n", t->wanted[0],
		 t->wanted[1], t->wanted[2], t->wanted[3], t->wanted[4]);
	return 0;
}

static int t8103_ans_ps_restore(void __iomem *reg, u32 saved)
{
	KUNIT_STATIC_STUB_REDIRECT(t8103_ans_ps_restore, reg, saved);
	return sleep_ps_restore(reg, saved);
}

static void t8103_save_ans_fabric(struct apple_sleep *s, struct t8103_sleep *t)
{
	unsigned int i;
	u32 ps;

	t->ans_saved_valid = false;
	t->ans_wake_err = 0;
	if (!t->ans_fabric)
		return;
	ps = readl(s->ps + T8103_PS_ANS2);
	if (!FIELD_GET(PS_ACTUAL, ps) &&
	    !((ps & PS_AUTO_ENABLE) && FIELD_GET(PS_TARGET, ps)))
		return;
	t->ans_ps_saved = ps;
	for (i = 0; i < ARRAY_SIZE(t8103_ans_regs); i++)
		t->ans_saved[i] = readl(t->ans_fabric + t8103_ans_regs[i]);
	t->ans_saved_valid = true;
}

static void t8103_restore_ans_fabric(struct apple_sleep *s, struct t8103_sleep *t)
{
	void __iomem *ps_reg = s->ps + T8103_PS_ANS2;
	unsigned int i;
	int ret;

	if (!t->ans_saved_valid || !t->ans_fabric)
		return;
	t->ans_saved_valid = false;

	/*
	 * ps_ans2 is still powered off in syscore wake (before
	 * apple_pmgr_ps_resume_noirq() resyncs it). Raise ps_ans2 active
	 * before writing the AFC-AIU fabric registers, then restore its
	 * saved word to re-arm PS_AUTO_ENABLE.
	 */
	ret = t8103_ans_ps_restore(ps_reg, t->ans_ps_saved & ~PS_AUTO_ENABLE);
	if (ret) {
		t->ans_wake_err = ret;
		return;
	}
	for (i = 0; i < ARRAY_SIZE(t8103_ans_regs); i++)
		writel(t->ans_saved[i], t->ans_fabric + t8103_ans_regs[i]);
	if (t->ans_ps_saved & PS_AUTO_ENABLE)
		t8103_ans_ps_restore(ps_reg, t->ans_ps_saved);
}

static int t8103_sleep_begin(struct apple_sleep *s)
{
	struct t8103_sleep *t = &t8103_sleep;

	t->attempt = true;
	t->committed = false;
	t->saved = false;
	t->aic_masked = false;
	t->sep_pg_cleared = false;
	t->pmp_bound = false;
	t->aop_bound = t->aop && device_is_bound(&t->aop->dev);
	t->pmp_result = 0;
	t->mux_timeouts = 0;
	t->mux_wake_timeouts = 0;
	t->gfx_wake_err = 0;
	t->ans_wake_err = 0;
	t->nco_forced = 0;
	t8103_save_ans_fabric(s, t);
	memset(t->cluster_wake_ret, 0, sizeof(t->cluster_wake_ret));
	return 0;
}

/* The SoC's own refusals, before any other: nothing has been written yet. */
static int t8103_sleep_check(struct apple_sleep *s)
{
	struct t8103_sleep *t = &t8103_sleep;
	unsigned int i, wanted = 0;

	/* Refuse a bound GPU driver unless it registered a commit stop and registers are mapped. */
	if (t->gpu && device_is_bound(&t->gpu->dev)) {
		if (!apple_sleep_coproc_ready_node(t->gpu->dev.of_node)) {
			dev_err(s->dev, "refused: the GPU's driver is bound\n");
			return -EBUSY;
		}
		if (!t->agx_fabric || !t->bridges[0]) {
			dev_err(s->dev, "refused: GPU fabric or bridge registers not mapped\n");
			return -ENODEV;
		}
	}

	if (!t->bridge_sio || !t->bridge_ans || !t->spmi1 || !t->wdt_extra) {
		dev_err(s->dev, "refused: commit controller registers not mapped\n");
		return -ENODEV;
	}

	for (i = 0; i < T8103_WAKE_WORDS; i++)
		wanted += hweight32(t->wanted[i] & t8103_wake_valid[i]);
	if (!wanted) {
		dev_err(s->dev, "refused: no wake source enabled\n");
		return -EINVAL;
	}
	return 0;
}

/*
 * A coprocessor CPU's registers answer while its domain is at full power, or asked for full
 * power with AUTO_ENABLE, which brings an auto clock-gated one back on access (a running
 * DCP reads actual 4 this way). Not once its driver has lowered it: target 0, no AUTO_ENABLE.
 */
static bool t8103_cpu_answers(struct apple_sleep *s, u32 ps)
{
	u32 v = readl(s->ps + ps);

	return FIELD_GET(PS_ACTUAL, v) == 0xf ||
	       (FIELD_GET(PS_TARGET, v) == 0xf && (v & PS_AUTO_ENABLE));
}

/*
 * Nothing here talks to the display coprocessor or lowers its domains: its driver stops it
 * for the sleep where it can, and its state is only reported.
 */
static int t8103_sleep_display_off(struct apple_sleep *s)
{
	void __iomem *asc = s->display[0].asc;
	bool answers = s->display[0].bound && asc && t8103_cpu_answers(s, T8103_DISP0_CPU_PS);

	dev_info(s->dev, "T8103: display coprocessor %s, CPU power %#x, control %#x; left as it is\n",
		 s->display[0].bound ? "bound" : "unbound", readl(s->ps + T8103_DISP0_CPU_PS),
		 answers ? readl(asc + ASC_CPU_CONTROL) : 0);
	return 0;
}

static void t8103_lower_aon(struct apple_sleep *s, struct t8103_sleep *t)
{
	unsigned int i;

	t->aon_lowered = 0;
	for (i = 0; i < ARRAY_SIZE(t8103_aon_commit_off); i++) {
		void __iomem *reg = s->ps_aon + t8103_aon_commit_off[i];
		u32 av = readl(reg);

		t->aon_saved[i] = av;
		if (!FIELD_GET(PS_ACTUAL, av))
			continue;
		t->aon_lowered |= BIT(i);
		writel((av & ~(PS_TARGET | PS_AUTO_ENABLE)) | BIT(8) | BIT(9), reg);
		readl_poll_timeout_atomic(reg, av, !FIELD_GET(PS_ACTUAL, av), 1, 10000);
	}
}

static void t8103_restore_apcie_gpio(struct apple_sleep *s, struct t8103_sleep *t)
{
	unsigned int i;

	/*
	 * apcie and gpio are currently retained at commit; kept for KUnit and wake
	 * safety if any of those entries are lowered, parents-first, skipping any
	 * domain that was already off (PS_TARGET == 0).
	 */
	for (i = ARRAY_SIZE(t8103_commit_off); i > T8103_COMMIT_OFF_APCIE_START; i--) {
		unsigned int idx = i - 1;

		if (((t->commit_off | t->commit_lowered) & BIT(idx)) &&
		    FIELD_GET(PS_TARGET, t->commit_saved[idx]))
			sleep_ps_restore(s->ps + t8103_commit_off[idx], t->commit_saved[idx]);
	}
}

static void t8103_restore_aon(struct apple_sleep *s, struct t8103_sleep *t)
{
	unsigned int i;

	/*
	 * Restore only the always-on domains this commit lowered, with their
	 * pre-sleep state words: already-off domains (idle atc0/1_usb) and
	 * auto-gated domains (debug_usb/debug_auth) stay untouched, and
	 * clock-gated domains (msg, target 4) return to their pre-sleep target.
	 */
	for (i = ARRAY_SIZE(t8103_aon_commit_off); i > 0; i--) {
		unsigned int idx = i - 1;

		if (t->aon_lowered & BIT(idx))
			sleep_ps_restore(s->ps_aon + t8103_aon_commit_off[idx], t->aon_saved[idx]);
	}
	t->aon_lowered = 0;
}

static void t8103_pre_smc_down(struct apple_sleep *s);

/* Reversible: every word the commit and the wake write, saved. Nothing is written. */
static void t8103_sleep_prepare_regs(struct apple_sleep *s)
{
	struct t8103_sleep *t = &t8103_sleep;
	unsigned int i;

	for (i = 0; i < T8103_WAKE_WORDS; i++)
		t->wake_mask[i] = readl(s->wake + T8103_WAKE_MASK + 4 * i);
	for (i = 0; i < ARRAY_SIZE(t8103_mux_park); i++)
		t->mux[i] = readl(s->clk_mux + t8103_mux_park[i]);
	for (i = 0; i < ARRAY_SIZE(t8103_auto_off); i++)
		t->auto_word[i] = readl(s->ps + t8103_auto_off[i]);
	for (i = 0; i < ARRAY_SIZE(t8103_cpm); i++)
		t->cpm[i] = readl(s->ps + t8103_cpm[i]);
	for (i = 0; i < ARRAY_SIZE(t8103_cluster); i++)
		t->cluster[i] = readl(s->ps + t8103_cluster[i]);
	t->sep_pg = readl(s->ps + T8103_SEP_PG);
	t->spmi_vec = readl(s->spmi + T8103_SPMI_VEC_ENABLE);
	t->spmi0_vec1 = readl(s->spmi + T8103_SPMI0_VEC1_ENABLE);
	t->spmi1_vec0 = readl(t->spmi1 + T8103_SPMI1_VEC0_ENABLE);
	t->saved = true;
	if (s->entry_committed)
		t8103_pre_smc_down(s);
}

/* prepare_regs writes nothing, so neither does this. */
static void t8103_sleep_undo_regs(struct apple_sleep *s)
{
	t8103_sleep.ans_saved_valid = false;
	t8103_sleep.saved = false;
}

/*
 * A coprocessor's RTKit idled over its management endpoint, then its CPU stopped. In the
 * commit, interrupts off, the boot core alone: nothing waits on it after.
 * Returns bit 0 acked, 1 CPU idle, 2 stopped, 4 already stopped, 5 not mapped.
 */
static u8 t8103_asc_stop(void __iomem *asc, void __iomem *m)
{
	unsigned int us, n;
	u8 result = 0;
	u64 msg0;
	u32 v;

	if (!asc || !m)
		return BIT(5);
	if (!(readl(asc + T8103_ASC_CPU_CONTROL) & T8103_ASC_CPU_RUN))
		return BIT(4);
	for (n = 0; n < 64 && !(readl(m + T8103_MBOX_I2A_CONTROL) & T8103_MBOX_EMPTY); n++) {
		readq(m + T8103_MBOX_I2A_RECV0);
		readq(m + T8103_MBOX_I2A_RECV1);
	}
	for (us = 0; us < T8103_PMP_ACK_US && (readl(m + T8103_MBOX_A2I_CONTROL) & T8103_MBOX_FULL);
	     us += 10)
		udelay(10);
	writeq(FIELD_PREP(T8103_RTKIT_TYPE, T8103_RTKIT_SET_IOP_PWR) |
	       FIELD_PREP(T8103_RTKIT_PWR, T8103_RTKIT_PWR_IDLE), m + T8103_MBOX_A2I_SEND0);
	writeq(0, m + T8103_MBOX_A2I_SEND1);
	for (us = 0; us < T8103_PMP_ACK_US; us += 10) {
		if (readl(m + T8103_MBOX_I2A_CONTROL) & T8103_MBOX_EMPTY) {
			udelay(10);
			continue;
		}
		msg0 = readq(m + T8103_MBOX_I2A_RECV0);
		readq(m + T8103_MBOX_I2A_RECV1);
		if (FIELD_GET(T8103_RTKIT_TYPE, msg0) == T8103_RTKIT_IOP_PWR_ACK &&
		    FIELD_GET(T8103_RTKIT_PWR, msg0) == T8103_RTKIT_PWR_IDLE) {
			result |= BIT(0);
			break;
		}
	}
	/* Its outbox off, then RUN cleared once it idles */
	writel(readl(m + T8103_MBOX_I2A_CONTROL) & ~T8103_MBOX_RECV_ENABLE,
	       m + T8103_MBOX_I2A_CONTROL);
	if (!readl_poll_timeout_atomic(asc + T8103_ASC_CPU_STATUS, v,
				       (v & T8103_ASC_CPU_IDLE) == T8103_ASC_CPU_IDLE, 1,
				       T8103_PMP_IDLE_US))
		result |= BIT(1);
	writel(readl(asc + T8103_ASC_CPU_CONTROL) & ~T8103_ASC_CPU_RUN,
	       asc + T8103_ASC_CPU_CONTROL);
	return result | BIT(2);
}

static bool t8103_should_keep_ddr(bool aop_bound, bool pmp_bound, u8 pmp_result,
				  bool slp_ddr_crashed, bool slp_ddr_deep_once)
{
	if (slp_ddr_crashed || slp_ddr_deep_once)
		return false;
	if (aop_bound && pmp_bound && pmp_result == 7)
		return false;
	return true;
}

static void t8103_pmp_stop(struct apple_sleep *s)
{
	struct t8103_sleep *t = &t8103_sleep;
	struct apple_sleep_coproc *pmp = t->pmp ? apple_sleep_coproc_find(&t->pmp->dev) : NULL;

	if (pmp || (t->pmp && device_is_bound(&t->pmp->dev))) {
		t->pmp_bound = true;
		if (pmp && pmp->ready) {
			apple_sleep_coproc_stop(s, pmp);
			t->pmp_result = (!pmp->stop_ret && pmp->stopped &&
					 !(readl(t->pmp_asc + T8103_ASC_CPU_CONTROL) &
					   T8103_ASC_CPU_RUN)) ? 7 : 0;
		} else {
			t->pmp_result = 0;
		}
	} else {
		t->pmp_bound = false;
		t->pmp_result = t8103_asc_stop(t->pmp_asc, t->pmp_mbox);
	}
	t->sio_result = 0;
	if (FIELD_GET(PS_ACTUAL, readl(s->ps + 0x1d0)))
		t->sio_result = t8103_asc_stop(t->sio_asc, t->sio_mbox);
	/*
	 * Both display coprocessors: bound and running; drivers restart them at the wake. Not
	 * once a driver has lowered the CPU's domain itself: its registers don't answer then.
	 */
	t->dcp_result = 0;
	if (s->display[0].bound && t8103_cpu_answers(s, T8103_DISP0_CPU_PS))
		t->dcp_result = t8103_asc_stop(s->display[0].asc, t->dcp_mbox);
	t->dcpext_result = 0;
	if (t8103_cpu_answers(s, T8103_DISPEXT_CPU_PS))
		t->dcpext_result = t8103_asc_stop(t->dcpext_asc, t->dcpext_mbox);
}

static void t8103_bridge_handshake(void __iomem *bridge)
{
	writel(1, bridge + T8103_BRIDGE_8014);
	writel(1, bridge + T8103_BRIDGE_82BC);
	writel(2, bridge + T8103_BRIDGE_82BC);
	writel(4, bridge + T8103_BRIDGE_82BC);
}

/*
 * Step-by-step DCS/MCC quiesce and restore split around SLC flush/re-enable so
 * L2/cache lines drain before gate registers drop and plane error enables come
 * back before SLC ways re-open.
 */
static void t8103_dcs_pre_slc(struct apple_sleep *s)
{
	struct t8103_sleep *t = &t8103_sleep;
	unsigned int ch;

	for (ch = 0; ch < T8103_DCS_NCHAN; ch++) {
		void __iomem *base = t->dcs + ch * T8103_DCS_STRIDE;

		t->dcs_dc4_saved[ch] = readl(base + T8103_DCS_LP_DC4);
		t->dcs_dbc_saved[ch] = readl(base + T8103_DCS_LP_DBC);
		t->dcs_ctl_saved[ch] = readl(base + T8103_DCS_CTL);
		writel(0x0813057fU, base + T8103_DCS_LP_DC4);
		writel(0x01800180U, base + T8103_DCS_LP_DBC);
		writel(t->dcs_ctl_saved[ch] | T8103_DCS_CTL_LP, base + T8103_DCS_CTL);
	}

	t->mcc_14004_saved = readl(t->mcc_planes + T8103_MCC_SLEEP_CFG);
	writel(1, t->mcc_bcast + T8103_MCC_BCAST_A);
	writel(1, t->mcc_bcast + T8103_MCC_BCAST_B);
	writel(2, t->mcc_planes + T8103_MCC_SLEEP_CFG);
	writel(0, t->mcc_bcast + T8103_MCC_BCAST_A);
	writel(0, t->mcc_bcast + T8103_MCC_BCAST_B);
}

static void t8103_dcs_post_slc(struct apple_sleep *s)
{
	struct t8103_sleep *t = &t8103_sleep;
	void __iomem *global = t->mcc_bcast + T8103_MCC_AMCNP_ERR;
	unsigned int bit, p, ch;
	u64 v0, v8;
	u32 v584;

	t->mcc_24000_saved = readq(t->mcc_planes + T8103_MCC_GATE0);
	t->mcc_24008_saved = readq(t->mcc_planes + T8103_MCC_GATE1);
	t->dcs_584_saved = readl(t->dcs + T8103_DCS_GATE);

	v0 = t->mcc_24000_saved;
	v8 = t->mcc_24008_saved;
	for (bit = 0; bit < 17; bit++) {
		v0 &= ~BIT_ULL(bit);
		writeq(v0, t->mcc_planes + T8103_MCC_GATE0);
		v8 &= ~BIT_ULL(bit);
		writeq(v8, t->mcc_planes + T8103_MCC_GATE1);
	}
	if (v0)
		writeq(0, t->mcc_planes + T8103_MCC_GATE0);
	if (v8)
		writeq(0, t->mcc_planes + T8103_MCC_GATE1);

	v584 = t->dcs_584_saved;
	for (bit = 0; bit < 9; bit++) {
		v584 &= ~BIT(bit);
		writel(v584, t->dcs + T8103_DCS_GATE);
	}
	if (v584)
		writel(0, t->dcs + T8103_DCS_GATE);

	/* Stop the write-only MCC perf-counter banks across sleep (never read). */
	for (bit = 0; bit < ARRAY_SIZE(t8103_mcc_pmu_ctl); bit++) {
		void __iomem *reg = t->mcc_planes + t8103_mcc_pmu_ctl[bit].off;
		unsigned int n;

		for (n = 0; n < t8103_mcc_pmu_ctl[bit].count; n++)
			writeq(0, reg);
	}

	t->amcnp_err_saved = readl(global);
	writel(0, global);
	readl(global);

	for (p = 0; p < T8103_MCC_NPLANES; p++) {
		void __iomem *base = t->mcc_planes + p * T8103_MCC_STRIDE;

		t->amcc_err0_saved[p] = readl(base + T8103_MCC_ERR_EN0);
		t->amcc_err1_saved[p] = readl(base + T8103_MCC_ERR_EN1);
		writel(0, base + T8103_MCC_ERR_EN1);
		writel(0, base + T8103_MCC_ERR_EN0);
	}
	readl(global);

	for (ch = 0; ch < T8103_DCS_NCHAN; ch++) {
		void __iomem *reg = t->dcs + ch * T8103_DCS_STRIDE + T8103_DCS_ERR_EN;

		t->dcs_err_saved[ch] = readl(reg);
		writel(0, reg);
	}
	t->dcs_quiesced = true;
}

static void t8103_dcs_wake_pre_slc(struct apple_sleep *s)
{
	struct t8103_sleep *t = &t8103_sleep;
	unsigned int ch, p;

	if (!t->dcs_quiesced)
		return;

	for (ch = 0; ch < T8103_DCS_NCHAN; ch++)
		writel(t->dcs_err_saved[ch], t->dcs + ch * T8103_DCS_STRIDE + T8103_DCS_ERR_EN);

	for (p = 0; p < T8103_MCC_NPLANES; p++) {
		void __iomem *base = t->mcc_planes + p * T8103_MCC_STRIDE;

		writel(t->amcc_err1_saved[p], base + T8103_MCC_ERR_EN1);
		writel(t->amcc_err0_saved[p], base + T8103_MCC_ERR_EN0);
	}
	writel(t->amcnp_err_saved, t->mcc_bcast + T8103_MCC_AMCNP_ERR);

	writel(t->dcs_584_saved, t->dcs + T8103_DCS_GATE);
	writeq(t->mcc_24000_saved, t->mcc_planes + T8103_MCC_GATE0);
	writeq(t->mcc_24008_saved, t->mcc_planes + T8103_MCC_GATE1);
}

static void t8103_dcs_wake_post_slc(struct apple_sleep *s)
{
	struct t8103_sleep *t = &t8103_sleep;
	unsigned int ch;

	if (!t->dcs_quiesced)
		return;
	t->dcs_quiesced = false;

	writel(1, t->mcc_bcast + T8103_MCC_BCAST_A);
	writel(1, t->mcc_bcast + T8103_MCC_BCAST_B);
	writel(t->mcc_14004_saved, t->mcc_planes + T8103_MCC_SLEEP_CFG);
	writel(0, t->mcc_bcast + T8103_MCC_BCAST_A);
	writel(0, t->mcc_bcast + T8103_MCC_BCAST_B);

	for (ch = 0; ch < T8103_DCS_NCHAN; ch++) {
		void __iomem *base = t->dcs + ch * T8103_DCS_STRIDE;

		writel(t->dcs_ctl_saved[ch], base + T8103_DCS_CTL);
		writel(t->dcs_dc4_saved[ch], base + T8103_DCS_LP_DC4);
		writel(t->dcs_dbc_saved[ch], base + T8103_DCS_LP_DBC);
	}
}

/* The ways set to @ways on every plane at once, then each plane waited for: 0 on success */
static int t8103_slc_set(struct apple_sleep *s, u32 ways)
{
	struct t8103_sleep *t = &t8103_sleep;
	unsigned int p, bad = 0;
	u32 v;

	writel(1, t->mcc_bcast + T8103_MCC_BCAST_A);
	writel(1, t->mcc_bcast + T8103_MCC_BCAST_B);
	writel(ways, t->mcc_planes + T8103_MCC_WAYS);
	writel(0, t->mcc_bcast + T8103_MCC_BCAST_A);
	writel(0, t->mcc_bcast + T8103_MCC_BCAST_B);
	for (p = 0; p < T8103_MCC_NPLANES; p++) {
		void __iomem *reg = t->mcc_planes + p * T8103_MCC_STRIDE + T8103_MCC_WAYS_STATUS;

		if (readl_poll_timeout_atomic(reg, v, FIELD_GET(T8103_MCC_WAYS_A, v) == ways, 1,
					      T8103_MCC_TIMEOUT_US) ||
		    readl_poll_timeout_atomic(reg, v, FIELD_GET(T8103_MCC_WAYS_B, v) == ways, 1,
					      T8103_MCC_TIMEOUT_US))
			bad |= BIT(p);
	}
	return bad;
}

/* The memory cache's ways off before the CPU complexes' quiesce, as macOS has it */
static void t8103_slc_off(struct apple_sleep *s)
{
	struct t8103_sleep *t = &t8103_sleep;
	u32 v = readl(t->mcc_planes + T8103_MCC_WAYS_STATUS);

	t->slc_result = 0;
	t->slc_ways = FIELD_GET(T8103_MCC_WAYS_B, v);
	if (!t->slc_ways)
		return;
	t->slc_result = BIT(7) | t8103_slc_set(s, 0);
}

static void t8103_slc_off_clean(struct apple_sleep *s)
{
	bool pcore = t8103_is_pcore();
	u64 hid4_orig = t8103_read_hid4(pcore);

	/* Ensure L2 set/way cleans run across SLC shutdown. */
	t8103_write_hid4(pcore, hid4_orig & ~T8103_HID4_DC_MASK);
	t8103_dcache_clean_all_levels();
	t8103_slc_off(s);
	t8103_dcache_clean_all_levels();
	t8103_write_hid4(pcore, hid4_orig);
}

static void t8103_slc_on(struct apple_sleep *s)
{
	struct t8103_sleep *t = &t8103_sleep;

	if (!(t->slc_result & BIT(7)))
		return;
	t->slc_result = 0;
	t8103_slc_set(s, t->slc_ways);
}

/* After the AIC's mask: each CPU's IPIs masked and drained, as macOS has them */
static void t8103_aic_ipi_quiesce(struct apple_sleep *s)
{
	struct t8103_sleep *t = &t8103_sleep;
	unsigned int i;
	u32 v;

	t->aic_result = 0;
	for (i = 0; i < T8103_AIC_CPUS; i++) {
		void __iomem *c = t->aic_cpu + i * T8103_AIC_CPU_STRIDE;

		t->aic_ipi_mask[i] = readl(c + T8103_AIC_CPU_MASK_CLR);
		writel(T8103_AIC_IPI_MASK, c + T8103_AIC_CPU_MASK_SET);
		if (readl_poll_timeout_atomic(c + T8103_AIC_CPU_STATUS, v,
					      !(v & T8103_AIC_CPU_PENDING), 1, 10000))
			t->aic_result |= BIT(i);
	}
}

static void t8103_aic_ipi_restore(struct apple_sleep *s)
{
	struct t8103_sleep *t = &t8103_sleep;
	unsigned int i;

	for (i = 0; i < T8103_AIC_CPUS; i++) {
		void __iomem *c = t->aic_cpu + i * T8103_AIC_CPU_STRIDE;

		writel(t->aic_ipi_mask[i], c + T8103_AIC_CPU_MASK_SET);
		writel(~t->aic_ipi_mask[i], c + T8103_AIC_CPU_MASK_CLR);
	}
}

/* The quiesce, irreversible: in the commit, interrupts off, the boot core alone */
static void t8103_quiesce(struct apple_sleep *s)
{
	struct t8103_sleep *t = &t8103_sleep;
	unsigned int c, i;
	u64 q;
	u32 v;

	t->quiesced = false;
	t->quiesce_timeouts = 0;
	for (c = 0; c < 2; c++) {
		t->acc_660[c] = readq(t->acc[c] + T8103_ACC_QUIESCE_660);
		writeq(0, t->acc[c] + T8103_ACC_QUIESCE_660);
	}
	/*
	 * Keep SIO/ANS fabric bridge domains powered (parent before SIO) until
	 * their commit bridge handshakes complete; keep_tbl re-arms AUTO_ENABLE.
	 */
	if (sleep_ps_raise_start(s, 0x1c0) || sleep_ps_raise_start(s, 0x1c8))
		t->quiesce_timeouts++;
	else
		t8103_bridge_handshake(t->bridge_sio);
	if (sleep_ps_raise_start(s, 0x3f0))
		t->quiesce_timeouts++;
	else
		t8103_bridge_handshake(t->bridge_ans);
	for (c = 0; c < 2; c++) {
		t->acc_energy[c] = readq(t->acc[c] + T8103_ACC_ENERGY);
		writeq(t->acc_energy[c] & ~T8103_ACC_ENERGY_EN, t->acc[c] + T8103_ACC_ENERGY);
	}
	for (c = 0; c < 2; c++) {
		t->acc_dvfs[c] = readq(t->acc[c] + T8103_ACC_DVFS);
		writeq(t->acc_dvfs[c] & ~T8103_ACC_DVFS_RELOCK, t->acc[c] + T8103_ACC_DVFS);
	}
	for (i = 0; i < ARRAY_SIZE(t8103_acc_thrtl); i++)
		for (c = 0; c < 2; c++) {
			void __iomem *reg = t->acc[c] + t8103_acc_thrtl[i];

			t->acc_thrtl[c][i] = readq(reg);
			writeq(t->acc_thrtl[c][i] & ~T8103_THRTL_EN, reg);
		}
	for (i = 0; i < ARRAY_SIZE(t8103_tvm); i++) {
		t->tvm[i] = readl(s->ps + t8103_tvm[i]);
		writel(t->tvm[i] & ~T8103_TVM_EN, s->ps + t8103_tvm[i]);
		if (readl_poll_timeout_atomic(s->ps + t8103_tvm[i] + T8103_TVM_IDLE_OFF, v,
					      !(v & T8103_TVM_BUSY), 1, T8103_QUIESCE_US))
			t->quiesce_timeouts++;
	}
	for (c = 0; c < 2; c++) {
		void __iomem *reg = t->acc[c] + T8103_ACC_DVFS;

		writeq(readq(reg) | T8103_ACC_DVFS_APSC_OFF | T8103_ACC_DVFS_RELOCK, reg);
		if (readq_poll_timeout_atomic(reg, q, !(q & T8103_ACC_DVFS_PENDING), 1,
					      T8103_QUIESCE_US))
			t->quiesce_timeouts++;
	}
	t->quiesced = true;
}

/* At the wake, in reverse: only the bits the quiesce changed */
static void t8103_unquiesce(struct apple_sleep *s)
{
	struct t8103_sleep *t = &t8103_sleep;
	unsigned int c, i;

	if (!t->quiesced)
		return;
	t->quiesced = false;
	for (c = 0; c < 2; c++) {
		void __iomem *reg = t->acc[c] + T8103_ACC_DVFS;
		u64 q;

		if (t->cluster_wake_ret[c])
			continue;
		q = readq(reg);
		q = (q & ~(T8103_ACC_DVFS_APSC_OFF | T8103_ACC_DVFS_RELOCK)) |
		    (t->acc_dvfs[c] & (T8103_ACC_DVFS_APSC_OFF | T8103_ACC_DVFS_RELOCK));
		writeq(q, reg);
	}
	for (i = 0; i < ARRAY_SIZE(t8103_tvm); i++)
		if (t->tvm[i] & T8103_TVM_EN)
			writel(readl(s->ps + t8103_tvm[i]) | T8103_TVM_EN, s->ps + t8103_tvm[i]);
	for (i = 0; i < ARRAY_SIZE(t8103_acc_thrtl); i++)
		for (c = 0; c < 2; c++) {
			void __iomem *reg = t->acc[c] + t8103_acc_thrtl[i];

			if (t->cluster_wake_ret[c])
				continue;
			writeq(readq(reg) | (t->acc_thrtl[c][i] & T8103_THRTL_EN), reg);
		}
	for (c = 0; c < 2; c++) {
		void __iomem *reg = t->acc[c] + T8103_ACC_ENERGY;

		if (!t->cluster_wake_ret[c])
			writeq(readq(reg) | (t->acc_energy[c] & T8103_ACC_ENERGY_EN), reg);
	}
	for (c = 0; c < 2; c++) {
		if (!t->cluster_wake_ret[c])
			writeq(t->acc_660[c], t->acc[c] + T8103_ACC_QUIESCE_660);
	}
}

/*
 * At 0x87, after SEP's sleep (leaving SEP under AUTO_ENABLE to self-gate) and before the SMC's
 * last keys, as t6000 has it: stop the PMP, SIO and both display coprocessors, lower the
 * always-on PMGR USB/debug domains and the main PMGR stopped blocks (retaining the PCIe/GPIO tree),
 * with the fabric bridges' handshake first. The always-on domains that should come back by
 * themselves get AUTO_ENABLE.
 */
static void t8103_pre_smc_down(struct apple_sleep *s)
{
	struct t8103_sleep *t = &t8103_sleep;
	unsigned int i;
	u32 v;

	t->sep_ps_gated = -ENODATA;
	if (apple_sleep_enclave.stop) {
		t->sep_ps_gated = readl_poll_timeout_atomic(s->ps + T8103_SEP_PS, v,
							    !FIELD_GET(PS_ACTUAL, v), 10,
							    T8103_SEP_GATE_US);
		t->sep_ps = v;
	}
	t->commit_off = 0;
	t->commit_lowered = 0;
	t->agx_saved_valid = false;
	if (t->gpu && device_is_bound(&t->gpu->dev)) {
		struct apple_sleep_coproc *gc = apple_sleep_coproc_find(&t->gpu->dev);

		if (gc && gc->stop_ret)
			panic("T8103 committed GPU stop failed: %d", gc->stop_ret);
	}
	/*
	 * Lower GFX (and save its fabric tunables) before stopping PMP, matching macOS and
	 * newer SoCs where GFX powers off while PMP is still running.
	 */
	if (!sleep_ps_on(s, t8103_commit_off[T8103_COMMIT_OFF_GFX])) {
		t->commit_off |= BIT(T8103_COMMIT_OFF_GFX);
	} else {
		if (t->agx_fabric) {
			for (i = 0; i < ARRAY_SIZE(t8103_agx_regs); i++)
				t->agx_saved[i] = readl(t->agx_fabric + t8103_agx_regs[i]);
			t->agx_saved_valid = true;
		}
		if (t->bridges[0])
			t8103_bridge_handshake(t->bridges[0]);
		t->commit_saved[T8103_COMMIT_OFF_GFX] =
			readl(s->ps + t8103_commit_off[T8103_COMMIT_OFF_GFX]);
		t->commit_lowered |= BIT(T8103_COMMIT_OFF_GFX);
		sleep_ps_lower(s, t8103_commit_off[T8103_COMMIT_OFF_GFX]);
		if (sleep_ps_wait_off(s, t8103_commit_off[T8103_COMMIT_OFF_GFX]))
			panic("T8103 committed GFX power-off timed out");
		t->commit_off |= BIT(T8103_COMMIT_OFF_GFX);
	}
	t8103_pmp_stop(s);
	t8103_lower_aon(s, t);
	for (i = 1; i < ARRAY_SIZE(t8103_commit_off) - 1; i++) {
		unsigned int b;

		/* Keep bound PMP/PMS SRAM and PCIe tree domains powered across sleep. */
		if ((i == T8103_COMMIT_OFF_PMP && t->pmp_bound) ||
		    i >= T8103_COMMIT_OFF_APCIE_START)
			continue;
		t->commit_saved[i] = readl(s->ps + t8103_commit_off[i]);
		if (!sleep_ps_on(s, t8103_commit_off[i])) {
			t->commit_off |= BIT(i);
			continue;
		}
		for (b = 0; b < ARRAY_SIZE(t8103_bridges); b++) {
			if (t8103_bridges[b].ps_off != t8103_commit_off[i] || !t->bridges[b])
				continue;
			t8103_bridge_handshake(t->bridges[b]);
		}
		t->commit_lowered |= BIT(i);
		sleep_ps_lower(s, t8103_commit_off[i]);
		if (!sleep_ps_wait_off(s, t8103_commit_off[i]))
			t->commit_off |= BIT(i);
	}
	t->cg_commit_off = 0;
	for (i = 0; i < ARRAY_SIZE(t8103_cg_commit_off); i++) {
		void __iomem *reg = s->ps + t8103_cg_commit_off[i];
		u32 cv = readl(reg);

		t->cg_saved[i] = cv;
		if (!FIELD_GET(PS_ACTUAL, cv)) {
			t->cg_commit_off |= BIT(i);
			continue;
		}
		sleep_ps_lower(s, t8103_cg_commit_off[i]);
		if (!sleep_ps_wait_off(s, t8103_cg_commit_off[i]))
			t->cg_commit_off |= BIT(i);
	}
	for (i = 0; i < ARRAY_SIZE(t8103_ps_boot_auto); i++) {
		void __iomem *reg = s->ps + t8103_ps_boot_auto[i];
		u32 bv = readl(reg);

		if ((bv & PS_AUTO_ENABLE) || !FIELD_GET(PS_TARGET, bv) || !FIELD_GET(PS_ACTUAL, bv))
			continue;
		writel(bv & ~PS_FLAGS, reg);
		readl(reg);
		writel((bv & ~PS_FLAGS) | PS_AUTO_ENABLE, reg);
	}
	for (i = 0; i < ARRAY_SIZE(t8103_aon_boot_auto); i++) {
		void __iomem *reg = s->ps_aon + t8103_aon_boot_auto[i];
		u32 bv = readl(reg);

		if ((bv & PS_AUTO_ENABLE) || !FIELD_GET(PS_TARGET, bv) || !FIELD_GET(PS_ACTUAL, bv))
			continue;
		writel(bv & ~PS_FLAGS, reg);
		readl(reg);
		writel((bv & ~PS_FLAGS) | PS_AUTO_ENABLE, reg);
	}
}

/*
 * The commit: the memory clock stepped down, the memory controller and cache quiesced, then
 * the wake mask, the clock muxes, the CPU complexes' quiesce, CPM gating, the clusters,
 * AUTO_ENABLE and SEP's power-gate wait in the order the hardware takes them, then the
 * watchdog, the alarm's vector, the PMU's boot stage and the AIC. The shared commit then arms
 * the mailbox and writes the S2R timer. Nothing printed, nothing can fail: a timeout is kept
 * for the report.
 */
static void t8103_sleep_commit_regs(struct apple_sleep *s)
{
	struct t8103_sleep *t = &t8103_sleep;
	unsigned int i;
	u32 v;

	t->committed = true;
	/* A hang in the writes below still ends in a reset. */
	apple_sleep_set_wd2(s, T8103_WDT_COMMIT_SECS);
	t->dcs_perf_down = false;
	if (t->dcs_perf) {
		/* The other cores are parked and the coprocessors that use memory are stopped. */
		t->dcs_perf_saved = readl(t->dcs_perf);
		t->dcs_perf_down_ok = t8103_dcs_step_to(t->dcs_perf, T8103_DCS_SLEEP,
							&t->dcs_perf_down_val);
		t->dcs_perf_down = true;
	}
	/* Retain GPIO; run ordered DCS/SLC quiesce before SLP_DDR and wake mask. */
	t8103_dcs_pre_slc(s);
	t8103_slc_off_clean(s);
	t8103_dcs_post_slc(s);

	/*
	 * E1: drop SLP_DDR to allow DRAM self-refresh once the bound T8103 PMP
	 * driver stops cleanly on a board with a bound AOP (or on crash/deep_once);
	 * boards without a bound AOP (such as J274 Mac mini) or without PMP
	 * handoff must keep SLP_DDR raised or the commit resets immediately.
	 */
	t->wake_slp_ddr = readl(s->wake + T8103_WAKE_SLP_DDR);
	t->wake_slp_ddr_changed = false;
	if (t8103_should_keep_ddr(t->aop_bound, t->pmp_bound, t->pmp_result,
				  sleep_slp_ddr_crashed,
				  sleep_slp_ddr_deep_once)) {
		writel(t->wake_slp_ddr | T8103_WAKE_SLP_DDR_ON, s->wake + T8103_WAKE_SLP_DDR);
		t->wake_slp_ddr_changed = true;
	} else if (t->wake_slp_ddr & T8103_WAKE_SLP_DDR_ON) {
		writel(t->wake_slp_ddr & ~T8103_WAKE_SLP_DDR_ON, s->wake + T8103_WAKE_SLP_DDR);
		t->wake_slp_ddr_changed = true;
	}
	for (i = 0; i < T8103_WAKE_WORDS; i++) {
		u32 mask = t8103_wake_platform[i] & ~t->wanted[i];

		writel(mask, s->wake + T8103_WAKE_MASK + 4 * i);
		s->wake_armed[i] = t8103_wake_valid[i] & ~mask;
	}
	/* E2: the latched sources cleared */
	for (i = 0; i < T8103_WAKE_WORDS; i++) {
		v = readl(s->wake + T8103_WAKE_STATUS + 4 * i);
		t->wake_entry[i] = v;
		writel(v, s->wake + T8103_WAKE_STATUS + 4 * i);
	}
	/* E3: the SoC clock muxes parked, each waited for */
	for (i = 0; i < ARRAY_SIZE(t8103_mux_park); i++) {
		void __iomem *reg = s->clk_mux + t8103_mux_park[i];

		writel(T8103_MUX_PARK_VAL, reg);
		if (readl_poll_timeout_atomic(reg, v, !(v & T8103_MUX_BUSY), 1,
					      T8103_MUX_TIMEOUT_US))
			t->mux_timeouts++;
	}
	/*
	 * Externally-clocked MCA power domains (ps_mca0..5) hang BUSY in the sleep sequencer
	 * if their NCO channel is disabled. Enable any disabled channel for the commit.
	 */
	t->nco_forced = 0;
	for (i = 0; i < T8103_NCO_CHANS; i++) {
		void __iomem *reg = t->nco + i * T8103_NCO_STRIDE;

		v = readl(reg);
		if (!(v & T8103_NCO_CTRL_EN)) {
			writel(v | T8103_NCO_CTRL_EN, reg);
			t->nco_forced |= BIT(i);
		}
	}
	for (i = 0; i < ARRAY_SIZE(t->mux_snap); i++)
		t->mux_snap[i] = readl(s->clk_mux + T8103_MUX_SOC + i * 4);
	/* E4: the CPU complexes' and voltage monitors' quiesce */
	t8103_quiesce(s);
	/* Keep bound PMP/PMS SRAM and PCIe, SIO, and ANS2 domains in hardware-controlled state. */
	{
		static const struct {
			u32 off;
			bool set_auto;
			bool pmp_only;
		} keep_tbl[] = {
			{ 0x3d8, true,  true  }, /* pmp */
			{ 0x3e0, true,  true  }, /* pms_sram */
			{ 0x1a0, true,  false }, /* pcie_ref */
			{ 0x348, false, false }, /* apcie */
			{ 0x3e8, true,  false }, /* apcie_gp */
			{ 0x1c0, true,  false }, /* sio_busif */
			{ 0x1c8, true,  false }, /* sio */
			{ 0x1d0, false, false }, /* sio_cpu */
			{ 0x3f0, true,  false }, /* ans2 */
		};

		for (i = 0; i < ARRAY_SIZE(keep_tbl); i++) {
			void __iomem *reg;
			u32 kv;

			if (keep_tbl[i].pmp_only && !t->pmp_bound)
				continue;
			reg = s->ps + keep_tbl[i].off;
			kv = readl(reg);

			if (FIELD_GET(PS_TARGET, kv) != 0xf) {
				writel((kv & ~(PS_TARGET | PS_FLAGS | PS_AUTO_ENABLE)) | 0xf, reg);
				if (readl_poll_timeout_atomic(reg, kv,
							      FIELD_GET(PS_ACTUAL, kv) == 0xf,
							      1, 10000))
					t->quiesce_timeouts++;
			}
			if (keep_tbl[i].set_auto && !(kv & PS_AUTO_ENABLE)) {
				writel((kv & ~PS_FLAGS) | PS_AUTO_ENABLE, reg);
				readl(reg);
			}
		}
	}
	/* E5: CPM power gating on */
	for (i = 0; i < ARRAY_SIZE(t8103_cpm); i++)
		writel(readl(s->ps + t8103_cpm[i]) | T8103_CPM_GATING, s->ps + t8103_cpm[i]);
	/* E6, E7: E cluster to 0 first, then P cluster to 0 */
	writel(readl(s->ps + T8103_CLUSTER_E) & ~PS_TARGET, s->ps + T8103_CLUSTER_E);
	writel(readl(s->ps + T8103_CLUSTER_P) & ~PS_TARGET, s->ps + T8103_CLUSTER_P);
	if (readl_poll_timeout_atomic(s->ps + T8103_CLUSTER_P, v, v == 0x10, 1, 10000))
		t->quiesce_timeouts++;
	t->cluster_state_saved[0] = readl(s->ps + T8103_CLUSTER_STATE0);
	t->cluster_state_saved[1] = readl(s->ps + T8103_CLUSTER_STATE1);
	writel(1, s->ps + T8103_CLUSTER_STATE0);
	writel(1, s->ps + T8103_CLUSTER_STATE1);
	/* E8: clear AUTO_ENABLE only on sio_cpu so bridge domains stay HW-managed */
	writel(readl(s->ps + 0x1d0) & ~PS_AUTO_ENABLE, s->ps + 0x1d0);
	/*
	 * E9: the S2R engine doesn't wait for SEP's power gate unless SEP was asked to sleep and
	 * gated, as the reference waits for before its last SMC step: an engine left waiting for
	 * a gate that never comes would stall with the watchdog standing still.
	 */
	t->sep_ps_gated = -ENODATA;
	if (apple_sleep_enclave.stop) {
		t->sep_ps_gated = readl_poll_timeout_atomic(s->ps + T8103_SEP_PS, v,
							    !FIELD_GET(PS_ACTUAL, v), 10,
							    T8103_SEP_GATE_US);
		t->sep_ps = v;
	}
	if (!apple_sleep_enclave.stop || t->sep_ps_gated) {
		writel(readl(s->ps + T8103_SEP_PG) & ~T8103_SEP_PG_WAIT, s->ps + T8103_SEP_PG);
		t->sep_pg_cleared = true;
	}
	/* Ensure cluster/PMGR/SEP updates complete before arming WDT and wake. */
	dsb(sy);
	writel(0, t->wdt_extra + 0x08);
	writel(0, t->wdt_extra + 0x0c);
	writel(0, s->wdt + 0x0c);
	/* E11: the watchdog from here to the wake */
	apple_sleep_set_wd2(s, T8103_WDT_COMMIT_SECS);
	/*
	 * E12: acknowledge and enable the PMU RTC/BAT and SPMI1 SIM wake vectors,
	 * then tell the PMU the AP is entering sleep and ack SPMI wake notification.
	 */
	writel(T8103_SPMI_VEC_RTC, s->spmi + T8103_SPMI_VEC_ACK);
	writel(readl(s->spmi + T8103_SPMI_VEC_ENABLE) | T8103_SPMI_VEC_RTC,
	       s->spmi + T8103_SPMI_VEC_ENABLE);
	writel(T8103_SPMI0_VEC1_BAT, s->spmi + T8103_SPMI0_VEC1_ACK);
	writel(readl(s->spmi + T8103_SPMI0_VEC1_ENABLE) | T8103_SPMI0_VEC1_BAT,
	       s->spmi + T8103_SPMI0_VEC1_ENABLE);
	writel(T8103_SPMI1_VEC0_SIM, t->spmi1 + T8103_SPMI1_VEC0_ACK);
	writel(readl(t->spmi1 + T8103_SPMI1_VEC0_ENABLE) | T8103_SPMI1_VEC0_SIM,
	       t->spmi1 + T8103_SPMI1_VEC0_ENABLE);
	writel(1, s->spmi + T8103_SPMI_WAKE_EN);
	writel(1, s->spmi + T8103_SPMI_WAKE_ACK);
	writel(1, t->spmi1 + T8103_SPMI_WAKE_EN);
	writel(1, t->spmi1 + T8103_SPMI_WAKE_ACK);
	/* E13: the PMU told the AP sleeps */
	t8103_pmu_write(s, T8103_PMU_BOOT_STAGE, T8103_PMU_STAGE_SLEEP);
	writel(1, s->spmi + T8103_SPMI_WAKE_ACK);
	writel(1, t->spmi1 + T8103_SPMI_WAKE_ACK);
	for (i = 0; i < T8103_WAKE_WORDS; i++) {
		v = readl(s->wake + T8103_WAKE_STATUS + 4 * i);
		if (v)
			writel(v, s->wake + T8103_WAKE_STATUS + 4 * i);
	}
	/* E14: every interrupt line masked, then one already raised taken */
	t8103_aic_mask_all();
	aic_sleep_ack();
	t8103_aic_ipi_quiesce(s);
	/* Order AIC mask/IPI quiesce before arming the S2R timer. */
	dsb(sy);
}

/* After the timer and the AIC's mask, the timer once more, as macOS writes it again then */
static void t8103_post_timer(struct apple_sleep *s)
{
	dsb(sy);
	writel(1, s->commit);
}

/* W3 to W7, on the boot core with the AIC restored, before any driver resumes */
static void t8103_sleep_wake(struct apple_sleep *s)
{
	struct t8103_sleep *t = &t8103_sleep;
	unsigned int i;
	int pmp_ret = 0;
	u32 v;

	writel(t->cluster_state_saved[0], s->ps + T8103_CLUSTER_STATE0);
	writel(t->cluster_state_saved[1], s->ps + T8103_CLUSTER_STATE1);
	t8103_aic_ipi_restore(s);
	t8103_dcs_wake_pre_slc(s);
	t8103_slc_on(s);
	t8103_dcs_wake_post_slc(s);
	if (t->dcs_perf_down && t->dcs_perf) {
		/* The wake left it at T8103_DCS_WAKE, or the sleep never happened. */
		t->dcs_perf_wake_val = readl(t->dcs_perf);
		t->dcs_perf_up_ok = t8103_dcs_step_to(t->dcs_perf, t->dcs_perf_saved & 0xf,
						      &t->dcs_perf_up_val);
		t->dcs_perf_down = false;
	}

	/* W3: the clusters back, E first */
	for (i = 0; i < ARRAY_SIZE(t8103_cluster); i++) {
		void __iomem *reg = s->ps + t8103_cluster[i];

		writel((readl(reg) & ~PS_TARGET) | CLUSTER_ON, reg);
		t->cluster_wake_ret[i] = readl_poll_timeout_atomic(reg, v,
								   !(v & T8103_CLUSTER_BUSY), 1,
								   CLUSTER_TIMEOUT_US);
	}
	s->cluster_e_ret = t->cluster_wake_ret[0];
	s->cluster_p_ret = t->cluster_wake_ret[1];

	/* W4: restore saved AUTO_ENABLE policy, parent before SIO, preserving flags */
	{
		static const unsigned int order[] = { 1, 0, 2 };

		for (i = 0; i < ARRAY_SIZE(order); i++) {
			unsigned int idx = order[i];
			u32 off = t8103_auto_off[idx];
			u32 word = readl(s->ps + off);
			u32 saved = t->auto_word[idx] & PS_AUTO_ENABLE;

			if ((word & PS_AUTO_ENABLE) == saved)
				continue;
			word &= ~(PS_AUTO_ENABLE | PS_FLAGS | PS_BUSY);
			writel(word | saved, s->ps + off);
			if (!saved && (word & PS_TARGET))
				sleep_ps_wait_on(s, off, word);
		}
	}
	/* W5: CPM gating as it was */
	for (i = 0; i < ARRAY_SIZE(t8103_cpm); i++)
		writel(t->cpm[i], s->ps + t8103_cpm[i]);
	/*
	 * W6: the clock muxes as they were. The sleep's own sequence leaves some muxes the
	 * commit had enabled parked or off (storage's among them): every one that differs from
	 * the commit goes back, then the parked ones.
	 */
	t->mux_fixed = 0;
	for (i = 0; i < ARRAY_SIZE(t->mux_snap); i++) {
		void __iomem *reg = s->clk_mux + T8103_MUX_SOC + i * 4;

		if (readl(reg) == t->mux_snap[i] || !(t->mux_snap[i] & BIT(31)))
			continue;
		writel(t->mux_snap[i], reg);
		if (readl_poll_timeout_atomic(reg, v, !(v & T8103_MUX_BUSY), 1,
					      T8103_MUX_TIMEOUT_US))
			t->mux_wake_timeouts++;
		t->mux_fixed |= BIT_ULL(i);
	}
	for (i = 0; i < ARRAY_SIZE(t8103_mux_park); i++) {
		void __iomem *reg = s->clk_mux + t8103_mux_park[i];

		writel(t->mux[i], reg);
		if (readl_poll_timeout_atomic(reg, v, !(v & T8103_MUX_BUSY), 1,
					      T8103_MUX_TIMEOUT_US))
			t->mux_wake_timeouts++;
	}
	/* Turn back off any NCO channel the commit enabled so clk-apple-nco state matches. */
	for (i = 0; i < T8103_NCO_CHANS; i++) {
		void __iomem *reg = t->nco + i * T8103_NCO_STRIDE;

		if (t->nco_forced & BIT(i))
			writel(readl(reg) & ~T8103_NCO_CTRL_EN, reg);
	}
	t->nco_forced = 0;
	/*
	 * A cluster's ACC answers only while the cluster is powered: after a real sleep both
	 * were off until W3, and an access before that is an external abort.
	 */
	t8103_unquiesce(s);
	/* SEP's power-gate wait, the alarm's vector and the wake mask as they were */
	if (t->sep_pg_cleared)
		writel(t->sep_pg, s->ps + T8103_SEP_PG);
	if (apple_sleep_enclave.stop) {
		v = readl(s->ps + T8103_SEP_PS);
		writel((v & ~0x0f000700U) | (0xfU << 24) | BIT(9), s->ps + T8103_SEP_PS);
	}
	writel(t->spmi_vec, s->spmi + T8103_SPMI_VEC_ENABLE);
	writel(t->spmi0_vec1, s->spmi + T8103_SPMI0_VEC1_ENABLE);
	writel(T8103_SPMI0_VEC1_BAT, s->spmi + T8103_SPMI0_VEC1_ACK);
	writel(t->spmi1_vec0, t->spmi1 + T8103_SPMI1_VEC0_ENABLE);
	writel(T8103_SPMI1_VEC0_SIM, t->spmi1 + T8103_SPMI1_VEC0_ACK);

	/* The clock-gated domains the commit lowered */
	for (i = 0; i < ARRAY_SIZE(t8103_cg_commit_off); i++) {
		if (t->cg_commit_off & BIT(i))
			sleep_ps_restore(s->ps + t8103_cg_commit_off[i], t->cg_saved[i]);
	}
	t8103_restore_apcie_gpio(s, t);
	if (t->commit_lowered & BIT(T8103_COMMIT_OFF_PMP))
		pmp_ret = sleep_ps_restore(s->ps + t8103_commit_off[T8103_COMMIT_OFF_PMP],
					   t->commit_saved[T8103_COMMIT_OFF_PMP]);
	if (t->commit_lowered & BIT(T8103_COMMIT_OFF_RMX))
		sleep_ps_restore(s->ps + t8103_commit_off[T8103_COMMIT_OFF_RMX],
				 t->commit_saved[T8103_COMMIT_OFF_RMX]);
	if (t->commit_lowered & BIT(T8103_COMMIT_OFF_GFX)) {
		int gfx_ret = pmp_ret ? pmp_ret :
			sleep_ps_restore(s->ps + t8103_commit_off[T8103_COMMIT_OFF_GFX],
					 t->commit_saved[T8103_COMMIT_OFF_GFX]);

		if (!gfx_ret && t->agx_saved_valid && t->agx_fabric) {
			for (i = 0; i < ARRAY_SIZE(t8103_agx_regs); i++)
				writel(t->agx_saved[i], t->agx_fabric + t8103_agx_regs[i]);
		}
		t->gfx_wake_err = gfx_ret;
		if (gfx_ret && t->gpu) {
			struct apple_sleep_coproc *gc = apple_sleep_coproc_find(&t->gpu->dev);

			if (gc)
				gc->wake_err = gfx_ret;
		}
	}
	t->commit_lowered = 0;
	t8103_restore_ans_fabric(s, t);
	t8103_restore_aon(s, t);
	/*
	 * The sleep reset every AP pin with the gpio domain, and the pin controller's driver
	 * puts back only the ones it configured: all of them back now, before any device
	 * resumes (storage's link doesn't come up without them).
	 */
	s->pins_lost = s->pins_saved_valid;
	apple_sleep_restore_pins();
	/* W7: what woke the SoC, for the report */
	for (i = 0; i < T8103_WAKE_WORDS; i++)
		s->wake_status[i] = readl(s->wake + T8103_WAKE_STATUS + 4 * i);
	for (i = 0; i < T8103_WAKE_WORDS; i++)
		writel(t->wake_mask[i], s->wake + T8103_WAKE_MASK + 4 * i);
	if (t->wake_slp_ddr_changed) {
		writel(t->wake_slp_ddr, s->wake + T8103_WAKE_SLP_DDR);
		t->wake_slp_ddr_changed = false;
	}

	/* Device resume can take a while: the watchdog until .end puts apple_wdt's back. */
	apple_sleep_set_wd2(s, T8103_WDT_RESUME_SECS);
}

/* At .wake and again at .end: the attempt's results, once */
static void t8103_sleep_finish(struct apple_sleep *s)
{
	struct t8103_sleep *t = &t8103_sleep;

	if (!t->attempt)
		return;
	t->attempt = false;
	t->ans_saved_valid = false;
	if (!t->committed)
		return;
	dev_info(s->dev, "T8103: commit: wake status at entry %08x %08x %08x %08x %08x, mux timeouts %u, SEP wait %s\n",
		 t->wake_entry[0], t->wake_entry[1], t->wake_entry[2], t->wake_entry[3],
		 t->wake_entry[4], t->mux_timeouts,
		 t->sep_pg_cleared ? "cleared" : "kept");
	dev_info(s->dev, "T8103: SEP power state %#x at the commit (gate wait %d)\n", t->sep_ps,
		 t->sep_ps_gated);
	dev_dbg(s->dev, "T8103: stopped PMP %#x SIO %#x DCP %#x DCPEXT %#x, memory cache %#x, quiesce timeouts %u, IPIs pending %#x\n",
		t->pmp_result, t->sio_result, t->dcp_result, t->dcpext_result, t->slc_result,
		t->quiesce_timeouts, t->aic_result);
	if (t->dcs_perf && (!t->dcs_perf_down_ok || !t->dcs_perf_up_ok))
		dev_warn(s->dev, "T8103: DRAM perf state %#x, down to %#x (%s), %#x after the wake, back to %#x (%s)\n",
			 t->dcs_perf_saved, t->dcs_perf_down_val,
			 t->dcs_perf_down_ok ? "ok" : "stuck", t->dcs_perf_wake_val,
			 t->dcs_perf_up_val, t->dcs_perf_up_ok ? "ok" : "stuck");
	if (t->mux_fixed)
		dev_info(s->dev, "T8103: clock muxes put back after the wake: %#llx\n",
			 t->mux_fixed);
	if (t->gfx_wake_err)
		dev_err(s->dev, "T8103: GFX power restore failed after wake: %d\n",
			t->gfx_wake_err);
	if (t->ans_wake_err)
		dev_err(s->dev, "T8103: ANS2 power restore failed after wake: %d\n",
			t->ans_wake_err);
	dev_info(s->dev, "T8103: wake status %08x %08x %08x %08x %08x, clusters %d %d, mux timeouts %u\n",
		 s->wake_status[0], s->wake_status[1], s->wake_status[2], s->wake_status[3],
		 s->wake_status[4], t->cluster_wake_ret[0], t->cluster_wake_ret[1],
		 t->mux_wake_timeouts);
}

static const struct apple_sleep_wake_name t8103_wake_names[] = {
	{ 12, "AOP.GPIO.IRQ4" }, { 14, "AOP.GPIO.IRQ6" },
	{ 54, "NUB.SPMI0Sw3IRQ" },
	{ 76, "SMC.CPUWakeupAP" }, { 81, "SMC.OutboxNotEmpty" },
	{ 133, "ATC0.USBWakeup" }, { 134, "ATC1.USBWakeup" },
};

/*
 * SEP must be bound (and have registered its sleep stop) for T8103 S2R entry;
 * committing with it missing stalls until the 60 s WD1 watchdog resets the
 * SoC. AOP must also be bound when iBoot started it (laptops), while desktop
 * Macs (J274 Mac mini) leave AOP unstarted (RUN=0) and disabled in DT.
 */
static const struct apple_sleep_gate_coproc t8103_gate_coprocs[] = {
	{ .compatible = "apple,sep", .strict_unbound = true },
	{ .compatible = "apple,t8103-aop", .run_index = 1,
	  .explicit_run_index = true, .allow_unstarted = true,
	  .strict_unbound = true },
};

static const struct apple_sleep_ops t8103_sleep_ops = {
	.deep_wfi_arm = t8103_deep_wfi_arm,
	.resume = t8103_resume_stub,
	.aic_mask_all = t8103_aic_mask_all,
	.aic_ack = aic_sleep_ack,
	.aic_restore = t8103_aic_restore,
	.map_regs = t8103_sleep_map_regs,
	.begin = t8103_sleep_begin,
	.pre_commit = t8103_pre_commit,
	.post_timer = t8103_post_timer,
	.check = t8103_sleep_check,
	.display_off = t8103_sleep_display_off,
	.prepare_regs = t8103_sleep_prepare_regs,
	.undo_regs = t8103_sleep_undo_regs,
	.commit_regs = t8103_sleep_commit_regs,
	.wake = t8103_sleep_wake,
	.finish = t8103_sleep_finish,
	.cpu_prepare = t8103_sleep_cpu_prepare,
	.cpu_restore = t8103_sleep_cpu_restore,
};

static const struct apple_sleep_soc t8103_sleep_soc = {
	.ops = &t8103_sleep_ops,
	.early_context = true,
	.early_cpu_wfi = false,
	.boot_wfi_delay_ms = 3,
	/* The wake mask is the AOP's global block, armed and read by the SoC's operations. */
	.own_wake = true,
	.wdt_wd1 = true,
	.smc_gen1_keys = true,
	.strict_gate_inventory = true,
	.gate_coprocs = t8103_gate_coprocs,
	.ngate_coprocs = ARRAY_SIZE(t8103_gate_coprocs),
	.ps = {
		.gpio = 0x130,
		.apcie_gp = 0x3e8,
	},
	.boot_mpidr = 0x0,
	.cpu_count = 8,
	/* MPIDR affinity 2 is the cluster: E 0.0.n, P 1.1.n; start bits 4 * cluster + core */
	.cpu_cluster_affinity = 0,
	.cpu_clusters = 2,
	.cpu_cores_per_cluster = 4,
	.cpu_start_stride = 4,
	.cpu_valid = t8103_sleep_cpu_valid,
	.cluster_cpu = { T8103_CLUSTER_E, T8103_CLUSTER_P },
	.ncluster_cpu = 2,
	.ndisp = 1,
	.display_power_dt = true,
	.display_legacy_no_wake = true,
	.display_13_5_wake = true,
	.stray = t8103_stray,
	.nstray = ARRAY_SIZE(t8103_stray),
	.pmu_usid = T8103_PMU_USID,
	.wake_mask = T8103_WAKE_MASK,
	.wake_status = T8103_WAKE_STATUS,
	.wake_words = T8103_WAKE_WORDS,
	.wake_last_word = 0x03ffffff,
	.wake_names = t8103_wake_names,
	.nwake_names = ARRAY_SIZE(t8103_wake_names),
};
