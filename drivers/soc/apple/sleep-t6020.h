/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/*
 * T6020 (M2 Pro) suspend to RAM. Included by sleep.c after the T8112 profile: the cores are
 * the same Avalanche/Blizzard generation, so the cache maintenance helpers, the PAC resume
 * stub and the core power controls are T8112's and T8103's.
 *
 * Untested here, as T8112: deep sleep is offered only with apple_sleep.deep=1 and is never the
 * default, and a sleep is a dry run that refuses after every check and before the first stop
 * unless apple_sleep.untested_commit=1.
 *
 * The commit and the wake are the J414s sequence that two J414s units slept and woke with
 * (aurora-silicon/linux#3336): macOS's sleep entry as traced under a hypervisor, replayed in
 * its order. Where T6020 differs from T8112:
 *  - The PMGR keeps its power words in four blocks: "ps" (west), "ps-east", "ps-aon" and
 *    "ps-gfx". This profile keeps its own books of all of them (sleep-t6020-tables.h); the
 *    shared lists stay empty.
 *  - Three CPU clusters at MPIDR affinity 1: E (0), P0 (1) and P1 (2), up to four cores each.
 *    J414s comes with 10 and 12 cores.
 *  - The internal display's coprocessor (firmware 13.5), the GPU, ANS and SIO have no stop of
 *    their own at the commit: it halts each CPU whose domain is still fully on, lowers the
 *    display and USB domains the drivers leave on, children first, then every word macOS has
 *    off at its commit. The display coprocessor is stopped cold: its driver restarts it.
 *  - The PMP is idled and stopped by its own driver in suspend_late (pmp-export.c).
 *  - The SoC's own fabric words go under AUTO_ENABLE, its clusters, clocks and PLL are parked,
 *    and the memory side is quiesced by macOS's writes (t6020_mem_writes).
 *  - WD0 and WD1 are off before the commit word. WD2, which the commit arms, is the safety net.
 *  - Each core cleans its L1 and arms CYC_OVRD; the last core of each cluster arms the
 *    cluster's ACC_OVRD, whose L2 flush the hardware does on the way down.
 *
 * T6021 (M2 Max) is the same die-0 layout with the Max's own blocks, which its node names
 * with a fifth power-word block, "ps-south". The commit then also covers, as macOS 13.5 does
 * at its sleep entry on J414c:
 *  - a sixth complex, the second display's (DISPLAY2);
 *  - eight memory controllers, not four: controllers 4 to 7 take the writes the fourth takes,
 *    their error enables are off over the commit with the others', and their SLC planes
 *    are turned back on at the wake with the others';
 *  - two more IOAs, whose error enables are cleared while their bridges are powered;
 *  - the third and fourth external display's system, front-end and CPU words, lowered, and
 *    five words macOS writes zero, all put back at the wake.
 */

/* "ps": the PMGR's west block */
#define T6020_PS_ECPM		0x060
#define T6020_PS_PCPM0		0x068
#define T6020_PS_PCPM1		0x070
#define T6020_PS_GPIO		0x120
#define T6020_PS_AFNC1_LW2	0x210
#define T6020_PS_ATC0_COMMON	0x228
#define T6020_PS_ATC1_COMMON	0x230
#define T6020_PS_ATC2_COMMON	0x238
#define T6020_PS_ATC3_COMMON	0x240
#define T6020_PS_DISPEXT1_SYS	0x248
#define T6020_PS_DISPEXT0_SYS	0x258
#define T6020_PS_ATC0_PCIE	0x278
#define T6020_PS_ATC1_PCIE	0x288
#define T6020_PS_ATC2_PCIE	0x298
#define T6020_PS_ATC3_PCIE	0x2a8
#define T6020_PS_DISPEXT1_FE	0x2b0
#define T6020_PS_DISPEXT1_CPU0	0x2b8
#define T6020_PS_DISPEXT0_FE	0x2c0
#define T6020_PS_PMP		0x2c8
#define T6020_PS_PMS_SRAM	0x2d0
#define T6020_PS_DISPEXT0_CPU0	0x2d8
#define T6020_PS_DISPEXT1_BE	0x328
#define T6020_PS_DISPEXT1_GP0	0x330
#define T6020_PS_DISPEXT1_GP1	0x338
#define T6020_PS_DISPEXT1_GP2	0x340
#define T6020_PS_DISPEXT1_PPP	0x348
#define T6020_PS_DISPEXT0_BE	0x350
#define T6020_PS_DISPEXT0_GP0	0x358
#define T6020_PS_DISPEXT0_GP1	0x360
#define T6020_PS_DISPEXT0_GP2	0x368
#define T6020_PS_DISPEXT0_PPP	0x370
#define T6020_PS_DISPEXT1_DP	0x378
#define T6020_PS_DISPEXT1_DSC	0x380
#define T6020_PS_DISPEXT0_DP	0x388
#define T6020_PS_DISPEXT0_DSC	0x398

/* "ps-east" */
#define T6020_PSE_AFNC2_LW1	0x178
#define T6020_PSE_ANS2		0x1a8
#define T6020_PSE_DISP0_SYS	0x1b0
#define T6020_PSE_SIO		0x1c0
#define T6020_PSE_DISP0_FE	0x1d0
#define T6020_PSE_DISP0_CPU0	0x1d8
#define T6020_PSE_SIO_CPU	0x1e0
#define T6020_PSE_DISP0_BE	0x290
#define T6020_PSE_DISP0_SPI	0x298
#define T6020_PSE_DISP0_SPMI	0x2a0
#define T6020_PSE_DISP0_GP0	0x2a8
#define T6020_PSE_DISP0_GP1	0x2b0
#define T6020_PSE_DISP0_GP2	0x2b8
#define T6020_PSE_DISP0_PPP	0x2c0
#define T6020_PSE_DISP0_BLC	0x2c8
#define T6020_PSE_DISP0_BRC	0x2d0
#define T6020_PSE_APCIE_GPSHR	0x3f8
#define T6020_PSE_APCIE_GP_SYS	0x418
#define T6020_PSE_APCIE_PHY_SW	0x428
#define T6020_PSE_SEP		0xc00

/* "ps-aon": PMGR_MINI */
#define T6020_PSA_MSG		0x078
#define T6020_PSA_ATC1_USB_AON	0x098
#define T6020_PSA_ATC2_USB_AON	0x0a0
#define T6020_PSA_ATC3_USB_AON	0x0a8
#define T6020_PSA_DEBUG_SWITCH	0x0c0
#define T6020_PSA_ATC0_USB	0x0c8
#define T6020_PSA_ATC1_USB	0x0d0
#define T6020_PSA_ATC2_USB	0x0d8
/* The last word of t6020_ps_words in "ps-aon" (MTP_DMA) */
#define T6020_PSA_LAST		0x130

/* "ps-gfx" */
#define T6020_PSG_AFR		0x100
#define T6020_PSG_GFX		0x108

/* "ps-south": T6021 only */
#define T6021_PSS_AFNC4_IOA	0x1a0
#define T6021_PSS_AFNC5_IOA	0x1b8
#define T6021_PSS_DISPEXT2_SYS	0x1d0
#define T6021_PSS_DISPEXT2_FE	0x1e0
#define T6021_PSS_DISPEXT2_CPU0	0x1e8
#define T6021_PSS_DISPEXT3_SYS	0x220
#define T6021_PSS_DISPEXT3_FE	0x230
#define T6021_PSS_DISPEXT3_CPU0	0x238

enum t6020_bank {
	T6020_PS,
	T6020_PS_EAST,
	T6020_PS_AON,
	T6020_PS_GFX,
	T6020_PS_SOUTH,
	T6020_BANKS,
};

/* A power word, and whether macOS has it off at its commit */
struct t6020_ps_word {
	u8 bank;
	bool macos_off;
	u16 offset;
};

/* One of macOS's memory-side writes: its page in t6020_mem_pages, width in bytes, offset, value */
struct t6020_mem_write {
	u8 page;
	u8 size;
	u16 offset;
	u64 val;
};

#include "sleep-t6020-tables.h"

/*
 * Lowered to target 0 at the commit: the reset, AUTO_ENABLE, unlatch, busy, device-disable and
 * flag bits cleared with the target, as macOS writes these words.
 */
#define T6020_PS_DOWN_CLEAR	(BIT(31) | PS_AUTO_ENABLE | PS_UNLATCH | BIT(11) | \
				 PS_DEV_DISABLE | PS_FLAGS | PS_TARGET)
/* Put back at the wake without the busy and flag bits the commit found */
#define T6020_PS_BACK_CLEAR	(BIT(11) | PS_FLAGS)
/* A word under AUTO_ENABLE with its target on, as macOS leaves the SoC's fabric at its commit */
#define T6020_PS_AUTO_ON	0x1000030fU
#define T6020_PS_POLL_US	10000
#define T6020_PS_OFF_US		2000
#define T6020_AFR_SETTLE_US	1000
#define T6020_APCIE_SETTLE_US	100
#define T6020_PS_WAKE_US	1000
#define T6020_PS_WAKE_PASSES	6
#define T6020_SEP_WAKE_US	500000
#define T6020_SEP_GATE_US	500000

/* "cluster": E, P0 and P1, the ANE's, the display's and the AVE/MSR complex's words */
#define T6020_CLUSTER_E		0x00
#define T6020_CLUSTER_P0	0x04
#define T6020_CLUSTER_P1	0x08
#define T6020_CLUSTER_ANE	0x0c
#define T6020_CLUSTER_DISP	0x10
#define T6021_CLUSTER_DISP2	0x14
#define T6020_CLUSTER_AVE	0x18
#define T6020_CLUSTER_TARGET	GENMASK(3, 0)
#define T6020_CLUSTERS		3
#define T6020_CORES		4

/*
 * In the commit's order; E goes last. The displays' and AVE's are polled until settled. The
 * last, the second display's, is T6021's only.
 */
static const u32 t6020_cluster_off[] = {
	T6020_CLUSTER_P0, T6020_CLUSTER_P1, T6020_CLUSTER_ANE, T6020_CLUSTER_AVE,
	T6020_CLUSTER_DISP, T6021_CLUSTER_DISP2,
};

#define T6020_CLUSTER_FIRST_POLL	3
#define T6020_NCLUSTER_OFF		(ARRAY_SIZE(t6020_cluster_off) - 1)

/* "pwrgate": the three CPM power-gate words */
#define T6020_PWRGATE_CPM0	0x30
#define T6020_PWRGATE_CPM1	0x34
#define T6020_PWRGATE_CPM2	0x38

/* "clk-mux": the SoC clocks the commit parks, in macOS's order; "pll": its PLL's off word */
static const u32 t6020_clk_park[] = { 0x160, 0x168, 0x164, 0x158, 0x16c };

/*
 * "clk-mux": the MCA clock muxes, whose source the boot loader sets (aura's
 * clk_set_mca_muxes(), from /arm-io/mca-switch's reg[2]). Deep sleep parks them on
 * the 24 MHz bypass, as measured on T8122, so the audio clocks are too fast after
 * the wake until their source is selected again. A mux only completes the switch,
 * clearing T6020_CLK_BUSY, while that source (an NCO channel) runs.
 */
static const u32 t6020_clk_mca[] = { 0x7c, 0x80, 0x84, 0x88, 0x8c, 0x90 };
#define T6020_CLK_SEL		(BIT(31) | GENMASK(27, 24))
#define T6020_NCO_COMPATIBLE	"apple,t6020-nco"
#define T6020_NCO_CHANS		5
#define T6020_NCO_REGSIZE	20
#define T6020_NCO_STRIDE	0x4000
#define T6020_NCO_CTRL		0x00
#define T6020_NCO_DIV		0x04
#define T6020_NCO_INC1		0x08
#define T6020_NCO_INC2		0x0c
#define T6020_NCO_ACCINIT	0x10
#define T6020_NCO_CTRL_EN	BIT(31)

#define T6020_CLK_KEEP		0x70ffffffU
#define T6020_CLK_PARK		BIT(31)
#define T6020_CLK_BUSY		BIT(30)
#define T6020_PLL_MODE		GENMASK(5, 3)
#define T6020_PLL_MODE_OFF	3
#define T6020_PLL_OFF_REQ	BIT(1)
#define T6020_PLL_ON		BIT(0)
#define T6020_PLL_BUSY		BIT(31)

/* "aon-cfg": with both bits set, AFR stays powered across the sleep */
#define T6020_AON_AFR_KEEP	GENMASK(19, 18)

/*
 * AMCC error enables, one pair of words per memory controller: off over the commit, as on
 * T8140. T6020 has four controllers, T6021 eight.
 */
#define T6020_AMCC_PLANES	4
#define T6021_AMCC_PLANES	8
#define T6020_AMCC_ERR(p)	(0x200021000ULL + (p) * 0x1000000ULL)
#define T6020_AMCC_DSID_AGE_OUT	BIT(26)
#define T6020_AMCC_UNEXP_RT_HIT	BIT(8)

/*
 * The SLC: four planes per memory controller, each with its enable and its ways' status. The
 * memory side's writes turn every plane off through its controller's multicast word, and
 * nothing turns them back on but the boot loader at a cold boot. The wake turns each plane
 * that was on at the commit back on as the boot loader does: a 1, then 12 data and 12 tag ways.
 */
#define T6020_SLC_PLANES	4
#define T6020_SLC(c, p)		(0x200001c00ULL + (c) * 0x1000000ULL + (p) * 0x40000ULL)
#define T6020_SLC_ENABLE	0x0
#define T6020_SLC_STATUS	0x4
#define T6020_SLC_ON		1
#define T6020_SLC_WAYS		GENMASK(13, 4)
#define T6020_SLC_WAYS_ON	0x18c0
#define T6020_SLC_ON_US		10000

/*
 * The coprocessors whose CPU the commit halts if their domain is still fully on: GPU, ANS,
 * SIO, PMP and the internal display (ADT reg[0] of /arm-io/gfx-asc, ans, sio, pmp and dcp).
 * Each ASC's I2A mailbox control is written as macOS leaves it (receive off), then its CPU
 * control 0. For the display only the receive enable is cleared.
 */
#define T6020_ASC_CPU_CONTROL	0x44
#define T6020_ASC_I2A_CONTROL	0x8114
#define T6020_ASC_I2A_RECV_EN	BIT(0)
#define T6020_ASC_CPU_RUN	BIT(4)

static const struct {
	phys_addr_t asc;
	u32 i2a;
	u8 bank;
	u16 ps;
} t6020_asc_halt[] = {
	{ 0x406400000ULL, 0x21100, T6020_PS_GFX, T6020_PSG_GFX },
	{ 0x347400000ULL, 0x24400, T6020_PS_EAST, T6020_PSE_ANS2 },
	{ 0x39bc00000ULL, 0x29900, T6020_PS_EAST, T6020_PSE_SIO },
	{ 0x28ec00000ULL, 0x21100, T6020_PS, T6020_PS_PMP },
	{ 0x389c00000ULL, 0, T6020_PS_EAST, T6020_PSE_DISP0_CPU0 },
};

/*
 * Held by their drivers or by iBoot: the GPU, the display complexes and the USB hosts, children
 * first
 */
static const struct t6020_ps_word t6020_held_off[] = {
	/* Before AFR, which reaches its power word */
	{ T6020_PS_GFX, false, T6020_PSG_GFX },
	{ T6020_PS, false, T6020_PS_DISPEXT0_DSC },
	{ T6020_PS, false, T6020_PS_DISPEXT0_DP },
	{ T6020_PS, false, T6020_PS_DISPEXT0_PPP },
	{ T6020_PS, false, T6020_PS_DISPEXT0_GP2 },
	{ T6020_PS, false, T6020_PS_DISPEXT0_GP1 },
	{ T6020_PS, false, T6020_PS_DISPEXT0_GP0 },
	{ T6020_PS, false, T6020_PS_DISPEXT0_BE },
	{ T6020_PS, false, T6020_PS_DISPEXT0_CPU0 },
	{ T6020_PS, false, T6020_PS_DISPEXT0_FE },
	{ T6020_PS, false, T6020_PS_DISPEXT0_SYS },
	{ T6020_PS, false, T6020_PS_DISPEXT1_DSC },
	{ T6020_PS, false, T6020_PS_DISPEXT1_DP },
	{ T6020_PS, false, T6020_PS_DISPEXT1_PPP },
	{ T6020_PS, false, T6020_PS_DISPEXT1_GP2 },
	{ T6020_PS, false, T6020_PS_DISPEXT1_GP1 },
	{ T6020_PS, false, T6020_PS_DISPEXT1_GP0 },
	{ T6020_PS, false, T6020_PS_DISPEXT1_BE },
	{ T6020_PS, false, T6020_PS_DISPEXT1_CPU0 },
	{ T6020_PS, false, T6020_PS_DISPEXT1_FE },
	{ T6020_PS, false, T6020_PS_DISPEXT1_SYS },
	{ T6020_PS_EAST, false, T6020_PSE_DISP0_BRC },
	{ T6020_PS_EAST, false, T6020_PSE_DISP0_BLC },
	{ T6020_PS_EAST, false, T6020_PSE_DISP0_PPP },
	{ T6020_PS_EAST, false, T6020_PSE_DISP0_GP2 },
	{ T6020_PS_EAST, false, T6020_PSE_DISP0_GP1 },
	{ T6020_PS_EAST, false, T6020_PSE_DISP0_GP0 },
	{ T6020_PS_EAST, false, T6020_PSE_DISP0_SPMI },
	{ T6020_PS_EAST, false, T6020_PSE_DISP0_SPI },
	{ T6020_PS_EAST, false, T6020_PSE_DISP0_BE },
	{ T6020_PS_EAST, false, T6020_PSE_DISP0_CPU0 },
	{ T6020_PS_EAST, false, T6020_PSE_DISP0_FE },
	{ T6020_PS_EAST, false, T6020_PSE_DISP0_SYS },
	{ T6020_PS_AON, false, T6020_PSA_ATC0_USB },
	{ T6020_PS_AON, false, T6020_PSA_ATC1_USB },
	{ T6020_PS_AON, false, T6020_PSA_ATC2_USB },
};

/* Lowered with their state saved: the ATC complexes, children first */
static const u32 t6020_atc_off[] = {
	T6020_PS_ATC0_PCIE, T6020_PS_ATC1_PCIE, T6020_PS_ATC2_PCIE, T6020_PS_ATC3_PCIE,
	T6020_PS_ATC0_COMMON, T6020_PS_ATC1_COMMON, T6020_PS_ATC2_COMMON, T6020_PS_ATC3_COMMON,
};

/* In "ps-aon" */
static const u32 t6020_aon_off[] = {
	T6020_PSA_ATC1_USB_AON, T6020_PSA_ATC2_USB_AON, T6020_PSA_ATC3_USB_AON, T6020_PSA_MSG,
};

/* The PMP's, after its driver's stop */
static const u32 t6020_pmp_off[] = { T6020_PS_PMP, T6020_PS_PMS_SRAM };

/*
 * The PCIe root complex's teardown, macOS's writes, while its system domain is still on: link
 * training off in stages, then the port's reset (ADT /arm-io/apcie).
 */
#define T6020_APCIE_RC		0x59e008000ULL
#define T6020_APCIE_PORT	0x59c000400ULL
static const u32 t6020_apcie_rc_down[] = { 0x1f0c383, 0x1f0c381, 0x1f0c380, 0x1f0c080 };
#define T6020_APCIE_PORT_DOWN	0xc0f00010U
static const u16 t6020_apcie_up[] = {
	T6020_PSE_APCIE_GPSHR, T6020_PSE_APCIE_GP_SYS, T6020_PSE_APCIE_PHY_SW,
};

/*
 * T6021: the memory side's writes to the fourth controller go to controllers 4 to 7 too, one
 * controller's stride apart, and the IOA error-enable clear to IOAs 4 and 5 while their
 * bridges (AFNC4_IOA, AFNC5_IOA) are powered.
 */
#define T6021_MCC3		0x203000000ULL
#define T6021_MCC_STRIDE	0x1000000ULL
#define T6021_MCC_EXTRA		4
#define T6020_IOA_ERR_EN	0xa00
#define T6020_IOA3		0x400000000ULL

static const struct {
	phys_addr_t ioa;
	u16 bridge;
} t6021_ioa[] = {
	{ 0x480000000ULL, T6021_PSS_AFNC4_IOA },
	{ 0x500000000ULL, T6021_PSS_AFNC5_IOA },
};

/* T6021: the external displays macOS has down at its commit that T6020 lacks, children first */
static const u16 t6021_south_off[] = {
	T6021_PSS_DISPEXT3_CPU0, T6021_PSS_DISPEXT3_FE, T6021_PSS_DISPEXT3_SYS,
	T6021_PSS_DISPEXT2_CPU0, T6021_PSS_DISPEXT2_FE, T6021_PSS_DISPEXT2_SYS,
};

/*
 * T6021: words macOS writes zero at its sleep entry there. One by the GPU's power words, one
 * by the east block's, two performance-counter words by the south block, and the second
 * display's rail.
 */
static const phys_addr_t t6021_zero[] = {
	0x404e90000ULL, 0x2902a2000ULL, 0x28e69c000ULL, 0x28e670000ULL, 0x28e0cc800ULL,
};

/* nub-spmi0: the PMU's response vectors (its RTC alarm is bit 2), as T8103's */
#define T6020_SPMI_VEC_WORDS	8

/* WD2's bite, for the report */
#define T6020_WDT_WD2_BITE	0x24

/* The SoC's wake controller: nine mask words, then nine status words; 256..262 in the last */
#define T6020_WAKE_LAST_WORD	GENMASK(6, 0)

static struct {
	void __iomem *bank[T6020_BANKS];
	void __iomem *clk_mux;
	void __iomem *pll;
	void __iomem *aon_cfg;
	void __iomem *nco;
	void __iomem *spmi1;
	void __iomem *apcie_rc;
	void __iomem *apcie_port;
	void __iomem *amcc[T6021_AMCC_PLANES];
	void __iomem *slc[T6021_AMCC_PLANES * T6020_SLC_PLANES];
	void __iomem *asc[ARRAY_SIZE(t6020_asc_halt)];
	void __iomem *mem[ARRAY_SIZE(t6020_mem_pages)];

	/* T6021's own blocks: set when the node has "ps-south" */
	bool max;
	unsigned int amcc_planes;
	unsigned int nclusters;
	void __iomem *mem_extra[ARRAY_SIZE(t6020_mem_pages)][T6021_MCC_EXTRA];
	void __iomem *ioa_extra[ARRAY_SIZE(t6021_ioa)];
	void __iomem *zero[ARRAY_SIZE(t6021_zero)];
	u32 south[ARRAY_SIZE(t6021_south_off)];
	u32 zero_saved[ARRAY_SIZE(t6021_zero)];
	u8 south_stuck;

	/* As the commit found them, for the wake */
	u32 ps[ARRAY_SIZE(t6020_ps_words)];
	u32 atc[ARRAY_SIZE(t6020_atc_off)];
	u32 aon[ARRAY_SIZE(t6020_aon_off)];
	u32 pmp[ARRAY_SIZE(t6020_pmp_off)];
	u32 fabric[3];
	u32 afr, sio, sio_cpu, sep;
	u32 cluster[ARRAY_SIZE(t6020_cluster_off)];
	u32 cluster_e;
	u32 clk[ARRAY_SIZE(t6020_clk_park)];
	u32 clk_mca[ARRAY_SIZE(t6020_clk_mca)];
	u32 nco_saved[T6020_NCO_CHANS][5];
	u8 nco_chans;
	u8 clk_mca_stuck;
	u32 pll_saved;
	u32 amcc_saved[T6021_AMCC_PLANES][2];
	u32 slc_on;
	u32 spmi_vec[T6020_SPMI_VEC_WORDS];
	bool saved;

	/* This attempt's results, reported once at .finish */
	bool committed;
	u8 asc_halted;
	u8 held_stuck;
	u8 off_stuck;
	u8 cluster_stuck;
	u32 sep_commit;
	u32 wake_entry[WAKE_WORDS];
	u32 wd2[3];
	u32 cluster_woke[T6020_CLUSTERS];
	u32 sep_woke;
	int sep_ret;
	u32 slc_back;
	unsigned int ps_restored, ps_left;

	/* A dry run's reads of what the commit would write, reported at .finish */
	bool dry;
	u32 dry_cluster[ARRAY_SIZE(t6020_cluster_off) + 1];
	u32 dry_cpm[3];
	u32 dry_word[8];
	u32 dry_south[ARRAY_SIZE(t6021_south_off)];
	u32 dry_bridge[ARRAY_SIZE(t6021_ioa)];
	unsigned int dry_off_on, dry_held_on;
	u8 dry_halt;
} t6020;

/*
 * Each core's deep WFI: the cores of a cluster go down before its last one arms the cluster's
 * ACC_OVRD, and the boot core waits for every other core. One cache line per slot.
 */
struct t6020_wfi_slot {
	atomic_t ready;
} __aligned(64);
static struct t6020_wfi_slot t6020_wfi_ready[T6020_CLUSTERS * T6020_CORES];
static u32 t6020_wfi_expected, t6020_wfi_last;
#define T6020_WFI_SIBLINGS_MS	10
#define T6020_WFI_ALL_MS	20
#define T6020_WFI_SETTLE_US	3000

static DEFINE_PER_CPU(u64, t6020_cyc_saved);
static DEFINE_PER_CPU(u64, t6020_acc_saved);
static DEFINE_PER_CPU(bool, t6020_ovrd_saved);

static inline void __iomem *t6020_ps_reg(u8 bank, u32 offset)
{
	return t6020.bank[bank] + offset;
}

/*
 * SIO's AXI2AF bridge: its fabric idle settings (from JJRPF's T6020 port, linux#3336), without
 * which AFNC2 doesn't gate on its own at the commit. Only with SIO's domain on.
 */
#define T6020_AXI2AF		0x39a000000ULL
static void __iomem *t6020_axi2af, *t6020_dcpext_asc[2];
static const struct {
	u32 off, mask, val;
} t6020_axi2af_tunables[] = {
	{ 0x000, 0x3, 0x1 }, { 0x00c, 0xfffff, 0xd }, { 0x010, 0xfffff, 0xc },
	{ 0x014, 0xfff, 0x1 }, { 0x018, 0xfff, 0x1 }, { 0x01c, 0xfff, 0x3 },
	{ 0x020, 0xfff, 0x3 }, { 0x024, 0xfff, 0x3 }, { 0x028, 0xfff, 0x3 },
	{ 0x02c, 0xfff, 0x3 }, { 0x108, 0x3, 0x1 }, { 0x10c, 0xfffff, 0xd },
	{ 0x110, 0xfffff, 0xc }, { 0x114, 0xfff, 0x1 }, { 0x118, 0xfff, 0x1 },
	{ 0x11c, 0xfff, 0x3 }, { 0x120, 0xfff, 0x3 }, { 0x124, 0xfff, 0x3 },
	{ 0x128, 0xfff, 0x3 }, { 0x12c, 0xfff, 0x3 }, { 0x400, 0xc00103ff, 0xc0010010 },
	{ 0xa00, 0x1ffffff, 0x1ffffff },
};

/* ANE's, ISP's and the encoder's own words, with their parents: all off at macOS's commit */
static const struct {
	u8 bank, n;
	u16 offset, parent;
} t6020_sub_off[] = {
	{ T6020_PS, 7, 0x4000, 0x260 },
	{ T6020_PS_EAST, 7, 0x4000, 0x1c8 },
	{ T6020_PS_EAST, 5, 0x8000, 0x3e0 },
};

static void t6020_axi2af_tune(void)
{
	unsigned int i;

	if (!t6020_axi2af ||
	    FIELD_GET(PS_ACTUAL, readl(t6020_ps_reg(T6020_PS_EAST, T6020_PSE_SIO))) !=
	    FIELD_MAX(PS_ACTUAL))
		return;
	for (i = 0; i < ARRAY_SIZE(t6020_axi2af_tunables); i++) {
		void __iomem *reg = t6020_axi2af + t6020_axi2af_tunables[i].off;

		writel((readl(reg) & ~t6020_axi2af_tunables[i].mask) |
		       t6020_axi2af_tunables[i].val, reg);
	}
}

/*
 * The idle settings of ANS's AXI2AF bridge (ADT /arm-io/ans reg[4]), which the boot loader
 * programs from the ADT's afc-aiu-ans-dual-tunables. A firmware sleep resets them all, and
 * without them ps_ans2 never gates on its own again, as on T8103.
 */
#define T6020_ANS_AXI2AF	0x349000000ULL
static const u16 t6020_ans_regs[] = {
	0x000, 0x00c, 0x010, 0x014, 0x018, 0x01c, 0x020, 0x024, 0x028, 0x02c, 0x030, 0x034,
	0x108, 0x10c, 0x110, 0x114, 0x118, 0x11c, 0x120, 0x124, 0x128, 0x12c, 0x130, 0x134,
	0x400, 0xa00,
};

static struct {
	void __iomem *axi2af;
	u32 ps, saved[ARRAY_SIZE(t6020_ans_regs)];
	bool valid;
	int err;
} t6020_ans;

static int t6020_ans_ps_restore(void __iomem *reg, u32 saved)
{
	KUNIT_STATIC_STUB_REDIRECT(t6020_ans_ps_restore, reg, saved);
	return sleep_ps_restore(reg, saved);
}

/* Before the devices suspend, with ANS2's domain held on for the reads if it gated by itself. */
static void t6020_ans_save(void __iomem *ps_reg)
{
	unsigned int i;
	u32 ps;

	t6020_ans.valid = false;
	t6020_ans.err = 0;
	if (!t6020_ans.axi2af)
		return;
	ps = readl(ps_reg);
	if (FIELD_GET(PS_TARGET, ps) != FIELD_MAX(PS_TARGET))
		return;
	t6020_ans.err = t6020_ans_ps_restore(ps_reg, ps & ~PS_AUTO_ENABLE);
	if (!t6020_ans.err) {
		for (i = 0; i < ARRAY_SIZE(t6020_ans_regs); i++)
			t6020_ans.saved[i] = readl(t6020_ans.axi2af + t6020_ans_regs[i]);
		t6020_ans.ps = ps;
		t6020_ans.valid = true;
	}
	if (ps & PS_AUTO_ENABLE)
		t6020_ans_ps_restore(ps_reg, ps);
}

/* At the wake, once ANS2's parents are back: on for the writes, then its word as it was. */
static void t6020_ans_restore(void __iomem *ps_reg)
{
	unsigned int i;

	if (!t6020_ans.valid)
		return;
	t6020_ans.valid = false;
	t6020_ans.err = t6020_ans_ps_restore(ps_reg, t6020_ans.ps & ~PS_AUTO_ENABLE);
	if (t6020_ans.err)
		return;
	for (i = 0; i < ARRAY_SIZE(t6020_ans_regs); i++)
		writel(t6020_ans.saved[i], t6020_ans.axi2af + t6020_ans_regs[i]);
	if (t6020_ans.ps & PS_AUTO_ENABLE)
		t6020_ans_ps_restore(ps_reg, t6020_ans.ps);
}

static int t6020_sleep_begin(struct apple_sleep *s)
{
	t6020_axi2af_tune();
	t6020_ans_save(t6020_ps_reg(T6020_PS_EAST, T6020_PSE_ANS2));
	return 0;
}

/* The NCO block, shared with its clock driver: mapped, not requested, as on T8122. */
static void __iomem *t6020_map_nco(struct apple_sleep *s, u8 *chans)
{
	struct device_node *np = of_find_compatible_node(NULL, NULL, T6020_NCO_COMPATIBLE);
	void __iomem *base = NULL;
	struct resource res;

	if (np && of_device_is_available(np) && !of_address_to_resource(np, 0, &res) &&
	    resource_size(&res) >= T6020_NCO_REGSIZE) {
		*chans = min_t(resource_size_t, T6020_NCO_CHANS,
			       (resource_size(&res) - T6020_NCO_REGSIZE) / T6020_NCO_STRIDE + 1);
		base = t8103_ioremap(s, res.start, resource_size(&res));
	}
	of_node_put(np);
	return base;
}

static void __iomem *t6020_map(struct apple_sleep *s, const char *name, resource_size_t min,
			       struct resource *out)
{
	struct device_node *np = s->dev->of_node;
	struct resource res;
	int index;

	index = of_property_match_string(np, "reg-names", name);
	if (index < 0)
		return IOMEM_ERR_PTR(index);
	if (of_address_to_resource(np, index, &res))
		return IOMEM_ERR_PTR(-EINVAL);
	if (resource_size(&res) < min)
		return IOMEM_ERR_PTR(-EINVAL);
	if (out)
		*out = res;

	return t8103_ioremap(s, res.start, resource_size(&res)) ?: IOMEM_ERR_PTR(-ENOMEM);
}

static int t6020_sleep_map_regs(struct apple_sleep *s)
{
	static const struct {
		const char *name;
		size_t offset;
		resource_size_t min;
	} regs[] = {
		{ "pwrgate", offsetof(struct apple_sleep, pwrgate), T6020_PWRGATE_CPM2 + 4 },
		{ "cpu-start", offsetof(struct apple_sleep, cpu_start),
		  CPU_START_CLUSTER(T6020_CLUSTERS - 1) + 4 },
		{ "cluster", offsetof(struct apple_sleep, cluster), T6020_CLUSTER_AVE + 4 },
		{ "commit", offsetof(struct apple_sleep, commit), 4 },
		{ "wdt", offsetof(struct apple_sleep, wdt), WDT_WD2_CTL + 4 },
		{ "spmi", offsetof(struct apple_sleep, spmi), SPMI_NOTIFY_ACK + 4 },
		{ "wake", offsetof(struct apple_sleep, wake), 0x30 + WAKE_WORDS * 4 },
		{ "ps-aon", offsetof(struct apple_sleep, ps_aon), T6020_PSA_LAST + 4 },
	};
	struct device_node *np;
	unsigned int i;
	int ret;

	s->ps = t6020_map(s, "ps", T6020_PS_DISPEXT0_DSC + 4, &s->ps_res);
	if (IS_ERR(s->ps))
		return dev_err_probe(s->dev, PTR_ERR(s->ps), "no ps registers\n");
	for (i = 0; i < ARRAY_SIZE(regs); i++) {
		void __iomem **field = (void __iomem **)((u8 *)s + regs[i].offset);

		*field = t6020_map(s, regs[i].name, regs[i].min, NULL);
		if (IS_ERR(*field))
			return dev_err_probe(s->dev, PTR_ERR(*field), "no %s registers\n",
					     regs[i].name);
	}
	t6020.bank[T6020_PS] = s->ps;
	t6020.bank[T6020_PS_AON] = s->ps_aon;
	t6020.bank[T6020_PS_EAST] = t6020_map(s, "ps-east", T6020_PSE_SEP + 4, NULL);
	t6020.bank[T6020_PS_GFX] = t6020_map(s, "ps-gfx", T6020_PSG_GFX + 4, NULL);
	t6020.clk_mux = t6020_map(s, "clk-mux", 0x170, NULL);
	t6020.pll = t6020_map(s, "pll", 4, NULL);
	t6020.aon_cfg = t6020_map(s, "aon-cfg", 4, NULL);
	t6020.nco = t6020_map_nco(s, &t6020.nco_chans);
	if (IS_ERR(t6020.bank[T6020_PS_EAST]) || IS_ERR(t6020.bank[T6020_PS_GFX]) ||
	    IS_ERR(t6020.clk_mux) || IS_ERR(t6020.pll) || IS_ERR(t6020.aon_cfg))
		return dev_err_probe(s->dev, -ENODEV, "a T6020 PMGR block is missing\n");
	/* The second SPMI bus is only acknowledged at the commit. */
	t6020.spmi1 = t6020_map(s, "spmi1", SPMI_NOTIFY_ACK + 4, NULL);
	if (IS_ERR(t6020.spmi1))
		t6020.spmi1 = NULL;

	/*
	 * T6021's fifth power-word block, and with it the Max's other blocks. A node that
	 * doesn't name it is a T6020. One that names it, or is a T6021's, and can't have it
	 * mapped doesn't get T6020's sequence instead: the probe fails.
	 */
	t6020.bank[T6020_PS_SOUTH] = NULL;
	t6020.max = of_property_match_string(s->dev->of_node, "reg-names", "ps-south") >= 0;
	if (!t6020.max && of_device_is_compatible(s->dev->of_node, "apple,t6021-sleep"))
		return dev_err_probe(s->dev, -EINVAL, "a T6021 node without ps-south\n");
	if (t6020.max) {
		t6020.bank[T6020_PS_SOUTH] = t6020_map(s, "ps-south",
						       T6021_PSS_DISPEXT3_CPU0 + 4, NULL);
		if (IS_ERR(t6020.bank[T6020_PS_SOUTH]))
			return dev_err_probe(s->dev, PTR_ERR(t6020.bank[T6020_PS_SOUTH]),
					     "no ps-south registers\n");
	}
	t6020.amcc_planes = t6020.max ? T6021_AMCC_PLANES : T6020_AMCC_PLANES;
	t6020.nclusters = T6020_NCLUSTER_OFF + t6020.max;

	for (i = 0; i < t6020.amcc_planes; i++) {
		t6020.amcc[i] = t8103_ioremap(s, T6020_AMCC_ERR(i), 0x10);
		if (!t6020.amcc[i])
			return -ENOMEM;
	}
	for (i = 0; i < t6020.amcc_planes * T6020_SLC_PLANES; i++) {
		t6020.slc[i] = t8103_ioremap(s, T6020_SLC(i / T6020_SLC_PLANES,
							  i % T6020_SLC_PLANES), 8);
		if (!t6020.slc[i])
			return -ENOMEM;
	}
	for (i = 0; i < ARRAY_SIZE(t6020_asc_halt); i++) {
		t6020.asc[i] = t8103_ioremap(s, t6020_asc_halt[i].asc, T6020_ASC_I2A_CONTROL + 4);
		if (!t6020.asc[i])
			return -ENOMEM;
	}
	t6020_axi2af = t8103_ioremap(s, T6020_AXI2AF, 0x1000);
	t6020_ans.axi2af = t8103_ioremap(s, T6020_ANS_AXI2AF, 0x1000);
	t6020_dcpext_asc[0] = t8103_ioremap(s, 0x289c00000ULL, T6020_ASC_I2A_CONTROL + 4);
	t6020_dcpext_asc[1] = t8103_ioremap(s, 0x315c00000ULL, T6020_ASC_I2A_CONTROL + 4);
	t6020.apcie_rc = t8103_ioremap(s, T6020_APCIE_RC, 8);
	t6020.apcie_port = t8103_ioremap(s, T6020_APCIE_PORT, 4);
	if (!t6020.apcie_rc || !t6020.apcie_port)
		return -ENOMEM;
	for (i = 0; i < ARRAY_SIZE(t6020_mem_pages); i++) {
		t6020.mem[i] = t8103_ioremap(s, t6020_mem_pages[i], SZ_16K);
		if (!t6020.mem[i])
			return -ENOMEM;
	}
	if (t6020.max) {
		unsigned int k;

		for (i = 0; i < ARRAY_SIZE(t6020_mem_pages); i++) {
			if (t6020_mem_pages[i] < T6021_MCC3 ||
			    t6020_mem_pages[i] >= T6021_MCC3 + T6021_MCC_STRIDE)
				continue;
			for (k = 0; k < T6021_MCC_EXTRA; k++) {
				t6020.mem_extra[i][k] =
					t8103_ioremap(s, t6020_mem_pages[i] +
							 (k + 1) * T6021_MCC_STRIDE, SZ_16K);
				if (!t6020.mem_extra[i][k])
					return -ENOMEM;
			}
		}
		for (i = 0; i < ARRAY_SIZE(t6021_ioa); i++) {
			t6020.ioa_extra[i] =
				t8103_ioremap(s, t6021_ioa[i].ioa + T6020_IOA_ERR_EN, 4);
			if (!t6020.ioa_extra[i])
				return -ENOMEM;
		}
		for (i = 0; i < ARRAY_SIZE(t6021_zero); i++) {
			t6020.zero[i] = t8103_ioremap(s, t6021_zero[i], 4);
			if (!t6020.zero[i])
				return -ENOMEM;
		}
	}

	ret = apple_sleep_read_wake_sources(s);
	if (ret)
		return ret;

	/*
	 * The AP pins' controller stays powered through the noirq phase: SEP answers its sleep
	 * request only with the GPIO domain on (as on T8103).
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

	s->driver_down = devm_bitmap_zalloc(s->dev, resource_size(&s->ps_res) / 4, GFP_KERNEL);
	if (!s->driver_down)
		return -ENOMEM;

	return apple_sleep_alloc_books(s);
}

/*
 * A dry run stops before the commit: here it reads, and only reads, the always-on words the
 * commit would write, so a wrong block shows before a real sleep does. No coprocessor's own
 * registers: only power words say what the commit would halt.
 */
static void t6020_dry_read(struct apple_sleep *s)
{
	unsigned int i;
	u32 v;

	memset(t6020.dry_cluster, 0, sizeof(t6020.dry_cluster));
	for (i = 0; i < t6020.nclusters; i++)
		t6020.dry_cluster[i] = readl(s->cluster + t6020_cluster_off[i]);
	t6020.dry_cluster[ARRAY_SIZE(t6020_cluster_off)] = readl(s->cluster + T6020_CLUSTER_E);
	if (t6020.max) {
		for (i = 0; i < ARRAY_SIZE(t6021_south_off); i++)
			t6020.dry_south[i] =
				readl(t6020_ps_reg(T6020_PS_SOUTH, t6021_south_off[i]));
		for (i = 0; i < ARRAY_SIZE(t6021_ioa); i++)
			t6020.dry_bridge[i] =
				readl(t6020_ps_reg(T6020_PS_SOUTH, t6021_ioa[i].bridge));
	}
	t6020.dry_cpm[0] = readl(s->pwrgate + T6020_PWRGATE_CPM0);
	t6020.dry_cpm[1] = readl(s->pwrgate + T6020_PWRGATE_CPM1);
	t6020.dry_cpm[2] = readl(s->pwrgate + T6020_PWRGATE_CPM2);
	t6020.dry_word[0] = readl(s->commit);
	t6020.dry_word[1] = readl(t6020_ps_reg(T6020_PS_EAST, T6020_PSE_SEP));
	t6020.dry_word[2] = readl(t6020_ps_reg(T6020_PS, T6020_PS_PMP));
	t6020.dry_word[3] = readl(t6020_ps_reg(T6020_PS_EAST, T6020_PSE_APCIE_GP_SYS));
	t6020.dry_word[4] = readl(t6020_ps_reg(T6020_PS_GFX, T6020_PSG_AFR));
	t6020.dry_word[5] = readl(t6020.aon_cfg);
	t6020.dry_word[6] = readl(t6020.pll);
	t6020.dry_word[7] = readl(t6020.clk_mux + t6020_clk_park[0]);
	t6020.dry_halt = 0;
	for (i = 0; i < ARRAY_SIZE(t6020_asc_halt); i++) {
		v = readl(t6020_ps_reg(t6020_asc_halt[i].bank, t6020_asc_halt[i].ps));
		if (FIELD_GET(PS_ACTUAL, v) == FIELD_MAX(PS_ACTUAL))
			t6020.dry_halt |= BIT(i);
	}
	t6020.dry_held_on = 0;
	for (i = 0; i < ARRAY_SIZE(t6020_held_off); i++)
		if (readl(t6020_ps_reg(t6020_held_off[i].bank, t6020_held_off[i].offset)) &
		    (PS_ACTUAL | PS_TARGET))
			t6020.dry_held_on++;
	t6020.dry_off_on = 0;
	for (i = 0; i < ARRAY_SIZE(t6020_ps_words); i++)
		if (t6020_ps_words[i].macos_off &&
		    (readl(t6020_ps_reg(t6020_ps_words[i].bank, t6020_ps_words[i].offset)) &
		     (PS_ACTUAL | PS_TARGET)))
			t6020.dry_off_on++;
	t6020.dry = true;
}

static int t6020_sleep_final_check(struct apple_sleep *s)
{
	if (apple_sleep_dry(s))
		t6020_dry_read(s);
	return 0;
}

static int t6020_sleep_display_off(struct apple_sleep *s)
{
	/* The commit halts the display's CPU and lowers its domains with the others. */
	return 0;
}

static void t6020_sleep_prepare_regs(struct apple_sleep *s)
{
}

static void t6020_sleep_undo_regs(struct apple_sleep *s)
{
}

static int t6020_sleep_cpu_prepare(u64 mpidr)
{
	return 0;
}

/* A core back from its deep WFI arming (a refused sleep, or the boot core's wake) */
static void t6020_sleep_cpu_restore(u64 mpidr)
{
	if (!this_cpu_read(t6020_ovrd_saved))
		return;
	write_sysreg_s(this_cpu_read(t6020_acc_saved), T8103_ACC_OVRD);
	write_sysreg_s(this_cpu_read(t6020_cyc_saved), T8103_CYC_OVRD);
	isb();
	this_cpu_write(t6020_ovrd_saved, false);
}

/* Saved, then cleared to target 0, then polled off; returns whether it stayed on. */
static bool t6020_ps_down(void __iomem *reg, u32 *saved, unsigned int us)
{
	u32 val = readl(reg);

	if (saved)
		*saved = val;
	writel(val & ~T6020_PS_DOWN_CLEAR, reg);
	return readl_poll_timeout_atomic(reg, val, !FIELD_GET(PS_ACTUAL, val), 1, us);
}

static bool t6020_ps_on(void __iomem *reg)
{
	return FIELD_GET(PS_ACTUAL, readl(reg)) == FIELD_MAX(PS_ACTUAL);
}

/* Fully on without AUTO_ENABLE, if its target is on; bounded, a parent may be off. */
static void t6020_ps_up(void __iomem *reg, unsigned int us)
{
	u32 val = readl(reg);

	if (FIELD_GET(PS_TARGET, val) != FIELD_MAX(PS_TARGET))
		return;
	writel(val & ~(PS_AUTO_ENABLE | T6020_PS_BACK_CLEAR), reg);
	readl_poll_timeout_atomic(reg, val, FIELD_GET(PS_ACTUAL, val) == FIELD_MAX(PS_ACTUAL),
				  1, us);
}

/* Which cores take their deep WFI after the commit, and the last of each P cluster */
static void t6020_wfi_plan(void)
{
	u32 expected = 0, last = BIT(0);
	unsigned int cpu, cl, i;

	for (i = 0; i < ARRAY_SIZE(t6020_wfi_ready); i++)
		atomic_set(&t6020_wfi_ready[i].ready, 0);
	for_each_present_cpu(cpu) {
		u64 mpidr = cpu_logical_map(cpu) & MPIDR_HWID_BITMASK;
		unsigned int c = MPIDR_AFFINITY_LEVEL(mpidr, 1);
		unsigned int core = MPIDR_AFFINITY_LEVEL(mpidr, 0);

		if (!mpidr || c >= T6020_CLUSTERS || core >= T6020_CORES)
			continue;
		expected |= BIT(c * T6020_CORES + core);
	}
	for (cl = 1; cl < T6020_CLUSTERS; cl++) {
		u32 in = expected & GENMASK(cl * T6020_CORES + T6020_CORES - 1, cl * T6020_CORES);

		if (in)
			last |= BIT(__fls(in));
	}
	WRITE_ONCE(t6020_wfi_expected, expected);
	WRITE_ONCE(t6020_wfi_last, last);
}

/* T6021: a write to the fourth memory controller again on 4 to 7; the IOA clear on IOAs 4, 5 */
static void t6021_mem_write_extra(const struct t6020_mem_write *w)
{
	unsigned int k;

	if (t6020.mem_extra[w->page][0]) {
		for (k = 0; k < T6021_MCC_EXTRA; k++) {
			void __iomem *reg = t6020.mem_extra[w->page][k] + w->offset;

			if (w->size == 8)
				writeq(w->val, reg);
			else
				writel(w->val, reg);
		}
	} else if (t6020_mem_pages[w->page] == T6020_IOA3 && w->offset == T6020_IOA_ERR_EN) {
		for (k = 0; k < ARRAY_SIZE(t6021_ioa); k++) {
			u32 v = readl(t6020_ps_reg(T6020_PS_SOUTH, t6021_ioa[k].bridge));

			if (FIELD_GET(PS_ACTUAL, v) == FIELD_MAX(PS_ACTUAL))
				writel(0, t6020.ioa_extra[k]);
		}
	}
}

/*
 * The irreversible steps, from the stopped cores to the commit word, in macOS's order on
 * J414s. Everything the wake reads is saved before the RAM is cleaned past the caches, and
 * no SPMI traffic follows the memory side's quiesce but the PMU vector's acknowledgment.
 */
static void t6020_sleep_commit_regs(struct apple_sleep *s)
{
	static const u16 ext_ps[] = { T6020_PS_DISPEXT0_CPU0, T6020_PS_DISPEXT1_CPU0 };
	bool pcore = t8112_is_pcore();
	u64 hid4 = t8112_read_hid4(pcore);
	unsigned int i, n;
	u32 phy_sw;
	int pass;
	u32 v;

	t6020.committed = true;
	t6020.asc_halted = 0;
	t6020.held_stuck = 0;
	t6020.off_stuck = 0;
	t6020.cluster_stuck = 0;
	t6020_wfi_plan();

	/* Every power word as the commit finds it, for the wake */
	for (i = 0; i < ARRAY_SIZE(t6020_ps_words); i++)
		t6020.ps[i] = readl(t6020_ps_reg(t6020_ps_words[i].bank, t6020_ps_words[i].offset));
	t6020.sep = readl(t6020_ps_reg(T6020_PS_EAST, T6020_PSE_SEP));

	/* The CPUs no driver stopped: halted cold while their domain still answers */
	for (i = 0; i < ARRAY_SIZE(t6020_asc_halt); i++) {
		void __iomem *asc = t6020.asc[i];

		v = readl(t6020_ps_reg(t6020_asc_halt[i].bank, t6020_asc_halt[i].ps));
		if (FIELD_GET(PS_ACTUAL, v) != FIELD_MAX(PS_ACTUAL))
			continue;
		if (t6020_asc_halt[i].i2a)
			writel(t6020_asc_halt[i].i2a, asc + T6020_ASC_I2A_CONTROL);
		else
			writel(readl(asc + T6020_ASC_I2A_CONTROL) & ~T6020_ASC_I2A_RECV_EN,
			       asc + T6020_ASC_I2A_CONTROL);
		writel(0, asc + T6020_ASC_CPU_CONTROL);
		dsb(sy);
		t6020.asc_halted |= BIT(i);
	}

	/* The external displays' coprocessors, if their driver left one running */
	for (i = 0; i < ARRAY_SIZE(ext_ps); i++) {
		void __iomem *asc = t6020_dcpext_asc[i];

		v = readl(t6020_ps_reg(T6020_PS, ext_ps[i]));
		if (!asc || FIELD_GET(PS_ACTUAL, v) != FIELD_MAX(PS_ACTUAL))
			continue;
		if (!(readl(asc + T6020_ASC_CPU_CONTROL) & T6020_ASC_CPU_RUN))
			continue;
		writel(readl(asc + T6020_ASC_I2A_CONTROL) & ~T6020_ASC_I2A_RECV_EN,
		       asc + T6020_ASC_I2A_CONTROL);
		writel(0, asc + T6020_ASC_CPU_CONTROL);
		dsb(sy);
	}

	/* The display complexes and the USB hosts left on, children first */
	for (i = 0; i < ARRAY_SIZE(t6020_held_off); i++) {
		void __iomem *reg = t6020_ps_reg(t6020_held_off[i].bank, t6020_held_off[i].offset);

		if (!(readl(reg) & (PS_ACTUAL | PS_TARGET)))
			continue;
		if (t6020_ps_down(reg, NULL, T6020_PS_POLL_US) && t6020.held_stuck < U8_MAX)
			t6020.held_stuck++;
	}

	/* AFR unless the always-on side keeps it, then SIO and its CPU without AUTO_ENABLE */
	t6020.afr = readl(t6020_ps_reg(T6020_PS_GFX, T6020_PSG_AFR));
	t6020.sio = readl(t6020_ps_reg(T6020_PS_EAST, T6020_PSE_SIO));
	t6020.sio_cpu = readl(t6020_ps_reg(T6020_PS_EAST, T6020_PSE_SIO_CPU));
	if ((readl(t6020.aon_cfg) & T6020_AON_AFR_KEEP) != T6020_AON_AFR_KEEP) {
		writel(0, t6020_ps_reg(T6020_PS_GFX, T6020_PSG_AFR));
		/* Nothing reads or writes this block after it, as on macOS on T6030 */
		dsb(sy);
		udelay(T6020_AFR_SETTLE_US);
	}
	writel(t6020.sio & ~PS_AUTO_ENABLE, t6020_ps_reg(T6020_PS_EAST, T6020_PSE_SIO));
	readl_poll_timeout_atomic(t6020_ps_reg(T6020_PS_EAST, T6020_PSE_SIO), v,
				  FIELD_GET(PS_ACTUAL, v) == FIELD_GET(PS_TARGET, t6020.sio),
				  1, T6020_PS_POLL_US);
	writel(t6020.sio_cpu & ~PS_AUTO_ENABLE, t6020_ps_reg(T6020_PS_EAST, T6020_PSE_SIO_CPU));
	readl_poll_timeout_atomic(t6020_ps_reg(T6020_PS_EAST, T6020_PSE_SIO_CPU), v,
				  FIELD_GET(PS_ACTUAL, v) == FIELD_GET(PS_TARGET, t6020.sio_cpu),
				  1, T6020_PS_POLL_US);

	/* The ATC complexes, the PCIe root complex, the always-on USB words and the PMP */
	for (i = 0; i < ARRAY_SIZE(t6020_atc_off); i++)
		t6020_ps_down(t6020_ps_reg(T6020_PS, t6020_atc_off[i]), &t6020.atc[i],
			      T6020_PS_POLL_US);
	/* The link's idle state may have gated its words: up for the teardown, as macOS has them */
	phy_sw = readl(t6020_ps_reg(T6020_PS_EAST, T6020_PSE_APCIE_PHY_SW));
	for (i = 0; i < ARRAY_SIZE(t6020_apcie_up); i++)
		t6020_ps_up(t6020_ps_reg(T6020_PS_EAST, t6020_apcie_up[i]), T6020_PS_POLL_US);
	udelay(T6020_APCIE_SETTLE_US);
	if (t6020_ps_on(t6020_ps_reg(T6020_PS_EAST, T6020_PSE_APCIE_GP_SYS)) &&
	    t6020_ps_on(t6020_ps_reg(T6020_PS_EAST, T6020_PSE_APCIE_PHY_SW))) {
		for (i = 0; i < ARRAY_SIZE(t6020_apcie_rc_down); i++)
			writel(t6020_apcie_rc_down[i], t6020.apcie_rc);
		writel(1, t6020.apcie_rc + 4);
		writel(0, t6020.apcie_rc + 4);
		writel(T6020_APCIE_PORT_DOWN, t6020.apcie_port);
		dsb(sy);
	}
	if (phy_sw & PS_AUTO_ENABLE)
		writel(phy_sw & ~T6020_PS_BACK_CLEAR,
		       t6020_ps_reg(T6020_PS_EAST, T6020_PSE_APCIE_PHY_SW));
	for (i = 0; i < ARRAY_SIZE(t6020_aon_off); i++)
		t6020_ps_down(t6020_ps_reg(T6020_PS_AON, t6020_aon_off[i]), &t6020.aon[i],
			      T6020_PS_POLL_US);
	for (i = 0; i < ARRAY_SIZE(t6020_pmp_off); i++)
		t6020_ps_down(t6020_ps_reg(T6020_PS, t6020_pmp_off[i]), &t6020.pmp[i],
			      T6020_PS_POLL_US);

	/* Their children first, while a parent is still on */
	for (i = 0; i < ARRAY_SIZE(t6020_sub_off); i++) {
		bool up = FIELD_GET(PS_ACTUAL, readl(t6020_ps_reg(t6020_sub_off[i].bank,
								  t6020_sub_off[i].parent)));

		for (n = t6020_sub_off[i].n; up && n-- > 0;) {
			void __iomem *reg = t6020_ps_reg(t6020_sub_off[i].bank,
							 t6020_sub_off[i].offset + 8 * n);

			if (readl(reg) & (PS_ACTUAL | PS_TARGET))
				t6020_ps_down(reg, NULL, T6020_PS_OFF_US);
		}
	}

	/* Every word macOS has off at its commit, last first, twice: children before parents */
	for (pass = 0; pass < 2; pass++) {
		u8 stuck = 0;

		for (i = ARRAY_SIZE(t6020_ps_words); i-- > 0;) {
			void __iomem *reg;

			if (!t6020_ps_words[i].macos_off ||
			    t6020_ps_words[i].bank == T6020_PS_GFX)
				continue;
			reg = t6020_ps_reg(t6020_ps_words[i].bank, t6020_ps_words[i].offset);
			if (!(readl(reg) & (PS_ACTUAL | PS_TARGET)))
				continue;
			if (t6020_ps_down(reg, NULL, T6020_PS_OFF_US) && stuck < U8_MAX)
				stuck++;
		}
		t6020.off_stuck = stuck;
	}

	/* T6021: its other external displays down, then the words macOS zeroes there */
	t6020.south_stuck = 0;
	if (t6020.max) {
		for (i = 0; i < ARRAY_SIZE(t6021_zero); i++)
			t6020.zero_saved[i] = readl(t6020.zero[i]);
		for (i = 0; i < ARRAY_SIZE(t6021_south_off); i++) {
			void __iomem *reg = t6020_ps_reg(T6020_PS_SOUTH, t6021_south_off[i]);

			t6020.south[i] = readl(reg);
			if (!(t6020.south[i] & (PS_ACTUAL | PS_TARGET)))
				continue;
			if (t6020_ps_down(reg, NULL, T6020_PS_OFF_US))
				t6020.south_stuck |= BIT(i);
		}
		for (i = 0; i < ARRAY_SIZE(t6021_zero); i++)
			writel(0, t6020.zero[i]);
		dsb(sy);
	}

	/* The SoC's fabric under AUTO_ENABLE; SEP too, once its sleep has dropped its floor */
	t6020.fabric[0] = readl(t6020_ps_reg(T6020_PS, T6020_PS_AFNC1_LW2));
	t6020.fabric[1] = readl(t6020_ps_reg(T6020_PS_EAST, T6020_PSE_AFNC2_LW1));
	t6020.fabric[2] = readl(t6020_ps_reg(T6020_PS_EAST, T6020_PSE_APCIE_GP_SYS));
	writel(T6020_PS_AUTO_ON, t6020_ps_reg(T6020_PS, T6020_PS_AFNC1_LW2));
	writel(T6020_PS_AUTO_ON, t6020_ps_reg(T6020_PS_EAST, T6020_PSE_AFNC2_LW1));
	writel(T6020_PS_AUTO_ON, t6020_ps_reg(T6020_PS_EAST, T6020_PSE_APCIE_GP_SYS));
	if (!readl_poll_timeout_atomic(t6020_ps_reg(T6020_PS_EAST, T6020_PSE_SEP), v,
				       (v & GENMASK(31, 24)) == PS_AUTO_ENABLE, 100,
				       T6020_SEP_GATE_US)) {
		writel(T6020_PS_AUTO_ON, t6020_ps_reg(T6020_PS_EAST, T6020_PSE_SEP));
		dsb(sy);
		udelay(1000);
		v = readl(t6020_ps_reg(T6020_PS_EAST, T6020_PSE_SEP));
	}
	t6020.sep_commit = v;

	/* The complexes down, E last; the displays' and AVE's settle first */
	for (i = 0; i < t6020.nclusters; i++) {
		void __iomem *reg = s->cluster + t6020_cluster_off[i];

		t6020.cluster[i] = readl(reg);
		writel(t6020.cluster[i] & ~T6020_CLUSTER_TARGET, reg);
		if (i >= T6020_CLUSTER_FIRST_POLL &&
		    readl_poll_timeout_atomic(reg, v, !(v & CLUSTER_PENDING), 1, T6020_PS_POLL_US))
			t6020.cluster_stuck |= BIT(i);
	}
	t6020.cluster_e = readl(s->cluster + T6020_CLUSTER_E);
	writel(t6020.cluster_e & ~T6020_CLUSTER_TARGET, s->cluster + T6020_CLUSTER_E);

	/* The audio clocks, for the wake */
	for (i = 0; t6020.nco && i < t6020.nco_chans; i++) {
		void __iomem *ch = t6020.nco + i * T6020_NCO_STRIDE;

		t6020.nco_saved[i][0] = readl(ch + T6020_NCO_CTRL);
		t6020.nco_saved[i][1] = readl(ch + T6020_NCO_DIV);
		t6020.nco_saved[i][2] = readl(ch + T6020_NCO_INC1);
		t6020.nco_saved[i][3] = readl(ch + T6020_NCO_INC2);
		t6020.nco_saved[i][4] = readl(ch + T6020_NCO_ACCINIT);
	}
	for (i = 0; i < ARRAY_SIZE(t6020_clk_mca); i++)
		t6020.clk_mca[i] = readl(t6020.clk_mux + t6020_clk_mca[i]);

	/* The SoC clocks parked, then the PLL to its off mode */
	for (i = 0; i < ARRAY_SIZE(t6020_clk_park); i++) {
		void __iomem *reg = t6020.clk_mux + t6020_clk_park[i];

		t6020.clk[i] = readl(reg);
		writel((t6020.clk[i] & T6020_CLK_KEEP) | T6020_CLK_PARK, reg);
		readl_poll_timeout_atomic(reg, v, !(v & T6020_CLK_BUSY), 1, T6020_PS_POLL_US);
	}
	t6020.pll_saved = readl(t6020.pll);
	writel((t6020.pll_saved & ~T6020_PLL_MODE) |
	       FIELD_PREP(T6020_PLL_MODE, T6020_PLL_MODE_OFF), t6020.pll);
	writel(readl(t6020.pll) | T6020_PLL_OFF_REQ, t6020.pll);
	writel(readl(t6020.pll) & ~T6020_PLL_ON, t6020.pll);
	readl_poll_timeout_atomic(t6020.pll, v, !(v & T6020_PLL_BUSY), 1, T6020_PS_POLL_US);

	/* Errors the sleep's own traffic raises, with no handler to take them */
	for (i = 0; i < t6020.amcc_planes; i++) {
		t6020.amcc_saved[i][0] = readl(t6020.amcc[i]);
		t6020.amcc_saved[i][1] = readl(t6020.amcc[i] + 8);
		writel(t6020.amcc_saved[i][0] & ~T6020_AMCC_DSID_AGE_OUT, t6020.amcc[i]);
		writel(t6020.amcc_saved[i][1] & ~T6020_AMCC_UNEXP_RT_HIT, t6020.amcc[i] + 8);
	}

	/* The SLC planes the memory side turns off, for the wake */
	t6020.slc_on = 0;
	for (i = 0; i < t6020.amcc_planes * T6020_SLC_PLANES; i++)
		if (readl(t6020.slc[i] + T6020_SLC_ENABLE))
			t6020.slc_on |= BIT(i);

	/* What the wake reads, then every interrupt line masked, all before the RAM is cleaned */
	for (i = 0; i < T6020_SPMI_VEC_WORDS; i++)
		t6020.spmi_vec[i] = readl(s->spmi + T8103_SPMI_VEC_ENABLE + 4 * i);
	for (i = 0; i < s->soc->wake_words; i++)
		t6020.wake_entry[i] = readl(s->wake + s->soc->wake_status + 4 * i);
	t6020.saved = true;

	t8103_pac_saved[0] = read_sysreg_s(sys_reg(3, 4, 15, 0, 4));
	t8103_pac_saved[1] = read_sysreg_s(sys_reg(3, 6, 15, 12, 2));
	t8103_pac_saved[2] = 1;

	/*
	 * With M2's set/way and by-VA maintenance enabled for the clean: the kernel's image,
	 * the boot cluster's caches whole (the AIC's saved masks are on the heap), then what the
	 * wake reads first past the SLC, whose ways the memory side's quiesce writes back.
	 */
	t8112_write_hid4(pcore, hid4 & ~T8112_HID4_DC_MASK);
	t8132_clean_ram();
	dcache_clean_poc((unsigned long)t8103_pac_saved,
			 (unsigned long)(t8103_pac_saved + ARRAY_SIZE(t8103_pac_saved)));
	dcache_clean_poc((unsigned long)current, (unsigned long)current + sizeof(*current));
	dcache_clean_poc((unsigned long)task_stack_page(current),
			 (unsigned long)task_stack_page(current) + THREAD_SIZE);
	dcache_clean_poc((unsigned long)s, (unsigned long)(s + 1));
	dcache_clean_poc((unsigned long)&t6020, (unsigned long)(&t6020 + 1));
	dsb(sy);
	t8112_write_hid4(pcore, hid4);

	/* macOS's memory side: the SLC's ways, the channels, the fabric's errors, the clocks */
	for (i = 0; i < ARRAY_SIZE(t6020_mem_writes); i++) {
		const struct t6020_mem_write *w = &t6020_mem_writes[i];
		void __iomem *reg = t6020.mem[w->page] + w->offset;

		if (w->size == 8)
			writeq(w->val, reg);
		else
			writel(w->val, reg);
		if (t6020.max)
			t6021_mem_write_extra(w);
	}
	dsb(sy);

	/* The held cores stopped only now, as macOS does after its memory side */
	s->cpus_stop_ret = spin_table_stop_parked();
	udelay(2000);

	/* The PMU's RTC alarm on its vector, every SPMI notification acknowledged */
	writel(T8103_SPMI_VEC_RTC, s->spmi + T8103_SPMI_VEC_ACK);
	writel(t6020.spmi_vec[0] | T8103_SPMI_VEC_RTC, s->spmi + T8103_SPMI_VEC_ENABLE);
	writel(U32_MAX, s->spmi + SPMI_NOTIFY_ACK);
	readl(s->spmi + SPMI_NOTIFY_ACK);
	if (t6020.spmi1) {
		writel(U32_MAX, t6020.spmi1 + SPMI_NOTIFY_ACK);
		readl(t6020.spmi1 + SPMI_NOTIFY_ACK);
	}
	dsb(sy);

	/* WD0 and WD1 off: the commit word arms WD2, the sleep's safety net. */
	writel(0, s->wdt + WDT_WD0_CTL);
	writel(0, s->wdt + WDT_WD0_COUNT);
	writel(0, s->wdt + WDT_WD1_CTL);
	writel(0, s->wdt + WDT_WD1_COUNT);
}

/* After the commit word, which has to be out before the lines go quiet */
static void t6020_aic_mask_all(void)
{
	dsb(sy);
	aic_sleep_mask_all();
}

/* The mailbox's resume address, just written, to DRAM past the caches */
static void t6020_sleep_pre_commit(struct apple_sleep *s)
{
	bool pcore = t8112_is_pcore();
	u64 hid4 = t8112_read_hid4(pcore);

	if (!s->mbox)
		return;
	t8112_write_hid4(pcore, hid4 & ~T8112_HID4_DC_MASK);
	dcache_clean_poc((unsigned long)s->mbox, (unsigned long)(s->mbox + 1));
	dsb(sy);
	t8112_write_hid4(pcore, hid4);
}

/* The commit word again, 520 us after the first with every line masked, as macOS writes it */
static void t6020_sleep_post_timer(struct apple_sleep *s)
{
	udelay(520);
	writel(1, s->commit);
	dsb(sy);
}

/*
 * void t6020_cpu_off(u64 cyc_ovrd, u64 acc_ovrd, u64 cluster_last): a core's last
 * instructions. Its L1 cleaned and invalidated by set/way (the cluster's L2 the hardware
 * flushes as ACC_OVRD asks), its timers off, ACC_OVRD written by the cluster's last core
 * only, then CYC_OVRD and WFI with any fast IPI cleared. No stack access; never returns.
 */
asm(
"	.pushsection .text, \"ax\"\n"
"	.type	t6020_cpu_off, %function\n"
"t6020_cpu_off:\n"
"	msr	daifset, #0xf\n"
"	dsb	sy\n"
"	mrs	x12, id_aa64mmfr2_el1\n"
"	ubfx	x12, x12, #20, #4\n"
"	msr	csselr_el1, xzr\n"
"	isb\n"
"	mrs	x3, ccsidr_el1\n"
"	and	x4, x3, #7\n"
"	add	x4, x4, #4\n"
"	cbnz	x12, 12f\n"
"	ubfx	x5, x3, #3, #10\n"
"	ubfx	x6, x3, #13, #15\n"
"	b	13f\n"
"12:	ubfx	x5, x3, #3, #21\n"
"	ubfx	x6, x3, #32, #24\n"
"13:	clz	w7, w5\n"
"1:	mov	x8, x6\n"
"2:	lsl	x9, x5, x7\n"
"	lsl	x10, x8, x4\n"
"	orr	x9, x9, x10\n"
"	dc	cisw, x9\n"
"	subs	x8, x8, #1\n"
"	b.ge	2b\n"
"	subs	x5, x5, #1\n"
"	b.ge	1b\n"
"	dsb	sy\n"
"	isb\n"
"	msr	cntp_ctl_el0, xzr\n"
"	msr	cntv_ctl_el0, xzr\n"
"	mrs	x3, CurrentEL\n"
"	cmp	x3, #(2 << 2)\n"
"	b.ne	3f\n"
"	msr	s3_5_c14_c2_1, xzr\n"
"	msr	s3_5_c14_c3_1, xzr\n"
"	msr	s3_4_c14_c2_1, xzr\n"
"	msr	s3_4_c14_c3_1, xzr\n"
"3:	cbz	x2, 4f\n"
"	msr	s3_5_c15_c6_0, x1\n"
"4:	msr	s3_5_c15_c5_0, x0\n"
"	isb\n"
"	mov	x9, #1\n"
"5:	msr	s3_5_c15_c1_1, x9\n"
"	dsb	sy\n"
"	isb\n"
"	wfi\n"
"	b	5b\n"
"	.size	t6020_cpu_off, . - t6020_cpu_off\n"
"	.popsection\n"
);
void t6020_cpu_off(u64 cyc_ovrd, u64 acc_ovrd, u64 cluster_last);

/* Until every core in @mask is at its edge, or @ms passes */
static void t6020_wfi_wait(u32 mask, unsigned int ms)
{
	u64 start = read_sysreg(cntpct_el0);
	u64 limit = (u64)ms * (arch_timer_get_cntfrq() / 1000);
	unsigned int i;

	while (read_sysreg(cntpct_el0) - start < limit) {
		for (i = 0; i < ARRAY_SIZE(t6020_wfi_ready); i++)
			if ((mask & BIT(i)) && !atomic_read_acquire(&t6020_wfi_ready[i].ready))
				break;
		if (i == ARRAY_SIZE(t6020_wfi_ready))
			return;
		cpu_relax();
	}
}

static void t6020_wfi_signal(unsigned int slot)
{
	atomic_set_release(&t6020_wfi_ready[slot].ready, 1);
	dsb(sy);
	sev();
}

/*
 * Every core before its last WFI: power down without retention, woken by a reset. The boot
 * core takes its WFI with CYC_OVRD's IRQ and FIQ modes 0, the others with 2, as macOS's.
 */
static void t6020_deep_wfi_arm(void)
{
	u64 mpidr = read_cpuid_mpidr() & MPIDR_HWID_BITMASK;
	unsigned int cluster = MPIDR_AFFINITY_LEVEL(mpidr, 1);
	unsigned int core = MPIDR_AFFINITY_LEVEL(mpidr, 0);
	unsigned int slot = cluster * T6020_CORES + core;
	bool boot = !mpidr, last;
	u64 acc = read_sysreg_s(T8103_ACC_OVRD), cyc = read_sysreg_s(T8103_CYC_OVRD);

	if (cluster >= T6020_CLUSTERS || core >= T6020_CORES)
		slot = 0;
	last = READ_ONCE(t6020_wfi_last) & BIT(slot);
	this_cpu_write(t6020_acc_saved, acc);
	this_cpu_write(t6020_cyc_saved, cyc);
	this_cpu_write(t6020_ovrd_saved, true);

	write_sysreg_s(0, T8103_PMCR0);
	acc &= ~(T8103_ACC_PWR_DN_SRM | T8103_ACC_DIS_L2_FLUSH | T8103_ACC_TRAIN_DOWN_LINK |
		 T8103_ACC_POWER_DOWN_CPM);
	acc |= FIELD_PREP(T8103_ACC_PWR_DN_SRM, 3) | FIELD_PREP(T8103_ACC_DIS_L2_FLUSH, 2) |
	       FIELD_PREP(T8103_ACC_TRAIN_DOWN_LINK, 3) | FIELD_PREP(T8103_ACC_POWER_DOWN_CPM, 3) |
	       T8103_ACC_DISABLE_PIO_ON_WFI | T8103_ACC_DEEP_SLEEP;
	cyc &= ~(T8103_CYC_WFI_MODE | T8103_CYC_IRQ_MODE | T8103_CYC_FIQ_MODE);
	cyc |= FIELD_PREP(T8103_CYC_WFI_MODE, 3) | T8103_CYC_DISABLE_WFI_RET;
	if (!boot)
		cyc |= FIELD_PREP(T8103_CYC_IRQ_MODE, 2) | FIELD_PREP(T8103_CYC_FIQ_MODE, 2);

	if (boot) {
		t6020_wfi_wait(READ_ONCE(t6020_wfi_expected), T6020_WFI_ALL_MS);
		udelay(T6020_WFI_SETTLE_US);
	} else if (last) {
		u32 siblings = READ_ONCE(t6020_wfi_expected) &
			       GENMASK(cluster * T6020_CORES + T6020_CORES - 1,
				       cluster * T6020_CORES) & ~BIT(slot);

		if (siblings)
			t6020_wfi_wait(siblings, T6020_WFI_SIBLINGS_MS);
		udelay(T6020_WFI_SETTLE_US);
		t6020_wfi_signal(slot);
	} else {
		t6020_wfi_signal(slot);
	}

	t6020_cpu_off(cyc, acc, last);
	unreachable();
}

/*
 * Back on the boot core, interrupts still off: its core controls, WD1 over the devices'
 * resume, the PMU's vectors, then the PLL, clocks, complexes, gates, AMCC and SLC as they were,
 * every power word that was fully on (parents first, a few passes), the fabric, AFR and SIO
 * words, SEP, and last the AP pins, whose domains are back.
 */
static void t6020_sleep_wake(struct apple_sleep *s)
{
	unsigned int i, pass;
	u32 v;

	t6020_sleep_cpu_restore(0);
	t6020.wd2[0] = readl(s->wdt + WDT_WD2_CTL);
	t6020.wd2[1] = readl(s->wdt + WDT_WD2_COUNT);
	t6020.wd2[2] = readl(s->wdt + T6020_WDT_WD2_BITE);
	apple_sleep_set_wd2(s, WDT_SUSPEND_SECS);

	if (!t6020.saved)
		goto pins;
	t6020.saved = false;

	for (i = 0; i < T6020_SPMI_VEC_WORDS; i++)
		writel(t6020.spmi_vec[i], s->spmi + T8103_SPMI_VEC_ENABLE + 4 * i);

	writel(t6020.pll_saved, t6020.pll);
	for (i = ARRAY_SIZE(t6020_clk_park); i-- > 0;)
		writel(t6020.clk[i], t6020.clk_mux + t6020_clk_park[i]);

	writel((t6020.cluster_e & ~T6020_CLUSTER_TARGET) | CLUSTER_ON,
	       s->cluster + T6020_CLUSTER_E);
	for (i = 0; i < t6020.nclusters; i++)
		writel(t6020.cluster[i], s->cluster + t6020_cluster_off[i]);
	dsb(sy);
	t6020.cluster_woke[0] = readl(s->cluster + T6020_CLUSTER_E);
	t6020.cluster_woke[1] = readl(s->cluster + T6020_CLUSTER_P0);
	t6020.cluster_woke[2] = readl(s->cluster + T6020_CLUSTER_P1);

	writel(PWRGATE_ON, s->pwrgate + T6020_PWRGATE_CPM0);
	writel(PWRGATE_ON, s->pwrgate + T6020_PWRGATE_CPM1);
	writel(PWRGATE_ON, s->pwrgate + T6020_PWRGATE_CPM2);
	dsb(sy);
	for (i = 0; i < t6020.amcc_planes; i++) {
		writel(t6020.amcc_saved[i][0], t6020.amcc[i]);
		writel(t6020.amcc_saved[i][1], t6020.amcc[i] + 8);
	}
	t6020.slc_back = 0;
	for (i = 0; i < t6020.amcc_planes * T6020_SLC_PLANES; i++) {
		if (!(t6020.slc_on & BIT(i)))
			continue;
		writel(T6020_SLC_ON, t6020.slc[i] + T6020_SLC_ENABLE);
		if (!readl_poll_timeout_atomic(t6020.slc[i] + T6020_SLC_STATUS, v,
					       (v & T6020_SLC_WAYS) == T6020_SLC_WAYS_ON,
					       1, T6020_SLC_ON_US))
			t6020.slc_back |= BIT(i);
	}

	t6020.ps_restored = 0;
	t6020.ps_left = 0;
	for (pass = 0; pass < T6020_PS_WAKE_PASSES; pass++) {
		unsigned int progressed = 0;

		t6020.ps_left = 0;
		for (i = 0; i < ARRAY_SIZE(t6020_ps_words); i++) {
			u32 was = t6020.ps[i], now;
			void __iomem *reg;

			if (FIELD_GET(PS_TARGET, was) != FIELD_MAX(PS_TARGET) ||
			    FIELD_GET(PS_ACTUAL, was) != FIELD_MAX(PS_ACTUAL))
				continue;
			reg = t6020_ps_reg(t6020_ps_words[i].bank, t6020_ps_words[i].offset);
			now = readl(reg);
			if (FIELD_GET(PS_ACTUAL, now) == FIELD_MAX(PS_ACTUAL))
				continue;
			if (FIELD_GET(PS_TARGET, now) != FIELD_MAX(PS_TARGET)) {
				writel((now & ~PS_TARGET) | PS_TARGET, reg);
				progressed++;
				if (!pass)
					t6020.ps_restored++;
			}
			if (readl_poll_timeout_atomic(reg, v, FIELD_GET(PS_ACTUAL, v) ==
						      FIELD_MAX(PS_ACTUAL), 5, T6020_PS_WAKE_US))
				t6020.ps_left++;
			else
				progressed++;
		}
		if (!t6020.ps_left || !progressed)
			break;
	}

	/* T6021: the zeroed words as they were, then its external displays, parents first */
	if (t6020.max) {
		for (i = ARRAY_SIZE(t6021_zero); i-- > 0;)
			writel(t6020.zero_saved[i], t6020.zero[i]);
		for (i = ARRAY_SIZE(t6021_south_off); i-- > 0;)
			writel(t6020.south[i] & ~T6020_PS_BACK_CLEAR,
			       t6020_ps_reg(T6020_PS_SOUTH, t6021_south_off[i]));
	}

	writel(t6020.fabric[0] & ~PS_FLAGS, t6020_ps_reg(T6020_PS, T6020_PS_AFNC1_LW2));
	writel(t6020.fabric[1] & ~PS_FLAGS, t6020_ps_reg(T6020_PS_EAST, T6020_PSE_AFNC2_LW1));
	writel(t6020.fabric[2] & ~PS_FLAGS, t6020_ps_reg(T6020_PS_EAST, T6020_PSE_APCIE_GP_SYS));
	writel(t6020.afr & ~T6020_PS_BACK_CLEAR, t6020_ps_reg(T6020_PS_GFX, T6020_PSG_AFR));
	writel(t6020.sio & ~T6020_PS_BACK_CLEAR, t6020_ps_reg(T6020_PS_EAST, T6020_PSE_SIO));
	writel(t6020.sio_cpu & ~T6020_PS_BACK_CLEAR,
	       t6020_ps_reg(T6020_PS_EAST, T6020_PSE_SIO_CPU));

	/*
	 * Restore SEP without the device-disable a power cut leaves. When
	 * AUTO_ENABLE is set, hardware gates SEP while it idles so PS_ACTUAL
	 * stays 0 until SEP wakes; only poll PS_ACTUAL when AUTO_ENABLE is
	 * clear.
	 */
	v = readl(t6020_ps_reg(T6020_PS_EAST, T6020_PSE_SEP));
	v = ((t6020.sep ?: v) & ~(BIT(31) | PS_DEV_DISABLE | PS_TARGET)) | PS_TARGET;
	writel(v, t6020_ps_reg(T6020_PS_EAST, T6020_PSE_SEP));
	if (v & PS_AUTO_ENABLE) {
		t6020.sep_woke = readl(t6020_ps_reg(T6020_PS_EAST, T6020_PSE_SEP));
		t6020.sep_ret = 0;
	} else {
		t6020.sep_ret = readl_poll_timeout_atomic(t6020_ps_reg(T6020_PS_EAST,
								       T6020_PSE_SEP),
							  v,
							  FIELD_GET(PS_ACTUAL, v) ==
							  FIELD_MAX(PS_ACTUAL),
							  10, T6020_SEP_WAKE_US);
		t6020.sep_woke = v;
	}

	/* The audio clocks: the NCO channels first, running, for their muxes to switch to. */
	for (i = 0; t6020.nco && i < t6020.nco_chans; i++) {
		void __iomem *ch = t6020.nco + i * T6020_NCO_STRIDE;

		writel(t6020.nco_saved[i][0] & ~T6020_NCO_CTRL_EN, ch + T6020_NCO_CTRL);
		writel(t6020.nco_saved[i][1], ch + T6020_NCO_DIV);
		writel(t6020.nco_saved[i][2], ch + T6020_NCO_INC1);
		writel(t6020.nco_saved[i][3], ch + T6020_NCO_INC2);
		writel(t6020.nco_saved[i][4], ch + T6020_NCO_ACCINIT);
		writel(t6020.nco_saved[i][0] | T6020_NCO_CTRL_EN, ch + T6020_NCO_CTRL);
	}
	t6020.clk_mca_stuck = 0;
	for (i = 0; t6020.nco && i < ARRAY_SIZE(t6020_clk_mca); i++) {
		void __iomem *reg = t6020.clk_mux + t6020_clk_mca[i];

		if (!(t6020.clk_mca[i] & BIT(31)) ||
		    !((readl(reg) ^ t6020.clk_mca[i]) & T6020_CLK_SEL))
			continue;
		writel(t6020.clk_mca[i] & ~T6020_CLK_BUSY, reg);
		if (readl_poll_timeout_atomic(reg, v, !(v & T6020_CLK_BUSY), 1, T6020_PS_POLL_US))
			t6020.clk_mca_stuck++;
	}
	/* A channel that was stopped: stopped again */
	for (i = 0; t6020.nco && i < t6020.nco_chans; i++) {
		void __iomem *ch = t6020.nco + i * T6020_NCO_STRIDE;

		if (!(t6020.nco_saved[i][0] & T6020_NCO_CTRL_EN))
			writel(t6020.nco_saved[i][0], ch + T6020_NCO_CTRL);
	}

	t6020_ans_restore(t6020_ps_reg(T6020_PS_EAST, T6020_PSE_ANS2));

pins:
	s->pins_lost = s->pins_saved_valid;
	apple_sleep_restore_pins();
}

static void t6020_sleep_finish(struct apple_sleep *s)
{
	if (t6020.dry) {
		t6020.dry = false;
		dev_info(s->dev, "T6020 dry run: clusters P0 %#x P1 %#x ANE %#x AVE %#x DISP %#x E %#x, cpm %#x %#x %#x, commit %#x, sep %#x pmp %#x apcie_gp_sys %#x afr %#x aon_cfg %#x pll %#x clk %#x; would halt %#x, lower %u held and %u macOS-off words\n",
			 t6020.dry_cluster[0], t6020.dry_cluster[1], t6020.dry_cluster[2],
			 t6020.dry_cluster[3], t6020.dry_cluster[4],
			 t6020.dry_cluster[ARRAY_SIZE(t6020_cluster_off)],
			 t6020.dry_cpm[0], t6020.dry_cpm[1], t6020.dry_cpm[2], t6020.dry_word[0],
			 t6020.dry_word[1], t6020.dry_word[2], t6020.dry_word[3], t6020.dry_word[4],
			 t6020.dry_word[5], t6020.dry_word[6], t6020.dry_word[7], t6020.dry_halt,
			 t6020.dry_held_on, t6020.dry_off_on);
		if (t6020.max)
			dev_info(s->dev, "T6021 dry run: cluster DISP2 %#x, dispext3 cpu0 %#x fe %#x sys %#x, dispext2 cpu0 %#x fe %#x sys %#x, afnc4_ioa %#x afnc5_ioa %#x\n",
				 t6020.dry_cluster[T6020_NCLUSTER_OFF], t6020.dry_south[0],
				 t6020.dry_south[1], t6020.dry_south[2], t6020.dry_south[3],
				 t6020.dry_south[4], t6020.dry_south[5], t6020.dry_bridge[0],
				 t6020.dry_bridge[1]);
	}
	if (!t6020.committed)
		return;
	t6020.committed = false;
	if (t6020_ans.err)
		dev_warn(s->dev, "T6020: ANS's idle settings not put back, its domain stays on: %d\n",
			 t6020_ans.err);
	if (t6020.clk_mca_stuck)
		dev_warn(s->dev, "T6020: %u audio clock muxes did not switch back after the wake\n",
			 t6020.clk_mca_stuck);
	dev_info(s->dev, "T6020: wake status %08x %08x %08x %08x %08x %08x %08x %08x %08x (entry %08x %08x %08x %08x %08x %08x %08x %08x %08x)\n",
		 s->wake_status[0], s->wake_status[1], s->wake_status[2], s->wake_status[3],
		 s->wake_status[4], s->wake_status[5], s->wake_status[6], s->wake_status[7],
		 s->wake_status[8], t6020.wake_entry[0], t6020.wake_entry[1],
		 t6020.wake_entry[2], t6020.wake_entry[3], t6020.wake_entry[4],
		 t6020.wake_entry[5], t6020.wake_entry[6], t6020.wake_entry[7],
		 t6020.wake_entry[8]);
	dev_info(s->dev, "T6020: halted %#x, held stuck %u, macOS-off stuck %u, clusters stuck %#x, sep %#x at the commit; clusters E %#x P0 %#x P1 %#x, %u words back (%u left), sep %#x (%d), wd2 ctl %#x count %#x bite %#x\n",
		 t6020.asc_halted, t6020.held_stuck, t6020.off_stuck, t6020.cluster_stuck,
		 t6020.sep_commit, t6020.cluster_woke[0], t6020.cluster_woke[1],
		 t6020.cluster_woke[2], t6020.ps_restored, t6020.ps_left, t6020.sep_woke,
		 t6020.sep_ret, t6020.wd2[0], t6020.wd2[1], t6020.wd2[2]);
	if (t6020.max)
		dev_info(s->dev, "T6021: south stuck %#x at the commit\n", t6020.south_stuck);
	if (t6020.slc_back != t6020.slc_on)
		dev_err(s->dev, "T6020: SLC planes %#x did not come back on after the wake\n",
			t6020.slc_on & ~t6020.slc_back);
	else
		dev_info(s->dev, "T6020: SLC back on in %u of %u planes\n",
			 hweight32(t6020.slc_back), t6020.amcc_planes * T6020_SLC_PLANES);
}

/* E: 0.0.0-3; P0: 0.1.1.0-3; P1: 0.1.2.0-3 (MPIDR aff2 is 1 on the P cores) */
static bool t6020_sleep_cpu_valid(u64 mpidr)
{
	unsigned int aff2 = MPIDR_AFFINITY_LEVEL(mpidr, 2);
	unsigned int cluster = MPIDR_AFFINITY_LEVEL(mpidr, 1);

	if (MPIDR_AFFINITY_LEVEL(mpidr, 0) >= T6020_CORES || MPIDR_AFFINITY_LEVEL(mpidr, 3))
		return false;
	return cluster ? cluster < T6020_CLUSTERS && aff2 == 1 : aff2 == 0;
}

static const struct apple_sleep_gate_coproc t6020_gate_coprocs[] = {
	{ "/soc/sep@396400000" },
	{ "/soc/nvme@34bcc0000" },
	{ "/soc/smc@2a2400000" },
};

/* The ADT's /arm-io/pmgr ap-wake-sources on J414s */
static const struct apple_sleep_wake_name t6020_wake_names[] = {
	{ 12, "AOP.GPIO.IRQ4" },
	{ 14, "AOP.GPIO.IRQ6" },
	{ 26, "AOP.OutboxNotEmpty" },
	{ 27, "AOP.CPUWakeupAP" },
	{ 40, "NUB.WakeupAP" },
	{ 43, "NUB.GPIO.IRQ2" },
	{ 49, "NUB.APWatchdog" },
	{ 50, "NUB.APWakeupTime" },
	{ 51, "NUB.SPMI0Sw0IRQ" },
	{ 52, "NUB.SPMI0Sw1IRQ" },
	{ 54, "NUB.SPMI0Sw3IRQ" },
	{ 85, "SMC.CPUWakeupAP" },
	{ 90, "SMC.OutboxNotEmpty" },
	{ 126, "ATC0.CIOWakeup" },
	{ 127, "ATC1.CIOWakeup" },
	{ 128, "ATC2.CIOWakeup" },
	{ 129, "ATC3.CIOWakeup" },
	{ 130, "ATC0.USBWakeup" },
	{ 131, "ATC1.USBWakeup" },
	{ 132, "ATC2.USBWakeup" },
	{ 133, "ATC3.USBWakeup" },
	{ 223, "MTP.DOCK.CHANNELS.AP0.IRQ" },
};

/* The PMU's RTC alarm, on nub-spmi0's vector 3 */
static const u32 t6020_wake_required[] = { 54 };

static const struct apple_sleep_ops t6020_sleep_ops = {
	.deep_wfi_arm = t6020_deep_wfi_arm,
	.resume = t8103_resume_stub,
	.aic_mask_all = t6020_aic_mask_all,
	.aic_ack = aic_sleep_ack,
	.aic_restore = aic_sleep_restore,
	.map_regs = t6020_sleep_map_regs,
	.begin = t6020_sleep_begin,
	.final_check = t6020_sleep_final_check,
	.display_off = t6020_sleep_display_off,
	.prepare_regs = t6020_sleep_prepare_regs,
	.undo_regs = t6020_sleep_undo_regs,
	.commit_regs = t6020_sleep_commit_regs,
	.pre_commit = t6020_sleep_pre_commit,
	.post_timer = t6020_sleep_post_timer,
	.wake = t6020_sleep_wake,
	.finish = t6020_sleep_finish,
	.cpu_prepare = t6020_sleep_cpu_prepare,
	.cpu_restore = t6020_sleep_cpu_restore,
};

static const struct apple_sleep_soc t6020_sleep_soc = {
	.ops = &t6020_sleep_ops,
	.untested = true,
	.early_context = true,
	.commit_stops_cpus = true,
	.no_pmu_notes = true,
	.wdt_wd1 = true,
	.smc_gen1_keys = true,
	/* What the sequence that woke J414s waits after slpa, as the entry in Aura does */
	.smc_settle_ms = 500,
	/* Under AUTO_ENABLE the actual state may read 0 before the enclave is down */
	.sep_dev_disable = true,
	.boot_mpidr = 0x0,
	.cpu_count = T6020_CLUSTERS * T6020_CORES,
	.cpu_cluster_affinity = 1,
	.cpu_clusters = T6020_CLUSTERS,
	.cpu_cores_per_cluster = T6020_CORES,
	.cpu_start_stride = T6020_CORES,
	.cpu_valid = t6020_sleep_cpu_valid,
	.cluster_cpu = { T6020_CLUSTER_E, T6020_CLUSTER_P0, T6020_CLUSTER_P1 },
	.ncluster_cpu = T6020_CLUSTERS,
	.pwrgate_wake = { T6020_PWRGATE_CPM0, T6020_PWRGATE_CPM1 },
	.pwrgate_cpm = { T6020_PWRGATE_CPM1, T6020_PWRGATE_CPM2 },
	/* Maverick, nub-spmi0 USID 0xb (ADT spmi-mpmu); no sleep byte is written to it. */
	.pmu_usid = 0xb,
	.wake_mask = 0x0c,
	.wake_status = 0x30,
	.wake_words = 9,
	.wake_last_word = T6020_WAKE_LAST_WORD,
	.wake_names = t6020_wake_names,
	.nwake_names = ARRAY_SIZE(t6020_wake_names),
	.wake_required = t6020_wake_required,
	.nwake_required = ARRAY_SIZE(t6020_wake_required),
	.ps_aon_debug_switch = T6020_PSA_DEBUG_SWITCH,
	.ps = {
		.gpio = T6020_PS_GPIO,
	},
	.gate_coprocs = t6020_gate_coprocs,
	.ngate_coprocs = ARRAY_SIZE(t6020_gate_coprocs),
};
