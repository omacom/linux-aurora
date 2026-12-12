/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/*
 * T6000 (M1 Pro): suspend-to-RAM through the PMGR's S2R timer, in the order macOS has on this
 * SoC. Included by sleep.c after the other profiles, so every shared helper is in scope.
 */

/* Per-core power-down controls, as on the other Firestorm/Icestorm SoCs */
#define T6000_CYC_OVRD			sys_reg(3, 5, 15, 5, 0)
#define T6000_CYC_DISABLE_WFI_RET	BIT_ULL(0)
#define T6000_CYC_FIQ_MODE		GENMASK_ULL(21, 20)
#define T6000_CYC_IRQ_MODE		GENMASK_ULL(23, 22)
#define T6000_CYC_WFI_MODE		GENMASK_ULL(25, 24)
#define T6000_ACC_OVRD			sys_reg(3, 5, 15, 6, 0)
#define T6000_ACC_PWR_DN_SRM		GENMASK_ULL(14, 13)
#define T6000_ACC_DIS_L2_FLUSH		GENMASK_ULL(16, 15)
#define T6000_ACC_TRAIN_DOWN_LINK	GENMASK_ULL(18, 17)
#define T6000_ACC_POWER_DOWN_CPM	GENMASK_ULL(26, 25)
#define T6000_ACC_DIS_PIO_WFI		BIT_ULL(32)
#define T6000_ACC_DEEP_SLEEP		BIT_ULL(34)

/*
 * The watchdog is WD1. Each step of the entry arms it again, with the time in seconds the
 * steps up to the next arm are given, and the wake arms it once more for the resume.
 */
#define T6000_WDT_WAKE_SECS		170
#define T6000_WDT_RESUME_SECS		90

/* "wake": seven mask words (205 valid sources), then seven status words */
#define T6000_WAKE_MASK			0x08
#define T6000_WAKE_STATUS		0x24
#define T6000_WAKE_WORDS		7
#define T6000_WAKE_LAST_WORD		GENMASK(12, 0)

/* "sep-pg": bit 2 makes the S2R sequencer wait for SEP's power gate */
#define T6000_SEP_PG_WAIT		BIT(2)

/*
 * "cluster": one word per complex, at four times its index. The index is the first byte of
 * the complex's entry in the ADT's soc-clusters. Target in bits 3:0, busy in bit 4.
 */
#define T6000_CLUSTERS			9
#define T6000_CLUSTER_EACC		0
#define T6000_CLUSTER_PACC0		1
#define T6000_CLUSTER_PACC1		2
#define T6000_CLUSTER_ANE0		3
#define T6001_CLUSTER_ANE1		4
#define T6001_CLUSTER_DISPLAY2		7
#define T6000_CLUSTER_AFR		5
#define T6000_CLUSTER_DISPLAY		6
#define T6000_CLUSTER_AVEMSR		8
#define T6000_CLUSTERS_CPU		(BIT(T6000_CLUSTER_EACC) | BIT(T6000_CLUSTER_PACC0) | \
					 BIT(T6000_CLUSTER_PACC1))
#define T6000_CLUSTERS_VALID		(T6000_CLUSTERS_CPU | BIT(T6000_CLUSTER_ANE0) | \
					 BIT(T6000_CLUSTER_AFR) | BIT(T6000_CLUSTER_DISPLAY) | \
					 BIT(T6000_CLUSTER_AVEMSR))
#define T6001_CLUSTERS_VALID		(T6000_CLUSTERS_VALID | BIT(T6001_CLUSTER_ANE1) | \
					 BIT(T6001_CLUSTER_DISPLAY2))
#define T6000_CLUSTER_PS_TARGET		GENMASK(3, 0)
#define T6000_CLUSTER_PS_BUSY		BIT(4)

/*
 * "acc0".."acc2": the CPU complexes' blocks (E, P0, P1). The two DVFS command values are the
 * ones macOS writes; APSC_OFF and BUSY are bits of the same word.
 */
#define T6000_ACCS			3
#define T6000_ACC_DVFS_CMD		0x00020
#define T6000_ACC_DVFS_APSC_OFF		BIT_ULL(22)
#define T6000_ACC_DVFS_BUSY		BIT_ULL(7)
#define T6000_ACC_DVFS_RELOCK		0x100101ULL
#define T6000_ACC_DVFS_APSC		0x40000500101ULL
#define T6000_ACC_APSC_SNOOZE		0x000f8
#define T6000_ACC_PERF_CTL		0x00660
#define T6000_ACC_PERF_EN		0x15ULL
#define T6000_ACC_LLC_THRTL		0x20240
#define T6000_ACC_AMX_THRTL		0x20250
#define T6000_ACC_THRTL_EN		BIT_ULL(63)
#define T6000_ACC_ENERGY_CTL		0x28080
#define T6000_ACC_ENERGY_EN		(BIT_ULL(63) | BIT_ULL(61))
#define T6000_ACC_PPT_THRTL		0x28400

/*
 * "clkgen": muxes parked onto the reference clock before PLL0 goes off, plus late sleep muxes
 * and four muxes disabled at commit. Select in bits 27:24, enable in bit 31, busy in bit 30.
 */
#define T6000_CLKGEN_MUX_ON		BIT(31)
#define T6000_CLKGEN_MUX_BUSY		BIT(30)
#define T6000_CLKGEN_MUX_SEL		GENMASK(27, 24)

/* "pll0": off in three writes, each waited for: off mode 3, off allowed, then the enable */
#define T6000_PLL_ON			BIT(0)
#define T6000_PLL_OFF_OK		BIT(1)
#define T6000_PLL_OFF_MODE		GENMASK(5, 3)
#define T6000_PLL_BUSY			BIT(31)

/* "dcs": the memory clock's performance state, target in bits 3:0, busy in bit 31 */
#define T6000_DCS_PS_TARGET		GENMASK(3, 0)
#define T6000_DCS_PS_BUSY		BIT(31)
/* The states the commit steps through on the way down, and the first on the way back */
#define T6000_DCS_PS_STEP		7
#define T6000_DCS_PS_SLEEP		5

/*
 * "amcc0".."amcc3" (through "amcc7" on T6001): four DCS blocks per AMCC, 2 MiB apart from
 * 2 MiB above its base. Bits 12 and 8 enable dynamic low-power gating across the commit.
 */
#define T6000_AMCCS			4
#define T6001_AMCCS			8
#define T6000_SLC_WAYS			0x1c00
#define T6000_SLC_STATUS		0x1c04
#define T6000_SLC_DATA_WAYS		GENMASK(13, 9)
#define T6000_SLC_TAG_WAYS		GENMASK(8, 4)
#define T6000_SLC_PLANES		4
#define T6000_SLC_STRIDE		0x40000
#define T6000_SLC_TIMEOUT_US		20000
#define T6000_AMCC_BCAST		0x10000c
#define T6000_DCS_PER_AMCC		4
#define T6000_DCS_BLOCK(k)		(0x200000ULL * ((k) + 1))
#define T6000_DCS_BLOCK_LEN		0x20
#define T6000_DCS_CTL			0x10
#define T6000_DCS_CTL_LP		(BIT(12) | BIT(8))

/*
 * A fabric bridge's handshake before its domain powers off, as on T8103: 1 at +0x14, then 1,
 * 2 and 4 at +0x2bc. "apcie-q" is PCIe's; the others are 0x8000 into their fabric blocks.
 */
#define T6000_BRIDGE_8014		0x014
#define T6000_BRIDGE_82BC		0x2bc
#define T6000_BRIDGE_LEN		0x300

/*
 * "ptd", the PMP's telemetry: entry n is read at 0x10 * n and written at 0x10000 + 8 * n.
 * 0xf8 is the device power requests, one bit per pmp_report entry; 0x100 acknowledges them.
 */
#define T6000_PTD_PS_REQ_RD		0xf80
#define T6000_PTD_PS_ACK_RD		0x1000
#define T6000_PTD_PS_REQ_WR		0x107c0
#define T6000_PTD_DVFS_WR(n)		((n) == 3 ? 0x10860 : 0x10840 + 8 * (n))
#define T6000_PTD_DVFS_RD(n)		((n) == 3 ? 0x10c0 : 0x1080 + 0x10 * (n))
#define T6000_PTD_DVFS_IDLE		0x2000000000000000ULL
/* The requests of the GPU and of the display coprocessors */
#define T6000_PTD_REQ_GFX		BIT_ULL(0x9)
#define T6000_PTD_REQ_DISP0		BIT_ULL(0xc)
#define T6000_PTD_REQ_DISPEXT0		BIT_ULL(0xd)
#define T6000_PTD_REQ_DISPEXT1		BIT_ULL(0xe)
/* The PMP's sleep word: 4 from .begin, 1 at .prepare, back as it was at .finish */
#define T6000_PTD_SLEEP			0x18328
#define T6000_PTD_SLEEP_BEGIN		4
#define T6000_PTD_SLEEP_COMMIT		1

/*
 * "spmi" (nub, gen 1): vector enable words from +0x20, their acknowledgment 0x40 above. The
 * PMU RTC's alarm is vector 2.
 */
#define T6000_SPMI_VEC_ENABLE		0x20
#define T6000_SPMI_VEC_ACK		0x60
#define T6000_SPMI_VEC_WORDS		7
#define T6000_SPMI_VEC_RTC		BIT(2)

/* Power words in "ps" (pmgr), "ps-east" (pmgr_east), and "ps-aon" (pmgr_mini) */
#define T6000_PS_GPIO			0x120
#define T6000_PS_PMGR_SOC_OCLA		0x130
#define T6000_PS_PCIE0_REF		0x138
#define T6000_PS_PCIE1_REF		0x140
#define T6000_PS_APCIE_ST		0x148
#define T6000_PS_AFR			0x1e8
#define T6000_PS_AFNC1_LW2		0x220
#define T6000_PS_ATC0_COMMON		0x238
#define T6000_PS_ATC1_COMMON		0x240
#define T6000_PS_DISPEXT0_FE		0x258
#define T6000_PS_DISPEXT1_FE		0x260
#define T6000_PS_DISPEXT0_CPU0		0x280
#define T6000_PS_DISPEXT1_CPU0		0x2a8
#define T6000_PS_PMP			0x2d8
#define T6000_PS_PMS_SRAM		0x2e0
#define T6000_PS_APCIE_ST_SYS		0x2e8
#define T6000_PS_APCIE_ST1_SYS		0x2f0
#define T6000_PS_ATC2_COMMON		0x2f8
#define T6000_PS_ATC3_COMMON		0x300
#define T6000_PS_APCIE_GP_SYS		0x320
#define T6000_PS_ATC0_PCIE		0x330
#define T6000_PS_ATC1_PCIE		0x340
#define T6000_PS_ATC2_PCIE		0x350
#define T6000_PS_ATC3_PCIE		0x360

#define T6000_PS_EAST_AFNC2_LW1		0x160
#define T6000_PS_EAST_AFNC3_LW0		0x178
#define T6000_PS_EAST_SIO		0x180
#define T6000_PS_EAST_SIO_CPU		0x188
#define T6000_PS_EAST_FPWM0		0x190
#define T6000_PS_EAST_SPI_P		0x1e8
#define T6000_PS_EAST_SIO_SPMI0		0x218
#define T6000_PS_EAST_SIO_SPMI1		0x220
#define T6000_PS_EAST_SIO_SPMI2		0x228
#define T6000_PS_EAST_UART_N		0x238
#define T6000_PS_EAST_UART1		0x248
#define T6000_PS_EAST_UART2		0x250
#define T6000_PS_EAST_UART3		0x258
#define T6000_PS_EAST_UART4		0x260
#define T6000_PS_EAST_UART6		0x268
#define T6000_PS_EAST_UART7		0x270
#define T6000_PS_EAST_AUDIO_P		0x278
#define T6000_PS_EAST_AES		0x2d0
#define T6000_PS_EAST_DISP0_FE		0x328
#define T6000_PS_EAST_DISP0_CPU0	0x350
#define T6000_PS_EAST_ANS2		0x3b8
#define T6000_PS_EAST_GFX		0x3c0
#define T6000_PS_EAST_SEP		0xc00

#define T6000_PS_AON_MSG		0x078
#define T6000_PS_AON_ATC0_USB_AON	0x088
#define T6000_PS_AON_ATC1_USB_AON	0x090
#define T6000_PS_AON_ATC2_USB_AON	0x098
#define T6000_PS_AON_ATC3_USB_AON	0x0a0
#define T6000_PS_AON_ATC0_USB		0x0d0
#define T6000_PS_AON_ATC1_USB		0x0d8
#define T6000_PS_AON_ATC2_USB		0x0e0
#define T6000_PS_AON_ATC3_USB		0x0e8

/* PS word fields the core doesn't name, as pmgr-pwrstate has them */
#define T6000_PS_RESET			BIT(31)
#define T6000_PS_AUTO			GENMASK(27, 24)
#define T6000_PS_MIN			GENMASK(19, 16)
#define T6000_PS_BUSY			BIT(11)
#define T6000_PS_WAS_CLKGATED		BIT(9)
/* Bits 12:8: the latches and status bits a restoring write leaves at 0 */
#define T6000_PS_LATCHES		(PS_UNLATCH | T6000_PS_BUSY | PS_DEV_DISABLE | PS_FLAGS)

#define T6000_PS_WORD(auto_en, auto_st, flags, target) \
	(((auto_en) ? PS_AUTO_ENABLE : 0) | \
	 FIELD_PREP_CONST(T6000_PS_AUTO, (auto_st)) | \
	 (flags) | \
	 FIELD_PREP_CONST(PS_TARGET, (target)))

#define T6000_PS_WORD_MIN(auto_en, auto_st, min_st, flags, target) \
	(T6000_PS_WORD((auto_en), (auto_st), (flags), (target)) | \
	 FIELD_PREP_CONST(T6000_PS_MIN, (min_st)))

/*
 * Blocks with no register entry in the sleep node. Each belongs to a device with its own
 * node or to none, and only the words named here are touched.
 */
/* The fabric bridges of dispext0, disp0, dispext1, and the GPU (+0x8000 into each fabric) */
static const u64 t6000_disp_bridge_pa[] = {
	0x28a008000ULL, 0x38c008000ULL, 0x28d008000ULL,
};
#define T6000_GFX_BRIDGE_PA		0x405008000ULL
/* T6001's South display bridges, dispext2's and dispext3's, and the DISP2 TVM enable */
static const u64 t6001_south_bridge_pa[2] = { 0x48c008000ULL, 0x48f008000ULL };
#define T6001_DISP2_GATE_PA		0x28e0c8800ULL
/*
 * The enable word of the thermal/voltage monitor in front of the GFX domain, the T6000's
 * counterpart of the T8132 GFX TVM gate. As macOS: 1 before AFR and GFX are powered for the
 * bridge quiesce, 0 once both are lowered again. Zeroed with the other monitors too, in
 * t6000_quiesce_zero_pa.
 */
#define T6000_AFR_GATE			0x28e5e4000ULL
/* SIO's CPU control, mailbox I2A control, and its two DARTs' stream enables */
static const u64 t6000_sio_stop_pa[] = {
	0x39bc00044ULL,		/* sio ASC_CPU_CONTROL */
	0x39bc08114ULL,		/* sio mailbox I2A_CONTROL */
	0x39b0040fcULL,		/* sio_dart_0 stream enable */
	0x39b0080fcULL,		/* sio_dart_1 stream enable */
};
/*
 * The PMP's address filter (16 entries of six words, in use with bits 1:0 of the first set)
 * and reset vector. The sleep loses both and the PMP's restart needs them: saved at probe.
 */
#define T6000_PMP_DAPF			0x28e304000ULL
#define T6000_PMP_DAPF_ENTRIES		16
#define T6000_PMP_DAPF_STRIDE		0x40
#define T6000_PMP_DAPF_WORDS		6
#define T6000_PMP_DAPF_IN_USE		GENMASK(1, 0)
/* apple-dart checks all four M1 enable bits, including non-prefix entries. */
#define T6001_PMP_DAPF_ENABLE		GENMASK(3, 0)
#define T6000_PMP_IORVBAR		0x28e850000ULL
#define T6000_PMP_IORVBAR_VALID		BIT_ULL(0)
/* Always-on NUB clock generator control, switched at commit and restored on wake */
#define T6000_NUB_CLKGEN_PA		0x292240000ULL
#define T6000_NUB_CLKGEN_SLEEP		0x80100010U

/*
 * The NCO's channels, five words each as in clk-apple-nco. A channel is enabled across the
 * commit, and its words are written back at the wake in that driver's order.
 */
#define T6000_NCO_CHANNELS		5
#define T6000_NCO_STRIDE		0x4000
#define T6000_NCO_WORDS			5
#define T6000_NCO_CTRL			0
#define T6000_NCO_CTRL_ENABLE		BIT(31)

enum {
	T6000_ACCR_PERF,
	T6000_ACCR_ENERGY,
	T6000_ACCR_AMX,
	T6000_ACCR_LLC,
	T6000_ACCR_PPT,
	T6000_ACCR_SNOOZE,
	T6000_ACCR_DVFS,
	T6000_ACCR_N,
};

static const u32 t6000_acc_regs[T6000_ACCR_N] = {
	[T6000_ACCR_PERF]   = T6000_ACC_PERF_CTL,
	[T6000_ACCR_ENERGY] = T6000_ACC_ENERGY_CTL,
	[T6000_ACCR_AMX]    = T6000_ACC_AMX_THRTL,
	[T6000_ACCR_LLC]    = T6000_ACC_LLC_THRTL,
	[T6000_ACCR_PPT]    = T6000_ACC_PPT_THRTL,
	[T6000_ACCR_SNOOZE] = T6000_ACC_APSC_SNOOZE,
	[T6000_ACCR_DVFS]   = T6000_ACC_DVFS_CMD,
};

/* Enable bits cleared before sleep (0 = save and restore only) */
static const u64 t6000_acc_enable[T6000_ACCR_DVFS] = {
	[T6000_ACCR_PERF]   = T6000_ACC_PERF_EN,
	[T6000_ACCR_ENERGY] = T6000_ACC_ENERGY_EN,
	[T6000_ACCR_AMX]    = T6000_ACC_THRTL_EN,
	[T6000_ACCR_LLC]    = T6000_ACC_THRTL_EN,
	[T6000_ACCR_PPT]    = T6000_ACC_THRTL_EN,
	[T6000_ACCR_SNOOZE] = 0,
};

/* In "clkgen": muxes parked onto refclk before PLL0 off, late sleep muxes, and off muxes */
static const u16 t6000_clkgen_mux[] = { 0x164, 0x16c, 0x168, 0x15c, 0x170 };
static const struct {
	u16 offset;
	u32 value;
} t6000_clkgen_late_mux[] = {
	{ 0x104, 0x80100000 }, { 0x108, 0x80100000 }, { 0x10c, 0x80100000 },
	{ 0x114, 0x8a100100 }, { 0x120, 0x85100100 }, { 0x124, 0x85100100 },
	{ 0x128, 0x87100100 }, { 0x12c, 0x87100100 }, { 0x130, 0x87100100 },
	{ 0x134, 0x87100100 }, { 0x138, 0x87100100 }, { 0x13c, 0x87100100 },
	{ 0x148, 0x80100100 }, { 0x14c, 0x85100100 }, { 0x160, 0x85100100 },
	{ 0x180, 0x87100000 }, { 0x184, 0x87100000 }, { 0x188, 0x87100000 },
	{ 0x18c, 0x87100100 },
};
static const u16 t6000_clkgen_off_mux[] = { 0x98, 0x9c, 0xa0, 0xa4 };

/*
 * Words zeroed at the head of the quiesce and restored on wake:
 *  - 4 fabric error-handler enables (south/west/east/gfx fabrics)
 *  - 9 PMGR performance/telemetry controls
 *  - 6 thermal/voltage monitor enables (two east monitors, the second of them the GFX
 *    monitor t6000_gfx_down() switches as T6000_AFR_GATE, + four SoC TVMs)
 */
static const u64 t6000_quiesce_zero_pa[] = {
	/* Fabric error-handler enables */
	0x282000a00ULL, 0x304000a00ULL, 0x383000a00ULL, 0x402000a00ULL,
	/* PMGR performance/telemetry controls */
	0x28e0ad000ULL, 0x28e0f8000ULL, 0x28e0f9000ULL, 0x28e0fa000ULL,
	0x28e0fb000ULL, 0x28e0fc000ULL, 0x28e0fd000ULL, 0x28e070000ULL,
	0x28e5d8000ULL,
	/* Thermal/voltage monitors */
	0x28e5e0000ULL, T6000_AFR_GATE,
	0x28e0c8200ULL, 0x28e0c8400ULL, 0x28e0c8600ULL, 0x28e0c8000ULL,
};

/* T6001's own, all required: the South error handlers, South perf and the DISP2 TVM */
static const u64 t6001_quiesce_zero_pa[] = {
	0x482000a00ULL, 0x502000a00ULL,
	0x28e6d0000ULL, 0x28e670000ULL,
	0x28e0c8800ULL,
};

#define T6000_ZERO_WORDS	(ARRAY_SIZE(t6000_quiesce_zero_pa) + \
				 ARRAY_SIZE(t6001_quiesce_zero_pa))

/* ADT /arm-io/pmgr ap-wake-sources on T6000, for wake reporting and SMC-only detection */
static const struct apple_sleep_wake_name t6000_wake_names[] = {
	{ 12, "AOP.GPIO.IRQ4" },
	{ 14, "AOP.GPIO.IRQ6" },
	{ 26, "AOP.OutboxNotEmpty" },
	{ 27, "AOP.CPUWakeupAP" },
	{ 40, "NUB.WakeupAP" },
	{ 43, "NUB.GPIO.IRQ2" },
	{ 49, "NUB.APWatchdog" },
	{ 50, "NUB.APWakeupTime" },
	{ 51, "NUB.SPMISw0IRQ" },
	{ 52, "NUB.SPMISw1IRQ" },
	{ 54, "NUB.SPMISw3IRQ" },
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
};

/* The register blocks a power word is in */
enum {
	T6000_PS,		/* "ps": pmgr */
	T6000_PS_EAST,		/* "ps-east": pmgr_east */
	T6000_PS_AON,		/* "ps-aon": pmgr_mini, the always-on (NUB) domains */
	T6001_PS_SOUTH,
	T6000_BLOCKS,
};

struct t6000_ps_word {
	u8 block;
	u16 offset;
};

/* Each display coprocessor's CPU and front-end words: dispext0, disp0, dispext1 */
static const struct t6000_ps_word t6000_disp_ps[6] = {
	{ T6000_PS, T6000_PS_DISPEXT0_CPU0 },
	{ T6000_PS, T6000_PS_DISPEXT0_FE },
	{ T6000_PS_EAST, T6000_PS_EAST_DISP0_CPU0 },
	{ T6000_PS_EAST, T6000_PS_EAST_DISP0_FE },
	{ T6000_PS, T6000_PS_DISPEXT1_CPU0 },
	{ T6000_PS, T6000_PS_DISPEXT1_FE },
};

/* disp0's CPU word, the internal display coprocessor's: entry 0 of apple,display-coprocessors */
#define T6000_DISP0_CPU			2
/*
 * A display coprocessor's CPU word on its way off, the two words t6000_sleep_display_off()
 * writes: AUTO_ENABLE off at full power, with a minimum state of clock gating, then the
 * target off and the status flags written.
 */
#define T6000_DISP_CPU_WORD_MANUAL	T6000_PS_WORD_MIN(false, 0xf, 4, 0, 0xf)
#define T6000_DISP_CPU_WORD_OFF		T6000_PS_WORD_MIN(false, 0xf, 4, PS_FLAGS, 0)
/* What that word gets to read off, as at the entry, and full power again, as at the wake */
#define T6000_DISP_OFF_TIMEOUT_US	10000
#define T6000_DISP_ON_TIMEOUT_US	20000

/* The order macOS lowers them in: disp0, dispext0, dispext1, each CPU before its front end */
static const u8 t6000_disp_order[6] = { 2, 3, 0, 1, 4, 5 };

/* The PMP's request of each, by the index of its pair in t6000_disp_ps[] */
static const u64 t6000_disp_request[3] = {
	T6000_PTD_REQ_DISPEXT0, T6000_PTD_REQ_DISP0, T6000_PTD_REQ_DISPEXT1,
};

/* The domains that must read off before a complex's target is taken off (offset 0 ends) */
static const struct t6000_ps_word t6000_gate_ane0[] = {
	{ T6000_PS, 0x268 },		/* ane_sys */
	{ T6000_PS, 0x2c8 },		/* ane_sys_cpu */
	{ }
};

/* The extra T6001 dependencies are all on the South PMGR. */
static const struct t6000_ps_word t6001_gate_ane1[] = {
	{ T6001_PS_SOUTH, 0x268 },	/* ane1_sys */
	{ T6001_PS_SOUTH, 0x270 },	/* ane1_sys_cpu */
	{ }
};

static const struct t6000_ps_word t6001_gate_display2[] = {
	{ T6001_PS_SOUTH, 0x1e8 },	/* dispext2_cpu0 */
	{ T6001_PS_SOUTH, 0x228 },	/* dispext3_cpu0 */
	{ }
};

static const struct t6000_ps_word t6001_gate_media[] = {
	{ T6001_PS_SOUTH, 0x250 },	/* msr1 */
	{ T6001_PS_SOUTH, 0x260 },	/* venc1_sys */
	{ }
};

static const struct t6000_ps_word t6000_gate_afr[] = {
	{ T6000_PS, T6000_PS_AFR },
	{ T6000_PS_EAST, T6000_PS_EAST_GFX },
	{ T6000_PS, 0x268 },		/* ane_sys */
	{ T6000_PS, 0x270 },		/* avd_sys */
	{ T6000_PS_EAST, 0x390 },	/* jpg */
	{ T6000_PS_EAST, 0x398 },	/* msr0 */
	{ T6000_PS_EAST, 0x3b0 },	/* venc_sys */
	{ }
};

static const struct t6000_ps_word t6000_gate_display[] = {
	{ T6000_PS_EAST, T6000_PS_EAST_DISP0_CPU0 },
	{ T6000_PS, T6000_PS_DISPEXT0_CPU0 },
	{ T6000_PS, T6000_PS_DISPEXT1_CPU0 },
	{ }
};

static const struct t6000_ps_word t6000_gate_avemsr[] = {
	{ T6000_PS, 0x270 },		/* avd_sys */
	{ T6000_PS_EAST, 0x398 },	/* msr0 */
	{ T6000_PS_EAST, 0x3b0 },	/* venc_sys */
	{ }
};

/* The power-state blocks by their reg-names, for the T6001 refusal messages */
static const char *const t6001_block_names[T6000_BLOCKS] = {
	[T6000_PS] = "ps",
	[T6000_PS_EAST] = "ps-east",
	[T6000_PS_AON] = "ps-aon",
	[T6001_PS_SOUTH] = "ps-south",
};

/* dispext2 and dispext3, South: nothing in the entry lowers them */
static const struct t6000_ps_word t6001_south_disp_ps[] = {
	{ T6001_PS_SOUTH, 0x1d0 },	/* dispext2_fe */
	{ T6001_PS_SOUTH, 0x1e8 },	/* dispext2_cpu0 */
	{ T6001_PS_SOUTH, 0x210 },	/* dispext3_fe */
	{ T6001_PS_SOUTH, 0x228 },	/* dispext3_cpu0 */
	{ }
};

/* DISP0's firmware sub-domains around DISP0_CPU0 (+0x350), virtual in the ADT */
static const struct t6000_ps_word t6001_disp0_virtual[] = {
	{ T6000_PS_EAST, 0x330 },	/* disp0_be */
	{ T6000_PS_EAST, 0x338 },	/* disp0_spi */
	{ T6000_PS_EAST, 0x340 },	/* disp0_spmi */
	{ T6000_PS_EAST, 0x348 },	/* disp0_dp */
	{ T6000_PS_EAST, 0x358 },	/* disp0_gp0 */
	{ T6000_PS_EAST, 0x360 },	/* disp0_gp1 */
	{ T6000_PS_EAST, 0x368 },	/* disp0_ppp */
	{ T6000_PS_EAST, 0x370 },	/* disp0_blc */
	{ }
};

/*
 * The words a T6001 entry refuses on before SEP, with the complex each holds. None is
 * lowered after SEP: not the t6000_disp_ps[] words, AFR or GFX, which the entry lowers.
 */
static const struct {
	const struct t6000_ps_word *words;
	const char *what;
	u8 cluster;
} t6001_precommit_words[] = {
	{ t6001_south_disp_ps, "South display", T6001_CLUSTER_DISPLAY2 },
	{ t6001_disp0_virtual, "DISP0 sub-domain", T6000_CLUSTER_DISPLAY },
	{ t6000_gate_ane0, "ANE0", T6000_CLUSTER_ANE0 },
	{ t6001_gate_ane1, "ANE1", T6001_CLUSTER_ANE1 },
	{ t6001_gate_media, "media", T6000_CLUSTER_AVEMSR },
	{ t6000_gate_avemsr, "AVE/MSR", T6000_CLUSTER_AVEMSR },
};

/*
 * Always-on ("ps-aon") domains lowered at commit: they keep their written state across the
 * sleep, so each is saved at .prepare and restored on wake.
 */
static const struct {
	u16 offset;
	u32 value;
} t6000_aon_commit_off[] = {
	{ T6000_PS_AON_ATC0_USB,     T6000_PS_WORD(false, 0, PS_FLAGS, 0) },
	{ T6000_PS_AON_ATC2_USB,     T6000_PS_WORD(false, 0, PS_FLAGS, 0) },
	{ T6000_PS_AON_ATC1_USB,     T6000_PS_WORD(false, 0, PS_FLAGS, 0) },
	{ T6000_PS_AON_ATC0_USB_AON, T6000_PS_WORD(false, 0, PS_FLAGS, 0) },
	{ T6000_PS_AON_ATC2_USB_AON, T6000_PS_WORD(false, 0, PS_FLAGS, 0) },
	{ T6000_PS_AON_ATC1_USB_AON, T6000_PS_WORD(false, 0, PS_FLAGS, 0) },
	{ T6000_PS_AON_ATC3_USB_AON, T6000_PS_WORD(false, 0, PS_FLAGS, 0) },
	{ T6000_PS_AON_MSG,          T6000_PS_WORD(false, 0, T6000_PS_WAS_CLKGATED, 0) },
};

/* Non-AON PMGR domains programmed into their sequencer commit state before the S2R timer */
static const struct {
	u8 block;
	u16 offset;
	u32 value;
} t6000_ps_commit_state[] = {
	/* Lower stopped USB-C PCIe/common and UART domains */
	{ T6000_PS,      T6000_PS_ATC0_PCIE,       T6000_PS_WORD(false, 0, PS_FLAGS, 0) },
	{ T6000_PS,      T6000_PS_ATC1_PCIE,       T6000_PS_WORD(false, 0, PS_FLAGS, 0) },
	{ T6000_PS,      T6000_PS_ATC2_PCIE,       T6000_PS_WORD(false, 0, PS_FLAGS, 0) },
	{ T6000_PS,      T6000_PS_ATC3_PCIE,       T6000_PS_WORD(false, 0, PS_FLAGS, 0) },
	{ T6000_PS,      T6000_PS_ATC0_COMMON,     T6000_PS_WORD(false, 0, PS_FLAGS, 0) },
	{ T6000_PS,      T6000_PS_ATC1_COMMON,     T6000_PS_WORD(false, 0, PS_FLAGS, 0) },
	{ T6000_PS,      T6000_PS_ATC2_COMMON,     T6000_PS_WORD(false, 0, PS_FLAGS, 0) },
	{ T6000_PS,      T6000_PS_ATC3_COMMON,     T6000_PS_WORD(false, 0, PS_FLAGS, 0) },
	{ T6000_PS_EAST, T6000_PS_EAST_UART2,
	  T6000_PS_WORD(false, 0, T6000_PS_WAS_CLKGATED, 0) },
	{ T6000_PS_EAST, T6000_PS_EAST_UART3,
	  T6000_PS_WORD(false, 0, T6000_PS_WAS_CLKGATED, 0) },
	{ T6000_PS_EAST, T6000_PS_EAST_UART4,
	  T6000_PS_WORD(false, 0, T6000_PS_WAS_CLKGATED, 0) },
	{ T6000_PS_EAST, T6000_PS_EAST_UART6,
	  T6000_PS_WORD(false, 0, T6000_PS_WAS_CLKGATED, 0) },
	{ T6000_PS_EAST, T6000_PS_EAST_UART7,
	  T6000_PS_WORD(false, 0, T6000_PS_WAS_CLKGATED, 0) },
	/* Hand fabric link-wrapper and PCIe/storage/SIO domains to the S2R sequencer */
	{ T6000_PS,      T6000_PS_AFNC1_LW2,       T6000_PS_WORD(true,  0,   PS_FLAGS, 0xf) },
	{ T6000_PS_EAST, T6000_PS_EAST_AFNC2_LW1,  T6000_PS_WORD(true,  0,   PS_FLAGS, 0xf) },
	{ T6000_PS_EAST, T6000_PS_EAST_AFNC3_LW0,  T6000_PS_WORD(true,  0,   PS_FLAGS, 0xf) },
	{ T6000_PS,      T6000_PS_APCIE_GP_SYS,    T6000_PS_WORD(true,  0,   PS_FLAGS, 0xf) },
	{ T6000_PS,      T6000_PS_PCIE0_REF,
	  T6000_PS_WORD(true, 4, T6000_PS_WAS_CLKGATED, 0xf) },
	{ T6000_PS,      T6000_PS_PCIE1_REF,
	  T6000_PS_WORD(true, 4, T6000_PS_WAS_CLKGATED, 0xf) },
	{ T6000_PS,      T6000_PS_APCIE_ST_SYS,    T6000_PS_WORD(true,  0xf, PS_FLAGS, 0xf) },
	{ T6000_PS,      T6000_PS_APCIE_ST1_SYS,   T6000_PS_WORD(true,  0xf, PS_FLAGS, 0xf) },
	{ T6000_PS,      T6000_PS_APCIE_ST,        T6000_PS_WORD(false, 0,   0, 0xf) },
	{ T6000_PS,      T6000_PS_GPIO,            T6000_PS_WORD(false, 0,   0, 0xf) },
	{ T6000_PS,      T6000_PS_PMGR_SOC_OCLA,   T6000_PS_WORD(false, 0,   0, 0xf) },
	{ T6000_PS_EAST, T6000_PS_EAST_SIO_CPU,
	  T6000_PS_WORD(false, 0xf, T6000_PS_WAS_CLKGATED, 0xf) },
	{ T6000_PS_EAST, T6000_PS_EAST_FPWM0,
	  T6000_PS_WORD(false, 0, T6000_PS_WAS_CLKGATED, 0xf) },
	{ T6000_PS_EAST, T6000_PS_EAST_SPI_P,      T6000_PS_WORD(false, 0,   0, 0xf) },
	{ T6000_PS_EAST, T6000_PS_EAST_SIO_SPMI0,  T6000_PS_WORD(true,  0xf, 0, 0xf) },
	{ T6000_PS_EAST, T6000_PS_EAST_SIO_SPMI1,  T6000_PS_WORD(true,  0xf, 0, 0xf) },
	{ T6000_PS_EAST, T6000_PS_EAST_SIO_SPMI2,  T6000_PS_WORD(true,  0xf, 0, 0xf) },
	{ T6000_PS_EAST, T6000_PS_EAST_UART_N,     T6000_PS_WORD(false, 0,   0, 0xf) },
	{ T6000_PS_EAST, T6000_PS_EAST_UART1,      T6000_PS_WORD(false, 0,   0, 0xf) },
	{ T6000_PS_EAST, T6000_PS_EAST_AUDIO_P,
	  T6000_PS_WORD(false, 0, T6000_PS_WAS_CLKGATED, 0xf) },
	{ T6000_PS_EAST, T6000_PS_EAST_AES,        T6000_PS_WORD(false, 0,   PS_FLAGS, 0xf) },
	{ T6000_PS_EAST, T6000_PS_EAST_ANS2,       T6000_PS_WORD(true,  0xf, PS_FLAGS, 0xf) },
};

/* T6001's South fabric link wrappers, handed to the S2R sequencer as AFNC1-3 are */
static const struct {
	u8 block;
	u16 offset;
	u32 value;
} t6001_ps_commit_state[] = {
	{ T6001_PS_SOUTH, 0x1b0, T6000_PS_WORD(true, 0, PS_FLAGS, 0xf) },	/* afnc4_lw0 */
	{ T6001_PS_SOUTH, 0x1c8, T6000_PS_WORD(true, 0, PS_FLAGS, 0xf) },	/* afnc5_lw0 */
};

/* How long the late commit writes get to take effect before the S2R timer is written */
#define T6000_LATE_SETTLE_MS	200

/*
 * Every PMGR power domain of the device tree: the sleep cuts their power while genpd counts
 * them on, so each is raised again at the wake, parents first. Not SEP's, afc or afi.
 */
#define T6000_DOMAINS_MAX	256
#define T6000_DOMAIN_BLOCKS	8
#define T6000_DOMAIN_PASSES	30
/* T6001: how long a domain that doesn't follow is held at 0 before its target again */
#define T6001_DOMAIN_ZERO_US	100

/*
 * Steps of the entry that were left out or did not finish, kept for the report after the
 * wake: the commit runs with one CPU and no console.
 */
#define T6000_INCOMPLETE_SEP		BIT(0)
#define T6000_INCOMPLETE_PMP		BIT(1)
#define T6000_INCOMPLETE_PMS_SRAM	BIT(2)
#define T6000_INCOMPLETE_DCS_KEPT	BIT(3)
#define T6000_INCOMPLETE_DCS_BUSY	BIT(4)
#define T6000_INCOMPLETE_PLL_KEPT	BIT(5)
#define T6000_INCOMPLETE_LATE_MUX	BIT(6)
/* On T6001, past SEP: what would commit into a held complex, so a panic */
#define T6001_INCOMPLETE_FATAL		(T6000_INCOMPLETE_PMP | T6000_INCOMPLETE_PMS_SRAM | \
					 T6000_INCOMPLETE_DCS_KEPT | T6000_INCOMPLETE_DCS_BUSY)

static const char *const t6000_incomplete_names[] = {
	"SEP not power-gated",
	"PMP not off",
	"PMP SRAM not off",
	"memory clock state not lowered",
	"memory clock state not reached",
	"clock mux busy and PLL0 left on",
	"late clock mux busy",
};

/* Up to four parents (SIO CPU), indexed once at probe on T6001. */
static struct t6001_dependency {
	DECLARE_BITMAP(ancestors, T6000_DOMAINS_MAX);
	u16 position;
	u16 parent[4];
	u16 count;
} t6001_deps[T6000_DOMAINS_MAX];

static u16 t6001_order[T6000_DOMAINS_MAX];

static struct t6000_domain {
	struct device_node *np;
	void __iomem *reg;
	const char *name;
	u32 saved;
	/* A display word: its driver lowers it in its suspend, so it is read at .begin */
	bool save_at_begin;
	/* In "ps-aon": it keeps its state, and isn't raised here */
	bool always_on;
	/* A dcs_* word: what it read at the commit of the first sleep since boot */
	u32 commit_ref;
} t6000_domains[T6000_DOMAINS_MAX];

static struct {
	resource_size_t start;
	void __iomem *base;
} t6000_domain_blocks[T6000_DOMAIN_BLOCKS];

static struct t6000_sleep {
	bool is_t6001;
	bool drain_polled;
	u8 drain_timeouts;
	u8 slc_restore_timeouts;
	unsigned int amccs;
	unsigned int clusters_valid;
	void __iomem *ps_south;
	void __iomem *ps_east, *sep_pg, *clkgen, *pll0, *dcs, *apcie_q, *ptd;
	void __iomem *acc[T6000_ACCS];
	void __iomem *amcc[T6001_AMCCS];
	void __iomem *dcs_block[T6001_AMCCS][T6000_DCS_PER_AMCC];
	void __iomem *disp_bridge[ARRAY_SIZE(t6000_disp_bridge_pa)];
	void __iomem *gfx_bridge, *afr_gate, *pmp_dapf, *pmp_iorvbar, *nco, *fabric_ps;
	void __iomem *nub_clkgen;
	/* T6001: the DISP2 TVM enable and the South display bridges (dispext2, dispext3) */
	void __iomem *disp2_gate, *south_bridge[2];
	void __iomem *sio_stop[ARRAY_SIZE(t6000_sio_stop_pa)];
	void __iomem *zero[T6000_ZERO_WORDS];
	/* Where the power-state blocks start, by their enum */
	resource_size_t block_start[T6000_BLOCKS];

	unsigned int ndomains, ndomain_blocks;
	bool domains_saved;
	unsigned int domain_pass, domains_stuck;

	u32 aon_saved[ARRAY_SIZE(t6000_aon_commit_off)];
	bool aon_saved_valid;

	u32 sep_pg_saved;
	bool sep_pg_cleared;

	u32 spmi_saved[T6000_SPMI_VEC_WORDS];
	bool spmi_armed;

	u64 ptd_req_saved;
	u64 dvfs_saved[4];
	bool ptd_written;
	u32 ptd_sleep_saved;
	bool ptd_sleep_set;

	u32 afr_cluster_before;
	bool afr_cluster_valid;
	/* T6001: cl[7] (DISPLAY2) before t6001_sleep_disp2_down() lowered it, for the wake */
	u32 disp2_cluster_before;
	bool disp2_cluster_valid;
	/* T6001: what disp2 down and its wake read, for .finish: no console until then */
	u32 disp2_down_after, disp2_down_stuck, disp2_down_fe[4];
	u32 disp2_wake_before, disp2_wake_after;
	bool disp2_down_report, disp2_wake_report;

	u32 dcs_ctl_saved[T6001_AMCCS][T6000_DCS_PER_AMCC];
	u32 slc_ways[T6001_AMCCS];
	u32 zero_saved[T6000_ZERO_WORDS];
	u32 apcie_saved[2];
	u64 acc_saved[T6000_ACCS][T6000_ACCR_N];
	u64 relock_saved[2];
	u32 dcs_saved;
	/* The dcs_* words: the first sleep's values taken, and what the commit did to them */
	bool dcs_ref_taken;
	unsigned int dcs_floors, dcs_changed;
	const struct t6000_domain *dcs_changed_first;
	u32 dcs_changed_was;
	u32 afr_saved;
	u32 cluster_saved[T6000_CLUSTERS];
	u32 cluster_written;
	/* T6000_INCOMPLETE_*, and the complexes whose target stayed: a domain of theirs was on */
	u32 incomplete, clusters_kept;
	u32 mux_saved[ARRAY_SIZE(t6000_clkgen_mux)];
	u32 mux_n;
	u32 late_mux_saved[ARRAY_SIZE(t6000_clkgen_late_mux)];
	u32 off_mux_saved[ARRAY_SIZE(t6000_clkgen_off_mux)];
	u32 nub_clkgen_saved;
	u32 fabric_ps_saved;
	bool late_state_saved;
	u32 pll_saved;
	bool pll_done, dcs_done, afr_done, mcc_done, zeros_done, apcie_done, acc_done, relock_done;

	bool aic_masked;

	u32 nco_saved[T6000_NCO_CHANNELS][T6000_NCO_WORDS];
	bool nco_saved_valid;

	u32 pmp_dapf_saved[T6000_PMP_DAPF_ENTRIES][T6000_PMP_DAPF_WORDS];
	unsigned int pmp_dapf_n;
	u64 pmp_iorvbar_saved;
	bool pmp_iorvbar_valid;
	struct apple_sleep_coproc *pmp;
} t6000_sleep;

/* T6001 window validation */
/* Exact translated ranges also bound each derived DCS channel within its 16 MiB aperture. */
static inline int t6001_sleep_check_window(const char *name, resource_size_t start,
					   resource_size_t size)
{
	static const struct {
		const char *name;
		resource_size_t start, size;
	} windows[] = {
		{ "ps", 0x28e080000ULL, 0x1000 },
		{ "ps-east", 0x28e580000ULL, 0x1000 },
		{ "ps-aon", 0x292280000ULL, 0x1000 },
		{ "cpu-start", 0x28e0d4000ULL, 0x14 },
		{ "cluster", 0x28e098000ULL, 0x24 },
		{ "commit", 0x2925c4000ULL, 0x4 },
		{ "wdt", 0x2922b0000ULL, 0x40 },
		{ "wake", 0x292004000ULL, 0x40 },
		{ "sep-pg", 0x28e0cc200ULL, 0x4 },
		{ "acc0", 0x210e20000ULL, 0x29000 },
		{ "acc1", 0x211e20000ULL, 0x29000 },
		{ "acc2", 0x212e20000ULL, 0x29000 },
		{ "clkgen", 0x28e038000ULL, 0x200 },
		{ "pll0", 0x28e224000ULL, 0x4 },
		{ "dcs", 0x28e20c800ULL, 0x4 },
		{ "apcie-q", 0x58c008000ULL, 0x300 },
		{ "amcc0", 0x200000000ULL, 0x160000 },
		{ "amcc1", 0x201000000ULL, 0x160000 },
		{ "amcc2", 0x202000000ULL, 0x160000 },
		{ "amcc3", 0x203000000ULL, 0x160000 },
		{ "ptd", 0x28e3c0000ULL, 0x19000 },
		{ "spmi", 0x2920a1300ULL, 0x100 },
		{ "ps-south", 0x28e680000ULL, 0x1000 },
		{ "amcc4", 0x204000000ULL, 0x160000 },
		{ "amcc5", 0x205000000ULL, 0x160000 },
		{ "amcc6", 0x206000000ULL, 0x160000 },
		{ "amcc7", 0x207000000ULL, 0x160000 },
	};
	unsigned int i;

	if (!name)
		return -EINVAL;
	for (i = 0; i < ARRAY_SIZE(windows); i++) {
		if (strcmp(name, windows[i].name))
			continue;
		return start == windows[i].start && size == windows[i].size ? 0 : -EINVAL;
	}
	return -EINVAL;
}

/* End T6001 window validation */

static void __iomem *t6000_map(struct apple_sleep *s, const char *name, struct resource *res)
{
	struct device_node *np = s->dev->of_node;
	int index = of_property_match_string(np, "reg-names", name);

	if (index < 0 || of_address_to_resource(np, index, res))
		return IOMEM_ERR_PTR(-ENODEV);
	if (t6000_sleep.is_t6001 &&
	    t6001_sleep_check_window(name, res->start, resource_size(res)))
		return IOMEM_ERR_PTR(-EINVAL);
	/* Shared with the drivers of these blocks, so not claimed. */
	return apple_sleep_map(s->dev, name);
}

/* Mapped for good, non-posted (a posted write to these blocks is an SError), or NULL */
static void __iomem *t6000_ioremap(struct apple_sleep *s, phys_addr_t pa, size_t len)
{
	void __iomem *base = ioremap_np(pa, len);

	if (base && devm_add_action_or_reset(s->dev, apple_sleep_iounmap, (void __force *)base))
		return NULL;
	return base;
}

static void __iomem *t6000_block(struct apple_sleep *s, unsigned int block)
{
	switch (block) {
	case T6000_PS:		return s->ps;
	case T6000_PS_EAST:	return t6000_sleep.ps_east;
	case T6001_PS_SOUTH:	return t6000_sleep.ps_south;
	case T6000_PS_AON:	return s->ps_aon;
	default:		return NULL;
	}
}

static void __iomem *t6000_ps_reg(struct apple_sleep *s, struct t6000_ps_word word)
{
	return t6000_block(s, word.block) + word.offset;
}

/* A PMGR node's block, mapped once however many of its domains are tracked */
static void __iomem *t6000_domain_block(struct apple_sleep *s, struct device_node *parent,
					resource_size_t *start)
{
	struct t6000_sleep *t = &t6000_sleep;
	struct resource res;
	unsigned int b;

	if (of_address_to_resource(parent, 0, &res))
		return NULL;
	*start = res.start;
	for (b = 0; b < t->ndomain_blocks; b++)
		if (t6000_domain_blocks[b].start == res.start)
			return t6000_domain_blocks[b].base;
	if (t->ndomain_blocks == T6000_DOMAIN_BLOCKS)
		return NULL;
	t6000_domain_blocks[b].start = res.start;
	t6000_domain_blocks[b].base = t6000_ioremap(s, res.start, resource_size(&res));
	if (t6000_domain_blocks[b].base)
		t->ndomain_blocks++;
	return t6000_domain_blocks[b].base;
}

static void t6000_domains_init(struct apple_sleep *s)
{
	struct t6000_sleep *t = &t6000_sleep;
	struct device_node *np, *parent;
	resource_size_t start;
	void __iomem *base;
	const char *label;
	unsigned int i;
	u32 off;

	for_each_compatible_node(np, NULL, "apple,pmgr-pwrstate") {
		struct t6000_domain *d = &t6000_domains[t->ndomains];

		if (t->ndomains == T6000_DOMAINS_MAX) {
			of_node_put(np);
			break;
		}
		label = NULL;
		of_property_read_string(np, "label", &label);
		if (!label || !strcmp(label, "sep") || !strcmp(label, "afc") ||
		    !strcmp(label, "afi"))
			continue;
		if (of_property_read_u32(np, "reg", &off))
			continue;
		parent = of_get_parent(np);
		base = parent ? t6000_domain_block(s, parent, &start) : NULL;
		of_node_put(parent);
		if (!base)
			continue;
		d->np = of_node_get(np);
		d->reg = base + off;
		d->name = label;
		d->always_on = start == t->block_start[T6000_PS_AON];
		for (i = 0; i < ARRAY_SIZE(t6000_disp_ps); i++)
			if (t->block_start[t6000_disp_ps[i].block] + t6000_disp_ps[i].offset ==
			    start + off)
				d->save_at_begin = true;
		t->ndomains++;
	}
}

static void t6000_domains_save(bool at_begin)
{
	struct t6000_sleep *t = &t6000_sleep;
	unsigned int i;

	t->domains_saved = false;
	for (i = 0; i < t->ndomains; i++)
		if (t6000_domains[i].save_at_begin == at_begin)
			t6000_domains[i].saved = readl(t6000_domains[i].reg);
	t->domains_saved = !at_begin;
}

static int t6000_domain_find(struct device_node *np)
{
	unsigned int i;

	for (i = 0; i < t6000_sleep.ndomains; i++)
		if (t6000_domains[i].np == np)
			return i;
	return -1;
}

/*
 * Resolve the graph at probe. In particular the two South display front
 * ends share an AFNC, and VENC1 ME0 depends on both of its pipes.
 */
static int t6001_order_domains(struct t6000_sleep *t, struct device_node *afi)
{
	DECLARE_BITMAP(ordered, T6000_DOMAINS_MAX);
	unsigned int i, j, n = 0;

	memset(t6001_deps, 0, sizeof(t6001_deps));
	for (i = 0; i < t->ndomains; i++) {
		struct device_node *np = t6000_domains[i].np;
		struct t6001_dependency *deps = &t6001_deps[i];
		int count;

		if (!of_property_present(np, "power-domains"))
			continue;
		/* PMGR providers on this SoC all have zero argument cells. */
		count = of_property_count_u32_elems(np, "power-domains");
		if (count <= 0 || count > ARRAY_SIZE(deps->parent))
			return -EINVAL;
		for (j = 0; j < count; j++) {
			struct device_node *pd = of_parse_phandle(np, "power-domains", j);
			int index;

			if (!pd)
				return -EINVAL;
			/* AFI is firmware-owned, explicitly always-on and never written. */
			if (pd == afi) {
				of_node_put(pd);
				continue;
			}
			index = t6000_domain_find(pd);
			of_node_put(pd);
			if (index < 0)
				return -EINVAL;
			deps->parent[deps->count++] = index;
		}
	}

	bitmap_zero(ordered, T6000_DOMAINS_MAX);
	while (n < t->ndomains) {
		unsigned int before = n;

		for (i = 0; i < t->ndomains; i++) {
			struct t6001_dependency *deps = &t6001_deps[i];

			if (test_bit(i, ordered))
				continue;
			for (j = 0; j < deps->count; j++)
				if (!test_bit(deps->parent[j], ordered))
					break;
			if (j != deps->count)
				continue;
			t6001_order[n] = i;
			/* Index ancestors in restore order, including shared supplies once. */
			for (j = 0; j < deps->count; j++) {
				struct t6001_dependency *parent = &t6001_deps[deps->parent[j]];

				bitmap_or(deps->ancestors, deps->ancestors, parent->ancestors,
					  T6000_DOMAINS_MAX);
				__set_bit(parent->position, deps->ancestors);
			}
			deps->position = n++;
			__set_bit(i, ordered);
		}
		if (before == n)
			return -EINVAL;
	}
	return 0;
}

/*
 * Power-controller offsets are relative to the full PMGR resources,
 * not the shorter named sleep windows. Only accept the four T6001 blocks.
 */
static int t6001_domains_init(struct apple_sleep *s)
{
	struct t6000_sleep *t = &t6000_sleep;
	static const u32 sizes[T6000_BLOCKS] = {
		[T6000_PS] = 0x1c000,
		[T6000_PS_EAST] = 0xc000,
		[T6000_PS_AON] = 0x4000,
		[T6001_PS_SOUTH] = 0x10000,
	};
	struct device_node *afi __free(device_node) = NULL;
	struct device_node *np;
	unsigned int displays = 0, ane = 0;

	for_each_compatible_node(np, NULL, "apple,pmgr-pwrstate") {
		struct device_node *parent __free(device_node) = of_get_parent(np);
		struct t6000_domain *d;
		struct resource res;
		resource_size_t start;
		void __iomem *base;
		unsigned int b, i;
		const char *label;
		u32 reg[2], cells;

		if (!of_device_is_available(np))
			continue;
		if (!parent || !of_device_is_available(parent) ||
		    of_address_to_resource(parent, 0, &res) ||
		    of_property_read_string(np, "label", &label) ||
		    of_property_read_u32(np, "#power-domain-cells", &cells) || cells ||
		    of_property_count_u32_elems(np, "reg") != 2 ||
		    of_property_read_u32_array(np, "reg", reg, 2))
			goto invalid;
		for (b = 0; b < T6000_BLOCKS; b++)
			if (res.start == t->block_start[b])
				break;
		if (b == T6000_BLOCKS || resource_size(&res) != sizes[b] ||
		    reg[1] != sizeof(u32) || !IS_ALIGNED(reg[0], sizeof(u32)) ||
		    reg[0] > sizes[b] - sizeof(u32))
			goto invalid;

		if (b == T6000_PS && reg[0] == 0x1d8) {
			if (afi || strcmp(label, "afi") ||
			    !of_property_read_bool(np, "apple,always-on"))
				goto invalid;
			afi = of_node_get(np);
			continue;
		}
		if ((b == T6000_PS && reg[0] == 0x1e0) ||
		    (b == T6000_PS_EAST && reg[0] == T6000_PS_EAST_SEP))
			continue;
		if (!strcmp(label, "afi") || !strcmp(label, "afc") || !strcmp(label, "sep") ||
		    t->ndomains == T6000_DOMAINS_MAX)
			goto invalid;
		base = t6000_domain_block(s, parent, &start);
		if (!base || start != res.start)
			goto invalid;
		for (i = 0; i < t->ndomains; i++)
			if (t6000_domains[i].reg == base + reg[0])
				goto invalid;
		d = &t6000_domains[t->ndomains++];
		d->np = of_node_get(np);
		d->reg = base + reg[0];
		d->name = label;
		d->always_on = b == T6000_PS_AON;
		for (i = 0; i < ARRAY_SIZE(t6000_disp_ps); i++)
			if (b == t6000_disp_ps[i].block && reg[0] == t6000_disp_ps[i].offset)
				d->save_at_begin = true;
		if (b == T6001_PS_SOUTH) {
			if (reg[0] == 0x1d0 || reg[0] == 0x1e8 ||
			    reg[0] == 0x210 || reg[0] == 0x228)
				d->save_at_begin = true;
			if (reg[0] == 0x268 || reg[0] == 0x270)
				ane++;
		}
		if (d->save_at_begin)
			displays++;
	}
	if (!afi || t->ndomain_blocks != T6000_BLOCKS ||
	    displays != ARRAY_SIZE(t6000_disp_ps) + 4)
		return -EINVAL;
	/* Never touch the ANE1 gates when firmware left either node disabled. */
	if (ane != 2)
		t->clusters_valid &= ~BIT(T6001_CLUSTER_ANE1);
	return t6001_order_domains(t, afi);

invalid:
	of_node_put(np);
	return -EINVAL;
}

/* Settled, at least as on as it was saved, and out of reset unless it was saved in reset */
static bool t6001_domain_ready(struct t6000_domain *d, u32 cur)
{
	if ((cur & T6000_PS_RESET) && !(d->saved & T6000_PS_RESET))
		return false;
	return !(cur & T6000_PS_BUSY) && (cur & PS_ACTUAL) >= (d->saved & PS_ACTUAL);
}

/* A domain the restore drives: not always on, and saved on with a target */
static bool t6001_domain_restored(const struct t6000_domain *d)
{
	return !d->always_on && (d->saved & PS_ACTUAL) && (d->saved & PS_TARGET);
}

/* Every ancestor the restore drives seen in this pass, and still ready */
static bool t6001_parents_ready(struct t6001_dependency *deps, unsigned long *seen)
{
	unsigned int pos;

	for_each_set_bit(pos, deps->ancestors, T6000_DOMAINS_MAX) {
		unsigned int i = t6001_order[pos];
		struct t6000_domain *d = &t6000_domains[i];

		if (!t6001_domain_restored(d))
			continue;
		if (!test_bit(i, seen) || !t6001_domain_ready(d, readl(d->reg)))
			return false;
	}
	return true;
}

/*
 * One domain back to its saved state, parents first: minimum state, target with AUTO_ENABLE
 * off, then AUTO_ENABLE. A domain that doesn't follow is taken to 0 first on later passes.
 */
static void t6000_domain_on(unsigned int i, unsigned int depth, unsigned long *seen)
{
	struct t6000_sleep *t = &t6000_sleep;
	struct t6000_domain *d = &t6000_domains[i];
	struct of_phandle_iterator it;
	u32 saved = d->saved, cur;
	unsigned int n;
	int err, parent;
	bool followed;

	if (test_and_set_bit(i, seen) || depth > 8)
		return;
	if (d->always_on)
		return;
	if (!FIELD_GET(PS_ACTUAL, saved))
		return;
	/* On with no target: not this word's to ask for, as a core's, which its complex powers. */
	if (!FIELD_GET(PS_TARGET, saved))
		return;
	of_for_each_phandle(&it, err, d->np, "power-domains", "#power-domain-cells", 0) {
		parent = t6000_domain_find(it.node);
		if (parent >= 0)
			t6000_domain_on(parent, depth + 1, seen);
	}
	cur = readl(d->reg);
	if ((cur ^ saved) & T6000_PS_MIN) {
		writel((cur & ~(T6000_PS_LATCHES | T6000_PS_MIN)) | (saved & T6000_PS_MIN),
		       d->reg);
		cur = readl(d->reg);
	}
	if (FIELD_GET(PS_TARGET, cur) == FIELD_GET(PS_TARGET, saved) &&
	    FIELD_GET(PS_ACTUAL, cur) >= FIELD_GET(PS_ACTUAL, saved))
		return;
	cur &= ~(T6000_PS_LATCHES | PS_AUTO_ENABLE | PS_TARGET | T6000_PS_AUTO);
	cur |= saved & T6000_PS_AUTO;
	if (t->domain_pass && !FIELD_GET(PS_ACTUAL, readl(d->reg))) {
		writel(cur & ~PS_ACTUAL, d->reg);
		udelay(100);
	}
	writel(cur | (saved & PS_TARGET), d->reg);
	for (n = 0; n < 2000 && FIELD_GET(PS_ACTUAL, readl(d->reg)) <
				FIELD_GET(PS_ACTUAL, saved); n++)
		udelay(10);
	/* Judged before AUTO_ENABLE goes back: with it, an idle domain gates itself at once. */
	cur = readl(d->reg);
	followed = FIELD_GET(PS_ACTUAL, cur) >= FIELD_GET(PS_ACTUAL, saved);
	cur &= ~(T6000_PS_LATCHES | PS_ACTUAL);
	if ((saved & PS_AUTO_ENABLE) && !t->domain_pass)
		writel(cur | PS_AUTO_ENABLE, d->reg);
	cur = readl(d->reg);
	if ((cur & T6000_PS_RESET) && !(saved & T6000_PS_RESET) && FIELD_GET(PS_ACTUAL, cur)) {
		writel(cur & ~(T6000_PS_RESET | T6000_PS_BUSY | PS_FLAGS | PS_ACTUAL), d->reg);
		udelay(1);
		cur = readl(d->reg);
	}
	if (!followed)
		t->domains_stuck++;
}

/*
 * T6001, first phase, parents first: minimum state, then the target and the reset release
 * with AUTO_ENABLE off, so that no parent gates itself under a child still coming up. A
 * domain that doesn't follow is taken to 0 first on later passes.
 */
static void t6001_domain_on(unsigned int i, unsigned long *seen)
{
	struct t6000_sleep *t = &t6000_sleep;
	struct t6000_domain *d = &t6000_domains[i];
	u32 saved = d->saved, cur, val;

	/* Not this restore's to write, so nothing to wait for */
	if (!t6001_domain_restored(d)) {
		__set_bit(i, seen);
		return;
	}
	if (!t6001_parents_ready(&t6001_deps[i], seen)) {
		t->domains_stuck++;
		return;
	}
	cur = readl(d->reg);
	if (((cur ^ saved) & T6000_PS_MIN) || (cur & PS_AUTO_ENABLE)) {
		writel((cur & ~(T6000_PS_LATCHES | T6000_PS_MIN | PS_AUTO_ENABLE)) |
		       (saved & T6000_PS_MIN), d->reg);
		cur = readl(d->reg);
	}
	if (FIELD_GET(PS_TARGET, cur) != FIELD_GET(PS_TARGET, saved) ||
	    FIELD_GET(PS_ACTUAL, cur) < FIELD_GET(PS_ACTUAL, saved)) {
		cur &= ~(T6000_PS_LATCHES | PS_AUTO_ENABLE | PS_TARGET | T6000_PS_AUTO);
		cur |= saved & T6000_PS_AUTO;
		if (t->domain_pass && !FIELD_GET(PS_ACTUAL, cur)) {
			writel(cur & ~PS_ACTUAL, d->reg);
			udelay(T6001_DOMAIN_ZERO_US);
		}
		writel(cur | (saved & PS_TARGET), d->reg);
		readl_poll_timeout_atomic(d->reg, val, FIELD_GET(PS_ACTUAL, val) >=
					  FIELD_GET(PS_ACTUAL, saved), 10, 20000);
		cur = readl(d->reg);
	}
	if ((cur & T6000_PS_RESET) && !(saved & T6000_PS_RESET) && FIELD_GET(PS_ACTUAL, cur)) {
		writel(cur & ~(T6000_PS_RESET | T6000_PS_BUSY | PS_FLAGS | PS_ACTUAL), d->reg);
		udelay(1);
		cur = readl(d->reg);
	}
	if (t6001_domain_ready(d, cur))
		__set_bit(i, seen);
	else
		t->domains_stuck++;
}

/* T6001, second phase, children first: AUTO_ENABLE back on each domain that had it */
static void t6001_domains_auto_enable(void)
{
	struct t6000_sleep *t = &t6000_sleep;
	unsigned int i;
	u32 cur;

	for (i = t->ndomains; i-- > 0;) {
		struct t6000_domain *d = &t6000_domains[t6001_order[i]];
		u32 saved = d->saved;

		if (!t6001_domain_restored(d) || !(saved & PS_AUTO_ENABLE))
			continue;
		cur = readl(d->reg);
		if (!(cur & PS_AUTO_ENABLE))
			writel((cur & ~(T6000_PS_LATCHES | PS_ACTUAL)) | PS_AUTO_ENABLE, d->reg);
	}
}

/* Until every domain is back, or T6000_DOMAIN_PASSES passes 10 ms apart */
static void t6000_domains_restore(void)
{
	struct t6000_sleep *t = &t6000_sleep;
	DECLARE_BITMAP(seen, T6000_DOMAINS_MAX);
	unsigned int i, pass;

	if (!t->domains_saved)
		return;
	t->domains_saved = false;
	for (pass = 0; pass < T6000_DOMAIN_PASSES; pass++) {
		if (pass)
			mdelay(10);
		t->domain_pass = pass;
		t->domains_stuck = 0;
		bitmap_zero(seen, T6000_DOMAINS_MAX);
		for (i = 0; i < t->ndomains; i++) {
			if (t->is_t6001)
				t6001_domain_on(t6001_order[i], seen);
			else
				t6000_domain_on(i, 0, seen);
		}
		if (!t->domains_stuck)
			break;
	}
	if (t->is_t6001)
		t6001_domains_auto_enable();
}

static void t6000_domains_cleanup(void *data)
{
	struct t6000_sleep *t = &t6000_sleep;
	unsigned int i;

	for (i = 0; i < t->ndomains; i++)
		of_node_put(t6000_domains[i].np);
	memset(t6000_domains, 0, sizeof(t6000_domains));
	memset(t6000_domain_blocks, 0, sizeof(t6000_domain_blocks));
	t->ndomains = 0;
	t->ndomain_blocks = 0;
}

static bool t6001_pmp_powered(struct apple_sleep *s)
{
	u32 mask = PS_ACTUAL | T6000_PS_BUSY | T6000_PS_RESET;

	return (readl(s->ps + T6000_PS_PMP) & mask) == PS_ACTUAL &&
	       (readl(s->ps + T6000_PS_PMS_SRAM) & mask) == PS_ACTUAL;
}

static int t6000_sleep_map_regs(struct apple_sleep *s)
{
	struct t6000_sleep *t = &t6000_sleep;
	static const char *const acc_names[T6000_ACCS] = { "acc0", "acc1", "acc2" };
	static const char *const amcc_names[T6001_AMCCS] = {
		"amcc0", "amcc1", "amcc2", "amcc3", "amcc4", "amcc5", "amcc6", "amcc7",
	};
	struct resource res, ps_east, ps_aon, amcc;
	struct device_node *np;
	unsigned int i, j, a, k;
	int ret;

	memset(t, 0, sizeof(*t));
	memset(t6000_domain_blocks, 0, sizeof(t6000_domain_blocks));
	memset(t6000_domains, 0, sizeof(t6000_domains));

	t->is_t6001 = of_device_is_compatible(s->dev->of_node, "apple,t6001-sleep");
	/* Never enter the T6000 profile through a mixed compatible list. */
	if (t->is_t6001 && of_device_is_compatible(s->dev->of_node, "apple,t6000-sleep"))
		return -EINVAL;
	t->amccs = t->is_t6001 ? T6001_AMCCS : T6000_AMCCS;
	t->clusters_valid = t->is_t6001 ? T6001_CLUSTERS_VALID : T6000_CLUSTERS_VALID;
	if (t->is_t6001) {
		t->ps_south = t6000_map(s, "ps-south", &res);
		if (IS_ERR(t->ps_south))
			return dev_err_probe(s->dev, PTR_ERR(t->ps_south),
					     "invalid South PMGR window\n");
		t->block_start[T6001_PS_SOUTH] = res.start;
	}

	s->ps = t6000_map(s, "ps", &s->ps_res);
	t->ps_east = t6000_map(s, "ps-east", &ps_east);
	s->ps_aon = t6000_map(s, "ps-aon", &ps_aon);
	s->cpu_start = t6000_map(s, "cpu-start", &res);
	s->cluster = t6000_map(s, "cluster", &res);
	s->commit = t6000_map(s, "commit", &res);
	s->wdt = t6000_map(s, "wdt", &res);
	s->wake = t6000_map(s, "wake", &res);
	s->spmi = t6000_map(s, "spmi", &res);
	t->sep_pg = t6000_map(s, "sep-pg", &res);
	t->clkgen = t6000_map(s, "clkgen", &res);
	t->pll0 = t6000_map(s, "pll0", &res);
	t->dcs = t6000_map(s, "dcs", &res);
	t->apcie_q = t6000_map(s, "apcie-q", &res);
	t->ptd = t6000_map(s, "ptd", &res);
	if (IS_ERR(s->ps) || IS_ERR(t->ps_east) || IS_ERR(s->ps_aon) || IS_ERR(s->cpu_start) ||
	    IS_ERR(s->cluster) || IS_ERR(s->commit) || IS_ERR(s->wdt) || IS_ERR(s->wake) ||
	    IS_ERR(s->spmi) || IS_ERR(t->sep_pg) || IS_ERR(t->clkgen) || IS_ERR(t->pll0) ||
	    IS_ERR(t->dcs) || IS_ERR(t->apcie_q) || IS_ERR(t->ptd))
		return dev_err_probe(s->dev, -EINVAL,
				     "ps, ps-east, ps-aon, cpu-start, cluster, commit, wdt, wake, spmi, sep-pg, clkgen, pll0, dcs, apcie-q and ptd must all be mapped\n");
	t->block_start[T6000_PS] = s->ps_res.start;
	t->block_start[T6000_PS_EAST] = ps_east.start;
	t->block_start[T6000_PS_AON] = ps_aon.start;

	ret = apple_sleep_read_wake_sources(s);
	if (ret)
		return ret;

	for (i = 0; i < T6000_ACCS; i++) {
		t->acc[i] = t6000_map(s, acc_names[i], &res);
		if (IS_ERR(t->acc[i]))
			return dev_err_probe(s->dev, PTR_ERR(t->acc[i]), "no %s registers\n",
					     acc_names[i]);
	}
	for (a = 0; a < t->amccs; a++) {
		t->amcc[a] = t6000_map(s, amcc_names[a], &amcc);
		if (IS_ERR(t->amcc[a]))
			return dev_err_probe(s->dev, PTR_ERR(t->amcc[a]), "no %s registers\n",
					     amcc_names[a]);
		/* Keep optional DCS mappings on T6000. Require all 32 on T6001. */
		for (k = 0; k < T6000_DCS_PER_AMCC; k++) {
			t->dcs_block[a][k] = t6000_ioremap(s, amcc.start + T6000_DCS_BLOCK(k),
							   T6000_DCS_BLOCK_LEN);
			if (t->is_t6001 && !t->dcs_block[a][k])
				return dev_err_probe(s->dev, -ENOMEM, "cannot map AMCC%u DCS%u\n",
						     a, k);
		}
	}

	/*
	 * The blocks with no register entry here. Each is used only if it mapped, as the
	 * steps that write them say.
	 */
	for (i = 0; i < ARRAY_SIZE(t6000_disp_bridge_pa); i++)
		t->disp_bridge[i] = t6000_ioremap(s, t6000_disp_bridge_pa[i], T6000_BRIDGE_LEN);
	t->gfx_bridge = t6000_ioremap(s, T6000_GFX_BRIDGE_PA, T6000_BRIDGE_LEN);
	if (t->is_t6001) {
		for (i = 0; i < ARRAY_SIZE(t6001_south_bridge_pa); i++) {
			t->south_bridge[i] = t6000_ioremap(s, t6001_south_bridge_pa[i],
							   T6000_BRIDGE_LEN);
			if (!t->south_bridge[i])
				return dev_err_probe(s->dev, -ENOMEM, "cannot map bridge %#llx\n",
						     t6001_south_bridge_pa[i]);
		}
		t->disp2_gate = t6000_ioremap(s, T6001_DISP2_GATE_PA, 4);
		if (!t->disp2_gate)
			return dev_err_probe(s->dev, -ENOMEM, "cannot map the DISP2 TVM\n");
	}
	t->afr_gate = t6000_ioremap(s, T6000_AFR_GATE, 4);
	t->nub_clkgen = t6000_ioremap(s, T6000_NUB_CLKGEN_PA, 4);
	for (i = 0; i < ARRAY_SIZE(t6000_sio_stop_pa); i++)
		t->sio_stop[i] = t6000_ioremap(s, t6000_sio_stop_pa[i], 4);
	for (i = 0; i < ARRAY_SIZE(t6000_quiesce_zero_pa); i++)
		t->zero[i] = t6000_ioremap(s, t6000_quiesce_zero_pa[i], 4);
	for (j = 0; t->is_t6001 && j < ARRAY_SIZE(t6001_quiesce_zero_pa); j++, i++) {
		t->zero[i] = t6000_ioremap(s, t6001_quiesce_zero_pa[j], 4);
		if (!t->zero[i])
			return dev_err_probe(s->dev, -ENOMEM, "cannot map quiesce word %#llx\n",
					     t6001_quiesce_zero_pa[j]);
	}

	s->driver_down = devm_bitmap_zalloc(s->dev, resource_size(&s->ps_res) / 4, GFP_KERNEL);
	if (!s->driver_down)
		return -ENOMEM;

	if (t->is_t6001 && !t6001_pmp_powered(s))
		return dev_err_probe(s->dev, -EIO, "PMP or its SRAM unavailable\n");
	t->pmp_dapf = t6000_ioremap(s, T6000_PMP_DAPF,
				    T6000_PMP_DAPF_ENTRIES * T6000_PMP_DAPF_STRIDE);
	if (t->pmp_dapf) {
		for (i = 0; i < T6000_PMP_DAPF_ENTRIES; i++) {
			void __iomem *entry = t->pmp_dapf + i * T6000_PMP_DAPF_STRIDE;

			if (!(readl(entry) & T6000_PMP_DAPF_IN_USE))
				break;
			for (j = 0; j < T6000_PMP_DAPF_WORDS; j++)
				t->pmp_dapf_saved[i][j] = readl(entry + 4 * j);
		}
		t->pmp_dapf_n = i;
	}
	t->pmp_iorvbar = t6000_ioremap(s, T6000_PMP_IORVBAR, 8);
	if (t->pmp_iorvbar) {
		t->pmp_iorvbar_saved = readq(t->pmp_iorvbar);
		t->pmp_iorvbar_valid = true;
	}

	np = of_find_compatible_node(NULL, NULL, "apple,t6000-nco");
	if (np && !of_address_to_resource(np, 0, &res) &&
	    resource_size(&res) >= T6000_NCO_CHANNELS * T6000_NCO_STRIDE)
		t->nco = t6000_ioremap(s, res.start, T6000_NCO_CHANNELS * T6000_NCO_STRIDE);
	of_node_put(np);

	np = of_find_compatible_node(NULL, NULL, "apple,t6000-pmgr-misc");
	if (np && !of_address_to_resource(np, 0, &res))
		t->fabric_ps = t6000_ioremap(s, res.start, 4);
	of_node_put(np);

	ret = devm_add_action_or_reset(s->dev, t6000_domains_cleanup, NULL);
	if (ret)
		return ret;
	if (t->is_t6001) {
		ret = t6001_domains_init(s);
		if (ret)
			return dev_err_probe(s->dev, ret, "invalid T6001 PMGR domain graph\n");
	} else {
		t6000_domains_init(s);
	}

	ret = apple_sleep_alloc_books(s);
	if (ret)
		return ret;

	/*
	 * The AP pins' controller stays powered through the noirq phase: SEP answers its sleep
	 * request only with the GPIO domain on, and the commit lowers it.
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

	return 0;
}

/* @secs from now. Core wdt_wd1 saves WD1 at .begin and restores it at .end. */
static void t6000_wdt_arm(struct apple_sleep *s, unsigned int secs)
{
	apple_sleep_set_wd2(s, secs);
	dsb(sy);
}

/*
 * The L1 data cache written back by set and way, the EL02 timers masked, and the overrides
 * for a WFI without retention set, as XNU has them on T6000.
 */
static void t6000_deep_wfi_arm(void)
{
	u64 acc, cyc;

	if (is_kernel_in_hyp_mode()) {
		write_sysreg_s(0, SYS_CNTP_CTL_EL02);
		write_sysreg_s(0, SYS_CNTV_CTL_EL02);
	}

	acc = read_sysreg_s(T6000_ACC_OVRD);
	acc &= ~(T6000_ACC_PWR_DN_SRM | T6000_ACC_DIS_L2_FLUSH |
		 T6000_ACC_TRAIN_DOWN_LINK | T6000_ACC_POWER_DOWN_CPM);
	acc |= FIELD_PREP(T6000_ACC_PWR_DN_SRM, 3) |
	       FIELD_PREP(T6000_ACC_DIS_L2_FLUSH, 2) |
	       FIELD_PREP(T6000_ACC_TRAIN_DOWN_LINK, 3) |
	       FIELD_PREP(T6000_ACC_POWER_DOWN_CPM, 3) |
	       T6000_ACC_DIS_PIO_WFI | T6000_ACC_DEEP_SLEEP;

	cyc = read_sysreg_s(T6000_CYC_OVRD);
	cyc &= ~(T6000_CYC_WFI_MODE | T6000_CYC_IRQ_MODE | T6000_CYC_FIQ_MODE);
	cyc |= FIELD_PREP(T6000_CYC_WFI_MODE, 3) | T6000_CYC_DISABLE_WFI_RET;

	/*
	 * No return once SCTLR_EL1.C is clear: the write-back only reaches L2, so a stack pop
	 * with the data cache off could read stale DRAM before the WFI.
	 */
	asm volatile(
		"msr\tdaifset, #0xf\n\t"
		"mrs\tx3, sctlr_el1\n\t"
		"bic\tx3, x3, %[cbit]\n\t"
		"msr\tsctlr_el1, x3\n\t"
		"isb\n\t"
		"msr\tcsselr_el1, xzr\n\t"
		"isb\n\t"
		"mrs\tx3, ccsidr_el1\n\t"
		"and\tx4, x3, #7\n\t"
		"add\tx4, x4, #4\n\t"
		"ubfx\tx5, x3, #3, #10\n\t"
		"ubfx\tx6, x3, #13, #15\n\t"
		"clz\tw7, w5\n\t"
		"1:\n\t"
		"mov\tx8, x6\n\t"
		"2:\n\t"
		"lsl\tx9, x5, x7\n\t"
		"lsl\tx10, x8, x4\n\t"
		"orr\tx9, x9, x10\n\t"
		"dc\tcisw, x9\n\t"
		"subs\tx8, x8, #1\n\t"
		"b.ge\t2b\n\t"
		"subs\tx5, x5, #1\n\t"
		"b.ge\t1b\n\t"
		"dsb\tsy\n\t"
		"isb\n\t"
		"msr\tcntp_ctl_el0, xzr\n\t"
		"msr\tcntv_ctl_el0, xzr\n\t"
		"msr\ts3_1_c15_c0_0, xzr\n\t"
		"msr\ts3_5_c15_c6_0, %[acc]\n\t"
		"msr\ts3_5_c15_c5_0, %[cyc]\n\t"
		"isb\n\t"
		"mov\tx3, #1\n\t"
		"3:\n\t"
		"dsb\tsy\n\t"
		"isb\n\t"
		"wfi\n\t"
		"msr\ts3_5_c15_c1_1, x3\n\t"
		"b\t3b\n\t"
		:
		: [cbit] "i" (SCTLR_ELx_C), [acc] "r" (acc), [cyc] "r" (cyc)
		: "x3", "x4", "x5", "x6", "x7", "x8", "x9", "x10", "memory"
	);
	unreachable();
}

/*
 * Masked and drained once, before the timer: the shared commit's call after it then changes
 * nothing, and no IRQ latched before the mask stays asserted to break the final WFI loop.
 */
static void t6000_aic_mask_all(void)
{
	unsigned int i;

	if (t6000_sleep.aic_masked)
		return;
	aic_sleep_mask_all();
	for (i = 0; i < 64 && aic_sleep_ack(); i++)
		;
	write_sysreg_s(IPI_SR_PENDING, SYS_APL_IPI_SR_EL1);
	t6000_sleep.aic_masked = true;
}

static void t6000_aic_restore(void)
{
	if (!t6000_sleep.aic_masked)
		return;
	aic_sleep_restore();
	t6000_sleep.aic_masked = false;
}

/* The bridge's handshake, see T6000_BRIDGE_8014 */
static void t6000_bridge_quiesce(void __iomem *bridge)
{
	writel(1, bridge + T6000_BRIDGE_8014);
	writel(1, bridge + T6000_BRIDGE_82BC);
	writel(2, bridge + T6000_BRIDGE_82BC);
	writel(4, bridge + T6000_BRIDGE_82BC);
}

/* A device's request to the PMP set or cleared, and its acknowledgment waited for */
static int t6000_ptd_request(u64 request, bool on)
{
	void __iomem *ptd = t6000_sleep.ptd;
	u64 val = readq(ptd + T6000_PTD_PS_REQ_RD);

	writeq(on ? val | request : val & ~request, ptd + T6000_PTD_PS_REQ_WR);
	return readq_poll_timeout_atomic(ptd + T6000_PTD_PS_ACK_RD, val,
					 on ? val & request : !(val & request), 10, 200000);
}

/*
 * The GPU's way down: AFR and GFX up, GFX released from the PMP, the bridge quiesced, then
 * GFX and AFR lowered again.
 */
static void t6000_gfx_down(struct apple_sleep *s)
{
	struct t6000_sleep *t = &t6000_sleep;
	void __iomem *gfx = t->ps_east + T6000_PS_EAST_GFX;
	void __iomem *afr = s->ps + T6000_PS_AFR;
	void __iomem *afr_cluster = s->cluster + 4 * T6000_CLUSTER_AFR;
	bool gfx_on = true;
	u32 val;

	if (!t->gfx_bridge)
		return;

	t->afr_cluster_before = readl(afr_cluster);
	t->afr_cluster_valid = true;
	writel(CLUSTER_ON, afr_cluster);
	readl_poll_timeout_atomic(afr_cluster, val, val & CLUSTER_UP_DONE, 1, 50000);
	writel(CLUSTER_ON | CLUSTER_UP_DONE, afr_cluster);

	if (t->afr_gate)
		writel(1, t->afr_gate);
	writel(T6000_PS_WORD_MIN(false, 0xf, 4, 0, 0), afr);
	writel(T6000_PS_WORD_MIN(false, 0xf, 4, 0, 0xf), afr);
	writel(T6000_PS_WORD_MIN(true,  0xf, 4, 0, 0xf), afr);
	readl_poll_timeout_atomic(afr, val, FIELD_GET(PS_ACTUAL, val), 1, 50000);

	writel(T6000_PS_WORD(false, 0xf, 0, 0), gfx);
	writel(T6000_PS_WORD(false, 0xf, 0, 0xf), gfx);
	writel(T6000_PS_WORD(true,  0xf, 0, 0xf), gfx);

	t6000_ptd_request(T6000_PTD_REQ_GFX, true);

	if (readl_poll_timeout_atomic(gfx, val, FIELD_GET(PS_ACTUAL, val), 1, 50000))
		gfx_on = false;

	t6000_ptd_request(T6000_PTD_REQ_GFX, false);

	if (gfx_on && FIELD_GET(PS_ACTUAL, readl(gfx)))
		t6000_bridge_quiesce(t->gfx_bridge);

	writel(T6000_PS_WORD(false, 0xf, 0, 0xf), gfx);
	writel(T6000_PS_WORD(false, 0xf, PS_FLAGS, 0), gfx);
	readl_poll_timeout_atomic(gfx, val, !FIELD_GET(PS_ACTUAL, val), 1, 10000);

	writel(T6000_PS_WORD_MIN(false, 4,   4,   0, 0xf), afr);
	writel(T6000_PS_WORD_MIN(false, 0xf, 4,   PS_FLAGS, 0xf), afr);
	writel(T6000_PS_WORD_MIN(true,  0xf, 4,   0, 0xf), afr);
	writel(T6000_PS_WORD_MIN(true,  4,   0xf, T6000_PS_WAS_CLKGATED, 0xf), afr);
	writel(T6000_PS_WORD_MIN(false, 0xf, 0xf, T6000_PS_WAS_CLKGATED, 0xf), afr);
	writel(T6000_PS_WORD_MIN(false, 4,   4,   PS_FLAGS, 0), afr);
	readl_poll_timeout_atomic(afr, val, !FIELD_GET(PS_ACTUAL, val), 1, 10000);

	if (t->afr_gate)
		writel(0, t->afr_gate);
	writel(0, afr_cluster);
}

static int t6000_sleep_begin(struct apple_sleep *s)
{
	struct t6000_sleep *t = &t6000_sleep;

	if (t->is_t6001) {
		t->drain_polled = false;
		t->drain_timeouts = 0;
	}
	t->ptd_sleep_set = false;
	t->afr_cluster_valid = false;
	t->disp2_cluster_valid = false;
	if (s->dry_run)
		return 0;
	/* The display drivers power their domains off in their own suspend. */
	t6000_domains_save(true);
	t->ptd_sleep_saved = readl(t->ptd + T6000_PTD_SLEEP);
	writel(T6000_PTD_SLEEP_BEGIN, t->ptd + T6000_PTD_SLEEP);
	t->ptd_sleep_set = true;
	return 0;
}

/* SEP answers its sleep request only with the GPIO domain on. */
static void t6000_before_enclave(struct apple_sleep *s)
{
	sleep_ps_raise(s, T6000_PS_GPIO);
	sleep_note(s, 0x29);
}

/*
 * T6001's South display blocks (dispext2, dispext3) and its DISPLAY2 complex (cl[7]). Linux
 * leaves them uninitialised at boot while cl[7] reads 0x2f, so the complexes' step leaves
 * cl[7] BUSY (0x10) and the commit never completes. As macOS 27.2, without the South
 * AXI2AF setups: cl[7] and the DISP2 TVM up, dispext2
 * and dispext3 raised with PMP requests 29 and 30, dispext3 then dispext2 lowered (their
 * firmware's sub-domains, PMP request, CPU, bridge handshake while the front end has power,
 * front end), the TVM cleared, and cl[7] to 0.
 */
#define T6001_PSW(en, auto_st, min_st, flags, actual, target) \
	(((en) ? PS_AUTO_ENABLE : 0) | FIELD_PREP_CONST(T6000_PS_AUTO, (auto_st)) | \
	 FIELD_PREP_CONST(T6000_PS_MIN, (min_st)) | FIELD_PREP_CONST(PS_FLAGS, (flags)) | \
	 FIELD_PREP_CONST(PS_ACTUAL, (actual)) | FIELD_PREP_CONST(PS_TARGET, (target)))

static const struct t6001_south_disp {
	u16 fe, cpu0;
	u64 request;
	/* BE's children, BE and DSC: off in this order, before the CPU and front end */
	u16 sub[6];
} t6001_south_disp[2] = {
	{ 0x1d0, 0x1e8, BIT_ULL(29), { 0x208, 0x1e0, 0x1f0, 0x1f8, 0x200, 0x1d8 } },
	{ 0x210, 0x228, BIT_ULL(30), { 0x248, 0x220, 0x230, 0x238, 0x240, 0x218 } },
};

/* The sub-domains whose off word keeps an auto state of on */
static const bool t6001_south_sub_auto[6] = { false, false, true, true, true, false };

static void t6001_south_disp_raise(struct t6000_sleep *t, unsigned int n, u32 *stuck)
{
	const struct t6001_south_disp *sd = &t6001_south_disp[n];
	void __iomem *fe = t->ps_south + sd->fe, *cpu = t->ps_south + sd->cpu0;
	u32 val;

	writel(T6001_PSW(0, 0, 0, 0, 0, 0xf), fe);
	if (readl_poll_timeout_atomic(fe, val, FIELD_GET(PS_ACTUAL, val) == 0xf, 1, 50000))
		*stuck |= BIT(4 * n + 1);
	writel(T6001_PSW(1, 0, 0, 0, 0, 0xf), fe);
	writel(T6001_PSW(0, 0xf, 4, 0, 0, 0), cpu);
	writel(T6001_PSW(0, 0xf, 4, 0, 0, 0xf), cpu);
	writel(T6001_PSW(1, 0xf, 4, 0, 0, 0xf), cpu);
	if (t6000_ptd_request(sd->request, true))
		*stuck |= BIT(4 * n + 2);
	if (readl_poll_timeout_atomic(cpu, val, FIELD_GET(PS_ACTUAL, val) == 0xf, 1, 50000))
		*stuck |= BIT(4 * n + 3);
}

static void t6001_south_disp_lower(struct t6000_sleep *t, unsigned int n, u32 *stuck)
{
	const struct t6001_south_disp *sd = &t6001_south_disp[n];
	void __iomem *fe = t->ps_south + sd->fe, *cpu = t->ps_south + sd->cpu0;
	unsigned int i;
	u32 val;

	for (i = 0; i < ARRAY_SIZE(sd->sub); i++) {
		void __iomem *r = t->ps_south + sd->sub[i];

		writel(T6001_PSW(0, 0, 0, 3, 0, 0) |
		       (t6001_south_sub_auto[i] ? FIELD_PREP_CONST(T6000_PS_AUTO, 0xf) : 0), r);
		if (readl_poll_timeout_atomic(r, val, !FIELD_GET(PS_ACTUAL, val), 1, 10000))
			*stuck |= BIT(8 + 8 * n + i);
	}
	if (t6000_ptd_request(sd->request, false))
		*stuck |= BIT(8 + 8 * n + 6);
	writel(T6001_PSW(0, 0xf, 4, 0, 0xf, 0xf), cpu);
	writel(T6001_PSW(0, 0xf, 4, 3, 0xf, 0), cpu);
	if (readl_poll_timeout_atomic(cpu, val, !FIELD_GET(PS_ACTUAL, val), 1, 10000))
		*stuck |= BIT(8 + 8 * n + 7);
	if (t->south_bridge[n] && FIELD_GET(PS_ACTUAL, readl(fe)))
		t6000_bridge_quiesce(t->south_bridge[n]);
	writel(T6001_PSW(0, 0, 0, 3, 0xf, 0), fe);
	if (readl_poll_timeout_atomic(fe, val, !FIELD_GET(PS_ACTUAL, val), 1, 10000))
		*stuck |= BIT(24 + n);
}

/*
 * Returns -ETIMEDOUT if a South display word, a PTD request or cl[7] did not settle: the
 * caller stops before the commit, which would otherwise wait on it until the watchdog.
 */
static int t6001_sleep_disp2_down(struct apple_sleep *s, struct t6000_sleep *t)
{
	void __iomem *cl7;
	u32 val, pre, stuck = 0;

	if (!t->is_t6001 || !t->ps_south || !t->disp2_gate || !s->cluster || !t->ptd)
		return 0;
	cl7 = s->cluster + 4 * T6001_CLUSTER_DISPLAY2;
	pre = readl(cl7);
	/* The commit reads cl[7] at 0 after this: the wake puts back this value instead. */
	t->disp2_cluster_before = pre;
	t->disp2_cluster_valid = true;
	writel(CLUSTER_ON, cl7);
	if (readl_poll_timeout_atomic(cl7, val, val & CLUSTER_UP_DONE, 1, 50000))
		stuck |= BIT(0);
	writel(CLUSTER_ON | CLUSTER_UP_DONE, cl7);
	writel(1, t->disp2_gate);
	readl(t->disp2_gate);

	t6001_south_disp_raise(t, 0, &stuck);
	t6001_south_disp_raise(t, 1, &stuck);
	t6001_south_disp_lower(t, 1, &stuck);
	t6001_south_disp_lower(t, 0, &stuck);

	writel(0, t->disp2_gate);
	readl(t->disp2_gate);
	writel(0, cl7);
	if (readl_poll_timeout_atomic(cl7, val, !(val & T6000_CLUSTER_PS_BUSY), 1, 10000))
		stuck |= BIT(31);
	t->disp2_down_after = val;
	t->disp2_down_stuck = stuck;
	t->disp2_down_fe[0] = readl(t->ps_south + 0x1d0);
	t->disp2_down_fe[1] = readl(t->ps_south + 0x1e8);
	t->disp2_down_fe[2] = readl(t->ps_south + 0x210);
	t->disp2_down_fe[3] = readl(t->ps_south + 0x228);
	t->disp2_down_report = true;
	return stuck ? -ETIMEDOUT : 0;
}

static void t6001_report_disp2(struct apple_sleep *s, struct t6000_sleep *t)
{
	if (t->disp2_down_report)
		dev_info(s->dev, "T6001: disp2 down: cl7 %#x -> %#x, stuck %#x, e2 %#x/%#x, e3 %#x/%#x\n",
			 t->disp2_cluster_before, t->disp2_down_after, t->disp2_down_stuck,
			 t->disp2_down_fe[0], t->disp2_down_fe[1], t->disp2_down_fe[2],
			 t->disp2_down_fe[3]);
	if (t->disp2_wake_report)
		dev_info(s->dev, "T6001: disp2 wake: cl7 back to %#x (before %#x)\n",
			 t->disp2_wake_after, t->disp2_wake_before);
	t->disp2_down_report = false;
	t->disp2_wake_report = false;
}

static int t6000_sleep_display_off(struct apple_sleep *s)
{
	struct t6000_sleep *t = &t6000_sleep;
	unsigned int k, i;
	u32 val, stuck = 0;
	int ret;

	/* Before anything in .enter touches the hardware */
	t6000_wdt_arm(s, 20);

	/* As macOS: SEP gets up to 5 s to power-gate after its sleep request's answer. */
	if (apple_sleep_enclave.stop) {
		void __iomem *sep_ps = t->ps_east + T6000_PS_EAST_SEP;

		sleep_note(s, 0x2a);
		if (readl_poll_timeout_atomic(sep_ps, val, !FIELD_GET(PS_ACTUAL, val), 100,
					      5000000))
			t->incomplete |= T6000_INCOMPLETE_SEP;
		sleep_note(s, 0x2b);
	}

	/* Every PMGR domain as the drivers left it, before the steps below lower any */
	t6000_domains_save(false);
	t->afr_saved = readl(s->ps + T6000_PS_AFR);

	/* The internal display's coprocessor, if its driver left it powered: its CPU off */
	if (s->display[0].asc &&
	    FIELD_GET(PS_ACTUAL, readl(t6000_ps_reg(s, t6000_disp_ps[2])))) {
		writel(readl(s->display[0].asc + ASC_CPU_CONTROL) & ~ASC_CPU_CONTROL_RUN,
		       s->display[0].asc + ASC_CPU_CONTROL);
		dsb(sy);
	}

	t6000_wdt_arm(s, 35);
	t6000_gfx_down(s);
	t6000_wdt_arm(s, 50);

	for (k = 0; k < ARRAY_SIZE(t6000_disp_ps); k++) {
		void __iomem *reg, *fe, *bridge;
		unsigned int disp;
		bool cpu;

		i = t6000_disp_order[k];
		disp = i / 2;
		cpu = !(i & 1);
		reg = t6000_ps_reg(s, t6000_disp_ps[i]);
		fe = t6000_ps_reg(s, t6000_disp_ps[i | 1]);
		bridge = t->disp_bridge[disp];

		/* dispext0 is brought up first: its front end if it is off, then its CPU */
		if (i == 0) {
			if (!FIELD_GET(PS_ACTUAL, readl(fe)))
				sleep_ps_raise_start(s, T6000_PS_DISPEXT0_FE);
			if (FIELD_GET(PS_ACTUAL, readl(reg)) != 0xf)
				sleep_ps_raise_start(s, T6000_PS_DISPEXT0_CPU0);
		}
		/* A front end that is off has no bridge to quiesce. */
		if (bridge && !FIELD_GET(PS_ACTUAL, readl(fe)))
			bridge = NULL;

		if (cpu) {
			t6000_ptd_request(t6000_disp_request[disp], false);
			writel(T6000_PS_WORD_MIN(false, 0xf, 4, 0, 0xf), reg);
			writel(T6000_PS_WORD_MIN(false, 0xf, 4, PS_FLAGS, 0), reg);
		} else {
			if (bridge)
				t6000_bridge_quiesce(bridge);
			writel(T6000_PS_WORD(false, 0, PS_FLAGS, 0), reg);
		}
		if (readl_poll_timeout_atomic(reg, val, !FIELD_GET(PS_ACTUAL, val), 1, 10000))
			stuck |= BIT(i);
	}
	/* Past the enclave's stop: the caller cannot refuse the sleep any more, and stops here. */
	if (stuck) {
		dev_err(s->dev, "T6000: display power words still on (mask %#x)\n", stuck);
		return -EBUSY;
	}
	if (t->is_t6001) {
		ret = t6001_sleep_disp2_down(s, t);
		if (ret) {
			dev_err(s->dev, "T6001: disp2 down did not settle: cl7 %#x -> %#x, stuck %#x\n",
				t->disp2_cluster_before, t->disp2_down_after,
				t->disp2_down_stuck);
			return ret;
		}
	}
	t6000_wdt_arm(s, 80);
	return 0;
}

/*
 * A display coprocessor's CPU domain off and on again with the system running, for
 * apple_sleep_display_power_cycle(): @np's, whose words are pair @pair of t6000_disp_ps[]. Its
 * word goes off as the entry writes it and comes back to the word it holds now, in the wake's
 * order: the target with AUTO_ENABLE off until it reads full power, then AUTO_ENABLE. The
 * front end stays on.
 *
 * The coprocessor's request to the PMP is withdrawn meanwhile, as at the entry: the PMP
 * takes a block whose request it holds as running. It goes through the report's driver,
 * which serializes it with the requests other devices make at this point.
 *
 * Returns -EIO if the domain is not on at the end: what is behind it may have no power. Any
 * other error leaves it on.
 */
static int t6000_disp_cycle(struct apple_sleep *s, struct device_node *np, unsigned int pair)
{
	/* Its power domain where that is its report entry: any other node has no request. */
	struct device_node *request __free(device_node) =
		of_parse_phandle(np, "power-domains", 0);
	void __iomem *reg = t6000_ps_reg(s, t6000_disp_ps[2 * pair]);
	u32 was, val;
	int ret, back;

	was = readl(reg);
	/* Not on to begin with: nothing to cycle. */
	if (FIELD_GET(PS_TARGET, was) != FIELD_MAX(PS_TARGET))
		return -EIO;

	ret = request ? apple_pmp_report_entry_request(request, false) : 0;
	if (ret) {
		apple_pmp_report_entry_request(request, true);
		return ret;
	}

	writel(T6000_DISP_CPU_WORD_MANUAL, reg);
	writel(T6000_DISP_CPU_WORD_OFF, reg);
	ret = readl_poll_timeout_atomic(reg, val, !FIELD_GET(PS_ACTUAL, val), 1,
					T6000_DISP_OFF_TIMEOUT_US);

	writel(was & ~(T6000_PS_LATCHES | PS_ACTUAL | PS_AUTO_ENABLE), reg);
	back = readl_poll_timeout_atomic(reg, val,
					 FIELD_GET(PS_ACTUAL, val) == FIELD_GET(PS_TARGET, was),
					 10, T6000_DISP_ON_TIMEOUT_US);
	if (back) {
		dev_err(s->dev, "T6000: display coprocessor power word not back on: %#x (was %#x)\n",
			val, was);
		if (request)
			apple_pmp_report_entry_request(request, true);
		return -EIO;
	}
	if (was & PS_AUTO_ENABLE)
		writel(was & ~(T6000_PS_LATCHES | PS_ACTUAL), reg);

	back = request ? apple_pmp_report_entry_request(request, true) : 0;
	if (back)
		dev_warn(s->dev, "T6000: the PMP did not take the display's request again: %d\n",
			 back);
	return ret ?: back;
}

/* disp0, entry 0 of apple,display-coprocessors */
static int t6000_display_cycle(struct apple_sleep *s, unsigned int display)
{
	if (display)
		return -EOPNOTSUPP;
	return t6000_disp_cycle(s, s->display[0].np, T6000_DISP0_CPU / 2);
}

/*
 * dispext0 or dispext1, which are not apple,display-coprocessors: known by their reset, the
 * PMGR word of their CPU domain, being that word of t6000_disp_ps[] in the profile's block.
 * -ENODEV for any other node; nothing was written then.
 */
static int t6000_display_cycle_node(struct apple_sleep *s, struct device_node *np)
{
	struct t6000_sleep *t = &t6000_sleep;
	struct device_node *ps __free(device_node) = of_parse_phandle(np, "resets", 0);
	struct device_node *pmgr __free(device_node) = ps ? of_get_parent(ps) : NULL;
	struct resource res;
	unsigned int pair;
	u32 off;

	if (!pmgr || of_property_read_u32(ps, "reg", &off) || of_address_to_resource(pmgr, 0, &res))
		return -ENODEV;
	for (pair = 0; pair < ARRAY_SIZE(t6000_disp_request); pair++) {
		struct t6000_ps_word cpu = t6000_disp_ps[2 * pair];

		if (2 * pair != T6000_DISP0_CPU &&
		    t->block_start[cpu.block] + cpu.offset == res.start + off)
			return t6000_disp_cycle(s, np, pair);
	}
	return -ENODEV;
}

/*
 * Require a complete, unchanged boot snapshot before commit. Only on wake
 * may a previously active entry or the reset vector need restoring.
 */
static bool t6001_pmp_matches(struct t6000_sleep *t, bool allow_lost)
{
	unsigned int i, j;
	u64 vector;

	if (!t->pmp_iorvbar || !t->pmp_iorvbar_valid ||
	    !(t->pmp_iorvbar_saved & T6000_PMP_IORVBAR_VALID) ||
	    !t->pmp_dapf || !t->pmp_dapf_n || t->pmp_dapf_n > T6000_PMP_DAPF_ENTRIES)
		return false;
	vector = readq(t->pmp_iorvbar);
	if (vector != t->pmp_iorvbar_saved && (!allow_lost || (vector & T6000_PMP_IORVBAR_VALID)))
		return false;
	for (i = 0; i < T6000_PMP_DAPF_ENTRIES; i++) {
		void __iomem *entry = t->pmp_dapf + i * T6000_PMP_DAPF_STRIDE;
		u32 control = readl(entry);

		if (i >= t->pmp_dapf_n) {
			if (control & T6001_PMP_DAPF_ENABLE)
				return false;
			continue;
		}
		if (!(t->pmp_dapf_saved[i][0] & T6000_PMP_DAPF_IN_USE))
			return false;
		if (allow_lost && !(control & T6001_PMP_DAPF_ENABLE))
			continue;
		if (control != t->pmp_dapf_saved[i][0])
			return false;
		for (j = 1; j < T6000_PMP_DAPF_WORDS; j++)
			if (readl(entry + 4 * j) != t->pmp_dapf_saved[i][j])
				return false;
	}
	return true;
}

static int t6001_pmp_check(struct apple_sleep *s)
{
	struct t6000_sleep *t = &t6000_sleep;
	struct apple_sleep_coproc *pmp = NULL;
	unsigned int i;

	t->pmp = NULL;
	for (i = 0; i < SLEEP_COPROCS; i++) {
		struct apple_sleep_coproc *c = &apple_sleep_coprocs[i];

		if (!c->dev || !of_device_is_compatible(c->dev->of_node, "apple,t6000-pmp-v2"))
			continue;
		if (pmp || !c->ready || c->stopped || c->wake_err || !c->asc || !c->last_stop)
			return -EBUSY;
		pmp = c;
	}
	if (!pmp)
		return -ENODEV;
	if (!t6001_pmp_powered(s) || !t6001_pmp_matches(t, false))
		return -EIO;
	t->pmp = pmp;
	return 0;
}

/*
 * Before SEP, reading only: a complex in a transition or a domain that keeps one on would
 * be committed into as a kept complex. Refuse while every step can still be undone.
 */
static int t6001_precommit_check(struct apple_sleep *s)
{
	struct t6000_sleep *t = &t6000_sleep;
	const struct t6000_ps_word *word;
	unsigned int i;
	u32 val;

	for (i = 0; i < T6000_CLUSTERS; i++) {
		if (!(t->clusters_valid & BIT(i)) || (T6000_CLUSTERS_CPU & BIT(i)))
			continue;
		if (readl_poll_timeout_atomic(s->cluster + 4 * i, val,
					      !(val & T6000_CLUSTER_PS_BUSY), 1, 10000)) {
			dev_warn(s->dev, "T6001: complex %u busy: cluster+%#x reads %#x\n",
				 i, 4 * i, val);
			return -EBUSY;
		}
	}

	for (i = 0; i < ARRAY_SIZE(t6001_precommit_words); i++) {
		if (!(t->clusters_valid & BIT(t6001_precommit_words[i].cluster)))
			continue;
		for (word = t6001_precommit_words[i].words; word->offset; word++) {
			val = readl(t6000_ps_reg(s, *word));
			if (!FIELD_GET(PS_ACTUAL, val))
				continue;
			dev_warn(s->dev, "T6001: complex %u held: %s word %s+%#x reads %#x\n",
				 t6001_precommit_words[i].cluster, t6001_precommit_words[i].what,
				 t6001_block_names[word->block], word->offset, val);
			return -EBUSY;
		}
	}
	return 0;
}

static int t6000_sleep_final_check(struct apple_sleep *s)
{
	if (t6000_sleep.is_t6001) {
		int ret = t6001_precommit_check(s);

		if (!ret)
			ret = t6001_pmp_check(s);
		if (ret)
			return ret;
	}

	/*
	 * An armed IRQ or FIQ that arrived after local interrupts were disabled would
	 * otherwise race the irreversible SEP/display/SMC/PMP stops and keep the final WFI
	 * from powering the boot core down. Refuse while every step is still reversible.
	 */
	if (read_sysreg(isr_el1) & (PSR_I_BIT | PSR_F_BIT))
		return -EBUSY;
	t6000_wdt_arm(s, 90);
	return 0;
}

static void t6000_sleep_prepare_regs(struct apple_sleep *s)
{
	struct t6000_sleep *t = &t6000_sleep;
	unsigned int i, n;
	u64 val;

	/* A hang in the PMP's or the SMC's last steps or in the quiesce resets the SoC. */
	t6000_wdt_arm(s, 100);
	sleep_note(s, 0x70);

	for (i = 0; i < ARRAY_SIZE(t6000_aon_commit_off); i++)
		t->aon_saved[i] = readl(s->ps_aon + t6000_aon_commit_off[i].offset);
	t->aon_saved_valid = true;

	/*
	 * Only a SEP that took its sleep request in this entry gives the sequencer the power
	 * gate it waits for. An idle, running SEP reads an actual state of 0 as well.
	 */
	t->sep_pg_saved = readl(t->sep_pg);
	t->sep_pg_cleared = !apple_sleep_enclave.stop && (t->sep_pg_saved & T6000_SEP_PG_WAIT);
	if (t->sep_pg_cleared)
		writel(t->sep_pg_saved & ~T6000_SEP_PG_WAIT, t->sep_pg);

	sleep_note(s, 0x71);
	/* The PMP's sleep tail, right before the coprocessors' last stop idles it */
	t->ptd_req_saved = readq(t->ptd + T6000_PTD_PS_REQ_RD);
	writeq(0, t->ptd + T6000_PTD_PS_REQ_WR);
	readq_poll_timeout_atomic(t->ptd + T6000_PTD_PS_ACK_RD, val, !(u32)val, 100, 200000);
	for (i = 0; i < 4; i++)
		t->dvfs_saved[i] = readq(t->ptd + T6000_PTD_DVFS_RD(i));
	/* All four twice, the sleep word, then the first three once more */
	for (n = 0; n < 2; n++)
		for (i = 0; i < 4; i++)
			writeq(T6000_PTD_DVFS_IDLE, t->ptd + T6000_PTD_DVFS_WR(i));
	writel(T6000_PTD_SLEEP_COMMIT, t->ptd + T6000_PTD_SLEEP);
	for (i = 0; i < 3; i++)
		writeq(T6000_PTD_DVFS_IDLE, t->ptd + T6000_PTD_DVFS_WR(i));
	t->ptd_written = true;
	sleep_note(s, 0x72);
}

static void t6000_sleep_undo_regs(struct apple_sleep *s)
{
	struct t6000_sleep *t = &t6000_sleep;

	if (t->sep_pg_cleared) {
		writel(t->sep_pg_saved, t->sep_pg);
		t->sep_pg_cleared = false;
	}
}

static bool t6000_gate_off(struct apple_sleep *s, const struct t6000_ps_word *word)
{
	for (; word->offset; word++)
		if (FIELD_GET(PS_ACTUAL, readl(t6000_ps_reg(s, *word))))
			return false;
	return true;
}

/* A complex's target goes off only with every domain it powers reading off. */
static bool t6000_cluster_gate_ok(struct apple_sleep *s, unsigned int cluster)
{
	const struct t6000_ps_word *word;

	if (t6000_sleep.is_t6001) {
		switch (cluster) {
		case T6001_CLUSTER_ANE1:
			return t6000_gate_off(s, t6001_gate_ane1);
		case T6001_CLUSTER_DISPLAY2:
			return t6000_gate_off(s, t6001_gate_display2);
		case T6000_CLUSTER_AFR:
		case T6000_CLUSTER_AVEMSR:
			if (!t6000_gate_off(s, t6001_gate_media))
				return false;
			break;
		}
	}

	switch (cluster) {
	case T6000_CLUSTER_ANE0:
		word = t6000_gate_ane0;
		break;
	case T6000_CLUSTER_AFR:
		word = t6000_gate_afr;
		break;
	case T6000_CLUSTER_DISPLAY:
		word = t6000_gate_display;
		break;
	case T6000_CLUSTER_AVEMSR:
		word = t6000_gate_avemsr;
		break;
	default:
		return true;
	}

	return t6000_gate_off(s, word);
}

static bool t6000_dcs_set(u32 state)
{
	void __iomem *dcs = t6000_sleep.dcs;
	u32 val = readl(dcs);

	writel((val & ~T6000_DCS_PS_TARGET) | FIELD_PREP(T6000_DCS_PS_TARGET, state), dcs);
	return !readl_poll_timeout_atomic(dcs, val, !(val & T6000_DCS_PS_BUSY), 1, 8000);
}

/*
 * The fields of a dcs_* word that are compared with its first sleep's: the state it has
 * reached only while it isn't automatic in both.
 */
static u32 t6000_dcs_word_mask(u32 a, u32 b)
{
	u32 mask = PS_TARGET | PS_ACTUAL | PS_DEV_DISABLE | T6000_PS_MIN | PS_AUTO_ENABLE;

	if (a & b & PS_AUTO_ENABLE)
		mask &= ~PS_ACTUAL;
	return mask;
}

/*
 * The dcs_* words before the commit: the wake waits for each to reach 0. The first sleep
 * clears a minimum state and keeps what each word reads; later sleeps put a differing word
 * back to that.
 */
static void t6000_dcs_words_commit(void)
{
	struct t6000_sleep *t = &t6000_sleep;
	unsigned int i;
	u32 val, ref;

	for (i = 0; i < t->ndomains; i++) {
		struct t6000_domain *d = &t6000_domains[i];

		if (strncmp(d->name, "dcs_", 4))
			continue;
		val = readl(d->reg);
		if (!t->dcs_ref_taken) {
			if (val & T6000_PS_MIN) {
				writel(val & ~(T6000_PS_MIN | T6000_PS_RESET | PS_FLAGS), d->reg);
				udelay(100);
				t->dcs_floors++;
				val = readl(d->reg);
			}
			d->commit_ref = val;
			continue;
		}
		ref = d->commit_ref;
		if (!((val ^ ref) & t6000_dcs_word_mask(val, ref)) || (ref & T6000_PS_MIN))
			continue;
		writel((val & ~(PS_TARGET | PS_AUTO_ENABLE | T6000_PS_MIN | T6000_PS_RESET |
				PS_FLAGS)) |
		       (ref & (PS_TARGET | PS_AUTO_ENABLE | T6000_PS_MIN)), d->reg);
		udelay(100);
		if (!t->dcs_changed++) {
			t->dcs_changed_first = d;
			t->dcs_changed_was = val;
		}
	}
	t->dcs_ref_taken = true;
}

/* A channel enabled for the commit; every word as it was, for the wake */
static void t6000_nco_enable(void)
{
	struct t6000_sleep *t = &t6000_sleep;
	unsigned int ch, w;

	if (!t->nco)
		return;
	for (ch = 0; ch < T6000_NCO_CHANNELS; ch++) {
		void __iomem *chan = t->nco + ch * T6000_NCO_STRIDE;

		for (w = 0; w < T6000_NCO_WORDS; w++)
			t->nco_saved[ch][w] = readl(chan + 4 * w);
		if (!(t->nco_saved[ch][T6000_NCO_CTRL] & T6000_NCO_CTRL_ENABLE))
			writel(t->nco_saved[ch][T6000_NCO_CTRL] | T6000_NCO_CTRL_ENABLE,
			       chan + T6000_NCO_CTRL);
	}
	t->nco_saved_valid = true;
}

/* The control word with the enable off, the other four words, then the control word */
static void t6000_nco_restore(void)
{
	struct t6000_sleep *t = &t6000_sleep;
	unsigned int ch, w;

	if (!t->nco_saved_valid)
		return;
	t->nco_saved_valid = false;
	for (ch = 0; ch < T6000_NCO_CHANNELS; ch++) {
		void __iomem *chan = t->nco + ch * T6000_NCO_STRIDE;

		writel(t->nco_saved[ch][T6000_NCO_CTRL] & ~T6000_NCO_CTRL_ENABLE,
		       chan + T6000_NCO_CTRL);
		for (w = 1; w < T6000_NCO_WORDS; w++)
			writel(t->nco_saved[ch][w], chan + 4 * w);
		writel(t->nco_saved[ch][T6000_NCO_CTRL], chan + T6000_NCO_CTRL);
	}
}

/*
 * Final PMGR, clock, fabric p-state and SIO commit programming immediately before the S2R
 * timer. Only domains and muxes whose state differs from the running system are written.
 */
static void t6000_commit_late_state(struct apple_sleep *s)
{
	struct t6000_sleep *t = &t6000_sleep;
	unsigned int i;
	u32 val;

	writel(T6000_PS_WORD(true, 0xf, 0, 0xf), t->ps_east + T6000_PS_EAST_AFNC2_LW1);
	writel(T6000_PS_WORD(true, 0xf, 0, 0xf), t->ps_east + T6000_PS_EAST_SIO);
	udelay(2000);

	/*
	 * The HDMI PHY's ATC3_USB, still on: the HDMI display coprocessor keeps its PHY on
	 * the wakeup path through the noirq phase, and the domain is marked for that. The
	 * coprocessor is down by now. Lowered before its parents below: kept on while they
	 * lose power, it comes back with them unusable, and the PHY's first register access
	 * at the resume stalls. Not restored here, ahead of ATC3_COMMON: genpd still has it
	 * on, so the PMGR driver's resync raises it after its parents at the resume.
	 */
	writel(T6000_PS_WORD(false, 0, PS_FLAGS, 0), s->ps_aon + T6000_PS_AON_ATC3_USB);

	for (i = 0; i < ARRAY_SIZE(t6000_aon_commit_off); i++)
		writel(t6000_aon_commit_off[i].value,
		       s->ps_aon + t6000_aon_commit_off[i].offset);

	for (i = 0; i < ARRAY_SIZE(t6000_ps_commit_state); i++)
		writel(t6000_ps_commit_state[i].value,
		       t6000_block(s, t6000_ps_commit_state[i].block) +
		       t6000_ps_commit_state[i].offset);
	for (i = 0; t->is_t6001 && i < ARRAY_SIZE(t6001_ps_commit_state); i++)
		writel(t6001_ps_commit_state[i].value,
		       t6000_block(s, t6001_ps_commit_state[i].block) +
		       t6001_ps_commit_state[i].offset);

	for (i = 0; i < ARRAY_SIZE(t6000_clkgen_late_mux); i++) {
		void __iomem *reg = t->clkgen + t6000_clkgen_late_mux[i].offset;

		t->late_mux_saved[i] = readl(reg);
		writel(t6000_clkgen_late_mux[i].value, reg);
		readl_poll_timeout_atomic(reg, val, !(val & T6000_CLKGEN_MUX_BUSY), 1, 8000);
	}

	if (t->nub_clkgen) {
		t->nub_clkgen_saved = readl(t->nub_clkgen);
		writel(T6000_NUB_CLKGEN_SLEEP, t->nub_clkgen);
		readl_poll_timeout_atomic(t->nub_clkgen, val,
					  !(val & T6000_CLKGEN_MUX_BUSY), 1, 8000);
	}

	if (t->fabric_ps) {
		t->fabric_ps_saved = readl(t->fabric_ps);
		writel(SOC_SLEEP_STATE, t->fabric_ps);
		sleep_perf_wait(t->fabric_ps, SOC_SLEEP_STATE);
	}
	udelay(2000);

	writel(T6000_PS_WORD(false, 0xf, 0, 0xf), t->ps_east + T6000_PS_EAST_SIO_CPU);
	if (!readl_poll_timeout_atomic(t->ps_east + T6000_PS_EAST_SIO_CPU, val,
				       FIELD_GET(PS_ACTUAL, val) == 0xf, 1, 2000)) {
		for (i = 0; i < ARRAY_SIZE(t6000_sio_stop_pa); i++)
			if (t->sio_stop[i])
				writel(0, t->sio_stop[i]);
	}

	writel(0, s->ps + T6000_PS_PCIE0_REF);
	writel(0, s->ps + T6000_PS_APCIE_GP_SYS);

	for (i = 0; i < ARRAY_SIZE(t6000_clkgen_off_mux); i++) {
		void __iomem *reg = t->clkgen + t6000_clkgen_off_mux[i];

		t->off_mux_saved[i] = readl(reg);
		writel(0, reg);
		if (readl_poll_timeout_atomic(reg, val, !(val & T6000_CLKGEN_MUX_BUSY), 1, 100))
			t->incomplete |= T6000_INCOMPLETE_LATE_MUX;
	}
	udelay(100);
	t->late_state_saved = true;
}

static void t6000_sleep_commit_regs(struct apple_sleep *s)
{
	struct t6000_sleep *t = &t6000_sleep;
	unsigned int a, i, r, n;
	u32 val;
	u64 qval;

	sleep_note(s, 0x73);

	/* The halted PMP and its SRAM down, so the memory clock and the sequencer can follow */
	sleep_ps_lower(s, T6000_PS_PMP);
	if (sleep_ps_wait_off(s, T6000_PS_PMP))
		t->incomplete |= T6000_INCOMPLETE_PMP;
	sleep_ps_lower(s, T6000_PS_PMS_SRAM);
	if (sleep_ps_wait_off(s, T6000_PS_PMS_SRAM))
		t->incomplete |= T6000_INCOMPLETE_PMS_SRAM;

	/* 1. The memory controllers: enable DCS low-power gating, then drain */
	t->mcc_done = true;
	for (a = 0; a < t->amccs; a++)
		for (i = 0; i < T6000_DCS_PER_AMCC; i++)
			if (t->dcs_block[a][i]) {
				t->dcs_ctl_saved[a][i] =
					readl(t->dcs_block[a][i] + T6000_DCS_CTL);
				writel(t->dcs_ctl_saved[a][i] | T6000_DCS_CTL_LP,
				       t->dcs_block[a][i] + T6000_DCS_CTL);
			}
	/*
	 * Latch the boot-configured SLC way count on the first sleep so a
	 * failed wake restore cannot overwrite it with zero on the next cycle.
	 */
	for (a = 0; a < t->amccs; a++)
		if (!t->slc_ways[a])
			t->slc_ways[a] = readl(t->amcc[a] + T6000_SLC_WAYS);
	for (a = 0; a < t->amccs; a++)
		writel(1, t->amcc[a] + T6000_AMCC_BCAST);
	for (a = 0; a < t->amccs; a++)
		writel(0, t->amcc[a] + T6000_SLC_WAYS);
	for (a = 0; a < t->amccs; a++)
		writel(0, t->amcc[a] + T6000_AMCC_BCAST);
	/* After commit: record only. Do not log, retry or change the sequence. */
	for (a = 0; a < t->amccs; a++)
		if (readl_poll_timeout_atomic(t->amcc[a] + T6000_SLC_STATUS, val,
					      !val, 1, T6000_SLC_TIMEOUT_US) &&
		    t->is_t6001)
			t->drain_timeouts |= BIT(a);
	if (t->is_t6001)
		t->drain_polled = t->amccs == T6001_AMCCS;

	/* 2. The error handlers, counters and voltage monitors */
	t->zeros_done = true;
	for (i = 0; i < ARRAY_SIZE(t->zero); i++) {
		if (!t->zero[i])
			continue;
		t->zero_saved[i] = readl(t->zero[i]);
		writel(0, t->zero[i]);
	}

	sleep_note(s, 0x74);
	/* 3. The PCIe bridge */
	t->apcie_done = true;
	t->apcie_saved[0] = readl(t->apcie_q + T6000_BRIDGE_8014);
	t->apcie_saved[1] = readl(t->apcie_q + T6000_BRIDGE_82BC);
	t6000_bridge_quiesce(t->apcie_q);

	sleep_note(s, 0x75);
	/* 4. The CPU complexes: counters and throttlers off, the PLL relock, APSC */
	t->acc_done = true;
	for (i = 0; i < T6000_ACCS; i++) {
		for (r = 0; r < T6000_ACCR_DVFS; r++) {
			void __iomem *reg = t->acc[i] + t6000_acc_regs[r];

			t->acc_saved[i][r] = readq(reg);
			writeq(t->acc_saved[i][r] & ~t6000_acc_enable[r], reg);
		}
	}
	t->relock_done = true;
	for (i = 0; i < 2; i++) {
		void __iomem *reg = t->acc[i] + T6000_ACC_DVFS_CMD;

		t->relock_saved[i] = readq(reg);
		writeq(T6000_ACC_DVFS_RELOCK, reg);
		readq_poll_timeout_atomic(reg, qval, !(qval & T6000_ACC_DVFS_BUSY), 1, 8000);
	}
	for (i = 0; i < T6000_ACCS; i++) {
		void __iomem *reg = t->acc[i] + T6000_ACC_DVFS_CMD;

		t->acc_saved[i][T6000_ACCR_DVFS] = readq(reg);
		for (n = 0; n < 2; n++) {
			writeq(T6000_ACC_DVFS_APSC, reg);
			readq_poll_timeout_atomic(reg, qval, !(qval & T6000_ACC_DVFS_BUSY),
						  1, 8000);
		}
	}

	sleep_note(s, 0x76);
	/* 5. The memory clock's state down, only with the PMP off, and AFR */
	t->dcs_done = false;
	if (!FIELD_GET(PS_ACTUAL, readl(s->ps + T6000_PS_PMP))) {
		t->dcs_saved = readl(t->dcs);
		t->dcs_done = true;
		if (!t6000_dcs_set(T6000_DCS_PS_STEP))
			t->incomplete |= T6000_INCOMPLETE_DCS_BUSY;
		if (!t6000_dcs_set(T6000_DCS_PS_SLEEP))
			t->incomplete |= T6000_INCOMPLETE_DCS_BUSY;
	} else {
		t->incomplete |= T6000_INCOMPLETE_DCS_KEPT;
	}
	t->afr_done = true;
	writel(0, s->ps + T6000_PS_AFR);
	readl_poll_timeout_atomic(s->ps + T6000_PS_AFR, val, !(val & PS_ACTUAL), 1, 8000);

	sleep_note(s, 0x77);
	/* 6. The complexes' targets, all but the E cluster's, which goes last */
	t->cluster_written = 0;
	for (i = 1; i < T6000_CLUSTERS; i++) {
		void __iomem *reg = s->cluster + 4 * i;

		if (!(t->clusters_valid & BIT(i)))
			continue;
		if (!t6000_cluster_gate_ok(s, i)) {
			t->clusters_kept |= BIT(i);
			continue;
		}
		t->cluster_saved[i] = readl(reg);
		writel(t->cluster_saved[i] & ~T6000_CLUSTER_PS_TARGET, reg);
		t->cluster_written |= BIT(i);
		if (!(T6000_CLUSTERS_CPU & BIT(i)) &&
		    readl_poll_timeout_atomic(reg, val, !(val & T6000_CLUSTER_PS_BUSY),
					      1, 10000))
			t->clusters_kept |= BIT(i);
	}
	/* No refusal past SEP: a logged panic, never a commit into a held complex */
	if (t->is_t6001 && (t->clusters_kept || (t->incomplete & T6001_INCOMPLETE_FATAL)))
		panic("T6001: complexes %#x kept, incomplete %#x\n", t->clusters_kept,
		      t->incomplete);

	sleep_note(s, 0x78);
	/*
	 * 7. The SoC clock muxes onto the reference clock, then PLL0 off, the three writes
	 * twice over. A mux that stays busy leaves PLL0 on.
	 */
	t->mux_n = 0;
	for (i = 0; i < ARRAY_SIZE(t6000_clkgen_mux); i++) {
		void __iomem *reg = t->clkgen + t6000_clkgen_mux[i];

		val = readl(reg);
		t->mux_saved[i] = val;
		writel((val & ~T6000_CLKGEN_MUX_SEL) | T6000_CLKGEN_MUX_ON, reg);
		t->mux_n = i + 1;
		if (readl_poll_timeout_atomic(reg, val, !(val & T6000_CLKGEN_MUX_BUSY), 1, 8000)) {
			t->incomplete |= T6000_INCOMPLETE_PLL_KEPT;
			goto skip_pll;
		}
	}
	t->pll_saved = readl(t->pll0);
	t->pll_done = true;
	for (n = 0; n < 2; n++) {
		val = readl(t->pll0);
		writel((val & ~T6000_PLL_OFF_MODE) | FIELD_PREP(T6000_PLL_OFF_MODE, 3), t->pll0);
		readl_poll_timeout_atomic(t->pll0, val, !(val & T6000_PLL_BUSY), 1, 8000);
		val = readl(t->pll0);
		writel(val | T6000_PLL_OFF_OK, t->pll0);
		readl_poll_timeout_atomic(t->pll0, val, !(val & T6000_PLL_BUSY), 1, 8000);
		val = readl(t->pll0);
		writel(val & ~T6000_PLL_ON, t->pll0);
		readl_poll_timeout_atomic(t->pll0, val, !(val & T6000_PLL_BUSY), 1, 8000);
	}
skip_pll:

	sleep_note(s, 0x79);
	/* 8. The other cores stopped, as macOS does it here, then the E cluster's target */
	s->cpus_stop_ret = spin_table_stop_parked();
	t->cluster_saved[T6000_CLUSTER_EACC] = readl(s->cluster);
	writel(t->cluster_saved[T6000_CLUSTER_EACC] & ~T6000_CLUSTER_PS_TARGET, s->cluster);
	t->cluster_written |= BIT(T6000_CLUSTER_EACC);
	dsb(sy);

	/* 9. The dcs_* domains' words as the first sleep had them, and NCO channels enabled */
	t6000_dcs_words_commit();
	t6000_nco_enable();

	sleep_note(s, 0x7a);
	t6000_wdt_arm(s, 125);

	/* 10. Final PMGR, clock, fabric p-state and SIO state for the S2R sequencer */
	t6000_commit_late_state(s);
	dsb(sy);
	mdelay(T6000_LATE_SETTLE_MS);

	/* 11. The PMU RTC alarm's SPMI vector: its latched status cleared, then enabled */
	for (i = 0; i < T6000_SPMI_VEC_WORDS; i++)
		t->spmi_saved[i] = readl(s->spmi + T6000_SPMI_VEC_ENABLE + 4 * i);
	writel(T6000_SPMI_VEC_RTC, s->spmi + T6000_SPMI_VEC_ACK);
	writel(t->spmi_saved[0] | T6000_SPMI_VEC_RTC, s->spmi + T6000_SPMI_VEC_ENABLE);
	t->spmi_armed = true;

	/* 12. Every interrupt line masked here, so the timer's is the last write */
	t6000_aic_mask_all();
	sleep_note(s, 0x7c);
	t6000_wdt_arm(s, 150);
}

static void t6000_pmp_restore(struct apple_sleep *s)
{
	struct t6000_sleep *t = &t6000_sleep;
	unsigned int i, j;

	if (t->is_t6001) {
		if (!t->pmp || t->pmp->wake_err)
			return;
		/* Block resume_early until the restart state has been checked. */
		t->pmp->wake_err = -EIO;
		if (!t->pmp->stopped || t->pmp->stop_ret || !t6001_pmp_powered(s) ||
		    !t6001_pmp_matches(t, true))
			return;
	}
	for (i = 0; t->pmp_dapf && i < t->pmp_dapf_n; i++) {
		void __iomem *entry = t->pmp_dapf + i * T6000_PMP_DAPF_STRIDE;

		if (t->is_t6001 && (readl(entry) & T6001_PMP_DAPF_ENABLE))
			continue;
		for (j = 1; j < T6000_PMP_DAPF_WORDS; j++)
			writel(t->pmp_dapf_saved[i][j], entry + 4 * j);
		/* Do not enable a T6001 entry with a partial payload. */
		if (t->is_t6001) {
			for (j = 1; j < T6000_PMP_DAPF_WORDS; j++)
				if (readl(entry + 4 * j) != t->pmp_dapf_saved[i][j])
					return;
			if (readl(entry) & T6001_PMP_DAPF_ENABLE)
				return;
		}
		writel(t->pmp_dapf_saved[i][0], entry);
		if (t->is_t6001)
			for (j = 0; j < T6000_PMP_DAPF_WORDS; j++)
				if (readl(entry + 4 * j) != t->pmp_dapf_saved[i][j])
					return;
	}
	if (t->pmp_iorvbar_valid &&
	    !(readq(t->pmp_iorvbar) & T6000_PMP_IORVBAR_VALID))
		writeq(t->pmp_iorvbar_saved, t->pmp_iorvbar);
	if (t->is_t6001 && t6001_pmp_powered(s) && t6001_pmp_matches(t, false))
		t->pmp->wake_err = 0;
}

/*
 * Re-enable the SLC ways drained during sleep entry. Setting BCAST fans
 * the SLC_WAYS write out to all four planes of that AMCC; each plane's
 * status register must then be polled individually.
 */
static void t6000_slc_restore(struct t6000_sleep *t)
{
	unsigned int amcc, plane;
	u32 val;

	for (amcc = 0; amcc < t->amccs; amcc++) {
		void __iomem *base = t->amcc[amcc];
		u32 ways = t->slc_ways[amcc];

		writel(1, base + T6000_AMCC_BCAST);
		writel(ways, base + T6000_SLC_WAYS);
		writel(0, base + T6000_AMCC_BCAST);

		for (plane = 0; plane < T6000_SLC_PLANES; plane++) {
			void __iomem *reg = base + plane * T6000_SLC_STRIDE +
					    T6000_SLC_STATUS;

			if (readl_poll_timeout_atomic(reg, val,
						      FIELD_GET(T6000_SLC_DATA_WAYS, val) == ways &&
						      FIELD_GET(T6000_SLC_TAG_WAYS, val) == ways,
						      1, T6000_SLC_TIMEOUT_US))
				t->slc_restore_timeouts |= BIT(amcc);
		}
	}
}

static void t6000_sleep_wake(struct apple_sleep *s)
{
	struct t6000_sleep *t = &t6000_sleep;
	unsigned int a, i, r;
	u32 val;
	u64 qval;

	sleep_note(s, 0x7b);
	/* For the rest of the wake, until .finish puts WD1 back */
	t6000_wdt_arm(s, T6000_WDT_WAKE_SECS);

	if (t->sep_pg_cleared) {
		writel(t->sep_pg_saved, t->sep_pg);
		t->sep_pg_cleared = false;
	}

	if (t->spmi_armed) {
		for (i = 0; i < T6000_SPMI_VEC_WORDS; i++)
			writel(t->spmi_saved[i], s->spmi + T6000_SPMI_VEC_ENABLE + 4 * i);
		t->spmi_armed = false;
	}

	/* The DCS channels' control as before the commit */
	if (t->mcc_done) {
		for (a = 0; a < t->amccs; a++)
			for (i = 0; i < T6000_DCS_PER_AMCC; i++)
				if (t->dcs_block[a][i])
					writel(t->dcs_ctl_saved[a][i],
					       t->dcs_block[a][i] + T6000_DCS_CTL);
		t6000_slc_restore(t);
		t->mcc_done = false;
	}

	/* PLL0 on, then the SoC clock muxes back, last first */
	if (t->pll_done) {
		val = readl(t->pll0);
		writel(val | T6000_PLL_ON, t->pll0);
		readl_poll_timeout_atomic(t->pll0, val, !(val & T6000_PLL_BUSY), 1, 8000);
		writel(t->pll_saved, t->pll0);
		readl_poll_timeout_atomic(t->pll0, val, !(val & T6000_PLL_BUSY), 1, 8000);
		t->pll_done = false;
	}
	while (t->mux_n) {
		void __iomem *reg = t->clkgen + t6000_clkgen_mux[--t->mux_n];

		writel(t->mux_saved[t->mux_n], reg);
		readl_poll_timeout_atomic(reg, val, !(val & T6000_CLKGEN_MUX_BUSY), 1, 8000);
	}
	if (t->late_state_saved) {
		for (i = ARRAY_SIZE(t6000_clkgen_off_mux); i-- > 0;) {
			void __iomem *reg = t->clkgen + t6000_clkgen_off_mux[i];

			writel(t->off_mux_saved[i], reg);
			readl_poll_timeout_atomic(reg, val, !(val & T6000_CLKGEN_MUX_BUSY),
						  1, 8000);
		}
		if (t->fabric_ps)
			writel(t->fabric_ps_saved, t->fabric_ps);
		if (t->nub_clkgen) {
			writel(t->nub_clkgen_saved, t->nub_clkgen);
			readl_poll_timeout_atomic(t->nub_clkgen, val,
						  !(val & T6000_CLKGEN_MUX_BUSY), 1, 8000);
		}
		for (i = ARRAY_SIZE(t6000_clkgen_late_mux); i-- > 0;) {
			void __iomem *reg = t->clkgen + t6000_clkgen_late_mux[i].offset;

			writel(t->late_mux_saved[i], reg);
			readl_poll_timeout_atomic(reg, val, !(val & T6000_CLKGEN_MUX_BUSY),
						  1, 8000);
		}
		t->late_state_saved = false;
	}

	/*
	 * The complexes' targets. AFR's was already 0 when the commit read it, after the GPU's
	 * way down: it goes back to what it was before that.
	 */
	for (i = 0; i < T6000_CLUSTERS; i++) {
		void __iomem *reg = s->cluster + 4 * i;

		if (!(t->cluster_written & BIT(i)))
			continue;
		if (i == T6000_CLUSTER_AFR && t->afr_cluster_valid &&
		    !(t->cluster_saved[i] & T6000_CLUSTER_PS_TARGET)) {
			if ((readl(reg) ^ t->afr_cluster_before) & T6000_CLUSTER_PS_TARGET)
				writel(t->afr_cluster_before, reg);
		} else if (t->is_t6001 && i == T6001_CLUSTER_DISPLAY2 &&
			   t->disp2_cluster_valid &&
			   !(t->cluster_saved[i] & T6000_CLUSTER_PS_TARGET)) {
			/*
			 * As AFR: cl[7] was already 0 when the commit read it, after
			 * t6001_sleep_disp2_down(). A quiesce restore of 0 leaves the next
			 * sleep's disp2 down to start from a complex the boot never left.
			 */
			if ((readl(reg) ^ t->disp2_cluster_before) & T6000_CLUSTER_PS_TARGET)
				writel(t->disp2_cluster_before, reg);
		} else {
			writel(t->cluster_saved[i], reg);
		}
		readl_poll_timeout_atomic(reg, val, !(val & T6000_CLUSTER_PS_BUSY), 1, 10000);
	}
	/* cl[7] lowered by disp2 down but kept out of the commit's step 6: back as well */
	if (t->is_t6001 && t->disp2_cluster_valid && s->cluster &&
	    !(t->cluster_written & BIT(T6001_CLUSTER_DISPLAY2))) {
		void __iomem *reg = s->cluster + 4 * T6001_CLUSTER_DISPLAY2;

		if ((readl(reg) ^ t->disp2_cluster_before) & T6000_CLUSTER_PS_TARGET) {
			writel(t->disp2_cluster_before, reg);
			readl_poll_timeout_atomic(reg, val, !(val & T6000_CLUSTER_PS_BUSY),
						  1, 10000);
		}
	}
	if (t->is_t6001 && t->disp2_cluster_valid && s->cluster) {
		t->disp2_wake_before = t->disp2_cluster_before;
		t->disp2_wake_after = readl(s->cluster + 4 * T6001_CLUSTER_DISPLAY2);
		t->disp2_wake_report = true;
	}
	t->cluster_written = 0;
	t->afr_cluster_valid = false;
	t->disp2_cluster_valid = false;

	if (t->afr_done) {
		val = t->afr_saved & ~(T6000_PS_LATCHES | PS_ACTUAL);
		writel(val, s->ps + T6000_PS_AFR);
		/* Under AUTO_ENABLE, idle AFR stays gated so PS_ACTUAL reads 0. */
		if (!(val & PS_AUTO_ENABLE))
			readl_poll_timeout_atomic(s->ps + T6000_PS_AFR, val,
						  FIELD_GET(PS_ACTUAL, val) ==
						  FIELD_GET(PS_TARGET, val),
						  1, 8000);
		t->afr_done = false;
	}
	if (t->dcs_done) {
		t6000_dcs_set(T6000_DCS_PS_STEP);
		t6000_dcs_set(FIELD_GET(T6000_DCS_PS_TARGET, t->dcs_saved));
		t->dcs_done = false;
	}

	/* The CPU complexes: APSC as it was, then the other words, last first */
	if (t->acc_done) {
		for (i = 0; i < T6000_ACCS; i++) {
			for (r = T6000_ACCR_N; r-- > 0;) {
				void __iomem *reg = t->acc[i] + t6000_acc_regs[r];

				if (r == T6000_ACCR_DVFS) {
					qval = readq(reg) & ~T6000_ACC_DVFS_APSC_OFF;
					writeq(qval | (t->acc_saved[i][r] &
						       T6000_ACC_DVFS_APSC_OFF), reg);
					readq_poll_timeout_atomic(reg, qval,
								  !(qval & T6000_ACC_DVFS_BUSY),
								  1, 8000);
				} else {
					writeq(t->acc_saved[i][r], reg);
				}
			}
		}
		t->acc_done = false;
	}
	if (t->relock_done) {
		for (i = 2; i-- > 0;) {
			void __iomem *reg = t->acc[i] + T6000_ACC_DVFS_CMD;

			writeq(t->relock_saved[i], reg);
			readq_poll_timeout_atomic(reg, qval, !(qval & T6000_ACC_DVFS_BUSY),
						  1, 8000);
		}
		t->relock_done = false;
	}

	if (t->zeros_done) {
		for (i = ARRAY_SIZE(t->zero); i-- > 0;)
			if (t->zero[i])
				writel(t->zero_saved[i], t->zero[i]);
		t->zeros_done = false;
	}

	/* The always-on power words the commit lowered: they kept that through the sleep */
	if (t->aon_saved_valid) {
		for (i = ARRAY_SIZE(t6000_aon_commit_off); i-- > 0;) {
			void __iomem *reg = s->ps_aon + t6000_aon_commit_off[i].offset;
			u32 saved = t->aon_saved[i];

			writel(saved & ~(PS_FLAGS | PS_ACTUAL), reg);
			readl_poll_timeout_atomic(reg, val,
						  FIELD_GET(PS_ACTUAL, val) ==
						  FIELD_GET(PS_TARGET, saved), 1, 5000);
		}
		t->aon_saved_valid = false;
	}

	/* Every other PMGR domain that was on, back on */
	t6000_domains_restore();

	t6000_pmp_restore(s);
	t6000_nco_restore();

	/* SEP's domain up before its DART resumes: automatic state and target 0xf */
	if (apple_sleep_enclave.stop) {
		void __iomem *sep_ps = t->ps_east + T6000_PS_EAST_SEP;

		val = readl(sep_ps);
		writel((val & ~(T6000_PS_AUTO | PS_DEV_DISABLE | PS_FLAGS)) |
		       FIELD_PREP(T6000_PS_AUTO, 0xf) | T6000_PS_WAS_CLKGATED | PS_TARGET, sep_ps);
		/* Under AUTO_ENABLE, idle SEP stays gated so PS_ACTUAL reads 0. */
		if (!(val & PS_AUTO_ENABLE))
			readl_poll_timeout_atomic(sep_ps, val, FIELD_GET(PS_ACTUAL, val) == 0xf,
						  10, 50000);
	}

	/* SIO, then GPIO, on before the AP pin state is put back */
	val = readl(t->ps_east + T6000_PS_EAST_SIO);
	writel((val & ~GENMASK(11, 0)) | PS_TARGET, t->ps_east + T6000_PS_EAST_SIO);
	readl_poll_timeout_atomic(t->ps_east + T6000_PS_EAST_SIO, val,
				  FIELD_GET(PS_ACTUAL, val) == 0xf, 10, 50000);
	sleep_ps_raise(s, T6000_PS_GPIO);
	readl_poll_timeout_atomic(s->ps + T6000_PS_GPIO, val, FIELD_GET(PS_ACTUAL, val) == 0xf,
				  10, 50000);

	/*
	 * The sleep resets every AP pin with the gpio domain, and the pin controller's driver
	 * restores only pins it configured: put all of them back now, before drivers resume.
	 */
	s->pins_lost = s->pins_saved_valid;
	apple_sleep_restore_pins();

	sleep_note(s, 0x7d);
}

/* One line for the steps of the entry that were left out or did not finish, if any */
static void t6000_report_incomplete(struct apple_sleep *s)
{
	struct t6000_sleep *t = &t6000_sleep;
	char steps[192] = "";
	unsigned int i, len = 0;

	if (!t->incomplete && !t->clusters_kept)
		return;
	for (i = 0; i < ARRAY_SIZE(t6000_incomplete_names); i++)
		if (t->incomplete & BIT(i))
			len += scnprintf(steps + len, sizeof(steps) - len, "%s%s",
					 len ? ", " : "", t6000_incomplete_names[i]);
	if (t->clusters_kept)
		scnprintf(steps + len, sizeof(steps) - len, "%scomplexes %#x left on",
			  len ? ", " : "", t->clusters_kept);
	dev_warn(s->dev, "T6000: sleep entry incomplete: %s\n", steps);
	t->incomplete = 0;
	t->clusters_kept = 0;
}

/* .finish can run twice and also runs on refusal. Consume each sample once. */
static void t6001_report_drain(struct apple_sleep *s, struct t6000_sleep *t)
{
	unsigned int mask = t->drain_timeouts;
	bool polled = t->drain_polled;

	t->drain_polled = false;
	t->drain_timeouts = 0;
	if (!polled || t->amccs != T6001_AMCCS || s->dry_run ||
	    !s->entry_committed || !s->returned || !pm_resume_via_firmware() ||
	    s->resumes_after <= s->resumes_before ||
	    s->resumes_after - s->resumes_before != 1)
		return;

	/* One sampled count per AMCC. No claim about the other planes. */
	if (mask)
		dev_warn(s->dev, "T6001: AMCC drain poll timeout mask %#x\n", mask);
	else
		dev_info(s->dev, "T6001: no AMCC drain poll timed out\n");
}

/* At .wake and again at .end: what the entry changed in the PMP and the watchdog, once */
static void t6000_sleep_finish(struct apple_sleep *s)
{
	struct t6000_sleep *t = &t6000_sleep;
	unsigned int i;

	if (t->ptd_sleep_set) {
		writel(t->ptd_sleep_saved, t->ptd + T6000_PTD_SLEEP);
		t->ptd_sleep_set = false;
	}

	/* The devices' requests and the fabric DVFS words, with the PMP running again */
	if (t->ptd_written) {
		u64 cur = readq(t->ptd + T6000_PTD_PS_REQ_RD);

		if (t->ptd_req_saved & ~cur)
			writeq(cur | t->ptd_req_saved, t->ptd + T6000_PTD_PS_REQ_WR);
		for (i = 0; i < 4; i++)
			writeq(t->dvfs_saved[i], t->ptd + T6000_PTD_DVFS_WR(i));
		mdelay(10);
		t->ptd_written = false;
	}

	/* Keep WD1 armed through Linux device resume until apple_sleep_end() restores it. */
	if (s->returned)
		t6000_wdt_arm(s, T6000_WDT_RESUME_SECS);

	if (t->is_t6001) {
		t6001_report_disp2(s, t);
		t6001_report_drain(s, t);
	}
	t6000_report_incomplete(s);
	if (t->slc_restore_timeouts) {
		dev_warn(s->dev, "T6000: SLC restore timed out on AMCCs %#x\n",
			 t->slc_restore_timeouts);
		t->slc_restore_timeouts = 0;
	}
	if (t->dcs_floors) {
		dev_dbg(s->dev, "T6000: minimum state cleared in %u dcs power words at the first sleep\n",
			t->dcs_floors);
		t->dcs_floors = 0;
	}
	if (t->dcs_changed) {
		dev_info(s->dev, "T6000: %u dcs power words put back to their first sleep's state, %s from %#010x to %#010x\n",
			 t->dcs_changed, t->dcs_changed_first->name, t->dcs_changed_was,
			 readl(t->dcs_changed_first->reg));
		t->dcs_changed = 0;
	}
}

/*
 * Nothing per core before its stop or after its start: the deep sleep path leaves each
 * core's interrupt routing as it is.
 */
static int t6000_sleep_cpu_prepare(u64 mpidr)
{
	return 0;
}

static void t6000_sleep_cpu_restore(u64 mpidr)
{
}

static const struct apple_sleep_ops t6000_sleep_ops = {
	.deep_wfi_arm  = t6000_deep_wfi_arm,
	.resume        = cpu_resume,
	.aic_mask_all  = t6000_aic_mask_all,
	.aic_ack       = aic_sleep_ack,
	.aic_restore   = t6000_aic_restore,
	.map_regs      = t6000_sleep_map_regs,
	.begin         = t6000_sleep_begin,
	.before_enclave = t6000_before_enclave,
	.display_off   = t6000_sleep_display_off,
	.display_cycle = t6000_display_cycle,
	.display_cycle_node = t6000_display_cycle_node,
	.final_check   = t6000_sleep_final_check,
	.prepare_regs  = t6000_sleep_prepare_regs,
	.undo_regs     = t6000_sleep_undo_regs,
	.commit_regs   = t6000_sleep_commit_regs,
	.wake          = t6000_sleep_wake,
	.finish        = t6000_sleep_finish,
	.cpu_prepare   = t6000_sleep_cpu_prepare,
	.cpu_restore   = t6000_sleep_cpu_restore,
};

static const struct apple_sleep_soc t6000_sleep_soc = {
	.ops = &t6000_sleep_ops,
	.early_context = true,
	.boot_wfi_delay_ms = 3,
	/* The safety net is WD1, owned from .begin through .end. */
	.wdt_wd1 = true,
	.no_pmu_notes = true,
	.smc_gen1_keys = true,
	.smc_before_peers = true,
	.enclave_first = true,
	.require_enclave = true,
	.commit_stops_cpus = true,
	.pmu_usid = 0xf,
	.ndisp = 1,
	/* MPIDR affinity 1 is the cluster: E, P0, P1; start bits 4 * cluster + core */
	.cpu_cluster_affinity = 1,
	.cpu_clusters = 3,
	.cpu_cores_per_cluster = 4,
	.cpu_start_stride = 4,
	.cluster_cpu = { 4 * T6000_CLUSTER_EACC, 4 * T6000_CLUSTER_PACC0, 4 * T6000_CLUSTER_PACC1 },
	.ncluster_cpu = 3,
	.wake_mask = T6000_WAKE_MASK,
	.wake_status = T6000_WAKE_STATUS,
	.wake_words = T6000_WAKE_WORDS,
	.wake_last_word = T6000_WAKE_LAST_WORD,
	.wake_names = t6000_wake_names,
	.nwake_names = ARRAY_SIZE(t6000_wake_names),
	.ps = {
		.gpio = T6000_PS_GPIO,
	},
};
