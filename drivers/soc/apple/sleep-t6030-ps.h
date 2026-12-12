/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/*
 * Apple T6030 power-state domain inventory and entry ordering tables.
 * Offsets are relative to the PMGR ps (aon = false) or ps-aon (aon = true) block.
 */

struct t6030_ps_entry {
	u32 off;
	bool aon;
	u32 target;
	u8 group;
};

/* Group: 1 = staged ON, 2 = AUTO_PM enabled, 3/4 = lowered at commit, 0 = other. */
static const struct t6030_ps_entry t6030_ps_entries[] = {
	{ 0x108, false, 0x200, 3 },	/* 0 MSG */
	{ 0x110, false, 0x100000ff, 2 },	/* 1 AIC */
	{ 0x118, false, 0x1000000f, 1 },	/* 2 DWI */
	{ 0x120, false, 0x100000ff, 1 },	/* 3 GPIO */
	{ 0x138, false, 0x200, 4 },	/* 4 PMS_FPWM0 */
	{ 0x140, false, 0x200, 4 },	/* 5 PMS_FPWM1 */
	{ 0x148, false, 0x200, 4 },	/* 6 PMS_FPWM2 */
	{ 0x150, false, 0x200, 4 },	/* 7 PMS_FPWM3 */
	{ 0x158, false, 0x200, 4 },	/* 8 PMS_FPWM4 */
	{ 0x160, false, 0x200, 0 },	/* 9 PMS_C1PPT */
	{ 0x168, false, 0x200, 0 },	/* 10 SOC_RC */
	{ 0x170, false, 0x100000ff, 2 },	/* 11 SOC_DPE */
	{ 0x178, false, 0x200, 4 },	/* 12 PMGR_SOC_OCLA */
	{ 0x180, false, 0x4000200, 0 },	/* 13 ISPSENS0 */
	{ 0x190, false, 0x200, 4 },	/* 14 AFT0 */
	{ 0x1a8, false, 0x300, 0 },	/* 15 AP_TMM */
	{ 0x1b8, false, 0xf0000ff, 0 },	/* 16 SIO */
	{ 0x1c0, false, 0x2300, 0 },	/* 17 DISP_SYS */
	{ 0x1c8, false, 0xf000100, 0 },	/* 18 JPG */
	{ 0x1d0, false, 0xf000200, 0 },	/* 19 SIO_CPU */
	{ 0x1d8, false, 0x200, 0 },	/* 20 FPWM0 */
	{ 0x1e0, false, 0x200, 4 },	/* 21 FPWM1 */
	{ 0x1e8, false, 0x200, 4 },	/* 22 FPWM2 */
	{ 0x1f0, false, 0x100000ff, 1 },	/* 23 I2C0 */
	{ 0x1f8, false, 0x200, 0 },	/* 24 I2C1 */
	{ 0x200, false, 0x200, 0 },	/* 25 I2C2 */
	{ 0x208, false, 0x200, 0 },	/* 26 I2C3 */
	{ 0x210, false, 0x100000ff, 1 },	/* 27 I2C4 */
	{ 0x218, false, 0x200, 4 },	/* 28 I2C5 */
	{ 0x220, false, 0x200, 0 },	/* 29 I2C6 */
	{ 0x228, false, 0x100000ff, 1 },	/* 30 I2C7 */
	{ 0x230, false, 0x100000ff, 1 },	/* 31 I2C8 */
	{ 0x238, false, 0x100000ff, 2 },	/* 32 SPI_P */
	{ 0x240, false, 0x100000ff, 2 },	/* 33 UART_P */
	{ 0x248, false, 0x100000ff, 2 },	/* 34 AUDIO_P */
	{ 0x250, false, 0x100, 0 },	/* 35 AES */
	{ 0x258, false, 0x2200, 0 },	/* 36 DISP_FE */
	{ 0x260, false, 0x100000ff, 1 },	/* 37 SPI0 */
	{ 0x268, false, 0x200, 0 },	/* 38 SPI1 */
	{ 0x270, false, 0x200, 0 },	/* 39 SPI2 */
	{ 0x278, false, 0x200, 0 },	/* 40 SPI3 */
	{ 0x280, false, 0x200, 0 },	/* 41 SPI4 */
	{ 0x288, false, 0x200, 0 },	/* 42 SPI5 */
	{ 0x290, false, 0x200, 0 },	/* 43 QSPI */
	{ 0x298, false, 0x200, 0 },	/* 44 UART_N */
	{ 0x2a0, false, 0x100000ff, 2 },	/* 45 UART0 */
	{ 0x2a8, false, 0x100000ff, 1 },	/* 46 UART1 */
	{ 0x2b0, false, 0x100000ff, 1 },	/* 47 UART2 */
	{ 0x2b8, false, 0x100000ff, 1 },	/* 48 UART3 */
	{ 0x2c0, false, 0x100000ff, 1 },	/* 49 UART4 */
	{ 0x2c8, false, 0x100000ff, 1 },	/* 50 UART5 */
	{ 0x2d0, false, 0x100000ff, 1 },	/* 51 UART6 */
	{ 0x2d8, false, 0x200, 0 },	/* 52 SIO_ADMA */
	{ 0x2e0, false, 0x100000ff, 2 },	/* 53 DPA0 */
	{ 0x2e8, false, 0x200, 3 },	/* 54 DPA1 */
	{ 0x2f0, false, 0x200, 3 },	/* 55 DPA2 */
	{ 0x2f8, false, 0x200, 3 },	/* 56 DPA3 */
	{ 0x300, false, 0x200, 3 },	/* 57 DPA4 */
	{ 0x308, false, 0x200, 0 },	/* 58 MCA0 */
	{ 0x388, false, 0x200, 0 },	/* 59 MCA1 */
	{ 0x390, false, 0x200, 4 },	/* 60 MCA2 */
	{ 0x398, false, 0x200, 4 },	/* 61 MCA3 */
	{ 0x3a0, false, 0x1f0000ff, 0 },	/* 62 IOA1 */
	{ 0x3a8, false, 0x1f0000ff, 0 },	/* 63 LS1 */
	{ 0x3b0, false, 0x1f0000ff, 0 },	/* 64 LW10 */
	{ 0x3b8, false, 0x2300, 0 },	/* 65 DISPEXT0_SYS */
	{ 0x3c0, false, 0x2100, 0 },	/* 66 DISPEXT1_SYS */
	{ 0x3c8, false, 0x2300, 0 },	/* 67 ISP_SYS */
	{ 0x3d0, false, 0xf002100, 0 },	/* 68 VENC_SYS */
	{ 0x3d8, false, 0x2200, 0 },	/* 69 DISPEXT0_FE */
	{ 0x3e0, false, 0xf040300, 0 },	/* 70 DISPEXT0_CPU */
	{ 0x3e8, false, 0x300, 0 },	/* 71 TRACE_FAB */
	{ 0x3f0, false, 0x2200, 0 },	/* 72 DISPEXT1_FE */
	{ 0x3f8, false, 0xf040300, 0 },	/* 73 DISPEXT1_CPU */
	{ 0x408, false, 0x100000ff, 1 },	/* 74 DPTX_PHY */
	{ 0x490, false, 0xf002100, 0 },	/* 75 AVD_SYS */
	{ 0x498, false, 0xf002300, 0 },	/* 76 ANE_SYS */
	{ 0x4a0, false, 0x2100, 0 },	/* 77 SCODEC */
	{ 0x4a8, false, 0x300, 0 },	/* 78 SCODEC_STREAM */
	{ 0x4b0, false, 0x1f0000ff, 0 },	/* 79 IOA3 */
	{ 0x4b8, false, 0x1f0000ff, 0 },	/* 80 LS3 */
	{ 0x4c0, false, 0x1f0000ff, 0 },	/* 81 LW30 */
	{ 0x4c8, false, 0xf0f0300, 0 },	/* 82 PMP */
	{ 0x4d0, false, 0xf000300, 0 },	/* 83 PMS_SRAM */
	{ 0x4d8, false, 0x1f0000ff, 0 },	/* 84 LW31 */
	{ 0x4e0, false, 0x2300, 3 },	/* 85 ATC0_COMMON */
	{ 0x4e8, false, 0x2300, 3 },	/* 86 ATC1_COMMON */
	{ 0x4f0, false, 0x2300, 3 },	/* 87 ATC2_COMMON */
	{ 0x4f8, false, 0x2300, 3 },	/* 88 ATC3_COMMON */
	{ 0x500, false, 0x100000ff, 2 },	/* 89 APCIE_GP */
	{ 0x508, false, 0xf002300, 0 },	/* 90 MSR */
	{ 0x510, false, 0x1f0020ff, 0 },	/* 91 ANS */
	{ 0x518, false, 0x300, 0 },	/* 92 ATC0_PCIE */
	{ 0x520, false, 0x300, 0 },	/* 93 ATC0_CIO */
	{ 0x528, false, 0x300, 0 },	/* 94 ATC1_PCIE */
	{ 0x530, false, 0x300, 0 },	/* 95 ATC1_CIO */
	{ 0x538, false, 0x300, 0 },	/* 96 ATC2_PCIE */
	{ 0x540, false, 0x300, 0 },	/* 97 ATC2_CIO */
	{ 0x548, false, 0x300, 0 },	/* 98 ATC3_PCIE */
	{ 0x550, false, 0x300, 0 },	/* 99 ATC3_CIO */
	{ 0x558, false, 0x1000230f, 0 },	/* 100 APCIE_SYS_GP */
	{ 0x560, false, 0x300, 0 },	/* 101 MSR_ASE_CORE */
	{ 0x568, false, 0x100000ff, 2 },	/* 102 APCIE_ST */
	{ 0x570, false, 0x300, 0 },	/* 103 ATC0_CIO_PCIE */
	{ 0x578, false, 0x300, 0 },	/* 104 ATC0_CIO_USB */
	{ 0x580, false, 0x300, 0 },	/* 105 ATC1_CIO_PCIE */
	{ 0x588, false, 0x300, 0 },	/* 106 ATC1_CIO_USB */
	{ 0x590, false, 0x300, 0 },	/* 107 ATC2_CIO_PCIE */
	{ 0x598, false, 0x300, 0 },	/* 108 ATC2_CIO_USB */
	{ 0x5a0, false, 0x300, 0 },	/* 109 ATC3_CIO_PCIE */
	{ 0x5a8, false, 0x300, 0 },	/* 110 ATC3_CIO_USB */
	{ 0x5b0, false, 0x1000030f, 0 },	/* 111 APCIE_SYS_ST */
	{ 0x5b8, false, 0xf000200, 0 },	/* 112 APCIE_PHY_SW */
	{ 0xc00, false, 0x1000270f, 0 },	/* 113 SEP */
	{ 0x4000, false, 0x100, 0 },	/* 114 ISP_CPU */
	{ 0x4008, false, 0x300, 0 },	/* 115 ISP_FE */
	{ 0x4010, false, 0x200, 0 },	/* 116 DPRX */
	{ 0x4018, false, 0x300, 0 },	/* 117 ISP_SECURE */
	{ 0x4020, false, 0x300, 0 },	/* 118 ISP_BE */
	{ 0x4028, false, 0x300, 0 },	/* 119 ISP_CLR */
	{ 0x8000, false, 0x300, 0 },	/* 120 VENC_DMA */
	{ 0x8008, false, 0x300, 0 },	/* 121 VENC_PIPE4 */
	{ 0x8010, false, 0x300, 0 },	/* 122 VENC_PIPE5 */
	{ 0x8018, false, 0x300, 0 },	/* 123 VENC_ME0 */
	{ 0x8020, false, 0x300, 0 },	/* 124 VENC_ME1 */
	{ 0xc000, false, 0x300, 0 },	/* 125 ANE_MPM */
	{ 0xc008, false, 0xf000300, 0 },	/* 126 ANE_CPU */
	{ 0xc010, false, 0x300, 0 },	/* 127 ANE_TD */
	{ 0xc018, false, 0x300, 0 },	/* 128 ANE_BASE */
	{ 0x10000, false, 0xf000300, 0 },	/* 129 DISP_CPU */
	{ 0x0, true, 0x1f0000ff, 0 },	/* 130 DEBUG_GATED */
	{ 0x58, true, 0x1f0000ff, 0 },	/* 131 NUB_SPMI0 */
	{ 0x60, true, 0x1f0000ff, 0 },	/* 132 NUB_SPMI1 */
	{ 0x68, true, 0x1f0000ff, 0 },	/* 133 NUB_SPMI2 */
	{ 0x70, true, 0x1f0000ff, 0 },	/* 134 NUB_SPMI_A0 */
	{ 0x78, true, 0x1f0000ff, 0 },	/* 135 NUB_SPMI_A1 */
	{ 0x88, true, 0x200, 3 },	/* 136 NUB_SPI0 */
	{ 0x90, true, 0x200, 3 },	/* 137 NUB_OCLA */
	{ 0x98, true, 0x100000ff, 2 },	/* 138 NUB_GPIO */
	{ 0xa0, true, 0x1f0000ff, 2 },	/* 139 NUB_FABRIC */
	{ 0xa8, true, 0x1f0000ff, 0 },	/* 140 NUB_SRAM */
	{ 0xb0, true, 0x1f0000ff, 0 },	/* 141 DEBUG_SWITCH */
	{ 0xb8, true, 0x300, 3 },	/* 142 ATC0_USB_AON */
	{ 0xc0, true, 0x300, 0 },	/* 143 ATC1_USB_AON */
	{ 0xc8, true, 0x300, 0 },	/* 144 ATC2_USB_AON */
	{ 0xd0, true, 0x300, 0 },	/* 145 ATC3_USB_AON */
	{ 0xd8, true, 0x300, 3 },	/* 146 ATC0_USB */
	{ 0xe0, true, 0x100, 0 },	/* 147 ATC1_USB */
	{ 0xe8, true, 0x100, 0 },	/* 148 ATC2_USB */
	{ 0xf0, true, 0x300, 0 },	/* 149 ATC3_USB */
};

/* Domains kept active across display power-down for firmware entry. */
static const u8 t6030_ps_on_order[] = {
	2, 3, 23, 27, 30, 31, 37, 46, 47, 48, 49, 50, 51, 74,
};

/* Domains with AUTO_PM enabled before sleep commit. */
static const u8 t6030_ps_auto_order[] = {
	1, 11, 45, 53, 89, 102, 138, 139, 32, 33, 34,
};

/* Domains lowered in child-before-parent order immediately before commit. */
static const u8 t6030_ps_lower_order[] = {
	146, 142, 4, 5, 6, 7, 8, 12, 14, 21, 22, 28, 54, 55,
	56, 57, 60, 61, 85, 86, 87, 88, 136, 137, 0,
};
