/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/*
 * Apple T6030 (M3 Pro) system suspend-to-RAM provider. Included by sleep.c.
 */

#include "sleep-t6030-quiesce.h"
#include "sleep-t6030-ps.h"

/*
 * Register block indices matching the reg-names order in apple,t6030-sleep.yaml.
 */
enum t6030_reg_blk {
	T6030_BLK_COMMIT = 0,
	T6030_BLK_PWRGATE = 1,
	T6030_BLK_CPU_START = 2,
	T6030_BLK_CLLT = 3,
	T6030_BLK_CLUSTER = 4,
	T6030_BLK_PS = 5,
	T6030_BLK_WDT = 6,
	T6030_BLK_WAKE = 7,
	T6030_BLK_SPMI = 8,
	T6030_BLK_PS_AON = 9,
	T6030_BLK_SPMI_A0 = 10,
	T6030_BLK_CLK_MUX = 11,
	T6030_BLK_CLK_PERF = 12,
	T6030_BLK_PS_GPU = 13,
	T6030_BLK_AMCC0 = 14,
	T6030_BLK_AMCC1 = 15,
	T6030_BLK_DCS0 = 16,
	T6030_BLK_PTD = 17,
	T6030_BLK_CPM_E = 18,
	T6030_BLK_CPM_P = 19,
	T6030_BLK_AMCC0_MC = 20,
	T6030_BLK_AMCC1_MC = 21,
	T6030_BLK_DCS0_CH1 = 22,
	T6030_BLK_DCS0_CH2 = 23,
	T6030_BLK_DCS0_CH3 = 24,
	T6030_BLK_DCS0_CH4 = 25,
	T6030_BLK_DCS0_CH5 = 26,
	T6030_BLK_DCS1_CH0 = 27,
	T6030_BLK_DCS1_CH1 = 28,
	T6030_BLK_DCS1_CH2 = 29,
	T6030_BLK_DCS1_CH3 = 30,
	T6030_BLK_DCS1_CH4 = 31,
	T6030_BLK_DCS1_CH5 = 32,
	T6030_BLOCKS = 33,
};

/* Power-state register offsets */
#define T6030_PS_DWI			0x118
#define T6030_PS_GPIO			0x120
#define T6030_PS_AP_TMM			0x1a8
#define T6030_PS_SIO			0x1b8
#define T6030_PS_DISP_SYS		0x1c0
#define T6030_PS_SIO_CPU		0x1d0
#define T6030_PS_I2C6			0x220
#define T6030_PS_DISP_FE		0x258
#define T6030_PS_SPI2			0x270
#define T6030_PS_DISPEXT0_SYS		0x3b8
#define T6030_PS_DISPEXT1_SYS		0x3c0
#define T6030_PS_DISPEXT0_FE		0x3d8
#define T6030_PS_DISPEXT0_CPU		0x3e0
#define T6030_PS_DISPEXT1_FE		0x3f0
#define T6030_PS_DISPEXT1_CPU		0x3f8
#define T6030_PS_PMP			0x4c8
#define T6030_PS_PMS_SRAM		0x4d0
#define T6030_PS_ATC0_COMMON		0x4e0
#define T6030_PS_APCIE_GP		0x500
#define T6030_PS_ANS			0x510
#define T6030_PS_ATC1_PCIE		0x528
#define T6030_PS_ATC2_PCIE		0x538
#define T6030_PS_APCIE_SYS_GP		0x558
#define T6030_PS_APCIE_ST		0x568
#define T6030_PS_APCIE_SYS_ST		0x5b0
#define T6030_PS_APCIE_PHY_SW		0x5b8
#define T6030_PS_SEP			0xc00
#define T6030_PS_DISP_CPU		0x10000

#define T6030_AON_NUB_GPIO		0x098
#define T6030_AON_NUB_FABRIC		0x0a0
#define T6030_AON_ATC0_USB_AON		0x0b8
#define T6030_AON_ATC0_USB		0x0d8
#define T6030_ATC_WORDS			12

#define T6030_PS_STAGE_BITS		(PS_TARGET | PS_AUTO_ENABLE)

#define T6030_CLUSTER_E			0x0
#define T6030_CLUSTER_P			0x4
#define T6030_CLLT_SLEEP		0x24
#define T6030_RECOMMIT_US		157

#define T6030_PWRGATE_E_CLUSTER		0x0
#define T6030_PWRGATE_P_CLUSTER		0x60
#define T6030_PWRGATE_ENABLE		BIT(31)
#define T6030_PWRGATE_DISPEXT1		0x16ec
#define T6030_PWRGATE_DISPEXT1_OFF	3

#define T6030_PS_GPU_AFR		0x100
#define T6030_PS_GPU_AFR_ON		0x0f00000f
#define T6030_PS_GPU_AFR_AUTO		0x1f00000f

/* SPMI / PMU registers (USID 0xb) */
#define T6030_SPMI_EXT_WRITEL		0x30
#define T6030_SPMI_EXT_READL		0x38
#define T6030_SPMI_FRAME_PARITY		GENMASK(31, 16)
#define T6030_SPMI_RX_EMPTY		BIT(24)
#define T6030_SPMI_DONE			BIT(0)
#define T6030_SPMI_MASK(n)		(0x20 + 4 * (n))
#define T6030_SPMI_ACK(n)		(0x60 + 4 * (n))
#define T6030_SPMI_POLL_US		1000
#define T6030_SPMI_A0_ENTRY_ACK3	BIT(1)
#define T6030_SPMI_WAKE_ACK0		BIT(2)
#define T6030_SPMI_WAKE_MASK0		BIT(12)
#define T6030_SPMI_A0_WAKE_ACK2		BIT(25)
#define T6030_SPMI_A0_WAKE_MASK2	BIT(31)

#define T6030_RTC_CTL			0x2000
#define T6030_RTC_CTL_ARMED		BIT(6)
#define T6030_RTC_CTL_FIRED		BIT(1)
#define T6030_RTC_COUNTER		0x2002
#define T6030_RTC_COMPARE		0x2008
#define T6030_RTC_MASK			0x200e

#define T6030_WAKE_MASK			0x08
#define T6030_WAKE_STATUS		0x24
#define T6030_WAKE_WORDS		7
#define T6030_WAKE_LAST_BITS		GENMASK(24, 0)
#define T6030_LAST_I2C6			0x3f0

/* PTD sub-window offsets within T6030_BLK_PTD (0x20000 bytes) */
#define T6030_PTD_READ_OFF		0x1000
#define T6030_PTD_UPDATE_OFF		0x10000
#define T6030_PTD_CTRL_OFF		0x18000
#define T6030_PTD_MIN_SIZE		0x20000
#define T6030_PTD_TGT_READ		0x180
#define T6030_PTD_ACTUAL		0x1c0
#define T6030_PTD_REQUEST		0x8c0
#define T6030_PTD_DVFS0			0x900
#define T6030_PTD_DVFS0_VOTE		(BIT_ULL(61) | 1)
#define T6030_PTD_SLEEP_CTRL		0x328
#define T6030_PTD_SLEEP_CTRL_ENTRY	0x80000
#define T6030_MASK_AT_PMVC		0x10040ULL
#define T6030_MASK_LATE			0x10000ULL
#define T6030_PTD_ACK_US		50000
#define T6030_MASK_LATE_TO_SLPA_US	1036600
#define T6030_LAST_DVFS0_TO_SLPA_US	(15200 + 4200)
#define T6030_LATE_TO_SLPA_US		15200

/* PMP mailbox and DART quiesce registers */
#define T6030_MBOX_A2I_CONTROL		0x110
#define T6030_MBOX_I2A_CONTROL		0x114
#define T6030_MBOX_CONTROL_FULL		BIT(16)
#define T6030_MBOX_CONTROL_EMPTY	BIT(17)
#define T6030_MBOX_I2A_IRQ		BIT(0)
#define T6030_MBOX_A2I_SEND0		0x800
#define T6030_MBOX_A2I_SEND1		0x808
#define T6030_MBOX_I2A_RECV0		0x830
#define T6030_MBOX_I2A_RECV1		0x838
#define T6030_RTKIT_MGMT_TYPE		GENMASK_ULL(59, 52)
#define T6030_RTKIT_SET_IOP_PWR		0x6
#define T6030_RTKIT_SET_IOP_PWR_ACK	0x7
#define T6030_RTKIT_SET_AP_PWR		0xb
#define T6030_RTKIT_PWR_IDLE		0x201
#define T6030_PMP_ACK_US		10000
#define T6030_PMP_DRAIN			32
#define T6030_PMP_TO_SRAM_US		10680

#define T6030_DART_ERROR		0x100
#define T6030_DART_ERROR_MASK		0x104
#define T6030_DART_704			0x704
#define T6030_DART_SEP_ERROR_CLEAR	0x10000000
#define T6030_DART_MTP_ERROR_CLEAR	0x10100000

/* GP PCIe PHY park and clock registers */
#define T6030_GP_PHY_CTRL		0x0
#define T6030_GP_PHY_CFG		0x4
#define T6030_GP_PHY_READY		0x8
#define T6030_GP_PHY_RESET		BIT(7)
#define T6030_GP_PHY_UP			BIT(9)
#define T6030_GP_PHYIP_6C		0x6c
#define T6030_GP_PHYIP_7C		0x7c
#define T6030_GP_AXI2AF_600		0x600
#define T6030_GP_CLK_CTRL		0x0
#define T6030_GP_CLK_BUSY		BIT(31)
#define T6030_GP_POLL_US		1000
#define T6030_GP_PERST_PORTS		2

/* Cluster power manager (CPM) registers */
#define T6030_CPM_CNT0			0x8000
#define T6030_CPM_CNT1			0x8008
#define T6030_CPM_CTL			0x8080
#define T6030_CPM_ENA			0x40f8
#define T6030_CPM_B63_0			0x8400
#define T6030_CPM_B63_1			0x8408
#define T6030_CPM_B63_2			0x0270
#define T6030_CPM_B63_3			0x0250
#define T6030_CPM_TABLE			0x4018
#define T6030_CPM_TABLE_STRIDE		0x10
#define T6030_CPM_CFG			0x4180
#define T6030_CPM_CFG_ON		3
#define T6030_CPM_B63			BIT_ULL(63)

/* SLC plane status registers */
#define T6030_SLC_PLANE_STATUS		0x1c04
#define T6030_SLC_STATUS_ON		0x2100
#define T6030_SLC_PLANES		6

/* CPU cache and WFI sysregs (M3 generation) */
#define T6030_HID4			sys_reg(3, 0, 15, 4, 0)
#define T6030_EHID4			sys_reg(3, 0, 15, 4, 1)
#define T6030_HID4_DISABLE_DC_MVA	BIT_ULL(11)
#define T6030_HID4_DISABLE_DC_SW_L2	BIT_ULL(44)
#define T6030_HID4_DC_MASK		(T6030_HID4_DISABLE_DC_MVA | T6030_HID4_DISABLE_DC_SW_L2)
#define T6030_MPIDR_PCORE		BIT_ULL(16)
#define T6030_CYC_OVRD			sys_reg(3, 5, 15, 5, 0)
#define T6030_CYC_OVRD_WFI_MODE		GENMASK_ULL(25, 24)
#define T6030_CYC_OVRD_DISABLE_WFI_RET	BIT_ULL(0)

static int t6030_slc_off(void);
static void t6030_slc_on(struct apple_sleep *s);

/*
 * DT register-sequence engine (apple,seq-prepare/notice/commit/wake-early/wake)
 */
enum {
	T6030_OP_WRITE, T6030_OP_READ, T6030_OP_SET, T6030_OP_CLEAR, T6030_OP_REWRITE,
	T6030_OP_WAIT_SET, T6030_OP_WAIT_CLEAR, T6030_OP_WRITE16, T6030_OP_WRITE64_HI,
	T6030_OP_CLEAR64, T6030_OP_SET64, T6030_OP_READ64, T6030_OP_RESTORE, T6030_OP_RESTORE64,
	T6030_OP_IF_SAVED, T6030_OP_IF_SAVED64, T6030_OP_SLC_OFF, T6030_OP_CLEAR64_WAY,
};

#define T6030_OP_KIND		GENMASK(7, 0)
#define T6030_OP_OPTIONAL	BIT(8)
#define T6030_OP_RESERVED	GENMASK(15, 9)
#define T6030_OP_TIMEOUT	GENMASK(31, 16)
#define T6030_OP_SPAN		T6030_OP_TIMEOUT

struct t6030_seq {
	const u32 *op;
	unsigned int n;
	u64 *saved;
	bool have_saved;
};

static unsigned int t6030_op_width(u32 kind)
{
	switch (kind) {
	case T6030_OP_WRITE16:
		return 2;
	case T6030_OP_WRITE ... T6030_OP_WAIT_CLEAR:
	case T6030_OP_RESTORE:
	case T6030_OP_IF_SAVED:
		return 4;
	case T6030_OP_WRITE64_HI ... T6030_OP_READ64:
	case T6030_OP_RESTORE64:
	case T6030_OP_IF_SAVED64:
	case T6030_OP_CLEAR64_WAY:
		return 8;
	default:
		return 0;
	}
}

static bool t6030_op_saved(u32 kind)
{
	return kind >= T6030_OP_RESTORE && kind <= T6030_OP_IF_SAVED64;
}

static int t6030_op_check(const u32 *op, unsigned int i, unsigned int n, u32 size, bool saves)
{
	const u32 *e = &op[4 * i];
	u32 kind = FIELD_GET(T6030_OP_KIND, e[0]), span = FIELD_GET(T6030_OP_SPAN, e[0]);
	unsigned int width = t6030_op_width(kind);
	bool wait = kind == T6030_OP_WAIT_SET || kind == T6030_OP_WAIT_CLEAR;
	bool guard = kind == T6030_OP_IF_SAVED || kind == T6030_OP_IF_SAVED64;

	if (kind == T6030_OP_SLC_OFF)
		return ((e[0] & ~T6030_OP_KIND) || e[1] || e[2] || e[3]) ? -ERANGE : 0;
	if (!width || size < width || e[2] > size - width || (e[2] % width) ||
	    (e[0] & T6030_OP_RESERVED))
		return -ERANGE;
	if (((e[0] & T6030_OP_OPTIONAL) && !wait) || (span && !wait && !guard))
		return -ERANGE;
	if (t6030_op_saved(kind) && !saves)
		return -ERANGE;
	if ((kind == T6030_OP_RESTORE || kind == T6030_OP_RESTORE64) && e[3])
		return -ERANGE;
	if (kind == T6030_OP_CLEAR64_WAY) {
		u64 way_off;

		if (hweight32(e[3]) != 1)
			return -ERANGE;
		way_off = (u64)e[2] + 0x1000 + 8ULL * __ffs(e[3]);
		if (way_off > size - 8)
			return -ERANGE;
	}
	if (guard && (!span || span >= n - i))
		return -ERANGE;
	return 0;
}

static int t6030_seq_check_spans(const u32 *op, unsigned int n)
{
	unsigned int i, j;

	for (i = 0; i < n; i++) {
		u32 kind = FIELD_GET(T6030_OP_KIND, op[4 * i]);
		u32 end = i + FIELD_GET(T6030_OP_SPAN, op[4 * i]);

		if (kind != T6030_OP_IF_SAVED && kind != T6030_OP_IF_SAVED64)
			continue;
		for (j = i + 1; j <= end && j < n; j++) {
			u32 inner = FIELD_GET(T6030_OP_KIND, op[4 * j]);

			if ((inner == T6030_OP_IF_SAVED || inner == T6030_OP_IF_SAVED64) &&
			    j + FIELD_GET(T6030_OP_SPAN, op[4 * j]) > end)
				return -ERANGE;
		}
	}
	return 0;
}

static int t6030_seq_get(struct apple_sleep *s, const char *name, struct t6030_seq *seq,
			 u32 (*block_size)(struct apple_sleep *s, u32 b), bool saves)
{
	int len = of_property_count_u32_elems(s->dev->of_node, name);
	bool saved = false;
	unsigned int i;
	u32 *op;

	seq->n = 0;
	seq->saved = NULL;
	seq->have_saved = false;
	if (len <= 0)
		return 0;
	if (len % 4)
		return dev_err_probe(s->dev, -EINVAL, "%s: not in fours\n", name);
	op = devm_kcalloc(s->dev, len, sizeof(*op), GFP_KERNEL);
	if (!op)
		return -ENOMEM;
	if (of_property_read_u32_array(s->dev->of_node, name, op, len))
		return -EINVAL;
	for (i = 0; i < len / 4; i++) {
		u32 kind = FIELD_GET(T6030_OP_KIND, op[4 * i]);
		u32 size = t6030_op_width(kind) ? block_size(s, op[4 * i + 1]) : 0;

		if (t6030_op_check(op, i, len / 4, size, saves)) {
			devm_kfree(s->dev, op);
			return dev_err_probe(s->dev, -ERANGE,
					     "%s: entry %u malformed or out of bounds\n", name, i);
		}
		saved |= t6030_op_saved(kind);
	}
	if (t6030_seq_check_spans(op, len / 4)) {
		devm_kfree(s->dev, op);
		return dev_err_probe(s->dev, -ERANGE, "%s: guard spans cross\n", name);
	}
	if (saved) {
		seq->saved = devm_kcalloc(s->dev, len / 4, sizeof(*seq->saved), GFP_KERNEL);
		if (!seq->saved)
			return -ENOMEM;
	}
	seq->op = op;
	seq->n = len / 4;
	return 0;
}

static void t6030_seq_save(void __iomem *const *blk, struct t6030_seq *seq)
{
	unsigned int i;

	for (i = 0; i < seq->n; i++) {
		const u32 *op = &seq->op[4 * i];
		u32 kind = FIELD_GET(T6030_OP_KIND, op[0]);

		if (!t6030_op_saved(kind))
			continue;
		if (t6030_op_width(kind) == 8)
			seq->saved[i] = readq(blk[op[1]] + op[2]);
		else
			seq->saved[i] = readl(blk[op[1]] + op[2]);
	}
	seq->have_saved = true;
}

static int t6030_seq_run_strict(void __iomem *const *blk, const struct t6030_seq *seq)
{
	unsigned int i;
	u32 v;

	for (i = 0; i < seq->n; i++) {
		const u32 *op = &seq->op[4 * i];
		u32 kind = FIELD_GET(T6030_OP_KIND, op[0]);
		void __iomem *reg = (kind == T6030_OP_SLC_OFF) ? NULL : blk[op[1]] + op[2];
		u32 ms = FIELD_GET(T6030_OP_TIMEOUT, op[0]) ?: 10;
		u32 span = FIELD_GET(T6030_OP_SPAN, op[0]);
		int ret = 0;

		switch (kind) {
		case T6030_OP_WRITE:
			writel(op[3], reg);
			break;
		case T6030_OP_READ:
			readl(reg);
			break;
		case T6030_OP_SET:
			writel(readl(reg) | op[3], reg);
			break;
		case T6030_OP_CLEAR:
			writel(readl(reg) & ~op[3], reg);
			break;
		case T6030_OP_REWRITE:
			writel(readl(reg), reg);
			break;
		case T6030_OP_WAIT_SET:
			ret = readl_poll_timeout_atomic(reg, v, (v & op[3]) == op[3], 1, ms * 1000);
			break;
		case T6030_OP_WAIT_CLEAR:
			ret = readl_poll_timeout_atomic(reg, v, !(v & op[3]), 1, ms * 1000);
			break;
		case T6030_OP_WRITE16:
			writew(op[3], reg);
			break;
		case T6030_OP_WRITE64_HI:
			writeq((u64)op[3] << 32, reg);
			break;
		case T6030_OP_CLEAR64:
			writeq(readq(reg) & ~(u64)op[3], reg);
			break;
		case T6030_OP_SLC_OFF:
			ret = t6030_slc_off();
			break;
		case T6030_OP_CLEAR64_WAY: {
			void __iomem *way = reg + 0x1000 + 8 * __ffs(op[3]);

			readq(way);
			writeq(readq(reg) & ~(u64)op[3], reg);
			readq(way);
			break;
		}
		case T6030_OP_SET64:
			writeq(readq(reg) | op[3], reg);
			break;
		case T6030_OP_READ64:
			readq(reg);
			break;
		case T6030_OP_RESTORE:
			if (seq->have_saved)
				writel(seq->saved[i], reg);
			else
				ret = -ENODATA;
			break;
		case T6030_OP_RESTORE64:
			if (seq->have_saved)
				writeq(seq->saved[i], reg);
			else
				ret = -ENODATA;
			break;
		case T6030_OP_IF_SAVED:
		case T6030_OP_IF_SAVED64:
			if (!seq->have_saved)
				ret = -ENODATA;
			if (ret || !(seq->saved[i] & op[3]))
				i += span;
			break;
		}
		if (ret && !(op[0] & T6030_OP_OPTIONAL))
			return ret;
	}
	return 0;
}

/*
 * Power-domain inventory and wake ordering tables
 */
static const u32 t6030_ps_all[] = {
	0x0, 0x8, 0x10, 0x18, 0x20, 0x28, 0x30, 0x38, 0x40, 0x48,
	0x50, 0x58, 0x60, 0x68, 0x108, 0x110, 0x118, 0x120, 0x138, 0x140,
	0x148, 0x150, 0x158, 0x160, 0x168, 0x170, 0x178, 0x180, 0x190, 0x1a8,
	0x1b8, 0x1c0, 0x1c8, 0x1d0, 0x1d8, 0x1e0, 0x1e8, 0x1f0, 0x1f8, 0x200,
	0x208, 0x210, 0x218, 0x220, 0x228, 0x230, 0x238, 0x240, 0x248, 0x250,
	0x258, 0x260, 0x268, 0x270, 0x278, 0x280, 0x288, 0x290, 0x298, 0x2a0,
	0x2a8, 0x2b0, 0x2b8, 0x2c0, 0x2c8, 0x2d0, 0x2d8, 0x2e0, 0x2e8, 0x2f0,
	0x2f8, 0x300, 0x308, 0x388, 0x390, 0x398, 0x3a0, 0x3a8, 0x3b0, 0x3b8,
	0x3c0, 0x3c8, 0x3d0, 0x3d8, 0x3e0, 0x3e8, 0x3f0, 0x3f8, 0x408, 0x490,
	0x498, 0x4a0, 0x4a8, 0x4b0, 0x4b8, 0x4c0, 0x4c8, 0x4d0, 0x4d8, 0x4e0,
	0x4e8, 0x4f0, 0x4f8, 0x500, 0x508, 0x510, 0x518, 0x520, 0x528, 0x530,
	0x538, 0x540, 0x548, 0x550, 0x558, 0x560, 0x568, 0x570, 0x578, 0x580,
	0x588, 0x590, 0x598, 0x5a0, 0x5a8, 0x5b0, 0x5b8, 0xc00, 0x4000, 0x4008,
	0x4010, 0x4018, 0x4020, 0x4028, 0x8000, 0x8008, 0x8010, 0x8018, 0x8020, 0xc000,
	0xc008, 0xc010, 0xc018, 0x10000,
};

static const u32 t6030_ps_aon_all[] = {
	0x0, 0x58, 0x60, 0x68, 0x70, 0x78, 0x88, 0x90, 0x98, 0xa0,
	0xa8, 0xb0, 0xb8, 0xc0, 0xc8, 0xd0, 0xd8, 0xe0, 0xe8, 0xf0,
};

/*
 * 14 domains staged ON with AUTO_ENABLE across firmware sleep entry.
 */
static const u32 t6030_ps_macos_on[] = {
	0x120,					/* GPIO */
	0x1f0, 0x210, 0x228, 0x230,		/* I2C0/4/7/8 */
	0x260,					/* SPI0 */
	0x2a8, 0x2b0, 0x2b8, 0x2c0, 0x2c8, 0x2d0, /* UART1-6 */
	0x408,					/* DPTX_PHY */
	0x118,					/* DWI */
};

/*
 * 11 ON domains requiring AUTO_ENABLE before sleep commit (9 in ps, 2 in ps-aon).
 */
static const u32 t6030_ps_boot_auto[] = {
	0x110,	/* AIC */
	0x170,	/* SOC_DPE */
	0x238,	/* SPI_P */
	0x240,	/* UART_P */
	0x248,	/* AUDIO_P */
	0x2a0,	/* UART0 */
	0x2e0,	/* DPA0 */
	0x500,	/* APCIE_GP */
	0x568,	/* APCIE_ST */
};

static const u32 t6030_ps_aon_boot_auto[] = {
	T6030_AON_NUB_GPIO,	/* NUB_GPIO */
	T6030_AON_NUB_FABRIC,	/* NUB_FABRIC */
};

/*
 * 25 domains lowered off at commit in child-before-parent order.
 * Always-on CPU and fabric domains are intentionally excluded.
 *
 * In ps-aon, ATC0_USB (0xd8) and ATC0_USB_AON (0xb8) lower before their
 * parent ATC0_COMMON (ps 0x4e0).
 */
static const u32 t6030_ps_aon_macos_off[] = {
	T6030_AON_ATC0_USB,	/* ATC0_USB */
	T6030_AON_ATC0_USB_AON,	/* ATC0_USB_AON */
	0x090,			/* NUB_OCLA */
	0x088,			/* NUB_SPI0 */
};

static const u32 t6030_ps_macos_off[] = {
	0x4f8,					/* ATC3_COMMON */
	0x4e0,					/* ATC0_COMMON */
	0x300, 0x2f8, 0x2f0, 0x2e8,		/* DPA4..1 */
	0x218, 0x1e8, 0x1e0, 0x190, 0x178,	/* I2C5, FPWM2/1, AFT0, PMGR_SOC_OCLA */
	0x158, 0x150, 0x148, 0x140, 0x138,	/* PMS_FPWM4..0 */
	0x108,					/* MSG */
	0x398, 0x390,				/* MCA3, MCA2 */
	0x4e8, 0x4f0,				/* ATC1/2_COMMON */
};

/*
 * Coprocessor/PHY power words lowered in macOS's two-write form:
 * SIO_CPU, PMP, PMS_SRAM, and APCIE_PHY_SW.
 */
enum { T6030_LOWER_SIO_CPU, T6030_LOWER_PMP, T6030_LOWER_PMS_SRAM, T6030_LOWER_PHY };

static const u32 t6030_lowered[] = {
	T6030_PS_SIO_CPU, T6030_PS_PMP, T6030_PS_PMS_SRAM, T6030_PS_APCIE_PHY_SW,
};

static const u32 t6030_lowered_macos[][2] = {
	{ 0x0400004f, 0x04000340 },	/* SIO_CPU */
	{ 0x0f0f00ff, 0x0f0f03f0 },	/* PMP */
	{ 0x0000000f, 0x00000300 },	/* PMS_SRAM */
	{ 0x0400004f, 0x04000340 },	/* APCIE_PHY_SW */
};

/* SIO and SIO_CPU: apple,seq-commit clears AUTO_ENABLE */
static const u32 t6030_auto_off[] = { T6030_PS_SIO, T6030_PS_SIO_CPU };

/*
 * Wake PS restore order,
 * split around seq-wake and the SPMI notify mask restore.
 */
#define T6030_AON(offset)		(SLEEP_PS_WAKE_AON | (offset))

static const u32 t6030_ps_wake_early[] = {
	0xc00, T6030_AON(0x98), 0x110, 0x118, 0x120, 0x170, 0x1b8, 0x1f0, 0x210, 0x228, 0x230,
	0x238, 0x240, 0x248, 0x260, 0x2a0, 0x2a8, 0x2b0, 0x2b8, 0x2c0, 0x2c8, 0x2d0, 0x2e0,
	0x408, 0x500, 0x510, 0x558, 0x568, 0x5b0,
};

static const u32 t6030_ps_wake_mid[] = {
	0x5b8, 0x2d8, 0x308, 0x388, 0x390, 0x398, T6030_PS_PMS_SRAM, T6030_PS_PMP, 0x1d0,
};

static const u32 t6030_ps_wake_late[] = {
	0x3b8, 0x3d8, 0x3e0, 0x3c0, 0x3f0, 0x3f8, 0x1c0, 0x258, 0x10000, 0x1f8, 0x208, 0x200,
	0x270,
};

static const u32 t6030_ps_wake_order[] = {
	0xc00, 0x110, 0x118, 0x120, 0x170, 0x1b8, 0x1f0, 0x210, 0x228, 0x230, 0x238, 0x240,
	0x248, 0x260, 0x2a0, 0x2a8, 0x2b0, 0x2b8, 0x2c0, 0x2c8, 0x2d0, 0x2e0, 0x408, 0x500,
	0x510, 0x558, 0x568, 0x5b0,
	0x5b8, 0x2d8, 0x308, 0x388, 0x390, 0x398, 0x4d0, 0x4c8, 0x1d0,
	0x3b8, 0x3d8, 0x3e0, 0x3c0, 0x3f0, 0x3f8, 0x1c0, 0x258, 0x10000, 0x1f8, 0x208, 0x200,
	0x270,
};

static const u32 t6030_ps_aon_wake_order[] = { T6030_AON_NUB_GPIO };

static const struct apple_sleep_words t6030_wake_early_words = SLEEP_WORDS(t6030_ps_wake_early);
static const struct apple_sleep_words t6030_wake_mid_words = SLEEP_WORDS(t6030_ps_wake_mid);
static const struct apple_sleep_words t6030_wake_late_words = SLEEP_WORDS(t6030_ps_wake_late);
static const u32 t6030_i2c6_regs[] = { 0x38, 0x30, 0x2c };

/*
 * "mca-switch": the MCA audio clock muxes. The boot loader points mux i at NCO
 * channel i (source 5 + i: aura's clk_set_mca_muxes(), from ADT
 * /arm-io/mca-switch reg[2]); at source 0 the MCA clusters run from the 24 MHz
 * reference and audio plays about 7 times too fast. A mux finishes a switch,
 * clearing T6030_MCA_SWITCH_BUSY, only while the source it leaves runs.
 */
#define T6030_MCA_SWITCHES		4
#define T6030_MCA_SWITCH_SRC		GENMASK(27, 24)
#define T6030_MCA_SWITCH_BUSY		BIT(30)
#define T6030_MCA_SWITCH_SRC_NCO0	5
#define T6030_MCA_SWITCH_POLL_US	100
#define T6030_NCO_COMPATIBLE		"apple,t6030-nco"
#define T6030_NCO_CHANS			5
#define T6030_NCO_STRIDE		0x4000
#define T6030_NCO_CTRL_EN		BIT(31)

struct t6030_ps_wake_sample {
	u32 before, saved, active, after;
	u32 us;
};

/* Singleton T6030 sleep provider state */
static struct t6030_sleep {
	void __iomem *blk[T6030_BLOCKS];
	u32 blk_size[T6030_BLOCKS];
	struct t6030_seq prepare, notice, commit, wake_early, wake;

	void __iomem *gp_phy, *gp_phy_ip, *gp_clkgen, *gp_axi2af;
	void __iomem *gp_cio3pll, *gp_rc, *gp_phy_common, *gp_phy_block;
	/* The loader's copies of the ADT's /arm-io/apcie tables, for the wake */
	struct apple_tunable *gp_axi2af_t, *gp_cio3pll_t, *gp_clkgen_t, *gp_phy_t;
	struct apple_tunable *gp_phy_ip_pll_t, *gp_phy_ip_lanes_t;
	u32 perst_pin[T6030_GP_PERST_PORTS];
	bool perst_valid[T6030_GP_PERST_PORTS];
	int gp_park_ret;

	void __iomem *ptd_read, *ptd_update, *ptd_ctrl;
	void __iomem *pmp_mbox, *mtp_dart, *dart_sep, *i2c6, *mca_switch, *nco;
	void __iomem *cpm[2];
	void __iomem *slc_multicast[2];
	void __iomem *qblk[T6030_QBLK_COUNT];

	bool pcie_host_owned;
	bool mem_configured;
	bool slc_disabled;
	u32 atc_saved[T6030_ATC_WORDS];
	u32 atc_lowered;
	u32 i2c6_ps_saved;
	u32 i2c6_regs_saved[ARRAY_SIZE(t6030_i2c6_regs)];
	bool i2c6_ps_staged;
	bool i2c6_saved;
	u32 mca_switch_saved[T6030_MCA_SWITCHES];
	bool mca_switch_saved_valid;
	unsigned int mca_switch_stuck;

	u32 notify_saved[2];
	bool notify_staged;
	u32 wake_saved[T6030_WAKE_WORDS];
	bool wake_masks_staged;
	u32 wake_pending[T6030_WAKE_WORDS];
	u32 wake_status[T6030_WAKE_WORDS];

	u8 alarm_compare[4];
	bool alarm_valid;
	bool pmu_wake_pending;

	u32 gate_dispext1_saved;
	bool gate_dispext1_staged;
	u32 ptd_sleep_ctrl_saved;
	bool ptd_sleep_ctrl_staged;

	u32 lowered_saved[ARRAY_SIZE(t6030_lowered)];
	unsigned int nlowered;
	struct t6030_ps_wake_sample pms_sram_wake, pmp_wake;
	u32 pmp_wake_timeout;
	bool pmp_wake_sampled;
	u32 auto_off_saved[ARRAY_SIZE(t6030_auto_off)];
	bool auto_staged;

	/* Pre-sleep PS save/restore state for display-off staging and commit lowering */
	u32 ps_on_saved[ARRAY_SIZE(t6030_ps_on_order)];
	u32 ps_auto_saved[ARRAY_SIZE(t6030_ps_auto_order)];
	bool ps_display_staged;
	u32 ps_lower_saved[ARRAY_SIZE(t6030_ps_lower_order)];
	DECLARE_BITMAP(ps_lowered, ARRAY_SIZE(t6030_ps_lower_order));
	u32 dart_sep_err_mask_saved, dart_sep_704_saved;
	bool dart_sep_staged;
	u32 ps_extra_saved[ARRAY_SIZE(t6030_ps_entries)];
	DECLARE_BITMAP(ps_extra_lowered, ARRAY_SIZE(t6030_ps_entries));
} t6030;

static struct apple_sleep_smc_policy t6030_smc_policy;

/*
 * Cache maintenance (HID4/EHID4 unblocked PoP/PoC)
 */
static __always_inline u64 t6030_dc_unblock(void)
{
	bool pcore = read_cpuid_mpidr() & T6030_MPIDR_PCORE;
	u64 hid4 = pcore ? read_sysreg_s(T6030_HID4) : read_sysreg_s(T6030_EHID4);

	if (hid4 & T6030_HID4_DC_MASK) {
		if (pcore)
			write_sysreg_s(hid4 & ~T6030_HID4_DC_MASK, T6030_HID4);
		else
			write_sysreg_s(hid4 & ~T6030_HID4_DC_MASK, T6030_EHID4);
		isb();
	}
	return hid4;
}

static __always_inline void t6030_dc_reblock(u64 hid4)
{
	if (!(hid4 & T6030_HID4_DC_MASK))
		return;
	if (read_cpuid_mpidr() & T6030_MPIDR_PCORE)
		write_sysreg_s(hid4, T6030_HID4);
	else
		write_sysreg_s(hid4, T6030_EHID4);
	isb();
}

static void t6030_clean_range(unsigned long start, unsigned long end)
{
	unsigned long line = 4UL << ((read_cpuid_cachetype() >> CTR_EL0_DminLine_SHIFT) & 0xf);
	unsigned int dpb = cpuid_feature_extract_unsigned_field(read_sysreg(id_aa64isar1_el1),
								ID_AA64ISAR1_EL1_DPB_SHIFT);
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
	dsb(sy);
}

static __always_inline void t6030_clean_all_levels(void)
{
	u64 clidr, ccidx, lvl, ctype, ccsidr, lshift, way, mset, wshift, set, tmp;

	asm volatile(
		"dsb sy\n\t"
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
		: [clidr] "=&r"(clidr), [ccidx] "=&r"(ccidx), [lvl] "=&r"(lvl),
		  [ctype] "=&r"(ctype), [ccsidr] "=&r"(ccsidr), [lshift] "=&r"(lshift),
		  [way] "=&r"(way), [mset] "=&r"(mset), [wshift] "=&r"(wshift),
		  [set] "=&r"(set), [tmp] "=&r"(tmp)
		:
		: "cc", "memory");
}

static bool t6030_va_mapped(unsigned long addr)
{
	pgd_t *pgdp = pgd_offset_k(addr);
	p4d_t *p4dp;
	pud_t *pudp, pud;
	pmd_t *pmdp, pmd;

	if (pgd_none(READ_ONCE(*pgdp)) || pgd_bad(READ_ONCE(*pgdp)))
		return false;
	p4dp = p4d_offset(pgdp, addr);
	if (p4d_none(READ_ONCE(*p4dp)) || p4d_bad(READ_ONCE(*p4dp)))
		return false;
	pudp = pud_offset(p4dp, addr);
	pud = READ_ONCE(*pudp);
	if (pud_none(pud))
		return false;
	if (pud_leaf(pud))
		return pud_valid(pud);
	if (pud_bad(pud))
		return false;
	pmdp = pmd_offset(pudp, addr);
	pmd = READ_ONCE(*pmdp);
	if (pmd_none(pmd))
		return false;
	if (pmd_leaf(pmd))
		return pmd_valid(pmd);
	if (pmd_bad(pmd))
		return false;
	return pte_valid(READ_ONCE(*pte_offset_kernel(pmdp, addr)));
}

struct t6030_run {
	unsigned long start, end;
};

static void t6030_run_add(struct t6030_run *r, unsigned long va)
{
	if (r->start && va == r->end) {
		r->end += PAGE_SIZE;
		return;
	}
	if (r->start)
		t6030_clean_range(r->start, r->end);
	r->start = va;
	r->end = va + PAGE_SIZE;
}

static void t6030_run_end(struct t6030_run *r)
{
	if (r->start)
		t6030_clean_range(r->start, r->end);
	r->start = 0;
}

static void t6030_clean_obj(const void *p, size_t size)
{
	if (p && size)
		t6030_clean_range((unsigned long)p, (unsigned long)p + size);
}

static void t6030_sleep_clean_ram(void)
{
	struct t6030_run run = {};
	struct memblock_region *reg;
	unsigned long va;
	u64 hid4 = t6030_dc_unblock();

	for_each_mem_region(reg) {
		unsigned long pfn = PFN_UP(reg->base), end = PFN_DOWN(reg->base + reg->size);

		if (memblock_is_nomap(reg))
			continue;
		while (pfn < end) {
			struct page *page;
			unsigned long nr = 1;

			if (!pfn_valid(pfn)) {
				t6030_run_end(&run);
				pfn++;
				continue;
			}
			page = pfn_to_page(pfn);
			if (PageBuddy(page)) {
				unsigned long order = page_private(page);

				if (order <= MAX_PAGE_ORDER && IS_ALIGNED(pfn, 1UL << order))
					nr = min(1UL << order, end - pfn);
				t6030_run_end(&run);
				pfn += nr;
				continue;
			}
			va = (unsigned long)page_address(page);
			if (!PageOffline(page) && va && t6030_va_mapped(va))
				t6030_run_add(&run, va);
			else
				t6030_run_end(&run);
			pfn++;
		}
		t6030_run_end(&run);
	}
	for (va = (unsigned long)_text & PAGE_MASK; va < PAGE_ALIGN((unsigned long)_end);
	     va += PAGE_SIZE) {
		if (t6030_va_mapped(va))
			t6030_run_add(&run, va);
		else
			t6030_run_end(&run);
	}
	t6030_run_end(&run);
	t6030_dc_reblock(hid4);
}

static void t6030_sleep_clean(struct apple_sleep *s)
{
	unsigned int i, stash_n = mpidr_hash_size();
	size_t pcpu = __per_cpu_end - __per_cpu_start;
	u64 hid4 = t6030_dc_unblock();

	t6030_clean_range((unsigned long)_sdata, (unsigned long)_end);
	for_each_possible_cpu(i)
		t6030_clean_obj(__per_cpu_start + per_cpu_offset(i), pcpu);
	t6030_clean_obj(task_stack_page(current), THREAD_SIZE);
	t6030_clean_obj(current, sizeof(*current));
	t6030_clean_obj(s, sizeof(*s));
	t6030_clean_obj(s->ps_commit, s->ps_all.count * sizeof(*s->ps_commit));
	t6030_clean_obj(s->ps_aon_commit, s->ps_aon_all.count * sizeof(*s->ps_aon_commit));
	if (s->pins_saved && s->npins)
		t6030_clean_obj(s->pins_saved, s->npins * sizeof(*s->pins_saved));
	if (s->pins_skip && s->npins)
		t6030_clean_obj(s->pins_skip,
				BITS_TO_LONGS(s->npins) * sizeof(*s->pins_skip));
	for (i = 0; i < 2; i++) {
		const struct t6030_seq *seq = i ? &t6030.wake : &t6030.wake_early;

		t6030_clean_obj(seq->op, 4 * seq->n * sizeof(*seq->op));
		if (seq->saved)
			t6030_clean_obj(seq->saved, seq->n * sizeof(*seq->saved));
	}
	t6030_clean_obj(&t6030, sizeof(t6030));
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

/*
 * SPMI / PMU helpers (USID 0xb)
 */
static int t6030_spmi_xfer(void __iomem *spmi, u8 usid, u32 mask, u8 opcode, u16 address,
			   const u8 *wr, u8 *rd, unsigned int len)
{
	u8 command = opcode | (len - 1);
	unsigned int i, n;
	u32 value, data;
	int ret = 0;

	if (!len || len > 8 || !!wr == !!rd)
		return -EINVAL;
	readl(spmi + SPMI_STATUS);
	writel(mask, spmi + SPMI_NOTIFY_ENABLE);
	writel((u32)address << 16 | SPMI_CMD_ACTIVE | (u32)usid << 8 | command,
	       spmi + SPMI_CMD);
	for (i = 0; wr && i < len; i += 4) {
		data = 0;
		for (n = 0; n < min(4U, len - i); n++)
			data |= (u32)wr[i + n] << (8 * n);
		writel(data, spmi + SPMI_CMD);
	}
	if (!readl_poll_timeout_atomic(spmi + SPMI_NOTIFY_ACK, value,
				       value & T6030_SPMI_DONE, 1, T6030_SPMI_POLL_US))
		writel(T6030_SPMI_DONE, spmi + SPMI_NOTIFY_ACK);
	if (readl_poll_timeout_atomic(spmi + SPMI_STATUS, value,
				      !(value & T6030_SPMI_RX_EMPTY), 1, T6030_SPMI_POLL_US))
		return -ETIMEDOUT;
	value = readl(spmi + SPMI_REPLY);
	if ((value & 0xff) != command || ((value >> 8) & 0x7f) != usid ||
	    (wr && !(value & SPMI_CMD_ACTIVE)))
		ret = -EIO;
	/* Each received byte must pass parity, just as in the SPMI driver. */
	if (rd && (~FIELD_GET(T6030_SPMI_FRAME_PARITY, value) & GENMASK(len - 1, 0)))
		ret = -EIO;
	for (i = 0; !ret && rd && i < len; i += 4) {
		if (readl(spmi + SPMI_STATUS) & T6030_SPMI_RX_EMPTY) {
			ret = -EIO;
			break;
		}
		data = readl(spmi + SPMI_REPLY);
		for (n = 0; n < min(4U, len - i); n++)
			rd[i + n] = data >> (8 * n);
	}
	for (i = 0; i < SPMI_DRAIN_MAX && !(readl(spmi + SPMI_STATUS) & T6030_SPMI_RX_EMPTY); i++)
		readl(spmi + SPMI_REPLY);
	return ret;
}

static int t6030_pmu_xfer(struct apple_sleep *s, u32 mask, u8 opcode, u16 address,
			  const u8 *wr, u8 *rd, unsigned int len)
{
	return t6030_spmi_xfer(s->spmi, s->soc->pmu_usid, mask, opcode, address, wr, rd, len);
}

/* Read and clear boot PMU stage/status latches at probe */
static void t6030_last_pmu_boot(struct apple_sleep *s)
{
	u32 runtime = readl(s->spmi + SPMI_NOTIFY_ENABLE);
	u8 stage = 0, v = 0, stat[4] = {}, zero[4] = {};

	t6030_pmu_xfer(s, runtime & ~T6030_SPMI_DONE, T6030_SPMI_EXT_READL, 0xf801, NULL, &stage, 1);
	t6030_pmu_xfer(s, runtime & ~T6030_SPMI_DONE, T6030_SPMI_EXT_READL, 0xf803, NULL, &v, 1);
	t6030_pmu_xfer(s, runtime & ~T6030_SPMI_DONE, T6030_SPMI_EXT_READL, 0xf808, NULL, stat, 4);
	t6030_pmu_xfer(s, runtime & ~T6030_SPMI_DONE, T6030_SPMI_EXT_WRITEL, 0xf803, zero, NULL, 1);
	t6030_pmu_xfer(s, runtime & ~T6030_SPMI_DONE, T6030_SPMI_EXT_WRITEL, 0xf808, zero, NULL, 4);
	writel(runtime, s->spmi + SPMI_NOTIFY_ENABLE);
	dev_info(s->dev, "T6030: PMU boot stage 0xf801=%#x 0xf803=%#x 0xf808=%*phN\n",
		 stage, v, (int)sizeof(stat), stat);
}

/* Drain PMU status registers before arming sleep entry */
static void t6030_last_pmu_reads(struct apple_sleep *s)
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
		t6030_pmu_xfer(s, mask, T6030_SPMI_EXT_READL, reads[i].reg, NULL, buf,
			       reads[i].len);
	writel(runtime, s->spmi + SPMI_NOTIFY_ENABLE);
}

static void t6030_alarm_snapshot(struct apple_sleep *s, u32 runtime_mask)
{
	u32 mask = runtime_mask & ~T6030_SPMI_DONE;
	u8 ctl = 0, rmask = 0, ticks[6] = {};
	u32 compare, now;

	t6030.alarm_valid = false;
	if (t6030_pmu_xfer(s, mask, T6030_SPMI_EXT_READL, T6030_RTC_CTL, NULL, &ctl, 1) ||
	    t6030_pmu_xfer(s, mask, T6030_SPMI_EXT_READL, T6030_RTC_MASK, NULL, &rmask, 1) ||
	    t6030_pmu_xfer(s, mask, T6030_SPMI_EXT_READL, T6030_RTC_COMPARE, NULL,
			   t6030.alarm_compare, 4) ||
	    t6030_pmu_xfer(s, mask, T6030_SPMI_EXT_READL, T6030_RTC_COUNTER, NULL, ticks, 6))
		goto out;
	compare = get_unaligned_le32(t6030.alarm_compare);
	now = get_unaligned_le32(ticks + 2);
	t6030.alarm_valid = (ctl & T6030_RTC_CTL_ARMED) && !(rmask & BIT(0)) &&
			    (s32)(compare - now) > 0;
out:
	writel(runtime_mask, s->spmi + SPMI_NOTIFY_ENABLE);
}

static void t6030_last_alarm_disarm(struct apple_sleep *s)
{
	u32 runtime = readl(s->spmi + SPMI_NOTIFY_ENABLE);
	u8 v = 0x01;

	t6030_pmu_xfer(s, runtime & ~T6030_SPMI_DONE, T6030_SPMI_EXT_WRITEL, T6030_RTC_CTL,
		       &v, NULL, 1);
	writel(runtime, s->spmi + SPMI_NOTIFY_ENABLE);
}

/*
 * CPM, cluster power-gate, and AMCC/DCS memory configuration.
 * Table values are captured from the macOS 27.2 (26B123) J516s (T6030)
 * boot and deep-sleep reference traces.
 */
static const u16 t6030_cpm_table[] = {
	0x8a0f, 0x800f, 0x8c0f, 0x9c0f, 0x9e0f, 0x810f, 0xb90f, 0xbe0f, 0xbf0f, 0xd40f, 0x980f,
};

static const u32 t6030_cpm_cfg[] = { 0, 0, 0xffffffff, 0, 0, 0, 0x6665, 0 };

static void t6030_cpm_b63(unsigned int c, u16 off, bool on)
{
	u64 v = readq(t6030.cpm[c] + off);

	writeq(on ? v | T6030_CPM_B63 : v & ~T6030_CPM_B63, t6030.cpm[c] + off);
}

static void __iomem *t6030_ioremap(struct device *dev, const struct resource *res)
{
	void __iomem *base;

	if (res->flags & IORESOURCE_MEM_NONPOSTED) {
		base = ioremap_np(res->start, resource_size(res));
		if (!base ||
		    devm_add_action_or_reset(dev, apple_sleep_iounmap, (void __force *)base))
			return NULL;
		return base;
	}
	return devm_ioremap(dev, res->start, resource_size(res));
}

static void t6030_cpm_init(void)
{
	unsigned int c, i;

	if (!t6030.cpm[0] || !t6030.cpm[1])
		return;
	for (c = 0; c < 2; c++) {
		writeq(0, t6030.cpm[c] + T6030_CPM_CNT0);
		writeq(0, t6030.cpm[c] + T6030_CPM_CNT1);
		writeq(readq(t6030.cpm[c] + T6030_CPM_CTL), t6030.cpm[c] + T6030_CPM_CTL);
		writeq(1, t6030.cpm[c] + T6030_CPM_ENA);
	}
	for (c = 0; c < 2; c++) {
		t6030_cpm_b63(c, T6030_CPM_B63_0, true);
		t6030_cpm_b63(c, T6030_CPM_B63_1, true);
	}
	for (c = 0; c < 2; c++)
		t6030_cpm_b63(c, T6030_CPM_B63_2, true);
	for (c = 0; c < 2; c++)
		t6030_cpm_b63(c, T6030_CPM_B63_3, true);
	for (c = 0; c < 2; c++) {
		writeq(1, t6030.cpm[c] + T6030_CPM_ENA);
		for (i = 0; i < ARRAY_SIZE(t6030_cpm_table); i++)
			writeq(t6030_cpm_table[i],
			       t6030.cpm[c] + T6030_CPM_TABLE + T6030_CPM_TABLE_STRIDE * i);
	}
	for (c = 0; c < 2; c++) {
		for (i = 0; i < ARRAY_SIZE(t6030_cpm_cfg); i++)
			writeq(t6030_cpm_cfg[i], t6030.cpm[c] + T6030_CPM_CFG + 8 * i);
		writeq(T6030_CPM_CFG_ON, t6030.cpm[c] + T6030_CPM_CFG);
	}
}

static void t6030_cpm_entry(void)
{
	unsigned int c;

	if (!t6030.cpm[0] || !t6030.cpm[1])
		return;
	for (c = 0; c < 2; c++)
		writeq(0, t6030.cpm[c] + T6030_CPM_CTL);
	for (c = 0; c < 2; c++)
		t6030_cpm_b63(c, T6030_CPM_B63_3, false);
	for (c = 0; c < 2; c++)
		t6030_cpm_b63(c, T6030_CPM_B63_2, false);
	for (c = 0; c < 2; c++) {
		t6030_cpm_b63(c, T6030_CPM_B63_0, false);
		t6030_cpm_b63(c, T6030_CPM_B63_1, false);
	}
}

static void t6030_pwrgate_init(struct apple_sleep *s)
{
	writel(T6030_PWRGATE_ENABLE, s->pwrgate + T6030_PWRGATE_E_CLUSTER);
	writel(T6030_PWRGATE_ENABLE, s->pwrgate + T6030_PWRGATE_P_CLUSTER);
	readl(s->pwrgate + T6030_PWRGATE_P_CLUSTER);
}

struct t6030_mem_write {
	u8 blk;
	u32 off;
	u8 width;
	u64 val;
};

/*
 * AMCC/DCS memory controller sleep-config register writes captured from the
 * macOS 27.2 (26B123) J516s (T6030) boot and deep-sleep wake traces.
 */
static const struct t6030_mem_write t6030_mem_config[] = {
	{ T6030_BLK_AMCC0, 0x24010, 64, 0x110000100501000ULL },
	{ T6030_BLK_AMCC0, 0x24018, 64, 0xff000000000ULL },
	{ T6030_BLK_AMCC0, 0x24000, 64, 0x1ULL },
	{ T6030_BLK_AMCC0, 0x24020, 64, 0x210000100501000ULL },
	{ T6030_BLK_AMCC0, 0x24028, 64, 0xff000000000ULL },
	{ T6030_BLK_AMCC0, 0x24000, 64, 0x3ULL },
	{ T6030_BLK_AMCC0, 0x24030, 64, 0x110000000500000ULL },
	{ T6030_BLK_AMCC0, 0x24038, 64, 0xff000000000ULL },
	{ T6030_BLK_AMCC0, 0x24000, 64, 0x7ULL },
	{ T6030_BLK_AMCC0, 0x24040, 64, 0x210000000500000ULL },
	{ T6030_BLK_AMCC0, 0x24048, 64, 0xff000000000ULL },
	{ T6030_BLK_AMCC0, 0x24000, 64, 0xfULL },
	{ T6030_BLK_AMCC0, 0x24050, 64, 0x11000311492a100ULL },
	{ T6030_BLK_AMCC0, 0x24058, 64, 0xff000000000ULL },
	{ T6030_BLK_AMCC0, 0x24000, 64, 0x1fULL },
	{ T6030_BLK_AMCC0, 0x24060, 64, 0x21000311492a100ULL },
	{ T6030_BLK_AMCC0, 0x24068, 64, 0xff000000000ULL },
	{ T6030_BLK_AMCC0, 0x24000, 64, 0x3fULL },
	{ T6030_BLK_AMCC0, 0x24070, 64, 0x11000121c4121c0ULL },
	{ T6030_BLK_AMCC0, 0x24078, 64, 0xff000000000ULL },
	{ T6030_BLK_AMCC0, 0x24000, 64, 0x7fULL },
	{ T6030_BLK_AMCC0, 0x24080, 64, 0x21000121c4121c0ULL },
	{ T6030_BLK_AMCC0, 0x24088, 64, 0xff000000000ULL },
	{ T6030_BLK_AMCC0, 0x24000, 64, 0xffULL },
	{ T6030_BLK_AMCC0, 0x24090, 64, 0x110001129b11280ULL },
	{ T6030_BLK_AMCC0, 0x24098, 64, 0xff000000000ULL },
	{ T6030_BLK_AMCC0, 0x24000, 64, 0x1ffULL },
	{ T6030_BLK_AMCC0, 0x240a0, 64, 0x210001129b11280ULL },
	{ T6030_BLK_AMCC0, 0x240a8, 64, 0xff000000000ULL },
	{ T6030_BLK_AMCC0, 0x24000, 64, 0x3ffULL },
	{ T6030_BLK_AMCC0, 0x240b0, 64, 0x110001048310480ULL },
	{ T6030_BLK_AMCC0, 0x240b8, 64, 0xff000000000ULL },
	{ T6030_BLK_AMCC0, 0x24000, 64, 0x7ffULL },
	{ T6030_BLK_AMCC0, 0x240c0, 64, 0x210001048310480ULL },
	{ T6030_BLK_AMCC0, 0x240c8, 64, 0xff000000000ULL },
	{ T6030_BLK_AMCC0, 0x24000, 64, 0xfffULL },
	{ T6030_BLK_AMCC0, 0x240d0, 64, 0x110001263c12600ULL },
	{ T6030_BLK_AMCC0, 0x240d8, 64, 0xff000000000ULL },
	{ T6030_BLK_AMCC0, 0x24000, 64, 0x1fffULL },
	{ T6030_BLK_AMCC0, 0x240e0, 64, 0x210001263c12600ULL },
	{ T6030_BLK_AMCC0, 0x240e8, 64, 0xff000000000ULL },
	{ T6030_BLK_AMCC0, 0x24000, 64, 0x3fffULL },
	{ T6030_BLK_AMCC0, 0x240f0, 64, 0x11000104c5104c0ULL },
	{ T6030_BLK_AMCC0, 0x240f8, 64, 0xff000000000ULL },
	{ T6030_BLK_AMCC0, 0x24000, 64, 0x7fffULL },
	{ T6030_BLK_AMCC0, 0x24100, 64, 0x21000104c5104c0ULL },
	{ T6030_BLK_AMCC0, 0x24108, 64, 0xff000000000ULL },
	{ T6030_BLK_AMCC0, 0x24000, 64, 0xffffULL },
	{ T6030_BLK_AMCC0, 0x64010, 64, 0x11000106c9106c0ULL },
	{ T6030_BLK_AMCC0, 0x64018, 64, 0xff000000000ULL },
	{ T6030_BLK_AMCC0, 0x64000, 64, 0x1ULL },
	{ T6030_BLK_AMCC0, 0x64020, 64, 0x21000106c9106c0ULL },
	{ T6030_BLK_AMCC0, 0x64028, 64, 0xff000000000ULL },
	{ T6030_BLK_AMCC0, 0x64000, 64, 0x3ULL },
	{ T6030_BLK_AMCC0, 0x64030, 64, 0x110001018410180ULL },
	{ T6030_BLK_AMCC0, 0x64038, 64, 0xff000000000ULL },
	{ T6030_BLK_AMCC0, 0x64000, 64, 0x7ULL },
	{ T6030_BLK_AMCC0, 0x64040, 64, 0x210001018410180ULL },
	{ T6030_BLK_AMCC0, 0x64048, 64, 0xff000000000ULL },
	{ T6030_BLK_AMCC0, 0x64000, 64, 0xfULL },
	{ T6030_BLK_AMCC0, 0x64050, 64, 0x110001131411300ULL },
	{ T6030_BLK_AMCC0, 0x64058, 64, 0xff000000000ULL },
	{ T6030_BLK_AMCC0, 0x64000, 64, 0x1fULL },
	{ T6030_BLK_AMCC0, 0x64060, 64, 0x210001131411300ULL },
	{ T6030_BLK_AMCC0, 0x64068, 64, 0xff000000000ULL },
	{ T6030_BLK_AMCC0, 0x64000, 64, 0x3fULL },
	{ T6030_BLK_AMCC0, 0x64070, 64, 0x110001135411340ULL },
	{ T6030_BLK_AMCC0, 0x64078, 64, 0xff000000000ULL },
	{ T6030_BLK_AMCC0, 0x64000, 64, 0x7fULL },
	{ T6030_BLK_AMCC0, 0x64080, 64, 0x210001135411340ULL },
	{ T6030_BLK_AMCC0, 0x64088, 64, 0xff000000000ULL },
	{ T6030_BLK_AMCC0, 0x64000, 64, 0xffULL },
	{ T6030_BLK_AMCC0, 0x64090, 64, 0x110001371e13700ULL },
	{ T6030_BLK_AMCC0, 0x64098, 64, 0xff000000000ULL },
	{ T6030_BLK_AMCC0, 0x64000, 64, 0x1ffULL },
	{ T6030_BLK_AMCC0, 0x640a0, 64, 0x210001371e13700ULL },
	{ T6030_BLK_AMCC0, 0x640a8, 64, 0xff000000000ULL },
	{ T6030_BLK_AMCC0, 0x64000, 64, 0x3ffULL },
	{ T6030_BLK_AMCC0, 0x640b0, 64, 0x110001375e13740ULL },
	{ T6030_BLK_AMCC0, 0x640b8, 64, 0xff000000000ULL },
	{ T6030_BLK_AMCC0, 0x64000, 64, 0x7ffULL },
	{ T6030_BLK_AMCC0, 0x640c0, 64, 0x210001375e13740ULL },
	{ T6030_BLK_AMCC0, 0x640c8, 64, 0xff000000000ULL },
	{ T6030_BLK_AMCC0, 0x64000, 64, 0xfffULL },
	{ T6030_BLK_AMCC0, 0x640d0, 64, 0x110001379e13780ULL },
	{ T6030_BLK_AMCC0, 0x640d8, 64, 0xff000000000ULL },
	{ T6030_BLK_AMCC0, 0x64000, 64, 0x1fffULL },
	{ T6030_BLK_AMCC0, 0x640e0, 64, 0x210001379e13780ULL },
	{ T6030_BLK_AMCC0, 0x640e8, 64, 0xff000000000ULL },
	{ T6030_BLK_AMCC0, 0x64000, 64, 0x3fffULL },
	{ T6030_BLK_AMCC0, 0x640f0, 64, 0x11000137de137c0ULL },
	{ T6030_BLK_AMCC0, 0x640f8, 64, 0xff000000000ULL },
	{ T6030_BLK_AMCC0, 0x64000, 64, 0x7fffULL },
	{ T6030_BLK_AMCC0, 0x64100, 64, 0x21000137de137c0ULL },
	{ T6030_BLK_AMCC0, 0x64108, 64, 0xff000000000ULL },
	{ T6030_BLK_AMCC0, 0x64000, 64, 0xffffULL },
	{ T6030_BLK_AMCC0, 0xa4010, 64, 0x110001359713580ULL },
	{ T6030_BLK_AMCC0, 0xa4018, 64, 0xff000000000ULL },
	{ T6030_BLK_AMCC0, 0xa4000, 64, 0x1ULL },
	{ T6030_BLK_AMCC0, 0xa4020, 64, 0x210001359713580ULL },
	{ T6030_BLK_AMCC0, 0xa4028, 64, 0xff000000000ULL },
	{ T6030_BLK_AMCC0, 0xa4000, 64, 0x3ULL },
	{ T6030_BLK_AMCC0, 0xa4030, 64, 0x110001364713640ULL },
	{ T6030_BLK_AMCC0, 0xa4038, 64, 0xff000000000ULL },
	{ T6030_BLK_AMCC0, 0xa4000, 64, 0x7ULL },
	{ T6030_BLK_AMCC0, 0xa4040, 64, 0x210001364713640ULL },
	{ T6030_BLK_AMCC0, 0xa4048, 64, 0xff000000000ULL },
	{ T6030_BLK_AMCC0, 0xa4000, 64, 0xfULL },
	{ T6030_BLK_AMCC0, 0xa4050, 64, 0x11000102e9102c0ULL },
	{ T6030_BLK_AMCC0, 0xa4058, 64, 0xff000000000ULL },
	{ T6030_BLK_AMCC0, 0xa4000, 64, 0x1fULL },
	{ T6030_BLK_AMCC0, 0xa4060, 64, 0x21000102e9102c0ULL },
	{ T6030_BLK_AMCC0, 0xa4068, 64, 0xff000000000ULL },
	{ T6030_BLK_AMCC0, 0xa4000, 64, 0x3fULL },
	{ T6030_BLK_AMCC0, 0xa4070, 64, 0x110001340413400ULL },
	{ T6030_BLK_AMCC0, 0xa4078, 64, 0xff000000000ULL },
	{ T6030_BLK_AMCC0, 0xa4000, 64, 0x7fULL },
	{ T6030_BLK_AMCC0, 0xa4080, 64, 0x210001340413400ULL },
	{ T6030_BLK_AMCC0, 0xa4088, 64, 0xff000000000ULL },
	{ T6030_BLK_AMCC0, 0xa4000, 64, 0xffULL },
	{ T6030_BLK_AMCC0, 0xa4090, 64, 0x110001251012500ULL },
	{ T6030_BLK_AMCC0, 0xa4098, 64, 0xff000000000ULL },
	{ T6030_BLK_AMCC0, 0xa4000, 64, 0x1ffULL },
	{ T6030_BLK_AMCC0, 0xa40a0, 64, 0x210001251012500ULL },
	{ T6030_BLK_AMCC0, 0xa40a8, 64, 0xff000000000ULL },
	{ T6030_BLK_AMCC0, 0xa4000, 64, 0x3ffULL },
	{ T6030_BLK_AMCC0, 0xa40b0, 64, 0x110001120811200ULL },
	{ T6030_BLK_AMCC0, 0xa40b8, 64, 0xff000000000ULL },
	{ T6030_BLK_AMCC0, 0xa4000, 64, 0x7ffULL },
	{ T6030_BLK_AMCC0, 0xa40c0, 64, 0x210001120811200ULL },
	{ T6030_BLK_AMCC0, 0xa40c8, 64, 0xff000000000ULL },
	{ T6030_BLK_AMCC0, 0xa4000, 64, 0xfffULL },
	{ T6030_BLK_AMCC0, 0xa40d0, 64, 0x11000126bf12680ULL },
	{ T6030_BLK_AMCC0, 0xa40d8, 64, 0xff000000000ULL },
	{ T6030_BLK_AMCC0, 0xa4000, 64, 0x1fffULL },
	{ T6030_BLK_AMCC0, 0xa40e0, 64, 0x21000126bf12680ULL },
	{ T6030_BLK_AMCC0, 0xa40e8, 64, 0xff000000000ULL },
	{ T6030_BLK_AMCC0, 0xa4000, 64, 0x3fffULL },
	{ T6030_BLK_AMCC0, 0x24858, 64, 0x100000000500000ULL },
	{ T6030_BLK_AMCC0, 0x24810, 64, 0x103fff00000000ULL },
	{ T6030_BLK_AMCC0, 0x24860, 64, 0xff000000000ULL },
	{ T6030_BLK_AMCC0, 0x24800, 64, 0x1ULL },
	{ T6030_BLK_AMCC0, 0x24868, 64, 0x200000000500000ULL },
	{ T6030_BLK_AMCC0, 0x24870, 64, 0xff000000000ULL },
	{ T6030_BLK_AMCC0, 0x24800, 64, 0x3ULL },
	{ T6030_BLK_AMCC0, 0x64858, 64, 0x10000311492a100ULL },
	{ T6030_BLK_AMCC0, 0x64810, 64, 0x103fff00000000ULL },
	{ T6030_BLK_AMCC0, 0x64860, 64, 0xff000000000ULL },
	{ T6030_BLK_AMCC0, 0x64800, 64, 0x1ULL },
	{ T6030_BLK_AMCC0, 0x64868, 64, 0x20000311492a100ULL },
	{ T6030_BLK_AMCC0, 0x64870, 64, 0xff000000000ULL },
	{ T6030_BLK_AMCC0, 0x64800, 64, 0x3ULL },
	{ T6030_BLK_AMCC0, 0xa4858, 64, 0x100003ffff00000ULL },
	{ T6030_BLK_AMCC0, 0xa4810, 64, 0x103fff00000000ULL },
	{ T6030_BLK_AMCC0, 0xa4860, 64, 0xff000000000ULL },
	{ T6030_BLK_AMCC0, 0xa4800, 64, 0x1ULL },
	{ T6030_BLK_AMCC0, 0xa4868, 64, 0x200003ffff00000ULL },
	{ T6030_BLK_AMCC0, 0xa4870, 64, 0xff000000000ULL },
	{ T6030_BLK_AMCC0, 0xa4800, 64, 0x3ULL },
	{ T6030_BLK_AMCC1, 0x24858, 64, 0x100001129b11280ULL },
	{ T6030_BLK_AMCC1, 0x24810, 64, 0x103fff00000000ULL },
	{ T6030_BLK_AMCC1, 0x24860, 64, 0xff000000000ULL },
	{ T6030_BLK_AMCC1, 0x24800, 64, 0x1ULL },
	{ T6030_BLK_AMCC1, 0x24868, 64, 0x200001129b11280ULL },
	{ T6030_BLK_AMCC1, 0x24870, 64, 0xff000000000ULL },
	{ T6030_BLK_AMCC1, 0x24800, 64, 0x3ULL },
	{ T6030_BLK_AMCC1, 0x64858, 64, 0x100001251012500ULL },
	{ T6030_BLK_AMCC1, 0x64810, 64, 0x103fff00000000ULL },
	{ T6030_BLK_AMCC1, 0x64860, 64, 0xff000000000ULL },
	{ T6030_BLK_AMCC1, 0x64800, 64, 0x1ULL },
	{ T6030_BLK_AMCC1, 0x64868, 64, 0x200001251012500ULL },
	{ T6030_BLK_AMCC1, 0x64870, 64, 0xff000000000ULL },
	{ T6030_BLK_AMCC1, 0x64800, 64, 0x3ULL },
	{ T6030_BLK_AMCC1, 0xa4858, 64, 0x100001120811200ULL },
	{ T6030_BLK_AMCC1, 0xa4810, 64, 0x103fff00000000ULL },
	{ T6030_BLK_AMCC1, 0xa4860, 64, 0xff000000000ULL },
	{ T6030_BLK_AMCC1, 0xa4800, 64, 0x1ULL },
	{ T6030_BLK_AMCC1, 0xa4868, 64, 0x200001120811200ULL },
	{ T6030_BLK_AMCC1, 0xa4870, 64, 0xff000000000ULL },
	{ T6030_BLK_AMCC1, 0xa4800, 64, 0x3ULL },
	{ T6030_BLK_DCS0, 0x58c, 32, 0x3ff001aULL },
	{ T6030_BLK_DCS0, 0x590, 32, 0x0ULL },
	{ T6030_BLK_DCS0, 0x594, 32, 0x33ULL },
	{ T6030_BLK_DCS0, 0x598, 32, 0x0ULL },
	{ T6030_BLK_DCS0, 0x59c, 32, 0x0ULL },
	{ T6030_BLK_DCS0, 0x580, 32, 0x71ULL },
	{ T6030_BLK_DCS0, 0x584, 32, 0x1ULL },
	{ T6030_BLK_DCS0, 0x5a0, 32, 0x3ff0039ULL },
	{ T6030_BLK_DCS0, 0x5a4, 32, 0x0ULL },
	{ T6030_BLK_DCS0, 0x5a8, 32, 0x33ULL },
	{ T6030_BLK_DCS0, 0x5ac, 32, 0x0ULL },
	{ T6030_BLK_DCS0, 0x5b0, 32, 0x0ULL },
	{ T6030_BLK_DCS0, 0x580, 32, 0x71ULL },
	{ T6030_BLK_DCS0, 0x584, 32, 0x3ULL },
	{ T6030_BLK_DCS0, 0x5b4, 32, 0x3ff003aULL },
	{ T6030_BLK_DCS0, 0x5b8, 32, 0x0ULL },
	{ T6030_BLK_DCS0, 0x5bc, 32, 0x33ULL },
	{ T6030_BLK_DCS0, 0x5c0, 32, 0x0ULL },
	{ T6030_BLK_DCS0, 0x5c4, 32, 0x0ULL },
	{ T6030_BLK_DCS0, 0x580, 32, 0x71ULL },
	{ T6030_BLK_DCS0, 0x584, 32, 0x7ULL },
	{ T6030_BLK_DCS0, 0x5c8, 32, 0x3ff0013ULL },
	{ T6030_BLK_DCS0, 0x5cc, 32, 0x0ULL },
	{ T6030_BLK_DCS0, 0x5d0, 32, 0x0ULL },
	{ T6030_BLK_DCS0, 0x5d4, 32, 0x0ULL },
	{ T6030_BLK_DCS0, 0x5d8, 32, 0x0ULL },
	{ T6030_BLK_DCS0, 0x580, 32, 0x71ULL },
	{ T6030_BLK_DCS0, 0x584, 32, 0xfULL },
	{ T6030_BLK_DCS0, 0x5dc, 32, 0x3ff0016ULL },
	{ T6030_BLK_DCS0, 0x5e0, 32, 0x0ULL },
	{ T6030_BLK_DCS0, 0x5e4, 32, 0x0ULL },
	{ T6030_BLK_DCS0, 0x5e8, 32, 0x0ULL },
	{ T6030_BLK_DCS0, 0x5ec, 32, 0x0ULL },
	{ T6030_BLK_DCS0, 0x580, 32, 0x71ULL },
	{ T6030_BLK_DCS0, 0x584, 32, 0x1fULL },
	{ T6030_BLK_DCS0, 0x5f0, 32, 0x3ff001aULL },
	{ T6030_BLK_DCS0, 0x5f4, 32, 0x0ULL },
	{ T6030_BLK_DCS0, 0x5f8, 32, 0x31ULL },
	{ T6030_BLK_DCS0, 0x5fc, 32, 0x0ULL },
	{ T6030_BLK_DCS0, 0x600, 32, 0x0ULL },
	{ T6030_BLK_DCS0, 0x580, 32, 0x71ULL },
	{ T6030_BLK_DCS0, 0x584, 32, 0x3fULL },
	{ T6030_BLK_DCS0, 0x604, 32, 0x3ff001aULL },
	{ T6030_BLK_DCS0, 0x608, 32, 0x0ULL },
	{ T6030_BLK_DCS0, 0x60c, 32, 0x32ULL },
	{ T6030_BLK_DCS0, 0x610, 32, 0x0ULL },
	{ T6030_BLK_DCS0, 0x614, 32, 0x0ULL },
	{ T6030_BLK_DCS0, 0x580, 32, 0x71ULL },
	{ T6030_BLK_DCS0, 0x584, 32, 0x7fULL },
	{ T6030_BLK_DCS0, 0x618, 32, 0x3ff0012ULL },
	{ T6030_BLK_DCS0, 0x61c, 32, 0x0ULL },
	{ T6030_BLK_DCS0, 0x620, 32, 0x33ULL },
	{ T6030_BLK_DCS0, 0x624, 32, 0x0ULL },
	{ T6030_BLK_DCS0, 0x628, 32, 0x0ULL },
	{ T6030_BLK_DCS0, 0x580, 32, 0x71ULL },
	{ T6030_BLK_DCS0, 0x584, 32, 0xffULL },
	{ T6030_BLK_DCS0, 0x62c, 32, 0x3ff0014ULL },
	{ T6030_BLK_DCS0, 0x630, 32, 0x0ULL },
	{ T6030_BLK_DCS0, 0x634, 32, 0x33ULL },
	{ T6030_BLK_DCS0, 0x638, 32, 0x0ULL },
	{ T6030_BLK_DCS0, 0x63c, 32, 0x0ULL },
	{ T6030_BLK_DCS0, 0x580, 32, 0x71ULL },
	{ T6030_BLK_DCS0, 0x584, 32, 0x1ffULL },
	{ T6030_BLK_DCS0, 0x588, 32, 0x100ULL },
	{ T6030_BLK_DCS0, 0x588, 32, 0x1ULL },
	{ T6030_BLK_DCS0, 0x588, 32, 0x1001ULL },
	{ T6030_BLK_DCS0, 0x588, 32, 0x11ULL },
	{ T6030_BLK_AMCC0, 0x27018, 64, 0x10000000ULL },
	{ T6030_BLK_AMCC0, 0x27008, 64, 0x700ULL },
	{ T6030_BLK_AMCC0, 0x27000, 64, 0x11ULL },
	{ T6030_BLK_AMCC0, 0x67008, 64, 0x708ULL },
	{ T6030_BLK_AMCC0, 0x67000, 64, 0x1ULL },
	{ T6030_BLK_AMCC0, 0xa7008, 64, 0x710ULL },
	{ T6030_BLK_AMCC0, 0xa7000, 64, 0x1ULL },
	{ T6030_BLK_AMCC1, 0x27008, 64, 0x718ULL },
	{ T6030_BLK_AMCC1, 0x27000, 64, 0x1ULL },
	{ T6030_BLK_DCS0, 0x18, 32, 0x70a1100ULL },
	{ T6030_BLK_DCS0_CH1, 0x18, 32, 0x70a1100ULL },
	{ T6030_BLK_DCS0_CH2, 0x18, 32, 0x70a1100ULL },
	{ T6030_BLK_DCS0_CH3, 0x18, 32, 0x70a1100ULL },
	{ T6030_BLK_DCS0_CH4, 0x18, 32, 0x70a1100ULL },
	{ T6030_BLK_DCS0_CH5, 0x18, 32, 0x70a1100ULL },
	{ T6030_BLK_DCS1_CH0, 0x18, 32, 0x70a1100ULL },
	{ T6030_BLK_DCS1_CH1, 0x18, 32, 0x70a1100ULL },
	{ T6030_BLK_DCS1_CH2, 0x18, 32, 0x70a1100ULL },
	{ T6030_BLK_DCS1_CH3, 0x18, 32, 0x70a1100ULL },
	{ T6030_BLK_DCS1_CH4, 0x18, 32, 0x70a1100ULL },
	{ T6030_BLK_DCS1_CH5, 0x18, 32, 0x70a1100ULL },
};

#define T6030_MEM_CONFIG_TAIL		247
#define T6030_PERF_SOC_HI		GENMASK(15, 12)
#define T6030_PERF_SOC_HI_SLEEP		4

static void t6030_mem_config_run(unsigned int from, unsigned int to)
{
	unsigned int i;

	for (i = from; i < to; i++) {
		const struct t6030_mem_write *w = &t6030_mem_config[i];
		void __iomem *base = t6030.blk[w->blk];

		if (!base)
			continue;
		if (w->width == 64)
			writeq(w->val, base + w->off);
		else
			writel(w->val, base + w->off);
	}
}

static void t6030_mem_perf(struct apple_sleep *s)
{
	u32 v = readl(s->clk_perf + CLK_PERF_SOC);

	writel((v & ~T6030_PERF_SOC_HI) | FIELD_PREP(T6030_PERF_SOC_HI, T6030_PERF_SOC_HI_SLEEP),
	       s->clk_perf + CLK_PERF_SOC);
	readl(s->clk_perf + CLK_PERF_SOC);
}

static void t6030_mem_config_apply(struct apple_sleep *s)
{
	u32 perf_before, perf_after;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(t6030_mem_config); i++)
		if (!t6030.blk[t6030_mem_config[i].blk])
			return;
	t6030_mem_config_run(0, ARRAY_SIZE(t6030_mem_config));
	perf_before = readl(s->clk_perf + CLK_PERF_SOC);
	t6030_mem_perf(s);
	perf_after = readl(s->clk_perf + CLK_PERF_SOC);
	dev_info(s->dev, "T6030: OS firmware 27.2 SoC perf %#x -> %#x\n",
		 perf_before, perf_after);
	t6030.mem_configured = true;
}

static void t6030_delay_us(unsigned int us)
{
	while (us) {
		unsigned int chunk = min(us, 1000U);

		udelay(chunk);
		us -= chunk;
	}
}

/*
 * Peripheral quiesce sequences run at display power-down
 */
static void t6030_quiesce_run(const struct t6030_quiesce_write *w, unsigned int n,
			      const bool skip_disp[3])
{
	unsigned int i;

	for (i = 0; i < n; i++) {
		void __iomem *base = t6030.qblk[w[i].blk];

		if (!base)
			continue;
		static_assert(T6030_QBLK_DISP_DART1 - T6030_QBLK_DISP_DART0 == 1);
		static_assert(T6030_QBLK_DISP_DART2 - T6030_QBLK_DISP_DART0 == 2);
		if (skip_disp && w[i].blk >= T6030_QBLK_DISP_DART0 &&
		    w[i].blk <= T6030_QBLK_DISP_DART2 &&
		    skip_disp[w[i].blk - T6030_QBLK_DISP_DART0])
			continue;
		t6030_delay_us(w[i].delay_us);
		writel(w[i].val, base + w[i].off);
		readl(base + w[i].off);
	}
}

static void t6030_perst_assert(struct apple_sleep *s, unsigned int port, unsigned int delay_us)
{
	void __iomem *pinctrl = t6030.qblk[T6030_QBLK_PINCTRL];

	if (!pinctrl || port >= T6030_GP_PERST_PORTS || !t6030.perst_valid[port] ||
	    !sleep_ps_on(s, T6030_PS_GPIO))
		return;
	t6030_delay_us(delay_us);
	/* Keep PERST# asserted (DATA=0, OUTPUT=1) while quiescing the port PHY/DART. */
	writel(0x76a02, pinctrl + 4 * t6030.perst_pin[port]);
	readl(pinctrl + 4 * t6030.perst_pin[port]);
}

static void t6030_quiesce_at_display_off(struct apple_sleep *s)
{
	bool pcie_on = sleep_ps_on(s, T6030_PS_APCIE_GP) &&
		       sleep_ps_on(s, T6030_PS_APCIE_PHY_SW);
	bool skip_disp[3] = {
		!sleep_ps_on(s, T6030_PS_DISP_SYS),
		!sleep_ps_on(s, T6030_PS_DISPEXT0_SYS),
		!sleep_ps_on(s, T6030_PS_DISPEXT1_SYS),
	};

	if (pcie_on) {
		t6030_quiesce_run(t6030_quiesce_sd_pre, ARRAY_SIZE(t6030_quiesce_sd_pre), NULL);
		t6030_perst_assert(s, 1, 2559);
		t6030_quiesce_run(t6030_quiesce_sd_post, ARRAY_SIZE(t6030_quiesce_sd_post), NULL);
		t6030_quiesce_run(t6030_quiesce_wifi_pre, ARRAY_SIZE(t6030_quiesce_wifi_pre),
				  NULL);
		t6030_perst_assert(s, 0, 2438);
		t6030_quiesce_run(t6030_quiesce_wifi_post, ARRAY_SIZE(t6030_quiesce_wifi_post),
				  NULL);
	}
	t6030_quiesce_run(t6030_quiesce_disp, ARRAY_SIZE(t6030_quiesce_disp), skip_disp);
	t6030_quiesce_run(t6030_quiesce_pins, ARRAY_SIZE(t6030_quiesce_pins), NULL);
}

/*
 * Power-state domain staging and commit-time lowering
 */
static void __iomem *t6030_ps_reg(struct apple_sleep *s, const struct t6030_ps_entry *e)
{
	return (e->aon ? s->ps_aon : s->ps) + e->off;
}

static bool t6030_ps_domain_kept(struct apple_sleep *s, int off)
{
	unsigned int i;

	if (!s || off < 0)
		return false;
	for (i = 0; i < ARRAY_SIZE(t6030_ps_on_order); i++) {
		const struct t6030_ps_entry *e = &t6030_ps_entries[t6030_ps_on_order[i]];

		if (!e->aon && e->off == (u32)off)
			return true;
	}
	return false;
}

static bool t6030_ps_write_bits(void __iomem *r, u32 want)
{
	u32 v = readl(r);

	writel((v & ~T6030_PS_STAGE_BITS) | (want & T6030_PS_STAGE_BITS), r);
	return !readl_poll_timeout_atomic(r, v, (v & PS_TARGET) == (want & PS_TARGET), 1, 1000);
}

static void t6030_ps_restore_word(void __iomem *r, u32 saved)
{
	u32 v = readl(r);

	writel((v & ~T6030_PS_STAGE_BITS) | (saved & T6030_PS_STAGE_BITS), r);
	readl_poll_timeout_atomic(r, v, FIELD_GET(PS_ACTUAL, v) == FIELD_GET(PS_TARGET, saved),
				  1, 1000);
}

static void t6030_ps_at_display_off(struct apple_sleep *s)
{
	unsigned int i, on_bad = 0, auto_bad = 0;

	for (i = 0; i < ARRAY_SIZE(t6030_ps_on_order); i++) {
		const struct t6030_ps_entry *e = &t6030_ps_entries[t6030_ps_on_order[i]];
		void __iomem *r = t6030_ps_reg(s, e);

		t6030.ps_on_saved[i] = readl(r);
		on_bad += !t6030_ps_write_bits(r, e->target);
	}
	for (i = 0; i < ARRAY_SIZE(t6030_ps_auto_order); i++) {
		const struct t6030_ps_entry *e = &t6030_ps_entries[t6030_ps_auto_order[i]];
		void __iomem *r = t6030_ps_reg(s, e);

		t6030.ps_auto_saved[i] = readl(r);
		auto_bad += !t6030_ps_write_bits(r, e->target);
	}
	t6030.ps_display_staged = true;
	s->regs_staged = true;
	if (on_bad || auto_bad)
		dev_warn(s->dev, "T6030 display power: %u ON and %u AUTO words failed readback\n",
			 on_bad, auto_bad);
}

static void t6030_ps_undo_display_off(struct apple_sleep *s)
{
	int i;

	if (!t6030.ps_display_staged)
		return;
	t6030.ps_display_staged = false;
	for (i = ARRAY_SIZE(t6030_ps_auto_order) - 1; i >= 0; i--) {
		const struct t6030_ps_entry *e = &t6030_ps_entries[t6030_ps_auto_order[i]];

		t6030_ps_restore_word(t6030_ps_reg(s, e), t6030.ps_auto_saved[i]);
	}
	for (i = ARRAY_SIZE(t6030_ps_on_order) - 1; i >= 0; i--) {
		const struct t6030_ps_entry *e = &t6030_ps_entries[t6030_ps_on_order[i]];

		t6030_ps_restore_word(t6030_ps_reg(s, e), t6030.ps_on_saved[i]);
	}
}

static bool t6030_usb_aon_kept_port(unsigned int port)
{
	return port < 4 &&
	       (READ_ONCE(sleep_usb_asleep) || (READ_ONCE(sleep_usb_aon_kept) & BIT(port)));
}

static bool t6030_usb_aon_kept(const struct t6030_ps_entry *e)
{
	u32 rel;

	if (!e->aon || e->off < T6030_AON_ATC0_USB_AON ||
	    e->off >= T6030_AON_ATC0_USB_AON + 4 * 8)
		return false;
	rel = e->off - T6030_AON_ATC0_USB_AON;
	if (rel & 7)
		return false;
	return t6030_usb_aon_kept_port(rel / 8);
}

/*
 * Lower remaining active OFF-target domains in child-before-parent order, then
 * apply t6030_ps_lower_order. Keep any ATCn_USB_AON domain powered when USB
 * wake or in-place hibernation requested retention for that port.
 */
static void t6030_ps_at_commit(struct apple_sleep *s)
{
	unsigned int i;
	int j;

	bitmap_zero(t6030.ps_extra_lowered, ARRAY_SIZE(t6030_ps_entries));
	bitmap_zero(t6030.ps_lowered, ARRAY_SIZE(t6030_ps_lower_order));
	for (j = ARRAY_SIZE(t6030_ps_entries) - 1; j >= 0; j--) {
		const struct t6030_ps_entry *e = &t6030_ps_entries[j];
		void __iomem *r = t6030_ps_reg(s, e);
		u32 v;

		if (e->group || (e->target & PS_TARGET) || t6030_usb_aon_kept(e))
			continue;
		v = readl(r);
		if (!(v & PS_TARGET) && !FIELD_GET(PS_ACTUAL, v))
			continue;
		t6030.ps_extra_saved[j] = v;
		__set_bit(j, t6030.ps_extra_lowered);
		t6030_ps_write_bits(r, e->target);
		readl_poll_timeout_atomic(r, v, !FIELD_GET(PS_ACTUAL, v), 1, 1000);
	}
	for (i = 0; i < ARRAY_SIZE(t6030_ps_lower_order); i++) {
		const struct t6030_ps_entry *e = &t6030_ps_entries[t6030_ps_lower_order[i]];
		void __iomem *r = t6030_ps_reg(s, e);
		u32 v;

		if (t6030_usb_aon_kept(e))
			continue;
		if ((e->aon && (e->off == T6030_AON_ATC0_USB || e->off == T6030_AON_ATC0_USB_AON)) ||
		    (!e->aon && e->off == T6030_PS_ATC0_COMMON))
			continue;
		t6030.ps_lower_saved[i] = readl(r);
		__set_bit(i, t6030.ps_lowered);
		t6030_ps_write_bits(r, e->target);
		readl_poll_timeout_atomic(r, v,
					  FIELD_GET(PS_ACTUAL, v) ==
					  FIELD_GET(PS_TARGET, e->target),
					  1, 1000);
	}
}

/*
 * System-level cache (SLC) multicast disable/enable across commit and wake
 */
static void __iomem *t6030_slc_plane(unsigned int p)
{
	void __iomem *amcc = t6030.blk[p < 3 ? T6030_BLK_AMCC0 : T6030_BLK_AMCC1];

	return amcc ? amcc + (p % 3) * 0x40000 : NULL;
}

static bool t6030_slc_set(bool enable)
{
	unsigned int p;
	u32 v, target = enable ? T6030_SLC_STATUS_ON : 0;
	bool ok = true;

	writel(enable, t6030.slc_multicast[0]);
	writel(enable, t6030.slc_multicast[1]);
	/* Complete both multicast writes before polling plane status. */
	mb();
	for (p = 0; p < T6030_SLC_PLANES; p++) {
		void __iomem *pl = t6030_slc_plane(p);

		if (readl_poll_timeout_atomic(pl + T6030_SLC_PLANE_STATUS, v, v == target,
					      1, 10000))
			ok = false;
	}
	return ok;
}

/*
 * The wake turns back on only an SLC that was on here: apple-mcc, which owns it, has already
 * written it back and turned it off before a deep sleep, and turns it back on after.
 */
static int t6030_slc_off(void)
{
	unsigned int p;

	if (!t6030.slc_multicast[0] || !t6030.slc_multicast[1])
		return -ENODEV;
	t6030.slc_disabled = false;
	for (p = 0; p < T6030_SLC_PLANES; p++)
		if (readl(t6030_slc_plane(p) + T6030_SLC_PLANE_STATUS))
			t6030.slc_disabled = true;
	return t6030_slc_set(false) ? 0 : -ETIMEDOUT;
}

static void t6030_slc_on(struct apple_sleep *s)
{
	if (t6030.slc_disabled) {
		if (!t6030_slc_set(true))
			dev_err(s->dev, "SLC did not return on wake\n");
		t6030.slc_disabled = false;
	}
}

/*
 * DT resource mapping and one-time boot hardware setup
 */
static u32 t6030_block(struct apple_sleep *s, u32 b)
{
	struct resource res;

	if (b >= T6030_BLOCKS)
		return 0;
	if (t6030.blk[b])
		return t6030.blk_size[b];
	if (of_address_to_resource(s->dev->of_node, b, &res))
		return 0;
	t6030.blk[b] = t6030_ioremap(s->dev, &res);
	if (!t6030.blk[b])
		return 0;
	t6030.blk_size[b] = min_t(resource_size_t, resource_size(&res), U32_MAX);
	return t6030.blk_size[b];
}

static void __iomem *t6030_map_node_reg(struct apple_sleep *s, struct device_node *np,
					int index)
{
	struct resource res;

	if (!np || index < 0 || of_address_to_resource(np, index, &res))
		return NULL;
	return t6030_ioremap(s->dev, &res);
}

static void __iomem *t6030_map_node_name(struct apple_sleep *s, struct device_node *np,
					 const char *name)
{
	return t6030_map_node_reg(s, np, of_property_match_string(np, "reg-names", name));
}

static void __iomem *t6030_map_phandle(struct apple_sleep *s, const char *prop, int index)
{
	struct device_node *np = of_parse_phandle(s->dev->of_node, prop, index);
	void __iomem *base;

	if (!np)
		return NULL;
	base = t6030_map_node_reg(s, np, 0);
	of_node_put(np);
	return base;
}

/* The NCO block, shared with its clock driver: mapped, not requested. */
static void __iomem *t6030_map_nco(struct apple_sleep *s)
{
	struct device_node *np = of_find_compatible_node(NULL, NULL, T6030_NCO_COMPATIBLE);
	void __iomem *base = NULL;
	struct resource res;

	if (np && of_device_is_available(np) && !of_address_to_resource(np, 0, &res) &&
	    resource_size(&res) >= (T6030_NCO_CHANS - 1) * T6030_NCO_STRIDE + 4)
		base = t6030_ioremap(s->dev, &res);
	of_node_put(np);
	return base;
}

static void t6030_gp_map(struct apple_sleep *s)
{
	struct device_node *host = of_parse_phandle(s->dev->of_node, "apple,pcie-host", 0);
	struct device_node *pinctrl_np, *port;

	if (!host)
		return;
	t6030.gp_phy = t6030_map_node_name(s, host, "phy-shared");
	t6030.gp_phy_ip = t6030_map_node_name(s, host, "phy-ip");
	t6030.gp_clkgen = t6030_map_node_name(s, host, "clkgen");
	t6030.gp_axi2af = t6030_map_node_name(s, host, "axi2af");
	t6030.gp_cio3pll = t6030_map_node_name(s, host, "cio3pll");
	t6030.gp_rc = t6030_map_node_name(s, host, "rc");
	t6030.gp_phy_common = t6030_map_node_name(s, host, "phy-common");
	t6030.gp_phy_block = t6030_map_node_name(s, host, "phy-block");

	/*
	 * The PHY, PLL and clock values the wake programs are the ADT's, as on every other
	 * Apple PCIe block: the loader copies /arm-io/apcie's tables onto the host. Without
	 * all six, apple_sleep_undescribed() keeps s2idle the default and a deep sleep
	 * request goes to s2idle, since the GP ports couldn't train after it.
	 */
	t6030.gp_axi2af_t = apple_sleep_apcie_tunable(s, host, "axi2af", "apple,tunable-axi2af");
	t6030.gp_cio3pll_t = apple_sleep_apcie_tunable(s, host, "cio3pll", "apple,tunable-cio3pll");
	t6030.gp_clkgen_t = apple_sleep_apcie_tunable(s, host, "clkgen", "apple,tunable-clkgen");
	t6030.gp_phy_t = apple_sleep_apcie_tunable(s, host, "phy-block", "apple,tunable-phy");
	t6030.gp_phy_ip_pll_t = apple_sleep_apcie_tunable(s, host, "phy-ip",
							  "apple,tunable-phy-ip-pll");
	t6030.gp_phy_ip_lanes_t = apple_sleep_apcie_tunable(s, host, "phy-ip",
							    "apple,tunable-phy-ip-auspma");
	if (!t6030.gp_axi2af_t || !t6030.gp_cio3pll_t || !t6030.gp_clkgen_t ||
	    !t6030.gp_phy_t || !t6030.gp_phy_ip_pll_t || !t6030.gp_phy_ip_lanes_t ||
	    !t6030.gp_phy_block || !t6030.gp_rc || !t6030.gp_phy_common || !t6030.gp_cio3pll ||
	    !t6030.gp_phy || !t6030.gp_phy_ip || !t6030.gp_clkgen || !t6030.gp_axi2af) {
		dev_warn(s->dev, "T6030: no GP PCIe tunables from the loader, deep sleep becomes s2idle\n");
		s->gp_pcie_undescribed = true;
	}

	t6030.qblk[T6030_QBLK_PCIE_PORT0] = t6030_map_node_name(s, host, "port0");
	t6030.qblk[T6030_QBLK_PCIE_INTR0] = t6030_map_node_name(s, host, "intr2axi0");
	t6030.qblk[T6030_QBLK_PCIE_PORT1] = t6030_map_node_name(s, host, "port1");
	t6030.qblk[T6030_QBLK_PCIE_INTR1] = t6030_map_node_name(s, host, "intr2axi1");
	t6030.qblk[T6030_QBLK_PCIE_PHY0] = t6030_map_node_name(s, host, "phy0");
	t6030.qblk[T6030_QBLK_PCIE_PHY1] = t6030_map_node_name(s, host, "phy1");

	pinctrl_np = of_parse_phandle(s->dev->of_node, "apple,pinctrl", 0);

	for_each_child_of_node(host, port) {
		struct of_phandle_args args;
		unsigned int slot;
		u32 reg0;

		if (of_property_read_u32_index(port, "reg", 0, &reg0))
			continue;
		slot = (reg0 >> 11) & 0x1f;
		if (slot >= T6030_GP_PERST_PORTS)
			continue;
		if (!of_parse_phandle_with_args(port, "reset-gpios", "#gpio-cells", 0, &args)) {
			if (pinctrl_np && args.np == pinctrl_np && args.args_count >= 1) {
				t6030.perst_pin[slot] = args.args[0];
				t6030.perst_valid[slot] = true;
			}
			of_node_put(args.np);
		}
	}
	of_node_put(pinctrl_np);

	of_node_put(host);
	if (!t6030.gp_phy || !t6030.gp_phy_ip || !t6030.gp_clkgen || !t6030.gp_axi2af) {
		dev_warn(s->dev, "T6030: GP PCIe PHY/clock blocks incomplete, park disabled\n");
		t6030.gp_phy = NULL;
	}
}

static bool t6030_replay_actual(void __iomem *va, u32 actual, unsigned int us)
{
	u32 v;

	return !readl_poll_timeout(va, v, FIELD_GET(PS_ACTUAL, v) == actual, 20, us);
}

static void t6030_replay_pulse(struct device *dev, void __iomem *ps, u32 off,
			       const char *name, unsigned int hold_us)
{
	void __iomem *va = ps + off;

	writel(0xf, va);
	if (!t6030_replay_actual(va, 0xf, 10000))
		dev_warn(dev, "T6030 boot replay: %s not on: %#x\n", name, readl(va));
	writel(0x1000000f, va);
	readl(va);
	fsleep(hold_us);
	writel(0x3f0, va);
	if (!t6030_replay_actual(va, 0, 10000))
		dev_warn(dev, "T6030 boot replay: %s not off: %#x\n", name, readl(va));
}

static void t6030_boot_replay(struct apple_sleep *s)
{
	/* DWI boot pulse */
	writel(0x340, s->ps + T6030_PS_DWI);
	readl(s->ps + T6030_PS_DWI);
	fsleep(8500);
	writel(0xf, s->ps + T6030_PS_DWI);
	if (!t6030_replay_actual(s->ps + T6030_PS_DWI, 0xf, 10000))
		dev_warn(s->dev, "T6030 boot replay: DWI not on: %#x\n",
			 readl(s->ps + T6030_PS_DWI));
	writel(0x1000000f, s->ps + T6030_PS_DWI);
	readl(s->ps + T6030_PS_DWI);

	/*
	 * ATC2_PCIE, then ATC1_PCIE. Built-in apple-sleep relies on drivers/Makefile
	 * link order (drivers/soc/ before drivers/pmdomain/, drivers/spmi/, and
	 * loadable thunderbolt_apple) so no power domain, ATC PHY, or USB4 tunnel
	 * is active yet, except a tunnel left up by a kexec'd kernel.
	 */
	t6030_replay_pulse(s->dev, s->ps, T6030_PS_ATC2_PCIE, "ATC2_PCIE", 15200);
	t6030_replay_pulse(s->dev, s->ps, T6030_PS_ATC1_PCIE, "ATC1_PCIE", 8400);
}

static void t6030_ps_auto_set(void __iomem *reg)
{
	u32 v = readl(reg);

	if (FIELD_GET(PS_ACTUAL, v) == 0xf && !(v & PS_AUTO_ENABLE)) {
		writel(v & ~PS_FLAGS, reg);
		readl(reg);
		writel((v & ~PS_FLAGS) | PS_AUTO_ENABLE, reg);
	}
}

static void t6030_boot_auto_probe(struct apple_sleep *s)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(t6030_ps_boot_auto); i++)
		t6030_ps_auto_set(s->ps + t6030_ps_boot_auto[i]);
	for (i = 0; i < ARRAY_SIZE(t6030_ps_aon_boot_auto); i++) {
		u32 off = t6030_ps_aon_boot_auto[i];

		if (off == T6030_AON_NUB_FABRIC)
			continue;
		t6030_ps_auto_set(s->ps_aon + off);
	}
}

/* The boot writes and the sleep tables were measured on this OS firmware only. */
static bool t6030_firmware_ok(struct apple_sleep *s)
{
	const char *fw = NULL;

	if (!aurora_chosen_read_string(of_chosen, "os-fw-version", &fw) &&
	    !strcmp(fw, "27.2"))
		return true;
	dev_info(s->dev, "OS firmware %s is not 27.2: no deep sleep\n", fw ?: "unknown");
	return false;
}

static int t6030_sleep_map_regs(struct apple_sleep *s)
{
	static const struct {
		const char *name;
		size_t offset;
	} regs[] = {
		{ "ps", offsetof(struct apple_sleep, ps) },
		{ "pwrgate", offsetof(struct apple_sleep, pwrgate) },
		{ "cpu-start", offsetof(struct apple_sleep, cpu_start) },
		{ "cllt", offsetof(struct apple_sleep, cllt) },
		{ "cluster", offsetof(struct apple_sleep, cluster) },
		{ "commit", offsetof(struct apple_sleep, commit) },
		{ "wdt", offsetof(struct apple_sleep, wdt) },
		{ "wake", offsetof(struct apple_sleep, wake) },
		{ "spmi", offsetof(struct apple_sleep, spmi) },
		{ "ps-aon", offsetof(struct apple_sleep, ps_aon) },
		{ "spmi-a0", offsetof(struct apple_sleep, spmi_a0) },
		{ "clk-mux", offsetof(struct apple_sleep, clk_mux) },
		{ "clk-perf", offsetof(struct apple_sleep, clk_perf) },
	};
	struct device_node *np = s->dev->of_node;
	u32 v[6];
	unsigned int i;
	int ret;

	if (!t6030_firmware_ok(s))
		return -ENODEV;

	memset(&t6030, 0, sizeof(t6030));
	for (i = 0; i < ARRAY_SIZE(regs); i++) {
		void __iomem **field = (void __iomem **)((u8 *)s + regs[i].offset);

		*field = apple_sleep_map(s->dev, regs[i].name);
		if (IS_ERR(*field))
			return dev_err_probe(s->dev, PTR_ERR(*field), "no %s registers\n",
					     regs[i].name);
	}
	ret = of_address_to_resource(np, of_property_match_string(np, "reg-names", "ps"),
				     &s->ps_res);
	if (ret)
		return ret;
	s->driver_down = devm_bitmap_zalloc(s->dev, resource_size(&s->ps_res) / 4, GFP_KERNEL);
	if (!s->driver_down)
		return -ENOMEM;
	ret = apple_sleep_alloc_books(s);
	if (ret)
		return ret;

	if (of_property_read_u32_array(np, "apple,smc-sleep-policy", v, ARRAY_SIZE(v)))
		return dev_err_probe(s->dev, -ENODATA, "no apple,smc-sleep-policy in DT\n");
	t6030_smc_policy = (struct apple_sleep_smc_policy) {
		.pmvc = v[0], .warn_to_pmvc_us = v[1], .pmvc_to_slpa_us = v[2],
		.slpa_to_idle_us = v[3], .idle_to_timer_us = v[4], .waka_to_pmvc_us = v[5],
	};

	ret = t6030_seq_get(s, "apple,seq-prepare", &t6030.prepare, t6030_block, false) ?:
	      t6030_seq_get(s, "apple,seq-notice", &t6030.notice, t6030_block, false) ?:
	      t6030_seq_get(s, "apple,seq-commit", &t6030.commit, t6030_block, false) ?:
	      t6030_seq_get(s, "apple,seq-wake-early", &t6030.wake_early, t6030_block, true) ?:
	      t6030_seq_get(s, "apple,seq-wake", &t6030.wake, t6030_block, true);
	if (ret)
		return ret;

	/* Map remaining DT register windows (PTD, CPM, AMCC multicast, DCS channels, GPU PMGR). */
	for (i = T6030_BLK_PS_GPU; i < T6030_BLOCKS; i++) {
		if (!t6030_block(s, i))
			return dev_err_probe(s->dev, -ENOMEM, "cannot map reg block %u\n", i);
	}
	if (t6030.blk_size[T6030_BLK_PTD] < T6030_PTD_MIN_SIZE)
		return dev_err_probe(s->dev, -EINVAL, "PTD window too small\n");

	t6030.ptd_read = t6030.blk[T6030_BLK_PTD] + T6030_PTD_READ_OFF;
	t6030.ptd_update = t6030.blk[T6030_BLK_PTD] + T6030_PTD_UPDATE_OFF;
	t6030.ptd_ctrl = t6030.blk[T6030_BLK_PTD] + T6030_PTD_CTRL_OFF;
	t6030.cpm[0] = t6030.blk[T6030_BLK_CPM_E];
	t6030.cpm[1] = t6030.blk[T6030_BLK_CPM_P];
	t6030.slc_multicast[0] = t6030.blk[T6030_BLK_AMCC0_MC];
	t6030.slc_multicast[1] = t6030.blk[T6030_BLK_AMCC1_MC];

	t6030_gp_map(s);
	t6030.pmp_mbox = t6030_map_node_name(s, np, "pmp-mbox");
	t6030.mca_switch = t6030_map_node_name(s, np, "mca-switch");
	t6030.nco = t6030_map_nco(s);
	t6030.dart_sep = t6030_map_phandle(s, "apple,sep-dart", 0);
	t6030.mtp_dart = t6030_map_phandle(s, "apple,mtp-dart", 0);
	t6030.i2c6 = t6030_map_phandle(s, "apple,i2c6", 0);
	t6030.qblk[T6030_QBLK_PINCTRL] = t6030_map_phandle(s, "apple,pinctrl", 0);
	t6030.qblk[T6030_QBLK_PWRGATE] = s->pwrgate;
	static_assert(T6030_QBLK_DISP_DART1 - T6030_QBLK_DISP_DART0 == 1);
	static_assert(T6030_QBLK_DISP_DART2 - T6030_QBLK_DISP_DART0 == 2);
	for (i = 0; i < 3; i++)
		t6030.qblk[T6030_QBLK_DISP_DART0 + i] =
			t6030_map_phandle(s, "apple,display-darts", i);
	t6030.qblk[T6030_QBLK_PCIE_DART0] = t6030_map_phandle(s, "apple,pcie-darts", 0);
	t6030.qblk[T6030_QBLK_PCIE_DART1] = t6030_map_phandle(s, "apple,pcie-darts", 1);

	{
		u64 hid4 = t6030_dc_unblock();

		t6030_clean_range((unsigned long)t8142_el1_wfi_stub,
				  (unsigned long)t8142_el1_wfi_stub_end);
		t6030_dc_reblock(hid4);
	}

	ret = apple_sleep_read_wake_sources(s);
	if (ret)
		return ret;

	t6030_boot_replay(s);
	t6030_pwrgate_init(s);
	t6030_cpm_init();
	t6030_boot_auto_probe(s);
	t6030_mem_config_apply(s);
	t6030_last_pmu_boot(s);

	return 0;
}

/*
 * Deep sleep resets the GP PCIe complex and its DARTs. Refuse deep sleep
 * unless pcie-apple is bound and has claimed host-resumed ownership of every
 * available GP PCIe DART (otherwise apple-dart noirq resume touches unclocked
 * DART MMIO and triggers an SError).
 */
static bool t6030_pcie_darts_host_owned(struct apple_sleep *s)
{
	struct device_node *np = s->dev->of_node;
	struct device_node *host_np, *dart_np;
	struct platform_device *pdev;
	bool bound;
	int i;

	host_np = of_parse_phandle(np, "apple,pcie-host", 0);
	if (host_np) {
		if (of_device_is_available(host_np)) {
			pdev = of_find_device_by_node(host_np);
			if (!pdev) {
				of_node_put(host_np);
				dev_err(s->dev,
					"T6030 sleep: refusing deep sleep without PCIe host device\n");
				return false;
			}
			device_lock(&pdev->dev);
			bound = pdev->dev.driver != NULL;
			device_unlock(&pdev->dev);
			put_device(&pdev->dev);
			if (!bound) {
				of_node_put(host_np);
				dev_err(s->dev,
					"T6030 sleep: refusing deep sleep without PCIe host driver bound\n");
				return false;
			}
		}
		of_node_put(host_np);
	}

	for (i = 0; (dart_np = of_parse_phandle(np, "apple,pcie-darts", i)); i++) {
		bool resumed = false;

		if (!of_device_is_available(dart_np)) {
			of_node_put(dart_np);
			continue;
		}
		pdev = of_find_device_by_node(dart_np);
		if (pdev) {
			resumed = apple_dart_is_host_resumed(&pdev->dev);
			put_device(&pdev->dev);
		}
		if (!resumed) {
			dev_err(s->dev,
				"T6030 sleep: refusing deep sleep while %pOF is not host-resumed\n",
				dart_np);
			of_node_put(dart_np);
			return false;
		}
		of_node_put(dart_np);
	}

	return true;
}

static int t6030_sleep_begin(struct apple_sleep *s)
{
	if (s->gp_pcie_undescribed) {
		dev_err(s->dev, "T6030 sleep: refusing deep sleep without the GP PCIe tunables\n");
		return -EBUSY;
	}
	t6030.pcie_host_owned = t6030_pcie_darts_host_owned(s);
	if (!t6030.pcie_host_owned)
		return -EBUSY;
	return 0;
}

/*
 * Entry callbacks
 */
static void t6030_sleep_failed(const char *what)
{
	panic("T6030 sleep: %s failed, not committing", what);
}

static void t6030_sleep_check_stops(void)
{
	struct apple_sleep_coproc *c = apple_sleep_coprocs_stop_failed();

	if (!c)
		return;
	sleep_note_at(apple_sleep, 4, min(-c->stop_ret, 0xff));
	panic("T6030 sleep: %s's stop failed (%d), not committing", dev_name(c->dev), c->stop_ret);
}

static int t6030_sleep_final_check(struct apple_sleep *s)
{
	int ret;

	if (!t6030.pcie_host_owned) {
		dev_dbg(s->dev, "final check: PCIe DARTs not host-resumed\n");
		return -EBUSY;
	}
	if (!s->smc.held || !s->smc.saved_ops || !s->smc.saved_ops->check) {
		dev_dbg(s->dev, "final check: SMC scope held %d\n", s->smc.held);
		return -EBUSY;
	}
	ret = s->smc.saved_ops->check(s->smc.data);
	if (ret) {
		dev_dbg(s->dev, "final check: SMC check %d\n", ret);
		return ret;
	}
	return 0;
}

static int t6030_sleep_display_off(struct apple_sleep *s)
{
	s->regs_staged = true;
	t6030_ps_at_display_off(s);
	return 0;
}

static void t6030_sleep_before_enclave(struct apple_sleep *s)
{
	void __iomem *d = t6030.dart_sep;

	if (!d)
		return;
	t6030.dart_sep_err_mask_saved = readl(d + T6030_DART_ERROR_MASK);
	t6030.dart_sep_704_saved = readl(d + T6030_DART_704);
	t6030.dart_sep_staged = true;
	writel(0xffffffff, d + T6030_DART_ERROR_MASK);
	readl(d + T6030_DART_ERROR_MASK);
	readl(d + T6030_DART_ERROR);
	writel(T6030_DART_SEP_ERROR_CLEAR, d + T6030_DART_ERROR);
	readl(d + T6030_DART_ERROR);
	writel(0xffffffff, d + T6030_DART_704);
	readl(d + T6030_DART_704);
}

static void t6030_wake_masks_set(struct apple_sleep *s)
{
	u32 val[T6030_WAKE_WORDS];
	unsigned int i;

	if (t6030.wake_masks_staged)
		return;
	for (i = 0; i < T6030_WAKE_WORDS; i++) {
		t6030.wake_saved[i] = readl(s->wake + T6030_WAKE_MASK + 4 * i);
		val[i] = (i == T6030_WAKE_WORDS - 1) ? T6030_WAKE_LAST_BITS : U32_MAX;
	}
	for (i = 0; i < s->wake_enable_count; i++) {
		u32 src = s->wake_enable[i];

		if (src < T6030_WAKE_WORDS * 32)
			val[src / 32] &= ~BIT(src % 32);
	}
	t6030.wake_masks_staged = true;
	for (i = 0; i < T6030_WAKE_WORDS; i++) {
		if (i < ARRAY_SIZE(s->wake_armed))
			s->wake_armed[i] = ~val[i];
		writel(val[i], s->wake + T6030_WAKE_MASK + 4 * i);
	}
	for (i = 0; i < T6030_WAKE_WORDS; i++)
		t6030.wake_pending[i] = readl(s->wake + T6030_WAKE_STATUS + 4 * i);
}

static void t6030_wake_masks_restore(struct apple_sleep *s)
{
	unsigned int i;

	if (!t6030.wake_masks_staged)
		return;
	for (i = 0; i < T6030_WAKE_WORDS; i++)
		writel(t6030.wake_saved[i], s->wake + T6030_WAKE_MASK + 4 * i);
	t6030.wake_masks_staged = false;
}

static void t6030_sleep_prepare_regs(struct apple_sleep *s)
{
	t6030_quiesce_at_display_off(s);
	if (t6030.ptd_ctrl) {
		t6030.ptd_sleep_ctrl_saved = readl(t6030.ptd_ctrl + T6030_PTD_SLEEP_CTRL);
		t6030.ptd_sleep_ctrl_staged = true;
		writel(T6030_PTD_SLEEP_CTRL_ENTRY, t6030.ptd_ctrl + T6030_PTD_SLEEP_CTRL);
	}
	writel(T6030_SPMI_A0_ENTRY_ACK3, s->spmi_a0 + T6030_SPMI_ACK(3));
	t6030.gate_dispext1_saved = readl(s->pwrgate + T6030_PWRGATE_DISPEXT1);
	t6030.gate_dispext1_staged = true;
	writel(T6030_PWRGATE_DISPEXT1_OFF, s->pwrgate + T6030_PWRGATE_DISPEXT1);
	sleep_ps_lower(s, T6030_PS_SPI2);
	t6030_sleep_clean_ram();
}

static void t6030_sleep_undo_regs(struct apple_sleep *s)
{
	t6030_wake_masks_restore(s);
	if (t6030.notify_staged) {
		writel(t6030.notify_saved[1], s->spmi + SPMI_NOTIFY_ENABLE);
		writel(t6030.notify_saved[0], s->spmi_a0 + SPMI_NOTIFY_ENABLE);
		t6030.notify_staged = false;
	}
	if (t6030.gate_dispext1_staged) {
		writel(t6030.gate_dispext1_saved, s->pwrgate + T6030_PWRGATE_DISPEXT1);
		t6030.gate_dispext1_staged = false;
	}
	if (t6030.ptd_sleep_ctrl_staged && t6030.ptd_ctrl) {
		writel(t6030.ptd_sleep_ctrl_saved, t6030.ptd_ctrl + T6030_PTD_SLEEP_CTRL);
		t6030.ptd_sleep_ctrl_staged = false;
	}
	if (t6030.dart_sep_staged && t6030.dart_sep) {
		writel(t6030.dart_sep_err_mask_saved, t6030.dart_sep + T6030_DART_ERROR_MASK);
		writel(t6030.dart_sep_704_saved, t6030.dart_sep + T6030_DART_704);
		t6030.dart_sep_staged = false;
	}
	t6030_ps_undo_display_off(s);
	t6030.pcie_host_owned = false;
}

/*
 * Park MCA clock mux i on source 0 for the commit, the state every J516s wake
 * was tested with. The NCO channel it leaves is stopped while audio is idle,
 * so run that channel until the switch is done, then put its control back.
 */
static void t6030_mca_switch_park(unsigned int i)
{
	void __iomem *reg = t6030.mca_switch + 4 * i;
	void __iomem *ctrl = NULL;
	u32 v = readl(reg), src = FIELD_GET(T6030_MCA_SWITCH_SRC, v), nco = 0;

	t6030.mca_switch_saved[i] = v;
	if (t6030.nco && src >= T6030_MCA_SWITCH_SRC_NCO0 &&
	    src < T6030_MCA_SWITCH_SRC_NCO0 + T6030_NCO_CHANS) {
		ctrl = t6030.nco + (src - T6030_MCA_SWITCH_SRC_NCO0) * T6030_NCO_STRIDE;
		nco = readl(ctrl);
		writel(nco | T6030_NCO_CTRL_EN, ctrl);
	}
	writel(0, reg);
	if (readl_poll_timeout_atomic(reg, v, !(v & T6030_MCA_SWITCH_BUSY), 1,
				      T6030_MCA_SWITCH_POLL_US))
		t6030.mca_switch_stuck++;
	if (ctrl)
		writel(nco, ctrl);
}

static void t6030_sleep_after_ans(struct apple_sleep *s)
{
	unsigned int i;
	u64 ack = 0;

	t6030_sleep_check_stops();
	if (t6030.ptd_update) {
		writeq(T6030_MASK_AT_PMVC, t6030.ptd_update + T6030_PTD_REQUEST);
		if (t6030.ptd_read)
			readq_poll_timeout_atomic(t6030.ptd_read + T6030_PTD_ACTUAL, ack,
						  ack == T6030_MASK_AT_PMVC, 100, T6030_PTD_ACK_US);
		apple_sleep_smc_until_before_slpa(s, T6030_MASK_LATE_TO_SLPA_US);
		writeq(T6030_MASK_LATE, t6030.ptd_update + T6030_PTD_REQUEST);
		apple_sleep_smc_until_before_slpa(s, T6030_LAST_DVFS0_TO_SLPA_US);
		writeq(T6030_PTD_DVFS0_VOTE, t6030.ptd_update + T6030_PTD_DVFS0);
	}
	apple_sleep_smc_until_before_slpa(s, T6030_LATE_TO_SLPA_US);
	if (t6030_seq_run_strict(t6030.blk, &t6030.prepare))
		t6030_sleep_failed("apple,seq-prepare");
	t6030_alarm_snapshot(s, readl(s->spmi + SPMI_NOTIFY_ENABLE));
	if (t6030.alarm_valid)
		t6030_last_alarm_disarm(s);
	writel(0, s->wdt + WDT_WD0_COUNT);
	writel(0, s->wdt + WDT_WD1_COUNT);
	sleep_pmu_write(s, s->soc->pmu_sleep_reg, s->soc->pmu_sleep_val);
	t6030_last_pmu_reads(s);
	t6030.i2c6_ps_saved = readl(s->ps + T6030_PS_I2C6);
	t6030.i2c6_ps_staged = FIELD_GET(PS_ACTUAL, t6030.i2c6_ps_saved) == 0xf;
	t6030.i2c6_saved = false;
	if (t6030.i2c6 && t6030.i2c6_ps_staged) {
		for (i = 0; i < ARRAY_SIZE(t6030_i2c6_regs); i++)
			t6030.i2c6_regs_saved[i] = readl(t6030.i2c6 + t6030_i2c6_regs[i]);
		t6030.i2c6_saved = true;
	}
	writel(T6030_LAST_I2C6, s->ps + T6030_PS_I2C6);
	readl(s->ps + T6030_PS_I2C6);
	t6030.mca_switch_stuck = 0;
	t6030.mca_switch_saved_valid = !!t6030.mca_switch;
	for (i = 0; t6030.mca_switch && i < T6030_MCA_SWITCHES; i++)
		t6030_mca_switch_park(i);
	t6030.notify_saved[0] = readl(s->spmi_a0 + SPMI_NOTIFY_ENABLE);
	t6030.notify_saved[1] = readl(s->spmi + SPMI_NOTIFY_ENABLE);
	t6030.notify_staged = true;
	t6030_wake_masks_set(s);
	writel(s->soc->spmi_notify_sleep, s->spmi_a0 + SPMI_NOTIFY_ENABLE);
	writel(s->soc->spmi_notify_sleep, s->spmi + SPMI_NOTIFY_ENABLE);
}

static int t6030_sleep_lower(struct apple_sleep *s, unsigned int from, unsigned int to)
{
	unsigned int i;

	for (i = from; i < to; i++) {
		t6030.lowered_saved[i] = readl(s->ps + t6030_lowered[i]);
		t6030.nlowered = i + 1;
		writel(t6030_lowered_macos[i][0], s->ps + t6030_lowered[i]);
		writel(t6030_lowered_macos[i][1], s->ps + t6030_lowered[i]);
		if (sleep_ps_wait_off(s, t6030_lowered[i])) {
			dev_err(s->dev, "power word %#x not off: %#x\n", t6030_lowered[i],
				readl(s->ps + t6030_lowered[i]));
			return -ETIMEDOUT;
		}
	}
	return 0;
}

static void t6030_sleep_after_early(struct apple_sleep *s)
{
	t6030_sleep_check_stops();

	if (t6030_sleep_lower(s, T6030_LOWER_SIO_CPU, T6030_LOWER_PMP))
		t6030_sleep_failed("SIO CPU power word");
	if (t6030_seq_run_strict(t6030.blk, &t6030.notice))
		t6030_sleep_failed("apple,seq-notice");
}

static int t6030_pmp_mgmt(void __iomem *mb, u64 type, u64 ack)
{
	unsigned int us, n = 0;
	u64 m0, m1;

	if (readl(mb + T6030_MBOX_A2I_CONTROL) & T6030_MBOX_CONTROL_FULL)
		return -EBUSY;
	writeq(FIELD_PREP(T6030_RTKIT_MGMT_TYPE, type) | T6030_RTKIT_PWR_IDLE,
	       mb + T6030_MBOX_A2I_SEND0);
	writeq(0, mb + T6030_MBOX_A2I_SEND1);
	readl(mb + T6030_MBOX_A2I_CONTROL);
	for (us = 0; us < T6030_PMP_ACK_US; us++) {
		if (readl(mb + T6030_MBOX_I2A_CONTROL) & T6030_MBOX_CONTROL_EMPTY) {
			udelay(1);
			continue;
		}
		m0 = readq(mb + T6030_MBOX_I2A_RECV0);
		m1 = readq(mb + T6030_MBOX_I2A_RECV1);
		if (!(m1 & 0xff) && FIELD_GET(T6030_RTKIT_MGMT_TYPE, m0) == ack)
			return 0;
		if (++n >= T6030_PMP_DRAIN)
			return -EPROTO;
	}
	return -ETIMEDOUT;
}

static struct apple_sleep_coproc *t6030_pmp_coproc(void)
{
	int i;

	for (i = 0; i < SLEEP_COPROCS; i++) {
		struct apple_sleep_coproc *c = &apple_sleep_coprocs[i];

		if (c->dev && c->ready &&
		    of_device_is_compatible(c->dev->of_node, "apple,t6030-pmp-v2"))
			return c;
	}
	return NULL;
}

static void t6030_pmp_idle(struct apple_sleep *s)
{
	void __iomem *mb = t6030.pmp_mbox;

	if (t6030_pmp_coproc() || !mb || !sleep_ps_on(s, T6030_PS_PMP))
		return;
	if (!t6030_pmp_mgmt(mb, T6030_RTKIT_SET_AP_PWR, T6030_RTKIT_SET_AP_PWR))
		t6030_pmp_mgmt(mb, T6030_RTKIT_SET_IOP_PWR, T6030_RTKIT_SET_IOP_PWR_ACK);
	writel(readl(mb + T6030_MBOX_I2A_CONTROL) & ~T6030_MBOX_I2A_IRQ,
	       mb + T6030_MBOX_I2A_CONTROL);
	readl(mb);
}

static void t6030_mtp_dart_quiet(void)
{
	void __iomem *d = t6030.mtp_dart;

	if (!d)
		return;
	writel(0xffffffff, d + T6030_DART_ERROR_MASK);
	readl(d + T6030_DART_ERROR_MASK);
	readl(d + T6030_DART_ERROR);
	writel(T6030_DART_MTP_ERROR_CLEAR, d + T6030_DART_ERROR);
	writel(0xffffffff, d + T6030_DART_704);
	readl(d + T6030_DART_704);
}

static int t6030_sleep_commit_notice(struct apple_sleep *s)
{
	int ret;

	t6030_sleep_check_stops();
	t6030_pmp_idle(s);

	ret = t6030_sleep_lower(s, T6030_LOWER_PMP, T6030_LOWER_PMS_SRAM);
	if (ret)
		return ret;
	udelay(T6030_PMP_TO_SRAM_US);
	ret = t6030_sleep_lower(s, T6030_LOWER_PMS_SRAM, T6030_LOWER_PHY);
	if (ret)
		return ret;
	ret = apple_sleep_smc_commit_notice(s);
	if (ret)
		return ret;
	if (!s->smc_idle_sent || s->smc_idle_ack < s->smc_idle_sent)
		return -EPROTO;
	t6030_mtp_dart_quiet();
	return 0;
}

static void t6030_gp_phy_park(struct apple_sleep *s)
{
	void __iomem *phy = t6030.gp_phy;
	int ret = 0;
	u32 v;

	t6030.gp_park_ret = -ENODEV;
	if (!phy || !sleep_ps_on(s, T6030_PS_APCIE_SYS_GP) ||
	    !sleep_ps_on(s, T6030_PS_APCIE_PHY_SW))
		return;
	writel(readl(phy + T6030_GP_PHY_CTRL), phy + T6030_GP_PHY_CTRL);
	writel(readl(t6030.gp_phy_ip + T6030_GP_PHYIP_6C) & ~GENMASK(3, 2),
	       t6030.gp_phy_ip + T6030_GP_PHYIP_6C);
	readl(t6030.gp_phy_ip + T6030_GP_PHYIP_7C);
	writel(0x0f000000, t6030.gp_phy_ip + T6030_GP_PHYIP_7C);
	writel(readl(phy + T6030_GP_PHY_CTRL) | BIT(7), phy + T6030_GP_PHY_CTRL);
	writel(readl(phy + T6030_GP_PHY_CTRL) & ~BIT(1), phy + T6030_GP_PHY_CTRL);
	ret |= readl_poll_timeout_atomic(phy + T6030_GP_PHY_CTRL, v, !(v & BIT(3)), 1,
					 T6030_GP_POLL_US);
	writel(readl(phy + T6030_GP_PHY_CTRL) & ~BIT(0), phy + T6030_GP_PHY_CTRL);
	ret |= readl_poll_timeout_atomic(phy + T6030_GP_PHY_CTRL, v, !(v & BIT(2)), 1,
					 T6030_GP_POLL_US);
	writel(readl(phy + T6030_GP_PHY_CTRL) & ~BIT(9), phy + T6030_GP_PHY_CTRL);
	writel(readl(phy + T6030_GP_PHY_CFG) & ~BIT(4), phy + T6030_GP_PHY_CFG);
	writel(readl(phy + T6030_GP_PHY_CFG) & ~BIT(0), phy + T6030_GP_PHY_CFG);
	t6030.gp_park_ret = ret ? -ETIMEDOUT : 0;
}

static void t6030_gp_clk_off(void)
{
	void __iomem *clk = t6030.gp_clkgen;
	u32 v;

	if (t6030.gp_park_ret == -ENODEV)
		return;
	writel(readl(t6030.gp_axi2af + T6030_GP_AXI2AF_600) & ~BIT(16),
	       t6030.gp_axi2af + T6030_GP_AXI2AF_600);
	writel(readl(clk + T6030_GP_CLK_CTRL) & ~BIT(5), clk + T6030_GP_CLK_CTRL);
	writel(readl(clk + T6030_GP_CLK_CTRL) | BIT(1), clk + T6030_GP_CLK_CTRL);
	readl_poll_timeout_atomic(clk + T6030_GP_CLK_CTRL, v, v & T6030_GP_CLK_BUSY, 1,
				  T6030_GP_POLL_US);
	writel(readl(clk + T6030_GP_CLK_CTRL) & ~BIT(0), clk + T6030_GP_CLK_CTRL);
	if (readl_poll_timeout_atomic(clk + T6030_GP_CLK_CTRL, v, !(v & T6030_GP_CLK_BUSY), 1,
				      T6030_GP_POLL_US))
		t6030.gp_park_ret = -ETIMEDOUT;
	writel(readl(clk + T6030_GP_CLK_CTRL) | BIT(2), clk + T6030_GP_CLK_CTRL);
}

static void __iomem *t6030_atc_reg(struct apple_sleep *s, unsigned int i)
{
	unsigned int port = i / 3;

	switch (i % 3) {
	case 0:
		return s->ps_aon + T6030_AON_ATC0_USB + 8 * port;
	case 1:
		return s->ps_aon + T6030_AON_ATC0_USB_AON + 8 * port;
	default:
		return s->ps + T6030_PS_ATC0_COMMON + 8 * port;
	}
}

static bool t6030_ps_lower_off(void __iomem *reg)
{
	u32 v = readl(reg), now;

	if (!FIELD_GET(PS_ACTUAL, v) && !FIELD_GET(PS_TARGET, v))
		return true;
	writel(v & ~(PS_AUTO_ENABLE | PS_TARGET), reg);
	return !readl_poll_timeout_atomic(reg, now, !FIELD_GET(PS_ACTUAL, now),
					  1, PS_OFF_TIMEOUT_US);
}

static void t6030_atc_after_commit(struct apple_sleep *s)
{
	unsigned int i;

	t6030.atc_lowered = 0;
	for (i = 0; i < T6030_ATC_WORDS; i++) {
		void __iomem *reg = t6030_atc_reg(s, i);
		u32 v = readl(reg);

		t6030.atc_saved[i] = v;
		if (i >= 3 || !FIELD_GET(PS_ACTUAL, v))
			continue;
		if (i % 3 == 1 && t6030_usb_aon_kept_port(i / 3))
			continue;
		t6030.atc_lowered |= BIT(i);
		if (!t6030_ps_lower_off(reg))
			t6030_sleep_failed("ATC0 power word failed to turn off");
	}
}

static void t6030_ps_aon_back(struct apple_sleep *s)
{
	int i;
	u32 now;

	for (i = T6030_ATC_WORDS - 1; i >= 0; i--) {
		void __iomem *reg = t6030_atc_reg(s, i);

		if (!(t6030.atc_lowered & BIT(i)))
			continue;
		writel(t6030.atc_saved[i] & ~PS_FLAGS, reg);
		if (readl_poll_timeout_atomic(reg, now, FIELD_GET(PS_ACTUAL, now), 1,
					      PS_OFF_TIMEOUT_US) && i < 3)
			t6030_sleep_failed("ATC0 power word failed to return");
	}
	t6030.atc_lowered = 0;
}

static void t6030_sleep_commit_regs(struct apple_sleep *s)
{
	unsigned int i;

	if (s->cpus_stop_ret)
		t6030_sleep_failed("the other cores' stop");

	t6030_gp_phy_park(s);
	if (t6030_sleep_lower(s, T6030_LOWER_PHY, ARRAY_SIZE(t6030_lowered)))
		t6030_sleep_failed("storage PHY power word");
	t6030_gp_clk_off();

	for (i = 0; i < ARRAY_SIZE(t6030_auto_off); i++)
		t6030.auto_off_saved[i] = readl(s->ps + t6030_auto_off[i]);
	t6030.auto_staged = true;
	t6030_seq_save(t6030.blk, &t6030.wake_early);
	t6030_seq_save(t6030.blk, &t6030.wake);

	t6030_cpm_entry();

	if (t6030_seq_run_strict(t6030.blk, &t6030.commit))
		t6030_sleep_failed("apple,seq-commit");

	t6030_atc_after_commit(s);
	sleep_ps_save(s);
}

static void t6030_sleep_pre_commit(struct apple_sleep *s)
{
	u64 at = s->smc_idle_sent + (u64)arch_timer_get_cntfrq() *
		 s->soc->smc_policy->idle_to_timer_us / USEC_PER_SEC;

	t6030_sleep_clean(s);
	while (__arch_counter_get_cntpct() < at)
		cpu_relax();

	t6030_ps_at_commit(s);
}

static void t6030_sleep_post_timer(struct apple_sleep *s)
{
	u32 mask = s->soc->spmi_notify_sleep & ~T6030_SPMI_DONE;
	u8 ctl = 0, v;
	int ret;

	if (!t6030.alarm_valid)
		goto recommit;
	ret = t6030_pmu_xfer(s, mask, T6030_SPMI_EXT_READL, T6030_RTC_CTL, NULL, &ctl, 1);
	if (!ret && (ctl & T6030_RTC_CTL_FIRED)) {
		v = 0x43;
		ret = t6030_pmu_xfer(s, mask, T6030_SPMI_EXT_WRITEL, T6030_RTC_CTL, &v, NULL, 1);
	}
	if (!ret)
		ret = t6030_pmu_xfer(s, mask, T6030_SPMI_EXT_WRITEL, T6030_RTC_COMPARE,
				     t6030.alarm_compare, NULL, 4);
	if (!ret) {
		v = 0;
		ret = t6030_pmu_xfer(s, mask, T6030_SPMI_EXT_WRITEL, T6030_RTC_MASK, &v, NULL, 1);
	}
	if (!ret) {
		v = 0x41;
		t6030_pmu_xfer(s, mask, T6030_SPMI_EXT_WRITEL, T6030_RTC_CTL, &v, NULL, 1);
	}
	writel(mask, s->spmi + SPMI_NOTIFY_ENABLE);
recommit:
	writel(readl(s->cllt + T6030_CLLT_SLEEP), s->cllt + T6030_CLLT_SLEEP);
	writel(1, s->commit);
	udelay(T6030_RECOMMIT_US);
	writel(readl(s->cllt + T6030_CLLT_SLEEP), s->cllt + T6030_CLLT_SLEEP);
	writel(1, s->commit);
}

static void t6030_sleep_wfi_again(struct apple_sleep *s)
{
	writel(readl(s->cllt + T6030_CLLT_SLEEP), s->cllt + T6030_CLLT_SLEEP);
	writel(1, s->commit);
}

/*
 * Wake callbacks and GP PCIe restore
 */
struct t6030_wake_write {
	u32 offset;
	u32 val;
};

static void t6030_wake_afr_on(struct apple_sleep *s)
{
	void __iomem *gpu = t6030.blk[T6030_BLK_PS_GPU];
	u32 val;

	if (!gpu)
		return;
	writel(T6030_PS_GPU_AFR_ON, gpu + T6030_PS_GPU_AFR);
	if (readl_poll_timeout_atomic(gpu + T6030_PS_GPU_AFR, val,
				      FIELD_GET(PS_ACTUAL, val) == 0xf, 1, 2000))
		dev_warn(s->dev, "T6030 wake: AFR power word not on: %#x\n", val);
	writel(T6030_PS_GPU_AFR_AUTO, gpu + T6030_PS_GPU_AFR);
	readl(gpu + T6030_PS_GPU_AFR);
}

static const struct t6030_wake_write t6030_wake_lowered[] = {
	{ 0x5b8, 0x0f000340 }, { 0x4c8, 0x0f0003f0 },
	{ 0x398, 0x340 }, { 0x390, 0x340 }, { 0x388, 0x340 }, { 0x308, 0x340 },
	{ 0x2d8, 0x340 }, { 0x298, 0x340 }, { 0x290, 0x340 }, { 0x288, 0x340 },
	{ 0x280, 0x340 }, { 0x278, 0x340 }, { 0x270, 0x340 }, { 0x268, 0x340 },
	{ 0x250, 0x340 }, { 0x220, 0x340 }, { 0x208, 0x340 }, { 0x200, 0x340 },
	{ 0x1f8, 0x340 }, { 0x1d8, 0x340 }, { 0x1d0, 0x0f0003f0 },
	{ 0x180, 0x04000340 }, { 0x168, 0x3f0 }, { 0x160, 0x3f0 },
	{ T6030_AON(0xc0), 0x3f0 }, { T6030_AON(0xb8), 0x3f0 },
};

/*
 * GPU PMGR wake restore writes captured from the macOS 27.2 (26B123) J516s
 * (T6030) deep-sleep wake trace.
 */
static const struct t6030_wake_write t6030_wake_gpu[] = {
	{ 0x10834, 0x0 }, { 0x10820, 0x4 }, { 0x10874, 0x1 }, { 0x10860, 0x4 },
	{ 0x10854, 0x1 }, { 0x10840, 0x4 }, { 0x10110, 0x0 }, { 0x10114, 0x0 },
	{ 0x10100, 0x4 }, { 0x10130, 0x0 }, { 0x10134, 0x0 }, { 0x10120, 0x4 },
	{ 0x10154, 0x1 }, { 0x10140, 0x4 }, { 0x10170, 0x0 }, { 0x10174, 0x0 },
	{ 0x10160, 0x4 }, { 0x10190, 0x0 }, { 0x10194, 0x0 }, { 0x10180, 0x4 },
	{ 0x101b0, 0x0 }, { 0x101b4, 0x0 }, { 0x101a0, 0x4 }, { 0x101d0, 0x0 },
	{ 0x101d4, 0x0 }, { 0x101c0, 0x4 }, { 0x106f4, 0x0 }, { 0x106e0, 0x4 },
	{ 0x10714, 0x0 }, { 0x10700, 0x4 }, { 0x10734, 0x0 }, { 0x10720, 0x4 },
	{ 0x10754, 0x0 }, { 0x10740, 0x4 }, { 0x10774, 0x1 }, { 0x10760, 0x4 },
	{ 0x10794, 0x0 }, { 0x10780, 0x4 }, { 0x107b4, 0x0 }, { 0x107a0, 0x4 },
	{ 0x107d4, 0x1 }, { 0x107c0, 0x4 }, { 0x107f4, 0x0 }, { 0x107e0, 0x4 },
	{ 0x10814, 0x0 }, { 0x10800, 0x4 }, { 0x101f4, 0x1 }, { 0x101e0, 0x4 },
	{ 0x10214, 0x0 }, { 0x10200, 0x4 }, { 0x10234, 0x0 }, { 0x10220, 0x4 },
	{ 0x10274, 0x1 }, { 0x10250, 0x0 }, { 0x10254, 0x0 }, { 0x10260, 0x4 },
	{ 0x10240, 0x5 }, { 0x102b0, 0x0 }, { 0x102b4, 0x0 }, { 0x10290, 0x0 },
	{ 0x10294, 0x0 }, { 0x102a0, 0x4 }, { 0x10280, 0x5 }, { 0x102f0, 0x0 },
	{ 0x102f4, 0x0 }, { 0x102d0, 0x0 }, { 0x102d4, 0x0 }, { 0x102e0, 0x4 },
	{ 0x102c0, 0x5 }, { 0x10330, 0x0 }, { 0x10334, 0x0 }, { 0x10310, 0x0 },
	{ 0x10314, 0x0 }, { 0x10320, 0x4 }, { 0x10300, 0x5 }, { 0x10370, 0x0 },
	{ 0x10374, 0x0 }, { 0x10350, 0x0 }, { 0x10354, 0x0 }, { 0x10360, 0x4 },
	{ 0x10340, 0x5 }, { 0x103b0, 0x0 }, { 0x103b4, 0x0 }, { 0x10390, 0x0 },
	{ 0x10394, 0x0 }, { 0x103a0, 0x4 }, { 0x10380, 0x5 }, { 0x103f0, 0x0 },
	{ 0x103f4, 0x0 }, { 0x103d0, 0x0 }, { 0x103d4, 0x0 }, { 0x103e0, 0x4 },
	{ 0x103c0, 0x5 }, { 0x10430, 0x0 }, { 0x10434, 0x0 }, { 0x10410, 0x0 },
	{ 0x10414, 0x0 }, { 0x10420, 0x4 }, { 0x10400, 0x5 }, { 0x10450, 0x0 },
	{ 0x10454, 0x0 }, { 0x10440, 0x4 }, { 0x10470, 0x0 }, { 0x10474, 0x0 },
	{ 0x10460, 0x4 }, { 0x10490, 0x0 }, { 0x10494, 0x0 }, { 0x10480, 0x4 },
	{ 0x104b0, 0x0 }, { 0x104b4, 0x0 }, { 0x104a0, 0x4 }, { 0x104d0, 0x0 },
	{ 0x104d4, 0x0 }, { 0x104c0, 0x4 }, { 0x104f0, 0x0 }, { 0x104f4, 0x0 },
	{ 0x104e0, 0x4 }, { 0x10510, 0x0 }, { 0x10514, 0x0 }, { 0x10500, 0x4 },
	{ 0x10530, 0x0 }, { 0x10534, 0x0 }, { 0x10520, 0x4 }, { 0x10550, 0x0 },
	{ 0x10554, 0x0 }, { 0x10540, 0x4 }, { 0x10570, 0x0 }, { 0x10574, 0x0 },
	{ 0x10560, 0x4 }, { 0x10590, 0x0 }, { 0x10594, 0x0 }, { 0x10580, 0x4 },
	{ 0x105b0, 0x0 }, { 0x105b4, 0x0 }, { 0x105a0, 0x4 }, { 0x105d0, 0x0 },
	{ 0x105d4, 0x0 }, { 0x105c0, 0x4 }, { 0x105f0, 0x0 }, { 0x105f4, 0x0 },
	{ 0x105e0, 0x4 }, { 0x10610, 0x0 }, { 0x10614, 0x0 }, { 0x10600, 0x4 },
	{ 0x10630, 0x0 }, { 0x10634, 0x0 }, { 0x10620, 0x4 }, { 0x10650, 0x0 },
	{ 0x10654, 0x0 }, { 0x10640, 0x4 }, { 0x10670, 0x0 }, { 0x10674, 0x0 },
	{ 0x10660, 0x4 }, { 0x10694, 0x1 }, { 0x10680, 0x4 }, { 0x106b0, 0x0 },
	{ 0x106b4, 0x0 }, { 0x106a0, 0x4 }, { 0x106d4, 0x1 }, { 0x106c0, 0x4 },
	{ 0x10890, 0x0 }, { 0x10894, 0x0 }, { 0x10880, 0x4 }, { 0x108b4, 0x1 },
	{ 0x108a0, 0x4 }, { 0x108d4, 0x1 }, { 0x108c0, 0x4 }, { 0x108f4, 0x1 },
	{ 0x108e0, 0x4 }, { 0x10910, 0x0 }, { 0x10914, 0x0 }, { 0x10900, 0x4 },
	{ 0x10000, 0x30001 },
	{ 0x14000, 0x1 }, { 0x14400, 0x1 }, { 0x14800, 0x1 }, { 0x14c00, 0x1 }, { 0x15000, 0x1 },
};

static void t6030_sleep_unstage(struct apple_sleep *s, u32 offset, u32 before)
{
	const struct apple_sleep_words *all = &s->ps_all;
	int i = sleep_ps_find(all->offset, all->count, offset);

	if (i >= 0)
		s->ps_commit[i] = before;
}

static void t6030_sleep_wake_seq(struct t6030_seq *seq, const char *name)
{
	int ret = t6030_seq_run_strict(t6030.blk, seq);

	seq->have_saved = false;
	if (ret)
		panic("T6030 wake: %s failed: %d", name, ret);
}

static void t6030_sleep_wake_check_ps(struct apple_sleep *s, const char *step)
{
	const u32 *all = s->ps_all.offset;
	const u32 *aon = s->ps_aon_all.offset;
	int i;

	for (i = 0; i < s->ps_all.count; i++)
		if (s->ps_late[i])
			dev_err(s->dev, "wake, %s: power word %#x not on: %#x\n",
				step, all[i], readl(s->ps + all[i]));
	for (i = 0; i < s->ps_aon_all.count; i++)
		if (s->ps_aon_late[i])
			dev_err(s->dev, "wake, %s: always-on word %#x not on: %#x\n",
				step, aon[i], readl(s->ps_aon + aon[i]));
}

static void t6030_sleep_unstage_aon(struct apple_sleep *s, u32 offset, u32 before)
{
	int i = sleep_ps_find(s->ps_aon_all.offset, s->ps_aon_all.count, offset);

	if (i >= 0)
		s->ps_aon_commit[i] = before;
}

static void t6030_ps_unstage_display_off(struct apple_sleep *s)
{
	unsigned int i;

	if (!t6030.ps_display_staged)
		return;
	for (i = 0; i < ARRAY_SIZE(t6030_ps_on_order); i++) {
		const struct t6030_ps_entry *e = &t6030_ps_entries[t6030_ps_on_order[i]];

		if (e->aon)
			t6030_sleep_unstage_aon(s, e->off, t6030.ps_on_saved[i]);
		else
			t6030_sleep_unstage(s, e->off, t6030.ps_on_saved[i]);
	}
	for (i = 0; i < ARRAY_SIZE(t6030_ps_auto_order); i++) {
		const struct t6030_ps_entry *e = &t6030_ps_entries[t6030_ps_auto_order[i]];

		if (e->aon)
			t6030_sleep_unstage_aon(s, e->off, t6030.ps_auto_saved[i]);
		else
			t6030_sleep_unstage(s, e->off, t6030.ps_auto_saved[i]);
	}
}

static void t6030_ps_finish_display_off(struct apple_sleep *s)
{
	unsigned int i;

	if (!t6030.ps_display_staged)
		return;
	t6030.ps_display_staged = false;
	for (i = 0; i < ARRAY_SIZE(t6030_ps_on_order); i++) {
		const struct t6030_ps_entry *e = &t6030_ps_entries[t6030_ps_on_order[i]];
		void __iomem *r = t6030_ps_reg(s, e);
		u32 saved = t6030.ps_on_saved[i];

		if ((readl(r) & T6030_PS_STAGE_BITS) != (saved & T6030_PS_STAGE_BITS))
			t6030_ps_restore_word(r, saved);
	}
	for (i = 0; i < ARRAY_SIZE(t6030_ps_auto_order); i++) {
		const struct t6030_ps_entry *e = &t6030_ps_entries[t6030_ps_auto_order[i]];
		void __iomem *r = t6030_ps_reg(s, e);
		u32 saved = t6030.ps_auto_saved[i];

		if ((readl(r) & T6030_PS_STAGE_BITS) != (saved & T6030_PS_STAGE_BITS))
			t6030_ps_restore_word(r, saved);
	}
}

static bool t6030_apcie_ps_step(struct apple_sleep *s, u32 off, u32 first, u32 then, u32 actual)
{
	void __iomem *r = s->ps + off;
	u32 v = 0;
	int ret;

	writel(first, r);
	ret = readl_poll_timeout_atomic(r, v, FIELD_GET(PS_ACTUAL, v) == actual, 1, 1000);
	if (then)
		writel(then, r);
	if (ret)
		dev_warn(s->dev, "T6030 wake: PCIe PS %#x stayed %#x (want %#x)\n",
			 off, v, actual);
	return !ret;
}

/*
 * The AXI bridge, CIO3 PLL and clock generator tables, then the clock generator started and
 * its off bits cleared, as on T6040 (apple_sleep_raise_apcie()). Like macOS, only a
 * register whose value differs is written.
 */
static void t6030_gp_clocks_wake(struct apple_sleep *s)
{
	void __iomem *k = t6030.gp_clkgen;
	u32 v;

	sleep_tunable_apply_changed(t6030.gp_axi2af, t6030.gp_axi2af_t);
	sleep_tunable_apply_changed(t6030.gp_cio3pll, t6030.gp_cio3pll_t);
	sleep_tunable_apply_changed(k, t6030.gp_clkgen_t);
	writel(readl(k + APCIE_CLK_START) | APCIE_CLK_START_GO, k + APCIE_CLK_START);
	writel(readl(k + APCIE_CLK_CTRL) & ~(APCIE_CLK_OFF2 | APCIE_CLK_OFF), k + APCIE_CLK_CTRL);
	if (readl_poll_timeout_atomic(k + APCIE_CLK_CTRL, v, !(v & APCIE_CLK_BUSY), 1,
				      T6030_GP_POLL_US))
		dev_warn(s->dev, "T6030 wake: GP PCIe clock generator busy: %#x\n", v);
}

/* Each of the GP PHY's bring-up steps that waits on the hardware */
static bool t6030_gp_poll(struct apple_sleep *s, void __iomem *r, u32 bit, const char *what)
{
	u32 v;

	if (!readl_poll_timeout_atomic(r, v, v & bit, 1, T6030_GP_POLL_US))
		return true;
	dev_warn(s->dev, "T6030 wake: GP PCIe %s timed out: %#x\n", what, v);
	return false;
}

/*
 * The GP PHY, as aura brings it up at boot (pcie_init_controller()) and macOS on a wake:
 * the PHY table and its reference clock, the PHY's clocks out of reset, its run enables
 * around the PLL and lane tables, then the root complex. Only the reset and up bits differ
 * from T6040's PHY.
 */
static void t6030_gp_common_wake(struct apple_sleep *s)
{
	void __iomem *ctrl = t6030.gp_phy + T6030_GP_PHY_CTRL;
	void __iomem *run = t6030.gp_phy + T6030_GP_PHY_CFG;
	void __iomem *common = t6030.gp_phy_common;
	void __iomem *rc = t6030.gp_rc;

	writel(0, rc + APCIE_RC_ZERO);
	sleep_tunable_apply_changed(t6030.gp_phy_block, t6030.gp_phy_t);
	if (!t6030_gp_poll(s, common, BIT(31), "reference clock"))
		return;

	writel(readl(ctrl) | APCIE_PHY_CTRL_CLK0REQ, ctrl);
	if (!t6030_gp_poll(s, ctrl, APCIE_PHY_CTRL_CLK0ACK, "CLK0"))
		return;
	writel(readl(ctrl) | APCIE_PHY_CTRL_CLK1REQ, ctrl);
	if (!t6030_gp_poll(s, ctrl, APCIE_PHY_CTRL_CLK1ACK, "CLK1"))
		return;
	writel(readl(ctrl) & ~T6030_GP_PHY_RESET, ctrl);

	writel(readl(run) | APCIE_PHY_RUN_EN, run);
	sleep_tunable_apply_changed(t6030.gp_phy_ip, t6030.gp_phy_ip_pll_t);
	sleep_tunable_apply_changed(t6030.gp_phy_ip, t6030.gp_phy_ip_lanes_t);
	writel(readl(run) | APCIE_PHY_RUN_EN2, run);
	if (!t6030_gp_poll(s, t6030.gp_phy + T6030_GP_PHY_READY, BIT(0), "PHY ready"))
		return;
	writel(readl(common) | BIT(0), common);
	writel(readl(ctrl) | T6030_GP_PHY_UP, ctrl);

	writel(0x140, rc + APCIE_RC_READY_CFG);
	writel(BIT(0), rc + APCIE_RC_READY_START);
	t6030_gp_poll(s, rc + APCIE_RC_READY_STAT, BIT(0), "root complex");
}

static void t6030_apcie_wake(struct apple_sleep *s)
{
	void __iomem *pinctrl = t6030.qblk[T6030_QBLK_PINCTRL];
	bool gpio_on = sleep_ps_on(s, T6030_PS_GPIO);
	unsigned int i;
	bool phy_ok;

	t6030_apcie_ps_step(s, T6030_PS_APCIE_GP, 0x4f, 0x1000004f, 0xf);
	t6030_apcie_ps_step(s, T6030_PS_ANS, 0xf00200f, 0x1f00200f, 0xf);
	t6030_apcie_ps_step(s, T6030_PS_APCIE_SYS_GP, 0xf00200f, 0x1f00200f, 0xf);
	t6030_apcie_ps_step(s, T6030_PS_APCIE_ST, 0xf, 0x1000000f, 0xf);
	t6030_apcie_ps_step(s, T6030_PS_APCIE_SYS_ST, 0xf00000f, 0x1f00000f, 0xf);
	t6030_apcie_ps_step(s, T6030_PS_APCIE_PHY_SW, 0xf000340, 0, 0);
	/*
	 * Hold PHY_SW low for 10.7 ms, then re-program the GP PCIe PERST#
	 * pins while keeping PERST# asserted low (DATA=0, OUTPUT=1; bit 9
	 * matches the macOS 27.2 wake trace) until pcie-apple deasserts
	 * reset-gpios during host resume.
	 */
	mdelay(10);
	udelay(700);
	if (pinctrl && gpio_on) {
		for (i = 0; i < T6030_GP_PERST_PORTS; i++) {
			void __iomem *pin;

			if (!t6030.perst_valid[i])
				continue;
			pin = pinctrl + 4 * t6030.perst_pin[i];
			readl(pin);
			writel(0x76802, pin);
			writel(0x76a02, pin);
		}
	}
	/* Wait 1.6 ms after PERST# before bringing GP clocks and PHY_SW back up. */
	udelay(1600);
	if (s->gp_pcie_undescribed || !t6030.gp_phy_block)
		return;
	t6030_gp_clocks_wake(s);
	phy_ok = t6030_apcie_ps_step(s, T6030_PS_APCIE_PHY_SW, 0xf00000f, 0x1f00000f, 0xf);
	if (phy_ok)
		t6030_gp_common_wake(s);
}

static void t6030_ps_restore_early(struct apple_sleep *s)
{
	unsigned long bit;
	int i;

	for (i = ARRAY_SIZE(t6030_ps_lower_order) - 1; i >= 0; i--) {
		const struct t6030_ps_entry *e = &t6030_ps_entries[t6030_ps_lower_order[i]];

		if (!test_bit(i, t6030.ps_lowered))
			continue;
		t6030_ps_restore_word(t6030_ps_reg(s, e), t6030.ps_lower_saved[i]);
	}
	bitmap_zero(t6030.ps_lowered, ARRAY_SIZE(t6030_ps_lower_order));

	for_each_set_bit(bit, t6030.ps_extra_lowered, ARRAY_SIZE(t6030_ps_entries)) {
		const struct t6030_ps_entry *e = &t6030_ps_entries[bit];

		t6030_ps_restore_word(t6030_ps_reg(s, e), t6030.ps_extra_saved[bit]);
	}
	bitmap_zero(t6030.ps_extra_lowered, ARRAY_SIZE(t6030_ps_entries));

	/*
	 * Re-power only staged domains that were actually active before sleep (such as GPIO)
	 * without leaking domains that genpd had powered off.
	 */
	if (t6030.ps_display_staged) {
		for (i = 0; i < ARRAY_SIZE(t6030_ps_on_order); i++) {
			const struct t6030_ps_entry *e = &t6030_ps_entries[t6030_ps_on_order[i]];

			if (!FIELD_GET(PS_TARGET, t6030.ps_on_saved[i]))
				continue;
			t6030_ps_restore_word(t6030_ps_reg(s, e), t6030.ps_on_saved[i]);
		}
	}
	t6030_apcie_wake(s);
}

static int t6030_ps_force_active_restore(void __iomem *reg, struct t6030_ps_wake_sample *sample)
{
	u64 start = __arch_counter_get_cntpct();
	u32 keep;
	int ret;

	/* Keep the live AUTO state and omit status bits, as in sleep_ps_restore(). */
	keep = sample->saved & ~(PS_AUTO_ENABLE | PS_AUTO_STATE | PS_PARENT_MISSING |
				 PS_DEV_DISABLE | PS_FLAGS | PS_ACTUAL | PS_TARGET);
	keep |= (sample->before & PS_AUTO_STATE) | PS_TARGET;
	writel(keep, reg);
	ret = readl_poll_timeout_atomic(reg, sample->active,
					(sample->active & PS_ACTUAL) == PS_ACTUAL,
					1, PS_OFF_TIMEOUT_US);
	if (!ret && (sample->saved & PS_AUTO_ENABLE))
		writel(keep | PS_AUTO_ENABLE, reg);
	sample->after = readl(reg);
	sample->us = div_u64((__arch_counter_get_cntpct() - start) * USEC_PER_SEC,
			     arch_timer_get_cntfrq());

	return ret;
}

static void t6030_ps_rewake_pmp(struct apple_sleep *s, int sram_idx, int pmp_idx)
{
	struct t6030_ps_wake_sample *sram = &t6030.pms_sram_wake, *pmp = &t6030.pmp_wake;
	struct apple_sleep_coproc *c;
	void __iomem *sram_reg = s->ps + T6030_PS_PMS_SRAM, *pmp_reg = s->ps + T6030_PS_PMP;
	bool retry = apple_sleep_pmp_wake_error();
	int ret;

	/* Own both words even on timeout so the generic passes cannot retry them. */
	s->ps_done[sram_idx] = true;
	s->ps_done[pmp_idx] = true;
	t6030.pmp_wake_sampled = true;
	t6030.pmp_wake_timeout = 0;
	/* A failed wake can leave the live target off. Keep the original AUTO policy. */
	if (!retry)
		sram->saved = s->ps_commit[sram_idx];
	sram->before = readl(sram_reg);
	s->ps_rewoken++;
	ret = t6030_ps_force_active_restore(sram_reg, sram);

	*pmp = (struct t6030_ps_wake_sample) {
		.before = readl(pmp_reg),
		.saved = retry ? pmp->saved : s->ps_commit[pmp_idx],
	};
	if (ret) {
		t6030.pmp_wake_timeout = T6030_PS_PMS_SRAM;
		pmp->after = pmp->before;
	} else {
		s->ps_rewoken++;
		ret = t6030_ps_force_active_restore(pmp_reg, pmp);
		if (ret)
			t6030.pmp_wake_timeout = T6030_PS_PMP;
	}
	WRITE_ONCE(pmp_sram_failed, t6030.pmp_wake_timeout == T6030_PS_PMS_SRAM);
	WRITE_ONCE(pmp_wake_error, ret);
	c = t6030_pmp_coproc();
	if (c)
		c->wake_err = ret;
}

static void t6030_ps_rewake_mid(struct apple_sleep *s)
{
	const struct apple_sleep_words *all = &s->ps_all;
	struct apple_sleep_words word = { .count = 1 };
	int sram_idx, pmp_idx;
	unsigned int i;

	sram_idx = sleep_ps_find(all->offset, all->count, T6030_PS_PMS_SRAM);
	pmp_idx = sleep_ps_find(all->offset, all->count, T6030_PS_PMP);
	if (sram_idx < 0 || pmp_idx < 0 ||
	    (!(s->ps_commit[pmp_idx] & PS_TARGET) && !apple_sleep_pmp_wake_error())) {
		sleep_ps_rewake_words(s, &t6030_wake_mid_words, false);
		return;
	}

	for (i = 0; i < ARRAY_SIZE(t6030_ps_wake_mid); i++) {
		word.offset = &t6030_ps_wake_mid[i];
		if (*word.offset == T6030_PS_PMS_SRAM)
			t6030_ps_rewake_pmp(s, sram_idx, pmp_idx);
		else if (*word.offset != T6030_PS_PMP)
			sleep_ps_rewake_words(s, &word, false);
	}
}

static void t6030_sleep_wake(struct apple_sleep *s)
{
	void __iomem *gpu = t6030.blk[T6030_BLK_PS_GPU];
	unsigned int i;

	t6030_slc_on(s);
	s->pins_lost = s->pins_saved_valid;
	t6030_ps_restore_early(s);

	sleep_note(s, 0x70);
	for (i = 0; i < T6030_WAKE_WORDS; i++) {
		t6030.wake_status[i] = readl(s->wake + T6030_WAKE_STATUS + 4 * i);
		if (i < ARRAY_SIZE(s->wake_status))
			s->wake_status[i] = t6030.wake_status[i];
	}
	t6030_sleep_wake_seq(&t6030.wake_early, "apple,seq-wake-early");
	sleep_note(s, 0x71);

	/* Restore pre-entry commit table so sleep_ps_rewake brings only pre-sleep domains back. */
	if (t6030.auto_staged)
		for (i = 0; i < ARRAY_SIZE(t6030_auto_off); i++)
			t6030_sleep_unstage(s, t6030_auto_off[i], t6030.auto_off_saved[i]);
	for (i = 0; i < t6030.nlowered; i++)
		t6030_sleep_unstage(s, t6030_lowered[i], t6030.lowered_saved[i]);
	if (t6030.i2c6_ps_staged) {
		t6030_sleep_unstage(s, T6030_PS_I2C6, t6030.i2c6_ps_saved);
		t6030.i2c6_ps_staged = false;
	}
	t6030_ps_unstage_display_off(s);
	t6030.auto_staged = false;
	t6030.nlowered = 0;

	sleep_ps_rewake_begin(s);
	sleep_ps_rewake_words(s, &t6030_wake_early_words, false);
	sleep_ps_rewake_settle(s);
	apple_sleep_restore_pins();

	t6030_wake_afr_on(s);
	for (i = 0; i < ARRAY_SIZE(t6030_wake_lowered); i++) {
		u32 off = t6030_wake_lowered[i].offset;
		void __iomem *r = (off & SLEEP_PS_WAKE_AON) ?
				  s->ps_aon + (off & ~SLEEP_PS_WAKE_AON) : s->ps + off;

		writel(t6030_wake_lowered[i].val, r);
		readl(r);
	}
	for (i = 0; gpu && i < ARRAY_SIZE(t6030_wake_gpu); i++) {
		writel(t6030_wake_gpu[i].val, gpu + t6030_wake_gpu[i].offset);
		readl(gpu + t6030_wake_gpu[i].offset);
	}
	if (t6030.ptd_update) {
		if (t6030.ptd_read)
			readq(t6030.ptd_read + T6030_PTD_TGT_READ);
		writeq(T6030_MASK_LATE, t6030.ptd_update + T6030_PTD_REQUEST);
	}
	t6030_sleep_wake_check_ps(s, "before the memory side");
	sleep_note(s, 0x72);

	t6030_sleep_wake_seq(&t6030.wake, "apple,seq-wake");
	if (t6030.mem_configured) {
		t6030_mem_config_run(T6030_MEM_CONFIG_TAIL, ARRAY_SIZE(t6030_mem_config));
		t6030_mem_perf(s);
	}
	sleep_note(s, 0x73);

	t6030_ps_rewake_mid(s);
	writel(T6030_SPMI_WAKE_ACK0, s->spmi + T6030_SPMI_ACK(0));
	writel(T6030_SPMI_WAKE_MASK0, s->spmi + T6030_SPMI_MASK(0));
	writel(T6030_SPMI_A0_WAKE_ACK2, s->spmi_a0 + T6030_SPMI_ACK(2));
	writel(T6030_SPMI_A0_WAKE_MASK2, s->spmi_a0 + T6030_SPMI_MASK(2));
	t6030_wake_masks_restore(s);
	if (t6030.notify_staged) {
		writel(t6030.notify_saved[1], s->spmi + SPMI_NOTIFY_ENABLE);
		writel(t6030.notify_saved[0], s->spmi_a0 + SPMI_NOTIFY_ENABLE);
		t6030.notify_staged = false;
	}
	sleep_note(s, 0x74);

	sleep_ps_rewake_words(s, &t6030_wake_late_words, false);
	sleep_ps_rewake_rest(s);
	if (t6030.i2c6_saved) {
		t6030.i2c6_saved = false;
		if (t6030.i2c6 && FIELD_GET(PS_ACTUAL, readl(s->ps + T6030_PS_I2C6)) == 0xf) {
			for (i = 0; i < ARRAY_SIZE(t6030_i2c6_regs); i++) {
				writel(t6030.i2c6_regs_saved[i],
				       t6030.i2c6 + t6030_i2c6_regs[i]);
				readl(t6030.i2c6 + t6030_i2c6_regs[i]);
			}
		}
	}
	/* Back to the boot loader's sources; each switch finishes when its NCO channel runs. */
	if (t6030.mca_switch_saved_valid) {
		t6030.mca_switch_saved_valid = false;
		for (i = 0; i < T6030_MCA_SWITCHES; i++)
			writel(t6030.mca_switch_saved[i] & ~T6030_MCA_SWITCH_BUSY,
			       t6030.mca_switch + 4 * i);
		if (t6030.mca_switch_stuck)
			dev_warn(s->dev, "T6030: %u MCA clock mux(es) did not park for the commit\n",
				 t6030.mca_switch_stuck);
	}
	t6030_ps_aon_back(s);
	t6030_ps_finish_display_off(s);
	if (t6030.gate_dispext1_staged) {
		writel(t6030.gate_dispext1_saved, s->pwrgate + T6030_PWRGATE_DISPEXT1);
		t6030.gate_dispext1_staged = false;
	}
	t6030.ptd_sleep_ctrl_staged = false;
	t6030.dart_sep_staged = false;
	t6030.pcie_host_owned = false;

	apple_sleep_set_wd2(s, WDT_SUSPEND_SECS);
	t6030_sleep_wake_check_ps(s, "at the end");
	t6030.pmu_wake_pending = true;
	sleep_note(s, 0x75);
}

static void t6030_sleep_pmu_wake(struct apple_sleep *s)
{
	u32 runtime;
	u8 ctl = 0, stage = 0xfe;
	int ret;

	if (t6030.pmp_wake_sampled) {
		const struct t6030_ps_wake_sample *sram = &t6030.pms_sram_wake;
		const struct t6030_ps_wake_sample *pmp = &t6030.pmp_wake;
		u32 timeout = t6030.pmp_wake_timeout;

		t6030.pmp_wake_sampled = false;
		if (timeout)
			dev_err(s->dev,
				"PMP wake timeout at %#x (SRAM %08x->%08x %uus, PMP %08x->%08x %uus)\n",
				timeout, sram->before, sram->after, sram->us,
				pmp->before, pmp->after, pmp->us);
		else
			dev_dbg(s->dev,
				"PMP wake: SRAM %08x->%08x (%uus), PMP %08x->%08x (%uus)\n",
				sram->before, sram->after, sram->us,
				pmp->before, pmp->after, pmp->us);
	}

	if (!t6030.pmu_wake_pending)
		return;
	t6030.pmu_wake_pending = false;
	runtime = readl(s->spmi + SPMI_NOTIFY_ENABLE);
	ret = t6030_pmu_xfer(s, runtime & ~T6030_SPMI_DONE, T6030_SPMI_EXT_READL,
			     T6030_RTC_CTL, NULL, &ctl, 1);
	t6030_pmu_xfer(s, runtime & ~T6030_SPMI_DONE, T6030_SPMI_EXT_WRITEL, 0xf801,
		       &stage, NULL, 1);
	writel(runtime, s->spmi + SPMI_NOTIFY_ENABLE);
	t6030_last_pmu_reads(s);
	if (ret)
		dev_warn(s->dev, "T6030: PMU wake RTC control read failed (%d)\n", ret);
	else
		dev_dbg(s->dev, "T6030: PMU wake RTC control %#x\n", ctl);
}

/*
 * Per-core WFI arming
 */
static int t6030_sleep_cpu_prepare(u64 mpidr)
{
	return 0;
}

static void t6030_sleep_cpu_restore(u64 mpidr)
{
}

static void t6030_deep_wfi_arm(void)
{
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

/*
 * Coprocessor gates and profile descriptor
 */
static bool t6030_macos_off_at_commit(u32 offset)
{
	return sleep_ps_find(t6030_ps_macos_off, ARRAY_SIZE(t6030_ps_macos_off), offset) >= 0;
}

static const struct apple_sleep_gate_coproc t6030_gate_coprocs[] = {
	{ .path = "/soc/dcp@28ec00000", .must_stop = true, .ps = T6030_PS_DISP_CPU },
	{ .path = "/soc/dcp@2d2c00000", .must_stop = true, .ps = T6030_PS_DISPEXT0_CPU },
	{ .path = "/soc/dcp@2d6c00000", .must_stop = true, .ps = T6030_PS_DISPEXT1_CPU },
	{ .path = "/soc/dma-controller@289c00000", .must_stop = true, .ps = T6030_PS_SIO_CPU,
	  .explicit_run_index = true, .run_index = 0 },
	{ .path = "/soc/nvme@38dcc0000", .must_stop = true, .ps = T6030_PS_ANS,
	  .explicit_run_index = true, .run_index = 1 },
	{ .path = "/soc/sep@29e400000" },
	{ .path = "/soc/mtp@37a400000" },
	{ .path = "/soc/aop@374c00000" },
	{ .path = "/soc/smc@36c400000" },
	{ .path = "/soc/gpu@292400000" },
};

static const struct apple_sleep_word t6030_gate_off[] = {
	{ "ATC0_PCIE", 0x518 }, { "ATC0_CIO", 0x520 },
	{ "ATC1_PCIE", 0x528 }, { "ATC1_CIO", 0x530 },
	{ "ATC2_PCIE", 0x538 }, { "ATC2_CIO", 0x540 },
	{ "ATC3_PCIE", 0x548 }, { "ATC3_CIO", 0x550 },
	{ "ATC0_CIO_PCIE", 0x570 }, { "ATC0_CIO_USB", 0x578 },
	{ "ATC1_CIO_PCIE", 0x580 }, { "ATC1_CIO_USB", 0x588 },
	{ "ATC2_CIO_PCIE", 0x590 }, { "ATC2_CIO_USB", 0x598 },
	{ "ATC3_CIO_PCIE", 0x5a0 }, { "ATC3_CIO_USB", 0x5a8 },
};

static const struct apple_sleep_wake_name t6030_wake_names[] = {
	{ 3, "AOP.CPUWakeupAP" }, { 51, "AOP.OutboxNotEmpty" },
	{ 74, "AOP.SPMI0.SW3" }, { 83, "AOP.SPMI1.SW3" },
	{ 87, "ATC0.CIOWakeup" }, { 88, "ATC0.USBWakeup" },
	{ 89, "ATC1.CIOWakeup" }, { 90, "ATC1.USBWakeup" },
	{ 91, "ATC2.CIOWakeup" }, { 92, "ATC2.USBWakeup" },
	{ 93, "ATC3.CIOWakeup" }, { 94, "ATC3.USBWakeup" },
	{ 104, "MTP.DOCK.CHANNELS.AP0.IRQ" }, { 111, "MTP.GPIO.IRQ4" },
	{ 113, "MTP.GPIO.IRQ6" }, { 132, "NUB.APWakeupTime" },
	{ 133, "NUB.APWatchdog" }, { 147, "NUB.GPIO.IRQ6" },
	{ 159, "NUB.SPMI0.SW3" }, { 169, "NUB.SPMI1.SW3" },
	{ 185, "NUB.WakeupAP" }, { 190, "SMC.CPUWakeupAP" },
	{ 214, "SMC.OutboxNotEmpty" },
};

static const struct apple_sleep_ops t6030_sleep_ops = {
	.deep_wfi_arm = t6030_deep_wfi_arm,
	.resume = cpu_resume,
	.aic_mask_all = aic_sleep_mask_all,
	.aic_ack = aic_sleep_ack,
	.aic_restore = aic_sleep_restore,
	.map_regs = t6030_sleep_map_regs,
	.begin = t6030_sleep_begin,
	.display_off = t6030_sleep_display_off,
	.before_enclave = t6030_sleep_before_enclave,
	.final_check = t6030_sleep_final_check,
	.prepare_regs = t6030_sleep_prepare_regs,
	.undo_regs = t6030_sleep_undo_regs,
	.after_ans = t6030_sleep_after_ans,
	.after_early = t6030_sleep_after_early,
	.commit_notice = t6030_sleep_commit_notice,
	.commit_regs = t6030_sleep_commit_regs,
	.pre_commit = t6030_sleep_pre_commit,
	.post_timer = t6030_sleep_post_timer,
	.wfi_again = t6030_sleep_wfi_again,
	.wake = t6030_sleep_wake,
	.pmu_wake = t6030_sleep_pmu_wake,
	.cpu_prepare = t6030_sleep_cpu_prepare,
	.cpu_restore = t6030_sleep_cpu_restore,
	.domain_kept = t6030_ps_domain_kept,
	.macos_off_at_commit = t6030_macos_off_at_commit,
};

static const struct apple_sleep_soc t6030_sleep_soc = {
	.ops = &t6030_sleep_ops,
	.smc_policy = &t6030_smc_policy,
	.early_context = true,
	.own_wake = true,
	.pen_deep = true,
	.el1_wfi = true,
	.wdt_wd1 = true,
	.gp_host_apart = true,
	.failed_stop_ends_sleep = true,
	.no_pmu_notes = true,
	.ps_aon_debug_switch = 0xb0,
	.wake_mask = T6030_WAKE_MASK,
	.wake_status = T6030_WAKE_STATUS,
	.wake_words = T6030_WAKE_WORDS,
	.wake_last_word = T6030_WAKE_LAST_BITS,
	.wake_names = t6030_wake_names,
	.nwake_names = ARRAY_SIZE(t6030_wake_names),
	.pmu_usid = 0xb,
	.pmu_sleep_reg = 0xf801,
	.pmu_sleep_val = 0x50,
	.spmi_notify_sleep = 0x2000001,
	.cpu_cluster_affinity = 1,
	.cpu_clusters = 2,
	.cpu_cores_per_cluster = 6,
	.cpu_start_stride = 6,
	.cpu_start_every_cluster = true,
	.cluster_cpu = { T6030_CLUSTER_E, T6030_CLUSTER_P },
	.ncluster_cpu = 2,
	.ndisp = 3,
	.display_order = { 0, 2, 1 },
	.ps = {
		.disp = {
			{ T6030_PS_DISP_CPU, T6030_PS_DISP_FE, T6030_PS_DISP_SYS },
			{ T6030_PS_DISPEXT0_CPU, T6030_PS_DISPEXT0_FE, T6030_PS_DISPEXT0_SYS },
			{ T6030_PS_DISPEXT1_CPU, T6030_PS_DISPEXT1_FE, T6030_PS_DISPEXT1_SYS },
		},
		.sio_cpu = T6030_PS_SIO_CPU,
		.sep = T6030_PS_SEP,
		.ap_tmm = T6030_PS_AP_TMM,
		.gpio = T6030_PS_GPIO,
		.ans = T6030_PS_ANS,
		.apcie_gp = T6030_PS_APCIE_GP,
		.apcie_sys_gp = T6030_PS_APCIE_SYS_GP,
		.apcie_st = T6030_PS_APCIE_ST,
		.apcie_sys_st = T6030_PS_APCIE_SYS_ST,
		.apcie_phy_sw = T6030_PS_APCIE_PHY_SW,
	},
	.gate_coprocs = t6030_gate_coprocs,
	.ngate_coprocs = ARRAY_SIZE(t6030_gate_coprocs),
	.gate_off = t6030_gate_off,
	.ngate_off = ARRAY_SIZE(t6030_gate_off),
	.gate_fail_closed = true,
	.ps_all = SLEEP_WORDS(t6030_ps_all),
	.ps_aon_all = SLEEP_WORDS(t6030_ps_aon_all),
	.ps_macos_on = SLEEP_WORDS(t6030_ps_macos_on),
	.ps_macos_off = SLEEP_WORDS(t6030_ps_macos_off),
	.ps_aon_macos_off = SLEEP_WORDS(t6030_ps_aon_macos_off),
	.ps_boot_auto = SLEEP_WORDS(t6030_ps_boot_auto),
	.ps_aon_boot_auto = SLEEP_WORDS(t6030_ps_aon_boot_auto),
	.ps_wake_order = SLEEP_WORDS(t6030_ps_wake_order),
	.ps_aon_wake_order = SLEEP_WORDS(t6030_ps_aon_wake_order),
};
